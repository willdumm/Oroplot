//! Skyline-only panorama renderer for dense pose searches.
//!
//! [`Panorama::render`] keeps every visible step along each azimuth (for ridges and
//! occlusion), so it must sample the whole march. A pose search only needs the skyline:
//! the highest elevation angle along each azimuth. This renderer takes exactly the
//! samples the full renderer would (same distances, zooms and bilinear sampling, so the
//! skyline matches it bit for bit up to ties), but skips every stretch of the march
//! that provably cannot beat the best elevation angle found so far:
//!
//! - A max-height pyramid per tile ([`terrain::maxmip`]) bounds the terrain under a
//!   stretch of the march at its sampling zoom, from at most four cells.
//! - The ray at the current best angle has its lowest point over the stretch at an end
//!   or at its vertex (it is convex in distance); if the bound is below it, no sample in
//!   the stretch can rise above the skyline found so far.
//! - Stretches are halved until they are skipped or short enough to sample outright.
//! - Each bin first samples around the previous bin's skyline distance, which gives a
//!   high threshold before the march starts, so most of the march is skipped.

use crate::horizon::{angle_between, HorizonOptions, HorizonStep, Panorama};
use crate::par::*;
use geo_util::{LocalSphere, LonLatAlt};
use std::f64::consts::TAU;
use terrain::{MaxSampler, Sampler, Terrain, Track};

/// Bins marched in order by one thread (each seeds the next).
const CHUNK_BINS: usize = 32;
/// Stretches of at most this many samples are sampled outright.
const LEAF_SAMPLES: usize = 4;
/// Samples on each side of the previous bin's skyline sampled first.
const SEED_RADIUS: usize = 2;
/// Slack (m) on the bound test, against rounding.
const BOUND_SLACK_M: f64 = 1e-3;
/// The track between two samples bows away from their chord in Web Mercator by about
/// L² tan(lat) / (8 R) on the ground; the rectangle is widened by this many times that (in pixels),
/// plus [`CHORD_SLACK_PX`].
const CHORD_BOW_SAFETY: f64 = 4.0;
const CHORD_SLACK_PX: f64 = 1e-3;
/// Earth radius (m) for the bow estimate (smaller than any radius of curvature, so safe).
const BOW_RADIUS_M: f64 = 6.3e6;

/// Work counters of a skyline render.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SkylineStats {
    /// Terrain samples taken.
    pub samples: u64,
    /// Stretch bounds computed.
    pub bounds: u64,
    /// Samples skipped by a bound.
    pub skipped: u64,
}

impl std::ops::AddAssign for SkylineStats {
    fn add_assign(&mut self, o: Self) {
        self.samples += o.samples;
        self.bounds += o.bounds;
        self.skipped += o.skipped;
    }
}

/// The march distances of [`Panorama::render`] (the same for every azimuth) and their
/// sampling zooms.
struct Distances {
    /// One more than the march samples: the end of the last stretch.
    d: Vec<f64>,
    /// `(start, end, zoom)`: consecutive samples sharing a zoom.
    segments: Vec<(usize, usize, u8)>,
}

impl Distances {
    fn new(terrain: &Terrain, sphere: &LocalSphere, opts: &HorizonOptions) -> Self {
        let track = Track::new(terrain, sphere, 0.0);
        let mut d = Vec::new();
        let mut segments: Vec<(usize, usize, u8)> = Vec::new();
        let mut x = opts.min_dist;
        while x <= opts.max_dist {
            let z = track.zoom(x);
            match segments.last_mut() {
                Some(s) if s.2 == z => s.1 += 1,
                _ => segments.push((d.len(), d.len() + 1, z)),
            }
            d.push(x);
            x += opts.min_step.max(x * opts.rel_step);
        }
        d.push(x);
        Self { d, segments }
    }

    fn len(&self) -> usize {
        self.d.len() - 1
    }
}

struct Marcher<'a> {
    terrain: &'a Terrain,
    s: Sampler<'a>,
    m: MaxSampler<'a>,
    stats: SkylineStats,
}

/// One viewpoint height's state in a march.
#[derive(Clone, Copy)]
struct View {
    /// Viewpoint altitude, and the effective radius plus it.
    alt: f64,
    c0: f64,
    /// Samples within its reach.
    n: usize,
    /// Best tan(elevation) so far, its angle and sample index.
    t: f64,
    el: f64,
    cos_el: f64,
    best: Option<usize>,
}

/// State of one azimuth's march, for every viewpoint height.
struct Bin<'b> {
    track: Track,
    dist: &'b Distances,
    re: f64,
    views: Vec<View>,
}

impl Bin<'_> {
    /// Lowest height over ground distances `[da, db]` of the ray at `v`'s best angle:
    /// terrain must rise above it to beat the skyline `v` has found so far.
    #[inline]
    fn ray_floor(&self, v: &View, da: f64, db: f64) -> f64 {
        let h = |d: f64| {
            let c = (v.el + d / self.re).cos();
            if c <= 1e-9 {
                f64::INFINITY
            } else {
                v.c0 * v.cos_el / c - self.re
            }
        };
        let vertex = -v.el * self.re;
        if (da..=db).contains(&vertex) {
            v.c0 * v.cos_el - self.re
        } else {
            h(da).min(h(db))
        }
    }

    /// Whether terrain up to `bound` m on samples `lo..hi` could beat some view's skyline.
    #[inline]
    fn may_beat(&self, bound: f64, lo: usize, hi: usize) -> bool {
        let (da, db) = (self.dist.d[lo], self.dist.d[hi]);
        self.views.iter().any(|v| {
            lo < v.n && (v.best.is_none() || bound + BOUND_SLACK_M >= self.ray_floor(v, da, db))
        })
    }
}

impl<'a> Marcher<'a> {
    fn new(terrain: &'a Terrain) -> Self {
        Self {
            terrain,
            s: terrain.sampler(),
            m: terrain.max_sampler(),
            stats: SkylineStats::default(),
        }
    }

    #[inline]
    fn sample(&mut self, b: &mut Bin<'_>, i: usize) {
        self.stats.samples += 1;
        let d = b.dist.d[i];
        let Some(h) = b.track.elevation(&mut self.s, d) else {
            return;
        };
        let arc = b.track.arc(d);
        for v in b.views.iter_mut().filter(|v| i < v.n) {
            let t = b.track.tan_elevation_from(arc, h, v.alt);
            if t > v.t || (t == v.t && v.best.is_some_and(|k| i < k)) {
                v.t = t;
                v.el = t.atan();
                v.cos_el = v.el.cos();
                v.best = Some(i);
            }
        }
    }

    /// Samples `lo..hi` at `zoom`, skipping what cannot beat any view's best angle; `pa`,
    /// `pb` are the Web Mercator positions at distances `d[lo]` and `d[hi]`, and `parent`
    /// a bound on the terrain there (the enclosing stretch's).
    #[allow(clippy::too_many_arguments)]
    fn stretch(
        &mut self,
        b: &mut Bin<'_>,
        lo: usize,
        hi: usize,
        zoom: u8,
        pa: (f64, f64),
        pb: (f64, f64),
        parent: f64,
    ) {
        if hi - lo <= LEAF_SAMPLES {
            for i in lo..hi {
                self.sample(b, i);
            }
            return;
        }
        let mut bound = parent;
        if b.views.iter().all(|v| v.best.is_some()) {
            if !b.may_beat(parent, lo, hi) {
                self.stats.skipped += (hi - lo) as u64;
                return;
            }
            self.stats.bounds += 1;
            let world = (self.terrain.tile_size() as f64) * (1u64 << zoom) as f64;
            let (xa, ya) = (pa.0 * world - 0.5, pa.1 * world - 0.5);
            let (xb, yb) = (pb.0 * world - 0.5, pb.1 * world - 0.5);
            // In Mercator pixels the bow is len² · pixel_m(equator) · sin(lat) / (8 R).
            let len_px = geo_util::hypot(xb - xa, yb - ya);
            let pixel_m = terrain::tile::EARTH_CIRCUMFERENCE / world;
            let m = CHORD_BOW_SAFETY * len_px * len_px * pixel_m / (8.0 * BOW_RADIUS_M)
                + CHORD_SLACK_PX;
            // Bilinear samples at x use pixels floor(x) and floor(x) + 1.
            bound = self.m.rect_max(
                zoom,
                (xa.min(xb) - m).floor() as i64,
                (xa.max(xb) + m).floor() as i64 + 1,
                (ya.min(yb) - m).floor() as i64,
                (ya.max(yb) + m).floor() as i64 + 1,
            ) as f64;
            if !b.may_beat(bound, lo, hi) {
                self.stats.skipped += (hi - lo) as u64;
                return;
            }
        }
        let mid = (lo + hi) / 2;
        let pm = b.track.mercator(b.dist.d[mid]);
        self.stretch(b, lo, mid, zoom, pa, pm, bound);
        self.stretch(b, mid, hi, zoom, pm, pb, bound);
    }

    /// Marches azimuth `az` for viewpoints at `alts` (with reaches `reach`, in samples),
    /// seeded around the samples in `seeds`; returns each view's skyline sample index and
    /// tan(elevation).
    fn march(
        &mut self,
        dist: &Distances,
        sphere: &LocalSphere,
        az: f64,
        views: &[(f64, usize)],
        seeds: &[Option<usize>],
    ) -> Vec<Option<(usize, f64)>> {
        let track = Track::new(self.terrain, sphere, az);
        let re = track.effective_radius();
        let mut b = Bin {
            track,
            dist,
            re,
            views: views
                .iter()
                .map(|&(alt, n)| View {
                    alt,
                    c0: re + alt,
                    n,
                    t: f64::NEG_INFINITY,
                    el: -std::f64::consts::FRAC_PI_2,
                    cos_el: 0.0,
                    best: None,
                })
                .collect(),
        };
        let n = dist.len();
        let mut seeded: Vec<usize> = Vec::new();
        for &k in seeds.iter().flatten() {
            for i in k.saturating_sub(SEED_RADIUS)..(k + SEED_RADIUS + 1).min(n) {
                if !seeded.contains(&i) {
                    seeded.push(i);
                    self.sample(&mut b, i);
                }
            }
        }
        let reach = views.iter().map(|v| v.1).max().unwrap_or(0);
        for &(lo, hi, zoom) in &dist.segments {
            if lo >= reach {
                break;
            }
            let hi = hi.min(reach);
            let pa = b.track.mercator(dist.d[lo]);
            let pb = b.track.mercator(dist.d[hi]);
            self.stretch(&mut b, lo, hi, zoom, pa, pb, f64::INFINITY);
        }
        b.views.iter().map(|v| v.best.map(|i| (i, v.t))).collect()
    }
}

/// Renders the skyline of [`Panorama::render`] with the same options (ridges and the
/// visible-step profiles are not computed; see [`Panorama::from_skyline`]).
pub fn render_skyline(
    terrain: &Terrain,
    origin: LonLatAlt,
    refraction_k: f64,
    opts: &HorizonOptions,
) -> Panorama {
    render_skyline_stats(terrain, origin, refraction_k, opts).0
}

/// [`render_skyline`], with its work counters.
pub fn render_skyline_stats(
    terrain: &Terrain,
    origin: LonLatAlt,
    refraction_k: f64,
    opts: &HorizonOptions,
) -> (Panorama, SkylineStats) {
    let (mut p, stats) = render_skylines(
        terrain,
        origin.lon,
        origin.lat,
        &[(origin.alt, opts.max_dist)],
        refraction_k,
        opts,
    );
    (p.pop().expect("one view"), stats)
}

/// Skylines from several heights above one point in one march: `views` holds each
/// viewpoint's altitude (m) and reach (its `max_dist`); everything else comes from `opts`.
/// Each panorama equals [`render_skyline`] at that altitude and reach; the march samples
/// the terrain once for all of them.
pub fn render_skylines(
    terrain: &Terrain,
    lon: f64,
    lat: f64,
    views: &[(f64, f64)],
    refraction_k: f64,
    opts: &HorizonOptions,
) -> (Vec<Panorama>, SkylineStats) {
    let spheres: Vec<LocalSphere> = views
        .iter()
        .map(|&(alt, _)| LocalSphere::new(LonLatAlt::new(lon, lat, alt), refraction_k))
        .collect();
    let reach = views.iter().map(|v| v.1).fold(opts.min_dist, f64::max);
    let Some(sphere) = spheres.first() else {
        return (Vec::new(), SkylineStats::default());
    };
    let dist = Distances::new(
        terrain,
        sphere,
        &HorizonOptions {
            max_dist: reach,
            ..*opts
        },
    );
    // Samples within each view's reach (the full renderer marches while d <= max_dist).
    let marched: Vec<(f64, usize)> = views
        .iter()
        .map(|&(alt, max_dist)| {
            (
                alt,
                dist.d[..dist.len()].partition_point(|&d| d <= max_dist),
            )
        })
        .collect();
    let bins = opts.bins;
    let chunks = bins.div_ceil(CHUNK_BINS);
    type Part = (Vec<Vec<Option<HorizonStep>>>, SkylineStats);
    let parts: Vec<Part> = (0..chunks)
        .into_par_iter()
        .map_init(
            || Marcher::new(terrain),
            |m, c| {
                let before = m.stats;
                let mut seeds = vec![None; views.len()];
                let steps: Vec<Vec<Option<HorizonStep>>> = (c * CHUNK_BINS
                    ..((c + 1) * CHUNK_BINS).min(bins))
                    .map(|i| {
                        let az = i as f64 * TAU / bins as f64;
                        if let Some((centre, half)) = opts.sector {
                            if angle_between(az, centre) > half {
                                seeds.iter_mut().for_each(|s| *s = None);
                                return vec![None; views.len()];
                            }
                        }
                        let hits = m.march(&dist, sphere, az, &marched, &seeds);
                        for (s, h) in seeds.iter_mut().zip(&hits) {
                            *s = h.map(|(k, _)| k);
                        }
                        hits.iter()
                            .map(|h| {
                                h.map(|(k, t)| HorizonStep {
                                    d: dist.d[k] as f32,
                                    el: t.atan() as f32,
                                })
                            })
                            .collect()
                    })
                    .collect();
                let mut stats = m.stats;
                stats.samples -= before.samples;
                stats.bounds -= before.bounds;
                stats.skipped -= before.skipped;
                (steps, stats)
            },
        )
        .collect();
    let mut stats = SkylineStats::default();
    let mut skylines: Vec<Vec<Option<HorizonStep>>> =
        views.iter().map(|_| Vec::with_capacity(bins)).collect();
    for (steps, s) in parts {
        for bin in steps {
            for (sk, st) in skylines.iter_mut().zip(bin) {
                sk.push(st);
            }
        }
        stats += s;
    }
    let panos = spheres
        .into_iter()
        .zip(skylines)
        .map(|(sp, sk)| Panorama::from_skyline(sp, opts.sector, sk))
        .collect();
    (panos, stats)
}

#[cfg(test)]
mod tests {
    use super::*;
    use geo_util::DEFAULT_REFRACTION_K;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};

    fn range_terrain() -> Terrain {
        terrain_from_fn(peaks_fn(500.0, test_range(8.0, 46.0)), 13)
    }

    /// Same skyline as the full renderer, from the ground and from the air.
    #[test]
    fn matches_full_renderer() {
        let t = range_terrain();
        for (dx, dy, agl) in [
            (0.0, 0.0, 1.6),
            (0.01, -0.02, 30.0),
            (-0.03, 0.01, 800.0),
            (0.02, 0.03, 4000.0),
        ] {
            let (lon, lat) = (8.0 + dx, 46.0 + dy);
            let alt = t.elevation(lon, lat).unwrap() + agl;
            let origin = LonLatAlt::new(lon, lat, alt);
            let opts = HorizonOptions {
                bins: 720,
                ..HorizonOptions::default()
            }
            .reach_for_height(agl);
            let full = Panorama::render(&t, origin, DEFAULT_REFRACTION_K, &opts);
            let (fast, stats) = render_skyline_stats(&t, origin, DEFAULT_REFRACTION_K, &opts);
            for i in 0..opts.bins {
                let (a, b) = (full.profile(i).last(), fast.profile(i).last());
                match (a, b) {
                    (Some(a), Some(b)) => {
                        assert!((a.el - b.el).abs() < 1e-6, "agl {agl} bin {i}: {a:?} {b:?}");
                        assert!((a.d - b.d).abs() < 1.0 || (a.el - b.el).abs() < 1e-7);
                    }
                    (a, b) => assert_eq!(a.is_some(), b.is_some(), "agl {agl} bin {i}"),
                }
            }
            assert!(
                stats.skipped > stats.samples,
                "agl {agl}: most samples should be skipped ({stats:?})"
            );
        }
    }

    /// A source without a third of its tiles at zoom 11 and finer.
    struct Holes(terrain::FnSource<Box<dyn Fn(f64, f64) -> f32 + Send + Sync>>);

    impl terrain::TileSource for Holes {
        fn min_zoom(&self) -> u8 {
            self.0.min_zoom()
        }
        fn max_zoom(&self) -> u8 {
            self.0.max_zoom()
        }
        fn tile_size(&self) -> u32 {
            self.0.tile_size()
        }
        fn fetch(
            &self,
            id: terrain::TileId,
        ) -> Result<Option<terrain::ElevationTile>, terrain::TerrainError> {
            if id.z >= 11 && (id.x + 2 * id.y) % 3 == 0 {
                return Ok(None);
            }
            self.0.fetch(id)
        }
    }

    /// Where fine tiles are missing (not yet fetched, or outside a source) the samples fall
    /// back to coarser zooms; the skyline still matches and the bounds still skip.
    #[test]
    fn matches_full_renderer_with_missing_tiles() {
        let f: Box<dyn Fn(f64, f64) -> f32 + Send + Sync> =
            Box::new(peaks_fn(500.0, test_range(8.0, 46.0)));
        let src = Holes(terrain::FnSource::new(f, 0, 13, 256));
        let t = Terrain::new(vec![Box::new(src)], 256 << 20).unwrap();
        for agl in [1.6, 800.0] {
            let alt = t.elevation(8.0, 46.0).unwrap() + agl;
            let origin = LonLatAlt::new(8.0, 46.0, alt);
            let opts = HorizonOptions {
                bins: 720,
                ..HorizonOptions::default()
            }
            .reach_for_height(agl);
            let full = Panorama::render(&t, origin, DEFAULT_REFRACTION_K, &opts);
            let (fast, stats) = render_skyline_stats(&t, origin, DEFAULT_REFRACTION_K, &opts);
            for i in 0..opts.bins {
                let (a, b) = (full.profile(i).last(), fast.profile(i).last());
                match (a, b) {
                    (Some(a), Some(b)) => {
                        assert!((a.el - b.el).abs() < 1e-6, "agl {agl} bin {i}: {a:?} {b:?}");
                    }
                    (a, b) => assert_eq!(a.is_some(), b.is_some(), "agl {agl} bin {i}"),
                }
            }
            // Bounding the holes at the zoom the samples fall back to keeps the work near
            // that of full coverage (without it, about 4.5 times as many samples).
            let (_, whole) =
                render_skyline_stats(&range_terrain(), origin, DEFAULT_REFRACTION_K, &opts);
            assert!(
                stats.samples < whole.samples * 3 / 2,
                "agl {agl}: {stats:?} with holes, {whole:?} without"
            );
        }
    }

    #[test]
    fn sector_leaves_other_bins_empty() {
        let t = range_terrain();
        let alt = t.elevation(8.0, 46.0).unwrap() + 2.0;
        let opts = HorizonOptions {
            bins: 360,
            sector: Some((1.0, 0.3)),
            ..HorizonOptions::default()
        };
        let p = render_skyline(
            &t,
            LonLatAlt::new(8.0, 46.0, alt),
            DEFAULT_REFRACTION_K,
            &opts,
        );
        assert!(p.skyline_el(1.0).is_some());
        assert!(p.profile(p.bins / 2 + 100).is_empty());
        assert_eq!(p.skyline().len(), p.ridges().len());
    }

    /// One march for several heights gives each height's own skyline.
    #[test]
    fn several_heights_match_one_at_a_time() {
        let t = range_terrain();
        let (lon, lat) = (8.01, 45.99);
        let ground = t.elevation(lon, lat).unwrap();
        let opts = HorizonOptions {
            bins: 360,
            sector: Some((2.0, 1.2)),
            ..HorizonOptions::default()
        };
        let views: Vec<(f64, f64)> = [1.6, 50.0, 700.0, 3000.0]
            .iter()
            .map(|&h| (ground + h, opts.reach_for_height(h).max_dist))
            .collect();
        let (panos, _) = render_skylines(&t, lon, lat, &views, DEFAULT_REFRACTION_K, &opts);
        for (p, &(alt, max_dist)) in panos.iter().zip(&views) {
            let one = render_skyline(
                &t,
                LonLatAlt::new(lon, lat, alt),
                DEFAULT_REFRACTION_K,
                &HorizonOptions { max_dist, ..opts },
            );
            assert_eq!(p.origin(), one.origin());
            for i in 0..opts.bins {
                assert_eq!(p.profile(i), one.profile(i), "alt {alt} bin {i}");
            }
        }
    }
}
