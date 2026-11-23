//! Stored terrain profiles: the skyline from any eye height and any nearby position without
//! re-rendering, with analytic derivatives.
//!
//! A [`ProfileStore`] is built once at a site (the prior position). It holds
//!
//! - a **near field**: the DEM's own pixels around the site, at each zoom the renderer's
//!   level of detail uses out to `near_dist`, plus a quadratic map from the site's plane to
//!   Web Mercator. From an eye anywhere within reach of the site the terrain nearer than
//!   `near_dist` is marched along the queried azimuth exactly as a panorama render from that
//!   eye would (same steps, same zooms, same bilinear samples);
//! - **far profiles**: for each azimuth bin of the sector, the terrain heights h(d) along
//!   the ray from the site, beyond `near_dist − reach`. These are fixed 3D points; seen from
//!   a moved eye they shift in azimuth and distance, and each pair of neighbouring bins is
//!   drawn as line segments between its samples at equal distance, so the far skyline moves
//!   continuously with the eye.
//!
//! From the site itself the far skyline at eye height z is max_d tan⁻¹((h(d) − z)/d − d/2R')
//! (R' the refraction-corrected radius): an upper envelope of lines in z. The store keeps
//! only the samples on that envelope for the eye heights it must answer for, plus those
//! that could reach the skyline from a moved eye (the *compressed profile*).
//!
//! Derivatives follow from the envelope theorem: the skyline is a maximum, so its
//! derivative is that of the sample that attains it (the DEM point under the ray for the
//! near field, the interpolated segment point for the far field).

use crate::horizon::{angle_between, HorizonOptions};
use crate::par::*;
use geo_util::{LocalSphere, LonLatAlt};
use std::f64::consts::TAU;
use terrain::{Terrain, Track};

#[derive(Debug, Clone, Copy)]
pub struct ProfileOptions {
    /// Azimuth bins over 360°.
    pub bins: usize,
    /// Azimuth sector `(centre, half_width)` (rad) the store answers for. `None` = 360°
    /// (then the seam bin pair is not drawn).
    pub sector: Option<(f64, f64)>,
    /// March step: `max(min_step, rel_step × d)`, from `min_dist`, as the renderer.
    pub min_dist: f64,
    pub rel_step: f64,
    pub min_step: f64,
    pub max_dist: f64,
    /// Terrain nearer than this to the eye is marched on the near-field mosaics (m).
    pub near_dist: f64,
    /// The store answers for eyes within this horizontal distance of the site (m)
    /// (it still evaluates up to [`Self::reach_radius`], less exactly).
    pub valid_radius: f64,
    /// Eye heights above the ground (m) the compression must hold for.
    pub agl_range: (f64, f64),
    /// Scale of the radial-parallax pruning margin (∞ keeps every sample).
    pub prune_margin: f64,
}

/// Near-field length in units of the reach radius: far samples then shift by at most
/// ~1/NEAR_PER_REACH rad seen from a moved eye, which keeps their pruning effective.
const NEAR_PER_REACH: f64 = 12.0;

impl ProfileOptions {
    /// Store options matching panorama options `h` (bins, steps, reach, sector).
    pub fn from_horizon(h: &HorizonOptions, valid_radius: f64, agl_range: (f64, f64)) -> Self {
        let reach = h.reach_for_height(agl_range.1);
        let o = Self {
            bins: h.bins,
            sector: h.sector,
            min_dist: h.min_dist,
            rel_step: h.rel_step,
            min_step: h.min_step,
            max_dist: reach.max_dist,
            near_dist: 0.0,
            valid_radius,
            agl_range,
            prune_margin: 1.0,
        };
        Self {
            near_dist: (NEAR_PER_REACH * o.reach_radius()).max(5000.0),
            ..o
        }
    }

    /// Horizontal distance (m) of an eye from the site that the store still evaluates.
    pub fn reach_radius(&self) -> f64 {
        1.5 * self.valid_radius
    }
}

/// Quadratic map from the site's plane (east, north m, azimuthal equidistant as
/// [`LocalSphere::destination`]) to zoom-0 Web Mercator, fitted by least squares; its error
/// is centimetres within 20 km.
#[derive(Debug, Clone, Copy)]
struct PlaneMap {
    cx: [f64; 6],
    cy: [f64; 6],
}

impl PlaneMap {
    fn fit(sphere: &LocalSphere, radius: f64) -> Self {
        let n = 9;
        let mut a = nalgebra::DMatrix::<f64>::zeros(n * n, 6);
        let mut bx = nalgebra::DVector::<f64>::zeros(n * n);
        let mut by = nalgebra::DVector::<f64>::zeros(n * n);
        let o = sphere.origin;
        let (ox, oy) = (
            terrain::tile::mercator_x(o.lon),
            terrain::tile::mercator_y(o.lat),
        );
        for i in 0..n * n {
            let x = radius * ((i % n) as f64 / (n - 1) as f64 * 2.0 - 1.0);
            let y = radius * ((i / n) as f64 / (n - 1) as f64 * 2.0 - 1.0);
            let (lon, lat) = if x == 0.0 && y == 0.0 {
                (o.lon, o.lat)
            } else {
                sphere.destination(x.atan2(y), x.hypot(y))
            };
            let row = Self::basis(x, y);
            for c in 0..6 {
                a[(i, c)] = row[c];
            }
            // Fit offsets from the site for precision.
            bx[i] = terrain::tile::mercator_x(lon) - ox;
            by[i] = terrain::tile::mercator_y(lat) - oy;
        }
        let ata = a.transpose() * &a;
        let ch = ata.cholesky().expect("well-posed fit");
        let (sx, sy) = (ch.solve(&(a.transpose() * bx)), ch.solve(&(a.transpose() * by)));
        let mut cx = [0.0; 6];
        let mut cy = [0.0; 6];
        for c in 0..6 {
            cx[c] = sx[c];
            cy[c] = sy[c];
        }
        cx[0] += ox;
        cy[0] += oy;
        Self { cx, cy }
    }

    #[inline]
    fn basis(x: f64, y: f64) -> [f64; 6] {
        [1.0, x, y, x * x, x * y, y * y]
    }

    #[inline]
    fn at(&self, x: f64, y: f64) -> (f64, f64) {
        let b = Self::basis(x, y);
        let dot = |c: &[f64; 6]| c.iter().zip(&b).map(|(c, b)| c * b).sum::<f64>();
        (dot(&self.cx), dot(&self.cy))
    }

    /// ∂(mx, my)/∂(x, y).
    fn jac(&self, x: f64, y: f64) -> [[f64; 2]; 2] {
        let d = |c: &[f64; 6]| [c[1] + 2.0 * c[3] * x + c[4] * y, c[2] + c[4] * x + 2.0 * c[5] * y];
        [d(&self.cx), d(&self.cy)]
    }

    /// Mercator along the ray (e, n) + t (sin az, cos az): (mx, my) = a + b t + c t².
    fn ray(&self, e: f64, n: f64, sb: f64, cb: f64) -> [[f64; 3]; 2] {
        let r = |c: &[f64; 6]| {
            let a = c[0] + c[1] * e + c[2] * n + c[3] * e * e + c[4] * e * n + c[5] * n * n;
            let b = c[1] * sb + c[2] * cb + 2.0 * c[3] * e * sb + c[4] * (e * cb + n * sb)
                + 2.0 * c[5] * n * cb;
            let q = c[3] * sb * sb + c[4] * sb * cb + c[5] * cb * cb;
            [a, b, q]
        };
        [r(&self.cx), r(&self.cy)]
    }
}

/// The DEM's own pixels at one zoom over a Mercator rectangle (as the renderer samples
/// them: bilinear between pixel centres).
struct Raster {
    world: f64,
    i0: f64,
    j0: f64,
    w: usize,
    h: usize,
    data: Vec<f32>,
    /// The march uses this zoom for eye distances below `t_hi` (m).
    t_hi: f64,
}

impl Raster {
    fn build(terrain: &Terrain, zoom: u8, lo: (f64, f64), hi: (f64, f64), t_hi: f64) -> Self {
        let world = (terrain.tile_size() as u64 * (1u64 << zoom)) as f64;
        let i0 = (lo.0 * world - 0.5).floor() - 1.0;
        let j0 = (lo.1 * world - 0.5).floor() - 1.0;
        let w = ((hi.0 * world - 0.5).ceil() + 2.0 - i0) as usize;
        let h = ((hi.1 * world - 0.5).ceil() + 2.0 - j0) as usize;
        let data: Vec<f32> = (0..h)
            .into_par_iter()
            .map_init(
                || terrain.sampler(),
                |s, j| {
                    let my = (j0 + j as f64 + 0.5) / world;
                    (0..w)
                        .map(|i| {
                            let mx = (i0 + i as f64 + 0.5) / world;
                            s.elevation_mercator(mx, my, zoom)
                                .map_or(f32::NAN, |v| v as f32)
                        })
                        .collect::<Vec<f32>>()
                },
            )
            .flatten()
            .collect();
        Self {
            world,
            i0,
            j0,
            w,
            h,
            data,
            t_hi,
        }
    }

    /// Bilinear height at Mercator (mx, my), NaN outside or where the DEM has no data.
    #[inline]
    fn height(&self, mx: f64, my: f64) -> f64 {
        let gx = mx * self.world - 0.5 - self.i0;
        let gy = my * self.world - 0.5 - self.j0;
        if !(gx >= 0.0 && gy >= 0.0) {
            return f64::NAN;
        }
        let (ix, iy) = (gx as usize, gy as usize);
        if ix + 1 >= self.w || iy + 1 >= self.h {
            return f64::NAN;
        }
        let (tx, ty) = ((gx - ix as f64) as f32, (gy - iy as f64) as f32);
        let i = iy * self.w + ix;
        let d = &self.data;
        let top = d[i] + (d[i + 1] - d[i]) * tx;
        let bot = d[i + self.w] + (d[i + self.w + 1] - d[i + self.w]) * tx;
        (top + (bot - top) * ty) as f64
    }

    /// Height and its gradient in Mercator units.
    fn sample(&self, mx: f64, my: f64) -> Option<(f64, f64, f64)> {
        let gx = mx * self.world - 0.5 - self.i0;
        let gy = my * self.world - 0.5 - self.j0;
        if !(gx >= 0.0 && gy >= 0.0) {
            return None;
        }
        let (ix, iy) = (gx as usize, gy as usize);
        if ix + 1 >= self.w || iy + 1 >= self.h {
            return None;
        }
        let (tx, ty) = (gx - ix as f64, gy - iy as f64);
        let i = iy * self.w + ix;
        let p = |k: usize| self.data[k] as f64;
        let (a, b, c, d) = (p(i), p(i + 1), p(i + self.w), p(i + self.w + 1));
        let h = (a * (1.0 - tx) + b * tx) * (1.0 - ty) + (c * (1.0 - tx) + d * tx) * ty;
        if h.is_nan() {
            return None;
        }
        let gxm = ((b - a) * (1.0 - ty) + (d - c) * ty) * self.world;
        let gym = ((c - a) * (1.0 - tx) + (d - b) * tx) * self.world;
        Some((h, gxm, gym))
    }
}

/// The near field: DEM mosaics at the zooms the renderer would use out to `near_dist`.
struct Near {
    map: PlaneMap,
    /// Finest zoom first.
    rasters: Vec<Raster>,
    /// Highest height in the mosaics (m).
    max: f64,
}

impl Near {
    fn build(terrain: &Terrain, sphere: &LocalSphere, opts: &ProfileOptions) -> Self {
        let lat = sphere.origin.lat;
        let reach = opts.reach_radius();
        let max_zoom = terrain.zoom_for_distance(lat, 1.0);
        let z_far = terrain.zoom_for_distance(lat, opts.near_dist);
        let radius = opts.near_dist + reach + 100.0;
        let map = PlaneMap::fit(sphere, radius);
        let mut rasters = Vec::new();
        for z in (z_far..=max_zoom).rev() {
            // The renderer samples zoom z while z(t) = z, i.e. below the distance where the
            // next coarser zoom takes over.
            let t_hi = if z == z_far {
                opts.near_dist
            } else {
                // Smallest t with zoom_for_distance(t) < z.
                let mut lo = 1.0f64;
                let mut hi = opts.near_dist;
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if terrain.zoom_for_distance(lat, mid) >= z {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                hi.min(opts.near_dist)
            };
            let r = reach + t_hi + 100.0;
            let (mut lo, mut hi) = ((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY));
            for (x, y) in [(-r, -r), (r, -r), (-r, r), (r, r), (0.0, r), (0.0, -r), (r, 0.0), (-r, 0.0)] {
                let (mx, my) = map.at(x, y);
                lo = (lo.0.min(mx), lo.1.min(my));
                hi = (hi.0.max(mx), hi.1.max(my));
            }
            rasters.push(Raster::build(terrain, z, lo, hi, t_hi));
            if t_hi >= opts.near_dist {
                break;
            }
        }
        let max = rasters
            .iter()
            .flat_map(|r| r.data.iter())
            .filter(|v| !v.is_nan())
            .fold(f64::NEG_INFINITY, |m, &v| m.max(v as f64));
        Self { map, rasters, max }
    }

    fn cells(&self) -> usize {
        self.rasters.iter().map(|r| r.data.len()).sum()
    }

    /// Height (finest zoom) and its gradient (∂h/∂east, ∂h/∂north) at plane (x, y).
    fn sample(&self, x: f64, y: f64, raster: usize) -> Option<(f64, f64, f64)> {
        let (mx, my) = self.map.at(x, y);
        let (h, hx, hy) = self.rasters[raster].sample(mx, my)?;
        let j = self.map.jac(x, y);
        Some((h, hx * j[0][0] + hy * j[1][0], hx * j[0][1] + hy * j[1][1]))
    }
}

/// A far sample pair: the same distance `d` in two neighbouring bins, heights `ha`, `hb`.
#[derive(Debug, Clone, Copy)]
struct Seg {
    d: f32,
    ha: f32,
    hb: f32,
}

/// Neighbouring bins `li`, `li + 1` (local indices) and their kept samples.
#[derive(Debug, Clone, Copy)]
struct Pair {
    li: u32,
    start: u32,
    len: u32,
}

/// Build statistics.
#[derive(Debug, Clone, Copy, Default)]
pub struct ProfileStats {
    pub bins: usize,
    /// Far distance samples per bin, and the samples kept over all bins.
    pub far_samples_per_bin: usize,
    pub kept_samples: usize,
    pub grid_cells: usize,
    /// Bytes of the stored representation (grid + kept segments).
    pub memory_bytes: usize,
    /// Bytes the uncompressed far profiles would take (f32 heights).
    pub full_far_bytes: usize,
    pub build_ms: f64,
    /// Of which: near-field mosaics, and the far profiles' march (the rest is pruning).
    pub near_ms: f64,
    pub march_ms: f64,
}

pub struct ProfileStore {
    /// The site: horizontal origin of the store, at the ground height there.
    pub site: LonLatAlt,
    sphere: LocalSphere,
    pub opts: ProfileOptions,
    /// Global index of the first bin and number of bins in the sector.
    g0: usize,
    nb: usize,
    /// sin, cos of each local bin's azimuth, and its effective radius.
    dirs: Vec<(f64, f64)>,
    reff: Vec<f64>,
    near: Near,
    pairs: Vec<Pair>,
    segs: Vec<Seg>,
    pub stats: ProfileStats,
}

/// Skyline elevation at one azimuth from one eye, with its derivatives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkyEval {
    /// Elevation angle (rad).
    pub el: f64,
    /// ∂el/∂(east m, north m, up m, azimuth rad).
    pub grad: [f64; 4],
    /// Distance (m) of the terrain that forms the skyline, and whether it is near-field.
    pub dist: f64,
    pub near: bool,
}

/// The far field from one eye, drawn into the store's bins.
pub struct FarField {
    eye: [f64; 3],
    /// Per local bin: best tan(el) and the segment (index, weight) that attains it.
    best: Vec<f64>,
    arg: Vec<(u32, f64)>,
}

/// tan of the apparent elevation of height `h` at ground distance `t` from an eye at `z`
/// (sphere of effective radius `re`), and ∂/∂t and ∂/∂z.
#[inline]
fn tan_el(t: f64, h: f64, z: f64, re: f64) -> (f64, f64, f64) {
    // (cos a − (re+z)/(re+h)) / sin a with a = t/re, written to keep precision:
    // cos a − 1 + (h−z)/(re+h).
    let a = t / re;
    let a2 = a * a;
    let sa = a * (1.0 - a2 / 6.0);
    let one_minus_ca = 0.5 * a2 * (1.0 - a2 / 12.0);
    let num = (h - z) / (re + h) - one_minus_ca;
    let tan = num / sa;
    // Small-angle derivatives (relative error ~a², negligible).
    (tan, -(h - z) / (t * t) - 0.5 / re, -1.0 / t)
}

/// Eye heights (log-spaced over the store's range) at which samples are tested for pruning.
const PRUNE_HEIGHTS: usize = 24;

/// Sparse table for range-minimum queries.
struct RangeMin {
    levels: Vec<Vec<f64>>,
}

impl RangeMin {
    fn new(v: &[f64]) -> Self {
        let mut levels = vec![v.to_vec()];
        let mut w = 1;
        while 2 * w <= v.len() {
            let prev = levels.last().unwrap();
            let next: Vec<f64> = (0..=v.len() - 2 * w)
                .map(|i| prev[i].min(prev[i + w]))
                .collect();
            levels.push(next);
            w *= 2;
        }
        Self { levels }
    }

    /// Minimum over `a..=b`.
    fn min(&self, a: usize, b: usize) -> f64 {
        let len = b - a + 1;
        let k = (usize::BITS - 1 - len.leading_zeros()) as usize;
        let l = &self.levels[k];
        l[a].min(l[b + 1 - (1 << k)])
    }
}

/// Distances of the renderer's march from `min_dist` to `max_dist`.
fn march_distances(o: &ProfileOptions) -> Vec<f64> {
    let mut v = Vec::new();
    let mut d = o.min_dist;
    while d <= o.max_dist {
        v.push(d);
        d += o.min_step.max(d * o.rel_step);
    }
    v
}

/// Upper envelope of lines `y = m x + c` (slopes increasing) over x ∈ [lo, hi]: the
/// indices of the lines on it, in order, and the x where each next one takes over.
fn upper_envelope(lines: &[(f64, f64)], lo: f64, hi: f64) -> (Vec<usize>, Vec<f64>) {
    let cross = |a: (f64, f64), b: (f64, f64)| (a.1 - b.1) / (b.0 - a.0);
    let mut st: Vec<usize> = Vec::new();
    for (k, &l) in lines.iter().enumerate() {
        while let Some(&top) = st.last() {
            if lines[top].0 == l.0 {
                if lines[top].1 <= l.1 {
                    st.pop();
                    continue;
                }
                break;
            }
            if st.len() < 2 {
                break;
            }
            let prev = st[st.len() - 2];
            if cross(lines[prev], l) <= cross(lines[prev], lines[top]) {
                st.pop();
            } else {
                break;
            }
        }
        if st.last().is_none_or(|&t| lines[t].0 != l.0) {
            st.push(k);
        }
    }
    // Clip to [lo, hi].
    let mut idx = Vec::new();
    let mut brk = Vec::new();
    for w in 0..st.len() {
        let left = if w == 0 {
            f64::NEG_INFINITY
        } else {
            cross(lines[st[w - 1]], lines[st[w]])
        };
        let right = if w + 1 == st.len() {
            f64::INFINITY
        } else {
            cross(lines[st[w]], lines[st[w + 1]])
        };
        if right < lo || left > hi {
            continue;
        }
        if !idx.is_empty() {
            brk.push(left);
        }
        idx.push(st[w]);
    }
    (idx, brk)
}

/// Envelope value at x given the clipped envelope.
fn envelope_at(lines: &[(f64, f64)], env: &(Vec<usize>, Vec<f64>), x: f64) -> f64 {
    if env.0.is_empty() {
        return f64::NEG_INFINITY;
    }
    let w = env.1.partition_point(|&b| b <= x);
    let l = lines[env.0[w]];
    l.0 * x + l.1
}

impl ProfileStore {
    pub fn build(
        terrain: &Terrain,
        site_lon: f64,
        site_lat: f64,
        refraction_k: f64,
        opts: &ProfileOptions,
    ) -> Option<Self> {
        let t0 = std::time::Instant::now();
        crate::horizon::count_render();
        let ground = terrain.elevation(site_lon, site_lat)?;
        let site = LonLatAlt::new(site_lon, site_lat, ground);
        let sphere = LocalSphere::new(site, refraction_k);

        // Near field: the DEM's pixels at the zooms the renderer uses within near_dist.
        let reach = opts.reach_radius();
        let near = Near::build(terrain, &sphere, opts);
        let near_ms = t0.elapsed().as_secs_f64() * 1e3;
        // Ground range within reach, for the eye heights to compress for.
        let (mut glo, mut ghi) = (f64::INFINITY, f64::NEG_INFINITY);
        let r2 = reach * reach;
        let step = (opts.valid_radius / 20.0).max(5.0);
        let m = (reach / step).ceil() as i64;
        for iy in -m..=m {
            for ix in -m..=m {
                let (x, y) = (ix as f64 * step, iy as f64 * step);
                if x * x + y * y <= r2 {
                    if let Some((g, _, _)) = near.sample(x, y, 0) {
                        glo = glo.min(g);
                        ghi = ghi.max(g);
                    }
                }
            }
        }
        if !glo.is_finite() {
            return None;
        }
        let (zlo, zhi) = (glo + opts.agl_range.0, ghi + opts.agl_range.1);

        // Far profiles.
        let bw = TAU / opts.bins as f64;
        let (g0, nb) = match opts.sector {
            Some((c, hw)) if hw < std::f64::consts::PI => {
                let lo = ((c - hw) / bw).floor() as i64;
                let hi = ((c + hw) / bw).ceil() as i64;
                (lo.rem_euclid(opts.bins as i64) as usize, (hi - lo + 1) as usize)
            }
            _ => (0, opts.bins),
        };
        let nb = nb.min(opts.bins);
        let all_d = march_distances(opts);
        let d_lo = (opts.near_dist - reach).max(opts.min_dist);
        let k0 = all_d.partition_point(|&d| d < d_lo);
        let dist: Vec<f64> = all_d[k0..].to_vec();
        let nd = dist.len();
        let az_of = |li: usize| ((g0 + li) % opts.bins) as f64 * bw;
        let dirs: Vec<(f64, f64)> = (0..nb).map(|li| az_of(li).sin_cos()).collect();
        let reff: Vec<f64> = (0..nb)
            .map(|li| sphere.effective_radius(az_of(li)))
            .collect();
        let heights: Vec<Vec<f32>> = (0..nb)
            .into_par_iter()
            .map_init(
                || terrain.sampler(),
                |s, li| {
                    let track = Track::new(terrain, &sphere, az_of(li));
                    dist.iter()
                        .map(|&d| track.elevation(s, d).map_or(f32::NAN, |v| v as f32))
                        .collect()
                },
            )
            .collect();

        let march_ms = t0.elapsed().as_secs_f64() * 1e3 - near_ms;
        // Envelope over eye heights per bin: tan(el) at the site ≈ (h − z)/d − d/2R' is
        // the line z ↦ −z/d + (h/d − d/2R').
        let lines: Vec<Vec<(f64, f64)>> = (0..nb)
            .map(|li| {
                (0..nd)
                    .map(|k| {
                        let (d, hk) = (dist[k], heights[li][k] as f64);
                        if hk.is_nan() {
                            (-1.0 / d, f64::NEG_INFINITY)
                        } else {
                            (-1.0 / d, hk / d - 0.5 * d / reff[li])
                        }
                    })
                    .collect()
            })
            .collect();
        // Lines are ordered by increasing slope (−1/d grows with d).
        let envs: Vec<(Vec<usize>, Vec<f64>)> = lines
            .par_iter()
            .map(|l| upper_envelope(l, zlo, zhi))
            .collect();
        // A sample seen from an eye up to `reach` away moves by at most atan(r/(d − r)) in
        // azimuth, where it competes with whatever skyline is there. Keep it if, at some
        // eye height, it comes within the radial-parallax margin of the lowest envelope in
        // that azimuth window (a range-minimum query per height), or if it is on its own
        // bin's envelope (so the store is exact at the site).
        let zs: Vec<f64> = (0..PRUNE_HEIGHTS)
            .map(|j| zlo - 1.0 + (zhi - zlo + 1.0).powf(j as f64 / (PRUNE_HEIGHTS - 1) as f64))
            .collect();
        let env_at: Vec<Vec<f64>> = zs
            .iter()
            .map(|&z| (0..nb).map(|li| envelope_at(&lines[li], &envs[li], z)).collect())
            .collect();
        let rmq: Vec<RangeMin> = env_at.iter().map(|v| RangeMin::new(v)).collect();
        let r = reach;
        let keep: Vec<Vec<bool>> = (0..nb)
            .into_par_iter()
            .map(|li| {
                let l = &lines[li];
                let mut on_env = vec![false; nd];
                for &k in &envs[li].0 {
                    on_env[k] = true;
                }
                (0..nd)
                    .map(|k| {
                        let (mk, ck) = l[k];
                        if !ck.is_finite() {
                            return false;
                        }
                        let d = dist[k];
                        if on_env[k] || !opts.prune_margin.is_finite() || d <= 1.2 * r {
                            return true;
                        }
                        let w = ((r / (d - r)).atan() / bw).ceil() as usize + 1;
                        let (a, b) = (li.saturating_sub(w), (li + w).min(nb - 1));
                        zs.iter().zip(&rmq).any(|(&z, q)| {
                            let t = mk * z + ck;
                            let margin =
                                opts.prune_margin * r / (d - r) * (t.abs() + d / reff[li]) + 1e-6;
                            t >= q.min(a, b) - margin
                        })
                    })
                    .collect()
            })
            .collect();

        let mut pairs = Vec::new();
        let mut segs = Vec::new();
        for li in 0..nb.saturating_sub(1) {
            let start = segs.len() as u32;
            for k in 0..nd {
                if !(keep[li][k] || keep[li + 1][k]) {
                    continue;
                }
                let (ha, hb) = (heights[li][k], heights[li + 1][k]);
                if ha.is_nan() || hb.is_nan() {
                    continue;
                }
                segs.push(Seg {
                    d: dist[k] as f32,
                    ha,
                    hb,
                });
            }
            pairs.push(Pair {
                li: li as u32,
                start,
                len: segs.len() as u32 - start,
            });
        }
        let kept_samples = keep.iter().flatten().filter(|&&k| k).count();
        let memory_bytes = near.cells() * 4 + segs.len() * std::mem::size_of::<Seg>();
        let stats = ProfileStats {
            bins: nb,
            far_samples_per_bin: nd,
            kept_samples,
            grid_cells: near.cells(),
            memory_bytes,
            full_far_bytes: nb * nd * 4,
            build_ms: t0.elapsed().as_secs_f64() * 1e3,
            near_ms,
            march_ms,
        };
        Some(Self {
            site,
            sphere,
            opts: *opts,
            g0,
            nb,
            dirs,
            reff,
            near,
            pairs,
            segs,
            stats,
        })
    }

    fn bin_width(&self) -> f64 {
        TAU / self.opts.bins as f64
    }

    /// Azimuth (rad) of local bin `li`.
    pub fn bin_azimuth(&self, li: usize) -> f64 {
        ((self.g0 + li) % self.opts.bins) as f64 * self.bin_width()
    }

    /// Number of bins in the sector.
    pub fn bins(&self) -> usize {
        self.nb
    }

    /// Fractional local bin index of azimuth `az` (None outside the sector).
    fn bin_pos(&self, az: f64) -> Option<f64> {
        let u = (az - self.bin_azimuth(0)).rem_euclid(TAU) / self.bin_width();
        (u <= (self.nb - 1) as f64).then_some(u)
    }

    /// Whether azimuth `az` is inside the stored sector (with `margin` rad to spare).
    pub fn covers(&self, az: f64, margin: f64) -> bool {
        match self.opts.sector {
            None => true,
            Some((c, hw)) => angle_between(az, c) + margin <= hw,
        }
    }

    /// Ground height (m) and its gradient at (east, north) m from the site.
    pub fn ground(&self, e: f64, n: f64) -> Option<(f64, f64, f64)> {
        self.near.sample(e, n, 0)
    }

    /// Draws the far field from the eye at (east, north) m from the site and altitude `z`.
    pub fn far_field(&self, eye: [f64; 3]) -> FarField {
        self.far_field_bins(eye, 0, self.nb - 1)
    }

    /// The far field from `eye`, drawn only into the bins that queries at `azimuths` read.
    pub fn far_field_for(&self, eye: [f64; 3], azimuths: impl Iterator<Item = f64>) -> FarField {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for u in azimuths.filter_map(|a| self.bin_pos(a)) {
            lo = lo.min(u);
            hi = hi.max(u);
        }
        if lo > hi {
            return self.far_field_bins(eye, 1, 0);
        }
        let jlo = (lo.floor() as usize).saturating_sub(1);
        let jhi = (hi.ceil() as usize + 1).min(self.nb - 1);
        self.far_field_bins(eye, jlo, jhi)
    }

    /// The far field from `eye` in local bins `jlo..=jhi` (others stay empty).
    fn far_field_bins(&self, eye: [f64; 3], jlo: usize, jhi: usize) -> FarField {
        let mut best = vec![f64::NEG_INFINITY; self.nb];
        let mut arg = vec![(u32::MAX, 0.0); self.nb];
        let [e, n, z] = eye;
        let near2 = self.opts.near_dist * self.opts.near_dist;
        let inv_bw = 1.0 / self.bin_width();
        let (jlo_f, jhi_f) = (jlo as f64, jhi as f64);
        let off = e.hypot(n);
        for p in &self.pairs {
            if p.len == 0 {
                continue;
            }
            let li = p.li as usize;
            // Largest azimuth shift (bins) of this pair's samples seen from the eye.
            let d0 = self.segs[p.start as usize].d as f64;
            let shift = if d0 > off {
                (off / (d0 - off)).atan() * inv_bw + 1.0
            } else {
                f64::INFINITY
            };
            if li as f64 + 1.0 + shift < jlo_f || li as f64 - shift > jhi_f {
                continue;
            }
            let li = p.li as usize;
            let (sa, ca) = self.dirs[li];
            let (sb, cb) = self.dirs[li + 1];
            let re = self.reff[li];
            // Eye in each bin's frame: radial and cross components.
            let (ra, xa) = (e * sa + n * ca, e * ca - n * sa);
            let (rb, xb) = (e * sb + n * cb, e * cb - n * sb);
            let lif = li as f64;
            for (si, s) in self.segs[p.start as usize..(p.start + p.len) as usize]
                .iter()
                .enumerate()
            {
                let d = s.d as f64;
                // Point in bin frame: (d, 0); eye at (ra, xa). Vector eye → point.
                let (pa, qa) = (d - ra, -xa);
                let (pb, qb) = (d - rb, -xb);
                let ta2 = pa * pa + qa * qa;
                let tb2 = pb * pb + qb * qb;
                if ta2 < near2 || tb2 < near2 {
                    continue;
                }
                // Azimuth of the point from the eye, relative to its bin (clockwise +).
                let ua = lif + (qa / pa).atan() * inv_bw;
                let ub = lif + 1.0 + (qb / pb).atan() * inv_bw;
                let (lo, hi) = if ua <= ub { (ua, ub) } else { (ub, ua) };
                let ja = lo.ceil().max(jlo_f);
                let jb = hi.floor().min(jhi_f);
                if ja > jb {
                    continue;
                }
                let (tana, _, _) = tan_el(ta2.sqrt(), s.ha as f64, z, re);
                let (tanb, _, _) = tan_el(tb2.sqrt(), s.hb as f64, z, re);
                let span = ub - ua;
                let mut j = ja;
                while j <= jb {
                    let w = if span.abs() > 1e-12 { (j - ua) / span } else { 0.0 };
                    let t = tana + (tanb - tana) * w;
                    let ju = j as usize;
                    if t > best[ju] {
                        best[ju] = t;
                        arg[ju] = (p.start + si as u32, w);
                    }
                    j += 1.0;
                }
            }
        }
        FarField { eye, best, arg }
    }

    /// tan(el) of the far field at local bin `j` and its gradient in (e, n, z), recomputed
    /// from the segment that attains it.
    fn far_bin(&self, ff: &FarField, j: usize) -> Option<(f64, [f64; 3], f64)> {
        let (si, _) = ff.arg[j];
        if si == u32::MAX {
            return None;
        }
        let si = si as usize;
        // The pair holding segment si.
        let pi = self.pairs.partition_point(|p| p.start as usize + p.len as usize <= si);
        let p = &self.pairs[pi];
        let li = p.li as usize;
        let s = self.segs[si];
        let [e, n, z] = ff.eye;
        let re = self.reff[li];
        let inv_bw = 1.0 / self.bin_width();
        let end = |b: usize| {
            let (sb, cb) = self.dirs[b];
            let h = if b == li { s.ha } else { s.hb } as f64;
            let d = s.d as f64;
            // Point in ENU and the eye → point vector.
            let (vx, vy) = (d * sb - e, d * cb - n);
            let t2 = vx * vx + vy * vy;
            let t = t2.sqrt();
            let (pr, q) = (d - (e * sb + n * cb), -(e * cb - n * sb));
            let u = b as f64 + (q / pr).atan() * inv_bw;
            // ∂az/∂(e, n) of the point seen from the eye, in bins.
            let du = [-vy / t2 * inv_bw, vx / t2 * inv_bw];
            let (tan, dt, dz) = tan_el(t, h, z, re);
            // ∂tan/∂(e, n) = ∂tan/∂t · ∂t/∂(e, n), ∂t/∂e = −vx/t.
            let dtan = [-dt * vx / t, -dt * vy / t, dz];
            (u, du, tan, dtan, t)
        };
        let (ua, dua, ta, dta, da) = end(li);
        let (ub, dub, tb, dtb, db) = end(li + 1);
        let span = ub - ua;
        let jf = j as f64;
        let w = if span.abs() > 1e-12 { (jf - ua) / span } else { 0.0 };
        let tan = ta + (tb - ta) * w;
        let mut g = [0.0; 3];
        for c in 0..3 {
            g[c] = (1.0 - w) * dta[c] + w * dtb[c];
        }
        if span.abs() > 1e-12 {
            for c in 0..2 {
                // w = (j − ua)/(ub − ua): the bin centre slides along the segment.
                let dw = (-dua[c] * (ub - jf) - (jf - ua) * dub[c]) / (span * span);
                g[c] += (tb - ta) * dw;
            }
        }
        debug_assert!((tan - ff.best[j]).abs() < 1e-9);
        Some((ff.best[j], g, da + (db - da) * w))
    }

    /// Skyline at azimuth `az` from the eye of `ff`, with derivatives.
    pub fn sky(&self, ff: &FarField, az: f64) -> Option<SkyEval> {
        let [e, n, z] = ff.eye;
        let u = self.bin_pos(az)?;
        let bw = self.bin_width();
        // Far: linear in azimuth between bins.
        let j0 = (u.floor() as usize).min(self.nb.saturating_sub(2));
        let wq = u - j0 as f64;
        let far = match (self.far_bin(ff, j0), self.far_bin(ff, j0 + 1)) {
            (Some(a), Some(b)) => {
                let mut g = [0.0; 4];
                for c in 0..3 {
                    g[c] = a.1[c] * (1.0 - wq) + b.1[c] * wq;
                }
                g[3] = (b.0 - a.0) / bw;
                Some((a.0 * (1.0 - wq) + b.0 * wq, g, a.2 * (1.0 - wq) + b.2 * wq))
            }
            (Some(a), None) | (None, Some(a)) => Some((a.0, [a.1[0], a.1[1], a.1[2], 0.0], a.2)),
            (None, None) => None,
        };
        let far_tan = far.map_or(f64::NEG_INFINITY, |f| f.0);

        // Near: march the DEM mosaics from the eye, with the renderer's steps and zooms.
        let (sb, cb) = az.sin_cos();
        let re = self.sphere.effective_radius(az);
        let o = &self.opts;
        let hmax = self.near.max;
        let mut best = far_tan;
        let mut best_t = f64::NAN;
        let mut best_r = 0;
        let skip = hmax < z && (hmax - z) / o.near_dist <= far_tan;
        if !skip {
            let [[ax, bx, qx], [ay, by, qy]] = self.near.map.ray(e, n, sb, cb);
            let mut t = o.min_dist;
            'zooms: for (ri, r) in self.near.rasters.iter().enumerate() {
                while t < r.t_hi {
                    if hmax > z && (hmax - z) / t <= best {
                        break 'zooms;
                    }
                    let h = r.height(ax + t * (bx + t * qx), ay + t * (by + t * qy));
                    let v = tan_el(t, h, z, re).0;
                    if v > best {
                        best = v;
                        best_t = t;
                        best_r = ri;
                    }
                    t += o.min_step.max(t * o.rel_step);
                }
            }
        }
        let (tan, grad, dist, near) = if best_t.is_nan() {
            let (tan, g, d) = far?;
            (tan, g, d, false)
        } else {
            let t = best_t;
            let (_, gx, gy) = self.near.sample(e + t * sb, n + t * cb, best_r)?;
            // tan ≈ (h(eye + t u) − z)/t − t/2R: ∂/∂(e, n) = ∇h/t, ∂/∂z = −1/t,
            // ∂/∂az = ∇h · ∂u/∂az.
            (
                best,
                [gx / t, gy / t, -1.0 / t, gx * cb - gy * sb],
                t,
                true,
            )
        };
        let c2 = 1.0 / (1.0 + tan * tan);
        Some(SkyEval {
            el: tan.atan(),
            grad: grad.map(|g| g * c2),
            dist,
            near,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::horizon::Panorama;
    use std::sync::OnceLock;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};

    const LON: f64 = 8.0;
    const LAT: f64 = 46.0;

    fn range() -> &'static Terrain {
        static T: OnceLock<Terrain> = OnceLock::new();
        T.get_or_init(|| terrain_from_fn(peaks_fn(500.0, test_range(LON, LAT)), 15))
    }

    fn horizon() -> HorizonOptions {
        HorizonOptions {
            bins: 1440,
            sector: Some((0.6, 0.8)),
            ..HorizonOptions::default()
        }
    }

    fn store(valid: f64, margin: f64) -> ProfileStore {
        let opts = ProfileOptions {
            prune_margin: margin,
            ..ProfileOptions::from_horizon(&horizon(), valid, (1.0, 3000.0))
        };
        ProfileStore::build(range(), LON, LAT, 0.13, &opts).unwrap()
    }

    /// Skyline elevation differences (rad) between the store from `eye` and a panorama
    /// rendered there, over the bins well inside the sector: (median, max).
    fn compare(s: &ProfileStore, eye: [f64; 3]) -> (f64, f64) {
        let (lon, lat) = s.sphere.destination(eye[0].atan2(eye[1]), eye[0].hypot(eye[1]));
        let pos = LonLatAlt::new(lon, lat, eye[2]);
        let h = horizon().reach_for_height(eye[2] - s.site.alt);
        let pano = Panorama::render(range(), pos, 0.13, &h);
        let ff = s.far_field(eye);
        let mut d: Vec<f64> = (0..s.bins())
            .map(|j| s.bin_azimuth(j))
            .filter(|&az| s.covers(az, 0.1))
            .filter_map(|az| Some((s.sky(&ff, az)?.el - pano.skyline_el(az)?).abs()))
            .collect();
        assert!(d.len() > 100);
        d.sort_by(f64::total_cmp);
        (d[d.len() / 2], d[d.len() - 1])
    }

    #[test]
    fn envelope_is_the_maximum_of_the_lines() {
        let lines: Vec<(f64, f64)> = (1..60)
            .map(|k| {
                let d = 100.0 * k as f64;
                (-1.0 / d, ((k * 37) % 11) as f64 / d - d * 1e-7)
            })
            .collect();
        let env = upper_envelope(&lines, -500.0, 3000.0);
        for i in 0..=100 {
            let x = -500.0 + 35.0 * i as f64;
            let brute = lines
                .iter()
                .map(|l| l.0 * x + l.1)
                .fold(f64::NEG_INFINITY, f64::max);
            assert!((envelope_at(&lines, &env, x) - brute).abs() < 1e-12, "{x}");
        }
        assert!(env.0.len() < lines.len());
    }

    #[test]
    fn matches_a_rendered_panorama_at_any_height_from_the_site() {
        // Valid only at the site: the store keeps just the envelope over eye heights.
        let s = store(0.0, 1.0);
        let g = s.site.alt;
        for agl in [1.6, 30.0, 400.0, 2500.0] {
            let (med, max) = compare(&s, [0.0, 0.0, g + agl]);
            // 1 px at f ≈ 1000 px is 1e-3 rad.
            assert!(med < 5e-5 && max < 1e-3, "agl {agl}: median {med}, max {max}");
        }
        // Only the samples on the upper envelope over eye heights are kept (on these smooth
        // synthetic hills that is still about one in seven: the grazing point slides).
        assert!(s.stats.kept_samples < s.stats.bins * s.stats.far_samples_per_bin / 5);
    }

    #[test]
    fn follows_a_moved_eye() {
        let s = store(300.0, 1.0);
        for (e, n, agl) in [(150.0, -100.0, 1.6), (-250.0, 120.0, 50.0), (200.0, 200.0, 800.0)] {
            let g = s.ground(e, n).unwrap().0;
            let (med, max) = compare(&s, [e, n, g + agl]);
            assert!(med < 2e-4 && max < 5e-3, "({e}, {n}, {agl}): median {med}, max {max}");
        }
    }

    #[test]
    fn gradients_match_finite_differences() {
        let s = store(300.0, 1.0);
        let g = s.site.alt;
        let mut checked = 0;
        let mut bad = 0;
        for (e, n, agl) in [(0.0, 0.0, 1.6), (120.0, -80.0, 20.0), (-200.0, 50.0, 600.0)] {
            let eye = [e, n, g + agl];
            let ff = s.far_field(eye);
            for k in 0..40 {
                let az = 0.2 + 0.02 * k as f64 + 0.0011;
                let Some(v) = s.sky(&ff, az) else { continue };
                let h = [0.05, 0.05, 0.05];
                for c in 0..3 {
                    let (mut a, mut b) = (eye, eye);
                    a[c] += h[c];
                    b[c] -= h[c];
                    let fa = s.sky(&s.far_field(a), az).unwrap().el;
                    let fb = s.sky(&s.far_field(b), az).unwrap().el;
                    let fd = (fa - fb) / (2.0 * h[c]);
                    checked += 1;
                    // Kinks (argmax switches) are allowed to disagree now and then.
                    // At bin centres the azimuth interpolation has a small kink (~1e-6/m).
                    if (fd - v.grad[c]).abs() > 2e-6 + 0.02 * fd.abs().max(v.grad[c].abs()) {
                        bad += 1;
                    }
                }
                let da = 1e-6;
                let fa = s.sky(&ff, az + da).unwrap().el;
                let fb = s.sky(&ff, az - da).unwrap().el;
                let fd = (fa - fb) / (2.0 * da);
                checked += 1;
                if (fd - v.grad[3]).abs() > 1e-4 + 0.02 * fd.abs() {
                    bad += 1;
                }
            }
        }
        assert!(checked > 300);
        assert!(bad * 20 < checked, "{bad} of {checked} derivatives disagree");
    }
}
