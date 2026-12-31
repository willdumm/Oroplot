//! 360° horizon renderer.
//!
//! For each azimuth bin we march outward from the viewpoint and record every
//! sample that rises above everything nearer (the running maximum elevation
//! angle). That profile gives the skyline (its last step), ridgelines (the
//! ends of visible runs followed by a depth jump) and an occlusion test for
//! any point at known azimuth, elevation angle and distance.

use crate::camera::{az_el, Camera};
use crate::par::*;
use geo_util::{LocalSphere, LonLatAlt};
use nalgebra::Vector3;
use std::f64::consts::TAU;
use terrain::{RayCastOptions, Terrain, Track, TrackNodes};

#[derive(Debug, Clone, Copy)]
pub struct HorizonOptions {
    /// Azimuth bins over 360°.
    pub bins: usize,
    pub min_dist: f64,
    pub max_dist: f64,
    pub rel_step: f64,
    pub min_step: f64,
    pub max_terrain_height: f64,
    /// A ridge needs the terrain behind it to reappear at least this many
    /// times further away (or never).
    pub ridge_depth_ratio: f64,
    /// Only march bins within `(centre, half_width)` azimuth radians; other
    /// bins stay empty (no skyline, never occluding). `None` renders 360°.
    pub sector: Option<(f64, f64)>,
}

impl Default for HorizonOptions {
    fn default() -> Self {
        Self {
            bins: 3600,
            min_dist: 10.0,
            max_dist: 150_000.0,
            rel_step: 0.003,
            min_step: 2.0,
            max_terrain_height: 8_900.0,
            ridge_depth_ratio: 1.15,
            sector: None,
        }
    }
}

/// A terrain sample along an azimuth: ground distance (m) and elevation angle (rad).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HorizonStep {
    pub d: f32,
    pub el: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RidgePoint {
    pub az: f64,
    pub el: f64,
    pub d: f64,
}

pub struct Panorama {
    pub sphere: LocalSphere,
    pub bins: usize,
    /// Rendered azimuth sector (`None` = full circle).
    pub sector: Option<(f64, f64)>,
    profiles: Vec<Vec<HorizonStep>>,
    ridges: Vec<Vec<HorizonStep>>,
    /// The skyline step of each bin (the last of its profile), kept contiguous: the
    /// skyline lookups run in the solvers' inner loops.
    sky: Vec<Option<HorizonStep>>,
    /// The skyline elevation of each bin as f32 (NaN = no skyline), with bin 0 repeated
    /// at the end so interpolation between bins needs no wrap-around.
    sky_el: Vec<f32>,
}

impl Panorama {
    pub fn render(
        terrain: &Terrain,
        origin: LonLatAlt,
        refraction_k: f64,
        opts: &HorizonOptions,
    ) -> Self {
        let sphere = LocalSphere::new(origin, refraction_k);
        let (profiles, ridges): (Vec<Vec<HorizonStep>>, Vec<_>) = (0..opts.bins)
            .into_par_iter()
            .map_init(
                || terrain.sampler(),
                |s, i| {
                    let az = i as f64 * TAU / opts.bins as f64;
                    match opts.sector {
                        Some((c, half)) if angle_between(az, c) > half => (Vec::new(), Vec::new()),
                        _ => march(s, &sphere, az, opts),
                    }
                },
            )
            .unzip();
        Self {
            sphere,
            bins: opts.bins,
            sector: opts.sector,
            sky_el: sky_el(&profiles),
            sky: skyline_steps(&profiles),
            profiles,
            ridges,
        }
    }

    /// A skyline-only panorama (see [`crate::skyline_fast`]): one step per bin, its skyline
    /// point, and that point as its only ridge. [`Self::max_el_before`] and
    /// [`Self::is_occluded`] therefore see only the skyline; skyline queries are exact.
    pub fn from_skyline(
        sphere: LocalSphere,
        sector: Option<(f64, f64)>,
        skyline: Vec<Option<HorizonStep>>,
    ) -> Self {
        let profiles: Vec<Vec<HorizonStep>> = skyline
            .into_iter()
            .map(|s| s.into_iter().collect())
            .collect();
        Self {
            sphere,
            bins: profiles.len(),
            sector,
            ridges: profiles.clone(),
            sky_el: sky_el(&profiles),
            sky: skyline_steps(&profiles),
            profiles,
        }
    }

    /// Whether this panorama's sector contains all of `sector`.
    pub fn covers(&self, sector: Option<(f64, f64)>) -> bool {
        match (self.sector, sector) {
            (None, _) => true,
            (Some(_), None) => false,
            (Some((c, h)), Some((c2, h2))) => angle_between(c, c2) + h2 <= h,
        }
    }

    pub fn origin(&self) -> LonLatAlt {
        self.sphere.origin
    }

    pub fn bin_azimuth(&self, i: usize) -> f64 {
        i as f64 * TAU / self.bins as f64
    }

    fn nearest_bin(&self, az: f64) -> usize {
        ((az.rem_euclid(TAU) / TAU * self.bins as f64).round() as usize) % self.bins
    }

    /// Visible-step profile for bin `i`, ordered by distance with increasing elevation.
    pub fn profile(&self, i: usize) -> &[HorizonStep] {
        &self.profiles[i]
    }

    /// Skyline elevation angle at an azimuth, linearly interpolated between bins.
    pub fn skyline_el(&self, az: f64) -> Option<f64> {
        self.skyline_el_at_bin(az.rem_euclid(TAU) / TAU * self.bins as f64)
    }

    /// Skyline elevation per bin (NaN = none), bin 0 repeated at the end.
    pub fn sky_el_bins(&self) -> &[f32] {
        &self.sky_el
    }

    /// [`Self::skyline_el`] at fractional bin `f` (azimuth in bins, in [0, bins]).
    pub fn skyline_el_at_bin(&self, f: f64) -> Option<f64> {
        let i0 = if f < self.bins as f64 { f as usize } else { (f as usize) % self.bins };
        let t = f - f.floor();
        let (a, b) = (self.sky_el[i0] as f64, self.sky_el[i0 + 1] as f64);
        let el = if a.is_nan() {
            b
        } else if b.is_nan() {
            a
        } else {
            a * (1.0 - t) + b * t
        };
        (!el.is_nan()).then_some(el)
    }

    /// Skyline elevation angle at azimuth `az` as seen from a viewpoint offset
    /// by `offset` (ENU metres) from the panorama origin, to first order in
    /// offset/distance. Treats the skyline as fixed terrain points, which holds
    /// for offsets small next to the skyline distance.
    pub fn skyline_el_from(&self, offset: &Vector3<f64>, az: f64) -> Option<f64> {
        if offset.norm_squared() == 0.0 {
            return self.skyline_el(az);
        }
        // The panorama azimuth whose skyline point appears at `az` from the
        // offset viewpoint (one fixed-point step is enough at these offsets).
        let d = self.sky[self.nearest_bin(az)]?.d as f64;
        let cross = |a: f64| offset.x * a.cos() - offset.y * a.sin();
        let az0 = az + cross(az) / d;
        let d0 = self.sky[self.nearest_bin(az0)]?.d as f64;
        let el = self.skyline_el(az0)?;
        let radial = offset.x * az0.sin() + offset.y * az0.cos();
        Some(el - (offset.z - radial * el) / d0)
    }

    /// [`Self::skyline_el_from`] and its derivatives with respect to `az` and the three
    /// offset components. The function is piecewise smooth (linear between bins, with the
    /// skyline distances of the bins taken as constants); these are its exact derivatives
    /// within a piece.
    pub fn skyline_el_from_grad(&self, offset: &Vector3<f64>, az: f64) -> Option<(f64, [f64; 4])> {
        let slope = |a: f64| -> Option<(f64, f64)> {
            let f = a.rem_euclid(TAU) / TAU * self.bins as f64;
            let i0 = (f.floor() as usize) % self.bins;
            let i1 = (i0 + 1) % self.bins;
            let t = f - f.floor();
            let el = |i: usize| self.sky[i].map(|s| s.el as f64);
            match (el(i0), el(i1)) {
                (Some(a), Some(b)) => Some((a * (1.0 - t) + b * t, (b - a) * self.bins as f64 / TAU)),
                (a, b) => a.or(b).map(|v| (v, 0.0)),
            }
        };
        let d = self.sky[self.nearest_bin(az)]?.d as f64;
        let (sa, ca) = az.sin_cos();
        let cross = offset.x * ca - offset.y * sa;
        let az0 = az + cross / d;
        let d0 = self.sky[self.nearest_bin(az0)]?.d as f64;
        let (el, g) = slope(az0)?;
        let (s0, c0) = az0.sin_cos();
        let radial = offset.x * s0 + offset.y * c0;
        // d az0 / d (az, ox, oy, oz)
        let daz0 = [1.0 + (-offset.x * sa - offset.y * ca) / d, ca / d, -sa / d, 0.0];
        let dradial_daz0 = offset.x * c0 - offset.y * s0;
        let mut grad = [0.0; 4];
        for k in 0..4 {
            let del = g * daz0[k];
            let dradial = dradial_daz0 * daz0[k] + [0.0, s0, c0, 0.0][k];
            let doz = if k == 3 { 1.0 } else { 0.0 };
            grad[k] = del - (doz - dradial * el - radial * del) / d0;
        }
        Some((el - (offset.z - radial * el) / d0, grad))
    }

    /// Skyline points for every bin that has terrain.
    pub fn skyline(&self) -> Vec<RidgePoint> {
        (0..self.bins)
            .filter_map(|i| {
                self.sky[i].map(|s| RidgePoint {
                    az: self.bin_azimuth(i),
                    el: s.el as f64,
                    d: s.d as f64,
                })
            })
            .collect()
    }

    /// Ridge points (silhouette edges with a depth jump behind them, including the skyline).
    pub fn ridges(&self) -> Vec<RidgePoint> {
        (0..self.bins)
            .flat_map(|i| {
                let az = self.bin_azimuth(i);
                self.ridges[i].iter().map(move |s| RidgePoint {
                    az,
                    el: s.el as f64,
                    d: s.d as f64,
                })
            })
            .collect()
    }

    /// Ridge points nearer than `dmax` (m), linked across adjacent azimuth bins into runs, one
    /// silhouette edge each, in azimuth order. A point continues a run into the next bin with
    /// the point there whose distance is within the fraction `max_rel_d` and whose elevation
    /// is closest, within `max_del` (radians). Runs of fewer than `min_points` are dropped.
    pub fn ridge_runs(&self, dmax: f64, max_rel_d: f64, max_del: f64, min_points: usize) -> Vec<Vec<RidgePoint>> {
        let near: Vec<Vec<HorizonStep>> = self
            .ridges
            .iter()
            .map(|r| r.iter().copied().filter(|s| (s.d as f64) < dmax).collect())
            .collect();
        // Bins cover the full circle (empty outside a sector), so runs may cross north.
        let next_bin = |b: usize| (b + 1) % self.bins;
        // next[b][k]: the index in bin b + 1 that point k of bin b continues to.
        let mut next: Vec<Vec<Option<usize>>> = near.iter().map(|r| vec![None; r.len()]).collect();
        let mut has_prev: Vec<Vec<bool>> = near.iter().map(|r| vec![false; r.len()]).collect();
        for b in 0..self.bins {
            let nb = next_bin(b);
            for (k, p) in near[b].iter().enumerate() {
                let best = near[nb]
                    .iter()
                    .enumerate()
                    .filter(|&(j, _)| !has_prev[nb][j])
                    .filter(|(_, q)| ((q.d / p.d) as f64 - 1.0).abs() < max_rel_d)
                    .map(|(j, q)| (j, ((q.el - p.el) as f64).abs()))
                    .filter(|&(_, de)| de < max_del)
                    .min_by(|x, y| x.1.total_cmp(&y.1));
                if let Some((j, _)) = best {
                    next[b][k] = Some(j);
                    has_prev[nb][j] = true;
                }
            }
        }
        let mut runs = Vec::new();
        for b in 0..self.bins {
            for k in 0..near[b].len() {
                if has_prev[b][k] {
                    continue;
                }
                let mut run = Vec::new();
                let (mut bb, mut kk) = (b, k);
                loop {
                    let s = near[bb][kk];
                    run.push(RidgePoint { az: self.bin_azimuth(bb), el: s.el as f64, d: s.d as f64 });
                    match next[bb][kk] {
                        Some(j) => (bb, kk) = (next_bin(bb), j),
                        None => break,
                    }
                }
                if run.len() >= min_points {
                    runs.push(run);
                }
            }
        }
        runs
    }

    /// The terrain point a ridge point sees: its ground distance along its azimuth, at the
    /// height of the sight line there.
    pub fn ridge_world(&self, p: &RidgePoint) -> Option<LonLatAlt> {
        let (lon, lat) = self.sphere.destination(p.az, p.d);
        let alt = self.sphere.ray_height(p.az, p.el, p.d)?;
        Some(LonLatAlt::new(lon, lat, alt))
    }

    /// Highest elevation angle of terrain nearer than ground distance `d` along `az`.
    pub fn max_el_before(&self, az: f64, d: f64) -> Option<f64> {
        let p = &self.profiles[self.nearest_bin(az)];
        let n = p.partition_point(|s| (s.d as f64) < d);
        (n > 0).then(|| p[n - 1].el as f64)
    }

    /// Whether terrain nearer than `d` hides a point at (`az`, `el`), allowing
    /// `tol_m` metres of slack at the point's distance.
    pub fn is_occluded(&self, az: f64, el: f64, d: f64, tol_m: f64) -> bool {
        self.max_el_before(az, d)
            .is_some_and(|m| m > el + tol_m / d.max(1.0))
    }

    pub fn memory_bytes(&self) -> usize {
        let steps: usize = self.profiles.iter().chain(&self.ridges).map(Vec::len).sum();
        (steps + self.sky.len()) * std::mem::size_of::<HorizonStep>()
            + self.sky_el.len() * std::mem::size_of::<f32>()
    }
}

fn march(
    s: &mut terrain::Sampler<'_>,
    sphere: &LocalSphere,
    az: f64,
    opts: &HorizonOptions,
) -> (Vec<HorizonStep>, Vec<HorizonStep>) {
    let track = Track::new(s.terrain(), sphere, az);
    let nodes = TrackNodes::new(track, opts.max_dist);
    let mut profile = Vec::new();
    let mut ridges = Vec::new();
    let mut max_tan = f64::NEG_INFINITY;
    // atan(max_tan) and its cosine (NaN until needed), for the stopping test.
    let (mut max_el, mut cos_el) = (f64::NAN, f64::NAN);
    let re = track.effective_radius();
    let mut run_end: Option<HorizonStep> = None; // last sample of the current visible run
    let mut pending: Option<HorizonStep> = None; // run end awaiting its depth jump
    let mut d = opts.min_dist;
    let mut n = 0u32;
    while d <= opts.max_dist {
        n += 1;
        // Nothing further can rise above the current horizon line once that
        // line is higher than any terrain and climbing (checked periodically; it
        // costs a cos). From an aircraft the line starts above all terrain but
        // descends, so it must be past its lowest point (el + d/R ≥ 0) first.
        // Inlines `sphere.ray_height(az, el, d)`, whose radius is the track's.
        if n.is_multiple_of(16) && max_tan.is_finite() && max_el + d / re >= 0.0 && {
            let c = (max_el + d / re).cos();
            if cos_el.is_nan() {
                cos_el = max_el.cos();
            }
            !(c > 1e-9) || (re + sphere.origin.alt) * cos_el / c - re > opts.max_terrain_height
        } {
            break;
        }
        if let Some(h) = nodes.elevation(s, d) {
            let t = track.tan_elevation(d, h);
            if t > max_tan {
                max_tan = t;
                (max_el, cos_el) = (t.atan(), f64::NAN);
                let step = HorizonStep {
                    d: d as f32,
                    el: max_el as f32,
                };
                if let Some(p) = pending.take() {
                    if d >= p.d as f64 * opts.ridge_depth_ratio {
                        ridges.push(p);
                    }
                }
                profile.push(step);
                run_end = Some(step);
            } else if let Some(end) = run_end.take() {
                pending = Some(end);
            }
        }
        d += opts.min_step.max(d * opts.rel_step);
    }
    // The skyline itself is always a ridge.
    if let Some(p) = run_end.or(pending) {
        ridges.push(p);
    }
    (profile, ridges)
}

/// Image row of the skyline in column `x`, or `None` if the column has no
/// sky/terrain transition inside the image.
pub fn skyline_row(cam: &Camera, pano: &Panorama, x: f64) -> Option<f64> {
    let g = |y: f64| {
        let (az, el) = az_el(&cam.pixel_to_enu_dir([x, y]));
        pano.skyline_el(az).map(|s| el - s)
    };
    let h = cam.height as f64;
    let step = 4.0;
    if g(0.0)? <= 0.0 {
        return None;
    }
    let mut y0 = 0.0;
    while y0 < h {
        let y1 = (y0 + step).min(h);
        if g(y1)? <= 0.0 {
            let (mut lo, mut hi) = (y0, y1);
            for _ in 0..30 {
                let mid = 0.5 * (lo + hi);
                if g(mid)? > 0.0 {
                    lo = mid
                } else {
                    hi = mid
                }
            }
            return Some(0.5 * (lo + hi));
        }
        y0 = y1;
    }
    None
}

/// Ray-cast depth map (slant distance in metres, `f32::INFINITY` for sky) at
/// `cols` × `rows` samples spread over the image. With a panorama from the
/// camera position, rays above its skyline are classified as sky without
/// marching (they would otherwise run out to the maximum distance).
pub fn render_depth(
    cam: &Camera,
    terrain: &Terrain,
    cols: u32,
    rows: u32,
    ray: &RayCastOptions,
    pano: Option<&Panorama>,
) -> Vec<f32> {
    let sphere = cam.sphere();
    let (sx, sy) = (
        cam.width as f64 / cols as f64,
        cam.height as f64 / rows as f64,
    );
    (0..rows)
        .into_par_iter()
        .flat_map_iter(|r| {
            let mut s = terrain.sampler();
            (0..cols)
                .map(|c| {
                    let px = [(c as f64 + 0.5) * sx, (r as f64 + 0.5) * sy];
                    let (az, el) = az_el(&cam.pixel_to_enu_dir(px));
                    // Small slack: the bins are interpolated, the ray is exact.
                    let sky = pano
                        .and_then(|p| p.skyline_el(az))
                        .is_some_and(|s| el > s + 2e-4);
                    if sky {
                        return f32::INFINITY;
                    }
                    s.ray_cast(&sphere, az, el, ray)
                        .map_or(f32::INFINITY, |h| h.slant_distance as f32)
                })
                .collect::<Vec<_>>()
        })
        .collect()
}

fn sky_el(profiles: &[Vec<HorizonStep>]) -> Vec<f32> {
    let el = |p: &Vec<HorizonStep>| p.last().map_or(f32::NAN, |s| s.el);
    profiles.iter().chain(profiles.first()).map(el).collect()
}

fn skyline_steps(profiles: &[Vec<HorizonStep>]) -> Vec<Option<HorizonStep>> {
    profiles.iter().map(|p| p.last().copied()).collect()
}

/// Absolute angular difference between two azimuths (radians, in [0, π]).
pub fn angle_between(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(TAU);
    d.min(TAU - d)
}

/// Half-angle (radians) of the cone containing the whole image, measured
/// from the optical axis to the farthest corner.
pub fn half_diagonal_fov(cam: &Camera) -> f64 {
    let (w, h) = (cam.width as f64, cam.height as f64);
    let corners = [[0.0, 0.0], [w, 0.0], [0.0, h], [w, h]];
    let reach = corners.map(|px| {
        let (x, y) = cam.intrinsics.from_pixel(px);
        x.hypot(y)
    });
    reach.into_iter().fold(0.0, f64::max).atan()
}

/// The azimuth sector a camera can see, widened by `margin` radians.
/// Returns `None` (full circle) if the view is steep enough to wrap around.
pub fn camera_sector(cam: &Camera, margin: f64) -> Option<(f64, f64)> {
    let half = half_diagonal_fov(cam);
    // Away from the horizon, a fixed image width spans more azimuth.
    let steepest = cam.orientation.pitch.to_radians().abs() + half;
    if steepest >= 1.4 {
        return None;
    }
    let half_az = (half.tan() / steepest.cos()).atan();
    let w = half_az + margin;
    (w < std::f64::consts::PI).then(|| (cam.orientation.yaw.to_radians(), w))
}

/// Distance beyond the sea-level horizon that [`HorizonOptions::reach_for_height`] adds:
/// terrain a few km high stays visible this far past it.
const REACH_BEYOND_HORIZON_M: f64 = 100_000.0;

impl HorizonOptions {
    /// Default options restricted to what `cam` can see (plus 2°).
    pub fn for_camera(cam: &Camera) -> Self {
        Self {
            sector: camera_sector(cam, 2f64.to_radians()),
            ..Self::default()
        }
    }

    /// Raises `max_dist` for a camera `agl` metres above the ground (an aircraft sees much
    /// further): its sea-level horizon distance plus 100 km. Ground-level cameras keep the
    /// default reach.
    pub fn reach_for_height(self, agl: f64) -> Self {
        let re = geo_util::WGS84_A / (1.0 - geo_util::DEFAULT_REFRACTION_K);
        let horizon = (2.0 * re * agl.max(0.0)).sqrt();
        Self {
            max_dist: self.max_dist.max(horizon + REACH_BEYOND_HORIZON_M),
            ..self
        }
    }
}
