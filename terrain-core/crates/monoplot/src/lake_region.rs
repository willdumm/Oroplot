//! Lake-region score for pose search (experiment, docs/experiments/autocp3.md).
//!
//! Lakes are found in the DEM alone ([`LakeMap`]: connected flat cells), rendered into the
//! image for a candidate pose through the panorama's visibility profiles
//! ([`render_mask`], so nearer terrain hides them), and compared with the photo's water
//! mask by [`region_deviance`]. No shoreline pairing is needed.
//!
//! The score is a signed-distance area term. If the rendered shore is displaced by d(s)
//! from the observed one, the pixels between them (the XOR of the masks) sum to
//! `Σ_XOR distance = ½ ∫ d² ds`, so `2 Σ_XOR distance / (σ² L)` is the χ² of the shore
//! displacement with standard deviation σ and one independent sample per L px of shore.
//! Distances are measured to the *other* mask's region, so the score still has a gradient
//! when the masks do not overlap, and are capped, so water that is not in the DEM (or
//! flat ground that is not water) costs a bounded amount per pixel.

use crate::anneal::SCORE_CAP_PX;
use crate::camera::{az_el, Camera};
use crate::combo::STUDENT_NU;
use crate::horizon::Panorama;
use crate::Orientation;
use geo_util::{EnuFrame, LonLatAlt};
use nalgebra::Vector3;
use terrain::Terrain;

/// Image width (px) that [`LakeSigma`] and every distance here refer to.
pub const REF_WIDTH: f64 = 1024.0;

#[derive(Debug, Clone, Copy)]
pub struct LakeMapOptions {
    pub half_m: f64,
    pub step_m: f64,
    /// A cell is flat if its 3 × 3 neighbours differ from it by at most this (m).
    pub flat_tol_m: f64,
    /// Smallest lake (m²).
    pub min_area_m2: f64,
}

impl Default for LakeMapOptions {
    fn default() -> Self {
        Self {
            half_m: 25_000.0,
            step_m: 25.0,
            flat_tol_m: 0.25,
            min_area_m2: 15_000.0,
        }
    }
}

/// DEM-flat lakes on a local east/north grid around a point.
pub struct LakeMap {
    frame: EnuFrame,
    half_m: f64,
    step_m: f64,
    n: usize,
    cells: Vec<bool>,
    pub lakes: usize,
}

impl LakeMap {
    pub fn build(terrain: &Terrain, centre: LonLatAlt, o: &LakeMapOptions) -> Self {
        let frame = EnuFrame::new(LonLatAlt::new(centre.lon, centre.lat, 0.0));
        let n = (2.0 * o.half_m / o.step_m) as usize + 1;
        let mut s = terrain.sampler();
        let mut h = vec![f32::NAN; n * n];
        for j in 0..n {
            for i in 0..n {
                let p = frame.enu_to_geodetic(&Vector3::new(
                    i as f64 * o.step_m - o.half_m,
                    j as f64 * o.step_m - o.half_m,
                    0.0,
                ));
                h[j * n + i] = s.elevation(p.lon, p.lat).map_or(f32::NAN, |v| v as f32);
            }
        }
        let min_cells = (o.min_area_m2 / (o.step_m * o.step_m)).ceil().max(1.0) as usize;
        let (cells, lakes) = flat_regions(&h, n, o.flat_tol_m as f32, min_cells);
        Self { frame, half_m: o.half_m, step_m: o.step_m, n, cells, lakes }
    }

    pub fn is_lake(&self, lon: f64, lat: f64) -> bool {
        let p = self.frame.geodetic_to_enu(LonLatAlt::new(lon, lat, 0.0));
        let i = ((p.x + self.half_m) / self.step_m).round();
        let j = ((p.y + self.half_m) / self.step_m).round();
        let n = self.n as f64;
        i >= 0.0 && j >= 0.0 && i < n && j < n && self.cells[j as usize * self.n + i as usize]
    }
}

/// Connected flat regions of an n × n height grid with at least `min_cells` flat cells, each
/// grown by one cell where the height is within `tol` of the region's (the 3 × 3 flatness
/// test erodes the shore by a cell). Returns the mask and the number of regions.
pub fn flat_regions(h: &[f32], n: usize, tol: f32, min_cells: usize) -> (Vec<bool>, usize) {
    let mut flat = vec![false; n * n];
    for j in 1..n.saturating_sub(1) {
        for i in 1..n - 1 {
            let c = h[j * n + i];
            flat[j * n + i] = (j - 1..=j + 1)
                .all(|y| (i - 1..=i + 1).all(|x| (h[y * n + x] - c).abs() <= tol));
        }
    }
    let mut out = vec![false; n * n];
    let mut seen = vec![false; n * n];
    let mut lakes = 0;
    for start in 0..n * n {
        if !flat[start] || seen[start] {
            continue;
        }
        // A region stays at its first cell's level: a gently sloping valley floor is flat
        // between neighbours but not across, and breaks up into small pieces.
        let level = h[start];
        let (mut comp, mut k) = (vec![start], 0);
        seen[start] = true;
        while k < comp.len() {
            let c = comp[k];
            k += 1;
            for q in [c - 1, c + 1, c - n, c + n] {
                if flat[q] && !seen[q] && (h[q] - level).abs() <= tol {
                    seen[q] = true;
                    comp.push(q);
                }
            }
        }
        if comp.len() < min_cells {
            continue;
        }
        lakes += 1;
        for c in comp {
            for dy in [0, n, 2 * n] {
                for dx in 0..3 {
                    let q = c - n - 1 + dy + dx;
                    out[q] |= (h[q] - level).abs() <= tol;
                }
            }
        }
    }
    (out, lakes)
}

/// The lakes seen by `cam`, on a `cols × rows` pixel grid, from the panorama's visibility
/// profiles (rendered at the camera's position): the first profile step at or above the
/// pixel's elevation angle is the terrain it hits.
pub fn render_mask(cam: &Camera, pano: &Panorama, lakes: &LakeMap, cols: usize, rows: usize) -> Vec<bool> {
    render_mask_ranges(cam, pano, lakes, cols, rows).0
}

/// [`render_mask`] and the horizontal distance (m) of the terrain in each cell (infinite for
/// sky, and zero for ground nearer than the panorama starts).
pub fn render_mask_ranges(
    cam: &Camera,
    pano: &Panorama,
    lakes: &LakeMap,
    cols: usize,
    rows: usize,
) -> (Vec<bool>, Vec<f32>) {
    let (sx, sy) = (cam.width as f64 / cols as f64, cam.height as f64 / rows as f64);
    let origin = pano.origin();
    let o = lakes.frame.geodetic_to_enu(LonLatAlt::new(origin.lon, origin.lat, 0.0));
    let mut out = vec![false; cols * rows];
    let mut range = vec![f32::INFINITY; cols * rows];
    if lakes.lakes == 0 {
        return (out, range);
    }
    let n = lakes.n as f64;
    for r in 0..rows {
        for c in 0..cols {
            let (az, el) = az_el(&cam.pixel_to_enu_dir([(c as f64 + 0.5) * sx, (r as f64 + 0.5) * sy]));
            let bins = pano.bins as f64;
            let b = ((az.rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU * bins).round() as usize) % pano.bins;
            let p = pano.profile(b);
            let k = p.partition_point(|s| (s.el as f64) < el);
            if k == p.len() {
                continue;
            }
            let d = if k == 0 {
                // Nearer than the panorama starts: level ground from its first step inwards.
                if p[0].el >= 0.0 {
                    range[r * cols + c] = 0.0;
                    continue;
                }
                p[0].d as f64 * (p[0].el as f64).tan() / el.tan()
            } else {
                let (a, z) = (p[k - 1], p[k]);
                let t = ((el - a.el as f64) / (z.el - a.el).max(1e-9) as f64).clamp(0.0, 1.0);
                // A jump between steps is an occlusion: the ray hits the far side of it.
                let gap = (z.d - a.d) > (0.01 * a.d).max(5.0);
                if gap { z.d as f64 } else { a.d as f64 + t * (z.d - a.d) as f64 }
            };
            range[r * cols + c] = d as f32;
            // Flat-earth position: within the map's 25 km the error is under a cell.
            let i = ((o.x + d * az.sin() + lakes.half_m) / lakes.step_m).round();
            let j = ((o.y + d * az.cos() + lakes.half_m) / lakes.step_m).round();
            if i >= 0.0 && j >= 0.0 && i < n && j < n {
                out[r * cols + c] = lakes.cells[j as usize * lakes.n + i as usize];
            }
        }
    }
    (out, range)
}

/// Exact Euclidean distance (cells) from each cell to the nearest `true` cell
/// (`f32::INFINITY` everywhere if there is none).
pub fn distance_to(mask: &[bool], cols: usize, rows: usize) -> Vec<f32> {
    let mut d: Vec<f32> = mask.iter().map(|m| if *m { 0.0 } else { 1e12 }).collect();
    let len = cols.max(rows);
    let (mut f, mut v, mut z) = (vec![0f32; len], vec![0usize; len], vec![0f32; len + 1]);
    let mut line = |d: &mut [f32], start: usize, stride: usize, n: usize| {
        for q in 0..n {
            f[q] = d[start + q * stride];
        }
        let mut k = 0;
        v[0] = 0;
        z[0] = f32::NEG_INFINITY;
        z[1] = f32::INFINITY;
        for q in 1..n {
            loop {
                let p = v[k];
                let s = ((f[q] + (q * q) as f32) - (f[p] + (p * p) as f32)) / (2.0 * (q - p) as f32);
                if s <= z[k] && k > 0 {
                    k -= 1;
                } else {
                    // s <= z[0] = -inf never happens, so k = 0 always ends here.
                    k += 1;
                    v[k] = q;
                    z[k] = s;
                    z[k + 1] = f32::INFINITY;
                    break;
                }
            }
        }
        let mut k = 0;
        for q in 0..n {
            while z[k + 1] < q as f32 {
                k += 1;
            }
            let dq = q as f32 - v[k] as f32;
            d[start + q * stride] = dq * dq + f[v[k]];
        }
    };
    for c in 0..cols {
        line(&mut d, c, cols, rows);
    }
    for r in 0..rows {
        line(&mut d, r * cols, 1, cols);
    }
    d.iter().map(|v| if *v > 1e11 { f32::INFINITY } else { v.sqrt() }).collect()
}

/// Noise model of the lake term, in pixels of a [`REF_WIDTH`]-px-wide image.
#[derive(Debug, Clone, Copy)]
pub struct LakeSigma {
    /// Standard deviation of the shore position (segmentation and DEM).
    pub shore_px: f64,
    /// Shore length per independent sample.
    pub corr_px: f64,
    /// Distance cap.
    pub cap_px: f64,
    /// Error (m) of the camera's height above the lake (DEM level and ground): a shore at
    /// range d moves by about `focal · height_m / d` px, so near lakes count for little.
    pub height_m: f64,
}

impl Default for LakeSigma {
    fn default() -> Self {
        Self { shore_px: 4.0, corr_px: 30.0, cap_px: 40.0, height_m: 0.0 }
    }
}

/// The observed water mask on the score grid, with its distance map.
pub struct Observed {
    pub cols: usize,
    pub rows: usize,
    pub mask: Vec<bool>,
    dist: Vec<f32>,
}

impl Observed {
    pub fn new(mask: Vec<bool>, cols: usize, rows: usize) -> Self {
        assert_eq!(mask.len(), cols * rows);
        let dist = distance_to(&mask, cols, rows);
        Self { cols, rows, mask, dist }
    }

    /// Length of the mask's boundary inside the image (px, [`REF_WIDTH`] wide): cell edges
    /// between water and land, times π/4 for their staircase.
    pub fn shore_len(&self) -> f64 {
        let (c, r) = (self.cols, self.rows);
        let mut n = 0;
        for k in 0..c * r {
            n += (k % c + 1 < c && self.mask[k] != self.mask[k + 1]) as usize;
            n += (k + c < c * r && self.mask[k] != self.mask[k + c]) as usize;
        }
        n as f64 * REF_WIDTH / c as f64 * std::f64::consts::FRAC_PI_4
    }

    pub fn fraction(&self) -> f64 {
        self.mask.iter().filter(|m| **m).count() as f64 / self.mask.len().max(1) as f64
    }
}

/// χ²-like cost of a rendered mask against the observed one (see the module docs).
pub fn region_deviance(obs: &Observed, rendered: &[bool], s: &LakeSigma) -> f64 {
    ranged_deviance(obs, rendered, None, s)
}

/// [`region_deviance`] with the shore variance widened at short range: `ranges` is the
/// distance of the terrain in each cell and the focal length (px, [`REF_WIDTH`] wide).
pub fn ranged_deviance(obs: &Observed, rendered: &[bool], ranges: Option<(&[f32], f64)>, s: &LakeSigma) -> f64 {
    let var0 = s.shore_px * s.shore_px;
    let cell = REF_WIDTH / obs.cols as f64;
    let mut sum = 0.0;
    let mut ren_dist: Option<Vec<f32>> = None;
    for k in 0..rendered.len() {
        let d = match (rendered[k], obs.mask[k]) {
            (true, false) => obs.dist[k],
            (false, true) => ren_dist.get_or_insert_with(|| distance_to(rendered, obs.cols, obs.rows))[k],
            _ => continue,
        };
        let d = (d as f64 * cell).min(s.cap_px);
        sum += match ranges {
            Some((r, f)) if s.height_m > 0.0 => d / (var0 + (f * s.height_m / (r[k] as f64).max(1.0)).powi(2)),
            _ => d / var0,
        };
    }
    2.0 * sum * cell * cell / s.corr_px
}

/// Intersection over union (1 if both are empty).
pub fn iou(a: &[bool], b: &[bool]) -> f64 {
    let (mut i, mut u) = (0usize, 0usize);
    for (x, y) in a.iter().zip(b) {
        i += (*x && *y) as usize;
        u += (*x || *y) as usize;
    }
    if u == 0 { 1.0 } else { i as f64 / u as f64 }
}

/// Noise model of the skyline term, in pixels of a [`REF_WIDTH`]-px-wide image.
#[derive(Debug, Clone, Copy)]
pub struct SkySigma {
    pub px: f64,
    /// Effective number of independent points per observed point.
    pub neff: f64,
}

impl Default for SkySigma {
    fn default() -> Self {
        Self { px: 2.5, neff: 0.2 }
    }
}

/// Student-t deviance of the skyline's angular misfit (elevation difference × focal length).
pub fn sky_deviance(cam: &Camera, pano: &Panorama, skyline: &[[f64; 2]], s: &SkySigma) -> f64 {
    let scale = cam.intrinsics.fy * REF_WIDTH / cam.width as f64;
    skyline
        .iter()
        .map(|q| {
            let (az, el) = az_el(&cam.pixel_to_enu_dir(*q));
            let r = pano.skyline_el(az).map_or(SCORE_CAP_PX, |e| (el - e) * scale);
            (STUDENT_NU + 1.0) * (r * r / (STUDENT_NU * s.px * s.px)).ln_1p()
        })
        .sum::<f64>()
        * s.neff
}

/// Orientation minimising `cost` near `start`: the best of `yaws` (offsets, degrees), then
/// Nelder–Mead in yaw, pitch and roll with initial steps `step` (degrees).
pub fn fit_orientation(
    start: &Camera,
    yaws: &[f64],
    step: [f64; 3],
    iters: usize,
    cost: &dyn Fn(&Camera) -> f64,
) -> (Camera, f64) {
    let o = start.orientation;
    let at = |x: &[f64; 3]| start.with_pose(start.position, Orientation::new(x[0], x[1], x[2]));
    let f = |x: &[f64; 3]| cost(&at(x));
    let mut best = ([o.yaw, o.pitch, o.roll], f64::INFINITY);
    for dy in yaws {
        let x = [o.yaw + dy, o.pitch, o.roll];
        let v = f(&x);
        if v < best.1 {
            best = (x, v);
        }
    }
    let mut s = vec![best];
    for k in 0..3 {
        let mut x = best.0;
        x[k] += step[k];
        s.push((x, f(&x)));
    }
    for _ in 0..iters {
        s.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut c = [0.0; 3];
        for v in &s[..3] {
            for k in 0..3 {
                c[k] += v.0[k] / 3.0;
            }
        }
        let along = |t: f64| -> [f64; 3] { std::array::from_fn(|k| c[k] + t * (s[3].0[k] - c[k])) };
        let xr = along(-1.0);
        let fr = f(&xr);
        if fr < s[0].1 {
            let xe = along(-2.0);
            let fe = f(&xe);
            s[3] = if fe < fr { (xe, fe) } else { (xr, fr) };
        } else if fr < s[2].1 {
            s[3] = (xr, fr);
        } else {
            let xc = along(if fr < s[3].1 { -0.5 } else { 0.5 });
            let fc = f(&xc);
            if fc < s[3].1.min(fr) {
                s[3] = (xc, fc);
            } else {
                let b = s[0].0;
                for v in s.iter_mut().skip(1) {
                    v.0 = std::array::from_fn(|k| b[k] + 0.5 * (v.0[k] - b[k]));
                    v.1 = f(&v.0);
                }
            }
        }
    }
    s.sort_by(|a, b| a.1.total_cmp(&b.1));
    (at(&s[0].0), s[0].1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::horizon::HorizonOptions;
    use crate::Intrinsics;
    use terrain::synthetic::terrain_from_fn;

    #[test]
    fn height_error_discounts_near_lakes_only() {
        let (w, h) = (64, 32);
        let half = |r0: usize| (0..w * h).map(|k| k / w >= r0).collect::<Vec<bool>>();
        let obs = Observed::new(half(16), w, h);
        let ren = half(18);
        let s = LakeSigma { height_m: 5.0, ..LakeSigma::default() };
        let at = |d: f32| ranged_deviance(&obs, &ren, Some((&vec![d; w * h], 900.0)), &s);
        let plain = region_deviance(&obs, &ren, &s);
        assert!((at(1e6) / plain - 1.0).abs() < 1e-3);
        // At 1125 m the height term equals the 4 px shore error: half the cost.
        assert!((at(1125.0) / plain - 0.5).abs() < 1e-3);
        assert!(at(50.0) < 0.01 * plain);
    }

    #[test]
    fn distance_transform_matches_brute_force() {
        let (w, h) = (23, 17);
        let m: Vec<bool> = (0..w * h).map(|i| (i * 7919) % 41 == 0).collect();
        let d = distance_to(&m, w, h);
        for y in 0..h {
            for x in 0..w {
                let b = (0..w * h)
                    .filter(|i| m[*i])
                    .map(|i| ((i % w) as f32 - x as f32).hypot((i / w) as f32 - y as f32))
                    .fold(f32::INFINITY, f32::min);
                assert!((d[y * w + x] - b).abs() < 1e-3);
            }
        }
        assert!(distance_to(&vec![false; w * h], w, h).iter().all(|v| v.is_infinite()));
    }

    #[test]
    fn flat_regions_keep_lakes_and_drop_slopes() {
        let n = 40;
        let h: Vec<f32> = (0..n * n)
            .map(|k| {
                let (x, y) = ((k % n) as f32, (k / n) as f32);
                if (10.0..25.0).contains(&x) && (10.0..20.0).contains(&y) { 500.0 } else { 520.0 + 2.0 * x }
            })
            .collect();
        let (m, lakes) = flat_regions(&h, n, 0.25, 20);
        assert_eq!(lakes, 1);
        // Grown back to the full 15 × 10 lake, and nothing else.
        assert_eq!(m.iter().filter(|v| **v).count(), 150);
        // A 0.2 m/cell slope is flat between neighbours but has no level.
        let slope: Vec<f32> = (0..n * n).map(|k| 0.2 * (k % n) as f32).collect();
        assert_eq!(flat_regions(&slope, n, 0.25, 200).1, 0);
    }

    fn band(cols: usize, rows: usize, r0: usize, r1: usize) -> Vec<bool> {
        (0..cols * rows).map(|k| (r0..r1).contains(&(k / cols))).collect()
    }

    #[test]
    fn deviance_is_the_chi2_of_a_shore_shift_and_has_a_gradient_without_overlap() {
        let (c, r) = (128, 96); // 8 px cells
        let obs = Observed::new(band(c, r, 40, 70), c, r);
        let s = LakeSigma { shore_px: 4.0, corr_px: 32.0, cap_px: 1e9, height_m: 0.0 };
        assert_eq!(region_deviance(&obs, &obs.mask, &s), 0.0);
        // Top shore lowered by 3 cells = 24 px over 1024 px of shore: 32 samples of (24/4)².
        // The discrete distances 1 + 2 + 3 cells stand for ½·3².
        let got = region_deviance(&obs, &band(c, r, 43, 70), &s);
        let want = 32.0 * 36.0 * (6.0 / 4.5);
        assert!((got / want - 1.0).abs() < 1e-6, "{got} {want}");
        // No overlap: closer is still cheaper.
        let far = region_deviance(&obs, &band(c, r, 0, 10), &s);
        let nearer = region_deviance(&obs, &band(c, r, 10, 20), &s);
        assert!(nearer < far);
        // An empty rendering costs the cap per observed pixel (finite).
        let capped = LakeSigma { cap_px: 40.0, ..s };
        assert!(region_deviance(&obs, &vec![false; c * r], &capped).is_finite());
    }

    /// A lake 1–2 km north at 500 m, ground rising away from it, a wall at 0.6 km hiding its west half.
    fn scene(wall: bool) -> (Terrain, Camera) {
        let o = LonLatAlt::new(8.0, 46.0, 560.0);
        let f = EnuFrame::new(LonLatAlt::new(8.0, 46.0, 0.0));
        let t = terrain_from_fn(
            move |lon, lat| {
                let p = f.geodetic_to_enu(LonLatAlt::new(lon, lat, 0.0));
                if (-600.0..600.0).contains(&p.x) && (1000.0..2000.0).contains(&p.y) {
                    500.0
                } else if wall && p.x < 0.0 && (550.0..650.0).contains(&p.y) {
                    600.0 + 0.05 * p.x.abs() as f32
                } else {
                    let away = (p.x.abs() - 600.0).max(p.y - 2000.0).max(1000.0 - p.y) as f32;
                    501.0 + 0.04 * away + if p.y > 2500.0 { 150.0 } else { 0.0 }
                }
            },
            13,
        );
        let cam = Camera::new(o, Orientation::new(0.0, -3.0, 0.0), Intrinsics::pinhole(500.0, 500.0, 320.0, 240.0), 640, 480);
        (t, cam)
    }

    #[test]
    fn rendered_lake_respects_occlusion_and_level() {
        let opts = LakeMapOptions { half_m: 3000.0, ..LakeMapOptions::default() };
        let masks: Vec<Vec<bool>> = [false, true]
            .iter()
            .map(|w| {
                let (t, cam) = scene(*w);
                let lm = LakeMap::build(&t, cam.position, &opts);
                assert_eq!(lm.lakes, 1);
                let pano = Panorama::render(&t, cam.position, cam.refraction_k, &HorizonOptions::for_camera(&cam));
                render_mask(&cam, &pano, &lm, 160, 120)
            })
            .collect();
        let west = |m: &[bool]| (0..160 * 120).filter(|k| m[*k] && k % 160 < 75).count();
        let east = |m: &[bool]| (0..160 * 120).filter(|k| m[*k] && k % 160 > 85).count();
        assert!(west(&masks[0]) > 100 && east(&masks[0]) > 100);
        assert_eq!(west(&masks[1]), 0);
        assert!(east(&masks[1]) as f64 > 0.95 * east(&masks[0]) as f64);
        // Near and far shore rows: depression 60/1000 and 60/2000 rad below the horizon.
        let (_, cam) = scene(false);
        let row = |d: f64| {
            let p = cam.frame().enu_to_geodetic(&Vector3::new(0.0, d, 0.0));
            cam.project(LonLatAlt::new(p.lon, p.lat, 500.0)).unwrap()[1] / 4.0
        };
        let rows: Vec<usize> = (0..120).filter(|r| masks[0][r * 160 + 80]).collect();
        assert!((rows[0] as f64 - row(2000.0)).abs() < 1.6, "{rows:?} {}", row(2000.0));
        assert!((*rows.last().unwrap() as f64 - row(1000.0)).abs() < 1.6, "{rows:?} {}", row(1000.0));
    }

    #[test]
    fn orientation_fit_recovers_a_yaw_and_pitch_error_from_the_lake() {
        let (t, cam) = scene(false);
        let lm = LakeMap::build(&t, cam.position, &LakeMapOptions { half_m: 3000.0, ..LakeMapOptions::default() });
        let pano = Panorama::render(&t, cam.position, cam.refraction_k, &HorizonOptions { sector: None, ..HorizonOptions::default() });
        let obs = Observed::new(render_mask(&cam, &pano, &lm, 160, 120), 160, 120);
        let s = LakeSigma::default();
        assert!(obs.fraction() > 0.02, "{}", obs.fraction());
        let start = cam.with_pose(cam.position, Orientation::new(3.3, -2.2, 0.4));
        let yaws: Vec<f64> = (-6..=6).map(|k| k as f64).collect();
        let (fit, c) = fit_orientation(&start, &yaws, [0.5, 0.5, 0.5], 60, &|q| {
            region_deviance(&obs, &render_mask(q, &pano, &lm, 160, 120), &s)
        });
        assert!(c < 1.0, "{c}");
        let d = (fit.orientation.yaw + 180.0).rem_euclid(360.0) - 180.0;
        // A cell is 0.46° wide, and yaw trades against roll within it.
        assert!(d.abs() < 0.8 && (fit.orientation.pitch + 3.0).abs() < 0.2, "{:?}", fit.orientation);
    }
}
