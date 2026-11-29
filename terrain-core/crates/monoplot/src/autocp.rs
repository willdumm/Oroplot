//! Automatic control points from rendered occlusion contours (docs/experiments/autocp.md).
//!
//! At the current pose estimate, the panorama's ridge points (silhouette edges with a depth
//! jump behind them, the skyline included) are projected into the image and linked into
//! contours. Each contour is cut into short segments, and every segment is slid over a window
//! of 2D shifts against an edge map of the photo (an oriented chamfer score: edge strength
//! times |cos| between the segment's normal and the image gradient). A segment whose best
//! shift is clearly better than any other shift outside a small radius gives one control
//! point: the shifted pixel of its middle point and that point's 3D position on the DEM.
//! Straight segments slide along themselves (the aperture problem) and are rejected by the
//! same test.
//!
//! The search window grows with the expected parallax: a ridge at distance `d` moves by
//! about `f · σ_pos / d` pixels when the camera moves by `σ_pos`, plus `f · σ_ang` for the
//! orientation error.
//!
//! [`refine_with_autocp`] alternates detection and the existing solve
//! ([`crate::solve::solve`] with the position free).

use crate::camera::{az_el_to_enu, Camera};
use crate::horizon::{HorizonOptions, Panorama};
use crate::solve::{solve, ControlPoint, PoseSigma, PositionMode, SolveInput, SolveOptions, SolvedCamera};
use geo_util::{EnuFrame, LonLatAlt};
use nalgebra::Vector3;
use terrain::Terrain;

/// Spread (px) of the thinned edges in [`EdgeMap`] strength.
const THIN_SPREAD_PX: f64 = 1.2;

/// A per-pixel edge map: strength in [0, 1] and the unit gradient direction.
#[derive(Debug, Clone)]
pub struct EdgeMap {
    pub width: usize,
    pub height: usize,
    strength: Vec<f32>,
    nx: Vec<f32>,
    ny: Vec<f32>,
}

/// Separable Gaussian blur (clamped borders).
fn blur(w: usize, h: usize, src: &[f32], sigma: f64) -> Vec<f32> {
    if sigma <= 0.0 {
        return src.to_vec();
    }
    let r = (3.0 * sigma).ceil() as isize;
    let k: Vec<f32> = (-r..=r)
        .map(|i| (-(i * i) as f64 / (2.0 * sigma * sigma)).exp() as f32)
        .collect();
    let ks: f32 = k.iter().sum();
    let mut tmp = vec![0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut s = 0.0;
            for (j, kv) in k.iter().enumerate() {
                let xx = (x as isize + j as isize - r).clamp(0, w as isize - 1) as usize;
                s += kv * src[y * w + xx];
            }
            tmp[y * w + x] = s / ks;
        }
    }
    let mut out = vec![0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut s = 0.0;
            for (j, kv) in k.iter().enumerate() {
                let yy = (y as isize + j as isize - r).clamp(0, h as isize - 1) as usize;
                s += kv * tmp[yy * w + x];
            }
            out[y * w + x] = s / ks;
        }
    }
    out
}

impl EdgeMap {
    /// Sobel gradient of a scalar image (blurred by `blur_sigma` px first). Strength is the
    /// gradient magnitude divided by its `norm_quantile` quantile and clamped to 1, or, with
    /// `abs_threshold`, the magnitude divided by that threshold and clamped.
    pub fn from_field(
        width: usize,
        height: usize,
        field: &[f32],
        blur_sigma: f64,
        norm_quantile: f64,
        abs_threshold: Option<f32>,
    ) -> Self {
        assert_eq!(field.len(), width * height);
        let f = blur(width, height, field, blur_sigma);
        let at = |x: usize, y: usize| f[y * width + x];
        let n = width * height;
        let (mut mag, mut nx, mut ny) = (vec![0f32; n], vec![0f32; n], vec![0f32; n]);
        for y in 1..height.saturating_sub(1) {
            for x in 1..width.saturating_sub(1) {
                let gx = (at(x + 1, y - 1) + 2.0 * at(x + 1, y) + at(x + 1, y + 1))
                    - (at(x - 1, y - 1) + 2.0 * at(x - 1, y) + at(x - 1, y + 1));
                let gy = (at(x - 1, y + 1) + 2.0 * at(x, y + 1) + at(x + 1, y + 1))
                    - (at(x - 1, y - 1) + 2.0 * at(x, y - 1) + at(x + 1, y - 1));
                let m = gx.hypot(gy);
                let i = y * width + x;
                mag[i] = m;
                if m > 0.0 {
                    nx[i] = gx / m;
                    ny[i] = gy / m;
                }
            }
        }
        let scale = match abs_threshold {
            Some(t) => t,
            None => {
                let mut v: Vec<f32> = mag.iter().copied().filter(|m| *m > 0.0).collect();
                if v.is_empty() {
                    1.0
                } else {
                    let k = ((v.len() - 1) as f64 * norm_quantile) as usize;
                    *v.select_nth_unstable_by(k, f32::total_cmp).1
                }
            }
        };
        Self::thin_and_spread(width, height, &mag, nx, ny, scale)
    }

    /// Non-maximum suppression of `mag` along the unit normals (`nx`, `ny`), strength
    /// min(1, mag / scale) on the surviving pixels, then a small renormalised spread.
    fn thin_and_spread(width: usize, height: usize, mag: &[f32], nx: Vec<f32>, ny: Vec<f32>, scale: f32) -> Self {
        let n = width * height;
        // Thin edges to one pixel (non-maximum suppression along the gradient), then spread
        // them by a small Gaussian renormalised so that a straight thin line peaks near 1:
        // the score then has a sharp, unclamped peak at the right shift instead of a plateau.
        let mut thin = vec![0f32; n];
        for y in 1..height.saturating_sub(1) {
            for x in 1..width.saturating_sub(1) {
                let i = y * width + x;
                let m = mag[i];
                if m <= 0.0 {
                    continue;
                }
                let (sx, sy) = (nx[i].round() as isize, ny[i].round() as isize);
                let j = |dx: isize, dy: isize| {
                    mag[(y as isize + dy) as usize * width + (x as isize + dx) as usize]
                };
                if m >= j(sx, sy) && m >= j(-sx, -sy) {
                    thin[i] = (m / scale.max(1e-12)).min(1.0);
                }
            }
        }
        let s = THIN_SPREAD_PX;
        let gain = ((2.0 * std::f64::consts::PI).sqrt() * s) as f32;
        let strength = blur(width, height, &thin, s).into_iter().map(|v| (v * gain).min(1.0)).collect();
        Self {
            width,
            height,
            strength,
            nx,
            ny,
        }
    }

    /// Edge map of an sRGB photo (row-major, 3 bytes per pixel): luma gradient after a
    /// 1.5 px blur, normalised by its 95th percentile.
    pub fn from_rgb(width: usize, height: usize, rgb: &[u8]) -> Self {
        Self::from_rgb_blur(width, height, rgb, 1.5)
    }

    /// [`EdgeMap::from_rgb`] with a chosen pre-blur (px).
    pub fn from_rgb_blur(width: usize, height: usize, rgb: &[u8], blur_sigma: f64) -> Self {
        let gray: Vec<f32> = rgb
            .chunks_exact(3)
            .map(|p| 0.299 * p[0] as f32 + 0.587 * p[1] as f32 + 0.114 * p[2] as f32)
            .collect();
        Self::from_field(width, height, &gray, blur_sigma, 0.95, None)
    }

    /// Edge map of a ridge-like edge probability map (a learned edge detector's output, in
    /// [0, 1]): blurred by `blur_sigma`, the edge normal is the Hessian eigenvector across
    /// the ridge (most negative curvature), the map is thinned along it, and the strength is
    /// the probability over its `norm_quantile` quantile (of pixels above 0.05), clamped to 1.
    pub fn from_ridge(width: usize, height: usize, prob: &[f32], blur_sigma: f64, norm_quantile: f64) -> Self {
        assert_eq!(prob.len(), width * height);
        let p = blur(width, height, prob, blur_sigma);
        let at = |x: usize, y: usize| p[y * width + x];
        let n = width * height;
        let (mut nx, mut ny) = (vec![0f32; n], vec![0f32; n]);
        for y in 1..height.saturating_sub(1) {
            for x in 1..width.saturating_sub(1) {
                let c = at(x, y);
                let hxx = at(x + 1, y) - 2.0 * c + at(x - 1, y);
                let hyy = at(x, y + 1) - 2.0 * c + at(x, y - 1);
                let hxy = 0.25 * (at(x + 1, y + 1) - at(x + 1, y - 1) - at(x - 1, y + 1) + at(x - 1, y - 1));
                // theta points along the larger eigenvalue's eigenvector (along a bright
                // ridge); the normal is perpendicular to it.
                let (s, co) = (0.5 * (2.0 * hxy).atan2(hxx - hyy)).sin_cos();
                let i = y * width + x;
                nx[i] = -s;
                ny[i] = co;
            }
        }
        let mut v: Vec<f32> = p.iter().copied().filter(|m| *m > 0.05).collect();
        let scale = if v.is_empty() {
            1.0
        } else {
            let k = ((v.len() - 1) as f64 * norm_quantile) as usize;
            *v.select_nth_unstable_by(k, f32::total_cmp).1
        };
        Self::thin_and_spread(width, height, &p, nx, ny, scale)
    }

    /// Agreement with a reference map of the same size (diagnostic): (recall, precision).
    /// Recall is the mean of this map's best strength within `radius` px of the reference's
    /// edge centres (strength ≥ 0.9); precision is the same with the roles swapped.
    pub fn agreement(&self, reference: &EdgeMap, radius: usize) -> (f64, f64) {
        assert_eq!((self.width, self.height), (reference.width, reference.height));
        let near_max = |m: &EdgeMap, i: usize| {
            let (x, y) = (i % m.width, i / m.width);
            let mut best = 0f32;
            for yy in y.saturating_sub(radius)..(y + radius + 1).min(m.height) {
                for xx in x.saturating_sub(radius)..(x + radius + 1).min(m.width) {
                    best = best.max(m.strength[yy * m.width + xx]);
                }
            }
            best as f64
        };
        let mean_at = |centres: &EdgeMap, other: &EdgeMap| {
            let (mut s, mut n) = (0.0, 0usize);
            for (i, v) in centres.strength.iter().enumerate() {
                if *v >= 0.9 {
                    s += near_max(other, i);
                    n += 1;
                }
            }
            if n == 0 {
                f64::NAN
            } else {
                s / n as f64
            }
        };
        (mean_at(reference, self), mean_at(self, reference))
    }

    /// Bilinear resample of a row-major scalar map to `width` × `height` (pixel centres
    /// aligned).
    pub fn resample(src_w: usize, src_h: usize, src: &[f32], width: usize, height: usize) -> Vec<f32> {
        let (sx, sy) = (src_w as f64 / width as f64, src_h as f64 / height as f64);
        let mut out = vec![0f32; width * height];
        for y in 0..height {
            let fy = ((y as f64 + 0.5) * sy - 0.5).clamp(0.0, (src_h - 1) as f64);
            let (y0, ty) = (fy.floor() as usize, (fy - fy.floor()) as f32);
            let y1 = (y0 + 1).min(src_h - 1);
            for x in 0..width {
                let fx = ((x as f64 + 0.5) * sx - 0.5).clamp(0.0, (src_w - 1) as f64);
                let (x0, tx) = (fx.floor() as usize, (fx - fx.floor()) as f32);
                let x1 = (x0 + 1).min(src_w - 1);
                let a = src[y0 * src_w + x0] * (1.0 - tx) + src[y0 * src_w + x1] * tx;
                let b = src[y1 * src_w + x0] * (1.0 - tx) + src[y1 * src_w + x1] * tx;
                out[y * width + x] = a * (1.0 - ty) + b * ty;
            }
        }
        out
    }

    /// (strength, nx, ny) at the nearest pixel, `None` outside the image.
    fn at(&self, x: f64, y: f64) -> Option<(f32, f32, f32)> {
        if x < 0.0 || y < 0.0 {
            return None;
        }
        let (xi, yi) = (x as usize, y as usize);
        (xi < self.width && yi < self.height).then(|| {
            let i = yi * self.width + xi;
            (self.strength[i], self.nx[i], self.ny[i])
        })
    }

    /// Mean oriented chamfer score of points with unit normals, shifted by (dx, dy).
    fn score(&self, pts: &[[f64; 2]], normals: &[[f64; 2]], dx: f64, dy: f64) -> f64 {
        let mut s = 0.0;
        for (p, n) in pts.iter().zip(normals) {
            if let Some((e, gx, gy)) = self.at(p[0] + dx, p[1] + dy) {
                s += e as f64 * (n[0] * gx as f64 + n[1] * gy as f64).abs();
            }
        }
        s / pts.len() as f64
    }
}

/// A projected ridge point of the rendered view.
#[derive(Debug, Clone, Copy)]
pub struct ContourPoint {
    pub px: [f64; 2],
    pub az: f64,
    pub el: f64,
    /// Ground distance from the camera (m).
    pub d: f64,
    /// The last ridge of its azimuth bin (the skyline).
    pub skyline: bool,
}

/// Links the panorama's ridge points, projected through `cam`, into image contours: a point
/// continues a contour from one of the previous two bins if it is within `link_px` pixels
/// and its distance is within 25%.
pub fn rendered_contours(cam: &Camera, pano: &Panorama, link_px: f64) -> Vec<Vec<ContourPoint>> {
    let ridges = pano.ridges();
    let mut bins: Vec<Vec<ContourPoint>> = Vec::new();
    let mut last_az = f64::NAN;
    for r in &ridges {
        if r.az != last_az {
            bins.push(Vec::new());
            last_az = r.az;
        }
        let Some(px) = cam.enu_dir_to_pixel(&az_el_to_enu(r.az, r.el)) else {
            continue;
        };
        if !cam.in_frame(px) {
            continue;
        }
        bins.last_mut().unwrap().push(ContourPoint {
            px,
            az: r.az,
            el: r.el,
            d: r.d,
            skyline: false,
        });
    }
    // The skyline is the farthest ridge of each bin (marked before frame culling would be
    // better, but a culled skyline is not in the image anyway).
    for b in &mut bins {
        if let Some(far) = b.iter_mut().max_by(|a, c| a.d.total_cmp(&c.d)) {
            far.skyline = true;
        }
    }
    let mut done: Vec<Vec<ContourPoint>> = Vec::new();
    // Open contours with the bin index of their last point.
    let mut open: Vec<(usize, Vec<ContourPoint>)> = Vec::new();
    for (bi, b) in bins.iter().enumerate() {
        let mut taken = vec![false; open.len()];
        let mut next: Vec<(usize, Vec<ContourPoint>)> = Vec::new();
        for p in b {
            let best = open
                .iter()
                .enumerate()
                // A taken contour has been moved into `next` (and left empty here).
                .filter(|(i, (lb, c))| {
                    !taken[*i]
                        && bi - lb <= 2
                        && (p.d / c.last().unwrap().d).ln().abs() < 0.25f64.ln_1p()
                })
                .map(|(i, (_, c))| {
                    let q = c.last().unwrap();
                    (i, (p.px[0] - q.px[0]).hypot(p.px[1] - q.px[1]))
                })
                .filter(|(_, dist)| *dist < link_px)
                .min_by(|a, c| a.1.total_cmp(&c.1));
            match best {
                Some((i, _)) => {
                    taken[i] = true;
                    let mut c = std::mem::take(&mut open[i].1);
                    c.push(*p);
                    next.push((bi, c));
                }
                None => next.push((bi, vec![*p])),
            }
        }
        for (i, (lb, c)) in open.into_iter().enumerate() {
            if taken[i] {
                continue;
            }
            if bi - lb <= 2 {
                next.push((lb, c));
            } else {
                done.push(c);
            }
        }
        open = next;
    }
    done.extend(open.into_iter().map(|(_, c)| c));
    done.retain(|c| c.len() >= 2);
    done
}

#[derive(Debug, Clone, Copy)]
pub struct AutoCpOptions {
    /// Segment length along a contour (px).
    pub segment_px: f64,
    /// Minimum points in a segment.
    pub min_points: usize,
    /// Expected camera position error (m) that sets the parallax part of the search window.
    pub position_sigma_m: f64,
    /// Expected orientation error (degrees) that sets the rotation part of the window.
    pub angle_sigma_deg: f64,
    /// Search window half-width bounds (px).
    pub min_shift_px: f64,
    pub max_shift_px: f64,
    /// Minimum best score (mean oriented edge strength, 0–1).
    pub min_score: f64,
    /// Maximum ratio of the best score outside `peak_radius_px` to the best score.
    pub max_peak_ratio: f64,
    pub peak_radius_px: f64,
    /// Ridges nearer than this (m) are skipped: DEM error dominates there.
    pub min_distance_m: f64,
    /// Skip segments within this distance (px) of the image border.
    pub margin_px: f64,
    /// Use the skyline segments too.
    pub skyline: bool,
    /// Hypothesise and verify: pick the camera displacement and image shift under which the
    /// segments' edge scores agree best, then keep the segments that match there (false:
    /// every segment on its own, with a ratio test).
    pub consistent: bool,
    /// Displacement hypotheses: a horizontal grid of this radius and step (m), at the
    /// estimate's height above the DEM.
    pub hyp_radius_m: f64,
    pub hyp_step_m: f64,
    /// Verification: the segment's best score within `snap_px` of the predicted shift must
    /// be at least `min_score`, and no score within `verify_radius_px` may exceed it by more
    /// than `verify_max_ratio`.
    pub snap_px: f64,
    pub verify_radius_px: f64,
    pub verify_max_ratio: f64,
}

impl Default for AutoCpOptions {
    fn default() -> Self {
        Self {
            segment_px: 80.0,
            min_points: 12,
            position_sigma_m: 100.0,
            angle_sigma_deg: 1.0,
            min_shift_px: 10.0,
            max_shift_px: 80.0,
            min_score: 0.2,
            max_peak_ratio: 0.9,
            peak_radius_px: 6.0,
            min_distance_m: 300.0,
            margin_px: 10.0,
            skyline: true,
            consistent: true,
            hyp_radius_m: 250.0,
            hyp_step_m: 25.0,
            snap_px: 3.0,
            verify_radius_px: 12.0,
            verify_max_ratio: 1.1,
        }
    }
}

/// A detected control point with its evidence.
#[derive(Debug, Clone, Copy)]
pub struct AutoControlPoint {
    pub cp: ControlPoint,
    /// In [0, 1]: score × (1 − peak ratio), clamped.
    pub confidence: f64,
    pub score: f64,
    pub peak_ratio: f64,
    pub distance_m: f64,
    pub skyline: bool,
    /// The shift (px) from the rendered position at the estimate.
    pub shift: [f64; 2],
}

/// Segments of a contour, each about `len` px long.
fn segments(c: &[ContourPoint], len: f64) -> Vec<&[ContourPoint]> {
    let mut out = Vec::new();
    let mut start = 0;
    let mut acc = 0.0;
    for i in 1..c.len() {
        acc += (c[i].px[0] - c[i - 1].px[0]).hypot(c[i].px[1] - c[i - 1].px[1]);
        if acc >= len {
            out.push(&c[start..=i]);
            start = i + 1;
            acc = 0.0;
        }
    }
    out
}

/// Unit normals of a polyline (perpendicular to the central-difference tangent).
fn normals(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    (0..pts.len())
        .map(|i| {
            let a = pts[i.saturating_sub(1)];
            let b = pts[(i + 1).min(pts.len() - 1)];
            let (tx, ty) = (b[0] - a[0], b[1] - a[1]);
            let n = tx.hypot(ty).max(1e-9);
            [-ty / n, tx / n]
        })
        .collect()
}

/// Best shift of a segment within ±`r` px of `centre`: (dx, dy, best, best outside `peak_r`
/// of the best shift).
fn match_segment(
    edges: &EdgeMap,
    pts: &[[f64; 2]],
    nrm: &[[f64; 2]],
    centre: [f64; 2],
    r: f64,
    peak_r: f64,
) -> (f64, f64, f64, f64) {
    let ri = r.ceil() as i32;
    let step = if ri > 24 { 2 } else { 1 };
    let mut grid = Vec::new();
    let mut best = (0.0, 0.0, f64::NEG_INFINITY);
    for dy in (-ri..=ri).step_by(step) {
        for dx in (-ri..=ri).step_by(step) {
            let (x, y) = (centre[0] + dx as f64, centre[1] + dy as f64);
            let s = edges.score(pts, nrm, x, y);
            grid.push((x, y, s));
            if s > best.2 {
                best = (x, y, s);
            }
        }
    }
    if step > 1 {
        let (bx, by) = (best.0, best.1);
        for dy in -1..=1 {
            for dx in -1..=1 {
                let (x, y) = (bx + dx as f64, by + dy as f64);
                let s = edges.score(pts, nrm, x, y);
                if s > best.2 {
                    best = (x, y, s);
                }
            }
        }
    }
    let second = grid
        .iter()
        .filter(|(x, y, _)| (x - best.0).abs().max((y - best.1).abs()) > peak_r)
        .map(|g| g.2)
        .fold(0.0, f64::max);
    (best.0, best.1, best.2, second)
}

/// A contour segment that may give a control point.
struct Candidate {
    mid: ContourPoint,
    pts: Vec<[f64; 2]>,
    nrm: Vec<[f64; 2]>,
}

/// Control points for the photo whose edge map is `edges`, at the pose `estimate`, using the
/// ridges of `pano` (rendered at the estimate's position).
///
/// Two stages: all segments together are slid over the orientation window (a rotation
/// error shifts every far contour alike, and contours of different directions pin both
/// axes), then each segment is slid over its own parallax window around that common shift.
pub fn detect_control_points(
    edges: &EdgeMap,
    terrain: &Terrain,
    estimate: &Camera,
    pano: &Panorama,
    opts: &AutoCpOptions,
) -> Vec<AutoControlPoint> {
    let f = estimate.intrinsics.fx;
    let (w, h) = (estimate.width as f64, estimate.height as f64);
    let mut cands = Vec::new();
    for c in rendered_contours(estimate, pano, 3.0) {
        for seg in segments(&c, opts.segment_px) {
            if seg.len() < opts.min_points {
                continue;
            }
            let mid = seg[seg.len() / 2];
            if mid.d < opts.min_distance_m || (mid.skyline && !opts.skyline) {
                continue;
            }
            let pts: Vec<[f64; 2]> = seg.iter().map(|p| p.px).collect();
            let inside = pts.iter().all(|p| {
                p[0] > opts.margin_px
                    && p[1] > opts.margin_px
                    && p[0] < w - opts.margin_px
                    && p[1] < h - opts.margin_px
            });
            if inside {
                let nrm = normals(&pts);
                cands.push(Candidate { mid, pts, nrm });
            }
        }
    }
    if cands.is_empty() {
        return Vec::new();
    }
    if opts.consistent {
        return detect_consistent(edges, terrain, estimate, pano, &cands, opts);
    }
    // Stage 1: the common shift, from the far half of the segments (least parallax).
    let mut ds: Vec<f64> = cands.iter().map(|c| c.mid.d).collect();
    ds.sort_by(f64::total_cmp);
    let d_med = ds[ds.len() / 2];
    let (mut all_p, mut all_n) = (Vec::new(), Vec::new());
    for c in cands.iter().filter(|c| c.mid.d >= d_med) {
        all_p.extend_from_slice(&c.pts);
        all_n.extend_from_slice(&c.nrm);
    }
    let r_global = (f * opts.angle_sigma_deg.to_radians()).clamp(opts.min_shift_px, opts.max_shift_px);
    let (gx, gy, gbest, _) = match_segment(edges, &all_p, &all_n, [0.0, 0.0], r_global, 0.0);
    if std::env::var_os("AUTOCP_DEBUG").is_some() {
        eprintln!("global shift ({gx},{gy}) score {gbest:.2} over {} px window", r_global.round());
    }
    // Stage 2: each segment around the common shift.
    let mut out = Vec::new();
    for Candidate { mid, pts, nrm } in &cands {
        let r = (f * opts.position_sigma_m / mid.d).clamp(opts.min_shift_px, opts.max_shift_px);
        let (dx, dy, best, second) = match_segment(edges, pts, nrm, [gx, gy], r, opts.peak_radius_px);
        let ratio = second / best.max(1e-9);
        if std::env::var_os("AUTOCP_DEBUG").is_some() {
            eprintln!(
                "segment d {:.0} m sky {} r {r:.0} px: best {best:.2} at ({dx},{dy}), ratio {ratio:.2}",
                mid.d, mid.skyline
            );
        }
        if best < opts.min_score || ratio > opts.max_peak_ratio {
            continue;
        }
        let (lon, lat) = pano.sphere.destination(mid.az, mid.d);
        let Some(alt) = terrain.elevation(lon, lat) else {
            continue;
        };
        out.push(AutoControlPoint {
            cp: ControlPoint { map_sigma_m: 0.0,
                px: [mid.px[0] + dx, mid.px[1] + dy],
                world: LonLatAlt::new(lon, lat, alt),
            },
            confidence: (best * (1.0 - ratio)).clamp(0.0, 1.0),
            score: best,
            peak_ratio: ratio,
            distance_m: mid.d,
            skyline: mid.skyline,
            shift: [dx, dy],
        });
    }
    out
}

/// Scores of one segment over a square of integer shifts.
struct ScoreMap {
    r: i32,
    raw: Vec<f32>,
    /// Score above the map's median, max-filtered over 3 × 3 (for voting).
    vote: Vec<f32>,
}

impl ScoreMap {
    fn new(edges: &EdgeMap, pts: &[[f64; 2]], nrm: &[[f64; 2]], r: i32) -> Self {
        // Long windows: every other point is enough for the map.
        let stride = if r > 24 { 2 } else { 1 };
        let p: Vec<[f64; 2]> = pts.iter().step_by(stride).copied().collect();
        let n: Vec<[f64; 2]> = nrm.iter().step_by(stride).copied().collect();
        let side = (2 * r + 1) as usize;
        let mut raw = Vec::with_capacity(side * side);
        for dy in -r..=r {
            for dx in -r..=r {
                raw.push(edges.score(&p, &n, dx as f64, dy as f64) as f32);
            }
        }
        let mut sorted = raw.clone();
        let mid = sorted.len() / 2;
        let base = *sorted.select_nth_unstable_by(mid, f32::total_cmp).1;
        let mut vote = vec![0f32; raw.len()];
        for y in 0..side {
            for x in 0..side {
                let mut m = 0f32;
                for yy in y.saturating_sub(1)..(y + 2).min(side) {
                    for xx in x.saturating_sub(1)..(x + 2).min(side) {
                        m = m.max(raw[yy * side + xx] - base);
                    }
                }
                vote[y * side + x] = m;
            }
        }
        Self { r, raw, vote }
    }

    fn index(&self, dx: i32, dy: i32) -> Option<usize> {
        (dx.abs() <= self.r && dy.abs() <= self.r)
            .then(|| ((dy + self.r) * (2 * self.r + 1) + dx + self.r) as usize)
    }

    /// Best raw score within ±`rad` of (x, y): (dx, dy, score).
    fn best_near(&self, x: i32, y: i32, rad: i32) -> Option<(i32, i32, f32)> {
        let mut best: Option<(i32, i32, f32)> = None;
        for dy in y - rad..=y + rad {
            for dx in x - rad..=x + rad {
                if let Some(i) = self.index(dx, dy) {
                    if best.map_or(true, |b| self.raw[i] > b.2) {
                        best = Some((dx, dy, self.raw[i]));
                    }
                }
            }
        }
        best
    }
}

/// Hypothesise-and-verify detection (see [`AutoCpOptions::consistent`]).
fn detect_consistent(
    edges: &EdgeMap,
    terrain: &Terrain,
    estimate: &Camera,
    pano: &Panorama,
    cands: &[Candidate],
    opts: &AutoCpOptions,
) -> Vec<AutoControlPoint> {
    let debug = std::env::var_os("AUTOCP_DEBUG").is_some();
    let f = estimate.intrinsics.fx;
    let rg = (f * opts.angle_sigma_deg.to_radians()).clamp(opts.min_shift_px, opts.max_shift_px).ceil() as i32;
    // World point of each segment's middle.
    let worlds: Vec<Option<LonLatAlt>> = cands
        .iter()
        .map(|c| {
            let (lon, lat) = pano.sphere.destination(c.mid.az, c.mid.d);
            terrain.elevation(lon, lat).map(|alt| LonLatAlt::new(lon, lat, alt))
        })
        .collect();
    let maps: Vec<ScoreMap> = cands
        .iter()
        .map(|c| {
            let r = (f * opts.hyp_radius_m / c.mid.d + rg as f64 + opts.snap_px + 1.0)
                .clamp(opts.min_shift_px, opts.max_shift_px)
                .ceil() as i32;
            ScoreMap::new(edges, &c.pts, &c.nrm, r)
        })
        .collect();
    let p0 = estimate.position;
    let frame = EnuFrame::new(p0);
    let agl = terrain.elevation(p0.lon, p0.lat).map_or(0.0, |g| p0.alt - g);
    // Predicted image shift of each segment for each displacement hypothesis.
    let k = (opts.hyp_radius_m / opts.hyp_step_m).floor() as i32;
    let mut hyps: Vec<([f64; 2], Vec<Option<[i32; 2]>>)> = Vec::new();
    for j in -k..=k {
        for i in -k..=k {
            let (e, n) = (i as f64 * opts.hyp_step_m, j as f64 * opts.hyp_step_m);
            if e.hypot(n) > opts.hyp_radius_m + 1e-9 {
                continue;
            }
            let q = frame.enu_to_geodetic(&Vector3::new(e, n, 0.0));
            let Some(g) = terrain.elevation(q.lon, q.lat) else {
                continue;
            };
            let cam = estimate.with_pose(LonLatAlt::new(q.lon, q.lat, g + agl), estimate.orientation);
            let pred = cands
                .iter()
                .zip(&worlds)
                .map(|(c, w)| {
                    let p = cam.project((*w)?)?;
                    Some([(p[0] - c.mid.px[0]).round() as i32, (p[1] - c.mid.px[1]).round() as i32])
                })
                .collect();
            hyps.push(([e, n], pred));
        }
    }
    // Vote: total excess score of all segments at (prediction + common shift).
    let mut best = (0usize, 0i32, 0i32, f32::NEG_INFINITY);
    let mut per_hyp = Vec::with_capacity(hyps.len());
    for (hi, (_, pred)) in hyps.iter().enumerate() {
        let mut hb = f32::NEG_INFINITY;
        for gy in -rg..=rg {
            for gx in -rg..=rg {
                let mut total = 0f32;
                for (m, p) in maps.iter().zip(pred) {
                    if let Some(i) = p.and_then(|p| m.index(p[0] + gx, p[1] + gy)) {
                        total += m.vote[i];
                    }
                }
                hb = hb.max(total);
                if total > best.3 {
                    best = (hi, gx, gy, total);
                }
            }
        }
        per_hyp.push(hb);
    }
    if hyps.is_empty() {
        return Vec::new();
    }
    let (hi, gx, gy, total) = best;
    if debug {
        let t = hyps[hi].0;
        let far = hyps
            .iter()
            .zip(&per_hyp)
            .filter(|((u, _), _)| (u[0] - t[0]).hypot(u[1] - t[1]) > 3.0 * opts.hyp_step_m)
            .map(|(_, s)| *s)
            .fold(0f32, f32::max);
        eprintln!(
            "hypothesis ({:.0}, {:.0}) m, shift ({gx},{gy}): vote {total:.2}, best {:.0}+ m away {far:.2}, {} segments",
            t[0],
            t[1],
            3.0 * opts.hyp_step_m,
            cands.len()
        );
    }
    // Verify each segment at the winning prediction.
    let snap = opts.snap_px.round() as i32;
    let vr = opts.verify_radius_px.round() as i32;
    let mut out = Vec::new();
    for ((c, m), (w, p)) in cands.iter().zip(&maps).zip(worlds.iter().zip(&hyps[hi].1)) {
        let (Some(world), Some(p)) = (w, p) else {
            continue;
        };
        let (qx, qy) = (p[0] + gx, p[1] + gy);
        let Some((bx, by, bs)) = m.best_near(qx, qy, snap) else {
            continue;
        };
        let comp = m.best_near(qx, qy, vr).map_or(0.0, |b| b.2);
        let ratio = comp as f64 / (bs as f64).max(1e-9);
        if debug {
            eprintln!(
                "segment d {:.0} m sky {}: score {bs:.2} at ({bx},{by}), nearby best ratio {ratio:.2}",
                c.mid.d, c.mid.skyline
            );
        }
        if (bs as f64) < opts.min_score || ratio > opts.verify_max_ratio {
            continue;
        }
        out.push(AutoControlPoint {
            cp: ControlPoint { map_sigma_m: 0.0,
                px: [c.mid.px[0] + bx as f64, c.mid.px[1] + by as f64],
                world: *world,
            },
            confidence: (bs as f64).clamp(0.0, 1.0),
            score: bs as f64,
            peak_ratio: ratio,
            distance_m: c.mid.d,
            skyline: c.mid.skyline,
            shift: [bx as f64, by as f64],
        });
    }
    out
}

#[derive(Debug, Clone, Copy)]
pub struct RefineOptions {
    pub detect: AutoCpOptions,
    /// Detect → solve rounds (each re-renders at the latest pose).
    pub rounds: usize,
    /// Prior around the starting estimate.
    pub sigma: PoseSigma,
    pub solve: SolveOptions,
    /// Use the detected points (false: the same rounds with the skyline only, a control).
    pub use_points: bool,
}

impl Default for RefineOptions {
    fn default() -> Self {
        Self {
            detect: AutoCpOptions::default(),
            rounds: 2,
            sigma: PoseSigma {
                horizontal_m: 100.0,
                vertical_m: 30.0,
                yaw_deg: 3.0,
                pitch_deg: 2.0,
                roll_deg: 2.0,
            },
            solve: SolveOptions {
                position: PositionMode::Free,
                yaw_search_deg: 3.0,
                ..SolveOptions::default()
            },
            use_points: true,
        }
    }
}

/// Result of [`refine_with_autocp`].
#[derive(Debug, Clone)]
pub struct Refined {
    pub solved: SolvedCamera,
    /// The points of the last round.
    pub points: Vec<AutoControlPoint>,
    /// Points per round.
    pub per_round: Vec<usize>,
}

/// Starting from `estimate`, alternates control point detection and a solve (skyline plus
/// the detected points, position free) for `opts.rounds` rounds.
pub fn refine_with_autocp(
    edges: &EdgeMap,
    terrain: &Terrain,
    estimate: &Camera,
    skyline: &[[f64; 2]],
    opts: &RefineOptions,
) -> Refined {
    let mut cam = estimate.clone();
    let mut points = Vec::new();
    let mut per_round = Vec::new();
    let mut solved = None;
    for round in 0..opts.rounds.max(1) {
        let pano = Panorama::render(terrain, cam.position, cam.refraction_k, &HorizonOptions::for_camera(&cam));
        points = if opts.use_points {
            let mut d = opts.detect;
            // Later rounds start closer to the truth.
            if round > 0 {
                d.position_sigma_m *= 0.5;
                d.angle_sigma_deg *= 0.5;
            }
            detect_control_points(edges, terrain, &cam, &pano, &d)
        } else {
            Vec::new()
        };
        per_round.push(points.len());
        let control: Vec<ControlPoint> = points.iter().map(|p| p.cp).collect();
        let input = SolveInput {
            prior: &cam,
            sigma: opts.sigma,
            control: &control,
            skyline,
            panorama: Some(&pano),
        };
        let s = solve(&input, None, &opts.solve);
        cam = s.camera.clone();
        solved = Some(s);
    }
    Refined {
        solved: solved.expect("at least one round"),
        points,
        per_round,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Orientation;
    use crate::Intrinsics;
    use geo_util::DEFAULT_REFRACTION_K;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};

    #[test]
    fn ridge_map_thins_a_soft_line_to_its_centre() {
        // A soft diagonal line y = x / 2 + 10, as a learned edge detector would output it.
        let (w, h) = (64, 48);
        let prob: Vec<f32> = (0..w * h)
            .map(|i| {
                let (x, y) = ((i % w) as f64, (i / w) as f64);
                let d = (y - x / 2.0 - 10.0) / 1.25f64.sqrt();
                (0.8 * (-d * d / (2.0 * 2.0 * 2.0)).exp()) as f32
            })
            .collect();
        let e = EdgeMap::from_ridge(w, h, &prob, 1.0, 0.95);
        // Peak strength on the line, little a few px off it, normal across the line.
        let (on, nx, ny) = e.at(30.0, 25.0).unwrap();
        let (off, _, _) = e.at(30.0, 29.0).unwrap();
        assert!(on > 0.8 && off < 0.1, "on {on} off {off}");
        let n = [-0.5 / 1.25f64.sqrt(), 1.0 / 1.25f64.sqrt()];
        assert!((nx as f64 * n[0] + ny as f64 * n[1]).abs() > 0.95, "normal {nx} {ny}");
    }

    #[test]
    fn resample_keeps_a_ramp() {
        let src: Vec<f32> = (0..4 * 2).map(|i| (i % 4) as f32).collect();
        let out = EdgeMap::resample(4, 2, &src, 8, 4);
        // Pixel centres: x_out = 3 maps to x_src = 1.25.
        assert!((out[3] - 1.25).abs() < 1e-5 && (out[8 + 3] - 1.25).abs() < 1e-5, "{out:?}");
        assert_eq!(EdgeMap::resample(4, 2, &src, 4, 2), src);
    }

    fn range_terrain() -> Terrain {
        terrain_from_fn(peaks_fn(500.0, test_range(8.0, 46.0)), 13)
    }

    fn camera(t: &Terrain, lon: f64, lat: f64, yaw: f64) -> Camera {
        let alt = t.elevation(lon, lat).unwrap() + 1.6;
        Camera::with_refraction(
            LonLatAlt::new(lon, lat, alt),
            Orientation::new(yaw, 2.0, 0.0),
            Intrinsics::pinhole(500.0, 500.0, 320.0, 240.0),
            640,
            480,
            DEFAULT_REFRACTION_K,
        )
    }

    /// The edge map of the true view's log depth (a perfect occlusion-edge detector).
    fn contour_edges(cam: &Camera, t: &Terrain) -> EdgeMap {
        let pano = Panorama::render(t, cam.position, cam.refraction_k, &HorizonOptions::for_camera(cam));
        let (w, h) = (cam.width as usize, cam.height as usize);
        let depth = crate::horizon::render_depth(
            cam,
            t,
            w as u32,
            h as u32,
            &terrain::RayCastOptions::default(),
            Some(&pano),
        );
        let field: Vec<f32> = depth.iter().map(|d| d.min(3e5).ln()).collect();
        EdgeMap::from_field(w, h, &field, 0.7, 0.95, Some(0.5))
    }

    #[test]
    fn contours_link_across_bins() {
        let t = range_terrain();
        let cam = camera(&t, 8.0, 46.0, 0.0);
        let pano = Panorama::render(&t, cam.position, cam.refraction_k, &HorizonOptions::for_camera(&cam));
        let cs = rendered_contours(&cam, &pano, 3.0);
        let longest = cs.iter().map(Vec::len).max().unwrap();
        assert!(longest > 100, "longest contour {longest} points");
        // Each step of a contour is short.
        for c in &cs {
            for p in c.windows(2) {
                assert!((p[1].px[0] - p[0].px[0]).hypot(p[1].px[1] - p[0].px[1]) < 3.0);
            }
        }
    }

    /// From a camera 150 m off with a 1° yaw error, the detected points reproject at the
    /// truth within a few pixels, in both detection modes.
    #[test]
    fn detects_points_from_an_offset_estimate() {
        let t = range_terrain();
        let truth = camera(&t, 8.0, 46.0, 10.0);
        let edges = contour_edges(&truth, &t);
        let est = camera(&t, 8.0015, 46.0006, 11.0);
        let pano = Panorama::render(&t, est.position, est.refraction_k, &HorizonOptions::for_camera(&est));
        for consistent in [false, true] {
            let opts = AutoCpOptions {
                consistent,
                ..AutoCpOptions::default()
            };
            let pts = detect_control_points(&edges, &t, &est, &pano, &opts);
            assert!(pts.len() >= 3, "consistent {consistent}: {} points", pts.len());
            let mut errs: Vec<f64> = pts
                .iter()
                .map(|p| {
                    let q = truth.project(p.cp.world).unwrap();
                    (q[0] - p.cp.px[0]).hypot(q[1] - p.cp.px[1])
                })
                .collect();
            errs.sort_by(f64::total_cmp);
            let med = errs[errs.len() / 2];
            eprintln!("consistent {consistent}: {} points, errors at the truth {errs:.1?}", pts.len());
            assert!(med < 4.0, "consistent {consistent}: median reprojection error {med:.1} px");
        }
    }
    #[test]
    fn straight_edges_are_ambiguous() {
        // A horizontal step edge: a horizontal segment slides along it.
        let (w, h) = (200, 100);
        let field: Vec<f32> = (0..w * h).map(|i| if i / w > 50 { 1.0 } else { 0.0 }).collect();
        let e = EdgeMap::from_field(w, h, &field, 1.0, 0.95, Some(0.5));
        let pts: Vec<[f64; 2]> = (0..40).map(|i| [80.0 + i as f64, 48.0]).collect();
        let n = normals(&pts);
        let (_, dy, best, second) = match_segment(&e, &pts, &n, [0.0, 0.0], 10.0, 3.0);
        assert!(best > 0.5);
        assert!((dy - 2.5).abs() <= 1.5, "dy {dy}");
        assert!(second / best > 0.9, "sliding along the edge scores the same");
    }
}
