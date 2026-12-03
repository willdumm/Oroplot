//! Optional skyline term for `sfm-register` (`--sky NAME=PATH`).
//!
//! Point heights do not separate a block's pitch and the camera focal from its altitude over
//! terrain seen at a shallow angle: a longer focal and a higher block fit the points about
//! as well. The skyline does. The far skyline fixes rotation and focal, and the parallax
//! between near and far ridges fixes the altitude. This stage refines a DEM-registered
//! pose with, for some frames, residuals between the photo's skyline and the DEM horizon
//! seen from the posed camera, and lets the focal of the block's main camera move under a
//! prior (the lens estimate, `--focal-prior` ± `--focal-sigma`).
//!
//! Detection: the unconstrained detector fails on about a quarter of photos (a nearer
//! ridge, a cloud edge, a wing; from an aircraft the sky is a thin band under the wing).
//! The DEM pose already predicts the horizon to a few tens of pixels, so a photo's skyline
//! is detected inside a band around the predicted horizon (`--sky-band`), and again in a
//! band half as wide after the first round. A CSV of points (e.g. drawn by hand) is used as
//! given.
//!
//! The term is a likelihood on the same scale as the point heights' (whose cost is c² times
//! a Cauchy negative log-likelihood of scale c per point): each frame's misses have their
//! own σ and correlation length τ (columns), estimated from the misses less an offset and a
//! slope (which a pose error mostly produces), so a clean skyline constrains the pose
//! strongly and a ragged one weakly. Each column adds ½·w²·c²/τ·ln(1 + (miss/σ)²) (w =
//! `--sky-weight`, 1 for the plain likelihood). Columns are gated after each round, and a
//! frame whose skyline does not fit is dropped entirely. The focal prior is a Gaussian
//! likelihood on the same scale.
//!
//! The point heights enter this stage as a measured likelihood too: a Cauchy of the σ their
//! weighted misfits show at the DEM pose, with the points counted as n/τ independent, τ
//! from a correlogram of the misfits over ground distance (`point_noise`). Counted as
//! independent, a few thousand points sharing DEM cells and BA errors would hold the pose
//! far more stiffly than they know it (7300-7301: 27 of 3311 independent). Each point's
//! relative σ also grows where its depth is poorly known (`Block::inflation`).
//!
//! The horizon comes from a panorama rendered at each sky frame's position. Small moves of
//! the camera use the panorama's first-order parallax (`Panorama::skyline_el_from`), and
//! the panorama is re-rendered between rounds when the camera has moved far.
//!
//! Caveat: the BA structure was built with the model's focal. Changing the focal here moves
//! only the skyline rays, not the 3D points, which is a first-order approximation for the
//! few-percent changes the prior allows.

use crate::common::{load_photo, Res};
use crate::sfm::{cauchy, misfits, residuals, Block, Frame, Grid, Pt3};
use geo_util::EnuFrame;
use image::RgbImage;
use monoplot::camera::az_el;
use monoplot::horizon::{camera_sector, skyline_row};
use monoplot::lm::{minimize, LmOptions};
use monoplot::{
    Camera, CameraParams, Distortion, HorizonOptions, Intrinsics, Orientation, Panorama,
};
use nalgebra::{DVector, Matrix3, Vector3};
use serde::Serialize;
use skyline::{detect_skyline_in_band, DetectOptions, ImageRef, PixelFormat};
use std::fs;
use std::path::Path;
use terrain::Terrain;

/// Columns missing the horizon by more than the larger of this (px) and GATE_SPREAD times
/// their frame's median miss are dropped for the next round.
const GATE_MIN_PX: f64 = 10.0;
const GATE_SPREAD: f64 = 2.5;
/// A frame whose median miss after the first round exceeds this (px) is dropped: its
/// detected line is not the skyline the DEM shows.
const MAX_MEDIAN_PX: f64 = 30.0;
/// A frame keeping fewer columns than this fraction is dropped.
const MIN_KEPT: f64 = 0.5;
/// Re-render a panorama when its camera has moved this far from it (m).
const RERENDER_M: f64 = 30.0;
/// Extra azimuth rendered on each side of the image (degrees), for rotations during the fit.
const SECTOR_MARGIN_DEG: f64 = 10.0;
/// Columns (camera px) between predicted horizon rows; the band is interpolated between.
const PREDICT_STEP: usize = 8;

/// Options of the skyline term.
#[derive(Clone, Copy)]
pub(crate) struct SkyOpts {
    /// Tempering of the skyline likelihood (1 = as estimated).
    pub weight: f64,
    /// Floor of a frame's estimated σ (px).
    pub sigma_px: f64,
    /// Half-width (camera px) of the detection band around the predicted horizon.
    pub band_px: f64,
    /// Prior focal (px) of the main camera and its relative σ; `None` keeps the focal fixed.
    pub focal: Option<(f64, f64)>,
}

/// A skyline point: x, y (camera px) and the detector's spread there (px; 0 when given).
type Pt = [f64; 3];

enum Source {
    /// Skyline points (camera px) as given.
    Points(Vec<Pt>),
    /// A photo, detected in a band around the predicted horizon.
    Photo(RgbImage),
}

/// The skyline source of one posed image.
pub(crate) struct SkyObs<'a> {
    pub name: String,
    frame: &'a Frame,
    /// Whether the image uses the main camera, whose focal the fit may move.
    main: bool,
    source: Source,
}

/// Reads `NAME=PATH` specs: PATH is a photo or a CSV of `x,y` skyline points at the
/// camera's resolution.
pub(crate) fn load_obs<'a>(
    specs: &[String],
    image: impl Fn(&str) -> Option<(&'a Frame, bool)>,
) -> Res<Vec<SkyObs<'a>>> {
    let mut out = Vec::new();
    for s in specs {
        let (name, path) = s
            .split_once('=')
            .ok_or_else(|| format!("--sky {s}: expected NAME=PATH"))?;
        let (frame, main) = image(name).ok_or_else(|| format!("--sky {s}: no image {name}"))?;
        let path = Path::new(path);
        let source = if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("csv"))
        {
            let pts = read_points(path)?;
            eprintln!("sky: {name}: {} points from {}", pts.len(), path.display());
            if pts.is_empty() {
                continue;
            }
            Source::Points(pts)
        } else {
            Source::Photo(load_photo(path)?)
        };
        out.push(SkyObs {
            name: name.to_owned(),
            frame,
            main,
            source,
        });
    }
    Ok(out)
}

fn read_points(path: &Path) -> Res<Vec<Pt>> {
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(text
        .lines()
        .filter_map(|l| {
            let (x, y) = l.split_once(',')?;
            Some([x.trim().parse().ok()?, y.trim().parse().ok()?, 0.0])
        })
        .collect())
}

/// A panorama, its origin in the block's ENU frame, and the camera it was rendered for.
struct View {
    pano: Panorama,
    at: Vector3<f64>,
    cam: Camera,
}

/// Per-frame result of the skyline term.
#[derive(Serialize, Clone)]
pub(crate) struct SkyFrameStat {
    pub name: String,
    pub points: usize,
    /// Estimated σ (px) and correlation length (columns) of the frame's misses.
    pub sigma_px: f64,
    pub tau: f64,
    pub kept: usize,
    pub median_abs_px: f64,
    pub used: bool,
}

#[derive(Serialize, Clone)]
pub(crate) struct SkyFit {
    #[serde(skip)]
    pub x: [f64; 7],
    /// Whether any frame's skyline fits.
    pub fits: bool,
    /// Per frame: (name, CSV of x, y, signed miss px, kept) at the final pose.
    #[serde(skip)]
    pub csv: Vec<(String, String)>,
    /// Main camera focal (px) after the fit.
    pub focal_px: f64,
    /// Point-height part of the cost (per point): a Cauchy likelihood of the measured σ
    /// (`point_sigma_m`) with the points counted as n/τ independent (`point_tau`).
    pub dem_cost: f64,
    pub point_sigma_m: f64,
    pub point_tau: f64,
    /// Skyline part (per point; dropped and missing columns count at the gate).
    pub sky_cost: f64,
    /// Focal prior part (per point).
    pub focal_cost: f64,
    pub frames: Vec<SkyFrameStat>,
}

/// The skyline term over a block at a fixed DEM level.
pub(crate) struct Sky<'a, 'b> {
    pub block: &'b Block<'a>,
    pub obs: &'b [SkyObs<'a>],
    pub opts: SkyOpts,
    pub terrain: &'b Terrain,
    pub enu: &'b EnuFrame,
    pub grid: &'b Grid,
    /// Cauchy scale of the point residuals (m).
    pub c: f64,
    pub pts: &'b [Pt3],
}

/// Noise of one frame's skyline: σ (px, at least `floor`) and correlation length τ
/// (columns) of its misses after removing a robust (Theil–Sen) offset and slope over x.
/// This is the model's share (DEM and lens against the photo); a column's σ adds the
/// detector's spread there in quadrature (`col_sigma`).
fn noise(pts: &[Pt], ms: &[Option<f64>], floor: f64) -> (f64, f64) {
    let xy: Vec<(f64, f64)> = pts
        .iter()
        .zip(ms)
        .filter_map(|(p, m)| m.map(|m| (p[0], m)))
        .collect();
    if xy.len() < 8 {
        return (floor.max(GATE_MIN_PX), 1.0);
    }
    // Theil–Sen line: robust to the block of columns on a wrong ridge or a cloud.
    let mut slopes: Vec<f64> = Vec::with_capacity(xy.len() * (xy.len() - 1) / 2);
    for (i, p) in xy.iter().enumerate() {
        for q in &xy[i + 1..] {
            if q.0 != p.0 {
                slopes.push((q.1 - p.1) / (q.0 - p.0));
            }
        }
    }
    let b = median(&mut slopes);
    let b = if b.is_finite() { b } else { 0.0 };
    let mut icpt: Vec<f64> = xy.iter().map(|(x, y)| y - b * x).collect();
    let a = median(&mut icpt);
    let r: Vec<f64> = xy.iter().map(|(x, y)| y - a - b * x).collect();
    let mut d: Vec<f64> = r.iter().map(|v| v.abs()).collect();
    let sigma = (1.4826 * median(&mut d)).max(floor);
    // Integrated autocorrelation time over the inliers (within 3σ; the gate drops the
    // rest), summed while positive.
    let inl: Vec<Option<f64>> = r
        .iter()
        .map(|v| (v.abs() < 3.0 * sigma).then_some(*v))
        .collect();
    let vals: Vec<f64> = inl.iter().flatten().copied().collect();
    let n = vals.len();
    if n < 8 {
        return (sigma, 1.0);
    }
    let mean = vals.iter().sum::<f64>() / n as f64;
    let var = vals.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / n as f64;
    let mut tau = 1.0;
    if var > 0.0 {
        for k in 1..inl.len() / 2 {
            let (s, m) = inl
                .iter()
                .zip(&inl[k..])
                .filter_map(|(p, q)| Some(((*p)? - mean) * ((*q)? - mean)))
                .fold((0.0, 0usize), |(s, m), v| (s + v, m + 1));
            if m == 0 {
                break;
            }
            let rho = s / m as f64 / var;
            if rho <= 0.0 {
                break;
            }
            tau += 2.0 * rho;
        }
    }
    (sigma, tau.min(n as f64))
}

/// Noise of the point heights at a DEM pose: σ (m, of the weighted misfits, about their
/// median) and the correlation factor τ: one plus the mean number of neighbour points whose
/// misfits move with a point's, from a correlogram over ground distance summed while
/// positive. The points then count as n/τ independent ones. Neighbouring points share DEM
/// cells, terrain the DEM smooths over and BA errors, so they are far from independent.
fn point_noise(m: &[(f64, f64, Option<f64>)]) -> (f64, f64) {
    let v: Vec<(f64, f64, f64)> = m
        .iter()
        .filter_map(|&(e, n, d)| d.map(|d| (e, n, d)))
        .collect();
    let mut d: Vec<f64> = v.iter().map(|p| p.2).collect();
    let med = median(&mut d);
    let mut a: Vec<f64> = v.iter().map(|p| (p.2 - med).abs()).collect();
    let sigma = 1.4826 * median(&mut a);
    if v.len() < 16 || !(sigma > 0.0) {
        return (sigma.max(1e-9), 1.0);
    }
    // Inliers (the Cauchy loss down-weights the rest), subsampled for the O(n²) pairs.
    let inl: Vec<(f64, f64, f64)> = v
        .iter()
        .filter(|p| (p.2 - med).abs() < 3.0 * sigma)
        .map(|p| (p.0, p.1, p.2 - med))
        .collect();
    let step = (inl.len() / CORR_SAMPLE).max(1);
    let s: Vec<&(f64, f64, f64)> = inl.iter().step_by(step).collect();
    let ns = s.len();
    if ns < 16 {
        return (sigma, 1.0);
    }
    let var = s.iter().map(|p| p.2 * p.2).sum::<f64>() / ns as f64;
    // Bins doubling in ground distance from the median nearest-neighbour spacing.
    let mut nn: Vec<f64> = s
        .iter()
        .map(|p| {
            s.iter()
                .filter(|q| !std::ptr::eq(*q, p))
                .map(|q| (q.0 - p.0).hypot(q.1 - p.1))
                .fold(f64::INFINITY, f64::min)
        })
        .collect();
    let r0 = median(&mut nn).max(1.0);
    let nb = 16;
    let mut sum = vec![0.0; nb];
    let mut cnt = vec![0usize; nb];
    for (i, p) in s.iter().enumerate() {
        for q in &s[i + 1..] {
            let r = (q.0 - p.0).hypot(q.1 - p.1);
            let b = if r < r0 {
                0
            } else {
                ((r / r0).log2() as usize + 1).min(nb - 1)
            };
            sum[b] += p.2 * q.2;
            cnt[b] += 1;
        }
    }
    // Each pair gives two points a neighbour; the sample's neighbour counts scale up to
    // the full set of inliers.
    let up = inl.len() as f64 / ns as f64;
    let mut tau = 1.0;
    for b in 0..nb {
        if cnt[b] == 0 {
            continue;
        }
        let rho = sum[b] / cnt[b] as f64 / var;
        if rho <= 0.0 {
            break;
        }
        tau += rho * 2.0 * cnt[b] as f64 / ns as f64 * up;
    }
    (sigma, tau.min(inl.len() as f64))
}

/// How a detected skyline's shape matches the horizon a view predicts: the detected line
/// slid sideways by `shift` px against the horizon, less its median offset `dy` (px; the
/// predicted row is about y + dy), leaves residuals of robust spread `sigma` (px).
/// `contrast` is the median spread over all shifts over the best one: a distinctive
/// skyline that matches has a sharp best shift (large contrast); a flat skyline or a line
/// whose shape is not the horizon's has none (contrast near 1).
#[derive(Clone, Copy, Debug)]
pub(crate) struct ShapeMatch {
    pub shift: f64,
    pub dy: f64,
    pub sigma: f64,
    pub contrast: f64,
    /// Robust spread (px) of the detected rows about their median: the spread a flat
    /// horizon would leave. `null / sigma` near 1: the horizon's shape explains none of
    /// the line's.
    pub null: f64,
}

fn shape_match(v: &View, pts: &[Pt], max_shift: f64) -> Option<ShapeMatch> {
    let k = max_shift.ceil() as i64;
    let mut best: Option<ShapeMatch> = None;
    let mut all = Vec::new();
    for s in -k..=k {
        let s = s as f64;
        let mut d: Vec<f64> = pts
            .iter()
            .filter_map(|p| skyline_row(&v.cam, &v.pano, p[0] + s).map(|h| h - p[1]))
            .collect();
        if d.len() < pts.len() / 2 || d.len() < 8 {
            continue;
        }
        let dy = median(&mut d);
        let mut a: Vec<f64> = d.iter().map(|x| (x - dy).abs()).collect();
        let sigma = 1.4826 * median(&mut a);
        all.push(sigma);
        if best.is_none_or(|b| sigma < b.sigma) {
            best = Some(ShapeMatch {
                shift: s,
                dy,
                sigma,
                contrast: 0.0,
                null: 0.0,
            });
        }
    }
    let mut b = best?;
    b.contrast = median(&mut all) / b.sigma.max(1e-9);
    let mut ys: Vec<f64> = pts.iter().map(|p| p[1]).collect();
    let my = median(&mut ys);
    let mut a: Vec<f64> = pts.iter().map(|p| (p[1] - my).abs()).collect();
    b.null = 1.4826 * median(&mut a);
    Some(b)
}

/// Points sampled for the point-noise correlogram.
const CORR_SAMPLE: usize = 1500;

/// σ (px) of a column's miss: the frame's σ and the detector's spread in quadrature.
fn col_sigma(frame_sigma: f64, p: &Pt) -> f64 {
    frame_sigma.hypot(p[2])
}

fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return f64::INFINITY;
    }
    let mid = v.len() / 2;
    *v.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1
}

impl Sky<'_, '_> {
    fn main_f(&self) -> f64 {
        self.block.model.camera.f
    }

    /// Camera rotation (ENU from camera), position (ENU) and intrinsics of `ob` at pose `x`
    /// with the main camera's focal scaled by `fs`.
    fn pose(&self, x: &[f64], fs: f64, ob: &SkyObs) -> (Matrix3<f64>, Vector3<f64>, Intrinsics) {
        let b = self.block;
        let m = b.rotation(x);
        let fr = ob.frame;
        let cam = fr.camera;
        let f = if ob.main { cam.f * fs } else { cam.f };
        let intr = Intrinsics {
            distortion: Distortion {
                k1: cam.k1,
                ..Distortion::default()
            },
            ..Intrinsics::pinhole(f, f, cam.cx, cam.cy)
        };
        let pos = b.place(x, &(fr.centre - b.model.frames[0].centre), &m);
        (m * fr.r.transpose(), pos, intr)
    }

    fn render(&self, x: &[f64], fs: f64, ob: &SkyObs) -> View {
        let (rot, pos, intr) = self.pose(x, fs, ob);
        let params = CameraParams {
            position: self.enu.enu_to_geodetic(&pos),
            orientation: Orientation::from_enu_from_cam(&rot),
            intrinsics: intr,
            width: ob.frame.camera.width,
            height: ob.frame.camera.height,
            refraction_k: geo_util::DEFAULT_REFRACTION_K,
        };
        let cam = Camera::from(params);
        let agl = pos.z - self.grid.at(pos.x, pos.y).unwrap_or(0.0);
        let opts = HorizonOptions {
            sector: camera_sector(&cam, SECTOR_MARGIN_DEG.to_radians()),
            ..HorizonOptions::default()
        }
        .reach_for_height(agl);
        View {
            pano: Panorama::render(self.terrain, params.position, params.refraction_k, &opts),
            at: pos,
            cam,
        }
    }

    /// Skyline points (camera px) of `ob`, detected within `half` px of the horizon that
    /// view `v` predicts (or as given).
    fn points(&self, ob: &SkyObs, v: &View, half: f64) -> Vec<Pt> {
        let img = match &ob.source {
            Source::Points(p) => return p.clone(),
            Source::Photo(img) => img,
        };
        let (cw, ch) = (ob.frame.camera.width, ob.frame.camera.height);
        let (iw, ih) = img.dimensions();
        let (sx, sy) = (iw as f64 / cw as f64, ih as f64 / ch as f64);
        // Predicted rows every PREDICT_STEP camera columns, then the band per photo column.
        let pred: Vec<Option<f64>> = (0..cw as usize)
            .step_by(PREDICT_STEP)
            .map(|x| skyline_row(&v.cam, &v.pano, x as f64 + 0.5))
            .collect();
        let band: Vec<Option<(f64, f64)>> = (0..iw)
            .map(|xi| {
                let k = ((xi as f64 + 0.5) / sx / PREDICT_STEP as f64).floor() as usize;
                let (a, b) = (
                    pred.get(k).copied().flatten(),
                    pred.get(k + 1).copied().flatten(),
                );
                let t = ((xi as f64 + 0.5) / sx - (k * PREDICT_STEP) as f64) / PREDICT_STEP as f64;
                let y = match (a, b) {
                    (Some(a), Some(b)) => a + (b - a) * t.clamp(0.0, 1.0),
                    (a, b) => a.or(b)?,
                };
                Some(((y - half) * sy, (y + half) * sy))
            })
            .collect();
        let r = ImageRef {
            width: iw,
            height: ih,
            format: PixelFormat::Rgb8,
            data: img.as_raw(),
        };
        let mut sky = detect_skyline_in_band(&r, &detect_opts(), &band).scaled(cw, 1.0 / sy);
        sky.reject_jumps((cw as usize / 64).max(5), 0.03 * ch as f64);
        (0..sky.rows.len())
            .step_by((cw as usize / 256).max(1))
            .filter_map(|x| sky.rows[x].map(|y| [x as f64 + 0.5, y, f64::from(sky.spread[x])]))
            .collect()
    }

    /// Signed misses (px; ray elevation minus horizon elevation, times the focal; the
    /// predicted horizon row is about y + miss) of skyline points `pts` of `ob`, `None`
    /// where the panorama has no horizon.
    fn misses(&self, x: &[f64], fs: f64, ob: &SkyObs, v: &View, pts: &[Pt]) -> Vec<Option<f64>> {
        let (rot, pos, intr) = self.pose(x, fs, ob);
        let off = pos - v.at;
        pts.iter()
            .map(|&p| {
                let (xn, yn) = intr.from_pixel([p[0], p[1]]);
                let (az, el) = az_el(&(rot * Vector3::new(xn, yn, 1.0)));
                v.pano.skyline_el_from(&off, az).map(|s| (el - s) * intr.fx)
            })
            .collect()
    }

    /// Refines pose `x0` with the skyline term. `fits` is false when no frame's skyline fits;
    /// the pose is then that of the last round that had one.
    pub fn refine(&self, x0: &[f64; 7]) -> SkyFit {
        let n = self.pts.len() as f64;
        let c = self.c;
        let w = self.opts.weight;
        let floor = self.opts.sigma_px;
        let free_focal = self.opts.focal.is_some();
        let prior_lf = self.opts.focal.map(|(f, s)| ((f / self.main_f()).ln(), s));
        // The points' relative σ, at the DEM pose.
        let phi = self.block.inflation(self.grid, x0, self.pts);
        // The point term as a likelihood like the skyline's: Cauchy of scale σ_p on the
        // weighted misfits, with the points counting as n/τ_p independent ones. Residual
        // k·cauchy(d/σ_p, 1) = (k/σ_p)·cauchy(d, σ_p).
        let (sp, tp) = point_noise(&misfits(self.block, self.grid, x0, self.pts, &phi));
        let pk = c / (tp.sqrt() * sp);
        let np = self.pts.len();
        let point_res = |x: &[f64]| -> Vec<f64> {
            let mut r = residuals(self.block, self.grid, x, sp, self.pts, &phi)
                .as_slice()
                .to_vec();
            for v in &mut r[..np] {
                *v *= pk;
            }
            r
        };
        eprintln!(
            "sky: point term σ {sp:.1} m, τ {tp:.0} ({:.0} of {np} points independent)",
            np as f64 / tp
        );
        let mut x: Vec<f64> = x0.to_vec();
        x.push(0.0); // ln(focal / model focal)
        let nobs = self.obs.len();
        let mut views: Vec<View> = self.obs.iter().map(|o| self.render(&x, 1.0, o)).collect();
        let mut pts: Vec<Vec<Pt>> = (0..nobs)
            .map(|i| self.points(&self.obs[i], &views[i], self.opts.band_px))
            .collect();
        let mut keep: Vec<Vec<bool>> = pts.iter().map(|p| vec![true; p.len()]).collect();
        let mut used: Vec<bool> = pts.iter().map(|p| !p.is_empty()).collect();
        let signed = |x: &[f64], views: &[View], pts: &[Vec<Pt>], i: usize| {
            self.misses(&x[..7], x[7].exp(), &self.obs[i], &views[i], &pts[i])
        };
        let abs = |ms: &[Option<f64>]| ms.iter().map(|r| r.map(f64::abs)).collect::<Vec<_>>();
        let estimate = |x: &[f64], views: &[View], pts: &[Vec<Pt>]| -> Vec<(f64, f64)> {
            (0..nobs)
                .map(|i| noise(&pts[i], &signed(x, views, pts, i), floor))
                .collect()
        };
        let mut start: Vec<f64> = (0..nobs)
            .flat_map(|i| abs(&signed(&x, &views, &pts, i)).into_iter().flatten())
            .collect();
        let med0 = median(&mut start);
        let log_shape = |at: &str, views: &[View], pts: &[Vec<Pt>], half: f64| {
            for i in 0..nobs {
                if let Some(m) = shape_match(&views[i], &pts[i], half) {
                    eprintln!(
                        "sky: {} shape {at}: shift {:+.0} px, offset {:+.1} px, σ {:.1} px, flat {:.1} px, contrast {:.1}",
                        self.obs[i].name, m.shift, m.dy, m.sigma, m.null, m.contrast
                    );
                }
            }
        };
        log_shape("at DEM pose", &views, &pts, self.opts.band_px);
        let mut nz = estimate(&x, &views, &pts);
        eprintln!(
            "sky: {} points, median miss at the DEM pose {med0:.1} px; σ/τ {}",
            pts.iter().map(Vec::len).sum::<usize>(),
            nz.iter()
                .map(|(s, t)| format!("{s:.1} px/{t:.1}"))
                .collect::<Vec<_>>()
                .join(", ")
        );

        // Rounds: broad (all columns), then gated with the Cauchy scale at 2σ and σ. The
        // scale widens the basin without weakening the term near zero: a column's residual
        // is (s/σ)·cauchy(miss/s), ≈ miss/σ for small misses.
        let broad = med0.min(MAX_MEDIAN_PX);
        let rounds = [4.0, 2.0, 1.0];
        for (round, &mult) in rounds.iter().enumerate() {
            if !(0..nobs).any(|i| used[i] && keep[i].iter().any(|k| *k)) {
                break;
            }
            // Per column: Cauchy scale and gain; per frame: the likelihood's weight.
            let scales: Vec<(Vec<(f64, f64)>, f64)> = (0..nobs)
                .map(|i| {
                    let (s, t) = nz[i];
                    let cols = pts[i]
                        .iter()
                        .map(|p| {
                            let s = col_sigma(s, p);
                            let se = if round == 0 {
                                (mult * s).max(broad)
                            } else {
                                mult * s
                            };
                            (se, se / s)
                        })
                        .collect();
                    (cols, w * c / t.sqrt())
                })
                .collect();
            let nv = if free_focal { 8 } else { 7 };
            let f = |v: &DVector<f64>| -> DVector<f64> {
                let mut xv = v.as_slice().to_vec();
                if !free_focal {
                    xv.push(0.0);
                }
                let mut r = point_res(&xv[..7]);
                for (i, ob) in self.obs.iter().enumerate() {
                    let (cols, k) = &scales[i];
                    let ms = self.misses(&xv[..7], xv[7].exp(), ob, &views[i], &pts[i]);
                    for (j, m) in ms.into_iter().enumerate() {
                        let (se, gain) = cols[j];
                        r.push(match m {
                            Some(m) if used[i] && keep[i][j] => k * gain * cauchy(m / se, 1.0),
                            _ => 0.0,
                        });
                    }
                }
                if let Some((lf, s)) = prior_lf {
                    r.push(c * (xv[7] - lf) / s);
                }
                DVector::from_vec(r)
            };
            let steps = [0.02, 0.02, 0.02, 1e-3, 1.0, 1.0, 1.0, 1e-4];
            let out = minimize(
                f,
                DVector::from_column_slice(&x[..nv]),
                &steps[..nv],
                &LmOptions {
                    max_iters: 30,
                    rel_tol: 1e-7,
                    ..LmOptions::default()
                },
            );
            x[..nv].copy_from_slice(out.x.as_slice());

            // Re-render panoramas the cameras have moved away from.
            for (i, ob) in self.obs.iter().enumerate() {
                let (_, pos, _) = self.pose(&x[..7], x[7].exp(), ob);
                if (pos - views[i].at).norm() > RERENDER_M {
                    views[i] = self.render(&x, x[7].exp(), ob);
                }
            }
            // After the broad round, detect again in a narrower band around the new horizon.
            if round == 0 {
                for i in 0..nobs {
                    if used[i] {
                        // The view's camera holds the old pose: re-render for the band.
                        views[i] = self.render(&x, x[7].exp(), &self.obs[i]);
                        pts[i] = self.points(&self.obs[i], &views[i], 0.5 * self.opts.band_px);
                    }
                }
                log_shape("after round 0", &views, &pts, 0.5 * self.opts.band_px);
            }
            nz = estimate(&x, &views, &pts);
            if round + 1 == rounds.len() {
                break;
            }
            // Gate the columns for the next round, and drop frames that do not fit.
            for i in 0..nobs {
                let ms = abs(&signed(&x, &views, &pts, i));
                let mut all: Vec<f64> = ms.iter().flatten().copied().collect();
                let m = median(&mut all);
                // Outliers relative to the frame's own spread (a strut, a cloud, a hazy far
                // ridge), never tighter than GATE_MIN_PX.
                let gate = (5.0 * nz[i].0).max(GATE_MIN_PX).max(GATE_SPREAD * m);
                keep[i] = ms.iter().map(|r| r.is_some_and(|r| r < gate)).collect();
                let kept = keep[i].iter().filter(|k| **k).count();
                if m > MAX_MEDIAN_PX || (kept as f64) < MIN_KEPT * ms.len() as f64 {
                    if used[i] {
                        eprintln!(
                            "sky: {}: dropped after round {round} (median miss {m:.1} px, {kept}/{} columns within {gate:.0} px)",
                            self.obs[i].name,
                            ms.len()
                        );
                    }
                    used[i] = false;
                }
            }
        }

        // Report: the point-height cost, the skyline likelihood with dropped frames and
        // ungated or missing columns counted at the gate (so fits that drop a frame are not
        // cheaper for it), and the focal prior; all per point, on the point term's scale.
        let fs = x[7].exp();
        // With the Cauchy normalizer ln σ_p (per point, weighted like the losses), so that
        // registrations whose points scatter more (larger σ_p) do not score lower for it.
        let dem_cost = 0.5 * point_res(&x[..7]).iter().map(|v| v * v).sum::<f64>() / n
            + 0.5 * c * c * sp.ln() / tp;
        let focal_cost = prior_lf.map_or(0.0, |(lf, s)| 0.5 * (c * (x[7] - lf) / s).powi(2) / n);
        let mut sky_cost = 0.0;
        let mut frames = Vec::new();
        let mut csv = Vec::new();
        for (i, ob) in self.obs.iter().enumerate() {
            let (sigma, tau) = nz[i];
            let gate = (5.0 * sigma).max(GATE_MIN_PX);
            let signed = self.misses(&x[..7], fs, ob, &views[i], &pts[i]);
            let mut text = String::from("x,y,miss_px,kept,sigma_px\n");
            for ((p, m), k) in pts[i].iter().zip(&signed).zip(&keep[i]) {
                text += &format!(
                    "{:.1},{:.1},{},{},{:.2}\n",
                    p[0],
                    p[1],
                    m.map_or(String::new(), |m| format!("{m:.2}")),
                    u8::from(used[i] && *k),
                    col_sigma(sigma, p)
                );
            }
            csv.push((ob.name.clone(), text));
            let ms = abs(&signed);
            let mut all: Vec<f64> = ms.iter().flatten().copied().collect();
            let median_abs_px = median(&mut all);
            let k2 = (w * c).powi(2) / tau;
            for ((m, k), p) in ms.iter().zip(&keep[i]).zip(&pts[i]) {
                let m = match m {
                    Some(m) if used[i] && *k => m.min(gate),
                    _ => gate,
                };
                sky_cost += 0.5 * k2 * (1.0 + (m / col_sigma(sigma, p)).powi(2)).ln();
            }
            frames.push(SkyFrameStat {
                name: ob.name.clone(),
                points: ms.len(),
                sigma_px: sigma,
                tau,
                kept: if used[i] {
                    keep[i].iter().filter(|k| **k).count()
                } else {
                    0
                },
                median_abs_px,
                used: used[i],
            });
        }
        let mut xo = [0.0; 7];
        xo.copy_from_slice(&x[..7]);
        SkyFit {
            x: xo,
            fits: used.iter().any(|u| *u),
            focal_px: self.main_f() * fs,
            dem_cost,
            point_sigma_m: sp,
            point_tau: tp,
            sky_cost: sky_cost / n,
            focal_cost,
            frames,
            csv,
        }
    }
}

/// Detector options; the env var `SKY_DETECT` (diagnostic) overrides them, e.g.
/// `SKY_DETECT=edge_weight=12` (see `DetectOptions::with_overrides`).
fn detect_opts() -> DetectOptions {
    let o = DetectOptions::default();
    match std::env::var("SKY_DETECT") {
        Ok(s) => o.with_overrides(&s).expect("SKY_DETECT"),
        Err(_) => o,
    }
}
