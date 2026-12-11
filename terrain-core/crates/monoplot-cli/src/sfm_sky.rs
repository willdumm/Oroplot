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
//! strongly and a ragged one weakly. Each kept column adds ½·w²·c²/τ·(miss/σ)² (w =
//! `--sky-weight`, 1 for the plain likelihood; σ with the detector's spread in quadrature),
//! a Gaussian, because once outliers are gated what remains wrong is coherent (a shared
//! offset or tilt) and a Cauchy would price it only logarithmically. The first rounds use a
//! Cauchy to widen the basin, of scale max(4σ, the median miss at the DEM pose) and then
//! 2σ. Columns are gated after each round. When fits are compared, every detected column of
//! a used frame counts its miss capped at the gate, whether or not the fit gated it, and a
//! column with no horizon or a dropped frame's costs the gate at the frame's σ, so
//! dropping data is never cheaper than fitting it.
//!
//! Fits (the three solutions here, the turn offsets in `sfm-sweep`) are compared under one
//! reference noise model (`Noise::reference`: the sharpest σ, τ any fit measured, for the
//! points and per frame) over a fixed extent (the most points and columns any fit had),
//! from the misfits each fit saves (`Raw`). Under its own noise a wrong pose, with larger and
//! more correlated misfits, counts fewer observations and scores lower.
//!
//! Detection fails without saying so: the detector may follow a nearer ridge, a cloud bank,
//! or, where the DEM's horizon is the sea hidden in haze, coastal hills. A frame is used only
//! while its detected line has the predicted horizon's shape (`ShapeTest`: a likelihood
//! ratio against a straight line, with the columns counted as independent per correlation
//! length, at false-alarm rate `--sky-alpha`), tested at the DEM pose, after the first
//! round's re-detection and at the fitted pose (then the last round is run again without
//! the frames that failed). The test proper is at the DEM pose; later the horizon's shape
//! need only explain the line at least as well as a straight line does.
//!
//! The focal prior is a Gaussian likelihood on the same scale.
//!
//! The point heights enter this stage as a measured likelihood too: a Cauchy of the σ their
//! weighted misfits show at the DEM pose, with the points counted as n/τ independent, τ
//! from a correlogram of the misfits over ground distance (`point_noise`). Counted as
//! independent, a few thousand points sharing DEM cells and BA errors would hold the pose
//! far more stiffly than they know it (7300-7301: 27 of 3311 independent). Each point's
//! relative σ also grows where its depth is poorly known (`Block::inflation`).
//!
//! The horizon comes from a skyline-only panorama (`skyline_fast::render_skyline`: the same
//! skyline as `Panorama::render`, skipping march stretches that cannot reach it; nothing here
//! reads the visible steps below the skyline) rendered at each sky frame's position. Small
//! moves of the camera use the panorama's first-order parallax (`Panorama::skyline_el_from`), and
//! the panorama is re-rendered between rounds when the camera has moved far.
//!
//! Caveat: the BA structure was built with the model's focal. Changing the focal here moves
//! only the skyline rays, not the 3D points, which is a first-order approximation for the
//! few-percent changes the prior allows.

use crate::common::{load_photo, Res};
use crate::sfm::{cauchy, misfits, residuals, Block, Frame, Grid, Pt3, OUTSIDE};
use geo_util::EnuFrame;
use image::RgbImage;
use monoplot::camera::az_el;
use monoplot::horizon::{camera_sector, skyline_row};
use monoplot::lm::{minimize, LmOptions};
use monoplot::skyline_fast::render_skyline;
use monoplot::{
    Camera, CameraParams, Distortion, HorizonOptions, Intrinsics, Orientation, Panorama,
};
use nalgebra::{DVector, Matrix3, Vector3};
use serde::{Deserialize, Serialize};
use skyline::{detect_skyline_in_band, DetectOptions, ImageRef, PixelFormat};
use std::cell::Cell;
use std::collections::HashMap;
use std::fs;
use std::path::Path;
use std::time::Instant;
use terrain::Terrain;

/// Columns missing the horizon by more than the larger of this (px) and GATE_SPREAD times
/// their frame's median miss are dropped for the next round.
const GATE_MIN_PX: f64 = 10.0;
const GATE_SPREAD: f64 = 2.5;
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
    /// False-alarm rate of the shape test (`ShapeTest`) that a frame's detected line must
    /// pass to be used.
    pub alpha: f64,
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
    /// The pose and ln focal scale it was rendered for.
    x: [f64; 8],
}

/// Per-frame result of the skyline term.
#[derive(Serialize, Deserialize, Clone)]
pub(crate) struct SkyFrameStat {
    pub name: String,
    pub points: usize,
    /// Estimated σ (px) and correlation length (columns) of the frame's misses.
    pub sigma_px: f64,
    pub tau: f64,
    pub kept: usize,
    /// Median |miss| (px); `None` when no column has a horizon (JSON cannot hold ∞).
    pub median_abs_px: Option<f64>,
    pub used: bool,
}

#[derive(Serialize, Deserialize, Clone)]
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
    /// What the cost is made of, to score the fit under another noise model.
    pub raw: Raw,
    /// The fit's log lines, for the caller to print (fits run in parallel).
    #[serde(skip)]
    pub log: Vec<String>,
}

/// A fit's misfits, from which its cost under any noise model follows (`Raw::score`).
///
/// Each fit measures the noise (σ, τ) of its own point misfits and skyline misses, which is
/// right for weighting within the fit but not for comparing fits: a wrong pose leaves larger,
/// more correlated misfits, so its own noise model counts fewer, broader observations and
/// prices them lower (7293-7294: a 16 m fit with a frame dropped scored 1.0 against 2.8 for a
/// 2.5 m fit with both skylines at 4 px). Fits are compared under one reference (`Noise`).
#[derive(Serialize, Deserialize, Clone, Default)]
pub(crate) struct Raw {
    /// Cauchy scale (m) of the point term and the skyline weight.
    pub c: f64,
    pub w: f64,
    /// Sum of squares of the prior and barrier residuals (GPS, clearance, scale, heading).
    pub prior2: f64,
    /// Weighted point misfits (m); `OUTSIDE` off the DEM.
    pub d: Vec<f32>,
    pub frames: Vec<RawFrame>,
    pub focal_cost: f64,
}

/// One frame's signed misses (px; `None` where no horizon), the detector's spread (px) and
/// whether each column counted.
#[derive(Serialize, Deserialize, Clone, Default)]
pub(crate) struct RawFrame {
    pub miss: Vec<Option<f32>>,
    pub spread: Vec<f32>,
    pub kept: Vec<bool>,
    pub used: bool,
}

/// A noise model: the points' σ (m) and τ, and each frame's σ (px) and τ (columns), `None`
/// for a frame left out of the comparison; and the extent of the data the fits are compared
/// on: the most points and, per frame, the most skyline columns any fit had.
#[derive(Serialize, Clone, Debug)]
pub(crate) struct Noise {
    pub point: (f64, f64),
    pub frames: Vec<Option<(f64, f64)>>,
    pub n_points: usize,
    pub cols: Vec<usize>,
}

impl Noise {
    /// The sharpest noise any of `fits` measured: the points' from the fit whose points
    /// scatter least, each frame's from the fit where it scatters least while used. The best
    /// explanation's noise bounds the data's.
    ///
    /// A frame that no fit uses is left out: its detection failed at every pose compared, so
    /// it says nothing about which is right, and pricing its columns at the gate under a σ
    /// measured on a rejected line adds a large constant set by whichever fragment scattered
    /// least (IMG_3106-3107: 299 of a cost of 303, from 8 columns at σ 0.9 px; IMG_3112: 43
    /// in one run and 321 in another at the same pose).
    pub(crate) fn reference<'a>(fits: impl IntoIterator<Item = &'a SkyFit>) -> Option<Noise> {
        let fits: Vec<&SkyFit> = fits.into_iter().collect();
        let first = fits.first()?;
        let point = fits
            .iter()
            .map(|f| (f.point_sigma_m, f.point_tau))
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        let frames = (0..first.frames.len())
            .map(|i| {
                fits.iter()
                    .filter_map(|f| f.frames.get(i))
                    .filter(|s| s.used)
                    .map(|s| (s.sigma_px, s.tau))
                    .min_by(|a, b| a.0.total_cmp(&b.0))
            })
            .collect();
        let n_points = fits.iter().map(|f| f.raw.d.len()).max()?;
        let cols = (0..first.frames.len())
            .map(|i| {
                fits.iter()
                    .filter_map(|f| f.raw.frames.get(i))
                    .map(|fr| fr.miss.len())
                    .max()
                    .unwrap_or(0)
            })
            .collect();
        Some(Noise {
            point,
            frames,
            n_points,
            cols,
        })
    }
}

impl Raw {
    /// The fit's cost (per point) under noise model `r`, on the scale of `SkyFit`'s costs:
    /// a Cauchy likelihood with the points counted as n/τ independent (with the normalizer
    /// ln σ), and a Gaussian one over each used frame's columns, 1/τ each (`col_cost`), the
    /// miss capped at the reference gate; dropped frames and missing columns count at the gate.
    /// Frames the reference leaves out count nothing.
    ///
    /// Columns the fit itself gated are scored like the rest: each fit gates relative to its
    /// own median miss, so a sharper fit gates more, and charging the gate for those would
    /// reward looser fits (IMG_7276-7278: 3.6/2.9 px lost to 3.8/6.7 px over 42 gated
    /// columns against 12).
    ///
    /// Every fit is priced on the same data: the points' mean cost, and each frame over
    /// `r.cols` columns (those this fit predicts no horizon for count at the gate), per
    /// `r.n_points`. Otherwise a pose that sees less skyline, or keeps fewer points, pays
    /// less (IMG_7293-7294: a turn predicting no skyline at all scored best).
    pub(crate) fn score(&self, r: &Noise) -> f64 {
        let n = self.d.len().max(1) as f64;
        let (sp, tp) = r.point;
        let c2 = self.c * self.c;
        let pts: f64 = self
            .d
            .iter()
            .map(|&d| (1.0 + (f64::from(d) / sp).powi(2)).ln() + sp.ln())
            .sum::<f64>()
            * c2
            / (2.0 * tp);
        let mut sky = 0.0;
        for ((fr, rf), &cols) in self.frames.iter().zip(&r.frames).zip(&r.cols) {
            let Some((s, t)) = *rf else { continue };
            let gate = (5.0 * s).max(GATE_MIN_PX);
            let k2 = (self.w * self.c).powi(2) / t;
            sky += k2 * gate_cost(gate, s) * cols.saturating_sub(fr.miss.len()) as f64;
            for (m, sd) in fr.miss.iter().zip(&fr.spread) {
                sky += k2
                    * match m {
                        Some(m) if fr.used => {
                            col_cost(f64::from(*m).abs().min(gate), s.hypot(f64::from(*sd)))
                        }
                        _ => gate_cost(gate, s),
                    };
            }
        }
        (pts + 0.5 * self.prior2) / n + sky / r.n_points.max(1) as f64 + self.focal_cost
    }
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
    let (a, b) = theil_sen(&xy);
    let r: Vec<f64> = xy.iter().map(|(x, y)| y - a - b * x).collect();
    let mut d: Vec<f64> = r.iter().map(|v| v.abs()).collect();
    let sigma = (1.4826 * median(&mut d)).max(floor);
    // Integrated autocorrelation time over the inliers (within 3σ; the gate drops the
    // rest), summed while positive.
    let inl: Vec<Option<f64>> = r
        .iter()
        .map(|v| (v.abs() < 3.0 * sigma).then_some(*v))
        .collect();
    let n = inl.iter().flatten().count();
    if n < 8 {
        return (sigma, 1.0);
    }
    (sigma, autocorr_time(&inl).min(n as f64))
}

/// Robust line y = a + b·x through `xy` (Theil–Sen): robust to a block of columns on a
/// wrong ridge or a cloud. Returns (a, b).
fn theil_sen(xy: &[(f64, f64)]) -> (f64, f64) {
    let mut slopes: Vec<f64> = Vec::with_capacity(xy.len() * xy.len().saturating_sub(1) / 2);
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
    (median(&mut icpt), b)
}

/// Integrated autocorrelation time (in samples) of a series with gaps, summed while the
/// autocorrelation stays positive.
fn autocorr_time(inl: &[Option<f64>]) -> f64 {
    let vals: Vec<f64> = inl.iter().flatten().copied().collect();
    let n = vals.len();
    if n < 2 {
        return 1.0;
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
    tau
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

/// Whether a detected line is the skyline a view predicts, by its shape. Two models of
/// the detected rows y(x), each with an offset and a slope (which a pose error mostly
/// produces): a straight line (the detection has nothing to do with the predicted horizon),
/// and the predicted horizon slid sideways by the best `shift` within the band. Their
/// robust spreads are `null` and `sigma` (px). With the columns counted as `n_eff`
/// independent (columns over their correlation length τ), the log-likelihood ratio
/// `lr` = n_eff·ln(null²/sigma²) is about χ² with two degrees of freedom when the line's
/// shape is not the horizon's (shift and the horizon's own amplitude), maximized over the
/// shifts. A flat predicted horizon (the sea) explains nothing a line does not, so a line
/// detected there cannot pass however small its misses.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ShapeTest {
    pub shift: f64,
    pub sigma: f64,
    pub null: f64,
    pub n_eff: f64,
    pub lr: f64,
    /// The `lr` a line unrelated to the horizon exceeds with probability alpha.
    pub critical: f64,
}

impl ShapeTest {
    /// Whether the line is shown to be the horizon (at false-alarm rate alpha), or, once
    /// shown, `!strict`: whether the horizon's shape still explains it at least as well as
    /// a straight line. Near the fitted pose a nearly straight skyline leaves the strict test
    /// little power, and dropping a frame that fits would only lose information.
    pub(crate) fn passes(&self, strict: bool) -> bool {
        self.lr > if strict { self.critical } else { 0.0 }
    }
}

/// Tests the shape of skyline points `pts` against view `v`'s horizon, sliding it up to
/// `max_shift` px sideways; spreads are floored at `floor` px; `alpha` is the false-alarm
/// rate. `None` when too few columns have a horizon.
fn shape_test(v: &View, pts: &[Pt], max_shift: f64, floor: f64, alpha: f64) -> Option<ShapeTest> {
    if pts.len() < 8 {
        return None;
    }
    let xy: Vec<(f64, f64)> = pts.iter().map(|p| (p[0], p[1])).collect();
    let (a0, b0) = theil_sen(&xy);
    let mut r0: Vec<f64> = xy.iter().map(|(x, y)| (y - a0 - b0 * x).abs()).collect();
    let null = (1.4826 * median(&mut r0)).max(floor);
    let k = max_shift.ceil() as i64;
    // The shifted columns overlap (points every few columns, shifts of one): find each
    // column's horizon row once (`skyline_row` searches the whole column).
    let mut rows: HashMap<u64, Option<f64>> = HashMap::new();
    let mut best: Option<(f64, f64, Vec<Option<f64>>)> = None;
    for s in -k..=k {
        let s = s as f64;
        let d: Vec<Option<(f64, f64)>> = pts
            .iter()
            .map(|p| {
                let x = p[0] + s;
                rows.entry(x.to_bits())
                    .or_insert_with(|| skyline_row(&v.cam, &v.pano, x))
                    .map(|h| (p[0], h - p[1]))
            })
            .collect();
        let dd: Vec<(f64, f64)> = d.iter().flatten().copied().collect();
        if dd.len() < pts.len() / 2 || dd.len() < 8 {
            continue;
        }
        let (a, b) = theil_sen(&dd);
        let r: Vec<Option<f64>> = d.iter().map(|o| o.map(|(x, y)| y - a - b * x)).collect();
        let mut ab: Vec<f64> = r.iter().flatten().map(|v| v.abs()).collect();
        let sigma = 1.4826 * median(&mut ab);
        if best.as_ref().is_none_or(|b| sigma < b.1) {
            best = Some((s, sigma, r));
        }
    }
    let (shift, sigma, r) = best?;
    let sigma = sigma.max(floor);
    // Correlation length over the inliers (the fit's gate drops the rest).
    let inl: Vec<Option<f64>> = r
        .iter()
        .map(|v| v.filter(|v| v.abs() < 3.0 * sigma))
        .collect();
    let n = inl.iter().flatten().count() as f64;
    let tau = autocorr_time(&inl).clamp(1.0, n.max(1.0));
    let n_eff = n / tau;
    // Shifts closer than τ columns are about the same test: the best of (2k+1)/τ
    // independent ones (Šidák), each χ² with two degrees of freedom.
    let tries = ((2 * k + 1) as f64 / tau).max(1.0);
    let alpha1 = 1.0 - (1.0 - alpha).powf(1.0 / tries);
    Some(ShapeTest {
        shift,
        sigma,
        null,
        n_eff,
        lr: n_eff * (null / sigma).powi(2).ln(),
        critical: -2.0 * alpha1.ln(),
    })
}

/// The least `edge_ratio` of a detected skyline. Without an edge the ratio is about 1; lines
/// detected in open sky along a wrong pose's horizon measured 1.1-2.8 (IMG_7276-7280 f001 at
/// yaw 89: 1.3, where a 0.9 px fit to a sky gradient set the reference σ and won the sweep),
/// real skylines 5 (behind a wing) to 50, hazy ranges 15-19 (IMG_7300).
const MIN_EDGE_RATIO: f64 = 3.0;

/// Whether detected skyline points `pts` (camera px) lie on an edge of `img` (`sx`, `sy`
/// photo px per camera px): the median colour step across the line (mean RGB of a window
/// just below it minus one just above it) over the median step between that upper window
/// and the next one above, the sky's own change over the same distance. A band-limited
/// detector finds some boundary in any band, and in open sky it follows the predicted
/// horizon itself, so the misses are small whatever the pose. `None` when fewer than 8
/// columns have room for the windows.
fn edge_ratio(img: &RgbImage, pts: &[Pt], sx: f64, sy: f64) -> Option<f64> {
    let (iw, ih) = img.dimensions();
    let win = (ih as i64 / 96).max(4);
    let gap = (ih as i64 / 480).max(2);
    let mean = |x: u32, a: i64, b: i64| -> [f64; 3] {
        let mut s = [0.0; 3];
        for y in a..b {
            let p = img.get_pixel(x, y as u32).0;
            for (sk, pk) in s.iter_mut().zip(p) {
                *sk += f64::from(pk);
            }
        }
        s.map(|v| v / ((b - a) as f64 * 255.0))
    };
    let dist = |a: [f64; 3], b: [f64; 3]| {
        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
    };
    let (mut across, mut sky): (Vec<f64>, Vec<f64>) = pts
        .iter()
        .filter_map(|p| {
            let x = ((p[0] * sx) as u32).min(iw - 1);
            let y = (p[1] * sy).round() as i64;
            let top = y - gap - 2 * win;
            if top < 0 || y + gap + win > ih as i64 {
                return None;
            }
            let s = mean(x, top, top + win);
            let a = mean(x, top + win, y - gap);
            let b = mean(x, y + gap, y + gap + win);
            Some((dist(a, b), dist(s, a)))
        })
        .unzip();
    if across.len() < 8 {
        return None;
    }
    Some(median(&mut across) / median(&mut sky).max(1.0 / 255.0))
}

/// Colour distance (RGB in 0..1) from the frame's sky at which the window just above a
/// detected skyline point is an occluder, not sky. Measured on ten aircraft pairs at their
/// chosen poses: windows on the wing or strut 0.9-1.2 (the sunlit underside near the leading
/// edge 0.3-0.6), on sky 0.01-0.12 typically and up to 0.47 near the sun or under cloud.
const OCCLUDER_DIST: f64 = 0.6;
/// Lower distance at which a point next to an occluded one is occluded too (hysteresis):
/// the wing's sunlit edge, never a stretch of hazy or cloudy sky on its own.
const OCCLUDER_DIST_LO: f64 = 0.25;

/// Drops skyline points (camera px; `sx`, `sy` photo px per camera px) of `img` that lie
/// under an occluder: the window just above a real skyline is sky, while under a wing or a
/// strut the band-limited detector puts the line on the aircraft (its rivets, or its lower
/// edge over a strip of sky), where it is not the skyline (IMG_7278-7280: 27 such columns
/// kept at the chosen pose, 15-35 px off). The sky's colour is the median of those windows
/// over all points, so most points must see sky. Pose-independent: it looks only at the
/// photo just above each detection.
fn drop_occluded(img: &RgbImage, pts: &mut Vec<Pt>, sx: f64, sy: f64) {
    let (iw, ih) = img.dimensions();
    let win = (ih as i64 / 96).max(4);
    let gap = (ih as i64 / 480).max(2);
    let above: Vec<Option<[f64; 3]>> = pts
        .iter()
        .map(|p| {
            let x = ((p[0] * sx) as u32).min(iw - 1);
            let y = (p[1] * sy).round() as i64 - gap;
            (y - win >= 0 && y <= ih as i64).then(|| {
                let mut s = [0.0; 3];
                for yy in y - win..y {
                    for (sk, pk) in s.iter_mut().zip(img.get_pixel(x, yy as u32).0) {
                        *sk += f64::from(pk);
                    }
                }
                s.map(|v| v / (win as f64 * 255.0))
            })
        })
        .collect();
    let known: Vec<[f64; 3]> = above.iter().flatten().copied().collect();
    if known.len() < 8 {
        return;
    }
    let sky = [0, 1, 2].map(|c| median(&mut known.iter().map(|a| a[c]).collect::<Vec<_>>()));
    let dist: Vec<f64> = above
        .iter()
        .map(|a| {
            a.map_or(0.0, |a| {
                (0..3).map(|c| (a[c] - sky[c]).powi(2)).sum::<f64>().sqrt()
            })
        })
        .collect();
    let mut drop: Vec<bool> = dist.iter().map(|&d| d >= OCCLUDER_DIST).collect();
    // Grow each occluded run over neighbours above the lower threshold, both ways.
    for i in 1..drop.len() {
        drop[i] |= drop[i - 1] && dist[i] >= OCCLUDER_DIST_LO;
    }
    for i in (0..drop.len().saturating_sub(1)).rev() {
        drop[i] |= drop[i + 1] && dist[i] >= OCCLUDER_DIST_LO;
    }
    let mut keep = drop.iter().map(|d| !d);
    pts.retain(|_| keep.next().unwrap());
}

/// Points sampled for the point-noise correlogram.
const CORR_SAMPLE: usize = 1500;

/// σ (px) of a column's miss: the frame's σ and the detector's spread in quadrature.
fn col_sigma(frame_sigma: f64, p: &Pt) -> f64 {
    frame_sigma.hypot(p[2])
}

/// Negative log-likelihood of a kept column's |miss| `m` (px, at most the gate) of σ `s`.
/// Gaussian, not Cauchy: outlier columns are already gated out, and what remains wrong is
/// coherent (an offset or tilt shared by every column, IMG_7293-7294: 14 px at σ 4.8), which
/// a Cauchy prices only logarithmically. Over n/τ independent columns a shared offset `a`
/// costs ½(a / (σ/√(n/τ)))², the precision a detected skyline gives.
fn col_cost(m: f64, s: f64) -> f64 {
    0.5 * (m / s).powi(2)
}

/// Cost of a column that does not count (its frame dropped, or no horizon there): the gate
/// at the frame's σ, never eased by the detector's spread, which is large exactly where
/// detection is poor (IMG_7300-7301: dropping a whole frame cost less than keeping one that
/// fits at 3.6 px over fewer columns).
fn gate_cost(gate: f64, s: f64) -> f64 {
    col_cost(gate, s)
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

    /// The view of `ob` from pose `x` with the main camera's focal scaled by exp(x[7]).
    fn render(&self, x: &[f64], ob: &SkyObs) -> View {
        let (rot, pos, intr) = self.pose(x, x[7].exp(), ob);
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
            pano: render_skyline(self.terrain, params.position, params.refraction_k, &opts),
            at: pos,
            cam,
            x: x[..8].try_into().unwrap(),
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
        let mut pts: Vec<Pt> = (0..sky.rows.len())
            .step_by((cw as usize / 256).max(1))
            .filter_map(|x| sky.rows[x].map(|y| [x as f64 + 0.5, y, f64::from(sky.spread[x])]))
            .collect();
        drop_occluded(img, &mut pts, sx, sy);
        if edge_ratio(img, &pts, sx, sy).is_some_and(|r| r < MIN_EDGE_RATIO) {
            return Vec::new();
        }
        // A frame mostly of diffuse columns has no visible skyline: drop it whole, before its
        // few crisp columns (a cloud edge) can pass the gates; otherwise drop the diffuse ones.
        let (max_spread, max_share) = frame_diffuse_opts();
        let limit = max_spread * ch as f64;
        let share = diffuse_share(&pts, limit);
        if std::env::var_os("SKY_FRAME_DIFFUSE_LOG").is_some() {
            eprintln!("sky-diffuse {} n {} share {share:.3}", ob.name, pts.len());
        }
        if share > max_share {
            return Vec::new();
        }
        pts.retain(|p| p[2] <= limit);
        pts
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
        let mut log = Vec::new();
        // Time spent rendering panoramas, detecting skylines and in LM: (calls, seconds).
        let t0 = Instant::now();
        let spent: [Cell<(usize, f64)>; 3] = Default::default();
        let timed = |k: usize, t: Instant| {
            let (n, s) = spent[k].get();
            spent[k].set((n + 1, s + t.elapsed().as_secs_f64()));
        };
        let render = |x: &[f64], ob: &SkyObs| {
            let t = Instant::now();
            let v = self.render(x, ob);
            timed(0, t);
            v
        };
        // Renders frame `i` at `x` unless its view already is that render.
        let refresh = |views: &mut [View], i: usize, x: &[f64]| {
            if views[i].x[..] != x[..8] {
                views[i] = render(x, &self.obs[i]);
            }
        };
        let detect = |ob: &SkyObs, v: &View, half: f64| {
            let t = Instant::now();
            let p = self.points(ob, v, half);
            timed(1, t);
            p
        };
        let mut lm_iters = 0;
        log.push(format!(
            "sky: point term σ {sp:.1} m, τ {tp:.0} ({:.0} of {np} points independent)",
            np as f64 / tp
        ));
        let mut x: Vec<f64> = x0.to_vec();
        x.push(0.0); // ln(focal / model focal)
        let nobs = self.obs.len();
        let mut views: Vec<View> = self.obs.iter().map(|o| render(&x, o)).collect();
        let mut pts: Vec<Vec<Pt>> = (0..nobs)
            .map(|i| detect(&self.obs[i], &views[i], self.opts.band_px))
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
        // A frame is used only while its detected line has the predicted skyline's shape.
        let check_shape = |at: &str,
                           views: &[View],
                           pts: &[Vec<Pt>],
                           half: f64,
                           strict: bool,
                           used: &mut [bool],
                           log: &mut Vec<String>| {
            for i in 0..nobs {
                if !used[i] {
                    continue;
                }
                let name = &self.obs[i].name;
                match shape_test(&views[i], &pts[i], half, floor, self.opts.alpha) {
                    Some(t) => {
                        log.push(format!(
                                "sky: {name} shape {at}: shift {:+.0} px, σ {:.1} px (line {:.1} px), {:.0} effective columns, LR {:.1} (critical {:.1}){}",
                                t.shift,
                                t.sigma,
                                t.null,
                                t.n_eff,
                                t.lr,
                                t.critical,
                                if t.passes(strict) { "" } else { ": DROPPED" }
                            ));
                        used[i] &= t.passes(strict);
                    }
                    None => {
                        log.push(format!("sky: {name} shape {at}: too few columns: DROPPED"));
                        used[i] = false;
                    }
                }
            }
        };
        check_shape(
            "at DEM pose",
            &views,
            &pts,
            self.opts.band_px,
            true,
            &mut used,
            &mut log,
        );
        let mut start: Vec<f64> = (0..nobs)
            .filter(|&i| used[i])
            .flat_map(|i| abs(&signed(&x, &views, &pts, i)).into_iter().flatten())
            .collect();
        let med0 = median(&mut start);
        let mut nz = estimate(&x, &views, &pts);
        log.push(format!(
            "sky: {} points, median miss at the DEM pose {med0:.1} px; σ/τ {}",
            pts.iter().map(Vec::len).sum::<usize>(),
            nz.iter()
                .map(|(s, t)| format!("{s:.1} px/{t:.1}"))
                .collect::<Vec<_>>()
                .join(", ")
        ));

        // Rounds: broad (all columns), then gated with the Cauchy scale at 2σ, then gated and
        // Gaussian at σ (`col_cost`, the likelihood the fit is scored by). The Cauchy scale
        // widens the basin without weakening the term near zero: a column's residual is
        // (s/σ)·cauchy(miss/s), ≈ miss/σ for small misses.
        // A frame that stops passing the shape test at the fitted pose is dropped and the
        // last round run again without it.
        let mut rounds = vec![4.0, 2.0, 1.0];
        let base_rounds = rounds.len();
        let broad = med0.min(self.opts.band_px);
        let mut round = 0;
        while round < rounds.len() {
            let mult = rounds[round];
            let gaussian = round > 0 && mult == 1.0;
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
                            Some(m) if used[i] && keep[i][j] => {
                                if gaussian {
                                    k * gain * m / se
                                } else {
                                    k * gain * cauchy(m / se, 1.0)
                                }
                            }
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
            let t = Instant::now();
            let out = minimize(
                f,
                DVector::from_column_slice(&x[..nv]),
                &steps[..nv],
                &LmOptions {
                    max_iters: 30,
                    rel_tol: 1e-7,
                    jacobian: false,
                    ..LmOptions::default()
                },
            );
            timed(2, t);
            lm_iters += out.iterations;
            x[..nv].copy_from_slice(out.x.as_slice());

            // Re-render panoramas the cameras have moved away from.
            for (i, ob) in self.obs.iter().enumerate() {
                let (_, pos, _) = self.pose(&x[..7], x[7].exp(), ob);
                if (pos - views[i].at).norm() > RERENDER_M {
                    views[i] = render(&x, ob);
                }
            }
            // After the broad round, detect again in a narrower band around the new horizon.
            if round == 0 {
                for i in 0..nobs {
                    if used[i] {
                        // The view's camera may hold the old pose: re-render for the band.
                        refresh(&mut views, i, &x);
                        pts[i] = detect(&self.obs[i], &views[i], 0.5 * self.opts.band_px);
                    }
                }
                check_shape(
                    "after round 0",
                    &views,
                    &pts,
                    0.5 * self.opts.band_px,
                    false,
                    &mut used,
                    &mut log,
                );
            }
            nz = estimate(&x, &views, &pts);
            if round + 1 == rounds.len() {
                if rounds.len() == base_rounds {
                    let was = used.clone();
                    for i in 0..nobs {
                        if used[i] {
                            refresh(&mut views, i, &x);
                        }
                    }
                    check_shape(
                        "at the fit",
                        &views,
                        &pts,
                        0.5 * self.opts.band_px,
                        false,
                        &mut used,
                        &mut log,
                    );
                    if used != was && used.iter().any(|u| *u) {
                        rounds.push(1.0);
                        round += 1;
                        continue;
                    }
                }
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
                if (kept as f64) < MIN_KEPT * ms.len() as f64 {
                    if used[i] {
                        log.push(format!(
                            "sky: {}: dropped after round {round} (median miss {m:.1} px, {kept}/{} columns within {gate:.0} px)",
                            self.obs[i].name,
                            ms.len()
                        ));
                    }
                    used[i] = false;
                }
            }
            round += 1;
        }

        // Report: the point-height cost, the skyline likelihood with dropped frames and
        // ungated or missing columns counted at the gate (so fits that drop a frame are not
        // cheaper for it), and the focal prior; all per point, on the point term's scale.
        let fs = x[7].exp();
        // With the Cauchy normalizer ln σ_p (per point, weighted like the losses), so that
        // registrations whose points scatter more (larger σ_p) do not score lower for it.
        let pr = point_res(&x[..7]);
        let dem_cost = 0.5 * pr.iter().map(|v| v * v).sum::<f64>() / n + 0.5 * c * c * sp.ln() / tp;
        let mut raw = Raw {
            c,
            w,
            prior2: pr[np..].iter().map(|v| v * v).sum(),
            d: misfits(self.block, self.grid, &x[..7], self.pts, &phi)
                .into_iter()
                .map(|(_, _, d)| d.unwrap_or(OUTSIDE) as f32)
                .collect(),
            frames: Vec::new(),
            focal_cost: 0.0,
        };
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
            raw.frames.push(RawFrame {
                miss: signed.iter().map(|m| m.map(|m| m as f32)).collect(),
                spread: pts[i].iter().map(|p| p[2] as f32).collect(),
                kept: keep[i].clone(),
                used: used[i],
            });
            let ms = abs(&signed);
            let mut all: Vec<f64> = ms.iter().flatten().copied().collect();
            let median_abs_px = (!all.is_empty()).then(|| median(&mut all));
            let k2 = (w * c).powi(2) / tau;
            for ((m, k), p) in ms.iter().zip(&keep[i]).zip(&pts[i]) {
                sky_cost += k2
                    * match m {
                        Some(m) if used[i] && *k => col_cost(m.min(gate), col_sigma(sigma, p)),
                        _ => gate_cost(gate, sigma),
                    };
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
        raw.focal_cost = focal_cost;
        let [(nr, tr), (nd, td), (nl, tl)] = spent.map(Cell::into_inner);
        log.push(format!(
            "sky: refined in {:.1} s: {nr} renders {tr:.1} s, {nd} detections {td:.1} s, {nl} LM rounds ({lm_iters} iterations) {tl:.1} s",
            t0.elapsed().as_secs_f64()
        ));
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
            raw,
            log,
        }
    }
}

/// Share of skyline points `pts` whose detector spread exceeds `limit_px`: columns with no
/// clear boundary. Frames without a visible skyline (cloud, haze) are mostly such columns,
/// while their few crisp ones (a cloud edge) can pass the per-column gates.
fn diffuse_share(pts: &[Pt], limit_px: f64) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    pts.iter().filter(|p| p[2] > limit_px).count() as f64 / pts.len() as f64
}

/// Detector spread (fraction of the image height) above which a column has no clear
/// boundary. On the hand-labelled Kodiak set 0.0083 cut columns > 20 px off from 23% to 3%;
/// dropping those columns alone let cloud frames' crisp leftovers pass the gates
/// (IMG_3107-3108: 31 -> 150 m from GPS), hence the frame rule below.
const DIFFUSE_SPREAD: f64 = 0.0083;

/// Share of diffuse columns above which a frame's skyline is dropped whole. Frames without a
/// visible skyline (IMG_3074-3110) measured 0.43-1.0 wherever a line was found; the 2019
/// stills' real skylines had per-frame medians 0-0.17 over the sweep's candidates (wrong
/// candidates and wing-covered IMG_7317-7318 went higher). 0.35 and 0.5 gave identical solves
/// on the pair set. Crisp false lines (IMG_3111-3113 cloud edges, share 0) are left to the gates.
const MAX_DIFFUSE_SHARE: f64 = 0.5;

/// The frame rule's (spread, share); the env var `SKY_FRAME_DIFFUSE=SPREAD,SHARE`
/// (diagnostic) overrides them.
fn frame_diffuse_opts() -> (f64, f64) {
    let Ok(s) = std::env::var("SKY_FRAME_DIFFUSE") else {
        return (DIFFUSE_SPREAD, MAX_DIFFUSE_SHARE);
    };
    let (a, b) = s.split_once(',').expect("SKY_FRAME_DIFFUSE=SPREAD,SHARE");
    (
        a.parse().expect("SKY_FRAME_DIFFUSE spread"),
        b.parse().expect("SKY_FRAME_DIFFUSE share"),
    )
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Blue sky over grey ground at row 100; a dark wing hangs over columns 150..200 down to
    /// the line, with a paler sunlit strip at 140..150 beside it, and a pale cloud patch over
    /// 40..60 away from the wing.
    /// The share counts points strictly above the limit, and an empty frame has none.
    #[test]
    fn diffuse_share_counts_points_above_limit() {
        let pts: Vec<Pt> = [0.5, 2.0, 3.0, 9.0]
            .iter()
            .enumerate()
            .map(|(i, &s)| [i as f64, 10.0, s])
            .collect();
        assert_eq!(diffuse_share(&pts, 2.0), 0.5);
        assert_eq!(diffuse_share(&pts, 10.0), 0.0);
        assert_eq!(diffuse_share(&[], 1.0), 0.0);
    }

    #[test]
    fn drop_occluded_removes_wing_columns_only() {
        let (w, h) = (256u32, 200u32);
        let img = RgbImage::from_fn(w, h, |x, y| {
            let c = if y >= 100 {
                [90, 90, 90]
            } else if (150..200).contains(&x) {
                [60, 62, 70]
            } else if (140..150).contains(&x) {
                [150, 155, 160]
            } else if (40..60).contains(&x) && y >= 80 {
                [215, 220, 225]
            } else {
                [170, 195, 225]
            };
            image::Rgb(c)
        });
        let mut pts: Vec<Pt> = (0..w)
            .step_by(2)
            .map(|x| [x as f64 + 0.5, 100.0, 1.0])
            .collect();
        drop_occluded(&img, &mut pts, 1.0, 1.0);
        let gone: Vec<u32> = (0..w)
            .step_by(2)
            .filter(|&x| !pts.iter().any(|p| p[0] as u32 == x))
            .collect();
        assert_eq!(gone, (140..200).step_by(2).collect::<Vec<_>>());
    }
}
