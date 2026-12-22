//! Pose solve: robust Levenberg–Marquardt over yaw/pitch/roll, an ENU
//! position offset and optionally a focal scale, combining
//! - a prior term (Mahalanobis distance to the sensor pose),
//! - a correspondence term (reprojection error of control points),
//! - a skyline term (photo skyline vs the rendered panorama skyline).
//!
//! Initialisation: with ≥ 2 control points, orientation comes from a
//! RANSAC Wahba (Kabsch) fit of bearing vectors at the prior position, which
//! tolerates arbitrary compass error. Otherwise a coarse yaw/pitch grid search
//! aligns the photo skyline with the panorama.

use crate::camera::{az_el, Camera, Orientation};
use crate::horizon::Panorama;
use crate::lm::{self, huber, LmOptions};
use crate::yaw_fft;
use geo_util::{EnuFrame, LonLatAlt, VerticalDatum};
use nalgebra::{DMatrix, DVector, Matrix2, Matrix3, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PoseSigma {
    pub horizontal_m: f64,
    pub vertical_m: f64,
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
}

impl Default for PoseSigma {
    fn default() -> Self {
        Self {
            horizontal_m: 15.0,
            vertical_m: 20.0,
            yaw_deg: 15.0,
            pitch_deg: 5.0,
            roll_deg: 3.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PosePrior {
    pub lat: f64,
    pub lon: f64,
    /// `None` → DEM height plus eye height.
    pub alt: Option<f64>,
    #[serde(default)]
    pub alt_datum: VerticalDatum,
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    #[serde(default)]
    pub sigma: PoseSigma,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Correspondence {
    /// A photo pixel matched to a map point; its height comes from the DEM.
    PixelToLonLat {
        px: [f64; 2],
        lon: f64,
        lat: f64,
        /// See [`ControlPoint::map_sigma_m`].
        #[serde(default)]
        map_sigma_m: f64,
        /// See [`ControlPoint::map_ellipse`].
        #[serde(default, skip_serializing_if = "Option::is_none")]
        map_ellipse: Option<MapEllipse>,
    },
    /// A photo pixel matched to a feature of known height (DEM datum).
    PixelToLonLatAlt {
        px: [f64; 2],
        lon: f64,
        lat: f64,
        alt: f64,
        /// See [`ControlPoint::map_sigma_m`].
        #[serde(default)]
        map_sigma_m: f64,
        /// See [`ControlPoint::map_ellipse`].
        #[serde(default, skip_serializing_if = "Option::is_none")]
        map_ellipse: Option<MapEllipse>,
    },
    /// A photo pixel aligned with a pixel of a rendered model overlay.
    PixelToModelPixel {
        photo_px: [f64; 2],
        model_px: [f64; 2],
        model_pose_id: u64,
    },
}

/// A correspondence resolved to a world point.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ControlPoint {
    pub px: [f64; 2],
    pub world: LonLatAlt,
    /// σ (m, per horizontal axis) of the map position, e.g. from the map zoom of the click;
    /// 0 for an exact point, or to take [`crate::ctrl::CtrlOptions::map_sigma_m`].
    #[serde(default)]
    pub map_sigma_m: f64,
    /// An elongated map uncertainty in place of [`ControlPoint::map_sigma_m`]: a point
    /// sampled from a ridge whose silhouette the photo shows is known well across the
    /// ridge and poorly along it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub map_ellipse: Option<MapEllipse>,
}

/// A horizontal map uncertainty with σ `sigma_along_m` along the bearing `bearing_deg`
/// (clockwise from north) and `sigma_across_m` across it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MapEllipse {
    pub sigma_along_m: f64,
    pub sigma_across_m: f64,
    pub bearing_deg: f64,
}

impl MapEllipse {
    /// The covariance (m²) in east, north.
    pub fn cov_en(&self) -> Matrix2<f64> {
        let (s, c) = self.bearing_deg.to_radians().sin_cos();
        let along = Vector2::new(s, c);
        let across = Vector2::new(c, -s);
        along * along.transpose() * self.sigma_along_m.powi(2)
            + across * across.transpose() * self.sigma_across_m.powi(2)
    }

    /// This ellipse with `extra_m` added in quadrature to both axes.
    pub fn widened(&self, extra_m: f64) -> Self {
        Self {
            sigma_along_m: self.sigma_along_m.hypot(extra_m),
            sigma_across_m: self.sigma_across_m.hypot(extra_m),
            ..*self
        }
    }
}

impl ControlPoint {
    /// An exact point, or one that takes the solve's default map σ.
    pub fn new(px: [f64; 2], world: LonLatAlt) -> Self {
        Self { px, world, map_sigma_m: 0.0, map_ellipse: None }
    }

    /// The map covariance (m², east and north): the ellipse's, else `map_sigma_m`
    /// (or `default_sigma_m` when that is 0) on both axes.
    pub fn map_cov_en(&self, default_sigma_m: f64) -> Matrix2<f64> {
        match self.map_ellipse {
            Some(e) => e.cov_en(),
            None => {
                let s = if self.map_sigma_m > 0.0 { self.map_sigma_m } else { default_sigma_m };
                Matrix2::identity() * s * s
            }
        }
    }

    /// The largest map σ (m) over horizontal directions, for code that takes one σ.
    pub fn map_sigma_max_m(&self) -> f64 {
        self.map_ellipse
            .map_or(self.map_sigma_m, |e| e.sigma_along_m.max(e.sigma_across_m))
    }

    /// This point with `extra_m` added in quadrature to its map σ (`default_sigma_m` when
    /// it has none of its own).
    pub fn widened(&self, extra_m: f64, default_sigma_m: f64) -> Self {
        match self.map_ellipse {
            Some(e) => Self { map_ellipse: Some(e.widened(extra_m)), ..*self },
            None => {
                let own = if self.map_sigma_m > 0.0 { self.map_sigma_m } else { default_sigma_m };
                Self { map_sigma_m: own.hypot(extra_m), ..*self }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PositionMode {
    /// Solve position only with ≥ 3 inlier control points.
    Auto,
    Fixed,
    Free,
}

#[derive(Debug, Clone, Copy)]
pub struct SolveOptions {
    pub pixel_sigma: f64,
    /// Huber threshold in units of sigma.
    pub huber_k: f64,
    pub skyline_sigma_px: f64,
    pub skyline_max_points: usize,
    pub position: PositionMode,
    /// Half-width of the skyline yaw search (≥ 180 searches the full circle).
    pub yaw_search_deg: f64,
    pub pitch_search_deg: f64,
    pub search_step_deg: f64,
    pub ransac_threshold_px: f64,
    /// Reprojection error (px) below which a control point counts as an
    /// inlier of a solution.
    pub inlier_threshold_px: f64,
    /// Prior σ on log focal scale when focal refinement is enabled.
    pub focal_log_sigma: f64,
    pub lm: LmOptions,
}

impl Default for SolveOptions {
    fn default() -> Self {
        Self {
            pixel_sigma: 2.0,
            huber_k: 2.0,
            skyline_sigma_px: 3.0,
            skyline_max_points: 96,
            position: PositionMode::Auto,
            yaw_search_deg: 25.0,
            pitch_search_deg: 5.0,
            search_step_deg: 0.25,
            ransac_threshold_px: 40.0,
            inlier_threshold_px: 12.0,
            focal_log_sigma: 0.05,
            lm: LmOptions::default(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SolveQuality {
    /// Reprojection error (px) per control point, in input order.
    pub residuals_px: Vec<f64>,
    pub inliers: Vec<bool>,
    /// RMS reprojection error over inliers.
    pub reprojection_rms_px: Option<f64>,
    /// RMS vertical skyline misfit (px) over points with a rendered skyline.
    pub skyline_rms_px: Option<f64>,
    pub skyline_points: usize,
    pub position_solved: bool,
    pub focal_solved: bool,
    pub iterations: usize,
    pub converged: bool,
    pub cost: f64,
}

#[derive(Debug, Clone)]
pub struct SolvedCamera {
    pub camera: Camera,
    /// Covariance over `[yaw°, pitch°, roll°, east m, north m, up m]`
    /// (zero rows/columns for parameters held fixed).
    pub covariance: [[f64; 6]; 6],
    pub quality: SolveQuality,
}

pub struct SolveInput<'a> {
    /// The camera at the prior pose, with prior intrinsics.
    pub prior: &'a Camera,
    pub sigma: PoseSigma,
    pub control: &'a [ControlPoint],
    /// Photo skyline points `[x, y]` in pixels.
    pub skyline: &'a [[f64; 2]],
    /// Panorama rendered from (near) the prior position, for the skyline term.
    pub panorama: Option<&'a Panorama>,
}

const N_PARAMS: usize = 7;
const STEPS: [f64; N_PARAMS] = [1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 1e-3, 1e-6];

fn wrap_deg(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

/// Builds the camera for full parameters `[yaw, pitch, roll, e, n, u, ln f]`.
fn camera_at(prior: &Camera, x: &[f64; N_PARAMS]) -> Camera {
    let pos = prior
        .frame()
        .enu_to_geodetic(&Vector3::new(x[3], x[4], x[5]));
    let cam = prior.with_pose(pos, Orientation::new(x[0], x[1], x[2]));
    if x[6] == 0.0 {
        cam
    } else {
        cam.with_intrinsics(prior.intrinsics.scaled_focal(x[6].exp()))
    }
}

fn bearing(cam: &Camera, px: [f64; 2]) -> Vector3<f64> {
    let (x, y) = cam.intrinsics.from_pixel(px);
    Vector3::new(x, y, 1.0).normalize()
}

/// Rotation R (ENU from camera) minimising Σ kᵢ‖wᵢ − R bᵢ‖² (Wahba's problem).
fn wahba(cam_dirs: &[Vector3<f64>], world_dirs: &[Vector3<f64>], k: &[f64]) -> Matrix3<f64> {
    let h: Matrix3<f64> = world_dirs
        .iter()
        .zip(cam_dirs)
        .zip(k)
        .map(|((w, b), k)| *k * w * b.transpose())
        .sum();
    let svd = h.svd(true, true);
    let (u, vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    let d = (u * vt).determinant().signum();
    u * Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, d)) * vt
}

/// Orientation from control-point bearings at the prior position, with RANSAC
/// over pairs. Returns the orientation and inlier flags.
///
/// Bearings are measured from the prior position, which may be off by about
/// `position_sigma_m`; that shifts a point at distance d by up to ~σ/d, so
/// each point's angular tolerance widens (and its weight falls) accordingly.
/// Nearby points are then kept for the LM stage rather than rejected for the
/// prior's position error.
pub fn orientation_from_control(
    prior: &Camera,
    control: &[ControlPoint],
    threshold_px: f64,
    position_sigma_m: f64,
) -> Option<(Orientation, Vec<bool>)> {
    if control.len() < 2 {
        return None;
    }
    let b: Vec<_> = control.iter().map(|c| bearing(prior, c.px)).collect();
    let enu: Vec<_> = control
        .iter()
        .map(|c| prior.apparent_enu(c.world))
        .collect();
    let w: Vec<_> = enu.iter().map(|v| v.normalize()).collect();
    let thr = threshold_px / prior.intrinsics.fx;
    let tol: Vec<f64> = enu
        .iter()
        .map(|v| thr + (2.0 * position_sigma_m / v.norm().max(1.0)).min(1.0))
        .collect();
    let weight: Vec<f64> = tol.iter().map(|t| (thr / t).powi(2)).collect();
    let classify = |r: &Matrix3<f64>| -> (Vec<bool>, f64) {
        let errs: Vec<f64> = b
            .iter()
            .zip(&w)
            .zip(&tol)
            .map(|((b, w), t)| (r * b).angle(w) / t)
            .collect();
        let inl: Vec<bool> = errs.iter().map(|&e| e < 1.0).collect();
        let score = errs.iter().zip(&weight).map(|(&e, k)| k * e.min(1.0)).sum();
        (inl, score)
    };
    let mut best: Option<(usize, f64, Vec<bool>)> = None;
    for i in 0..control.len() {
        for j in i + 1..control.len() {
            if b[i].angle(&b[j]) < 0.5f64.to_radians() {
                continue;
            }
            let r = wahba(&[b[i], b[j]], &[w[i], w[j]], &[weight[i], weight[j]]);
            let (inl, score) = classify(&r);
            let n = inl.iter().filter(|&&x| x).count();
            if best
                .as_ref()
                .is_none_or(|(bn, bs, _)| n > *bn || (n == *bn && score < *bs))
            {
                best = Some((n, score, inl));
            }
        }
    }
    let (_, _, inl) = best?;
    let ((bi, wi), ki): ((Vec<_>, Vec<_>), Vec<_>) = inl
        .iter()
        .zip(b.iter().zip(&w).zip(&weight))
        .filter(|(&k, _)| k)
        .map(|(_, ((b, w), k))| ((*b, *w), *k))
        .unzip();
    let r = wahba(&bi, &wi, &ki);
    let (inliers, _) = classify(&r);
    Some((Orientation::from_enu_from_cam(&r), inliers))
}

/// Coarse yaw/pitch search aligning the photo skyline with the panorama.
/// Rotating the camera about the vertical shifts every ray's azimuth exactly;
/// pitch is approximated as a shift in elevation angle. Over a wide yaw range an FFT
/// shortlist ([`yaw_fft`]) picks the yaws scored exactly. A search that moved the pitch
/// far is run again from the pitch it found (see [`PITCH_RECENTER_DEG`]). Returns the
/// first pass's orientation, then the re-centred pass's when it ran: their coarse costs come
/// from different pitch models and do not compare, so the caller refines each and keeps the
/// better fit.
pub fn skyline_orientations(
    prior: &Camera,
    skyline: &[[f64; 2]],
    pano: &Panorama,
    opts: &SolveOptions,
) -> Vec<Orientation> {
    let p = prior.orientation;
    let (_, dyaw, dpitch) = coarse_search(prior, skyline, pano, opts, false);
    let first = Orientation::new(p.yaw + dyaw, p.pitch + dpitch, p.roll);
    if dpitch.abs() <= PITCH_RECENTER_DEG {
        return vec![first];
    }
    // The whole yaw range again with the camera pitched to where the first pass settled,
    // at each roll of the grid; the lowest cost wins.
    let mut best = (f64::INFINITY, first);
    for droll in RECENTER_ROLLS_DEG {
        let o = Orientation::new(p.yaw, first.pitch, p.roll + droll);
        let cam = prior.with_pose(prior.position, o);
        let (cost, dyaw, dpitch) = coarse_search(&cam, skyline, pano, opts, false);
        if cost < best.0 {
            best = (cost, Orientation::new(p.yaw + dyaw, o.pitch + dpitch, o.roll));
        }
    }
    vec![first, best.1]
}

/// The coarse search models a pitch change as the same shift of every skyline point's
/// elevation, which is wrong away from the frame's centre by an amount growing with the
/// shift and the point's angle off centre. For a camera pitched ~20° from the prior (aerial
/// stills look down) the right pose's edge points then miss by more than the search's 1°
/// cost cap, and a wrong yaw can win. A first pass that moved the pitch more than this
/// (deg) is run again from the pitch it found.
const PITCH_RECENTER_DEG: f64 = 3.0;
/// Rolls (deg, from the prior's) of the re-centred pass. The search holds the roll, and a
/// roll error tilts the skyline: 2° tilts the edges of a 67° frame by ±1.2°, past the cost
/// cap. (At the prior's pitch the pitch model's own error happens to absorb some tilt, so
/// re-centring without searching the roll makes rolled frames worse.) A 3° step leaves at
/// most 1.5° of roll, under the cap at the edges of frames up to ~75° wide.
const RECENTER_ROLLS_DEG: [f64; 5] = [-6.0, -3.0, 0.0, 3.0, 6.0];

/// [`skyline_orientations`]'s search: (cost, yaw shift, pitch shift), degrees.
/// Over a wide yaw range only the yaws [`yaw_fft::yaw_candidates`] shortlists are
/// scored, unless `exhaustive`.
fn coarse_search(
    prior: &Camera,
    skyline: &[[f64; 2]],
    pano: &Panorama,
    opts: &SolveOptions,
    exhaustive: bool,
) -> (f64, f64, f64) {
    let dirs: Vec<(f64, f64)> = skyline
        .iter()
        .map(|&p| az_el(&prior.pixel_to_enu_dir(p)))
        .collect();
    let cap = 1f64.to_radians();
    let step = opts.search_step_deg;
    let yaw_half = opts.yaw_search_deg.min(180.0);
    let (ny, np) = (
        (yaw_half / step).round() as i32,
        (opts.pitch_search_deg / step).round() as i32,
    );
    // For one yaw the cost at pitch shift dp is sum_i min(|dp - d_i|, cap) with
    // d_i = sky_i - el_i (cap where the panorama has no skyline): see [`ClippedL1Grid`].
    // A d_i farther than cap outside the pitch range costs cap at every dp searched.
    let reach = (np as f64 * step).to_radians() + cap;
    let bins = pano.bins as f64;
    // Each point's azimuth in panorama bins; a yaw shift adds the same number of bins
    // to every point.
    let bin0: Vec<(f64, f64)> = dirs
        .iter()
        .map(|&(az, el)| (az.rem_euclid(TAU) / TAU * bins, el))
        .collect();
    let (x0, h, npts) = ((-np as f64 * step).to_radians(), step.to_radians(), (2 * np + 1) as usize);
    let mut grid = ClippedL1Grid::new(x0, h, npts);
    let mut best = (f64::INFINITY, 0.0, 0.0);
    let mut eval = |iy: i32| {
        let shift = (iy as f64 * step).to_radians().rem_euclid(TAU) / TAU * bins;
        let near = bin0.iter().filter_map(|&(f, el)| {
            let f = f + shift;
            let f = if f >= bins { f - bins } else { f };
            pano.skyline_el_at_bin(f)
                .map(|s| s - el)
                .filter(|x| x.abs() < reach)
        });
        let base = dirs.len() as f64 * cap;
        for (k, c) in grid.costs(near, cap).enumerate() {
            let cost = base + c;
            if cost < best.0 {
                best = (cost, iy as f64 * step, (k as i32 - np) as f64 * step);
            }
        }
    };
    let want = match exhaustive {
        true => None,
        false => yaw_fft::yaw_candidates(&bin0, pano.sky_el_bins(), x0, h, npts, cap, step, ny),
    };
    for iy in -ny..=ny {
        if want.as_ref().is_none_or(|w| w[(iy + ny) as usize]) {
            eval(iy);
        }
    }
    best
}

/// sum_i min(|x - d_i|, cap) - n cap at every grid point x_k = x0 + k h, in one pass
/// over the d_i and one over the grid (no sorting). Each term is
/// cap - ramp(x - d_i + cap) + 2 ramp(x - d_i) - ramp(x - d_i - cap) with
/// ramp(t) = max(t, 0), and a sum of ramps w_j ramp(x - b_j) at x_k is
/// x_k sum w_j - sum w_j b_j over the breakpoints b_j below x_k: bucket each b_j at
/// the first grid point above it, then prefix-sum.
struct ClippedL1Grid {
    x0: f64,
    h: f64,
    w: Vec<f64>,
    wb: Vec<f64>,
}

impl ClippedL1Grid {
    fn new(x0: f64, h: f64, n: usize) -> Self {
        Self { x0, h, w: vec![0.0; n], wb: vec![0.0; n] }
    }

    fn costs(&mut self, d: impl Iterator<Item = f64>, cap: f64) -> impl Iterator<Item = f64> + '_ {
        self.w.fill(0.0);
        self.wb.fill(0.0);
        let n = self.w.len() as f64;
        for d in d {
            for (b, w) in [(d - cap, -1.0), (d, 2.0), (d + cap, -1.0)] {
                // A breakpoint on a grid point adds a zero ramp there: either bucket is exact.
                let k = ((b - self.x0) / self.h).floor() + 1.0;
                if k < n {
                    let k = k.max(0.0) as usize;
                    self.w[k] += w;
                    self.wb[k] += w * b;
                }
            }
        }
        let (x0, h) = (self.x0, self.h);
        let (mut cw, mut cwb) = (0.0, 0.0);
        self.w.iter().zip(&self.wb).enumerate().map(move |(k, (&w, &wb))| {
            cw += w;
            cwb += wb;
            (x0 + k as f64 * h) * cw - cwb
        })
    }
}

/// Evenly subsamples at most `n` items.
fn subsample(v: &[[f64; 2]], n: usize) -> Vec<[f64; 2]> {
    if v.len() <= n {
        return v.to_vec();
    }
    (0..n).map(|i| v[i * v.len() / n]).collect()
}

pub fn solve(input: &SolveInput<'_>, start: Option<&Camera>, opts: &SolveOptions) -> SolvedCamera {
    let prior = input.prior;
    let skyline = match input.panorama {
        Some(_) => subsample(input.skyline, opts.skyline_max_points),
        None => Vec::new(),
    };

    // Initial orientations and inliers. The skyline search can give more than one start
    // (see [`skyline_orientations`]); each is refined and the lowest LM cost kept, which
    // compares because every start is fitted to the same skyline and panorama.
    let mut inliers = vec![true; input.control.len()];
    let starts: Vec<Camera> = match start {
        Some(cam) => vec![cam.clone()],
        None => {
            let mut os = vec![prior.orientation];
            if let Some((ro, inl)) = orientation_from_control(
                prior,
                input.control,
                opts.ransac_threshold_px,
                input.sigma.horizontal_m.hypot(input.sigma.vertical_m),
            ) {
                os = vec![ro];
                inliers = inl;
            } else if let (Some(pano), false) = (input.panorama, skyline.is_empty()) {
                os = skyline_orientations(prior, &skyline, pano, opts);
            }
            os.into_iter().map(|o| prior.with_pose(prior.position, o)).collect()
        }
    };
    starts
        .iter()
        .map(|init| solve_from(input, &skyline, init, inliers.clone(), opts))
        .min_by(|a, b| a.quality.cost.total_cmp(&b.quality.cost))
        .expect("at least one start")
}

/// [`solve`] from one start.
fn solve_from(
    input: &SolveInput<'_>,
    skyline: &[[f64; 2]],
    init: &Camera,
    mut inliers: Vec<bool>,
    opts: &SolveOptions,
) -> SolvedCamera {
    // RANSAC classifies bearings at the prior position, so points near the
    // camera can be rejected only because the prior position is off.
    // Re-classify every point against each solution and re-solve until the
    // inlier set settles.
    let mut sol = refine(input, skyline, init, &inliers, opts);
    for _ in 0..MAX_RECLASSIFY {
        let next: Vec<bool> = sol
            .quality
            .residuals_px
            .iter()
            .map(|&r| r < opts.inlier_threshold_px)
            .collect();
        if next == inliers || next.iter().filter(|&&k| k).count() < 2 {
            break;
        }
        inliers = next;
        sol = refine(input, skyline, &sol.camera, &inliers, opts);
    }
    sol
}

const MAX_RECLASSIFY: usize = 3;

/// Robust LM from `init` over the inlier control points and the skyline.
fn refine(
    input: &SolveInput<'_>,
    skyline: &[[f64; 2]],
    init: &Camera,
    inliers: &[bool],
    opts: &SolveOptions,
) -> SolvedCamera {
    let prior = input.prior;
    let control: Vec<ControlPoint> = input
        .control
        .iter()
        .zip(inliers)
        .filter(|(_, &k)| k)
        .map(|(c, _)| *c)
        .collect();

    let position_free = match opts.position {
        PositionMode::Free => true,
        PositionMode::Fixed => false,
        PositionMode::Auto => control.len() >= 3,
    };
    let focal_free = prior.intrinsics.refine_focal && control.len() >= 4;
    let free: Vec<usize> = (0..3)
        .chain(if position_free { 3..6 } else { 0..0 })
        .chain(focal_free.then_some(6))
        .collect();

    let off = prior.frame().geodetic_to_enu(init.position);
    let full0 = [
        init.orientation.yaw,
        init.orientation.pitch,
        init.orientation.roll,
        off.x,
        off.y,
        off.z,
        (init.intrinsics.fx / prior.intrinsics.fx).ln(),
    ];
    let expand = |xf: &DVector<f64>| {
        let mut x = full0;
        for (k, &i) in free.iter().enumerate() {
            x[i] = xf[k];
        }
        x
    };

    let s = input.sigma;
    // Prior position relative to the panorama origin; the skyline term needs
    // the camera's offset from where the panorama was rendered.
    let pano_origin_off = input.panorama.map_or_else(Vector3::zeros, |p| {
        EnuFrame::new(p.origin()).geodetic_to_enu(prior.position)
    });
    let pano_offset = |x: &[f64; N_PARAMS]| pano_origin_off + Vector3::new(x[3], x[4], x[5]);
    let po = prior.orientation;
    let residuals = |xf: &DVector<f64>| -> DVector<f64> {
        let x = expand(xf);
        let cam = camera_at(prior, &x);
        let mut r = Vec::with_capacity(2 * control.len() + skyline.len() + N_PARAMS);
        for c in &control {
            match cam.project(c.world) {
                Some(p) => {
                    r.push(huber((p[0] - c.px[0]) / opts.pixel_sigma, opts.huber_k));
                    r.push(huber((p[1] - c.px[1]) / opts.pixel_sigma, opts.huber_k));
                }
                None => r.extend([1e3, 1e3]),
            }
        }
        if let Some(pano) = input.panorama {
            for &p in skyline {
                let (az, el) = az_el(&cam.pixel_to_enu_dir(p));
                let res = pano
                    .skyline_el_from(&pano_offset(&x), az)
                    .map_or(0.0, |sky| {
                        (el - sky) * cam.intrinsics.fy / opts.skyline_sigma_px
                    });
                r.push(huber(res, opts.huber_k));
            }
        }
        r.extend([
            wrap_deg(x[0] - po.yaw) / s.yaw_deg,
            (x[1] - po.pitch) / s.pitch_deg,
            (x[2] - po.roll) / s.roll_deg,
            x[3] / s.horizontal_m,
            x[4] / s.horizontal_m,
            x[5] / s.vertical_m,
            x[6] / opts.focal_log_sigma,
        ]);
        DVector::from_vec(r)
    };

    let x0 = DVector::from_iterator(free.len(), free.iter().map(|&i| full0[i]));
    let steps: Vec<f64> = free.iter().map(|&i| STEPS[i]).collect();
    // The covariance needs the Jacobian at the solution. Forward differences: half the
    // residual evaluations, as accurate at these steps (as in ctrl's solve).
    let lm_opts = LmOptions {
        jacobian: true,
        forward: true,
        ..opts.lm
    };
    let out = lm::minimize(residuals, x0, &steps, &lm_opts);
    let x = expand(&out.x);
    let mut camera = camera_at(prior, &x);
    camera.orientation.yaw = camera.orientation.yaw.rem_euclid(360.0);
    let camera = camera.with_pose(camera.position, camera.orientation);

    let covariance = covariance(
        out.jacobian.as_ref().expect("asked for the Jacobian"),
        &free,
    );
    let quality = quality(
        &camera,
        input,
        inliers,
        skyline,
        position_free,
        focal_free,
        &out,
    );
    SolvedCamera {
        camera,
        covariance,
        quality,
    }
}

fn covariance(j: &DMatrix<f64>, free: &[usize]) -> [[f64; 6]; 6] {
    let mut cov = [[0.0; 6]; 6];
    if let Some(inv) = (j.transpose() * j).try_inverse() {
        for (a, &i) in free.iter().enumerate().filter(|(_, &i)| i < 6) {
            for (b, &k) in free.iter().enumerate().filter(|(_, &k)| k < 6) {
                cov[i][k] = inv[(a, b)];
            }
        }
    }
    cov
}

fn rms(v: impl Iterator<Item = f64>) -> Option<f64> {
    let (n, ss) = v.fold((0usize, 0.0), |(n, ss), x| (n + 1, ss + x * x));
    (n > 0).then(|| (ss / n as f64).sqrt())
}

fn quality(
    cam: &Camera,
    input: &SolveInput<'_>,
    inliers: &[bool],
    skyline: &[[f64; 2]],
    position_solved: bool,
    focal_solved: bool,
    out: &lm::LmOutcome,
) -> SolveQuality {
    let residuals_px: Vec<f64> = input
        .control
        .iter()
        .map(|c| {
            cam.project(c.world)
                .map_or(f64::INFINITY, |p| (p[0] - c.px[0]).hypot(p[1] - c.px[1]))
        })
        .collect();
    let reprojection_rms_px = rms(residuals_px
        .iter()
        .zip(inliers)
        .filter(|(_, &k)| k)
        .map(|(r, _)| *r));
    let sky: Vec<f64> = input.panorama.map_or_else(Vec::new, |pano| {
        let offset = EnuFrame::new(pano.origin()).geodetic_to_enu(cam.position);
        skyline
            .iter()
            .filter_map(|&p| {
                let (az, el) = az_el(&cam.pixel_to_enu_dir(p));
                pano.skyline_el_from(&offset, az)
                    .map(|s| (el - s) * cam.intrinsics.fy)
            })
            .collect()
    });
    SolveQuality {
        residuals_px,
        inliers: inliers.to_vec(),
        reprojection_rms_px,
        skyline_rms_px: rms(sky.iter().copied()),
        skyline_points: sky.len(),
        position_solved,
        focal_solved,
        iterations: out.iterations,
        converged: out.converged,
        cost: out.cost,
    }
}

#[cfg(test)]
mod tests {
    use super::{coarse_search, ClippedL1Grid, SolveOptions};
    use crate::camera::{az_el, az_el_to_enu, Camera, Intrinsics, Orientation};
    use crate::horizon::{HorizonStep, Panorama};
    use geo_util::{LocalSphere, LonLatAlt};

    #[test]
    fn fft_yaw_shortlist_finds_exhaustive_optimum() {
        // Synthetic ridge skyline (sum of sinusoids plus bumps) in a 600-bin panorama, a
        // photo of it at a known orientation with a foreground block over part of the
        // skyline, and priors whose yaw is off by large amounts.
        let bins = 600;
        let mut r = 777u64;
        let mut rnd = || {
            r = r.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (r >> 11) as f64 / (1u64 << 53) as f64
        };
        let waves: Vec<(f64, f64, f64)> = (0..12).map(|k| (1.0 + k as f64, 1.5 / (1.0 + k as f64), rnd() * 6.3)).collect();
        let bumps: Vec<(f64, f64)> = (0..20).map(|_| (rnd() * 360.0, 0.5 + rnd() * 2.0)).collect();
        let sky_deg = |az: f64| {
            let w: f64 = waves.iter().map(|&(k, a, p)| a * (k * az.to_radians() + p).sin()).sum();
            let b: f64 = bumps
                .iter()
                .map(|&(c, a)| {
                    let d = (az - c + 540.0).rem_euclid(360.0) - 180.0;
                    a * (-(d / 1.5) * (d / 1.5)).exp()
                })
                .sum();
            3.0 + w + b
        };
        let steps = (0..bins)
            .map(|b| Some(HorizonStep { d: 5000.0, el: sky_deg((b as f64 + 0.5) * 360.0 / bins as f64).to_radians() as f32 }))
            .collect();
        let pos = LonLatAlt::new(-153.0, 57.0, 500.0);
        let pano = Panorama::from_skyline(LocalSphere::new(pos, 0.13), None, steps);
        let (w, h) = (1920u32, 1080u32);
        let intr = Intrinsics::from_35mm_equivalent(26.0, w, h);
        let truth = Orientation::new(131.3, 1.7, 0.0);
        let cam = Camera::new(pos, truth, intr, w, h);
        let skyline: Vec<[f64; 2]> = (0..w)
            .step_by(16)
            .filter_map(|x| {
                let (az, _) = az_el(&cam.pixel_to_enu_dir([x as f64 + 0.5, h as f64 / 2.0]));
                let el = sky_deg(az.to_degrees().rem_euclid(360.0)).to_radians();
                let mut p = cam.enu_dir_to_pixel(&az_el_to_enu(az, el))?;
                if (900..1200).contains(&x) {
                    p[1] -= 60.0;
                }
                Some(p)
            })
            .collect();
        let opts = SolveOptions { yaw_search_deg: 180.0, ..SolveOptions::default() };
        for (dy, dp) in [(0.0, 0.0), (97.6, 2.1), (-151.0, -3.4), (12.4, 0.8), (179.0, 0.0)] {
            let prior = Camera::new(pos, Orientation::new(truth.yaw + dy, truth.pitch + dp, 0.0), intr, w, h);
            let full = coarse_search(&prior, &skyline, &pano, &opts, true);
            let fft = coarse_search(&prior, &skyline, &pano, &opts, false);
            assert_eq!(fft, full, "prior offset ({dy}, {dp})");
            let yaw_err = (prior.orientation.yaw + full.1 - truth.yaw + 540.0).rem_euclid(360.0) - 180.0;
            assert!(yaw_err.abs() < 0.5, "prior offset ({dy}, {dp}): yaw error {yaw_err}");
        }
    }

    #[test]
    fn clipped_l1_grid_matches_direct_sum() {
        // Deterministic pseudo-random offsets, some ties, some on grid points and some
        // far outside cap.
        let mut s = 12345u64;
        let (x0, h, n) = (-0.09, 0.0025, 73);
        let d: Vec<f64> = (0..200)
            .map(|i| {
                s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                match i % 17 {
                    0 => 0.01,
                    1 => x0 + (i % 50) as f64 * h,
                    _ => ((s >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 0.3,
                }
            })
            .collect();
        let cap = 1f64.to_radians();
        let mut grid = ClippedL1Grid::new(x0, h, n);
        let costs: Vec<f64> = grid.costs(d.iter().copied(), cap).collect();
        for (k, c) in costs.iter().enumerate() {
            let x = x0 + k as f64 * h;
            let direct: f64 = d.iter().map(|&v| (x - v).abs().min(cap) - cap).sum();
            assert!((c - direct).abs() < 1e-12, "k {k}: {c} vs {direct}");
        }
    }
}
