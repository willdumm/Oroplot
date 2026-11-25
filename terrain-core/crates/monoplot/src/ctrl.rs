//! Control-point pose solve whose free parameters and priors follow the information
//! (docs/methods.md §5).
//!
//! [`crate::solve::solve`] decides what to solve from the number of control points alone
//! (position only with ≥ 3, focal only with ≥ 4), initialises the orientation at the prior
//! position and holds the position with the prior's σ (15 m by default), so a GPS fix that
//! is kilometres off cannot be corrected by the points. This solve instead:
//!
//! 1. **Generates pose hypotheses without the GPS position** when the points allow it:
//!    P3P over triples of points (RANSAC, so an outlier is tolerated) with ≥ 3 points, and
//!    a two-point solve with a known vertical direction (pitch and roll from the skyline
//!    or the prior) with 2 points. The prior pose, and any `starts` the caller adds (e.g.
//!    a skyline search's places), are hypotheses too.
//! 2. **Refines each hypothesis with every parameter free** (rotation, position, focal
//!    when the intrinsics allow it), with the points, the skyline against a panorama
//!    rendered where the hypothesis is (re-rendered when the solve moves), and either a
//!    ground constraint (height = DEM + eye height) or a floor (never under the ground).
//! 3. **Uses each prior only where it is needed or consistent.** After a first solve with
//!    weak priors, the data's own covariance is computed. A prior on a parameter (or, for
//!    the position, on each principal direction of the data covariance) is kept when the
//!    data constrain that direction less than the prior does, or when the two agree within
//!    [`CtrlOptions::conflict_sigma`]; otherwise (the data determine it and contradict
//!    the prior) it is dropped. So an unobservable direction is never solved without a
//!    prior, and an observable one is never held to a wrong prior.
//! 4. Picks the hypothesis with the best skyline and control-point fit (each against its
//!    own render), and reports the data-only and posterior covariance, the weakest
//!    position direction, and where one more control point would help most
//!    ([`suggest_point`]).

use crate::altitude::MIN_AGL_M;
use crate::camera::{az_el, Camera, Intrinsics, Orientation};
use crate::horizon::{self, HorizonOptions, Panorama};
use crate::lm::{self, huber, LmOptions};
use crate::project;
use crate::solve::{self, ControlPoint, PoseSigma, SolveOptions, SolveQuality, SolvedCamera};
use crate::MonoplotError;
use geo_util::{enu_from_ecef_rotation, EnuFrame, LonLatAlt};
use nalgebra::{DMatrix, DVector, Matrix2, Matrix3, SymmetricEigen, Vector2, Vector3};
use std::rc::Rc;
use terrain::{RayCastOptions, Terrain};

/// What is known about the camera's height.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeightMode {
    /// The prior's altitude is a measurement with σ = `PoseSigma::vertical_m`.
    Prior,
    /// The camera stands on the ground: height = DEM + [`CtrlOptions::eye_height_m`]
    /// with σ [`CtrlOptions::ground_sigma_m`].
    Ground,
    /// Unknown (an aircraft, a tower, a summit the DEM smooths away): no height prior;
    /// the camera is only kept above the ground.
    Unknown,
}

#[derive(Debug, Clone, Copy)]
pub struct CtrlOptions {
    pub height: HeightMode,
    pub eye_height_m: f64,
    /// σ (m) of the ground constraint: DEM error plus how high the camera is held.
    pub ground_sigma_m: f64,
    /// A prior is dropped when the data determine its direction and disagree with it by
    /// more than this many combined σ.
    pub conflict_sigma: f64,
    /// Weak horizontal prior σ (m) of the first, prior-testing solve: about the largest
    /// position error expected.
    pub weak_horizontal_m: f64,
    /// Hypotheses placed further than this (m, horizontally) from the prior position are
    /// discarded: the largest GPS error considered.
    pub radius_m: f64,
    /// Hypotheses refined against a rendered skyline.
    pub render_candidates: usize,
    /// Re-renders per hypothesis after the solve moved.
    pub polish_rounds: usize,
    /// A solve that moved further than this (m) from where its panorama was rendered is
    /// re-rendered there.
    pub rerender_m: f64,
    /// Triples tried by the P3P RANSAC (all of them when there are fewer).
    pub max_triples: usize,
}

impl Default for CtrlOptions {
    fn default() -> Self {
        Self {
            height: HeightMode::Prior,
            eye_height_m: 1.6,
            ground_sigma_m: 3.0,
            conflict_sigma: 3.0,
            weak_horizontal_m: 3000.0,
            radius_m: 5000.0,
            render_candidates: 4,
            polish_rounds: 2,
            rerender_m: 10.0,
            max_triples: 120,
        }
    }
}

/// The options of a control-point solve of `n_control` points, or `None` where
/// [`crate::solve::solve`] is the better choice (docs/methods.md §5): three points
/// determine the pose, two only with the skyline and a height, fewer never do. `height` is
/// what the caller knows about the height; `None` (nothing) leaves it to the points when
/// they can determine it, and assumes the ground otherwise.
pub fn options_for(
    n_control: usize,
    has_skyline: bool,
    height: Option<HeightMode>,
) -> Option<CtrlOptions> {
    let height = match n_control {
        0 | 1 => return None,
        2 if !has_skyline || height == Some(HeightMode::Unknown) => return None,
        2 => height.unwrap_or(HeightMode::Ground),
        _ => height.unwrap_or(HeightMode::Unknown),
    };
    Some(CtrlOptions {
        height,
        ..CtrlOptions::default()
    })
}

pub struct CtrlInput<'a> {
    pub terrain: &'a Terrain,
    /// The camera at the prior pose, with prior intrinsics (`refine_focal` lets the focal
    /// length be solved).
    pub prior: &'a Camera,
    pub sigma: PoseSigma,
    pub control: &'a [ControlPoint],
    /// Photo skyline points `[x, y]` (px).
    pub skyline: &'a [[f64; 2]],
    pub horizon: &'a HorizonOptions,
    pub solve: &'a SolveOptions,
    /// Extra starting poses, e.g. the places of a skyline-only search.
    pub starts: &'a [Camera],
}

/// Where a hypothesis came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    P3p,
    P2pVertical,
    /// Two points on the height surface, placed along their locus by the skyline.
    Locus,
    Prior,
    Start,
}

/// The least-constrained position direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WeakDirection {
    /// Unit ENU direction (east, north, up) at the camera.
    pub enu: [f64; 3],
    pub sigma_m: f64,
}

#[derive(Debug, Clone)]
pub struct CtrlResult {
    pub solved: SolvedCamera,
    /// Mean capped misfit (px) over skyline points (against a render at the solution) and
    /// control points.
    pub score_px: f64,
    pub source: Source,
    /// Data-only (control points, skyline, ground) σ of `[yaw°, pitch°, roll°, east m,
    /// north m, up m, ln focal]`; ≥ [`UNOBSERVABLE`] means the data do not constrain it.
    pub data_sigma: [f64; 7],
    /// Posterior (data and the priors kept) σ, same order.
    pub sigma: [f64; 7],
    /// Weakest position direction, data only and posterior.
    pub data_weakest: WeakDirection,
    pub weakest: WeakDirection,
    /// Priors kept, as `[yaw, pitch, roll, focal]` and the number of position directions.
    pub priors_kept: [bool; 4],
    pub position_priors_kept: usize,
    /// The position prior conflicted with well-determined data and was dropped.
    pub prior_conflict: bool,
    pub focal_solved: bool,
    pub hypotheses: usize,
    pub renders: usize,
    /// Posterior information matrix over `[yaw°, pitch°, roll°, e, n, u (, ln f)]` at the
    /// solved camera (for [`suggest_point`]).
    pub information: DMatrix<f64>,
}

/// A σ at or above this (deg, m) means the direction is not constrained by the data.
pub const UNOBSERVABLE: f64 = 1e4;
/// Ridge added to the data information so unobservable directions get σ ≈ 3·10⁴.
const INFO_RIDGE: f64 = 1e-9;
const STEPS: [f64; 7] = [1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 1e-3, 1e-6];
/// σ (m) of the floor that keeps a camera of unknown height above the ground.
const FLOOR_SIGMA_M: f64 = 1.0;
/// Weak vertical prior σ (m) when the height is unknown, so an unobservable height stays put.
const UNKNOWN_VERTICAL_M: f64 = 5000.0;
/// Factor on the orientation and focal prior σ in the first, prior-testing solve.
const WEAK_FACTOR: f64 = 10.0;
/// Coarse renders are this many times coarser in azimuth and march step.
const COARSE: f64 = 3.0;
/// Floor of the data variance factor (σ scaled by at least 0.1).
const MIN_VARIANCE_FACTOR: f64 = 0.01;
/// Misfit cap (px) of the score, as in [`crate::altitude`].
const SCORE_CAP_PX: f64 = 20.0;

fn wrap_deg(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

// ---------------------------------------------------------------------------------------
// Minimal solvers

/// Camera poses seeing world points `p` (any Cartesian frame) along unit camera-frame
/// bearings `f`: `(R, C)` with `p_i = C + s_i R f_i`, `s_i > 0`. Up to four.
///
/// Grunert's three distance equations ‖s_i f_i − s_j f_j‖ = ‖p_i − p_j‖ are reduced to one
/// unknown, s₁: the other two distances follow from two quadratics (two branches each), and
/// the roots of the third equation along each branch are bracketed on a dense grid and
/// bisected. Slower than the closed-form solvers (Kneip et al. 2011, Persson & Nordberg's
/// Lambda Twist 2018) but simple and robust; it is called at most a few hundred times.
pub fn p3p(f: &[Vector3<f64>; 3], p: &[Vector3<f64>; 3]) -> Vec<(Matrix3<f64>, Vector3<f64>)> {
    const N: usize = 4000;
    let (c12, c13, c23) = (f[0].dot(&f[1]), f[0].dot(&f[2]), f[1].dot(&f[2]));
    let (d12, d13, d23) = ((p[0] - p[1]).norm(), (p[0] - p[2]).norm(), (p[1] - p[2]).norm());
    let (q12, q13) = (1.0 - c12 * c12, 1.0 - c13 * c13);
    if q12 < 1e-14 || q13 < 1e-14 || d12 <= 0.0 || d13 <= 0.0 || d23 <= 0.0 {
        return Vec::new();
    }
    let smax = (d12 / q12.sqrt()).min(d13 / q13.sqrt());
    let mut out: Vec<(Matrix3<f64>, Vector3<f64>)> = Vec::new();
    for (g2, g3) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        let dists = |s1: f64| -> Option<(f64, f64)> {
            let r2 = (d12 * d12 - s1 * s1 * q12).max(0.0).sqrt();
            let r3 = (d13 * d13 - s1 * s1 * q13).max(0.0).sqrt();
            let (s2, s3) = (s1 * c12 + g2 * r2, s1 * c13 + g3 * r3);
            (s2 > 0.0 && s3 > 0.0).then_some((s2, s3))
        };
        let g = |s1: f64| -> Option<f64> {
            let (s2, s3) = dists(s1)?;
            Some((s2 * s2 + s3 * s3 - 2.0 * s2 * s3 * c23 - d23 * d23) / (d23 * d23))
        };
        // Denser near smax, where the square roots turn vertical.
        let at = |i: usize| smax * (std::f64::consts::FRAC_PI_2 * i as f64 / N as f64).sin();
        let mut prev: Option<(f64, f64)> = None;
        for i in 1..=N {
            let s = at(i);
            let Some(v) = g(s) else {
                prev = None;
                continue;
            };
            if let Some((sp, vp)) = prev {
                if vp == 0.0 || vp.signum() != v.signum() {
                    let (mut lo, mut hi, mut vlo) = (sp, s, vp);
                    for _ in 0..80 {
                        let mid = 0.5 * (lo + hi);
                        let Some(vm) = g(mid) else { break };
                        if vm.signum() == vlo.signum() {
                            (lo, vlo) = (mid, vm);
                        } else {
                            hi = mid;
                        }
                    }
                    let s1 = 0.5 * (lo + hi);
                    if let (Some((s2, s3)), Some(r)) = (dists(s1), g(s1)) {
                        if r.abs() < 1e-6 {
                            let x = [f[0] * s1, f[1] * s2, f[2] * s3];
                            let (rot, c) = absolute_orientation(&x, p);
                            if out
                                .iter()
                                .all(|(_, c0)| (c0 - c).norm() > 1e-6 * smax.max(1.0))
                            {
                                out.push((rot, c));
                            }
                        }
                    }
                }
            }
            prev = Some((s, v));
        }
    }
    out
}

/// Rotation R and translation C with `p_i ≈ C + R x_i` (least squares, Kabsch).
fn absolute_orientation(x: &[Vector3<f64>], p: &[Vector3<f64>]) -> (Matrix3<f64>, Vector3<f64>) {
    let n = x.len() as f64;
    let xc: Vector3<f64> = x.iter().sum::<Vector3<f64>>() / n;
    let pc: Vector3<f64> = p.iter().sum::<Vector3<f64>>() / n;
    let h: Matrix3<f64> = x
        .iter()
        .zip(p)
        .map(|(x, p)| (p - pc) * (x - xc).transpose())
        .sum();
    let svd = h.svd(true, true);
    let (u, vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    let d = (u * vt).determinant().signum();
    let r = u * Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, d)) * vt;
    (r, pc - r * xc)
}

/// Two-point pose with a known vertical: yaw (deg) and centre C (ENU of the frame `p` is
/// in, z up) from camera bearings `b` of world points `p`, given pitch and roll (deg).
///
/// With pitch and roll known, each bearing has a known elevation and an azimuth known up
/// to the yaw. For each yaw the two plan-view rays through the points meet at one place,
/// which fixes the plan position and two camera heights (one per point); the yaws where
/// the heights agree are the solutions (Kukelova et al. 2010 and Sweeney et al. 2015 solve
/// the same problem in closed form). With `ground` (a function returning the camera height
/// for a plan position), the yaws where either point's height meets the ground are
/// returned too, which needs no pitch.
pub fn p2p_vertical(
    b: &[Vector3<f64>; 2],
    p: &[Vector3<f64>; 2],
    pitch: f64,
    roll: f64,
    ground: Option<&dyn Fn(f64, f64) -> Option<f64>>,
) -> Vec<(f64, Vector3<f64>)> {
    const N: usize = 3600;
    let r0 = Orientation::new(0.0, pitch, roll).enu_from_cam();
    let v = [r0 * b[0], r0 * b[1]];
    let az = [v[0].x.atan2(v[0].y), v[1].x.atan2(v[1].y)];
    let tan_el = [
        v[0].z / v[0].x.hypot(v[0].y),
        v[1].z / v[1].x.hypot(v[1].y),
    ];
    let dp = Vector2::new(p[0].x - p[1].x, p[0].y - p[1].y);
    // Plan distances to the points and the centre for yaw `psi` (rad), if both are ahead.
    let plan = |psi: f64| -> Option<(f64, f64, Vector2<f64>)> {
        let u1 = Vector2::new((az[0] + psi).sin(), (az[0] + psi).cos());
        let u2 = Vector2::new((az[1] + psi).sin(), (az[1] + psi).cos());
        // d1 u1 − d2 u2 = p1 − p2
        let m = Matrix2::new(u1.x, -u2.x, u1.y, -u2.y);
        let det = m.determinant();
        if det.abs() < 1e-9 {
            return None;
        }
        let d = m.try_inverse()? * dp;
        (d.x > 0.0 && d.y > 0.0).then(|| (d.x, d.y, Vector2::new(p[0].x, p[0].y) - u1 * d.x))
    };
    let heights = |psi: f64| -> Option<(f64, f64, Vector2<f64>)> {
        let (d1, d2, c) = plan(psi)?;
        Some((p[0].z - d1 * tan_el[0], p[1].z - d2 * tan_el[1], c))
    };
    type Residual<'r> = Box<dyn Fn(f64) -> Option<f64> + 'r>;
    let mut fns: Vec<(Residual<'_>, bool)> = vec![(
        Box::new(|psi| heights(psi).map(|(z1, z2, _)| z1 - z2)),
        false,
    )];
    if let Some(gr) = ground {
        for k in 0..2 {
            fns.push((
                Box::new(move |psi| {
                    let (z1, z2, c) = heights(psi)?;
                    Some([z1, z2][k] - gr(c.x, c.y)?)
                }),
                true,
            ));
        }
    }
    let mut out: Vec<(f64, Vector3<f64>)> = Vec::new();
    for (f, on_ground) in &fns {
        let mut prev: Option<(f64, f64)> = None;
        for i in 0..=N {
            let psi = std::f64::consts::TAU * i as f64 / N as f64;
            let Some(val) = f(psi) else {
                prev = None;
                continue;
            };
            if let Some((pp, vp)) = prev {
                if vp.signum() != val.signum() {
                    let (mut lo, mut hi, mut vlo) = (pp, psi, vp);
                    for _ in 0..60 {
                        let mid = 0.5 * (lo + hi);
                        let Some(vm) = f(mid) else { break };
                        if vm.signum() == vlo.signum() {
                            (lo, vlo) = (mid, vm);
                        } else {
                            hi = mid;
                        }
                    }
                    let psi = 0.5 * (lo + hi);
                    if let (Some(r), Some((z1, z2, c))) = (f(psi), heights(psi)) {
                        // A sign change across a pole of the plan solve is not a root.
                        let (d1, d2, _) = plan(psi).unwrap();
                        if r.abs() < 1e-3 * (1.0 + d1 + d2) {
                            let z = if *on_ground {
                                ground.and_then(|g| g(c.x, c.y)).unwrap_or(0.5 * (z1 + z2))
                            } else {
                                0.5 * (z1 + z2)
                            };
                            let yaw = psi.to_degrees().rem_euclid(360.0);
                            let cand = Vector3::new(c.x, c.y, z);
                            if out.iter().all(|(_, q)| (q - cand).norm() > 0.5) {
                                out.push((yaw, cand));
                            }
                        }
                    }
                }
            }
            prev = Some((psi, val));
        }
    }
    out
}

// ---------------------------------------------------------------------------------------
// The model

/// A prior on one scalar parameter.
#[derive(Debug, Clone, Copy)]
struct ScalarPrior {
    center: f64,
    sigma: f64,
}

/// The priors of one solve.
#[derive(Debug, Clone)]
struct Priors {
    /// yaw, pitch, roll, ln focal.
    scalar: [Option<ScalarPrior>; 4],
    /// Position priors along unit directions of the reference ENU frame: `(dir, centre
    /// along dir, σ)`.
    position: Vec<(Vector3<f64>, f64, f64)>,
    /// The search region: plan centre (reference ENU) and radius (m). A hinge, zero inside,
    /// so it never pulls a solution that stays within it.
    bound: Option<(Vector2<f64>, f64)>,
}

/// Residuals of a pose `[yaw°, pitch°, roll°, e, n, u (, ln f)]` relative to `reference`
/// (position offsets in its ENU frame; the panorama, if any, rendered at its position).
struct Model<'a> {
    reference: Camera,
    base: Intrinsics,
    n: usize,
    control: Vec<ControlPoint>,
    skyline: &'a [[f64; 2]],
    pano: Option<&'a Panorama>,
    terrain: &'a Terrain,
    height: HeightMode,
    eye: f64,
    ground_sigma: f64,
    pixel_sigma: f64,
    skyline_sigma: f64,
    huber_k: f64,
}

impl Model<'_> {
    fn camera(&self, x: &[f64]) -> Camera {
        let pos = self
            .reference
            .frame()
            .enu_to_geodetic(&Vector3::new(x[3], x[4], x[5]));
        let cam = self
            .reference
            .with_pose(pos, Orientation::new(x[0], x[1], x[2]));
        if self.n == 7 {
            cam.with_intrinsics(self.base.scaled_focal(x[6].exp()))
        } else {
            cam
        }
    }

    /// Control points, skyline and the ground constraint (or floor).
    fn data(&self, x: &[f64], r: &mut Vec<f64>) {
        let cam = self.camera(x);
        for c in &self.control {
            match cam.project(c.world) {
                Some(p) => {
                    r.push(huber((p[0] - c.px[0]) / self.pixel_sigma, self.huber_k));
                    r.push(huber((p[1] - c.px[1]) / self.pixel_sigma, self.huber_k));
                }
                None => r.extend([1e3, 1e3]),
            }
        }
        if let Some(pano) = self.pano {
            let off = Vector3::new(x[3], x[4], x[5]);
            for &p in self.skyline {
                let (az, el) = az_el(&cam.pixel_to_enu_dir(p));
                let res = pano
                    .skyline_el_from(&off, az)
                    .map_or(0.0, |s| (el - s) * cam.intrinsics.fy / self.skyline_sigma);
                r.push(huber(res, self.huber_k));
            }
        }
        let q = cam.position;
        let ground = self.terrain.elevation(q.lon, q.lat);
        r.push(match (self.height, ground) {
            (_, None) => 0.0,
            (HeightMode::Ground, Some(g)) => (q.alt - g - self.eye) / self.ground_sigma,
            (_, Some(g)) => (g + MIN_AGL_M - q.alt).max(0.0) / FLOOR_SIGMA_M,
        });
    }

    fn prior(&self, x: &[f64], pr: &Priors, r: &mut Vec<f64>) {
        for (i, p) in pr.scalar.iter().enumerate() {
            let Some(p) = p else { continue };
            let k = if i == 3 { 6 } else { i };
            if k >= self.n {
                continue;
            }
            let d = if i == 0 {
                wrap_deg(x[0] - p.center)
            } else {
                x[k] - p.center
            };
            r.push(d / p.sigma);
        }
        let pos = Vector3::new(x[3], x[4], x[5]);
        for (dir, c, s) in &pr.position {
            r.push((dir.dot(&pos) - c) / s);
        }
        if let Some((c, radius)) = pr.bound {
            let d = (Vector2::new(pos.x, pos.y) - c).norm();
            r.push((d - radius).max(0.0) / FLOOR_SIGMA_M);
        }
    }

    /// The same model without the skyline: control points and the ground constraint.
    fn points_only(&self) -> Model<'_> {
        Model {
            reference: self.reference.clone(),
            control: self.control.clone(),
            skyline: &[],
            pano: None,
            ..*self
        }
    }

    fn residuals(&self, x: &[f64], pr: &Priors) -> DVector<f64> {
        let mut r = Vec::with_capacity(2 * self.control.len() + self.skyline.len() + 12);
        self.data(x, &mut r);
        self.prior(x, pr, &mut r);
        DVector::from_vec(r)
    }

    /// Data-only information JᵀJ at `x`.
    fn data_information(&self, x: &DVector<f64>) -> DMatrix<f64> {
        let f = |x: &DVector<f64>| {
            let mut r = Vec::new();
            self.data(x.as_slice(), &mut r);
            DVector::from_vec(r)
        };
        let m = f(x).len();
        let j = lm::jacobian(&f, x, m, &STEPS[..self.n]);
        j.transpose() * j
    }

    /// Variance factor of the data at `x` with information `info`: a 95% upper bound of
    /// χ²/r from the redundancy r = observations − rank, clamped to [[`MIN_VARIANCE_FACTOR`],
    /// 1]; 1 without redundancy. Noise-free over-determined points give the floor, so the
    /// data then outweigh every prior they determine.
    fn variance_factor(&self, x: &DVector<f64>, info: &DMatrix<f64>) -> f64 {
        let mut r = Vec::new();
        self.data(x.as_slice(), &mut r);
        // The last residual is the floor unless the camera is on the ground.
        let m = r.len() - usize::from(self.height != HeightMode::Ground);
        let chi2: f64 = r[..m].iter().map(|v| v * v).sum();
        let red = m as f64 - rank(info) as f64;
        if red < 1.0 {
            return 1.0;
        }
        (chi2 / chi2_lower(red)).clamp(MIN_VARIANCE_FACTOR, 1.0)
    }

    fn minimize(&self, x0: DVector<f64>, pr: &Priors, lm_opts: &LmOptions) -> lm::LmOutcome {
        lm::minimize(
            |x: &DVector<f64>| self.residuals(x.as_slice(), pr),
            x0,
            &STEPS[..self.n],
            lm_opts,
        )
    }
}

/// Covariance of information `info` (ridge-regularised, so unobservable directions get a
/// σ of about 3·10⁴).
fn covariance(info: &DMatrix<f64>) -> DMatrix<f64> {
    let n = info.nrows();
    let a = info + DMatrix::identity(n, n) * INFO_RIDGE;
    a.clone()
        .try_inverse()
        .unwrap_or_else(|| a.pseudo_inverse(1e-15).unwrap_or(DMatrix::zeros(n, n)))
}

/// Numerical rank of an information matrix.
fn rank(info: &DMatrix<f64>) -> usize {
    let e = info.clone().symmetric_eigen().eigenvalues;
    let top = e.max();
    if top <= 0.0 {
        return 0;
    }
    e.iter().filter(|&&v| v > 1e-9 * top).count()
}

/// The 5% quantile of χ² with `r` degrees of freedom (Wilson–Hilferty), at least 0.05·r.
fn chi2_lower(r: f64) -> f64 {
    let a = 2.0 / (9.0 * r);
    (r * (1.0 - a - 1.645 * a.sqrt()).max(0.0).powi(3)).max(0.05 * r)
}

fn sigmas(cov: &DMatrix<f64>) -> [f64; 7] {
    let mut s = [0.0; 7];
    for (i, v) in s.iter_mut().enumerate() {
        *v = if i < cov.nrows() {
            cov[(i, i)].max(0.0).sqrt()
        } else {
            0.0
        };
    }
    s
}

/// The largest-σ direction of the position block of `cov`.
fn weakest(cov: &DMatrix<f64>) -> WeakDirection {
    let block: Matrix3<f64> = cov.fixed_view::<3, 3>(3, 3).into_owned();
    let eig = SymmetricEigen::new(block);
    let (i, &l) = eig
        .eigenvalues
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .unwrap();
    let v = eig.eigenvectors.column(i);
    let v = if v.z < 0.0 || (v.z == 0.0 && v.y < 0.0) { -v } else { v.into_owned() };
    WeakDirection {
        enu: [v.x, v.y, v.z],
        sigma_m: l.max(0.0).sqrt(),
    }
}

// ---------------------------------------------------------------------------------------
// The solve

/// One hypothesis: a pose and the control points it explains.
#[derive(Clone)]
struct Hypothesis {
    camera: Camera,
    inliers: Vec<bool>,
    source: Source,
    /// Orientation still to be found from the skyline (the prior hypothesis without ≥ 2 points).
    orient_from_sky: bool,
}

/// A refined hypothesis.
struct Fit {
    camera: Camera,
    inliers: Vec<bool>,
    source: Source,
    priors: Priors,
    prior_conflict: bool,
    score: f64,
    /// CP χ² + ground + priors: ranks hypotheses before any render.
    cost: f64,
    out_iterations: usize,
    converged: bool,
}

struct Solver<'a> {
    input: &'a CtrlInput<'a>,
    opts: &'a CtrlOptions,
    focal_free: bool,
    skyline: Vec<[f64; 2]>,
    renders: std::cell::Cell<usize>,
}

impl<'a> Solver<'a> {
    fn n(&self) -> usize {
        if self.focal_free {
            7
        } else {
            6
        }
    }

    fn model<'m>(
        &'m self,
        reference: &Camera,
        inliers: &[bool],
        pano: Option<&'m Panorama>,
    ) -> Model<'m> {
        let s = self.input.solve;
        Model {
            reference: reference.with_intrinsics(self.input.prior.intrinsics),
            base: self.input.prior.intrinsics,
            n: self.n(),
            control: self
                .input
                .control
                .iter()
                .zip(inliers)
                .filter(|(_, &k)| k)
                .map(|(c, _)| *c)
                .collect(),
            skyline: if pano.is_some() { &self.skyline } else { &[] },
            pano,
            terrain: self.input.terrain,
            height: self.opts.height,
            eye: self.opts.eye_height_m,
            ground_sigma: self.opts.ground_sigma_m,
            pixel_sigma: s.pixel_sigma,
            skyline_sigma: s.skyline_sigma_px,
            huber_k: s.huber_k,
        }
    }

    /// Prior position relative to `reference`, and the prior covariance diagonal (σ², ∞ =
    /// none) of `[e, n, u]`.
    fn prior_position(&self, reference: &Camera, weak: bool) -> (Vector3<f64>, [f64; 3]) {
        let s = self.input.sigma;
        let c = reference.frame().geodetic_to_enu(self.input.prior.position);
        let h = if weak {
            self.opts.weak_horizontal_m.max(s.horizontal_m)
        } else {
            s.horizontal_m
        };
        let v = match self.opts.height {
            HeightMode::Prior if weak => s.vertical_m * 50.0,
            HeightMode::Prior => s.vertical_m,
            HeightMode::Unknown => UNKNOWN_VERTICAL_M,
            HeightMode::Ground => f64::INFINITY,
        };
        (c, [h * h, h * h, v * v])
    }

    fn scalar_priors(&self, factor: f64) -> [Option<ScalarPrior>; 4] {
        let o = self.input.prior.orientation;
        let s = self.input.sigma;
        let p = |c: f64, sg: f64| Some(ScalarPrior { center: c, sigma: sg * factor });
        [
            p(o.yaw, s.yaw_deg),
            p(o.pitch, s.pitch_deg),
            p(o.roll, s.roll_deg),
            if self.focal_free {
                p(0.0, self.input.solve.focal_log_sigma)
            } else {
                None
            },
        ]
    }

    /// Weak priors on every parameter (the first, prior-testing solve).
    fn weak_priors(&self, reference: &Camera) -> Priors {
        let (c, var) = self.prior_position(reference, true);
        let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
        Priors {
            scalar: self.scalar_priors(WEAK_FACTOR),
            position: (0..3)
                .filter(|&i| var[i].is_finite())
                .map(|i| (axes[i], c[i], var[i].sqrt()))
                .collect(),
            bound: Some(self.bound(reference)),
        }
    }

    /// The search region around the prior position, in `reference`'s ENU frame.
    fn bound(&self, reference: &Camera) -> (Vector2<f64>, f64) {
        let c = reference.frame().geodetic_to_enu(self.input.prior.position);
        (Vector2::new(c.x, c.y), self.opts.radius_m)
    }

    /// The priors kept after testing each against the data at `x`: `cov_d` is the
    /// covariance of all the data, `cov_p` of the control points (and ground) alone.
    ///
    /// A prior is kept when it is consistent with the data (within
    /// [`CtrlOptions::conflict_sigma`] combined σ of `cov_d`) and the points alone do not
    /// determine its direction better than it does. So points that over-determine a
    /// parameter are never pulled by its prior (noise-free points give the exact pose),
    /// while a skyline, whose local σ ignores its far-apart basins and DEM error, is
    /// blended with a consistent prior rather than replacing it.
    fn tested_priors(
        &self,
        reference: &Camera,
        x: &DVector<f64>,
        cov_d: &DMatrix<f64>,
        cov_p: &DMatrix<f64>,
    ) -> (Priors, bool) {
        let k = self.opts.conflict_sigma;
        let keep = |delta: f64, sd: f64, sp: f64, spts: f64| {
            spts > sp && delta.abs() <= k * sd.hypot(sp)
        };
        let mut scalar = self.scalar_priors(1.0);
        for (i, p) in scalar.iter_mut().enumerate() {
            let idx = if i == 3 { 6 } else { i };
            if let Some(q) = p {
                if idx >= x.len() {
                    continue;
                }
                let d = if i == 0 {
                    wrap_deg(x[0] - q.center)
                } else {
                    x[idx] - q.center
                };
                let s = |c: &DMatrix<f64>| c[(idx, idx)].max(0.0).sqrt();
                if !keep(d, s(cov_d), q.sigma, s(cov_p)) {
                    *p = None;
                }
            }
        }
        // Position: principal directions of the data covariance within the prior's axes.
        let (c, var) = self.prior_position(reference, false);
        let axes: Vec<usize> = (0..3).filter(|&i| var[i].is_finite()).collect();
        let m = axes.len();
        let mut position = Vec::new();
        let mut conflict = false;
        if m > 0 {
            let block = DMatrix::from_fn(m, m, |a, b| cov_d[(3 + axes[a], 3 + axes[b])]);
            let eig = SymmetricEigen::new(block);
            for j in 0..m {
                let u = eig.eigenvectors.column(j);
                let mut dir = Vector3::zeros();
                for (a, &ax) in axes.iter().enumerate() {
                    dir[ax] = u[a];
                }
                let sd = eig.eigenvalues[j].max(0.0).sqrt();
                let sp = axes
                    .iter()
                    .enumerate()
                    .map(|(a, &ax)| u[a] * u[a] * var[ax])
                    .sum::<f64>()
                    .sqrt();
                let pos = Vector3::new(x[3], x[4], x[5]);
                let delta = dir.dot(&(pos - c));
                let spts = (dir.transpose() * cov_p.fixed_view::<3, 3>(3, 3) * dir)[(0, 0)].max(0.0).sqrt();
                if keep(delta, sd, sp, spts) {
                    position.push((dir, dir.dot(&c), sp));
                } else {
                    conflict = true;
                }
            }
        }
        (Priors { scalar, position, bound: Some(self.bound(reference)) }, conflict)
    }

    fn x0(&self, reference: &Camera, cam: &Camera) -> DVector<f64> {
        let off = reference.frame().geodetic_to_enu(cam.position);
        let o = cam.orientation;
        let mut v = vec![o.yaw, o.pitch, o.roll, off.x, off.y, off.z];
        if self.focal_free {
            v.push((cam.intrinsics.fx / self.input.prior.intrinsics.fx).ln());
        }
        DVector::from_vec(v)
    }

    /// The two-pass solve of one model from `cam`: weak priors, then the tested priors.
    fn solve_model(&self, model: &Model<'_>, cam: &Camera, inliers: &[bool], source: Source) -> Fit {
        let lm_opts = self.input.solve.lm;
        let x0 = self.x0(&model.reference, cam);
        let weak = self.weak_priors(&model.reference);
        let a = model.minimize(x0, &weak, &lm_opts);
        let info_d = model.data_information(&a.x);
        let cov_d = covariance(&info_d) * model.variance_factor(&a.x, &info_d);
        let pts = model.points_only();
        let info_p = pts.data_information(&a.x);
        let cov_p = covariance(&info_p) * pts.variance_factor(&a.x, &info_p);
        let (priors, conflict) = self.tested_priors(&model.reference, &a.x, &cov_d, &cov_p);
        let b = model.minimize(a.x.clone(), &priors, &lm_opts);
        let mut camera = model.camera(b.x.as_slice());
        camera.orientation.yaw = camera.orientation.yaw.rem_euclid(360.0);
        let camera = camera.with_pose(camera.position, camera.orientation);
        Fit {
            score: f64::INFINITY,
            cost: b.cost,
            camera,
            inliers: inliers.to_vec(),
            source,
            priors,
            prior_conflict: conflict,
            out_iterations: a.iterations + b.iterations,
            converged: b.converged,
        }
    }

    fn render(&self, cam: &Camera, coarse: f64) -> Panorama {
        self.renders.set(self.renders.get() + 1);
        let agl = self
            .input
            .terrain
            .elevation(cam.position.lon, cam.position.lat)
            .map_or(0.0, |g| cam.position.alt - g);
        let full = self.input.horizon.reach_for_height(agl);
        let opts = HorizonOptions {
            bins: (full.bins as f64 / coarse).ceil() as usize,
            rel_step: full.rel_step * coarse,
            sector: horizon::camera_sector(cam, 10f64.to_radians()),
            ..full
        };
        Panorama::render(self.input.terrain, cam.position, cam.refraction_k, &opts)
    }

    /// Mean capped misfit over skyline points (against `pano`, rendered at the camera) and
    /// control points.
    fn score(&self, cam: &Camera, pano: Option<&Panorama>) -> f64 {
        let mut n = 0usize;
        let mut sum = 0.0;
        if let Some(p) = pano {
            let off = EnuFrame::new(p.origin()).geodetic_to_enu(cam.position);
            for &px in &self.skyline {
                let (az, el) = az_el(&cam.pixel_to_enu_dir(px));
                let e = p
                    .skyline_el_from(&off, az)
                    .map_or(SCORE_CAP_PX, |s| ((el - s) * cam.intrinsics.fy).abs());
                sum += e.min(SCORE_CAP_PX);
                n += 1;
            }
        }
        for c in self.input.control {
            let e = cam
                .project(c.world)
                .map_or(SCORE_CAP_PX, |p| (p[0] - c.px[0]).hypot(p[1] - c.px[1]));
            sum += e.min(SCORE_CAP_PX);
            n += 1;
        }
        if n == 0 {
            f64::INFINITY
        } else {
            sum / n as f64
        }
    }

    /// Re-classifies the control points against `cam` (inlier below the threshold), keeping
    /// at least the current set's size when fewer would remain.
    fn reclassify(&self, cam: &Camera, inliers: &[bool]) -> Vec<bool> {
        let thr = self.input.solve.inlier_threshold_px;
        let next: Vec<bool> = self
            .input
            .control
            .iter()
            .map(|c| {
                cam.project(c.world)
                    .is_some_and(|p| (p[0] - c.px[0]).hypot(p[1] - c.px[1]) < thr)
            })
            .collect();
        if next.iter().filter(|&&k| k).count() >= inliers.iter().filter(|&&k| k).count().min(2) {
            next
        } else {
            inliers.to_vec()
        }
    }

    /// Control points only (no render): the stage that places a hypothesis.
    fn fit_points(&self, h: &Hypothesis) -> Fit {
        let model = self.model(&h.camera, &h.inliers, None);
        let mut fit = self.solve_model(&model, &h.camera, &h.inliers, h.source);
        let inl = self.reclassify(&fit.camera, &fit.inliers);
        if inl != fit.inliers {
            let model = self.model(&fit.camera, &inl, None);
            fit = self.solve_model(&model, &fit.camera, &inl, h.source);
        }
        fit.score = self.score(&fit.camera, None);
        fit
    }

    /// Skyline and control points against renders where the solve is, re-rendered as it
    /// moves (`coarse` resolution); returns the best-scoring round and its panorama.
    ///
    /// A round solves against a panorama rendered where it started, which is right only
    /// near there: a far move can lower that model's cost while a render at the new place
    /// fits worse, and the rounds can then oscillate between basins. So every round is
    /// scored against a render at its own result, and the best round is kept, not the last.
    fn fit_skyline(&self, h: &Hypothesis, coarse: f64) -> (Fit, Panorama) {
        let mut cam = h.camera.clone();
        let mut pano = Rc::new(self.render(&cam, coarse));
        if h.orient_from_sky {
            let o = solve::orientation_from_skyline(&cam, &self.skyline, &pano, self.input.solve);
            cam = cam.with_pose(cam.position, o);
        }
        let mut inliers = h.inliers.clone();
        let mut best: Option<(Fit, Rc<Panorama>)> = None;
        let mut round = 0;
        loop {
            let model = self.model(&cam, &inliers, Some(&pano));
            let mut fit = self.solve_model(&model, &cam, &inliers, h.source);
            let moved = EnuFrame::new(pano.origin()).geodetic_to_enu(fit.camera.position).norm();
            let inl = self.reclassify(&fit.camera, &inliers);
            let stop = (moved <= self.opts.rerender_m && inl == inliers)
                || round >= self.opts.polish_rounds;
            // Score against a render at the solved position when it moved since the last one.
            if moved > self.opts.rerender_m {
                pano = Rc::new(self.render(&fit.camera, coarse));
            }
            fit.score = self.score(&fit.camera, Some(&pano));
            cam = fit.camera.clone();
            if best.as_ref().is_none_or(|(b, _)| fit.score < b.score) {
                best = Some((fit, Rc::clone(&pano)));
            }
            if stop {
                break;
            }
            round += 1;
            inliers = inl;
        }
        drop(pano);
        let (fit, pano) = best.expect("the loop runs at least once");
        let pano = Rc::try_unwrap(pano).unwrap_or_else(|_| unreachable!("the only reference"));
        (fit, pano)
    }
}

/// Focal scales tried by the P3P RANSAC when the focal length is free (±25%).
const FOCAL_SCALES: [f64; 11] = [0.8, 0.84, 0.88, 0.92, 0.96, 1.0, 1.04, 1.09, 1.14, 1.19, 1.25];
/// P3P hypotheses kept for refinement.
const MAX_P3P_HYPOTHESES: usize = 16;

/// P3P RANSAC over triples of control points: every pose consistent with the most points,
/// best first, with its inliers. With a free focal length and ≥ 4 points, the bearings are
/// formed with each of [`FOCAL_SCALES`] so a focal error does not hide the inliers.
fn p3p_hypotheses(input: &CtrlInput<'_>, opts: &CtrlOptions) -> Vec<Hypothesis> {
    let prior = input.prior;
    let frame = prior.frame();
    let ctl = input.control;
    let n = ctl.len();
    if n < 3 {
        return Vec::new();
    }
    let scales: &[f64] = if prior.intrinsics.refine_focal && n >= 4 {
        &FOCAL_SCALES
    } else {
        &[1.0]
    };
    let world: Vec<Vector3<f64>> = ctl.iter().map(|c| frame.geodetic_to_enu(c.world)).collect();
    let mut triples: Vec<[usize; 3]> = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            for k in j + 1..n {
                triples.push([i, j, k]);
            }
        }
    }
    if triples.len() > opts.max_triples {
        // A deterministic spread of triples.
        let step = triples.len() as f64 / opts.max_triples as f64;
        triples = (0..opts.max_triples)
            .map(|i| triples[(i as f64 * step) as usize])
            .collect();
    }
    let thr = input.solve.inlier_threshold_px;
    let mut found: Vec<(usize, f64, Hypothesis)> = Vec::new();
    for &s in scales {
        let intr = prior.intrinsics.scaled_focal(s);
        let base = prior.with_intrinsics(intr);
        let bear: Vec<Vector3<f64>> = ctl
            .iter()
            .map(|c| {
                let (x, y) = intr.from_pixel(c.px);
                Vector3::new(x, y, 1.0).normalize()
            })
            .collect();
        for t in &triples {
            let f = [bear[t[0]], bear[t[1]], bear[t[2]]];
            let p = [world[t[0]], world[t[1]], world[t[2]]];
            for (r, c) in p3p(&f, &p) {
                if c.x.hypot(c.y) > opts.radius_m {
                    continue;
                }
                let pos = frame.enu_to_geodetic(&c);
                // R is in the prior's ENU frame; the camera's orientation is in its own.
                let to_local = enu_from_ecef_rotation(pos.lon, pos.lat) * frame.rot.transpose();
                let o = Orientation::from_enu_from_cam(&(to_local * r));
                let cam = base.with_pose(pos, o);
                let errs: Vec<f64> = ctl
                    .iter()
                    .map(|c| {
                        cam.project(c.world)
                            .map_or(f64::INFINITY, |p| (p[0] - c.px[0]).hypot(p[1] - c.px[1]))
                    })
                    .collect();
                let inliers: Vec<bool> = errs.iter().map(|&e| e < thr).collect();
                let k = inliers.iter().filter(|&&b| b).count();
                let cost: f64 = errs.iter().map(|e| e.min(thr).powi(2)).sum();
                if found.iter().any(|(_, _, h)| {
                    h.camera.frame().geodetic_to_enu(cam.position).norm() < 1.0
                        && wrap_deg(h.camera.orientation.yaw - cam.orientation.yaw).abs() < 0.05
                }) {
                    continue;
                }
                found.push((
                    k,
                    cost,
                    Hypothesis {
                        camera: cam,
                        inliers,
                        source: Source::P3p,
                        orient_from_sky: false,
                    },
                ));
            }
        }
    }
    let best = found.iter().map(|f| f.0).max().unwrap_or(0);
    found.retain(|f| f.0 == best && best >= 3);
    found.sort_by(|a, b| a.1.total_cmp(&b.1));
    found.truncate(MAX_P3P_HYPOTHESES);
    found.into_iter().map(|f| f.2).collect()
}

/// Two-point known-vertical hypotheses for every pair, with pitch and roll from each of
/// `attitudes`.
fn p2p_hypotheses(
    input: &CtrlInput<'_>,
    opts: &CtrlOptions,
    attitudes: &[(f64, f64)],
) -> Vec<Hypothesis> {
    let prior = input.prior;
    let frame = prior.frame();
    let ctl = input.control;
    let terrain = input.terrain;
    let eye = opts.eye_height_m;
    let ground_fn = move |e: f64, n: f64| -> Option<f64> {
        let q = frame.enu_to_geodetic(&Vector3::new(e, n, 0.0));
        let g = terrain.elevation(q.lon, q.lat)?;
        Some(frame.geodetic_to_enu(LonLatAlt::new(q.lon, q.lat, g + eye)).z)
    };
    let ground: Option<&dyn Fn(f64, f64) -> Option<f64>> =
        (opts.height == HeightMode::Ground).then_some(&ground_fn);
    let mut out = Vec::new();
    for i in 0..ctl.len() {
        for j in i + 1..ctl.len() {
            let b = [i, j].map(|k| {
                let (x, y) = prior.intrinsics.from_pixel(ctl[k].px);
                Vector3::new(x, y, 1.0).normalize()
            });
            let p = [i, j].map(|k| frame.geodetic_to_enu(ctl[k].world));
            for &(pitch, roll) in attitudes {
                for (yaw, c) in p2p_vertical(&b, &p, pitch, roll, ground) {
                    if c.x.hypot(c.y) > opts.radius_m {
                        continue;
                    }
                    let pos = frame.enu_to_geodetic(&c);
                    let mut inliers = vec![false; ctl.len()];
                    inliers[i] = true;
                    inliers[j] = true;
                    out.push(Hypothesis {
                        camera: prior.with_pose(pos, Orientation::new(yaw, pitch, roll)),
                        inliers,
                        source: Source::P2pVertical,
                        orient_from_sky: false,
                    });
                }
            }
            if out.len() > 64 {
                return out;
            }
        }
    }
    out
}

/// Locus hypotheses kept for a render.
const MAX_LOCUS_HYPOTHESES: usize = 6;

/// Two points on a known height surface (the ground, or the prior altitude), ranked by the
/// skyline. Two bearings fix the angle the points subtend at the camera, so the camera lies
/// on a curve of the height surface (four equations, five unknowns once the height is
/// known); every place on it has one rotation that maps both bearings exactly. The curve is
/// found along rays from the prior position, each place is scored against a panorama
/// rendered at the prior (first-order parallax), and the best few distinct places are
/// returned. Needs no pitch or roll.
fn locus_hypotheses(solver: &Solver<'_>, input: &CtrlInput<'_>, opts: &CtrlOptions) -> Vec<Hypothesis> {
    let prior = input.prior;
    let frame = prior.frame();
    let ctl = input.control;
    if ctl.len() != 2 || solver.skyline.is_empty() {
        return Vec::new();
    }
    let terrain = input.terrain;
    let surface = |e: f64, n: f64| -> Option<f64> {
        let q = frame.enu_to_geodetic(&Vector3::new(e, n, 0.0));
        let alt = match opts.height {
            HeightMode::Ground => terrain.elevation(q.lon, q.lat)? + opts.eye_height_m,
            HeightMode::Prior => prior.position.alt,
            HeightMode::Unknown => return None,
        };
        Some(frame.geodetic_to_enu(LonLatAlt::new(q.lon, q.lat, alt)).z)
    };
    let b = [0, 1].map(|k| {
        let (x, y) = prior.intrinsics.from_pixel(ctl[k].px);
        Vector3::new(x, y, 1.0).normalize()
    });
    let w = [0, 1].map(|k| frame.geodetic_to_enu(ctl[k].world));
    let cos_a = b[0].dot(&b[1]);
    let place = |r: f64, phi: f64| -> Option<(Vector3<f64>, f64)> {
        let (e, n) = (r * phi.sin(), r * phi.cos());
        let c = Vector3::new(e, n, surface(e, n)?);
        let (u, v) = ((w[0] - c).normalize(), (w[1] - c).normalize());
        Some((c, u.dot(&v) - cos_a))
    };
    let triad = |a: &Vector3<f64>, b: &Vector3<f64>| {
        let s = (a + b).normalize();
        let d = (a - b).normalize();
        Matrix3::from_columns(&[s, d, s.cross(&d)])
    };
    let tb = triad(&b[0], &b[1]);
    let pano = solver.render(prior, COARSE);
    let step = 20.0;
    let mut cands: Vec<(f64, Camera)> = Vec::new();
    for ia in 0..360 {
        let phi = (ia as f64).to_radians();
        let mut prev: Option<(f64, f64)> = None;
        let mut r = 0.0;
        while r <= opts.radius_m {
            let cur = place(r, phi).map(|(_, g)| g);
            if let (Some((r0, g0)), Some(g1)) = (prev, cur) {
                if g0.signum() != g1.signum() {
                    let (mut lo, mut hi, mut glo) = (r0, r, g0);
                    for _ in 0..30 {
                        let mid = 0.5 * (lo + hi);
                        let Some((_, gm)) = place(mid, phi) else { break };
                        if gm.signum() == glo.signum() {
                            (lo, glo) = (mid, gm);
                        } else {
                            hi = mid;
                        }
                    }
                    if let Some((c, _)) = place(0.5 * (lo + hi), phi) {
                        let tw = triad(&(w[0] - c).normalize(), &(w[1] - c).normalize());
                        let rot = tw * tb.transpose();
                        let pos = frame.enu_to_geodetic(&c);
                        let to_local = enu_from_ecef_rotation(pos.lon, pos.lat) * frame.rot.transpose();
                        let cam = prior.with_pose(pos, Orientation::from_enu_from_cam(&(to_local * rot)));
                        // Both points in front of the camera.
                        if ctl.iter().all(|p| cam.project(p.world).is_some()) {
                            cands.push((solver.score(&cam, Some(&pano)), cam));
                        }
                    }
                }
            }
            prev = cur.map(|g| (r, g));
            r += step;
        }
    }
    cands.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<Hypothesis> = Vec::new();
    for (_, cam) in cands {
        if out.len() >= MAX_LOCUS_HYPOTHESES {
            break;
        }
        if out
            .iter()
            .all(|h| h.camera.frame().geodetic_to_enu(cam.position).norm() > 150.0)
        {
            out.push(Hypothesis {
                camera: cam,
                inliers: vec![true; 2],
                source: Source::Locus,
                orient_from_sky: false,
            });
        }
    }
    out
}

/// Solves the pose (see the module docs).
pub fn solve_ctrl(input: &CtrlInput<'_>, opts: &CtrlOptions) -> Result<CtrlResult, MonoplotError> {
    let prior = input.prior;
    let p = prior.position;
    input
        .terrain
        .elevation(p.lon, p.lat)
        .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let skyline = subsample(input.skyline, input.solve.skyline_max_points);
    let solver = Solver {
        input,
        opts,
        focal_free: prior.intrinsics.refine_focal,
        skyline,
        renders: std::cell::Cell::new(0),
    };
    let has_sky = !solver.skyline.is_empty();
    let n_ctl = input.control.len();
    let all = vec![true; n_ctl];

    // The prior hypothesis: orientation from the points at the prior position (≥ 2), or
    // from the skyline once rendered.
    let mut prior_h = Hypothesis {
        camera: prior.clone(),
        inliers: all.clone(),
        source: Source::Prior,
        orient_from_sky: has_sky,
    };
    if let Some((o, inl)) = solve::orientation_from_control(
        prior,
        input.control,
        input.solve.ransac_threshold_px,
        input.sigma.horizontal_m.hypot(input.sigma.vertical_m),
    ) {
        prior_h.camera = prior.with_pose(p, o);
        prior_h.inliers = inl;
        prior_h.orient_from_sky = false;
    }

    let mut hyps: Vec<Hypothesis> = p3p_hypotheses(input, opts);
    if n_ctl == 2 {
        let mut attitudes = vec![(prior.orientation.pitch, prior.orientation.roll)];
        if has_sky {
            // Pitch and roll from the skyline at the prior position.
            let (fit, _) = solver.fit_skyline(&prior_h, COARSE);
            attitudes.push((fit.camera.orientation.pitch, fit.camera.orientation.roll));
        }
        hyps.extend(p2p_hypotheses(input, opts, &attitudes));
        hyps.extend(locus_hypotheses(&solver, input, opts));
    }
    hyps.push(prior_h);
    hyps.extend(input.starts.iter().map(|c| Hypothesis {
        camera: c.clone(),
        inliers: all.clone(),
        source: Source::Start,
        orient_from_sky: false,
    }));
    let n_hyps = hyps.len();

    // Place each point-derived hypothesis with the points alone, then rank: most inliers,
    // then the cost (points, ground, priors).
    let mut fits: Vec<(Hypothesis, Fit)> = hyps
        .into_iter()
        .map(|h| {
            let fit = if matches!(h.source, Source::Start | Source::Locus) || h.orient_from_sky || n_ctl == 0 {
                Fit {
                    camera: h.camera.clone(),
                    inliers: h.inliers.clone(),
                    source: h.source,
                    priors: solver.weak_priors(&h.camera),
                    prior_conflict: false,
                    score: f64::INFINITY,
                    cost: f64::INFINITY,
                    out_iterations: 0,
                    converged: false,
                }
            } else {
                solver.fit_points(&h)
            };
            (h, fit)
        })
        .collect();
    let inl = |f: &Fit| f.inliers.iter().filter(|&&k| k).count();
    fits.sort_by(|a, b| {
        inl(&b.1)
            .cmp(&inl(&a.1))
            .then(a.1.cost.total_cmp(&b.1.cost))
    });
    // Distinct places only.
    let mut distinct: Vec<(Hypothesis, Fit)> = Vec::new();
    for (h, f) in fits {
        let same = distinct.iter().any(|(_, g)| {
            g.camera.frame().geodetic_to_enu(f.camera.position).norm() < 2.0
                && wrap_deg(g.camera.orientation.yaw - f.camera.orientation.yaw).abs() < 0.1
                && !matches!(h.source, Source::Start | Source::Locus)
        });
        if !same {
            distinct.push((h, f));
        }
    }

    let (best, pano) = if has_sky {
        // Starts and locus places are always rendered, plus the best `render_candidates`
        // others; point hypotheses refined above start from where the points put them.
        let mut queue: Vec<Hypothesis> = Vec::new();
        let mut others = 0;
        for (h, f) in &distinct {
            if !matches!(h.source, Source::Start | Source::Locus) {
                if others >= opts.render_candidates {
                    continue;
                }
                others += 1;
            }
            let mut h = h.clone();
            if h.source != Source::Start && !h.orient_from_sky && f.cost.is_finite() {
                h.camera = f.camera.clone();
                h.inliers = f.inliers.clone();
            }
            queue.push(h);
        }
        let mut best: Option<(Fit, Hypothesis)> = None;
        for h in queue {
            let (fit, _) = solver.fit_skyline(&h, COARSE);
            let better = best.as_ref().is_none_or(|(b, _)| {
                inl(&fit) > inl(b) || (inl(&fit) == inl(b) && fit.score < b.score)
            });
            if better {
                best = Some((fit, h));
            }
        }
        let (fit, h) = best.expect("the prior is always a hypothesis");
        // Final solve at full resolution from the winner.
        let h = Hypothesis {
            camera: fit.camera.clone(),
            inliers: fit.inliers.clone(),
            source: h.source,
            orient_from_sky: false,
        };
        let (fit, pano) = solver.fit_skyline(&h, 1.0);
        (fit, Some(pano))
    } else {
        let (_, f) = distinct
            .into_iter()
            .find(|(_, f)| f.cost.is_finite())
            .or(None)
            .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
        (f, None)
    };

    // Covariances at the solution, referenced to it.
    let model = solver.model(&best.camera, &best.inliers, pano.as_ref());
    let x = solver.x0(&best.camera, &best.camera);
    let info_d = model.data_information(&x);
    let cov_d = covariance(&info_d);
    // Prior information: the kept priors re-expressed at the solution's frame (the frames
    // differ by a rotation of under 0.05° within 5 km, negligible here).
    let fprior = |x: &DVector<f64>| {
        let mut r = Vec::new();
        model.prior(x.as_slice(), &best.priors, &mut r);
        DVector::from_vec(r)
    };
    let m = fprior(&x).len();
    let info = if m > 0 {
        let jp = lm::jacobian(&fprior, &x, m, &STEPS[..solver.n()]);
        &info_d + jp.transpose() * jp
    } else {
        info_d.clone()
    };
    let cov = covariance(&info);
    let mut covariance6 = [[0.0; 6]; 6];
    for (i, row) in covariance6.iter_mut().enumerate() {
        for (k, v) in row.iter_mut().enumerate() {
            *v = cov[(i, k)];
        }
    }
    let cam = best.camera.clone();
    let residuals_px: Vec<f64> = input
        .control
        .iter()
        .map(|c| {
            cam.project(c.world)
                .map_or(f64::INFINITY, |p| (p[0] - c.px[0]).hypot(p[1] - c.px[1]))
        })
        .collect();
    let rms = |v: Vec<f64>| -> Option<f64> {
        (!v.is_empty()).then(|| (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt())
    };
    let sky: Vec<f64> = pano.as_ref().map_or_else(Vec::new, |p| {
        let off = EnuFrame::new(p.origin()).geodetic_to_enu(cam.position);
        solver
            .skyline
            .iter()
            .filter_map(|&px| {
                let (az, el) = az_el(&cam.pixel_to_enu_dir(px));
                p.skyline_el_from(&off, az).map(|s| (el - s) * cam.intrinsics.fy)
            })
            .collect()
    });
    let quality = SolveQuality {
        reprojection_rms_px: rms(residuals_px
            .iter()
            .zip(&best.inliers)
            .filter(|(_, &k)| k)
            .map(|(r, _)| *r)
            .collect()),
        residuals_px,
        inliers: best.inliers.clone(),
        skyline_points: sky.len(),
        skyline_rms_px: rms(sky),
        position_solved: true,
        focal_solved: solver.focal_free,
        iterations: best.out_iterations,
        converged: best.converged,
        cost: best.cost,
    };
    let pr = &best.priors;
    Ok(CtrlResult {
        score_px: best.score,
        source: best.source,
        data_sigma: sigmas(&cov_d),
        sigma: sigmas(&cov),
        data_weakest: weakest(&cov_d),
        weakest: weakest(&cov),
        priors_kept: [0, 1, 2, 3].map(|i| pr.scalar[i].is_some()),
        position_priors_kept: pr.position.len(),
        prior_conflict: best.prior_conflict,
        focal_solved: solver.focal_free,
        hypotheses: n_hyps,
        renders: solver.renders.get(),
        information: info,
        solved: SolvedCamera {
            camera: cam,
            covariance: covariance6,
            quality,
        },
    })
}

/// Evenly subsamples at most `n` items.
fn subsample(v: &[[f64; 2]], n: usize) -> Vec<[f64; 2]> {
    if v.len() <= n {
        return v.to_vec();
    }
    (0..n).map(|i| v[i * v.len() / n]).collect()
}

/// Information (Fisher) of a pose: `JᵀJ` of the whitened control-point, skyline and
/// height residuals at `cam`, over `[yaw°, pitch°, roll°, e, n, u]` (and ln focal with
/// `focal`), with the panorama rendered at `cam`. For observability studies.
#[allow(clippy::too_many_arguments)]
pub fn information_at(
    cam: &Camera,
    terrain: &Terrain,
    control: &[ControlPoint],
    skyline: &[[f64; 2]],
    pano: Option<&Panorama>,
    height: HeightMode,
    focal: bool,
    solve: &SolveOptions,
) -> DMatrix<f64> {
    let model = Model {
        reference: cam.clone(),
        base: cam.intrinsics,
        n: if focal { 7 } else { 6 },
        control: control.to_vec(),
        skyline,
        pano,
        terrain,
        height,
        eye: cam.position.alt - terrain.elevation(cam.position.lon, cam.position.lat).unwrap_or(0.0),
        ground_sigma: CtrlOptions::default().ground_sigma_m,
        pixel_sigma: solve.pixel_sigma,
        skyline_sigma: solve.skyline_sigma_px,
        huber_k: solve.huber_k,
    };
    let mut x = vec![cam.orientation.yaw, cam.orientation.pitch, cam.orientation.roll, 0.0, 0.0, 0.0];
    if focal {
        x.push(0.0);
    }
    model.data_information(&DVector::from_vec(x))
}

/// The covariance σ of `[yaw°, pitch°, roll°, e, n, u, ln f]` and the weakest position
/// direction of information `info` (see [`information_at`]).
pub fn observability(info: &DMatrix<f64>) -> ([f64; 7], WeakDirection) {
    let cov = covariance(info);
    (sigmas(&cov), weakest(&cov))
}

/// Where one more control point would help most.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Suggestion {
    pub px: [f64; 2],
    pub world: LonLatAlt,
    pub distance_m: f64,
    /// Largest position σ (m) now, and with a point there.
    pub sigma_before_m: f64,
    pub sigma_after_m: f64,
}

/// Tries a grid of pixels over the lower part of the view (unprojected onto the terrain
/// with `cam`) and returns the one whose point would shrink the largest position σ the
/// most, given the current posterior `information` (over the parameters of
/// [`CtrlResult::information`], at `cam`).
pub fn suggest_point(
    cam: &Camera,
    terrain: &Terrain,
    information: &DMatrix<f64>,
    pixel_sigma: f64,
) -> Option<Suggestion> {
    let n = information.nrows();
    let before = weakest(&covariance(information)).sigma_m;
    let ray = RayCastOptions::default();
    let mut best: Option<Suggestion> = None;
    let (w, h) = (cam.width as f64, cam.height as f64);
    for iy in 1..8 {
        for ix in 1..12 {
            let px = [w * ix as f64 / 12.0, h * iy as f64 / 8.0];
            let Some(world) = project::unproject(cam, terrain, px, &ray) else {
                continue;
            };
            let f = |x: &DVector<f64>| {
                let pos = cam.frame().enu_to_geodetic(&Vector3::new(x[3], x[4], x[5]));
                let mut c = cam.with_pose(pos, Orientation::new(x[0], x[1], x[2]));
                if n == 7 {
                    c = c.with_intrinsics(cam.intrinsics.scaled_focal(x[6].exp()));
                }
                let p = c.project(world).unwrap_or([0.0, 0.0]);
                DVector::from_vec(vec![p[0] / pixel_sigma, p[1] / pixel_sigma])
            };
            let o = cam.orientation;
            let mut x = vec![o.yaw, o.pitch, o.roll, 0.0, 0.0, 0.0];
            if n == 7 {
                x.push(0.0);
            }
            let j = lm::jacobian(&f, &DVector::from_vec(x), 2, &STEPS[..n]);
            let after = weakest(&covariance(&(information + j.transpose() * j))).sigma_m;
            if best.as_ref().is_none_or(|b| after < b.sigma_after_m) {
                best = Some(Suggestion {
                    px,
                    world,
                    distance_m: cam.frame().geodetic_to_enu(world).norm(),
                    sigma_before_m: before,
                    sigma_after_m: after,
                });
            }
        }
    }
    best
}
