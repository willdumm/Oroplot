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
use std::f64::consts::TAU;
use std::rc::Rc;
use terrain::tile::pixel_size;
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
    /// σ (m, per horizontal axis) of the control points' map positions; 0 for exact ones.
    /// A map error moves a point along the terrain, so its pixel covariance is
    /// σ_px² I + σ_map² J Jᵀ, with J the projection's derivative along the DEM surface: large
    /// for near points, small for far ones.
    pub map_sigma_m: f64,
    /// With enough redundant points (≥ 2 beyond the pose's parameters), estimate a map σ
    /// common to all points from their misfits, add it to each point's own and re-solve.
    /// With ≥ 2 beyond them even with one point left out, the estimate is the smallest
    /// leave-one-out one over all points and the whole search is rerun with it.
    pub estimate_map_sigma: bool,
    /// When the control points alone determine the pose and the joint solution lies more
    /// than [`CtrlOptions::conflict_sigma`] of their σ from theirs, double the skyline σ
    /// until it does not (up to [`MAX_SKYLINE_SCALE`]): a skyline that disagrees with the
    /// DEM then gives way to the points rather than pulling them.
    pub balance_skyline: bool,
    /// Refine only [`CtrlInput::starts`] (when there are any), without generating hypotheses:
    /// a rerun that polishes an earlier result, e.g. once missing terrain tiles arrived.
    pub only_starts: bool,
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
            map_sigma_m: 0.0,
            estimate_map_sigma: true,
            balance_skyline: true,
            only_starts: false,
        }
    }
}

/// Horizontal σ (m) added in quadrature to the solved σ with two control points: the error
/// the model leaves out (DEM, map), fitted on GeoPose3K (docs/methods.md §5, "Two points").
pub const TWO_POINT_FLOOR_M: f64 = 10.0;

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
    /// The map σ (m) estimated from the points' misfits and added to each point's own
    /// ([`CtrlOptions::estimate_map_sigma`]); 0 when none was.
    pub extra_map_sigma_m: f64,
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
    let (d12, d13, d23) = (
        (p[0] - p[1]).norm(),
        (p[0] - p[2]).norm(),
        (p[1] - p[2]).norm(),
    );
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
    let tan_el = [v[0].z / v[0].x.hypot(v[0].y), v[1].z / v[1].x.hypot(v[1].y)];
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
// Map errors

/// Finite-difference step (m) of the map-error Jacobian: about the DEM's spacing, so the
/// slope is the one a map error moves along.
const MAP_STEP_M: f64 = 20.0;

/// Points beyond the pose's parameters (2 residuals each) needed to estimate an extra map
/// σ from their misfits.
const MIN_MAP_REDUNDANCY: usize = 2;
/// Largest extra map σ (m) estimated: a misfit beyond it is an outlier, not a map error.
const MAX_EXTRA_MAP_SIGMA_M: f64 = 1000.0;
/// The largest factor [`CtrlOptions::balance_skyline`] scales the skyline σ by.
const MAX_SKYLINE_SCALE: f64 = 64.0;

/// A control point with its map σ and its neighbours on the terrain, [`MAP_STEP_M`] east
/// and north.
#[derive(Debug, Clone, Copy)]
struct MapPoint {
    point: ControlPoint,
    /// σ (m) of the map position: the point's own, or the solve's default.
    sigma_m: f64,
    neighbours: [LonLatAlt; 2],
}

impl MapPoint {
    fn new(terrain: &Terrain, point: ControlPoint, default_sigma_m: f64) -> Self {
        let frame = EnuFrame::new(point.world);
        let dem = |q: LonLatAlt| terrain.elevation(q.lon, q.lat);
        let neighbours = [Vector3::x(), Vector3::y()].map(|axis| {
            let q = frame.enu_to_geodetic(&(axis * MAP_STEP_M));
            let dh = match (dem(q), dem(point.world)) {
                (Some(a), Some(b)) => a - b,
                _ => 0.0,
            };
            LonLatAlt::new(q.lon, q.lat, point.world.alt + dh)
        });
        let sigma_m = if point.map_sigma_m > 0.0 {
            point.map_sigma_m
        } else {
            default_sigma_m
        };
        Self {
            point,
            sigma_m,
            neighbours,
        }
    }

    fn all(terrain: &Terrain, control: &[ControlPoint], default_sigma_m: f64) -> Vec<Self> {
        control
            .iter()
            .map(|&c| Self::new(terrain, c, default_sigma_m))
            .collect()
    }

    /// The pixel residual, and its derivative (px per m) along the terrain east and north,
    /// as seen from `cam`.
    fn residual(&self, cam: &Camera) -> Option<(Vector2<f64>, Matrix2<f64>)> {
        let [e, n] = self.neighbours;
        let (p, pe, pn) = (
            cam.project(self.point.world)?,
            cam.project(e)?,
            cam.project(n)?,
        );
        let d = Vector2::new(p[0] - self.point.px[0], p[1] - self.point.px[1]);
        let j = Matrix2::new(pe[0] - p[0], pn[0] - p[0], pe[1] - p[1], pn[1] - p[1]) / MAP_STEP_M;
        Some((d, j))
    }

    /// The pixel covariance σ_px² I + σ_map² J Jᵀ of a residual with derivative `j`.
    fn pixel_cov(&self, j: &Matrix2<f64>, pixel_sigma: f64, extra_sigma_m: f64) -> Matrix2<f64> {
        let s2 = self.sigma_m.powi(2) + extra_sigma_m.powi(2);
        Matrix2::identity() * pixel_sigma * pixel_sigma + j * j.transpose() * s2
    }

    /// The matrix that whitens this point's pixel residual as seen from `cam`.
    fn whitener(&self, cam: &Camera, pixel_sigma: f64) -> Matrix2<f64> {
        let iso = Matrix2::identity() / pixel_sigma;
        if self.sigma_m <= 0.0 {
            return iso;
        }
        let Some((_, j)) = self.residual(cam) else {
            return iso;
        };
        self.pixel_cov(&j, pixel_sigma, 0.0)
            .cholesky()
            .and_then(|c| c.l().try_inverse())
            .unwrap_or(iso)
    }

    /// Misfit at `cam` in px, scaled so that the point's σ is `pixel_sigma` (the plain
    /// distance without a map error).
    fn misfit(&self, cam: &Camera, pixel_sigma: f64) -> f64 {
        let Some(p) = cam.project(self.point.world) else {
            return f64::INFINITY;
        };
        let d = Vector2::new(p[0] - self.point.px[0], p[1] - self.point.px[1]);
        if self.sigma_m <= 0.0 {
            return d.norm();
        }
        (self.whitener(cam, pixel_sigma) * d).norm() * pixel_sigma
    }
}

/// The map σ (m) that, added in quadrature to each inlier's own, brings the points' χ² at
/// `cam` down to their degrees of freedom (2 per point less the pose's `params`); 0 when
/// they already fit within their σ, or when too few points are redundant
/// ([`MIN_MAP_REDUNDANCY`]). `cam` should be the points' own fit.
fn extra_map_sigma(
    points: &[MapPoint],
    inliers: &[bool],
    cam: &Camera,
    pixel_sigma: f64,
    params: usize,
) -> f64 {
    let res: Vec<(&MapPoint, Vector2<f64>, Matrix2<f64>)> = points
        .iter()
        .zip(inliers)
        .filter(|(_, &k)| k)
        .filter_map(|(c, _)| c.residual(cam).map(|(d, j)| (c, d, j)))
        .collect();
    let Some(dof) = (2 * res.len())
        .checked_sub(params)
        .filter(|&d| d >= MIN_MAP_REDUNDANCY)
    else {
        return 0.0;
    };
    let chi2 = |s: f64| -> f64 {
        res.iter()
            .map(|(c, d, j)| {
                c.pixel_cov(j, pixel_sigma, s)
                    .try_inverse()
                    .map_or(0.0, |ci| (d.transpose() * ci * d)[0])
            })
            .sum()
    };
    let dof = dof as f64;
    if chi2(0.0) <= dof {
        return 0.0;
    }
    if chi2(MAX_EXTRA_MAP_SIGMA_M) > dof {
        return MAX_EXTRA_MAP_SIGMA_M;
    }
    // χ² falls with s: bisect.
    let (mut lo, mut hi) = (0.0, MAX_EXTRA_MAP_SIGMA_M);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        if chi2(mid) > dof {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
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
/// (position offsets in its ENU frame; the panorama, if any, rendered near it).
struct Model<'a> {
    reference: Camera,
    base: Intrinsics,
    n: usize,
    /// Control points and the whiteners of their pixel residuals. The whiteners are those of
    /// the starting pose: weights that followed the pose would reward moving next to a point.
    control: Vec<(ControlPoint, Matrix2<f64>)>,
    skyline: &'a [[f64; 2]],
    pano: Option<&'a Panorama>,
    terrain: &'a Terrain,
    height: HeightMode,
    eye: f64,
    ground_sigma: f64,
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
        for (c, w) in &self.control {
            match cam.project(c.world) {
                Some(p) => {
                    let e = w * Vector2::new(p[0] - c.px[0], p[1] - c.px[1]);
                    r.push(huber(e.x, self.huber_k));
                    r.push(huber(e.y, self.huber_k));
                }
                None => r.extend([1e3, 1e3]),
            }
        }
        if let Some(pano) = self.pano {
            let off = Vector3::new(x[3], x[4], x[5]) - self.pano_origin(pano);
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

    /// The same model with skyline σ `sigma` (px).
    fn with_skyline_sigma(&self, sigma: f64) -> Model<'_> {
        Model {
            reference: self.reference.clone(),
            control: self.control.clone(),
            skyline_sigma: sigma,
            ..*self
        }
    }

    /// Where `pano` was rendered, in the reference ENU frame (a panorama reused from a
    /// nearby place is not at the reference).
    fn pano_origin(&self, pano: &Panorama) -> Vector3<f64> {
        self.reference.frame().geodetic_to_enu(pano.origin())
    }

    /// The ground constraint (or floor) at position `pos` (reference ENU), as in [`Self::data`].
    fn ground_residual(&self, pos: &Vector3<f64>) -> f64 {
        let q = self.reference.frame().enu_to_geodetic(pos);
        match (self.height, self.terrain.elevation(q.lon, q.lat)) {
            (_, None) => 0.0,
            (HeightMode::Ground, Some(g)) => (q.alt - g - self.eye) / self.ground_sigma,
            (_, Some(g)) => (g + MIN_AGL_M - q.alt).max(0.0) / FLOOR_SIGMA_M,
        }
    }

    /// Jacobian of [`Self::residuals`], in closed form except for the ground term (a central
    /// difference of the DEM). The position derivatives treat the camera's ENU frame as the
    /// reference's (they differ by a rotation of distance / Earth radius, under 10⁻³ within
    /// 5 km), and the refraction lift of a point as fixed.
    fn jacobian(&self, x: &[f64], pr: &Priors) -> DMatrix<f64> {
        let n = self.n;
        let mut rows: Vec<[f64; 7]> =
            Vec::with_capacity(2 * self.control.len() + self.skyline.len() + 12);
        let cam = self.camera(x);
        let intr = &cam.intrinsics;
        let m = cam.orientation.enu_from_cam();
        let parts = cam.orientation.enu_from_cam_partials();
        let deg = std::f64::consts::PI / 180.0;
        let huber_d = |r: f64| {
            let a = r.abs();
            if a <= self.huber_k {
                1.0
            } else {
                self.huber_k / (2.0 * self.huber_k * a - self.huber_k * self.huber_k).sqrt()
            }
        };
        for (c, w) in &self.control {
            let Some((cv, p)) = cam.project_cam(c.world) else {
                rows.extend([[0.0; 7]; 2]);
                continue;
            };
            let v = m * cv;
            let (xn, yn) = (cv.x / cv.z, cv.y / cv.z);
            let dd = intr.distortion.distort_jacobian(xn, yn);
            let proj =
                nalgebra::Matrix2x3::new(1.0 / cv.z, 0.0, -xn / cv.z, 0.0, 1.0 / cv.z, -yn / cv.z);
            let a = w * Matrix2::new(intr.fx, 0.0, 0.0, intr.fy) * dd * proj;
            let mut cols = [Vector2::zeros(); 7];
            for k in 0..3 {
                cols[k] = a * (parts[k].transpose() * v) * deg;
            }
            let mt = m.transpose();
            for j in 0..3 {
                cols[3 + j] = -(a * mt.column(j));
            }
            cols[6] = w * Vector2::new(p[0] - intr.cx, p[1] - intr.cy);
            let e = w * Vector2::new(p[0] - c.px[0], p[1] - c.px[1]);
            for (i, h) in [huber_d(e.x), huber_d(e.y)].into_iter().enumerate() {
                let mut row = [0.0; 7];
                for (k, col) in cols.iter().enumerate() {
                    row[k] = h * col[i];
                }
                rows.push(row);
            }
        }
        if let Some(pano) = self.pano {
            let off = Vector3::new(x[3], x[4], x[5]) - self.pano_origin(pano);
            let scale = intr.fy / self.skyline_sigma;
            for &px in self.skyline {
                let (xu, yu) = intr.from_pixel(px);
                let nv = Vector3::new(xu, yu, 1.0);
                let v = m * nv;
                let mut dv = [Vector3::zeros(); 4];
                for k in 0..3 {
                    dv[k] = parts[k] * nv * deg;
                }
                // d (xu, yu) / d ln f: the distorted coordinates scale by 1/f.
                let ud = Vector2::new((px[0] - intr.cx) / intr.fx, (px[1] - intr.cy) / intr.fy);
                let dxy = intr
                    .distortion
                    .distort_jacobian(xu, yu)
                    .try_inverse()
                    .map_or(-Vector2::new(xu, yu), |inv| inv * -ud);
                dv[3] = m * Vector3::new(dxy.x, dxy.y, 0.0);
                let h2 = v.x * v.x + v.y * v.y;
                let h = h2.sqrt();
                let (az, el) = az_el(&v);
                let Some((s, g)) = pano.skyline_el_from_grad(&off, az) else {
                    rows.push([0.0; 7]);
                    continue;
                };
                let raw = (el - s) * scale;
                let hd = huber_d(raw);
                let mut row = [0.0; 7];
                for (k, d) in dv.iter().enumerate() {
                    let daz = (v.y * d.x - v.x * d.y) / h2;
                    let dh = (v.x * d.x + v.y * d.y) / h;
                    let del = (h * d.z - v.z * dh) / (h2 + v.z * v.z);
                    let col = if k == 3 { 6 } else { k };
                    row[col] = hd * (del - g[0] * daz) * scale;
                }
                row[6] += hd * raw;
                for j in 0..3 {
                    row[3 + j] = -hd * g[1 + j] * scale;
                }
                rows.push(row);
            }
        }
        let pos = Vector3::new(x[3], x[4], x[5]);
        let mut row = [0.0; 7];
        for j in 0..3 {
            let st = STEPS[3 + j];
            let mut a = pos;
            let mut b = pos;
            a[j] += st;
            b[j] -= st;
            row[3 + j] = (self.ground_residual(&a) - self.ground_residual(&b)) / (2.0 * st);
        }
        rows.push(row);
        for (i, p) in pr.scalar.iter().enumerate() {
            let Some(p) = p else { continue };
            let k = if i == 3 { 6 } else { i };
            if k >= n {
                continue;
            }
            let mut row = [0.0; 7];
            row[k] = 1.0 / p.sigma;
            rows.push(row);
        }
        for (dir, _, s) in &pr.position {
            let mut row = [0.0; 7];
            for j in 0..3 {
                row[3 + j] = dir[j] / s;
            }
            rows.push(row);
        }
        if let Some((c, radius)) = pr.bound {
            let mut row = [0.0; 7];
            let dxy = Vector2::new(pos.x, pos.y) - c;
            let d = dxy.norm();
            if d > radius {
                row[3] = dxy.x / d / FLOOR_SIGMA_M;
                row[4] = dxy.y / d / FLOOR_SIGMA_M;
            }
            rows.push(row);
        }
        DMatrix::from_fn(rows.len(), n, |i, k| rows[i][k])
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
        lm::minimize_analytic(
            |x: &DVector<f64>| self.residuals(x.as_slice(), pr),
            |x: &DVector<f64>| self.jacobian(x.as_slice(), pr),
            x0,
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
    let v = if v.z < 0.0 || (v.z == 0.0 && v.y < 0.0) {
        -v
    } else {
        v.into_owned()
    };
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
    /// The skyline σ of the fit (px), raised from the solve's where it conflicted with the
    /// points ([`CtrlOptions::balance_skyline`]).
    skyline_sigma: f64,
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
    control: Vec<MapPoint>,
    renders: std::cell::Cell<usize>,
    /// Panoramas rendered so far: position, resolution and the panorama.
    panoramas: std::cell::RefCell<Vec<(LonLatAlt, f64, Rc<Panorama>)>>,
}

impl<'a> Solver<'a> {
    fn new(input: &'a CtrlInput<'a>, opts: &'a CtrlOptions) -> Self {
        Solver {
            input,
            opts,
            focal_free: input.prior.intrinsics.refine_focal,
            skyline: subsample(input.skyline, input.solve.skyline_max_points),
            control: MapPoint::all(input.terrain, input.control, opts.map_sigma_m),
            renders: std::cell::Cell::new(0),
            panoramas: std::cell::RefCell::new(Vec::new()),
        }
    }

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
                .control
                .iter()
                .zip(inliers)
                .filter(|(_, &k)| k)
                .map(|(c, _)| (c.point, c.whitener(reference, s.pixel_sigma)))
                .collect(),
            skyline: if pano.is_some() { &self.skyline } else { &[] },
            pano,
            terrain: self.input.terrain,
            height: self.opts.height,
            eye: self.opts.eye_height_m,
            ground_sigma: self.opts.ground_sigma_m,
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
        let p = |c: f64, sg: f64| {
            Some(ScalarPrior {
                center: c,
                sigma: sg * factor,
            })
        };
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
        let keep =
            |delta: f64, sd: f64, sp: f64, spts: f64| spts > sp && delta.abs() <= k * sd.hypot(sp);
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
                let spts = (dir.transpose() * cov_p.fixed_view::<3, 3>(3, 3) * dir)[(0, 0)]
                    .max(0.0)
                    .sqrt();
                if keep(delta, sd, sp, spts) {
                    position.push((dir, dir.dot(&c), sp));
                } else {
                    conflict = true;
                }
            }
        }
        (
            Priors {
                scalar,
                position,
                bound: Some(self.bound(reference)),
            },
            conflict,
        )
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

    /// [`CtrlOptions::balance_skyline`]: when the control points alone determine the pose,
    /// fits them alone from `a` and doubles the skyline σ while the joint solution lies more
    /// than [`CtrlOptions::conflict_sigma`] from theirs in their own metric (the largest
    /// difference along any direction, in σ). Returns the re-weighted model, if any, and its
    /// solution.
    fn balance_skyline<'m>(
        &self,
        model: &'m Model<'m>,
        a: lm::LmOutcome,
        weak: &Priors,
        lm_opts: &LmOptions,
    ) -> (Option<Model<'m>>, lm::LmOutcome) {
        if !self.opts.balance_skyline || model.pano.is_none() {
            return (None, a);
        }
        let pts = model.points_only();
        let p = pts.minimize(a.x.clone(), weak, lm_opts);
        let info_p = pts.data_information(&p.x);
        if rank(&info_p) < model.n {
            return (None, a);
        }
        let vf = pts.variance_factor(&p.x, &info_p);
        let info_p = info_p / vf;
        let k2 = self.opts.conflict_sigma.powi(2);
        let conflicts = |x: &DVector<f64>| {
            let mut d = x - &p.x;
            d[0] = wrap_deg(d[0]);
            (d.transpose() * &info_p * &d)[(0, 0)] > k2
        };
        let (mut out, mut a) = (None, a);
        let mut scale = 1.0;
        while conflicts(&a.x) && scale < MAX_SKYLINE_SCALE {
            scale *= 2.0;
            let m = model.with_skyline_sigma(model.skyline_sigma * scale);
            a = m.minimize(a.x.clone(), weak, lm_opts);
            out = Some(m);
        }
        (out, a)
    }

    /// The two-pass solve of one model from `cam`: weak priors, then the tested priors.
    fn solve_model(
        &self,
        model: &Model<'_>,
        cam: &Camera,
        inliers: &[bool],
        source: Source,
    ) -> Fit {
        // Forward differences: half the residual evaluations, as accurate here (a skyline
        // and point solve at the 1e-4° and mm steps).
        let lm_opts = LmOptions {
            forward: true,
            ..self.input.solve.lm
        };
        let x0 = self.x0(&model.reference, cam);
        let weak = self.weak_priors(&model.reference);
        let a = model.minimize(x0, &weak, &lm_opts);
        let (balanced, a) = self.balance_skyline(model, a, &weak, &lm_opts);
        let model = balanced.as_ref().unwrap_or(model);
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
            skyline_sigma: model.skyline_sigma,
            out_iterations: a.iterations + b.iterations,
            converged: b.converged,
        }
    }

    /// A panorama for `cam` at resolution `coarse`: one rendered earlier within
    /// [`CtrlOptions::rerender_m`] that covers its view (several hypotheses often converge to
    /// the same place), or a new render.
    fn render(&self, cam: &Camera, coarse: f64) -> Rc<Panorama> {
        let sector = horizon::camera_sector(cam, 10f64.to_radians());
        let frame = EnuFrame::new(cam.position);
        if let Some((_, _, p)) = self.panoramas.borrow().iter().find(|(c, k, p)| {
            *k == coarse
                && p.covers(sector)
                && frame.geodetic_to_enu(*c).norm() <= self.opts.rerender_m
        }) {
            return Rc::clone(p);
        }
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
            sector,
            ..full
        };
        // Only the skyline is used, so the skyline-only renderer (the same skyline).
        let pano = Rc::new(crate::skyline_fast::render_skyline(
            self.input.terrain,
            cam.position,
            cam.refraction_k,
            &opts,
        ));
        self.panoramas
            .borrow_mut()
            .push((cam.position, coarse, Rc::clone(&pano)));
        pano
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
        for c in &self.control {
            let e = c.misfit(cam, self.input.solve.pixel_sigma);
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
        let sigma = self.input.solve.pixel_sigma;
        let next: Vec<bool> = self
            .control
            .iter()
            .map(|c| c.misfit(cam, sigma) < thr)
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
    fn fit_skyline(&self, h: &Hypothesis, coarse: f64) -> (Fit, Rc<Panorama>) {
        let mut cam = h.camera.clone();
        let mut pano = self.render(&cam, coarse);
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
            let moved = EnuFrame::new(pano.origin())
                .geodetic_to_enu(fit.camera.position)
                .norm();
            let inl = self.reclassify(&fit.camera, &inliers);
            let stop = (moved <= self.opts.rerender_m && inl == inliers)
                || round >= self.opts.polish_rounds;
            // Score against a render at the solved position when it moved since the last one.
            if moved > self.opts.rerender_m {
                pano = self.render(&fit.camera, coarse);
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
        best.expect("the loop runs at least once")
    }
}

/// Focal scales tried by the P3P RANSAC when the focal length is free (±25%).
const FOCAL_SCALES: [f64; 11] = [
    0.8, 0.84, 0.88, 0.92, 0.96, 1.0, 1.04, 1.09, 1.14, 1.19, 1.25,
];
/// P3P hypotheses kept for refinement.
const MAX_P3P_HYPOTHESES: usize = 16;

/// P3P RANSAC over triples of control points: every pose consistent with the most points,
/// best first, with its inliers. With a free focal length and ≥ 4 points, the bearings are
/// formed with each of [`FOCAL_SCALES`] so a focal error does not hide the inliers.
fn p3p_hypotheses(
    input: &CtrlInput<'_>,
    opts: &CtrlOptions,
    points: &[MapPoint],
) -> Vec<Hypothesis> {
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
                let errs: Vec<f64> = points
                    .iter()
                    .map(|c| c.misfit(&cam, input.solve.pixel_sigma))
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
        Some(
            frame
                .geodetic_to_enu(LonLatAlt::new(q.lon, q.lat, g + eye))
                .z,
        )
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
/// Rays from the control points' midpoint along which the locus is scanned.
const LOCUS_DIRECTIONS: usize = 720;
/// Ratio of successive distances from the midpoint in the locus scan.
const LOCUS_STEP_RATIO: f64 = 1.1;
/// The locus scan starts this fraction of the points' separation from their midpoint.
const LOCUS_MIN_SPAN: f64 = 0.05;

/// Two points on a known height surface (the ground, or the prior altitude), ranked by the
/// skyline. Two bearings fix the angle the points subtend at the camera, so the camera lies
/// on a curve of the height surface (four equations, five unknowns once the height is
/// known); every place on it has one rotation that maps both bearings exactly. The curve is
/// found along rays from the points' midpoint, each place is scored against a panorama
/// rendered at the prior (first-order parallax), and the best few distinct places are
/// returned. Needs no pitch or roll.
fn locus_hypotheses(
    solver: &Solver<'_>,
    input: &CtrlInput<'_>,
    opts: &CtrlOptions,
) -> Vec<Hypothesis> {
    let prior = input.prior;
    let frame = prior.frame();
    let ctl = input.control;
    if ctl.len() != 2 || solver.skyline.is_empty() {
        return Vec::new();
    }
    let terrain = input.terrain;
    // The scan only brackets the curve, so it samples the ground at the zoom whose pixels
    // are half the step (a few tiles instead of hundreds at the finest zoom); the brackets
    // are then bisected at the finest zoom.
    let fine_zoom = terrain.max_zoom();
    let zoom_for = |step: f64| {
        (0..=fine_zoom)
            .find(|&z| pixel_size(prior.position.lat, z, terrain.tile_size()) <= 0.5 * step)
            .unwrap_or(fine_zoom)
    };
    let sampler = std::cell::RefCell::new(terrain.sampler());
    let surface = |e: f64, n: f64, z: u8| -> Option<f64> {
        let q = frame.enu_to_geodetic(&Vector3::new(e, n, 0.0));
        let alt = match opts.height {
            HeightMode::Ground => {
                sampler.borrow_mut().elevation_at_zoom(q.lon, q.lat, z)? + opts.eye_height_m
            }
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
    // On level ground the places that see the points at one angle are two arcs through
    // them, nested as the angle shrinks, so every ray from the points' midpoint crosses the
    // curve once. It is scanned along such rays at steps proportional to the distance from
    // the midpoint: the curve is metres across for points next to the camera and
    // kilometres for distant ones.
    let mid = 0.5 * (w[0] + w[1]);
    let s_min = LOCUS_MIN_SPAN * (w[0] - w[1]).xy().norm().max(1.0);
    let place = |s: f64, (dx, dy): (f64, f64), z: u8| -> Option<(Vector3<f64>, f64)> {
        let (e, n) = (mid.x + s * dx, mid.y + s * dy);
        let c = Vector3::new(e, n, surface(e, n, z)?);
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
    let mut cands: Vec<(f64, Camera)> = Vec::new();
    for ia in 0..LOCUS_DIRECTIONS {
        let phi = TAU * ia as f64 / LOCUS_DIRECTIONS as f64;
        let dir = (phi.sin(), phi.cos());
        // The part of the ray within the search radius of the prior.
        let along = mid.x * dir.0 + mid.y * dir.1;
        let disc = along * along - mid.xy().norm_squared() + opts.radius_m * opts.radius_m;
        if disc < 0.0 {
            continue;
        }
        let (s_lo, s_hi) = (-along - disc.sqrt(), -along + disc.sqrt());
        let mut prev: Option<(f64, f64, u8)> = None;
        let mut s = s_lo.max(s_min);
        while s <= s_hi {
            let scan_zoom = zoom_for(s * (LOCUS_STEP_RATIO - 1.0));
            let cur = place(s, dir, scan_zoom).map(|(_, g)| g);
            if let (Some((s0, g0, z0)), Some(g1)) = (prev, cur) {
                if g0.signum() != g1.signum() {
                    // Bisect at the finest zoom where it brackets the curve too, else at
                    // the coarser of the two scan zooms.
                    let fine = [s0, s].map(|q| place(q, dir, fine_zoom).map(|(_, g)| g));
                    let (z, glo) = match fine {
                        [Some(a), Some(b)] if a.signum() != b.signum() => (fine_zoom, a),
                        _ => (z0.min(scan_zoom), g0),
                    };
                    let (mut lo, mut hi, mut glo) = (s0, s, glo);
                    for _ in 0..30 {
                        let m = 0.5 * (lo + hi);
                        let Some((_, gm)) = place(m, dir, z) else {
                            break;
                        };
                        if gm.signum() == glo.signum() {
                            (lo, glo) = (m, gm);
                        } else {
                            hi = m;
                        }
                    }
                    if let Some((c, _)) = place(0.5 * (lo + hi), dir, fine_zoom) {
                        let tw = triad(&(w[0] - c).normalize(), &(w[1] - c).normalize());
                        let rot = tw * tb.transpose();
                        let pos = frame.enu_to_geodetic(&c);
                        let to_local =
                            enu_from_ecef_rotation(pos.lon, pos.lat) * frame.rot.transpose();
                        let cam =
                            prior.with_pose(pos, Orientation::from_enu_from_cam(&(to_local * rot)));
                        // Both points in front of the camera.
                        if ctl.iter().all(|p| cam.project(p.world).is_some()) {
                            cands.push((solver.score(&cam, Some(&pano)), cam));
                        }
                    }
                }
            }
            prev = cur.map(|g| (s, g, scan_zoom));
            s *= LOCUS_STEP_RATIO;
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
    let mut solver = Solver::new(input, opts);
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

    let mut hyps: Vec<Hypothesis> = Vec::new();
    let generate = !(opts.only_starts && !input.starts.is_empty());
    if generate {
        hyps.extend(p3p_hypotheses(input, opts, &solver.control));
    }
    if n_ctl == 2 && generate {
        let mut attitudes = vec![(prior.orientation.pitch, prior.orientation.roll)];
        if has_sky {
            // Pitch and roll from the skyline at the prior position.
            let (fit, _) = solver.fit_skyline(&prior_h, COARSE);
            attitudes.push((fit.camera.orientation.pitch, fit.camera.orientation.roll));
        }
        hyps.extend(p2p_hypotheses(input, opts, &attitudes));
        hyps.extend(locus_hypotheses(&solver, input, opts));
    }
    if generate {
        hyps.push(prior_h);
    }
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
            let fit = if matches!(h.source, Source::Start | Source::Locus)
                || h.orient_from_sky
                || n_ctl == 0
            {
                Fit {
                    camera: h.camera.clone(),
                    inliers: h.inliers.clone(),
                    source: h.source,
                    priors: solver.weak_priors(&h.camera),
                    prior_conflict: false,
                    skyline_sigma: input.solve.skyline_sigma_px,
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

    // With redundant points, a map error common to all of them. Their misfits are taken at a
    // points-only fit from the solution: at the joint one, a skyline that disagrees with the
    // DEM would pass for map error.
    //
    // When the points stay redundant with any one of them left out, the estimate is the
    // smallest over the leave-one-out fits of all points (a single blunder is then left
    // out), and the whole search is rerun with it: the search's inlier test and ranking ran
    // without it and dropped points that a map error had moved, which an estimate from the
    // inliers alone then misses (docs/methods.md §5, "Map errors").
    let leave_one_out = opts.estimate_map_sigma
        && n_ctl >= 1
        && (2 * (n_ctl - 1)).saturating_sub(solver.n()) >= MIN_MAP_REDUNDANCY;
    if leave_one_out {
        let extra = (0..n_ctl)
            .map(|j| {
                let inl: Vec<bool> = (0..n_ctl).map(|i| i != j).collect();
                let model = solver.model(&best.camera, &inl, None);
                let at = solver.solve_model(&model, &best.camera, &inl, best.source);
                extra_map_sigma(
                    &solver.control,
                    &inl,
                    &at.camera,
                    input.solve.pixel_sigma,
                    solver.n(),
                )
            })
            .fold(f64::INFINITY, f64::min);
        if extra > 0.0 {
            let control: Vec<ControlPoint> = input
                .control
                .iter()
                .map(|c| {
                    let own = if c.map_sigma_m > 0.0 {
                        c.map_sigma_m
                    } else {
                        opts.map_sigma_m
                    };
                    ControlPoint {
                        map_sigma_m: own.hypot(extra),
                        ..*c
                    }
                })
                .collect();
            let mut r = solve_ctrl(
                &CtrlInput {
                    control: &control,
                    ..*input
                },
                &CtrlOptions {
                    estimate_map_sigma: false,
                    ..*opts
                },
            )?;
            r.extra_map_sigma_m = extra;
            r.hypotheses += n_hyps;
            r.renders += solver.renders.get();
            return Ok(r);
        }
    }
    let extra = if opts.estimate_map_sigma && !leave_one_out {
        let at = solver.fit_points(&Hypothesis {
            camera: best.camera.clone(),
            inliers: best.inliers.clone(),
            source: best.source,
            orient_from_sky: false,
        });
        extra_map_sigma(
            &solver.control,
            &best.inliers,
            &at.camera,
            input.solve.pixel_sigma,
            solver.n(),
        )
    } else {
        0.0
    };
    let (best, pano) = if extra > 0.0 {
        for c in &mut solver.control {
            c.sigma_m = c.sigma_m.hypot(extra);
        }
        let h = Hypothesis {
            camera: best.camera.clone(),
            inliers: best.inliers.clone(),
            source: best.source,
            orient_from_sky: false,
        };
        if has_sky {
            let (fit, pano) = solver.fit_skyline(&h, 1.0);
            (fit, Some(pano))
        } else {
            (solver.fit_points(&h), None)
        }
    } else {
        (best, pano)
    };

    // Covariances at the solution, referenced to it.
    let model = solver.model(&best.camera, &best.inliers, pano.as_deref());
    let model = model.with_skyline_sigma(best.skyline_sigma);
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
                p.skyline_el_from(&off, az)
                    .map(|s| (el - s) * cam.intrinsics.fy)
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
        extra_map_sigma_m: extra,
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
    map_sigma_m: f64,
) -> DMatrix<f64> {
    let model = Model {
        reference: cam.clone(),
        base: cam.intrinsics,
        n: if focal { 7 } else { 6 },
        control: MapPoint::all(terrain, control, map_sigma_m)
            .iter()
            .map(|c| (c.point, c.whitener(cam, solve.pixel_sigma)))
            .collect(),
        skyline,
        pano,
        terrain,
        height,
        eye: cam.position.alt
            - terrain
                .elevation(cam.position.lon, cam.position.lat)
                .unwrap_or(0.0),
        ground_sigma: CtrlOptions::default().ground_sigma_m,
        skyline_sigma: solve.skyline_sigma_px,
        huber_k: solve.huber_k,
    };
    let mut x = vec![
        cam.orientation.yaw,
        cam.orientation.pitch,
        cam.orientation.roll,
        0.0,
        0.0,
        0.0,
    ];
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
    map_sigma_m: f64,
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
            let point = ControlPoint {
                px,
                world,
                map_sigma_m,
            };
            let whiten = MapPoint::new(terrain, point, map_sigma_m).whitener(cam, pixel_sigma);
            let f = |x: &DVector<f64>| {
                let pos = cam.frame().enu_to_geodetic(&Vector3::new(x[3], x[4], x[5]));
                let mut c = cam.with_pose(pos, Orientation::new(x[0], x[1], x[2]));
                if n == 7 {
                    c = c.with_intrinsics(cam.intrinsics.scaled_focal(x[6].exp()));
                }
                let p = c.project(world).unwrap_or([0.0, 0.0]);
                let e = whiten * Vector2::new(p[0], p[1]);
                DVector::from_vec(vec![e.x, e.y])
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

#[cfg(test)]
mod tests {
    use super::*;
    use geo_util::DEFAULT_REFRACTION_K;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};

    /// The closed-form Jacobian matches central differences of the residuals.
    #[test]
    fn jacobian_matches_finite_differences() {
        let t = terrain_from_fn(peaks_fn(500.0, test_range(8.0, 46.0)), 13);
        let (lon, lat) = (8.0, 46.0);
        let ground = t.elevation(lon, lat).unwrap();
        let mut intr = Intrinsics::pinhole(900.0, 900.0, 512.0, 340.0);
        intr.distortion.k1 = -0.05;
        intr.distortion.p2 = 0.001;
        let reference = Camera::with_refraction(
            LonLatAlt::new(lon, lat, ground + 30.0),
            Orientation::new(40.0, 2.0, 1.0),
            intr,
            1024,
            680,
            DEFAULT_REFRACTION_K,
        );
        // Rendered 25 m from the reference, as a reused panorama can be.
        let at = reference
            .frame()
            .enu_to_geodetic(&Vector3::new(15.0, -20.0, 0.0));
        let pano = Panorama::render(
            &t,
            at,
            DEFAULT_REFRACTION_K,
            &HorizonOptions {
                bins: 1200,
                ..HorizonOptions::default()
            },
        );
        let control: Vec<(ControlPoint, Matrix2<f64>)> =
            [[300.0, 500.0], [700.0, 450.0], [520.0, 600.0]]
                .iter()
                .filter_map(|&px| {
                    project::unproject(&reference, &t, px, &RayCastOptions::default())
                })
                .enumerate()
                .map(|(i, world)| {
                    let px = [200.0 + 250.0 * i as f64, 480.0];
                    let point = ControlPoint {
                        px,
                        world,
                        map_sigma_m: 20.0,
                    };
                    (
                        point,
                        MapPoint::new(&t, point, 0.0).whitener(&reference, 2.0),
                    )
                })
                .collect();
        assert_eq!(control.len(), 3);
        let skyline: Vec<[f64; 2]> = (0..40).map(|i| [10.0 + 25.0 * i as f64, 200.0]).collect();
        for height in [HeightMode::Ground, HeightMode::Unknown] {
            let model = Model {
                reference: reference.clone(),
                base: intr,
                n: 7,
                control: control.clone(),
                skyline: &skyline,
                pano: Some(&pano),
                terrain: &t,
                height,
                eye: 1.6,
                ground_sigma: 3.0,
                skyline_sigma: 3.0,
                huber_k: 2.0,
            };
            let pr = Priors {
                scalar: [
                    Some(ScalarPrior {
                        center: 41.0,
                        sigma: 3.0,
                    }),
                    None,
                    Some(ScalarPrior {
                        center: 0.0,
                        sigma: 1.0,
                    }),
                    Some(ScalarPrior {
                        center: 0.0,
                        sigma: 0.05,
                    }),
                ],
                position: vec![(Vector3::new(0.6, 0.8, 0.0), 5.0, 15.0)],
                bound: Some((Vector2::new(-30.0, 0.0), 10.0)),
            };
            let x = DVector::from_vec(vec![40.3, 2.2, 0.8, 12.0, -7.0, -25.0, 0.02]);
            let f = |x: &DVector<f64>| model.residuals(x.as_slice(), &pr);
            let m = f(&x).len();
            let num = lm::jacobian(&f, &x, m, &STEPS);
            let ana = model.jacobian(x.as_slice(), &pr);
            assert_eq!(ana.shape(), num.shape());
            let sky_rows = (2 * control.len()..2 * control.len() + skyline.len())
                .filter(|&i| ana.row(i).norm() > 0.0)
                .count();
            assert!(
                sky_rows > 20,
                "only {sky_rows} skyline rows have a derivative"
            );
            for k in 0..7 {
                let (a, b) = (ana.column(k), num.column(k));
                let err = (a - b).norm() / b.norm().max(1e-9);
                assert!(err < 2e-3, "{height:?} column {k}: relative error {err}");
            }
        }
    }

    /// Control points a few metres from the camera put the locus on a curve only metres
    /// across around them; the scan still finds a place on it next to the truth, from a
    /// prior 300 m away.
    /// Points moved 20 m on the map give an extra map σ of about the per-axis RMS of the
    /// move (14 m); exact ones none.
    #[test]
    fn extra_map_sigma_matches_the_map_error() {
        let t = terrain_from_fn(peaks_fn(500.0, test_range(8.0, 46.0)), 13);
        let (lon, lat) = (8.0, 46.0);
        let ground = t.elevation(lon, lat).unwrap();
        let cam = Camera::with_refraction(
            LonLatAlt::new(lon, lat, ground + 300.0),
            Orientation::new(8.0, -8.0, 1.0),
            Intrinsics::pinhole(900.0, 900.0, 512.0, 340.0),
            1024,
            680,
            DEFAULT_REFRACTION_K,
        );
        let mut exact = Vec::new();
        let mut moved = Vec::new();
        for (i, py) in [420.0, 520.0, 640.0].into_iter().enumerate() {
            for (k, px) in [150.0, 400.0, 650.0, 900.0].into_iter().enumerate() {
                let Some(world) =
                    project::unproject(&cam, &t, [px, py], &RayCastOptions::default())
                else {
                    continue;
                };
                let point = ControlPoint {
                    px: cam.project(world).unwrap(),
                    world,
                    map_sigma_m: 0.0,
                };
                exact.push(MapPoint::new(&t, point, 0.0));
                let a = (4 * i + k) as f64 * 2.4;
                let q = EnuFrame::new(world).enu_to_geodetic(&Vector3::new(
                    20.0 * a.cos(),
                    20.0 * a.sin(),
                    0.0,
                ));
                let world = LonLatAlt::new(q.lon, q.lat, t.elevation(q.lon, q.lat).unwrap());
                moved.push(MapPoint::new(&t, ControlPoint { world, ..point }, 0.0));
            }
        }
        assert!(exact.len() >= 10);
        let all = vec![true; exact.len()];
        assert_eq!(extra_map_sigma(&exact, &all, &cam, 1.0, 6), 0.0);
        let s = extra_map_sigma(&moved, &all, &cam, 1.0, 6);
        // 20 m in a random direction is 14 m per axis.
        assert!((8.0..25.0).contains(&s), "{s}");
        // Too few points to tell.
        assert_eq!(extra_map_sigma(&moved[..3], &all[..3], &cam, 1.0, 6), 0.0);
    }

    #[test]
    fn locus_finds_a_curve_next_to_the_points() {
        let t = terrain_from_fn(peaks_fn(500.0, test_range(8.0, 46.0)), 13);
        let (lon, lat) = (8.0, 46.0);
        let ground = t.elevation(lon, lat).unwrap();
        let truth = Camera::with_refraction(
            LonLatAlt::new(lon, lat, ground + 1.6),
            Orientation::new(8.0, 2.0, 1.0),
            Intrinsics::pinhole(900.0, 900.0, 512.0, 340.0),
            1024,
            680,
            DEFAULT_REFRACTION_K,
        );
        let control: Vec<ControlPoint> = [[200.0, 620.0], [850.0, 650.0]]
            .iter()
            .filter_map(|&px| {
                let world = project::unproject(&truth, &t, px, &RayCastOptions::default())?;
                Some(ControlPoint {
                    px: truth.project(world)?,
                    world,
                    map_sigma_m: 0.0,
                })
            })
            .collect();
        assert_eq!(control.len(), 2);
        for c in &control {
            let d = truth.frame().geodetic_to_enu(c.world).norm();
            assert!(d < 10.0, "a control point {d:.1} m away");
        }
        let pano = Panorama::render(
            &t,
            truth.position,
            DEFAULT_REFRACTION_K,
            &HorizonOptions::default(),
        );
        let skyline: Vec<[f64; 2]> = (0..1024)
            .step_by(8)
            .filter_map(|x| {
                horizon::skyline_row(&truth, &pano, x as f64 + 0.5).map(|y| [x as f64 + 0.5, y])
            })
            .collect();
        let at = truth
            .frame()
            .enu_to_geodetic(&Vector3::new(240.0, 180.0, 0.0));
        let prior = truth.with_pose(
            LonLatAlt::new(at.lon, at.lat, t.elevation(at.lon, at.lat).unwrap() + 1.6),
            Orientation::new(23.0, 2.0, 1.0),
        );
        let (h, so) = (HorizonOptions::default(), SolveOptions::default());
        let input = CtrlInput {
            terrain: &t,
            prior: &prior,
            sigma: PoseSigma::default(),
            control: &control,
            skyline: &skyline,
            horizon: &h,
            solve: &so,
            starts: &[],
        };
        let opts = CtrlOptions {
            height: HeightMode::Ground,
            ..CtrlOptions::default()
        };
        let hyps = locus_hypotheses(&Solver::new(&input, &opts), &input, &opts);
        let nearest = hyps
            .iter()
            .map(|h| {
                let d = truth.frame().geodetic_to_enu(h.camera.position).xy().norm();
                (
                    d,
                    wrap_deg(h.camera.orientation.yaw - truth.orientation.yaw).abs(),
                )
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .expect("a locus hypothesis");
        assert!(
            nearest.0 < 1.0 && nearest.1 < 2.0,
            "nearest {nearest:?} of {}",
            hyps.len()
        );
    }
}
