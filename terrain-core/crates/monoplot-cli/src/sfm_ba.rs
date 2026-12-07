//! `sfm-ba`: bundle adjustment of a video clip from `sfm-track` tracks.
//!
//! Unknowns: each frame's pose (world-to-camera rotation and centre; frame 0 is
//! the world frame) and each track's point, written in its first frame as a
//! ray (x, y, 1) and an inverse depth: [x, y, rho]. That stays well
//! conditioned for points near infinity. Every observation, the first one
//! included, has a reprojection residual. Intrinsics are fixed (pinhole, no
//! distortion). The scale is fixed by a soft constraint |c_last - c_0| = 1.
//!
//! Initialisation is closed form: frame-to-frame rotations from the tracks'
//! bearings (weighted Kabsch, as if every point were at infinity), then the
//! direction of travel from the epipolar constraint with constant velocity
//! (smallest eigenvector), then each track's depth by linear triangulation.
//! Levenberg–Marquardt with a Cauchy loss (IRLS weights) solves the reduced
//! camera system after eliminating the points (Schur complement, 3x3 blocks).
//!
//! Foreground fixed to the aircraft (wing, strut) does not move in the image
//! while the scene rotates past it: tracks whose image motion is far below
//! what the camera rotation predicts are dropped before the solve.
//!
//! With `--register`, a second stage moves the block into local ENU with an
//! `sfm-register` result and solves again with a point-on-DEM residual.
//!
//! Output: a COLMAP TXT model (`sfm-register` reads it) and `ba.json`.

use crate::common::{read_json, write_json, Res, TerrainArgs};
use crate::sfm::Grid;
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::{CameraParams, Intrinsics, Orientation};
use nalgebra::{
    DMatrix, DVector, Matrix3, Rotation3, SMatrix, SymmetricEigen, UnitQuaternion, Vector3,
};
use rayon::prelude::*;
use serde::Serialize;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

#[derive(ClapArgs)]
pub struct Args {
    /// Tracks CSV from `sfm-track`.
    #[arg(long)]
    tracks: PathBuf,
    /// Focal length (px). Overrides --exif.
    #[arg(long)]
    focal: Option<f64>,
    /// `exiftool -j` output for the clip's camera: the focal is the lens focal over the
    /// tabulated sensor width (monoplot/data/lens_sensors.json) when the camera is
    /// listed, else the 35 mm-equivalent, scaled to the tracks' frame size.
    #[arg(long, required_unless_present = "focal")]
    exif: Option<PathBuf>,
    /// Frame rate (frames per second), for the reported speed.
    #[arg(long, default_value_t = 30.0)]
    fps: f64,
    /// Minimum track length (frames).
    #[arg(long, default_value_t = 8)]
    min_len: usize,
    /// Use every Nth frame (aligned on the middle frame) plus the first and last. Neighbouring
    /// video frames add little parallax: on 13 Live Photo clips, 2 registers within 25 m of 1
    /// in a fifth of the BA time.
    #[arg(long, default_value_t = 2)]
    frame_step: usize,
    /// Keep at most this many tracks: the longest, spread over an 8x6 grid of first positions.
    #[arg(long, default_value_t = 1000)]
    max_tracks: usize,
    /// Cauchy loss scale (px).
    #[arg(long, default_value_t = 1.0)]
    loss: f64,
    /// Output directory (COLMAP TXT model and ba.json).
    #[arg(long)]
    out: PathBuf,
    /// Pose initialisation: `velocity` (rotations from bearings at infinity, constant-velocity
    /// path; video), `essential` (chained pairwise essential matrices; sparse frames or
    /// stills), or `auto` (both, each for --race-iters LM iterations; the lower cost goes on).
    #[arg(long, default_value = "auto")]
    init: String,
    /// LM iterations per round of the `auto` init race (see RACE_MARGIN).
    #[arg(long, default_value_t = 15)]
    race_iters: usize,
    /// Start from this COLMAP TXT model's poses (by frame name) instead of the closed-form init.
    #[arg(long)]
    init_model: Option<PathBuf>,
    /// `sfm-register` output directory for this block: then also run the DEM-anchored BA
    /// (poses and points in local ENU, reprojection plus point-on-DEM residuals).
    #[arg(long)]
    register: Option<PathBuf>,
    #[command(flatten)]
    terrain: TerrainArgs,
    /// DEM residual scale: px of angle (f · height misfit / distance) per unit residual.
    #[arg(long, default_value_t = 5.0)]
    dem_sigma: f64,
    /// Cauchy loss scale of the DEM residual (in units of --dem-sigma).
    #[arg(long, default_value_t = 1.0)]
    dem_loss: f64,
    /// Before the DEM-anchored BA, drop points whose DEM misfit as an angle (f · |height misfit|
    /// / distance from the first camera, px) exceeds this: clouds and other points that are
    /// not on the terrain. 0 keeps all.
    #[arg(long, default_value_t = 40.0)]
    cloud_px: f64,
    /// LM iteration cap per pass. On 13 Live Photo clips, 40 registers within 80 m of 100
    /// (sky-free poses) in about half the BA time.
    #[arg(long, default_value_t = 40)]
    max_iters: usize,
    /// Rayon threads.
    #[arg(long, default_value_t = 2)]
    threads: usize,
}

pub struct Tracks {
    pub width: u32,
    pub height: u32,
    pub frames: Vec<String>,
    /// Per track: (frame, u, v) in frame order, COLMAP pixel convention.
    pub obs: Vec<Vec<(usize, f64, f64)>>,
}

pub fn read_tracks(path: &Path) -> Res<Tracks> {
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut lines = text.lines();
    let size: Vec<u32> = lines
        .next()
        .ok_or("empty tracks file")?
        .trim_start_matches('#')
        .split_whitespace()
        .map(|t| t.parse())
        .collect::<Result<_, _>>()?;
    let frames: Vec<String> = lines
        .next()
        .ok_or("no frames line")?
        .trim_start_matches("# frames ")
        .split(',')
        .map(str::to_owned)
        .collect();
    let mut obs: Vec<Vec<(usize, f64, f64)>> = Vec::new();
    for l in lines.skip(1) {
        let t: Vec<&str> = l.split(',').collect();
        if t.len() != 4 {
            continue;
        }
        let id: usize = t[0].parse()?;
        if id >= obs.len() {
            obs.resize(id + 1, Vec::new());
        }
        obs[id].push((t[1].parse()?, t[2].parse()?, t[3].parse()?));
    }
    Ok(Tracks {
        width: size[0],
        height: size[1],
        frames,
        obs,
    })
}

/// Keeps every `step`th frame counted from the middle one, plus the first and last, and the
/// tracks' observations in them; returns the kept frames' times as fractions of the clip.
fn thin_frames(t: Tracks, step: usize) -> (Tracks, Vec<f64>) {
    let n = t.frames.len();
    let last = (n.max(2) - 1) as f64;
    if step <= 1 || n < 3 {
        return (t, (0..n).map(|k| k as f64 / last).collect());
    }
    let mid = n / 2;
    let keep: Vec<usize> = (0..n)
        .filter(|&k| k == 0 || k == n - 1 || k.abs_diff(mid) % step == 0)
        .collect();
    let mut map = vec![usize::MAX; n];
    for (j, &k) in keep.iter().enumerate() {
        map[k] = j;
    }
    let obs = t
        .obs
        .into_iter()
        .map(|o| {
            o.into_iter()
                .filter(|x| map[x.0] != usize::MAX)
                .map(|(k, u, v)| (map[k], u, v))
                .collect()
        })
        .collect();
    let frames = keep.iter().map(|&k| t.frames[k].clone()).collect();
    let frac = keep.iter().map(|&k| k as f64 / last).collect();
    (
        Tracks {
            width: t.width,
            height: t.height,
            frames,
            obs,
        },
        frac,
    )
}

#[derive(Clone, Copy)]
pub struct Pinhole {
    pub f: f64,
    pub cx: f64,
    pub cy: f64,
}

impl Pinhole {
    /// Ray direction (z = 1) of pixel (u, v).
    pub fn ray(&self, u: f64, v: f64) -> Vector3<f64> {
        Vector3::new((u - self.cx) / self.f, (v - self.cy) / self.f, 1.0)
    }
    pub fn project(&self, p: &Vector3<f64>) -> [f64; 2] {
        [self.f * p.x / p.z + self.cx, self.f * p.y / p.z + self.cy]
    }
}

/// World-to-camera rotation and centre.
#[derive(Clone, Copy)]
pub struct Pose {
    pub r: Matrix3<f64>,
    pub c: Vector3<f64>,
}

/// One track: its first frame and all observations (the first one included).
#[derive(Clone)]
pub struct Point {
    pub reff: usize,
    pub obs: Vec<(usize, [f64; 2])>,
}

/// A point's unknowns: ray (x, y, 1) in its first frame and inverse depth.
pub type State = Vector3<f64>;

/// Camera-frame position in frame `k` of the point `s` anchored in frame `reff`, scaled by
/// rho (finite as rho -> 0).
#[inline]
fn in_cam(poses: &[Pose], reff: usize, k: usize, s: &State) -> Vector3<f64> {
    let ray = Vector3::new(s.x, s.y, 1.0);
    if k == reff {
        return ray;
    }
    let (a, b) = (&poses[reff], &poses[k]);
    b.r * (s.z * (a.c - b.c) + a.r.transpose() * ray)
}

pub fn world(poses: &[Pose], reff: usize, s: &State) -> Vector3<f64> {
    let a = &poses[reff];
    a.c + a.r.transpose() * Vector3::new(s.x, s.y, 1.0) / s.z
}

fn cauchy_w(r2: f64, c: f64) -> f64 {
    1.0 / (1.0 + r2 / (c * c))
}

fn cauchy_cost(r2: f64, c: f64) -> f64 {
    0.5 * c * c * (1.0 + r2 / (c * c)).ln()
}

fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    let mid = v.len() / 2;
    *v.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1
}

// ---------------------------------------------------------------- initialisation

/// Rotation R minimising sum w |b - R a|² (Kabsch).
fn kabsch(pairs: &[(Vector3<f64>, Vector3<f64>)], w: &[f64]) -> Matrix3<f64> {
    let mut h = Matrix3::zeros();
    for ((a, b), wi) in pairs.iter().zip(w) {
        h += *wi * b * a.transpose();
    }
    let svd = h.svd(true, true);
    let (u, vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    let mut d = Matrix3::identity();
    d[(2, 2)] = (u * vt).determinant().signum();
    u * d * vt
}

/// Robust Kabsch: Cauchy IRLS on the angular residual, scale `c` radians.
fn robust_rotation(pairs: &[(Vector3<f64>, Vector3<f64>)], c: f64) -> Matrix3<f64> {
    let mut w = vec![1.0; pairs.len()];
    let mut r = kabsch(pairs, &w);
    for _ in 0..8 {
        for ((a, b), wi) in pairs.iter().zip(w.iter_mut()) {
            *wi = cauchy_w((b - r * a).norm_squared(), c);
        }
        r = kabsch(pairs, &w);
    }
    r
}

/// Essential matrix E (x2ᵀ E x1 = 0 for rays with z = 1) by weighted linear least squares
/// on the 8-point constraint, projected to singular values (1, 1, 0).
fn essential_lsq(pairs: &[(Vector3<f64>, Vector3<f64>)], w: &[f64]) -> Matrix3<f64> {
    let mut m = SMatrix::<f64, 9, 9>::zeros();
    for ((a, b), wi) in pairs.iter().zip(w) {
        let mut row = SMatrix::<f64, 9, 1>::zeros();
        for i in 0..3 {
            for j in 0..3 {
                row[i * 3 + j] = b[i] * a[j];
            }
        }
        m += *wi * row * row.transpose();
    }
    let e = SymmetricEigen::new(m);
    let v = e.eigenvectors.column(e.eigenvalues.imin()).into_owned();
    let ess = Matrix3::from_row_slice(v.as_slice());
    let svd = ess.svd(true, true);
    let (u, vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    u * Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, 0.0)) * vt
}

/// Sampson error² (in ray-plane units, i.e. px / f) of a pair under E.
fn sampson2(e: &Matrix3<f64>, a: &Vector3<f64>, b: &Vector3<f64>) -> f64 {
    let ea = e * a;
    let eb = e.transpose() * b;
    let r = b.dot(&ea);
    r * r / (ea.x * ea.x + ea.y * ea.y + eb.x * eb.x + eb.y * eb.y).max(1e-30)
}

/// Depths (λa, λb) with λb b = λa R a + t (least squares); a, b rays.
fn two_view_depths(
    r: &Matrix3<f64>,
    t: &Vector3<f64>,
    a: &Vector3<f64>,
    b: &Vector3<f64>,
) -> (f64, f64) {
    let ra = r * a;
    // [-ra, b] [λa, λb]ᵀ = t
    let (m11, m12, m22) = (ra.dot(&ra), -ra.dot(b), b.dot(b));
    let (r1, r2) = (-ra.dot(t), b.dot(t));
    let det = m11 * m22 - m12 * m12;
    if det.abs() < 1e-18 {
        return (f64::NAN, f64::NAN);
    }
    ((m22 * r1 - m12 * r2) / det, (m11 * r2 - m12 * r1) / det)
}

/// Relative pose (R, t), |t| = 1, x_b = R x_a + t, from rays (z = 1) seen in two frames:
/// RANSAC on the 8-point essential matrix (Sampson threshold `thr` in ray-plane units),
/// Cauchy IRLS refinement, the decomposition's rotation nearer `r_hint` (the two candidates are
/// 180° apart; cheirality cannot tell them apart at small parallax) and the sign of t with
/// most points in front of both cameras. Returns the pose and the inlier mask.
fn relative_pose(
    pairs: &[(Vector3<f64>, Vector3<f64>)],
    thr: f64,
    seed: u64,
    r_hint: &Matrix3<f64>,
) -> Option<(Matrix3<f64>, Vector3<f64>, Vec<bool>)> {
    let n = pairs.len();
    if n < 12 {
        return None;
    }
    let mut rng = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut next = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };
    let thr2 = thr * thr;
    let mut best_e = Matrix3::zeros();
    let mut best_n = 0;
    let ones = [1.0; 8];
    for _ in 0..300 {
        let mut idx = [0usize; 8];
        let mut k = 0;
        while k < 8 {
            let c = (next() % n as u64) as usize;
            if !idx[..k].contains(&c) {
                idx[k] = c;
                k += 1;
            }
        }
        let sample: Vec<_> = idx.iter().map(|&i| pairs[i]).collect();
        let e = essential_lsq(&sample, &ones);
        let cnt = pairs
            .iter()
            .filter(|(a, b)| sampson2(&e, a, b) < thr2)
            .count();
        if cnt > best_n {
            best_n = cnt;
            best_e = e;
        }
    }
    // Refine on all pairs: Cauchy IRLS on the Sampson error (algebraic residual divided by
    // its gradient norm), keeping a step only if it does not lose inliers.
    let count = |e: &Matrix3<f64>| {
        pairs
            .iter()
            .filter(|(a, b)| sampson2(e, a, b) < thr2)
            .count()
    };
    let mut e = best_e;
    for _ in 0..6 {
        let w: Vec<f64> = pairs
            .iter()
            .map(|(a, b)| {
                let (ea, eb) = (e * a, e.transpose() * b);
                let den = (ea.x * ea.x + ea.y * ea.y + eb.x * eb.x + eb.y * eb.y).max(1e-30);
                cauchy_w(sampson2(&e, a, b), thr) / den
            })
            .collect();
        let e2 = essential_lsq(pairs, &w);
        let n2 = count(&e2);
        if n2 < best_n {
            break;
        }
        best_n = n2;
        e = e2;
    }
    let inl: Vec<bool> = pairs
        .iter()
        .map(|(a, b)| sampson2(&e, a, b) < thr2)
        .collect();
    let svd = e.svd(true, true);
    let (mut u, mut vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    if u.determinant() < 0.0 {
        u = -u;
    }
    if vt.determinant() < 0.0 {
        vt = -vt;
    }
    let wm = Matrix3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    let t0: Vector3<f64> = u.column(2).into_owned();
    let (r1, r2) = (u * wm * vt, u * wm.transpose() * vt);
    let r = if (r1 - r_hint).norm() < (r2 - r_hint).norm() {
        r1
    } else {
        r2
    };
    let mut best: Option<(usize, Matrix3<f64>, Vector3<f64>)> = None;
    {
        for t in [t0, -t0] {
            let front = pairs
                .iter()
                .zip(&inl)
                .filter(|(_, &ok)| ok)
                .filter(|((a, b), _)| {
                    let (la, lb) = two_view_depths(&r, &t, a, b);
                    la > 0.0 && lb > 0.0
                })
                .count();
            if best.as_ref().is_none_or(|b| front > b.0) {
                best = Some((front, r, t));
            }
        }
    }
    let (_, r, t) = best?;
    Some((r, t, inl))
}

/// Poses from chained pairwise relative poses (frame k-1 -> k). The step length of pair k
/// relative to pair k-1 comes from the depths in frame k-1 of tracks seen in k-2, k-1 and k;
/// the whole path is scaled to |c_last - c_0| = 1. None if a pair has too few tracks.
fn essential_init(
    t: &Tracks,
    ids: &[usize],
    cam: &Pinhole,
    rots: &[Matrix3<f64>],
) -> Option<Vec<Pose>> {
    let nf = t.frames.len();
    let find = |i: usize, k: usize| {
        t.obs[i]
            .iter()
            .find(|x| x.0 == k)
            .map(|x| cam.ray(x.1, x.2))
    };
    let mut poses = vec![
        Pose {
            r: Matrix3::identity(),
            c: Vector3::zeros(),
        };
        nf
    ];
    // Depths in frame k-1 from pair k-1 (sorted by track id), for the next pair's scale.
    let mut prev_depth_b: Vec<(usize, f64)> = Vec::new();
    let mut scale = 1.0;
    for k in 1..nf {
        let mut pairs = Vec::new();
        let mut pid = Vec::new();
        for &i in ids {
            if let (Some(a), Some(b)) = (find(i, k - 1), find(i, k)) {
                pairs.push((a, b));
                pid.push(i);
            }
        }
        let hint = rots[k] * rots[k - 1].transpose();
        let (r, tr, inl) = relative_pose(&pairs, 1.5 / cam.f, k as u64, &hint)?;
        let mut depth_a = Vec::new();
        let mut depth_b = Vec::new();
        for ((p, i), ok) in pairs.iter().zip(&pid).zip(&inl) {
            if !*ok {
                continue;
            }
            let (la, lb) = two_view_depths(&r, &tr, &p.0, &p.1);
            if la > 0.0 && lb > 0.0 {
                depth_a.push((*i, la));
                depth_b.push((*i, lb));
            }
        }
        if k > 1 {
            // A track's depth in frame k-1 from pair k-1 (already scaled) over its depth from
            // pair k (unit baseline) is pair k's step length.
            let mut ratios: Vec<f64> = depth_a
                .iter()
                .filter_map(|(i, d)| {
                    prev_depth_b
                        .binary_search_by_key(i, |x| x.0)
                        .ok()
                        .map(|j| prev_depth_b[j].1 / d)
                })
                .collect();
            if ratios.len() >= 5 {
                scale = median(&mut ratios);
            }
        }
        for d in &mut depth_b {
            d.1 *= scale;
        }
        depth_b.sort_by_key(|x| x.0);
        prev_depth_b = depth_b;
        if nf <= 12 {
            eprintln!(
            "  pair {k}: {} tracks, {} inliers, {} in front, rot {:.2} deg ({:.2} from the rotation at infinity), t {:.3} {:.3} {:.3}, step {scale:.3}",
            pairs.len(),
            inl.iter().filter(|x| **x).count(),
            prev_depth_b.len(),
            Rotation3::from_matrix_unchecked(r).angle().to_degrees(),
            Rotation3::from_matrix_unchecked(r * hint.transpose()).angle().to_degrees(),
            tr.x,
            tr.y,
            tr.z
            );
        }
        let rk = r * poses[k - 1].r;
        let ck = poses[k - 1].c - scale * rk.transpose() * tr;
        poses[k] = Pose { r: rk, c: ck };
    }
    let len = (poses[nf - 1].c - poses[0].c).norm();
    if !(len > 0.0) {
        return None;
    }
    for p in &mut poses {
        p.c /= len;
    }
    Some(poses)
}

/// Initial state of `p`: the first observation's ray and an inverse depth by linear
/// triangulation (None if behind the cameras or degenerate).
pub(crate) fn triangulate(p: &Point, poses: &[Pose], cam: &Pinhole) -> (State, bool) {
    let (_, uv0) = p.obs[0];
    let ray = cam.ray(uv0[0], uv0[1]);
    let a = &poses[p.reff];
    let dir = a.r.transpose() * ray;
    let (mut num, mut den) = (0.0, 0.0);
    for (k, uv) in &p.obs[1..] {
        let b = &poses[*k];
        let bw = (b.r.transpose() * cam.ray(uv[0], uv[1])).normalize();
        let u = bw.cross(&(a.c - b.c));
        let v = bw.cross(&dir);
        num -= u.dot(&v);
        den += v.dot(&v);
    }
    let depth = num / den;
    let ok = depth.is_finite() && depth > 0.0;
    let rho = if ok { 1.0 / depth } else { 1e-3 };
    (State::new(ray.x, ray.y, rho), ok)
}

// ---------------------------------------------------------------- the solve

pub struct Problem<'a> {
    pub cam: Pinhole,
    pub points: &'a [Point],
    pub loss: f64,
    /// Frames whose pose is held fixed.
    pub fixed: Vec<bool>,
    /// Soft scale constraint: (frame, target |c_frame - c_0|, weight), if any.
    pub scale: Option<(usize, f64, f64)>,
    /// Point-on-terrain term (world = local ENU, m), if any.
    pub dem: Option<DemTerm<'a>>,
}

/// Each point's height above the DEM as an angle seen from its first camera, in px
/// (f · Δz / distance), divided by `sigma_px`, with a Cauchy loss of scale `loss`. As an
/// angle, shrinking the block onto the surface gains nothing.
pub struct DemTerm<'a> {
    pub grid: &'a Grid,
    pub sigma_px: f64,
    pub loss: f64,
}

struct Obs {
    point: usize,
    frame: usize,
    uv: [f64; 2],
    /// The point's DEM residual (frame = the point's first frame) instead of a reprojection.
    dem: bool,
}

pub struct Stats {
    pub cost: f64,
    pub rms_px: f64,
    pub median_px: f64,
    pub iterations: usize,
}

/// Pose with a 6-vector update applied: rotation vector (left), centre.
fn apply(p: &Pose, d: &[f64]) -> Pose {
    Pose {
        r: Rotation3::new(Vector3::new(d[0], d[1], d[2])).into_inner() * p.r,
        c: p.c + Vector3::new(d[3], d[4], d[5]),
    }
}

/// Inverse depths stay positive: points may go to infinity, not behind the camera.
const RHO_MIN: f64 = 1e-9;

impl Problem<'_> {
    pub fn residual(
        &self,
        reff: usize,
        poses: &[Pose],
        k: usize,
        s: &State,
        uv: &[f64; 2],
    ) -> [f64; 2] {
        let q = in_cam(poses, reff, k, s);
        if q.z <= 1e-12 {
            return [1e3, 1e3];
        }
        let p = self.cam.project(&q);
        [p[0] - uv[0], p[1] - uv[1]]
    }

    /// DEM residual of a point (0 outside the grid or for points at infinity).
    pub fn dem_residual(&self, reff: usize, poses: &[Pose], s: &State) -> f64 {
        let Some(d) = &self.dem else { return 0.0 };
        let a = &poses[reff];
        let v = a.r.transpose() * Vector3::new(s.x, s.y, 1.0) / s.z;
        let x = a.c + v;
        match d.grid.at(x.x, x.y) {
            Some(h) => self.cam.f * (x.z - h) / v.norm() / d.sigma_px,
            None => 0.0,
        }
    }

    fn obs_residual(&self, o: &Obs, poses: &[Pose], s: &State) -> [f64; 2] {
        self.obs_residual_ov(o, poses, None, s)
    }

    /// `obs_residual` with frame `ov.0`'s pose replaced by `ov.1` (numeric Jacobians perturb
    /// one pose at a time; this avoids copying all poses per observation).
    fn obs_residual_ov(
        &self,
        o: &Obs,
        poses: &[Pose],
        ov: Option<(usize, &Pose)>,
        s: &State,
    ) -> [f64; 2] {
        let reff = self.points[o.point].reff;
        let get = |k: usize| match ov {
            Some((j, p)) if j == k => p,
            _ => &poses[k],
        };
        if o.dem {
            return [
                self.dem_residual(0, std::slice::from_ref(get(reff)), s),
                0.0,
            ];
        }
        if o.frame == reff {
            let p = self.cam.project(&Vector3::new(s.x, s.y, 1.0));
            return [p[0] - o.uv[0], p[1] - o.uv[1]];
        }
        let pair = [*get(reff), *get(o.frame)];
        self.residual(0, &pair, 1, s, &o.uv)
    }

    fn obs_loss(&self, o: &Obs) -> f64 {
        match (&self.dem, o.dem) {
            (Some(d), true) => d.loss,
            _ => self.loss,
        }
    }

    pub fn cost(&self, poses: &[Pose], st: &[State]) -> f64 {
        let mut c = 0.0;
        for (pt, s) in self.points.iter().zip(st) {
            for (k, uv) in &pt.obs {
                let r = self.residual(pt.reff, poses, *k, s, uv);
                c += cauchy_cost(r[0] * r[0] + r[1] * r[1], self.loss);
            }
            if let Some(d) = &self.dem {
                let r = self.dem_residual(pt.reff, poses, s);
                c += cauchy_cost(r * r, d.loss);
            }
        }
        if let Some((f, target, w)) = self.scale {
            let d = (poses[f].c - poses[0].c).norm() - target;
            c += 0.5 * (w * d).powi(2);
        }
        c
    }

    /// Reprojection errors (px) of every observation.
    pub fn errors(&self, poses: &[Pose], st: &[State]) -> Vec<f64> {
        let mut e = Vec::new();
        for (pt, s) in self.points.iter().zip(st) {
            for (k, uv) in &pt.obs {
                let r = self.residual(pt.reff, poses, *k, s, uv);
                e.push(r[0].hypot(r[1]));
            }
        }
        e
    }

    /// LM on poses (non-fixed frames) and points, points eliminated by Schur complement.
    pub fn solve(&self, poses: &mut [Pose], st: &mut [State], max_iters: usize) -> Stats {
        type M63 = SMatrix<f64, 6, 3>;
        let nf = poses.len();
        let mut slot = vec![usize::MAX; nf];
        let mut nfree = 0;
        for k in 0..nf {
            if !self.fixed[k] {
                slot[k] = nfree;
                nfree += 1;
            }
        }
        let nc = 6 * nfree;
        let obs: Vec<Obs> = self
            .points
            .iter()
            .enumerate()
            .flat_map(|(j, p)| {
                let dem = self.dem.is_some().then_some(Obs {
                    point: j,
                    frame: p.reff,
                    uv: [0.0; 2],
                    dem: true,
                });
                p.obs
                    .iter()
                    .map(move |(k, uv)| Obs {
                        point: j,
                        frame: *k,
                        uv: *uv,
                        dem: false,
                    })
                    .chain(dem)
            })
            .collect();
        let mut lambda = 1e-3;
        let mut cost = self.cost(poses, st);
        let mut iters = 0;
        for _ in 0..max_iters {
            iters += 1;
            // Per-observation Jacobian blocks (numeric, central differences): jk for the
            // observing frame, jr for the point's first frame, jp for the point.
            struct Lin {
                r: [f64; 2],
                w: f64,
                jk: [[f64; 6]; 2],
                jr: [[f64; 6]; 2],
                jp: [[f64; 3]; 2],
            }
            let lins: Vec<Lin> = obs
                .par_iter()
                .map(|o| {
                    let pt = &self.points[o.point];
                    let s = st[o.point];
                    let r = self.obs_residual(o, poses, &s);
                    let w = cauchy_w(r[0] * r[0] + r[1] * r[1], self.obs_loss(o));
                    let mut jk = [[0.0; 6]; 2];
                    let mut jr = [[0.0; 6]; 2];
                    // The first observation does not depend on any pose (it is the ray
                    // itself), and a DEM residual depends on the first frame only (jr).
                    let own = !o.dem && o.frame == pt.reff;
                    let h = 1e-6;
                    for (is_k, k, jj) in [(true, o.frame, &mut jk), (false, pt.reff, &mut jr)] {
                        if own || self.fixed[k] || (is_k && o.dem) {
                            continue;
                        }
                        for i in 0..6 {
                            let mut d = [0.0; 6];
                            d[i] = h;
                            let pp = apply(&poses[k], &d);
                            let rp = self.obs_residual_ov(o, poses, Some((k, &pp)), &s);
                            d[i] = -h;
                            let pm = apply(&poses[k], &d);
                            let rm = self.obs_residual_ov(o, poses, Some((k, &pm)), &s);
                            jj[0][i] = (rp[0] - rm[0]) / (2.0 * h);
                            jj[1][i] = (rp[1] - rm[1]) / (2.0 * h);
                        }
                    }
                    let mut jp = [[0.0; 3]; 2];
                    for i in 0..3 {
                        let hi = if i < 2 {
                            1e-7
                        } else {
                            1e-6 * s.z.abs().max(1e-6)
                        };
                        let mut sp = s;
                        sp[i] += hi;
                        let rp = self.obs_residual(o, poses, &sp);
                        sp[i] = s[i] - hi;
                        let rm = self.obs_residual(o, poses, &sp);
                        jp[0][i] = (rp[0] - rm[0]) / (2.0 * hi);
                        jp[1][i] = (rp[1] - rm[1]) / (2.0 * hi);
                    }
                    Lin { r, w, jk, jr, jp }
                })
                .collect();

            // Normal equations: H_cc dense, H_cp per point (sparse 6x3 blocks), H_pp 3x3.
            let np = self.points.len();
            let mut hcc = DMatrix::<f64>::zeros(nc, nc);
            let mut gc = DVector::<f64>::zeros(nc);
            let mut hpp = vec![Matrix3::<f64>::zeros(); np];
            let mut gp = vec![Vector3::<f64>::zeros(); np];
            let mut hcp: Vec<Vec<(usize, M63)>> = vec![Vec::new(); np];
            for (o, l) in obs.iter().zip(&lins) {
                let pt = &self.points[o.point];
                let own = !o.dem && o.frame == pt.reff;
                let both = [(o.frame, &l.jk), (pt.reff, &l.jr)];
                let blocks: &[_] = if own {
                    &[]
                } else if o.dem {
                    &both[1..]
                } else {
                    &both[..]
                };
                for &(ka, ja) in blocks {
                    if self.fixed[ka] {
                        continue;
                    }
                    let sa = 6 * slot[ka];
                    for &(kb, jb) in blocks {
                        if self.fixed[kb] {
                            continue;
                        }
                        let sb = 6 * slot[kb];
                        for a in 0..6 {
                            for b in 0..6 {
                                hcc[(sa + a, sb + b)] +=
                                    l.w * (ja[0][a] * jb[0][b] + ja[1][a] * jb[1][b]);
                            }
                        }
                    }
                    let mut v = M63::zeros();
                    for a in 0..6 {
                        gc[sa + a] += l.w * (ja[0][a] * l.r[0] + ja[1][a] * l.r[1]);
                        for b in 0..3 {
                            v[(a, b)] = l.w * (ja[0][a] * l.jp[0][b] + ja[1][a] * l.jp[1][b]);
                        }
                    }
                    let list = &mut hcp[o.point];
                    match list.iter_mut().find(|(s, _)| *s == slot[ka]) {
                        Some((_, acc)) => *acc += v,
                        None => list.push((slot[ka], v)),
                    }
                }
                for a in 0..3 {
                    gp[o.point][a] += l.w * (l.jp[0][a] * l.r[0] + l.jp[1][a] * l.r[1]);
                    for b in 0..3 {
                        hpp[o.point][(a, b)] +=
                            l.w * (l.jp[0][a] * l.jp[0][b] + l.jp[1][a] * l.jp[1][b]);
                    }
                }
            }
            if let Some((f, target, w)) = self.scale {
                if !self.fixed[f] {
                    let d = poses[f].c - poses[0].c;
                    let n = d.norm();
                    let r = w * (n - target);
                    let j = w * d / n;
                    let s = 6 * slot[f] + 3;
                    for a in 0..3 {
                        gc[s + a] += j[a] * r;
                        for b in 0..3 {
                            hcc[(s + a, s + b)] += j[a] * j[b];
                        }
                    }
                }
            }

            // Damped Schur complement; retry with more damping until the cost drops.
            let mut accepted = false;
            for _ in 0..10 {
                let mut s = hcc.clone();
                for i in 0..nc {
                    s[(i, i)] += lambda * hcc[(i, i)].max(1e-9);
                }
                let mut gs = gc.clone();
                let inv: Vec<Matrix3<f64>> = hpp
                    .iter()
                    .map(|h| {
                        let mut d = *h;
                        for i in 0..3 {
                            d[(i, i)] += lambda * h[(i, i)] + 1e-12;
                        }
                        d.try_inverse().unwrap_or_else(Matrix3::zeros)
                    })
                    .collect();
                // Schur reduction, parallel over fixed chunks of points; each chunk accumulates
                // its own (H_cp H_pp^-1 H_pc, H_cp H_pp^-1 g_p) and the chunks are subtracted in
                // order, so the result does not depend on thread scheduling.
                let ids: Vec<usize> = (0..np).collect();
                let parts: Vec<(DMatrix<f64>, DVector<f64>)> = ids
                    .par_chunks(np.div_ceil(16).max(1))
                    .map(|chunk| {
                        let mut m = DMatrix::<f64>::zeros(nc, nc);
                        let mut g = DVector::<f64>::zeros(nc);
                        for &j in chunk {
                            for (sa, va) in &hcp[j] {
                                let vi = va * inv[j];
                                let mut gv = g.fixed_rows_mut::<6>(6 * sa);
                                gv += vi * gp[j];
                                for (sb, vb) in &hcp[j] {
                                    let mut blk = m.fixed_view_mut::<6, 6>(6 * sa, 6 * sb);
                                    blk += vi * vb.transpose();
                                }
                            }
                        }
                        (m, g)
                    })
                    .collect();
                for (m, g) in parts {
                    s -= m;
                    gs -= g;
                }
                let Some(ch) = s.cholesky() else {
                    lambda *= 10.0;
                    continue;
                };
                let dc = -ch.solve(&gs);
                let mut new_poses = poses.to_vec();
                for k in 0..nf {
                    if !self.fixed[k] {
                        let s = 6 * slot[k];
                        new_poses[k] = apply(&poses[k], &dc.as_slice()[s..s + 6]);
                    }
                }
                let new_st: Vec<State> = (0..np)
                    .map(|j| {
                        let mut acc = gp[j];
                        for (sa, va) in &hcp[j] {
                            let d6 = SMatrix::<f64, 6, 1>::from_column_slice(
                                &dc.as_slice()[6 * sa..6 * sa + 6],
                            );
                            acc += va.transpose() * d6;
                        }
                        let mut n = st[j] - inv[j] * acc;
                        n.z = n.z.max(RHO_MIN);
                        n
                    })
                    .collect();
                let new_cost = self.cost(&new_poses, &new_st);
                if new_cost < cost {
                    let rel = (cost - new_cost) / cost;
                    poses.copy_from_slice(&new_poses);
                    st.copy_from_slice(&new_st);
                    cost = new_cost;
                    lambda = (lambda / 3.0).max(1e-9);
                    accepted = rel > 1e-8;
                    break;
                }
                lambda *= 4.0;
            }
            if !accepted {
                break;
            }
        }
        let mut e = self.errors(poses, st);
        let rms = (e.iter().map(|v| v * v).sum::<f64>() / e.len().max(1) as f64).sqrt();
        Stats {
            cost,
            rms_px: rms,
            median_px: median(&mut e),
            iterations: iters,
        }
    }
}

// ---------------------------------------------------------------- driver

/// Longest tracks first, round-robin over an 8x6 grid of first positions.
fn select(t: &Tracks, ids: &[usize], min_len: usize, max: usize) -> Vec<usize> {
    let (gw, gh) = (8usize, 6usize);
    let mut cells: Vec<Vec<usize>> = vec![Vec::new(); gw * gh];
    for &i in ids {
        let o = &t.obs[i];
        if o.len() < min_len {
            continue;
        }
        let (u, v) = (o[0].1, o[0].2);
        let cx = ((u / t.width as f64 * gw as f64) as usize).min(gw - 1);
        let cy = ((v / t.height as f64 * gh as f64) as usize).min(gh - 1);
        cells[cy * gw + cx].push(i);
    }
    for c in &mut cells {
        c.sort_by_key(|&i| std::cmp::Reverse(t.obs[i].len()));
    }
    let mut out = Vec::new();
    let mut round = 0;
    while out.len() < max {
        let mut any = false;
        for c in &cells {
            if let Some(&i) = c.get(round) {
                out.push(i);
                any = true;
                if out.len() >= max {
                    break;
                }
            }
        }
        if !any {
            break;
        }
        round += 1;
    }
    out
}

#[derive(Serialize)]
struct Report {
    frames: usize,
    tracks_in: usize,
    tracks_used: usize,
    foreground_dropped: usize,
    outliers_dropped: usize,
    observations: usize,
    init: String,
    init_rotation_deg: f64,
    init_rms_px: f64,
    cost: f64,
    rms_px: f64,
    median_px: f64,
    iterations: usize,
    seconds: f64,
}

fn make_point(t: &Tracks, i: usize) -> Point {
    let o = &t.obs[i];
    Point {
        reff: o[0].0,
        obs: o.iter().map(|x| (x.0, [x.1, x.2])).collect(),
    }
}

pub fn run(a: Args) -> Res<()> {
    let t0 = Instant::now();
    fs::create_dir_all(&a.out)?;
    rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build_global()
        .ok();
    let t = read_tracks(&a.tracks)?;
    let duration = (t.frames.len() - 1) as f64 / a.fps;
    // Each kept frame's time as a fraction of the clip.
    let (t, frac) = thin_frames(t, a.frame_step);
    let nf = t.frames.len();
    if a.frame_step > 1 {
        eprintln!("frames: every {}th, {nf} kept", a.frame_step);
    }
    let f = match (a.focal, &a.exif) {
        (Some(f), _) => f,
        (None, Some(p)) => {
            let x = crate::common::read_lens_exif(p)?;
            let e = monoplot::lens::focal_from_exif(&x, t.width, t.height)
                .ok_or("--exif has neither a listed LensModel nor FocalLengthIn35mmFormat")?;
            if let Some(n) = &e.note {
                eprintln!("focal: {n}");
            }
            eprintln!(
                "focal: {:.1} px ± {:.0}% from {:?}",
                e.intrinsics.fx,
                100.0 * e.rel_sigma,
                e.source
            );
            e.intrinsics.fx
        }
        (None, None) => return Err("give --focal PX or --exif FILE".into()),
    };
    let cam = Pinhole {
        f,
        cx: t.width as f64 / 2.0,
        cy: t.height as f64 / 2.0,
    };
    let all: Vec<usize> = (0..t.obs.len()).collect();
    let chosen = select(&t, &all, a.min_len, usize::MAX);

    // ---- rotations, frame to frame
    let bearing = |u: f64, v: f64| cam.ray(u, v).normalize();
    let mut rots = vec![Matrix3::identity(); nf];
    for k in 1..nf {
        let mut pairs = Vec::new();
        for &i in &chosen {
            let o = &t.obs[i];
            let a = o.iter().find(|x| x.0 == k - 1);
            let b = o.iter().find(|x| x.0 == k);
            if let (Some(a), Some(b)) = (a, b) {
                pairs.push((bearing(a.1, a.2), bearing(b.1, b.2)));
            }
        }
        let rel = robust_rotation(&pairs, 2.0 / f);
        rots[k] = rel * rots[k - 1];
    }
    let total_rot = Rotation3::from_matrix_unchecked(rots[nf - 1])
        .angle()
        .to_degrees();

    // ---- foreground: tracks that barely move while rotation predicts a lot
    let mut fg = 0;
    let candidates: Vec<usize> = chosen
        .into_iter()
        .filter(|&i| {
            let o = &t.obs[i];
            let (a, b) = (o[0], o[o.len() - 1]);
            let moved = (b.1 - a.1).hypot(b.2 - a.2);
            let rel = rots[b.0] * rots[a.0].transpose();
            let p = cam.project(&(rel * cam.ray(a.1, a.2)));
            let predicted = (p[0] - a.1).hypot(p[1] - a.2);
            let static_fg = predicted > 10.0 && moved < 0.2 * predicted;
            fg += static_fg as usize;
            !static_fg
        })
        .collect();

    // ---- direction of travel: constant velocity, c_k = frac_k T, from (first, last) pairs
    let mut ns = Vec::new();
    for &i in &candidates {
        let o = &t.obs[i];
        let (a, b) = (o[0], o[o.len() - 1]);
        let wa = rots[a.0].transpose() * bearing(a.1, a.2);
        let wb = rots[b.0].transpose() * bearing(b.1, b.2);
        ns.push(wa.cross(&wb));
    }
    let mut w = vec![1.0; ns.len()];
    let mut tdir = Vector3::z();
    for _ in 0..6 {
        let mut m = Matrix3::zeros();
        for (n, wi) in ns.iter().zip(&w) {
            m += *wi * n * n.transpose();
        }
        let e = SymmetricEigen::new(m);
        tdir = e.eigenvectors.column(e.eigenvalues.imin()).into_owned();
        let mut res: Vec<f64> = ns.iter().map(|n| n.dot(&tdir).abs()).collect();
        let c = (median(&mut res.clone()) * 2.0).max(1e-12);
        for (wi, r) in w.iter_mut().zip(res.iter_mut()) {
            *wi = cauchy_w(*r * *r, c);
        }
    }
    let all_pts: Vec<Point> = candidates.iter().map(|&i| make_point(&t, i)).collect();
    // Sign of T: the one that puts more points in front.
    let mut best: Option<(usize, Vec<Pose>)> = None;
    for s in [1.0, -1.0] {
        let poses: Vec<Pose> = (0..nf)
            .map(|k| Pose {
                r: rots[k],
                c: s * tdir * frac[k],
            })
            .collect();
        let front = all_pts
            .iter()
            .filter(|p| triangulate(p, &poses, &cam).1)
            .count();
        if best.as_ref().is_none_or(|b| front > b.0) {
            best = Some((front, poses));
        }
    }
    let mut poses = best.unwrap().1;
    let ids = select(&t, &candidates, a.min_len, a.max_tracks);
    let mut pts: Vec<Point> = ids.iter().map(|&i| make_point(&t, i)).collect();
    let mut fixed = vec![false; nf];
    fixed[0] = true;
    let scale = Some((nf - 1, 1.0, 1e4));
    let mut inits: Vec<(String, Vec<Pose>)> = Vec::new();
    if let Some(dir) = &a.init_model {
        inits.push(("model".into(), poses_from_colmap(dir, &t.frames)?));
    } else {
        if a.init != "essential" {
            inits.push(("velocity".into(), poses.clone()));
        }
        if a.init != "velocity" {
            match essential_init(&t, &candidates, &cam, &rots) {
                Some(e) => inits.push(("essential".into(), e)),
                None if a.init == "essential" => return Err("essential init failed".into()),
                None => eprintln!("init: essential failed, using velocity"),
            }
        }
    }

    // ---- triangulate, solve; drop outliers and solve again
    fn problem<'p>(
        cam: Pinhole,
        pts: &'p [Point],
        loss: f64,
        fixed: &[bool],
        scale: Option<(usize, f64, f64)>,
    ) -> Problem<'p> {
        Problem {
            cam,
            points: pts,
            loss,
            fixed: fixed.to_vec(),
            scale,
            dem: None,
        }
    }
    // Race: with more than one init, run LM from each in rounds of --race-iters; after each
    // round an init whose robust cost is more than RACE_MARGIN above the best one's is
    // dropped (the initial cost does not predict the converged one, and two inits can be
    // level for a while before one stalls in a worse basin). The race ends when one init is
    // left, when every init has converged (the cheapest goes on), or at --max-iters.
    const RACE_MARGIN: f64 = 0.05;
    struct Run {
        kind: String,
        poses: Vec<Pose>,
        st: Vec<State>,
        init_rms: f64,
        cost: f64,
        iters: usize,
        converged: bool,
    }
    let rms_of = |e: Vec<f64>| (e.iter().map(|v| v * v).sum::<f64>() / e.len() as f64).sqrt();
    let pr = problem(cam, &pts, a.loss, &fixed, scale);
    let mut runs: Vec<Run> = inits
        .into_iter()
        .map(|(kind, p)| {
            let st: Vec<State> = pts.iter().map(|q| triangulate(q, &p, &cam).0).collect();
            Run {
                init_rms: rms_of(pr.errors(&p, &st)),
                cost: pr.cost(&p, &st),
                kind,
                poses: p,
                st,
                iters: 0,
                converged: false,
            }
        })
        .collect();
    while runs.len() > 1 && runs.iter().any(|r| !r.converged && r.iters < a.max_iters) {
        for r in runs
            .iter_mut()
            .filter(|r| !r.converged && r.iters < a.max_iters)
        {
            let n = a.race_iters.max(1).min(a.max_iters - r.iters);
            let s = pr.solve(&mut r.poses, &mut r.st, n);
            r.converged = s.iterations < n;
            r.iters += s.iterations;
            r.cost = s.cost;
        }
        let best = runs.iter().map(|r| r.cost).fold(f64::INFINITY, f64::min);
        eprintln!(
            "race: {}",
            runs.iter()
                .map(|r| format!(
                    "{} cost {:.1} after {}{}",
                    r.kind,
                    r.cost,
                    r.iters,
                    if r.converged { " (converged)" } else { "" }
                ))
                .collect::<Vec<_>>()
                .join(", ")
        );
        runs.retain(|r| r.cost <= best * (1.0 + RACE_MARGIN));
    }
    let win = runs
        .into_iter()
        .min_by(|x, y| x.cost.total_cmp(&y.cost))
        .unwrap();
    let (init_kind, init_rms, raced) = (win.kind, win.init_rms, win.iters);
    poses = win.poses;
    let mut st = win.st;
    let mut s1 = if win.converged {
        let mut e = pr.errors(&poses, &st);
        Stats {
            cost: win.cost,
            rms_px: rms_of(e.clone()),
            median_px: median(&mut e),
            iterations: 0,
        }
    } else {
        pr.solve(&mut poses, &mut st, a.max_iters - raced)
    };
    s1.iterations += raced;
    drop(pr);
    eprintln!(
        "pass 1: {} tracks, cost {:.1}, rms {:.2} px (init {:.1}), median {:.2} px, {} iterations, {:.1} s",
        pts.len(),
        s1.cost,
        s1.rms_px,
        init_rms,
        s1.median_px,
        s1.iterations,
        t0.elapsed().as_secs_f64()
    );
    // Drop observations over 3 px; tracks left with fewer than min_len of them go.
    let mut outliers = 0;
    {
        let pr = problem(cam, &pts, a.loss, &fixed, scale);
        let mut kept = Vec::new();
        let mut kept_st = Vec::new();
        for (p, s) in pts.iter().zip(&st) {
            let mut q = p.clone();
            q.obs.retain(|(k, uv)| {
                let r = pr.residual(p.reff, &poses, *k, s, uv);
                r[0].hypot(r[1]) < 3.0
            });
            // The first observation anchors the state; it must survive.
            if q.obs.len() >= a.min_len && q.obs[0].0 == p.reff {
                kept.push(q);
                kept_st.push(*s);
            } else {
                outliers += 1;
            }
        }
        pts = kept;
        st = kept_st;
    }
    let pr = problem(cam, &pts, a.loss, &fixed, scale);
    let s2 = pr.solve(&mut poses, &mut st, a.max_iters);
    let nobs: usize = pts.iter().map(|p| p.obs.len()).sum();
    eprintln!(
        "pass 2: {} tracks ({outliers} dropped, {fg} foreground), {nobs} obs, cost {:.1}, rms {:.2} px, median {:.2} px, {} iterations; total {:.1} s",
        pts.len(),
        s2.cost,
        s2.rms_px,
        s2.median_px,
        s2.iterations,
        t0.elapsed().as_secs_f64()
    );
    write_colmap(&a.out, &t, &cam, &poses, &pts, &st, &pr)?;
    write_json(
        &a.out.join("ba.json"),
        &Report {
            frames: nf,
            tracks_in: t.obs.len(),
            tracks_used: pts.len(),
            foreground_dropped: fg,
            outliers_dropped: outliers,
            observations: nobs,
            init: init_kind,
            init_rotation_deg: total_rot,
            init_rms_px: init_rms,
            cost: s2.cost,
            rms_px: s2.rms_px,
            median_px: s2.median_px,
            iterations: s1.iterations + s2.iterations,
            seconds: t0.elapsed().as_secs_f64(),
        },
    )?;
    if let Some(reg) = &a.register {
        dem_stage(&a, reg, &t, duration, cam, &poses, &pts, &st)?;
    }
    Ok(())
}

/// COLMAP TXT model: one pinhole camera as SIMPLE_RADIAL with k1 = 0; points farther than
/// 500 baselines are left out.
pub fn write_colmap(
    dir: &Path,
    t: &Tracks,
    cam: &Pinhole,
    poses: &[Pose],
    pts: &[Point],
    st: &[State],
    pr: &Problem,
) -> Res<()> {
    fs::write(
        dir.join("cameras.txt"),
        format!(
            "1 SIMPLE_RADIAL {} {} {} {} {} 0\n",
            t.width, t.height, cam.f, cam.cx, cam.cy
        ),
    )?;
    let mut images = String::new();
    for (k, (p, name)) in poses.iter().zip(&t.frames).enumerate() {
        let q = UnitQuaternion::from_matrix(&p.r);
        let tv = -(p.r * p.c);
        writeln!(
            images,
            "{} {} {} {} {} {} {} {} 1 {name}\n",
            k + 1,
            q.w,
            q.i,
            q.j,
            q.k,
            tv.x,
            tv.y,
            tv.z
        )?;
    }
    fs::write(dir.join("images.txt"), images)?;
    let baseline = (poses[poses.len() - 1].c - poses[0].c).norm();
    let mut out = String::new();
    for (j, (p, s)) in pts.iter().zip(st).enumerate() {
        if 1.0 / s.z > 500.0 * baseline {
            continue;
        }
        let x = world(poses, p.reff, s);
        let err = p
            .obs
            .iter()
            .map(|(k, uv)| {
                let r = pr.residual(p.reff, poses, *k, s, uv);
                r[0].hypot(r[1])
            })
            .sum::<f64>()
            / p.obs.len() as f64;
        let mut line = format!("{} {} {} {} 128 128 128 {err:.3}", j + 1, x.x, x.y, x.z);
        for (k, _) in &p.obs {
            write!(line, " {} 0", k + 1)?;
        }
        writeln!(out, "{line}")?;
    }
    fs::write(dir.join("points3D.txt"), out)?;
    Ok(())
}

/// Poses of `names` from a COLMAP TXT model, moved so frame 0 is the identity at the origin and
/// |c_last - c_0| = 1.
pub(crate) fn poses_from_colmap(dir: &Path, names: &[String]) -> Res<Vec<Pose>> {
    let text = fs::read_to_string(dir.join("images.txt"))?;
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with('#')).collect();
    let mut found = std::collections::HashMap::new();
    for l in lines.iter().step_by(2) {
        let t: Vec<&str> = l.split_whitespace().collect();
        if t.len() < 10 {
            continue;
        }
        let v: Vec<f64> = t[1..8]
            .iter()
            .map(|x| x.parse().unwrap_or(f64::NAN))
            .collect();
        let q = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(v[0], v[1], v[2], v[3]));
        let r = q.to_rotation_matrix().into_inner();
        let c = -(r.transpose() * Vector3::new(v[4], v[5], v[6]));
        found.insert(t[9].to_owned(), Pose { r, c });
    }
    let raw: Vec<Pose> = names
        .iter()
        .map(|n| {
            found
                .get(n)
                .copied()
                .ok_or_else(|| format!("{n} not in model"))
        })
        .collect::<Result<_, _>>()?;
    let (r0, c0) = (raw[0].r, raw[0].c);
    let s = 1.0 / (raw[raw.len() - 1].c - c0).norm();
    Ok(raw
        .iter()
        .map(|p| Pose {
            r: p.r * r0.transpose(),
            c: s * (r0 * (p.c - c0)),
        })
        .collect())
}

// ---------------------------------------------------------------- DEM-anchored BA

#[derive(Serialize)]
struct DemReport {
    tracks: usize,
    reprojection_rms_px: [f64; 2],
    reprojection_median_px: [f64; 2],
    dem_median_abs_m: [f64; 2],
    dem_within_10m: [f64; 2],
    speed_m_s: [f64; 2],
    iterations: usize,
    seconds: f64,
    off_terrain_dropped: usize,
}

/// Median |height above DEM| (m) and the fraction within 10 m, over points on the grid.
fn dem_misfit(g: &Grid, poses: &[Pose], pts: &[Point], st: &[State]) -> (f64, f64) {
    let mut d: Vec<f64> = pts
        .iter()
        .zip(st)
        .filter_map(|(p, s)| {
            let x = world(poses, p.reff, s);
            g.at(x.x, x.y).map(|h| (x.z - h).abs())
        })
        .collect();
    if d.is_empty() {
        return (f64::NAN, 0.0);
    }
    let w10 = d.iter().filter(|v| **v < 10.0).count() as f64 / d.len() as f64;
    (median(&mut d), w10)
}

fn dem_stage(
    a: &Args,
    reg: &Path,
    t: &Tracks,
    duration: f64,
    cam: Pinhole,
    rel: &[Pose],
    pts: &[Point],
    rel_st: &[State],
) -> Res<()> {
    let all_pts = pts;
    let t0 = Instant::now();
    let v: serde_json::Value = read_json(&reg.join("register.json"))?;
    let num = |x: &serde_json::Value| x.as_f64().ok_or("register.json: bad number");
    let (lon, lat) = (num(&v["prior"]["lon"])?, num(&v["prior"]["lat"])?);
    let r = &v["solutions"][0]["result"];
    let m = Orientation::new(num(&r["yaw"])?, num(&r["pitch"])?, num(&r["roll"])?).enu_from_cam()
        * rel[0].r;
    let s = num(&r["scale"])?;
    let tr = Vector3::new(num(&r["east"])?, num(&r["north"])?, num(&r["up"])?);
    // The block in local ENU: x_enu = s M (x - c_0) + t. Rays stay, inverse depths scale.
    let mut poses: Vec<Pose> = rel
        .iter()
        .map(|p| Pose {
            r: p.r * m.transpose(),
            c: s * (m * (p.c - rel[0].c)) + tr,
        })
        .collect();
    let all_st: Vec<State> = rel_st
        .iter()
        .map(|x| State::new(x.x, x.y, x.z / s))
        .collect();
    let speed = |p: &[Pose]| (p[p.len() - 1].c - p[0].c).norm() / duration;
    let reach = all_pts
        .iter()
        .zip(&all_st)
        .filter(|(_, x)| x.z > 1.0 / 25_000.0)
        .map(|(p, x)| {
            let w = world(&poses, p.reff, x);
            w.x.abs().max(w.y.abs())
        })
        .fold(0f64, f64::max);
    let half = (reach + 2000.0).min(25_000.0);
    let frame = EnuFrame::new(LonLatAlt::new(lon, lat, 0.0));
    let terrain = a.terrain.load()?;
    let grid = Grid::sample(&terrain, &frame, half, 10.0, a.threads);
    eprintln!(
        "dem: grid ±{half:.0} m in {:.1} s",
        t0.elapsed().as_secs_f64()
    );

    // Cloud rejection: a cloud triangulates to a consistent but wrong point, often hundreds of
    // metres off the terrain; such tracks would bend the block, so they leave before the solve.
    let c0 = poses[0].c;
    let off_terrain = |p: &Point, x: &State| {
        let w = world(&poses, p.reff, x);
        grid.at(w.x, w.y).is_some_and(|h| {
            a.cloud_px > 0.0 && cam.f * (w.z - h).abs() / (w - c0).norm().max(1.0) > a.cloud_px
        })
    };
    let (kept, mut st): (Vec<Point>, Vec<State>) = all_pts
        .iter()
        .zip(&all_st)
        .filter(|(p, x)| !off_terrain(p, x))
        .map(|(p, x)| (p.clone(), *x))
        .unzip();
    let clouds = all_pts.len() - kept.len();
    eprintln!(
        "dem: {clouds} of {} points off the terrain by > {} px dropped",
        all_pts.len(),
        a.cloud_px
    );
    let pts = &kept[..];

    let plain = Problem {
        cam,
        points: pts,
        loss: a.loss,
        fixed: vec![false; poses.len()],
        scale: None,
        dem: None,
    };
    let e0 = plain.errors(&poses, &st);
    let (dem0, w0) = dem_misfit(&grid, &poses, pts, &st);
    let speed0 = speed(&poses);
    let mut iters = 0;
    let coarse = grid.blurred(30.0);
    for g in [&coarse, &grid] {
        let pr = Problem {
            cam,
            points: pts,
            loss: a.loss,
            fixed: vec![false; poses.len()],
            scale: None,
            dem: Some(DemTerm {
                grid: g,
                sigma_px: a.dem_sigma,
                loss: a.dem_loss,
            }),
        };
        iters += pr.solve(&mut poses, &mut st, 100).iterations;
    }
    let e1 = plain.errors(&poses, &st);
    let (dem1, w1) = dem_misfit(&grid, &poses, pts, &st);
    let stat = |e: &[f64]| {
        let mut v = e.to_vec();
        let rms = (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
        (rms, median(&mut v))
    };
    let ((rms0, med0), (rms1, med1)) = (stat(&e0), stat(&e1));
    eprintln!(
        "dem BA: reprojection rms {rms0:.2} -> {rms1:.2} px (median {med0:.2} -> {med1:.2}), DEM median |dz| {dem0:.1} -> {dem1:.1} m (<10 m {:.0}% -> {:.0}%), speed {speed0:.1} -> {:.1} m/s, {iters} iterations, {:.1} s",
        100.0 * w0,
        100.0 * w1,
        speed(&poses),
        t0.elapsed().as_secs_f64()
    );
    let dir = a.out.join("dem");
    fs::create_dir_all(&dir)?;
    for (p, name) in poses.iter().zip(&t.frames) {
        let params = CameraParams {
            position: frame.enu_to_geodetic(&p.c),
            orientation: Orientation::from_enu_from_cam(&p.r.transpose()),
            intrinsics: Intrinsics::pinhole(cam.f, cam.f, cam.cx, cam.cy),
            width: t.width,
            height: t.height,
            refraction_k: geo_util::DEFAULT_REFRACTION_K,
        };
        let stem = name.rsplit_once('.').map_or(name.as_str(), |s| s.0);
        write_json(&dir.join(format!("camera-{stem}.json")), &params)?;
    }
    write_json(
        &dir.join("dem-ba.json"),
        &DemReport {
            tracks: pts.len(),
            reprojection_rms_px: [rms0, rms1],
            reprojection_median_px: [med0, med1],
            dem_median_abs_m: [dem0, dem1],
            dem_within_10m: [w0, w1],
            speed_m_s: [speed0, speed(&poses)],
            iterations: iters,
            seconds: t0.elapsed().as_secs_f64(),
            off_terrain_dropped: clouds,
        },
    )?;
    Ok(())
}
