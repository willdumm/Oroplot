//! Position, height and orientation from a skyline and one control point
//! (docs/experiments/ctrl1.md).
//!
//! A known map point at a known pixel fixes two of the three rotation angles at *every*
//! hypothesised camera position: only the roll about the point's ray stays free. So the
//! search runs over positions and heights, the rotation follows ([`slaved`]), and the
//! skyline scores what is left. The point is in the search from the first step, not only
//! in the final solve:
//!
//! 1. **Seeds.** A few dozen sites, one coarse [`HeightPanorama`] each (every height, and
//!    first-order parallax around the site). Around each, a sub-grid of positions × a
//!    height ladder. Per node: yaw and pitch from the point, a gate on the orientation
//!    prior, one closed-form roll step, and a blurred robust skyline cost.
//! 2. **Solve.** The best distinct nodes are solved (blur annealed to none) over
//!    (point pixel offset u, v; roll; east; north; log height). The rotation stays slaved
//!    to the point, so a change of position does not need a compensating change of
//!    rotation: the yaw/cross-track and pitch/height valleys are gone.
//! 3. **Polish.** The best are re-rendered where they settled, at rising resolution.
//! 4. **Rank** by one joint cost ([`JointCost`]): skyline (Student-t, distance-dependent σ,
//!    autocorrelation), point, orientation and height priors, and line of sight.
//!
//! Without a control point the same search runs with a virtual anchor: a skyline pixel
//! and the rendered skyline point it is matched to, over a yaw grid, with no cost on the
//! pixel offset. That is the K = 0 version, for isolating what the point adds.

use crate::altitude::MIN_AGL_M;
use crate::anneal::{
    agl_of, blurred, cauchy, l_of, polish_stack, sites, slopes, Blur, HeightPanorama, Observed,
    SCORE_CAP_PX,
};
use crate::camera::{az_el, az_el_to_enu, Camera, Orientation};
use crate::combo::{deviance, neff_factor, residual_sigma};
use crate::ctrl::HeightMode;
use crate::horizon::{self, HorizonOptions};
use crate::lm::{self, LmOptions};
use crate::solve::{ControlPoint, PoseSigma, SolveOptions};
use crate::MonoplotError;
use geo_util::{azimuth_radius, refraction_lift, EnuFrame, LocalSphere, LonLatAlt};
use nalgebra::{DVector, Vector3};
use terrain::{Terrain, Track};

#[derive(Debug, Clone)]
pub struct Ctrl1Options {
    pub radius_m: f64,
    pub height: HeightMode,
    pub eye_height_m: f64,
    pub ground_sigma_m: f64,
    /// σ (m) of the prior altitude with [`HeightMode::Prior`].
    pub alt_sigma_m: f64,
    /// Click noise (px) and DEM height error (m) of the point; the DEM error also widens
    /// the skyline tolerance where the skyline is near.
    pub click_px: f64,
    pub dem_sigma_m: f64,
    /// σ (m, per axis) of a horizontal map error of the point: widens its pixel σ by this
    /// over the distance (half of it vertically). 0 = the point is exact on the map.
    pub map_sigma_m: f64,
    /// Coarse renders, positions per side of each site's sub-grid, seeds kept per site.
    pub sites: usize,
    pub sub: usize,
    pub keep_per_site: usize,
    /// Seeds solved, candidates re-rendered coarsely, candidates polished at full resolution.
    pub solves: usize,
    pub coarse: usize,
    pub full: usize,
    /// Yaw step (deg) of the seed grid without a point.
    pub yaw_step_deg: f64,
    /// Places further apart than this (m) are distinct; at most `max_places` are returned.
    pub merge_m: f64,
    pub max_places: usize,
    /// Extra starting cameras, polished like any candidate.
    pub starts: Vec<Camera>,
    /// Ignore the point in the search and in the solves; only the final ranking uses it
    /// (for measuring what the point's use in the search adds).
    pub rank_only: bool,
    /// Weigh the skyline in the last full-resolution solve as the joint cost does (its
    /// measured noise and autocorrelation) instead of as independent [`SKY_SIGMA_PX`] points.
    pub reweight: bool,
}

impl Default for Ctrl1Options {
    fn default() -> Self {
        Self {
            radius_m: 1500.0,
            height: HeightMode::Unknown,
            eye_height_m: 1.6,
            ground_sigma_m: 3.0,
            alt_sigma_m: 10.0,
            click_px: 2.0,
            dem_sigma_m: 3.0,
            map_sigma_m: 0.0,
            sites: 37,
            sub: 5,
            keep_per_site: 8,
            solves: 120,
            coarse: 14,
            full: 5,
            yaw_step_deg: 2.0,
            merge_m: 60.0,
            max_places: 3,
            starts: Vec::new(),
            rank_only: false,
            reweight: false,
        }
    }
}

pub struct Ctrl1Input<'a> {
    pub terrain: &'a Terrain,
    pub prior: &'a Camera,
    pub sigma: PoseSigma,
    pub point: Option<ControlPoint>,
    pub skyline: &'a [[f64; 2]],
    pub horizon: &'a HorizonOptions,
    pub solve: &'a SolveOptions,
}

/// The joint cost of one camera (−2 log likelihood, up to a constant).
#[derive(Debug, Clone, Copy, Default)]
pub struct JointCost {
    pub skyline: f64,
    pub point: f64,
    pub orientation: f64,
    pub height: f64,
    pub sight: f64,
    /// Control-point reprojection error (px).
    pub point_px: f64,
}

impl JointCost {
    pub fn total(&self) -> f64 {
        self.skyline + self.point + self.orientation + self.height + self.sight
    }
}

#[derive(Debug, Clone)]
pub struct Place {
    pub camera: Camera,
    pub agl_m: f64,
    pub cost: JointCost,
    /// Cost above the best place's, and its softmax weight among the returned places.
    pub delta: f64,
    pub weight: f64,
    /// Mean capped normal skyline misfit (px).
    pub score_px: f64,
}

#[derive(Debug, Clone)]
pub struct Ctrl1Result {
    pub places: Vec<Place>,
    pub renders: usize,
    pub nodes: usize,
    pub seeds: usize,
}

const HEIGHTS_M: [f64; 12] = [
    1.6, 6.0, 20.0, 50.0, 100.0, 180.0, 300.0, 480.0, 750.0, 1150.0, 1800.0, 2800.0,
];
const TOP_AGL_M: f64 = 4000.0;
const SITE_COARSE: f64 = 6.0;
const POLISH_COARSE: f64 = 3.0;
/// Skyline σ (px) of the solves (the ranking estimates its own).
const SKY_SIGMA_PX: f64 = 3.0;
const SEED_BLUR_DEG: f64 = 1.0;
const SEED_POINTS: usize = 48;
/// Implied pitch further than this many prior σ from the prior is gated out.
const GATE_SIGMA: f64 = 3.0;
const FLOOR_SIGMA_PX: f64 = 1.0;

fn wrap(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

/// The orientation with roll `roll` (deg) that turns camera-frame bearing `b` to ENU
/// direction `w` (both unit): yaw and pitch in closed form. `None` if none exists.
pub fn slaved(b: &Vector3<f64>, w: &Vector3<f64>, roll: f64) -> Option<Orientation> {
    let (s, c) = roll.to_radians().sin_cos();
    let x = b.x * c - b.y * s;
    let u = -b.x * s - b.y * c;
    let h = u.hypot(b.z);
    let q = w.z / h;
    if q.abs() > 1.0 {
        return None;
    }
    let p = q.asin() - u.atan2(b.z);
    let fwd = b.z * p.cos() - u * p.sin();
    let yaw = w.x.atan2(w.y) - x.atan2(fwd);
    Some(Orientation::new(yaw.to_degrees(), p.to_degrees(), roll))
}

/// What the rotation is slaved to: a pixel and a world point (site ENU, altitude datum).
#[derive(Clone, Copy)]
struct Anchor {
    px: [f64; 2],
    world: LonLatAlt,
    /// A real control point (its pixel offset costs) or a virtual one.
    real: bool,
}

#[derive(Clone, Copy)]
struct State {
    /// Anchor pixel offset (px).
    uv: [f64; 2],
    roll: f64,
    en: [f64; 2],
    l: f64,
}

#[derive(Clone)]
struct Cand {
    st: State,
    anchor: Anchor,
    pos: LonLatAlt,
    o: Orientation,
    agl: f64,
    cost: f64,
}

struct Ctx<'a> {
    input: &'a Ctrl1Input<'a>,
    opts: &'a Ctrl1Options,
    obs: &'a Observed,
    prior_frame: EnuFrame,
}

/// One site: its panorama and the anchor in its frame.
struct Lv<'a> {
    cx: &'a Ctx<'a>,
    hp: &'a HeightPanorama,
    obs: &'a Observed,
    anchor: Anchor,
    vw: Vector3<f64>,
    prior_en: Vector3<f64>,
    trust_m: f64,
    /// Skyline σ (px) and residual weight of the solves.
    sky: (f64, f64),
}

impl<'a> Lv<'a> {
    fn new(cx: &'a Ctx<'a>, hp: &'a HeightPanorama, obs: &'a Observed, anchor: Anchor, trust_m: f64) -> Self {
        let p = cx.input.prior.position;
        Self {
            cx,
            hp,
            obs,
            anchor,
            vw: hp.frame.geodetic_to_enu(anchor.world),
            prior_en: hp.frame.geodetic_to_enu(LonLatAlt::new(p.lon, p.lat, 0.0)),
            trust_m,
            sky: (SKY_SIGMA_PX, 1.0),
        }
    }
    fn ground(&self, en: [f64; 2]) -> f64 {
        let q = self.hp.frame.enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
        self.cx
            .input
            .terrain
            .elevation(q.lon, q.lat)
            .unwrap_or(self.hp.z_top - TOP_AGL_M)
    }
    /// Apparent ENU vector from the eye to the anchor.
    fn to_anchor(&self, en: [f64; 2], z: f64) -> Vector3<f64> {
        let mut v = Vector3::new(self.vw.x - en[0], self.vw.y - en[1], self.vw.z - z);
        let d = v.x.hypot(v.y);
        let r = azimuth_radius(self.hp.origin.lat.to_radians(), v.x.atan2(v.y));
        v.z += refraction_lift(d, r, self.cx.input.prior.refraction_k);
        v
    }
    fn bearing(&self, uv: [f64; 2]) -> Vector3<f64> {
        let (x, y) = self
            .cx
            .input
            .prior
            .intrinsics
            .from_pixel([self.anchor.px[0] + uv[0], self.anchor.px[1] + uv[1]]);
        Vector3::new(x, y, 1.0).normalize()
    }
    fn orientation(&self, s: &State, z: f64) -> Option<Orientation> {
        let w = self.to_anchor(s.en, z);
        if w.norm() < 1.0 {
            return None;
        }
        slaved(&self.bearing(s.uv), &w.normalize(), s.roll)
    }
    /// Vertical misfits (px, NaN = none), rendered rows and per-point σ (px).
    fn misfits(&self, o: &Orientation, en: [f64; 2], z: f64, med: bool) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let r = o.enu_from_cam();
        let b = if med { &self.obs.bearings_med } else { &self.obs.bearings };
        let n = b.len();
        let (mut e, mut rows, mut sg) = (Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n));
        for (b, p) in b.iter().zip(&self.obs.px) {
            let (az, el) = az_el(&(r * b));
            match self.hp.sky(az, z, en) {
                Some((s, d)) => {
                    let v = (el - s) * self.obs.f;
                    e.push(v);
                    rows.push(p[1] + v);
                    sg.push(self.cx.opts.dem_sigma_m * self.obs.f / d.max(10.0));
                }
                None => {
                    e.push(f64::NAN);
                    rows.push(f64::NAN);
                    sg.push(0.0);
                }
            }
        }
        (e, rows, sg)
    }
    fn normal(&self, o: &Orientation, en: [f64; 2], z: f64) -> (Vec<f64>, Vec<f64>) {
        let (e, rows, sg) = self.misfits(o, en, z, false);
        let xs: Vec<f64> = self.obs.px.iter().map(|p| p[0]).collect();
        let s = slopes(&xs, &rows);
        (e.iter().zip(&s).map(|(e, s)| e / (1.0 + s * s).sqrt()).collect(), sg)
    }

    /// Seed cost of a node (already gated): one roll step, then the blurred robust misfit.
    fn seed(&self, mut s: State, z: f64, blur: &Blur, xs: &[f64]) -> Option<(State, f64)> {
        let i = self.cx.input;
        let (o0, sg) = (i.prior.orientation, i.sigma);
        let c = 8.0;
        let mut best: Option<(State, f64)> = None;
        for step in 0..2 {
            let o = self.orientation(&s, z)?;
            if wrap(o.yaw - o0.yaw).abs() > i.solve.yaw_search_deg
                || (o.pitch - o0.pitch).abs() > GATE_SIGMA * sg.pitch_deg
            {
                return best;
            }
            let (e, _, _) = self.misfits(&o, s.en, z, true);
            let eb = blurred(blur, &e);
            let n = eb.len() as f64;
            let k = (SCORE_CAP_PX / c * 4.0).powi(2).ln_1p();
            let sky: f64 = eb
                .iter()
                .map(|v| if v.is_finite() { (v / c).powi(2).ln_1p() } else { k })
                .sum::<f64>()
                / n;
            let pr = ((o.pitch - o0.pitch) / sg.pitch_deg).powi(2)
                + ((s.roll - o0.roll) / sg.roll_deg).powi(2);
            let cost = sky + 0.02 * pr;
            if best.is_none_or(|b| cost < b.1) {
                best = Some((s, cost));
            }
            if step == 1 {
                break;
            }
            // Roll about the anchor tilts the misfit by (x − x_a)/f px per radian.
            let (mut num, mut den) = (0.0, 0.0);
            let mut mean = (0.0, 0.0);
            for (v, x) in eb.iter().zip(xs) {
                if v.is_finite() {
                    let w = 1.0 / (1.0 + (v / 30.0).powi(2));
                    let g = x - self.anchor.px[0];
                    num += w * v * g;
                    den += w * g * g;
                    mean = (mean.0 + w * v, mean.1 + w);
                }
            }
            if !self.anchor.real && mean.1 > 0.0 {
                s.uv[1] -= (mean.0 / mean.1).clamp(-60.0, 60.0);
            }
            den += n * 1e3;
            // Positive roll raises the right side of the view (image +x points up).
            let d = (num / den).atan().to_degrees();
            s.roll = (s.roll + d).clamp(
                o0.roll - GATE_SIGMA * sg.roll_deg,
                o0.roll + GATE_SIGMA * sg.roll_deg,
            );
        }
        best
    }

    /// Prior residuals shared by the solves and the joint cost: yaw, pitch, roll.
    fn orientation_prior(&self, o: &Orientation) -> [f64; 3] {
        orientation_prior(self.cx.input, o)
    }

    /// LM at one blur level.
    fn solve(&self, s: State, sigma_deg: f64) -> State {
        let f = self.obs.f;
        let sigma_px = sigma_deg.to_radians() * f;
        let xs: Vec<f64> = self.obs.px.iter().map(|p| p[0]).collect();
        let blur = Blur::new(&xs, sigma_px);
        let (sky_sigma, sky_weight) = self.sky;
        let c = sigma_px.max(sky_sigma) / sky_sigma;
        let miss = cauchy(SCORE_CAP_PX / sky_sigma, c);
        let (i, opts) = (self.cx.input, self.cx.opts);
        let n_out = xs.len() + 3 + 2 + 4;
        let unpack = |x: &DVector<f64>| State {
            uv: [x[0], x[1]],
            roll: x[2],
            en: [x[3], x[4]],
            l: x[5].clamp(-5.0, 9.5),
        };
        let residuals = |x: &DVector<f64>| -> DVector<f64> {
            let s = unpack(x);
            let g = self.ground(s.en);
            let z = g + agl_of(s.l);
            let Some(o) = self.orientation(&s, z) else {
                return DVector::from_element(n_out, 100.0);
            };
            let (e, rows, sg) = self.misfits(&o, s.en, z, blur.is_some());
            let (eb, rb, scale) = match &blur {
                Some(b) => (blurred(b, &e), blurred(b, &rows), Some(&b.scale)),
                None => (e, rows, None),
            };
            let sl = slopes(&xs, &rb);
            let mut r: Vec<f64> = (0..eb.len())
                .map(|k| {
                    let w = sky_weight * scale.map_or(1.0, |v| v[k]);
                    if eb[k].is_finite() {
                        let sk = geo_util::hypot(sky_sigma, sg[k]);
                        w * cauchy(eb[k] / (1.0 + sl[k] * sl[k]).sqrt() / sk, c)
                    } else {
                        w * miss
                    }
                })
                .collect();
            r.extend(self.orientation_prior(&o));
            if self.anchor.real {
                let d = self.to_anchor(s.en, z).norm();
                let (su, sv) = point_sigma(opts, f, d);
                r.extend([cauchy(s.uv[0] / su, 3.0), cauchy(s.uv[1] / sv, 3.0)]);
            } else {
                r.extend([s.uv[0] / 1e4, s.uv[1] / 1e4]);
            }
            let dn = (s.en[0] - self.prior_en.x).hypot(s.en[1] - self.prior_en.y);
            let out = (s.en[0].hypot(s.en[1]) - self.trust_m).max(0.0);
            let h = match opts.height {
                HeightMode::Unknown => (s.l - 50f64.ln()) / 5.0,
                HeightMode::Ground => (agl_of(s.l) - opts.eye_height_m) / opts.ground_sigma_m,
                HeightMode::Prior => (z - i.prior.position.alt) / opts.alt_sigma_m,
            };
            r.extend([
                (dn - opts.radius_m).max(0.0) / (0.02 * opts.radius_m),
                out / (0.1 * self.trust_m),
                h,
                (agl_of(s.l) - TOP_AGL_M).max(0.0) / (0.05 * TOP_AGL_M),
            ]);
            DVector::from_vec(r)
        };
        let x0 = DVector::from_vec(vec![s.uv[0], s.uv[1], s.roll, s.en[0], s.en[1], s.l]);
        let out = lm::minimize(
            residuals,
            x0,
            &[0.02, 0.02, 1e-3, 0.05, 0.05, 1e-3],
            &LmOptions { max_iters: 20, rel_tol: 1e-5, forward: true, ..LmOptions::default() },
        );
        unpack(&out.x)
    }

    /// A solved state as a candidate, with the (approximate) joint cost on this panorama.
    fn cand(&self, s: State) -> Option<Cand> {
        let agl = agl_of(s.l);
        let z = self.ground(s.en) + agl;
        let o = self.orientation(&s, z)?;
        let (r, sg) = self.normal(&o, s.en, z);
        let q = self.hp.frame.enu_to_geodetic(&Vector3::new(s.en[0], s.en[1], 0.0));
        let pos = LonLatAlt::new(q.lon, q.lat, z);
        let mut j = joint(self.cx, &pos, agl, &o, &r, &sg, 1.5, 0.5);
        if self.cx.opts.rank_only {
            j.point = 0.0;
            j.sight = 0.0;
        }
        Some(Cand { st: s, anchor: self.anchor, pos, o, agl, cost: j.total() })
    }
}

/// Pixel σ (horizontal, vertical) of a control point at distance `d`: click, DEM and map error.
fn point_sigma(opts: &Ctrl1Options, f: f64, d: f64) -> (f64, f64) {
    let px = |m: f64| opts.click_px.hypot(m * f / d.max(10.0));
    (px(opts.map_sigma_m), px(opts.dem_sigma_m.hypot(0.5 * opts.map_sigma_m)))
}

fn orientation_prior(i: &Ctrl1Input<'_>, o: &Orientation) -> [f64; 3] {
    let p = i.prior.orientation;
    let sy = i.sigma.yaw_deg.max(i.solve.yaw_search_deg.min(180.0));
    [
        wrap(o.yaw - p.yaw) / sy,
        (o.pitch - p.pitch) / i.sigma.pitch_deg,
        (o.roll - p.roll) / i.sigma.roll_deg,
    ]
}

/// How far (px) terrain between the eye and `world` rises above the point, after lowering
/// it by `tol_m` and ignoring the last 3% (≥ 30 m) of the way: 0 = in sight.
pub fn occlusion_px(terrain: &Terrain, cam: &Camera, world: LonLatAlt, tol_m: f64) -> f64 {
    let v = cam.apparent_enu(world);
    let d = v.x.hypot(v.y);
    let sphere = LocalSphere::new(cam.position, cam.refraction_k);
    let track = Track::new(terrain, &sphere, v.x.atan2(v.y));
    let mut s = terrain.sampler();
    let end = d - (0.03 * d).max(30.0);
    let t_point = v.z / d;
    let mut worst = 0f64;
    let mut x = 5.0;
    while x < end {
        if let Some(h) = track.elevation(&mut s, x) {
            let t = track.tan_elevation_from(track.arc(x), h - tol_m, cam.position.alt);
            worst = worst.max(t.atan() - t_point.atan());
        }
        x += (0.01 * x).max(5.0);
    }
    worst * cam.intrinsics.fy
}

/// The joint cost of a camera from its skyline residuals `r` (normal, px) and their DEM
/// σ `sg`, with skyline noise `sigma` (px) and effective-sample factor `neff`.
#[allow(clippy::too_many_arguments)]
fn joint(
    cx: &Ctx<'_>,
    pos: &LonLatAlt,
    agl: f64,
    o: &Orientation,
    r: &[f64],
    sg: &[f64],
    sigma: f64,
    neff: f64,
) -> JointCost {
    let (i, opts) = (cx.input, cx.opts);
    let skyline = neff
        * r.iter()
            .zip(sg)
            .map(|(r, s)| {
                // Normalised by the DEM-widened σ, with the Gaussian term's log σ ratio.
                let w = geo_util::hypot(sigma, *s);
                deviance(*r, w) + 2.0 * (w / sigma).ln()
            })
            .sum::<f64>();
    let orientation = orientation_prior(i, o).iter().map(|v| v * v).sum();
    let height = match opts.height {
        HeightMode::Unknown => 0.0,
        HeightMode::Ground => ((agl - opts.eye_height_m) / opts.ground_sigma_m).powi(2),
        HeightMode::Prior => ((pos.alt - i.prior.position.alt) / opts.alt_sigma_m).powi(2),
    };
    let mut j = JointCost { skyline, orientation, height, ..JointCost::default() };
    if let Some(c) = &i.point {
        let cam = i.prior.with_pose(*pos, *o);
        match cam.project(c.world) {
            Some(p) => {
                let (dx, dy) = (p[0] - c.px[0], p[1] - c.px[1]);
                let d = cam.apparent_enu(c.world).norm();
                let (su, sv) = point_sigma(opts, i.prior.intrinsics.fy, d);
                j.point_px = dx.hypot(dy);
                let q = (dx / su).powi(2) + (dy / sv).powi(2);
                // Student-t in two dimensions: quadratic for small errors, capped growth.
                j.point = 6.0 * (q / 4.0).ln_1p();
                let occ = occlusion_px(i.terrain, &cam, c.world, opts.dem_sigma_m + 2.0);
                j.sight = (occ / (2.0 * opts.click_px)).powi(2).min(25.0);
            }
            None => {
                j.point = 100.0;
                j.point_px = f64::INFINITY;
            }
        }
    }
    j
}

/// An exactly rendered candidate: residuals against a full-resolution skyline render.
struct Exact {
    cam: Camera,
    agl: f64,
    r: Vec<f64>,
    sg: Vec<f64>,
}

/// Runs the search.
pub fn search_ctrl1(input: &Ctrl1Input<'_>, opts: &Ctrl1Options) -> Result<Ctrl1Result, MonoplotError> {
    let p = input.prior.position;
    input.terrain.elevation(p.lon, p.lat).ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let prior_frame = EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0));
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let obs_seed = Observed::new(input.prior, input.skyline, SEED_POINTS);
    let cx = Ctx { input, opts, obs: &obs, prior_frame };
    let o0 = input.prior.orientation;
    let mut renders = 0usize;
    let mut nodes = 0usize;
    let real = input.point.filter(|_| !opts.rank_only).map(|c| Anchor { px: c.px, world: c.world, real: true });

    let site_hp = |q: LonLatAlt, top: f64, stack: Option<Vec<f64>>, coarse: f64, o: &Orientation, margin: f64| {
        let ground = input.terrain.elevation(q.lon, q.lat)?;
        let origin = LonLatAlt::new(q.lon, q.lat, ground + top);
        let cam = input.prior.with_pose(origin, *o);
        let search = margin + 3.0;
        let base = HorizonOptions {
            bins: (input.horizon.bins as f64 / coarse).ceil() as usize,
            rel_step: input.horizon.rel_step * coarse,
            sector: (search < 180.0).then(|| horizon::camera_sector(&cam, search.to_radians())).flatten(),
            ..*input.horizon
        };
        let hp = match stack {
            Some(a) => HeightPanorama::render_fast(input.terrain, q.lon, q.lat, ground, &a, input.prior.refraction_k, &base),
            None => HeightPanorama::render(input.terrain, origin, input.prior.refraction_k, &base.reach_for_height(top)),
        };
        (!hp.is_empty()).then_some(hp)
    };
    // The virtual anchor pixel without a point: the middle skyline column.
    let mid = obs_seed.px.len() / 2;

    // 1. Seeds.
    let spacing = if opts.sites > 1 {
        opts.radius_m * (std::f64::consts::PI / (opts.sites - 1) as f64).sqrt()
    } else {
        opts.radius_m
    };
    let xs: Vec<f64> = obs_seed.px.iter().map(|p| p[0]).collect();
    let blur = Blur::new(&xs, SEED_BLUR_DEG.to_radians() * obs_seed.f).expect("positive blur");
    let mut hps: Vec<HeightPanorama> = Vec::new();
    let mut seeds: Vec<(usize, State, Anchor, f64)> = Vec::new();
    for en in sites(opts.sites, opts.radius_m) {
        let q = cx.prior_frame.enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
        let Some(hp) = site_hp(q, TOP_AGL_M, None, SITE_COARSE, &o0, input.solve.yaw_search_deg) else {
            continue;
        };
        renders += 1;
        let si = hps.len();
        let mut local: Vec<(State, Anchor, f64)> = Vec::new();
        {
            let sub = opts.sub.max(1);
            let step = spacing / sub as f64;
            for a in 0..sub {
                for b in 0..sub {
                    let c = (sub as f64 - 1.0) / 2.0;
                    let sen = [(a as f64 - c) * step, (b as f64 - c) * step];
                    let probe = Anchor { px: [0.0; 2], world: p, real: false };
                    let g = Lv::new(&cx, &hp, &obs_seed, probe, spacing).ground(sen);
                    let heights: Vec<f64> = match opts.height {
                        HeightMode::Unknown => HEIGHTS_M.to_vec(),
                        HeightMode::Ground => vec![opts.eye_height_m],
                        HeightMode::Prior => vec![(p.alt - g).max(MIN_AGL_M + 0.1)],
                    };
                    for &h in &heights {
                        let st = State { uv: [0.0; 2], roll: o0.roll, en: sen, l: l_of(h) };
                        let z = g + h;
                        let mut push = |anchor: Anchor, local: &mut Vec<(State, Anchor, f64)>| {
                            nodes += 1;
                            let lv = Lv::new(&cx, &hp, &obs_seed, anchor, spacing);
                            if let Some((s, c)) = lv.seed(st, z, &blur, &xs) {
                                local.push((s, anchor, c));
                            }
                        };
                        if let Some(a) = real {
                            push(a, &mut local);
                            continue;
                        }
                        // Yaw grid: the middle skyline pixel on each azimuth's skyline.
                        let bm = obs_seed.bearings_med[mid];
                        let off = bm.x.atan2(bm.z).to_degrees();
                        let m = (input.solve.yaw_search_deg / opts.yaw_step_deg).floor() as i32;
                        for k in -m..=m {
                            let az = (o0.yaw + off + k as f64 * opts.yaw_step_deg).to_radians();
                            let Some((el, d)) = hp.sky(az, z, sen) else { continue };
                            let mut w = az_el_to_enu(az, el) * (d / el.cos());
                            let r = azimuth_radius(hp.origin.lat.to_radians(), az);
                            w.z -= refraction_lift(d, r, input.prior.refraction_k);
                            let world = hp.frame.enu_to_geodetic(&Vector3::new(sen[0] + w.x, sen[1] + w.y, z + w.z));
                            let (x, y) = (bm.x / bm.z, bm.y / bm.z);
                            push(Anchor { px: input.prior.intrinsics.to_pixel(x, y), world, real: false }, &mut local);
                        }
                    }
                }
            }
        }
        local.sort_by(|a, b| a.2.total_cmp(&b.2));
        let mut kept: Vec<(State, Anchor, f64)> = Vec::new();
        for s in local {
            if kept.len() == opts.keep_per_site {
                break;
            }
            let dup = kept.iter().any(|k| {
                (k.0.l - s.0.l).abs() < 0.3
                    && (k.0.en[0] - s.0.en[0]).hypot(k.0.en[1] - s.0.en[1]) < 1.0
                    && (k.1.real || (k.1.world.lon - s.1.world.lon).abs() < 1e-9)
            });
            if !dup {
                kept.push(s);
            }
        }
        seeds.extend(kept.into_iter().map(|(s, a, c)| (si, s, a, c)));
        hps.push(hp);
    }
    seeds.sort_by(|a, b| a.3.total_cmp(&b.3));
    let n_seeds = seeds.len();
    seeds.truncate(opts.solves);

    // 2. Solve on the site panoramas.
    let mut cands: Vec<Cand> = Vec::new();
    for (si, s, a, _) in seeds {
        let lv = Lv::new(&cx, &hps[si], &obs, a, spacing);
        let mut s = s;
        for sd in [1.0, 0.25, 0.0] {
            s = lv.solve(s, sd);
        }
        cands.extend(lv.cand(s));
    }
    drop(hps);
    let pick = |mut v: Vec<Cand>, n: usize, sep: f64| -> Vec<Cand> {
        v.sort_by(|a, b| a.cost.total_cmp(&b.cost));
        let mut out: Vec<Cand> = Vec::new();
        for c in v {
            if out.len() == n {
                break;
            }
            if out.iter().all(|k| !near(&k.pos, &c.pos, sep) || wrap(k.o.yaw - c.o.yaw).abs() > 2.0) {
                out.push(c);
            }
        }
        out
    };
    let mut picked = pick(cands, opts.coarse, 0.1 * spacing.min(400.0));
    for c in &opts.starts {
        let g = input.terrain.elevation(c.position.lon, c.position.lat).unwrap_or(c.position.alt);
        let agl = (c.position.alt - g).max(MIN_AGL_M + 0.1);
        let anchor = real.unwrap_or_else(|| virtual_anchor(c, obs.px[obs.px.len() / 2]));
        picked.push(Cand {
            st: State { uv: [0.0; 2], roll: c.orientation.roll, en: [0.0; 2], l: l_of(agl) },
            anchor,
            pos: c.position,
            o: c.orientation,
            agl,
            cost: 0.0,
        });
    }

    // 3. Polish.
    let polish = |c: Cand, coarse: f64, levels: &[f64], rounds: usize, renders: &mut usize| -> Option<Cand> {
        let mut best: Option<Cand> = None;
        let mut c = c;
        for round in 0..rounds {
            let top = (1.5 * c.agl).max(c.agl + 150.0);
            let hp = site_hp(c.pos, top, Some(polish_stack(c.agl, top, 8)), coarse, &c.o, 10.0)?;
            *renders += 1;
            let lv = Lv::new(&cx, &hp, &obs, c.anchor, 300.0);
            let mut s = State { en: [0.0; 2], l: l_of(c.agl), ..c.st };
            // The score of the pose as it arrived, on this render.
            if let Some(k) = lv.cand(s) {
                if best.as_ref().is_none_or(|b| k.cost < b.cost) {
                    best = Some(k);
                }
            }
            for &sd in levels {
                s = lv.solve(s, sd);
            }
            let n = lv.cand(s)?;
            let moved = s.en[0].hypot(s.en[1]);
            c = n;
            if best.as_ref().is_none_or(|b| c.cost < b.cost) {
                best = Some(c.clone());
            }
            if opts.reweight && coarse == 1.0 && (moved < 5.0 || round + 1 == rounds) {
                // Not compared with the earlier pose by the (approximate) cost: the same
                // basin, better weighted.
                let (r, _) = lv.normal(&c.o, c.st.en, lv.ground(c.st.en) + c.agl);
                let sigma = residual_sigma(&r).max(FLOOR_SIGMA_PX);
                let lw = Lv { sky: (sigma, neff_factor(&r, sigma).sqrt()), ..lv };
                if let Some(n) = lw.cand(lw.solve(c.st, 0.0)) {
                    return Some(n);
                }
            }
            if moved < 5.0 {
                break;
            }
        }
        best
    };
    let mut mids: Vec<Cand> = Vec::new();
    for c in picked {
        mids.extend(polish(c, POLISH_COARSE, &[0.5, 0.0], 2, &mut renders));
    }
    let n_full = opts.full + opts.starts.len();
    let mut finals: Vec<Exact> = Vec::new();
    for c in pick(mids, n_full, 30.0) {
        let Some(c) = polish(c, 1.0, &[0.0], 2, &mut renders) else { continue };
        renders += 1;
        finals.extend(exact(&cx, &c, opts));
    }
    if finals.is_empty() {
        return Err(MonoplotError::NoTerrain(p.lon, p.lat));
    }

    Ok(Ctrl1Result { places: rank(&cx, finals), renders, nodes, seeds: n_seeds })
}

fn virtual_anchor(c: &Camera, px: [f64; 2]) -> Anchor {
    let v = c.pixel_to_enu_dir(px) * 20_000.0;
    Anchor { px, world: c.frame().enu_to_geodetic(&v), real: false }
}

/// 4. One skyline noise level for all (the best candidate's), then the joint cost.
fn rank(cx: &Ctx<'_>, finals: Vec<Exact>) -> Vec<Place> {
    let opts = cx.opts;
    let score = |e: &Exact| {
        e.r.iter()
            .map(|v| if v.is_finite() { v.abs().min(SCORE_CAP_PX) } else { SCORE_CAP_PX })
            .sum::<f64>()
            / e.r.len().max(1) as f64
    };
    let first = finals
        .iter()
        .min_by(|a, b| score(a).total_cmp(&score(b)))
        .expect("at least one candidate");
    let sigma = residual_sigma(&first.r).max(FLOOR_SIGMA_PX);
    let neff = neff_factor(&first.r, sigma);
    let mut places: Vec<Place> = finals
        .iter()
        .map(|e| Place {
            camera: e.cam.clone(),
            agl_m: e.agl,
            cost: joint(cx, &e.cam.position, e.agl, &e.cam.orientation, &e.r, &e.sg, sigma, neff),
            delta: 0.0,
            weight: 0.0,
            score_px: score(e),
        })
        .collect();
    places.sort_by(|a, b| a.cost.total().total_cmp(&b.cost.total()));
    let mut out: Vec<Place> = Vec::new();
    for q in places {
        if out.len() < opts.max_places
            && out.iter().all(|k| !near(&k.camera.position, &q.camera.position, opts.merge_m))
        {
            out.push(q);
        }
    }
    let best = out[0].cost.total();
    let mut sum = 0.0;
    for q in &mut out {
        q.delta = q.cost.total() - best;
        q.weight = (-0.5 * q.delta).exp();
        sum += q.weight;
    }
    out.iter_mut().for_each(|q| q.weight /= sum);
    out
}

fn near(a: &LonLatAlt, b: &LonLatAlt, sep: f64) -> bool {
    let v = EnuFrame::new(*a).geodetic_to_enu(*b);
    v.x.hypot(v.y) < sep && v.z.abs() < sep
}

/// Residuals of a camera against an exact full-resolution skyline render.
fn exact(cx: &Ctx<'_>, c: &Cand, _opts: &Ctrl1Options) -> Option<Exact> {
    let cam = cx.input.prior.with_pose(c.pos, Orientation::new(c.o.yaw.rem_euclid(360.0), c.o.pitch, c.o.roll));
    exact_camera(cx, cam, c.agl)
}

fn exact_camera(cx: &Ctx<'_>, cam: Camera, agl: f64) -> Option<Exact> {
    let i = cx.input;
    let h = HorizonOptions {
        sector: horizon::camera_sector(&cam, 8f64.to_radians()),
        ..i.horizon.reach_for_height(agl)
    };
    let pano = crate::skyline_fast::render_skyline(i.terrain, cam.position, i.prior.refraction_k, &h);
    let hp = HeightPanorama::from_skylines(std::slice::from_ref(&pano));
    let lv = Lv::new(cx, &hp, cx.obs, virtual_anchor(&cam, [0.0; 2]), 1.0);
    let (r, sg) = lv.normal(&cam.orientation, [0.0; 2], cam.position.alt);
    Some(Exact { cam, agl, r, sg })
}

/// Polishes each of `cams` to its local optimum of the joint cost and ranks them against
/// each other (same σ, same resolution), in input order: an audit of estimate against truth.
pub fn compare_joint(input: &Ctrl1Input<'_>, opts: &Ctrl1Options, cams: &[Camera]) -> Vec<Option<Place>> {
    let one: Vec<Option<Place>> = cams
        .iter()
        .map(|c| {
            let o = Ctrl1Options { sites: 0, solves: 0, starts: vec![c.clone()], max_places: 1, ..opts.clone() };
            search_ctrl1(input, &o).ok()?.places.into_iter().next()
        })
        .collect();
    // Re-rank with one noise level.
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let p = input.prior.position;
    let cx = Ctx { input, opts, obs: &obs, prior_frame: EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0)) };
    let ex: Vec<Option<Exact>> = one
        .iter()
        .map(|q| q.as_ref().and_then(|q| exact_camera(&cx, q.camera.clone(), q.agl_m)))
        .collect();
    let Some(first) = ex.iter().flatten().min_by(|a, b| residual_sigma(&a.r).total_cmp(&residual_sigma(&b.r))) else {
        return one;
    };
    let sigma = residual_sigma(&first.r).max(FLOOR_SIGMA_PX);
    let neff = neff_factor(&first.r, sigma);
    one.into_iter()
        .zip(&ex)
        .map(|(q, e)| {
            let (mut q, e) = (q?, e.as_ref()?);
            q.cost = joint(&cx, &e.cam.position, e.agl, &e.cam.orientation, &e.r, &e.sg, sigma, neff);
            Some(q)
        })
        .collect()
}

/// Polishes `cam` with [`polish_surrogate`] and keeps the result only if its exact joint cost
/// is lower than `cam`'s (one noise level for both); the better of the two.
pub fn refine_surrogate(input: &Ctrl1Input<'_>, opts: &Ctrl1Options, cam: &Camera) -> Option<Place> {
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let p = input.prior.position;
    let cx = Ctx { input, opts, obs: &obs, prior_frame: EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0)) };
    let agl = |c: &Camera| Some(c.position.alt - input.terrain.elevation(c.position.lon, c.position.lat)?);
    let mut finals = vec![exact_camera(&cx, cam.clone(), agl(cam)?)?];
    if let Some(q) = polish_surrogate(input, opts, cam, 20.0, 6) {
        finals.extend(exact_camera(&cx, q.camera, q.agl_m));
    }
    rank(&cx, finals).into_iter().next()
}

/// How [`polish_exact`] weighs the data.
#[derive(Debug, Clone, Copy)]
pub struct ExactOptions {
    /// Skyline σ (px); `None` measures it (and the autocorrelation) at the starting pose.
    pub sky_sigma: Option<f64>,
    /// Effective-sample factor that goes with a given `sky_sigma`.
    pub neff: f64,
    pub max_iters: usize,
    /// Keep the position; solve the rotation only (for profiles of the cost).
    pub fixed_position: bool,
    /// Rounds of re-measuring σ (with `sky_sigma: None`).
    pub rounds: usize,
}

/// A pose polished by [`polish_exact`].
#[derive(Debug, Clone)]
pub struct Polished {
    pub camera: Camera,
    pub agl_m: f64,
    /// Cost (Σ r²) of the starting and the final pose, with the final round's weights.
    pub start_cost: f64,
    pub cost: f64,
    /// Gauss-Newton covariance of (east, north, up) in m², all other unknowns marginalised.
    pub cov: nalgebra::Matrix3<f64>,
    pub sigma_px: f64,
    pub neff: f64,
    pub converged: bool,
}

/// Minimises the joint cost from `cam` with the skyline re-rendered at full resolution at
/// every position tried: no height stack and no parallax approximation, so the only
/// discretisation left is the renderer's own. The rotation stays slaved to the point.
pub fn polish_exact(input: &Ctrl1Input<'_>, opts: &Ctrl1Options, cam: &Camera, po: &ExactOptions) -> Option<Polished> {
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let p = input.prior.position;
    let cx = Ctx { input, opts, obs: &obs, prior_frame: EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0)) };
    let mut cam = cam.clone();
    let anchor = match input.point {
        Some(c) => Anchor { px: c.px, world: c.world, real: true },
        None => virtual_anchor(&cam, obs.px[obs.px.len() / 2]),
    };
    let (mut sigma, mut neff) = match po.sky_sigma {
        Some(s) => (s, po.neff),
        None => (0.0, 1.0),
    };
    let mut out: Option<Polished> = None;
    for _ in 0..po.rounds.max(1) {
        let agl0 = cam.position.alt - input.terrain.elevation(cam.position.lon, cam.position.lat)?;
        if po.sky_sigma.is_none() {
            let e = exact_camera(&cx, cam.clone(), agl0.max(0.0))?;
            sigma = residual_sigma(&e.r).max(FLOOR_SIGMA_PX);
            neff = neff_factor(&e.r, sigma);
        }
        let first = polish_round(&cx, &anchor, &cam, agl0, sigma, neff, po)?;
        cam = first.camera.clone();
        out = Some(match out {
            Some(o) => Polished { start_cost: o.start_cost, ..first },
            None => first,
        });
        if po.sky_sigma.is_some() {
            break;
        }
    }
    out
}

fn polish_round(
    cx: &Ctx<'_>,
    anchor: &Anchor,
    cam: &Camera,
    agl0: f64,
    sigma: f64,
    neff: f64,
    po: &ExactOptions,
) -> Option<Polished> {
    let (i, opts, obs) = (cx.input, cx.opts, cx.obs);
    let frame = EnuFrame::new(LonLatAlt::new(cam.position.lon, cam.position.lat, 0.0));
    let geo = |en: [f64; 2]| frame.enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
    let sector = horizon::camera_sector(cam, 10f64.to_radians());
    type Key = [u64; 3];
    let cache: std::cell::RefCell<Vec<(Key, std::rc::Rc<HeightPanorama>)>> = Default::default();
    let render = |q: LonLatAlt, agl: f64| {
        let key = [q.lon.to_bits(), q.lat.to_bits(), q.alt.to_bits()];
        if let Some((_, h)) = cache.borrow().iter().find(|(k, _)| *k == key) {
            return h.clone();
        }
        let h = HorizonOptions { sector, ..i.horizon.reach_for_height(agl) };
        let pano = crate::skyline_fast::render_skyline(i.terrain, q, i.prior.refraction_k, &h);
        let hp = std::rc::Rc::new(HeightPanorama::from_skylines(std::slice::from_ref(&pano)));
        let mut c = cache.borrow_mut();
        if c.len() > 12 {
            c.remove(0);
        }
        c.push((key, hp.clone()));
        hp
    };
    let xs: Vec<f64> = obs.px.iter().map(|p| p[0]).collect();
    let n_out = xs.len() + 3 + 2 + 3;
    // Student-t as in the joint cost: √((ν+1) ln(1 + r²/(ν σ²))).
    let nu = crate::combo::STUDENT_NU;
    let gain = (neff * (nu + 1.0) / nu).sqrt();
    let t = |r: f64| gain * cauchy(r, nu.sqrt());
    let pose = |x: &DVector<f64>| -> Option<(LonLatAlt, f64, Orientation)> {
        let mut q = geo([x[3], x[4]]);
        let g = i.terrain.elevation(q.lon, q.lat)?;
        let agl = (x[5] - g).max(MIN_AGL_M);
        q.alt = g + agl;
        let mut w = EnuFrame::new(LonLatAlt::new(q.lon, q.lat, 0.0)).geodetic_to_enu(anchor.world);
        w.z -= q.alt;
        let d = w.x.hypot(w.y);
        w.z += refraction_lift(d, azimuth_radius(q.lat.to_radians(), w.x.atan2(w.y)), i.prior.refraction_k);
        let (bx, by) = i.prior.intrinsics.from_pixel([anchor.px[0] + x[0], anchor.px[1] + x[1]]);
        let b = Vector3::new(bx, by, 1.0).normalize();
        Some((q, agl, slaved(&b, &w.normalize(), x[2])?))
    };
    let residuals = |x: &DVector<f64>| -> DVector<f64> {
        let mut y = x.clone();
        if po.fixed_position {
            y[3] = 0.0;
            y[4] = 0.0;
            y[5] = cam.position.alt;
        }
        let x = &y;
        let Some((q, agl, o)) = pose(x) else { return DVector::from_element(n_out, 100.0) };
        let hp = render(q, agl);
        let lv = Lv::new(cx, &hp, obs, *anchor, 1.0);
        let (r, sg) = lv.normal(&o, [0.0; 2], q.alt);
        let mut v: Vec<f64> = r
            .iter()
            .zip(&sg)
            .map(|(r, s)| t(if r.is_finite() { r / sigma.hypot(*s) } else { SCORE_CAP_PX / sigma }))
            .collect();
        v.extend(orientation_prior(i, &o));
        if anchor.real {
            let d = lv.to_anchor([0.0; 2], q.alt).norm();
            let (su, sv) = point_sigma(opts, obs.f, d);
            v.extend([cauchy(x[0] / su, 3.0), cauchy(x[1] / sv, 3.0)]);
        } else {
            v.extend([x[0] / 1e4, x[1] / 1e4]);
        }
        let dn = lv.prior_en.x.hypot(lv.prior_en.y);
        let h = match opts.height {
            HeightMode::Unknown => 0.0,
            HeightMode::Ground => (agl - opts.eye_height_m) / opts.ground_sigma_m,
            HeightMode::Prior => (q.alt - i.prior.position.alt) / opts.alt_sigma_m,
        };
        let under = (q.alt - x[5]).max(0.0);
        v.extend([(dn - opts.radius_m).max(0.0) / (0.02 * opts.radius_m), h, under]);
        DVector::from_vec(v)
    };
    let uv0 = match i.point {
        Some(c) => cam.project(c.world).map_or([0.0; 2], |p| [p[0] - c.px[0], p[1] - c.px[1]]),
        None => [0.0; 2],
    };
    let x0 = DVector::from_vec(vec![uv0[0], uv0[1], cam.orientation.roll, 0.0, 0.0, cam.position.alt]);
    let start_cost = residuals(&x0).norm_squared();
    // Finite-difference steps well above the render's sampling noise.
    let step = (0.01 * agl0).clamp(1.0, 10.0);
    let out = lm::minimize(
        residuals,
        x0,
        &[0.05, 0.05, 2e-3, step, step, 0.5 * step],
        &LmOptions { max_iters: po.max_iters, rel_tol: 1e-5, ..LmOptions::default() },
    );
    let (q, agl, o) = pose(&out.x)?;
    let mut a = out.jacobian.transpose() * &out.jacobian;
    for k in 0..6 {
        a[(k, k)] += 1e-12;
    }
    let c = a.try_inverse()?;
    Some(Polished {
        camera: i.prior.with_pose(q, Orientation::new(o.yaw.rem_euclid(360.0), o.pitch, o.roll)),
        agl_m: agl,
        start_cost,
        cost: 2.0 * out.cost,
        cov: c.fixed_view::<3, 3>(3, 3).into_owned(),
        sigma_px: sigma,
        neff,
        converged: out.converged,
    })
}

/// Quadratic design row of the surrogate in scaled (east, north, up).
fn quad(u: [f64; 3]) -> [f64; 10] {
    let [a, b, c] = u;
    [1.0, a, b, c, a * a, b * b, c * c, a * b, a * c, b * c]
}

/// Polishes on a smooth surrogate of the skyline instead of on renders: the skyline of every
/// azimuth bin as a quadratic in (east, north, up), least-squares fitted to 15 full renders
/// around the pose (a central composite design of half-width `radius_m`), recentred where
/// the solve ends. It was built to average out sampling noise that moves with the position,
/// but the profiled exact cost was smooth on synth-air: why it helps is untested.
pub fn polish_surrogate(
    input: &Ctrl1Input<'_>,
    opts: &Ctrl1Options,
    cam: &Camera,
    radius_m: f64,
    rounds: usize,
) -> Option<Polished> {
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let p = input.prior.position;
    let cx = Ctx { input, opts, obs: &obs, prior_frame: EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0)) };
    let mut cam = cam.clone();
    let mut radius = radius_m;
    let mut out = None;
    for _ in 0..rounds {
        let (q, moved) = surrogate_round(&cx, &cam, radius)?;
        cam = q.camera.clone();
        out = Some(q);
        if moved < 0.3 * radius {
            if radius <= 0.3 * radius_m {
                break;
            }
            radius *= 0.5;
        }
    }
    out
}

fn surrogate_round(cx: &Ctx<'_>, cam: &Camera, radius: f64) -> Option<(Polished, f64)> {
    let (i, opts, obs) = (cx.input, cx.opts, cx.obs);
    let c0 = cam.position;
    let frame = EnuFrame::new(LonLatAlt::new(c0.lon, c0.lat, 0.0));
    let at = |u: [f64; 3]| {
        let mut q = frame.enu_to_geodetic(&Vector3::new(u[0], u[1], 0.0));
        q.alt = c0.alt + u[2];
        q
    };
    let ground = |q: &LonLatAlt| i.terrain.elevation(q.lon, q.lat);
    let agl0 = (c0.alt - ground(&c0)?).max(MIN_AGL_M);
    // Low cameras: a narrower height span, so that most of the design is above the ground.
    let rz = (0.5 * radius).min((0.7 * agl0).max(1.5));
    let sector = horizon::camera_sector(cam, 10f64.to_radians());
    let h = HorizonOptions { sector, ..i.horizon.reach_for_height(agl0 + rz) };
    let bins = h.bins;
    let mut design = vec![[0.0; 3]];
    for k in 0..3 {
        for s in [-1.0, 1.0] {
            let mut u = [0.0; 3];
            u[k] = s;
            design.push(u);
        }
    }
    for k in 0..8 {
        let s = |b: usize| if k >> b & 1 == 1 { 0.7 } else { -0.7 };
        design.push([s(0), s(1), s(2)]);
    }
    // tan(el) and 1/d of every bin for every design point that is above the ground.
    let mut rows: Vec<[f64; 10]> = Vec::new();
    let mut skies: Vec<Vec<Option<(f64, f64)>>> = Vec::new();
    for u in &design {
        let q = at([u[0] * radius, u[1] * radius, u[2] * rz]);
        let Some(g) = ground(&q) else { continue };
        // Below the ground: the eye is lifted to it (and the design row says so).
        let alt = q.alt.max(g + MIN_AGL_M);
        let q = LonLatAlt::new(q.lon, q.lat, alt);
        let pano = crate::skyline_fast::render_skyline(i.terrain, q, i.prior.refraction_k, &h);
        let hp = HeightPanorama::from_skylines(std::slice::from_ref(&pano));
        let sky = (0..bins)
            .map(|b| hp.sky((b as f64) * std::f64::consts::TAU / bins as f64, alt, [0.0; 2]).map(|(el, d)| (el.tan(), 1.0 / d)))
            .collect();
        rows.push(quad([u[0], u[1], (alt - c0.alt) / rz]));
        skies.push(sky);
    }
    let a = nalgebra::DMatrix::from_fn(rows.len(), 10, |r, c| rows[r][c]);
    // A whisker of ridge keeps the fit defined when lifted rows leave it nearly rank-deficient.
    let mut ata = a.transpose() * &a;
    for k in 1..10 {
        ata[(k, k)] += 1e-3;
    }
    let solve = ata.cholesky()?.solve(&a.transpose());
    let first: &Vec<Option<(f64, f64)>> = skies.first()?;
    let coef: Vec<Option<([f64; 10], f64)>> = (0..bins)
        .map(|b| {
            let d0 = first[b]?.1;
            let mut y = DVector::zeros(skies.len());
            for (k, s) in skies.iter().enumerate() {
                y[k] = s[b]?.0;
            }
            let c = &solve * y;
            Some((std::array::from_fn(|k| c[k]), d0))
        })
        .collect();

    let pose = |x: &DVector<f64>| -> Option<(LonLatAlt, f64, Orientation, f64)> {
        let q = at([x[3], x[4], x[5]]);
        let agl = q.alt - ground(&q)?;
        let anchor = match i.point {
            Some(c) => Anchor { px: c.px, world: c.world, real: true },
            None => virtual_anchor(cam, obs.px[obs.px.len() / 2]),
        };
        let mut w = EnuFrame::new(LonLatAlt::new(q.lon, q.lat, 0.0)).geodetic_to_enu(anchor.world);
        w.z -= q.alt;
        let d = w.x.hypot(w.y);
        w.z += refraction_lift(d, azimuth_radius(q.lat.to_radians(), w.x.atan2(w.y)), i.prior.refraction_k);
        let (bx, by) = i.prior.intrinsics.from_pixel([anchor.px[0] + x[0], anchor.px[1] + x[1]]);
        let b = Vector3::new(bx, by, 1.0).normalize();
        Some((q, agl, slaved(&b, &w.normalize(), x[2])?, w.norm()))
    };
    let xs: Vec<f64> = obs.px.iter().map(|p| p[0]).collect();
    // Normal residuals (px) and their DEM σ on the surrogate.
    let normal = |o: &Orientation, u: [f64; 3]| -> (Vec<f64>, Vec<f64>) {
        let r = o.enu_from_cam();
        let z = quad([u[0] / radius, u[1] / radius, u[2] / rz]);
        let bin = |b: usize| {
            coef[b % bins].as_ref().map(|(c, d)| (c.iter().zip(&z).map(|(a, b)| a * b).sum::<f64>(), *d))
        };
        let (mut e, mut rows, mut sg) = (Vec::new(), Vec::new(), Vec::new());
        for (b, p) in obs.bearings.iter().zip(&obs.px) {
            let (az, el) = az_el(&(r * b));
            let f = az.rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU * bins as f64;
            let t = f - f.floor();
            let k = f.floor() as usize;
            let s = match (bin(k), bin(k + 1)) {
                (Some(a), Some(b)) => Some((a.0 * (1.0 - t) + b.0 * t, a.1 * (1.0 - t) + b.1 * t)),
                (Some(a), None) | (None, Some(a)) => Some(a),
                _ => None,
            };
            let v = s.map_or(f64::NAN, |s| (el - s.0.atan()) * obs.f);
            e.push(v);
            rows.push(p[1] + v);
            sg.push(s.map_or(0.0, |s| opts.dem_sigma_m * obs.f * s.1.min(0.1)));
        }
        let sl = slopes(&xs, &rows);
        (e.iter().zip(&sl).map(|(e, s)| e / (1.0 + s * s).sqrt()).collect(), sg)
    };
    let uv0 = match i.point {
        Some(c) => cam.project(c.world).map_or([0.0; 2], |p| [p[0] - c.px[0], p[1] - c.px[1]]),
        None => [0.0; 2],
    };
    let x0 = DVector::from_vec(vec![uv0[0], uv0[1], cam.orientation.roll, 0.0, 0.0, 0.0]);
    let (_, _, o, _) = pose(&x0)?;
    let r0 = normal(&o, [0.0; 3]).0;
    let sigma = residual_sigma(&r0).max(FLOOR_SIGMA_PX);
    let neff = neff_factor(&r0, sigma);
    let nu = crate::combo::STUDENT_NU;
    let gain = (neff * (nu + 1.0) / nu).sqrt();
    let n_out = xs.len() + 3 + 2 + 5;
    let residuals = |x: &DVector<f64>| -> DVector<f64> {
        let Some((q, agl, o, d)) = pose(x) else { return DVector::from_element(n_out, 100.0) };
        let (r, sg) = normal(&o, [x[3], x[4], x[5]]);
        let mut v: Vec<f64> = r
            .iter()
            .zip(&sg)
            .map(|(r, s)| gain * cauchy(if r.is_finite() { r / sigma.hypot(*s) } else { SCORE_CAP_PX / sigma }, nu.sqrt()))
            .collect();
        v.extend(orientation_prior(i, &o));
        if i.point.is_some() {
            let (su, sv) = point_sigma(opts, obs.f, d);
            v.extend([cauchy(x[0] / su, 3.0), cauchy(x[1] / sv, 3.0)]);
        } else {
            v.extend([x[0] / 1e4, x[1] / 1e4]);
        }
        let pe = EnuFrame::new(LonLatAlt::new(q.lon, q.lat, 0.0)).geodetic_to_enu(LonLatAlt::new(i.prior.position.lon, i.prior.position.lat, 0.0));
        let height = match opts.height {
            HeightMode::Unknown => 0.0,
            HeightMode::Ground => (agl - opts.eye_height_m) / opts.ground_sigma_m,
            HeightMode::Prior => (q.alt - i.prior.position.alt) / opts.alt_sigma_m,
        };
        v.extend([
            (pe.x.hypot(pe.y) - opts.radius_m).max(0.0) / (0.02 * opts.radius_m),
            height,
            (MIN_AGL_M - agl).max(0.0) / 0.3,
            // Inside the design, where the surrogate holds.
            (x[3].hypot(x[4]) - 1.2 * radius).max(0.0) / (0.05 * radius),
            (x[5].abs() - 1.2 * rz).max(0.0) / (0.05 * rz),
        ]);
        DVector::from_vec(v)
    };
    let start_cost = residuals(&x0).norm_squared();
    let out = lm::minimize(
        residuals,
        x0,
        &[0.02, 0.02, 1e-3, 0.02 * radius, 0.02 * radius, 0.02 * rz],
        &LmOptions { max_iters: 40, rel_tol: 1e-7, ..LmOptions::default() },
    );
    let (q, agl, o, _) = pose(&out.x)?;
    let mut a = out.jacobian.transpose() * &out.jacobian;
    for k in 0..6 {
        a[(k, k)] += 1e-12;
    }
    let cov = a.try_inverse()?.fixed_view::<3, 3>(3, 3).into_owned();
    let moved = out.x[3].hypot(out.x[4]).max(out.x[5].abs());
    Some((
        Polished {
            camera: i.prior.with_pose(q, Orientation::new(o.yaw.rem_euclid(360.0), o.pitch, o.roll)),
            agl_m: agl,
            start_cost,
            cost: 2.0 * out.cost,
            cov,
            sigma_px: sigma,
            neff,
            converged: out.converged,
        },
        moved,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use crate::horizon::{skyline_row, Panorama};
    use approx::assert_abs_diff_eq;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};

    #[test]
    fn slaved_rotation_maps_the_bearing_and_keeps_the_roll() {
        for (yaw, pitch, roll) in [(10.0, -12.0, 2.5), (200.0, 5.0, -4.0), (359.0, -40.0, 8.0)] {
            let o = Orientation::new(yaw, pitch, roll);
            let b = Vector3::new(0.3, -0.2, 1.0).normalize();
            let w = o.enu_from_cam() * b;
            let s = slaved(&b, &w, roll).unwrap();
            assert!(wrap(s.yaw - yaw).abs() < 1e-9 && (s.pitch - pitch).abs() < 1e-9);
            // Another roll still maps the bearing exactly.
            let t = slaved(&b, &w, roll + 3.0).unwrap();
            assert_abs_diff_eq!((t.enu_from_cam() * b - w).norm(), 0.0, epsilon = 1e-12);
        }
    }

    fn scene() -> (terrain::Terrain, Camera, Vec<[f64; 2]>, ControlPoint) {
        let t = terrain_from_fn(peaks_fn(500.0, test_range(8.0, 46.0)), 13);
        let alt = t.elevation(8.0, 46.0).unwrap() + 60.0;
        let cam = Camera::new(
            LonLatAlt::new(8.0, 46.0, alt),
            Orientation::new(40.0, -2.0, 1.0),
            Intrinsics::pinhole(887.0, 887.0, 512.0, 342.0),
            1024,
            684,
        );
        let pano = Panorama::render(&t, cam.position, cam.refraction_k, &HorizonOptions::for_camera(&cam));
        let sky = (0..1024)
            .step_by(8)
            .filter_map(|x| Some([x as f64 + 0.5, skyline_row(&cam, &pano, x as f64 + 0.5)?]))
            .collect();
        // A point between the camera and the skyline: the skyline alone cannot give it.
        let world = (4..40)
            .map(|k| {
                let (lon, lat) = cam.sphere().destination(0.75, 100.0 * k as f64);
                LonLatAlt::new(lon, lat, t.elevation(lon, lat).unwrap())
            })
            .find(|w| cam.project(*w).is_some_and(|p| cam.in_frame(p)) && occlusion_px(&t, &cam, *w, 0.0) == 0.0)
            .unwrap();
        let px = cam.project(world).unwrap();
        (t, cam, sky, ControlPoint { px, world })
    }

    fn quick() -> Ctrl1Options {
        Ctrl1Options { sites: 13, sub: 3, solves: 40, coarse: 6, full: 2, ..Ctrl1Options::default() }
    }

    /// `f` on the scene's problem: prior 700 m away at eye height, yaw 15 degrees off.
    fn with_input<T>(
        point: bool,
        f: impl FnOnce(&Ctrl1Input<'_>, &Camera) -> T,
    ) -> T {
        let (t, cam, sky, p) = scene();
        let q = cam.frame().enu_to_geodetic(&Vector3::new(500.0, -500.0, 0.0));
        let prior = cam.with_pose(
            LonLatAlt::new(q.lon, q.lat, t.elevation(q.lon, q.lat).unwrap() + 1.6),
            Orientation::new(55.0, 0.0, 0.0),
        );
        let input = Ctrl1Input {
            terrain: &t,
            prior: &prior,
            sigma: PoseSigma::default(),
            point: point.then_some(p),
            skyline: &sky,
            horizon: &HorizonOptions::default(),
            solve: &SolveOptions::default(),
        };
        f(&input, &cam)
    }

    #[test]
    fn one_point_and_skyline_recover_a_camera_700_m_away() {
        with_input(true, |input, cam| {
            let r = search_ctrl1(input, &quick()).unwrap();
            let b = &r.places[0];
            let d = cam.frame().geodetic_to_enu(b.camera.position);
            assert!(d.x.hypot(d.y) < 30.0, "{d:?}, {:?}", b.cost);
            assert!(b.cost.point_px < 3.0);
            assert!(wrap(b.camera.orientation.yaw - 40.0).abs() < 0.5);
        });
    }

    /// The case the solver does not solve (docs/experiments/ctrl1.md): a point on the far
    /// skyline of a smooth noise-free scene. The joint cost is flat for tens of metres.
    #[test]
    #[ignore = "known failure: 66 m off, a flat joint cost"]
    fn skyline_point_recovers_a_camera_700_m_away() {
        with_input(true, |input, cam| {
            let pano = Panorama::render(input.terrain, cam.position, cam.refraction_k, &HorizonOptions::for_camera(cam));
            let r = pano.skyline().into_iter().find(|r| r.az > 0.7).unwrap();
            let (lon, lat) = cam.sphere().destination(r.az, r.d);
            let world = LonLatAlt::new(lon, lat, input.terrain.elevation(lon, lat).unwrap());
            let point = ControlPoint { px: cam.project(world).unwrap(), world };
            let input = Ctrl1Input { point: Some(point), ..*input };
            let opts = Ctrl1Options { sites: 19, ..Ctrl1Options::default() };
            let b = search_ctrl1(&input, &opts).unwrap().places.remove(0);
            let q = compare_joint(&input, &opts, &[b.camera.clone(), cam.clone()]);
            for q in q.iter().flatten() {
                eprintln!("{:.3} {:?} {:?}", q.cost.total(), q.cost, cam.frame().geodetic_to_enu(q.camera.position));
            }
            eprintln!("point at {:.0} m", r.d);
            let d = cam.frame().geodetic_to_enu(b.camera.position);
            assert!(d.x.hypot(d.y) < 30.0, "{d:?}");
        });
    }

    #[test]
    fn without_a_point_the_search_fits_the_skyline() {
        with_input(false, |input, _| {
            let r = search_ctrl1(input, &quick()).unwrap();
            let b = &r.places[0];
            assert!(b.score_px < 1.0, "{}", b.score_px);
            assert_eq!((b.cost.point, b.cost.sight), (0.0, 0.0));
            assert!(r.places.windows(2).all(|w| w[0].cost.total() <= w[1].cost.total()));
        });
    }

    #[test]
    fn joint_cost_prefers_the_true_place_to_a_distant_fit() {
        with_input(true, |input, cam| {
            let far = cam.frame().enu_to_geodetic(&Vector3::new(1500.0, 900.0, 0.0));
            let g = input.terrain.elevation(far.lon, far.lat).unwrap();
            let far = cam.with_pose(LonLatAlt::new(far.lon, far.lat, g + 60.0), cam.orientation);
            let q = compare_joint(input, &quick(), &[far, cam.clone()]);
            let (a, b) = (q[0].as_ref().unwrap(), q[1].as_ref().unwrap());
            assert!(b.cost.total() + 10.0 < a.cost.total(), "{:?} {:?}", b.cost, a.cost);
        });
    }

    #[test]
    fn map_error_widens_the_point_sigma_and_fades_with_distance() {
        let exact = Ctrl1Options::default();
        let map = Ctrl1Options { map_sigma_m: 20.0, ..exact.clone() };
        let (su, sv) = point_sigma(&exact, 1000.0, 500.0);
        assert!((su - 2.0).abs() < 1e-12 && (sv - 2f64.hypot(6.0)).abs() < 1e-12);
        let (mu, mv) = point_sigma(&map, 1000.0, 500.0);
        assert!((mu - 2f64.hypot(40.0)).abs() < 1e-9 && mv > sv && mv < mu);
        assert!(point_sigma(&map, 1000.0, 5000.0).0 < mu / 5.0);
    }

    #[test]
    fn hidden_point_is_occluded_and_a_skyline_point_is_not() {
        let (t, cam, _, point) = scene();
        assert!(occlusion_px(&t, &cam, point.world, 5.0) < 0.5);
        // The same point lowered 300 m under the terrain in front of it.
        let low = LonLatAlt::new(point.world.lon, point.world.lat, point.world.alt - 300.0);
        assert!(occlusion_px(&t, &cam, low, 5.0) > 5.0);
    }
}
