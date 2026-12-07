//! Position, height and orientation from a skyline and one control point (experiment
//! `ctrl1`, docs/experiments/ctrl1.md on the `experiments/pose-search` bookmark).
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

use crate::altitude::MIN_AGL_M;
use crate::camera::{az_el, Camera, Orientation};
use crate::ctrl::HeightMode;
use crate::heightpano::{
    agl_of, blurred, cauchy, l_of, polish_stack, sites, slopes, Blur, HeightPanorama, Observed,
    SCORE_CAP_PX,
};
use crate::horizon::{self, HorizonOptions};
use crate::lm::{self, LmOptions};
use crate::par::*;
use crate::solve::{ControlPoint, PoseSigma, SolveOptions};
use crate::MonoplotError;
use geo_util::{azimuth_radius, refraction_lift, EnuFrame, LocalSphere, LonLatAlt};
use nalgebra::{DVector, Matrix3, Vector3};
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
    /// the skyline tolerance where the skyline is near. The point's map σ
    /// ([`ControlPoint::map_sigma_m`]) widens its pixel σ by that over the distance (half
    /// of it vertically).
    pub click_px: f64,
    pub dem_sigma_m: f64,
    /// Coarse renders, positions per side of each site's sub-grid, seeds kept per site.
    pub sites: usize,
    pub sub: usize,
    pub keep_per_site: usize,
    /// Seeds solved, candidates re-rendered coarsely, candidates polished at full resolution.
    pub solves: usize,
    pub coarse: usize,
    pub full: usize,
    /// Places further apart than this (m) are distinct; at most `max_places` are returned.
    pub merge_m: f64,
    pub max_places: usize,
    /// Extra starting cameras, polished like any candidate.
    pub starts: Vec<Camera>,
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
            sites: 37,
            sub: 5,
            keep_per_site: 8,
            solves: 120,
            coarse: 14,
            full: 5,
            merge_m: 60.0,
            max_places: 3,
            starts: Vec::new(),
        }
    }
}

pub struct Ctrl1Input<'a> {
    pub terrain: &'a Terrain,
    pub prior: &'a Camera,
    pub sigma: PoseSigma,
    /// One or two points; the rotation is slaved to the first.
    pub points: &'a [ControlPoint],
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
    /// Largest control-point reprojection error (px).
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
/// Log-height steps of the scan for the heights where two points subtend their angle.
const ANGLE_STEPS: usize = 40;
/// Search radius (m) up to which `sites` and `solves` are used as given. Beyond it both
/// grow with the area, so the sites stay as far apart as at this radius: with the counts
/// fixed, a 5 km search missed places it would have scored better (docs/methods.md §5).
const SITE_RADIUS_M: f64 = 2500.0;

/// `opts` with `sites` and `solves` grown with the search area beyond [`SITE_RADIUS_M`].
fn scaled_to_radius(opts: &Ctrl1Options) -> Ctrl1Options {
    let k = (opts.radius_m / SITE_RADIUS_M).max(1.0).powi(2);
    let grow = |n: usize| {
        if n == 0 {
            0
        } else {
            ((n - 1) as f64 * k).round() as usize + 1
        }
    };
    Ctrl1Options {
        sites: grow(opts.sites),
        solves: grow(opts.solves),
        ..opts.clone()
    }
}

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

/// What the rotation is slaved to: a pixel and a world point.
#[derive(Clone, Copy)]
struct Anchor {
    px: [f64; 2],
    world: LonLatAlt,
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

impl Ctx<'_> {
    fn anchor(&self) -> Anchor {
        let p = &self.input.points[0];
        Anchor {
            px: p.px,
            world: p.world,
        }
    }
    /// The second point, which fixes the roll and, with an unknown height, the height.
    fn second(&self) -> Option<&ControlPoint> {
        self.input.points.get(1)
    }
}

/// One site: its panorama and the anchor in its frame.
struct Lv<'a> {
    cx: &'a Ctx<'a>,
    hp: &'a HeightPanorama,
    obs: &'a Observed,
    anchor: Anchor,
    vw: Vector3<f64>,
    /// The second point in the site's frame.
    vw2: Option<Vector3<f64>>,
    prior_en: Vector3<f64>,
    trust_m: f64,
}

impl<'a> Lv<'a> {
    fn new(
        cx: &'a Ctx<'a>,
        hp: &'a HeightPanorama,
        obs: &'a Observed,
        anchor: Anchor,
        trust_m: f64,
    ) -> Self {
        let p = cx.input.prior.position;
        Self {
            cx,
            hp,
            obs,
            anchor,
            vw: hp.frame.geodetic_to_enu(anchor.world),
            vw2: cx.second().map(|c| hp.frame.geodetic_to_enu(c.world)),
            prior_en: hp.frame.geodetic_to_enu(LonLatAlt::new(p.lon, p.lat, 0.0)),
            trust_m,
        }
    }
    fn ground(&self, en: [f64; 2]) -> f64 {
        let q = self
            .hp
            .frame
            .enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
        self.cx
            .input
            .terrain
            .elevation(q.lon, q.lat)
            .unwrap_or(self.hp.z_top - TOP_AGL_M)
    }
    /// Apparent ENU vector from the eye to `vw` (in the site's frame).
    fn to_world(&self, vw: &Vector3<f64>, en: [f64; 2], z: f64) -> Vector3<f64> {
        let mut v = Vector3::new(vw.x - en[0], vw.y - en[1], vw.z - z);
        let d = v.x.hypot(v.y);
        let r = azimuth_radius(self.hp.origin.lat.to_radians(), v.x.atan2(v.y));
        v.z += refraction_lift(d, r, self.cx.input.prior.refraction_k);
        v
    }
    /// Apparent ENU vector from the eye to the anchor.
    fn to_anchor(&self, en: [f64; 2], z: f64) -> Vector3<f64> {
        self.to_world(&self.vw, en, z)
    }
    fn bearing_at(&self, px: [f64; 2]) -> Vector3<f64> {
        let (x, y) = self.cx.input.prior.intrinsics.from_pixel(px);
        Vector3::new(x, y, 1.0).normalize()
    }
    fn bearing(&self, uv: [f64; 2]) -> Vector3<f64> {
        self.bearing_at([self.anchor.px[0] + uv[0], self.anchor.px[1] + uv[1]])
    }
    /// The second point's pixel misfit `[dx, dy]` and distance (m) at orientation `o`.
    fn second_misfit(&self, o: &Orientation, en: [f64; 2], z: f64) -> Option<([f64; 2], f64)> {
        let (vw2, c) = (self.vw2.as_ref()?, self.cx.second()?);
        let v = self.to_world(vw2, en, z);
        let q = o.enu_from_cam().transpose() * v;
        if q.z <= 0.0 {
            return Some(([1e3; 2], v.norm()));
        }
        let p = self
            .cx
            .input
            .prior
            .intrinsics
            .to_pixel(q.x / q.z, q.y / q.z);
        Some(([p[0] - c.px[0], p[1] - c.px[1]], v.norm()))
    }
    /// The roll (deg) that best maps both points' bearings at (`en`, `z`): the rotation
    /// that takes the bisector of the two bearings to the bisector of the two directions.
    fn roll_from_second(&self, en: [f64; 2], z: f64) -> Option<f64> {
        let (vw2, c) = (self.vw2.as_ref()?, self.cx.second()?);
        let w = [
            self.to_anchor(en, z).normalize(),
            self.to_world(vw2, en, z).normalize(),
        ];
        let b = [self.bearing([0.0; 2]), self.bearing_at(c.px)];
        let triad = |a: &Vector3<f64>, b: &Vector3<f64>| {
            let s = (a + b).normalize();
            let d = (a - b).normalize();
            Matrix3::from_columns(&[s, d, s.cross(&d)])
        };
        let rot = triad(&w[0], &w[1]) * triad(&b[0], &b[1]).transpose();
        Some(Orientation::from_enu_from_cam(&rot).roll)
    }
    /// Heights above the ground at `en` where the two points subtend the angle their
    /// bearings do: the roots, or when none crosses, the closest height if within `tol` rad
    /// plus what the angle changes over `step_m` (a node of a grid that steps over the
    /// locus' edge still seeds it).
    fn heights_from_second(&self, en: [f64; 2], g: f64, tol: f64, step_m: f64) -> Vec<f64> {
        let (Some(vw2), Some(c)) = (self.vw2.as_ref(), self.cx.second()) else {
            return Vec::new();
        };
        let reach = |v: Vector3<f64>| step_m / v.xy().norm().max(10.0);
        let tol = tol + reach(self.to_anchor(en, g)) + reach(self.to_world(vw2, en, g));
        let a = self.bearing([0.0; 2]).angle(&self.bearing_at(c.px));
        let err = |l: f64| {
            let z = g + agl_of(l);
            self.to_anchor(en, z).angle(&self.to_world(vw2, en, z)) - a
        };
        let (l0, l1) = (l_of(MIN_AGL_M + 0.1), l_of(TOP_AGL_M));
        let ls: Vec<f64> = (0..=ANGLE_STEPS)
            .map(|k| l0 + (l1 - l0) * k as f64 / ANGLE_STEPS as f64)
            .collect();
        let es: Vec<f64> = ls.iter().map(|&l| err(l)).collect();
        let mut out = Vec::new();
        for k in 0..ANGLE_STEPS {
            if es[k].signum() != es[k + 1].signum() {
                let (mut lo, mut hi, elo) = (ls[k], ls[k + 1], es[k]);
                for _ in 0..24 {
                    let m = 0.5 * (lo + hi);
                    if err(m).signum() == elo.signum() {
                        lo = m;
                    } else {
                        hi = m;
                    }
                }
                out.push(agl_of(0.5 * (lo + hi)));
            }
        }
        if out.is_empty() {
            let k = (0..=ANGLE_STEPS)
                .min_by(|&i, &j| es[i].abs().total_cmp(&es[j].abs()))
                .expect("steps");
            if es[k].abs() < tol {
                out.push(agl_of(ls[k]));
            }
        }
        out
    }
    fn orientation(&self, s: &State, z: f64) -> Option<Orientation> {
        let w = self.to_anchor(s.en, z);
        if w.norm() < 1.0 {
            return None;
        }
        slaved(&self.bearing(s.uv), &w.normalize(), s.roll)
    }
    /// Vertical misfits (px, NaN = none), rendered rows and per-point σ (px).
    fn misfits(
        &self,
        o: &Orientation,
        en: [f64; 2],
        z: f64,
        med: bool,
    ) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let r = o.enu_from_cam();
        let b = if med {
            &self.obs.bearings_med
        } else {
            &self.obs.bearings
        };
        let n = b.len();
        let (mut e, mut rows, mut sg) = (
            Vec::with_capacity(n),
            Vec::with_capacity(n),
            Vec::with_capacity(n),
        );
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
        (
            e.iter()
                .zip(&s)
                .map(|(e, s)| e / (1.0 + s * s).sqrt())
                .collect(),
            sg,
        )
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
                .map(|v| {
                    if v.is_finite() {
                        (v / c).powi(2).ln_1p()
                    } else {
                        k
                    }
                })
                .sum::<f64>()
                / n;
            let pr = ((o.pitch - o0.pitch) / sg.pitch_deg).powi(2)
                + ((s.roll - o0.roll) / sg.roll_deg).powi(2);
            // A second point fixes the roll: no roll step, and its misfit (large off its
            // locus when the height is given) is part of the cost.
            let second = self.second_misfit(&o, s.en, z).map(|(e, d)| {
                let su = point_sigma(self.cx.opts, 0.0, self.obs.f, d).0;
                (e[0].hypot(e[1]) / (4.0 * su)).powi(2).ln_1p()
            });
            let cost = sky + 0.02 * pr + 0.1 * second.unwrap_or(0.0);
            if best.is_none_or(|b| cost < b.1) {
                best = Some((s, cost));
            }
            if step == 1 || second.is_some() {
                break;
            }
            // Roll about the anchor tilts the misfit by (x − x_a)/f px per radian.
            let (mut num, mut den) = (0.0, 0.0);
            for (v, x) in eb.iter().zip(xs) {
                if v.is_finite() {
                    let w = 1.0 / (1.0 + (v / 30.0).powi(2));
                    let g = x - self.anchor.px[0];
                    num += w * v * g;
                    den += w * g * g;
                }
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
        let sky_sigma = SKY_SIGMA_PX;
        let c = sigma_px.max(sky_sigma) / sky_sigma;
        let miss = cauchy(SCORE_CAP_PX / sky_sigma, c);
        let (i, opts) = (self.cx.input, self.cx.opts);
        let n_out = xs.len() + 3 + 2 + 2 + 4;
        let unpack = |x: &DVector<f64>| State {
            uv: [x[0], x[1]],
            roll: x[2],
            en: [x[3], x[4]],
            l: x[5].clamp(-5.0, 9.5),
        };
        // The search-area and height penalties; `z` (the eye altitude) is needed only for
        // the prior height, which is 0 without it.
        let penalties = |s: &State, z: Option<f64>| -> [f64; 4] {
            let dn = (s.en[0] - self.prior_en.x).hypot(s.en[1] - self.prior_en.y);
            let out = (s.en[0].hypot(s.en[1]) - self.trust_m).max(0.0);
            let h = match opts.height {
                HeightMode::Unknown => (s.l - 50f64.ln()) / 5.0,
                HeightMode::Ground => (agl_of(s.l) - opts.eye_height_m) / opts.ground_sigma_m,
                HeightMode::Prior => {
                    z.map_or(0.0, |z| (z - i.prior.position.alt) / opts.alt_sigma_m)
                }
            };
            [
                (dn - opts.radius_m).max(0.0) / (0.02 * opts.radius_m),
                out / (0.1 * self.trust_m),
                h,
                (agl_of(s.l) - TOP_AGL_M).max(0.0) / (0.05 * TOP_AGL_M),
            ]
        };
        let full = |x: &DVector<f64>| -> DVector<f64> {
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
                    let w = scale.map_or(1.0, |v| v[k]);
                    if eb[k].is_finite() {
                        let sk = geo_util::hypot(sky_sigma, sg[k]);
                        w * cauchy(eb[k] / (1.0 + sl[k] * sl[k]).sqrt() / sk, c)
                    } else {
                        w * miss
                    }
                })
                .collect();
            r.extend(self.orientation_prior(&o));
            let d = self.to_anchor(s.en, z).norm();
            let (su, sv) = point_sigma(opts, i.points[0].map_sigma_m, f, d);
            r.extend([cauchy(s.uv[0] / su, 3.0), cauchy(s.uv[1] / sv, 3.0)]);
            match (self.second_misfit(&o, s.en, z), self.cx.second()) {
                (Some((e, d)), Some(c)) => {
                    let (su, sv) = point_sigma(opts, c.map_sigma_m, f, d);
                    r.extend([cauchy(e[0] / su, 3.0), cauchy(e[1] / sv, 3.0)]);
                }
                _ => r.extend([0.0; 2]),
            }
            r.extend(penalties(&s, Some(z)));
            DVector::from_vec(r)
        };
        // A lower bound of the cost: the penalties alone (in place in an otherwise zero
        // vector, summed as the cost is), or the cost without an orientation if that is less.
        // LM rejects a trial step whose bound reaches the current cost without evaluating
        // it, so its terrain, often far off the search area, is neither sampled nor fetched.
        let no_orientation = 0.5 * DVector::from_element(n_out, 100.0).norm_squared();
        let bound = |x: &DVector<f64>| -> f64 {
            let mut v = DVector::zeros(n_out);
            v.rows_mut(n_out - 4, 4)
                .copy_from_slice(&penalties(&unpack(x), None));
            (0.5 * v.norm_squared()).min(no_orientation)
        };
        let x0 = DVector::from_vec(vec![s.uv[0], s.uv[1], s.roll, s.en[0], s.en[1], s.l]);
        let out = lm::minimize_bounded(
            full,
            bound,
            x0,
            &[0.02, 0.02, 1e-3, 0.05, 0.05, 1e-3],
            &LmOptions {
                max_iters: 20,
                rel_tol: 1e-5,
                forward: true,
                ..LmOptions::default()
            },
        );
        unpack(&out.x)
    }

    /// A solved state as a candidate, with the (approximate) joint cost on this panorama.
    fn cand(&self, s: State) -> Option<Cand> {
        let agl = agl_of(s.l);
        let z = self.ground(s.en) + agl;
        let o = self.orientation(&s, z)?;
        let (r, sg) = self.normal(&o, s.en, z);
        let q = self
            .hp
            .frame
            .enu_to_geodetic(&Vector3::new(s.en[0], s.en[1], 0.0));
        let pos = LonLatAlt::new(q.lon, q.lat, z);
        let j = joint(self.cx, &pos, agl, &o, &r, &sg, 1.5, 0.5);
        Some(Cand {
            st: s,
            pos,
            o,
            agl,
            cost: j.total(),
        })
    }
}

/// Pixel σ (horizontal, vertical) of a control point at distance `d` with map σ `map_m`:
/// click, DEM and map error.
pub(crate) fn point_sigma(opts: &Ctrl1Options, map_m: f64, f: f64, d: f64) -> (f64, f64) {
    let px = |m: f64| opts.click_px.hypot(m * f / d.max(10.0));
    (px(map_m), px(opts.dem_sigma_m.hypot(0.5 * map_m)))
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
    let mut j = JointCost {
        skyline,
        orientation,
        height,
        ..JointCost::default()
    };
    let cam = i.prior.with_pose(*pos, *o);
    for c in i.points {
        match cam.project(c.world) {
            Some(p) => {
                let (dx, dy) = (p[0] - c.px[0], p[1] - c.px[1]);
                let d = cam.apparent_enu(c.world).norm();
                let (su, sv) = point_sigma(opts, c.map_sigma_m, i.prior.intrinsics.fy, d);
                j.point_px = j.point_px.max(dx.hypot(dy));
                let q = (dx / su).powi(2) + (dy / sv).powi(2);
                // Student-t in two dimensions: quadratic for small errors, capped growth.
                j.point += 6.0 * (q / 4.0).ln_1p();
                let occ = occlusion_px(i.terrain, &cam, c.world, opts.dem_sigma_m + 2.0);
                j.sight += (occ / (2.0 * opts.click_px)).powi(2).min(25.0);
            }
            None => {
                j.point += 100.0;
                j.point_px = f64::INFINITY;
            }
        }
    }
    j
}

/// Degrees of freedom of the Student-t skyline residual model.
const STUDENT_NU: f64 = 4.0;
/// Floor on the measured residual σ (px).
const MIN_SIGMA_PX: f64 = 0.5;
/// Residuals beyond this many σ are left out of the autocorrelation estimate.
const RHO_CLIP_SIGMA: f64 = 3.0;

/// Student-t deviance of a residual `r` (px) at scale `sigma`; no rendered skyline (NaN)
/// counts as an outlier at the score cap.
fn deviance(r: f64, sigma: f64) -> f64 {
    let r = if r.is_finite() { r } else { SCORE_CAP_PX };
    (STUDENT_NU + 1.0) * (r * r / (STUDENT_NU * sigma * sigma)).ln_1p()
}

/// Robust residual σ (px): 1.4826 × median |r| over finite residuals.
fn residual_sigma(r: &[f64]) -> f64 {
    let mut a: Vec<f64> = r
        .iter()
        .filter(|v| v.is_finite())
        .map(|v| v.abs())
        .collect();
    if a.is_empty() {
        return 1.0;
    }
    a.sort_by(f64::total_cmp);
    (1.4826 * a[a.len() / 2]).max(MIN_SIGMA_PX)
}

/// n_eff / n of an AR(1) series with the lag-1 autocorrelation of `r` (inliers only).
fn neff_factor(r: &[f64], sigma: f64) -> f64 {
    let clip = RHO_CLIP_SIGMA * sigma;
    let ok = |v: f64| v.is_finite() && v.abs() <= clip;
    let inl: Vec<f64> = r.iter().copied().filter(|&v| ok(v)).collect();
    if inl.len() < 4 {
        return 1.0;
    }
    let mean = inl.iter().sum::<f64>() / inl.len() as f64;
    let var = inl.iter().map(|v| (v - mean).powi(2)).sum::<f64>();
    let cov: f64 = r
        .windows(2)
        .filter(|w| ok(w[0]) && ok(w[1]))
        .map(|w| (w[0] - mean) * (w[1] - mean))
        .sum();
    if var <= 0.0 {
        return 1.0;
    }
    let rho = (cov / var).clamp(0.0, 0.95);
    ((1.0 - rho) / (1.0 + rho)).max(0.05)
}

/// An exactly rendered candidate: residuals against a full-resolution skyline render.
struct Exact {
    cam: Camera,
    agl: f64,
    r: Vec<f64>,
    sg: Vec<f64>,
}

/// Runs the search.
pub fn search_ctrl1(
    input: &Ctrl1Input<'_>,
    opts: &Ctrl1Options,
) -> Result<Ctrl1Result, MonoplotError> {
    if !(1..=2).contains(&input.points.len()) {
        return Err(MonoplotError::ControlPointCount(input.points.len()));
    }
    let opts = &scaled_to_radius(opts);
    let p = input.prior.position;
    input
        .terrain
        .elevation(p.lon, p.lat)
        .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let prior_frame = EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0));
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let obs_seed = Observed::new(input.prior, input.skyline, SEED_POINTS);
    let cx = Ctx {
        input,
        opts,
        obs: &obs,
        prior_frame,
    };
    let o0 = input.prior.orientation;
    let mut renders = 0usize;
    let mut nodes = 0usize;
    let anchor = cx.anchor();

    let site_hp = |q: LonLatAlt,
                   top: f64,
                   stack: Option<Vec<f64>>,
                   coarse: f64,
                   o: &Orientation,
                   margin: f64| {
        let ground = input.terrain.elevation(q.lon, q.lat)?;
        let origin = LonLatAlt::new(q.lon, q.lat, ground + top);
        let cam = input.prior.with_pose(origin, *o);
        let search = margin + 3.0;
        let base = HorizonOptions {
            bins: (input.horizon.bins as f64 / coarse).ceil() as usize,
            rel_step: input.horizon.rel_step * coarse,
            sector: (search < 180.0)
                .then(|| horizon::camera_sector(&cam, search.to_radians()))
                .flatten(),
            ..*input.horizon
        };
        let hp = match stack {
            Some(a) => HeightPanorama::render_fast(
                input.terrain,
                q.lon,
                q.lat,
                ground,
                &a,
                input.prior.refraction_k,
                &base,
            ),
            None => HeightPanorama::render(
                input.terrain,
                origin,
                input.prior.refraction_k,
                &base.reach_for_height(top),
            ),
        };
        (!hp.is_empty()).then_some(hp)
    };
    // 1. Seeds.
    let spacing = if opts.sites > 1 {
        opts.radius_m * (std::f64::consts::PI / (opts.sites - 1) as f64).sqrt()
    } else {
        opts.radius_m
    };
    let xs: Vec<f64> = obs_seed.px.iter().map(|p| p[0]).collect();
    let blur = Blur::new(&xs, SEED_BLUR_DEG.to_radians() * obs_seed.f).expect("positive blur");
    // Angle misfit (rad) still taken as on the locus of two points: three click σ.
    let angle_tol = 3.0 * std::f64::consts::SQRT_2 * opts.click_px / obs.f;
    // Each site's panorama and kept seeds (in parallel), then merged in site order.
    let per_site: Vec<Option<(HeightPanorama, Vec<(State, f64)>, usize)>> =
        sites(opts.sites, opts.radius_m)
            .into_par_iter()
            .map(|en| {
                let q = cx
                    .prior_frame
                    .enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
                let hp = site_hp(
                    q,
                    TOP_AGL_M,
                    None,
                    SITE_COARSE,
                    &o0,
                    input.solve.yaw_search_deg,
                )?;
                let mut nodes = 0usize;
                let mut local: Vec<(State, f64)> = Vec::new();
                {
                    let sub = opts.sub.max(1);
                    let step = spacing / sub as f64;
                    for a in 0..sub {
                        for b in 0..sub {
                            let c = (sub as f64 - 1.0) / 2.0;
                            let sen = [(a as f64 - c) * step, (b as f64 - c) * step];
                            let lv = Lv::new(&cx, &hp, &obs_seed, anchor, spacing);
                            let g = lv.ground(sen);
                            let heights: Vec<f64> = match opts.height {
                                // Two points: the heights where they subtend the observed angle.
                                HeightMode::Unknown if lv.vw2.is_some() => {
                                    lv.heights_from_second(sen, g, angle_tol, step)
                                }
                                HeightMode::Unknown => HEIGHTS_M.to_vec(),
                                HeightMode::Ground => vec![opts.eye_height_m],
                                HeightMode::Prior => vec![(p.alt - g).max(MIN_AGL_M + 0.1)],
                            };
                            for &h in &heights {
                                let roll = lv.roll_from_second(sen, g + h).unwrap_or(o0.roll);
                                let st = State {
                                    uv: [0.0; 2],
                                    roll,
                                    en: sen,
                                    l: l_of(h),
                                };
                                let z = g + h;
                                nodes += 1;
                                local.extend(lv.seed(st, z, &blur, &xs));
                            }
                        }
                    }
                }
                local.sort_by(|a, b| a.1.total_cmp(&b.1));
                let mut kept: Vec<(State, f64)> = Vec::new();
                for s in local {
                    if kept.len() == opts.keep_per_site {
                        break;
                    }
                    let dup = kept.iter().any(|k| {
                        (k.0.l - s.0.l).abs() < 0.3
                            && (k.0.en[0] - s.0.en[0]).hypot(k.0.en[1] - s.0.en[1]) < 1.0
                    });
                    if !dup {
                        kept.push(s);
                    }
                }
                Some((hp, kept, nodes))
            })
            .collect();
    let mut hps: Vec<HeightPanorama> = Vec::new();
    let mut seeds: Vec<(usize, State, f64)> = Vec::new();
    for (hp, kept, n) in per_site.into_iter().flatten() {
        renders += 1;
        nodes += n;
        let si = hps.len();
        seeds.extend(kept.into_iter().map(|(s, c)| (si, s, c)));
        hps.push(hp);
    }
    seeds.sort_by(|a, b| a.2.total_cmp(&b.2));
    let n_seeds = seeds.len();
    seeds.truncate(opts.solves);

    // 2. Solve on the site panoramas (in parallel, collected in seed order).
    let cands: Vec<Cand> = seeds
        .into_par_iter()
        .flat_map_iter(|(si, s, _)| {
            let lv = Lv::new(&cx, &hps[si], &obs, anchor, spacing);
            let mut s = s;
            for sd in [1.0, 0.25, 0.0] {
                s = lv.solve(s, sd);
            }
            lv.cand(s)
        })
        .collect();
    drop(hps);
    let pick = |mut v: Vec<Cand>, n: usize, sep: f64| -> Vec<Cand> {
        v.sort_by(|a, b| a.cost.total_cmp(&b.cost));
        let mut out: Vec<Cand> = Vec::new();
        for c in v {
            if out.len() == n {
                break;
            }
            if out
                .iter()
                .all(|k| !near(&k.pos, &c.pos, sep) || wrap(k.o.yaw - c.o.yaw).abs() > 2.0)
            {
                out.push(c);
            }
        }
        out
    };
    let mut picked = pick(cands, opts.coarse, 0.1 * spacing.min(400.0));
    for c in &opts.starts {
        let g = input
            .terrain
            .elevation(c.position.lon, c.position.lat)
            .unwrap_or(c.position.alt);
        let agl = (c.position.alt - g).max(MIN_AGL_M + 0.1);
        picked.push(Cand {
            st: State {
                uv: [0.0; 2],
                roll: c.orientation.roll,
                en: [0.0; 2],
                l: l_of(agl),
            },
            pos: c.position,
            o: c.orientation,
            agl,
            cost: 0.0,
        });
    }

    // 3. Polish.
    // Returns the best candidate and the number of renders.
    let polish = |c: Cand, coarse: f64, levels: &[f64], rounds: usize| -> (Option<Cand>, usize) {
        let mut renders = 0;
        let mut best: Option<Cand> = None;
        let mut c = c;
        for _ in 0..rounds {
            let top = (1.5 * c.agl).max(c.agl + 150.0);
            let Some(hp) = site_hp(
                c.pos,
                top,
                Some(polish_stack(c.agl, top, 8)),
                coarse,
                &c.o,
                10.0,
            ) else {
                return (None, renders);
            };
            renders += 1;
            let lv = Lv::new(&cx, &hp, &obs, cx.anchor(), 300.0);
            let mut s = State {
                en: [0.0; 2],
                l: l_of(c.agl),
                ..c.st
            };
            // The score of the pose as it arrived, on this render.
            if let Some(k) = lv.cand(s) {
                if best.as_ref().is_none_or(|b| k.cost < b.cost) {
                    best = Some(k);
                }
            }
            for &sd in levels {
                s = lv.solve(s, sd);
            }
            let Some(n) = lv.cand(s) else {
                return (None, renders);
            };
            let moved = s.en[0].hypot(s.en[1]);
            c = n;
            if best.as_ref().is_none_or(|b| c.cost < b.cost) {
                best = Some(c.clone());
            }
            if moved < 5.0 {
                break;
            }
        }
        (best, renders)
    };
    let polished: Vec<(Option<Cand>, usize)> = picked
        .into_par_iter()
        .map(|c| polish(c, POLISH_COARSE, &[0.5, 0.0], 2))
        .collect();
    let mut mids: Vec<Cand> = Vec::new();
    for (c, n) in polished {
        renders += n;
        mids.extend(c);
    }
    let n_full = opts.full + opts.starts.len();
    let full: Vec<(Option<Exact>, usize)> = pick(mids, n_full, 30.0)
        .into_par_iter()
        .map(|c| {
            let (c, n) = polish(c, 1.0, &[0.0], 2);
            match c {
                Some(c) => (exact(&cx, &c, opts), n + 1),
                None => (None, n),
            }
        })
        .collect();
    let mut finals: Vec<Exact> = Vec::new();
    for (e, n) in full {
        renders += n;
        finals.extend(e);
    }
    if finals.is_empty() {
        return Err(MonoplotError::NoTerrain(p.lon, p.lat));
    }

    Ok(Ctrl1Result {
        places: rank(&cx, finals),
        renders,
        nodes,
        seeds: n_seeds,
    })
}

/// 4. One skyline noise level for all (the best candidate's), then the joint cost.
fn rank(cx: &Ctx<'_>, finals: Vec<Exact>) -> Vec<Place> {
    let opts = cx.opts;
    let score = |e: &Exact| {
        e.r.iter()
            .map(|v| {
                if v.is_finite() {
                    v.abs().min(SCORE_CAP_PX)
                } else {
                    SCORE_CAP_PX
                }
            })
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
            cost: joint(
                cx,
                &e.cam.position,
                e.agl,
                &e.cam.orientation,
                &e.r,
                &e.sg,
                sigma,
                neff,
            ),
            delta: 0.0,
            weight: 0.0,
            score_px: score(e),
        })
        .collect();
    places.sort_by(|a, b| a.cost.total().total_cmp(&b.cost.total()));
    let mut out: Vec<Place> = Vec::new();
    for q in places {
        if out.len() < opts.max_places
            && out
                .iter()
                .all(|k| !near(&k.camera.position, &q.camera.position, opts.merge_m))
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

/// Horizontal position σ (m) of a point search: the east/north σ of `covariance` (over
/// `[yaw, pitch, roll, east, north, up]`, at the best place) widened by the weighted spread
/// of the places around the best one.
pub fn horizontal_sigma_m(places: &[Place], covariance: &[[f64; 6]; 6]) -> f64 {
    let Some(best) = places.first() else {
        return f64::NAN;
    };
    let frame = best.camera.frame();
    let spread: f64 = places
        .iter()
        .map(|q| q.weight * frame.geodetic_to_enu(q.camera.position).xy().norm_squared())
        .sum();
    (covariance[3][3] + covariance[4][4] + spread)
        .max(0.0)
        .sqrt()
}

fn near(a: &LonLatAlt, b: &LonLatAlt, sep: f64) -> bool {
    let v = EnuFrame::new(*a).geodetic_to_enu(*b);
    v.x.hypot(v.y) < sep && v.z.abs() < sep
}

/// Residuals of a camera against an exact full-resolution skyline render.
fn exact(cx: &Ctx<'_>, c: &Cand, _opts: &Ctrl1Options) -> Option<Exact> {
    let cam = cx.input.prior.with_pose(
        c.pos,
        Orientation::new(c.o.yaw.rem_euclid(360.0), c.o.pitch, c.o.roll),
    );
    exact_camera(cx, cam, c.agl)
}

fn exact_camera(cx: &Ctx<'_>, cam: Camera, agl: f64) -> Option<Exact> {
    let i = cx.input;
    let h = HorizonOptions {
        sector: horizon::camera_sector(&cam, 8f64.to_radians()),
        ..i.horizon.reach_for_height(agl)
    };
    let pano =
        crate::skyline_fast::render_skyline(i.terrain, cam.position, i.prior.refraction_k, &h);
    let hp = HeightPanorama::from_skylines(std::slice::from_ref(&pano));
    let lv = Lv::new(cx, &hp, cx.obs, cx.anchor(), 1.0);
    let (r, sg) = lv.normal(&cam.orientation, [0.0; 2], cam.position.alt);
    Some(Exact { cam, agl, r, sg })
}

/// Polishes each of `cams` to its local optimum of the joint cost and ranks them against
/// each other (same σ, same resolution), in input order: an audit of estimate against truth.
pub fn compare_joint(
    input: &Ctrl1Input<'_>,
    opts: &Ctrl1Options,
    cams: &[Camera],
) -> Vec<Option<Place>> {
    let one: Vec<Option<Place>> = cams
        .iter()
        .map(|c| {
            let o = Ctrl1Options {
                sites: 0,
                solves: 0,
                starts: vec![c.clone()],
                max_places: 1,
                ..opts.clone()
            };
            search_ctrl1(input, &o).ok()?.places.into_iter().next()
        })
        .collect();
    // Re-rank with one noise level.
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let p = input.prior.position;
    let cx = Ctx {
        input,
        opts,
        obs: &obs,
        prior_frame: EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0)),
    };
    let ex: Vec<Option<Exact>> = one
        .iter()
        .map(|q| {
            q.as_ref()
                .and_then(|q| exact_camera(&cx, q.camera.clone(), q.agl_m))
        })
        .collect();
    let Some(first) = ex
        .iter()
        .flatten()
        .min_by(|a, b| residual_sigma(&a.r).total_cmp(&residual_sigma(&b.r)))
    else {
        return one;
    };
    let sigma = residual_sigma(&first.r).max(FLOOR_SIGMA_PX);
    let neff = neff_factor(&first.r, sigma);
    one.into_iter()
        .zip(&ex)
        .map(|(q, e)| {
            let (mut q, e) = (q?, e.as_ref()?);
            q.cost = joint(
                &cx,
                &e.cam.position,
                e.agl,
                &e.cam.orientation,
                &e.r,
                &e.sg,
                sigma,
                neff,
            );
            Some(q)
        })
        .collect()
}

/// Polishes `cam` with [`polish_surrogate`] and keeps the result only if its exact joint cost
/// is lower than `cam`'s (one noise level for both); the better of the two.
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
        let pano = Panorama::render(
            &t,
            cam.position,
            cam.refraction_k,
            &HorizonOptions::for_camera(&cam),
        );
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
            .find(|w| {
                cam.project(*w).is_some_and(|p| cam.in_frame(p))
                    && occlusion_px(&t, &cam, *w, 0.0) == 0.0
            })
            .unwrap();
        let px = cam.project(world).unwrap();
        (
            t,
            cam,
            sky,
            ControlPoint {
                px,
                world,
                map_sigma_m: 0.0,
            },
        )
    }

    fn quick() -> Ctrl1Options {
        Ctrl1Options {
            sites: 13,
            sub: 3,
            solves: 40,
            coarse: 6,
            full: 2,
            ..Ctrl1Options::default()
        }
    }

    /// `f` on the scene's problem: prior 700 m away at eye height, yaw 15 degrees off.
    fn with_input<T>(f: impl FnOnce(&Ctrl1Input<'_>, &Camera) -> T) -> T {
        let (t, cam, sky, p) = scene();
        let q = cam
            .frame()
            .enu_to_geodetic(&Vector3::new(500.0, -500.0, 0.0));
        let prior = cam.with_pose(
            LonLatAlt::new(q.lon, q.lat, t.elevation(q.lon, q.lat).unwrap() + 1.6),
            Orientation::new(55.0, 0.0, 0.0),
        );
        let input = Ctrl1Input {
            terrain: &t,
            prior: &prior,
            sigma: PoseSigma::default(),
            points: std::slice::from_ref(&p),
            skyline: &sky,
            horizon: &HorizonOptions::default(),
            solve: &SolveOptions::default(),
        };
        f(&input, &cam)
    }

    #[test]
    fn one_point_and_skyline_recover_a_camera_700_m_away() {
        with_input(|input, cam| {
            let r = search_ctrl1(input, &quick()).unwrap();
            let b = &r.places[0];
            let d = cam.frame().geodetic_to_enu(b.camera.position);
            assert!(d.x.hypot(d.y) < 30.0, "{d:?}, {:?}", b.cost);
            assert!(b.cost.point_px < 3.0);
            assert!(wrap(b.camera.orientation.yaw - 40.0).abs() < 0.5);
        });
    }

    #[test]
    fn session_keeps_the_place_and_evaluates_it_in_place() {
        use crate::session::{Session, SessionOptions};
        use crate::solve::{Correspondence, PosePrior};
        use geo_util::ZeroGeoid;
        let (t, cam, sky, p) = scene();
        let q = cam
            .frame()
            .enu_to_geodetic(&Vector3::new(500.0, -500.0, 0.0));
        let prior = PosePrior {
            lat: q.lat,
            lon: q.lon,
            alt: None,
            alt_datum: Default::default(),
            yaw_deg: 55.0,
            pitch_deg: 0.0,
            roll_deg: 0.0,
            sigma: PoseSigma::default(),
        };
        let mut s = Session::new(
            std::sync::Arc::new(t),
            cam.intrinsics,
            cam.width,
            cam.height,
            prior,
            &ZeroGeoid,
            SessionOptions::default(),
        )
        .unwrap();
        s.set_skyline(sky);
        let w = p.world;
        s.add_correspondences(&[Correspondence::PixelToLonLatAlt {
            px: p.px,
            lon: w.lon,
            lat: w.lat,
            alt: w.alt,
            map_sigma_m: 0.0,
        }]);
        let r = s.search_ctrl1(&quick()).unwrap();
        let solved = s.solution().unwrap();
        let best = &r.places[0].camera;
        assert!(best.frame().geodetic_to_enu(solved.camera.position).norm() < 1e-6);
        assert!(wrap(solved.camera.orientation.yaw - best.orientation.yaw).abs() < 1e-6);
        let d = cam.frame().geodetic_to_enu(solved.camera.position);
        assert!(d.x.hypot(d.y) < 30.0, "{d:?}");
        assert!(solved.quality.reprojection_rms_px.unwrap() < 3.0);
        assert!(solved.quality.skyline_points > 0);
        // The position is free in the covariance, bounded by the data and the prior.
        assert!(
            (3..6).all(|i| solved.covariance[i][i] > 0.0 && solved.covariance[i][i].is_finite())
        );
        // The point fits within its σ; the same pixel on a map point 300 m away does not.
        let m = s.point_misfits();
        assert_eq!(m.len(), 1);
        assert!(m[0].0 < 3.0 * m[0].1, "{m:?}");
        let (lon, lat) = cam.sphere().destination(0.0, 300.0);
        s.clear_correspondences();
        s.add_correspondences(&[Correspondence::PixelToLonLat {
            px: p.px,
            lon,
            lat,
            map_sigma_m: 0.0,
        }]);
        let m = s.point_misfits();
        assert!(m[0].0 > 5.0 * m[0].1, "{m:?}");
    }

    /// The case the solver does not solve (docs/experiments/ctrl1.md): a point on the far
    /// skyline of a smooth noise-free scene. The joint cost is flat for tens of metres.
    #[test]
    #[ignore = "known failure: 66 m off, a flat joint cost"]
    fn skyline_point_recovers_a_camera_700_m_away() {
        with_input(|input, cam| {
            let pano = Panorama::render(
                input.terrain,
                cam.position,
                cam.refraction_k,
                &HorizonOptions::for_camera(cam),
            );
            let r = pano.skyline().into_iter().find(|r| r.az > 0.7).unwrap();
            let (lon, lat) = cam.sphere().destination(r.az, r.d);
            let world = LonLatAlt::new(lon, lat, input.terrain.elevation(lon, lat).unwrap());
            let point = ControlPoint {
                px: cam.project(world).unwrap(),
                world,
                map_sigma_m: 0.0,
            };
            let points = [point];
            let input = Ctrl1Input {
                points: &points,
                ..*input
            };
            let opts = Ctrl1Options {
                sites: 19,
                ..Ctrl1Options::default()
            };
            let b = search_ctrl1(&input, &opts).unwrap().places.remove(0);
            let q = compare_joint(&input, &opts, &[b.camera.clone(), cam.clone()]);
            for q in q.iter().flatten() {
                eprintln!(
                    "{:.3} {:?} {:?}",
                    q.cost.total(),
                    q.cost,
                    cam.frame().geodetic_to_enu(q.camera.position)
                );
            }
            eprintln!("point at {:.0} m", r.d);
            let d = cam.frame().geodetic_to_enu(b.camera.position);
            assert!(d.x.hypot(d.y) < 30.0, "{d:?}");
        });
    }

    #[test]
    fn two_points_and_skyline_recover_position_height_and_roll() {
        with_input(|input, cam| {
            let t = input.terrain;
            let second = (4..40)
                .map(|k| {
                    let (lon, lat) = cam.sphere().destination(0.45, 120.0 * k as f64);
                    LonLatAlt::new(lon, lat, t.elevation(lon, lat).unwrap())
                })
                .find(|w| {
                    cam.project(*w).is_some_and(|p| cam.in_frame(p))
                        && occlusion_px(t, cam, *w, 0.0) == 0.0
                })
                .unwrap();
            let points = [
                input.points[0],
                ControlPoint {
                    px: cam.project(second).unwrap(),
                    world: second,
                    map_sigma_m: 0.0,
                },
            ];
            let input = Ctrl1Input {
                points: &points,
                ..*input
            };
            let r = search_ctrl1(&input, &quick()).unwrap();
            let b = &r.places[0];
            let d = cam.frame().geodetic_to_enu(b.camera.position);
            assert!(d.norm() < 30.0, "{d:?}, {:?}", b.cost);
            assert!((b.agl_m - 60.0).abs() < 20.0, "{}", b.agl_m);
            assert!(b.cost.point_px < 3.0);
            assert!((b.camera.orientation.roll - 1.0).abs() < 0.3);
        });
    }

    #[test]
    fn places_are_ranked_by_the_joint_cost() {
        with_input(|input, _| {
            let r = search_ctrl1(input, &quick()).unwrap();
            assert!(r.places[0].score_px < 1.0, "{}", r.places[0].score_px);
            assert!(r
                .places
                .windows(2)
                .all(|w| w[0].cost.total() <= w[1].cost.total()));
            assert!((r.places.iter().map(|q| q.weight).sum::<f64>() - 1.0).abs() < 1e-9);
        });
    }

    #[test]
    fn joint_cost_prefers_the_true_place_to_a_distant_fit() {
        with_input(|input, cam| {
            let far = cam
                .frame()
                .enu_to_geodetic(&Vector3::new(1500.0, 900.0, 0.0));
            let g = input.terrain.elevation(far.lon, far.lat).unwrap();
            let far = cam.with_pose(LonLatAlt::new(far.lon, far.lat, g + 60.0), cam.orientation);
            let q = compare_joint(input, &quick(), &[far, cam.clone()]);
            let (a, b) = (q[0].as_ref().unwrap(), q[1].as_ref().unwrap());
            assert!(
                b.cost.total() + 10.0 < a.cost.total(),
                "{:?} {:?}",
                b.cost,
                a.cost
            );
        });
    }

    #[test]
    fn site_and_solve_counts_grow_with_the_area_beyond_2500_m() {
        let d = Ctrl1Options::default();
        let o = scaled_to_radius(&Ctrl1Options {
            radius_m: 1500.0,
            ..d.clone()
        });
        assert_eq!((o.sites, o.solves), (d.sites, d.solves));
        let o = scaled_to_radius(&Ctrl1Options {
            radius_m: 5000.0,
            ..d.clone()
        });
        assert_eq!((o.sites, o.solves), (145, 477));
        // A rerun that only polishes stays one.
        let o = scaled_to_radius(&Ctrl1Options {
            radius_m: 5000.0,
            sites: 0,
            solves: 0,
            ..d
        });
        assert_eq!((o.sites, o.solves), (0, 0));
    }

    #[test]
    fn map_error_widens_the_point_sigma_and_fades_with_distance() {
        let o = Ctrl1Options::default();
        let (su, sv) = point_sigma(&o, 0.0, 1000.0, 500.0);
        assert!((su - 2.0).abs() < 1e-12 && (sv - 2f64.hypot(6.0)).abs() < 1e-12);
        let (mu, mv) = point_sigma(&o, 20.0, 1000.0, 500.0);
        assert!((mu - 2f64.hypot(40.0)).abs() < 1e-9 && mv > sv && mv < mu);
        assert!(point_sigma(&o, 20.0, 1000.0, 5000.0).0 < mu / 5.0);
    }

    #[test]
    fn sigma_is_robust() {
        let mut r: Vec<f64> = (0..100).map(|i| ((i as f64) * 0.7).sin() * 1.5).collect();
        r[3] = 50.0;
        r[9] = f64::NAN;
        let s = residual_sigma(&r);
        assert!(s > 0.8 && s < 2.0, "{s}");
    }

    #[test]
    fn neff_is_one_for_white_noise_and_small_for_smooth_residuals() {
        let mut x = 1u64;
        let mut rnd = || {
            x = x
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (x >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        };
        let white: Vec<f64> = (0..400).map(|_| rnd()).collect();
        let f = neff_factor(&white, residual_sigma(&white));
        assert!(f > 0.8, "{f}");
        let smooth: Vec<f64> = (0..400).map(|i| (i as f64 * 0.05).sin()).collect();
        let f = neff_factor(&smooth, residual_sigma(&smooth));
        assert!(f < 0.1, "{f}");
    }

    #[test]
    fn deviance_is_quadratic_for_inliers_and_flat_for_outliers() {
        let d1 = deviance(0.1, 1.0);
        assert!((d1 / 0.01 - (STUDENT_NU + 1.0) / STUDENT_NU).abs() < 0.01);
        assert!(deviance(100.0, 1.0) < 40.0);
        assert_eq!(deviance(f64::NAN, 1.0), deviance(SCORE_CAP_PX, 1.0));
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
