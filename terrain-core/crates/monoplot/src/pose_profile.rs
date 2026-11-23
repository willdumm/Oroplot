//! Joint position, height and orientation from stored terrain profiles.
//!
//! Instead of re-rendering a panorama per height rung ([`crate::altitude`]) or per grid
//! position ([`crate::location`]), a [`ProfileStore`] is built once per start site, and one
//! Levenberg–Marquardt solve treats yaw, pitch, roll, the horizontal position and the log
//! height above the ground as continuous parameters with analytic derivatives of the
//! skyline. It runs from a handful of starts (a few log-spaced heights at a few sites),
//! annealing a Cauchy kernel from wide to narrow, and builds a new store only when a
//! solution leaves the range its store is valid for.

use crate::altitude::AltitudeInput;
use crate::camera::{az_el, Camera, Orientation};
use crate::horizon::{camera_sector, HorizonOptions};
use crate::lm::{self, cauchy, LmOptions};
use crate::profile::{FarField, ProfileOptions, ProfileStore};
use crate::MonoplotError;
use geo_util::{EnuFrame, LocalSphere, LonLatAlt};
use nalgebra::{DMatrix, DVector, Matrix3, Vector3};

#[derive(Debug, Clone)]
pub struct ProfileSearchOptions {
    /// The true position is within this distance of the prior (m).
    pub radius_m: f64,
    /// Heights above the ground the solves start from (m).
    pub start_heights_agl: Vec<f64>,
    /// Start sites besides the prior: this many on a ring of `ring_frac × radius_m`.
    pub ring_sites: usize,
    pub ring_frac: f64,
    /// Horizontal radius (m) each store is valid for.
    pub valid_radius_m: f64,
    /// Cauchy scales (px) of the annealed solve stages, widest first.
    pub anneal_px: Vec<f64>,
    /// Stores are this many times coarser in azimuth and march step than the horizon
    /// options; the final store is at full resolution.
    pub coarse: f64,
    /// Highest height above the ground considered (m).
    pub agl_max_m: f64,
    /// New stores built around a solution that left its store's valid range.
    pub max_rebuilds: usize,
    pub lm: LmOptions,
}

impl Default for ProfileSearchOptions {
    fn default() -> Self {
        Self {
            radius_m: 1500.0,
            start_heights_agl: vec![1.6, 15.0, 150.0, 1500.0],
            ring_sites: 6,
            ring_frac: 0.5,
            valid_radius_m: 750.0,
            anneal_px: vec![40.0, 12.0, 4.0],
            coarse: 2.0,
            agl_max_m: 6000.0,
            max_rebuilds: 2,
            lm: LmOptions {
                max_iters: 30,
                rel_tol: 1e-6,
                lambda0: 1e-3,
            },
        }
    }
}

/// One start: where it began and where it settled.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProfileTrial {
    /// Start offset from the prior (m, east and north) and height above the ground.
    pub start_en_m: [f64; 2],
    pub start_agl_m: f64,
    pub en_m: [f64; 2],
    pub agl_m: f64,
    pub score_px: f64,
}

#[derive(Debug, Clone)]
pub struct ProfileSearchResult {
    pub camera: Camera,
    pub agl_m: f64,
    pub score_px: f64,
    pub trials: Vec<ProfileTrial>,
    /// Stores built, their total build time (ms) and the largest one's memory (bytes).
    pub stores: usize,
    pub build_ms: f64,
    pub max_store_bytes: usize,
    /// Residual evaluations (each with its Jacobian) over all solves.
    pub evals: usize,
}

/// Per-point misfit cap (px) of the score, as in the height ladder.
const SCORE_CAP_PX: f64 = 20.0;
/// Lowest height above the ground (m).
const MIN_AGL_M: f64 = 1.0;
/// Numeric step (°) for the camera-rotation part of the Jacobian (no terrain involved).
const ROT_STEP_DEG: f64 = 1e-4;

/// A solve state: orientation (°), position (m east/north of the store site), ln(AGL).
#[derive(Debug, Clone, Copy)]
struct State {
    x: [f64; 6],
}

/// The observations and prior, shared by all solves.
struct Problem<'a> {
    prior: &'a Camera,
    /// Unit camera-frame bearings of the skyline points.
    bearings: Vec<Vector3<f64>>,
    fy: f64,
    sigma_px: f64,
    yaw_sigma: f64,
    pitch_sigma: f64,
    roll_sigma: f64,
    pos_sigma: f64,
    agl_max: f64,
}

fn rot(o: [f64; 3]) -> Matrix3<f64> {
    Orientation::new(o[0], o[1], o[2]).enu_from_cam()
}

fn wrap_deg(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

impl Problem<'_> {
    /// Eye (e, n, z) for state `x` in `store`, and ∂z/∂(e, n, s); None off the grid.
    fn eye(&self, store: &ProfileStore, x: &[f64; 6]) -> Option<([f64; 3], [f64; 3])> {
        let (mut e, mut n) = (x[3], x[4]);
        let r = e.hypot(n);
        let reach = store.opts.reach_radius();
        if r > reach {
            (e, n) = (e * reach / r, n * reach / r);
        }
        let (g, gx, gy) = store.ground(e, n)?;
        let s = x[5].clamp(MIN_AGL_M.ln(), self.agl_max.ln());
        let agl = s.exp();
        let ds = if x[5] == s { agl } else { 0.0 };
        Some(([e, n, g + agl], [gx, gy, ds]))
    }

    /// Residuals and Jacobian at `x` with Cauchy scale `c_px`. `pos_prior` is the prior
    /// position in store coordinates.
    fn residuals(
        &self,
        store: &ProfileStore,
        x: &[f64; 6],
        c_px: f64,
        pos_prior: [f64; 2],
    ) -> (DVector<f64>, DMatrix<f64>) {
        let m = self.bearings.len();
        let mut r = DVector::zeros(m + 5);
        let mut j = DMatrix::zeros(m + 5, 6);
        let po = self.prior.orientation;
        let pri = m;
        r[pri] = wrap_deg(x[0] - po.yaw) / self.yaw_sigma;
        j[(pri, 0)] = 1.0 / self.yaw_sigma;
        r[pri + 1] = (x[1] - po.pitch) / self.pitch_sigma;
        j[(pri + 1, 1)] = 1.0 / self.pitch_sigma;
        r[pri + 2] = (x[2] - po.roll) / self.roll_sigma;
        j[(pri + 2, 2)] = 1.0 / self.roll_sigma;
        r[pri + 3] = (x[3] - pos_prior[0]) / self.pos_sigma;
        j[(pri + 3, 3)] = 1.0 / self.pos_sigma;
        r[pri + 4] = (x[4] - pos_prior[1]) / self.pos_sigma;
        j[(pri + 4, 4)] = 1.0 / self.pos_sigma;
        let Some((eye, dz)) = self.eye(store, x) else {
            // Off the store: a flat, large cost so LM steps back.
            for i in 0..m {
                r[i] = 1e3;
            }
            return (r, j);
        };
        let o = [x[0], x[1], x[2]];
        let r0 = rot(o);
        let ff = store.far_field_for(eye, self.bearings.iter().map(|b| az_el(&(r0 * b)).0));
        let rd: Vec<Matrix3<f64>> = (0..3)
            .map(|k| {
                let (mut a, mut b) = (o, o);
                a[k] += ROT_STEP_DEG;
                b[k] -= ROT_STEP_DEG;
                (rot(a) - rot(b)) / (2.0 * ROT_STEP_DEG)
            })
            .collect();
        let k = self.fy / self.sigma_px;
        let c = c_px / self.sigma_px;
        for (i, b) in self.bearings.iter().enumerate() {
            let v = r0 * b;
            let (az, el) = az_el(&v);
            let Some(sky) = store.sky(&ff, az) else {
                continue;
            };
            let (rr, w) = cauchy((el - sky.el) * k, c);
            r[i] = rr;
            // ∂(az, el)/∂v for v = (x, y, z): az = atan2(x, y), el = atan2(z, ρ).
            let rho2 = v.x * v.x + v.y * v.y;
            let rho = rho2.sqrt();
            let n2 = rho2 + v.z * v.z;
            let daz = Vector3::new(v.y / rho2, -v.x / rho2, 0.0);
            let del = Vector3::new(-v.z * v.x / (rho * n2), -v.z * v.y / (rho * n2), rho / n2);
            for (q, m) in rd.iter().enumerate() {
                let dv = m * b;
                j[(i, q)] = w * k * (del.dot(&dv) - sky.grad[3] * daz.dot(&dv));
            }
            let dsz = sky.grad[2];
            j[(i, 3)] = -w * k * (sky.grad[0] + dsz * dz[0]);
            j[(i, 4)] = -w * k * (sky.grad[1] + dsz * dz[1]);
            j[(i, 5)] = -w * k * dsz * dz[2];
        }
        (r, j)
    }

    /// Mean capped misfit (px) at `x`, missing skyline counting as the cap.
    fn score(&self, store: &ProfileStore, x: &[f64; 6]) -> f64 {
        let Some((eye, _)) = self.eye(store, x) else {
            return f64::INFINITY;
        };
        let r0 = rot([x[0], x[1], x[2]]);
        let ff = store.far_field_for(eye, self.bearings.iter().map(|b| az_el(&(r0 * b)).0));
        let sum: f64 = self
            .bearings
            .iter()
            .map(|b| {
                let (az, el) = az_el(&(r0 * b));
                store
                    .sky(&ff, az)
                    .map_or(SCORE_CAP_PX, |s| ((el - s.el) * self.fy).abs().min(SCORE_CAP_PX))
            })
            .sum();
        sum / self.bearings.len().max(1) as f64
    }

    /// Yaw/pitch grid search at a fixed eye (as `solve::orientation_from_skyline`), on the
    /// store's skyline at its bin centres.
    fn orientation_search(
        &self,
        store: &ProfileStore,
        ff: &FarField,
        yaw_half: f64,
        pitch_half: f64,
        step: f64,
    ) -> [f64; 3] {
        let po = self.prior.orientation;
        let r0 = rot([po.yaw, po.pitch, po.roll]);
        let dirs: Vec<(f64, f64)> = self.bearings.iter().map(|b| az_el(&(r0 * b))).collect();
        let sky: Vec<Option<f64>> = (0..store.bins())
            .map(|j| store.sky(ff, store.bin_azimuth(j)).map(|s| s.el))
            .collect();
        let bw = std::f64::consts::TAU / store.opts.bins as f64;
        let a0 = store.bin_azimuth(0);
        let lookup = |az: f64| -> Option<f64> {
            let u = (az - a0).rem_euclid(std::f64::consts::TAU) / bw;
            let i = u.floor() as usize;
            if i + 1 >= sky.len() {
                return None;
            }
            let t = u - i as f64;
            match (sky[i], sky[i + 1]) {
                (Some(a), Some(b)) => Some(a * (1.0 - t) + b * t),
                (a, b) => a.or(b),
            }
        };
        let cap = 1f64.to_radians();
        let (ny, np) = (
            (yaw_half / step).round() as i32,
            (pitch_half / step).round() as i32,
        );
        let mut best = (f64::INFINITY, 0.0, 0.0);
        for iy in -ny..=ny {
            let dyaw = (iy as f64 * step).to_radians();
            let s: Vec<Option<f64>> = dirs.iter().map(|&(az, _)| lookup(az + dyaw)).collect();
            for ip in -np..=np {
                let dp = (ip as f64 * step).to_radians();
                let cost: f64 = dirs
                    .iter()
                    .zip(&s)
                    .map(|(&(_, el), s)| s.map_or(cap, |s| (el + dp - s).abs().min(cap)))
                    .sum();
                if cost < best.0 {
                    best = (cost, iy as f64 * step, ip as f64 * step);
                }
            }
        }
        [po.yaw + best.1, po.pitch + best.2, po.roll]
    }

    /// Annealed LM from `x` in `store`; returns the solution and the number of evaluations.
    fn solve(
        &self,
        store: &ProfileStore,
        x: [f64; 6],
        stages: &[f64],
        pos_prior: [f64; 2],
        lm_opts: &LmOptions,
    ) -> (State, usize) {
        let mut x = x;
        let evals = std::cell::Cell::new(0usize);
        for &c in stages {
            let out = lm::minimize_with_jacobian(
                |v: &DVector<f64>| {
                    evals.set(evals.get() + 1);
                    let xs = [v[0], v[1], v[2], v[3], v[4], v[5]];
                    self.residuals(store, &xs, c, pos_prior)
                },
                DVector::from_column_slice(&x),
                lm_opts,
            );
            x = [out.x[0], out.x[1], out.x[2], out.x[3], out.x[4], out.x[5]];
            x[5] = x[5].clamp(MIN_AGL_M.ln(), self.agl_max.ln());
        }
        (State { x }, evals.get())
    }
}

/// East/north offset (m) of `p` from `site` in the store's plane (azimuthal equidistant).
fn plane_offset(site: LonLatAlt, p: LonLatAlt) -> [f64; 2] {
    let v = EnuFrame::new(site).geodetic_to_enu(LonLatAlt::new(p.lon, p.lat, site.alt));
    [v.x, v.y]
}

/// Position of plane offset (e, n) from `site`.
fn plane_point(site: LonLatAlt, k: f64, e: f64, n: f64) -> (f64, f64) {
    if e == 0.0 && n == 0.0 {
        return (site.lon, site.lat);
    }
    LocalSphere::new(site, k).destination(e.atan2(n), e.hypot(n))
}

/// Searches position, height and orientation from stored profiles (see the module docs).
pub fn search_profile(
    input: &AltitudeInput<'_>,
    opts: &ProfileSearchOptions,
) -> Result<ProfileSearchResult, MonoplotError> {
    let prior = input.prior;
    let p = prior.position;
    input
        .terrain
        .elevation(p.lon, p.lat)
        .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let bearings: Vec<Vector3<f64>> = {
        let n = input.solve.skyline_max_points;
        let sk = input.skyline;
        let pts: Vec<[f64; 2]> = if sk.len() <= n {
            sk.to_vec()
        } else {
            (0..n).map(|i| sk[i * sk.len() / n]).collect()
        };
        pts.iter()
            .map(|&px| {
                let (x, y) = prior.intrinsics.from_pixel(px);
                Vector3::new(x, y, 1.0).normalize()
            })
            .collect()
    };
    let prob = Problem {
        prior,
        bearings,
        fy: prior.intrinsics.fy,
        sigma_px: input.solve.skyline_sigma_px,
        yaw_sigma: input.sigma.yaw_deg,
        pitch_sigma: input.sigma.pitch_deg,
        roll_sigma: input.sigma.roll_deg,
        pos_sigma: opts.radius_m.max(input.sigma.horizontal_m),
        agl_max: opts.agl_max_m,
    };
    let search = input.solve.yaw_search_deg + 3.0;
    let sector = (search < 180.0)
        .then(|| camera_sector(prior, search.to_radians()))
        .flatten();
    let store_opts = |coarse: f64, valid: f64| {
        let h = HorizonOptions {
            sector,
            bins: (input.horizon.bins as f64 / coarse).ceil() as usize,
            rel_step: input.horizon.rel_step * coarse,
            ..*input.horizon
        };
        ProfileOptions::from_horizon(&h, valid, (MIN_AGL_M, opts.agl_max_m))
    };
    let k = prior.refraction_k;
    let frame = EnuFrame::new(p);
    let mut stores = 0usize;
    let mut build_ms = 0.0;
    let mut max_bytes = 0usize;
    let mut evals = 0usize;
    let mut build = |lon: f64, lat: f64, coarse: f64, valid: f64| {
        let s = ProfileStore::build(input.terrain, lon, lat, k, &store_opts(coarse, valid))?;
        stores += 1;
        build_ms += s.stats.build_ms;
        max_bytes = max_bytes.max(s.stats.memory_bytes);
        Some(s)
    };

    // Start sites: the prior and a ring around it.
    let mut sites = vec![(p.lon, p.lat)];
    for i in 0..opts.ring_sites {
        let a = i as f64 * std::f64::consts::TAU / opts.ring_sites as f64;
        let d = opts.ring_frac * opts.radius_m;
        let q = frame.enu_to_geodetic(&Vector3::new(d * a.sin(), d * a.cos(), 0.0));
        sites.push((q.lon, q.lat));
    }

    let yaw_half = input.solve.yaw_search_deg.min(180.0);
    let mut trials = Vec::new();
    // Best: (score, state, store index); stores are kept for the final check.
    let mut best: Option<(f64, State, LonLatAlt)> = None;
    for (lon, lat) in sites {
        let Some(store) = build(lon, lat, opts.coarse, opts.valid_radius_m) else {
            continue;
        };
        let pos_prior = plane_offset(store.site, p);
        for &h0 in &opts.start_heights_agl {
            let x0 = [0.0, 0.0, 0.0, 0.0, 0.0, h0.max(MIN_AGL_M).ln()];
            let Some((eye, _)) = prob.eye(&store, &x0) else {
                continue;
            };
            let ff = store.far_field(eye);
            let o = prob.orientation_search(
                &store,
                &ff,
                yaw_half,
                input.solve.pitch_search_deg,
                input.solve.search_step_deg,
            );
            let x0 = [o[0], o[1], o[2], 0.0, 0.0, x0[5]];
            let (st, n) = prob.solve(&store, x0, &opts.anneal_px, pos_prior, &opts.lm);
            evals += n;
            let score = prob.score(&store, &st.x);
            let off = |e: f64, n: f64| {
                let (lo, la) = plane_point(store.site, k, e, n);
                plane_offset(p, LonLatAlt::new(lo, la, 0.0))
            };
            trials.push(ProfileTrial {
                start_en_m: off(0.0, 0.0),
                start_agl_m: h0,
                en_m: off(st.x[3], st.x[4]),
                agl_m: st.x[5].exp(),
                score_px: score,
            });
            if best.as_ref().is_none_or(|b| score < b.0) {
                best = Some((score, st, store.site));
            }
        }
    }
    let (_, mut st, mut site) = best.ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;

    // Final: a full-resolution store centred on the winner, re-centred while the solution
    // leaves its valid range, with the narrowest kernel stage.
    let final_stage = [*opts.anneal_px.last().unwrap_or(&4.0)];
    let valid_final = (0.5 * opts.valid_radius_m).max(150.0);
    let mut result = None;
    for round in 0..=opts.max_rebuilds {
        let (lon, lat) = plane_point(site, k, st.x[3], st.x[4]);
        let Some(store) = build(lon, lat, 1.0, valid_final) else {
            break;
        };
        let pos_prior = plane_offset(store.site, p);
        let x0 = [st.x[0], st.x[1], st.x[2], 0.0, 0.0, st.x[5]];
        let (s2, n) = prob.solve(&store, x0, &final_stage, pos_prior, &opts.lm);
        evals += n;
        let score = prob.score(&store, &s2.x);
        st = s2;
        site = store.site;
        result = Some((store, score));
        let moved = st.x[3].hypot(st.x[4]);
        if moved <= valid_final || round == opts.max_rebuilds {
            break;
        }
    }
    let (store, score) = result.ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let (eye, _) = prob
        .eye(&store, &st.x)
        .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let (lon, lat) = plane_point(site, k, eye[0], eye[1]);
    let ground = eye[2] - st.x[5].clamp(MIN_AGL_M.ln(), opts.agl_max_m.ln()).exp();
    let camera = prior.with_pose(
        LonLatAlt::new(lon, lat, eye[2]),
        Orientation::new(st.x[0].rem_euclid(360.0), st.x[1], st.x[2]),
    );
    Ok(ProfileSearchResult {
        camera,
        agl_m: eye[2] - ground,
        score_px: score,
        trials,
        stores,
        build_ms,
        max_store_bytes: max_bytes,
        evals,
    })
}
