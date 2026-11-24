//! Combined pose search: the annealed coarse-to-fine solve of [`crate::anneal`] with every
//! render from the skyline-only renderer ([`crate::skyline_fast`]), returning a ranked set
//! of distinct places instead of one winner.
//!
//! From altitude several places a kilometre apart can fit a skyline equally well (see
//! docs/experiments/anneal.md and vote.md), so a single winner hides an ambiguity the
//! skyline cannot resolve. Here every polished candidate is kept, candidates that are the
//! same place are merged, and each place is weighted by its likelihood relative to the
//! best:
//!
//! - Per observed point the image-plane normal misfit r is scored with a Student-t
//!   deviance, (ν + 1)·ln(1 + r²/(ν σ²)) with ν = [`STUDENT_NU`]: quadratic (r²/σ²) for
//!   inliers like a Gaussian, logarithmic for the outlier columns a skyline detector
//!   produces.
//! - σ is the noise of the best place's residuals (1.4826 × their median absolute value).
//! - Neighbouring residuals are correlated (the rendered and observed skylines differ
//!   smoothly), so the deviance difference is scaled by n_eff / n = (1 − ρ₁)/(1 + ρ₁),
//!   with ρ₁ the lag-1 autocorrelation of the best place's residuals (an AR(1) model).
//! - Δ = that scaled deviance difference is a log-likelihood-ratio statistic (×2). A place
//!   is kept when Δ ≤ [`ComboOptions::max_delta`] (default 9.21, the 99% point of χ² with
//!   2 degrees of freedom: the alternatives differ mainly in horizontal position), and
//!   weighted by exp(−Δ / 2T), normalised (T = [`ComboOptions::temperature`], 1 unless
//!   calibrated).
//!
//! [`rerank_with_control`] then uses one control point (a pixel ↔ map point): each
//! place's reprojection error adds (e / σ)² to its Δ, and the best two are re-solved with
//! the point.

use crate::altitude::{AltitudeInput, MIN_AGL_M};
use crate::anneal::{search_anneal, AnnealOptions, AnnealResult, Finalist};
use crate::camera::{az_el, Camera};
use crate::horizon::{self, HorizonOptions};
use crate::solve::{self, ControlPoint, PoseSigma, PositionMode, SolveInput, SolveOptions};
use crate::MonoplotError;
use geo_util::EnuFrame;

/// Degrees of freedom of the Student-t residual model.
pub const STUDENT_NU: f64 = 4.0;
/// Floor on the residual σ (px).
const MIN_SIGMA_PX: f64 = 0.5;
/// Residuals beyond this many σ are left out of the autocorrelation estimate.
const RHO_CLIP_SIGMA: f64 = 3.0;
/// Pixel σ of a control point used in the search (a click).
const CLICK_SIGMA_PX: f64 = 2.0;

#[derive(Debug, Clone)]
pub struct ComboOptions {
    pub anneal: AnnealOptions,
    /// Two finalists are one place when they are this close horizontally (m), their heights
    /// within max(5 m, 10%) and their yaws within 1° (the bench's success criterion).
    pub merge_m: f64,
    /// Places with Δ above this are dropped from the set.
    pub max_delta: f64,
    /// Weight temperature: w ∝ exp(−Δ / 2T).
    pub temperature: f64,
}

impl Default for ComboOptions {
    fn default() -> Self {
        Self {
            anneal: AnnealOptions {
                fast: true,
                polish_all_full: true,
                polish_candidates: 3,
                polish_stack: 4,
                ..AnnealOptions::default()
            },
            merge_m: 30.0,
            max_delta: 9.21,
            temperature: 1.0,
        }
    }
}

/// One distinct place of the set.
#[derive(Debug, Clone)]
pub struct Place {
    pub camera: Camera,
    pub agl_m: f64,
    /// Mean capped vertical misfit (px).
    pub score_px: f64,
    /// Scaled deviance above the best place (0 for the best).
    pub delta: f64,
    /// Relative weight (the set's weights sum to 1).
    pub weight: f64,
    /// Calibrated probability that this place is the true one: `weight` × [`ComboResult::found`].
    pub prob: f64,
}

#[derive(Debug, Clone)]
pub struct ComboResult {
    /// Distinct places, best first, all within the score tolerance.
    pub places: Vec<Place>,
    /// Index of the best place (always 0; kept for API clarity).
    pub best: usize,
    /// Residual σ (px) and n_eff / n of the likelihood.
    pub sigma_px: f64,
    pub neff_factor: f64,
    /// Finalists before merging and the tolerance cut.
    pub finalists: usize,
    /// Calibrated probability that some place of the set is the true one
    /// ([`found_probability`]); the rest of the probability is "somewhere not found".
    pub found: f64,
    pub search: AnnealResult,
}

/// Searches position, height and orientation and returns the ranked set of places.
pub fn search_combo(
    input: &AltitudeInput<'_>,
    opts: &ComboOptions,
) -> Result<ComboResult, MonoplotError> {
    let search = search_anneal(input, &opts.anneal)?;
    let (mut places, sigma_px, neff_factor) = place_set(&search.finalists, opts);
    let found = found_probability(&places);
    for p in &mut places {
        p.prob = p.weight * found;
    }
    Ok(ComboResult {
        places,
        best: 0,
        sigma_px,
        neff_factor,
        finalists: search.finalists.len(),
        found,
        search,
    })
}

/// Probability that the set holds the true place, by the best place's height above the
/// ground (< 30 m, 30–300 m, ≥ 300 m) and whether the set has one place or several.
/// Fitted on `bench-pose --suite synth-air --split dev` (docs/experiments/combo.md):
/// the likelihood weights only rank places that were found, and a set with several
/// near-equal places is itself the sign that the skyline does not pin the place down.
pub const FOUND_TABLE: [[f64; 3]; 2] = [
    // One place.
    [0.78, 0.74, 0.43],
    // Several places.
    [0.09, 0.09, 0.09],
];

/// [`FOUND_TABLE`] for a set (0 when empty).
pub fn found_probability(places: &[Place]) -> f64 {
    let Some(best) = places.first() else {
        return 0.0;
    };
    let band = if best.agl_m < 30.0 {
        0
    } else if best.agl_m < 300.0 {
        1
    } else {
        2
    };
    FOUND_TABLE[usize::from(places.len() > 1)][band]
}

/// Student-t deviance of one residual.
pub(crate) fn deviance(r: f64, sigma: f64) -> f64 {
    let r = if r.is_finite() {
        r
    } else {
        // No rendered skyline: as an outlier at the score cap.
        crate::anneal::SCORE_CAP_PX
    };
    (STUDENT_NU + 1.0) * (r * r / (STUDENT_NU * sigma * sigma)).ln_1p()
}

/// Robust residual σ (px): 1.4826 × median |r| over finite residuals.
pub fn residual_sigma(r: &[f64]) -> f64 {
    let mut a: Vec<f64> = r.iter().filter(|v| v.is_finite()).map(|v| v.abs()).collect();
    if a.is_empty() {
        return 1.0;
    }
    a.sort_by(f64::total_cmp);
    (1.4826 * a[a.len() / 2]).max(MIN_SIGMA_PX)
}

/// n_eff / n of an AR(1) series with the lag-1 autocorrelation of `r` (inliers only).
pub fn neff_factor(r: &[f64], sigma: f64) -> f64 {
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

/// Whether two cameras are the same place (the bench's success criterion between them).
fn same_place(a: &Finalist, b: &Finalist, merge_m: f64) -> bool {
    let d = EnuFrame::new(a.camera.position).geodetic_to_enu(b.camera.position);
    let dh = (a.camera.position.alt - b.camera.position.alt).abs();
    d.x.hypot(d.y) < merge_m
        && dh < (0.1 * a.agl_m.min(b.agl_m)).max(5.0)
        && horizon::angle_between(
            a.camera.orientation.yaw.to_radians(),
            b.camera.orientation.yaw.to_radians(),
        ) < 1f64.to_radians()
}

/// Merges `finalists` (best first) into distinct places, scores them against the best and
/// keeps those within the tolerance. Returns the places, σ and n_eff / n.
pub fn place_set(finalists: &[Finalist], opts: &ComboOptions) -> (Vec<Place>, f64, f64) {
    let mut distinct: Vec<&Finalist> = Vec::new();
    for f in finalists {
        if !distinct.iter().any(|d| same_place(d, f, opts.merge_m)) {
            distinct.push(f);
        }
    }
    let Some(best) = distinct.first() else {
        return (Vec::new(), 1.0, 1.0);
    };
    let normal = |f: &Finalist| -> Vec<f64> { f.misfits.iter().map(|m| m[1]).collect() };
    let r0 = normal(best);
    let sigma = residual_sigma(&r0);
    let factor = neff_factor(&r0, sigma);
    let dev = |r: &[f64]| r.iter().map(|&v| deviance(v, sigma)).sum::<f64>();
    // A control point used in the search adds its own (independent) deviance.
    let ctrl = |f: &Finalist| {
        f.control_px
            .map_or(0.0, |e| 2.0 * deviance(e / std::f64::consts::SQRT_2, CLICK_SIGMA_PX))
    };
    let mut places: Vec<Place> = distinct
        .iter()
        .map(|f| {
            let r = normal(f);
            Place {
                camera: f.camera.clone(),
                agl_m: f.agl_m,
                score_px: f.score_px,
                delta: dev(&r) * factor + ctrl(f),
                weight: 0.0,
                prob: 0.0,
            }
        })
        .collect();
    let d0 = places.iter().map(|p| p.delta).fold(f64::INFINITY, f64::min);
    for p in &mut places {
        p.delta -= d0;
    }
    places.retain(|p| p.delta <= opts.max_delta);
    places.sort_by(|a, b| a.delta.total_cmp(&b.delta));
    normalise(&mut places, opts.temperature);
    (places, sigma, factor)
}

fn normalise(places: &mut [Place], temperature: f64) {
    let t = temperature.max(1e-6);
    let w: Vec<f64> = places.iter().map(|p| (-p.delta / (2.0 * t)).exp()).collect();
    let s: f64 = w.iter().sum();
    for (p, w) in places.iter_mut().zip(w) {
        p.weight = w / s;
    }
}

/// The set re-ranked by one control point, and the winner re-solved with it.
#[derive(Debug, Clone)]
pub struct ControlRerank {
    /// Index into the input places of the re-ranked best, before re-solving.
    pub picked: usize,
    /// Reprojection error (px) of the control point at each place, as found.
    pub errors_px: Vec<f64>,
    /// The re-solved winner and its control-point error (px).
    pub camera: Camera,
    pub agl_m: f64,
    pub error_px: f64,
    /// Places re-solved.
    pub solves: usize,
}

/// σ (px) of a control point's reprojection error at a place found without it: the click
/// noise plus the place's own pose error.
pub const CONTROL_SIGMA_PX: f64 = 5.0;
/// Places re-solved with the control point.
pub const CONTROL_SOLVES: usize = 2;

/// Reprojection error (px) of `c` in `cam` (a large value when behind the camera).
fn control_error(cam: &Camera, c: &ControlPoint) -> f64 {
    cam.project(c.world)
        .map_or(1e4, |p| (p[0] - c.px[0]).hypot(p[1] - c.px[1]))
}

/// Re-ranks `res.places` with one control point and re-solves the best
/// [`CONTROL_SOLVES`] with it (skyline and control point together, position free).
pub fn rerank_with_control(
    input: &AltitudeInput<'_>,
    res: &ComboResult,
    control: &ControlPoint,
    sigma_ctrl_px: f64,
) -> Option<ControlRerank> {
    if res.places.is_empty() {
        return None;
    }
    let errors: Vec<f64> = res
        .places
        .iter()
        .map(|p| control_error(&p.camera, control))
        .collect();
    let total = |delta: f64, e: f64| delta + (e / sigma_ctrl_px).powi(2);
    let mut order: Vec<usize> = (0..res.places.len()).collect();
    order.sort_by(|&a, &b| {
        total(res.places[a].delta, errors[a]).total_cmp(&total(res.places[b].delta, errors[b]))
    });
    let picked = order[0];
    let sigma = res.sigma_px;
    let f = res.neff_factor;
    // Each of the best CONTROL_SOLVES places competes as found and re-solved with the
    // point; all are scored the same way, against an exact render at their own pose.
    let mut best: Option<(f64, Camera, f64, f64)> = None;
    let mut solves = 0;
    let consider = |cam: Camera, agl: f64, best: &mut Option<(f64, Camera, f64, f64)>| {
        let Some(sky) = exact_vertical(input, &cam, agl) else {
            return;
        };
        let e = control_error(&cam, control);
        let t = sky.iter().map(|&v| deviance(v, sigma)).sum::<f64>() * f
            + (e.min(1e3) / sigma_ctrl_px).powi(2);
        if best.as_ref().is_none_or(|b| t < b.0) {
            *best = Some((t, cam, agl, e));
        }
    };
    for &k in order.iter().take(CONTROL_SOLVES) {
        let p = &res.places[k];
        consider(p.camera.clone(), p.agl_m, &mut best);
        if let Some((cam, agl)) = resolve_with_control(input, p, control) {
            solves += 1;
            consider(cam, agl, &mut best);
        }
    }
    let (_, camera, agl_m, error_px) = best.unwrap_or_else(|| {
        let p = &res.places[picked];
        (0.0, p.camera.clone(), p.agl_m, errors[picked])
    });
    Some(ControlRerank {
        picked,
        errors_px: errors,
        camera,
        agl_m,
        error_px,
        solves,
    })
}

/// Vertical skyline misfits (px, NaN = no skyline) of `cam` against an exact skyline-only
/// render at its position.
fn exact_vertical(input: &AltitudeInput<'_>, cam: &Camera, agl: f64) -> Option<Vec<f64>> {
    let search = input.solve.yaw_search_deg.min(10.0) + 3.0;
    let opts = HorizonOptions {
        sector: horizon::camera_sector(cam, search.to_radians()),
        ..input.horizon.reach_for_height(agl)
    };
    let pano =
        crate::skyline_fast::render_skyline(input.terrain, cam.position, cam.refraction_k, &opts);
    let n = input.skyline.len().min(input.solve.skyline_max_points);
    if n == 0 {
        return None;
    }
    Some(
        (0..n)
            .map(|i| {
                let px = input.skyline[i * input.skyline.len() / n];
                let (az, el) = az_el(&cam.pixel_to_enu_dir(px));
                pano.skyline_el(az)
                    .map_or(f64::NAN, |s| (el - s) * cam.intrinsics.fy)
            })
            .collect(),
    )
}

/// Solves skyline + control point from place `p` against a full-resolution skyline-only
/// panorama rendered there. Returns the camera and its height above the ground.
fn resolve_with_control(
    input: &AltitudeInput<'_>,
    p: &Place,
    control: &ControlPoint,
) -> Option<(Camera, f64)> {
    let pos = p.camera.position;
    let ground = input.terrain.elevation(pos.lon, pos.lat)?;
    let search = input.solve.yaw_search_deg.min(10.0) + 3.0;
    let opts = HorizonOptions {
        sector: horizon::camera_sector(&p.camera, search.to_radians()),
        ..input.horizon.reach_for_height(p.agl_m)
    };
    let pano = crate::skyline_fast::render_skyline(
        input.terrain,
        pos,
        p.camera.refraction_k,
        &opts,
    );
    let sigma = PoseSigma {
        horizontal_m: 100.0,
        vertical_m: (0.3 * p.agl_m).max(5.0),
        ..input.sigma
    };
    let controls = [*control];
    let solve_input = SolveInput {
        prior: &p.camera,
        sigma,
        control: &controls,
        skyline: input.skyline,
        panorama: Some(&pano),
    };
    let solve_opts = SolveOptions {
        position: PositionMode::Free,
        ..*input.solve
    };
    let solved = solve::solve(&solve_input, Some(&p.camera), &solve_opts);
    let q = solved.camera.position;
    let g = input.terrain.elevation(q.lon, q.lat).unwrap_or(ground);
    let alt = q.alt.max(g + MIN_AGL_M);
    let cam = solved.camera.with_pose(
        geo_util::LonLatAlt::new(q.lon, q.lat, alt),
        solved.camera.orientation,
    );
    Some((cam, alt - g))
}

#[cfg(test)]
mod tests {
    use super::*;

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
            x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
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
        assert_eq!(deviance(f64::NAN, 1.0), deviance(crate::anneal::SCORE_CAP_PX, 1.0));
    }

    #[test]
    fn weights_follow_the_likelihood_ratio() {
        let opts = ComboOptions::default();
        let mut places: Vec<Place> = [0.0, 2.0, 4.0]
            .iter()
            .map(|&d| Place {
                camera: Camera::new(
                    geo_util::LonLatAlt::new(8.0, 46.0, 1000.0),
                    crate::Orientation::new(0.0, 0.0, 0.0),
                    crate::Intrinsics::pinhole(800.0, 800.0, 400.0, 300.0),
                    800,
                    600,
                ),
                agl_m: 10.0,
                score_px: 1.0,
                delta: d,
                weight: 0.0,
                prob: 0.0,
            })
            .collect();
        normalise(&mut places, opts.temperature);
        let s: f64 = places.iter().map(|p| p.weight).sum();
        assert!((s - 1.0).abs() < 1e-12);
        // exp(−Δ/2): each step of 2 in Δ is a factor e.
        assert!((places[0].weight / places[1].weight - std::f64::consts::E).abs() < 1e-9);
    }
}
