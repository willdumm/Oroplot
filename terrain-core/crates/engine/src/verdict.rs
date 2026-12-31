//! Whether the result of a solve is to be trusted: a code and the numbers behind it. The words
//! are the app's.

use monoplot::ridgehint::HintFit;
use serde_json::{json, Value};

/// A control point is missed when it is off by more than this many of its σ, and this far (px).
const POINT_SIGMAS: f64 = 5.0;
const POINT_PX: f64 = 10.0;
/// A ridge fits its stroke with at least this many samples paired, at most this far off (px).
const RIDGE_PAIRS: usize = 3;
const RIDGE_PX: f64 = 25.0;
/// Largest misfit (px, at the working size) of a solution to trust.
const MISFIT_PX: f64 = 8.0;
/// Least share of the control points that a solution to trust keeps.
const KEPT_SHARE: f64 = 0.5;

/// What tells how good a `solve` is.
pub struct Fit<'a> {
    pub misfit_px: Option<f64>,
    /// Control points given, and those kept.
    pub control: usize,
    pub inliers: usize,
    /// Each control point's misfit and its σ (px); infinite behind the camera.
    pub points: &'a [(f64, f64)],
    /// Each ridge hint's fit, and whether their pairing settled.
    pub ridges: Option<(&'a [HintFit], bool)>,
}

/// `{low, code, …}`, the most telling reason first:
/// `ridges_off` (`ridges`: their indices) usually means that the wrong ridge was matched;
/// `ridges_unsettled`; `points_missed` (`points`: `{index, px, sigma_px}`, `px` null behind the
/// camera) a wrong place or a wrong point; `loose` a large misfit or few points kept; else `ok`.
pub fn of_solve(fit: &Fit) -> Value {
    if let Some((hints, settled)) = fit.ridges {
        let off: Vec<usize> = (0..hints.len())
            .filter(|&i| hints[i].paired < RIDGE_PAIRS || hints[i].rms_px > RIDGE_PX)
            .collect();
        if !off.is_empty() {
            return json!({ "low": true, "code": "ridges_off", "ridges": off });
        }
        if !settled {
            return json!({ "low": true, "code": "ridges_unsettled" });
        }
    }
    let missed: Vec<Value> = fit
        .points
        .iter()
        .enumerate()
        .filter(|(_, &(px, sigma))| px > POINT_SIGMAS * sigma && px > POINT_PX)
        .map(|(i, &(px, sigma))| json!({ "index": i, "px": px, "sigma_px": sigma }))
        .collect();
    if !missed.is_empty() {
        return json!({ "low": true, "code": "points_missed", "points": missed });
    }
    let few = fit.control > 0 && (fit.inliers as f64) < KEPT_SHARE * fit.control as f64;
    if few || fit.misfit_px.is_some_and(|m| m > MISFIT_PX) {
        return json!({ "low": true, "code": "loose" });
    }
    json!({ "low": false, "code": "ok" })
}

/// Another heading rivals the best one when it is this far from it (degrees) at a cost below
/// this many times the best.
const RIVAL_DEG: f64 = 15.0;
const RIVAL_COST: f64 = 1.3;
/// A scale within this share of an end of its range was held by the range.
const RANGE_MARGIN: f64 = 0.02;

/// The verdict on a solve from motion. `solutions` are best first; `scale` names the one of their
/// numbers that sets the scene's scale, plausible within `range`; `cost_max` is the highest cost
/// of a solution to trust. The codes: `rival_heading` (`yaw`: the other one), `poor_fit`,
/// `range_end` (the scale was not found from the terrain), `ok`.
pub fn of_motion(solutions: &[Value], scale: &str, range: (f64, f64), cost_max: f64) -> Value {
    let num = |s: &Value, k: &str| s[k].as_f64().unwrap_or(f64::NAN);
    let Some(best) = solutions.first() else {
        return json!({ "low": true, "code": "poor_fit" });
    };
    let (cost, yaw, size) = (num(best, "cost"), num(best, "yaw"), num(best, scale));
    let turn = |s: &Value| ((num(s, "yaw") - yaw + 180.0).rem_euclid(360.0) - 180.0).abs();
    if let Some(rival) = solutions
        .iter()
        .find(|s| turn(s) > RIVAL_DEG && num(s, "cost") < RIVAL_COST * cost)
    {
        return json!({ "low": true, "code": "rival_heading", "yaw": rival["yaw"] });
    }
    if cost > cost_max {
        return json!({ "low": true, "code": "poor_fit" });
    }
    if size < range.0 * (1.0 + RANGE_MARGIN) || size > range.1 * (1.0 - RANGE_MARGIN) {
        return json!({ "low": true, "code": "range_end" });
    }
    json!({ "low": false, "code": "ok" })
}

#[cfg(test)]
mod tests {
    use super::*;

    const GOOD: Fit = Fit {
        misfit_px: Some(3.0),
        control: 4,
        inliers: 4,
        points: &[],
        ridges: None,
    };

    fn code(v: Value) -> String {
        assert_eq!(v["low"], json!(v["code"] != "ok"), "{v}");
        v["code"].as_str().unwrap().to_owned()
    }

    fn hint(paired: usize, rms_px: f64) -> HintFit {
        HintFit {
            samples: 10,
            paired,
            rms_px,
        }
    }

    #[test]
    fn a_loose_fit_has_a_large_misfit_or_drops_most_points() {
        let of = |f: Fit| code(of_solve(&f));
        assert_eq!(of(GOOD), "ok");
        assert_eq!(of(Fit { misfit_px: Some(8.1), ..GOOD }), "loose");
        assert_eq!(of(Fit { misfit_px: None, ..GOOD }), "ok");
        assert_eq!(of(Fit { inliers: 2, ..GOOD }), "ok");
        assert_eq!(of(Fit { inliers: 1, ..GOOD }), "loose");
        // Without control points the inliers are skyline points.
        assert_eq!(of(Fit { control: 0, inliers: 0, ..GOOD }), "ok");
    }

    #[test]
    fn a_missed_point_is_named_with_its_numbers() {
        let points = [(9.0, 1.0), (30.0, 7.0), (30.0, 5.0), (f64::INFINITY, 5.0)];
        let v = of_solve(&Fit { points: &points, ..GOOD });
        assert_eq!(
            v["points"],
            json!([{"index": 2, "px": 30.0, "sigma_px": 5.0},
                   {"index": 3, "px": null, "sigma_px": 5.0}])
        );
        assert_eq!(code(v), "points_missed");
    }

    #[test]
    fn a_ridge_off_its_stroke_comes_first() {
        let points = [(30.0, 1.0)];
        let fits = [hint(9, 4.0), hint(2, 0.0), hint(9, 26.0)];
        let of = |hints, settled| {
            of_solve(&Fit { ridges: Some((hints, settled)), points: &points, ..GOOD })
        };
        let v = of(&fits, false);
        assert_eq!(v["ridges"], json!([1, 2]));
        assert_eq!(code(v), "ridges_off");
        assert_eq!(code(of(&fits[..1], false)), "ridges_unsettled");
        assert_eq!(code(of(&fits[..1], true)), "points_missed");
    }

    #[test]
    fn a_motion_solve_is_doubted_for_a_rival_a_cost_or_a_range_end() {
        let s = |cost: f64, yaw: f64, speed: f64| json!({"cost": cost, "yaw": yaw, "speed": speed});
        let of = |list: &[Value]| of_motion(list, "speed", (35.0, 75.0), 70.0);
        // Headings either side of north are close to each other.
        assert_eq!(code(of(&[s(10.0, 355.0, 50.0), s(11.0, 5.0, 50.0)])), "ok");
        assert_eq!(code(of(&[s(10.0, 355.0, 50.0), s(14.0, 90.0, 50.0)])), "ok");
        let v = of(&[s(10.0, 355.0, 50.0), s(12.0, 90.0, 50.0)]);
        assert_eq!(v["yaw"], json!(90.0));
        assert_eq!(code(v), "rival_heading");
        assert_eq!(code(of(&[s(71.0, 0.0, 35.0)])), "poor_fit");
        assert_eq!(code(of(&[s(10.0, 0.0, 35.5)])), "range_end");
        assert_eq!(code(of(&[s(10.0, 0.0, 74.0)])), "range_end");
        assert_eq!(code(of(&[])), "poor_fit");
    }
}
