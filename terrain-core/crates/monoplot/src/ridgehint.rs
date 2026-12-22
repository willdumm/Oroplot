//! Near-ridge hints: a ridgeline drawn over the photo (one run of [`Panorama::ridge_runs`] at
//! the current pose) dragged onto the edge the photo shows. Each stroke sample becomes a
//! control point paired with the ridge sample in the same image column; its map uncertainty
//! is an ellipse long along the ridge (the pairing is only as good as the current pose, and a
//! silhouette slides along its crest) and short across it, so [`crate::ctrl::solve_ctrl`]
//! takes from it the across-ridge information only.
//!
//! Pairing once, at a pose that is wrong, leaves the ridge's curvature in the pairs (tens of
//! pixels across the ridge at the true pose), so [`solve_with_ridges`] repeats it: the
//! ridge's world points stay fixed, are re-projected at each solved pose, re-paired with the
//! stroke and solved again (an ICP loop), until the pose stops moving. A stroke that a round
//! left beside its ridge (hardly a column in common) is paired as if slid back over it:
//! left out, it would no longer hold the pose, and a wrong pose could shed it for good.

use crate::camera::{az_el_to_enu, Camera};
use crate::ctrl::{solve_ctrl, CtrlInput, CtrlOptions, CtrlResult};
use crate::horizon::{Panorama, RidgePoint};
use crate::solve::{ControlPoint, MapEllipse};
use crate::MonoplotError;
use geo_util::{EnuFrame, LonLatAlt};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy)]
pub struct RidgeHintOptions {
    /// Map σ (m) along the ridge.
    pub sigma_along_m: f64,
    /// Map σ (m) across the ridge: about a cell of a z13 DEM. Much larger, and a near ridge
    /// (30 m is 70 px at 0.7 km) hardly holds the pose: it drifts from round to round.
    pub sigma_across_m: f64,
    /// Image spacing (px) of the control points along the stroke.
    pub spacing_px: f64,
    /// Most pair-and-solve rounds of [`solve_with_ridges`].
    pub max_rounds: usize,
    /// [`solve_with_ridges`] stops once a round moves the camera less than this (m).
    pub converged_m: f64,
}

impl Default for RidgeHintOptions {
    fn default() -> Self {
        Self {
            sigma_along_m: 300.0,
            sigma_across_m: 10.0,
            spacing_px: 40.0,
            max_rounds: 20,
            converged_m: 3.0,
        }
    }
}

/// A ridge point as `cam` sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RidgeSample {
    pub px: [f64; 2],
    pub world: LonLatAlt,
    /// Map bearing (°, clockwise from north) of the ridge here.
    pub bearing_deg: f64,
}

/// A near-ridge hint: a ridge's world points (in run order) and the photo stroke (px) it
/// was dragged onto.
#[derive(Debug, Clone, PartialEq)]
pub struct RidgeHint {
    pub ridge: Vec<LonLatAlt>,
    pub stroke: Vec<[f64; 2]>,
}

/// How a hint's ridge lies on its stroke at a pose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HintFit {
    /// Stroke samples (every [`RidgeHintOptions::spacing_px`]).
    pub samples: usize,
    /// Those with the ridge in their image column.
    pub paired: usize,
    /// RMS vertical distance (px) of the paired ones from the ridge (0 when none is).
    pub rms_px: f64,
}

/// Result of [`solve_with_ridges`].
#[derive(Debug, Clone)]
pub struct RidgeSolve {
    pub result: CtrlResult,
    /// The ridge control points of the returned round.
    pub control: Vec<ControlPoint>,
    /// How each hint fits at the returned pose.
    pub fits: Vec<HintFit>,
    pub rounds: usize,
    /// The pose stopped moving; otherwise it is the best-fitting of the rounds.
    pub converged: bool,
}

/// Fewest pairs of a stroke with its ridge; with fewer the stroke is slid over it.
const MIN_PAIRS: usize = 3;
/// Misfit cap (px) of a stroke sample in the choice of round; an unpaired one counts as this.
const FIT_CAP_PX: f64 = 20.0;

/// World points of a ridge run of `pano`, in run order.
pub fn ridge_world_points(pano: &Panorama, run: &[RidgePoint]) -> Vec<LonLatAlt> {
    run.iter().filter_map(|p| pano.ridge_world(p)).collect()
}

/// The points of a ridge run that `cam` sees in frame, with their pixels, world positions
/// and the ridge's map bearing (from the neighbouring points).
pub fn ridge_samples(cam: &Camera, pano: &Panorama, run: &[RidgePoint]) -> Vec<RidgeSample> {
    project_ridge(cam, &ridge_world_points(pano, run))
}

/// The points of a ridge (world points in run order) that `cam` sees in frame, with their
/// pixels and the ridge's map bearing (from the neighbouring points).
pub fn project_ridge(cam: &Camera, world: &[LonLatAlt]) -> Vec<RidgeSample> {
    project_points(cam, world, |p| cam.in_frame(p))
}

fn project_points(cam: &Camera, world: &[LonLatAlt], keep: impl Fn([f64; 2]) -> bool) -> Vec<RidgeSample> {
    (0..world.len())
        .filter_map(|i| {
            let px = cam.project(world[i]).filter(|&p| keep(p))?;
            let (a, b) = (world[i.saturating_sub(1)], world[(i + 1).min(world.len() - 1)]);
            let v = EnuFrame::new(a).geodetic_to_enu(b);
            (v.x != 0.0 || v.y != 0.0).then(|| RidgeSample {
                px,
                world: world[i],
                bearing_deg: v.x.atan2(v.y).to_degrees(),
            })
        })
        .collect()
}

/// Control points from a photo `stroke` (a polyline along the edge the photo shows) paired
/// with ridge `samples` (in run order): one every [`RidgeHintOptions::spacing_px`] along the
/// stroke, paired with the ridge interpolated to the same image column; stroke samples
/// outside the ridge's columns are skipped.
pub fn ridge_control_points(
    samples: &[RidgeSample],
    stroke: &[[f64; 2]],
    opts: &RidgeHintOptions,
) -> Vec<ControlPoint> {
    resample(stroke, opts.spacing_px)
        .into_iter()
        .filter_map(|px| {
            let (world, bearing_deg) = ridge_at_column(samples, px[0])?;
            Some(ControlPoint {
                px,
                world,
                map_sigma_m: 0.0,
                map_ellipse: Some(MapEllipse {
                    sigma_along_m: opts.sigma_along_m,
                    sigma_across_m: opts.sigma_across_m,
                    bearing_deg,
                }),
            })
        })
        .collect()
}

/// Control points of `hints` paired at `cam`. A stroke that shares fewer than [`MIN_PAIRS`]
/// samples' columns with its ridge is paired as if moved sideways to the ridge's middle.
pub fn hint_control_points(cam: &Camera, hints: &[RidgeHint], opts: &RidgeHintOptions) -> Vec<ControlPoint> {
    hints
        .iter()
        .flat_map(|h| {
            let pts = ridge_control_points(&project_ridge(cam, &h.ridge), &h.stroke, opts);
            if pts.len() >= MIN_PAIRS {
                return pts;
            }
            let slid = slid_control_points(cam, h, opts);
            if slid.len() > pts.len() { slid } else { pts }
        })
        .collect()
}

/// [`ridge_control_points`] of a hint with the stroke moved sideways so that its middle
/// column is the ridge's (the ridge may be out of frame); the points keep the stroke's pixels.
fn slid_control_points(cam: &Camera, hint: &RidgeHint, opts: &RidgeHintOptions) -> Vec<ControlPoint> {
    let samples = project_points(cam, &hint.ridge, |_| true);
    let mid = |xs: &mut dyn Iterator<Item = f64>| {
        let (lo, hi) = xs.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)));
        0.5 * (lo + hi)
    };
    let dx = mid(&mut samples.iter().map(|s| s.px[0])) - mid(&mut hint.stroke.iter().map(|p| p[0]));
    if !dx.is_finite() {
        return Vec::new();
    }
    let stroke: Vec<[f64; 2]> = hint.stroke.iter().map(|p| [p[0] + dx, p[1]]).collect();
    let mut pts = ridge_control_points(&samples, &stroke, opts);
    for p in &mut pts {
        p.px[0] -= dx;
    }
    pts
}

/// How `hint` fits at `cam`, and its samples' mean misfit (px) capped at [`FIT_CAP_PX`].
fn hint_fit(cam: &Camera, hint: &RidgeHint, opts: &RidgeHintOptions) -> (HintFit, f64) {
    let ridge = project_ridge(cam, &hint.ridge);
    let samples = resample(&hint.stroke, opts.spacing_px);
    let dy: Vec<f64> = samples
        .iter()
        .filter_map(|p| Some(cam.project(ridge_at_column(&ridge, p[0])?.0)?[1] - p[1]))
        .collect();
    let (n, paired) = (samples.len(), dy.len());
    let capped = dy.iter().map(|d| d.abs().min(FIT_CAP_PX)).sum::<f64>() + (n - paired) as f64 * FIT_CAP_PX;
    let fit = HintFit {
        samples: n,
        paired,
        rms_px: (dy.iter().map(|d| d * d).sum::<f64>() / paired.max(1) as f64).sqrt(),
    };
    (fit, capped / n.max(1) as f64)
}

/// [`solve_ctrl`] with near-ridge hints: pairs `hints` at `drawn` (the pose the ridges were
/// drawn at), solves with their control points added to `input.control`, and re-pairs at
/// each solution and solves again from it, for up to [`RidgeHintOptions::max_rounds`] rounds
/// or until a round moves the camera less than [`RidgeHintOptions::converged_m`]. The first
/// round also starts from `input.starts` and `drawn`. Returns the converged round, or without
/// one the round whose solution fits the skyline, points and strokes best.
pub fn solve_with_ridges(
    input: &CtrlInput<'_>,
    drawn: &Camera,
    hints: &[RidgeHint],
    ropts: &RidgeHintOptions,
    opts: &CtrlOptions,
) -> Result<RidgeSolve, MonoplotError> {
    let mut cam = drawn.clone();
    let mut starts: Vec<Camera> = input.starts.iter().cloned().chain([drawn.clone()]).collect();
    let mut best: Option<(f64, RidgeSolve)> = None;
    for round in 1..=ropts.max_rounds.max(1) {
        let ridge = hint_control_points(&cam, hints, ropts);
        let control: Vec<ControlPoint> = input.control.iter().cloned().chain(ridge.iter().cloned()).collect();
        let r = solve_ctrl(
            &CtrlInput {
                control: &control,
                starts: &starts,
                ..*input
            },
            opts,
        )?;
        let moved = r.solved.camera.frame().geodetic_to_enu(cam.position).norm();
        cam = r.solved.camera.clone();
        starts = vec![cam.clone()];
        let (fits, misfits): (Vec<HintFit>, Vec<f64>) = hints.iter().map(|h| hint_fit(&cam, h, ropts)).unzip();
        let score = r.score_px + misfits.iter().sum::<f64>() / misfits.len().max(1) as f64;
        let converged = hints.is_empty() || moved < ropts.converged_m;
        let solve = RidgeSolve { result: r, control: ridge, fits, rounds: round, converged };
        if converged {
            return Ok(solve);
        }
        if best.as_ref().is_none_or(|b| score < b.0) {
            best = Some((score, solve));
        }
    }
    let (_, mut solve) = best.expect("at least one round");
    solve.rounds = ropts.max_rounds.max(1);
    Ok(solve)
}

/// Points every `step` px along a polyline, from its start (its end included when a step
/// lands short of it by more than half).
fn resample(line: &[[f64; 2]], step: f64) -> Vec<[f64; 2]> {
    let Some(&first) = line.first() else {
        return Vec::new();
    };
    let mut out = vec![first];
    let mut since = 0.0;
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        let mut t = step - since;
        while t <= len {
            let f = t / len;
            out.push([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])]);
            t += step;
        }
        since = (since + len) % step;
    }
    let last = line[line.len() - 1];
    if since > 0.5 * step && out.last() != Some(&last) {
        out.push(last);
    }
    out
}

/// The ridge's world point and bearing at image column `x`, interpolated between the two
/// samples around it (the first such segment in run order).
fn ridge_at_column(samples: &[RidgeSample], x: f64) -> Option<(LonLatAlt, f64)> {
    samples.windows(2).find_map(|w| {
        let (a, b) = (&w[0], &w[1]);
        let (x0, x1) = (a.px[0], b.px[0]);
        if (x - x0) * (x - x1) > 0.0 || x0 == x1 {
            return None;
        }
        let f = (x - x0) / (x1 - x0);
        let lerp = |p: f64, q: f64| p + f * (q - p);
        let world = LonLatAlt::new(
            lerp(a.world.lon, b.world.lon),
            lerp(a.world.lat, b.world.lat),
            lerp(a.world.alt, b.world.alt),
        );
        let db = (b.bearing_deg - a.bearing_deg + 540.0).rem_euclid(360.0) - 180.0;
        Some((world, (a.bearing_deg + f * db).rem_euclid(360.0)))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::{Intrinsics, Orientation};

    #[test]
    fn resample_spaces_points_along_the_line() {
        let p = resample(&[[0.0, 0.0], [25.0, 0.0], [25.0, 32.0]], 10.0);
        assert_eq!(p.len(), 7, "{p:?}");
        assert_eq!(p[3], [25.0, 5.0]);
        assert_eq!(p[6], [25.0, 32.0]);
    }

    #[test]
    fn ridge_is_interpolated_by_column() {
        let s = |x: f64, lon: f64, bearing_deg: f64| RidgeSample {
            px: [x, 100.0],
            world: LonLatAlt::new(lon, 46.0, 1000.0),
            bearing_deg,
        };
        let samples = [s(100.0, 8.0, 350.0), s(200.0, 8.1, 10.0)];
        let (w, b) = ridge_at_column(&samples, 150.0).unwrap();
        assert!((w.lon - 8.05).abs() < 1e-12);
        assert!(b.min(360.0 - b) < 1e-9, "{b}");
        assert!(ridge_at_column(&samples, 250.0).is_none());
        let pts = ridge_control_points(&samples, &[[90.0, 120.0], [210.0, 120.0]], &RidgeHintOptions::default());
        assert_eq!(pts.len(), 2);
        assert!(pts.iter().all(|p| p.map_ellipse.is_some()));
    }

    #[test]
    fn stroke_beside_its_ridge_is_slid_over_it() {
        let cam = Camera::new(
            LonLatAlt::new(8.0, 46.0, 1000.0),
            Orientation::new(0.0, 0.0, 0.0),
            Intrinsics::from_35mm_equivalent(28.0, 1000, 800),
            1000,
            800,
        );
        let ridge: Vec<LonLatAlt> = (0..=20).map(|i| LonLatAlt::new(7.995 + 0.0005 * i as f64, 46.02, 1000.0)).collect();
        let seen = project_ridge(&cam, &ridge);
        let (x0, x1) = (seen[0].px[0], seen[seen.len() - 1].px[0]);
        let stroke = vec![[x1 + 50.0, 420.0], [x1 + 50.0 + (x1 - x0), 420.0]];
        let hint = RidgeHint { ridge, stroke: stroke.clone() };
        let opts = RidgeHintOptions { spacing_px: 20.0, ..Default::default() };
        assert!(ridge_control_points(&seen, &stroke, &opts).is_empty());
        let pts = hint_control_points(&cam, &[hint.clone()], &opts);
        assert!(pts.len() >= MIN_PAIRS);
        assert!(pts.iter().all(|p| p.px[0] >= stroke[0][0] - 1e-6 && p.px[1] == 420.0));
        let (fit, misfit) = hint_fit(&cam, &hint, &opts);
        assert_eq!((fit.paired, misfit), (0, FIT_CAP_PX));
    }
}

/// A ridge crest as pixels: a ridgeline the web UI draws over the photo and lets the user
/// drag (its `world` points become a [`RidgeHint`]).
#[derive(Debug, Clone, PartialEq)]
pub struct RidgeLine {
    pub pts: Vec<[f64; 2]>,
    /// `[lon, lat, alt]` of each point (a near-ridge hint sends them back to the solver).
    pub world: Vec<[f64; 3]>,
    pub dist_m: f64,
}

/// Largest elevation-angle change (rad) between adjacent azimuth bins of one ridge.
const RIDGE_MAX_DEL: f64 = 0.01;
/// Largest distance ratio between adjacent azimuth bins of one ridge.
const RIDGE_MAX_DIST_RATIO: f64 = 1.1;
const RIDGE_MIN_POINTS: usize = 3;

struct Chain {
    pts: Vec<(f64, f64, f64)>, // (az, el, d)
    last_bin: usize,
}

/// Chains the panorama's ridge points into polylines: points in adjacent
/// azimuth bins join when their elevation angle and distance are close.
/// Each chain is projected into the camera and split where it leaves the frame.
pub fn ridge_lines(pano: &Panorama, cam: &Camera) -> Vec<RidgeLine> {
    let step = TAU / pano.bins as f64;
    let bin_of = |az: f64| ((az / step).round() as usize) % pano.bins;
    let mut done: Vec<Chain> = Vec::new();
    let mut active: Vec<Chain> = Vec::new();
    let ridges = pano.ridges();
    let mut i = 0;
    while i < ridges.len() {
        let bin = bin_of(ridges[i].az);
        let mut j = i;
        while j < ridges.len() && bin_of(ridges[j].az) == bin {
            j += 1;
        }
        let (finished, mut keep): (Vec<Chain>, Vec<Chain>) = std::mem::take(&mut active)
            .into_iter()
            .partition(|c| c.last_bin + 1 < bin);
        done.extend(finished);
        let mut extended = vec![false; keep.len()];
        let mut fresh = Vec::new();
        for p in &ridges[i..j] {
            let cost = |c: &Chain| {
                let &(_, el, d) = c.pts.last().unwrap();
                let ratio = (p.d / d).max(d / p.d);
                ((p.el - el).abs() <= RIDGE_MAX_DEL && ratio <= RIDGE_MAX_DIST_RATIO)
                    .then(|| (p.el - el).abs() / RIDGE_MAX_DEL + (ratio - 1.0) / 0.1)
            };
            let best = keep
                .iter()
                .enumerate()
                .filter(|(k, c)| !extended[*k] && c.last_bin + 1 == bin)
                .filter_map(|(k, c)| cost(c).map(|v| (k, v)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            match best {
                Some((k, _)) => {
                    keep[k].pts.push((p.az, p.el, p.d));
                    keep[k].last_bin = bin;
                    extended[k] = true;
                }
                None => fresh.push(Chain {
                    pts: vec![(p.az, p.el, p.d)],
                    last_bin: bin,
                }),
            }
        }
        keep.extend(fresh);
        active = keep;
        i = j;
    }
    done.extend(active);

    let mut out = Vec::new();
    for chain in done {
        let mut run: Vec<[f64; 2]> = Vec::new();
        let mut world: Vec<[f64; 3]> = Vec::new();
        let mut dists: Vec<f64> = Vec::new();
        let mut flush = |run: &mut Vec<[f64; 2]>, world: &mut Vec<[f64; 3]>, dists: &mut Vec<f64>| {
            if run.len() >= RIDGE_MIN_POINTS {
                dists.sort_by(f64::total_cmp);
                out.push(RidgeLine {
                    pts: std::mem::take(run),
                    world: std::mem::take(world),
                    dist_m: dists[dists.len() / 2],
                });
            }
            run.clear();
            world.clear();
            dists.clear();
        };
        for &(az, el, d) in &chain.pts {
            let px = cam.enu_dir_to_pixel(&az_el_to_enu(az, el)).filter(|&p| cam.in_frame(p));
            match (px, pano.ridge_world(&RidgePoint { az, el, d })) {
                (Some(px), Some(w)) => {
                    run.push(px);
                    world.push([w.lon, w.lat, w.alt]);
                    dists.push(d);
                }
                _ => flush(&mut run, &mut world, &mut dists),
            }
        }
        flush(&mut run, &mut world, &mut dists);
    }
    out
}
