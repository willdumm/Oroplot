//! `sfm-sweep`: fix the shape of a two-view block whose relative rotation is ill-determined,
//! by scoring candidate shapes with the DEM registration.
//!
//! When the baseline is mostly sideways (perpendicular to the optical axis), a rotation about
//! the axis z × t trades almost exactly against a constant offset in inverse depth: both shift
//! the image flow uniformly along t. Reprojection error barely changes along that valley, so
//! bundle adjustment settles anywhere in it, and a wrong point flattens the far terrain to a
//! few tens of baselines (IMG_7317-7318: 1.5° instead of ~3.5°, registered 6 km off).
//!
//! The sweep turns the second frame about that axis by a range of offsets. For each offset it
//! re-solves the baseline direction from the epipolar constraint (robust, smallest
//! eigenvector), triangulates the tracks and registers the block blind with `sfm-register`
//! (all its options, the GPS prior included). It keeps the shape with the lowest registration
//! cost among those the images still support (at least --min-inlier-frac of the most epipolar
//! inliers) with a plausible pose: a coarse pass over the range, then bisection around the best
//! few local minima (`--basins`).
//! Models are cheap; only eligible candidates are registered. Offset 0 is registered first,
//! with the full search; every later candidate starts only from the best solutions of its
//! nearest registered neighbours (`--neighbour-seeds`), which skips the search and prescreen
//! (~20 of a candidate's ~30 s), and the DEM grids are shared.
//!
//! Output: `<out>/sweep.json` (offset, cost and pose per candidate; the best), each
//! candidate's model and registration under `<out>/turn<offset>/`, and the best candidate's
//! `register.json`, `points.csv` and camera JSONs copied to `<out>/`.

use crate::common::{write_json, Res};
use crate::sfm;
use crate::sfm_ba::{poses_from_colmap, read_tracks, triangulate, Pinhole, Point, Pose, Tracks};
use crate::sfm_sky::{Noise, SkyFit};
use clap::Args as ClapArgs;
use nalgebra::{Matrix3, Rotation3, SymmetricEigen, Unit, UnitQuaternion, Vector3};
use serde::Serialize;
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

#[derive(ClapArgs)]
pub struct Args {
    /// `sfm-register` options; --model is the two-view model to sweep (e.g. `sfm-ba` output)
    /// and --out the sweep's output directory.
    #[command(flatten)]
    reg: sfm::Args,
    /// Tracks CSV the model was built from.
    #[arg(long)]
    tracks: std::path::PathBuf,
    /// Half-width of the turn offsets swept (degrees).
    #[arg(long, default_value_t = 3.0)]
    turn_range: f64,
    /// Step of the coarse pass (degrees); each bisection round then halves it.
    #[arg(long, default_value_t = 0.75)]
    turn_step: f64,
    /// Bisection rounds (two candidates per refined minimum each).
    #[arg(long, default_value_t = 2)]
    bisect: usize,
    /// Local minima of the cost over the offsets refined in each bisection round, best first.
    /// A good shape can sit in a basin narrower than the coarse step whose coarse neighbour
    /// scores badly (IMG_7278-7280: the 3rd-best coarse minimum held the best solution).
    #[arg(long, default_value_t = 3)]
    basins: usize,
    /// Epipolar inlier threshold (px): tracks farther from their epipolar line are left out of
    /// the candidate model (foreground fixed to the aircraft, mismatches).
    #[arg(long, default_value_t = 3.0)]
    max_epipolar_px: f64,
    /// Candidates keeping fewer than this fraction of the most epipolar inliers of any swept
    /// shape are not registered or chosen (tuned on 18 aerial pairs: 0.75-0.85 all work).
    #[arg(long, default_value_t = 0.8)]
    min_inlier_frac: f64,
    /// Best solutions of each nearest eligible neighbour (one per side) that seed a candidate's
    /// registration in place of the grid search; 0 searches every candidate blind.
    #[arg(long, default_value_t = 4)]
    neighbour_seeds: usize,
}

#[derive(Serialize, Clone)]
struct Entry {
    offset_deg: f64,
    rotation_deg: f64,
    baseline_cam0: [f64; 3],
    points: usize,
    cost: f64,
    yaw: f64,
    pitch: f64,
    roll: f64,
    up: f64,
    offset_from_prior_m: f64,
    speed_m_s: f64,
    /// The skyline fit of the chosen solution (with --sky), to compare candidates under one
    /// noise model (`rescore`).
    #[serde(skip)]
    sky: Option<SkyFit>,
    /// The registration's best solutions as `sfm-register --seed` poses.
    #[serde(skip)]
    seeds: Vec<String>,
}

/// Focal length and principal point from a COLMAP cameras.txt (first camera).
fn read_pinhole(dir: &Path) -> Res<Pinhole> {
    let text = fs::read_to_string(dir.join("cameras.txt"))?;
    let line = text
        .lines()
        .find(|l| !l.starts_with('#') && !l.trim().is_empty())
        .ok_or("empty cameras.txt")?;
    let v: Vec<f64> = line
        .split_whitespace()
        .skip(4)
        .map(|x| x.parse())
        .collect::<Result<_, _>>()?;
    Ok(Pinhole {
        f: v[0],
        cx: v[1],
        cy: v[2],
    })
}

/// Unit baseline direction (frame 0 coordinates) for a fixed rotation `r` (world-to-camera of
/// frame 1, frame 0 = identity): the weighted smallest eigenvector of Σ a aᵀ with
/// a = d0 × Rᵀd1, reweighted with a Cauchy loss on the angular epipolar residual. The sign
/// follows `hint`.
fn baseline_for(
    rays: &[(Vector3<f64>, Vector3<f64>)],
    r: &Matrix3<f64>,
    hint: &Vector3<f64>,
) -> Vector3<f64> {
    let a: Vec<Vector3<f64>> = rays
        .iter()
        .map(|(d0, d1)| d0.normalize().cross(&(r.transpose() * d1).normalize()))
        .collect();
    let mut c = hint.normalize();
    for scale in [1e-2, 3e-3, 1e-3, 3e-4] {
        for _ in 0..5 {
            let mut m = Matrix3::zeros();
            for ai in &a {
                let n2 = ai.norm_squared();
                if n2 < 1e-16 {
                    continue;
                }
                let res = ai.dot(&c) / n2.sqrt();
                let w = 1.0 / (1.0 + (res / scale).powi(2)) / n2;
                m += w * ai * ai.transpose();
            }
            let e = SymmetricEigen::new(m);
            let k = e.eigenvalues.imin();
            let v = e.eigenvectors.column(k).into_owned();
            c = if v.dot(hint) < 0.0 { -v } else { v };
        }
    }
    c
}

/// Writes a two-view COLMAP TXT model; returns the number of points written.
fn write_model(
    dir: &Path,
    t: &Tracks,
    cam: &Pinhole,
    poses: &[Pose],
    pts: &[Point],
    max_res: f64,
) -> Res<usize> {
    fs::create_dir_all(dir)?;
    fs::write(
        dir.join("cameras.txt"),
        format!(
            "1 SIMPLE_RADIAL {} {} {} {} {} 0\n",
            t.width, t.height, cam.f, cam.cx, cam.cy
        ),
    )?;
    let mut images = String::new();
    for (k, p) in poses.iter().enumerate() {
        let q = UnitQuaternion::from_matrix(&p.r);
        let tv = -(p.r * p.c);
        writeln!(
            images,
            "{} {} {} {} {} {} {} {} 1 {}\n",
            k + 1,
            q.w,
            q.i,
            q.j,
            q.k,
            tv.x,
            tv.y,
            tv.z,
            t.frames[k]
        )?;
    }
    fs::write(dir.join("images.txt"), images)?;
    let baseline = (poses[1].c - poses[0].c).norm();
    let mut out = String::new();
    let mut n = 0;
    for (j, p) in pts.iter().enumerate() {
        let (s, ok) = triangulate(p, poses, cam);
        if !ok || 1.0 / s.z > 500.0 * baseline {
            continue;
        }
        let x = Vector3::new(s.x, s.y, 1.0) / s.z;
        let (_, uv1) = p.obs[1];
        let c1 = poses[1].r * (x - poses[1].c);
        if c1.z <= 0.0 {
            continue;
        }
        let px = cam.project(&c1);
        if (px[0] - uv1[0]).hypot(px[1] - uv1[1]) > max_res {
            continue;
        }
        writeln!(
            out,
            "{} {} {} {} 128 128 128 0 1 0 2 0",
            j + 1,
            x.x,
            x.y,
            x.z
        )?;
        n += 1;
    }
    fs::write(dir.join("points3D.txt"), out)?;
    Ok(n)
}

pub fn run(a: Args) -> Res<()> {
    let t = read_tracks(&a.tracks)?;
    if t.frames.len() != 2 {
        return Err(format!(
            "sfm-sweep needs a two-view block; the tracks have {} frames",
            t.frames.len()
        )
        .into());
    }
    let model = a.reg.model.clone();
    let out = a.reg.out.clone();
    let cam = read_pinhole(&model)?;
    let base = poses_from_colmap(&model, &t.frames)?;
    let (r1, c1) = (base[1].r, base[1].c);
    let axis = Vector3::z().cross(&c1);
    if axis.norm() < 0.2 {
        return Err("baseline is mostly along the optical axis; the sweep does not apply".into());
    }
    let axis = Unit::new_normalize(axis);
    let pts: Vec<Point> = t
        .obs
        .iter()
        .filter_map(|o| {
            let p0 = o.iter().find(|x| x.0 == 0)?;
            let p1 = o.iter().find(|x| x.0 == 1)?;
            Some(Point {
                reff: 0,
                obs: vec![(0, [p0.1, p0.2]), (1, [p1.1, p1.2])],
            })
        })
        .collect();
    let rays: Vec<_> = pts
        .iter()
        .map(|p| {
            (
                cam.ray(p.obs[0].1[0], p.obs[0].1[1]),
                cam.ray(p.obs[1].1[0], p.obs[1].1[1]),
            )
        })
        .collect();
    let base_rot = UnitQuaternion::from_matrix(&r1).angle().to_degrees();
    eprintln!(
        "sweep: {} tracks, base rotation {base_rot:.2}°, baseline {:.3?}, turn axis {:.3?}",
        pts.len(),
        c1.normalize().as_slice(),
        axis.as_slice()
    );
    fs::create_dir_all(&out)?;

    // A candidate's model (cheap); registration (~15-20 s) only for eligible ones.
    let build = |off: f64| -> Res<Cand> {
        let r = r1 * Rotation3::from_axis_angle(&axis, off.to_radians()).into_inner();
        let c = baseline_for(&rays, &r, &c1);
        let poses = [base[0], Pose { r, c }];
        let dir = out.join(format!("turn{off:+.3}"));
        let n = write_model(
            &dir.join("model"),
            &t,
            &cam,
            &poses,
            &pts,
            a.max_epipolar_px,
        )?;
        Ok(Cand { off, r, c, n, dir })
    };
    let register = |k: &Cand, max_n: usize, seeds: Vec<String>| -> Entry {
        let mut e = Entry::skipped(k);
        if (k.n as f64) < a.min_inlier_frac * max_n as f64 {
            eprintln!(
                "sweep: offset {:+.3}°: {} inliers < {:.0}% of {max_n}, not registered",
                k.off,
                k.n,
                100.0 * a.min_inlier_frac
            );
            return e;
        }
        let mut reg = a.reg.clone();
        reg.model = k.dir.join("model");
        reg.out = k.dir.join("reg");
        let seeded = !seeds.is_empty();
        if seeded {
            reg.search = sfm::Search::None;
            reg.seed.extend(seeds);
        }
        let t0 = std::time::Instant::now();
        let json = k.dir.join("reg/register.json");
        let res = sfm::run(reg)
            .and_then(|_| Ok((read_best(&json)?, read_seeds(&json, a.neighbour_seeds)?)));
        match res {
            Ok((r, seeds)) => {
                e = Entry {
                    cost: r.cost,
                    yaw: r.yaw,
                    pitch: r.pitch,
                    roll: r.roll,
                    up: r.up,
                    offset_from_prior_m: r.offset_from_prior_m,
                    speed_m_s: r.speed_m_s,
                    sky: r.sky,
                    seeds,
                    ..e
                }
            }
            Err(err) => eprintln!("sweep: offset {:+.3}°: register failed: {err}", k.off),
        }
        eprintln!(
            "sweep: offset {:+.3}° rot {:.2}° pts {}{}: cost {:.2} yaw {:.1} pitch {:.1} up {:.0} off {:.0} m ({:.1} s)",
            k.off,
            e.rotation_deg,
            k.n,
            if seeded { " (seeded)" } else { "" },
            e.cost,
            e.yaw,
            e.pitch,
            e.up,
            e.offset_from_prior_m,
            t0.elapsed().as_secs_f64()
        );
        e
    };

    let steps = (a.turn_range / a.turn_step).round() as i64;
    // Outward from offset 0, so each candidate has a registered neighbour nearer 0.
    let mut order: Vec<i64> = (-steps..=steps).collect();
    order.sort_by_key(|k| (k.abs(), *k < 0));
    let coarse: Vec<Cand> = order
        .iter()
        .map(|&k| build(k as f64 * a.turn_step))
        .collect::<Res<_>>()?;
    let mut max_n = coarse.iter().map(|k| k.n).max().unwrap_or(0);
    let mut entries: Vec<Entry> = Vec::new();
    for k in &coarse {
        let seeds = neighbour_seeds(&entries, k.off, max_n, a.min_inlier_frac);
        entries.push(register(k, max_n, seeds));
    }
    let mut step = a.turn_step;
    for _ in 0..a.bisect {
        step /= 2.0;
        rescore(&mut entries, max_n, a.min_inlier_frac);
        let centres = minima(&entries, max_n, a.min_inlier_frac, a.basins);
        if centres.is_empty() {
            break;
        }
        for off in centres.iter().flat_map(|&c| [c - step, c + step]) {
            if entries.iter().any(|e| (e.offset_deg - off).abs() < 1e-6) {
                continue;
            }
            let k = build(off)?;
            max_n = max_n.max(k.n);
            let seeds = neighbour_seeds(&entries, off, max_n, a.min_inlier_frac);
            entries.push(register(&k, max_n, seeds));
        }
    }
    entries.sort_by(|x, y| x.offset_deg.total_cmp(&y.offset_deg));
    let use_sky = rescore(&mut entries, max_n, a.min_inlier_frac);
    if entries.iter().any(|e| e.sky.is_some()) {
        if !use_sky {
            eprintln!(
                "sweep: no skyline fits the candidate with the best DEM fit; the skyline is ignored"
            );
        }
        for e in &entries {
            eprintln!(
                "sweep: offset {:+.3}°: cost {:.3} under the reference noise",
                e.offset_deg, e.cost
            );
        }
    }
    let best = best_of(&entries, max_n, a.min_inlier_frac)
        .ok_or("sweep: no candidate registered with a plausible pose")?
        .clone();
    let bdir = out.join(format!("turn{:+.3}/reg", best.offset_deg));
    for f in fs::read_dir(&bdir)? {
        let f = f?;
        let name = f.file_name();
        let s = name.to_string_lossy();
        if s == "register.json" || s == "points.csv" || s.starts_with("camera-") {
            fs::copy(f.path(), out.join(&name))?;
        }
    }
    #[derive(Serialize)]
    struct Report<'a> {
        base_rotation_deg: f64,
        turn_axis_cam0: [f64; 3],
        max_inliers: usize,
        best: &'a Entry,
        best_dir: String,
        candidates: &'a [Entry],
    }
    write_json(
        &out.join("sweep.json"),
        &Report {
            base_rotation_deg: base_rot,
            turn_axis_cam0: [axis.x, axis.y, axis.z],
            max_inliers: max_n,
            best: &best,
            best_dir: bdir.display().to_string(),
            candidates: &entries,
        },
    )?;
    eprintln!(
        "sweep: best offset {:+.3}° (rotation {:.2}°): cost {:.2} yaw {:.1} pitch {:.1} up {:.0}",
        best.offset_deg, best.rotation_deg, best.cost, best.yaw, best.pitch, best.up
    );
    Ok(())
}

/// Largest |pitch| or |roll| (degrees) of a plausible registered pose: a bent block can reach a
/// low DEM cost looking straight down or upside down (IMG_7293-7294: pitch -126°).
const MAX_TILT_DEG: f64 = 60.0;

/// A swept shape before registration.
struct Cand {
    off: f64,
    r: Matrix3<f64>,
    c: Vector3<f64>,
    /// Tracks within the epipolar threshold (points in the model).
    n: usize,
    dir: std::path::PathBuf,
}

impl Entry {
    /// An unregistered candidate (infinite cost).
    fn skipped(k: &Cand) -> Self {
        Entry {
            offset_deg: k.off,
            rotation_deg: UnitQuaternion::from_matrix(&k.r).angle().to_degrees(),
            baseline_cam0: [k.c.x, k.c.y, k.c.z],
            points: k.n,
            cost: f64::INFINITY,
            yaw: f64::NAN,
            pitch: f64::NAN,
            roll: f64::NAN,
            up: f64::NAN,
            offset_from_prior_m: f64::NAN,
            speed_m_s: f64::NAN,
            sky: None,
            seeds: Vec::new(),
        }
    }
}

/// Re-prices candidates with skyline fits under the sharpest noise any of them measured
/// (see `sfm_sky::Raw`): each fit's own noise model makes a poor fit look cheap.
///
/// The skyline only adjusts the DEM's answer, as in `sfm-register`: when no skyline fits the
/// eligible candidate with the best DEM-only price, the detection is taken to be failing and
/// every candidate is priced without its skyline. Otherwise one borderline fit at a worse DEM
/// candidate wins the sweep (IMG_3112-3113: the skyline fitted at offset -0.750 only, 268 m
/// from the video solution, against 32 m for the DEM's best). Returns whether the skyline counts.
fn rescore(entries: &mut [Entry], max_n: usize, frac: f64) -> bool {
    let Some(r) = Noise::reference(entries.iter().filter_map(|e| e.sky.as_ref())) else {
        return false;
    };
    for e in entries.iter_mut() {
        if let Some(fit) = &e.sky {
            e.cost = fit.raw.dem_score(&r);
        }
    }
    let use_sky = entries
        .iter()
        .filter(|e| eligible(e, max_n, frac))
        .min_by(|x, y| x.cost.total_cmp(&y.cost))
        .is_none_or(|e| e.sky.as_ref().is_none_or(|f| f.fits));
    if use_sky {
        for e in entries.iter_mut() {
            if let Some(fit) = &e.sky {
                e.cost = fit.raw.score(&r);
            }
        }
    }
    use_sky
}

/// Lowest-cost candidate that keeps at least `frac` of the most epipolar inliers of any shape
/// (bending the block away from what the images support loses inliers; a model with few points
/// can register to almost any cost) and whose pose is plausible.
fn best_of(entries: &[Entry], max_n: usize, frac: f64) -> Option<&Entry> {
    entries
        .iter()
        .filter(|e| eligible(e, max_n, frac))
        .min_by(|x, y| x.cost.total_cmp(&y.cost))
}

fn eligible(e: &Entry, max_n: usize, frac: f64) -> bool {
    e.cost.is_finite()
        && e.points as f64 >= frac * max_n as f64
        && e.pitch.abs() < MAX_TILT_DEG
        && e.roll.abs() < MAX_TILT_DEG
}

/// Offsets of the `n` lowest local minima of the cost over the eligible candidates (in offset
/// order, an ineligible neighbour counting as no bound); with `n` = 1, `best_of`'s offset.
fn minima(entries: &[Entry], max_n: usize, frac: f64, n: usize) -> Vec<f64> {
    let mut ok: Vec<&Entry> = entries
        .iter()
        .filter(|e| eligible(e, max_n, frac))
        .collect();
    ok.sort_by(|x, y| x.offset_deg.total_cmp(&y.offset_deg));
    let mut mins: Vec<&Entry> = (0..ok.len())
        .filter(|&i| {
            (i == 0 || ok[i - 1].cost >= ok[i].cost)
                && ok.get(i + 1).is_none_or(|e| e.cost > ok[i].cost)
        })
        .map(|i| ok[i])
        .collect();
    mins.sort_by(|x, y| x.cost.total_cmp(&y.cost));
    mins.into_iter().take(n).map(|e| e.offset_deg).collect()
}

/// The seeds of the nearest eligible candidate on each side of `off` (none before any
/// candidate is registered: the first one is searched blind).
fn neighbour_seeds(entries: &[Entry], off: f64, max_n: usize, frac: f64) -> Vec<String> {
    let ok = || entries.iter().filter(|e| eligible(e, max_n, frac));
    let below = ok()
        .filter(|e| e.offset_deg < off)
        .max_by(|x, y| x.offset_deg.total_cmp(&y.offset_deg));
    let above = ok()
        .filter(|e| e.offset_deg > off)
        .min_by(|x, y| x.offset_deg.total_cmp(&y.offset_deg));
    below
        .into_iter()
        .chain(above)
        .flat_map(|e| e.seeds.iter().cloned())
        .collect()
}

/// The first `n` solutions of an `sfm-register` output as `--seed` poses.
fn read_seeds(path: &Path, n: usize) -> Res<Vec<String>> {
    let v: serde_json::Value = serde_json::from_str(&fs::read_to_string(path)?)?;
    let sols = v["solutions"].as_array().ok_or("no solutions")?;
    Ok(sols
        .iter()
        .take(n)
        .filter_map(|s| {
            let r = &s["result"];
            let x = ["yaw", "pitch", "roll", "scale", "east", "north", "up"].map(|k| r[k].as_f64());
            let x: Option<Vec<f64>> = x.into_iter().collect();
            x.map(|x| {
                x.iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(",")
            })
        })
        .collect())
}

/// The best solution of an `sfm-register` output.
fn read_best(path: &Path) -> Res<Entry> {
    let v: serde_json::Value = serde_json::from_str(&fs::read_to_string(path)?)?;
    let s = &v["solutions"][0];
    let r = &s["result"];
    let f = |x: &serde_json::Value| x.as_f64().unwrap_or(f64::NAN);
    Ok(Entry {
        offset_deg: 0.0,
        rotation_deg: 0.0,
        baseline_cam0: [0.0; 3],
        points: 0,
        cost: r["cost"].as_f64().ok_or("no solution")?,
        yaw: f(&r["yaw"]),
        pitch: f(&r["pitch"]),
        roll: f(&r["roll"]),
        up: f(&r["up"]),
        offset_from_prior_m: f(&s["offset_from_prior_m"]),
        speed_m_s: f(&s["speed_m_s"]),
        sky: match &s["sky"] {
            serde_json::Value::Null => None,
            v => match serde_json::from_value(v.clone()) {
                Ok(fit) => Some(fit),
                Err(err) => {
                    eprintln!(
                        "sweep: {}: skyline fit unreadable ({err}); not rescored",
                        path.display()
                    );
                    None
                }
            },
        },
        seeds: Vec::new(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(off: f64, cost: f64) -> Entry {
        Entry {
            offset_deg: off,
            rotation_deg: 0.0,
            baseline_cam0: [0.0; 3],
            points: 100,
            cost,
            yaw: 0.0,
            pitch: 0.0,
            roll: 0.0,
            up: 0.0,
            offset_from_prior_m: 0.0,
            speed_m_s: 0.0,
            sky: None,
            seeds: Vec::new(),
        }
    }

    #[test]
    fn minima_ranks_local_minima_and_skips_ineligible() {
        // IMG_7278-7280's coarse pass: minima at -2.25 (an end), -0.75 and +0.75.
        let e: Vec<Entry> = [
            (-3.0, f64::INFINITY),
            (-2.25, 7.4),
            (-1.5, 120.1),
            (-0.75, 5.9),
            (0.0, 220.9),
            (0.75, 9.0),
            (1.5, 248.9),
        ]
        .iter()
        .map(|&(o, c)| entry(o, c))
        .collect();
        assert_eq!(minima(&e, 100, 0.8, 1), vec![-0.75]);
        assert_eq!(minima(&e, 100, 0.8, 3), vec![-0.75, -2.25, 0.75]);
        assert_eq!(
            minima(&e, 100, 0.8, 1)[0],
            best_of(&e, 100, 0.8).unwrap().offset_deg
        );
    }

    /// A candidate whose points miss the DEM by `d` m and whose one frame's skyline misses
    /// by `miss` px in all 20 columns (`None`: dropped, not used).
    fn with_sky(off: f64, d: f32, miss: Option<f32>, fits: bool) -> Entry {
        use crate::sfm_sky::{Raw, RawFrame, SkyFrameStat};
        let used = miss.is_some();
        Entry {
            sky: Some(SkyFit {
                x: [0.0; 7],
                fits,
                csv: Vec::new(),
                focal_px: 1000.0,
                dem_cost: 0.0,
                point_sigma_m: f64::from(d).max(1.0),
                point_tau: 1.0,
                sky_cost: 0.0,
                focal_cost: 0.0,
                frames: vec![SkyFrameStat {
                    name: "f001.png".into(),
                    points: 50,
                    sigma_px: if used { 2.0 } else { 5.0 },
                    tau: 1.0,
                    kept: if used { 20 } else { 0 },
                    median_abs_px: miss.map(f64::from),
                    used,
                }],
                raw: Raw {
                    c: 1.0,
                    w: 1.0,
                    prior2: 0.0,
                    d: vec![d; 50],
                    frames: vec![RawFrame {
                        miss: vec![miss; 20],
                        spread: vec![1.0; 20],
                        kept: vec![used; 20],
                        used,
                    }],
                    focal_cost: 0.0,
                },
                log: Vec::new(),
            }),
            ..entry(off, 1.0)
        }
    }

    #[test]
    fn rescore_ignores_the_sky_unless_it_fits_the_best_dem_candidate() {
        // IMG_3112-3113: the skyline fits only at a worse DEM candidate.
        let mut e = vec![
            with_sky(0.0, 1.0, None, false),
            with_sky(-0.75, 3.0, Some(1.0), true),
        ];
        assert!(!rescore(&mut e, 100, 0.8));
        assert_eq!(best_of(&e, 100, 0.8).unwrap().offset_deg, 0.0);
        // Where the skyline also fits the DEM's best, it counts and can move the choice.
        let mut e = vec![
            with_sky(0.0, 1.0, Some(8.0), true),
            with_sky(-0.75, 1.2, Some(1.0), true),
        ];
        assert!(rescore(&mut e, 100, 0.8));
        assert_eq!(best_of(&e, 100, 0.8).unwrap().offset_deg, -0.75);
    }

    #[test]
    fn neighbour_seeds_take_the_nearest_eligible_on_each_side() {
        let e: Vec<Entry> = [
            (-1.5, 3.0),
            (-0.75, f64::INFINITY),
            (0.0, 2.0),
            (0.75, 4.0),
            (1.5, 1.0),
        ]
        .iter()
        .map(|&(o, c)| Entry {
            seeds: vec![format!("{o}")],
            ..entry(o, c)
        })
        .collect();
        // -0.75 is unregistered: below -0.375 the nearest eligible is -1.5.
        assert_eq!(neighbour_seeds(&e, -0.375, 100, 0.8), ["-1.5", "0"]);
        assert_eq!(neighbour_seeds(&e, 3.0, 100, 0.8), ["1.5"]);
        assert!(neighbour_seeds(&[], 0.0, 100, 0.8).is_empty());
    }
}
