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
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::{CameraParams, Intrinsics, Orientation};
use nalgebra::Vector3;
use serde::Serialize;
use sfm_core::ba::{median, world, DemTerm, Options, Problem, State};
pub use sfm_core::ba::{triangulate, Pinhole, Point, Pose};
use sfm_core::grid::Grid;
pub use sfm_core::track::Tracks;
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

pub fn read_tracks(path: &Path) -> Res<Tracks> {
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(Tracks::parse(&text)?)
}

/// [`sfm_core::ba::poses_from_colmap`] of the model in `dir`.
pub(crate) fn poses_from_colmap(dir: &Path, names: &[String]) -> Res<Vec<Pose>> {
    let text = fs::read_to_string(dir.join("images.txt"))?;
    Ok(sfm_core::ba::poses_from_colmap(&text, names)?)
}

pub fn run(a: Args) -> Res<()> {
    fs::create_dir_all(&a.out)?;
    rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build_global()
        .ok();
    let t = read_tracks(&a.tracks)?;
    let duration = (t.frames.len() - 1) as f64 / a.fps;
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
    let init_model = match &a.init_model {
        Some(dir) => Some(fs::read_to_string(dir.join("images.txt"))?),
        None => None,
    };
    let o = Options {
        min_len: a.min_len,
        frame_step: a.frame_step,
        max_tracks: a.max_tracks,
        loss: a.loss,
        init: a.init.clone(),
        race_iters: a.race_iters,
        init_model,
        max_iters: a.max_iters,
    };
    let s = sfm_core::ba::solve(t, f, &o, &|m| eprintln!("{m}"))?;
    fs::write(a.out.join("cameras.txt"), &s.model.cameras)?;
    fs::write(a.out.join("images.txt"), &s.model.images)?;
    fs::write(a.out.join("points3D.txt"), &s.model.points3d)?;
    write_json(&a.out.join("ba.json"), &s.report)?;
    if let Some(reg) = &a.register {
        dem_stage(
            &a, reg, &s.tracks, duration, s.cam, &s.poses, &s.points, &s.states,
        )?;
    }
    Ok(())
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
    let grid = Grid::sample(&terrain, &frame, half, 10.0);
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
