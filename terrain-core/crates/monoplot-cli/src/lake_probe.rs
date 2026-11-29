//! `lake-probe`: how often a DEM lake is in view in GeoPose3K, and (oracle test) what its
//! shoreline adds to the pose (docs/experiments/autocp2.md). Uses the truth; aggregate
//! numbers only (GeoPose3K licence).
//!
//! Water pixels come from GeoPose3K's OSM label map (`pinhole/labels_crop.png`, class
//! `water`), i.e. an oracle segmentation. Each water pixel is placed in the world with the
//! depth map at the true camera and looked up in the DEM. The lake is the dominant flat
//! level among those DEM heights (± [`LEVEL_TOL_M`]) where the DEM is also flat around the
//! point (± [`FLAT_TOL_M`] at ±[`FLAT_STEP_M`] east/north): a flat, constant-height region.
//!
//! Pose test (cases with a lake shoreline): from the probe's perturbed start (truth moved
//! 40–400 m, yaw re-fitted), two solve rounds with the skyline only, with shoreline points
//! paired by ICP (no known correspondences: nearest projected world shoreline point), and
//! with the true correspondences (an upper bound).

use crate::autocp_probe::perturbed_start;
use crate::bench_pose::{self, score_camera, Case};
use crate::common::Res;
use crate::geopose3k::{gt_camera, sample_dirs, Sample, Split, GEOPOSE3K};
use clap::Args as ClapArgs;
use geo_util::LonLatAlt;
use monoplot::autocp::RefineOptions;
use monoplot::horizon::{HorizonOptions, Panorama};
use monoplot::lake::{flat_level, mask_boundary, shoreline_control_points};
use monoplot::solve::{solve, ControlPoint, SolveInput};
use monoplot::Camera;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use terrain::Terrain;

const LEVEL_TOL_M: f64 = 1.5;
const FLAT_TOL_M: f64 = 1.0;
const FLAT_STEP_M: f64 = 40.0;
/// GeoPose3K `water` label colour (0.01, 0.53, 0.86) in 8 bit, and the match tolerance.
const WATER_RGB: [i32; 3] = [3, 135, 219];
const WATER_TOL: i32 = 6;
/// A lake counts as "in view" with at least this many lake pixels and shoreline pixels.
const MIN_LAKE_PX: usize = 500;
const MIN_SHORE_PX: usize = 40;
const MAX_SHORE_CPS: usize = 40;

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub bench: bench_pose::Args,
    /// Coverage over every GeoPose3K sample (no pose test) instead of the bench cases.
    #[arg(long)]
    pub all: bool,
    /// CSV output (default: <out-dir>/lake-probe-<bench|all>.csv).
    #[arg(long)]
    pub csv: Option<PathBuf>,
}

/// Lake statistics of one sample, at the true camera.
pub struct LakeView {
    pub water_px: usize,
    pub lake_px: usize,
    pub level_m: f64,
    pub cam_above_m: f64,
    pub med_dist_m: f64,
    /// Shoreline pixels (true shore: the land side's depth continues the water's).
    pub shore_px: Vec<[f64; 2]>,
    /// Their world points (lon, lat from the depth map, height = the lake level).
    pub shore_world: Vec<LonLatAlt>,
    /// The water pixels that are DEM-flat at the lake's level (empty without a flat level).
    pub lake: Vec<bool>,
}

pub(crate) fn water_mask(dir: &Path, w: usize, h: usize) -> Res<Vec<bool>> {
    let img = image::open(dir.join("pinhole/labels_crop.png"))?.to_rgb8();
    let img = if (img.width() as usize, img.height() as usize) != (w, h) {
        image::imageops::resize(&img, w as u32, h as u32, image::imageops::FilterType::Nearest)
    } else {
        img
    };
    Ok(img
        .pixels()
        .map(|p| (0..3).all(|k| (p.0[k] as i32 - WATER_RGB[k]).abs() <= WATER_TOL))
        .collect())
}

pub fn lake_view(dir: &Path, terrain: &Terrain) -> Res<LakeView> {
    let s = Sample::load(dir)?;
    let (w, h) = (s.depth.width, s.depth.height);
    let gt = gt_camera(&s.info.pose, &GEOPOSE3K, w, h);
    let water = water_mask(dir, w, h)?;
    let world_at = |x: usize, y: usize| -> Option<(LonLatAlt, f64)> {
        let d = s.depth.at(x, y);
        if !(d.is_finite() && d > 0.0) {
            return None;
        }
        let dir = gt.pixel_to_enu_dir([x as f64 + 0.5, y as f64 + 0.5]);
        Some((gt.frame().enu_to_geodetic(&(dir * d as f64)), d as f64))
    };
    // DEM height under each water pixel (every 2nd pixel for the level).
    let mut hs = Vec::new();
    for y in (0..h).step_by(2) {
        for x in (0..w).step_by(2) {
            if water[y * w + x] {
                if let Some((p, _)) = world_at(x, y) {
                    hs.extend(terrain.elevation(p.lon, p.lat));
                }
            }
        }
    }
    let water_px = water.iter().filter(|v| **v).count();
    let mut v = LakeView {
        water_px,
        lake_px: 0,
        level_m: f64::NAN,
        cam_above_m: f64::NAN,
        med_dist_m: f64::NAN,
        shore_px: Vec::new(),
        shore_world: Vec::new(),
        lake: vec![false; w * h],
    };
    let Some((level, _)) = flat_level(&hs, LEVEL_TOL_M) else {
        return Ok(v);
    };
    let flat_at = |p: &LonLatAlt| {
        let (dlat, dlon) = (FLAT_STEP_M / 111_320.0, FLAT_STEP_M / (111_320.0 * p.lat.to_radians().cos()));
        [(0.0, 0.0), (dlon, 0.0), (-dlon, 0.0), (0.0, dlat), (0.0, -dlat)].iter().all(|(a, b)| {
            let tol = if *a == 0.0 && *b == 0.0 { LEVEL_TOL_M } else { FLAT_TOL_M };
            terrain.elevation(p.lon + a, p.lat + b).is_some_and(|e| (e - level).abs() <= tol)
        })
    };
    let mut lake = vec![false; w * h];
    let mut dists = Vec::new();
    for y in 0..h {
        for x in 0..w {
            if water[y * w + x] {
                if let Some((p, d)) = world_at(x, y) {
                    if flat_at(&p) {
                        lake[y * w + x] = true;
                        dists.push(d);
                    }
                }
            }
        }
    }
    v.lake_px = dists.len();
    v.level_m = level;
    v.cam_above_m = gt.position.alt - level;
    dists.sort_by(f64::total_cmp);
    v.med_dist_m = dists.get(dists.len() / 2).copied().unwrap_or(f64::NAN);
    // True shore: a lake boundary pixel whose non-lake neighbour is land at about the same
    // distance (not sky, not a nearer occluder, not the far side of a hidden shore).
    for [x, y] in mask_boundary(&lake, w, h) {
        let d0 = s.depth.at(x, y);
        let shore = [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)].iter().any(|(dx, dy)| {
            let (xx, yy) = ((x as i64 + dx) as usize, (y as i64 + dy) as usize);
            let dn = s.depth.at(xx, yy);
            !lake[yy * w + xx] && dn.is_finite() && dn > 0.0 && (dn / d0 - 1.0).abs() < 0.05
        });
        if shore {
            if let Some((p, _)) = world_at(x, y) {
                v.shore_px.push([x as f64 + 0.5, y as f64 + 0.5]);
                v.shore_world.push(LonLatAlt::new(p.lon, p.lat, level));
            }
        }
    }
    v.lake = lake;
    Ok(v)
}

/// Two solve rounds (skyline + `points(cam)` control points), as autocp's refinement.
fn rounds(c: &Case, terrain: &Terrain, start: &Camera, points: &dyn Fn(&Camera) -> Vec<ControlPoint>) -> Camera {
    let opts = RefineOptions::default();
    let mut cam = start.clone();
    for _ in 0..opts.rounds {
        let pano = Panorama::render(terrain, cam.position, cam.refraction_k, &HorizonOptions::for_camera(&cam));
        let control = points(&cam);
        let input = SolveInput {
            prior: &cam,
            sigma: opts.sigma,
            control: &control,
            skyline: &c.problem.skyline,
            panorama: Some(&pano),
        };
        cam = solve(&input, None, &opts.solve).camera;
    }
    cam
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.bench.terrain.load()?;
    let mut csv = String::from(
        "id,heldout,offset_m,water_px,lake_px,shore_px,level_m,cam_above_m,med_dist_m,\
         start_h_m,start_yaw_deg,variant,h_m,dh_m,yaw_deg,success\n",
    );
    let path = a.csv.clone().unwrap_or_else(|| {
        a.bench
            .out_dir
            .join(format!("lake-probe-{}.csv", if a.all { "all" } else { "bench" }))
    });
    std::fs::create_dir_all(&a.bench.out_dir)?;
    if a.all {
        let (mut n, mut with) = (0, 0);
        for dir in sample_dirs(&a.bench.data, None, Split::All)? {
            let id = dir.file_name().unwrap().to_string_lossy().into_owned();
            let Ok(v) = lake_view(&dir, &terrain) else { continue };
            n += 1;
            with += (v.lake_px >= MIN_LAKE_PX && v.shore_px.len() >= MIN_SHORE_PX) as usize;
            let _ = writeln!(
                csv,
                "{id},{},,{},{},{},{:.1},{:.1},{:.0},,,,,,,",
                crate::geopose3k::is_heldout(&id),
                v.water_px,
                v.lake_px,
                v.shore_px.len(),
                v.level_m,
                v.cam_above_m,
                v.med_dist_m
            );
            if n % 200 == 0 {
                eprintln!("{n} samples, {with} with a lake shoreline");
            }
        }
        println!("lake coverage (all GeoPose3K): {with} of {n} samples");
        std::fs::write(&path, csv)?;
        println!("wrote {}", path.display());
        return Ok(());
    }
    let cases = bench_pose::build_cases(&a.bench, &terrain)?;
    let mut with = 0;
    for (i, c) in cases.iter().enumerate() {
        let dir = c.problem.photo_dir.clone().ok_or("lake-probe needs gp-ground")?;
        let v = lake_view(&dir, &terrain)?;
        let has = v.lake_px >= MIN_LAKE_PX && v.shore_px.len() >= MIN_SHORE_PX;
        let head = format!(
            "{},{},{},{},{},{},{:.1},{:.1},{:.0}",
            c.id,
            c.heldout,
            c.offset_m,
            v.water_px,
            v.lake_px,
            v.shore_px.len(),
            v.level_m,
            v.cam_above_m,
            v.med_dist_m
        );
        if !has {
            let _ = writeln!(csv, "{head},,,none,,,,");
            continue;
        }
        with += 1;
        let Some((start, _)) = perturbed_start(c, &terrain) else { continue };
        let s0 = score_camera(c, &start, &terrain);
        // Evenly spaced shoreline subset with its true world points (upper bound).
        let step = (v.shore_px.len() / MAX_SHORE_CPS).max(1);
        let truth_cps: Vec<ControlPoint> = (0..v.shore_px.len())
            .step_by(step)
            .map(|k| ControlPoint { map_sigma_m: 0.0, px: v.shore_px[k], world: v.shore_world[k] })
            .collect();
        let variants: [(&str, Box<dyn Fn(&Camera) -> Vec<ControlPoint>>); 3] = [
            ("sky", Box::new(|_: &Camera| Vec::new())),
            ("shore-icp", Box::new(|cam: &Camera| shoreline_control_points(cam, &v.shore_px, &v.shore_world, 60.0, MAX_SHORE_CPS))),
            ("shore-true", Box::new(|_: &Camera| truth_cps.clone())),
        ];
        for (name, f) in variants.iter() {
            let cam = rounds(c, &terrain, &start, f.as_ref());
            let r = score_camera(c, &cam, &terrain);
            let _ = writeln!(
                csv,
                "{head},{:.1},{:.3},{name},{:.1},{:.2},{:.3},{}",
                s0.horizontal_m,
                s0.yaw_deg,
                r.horizontal_m,
                r.height_m,
                r.yaw_deg,
                r.success(c.truth.agl_m)
            );
            eprintln!(
                "[{}/{}] {} {name}: start {:.0} m, refined {:.0} m / dh {:.1} m / yaw {:.2}°",
                i + 1,
                cases.len(),
                c.id,
                s0.horizontal_m,
                r.horizontal_m,
                r.height_m,
                r.yaw_deg
            );
        }
    }
    println!("lake shoreline in view: {with} of {} cases", cases.len());
    std::fs::write(&path, csv)?;
    println!("wrote {}", path.display());
    Ok(())
}
