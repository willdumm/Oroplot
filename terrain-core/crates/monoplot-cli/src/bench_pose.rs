//! `bench-pose`: a fixed, deterministic benchmark for methods that fit a camera's horizontal
//! position, height and orientation together from a skyline (and optionally control points).
//!
//! A [`Case`] is a [`Problem`] (what a method may see: the observed skyline, control points,
//! intrinsics and a prior) plus a [`Truth`] (used only for scoring). A [`Method`] turns a
//! problem into an [`Estimate`]; register new ones in [`method_by_name`]. See
//! docs/bench-pose.md for the suites, metrics and baseline numbers.
//!
//! The `gp-ground` suite derives its skylines from GeoPose3K depth maps (or photos, with
//! `--detector`): its CSVs hold only per-case numbers, and nothing derived from a photo is
//! written.

use crate::common::{Res, TerrainArgs};
use crate::geopose3k::{
    depth_skyline, detect_on, fnv1a, gt_camera, is_heldout, parse_info, percentile, perturbation,
    photo_at, read_terrain_px, sample_dirs, skyline_misfit, skyline_points, wrap_deg, Sample,
    Split, SplitMix, GEOPOSE3K, GOOD_TERRAIN_PX, SKYLINE_STEP, YAW_SEARCH_DEG,
};
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::altitude::{search_altitude, AltitudeInput, AltitudeOptions};
use monoplot::anneal::{search_anneal, skyline_scores, AnnealOptions, SkylineScores};
use monoplot::horizon::{camera_sector, render_count, skyline_row, HorizonOptions, Panorama};
use monoplot::location::{search_location, LocationOptions};
use monoplot::solve::{solve, SolveInput};
use monoplot::{
    Camera, ControlPoint, Intrinsics, Orientation, PoseSigma, PositionMode, SolveOptions,
};
use nalgebra::Vector3;
use rayon::prelude::*;
use skyline::DetectOptions;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;
use terrain::Terrain;

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub terrain: TerrainArgs,
    /// Methods to run, comma separated (see `--list-methods`).
    #[arg(long, value_delimiter = ',', default_value = "solve")]
    pub method: Vec<String>,
    /// Print the registered methods and exit.
    #[arg(long)]
    pub list_methods: bool,
    #[arg(long, value_enum, default_value_t = Suite::GpGround)]
    pub suite: Suite,
    /// GeoPose3K sample directories (both suites: synth-air places its cameras near them).
    #[arg(long)]
    pub data: PathBuf,
    /// Number of cases, stratified across the start offsets (default: 40).
    #[arg(long)]
    pub n: Option<usize>,
    /// FNV hash split of the case ids, as in eval-geopose3k.
    #[arg(long, value_enum, default_value_t = Split::All)]
    pub split: Split,
    /// Cases run at once. Keep 1 for comparable per-core timings.
    #[arg(long, default_value_t = 1)]
    pub threads: usize,
    /// Rayon threads inside one case (panorama rendering).
    #[arg(long, default_value_t = 1)]
    pub inner_threads: usize,
    /// Threads used to build the cases (not timed).
    #[arg(long, default_value_t = 2)]
    pub gen_threads: usize,
    /// gp-ground: take `terrain_px` per sample from an earlier `eval-geopose3k --out` CSV
    /// instead of rendering every sample at its GT pose.
    #[arg(long, value_name = "CSV")]
    pub terrain_px_from: Option<PathBuf>,
    /// gp-ground: use our detector's skyline on the photo instead of the depth-map skyline.
    #[arg(long)]
    pub detector: bool,
    /// Location search radius around the prior given to every case (m).
    #[arg(long, default_value_t = 1500.0)]
    pub radius: f64,
    /// Directory for `<suite>-<method>.csv` and `.md`.
    #[arg(long, default_value = ".")]
    pub out_dir: PathBuf,
    /// Also write `<suite>-<method>-diag.csv`: skyline misfits of the estimate and of the
    /// true camera under several residuals (two extra renders per case, not timed).
    #[arg(long)]
    pub diag: bool,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Suite {
    /// GeoPose3K photos with terrain_px < 5, skyline from the depth map.
    GpGround,
    /// Synthetic cameras 2 m to 3 km above the Alps DEM, skyline from our renderer.
    SynthAir,
}

impl Suite {
    fn name(self) -> &'static str {
        match self {
            Suite::GpGround => "gp-ground",
            Suite::SynthAir => "synth-air",
        }
    }
}

/// Start offsets (m) of the prior from the true horizontal position.
pub const OFFSETS_M: [f64; 4] = [0.0, 100.0, 300.0, 1000.0];
/// Height above the DEM of every prior (m): the height is unknown to the method.
pub const PRIOR_AGL_M: f64 = 1.6;
/// Starting heights of the `location` baseline (as in the web demo).
const LOCATION_HEIGHTS_M: [f64; 4] = [1.6, 40.0, 300.0, 1500.0];
const DEFAULT_N: usize = 40;

/// What a method may use.
#[derive(Debug, Clone)]
pub struct Problem {
    /// Observed skyline points `[x, y]` (px).
    pub skyline: Vec<[f64; 2]>,
    /// Control points (empty in both current suites).
    pub control: Vec<ControlPoint>,
    /// Prior camera: intrinsics and image size are exact; the position is the prior's,
    /// [`PRIOR_AGL_M`] above the DEM there (the height is unknown); orientation is a
    /// perturbed compass/IMU reading.
    pub prior: Camera,
    pub sigma: PoseSigma,
    /// The true position is within this distance of the prior (m).
    pub radius_m: f64,
    /// Solve options matching the prior (yaw/pitch search windows).
    pub solve: SolveOptions,
}

/// The ground truth, for scoring only.
#[derive(Debug, Clone)]
pub struct Truth {
    pub camera: Camera,
    /// Height of the true camera above the DEM below it (m).
    pub agl_m: f64,
}

#[derive(Debug, Clone)]
pub struct Case {
    pub id: String,
    pub heldout: bool,
    /// Horizontal distance of the prior from the truth (one of [`OFFSETS_M`]).
    pub offset_m: f64,
    pub problem: Problem,
    pub truth: Truth,
}

#[derive(Debug, Clone)]
pub struct Estimate {
    pub camera: Camera,
    /// The method's own misfit (px), if it has one.
    pub score_px: Option<f64>,
}

/// A pose-fitting method under test. It must not look at anything but the problem and the
/// terrain.
pub trait Method: Sync {
    fn name(&self) -> &'static str;
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String>;
}

/// Registered methods: add new ones here.
pub fn method_by_name(name: &str) -> Option<Box<dyn Method>> {
    if let Some(&(name, sites, yaw_starts, normal, blur)) =
        ANNEAL_VARIANTS.iter().find(|v| v.0 == name)
    {
        return Some(Box::new(AnnealMethod {
            name,
            sites,
            yaw_starts,
            normal,
            blur,
        }));
    }
    Some(match name {
        "ladder" => Box::new(Ladder),
        "location" => Box::new(Location),
        "solve" => Box::new(PlainSolve),
        _ => return None,
    })
}

pub const METHOD_NAMES: [&str; 13] = [
    "ladder",
    "location",
    "solve",
    "anneal",
    "anneal-k1",
    "anneal-k3",
    "anneal-k13",
    "anneal-k19",
    "anneal-k37",
    "anneal-y3",
    "anneal-y9",
    "anneal-vert",
    "anneal-noblur",
];

/// The search input every baseline shares.
fn altitude_input<'a>(
    p: &'a Problem,
    terrain: &'a Terrain,
    horizon: &'a HorizonOptions,
) -> AltitudeInput<'a> {
    AltitudeInput {
        terrain,
        prior: &p.prior,
        sigma: p.sigma,
        control: &p.control,
        skyline: &p.skyline,
        horizon,
        solve: &p.solve,
    }
}

/// Height ladder ([`search_altitude`]) at the prior position.
struct Ladder;

impl Method for Ladder {
    fn name(&self) -> &'static str {
        "ladder"
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let h = HorizonOptions::default();
        let r = search_altitude(&altitude_input(p, terrain, &h), &AltitudeOptions::default())
            .map_err(|e| e.to_string())?;
        Ok(Estimate {
            camera: r.solved.camera,
            score_px: Some(r.score_px),
        })
    }
}

/// Hex-grid location search ([`search_location`]) within the case radius, height searched.
struct Location;

impl Method for Location {
    fn name(&self) -> &'static str {
        "location"
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let h = HorizonOptions::default();
        let r = search_location(
            &altitude_input(p, terrain, &h),
            &LocationOptions {
                radius_m: p.radius_m,
                heights_agl: LOCATION_HEIGHTS_M.to_vec(),
                search_height: true,
            },
        )
        .map_err(|e| e.to_string())?;
        Ok(Estimate {
            camera: r.solved.camera,
            score_px: Some(r.score_px),
        })
    }
}

/// One skyline solve from the prior with the position free: a cheap reference.
struct PlainSolve;

impl Method for PlainSolve {
    fn name(&self) -> &'static str {
        "solve"
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let cam = &p.prior;
        let opts = HorizonOptions {
            sector: camera_sector(cam, (p.solve.yaw_search_deg + 3.0).to_radians()),
            ..HorizonOptions::default()
        };
        let pano = Panorama::render(terrain, cam.position, cam.refraction_k, &opts);
        let input = SolveInput {
            prior: cam,
            sigma: p.sigma,
            control: &p.control,
            skyline: &p.skyline,
            panorama: Some(&pano),
        };
        let solve_opts = SolveOptions {
            position: PositionMode::Free,
            ..p.solve
        };
        let s = solve(&input, None, &solve_opts);
        Ok(Estimate {
            score_px: s.quality.skyline_rms_px,
            camera: s.camera,
        })
    }
}


/// Annealed continuous search ([`search_anneal`]): a few sites, yaw and height starts, each
/// solved by LM over all six pose DOF with the skyline blurred from a few degrees to none.
struct AnnealMethod {
    name: &'static str,
    sites: usize,
    yaw_starts: usize,
    normal: bool,
    blur: bool,
}

/// Registered `anneal` variants: name, sites, yaw starts, normal residual, blur.
const ANNEAL_VARIANTS: [(&str, usize, usize, bool, bool); 10] = [
    ("anneal", 7, 5, true, true),
    ("anneal-k1", 1, 5, true, true),
    ("anneal-k3", 3, 5, true, true),
    ("anneal-k13", 13, 5, true, true),
    ("anneal-k19", 19, 5, true, true),
    ("anneal-k37", 37, 5, true, true),
    ("anneal-y3", 7, 3, true, true),
    ("anneal-y9", 7, 9, true, true),
    ("anneal-vert", 7, 5, false, true),
    ("anneal-noblur", 7, 5, true, false),
];

impl Method for AnnealMethod {
    fn name(&self) -> &'static str {
        self.name
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let h = HorizonOptions::default();
        let r = search_anneal(
            &altitude_input(p, terrain, &h),
            &AnnealOptions {
                radius_m: p.radius_m,
                sites: self.sites,
                yaw_starts: self.yaw_starts,
                normal: self.normal,
                blur: self.blur,
                ..AnnealOptions::default()
            },
        )
        .map_err(|e| e.to_string())?;
        if std::env::var_os("ANNEAL_DEBUG").is_some() {
            eprintln!(
                "anneal: {} renders, render {:.2} s of {:.2} s, score {:.2} px, moved {:.0} m, agl {:.0} m",
                r.renders, r.render_s, r.total_s, r.score_px, r.moved_m, r.agl_m
            );
        }
        Ok(Estimate {
            camera: r.camera,
            score_px: Some(r.score_px),
        })
    }
}

// ---------------------------------------------------------------------------------------
// Case generation

/// Index into [`OFFSETS_M`] and the start direction (rad) of a case, from its id.
pub fn offset_draw(id: &str) -> (usize, f64) {
    let mut r = SplitMix::new(&format!("{id}#offset"));
    let bucket = (r.next_u64() % OFFSETS_M.len() as u64) as usize;
    (bucket, r.unit() * std::f64::consts::TAU)
}

/// Picks `n` items spread evenly over the buckets (`key` gives an item's bucket and its
/// order within it), taking them round-robin so any prefix is balanced too.
pub fn stratified<T>(items: Vec<T>, n: usize, key: impl Fn(&T) -> (usize, u64)) -> Vec<T> {
    let mut buckets: Vec<Vec<(u64, T)>> = Vec::new();
    for it in items {
        let (b, order) = key(&it);
        if buckets.len() <= b {
            buckets.resize_with(b + 1, Vec::new);
        }
        buckets[b].push((order, it));
    }
    for b in &mut buckets {
        b.sort_by_key(|(o, _)| std::cmp::Reverse(*o));
    }
    let mut out = Vec::new();
    while out.len() < n && buckets.iter().any(|b| !b.is_empty()) {
        for b in &mut buckets {
            if out.len() < n {
                if let Some((_, it)) = b.pop() {
                    out.push(it);
                }
            }
        }
    }
    out
}

/// `p` moved `dist` m horizontally towards azimuth `dir` (rad), at `agl` above the DEM there.
fn offset_point(
    terrain: &Terrain,
    p: LonLatAlt,
    dist: f64,
    dir: f64,
    agl: f64,
) -> Option<LonLatAlt> {
    let q =
        EnuFrame::new(p).enu_to_geodetic(&Vector3::new(dist * dir.sin(), dist * dir.cos(), 0.0));
    let g = terrain.elevation(q.lon, q.lat)?;
    Some(LonLatAlt::new(q.lon, q.lat, g + agl))
}

fn solve_options() -> SolveOptions {
    SolveOptions {
        yaw_search_deg: YAW_SEARCH_DEG,
        ..SolveOptions::default()
    }
}

fn split_keep(split: Split, id: &str) -> bool {
    match split {
        Split::All => true,
        Split::Heldout => is_heldout(id),
        Split::Dev => !is_heldout(id),
    }
}

fn gp_ground_cases(a: &Args, terrain: &Terrain, pool: &rayon::ThreadPool) -> Res<Vec<Case>> {
    let dirs = sample_dirs(&a.data, None, a.split)?;
    let id_of = |d: &PathBuf| d.file_name().unwrap().to_string_lossy().into_owned();
    let good: Vec<PathBuf> = match &a.terrain_px_from {
        Some(csv) => {
            let tpx = read_terrain_px(csv)?;
            dirs.into_iter()
                .filter(|d| {
                    tpx.get(&id_of(d))
                        .copied()
                        .flatten()
                        .is_some_and(|t| t < GOOD_TERRAIN_PX)
                })
                .collect()
        }
        None => {
            eprintln!(
                "computing terrain_px for {} samples (pass --terrain-px-from to skip)",
                dirs.len()
            );
            pool.install(|| {
                dirs.into_par_iter()
                    .filter(|d| {
                        let Ok(s) = Sample::load(d) else { return false };
                        let gt = gt_camera(&s.info.pose, &GEOPOSE3K, s.depth.width, s.depth.height);
                        let opts = HorizonOptions::for_camera(&gt);
                        let pano = Panorama::render(terrain, gt.position, gt.refraction_k, &opts);
                        skyline_misfit(&gt, &pano, &depth_skyline(&s.depth))
                            .is_some_and(|m| m.0 < GOOD_TERRAIN_PX)
                    })
                    .collect()
            })
        }
    };
    let picked = stratified(good, a.n.unwrap_or(DEFAULT_N), |d| {
        let id = id_of(d);
        (offset_draw(&id).0, fnv1a(&id))
    });
    let detect = DetectOptions::default();
    let cases: Vec<Result<Case, String>> = pool.install(|| {
        picked
            .par_iter()
            .map(|d| {
                gp_ground_case(d, terrain, a.radius, a.detector.then_some(&detect))
                    .map_err(|e| e.to_string())
            })
            .collect()
    });
    let mut out = Vec::new();
    for (d, c) in picked.iter().zip(cases) {
        match c {
            Ok(c) => out.push(c),
            Err(e) => eprintln!("skipped {}: {e}", d.display()),
        }
    }
    Ok(out)
}

fn gp_ground_case(
    dir: &Path,
    terrain: &Terrain,
    radius_m: f64,
    detect: Option<&DetectOptions>,
) -> Res<Case> {
    let s = Sample::load(dir)?;
    let (w, h) = (s.depth.width, s.depth.height);
    let gt = gt_camera(&s.info.pose, &GEOPOSE3K, w, h);
    let ground = terrain
        .elevation(gt.position.lon, gt.position.lat)
        .ok_or("no DEM at the GT position")?;
    let skyline = match detect {
        None => skyline_points(&depth_skyline(&s.depth), SKYLINE_STEP),
        Some(opts) => skyline_points(
            &detect_on(&photo_at(&s.dir, w, h)?, opts).0.rows,
            SKYLINE_STEP,
        ),
    };
    let (bucket, dir_rad) = offset_draw(&s.id);
    let offset_m = OFFSETS_M[bucket];
    let pos = offset_point(terrain, gt.position, offset_m, dir_rad, PRIOR_AGL_M)
        .ok_or("no DEM at the prior")?;
    let p = perturbation(&s.id);
    let o = gt.orientation;
    let prior = gt.with_pose(
        pos,
        Orientation::new(
            (o.yaw + p.yaw_deg).rem_euclid(360.0),
            o.pitch + p.pitch_deg,
            o.roll + p.roll_deg,
        ),
    );
    Ok(Case {
        heldout: is_heldout(&s.id),
        id: s.id,
        offset_m,
        problem: Problem {
            skyline,
            control: Vec::new(),
            prior,
            sigma: PoseSigma::default(),
            radius_m,
            solve: solve_options(),
        },
        // GeoPose3K's altitude is its own DEM's height plus eye height, which can sit metres
        // under ours, out of reach of a search that keeps cameras above our ground. The truth
        // is eye height above our DEM; the depth skyline barely depends on a few metres.
        truth: Truth {
            agl_m: GEOPOSE3K.eye_height,
            camera: gt.with_pose(
                LonLatAlt::new(
                    gt.position.lon,
                    gt.position.lat,
                    ground + GEOPOSE3K.eye_height,
                ),
                gt.orientation,
            ),
        },
    })
}

/// Synthetic case pool: ids `air-0000` …; a run takes a stratified subset.
const SYNTH_POOL: usize = 2000;
/// Synthetic image: 1024 × 683 px, 60° horizontal FOV.
const SYNTH_W: u32 = 1024;
const SYNTH_H: u32 = 683;
const SYNTH_HFOV_DEG: f64 = 60.0;
const SYNTH_AGL_RANGE_M: (f64, f64) = (2.0, 3000.0);
/// Cameras are placed up to this far (m) from a GeoPose3K GT position.
const SYNTH_SPREAD_M: f64 = 3000.0;
const SYNTH_NOISE_PX: f64 = 1.5;
const SYNTH_OUTLIER_FRACTION: f64 = 0.1;
/// A case needs at least this many observed skyline points (of 256 columns).
const SYNTH_MIN_POINTS: usize = 40;

/// Standard normal draw (Box–Muller).
fn gauss(r: &mut SplitMix) -> f64 {
    let u = r.unit().max(1e-300);
    (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * r.unit()).cos()
}

/// Uniform in [lo, hi).
fn uniform(r: &mut SplitMix, lo: f64, hi: f64) -> f64 {
    lo + (hi - lo) * r.unit()
}

/// One synthetic aerial or ground case near one of `anchors` (lon, lat), fully determined by
/// `id` and `bucket` (index into [`OFFSETS_M`]).
pub fn synth_case(
    id: &str,
    bucket: usize,
    anchors: &[(f64, f64)],
    terrain: &Terrain,
    radius_m: f64,
) -> Res<Case> {
    let mut r = SplitMix::new(id);
    let f = SYNTH_W as f64 / 2.0 / (SYNTH_HFOV_DEG / 2.0).to_radians().tan();
    let intr = Intrinsics::pinhole(f, f, SYNTH_W as f64 / 2.0, SYNTH_H as f64 / 2.0);
    let offset_m = OFFSETS_M[bucket];
    for _attempt in 0..30 {
        let (alon, alat) = anchors[(r.next_u64() % anchors.len() as u64) as usize];
        let d = SYNTH_SPREAD_M * r.unit().sqrt();
        let dir = r.unit() * std::f64::consts::TAU;
        let (lo, hi) = SYNTH_AGL_RANGE_M;
        let agl = lo * (hi / lo).powf(r.unit());
        // 0 at the lowest height, 1 at the highest: higher cameras look further down.
        let t = (agl / lo).ln() / (hi / lo).ln();
        let yaw = r.unit() * 360.0;
        let pitch = uniform(&mut r, -5.0, 5.0) - 10.0 * t;
        let roll = uniform(&mut r, -3.0, 3.0);
        let (dyaw, dpitch, droll) = (
            uniform(&mut r, -30.0, 30.0),
            uniform(&mut r, -4.0, 4.0),
            uniform(&mut r, -2.0, 2.0),
        );
        let prior_dir = r.unit() * std::f64::consts::TAU;
        let noise_seed = r.next_u64();

        let Some(pos) = offset_point(terrain, LonLatAlt::new(alon, alat, 0.0), d, dir, agl) else {
            continue;
        };
        let Some(prior_pos) = offset_point(terrain, pos, offset_m, prior_dir, PRIOR_AGL_M) else {
            continue;
        };
        let truth = Camera::new(
            pos,
            Orientation::new(yaw, pitch, roll),
            intr,
            SYNTH_W,
            SYNTH_H,
        );
        let opts = HorizonOptions::for_camera(&truth).reach_for_height(agl);
        let pano = Panorama::render(terrain, truth.position, truth.refraction_k, &opts);
        let mut noise = SplitMix(noise_seed);
        let h = SYNTH_H as f64;
        let skyline: Vec<[f64; 2]> = (0..SYNTH_W)
            .step_by(SKYLINE_STEP)
            .filter_map(|x| {
                let x = x as f64 + 0.5;
                let y = skyline_row(&truth, &pano, x)?;
                // Draw both every time so the stream does not depend on which branch runs.
                let (outlier, u, g) = (
                    noise.unit() < SYNTH_OUTLIER_FRACTION,
                    noise.unit(),
                    gauss(&mut noise),
                );
                let y = if outlier && y < h - 6.0 {
                    // A detector that locked onto a nearer ridge or a foreground edge.
                    y + 5.0 + u * (h - 1.0 - y - 5.0)
                } else {
                    (y + SYNTH_NOISE_PX * g).clamp(0.0, h)
                };
                Some([x, y])
            })
            .collect();
        if skyline.len() < SYNTH_MIN_POINTS {
            continue;
        }
        let prior = truth.with_pose(
            prior_pos,
            Orientation::new((yaw + dyaw).rem_euclid(360.0), pitch + dpitch, roll + droll),
        );
        return Ok(Case {
            id: id.to_string(),
            heldout: is_heldout(id),
            offset_m,
            problem: Problem {
                skyline,
                control: Vec::new(),
                prior,
                sigma: PoseSigma::default(),
                radius_m,
                solve: solve_options(),
            },
            truth: Truth {
                camera: truth,
                agl_m: agl,
            },
        });
    }
    Err(format!("{id}: no usable camera in 30 attempts").into())
}

/// GeoPose3K GT positions (lon, lat) where our DEM fits (terrain_px < 5 when known).
fn anchors(a: &Args) -> Res<Vec<(f64, f64)>> {
    let tpx = a
        .terrain_px_from
        .as_deref()
        .map(read_terrain_px)
        .transpose()?;
    let mut out = Vec::new();
    for d in sample_dirs(&a.data, None, Split::All)? {
        let id = d.file_name().unwrap().to_string_lossy().into_owned();
        if tpx.as_ref().is_some_and(|m| {
            !m.get(&id)
                .copied()
                .flatten()
                .is_some_and(|t| t < GOOD_TERRAIN_PX)
        }) {
            continue;
        }
        if let Ok(info) = std::fs::read_to_string(d.join("info.txt"))
            .map_err(|e| e.to_string())
            .and_then(|t| parse_info(&t).map_err(|e| e.to_string()))
        {
            out.push((info.pose.lon, info.pose.lat));
        }
    }
    if out.is_empty() {
        return Err("no GeoPose3K positions found under --data".into());
    }
    Ok(out)
}

fn synth_air_cases(a: &Args, terrain: &Terrain, pool: &rayon::ThreadPool) -> Res<Vec<Case>> {
    let anchors = anchors(a)?;
    let ids: Vec<(String, usize)> = (0..SYNTH_POOL)
        .map(|k| (format!("air-{k:04}"), k % OFFSETS_M.len()))
        .filter(|(id, _)| split_keep(a.split, id))
        .collect();
    let picked = stratified(ids, a.n.unwrap_or(DEFAULT_N), |(id, b)| (*b, fnv1a(id)));
    let cases: Vec<Result<Case, String>> = pool.install(|| {
        picked
            .par_iter()
            .map(|(id, b)| {
                synth_case(id, *b, &anchors, terrain, a.radius).map_err(|e| e.to_string())
            })
            .collect()
    });
    let mut out = Vec::new();
    for c in cases {
        match c {
            Ok(c) => out.push(c),
            Err(e) => eprintln!("skipped {e}"),
        }
    }
    Ok(out)
}

// ---------------------------------------------------------------------------------------
// Running and scoring

/// One case's result.
#[derive(Debug, Clone, Default)]
pub struct Outcome {
    pub horizontal_m: f64,
    /// Estimated minus true altitude (m).
    pub height_m: f64,
    pub est_agl_m: f64,
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub score_px: Option<f64>,
    pub wall_ms: f64,
    /// Process CPU time and panorama renders, only with `--threads 1`.
    pub cpu_ms: Option<f64>,
    pub renders: Option<u64>,
    pub error: String,
    /// The estimated camera (for `--diag`).
    pub est: Option<Camera>,
}

impl Outcome {
    fn failed(&self) -> bool {
        !self.error.is_empty()
    }

    /// Horizontal < 30 m, |height| < max(5 m, 10% of the true height above ground) and
    /// |yaw| < 1°.
    pub fn success(&self, truth_agl: f64) -> bool {
        !self.failed()
            && self.horizontal_m < 30.0
            && self.height_m.abs() < (0.1 * truth_agl).max(5.0)
            && self.yaw_deg.abs() < 1.0
    }
}

fn score(case: &Case, est: &Estimate, terrain: &Terrain) -> Outcome {
    let (e, g) = (&est.camera, &case.truth.camera);
    let d = EnuFrame::new(g.position).geodetic_to_enu(e.position);
    let ground = terrain
        .elevation(e.position.lon, e.position.lat)
        .unwrap_or(f64::NAN);
    Outcome {
        horizontal_m: d.x.hypot(d.y),
        height_m: e.position.alt - g.position.alt,
        est_agl_m: e.position.alt - ground,
        yaw_deg: wrap_deg(e.orientation.yaw - g.orientation.yaw),
        pitch_deg: wrap_deg(e.orientation.pitch - g.orientation.pitch),
        roll_deg: wrap_deg(e.orientation.roll - g.orientation.roll),
        score_px: est.score_px,
        est: Some(e.clone()),
        ..Outcome::default()
    }
}

/// CPU time (user + system) of this whole process (ms), from /proc (Linux only).
fn process_cpu_ms() -> Option<f64> {
    let s = std::fs::read_to_string("/proc/self/stat").ok()?;
    let f: Vec<&str> = s.rsplit_once(')')?.1.split_whitespace().collect();
    // Fields 14 and 15 of stat(5); f[0] is field 3. Clock ticks are 100 Hz on Linux.
    let ticks: f64 = f.get(11)?.parse::<f64>().ok()? + f.get(12)?.parse::<f64>().ok()?;
    Some(ticks * 10.0)
}

fn run_method(
    cases: &[Case],
    m: &dyn Method,
    terrain: &Terrain,
    threads: usize,
    inner: usize,
) -> Res<Vec<Outcome>> {
    let next = AtomicUsize::new(0);
    let out: Mutex<Vec<Option<Outcome>>> = Mutex::new(vec![None; cases.len()]);
    let serial = threads <= 1;
    std::thread::scope(|sc| -> Res<()> {
        let mut handles = Vec::new();
        for _ in 0..threads.max(1) {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(inner.max(1))
                .build()?;
            let (next, out) = (&next, &out);
            handles.push(sc.spawn(move || loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(case) = cases.get(i) else { break };
                let (r0, c0) = (render_count(), process_cpu_ms());
                let t = Instant::now();
                let est = pool.install(|| m.run(&case.problem, terrain));
                let wall_ms = t.elapsed().as_secs_f64() * 1e3;
                let (r1, c1) = (render_count(), process_cpu_ms());
                let mut o = match est {
                    Ok(e) => score(case, &e, terrain),
                    Err(e) => Outcome {
                        error: e,
                        ..Outcome::default()
                    },
                };
                o.wall_ms = wall_ms;
                if serial {
                    o.renders = Some(r1 - r0);
                    o.cpu_ms = c0.zip(c1).map(|(a, b)| b - a);
                }
                out.lock().unwrap()[i] = Some(o);
                let done = i + 1;
                if done.is_multiple_of(10) || done == cases.len() {
                    eprintln!("{}: {done}/{} cases", m.name(), cases.len());
                }
            }));
        }
        for h in handles {
            h.join().map_err(|_| "a benchmark thread panicked")?;
        }
        Ok(())
    })?;
    Ok(out
        .into_inner()
        .unwrap()
        .into_iter()
        .map(|o| o.expect("every case ran"))
        .collect())
}

const CSV_HEADER: &str =
    "suite,method,id,heldout,offset_m,true_agl_m,true_pitch_deg,skyline_points,\
horizontal_err_m,height_err_m,height_rel_err,est_agl_m,yaw_err_deg,pitch_err_deg,roll_err_deg,\
score_px,wall_ms,cpu_ms,renders,success,error";

fn csv_line(suite: &str, method: &str, c: &Case, o: &Outcome) -> String {
    let num = |v: f64, p: usize| {
        if v.is_finite() {
            format!("{v:.p$}")
        } else {
            String::new()
        }
    };
    let opt = |v: Option<f64>, p: usize| v.map_or(String::new(), |v| num(v, p));
    let ok = !o.failed();
    let f = |v: f64, p: usize| if ok { num(v, p) } else { String::new() };
    format!(
        "{suite},{method},{},{},{},{:.2},{:.3},{},{},{},{},{},{},{},{},{},{:.1},{},{},{},{}",
        c.id.replace(',', ";"),
        c.heldout,
        c.offset_m,
        c.truth.agl_m,
        c.truth.camera.orientation.pitch,
        c.problem.skyline.len(),
        f(o.horizontal_m, 2),
        f(o.height_m, 2),
        f(o.height_m / c.truth.agl_m.max(1.0), 4),
        f(o.est_agl_m, 2),
        f(o.yaw_deg, 3),
        f(o.pitch_deg, 3),
        f(o.roll_deg, 3),
        opt(o.score_px, 3),
        o.wall_ms,
        opt(o.cpu_ms, 0),
        o.renders.map_or(String::new(), |r| r.to_string()),
        o.success(c.truth.agl_m),
        o.error.replace([',', '\n'], ";"),
    )
}

/// Median and p90 of `v` (failures count as +∞); "–" when empty.
fn med_p90(mut v: Vec<f64>) -> (String, String) {
    if v.is_empty() {
        return ("–".into(), "–".into());
    }
    v.sort_by(f64::total_cmp);
    let fmt = |x: f64| {
        if !x.is_finite() {
            "fail".to_string()
        } else if x >= 100.0 {
            format!("{x:.0}")
        } else if x >= 10.0 {
            format!("{x:.1}")
        } else {
            format!("{x:.2}")
        }
    };
    (fmt(percentile(&v, 0.5)), fmt(percentile(&v, 0.9)))
}

fn table_row(label: &str, sel: &[(&Case, &Outcome)]) -> String {
    let err = |f: fn(&Outcome) -> f64| -> Vec<f64> {
        sel.iter()
            .map(|(_, o)| {
                if o.failed() {
                    f64::INFINITY
                } else {
                    f(o).abs()
                }
            })
            .collect()
    };
    let (h50, h90) = med_p90(err(|o| o.horizontal_m));
    let (z50, z90) = med_p90(err(|o| o.height_m));
    let (y50, y90) = med_p90(err(|o| o.yaw_deg));
    let (p50, p90) = med_p90(err(|o| o.pitch_deg));
    let (t50, t90) = med_p90(sel.iter().map(|(_, o)| o.wall_ms / 1e3).collect());
    let (r50, _) = med_p90(
        sel.iter()
            .filter_map(|(_, o)| o.renders.map(|r| r as f64))
            .collect(),
    );
    let ok = sel.iter().filter(|(c, o)| o.success(c.truth.agl_m)).count();
    let succ = if sel.is_empty() {
        0.0
    } else {
        100.0 * ok as f64 / sel.len() as f64
    };
    format!(
        "| {label} | {} | {h50} / {h90} | {z50} / {z90} | {y50} / {y90} | {p50} / {p90} | {succ:.0}% | {t50} / {t90} | {r50} |\n",
        sel.len()
    )
}

/// Markdown summary: by start offset, and by true height above ground.
pub fn summary(title: &str, cases: &[Case], outs: &[Outcome]) -> String {
    let pairs: Vec<(&Case, &Outcome)> = cases.iter().zip(outs).collect();
    let head = "| {k} | n | horiz m (med / p90) | \\|Δh\\| m | \\|yaw\\| ° | \\|pitch\\| ° | success | time s | renders |\n\
                |---|---|---|---|---|---|---|---|---|\n";
    let mut s = format!("### {title}\n\n");
    s += &head.replace("{k}", "offset");
    for off in OFFSETS_M {
        let sel: Vec<_> = pairs
            .iter()
            .copied()
            .filter(|(c, _)| c.offset_m == off)
            .collect();
        s += &table_row(&format!("{off:.0} m"), &sel);
    }
    s += &table_row("all", &pairs);
    s += "\n";
    s += &head.replace("{k}", "true AGL");
    for (label, lo, hi) in [
        ("< 30 m", 0.0, 30.0),
        ("30–300 m", 30.0, 300.0),
        ("≥ 300 m", 300.0, f64::INFINITY),
    ] {
        let sel: Vec<_> = pairs
            .iter()
            .copied()
            .filter(|(c, _)| (lo..hi).contains(&c.truth.agl_m))
            .collect();
        if !sel.is_empty() {
            s += &table_row(label, &sel);
        }
    }
    let failed = outs.iter().filter(|o| o.failed()).count();
    let _ = writeln!(
        s,
        "\nsuccess = horizontal < 30 m and |Δh| < max(5 m, 10% AGL) and |yaw| < 1°; {failed} method errors (counted as fail)."
    );
    s
}

pub fn run(a: Args) -> Res<()> {
    if a.list_methods {
        for m in METHOD_NAMES {
            println!("{m}");
        }
        return Ok(());
    }
    let methods: Vec<Box<dyn Method>> = a
        .method
        .iter()
        .map(|n| {
            method_by_name(n.trim())
                .ok_or_else(|| format!("unknown method '{n}' (known: {})", METHOD_NAMES.join(", ")))
        })
        .collect::<Result<_, _>>()?;
    let terrain = a.terrain.load()?;
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.gen_threads.max(1))
        .build()?;
    let t = Instant::now();
    let cases = match a.suite {
        Suite::GpGround => gp_ground_cases(&a, &terrain, &pool)?,
        Suite::SynthAir => synth_air_cases(&a, &terrain, &pool)?,
    };
    eprintln!(
        "{} cases built in {:.1} s",
        cases.len(),
        t.elapsed().as_secs_f64()
    );
    let suite = match (a.suite, a.detector) {
        (Suite::GpGround, true) => "gp-ground-detector",
        (s, _) => s.name(),
    };
    std::fs::create_dir_all(&a.out_dir)?;
    for m in &methods {
        let outs = run_method(&cases, m.as_ref(), &terrain, a.threads, a.inner_threads)?;
        let mut csv = format!("{CSV_HEADER}\n");
        for (c, o) in cases.iter().zip(&outs) {
            csv += &csv_line(suite, m.name(), c, o);
            csv.push('\n');
        }
        let stem = a.out_dir.join(format!("{suite}-{}", m.name()));
        let csv_path = stem.with_extension("csv");
        std::fs::write(&csv_path, csv).map_err(|e| format!("{}: {e}", csv_path.display()))?;
        let title = format!(
            "{suite} × {} (n {}, split {:?}, threads {}, inner {})",
            m.name(),
            cases.len(),
            a.split,
            a.threads,
            a.inner_threads
        );
        let md = summary(&title, &cases, &outs);
        let md_path = stem.with_extension("md");
        std::fs::write(&md_path, &md).map_err(|e| format!("{}: {e}", md_path.display()))?;
        println!(
            "{md}\nwrote {} and {}\n",
            csv_path.display(),
            md_path.display()
        );
        if a.diag {
            let path = a.out_dir.join(format!("{suite}-{}-diag.csv", m.name()));
            std::fs::write(&path, diag_csv(&cases, &outs, &terrain, &pool))
                .map_err(|e| format!("{}: {e}", path.display()))?;
            println!("wrote {}\n", path.display());
        }
    }
    Ok(())
}

/// Per case: the skyline misfit of the estimate and of the true camera under several
/// residuals ([`skyline_scores`], each against a full-resolution panorama rendered at that
/// camera), to tell search failures (the truth scores better) from information limits (the
/// wrong estimate scores as well as the truth or better). Not timed.
fn diag_csv(cases: &[Case], outs: &[Outcome], terrain: &Terrain, pool: &rayon::ThreadPool) -> String {
    let h = HorizonOptions::default();
    let cols = |s: Option<SkylineScores>| match s {
        Some(s) => format!(
            "{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
            s.vertical, s.normal, s.chamfer, s.blurred[0], s.blurred[1], s.blurred[2]
        ),
        None => ",,,,,".to_string(),
    };
    let rows: Vec<String> = pool.install(|| {
        cases
            .par_iter()
            .zip(outs)
            .map(|(c, o)| {
                let sky = &c.problem.skyline;
                let est = o
                    .est
                    .as_ref()
                    .and_then(|e| skyline_scores(terrain, e, sky, &h));
                let gt = skyline_scores(terrain, &c.truth.camera, sky, &h);
                format!(
                    "{},{},{:.2},{},{:.2},{:.3},{},{}",
                    c.id.replace(',', ";"),
                    c.offset_m,
                    c.truth.agl_m,
                    o.success(c.truth.agl_m),
                    o.horizontal_m,
                    o.yaw_deg,
                    cols(est),
                    cols(gt)
                )
            })
            .collect()
    });
    let head = |p: &str| {
        ["vert", "normal", "chamfer", "blur2", "blur1", "blur05"]
            .map(|k| format!("{p}_{k}"))
            .join(",")
    };
    let mut s = format!(
        "id,offset_m,true_agl_m,success,horizontal_err_m,yaw_err_deg,{},{}\n",
        head("est"),
        head("gt")
    );
    for r in rows {
        s += &r;
        s.push('\n');
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::synthetic_terrain;

    #[test]
    fn stratified_is_balanced_and_deterministic() {
        let ids: Vec<String> = (0..200).map(|i| format!("s{i}")).collect();
        let key = |id: &String| (offset_draw(id).0, fnv1a(id));
        let a = stratified(ids.clone(), 20, key);
        assert_eq!(a, stratified(ids.clone(), 20, key));
        let mut counts = [0; 4];
        for id in &a {
            counts[offset_draw(id).0] += 1;
        }
        assert_eq!(counts, [5, 5, 5, 5]);
        // A smaller run is a prefix of a larger one.
        assert_eq!(stratified(ids, 8, key), a[..8].to_vec());
    }

    #[test]
    fn synthetic_cases_are_deterministic() {
        let (lon, lat) = (7.7, 46.0);
        let t = synthetic_terrain(lon, lat, 64 << 20).unwrap();
        let anchors = [(lon, lat), (lon + 0.01, lat - 0.01)];
        let a = synth_case("air-0001", 2, &anchors, &t, 1500.0).unwrap();
        let b = synth_case("air-0001", 2, &anchors, &t, 1500.0).unwrap();
        assert_eq!(a.problem.skyline, b.problem.skyline);
        assert_eq!(a.problem.prior.position, b.problem.prior.position);
        assert_eq!(a.problem.prior.orientation, b.problem.prior.orientation);
        assert_eq!(a.truth.camera.position, b.truth.camera.position);
        assert!(a.problem.skyline.len() >= SYNTH_MIN_POINTS);
        assert!((SYNTH_AGL_RANGE_M.0..SYNTH_AGL_RANGE_M.1).contains(&a.truth.agl_m));
        // The prior is the bucket's distance from the truth, at eye height above the DEM.
        let d = EnuFrame::new(a.truth.camera.position).geodetic_to_enu(a.problem.prior.position);
        assert!((d.x.hypot(d.y) - OFFSETS_M[2]).abs() < 1.0, "{d:?}");
        let c = synth_case("air-0002", 2, &anchors, &t, 1500.0).unwrap();
        assert_ne!(a.truth.camera.position, c.truth.camera.position);
    }
}
