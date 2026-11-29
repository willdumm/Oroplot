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

use crate::autocp_probe::{ComboAutoCp, EdgeSource};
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
use monoplot::combo::{rerank_with_control, search_combo, ComboOptions, CONTROL_SIGMA_PX};
use monoplot::horizon::{camera_sector, render_count, skyline_row, HorizonOptions, Panorama};
use monoplot::dense::{screen_at, search_dense, solve_at, DenseOptions};
use monoplot::location::{search_location, LocationOptions};
use monoplot::ctrl1::{
    compare_joint, polish_exact, polish_surrogate, refine_surrogate, search_ctrl1, Ctrl1Input, Ctrl1Options, ExactOptions,
};
use monoplot::ctrl::{information_at, observability, solve_ctrl, CtrlInput, CtrlOptions, HeightMode, UNOBSERVABLE};
use monoplot::project::unproject;
use monoplot::solve::{solve, SolveInput};
use monoplot::vote::{search_vote, IndexOptions, StackOptions, VoteSearchOptions, INDEX_HEIGHTS_M};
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
use terrain::{RayCastOptions, Terrain};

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
    /// Give each case this many control points, each pixel with 2 px noise (see
    /// `--ctrl-place`).
    #[arg(long, default_value_t = 0)]
    pub ctrl: usize,
    /// Where the control points are: `ridge` (one visible mid-distance ridge or peak point;
    /// only with `--ctrl 1`) or `mixed` (points of the true view spread over the image
    /// below the skyline; gp-ground takes them from the depth map, heights from our DEM).
    #[arg(long, value_enum, default_value_t = CtrlPlace::Ridge)]
    pub ctrl_place: CtrlPlace,
    /// Make one control point (the last) a gross outlier: its map point moved 300–1000 m.
    #[arg(long)]
    pub ctrl_outlier: bool,
    /// Also write `<suite>-<method>-joint.csv`: the estimate and the truth, both polished,
    /// compared by the joint cost (skyline, control point, priors; not timed, oracle).
    #[arg(long)]
    pub joint: bool,
    /// Only write `<suite>-polish.csv`: the true camera polished with variations of the ctrl1
    /// cost and data (an oracle audit; needs `--ctrl 1`).
    #[arg(long)]
    pub polish_audit: bool,
    /// Move every control point's map point this far (m), each in its own random direction.
    #[arg(long, default_value_t = 0.0)]
    pub ctrl_shift: f64,
    /// The map σ (m) each control point carries (e.g. the shift / √2 a map zoom would give).
    #[arg(long, default_value_t = 0.0)]
    pub ctrl_map_sigma: f64,
    /// gp-ground control points: `gt` keeps the photo's pixels, i.e. the camera that also
    /// rendered the observed skyline, whose height differs from the scored truth by metres
    /// (as a real click would); `truth` reprojects them through the scored truth camera
    /// (exact by construction; the skyline still comes from the other one).
    #[arg(long, value_enum, default_value_t = GpPoints::Gt)]
    pub gp_points: GpPoints,
    /// Drop the observed skyline (control points only).
    #[arg(long)]
    pub no_skyline: bool,
    /// Start offsets (m) of the prior, comma separated (default 0,100,300,1000).
    #[arg(long, value_delimiter = ',')]
    pub offsets: Option<Vec<f64>>,
    /// The prior's altitude: `none` (1.6 m above the DEM at the prior, i.e. unknown) or
    /// `gps` (the true altitude plus 10 m Gaussian noise).
    #[arg(long, value_enum, default_value_t = PriorAlt::None)]
    pub prior_alt: PriorAlt,
    /// Instead of running methods, write `<suite><tag>-fisher.md`: median σ at the true
    /// pose for the first K ∈ {1, 2, 3, 4, 6} control points, with and without the
    /// skyline and the ground constraint (needs `--ctrl 6 --ctrl-place mixed`).
    #[arg(long)]
    pub fisher: bool,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum CtrlPlace {
    Ridge,
    Mixed,
    /// One random point of the true view among the nearest fifth, the middle fifth or the
    /// farthest fifth of the candidates of `mixed`.
    Near,
    Mid,
    Far,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpPoints {
    Truth,
    Gt,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum PriorAlt {
    None,
    Gps,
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
static OFFSETS: std::sync::OnceLock<Vec<f64>> = std::sync::OnceLock::new();

/// The start offsets of this run (`--offsets`, else [`OFFSETS_M`]).
pub fn offsets() -> &'static [f64] {
    OFFSETS.get().map_or(&OFFSETS_M, |v| v.as_slice())
}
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
    /// Control points (`--ctrl`; none by default).
    pub control: Vec<ControlPoint>,
    /// Prior camera: intrinsics and image size are exact; the position is the prior's,
    /// [`PRIOR_AGL_M`] above the DEM there (the height is unknown) unless `alt_known`;
    /// orientation is a perturbed compass/IMU reading.
    pub prior: Camera,
    /// The prior's altitude is a GPS reading (`--prior-alt gps`, σ 10 m) rather than a
    /// placeholder.
    pub alt_known: bool,
    pub sigma: PoseSigma,
    /// The true position is within this distance of the prior (m).
    pub radius_m: f64,
    /// Solve options matching the prior (yaw/pitch search windows).
    pub solve: SolveOptions,
    /// gp-ground: the GeoPose3K sample directory, for methods that look at the photo
    /// (`combo-autocp`). The `-oracle` variant also reads its depth map, which is the truth.
    pub photo_dir: Option<PathBuf>,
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
    /// A ranked set of distinct places with relative weights (summing to 1) and calibrated probabilities, best first,
    /// for methods that return one (empty: the single `camera`).
    pub places: Vec<(Camera, f64, f64)>,
    /// With a control point: the place it picked from `places` before re-solving.
    pub picked: Option<Camera>,
    /// Reported position σ (m): horizontal (√ of the east and north variances), weakest 3-D
    /// direction, and horizontal including the spread of the returned places.
    pub sigma: Option<[f64; 3]>,
}

/// A pose-fitting method under test. It must not look at anything but the problem and the
/// terrain.
pub trait Method: Sync {
    fn name(&self) -> &'static str;
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String>;
    /// A diagnostic line about the truth (e.g. the method's score there), printed with
    /// `BENCH_DIAG=1`; never part of the estimate.
    fn diagnose(&self, _p: &Problem, _truth: &Truth, _terrain: &Terrain) -> Option<String> {
        None
    }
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
        "dense" => Box::new(Dense),
        "combo-autocp" => Box::new(ComboAutoCp { name: "combo-autocp", source: EdgeSource::Photo }),
        "combo-autocp-oracle" => Box::new(ComboAutoCp { name: "combo-autocp-oracle", source: EdgeSource::Oracle }),
        "combo-refine" => Box::new(ComboAutoCp { name: "combo-refine", source: EdgeSource::Off }),
        "combo" => Box::new(ComboMethod { name: "combo", fast: true, ctrl_search: false }),
        "combo-ctrl" => Box::new(ComboMethod { name: "combo-ctrl", fast: true, ctrl_search: true }),
        "combo-slow" => Box::new(ComboMethod { name: "combo-slow", fast: false, ctrl_search: false }),
        "ladder" => Box::new(Ladder),
        "location" => Box::new(Location),
        "solve" => Box::new(PlainSolve { name: "solve", position: PositionMode::Free }),
        "solve-auto" => Box::new(PlainSolve { name: "solve-auto", position: PositionMode::Auto }),
        "ctrl" => Box::new(CtrlMethod { name: "ctrl", ground: false, combo: false }),
        "ctrl-ground" => Box::new(CtrlMethod { name: "ctrl-ground", ground: true, combo: false }),
        "ctrl-combo" => Box::new(CtrlMethod { name: "ctrl-combo", ground: false, combo: true }),
        "ctrl1" => Box::new(Ctrl1Method { name: "ctrl1", ground: false, k0: false, rank_only: false, map_m: 0.0, sur: false }),
        "ctrl1-k0" => Box::new(Ctrl1Method { name: "ctrl1-k0", ground: false, k0: true, rank_only: false, map_m: 0.0, sur: false }),
        "ctrl1-rank" => Box::new(Ctrl1Method { name: "ctrl1-rank", ground: false, k0: false, rank_only: true, map_m: 0.0, sur: false }),
        "ctrl1-map20" => Box::new(Ctrl1Method { name: "ctrl1-map20", ground: false, k0: false, rank_only: false, map_m: 20.0, sur: false }),
        "ctrl1-sur" => Box::new(Ctrl1Method { name: "ctrl1-sur", ground: false, k0: false, rank_only: false, map_m: 0.0, sur: true }),
        "ctrl1-ground" => Box::new(Ctrl1Method { name: "ctrl1-ground", ground: true, k0: false, rank_only: false, map_m: 0.0, sur: false }),
        "ctrl1m" => Box::new(Ctrl1Main { name: "ctrl1m", ground: false }),
        "ctrl1m-ground" => Box::new(Ctrl1Main { name: "ctrl1m-ground", ground: true }),
        "ctrl1-ground-k0" => Box::new(Ctrl1Method { name: "ctrl1-ground-k0", ground: true, k0: true, rank_only: false, map_m: 0.0, sur: false }),
        "vote" => Box::new(Vote { name: "vote", verify: 4, refine: true }),
        "vote-norefine" => Box::new(Vote { name: "vote-norefine", verify: 6, refine: false }),
        "vote-k8" => Box::new(Vote { name: "vote-k8", verify: 8, refine: true }),
        _ => return None,
    })
}

pub const METHOD_NAMES: [&str; 36] = [
    "ctrl1m",
    "ctrl1m-ground",
    "ctrl1",
    "ctrl1-k0",
    "ctrl1-rank",
    "ctrl1-map20",
    "ctrl1-sur",
    "ctrl1-ground",
    "ctrl1-ground-k0",
    "solve-auto",
    "ctrl",
    "ctrl-ground",
    "ctrl-combo",
    "combo-autocp",
    "combo-autocp-oracle",
    "combo-refine",
    "ladder",
    "location",
    "solve",
    "dense",
    "combo",
    "combo-slow",
    "combo-ctrl",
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
    "vote",
    "vote-norefine",
    "vote-k8",
];

/// The search input every baseline shares.
pub(crate) fn altitude_input<'a>(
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
            places: Vec::new(),
            picked: None,
            sigma: None,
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
            places: Vec::new(),
            picked: None,
            sigma: None,
        })
    }
}

/// The `dense` method's options for a problem; `DENSE_*` environment variables override
/// some of them for experiments (`DENSE_SPACING`, `DENSE_BINS`, `DENSE_STEP`,
/// `DENSE_SEEDS`, `DENSE_FINALISTS`).
fn dense_options(p: &Problem) -> DenseOptions {
    let env = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<f64>().ok());
    let d = DenseOptions::default();
    DenseOptions {
        radius_m: p.radius_m,
        spacing_m: env("DENSE_SPACING").unwrap_or(d.spacing_m),
        screen_bins_coarse: env("DENSE_BINS").unwrap_or(d.screen_bins_coarse),
        screen_step_coarse: env("DENSE_STEP").unwrap_or(d.screen_step_coarse),
        lm_screen: env("DENSE_LM").map_or(d.lm_screen, |v| v as usize),
        refine_seeds: env("DENSE_SEEDS").map_or(d.refine_seeds, |v| v as usize),
        finalists: env("DENSE_FINALISTS").map_or(d.finalists, |v| v as usize),
        ..d
    }
}

/// Dense skyline-only screening of positions × heights, then LM on the best
/// ([`search_dense`]), within the case radius.
struct Dense;

impl Method for Dense {
    fn name(&self) -> &'static str {
        "dense"
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let h = HorizonOptions::default();
        let r = search_dense(
            &altitude_input(p, terrain, &h),
            &dense_options(p),
        )
        .map_err(|e| e.to_string())?;
        if std::env::var_os("DENSE_DEBUG").is_some() {
            let best = r.screened.iter().map(|s| s.score_px).fold(f64::INFINITY, f64::min);
            eprintln!(
                "dense: {} screened in {} marches (best {best:.2} px), {} polish solves, final {:.2} px at {:.0} m AGL, moved {:.0} m",
                r.screened.len(),
                r.marches,
                r.polish_solves,
                r.score_px,
                r.agl_m,
                r.moved_m
            );
        }
        Ok(Estimate {
            camera: r.solved.camera,
            score_px: Some(r.score_px),
            places: Vec::new(),
            picked: None,
            sigma: None,
        })
    }
    fn diagnose(&self, p: &Problem, truth: &Truth, terrain: &Terrain) -> Option<String> {
        let h = HorizonOptions::default();
        let input = altitude_input(p, terrain, &h);
        let opts = dense_options(p);
        let v = EnuFrame::new(p.prior.position).geodetic_to_enu(truth.camera.position);
        let mut screens = String::new();
        for (bins, step) in [(1.0, 1.0), (2.0, 2.0), (2.0, 5.0), (5.0, 5.0)] {
            let o = DenseOptions {
                screen_bins_coarse: bins,
                screen_step_coarse: step,
                ..opts.clone()
            };
            let s = screen_at(&input, &o, v.x, v.y, &[truth.agl_m]);
            let _ = write!(
                screens,
                " {bins}/{step}: {:.2}",
                s.first().map_or(f64::NAN, |s| s.score_px)
            );
        }
        let (_, score) = solve_at(&input, &opts, &truth.camera);
        Some(format!(
            "at truth: screen (bins/step coarse){screens} px, solve {score:.2} px"
        ))
    }
}

/// The information-following control-point solve ([`solve_ctrl`]; docs/experiments/ctrl.md).
/// Height: on the ground (`ground`), the GPS altitude when the problem has one, else
/// unknown. With `combo`, the places of a [`search_combo`] are extra starting poses.
struct CtrlMethod {
    name: &'static str,
    ground: bool,
    combo: bool,
}

impl Method for CtrlMethod {
    fn name(&self) -> &'static str {
        self.name
    }
    fn diagnose(&self, p: &Problem, truth: &Truth, _terrain: &Terrain) -> Option<String> {
        let mut g = monoplot::ctrl::DIAG_FITS.lock().unwrap();
        let v = g.as_mut()?.remove(&p.prior.position.lon.to_bits())?;
        let f = truth.camera.frame();
        let mut s = format!("CDIAG K={}", p.control.len());
        for d in v {
            if d.0.is_nan() {
                s += &format!(" |extra={:.1}", d.2);
                continue;
            }
            let e = f.geodetic_to_enu(geo_util::LonLatAlt { lon: d.0, lat: d.1, alt: d.2 });
            let dy = ((d.3 - truth.camera.orientation.yaw + 180.0).rem_euclid(360.0) - 180.0).abs();
            s += &format!(" |{} h={:.1} yaw={:.3} inl={} sky={:.3}/{} cp={:.3}/{} sig={:.3}", if d.10 { "F" } else { "c" }, e.xy().norm(), dy, d.4, d.5, d.6, d.7, d.8, d.9);
        }
        Some(s)
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let h = HorizonOptions::default();
        let starts: Vec<Camera> = if self.combo && !p.skyline.is_empty() {
            let input = altitude_input(p, terrain, &h);
            let r = search_combo(&input, &combo_options(p, true, false)).map_err(|e| e.to_string())?;
            r.places.iter().map(|q| q.camera.clone()).collect()
        } else {
            Vec::new()
        };
        let height = if self.ground {
            HeightMode::Ground
        } else if p.alt_known {
            HeightMode::Prior
        } else {
            HeightMode::Unknown
        };
        let sigma = PoseSigma {
            vertical_m: if p.alt_known { GPS_ALT_SIGMA_M } else { p.sigma.vertical_m },
            ..p.sigma
        };
        let mut solve = p.solve.clone();
        if std::env::var_os("CTRL_SKY_K").is_some() {
            solve.skyline_sigma_px *= (p.control.len() as f64 - 2.0).max(1.0).sqrt();
        }
        let r = solve_ctrl(
            &CtrlInput {
                terrain,
                prior: &p.prior,
                sigma,
                control: &p.control,
                skyline: &p.skyline,
                horizon: &h,
                solve: &solve,
                starts: &starts,
            },
            &CtrlOptions {
                height,
                radius_m: p.radius_m,
                estimate_map_sigma: std::env::var_os("CTRL_NO_ESTIMATE").is_none(),
                balance_skyline: std::env::var_os("CTRL_NO_BALANCE").is_none(),
                ..CtrlOptions::default()
            },
        )
        .map_err(|e| e.to_string())?;
        let extra = r.extra_map_sigma_m;
        if std::env::var_os("BENCH_DIAG").is_some() {
            let mut g = monoplot::ctrl::DIAG_FITS.lock().unwrap();
            g.get_or_insert_with(Default::default).entry(p.prior.position.lon.to_bits()).or_default()
                .push((f64::NAN, 0.0, extra, 0.0, 0, 0.0, 0, 0.0, 0, 0.0, false));
        }
        let r = if std::env::var_os("CTRL_EST_RERUN").is_some() && extra > 0.0 {
            let control: Vec<_> = p.control.iter().map(|c| {
                let mut c = c.clone();
                c.map_sigma_m = c.map_sigma_m.hypot(extra);
                c
            }).collect();
            solve_ctrl(
                &CtrlInput { terrain, prior: &p.prior, sigma, control: &control, skyline: &p.skyline, horizon: &h, solve: &solve, starts: &starts },
                &CtrlOptions {
                    height,
                    radius_m: p.radius_m,
                    estimate_map_sigma: false,
                    balance_skyline: std::env::var_os("CTRL_NO_BALANCE").is_none(),
                    ..CtrlOptions::default()
                },
            )
            .map_err(|e| e.to_string())?
        } else {
            r
        };
        if std::env::var_os("CTRL_BENCH_DEBUG").is_some() {
            eprintln!(
                "ctrl: extra map σ {:.1} m, source {:?}, {} hypotheses, {} renders, score {:.2} px, data σ {:?}, priors {:?} + {} pos, conflict {}",
                r.extra_map_sigma_m,
                r.source,
                r.hypotheses,
                r.renders,
                r.score_px,
                r.data_sigma.map(|v| (v * 100.0).round() / 100.0),
                r.priors_kept,
                r.position_priors_kept,
                r.prior_conflict
            );
        }
        let [h, _] = position_sigma(&r.solved.covariance);
        Ok(Estimate {
            camera: r.solved.camera,
            score_px: Some(r.score_px),
            places: Vec::new(),
            picked: None,
            sigma: Some([h, r.weakest.sigma_m, h]),
        })
    }
}

/// Position/height search with the rotation slaved to the first control point
/// ([`search_ctrl1`]; docs/experiments/ctrl1.md). `k0` hides the point; `rank_only` uses it
/// only in the final ranking.
struct Ctrl1Method {
    name: &'static str,
    ground: bool,
    k0: bool,
    rank_only: bool,
    /// Horizontal map error of the point (m, σ per axis); 0 = exact.
    map_m: f64,
    /// Polish the winner on the skyline surrogate (all skyline points).
    sur: bool,
}

/// Runs `f` on `p` as a ctrl1 problem; `CTRL1_*` environment variables override options.
fn with_ctrl1<T>(
    p: &Problem,
    terrain: &Terrain,
    (ground, k0): (bool, bool),
    f: impl FnOnce(&Ctrl1Input<'_>, Ctrl1Options) -> T,
) -> T {
    let h = HorizonOptions::default();
    let env = |k: &str, d: usize| std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d);
    let d = Ctrl1Options::default();
    let input = Ctrl1Input {
        terrain,
        prior: &p.prior,
        sigma: p.sigma,
        point: if k0 { None } else { p.control.first().copied() },
        skyline: &p.skyline,
        horizon: &h,
        solve: &p.solve,
    };
    let opts = Ctrl1Options {
        radius_m: p.radius_m,
        height: match (ground, p.alt_known) {
            (true, _) => HeightMode::Ground,
            (_, true) => HeightMode::Prior,
            _ => HeightMode::Unknown,
        },
        alt_sigma_m: GPS_ALT_SIGMA_M,
        sites: env("CTRL1_SITES", d.sites),
        sub: env("CTRL1_SUB", d.sub),
        keep_per_site: env("CTRL1_KEEP", d.keep_per_site),
        solves: env("CTRL1_SOLVES", d.solves),
        coarse: env("CTRL1_COARSE", d.coarse),
        full: env("CTRL1_FULL", d.full),
        reweight: env("CTRL1_REWEIGHT", d.reweight as usize) > 0,
        ground_sigma_m: env("CTRL1_GSIGMA", d.ground_sigma_m as usize) as f64,
        ..d
    };
    f(&input, opts)
}

impl Method for Ctrl1Method {
    fn name(&self) -> &'static str {
        self.name
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        with_ctrl1(p, terrain, (self.ground, self.k0), |i, o| {
            let o = Ctrl1Options { rank_only: self.rank_only, map_sigma_m: self.map_m, ..o };
            let r = search_ctrl1(i, &o)
                .map_err(|e| e.to_string())?;
            if std::env::var_os("CTRL1_DEBUG").is_some() {
                eprintln!("ctrl1: {} renders, {} nodes, {} seeds", r.renders, r.nodes, r.seeds);
                for q in &r.places {
                    eprintln!("  {:.0} m AGL, score {:.2}, delta {:.1}, {:?}", q.agl_m, q.score_px, q.delta, q.cost);
                }
            }
            let mut b = r.places[0].clone();
            if self.sur {
                let all = SolveOptions { skyline_max_points: 100_000, ..i.solve.clone() };
                if let Some(q) = refine_surrogate(&Ctrl1Input { solve: &all, ..*i }, &o, &b.camera) {
                    b.camera = q.camera;
                }
            }
            Ok(Estimate {
                camera: b.camera.clone(),
                score_px: Some(b.score_px),
                places: r.places.iter().map(|q| (q.camera.clone(), q.weight, q.weight)).collect(),
                picked: None,
                sigma: None,
            })
        })
    }
}

/// Main's port of ctrl1 (`monoplot::ctrl1`, copied here as `ctrl1m`): the point carries
/// its own map σ (`--ctrl-map-sigma`).
struct Ctrl1Main {
    name: &'static str,
    ground: bool,
}

impl Method for Ctrl1Main {
    fn name(&self) -> &'static str {
        self.name
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        use monoplot::ctrl1m as m;
        let h = HorizonOptions::default();
        let points = &p.control[..p.control.len().min(2)];
        let input = m::Ctrl1Input {
            terrain,
            prior: &p.prior,
            sigma: p.sigma,
            points,
            skyline: &p.skyline,
            horizon: &h,
            solve: &p.solve,
        };
        let opts = m::Ctrl1Options {
            radius_m: p.radius_m,
            height: match (self.ground, p.alt_known) {
                (true, _) => HeightMode::Ground,
                (_, true) => HeightMode::Prior,
                _ => HeightMode::Unknown,
            },
            alt_sigma_m: GPS_ALT_SIGMA_M,
            sites: std::env::var("CTRL1M_SITES").ok().and_then(|v| v.parse().ok()).unwrap_or(m::Ctrl1Options::default().sites),
            solves: std::env::var("CTRL1M_SOLVES").ok().and_then(|v| v.parse().ok()).unwrap_or(m::Ctrl1Options::default().solves),
            sub: std::env::var("CTRL1M_SUB").ok().and_then(|v| v.parse().ok()).unwrap_or(m::Ctrl1Options::default().sub),
            ..m::Ctrl1Options::default()
        };
        let r = m::search_ctrl1(&input, &opts).map_err(|e| e.to_string())?;
        let b = &r.places[0];
        // σ as the session reports it: a zero-iteration solve at the place, position free.
        let pano = Panorama::render(
            terrain,
            b.camera.position,
            b.camera.refraction_k,
            &HorizonOptions {
                sector: camera_sector(&b.camera, 3f64.to_radians()),
                ..HorizonOptions::for_camera(&b.camera).reach_for_height(b.agl_m)
            },
        );
        let mut so = p.solve;
        so.position = PositionMode::Free;
        so.lm.max_iters = 0;
        let solved = solve(
            &SolveInput { prior: &p.prior, sigma: p.sigma, control: points, skyline: &p.skyline, panorama: Some(&pano) },
            Some(&b.camera),
            &so,
        );
        let [h, w] = position_sigma(&solved.covariance);
        let f = b.camera.frame();
        let spread: f64 = r.places.iter().map(|q| q.weight * f.geodetic_to_enu(q.camera.position).xy().norm_squared()).sum();
        Ok(Estimate {
            camera: b.camera.clone(),
            score_px: Some(b.score_px),
            places: r.places.iter().map(|q| (q.camera.clone(), q.weight, q.weight)).collect(),
            picked: None,
            sigma: Some([h, w, (h * h + spread).sqrt()]),
        })
    }
}

/// Horizontal σ (√ of the east and north variances) and the σ of the weakest 3-D direction
/// of a covariance over `[yaw, pitch, roll, east, north, up]`.
fn position_sigma(c: &[[f64; 6]; 6]) -> [f64; 2] {
    let m = nalgebra::Matrix3::from_fn(|i, j| c[i + 3][j + 3]);
    let w = nalgebra::SymmetricEigen::new(m).eigenvalues.max().max(0.0).sqrt();
    [(c[3][3] + c[4][4]).max(0.0).sqrt(), w]
}

/// The exact cost along 25 m of a line from the truth (rotation re-solved), for a few render
/// resolutions: how bumpy it is. Rows `id,grid,t_m,cost` in a polish-audit file.
fn cost_profile(c: &Case, terrain: &Terrain) -> String {
    let mut s = String::new();
    let mut p = c.problem.clone();
    p.solve.skyline_max_points = 100_000;
    let truth = &c.truth.camera;
    let th = SplitMix::new(&format!("polish-disp-{}", c.id)).unit() * std::f64::consts::TAU;
    for (name, bins, step) in [("std", 1, 1.0), ("bins4", 4, 1.0), ("step3", 1, 3.0), ("both", 4, 3.0)] {
        let d = HorizonOptions::default();
        let horizon = HorizonOptions { bins: d.bins * bins, rel_step: d.rel_step / step, ..d };
        let input = Ctrl1Input {
            terrain,
            prior: &p.prior,
            sigma: p.sigma,
            point: p.control.first().copied(),
            skyline: &p.skyline,
            horizon: &horizon,
            solve: &p.solve,
        };
        let opts = Ctrl1Options { radius_m: p.radius_m, ..Ctrl1Options::default() };
        for k in 0..=25 {
            let t = k as f64 + 0.37 * (k > 0) as u8 as f64;
            let mut q = truth.frame().enu_to_geodetic(&Vector3::new(t * th.cos(), t * th.sin(), 0.0));
            q.alt = truth.position.alt;
            let po = ExactOptions { sky_sigma: Some(2.0), neff: 1.0, max_iters: 8, fixed_position: true, rounds: 1 };
            if let Some(q) = polish_exact(&input, &opts, &truth.with_pose(q, truth.orientation), &po) {
                let _ = writeln!(s, "{},{name},{t:.2},{:.3}", c.id, q.cost);
            }
        }
    }
    s
}

/// `--polish-audit`: polishes the *true* camera (an oracle start) with variations of the
/// ctrl1 polish and of the data, one row per case and variant (docs/experiments/ctrl1.md).
/// `POLISH_VARIANTS` (e.g. `obs:base,sim:x-est`) limits the variants.
fn polish_audit(a: &Args, cases: &[Case], terrain: &Terrain, path: &Path) -> Res<()> {
    let only = std::env::var("POLISH_VARIANTS").ok();
    let mut s = String::from(
        "id,offset_m,true_agl_m,gap_m,point_m,n_sky,data,solver,horiz,east,north,dh,yaw,truth_cost,cost,sig_h,sig_z,maha2_en,maha2_enz,sigma_px,neff,conv,ms\n",
    );
    for c in cases {
        // gp-ground: how far the camera that rendered the skyline is above the scored truth.
        let gap = if a.suite == Suite::GpGround {
            let t = std::fs::read_to_string(a.data.join(&c.id).join("info.txt"))?;
            parse_info(&t)?.pose.elevation - c.truth.camera.position.alt
        } else {
            0.0
        };
        let truth = &c.truth.camera;
        let k = c.problem.control.first().copied();
        let point_m = k.map_or(f64::NAN, |k| truth.frame().geodetic_to_enu(k.world).norm());
        let agl = c.truth.agl_m;
        let pano = Panorama::render(
            terrain, truth.position, truth.refraction_k, &HorizonOptions::for_camera(truth).reach_for_height(agl),
        );
        let clean_sky: Vec<[f64; 2]> =
            c.problem.skyline.iter().filter_map(|p| Some([p[0], skyline_row(truth, &pano, p[0])?])).collect();
        if only.as_deref() == Some("profile") {
            s += &cost_profile(c, terrain);
            std::fs::write(path, &s)?;
            continue;
        }
        for data in ["obs", "clean", "sim"] {
            let mut p = c.problem.clone();
            let mut r = SplitMix::new(&format!("polish-audit-{}", c.id));
            if data != "obs" {
                p.skyline = clean_sky.clone();
                if let Some(px) = k.and_then(|k| truth.project(k.world)) {
                    p.control[0].px = px;
                }
            }
            if data == "sim" {
                p.skyline.iter_mut().for_each(|q| q[1] += SYNTH_NOISE_PX * gauss(&mut r));
                p.control[0].px[0] += CTRL_NOISE_PX * gauss(&mut r);
                p.control[0].px[1] += CTRL_NOISE_PX * gauss(&mut r);
            }
            if p.skyline.len() < 10 {
                continue;
            }
            let solvers: &[&str] = if data == "obs" {
                &["base", "base-all", "base-all-hi", "x", "x-all", "x-all-hi", "x-est", "x-est-dem0", "x-est-alt", "x-est-k0", "base-disp", "x-est-disp", "x-est-fb", "x-est-fb-k0", "sur-est", "sur-est-disp", "sur-est-fb", "sur-est-k0", "sur-est-hi", "sur-est-fb-k0", "base-all-disp", "sur", "sur-disp"]
            } else {
                &["base", "base-all", "x", "x-est", "x-est-dem0", "x-est-alt", "x-est-k0", "base-disp", "x-est-disp", "x-est-fb", "sur-est", "sur-est-disp", "sur-est-fb", "sur-est-k0", "sur-est-hi", "base-all-disp", "sur", "sur-disp"]
            };
            for &v in solvers {
                if only.as_ref().is_some_and(|o| !o.split(',').any(|q| q == format!("{data}:{v}"))) {
                    continue;
                }
                let t0 = Instant::now();
                let mut p = p.clone();
                let alt = truth.position.alt + if data == "obs" { gap } else { 0.0 };
                let has = |w: &str| v.split('-').any(|q| q == w);
                if has("all") || has("est") {
                    p.solve.skyline_max_points = 100_000;
                }
                let horizon = HorizonOptions {
                    bins: if has("hi") { 14400 } else { HorizonOptions::default().bins },
                    ..HorizonOptions::default()
                };
                if has("alt") {
                    p.prior.position.alt = alt;
                }
                let input = Ctrl1Input {
                    terrain,
                    prior: &p.prior,
                    sigma: p.sigma,
                    point: if has("k0") { None } else { p.control.first().copied() },
                    skyline: &p.skyline,
                    horizon: &horizon,
                    solve: &p.solve,
                };
                let d = Ctrl1Options::default();
                let opts = Ctrl1Options {
                    radius_m: p.radius_m,
                    height: if has("alt") { HeightMode::Prior } else { HeightMode::Unknown },
                    alt_sigma_m: 1.0,
                    dem_sigma_m: if has("dem0") { 0.3 } else { d.dem_sigma_m },
                    ..d
                };
                let po = |sky, neff, it| ExactOptions { sky_sigma: sky, neff, max_iters: it, rounds: 2, fixed_position: false };
                // Starts: the truth, 25 m off it (not an oracle of the place, only of the
                // basin), or where the frozen polish from the truth ends.
                let base = |c: &Camera| compare_joint(&input, &opts, std::slice::from_ref(c)).into_iter().next().flatten();
                let start = if has("disp") {
                    let th = SplitMix::new(&format!("polish-disp-{}", c.id)).unit() * std::f64::consts::TAU;
                    let mut q = truth.frame().enu_to_geodetic(&Vector3::new(25.0 * th.cos(), 25.0 * th.sin(), 0.0));
                    q.alt = terrain.elevation(q.lon, q.lat).unwrap_or(q.alt) + agl;
                    truth.with_pose(q, truth.orientation)
                } else if has("fb") {
                    base(truth).map_or(truth.clone(), |b| b.camera)
                } else {
                    truth.clone()
                };
                let q = if has("base") {
                    base(&start)
                        .and_then(|b| polish_exact(&input, &opts, &b.camera, &po(Some(1.5), 1.0, 0)))
                } else {
                    if has("sur") {
                        let mut q = polish_surrogate(&input, &opts, &start, 20.0, 6);
                        // Report the exact cost at the end, not the surrogate's.
                        if let Some(q) = &mut q {
                            if let Some(x) = polish_exact(&input, &opts, &q.camera, &po(Some(q.sigma_px), q.neff, 0)) {
                                q.cost = x.start_cost;
                            }
                        }
                        q
                    } else {
                    let sky = if has("est") { None } else { Some(3.0) };
                    polish_exact(&input, &opts, &start, &po(sky, 1.0, 12))
                    }
                };
                let ms = t0.elapsed().as_secs_f64() * 1e3;
                let Some(q) = q else { continue };
                // The cost of the truth under the same weights.
                let tc = polish_exact(&input, &opts, truth, &po(Some(q.sigma_px), q.neff, 0));
                let e = score_camera(c, &q.camera, terrain);
                let w = EnuFrame::new(truth.position).geodetic_to_enu(q.camera.position);
                let m2 = q.cov.fixed_view::<2, 2>(0, 0).try_inverse().map_or(f64::NAN, |i| {
                    let u = nalgebra::Vector2::new(w.x, w.y);
                    (u.transpose() * i * u)[0]
                });
                let m3 = q.cov.try_inverse().map_or(f64::NAN, |i| (w.transpose() * i * w)[0]);
                let _ = writeln!(
                    s,
                    "{},{},{:.1},{:.1},{:.0},{},{data},{v},{:.2},{:.2},{:.2},{:.2},{:.4},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.3},{},{:.0}",
                    c.id, c.offset_m, agl, gap, point_m, p.skyline.len(), e.horizontal_m, w.x, w.y, e.height_m, e.yaw_deg,
                    tc.map_or(f64::NAN, |t| t.start_cost), q.cost,
                    (q.cov[(0, 0)] + q.cov[(1, 1)]).sqrt(), q.cov[(2, 2)].sqrt(), m2, m3, q.sigma_px, q.neff, q.converged, ms
                );
            }
        }
        // After every case: a run takes hours.
        std::fs::write(path, &s)?;
    }
    Ok(())
}

/// `--joint`: per case, the method's estimate and the true camera (an oracle), each
/// polished to its local optimum of the joint cost (skyline, first control point, priors,
/// line of sight) and ranked together, with their errors.
fn joint_csv(m: &str, cases: &[Case], outs: &[Outcome], terrain: &Terrain, ground: bool) -> String {
    let mut s = String::from(
        "method,id,offset_m,true_agl_m,success,success_hy,horiz_m,est_total,est_sky,est_point,est_ori,est_height,est_sight,est_px,est_horiz,est_dh,est_yaw,gt_total,gt_sky,gt_point,gt_ori,gt_height,gt_sight,gt_px,gt_horiz,gt_dh,gt_yaw,gt_success,gt_hy\n",
    );
    for (c, o) in cases.iter().zip(outs) {
        let Some(est) = &o.est else { continue };
        let q = with_ctrl1(&c.problem, terrain, (ground, m.ends_with("-k0")), |i, opts| {
            compare_joint(i, &opts, &[est.clone(), c.truth.camera.clone()])
        });
        let (Some(a), Some(b)) = (&q[0], &q[1]) else { continue };
        let (ea, eb) = (score_camera(c, &a.camera, terrain), score_camera(c, &b.camera, terrain));
        let cols = |p: &monoplot::ctrl1::Place, e: &Outcome| {
            let j = p.cost;
            format!(
                "{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.1},{:.1},{:.3}",
                j.total(), j.skyline, j.point, j.orientation, j.height, j.sight, j.point_px,
                e.horizontal_m, e.height_m, e.yaw_deg
            )
        };
        let _ = writeln!(
            s,
            "{m},{},{},{:.1},{},{},{:.1},{},{},{},{}",
            c.id, c.offset_m, c.truth.agl_m, o.success(c.truth.agl_m), o.success_hy(), o.horizontal_m,
            cols(a, &ea), cols(b, &eb), eb.success(c.truth.agl_m), eb.success_hy()
        );
    }
    s
}

/// One solve from the prior ([`solve`]): `solve` with the position free (a cheap reference),
/// `solve-auto` with it solved only with ≥ 3 inlier control points (the session default).
struct PlainSolve {
    name: &'static str,
    position: PositionMode,
}

impl Method for PlainSolve {
    fn name(&self) -> &'static str {
        self.name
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
            sigma: PoseSigma {
                vertical_m: if p.alt_known { GPS_ALT_SIGMA_M } else { p.sigma.vertical_m },
                ..p.sigma
            },
            control: &p.control,
            skyline: &p.skyline,
            panorama: Some(&pano),
        };
        let solve_opts = SolveOptions {
            position: self.position,
            ..p.solve
        };
        let s = solve(&input, None, &solve_opts);
        Ok(Estimate {
            score_px: s.quality.skyline_rms_px,
            places: Vec::new(),
            picked: None,
            sigma: None,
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
            places: Vec::new(),
            picked: None,
            sigma: None,
        })
    }
}


/// Annealed search with fast polish renders, returning a ranked set of places
/// ([`search_combo`]); with a control point, the set re-ranked by it and the winner
/// re-solved ([`rerank_with_control`]). docs/experiments/combo.md.
struct ComboMethod {
    name: &'static str,
    /// Use the skyline-only renderer for the polish renders.
    fast: bool,
    /// Use the control point (if any) inside the search instead of re-ranking with it.
    ctrl_search: bool,
}

/// The `combo` method's options; `COMBO_*` environment variables override some of them
/// for experiments (`COMBO_SITES`, `COMBO_BAND`, `COMBO_POLISH`, `COMBO_STACK`,
/// `COMBO_DELTA`, `COMBO_TEMP`, `COMBO_FAST_SITES`).
pub(crate) fn combo_options(p: &Problem, fast: bool, ctrl_search: bool) -> ComboOptions {
    let env = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<f64>().ok());
    let d = ComboOptions::default();
    ComboOptions {
        anneal: AnnealOptions {
            radius_m: p.radius_m,
            fast,
            use_control: ctrl_search,
            sites: env("COMBO_SITES").map_or(d.anneal.sites, |v| v as usize),
            band_keep: env("COMBO_BAND").map_or(d.anneal.band_keep, |v| v > 0.0),
            polish_candidates: env("COMBO_POLISH").map_or(d.anneal.polish_candidates, |v| v as usize),
            polish_stack: env("COMBO_STACK").map_or(d.anneal.polish_stack, |v| v as usize),
            fast_sites: env("COMBO_FAST_SITES").map_or(d.anneal.fast_sites, |v| v > 0.0),
            polish_direct: env("COMBO_DIRECT").map_or(d.anneal.polish_direct, |v| v > 0.0),
            ..d.anneal
        },
        max_delta: env("COMBO_DELTA").unwrap_or(d.max_delta),
        temperature: env("COMBO_TEMP").unwrap_or(d.temperature),
        ..d
    }
}

impl Method for ComboMethod {
    fn name(&self) -> &'static str {
        self.name
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let h = HorizonOptions::default();
        let input = altitude_input(p, terrain, &h);
        let r = search_combo(&input, &combo_options(p, self.fast, self.ctrl_search)).map_err(|e| e.to_string())?;
        if std::env::var_os("COMBO_DEBUG").is_some() {
            eprintln!(
                "combo: {} renders, sites {:.2} s, render {:.2} s of {:.2} s, {} finalists -> {} places, sigma {:.2} px, neff {:.2}: {}",
                r.search.renders,
                r.search.site_s,
                r.search.render_s,
                r.search.total_s,
                r.finalists,
                r.places.len(),
                r.sigma_px,
                r.neff_factor,
                r.places
                    .iter()
                    .map(|q| format!("[{:.0} m AGL, score {:.2}, Δ {:.1}, w {:.2}]", q.agl_m, q.score_px, q.delta, q.weight))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
        let places: Vec<(Camera, f64, f64)> = r
            .places
            .iter()
            .map(|q| (q.camera.clone(), q.weight, q.prob))
            .collect();
        let best = &r.places[r.best];
        let mut est = Estimate {
            camera: best.camera.clone(),
            score_px: Some(best.score_px),
            places,
            picked: None,
            sigma: None,
        };
        if let (Some(c), false) = (p.control.first(), self.ctrl_search) {
            if let Some(rr) = rerank_with_control(&input, &r, c, CONTROL_SIGMA_PX) {
                est.picked = Some(r.places[rr.picked].camera.clone());
                est.camera = rr.camera;
                // With a control point the score column holds its reprojection error (px)
                // at the final camera: a verifier of the set.
                est.score_px = Some(rr.error_px);
            }
        }
        Ok(est)
    }
}

/// Fingerprint voting over a grid of positions × heights, best proposals verified by a
/// solve ([`search_vote`]); docs/experiments/vote.md.
struct Vote {
    name: &'static str,
    verify: usize,
    refine: bool,
}

/// Refined proposals verified by a solve.
pub const VOTE_SOLVES: usize = 3;

/// Proposals rescored by misfit before verification.
pub const VOTE_RESCORE: usize = 1000;

/// Rings of the vote index grid (spacing = radius / rings).
pub const VOTE_RINGS: i32 = 4;

pub fn vote_options(radius_m: f64, verify: usize, refine: bool) -> VoteSearchOptions {
    VoteSearchOptions {
        index: IndexOptions {
            radius_m,
            rings: VOTE_RINGS,
            heights_agl: INDEX_HEIGHTS_M.to_vec(),
            stack: StackOptions::default(),
        },
        verify,
        refine,
        solves: if refine { VOTE_SOLVES } else { verify },
        rescore: VOTE_RESCORE,
        pitch_half_deg: 10.0,
    }
}

impl Method for Vote {
    fn name(&self) -> &'static str {
        self.name
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let h = HorizonOptions::default();
        let r = search_vote(
            &altitude_input(p, terrain, &h),
            &vote_options(p.radius_m, self.verify, self.refine),
        )
        .map_err(|e| e.to_string())?;
        eprintln!(
            "vote-timing index_ms {:.0} query_ms {:.0} verify_ms {:.0} refine_ms {:.0} refine_stacks {} fits {} margin {:.2} score {:.2} verified {}",
            r.index_ms,
            r.query_ms,
            r.verify_ms,
            r.refine_ms,
            r.refine_stacks,
            r.fits,
            r.vote_margin,
            r.score_px,
            r.verified
                .iter()
                .map(|v| format!("[{:.0},{:.0} agl {:.0} s {:.2} rank {}]", v.en_m[0], v.en_m[1], v.agl_m, v.score_px, v.rank))
                .collect::<Vec<_>>()
                .join(" ")
        );
        Ok(Estimate {
            camera: r.solved.camera,
            score_px: Some(r.score_px),
            places: Vec::new(),
            picked: None,
            sigma: None,
        })
    }
}

// ---------------------------------------------------------------------------------------
// Case generation

/// Index into [`OFFSETS_M`] and the start direction (rad) of a case, from its id.
pub fn offset_draw(id: &str) -> (usize, f64) {
    let mut r = SplitMix::new(&format!("{id}#offset"));
    let bucket = (r.next_u64() % offsets().len() as u64) as usize;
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
pub(crate) fn offset_point(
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
                let k = if a.ctrl_place == CtrlPlace::Ridge { 0 } else { a.ctrl };
                gp_ground_case(d, terrain, a.radius, a.detector.then_some(&detect), k, (a.gp_points, a.ctrl_place))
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

pub(crate) fn gp_ground_case(
    dir: &Path,
    terrain: &Terrain,
    radius_m: f64,
    detect: Option<&DetectOptions>,
    ctrl: usize,
    (points, place): (GpPoints, CtrlPlace),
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
    let offset_m = offsets()[bucket];
    let pos = offset_point(terrain, gt.position, offset_m, dir_rad, PRIOR_AGL_M)
        .ok_or("no DEM at the prior")?;
    let control = if ctrl > 0 {
        let mut cands = depth_candidates(&s, &gt, terrain);
        if points == GpPoints::Truth {
            let p = gt.position;
            let truth = gt.with_pose(
                LonLatAlt::new(p.lon, p.lat, ground + GEOPOSE3K.eye_height),
                gt.orientation,
            );
            cands = cands
                .into_iter()
                .filter_map(|(_, w)| Some((truth.project(w)?, w)))
                .filter(|(px, w)| {
                    // Still inside the image and in sight from the truth camera.
                    truth.in_frame(*px)
                        && monoplot::ctrl1::occlusion_px(terrain, &truth, *w, 2.0) < 2.0
                })
                .collect();
        }
        mixed_control(distance_band(cands, &gt, place), ctrl, &s.id)
    } else {
        Vec::new()
    };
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
            control,
            alt_known: false,
            prior,
            sigma: PoseSigma::default(),
            radius_m,
            solve: solve_options(),
            photo_dir: Some(dir.to_path_buf()),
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
pub(crate) fn gauss(r: &mut SplitMix) -> f64 {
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
    let offset_m = offsets()[bucket];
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
                alt_known: false,
                prior,
                sigma: PoseSigma::default(),
                radius_m,
                solve: solve_options(),
                photo_dir: None,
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
    anchor_positions(&a.data, a.terrain_px_from.as_deref())
}

/// GeoPose3K GT positions (lon, lat) under `data`, only those with terrain_px < 5 when a
/// terrain-px CSV is given.
pub fn anchor_positions(data: &Path, terrain_px_from: Option<&Path>) -> Res<Vec<(f64, f64)>> {
    let tpx = terrain_px_from.map(read_terrain_px).transpose()?;
    let mut out = Vec::new();
    for d in sample_dirs(data, None, Split::All)? {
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
        .map(|k| (format!("air-{k:04}"), k % offsets().len()))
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
    /// Place-set metrics (methods returning a set; others: their one estimate): set size,
    /// whether a place in it meets the success criteria, the weight on such places, and
    /// (weight, correct) of every place, for calibration.
    pub set_size: usize,
    pub set_hit: bool,
    pub w_correct: Option<f64>,
    pub places: Vec<(f64, f64, bool)>,
    /// Calibrated probability on correct places.
    pub p_correct: Option<f64>,
    /// Each place's horizontal, height and yaw error (for the CSV).
    pub place_errs: String,
    /// With a control point: success of the best skyline-only place, and of the place the
    /// point picked (before re-solving).
    pub top0_success: Option<bool>,
    pub pick_success: Option<bool>,
    pub sigma: Option<[f64; 3]>,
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

    /// Horizontal < 30 m and |yaw| < 1°, with no height condition: on `gp-ground` the
    /// control points' heights come from our DEM and the true altitude differs from our
    /// ground by several metres, so the height test can fail a correct place.
    pub fn success_hy(&self) -> bool {
        !self.failed() && self.horizontal_m < 30.0 && self.yaw_deg.abs() < 1.0
    }
}

fn score(case: &Case, est: &Estimate, terrain: &Terrain) -> Outcome {
    let o = score_camera(case, &est.camera, terrain);
    let ok = |cam: &Camera| score_camera(case, cam, terrain).success(case.truth.agl_m);
    let (set_size, set_hit, w_correct, p_correct, places, top0) = if est.places.is_empty() {
        let s = o.success(case.truth.agl_m);
        (1, s, None, None, Vec::new(), None)
    } else {
        let places: Vec<(f64, f64, bool)> =
            est.places.iter().map(|(c, w, p)| (*w, *p, ok(c))).collect();
        let w: f64 = places.iter().filter(|p| p.2).map(|p| p.0).sum();
        let pc: f64 = places.iter().filter(|p| p.2).map(|p| p.1).sum();
        (
            places.len(),
            places.iter().any(|p| p.2),
            Some(w),
            Some(pc),
            places.clone(),
            Some(places[0].2),
        )
    };
    Outcome {
        score_px: est.score_px,
        set_size,
        set_hit,
        w_correct,
        p_correct,
        place_errs: est
            .places
            .iter()
            .map(|(c, _, _)| {
                let s = score_camera(case, c, terrain);
                format!("{:.0}m/{:.0}m/{:.2}deg", s.horizontal_m, s.height_m, s.yaw_deg)
            })
            .collect::<Vec<_>>()
            .join(" "),
        places,
        top0_success: est.picked.as_ref().and(top0),
        pick_success: est.picked.as_ref().map(ok),
        sigma: est.sigma,
        ..o
    }
}

/// Errors of one camera against the truth.
pub(crate) fn score_camera(case: &Case, e: &Camera, terrain: &Terrain) -> Outcome {
    let g = &case.truth.camera;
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
                if std::env::var_os("BENCH_DIAG").is_some() {
                    if let Some(d) = m.diagnose(&case.problem, &case.truth, terrain) {
                        eprintln!(
                            "{} {} (offset {} m, {:.0} m AGL): est score {:.2} px, horiz {:.0} m; {d}",
                            m.name(),
                            case.id,
                            case.offset_m,
                            case.truth.agl_m,
                            o.score_px.unwrap_or(f64::NAN),
                            o.horizontal_m
                        );
                    }
                }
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
score_px,wall_ms,cpu_ms,renders,success,error,set_size,set_hit,w_correct,top0_success,pick_success,p_correct,place_errs,success_hy,sigma_h_m,sigma_w_m,sigma_mix_m";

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
        "{suite},{method},{},{},{},{:.2},{:.3},{},{},{},{},{},{},{},{},{},{:.1},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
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
        o.set_size,
        o.set_hit,
        opt(o.w_correct, 4),
        o.top0_success.map_or(String::new(), |b| b.to_string()),
        o.pick_success.map_or(String::new(), |b| b.to_string()),
        opt(o.p_correct, 4),
        o.place_errs,
        o.success_hy(),
        opt(o.sigma.map(|v| v[0]), 2),
        opt(o.sigma.map(|v| v[1]), 2),
        opt(o.sigma.map(|v| v[2]), 2),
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
    let pct = |k: usize| {
        if sel.is_empty() {
            0.0
        } else {
            100.0 * k as f64 / sel.len() as f64
        }
    };
    let ok = sel.iter().filter(|(c, o)| o.success(c.truth.agl_m)).count();
    let ok_hy = sel.iter().filter(|(_, o)| o.success_hy()).count();
    format!(
        "| {label} | {} | {h50} / {h90} | {z50} / {z90} | {y50} / {y90} | {p50} / {p90} | {:.0}% ({}) | {:.0}% ({}) | {t50} / {t90} | {r50} |\n",
        sel.len(),
        pct(ok),
        wilson_str(ok, sel.len()),
        pct(ok_hy),
        wilson_str(ok_hy, sel.len()),
    )
}

/// Markdown summary: by start offset, and by true height above ground.
pub fn summary(title: &str, cases: &[Case], outs: &[Outcome]) -> String {
    let pairs: Vec<(&Case, &Outcome)> = cases.iter().zip(outs).collect();
    let head = "| {k} | n | horiz m (med / p90) | \\|Δh\\| m | \\|yaw\\| ° | \\|pitch\\| ° | success | horiz + yaw | time s | renders |\n\
                |---|---|---|---|---|---|---|---|---|---|\n";
    let mut s = format!("### {title}\n\n");
    s += &head.replace("{k}", "offset");
    for &off in offsets() {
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
        "\nsuccess = horizontal < 30 m and |Δh| < max(5 m, 10% AGL) and |yaw| < 1°; \"horiz + yaw\" drops the height test; {failed} method errors (counted as fail)."
    );
    s += &set_summary(cases, outs);
    s
}

/// The cases of `a.suite` (untimed).
pub fn build_cases(a: &Args, terrain: &Terrain) -> Res<Vec<Case>> {
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.gen_threads.max(1))
        .build()?;
    if let Some(o) = &a.offsets {
        if OFFSETS.get_or_init(|| o.clone()) != o {
            return Err("--offsets differ from an earlier build_cases in this process".into());
        }
    }
    if a.ctrl_place == CtrlPlace::Ridge && a.ctrl > 1 {
        return Err("--ctrl-place ridge places one point; use --ctrl-place mixed".into());
    }
    let t = Instant::now();
    let cases = match a.suite {
        Suite::GpGround => gp_ground_cases(a, terrain, &pool)?,
        Suite::SynthAir => synth_air_cases(a, terrain, &pool)?,
    };
    eprintln!(
        "{} cases built in {:.1} s",
        cases.len(),
        t.elapsed().as_secs_f64()
    );
    let mut cases = cases;
    // Debugging aid: `BENCH_IDS=id1,id2` keeps only those cases.
    if let Ok(ids) = std::env::var("BENCH_IDS") {
        let ids: Vec<&str> = ids.split(',').collect();
        cases.retain(|c| ids.contains(&c.id.as_str()));
    }
    if a.ctrl > 0 {
        let before = cases.len();
        cases = match (a.ctrl_place, a.suite) {
            (CtrlPlace::Ridge, _) => cases
                .into_iter()
                .filter_map(|c| with_control(c, terrain))
                .collect(),
            // gp-ground cases took theirs from the depth map.
            (_, Suite::GpGround) => cases,
            (_, Suite::SynthAir) => pool.install(|| {
                cases
                    .into_par_iter()
                    .map(|mut c| {
                        let cands = synth_candidates(&c.truth.camera, terrain);
                        let cands = distance_band(cands, &c.truth.camera, a.ctrl_place);
                        c.problem.control = mixed_control(cands, a.ctrl, &c.id);
                        c
                    })
                    .collect()
            }),
        };
        cases.retain(|c| c.problem.control.len() == a.ctrl);
        if a.ctrl_shift > 0.0 {
            for c in &mut cases {
                let mut r = SplitMix::new(&format!("ctrl-shift-{}", c.id));
                for q in &mut c.problem.control {
                    let dir = r.unit() * std::f64::consts::TAU;
                    if let Some(w) = offset_point(terrain, q.world, a.ctrl_shift, dir, 0.0) {
                        q.world = w;
                    }
                }
            }
        }
        for c in &mut cases {
            for q in &mut c.problem.control {
                q.map_sigma_m = a.ctrl_map_sigma;
            }
        }
        if a.ctrl_outlier {
            cases.retain_mut(|c| add_outlier(c, terrain).is_some());
        }
        if cases.len() < before {
            eprintln!("{} cases without {} usable control points dropped", before - cases.len(), a.ctrl);
        }
    }
    if a.no_skyline {
        for c in &mut cases {
            c.problem.skyline.clear();
        }
    }
    if a.prior_alt == PriorAlt::Gps {
        cases.iter_mut().for_each(with_gps_altitude);
    }
    Ok(cases)
}

/// Pixel noise (px, per axis) of the `--ctrl` control point.
const CTRL_NOISE_PX: f64 = 2.0;

/// Adds one control point to `case`: among the ridge points (silhouette edges, the skyline
/// included) of the true view that are inside the image, those between the 30th and 70th
/// percentile of distance, the one highest in the image (a peak of a mid-distance ridge).
/// Its map point is the DEM point there; its pixel is the true projection plus 2 px of
/// noise per axis.
fn with_control(mut case: Case, terrain: &Terrain) -> Option<Case> {
    let truth = &case.truth.camera;
    let opts = HorizonOptions::for_camera(truth).reach_for_height(case.truth.agl_m);
    let pano = Panorama::render(terrain, truth.position, truth.refraction_k, &opts);
    let sphere = truth.sphere();
    let margin = 20.0;
    let mut pts: Vec<(f64, f64, LonLatAlt, [f64; 2])> = pano
        .ridges()
        .into_iter()
        .filter(|r| r.d > 300.0)
        .filter_map(|r| {
            let (lon, lat) = sphere.destination(r.az, r.d);
            let world = LonLatAlt::new(lon, lat, terrain.elevation(lon, lat)?);
            let px = truth.project(world)?;
            let inside = px[0] > margin
                && px[1] > margin
                && px[0] < truth.width as f64 - margin
                && px[1] < truth.height as f64 - margin;
            inside.then_some((r.d, r.el, world, px))
        })
        .collect();
    if pts.is_empty() {
        return None;
    }
    pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (lo, hi) = (3 * pts.len() / 10, (7 * pts.len() / 10).max(3 * pts.len() / 10 + 1));
    let &(_, _, world, px) = pts[lo..hi.min(pts.len())]
        .iter()
        .max_by(|a, b| a.1.total_cmp(&b.1))?;
    let mut r = SplitMix::new(&format!("ctrl-{}", case.id));
    let px = [
        px[0] + CTRL_NOISE_PX * gauss(&mut r),
        px[1] + CTRL_NOISE_PX * gauss(&mut r),
    ];
    case.problem.control = vec![ControlPoint { map_sigma_m: 0.0, px, world }];
    Some(case)
}

/// Grid of candidate control-point pixels (columns × rows) for `--ctrl-place mixed`.
const CTRL_GRID: (usize, usize) = (32, 20);
/// Candidate control points nearer than this (m) are skipped.
const CTRL_MIN_DIST_M: f64 = 100.0;
/// A depth-map point whose height is further than this (m) from our DEM is skipped.
const CTRL_DEM_TOL_M: f64 = 30.0;

/// Candidate control points of a synthetic case: a pixel grid unprojected onto the DEM
/// with the true camera, each with its exact projection.
fn synth_candidates(truth: &Camera, terrain: &Terrain) -> Vec<([f64; 2], LonLatAlt)> {
    let (gw, gh) = CTRL_GRID;
    let ray = RayCastOptions::default();
    let mut out = Vec::new();
    for iy in 0..gh {
        for ix in 0..gw {
            let px = [
                (ix as f64 + 0.5) * truth.width as f64 / gw as f64,
                (iy as f64 + 0.5) * truth.height as f64 / gh as f64,
            ];
            let Some(world) = unproject(truth, terrain, px, &ray) else { continue };
            if truth.frame().geodetic_to_enu(world).norm() < CTRL_MIN_DIST_M {
                continue;
            }
            if let Some(px) = truth.project(world) {
                out.push((px, world));
            }
        }
    }
    out
}

/// Candidate control points of a GeoPose3K sample: a pixel grid of its depth map, each
/// pixel's point along the GT camera's ray at the depth, with the height of our DEM there
/// (points where the two disagree by more than [`CTRL_DEM_TOL_M`] are skipped). The pixel
/// is the photo's, so the DEM mismatch is part of the point's error.
fn depth_candidates(s: &Sample, gt: &Camera, terrain: &Terrain) -> Vec<([f64; 2], LonLatAlt)> {
    let (gw, gh) = CTRL_GRID;
    let (w, h) = (s.depth.width, s.depth.height);
    let mut out = Vec::new();
    for iy in 0..gh {
        for ix in 0..gw {
            let (x, y) = ((2 * ix + 1) * w / (2 * gw), (2 * iy + 1) * h / (2 * gh));
            let d = s.depth.at(x, y) as f64;
            if !(d.is_finite() && d >= CTRL_MIN_DIST_M) {
                continue;
            }
            let px = [x as f64 + 0.5, y as f64 + 0.5];
            // The depth is the distance along the ray (checked: 58% of points within 10 m of
            // our DEM, against 26% when read as a z-depth).
            let q = gt.frame().enu_to_geodetic(&(gt.pixel_to_enu_dir(px) * d));
            let Some(dem) = terrain.elevation(q.lon, q.lat) else { continue };
            if (q.alt - dem).abs() <= CTRL_DEM_TOL_M {
                out.push((px, LonLatAlt::new(q.lon, q.lat, dem)));
            }
        }
    }
    out
}

/// The candidates at a `--ctrl-place` distance band from `cam` (all of them for `mixed`).
fn distance_band(mut c: Vec<([f64; 2], LonLatAlt)>, cam: &Camera, place: CtrlPlace) -> Vec<([f64; 2], LonLatAlt)> {
    let (lo, hi) = match place {
        CtrlPlace::Near => (0.0, 0.2),
        CtrlPlace::Mid => (0.4, 0.6),
        CtrlPlace::Far => (0.8, 1.0),
        _ => return c,
    };
    let d = |p: &LonLatAlt| cam.frame().geodetic_to_enu(*p).norm();
    c.sort_by(|a, b| d(&a.1).total_cmp(&d(&b.1)));
    let n = c.len() as f64;
    let (lo, hi) = ((lo * n) as usize, ((hi * n).ceil() as usize).min(c.len()));
    c[lo..hi].to_vec()
}

/// `k` control points spread over the image (greedy farthest-point in pixels from a
/// random first one), each pixel with [`CTRL_NOISE_PX`] of noise per axis; empty when
/// there are fewer than `k` candidates.
fn mixed_control(cands: Vec<([f64; 2], LonLatAlt)>, k: usize, id: &str) -> Vec<ControlPoint> {
    if cands.len() < k || k == 0 {
        return Vec::new();
    }
    let mut r = SplitMix::new(&format!("ctrl-mixed-{id}"));
    let mut picked = vec![(r.next_u64() % cands.len() as u64) as usize];
    while picked.len() < k {
        let far = (0..cands.len())
            .filter(|i| !picked.contains(i))
            .max_by(|&a, &b| {
                let dmin = |i: usize| {
                    picked
                        .iter()
                        .map(|&j| (cands[i].0[0] - cands[j].0[0]).hypot(cands[i].0[1] - cands[j].0[1]))
                        .fold(f64::INFINITY, f64::min)
                };
                dmin(a).total_cmp(&dmin(b))
            })
            .unwrap();
        picked.push(far);
    }
    picked
        .into_iter()
        .map(|i| {
            let (px, world) = cands[i];
            ControlPoint { map_sigma_m: 0.0,
                px: [
                    px[0] + CTRL_NOISE_PX * gauss(&mut r),
                    px[1] + CTRL_NOISE_PX * gauss(&mut r),
                ],
                world,
            }
        })
        .collect()
}

/// Moves the last control point's map point 300–1000 m (on the DEM): a wrong pick.
fn add_outlier(case: &mut Case, terrain: &Terrain) -> Option<()> {
    let mut r = SplitMix::new(&format!("ctrl-outlier-{}", case.id));
    let (dist, dir) = (300.0 + 700.0 * r.unit(), r.unit() * std::f64::consts::TAU);
    let c = case.problem.control.last_mut()?;
    c.world = offset_point(terrain, c.world, dist, dir, 0.0)?;
    Some(())
}

/// `--prior-alt gps`: the prior's altitude is the truth's plus 10 m of noise.
const GPS_ALT_SIGMA_M: f64 = 10.0;

fn with_gps_altitude(case: &mut Case) {
    let mut r = SplitMix::new(&format!("gps-alt-{}", case.id));
    let p = &case.problem.prior;
    let pos = LonLatAlt::new(
        p.position.lon,
        p.position.lat,
        case.truth.camera.position.alt + GPS_ALT_SIGMA_M * gauss(&mut r),
    );
    case.problem.prior = p.with_pose(pos, p.orientation);
    case.problem.alt_known = true;
}

/// The output-file tag of the case options (`-ctrl3-mixed-out-nosky-gps`).
fn run_tag(a: &Args) -> String {
    let mut t = String::new();
    if a.ctrl > 0 {
        t += &format!("-ctrl{}", a.ctrl);
        t += match a.ctrl_place {
            CtrlPlace::Ridge => "",
            CtrlPlace::Mixed => "-mixed",
            CtrlPlace::Near => "-near",
            CtrlPlace::Mid => "-mid",
            CtrlPlace::Far => "-far",
        };
        if a.ctrl_shift > 0.0 {
            t += &format!("-shift{:.0}", a.ctrl_shift);
        }
        if a.gp_points == GpPoints::Truth && a.suite == Suite::GpGround {
            t += "-truthpts";
        }
        if a.ctrl_outlier {
            t += "-out";
        }
    }
    if a.no_skyline {
        t += "-nosky";
    }
    if a.prior_alt == PriorAlt::Gps {
        t += "-gps";
    }
    if let Some(o) = &a.offsets {
        t += &format!("-off{}", o.iter().map(|v| format!("{v:.0}")).collect::<Vec<_>>().join("_"));
    }
    t
}

/// Per case and config: σ of `[yaw°, pitch°, roll°, horizontal m, up m]` and of the
/// weakest position direction (m).
type FisherRow = ([f64; 5], f64);

/// Median σ at the true pose (Fisher information of the control points, skyline and
/// ground constraint) for the first K points of each case: the constraint table measured.
fn fisher_md(title: &str, cases: &[Case], terrain: &Terrain, pool: &rayon::ThreadPool) -> String {
    const KS: [usize; 6] = [0, 1, 2, 3, 4, 6];
    // Per case, per (K, sky, ground): σ [yaw, pitch, roll, horizontal, up], weakest σ.
    let rows: Vec<Vec<FisherRow>> = pool.install(|| {
        cases
            .par_iter()
            .map(|c| {
                let truth = &c.truth.camera;
                let opts = HorizonOptions::for_camera(truth).reach_for_height(c.truth.agl_m);
                let pano = Panorama::render(terrain, truth.position, truth.refraction_k, &opts);
                let mut v = Vec::new();
                for k in KS {
                    for sky in [false, true] {
                        for ground in [false, true] {
                            let ctl = &c.problem.control[..k.min(c.problem.control.len())];
                            let info = information_at(
                                truth,
                                terrain,
                                ctl,
                                if sky { &c.problem.skyline } else { &[] },
                                sky.then_some(&pano),
                                if ground { HeightMode::Ground } else { HeightMode::Unknown },
                                false,
                                &c.problem.solve,
                                0.0,
                            );
                            let (s, w) = observability(&info);
                            v.push(([s[0], s[1], s[2], s[3].hypot(s[4]), s[5]], w.sigma_m));
                        }
                    }
                }
                v
            })
            .collect()
    });
    // σ this large means not determined (the ridge on the information keeps it finite).
    let fmt = |x: f64, undetermined: f64| {
        if x >= undetermined.min(UNOBSERVABLE) {
            "∞".to_string()
        } else if x >= 100.0 {
            format!("{x:.0}")
        } else if x >= 1.0 {
            format!("{x:.1}")
        } else {
            format!("{x:.3}")
        }
    };
    let mut s = format!(
        "### {title}\n\nMedian σ at the true pose over {} cases (2 px points, 3 px skyline, ground ±3 m); ∞ = not determined (σ ≥ 100° or ≥ 1000 m). \"pos ≤ 30 m\" = cases whose weakest position direction has σ ≤ 30 m.\n\n\
         | K | skyline | ground | yaw ° | pitch ° | roll ° | horiz m | up m | weakest m | pos ≤ 30 m |\n|---|---|---|---|---|---|---|---|---|---|\n",
        cases.len()
    );
    let mut j = 0;
    for k in KS {
        for sky in [false, true] {
            for ground in [false, true] {
                let col = |f: &dyn Fn(&FisherRow) -> f64| {
                    let mut v: Vec<f64> = rows.iter().map(|r| f(&r[j])).collect();
                    v.sort_by(f64::total_cmp);
                    percentile(&v, 0.5)
                };
                if k > 0 || sky {
                    let good = rows.iter().filter(|r| r[j].1 <= 30.0).count();
                    let _ = writeln!(
                        s,
                        "| {k} | {} | {} | {} | {} | {} | {} | {} | {} | {}/{} |",
                        if sky { "yes" } else { "no" },
                        if ground { "yes" } else { "no" },
                        fmt(col(&|r| r.0[0]), 100.0),
                        fmt(col(&|r| r.0[1]), 100.0),
                        fmt(col(&|r| r.0[2]), 100.0),
                        fmt(col(&|r| r.0[3]), 1000.0),
                        fmt(col(&|r| r.0[4]), 1000.0),
                        fmt(col(&|r| r.1), 1000.0),
                        good,
                        rows.len()
                    );
                }
                j += 1;
            }
        }
    }
    s
}

pub fn suite_name(a: &Args) -> &'static str {
    match (a.suite, a.detector) {
        (Suite::GpGround, true) => "gp-ground-detector",
        (s, _) => s.name(),
    }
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
    let cases = build_cases(&a, &terrain)?;
    let suite = suite_name(&a);
    let tag = run_tag(&a);
    std::fs::create_dir_all(&a.out_dir)?;
    if a.fisher {
        let title = format!("{suite}{tag} (n {}, split {:?})", cases.len(), a.split);
        let md = fisher_md(&title, &cases, &terrain, &pool);
        let path = a.out_dir.join(format!("{suite}{tag}-fisher.md"));
        std::fs::write(&path, &md).map_err(|e| format!("{}: {e}", path.display()))?;
        println!("{md}\nwrote {}", path.display());
        return Ok(());
    }
    if a.polish_audit {
        if a.ctrl != 1 {
            return Err("--polish-audit needs --ctrl 1".into());
        }
        let path = a.out_dir.join(format!("{suite}{tag}-polish.csv"));
        polish_audit(&a, &cases, &terrain, &path)?;
        println!("wrote {}", path.display());
        return Ok(());
    }
    for m in &methods {
        let outs = run_method(&cases, m.as_ref(), &terrain, a.threads, a.inner_threads)?;
        let mut csv = format!("{CSV_HEADER}\n");
        for (c, o) in cases.iter().zip(&outs) {
            csv += &csv_line(suite, m.name(), c, o);
            csv.push('\n');
        }
        let stem = a.out_dir.join(format!("{suite}{tag}-{}", m.name()));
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
        if a.joint {
            let path = a.out_dir.join(format!("{suite}{tag}-{}-joint.csv", m.name()));
            let csv = joint_csv(m.name(), &cases, &outs, &terrain, m.name().contains("ground"));
            std::fs::write(&path, csv).map_err(|e| format!("{}: {e}", path.display()))?;
            println!("wrote {}\n", path.display());
        }
        if a.diag {
            let path = a.out_dir.join(format!("{suite}{tag}-{}-diag.csv", m.name()));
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

/// Wilson score interval (95%) of `k` successes in `n`.
pub fn wilson(k: usize, n: usize) -> (f64, f64) {
    if n == 0 {
        return (0.0, 1.0);
    }
    let (z, n_f) = (1.96f64, n as f64);
    let p = k as f64 / n_f;
    let d = 1.0 + z * z / n_f;
    let c = (p + z * z / (2.0 * n_f)) / d;
    let h = z * (p * (1.0 - p) / n_f + z * z / (4.0 * n_f * n_f)).sqrt() / d;
    ((c - h).max(0.0), (c + h).min(1.0))
}

fn wilson_str(k: usize, n: usize) -> String {
    let (lo, hi) = wilson(k, n);
    format!("{:.0}–{:.0}", 100.0 * lo, 100.0 * hi)
}

/// Place-set metrics and their calibration, and the control-point re-ranking, when a method
/// returns them.
fn set_summary(cases: &[Case], outs: &[Outcome]) -> String {
    let n = outs.len();
    let mut s = String::new();
    let has_set = outs.iter().any(|o| o.w_correct.is_some());
    let succ = cases
        .iter()
        .zip(outs)
        .filter(|(c, o)| o.success(c.truth.agl_m))
        .count();
    let hit = outs.iter().filter(|o| o.set_hit).count();
    let sizes: Vec<f64> = outs.iter().map(|o| o.set_size as f64).collect();
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    let _ = writeln!(s, "\n#### Place sets\n");
    let _ = writeln!(
        s,
        "| n | success (top) | set_hit | set size mean / max | sets with > 1 place | mean weight on correct | mean calibrated prob. on correct | Brier (calibrated) |\n|---|---|---|---|---|---|---|---|"
    );
    let wc: Vec<f64> = outs.iter().map(|o| o.w_correct.unwrap_or(0.0)).collect();
    let pc: Vec<f64> = outs.iter().map(|o| o.p_correct.unwrap_or(0.0)).collect();
    // Brier score per case over its places plus "not found": Σ (p − correct)².
    let brier: Vec<f64> = outs
        .iter()
        .filter(|o| !o.places.is_empty())
        .map(|o| {
            let found: f64 = o.places.iter().map(|p| p.1).sum();
            let hit = o.places.iter().any(|p| p.2);
            o.places
                .iter()
                .map(|&(_, p, c)| (p - f64::from(u8::from(c))).powi(2))
                .sum::<f64>()
                + (1.0 - found - f64::from(u8::from(!hit))).powi(2)
        })
        .collect();
    let multi = outs.iter().filter(|o| o.set_size > 1).count();
    let _ = writeln!(
        s,
        "| {n} | {}/{n} = {:.0}% ({}) | {hit}/{n} = {:.0}% ({}) | {:.2} / {:.0} | {multi} | {} | {} | {} |",
        succ,
        100.0 * succ as f64 / n.max(1) as f64,
        wilson_str(succ, n),
        100.0 * hit as f64 / n.max(1) as f64,
        wilson_str(hit, n),
        mean(&sizes),
        sizes.iter().copied().fold(0.0, f64::max),
        if has_set { format!("{:.2}", mean(&wc)) } else { "–".into() },
        if has_set { format!("{:.2}", mean(&pc)) } else { "–".into() },
        if brier.is_empty() { "–".into() } else { format!("{:.3}", mean(&brier)) },
    );
    if has_set {
        // Top-place success split by set size: is a multi-place set a sign of ambiguity?
        for (label, keep) in [("one place", false), ("several places", true)] {
            let sel: Vec<_> = cases
                .iter()
                .zip(outs)
                .filter(|(_, o)| !o.places.is_empty() && (o.set_size > 1) == keep)
                .collect();
            let k = sel.iter().filter(|(c, o)| o.success(c.truth.agl_m)).count();
            let h = sel.iter().filter(|(_, o)| o.set_hit).count();
            let _ = writeln!(
                s,
                "\nSets with {label}: {} cases, top place correct {k} ({}), set holds the truth {h}.",
                sel.len(),
                wilson_str(k, sel.len())
            );
        }
        for (name, k) in [("relative weight", 0usize), ("calibrated probability", 1)] {
            let _ = writeln!(
                s,
                "\nCalibration of the {name} (every place of every set, binned):\n\n| bin | places | mean | fraction correct |\n|---|---|---|---|"
            );
            for (lo, hi) in [(0.0, 0.1), (0.1, 0.3), (0.3, 0.5), (0.5, 0.7), (0.7, 0.9), (0.9, 1.01)] {
                let sel: Vec<(f64, bool)> = outs
                    .iter()
                    .flat_map(|o| o.places.iter().map(move |p| (if k == 0 { p.0 } else { p.1 }, p.2)))
                    .filter(|&(w, _)| w >= lo && w < hi)
                    .collect();
                if sel.is_empty() {
                    continue;
                }
                let c = sel.iter().filter(|p| p.1).count();
                let _ = writeln!(
                    s,
                    "| {lo:.1}–{:.1} | {} | {:.2} | {:.2} ({}) |",
                    hi.min(1.0),
                    sel.len(),
                    mean(&sel.iter().map(|p| p.0).collect::<Vec<_>>()),
                    c as f64 / sel.len() as f64,
                    wilson_str(c, sel.len())
                );
            }
        }
        let _ = writeln!(
            s,
            "\nSum over cases of the calibrated probability on correct places: {:.1}; of all probability: {:.1}; sets that hold the truth: {hit}.",
            pc.iter().sum::<f64>(),
            outs.iter().map(|o| o.places.iter().map(|p| p.1).sum::<f64>()).sum::<f64>()
        );
    }
    let picks: Vec<(bool, bool, bool)> = cases
        .iter()
        .zip(outs)
        .filter_map(|(c, o)| {
            Some((o.top0_success?, o.pick_success?, o.success(c.truth.agl_m)))
        })
        .collect();
    if !picks.is_empty() {
        let m = picks.len();
        let k = |f: fn(&(bool, bool, bool)) -> bool| picks.iter().filter(|p| f(p)).count();
        let in_set: Vec<_> = picks
            .iter()
            .zip(outs.iter().filter(|o| o.pick_success.is_some()))
            .filter(|(_, o)| o.set_hit)
            .collect();
        let pick_in = in_set.iter().filter(|(p, _)| p.1).count();
        let _ = writeln!(
            s,
            "\n#### One control point\n\n| n | skyline-only best | control-point pick (no re-solve) | pick, in cases whose set holds the truth | re-solved (final) |\n|---|---|---|---|---|\n| {m} | {} ({}) | {} ({}) | {pick_in}/{} | {} ({}) |",
            k(|p| p.0),
            wilson_str(k(|p| p.0), m),
            k(|p| p.1),
            wilson_str(k(|p| p.1), m),
            in_set.len(),
            k(|p| p.2),
            wilson_str(k(|p| p.2), m),
        );
    }
    s
}
