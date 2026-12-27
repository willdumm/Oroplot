//! `sfm-register`: place a COLMAP structure-from-motion block on the DEM. The method is in
//! `sfm_core::register`; here are the arguments and the files.

use crate::common::{load_photo, parse_lonlat, Res, TerrainArgs};
use clap::Args as ClapArgs;
use nalgebra::Vector3;
use sfm_core::ba::ModelText;
use sfm_core::grid::Grid;
use sfm_core::register::{self, Grids, Options};
use sfm_core::sky::{Pt, SkyInput, Source};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

#[derive(ClapArgs, Clone)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// COLMAP sparse model directory in TXT format (cameras.txt, images.txt, points3D.txt).
    #[arg(long)]
    pub(crate) model: PathBuf,
    /// Prior position of the first frame (GPS).
    #[arg(long, value_name = "LON,LAT", allow_hyphen_values = true)]
    prior: String,
    /// Prior altitude of the first frame (m above sea level): reported, and a soft prior with
    /// --gps-weight > 0 and --alt-sigma.
    #[arg(long)]
    prior_alt: Option<f64>,
    /// GPS position of the last frame: with --gps-weight > 0, the block's horizontal travel
    /// direction is softly tied to the GPS track from --prior to here (if they are ≥ 30 m apart).
    #[arg(long, value_name = "LON,LAT", allow_hyphen_values = true)]
    prior_last: Option<String>,
    /// Weight of the soft GPS prior: each term adds ½·w²·ln(1 + (misfit/σ)²) to the per-point
    /// cost, so a stale fix costs little more than a far one. 0 (default) turns it off.
    #[arg(long, default_value_t = 0.0)]
    gps_weight: f64,
    /// σ of the first frame's horizontal offset from --prior (m).
    #[arg(long, default_value_t = 500.0)]
    gps_sigma: f64,
    /// Age of the GPS fix at the first frame (s): capture time minus the EXIF GPS time stamp.
    /// The camera may have moved up to age × the --speed maximum since the fix, so --gps-sigma
    /// grows to hypot(σ, that distance) and --search-radius by it.
    #[arg(long, default_value_t = 0.0)]
    gps_age: f64,
    /// σ of the first frame's altitude from --prior-alt (m).
    #[arg(long, default_value_t = 150.0)]
    alt_sigma: f64,
    /// σ of the travel direction from the GPS track (degrees).
    #[arg(long, default_value_t = 20.0)]
    track_sigma: f64,
    /// Beyond this many σ, the horizontal offset from --prior and the altitude misfit from
    /// --prior-alt also pay ½·w²·(misfit/σ − tail)², so a pose kilometres from the fix
    /// can't win on terrain fit alone (the Cauchy part saturates). 0 turns the tail off.
    #[arg(long, default_value_t = 1.0)]
    gps_tail: f64,
    /// Prior heading of the first frame's optical axis (degrees from true north).
    #[arg(long)]
    heading: f64,
    /// Heading search half-width (degrees).
    #[arg(long, default_value_t = 25.0)]
    heading_range: f64,
    /// Horizontal search radius around the prior position (m).
    #[arg(long, default_value_t = 3000.0)]
    search_radius: f64,
    /// Time between the first and last frame (s).
    #[arg(long)]
    duration: f64,
    /// Plausible speed range MIN,MAX (m/s), which bounds the initial scale.
    #[arg(long, default_value = "35,75")]
    speed: String,
    /// Frames (by name) to write camera JSONs for; default first, middle, last.
    #[arg(long, value_delimiter = ',')]
    frames: Vec<String>,
    /// Output directory.
    #[arg(long)]
    pub(crate) out: PathBuf,
    /// Also write a shaded-relief map of the DEM grid (lakes in blue, 1 km grid, prior in red).
    #[arg(long)]
    map: bool,
    /// Distinct grid-search basins to prescreen with a short LM on the 100 m level. The grid
    /// score ranks the true basin of a low pass poorly (IMG_3098 video: #450), so the default
    /// keeps them all (~1100 for a 3 km, ±180° search).
    #[arg(long, default_value_t = 5000)]
    prescreen: usize,
    /// Model points scored per pose in the grid search (its cost is linear in this).
    #[arg(long, default_value_t = 200)]
    search_points: usize,
    /// Grid search: score every start (~250 m apart) instead of the ~500 m starts and then the
    /// ~250 m ones around each distinct pose of those (about 3x the time).
    #[arg(long)]
    dense_search: bool,
    /// Prescreened basins to refine fully.
    #[arg(long, default_value_t = 24)]
    seeds: usize,
    /// Grid search: `tilt` searches heading, scale, position and four pitches, fitting the
    /// height and small tilts per pose in closed form; `lattice` searches pitch and roll on a
    /// lattice (slower, and ranks the true basin poorly); `none` skips the search and the
    /// prescreen and refines only the --seed poses.
    #[arg(long, value_enum, default_value_t = Search::Tilt)]
    pub(crate) search: Search,
    /// Extra starting pose YAW,PITCH,ROLL,SCALE,E,N,U (deg; metres per model unit; ENU metres
    /// from the prior, U = altitude): scored as given (stderr, points-seedK.csv), then refined
    /// with the searched seeds. Repeatable.
    #[arg(long, allow_hyphen_values = true)]
    pub(crate) seed: Vec<String>,
    /// Skyline of an image, NAME=PATH (repeatable): a photo, whose skyline is detected near
    /// the horizon each solution predicts (--sky-band), or a CSV of x,y skyline points at the
    /// camera's resolution. Adds a robust skyline likelihood, with each frame's σ and
    /// correlation length estimated from its misses, to the best few solutions (see
    /// sfm-core sky.rs); frames whose detected line lacks the predicted horizon's shape
    /// (--sky-alpha) are dropped. The solutions are re-ranked under one reference noise
    /// model; `result.cost` then includes the term, and sky-<frame>.csv holds the best
    /// solution's misses.
    #[arg(long)]
    pub(crate) sky: Vec<String>,
    /// Tempering of the skyline likelihood: its cost is multiplied by w² (1 = as estimated).
    #[arg(long, default_value_t = 1.0)]
    sky_weight: f64,
    /// Floor of a frame's estimated skyline σ (px).
    #[arg(long, default_value_t = 0.5)]
    sky_sigma: f64,
    /// Half-width (px) of the band around the predicted horizon in which a photo's skyline is
    /// detected (half as wide after the first round).
    #[arg(long, default_value_t = 100.0)]
    sky_band: f64,
    /// False-alarm rate of the test a photo's detected skyline must pass to be used: that
    /// the predicted horizon's shape explains it better than a straight line would.
    #[arg(long, default_value_t = 0.001)]
    sky_alpha: f64,
    /// With --sky: prior focal (px) of the main camera; default the model's focal. The focal
    /// moves under it unless --sky-fix-focal.
    #[arg(long)]
    focal_prior: Option<f64>,
    /// Relative σ of --focal-prior (0.02 for a sensor-table focal, 0.04 for a
    /// 35 mm-equivalent; see `lens-focal`).
    #[arg(long, default_value_t = 0.02)]
    focal_sigma: f64,
    /// With --sky: keep the focal fixed.
    #[arg(long)]
    sky_fix_focal: bool,
    /// Solutions (best first) the skyline term refines and re-ranks.
    #[arg(long, default_value_t = 3)]
    sky_solutions: usize,
    /// Diagnostic: hold the pitch (degrees) at this value through every refinement, the
    /// skyline one included, so a run per value profiles the fit against pitch.
    #[arg(long, allow_hyphen_values = true)]
    hold_pitch: Option<f64>,
    /// Measured gravity of an image, NAME=GX,GY,GZ (repeatable): the direction of "down" in
    /// that image's camera frame (x right, y down, z forward; any length), e.g. a phone's
    /// accelerometer reading. The grid search starts from the tilt it implies instead of
    /// searching pitch, and drops poses whose fitted tilt is more than --gravity-gate from it;
    /// with --gravity-weight above 0 it is also a soft prior on the block's tilt. Without it
    /// the full search runs.
    #[arg(long, allow_hyphen_values = true)]
    gravity: Vec<String>,
    /// σ of each measured gravity direction (degrees).
    #[arg(long, default_value_t = 3.0)]
    gravity_sigma: f64,
    /// Weight of the gravity prior: each image adds ½·w²·ln(1 + (misfit/σ)²) per tilt axis to
    /// the per-point cost, like --gps-weight. 0 (the default) uses the measurement only to
    /// steer the search: a phone's accelerometer in a turning or accelerating aircraft reads
    /// apparent gravity, up to 7-8° off the true tilt (IMG_7300-7302), and a prior pulls the
    /// pose there.
    #[arg(long, default_value_t = 0.0)]
    gravity_weight: f64,
    /// Grid search with --gravity: poses whose tilt is more than this (degrees) from the
    /// measured gravity of any image are dropped.
    #[arg(long, default_value_t = 12.0)]
    gravity_gate: f64,
    /// With --gravity: search by log-polar FFT instead of on the grid of starts, with a shorter
    /// prescreen and terrain out to 45 km. SFM_FFT=1 in the environment does the same.
    #[arg(long)]
    fft: bool,
    /// Rayon threads.
    #[arg(long, default_value_t = 2)]
    threads: usize,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Search {
    Tilt,
    Lattice,
    /// No search: refine only the --seed poses (a neighbouring candidate's solutions).
    None,
}

impl From<Search> for register::Search {
    fn from(s: Search) -> Self {
        match s {
            Search::Tilt => Self::Tilt,
            Search::Lattice => Self::Lattice,
            Search::None => Self::None,
        }
    }
}

/// The grids of the last registration in this process, with their terrain and prior: sfm-sweep
/// registers many candidates of one block around one prior.
static GRID_CACHE: Mutex<Option<(String, Grids)>> = Mutex::new(None);

/// `N` comma-separated numbers.
fn numbers<const N: usize>(what: &str, s: &str) -> Res<[f64; N]> {
    s.split(',')
        .map(|t| t.trim().parse::<f64>().ok())
        .collect::<Option<Vec<_>>>()
        .and_then(|v| v.try_into().ok())
        .ok_or_else(|| format!("{what}: expected {N} numbers, got '{s}'").into())
}

fn read_model(dir: &Path) -> Res<register::Model> {
    let read = |n: &str| {
        let p = dir.join(n);
        fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))
    };
    Ok(register::parse_model(&ModelText {
        cameras: read("cameras.txt")?,
        images: read("images.txt")?,
        points3d: read("points3D.txt")?,
    })?)
}

/// Reads `NAME=PATH` specs: PATH is a photo or a CSV of `x,y` skyline points at the
/// camera's resolution.
fn read_sky(specs: &[String]) -> Res<Vec<SkyInput>> {
    let mut out = Vec::new();
    for s in specs {
        let (name, path) = s
            .split_once('=')
            .ok_or_else(|| format!("--sky {s}: expected NAME=PATH"))?;
        let path = Path::new(path);
        let source = if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("csv"))
        {
            let pts = read_points(path)?;
            eprintln!("sky: {name}: {} points from {}", pts.len(), path.display());
            if pts.is_empty() {
                continue;
            }
            Source::Points(pts)
        } else {
            Source::Photo(load_photo(path)?)
        };
        out.push(SkyInput {
            name: name.to_owned(),
            source,
        });
    }
    Ok(out)
}

fn read_points(path: &Path) -> Res<Vec<Pt>> {
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(text
        .lines()
        .filter_map(|l| {
            let (x, y) = l.split_once(',')?;
            Some([x.trim().parse().ok()?, y.trim().parse().ok()?, 0.0])
        })
        .collect())
}

pub fn run(a: Args) -> Res<()> {
    fs::create_dir_all(&a.out)?;
    let model = read_model(&a.model)?;
    let sky = read_sky(&a.sky)?;
    let [vmin, vmax] = numbers("--speed MIN,MAX", &a.speed)?;
    let o = Options {
        prior: parse_lonlat(&a.prior)?,
        prior_last: a.prior_last.as_deref().map(parse_lonlat).transpose()?,
        speed: (vmin, vmax),
        search: a.search.into(),
        seed: a
            .seed
            .iter()
            .map(|s| numbers("--seed YAW,PITCH,ROLL,SCALE,E,N,U", s))
            .collect::<Res<_>>()?,
        gravity: a
            .gravity
            .iter()
            .map(|s| {
                let (name, v) = s.split_once('=').ok_or("--gravity NAME=GX,GY,GZ")?;
                Ok((name.to_owned(), numbers("--gravity NAME=GX,GY,GZ", v)?))
            })
            .collect::<Res<_>>()?,
        fft: a.fft || std::env::var_os("SFM_FFT").is_some(),
        prior_alt: a.prior_alt,
        gps_weight: a.gps_weight,
        gps_sigma: a.gps_sigma,
        gps_age: a.gps_age,
        alt_sigma: a.alt_sigma,
        track_sigma: a.track_sigma,
        gps_tail: a.gps_tail,
        heading: a.heading,
        heading_range: a.heading_range,
        search_radius: a.search_radius,
        duration: a.duration,
        frames: a.frames.clone(),
        prescreen: a.prescreen,
        search_points: a.search_points,
        dense_search: a.dense_search,
        seeds: a.seeds,
        sky_weight: a.sky_weight,
        sky_sigma: a.sky_sigma,
        sky_band: a.sky_band,
        sky_alpha: a.sky_alpha,
        focal_prior: a.focal_prior,
        focal_sigma: a.focal_sigma,
        sky_fix_focal: a.sky_fix_focal,
        sky_solutions: a.sky_solutions,
        hold_pitch: a.hold_pitch,
        gravity_sigma: a.gravity_sigma,
        gravity_weight: a.gravity_weight,
        gravity_gate: a.gravity_gate,
    };
    let terrain = a.terrain.load()?;
    let key = format!(
        "{:?} {} {:?} {}",
        a.terrain.dem, a.terrain.dem_encoding, a.terrain.synthetic, a.prior
    );
    let cached = GRID_CACHE
        .lock()
        .unwrap()
        .as_ref()
        .filter(|(k, _)| *k == key)
        .map(|(_, g)| g.clone());
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let out = pool.install(|| {
        register::run(&model, &terrain, o, sky, cached, &|m| eprintln!("{m}"))
            .map_err(|e| e.to_string())
    })?;
    for (name, text) in &out.files {
        fs::write(a.out.join(name), text)?;
    }
    if a.map {
        write_map(&out.grids.levels.last().unwrap().1, &a.out.join("map.png"))?;
    }
    *GRID_CACHE.lock().unwrap() = Some((key, out.grids));
    Ok(())
}

/// Shaded relief of the grid, north up: flat water-like cells blue, a line every km, the prior red.
fn write_map(g: &Grid, path: &Path) -> Res<()> {
    let n = g.n;
    let mut img = image::RgbImage::new(n as u32 - 2, n as u32 - 2);
    let gz = g.heights();
    let z = |ix: usize, iy: usize| gz[iy * n + ix] as f64;
    let km = (1000.0 / g.step).round() as usize;
    let centre = n / 2;
    for iy in 1..n - 1 {
        for ix in 1..n - 1 {
            let dx = (z(ix + 1, iy) - z(ix - 1, iy)) / (2.0 * g.step);
            let dy = (z(ix, iy + 1) - z(ix, iy - 1)) / (2.0 * g.step);
            // Light from the north-west, 45 degrees up.
            let nrm = Vector3::new(-dx, -dy, 1.0).normalize();
            let light = Vector3::new(-1.0, 1.0, 1.4).normalize();
            let v = (nrm.dot(&light).max(0.0) * 230.0) as u8;
            let flat = (0..9).all(|k| {
                let (jx, jy) = (ix + k % 3 - 1, iy + k / 3 - 1);
                (z(jx, jy) - z(ix, iy)).abs() < 0.3
            });
            let mut c = if flat && z(ix, iy) > 3.0 {
                [40, 90, 220]
            } else {
                [v, v, v]
            };
            if (ix as isize - centre as isize) % km as isize == 0
                || (iy as isize - centre as isize) % km as isize == 0
            {
                c = [c[0] / 2 + 100, c[1] / 2 + 60, c[2] / 2];
            }
            if (ix.abs_diff(centre) < 12 && iy.abs_diff(centre) < 2)
                || (iy.abs_diff(centre) < 12 && ix.abs_diff(centre) < 2)
            {
                c = [255, 0, 0];
            }
            img.put_pixel(ix as u32 - 1, (n - 2 - iy) as u32, image::Rgb(c));
        }
    }
    crate::common::save_png(&img, path, true)
}
