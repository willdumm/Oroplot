//! `sfm-register`: place a COLMAP structure-from-motion block on the DEM.
//!
//! The block (camera centres and sparse points in COLMAP's arbitrary frame) is
//! moved onto the terrain by a 7-DoF similarity: scale, rotation (written as
//! the yaw, pitch and roll of a reference frame) and translation. Each point's
//! residual is its height minus the terrain height below it. Near the
//! solution that is the point-to-surface distance divided by the cosine of the
//! slope, so the fit needs one DEM lookup per point and no ray casting.
//!
//! The DEM is first sampled onto a local ENU grid around the prior position,
//! with Gaussian-smoothed copies for a coarse-to-fine fit. A grid search over
//! heading, pitch, roll, scale and horizontal offset (the vertical offset is
//! the median residual) finds candidate basins; Levenberg–Marquardt with a
//! Cauchy loss refines the best few through the smoothing levels.

use crate::common::{parse_lonlat, write_json, Res, TerrainArgs};
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::lm::{minimize_analytic, LmOptions};
use monoplot::{CameraParams, Distortion, Intrinsics, Orientation};
use nalgebra::{DMatrix, DVector, Matrix3, Quaternion, UnitQuaternion, Vector3};
use rayon::prelude::*;
use serde::Serialize;
use std::fs;
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;

mod fft_proto;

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
    /// sfm_sky.rs); frames whose detected line lacks the predicted horizon's shape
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

/// Largest tilt (rad) the per-pose fit may add about each horizontal axis.
const MAX_TILT: f64 = 0.15;

/// Fits d ≈ p0 + p1·y + p2·x (point height misfit vs the point's ENU offset from the first
/// camera) by trimmed weighted least squares: residuals beyond `tau` after weighting are
/// left out. Starts from the median offset; returns [p0, p1, p2] with the tilts clamped.
fn fit_tilt(d: &[f64], b: &TiltBasis, med: f64, tau: f64) -> [f64; 3] {
    let mut p = [med, 0.0, 0.0];
    for _ in 0..3 {
        // Sums of w²·v·vᵀ (v = [1, y, x]) and w²·d·v over the points within `tau`.
        let mut s = [0.0; 6];
        let mut t = [0.0; 3];
        for (i, &di) in d.iter().enumerate() {
            let [x, y, w] = b.xyw[i];
            let r = (di - p[0] - p[1] * y - p[2] * x) * w;
            if r.abs() >= tau {
                continue;
            }
            let m = &b.vv[i];
            for (s, m) in s.iter_mut().zip(m) {
                *s += m;
            }
            t[0] += m[0] * di;
            t[1] += m[1] * di;
            t[2] += m[2] * di;
        }
        let ata = Matrix3::new(s[0], s[1], s[2], s[1], s[3], s[4], s[2], s[4], s[5]);
        let atb = Vector3::from(t);
        let Some(inv) = ata.try_inverse() else { break };
        let q = inv * atb;
        p = [
            q[0],
            q[1].clamp(-MAX_TILT, MAX_TILT),
            q[2].clamp(-MAX_TILT, MAX_TILT),
        ];
    }
    p
}

/// What [`fit_tilt`] needs of the points besides their misfits, fixed for one orientation of
/// the grid search: each point's (x, y, w) and the distinct entries of w²·v·vᵀ, v = [1, y, x].
struct TiltBasis {
    xyw: Vec<[f64; 3]>,
    vv: Vec<[f64; 6]>,
}

impl TiltBasis {
    fn new(xy: &[[f64; 2]], w: &[f64]) -> Self {
        let xyw = xy.iter().zip(w).map(|(&[x, y], &w)| [x, y, w]).collect();
        let vv = xy
            .iter()
            .zip(w)
            .map(|(&[x, y], &w)| {
                let ww = w * w;
                [ww, ww * y, ww * x, ww * y * y, ww * y * x, ww * x * x]
            })
            .collect();
        Self { xyw, vv }
    }
}

/// Best `max` candidates (sorted by cost) with no better one within `dist` m and `dyaw` degrees.
fn distinct(sorted: Vec<Candidate>, dist: f64, dyaw: f64, max: usize) -> Vec<Candidate> {
    let keep = distinct_idx(&sorted, dist, dyaw, max);
    let mut sorted: Vec<Option<Candidate>> = sorted.into_iter().map(Some).collect();
    keep.into_iter()
        .map(|i| sorted[i].take().unwrap())
        .collect()
}

/// Indices into `sorted` of the candidates [`distinct`] keeps.
fn distinct_idx(sorted: &[Candidate], dist: f64, dyaw: f64, max: usize) -> Vec<usize> {
    // Kept candidates hashed by `dist`-sized cells: only the 3x3 cells around one can be near.
    let mut cells: std::collections::HashMap<(i64, i64), Vec<usize>> = Default::default();
    let cell = |c: &Candidate| {
        (
            (c.east / dist).floor() as i64,
            (c.north / dist).floor() as i64,
        )
    };
    let mut kept: Vec<usize> = Vec::new();
    for (k, c) in sorted.iter().enumerate() {
        let (ce, cn) = cell(c);
        let near = (-1..=1).any(|de| {
            (-1..=1).any(|dn| {
                cells.get(&(ce + de, cn + dn)).is_some_and(|ix| {
                    ix.iter().any(|&i| {
                        let s = &sorted[kept[i]];
                        let dy = (s.yaw - c.yaw).rem_euclid(360.0);
                        (s.east - c.east).hypot(s.north - c.north) < dist
                            && dy.min(360.0 - dy) < dyaw
                    })
                })
            })
        });
        if !near {
            cells.entry((ce, cn)).or_default().push(kept.len());
            kept.push(k);
        }
        if kept.len() >= max {
            break;
        }
    }
    kept
}

// ---------------------------------------------------------------- COLMAP

#[derive(Clone, Copy, PartialEq)]
pub(crate) struct ColmapCamera {
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) f: f64,
    pub(crate) cx: f64,
    pub(crate) cy: f64,
    pub(crate) k1: f64,
}

pub(crate) struct Frame {
    pub(crate) name: String,
    pub(crate) camera: ColmapCamera,
    /// World-to-camera rotation.
    pub(crate) r: Matrix3<f64>,
    pub(crate) centre: Vector3<f64>,
}

pub(crate) struct Model {
    /// The video camera: the one most images use.
    pub(crate) camera: ColmapCamera,
    /// The video frames, in name order: they define the flight path and its timing.
    pub(crate) frames: Vec<Frame>,
    /// Images from other cameras (e.g. a Live Photo's still), posed in the same block.
    pub(crate) extras: Vec<Frame>,
    pub(crate) points: Vec<Vector3<f64>>,
    /// Per point: how well its depth is measured.
    pub(crate) point_info: Vec<PointInfo>,
}

/// What the BA says about how well a point is measured.
#[derive(Clone, Copy)]
pub(crate) struct PointInfo {
    /// Sine of the widest angle between rays to the point from cameras that see it. Depth
    /// along the ray is known to about distance · σ_θ · √2 / sin(parallax).
    pub(crate) sin_parallax: f64,
    /// Mean centre (model frame) of those cameras: the ray's origin.
    pub(crate) origin: Vector3<f64>,
}

impl Model {
    fn image(&self, name: &str) -> Option<&Frame> {
        self.frames
            .iter()
            .chain(&self.extras)
            .find(|f| f.name == name)
    }
}

fn data_lines(path: &Path) -> Res<Vec<String>> {
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(text
        .lines()
        .filter(|l| !l.starts_with('#'))
        .map(str::to_owned)
        .collect())
}

fn nums(s: &str) -> Res<Vec<f64>> {
    s.split_whitespace()
        .map(|t| t.parse::<f64>().map_err(|e| format!("'{t}': {e}").into()))
        .collect()
}

fn read_model(dir: &Path) -> Res<Model> {
    let mut cameras = std::collections::HashMap::new();
    for l in data_lines(&dir.join("cameras.txt"))? {
        let t: Vec<&str> = l.split_whitespace().collect();
        if t.is_empty() {
            continue;
        }
        if t[1] != "SIMPLE_RADIAL" {
            return Err(format!("camera {}: expected SIMPLE_RADIAL, got {}", t[0], t[1]).into());
        }
        let p = nums(&t[2..].join(" "))?;
        let camera = ColmapCamera {
            width: p[0] as u32,
            height: p[1] as u32,
            f: p[2],
            cx: p[3],
            cy: p[4],
            k1: p[5],
        };
        cameras.insert(t[0].to_owned(), camera);
    }

    // images.txt: one pose line then one observation line per image (which may be empty).
    let imgs = data_lines(&dir.join("images.txt"))?;
    let mut images = Vec::new();
    let mut centres = std::collections::HashMap::new();
    for l in imgs.iter().step_by(2) {
        let t: Vec<&str> = l.split_whitespace().collect();
        if t.len() < 10 {
            continue;
        }
        let v = nums(&t[1..8].join(" "))?;
        let q = UnitQuaternion::from_quaternion(Quaternion::new(v[0], v[1], v[2], v[3]));
        let r = q.to_rotation_matrix().into_inner();
        let tv = Vector3::new(v[4], v[5], v[6]);
        let camera = *cameras
            .get(t[8])
            .ok_or_else(|| format!("image {}: no camera {}", t[9], t[8]))?;
        let frame = Frame {
            name: t[9].to_owned(),
            camera,
            r,
            centre: -(r.transpose() * tv),
        };
        centres.insert(t[0].to_owned(), frame.centre);
        images.push((t[8].to_owned(), frame));
    }
    images.sort_by(|a, b| a.1.name.cmp(&b.1.name));
    let uses = |id: &String| images.iter().filter(|(c, _)| c == id).count();
    let video = cameras
        .keys()
        .max_by_key(|id| uses(id))
        .ok_or("no camera")?;
    let camera = cameras[video];
    let (frames, extras): (Vec<_>, Vec<_>) = images.into_iter().partition(|(c, _)| c == video);
    let (frames, extras) = (
        frames.into_iter().map(|(_, f)| f).collect(),
        extras.into_iter().map(|(_, f)| f).collect(),
    );

    // Keep well-measured points: low reprojection error, seen in several frames (all of them
    // in blocks of fewer than four, e.g. a pair of stills).
    let frames: Vec<Frame> = frames;
    let min_track = 4.min(frames.len());
    let mut points = Vec::new();
    let mut point_info = Vec::new();
    for l in data_lines(&dir.join("points3D.txt"))? {
        let t: Vec<&str> = l.split_whitespace().collect();
        if t.len() < 8 {
            continue;
        }
        let err: f64 = t[7].parse()?;
        let track = (t.len() - 8) / 2;
        if err < 1.0 && track >= min_track {
            let p = Vector3::new(t[1].parse()?, t[2].parse()?, t[3].parse()?);
            let seen: Vec<Vector3<f64>> = t[8..]
                .iter()
                .step_by(2)
                .filter_map(|id| centres.get(*id).copied())
                .collect();
            if seen.is_empty() {
                continue;
            }
            let origin = seen.iter().sum::<Vector3<f64>>() / seen.len() as f64;
            let rays: Vec<Vector3<f64>> = seen.iter().map(|c| (p - c).normalize()).collect();
            let mut sin_parallax: f64 = 0.0;
            for (i, a) in rays.iter().enumerate() {
                for b in &rays[i + 1..] {
                    sin_parallax = sin_parallax.max(a.cross(b).norm());
                }
            }
            points.push(p);
            point_info.push(PointInfo {
                sin_parallax,
                origin,
            });
        }
    }
    Ok(Model {
        camera,
        frames,
        extras,
        points,
        point_info,
    })
}

// ---------------------------------------------------------------- DEM grid

/// The grid levels (blur σ, grid) of the last registration in this process, with their terrain
/// key and half-width.
type GridLevels = Arc<Vec<(f64, Grid)>>;
static GRID_CACHE: Mutex<Option<(String, f64, GridLevels)>> = Mutex::new(None);

/// Terrain height (ENU up of the surface, m) on a square grid of the local ENU plane.
pub(crate) struct Grid {
    half: f64,
    step: f64,
    n: usize,
    z: Cells,
}

/// A grid's heights: all of them, or computed a chunk at a time on first use (refinement reads
/// only the parts of the fine levels near its candidates).
#[derive(Clone)]
enum Cells {
    Dense(Arc<Vec<f32>>),
    Lazy(Arc<Lazy>),
}

/// The heights of an `n`×`n` grid in square chunks of `CHUNK` cells, each with one more row
/// and column (shared with the next chunk) so that a cell's four corners are in one chunk.
struct Lazy {
    n: usize,
    /// Chunks per side.
    nc: usize,
    chunks: Vec<OnceLock<Vec<f32>>>,
    fill: Fill,
}

/// What a lazy grid's chunks hold.
enum Fill {
    /// The DEM.
    Dem(DemNodes),
    /// [`Grid::blurred`] of another grid of the same nodes, with these box half-widths.
    Blur { src: Cells, radii: [usize; 3] },
}

const CHUNK: usize = 256;

impl Lazy {
    fn new(n: usize, fill: Fill) -> Self {
        let nc = (n - 1).div_ceil(CHUNK);
        Self {
            n,
            nc,
            chunks: (0..nc * nc).map(|_| OnceLock::new()).collect(),
            fill,
        }
    }

    /// The first node of chunk `c` along an axis and its width in nodes.
    fn span(&self, c: usize) -> (usize, usize) {
        let c0 = c * CHUNK;
        (c0, (self.n - 1 - c0).min(CHUNK) + 1)
    }

    /// Chunk (cx, cy), row-major with its own width.
    fn chunk(&self, cx: usize, cy: usize) -> &[f32] {
        self.chunks[cy * self.nc + cx].get_or_init(|| {
            let ((x0, w), (y0, h)) = (self.span(cx), self.span(cy));
            match &self.fill {
                Fill::Dem(d) => d.block(x0..x0 + w, y0..y0 + h),
                Fill::Blur { src, radii } => blur_block(src, self.n, *radii, x0, w, y0, h),
            }
        })
    }
}

impl Cells {
    /// The heights of columns `xs` in rows `ys` of the `n`×`n` grid, row-major.
    fn region(&self, n: usize, xs: Range<usize>, ys: Range<usize>) -> Vec<f32> {
        let mut out = Vec::with_capacity(xs.len() * ys.len());
        for y in ys {
            match self {
                Cells::Dense(z) => out.extend_from_slice(&z[y * n + xs.start..y * n + xs.end]),
                Cells::Lazy(l) => {
                    // The last node of a chunk is also the first of the next: take each from
                    // the lower chunk, except on the grid's last row or column.
                    let cy = (y / CHUNK).min(l.nc - 1);
                    let mut x = xs.start;
                    while x < xs.end {
                        let cx = (x / CHUNK).min(l.nc - 1);
                        let (x0, w) = l.span(cx);
                        let end = xs.end.min(x0 + w);
                        let row = (y - cy * CHUNK) * w;
                        out.extend_from_slice(&l.chunk(cx, cy)[row + x - x0..row + end - x0]);
                        x = end;
                    }
                }
            }
        }
        out
    }
}

/// [`Grid::blurred`] of `src` (an `n`×`n` grid) at the `w`×`h` nodes from (x0, y0): the blur of
/// a copy reaching the boxes' total radius further each way (or to the grid's edge, where the
/// edge values repeat as in the whole grid's blur), cut back.
fn blur_block(
    src: &Cells,
    n: usize,
    radii: [usize; 3],
    x0: usize,
    w: usize,
    y0: usize,
    h: usize,
) -> Vec<f32> {
    let halo: usize = radii.iter().sum();
    let (ex0, ey0) = (x0.saturating_sub(halo), y0.saturating_sub(halo));
    let (ex1, ey1) = ((x0 + w + halo).min(n), (y0 + h + halo).min(n));
    let (ew, eh) = (ex1 - ex0, ey1 - ey0);
    let mut a = src.region(n, ex0..ex1, ey0..ey1);
    let mut t = vec![0f32; ew];
    for row in a.chunks_mut(ew) {
        for r in radii {
            box_pass_1(row, &mut t, r);
            row.copy_from_slice(&t);
        }
    }
    let mut t = vec![0f32; a.len()];
    for r in radii {
        box_pass(&a, &mut t, eh, ew, r);
        std::mem::swap(&mut a, &mut t);
    }
    let (dx, dy) = (x0 - ex0, y0 - ey0);
    (0..h)
        .flat_map(|i| a[(dy + i) * ew + dx..][..w].iter().copied())
        .collect()
}

/// The ENU <-> geodetic conversions of a grid's nodes. They are smooth, so they are done
/// exactly on a lattice every `LAT` nodes and interpolated bilinearly in between (error
/// ~ (LAT·step)² / R, millimetres).
struct DemNodes {
    terrain: Arc<terrain::Terrain>,
    zoom: u8,
    /// Lattice nodes per side.
    m: usize,
    /// Each lattice node's (Web Mercator x, y; ENU height of the sea-level surface).
    nodes: Vec<[f64; 3]>,
}

const LAT: usize = 16;

impl DemNodes {
    fn new(
        terrain: &Arc<terrain::Terrain>,
        frame: &EnuFrame,
        half: f64,
        step: f64,
        n: usize,
    ) -> Self {
        // The zoom whose pixel is nearest the step (in ratio): a finer one is only point-sampled
        // (aliased, and costs four times the tile decodes per zoom), a coarser one loses detail.
        let lat = frame.enu_to_geodetic(&Vector3::zeros()).lat;
        let px0 = terrain::tile::pixel_size(lat, 0, terrain.tile_size());
        let zoom = (px0 / step)
            .log2()
            .round()
            .clamp(0.0, terrain.max_zoom() as f64) as u8;
        let m = (n - 1) / LAT + 2;
        let nodes = (0..m * m)
            .into_par_iter()
            .map(|k| {
                let east = -half + (k % m * LAT) as f64 * step;
                let north = -half + (k / m * LAT) as f64 * step;
                // The surface point's ENU height: convert at sea level, then shift up by
                // the elevation (the tilt of the up axis over a few km is negligible).
                let g = frame.enu_to_geodetic(&Vector3::new(east, north, 0.0));
                let base = frame.geodetic_to_enu(LonLatAlt::new(g.lon, g.lat, 0.0)).z;
                [
                    terrain::tile::mercator_x(g.lon),
                    terrain::tile::mercator_y(g.lat),
                    base,
                ]
            })
            .collect();
        Self {
            terrain: terrain.clone(),
            zoom,
            m,
            nodes,
        }
    }

    /// The heights of columns `xs` in rows `ys`, row-major.
    fn block(&self, xs: Range<usize>, ys: Range<usize>) -> Vec<f32> {
        let (m, zoom) = (self.m, self.zoom);
        let mut s = self.terrain.sampler();
        let mut out = Vec::with_capacity(xs.len() * ys.len());
        // The lattice columns this block needs.
        let (i0, i1) = (xs.start / LAT, (xs.end - 1) / LAT + 2);
        for iy in ys {
            let (j, fy) = (iy / LAT, (iy % LAT) as f64 / LAT as f64);
            // The lattice interpolated to this row once; then linearly along it.
            let (r0, r1) = (
                &self.nodes[j * m..][i0..i1],
                &self.nodes[(j + 1) * m..][i0..i1],
            );
            let r: Vec<[f64; 3]> = r0
                .iter()
                .zip(r1)
                .map(|(a, b)| [0, 1, 2].map(|c| a[c] * (1.0 - fy) + b[c] * fy))
                .collect();
            out.extend(xs.clone().map(|ix| {
                let (i, fx) = (ix / LAT - i0, (ix % LAT) as f64 / LAT as f64);
                let (a, b) = (r[i], r[i + 1]);
                let v = |c: usize| a[c] * (1.0 - fx) + b[c] * fx;
                let h = s.elevation_mercator(v(0), v(1), zoom).unwrap_or(0.0);
                let base = v(2);
                (base + h) as f32
            }));
        }
        out
    }
}

impl Grid {
    pub(crate) fn new(half: f64, step: f64, n: usize, z: Vec<f32>) -> Self {
        Self {
            half,
            step,
            n,
            z: Cells::Dense(Arc::new(z)),
        }
    }

    /// All the heights, row-major; panics for a lazy grid.
    fn dense(&self) -> &[f32] {
        match &self.z {
            Cells::Dense(z) => z,
            Cells::Lazy(_) => panic!("a lazy grid has no dense heights"),
        }
    }

    /// The heights holding node (ix, iy), which must not be on the last row or column: the
    /// slice, the node's index in it and its row stride.
    #[inline]
    fn cell(&self, ix: usize, iy: usize) -> (&[f32], usize, usize) {
        match &self.z {
            Cells::Dense(z) => (z, iy * self.n + ix, self.n),
            Cells::Lazy(l) => {
                let (cx, cy) = (ix / CHUNK, iy / CHUNK);
                let w = l.span(cx).1;
                (l.chunk(cx, cy), (iy - cy * CHUNK) * w + ix - cx * CHUNK, w)
            }
        }
    }

    /// The DEM on nodes `step` apart within ±`half` of the frame's origin.
    pub(crate) fn sample(
        terrain: &Arc<terrain::Terrain>,
        frame: &EnuFrame,
        half: f64,
        step: f64,
        threads: usize,
    ) -> Self {
        let n = (2.0 * half / step) as usize + 1;
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        let rows: Vec<Vec<f32>> = pool.install(|| {
            let d = DemNodes::new(terrain, frame, half, step, n);
            (0..n)
                .into_par_iter()
                .map(|iy| d.block(0..n, iy..iy + 1))
                .collect()
        });
        Self::new(half, step, n, rows.concat())
    }

    /// [`Self::sample`], a chunk at a time on first use.
    pub(crate) fn lazy_sample(
        terrain: &Arc<terrain::Terrain>,
        frame: &EnuFrame,
        half: f64,
        step: f64,
    ) -> Self {
        let n = (2.0 * half / step) as usize + 1;
        let d = DemNodes::new(terrain, frame, half, step, n);
        Self {
            half,
            step,
            n,
            z: Cells::Lazy(Arc::new(Lazy::new(n, Fill::Dem(d)))),
        }
    }

    /// The half-widths of the three box passes of [`Self::blurred`].
    fn box_radii(&self, sigma: f64) -> [usize; 3] {
        let s = sigma / self.step;
        // Three box passes whose variances (w² − 1)/12 sum to s² (Kovesi): odd widths w and
        // w + 2, so that the blur is close to σ at any step.
        let wl = ((4.0 * s * s + 1.0).sqrt().floor() as usize).max(1);
        let wl = if wl % 2 == 0 { wl - 1 } else { wl };
        let m = ((12.0 * s * s - 3.0 * (wl * wl) as f64 - 12.0 * wl as f64 - 9.0)
            / (-4.0 * wl as f64 - 4.0))
            .round()
            .clamp(0.0, 3.0) as usize;
        std::array::from_fn(|i| if i < m { wl / 2 } else { wl / 2 + 1 })
    }

    /// [`Self::blurred`], a chunk at a time on first use.
    pub(crate) fn lazily_blurred(&self, sigma: f64) -> Self {
        let fill = Fill::Blur {
            src: self.z.clone(),
            radii: self.box_radii(sigma),
        };
        Self {
            half: self.half,
            step: self.step,
            n: self.n,
            z: Cells::Lazy(Arc::new(Lazy::new(self.n, fill))),
        }
    }

    /// Gaussian blur with standard deviation `sigma` (m), as three box passes per axis.
    pub(crate) fn blurred(&self, sigma: f64) -> Self {
        let n = self.n;
        let radii = self.box_radii(sigma);
        let mut z: Vec<f32> = self.dense().to_vec();
        // The east and north passes commute, so all three east passes run on each row while it
        // is in cache, then all three north passes on bands of columns copied into a scratch.
        z.par_chunks_mut(n).for_each_init(
            || vec![0f32; n],
            |tmp, row| {
                for r in radii {
                    box_pass(row, tmp, n, 1, r);
                    row.copy_from_slice(tmp);
                }
            },
        );
        const BAND: usize = 64;
        let bands: Vec<Vec<f32>> = (0..n.div_ceil(BAND))
            .into_par_iter()
            .map(|b| {
                let (c0, c1) = (b * BAND, ((b + 1) * BAND).min(n));
                let bw = c1 - c0;
                let mut a: Vec<f32> = (0..n)
                    .flat_map(|i| z[i * n + c0..i * n + c1].iter().copied())
                    .collect();
                let mut t = vec![0f32; a.len()];
                for r in radii {
                    box_pass(&a, &mut t, n, bw, r);
                    std::mem::swap(&mut a, &mut t);
                }
                a
            })
            .collect();
        for (b, a) in bands.iter().enumerate() {
            let (c0, bw) = (b * BAND, a.len() / n);
            for i in 0..n {
                z[i * n + c0..i * n + c0 + bw].copy_from_slice(&a[i * bw..(i + 1) * bw]);
            }
        }
        Self::new(self.half, self.step, n, z)
    }

    /// The mean over each `k`×`k` box (`k` odd) centred on every `k`-th node (edge values
    /// repeated): a grid `k` times coarser with the same origin, for a blur far wider than
    /// `k` steps. The box adds a variance of (k² − 1)/12 steps² per axis.
    #[cfg(test)]
    pub(crate) fn downsampled(&self, k: usize) -> Self {
        assert!(k % 2 == 1);
        let (n, h) = (self.n, (k / 2) as isize);
        let m = (n - 1) / k + 1;
        let clamp = |i: isize| i.clamp(0, n as isize - 1) as usize;
        let z = self.dense();
        let rows: Vec<Vec<f32>> = (0..m)
            .into_par_iter()
            .map(|iy| {
                let mut acc = vec![0f64; m];
                for d in -h..=h {
                    let row = &z[clamp((iy * k) as isize + d) * n..][..n];
                    for (ix, a) in acc.iter_mut().enumerate() {
                        for e in -h..=h {
                            *a += row[clamp((ix * k) as isize + e)] as f64;
                        }
                    }
                }
                acc.iter().map(|a| (a / (k * k) as f64) as f32).collect()
            })
            .collect();
        Self::new(self.half, self.step * k as f64, m, rows.concat())
    }

    /// Bilinear height at (east, north); `None` outside the grid.
    #[inline]
    /// Terrain slope (∂h/∂e, ∂h/∂n) by central differences over one grid step; zero off
    /// the grid.
    pub(crate) fn gradient(&self, e: f64, n: f64) -> (f64, f64) {
        let h = self.step;
        match (
            self.at(e + h, n),
            self.at(e - h, n),
            self.at(e, n + h),
            self.at(e, n - h),
        ) {
            (Some(a), Some(b), Some(c), Some(d)) => ((a - b) / (2.0 * h), (c - d) / (2.0 * h)),
            _ => (0.0, 0.0),
        }
    }

    pub(crate) fn at(&self, e: f64, nn: f64) -> Option<f64> {
        let x = (e + self.half) / self.step;
        let y = (nn + self.half) / self.step;
        let last = (self.n - 1) as f64;
        if !(x >= 0.0 && y >= 0.0 && x < last && y < last) {
            return None;
        }
        let (ix, iy) = (x as usize, y as usize);
        let (fx, fy) = (x - ix as f64, y - iy as f64);
        let (z, i, w) = self.cell(ix, iy);
        let a = z[i] as f64 * (1.0 - fx) + z[i + 1] as f64 * fx;
        let b = z[i + w] as f64 * (1.0 - fx) + z[i + w + 1] as f64 * fx;
        Some(a * (1.0 - fy) + b * fy)
    }

    /// [`Self::at`] and its gradient (∂h/∂e, ∂h/∂n) within the same cell.
    #[inline]
    pub(crate) fn at_grad(&self, e: f64, nn: f64) -> Option<(f64, f64, f64)> {
        let x = (e + self.half) / self.step;
        let y = (nn + self.half) / self.step;
        let last = (self.n - 1) as f64;
        if !(x >= 0.0 && y >= 0.0 && x < last && y < last) {
            return None;
        }
        let (ix, iy) = (x as usize, y as usize);
        let (fx, fy) = (x - ix as f64, y - iy as f64);
        let (z, i, w) = self.cell(ix, iy);
        let (z00, z10) = (z[i] as f64, z[i + 1] as f64);
        let (z01, z11) = (z[i + w] as f64, z[i + w + 1] as f64);
        let a = z00 * (1.0 - fx) + z10 * fx;
        let b = z01 * (1.0 - fx) + z11 * fx;
        let de = ((z10 - z00) * (1.0 - fy) + (z11 - z01) * fy) / self.step;
        Some((a * (1.0 - fy) + b * fy, de, (b - a) / self.step))
    }
}

/// One box pass of half-width `r` (edge values repeated) along the `n` rows of `src`, each
/// `b` values wide (`b` independent sequences, interleaved), into `dst`.
fn box_pass(src: &[f32], dst: &mut [f32], n: usize, b: usize, r: usize) {
    if b == 1 {
        return box_pass_1(&src[..n], &mut dst[..n], r);
    }
    let w = (2 * r + 1) as f64;
    let row = |i: isize| &src[i.clamp(0, n as isize - 1) as usize * b..][..b];
    let mut acc = vec![0f64; b];
    for i in -(r as isize)..=(r as isize) {
        for (a, v) in acc.iter_mut().zip(row(i)) {
            *a += *v as f64;
        }
    }
    for i in 0..n {
        for (o, a) in dst[i * b..(i + 1) * b].iter_mut().zip(&acc) {
            *o = (*a / w) as f32;
        }
        let (add, sub) = (
            row(i as isize + r as isize + 1),
            row(i as isize - r as isize),
        );
        for ((a, p), m) in acc.iter_mut().zip(add).zip(sub) {
            *a += *p as f64 - *m as f64;
        }
    }
}

/// [`box_pass`] along one sequence (`b` = 1), with the same arithmetic in the same order: the
/// general loop's per-element slices cost several times the sums themselves.
fn box_pass_1(src: &[f32], dst: &mut [f32], r: usize) {
    let n = src.len();
    let w = (2 * r + 1) as f64;
    let at = |i: isize| src[i.clamp(0, n as isize - 1) as usize] as f64;
    let mut acc = 0f64;
    for i in -(r as isize)..=(r as isize) {
        acc += at(i);
    }
    let r = r as isize;
    for (i, o) in dst.iter_mut().enumerate() {
        *o = (acc / w) as f32;
        let i = i as isize;
        acc += at(i + r + 1) - at(i - r);
    }
}

/// [`Grid::at`] for fixed points shifted by every offset of a lattice whose step is `k`
/// grid steps: a point's cell fractions are the same at every offset, so its cell and
/// weights are found once and an offset only shifts the index.
struct LatticeLookup<'g> {
    grid: &'g Grid,
    k: i64,
    /// Each point's position in grid steps at offset (0, 0).
    g: Vec<[f64; 2]>,
    /// Its cell's first node index and its fractions within the cell.
    cell: Vec<(i64, [f64; 2])>,
    /// The bounds of `g`.
    lo: [f64; 2],
    hi: [f64; 2],
}

impl<'g> LatticeLookup<'g> {
    fn new(grid: &'g Grid, k: i64, pts: impl IntoIterator<Item = [f64; 2]>) -> Self {
        let g: Vec<[f64; 2]> = pts
            .into_iter()
            .map(|[e, n]| [(e + grid.half) / grid.step, (n + grid.half) / grid.step])
            .collect();
        let cell = g
            .iter()
            .map(|&[x, y]| {
                let (ix, iy) = (x.floor(), y.floor());
                (iy as i64 * grid.n as i64 + ix as i64, [x - ix, y - iy])
            })
            .collect();
        let bound = |pick: fn(f64, f64) -> f64, init: f64| {
            g.iter()
                .fold([init; 2], |b, p| [pick(b[0], p[0]), pick(b[1], p[1])])
        };
        Self {
            grid,
            k,
            lo: bound(f64::min, f64::INFINITY),
            hi: bound(f64::max, f64::NEG_INFINITY),
            g,
            cell,
        }
    }

    /// Whether `Grid::at` finds a height for every point at lattice offset (i, j).
    fn covers(&self, i: i64, j: i64) -> bool {
        let last = (self.grid.n - 1) as f64;
        let (di, dj) = ((self.k * i) as f64, (self.k * j) as f64);
        self.lo[0] + di >= 0.0
            && self.lo[1] + dj >= 0.0
            && self.hi[0] + di < last
            && self.hi[1] + dj < last
    }

    /// Point `p`'s height at offset (i, j), which `covers` must have accepted.
    #[inline]
    fn at(&self, p: usize, i: i64, j: i64) -> f64 {
        let n = self.grid.n;
        let (c, [fx, fy]) = self.cell[p];
        let idx = (c + self.k * (j * n as i64 + i)) as usize;
        let z = self.grid.dense();
        let a = z[idx] as f64 * (1.0 - fx) + z[idx + 1] as f64 * fx;
        let b = z[idx + n] as f64 * (1.0 - fx) + z[idx + n + 1] as f64 * fx;
        a * (1.0 - fy) + b * fy
    }

    /// Point `p`'s height at offset (i, j); `None` off the grid.
    fn at_checked(&self, p: usize, i: i64, j: i64) -> Option<f64> {
        let last = (self.grid.n - 1) as f64;
        let [x, y] = self.g[p];
        let (x, y) = (x + (self.k * i) as f64, y + (self.k * j) as f64);
        (x >= 0.0 && y >= 0.0 && x < last && y < last).then(|| self.at(p, i, j))
    }
}

// ---------------------------------------------------------------- the fit

/// x = [yaw°, pitch°, roll° of frame 0, ln scale, east, north, up of frame 0].
pub(crate) struct Block<'a> {
    pub(crate) model: &'a Model,
    /// Soft bounds on ln scale (from the speed range) and on yaw (compass ± range).
    ln_scale: (f64, f64),
    yaw: (f64, f64),
    /// Centre of the camera path and the median point distance from it (model units).
    path_centre: Vector3<f64>,
    median_dist: f64,
    /// Points relative to frame 0's centre.
    pub(crate) pts: Vec<Pt3>,
    cams: Vec<Vector3<f64>>,
    gps: Option<GpsPrior>,
    gravity: Option<GravityPrior>,
    /// --hold-pitch (degrees).
    hold_pitch: Option<f64>,
}

/// Soft prior on the block's tilt from measured gravity directions (see --gravity).
struct GravityPrior {
    weight: f64,
    /// σ (rad).
    sigma: f64,
    /// Per image: its camera-from-model rotation, the measured unit down vector in its camera
    /// frame, and two unit vectors perpendicular to it (the tilt axes).
    frames: Vec<(Matrix3<f64>, [Vector3<f64>; 3])>,
}

impl GravityPrior {
    /// Each image's tilt misfit about its two axes (rad) for model-to-ENU rotation `m`.
    fn misfits<'a>(&'a self, m: &Matrix3<f64>) -> impl Iterator<Item = [f64; 2]> + 'a {
        let down = m.transpose() * Vector3::new(0.0, 0.0, -1.0);
        self.frames.iter().map(move |(r, [g, e1, e2])| {
            let p = r * down;
            let c = p.dot(g);
            [p.dot(e1).atan2(c), p.dot(e2).atan2(c)]
        })
    }

    /// The largest angle (degrees) between a predicted and a measured down direction.
    fn worst_deg(&self, m: &Matrix3<f64>) -> f64 {
        self.misfits(m)
            .map(|[a, b]| a.hypot(b).to_degrees())
            .fold(0.0, f64::max)
    }

    /// Pitch and roll (degrees) of frame 0 that the measurements imply (their mean down
    /// direction in frame 0's camera).
    fn frame0_tilt(&self, r0: &Matrix3<f64>) -> (f64, f64) {
        let d: Vector3<f64> = self
            .frames
            .iter()
            .map(|(r, [g, _, _])| r0 * r.transpose() * g)
            .sum::<Vector3<f64>>()
            .normalize();
        let up = -d;
        let fwd = Vector3::new(0.0, 0.0, 1.0);
        let north = (fwd - up * fwd.dot(&up)).normalize();
        let east = north.cross(&up);
        let o = Orientation::from_enu_from_cam(&Matrix3::from_rows(&[
            east.transpose(),
            north.transpose(),
            up.transpose(),
        ]));
        (o.pitch, o.roll)
    }
}

/// Parses --gravity NAME=GX,GY,GZ entries against the model's images.
fn gravity_prior(
    model: &Model,
    specs: &[String],
    sigma_deg: f64,
    weight: f64,
) -> Res<Option<GravityPrior>> {
    if specs.is_empty() {
        return Ok(None);
    }
    let mut frames = Vec::new();
    for s in specs {
        let (name, v) = s.split_once('=').ok_or("--gravity NAME=GX,GY,GZ")?;
        let v: Vec<f64> = v
            .split(',')
            .map(|t| t.trim().parse::<f64>())
            .collect::<Result<_, _>>()?;
        let [x, y, z] = v[..] else {
            return Err("--gravity NAME=GX,GY,GZ".into());
        };
        let g = Vector3::new(x, y, z);
        if g.norm() < 1e-9 {
            return Err(format!("--gravity {name}: zero vector").into());
        }
        let g = g.normalize();
        let f = model
            .image(name)
            .ok_or_else(|| format!("--gravity: no image {name} in the model"))?;
        let a = if g.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let e1 = g.cross(&a).normalize();
        let e2 = g.cross(&e1);
        frames.push((f.r, [g, e1, e2]));
    }
    Ok(Some(GravityPrior {
        weight,
        sigma: sigma_deg.to_radians(),
        frames,
    }))
}

/// A block point (relative to frame 0's centre) and how well the BA fixed its depth.
#[derive(Clone, Copy)]
pub(crate) struct Pt3 {
    pub(crate) p: Vector3<f64>,
    /// Ray origin (mean centre of the cameras that see it), relative to frame 0's centre.
    o: Vector3<f64>,
    /// σ along the ray over σ across it: √2 / sin(parallax), capped.
    along: f64,
    /// The misfit's weight for the point's distance: the median distance over its own, from
    /// the path's centre in the model (`Posed::weight`).
    dist_w: f64,
}

impl Pt3 {
    fn new(
        p: Vector3<f64>,
        o: Vector3<f64>,
        along: f64,
        path_centre: &Vector3<f64>,
        median_dist: f64,
    ) -> Self {
        Self {
            p,
            o,
            along,
            dist_w: median_dist / (p - path_centre).norm().max(1e-9),
        }
    }
}

/// Cap of a point's along-ray σ over its across-ray σ (a parallax of about 0.08°).
const MAX_ALONG: f64 = 1000.0;

/// Soft GPS prior on the first frame's position and altitude and on the travel direction, as
/// Cauchy terms (see --gps-weight). The ENU origin is the GPS position of the first frame.
struct GpsPrior {
    weight: f64,
    sigma: f64,
    alt: Option<(f64, f64)>,
    /// Quadratic tail beyond this many σ (0: none).
    tail: f64,
    /// Unit horizontal GPS track (first to last frame) and σ (rad).
    track: Option<(Vector3<f64>, f64)>,
}

impl Block<'_> {
    pub(crate) fn rotation(&self, x: &[f64]) -> Matrix3<f64> {
        Orientation::new(x[0], x[1], x[2]).enu_from_cam() * self.model.frames[0].r
    }

    pub(crate) fn place(&self, x: &[f64], v: &Vector3<f64>, m: &Matrix3<f64>) -> Vector3<f64> {
        x[3].exp() * (m * v) + Vector3::new(x[4], x[5], x[6])
    }

    /// `place` and `weight` at pose `x` with its rotation and exponentials evaluated once,
    /// for the per-point loops of a fit (same values, bit for bit).
    fn posed(&self, x: &[f64]) -> Posed {
        let mid = 0.5 * (self.ln_scale.0 + self.ln_scale.1);
        Posed {
            m: self.rotation(x),
            scale: x[3].exp(),
            shift: Vector3::new(x[4], x[5], x[6]),
            weight_scale: (mid - x[3]).exp(),
        }
    }

    /// Each point's height-misfit σ relative to the median point's, at pose `x` on grid
    /// `g`. A point is known to σ_θ·distance across its ray and `along` times that along it
    /// (poorly for a far point seen with little parallax). Misplaced along the ray it slides
    /// over the terrain, so its misfit changes by (u_z − ∇h·u_h) per metre; across the ray, by
    /// about √(1 + |∇h|²). The distance itself is in the misfit's weight (`Block::weight`),
    /// so this is the inflation over a point seen square-on with good parallax. Normalized
    /// by the median, so that only the points' relative weights change.
    pub(crate) fn inflation(&self, g: &Grid, x: &[f64], pts: &[Pt3]) -> Vec<f64> {
        let m = self.rotation(x);
        let mut phi: Vec<f64> = pts
            .iter()
            .map(|pt| {
                let q = self.place(x, &pt.p, &m);
                let (gx, gy) = g.gradient(q.x, q.y);
                let u = (m * (pt.p - pt.o)).normalize();
                let along = pt.along * (u.z - gx * u.x - gy * u.y);
                (1.0 + gx * gx + gy * gy + along * along).sqrt()
            })
            .collect();
        let mut s = phi.clone();
        let med = if s.is_empty() {
            1.0
        } else {
            let mid = s.len() / 2;
            *s.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1
        };
        for v in &mut phi {
            *v /= med;
        }
        phi
    }
}

/// A pose prepared by `Block::posed`.
struct Posed {
    m: Matrix3<f64>,
    scale: f64,
    shift: Vector3<f64>,
    weight_scale: f64,
}

impl Posed {
    #[inline]
    fn place(&self, v: &Vector3<f64>) -> Vector3<f64> {
        self.scale * (self.m * v) + self.shift
    }

    /// Divides a vertical misfit by the point's distance from the cameras (relative to the
    /// median, at the middle of the scale range), so misfits are angles in disguise and
    /// shrinking the block gains nothing.
    #[inline]
    fn weight(&self, pt: &Pt3) -> f64 {
        pt.dist_w * self.weight_scale
    }
}

/// Cauchy-weighted residual: ½ r'² = ½ c² ln(1 + (r/c)²).
#[inline]
pub(crate) fn cauchy(r: f64, c: f64) -> f64 {
    r.signum() * c * (1.0 + (r / c).powi(2)).ln().sqrt()
}

/// d cauchy(r, c) / dr.
#[inline]
fn cauchy_slope(r: f64, c: f64) -> f64 {
    let u = r / c;
    if u.abs() < 1e-6 {
        return 1.0;
    }
    u.abs() / ((1.0 + u * u) * (u * u).ln_1p().sqrt())
}

pub(crate) const OUTSIDE: f64 = 500.0;
/// Cameras must clear the terrain by this much (m).
const CLEARANCE: f64 = 50.0;

/// Each point's ground position (E, N) and weighted misfit (the point residual before the
/// Cauchy loss; `None` off the grid) at pose `x`.
pub(crate) fn misfits(
    b: &Block,
    g: &Grid,
    x: &[f64],
    pts: &[Pt3],
    phi: &[f64],
) -> Vec<(f64, f64, Option<f64>)> {
    let pose = b.posed(x);
    pts.iter()
        .zip(phi)
        .map(|(pt, f)| {
            let q = pose.place(&pt.p);
            let d = g.at(q.x, q.y).map(|h| (q.z - h) * pose.weight(pt) / f);
            (q.x, q.y, d)
        })
        .collect()
}

/// Point and prior residuals at pose `x`; `phi` is each point's relative σ
/// (`Block::inflation`, held fixed through a fit).
pub(crate) fn residuals(
    b: &Block,
    g: &Grid,
    x: &[f64],
    c: f64,
    pts: &[Pt3],
    phi: &[f64],
) -> DVector<f64> {
    let pose = b.posed(x);
    let mut r = Vec::with_capacity(pts.len() + b.cams.len());
    for (pt, f) in pts.iter().zip(phi) {
        let q = pose.place(&pt.p);
        let d = g
            .at(q.x, q.y)
            .map_or(OUTSIDE, |h| (q.z - h) * pose.weight(pt) / f);
        r.push(cauchy(d, c));
    }
    for p in &b.cams {
        let q = pose.place(p);
        let short = g
            .at(q.x, q.y)
            .map_or(0.0, |h| (CLEARANCE - (q.z - h)).max(0.0));
        r.push(short / CLEARANCE_UNIT);
    }
    prior_rows(b, x, c, &pose, pts.len(), &mut r);
    DVector::from_vec(r)
}

/// Metres of missing camera clearance per unit of residual.
const CLEARANCE_UNIT: f64 = 5.0;

/// The rows of [`residuals`] after the points' and the cameras' clearance: priors and
/// barriers. They do not depend on the terrain.
fn prior_rows(b: &Block, x: &[f64], c: f64, pose: &Posed, n_pts: usize, r: &mut Vec<f64>) {
    let m = pose.m;
    // Barriers: without them the cost is minimised by shrinking the block onto the surface.
    let w = (n_pts as f64).sqrt() * c;
    let out_of =
        |v: f64, (lo, hi): (f64, f64), unit: f64| ((lo - v).max(0.0) + (v - hi).max(0.0)) / unit;
    if let Some(gp) = &b.gps {
        // Scaled by √N like the barriers, so each term's share of the per-point cost is
        // ½ w² ln(1 + (misfit/σ)²) whatever the number of points.
        let k = (n_pts as f64).sqrt() * gp.weight;
        r.push(k * cauchy(x[4] / gp.sigma, 1.0));
        r.push(k * cauchy(x[5] / gp.sigma, 1.0));
        let tail = |u: f64| {
            if gp.tail > 0.0 {
                k * (u.abs() - gp.tail).max(0.0)
            } else {
                0.0
            }
        };
        r.push(tail(x[4].hypot(x[5]) / gp.sigma));
        if let Some((alt, sigma)) = gp.alt {
            r.push(k * cauchy((x[6] - alt) / sigma, 1.0));
            r.push(tail((x[6] - alt) / sigma));
        }
        if let (Some((dir, sigma)), Some(last)) = (gp.track, b.cams.last()) {
            let d = m * last;
            let ang = (dir.x * d.y - dir.y * d.x).atan2(dir.x * d.x + dir.y * d.y);
            r.push(k * cauchy(ang / sigma, 1.0));
        }
    }
    if let Some(gp) = &b.gravity {
        let k = (n_pts as f64).sqrt() * gp.weight;
        for [a1, a2] in gp.misfits(&m) {
            r.push(k * cauchy(a1 / gp.sigma, 1.0));
            r.push(k * cauchy(a2 / gp.sigma, 1.0));
        }
    }
    r.push(w * out_of(x[3], b.ln_scale, 0.02));
    r.push(b.hold_pitch.map_or(0.0, |p| w * (x[1] - p) / 0.01));
    let dyaw = (x[0] - 0.5 * (b.yaw.0 + b.yaw.1) + 180.0).rem_euclid(360.0) - 180.0;
    r.push(
        w * out_of(
            dyaw,
            (-0.5 * (b.yaw.1 - b.yaw.0), 0.5 * (b.yaw.1 - b.yaw.0)),
            1.0,
        ),
    );
}

/// Jacobian of [`residuals`]: analytic in the point and camera-clearance rows (the bilinear
/// terrain gradient of the cell each point or camera falls in), forward differences with
/// `steps` in the few prior rows.
pub(crate) fn residuals_jacobian(
    b: &Block,
    g: &Grid,
    x: &[f64],
    c: f64,
    pts: &[Pt3],
    phi: &[f64],
    steps: &[f64],
) -> DMatrix<f64> {
    let pose = b.posed(x);
    let partials = Orientation::new(x[0], x[1], x[2]).enu_from_cam_partials();
    let deg = std::f64::consts::PI / 180.0;
    let dm = partials.map(|p| pose.scale * deg * p * b.model.frames[0].r);
    let mut rest = Vec::new();
    prior_rows(b, x, c, &pose, pts.len(), &mut rest);
    let n_cams = b.cams.len();
    let mut j = DMatrix::zeros(pts.len() + n_cams + rest.len(), 7);
    for (k, p) in b.cams.iter().enumerate() {
        let smv = pose.scale * (pose.m * p);
        let q = smv + pose.shift;
        let Some((h, he, hn)) = g.at_grad(q.x, q.y) else {
            continue;
        };
        if CLEARANCE - (q.z - h) <= 0.0 {
            continue;
        }
        // The row is (CLEARANCE − (q_z − h)) / unit: its slope is minus that of the height.
        let slope = |u: Vector3<f64>| -(u.z - he * u.x - hn * u.y) / CLEARANCE_UNIT;
        let i = pts.len() + k;
        for a in 0..3 {
            j[(i, a)] = slope(dm[a] * p);
        }
        j[(i, 3)] = slope(smv);
        j[(i, 4)] = he / CLEARANCE_UNIT;
        j[(i, 5)] = hn / CLEARANCE_UNIT;
        j[(i, 6)] = -1.0 / CLEARANCE_UNIT;
    }
    for (i, (pt, f)) in pts.iter().zip(phi).enumerate() {
        let smv = pose.scale * (pose.m * pt.p);
        let q = smv + pose.shift;
        let Some((h, he, hn)) = g.at_grad(q.x, q.y) else {
            continue;
        };
        let wf = pose.weight(pt) / f;
        let d = (q.z - h) * wf;
        let k = cauchy_slope(d, c) * wf;
        let slope = |u: Vector3<f64>| u.z - he * u.x - hn * u.y;
        for a in 0..3 {
            j[(i, a)] = k * slope(dm[a] * pt.p);
        }
        // The distance weight scales as 1/scale.
        j[(i, 3)] = k * slope(smv) - cauchy_slope(d, c) * d;
        j[(i, 4)] = -k * he;
        j[(i, 5)] = -k * hn;
        j[(i, 6)] = k;
    }
    let n = pts.len();
    let mut xp = x.to_vec();
    for (a, step) in steps.iter().enumerate() {
        xp[a] = x[a] + step;
        let mut moved = Vec::with_capacity(rest.len());
        prior_rows(b, &xp, c, &b.posed(&xp), n, &mut moved);
        for (row, (p, r0)) in moved.iter().zip(&rest).enumerate() {
            j[(n + n_cams + row, a)] = (p - r0) / step;
        }
        xp[a] = x[a];
    }
    j
}

#[derive(Serialize, Clone)]
struct Candidate {
    yaw: f64,
    pitch: f64,
    roll: f64,
    scale: f64,
    east: f64,
    north: f64,
    up: f64,
    cost: f64,
}

impl Candidate {
    fn new(x: &[f64], cost: f64) -> Self {
        Self {
            yaw: x[0].rem_euclid(360.0),
            pitch: x[1],
            roll: x[2],
            scale: x[3].exp(),
            east: x[4],
            north: x[5],
            up: x[6],
            cost,
        }
    }
    fn x(&self) -> [f64; 7] {
        [
            self.yaw,
            self.pitch,
            self.roll,
            self.scale.ln(),
            self.east,
            self.north,
            self.up,
        ]
    }
}

#[derive(Serialize)]
struct LevelStat {
    sigma: f64,
    cauchy_c: f64,
    median_abs_residual: f64,
    within_10m: f64,
    within_30m: f64,
    /// LM iterations at this level, and whether LM stopped by converging rather than at
    /// its iteration cap.
    lm_iters: usize,
    lm_converged: bool,
}

#[derive(Serialize)]
struct Solution {
    start: Candidate,
    levels: Vec<LevelStat>,
    result: Candidate,
    first_frame: LonLatAlt,
    first_frame_height_above_ground: f64,
    offset_from_prior_m: f64,
    baseline_m: f64,
    speed_m_s: f64,
    /// The skyline term's fit (with --sky), whose pose `result` then holds.
    #[serde(skip_serializing_if = "Option::is_none")]
    sky: Option<crate::sfm_sky::SkyFit>,
}

fn stats(b: &Block, g: &Grid, x: &[f64], sigma: f64, c: f64, pts: &[Pt3]) -> LevelStat {
    let m = b.rotation(x);
    let mut d: Vec<f64> = pts
        .iter()
        .filter_map(|pt| {
            let q = b.place(x, &pt.p, &m);
            g.at(q.x, q.y).map(|h| (q.z - h).abs())
        })
        .collect();
    let n = pts.len() as f64;
    let w10 = d.iter().filter(|v| **v < 10.0).count() as f64 / n;
    let w30 = d.iter().filter(|v| **v < 30.0).count() as f64 / n;
    let mid = d.len() / 2;
    let med = if d.is_empty() {
        f64::NAN
    } else {
        *d.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1
    };
    LevelStat {
        sigma,
        cauchy_c: c,
        median_abs_residual: med,
        within_10m: w10,
        within_30m: w30,
        lm_iters: 0,
        lm_converged: false,
    }
}

fn subsample<T: Copy>(v: &[T], n: usize) -> Vec<T> {
    let k = (v.len() / n.max(1)).max(1);
    v.iter().step_by(k).copied().collect()
}

pub fn run(mut a: Args) -> Res<()> {
    let t0 = Instant::now();
    fs::create_dir_all(&a.out)?;
    let model = read_model(&a.model)?;
    let nf = model.frames.len();
    eprintln!("model: {nf} frames, {} points kept", model.points.len());
    let c0 = model.frames[0].centre;
    let chord = (model.frames[nf - 1].centre - c0).norm();
    let (vmin, vmax) = {
        let (lo, hi) = a.speed.split_once(',').ok_or("--speed MIN,MAX")?;
        (lo.parse::<f64>()?, hi.parse::<f64>()?)
    };
    // A fix `age` seconds old: the camera has since moved up to age · vmax from it.
    if a.gps_age > 0.0 {
        let drift = a.gps_age * vmax;
        a.gps_sigma = a.gps_sigma.hypot(drift);
        a.search_radius += drift;
        eprintln!(
            "gps fix {:.0} s old: σ {:.0} m, search radius {:.0} m",
            a.gps_age, a.gps_sigma, a.search_radius
        );
    }
    let (smin, smax) = (vmin * a.duration / chord, vmax * a.duration / chord);

    let path_centre = model
        .frames
        .iter()
        .map(|f| f.centre - c0)
        .sum::<Vector3<f64>>()
        / nf as f64;
    let median_dist = {
        let mut d: Vec<f64> = model
            .points
            .iter()
            .map(|p| (p - c0 - path_centre).norm())
            .collect();
        if d.is_empty() {
            return Err("no well-measured points in the model".into());
        }
        let mid = d.len() / 2;
        *d.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1
    };
    let block = Block {
        model: &model,
        ln_scale: (smin.ln(), smax.ln()),
        yaw: (a.heading - a.heading_range, a.heading + a.heading_range),
        path_centre,
        median_dist,
        pts: model
            .points
            .iter()
            .zip(&model.point_info)
            .map(|(p, i)| {
                Pt3::new(
                    p - c0,
                    i.origin - c0,
                    (std::f64::consts::SQRT_2 / i.sin_parallax.max(1e-12)).min(MAX_ALONG),
                    &path_centre,
                    median_dist,
                )
            })
            .collect(),
        cams: model.frames.iter().map(|f| f.centre - c0).collect(),
        gps: None,
        gravity: gravity_prior(&model, &a.gravity, a.gravity_sigma, a.gravity_weight)?,
        hold_pitch: a.hold_pitch,
    };
    if let Some(gp) = &block.gravity {
        let (p, r) = gp.frame0_tilt(&model.frames[0].r);
        eprintln!(
            "gravity: {} image(s), frame 0 pitch {p:.1}, roll {r:.1} (σ {:.1}°, gate {:.1}°)",
            gp.frames.len(),
            a.gravity_sigma,
            a.gravity_gate
        );
    }
    // Grid half-width: the search radius plus the block's reach at the largest scale.
    let reach = block.pts.iter().map(|p| p.p.norm()).fold(0f64, f64::max) * smax;
    let mut dists: Vec<f64> = block.pts.iter().map(|p| p.p.norm()).collect();
    dists.sort_by(f64::total_cmp);
    let p99 = dists[dists.len() * 99 / 100] * smax;
    // SFM_GRID_MAXHALF (FFT prototype): the cap on the grid half-width (default 25 km).
    let max_half = std::env::var("SFM_GRID_MAXHALF")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(25_000.0);
    let half = (a.search_radius + p99 * 1.2 + 1000.0).min(max_half);
    eprintln!(
        "scale {smin:.2}-{smax:.2} m/unit; point reach p99 {p99:.0} m, max {reach:.0} m; grid ±{half:.0} m"
    );

    let (lon, lat) = parse_lonlat(&a.prior)?;
    let frame = EnuFrame::new(LonLatAlt::new(lon, lat, 0.0));
    let mut block = block;
    if a.gps_weight > 0.0 {
        let track = match &a.prior_last {
            Some(s) => {
                let (lo, la) = parse_lonlat(s)?;
                let v = frame.geodetic_to_enu(LonLatAlt::new(lo, la, 0.0));
                let h = Vector3::new(v.x, v.y, 0.0);
                // A stale first fix bends the track by up to atan(drift / track length).
                let drift = a.gps_age * vmax;
                let sigma = a.track_sigma.to_radians().hypot(drift.atan2(h.norm()));
                (h.norm() >= 30.0).then(|| (h / h.norm(), sigma))
            }
            None => None,
        };
        eprintln!(
            "gps prior: weight {}, σ {} m, tail {}σ{}{}",
            a.gps_weight,
            a.gps_sigma,
            a.gps_tail,
            a.prior_alt.map_or(String::new(), |h| format!(
                ", alt {h:.0} ± {} m",
                a.alt_sigma
            )),
            track.map_or(String::new(), |(d, s)| format!(
                ", track {:.0}° ± {:.0}°",
                d.x.atan2(d.y).to_degrees().rem_euclid(360.0),
                s.to_degrees()
            ))
        );
        block.gps = Some(GpsPrior {
            weight: a.gps_weight,
            sigma: a.gps_sigma,
            alt: a.prior_alt.map(|h| (h, a.alt_sigma)),
            tail: a.gps_tail,
            track,
        });
    }
    let block = block;
    let terrain = a.terrain.load()?;
    // The grid levels of the last run in this process, reused when they cover this one
    // (sfm-sweep registers many candidates of one block around one prior).
    let key = format!(
        "{:?} {} {:?} {}",
        a.terrain.dem, a.terrain.dem_encoding, a.terrain.synthetic, a.prior
    );
    let cached = {
        let c = GRID_CACHE.lock().unwrap();
        c.as_ref()
            .filter(|(k, h, _)| *k == key && *h >= half)
            .map(|(_, h, l)| (*h, l.clone()))
    };
    let levels: Arc<Vec<(f64, Grid)>> = match cached {
        Some((h, l)) => {
            eprintln!("grids reused (±{h:.0} m)");
            l
        }
        None => {
            let t_sample = Instant::now();
            const STEP: f64 = 10.0;
            // The wide blurs have no detail at the base step: they run on the DEM sampled on
            // coarser nodes, k steps apart, at a zoom whose pixel is about as wide, less the
            // variance of a k-step box. The base and the finest level are computed a chunk at
            // a time as refinement reaches them.
            let coarse: Vec<(f64, Grid)> = [(300.0, 5), (100.0, 3)]
                .into_iter()
                .map(|(s, k)| {
                    let g = Grid::sample(&terrain, &frame, half, STEP * k as f64, a.threads);
                    let box_var = (k * k - 1) as f64 / 12.0 * STEP * STEP;
                    (s, g.blurred((s * s - box_var).sqrt()))
                })
                .collect();
            let sampled = t_sample.elapsed().as_secs_f64();
            let base = rayon::ThreadPoolBuilder::new()
                .num_threads(a.threads)
                .build()?
                .install(|| Grid::lazy_sample(&terrain, &frame, half, STEP));
            let mut levels = coarse;
            levels.push((30.0, base.lazily_blurred(30.0)));
            levels.push((0.0, base));
            let levels = Arc::new(levels);
            *GRID_CACHE.lock().unwrap() = Some((key, half, levels.clone()));
            eprintln!(
                "grids ready in {:.1} s (sample {sampled:.1} s, blur {:.1} s)",
                t0.elapsed().as_secs_f64(),
                t_sample.elapsed().as_secs_f64() - sampled
            );
            levels
        }
    };
    if a.map {
        write_map(&levels.last().unwrap().1, &a.out.join("map.png"))?;
    }

    if a.search == Search::None && a.seed.is_empty() {
        return Err("--search none needs at least one --seed".into());
    }
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let steps = [0.02, 0.02, 0.02, 1e-3, 1.0, 1.0, 1.0];
    // ---- grid search on the coarsest level, then a prescreen of its basins
    let (mut seeds, ranked, evaluated) = if a.search == Search::None {
        (Vec::new(), Vec::new(), 0)
    } else {
        // The 300 m level (on 50 m nodes) fits in cache.
        let coarse = &levels[0].1;
        // Only points the grid covers at every scale and offset: one point off the grid rejects
        // the whole start, and a block with a long depth tail could lose every start.
        let near: Vec<Vector3<f64>> = block
            .pts
            .iter()
            .map(|p| p.p)
            .filter(|p| p.norm() * smax <= 1.2 * p99)
            .collect();
        let few = subsample(&near, a.search_points);
        // Starts on a lattice ~250 m apart, a whole number of grid steps (`LatticeLookup`). Unless
        // --dense-search, only its even nodes (~500 m apart) are scored at first, then the other
        // nodes around each coarse pose with no better one within 300 m and 6°. The basins kept
        // are 600 m apart, so most nodes hold no pose worth having. Even nodes alone moved two
        // stills pairs to worse basins; filling only around the 600 m basins lost a 3074 video
        // solution 370 m from a better-scoring one (12 clips, 20 stills pairs).
        let nodes = (250.0 / coarse.step).round().max(1.0) as i64;
        let pos_step = nodes as f64 * coarse.step;
        let mut starts = Vec::new();
        let k = (a.search_radius / pos_step).ceil() as i64;
        for iy in -k..=k {
            for ix in -k..=k {
                let (e, n) = (ix as f64 * pos_step, iy as f64 * pos_step);
                if e.hypot(n) > a.search_radius {
                    continue;
                }
                if a.dense_search || (ix % 2 == 0 && iy % 2 == 0) {
                    starts.push((ix, iy));
                }
            }
        }
        let yaw_step = 5.0;
        let yaws: Vec<f64> = (0..)
            .map(|i| a.heading - a.heading_range + i as f64 * yaw_step)
            .take_while(|y| *y <= a.heading + a.heading_range + 1e-9)
            .collect();
        let (pitches, rolls): (Vec<f64>, Vec<f64>) = match a.search {
            Search::Lattice => (
                (0..9).map(|i| -2.0 - 5.0 * i as f64).collect(),
                vec![-8.0, 0.0, 8.0],
            ),
            Search::Tilt => (vec![-7.0, -17.0, -27.0, -37.0], vec![0.0]),
            Search::None => unreachable!(),
        };
        // Measured gravity fixes the tilt: one start, which the tilt fit adjusts.
        let (pitches, rolls) = match &block.gravity {
            Some(gp) => {
                let (p, r) = gp.frame0_tilt(&model.frames[0].r);
                (vec![p], vec![r])
            }
            None => (pitches, rolls),
        };
        // SFM_FFT_NOGRID (prototype): with SFM_FFT_USE the FFT replaces the grid search, so the
        // grid scores only the centre node.
        if std::env::var("SFM_FFT_NOGRID").is_ok() && pitches.len() == 1 && rolls.len() == 1 {
            starts.retain(|&(ix, iy)| ix == 0 && iy == 0);
        }
        let scales: Vec<f64> = (0..4)
            .map(|i| smin.ln() + (smax / smin).ln() * i as f64 / 3.0)
            .collect();
        let tau = 150.0;
        // Rotation and scale outermost: the rotated points and their weights are shared by every
        // horizontal offset.
        let mut orients = Vec::new();
        for &yaw in &yaws {
            for &pitch in &pitches {
                for &roll in &rolls {
                    for &ls in &scales {
                        orients.push([yaw, pitch, roll, ls]);
                    }
                }
            }
        }
        let inv_dist: Vec<f64> = few
            .iter()
            .map(|p| block.median_dist / (p - block.path_centre).norm().max(1e-9))
            .collect();
        let mid_ls = 0.5 * (block.ln_scale.0 + block.ln_scale.1);
        let in_radius = |i: i64, j: i64| {
            let (e, n) = (i as f64 * pos_step, j as f64 * pos_step);
            e.hypot(n) <= a.search_radius
        };
        // Scores orientation `oi` at each start; the poses kept, each with its start.
        let score = |oi: usize, starts: &[(i64, i64)]| -> Vec<(Candidate, usize, i64, i64)> {
            let [yaw, pitch, roll, ls] = orients[oi];
            let x0 = [yaw, pitch, roll, ls, 0.0, 0.0, 0.0];
            let m = block.rotation(&x0);
            let pts: Vec<Vector3<f64>> = few.iter().map(|p| block.place(&x0, p, &m)).collect();
            let cams: Vec<Vector3<f64>> =
                block.cams.iter().map(|p| block.place(&x0, p, &m)).collect();
            let w: Vec<f64> = inv_dist.iter().map(|d| d * (mid_ls - ls).exp()).collect();
            let xy: Vec<[f64; 2]> = pts.iter().map(|q| [q.x, q.y]).collect();
            let tilt = a.search == Search::Tilt;
            let basis = TiltBasis::new(&xy, &w);
            let pts_at = LatticeLookup::new(coarse, nodes, xy.iter().copied());
            let cams_at = LatticeLookup::new(coarse, nodes, cams.iter().map(|q| [q.x, q.y]));
            let mut d = Vec::with_capacity(pts.len());
            let mut sel = Vec::with_capacity(pts.len());
            let mut out = Vec::new();
            for &(i, j) in starts {
                // One point off the grid rejects the start.
                if !pts_at.covers(i, j) {
                    continue;
                }
                let (e, n) = (i as f64 * pos_step, j as f64 * pos_step);
                d.clear();
                d.extend(
                    pts.iter()
                        .enumerate()
                        .map(|(p, q)| q.z - pts_at.at(p, i, j)),
                );
                sel.clear();
                sel.extend_from_slice(&d);
                let mid = sel.len() / 2;
                let med = *sel.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1;
                if tilt {
                    let p = fit_tilt(&d, &basis, med, tau);
                    let fit = |x: f64, y: f64| p[0] + p[1] * y + p[2] * x;
                    let mut cost = d
                        .iter()
                        .zip(&xy)
                        .zip(&w)
                        .map(|((r, &[x, y]), w)| ((r - fit(x, y)) * w).abs().min(tau))
                        .sum::<f64>()
                        / d.len() as f64;
                    for (c, q) in cams.iter().enumerate() {
                        if let Some(h) = cams_at.at_checked(c, i, j) {
                            if q.z - fit(q.x, q.y) - h < CLEARANCE {
                                cost += tau;
                            }
                        }
                    }
                    // The tilt lowers a point at (x, y) by p1·y + p2·x: a rotation by
                    // (-p1, p2, 0) about the first camera.
                    let rot = UnitQuaternion::from_scaled_axis(Vector3::new(-p[1], p[2], 0.0));
                    let o = Orientation::from_enu_from_cam(
                        &(rot.to_rotation_matrix().into_inner()
                            * Orientation::new(yaw, pitch, roll).enu_from_cam()),
                    );
                    let x = [o.yaw, o.pitch, o.roll, ls, e, n, -p[0]];
                    if let Some(gp) = &block.gravity {
                        if gp.worst_deg(&block.rotation(&x)) > a.gravity_gate {
                            continue;
                        }
                    }
                    out.push((Candidate::new(&x, cost), oi, i, j));
                    continue;
                }
                let mut cost = d
                    .iter()
                    .zip(&w)
                    .map(|(r, w)| ((r - med) * w).abs().min(tau))
                    .sum::<f64>()
                    / d.len() as f64;
                // Underground cameras are not a solution.
                for (c, q) in cams.iter().enumerate() {
                    if let Some(h) = cams_at.at_checked(c, i, j) {
                        if q.z - med - h < CLEARANCE {
                            cost += tau;
                        }
                    }
                }
                out.push((
                    Candidate::new(&[yaw, pitch, roll, ls, e, n, -med], cost),
                    oi,
                    i,
                    j,
                ));
            }
            out
        };
        let mut found: Vec<(Candidate, usize, i64, i64)> = pool.install(|| {
            (0..orients.len())
                .into_par_iter()
                .flat_map_iter(|o| score(o, &starts))
                .collect()
        });
        found.sort_by(|p, q| p.0.cost.total_cmp(&q.0.cost));
        if !a.dense_search {
            // The odd nodes next to each distinct coarse pose, per orientation.
            let cands: Vec<Candidate> = found.iter().map(|f| f.0.clone()).collect();
            let mut fill: Vec<Vec<(i64, i64)>> = vec![Vec::new(); orients.len()];
            for k in distinct_idx(&cands, 300.0, 6.0, 4 * a.prescreen) {
                let (_, o, i, j) = found[k];
                for dj in -1..=1 {
                    for di in -1..=1 {
                        let (ii, jj) = (i + di, j + dj);
                        if (ii % 2 != 0 || jj % 2 != 0) && in_radius(ii, jj) {
                            fill[o].push((ii, jj));
                        }
                    }
                }
            }
            for f in &mut fill {
                f.sort_unstable();
                f.dedup();
            }
            let more: Vec<(Candidate, usize, i64, i64)> = pool.install(|| {
                fill.par_iter()
                    .enumerate()
                    .filter(|(_, f)| !f.is_empty())
                    .flat_map_iter(|(o, f)| score(o, f))
                    .collect()
            });
            found.extend(more);
            found.sort_by(|p, q| p.0.cost.total_cmp(&q.0.cost));
        }
        let evaluated = found.len();
        let found: Vec<Candidate> = found.into_iter().map(|f| f.0).collect();
        #[allow(unused_mut)]
        let mut basins = distinct(found, 600.0, 12.0, a.prescreen);
        if basins.is_empty() {
            return Err("grid search: no pose kept the points on the DEM grid".into());
        }
        eprintln!(
            "search: {evaluated} poses in {:.1} s; {} basins, best cost {:.1} m",
            t0.elapsed().as_secs_f64(),
            basins.len(),
            basins[0].cost
        );
        if std::env::var("SFM_FFT").is_ok() && pitches.len() == 1 && rolls.len() == 1 {
            let mut t = String::from("rank\tcost\tyaw\tscale\teast\tnorth\tup\n");
            for (i, c) in basins.iter().enumerate() {
                t += &format!(
                    "{i}\t{:.3}\t{:.2}\t{:.4}\t{:.0}\t{:.0}\t{:.1}\n",
                    c.cost, c.yaw, c.scale, c.east, c.north, c.up
                );
            }
            fs::write(a.out.join("grid.tsv"), t)?;
            let fb = fft_proto::run(
                &block,
                &near,
                coarse,
                pos_step,
                a.search_radius,
                pitches[0],
                rolls[0],
                (smin.ln(), smax.ln()),
                &a.out,
                &pool,
            )?;
            if std::env::var("SFM_FFT_ONLY").is_ok() {
                return Ok(());
            }
            // SFM_FFT_USE: prescreen the FFT basins instead of the grid's.
            if std::env::var("SFM_FFT_USE").is_ok() && !fb.is_empty() {
                basins = fb.into_iter().take(a.prescreen).collect();
            }
        }

        // ---- prescreen: a short LM on the 100 m level with few points.
        // The grid score on the 300 m blur alone ranks the true basin of a real block
        // behind dozens of false ones; a few LM steps separate them. An LM pass on the
        // 300 m level first cost half the prescreen and moved the final poses only along
        // their near-flat valleys (12 video clips, 20 stills pairs: none worse vs video).
        let quick_pts = subsample(&block.pts, 250);
        let quick_opts = LmOptions {
            max_iters: 15,
            rel_tol: 1e-5,
            forward: true,
            jacobian: false,
            ..LmOptions::default()
        };
        let (sigma, g) = &levels[1];
        let c = sigma / 2.0;
        // Two stages: every basin gets a few LM iterations, and only the best quarter of them
        // (at least --seeds) the rest. The basins that end as the solution rank deep in the
        // grid score (#515 of 952 for one stills pair) but not after 5 iterations: on 12 video
        // clips and 20 stills pairs it kept every basin and halved the prescreen.
        const FIRST_ITERS: usize = 5;
        const KEEP: f64 = 0.25;
        let lm = |x: &[f64], phi: &[f64], iters: usize| {
            let opts = LmOptions {
                max_iters: iters,
                ..quick_opts.clone()
            };
            minimize_analytic(
                |v: &DVector<f64>| residuals(&block, g, v.as_slice(), c, &quick_pts, phi),
                |v: &DVector<f64>| {
                    residuals_jacobian(&block, g, v.as_slice(), c, &quick_pts, phi, &steps)
                },
                DVector::from_column_slice(x),
                &opts,
            )
        };
        // SFM_PS_SCHED="i1:f1,i2:f2,...": staged prescreen (successive halving). Round k runs
        // i_k LM iterations on the best fraction f_k of all basins (by the cost so far; at
        // least --seeds). Default "5:1,10:0.25" = the two stages below.
        let sched: Vec<(usize, f64)> = std::env::var("SFM_PS_SCHED")
            .ok()
            .map(|v| {
                v.split(',')
                    .map(|r| {
                        let (i, f) = r.split_once(':').expect("SFM_PS_SCHED i:f");
                        (i.parse().unwrap(), f.parse().unwrap())
                    })
                    .collect()
            })
            .unwrap_or_else(|| {
                vec![
                    (FIRST_ITERS, 1.0),
                    (quick_opts.max_iters - FIRST_ITERS, KEEP),
                ]
            });
        // (pose, cost, converged, phi, search rank, position after each round)
        let mut runs: Vec<(Vec<f64>, f64, bool, Vec<f64>, usize, Vec<usize>)> =
            pool.install(|| {
                basins
                    .par_iter()
                    .enumerate()
                    .map(|(rank, seed)| {
                        let x = seed.x();
                        let phi = block.inflation(g, &x, &quick_pts);
                        (x.to_vec(), f64::INFINITY, false, phi, rank, Vec::new())
                    })
                    .collect()
            });
        // The basins left out of a round end behind every kept one: LM only lowers a cost.
        let tps = std::time::Instant::now();
        let mut ps_log = String::new();
        for (round, &(iters, frac)) in sched.iter().enumerate() {
            let keep = ((runs.len() as f64 * frac).ceil() as usize)
                .max(a.seeds)
                .min(runs.len());
            pool.install(|| {
                runs[..keep].par_iter_mut().filter(|r| !r.2).for_each(|r| {
                    let out = lm(&r.0, &r.3, iters);
                    r.0 = out.x.as_slice().to_vec();
                    r.1 = out.cost;
                    r.2 = out.converged;
                });
            });
            runs.sort_by(|p, q| p.1.total_cmp(&q.1));
            for (pos, r) in runs.iter_mut().enumerate() {
                r.5.push(pos);
            }
            ps_log += &format!(
                " r{round} {keep}x{iters} {:.1}s;",
                tps.elapsed().as_secs_f64()
            );
        }
        eprintln!("prescreen rounds:{ps_log}");
        let screened: Vec<(Candidate, usize, Vec<usize>)> = runs
            .into_iter()
            .map(|(x, cost, _, _, rank, hist)| {
                (
                    Candidate::new(&x, cost / quick_pts.len() as f64),
                    rank,
                    hist,
                )
            })
            .collect();
        let mut screened = screened;
        screened.sort_by(|p, q| p.0.cost.total_cmp(&q.0.cost));
        let ranked = screened.clone();
        let screened: Vec<Candidate> = screened.into_iter().map(|s| s.0).collect();

        let seeds = distinct(screened, 300.0, 6.0, a.seeds);
        eprintln!(
            "prescreen: {} seeds in {:.1} s; best cost {:.1}",
            seeds.len(),
            t0.elapsed().as_secs_f64(),
            seeds[0].cost
        );
        (seeds, ranked, evaluated)
    };

    // ---- coarse-to-fine LM from each seed
    let fit_pts = subsample(&block.pts, 4000);

    // Each point's pixel in the first frame, distance and height above the DEM at pose x.
    let point_misfits = |x: &[f64; 7]| -> String {
        let g = &levels.last().unwrap().1;
        let m = block.rotation(x);
        let cam = &model.camera;
        let mut csv = String::from("u,v,dist_m,resid_m\n");
        for pt in &block.pts {
            let p = &pt.p;
            let c = model.frames[0].r * p;
            if c.z <= 0.0 {
                continue;
            }
            let q = block.place(x, p, &m);
            if let Some(h) = g.at(q.x, q.y) {
                let (u, v) = (cam.f * c.x / c.z + cam.cx, cam.f * c.y / c.z + cam.cy);
                csv += &format!(
                    "{u:.1},{v:.1},{:.1},{:.2}\n",
                    p.norm() * x[3].exp(),
                    q.z - h
                );
            }
        }
        csv
    };

    // Poses given with --seed: scored as given on the finest level, then refined like the rest.
    let mut given = Vec::new();
    for s in &a.seed {
        let v = s
            .split(',')
            .map(|t| t.trim().parse::<f64>())
            .collect::<Result<Vec<_>, _>>()
            .map_err(|e| format!("--seed {s}: {e}"))?;
        let [yaw, pitch, roll, scale, e, n, u] = v[..] else {
            return Err(format!("--seed {s}: expected YAW,PITCH,ROLL,SCALE,E,N,U").into());
        };
        let x = [yaw, pitch, roll, scale.ln(), e, n, u];
        let (sigma, g) = levels.last().unwrap();
        let c = (sigma / 2.0).max(8.0);
        let phi = block.inflation(g, &x, &fit_pts);
        let cost =
            0.5 * residuals(&block, g, &x, c, &fit_pts, &phi).norm_squared() / fit_pts.len() as f64;
        let l = stats(&block, g, &x, *sigma, c, &fit_pts);
        eprintln!(
            "seed {} as given: cost {cost:.3}  med|r| {:.1} m  <10m {:.0}%  <30m {:.0}%  {:.0} m/s",
            given.len(),
            l.median_abs_residual,
            100.0 * l.within_10m,
            100.0 * l.within_30m,
            chord * scale / a.duration
        );
        let cand = Candidate::new(&x, cost);
        given.push(cand.clone());
        seeds.push(cand);
    }
    let opts = LmOptions {
        max_iters: 40,
        rel_tol: 1e-7,
        jacobian: false,
        ..LmOptions::default()
    };
    // The coarser levels only carry a seed near the finest level's minimum, so a few loose
    // steps do there: the 12 video clips' final poses moved <= 18 m and the stills pairs'
    // <= 14 m (none to another basin) for ~12% less refine time.
    let mid_opts = LmOptions {
        max_iters: 6,
        rel_tol: 1e-3,
        ..opts
    };
    let solutions: Vec<Solution> = pool.install(|| {
        seeds
            .par_iter()
            .map(|seed| {
                // LM down the given DEM levels from the seed: (pose, final cost, per-level stats).
                let path = |lvls: &[(f64, Grid)]| {
                    let mut x = seed.x();
                    let mut lv = Vec::new();
                    let mut cost = 0.0;
                    for (li, (sigma, g)) in lvls.iter().enumerate() {
                        let opts = if li + 1 < lvls.len() {
                            &mid_opts
                        } else {
                            &opts
                        };
                        let c = (sigma / 2.0).max(8.0);
                        let phi = block.inflation(g, &x, &fit_pts);
                        let out = minimize_analytic(
                            |v: &DVector<f64>| {
                                residuals(&block, g, v.as_slice(), c, &fit_pts, &phi)
                            },
                            |v: &DVector<f64>| {
                                residuals_jacobian(
                                    &block,
                                    g,
                                    v.as_slice(),
                                    c,
                                    &fit_pts,
                                    &phi,
                                    &steps,
                                )
                            },
                            DVector::from_column_slice(&x),
                            opts,
                        );
                        x.copy_from_slice(out.x.as_slice());
                        cost = out.cost / fit_pts.len() as f64;
                        let mut st = stats(&block, g, &x, *sigma, c, &fit_pts);
                        (st.lm_iters, st.lm_converged) = (out.iterations, out.converged);
                        lv.push(st);
                    }
                    (x, cost, lv)
                };
                // Coarse to fine, and the finest level alone: blurred levels can drag a seed
                // that already sits in a narrow true basin into a broad wrong one (IMG_3098).
                let coarse = path(&levels);
                let fine = path(&levels[levels.len() - 1..]);
                let (x, cost, lv) = if fine.1 < coarse.1 { fine } else { coarse };
                let g = &levels.last().unwrap().1;
                let p0 = frame.enu_to_geodetic(&Vector3::new(x[4], x[5], x[6]));
                let ground = g.at(x[4], x[5]).unwrap_or(f64::NAN);
                let baseline = chord * x[3].exp();
                Solution {
                    start: seed.clone(),
                    levels: lv,
                    result: Candidate::new(&x, cost),
                    first_frame: p0,
                    first_frame_height_above_ground: x[6] - ground,
                    offset_from_prior_m: x[4].hypot(x[5]),
                    baseline_m: baseline,
                    speed_m_s: baseline / a.duration,
                    sky: None,
                }
            })
            .collect()
    });
    let mut solutions = solutions;
    solutions.sort_by(|p, q| p.result.cost.total_cmp(&q.result.cost));

    // ---- optional skyline term on the best few solutions
    if !a.sky.is_empty() {
        let main_cam = model.camera;
        let obs = crate::sfm_sky::load_obs(&a.sky, |n| {
            model.image(n).map(|f| (f, f.camera == main_cam))
        })?;
        if obs.is_empty() {
            eprintln!("sky: no skyline points; the term is off");
        } else {
            let (sigma, g) = levels.last().unwrap();
            let sky = crate::sfm_sky::Sky {
                block: &block,
                obs: &obs,
                opts: crate::sfm_sky::SkyOpts {
                    weight: a.sky_weight,
                    sigma_px: a.sky_sigma,
                    band_px: a.sky_band,
                    alpha: a.sky_alpha,
                    focal: (!a.sky_fix_focal)
                        .then(|| (a.focal_prior.unwrap_or(main_cam.f), a.focal_sigma)),
                },
                terrain: &terrain,
                enu: &frame,
                grid: g,
                c: (sigma / 2.0).max(8.0),
                pts: &fit_pts,
            };
            let k = a.sky_solutions.clamp(1, solutions.len());
            let ts = Instant::now();
            // Seeds often converge to the same pose: refine it once.
            let mut todo: Vec<usize> = Vec::new();
            for i in 0..k {
                let p = &solutions[i].result;
                if !todo.iter().any(|&j| {
                    let d = &solutions[j].result;
                    (d.east - p.east).hypot(d.north - p.north) < 50.0
                        && ((d.yaw - p.yaw + 180.0).rem_euclid(360.0) - 180.0).abs() < 0.5
                }) {
                    todo.push(i);
                }
            }
            // The refinements are independent: run them in parallel, then report in order.
            let fits: Vec<crate::sfm_sky::SkyFit> = pool.install(|| {
                todo.par_iter()
                    .map(|&i| sky.refine(&solutions[i].result.x()))
                    .collect()
            });
            for (&i, fit) in todo.iter().zip(fits) {
                let s = &mut solutions[i];
                let before = s.result.clone();
                for line in &fit.log {
                    eprintln!("{line}");
                }
                let summary = fit
                    .frames
                    .iter()
                    .map(|f| {
                        format!(
                            "{} {}/{} med {:.1} px σ {:.1} τ {:.1}{}",
                            f.name,
                            f.kept,
                            f.points,
                            f.median_abs_px.unwrap_or(f64::NAN),
                            f.sigma_px,
                            f.tau,
                            if f.used { "" } else { " DROPPED" }
                        )
                    })
                    .collect::<Vec<_>>()
                    .join(", ");
                if !fit.fits {
                    eprintln!(
                            "sky: no skyline fits the solution at yaw {:.1} [{summary}]; it ranks after those that fit",
                            before.yaw
                        );
                    // Its cost is on the skyline fit's scale, with the capped skyline cost,
                    // so that callers comparing costs across registrations (sfm-sweep)
                    // don't prefer it.
                    s.result.cost = fit.dem_cost + fit.sky_cost + fit.focal_cost;
                    s.sky = Some(fit);
                    continue;
                }
                let x = fit.x;
                s.result = Candidate::new(&x, fit.dem_cost + fit.sky_cost + fit.focal_cost);
                s.first_frame = frame.enu_to_geodetic(&Vector3::new(x[4], x[5], x[6]));
                s.first_frame_height_above_ground = x[6] - g.at(x[4], x[5]).unwrap_or(f64::NAN);
                s.offset_from_prior_m = x[4].hypot(x[5]);
                s.baseline_m = chord * x[3].exp();
                s.speed_m_s = s.baseline_m / a.duration;
                let r = &s.result;
                eprintln!(
                        "sky: yaw {:.1}->{:.1} pitch {:.1}->{:.1} roll {:.1}->{:.1} up {:.0}->{:.0}  focal {:.1} px  cost dem {:.3} + sky {:.3} + focal {:.3}  [{summary}]",
                        before.yaw, r.yaw, before.pitch, r.pitch, before.roll, r.roll, before.up, r.up,
                        fit.focal_px, fit.dem_cost, fit.sky_cost, fit.focal_cost,
                    );
                s.sky = Some(fit);
            }
            // Compare the fits under one noise model (`sfm_sky::Raw`).
            if let Some(r) = crate::sfm_sky::Noise::reference(
                solutions[..k].iter().filter_map(|s| s.sky.as_ref()),
            ) {
                for s in solutions[..k].iter_mut() {
                    if let Some(fit) = &s.sky {
                        let own = s.result.cost;
                        s.result.cost = fit.raw.score(&r);
                        eprintln!(
                            "sky: solution at yaw {:.1}: cost {own:.3} under its own noise, {:.3} under the reference (points σ {:.1} m τ {:.0}; frames {})",
                            s.result.yaw,
                            s.result.cost,
                            r.point.0,
                            r.point.1,
                            r.frames.iter().map(|f| f.map_or("unused".into(), |(s, t)| format!("σ {s:.1} τ {t:.1}"))).collect::<Vec<_>>().join(", ")
                        );
                    }
                }
            }
            // The block's shape and the DEM are the strong prior; the skyline adjusts their best
            // solution. When no detected skyline has the predicted shape at that solution, the
            // detection is taken to be failing (a nearer ridge, cloud, haze) and must not pick
            // a worse DEM fit that a borderline line happens to pass at (IMG_3074: LR 16.5 vs
            // critical 19.0 at the best, 19.9 vs 19.9 at a basin with 3x its point σ, 300 m
            // away). The solutions then keep their DEM order.
            if solutions[0].sky.as_ref().is_some_and(|f| !f.fits) {
                eprintln!(
                    "sky: no skyline fits the best DEM solution (yaw {:.1}); the skyline is ignored and the DEM order kept",
                    solutions[0].result.yaw
                );
            } else {
                // Fits first, then solutions whose skyline did not fit, then unrefined ones.
                let rank = |s: &Solution| match &s.sky {
                    Some(f) if f.fits => 0,
                    Some(_) => 1,
                    None => 2,
                };
                solutions[..k].sort_by(|p, q| {
                    rank(p)
                        .cmp(&rank(q))
                        .then(p.result.cost.total_cmp(&q.result.cost))
                });
            }
            if let Some(fit) = &solutions[0].sky {
                for (name, csv) in &fit.csv {
                    let stem = name.rsplit_once('.').map_or(name.as_str(), |s| s.0);
                    fs::write(a.out.join(format!("sky-{stem}.csv")), csv)?;
                }
            }
            eprintln!("sky: {k} solutions in {:.1} s", ts.elapsed().as_secs_f64());
        }
    }
    let best = &solutions[0];
    {
        // Search ranks of the basins whose prescreen ended near the chosen solution.
        let r = &best.result;
        let near_runs: Vec<&(Candidate, usize, Vec<usize>)> = ranked
            .iter()
            .filter(|(c, _, _)| {
                (c.east - r.east).hypot(c.north - r.north) < 300.0
                    && ((c.yaw - r.yaw + 180.0).rem_euclid(360.0) - 180.0).abs() < 3.0
            })
            .collect();
        let mut near: Vec<usize> = near_runs.iter().map(|(_, k, _)| *k).collect();
        near.sort_unstable();
        // Best position among them after each prescreen round (what a round's keep must reach).
        let rounds = near_runs.first().map_or(0, |n| n.2.len());
        let best_pos: Vec<usize> = (0..rounds)
            .map(|k| near_runs.iter().map(|n| n.2[k]).min().unwrap())
            .collect();
        eprintln!(
            "basins converging to the solution: {} (search ranks {:?}; best position after each prescreen round {:?} of {})",
            near.len(),
            &near[..near.len().min(8)],
            best_pos,
            ranked.len()
        );
    }
    eprintln!(
        "refined {} seeds in {:.1} s",
        solutions.len(),
        t0.elapsed().as_secs_f64()
    );
    for s in solutions.iter().take(6) {
        let r = &s.result;
        let l = s.levels.last().unwrap();
        eprintln!(
            "  cost {:.3}  yaw {:.1} pitch {:.1} roll {:.1}  E {:.0} N {:.0} up {:.0}  {:.0} m/s  AGL {:.0}  med|r| {:.1} m  <10m {:.0}%  <30m {:.0}%",
            r.cost, r.yaw, r.pitch, r.roll, r.east, r.north, r.up, s.speed_m_s,
            s.first_frame_height_above_ground, l.median_abs_residual, 100.0 * l.within_10m, 100.0 * l.within_30m
        );
    }

    // ---- camera JSONs for the chosen frames
    let x = best.result.x();
    let m = block.rotation(&x);
    let names: Vec<String> = if a.frames.is_empty() {
        [
            &model.frames[0],
            &model.frames[nf / 2],
            &model.frames[nf - 1],
        ]
        .into_iter()
        .chain(&model.extras)
        .map(|f| f.name.clone())
        .collect()
    } else {
        a.frames.clone()
    };
    for name in &names {
        let f = model
            .image(name)
            .ok_or_else(|| format!("no image {name}"))?;
        let pos = block.place(&x, &(f.centre - model.frames[0].centre), &m);
        let enu_from_cam = m * f.r.transpose();
        let cam = &f.camera;
        let params = CameraParams {
            position: frame.enu_to_geodetic(&pos),
            orientation: Orientation::from_enu_from_cam(&enu_from_cam),
            intrinsics: Intrinsics {
                distortion: Distortion {
                    k1: cam.k1,
                    ..Distortion::default()
                },
                ..{
                    // The skyline term may have moved the main camera's focal.
                    let f = match &best.sky {
                        Some(s) if s.fits && *cam == model.camera => s.focal_px,
                        _ => cam.f,
                    };
                    Intrinsics::pinhole(f, f, cam.cx, cam.cy)
                }
            },
            width: cam.width,
            height: cam.height,
            refraction_k: geo_util::DEFAULT_REFRACTION_K,
        };
        let stem = name.rsplit_once('.').map_or(name.as_str(), |s| s.0);
        write_json(&a.out.join(format!("camera-{stem}.json")), &params)?;
    }

    // Per-point misfits of the best fit (and of each --seed as given).
    fs::write(a.out.join("points.csv"), point_misfits(&x))?;
    for (k, s) in given.iter().enumerate() {
        fs::write(
            a.out.join(format!("points-seed{k}.csv")),
            point_misfits(&s.x()),
        )?;
    }

    #[derive(Serialize)]
    struct Report<'a> {
        prior: LonLatAlt,
        prior_heading: f64,
        frames: usize,
        points: usize,
        chord_units: f64,
        search_poses: usize,
        solutions: &'a [Solution],
    }
    write_json(
        &a.out.join("register.json"),
        &Report {
            prior: LonLatAlt::new(lon, lat, a.prior_alt.unwrap_or(f64::NAN)),
            prior_heading: a.heading,
            frames: nf,
            points: model.points.len(),
            chord_units: chord,
            search_poses: evaluated,
            solutions: &solutions,
        },
    )?;
    eprintln!("done in {:.1} s", t0.elapsed().as_secs_f64());
    Ok(())
}

/// Shaded relief of the grid, north up: flat water-like cells blue, a line every km, the prior red.
fn write_map(g: &Grid, path: &Path) -> Res<()> {
    let n = g.n;
    let mut img = image::RgbImage::new(n as u32 - 2, n as u32 - 2);
    let gz = g.z.region(n, 0..n, 0..n);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gravity_prior_recovers_the_tilt() {
        let o = Orientation::new(30.0, -15.0, 3.0);
        let down = o.enu_from_cam().transpose() * Vector3::new(0.0, 0.0, -1.0);
        // The image is frame 1, turned 10° about its optical axis from frame 0.
        let r1 = UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 0.0, 10f64.to_radians()))
            .to_rotation_matrix()
            .into_inner();
        let g1 = r1 * down;
        let a = if g1.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let e1 = g1.cross(&a).normalize();
        let gp = GravityPrior {
            weight: 1.0,
            sigma: 0.05,
            frames: vec![(r1, [g1, e1, g1.cross(&e1)])],
        };
        let (p, r) = gp.frame0_tilt(&Matrix3::identity());
        assert!((p + 15.0).abs() < 1e-9 && (r - 3.0).abs() < 1e-9, "{p} {r}");
        // Any heading fits; another tilt does not.
        assert!(gp.worst_deg(&Orientation::new(200.0, -15.0, 3.0).enu_from_cam()) < 1e-9);
        let off = gp.worst_deg(&Orientation::new(30.0, -20.0, 3.0).enu_from_cam());
        assert!((off - 5.0).abs() < 1e-3, "{off}");
    }

    #[test]
    fn lazy_blur_matches_the_whole_blur() {
        // Three chunks per side, the last only 4 nodes wide; rough, positive heights.
        let (step, n) = (10.0, 2 * CHUNK + 4);
        let half = (n - 1) as f64 * step / 2.0;
        let z = (0..n * n)
            .map(|k| ((k as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 54) as f32 + 0.37)
            .collect();
        let base = Grid::new(half, step, n, z);
        let (full, lazy) = (base.blurred(30.0), base.lazily_blurred(30.0));
        let mut worst: f64 = 0.0;
        for iy in 0..n - 1 {
            for ix in 0..n - 1 {
                // Each node, and the far corner of its cell, through the chunk holding the cell.
                let (e, nn) = (ix as f64 * step - half, iy as f64 * step - half);
                for (de, dn) in [(0.0, 0.0), (0.999, 0.999)] {
                    let (e, nn) = (e + de * step, nn + dn * step);
                    worst = worst.max((full.at(e, nn).unwrap() - lazy.at(e, nn).unwrap()).abs());
                }
            }
        }
        assert!(worst < 1e-3, "{worst}");
        // Whole, across the chunks' shared rows and columns, and a lazy grid's blur.
        let all = lazy.z.region(n, 0..n, 0..n);
        let twice = (lazy.lazily_blurred(30.0), full.blurred(30.0));
        for (k, (a, b)) in all.iter().zip(full.dense()).enumerate() {
            assert!((a - b).abs() < 1e-3, "{k} {a} {b}");
        }
        let (a, b) = (twice.0.z.region(n, 3..n - 1, 1..n), &twice.1.dense()[n..]);
        for (y, row) in a.chunks(n - 4).enumerate() {
            for (x, v) in row.iter().enumerate() {
                assert!((v - b[y * n + x + 3]).abs() < 1e-3, "{x} {y}");
            }
        }
    }

    #[test]
    fn lattice_lookup_matches_the_grid() {
        let (half, step) = (2000.0, 50.0);
        let n = (2.0 * half / step) as usize + 1;
        let z = (0..n * n).map(|k| ((k * 7919) % 1000) as f32).collect();
        let g = Grid::new(half, step, n, z);
        let pts = [
            [-1234.5, 377.25],
            [10.0, -20.0],
            [999.9, 1500.1],
            [-1890.0, -1.0],
        ];
        let look = LatticeLookup::new(&g, 5, pts);
        for i in -8..=8 {
            for j in -8..=8 {
                let (de, dn) = (250.0 * i as f64, 250.0 * j as f64);
                let want: Vec<Option<f64>> =
                    pts.iter().map(|p| g.at(p[0] + de, p[1] + dn)).collect();
                assert_eq!(
                    look.covers(i, j),
                    want.iter().all(Option::is_some),
                    "{i} {j}"
                );
                for (p, w) in want.iter().enumerate() {
                    let got = look.at_checked(p, i, j);
                    assert_eq!(got.is_some(), w.is_some(), "{i} {j} {p}");
                    if let (Some(a), Some(b)) = (got, w) {
                        assert!((a - b).abs() < 1e-9, "{i} {j} {p}: {a} {b}");
                    }
                }
            }
        }
    }

    #[test]
    fn residuals_jacobian_matches_central_differences() {
        // Smooth hills on a 10 m grid.
        let (half, step) = (5000.0, 10.0);
        let n = (2.0 * half / step) as usize + 1;
        let hill = |e: f64, nn: f64| 300.0 + 120.0 * (e / 700.0).sin() * (nn / 500.0).cos();
        let z = (0..n * n)
            .map(|k| hill(-half + (k % n) as f64 * step, -half + (k / n) as f64 * step) as f32)
            .collect();
        let g = Grid::new(half, step, n, z);
        let camera = ColmapCamera {
            width: 100,
            height: 100,
            f: 100.0,
            cx: 50.0,
            cy: 50.0,
            k1: 0.0,
        };
        let r0 = UnitQuaternion::from_euler_angles(0.3, -0.2, 0.1)
            .to_rotation_matrix()
            .into_inner();
        let model = Model {
            camera: camera.clone(),
            frames: vec![Frame {
                name: "f".into(),
                camera,
                r: r0,
                centre: Vector3::zeros(),
            }],
            extras: Vec::new(),
            points: Vec::new(),
            point_info: Vec::new(),
        };
        let x = [40.0, -20.0, 5.0, 0.3, 120.0, -80.0, 900.0];
        let mut b = Block {
            model: &model,
            ln_scale: (-1.0, 1.0),
            yaw: (-180.0, 180.0),
            path_centre: Vector3::zeros(),
            median_dist: 1500.0,
            pts: Vec::new(),
            cams: vec![Vector3::zeros(), Vector3::new(30.0, 0.0, 0.0)],
            gps: None,
            gravity: None,
            hold_pitch: None,
        };
        // Ground points a few metres off the hills, expressed in the model frame at pose x.
        let pose = b.posed(&x);
        b.pts = (0..60)
            .map(|i| {
                // Off the grid lines, where the slope jumps between cells.
                let (e, nn) = (-2496.7 + 83.0 * i as f64, 1903.4 - 61.0 * i as f64);
                let q = Vector3::new(e, nn, hill(e, nn) + (i as f64 * 1.7).sin() * 25.0);
                let p = pose.m.transpose() * (q - pose.shift) / pose.scale;
                Pt3::new(p, Vector3::zeros(), 1.0, &b.path_centre, b.median_dist)
            })
            .collect();
        // A third camera 20 m above the hills, short of the clearance.
        let (e, nn) = (731.3, -412.9);
        let low = Vector3::new(e, nn, hill(e, nn) + 20.0);
        b.cams
            .push(pose.m.transpose() * (low - pose.shift) / pose.scale);
        let phi = vec![1.0; b.pts.len()];
        let c = 15.0;
        let steps = [0.02, 0.02, 0.02, 1e-3, 1.0, 1.0, 1.0];
        let j = residuals_jacobian(&b, &g, &x, c, &b.pts, &phi, &steps);
        let tiny = [1e-6, 1e-6, 1e-6, 1e-8, 1e-4, 1e-4, 1e-4];
        for (k, h) in tiny.iter().enumerate() {
            let (mut xp, mut xm) = (x, x);
            xp[k] += h;
            xm[k] -= h;
            let fd = (residuals(&b, &g, &xp, c, &b.pts, &phi)
                - residuals(&b, &g, &xm, c, &b.pts, &phi))
                / (2.0 * h);
            let scale = fd.amax().max(1e-9);
            let worst = (0..b.pts.len())
                .map(|i| (j[(i, k)] - fd[i]).abs() / scale)
                .fold(0.0, f64::max);
            assert!(worst < 1e-5, "param {k}: worst relative error {worst:.2e}");
            // The cameras' clearance rows: the low one's is active, the others' zero.
            for i in b.pts.len()..b.pts.len() + b.cams.len() {
                let err = (j[(i, k)] - fd[i]).abs() / fd[i].abs().max(1e-3);
                assert!(err < 1e-5, "param {k} row {i}: {} vs {}", j[(i, k)], fd[i]);
            }
            assert!(fd[b.pts.len() + 2] != 0.0);
        }
    }

    #[test]
    fn blur_on_coarse_nodes_matches_the_full_blur() {
        // Hills plus 10 m noise (a hash), on a 10 m grid.
        let (half, step) = (6000.0, 10.0);
        let n = (2.0 * half / step) as usize + 1;
        let noise = |k: usize| {
            let h = (k as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 40;
            (h as f64 / (1u64 << 24) as f64 - 0.5) * 40.0
        };
        let z = (0..n * n)
            .map(|k| {
                let (e, nn) = (-half + (k % n) as f64 * step, -half + (k / n) as f64 * step);
                (300.0 + 200.0 * (e / 900.0).sin() * (nn / 700.0).cos() + noise(k)) as f32
            })
            .collect();
        let base = Grid::new(half, step, n, z);
        for (sigma, k) in [(300.0, 5), (100.0, 3)] {
            let full = base.blurred(sigma);
            let box_var = (k * k - 1) as f64 / 12.0 * step * step;
            let coarse = base
                .downsampled(k)
                .blurred((sigma * sigma - box_var).sqrt());
            assert_eq!(coarse.step, step * k as f64);
            // Away from the edges (where the clamped boxes differ), at off-node points.
            let mut worst: f64 = 0.0;
            for i in 0..400 {
                let e = -3000.0 + 6000.0 * ((i * 37 % 400) as f64 + 0.31) / 400.0;
                let nn = -3000.0 + 6000.0 * ((i * 91 % 400) as f64 + 0.67) / 400.0;
                let d = full.at(e, nn).unwrap() - coarse.at(e, nn).unwrap();
                worst = worst.max(d.abs());
            }
            // The hills' relief is 400 m.
            assert!(worst < 2.0, "sigma {sigma}: worst {worst:.2} m");
        }
    }
}
