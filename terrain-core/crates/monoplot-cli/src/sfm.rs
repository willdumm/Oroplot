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
use monoplot::lm::{minimize, LmOptions};
use monoplot::{CameraParams, Distortion, Intrinsics, Orientation};
use nalgebra::{DVector, Matrix3, Quaternion, UnitQuaternion, Vector3};
use rayon::prelude::*;
use serde::Serialize;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// COLMAP sparse model directory in TXT format (cameras.txt, images.txt, points3D.txt).
    #[arg(long)]
    model: PathBuf,
    /// Prior position of the first frame (GPS).
    #[arg(long, value_name = "LON,LAT", allow_hyphen_values = true)]
    prior: String,
    /// Prior altitude of the first frame (m above sea level); reported only.
    #[arg(long)]
    prior_alt: Option<f64>,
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
    out: PathBuf,
    /// Also write a shaded-relief map of the DEM grid (lakes in blue, 1 km grid, prior in red).
    #[arg(long)]
    map: bool,
    /// Distinct grid-search basins to prescreen with a short LM on the blurred levels.
    #[arg(long, default_value_t = 300)]
    prescreen: usize,
    /// Prescreened basins to refine fully.
    #[arg(long, default_value_t = 24)]
    seeds: usize,
    /// Rayon threads.
    #[arg(long, default_value_t = 2)]
    threads: usize,
}

/// Best `max` candidates (sorted by cost) with no better one within `dist` m and `dyaw` degrees.
fn distinct(sorted: Vec<Candidate>, dist: f64, dyaw: f64, max: usize) -> Vec<Candidate> {
    let mut kept: Vec<Candidate> = Vec::new();
    for c in sorted {
        let near = kept.iter().any(|s| {
            let dy = (s.yaw - c.yaw).rem_euclid(360.0);
            (s.east - c.east).hypot(s.north - c.north) < dist && dy.min(360.0 - dy) < dyaw
        });
        if !near {
            kept.push(c);
        }
        if kept.len() >= max {
            break;
        }
    }
    kept
}

// ---------------------------------------------------------------- COLMAP

#[derive(Clone, Copy, PartialEq)]
struct ColmapCamera {
    width: u32,
    height: u32,
    f: f64,
    cx: f64,
    cy: f64,
    k1: f64,
}

struct Frame {
    name: String,
    camera: ColmapCamera,
    /// World-to-camera rotation.
    r: Matrix3<f64>,
    centre: Vector3<f64>,
}

struct Model {
    /// The video camera: the one most images use.
    camera: ColmapCamera,
    /// The video frames, in name order: they define the flight path and its timing.
    frames: Vec<Frame>,
    /// Images from other cameras (e.g. a Live Photo's still), posed in the same block.
    extras: Vec<Frame>,
    points: Vec<Vector3<f64>>,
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

    // Keep well-measured points: low reprojection error, seen in several frames.
    let mut points = Vec::new();
    for l in data_lines(&dir.join("points3D.txt"))? {
        let t: Vec<&str> = l.split_whitespace().collect();
        if t.len() < 8 {
            continue;
        }
        let err: f64 = t[7].parse()?;
        let track = (t.len() - 8) / 2;
        if err < 1.0 && track >= 4 {
            points.push(Vector3::new(t[1].parse()?, t[2].parse()?, t[3].parse()?));
        }
    }
    Ok(Model {
        camera,
        frames,
        extras,
        points,
    })
}

// ---------------------------------------------------------------- DEM grid

/// Terrain height (ENU up of the surface, m) on a square grid of the local ENU plane.
pub(crate) struct Grid {
    half: f64,
    step: f64,
    n: usize,
    z: Vec<f32>,
}

impl Grid {
    pub(crate) fn sample(
        terrain: &terrain::Terrain,
        frame: &EnuFrame,
        half: f64,
        step: f64,
        threads: usize,
    ) -> Self {
        let n = (2.0 * half / step) as usize + 1;
        let zoom = terrain.max_zoom();
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        let rows: Vec<Vec<f32>> = pool.install(|| {
            (0..n)
                .into_par_iter()
                .map(|iy| {
                    let mut s = terrain.sampler();
                    let north = -half + iy as f64 * step;
                    (0..n)
                        .map(|ix| {
                            let east = -half + ix as f64 * step;
                            // The surface point's ENU height: convert at sea level, then
                            // shift up by the elevation (the tilt of the up axis over a
                            // few km is negligible).
                            let g = frame.enu_to_geodetic(&Vector3::new(east, north, 0.0));
                            let base = frame.geodetic_to_enu(LonLatAlt::new(g.lon, g.lat, 0.0)).z;
                            let h = s.elevation_at_zoom(g.lon, g.lat, zoom).unwrap_or(0.0);
                            (base + h) as f32
                        })
                        .collect()
                })
                .collect()
        });
        Self {
            half,
            step,
            n,
            z: rows.concat(),
        }
    }

    /// Gaussian blur with standard deviation `sigma` (m), as three box passes per axis.
    pub(crate) fn blurred(&self, sigma: f64) -> Self {
        let n = self.n;
        let s = sigma / self.step;
        // Box width w with three passes: variance 3 (w² - 1) / 12 = s².
        let r = (((4.0 * s * s + 1.0).sqrt() - 1.0) / 2.0).round().max(1.0) as usize;
        let mut z: Vec<f32> = self.z.clone();
        let mut tmp = vec![0f32; n];
        let mut pass = |z: &mut Vec<f32>, stride: usize, lane: usize| {
            for l in 0..n {
                let at = |i: usize| l * lane + i * stride;
                let mut acc = 0f64;
                let get =
                    |z: &Vec<f32>, i: isize| z[at(i.clamp(0, n as isize - 1) as usize)] as f64;
                for i in -(r as isize)..=(r as isize) {
                    acc += get(z, i);
                }
                for i in 0..n {
                    tmp[i] = (acc / (2 * r + 1) as f64) as f32;
                    acc += get(z, i as isize + r as isize + 1) - get(z, i as isize - r as isize);
                }
                for i in 0..n {
                    z[at(i)] = tmp[i];
                }
            }
        };
        for _ in 0..3 {
            pass(&mut z, 1, n); // along east
            pass(&mut z, n, 1); // along north
        }
        Self {
            half: self.half,
            step: self.step,
            n,
            z,
        }
    }

    /// Bilinear height at (east, north); `None` outside the grid.
    #[inline]
    pub(crate) fn at(&self, e: f64, nn: f64) -> Option<f64> {
        let x = (e + self.half) / self.step;
        let y = (nn + self.half) / self.step;
        let last = (self.n - 1) as f64;
        if !(x >= 0.0 && y >= 0.0 && x < last && y < last) {
            return None;
        }
        let (ix, iy) = (x as usize, y as usize);
        let (fx, fy) = (x - ix as f64, y - iy as f64);
        let i = iy * self.n + ix;
        let z = &self.z;
        let a = z[i] as f64 * (1.0 - fx) + z[i + 1] as f64 * fx;
        let b = z[i + self.n] as f64 * (1.0 - fx) + z[i + self.n + 1] as f64 * fx;
        Some(a * (1.0 - fy) + b * fy)
    }
}

// ---------------------------------------------------------------- the fit

/// x = [yaw°, pitch°, roll° of frame 0, ln scale, east, north, up of frame 0].
struct Block<'a> {
    model: &'a Model,
    /// Soft bounds on ln scale (from the speed range) and on yaw (compass ± range).
    ln_scale: (f64, f64),
    yaw: (f64, f64),
    /// Centre of the camera path and the median point distance from it (model units).
    path_centre: Vector3<f64>,
    median_dist: f64,
    /// Points relative to frame 0's centre.
    pts: Vec<Vector3<f64>>,
    cams: Vec<Vector3<f64>>,
}

impl Block<'_> {
    fn rotation(&self, x: &[f64]) -> Matrix3<f64> {
        Orientation::new(x[0], x[1], x[2]).enu_from_cam() * self.model.frames[0].r
    }

    /// Divides a vertical misfit by the point's distance from the cameras (relative to the
    /// median, at the middle of the scale range), so misfits are angles in disguise and
    /// shrinking the block gains nothing.
    #[inline]
    fn weight(&self, x: &[f64], p: &Vector3<f64>) -> f64 {
        let mid = 0.5 * (self.ln_scale.0 + self.ln_scale.1);
        self.median_dist / (p - self.path_centre).norm().max(1e-9) * (mid - x[3]).exp()
    }

    fn place(&self, x: &[f64], v: &Vector3<f64>, m: &Matrix3<f64>) -> Vector3<f64> {
        x[3].exp() * (m * v) + Vector3::new(x[4], x[5], x[6])
    }
}

/// Cauchy-weighted residual: ½ r'² = ½ c² ln(1 + (r/c)²).
#[inline]
fn cauchy(r: f64, c: f64) -> f64 {
    r.signum() * c * (1.0 + (r / c).powi(2)).ln().sqrt()
}

const OUTSIDE: f64 = 500.0;
/// Cameras must clear the terrain by this much (m).
const CLEARANCE: f64 = 50.0;

fn residuals(b: &Block, g: &Grid, x: &[f64], c: f64, pts: &[Vector3<f64>]) -> DVector<f64> {
    let m = b.rotation(x);
    let mut r = Vec::with_capacity(pts.len() + b.cams.len());
    for p in pts {
        let q = b.place(x, p, &m);
        let d = g
            .at(q.x, q.y)
            .map_or(OUTSIDE, |h| (q.z - h) * b.weight(x, p));
        r.push(cauchy(d, c));
    }
    for p in &b.cams {
        let q = b.place(x, p, &m);
        let short = g
            .at(q.x, q.y)
            .map_or(0.0, |h| (CLEARANCE - (q.z - h)).max(0.0));
        r.push(short / 5.0);
    }
    // Barriers: without them the cost is minimised by shrinking the block onto the surface.
    let w = (pts.len() as f64).sqrt() * c;
    let out_of =
        |v: f64, (lo, hi): (f64, f64), unit: f64| ((lo - v).max(0.0) + (v - hi).max(0.0)) / unit;
    r.push(w * out_of(x[3], b.ln_scale, 0.02));
    let dyaw = (x[0] - 0.5 * (b.yaw.0 + b.yaw.1) + 180.0).rem_euclid(360.0) - 180.0;
    r.push(
        w * out_of(
            dyaw,
            (-0.5 * (b.yaw.1 - b.yaw.0), 0.5 * (b.yaw.1 - b.yaw.0)),
            1.0,
        ),
    );
    DVector::from_vec(r)
}

/// Grid-search cost with the vertical offset at its median: mean truncated |residual|.
fn search_cost(
    b: &Block,
    g: &Grid,
    x: &mut [f64; 7],
    pts: &[Vector3<f64>],
    buf: &mut Vec<f64>,
    tau: f64,
) -> f64 {
    x[6] = 0.0;
    let m = b.rotation(x);
    buf.clear();
    for p in pts {
        let q = b.place(x, p, &m);
        match g.at(q.x, q.y) {
            Some(h) => buf.push(q.z - h),
            None => return f64::INFINITY,
        }
    }
    let raw = buf.clone();
    let mid = buf.len() / 2;
    let med = *buf.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1;
    x[6] = -med;
    let mut cost: f64 = raw
        .iter()
        .zip(pts)
        .map(|(d, p)| ((d - med) * b.weight(x, p)).abs().min(tau))
        .sum::<f64>()
        / raw.len() as f64;
    // Underground cameras are not a solution.
    for p in &b.cams {
        let q = b.place(x, p, &m);
        if let Some(h) = g.at(q.x, q.y) {
            if q.z - h < CLEARANCE {
                cost += tau;
            }
        }
    }
    cost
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
}

fn stats(b: &Block, g: &Grid, x: &[f64], sigma: f64, c: f64, pts: &[Vector3<f64>]) -> LevelStat {
    let m = b.rotation(x);
    let mut d: Vec<f64> = pts
        .iter()
        .filter_map(|p| {
            let q = b.place(x, p, &m);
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
    }
}

fn subsample(v: &[Vector3<f64>], n: usize) -> Vec<Vector3<f64>> {
    let k = (v.len() / n.max(1)).max(1);
    v.iter().step_by(k).copied().collect()
}

pub fn run(a: Args) -> Res<()> {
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
        let mid = d.len() / 2;
        *d.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1
    };
    let block = Block {
        model: &model,
        ln_scale: (smin.ln(), smax.ln()),
        yaw: (a.heading - a.heading_range, a.heading + a.heading_range),
        path_centre,
        median_dist,
        pts: model.points.iter().map(|p| p - c0).collect(),
        cams: model.frames.iter().map(|f| f.centre - c0).collect(),
    };
    // Grid half-width: the search radius plus the block's reach at the largest scale.
    let reach = block.pts.iter().map(|p| p.norm()).fold(0f64, f64::max) * smax;
    let mut dists: Vec<f64> = block.pts.iter().map(|p| p.norm()).collect();
    dists.sort_by(f64::total_cmp);
    let p99 = dists[dists.len() * 99 / 100] * smax;
    let half = (a.search_radius + p99 * 1.2 + 1000.0).min(25_000.0);
    eprintln!(
        "scale {smin:.2}-{smax:.2} m/unit; point reach p99 {p99:.0} m, max {reach:.0} m; grid ±{half:.0} m"
    );

    let (lon, lat) = parse_lonlat(&a.prior)?;
    let frame = EnuFrame::new(LonLatAlt::new(lon, lat, 0.0));
    let terrain = a.terrain.load()?;
    let base = Grid::sample(&terrain, &frame, half, 10.0, a.threads);
    if a.map {
        write_map(&base, &a.out.join("map.png"))?;
    }
    let mut levels: Vec<(f64, Grid)> = [300.0, 100.0, 30.0]
        .into_iter()
        .map(|s| (s, base.blurred(s)))
        .collect();
    levels.push((0.0, base));
    eprintln!("grids ready in {:.1} s", t0.elapsed().as_secs_f64());

    // ---- grid search on the coarsest level
    let coarse = &levels[0].1;
    let few = subsample(&block.pts, 400);
    let mut starts = Vec::new();
    let pos_step = 250.0;
    let k = (a.search_radius / pos_step).ceil() as i32;
    for iy in -k..=k {
        for ix in -k..=k {
            let (e, n) = (ix as f64 * pos_step, iy as f64 * pos_step);
            if e.hypot(n) > a.search_radius {
                continue;
            }
            starts.push((e, n));
        }
    }
    let yaw_step = 5.0;
    let yaws: Vec<f64> = (0..)
        .map(|i| a.heading - a.heading_range + i as f64 * yaw_step)
        .take_while(|y| *y <= a.heading + a.heading_range + 1e-9)
        .collect();
    let pitches: Vec<f64> = (0..9).map(|i| -2.0 - 5.0 * i as f64).collect();
    let rolls = [-8.0, 0.0, 8.0];
    let scales: Vec<f64> = (0..4)
        .map(|i| smin.ln() + (smax / smin).ln() * i as f64 / 3.0)
        .collect();
    let tau = 150.0;
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let mut found: Vec<Candidate> = pool.install(|| {
        starts
            .par_iter()
            .flat_map_iter(|&(e, n)| {
                let mut buf = Vec::new();
                let mut out = Vec::new();
                for &yaw in &yaws {
                    for &pitch in &pitches {
                        for &roll in &rolls {
                            for &ls in &scales {
                                let mut x = [yaw, pitch, roll, ls, e, n, 0.0];
                                let c = search_cost(&block, coarse, &mut x, &few, &mut buf, tau);
                                if c.is_finite() {
                                    out.push(Candidate::new(&x, c));
                                }
                            }
                        }
                    }
                }
                out
            })
            .collect()
    });
    let evaluated = found.len();
    found.sort_by(|p, q| p.cost.total_cmp(&q.cost));
    let basins = distinct(found, 600.0, 12.0, a.prescreen);
    eprintln!(
        "search: {evaluated} poses in {:.1} s; {} basins, best cost {:.1} m",
        t0.elapsed().as_secs_f64(),
        basins.len(),
        basins[0].cost
    );

    // ---- prescreen: a short LM on the two blurred levels with few points.
    // The grid score on the 300 m blur alone ranks the true basin of a real block
    // behind dozens of false ones; a few LM steps separate them.
    let steps = [0.02, 0.02, 0.02, 1e-3, 1.0, 1.0, 1.0];
    let quick_pts = subsample(&block.pts, 500);
    let quick_opts = LmOptions {
        max_iters: 15,
        rel_tol: 1e-5,
        ..LmOptions::default()
    };
    let screened: Vec<Candidate> = pool.install(|| {
        basins
            .par_iter()
            .map(|seed| {
                let mut x = seed.x();
                let mut cost = f64::INFINITY;
                for (sigma, g) in &levels[..2] {
                    let out = minimize(
                        |v: &DVector<f64>| {
                            residuals(&block, g, v.as_slice(), sigma / 2.0, &quick_pts)
                        },
                        DVector::from_column_slice(&x),
                        &steps,
                        &quick_opts,
                    );
                    x.copy_from_slice(out.x.as_slice());
                    cost = out.cost / quick_pts.len() as f64;
                }
                Candidate::new(&x, cost)
            })
            .collect()
    });
    let mut screened = screened;
    screened.sort_by(|p, q| p.cost.total_cmp(&q.cost));
    let seeds = distinct(screened, 300.0, 6.0, a.seeds);
    eprintln!(
        "prescreen: {} seeds in {:.1} s; best cost {:.1}",
        seeds.len(),
        t0.elapsed().as_secs_f64(),
        seeds[0].cost
    );

    // ---- coarse-to-fine LM from each seed
    let fit_pts = subsample(&block.pts, 4000);
    let opts = LmOptions {
        max_iters: 40,
        rel_tol: 1e-7,
        ..LmOptions::default()
    };
    let solutions: Vec<Solution> = pool.install(|| {
        seeds
            .par_iter()
            .map(|seed| {
                let mut x = seed.x();
                let mut lv = Vec::new();
                let mut cost = 0.0;
                for (sigma, g) in &levels {
                    let c = (sigma / 2.0).max(8.0);
                    let out = minimize(
                        |v: &DVector<f64>| residuals(&block, g, v.as_slice(), c, &fit_pts),
                        DVector::from_column_slice(&x),
                        &steps,
                        &opts,
                    );
                    x.copy_from_slice(out.x.as_slice());
                    cost = out.cost / fit_pts.len() as f64;
                    lv.push(stats(&block, g, &x, *sigma, c, &fit_pts));
                }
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
                }
            })
            .collect()
    });
    let mut solutions = solutions;
    solutions.sort_by(|p, q| p.result.cost.total_cmp(&q.result.cost));
    let best = &solutions[0];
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
                ..Intrinsics::pinhole(cam.f, cam.f, cam.cx, cam.cy)
            },
            width: cam.width,
            height: cam.height,
            refraction_k: geo_util::DEFAULT_REFRACTION_K,
        };
        let stem = name.rsplit_once('.').map_or(name.as_str(), |s| s.0);
        write_json(&a.out.join(format!("camera-{stem}.json")), &params)?;
    }

    // Per-point misfits of the best fit, with the point's pixel in the first frame.
    {
        let g = &levels.last().unwrap().1;
        let cam = &model.camera;
        let mut csv = String::from("u,v,dist_m,resid_m\n");
        for p in &block.pts {
            let c = model.frames[0].r * p;
            if c.z <= 0.0 {
                continue;
            }
            let q = block.place(&x, p, &m);
            if let Some(h) = g.at(q.x, q.y) {
                let (u, v) = (cam.f * c.x / c.z + cam.cx, cam.f * c.y / c.z + cam.cy);
                csv += &format!(
                    "{u:.1},{v:.1},{:.1},{:.2}\n",
                    p.norm() * x[3].exp(),
                    q.z - h
                );
            }
        }
        fs::write(a.out.join("points.csv"), csv)?;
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
    let z = |ix: usize, iy: usize| g.z[iy * n + ix] as f64;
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
