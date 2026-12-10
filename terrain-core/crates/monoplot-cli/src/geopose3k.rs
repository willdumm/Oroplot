//! GeoPose3K evaluation (Brejcha & Čadík 2017): Alps photos with
//! ground-truth poses and depth maps rendered at those poses.
//!
//! Sample directory layout: `info.txt` (pose), `license.txt` (Flickr credit),
//! `photo.jpeg` (or `.jpg`), `pinhole/distance_crop.pfm.gz` (depth in metres at the
//! photo's aspect ratio). Photos carry their own Flickr licences, so nothing
//! derived from them may leave the machine; see docs/geopose3k-eval.md.

use crate::common::{load_photo, timed, Res, TerrainArgs};
use clap::Args as ClapArgs;
use flate2::read::GzDecoder;
use geo_util::LonLatAlt;
use monoplot::horizon::{camera_sector, skyline_row, HorizonOptions, Panorama};
use monoplot::solve::{solve, SolveInput};
use monoplot::{Camera, Intrinsics, Orientation};
use monoplot::{PoseSigma, SolveOptions};
use rayon::prelude::*;
use skyline::{detect_skyline, DetectOptions, ImageRef, PixelFormat, Skyline};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use terrain::Terrain;

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub terrain: TerrainArgs,
    /// Directory holding GeoPose3K sample directories.
    #[arg(long)]
    pub data: PathBuf,
    /// Evaluate at most this many samples (in directory-name order).
    #[arg(long)]
    pub limit: Option<usize>,
    /// CSV of per-sample results written by the evaluation.
    #[arg(long, default_value = "geopose3k_eval.csv")]
    pub out: PathBuf,
    /// Score candidate info.txt conventions instead of evaluating.
    #[arg(long)]
    pub discover: bool,
    /// Only evaluate the skyline detector: skip the three pose solves.
    #[arg(long)]
    pub detector_only: bool,
    /// Take `terrain_px` per sample from this earlier evaluation CSV instead of
    /// rendering a panorama (with `--detector-only`, no DEM work is done at all).
    #[arg(long, value_name = "CSV")]
    pub terrain_px_from: Option<PathBuf>,
    /// Which samples to evaluate: the held-out fifth (FNV-1a of the id mod 5 == 0),
    /// the rest (dev), or all.
    #[arg(long, value_enum, default_value_t = Split::All)]
    pub split: Split,
    /// Write per-sample debug overlays (detected skyline red, depth skyline green) here.
    /// They are derived from Flickr photos: keep them local, never in the repo.
    #[arg(long, value_name = "DIR")]
    pub debug_dir: Option<PathBuf>,
    /// Detector option overrides, `key=value,…` (see `DetectOptions::with_overrides`).
    #[arg(long, value_name = "SPEC", default_value = "")]
    pub detect_opts: String,
}

/// Sample split for parameter tuning.
#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Split {
    Dev,
    Heldout,
    All,
}

/// FNV-1a of the sample id.
fn fnv1a(id: &str) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for b in id.bytes() {
        h = (h ^ b as u64).wrapping_mul(0x100_0000_01b3);
    }
    h
}

/// Whether a sample is in the held-out fifth (never used for tuning).
pub fn is_heldout(id: &str) -> bool {
    fnv1a(id).is_multiple_of(5)
}

/// One block of info.txt: orientation (radians), position, field of view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InfoPose {
    pub ypr: [f64; 3],
    pub lat: f64,
    pub lon: f64,
    pub elevation: f64,
    pub fov: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Info {
    /// Hand-aligned (`MANUAL`) rather than semi-automatic.
    pub manual: bool,
    pub pose: InfoPose,
    /// The second block (identical in the samples seen so far).
    pub pose2: Option<InfoPose>,
}

pub fn parse_info(text: &str) -> Res<Info> {
    let mut tok = text.split_whitespace();
    let kind = tok.next().ok_or("empty info.txt")?;
    let nums: Vec<f64> = tok.map(str::parse).collect::<Result<_, _>>()?;
    let block = |n: &[f64]| InfoPose {
        ypr: [n[0], n[1], n[2]],
        lat: n[3],
        lon: n[4],
        elevation: n[5],
        fov: n[6],
    };
    if nums.len() < 7 {
        return Err(format!("info.txt: expected ≥ 7 numbers, got {}", nums.len()).into());
    }
    let pose2 = (nums.len() >= 11).then(|| {
        let mut n = nums[..3].to_vec();
        n.extend_from_slice(&nums[7..11]);
        block(&n)
    });
    Ok(Info {
        manual: kind == "MANUAL",
        pose: block(&nums),
        pose2,
    })
}

/// A single-channel float image, rows top to bottom.
#[derive(Debug, Clone, PartialEq)]
pub struct Depth {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

impl Depth {
    pub fn at(&self, x: usize, y: usize) -> f32 {
        self.data[y * self.width + x]
    }
}

/// Decodes a greyscale PFM ("Pf"); PFM stores rows bottom to top.
pub fn parse_pfm(bytes: &[u8]) -> Res<Depth> {
    let mut fields = Vec::new();
    let mut pos = 0;
    while fields.len() < 4 {
        while pos < bytes.len() && bytes[pos].is_ascii_whitespace() {
            pos += 1;
        }
        let start = pos;
        while pos < bytes.len() && !bytes[pos].is_ascii_whitespace() {
            pos += 1;
        }
        if start == pos {
            return Err("truncated PFM header".into());
        }
        fields.push(std::str::from_utf8(&bytes[start..pos])?.to_string());
    }
    pos += 1; // the single whitespace byte before the raster
    if fields[0] != "Pf" {
        return Err(format!("unsupported PFM type {}", fields[0]).into());
    }
    let (width, height): (usize, usize) = (fields[1].parse()?, fields[2].parse()?);
    let little = fields[3].parse::<f64>()? < 0.0;
    let raster = bytes
        .get(pos..pos + width * height * 4)
        .ok_or("truncated PFM raster")?;
    let mut data = vec![0f32; width * height];
    for (i, &b) in raster.as_chunks::<4>().0.iter().enumerate() {
        let v = if little {
            f32::from_le_bytes(b)
        } else {
            f32::from_be_bytes(b)
        };
        let (row, col) = (i / width, i % width);
        data[(height - 1 - row) * width + col] = v;
    }
    Ok(Depth {
        width,
        height,
        data,
    })
}

fn is_terrain(d: f32) -> bool {
    d.is_finite() && d > 0.0
}

/// Per column, the image row of the sky/terrain boundary (the top edge of
/// the topmost terrain pixel), or `None` for all-sky or all-terrain columns.
pub fn depth_skyline(depth: &Depth) -> Vec<Option<f64>> {
    (0..depth.width)
        .map(|x| {
            let first = (0..depth.height).find(|&y| is_terrain(depth.at(x, y)))?;
            (first > 0).then_some(first as f64)
        })
        .collect()
}

pub struct Sample {
    pub id: String,
    pub dir: PathBuf,
    pub info: Info,
    pub depth: Depth,
}

impl Sample {
    pub fn load(dir: &Path) -> Res<Self> {
        let info = parse_info(&std::fs::read_to_string(dir.join("info.txt"))?)?;
        let mut raw = Vec::new();
        GzDecoder::new(std::fs::File::open(
            dir.join("pinhole/distance_crop.pfm.gz"),
        )?)
        .read_to_end(&mut raw)?;
        Ok(Self {
            id: dir.file_name().unwrap().to_string_lossy().into_owned(),
            dir: dir.to_path_buf(),
            info,
            depth: parse_pfm(&raw)?,
        })
    }
}

/// How the field of view in info.txt spans the image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FovAxis {
    Horizontal,
    Vertical,
    Diagonal,
}

/// A mapping from info.txt values to our camera conventions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Convention {
    pub yaw_sign: f64,
    pub yaw_offset_deg: f64,
    pub pitch_sign: f64,
    pub roll_sign: f64,
    pub fov: FovAxis,
    /// Metres added to the info.txt elevation.
    pub eye_height: f64,
}

/// The info.txt convention, found with `--discover` (192 candidates scored
/// by skyline misfit against the depth map) on the first 24 samples of the
/// archive: 21 chose exactly this, with median misfits of 0.8–15 px (most
/// 1–4 px); the rest were an ambiguous AUTO sample, one preferring the
/// opposite roll sign, and one that fits nothing (> 80 px).
pub const GEOPOSE3K: Convention = Convention {
    yaw_sign: -1.0,
    yaw_offset_deg: 270.0,
    pitch_sign: 1.0,
    roll_sign: -1.0,
    fov: FovAxis::Horizontal,
    eye_height: 1.6,
};

/// Ground-truth camera on the depth map's pixel grid.
pub fn gt_camera(info: &InfoPose, conv: &Convention, width: usize, height: usize) -> Camera {
    let (w, h) = (width as f64, height as f64);
    let half_span = match conv.fov {
        FovAxis::Horizontal => w / 2.0,
        FovAxis::Vertical => h / 2.0,
        FovAxis::Diagonal => w.hypot(h) / 2.0,
    };
    let f = half_span / (info.fov / 2.0).tan();
    let [y, p, r] = info.ypr.map(f64::to_degrees);
    Camera::new(
        LonLatAlt::new(info.lon, info.lat, info.elevation + conv.eye_height),
        Orientation::new(
            (conv.yaw_sign * y + conv.yaw_offset_deg).rem_euclid(360.0),
            conv.pitch_sign * p,
            conv.roll_sign * r,
        ),
        Intrinsics::pinhole(f, f, w / 2.0, h / 2.0),
        width as u32,
        height as u32,
    )
}

/// Median and 90th-percentile |Δrow| between our skyline and the depth-map
/// skyline, over columns where both exist (and how many did).
pub fn skyline_misfit(
    cam: &Camera,
    pano: &Panorama,
    gt: &[Option<f64>],
) -> Option<(f64, f64, usize)> {
    let mut d: Vec<f64> = gt
        .iter()
        .enumerate()
        .step_by(2)
        .filter_map(|(x, g)| {
            let ours = skyline_row(cam, pano, x as f64 + 0.5)?;
            Some((ours - (*g)?).abs())
        })
        .collect();
    if d.len() < 20 {
        return None;
    }
    d.sort_by(f64::total_cmp);
    Some((d[d.len() / 2], d[d.len() * 9 / 10], d.len()))
}

fn sample_dirs(data: &Path, limit: Option<usize>, split: Split) -> Res<Vec<PathBuf>> {
    let mut dirs: Vec<PathBuf> = std::fs::read_dir(data)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_dir())
        .filter(|p| {
            let held = is_heldout(&p.file_name().unwrap().to_string_lossy());
            match split {
                Split::All => true,
                Split::Heldout => held,
                Split::Dev => !held,
            }
        })
        .collect();
    dirs.sort();
    dirs.truncate(limit.unwrap_or(usize::MAX));
    Ok(dirs)
}

fn discover(a: &Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    let mut convs = Vec::new();
    for yaw_sign in [1.0, -1.0] {
        for yaw_offset_deg in [0.0, 90.0, 180.0, 270.0] {
            for pitch_sign in [1.0, -1.0] {
                for roll_sign in [1.0, -1.0] {
                    for fov in [FovAxis::Horizontal, FovAxis::Vertical, FovAxis::Diagonal] {
                        for eye_height in [0.0, 1.6] {
                            convs.push(Convention {
                                yaw_sign,
                                yaw_offset_deg,
                                pitch_sign,
                                roll_sign,
                                fov,
                                eye_height,
                            });
                        }
                    }
                }
            }
        }
    }
    for dir in sample_dirs(&a.data, a.limit, a.split)? {
        let s = match Sample::load(&dir) {
            Ok(s) => s,
            Err(e) => {
                println!("== {}: skipped ({e})", dir.display());
                continue;
            }
        };
        let gt = depth_skyline(&s.depth);
        println!(
            "== {} ({}, {}x{}, {} skyline columns): {:?}",
            s.id,
            if s.info.manual { "manual" } else { "auto" },
            s.depth.width,
            s.depth.height,
            gt.iter().flatten().count(),
            s.info.pose
        );
        let mut scored = Vec::new();
        for eye in [0.0, 1.6] {
            let p = &s.info.pose;
            let pos = LonLatAlt::new(p.lon, p.lat, p.elevation + eye);
            let pano = Panorama::render(&terrain, pos, 0.13, &HorizonOptions::default());
            for c in convs.iter().filter(|c| c.eye_height == eye) {
                let cam = gt_camera(p, c, s.depth.width, s.depth.height);
                if let Some(m) = skyline_misfit(&cam, &pano, &gt) {
                    scored.push((m, *c));
                }
            }
        }
        scored.sort_by(|a, b| a.0 .0.total_cmp(&b.0 .0));
        for ((med, p90, n), c) in scored.iter().take(6) {
            println!("  median {med:7.2} px  p90 {p90:7.2} px  n {n:4}  {c:?}");
        }
    }
    Ok(())
}

/// Deterministic pseudo-random stream (splitmix64) for the start perturbation.
struct SplitMix(u64);

impl SplitMix {
    fn new(id: &str) -> Self {
        Self(fnv1a(id))
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform in [lo, hi) with a random sign.
    fn signed(&mut self, lo: f64, hi: f64) -> f64 {
        let v = lo + (hi - lo) * self.unit();
        if self.next_u64() & 1 == 0 {
            v
        } else {
            -v
        }
    }
}

/// Offsets applied to the ground-truth camera to make the solver's start.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Perturbation {
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    /// Horizontal position offset in metres, east and north.
    pub east_m: f64,
    pub north_m: f64,
}

/// Yaw ±U(10, 30)°, pitch ±U(0, 4)°, roll ±U(0, 2)° and a 50 m horizontal
/// offset in a random direction, all derived from the sample id.
pub fn perturbation(id: &str) -> Perturbation {
    let mut r = SplitMix::new(id);
    let yaw_deg = r.signed(10.0, 30.0);
    let pitch_deg = r.signed(0.0, 4.0);
    let roll_deg = r.signed(0.0, 2.0);
    let dir = r.unit() * std::f64::consts::TAU;
    Perturbation {
        yaw_deg,
        pitch_deg,
        roll_deg,
        east_m: OFFSET_M * dir.sin(),
        north_m: OFFSET_M * dir.cos(),
    }
}

const OFFSET_M: f64 = 50.0;
/// Half-width of the yaw search; covers the largest perturbation (30°).
const YAW_SEARCH_DEG: f64 = 35.0;
/// Every n-th depth-map column is used as a skyline point.
const SKYLINE_STEP: usize = 4;

/// The solver's start camera: GT orientation perturbed, optionally moved.
/// A moved camera keeps its height above the DEM, as a GPS fix on the
/// ground would; keeping the absolute altitude can bury it in a slope.
fn start_camera(terrain: &Terrain, gt: &Camera, p: &Perturbation, offset: bool) -> Camera {
    let o = gt.orientation;
    let mut pos = gt.position;
    if offset {
        // Spherical-earth metres per degree is plenty for a 50 m nudge.
        const M_PER_DEG: f64 = 111_320.0;
        let (lon, lat) = (
            pos.lon + p.east_m / (M_PER_DEG * pos.lat.to_radians().cos()),
            pos.lat + p.north_m / M_PER_DEG,
        );
        let ground = |lon, lat| terrain.elevation(lon, lat);
        let alt = match (ground(pos.lon, pos.lat), ground(lon, lat)) {
            (Some(g0), Some(g1)) => pos.alt + (g1 - g0),
            _ => pos.alt,
        };
        pos = LonLatAlt::new(lon, lat, alt);
    }
    gt.with_pose(
        pos,
        Orientation::new(
            (o.yaw + p.yaw_deg).rem_euclid(360.0),
            o.pitch + p.pitch_deg,
            o.roll + p.roll_deg,
        ),
    )
}

/// Wraps an angle difference to [-180, 180).
fn wrap_deg(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

/// Outcome of one skyline solve against the ground-truth pose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolveRes {
    pub yaw_err: f64,
    pub pitch_err: f64,
    pub roll_err: f64,
    /// Median skyline misfit of the solution against the depth skyline.
    pub misfit_px: f64,
    pub ms: f64,
}

/// Panorama from `cam`'s position covering the view plus the yaw search.
fn panorama_for(terrain: &Terrain, cam: &Camera) -> Panorama {
    let opts = HorizonOptions {
        sector: camera_sector(cam, (YAW_SEARCH_DEG + 3.0).to_radians()),
        ..HorizonOptions::default()
    };
    Panorama::render(terrain, cam.position, cam.refraction_k, &opts)
}

/// Skyline-only solve from `start`, scored against the ground truth.
fn solve_from(
    start: &Camera,
    pano: &Panorama,
    points: &[[f64; 2]],
    gt_cam: &Camera,
    gt_sky: &[Option<f64>],
) -> SolveRes {
    let input = SolveInput {
        prior: start,
        sigma: PoseSigma::default(),
        control: &[],
        skyline: points,
        panorama: Some(pano),
    };
    let opts = SolveOptions {
        yaw_search_deg: YAW_SEARCH_DEG,
        ..SolveOptions::default()
    };
    let (solved, secs) = timed(|| solve(&input, None, &opts));
    let (o, g) = (solved.camera.orientation, gt_cam.orientation);
    SolveRes {
        yaw_err: wrap_deg(o.yaw - g.yaw),
        pitch_err: wrap_deg(o.pitch - g.pitch),
        roll_err: wrap_deg(o.roll - g.roll),
        misfit_px: skyline_misfit(&solved.camera, pano, gt_sky).map_or(f64::NAN, |m| m.0),
        ms: secs * 1e3,
    }
}

/// How the detector's skyline compares with the depth-map skyline of one sample.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DetMetrics {
    /// Median and 90th-percentile |Δrow| over columns where both exist (≥ 20 of them).
    pub median_px: Option<f64>,
    pub p90_px: Option<f64>,
    /// Mean |Δrow| over matched columns (≥ 20 of them).
    pub mean_px: Option<f64>,
    /// Mean |Δrow| over every GT column, with gaps in the detected line filled by linear
    /// interpolation (held flat past its ends): the published per-image "mean column
    /// error", which scores a detector that outputs a row in every column. None when
    /// nothing was detected.
    pub filled_mean_px: Option<f64>,
    /// Median signed error (detected − depth, px; positive = too low) over matched columns
    /// within 20 px, i.e. the localisation bias where the right boundary was found.
    pub bias_px: Option<f64>,
    /// Columns with a depth-map skyline.
    pub gt_cols: usize,
    /// Columns with a detected row.
    pub det_cols: usize,
    /// Columns where both exist.
    pub matched: usize,
    /// Matched columns within 5 px.
    pub within5: usize,
    /// Detected columns where the depth map has no skyline (all terrain or all sky).
    pub false_cols: usize,
    /// Detector run time.
    pub ms: f64,
}

impl DetMetrics {
    pub fn new(det: &[Option<f64>], gt: &[Option<f64>]) -> Self {
        let (mut d, mut signed) = (Vec::new(), Vec::new());
        let mut m = DetMetrics::default();
        for (a, b) in det.iter().zip(gt) {
            m.gt_cols += usize::from(b.is_some());
            m.det_cols += usize::from(a.is_some());
            match (a, b) {
                (Some(a), Some(b)) => {
                    d.push((a - b).abs());
                    if (a - b).abs() <= 20.0 {
                        signed.push(a - b);
                    }
                }
                (Some(_), None) => m.false_cols += 1,
                _ => {}
            }
        }
        m.matched = d.len();
        if let Some(filled) = fill_gaps(det) {
            let e: Vec<f64> = filled
                .iter()
                .zip(gt)
                .filter_map(|(a, b)| b.map(|b| (a - b).abs()))
                .collect();
            if !e.is_empty() {
                m.filled_mean_px = Some(e.iter().sum::<f64>() / e.len() as f64);
            }
        }
        m.within5 = d.iter().filter(|&&v| v <= 5.0).count();
        if signed.len() >= 20 {
            signed.sort_by(f64::total_cmp);
            m.bias_px = Some(signed[signed.len() / 2]);
        }
        if d.len() >= 20 {
            m.mean_px = Some(d.iter().sum::<f64>() / d.len() as f64);
            d.sort_by(f64::total_cmp);
            m.median_px = Some(d[d.len() / 2]);
            m.p90_px = Some(percentile(&d, 0.9));
        }
        m
    }
}

/// `rows` with every gap linearly interpolated, held flat past the first and last known
/// rows; None when no row is known.
fn fill_gaps(rows: &[Option<f64>]) -> Option<Vec<f64>> {
    let known: Vec<(usize, f64)> = rows
        .iter()
        .enumerate()
        .filter_map(|(x, r)| r.map(|r| (x, r)))
        .collect();
    let (&first, &last) = (known.first()?, known.last()?);
    let mut out = vec![first.1; rows.len()];
    out[last.0..].fill(last.1);
    for w in known.windows(2) {
        let ((x0, r0), (x1, r1)) = (w[0], w[1]);
        for (x, o) in out.iter_mut().enumerate().take(x1 + 1).skip(x0) {
            *o = r0 + (r1 - r0) * (x - x0) as f64 / (x1 - x0) as f64;
        }
    }
    Some(out)
}

/// One CSV row: everything measured for a sample, or why it failed.
#[derive(Debug, Clone, Default)]
pub struct Row {
    pub id: String,
    pub heldout: bool,
    pub manual: bool,
    pub fov_deg: f64,
    pub width: usize,
    pub height: usize,
    pub terrain_px: Option<f64>,
    /// Skyline-only, skyline-only from a 50 m offset, detector skyline.
    pub solves: [Option<SolveRes>; 3],
    pub det: Option<DetMetrics>,
    pub failure: String,
}

const SOLVE_NAMES: [&str; 3] = ["skyline", "skyline_offset", "detector"];

/// Below this GT misfit (px) the GT pose fits our DEM, so the depth skyline is a fair target.
const GOOD_TERRAIN_PX: f64 = 5.0;

/// Selects the rows of one summary group.
type RowFilter = fn(&Row) -> bool;

/// Skyline points `[x, y]` of every `step`-th known column.
fn skyline_points(rows: &[Option<f64>], step: usize) -> Vec<[f64; 2]> {
    rows.iter()
        .enumerate()
        .step_by(step)
        .filter_map(|(x, r)| r.map(|r| [x as f64 + 0.5, r]))
        .collect()
}

/// Loads the sample's photo resized to the depth map's resolution.
fn photo_at(dir: &Path, width: usize, height: usize) -> Res<image::RgbImage> {
    // Samples name the photo either way.
    let path = dir.join("photo.jpeg");
    let path = if path.exists() {
        path
    } else {
        dir.join("photo.jpg")
    };
    Ok(image::imageops::resize(
        &load_photo(&path)?,
        width as u32,
        height as u32,
        image::imageops::FilterType::Triangle,
    ))
}

/// Detects the photo's skyline as the web page does (including its jump rejection);
/// returns it and the time taken (s).
fn detect_on(photo: &image::RgbImage, opts: &DetectOptions) -> (Skyline, f64) {
    let r = ImageRef {
        width: photo.width(),
        height: photo.height(),
        format: PixelFormat::Rgb8,
        data: photo.as_raw(),
    };
    let (w, h) = (photo.width() as usize, photo.height() as f64);
    timed(|| {
        let mut sky = detect_skyline(&r, opts);
        sky.reject_jumps((w / 64).max(5), 0.03 * h);
        sky
    })
}

/// Draws the depth skyline (green) and the detected one (red, brighter = more confident).
fn write_overlay(
    photo: &image::RgbImage,
    det: &Skyline,
    gt: &[Option<f64>],
    path: &Path,
) -> Res<()> {
    let mut img = photo.clone();
    let h = img.height() as i64;
    let mut dot = |x: usize, y: f64, c: [u8; 3]| {
        let y = y.round() as i64;
        for yy in (y - 1).max(0)..(y + 1).min(h) {
            img.put_pixel(x as u32, yy as u32, image::Rgb(c));
        }
    };
    for (x, g) in gt.iter().enumerate() {
        if let Some(g) = g {
            dot(x, *g, [0, 255, 0]);
        }
    }
    for (x, (r, c)) in det.rows.iter().zip(&det.confidence).enumerate() {
        if let Some(r) = r {
            dot(x, *r, [255, (255.0 * (1.0 - c)) as u8, 0]);
        }
    }
    img.save(path)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(())
}

/// Per-sample options shared by the parallel evaluation.
struct EvalCtx<'a> {
    terrain: Option<&'a Terrain>,
    detector_only: bool,
    prior_terrain_px: Option<&'a std::collections::HashMap<String, Option<f64>>>,
    debug_dir: Option<&'a Path>,
    detect: DetectOptions,
}

/// Fills `row` for one sample; an error leaves whatever was measured so far.
fn eval_sample(ctx: &EvalCtx, dir: &Path, row: &mut Row) -> Res<()> {
    let s = Sample::load(dir)?;
    let (w, h) = (s.depth.width, s.depth.height);
    row.manual = s.info.manual;
    row.fov_deg = s.info.pose.fov.to_degrees();
    (row.width, row.height) = (w, h);

    let gt_sky = depth_skyline(&s.depth);
    let gt_pts = skyline_points(&gt_sky, SKYLINE_STEP);
    if gt_pts.len() < 20 {
        return Err("depth map has no usable skyline".into());
    }

    let photo = photo_at(&s.dir, w, h)?;
    let (det, secs) = detect_on(&photo, &ctx.detect);
    row.det = Some(DetMetrics {
        ms: secs * 1e3,
        ..DetMetrics::new(&det.rows, &gt_sky)
    });
    if let Some(d) = ctx.debug_dir {
        write_overlay(&photo, &det, &gt_sky, &d.join(format!("{}.jpg", s.id)))?;
    }

    if let Some(prior) = ctx.prior_terrain_px {
        row.terrain_px = prior.get(&s.id).copied().flatten();
        if ctx.detector_only {
            return Ok(());
        }
    }
    let terrain = ctx.terrain.ok_or("no DEM loaded")?;
    let gt = gt_camera(&s.info.pose, &GEOPOSE3K, w, h);
    let p = perturbation(&s.id);
    let start = start_camera(terrain, &gt, &p, false);

    // One panorama serves the GT misfit and both solves at the GT position.
    let pano = panorama_for(terrain, &start);
    row.terrain_px = Some(
        skyline_misfit(&gt, &pano, &gt_sky)
            .ok_or("too few skyline columns match at the GT camera (outside the DEM, or the GT pose does not follow the convention)")?
            .0,
    );
    if ctx.detector_only {
        return Ok(());
    }
    let start_off = start_camera(terrain, &gt, &p, true);
    row.solves[0] = Some(solve_from(&start, &pano, &gt_pts, &gt, &gt_sky));
    let pano_off = panorama_for(terrain, &start_off);
    row.solves[1] = Some(solve_from(&start_off, &pano_off, &gt_pts, &gt, &gt_sky));

    let det_pts = skyline_points(&det.rows, SKYLINE_STEP);
    if det_pts.len() < 20 || row.det.is_none_or(|d| d.median_px.is_none()) {
        return Err("detector found no usable skyline".into());
    }
    row.solves[2] = Some(solve_from(&start, &pano, &det_pts, &gt, &gt_sky));
    Ok(())
}

const DET_FIELDS: [&str; 11] = [
    "detector_vs_depth_px",
    "detector_mean_px",
    "detector_filled_mean_px",
    "detector_p90_px",
    "detector_bias_px",
    "detector_gt_cols",
    "detector_cols",
    "detector_matched",
    "detector_within5",
    "detector_false_cols",
    "detector_ms",
];

fn csv_header() -> String {
    let mut h = "id,heldout,manual,fov_deg,width,height,terrain_px".to_string();
    for n in SOLVE_NAMES {
        for f in ["yaw_err", "pitch_err", "roll_err", "misfit_px", "ms"] {
            h += &format!(",{n}_{f}");
        }
    }
    for f in DET_FIELDS {
        h += &format!(",{f}");
    }
    h + ",failure"
}

fn csv_line(r: &Row) -> String {
    let num = |v: Option<f64>, prec: usize| v.map_or(String::new(), |v| format!("{v:.prec$}"));
    let mut l = format!(
        "{},{},{},{:.3},{},{},{}",
        r.id.replace(',', ";"),
        r.heldout,
        r.manual,
        r.fov_deg,
        r.width,
        r.height,
        num(r.terrain_px, 3)
    );
    for s in &r.solves {
        for (v, prec) in [
            (s.map(|s| s.yaw_err), 3),
            (s.map(|s| s.pitch_err), 3),
            (s.map(|s| s.roll_err), 3),
            (s.map(|s| s.misfit_px), 3),
            (s.map(|s| s.ms), 0),
        ] {
            l += &format!(",{}", num(v, prec));
        }
    }
    let d = r.det;
    let count = |f: fn(&DetMetrics) -> usize| d.as_ref().map(|d| f(d) as f64);
    for (v, prec) in [
        (d.and_then(|d| d.median_px), 3),
        (d.and_then(|d| d.mean_px), 3),
        (d.and_then(|d| d.filled_mean_px), 3),
        (d.and_then(|d| d.p90_px), 3),
        (d.and_then(|d| d.bias_px), 3),
        (count(|d| d.gt_cols), 0),
        (count(|d| d.det_cols), 0),
        (count(|d| d.matched), 0),
        (count(|d| d.within5), 0),
        (count(|d| d.false_cols), 0),
        (d.map(|d| d.ms), 1),
    ] {
        l += &format!(",{}", num(v, prec));
    }
    l += &format!(",{}", r.failure.replace([',', '\n'], ";"));
    l
}

/// `terrain_px` per sample id from an earlier evaluation CSV.
fn read_terrain_px(path: &Path) -> Res<std::collections::HashMap<String, Option<f64>>> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().ok_or("empty CSV")?.split(',').collect();
    let col = |name: &str| {
        header
            .iter()
            .position(|h| *h == name)
            .ok_or(format!("{}: no {name} column", path.display()))
    };
    let (id, tp) = (col("id")?, col("terrain_px")?);
    Ok(lines
        .map(|l| {
            let f: Vec<&str> = l.split(',').collect();
            (f[id].to_string(), f[tp].parse().ok())
        })
        .collect())
}

/// The `q`-quantile (0..=1) of an ascending-sorted slice, nearest rank.
fn percentile(sorted: &[f64], q: f64) -> f64 {
    sorted[((sorted.len() - 1) as f64 * q).round() as usize]
}

/// Share (%) of `v` at or below `limit`.
fn pct_within(v: &[f64], limit: f64) -> f64 {
    100.0 * v.iter().filter(|&&x| x <= limit).count() as f64 / v.len() as f64
}

/// One summary line: n, median / p90 and % within 0.5°, 1°, 2° of |errors|.
fn error_stats(name: &str, errs: &[f64]) -> String {
    let mut a: Vec<f64> = errs.iter().map(|e| e.abs()).collect();
    a.sort_by(f64::total_cmp);
    format!(
        "{name}: median {:6.2}  p90 {:6.2}  within 0.5/1/2 deg: {:3.0}% {:3.0}% {:3.0}%",
        percentile(&a, 0.5),
        percentile(&a, 0.9),
        pct_within(&a, 0.5),
        pct_within(&a, 1.0),
        pct_within(&a, 2.0)
    )
}

/// Detector summary over `rows`: per-sample median |Δrow| quantiles (samples without
/// ≥ 20 matched columns count as failures, worst), pooled column shares, timing.
fn detector_summary(rows: &[&Row]) -> String {
    let dets: Vec<DetMetrics> = rows.iter().filter_map(|r| r.det).collect();
    if dets.is_empty() {
        return "n 0".into();
    }
    let mut med: Vec<f64> = dets
        .iter()
        .map(|d| d.median_px.unwrap_or(f64::INFINITY))
        .collect();
    med.sort_by(f64::total_cmp);
    let sum = |f: fn(&DetMetrics) -> usize| dets.iter().map(f).sum::<usize>() as f64;
    let (gt, det, matched, within5, false_cols) = (
        sum(|d| d.gt_cols),
        sum(|d| d.det_cols),
        sum(|d| d.matched),
        sum(|d| d.within5),
        sum(|d| d.false_cols),
    );
    let mut ms: Vec<f64> = dets.iter().map(|d| d.ms).collect();
    ms.sort_by(f64::total_cmp);
    let mut bias: Vec<f64> = dets.iter().filter_map(|d| d.bias_px).collect();
    bias.sort_by(f64::total_cmp);
    let bias = if bias.is_empty() {
        f64::NAN
    } else {
        percentile(&bias, 0.5)
    };
    let filled: Vec<f64> = dets.iter().filter_map(|d| d.filled_mean_px).collect();
    let paper = if filled.is_empty() {
        f64::NAN
    } else {
        filled.iter().sum::<f64>() / filled.len() as f64
    };
    format!(
        "n {} (no skyline {})  mean column error (published metric) {paper:.1} px over {}  |Δrow| median/p75/p90 {:.1}/{:.1}/{:.1} px  \
         within 5 px: {:.1}% of matched, {:.1}% of GT cols  coverage {:.1}%  \
         false cols {:.1}% of detected  bias {bias:+.1} px  detect ms median {:.0} max {:.0}",
        dets.len(),
        med.iter().filter(|v| v.is_infinite()).count(),
        filled.len(),
        percentile(&med, 0.5),
        percentile(&med, 0.75),
        percentile(&med, 0.9),
        100.0 * within5 / matched.max(1.0),
        100.0 * within5 / gt.max(1.0),
        100.0 * matched / gt.max(1.0),
        100.0 * false_cols / det.max(1.0),
        percentile(&ms, 0.5),
        percentile(&ms, 1.0),
    )
}

fn print_summary(rows: &[Row]) {
    let failed: Vec<&Row> = rows.iter().filter(|r| !r.failure.is_empty()).collect();
    println!(
        "\n{} samples, {} with a failure (partial results are still counted)",
        rows.len(),
        failed.len()
    );
    for r in &failed {
        println!("  {}: {}", r.id, r.failure);
    }
    let mut t: Vec<f64> = rows.iter().filter_map(|r| r.terrain_px).collect();
    if !t.is_empty() {
        t.sort_by(f64::total_cmp);
        println!(
            "terrain_px at GT: median {:.2} px (n {})",
            percentile(&t, 0.5),
            t.len()
        );
    }
    let good = |r: &Row| r.terrain_px.is_some_and(|t| t < GOOD_TERRAIN_PX);
    println!("\ndetector vs depth skyline:");
    for (label, sel) in [
        (
            "terrain_px<5",
            rows.iter().filter(|r| good(r)).collect::<Vec<_>>(),
        ),
        ("all", rows.iter().collect()),
    ] {
        println!("  {label:12} {}", detector_summary(&sel));
    }
    for (k, name) in SOLVE_NAMES.iter().enumerate() {
        let groups: [(&str, RowFilter); 4] = [
            ("MANUAL", |r| r.manual),
            ("AUTO", |r| !r.manual),
            ("all", |_| true),
            ("t_px<5", |r| {
                r.terrain_px.is_some_and(|t| t < GOOD_TERRAIN_PX)
            }),
        ];
        if rows.iter().all(|r| r.solves[k].is_none()) {
            continue;
        }
        println!("\n{name}:");
        for (label, keep) in groups {
            let sel: Vec<SolveRes> = rows
                .iter()
                .filter(|r| keep(r))
                .filter_map(|r| r.solves[k])
                .collect();
            if sel.is_empty() {
                println!("  {label:6} n 0");
                continue;
            }
            let yaw: Vec<f64> = sel.iter().map(|s| s.yaw_err).collect();
            let pitch: Vec<f64> = sel.iter().map(|s| s.pitch_err).collect();
            println!("  {label:6} n {}", sel.len());
            println!("    {}", error_stats("|yaw|  ", &yaw));
            println!("    {}", error_stats("|pitch|", &pitch));
        }
    }
}

fn evaluate(a: &Args) -> Res<()> {
    let prior = a
        .terrain_px_from
        .as_deref()
        .map(read_terrain_px)
        .transpose()?;
    // With every terrain_px known up front, a detector-only run needs no DEM.
    let terrain = if a.detector_only && prior.is_some() {
        None
    } else {
        Some(a.terrain.load()?)
    };
    if let Some(d) = &a.debug_dir {
        std::fs::create_dir_all(d)?;
    }
    let ctx = EvalCtx {
        terrain: terrain.as_deref(),
        detector_only: a.detector_only,
        prior_terrain_px: prior.as_ref(),
        debug_dir: a.debug_dir.as_deref(),
        detect: DetectOptions::default().with_overrides(&a.detect_opts)?,
    };
    let dirs = sample_dirs(&a.data, a.limit, a.split)?;
    let done = AtomicUsize::new(0);
    let rows: Vec<Row> = dirs
        .par_iter()
        .map(|dir| {
            let id = dir.file_name().unwrap().to_string_lossy().into_owned();
            let mut row = Row {
                heldout: is_heldout(&id),
                id,
                ..Row::default()
            };
            if let Err(e) = eval_sample(&ctx, dir, &mut row) {
                row.failure = e.to_string();
            }
            let n = done.fetch_add(1, Ordering::Relaxed) + 1;
            if n.is_multiple_of(25) || n == dirs.len() {
                eprintln!("evaluated {n}/{}", dirs.len());
            }
            row
        })
        .collect();

    let mut csv = csv_header() + "\n";
    for r in &rows {
        csv += &csv_line(r);
        csv.push('\n');
    }
    std::fs::write(&a.out, csv).map_err(|e| format!("{}: {e}", a.out.display()))?;
    println!("wrote {}", a.out.display());
    print_summary(&rows);
    Ok(())
}

pub fn run(a: Args) -> Res<()> {
    if a.discover {
        return discover(&a);
    }
    evaluate(&a)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn info_blocks_parse() {
        let i =
            parse_info("MANUAL\n-0.27 0.24 0.01\n46.2\n10.1\n439.5\n0.55\n46.3\n10.2\n440\n0.56\n")
                .unwrap();
        assert!(i.manual);
        assert_eq!(i.pose.ypr, [-0.27, 0.24, 0.01]);
        assert_eq!((i.pose.lat, i.pose.lon, i.pose.fov), (46.2, 10.1, 0.55));
        let p2 = i.pose2.unwrap();
        assert_eq!((p2.lat, p2.elevation, p2.fov), (46.3, 440.0, 0.56));
        assert!(parse_info("AUTO\n1 2 3\n").is_err());
    }

    #[test]
    fn pfm_rows_are_flipped_to_top_down() {
        // 2x2, little-endian, file rows bottom-up: [1, 2] then [3, 4].
        let mut b = b"Pf\n2 2\n-1.0\n".to_vec();
        for v in [1f32, 2.0, 3.0, 4.0] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        let d = parse_pfm(&b).unwrap();
        assert_eq!(d.data, vec![3.0, 4.0, 1.0, 2.0]);
        assert!(parse_pfm(&b[..b.len() - 1]).is_err());
    }

    #[test]
    fn skyline_is_top_of_first_terrain_pixel() {
        let sky = -1.0;
        #[rustfmt::skip]
        let data = vec![
            sky, sky,  5.0,
            sky, 9.0,  5.0,
            7.0, 9.0,  5.0,
        ];
        let d = Depth {
            width: 3,
            height: 3,
            data,
        };
        assert_eq!(depth_skyline(&d), vec![Some(2.0), Some(1.0), None]);
    }

    #[test]
    fn perturbation_is_deterministic_and_in_range() {
        assert_eq!(perturbation("a"), perturbation("a"));
        assert_ne!(perturbation("a"), perturbation("b"));
        for id in ["a", "b", "c", "d", "e", "f"] {
            let p = perturbation(id);
            assert!((10.0..30.0).contains(&p.yaw_deg.abs()));
            assert!(p.pitch_deg.abs() < 4.0 && p.roll_deg.abs() < 2.0);
            assert!((p.east_m.hypot(p.north_m) - OFFSET_M).abs() < 1e-9);
        }
    }

    #[test]
    fn angle_wrap_and_summary_stats() {
        assert_eq!(wrap_deg(190.0), -170.0);
        assert_eq!(wrap_deg(-181.0), 179.0);
        let v = [0.0, 1.0, 2.0, 3.0, 4.0];
        assert_eq!(percentile(&v, 0.5), 2.0);
        assert_eq!(percentile(&v, 0.9), 4.0);
        assert_eq!(pct_within(&v, 1.0), 40.0);
        let s = error_stats("yaw", &[-0.4, 0.9, -1.5, 3.0]);
        assert!(s.contains("25%  50%  75%"), "{s}");
    }

    #[test]
    fn detector_metrics_count_columns() {
        let mut det = vec![Some(10.0); 30];
        let mut gt = vec![Some(12.0); 30];
        det[0] = Some(20.0);
        let m = DetMetrics::new(&det, &gt);
        assert_eq!(m.median_px, Some(2.0));
        assert_eq!(m.mean_px, Some((29.0 * 2.0 + 8.0) / 30.0));
        assert_eq!(m.filled_mean_px, m.mean_px);
        assert_eq!(
            (m.gt_cols, m.det_cols, m.matched, m.within5),
            (30, 30, 30, 29)
        );
        gt[..15].fill(None);
        det[20..].fill(None);
        let m = DetMetrics::new(&det, &gt);
        assert_eq!(m.median_px, None, "only 5 matched columns");
        assert_eq!((m.matched, m.false_cols), (5, 15));
        // Detected 10 at x 15..20, nothing after: held flat, so every GT column errs 2.
        assert_eq!(m.filled_mean_px, Some(2.0));
    }

    #[test]
    fn gaps_fill_linearly_and_hold_flat_at_the_ends() {
        let r = [None, Some(0.0), None, None, Some(3.0), None];
        assert_eq!(fill_gaps(&r), Some(vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0]));
        assert_eq!(fill_gaps(&[None, None]), None);
    }

    #[test]
    fn heldout_split_is_about_a_fifth() {
        let n = (0..1000)
            .filter(|i| is_heldout(&format!("sample{i}")))
            .count();
        assert!((150..250).contains(&n), "{n}");
    }
}
