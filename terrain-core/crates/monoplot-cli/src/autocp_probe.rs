//! Automatic control points ([`monoplot::autocp`], docs/experiments/autocp.md) on the
//! gp-ground cases:
//!
//! - bench methods `combo-autocp` (combo, then detect → solve rounds with points from the
//!   photo's edges), `combo-autocp-oracle` (edges from the GeoPose3K depth map: an upper
//!   bound that reads the truth), and `combo-refine` (the same rounds without points, the
//!   control);
//! - `autocp-probe`: per case, from a start (combo's estimate, or the truth moved 40–400 m
//!   with the yaw re-fitted to the skyline there), detection quality against the truth
//!   (reprojection error at the true camera, 3D error against the depth map) and the
//!   refined pose with and without the points. Only aggregate numbers are written.

use crate::bench_pose::{self, offset_point, score_camera, Case, Estimate, Method, Problem};
use crate::common::Res;
use crate::geopose3k::{gt_camera, photo_at, Sample, SplitMix, GEOPOSE3K};
use clap::Args as ClapArgs;
use monoplot::autocp::{
    detect_control_points, refine_with_autocp, AutoControlPoint, AutoCpOptions, EdgeMap, RefineOptions,
};
use monoplot::horizon::{camera_sector, HorizonOptions, Panorama};
use monoplot::solve::{solve, SolveInput};
use monoplot::{Camera, Orientation, PoseSigma, PositionMode, SolveOptions};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::time::Instant;
use terrain::Terrain;

/// Edge map of the sample's photo at the depth map's size (the cameras' pixel grid).
///
/// The environment variable `AUTOCP_PHOTO_EDGES` picks the source (experiment hook):
/// unset or `grad` = luma gradient (1.5 px blur), `grad:<sigma>` = luma gradient with that
/// blur, `ridge:<dir>` = a precomputed learned edge probability map `<dir>/<case>.f32`
/// (e.g. PiDiNet), `depth:<dir>` = the log of a precomputed monocular relative disparity map
/// (e.g. Depth Anything V2), treated like the oracle's log distance. A `.f32` file is
/// `u32 width, u32 height` (little endian) then `width × height` f32, row-major.
pub fn photo_edges(dir: &Path, w: usize, h: usize) -> Res<EdgeMap> {
    let spec = std::env::var("AUTOCP_PHOTO_EDGES").unwrap_or_else(|_| "grad".into());
    let (kind, arg) = spec.split_once(':').unwrap_or((spec.as_str(), ""));
    let load = || -> Res<Vec<f32>> {
        let id = dir.file_name().ok_or("photo dir has no name")?.to_string_lossy();
        let path = Path::new(arg).join(format!("{id}.f32"));
        let b = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let dim = |i: usize| u32::from_le_bytes(b[i..i + 4].try_into().unwrap()) as usize;
        let (sw, sh) = (dim(0), dim(4));
        if b.len() != 8 + 4 * sw * sh {
            return Err(format!("{}: bad size", path.display()).into());
        }
        let v: Vec<f32> = b[8..].chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        Ok(EdgeMap::resample(sw, sh, &v, w, h))
    };
    match kind {
        "grad" => {
            let sigma = if arg.is_empty() { 1.5 } else { arg.parse().map_err(|_| "bad grad sigma")? };
            let img = photo_at(dir, w, h)?;
            Ok(EdgeMap::from_rgb_blur(w, h, img.as_raw(), sigma))
        }
        "ridge" => Ok(EdgeMap::from_ridge(w, h, &load()?, 1.0, 0.95)),
        "depth" => {
            let d = load()?;
            let floor = d.iter().copied().fold(0f32, f32::max) * 1e-3;
            let field: Vec<f32> = d.iter().map(|&v| v.max(floor).max(1e-12).ln()).collect();
            Ok(EdgeMap::from_field(w, h, &field, 1.0, 0.95, None))
        }
        _ => Err(format!("AUTOCP_PHOTO_EDGES: unknown source {spec}").into()),
    }
}

/// Sky in the depth map is replaced by this distance (m).
const SKY_M: f32 = 300_000.0;

/// Oracle edge map: the gradient of log distance in the GeoPose3K depth map. Occlusion
/// edges (a depth ratio of 1.15 or more across a pixel) get full strength.
pub fn oracle_edges(dir: &Path) -> Res<EdgeMap> {
    let s = Sample::load(dir)?;
    let d = &s.depth;
    let field: Vec<f32> = d
        .data
        .iter()
        .map(|&v| if v.is_finite() && v > 0.0 { v.ln() } else { SKY_M.ln() })
        .collect();
    // A step of ln 1.15 gives a Sobel response of about 4 × 0.14 ≈ 0.56.
    Ok(EdgeMap::from_field(d.width, d.height, &field, 0.7, 0.95, Some(0.5)))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeSource {
    Photo,
    Oracle,
    /// No points: the refinement rounds with the skyline only.
    Off,
}

fn edges_for(src: EdgeSource, p: &Problem) -> Result<Option<EdgeMap>, String> {
    let dir = p.photo_dir.as_ref().ok_or("autocp needs a gp-ground case (photo)")?;
    let (w, h) = (p.prior.width as usize, p.prior.height as usize);
    match src {
        EdgeSource::Photo => photo_edges(dir, w, h).map(Some).map_err(|e| e.to_string()),
        EdgeSource::Oracle => oracle_edges(dir).map(Some).map_err(|e| e.to_string()),
        EdgeSource::Off => Ok(None),
    }
}

/// Runs the refinement from `start`; `None` edges = skyline only.
fn refine(
    p: &Problem,
    terrain: &Terrain,
    start: &Camera,
    edges: Option<&EdgeMap>,
    detect: AutoCpOptions,
) -> (Camera, Vec<AutoControlPoint>) {
    let opts = RefineOptions {
        use_points: edges.is_some(),
        detect,
        ..RefineOptions::default()
    };
    let dummy;
    let e = match edges {
        Some(e) => e,
        None => {
            dummy = EdgeMap::from_field(1, 1, &[0.0], 0.0, 0.5, Some(1.0));
            &dummy
        }
    };
    let r = refine_with_autocp(e, terrain, start, &p.skyline, &opts);
    (r.solved.camera, r.points)
}

/// `combo` followed by detect → solve rounds.
pub struct ComboAutoCp {
    pub name: &'static str,
    pub source: EdgeSource,
}

impl Method for ComboAutoCp {
    fn name(&self) -> &'static str {
        self.name
    }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        let combo = bench_pose::method_by_name("combo").unwrap().run(p, terrain)?;
        let edges = edges_for(self.source, p)?;
        let (camera, points) = refine(p, terrain, &combo.camera, edges.as_ref(), AutoCpOptions::default());
        Ok(Estimate {
            camera,
            score_px: Some(points.len() as f64),
            places: Vec::new(),
            picked: None,
            sigma: None,
        })
    }
}

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub bench: bench_pose::Args,
    /// Start estimate: `combo` (its answer), `perturbed` (the truth moved 40–400 m, yaw
    /// re-fitted to the skyline there) or `truth` (the alignment floor of the detector).
    #[arg(long, default_value = "perturbed")]
    pub start: String,
    /// CSV output (default: <out-dir>/<suite>-autocp-probe-<start>.csv).
    #[arg(long)]
    pub csv: Option<PathBuf>,
    /// Match each segment on its own (ratio test) instead of hypothesise-and-verify.
    #[arg(long)]
    pub independent: bool,
    /// Only compare the photo edge map with the oracle (recall / precision within 2 px),
    /// no detection or refinement.
    #[arg(long)]
    pub edges_only: bool,
    /// Detection only (inlier rates): skip both refinements (their columns are NaN).
    #[arg(long)]
    pub no_refine: bool,
    /// Skip the oracle source (its rows do not depend on the photo edge map).
    #[arg(long)]
    pub photo_only: bool,
}

/// `--edges-only`: mean recall and precision of the photo edge map against the oracle.
fn edge_agreement(cases: &[Case]) -> Res<()> {
    let (mut r, mut p, mut n) = (0.0, 0.0, 0usize);
    for c in cases {
        let dir = c.problem.photo_dir.clone().ok_or("autocp-probe needs gp-ground")?;
        let oracle = oracle_edges(&dir)?;
        let photo = photo_edges(&dir, oracle.width, oracle.height)?;
        let (cr, cp) = photo.agreement(&oracle, 2);
        if cr.is_finite() && cp.is_finite() {
            r += cr;
            p += cp;
            n += 1;
        }
    }
    println!(
        "edges {}: n {n}, recall {:.3}, precision {:.3}",
        std::env::var("AUTOCP_PHOTO_EDGES").unwrap_or_else(|_| "grad".into()),
        r / n as f64,
        p / n as f64
    );
    Ok(())
}

/// A start 40–400 m (log-uniform) from the truth in a random direction, at eye height above
/// the DEM, with the orientation re-fitted to the skyline there (position fixed) from a yaw
/// 0.5–2° off: the kind of wrong-but-fitting pose a skyline search returns.
pub(crate) fn perturbed_start(c: &Case, terrain: &Terrain) -> Option<(Camera, f64)> {
    let mut r = SplitMix::new(&format!("autocp-{}", c.id));
    let dist = 40.0 * 10f64.powf(r.unit());
    let dir = std::f64::consts::TAU * r.unit();
    let sign = if r.unit() < 0.5 { -1.0 } else { 1.0 };
    let dyaw = sign * (0.5 + 1.5 * r.unit());
    let t = &c.truth.camera;
    let pos = offset_point(terrain, t.position, dist, dir, bench_pose::PRIOR_AGL_M)?;
    let o = t.orientation;
    let cam = t.with_pose(pos, Orientation::new(o.yaw + dyaw, o.pitch, o.roll));
    let opts = HorizonOptions {
        sector: camera_sector(&cam, 6f64.to_radians()),
        ..HorizonOptions::default()
    };
    let pano = Panorama::render(terrain, cam.position, cam.refraction_k, &opts);
    let input = SolveInput {
        prior: &cam,
        sigma: PoseSigma::default(),
        control: &[],
        skyline: &c.problem.skyline,
        panorama: Some(&pano),
    };
    let s = solve(
        &input,
        None,
        &SolveOptions {
            position: PositionMode::Fixed,
            yaw_search_deg: 4.0,
            ..SolveOptions::default()
        },
    );
    Some((s.camera, dist))
}

/// Per-point truth errors: reprojection at the true camera (px), and 3D distance (m) from
/// the depth map's point under the pixel (GeoPose3K's camera; `NaN` for sky).
fn point_errors(c: &Case, s: &Sample, pts: &[AutoControlPoint]) -> Vec<(f64, f64)> {
    let gt = gt_camera(&s.info.pose, &GEOPOSE3K, s.depth.width, s.depth.height);
    pts.iter()
        .map(|p| {
            let reproj = c
                .truth
                .camera
                .project(p.cp.world)
                .map_or(f64::INFINITY, |q| (q[0] - p.cp.px[0]).hypot(q[1] - p.cp.px[1]));
            // A ridge pixel sits on an occlusion edge, so the depth right under it may be
            // the background: take the best match within 2 px.
            let w = gt.frame().geodetic_to_enu(p.cp.world);
            let mut e3 = f64::NAN;
            for dy in -2i64..=2 {
                for dx in -2i64..=2 {
                    let (x, y) = (p.cp.px[0] as i64 + dx, p.cp.px[1] as i64 + dy);
                    if x < 0 || y < 0 || x as usize >= s.depth.width || y as usize >= s.depth.height {
                        continue;
                    }
                    let dist = s.depth.at(x as usize, y as usize);
                    if dist.is_finite() && dist > 0.0 {
                        let dir = gt.pixel_to_enu_dir([x as f64 + 0.5, y as f64 + 0.5]);
                        let e = (w - dir * dist as f64).norm();
                        if !(e >= e3) {
                            e3 = e;
                        }
                    }
                }
            }
            (reproj, e3)
        })
        .collect()
}

const REPROJ_OK_PX: f64 = 5.0;
const E3_OK_M: f64 = 20.0;

pub fn run(a: Args) -> Res<()> {
    let terrain = a.bench.terrain.load()?;
    let cases = bench_pose::build_cases(&a.bench, &terrain)?;
    if a.edges_only {
        return edge_agreement(&cases);
    }
    let suite = bench_pose::suite_name(&a.bench);
    let detect = AutoCpOptions {
        consistent: !a.independent,
        ..AutoCpOptions::default()
    };
    let combo = bench_pose::method_by_name("combo").unwrap();
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.bench.inner_threads.max(1))
        .build()?;
    let mut csv = String::from(
        "id,offset_m,start_m,start_h_m,start_yaw_deg,source,points,ok_reproj,ok_3d,med_reproj_px,med_3d_m,skyline_points,detect_ms,\
         ref_h_m,ref_dh_m,ref_yaw_deg,ref_success,sky_h_m,sky_dh_m,sky_yaw_deg,sky_success,start_success,refine_ms\n",
    );
    for (i, c) in cases.iter().enumerate() {
        let dir = c.problem.photo_dir.clone().ok_or("autocp-probe needs gp-ground")?;
        let sample = Sample::load(&dir)?;
        let start = match a.start.as_str() {
            "combo" => combo.run(&c.problem, &terrain).ok().map(|e| (e.camera, f64::NAN)),
            "truth" => Some((c.truth.camera.clone(), 0.0)),
            _ => perturbed_start(c, &terrain),
        };
        let Some((start, _dist)) = start else {
            eprintln!("{}: no start", c.id);
            continue;
        };
        let s0 = score_camera(c, &start, &terrain);
        let agl = c.truth.agl_m;
        // Skyline-only refinement (the control), shared by both sources.
        let (sky_cam, _) = if a.no_refine {
            (start.clone(), Vec::new())
        } else {
            pool.install(|| refine(&c.problem, &terrain, &start, None, detect))
        };
        let sk = score_camera(c, &sky_cam, &terrain);
        let mut sources = vec![("photo", photo_edges(&dir, sample.depth.width, sample.depth.height)?)];
        if !a.photo_only {
            sources.push(("oracle", oracle_edges(&dir)?));
        }
        for (name, edges) in sources {
            let t = Instant::now();
            let pano = Panorama::render(&terrain, start.position, start.refraction_k, &HorizonOptions::for_camera(&start));
            let pts = detect_control_points(&edges, &terrain, &start, &pano, &detect);
            let det_ms = t.elapsed().as_secs_f64() * 1e3;
            let errs = point_errors(c, &sample, &pts);
            let ok_r = errs.iter().filter(|e| e.0 < REPROJ_OK_PX).count();
            let ok_3 = errs.iter().filter(|e| e.1 < E3_OK_M).count();
            let med = |mut v: Vec<f64>| {
                v.retain(|x| x.is_finite());
                v.sort_by(f64::total_cmp);
                v.get(v.len() / 2).copied().unwrap_or(f64::NAN)
            };
            let mr = med(errs.iter().map(|e| e.0).collect());
            let m3 = med(errs.iter().map(|e| e.1).collect());
            let nsky = pts.iter().filter(|p| p.skyline).count();
            let t = Instant::now();
            let (cam, _) = if a.no_refine {
                (start.clone(), Vec::new())
            } else {
                pool.install(|| refine(&c.problem, &terrain, &start, Some(&edges), detect))
            };
            let ref_ms = t.elapsed().as_secs_f64() * 1e3;
            let r = score_camera(c, &cam, &terrain);
            let _ = writeln!(
                csv,
                "{},{},{:.1},{:.1},{:.3},{name},{},{ok_r},{ok_3},{mr:.2},{m3:.1},{nsky},{det_ms:.0},{:.1},{:.2},{:.3},{},{:.1},{:.2},{:.3},{},{},{ref_ms:.0}",
                c.id,
                c.offset_m,
                s0.horizontal_m,
                s0.height_m,
                s0.yaw_deg,
                pts.len(),
                r.horizontal_m,
                r.height_m,
                r.yaw_deg,
                r.success(agl),
                sk.horizontal_m,
                sk.height_m,
                sk.yaw_deg,
                sk.success(agl),
                s0.success(agl),
            );
            eprintln!(
                "[{}/{}] {} {name}: start {:.0} m / {:.2}°, {} pts ({ok_r} < 5 px, {ok_3} < 20 m, med {mr:.1} px), refined {:.0} m / {:.1} m / {:.2}° vs skyline-only {:.0} m / {:.2}°",
                i + 1,
                cases.len(),
                c.id,
                s0.horizontal_m,
                s0.yaw_deg,
                pts.len(),
                r.horizontal_m,
                r.height_m,
                r.yaw_deg,
                sk.horizontal_m,
                sk.yaw_deg
            );
        }
    }
    let path = a.csv.unwrap_or_else(|| {
        a.bench
            .out_dir
            .join(format!("{suite}-autocp-probe-{}.csv", a.start))
    });
    std::fs::create_dir_all(&a.bench.out_dir)?;
    std::fs::write(&path, csv)?;
    println!("wrote {}", path.display());
    Ok(())
}
