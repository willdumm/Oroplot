//! `peaks-apex`: round 2 of docs/experiments/peak-triangulation.md on the bench-pose cases.
//! Everything here uses the truth somewhere (which summits are in view, and roughly where in
//! the image each one is), so it is a probe, not a method.
//!
//! - `--step apex`: how accurately a skyline summit's pixel is recovered from the observed
//!   skyline (bare local maximum, or a fit of the DEM silhouette around it).
//! - `--step polish`: those pixels as control points in combo's polish.
//! - `--step slide`: how far skyline bumps slide when the camera moves, summits vs others, and
//!   the E3 bearing information of patches centred on each.
//! - `--step basin`: patch fits started from wrong positions.

use crate::bench_pose::{altitude_input, combo_options, gauss, score_camera, Case};
use crate::common::{read_json, write_json, Res};
use crate::geopose3k::SplitMix;
use crate::peaks_probe::{self, e3, e3_csv, observed_row, survey, CaseInfo, Seen};
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LocalSphere, LonLatAlt};
use monoplot::anneal::{polish_from, skyline_scores, PolishPoint};
use monoplot::camera::{az_el, az_el_to_enu, CameraParams};
use monoplot::combo::search_combo;
use monoplot::horizon::{camera_sector, HorizonOptions, Panorama};
use monoplot::lm::{minimize, LmOptions};
use monoplot::peaks::{
    apex_fit, apex_local_max, az_dist, patch_silhouette, project_skyline, resect,
    ApexFit, ApexFitOptions, ResectOptions, Summit,
};
use monoplot::skyline_fast::render_skyline;
use monoplot::{Camera, ControlPoint};
use nalgebra::{DVector, Vector3};
use std::f64::consts::TAU;
use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Instant;
use terrain::Terrain;

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Apex,
    Polish,
    Slide,
    Basin,
}

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub probe: peaks_probe::Args,
    #[arg(long, value_enum)]
    pub step: Step,
    /// apex: silhouette half-widths (degrees) tried.
    #[arg(long, value_delimiter = ',', default_value = "1,2,4")]
    pub half_deg: Vec<f64>,
    /// polish: silhouette half-width (degrees).
    #[arg(long, default_value_t = 2.0)]
    pub polish_half_deg: f64,
    /// polish: factors on the apexes' σ (1 = as fitted); one set of arms each.
    #[arg(long, value_delimiter = ',', default_value = "1")]
    pub sigma_scale: Vec<f64>,
    /// polish: arms run (default all).
    #[arg(long, value_delimiter = ',')]
    pub arms: Vec<String>,
    /// polish: directory of combo's answers, written when missing.
    #[arg(long)]
    pub combo_cache: Option<PathBuf>,
    /// basin: distances (m) of the wrong start from the truth.
    #[arg(long, value_delimiter = ',', default_value = "0,100,300,1000")]
    pub basin_m: Vec<f64>,
    /// basin: patch radii (km).
    #[arg(long, value_delimiter = ',', default_value = "2,5")]
    pub basin_radii: Vec<f64>,
}

/// Azimuth bins of the silhouette templates: 0.025°, under half a pixel of the suites.
const TEMPLATE_BINS: usize = 14_400;
/// σ (px, per axis) of the jitter on the oracle bump location given to the localisers, so
/// that the true pixel itself never reaches them.
const START_JITTER_PX: f64 = 4.0;
/// Summits closer than this in the image are one bump: the most prominent is kept.
const MERGE_PX: f64 = 6.0;
/// Shift searched (px per axis) around the bump location: [`START_JITTER_PX`] and its relaxed
/// variants (`fit15`, `fitest`).
const SEARCH_PX: f64 = 16.0;
const WIDE_JITTER_PX: f64 = 15.0;
const WIDE_SEARCH_PX: f64 = 48.0;
/// Bare local maximum: half-window (px) and the σ (px) it is given as a control point.
const BARE_HALF_PX: f64 = 16.0;
const BARE_SIGMA_PX: f64 = 4.0;
/// A summit this far (px) under the template's skyline is hidden from the template's pose.
const HIDDEN_PX: f64 = 5.0;

fn horizon_at(cam: &Camera, terrain: &Terrain, bins: usize, margin_deg: f64) -> HorizonOptions {
    let p = cam.position;
    let agl = (p.alt - terrain.elevation(p.lon, p.lat).unwrap_or(p.alt)).max(0.0);
    HorizonOptions {
        bins,
        sector: camera_sector(cam, margin_deg.to_radians()),
        ..HorizonOptions::default().reach_for_height(agl)
    }
}

/// The fine skyline template seen from `cam`.
fn template_pano(cam: &Camera, terrain: &Terrain) -> Panorama {
    let h = horizon_at(cam, terrain, TEMPLATE_BINS, 10.0);
    render_skyline(terrain, cam.position, cam.refraction_k, &h)
}

/// Skyline summits of a case, one per bump (most prominent first).
fn skyline_summits(info: &CaseInfo) -> Vec<&Seen> {
    let mut out: Vec<&Seen> = Vec::new();
    for s in info.seen.iter().filter(|s| s.on_skyline) {
        if out.iter().all(|t| (t.px[0] - s.px[0]).hypot(t.px[1] - s.px[1]) > MERGE_PX) {
            out.push(s);
        }
    }
    out
}

/// The oracle bump location of summit `k` of a case: its true pixel, jittered.
fn bump_start(case: &Case, k: usize, s: &Seen, jitter_px: f64) -> [f64; 2] {
    let mut r = SplitMix::new(&format!("apex-start-{}-{k}", case.id));
    s.px.map(|v| v + jitter_px * gauss(&mut r))
}

fn sorted_sky(case: &Case) -> Vec<[f64; 2]> {
    let mut s = case.problem.skyline.clone();
    s.sort_by(|a, b| a[0].total_cmp(&b[0]));
    s
}

/// Shape fit of summit `s` with the template seen from `cam`.
fn fit_from(
    cam: &Camera,
    pano: &Panorama,
    sky: &[[f64; 2]],
    s: &Summit,
    near: [f64; 2],
    half_deg: f64,
    search_px: f64,
) -> Option<ApexFit> {
    let apex0 = cam.project(s.position())?;
    let (az, d) = az_dist(cam.position, s.position());
    let px_per_rad = cam.intrinsics.fx;
    let o = ApexFitOptions { half_px: half_deg.to_radians() * px_per_rad, search_px, ..ApexFitOptions::default() };
    // The template covers every shift tried, wherever the search starts.
    let start = (near[0] - apex0[0]).abs().min(400.0);
    let margin = (3.0 * (o.search_px + START_JITTER_PX) + 1.5 * start) / px_per_rad;
    let t = project_skyline(cam, pano, az, 1.5 * half_deg.to_radians() + margin);
    let top = t.iter().min_by(|a, b| (a[0] - apex0[0]).abs().total_cmp(&(b[0] - apex0[0]).abs()))?;
    if (top[0] - apex0[0]).abs() > 3.0 || apex0[1] - top[1] > HIDDEN_PX {
        return None;
    }
    apex_fit(sky, &t, apex0, d, near, &o)
}

/// Image direction of "up" at summit `s`.
fn image_up(cam: &Camera, s: &Summit) -> Option<[f64; 2]> {
    let p = s.position();
    let a = cam.project(p)?;
    let b = cam.project(LonLatAlt::new(p.lon, p.lat, p.alt + 100.0))?;
    let l = (b[0] - a[0]).hypot(b[1] - a[1]);
    (l > 0.0).then(|| [(b[0] - a[0]) / l, (b[1] - a[1]) / l])
}

/// `cam`'s position moved by (east, north, up) metres.
fn moved(cam: &Camera, e: f64, n: f64, u: f64) -> LonLatAlt {
    EnuFrame::new(cam.position).enu_to_geodetic(&Vector3::new(e, n, u))
}

// ---------------------------------------------------------------------------------------
// Step 1: apex location

/// Sharpness of the true silhouette at a summit: mean drop (px) at ±10 px from its top row.
fn sharpness(t: &[[f64; 3]], x: f64) -> f64 {
    let at = |x: f64| t.iter().min_by(|a, b| (a[0] - x).abs().total_cmp(&(b[0] - x).abs())).map_or(f64::NAN, |p| p[1]);
    (at(x - 10.0) + at(x + 10.0)) / 2.0 - at(x)
}

fn apex_step(a: &Args, case: &Case, info: &CaseInfo, terrain: &Terrain, csv: &mut String) {
    let truth = &case.truth.camera;
    let sky = sorted_sky(case);
    let pano = template_pano(truth, terrain);
    // A template from 100 m away (random direction) and 20 m off in height.
    let mut r = SplitMix::new(&format!("apex-off-{}", case.id));
    let dir = r.unit() * TAU;
    let q = moved(truth, 100.0 * dir.sin(), 100.0 * dir.cos(), 20.0);
    let ground = terrain.elevation(q.lon, q.lat).unwrap_or(q.alt - 2.0);
    let off = truth.with_pose(LonLatAlt::new(q.lon, q.lat, q.alt.max(ground + 1.6)), truth.orientation);
    let pano_off = template_pano(&off, terrain);
    for (k, s) in skyline_summits(info).into_iter().enumerate() {
        let near = bump_start(case, k, s, START_JITTER_PX);
        let (az, _) = az_dist(truth.position, s.summit.position());
        let t = project_skyline(truth, &pano, az, 0.05);
        let sharp = sharpness(&t, s.px[0]);
        let mut row = |loc: &str, v: Option<([f64; 2], f64, f64)>| {
            let (px, sx, sy) = v.unwrap_or(([f64::NAN; 2], f64::NAN, f64::NAN));
            writeln!(
                csv,
                "{},{k},{:.1},{:.3},{:.1},{:.2},{loc},{:.3},{:.3},{:.3},{:.3}",
                case.id,
                case.truth.agl_m,
                s.dist_m / 1e3,
                s.summit.prominence,
                sharp,
                px[0] - s.px[0],
                px[1] - s.px[1],
                sx,
                sy
            )
            .unwrap();
        };
        let up = image_up(&case.problem.prior, &s.summit).unwrap_or([0.0, -1.0]);
        row("bare", apex_local_max(&sky, up, near, BARE_HALF_PX).map(|p| (p, BARE_SIGMA_PX, BARE_SIGMA_PX)));
        // The local maximum of the noise-free full-resolution skyline: the summit's own bias.
        let dense: Vec<[f64; 2]> = t.iter().map(|p| [p[0], p[1]]).collect();
        let up_true = image_up(truth, &s.summit).unwrap_or([0.0, -1.0]);
        row("bare-noisefree", apex_local_max(&dense, up_true, s.px, BARE_HALF_PX).map(|p| (p, 0.0, 0.0)));
        row("start", Some((near, START_JITTER_PX, START_JITTER_PX)));
        for &h in &a.half_deg {
            let cov = |f: ApexFit| (f.px, f.cov[0][0].sqrt(), f.cov[1][1].sqrt());
            row(&format!("fit{h}-truth"), fit_from(truth, &pano, &sky, &s.summit, near, h, SEARCH_PX).map(cov));
            row(&format!("fit{h}-off100"), fit_from(&off, &pano_off, &sky, &s.summit, near, h, SEARCH_PX).map(cov));
        }
    }
}

// ---------------------------------------------------------------------------------------
// Step 2: apexes as control points in combo's polish

/// Polish arms. `rounds` adds no points; `true05`/`true15` use the true pixels with 0.5/1.5 px
/// noise; `fit` the shape fit with the template from the current pose; `fitT` with the
/// template from the truth; `bare` the local maximum; `resect` the `fit` points first resected. Bump locations are the true pixel with
/// 4 px of jitter, except `fit15` (15 px, wider search) and `fitest` (the summit's projection in
/// the current pose: no oracle location, but still the oracle list of summits).
const ARMS: [&str; 9] = ["rounds", "true05", "true15", "fit", "fit15", "fitest", "fitT", "bare", "resect"];
/// Outer iterations (points re-measured from the new pose) and rounds of each.
const OUTER: usize = 2;
const ROUNDS: usize = 3;

fn combo_answer(a: &Args, case: &Case, terrain: &Terrain) -> Res<Camera> {
    let suite = crate::bench_pose::suite_name(&a.probe.bench);
    let path = a.combo_cache.as_ref().map(|d| d.join(format!("{suite}-{}.json", case.id)));
    if let Some(c) = path.as_ref().filter(|p| p.exists()) {
        return Ok(read_json::<CameraParams>(c)?.into());
    }
    let h = HorizonOptions::default();
    let input = altitude_input(&case.problem, terrain, &h);
    let r = search_combo(&input, &combo_options(&case.problem, true, false))?;
    let cam = r.places[r.best].camera.clone();
    if let Some(p) = path {
        std::fs::create_dir_all(p.parent().unwrap())?;
        write_json(&p, &CameraParams::from(&cam))?;
    }
    Ok(cam)
}

/// The arm's points as seen from `cam` (the current pose).
fn arm_points(
    a: &Args,
    arm: &str,
    scale: f64,
    case: &Case,
    summits: &[&Seen],
    cam: &Camera,
    truth_pano: &Panorama,
    terrain: &Terrain,
) -> Vec<PolishPoint> {
    let sky = sorted_sky(case);
    let pano = matches!(arm, "fit" | "fit15" | "fitest" | "resect").then(|| template_pano(cam, terrain));
    let mut out = Vec::new();
    for (k, s) in summits.iter().enumerate() {
        let world = s.summit.position();
        let (near, search) = match arm {
            "fit15" => (bump_start(case, k, s, WIDE_JITTER_PX), WIDE_SEARCH_PX),
            "fitest" => match cam.project(world) {
                Some(q) => (q, WIDE_SEARCH_PX),
                None => continue,
            },
            _ => (bump_start(case, k, s, START_JITTER_PX), SEARCH_PX),
        };
        let p = match arm {
            "true05" | "true15" => {
                let sigma = if arm == "true05" { 0.5 } else { 1.5 };
                let mut r = SplitMix::new(&format!("apex-true-{}-{k}", case.id));
                let px = s.px.map(|v| v + sigma * gauss(&mut r));
                Some(PolishPoint::isotropic(ControlPoint { map_sigma_m: 0.0, px, world }, sigma))
            }
            "bare" => image_up(cam, &s.summit)
                .and_then(|up| apex_local_max(&sky, up, near, BARE_HALF_PX))
                .map(|px| PolishPoint::isotropic(ControlPoint { map_sigma_m: 0.0, px, world }, BARE_SIGMA_PX)),
            "fit" | "fit15" | "fitest" | "resect" => fit_from(cam, pano.as_ref().unwrap(), &sky, &s.summit, near, a.polish_half_deg, search)
                .map(|f| PolishPoint { point: ControlPoint { map_sigma_m: 0.0, px: f.px, world }, white: f.white() }),
            "fitT" => fit_from(&case.truth.camera, truth_pano, &sky, &s.summit, near, a.polish_half_deg, search)
                .map(|f| PolishPoint { point: ControlPoint { map_sigma_m: 0.0, px: f.px, world }, white: f.white() }),
            _ => None,
        };
        out.extend(p.map(|p| PolishPoint { white: p.white.map(|w| w.map(|v| v / scale)), ..p }));
    }
    out
}

fn polish_step(a: &Args, case: &Case, info: &CaseInfo, terrain: &Terrain, csv: &mut String) -> Res<()> {
    let truth = &case.truth.camera;
    let h = HorizonOptions::default();
    let input = altitude_input(&case.problem, terrain, &h);
    let opts = combo_options(&case.problem, true, false).anneal;
    let summits = skyline_summits(info);
    let combo = combo_answer(a, case, terrain)?;
    let truth_pano = template_pano(truth, terrain);
    let mut row = |arm: &str, scale: f64, cam: &Camera, n: usize, ms: f64| {
        let s = score_camera(case, cam, terrain);
        let sc = skyline_scores(terrain, cam, &case.problem.skyline, &h);
        writeln!(
            csv,
            "{},{},{:.1},{},{arm},{scale},{n},{:.2},{:.2},{:.4},{:.4},{},{:.3},{:.3},{:.0}",
            case.id,
            case.offset_m,
            case.truth.agl_m,
            summits.len(),
            s.horizontal_m,
            s.height_m,
            s.yaw_deg,
            s.pitch_deg,
            s.success(case.truth.agl_m) as u8,
            sc.map_or(f64::NAN, |v| v.vertical),
            sc.map_or(f64::NAN, |v| v.normal),
            ms
        )
        .unwrap();
    };
    row("combo", 1.0, &combo, 0, 0.0);
    row("truth", 1.0, truth, 0, 0.0);
    for arm in ARMS {
        if !a.arms.is_empty() && !a.arms.iter().any(|x| x == arm) {
            continue;
        }
        for &scale in &a.sigma_scale {
            if arm == "rounds" && scale != a.sigma_scale[0] {
                continue;
            }
            let t = Instant::now();
            let mut cam = combo.clone();
            let mut n = 0;
            for outer in 0..OUTER {
                let pts = arm_points(a, arm, scale, case, &summits, &cam, &truth_pano, terrain);
                n = pts.len();
                if arm == "resect" && outer == 0 {
                    let cps: Vec<ControlPoint> = pts.iter().map(|p| p.point).collect();
                    if let Some(r) = resect(&cam, &cps, &ResectOptions::default()) {
                        let p = r.camera.position;
                        // Only a resection above the ground is a usable start.
                        if terrain.elevation(p.lon, p.lat).is_some_and(|g| p.alt > g + 1.0 && p.alt < g + 5000.0) {
                            cam = r.camera;
                        }
                    }
                }
                let Some(c) = polish_from(&input, &opts, &cam, &pts, ROUNDS) else { break };
                cam = c;
            }
            row(arm, scale, &cam, n, t.elapsed().as_secs_f64() * 1e3);
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------
// Step 3a: fixed and sliding bumps

/// Local maxima of `el` (a gap breaks the run) with 1-D prominence ≥ `min_prom`: (index).
pub(crate) fn bumps(el: &[f64], min_prom: f64) -> Vec<usize> {
    (1..el.len().saturating_sub(1))
        .filter(|&i| {
            if !(el[i] > el[i - 1] && el[i] >= el[i + 1]) {
                return false;
            }
            // Lowest point on each side before higher ground or the end of the profile.
            let side = |it: &mut dyn Iterator<Item = usize>| {
                let mut low = el[i];
                for j in it {
                    if el[j] > el[i] {
                        break;
                    }
                    low = low.min(el[j]);
                }
                el[i] - low
            };
            side(&mut (0..i).rev()).min(side(&mut (i + 1..el.len()))) >= min_prom
        })
        .collect()
}

/// Smallest 1-D prominence (px) of a bump, at the truth and where it is looked for again.
const BUMP_PROM_PX: f64 = 3.0;
const BUMP_REFIND_PROM_PX: f64 = 1.0;
/// A bump is re-found within this (deg) of its point's projection.
const BUMP_WINDOW_DEG: f64 = 1.5;
/// A bump whose skyline point is within max(150 m, 1.5% of its distance) of a visible DEM summit is a summit.
const SUMMIT_MATCH_M: f64 = 150.0;

fn slide_step(a: &Args, case: &Case, info: &CaseInfo, terrain: &Terrain, csv: &mut String, e3csv: &mut Vec<(bool, peaks_probe::ShapeInfo)>) {
    let truth = &case.truth.camera;
    let f = truth.intrinsics.fx;
    let pano = template_pano(truth, terrain);
    let mut pts = pano.skyline();
    let (azc, _) = camera_sector(truth, 0.0).unwrap_or((0.0, 0.0));
    let rel = |az: f64| (az - azc + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
    pts.retain(|p| truth.enu_dir_to_pixel(&az_el_to_enu(p.az, p.el)).is_some_and(|q| truth.in_frame(q)));
    pts.sort_by(|x, y| rel(x.az).total_cmp(&rel(y.az)));
    let el: Vec<f64> = pts.iter().map(|p| p.el).collect();
    let sphere = LocalSphere::new(truth.position, truth.refraction_k);
    let mut others = CaseInfo { seen: Vec::new(), id: info.id.clone(), ..*info };
    for i in bumps(&el, BUMP_PROM_PX / f) {
        let p = pts[i];
        if p.d < 500.0 {
            continue;
        }
        let Some(alt) = sphere.ray_height(p.az, p.el, p.d) else { continue };
        let (lon, lat) = sphere.destination(p.az, p.d);
        let world = LonLatAlt::new(lon, lat, alt);
        let tol = SUMMIT_MATCH_M.max(0.015 * p.d);
        let summit = info.seen.iter().find(|s| az_dist(world, s.summit.position()).1 <= tol);
        if summit.is_none() {
            let px = truth.enu_dir_to_pixel(&az_el_to_enu(p.az, p.el)).unwrap();
            others.seen.push(Seen {
                summit: Summit { lon, lat, height: alt, prominence: 0.0 },
                px,
                on_skyline: true,
                dist_m: p.d,
            });
        }
        for d in [100.0, 300.0, 1000.0] {
            // Sideways (both ways) and towards the bump.
            for (dir, turn) in [("side", 0.25), ("side", -0.25), ("towards", 0.0)] {
                if p.d < 2.0 * d {
                    continue;
                }
                let az = p.az + turn * TAU;
                let q = moved(truth, d * az.sin(), d * az.cos(), 0.0);
                let Some(g) = terrain.elevation(q.lon, q.lat) else { continue };
                let eye = LonLatAlt::new(q.lon, q.lat, q.alt.max(g + 2.0));
                let cam = truth.with_pose(eye, truth.orientation);
                let v = cam.apparent_enu(world);
                let (az1, el1) = az_el(&v);
                let h = HorizonOptions {
                    bins: TEMPLATE_BINS,
                    sector: Some((az1, 3f64.to_radians())),
                    ..HorizonOptions::default().reach_for_height(eye.alt - g)
                };
                let sk = render_skyline(terrain, eye, truth.refraction_k, &h);
                let mut pr = sk.skyline();
                let r1 = |x: f64| (x - az1 + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
                pr.sort_by(|x, y| r1(x.az).total_cmp(&r1(y.az)));
                let e: Vec<f64> = pr.iter().map(|p| p.el).collect();
                let top = sk.skyline_el(az1).unwrap_or(f64::NAN);
                let hidden = (top - el1) * f > HIDDEN_PX;
                let found = bumps(&e, BUMP_REFIND_PROM_PX / f)
                    .into_iter()
                    .filter(|&j| r1(pr[j].az).abs() <= BUMP_WINDOW_DEG.to_radians())
                    .min_by(|&x, &y| r1(pr[x].az).abs().total_cmp(&r1(pr[y].az).abs()));
                let (sx, sy) = found.map_or((f64::NAN, f64::NAN), |j| (r1(pr[j].az) * f, (pr[j].el - el1) * f));
                writeln!(
                    csv,
                    "{},{:.1},{:.3},{},{:.0},{d},{dir},{},{sx:.2},{sy:.2}",
                    case.id,
                    case.truth.agl_m,
                    p.d / 1e3,
                    summit.is_some() as u8,
                    summit.map_or(0.0, |s| s.summit.prominence),
                    hidden as u8
                )
                .unwrap();
            }
        }
    }
    e3csv.extend(e3(&a.probe, case, info, terrain).into_iter().map(|r| (true, r)));
    e3csv.extend(e3(&a.probe, case, &others, terrain).into_iter().map(|r| (false, r)));
}

// ---------------------------------------------------------------------------------------
// Step 3c: patch fits from wrong positions

/// Summits per case in the basin test (nearest first).
const BASIN_SUMMITS: usize = 3;

fn basin_step(a: &Args, case: &Case, info: &CaseInfo, terrain: &Terrain, csv: &mut String) {
    let truth = &case.truth.camera;
    let k = truth.refraction_k;
    let f = truth.intrinsics.fx;
    let px = 1.0 / f;
    let mut sums = skyline_summits(info);
    sums.sort_by(|x, y| x.dist_m.total_cmp(&y.dist_m));
    let sky = sorted_sky(case);
    let (azc_img, _) = az_el(&truth.pixel_to_enu_dir([truth.intrinsics.cx, truth.intrinsics.cy]));
    for (si, s) in sums.into_iter().take(BASIN_SUMMITS).enumerate() {
        let summit = s.summit.position();
        let (az_t, _) = az_dist(truth.position, summit);
        for &r_km in &a.basin_radii {
            let r = 1000.0 * r_km;
            if r >= 0.8 * s.dist_m {
                continue;
            }
            let step = (r / 100.0).clamp(8.0, 25.0);
            // Observed columns where the patch is the skyline at the truth (oracle mask).
            let dirs: Vec<(f64, f64, [f64; 2])> = sky
                .iter()
                .map(|p| {
                    let (az, el) = az_el(&truth.pixel_to_enu_dir(*p));
                    (az, el, *p)
                })
                .collect();
            let azs: Vec<f64> = dirs.iter().map(|d| d.0).collect();
            let sil = patch_silhouette(terrain, truth.position, k, summit, r, &azs, step);
            let keep: Vec<(f64, f64, [f64; 2])> = dirs
                .iter()
                .zip(&sil)
                .filter(|(d, e)| {
                    e.is_some_and(|e| {
                        observed_row(&sky, d.2[0], 4.0).is_some_and(|y| (y - d.2[1]).abs() <= 8.0)
                            && ((e - d.1) * f).abs() <= 8.0
                    })
                })
                .map(|(d, _)| *d)
                .collect();
            if keep.len() < 5 {
                continue;
            }
            let frame = EnuFrame::new(truth.position);
            // (east, north, up, yaw, pitch, roll): metres and radians from the truth, the
            // summit's bearing taken out of the yaw.
            let solve = |en: [f64; 2], up: f64, free_z: bool| {
                let x0 = DVector::from_vec(vec![en[0], en[1], if free_z { up } else { 0.0 }, 0.0, 0.0, 0.0]);
                let pos = |x: &DVector<f64>| frame.enu_to_geodetic(&Vector3::new(x[0], x[1], x[2]));
                let res = |x: &DVector<f64>| {
                    let q = pos(x);
                    let dyaw = az_dist(q, summit).0 - az_t + x[3];
                    let az: Vec<f64> = keep.iter().map(|d| d.0 + dyaw).collect();
                    let sil = patch_silhouette(terrain, q, k, summit, r, &az, step);
                    // Pitch starts where the summit's elevation stays put.
                    let el0 = LocalSphere::new(q, k).elevation_angle(az_dist(q, summit).0, az_dist(q, summit).1, summit.alt)
                        - LocalSphere::new(truth.position, k).elevation_angle(az_t, s.dist_m, summit.alt);
                    let mut v: Vec<f64> = keep
                        .iter()
                        .zip(&sil)
                        .map(|(d, e)| {
                            let e = match e {
                                Some(e) => (d.1 + el0 + x[4] + x[5] * (d.0 - azc_img) - e) / px / 1.5,
                                None => 10.0,
                            };
                            // Cauchy, 3σ.
                            e.signum() * 3.0 * (e / 3.0).powi(2).ln_1p().sqrt()
                        })
                        .collect();
                    // Weak priors: 5° yaw, 2° pitch and roll; height fixed or 300 m.
                    v.push(x[3] / 5f64.to_radians());
                    v.push(x[4] / 2f64.to_radians());
                    v.push(x[5] / 2f64.to_radians());
                    v.push(x[2] / if free_z { 300.0 } else { 1e-3 });
                    v.push(x[0] / 3000.0);
                    v.push(x[1] / 3000.0);
                    DVector::from_vec(v)
                };
                let o = minimize(
                    res,
                    x0,
                    &[2.0, 2.0, 2.0, 0.3 * px, 0.3 * px, 0.3 * px],
                    &LmOptions { max_iters: 30, rel_tol: 1e-4, forward: true, ..LmOptions::default() },
                );
                (o.x, o.cost)
            };
            for free_z in [false, true] {
                let mut base: Option<(DVector<f64>, f64)> = None;
                for &d in &a.basin_m {
                    let mut rng = SplitMix::new(&format!("basin-{}-{si}-{d}", case.id));
                    let th = rng.unit() * TAU;
                    let up = if d > 0.0 { 50.0 * (if rng.unit() < 0.5 { -1.0 } else { 1.0 }) } else { 0.0 };
                    let t = Instant::now();
                    let (x, c) = solve([d * th.sin(), d * th.cos()], up, free_z);
                    if d == 0.0 {
                        base = Some((x.clone(), c));
                    }
                    let (bx, bc) = base.as_ref().map_or((f64::NAN, f64::NAN), |(b, c)| ((x[0] - b[0]).hypot(x[1] - b[1]), *c));
                    let (sn, cs) = az_t.sin_cos();
                    writeln!(
                        csv,
                        "{},{si},{:.1},{:.3},{r_km},{},{},{d},{:.2},{:.2},{:.2},{:.2},{:.2},{:.3},{:.3},{:.0}",
                        case.id,
                        case.truth.agl_m,
                        s.dist_m / 1e3,
                        keep.len(),
                        free_z as u8,
                        x[0].hypot(x[1]),
                        x[0] * cs - x[1] * sn,
                        x[0] * sn + x[1] * cs,
                        x[2],
                        bx,
                        c,
                        bc,
                        t.elapsed().as_secs_f64() * 1e3
                    )
                    .unwrap();
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------------------

pub fn run(a: Args) -> Res<()> {
    let b = &a.probe.bench;
    let terrain = b.terrain.load()?;
    let cases = crate::bench_pose::build_cases(b, &terrain)?;
    let suite = crate::bench_pose::suite_name(b);
    std::fs::create_dir_all(&b.out_dir)?;
    let (name, header) = match a.step {
        Step::Apex => ("apex", "id,k,agl_m,dist_km,prominence_m,sharp_px,loc,dx,dy,sx,sy\n"),
        Step::Polish => (
            "polish",
            "id,offset_m,agl_m,summits,arm,scale,n,horiz_m,dh_m,yaw_deg,pitch_deg,ok,score_vert,score_norm,ms\n",
        ),
        Step::Slide => ("slide", "id,agl_m,dist_km,summit,prominence_m,move_m,dir,hidden,slide_x,slide_y\n"),
        Step::Basin => (
            "basin",
            "id,k,agl_m,dist_km,radius_km,n_obs,free_z,start_m,horiz_m,tang_m,radial_m,dz_m,from_base_m,cost,base_cost,ms\n",
        ),
    };
    rayon::ThreadPoolBuilder::new().num_threads(b.inner_threads.max(1)).build_global()?;
    let path = b.out_dir.join(format!("{suite}-{name}.csv"));
    let mut csv = String::from(header);
    let mut shapes = Vec::new();
    for (i, case) in cases.iter().enumerate() {
        let t = Instant::now();
        let info = survey(&a.probe, case, &terrain);
        match a.step {
            Step::Apex => apex_step(&a, case, &info, &terrain, &mut csv),
            Step::Polish => polish_step(&a, case, &info, &terrain, &mut csv)?,
            Step::Slide => slide_step(&a, case, &info, &terrain, &mut csv, &mut shapes),
            Step::Basin => basin_step(&a, case, &info, &terrain, &mut csv),
        }
        eprintln!("{i} {} {:.1} s", case.id, t.elapsed().as_secs_f64());
        // Written after every case, so a killed run keeps its rows.
        std::fs::write(&path, &csv)?;
    }
    if a.step == Step::Slide {
        let (summit, other): (Vec<_>, Vec<_>) = shapes.into_iter().partition(|(s, _)| *s);
        for (label, rows) in [("summit", summit), ("other", other)] {
            let rows: Vec<peaks_probe::ShapeInfo> = rows.into_iter().map(|r| r.1).collect();
            std::fs::write(b.out_dir.join(format!("{suite}-slide-e3-{label}.csv")), e3_csv(&rows))?;
        }
    }
    println!("wrote {}", path.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bumps_need_prominence_on_both_sides() {
        // Maxima at 2 (prominence 2), 4 (1, masked by the higher 2) and 7 (4).
        let el = [0.0, 1.0, 3.0, 1.5, 2.5, 1.0, 2.0, 5.0, 0.0];
        assert_eq!(bumps(&el, 0.5), [2, 4, 7]);
        assert_eq!(bumps(&el, 1.5), [2, 7]);
        // The ends of the profile are not bumps.
        assert!(bumps(&[3.0, 2.0, 1.0], 0.1).is_empty());
    }
}
