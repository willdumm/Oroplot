//! `peaks-probe`: oracle experiments E1 and E2 of docs/experiments/peak-triangulation.md on
//! the bench-pose cases. It uses the truth, so it is not a method.
//!
//! Per case: DEM summits (prominence ≥ `--min-prominence`) within `--summit-radius-km` of the
//! true position; those in the true camera's frame; of those, the ones whose line of sight
//! from the true camera is clear (*visible*: the summit is the top of its bump, a fixed
//! point); of those, the ones within `--sky-tol-deg` of the observed skyline (*skyline*).
//!
//! - E2: how many skyline summits each case has, by prominence threshold.
//! - E1: resection ([`monoplot::peaks::resect`]) from the bench prior using the true
//!   projections of the visible (or skyline) summits plus pixel noise, with optional DEM
//!   height error at the summits; errors and the bench success criterion.

use crate::bench_pose::{self, gauss, Case};
use crate::common::Res;
use crate::geopose3k::{wrap_deg, SplitMix};
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LocalSphere, LonLatAlt};
use monoplot::peaks::{az_dist, dem_summits, los_clear, patch_silhouette, resect, ResectOptions, Summit};
use monoplot::camera::az_el_to_enu;
use monoplot::ControlPoint;
use std::fmt::Write as _;
use std::time::Instant;

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub bench: bench_pose::Args,
    /// Minimum topographic prominence (m) of a summit.
    #[arg(long, default_value_t = 50.0)]
    pub min_prominence: f64,
    /// Half-side (km) of the square around the true position searched for summits.
    #[arg(long, default_value_t = 50.0)]
    pub summit_radius_km: f64,
    /// Largest summit grid (cells); the DEM zoom is the finest that fits.
    #[arg(long, default_value_t = 4_000_000)]
    pub max_cells: usize,
    /// A summit is on the skyline when the observed skyline is within this angle (deg).
    #[arg(long, default_value_t = 0.2)]
    pub sky_tol_deg: f64,
    /// Pixel noise levels (px, per axis) for E1.
    #[arg(long, value_delimiter = ',', default_value = "0.5,1.5,3")]
    pub noise: Vec<f64>,
    /// DEM height errors at the summits (m, standard deviation) for E1.
    #[arg(long, value_delimiter = ',', default_value = "0,10,30")]
    pub dem_err: Vec<f64>,
    /// Noise draws per case and setting.
    #[arg(long, default_value_t = 3)]
    pub trials: usize,
    /// E2 prominence thresholds (m).
    #[arg(long, value_delimiter = ',', default_value = "50,100,200,500")]
    pub prom_levels: Vec<f64>,
    /// Skip E1 (resection).
    #[arg(long)]
    pub no_e1: bool,
    /// Run E3: bearing, distance and height information of each skyline summit's own DEM
    /// patch, at the true pose.
    #[arg(long)]
    pub e3: bool,
    /// E3 patch radii (km).
    #[arg(long, value_delimiter = ',', default_value = "0.5,1,2,5")]
    pub e3_radii: Vec<f64>,
    /// E3: skyline summits per case (nearest first).
    #[arg(long, default_value_t = 4)]
    pub e3_per_case: usize,
    /// E3: skyline noise (px) per observed column (every 4th pixel column).
    #[arg(long, default_value_t = 1.5)]
    pub e3_noise: f64,
    /// E3: use the whole patch silhouette, not only where it is the observed skyline in frame.
    #[arg(long)]
    pub e3_patch_only: bool,
}

/// One visible summit in a case.
pub(crate) struct Seen {
    pub summit: Summit,
    pub px: [f64; 2],
    pub on_skyline: bool,
    pub dist_m: f64,
}

pub(crate) struct CaseInfo {
    pub id: String,
    pub offset: f64,
    pub agl: f64,
    pub in_frame: usize,
    pub seen: Vec<Seen>,
    pub extract_ms: f64,
    pub vis_ms: f64,
}

/// Median observed skyline row within ±`dx` px of column `x`.
pub(crate) fn observed_row(sky: &[[f64; 2]], x: f64, dx: f64) -> Option<f64> {
    let mut ys: Vec<f64> = sky.iter().filter(|p| (p[0] - x).abs() <= dx).map(|p| p[1]).collect();
    if ys.is_empty() {
        return None;
    }
    ys.sort_by(f64::total_cmp);
    Some(ys[ys.len() / 2])
}

pub(crate) fn survey(a: &Args, case: &Case, terrain: &terrain::Terrain) -> CaseInfo {
    let truth = &case.truth.camera;
    let t = Instant::now();
    let summits = dem_summits(
        terrain,
        truth.position.lon,
        truth.position.lat,
        a.summit_radius_km * 1000.0,
        a.max_cells,
        a.min_prominence,
    );
    let extract_ms = t.elapsed().as_secs_f64() * 1e3;
    let t = Instant::now();
    let tol_px = truth.intrinsics.fy * a.sky_tol_deg.to_radians().tan();
    let mut in_frame = 0;
    let mut seen = Vec::new();
    for s in summits {
        let (_, d) = az_dist(truth.position, s.position());
        if d < 200.0 {
            continue;
        }
        let Some(px) = truth.project(s.position()) else { continue };
        if !truth.in_frame(px) {
            continue;
        }
        in_frame += 1;
        if !los_clear(terrain, truth.position, truth.refraction_k, &s, 1.0) {
            continue;
        }
        let on_skyline = observed_row(&case.problem.skyline, px[0], 8.0)
            .is_some_and(|y| (y - px[1]).abs() <= tol_px);
        seen.push(Seen { summit: s, px, on_skyline, dist_m: d });
    }
    CaseInfo {
        id: case.id.clone(),
        offset: case.offset_m,
        agl: case.truth.agl_m,
        in_frame,
        seen,
        extract_ms,
        vis_ms: t.elapsed().as_secs_f64() * 1e3,
    }
}

/// One E1 resection.
struct Trial {
    set: &'static str,
    noise: f64,
    dem: f64,
    n: usize,
    /// Errors (NaN when fewer than 3 summits).
    horiz: f64,
    dh: f64,
    yaw: f64,
    pitch: f64,
    rms: f64,
    ok: bool,
    ms: f64,
    span_deg: f64,
}

/// Azimuth span (deg) of a set of summits seen from the truth: 360 minus the largest gap.
fn az_span(truth: LonLatAlt, pts: &[&Seen]) -> f64 {
    let mut az: Vec<f64> = pts.iter().map(|s| az_dist(truth, s.summit.position()).0.to_degrees()).collect();
    if az.len() < 2 {
        return 0.0;
    }
    az.sort_by(f64::total_cmp);
    let mut gap = 360.0 - (az[az.len() - 1] - az[0]);
    for w in az.windows(2) {
        gap = gap.max(w[1] - w[0]);
    }
    360.0 - gap
}

fn e1(a: &Args, case: &Case, info: &CaseInfo) -> Vec<Trial> {
    let truth = &case.truth.camera;
    let frame = EnuFrame::new(truth.position);
    let mut out = Vec::new();
    for set in ["visible", "skyline"] {
        let pts: Vec<&Seen> = info
            .seen
            .iter()
            .filter(|s| set == "visible" || s.on_skyline)
            .collect();
        let span = az_span(truth.position, &pts);
        for &noise in &a.noise {
            for &dem in &a.dem_err {
                for trial in 0..a.trials {
                    let mut r = SplitMix::new(&format!("peaks-{}-{set}-{noise}-{dem}-{trial}", case.id));
                    let obs: Vec<ControlPoint> = pts
                        .iter()
                        .map(|s| {
                            let mut world = s.summit.position();
                            world.alt += dem * gauss(&mut r);
                            let px = [s.px[0] + noise * gauss(&mut r), s.px[1] + noise * gauss(&mut r)];
                            ControlPoint { map_sigma_m: 0.0, px, world }
                        })
                        .collect();
                    let t = Instant::now();
                    let res = resect(&case.problem.prior, &obs, &ResectOptions::default());
                    let ms = t.elapsed().as_secs_f64() * 1e3;
                    let mut tr = Trial {
                        set,
                        noise,
                        dem,
                        n: obs.len(),
                        horiz: f64::NAN,
                        dh: f64::NAN,
                        yaw: f64::NAN,
                        pitch: f64::NAN,
                        rms: f64::NAN,
                        ok: false,
                        ms,
                        span_deg: span,
                    };
                    if let Some(res) = res {
                        let e = &res.camera;
                        let d = frame.geodetic_to_enu(e.position);
                        tr.horiz = d.x.hypot(d.y);
                        tr.dh = e.position.alt - truth.position.alt;
                        tr.yaw = wrap_deg(e.orientation.yaw - truth.orientation.yaw);
                        tr.pitch = wrap_deg(e.orientation.pitch - truth.orientation.pitch);
                        tr.rms = res.rms_px;
                        tr.ok = tr.horiz < 30.0
                            && tr.dh.abs() < (0.1 * case.truth.agl_m).max(5.0)
                            && tr.yaw.abs() < 1.0;
                    }
                    out.push(tr);
                }
            }
        }
    }
    out
}

pub(crate) fn quant(mut v: Vec<f64>, q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    // Failures (NaN) sort last, as +∞.
    v.sort_by(|a, b| {
        let (a, b) = (if a.is_nan() { f64::INFINITY } else { *a }, if b.is_nan() { f64::INFINITY } else { *b });
        a.total_cmp(&b)
    });
    v[((v.len() as f64 - 1.0) * q).round() as usize]
}

fn fmt(x: f64) -> String {
    if x.is_infinite() || x.is_nan() {
        "–".into()
    } else if x.abs() >= 100.0 {
        format!("{x:.0}")
    } else if x.abs() >= 10.0 {
        format!("{x:.1}")
    } else {
        format!("{x:.2}")
    }
}

fn e1_row(label: &str, rows: &[&(String, f64, Trial)]) -> String {
    let n = rows.len();
    let solved: Vec<_> = rows.iter().filter(|r| !r.2.horiz.is_nan()).collect();
    let ok = rows.iter().filter(|r| r.2.ok).count();
    let col = |f: &dyn Fn(&Trial) -> f64, all: bool| {
        let v: Vec<f64> = if all { rows.iter().map(|r| f(&r.2)).collect() } else { solved.iter().map(|r| f(&r.2)).collect() };
        format!("{} / {}", fmt(quant(v.clone(), 0.5)), fmt(quant(v, 0.9)))
    };
    format!(
        "| {label} | {n} | {:.0}% | {} | {} | {} | {} | {:.0}% | {} |\n",
        100.0 * solved.len() as f64 / n.max(1) as f64,
        col(&|t| t.horiz, false),
        col(&|t| t.dh.abs(), false),
        col(&|t| t.yaw.abs(), false),
        col(&|t| t.pitch.abs(), false),
        100.0 * ok as f64 / n.max(1) as f64,
        fmt(quant(solved.iter().map(|r| r.2.ms).collect(), 0.5)),
    )
}

const E1_HEADER: &str = "| | trials | ≥ 3 summits | horiz m (med / p90) | \\|Δh\\| m | \\|yaw\\| ° | \\|pitch\\| ° | success (all trials) | resect ms |\n|---|---|---|---|---|---|---|---|---|\n";

pub fn run(a: Args) -> Res<()> {
    let terrain = a.bench.terrain.load()?;
    let cases = bench_pose::build_cases(&a.bench, &terrain)?;
    let suite = bench_pose::suite_name(&a.bench);
    std::fs::create_dir_all(&a.bench.out_dir)?;
    let mut infos = Vec::new();
    let mut trials: Vec<(String, f64, Trial)> = Vec::new();
    let mut shapes: Vec<ShapeInfo> = Vec::new();
    for case in &cases {
        let info = survey(&a, case, &terrain);
        let sky = info.seen.iter().filter(|s| s.on_skyline).count();
        eprintln!(
            "{} off {:.0} agl {:.0}: in frame {}, visible {}, skyline {} ({:.0} + {:.0} ms)",
            case.id, case.offset_m, case.truth.agl_m, info.in_frame, info.seen.len(), sky, info.extract_ms, info.vis_ms
        );
        if !a.no_e1 {
            for t in e1(&a, case, &info) {
                trials.push((case.id.clone(), case.truth.agl_m, t));
            }
        }
        if a.e3 {
            let t = Instant::now();
            let rows = e3(&a, case, &info, &terrain);
            eprintln!("  e3: {} rows in {:.1} s", rows.len(), t.elapsed().as_secs_f64());
            shapes.extend(rows);
        }
        infos.push(info);
    }

    // CSVs: per case (E2) and per trial (E1).
    let mut csv = String::from("id,offset_m,agl_m,in_frame,visible,skyline,skyline_min_dist_km,skyline_med_dist_km");
    for p in &a.prom_levels {
        write!(csv, ",sky_p{p}").unwrap();
    }
    csv += ",extract_ms,vis_ms\n";
    for i in &infos {
        let mut d: Vec<f64> = i.seen.iter().filter(|s| s.on_skyline).map(|s| s.dist_m / 1e3).collect();
        d.sort_by(f64::total_cmp);
        write!(
            csv,
            "{},{},{:.1},{},{},{},{:.2},{:.2}",
            i.id,
            i.offset,
            i.agl,
            i.in_frame,
            i.seen.len(),
            d.len(),
            d.first().copied().unwrap_or(f64::NAN),
            d.get(d.len() / 2).copied().unwrap_or(f64::NAN)
        )
        .unwrap();
        for p in &a.prom_levels {
            let k = i.seen.iter().filter(|s| s.on_skyline && s.summit.prominence >= *p).count();
            write!(csv, ",{k}").unwrap();
        }
        writeln!(csv, ",{:.0},{:.0}", i.extract_ms, i.vis_ms).unwrap();
    }
    let path = a.bench.out_dir.join(format!("{suite}-peaks-e2.csv"));
    std::fs::write(&path, csv)?;
    let mut csv = String::from("id,agl_m,set,noise_px,dem_err_m,n,span_deg,horiz_m,dh_m,yaw_deg,pitch_deg,rms_px,ok,ms\n");
    for (id, agl, t) in &trials {
        writeln!(
            csv,
            "{id},{agl:.1},{},{},{},{},{:.1},{:.2},{:.2},{:.4},{:.4},{:.3},{},{:.1}",
            t.set, t.noise, t.dem, t.n, t.span_deg, t.horiz, t.dh, t.yaw, t.pitch, t.rms, t.ok as u8, t.ms
        )
        .unwrap();
    }
    let path1 = a.bench.out_dir.join(format!("{suite}-peaks-e1.csv"));
    std::fs::write(&path1, csv)?;

    // Summary.
    let mut md = format!(
        "## {suite}: peaks-probe (n {}, split {:?}, min prominence {} m, summits within {} km, skyline tol {}°)\n\n",
        cases.len(),
        a.bench.split,
        a.min_prominence,
        a.summit_radius_km,
        a.sky_tol_deg
    );
    md += "### E2: skyline summits per case\n\n";
    md += "| prominence ≥ | 0 | 1 | 2 | ≥ 3 | median |\n|---|---|---|---|---|---|\n";
    let n = infos.len().max(1) as f64;
    let mut levels: Vec<(String, Vec<usize>)> = a
        .prom_levels
        .iter()
        .map(|p| {
            (
                format!("{p} m (skyline)"),
                infos
                    .iter()
                    .map(|i| i.seen.iter().filter(|s| s.on_skyline && s.summit.prominence >= *p).count())
                    .collect(),
            )
        })
        .collect();
    levels.push((
        format!("{} m (visible, any)", a.min_prominence),
        infos.iter().map(|i| i.seen.len()).collect(),
    ));
    for (label, counts) in &levels {
        let pct = |f: &dyn Fn(usize) -> bool| 100.0 * counts.iter().filter(|&&c| f(c)).count() as f64 / n;
        let mut c = counts.clone();
        c.sort();
        writeln!(
            md,
            "| {label} | {:.0}% | {:.0}% | {:.0}% | {:.0}% | {} |",
            pct(&|c| c == 0),
            pct(&|c| c == 1),
            pct(&|c| c == 2),
            pct(&|c| c >= 3),
            c.get(c.len() / 2).copied().unwrap_or(0)
        )
        .unwrap();
    }
    md += "\nBy true height above ground (skyline summits, min prominence):\n\n| AGL | n | 0 | 1–2 | ≥ 3 | ≥ 6 |\n|---|---|---|---|---|---|\n";
    for (label, lo, hi) in [("< 30 m", 0.0, 30.0), ("30–300 m", 30.0, 300.0), ("≥ 300 m", 300.0, 1e9)] {
        let c: Vec<usize> = infos
            .iter()
            .filter(|i| i.agl >= lo && i.agl < hi)
            .map(|i| i.seen.iter().filter(|s| s.on_skyline).count())
            .collect();
        let k = c.len().max(1) as f64;
        let pct = |f: &dyn Fn(usize) -> bool| 100.0 * c.iter().filter(|&&x| f(x)).count() as f64 / k;
        writeln!(
            md,
            "| {label} | {} | {:.0}% | {:.0}% | {:.0}% | {:.0}% |",
            c.len(),
            pct(&|x| x == 0),
            pct(&|x| (1..=2).contains(&x)),
            pct(&|x| x >= 3),
            pct(&|x| x >= 6)
        )
        .unwrap();
    }
    let ex: Vec<f64> = infos.iter().map(|i| i.extract_ms).collect();
    let vis: Vec<f64> = infos.iter().map(|i| i.vis_ms).collect();
    writeln!(
        md,
        "\nSummit extraction {} ms median per case, visibility tests {} ms.\n",
        fmt(quant(ex, 0.5)),
        fmt(quant(vis, 0.5))
    )
    .unwrap();

    if !a.no_e1 {
        md += "### E1: resection from the true summits (all cases; < 3 summits counts as failure)\n\n";
    }
    for set in if a.no_e1 { vec![] } else { vec!["skyline", "visible"] } {
        writeln!(md, "#### {set} summits\n").unwrap();
        md += E1_HEADER;
        for &noise in &a.noise {
            for &dem in &a.dem_err {
                let rows: Vec<&(String, f64, Trial)> = trials
                    .iter()
                    .filter(|r| r.2.set == set && r.2.noise == noise && r.2.dem == dem)
                    .collect();
                md += &e1_row(&format!("{noise} px, DEM ±{dem} m"), &rows);
            }
        }
        md += "\nAt 1.5 px, DEM ±10 m, by number of summits and by AGL (solved trials only in the error columns):\n\n";
        md += E1_HEADER;
        let base = |r: &&(String, f64, Trial)| r.2.set == set && r.2.noise == 1.5 && r.2.dem == 10.0;
        for (label, lo, hi) in [("3", 3, 4), ("4–5", 4, 6), ("6–9", 6, 10), ("≥ 10", 10, usize::MAX)] {
            let rows: Vec<_> = trials.iter().filter(|r| base(r) && r.2.n >= lo && r.2.n < hi).collect();
            md += &e1_row(&format!("{label} summits"), &rows);
        }
        for (label, lo, hi) in [("< 30 m AGL", 0.0, 30.0), ("30–300 m AGL", 30.0, 300.0), ("≥ 300 m AGL", 300.0, 1e9)] {
            let rows: Vec<_> = trials.iter().filter(|r| base(r) && r.1 >= lo && r.1 < hi).collect();
            md += &e1_row(label, &rows);
        }
        for (label, lo, hi) in [("span < 20°", 0.0, 20.0), ("span 20–40°", 20.0, 40.0), ("span ≥ 40°", 40.0, 1e9)] {
            let rows: Vec<_> = trials.iter().filter(|r| base(r) && r.2.n >= 3 && r.2.span_deg >= lo && r.2.span_deg < hi).collect();
            md += &e1_row(label, &rows);
        }
        md += "\n";
    }
    if a.e3 {
        md += &e3_summary(&a, &shapes);
        let p = a.bench.out_dir.join(format!("{suite}-peaks-e3.csv"));
        std::fs::write(&p, e3_csv(&shapes))?;
    }
    let mdpath = a.bench.out_dir.join(format!("{suite}-peaks.md"));
    std::fs::write(&mdpath, &md)?;
    println!("{md}\nwrote {}, {} and {}", path.display(), path1.display(), mdpath.display());
    Ok(())
}

// ---------------------------------------------------------------------------------------
// E3: bearing information from a summit's own DEM patch

/// E3 result for one summit and patch radius: the 1σ (Δχ² = 1) perturbation of the camera's
/// bearing from the summit (deg), its distance (%) and its height (m), each with the image
/// shift and a constant elevation offset fitted away (yaw and pitch are unknown).
pub(crate) struct ShapeInfo {
    id: String,
    agl: f64,
    dist_km: f64,
    prominence: f64,
    radius_km: f64,
    n_obs: usize,
    bearing_deg: f64,
    dist_pct: f64,
    height_m: f64,
}

const E3_BEARING_DEG: [f64; 8] = [0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0];
const E3_DIST_FRAC: [f64; 6] = [0.01, 0.02, 0.05, 0.1, 0.2, 0.4];
const E3_HEIGHT_M: [f64; 7] = [2.0, 5.0, 10.0, 25.0, 50.0, 100.0, 250.0];
/// Observed columns are every 4th pixel (as in the bench); shifts are searched ±12 px.
const E3_OBS_STEP: usize = 4;
const E3_SHIFT_PX: f64 = 12.0;

/// χ² of silhouette `s` (1 px bins, same frame as `obs`) against the observed silhouette
/// `obs` at every 4th bin, minimised over an image shift (±[`E3_SHIFT_PX`], 0.25 px steps) and
/// a constant elevation offset. `sigma` is the per-column noise (rad). Returns (χ², columns).
fn shape_chi2(obs: &[Option<f64>], s: &[Option<f64>], sigma: f64) -> (f64, usize) {
    let idx: Vec<usize> = (0..obs.len()).step_by(E3_OBS_STEP).filter(|&k| obs[k].is_some()).collect();
    let at = |x: f64| -> Option<f64> {
        if x < 0.0 {
            return None;
        }
        let i = x.floor() as usize;
        let t = x - i as f64;
        match (s.get(i).copied().flatten(), s.get(i + 1).copied().flatten()) {
            (Some(a), Some(b)) => Some(a * (1.0 - t) + b * t),
            (Some(a), None) if t < 1e-9 => Some(a),
            _ => None,
        }
    };
    let mut best = f64::INFINITY;
    let steps = (E3_SHIFT_PX * 4.0) as i64;
    for q in -steps..=steps {
        let sh = q as f64 / 4.0;
        let mut diffs = Vec::with_capacity(idx.len());
        let mut missing = 0usize;
        for &k in &idx {
            match at(k as f64 + sh) {
                Some(v) => diffs.push((k as f64, v - obs[k].unwrap())),
                None => missing += 1,
            }
        }
        if diffs.len() < 3 {
            continue;
        }
        // Fit away a constant (pitch) and a linear tilt across the segment (roll).
        let n = diffs.len() as f64;
        let mu = diffs.iter().map(|d| d.0).sum::<f64>() / n;
        let m = diffs.iter().map(|d| d.1).sum::<f64>() / n;
        let sxx: f64 = diffs.iter().map(|d| (d.0 - mu).powi(2)).sum();
        let sxy: f64 = diffs.iter().map(|d| (d.0 - mu) * (d.1 - m)).sum();
        let b = if sxx > 0.0 { sxy / sxx } else { 0.0 };
        // A column the shifted patch no longer covers counts as a 3σ miss.
        let c = diffs
            .iter()
            .map(|d| ((d.1 - m - b * (d.0 - mu)) / sigma).powi(2))
            .sum::<f64>()
            + 9.0 * missing as f64;
        best = best.min(c);
    }
    (best, idx.len())
}

/// Smallest perturbation (in the units of `deltas`) where √χ² reaches 1, interpolating √χ²
/// linearly from 0 at no perturbation; ∞ if it never does. Stops at the first crossing.
fn crossing(deltas: &[f64], mut chi2: impl FnMut(f64) -> f64) -> f64 {
    let (mut d0, mut r0) = (0.0, 0.0);
    for &d in deltas {
        let r = chi2(d).sqrt();
        if r >= 1.0 {
            return d0 + (d - d0) * (1.0 - r0) / (r - r0).max(1e-12);
        }
        (d0, r0) = (d, r);
    }
    f64::INFINITY
}

pub(crate) fn e3(a: &Args, case: &Case, info: &CaseInfo, terrain: &terrain::Terrain) -> Vec<ShapeInfo> {
    let truth = &case.truth.camera;
    let k = truth.refraction_k;
    let px = 1.0 / truth.intrinsics.fx;
    let sigma = a.e3_noise * px;
    let mut sky: Vec<&Seen> = info.seen.iter().filter(|s| s.on_skyline).collect();
    sky.sort_by(|x, y| x.dist_m.total_cmp(&y.dist_m));
    let mut out = Vec::new();
    for s in sky.into_iter().take(a.e3_per_case) {
        let summit = s.summit.position();
        let d = s.dist_m;
        let from_summit = LocalSphere::new(summit, k);
        let (theta0, _) = az_dist(summit, truth.position);
        for &r_km in &a.e3_radii {
            let r = r_km * 1000.0;
            if r >= 0.8 * d {
                continue;
            }
            let nb = ((r / d).asin() / px + E3_SHIFT_PX + 2.0).ceil() as i64;
            let step = (r / 100.0).clamp(8.0, 25.0);
            // Silhouette from `pos`, in 1 px bins relative to the summit's azimuth from there.
            let render = |pos: LonLatAlt| -> Vec<Option<f64>> {
                let (azc, _) = az_dist(pos, summit);
                let az: Vec<f64> = (-nb..=nb).map(|i| azc + i as f64 * px).collect();
                patch_silhouette(terrain, pos, k, summit, r, &az, step)
            };
            let mut obs = render(truth.position);
            if !a.e3_patch_only {
                // Keep only the columns where the patch is the observed skyline: inside the
                // image and within 3 px of the observed skyline row.
                let (azc, _) = az_dist(truth.position, summit);
                for (i, o) in obs.iter_mut().enumerate() {
                    let Some(el) = *o else { continue };
                    let az = azc + (i as i64 - nb) as f64 * px;
                    let keep = truth.enu_dir_to_pixel(&az_el_to_enu(az, el)).is_some_and(|p| {
                        truth.in_frame(p)
                            && observed_row(&case.problem.skyline, p[0], 4.0)
                                .is_some_and(|y| (y - p[1]).abs() <= 3.0)
                    });
                    if !keep {
                        *o = None;
                    }
                }
            }
            if obs.iter().step_by(E3_OBS_STEP).flatten().count() < 3 {
                continue;
            }
            let at = |theta: f64, dist: f64, dz: f64| {
                let (lon, lat) = from_summit.destination(theta, dist);
                LonLatAlt::new(lon, lat, truth.position.alt + dz)
            };
            let mut n_obs = 0;
            let mut side = |f: &dyn Fn(f64) -> LonLatAlt, deltas: &[f64]| {
                let mut both = 0.0;
                for sign in [-1.0, 1.0] {
                    both += crossing(deltas, |dl| {
                        let (c, n) = shape_chi2(&obs, &render(f(sign * dl)), sigma);
                        n_obs = n;
                        c
                    });
                }
                both / 2.0
            };
            let bearing_deg = side(&|dl| at(theta0 + dl.to_radians(), d, 0.0), &E3_BEARING_DEG);
            let dist_pct = 100.0 * side(&|dl| at(theta0, d * (1.0 + dl), 0.0), &E3_DIST_FRAC);
            let height_m = side(&|dl| at(theta0, d, dl), &E3_HEIGHT_M);
            out.push(ShapeInfo {
                id: case.id.clone(),
                agl: case.truth.agl_m,
                dist_km: d / 1e3,
                prominence: s.summit.prominence,
                radius_km: r_km,
                n_obs,
                bearing_deg,
                dist_pct,
                height_m,
            });
        }
    }
    out
}

fn e3_summary(a: &Args, rows: &[ShapeInfo]) -> String {
    let mut md = format!(
        "### E3: information in a summit's own DEM patch ({} summit × radius rows, noise {} px per 4th column)\n\n\
         Median 1σ (Δχ² = 1) perturbation with the image shift and elevation offset fitted away; \
         n in brackets; – = median beyond the largest perturbation tried.\n\n",
        rows.len(),
        a.e3_noise
    );
    let buckets = [(0.0, 2.0, "< 2 km"), (2.0, 5.0, "2–5 km"), (5.0, 10.0, "5–10 km"), (10.0, 20.0, "10–20 km"), (20.0, 1e9, "≥ 20 km")];
    let tables: [(&str, &dyn Fn(&ShapeInfo) -> f64); 4] = [
        ("bearing from the summit (°)", &|r| r.bearing_deg),
        ("bearing as metres at the camera", &|r| r.bearing_deg.to_radians() * r.dist_km * 1e3),
        ("distance (%)", &|r| r.dist_pct),
        ("height (m)", &|r| r.height_m),
    ];
    for (title, f) in tables {
        writeln!(md, "#### σ {title}\n").unwrap();
        md += "| distance |";
        for r in &a.e3_radii {
            write!(md, " r {r} km |").unwrap();
        }
        md += "\n|---|";
        md += &"---|".repeat(a.e3_radii.len());
        md += "\n";
        for (lo, hi, label) in buckets {
            write!(md, "| {label} |").unwrap();
            for &r in &a.e3_radii {
                let v: Vec<f64> = rows
                    .iter()
                    .filter(|x| x.radius_km == r && x.dist_km >= lo && x.dist_km < hi)
                    .map(f)
                    .collect();
                if v.is_empty() {
                    md += " |";
                } else {
                    write!(md, " {} ({}) |", fmt(quant(v.clone(), 0.5)), v.len()).unwrap();
                }
            }
            md += "\n";
        }
        md += "\n";
    }
    md
}

pub(crate) fn e3_csv(rows: &[ShapeInfo]) -> String {
    let mut csv = String::from("id,agl_m,dist_km,prominence_m,radius_km,n_obs,bearing_deg,dist_pct,height_m\n");
    for r in rows {
        writeln!(
            csv,
            "{},{:.1},{:.3},{:.0},{},{},{:.4},{:.3},{:.2}",
            r.id, r.agl, r.dist_km, r.prominence, r.radius_km, r.n_obs, r.bearing_deg, r.dist_pct, r.height_m
        )
        .unwrap();
    }
    csv
}
