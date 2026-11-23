//! `vote-probe`: diagnostics of skyline-fingerprint voting (docs/experiments/vote.md) on the
//! bench-pose cases, using the truth (so not a method):
//!
//! 1. **Yaw at the truth**: the skyline rendered over the full circle at the true position
//!    and height; does full-circle voting put the true yaw offset (within 2°) first, or in
//!    its top 5? Compared with a dense full-circle yaw × pitch search of the same curve.
//! 2. **Proposal recall**: the vote index of the `vote` method around the prior; at what rank
//!    does the first proposal near the truth (position, height, yaw) appear?

use crate::bench_pose::{self, Case, VOTE_RINGS};
use crate::common::Res;
use crate::geopose3k::wrap_deg;
use clap::Args as ClapArgs;
use geo_util::EnuFrame;
use monoplot::camera::az_el;
use monoplot::fingerprint::{Curve, Index, VoteOptions};
use monoplot::horizon::camera_sector;
use monoplot::vote::{
    observed_landmarks, render_stack, IndexOptions, Proposal, StackOptions, VoteIndex,
    INDEX_HEIGHTS_M,
};
use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Instant;
use terrain::Terrain;

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub bench: bench_pose::Args,
    /// Rings of the index grid.
    #[arg(long, default_value_t = VOTE_RINGS)]
    pub rings: i32,
    /// Azimuth bins (over 360°) of the index skylines.
    #[arg(long, default_value_t = 720)]
    pub bins: usize,
    #[arg(long, default_value_t = 0.02)]
    pub rel_step: f64,
    /// Skip experiment 2 (the index around the prior).
    #[arg(long)]
    pub no_index: bool,
    /// CSV output (default: <out-dir>/<suite>-vote-probe.csv).
    #[arg(long)]
    pub csv: Option<PathBuf>,
}

/// Yaw within this (deg) of the truth counts as found.
const YAW_OK_DEG: f64 = 2.0;
const TOP_KS: [usize; 7] = [1, 3, 5, 10, 20, 50, 100];

struct Row {
    offset: f64,
    agl: f64,
    obs_landmarks: usize,
    /// Experiment 1: rank (1-based) of the first yaw peak within 2° (0 = none).
    vote_rank: usize,
    dense_rank: usize,
    /// Experiment 2 ranks (0 = not found): the nearest cell (any height/yaw); a cell within
    /// one spacing with height within one rung and yaw within 2°.
    cell_rank: usize,
    near_rank: usize,
    /// Near rank with votes normalised by the item's total; nearest-cell and near rank after
    /// rescoring every proposal by its misfit.
    near_norm: usize,
    cell_rescore: usize,
    near_rescore: usize,
    best_misfit: f64,
    render_ms: f64,
    rescore_ms: f64,
    proposals: usize,
    build_ms: f64,
    query_ms: f64,
}

/// Rank of the first of the (best-first) yaw peaks within [`YAW_OK_DEG`] of `truth`.
fn rank_of(peaks: &[f64], truth: f64) -> usize {
    peaks
        .iter()
        .position(|y| wrap_deg(y - truth).abs() <= YAW_OK_DEG)
        .map_or(0, |i| i + 1)
}

/// Dense yaw × pitch search of the observed directions against a full-circle skyline
/// (capped absolute misfit): the best yaw offsets, 3° apart, best first.
fn dense_peaks(dirs: &[(f64, f64)], sky: &[f64], n: usize) -> Vec<f64> {
    let bins = sky.len();
    let at = |az: f64| {
        let f = az.rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU * bins as f64;
        let i0 = f.floor() as usize % bins;
        let t = f - f.floor();
        sky[i0] * (1.0 - t) + sky[(i0 + 1) % bins] * t
    };
    let cap = 1f64.to_radians();
    let step = 0.25f64;
    let mut best_per_yaw = Vec::new();
    for iy in 0..(360.0 / step) as usize {
        let dy = (iy as f64 * step).to_radians();
        let sk: Vec<f64> = dirs.iter().map(|&(a, _)| at(a + dy)).collect();
        let mut best = f64::INFINITY;
        for ip in -32..=32 {
            let dp = (ip as f64 * step).to_radians();
            let c: f64 = dirs
                .iter()
                .zip(&sk)
                .map(|(&(_, e), &s)| {
                    if s.is_nan() {
                        cap
                    } else {
                        (e + dp - s).abs().min(cap)
                    }
                })
                .sum();
            best = best.min(c);
        }
        best_per_yaw.push((best, wrap_deg(iy as f64 * step)));
    }
    best_per_yaw.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<f64> = Vec::new();
    for (_, y) in best_per_yaw {
        if out.len() == n {
            break;
        }
        if out.iter().all(|o| wrap_deg(o - y).abs() >= 3.0) {
            out.push(y);
        }
    }
    out
}

fn probe(a: &Args, c: &Case, terrain: &Terrain) -> Option<Row> {
    let (truth, prior) = (&c.truth.camera, &c.problem.prior);
    let yaw_true = wrap_deg(truth.orientation.yaw - prior.orientation.yaw);
    let pos = truth.position;
    let ground = terrain.elevation(pos.lon, pos.lat)?;
    let agl = (pos.alt - ground).max(1.0);

    // 1. Full-circle yaw at the true position and height.
    let st = render_stack(
        terrain,
        pos.lon,
        pos.lat,
        truth.refraction_k,
        &[agl],
        &StackOptions {
            bins: 1440,
            rel_step: 0.006,
            ..StackOptions::default()
        },
    )?;
    let obs = observed_landmarks(prior, &c.problem.skyline);
    let mut idx = Index::default();
    idx.add(0, &Curve::from_bins(&st.el[0]).landmarks(), true);
    let cands = idx.vote(
        &obs,
        &VoteOptions {
            yaw_half_deg: 180.0,
            pitch_half_deg: 8.0,
            peaks_per_item: 5,
        },
    );
    let vote_rank = rank_of(&cands.iter().map(|c| c.yaw_deg).collect::<Vec<_>>(), yaw_true);
    let n = c.problem.skyline.len();
    let dirs: Vec<(f64, f64)> = (0..n.min(96))
        .map(|i| az_el(&prior.pixel_to_enu_dir(c.problem.skyline[i * n / n.min(96)])))
        .collect();
    let dense_rank = rank_of(&dense_peaks(&dirs, &st.el[0], 5), yaw_true);

    // 2. The vote index around the prior.
    let mut row = Row {
        offset: c.offset_m,
        agl: c.truth.agl_m,
        obs_landmarks: obs.len(),
        vote_rank,
        dense_rank,
        cell_rank: 0,
        near_rank: 0,
        near_norm: 0,
        cell_rescore: 0,
        near_rescore: 0,
        best_misfit: f64::NAN,
        render_ms: 0.0,
        rescore_ms: 0.0,
        proposals: 0,
        build_ms: 0.0,
        query_ms: 0.0,
    };
    if a.no_index {
        return Some(row);
    }
    let yaw_half = c.problem.solve.yaw_search_deg;
    let iopts = IndexOptions {
        radius_m: c.problem.radius_m,
        rings: a.rings,
        heights_agl: INDEX_HEIGHTS_M.to_vec(),
        stack: StackOptions {
            bins: a.bins,
            rel_step: a.rel_step,
            sector: camera_sector(prior, (yaw_half + 3.0).to_radians()),
            ..StackOptions::default()
        },
    };
    let vi = VoteIndex::build(terrain, prior.position, prior.refraction_k, &iopts);
    let vote = VoteOptions {
        yaw_half_deg: yaw_half,
        pitch_half_deg: 10.0,
        peaks_per_item: 2,
    };
    let t = Instant::now();
    let props = vi.query(prior, &c.problem.skyline, &vote, 0);
    row.query_ms = t.elapsed().as_secs_f64() * 1e3;
    let t = Instant::now();
    let rescored = vi.query(prior, &c.problem.skyline, &vote, usize::MAX);
    row.rescore_ms = t.elapsed().as_secs_f64() * 1e3;
    let mut normed = props.clone();
    normed.sort_by(|a, b| {
        let s = |p: &Proposal| p.candidate.votes / (p.candidate.total + 1.0).sqrt();
        s(b).total_cmp(&s(a))
    });
    row.build_ms = vi.build_ms;
    row.render_ms = vi.render_ms;
    row.proposals = props.len();
    let frame = EnuFrame::new(prior.position);
    let te = frame.geodetic_to_enu(pos);
    let dist = |cell: usize| {
        let e = vi.cells[cell].en;
        (e[0] - te.x).hypot(e[1] - te.y)
    };
    let nearest = (0..vi.cells.len()).min_by(|&i, &j| dist(i).total_cmp(&dist(j)))?;
    // The index rung nearest (in log) to the true altitude above each cell's ground.
    let rung = |cell: usize| {
        let h = (pos.alt - vi.cells[cell].ground).max(1.0);
        (0..vi.heights_agl.len())
            .min_by(|&i, &j| {
                (vi.heights_agl[i] / h)
                    .ln()
                    .abs()
                    .total_cmp(&(vi.heights_agl[j] / h).ln().abs())
            })
            .unwrap()
    };
    let spacing = vi.spacing_m;
    // (nearest-cell rank, near rank) of an ordering.
    let ranks = |props: &[Proposal]| {
        let (mut cell, mut near) = (0, 0);
        for (i, p) in props.iter().enumerate() {
            if cell == 0 && p.cell == nearest {
                cell = i + 1;
            }
            if near == 0
                && dist(p.cell) <= 1.01 * spacing
                && (p.height as i64 - rung(p.cell) as i64).abs() <= 1
                && wrap_deg(p.candidate.yaw_deg - yaw_true).abs() <= YAW_OK_DEG
            {
                near = i + 1;
            }
        }
        (cell, near)
    };
    (row.cell_rank, row.near_rank) = ranks(&props);
    row.near_norm = ranks(&normed).1;
    (row.cell_rescore, row.near_rescore) = ranks(&rescored);
    row.best_misfit = rescored.first().map_or(f64::NAN, |p| p.misfit_px);
    Some(row)
}

fn recall(rows: &[&Row], f: impl Fn(&Row) -> usize, k: usize) -> String {
    if rows.is_empty() {
        return "–".into();
    }
    let hit = rows.iter().filter(|r| (1..=k).contains(&f(r))).count();
    format!("{:.0}%", 100.0 * hit as f64 / rows.len() as f64)
}

fn table(title: &str, rows: &[Row], f: impl Fn(&Row) -> usize + Copy, ks: &[usize]) -> String {
    let mut s = format!("#### {title}\n\n| group | n |");
    for k in ks {
        let _ = write!(s, " top-{k} |");
    }
    s += "\n|---|---|";
    s += &"---|".repeat(ks.len());
    s += "\n";
    let mut groups: Vec<(String, Vec<&Row>)> = Vec::new();
    for off in bench_pose::OFFSETS_M {
        groups.push((
            format!("offset {off:.0} m"),
            rows.iter().filter(|r| r.offset == off).collect(),
        ));
    }
    for (label, lo, hi) in [
        ("AGL < 30 m", 0.0, 30.0),
        ("AGL 30–300 m", 30.0, 300.0),
        ("AGL ≥ 300 m", 300.0, f64::INFINITY),
    ] {
        groups.push((
            label.into(),
            rows.iter().filter(|r| (lo..hi).contains(&r.agl)).collect(),
        ));
    }
    groups.push(("all".into(), rows.iter().collect()));
    for (label, g) in groups {
        if g.is_empty() {
            continue;
        }
        let _ = write!(s, "| {label} | {} |", g.len());
        for &k in ks {
            let _ = write!(s, " {} |", recall(&g, f, k));
        }
        s += "\n";
    }
    s
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.bench.terrain.load()?;
    let cases = bench_pose::build_cases(&a.bench, &terrain)?;
    let suite = bench_pose::suite_name(&a.bench);
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.bench.inner_threads.max(1))
        .build()?;
    let mut csv = String::from(
        "suite,id,offset_m,true_agl_m,obs_landmarks,vote_rank,dense_rank,cell_rank,near_rank,near_norm,cell_rescore,near_rescore,best_misfit_px,proposals,build_ms,render_ms,query_ms,rescore_ms\n",
    );
    let mut rows = Vec::new();
    for (i, c) in cases.iter().enumerate() {
        let Some(r) = pool.install(|| probe(&a, c, &terrain)) else {
            eprintln!("{}: no terrain", c.id);
            continue;
        };
        let _ = writeln!(
            csv,
            "{suite},{},{},{:.1},{},{},{},{},{},{},{},{},{:.2},{},{:.0},{:.0},{:.1},{:.1}",
            c.id,
            r.offset,
            r.agl,
            r.obs_landmarks,
            r.vote_rank,
            r.dense_rank,
            r.cell_rank,
            r.near_rank,
            r.near_norm,
            r.cell_rescore,
            r.near_rescore,
            r.best_misfit,
            r.proposals,
            r.build_ms,
            r.render_ms,
            r.query_ms,
            r.rescore_ms
        );
        eprintln!(
            "{}/{} {} off {} agl {:.0}: lm {} vote {} dense {} | cell {} near {} norm {} | rescored cell {} near {} misfit {:.2} ({} props, build {:.0} ms (render {:.0}), query {:.0} ms, rescore {:.0} ms)",
            i + 1,
            cases.len(),
            c.id,
            r.offset,
            r.agl,
            r.obs_landmarks,
            r.vote_rank,
            r.dense_rank,
            r.cell_rank,
            r.near_rank,
            r.near_norm,
            r.cell_rescore,
            r.near_rescore,
            r.best_misfit,
            r.proposals,
            r.build_ms,
            r.render_ms,
            r.query_ms,
            r.rescore_ms
        );
        rows.push(r);
    }
    std::fs::create_dir_all(&a.bench.out_dir)?;
    let path = a
        .csv
        .clone()
        .unwrap_or_else(|| a.bench.out_dir.join(format!("{suite}-vote-probe.csv")));
    std::fs::write(&path, csv)?;
    let mut md = format!("### vote-probe {suite} (n {}, split {:?})\n\n", rows.len(), a.bench.split);
    md += &table(
        "1. Full-circle yaw voting at the true pose (yaw within 2°)",
        &rows,
        |r| r.vote_rank,
        &[1, 5],
    );
    md += "\n";
    md += &table(
        "1b. Dense full-circle yaw × pitch search, same skyline",
        &rows,
        |r| r.dense_rank,
        &[1, 5],
    );
    if !a.no_index {
        let near = "a cell within one spacing, height within one rung, yaw within 2°";
        for (title, f) in [
            ("2a. Nearest grid cell, ranked by votes".to_string(), (|r: &Row| r.cell_rank) as fn(&Row) -> usize),
            (format!("2b. Near ({near}), ranked by votes"), |r: &Row| r.near_rank),
            (format!("2c. Near, ranked by votes / √total"), |r: &Row| r.near_norm),
            ("2d. Nearest grid cell, ranked by rescored misfit".to_string(), |r: &Row| r.cell_rescore),
            (format!("2e. Near, ranked by rescored misfit"), |r: &Row| r.near_rescore),
        ] {
            md += "\n";
            md += &table(&title, &rows, f, &TOP_KS);
        }
        let med = |f: fn(&Row) -> f64| {
            let mut v: Vec<f64> = rows.iter().map(f).collect();
            v.sort_by(f64::total_cmp);
            v.get(v.len() / 2).copied().unwrap_or(0.0)
        };
        let _ = writeln!(
            md,
            "\nmedian ms: index build {:.0} (render {:.0}), vote {:.0}, vote + rescore all {:.0}",
            med(|r| r.build_ms),
            med(|r| r.render_ms),
            med(|r| r.query_ms),
            med(|r| r.rescore_ms)
        );
    }
    let md_path = path.with_extension("md");
    std::fs::write(&md_path, &md)?;
    println!("{md}\nwrote {} and {}", path.display(), md_path.display());
    Ok(())
}
