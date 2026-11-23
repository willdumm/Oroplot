//! `bench-skyline`: times the full panorama renderer against the skyline-only renderer
//! ([`monoplot::skyline_fast`]) at many positions and heights, checks that their skylines
//! agree, and breaks the full renderer's time down (tile loading, track geometry,
//! sampling, the rest of the march).

use crate::bench_pose::anchor_positions;
use crate::common::{Res, TerrainArgs};
use crate::geopose3k::{percentile, SplitMix};
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LocalSphere, LonLatAlt, DEFAULT_REFRACTION_K};
use monoplot::anneal::HeightPanorama;
use monoplot::horizon::{HorizonOptions, Panorama};
use std::fmt::Write as _;
use monoplot::skyline_fast::{render_skyline_stats, render_skylines};
use nalgebra::Vector3;
use std::hint::black_box;
use std::path::PathBuf;
use std::time::Instant;
use terrain::{Terrain, Track};

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// GeoPose3K sample directories (positions are drawn near their GT positions).
    #[arg(long)]
    data: PathBuf,
    #[arg(long, value_name = "CSV")]
    terrain_px_from: Option<PathBuf>,
    /// Positions (each rendered at every height).
    #[arg(long, default_value_t = 20)]
    n: usize,
    /// Heights above the DEM (m).
    #[arg(long, value_delimiter = ',', default_value = "1.6,30,300,1500,3000")]
    heights: Vec<f64>,
    /// Azimuth bins over 360°.
    #[arg(long, default_value_t = 3600)]
    bins: usize,
    /// March step and bins this many times coarser (as the searches' coarse passes).
    #[arg(long, default_value_t = 1.0)]
    coarse: f64,
    /// Rayon threads per render.
    #[arg(long, default_value_t = 1)]
    threads: usize,
    /// Also break the full renderer's time down (sequential, slower).
    #[arg(long)]
    profile: bool,
    /// Compare height-continuous panoramas (full render from the top vs a fast stack).
    #[arg(long)]
    hull: bool,
    /// `--hull`: top height and lowest stack height (m), and stack sizes to try.
    #[arg(long, default_value_t = 4000.0)]
    hull_top: f64,
    #[arg(long, default_value_t = 1.6)]
    hull_lo: f64,
    #[arg(long, value_delimiter = ',', default_value = "8,12,16,24")]
    hull_stacks: Vec<usize>,
    #[arg(long, default_value = "bench-skyline")]
    seed: String,
}

struct Row {
    agl: f64,
    cold_s: f64,
    full_s: f64,
    fast_s: f64,
    max_arcmin: f64,
    med_arcmin: f64,
    bins_differ: usize,
    full_samples: u64,
    fast_samples: u64,
    bounds: u64,
    profile: Option<[f64; 3]>,
}

/// Samples the full renderer takes per bin (its march with the same early stop).
fn full_march_samples(t: &Terrain, sphere: &LocalSphere, az: f64, o: &HorizonOptions) -> u32 {
    let track = Track::new(t, sphere, az);
    let mut s = t.sampler();
    let mut max_tan = f64::NEG_INFINITY;
    let (mut d, mut n) = (o.min_dist, 0u32);
    while d <= o.max_dist {
        n += 1;
        if n.is_multiple_of(16) && max_tan.is_finite() && {
            let el = max_tan.atan();
            el + d / sphere.effective_radius(az) >= 0.0
                && sphere
                    .ray_height(az, el, d)
                    .is_none_or(|h| h > o.max_terrain_height)
        } {
            break;
        }
        if let Some(h) = track.elevation(&mut s, d) {
            max_tan = max_tan.max(track.tan_elevation(d, h));
        }
        d += o.min_step.max(d * o.rel_step);
    }
    n
}

/// Seconds spent over all bins on: track geometry only, geometry + sampling, and
/// geometry + sampling + elevation angle, for the full renderer's sample counts.
fn profile_full(t: &Terrain, origin: LonLatAlt, o: &HorizonOptions) -> [f64; 3] {
    let sphere = LocalSphere::new(origin, DEFAULT_REFRACTION_K);
    let azs: Vec<f64> = (0..o.bins)
        .map(|i| i as f64 * std::f64::consts::TAU / o.bins as f64)
        .collect();
    let counts: Vec<u32> = azs
        .iter()
        .map(|&az| full_march_samples(t, &sphere, az, o))
        .collect();
    let mut out = [0.0; 3];
    for (k, slot) in out.iter_mut().enumerate() {
        let mut s = t.sampler();
        let t0 = Instant::now();
        for (&az, &n) in azs.iter().zip(&counts) {
            let track = Track::new(t, &sphere, az);
            let mut d = o.min_dist;
            let mut acc = 0.0;
            for _ in 0..n {
                match k {
                    0 => {
                        let (x, y) = track.mercator(d);
                        acc += x + y;
                    }
                    1 => acc += track.elevation(&mut s, d).unwrap_or(0.0),
                    _ => {
                        if let Some(h) = track.elevation(&mut s, d) {
                            acc = acc.max(track.tan_elevation(d, h));
                        }
                    }
                }
                d += o.min_step.max(d * o.rel_step);
            }
            black_box(acc);
        }
        *slot = t0.elapsed().as_secs_f64();
    }
    out
}

fn skyline_diff(a: &Panorama, b: &Panorama) -> (f64, f64, usize) {
    let mut diffs = Vec::new();
    let mut differ = 0;
    for i in 0..a.bins {
        match (a.profile(i).last(), b.profile(i).last()) {
            (Some(x), Some(y)) => diffs.push(((x.el - y.el) as f64).abs().to_degrees() * 60.0),
            (None, None) => {}
            _ => differ += 1,
        }
    }
    let max = diffs.iter().copied().fold(0.0, f64::max);
    (max, median(diffs), differ)
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    let anchors = anchor_positions(&a.data, a.terrain_px_from.as_deref())?;
    if a.hull {
        return hull_probe(&a, &terrain, &anchors);
    }
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let mut r = SplitMix::new(&a.seed);
    let mut rows = Vec::new();
    let mut pos_done = 0;
    let mut multi = Vec::new();
    while pos_done < a.n {
        let (lon, lat) = anchors[(r.next_u64() % anchors.len() as u64) as usize];
        let (dist, dir) = (3000.0 * r.unit().sqrt(), r.unit() * std::f64::consts::TAU);
        let p = EnuFrame::new(LonLatAlt::new(lon, lat, 0.0))
            .enu_to_geodetic(&Vector3::new(dist * dir.sin(), dist * dir.cos(), 0.0));
        let Some(ground) = terrain.elevation(p.lon, p.lat) else {
            continue;
        };
        pos_done += 1;
        let mut fulls = Vec::new();
        for &agl in &a.heights {
            let origin = LonLatAlt::new(p.lon, p.lat, ground + agl);
            let base = HorizonOptions::default().reach_for_height(agl);
            let opts = HorizonOptions {
                bins: (a.bins as f64 / a.coarse).ceil() as usize,
                rel_step: base.rel_step * a.coarse,
                ..base
            };
            let render = || Panorama::render(&terrain, origin, DEFAULT_REFRACTION_K, &opts);
            let t0 = Instant::now();
            pool.install(render);
            let cold_s = t0.elapsed().as_secs_f64();
            let t0 = Instant::now();
            let full = pool.install(render);
            let full_s = t0.elapsed().as_secs_f64();
            // Warm the pyramids (built once per tile, like tile decoding).
            pool.install(|| render_skyline_stats(&terrain, origin, DEFAULT_REFRACTION_K, &opts));
            let t0 = Instant::now();
            let (fast, stats) = pool
                .install(|| render_skyline_stats(&terrain, origin, DEFAULT_REFRACTION_K, &opts));
            let fast_s = t0.elapsed().as_secs_f64();
            let (max_arcmin, med_arcmin, bins_differ) = skyline_diff(&full, &fast);
            let sphere = LocalSphere::new(origin, DEFAULT_REFRACTION_K);
            let full_samples: u64 = (0..opts.bins)
                .map(|i| {
                    let az = i as f64 * std::f64::consts::TAU / opts.bins as f64;
                    full_march_samples(&terrain, &sphere, az, &opts) as u64
                })
                .sum();
            let profile = a.profile.then(|| profile_full(&terrain, origin, &opts));
            let row = Row {
                agl,
                cold_s,
                full_s,
                fast_s,
                max_arcmin,
                med_arcmin,
                bins_differ,
                full_samples,
                fast_samples: stats.samples,
                bounds: stats.bounds,
                profile,
            };
            println!(
                "{:.5},{:.5} agl {:>6.1}: cold {:.3}s full {:.3}s fast {:.4}s ({:.1}x) | samples {} -> {} (+{} bounds) | dEl max {:.4}' med {:.4}' differ {}{}",
                p.lon,
                p.lat,
                agl,
                cold_s,
                full_s,
                fast_s,
                full_s / fast_s,
                full_samples,
                stats.samples,
                stats.bounds,
                max_arcmin,
                med_arcmin,
                bins_differ,
                profile.map_or(String::new(), |q| format!(
                    " | profile geom {:.3}s +sample {:.3}s +angle {:.3}s",
                    q[0], q[1], q[2]
                )),
            );
            fulls.push(full);
            rows.push(row);
        }
        // All heights in one march.
        let base = HorizonOptions::default();
        let opts = HorizonOptions {
            bins: (a.bins as f64 / a.coarse).ceil() as usize,
            rel_step: base.rel_step * a.coarse,
            ..base
        };
        let views: Vec<(f64, f64)> = a
            .heights
            .iter()
            .map(|&h| (ground + h, base.reach_for_height(h).max_dist))
            .collect();
        let t0 = Instant::now();
        let (panos, stats) = pool.install(|| {
            render_skylines(&terrain, p.lon, p.lat, &views, DEFAULT_REFRACTION_K, &opts)
        });
        let multi_s = t0.elapsed().as_secs_f64();
        let worst = panos
            .iter()
            .zip(&fulls)
            .map(|(m, f)| skyline_diff(f, m).0)
            .fold(0.0, f64::max);
        let n = rows.len();
        let singles: f64 = rows[n - views.len()..].iter().map(|r| r.fast_s).sum();
        let full: f64 = rows[n - views.len()..].iter().map(|r| r.full_s).sum();
        println!(
            "  all {} heights in one march: {multi_s:.4}s (singles {singles:.4}s, full {full:.3}s: {:.1}x) | samples {} (+{} bounds) | max dEl {worst:.4}'",
            views.len(),
            full / multi_s,
            stats.samples,
            stats.bounds
        );
        multi.push((multi_s, singles, full, worst));
    }
    println!(
        "\n| AGL m | n | cold s | full s | fast s | speedup (med) | samples full / fast | bounds | max dEl ' | med dEl ' | bins differing |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|");
    for &h in a.heights.iter().chain([f64::NAN].iter()) {
        let sel: Vec<&Row> = rows
            .iter()
            .filter(|r| h.is_nan() || r.agl == h)
            .collect();
        let med = |f: &dyn Fn(&Row) -> f64| {
            median(sel.iter().map(|r| f(r)).collect())
        };
        println!(
            "| {} | {} | {:.3} | {:.3} | {:.4} | {:.1}x | {:.0} / {:.0} | {:.0} | {:.4} | {:.4} | {} |",
            if h.is_nan() { "all".into() } else { format!("{h}") },
            sel.len(),
            med(&|r| r.cold_s),
            med(&|r| r.full_s),
            med(&|r| r.fast_s),
            med(&|r| r.full_s / r.fast_s),
            med(&|r| r.full_samples as f64),
            med(&|r| r.fast_samples as f64),
            med(&|r| r.bounds as f64),
            sel.iter().map(|r| r.max_arcmin).fold(0.0, f64::max),
            med(&|r| r.med_arcmin),
            sel.iter().map(|r| r.bins_differ).sum::<usize>(),
        );
    }
    if !multi.is_empty() {
        let med = |k: usize| {
            median(
                multi
                    .iter()
                    .map(|m| [m.0, m.1, m.2][k])
                    .collect(),
            )
        };
        println!(
            "\nall heights in one march (median per position): {:.4}s vs {:.4}s as single fast renders vs {:.3}s full ({:.1}x); worst dEl {:.4}'",
            med(0),
            med(1),
            med(2),
            med(2) / med(0),
            multi.iter().map(|m| m.3).fold(0.0, f64::max)
        );
    }
    if a.profile {
        let sum = |k: usize| rows.iter().map(|r| r.profile.unwrap()[k]).sum::<f64>();
        let full: f64 = rows.iter().map(|r| r.full_s).sum();
        let cold: f64 = rows.iter().map(|r| r.cold_s).sum();
        println!(
            "\nprofile (sums over renders, 1 thread): cold render {cold:.2}s, warm {full:.2}s; track geometry {:.2}s, + bilinear sampling {:.2}s, + elevation angle {:.2}s",
            sum(0),
            sum(1),
            sum(2)
        );
    }
    Ok(())
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    percentile(&v, 0.5)
}

/// `--hull`: the height-continuous panorama of the `anneal` search
/// ([`HeightPanorama`]) built from one full render at the top height, against one built
/// from a skyline-only march at a stack of heights ([`HeightPanorama::render_fast`]). Both
/// are compared with direct full renders at heights between the stack's (the skyline of
/// a camera there): time per build and skyline error.
fn hull_probe(a: &Args, terrain: &Terrain, anchors: &[(f64, f64)]) -> Res<()> {
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let mut r = SplitMix::new(&a.seed);
    let top = a.hull_top;
    let lo = a.hull_lo;
    let evals: Vec<f64> = (0..13)
        .map(|k| lo * 1.05 * ((top * 0.9) / (lo * 1.05)).powf(k as f64 / 12.0))
        .collect();
    let stacks = a.hull_stacks.clone();
    // Per method: build seconds, and |dEl| (degrees) over every eval height and bin.
    let mut times: Vec<Vec<f64>> = vec![Vec::new(); stacks.len() + 1];
    let mut errs: Vec<Vec<f64>> = vec![Vec::new(); stacks.len() + 1];
    let mut done = 0;
    while done < a.n {
        let (lon, lat) = anchors[(r.next_u64() % anchors.len() as u64) as usize];
        let (dist, dir) = (3000.0 * r.unit().sqrt(), r.unit() * std::f64::consts::TAU);
        let p = EnuFrame::new(LonLatAlt::new(lon, lat, 0.0))
            .enu_to_geodetic(&Vector3::new(dist * dir.sin(), dist * dir.cos(), 0.0));
        let Some(ground) = terrain.elevation(p.lon, p.lat) else {
            continue;
        };
        done += 1;
        let base = HorizonOptions::default();
        let opts = HorizonOptions {
            bins: (a.bins as f64 / a.coarse).ceil() as usize,
            rel_step: base.rel_step * a.coarse,
            sector: Some((r.unit() * std::f64::consts::TAU, 75f64.to_radians())),
            ..base
        };
        let top_o = LonLatAlt::new(p.lon, p.lat, ground + top);
        let k = DEFAULT_REFRACTION_K;
        // Warm tiles and pyramids.
        pool.install(|| HeightPanorama::render(terrain, top_o, k, &opts.reach_for_height(top)));
        let mut hps = Vec::new();
        let t0 = Instant::now();
        hps.push(pool.install(|| {
            HeightPanorama::render(terrain, top_o, k, &opts.reach_for_height(top))
        }));
        times[0].push(t0.elapsed().as_secs_f64());
        for (j, &n) in stacks.iter().enumerate() {
            let agls: Vec<f64> = (0..n)
                .map(|i| lo * (top / lo).powf(i as f64 / (n - 1) as f64))
                .collect();
            pool.install(|| HeightPanorama::render_fast(terrain, p.lon, p.lat, ground, &agls, k, &opts));
            let t0 = Instant::now();
            hps.push(pool.install(|| {
                HeightPanorama::render_fast(terrain, p.lon, p.lat, ground, &agls, k, &opts)
            }));
            times[j + 1].push(t0.elapsed().as_secs_f64());
        }
        let mut line = format!("{:.5},{:.5}:", p.lon, p.lat);
        for &agl in &evals {
            let z = ground + agl;
            let want = Panorama::render(
                terrain,
                LonLatAlt::new(p.lon, p.lat, z),
                k,
                &opts.reach_for_height(agl),
            );
            for (m, hp) in hps.iter().enumerate() {
                let mut worst = 0.0f64;
                for i in 0..opts.bins {
                    let az = want.bin_azimuth(i);
                    if let (Some(w), Some((g, _))) = (want.skyline_el(az), hp.sky(az, z, [0.0, 0.0])) {
                        if want.profile(i).is_empty() {
                            continue;
                        }
                        let e = (g - w).abs().to_degrees();
                        errs[m].push(e);
                        worst = worst.max(e);
                    }
                }
                if m == 0 || m == hps.len() - 1 {
                    let _ = write!(line, " {agl:.0}m:{worst:.3}°");
                }
            }
        }
        println!("{line}");
    }
    println!("\nhull probe: top {top} m, stack from {lo} m, bins {}, coarse {}, n {}", a.bins, a.coarse, a.n);
    println!("| method | build s (med) | |dEl| med ° | p99 ° | p99.9 ° | max ° | > 0.05° |");
    println!("|---|---|---|---|---|---|---|");
    for (m, (t, e)) in times.iter().zip(&mut errs).enumerate() {
        e.sort_by(f64::total_cmp);
        let name = if m == 0 {
            "full render from top".to_string()
        } else {
            format!("fast stack, {} heights", stacks[m - 1])
        };
        let over = e.iter().filter(|&&v| v > 0.05).count() as f64 / e.len().max(1) as f64;
        println!(
            "| {name} | {:.3} | {:.4} | {:.4} | {:.4} | {:.4} | {:.3}% |",
            median(t.clone()),
            percentile(e, 0.5),
            percentile(e, 0.99),
            percentile(e, 0.999),
            e.last().copied().unwrap_or(f64::NAN),
            100.0 * over
        );
    }
    Ok(())
}
