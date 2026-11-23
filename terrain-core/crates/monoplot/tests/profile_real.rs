//! Stored-profile skylines against true re-renders on real terrain:
//! `LOC_DEM=<alps pmtiles> cargo test --release -p monoplot --test profile_real -- --ignored
//! --nocapture`. Prints, per site, eye offset and height, how far the store's skyline is from
//! a panorama rendered at that eye (px at a 60° / 1024 px camera), and the store's cost.

use geo_util::{LocalSphere, LonLatAlt};
use monoplot::horizon::{HorizonOptions, Panorama};
use monoplot::profile::{ProfileOptions, ProfileStore};
use std::time::Instant;
use terrain::{PmtilesSource, Terrain, TileSource};

/// Focal length (px) of the synth-air camera: 1024 px over 60°.
const F_PX: f64 = 886.8;

const SITES: [(&str, f64, f64, f64); 4] = [
    ("zermatt valley", 7.70, 46.00, 160.0),
    ("gornergrat", 7.7845, 45.9836, 200.0),
    ("grindelwald slope", 8.06, 46.63, 170.0),
    ("lauterbrunnen", 7.91, 46.59, 120.0),
];

fn terrain() -> Terrain {
    let path = std::env::var("LOC_DEM").expect("set LOC_DEM to a PMTiles DEM");
    let src = PmtilesSource::open(path).unwrap();
    Terrain::new(vec![Box::new(src) as Box<dyn TileSource>], 2 << 30).unwrap()
}

fn quantiles(mut v: Vec<f64>) -> (f64, f64, f64) {
    v.sort_by(f64::total_cmp);
    let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
    (q(0.5), q(0.9), q(1.0))
}

#[test]
#[ignore]
fn profile_skyline_vs_rerender() {
    let t = terrain();
    let valid: f64 = std::env::var("PROFILE_VALID")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(750.0);
    let margin: f64 = std::env::var("PROFILE_MARGIN")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1.0);
    println!("valid radius {valid} m, prune margin {margin}");
    println!("site | offset m | agl m | median px | p90 px | max px | near %");
    for (name, lon, lat, yaw) in SITES {
        let h = HorizonOptions {
            sector: Some((f64::to_radians(yaw), f64::to_radians(30.0 + 38.0))),
            ..HorizonOptions::default()
        };
        let opts = ProfileOptions {
            prune_margin: margin,
            ..ProfileOptions::from_horizon(&h, valid, (1.0, 6000.0))
        };
        let s = ProfileStore::build(&t, lon, lat, 0.13, &opts).unwrap();
        let st = s.stats;
        println!(
            "{name}: build {:.0} ms (near mosaics {:.0}, far march {:.0}), near {} cells, far {} bins x {} samples, kept {} ({:.1}%), \
             memory {:.1} MB (uncompressed far {:.1} MB)",
            st.build_ms,
            st.near_ms,
            st.march_ms,
            st.grid_cells,
            st.bins,
            st.far_samples_per_bin,
            st.kept_samples,
            100.0 * st.kept_samples as f64 / (st.bins * st.far_samples_per_bin) as f64,
            st.memory_bytes as f64 / 1e6,
            (st.full_far_bytes + st.grid_cells * 4) as f64 / 1e6,
        );
        // Per-evaluation cost: far field + 96 queries across the central 60°.
        let g0 = s.site.alt;
        let eye = [100.0, -50.0, g0 + 1.6];
        let n_eval = 20;
        let t0 = Instant::now();
        let mut acc = 0.0;
        for k in 0..n_eval {
            let ff = s.far_field([eye[0] + k as f64, eye[1], eye[2]]);
            for q in 0..96 {
                let az = f64::to_radians(yaw - 30.0 + 60.0 * q as f64 / 96.0);
                acc += s.sky(&ff, az).map_or(0.0, |v| v.el + v.grad[0]);
            }
        }
        let per = t0.elapsed().as_secs_f64() * 1e3 / n_eval as f64;
        let t0 = Instant::now();
        for k in 0..n_eval {
            let _ = s.far_field([eye[0] + k as f64, eye[1], eye[2]]);
        }
        let far_ms = t0.elapsed().as_secs_f64() * 1e3 / n_eval as f64;
        println!("  eval: {per:.2} ms (far field {far_ms:.2} ms) [{acc:.1}]");
        let sphere = LocalSphere::new(s.site, 0.13);
        for (oi, off) in [0.0, 50.0, 100.0, 200.0, 400.0, 800.0, 1200.0].into_iter().enumerate() {
            if off > opts.reach_radius() {
                continue;
            }
            for agl in [1.6, 20.0, 200.0, 2000.0] {
                // Offset across the view direction and towards it, alternately.
                let dir = f64::to_radians(yaw + if oi % 2 == 0 { 90.0 } else { 0.0 });
                let (e, n) = (off * dir.sin(), off * dir.cos());
                let Some((g, _, _)) = s.ground(e, n) else {
                    continue;
                };
                let (plon, plat) = if off == 0.0 {
                    (lon, lat)
                } else {
                    sphere.destination(dir, off)
                };
                let pos = LonLatAlt::new(plon, plat, g + agl);
                let ho = h.reach_for_height(agl);
                let pano = Panorama::render(&t, pos, 0.13, &ho);
                let ff = s.far_field([e, n, g + agl]);
                let mut near = 0usize;
                let d: Vec<f64> = (0..s.bins())
                    .map(|j| s.bin_azimuth(j))
                    .filter(|&az| s.covers(az, f64::to_radians(5.0)))
                    .filter_map(|az| {
                        let v = s.sky(&ff, az)?;
                        near += v.near as usize;
                        Some((v.el - pano.skyline_el(az)?).abs() * F_PX)
                    })
                    .collect();
                let n_d = d.len();
                let (med, p90, max) = quantiles(d);
                println!(
                    "{name} | {off:.0} | {agl} | {med:.3} | {p90:.3} | {max:.2} | {:.0}",
                    100.0 * near as f64 / n_d as f64
                );
            }
        }
    }
}
