mod common;

use common::*;
use geo_util::LonLatAlt;
use monoplot::camera::az_el;
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use std::time::Instant;
use terrain::synthetic::{peaks_fn, terrain_from_fn, Peak};

/// From above every summit the horizon line first descends towards the terrain, so the
/// march must not stop just because the line is higher than the highest terrain.
#[test]
fn skyline_from_an_aircraft_matches_brute_force() {
    let peak = Peak {
        lon: LON + 0.3,
        lat: LAT,
        height: 3000.0,
        sigma: 3000.0,
    };
    let t = terrain_from_fn(peaks_fn(0.0, vec![peak]), 13);
    let origin = LonLatAlt::new(LON, LAT, 10_000.0);
    let opts = HorizonOptions::default().reach_for_height(10_000.0);
    let pano = Panorama::render(&t, origin, 0.13, &opts);
    let mut s = t.sampler();
    for az in [0.0, std::f64::consts::FRAC_PI_2, 3.0] {
        let expected = (1..120_000)
            .map(|i| i as f64 * 5.0)
            .filter(|&d| d <= opts.max_dist)
            .map(|d| {
                let (lon, lat) = pano.sphere.destination(az, d);
                pano.sphere
                    .elevation_angle(az, d, s.elevation(lon, lat).unwrap())
            })
            .fold(f64::NEG_INFINITY, f64::max);
        let got = pano.skyline_el(az).unwrap();
        assert!(
            (got - expected).abs() < 0.02f64.to_radians(),
            "az {az}: {} vs {}",
            got.to_degrees(),
            expected.to_degrees()
        );
    }
}

#[test]
fn single_peak_skyline_matches_geometry() {
    let peak = Peak {
        lon: LON + 0.1,
        lat: LAT + 0.1,
        height: 2000.0,
        sigma: 1500.0,
    };
    let t = terrain_from_fn(peaks_fn(0.0, vec![peak]), 15);
    let origin = LonLatAlt::new(LON, LAT, 2.0);
    let pano = Panorama::render(&t, origin, 0.13, &HorizonOptions::default());
    let frame = geo_util::EnuFrame::new(origin);
    let v = frame.geodetic_to_enu(LonLatAlt::new(peak.lon, peak.lat, 0.0));
    let (az, _) = az_el(&v);
    let d = v.x.hypot(v.y);
    // The silhouette sits a little in front of the summit, so take the
    // brute-force maximum angle along the azimuth.
    let mut s = t.sampler();
    let expected = (1..40_000)
        .map(|i| i as f64 * 0.5)
        .map(|dd| {
            let (lon, lat) = pano.sphere.destination(az, dd);
            pano.sphere
                .elevation_angle(az, dd, s.elevation(lon, lat).unwrap())
        })
        .fold(f64::NEG_INFINITY, f64::max);
    let got = pano.skyline_el(az).unwrap();
    assert!(
        (got - expected).abs() < 0.02f64.to_radians(),
        "{} vs {}",
        got.to_degrees(),
        expected.to_degrees()
    );
    let sky = pano.skyline();
    let at_peak = sky
        .iter()
        .min_by(|a, b| (a.az - az).abs().total_cmp(&(b.az - az).abs()))
        .unwrap();
    assert!(
        (at_peak.d - d).abs() < 1500.0,
        "skyline distance {} vs summit {d}",
        at_peak.d
    );
    // Facing away from the peak the skyline is the flat plain's horizon, below 0°.
    let away = pano.skyline_el(az + std::f64::consts::PI).unwrap();
    assert!(
        away < 0.0 && away > -0.2f64.to_radians(),
        "{}",
        away.to_degrees()
    );
}

#[test]
fn near_hill_in_front_of_far_mountains_is_a_ridge() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    let pano = Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    // Towards the 300 m hill at (2 km E, 3 km N), with the 2200 m peak beyond.
    let az = 2f64.atan2(3.0);
    let near: Vec<_> = pano
        .ridges()
        .into_iter()
        .filter(|r| (r.az - az).abs() < 0.2f64.to_radians() && r.d < 6000.0)
        .collect();
    assert!(!near.is_empty(), "no ridge found on the near hill");
    let sky = pano.skyline_el(az).unwrap();
    assert!(near.iter().all(|r| r.el < sky));
}

#[test]
fn skyline_row_lies_on_panorama_skyline() {
    let t = range();
    let cam = true_camera(&t, 10.0, 2.0, 1.5);
    let pano = Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    let mut found = 0;
    for x in (0..W).step_by(50) {
        let Some(y) = skyline_row(&cam, &pano, x as f64 + 0.5) else {
            continue;
        };
        found += 1;
        let (az, el) = az_el(&cam.pixel_to_enu_dir([x as f64 + 0.5, y]));
        let sky = pano.skyline_el(az).unwrap();
        assert!(
            (el - sky).abs() * 1400.0 < 0.05,
            "column {x}: {} px off",
            (el - sky) * 1400.0
        );
    }
    assert!(found > 25, "skyline only found in {found} columns");
}

#[test]
fn skyline_parallax_correction_matches_moved_viewpoint() {
    let t = range();
    let cam = true_camera(&t, 10.0, 2.0, 1.5);
    let opts = HorizonOptions::default();
    let pano = Panorama::render(&t, cam.position, cam.refraction_k, &opts);
    let offset = nalgebra::Vector3::new(30.0, -20.0, 10.0);
    let moved = cam.frame().enu_to_geodetic(&offset);
    let truth = Panorama::render(&t, moved, cam.refraction_k, &opts);
    let (mut raw, mut corrected) = (Vec::new(), Vec::new());
    for i in 0..360 {
        let az = (i as f64 + 0.5).to_radians();
        let (Some(want), Some(stale), Some(fixed)) = (
            truth.skyline_el(az),
            pano.skyline_el(az),
            pano.skyline_el_from(&offset, az),
        ) else {
            continue;
        };
        raw.push((stale - want).abs().to_degrees());
        corrected.push((fixed - want).abs().to_degrees());
    }
    let median = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    let (raw, corrected) = (median(&mut raw), median(&mut corrected));
    println!("median skyline error: stale {raw:.4}°, corrected {corrected:.4}°");
    assert!(
        corrected < raw / 4.0,
        "stale {raw}°, corrected {corrected}°"
    );
    assert!(corrected < 0.01, "corrected {corrected}°");
}

#[test]
fn panorama_render_time() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    // Warm the tile cache, then time a second render as the session would see it.
    Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    let start = Instant::now();
    let pano = Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    let ms = start.elapsed().as_secs_f64() * 1000.0;
    println!(
        "360° panorama, {} bins: {ms:.0} ms, {} KiB",
        pano.bins,
        pano.memory_bytes() / 1024
    );
    assert!(ms < 3000.0, "{ms} ms");
}

/// Single-threaded throughput probe: `RAYON_NUM_THREADS=1 cargo test --release
/// --test horizon panorama_profile -- --ignored --nocapture`, read CPU time.
#[test]
#[ignore]
fn panorama_profile() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    let start = Instant::now();
    for _ in 0..3 {
        Panorama::render(
            &t,
            cam.position,
            cam.refraction_k,
            &HorizonOptions::default(),
        );
    }
    println!(
        "3 renders: {:.0} ms wall",
        start.elapsed().as_secs_f64() * 1000.0
    );
    println!("tile loads: {}", t.tile_loads());
}

#[test]
#[ignore]
fn sample_component_costs() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    let sphere = cam.sphere();
    let n = 1_000_000;
    let ds: Vec<f64> = (0..n).map(|i| 1000.0 + (i % 5000) as f64 * 2.0).collect();
    let time = |name: &str, f: &mut dyn FnMut(f64) -> f64| {
        let start = Instant::now();
        let mut acc = 0.0;
        for &d in &ds {
            acc += f(d);
        }
        println!(
            "{name}: {:.0} ns/call ({acc:.1})",
            start.elapsed().as_secs_f64() * 1e9 / n as f64
        );
    };
    time("destination", &mut |d| sphere.destination(0.3, d).0);
    time("elevation_angle", &mut |d| {
        sphere.elevation_angle(0.3, d, 1000.0)
    });
    time("zoom_for_distance", &mut |d| {
        t.zoom_for_distance(46.0, d) as f64
    });
    let mut s = t.sampler();
    time("elevation_at_zoom z12", &mut |d| {
        s.elevation_at_zoom(8.0 + d * 1e-7, 46.0, 12).unwrap()
    });
    time("elevation_along", &mut |d| {
        s.elevation_along(&sphere, 0.3, d).unwrap().2
    });
}

#[test]
#[ignore]
fn track_sample_cost() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    let sphere = cam.sphere();
    let mut s = t.sampler();
    let tr = terrain::Track::new(&t, &sphere, 0.3);
    for i in 0..200 {
        let w = terrain::Track::new(&t, &sphere, 0.3);
        let _ = w.elevation(&mut s, 10.0 * 1.05f64.powi(i));
    }
    for _ in 0..2 {
        let start = Instant::now();
        let (mut d, mut n, mut acc) = (10.0, 0, 0.0);
        while d < 150_000.0 {
            let h = tr.elevation(&mut s, d).unwrap();
            acc += tr.tan_elevation(d, h);
            d += 2f64.max(d * 0.002);
            n += 1;
        }
        let per = start.elapsed().as_secs_f64() * 1e9 / n as f64;
        println!("track: {n} samples/bin, {per:.0} ns/sample ({acc:.3})");
    }
}
