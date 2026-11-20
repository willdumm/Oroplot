mod common;

use approx::assert_abs_diff_eq;
use common::*;
use geo_util::LonLatAlt;
use monoplot::camera::az_el;
use monoplot::horizon::{HorizonOptions, Panorama};
use monoplot::project::{pixel_sigma, project_line, project_point, unproject};
use monoplot::{LineOptions, Occlusion, ProjectOptions, Visibility};
use terrain::RayCastOptions;

/// Lon/lat of a point `east`, `north` km from the range centre.
fn km(east: f64, north: f64) -> (f64, f64) {
    (
        LON + east * 1000.0 / (111_195.0 * LAT.to_radians().cos()),
        LAT + north * 1000.0 / 111_195.0,
    )
}

#[test]
fn apparent_direction_matches_sphere_model() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    let sphere = cam.sphere();
    for &(e, n, h) in &[
        (1.0, 2.0, 900.0),
        (-8.0, 15.0, 2400.0),
        (30.0, -60.0, 1500.0),
        (0.3, 0.2, 520.0),
    ] {
        let (lon, lat) = km(e, n);
        let v = cam.apparent_enu(LonLatAlt::new(lon, lat, h));
        let (az, el) = az_el(&v);
        let d = v.x.hypot(v.y);
        let el_sphere = sphere.elevation_angle(az, d, h);
        assert!(
            // The ENU chord stands in for the arc ground distance here; they
            // differ by a factor (R+h)/R, worth ~1e-5 rad.
            (el - el_sphere).abs() < 1e-4,
            "{e},{n}: {el} vs {el_sphere}"
        );
    }
}

#[test]
fn unproject_then_project_round_trips() {
    let t = range();
    let cam = true_camera(&t, 10.0, -3.0, 1.0);
    let ray = RayCastOptions::default();
    let mut hits = 0;
    for i in 0..8 {
        for j in 0..6 {
            let px = [100.0 + i as f64 * 200.0, 650.0 + j as f64 * 100.0];
            let Some(p) = unproject(&cam, &t, px, &ray) else {
                continue;
            };
            hits += 1;
            assert_abs_diff_eq!(t.elevation(p.lon, p.lat).unwrap(), p.alt, epsilon = 0.5);
            let back = cam.project(p).unwrap();
            assert!(
                (back[0] - px[0]).hypot(back[1] - px[1]) < 0.1,
                "{px:?} -> {back:?}"
            );
        }
    }
    assert!(hits >= 40, "only {hits} rays hit terrain");
}

#[test]
fn occlusion_behind_a_hill() {
    let t = range();
    // The 300 m hill 2 km east, 3 km north. Look towards it.
    let (hlon, hlat) = km(2.0, 3.0);
    // 20 m above the summit (a summit cross): seen from below, the convex
    // shoulder of a Gaussian hill hides the bare summit by a couple of metres.
    let summit = LonLatAlt::new(hlon, hlat, t.elevation(hlon, hlat).unwrap() + 20.0);
    let cam = true_camera(&t, 33.7, 0.0, 0.0);
    let pano = Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    // Directly behind the summit, at the plain's level: hidden.
    let (blon, blat) = km(2.0 * 1.4, 3.0 * 1.4);
    let behind = LonLatAlt::new(blon, blat, t.elevation(blon, blat).unwrap());
    // Halfway to the hill on the plain, and high in the air behind it: visible.
    let (flon, flat) = km(1.0, 1.5);
    let front = LonLatAlt::new(flon, flat, t.elevation(flon, flat).unwrap());
    let above = LonLatAlt::new(blon, blat, 2000.0);
    let opts = ProjectOptions::default();
    for occ in [Occlusion::Panorama(&pano), Occlusion::RayCast(&t)] {
        assert_eq!(
            project_point(&cam, summit, occ, &opts).visibility,
            Visibility::Visible
        );
        assert_eq!(
            project_point(&cam, front, occ, &opts).visibility,
            Visibility::Visible
        );
        assert_eq!(
            project_point(&cam, behind, occ, &opts).visibility,
            Visibility::Occluded
        );
        assert_eq!(
            project_point(&cam, above, occ, &opts).visibility,
            Visibility::Visible
        );
    }
    assert_eq!(
        project_point(&cam, behind, Occlusion::None, &opts).visibility,
        Visibility::Visible
    );
    let p = project_point(&cam, summit, Occlusion::None, &opts);
    assert!(p.in_frame && p.depth > 3000.0 && p.depth < 4000.0, "{p:?}");
}

#[test]
fn panorama_and_ray_cast_occlusion_agree() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    let pano = Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    let opts = ProjectOptions::default();
    let (mut agree, mut total, mut occluded) = (0, 0, 0);
    for i in 0..40 {
        for j in 0..40 {
            let (lon, lat) = km(-20.0 + i as f64, -20.0 + j as f64);
            let p = LonLatAlt::new(lon, lat, t.elevation(lon, lat).unwrap() + 2.0);
            let a = project_point(&cam, p, Occlusion::Panorama(&pano), &opts).visibility
                == Visibility::Occluded;
            let b = project_point(&cam, p, Occlusion::RayCast(&t), &opts).visibility
                == Visibility::Occluded;
            total += 1;
            agree += (a == b) as usize;
            occluded += b as usize;
        }
    }
    assert!(
        occluded > 100 && occluded < total - 100,
        "degenerate scene: {occluded}/{total} occluded"
    );
    assert!(
        agree as f64 / total as f64 > 0.97,
        "agreement {agree}/{total}"
    );
}

#[test]
fn line_splits_into_visible_and_occluded_runs() {
    let t = range();
    let cam = true_camera(&t, 33.7, 0.0, 0.0);
    let pano = Panorama::render(
        &t,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::default(),
    );
    // A line running across the view behind the hill, draped 1 m above ground.
    let (alon, alat) = km(-1.5, 6.0);
    let (blon, blat) = km(6.5, 2.0);
    let line = [
        LonLatAlt::new(alon, alat, 1.0),
        LonLatAlt::new(blon, blat, 1.0),
    ];
    let runs = project_line(
        &cam,
        &t,
        &line,
        Occlusion::Panorama(&pano),
        &ProjectOptions::default(),
        &LineOptions::default(),
    );
    let kinds: Vec<Visibility> = runs.iter().map(|r| r.visibility).collect();
    assert!(
        kinds.contains(&Visibility::Occluded) && kinds.contains(&Visibility::Visible),
        "{kinds:?}"
    );
    // Runs join up: each run starts where the previous one ended.
    for w in runs.windows(2) {
        assert_eq!(w[0].points.last(), w[1].points.first());
    }
    let n: usize = runs.iter().map(|r| r.points.len()).sum();
    assert!(n > 400, "densification produced only {n} vertices");
}

#[test]
fn pixel_sigma_scales_with_covariance() {
    let t = range();
    let cam = true_camera(&t, 0.0, 0.0, 0.0);
    let (lon, lat) = km(0.0, 12.0);
    let p = LonLatAlt::new(lon, lat, 2000.0);
    let mut cov = [[0.0; 6]; 6];
    cov[0][0] = 0.1f64.powi(2); // 0.1° yaw
    let s = pixel_sigma(&cam, &cov, p).unwrap();
    assert_abs_diff_eq!(s, 1400.0 * 0.1f64.to_radians(), epsilon = 0.05);
    cov[3][3] = 100.0f64.powi(2); // 100 m east at ~12 km is ~0.48°
    assert!(pixel_sigma(&cam, &cov, p).unwrap() > 10.0);
}
