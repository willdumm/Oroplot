mod common;

use common::*;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::altitude::AltitudeInput;
use monoplot::anneal::{polish_from, search_anneal, AnnealOptions, HeightPanorama, PolishPoint};
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::{ControlPoint, Orientation, PoseSigma, SolveOptions};
use nalgebra::Vector3;

/// The skyline from a panorama rendered high above the site, evaluated at a lower eye
/// height, matches a panorama rendered at that height.
#[test]
fn height_panorama_matches_a_render_at_lower_heights() {
    let t = range();
    let ground = t.elevation(LON, LAT).unwrap();
    let opts = HorizonOptions {
        bins: 720,
        ..HorizonOptions::default()
    }
    .reach_for_height(3000.0);
    let hp = HeightPanorama::render(
        &t,
        LonLatAlt::new(LON, LAT, ground + 3000.0),
        geo_util::DEFAULT_REFRACTION_K,
        &opts,
    );
    for agl in [1.6, 50.0, 400.0, 2000.0] {
        let z = ground + agl;
        let p = Panorama::render(
            &t,
            LonLatAlt::new(LON, LAT, z),
            geo_util::DEFAULT_REFRACTION_K,
            &opts,
        );
        let mut worst = 0.0f64;
        for i in 0..opts.bins {
            let az = p.bin_azimuth(i);
            let want = p.skyline_el(az).unwrap();
            let (got, _) = hp.sky(az, z, [0.0, 0.0]).unwrap();
            worst = worst.max((got - want).abs());
        }
        // A few hundredths of a degree: the two renders sample the terrain at the same
        // distances, so only sub-step peaks can differ.
        assert!(worst.to_degrees() < 0.03, "{agl} m: {}°", worst.to_degrees());
    }
}

/// First-order horizontal moves match a render at the moved position for distant skylines.
#[test]
fn height_panorama_parallax_is_first_order_right() {
    let t = range();
    let ground = t.elevation(LON, LAT).unwrap();
    let opts = HorizonOptions::default().reach_for_height(1500.0);
    let hp = HeightPanorama::render(
        &t,
        LonLatAlt::new(LON, LAT, ground + 1500.0),
        geo_util::DEFAULT_REFRACTION_K,
        &opts,
    );
    let en = [60.0, -40.0];
    let q = EnuFrame::new(LonLatAlt::new(LON, LAT, 0.0))
        .enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
    let z = ground + 1000.0;
    let p = Panorama::render(
        &t,
        LonLatAlt::new(q.lon, q.lat, z),
        geo_util::DEFAULT_REFRACTION_K,
        &opts,
    );
    let mut errs: Vec<f64> = (0..360)
        .map(|k| {
            let az = (k as f64).to_radians();
            (hp.sky(az, z, en).unwrap().0 - p.skyline_el(az).unwrap()).abs()
        })
        .collect();
    errs.sort_by(f64::total_cmp);
    assert!(errs[180].to_degrees() < 0.01, "median {}°", errs[180].to_degrees());
}

/// From a prior 500 m off, on the ground, 15° off in yaw and with the height unknown, the
/// annealed search finds an aerial camera.
#[test]
fn finds_an_aerial_camera_500_m_away() {
    let t = range();
    let frame = EnuFrame::new(LonLatAlt::new(LON, LAT, 0.0));
    let q = frame.enu_to_geodetic(&Vector3::new(300.0, -400.0, 0.0));
    let agl = 700.0;
    let truth = true_camera(&t, 8.0, -6.0, 1.0).with_pose(
        LonLatAlt::new(q.lon, q.lat, t.elevation(q.lon, q.lat).unwrap() + agl),
        Orientation::new(8.0, -6.0, 1.0),
    );
    let pano = Panorama::render(
        &t,
        truth.position,
        truth.refraction_k,
        &HorizonOptions::default().reach_for_height(agl),
    );
    let skyline: Vec<[f64; 2]> = (0..W)
        .step_by(8)
        .filter_map(|x| skyline_row(&truth, &pano, x as f64 + 0.5).map(|y| [x as f64 + 0.5, y]))
        .collect();
    let prior = truth.with_pose(
        LonLatAlt::new(LON, LAT, t.elevation(LON, LAT).unwrap() + 1.6),
        Orientation::new(23.0, -3.0, 0.0),
    );
    let r = search_anneal(
        &AltitudeInput {
            terrain: &t,
            prior: &prior,
            sigma: PoseSigma::default(),
            control: &[],
            skyline: &skyline,
            horizon: &HorizonOptions::default(),
            solve: &SolveOptions {
                yaw_search_deg: 35.0,
                ..SolveOptions::default()
            },
        },
        &AnnealOptions {
            radius_m: 1000.0,
            sites: 3,
            ..AnnealOptions::default()
        },
    )
    .unwrap();
    let f = frame.geodetic_to_enu(r.camera.position);
    let err = (f.x - 300.0).hypot(f.y + 400.0);
    println!(
        "found ({:.0}, {:.0}) {:.0} m AGL, yaw {:.2}, score {:.2} px, {} renders",
        f.x, f.y, r.agl_m, r.camera.orientation.yaw, r.score_px, r.renders
    );
    assert!(err < 60.0, "off by {err} m");
    assert!((r.agl_m / agl).ln().abs() < 0.1, "found {} m", r.agl_m);
    assert!(angle_diff(r.camera.orientation.yaw, 8.0) < 0.3);
}

/// Polishing from a nearby wrong camera: with no points the skyline alone pulls it in; points
/// with a small σ hold the projection of their world points.
#[test]
fn polish_from_uses_the_skyline_and_the_points() {
    let t = range();
    let agl = 60.0;
    let truth = true_camera(&t, 8.0, 2.0, 0.5).with_pose(
        LonLatAlt::new(LON, LAT, t.elevation(LON, LAT).unwrap() + agl),
        Orientation::new(8.0, 2.0, 0.5),
    );
    let pano = Panorama::render(
        &t,
        truth.position,
        truth.refraction_k,
        &HorizonOptions::default().reach_for_height(agl),
    );
    let skyline: Vec<[f64; 2]> = (0..W)
        .step_by(8)
        .filter_map(|x| skyline_row(&truth, &pano, x as f64 + 0.5).map(|y| [x as f64 + 0.5, y]))
        .collect();
    let frame = EnuFrame::new(LonLatAlt::new(LON, LAT, 0.0));
    let q = frame.enu_to_geodetic(&Vector3::new(80.0, -60.0, 0.0));
    let start = truth.with_pose(
        LonLatAlt::new(q.lon, q.lat, t.elevation(q.lon, q.lat).unwrap() + agl),
        Orientation::new(9.0, 1.5, 0.5),
    );
    let input = AltitudeInput {
        terrain: &t,
        prior: &start,
        sigma: PoseSigma::default(),
        control: &[],
        skyline: &skyline,
        horizon: &HorizonOptions::default(),
        solve: &SolveOptions { yaw_search_deg: 35.0, ..SolveOptions::default() },
    };
    let opts = AnnealOptions { radius_m: 1000.0, ..AnnealOptions::default() };
    let err = |c: &monoplot::Camera| {
        let f = frame.geodetic_to_enu(c.position);
        f.x.hypot(f.y)
    };
    let alone = polish_from(&input, &opts, &start, &[], 6).unwrap();
    assert!(angle_diff(alone.orientation.yaw, 8.0) < 0.5, "yaw {}", alone.orientation.yaw);
    // The skyline summits seen from the truth, as exact points.
    let mut ridge = pano.skyline();
    ridge.retain(|p| p.d > 1000.0);
    let points: Vec<PolishPoint> = skyline
        .iter()
        .step_by(20)
        .filter_map(|&px| {
            let (az, el) = monoplot::camera::az_el(&truth.pixel_to_enu_dir(px));
            let near = ridge.iter().min_by(|a, b| {
                angle_diff(a.az.to_degrees(), az.to_degrees())
                    .total_cmp(&angle_diff(b.az.to_degrees(), az.to_degrees()))
            })?;
            let sphere = geo_util::LocalSphere::new(truth.position, truth.refraction_k);
            let (lon, lat) = sphere.destination(near.az, near.d);
            let world = LonLatAlt::new(lon, lat, sphere.ray_height(near.az, el, near.d)?);
            let px = truth.project(world)?;
            Some(PolishPoint::isotropic(ControlPoint { px, world }, 0.5))
        })
        .collect();
    assert!(points.len() >= 4, "{}", points.len());
    let fixed = polish_from(&input, &opts, &start, &points, 6).unwrap();
    assert!(err(&fixed) < 10.0, "{} m (skyline alone {} m)", err(&fixed), err(&alone));
    assert!(angle_diff(fixed.orientation.yaw, 8.0) < 0.1);
    // A contradicting precise point is honoured or rejected, never averaged into garbage:
    // the same points shifted by 200 px are outliers to the Cauchy loss.
    let mut bad = points.clone();
    bad[0].point.px[0] += 200.0;
    let robust = polish_from(&input, &opts, &start, &bad, 6).unwrap();
    assert!(err(&robust) < 25.0, "{} m", err(&robust));
}
