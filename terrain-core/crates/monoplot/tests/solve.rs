mod common;

use common::*;
use geo_util::ZeroGeoid;
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::project::unproject;
use monoplot::solve::{solve, SolveInput};
use monoplot::{
    Camera, ControlPoint, Correspondence, Orientation, PosePrior, PoseSigma, Session,
    SessionOptions, SolveOptions,
};
use std::sync::OnceLock;
use std::time::Instant;
use terrain::RayCastOptions;

const TRUTH: (f64, f64, f64) = (8.0, 2.0, 1.0);

/// Panorama from the true camera position (shared across tests).
fn true_panorama(cam: &Camera) -> &'static Panorama {
    static P: OnceLock<Panorama> = OnceLock::new();
    P.get_or_init(|| {
        Panorama::render(
            &range(),
            cam.position,
            cam.refraction_k,
            &HorizonOptions::default(),
        )
    })
}

/// Control points from unprojecting a spread of pixels with the true camera.
/// Rows sit at fixed offsets below the skyline in each column, giving points
/// from tens of metres to ~10 km away, like the summits, ridges and nearer
/// landmarks picked in a real photo. The depth spread matters: with only
/// distant points a sideways position error is indistinguishable from yaw
/// (15 m at 10 km ≈ 0.09°), and ground a few metres below the camera (rows
/// far below the horizon) says little about the pose at all.
fn control_points(cam: &Camera, n_cols: usize, n_rows: usize) -> Vec<ControlPoint> {
    const BELOW_SKYLINE_PX: [f64; 4] = [4.0, 60.0, 150.0, 25.0];
    let t = range();
    let pano = true_panorama(cam);
    let mut out = Vec::new();
    for i in 0..n_cols {
        let x = 150.0 + i as f64 * 1300.0 / (n_cols - 1).max(1) as f64;
        let Some(sky) = skyline_row(cam, pano, x) else {
            continue;
        };
        for &dy in &BELOW_SKYLINE_PX[..n_rows] {
            let px = [x, sky + dy];
            if let Some(world) = unproject(cam, &t, px, &RayCastOptions::default()) {
                out.push(ControlPoint {
                    px,
                    world,
                    map_sigma_m: 0.0,
                    map_ellipse: None,
                });
            }
        }
    }
    out
}

fn skyline_points(cam: &Camera, pano: &Panorama) -> Vec<[f64; 2]> {
    (0..W)
        .step_by(8)
        .filter_map(|x| skyline_row(cam, pano, x as f64 + 0.5).map(|y| [x as f64 + 0.5, y]))
        .collect()
}

/// A prior off by the given orientation (°) and ENU position (m) offsets.
fn perturbed_prior(truth: &Camera, dyaw: f64, dpitch: f64, droll: f64, enu: [f64; 3]) -> Camera {
    let o = truth.orientation;
    let pos = truth.frame().enu_to_geodetic(&nalgebra::Vector3::from(enu));
    truth.with_pose(
        pos,
        Orientation::new(o.yaw + dyaw, o.pitch + dpitch, o.roll + droll),
    )
}

fn orientation_error(a: &Camera, b: &Camera) -> f64 {
    angle_diff(a.orientation.yaw, b.orientation.yaw)
        .max((a.orientation.pitch - b.orientation.pitch).abs())
        .max((a.orientation.roll - b.orientation.roll).abs())
}

fn position_error(a: &Camera, b: &Camera) -> f64 {
    a.frame().geodetic_to_enu(b.position).norm()
}

#[test]
fn m4_correspondence_solve_recovers_pose() {
    let t = range();
    let truth = true_camera(&t, TRUTH.0, TRUTH.1, TRUTH.2);
    let control = control_points(&truth, 4, 3);
    assert!(control.len() >= 8);
    // Compass 35° off, pitch/roll off, GPS 40 m off.
    let prior = perturbed_prior(&truth, 35.0, -3.0, 2.0, [30.0, -25.0, 10.0]);
    let sigma = PoseSigma {
        horizontal_m: 30.0,
        ..PoseSigma::default()
    };
    let input = SolveInput {
        prior: &prior,
        sigma,
        control: &control,
        skyline: &[],
        panorama: None,
    };
    let sol = solve(&input, None, &SolveOptions::default());
    let q = &sol.quality;
    println!("{q:?}");
    assert!(q.position_solved && q.converged);
    assert!(
        orientation_error(&sol.camera, &truth) < 0.02,
        "{:?}",
        sol.camera.orientation
    );
    assert!(
        position_error(&sol.camera, &truth) < 2.0,
        "{} m",
        position_error(&sol.camera, &truth)
    );
    assert!(q.reprojection_rms_px.unwrap() < 0.1);
    // Covariance is positive on the solved diagonal.
    assert!((0..6).all(|i| sol.covariance[i][i] > 0.0));
}

#[test]
fn m4_noisy_points_with_an_outlier() {
    let t = range();
    let truth = true_camera(&t, TRUTH.0, TRUTH.1, TRUTH.2);
    let mut control = control_points(&truth, 4, 3);
    // Deterministic ±1.5 px "noise" and one gross mismatch.
    for (i, c) in control.iter_mut().enumerate() {
        c.px[0] += [1.2, -0.7, 0.4, -1.5, 0.9][i % 5];
        c.px[1] += [-0.6, 1.1, -1.3, 0.2, 0.8][i % 5];
    }
    control[3].px[0] += 300.0;
    let prior = perturbed_prior(&truth, -20.0, 2.0, -1.0, [20.0, 20.0, -5.0]);
    let input = SolveInput {
        prior: &prior,
        sigma: PoseSigma::default(),
        control: &control,
        skyline: &[],
        panorama: None,
    };
    let sol = solve(&input, None, &SolveOptions::default());
    let q = &sol.quality;
    assert!(!q.inliers[3], "outlier not rejected: {q:?}");
    assert_eq!(q.inliers.iter().filter(|&&k| k).count(), control.len() - 1);
    let mut held: Vec<f64> = q
        .residuals_px
        .iter()
        .zip(&q.inliers)
        .filter(|(_, &k)| k)
        .map(|(r, _)| *r)
        .collect();
    held.sort_by(f64::total_cmp);
    assert!(
        held[held.len() / 2] < 3.0,
        "median reprojection {}",
        held[held.len() / 2]
    );
    assert!(
        orientation_error(&sol.camera, &truth) < 0.15,
        "{:?}",
        sol.camera.orientation
    );
}

#[test]
fn m4_focal_refinement() {
    let t = range();
    let truth = true_camera(&t, TRUTH.0, TRUTH.1, TRUTH.2);
    let control = control_points(&truth, 5, 3);
    let mut prior = perturbed_prior(&truth, 5.0, 1.0, 0.0, [10.0, 0.0, 0.0]);
    let mut intr = prior.intrinsics.scaled_focal(1.06);
    intr.refine_focal = true;
    prior = prior.with_intrinsics(intr);
    let input = SolveInput {
        prior: &prior,
        sigma: PoseSigma::default(),
        control: &control,
        skyline: &[],
        panorama: None,
    };
    let opts = SolveOptions {
        focal_log_sigma: 0.2,
        ..SolveOptions::default()
    };
    let sol = solve(&input, None, &opts);
    assert!(sol.quality.focal_solved);
    let rel = sol.camera.intrinsics.fx / truth.intrinsics.fx - 1.0;
    assert!(rel.abs() < 0.005, "focal error {:.3}%", rel * 100.0);
    assert!(orientation_error(&sol.camera, &truth) < 0.05);
}

#[test]
fn m5_skyline_only_solve_corrects_heading_and_pitch() {
    let t = range();
    let truth = true_camera(&t, TRUTH.0, TRUTH.1, TRUTH.2);
    let pano = Panorama::render(
        &t,
        truth.position,
        truth.refraction_k,
        &HorizonOptions::default(),
    );
    let skyline = skyline_points(&truth, &pano);
    assert!(skyline.len() > 150);
    for (dyaw, dpitch) in [(20.0, 5.0), (-18.0, -4.0), (12.0, -5.0)] {
        let prior = perturbed_prior(&truth, dyaw, dpitch, 0.0, [0.0; 3]);
        let input = SolveInput {
            prior: &prior,
            sigma: PoseSigma::default(),
            control: &[],
            skyline: &skyline,
            panorama: Some(&pano),
        };
        let start = Instant::now();
        let sol = solve(&input, None, &SolveOptions::default());
        let ms = start.elapsed().as_secs_f64() * 1000.0;
        let q = &sol.quality;
        println!(
            "prior off ({dyaw}, {dpitch}): {:?}, skyline rms {:?} px, {ms:.0} ms",
            sol.camera.orientation, q.skyline_rms_px
        );
        assert!(!q.position_solved);
        assert!(angle_diff(sol.camera.orientation.yaw, truth.orientation.yaw) < 0.3);
        assert!((sol.camera.orientation.pitch - truth.orientation.pitch).abs() < 0.3);
        assert!((sol.camera.orientation.roll - truth.orientation.roll).abs() < 0.3);
        assert!(q.skyline_rms_px.unwrap() < 1.0);
    }
}

#[test]
fn m5_skyline_solve_with_full_circle_search() {
    let t = range();
    let truth = true_camera(&t, TRUTH.0, TRUTH.1, TRUTH.2);
    let pano = Panorama::render(
        &t,
        truth.position,
        truth.refraction_k,
        &HorizonOptions::default(),
    );
    let skyline = skyline_points(&truth, &pano);
    let prior = perturbed_prior(&truth, 120.0, 0.0, 0.0, [0.0; 3]);
    let sigma = PoseSigma {
        yaw_deg: 180.0,
        ..PoseSigma::default()
    };
    let input = SolveInput {
        prior: &prior,
        sigma,
        control: &[],
        skyline: &skyline,
        panorama: Some(&pano),
    };
    let opts = SolveOptions {
        yaw_search_deg: 180.0,
        search_step_deg: 0.5,
        ..SolveOptions::default()
    };
    let sol = solve(&input, None, &opts);
    assert!(
        angle_diff(sol.camera.orientation.yaw, truth.orientation.yaw) < 0.3,
        "{:?}",
        sol.camera.orientation
    );
}

fn session_for(truth: &Camera, prior: &Camera) -> Session {
    let p = PosePrior {
        lat: prior.position.lat,
        lon: prior.position.lon,
        alt: Some(prior.position.alt),
        alt_datum: Default::default(),
        yaw_deg: prior.orientation.yaw,
        pitch_deg: prior.orientation.pitch,
        roll_deg: prior.orientation.roll,
        sigma: PoseSigma::default(),
    };
    Session::new(
        range(),
        truth.intrinsics,
        W,
        H,
        p,
        &ZeroGeoid,
        SessionOptions::default(),
    )
    .unwrap()
}

#[test]
fn session_skyline_then_interactive_refine() {
    let t = range();
    let truth = true_camera(&t, TRUTH.0, TRUTH.1, TRUTH.2);
    let pano = Panorama::render(
        &t,
        truth.position,
        truth.refraction_k,
        &HorizonOptions::default(),
    );
    let prior = perturbed_prior(&truth, 15.0, 3.0, 0.0, [15.0, -10.0, 0.0]);
    let mut session = session_for(&truth, &prior);
    session.set_skyline(skyline_points(&truth, &pano));
    let first = session.solve().unwrap().camera.clone();
    assert!(
        orientation_error(&first, &truth) < 0.5,
        "{:?}",
        first.orientation
    );

    // The user pins features at several distances, one per refine; each
    // refine must be interactive.
    let control = control_points(&truth, 2, 3);
    let mut worst_ms: f64 = 0.0;
    for c in &control {
        let corr = Correspondence::PixelToLonLatAlt {
            px: c.px,
            lon: c.world.lon,
            lat: c.world.lat,
            alt: c.world.alt,
            map_sigma_m: 0.0,
            map_ellipse: None,
        };
        let start = Instant::now();
        session.refine(&[corr]).unwrap();
        worst_ms = worst_ms.max(start.elapsed().as_secs_f64() * 1000.0);
    }
    println!("slowest refine: {worst_ms:.1} ms");
    assert!(worst_ms < 100.0, "refine took {worst_ms} ms");
    let sol = session.solution().unwrap();
    assert!(
        orientation_error(&sol.camera, &truth) < 0.05,
        "{:?}",
        sol.camera.orientation
    );
    assert!(
        position_error(&sol.camera, &truth) < 5.0,
        "{} m",
        position_error(&sol.camera, &truth)
    );

    // Projection through the session carries uncertainty once solved.
    let p = session.project_points(&[control[0].world]);
    assert!(
        p[0].sigma_px.is_some_and(|s| s.is_finite() && s < 50.0),
        "{p:?}"
    );
    let back = session.unproject(control[0].px).unwrap();
    assert!((back.lon - control[0].world.lon).abs() < 1e-4);
}

#[test]
fn session_model_pixel_and_map_correspondences() {
    let t = range();
    let truth = true_camera(&t, TRUTH.0, TRUTH.1, TRUTH.2);
    let prior = perturbed_prior(&truth, -10.0, 1.0, 0.0, [0.0, 0.0, 0.0]);
    let mut session = session_for(&truth, &prior);
    // The UI rendered the model with the true pose; the user drags photo
    // pixels onto the same model pixels.
    let model = session.register_model(truth.clone());
    let mut corrs: Vec<Correspondence> = control_points(&truth, 3, 1)
        .iter()
        .map(|c| Correspondence::PixelToModelPixel {
            photo_px: c.px,
            model_px: c.px,
            model_pose_id: model,
        })
        .collect();
    // Plus one map tap (height from the DEM).
    let c = &control_points(&truth, 2, 2)[1];
    corrs.push(Correspondence::PixelToLonLat {
        px: c.px,
        lon: c.world.lon,
        lat: c.world.lat,
        map_sigma_m: 0.0,
        map_ellipse: None,
    });
    session.refine(&corrs).unwrap();
    let sol = session.solution().unwrap();
    assert!(
        orientation_error(&sol.camera, &truth) < 0.05,
        "{:?}",
        sol.camera.orientation
    );
    assert!(matches!(
        session.refine(&[Correspondence::PixelToModelPixel {
            photo_px: [0.0; 2],
            model_px: [0.0; 2],
            model_pose_id: 999
        }]),
        Err(monoplot::MonoplotError::UnknownModel(999))
    ));
}

#[test]
fn prior_without_altitude_uses_dem_plus_eye_height() {
    let t = range();
    let p = PosePrior {
        lat: LAT,
        lon: LON,
        alt: None,
        alt_datum: Default::default(),
        yaw_deg: 0.0,
        pitch_deg: 0.0,
        roll_deg: 0.0,
        sigma: PoseSigma::default(),
    };
    let s = Session::new(
        t.clone(),
        intrinsics(),
        W,
        H,
        p,
        &ZeroGeoid,
        SessionOptions::default(),
    )
    .unwrap();
    let expected = t.elevation(LON, LAT).unwrap() + 1.6;
    assert!((s.prior_camera().position.alt - expected).abs() < 1e-9);
}
