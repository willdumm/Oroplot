mod common;

use common::*;
use geo_util::LonLatAlt;
use monoplot::altitude::{search_altitude, AltitudeInput, AltitudeOptions};
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::{Camera, Orientation, PoseSigma, SolveOptions};
use std::time::Instant;

/// Searches the height of a camera `agl` metres above the range centre from a
/// ground-level prior with the heading 10° and the pitch 4° off.
fn recover(agl: f64) -> (f64, Camera, Camera) {
    let t = range();
    let ground = t.elevation(LON, LAT).unwrap();
    let truth = true_camera(&t, 8.0, -3.0, 1.0).with_pose(
        LonLatAlt::new(LON, LAT, ground + agl),
        Orientation::new(8.0, -3.0, 1.0),
    );
    let opts = HorizonOptions::default().reach_for_height(agl);
    let pano = Panorama::render(&t, truth.position, truth.refraction_k, &opts);
    let skyline: Vec<[f64; 2]> = (0..W)
        .step_by(8)
        .filter_map(|x| skyline_row(&truth, &pano, x as f64 + 0.5).map(|y| [x as f64 + 0.5, y]))
        .collect();
    assert!(skyline.len() > 150);
    let prior = truth.with_pose(
        LonLatAlt::new(LON, LAT, ground + 1.6),
        Orientation::new(18.0, 1.0, 1.0),
    );
    let solve_opts = SolveOptions {
        pitch_search_deg: 35.0,
        ..SolveOptions::default()
    };
    let start = Instant::now();
    let r = search_altitude(
        &AltitudeInput {
            terrain: &t,
            prior: &prior,
            sigma: PoseSigma {
                pitch_deg: 35.0,
                ..PoseSigma::default()
            },
            control: &[],
            skyline: &skyline,
            horizon: &HorizonOptions::default(),
            solve: &solve_opts,
        },
        &AltitudeOptions::default(),
    )
    .unwrap();
    println!(
        "truth {agl} m: found {:.0} m ({} trials, {:.0} ms), {:?}",
        r.agl_m,
        r.trials.len(),
        start.elapsed().as_secs_f64() * 1e3,
        r.solved.camera.orientation
    );
    for tr in &r.trials {
        println!(
            "  {:7.1} -> {:7.1} m  {:6.2} px",
            tr.start_agl_m, tr.agl_m, tr.score_px
        );
    }
    (r.agl_m, r.solved.camera, truth)
}

#[test]
fn finds_the_height_of_an_aerial_camera() {
    for agl in [1500.0, 350.0] {
        let (found, cam, truth) = recover(agl);
        assert!(
            (found / agl).ln().abs() < 0.25f64,
            "truth {agl} m, found {found} m"
        );
        assert!(angle_diff(cam.orientation.yaw, truth.orientation.yaw) < 0.5);
        assert!((cam.orientation.pitch - truth.orientation.pitch).abs() < 0.5);
    }
}

#[test]
fn keeps_a_ground_camera_on_the_ground() {
    let (found, cam, truth) = recover(1.6);
    assert!(found < 15.0, "found {found} m");
    assert!(angle_diff(cam.orientation.yaw, truth.orientation.yaw) < 0.5);
}
