mod common;

use common::*;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::location::{search_location, LocationOptions};
use monoplot::{altitude::AltitudeInput, Camera, Orientation, PoseSigma, SolveOptions};
use nalgebra::Vector3;
use std::time::Instant;

/// Searches within 1 km for a camera `agl` metres above the ground at `(east, north)` m
/// from the range centre, from a prior at the centre with the heading 10° and the pitch 4°
/// off. Returns the distance (m) of the found position from the truth, the found height
/// and both cameras.
fn recover(east: f64, north: f64, agl: f64, search_height: bool) -> (f64, f64, Camera, Camera) {
    let t = range();
    let centre = LonLatAlt::new(LON, LAT, 0.0);
    let frame = EnuFrame::new(centre);
    let q = frame.enu_to_geodetic(&Vector3::new(east, north, 0.0));
    let ground = t.elevation(q.lon, q.lat).unwrap();
    let truth = true_camera(&t, 8.0, -3.0, 1.0).with_pose(
        LonLatAlt::new(q.lon, q.lat, ground + agl),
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
        LonLatAlt::new(LON, LAT, t.elevation(LON, LAT).unwrap() + 1.6),
        Orientation::new(18.0, 1.0, 1.0),
    );
    let solve_opts = SolveOptions {
        pitch_search_deg: 35.0,
        ..SolveOptions::default()
    };
    let start = Instant::now();
    let r = search_location(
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
        &LocationOptions {
            radius_m: 1000.0,
            heights_agl: if search_height {
                vec![1.6, 40.0, 300.0, 1500.0]
            } else {
                vec![1.6]
            },
            search_height,
        },
    )
    .unwrap();
    let f = frame.geodetic_to_enu(r.solved.camera.position);
    let err = (f.x - east).hypot(f.y - north);
    println!(
        "truth ({east}, {north}) {agl} m: found ({:.0}, {:.0}) {:.0} m, off {err:.0} m, \
         score {:.2} px ({} trials, {:.0} ms)",
        f.x,
        f.y,
        r.agl_m,
        r.score_px,
        r.trials.len(),
        start.elapsed().as_secs_f64() * 1e3,
    );
    let mut best: Vec<_> = r.trials.clone();
    best.sort_by(|a, b| a.score_px.total_cmp(&b.score_px));
    for tr in best.iter().take(8) {
        println!(
            "  ({:6.0},{:6.0}) {:6.1} m -> ({:6.0},{:6.0}) {:6.1} m  {:6.2} px",
            tr.start_en_m[0],
            tr.start_en_m[1],
            tr.start_agl_m,
            tr.en_m[0],
            tr.en_m[1],
            tr.agl_m,
            tr.score_px
        );
    }
    (err, r.agl_m, r.solved.camera, truth)
}

#[test]
fn finds_a_ground_camera_600_m_away() {
    let (err, _, cam, truth) = recover(-450.0, 400.0, 1.6, false);
    assert!(err < 40.0, "off by {err} m");
    assert!(angle_diff(cam.orientation.yaw, truth.orientation.yaw) < 0.5);
}

#[test]
fn finds_an_aerial_camera_700_m_away() {
    let (err, agl, cam, truth) = recover(500.0, -500.0, 800.0, true);
    assert!(err < 100.0, "off by {err} m");
    assert!((agl / 800.0f64).ln().abs() < 0.25, "found {agl} m");
    assert!(angle_diff(cam.orientation.yaw, truth.orientation.yaw) < 0.5);
}

/// Times one grid trial's coarse render and solve (run with --ignored --nocapture).
#[test]
#[ignore]
fn trial_cost() {
    use monoplot::solve::{solve, SolveInput};
    let t = range();
    let cam = true_camera(&t, 8.0, -3.0, 1.0);
    let full = HorizonOptions::default();
    let sector = monoplot::horizon::camera_sector(&cam, 28f64.to_radians());
    let skyline: Vec<[f64; 2]> = {
        let pano = Panorama::render(&t, cam.position, cam.refraction_k, &full);
        (0..W)
            .step_by(8)
            .filter_map(|x| skyline_row(&cam, &pano, x as f64 + 0.5).map(|y| [x as f64 + 0.5, y]))
            .collect()
    };
    for coarse in [1.0, 3.0, 6.0, 12.0] {
        let opts = HorizonOptions {
            bins: (3600.0 / coarse) as usize,
            rel_step: full.rel_step * coarse,
            sector,
            ..full
        };
        let s = Instant::now();
        let n = 5;
        let mut pano = None;
        for _ in 0..n {
            pano = Some(Panorama::render(&t, cam.position, cam.refraction_k, &opts));
        }
        let render_ms = s.elapsed().as_secs_f64() * 1e3 / n as f64;
        let s = Instant::now();
        let solve_opts = SolveOptions {
            pitch_search_deg: 35.0,
            ..SolveOptions::default()
        };
        for _ in 0..n {
            solve(
                &SolveInput {
                    prior: &cam,
                    sigma: PoseSigma::default(),
                    control: &[],
                    skyline: &skyline,
                    panorama: pano.as_ref(),
                },
                None,
                &solve_opts,
            );
        }
        println!(
            "coarse {coarse}: render {render_ms:.1} ms, solve {:.1} ms",
            s.elapsed().as_secs_f64() * 1e3 / n as f64
        );
    }
}
