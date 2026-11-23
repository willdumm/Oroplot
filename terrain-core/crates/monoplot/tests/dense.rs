mod common;

use common::*;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::dense::{hex_grid, search_dense, DenseOptions};
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::{altitude::AltitudeInput, Camera, Orientation, PoseSigma, SolveOptions};
use nalgebra::Vector3;

/// As in tests/location.rs: searches within 1 km for a camera `agl` m above the ground at
/// `(east, north)` m from the range centre, from a prior at the centre with the heading
/// 10° and the pitch 4° off. Returns the horizontal error (m), the found height and both
/// cameras.
fn recover(east: f64, north: f64, agl: f64) -> (f64, f64, Camera, Camera) {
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
    let prior = truth.with_pose(
        LonLatAlt::new(LON, LAT, t.elevation(LON, LAT).unwrap() + 1.6),
        Orientation::new(18.0, 1.0, 1.0),
    );
    let r = search_dense(
        &AltitudeInput {
            terrain: &t,
            prior: &prior,
            sigma: PoseSigma::default(),
            control: &[],
            skyline: &skyline,
            horizon: &HorizonOptions::default(),
            solve: &SolveOptions::default(),
        },
        &DenseOptions {
            radius_m: 1000.0,
            spacing_m: 200.0,
            heights_agl: vec![1.6, 10.0, 40.0, 150.0, 400.0, 1000.0, 2500.0],
            ..DenseOptions::default()
        },
    )
    .unwrap();
    let f = frame.geodetic_to_enu(r.solved.camera.position);
    let err = (f.x - east).hypot(f.y - north);
    println!(
        "truth ({east}, {north}) {agl} m: found ({:.0}, {:.0}) {:.0} m, off {err:.0} m, \
         score {:.2} px ({} screened, {} marches, {} polish solves)",
        f.x,
        f.y,
        r.agl_m,
        r.score_px,
        r.screened.len(),
        r.marches,
        r.polish_solves
    );
    (err, r.agl_m, r.solved.camera, truth)
}

#[test]
fn finds_a_ground_camera_600_m_away() {
    let (err, agl, cam, truth) = recover(-450.0, 400.0, 1.6);
    assert!(err < 40.0, "off by {err} m");
    assert!(agl < 10.0, "found {agl} m");
    assert!(angle_diff(cam.orientation.yaw, truth.orientation.yaw) < 0.5);
}

#[test]
fn finds_an_aerial_camera_700_m_away() {
    let (err, agl, cam, truth) = recover(500.0, -500.0, 800.0);
    assert!(err < 100.0, "off by {err} m");
    assert!((agl / 800.0f64).ln().abs() < 0.25, "found {agl} m");
    assert!(angle_diff(cam.orientation.yaw, truth.orientation.yaw) < 0.5);
}

#[test]
fn hex_grid_covers_the_disc_evenly() {
    let pts = hex_grid([10.0, -5.0], 1000.0, 200.0);
    assert_eq!(pts[0], [10.0, -5.0]);
    assert!(pts
        .iter()
        .all(|p| (p[0] - 10.0).hypot(p[1] + 5.0) <= 1000.0 + 1e-6));
    // About the disc area over a hexagon cell's area.
    let expect = std::f64::consts::PI * 1e6 / (200.0 * 200.0 * 0.75f64.sqrt());
    assert!((pts.len() as f64 / expect - 1.0).abs() < 0.15, "{}", pts.len());
    // Every point of the disc is within a cell radius of a grid point.
    for k in 0..200 {
        let (r, a) = (850.0 * (k as f64 / 200.0).sqrt(), k as f64 * 2.4);
        let q = [10.0 + r * a.cos(), -5.0 + r * a.sin()];
        let d = pts
            .iter()
            .map(|p| (p[0] - q[0]).hypot(p[1] - q[1]))
            .fold(f64::INFINITY, f64::min);
        assert!(d <= 200.0 / 3f64.sqrt() + 1e-6, "{q:?} {d}");
    }
}
