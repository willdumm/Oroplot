mod common;

use common::*;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::altitude::AltitudeInput;
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::pose_profile::{search_profile, ProfileSearchOptions};
use monoplot::{Orientation, PoseSigma, SolveOptions};
use nalgebra::Vector3;

/// A camera `agl` m up, `off` m east/north of a ground-level prior whose heading is 12° off:
/// the stored-profile search finds position, height and orientation together.
fn recover(agl: f64, off: [f64; 2]) {
    let t = range();
    let prior_pos = {
        let g = t.elevation(LON, LAT).unwrap();
        LonLatAlt::new(LON, LAT, g + 1.6)
    };
    let p = EnuFrame::new(prior_pos).enu_to_geodetic(&Vector3::new(off[0], off[1], 0.0));
    let ground = t.elevation(p.lon, p.lat).unwrap();
    let truth = true_camera(&t, 30.0, -4.0, 1.0).with_pose(
        LonLatAlt::new(p.lon, p.lat, ground + agl),
        Orientation::new(30.0, -4.0, 1.0),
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
    assert!(skyline.len() > 150);
    let prior = truth.with_pose(prior_pos, Orientation::new(42.0, -1.0, 0.0));
    let r = search_profile(
        &AltitudeInput {
            terrain: &t,
            prior: &prior,
            sigma: PoseSigma::default(),
            control: &[],
            skyline: &skyline,
            horizon: &HorizonOptions::default(),
            solve: &SolveOptions::default(),
        },
        &ProfileSearchOptions {
            radius_m: 500.0,
            ring_sites: 0,
            valid_radius_m: 500.0,
            start_heights_agl: vec![1.6, 30.0, 600.0],
            ..ProfileSearchOptions::default()
        },
    )
    .unwrap();
    let d = EnuFrame::new(truth.position).geodetic_to_enu(r.camera.position);
    println!(
        "truth {agl} m at {off:?}: found {:.1} m AGL, {:.1} m off, dh {:.1} m, yaw {:.2}, \
         score {:.2} px, {} stores, {} evals",
        r.agl_m,
        d.x.hypot(d.y),
        d.z,
        angle_diff(r.camera.orientation.yaw, 30.0),
        r.score_px,
        r.stores,
        r.evals
    );
    // On these smooth synthetic peaks the noise-free skyline fits to < 0.1 px some 100 m
    // from the truth: position is weakly identified, so only ask that the solve moved
    // most of the way from the prior (291 m off) and got height and orientation.
    assert!(d.x.hypot(d.y) < 0.5 * off[0].hypot(off[1]), "{d:?}");
    assert!(d.z.abs() < (0.1 * agl).max(5.0), "{d:?}");
    assert!(angle_diff(r.camera.orientation.yaw, 30.0) < 1.0);
    assert!(r.score_px < 0.5);
}

#[test]
fn finds_position_and_height_of_an_aerial_camera() {
    recover(400.0, [250.0, -150.0]);
}
