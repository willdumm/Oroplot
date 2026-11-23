mod common;

use common::*;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::altitude::AltitudeInput;
use monoplot::anneal::HeightPanorama;
use monoplot::combo::{rerank_with_control, search_combo, ComboOptions};
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::{ControlPoint, Orientation, PoseSigma, SolveOptions};
use nalgebra::Vector3;

/// A height panorama built from one skyline-only march at a stack of heights is exact at
/// those heights.
#[test]
fn fast_stack_is_exact_at_its_heights() {
    let t = range();
    let ground = t.elevation(LON, LAT).unwrap();
    let opts = HorizonOptions {
        bins: 720,
        ..HorizonOptions::default()
    };
    let agls = [1.6, 20.0, 200.0, 2000.0];
    let hp = HeightPanorama::render_fast(
        &t,
        LON,
        LAT,
        ground,
        &agls,
        geo_util::DEFAULT_REFRACTION_K,
        &opts,
    );
    for agl in agls {
        let z = ground + agl;
        let p = Panorama::render(
            &t,
            LonLatAlt::new(LON, LAT, z),
            geo_util::DEFAULT_REFRACTION_K,
            &opts.reach_for_height(agl),
        );
        let mut worst = 0.0f64;
        for i in 0..opts.bins {
            let az = p.bin_azimuth(i);
            if let Some(want) = p.skyline_el(az) {
                let (got, _) = hp.sky(az, z, [0.0, 0.0]).unwrap();
                worst = worst.max((got - want).abs());
            }
        }
        // Interpolation in azimuth is the same; f32 storage of the angles is the only
        // difference.
        assert!(worst.to_degrees() < 1e-4, "{agl} m: {}°", worst.to_degrees());
    }
}

/// The set holds the true place, weights sum to one, and one control point at a distant
/// peak keeps or picks it.
#[test]
fn set_contains_an_aerial_camera_500_m_away() {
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
    let input = AltitudeInput {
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
    };
    let mut opts = ComboOptions::default();
    opts.anneal.radius_m = 1000.0;
    opts.anneal.sites = 3;
    let r = search_combo(&input, &opts).unwrap();
    let s: f64 = r.places.iter().map(|p| p.weight).sum();
    assert!((s - 1.0).abs() < 1e-9);
    let err = |c: &monoplot::Camera| {
        let f = frame.geodetic_to_enu(c.position);
        (f.x - 300.0).hypot(f.y + 400.0)
    };
    for p in &r.places {
        println!(
            "place {:.0} m off, {:.0} m AGL, Δ {:.2}, w {:.3}",
            err(&p.camera),
            p.agl_m,
            p.delta,
            p.weight
        );
    }
    assert!(r.places.iter().any(|p| err(&p.camera) < 60.0));
    // A control point on the skyline, near the middle of the image.
    let sky = pano.skyline();
    let peak = sky
        .iter()
        .filter_map(|s| {
            let (lon, lat) = truth.sphere().destination(s.az, s.d);
            let w = LonLatAlt::new(lon, lat, t.elevation(lon, lat)?);
            Some((w, truth.project(w)?))
        })
        .filter(|(_, px)| truth.in_frame(*px))
        .min_by(|a, b| (a.1[0] - W as f64 / 2.0).abs().total_cmp(&(b.1[0] - W as f64 / 2.0).abs()))
        .expect("a skyline point in view");
    let c = ControlPoint {
        px: peak.1,
        world: peak.0,
    };
    let rr = rerank_with_control(&input, &r, &c, 5.0).unwrap();
    println!("control: picked {} errors {:?}, final {:.1} px", rr.picked, rr.errors_px, rr.error_px);
    assert!(err(&rr.camera) < 60.0, "re-solved {} m off", err(&rr.camera));
}
