//! Location search on real terrain: `LOC_DEM=<alps pmtiles> cargo test --release -p monoplot
//! --test location_real -- --ignored --nocapture`. Prints, per case, how far the search ended
//! from the truth and how long it took.

use geo_util::{EnuFrame, LonLatAlt};
use monoplot::altitude::AltitudeInput;
use monoplot::horizon::{skyline_row, HorizonOptions, Panorama};
use monoplot::location::{search_location, LocationOptions};
use monoplot::{Camera, Intrinsics, Orientation, PoseSigma, SolveOptions};
use nalgebra::Vector3;
use std::time::Instant;
use terrain::{PmtilesSource, Terrain, TileSource};

struct Case {
    name: &'static str,
    /// Prior position.
    lon: f64,
    lat: f64,
    /// Truth offset from the prior (m, east and north) and height above the ground.
    en: [f64; 2],
    agl: f64,
    yaw: f64,
    pitch: f64,
}

const CASES: [Case; 4] = [
    Case {
        name: "zermatt valley",
        lon: 7.70,
        lat: 46.00,
        en: [-400.0, 300.0],
        agl: 1.6,
        yaw: 160.0,
        pitch: 12.0,
    },
    Case {
        name: "gornergrat",
        lon: 7.7845,
        lat: 45.9836,
        en: [300.0, -500.0],
        agl: 1.6,
        yaw: 200.0,
        pitch: 2.0,
    },
    Case {
        name: "grindelwald slope",
        lon: 8.06,
        lat: 46.63,
        en: [600.0, 200.0],
        agl: 1.6,
        yaw: 170.0,
        pitch: 8.0,
    },
    Case {
        name: "aerial 800 m",
        lon: 7.70,
        lat: 46.00,
        en: [500.0, -500.0],
        agl: 800.0,
        yaw: 160.0,
        pitch: -4.0,
    },
];

fn terrain() -> Terrain {
    let path = std::env::var("LOC_DEM").expect("set LOC_DEM to a PMTiles DEM");
    let src = PmtilesSource::open(path).unwrap();
    Terrain::new(vec![Box::new(src) as Box<dyn TileSource>], 2 << 30).unwrap()
}

#[test]
#[ignore]
fn real_terrain_cases() {
    let t = terrain();
    let only = std::env::var("LOC_CASE").ok();
    for c in CASES
        .iter()
        .filter(|c| only.as_deref().is_none_or(|o| c.name.contains(o)))
    {
        let frame = EnuFrame::new(LonLatAlt::new(c.lon, c.lat, 0.0));
        let q = frame.enu_to_geodetic(&Vector3::new(c.en[0], c.en[1], 0.0));
        let ground = t.elevation(q.lon, q.lat).unwrap();
        let (w, h) = (1024, 683);
        let f = w as f64 / 2.0 / 30f64.to_radians().tan();
        let truth = Camera::new(
            LonLatAlt::new(q.lon, q.lat, ground + c.agl),
            Orientation::new(c.yaw, c.pitch, 0.0),
            Intrinsics::pinhole(f, f, w as f64 / 2.0, h as f64 / 2.0),
            w,
            h,
        );
        let pano = Panorama::render(
            &t,
            truth.position,
            truth.refraction_k,
            &HorizonOptions::default().reach_for_height(c.agl),
        );
        let skyline: Vec<[f64; 2]> = (0..w)
            .step_by(4)
            .filter_map(|x| skyline_row(&truth, &pano, x as f64 + 0.5).map(|y| [x as f64 + 0.5, y]))
            .collect();
        let g0 = t.elevation(c.lon, c.lat).unwrap();
        let at_truth = std::env::var("LOC_AT_TRUTH").is_ok();
        let (plon, plat, pg) = if at_truth {
            (q.lon, q.lat, ground)
        } else {
            (c.lon, c.lat, g0)
        };
        let prior = truth.with_pose(
            LonLatAlt::new(plon, plat, pg + 1.6),
            Orientation::new(c.yaw + 10.0, 0.0, 0.0),
        );
        let search_height = c.agl > 10.0;
        let solve_opts = SolveOptions {
            yaw_search_deg: 25.0,
            pitch_search_deg: 35.0,
            ..SolveOptions::default()
        };
        let start = Instant::now();
        let r = search_location(
            &AltitudeInput {
                terrain: &t,
                prior: &prior,
                sigma: PoseSigma {
                    yaw_deg: 25.0,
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
        let p = frame.geodetic_to_enu(r.solved.camera.position);
        let dyaw =
            ((r.solved.camera.orientation.yaw - c.yaw + 180.0).rem_euclid(360.0) - 180.0).abs();
        println!(
            "{:18} {} sky pts: off {:5.0} m ({:5.0},{:5.0}), agl {:6.0}, yaw err {dyaw:5.2}, score {:5.2} px, {} trials, {:.1} s",
            c.name,
            skyline.len(),
            (p.x - c.en[0]).hypot(p.y - c.en[1]),
            p.x - c.en[0],
            p.y - c.en[1],
            r.agl_m,
            r.score_px,
            r.trials.len(),
            start.elapsed().as_secs_f64()
        );
        if std::env::var("LOC_TRIALS").is_ok() {
            let mut tr = r.trials.clone();
            tr.sort_by(|a, b| a.score_px.total_cmp(&b.score_px));
            for t in tr.iter().take(10) {
                println!(
                    "    ({:6.0},{:6.0}) {:6.0} -> ({:6.0},{:6.0}) {:6.0}  {:6.2}",
                    t.start_en_m[0],
                    t.start_en_m[1],
                    t.start_agl_m,
                    t.en_m[0],
                    t.en_m[1],
                    t.agl_m,
                    t.score_px
                );
            }
        }
    }
}
