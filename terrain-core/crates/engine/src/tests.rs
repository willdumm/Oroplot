use crate::ops::{Core, SourceConfig};
use serde_json::{json, Value};
use terrain::synthetic::{peaks_fn, test_range};
use terrain::tile::{encode_dem_png, encode_terrarium_webp, Encoding};
use terrain::{FnSource, TileId};

mod oriented_photo;

const LON: f64 = 8.0;
const LAT: f64 = 46.0;
const MAX_ZOOM: u8 = 10;

fn cfg(key: &str, max_zoom: u8, encoding: &str, tile_size: u32) -> SourceConfig {
    SourceConfig {
        key: key.into(),
        min_zoom: 0,
        max_zoom,
        encoding: encoding.into(),
        tile_size,
    }
}

fn core() -> Core {
    let mut c = Core::new();
    c.set_sources(vec![cfg("synthetic", MAX_ZOOM, "terrarium", 512)])
        .unwrap();
    c
}

fn synthetic_fn() -> impl Fn(f64, f64) -> f32 + Send + Sync + Clone {
    peaks_fn(500.0, test_range(LON, LAT))
}

/// Runs an op, feeding synthetic tiles on demand.
fn run(core: &Core, op: &str, args: Value) -> Result<Value, String> {
    let src = FnSource::new(synthetic_fn(), 0, MAX_ZOOM, 512);
    core.run_loading(op, &args, 8, |c, wanted| {
        for (slot, id) in wanted {
            let bytes = encode_terrarium_webp(&src.render(id)).unwrap();
            c.add_tile(slot, id, &bytes);
        }
    })
}

fn camera(yaw: Option<f64>, pitch: f64) -> Value {
    json!({"lon": LON, "lat": LAT, "alt": null, "yaw": yaw, "pitch": pitch, "roll": 0.0,
           "hfov_deg": 60.0, "width": 512, "height": 340})
}

#[test]
fn elevation_after_retry() {
    let c = core();
    let r = run(&c, "elevation", json!({"lon": LON, "lat": LAT})).unwrap();
    assert!(r["elev"].as_f64().unwrap() > 400.0, "{r}");
    // The tiles are now cached: no further requests.
    c.run("elevation", &json!({"lon": LON, "lat": LAT}))
        .unwrap();
    assert!(c.take_wanted().is_empty());
}

#[test]
fn render_then_solve_recovers_yaw() {
    let c = core();
    // Look toward the range, wherever its peaks are.
    let mut best = None;
    for yaw in (0..360).step_by(30) {
        let r = run(
            &c,
            "render",
            json!({"camera": camera(Some(yaw as f64), 3.0)}),
        )
        .unwrap();
        let n = r["skyline"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|v| !v.is_null())
            .count();
        if best.is_none_or(|(_, m)| n > m) {
            best = Some((yaw as f64, n));
        }
    }
    let (yaw, n) = best.unwrap();
    assert!(n > 100, "skyline columns {n}");
    let truth = run(&c, "render", json!({"camera": camera(Some(yaw), 3.0)})).unwrap();
    let skyline: Vec<[f64; 2]> = truth["skyline"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .step_by(4)
        .filter_map(|(x, v)| v.as_f64().map(|y| [x as f64 + 0.5, y]))
        .collect();
    assert!(!truth["ridges"].as_array().unwrap().is_empty());

    let mut prior = camera(Some(yaw + 12.0), 3.0 + 2.0);
    prior["alt"] = Value::Null;
    let args = json!({"prior": prior, "skyline": skyline, "control": [], "yaw_search_deg": 25.0});
    let r = run(&c, "solve", args).unwrap();
    let cam = &r["camera"];
    let dyaw = (cam["yaw"].as_f64().unwrap() - yaw + 180.0).rem_euclid(360.0) - 180.0;
    let dpitch = cam["pitch"].as_f64().unwrap() - 3.0;
    assert!(
        dyaw.abs() < 0.5 && dpitch.abs() < 0.5,
        "yaw {dyaw} pitch {dpitch}: {r}"
    );

    // Unknown heading: full 360 degree search finds it too.
    let mut prior = camera(None, 3.0);
    prior["alt"] = Value::Null;
    let args = json!({"prior": prior, "skyline": skyline, "control": [], "yaw_search_deg": 25.0});
    let r = run(&c, "solve", args).unwrap();
    let dyaw = (r["camera"]["yaw"].as_f64().unwrap() - yaw + 180.0).rem_euclid(360.0) - 180.0;
    assert!(dyaw.abs() < 1.0, "yaw error {dyaw}: {r}");
}

#[test]
fn project_splits_geojson_features() {
    let c = core();
    let gj = json!({"type": "FeatureCollection", "features": [
        {"type": "Feature", "id": "p", "geometry": {"type": "Point", "coordinates": [LON, LAT + 0.01]}},
        {"type": "Feature", "geometry": {"type": "LineString",
            "coordinates": [[LON - 0.01, LAT + 0.02], [LON + 0.01, LAT + 0.02]]}},
        {"type": "Feature", "geometry": {"type": "Polygon",
            "coordinates": [[[LON - 0.01, LAT + 0.03], [LON + 0.01, LAT + 0.03], [LON, LAT + 0.04]]]}},
        {"type": "Feature", "geometry": {"type": "Point", "coordinates": [LON, LAT - 0.1]}}
    ]});
    let r = run(
        &c,
        "project",
        json!({"camera": camera(Some(0.0), 0.0), "geojson": gj, "drape": true}),
    )
    .unwrap();
    let f = r["features"].as_array().unwrap();
    assert_eq!(f.len(), 4);
    assert_eq!(f[0]["id"], "p");
    assert_eq!(f[0]["kind"], "point");
    assert_eq!(f[0]["runs"][0]["pts"].as_array().unwrap().len(), 1);
    assert_eq!(f[1]["kind"], "line");
    assert!(!f[1]["runs"].as_array().unwrap().is_empty());
    assert_eq!(f[2]["kind"], "polygon");
    assert!(!f[2]["runs"].as_array().unwrap().is_empty());
    // Behind the camera: no run.
    assert!(f[3]["runs"].as_array().unwrap().is_empty());
}

#[test]
fn unknown_op_and_bad_args_are_errors() {
    let c = core();
    assert!(c
        .run("nope", &json!({}))
        .unwrap_err()
        .contains("unknown op"));
    assert!(c
        .run("render", &json!({}))
        .unwrap_err()
        .contains("bad arguments"));
}

#[test]
fn ridges_chain_into_polylines() {
    let c = core();
    let cam_json = camera(Some(0.0), 3.0);
    let r = run(&c, "render", json!({"camera": cam_json.clone()})).unwrap();
    let ridges = r["ridges"].as_array().unwrap();
    assert!(!ridges.is_empty());
    for l in ridges {
        assert!(l["pts"].as_array().unwrap().len() >= 3);
        assert!(l["dist_m"].as_f64().unwrap() > 0.0);
    }
}

#[test]
fn detect_finds_a_synthetic_skyline() {
    let (w, h) = (200u32, 120u32);
    let mut rgba = Vec::new();
    for y in 0..h {
        for x in 0..w {
            let edge = 40 + (x / 10) % 5;
            let p = if y < edge {
                [140, 180, 235, 255]
            } else {
                [70, 60, 55, 255]
            };
            rgba.extend_from_slice(&p);
        }
    }
    let r = crate::detect(w, h, &rgba, None).unwrap();
    let rows = r["rows"].as_array().unwrap();
    assert_eq!(rows.len(), w as usize);
    let found: Vec<f64> = rows.iter().filter_map(Value::as_f64).collect();
    assert!(found.len() > 150);
    assert!(
        found.iter().all(|&y| (38.0..48.0).contains(&y)),
        "{found:?}"
    );
    assert!(r["uncertain"].is_boolean());
    assert!(crate::detect(w, h, &rgba[1..], None).is_err());
}

#[test]
fn detect_hints_move_the_boundary_and_keep_the_whole_width() {
    // Sky above row 40, a band of grey haze down to row 80, dark terrain below. Unhinted, the
    // haze counts as sky; a hint at row 40 over the left quarter moves those columns to the
    // upper edge, and every column is still searched.
    let (w, h) = (200u32, 120u32);
    let mut rgba = Vec::new();
    for y in 0..h {
        for _ in 0..w {
            let p = match y {
                0..40 => [140, 180, 235, 255],
                40..80 => [150, 155, 165, 255],
                _ => [60, 55, 50, 255],
            };
            rgba.extend_from_slice(&p);
        }
    }
    let plain = crate::detect(w, h, &rgba, None).unwrap();
    let low = plain["rows"].as_array().unwrap()[..50]
        .iter()
        .filter_map(Value::as_f64)
        .filter(|y| (76.0..85.0).contains(y))
        .count();
    assert!(low > 40, "without hints the lower edge should win: {plain}");
    let hints: Vec<Option<f64>> = (0..w).map(|x| (x < 50).then_some(40.0)).collect();
    let r = crate::detect(w, h, &rgba, Some(&hints)).unwrap();
    let rows = r["rows"].as_array().unwrap();
    let left: Vec<f64> = rows[..50].iter().filter_map(Value::as_f64).collect();
    assert!(left.len() > 40, "{left:?}");
    assert!(left.iter().all(|&y| (36.0..45.0).contains(&y)), "{left:?}");
    let right = rows[50..].iter().filter(|v| v.is_number()).count();
    assert!(right > 100, "only {right} unhinted columns detected");
}

#[test]
fn lens_focal_uses_the_sensor_table_and_falls_back_to_the_equivalent() {
    // iPhone 6s still downscaled to 1024 px: 4.15 mm over a 4.89 mm wide sensor.
    let six_s = json!({
        "width": 1024, "height": 768,
        "lens_model": "iPhone 6s back camera 4.15mm f/2.2",
        "focal_mm": 4.15, "f35": 29, "frame_w": 4032, "frame_h": 3024,
    });
    let r = crate::calc("lens_focal", &six_s).unwrap();
    let want = 4.15 / 4.89 * 1024.0;
    assert!((r["focal_px"].as_f64().unwrap() - want).abs() < 1e-9, "{r}");
    assert_eq!(r["source"], "table");
    assert_eq!(r["lens"]["model"], "iPhone 6s");
    let hfov = r["hfov_deg"].as_f64().unwrap();
    assert!((hfov - 2.0 * (512.0 / want).atan().to_degrees()).abs() < 1e-9);

    // Unknown camera: the 35 mm-equivalent (diagonal convention), as the page computes it.
    let r = crate::calc("lens_focal", &json!({ "width": 4000, "height": 3000, "f35": 26 })).unwrap();
    assert_eq!(r["source"], "equivalent35");
    assert!(r["lens"].is_null());
    let want = 26.0 * 5000.0 / 36f64.hypot(24.0);
    assert!((r["focal_px"].as_f64().unwrap() - want).abs() < 1e-9);

    // No focal at all, and bad dimensions.
    assert!(
        crate::calc("lens_focal", &json!({ "width": 10, "height": 10 }))
            .unwrap()
            .is_null()
    );
    assert!(crate::calc("lens_focal", &json!({ "width": 0, "height": 10, "f35": 26 })).is_err());
}

#[test]
fn set_sources_keeps_unchanged_sources_and_drops_the_rest() {
    let mut c = Core::new();
    assert!(c
        .run("elevation", &json!({"lon": LON, "lat": LAT}))
        .unwrap_err()
        .contains("no DEM sources"));
    c.set_sources(vec![
        cfg("a", 5, "terrarium", 512),
        cfg("b", 5, "terrarium", 512),
    ])
    .unwrap();
    c.add_tile(0, TileId::new(1, 0, 0), &[]);
    c.add_tile(1, TileId::new(1, 0, 0), &[]);
    assert_eq!(c.tile_count(), 2);
    // Dropping "a" and changing "b"'s encoding drops both; keeping "b" as is retains it.
    c.set_sources(vec![cfg("b", 5, "terrarium", 512)]).unwrap();
    assert_eq!(c.tile_count(), 1);
    c.run("elevation", &json!({"lon": LON, "lat": LAT})).ok();
    assert!(!c.take_wanted().is_empty());
    c.set_sources(vec![cfg("b", 5, "mapbox", 512)]).unwrap();
    assert_eq!(c.tile_count(), 0);
    assert!(c.take_wanted().is_empty());
    assert!(c.set_sources(vec![cfg("x", 5, "bogus", 512)]).is_err());
    assert!(c.set_sources(vec![cfg("x", 5, "terrarium", 300)]).is_err());
    c.set_sources(vec![]).unwrap();
    assert_eq!(c.tile_count(), 0);
}

#[test]
fn mapbox_png_256px_source_gives_the_same_elevation() {
    let f = synthetic_fn();
    let src256 = FnSource::new(f.clone(), 1, MAX_ZOOM, 256);
    let mut c = Core::new();
    c.set_sources(vec![cfg("png256", MAX_ZOOM, "mapbox", 256)])
        .unwrap();
    let r = c
        .run_loading(
            "elevation",
            &json!({"lon": LON, "lat": LAT}),
            8,
            |c, wanted| {
                for (slot, id) in wanted {
                    let png = encode_dem_png(&src256.render(id), Encoding::Mapbox).unwrap();
                    c.add_tile(slot, id, &png);
                }
            },
        )
        .unwrap();
    let e = r["elev"].as_f64().unwrap();
    assert!(
        (e - f(LON, LAT) as f64).abs() < 1.0,
        "{e} vs {}",
        f(LON, LAT)
    );
}

#[test]
fn priority_order_and_absent_fine_tiles() {
    // A fine source covering nothing (all absent) must not hide the coarse one.
    let mut c = Core::new();
    c.set_sources(vec![
        cfg("fine", MAX_ZOOM, "terrarium", 512),
        cfg("coarse", 6, "terrarium", 512),
    ])
    .unwrap();
    let f = synthetic_fn();
    let src = FnSource::new(f.clone(), 0, MAX_ZOOM, 512);
    let r = c
        .run_loading(
            "elevation",
            &json!({"lon": LON, "lat": LAT}),
            8,
            |c, wanted| {
                for (slot, id) in wanted {
                    if slot == 0 {
                        c.add_tile(slot, id, &[]);
                    } else {
                        c.add_tile(slot, id, &encode_terrarium_webp(&src.render(id)).unwrap());
                    }
                }
            },
        )
        .unwrap();
    assert!(r["elev"].as_f64().unwrap() > 400.0, "{r}");
}

#[test]
fn solve_finds_pitch_far_from_the_prior() {
    let c = core();
    let mut best = (0.0, 0);
    for yaw in (0..360).step_by(30) {
        let r = run(
            &c,
            "render",
            json!({"camera": camera(Some(yaw as f64), 14.0)}),
        )
        .unwrap();
        let n = r["skyline"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|v| !v.is_null())
            .count();
        if n > best.1 {
            best = (yaw as f64, n);
        }
    }
    let yaw = best.0;
    let truth = run(&c, "render", json!({"camera": camera(Some(yaw), 14.0)})).unwrap();
    let skyline: Vec<[f64; 2]> = truth["skyline"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .step_by(4)
        .filter_map(|(x, v)| v.as_f64().map(|y| [x as f64 + 0.5, y]))
        .collect();
    // The page never knows the pitch and sends 0.
    let mut prior = camera(Some(yaw + 12.0), 0.0);
    prior["alt"] = Value::Null;
    let args = json!({"prior": prior, "skyline": skyline, "control": [], "yaw_search_deg": 25.0});
    let r = run(&c, "solve", args).unwrap();
    let dpitch = r["camera"]["pitch"].as_f64().unwrap() - 14.0;
    assert!(dpitch.abs() < 0.5, "pitch error {dpitch}: {r}");
}

#[test]
fn solve_searches_the_height_of_an_aerial_camera() {
    let c = core();
    let ground = run(&c, "elevation", json!({"lon": LON, "lat": LAT})).unwrap()["elev"]
        .as_f64()
        .unwrap();
    let mut truth_cam = camera(Some(40.0), -4.0);
    truth_cam["alt"] = json!(ground + 600.0);
    let truth = run(&c, "render", json!({"camera": truth_cam})).unwrap();
    let skyline: Vec<[f64; 2]> = truth["skyline"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .step_by(4)
        .filter_map(|(x, v)| v.as_f64().map(|y| [x as f64 + 0.5, y]))
        .collect();
    assert!(skyline.len() > 60, "{} skyline points", skyline.len());
    let prior = camera(Some(50.0), 0.0);
    let args = json!({"prior": prior, "skyline": skyline, "control": [],
                      "yaw_search_deg": 25.0, "altitude": "search"});
    let r = run(&c, "solve", args).unwrap();
    assert_eq!(r["height_searched"], json!(true));
    let agl = r["agl_m"].as_f64().unwrap();
    assert!((agl / 600.0).ln().abs() < 0.25, "found {agl} m: {r}");
    let dyaw = r["camera"]["yaw"].as_f64().unwrap() - 40.0;
    assert!(dyaw.abs() < 0.5, "yaw error {dyaw}: {r}");
}

#[test]
fn solve_searches_the_location_of_a_misplaced_camera() {
    let c = core();
    // The truth stands 500 m west and 300 m north of the prior. The 60° view of a skyline
    // ~12 km away leaves the position across the view loose (a sideways step of 100 m and a
    // 0.5° turn fit within 0.05 px), hence the tolerances.
    let (lon, lat) = (
        LON - 500.0 / (111_195.0 * LAT.to_radians().cos()),
        LAT + 300.0 / 111_195.0,
    );
    let mut truth_cam = camera(Some(40.0), -2.0);
    truth_cam["lon"] = json!(lon);
    truth_cam["lat"] = json!(lat);
    let truth = run(&c, "render", json!({"camera": truth_cam})).unwrap();
    let skyline: Vec<[f64; 2]> = truth["skyline"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .step_by(4)
        .filter_map(|(x, v)| v.as_f64().map(|y| [x as f64 + 0.5, y]))
        .collect();
    assert!(skyline.len() > 60, "{} skyline points", skyline.len());
    let prior = camera(Some(50.0), 0.0);
    let args = json!({"prior": prior, "skyline": skyline, "control": [],
                      "yaw_search_deg": 25.0, "altitude": "ground", "location_radius_m": 1000.0});
    let r = run(&c, "solve", args).unwrap();
    assert_eq!(r["location_searched"], json!(true));
    let moved = r["moved_m"].as_f64().unwrap();
    let dx = (r["camera"]["lon"].as_f64().unwrap() - lon) * 111_195.0 * LAT.to_radians().cos();
    let dy = (r["camera"]["lat"].as_f64().unwrap() - lat) * 111_195.0;
    assert!(
        dx.hypot(dy) < 150.0,
        "off by ({dx:.0}, {dy:.0}) m, moved {moved:.0} m: {r}"
    );
    let dyaw = r["camera"]["yaw"].as_f64().unwrap() - 40.0;
    assert!(dyaw.abs() < 1.0, "yaw error {dyaw}: {r}");
}

#[test]
fn unproject_hits_ground_and_misses_sky() {
    let c = core();
    // Look down at the ground: the centre pixel lands on the DEM near the camera.
    let cam = camera(Some(0.0), -30.0);
    let r = run(
        &c,
        "unproject",
        json!({"camera": cam, "px": [256.0, 170.0]}),
    )
    .unwrap();
    let h = &r["hit"];
    let (lon, lat, alt) = (
        h["lon"].as_f64().unwrap(),
        h["lat"].as_f64().unwrap(),
        h["alt"].as_f64().unwrap(),
    );
    assert!(lat > LAT && (lon - LON).abs() < 0.01, "{r}");
    let e = run(&c, "elevation", json!({"lon": lon, "lat": lat})).unwrap()["elev"]
        .as_f64()
        .unwrap();
    assert!((alt - e).abs() < 1.0, "hit alt {alt} vs DEM {e}");
    // Looking well above the horizon: sky.
    let r = run(
        &c,
        "unproject",
        json!({"camera": camera(Some(0.0), 70.0), "px": [256.0, 170.0]}),
    )
    .unwrap();
    assert!(r["hit"].is_null(), "{r}");
}

/// Control points picked from a camera 1.2 km from the prior.
fn misplaced_camera_with_points() -> (Core, Value, Vec<Value>) {
    let c = core();
    let mut truth = camera(Some(40.0), -8.0);
    truth["lon"] = json!(LON - 900.0 / (111_195.0 * LAT.to_radians().cos()));
    truth["lat"] = json!(LAT + 800.0 / 111_195.0);
    let control = [
        [70.0, 250.0],
        [256.0, 320.0],
        [440.0, 270.0],
        [330.0, 215.0],
    ]
    .iter()
    .filter_map(|px| {
        let r = run(&c, "unproject", json!({"camera": truth, "px": px})).unwrap();
        let h = &r["hit"];
        (!h.is_null()).then(|| json!({"px": px, "lon": h["lon"], "lat": h["lat"], "alt": h["alt"]}))
    })
    .collect();
    (c, truth, control)
}

#[test]
fn control_points_place_a_misplaced_camera() {
    let (c, truth, control) = misplaced_camera_with_points();
    assert_eq!(control.len(), 4);
    let solve = |extra: Value| {
        let mut args = json!({"prior": camera(Some(55.0), 0.0), "skyline": [],
                              "control": control, "yaw_search_deg": 25.0});
        args.as_object_mut()
            .unwrap()
            .extend(extra.as_object().unwrap().clone());
        run(&c, "solve", args).unwrap()
    };
    let off_m = |r: &Value| {
        let d = |k: &str| r["camera"][k].as_f64().unwrap() - truth[k].as_f64().unwrap();
        (d("lon") * LAT.to_radians().cos()).hypot(d("lat")) * 111_195.0
    };
    let r = solve(json!({}));
    assert_eq!(r["solver"], json!("points"));
    assert_eq!(r["inliers"], json!(4));
    assert!(off_m(&r) < 20.0, "off by {} m: {r}", off_m(&r));
    assert!(
        (r["moved_m"].as_f64().unwrap() - 1204.0).abs() < 25.0,
        "{r}"
    );
    assert!(r["position_sigma_m"].as_f64().unwrap() > 0.0);
    let r = solve(json!({"solver": "classic"}));
    assert_eq!(r["solver"], json!("classic"));
    assert!(off_m(&r) > 500.0, "off by {} m: {r}", off_m(&r));
    let mut one = json!({"prior": camera(Some(55.0), 0.0), "skyline": [],
                         "control": [control[0]]});
    let r = run(&c, "solve", one.clone()).unwrap();
    assert_eq!(r["solver"], json!("classic"));
    one["solver"] = json!("bogus");
    assert!(run(&c, "solve", one).is_err());
}

/// Two points place a camera on the ground only with the skyline.
#[test]
fn two_control_points_need_the_skyline() {
    let (c, truth, control) = misplaced_camera_with_points();
    let rows = run(&c, "render", json!({"camera": truth})).unwrap();
    let skyline: Vec<[f64; 2]> = rows["skyline"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .step_by(4)
        .filter_map(|(x, v)| v.as_f64().map(|y| [x as f64 + 0.5, y]))
        .collect();
    assert!(skyline.len() > 60, "{} skyline points", skyline.len());
    let mut args = json!({"prior": camera(Some(55.0), 0.0), "skyline": skyline,
                          "control": control[..2], "yaw_search_deg": 25.0});
    let r = run(&c, "solve", args.clone()).unwrap();
    assert_eq!(r["solver"], json!("points"));
    let d = |k: &str| r["camera"][k].as_f64().unwrap() - truth[k].as_f64().unwrap();
    let off = (d("lon") * LAT.to_radians().cos()).hypot(d("lat")) * 111_195.0;
    assert!(off < 60.0, "off by {off} m: {r}");
    args["skyline"] = json!([]);
    assert_eq!(run(&c, "solve", args).unwrap()["solver"], json!("classic"));
}

/// A rendered ridge dragged onto the edge the photo shows: `render` gives the ridge's world
/// points, `solve` takes them back with the stroke and pairs them by image column.
#[test]
fn ridge_hints_reach_the_point_solver() {
    let c = core();
    let mut truth = camera(Some(40.0), -2.0);
    truth["lon"] = json!(LON - 250.0 / (111_195.0 * LAT.to_radians().cos()));
    truth["lat"] = json!(LAT + 150.0 / 111_195.0);
    let prior = camera(Some(40.5), -2.0);
    let shown = run(&c, "render", json!({"camera": prior})).unwrap();
    let photo = run(&c, "render", json!({"camera": truth})).unwrap();
    for l in shown["ridges"].as_array().unwrap() {
        assert_eq!(
            l["pts"].as_array().unwrap().len(),
            l["world"].as_array().unwrap().len()
        );
    }
    // Each drawn ridge with the photo ridge at the most similar distance.
    let ridges: Vec<Value> = shown["ridges"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|l| l["pts"].as_array().unwrap().len() >= 5)
        .filter_map(|l| {
            let d = l["dist_m"].as_f64().unwrap();
            let e = photo["ridges"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|e| e["pts"].as_array().unwrap().len() >= 5)
                .min_by(|a, b| {
                    let f = |e: &Value| (e["dist_m"].as_f64().unwrap() / d).ln().abs();
                    f(a).total_cmp(&f(b))
                })?;
            ((e["dist_m"].as_f64().unwrap() / d).ln().abs() < 0.1)
                .then(|| json!({"ridge": l["world"], "stroke": e["pts"]}))
        })
        .collect();
    assert!(!ridges.is_empty());
    let skyline: Vec<[f64; 2]> = photo["skyline"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .step_by(4)
        .filter_map(|(x, v)| v.as_f64().map(|y| [x as f64 + 0.5, y]))
        .collect();
    let args = json!({"prior": prior, "skyline": skyline, "control": [], "ridges": ridges,
                      "ridge_camera": prior, "yaw_search_deg": 25.0, "altitude": "ground"});
    let r = run(&c, "solve", args).unwrap();
    assert_eq!(r["solver"], json!("points"));
    let n = r["ridge_points"].as_array().unwrap().len();
    let d = |k: &str| r["camera"][k].as_f64().unwrap() - truth[k].as_f64().unwrap();
    let off = (d("lon") * LAT.to_radians().cos()).hypot(d("lat")) * 111_195.0;
    println!(
        "{} ridges, {n} ridge points, off by {off:.0} m",
        ridges.len()
    );
    assert!(n >= 2, "{r}");
    assert!(off < 30.0, "off by {off} m: {r}");
}

#[test]
fn a_clip_must_be_tracked_and_solved_before_it_is_registered() {
    let c = core();
    let args = json!({"lon": LON, "lat": LAT, "duration": 3.0, "speed": [35.0, 75.0]});
    let unsolved = run(&c, "clip_register", args).unwrap_err();
    assert!(unsolved.contains("not solved"), "{unsolved}");
    let mut clip = c.clip.lock().unwrap();
    let empty = clip.solve(1000.0).unwrap_err();
    assert!(empty.contains("no frames"), "{empty}");
    assert_eq!(clip.push_frame(640, 480, &[128; 640 * 480]), Ok(1));
    assert!(clip.push_frame(640, 480, &[128; 10]).is_err());
}

#[test]
fn a_pair_needs_two_photos_with_something_in_common() {
    let c = core();
    let args = json!({"lon": LON, "lat": LAT, "distance": [50.0, 150.0]});
    let unsolved = run(&c, "pair_register", args).unwrap_err();
    assert!(unsolved.contains("not solved"), "{unsolved}");
    let mut pair = c.pair.lock().unwrap();
    assert!(pair.push_photo(640, 480, &[128; 10]).is_err());
    assert_eq!(pair.push_photo(640, 480, &[128; 640 * 480]), Ok(0));
    let one = pair.solve([500.0; 2]).unwrap_err();
    assert!(one.contains("two photos"), "{one}");
    assert_eq!(pair.push_photo(480, 640, &[128; 640 * 480]), Ok(0));
    let blank = pair.solve([500.0; 2]).unwrap_err();
    assert!(blank.contains("too little in common"), "{blank}");
    assert!(pair.push_photo(640, 480, &[128; 640 * 480]).is_err());
}

/// The skyline of `truth` as `detect` gives it, a row per column.
fn skyline_rows(c: &Core, truth: &Value) -> Vec<Option<f64>> {
    let r = run(c, "render", json!({ "camera": truth })).unwrap();
    serde_json::from_value(r["skyline"].clone()).unwrap()
}

#[test]
fn solve_takes_the_detected_rows_and_judges_its_result() {
    let c = core();
    let truth = camera(Some(40.0), -2.0);
    let rows = skyline_rows(&c, &truth);
    let points: Vec<[f64; 2]> = rows
        .iter()
        .enumerate()
        .step_by(4)
        .filter_map(|(x, y)| y.map(|y| [x as f64 + 0.5, y]))
        .collect();
    let solve = |extra: Value| {
        let mut args = json!({"prior": camera(Some(43.0), 0.0), "yaw_search_deg": 25.0});
        args.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        run(&c, "solve", args)
    };
    let r = solve(json!({ "skyline_rows": rows })).unwrap();
    assert_eq!(r, solve(json!({ "skyline": points })).unwrap());
    assert!((r["camera"]["yaw"].as_f64().unwrap() - 40.0).abs() < 0.01, "{r}");
    assert_eq!(r["verdict"], json!({"low": false, "code": "ok"}));

    // Another skyline: the solve finds something, and says that it is no good.
    let jagged: Vec<f64> = (0..512).map(|x| 100.0 + 60.0 * f64::from(x / 40 % 2)).collect();
    let r = solve(json!({ "skyline_rows": jagged })).unwrap();
    assert_eq!(r["verdict"], json!({"low": true, "code": "loose"}), "{r}");

    let mut short = vec![None; 512];
    short[..76].copy_from_slice(&rows[200..276]);
    let e = solve(json!({ "skyline_rows": short })).unwrap_err();
    assert!(e.contains("too little skyline"), "{e}");
}

#[test]
fn refining_searches_narrowly_around_the_pose_set_by_hand() {
    let (c, truth, control) = misplaced_camera_with_points();
    let rows = skyline_rows(&c, &truth);
    let mut prior = truth.clone();
    prior["yaw"] = json!(43.0);
    prior["pitch"] = json!(-7.0);
    let solve = |extra: Value| {
        let mut args = json!({"prior": prior, "skyline_rows": rows});
        args.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        run(&c, "solve", args).unwrap()
    };
    let explicit = json!({"yaw_search_deg": 5, "pitch_search_deg": 5, "altitude": "ground",
                          "solver": "classic", "control": control[..2]});
    let r = solve(json!({"refine": true, "control": control[..2]}));
    assert_eq!(r, solve(explicit));
    assert_eq!(r["solver"], json!("classic"));
    assert!((r["camera"]["yaw"].as_f64().unwrap() - 40.0).abs() < 0.1, "{r}");
    // Enough points place the camera anew.
    let r = solve(json!({"refine": true, "control": control}));
    assert_eq!(r["solver"], json!("points"));
}

#[test]
fn a_clicks_error_grows_with_the_maps_scale() {
    let sigma = |m: f64| crate::calc("click_sigma", &json!({ "m_per_px": m })).unwrap();
    assert_eq!(sigma(0.0), json!(3.0));
    assert_eq!(sigma(1.0), json!(5.0));
    assert!(crate::calc("nope", &json!({})).unwrap_err().contains("unknown op"));
}

/// A crop of an old print: the lens's centre is off the image's, and it bends lines.
#[test]
fn a_full_lens_takes_part_in_every_operation() {
    let c = core();
    let lens = json!({"model": "FULL_OPENCV", "width": 1024, "height": 680,
                      "params": [880.0, 890.0, 570.0, 310.0, -0.12, 0.02, 2e-3, -1e-3, 0.0, 0.0, 0.0, 0.0]});
    let with = |mut camera: Value| {
        camera["lens"] = lens.clone();
        camera.as_object_mut().unwrap().remove("hfov_deg");
        camera
    };
    let truth = with(camera(Some(40.0), -2.0));
    let rows = skyline_rows(&c, &truth);
    let solve = |prior: Value| {
        run(&c, "solve", json!({"prior": prior, "skyline_rows": rows, "yaw_search_deg": 25.0})).unwrap()
    };
    let r = solve(with(camera(Some(47.0), 3.0)));
    let near = |k: &str, want: f64| (r["camera"][k].as_f64().unwrap() - want).abs() < 0.02;
    assert!(near("yaw", 40.0) && near("pitch", -2.0) && near("roll", 0.0), "{r}");
    assert!(r["misfit_px"].as_f64().unwrap() < 0.3, "{r}");
    // As a view angle alone, the same focal length misses the pose. The misfit does not tell:
    // turning the camera makes up for most of the lens.
    let mut centred = camera(Some(47.0), 3.0);
    centred["hfov_deg"] = json!(2.0 * (256f64 / 440.0).atan().to_degrees());
    let plain = solve(centred);
    assert!((plain["camera"]["yaw"].as_f64().unwrap() - 40.0).abs() > 1.0, "{plain}");
    assert!(plain["camera"].get("lens").is_none());

    // The result goes back in as it is, with its lens at the image's size.
    let solved = &r["camera"];
    assert_eq!(solved["lens"]["params"][2], json!(285.0));
    let px = [70.0, 260.0];
    let hit = run(&c, "unproject", json!({"camera": solved, "px": px})).unwrap()["hit"].clone();
    let point = json!({"type": "Point", "coordinates": [hit["lon"], hit["lat"], hit["alt"]]});
    let p = run(&c, "project", json!({"camera": solved, "geojson": point, "drape": false})).unwrap();
    let q: [f64; 2] = serde_json::from_value(p["features"][0]["runs"][0]["pts"][0].clone()).unwrap();
    assert!((q[0] - px[0]).hypot(q[1] - px[1]) < 1.0, "{q:?}");

    let mut fisheye = truth;
    fisheye["lens"]["model"] = json!("OPENCV_FISHEYE");
    let e = run(&c, "render", json!({"camera": fisheye})).unwrap_err();
    assert!(e.contains("not supported"), "{e}");
    let e = run(&c, "render", json!({"camera": {"lon": LON, "lat": LAT, "width": 9, "height": 9}}));
    assert!(e.unwrap_err().contains("hfov_deg or lens"));
}

#[cfg(feature = "geoid")]
#[test]
fn undulation_is_the_ellipsoids_height_above_the_sea() {
    let n = crate::calc("undulation", &json!({"lon": 7.749, "lat": 46.021})).unwrap();
    assert!((n.as_f64().unwrap() - 54.65).abs() < 1.0, "{n}");
    assert!(crate::calc("undulation", &json!({"lon": 7.7})).unwrap_err().contains("lat"));
}
