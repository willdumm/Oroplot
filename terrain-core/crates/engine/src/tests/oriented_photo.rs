use super::*;
use crate::oriented_photo::{id_text, OrientedPhoto};
use crate::{calc, CameraJson};
use geo_util::{geodetic_to_ecef, LonLatAlt};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};

const W: u32 = 4032;
const H: u32 = 3024;
const UNDULATION_M: f64 = 54.65;

fn empty() -> Value {
    json!({"format": "oriented-photo", "format_version": 1, "id": "photo-1", "title": "Ridge", "captured": null,
           "image": {"file": "photo.heic", "sha256": "ab", "width": W, "height": H, "license": "CC-BY-4.0"},
           "current": null, "versions": [], "evidence": {}, "people": {"p1": {"id": "u1", "name": "Ann"}},
           "solvers": {"s1": {"engine": "0.1.0"}}, "capture": {"model": "iPhone"}})
}

fn solved(yaw: f64) -> Value {
    json!({"lon": LON, "lat": LAT, "alt": 2400.0, "yaw": yaw, "pitch": -7.0, "roll": 3.0,
           "hfov_deg": 60.0, "width": 1024, "height": 768})
}

fn point(by: &str) -> Value {
    json!({"type": "point", "by": by, "px": [100.5, 200.25], "lat": LAT, "lon": LON})
}

/// `photo` with the version `id` by p1, from one new point and `more`.
fn add(photo: &Value, id: &str, new: &str, more: &[&str]) -> Value {
    let evidence: Vec<_> = more.iter().copied().chain([new]).collect();
    let args = json!({"photo": photo, "camera": solved(40.0), "lens_source": "solved", "undulation_m": UNDULATION_M,
                      "version": {"id": id, "by": "p1", "at": "2027-01-01T00:00:00Z", "solver": "s1", "note": id,
                                  "evidence": evidence},
                      "evidence": {new: point("p1")}});
    calc("photo_add_version", &args).unwrap()
}

fn ids(photo: &Value) -> Vec<&str> {
    photo["versions"].as_array().unwrap().iter().map(|v| v["id"].as_str().unwrap()).collect()
}

/// 2016 and 2016.0 are the same number.
fn as_f64(v: Value) -> Value {
    match v {
        Value::Number(n) => json!(n.as_f64()),
        Value::Array(a) => a.into_iter().map(as_f64).collect(),
        Value::Object(o) => o.into_iter().map(|(k, v)| (k, as_f64(v))).collect(),
        other => other,
    }
}

#[test]
fn the_documents_example_is_read_and_written_whole() {
    let doc = include_str!("../../../../../app/docs/oriented-photo-format.md");
    let example = doc.split("```json\n").nth(1).unwrap().split("```").next().unwrap();
    let photo = calc("photo_read", &json!({"text": example})).unwrap();
    assert_eq!(as_f64(photo.clone()), as_f64(serde_json::from_str(example).unwrap()));
    let c = calc("photo_camera", &json!({"photo": photo})).unwrap();
    assert!((c["alt"].as_f64().unwrap() - 875.7).abs() < 1e-9, "{c}");
}

/// A pixel worked out from the file alone, as the document describes it, without the engine's camera.
fn pixel_by_the_document(v: &Value, lon: f64, lat: f64, sea_level_m: f64) -> [f64; 2] {
    let c = &v["camera"];
    let n = |p: &str| c.pointer(p).unwrap().as_f64().unwrap();
    let under = n("/undulation_m");
    let here = LonLatAlt::new(n("/pose/position/lon"), n("/pose/position/lat"), n("/pose/position/h"));
    let d = geodetic_to_ecef(LonLatAlt::new(lon, lat, sea_level_m + under)) - geodetic_to_ecef(here);
    let (sl, cl) = here.lon.to_radians().sin_cos();
    let (sp, cp) = here.lat.to_radians().sin_cos();
    let mut enu = Vector3::new(
        -sl * d.x + cl * d.y,
        -sp * cl * d.x - sp * sl * d.y + cp * d.z,
        cp * cl * d.x + cp * sl * d.y + sp * d.z,
    );
    enu.z += n("/refraction_k") * (enu.x * enu.x + enu.y * enu.y) / (2.0 * 6_371_000.0);
    let q = |k: &str| n(&format!("/pose/quaternion/{k}"));
    let turn = UnitQuaternion::from_quaternion(Quaternion::new(q("w"), q("x"), q("y"), q("z")));
    let p = turn.inverse() * enu;
    assert_eq!(c["lens"]["model"], "FULL_OPENCV");
    let l: Vec<f64> = serde_json::from_value(c["lens"]["params"].clone()).unwrap();
    let (x, y) = (p.x / p.z, p.y / p.z);
    let r2 = x * x + y * y;
    let radial = 1.0 + l[4] * r2 + l[5] * r2 * r2 + l[8] * r2 * r2 * r2;
    let xd = x * radial + 2.0 * l[6] * x * y + l[7] * (r2 + 2.0 * x * x);
    let yd = y * radial + l[6] * (r2 + 2.0 * y * y) + 2.0 * l[7] * x * y;
    [l[0] * xd + l[2], l[1] * yd + l[3]]
}

/// From a solve on a small copy, through the file, to the same pixels at full size.
#[test]
fn another_program_finds_the_same_pixels_from_the_file() {
    let c = core();
    let mut camera = solved(40.0);
    camera["refraction_k"] = json!(0.2);
    camera["lens"] = json!({"model": "FULL_OPENCV", "width": 1024, "height": 768,
        "params": [880.0, 890.0, 540.0, 370.0, -0.12, 0.02, 2e-3, -1e-3, 0.01, 0.0, 0.0, 0.0]});
    let args = json!({"photo": empty(), "camera": camera, "lens_source": "solved", "undulation_m": UNDULATION_M,
                      "version": {"id": "v1", "by": "p1"}});
    let photo = calc("photo_add_version", &args).unwrap();
    assert_eq!(photo["current"], "v1");
    let full = calc("photo_camera", &json!({"photo": photo})).unwrap();
    assert_eq!((&full["width"], &full["refraction_k"]), (&json!(W), &json!(0.2)));
    let mut seen = 0;
    for px in [[300.0, 2500.0], [2000.0, 1700.0], [3800.0, 2900.0], [1000.0, 2000.0]] {
        let hit = run(&c, "unproject", json!({"camera": full, "px": px})).unwrap()["hit"].clone();
        let Some(lon) = hit["lon"].as_f64() else { continue };
        seen += 1;
        let (lat, alt) = (hit["lat"].as_f64().unwrap(), hit["alt"].as_f64().unwrap());
        let q = pixel_by_the_document(&photo["versions"][0], lon, lat, alt);
        assert!((q[0] - px[0]).hypot(q[1] - px[1]) < 0.5, "{px:?} {q:?}");
        // The engine's own answer, for the same place and the small copy.
        let geojson = json!({"type": "Point", "coordinates": [lon, lat, alt]});
        let p = run(&c, "project", json!({"camera": camera, "geojson": geojson, "drape": false})).unwrap();
        let s: [f64; 2] = serde_json::from_value(p["features"][0]["runs"][0]["pts"][0].clone()).unwrap();
        let scale = f64::from(W) / 1024.0;
        assert!((s[0] * scale - q[0]).hypot(s[1] * scale - q[1]) < 0.5, "{s:?} {q:?}");
    }
    assert!(seen >= 3, "only {seen} of the pixels are on the ground");
}

#[test]
fn every_direction_comes_back() {
    for (yaw, pitch, roll) in [(0.0, 0.0, 0.0), (179.9, 5.0, -2.0), (271.5, -60.0, 90.0), (359.0, 80.0, 179.0), (90.0, 0.0, -135.0)] {
        let mut camera = solved(yaw);
        (camera["pitch"], camera["roll"]) = (json!(pitch), json!(roll));
        let args = json!({"photo": empty(), "camera": camera, "undulation_m": -30.0, "version": {"id": "v"}});
        let photo = calc("photo_add_version", &args).unwrap();
        assert!(photo["versions"][0]["camera"]["pose"]["quaternion"]["w"].as_f64().unwrap() >= 0.0);
        let back: CameraJson = serde_json::from_value(calc("photo_camera", &json!({"photo": photo})).unwrap()).unwrap();
        for (got, want) in [(back.yaw, yaw), (back.pitch, pitch), (back.roll, roll), (back.alt, 2400.0)] {
            assert!((got.unwrap() - want).abs() < 1e-9, "{got:?} {want}");
        }
        // A centred view stays the simplest lens, also when scaled up.
        assert_eq!(back.lens.unwrap().model, "SIMPLE_PINHOLE");
    }
}

#[test]
fn a_newer_apps_fields_survive() {
    let mut p = add(&empty(), "v1", "e1", &[]);
    for at in ["", "/image", "/versions/0", "/versions/0/camera", "/versions/0/camera/lens", "/evidence/e1", "/people/p1"] {
        p.pointer_mut(at).unwrap()["future"] = json!({"n": [1, 0.1, null]});
    }
    let text = p.to_string();
    let read = calc("photo_read", &json!({"text": text})).unwrap();
    assert_eq!(read, p);
    assert_eq!(add(&read, "v2", "e2", &["e1"])["versions"][0], p["versions"][0]);
}

#[test]
fn merging_is_a_union_and_keeps_my_choice() {
    let base = add(&empty(), "v1", "e1", &[]);
    let mine = add(&base, "v2", "e2", &["e1"]);
    // Someone else, whose app also calls its first person p1 and its solver s1.
    let mut theirs = base.clone();
    theirs["people"] = json!({"p1": {"id": "u2", "name": "Sam"}, "p7": {"id": "u1", "name": "Ann"}});
    theirs["solvers"]["s1"] = json!({"engine": "0.2.0"});
    theirs["versions"][0]["by"] = json!("p7");
    theirs["versions"][0]["solver"] = Value::Null;
    let theirs = add(&theirs, "v3", "e3", &["e1"]);

    let r = calc("photo_merge", &json!({"photo": mine, "other": theirs})).unwrap();
    let all = &r["photo"];
    assert_eq!((ids(all), &r["added"]), (vec!["v1", "v2", "v3"], &json!(["v3"])));
    assert_eq!(all["current"], "v2");
    assert_eq!(all["evidence"].as_object().unwrap().len(), 3);
    let v3 = &all["versions"][2];
    let of = |table: &str, key: &Value| all[table][key.as_str().unwrap()].clone();
    assert_eq!(of("people", &v3["by"])["name"], "Sam");
    assert_eq!(of("people", &all["evidence"]["e3"]["by"])["name"], "Sam");
    assert_eq!(of("people", &all["versions"][0]["by"])["name"], "Ann");
    assert_eq!(of("solvers", &v3["solver"])["engine"], "0.2.0");
    assert_eq!(all["people"].as_object().unwrap().len(), 2);

    // A second time adds nothing, and the other way round gives the same versions.
    let again = calc("photo_merge", &json!({"photo": all, "other": theirs})).unwrap();
    assert_eq!((&again["photo"], &again["added"]), (all, &json!([])));
    let other = calc("photo_merge", &json!({"photo": theirs, "other": mine})).unwrap();
    let mut both = ids(&other["photo"]);
    both.sort_unstable();
    assert_eq!((both, &other["photo"]["current"]), (ids(all), &json!("v3")));

    let mut stranger = mine.clone();
    stranger["id"] = json!("photo-2");
    assert!(calc("photo_merge", &json!({"photo": mine, "other": stranger})).unwrap_err().contains("different photos"));
}

#[test]
fn thinning_drops_what_nothing_uses() {
    let p = add(&add(&add(&empty(), "v1", "e1", &[]), "v2", "e2", &["e1"]), "v3", "e3", &["e2"]);
    let t = calc("photo_thin", &json!({"photo": p, "versions": []})).unwrap();
    assert_eq!(ids(&t), ["v3"]);
    assert_eq!(t["evidence"].as_object().unwrap().keys().collect::<Vec<_>>(), ["e2", "e3"]);
    // A parent that is gone is no error.
    assert_eq!(t["versions"][0]["parents"], json!(["v2"]));
    assert!(calc("photo_camera", &json!({"photo": t})).is_ok());
}

#[test]
fn a_published_copy_leaves_out_what_the_phone_knew() {
    let mut p = add(&add(&empty(), "v1", "e1", &[]), "v2", "e2", &["e1"]);
    p["people"]["p2"] = json!({"id": "u2", "name": "Sam"});
    p["evidence"]["gps"] = json!({"type": "position", "by": "p2", "lat": 57.7, "lon": -152.9});
    p["evidence"]["new"] = json!({"type": "footsteps"});
    p["versions"][1]["evidence"] = json!(["e1", "e2", "gps", "new"]);
    p["diary"] = json!("private");
    let out = calc("photo_publish", &json!({"photo": p})).unwrap();
    assert_eq!(ids(&out), ["v2"]);
    assert_eq!(out["evidence"].as_object().unwrap().keys().collect::<Vec<_>>(), ["e1", "e2"]);
    assert_eq!((&out["capture"], &out["image"]["file"], out.get("diary")), (&Value::Null, &Value::Null, None));
    assert_eq!(out["people"], json!({"p1": {"id": "u1", "name": "Ann"}}));
    // It is still a readable file, and merging it back changes nothing.
    let back = calc("photo_merge", &json!({"photo": p, "other": out})).unwrap();
    assert_eq!(back, json!({"photo": p, "added": []}));
    let args = json!({"photo": p, "history": true, "file": "photo.jpg", "sha256": "cd"});
    let out = calc("photo_publish", &args).unwrap();
    assert_eq!((ids(&out), &out["image"]["sha256"]), (vec!["v1", "v2"], &json!("cd")));
    assert!(calc("photo_publish", &json!({"photo": p, "file": "photo.jpg"})).is_err());
}

#[test]
fn what_would_be_misread_is_refused() {
    let good = add(&empty(), "v1", "e1", &[]);
    let refused = |change: &dyn Fn(&mut Value)| {
        let mut p = good.clone();
        change(&mut p);
        calc("photo_camera", &json!({"photo": p})).unwrap_err()
    };
    assert!(refused(&|p| p["format"] = json!("monoplot")).contains("not an oriented photo"));
    assert!(refused(&|p| p["format_version"] = json!(2)).contains("newer app"));
    assert!(refused(&|p| p["current"] = json!("v9")).contains("current version"));
    assert!(refused(&|p| p["versions"][0]["camera"]["lens"]["model"] = json!("FISHEYE")).contains("not supported"));
    assert!(refused(&|p| p["versions"][0]["camera"]["pose"]["quaternion"]["w"] = json!(3)).contains("quaternion"));
    let version = |id: &str, evidence: &[&str], ignored: &[&str]| {
        let v = json!({"id": id, "evidence": evidence, "ignored": ignored});
        let args = json!({"photo": good, "camera": solved(1.0), "undulation_m": 0, "version": v, "evidence": {"e1": {"type": "ridge"}}});
        calc("photo_add_version", &args).unwrap_err()
    };
    assert!(version("v2", &["e1"], &[]).contains("evidence e1 exists"));
    assert!(version("v1", &[], &[]).contains("versions don't change"));
}

#[test]
fn ids_are_short_and_distinct() {
    assert_eq!((id_text(0), id_text(u64::MAX)), ("AAAAAAAAAAA".into(), "__________P".into()));
    assert!((0..64).map(|i| id_text(1 << i)).collect::<std::collections::BTreeSet<_>>().len() == 64);
}

#[cfg(feature = "files")]
mod files {
    use super::*;
    use crate::photo_file::{load, pack, save, unpack};
    use std::fs;
    use std::path::PathBuf;

    /// An empty folder of this test run, removed at the end.
    struct Temp(PathBuf);
    impl Temp {
        fn new(name: &str) -> Self {
            let at = std::env::temp_dir().join(format!("oriented-photo-{}-{name}", std::process::id()));
            fs::create_dir_all(&at).unwrap();
            Self(at)
        }
    }
    impl Drop for Temp {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn photo() -> OrientedPhoto {
        OrientedPhoto::from_value(add(&empty(), "v1", "e1", &[])).unwrap()
    }

    #[test]
    fn a_folder_travels_as_one_file() {
        let t = Temp::new("travel");
        let (folder, file, there) = (t.0.join("work"), t.0.join("a.orientedphoto"), t.0.join("there"));
        fs::create_dir_all(folder.join("masks")).unwrap();
        save(&folder, &photo()).unwrap();
        fs::write(folder.join("photo.heic"), [0u8, 1, 2, 255]).unwrap();
        fs::write(folder.join("masks/m1.png"), "mask").unwrap();
        fs::write(folder.join(".DS_Store"), "junk").unwrap();
        pack(&folder, &file).unwrap();
        assert_eq!(unpack(&file, &there).unwrap(), photo());
        assert_eq!(load(&there).unwrap(), photo());
        assert_eq!(fs::read(there.join("photo.heic")).unwrap(), [0, 1, 2, 255]);
        assert!(there.join("masks/m1.png").exists() && !there.join(".DS_Store").exists());
        // An existing folder is never written into.
        assert!(unpack(&file, &there).is_err() && there.join("photo.heic").exists());
    }

    #[test]
    fn a_harmful_or_broken_file_leaves_nothing() {
        use std::io::Write;
        let t = Temp::new("harm");
        let (file, there) = (t.0.join("bad.orientedphoto"), t.0.join("there"));
        for name in ["../out.txt", "/tmp/out.txt", "a/../../out.txt", "..\\out.txt"] {
            let mut z = zip::ZipWriter::new(fs::File::create(&file).unwrap());
            z.start_file(name, zip::write::SimpleFileOptions::default()).unwrap();
            z.write_all(b"x").unwrap();
            z.finish().unwrap();
            let e = unpack(&file, &there).unwrap_err();
            assert!(e.contains("unsafe name"), "{name}: {e}");
            assert!(!there.exists() && !t.0.join("out.txt").exists());
        }
        fs::write(&file, "not a zip").unwrap();
        assert!(unpack(&file, &there).unwrap_err().contains("damaged") && !there.exists());
    }

    /// The document's table: a long history stays small beside a photo.
    #[test]
    fn a_thousand_versions_stay_small() {
        let mut p = photo();
        let (mut v, e) = (p.versions[0].clone(), p.evidence["e1"].clone());
        for i in 1..1000u64 {
            // Spread over the bits, as random IDs are.
            let id = |k: u64| id_text((2 * i + k).wrapping_mul(SPREAD));
            v.parents = vec![std::mem::replace(&mut v.id, id(0))];
            v.camera.pose.position.h += 0.37;
            v.evidence.push(id(1));
            if v.evidence.len() > 10 {
                v.evidence.remove(0);
            }
            p.add(v.clone(), [(id(1), e.clone())].into()).unwrap();
        }
        let t = Temp::new("size");
        save(&t.0, &p).unwrap();
        let file = t.0.join("a.orientedphoto");
        pack(&t.0, &file).unwrap();
        let kb = fs::metadata(&file).unwrap().len() / 1024;
        println!("1,000 versions: {kb} KB");
        assert!(kb < 300, "{kb} KB");
    }
    /// An odd number drawn once at random.
    const SPREAD: u64 = 8556127718768014687;
}
