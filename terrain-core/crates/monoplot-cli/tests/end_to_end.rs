//! synth-photo -> solve with a perturbed prior -> compare, driving the real binary.

use geo_util::LonLatAlt;
use monoplot::{CameraParams, Intrinsics, Orientation, PosePrior};
use std::path::{Path, PathBuf};
use std::process::Command;

const LON: f64 = 7.65;
const LAT: f64 = 45.97;
const SYNTH: &str = "7.65,45.97";

struct TempDir(PathBuf);

impl TempDir {
    fn new(name: &str) -> Self {
        let p = std::env::temp_dir().join(format!("monoplot-cli-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&p);
        std::fs::create_dir_all(&p).unwrap();
        Self(p)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn cli(args: &[&str]) -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_monoplot-cli"))
        .args(args)
        .output()
        .expect("spawn monoplot-cli");
    let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
    assert!(
        out.status.success(),
        "monoplot-cli {args:?} failed:\n{stdout}\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    stdout
}

fn s(p: &Path) -> &str {
    p.to_str().unwrap()
}

fn write(path: &Path, v: &impl serde::Serialize) {
    std::fs::write(path, serde_json::to_string_pretty(v).unwrap()).unwrap();
}

fn angle_diff(a: f64, b: f64) -> f64 {
    (a - b + 180.0).rem_euclid(360.0) - 180.0
}

#[test]
fn solve_recovers_yaw_and_pitch_from_mask_only() {
    let dir = TempDir::new("e2e");
    let d = &dir.0;
    let ground = cli(&[
        "elevation",
        "--synthetic",
        SYNTH,
        &LON.to_string(),
        &LAT.to_string(),
    ]);
    let alt = ground.trim().parse::<f64>().unwrap() + 1.6;

    let (width, height) = (1200, 800);
    let truth = CameraParams {
        position: LonLatAlt::new(LON, LAT, alt),
        orientation: Orientation::new(25.0, 4.0, 0.0),
        intrinsics: Intrinsics::from_35mm_equivalent(26.0, width, height),
        width,
        height,
        refraction_k: geo_util::DEFAULT_REFRACTION_K,
    };
    write(&d.join("truth.json"), &truth);
    cli(&[
        "synth-photo",
        "--synthetic",
        SYNTH,
        "--camera",
        s(&d.join("truth.json")),
        "--out-mask",
        s(&d.join("mask.png")),
    ]);

    let prior = PosePrior {
        lat: LAT,
        lon: LON,
        alt: None,
        alt_datum: Default::default(),
        yaw_deg: truth.orientation.yaw + 15.0,
        pitch_deg: truth.orientation.pitch + 3.0,
        roll_deg: 0.0,
        sigma: Default::default(),
    };
    write(&d.join("prior.json"), &prior);
    let out = cli(&[
        "solve",
        "--synthetic",
        SYNTH,
        "--prior",
        s(&d.join("prior.json")),
        "--f35",
        "26",
        "--mask",
        s(&d.join("mask.png")),
        "--out",
        s(&d.join("solved.json")),
    ]);
    println!("{out}");

    let solved: CameraParams =
        serde_json::from_str(&std::fs::read_to_string(d.join("solved.json")).unwrap()).unwrap();
    let dyaw = angle_diff(solved.orientation.yaw, truth.orientation.yaw);
    let dpitch = solved.orientation.pitch - truth.orientation.pitch;
    println!(
        "recovered yaw {:.3} pitch {:.3}; errors {dyaw:.3}, {dpitch:.3}",
        solved.orientation.yaw, solved.orientation.pitch
    );
    assert!(dyaw.abs() < 0.3, "yaw error {dyaw}");
    assert!(dpitch.abs() < 0.3, "pitch error {dpitch}");
}

/// The synthetic-range PMTiles fixture (testdata/README.md). It is too big to
/// commit, so it is generated on first use and cached (gitignored).
fn fixture() -> PathBuf {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/synthetic-range.pmtiles");
    if !path.exists() {
        // Write under a unique name, then rename, so a concurrent run never
        // sees a partial archive.
        let tmp = path.with_extension(format!("tmp-{}", std::process::id()));
        cli(&[
            "synth",
            "--lon",
            "7.65",
            "--lat",
            "45.97",
            "--radius-km",
            "30",
            "--min-zoom",
            "8",
            "--max-zoom",
            "11",
            "--quantize-m",
            "0.25",
            "--out",
            s(&tmp),
        ]);
        std::fs::rename(&tmp, &path).unwrap();
    }
    path
}

#[test]
fn render_panorama_and_overlay_produce_attributed_pngs() {
    let dir = TempDir::new("render");
    let d = &dir.0;
    let fixture = fixture();
    let alt = cli(&[
        "elevation",
        "--dem",
        s(&fixture),
        &LON.to_string(),
        &LAT.to_string(),
    ])
    .trim()
    .parse::<f64>()
    .unwrap()
        + 1.6;
    let pano = d.join("pano.png");
    cli(&[
        "panorama",
        "--dem",
        s(&fixture),
        "--lon",
        &LON.to_string(),
        "--lat",
        &LAT.to_string(),
        "--bins",
        "720",
        "--out",
        s(&pano),
        "--csv",
        s(&d.join("sky.csv")),
    ]);
    let bytes = std::fs::read(&pano).unwrap();
    let needle = b"tEXtAttribution\0Mapterhorn (https://mapterhorn.com)";
    assert!(
        bytes.windows(needle.len()).any(|w| w == needle),
        "attribution chunk missing"
    );
    let csv = std::fs::read_to_string(d.join("sky.csv")).unwrap();
    assert!(csv.starts_with("azimuth_deg,elevation_deg,distance_m\n") && csv.lines().count() > 100);

    let cam = CameraParams {
        position: LonLatAlt::new(LON, LAT, alt),
        orientation: Orientation::new(25.0, 4.0, 0.0),
        intrinsics: Intrinsics::from_35mm_equivalent(26.0, 600, 400),
        width: 600,
        height: 400,
        refraction_k: geo_util::DEFAULT_REFRACTION_K,
    };
    write(&d.join("cam.json"), &cam);
    cli(&[
        "render",
        "--dem",
        s(&fixture),
        "--camera",
        s(&d.join("cam.json")),
        "--out",
        s(&d.join("model.png")),
    ]);
    std::fs::write(
        d.join("l.geojson"),
        r#"{"type":"FeatureCollection","features":[
            {"type":"Feature","geometry":{"type":"LineString","coordinates":[[7.60,46.05],[7.70,46.10]]}},
            {"type":"Feature","geometry":{"type":"Point","coordinates":[7.66,46.07]}}]}"#,
    )
    .unwrap();
    let out = cli(&[
        "overlay",
        "--dem",
        s(&fixture),
        "--camera",
        s(&d.join("cam.json")),
        "--geojson",
        s(&d.join("l.geojson")),
        "--drape",
        "--out",
        s(&d.join("overlay.png")),
    ]);
    assert!(out.contains("1 line(s), 1 point(s)"), "{out}");
    let img = image::open(d.join("overlay.png")).unwrap();
    assert_eq!((img.width(), img.height()), (600, 400));
}
