use super::*;
use std::f64::consts::TAU;

struct Rng(u64);
impl Rng {
    fn uniform(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Approximately standard normal (sum of four uniforms).
    fn gauss(&mut self) -> f64 {
        ((0..4).map(|_| self.uniform()).sum::<f64>() - 2.0) * 3f64.sqrt()
    }
}

/// Known terrain line: sum of sines plus a sharp peak.
fn truth(x: usize) -> f64 {
    let x = x as f64;
    240.0 + 40.0 * (TAU * x / 300.0).sin() + 20.0 * (TAU * x / 97.0 + 1.0).sin()
        - 60.0 * (1.0 - (x - 420.0).abs() / 12.0).max(0.0)
}

#[derive(Default, Clone, Copy)]
struct Scene {
    haze: bool,
    snow: bool,
    spike: bool,
    cloud: bool,
}

fn sky_colour(y: f64) -> [f64; 3] {
    let t = (y / 300.0).clamp(0.0, 1.0);
    [60.0 + 160.0 * t, 110.0 + 122.0 * t, 200.0 + 50.0 * t]
}

fn cell_hash(cx: usize, cy: usize) -> f64 {
    let mut r = Rng(((cx as u64) << 32 | cy as u64).wrapping_mul(0x2545F4914F6CDD1D) ^ 77);
    r.uniform();
    r.uniform()
}

fn synth(w: usize, h: usize, scene: Scene) -> Vec<u8> {
    let mut rng = Rng(12345);
    let mut data = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        for x in 0..w {
            let (yt, yf) = (truth(x), y as f64);
            let mut sky = sky_colour(yf);
            if scene.cloud {
                let d =
                    (((x as f64 - 300.0) / 50.0).powi(2) + ((yf - 120.0) / 18.0).powi(2)).sqrt();
                let a = 1.0 - ((d - 0.8) / 0.2).clamp(0.0, 1.0);
                sky = sky.map(|c| c + (250.0 - c) * a);
            }
            if scene.spike && (100..104).contains(&x) && yf >= yt - 40.0 {
                sky = [30.0, 45.0, 30.0];
            }
            let u = cell_hash(x / 6, y / 6);
            let mut ter = match (u * 3.0) as u32 {
                0 => [60.0, 100.0, 50.0],
                1 => [120.0, 90.0, 60.0],
                _ => [110.0, 110.0, 115.0],
            }
            .map(|c| c + 12.0 * rng.gauss());
            let depth = yf - yt;
            if scene.haze && (200..380).contains(&x) && depth < 35.0 {
                let s = sky_colour(yf);
                ter = [s[0] - 14.0, s[1] - 12.0, s[2] - 8.0];
            }
            if scene.snow && (405..435).contains(&x) && depth < 25.0 {
                ter = [245.0, 246.0, 248.0];
            }
            let cov = (yf + 1.0 - yt).clamp(0.0, 1.0);
            for c in 0..3 {
                let v = sky[c] * (1.0 - cov) + ter[c] * cov + 3.0 * rng.gauss();
                data.push(v.round().clamp(0.0, 255.0) as u8);
            }
        }
    }
    data
}

fn detect(w: usize, h: usize, scene: Scene) -> Skyline {
    let data = synth(w, h, scene);
    let img = ImageRef {
        width: w as u32,
        height: h as u32,
        format: PixelFormat::Rgb8,
        data: &data,
    };
    detect_skyline(&img, &DetectOptions::default())
}

fn median_err(sky: &Skyline) -> (f64, f64) {
    let mut errs: Vec<f64> = sky
        .rows
        .iter()
        .enumerate()
        .filter_map(|(x, r)| r.map(|r| (r - truth(x)).abs()))
        .collect();
    errs.sort_by(f64::total_cmp);
    (
        errs[errs.len() / 2],
        errs.len() as f64 / sky.rows.len() as f64,
    )
}

/// Mask with sky probability above `f(x)`: hard AA edge if `blur == 0`, else a logistic edge.
fn mask_from(w: usize, h: usize, f: impl Fn(usize) -> f64, blur: f64) -> Vec<u8> {
    let mut m = vec![0u8; w * h];
    for x in 0..w {
        let yt = f(x);
        for y in 0..h {
            let p = if blur > 0.0 {
                1.0 / (1.0 + (-(yt - (y as f64 + 0.5)) / blur).exp())
            } else {
                (yt - y as f64).clamp(0.0, 1.0)
            };
            m[y * w + x] = (p * 255.0).round() as u8;
        }
    }
    m
}

fn mean_err(sky: &Skyline, f: impl Fn(usize) -> f64) -> f64 {
    let n = sky.rows.len();
    (0..n)
        .map(|x| (sky.rows[x].unwrap() - f(x)).abs())
        .sum::<f64>()
        / n as f64
}

#[test]
fn mask_sinusoid_accuracy() {
    let (w, h) = (400, 300);
    let f = |x: usize| 150.0 + 40.0 * (TAU * x as f64 / 130.0).sin();
    let data = mask_from(w, h, f, 0.0);
    let m = MaskRef {
        width: w as u32,
        height: h as u32,
        data: &data,
    };
    let err = mean_err(&skyline_from_mask(&m, &MaskOptions::default()), f);
    println!("mask sinusoid (antialiased) mean abs err = {err:.4}");
    assert!(err < 0.5);
    // A binary mask is limited to quantisation error.
    let hard: Vec<u8> = data
        .iter()
        .map(|&v| if v >= 128 { 255 } else { 0 })
        .collect();
    let m = MaskRef { data: &hard, ..m };
    let err = mean_err(&skyline_from_mask(&m, &MaskOptions::default()), f);
    println!("mask sinusoid (binary) mean abs err = {err:.4}");
    assert!(err < 0.5);
}

#[test]
fn mask_non_sky_top_is_none() {
    let (w, h) = (60, 100);
    let mut data = mask_from(w, h, |_| 50.0, 0.0);
    for x in 10..20 {
        for y in 0..6 {
            data[y * w + x] = 0;
        }
    }
    let m = MaskRef {
        width: w as u32,
        height: h as u32,
        data: &data,
    };
    let sky = skyline_from_mask(&m, &MaskOptions::default());
    for x in 0..w {
        assert_eq!(sky.rows[x].is_none(), (10..20).contains(&x), "column {x}");
    }
    assert!(sky.confidence[10] == 0.0 && sky.confidence[30] > 0.9);
}

#[test]
fn mask_all_sky_and_short_run_are_none() {
    let data = vec![255u8; 20 * 50];
    let m = MaskRef {
        width: 20,
        height: 50,
        data: &data,
    };
    assert!(skyline_from_mask(&m, &MaskOptions::default())
        .rows
        .iter()
        .all(Option::is_none));
    let data = mask_from(20, 50, |_| 3.0, 0.0);
    let m = MaskRef {
        width: 20,
        height: 50,
        data: &data,
    };
    let strict = MaskOptions {
        min_sky_run_frac: 0.2,
        ..Default::default()
    };
    assert!(skyline_from_mask(&m, &strict)
        .rows
        .iter()
        .all(Option::is_none));
    assert!(skyline_from_mask(&m, &MaskOptions::default())
        .rows
        .iter()
        .all(Option::is_some));
}

#[test]
fn mask_soft_boundary_subpixel() {
    let (w, h) = (300, 200);
    let f = |x: usize| 100.0 + 25.0 * (TAU * x as f64 / 90.0).sin();
    let data = mask_from(w, h, f, 3.0);
    let m = MaskRef {
        width: w as u32,
        height: h as u32,
        data: &data,
    };
    let err = mean_err(&skyline_from_mask(&m, &MaskOptions::default()), f);
    println!("mask soft boundary mean abs err = {err:.4}");
    assert!(err < 0.15);
}

#[test]
fn image_basic() {
    let (med, frac) = median_err(&detect(640, 480, Scene::default()));
    println!("basic: median err {med:.3} px, known {frac:.3}");
    assert!(med < 2.0 && frac > 0.9);
}

#[test]
fn image_haze_and_snow() {
    let (med, frac) = median_err(&detect(
        640,
        480,
        Scene {
            haze: true,
            snow: true,
            ..Default::default()
        },
    ));
    println!("haze+snow: median err {med:.3} px, known {frac:.3}");
    assert!(med < 3.0 && frac > 0.5);
}

#[test]
fn image_cloud_does_not_pull_curve() {
    let (med, frac) = median_err(&detect(
        640,
        480,
        Scene {
            cloud: true,
            ..Default::default()
        },
    ));
    println!("cloud: median err {med:.3} px, known {frac:.3}");
    assert!(med < 3.0 && frac > 0.9);
}

#[test]
fn image_tree_spike_rejected() {
    let mut sky = detect(
        640,
        480,
        Scene {
            spike: true,
            ..Default::default()
        },
    );
    sky.reject_jumps(10, 12.0);
    for x in 100..104 {
        if let Some(r) = sky.rows[x] {
            assert!(
                (r - truth(x)).abs() < 3.0,
                "column {x}: {r} vs {}",
                truth(x)
            );
        }
    }
    println!(
        "spike columns after reject_jumps: {:?}",
        &sky.rows[100..104]
    );
}

#[test]
fn image_rgba_downscale_and_bad_input() {
    let data = synth(1280, 960, Scene::default());
    let rgba: Vec<u8> = data
        .chunks(3)
        .flat_map(|p| [p[0], p[1], p[2], 255])
        .collect();
    let img = ImageRef {
        width: 1280,
        height: 960,
        format: PixelFormat::Rgba8,
        data: &rgba,
    };
    let sky = detect_skyline(&img, &DetectOptions::default());
    assert_eq!(sky.rows.len(), 1280);
    assert!(sky.rows.iter().flatten().count() > 1000);
    let bad = ImageRef {
        data: &rgba[..100],
        ..img
    };
    assert!(detect_skyline(&bad, &DetectOptions::default())
        .rows
        .iter()
        .all(Option::is_none));
}

#[test]
fn scaled_and_points() {
    let s = Skyline {
        rows: vec![Some(10.0), Some(20.0), None, Some(40.0)],
        confidence: vec![1.0, 0.5, 0.0, 1.0],
    };
    let d = s.scaled(8, 2.0);
    assert_eq!(d.rows.len(), 8);
    assert_eq!(d.rows[0], Some(20.0)); // clamped edge, y scaled
    assert!((d.rows[2].unwrap() - 35.0).abs() < 1e-9); // 3/4 of the way from 10 to 20, times 2
    assert!(d.rows[4].is_none() && d.rows[5].is_none()); // gap column and its far side
    assert_eq!(d.rows[7], Some(80.0));
    assert_eq!(s.scaled(4, 1.0), s);
    assert_eq!(Skyline::default().scaled(3, 1.0).rows, vec![None; 3]);

    assert_eq!(s.points(1), vec![(0.5, 10.0), (1.5, 20.0), (3.5, 40.0)]);
    assert_eq!(s.points(2), vec![(0.5, 10.0)]);
    assert_eq!(s.points(0).len(), 3);
}

#[test]
fn reject_jumps_marks_outliers() {
    let mut s = Skyline {
        rows: vec![Some(100.0); 30],
        confidence: vec![1.0; 30],
    };
    s.rows[15] = Some(50.0);
    s.rows[16] = None;
    s.reject_jumps(5, 10.0);
    assert_eq!(s.rows[15], None);
    assert_eq!(s.confidence[15], 0.0);
    assert_eq!(s.rows[14], Some(100.0));
}

/// Run with `cargo test -p skyline --release -- --ignored --nocapture`.
#[test]
#[ignore]
fn timing_1024x768() {
    let data = synth(1024, 768, Scene::default());
    let img = ImageRef {
        width: 1024,
        height: 768,
        format: PixelFormat::Rgb8,
        data: &data,
    };
    let best = (0..5)
        .map(|_| {
            let t = std::time::Instant::now();
            std::hint::black_box(detect_skyline(&img, &DetectOptions::default()));
            t.elapsed()
        })
        .min()
        .unwrap();
    println!("detect_skyline 1024x768: {best:?}");
}
