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
    /// Two thin dark sagging cables across the whole sky.
    cables: bool,
    /// A full-width bright cloud bank in the upper sky, with blue sky below it.
    cloud_band: bool,
    /// A full-width distant ridge ~0.14 (in 0..1 brightness) darker than the sky behind it,
    /// faintly textured, for 40 rows below the skyline. The sky here is exactly quadratic, so
    /// its fit noise is unrealistically small; real skies misfit a quadratic by a few
    /// hundredths, the floor of the darkness noise scale (`DetectOptions::dark_sigma_floor`).
    far_haze: bool,
    /// The sky dims smoothly over the rows just above the skyline (a hazy band a few
    /// hundredths darker than the sky above it, which a quadratic sky fit overshoots).
    dim_horizon: bool,
    /// A dark cliff filling the left 60 columns from top to bottom (no sky there).
    cliff: bool,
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

/// Row of cable `k` (0 or 1) at column `x`.
fn cable(k: usize, x: usize) -> f64 {
    let x = x as f64;
    [
        60.0 + 0.0003 * (x - 320.0).powi(2),
        80.0 + 0.0002 * (x - 250.0).powi(2),
    ][k]
}

/// Rows over which, and levels by which, the dim-horizon sky darkens towards the skyline.
const DIM_ROWS: f64 = 100.0;
const DIM_LEVELS: f64 = 30.0;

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
            if scene.cloud_band {
                // Soft-edged band around rows 40..90, its lower edge wavy like a cloud base.
                let base = 90.0 + 8.0 * (x as f64 / 23.0).sin();
                let a = ((yf - 35.0) / 8.0).clamp(0.0, 1.0) * ((base - yf) / 8.0).clamp(0.0, 1.0);
                sky = sky.map(|c| c + (245.0 - c) * a * 0.9);
            }
            if scene.dim_horizon {
                let a = (1.0 - (yt - yf) / DIM_ROWS).clamp(0.0, 1.0);
                sky = sky.map(|c| c - DIM_LEVELS * a);
            }
            if scene.cables {
                for k in 0..2 {
                    let a = (1.0 - (yf + 0.5 - cable(k, x)).abs()).clamp(0.0, 1.0);
                    sky = sky.map(|c| c + (35.0 - c) * a);
                }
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
            if scene.far_haze && depth < 40.0 {
                // Airlight: the sky colour at the skyline, slightly darker, with faint texture.
                let s = sky_colour(yt);
                let v = 4.0 * (cell_hash(x / 3, y / 3) - 0.5);
                ter = [s[0] - 40.0 + v, s[1] - 35.0 + v, s[2] - 25.0 + v];
            }
            if scene.snow && (405..435).contains(&x) && depth < 25.0 {
                ter = [245.0, 246.0, 248.0];
            }
            let mut cov = (yf + 1.0 - yt).clamp(0.0, 1.0);
            if scene.cliff && x < 60 {
                (cov, ter) = (1.0, [50.0 + 30.0 * u, 45.0 + 30.0 * u, 40.0 + 30.0 * u]);
            }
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

/// Share of all columns whose detected row is within `tol` px of the truth.
fn frac_within(sky: &Skyline, tol: f64) -> f64 {
    let ok = (0..sky.rows.len())
        .filter(|&x| sky.rows[x].is_some_and(|r| (r - truth(x)).abs() <= tol))
        .count();
    ok as f64 / sky.rows.len() as f64
}

fn scene_frac(scene: Scene, tol: f64) -> f64 {
    frac_within(&detect(640, 480, scene), tol)
}

#[test]
fn image_cables_ignored() {
    let scene = Scene {
        cables: true,
        ..Default::default()
    };
    let sky = detect(640, 480, scene);
    let on_cable = (0..640)
        .filter(|&x| sky.rows[x].is_some_and(|r| (0..2).any(|k| (r - cable(k, x)).abs() < 4.0)))
        .count();
    let f = frac_within(&sky, 3.0);
    println!("cables: within 3 px {f:.3}, on a cable {on_cable}");
    assert!(f > 0.9 && on_cable == 0);
}

#[test]
fn image_cloud_band_is_sky() {
    let f = scene_frac(
        Scene {
            cloud_band: true,
            ..Default::default()
        },
        3.0,
    );
    println!("cloud band: within 3 px {f:.3}");
    assert!(f > 0.9);
}

#[test]
fn image_faint_far_ridge_found() {
    let f = scene_frac(
        Scene {
            far_haze: true,
            ..Default::default()
        },
        3.0,
    );
    println!("far haze: within 3 px {f:.3}");
    assert!(f > 0.85);
}

#[test]
fn image_dim_horizon_is_sky() {
    let scene = Scene {
        dim_horizon: true,
        ..Default::default()
    };
    let sky = detect(640, 480, scene);
    let above = (0..640)
        .filter(|&x| sky.rows[x].is_some_and(|r| r < truth(x) - 5.0))
        .count();
    let f = frac_within(&sky, 3.0);
    println!("dim horizon: within 3 px {f:.3}, above {above}");
    assert!(f > 0.95 && above < 20);
}

#[test]
fn image_combined_clutter() {
    let f = scene_frac(
        Scene {
            cables: true,
            cloud_band: true,
            far_haze: true,
            snow: true,
            ..Default::default()
        },
        4.0,
    );
    println!("cables + cloud band + far haze + snow: within 4 px {f:.3}");
    assert!(f > 0.8);
}

#[test]
fn image_columns_without_sky_are_none() {
    let sky = detect(
        640,
        480,
        Scene {
            cliff: true,
            ..Default::default()
        },
    );
    let cliff_known = sky.rows[..55].iter().flatten().count();
    let rest = (70..640)
        .filter(|&x| sky.rows[x].is_some_and(|r| (r - truth(x)).abs() <= 3.0))
        .count();
    println!("cliff: {cliff_known} known cliff columns, {rest}/570 right elsewhere");
    assert!(cliff_known == 0 && rest > 520);
}

#[test]
fn detection_confidence() {
    let clear = detect(640, 480, Scene::default());
    let mean_conf = clear.confidence.iter().sum::<f32>() / 640.0;
    println!("clear scene mean confidence {mean_conf:.3}");
    assert!(mean_conf > 0.8);
    assert!(clear
        .rows
        .iter()
        .zip(&clear.confidence)
        .all(|(r, &c)| r.is_some() == (c > 0.0)));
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
        spread: vec![1.0, 1.0, 0.0, 2.0],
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
        spread: vec![1.0; 30],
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

#[test]
fn band_confines_the_boundary() {
    // Aircraft view: a grey wing (rows < 30), a band of sky, textured terrain from row 60.
    let (w, h) = (320usize, 240usize);
    let mut data = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        for x in 0..w {
            let noise = ((x * 7919 + y * 104_729) % 61) as u8;
            let p = if y < 30 {
                [150, 150, 155]
            } else if y < 60 {
                [150, 185, 230]
            } else {
                [50 + noise, 70 + noise / 2, 40]
            };
            data.extend_from_slice(&p);
        }
    }
    let img = ImageRef {
        width: w as u32,
        height: h as u32,
        format: PixelFormat::Rgb8,
        data: &data,
    };
    let opts = DetectOptions::default();
    let mut band = vec![Some((45.0, 90.0)); w];
    band[5] = None;
    let sky = detect_skyline_in_band(&img, &opts, &band);
    assert!(sky.rows[5].is_none());
    let rows: Vec<f64> = sky.rows.iter().flatten().copied().collect();
    assert!(rows.len() > w * 8 / 10, "{} columns", rows.len());
    assert!(rows.iter().all(|r| (55.0..65.0).contains(r)), "{rows:?}");
    // A band around the wing edge finds that edge instead: the band decides.
    let sky = detect_skyline_in_band(&img, &opts, &vec![Some((15.0, 45.0)); w]);
    assert!(sky.rows.iter().flatten().all(|r| (25.0..35.0).contains(r)));
}

#[test]
fn a_hint_along_the_right_skyline_changes_nothing() {
    // Sky with a gradient and a grey cloud bank, a ridge whose height varies, terrain below.
    let (w, h) = (320usize, 240usize);
    let ridge = |x: usize| 70 + (x * 37 % 23) + x / 8;
    let mut data = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        for x in 0..w {
            let noise = ((x * 7919 + y * 104_729) % 61) as u8;
            let p = if y >= ridge(x) {
                [50 + noise, 70 + noise / 2, 40]
            } else if (25..40).contains(&y) && x > 200 {
                [175, 178, 185]
            } else {
                [120 + (y / 2) as u8, 160 + (y / 4) as u8, 230]
            };
            data.extend_from_slice(&p);
        }
    }
    let img = ImageRef {
        width: w as u32,
        height: h as u32,
        format: PixelFormat::Rgb8,
        data: &data,
    };
    let opts = DetectOptions::default();
    let free = detect_skyline(&img, &opts);
    let band: Vec<Option<(f64, f64)>> = (0..w)
        .map(|x| {
            free.rows[x]
                .filter(|_| (40..160).contains(&x))
                .map(|r| (r - 10.0, r + 10.0))
        })
        .collect();
    assert!(band.iter().flatten().count() > 100);
    let hinted = detect_skyline_hinted(&img, &opts, &band);
    assert_eq!(hinted.rows, free.rows);
}

#[test]
fn diffuse_share_counts_known_columns_above_the_spread_limit() {
    let h = 1000.0; // limit = 8.3 rows
    let sky = Skyline {
        rows: vec![Some(10.0), Some(11.0), None, Some(12.0), Some(13.0)],
        confidence: vec![1.0, 1.0, 0.0, 1.0, 1.0],
        spread: vec![2.0, 9.0, 50.0, 20.0, 1.0],
    };
    assert!((sky.diffuse_share(h) - 0.5).abs() < 1e-12);
    assert_eq!(Skyline::default().diffuse_share(h), 0.0);
}
