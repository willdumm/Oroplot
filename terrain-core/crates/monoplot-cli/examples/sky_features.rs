//! Diagnostic: run the skyline detector on a photo and print, per detected column, simple
//! image features on each side of the boundary, to find what separates true skyline columns
//! from wing/strut/cloud columns.
//!
//! `cargo run --release --example sky_features -- PHOTO [OVERRIDES] > out.csv`
//! Columns: x,y,conf,spread, then for the band of k = h/40 rows above (a_) and below (b_)
//! the boundary: lum (0..1), sat (max−min), blue (b − r), tex (mean |vertical step| of lum),
//! and contrast (RGB distance between the two band means).

use skyline::{detect_skyline, DetectOptions, ImageRef, PixelFormat};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let img = image::open(&args[0]).expect("photo").to_rgb8();
    let mut opts = DetectOptions::default();
    if let Some(o) = args.get(1).filter(|s| *s != "-") {
        opts = opts.with_overrides(o).expect("overrides");
    }
    let (w, h) = (img.width() as usize, img.height() as usize);
    let r = ImageRef {
        width: w as u32,
        height: h as u32,
        format: PixelFormat::Rgb8,
        data: img.as_raw(),
    };
    let sky = detect_skyline(&r, &opts);
    let px = |x: usize, y: usize| {
        let p = img.get_pixel(x as u32, y as u32).0;
        p.map(|v| v as f32 / 255.0)
    };
    let lum = |p: [f32; 3]| 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2];
    let k = (h / 40).max(3);
    // Mean colour, saturation, blueness and texture over rows [y0, y1) of a 3-column strip.
    let band = |x: usize, y0: usize, y1: usize| {
        let (mut c, mut sat, mut tex, mut n) = ([0.0f32; 3], 0.0f32, 0.0f32, 0.0f32);
        for xx in x.saturating_sub(1)..(x + 2).min(w) {
            for y in y0..y1 {
                let p = px(xx, y);
                for i in 0..3 {
                    c[i] += p[i];
                }
                sat +=
                    p.iter().copied().fold(0.0, f32::max) - p.iter().copied().fold(1.0, f32::min);
                if y + 1 < h {
                    tex += (lum(px(xx, y + 1)) - lum(p)).abs();
                }
                n += 1.0;
            }
        }
        let c = c.map(|v| v / n);
        (c, sat / n, tex / n)
    };
    println!("x,y,conf,spread,a_lum,a_sat,a_blue,a_tex,b_lum,b_sat,b_blue,b_tex,contrast");
    for x in 0..w {
        let Some(y) = sky.rows[x] else { continue };
        let y = y.round() as usize;
        if y < k + 2 || y + k + 2 >= h {
            continue;
        }
        let (ca, sa, ta) = band(x, y - k - 2, y - 2);
        let (cb, sb, tb) = band(x, y + 2, y + k + 2);
        let contrast =
            ((ca[0] - cb[0]).powi(2) + (ca[1] - cb[1]).powi(2) + (ca[2] - cb[2]).powi(2)).sqrt();
        println!(
            "{x},{y},{:.3},{:.2},{:.3},{:.3},{:.3},{:.4},{:.3},{:.3},{:.3},{:.4},{:.3}",
            sky.confidence[x],
            sky.spread[x],
            lum(ca),
            sa,
            ca[2] - ca[0],
            ta,
            lum(cb),
            sb,
            cb[2] - cb[0],
            tb,
            contrast
        );
    }
}
