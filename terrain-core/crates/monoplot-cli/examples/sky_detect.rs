//! Diagnostic: run the skyline detector on a photo without a band and print a CSV
//! `x,y,miss_px,kept,sigma_px` (the columns `sky-*.csv` of `sfm-register` use; miss empty,
//! kept 1, sigma = the detector's spread), every `step` columns.
//!
//! `cargo run --release --example sky_detect -- PHOTO [OVERRIDES] [STEP] > out.csv`
//! OVERRIDES as for `DetectOptions::with_overrides` (`-` for none).
//! With env `SKY_BAND=FILE` (lines `x,lo,hi` in input pixels; columns not listed have no band)
//! it runs `detect_skyline_in_band` instead (`detect_skyline_hinted`, whole width, with `SKY_HINT=1`).

use skyline::{
    detect_skyline, detect_skyline_hinted, detect_skyline_in_band, DetectOptions, ImageRef,
    PixelFormat,
};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let img = image::open(&args[0]).expect("photo").to_rgb8();
    let mut opts = DetectOptions::default();
    if let Some(o) = args.get(1).filter(|s| *s != "-") {
        opts = opts.with_overrides(o).expect("overrides");
    }
    let step: usize = args.get(2).map_or(4, |s| s.parse().expect("step"));
    let r = ImageRef {
        width: img.width(),
        height: img.height(),
        format: PixelFormat::Rgb8,
        data: img.as_raw(),
    };
    let t = std::time::Instant::now();
    let sky = match std::env::var("SKY_BAND") {
        Ok(f) => {
            let mut band = vec![None; img.width() as usize];
            for l in std::fs::read_to_string(f).expect("band file").lines() {
                let v: Vec<f64> = l
                    .split(',')
                    .map(|t| t.trim().parse().expect("band x,lo,hi"))
                    .collect();
                if let Some(b) = band.get_mut(v[0] as usize) {
                    *b = Some((v[1], v[2]));
                }
            }
            if std::env::var_os("SKY_HINT").is_some() {
                detect_skyline_hinted(&r, &opts, &band)
            } else {
                detect_skyline_in_band(&r, &opts, &band)
            }
        }
        Err(_) => detect_skyline(&r, &opts),
    };
    eprintln!("detected in {:.2} s", t.elapsed().as_secs_f64());
    println!("x,y,miss_px,kept,sigma_px");
    for x in (0..sky.rows.len()).step_by(step) {
        if let Some(y) = sky.rows[x] {
            println!("{},{:.2},,1,{:.2}", x as f64 + 0.5, y, sky.spread[x]);
        }
    }
}
