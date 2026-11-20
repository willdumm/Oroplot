//! Equirectangular panorama image: terrain under the skyline, ridge dots coloured by distance.

use crate::common::{distance_color, lerp_color, peak_rss_mib, save_png, timed, Res, TerrainArgs};
use crate::draw;
use clap::Args as ClapArgs;
use geo_util::{LonLatAlt, DEFAULT_REFRACTION_K};
use image::{Rgb, RgbImage};
use monoplot::{HorizonOptions, Panorama};
use std::io::Write;
use std::path::PathBuf;

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    #[arg(long, allow_negative_numbers = true)]
    lon: f64,
    #[arg(long, allow_negative_numbers = true)]
    lat: f64,
    /// Viewpoint altitude in metres (default: DEM + 1.6 m).
    #[arg(long, allow_negative_numbers = true)]
    alt: Option<f64>,
    /// Azimuth bins over 360 degrees (also the image width).
    #[arg(long, default_value_t = 3600)]
    bins: usize,
    /// Furthest terrain considered, in km.
    #[arg(long, default_value_t = 150.0)]
    max_km: f64,
    #[arg(long)]
    out: PathBuf,
    /// Also write azimuth_deg, elevation_deg, distance_m of the skyline.
    #[arg(long)]
    csv: Option<PathBuf>,
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    let alt = match a.alt {
        Some(h) => h,
        None => {
            terrain
                .elevation(a.lon, a.lat)
                .ok_or("no terrain at the viewpoint; pass --alt")?
                + 1.6
        }
    };
    let opts = HorizonOptions {
        bins: a.bins,
        max_dist: a.max_km * 1000.0,
        ..HorizonOptions::default()
    };
    let (pano, secs) = timed(|| {
        Panorama::render(
            &terrain,
            LonLatAlt::new(a.lon, a.lat, alt),
            DEFAULT_REFRACTION_K,
            &opts,
        )
    });
    println!(
        "panorama: {} bins, viewpoint alt {alt:.1} m, rendered in {secs:.3} s, panorama data {:.2} MiB, peak RSS {} MiB",
        a.bins,
        pano.memory_bytes() as f64 / (1 << 20) as f64,
        peak_rss_mib().map_or("n/a".into(), |m| format!("{m:.0}")),
    );
    if terrain.fetch_errors() > 0 {
        eprintln!("warning: {} tile fetches failed", terrain.fetch_errors());
    }

    if let Some(path) = &a.csv {
        let mut f = std::io::BufWriter::new(
            std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?,
        );
        writeln!(f, "azimuth_deg,elevation_deg,distance_m")?;
        for p in pano.skyline() {
            writeln!(
                f,
                "{:.4},{:.5},{:.1}",
                p.az.to_degrees(),
                p.el.to_degrees(),
                p.d
            )?;
        }
        f.flush()?;
    }

    let img = draw_panorama(&pano)?;
    save_png(&img, &a.out, a.terrain.needs_attribution())?;
    println!(
        "wrote {} ({}x{})",
        a.out.display(),
        img.width(),
        img.height()
    );
    Ok(())
}

fn draw_panorama(pano: &Panorama) -> Res<RgbImage> {
    let ridges = pano.ridges();
    let skyline: Vec<Option<f64>> = (0..pano.bins)
        .map(|i| pano.profile(i).last().map(|s| (s.el as f64).to_degrees()))
        .collect();
    let els = ridges
        .iter()
        .map(|r| r.el.to_degrees())
        .chain(skyline.iter().flatten().copied());
    let (lo, hi) = els.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), e| {
        (l.min(e), h.max(e))
    });
    if !lo.is_finite() {
        return Err("no terrain visible from the viewpoint".into());
    }
    let (lo, hi) = (lo - 1.0, (hi + 1.5).max(lo + 5.0));
    let w = pano.bins as u32;
    let ppd_x = w as f64 / 360.0;
    let h = (((hi - lo) * ppd_x * 3.0).ceil() as u32).clamp(100, 2000);
    let ppd_y = h as f64 / (hi - lo);
    let y_of = |el_deg: f64| (hi - el_deg) * ppd_y;
    let x_of = |az_rad: f64| az_rad.to_degrees() * ppd_x;

    let mut img = RgbImage::new(w, h);
    for y in 0..h {
        let sky = lerp_color([90, 140, 210], [200, 225, 245], y as f64 / h as f64);
        let ground = lerp_color([120, 110, 100], [50, 45, 40], y as f64 / h as f64);
        for x in 0..w {
            let below = skyline[x as usize].is_some_and(|e| (y as f64 + 0.5) >= y_of(e));
            img.put_pixel(x, y, Rgb(if below { ground } else { sky }));
        }
    }
    // Elevation grid every 5 degrees, horizon dashed.
    let mut e = (lo / 5.0).ceil() * 5.0;
    while e <= hi {
        let dash = if e == 0.0 { Some((6.0, 4.0)) } else { None };
        let alpha_color = if e == 0.0 {
            [255, 255, 255]
        } else {
            [210, 210, 210]
        };
        draw::polyline(
            &mut img,
            &[[0.0, y_of(e)], [w as f64, y_of(e)]],
            alpha_color,
            1.0,
            dash,
        );
        e += 5.0;
    }
    for deg in (0..=360).step_by(30) {
        let x = deg as f64 * ppd_x;
        draw::polyline(
            &mut img,
            &[[x, 0.0], [x, h as f64]],
            [235, 235, 235],
            1.0,
            Some((3.0, 5.0)),
        );
    }
    let outline: Vec<[f64; 2]> = skyline
        .iter()
        .enumerate()
        .filter_map(|(i, e)| e.map(|e| [i as f64 + 0.5, y_of(e)]))
        .collect();
    draw::polyline(&mut img, &outline, [20, 20, 20], 1.0, None);
    for r in &ridges {
        draw::disc(
            &mut img,
            x_of(r.az),
            y_of(r.el.to_degrees()),
            1.6,
            distance_color(r.d),
        );
    }
    for (az, ch) in [(0, 'N'), (90, 'E'), (180, 'S'), (270, 'W')] {
        draw::glyph(&mut img, ch, (az as f64 * ppd_x) as i64 + 5, 6, 3);
    }
    Ok(img)
}
