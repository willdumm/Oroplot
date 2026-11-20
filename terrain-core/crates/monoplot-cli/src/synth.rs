//! Renders the synthetic test range to a 512 px Terrarium WebP PMTiles archive.

use crate::common::Res;
use clap::Args as ClapArgs;
use pmtiles_sync::{write_archive, TileType, WriterOptions};
use rayon::prelude::*;
use std::path::PathBuf;
use terrain::synthetic::{peaks_fn, test_range};
use terrain::tile::{encode_terrarium_webp, mercator_x, mercator_y};
use terrain::{FnSource, TileId};

#[derive(ClapArgs)]
pub struct Args {
    /// Longitude of the range centre.
    #[arg(long, allow_negative_numbers = true)]
    lon: f64,
    /// Latitude of the range centre.
    #[arg(long, allow_negative_numbers = true)]
    lat: f64,
    /// Radius around the centre to cover, in km.
    #[arg(long, default_value_t = 30.0)]
    radius_km: f64,
    #[arg(long, default_value_t = 8)]
    min_zoom: u8,
    #[arg(long, default_value_t = 12)]
    max_zoom: u8,
    /// Round elevations to a multiple of this many metres before encoding (0 = off); shrinks the archive.
    #[arg(long, default_value_t = 0.0)]
    quantize_m: f64,
    #[arg(long)]
    out: PathBuf,
}

/// Inclusive tile ranges `(x0, x1, y0, y1)` at zoom `z` covering the radius around the centre.
fn tile_range(a: &Args, z: u8) -> (u32, u32, u32, u32) {
    let dlat = a.radius_km / 111.195;
    let dlon = a.radius_km / (111.195 * a.lat.to_radians().cos());
    let n = (1u64 << z) as f64;
    let clamp = |v: f64| (v.floor().max(0.0) as u64).min((1u64 << z) - 1) as u32;
    (
        clamp(mercator_x(a.lon - dlon) * n),
        clamp(mercator_x(a.lon + dlon) * n),
        clamp(mercator_y(a.lat + dlat) * n),
        clamp(mercator_y(a.lat - dlat) * n),
    )
}

pub fn run(a: Args) -> Res<()> {
    if a.min_zoom > a.max_zoom {
        return Err("--min-zoom must not exceed --max-zoom".into());
    }
    let f = peaks_fn(500.0, test_range(a.lon, a.lat));
    let src = FnSource::new(f, a.min_zoom, a.max_zoom, 512);
    let mut ids = Vec::new();
    for z in a.min_zoom..=a.max_zoom {
        let (x0, x1, y0, y1) = tile_range(&a, z);
        for x in x0..=x1 {
            for y in y0..=y1 {
                ids.push(TileId::new(z, x, y));
            }
        }
    }
    eprintln!(
        "rendering {} tiles (z{}-{})",
        ids.len(),
        a.min_zoom,
        a.max_zoom
    );
    let tiles = ids
        .par_iter()
        .map(|&id| {
            let mut t = src.render(id);
            if a.quantize_m > 0.0 {
                let q = a.quantize_m as f32;
                t.data.iter_mut().for_each(|v| *v = (*v / q).round() * q);
            }
            encode_terrarium_webp(&t).map(|b| ((id.z, id.x, id.y), b))
        })
        .collect::<Result<Vec<_>, _>>()?;

    let dlat = a.radius_km / 111.195;
    let dlon = a.radius_km / (111.195 * a.lat.to_radians().cos());
    let metadata = serde_json::json!({
        "name": "synthetic-range",
        "description": format!(
            "Synthetic Gaussian-peak test range (terrain::synthetic::test_range) centred at {},{}; 512 px Terrarium WebP",
            a.lon, a.lat
        ),
        "format": "webp",
        "encoding": "terrarium",
        "attribution": "Synthetic data, no real DEM content",
    });
    let opts = WriterOptions {
        tile_type: TileType::Webp,
        metadata: metadata.to_string(),
        bounds: Some([a.lon - dlon, a.lat - dlat, a.lon + dlon, a.lat + dlat]),
        ..WriterOptions::default()
    };
    let file = std::fs::File::create(&a.out).map_err(|e| format!("{}: {e}", a.out.display()))?;
    write_archive(std::io::BufWriter::new(file), tiles, &opts)?;
    let size = std::fs::metadata(&a.out)?.len();
    println!("wrote {} ({:.2} MB)", a.out.display(), size as f64 / 1e6);
    Ok(())
}
