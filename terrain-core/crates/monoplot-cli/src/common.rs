//! Shared helpers: terrain loading, JSON and PNG I/O, colour maps.

use clap::Args;
use image::codecs::png::PngEncoder;
use image::{ExtendedColorType, ImageEncoder, RgbImage};
use monoplot::{Camera, CameraParams};
use serde::de::DeserializeOwned;
use std::error::Error;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;
use terrain::synthetic::{peaks_fn, test_range};
use terrain::{Encoding, FnSource, PmtilesSource, Terrain, TileSource};

pub type Res<T> = Result<T, Box<dyn Error>>;

pub const ATTRIBUTION_KEY: &str = "Attribution";
pub const ATTRIBUTION_TEXT: &str = "Mapterhorn (https://mapterhorn.com)";

/// Terrain selection shared by every command that needs elevations.
#[derive(Args, Debug, Clone)]
pub struct TerrainArgs {
    /// PMTiles DEM archive (512 px Terrarium WebP); repeat for several, in priority order.
    #[arg(long = "dem", value_name = "PATH")]
    pub dem: Vec<PathBuf>,
    /// RGB height encoding of the --dem archives (PNG or WebP is detected from the tiles): terrarium or mapbox.
    #[arg(long, default_value = "terrarium")]
    pub dem_encoding: String,
    /// Use the synthetic test range centred near LON,LAT instead of a DEM.
    #[arg(long, value_name = "LON,LAT", allow_hyphen_values = true)]
    pub synthetic: Option<String>,
    /// Decoded tile cache size in MiB. A panorama from an aircraft samples ~1400 tiles
    /// (1 MiB each); a cache smaller than that decodes them again at every render.
    #[arg(long, default_value_t = 1536)]
    pub cache_mb: usize,
}

impl TerrainArgs {
    pub fn load(&self) -> Res<Arc<Terrain>> {
        let cache = self.cache_mb << 20;
        match (&self.synthetic, self.dem.is_empty()) {
            (Some(_), false) => Err("use either --dem or --synthetic, not both".into()),
            (None, true) => {
                Err("a terrain source is required: --dem PATH or --synthetic LON,LAT".into())
            }
            (Some(s), true) => {
                let (lon, lat) = parse_lonlat(s)?;
                Ok(Arc::new(synthetic_terrain(lon, lat, cache)?))
            }
            (None, false) => {
                let encoding = Encoding::parse(&self.dem_encoding).ok_or_else(|| {
                    format!(
                        "--dem-encoding must be terrarium or mapbox, got '{}'",
                        self.dem_encoding
                    )
                })?;
                let sources = self
                    .dem
                    .iter()
                    .map(|p| {
                        PmtilesSource::open(p)
                            .map(|s| s.with_encoding(encoding))
                            .map(|s| Box::new(s) as Box<dyn TileSource>)
                            .map_err(|e| format!("{}: {e}", p.display()))
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                Ok(Arc::new(Terrain::new(sources, cache)?))
            }
        }
    }

    /// Whether outputs derived from this terrain must carry the Mapterhorn attribution.
    pub fn needs_attribution(&self) -> bool {
        !self.dem.is_empty()
    }
}

pub fn parse_lonlat(s: &str) -> Res<(f64, f64)> {
    let (a, b) = s
        .split_once(',')
        .ok_or_else(|| format!("expected LON,LAT, got '{s}'"))?;
    Ok((a.trim().parse()?, b.trim().parse()?))
}

pub fn synthetic_terrain(lon: f64, lat: f64, cache_bytes: usize) -> Res<Terrain> {
    let f = peaks_fn(500.0, test_range(lon, lat));
    let src: Box<dyn TileSource> = Box::new(FnSource::new(f, 0, 15, 256));
    Ok(Terrain::new(vec![src], cache_bytes)?)
}

pub fn read_json<T: DeserializeOwned>(path: &Path) -> Res<T> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()).into())
}

pub fn write_json<T: serde::Serialize>(path: &Path, v: &T) -> Res<()> {
    std::fs::write(path, serde_json::to_string_pretty(v)? + "\n")
        .map_err(|e| format!("{}: {e}", path.display()).into())
}

pub fn load_camera(path: &Path) -> Res<Camera> {
    Ok(read_json::<CameraParams>(path)?.into())
}

pub fn load_photo(path: &Path) -> Res<RgbImage> {
    Ok(image::open(path)
        .map_err(|e| format!("{}: {e}", path.display()))?
        .to_rgb8())
}

/// Encodes a PNG, optionally with one tEXt chunk inserted right after IHDR.
pub fn encode_png(img: &RgbImage, text: Option<(&str, &str)>) -> Res<Vec<u8>> {
    let mut buf = Vec::new();
    PngEncoder::new(&mut buf).write_image(
        img.as_raw(),
        img.width(),
        img.height(),
        ExtendedColorType::Rgb8,
    )?;
    if let Some((key, value)) = text {
        // 8 byte signature + IHDR chunk (4 length + 4 type + 13 data + 4 crc).
        const AFTER_IHDR: usize = 33;
        let mut data = key.as_bytes().to_vec();
        data.push(0);
        data.extend_from_slice(value.as_bytes());
        let mut chunk = (data.len() as u32).to_be_bytes().to_vec();
        let mut body = b"tEXt".to_vec();
        body.extend_from_slice(&data);
        chunk.extend_from_slice(&body);
        chunk.extend_from_slice(&crc32(&body).to_be_bytes());
        buf.splice(AFTER_IHDR..AFTER_IHDR, chunk);
    }
    Ok(buf)
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in bytes {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// Saves a PNG, adding the Mapterhorn attribution chunk when `attribute` is set.
pub fn save_png(img: &RgbImage, path: &Path, attribute: bool) -> Res<()> {
    let text = attribute.then_some((ATTRIBUTION_KEY, ATTRIBUTION_TEXT));
    std::fs::write(path, encode_png(img, text)?).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(())
}

pub fn lerp_color(a: [u8; 3], b: [u8; 3], t: f64) -> [u8; 3] {
    let t = t.clamp(0.0, 1.0);
    std::array::from_fn(|k| (a[k] as f64 * (1.0 - t) + b[k] as f64 * t).round() as u8)
}

/// Position of a distance on a log scale from 100 m to 150 km, in 0..=1.
pub fn log_distance_t(d: f64) -> f64 {
    ((d.max(100.0) / 100.0).ln() / (150_000.0f64 / 100.0).ln()).clamp(0.0, 1.0)
}

/// Colour for ridge points: near is yellow, far is deep blue.
pub fn distance_color(d: f64) -> [u8; 3] {
    const STOPS: [[u8; 3]; 4] = [[255, 230, 60], [230, 80, 60], [150, 40, 150], [40, 60, 190]];
    let t = log_distance_t(d) * 3.0;
    let i = (t.floor() as usize).min(2);
    lerp_color(STOPS[i], STOPS[i + 1], t - i as f64)
}

/// Peak resident memory of this process in MiB (Linux only).
pub fn peak_rss_mib() -> Option<f64> {
    let s = std::fs::read_to_string("/proc/self/status").ok()?;
    let kb: f64 = s
        .lines()
        .find_map(|l| l.strip_prefix("VmHWM:"))?
        .trim()
        .trim_end_matches("kB")
        .trim()
        .parse()
        .ok()?;
    Some(kb / 1024.0)
}

pub fn timed<T>(f: impl FnOnce() -> T) -> (T, f64) {
    let t = Instant::now();
    let v = f();
    (v, t.elapsed().as_secs_f64())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn png_text_chunk_round_trips() {
        let img = RgbImage::from_pixel(5, 4, image::Rgb([1, 2, 3]));
        let bytes = encode_png(&img, Some((ATTRIBUTION_KEY, ATTRIBUTION_TEXT))).unwrap();
        let needle = format!("tEXtAttribution\0{ATTRIBUTION_TEXT}");
        assert!(bytes.windows(needle.len()).any(|w| w == needle.as_bytes()));
        let back = image::load_from_memory(&bytes).unwrap().to_rgb8();
        assert_eq!(back, img);
    }

    #[test]
    fn crc32_known_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn lonlat_parsing() {
        assert_eq!(parse_lonlat("-122.4, 37.8").unwrap(), (-122.4, 37.8));
        assert!(parse_lonlat("5").is_err());
    }
}

/// Lens EXIF from `exiftool -j` (with or without `-n`) output for one image: the first
/// object of the array, or a bare object.
pub fn read_lens_exif(path: &Path) -> Res<monoplot::lens::LensExif> {
    let v: serde_json::Value = read_json(path)?;
    let o = match &v {
        serde_json::Value::Array(a) => a.first().cloned().unwrap_or_default(),
        _ => v,
    };
    // `-n` gives numbers; without it values read like "4.2 mm" or "29 mm".
    let num = |k: &str| -> Option<f64> {
        match o.get(k)? {
            serde_json::Value::Number(n) => n.as_f64(),
            serde_json::Value::String(s) => s.split_whitespace().next()?.parse().ok(),
            _ => None,
        }
    };
    let px = |k: &str| num(k).filter(|x| *x > 0.0).map(|x| x as u32);
    Ok(monoplot::lens::LensExif {
        lens_model: o
            .get("LensModel")
            .and_then(|s| s.as_str())
            .map(str::to_string),
        focal_mm: num("FocalLength"),
        f35: num("FocalLengthIn35mmFormat"),
        digital_zoom: num("DigitalZoomRatio"),
        frame: px("ExifImageWidth").zip(px("ExifImageHeight")),
    })
}
