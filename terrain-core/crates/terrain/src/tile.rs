//! Tile addressing, Web Mercator maths and Terrarium decoding.

use crate::TerrainError;
use std::f64::consts::PI;

/// Equatorial circumference of the Web Mercator sphere (m).
pub const EARTH_CIRCUMFERENCE: f64 = 40_075_016.685_578_5;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TileId {
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

impl TileId {
    pub fn new(z: u8, x: u32, y: u32) -> Self {
        Self { z, x, y }
    }
}

/// A decoded square elevation tile, row-major from the north-west corner.
#[derive(Debug, Clone)]
pub struct ElevationTile {
    pub size: u32,
    pub data: Vec<f32>,
}

impl ElevationTile {
    pub fn get(&self, col: u32, row: u32) -> f32 {
        self.data[(row * self.size + col) as usize]
    }

    pub fn bytes(&self) -> usize {
        self.data.len() * std::mem::size_of::<f32>()
    }
}

/// Web Mercator x in tile units at zoom 0 (0 at lon -180, 1 at lon +180).
pub fn mercator_x(lon: f64) -> f64 {
    (lon + 180.0) / 360.0
}

/// Web Mercator y in tile units at zoom 0 (0 at the north edge).
pub fn mercator_y(lat: f64) -> f64 {
    let lat = lat.clamp(-85.051_128_78, 85.051_128_78).to_radians();
    (1.0 - (lat.tan() + 1.0 / lat.cos()).ln() / PI) / 2.0
}

pub fn mercator_to_lon(x: f64) -> f64 {
    x * 360.0 - 180.0
}

pub fn mercator_to_lat(y: f64) -> f64 {
    (PI * (1.0 - 2.0 * y)).sinh().atan().to_degrees()
}

/// Ground size of one pixel (m) at a latitude for a zoom and tile size.
pub fn pixel_size(lat: f64, z: u8, tile_size: u32) -> f64 {
    EARTH_CIRCUMFERENCE * lat.to_radians().cos() / (tile_size as f64 * (1u64 << z) as f64)
}

/// ceil(log2 q) for a positive normal `q`, exactly, from its exponent and mantissa bits
/// (a libm `log2` per terrain sample is slow in wasm).
#[inline]
pub fn ceil_log2(q: f64) -> i32 {
    let b = q.to_bits();
    let e = ((b >> 52) & 0x7ff) as i32 - 1023;
    e + (b & ((1 << 52) - 1) != 0) as i32
}

/// Terrarium encoding: `elevation = R*256 + G + B/256 - 32768`.
pub fn terrarium_decode(r: u8, g: u8, b: u8) -> f32 {
    (r as f32 * 256.0 + g as f32 + b as f32 / 256.0) - 32768.0
}

/// Inverse of [`terrarium_decode`], quantised to 1/256 m.
pub fn terrarium_encode(elev: f32) -> [u8; 3] {
    let v = ((elev as f64 + 32768.0) * 256.0)
        .round()
        .clamp(0.0, 16_777_215.0) as u32;
    [(v >> 16) as u8, (v >> 8) as u8, v as u8]
}

/// How elevation is packed into RGB.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Encoding {
    /// `elevation = R*256 + G + B/256 - 32768`.
    #[default]
    Terrarium,
    /// Mapbox Terrain-RGB: `elevation = -10000 + (R*65536 + G*256 + B) * 0.1`.
    Mapbox,
}

impl Encoding {
    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "terrarium" => Some(Self::Terrarium),
            "mapbox" => Some(Self::Mapbox),
            _ => None,
        }
    }

    pub fn decode(self, r: u8, g: u8, b: u8) -> f32 {
        match self {
            Self::Terrarium => terrarium_decode(r, g, b),
            Self::Mapbox => mapbox_decode(r, g, b),
        }
    }

    /// Inverse of [`Self::decode`] (quantised), for tests and test data.
    pub fn encode(self, elev: f32) -> [u8; 3] {
        match self {
            Self::Terrarium => terrarium_encode(elev),
            Self::Mapbox => {
                let v = ((elev as f64 + 10_000.0) * 10.0)
                    .round()
                    .clamp(0.0, 16_777_215.0) as u32;
                [(v >> 16) as u8, (v >> 8) as u8, v as u8]
            }
        }
    }
}

/// Mapbox Terrain-RGB decoding.
pub fn mapbox_decode(r: u8, g: u8, b: u8) -> f32 {
    (-10_000.0 + (r as f64 * 65536.0 + g as f64 * 256.0 + b as f64) * 0.1) as f32
}

/// Decodes an RGB or RGBA pixel buffer.
pub fn decode_dem_pixels(
    pixels: &[u8],
    channels: usize,
    size: u32,
    encoding: Encoding,
) -> Result<ElevationTile, TerrainError> {
    let n = (size * size) as usize;
    if pixels.len() != n * channels {
        return Err(TerrainError::Decode(format!(
            "expected {} bytes for a {size}px tile, got {}",
            n * channels,
            pixels.len()
        )));
    }
    let data = pixels
        .chunks_exact(channels)
        .map(|p| encoding.decode(p[0], p[1], p[2]))
        .collect();
    Ok(ElevationTile { size, data })
}

/// Decodes a Terrarium RGB or RGBA pixel buffer.
pub fn decode_terrarium_pixels(
    pixels: &[u8],
    channels: usize,
    size: u32,
) -> Result<ElevationTile, TerrainError> {
    decode_dem_pixels(pixels, channels, size, Encoding::Terrarium)
}

const PNG_SIGNATURE: &[u8] = b"\x89PNG\r\n\x1a\n";

fn decode_err(e: impl std::fmt::Display) -> TerrainError {
    TerrainError::Decode(e.to_string())
}

/// Pixel dimensions of a PNG or WebP image without decoding its pixels.
pub fn image_dimensions(bytes: &[u8]) -> Result<(u32, u32), TerrainError> {
    if bytes.starts_with(PNG_SIGNATURE) {
        let reader = png::Decoder::new(std::io::Cursor::new(bytes))
            .read_info()
            .map_err(decode_err)?;
        let info = reader.info();
        Ok((info.width, info.height))
    } else {
        image_webp::WebPDecoder::new(std::io::Cursor::new(bytes))
            .map(|d| d.dimensions())
            .map_err(decode_err)
    }
}

/// Decodes an elevation tile from PNG or WebP bytes (detected from the content).
pub fn decode_dem_image(bytes: &[u8], encoding: Encoding) -> Result<ElevationTile, TerrainError> {
    let (w, h, buf, channels) = if bytes.starts_with(PNG_SIGNATURE) {
        let mut dec = png::Decoder::new(std::io::Cursor::new(bytes));
        dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
        let mut reader = dec.read_info().map_err(decode_err)?;
        let mut buf = vec![0u8; reader.output_buffer_size()];
        let info = reader.next_frame(&mut buf).map_err(decode_err)?;
        let channels = match info.color_type {
            png::ColorType::Rgb => 3,
            png::ColorType::Rgba => 4,
            c => {
                return Err(TerrainError::Decode(format!(
                    "unsupported PNG colour type {c:?}"
                )))
            }
        };
        buf.truncate(info.buffer_size());
        (info.width, info.height, buf, channels)
    } else {
        let mut dec =
            image_webp::WebPDecoder::new(std::io::Cursor::new(bytes)).map_err(decode_err)?;
        let (w, h) = dec.dimensions();
        let len = dec
            .output_buffer_size()
            .ok_or_else(|| TerrainError::Decode("tile too large".into()))?;
        let mut buf = vec![0u8; len];
        dec.read_image(&mut buf).map_err(decode_err)?;
        (w, h, buf, if dec.has_alpha() { 4 } else { 3 })
    };
    if w != h {
        return Err(TerrainError::Decode(format!("non-square tile {w}x{h}")));
    }
    decode_dem_pixels(&buf, channels, w, encoding)
}

/// Decodes a Terrarium-encoded WebP (or PNG) tile.
pub fn decode_terrarium_webp(bytes: &[u8]) -> Result<ElevationTile, TerrainError> {
    decode_dem_image(bytes, Encoding::Terrarium)
}

/// Encodes an elevation tile as a lossless RGB PNG (for tests and test data).
pub fn encode_dem_png(tile: &ElevationTile, encoding: Encoding) -> Result<Vec<u8>, TerrainError> {
    let rgb: Vec<u8> = tile.data.iter().flat_map(|&e| encoding.encode(e)).collect();
    let mut out = Vec::new();
    let mut enc = png::Encoder::new(&mut out, tile.size, tile.size);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header()
        .and_then(|mut w| w.write_image_data(&rgb))
        .map_err(decode_err)?;
    Ok(out)
}

/// Encodes an elevation tile as lossless WebP in the given encoding (for tests and test data).
pub fn encode_dem_webp(tile: &ElevationTile, encoding: Encoding) -> Result<Vec<u8>, TerrainError> {
    let rgb: Vec<u8> = tile.data.iter().flat_map(|&e| encoding.encode(e)).collect();
    let mut out = Vec::new();
    image_webp::WebPEncoder::new(&mut out)
        .encode(&rgb, tile.size, tile.size, image_webp::ColorType::Rgb8)
        .map_err(decode_err)?;
    Ok(out)
}

/// Encodes an elevation tile as lossless Terrarium WebP (for tests and test data).
pub fn encode_terrarium_webp(tile: &ElevationTile) -> Result<Vec<u8>, TerrainError> {
    encode_dem_webp(tile, Encoding::Terrarium)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn terrarium_known_values() {
        assert_eq!(terrarium_decode(128, 0, 0), 0.0);
        assert_eq!(terrarium_decode(128, 100, 128), 100.5);
        assert_eq!(terrarium_decode(0, 0, 0), -32768.0);
        for e in [-430.25f32, 0.0, 4478.0, 8848.86] {
            let [r, g, b] = terrarium_encode(e);
            assert!((terrarium_decode(r, g, b) - e).abs() <= 1.0 / 512.0, "{e}");
        }
    }

    #[test]
    fn mercator_round_trip() {
        for &(lon, lat) in &[(0.0, 0.0), (7.65, 45.97), (-122.4, 37.8), (179.0, -60.0)] {
            assert_abs_diff_eq!(mercator_to_lon(mercator_x(lon)), lon, epsilon = 1e-10);
            assert_abs_diff_eq!(mercator_to_lat(mercator_y(lat)), lat, epsilon = 1e-10);
        }
        assert_abs_diff_eq!(mercator_y(0.0), 0.5, epsilon = 1e-12);
    }

    #[test]
    fn mapbox_known_values() {
        assert!((mapbox_decode(0, 0, 0) + 10_000.0).abs() < 1e-3);
        for e in [-430.2f32, 0.0, 1602.1, 4478.0, 8848.9] {
            let [r, g, b] = Encoding::Mapbox.encode(e);
            assert!((mapbox_decode(r, g, b) - e).abs() <= 0.051, "{e}");
        }
        // 0 m is 100000 * 0.1 - 10000.
        let [r, g, b] = Encoding::Mapbox.encode(0.0);
        assert_eq!((r as u32) << 16 | (g as u32) << 8 | b as u32, 100_000);
    }

    #[test]
    fn png_and_webp_round_trip_in_both_encodings() {
        let size = 16;
        let data: Vec<f32> = (0..size * size).map(|i| i as f32 * 7.3 - 150.0).collect();
        let tile = ElevationTile { size, data };
        for enc in [Encoding::Terrarium, Encoding::Mapbox] {
            let tol = if enc == Encoding::Terrarium {
                0.01
            } else {
                0.051
            };
            for bytes in [
                encode_dem_png(&tile, enc).unwrap(),
                encode_dem_webp(&tile, enc).unwrap(),
            ] {
                assert_eq!(image_dimensions(&bytes).unwrap(), (size, size));
                let back = decode_dem_image(&bytes, enc).unwrap();
                assert_eq!(back.size, size);
                for (a, b) in tile.data.iter().zip(&back.data) {
                    assert!((a - b).abs() <= tol, "{enc:?}: {a} vs {b}");
                }
            }
        }
        assert!(decode_dem_image(b"junk", Encoding::Terrarium).is_err());
    }

    #[test]
    fn webp_round_trip() {
        let size = 32;
        let data: Vec<f32> = (0..size * size)
            .map(|i| (i as f32) * 3.25 - 200.0)
            .collect();
        let tile = ElevationTile { size, data };
        let bytes = encode_terrarium_webp(&tile).unwrap();
        let back = decode_terrarium_webp(&bytes).unwrap();
        assert_eq!(back.size, size);
        for (a, b) in tile.data.iter().zip(&back.data) {
            assert!((a - b).abs() < 0.01, "{a} vs {b}");
        }
    }
}
