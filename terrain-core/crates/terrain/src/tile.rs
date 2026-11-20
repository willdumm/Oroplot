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

/// Decodes a Terrarium RGB or RGBA pixel buffer.
pub fn decode_terrarium_pixels(
    pixels: &[u8],
    channels: usize,
    size: u32,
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
        .map(|p| terrarium_decode(p[0], p[1], p[2]))
        .collect();
    Ok(ElevationTile { size, data })
}

/// Decodes a Terrarium-encoded WebP tile.
pub fn decode_terrarium_webp(bytes: &[u8]) -> Result<ElevationTile, TerrainError> {
    let mut dec = image_webp::WebPDecoder::new(std::io::Cursor::new(bytes))
        .map_err(|e| TerrainError::Decode(e.to_string()))?;
    let (w, h) = dec.dimensions();
    if w != h {
        return Err(TerrainError::Decode(format!("non-square tile {w}x{h}")));
    }
    let len = dec
        .output_buffer_size()
        .ok_or_else(|| TerrainError::Decode("tile too large".into()))?;
    let mut buf = vec![0u8; len];
    dec.read_image(&mut buf)
        .map_err(|e| TerrainError::Decode(e.to_string()))?;
    let channels = if dec.has_alpha() { 4 } else { 3 };
    decode_terrarium_pixels(&buf, channels, w)
}

/// Encodes an elevation tile as lossless Terrarium WebP (for tests and test data).
pub fn encode_terrarium_webp(tile: &ElevationTile) -> Result<Vec<u8>, TerrainError> {
    let rgb: Vec<u8> = tile
        .data
        .iter()
        .flat_map(|&e| terrarium_encode(e))
        .collect();
    let mut out = Vec::new();
    image_webp::WebPEncoder::new(&mut out)
        .encode(&rgb, tile.size, tile.size, image_webp::ColorType::Rgb8)
        .map_err(|e| TerrainError::Decode(e.to_string()))?;
    Ok(out)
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
