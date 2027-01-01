//! Slope shading of one map tile, in the bands used for avalanche terrain.

use crate::Gap;
use terrain::{tile, Terrain, TileId};

pub const SIZE: usize = 256;

/// Colour of a slope in degrees, or `None` where it is gentle.
fn band(degrees: f32) -> Option<[u8; 4]> {
    Some(match degrees {
        d if d < 27.0 => return None,
        d if d < 30.0 => [245, 220, 60, 255],
        d if d < 35.0 => [240, 150, 40, 255],
        d if d < 45.0 => [215, 50, 45, 255],
        _ => [125, 60, 150, 255],
    })
}

/// PNG, clear where the slope is gentle or unknown.
pub fn tile(terrain: &Terrain, id: TileId) -> Result<Vec<u8>, Gap> {
    let n = SIZE + 2; // one pixel more on each side
    let h = crate::heights(terrain, id, n, |i| (i as f64 - 0.5) / SIZE as f64)?;
    let lat = tile::mercator_to_lat((id.y as f64 + 0.5) / (1u64 << id.z) as f64);
    let run = 2.0 * tile::pixel_size(lat, id.z, SIZE as u32) as f32;
    let mut rgba = vec![0u8; SIZE * SIZE * 4];
    for j in 0..SIZE {
        for i in 0..SIZE {
            let k = (j + 1) * n + i + 1;
            let rise = (h[k + 1] - h[k - 1]).hypot(h[k + n] - h[k - n]);
            if let Some(c) = band((rise / run).atan().to_degrees()).filter(|_| rise.is_finite()) {
                rgba[4 * (j * SIZE + i)..][..4].copy_from_slice(&c);
            }
        }
    }
    let mut out = Vec::new();
    let mut png = png::Encoder::new(&mut out, SIZE as u32, SIZE as u32);
    png.set_color(png::ColorType::Rgba);
    png.set_depth(png::BitDepth::Eight);
    png.set_compression(png::Compression::Fast);
    // Writing to memory can't fail, and the sizes match.
    png.write_header().and_then(|mut w| w.write_image_data(&rgba)).expect("png");
    Ok(out)
}
