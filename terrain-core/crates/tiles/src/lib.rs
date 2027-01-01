//! Map tiles made on the device from the elevation model: contour lines (vector) and slope
//! shading (PNG), and the small web server that hands them to the map.

pub mod contours;
pub mod mvt;
pub mod server;
pub mod slope;

pub use server::{Server, Stats};

use terrain::{Terrain, TileId};

/// Elevation that a tile needs couldn't be loaded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gap;

/// Heights at `n` x `n` points of a tile: `at(i)` is the position of column or row `i`, in tiles.
/// Elevation is read one zoom coarser, where a 512 px elevation tile has a pixel for each 1/256 of ours.
/// Points beyond the data are NaN. An error if some of it failed to load: another try may give all.
fn heights(terrain: &Terrain, tile: TileId, n: usize, at: impl Fn(usize) -> f64) -> Result<Vec<f32>, Gap> {
    let world = (1u64 << tile.z) as f64;
    let wanted = tile.z.saturating_sub(1).min(terrain.max_zoom());
    // Looked up once: where nothing is saved, each point would search every zoom again, which took seconds for a tile.
    let mut zoom = None;
    for z in (0..=wanted).rev() {
        let id = TileId::new(z, tile.x >> (tile.z - z), tile.y >> (tile.z - z));
        if terrain.tile(id).is_some() {
            zoom = Some(z);
            break;
        }
        if terrain.failed(id) {
            return Err(Gap);
        }
    }
    let Some(zoom) = zoom else { return Ok(vec![f32::NAN; n * n]) };
    let mut sampler = terrain.sampler();
    let mut out = Vec::with_capacity(n * n);
    for j in 0..n {
        let y = (tile.y as f64 + at(j)) / world;
        for i in 0..n {
            let x = (tile.x as f64 + at(i)) / world;
            out.push(sampler.elevation_mercator(x, y, zoom).map_or(f32::NAN, |h| h as f32));
        }
    }
    if sampler.missed() { Err(Gap) } else { Ok(out) }
}
