//! Elevation tile sources: PMTiles archives and analytic synthetic terrain.

use crate::tile::{decode_terrarium_webp, mercator_to_lat, mercator_to_lon, ElevationTile, TileId};
use crate::TerrainError;
use pmtiles_sync::{ReadAt, Reader, TileType};
use std::path::Path;

pub trait TileSource: Send + Sync {
    fn min_zoom(&self) -> u8;
    fn max_zoom(&self) -> u8;
    /// Edge length of every tile in pixels.
    fn tile_size(&self) -> u32;
    /// Fetches and decodes a tile; `Ok(None)` if the source does not have it.
    fn fetch(&self, id: TileId) -> Result<Option<ElevationTile>, TerrainError>;
}

/// A Mapterhorn-style archive: Terrarium-encoded WebP tiles.
pub struct PmtilesSource<R: ReadAt> {
    reader: Reader<R>,
    tile_size: u32,
}

impl PmtilesSource<std::fs::File> {
    /// Opens an archive of 512 px tiles (the Mapterhorn tile size).
    pub fn open(path: impl AsRef<Path>) -> Result<Self, TerrainError> {
        Self::new(Reader::open(path)?, 512)
    }
}

impl<R: ReadAt> PmtilesSource<R> {
    pub fn new(reader: Reader<R>, tile_size: u32) -> Result<Self, TerrainError> {
        match reader.header().tile_type {
            TileType::Webp => Ok(Self { reader, tile_size }),
            t => Err(TerrainError::Decode(format!(
                "unsupported DEM tile type {t:?}"
            ))),
        }
    }

    pub fn reader(&self) -> &Reader<R> {
        &self.reader
    }
}

impl<R: ReadAt> TileSource for PmtilesSource<R> {
    fn min_zoom(&self) -> u8 {
        self.reader.header().min_zoom
    }

    fn max_zoom(&self) -> u8 {
        self.reader.header().max_zoom
    }

    fn tile_size(&self) -> u32 {
        self.tile_size
    }

    fn fetch(&self, id: TileId) -> Result<Option<ElevationTile>, TerrainError> {
        let Some(bytes) = self.reader.get_tile(id.z, id.x, id.y)? else {
            return Ok(None);
        };
        let tile = decode_terrarium_webp(&bytes)?;
        if tile.size != self.tile_size {
            return Err(TerrainError::Decode(format!(
                "tile {id:?} is {}px, expected {}px",
                tile.size, self.tile_size
            )));
        }
        Ok(Some(tile))
    }
}

/// Terrain generated from a function of (lon, lat), sampled at pixel centres.
/// Optionally limited to a lon/lat box, outside which tiles are absent.
pub struct FnSource<F> {
    f: F,
    min_zoom: u8,
    max_zoom: u8,
    tile_size: u32,
    bounds: Option<[f64; 4]>,
}

impl<F: Fn(f64, f64) -> f32 + Send + Sync> FnSource<F> {
    pub fn new(f: F, min_zoom: u8, max_zoom: u8, tile_size: u32) -> Self {
        Self {
            f,
            min_zoom,
            max_zoom,
            tile_size,
            bounds: None,
        }
    }

    /// Restricts coverage to tiles intersecting `[min_lon, min_lat, max_lon, max_lat]`.
    pub fn with_bounds(mut self, bounds: [f64; 4]) -> Self {
        self.bounds = Some(bounds);
        self
    }

    /// Renders a tile regardless of zoom range or bounds.
    pub fn render(&self, id: TileId) -> ElevationTile {
        let s = self.tile_size;
        let scale = (1u64 << id.z) as f64 * s as f64;
        let mut data = Vec::with_capacity((s * s) as usize);
        for row in 0..s {
            let lat = mercator_to_lat((id.y as f64 * s as f64 + row as f64 + 0.5) / scale);
            for col in 0..s {
                let lon = mercator_to_lon((id.x as f64 * s as f64 + col as f64 + 0.5) / scale);
                data.push((self.f)(lon, lat));
            }
        }
        ElevationTile { size: s, data }
    }

    fn covers(&self, id: TileId) -> bool {
        let Some([w, s, e, n]) = self.bounds else {
            return true;
        };
        let k = (1u64 << id.z) as f64;
        let (tw, te) = (
            mercator_to_lon(id.x as f64 / k),
            mercator_to_lon((id.x + 1) as f64 / k),
        );
        let (tn, ts) = (
            mercator_to_lat(id.y as f64 / k),
            mercator_to_lat((id.y + 1) as f64 / k),
        );
        tw < e && te > w && ts < n && tn > s
    }
}

impl<F: Fn(f64, f64) -> f32 + Send + Sync> TileSource for FnSource<F> {
    fn min_zoom(&self) -> u8 {
        self.min_zoom
    }

    fn max_zoom(&self) -> u8 {
        self.max_zoom
    }

    fn tile_size(&self) -> u32 {
        self.tile_size
    }

    fn fetch(&self, id: TileId) -> Result<Option<ElevationTile>, TerrainError> {
        Ok(self.covers(id).then(|| self.render(id)))
    }
}
