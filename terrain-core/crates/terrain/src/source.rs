//! Elevation tile sources: PMTiles archives and analytic synthetic terrain.

use crate::tile::{
    decode_dem_image, mercator_to_lat, mercator_to_lon, ElevationTile, Encoding, TileId,
};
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
    encoding: Encoding,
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
            TileType::Webp | TileType::Png => Ok(Self {
                reader,
                tile_size,
                encoding: Encoding::default(),
            }),
            t => Err(TerrainError::Decode(format!(
                "unsupported DEM tile type {t:?}"
            ))),
        }
    }

    /// Sets the RGB height encoding (default Terrarium).
    pub fn with_encoding(mut self, encoding: Encoding) -> Self {
        self.encoding = encoding;
        self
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
        decode_sized(&bytes, self.encoding, id, self.tile_size).map(Some)
    }
}

/// Decodes the elevation tile `id`, which must have `size` pixels on each side.
pub fn decode_sized(
    bytes: &[u8],
    encoding: Encoding,
    id: TileId,
    size: u32,
) -> Result<ElevationTile, TerrainError> {
    let tile = decode_dem_image(bytes, encoding)?;
    if tile.size != size {
        return Err(TerrainError::Decode(format!(
            "tile {id:?} is {}px, expected {size}px",
            tile.size
        )));
    }
    Ok(tile)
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

/// Presents a 256 px source as 512 px tiles one zoom level up: the tile
/// `(z, x, y)` is stitched from the four children `(z+1, 2x+i, 2y+j)`. The
/// pixel grid is unchanged. A tile with any missing child is absent.
pub struct Stitched256<S> {
    pub(crate) inner: S,
}

impl<S: TileSource> Stitched256<S> {
    pub fn new(inner: S) -> Result<Self, TerrainError> {
        if inner.tile_size() != 256 {
            return Err(TerrainError::Config(format!(
                "Stitched256 needs a 256 px source, got {} px",
                inner.tile_size()
            )));
        }
        if inner.max_zoom() == 0 {
            return Err(TerrainError::Config(
                "a 256 px source needs zoom 1 or finer to be stitched".into(),
            ));
        }
        Ok(Self { inner })
    }
}

impl<S: TileSource> TileSource for Stitched256<S> {
    fn min_zoom(&self) -> u8 {
        self.inner.min_zoom().max(1) - 1
    }

    fn max_zoom(&self) -> u8 {
        self.inner.max_zoom() - 1
    }

    fn tile_size(&self) -> u32 {
        512
    }

    fn fetch(&self, id: TileId) -> Result<Option<ElevationTile>, TerrainError> {
        // Ask for all four children even after a miss, so that a source which
        // records requests sees every tile it is lacking.
        let mut children = Vec::with_capacity(4);
        let mut first_err = None;
        for (dy, dx) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
            match self
                .inner
                .fetch(TileId::new(id.z + 1, 2 * id.x + dx, 2 * id.y + dy))
            {
                Ok(t) => children.push(t),
                Err(e) => {
                    first_err.get_or_insert(e);
                    children.push(None);
                }
            }
        }
        if let Some(e) = first_err {
            return Err(e);
        }
        let mut data = vec![0f32; 512 * 512];
        for (k, child) in children.into_iter().enumerate() {
            let Some(t) = child else { return Ok(None) };
            if t.size != 256 {
                return Err(TerrainError::Decode(format!(
                    "child tile is {}px, expected 256px",
                    t.size
                )));
            }
            let (x0, y0) = ((k % 2) * 256, (k / 2) * 256);
            for row in 0..256 {
                let dst = (y0 + row) * 512 + x0;
                data[dst..dst + 256].copy_from_slice(&t.data[row * 256..(row + 1) * 256]);
            }
        }
        Ok(Some(ElevationTile { size: 512, data }))
    }
}
