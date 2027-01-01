//! Terrain access: tile sources, a shared LRU tile cache, bilinear elevation
//! sampling with distance-based level of detail, and ray casting.
//!
//! Pixel registration: elevation values are taken to sit at pixel centres, so
//! pixel (col, row) of tile (z, x, y) is sampled at Web Mercator
//! `((x*S + col + 0.5) / (S*2^z), (y*S + row + 0.5) / (S*2^z))`.

pub mod maxmip;
pub mod source;
pub mod synthetic;
pub mod tile;
pub mod track;

pub use maxmip::{MaxPyramid, MaxSampler};
pub use source::{FnSource, PmtilesSource, Stitched256, TileSource};
pub use tile::{ElevationTile, Encoding, TileId};
pub use track::{Track, TrackNodes};

use geo_util::LocalSphere;
use lru::LruCache;
use std::collections::HashSet;
use std::num::NonZeroUsize;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use tile::{mercator_x, mercator_y, pixel_size};

#[derive(Debug, thiserror::Error)]
pub enum TerrainError {
    #[error("pmtiles: {0}")]
    Pmtiles(#[from] pmtiles_sync::Error),
    #[error("tile decode: {0}")]
    Decode(String),
    #[error("{0}")]
    Config(String),
}

/// Chooses the sampling zoom from the distance to the viewer: the coarsest
/// zoom whose pixels still subtend no more than `angle` radians.
#[derive(Debug, Clone, Copy)]
pub struct LodPolicy {
    pub angle: f64,
    pub max_zoom: u8,
}

impl Default for LodPolicy {
    fn default() -> Self {
        Self {
            angle: 0.002,
            max_zoom: 17,
        }
    }
}

type CachedTile = Option<Arc<ElevationTile>>;

/// Elevation model backed by prioritised tile sources and a shared tile cache.
pub struct Terrain {
    sources: Vec<Box<dyn TileSource>>,
    tile_size: u32,
    min_zoom: u8,
    max_zoom: u8,
    pub lod: LodPolicy,
    cache: Mutex<LruCache<TileId, CachedTile>>,
    /// Max-height pyramids of tiles (see [`maxmip`]), built on first use and kept for
    /// [`PYRAMIDS_PER_TILE`] times as many tiles as `cache`.
    pyramids: Mutex<LruCache<TileId, Option<Arc<MaxPyramid>>>>,
    fetch_errors: AtomicUsize,
    /// Tiles whose last load failed, so that "absent" may be wrong.
    failed: Mutex<HashSet<TileId>>,
    loads: AtomicUsize,
}

/// Max-height pyramids cached per decoded tile the cache holds: a panorama's march bounds
/// many more tiles than it samples, and 8 pyramids take a sixth of a tile's memory.
const PYRAMIDS_PER_TILE: NonZeroUsize = NonZeroUsize::new(8).unwrap();

impl Terrain {
    /// `sources` are tried in order; put high-resolution regional archives
    /// before the planet archive. `cache_bytes` bounds decoded tile memory.
    pub fn new(
        sources: Vec<Box<dyn TileSource>>,
        cache_bytes: usize,
    ) -> Result<Self, TerrainError> {
        let first = sources
            .first()
            .ok_or_else(|| TerrainError::Config("no terrain sources".into()))?;
        let tile_size = first.tile_size();
        if sources.iter().any(|s| s.tile_size() != tile_size) {
            return Err(TerrainError::Config(
                "all sources must share one tile size".into(),
            ));
        }
        if !tile_size.is_power_of_two() {
            return Err(TerrainError::Config(format!(
                "tile size {tile_size} is not a power of two"
            )));
        }
        let min_zoom = sources.iter().map(|s| s.min_zoom()).min().unwrap_or(0);
        let max_zoom = sources.iter().map(|s| s.max_zoom()).max().unwrap_or(0);
        let tile_bytes = (tile_size * tile_size * 4) as usize;
        let capacity = NonZeroUsize::new((cache_bytes / tile_bytes).max(4)).unwrap();
        Ok(Self {
            sources,
            tile_size,
            min_zoom,
            max_zoom,
            lod: LodPolicy {
                max_zoom,
                ..LodPolicy::default()
            },
            cache: Mutex::new(LruCache::new(capacity)),
            pyramids: Mutex::new(LruCache::new(capacity.saturating_mul(PYRAMIDS_PER_TILE))),
            fetch_errors: AtomicUsize::new(0),
            failed: Mutex::default(),
            loads: AtomicUsize::new(0),
        })
    }

    pub fn tile_size(&self) -> u32 {
        self.tile_size
    }

    pub fn max_zoom(&self) -> u8 {
        self.max_zoom
    }

    /// Number of tile fetches that failed (those tiles are treated as absent).
    pub fn fetch_errors(&self) -> usize {
        self.fetch_errors.load(Ordering::Relaxed)
    }

    /// Whether the tile's last load failed: then it counts as absent, but may exist.
    pub fn failed(&self, id: TileId) -> bool {
        self.failed.lock().unwrap().contains(&id)
    }

    /// Returns the tile from the cache, loading it on a miss.
    pub fn tile(&self, id: TileId) -> CachedTile {
        if let Some(t) = self.cache.lock().unwrap().get(&id) {
            return t.clone();
        }
        let loaded = self.load(id).map(Arc::new);
        self.cache.lock().unwrap().put(id, loaded.clone());
        loaded
    }

    /// Drops cached "no tile" results so that tiles a source has since gained
    /// are asked for again (for sources that fill in asynchronously).
    pub fn forget_absent(&self) {
        let mut cache = self.cache.lock().unwrap();
        let absent: Vec<TileId> = cache
            .iter()
            .filter(|(_, t)| t.is_none())
            .map(|(id, _)| *id)
            .collect();
        for id in absent {
            cache.pop(&id);
        }
        drop(cache);
        let mut pyramids = self.pyramids.lock().unwrap();
        let absent: Vec<TileId> = pyramids
            .iter()
            .filter(|(_, p)| p.is_none())
            .map(|(id, _)| *id)
            .collect();
        for id in absent {
            pyramids.pop(&id);
        }
    }

    /// The tile's max-height pyramid (see [`maxmip`]), building it on a miss.
    pub fn max_pyramid(&self, id: TileId) -> Option<Arc<MaxPyramid>> {
        if let Some(p) = self.pyramids.lock().unwrap().get(&id) {
            return p.clone();
        }
        let p = self.tile(id).map(|t| Arc::new(MaxPyramid::new(&t)));
        self.pyramids.lock().unwrap().put(id, p.clone());
        p
    }

    /// A per-thread handle for rectangle-maximum queries.
    pub fn max_sampler(&self) -> MaxSampler<'_> {
        MaxSampler::new(self)
    }

    /// Number of tile loads (cache misses) so far.
    pub fn tile_loads(&self) -> usize {
        self.loads.load(Ordering::Relaxed)
    }

    fn load(&self, id: TileId) -> Option<ElevationTile> {
        self.loads.fetch_add(1, Ordering::Relaxed);
        let mut failed = false;
        let mut found = None;
        for s in self
            .sources
            .iter()
            .filter(|s| (s.min_zoom()..=s.max_zoom()).contains(&id.z))
        {
            match s.fetch(id) {
                Ok(Some(t)) => {
                    found = Some(t);
                    break;
                }
                Ok(None) => {}
                Err(_) => {
                    self.fetch_errors.fetch_add(1, Ordering::Relaxed);
                    failed = true;
                }
            }
        }
        let mut all = self.failed.lock().unwrap();
        if failed && found.is_none() {
            all.insert(id);
        } else {
            all.remove(&id);
        }
        found
    }

    pub fn sampler(&self) -> Sampler<'_> {
        Sampler {
            terrain: self,
            recent: Vec::with_capacity(RECENT_TILES),
            next_slot: 0,
            last_slot: 0,
            missed: false,
        }
    }

    /// Elevation at the finest available zoom.
    pub fn elevation(&self, lon: f64, lat: f64) -> Option<f64> {
        self.sampler().elevation(lon, lat)
    }

    /// Sampling zoom for terrain at ground distance `d` from the viewer.
    pub fn zoom_for_distance(&self, lat: f64, d: f64) -> u8 {
        // Smallest z with pixel_size(z) <= target.
        let max = self.lod.max_zoom.min(self.max_zoom);
        let target = d.max(1.0) * self.lod.angle;
        let z = tile::ceil_log2(pixel_size(lat, 0, self.tile_size) / target);
        z.clamp(self.min_zoom as i32, max as i32) as u8
    }
}

const RECENT_TILES: usize = 8;

/// `x.floor() as i64`, without a libm call for the usual non-negative `x` (truncation is
/// floor there; `floor` is a function call on baseline x86-64).
#[inline]
fn floor_i64(x: f64) -> i64 {
    if x >= 0.0 {
        x as i64
    } else {
        x.floor() as i64
    }
}

/// Per-thread sampling handle that keeps a few recently used tiles to avoid
/// locking the shared cache on every sample.
pub struct Sampler<'a> {
    terrain: &'a Terrain,
    recent: Vec<(TileId, CachedTile)>,
    next_slot: usize,
    last_slot: usize,
    missed: bool,
}

/// Ray-marching parameters.
#[derive(Debug, Clone, Copy)]
pub struct RayCastOptions {
    /// Ground distance at which marching starts (m).
    pub min_dist: f64,
    /// Ground distance at which marching gives up (m).
    pub max_dist: f64,
    /// Step as a fraction of the current distance.
    pub rel_step: f64,
    /// Smallest step (m).
    pub min_step: f64,
    /// Rays climbing above this height cannot hit terrain any more (m).
    pub max_terrain_height: f64,
}

impl Default for RayCastOptions {
    fn default() -> Self {
        Self {
            min_dist: 1.0,
            max_dist: 150_000.0,
            rel_step: 0.002,
            min_step: 2.0,
            max_terrain_height: 8_900.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayHit {
    pub ground_distance: f64,
    pub slant_distance: f64,
    pub lon: f64,
    pub lat: f64,
    /// Terrain height at the hit (m).
    pub height: f64,
}

impl<'a> Sampler<'a> {
    pub fn terrain(&self) -> &'a Terrain {
        self.terrain
    }

    /// Whether a tile that was needed failed to load (see [`Terrain::failed`]).
    pub fn missed(&self) -> bool {
        self.missed
    }

    /// Slot in `recent` holding tile `id`, loading it on a miss; `None` if absent.
    #[inline]
    fn tile_slot(&mut self, id: TileId) -> Option<usize> {
        let i = match self.recent.get(self.last_slot) {
            Some((k, _)) if *k == id => self.last_slot,
            _ => match self.recent.iter().position(|(k, _)| *k == id) {
                Some(i) => i,
                None => self.insert(id),
            },
        };
        self.last_slot = i;
        self.recent[i].1.is_some().then_some(i)
    }

    #[cold]
    fn insert(&mut self, id: TileId) -> usize {
        let t = self.terrain.tile(id);
        self.missed |= t.is_none() && self.terrain.failed(id);
        if self.recent.len() < RECENT_TILES {
            self.recent.push((id, t));
            self.recent.len() - 1
        } else {
            let i = self.next_slot;
            self.recent[i] = (id, t);
            self.next_slot = (i + 1) % RECENT_TILES;
            i
        }
    }

    /// Pixel (`i`, `j`) (non-negative) of the zoom-`z` world.
    fn pixel(&mut self, z: u8, i: i64, j: i64) -> Option<f32> {
        // The tile size is a power of two (checked in `Terrain::new`): shifts and masks
        // instead of 64-bit division, which is slow in wasm.
        let (sh, m) = (self.terrain.tile_size.trailing_zeros(), self.terrain.tile_size as i64 - 1);
        let slot = self.tile_slot(TileId::new(z, (i >> sh) as u32, (j >> sh) as u32))?;
        let tile = self.recent[slot].1.as_deref()?;
        Some(tile.get((i & m) as u32, (j & m) as u32))
    }

    /// Bilinear elevation at zoom-0 Web Mercator (`mx`, `my`) from zoom `z`
    /// exactly; `None` if any needed tile is absent.
    #[inline]
    fn sample_zoom(&mut self, mx: f64, my: f64, z: u8) -> Option<f64> {
        let (sh, m) = (self.terrain.tile_size.trailing_zeros(), self.terrain.tile_size as i64 - 1);
        let world = 1i64 << (sh + z as u32);
        let gx = mx * world as f64 - 0.5;
        let gy = my * world as f64 - 0.5;
        let (i0, j0) = (floor_i64(gx), floor_i64(gy));
        let (tx, ty) = (gx - i0 as f64, gy - j0 as f64);
        let (ia, ib) = (i0 & (world - 1), (i0 + 1) & (world - 1));
        let (ja, jb) = (j0.clamp(0, world - 1), (j0 + 1).clamp(0, world - 1));
        let v = if ia >> sh == ib >> sh && ja >> sh == jb >> sh && ib > ia {
            // Fast path: all four pixels in one tile.
            let slot = self.tile_slot(TileId::new(z, (ia >> sh) as u32, (ja >> sh) as u32))?;
            let t = self.recent[slot].1.as_deref()?;
            let (ca, cb, ra, rb) = (
                (ia & m) as u32,
                (ib & m) as u32,
                (ja & m) as u32,
                (jb & m) as u32,
            );
            [t.get(ca, ra), t.get(cb, ra), t.get(ca, rb), t.get(cb, rb)]
        } else {
            [
                self.pixel(z, ia, ja)?,
                self.pixel(z, ib, ja)?,
                self.pixel(z, ia, jb)?,
                self.pixel(z, ib, jb)?,
            ]
        };
        let [a, b, c, d] = v.map(f64::from);
        let top = a * (1.0 - tx) + b * tx;
        let bot = c * (1.0 - tx) + d * tx;
        Some(top * (1.0 - ty) + bot * ty)
    }

    /// Elevation at zoom-0 Web Mercator coordinates, sampled at zoom `z` and
    /// falling back to coarser zooms where the sources have no data.
    #[inline]
    pub fn elevation_mercator(&mut self, mx: f64, my: f64, z: u8) -> Option<f64> {
        let t = self.terrain;
        (t.min_zoom..=z.min(t.max_zoom))
            .rev()
            .find_map(|z| self.sample_zoom(mx, my, z))
    }

    /// Elevation sampled at zoom `z`, falling back to coarser zooms where the
    /// sources have no data.
    pub fn elevation_at_zoom(&mut self, lon: f64, lat: f64, z: u8) -> Option<f64> {
        self.elevation_mercator(mercator_x(lon), mercator_y(lat), z)
    }

    pub fn elevation(&mut self, lon: f64, lat: f64) -> Option<f64> {
        self.elevation_at_zoom(lon, lat, self.terrain.max_zoom)
    }

    /// Elevation at ground distance `d` along `azimuth` from the sphere's
    /// origin, with level of detail chosen by distance. For many samples along
    /// one azimuth, use a [`Track`].
    pub fn elevation_along(
        &mut self,
        sphere: &LocalSphere,
        azimuth: f64,
        d: f64,
    ) -> Option<(f64, f64, f64)> {
        let (lon, lat) = sphere.destination(azimuth, d);
        let z = self.terrain.zoom_for_distance(sphere.origin.lat, d);
        self.elevation_at_zoom(lon, lat, z).map(|h| (lon, lat, h))
    }

    /// Marches a ray leaving the sphere origin at (`azimuth`, `el`) and
    /// returns its first intersection with the terrain.
    pub fn ray_cast(
        &mut self,
        sphere: &LocalSphere,
        azimuth: f64,
        el: f64,
        opts: &RayCastOptions,
    ) -> Option<RayHit> {
        let track = Track::new(self.terrain, sphere, azimuth);
        let re = sphere.effective_radius(azimuth);
        // Signed clearance of the ray above the terrain at ground distance d
        // (inner `None`: no data); outer `None` once the ray can no longer
        // reach the ground.
        let mut clearance = |d: f64| -> Option<Option<f64>> {
            let ray_h = sphere.ray_height(azimuth, el, d)?;
            if ray_h > opts.max_terrain_height && d > -el * re {
                return None;
            }
            Some(track.elevation(self, d).map(|h| ray_h - h))
        };
        let mut d_prev = opts.min_dist;
        if clearance(d_prev)?.is_some_and(|c| c <= 0.0) {
            return self.hit(&track, sphere, azimuth, el, d_prev);
        }
        while d_prev < opts.max_dist {
            let d = (d_prev + opts.min_step.max(d_prev * opts.rel_step)).min(opts.max_dist);
            if clearance(d)?.is_some_and(|c| c <= 0.0) {
                let (mut lo, mut hi) = (d_prev, d);
                while hi - lo > 1e-4 + 1e-7 * hi {
                    let mid = 0.5 * (lo + hi);
                    match clearance(mid) {
                        Some(Some(c)) if c > 0.0 => lo = mid,
                        _ => hi = mid,
                    }
                }
                return self.hit(&track, sphere, azimuth, el, hi);
            }
            d_prev = d;
        }
        None
    }

    fn hit(
        &mut self,
        track: &Track,
        sphere: &LocalSphere,
        azimuth: f64,
        el: f64,
        d: f64,
    ) -> Option<RayHit> {
        let (lon, lat) = track.lon_lat(d);
        Some(RayHit {
            ground_distance: d,
            slant_distance: sphere
                .ray_slant_distance(azimuth, el, d)
                .unwrap_or(f64::INFINITY),
            lon,
            lat,
            height: track.elevation(self, d)?,
        })
    }
}

#[cfg(test)]
mod tests;
