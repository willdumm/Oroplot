//! A bounded in-memory tile store exposed as a synchronous [`TileSource`].
//!
//! The engine is synchronous but tiles arrive asynchronously, so a lookup that
//! misses records the tile in a "wanted" set and reports the tile as absent.
//! The host fetches the wanted tiles, adds them and reruns the operation.

use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::{Arc, Mutex};
use terrain::tile::decode_dem_image;
use terrain::{ElevationTile, Encoding, TerrainError, TileId, TileSource};

#[derive(Default)]
struct Inner {
    /// Encoded tile bytes; `None` records a tile known to be absent.
    tiles: HashMap<TileId, Option<Arc<Vec<u8>>>>,
    /// Insertion order, for FIFO eviction.
    order: VecDeque<TileId>,
    wanted: HashSet<TileId>,
}

pub struct TileStore {
    capacity: usize,
    inner: Mutex<Inner>,
}

impl TileStore {
    pub fn new(capacity: usize) -> Self {
        Self {
            capacity: capacity.max(1),
            inner: Mutex::new(Inner::default()),
        }
    }

    /// Adds an encoded WebP tile; empty `bytes` records that the tile does not exist.
    pub fn add(&self, id: TileId, bytes: &[u8]) {
        let mut s = self.inner.lock().unwrap();
        s.wanted.remove(&id);
        let value = (!bytes.is_empty()).then(|| Arc::new(bytes.to_vec()));
        if s.tiles.insert(id, value).is_none() {
            s.order.push_back(id);
        }
        while s.tiles.len() > self.capacity {
            match s.order.pop_front() {
                Some(old) => {
                    s.tiles.remove(&old);
                }
                None => break,
            }
        }
    }

    pub fn len(&self) -> usize {
        self.inner.lock().unwrap().tiles.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Tiles requested since the last call (and not yet added).
    pub fn take_wanted(&self) -> Vec<TileId> {
        let mut s = self.inner.lock().unwrap();
        let mut v: Vec<TileId> = s.wanted.drain().collect();
        v.sort_by_key(|t| (t.z, t.x, t.y));
        v
    }

    pub fn wanted_count(&self) -> usize {
        self.inner.lock().unwrap().wanted.len()
    }

    pub fn clear_wanted(&self) {
        self.inner.lock().unwrap().wanted.clear();
    }
}

/// The [`TileSource`] view of a shared [`TileStore`].
pub struct StoreSource {
    pub store: Arc<TileStore>,
    pub min_zoom: u8,
    pub max_zoom: u8,
    pub encoding: Encoding,
    /// Edge length of the stored tiles (256 or 512).
    pub tile_size: u32,
}

impl TileSource for StoreSource {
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
        let bytes = {
            let mut s = self.store.inner.lock().unwrap();
            match s.tiles.get(&id) {
                Some(b) => b.clone(),
                None => {
                    s.wanted.insert(id);
                    return Ok(None);
                }
            }
        };
        let Some(bytes) = bytes else {
            return Ok(None);
        };
        let tile = decode_dem_image(&bytes, self.encoding)?;
        if tile.size != self.tile_size {
            return Err(TerrainError::Decode(format!(
                "tile {id:?} is {}px, expected {}px",
                tile.size, self.tile_size
            )));
        }
        Ok(Some(tile))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn miss_records_wanted_and_add_clears_it() {
        let store = Arc::new(TileStore::new(10));
        let src = StoreSource {
            store: store.clone(),
            min_zoom: 0,
            max_zoom: 12,
            encoding: Encoding::Terrarium,
            tile_size: 512,
        };
        let id = TileId::new(3, 4, 5);
        assert!(src.fetch(id).unwrap().is_none());
        assert_eq!(store.wanted_count(), 1);
        store.add(id, &[]);
        assert_eq!(store.wanted_count(), 0);
        assert!(src.fetch(id).unwrap().is_none());
        assert_eq!(store.wanted_count(), 0);
        assert!(store.take_wanted().is_empty());
    }

    #[test]
    fn evicts_oldest_beyond_capacity() {
        let store = TileStore::new(3);
        for x in 0..5 {
            store.add(TileId::new(5, x, 0), &[]);
        }
        assert_eq!(store.len(), 3);
        let inner = store.inner.lock().unwrap();
        assert!(!inner.tiles.contains_key(&TileId::new(5, 0, 0)));
        assert!(inner.tiles.contains_key(&TileId::new(5, 4, 0)));
    }

    #[test]
    fn bad_bytes_are_a_decode_error() {
        let store = Arc::new(TileStore::new(3));
        let src = StoreSource {
            store: store.clone(),
            min_zoom: 0,
            max_zoom: 12,
            encoding: Encoding::Terrarium,
            tile_size: 512,
        };
        store.add(TileId::new(1, 0, 0), b"not a webp");
        assert!(src.fetch(TileId::new(1, 0, 0)).is_err());
    }
}
