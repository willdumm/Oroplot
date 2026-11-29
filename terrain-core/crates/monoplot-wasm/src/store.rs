//! A bounded in-memory tile store exposed as a synchronous [`TileSource`].
//!
//! The engine is synchronous but tiles arrive asynchronously, so a lookup that
//! misses records the tile in a "wanted" set and reports the tile as absent.
//! The host fetches the wanted tiles, adds them and reruns the operation.
//!
//! A tile is decoded when it is added, so that decoding overlaps the host's
//! wait for the other tiles of the round instead of running after it. The
//! decoded tile is handed to the first lookup; later lookups (after the
//! terrain's decoded-tile cache has dropped it) decode the stored bytes again.
//! A host that decodes tiles off the engine's thread adds the elevations with
//! the bytes ([`TileStore::add_decoded`]), which spares the decode on arrival.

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
    /// Tiles decoded on arrival and not yet looked up, oldest first.
    decoded: VecDeque<(TileId, ElevationTile)>,
}

/// Most tiles kept decoded ahead of their first lookup (1 MiB each at 512 px).
/// A round fetches at most a few hundred tiles, and its rerun looks them up.
const DECODED_AHEAD: usize = 256;

pub struct TileStore {
    capacity: usize,
    encoding: Encoding,
    inner: Mutex<Inner>,
}

impl TileStore {
    pub fn new(capacity: usize, encoding: Encoding) -> Self {
        Self {
            capacity: capacity.max(1),
            encoding,
            inner: Mutex::new(Inner::default()),
        }
    }

    /// Adds an encoded WebP tile; empty `bytes` records that the tile does not exist.
    pub fn add(&self, id: TileId, bytes: &[u8]) {
        // A tile that fails to decode is kept encoded; its lookup reports the error.
        let decoded = (!bytes.is_empty())
            .then(|| decode_dem_image(bytes, self.encoding).ok())
            .flatten();
        self.insert(id, bytes, decoded);
    }

    /// Adds an encoded tile with its elevations, decoded elsewhere (the rows of a square
    /// tile). The bytes are kept for lookups after the decoded tile is dropped.
    pub fn add_decoded(&self, id: TileId, bytes: &[u8], elevations: Vec<f32>) {
        let size = (elevations.len() as f64).sqrt() as u32;
        let decoded = (size > 0 && (size * size) as usize == elevations.len()).then_some(ElevationTile {
            size,
            data: elevations,
        });
        self.insert(id, bytes, decoded);
    }

    fn insert(&self, id: TileId, bytes: &[u8], decoded: Option<ElevationTile>) {
        let mut s = self.inner.lock().unwrap();
        s.wanted.remove(&id);
        s.decoded.retain(|(d, _)| *d != id);
        if let Some(tile) = decoded {
            s.decoded.push_back((id, tile));
            if s.decoded.len() > DECODED_AHEAD {
                s.decoded.pop_front();
            }
        }
        let value = (!bytes.is_empty()).then(|| Arc::new(bytes.to_vec()));
        if s.tiles.insert(id, value).is_none() {
            s.order.push_back(id);
        }
        while s.tiles.len() > self.capacity {
            match s.order.pop_front() {
                Some(old) => {
                    s.tiles.remove(&old);
                    s.decoded.retain(|(d, _)| *d != old);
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
    /// Must match the store's encoding.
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
        let (bytes, decoded) = {
            let mut s = self.store.inner.lock().unwrap();
            let Some(b) = s.tiles.get(&id).cloned() else {
                s.wanted.insert(id);
                return Ok(None);
            };
            let decoded = s
                .decoded
                .iter()
                .position(|(d, _)| *d == id)
                .and_then(|i| s.decoded.remove(i))
                .map(|(_, t)| t);
            (b, decoded)
        };
        let Some(bytes) = bytes else {
            return Ok(None);
        };
        let tile = match decoded {
            Some(t) => t,
            None => decode_dem_image(&bytes, self.encoding)?,
        };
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
        let store = Arc::new(TileStore::new(10, Encoding::Terrarium));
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
        let store = TileStore::new(3, Encoding::Terrarium);
        for x in 0..5 {
            store.add(TileId::new(5, x, 0), &[]);
        }
        assert_eq!(store.len(), 3);
        let inner = store.inner.lock().unwrap();
        assert!(!inner.tiles.contains_key(&TileId::new(5, 0, 0)));
        assert!(inner.tiles.contains_key(&TileId::new(5, 4, 0)));
    }

    #[test]
    fn tile_decoded_on_add_is_handed_to_the_first_lookup() {
        let store = Arc::new(TileStore::new(10, Encoding::Terrarium));
        let src = StoreSource {
            store: store.clone(),
            min_zoom: 0,
            max_zoom: 12,
            encoding: Encoding::Terrarium,
            tile_size: 512,
        };
        let tile = ElevationTile {
            size: 512,
            data: (0..512 * 512).map(|i| (i % 4000) as f32 - 100.0).collect(),
        };
        let bytes = terrain::tile::encode_dem_png(&tile, Encoding::Terrarium).unwrap();
        let id = TileId::new(4, 1, 2);
        store.add(id, &bytes);
        assert_eq!(store.inner.lock().unwrap().decoded.len(), 1);
        let first = src.fetch(id).unwrap().unwrap();
        assert!(store.inner.lock().unwrap().decoded.is_empty());
        // A later lookup decodes the stored bytes to the same tile.
        let again = src.fetch(id).unwrap().unwrap();
        assert_eq!(first.data, tile.data);
        assert_eq!(again.data, tile.data);
    }

    #[test]
    fn tile_added_decoded_is_handed_to_the_first_lookup() {
        let store = Arc::new(TileStore::new(10, Encoding::Terrarium));
        let src = StoreSource {
            store: store.clone(),
            min_zoom: 0,
            max_zoom: 12,
            encoding: Encoding::Terrarium,
            tile_size: 512,
        };
        let tile = ElevationTile {
            size: 512,
            data: (0..512 * 512).map(|i| (i % 4000) as f32 - 100.0).collect(),
        };
        let bytes = terrain::tile::encode_dem_png(&tile, Encoding::Terrarium).unwrap();
        let id = TileId::new(4, 1, 2);
        store.add_decoded(id, &bytes, tile.data.clone());
        assert_eq!(store.inner.lock().unwrap().decoded.len(), 1);
        assert_eq!(src.fetch(id).unwrap().unwrap().data, tile.data);
        // A later lookup decodes the stored bytes.
        assert_eq!(src.fetch(id).unwrap().unwrap().data, tile.data);
    }

    #[test]
    fn bad_bytes_are_a_decode_error() {
        let store = Arc::new(TileStore::new(3, Encoding::Terrarium));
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
