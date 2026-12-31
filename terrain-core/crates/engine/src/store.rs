//! A bounded in-memory tile store exposed as a synchronous [`TileSource`].
//!
//! The engine is synchronous but tiles arrive asynchronously, so a lookup that
//! misses records the tile in a "wanted" set and reports the tile as absent.
//! The host fetches the wanted tiles, adds them and reruns the operation.
//!
//! The stores of several sources can share one [`TilePool`], whose byte budget
//! then bounds them together and evicts the least recently used tile of any of
//! them, so that a source needing many tiles is not starved by an even split.
//!
//! A tile is decoded when it is added, so that decoding overlaps the host's
//! wait for the other tiles of the round instead of running after it. The
//! decoded tile is handed to the first lookup; later lookups (after the
//! terrain's decoded-tile cache has dropped it) decode the stored bytes again.
//! A host that decodes tiles off the engine's thread adds the elevations with
//! the bytes ([`TileStore::add_decoded`]), which spares the decode on arrival.

use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::sync::{Arc, Mutex};
use terrain::tile::decode_dem_image;
use terrain::{ElevationTile, Encoding, TerrainError, TileId, TileSource};

/// A tile of one store of the pool.
type Key = (u32, TileId);

struct Entry {
    /// Encoded tile bytes; `None` records a tile known to be absent.
    bytes: Option<Arc<Vec<u8>>>,
    /// Time of the last use, the key of the entry in `Inner::lru`.
    used: u64,
}

#[derive(Default)]
struct Inner {
    tiles: HashMap<Key, Entry>,
    /// Tiles by time of last use (addition or lookup), for eviction.
    lru: BTreeMap<u64, Key>,
    clock: u64,
    /// Bytes charged for the held tiles.
    bytes: usize,
    /// Tiles held, per store.
    held: HashMap<u32, usize>,
    wanted: HashSet<Key>,
    /// Tiles decoded on arrival and not yet looked up, oldest first.
    decoded: VecDeque<(Key, ElevationTile)>,
    next_store: u32,
}

/// Most tiles kept decoded ahead of their first lookup (1 MiB each at 512 px).
/// A round fetches at most a few hundred tiles, and its rerun looks them up.
const DECODED_AHEAD: usize = 256;
/// Bytes charged per held tile on top of its encoded bytes (so absent tiles count too).
const ENTRY_BYTES: usize = 64;

impl Inner {
    fn touch(&mut self, key: Key) {
        self.clock += 1;
        let now = self.clock;
        if let Some(e) = self.tiles.get_mut(&key) {
            self.lru.remove(&e.used);
            e.used = now;
            self.lru.insert(now, key);
        }
    }

    fn remove(&mut self, key: Key) {
        if let Some(e) = self.tiles.remove(&key) {
            self.lru.remove(&e.used);
            self.bytes -= cost(&e.bytes);
            if let Some(n) = self.held.get_mut(&key.0) {
                *n -= 1;
            }
            self.decoded.retain(|(d, _)| *d != key);
        }
    }
}

fn cost(bytes: &Option<Arc<Vec<u8>>>) -> usize {
    ENTRY_BYTES + bytes.as_ref().map_or(0, |b| b.len())
}

/// The shared storage and byte budget of one or more [`TileStore`]s.
pub struct TilePool {
    budget: usize,
    inner: Mutex<Inner>,
}

impl TilePool {
    /// A pool holding at most `budget` bytes of tiles (at least the last added tile).
    pub fn new(budget: usize) -> Arc<Self> {
        Arc::new(Self {
            budget,
            inner: Mutex::new(Inner::default()),
        })
    }

    /// Bytes charged for the held tiles of all stores.
    pub fn bytes(&self) -> usize {
        self.inner.lock().unwrap().bytes
    }
}

/// The tiles of one source, held in a (possibly shared) [`TilePool`].
pub struct TileStore {
    pool: Arc<TilePool>,
    id: u32,
    encoding: Encoding,
}

impl TileStore {
    /// A store with a pool of its own of `budget` bytes.
    pub fn new(budget: usize, encoding: Encoding) -> Self {
        Self::in_pool(&TilePool::new(budget), encoding)
    }

    /// A store sharing `pool` (and its budget) with the pool's other stores.
    pub fn in_pool(pool: &Arc<TilePool>, encoding: Encoding) -> Self {
        let mut s = pool.inner.lock().unwrap();
        let id = s.next_store;
        s.next_store += 1;
        drop(s);
        Self {
            pool: pool.clone(),
            id,
            encoding,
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
        let key = (self.id, id);
        let mut s = self.pool.inner.lock().unwrap();
        s.wanted.remove(&key);
        s.remove(key);
        if let Some(tile) = decoded {
            s.decoded.push_back((key, tile));
            if s.decoded.len() > DECODED_AHEAD {
                s.decoded.pop_front();
            }
        }
        let value = (!bytes.is_empty()).then(|| Arc::new(bytes.to_vec()));
        s.bytes += cost(&value);
        *s.held.entry(self.id).or_insert(0) += 1;
        s.clock += 1;
        let used = s.clock;
        s.tiles.insert(key, Entry { bytes: value, used });
        s.lru.insert(used, key);
        // The new tile is the most recent, so it outlives the others.
        while s.bytes > self.pool.budget && s.tiles.len() > 1 {
            let Some((_, &old)) = s.lru.first_key_value() else { break };
            s.remove(old);
        }
    }

    pub fn len(&self) -> usize {
        let s = self.pool.inner.lock().unwrap();
        s.held.get(&self.id).copied().unwrap_or(0)
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Tiles requested since the last call (and not yet added).
    pub fn take_wanted(&self) -> Vec<TileId> {
        let mut s = self.pool.inner.lock().unwrap();
        let mut v = Vec::new();
        s.wanted.retain(|&(store, t)| {
            let mine = store == self.id;
            if mine {
                v.push(t);
            }
            !mine
        });
        v.sort_by_key(|t| (t.z, t.x, t.y));
        v
    }

    pub fn wanted_count(&self) -> usize {
        let s = self.pool.inner.lock().unwrap();
        s.wanted.iter().filter(|k| k.0 == self.id).count()
    }

    pub fn clear_wanted(&self) {
        self.pool.inner.lock().unwrap().wanted.retain(|k| k.0 != self.id);
    }
}

impl Drop for TileStore {
    /// Frees the store's tiles in the pool.
    fn drop(&mut self) {
        let mut s = self.pool.inner.lock().unwrap();
        let mine: Vec<Key> = s.tiles.keys().filter(|k| k.0 == self.id).copied().collect();
        for k in mine {
            s.remove(k);
        }
        s.held.remove(&self.id);
        s.wanted.retain(|k| k.0 != self.id);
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
            let key = (self.store.id, id);
            let mut s = self.store.pool.inner.lock().unwrap();
            let Some(b) = s.tiles.get(&key).map(|e| e.bytes.clone()) else {
                s.wanted.insert(key);
                return Ok(None);
            };
            s.touch(key);
            let decoded = s
                .decoded
                .iter()
                .position(|(d, _)| *d == key)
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
        let store = Arc::new(TileStore::new(16 << 20, Encoding::Terrarium));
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

    fn source(store: &Arc<TileStore>) -> StoreSource {
        StoreSource {
            store: store.clone(),
            min_zoom: 0,
            max_zoom: 12,
            encoding: Encoding::Terrarium,
            tile_size: 512,
        }
    }

    fn holds(store: &TileStore, id: TileId) -> bool {
        store.pool.inner.lock().unwrap().tiles.contains_key(&(store.id, id))
    }

    #[test]
    fn evicts_least_recently_used_beyond_budget() {
        let store = Arc::new(TileStore::new(3 * ENTRY_BYTES, Encoding::Terrarium));
        let src = source(&store);
        for x in 0..3 {
            store.add(TileId::new(5, x, 0), &[]);
        }
        // A lookup of the oldest tile makes it the most recent.
        src.fetch(TileId::new(5, 0, 0)).unwrap();
        store.add(TileId::new(5, 3, 0), &[]);
        assert_eq!(store.len(), 3);
        assert!(holds(&store, TileId::new(5, 0, 0)));
        assert!(!holds(&store, TileId::new(5, 1, 0)));
        assert!(holds(&store, TileId::new(5, 3, 0)));
        assert_eq!(store.pool.bytes(), 3 * ENTRY_BYTES);
    }

    #[test]
    fn stores_share_the_pool_budget() {
        let pool = TilePool::new(4 * ENTRY_BYTES);
        let a = Arc::new(TileStore::in_pool(&pool, Encoding::Terrarium));
        let b = Arc::new(TileStore::in_pool(&pool, Encoding::Terrarium));
        let id = TileId::new(5, 0, 0);
        b.add(id, &[]);
        for x in 0..3 {
            a.add(TileId::new(5, x, 0), &[]);
        }
        assert!(holds(&b, id) && holds(&a, id));
        // The fifth tile evicts the oldest of either store.
        a.add(TileId::new(5, 3, 0), &[]);
        assert_eq!((a.len(), b.len()), (4, 0));
        // Wanted sets are per store.
        assert!(source(&b).fetch(id).unwrap().is_none());
        assert_eq!((a.wanted_count(), b.wanted_count()), (0, 1));
        assert_eq!(b.take_wanted(), vec![id]);
        // A dropped store frees its tiles.
        drop(a);
        assert_eq!(pool.bytes(), 0);
    }

    #[test]
    fn tile_decoded_on_add_is_handed_to_the_first_lookup() {
        let store = Arc::new(TileStore::new(16 << 20, Encoding::Terrarium));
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
        assert_eq!(store.pool.inner.lock().unwrap().decoded.len(), 1);
        let first = src.fetch(id).unwrap().unwrap();
        assert!(store.pool.inner.lock().unwrap().decoded.is_empty());
        // A later lookup decodes the stored bytes to the same tile.
        let again = src.fetch(id).unwrap().unwrap();
        assert_eq!(first.data, tile.data);
        assert_eq!(again.data, tile.data);
    }

    #[test]
    fn tile_added_decoded_is_handed_to_the_first_lookup() {
        let store = Arc::new(TileStore::new(16 << 20, Encoding::Terrarium));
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
        assert_eq!(store.pool.inner.lock().unwrap().decoded.len(), 1);
        assert_eq!(src.fetch(id).unwrap().unwrap().data, tile.data);
        // A later lookup decodes the stored bytes.
        assert_eq!(src.fetch(id).unwrap().unwrap().data, tile.data);
    }

    #[test]
    fn bad_bytes_are_a_decode_error() {
        let store = Arc::new(TileStore::new(16 << 20, Encoding::Terrarium));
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
