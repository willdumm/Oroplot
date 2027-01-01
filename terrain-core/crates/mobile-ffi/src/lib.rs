//! The engine for native apps. The same operations and JSON as the web worker, plus a recorded
//! benchmark that gives the same job to a laptop, a simulator and a phone.

mod areas;
mod maps;

pub use areas::{Areas, Fetcher, Reply, Signal};
pub use maps::Maps;
use engine::oriented_photo::{id_text, OrientedPhoto};
use engine::{photo_file, Core, SourceConfig};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::sync::{Arc, RwLock};
use std::time::Instant;
use terrain::TileId;

uniffi::setup_scaffolding!();

#[derive(Debug, thiserror::Error, uniffi::Error)]
#[uniffi(flat_error)]
pub enum EngineError {
    #[error("{0}")]
    Failed(String),
}

fn failed(e: impl std::fmt::Display) -> EngineError {
    EngineError::Failed(e.to_string())
}

#[derive(uniffi::Record)]
pub struct WantedTile {
    pub source: u32,
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

/// Terrain and the operations on it. Safe to share between threads; `run` blocks, so call it off the main one.
#[derive(uniffi::Object)]
pub struct Engine {
    core: RwLock<Core>,
}

#[uniffi::export]
impl Engine {
    #[uniffi::constructor]
    pub fn new() -> Self {
        Self { core: RwLock::new(Core::new()) }
    }

    /// Replaces the elevation sources, from JSON as in `web/PROTOCOL.md`.
    pub fn set_sources(&self, json: String) -> Result<(), EngineError> {
        let cfgs: Vec<SourceConfig> = serde_json::from_str(&json).map_err(failed)?;
        self.core.write().unwrap().set_sources(cfgs).map_err(failed)
    }

    /// Adds an encoded tile; empty `bytes` records that it does not exist.
    pub fn add_tile(&self, source: u32, z: u8, x: u32, y: u32, bytes: Vec<u8>) {
        self.core.read().unwrap().add_tile(source as usize, TileId::new(z, x, y), &bytes);
    }

    /// Tiles the last run lacked. Add them and run again until there are none.
    pub fn take_wanted(&self) -> Vec<WantedTile> {
        let wanted = self.core.read().unwrap().take_wanted();
        wanted.iter().map(|(s, t)| WantedTile { source: *s as u32, z: t.z, x: t.x, y: t.y }).collect()
    }

    pub fn run(&self, op: String, args_json: String) -> Result<String, EngineError> {
        let args = serde_json::from_str(&args_json).map_err(failed)?;
        Ok(self.core.read().unwrap().run(&op, &args).map_err(failed)?.to_string())
    }
}

impl Default for Engine {
    fn default() -> Self {
        Self::new()
    }
}

/// Calculations that need no terrain (`web/PROTOCOL.md`), from and to JSON.
#[uniffi::export]
pub fn calc(op: String, args_json: String) -> Result<String, EngineError> {
    let args = serde_json::from_str(&args_json).map_err(failed)?;
    Ok(engine::calc(&op, &args).map_err(failed)?.to_string())
}

/// Zips an oriented photo's `folder` into the file `to`, for sharing.
#[uniffi::export]
pub fn pack_photo(folder: String, to: String) -> Result<(), EngineError> {
    photo_file::pack(folder.as_ref(), to.as_ref()).map_err(failed)
}

/// Unpacks a shared oriented photo into the new `folder`; returns its JSON.
#[uniffi::export]
pub fn unpack_photo(file: String, folder: String) -> Result<String, EngineError> {
    Ok(photo_file::unpack(file.as_ref(), folder.as_ref()).map_err(failed)?.to_json())
}

/// Writes the JSON of an oriented photo into its `folder`, in one step.
#[uniffi::export]
pub fn save_photo(folder: String, json: String) -> Result<(), EngineError> {
    photo_file::save(folder.as_ref(), &OrientedPhoto::parse(&json).map_err(failed)?).map_err(failed)
}

/// A new ID for a version or a piece of evidence, from random bits.
#[uniffi::export]
pub fn photo_id(random: u64) -> String {
    id_text(random)
}

/// One solve of a recording. `missing` must be 0, or the answer used incomplete terrain.
#[derive(Debug, Serialize, uniffi::Record)]
pub struct BenchRow {
    pub name: String,
    pub threads: u32,
    pub load_ms: f64,
    /// The first solve decodes tiles; the later ones find some of them decoded.
    pub solve_ms: Vec<f64>,
    pub tiles: u32,
    pub missing: u32,
    pub lon: f64,
    pub lat: f64,
    pub alt: f64,
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
    pub misfit_px: f64,
}

#[derive(Deserialize)]
struct Recording {
    sources: Vec<SourceConfig>,
    /// `[source, z, x, y, offset, length]` into the `.bin` file beside the JSON.
    tiles: Vec<[u64; 6]>,
    cases: Vec<Case>,
}

#[derive(Deserialize)]
struct Case {
    name: String,
    args: Value,
}

/// Solves each case of the recording `path` (JSON, with a `.bin` of tiles beside it) `repeats` times.
#[uniffi::export]
pub fn bench(path: String, repeats: u32) -> Result<Vec<BenchRow>, EngineError> {
    let rec: Recording = serde_json::from_slice(&std::fs::read(&path).map_err(failed)?).map_err(failed)?;
    let bin = std::fs::read(std::path::Path::new(&path).with_extension("bin")).map_err(failed)?;
    let mut rows = Vec::new();
    for case in rec.cases {
        // A fresh engine per case: it remembers the last search, which would make a repeat nearly free.
        let (mut solve_ms, mut load_ms, mut missing, mut out) = (Vec::new(), 0.0, 0, Value::Null);
        for _ in 0..repeats.max(1) {
            let t = Instant::now();
            let mut core = Core::new();
            core.set_sources(rec.sources.clone()).map_err(failed)?;
            for &[s, z, x, y, at, len] in &rec.tiles {
                let bytes = bin.get(at as usize..(at + len) as usize).ok_or_else(|| failed("the tile file is too short"))?;
                core.add_tile(s as usize, TileId::new(z as u8, x as u32, y as u32), bytes);
            }
            load_ms = t.elapsed().as_secs_f64() * 1e3;
            let t = Instant::now();
            out = core.run("solve", &case.args).map_err(failed)?;
            solve_ms.push(t.elapsed().as_secs_f64() * 1e3);
            missing = core.take_wanted().len() as u32;
        }
        let cam = |k: &str| out["camera"][k].as_f64().unwrap_or(f64::NAN);
        rows.push(BenchRow {
            name: case.name,
            threads: std::thread::available_parallelism().map_or(1, |n| n.get() as u32),
            load_ms,
            solve_ms,
            tiles: rec.tiles.len() as u32,
            missing,
            lon: cam("lon"),
            lat: cam("lat"),
            alt: cam("alt"),
            yaw: cam("yaw"),
            pitch: cam("pitch"),
            roll: cam("roll"),
            misfit_px: out["misfit_px"].as_f64().unwrap_or(f64::NAN),
        });
    }
    Ok(rows)
}

#[derive(uniffi::Record)]
pub struct TileStats {
    pub tiles: u64,
    pub refused: u64,
    pub busy_ms: f64,
    pub slowest_ms: f64,
    pub starts: u64,
}

/// Everything the map shows, on an address only this app knows. See `tiles::server`.
#[derive(uniffi::Object)]
pub struct TileServer {
    server: tiles::Server,
    areas: Arc<app_core::areas::Areas>,
}

/// Decoded elevation the tile server keeps: 32 tiles of 1 MB.
const TILE_CACHE_BYTES: usize = 32 << 20;

#[uniffi::export]
impl TileServer {
    /// Starts serving the tiles of the saved areas and, where there are none, those of the online maps.
    #[uniffi::constructor]
    pub fn new(areas: Arc<Areas>) -> Result<Self, EngineError> {
        let ground = app_core::areas::Ground(Arc::clone(&areas.areas));
        let terrain = terrain::Terrain::new(vec![Box::new(ground)], TILE_CACHE_BYTES).map_err(failed)?;
        let (files, log) = (Arc::clone(&areas.areas), Arc::clone(&areas.fetcher));
        let files = Box::new(move |layer: &str, id: terrain::TileId| {
            let tile = files.tile(layer, id);
            let why = match &tile {
                Ok(Some(_)) => None,
                Ok(None) => Some("absent"),
                Err(e) => Some(&**e),
            };
            why.into_iter().for_each(|why| log.missed(format!("{layer} {}/{}/{}: {why}, network {:?}", id.z, id.x, id.y, files.phone().network)));
            Ok(tile?.map(|b| b.to_vec()))
        });
        Ok(Self { server: tiles::Server::start(terrain, files).map_err(failed)?, areas: Arc::clone(&areas.areas) })
    }

    /// Call when there is a network again or an area was saved: what was absent may be there now. If the map has gaps,
    /// the address changes, so give the map its style again.
    pub fn forget_absent(&self) {
        self.server.forget_absent();
        if self.areas.take_lost() {
            self.server.renew();
        }
    }

    pub fn address(&self) -> String {
        self.server.address()
    }

    /// Call when the app goes to the background.
    pub fn pause(&self) {
        self.server.pause();
    }

    /// Call when the app comes back. True if the address changed, so the map needs its style again.
    pub fn resume(&self) -> Result<bool, EngineError> {
        self.server.resume().map_err(failed)
    }

    pub fn stats(&self) -> TileStats {
        let tiles::Stats { tiles, refused, busy_ms, slowest_ms, starts } = self.server.stats();
        TileStats { tiles, refused, busy_ms, slowest_ms, starts }
    }
}
