//! WebAssembly build of the monoplotting engine for the browser demo.
//!
//! The engine is synchronous but tiles arrive asynchronously. [`Engine::run`]
//! therefore works as a miss-and-retry loop with the host: a run records the
//! tiles it lacked ([`Engine::take_wanted`]); the host fetches them, passes
//! them to [`Engine::add_tile`] and reruns, until nothing is wanted.

mod clip;
mod pair;
mod placing;
mod ops;
mod store;

pub use clip::Clip;
pub use pair::Pair;
pub use monoplot::ridgehint::{ridge_lines, RidgeLine};
pub use ops::{detect, CameraJson, Core, SourceConfig};
pub use store::{StoreSource, TilePool, TileStore};
#[cfg(feature = "threads")]
pub use wasm_bindgen_rayon::init_thread_pool;

use terrain::TileId;
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = console)]
    fn error(msg: &str);
}

#[wasm_bindgen(start)]
fn start() {
    std::panic::set_hook(Box::new(|info| {
        error(&format!("monoplot-wasm panic: {info}"))
    }));
}

/// The engine: terrain over per-source tile stores, and the operations on it.
#[wasm_bindgen]
pub struct Engine {
    core: Core,
}

#[wasm_bindgen]
impl Engine {
    /// An engine without sources: call `set_sources` before running ops.
    #[wasm_bindgen(constructor)]
    pub fn new() -> Engine {
        Engine { core: Core::new() }
    }

    /// Replaces the DEM sources (priority order) from JSON
    /// `[{key, min_zoom, max_zoom, encoding, tile_size}]`. Sources whose key and
    /// settings are unchanged keep their tiles; the others are dropped.
    pub fn set_sources(&mut self, json: &str) -> Result<(), JsError> {
        let cfgs: Vec<SourceConfig> =
            serde_json::from_str(json).map_err(|e| JsError::new(&e.to_string()))?;
        self.core.set_sources(cfgs).map_err(|e| JsError::new(&e))
    }

    /// Adds a PNG or WebP tile of source index `source`; empty `bytes` records that it does not exist.
    /// For a 256 px source `z`, `x`, `y` are the 256 px tile's own address.
    pub fn add_tile(&self, source: u32, z: u8, x: u32, y: u32, bytes: &[u8]) {
        self.core
            .add_tile(source as usize, TileId::new(z, x, y), bytes);
    }

    /// Like `add_tile`, with the tile's elevations from [`decode_tile`] (run elsewhere, e.g.
    /// in another worker), which spares the engine the decode on arrival.
    pub fn add_tile_decoded(&self, source: u32, z: u8, x: u32, y: u32, bytes: &[u8], elevations: Vec<f32>) {
        self.core
            .add_tile_decoded(source as usize, TileId::new(z, x, y), bytes, elevations);
    }

    /// Tiles the last run lacked, as flat `[source, z, x, y, ...]`; clears the sets.
    pub fn take_wanted(&self) -> Vec<u32> {
        self.core
            .take_wanted()
            .iter()
            .flat_map(|(s, t)| [*s as u32, t.z as u32, t.x, t.y])
            .collect()
    }

    pub fn tile_count(&self) -> usize {
        self.core.tile_count()
    }

    /// One attempt of `elevation`, `solve`, `render` or `project` with JSON
    /// arguments, returning JSON. Rerun while `take_wanted` is not empty.
    pub fn run(&self, op: &str, args_json: &str) -> Result<String, JsError> {
        let args = serde_json::from_str(args_json).map_err(|e| JsError::new(&e.to_string()))?;
        let result = self.core.run(op, &args).map_err(|e| JsError::new(&e))?;
        Ok(result.to_string())
    }
}

#[wasm_bindgen]
impl Engine {
    /// Starts a clip, dropping the last one.
    pub fn clip_start(&self) {
        *self.core.clip.lock().unwrap() = Clip::default();
    }

    /// Adds the clip's next frame (8-bit grey, row-major); returns the number so far.
    pub fn clip_frame(&self, width: u32, height: u32, grey: &[u8]) -> Result<u32, JsError> {
        let mut clip = self.core.clip.lock().unwrap();
        let n = clip.push_frame(width as usize, height as usize, grey);
        n.map(|n| n as u32).map_err(|e| JsError::new(&e))
    }

    /// Solves the clip's camera path after its last frame; returns the bundle adjustment's
    /// report as JSON. The `clip_register` op then places it on the terrain.
    pub fn clip_solve(&self, focal_px: f64) -> Result<String, JsError> {
        let report = self.core.clip.lock().unwrap().solve(focal_px);
        report.map(|r| r.to_string()).map_err(|e| JsError::new(&e))
    }

    /// Starts a pair of photos, dropping the last one.
    pub fn pair_start(&self) {
        *self.core.pair.lock().unwrap() = Pair::default();
    }

    /// Adds the pair's next photo (8-bit grey, row-major); returns its number of features.
    pub fn pair_photo(&self, width: u32, height: u32, grey: &[u8]) -> Result<u32, JsError> {
        let mut pair = self.core.pair.lock().unwrap();
        let n = pair.push_photo(width as usize, height as usize, grey);
        n.map(|n| n as u32).map_err(|e| JsError::new(&e))
    }

    /// Matches the two photos and solves the movement between them, for their focal lengths;
    /// returns `{matches, used, rms_px}`. The `pair_register` op then places it on the terrain.
    pub fn pair_solve(&self, focal_a: f64, focal_b: f64) -> Result<String, JsError> {
        let report = self.core.pair.lock().unwrap().solve([focal_a, focal_b]);
        report.map(|r| r.to_string()).map_err(|e| JsError::new(&e))
    }
}

impl Default for Engine {
    fn default() -> Self {
        Self::new()
    }
}

/// Edge length of a square PNG or WebP tile, or 0 if the bytes are not one.
#[wasm_bindgen]
pub fn tile_image_size(bytes: &[u8]) -> u32 {
    match terrain::tile::image_dimensions(bytes) {
        Ok((w, h)) if w == h => w,
        _ => 0,
    }
}

/// Elevations (m, the rows of a square tile) of a PNG or WebP DEM tile in `encoding`
/// ("terrarium" or "mapbox"), as the engine itself decodes it.
#[wasm_bindgen]
pub fn decode_tile(bytes: &[u8], encoding: &str) -> Result<Vec<f32>, JsError> {
    let encoding = terrain::Encoding::parse(encoding)
        .ok_or_else(|| JsError::new(&format!("unknown encoding '{encoding}'")))?;
    terrain::tile::decode_dem_image(bytes, encoding)
        .map(|t| t.data)
        .map_err(|e| JsError::new(&e.to_string()))
}

/// Skyline detection on an RGBA image; returns `{rows, uncertain, diffuse_share}` as JSON
/// (`ops::detect`). `hints_json`: `""` or a JSON array of per-column hint rows (`null` = none).
#[wasm_bindgen]
pub fn detect_skyline_rgba(
    width: u32,
    height: u32,
    rgba: &[u8],
    hints_json: &str,
) -> Result<String, JsError> {
    let hints: Option<Vec<Option<f64>>> = if hints_json.is_empty() {
        None
    } else {
        Some(serde_json::from_str(hints_json).map_err(|e| JsError::new(&format!("hints: {e}")))?)
    };
    detect(width, height, rgba, hints.as_deref())
        .map(|v| v.to_string())
        .map_err(|e| JsError::new(&e))
}

/// Focal length from EXIF fields (JSON, see `ops::lens_focal`); returns JSON, `null` when
/// the EXIF gives none.
#[wasm_bindgen]
pub fn lens_focal(args_json: &str) -> Result<String, JsError> {
    let args: serde_json::Value =
        serde_json::from_str(args_json).map_err(|e| JsError::new(&e.to_string()))?;
    ops::lens_focal(&args)
        .map(|v| v.to_string())
        .map_err(|e| JsError::new(&e))
}

#[cfg(test)]
mod tests;
