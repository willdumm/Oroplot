//! The engine operations, as pure functions over JSON values.

use crate::clip::Clip;
use crate::lens::LensJson;
use crate::pair::Pair;
use crate::photo::photo_motion;
use crate::shots::{pair_focals, pair_track};
use crate::store::{StoreSource, TilePool, TileStore};
use crate::verdict::{self, Fit};
use geo_util::{EnuFrame, LonLatAlt, ZeroGeoid, DEFAULT_REFRACTION_K};
use monoplot::altitude::{AltitudeOptions, GpsPrior, HEIGHT_LADDER_M};
use monoplot::ctrl::{self, HeightMode};
use monoplot::ctrl1::{self, Ctrl1Options};
use monoplot::location::LocationOptions;
use nalgebra::Vector3;
use monoplot::camera::{Camera, Intrinsics, Orientation};
use monoplot::horizon::{self, skyline_row};
use monoplot::ridgehint::{ridge_lines, RidgeHint};
use monoplot::project::{project_line, project_point, unproject, Occlusion, ProjectOptions};
use monoplot::{
    Correspondence, HorizonOptions, LineOptions, MapEllipse, Panorama, PosePrior, PoseSigma, Session,
    SessionOptions, Visibility,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use skyline::{
    detect_skyline, detect_skyline_hinted, DetectOptions, ImageRef, PixelFormat, MAX_DIFFUSE_SHARE,
};
use std::collections::HashSet;
use std::f64::consts::TAU;
use std::sync::{Arc, Mutex};
use terrain::{tile, Encoding, Stitched256, Terrain, TileId, TileSource};

/// Height of the camera above the ground when the caller gives none.
pub const EYE_HEIGHT_M: f64 = 1.6;
/// Half-width of the default pitch search of `solve`.
const DEFAULT_PITCH_SEARCH_DEG: f64 = 35.0;
/// `solve` with `altitude: "auto"` searches the camera height when the prior altitude is
/// at least this far above the ground (m).
const AUTO_SEARCH_AGL_M: f64 = 50.0;
/// Largest location search radius of `solve` (m).
const MAX_LOCATION_RADIUS_M: f64 = 5_000.0;
/// Heights above the ground (m) that a location search with the height searched tries at
/// each position.
const LOCATION_HEIGHTS_M: [f64; 4] = [1.6, 40.0, 300.0, 1500.0];
/// Before a location search, short renders from this many points on the search circle,
/// this far (m), fetch the nearby tiles.
const PREFETCH_RING_POINTS: usize = 6;
const PREFETCH_NEAR_M: f64 = 8_000.0;
/// ... and the ground at the finest zoom out to this far (m) past the circle, every this many m.
const PREFETCH_GROUND_MARGIN_M: f64 = 1_200.0;
const PREFETCH_GROUND_STEP_M: f64 = 100.0;
const PREFETCH_GROUND_TILES: usize = 200;
/// Every how many columns of a detected skyline a solve uses, and how many of those it needs
/// when nothing else places the camera.
const SKYLINE_STEP: usize = 4;
const MIN_SKYLINE_POINTS: usize = 20;
/// Control points that place a camera without a skyline.
const ENOUGH_CONTROL: usize = 3;
/// Half-width (degrees) of the heading and pitch searches around a pose set by hand.
const REFINE_SEARCH_DEG: f64 = 5.0;
/// Screen pixels of error in a click on a map feature (aim and identification), and the base
/// map's own error (m).
const CLICK_PX: f64 = 4.0;
const MAP_ERROR_M: f64 = 3.0;
/// Decoded-tile cache of the terrain (512 px f32 tiles are 1 MiB each).
const DECODED_CACHE_BYTES: usize = 768 << 20;

pub type Res<T> = Result<T, String>;

/// Camera JSON of the worker protocol (degrees; yaw is a compass bearing).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CameraJson {
    pub lon: f64,
    pub lat: f64,
    #[serde(default)]
    pub alt: Option<f64>,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default)]
    pub pitch: Option<f64>,
    #[serde(default)]
    pub roll: Option<f64>,
    /// View angle across the width of a centred lens without distortion; not used with a `lens`.
    #[serde(default)]
    pub hfov_deg: Option<f64>,
    pub width: u32,
    pub height: u32,
    /// The full lens, where it is known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lens: Option<LensJson>,
    /// Refraction coefficient of the air, where it isn't the usual one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refraction_k: Option<f64>,
}

impl CameraJson {
    pub fn refraction_k(&self) -> f64 {
        self.refraction_k.unwrap_or(DEFAULT_REFRACTION_K)
    }

    pub(crate) fn intrinsics(&self) -> Res<Intrinsics> {
        if let Some(lens) = &self.lens {
            return lens.intrinsics(self.width, self.height);
        }
        let hfov_deg = self.hfov_deg.ok_or("a camera needs hfov_deg or lens")?;
        let fx = focal_px(hfov_deg, self.width as f64);
        Ok(Intrinsics::pinhole(fx, fx, self.width as f64 / 2.0, self.height as f64 / 2.0))
    }

    /// The camera, with a missing altitude set to the ground plus the eye height.
    pub fn camera(&self, terrain: &Terrain) -> Res<Camera> {
        let alt = match self.alt {
            Some(a) => a,
            None => {
                terrain
                    .elevation(self.lon, self.lat)
                    .ok_or_else(|| format!("no terrain data at {}, {}", self.lon, self.lat))?
                    + EYE_HEIGHT_M
            }
        };
        Ok(Camera::with_refraction(
            LonLatAlt::new(self.lon, self.lat, alt),
            Orientation::new(
                self.yaw.unwrap_or(0.0),
                self.pitch.unwrap_or(0.0),
                self.roll.unwrap_or(0.0),
            ),
            self.intrinsics()?,
            self.width,
            self.height,
            self.refraction_k(),
        ))
    }

    /// `c` with its full lens.
    pub fn with_lens(c: &Camera) -> Self {
        let lens = LensJson::from_intrinsics(&c.intrinsics, c.width, c.height);
        Self { lens: Some(lens), ..Self::from_camera(c) }
    }

    /// `c` with its lens as a view angle.
    fn from_camera(c: &Camera) -> Self {
        let hfov = 2.0 * (c.width as f64 / 2.0 / c.intrinsics.fx).atan();
        Self {
            lon: c.position.lon,
            lat: c.position.lat,
            alt: Some(c.position.alt),
            yaw: Some(c.orientation.yaw),
            pitch: Some(c.orientation.pitch),
            roll: Some(c.orientation.roll),
            hfov_deg: Some(hfov.to_degrees()),
            width: c.width,
            height: c.height,
            lens: None,
            refraction_k: (c.refraction_k != DEFAULT_REFRACTION_K).then_some(c.refraction_k),
        }
    }
}

/// Focal length (px) of a centred view `hfov_deg` wide across `width` px.
pub fn focal_px(hfov_deg: f64, width: f64) -> f64 {
    (width / 2.0) / (hfov_deg.to_radians() / 2.0).tan()
}

/// The points of a detected skyline (a row per column) that a solve uses. A column's middle is
/// half a pixel from its left edge.
fn skyline_points(rows: &[Option<f64>]) -> Vec<[f64; 2]> {
    let columns = rows.iter().enumerate().step_by(SKYLINE_STEP);
    columns.filter_map(|(x, y)| Some([x as f64 + 0.5, (*y)?])).collect()
}

/// Calculations that need no terrain.
pub fn calc(op: &str, args: &Value) -> Res<Value> {
    if let Some(r) = crate::oriented_photo::calc(op, args) {
        return r;
    }
    match op {
        "lens_focal" => lens_focal(args),
        "photo_motion" => photo_motion(args),
        "pair_track" => pair_track(args),
        "pair_focals" => pair_focals(args),
        "click_sigma" => {
            let m_per_px = args["m_per_px"].as_f64().ok_or("click_sigma: m_per_px required")?;
            Ok(json!((CLICK_PX * m_per_px).hypot(MAP_ERROR_M)))
        }
        #[cfg(feature = "geoid")]
        "undulation" => {
            use geo_util::GeoidModel;
            let at = |k: &str| args[k].as_f64().ok_or_else(|| format!("undulation: {k} required"));
            Ok(json!(geo_util::egm2008().undulation(at("lon")?, at("lat")?)))
        }
        _ => Err(format!("unknown op '{op}'")),
    }
}

pub fn parse<T: serde::de::DeserializeOwned>(v: &Value) -> Res<T> {
    serde_json::from_value(v.clone()).map_err(|e| format!("bad arguments: {e}"))
}

/// One DEM source as configured by the host.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct SourceConfig {
    /// Identity: a source keeps its cached tiles across `set_sources` while its key and settings stay equal.
    pub key: String,
    pub min_zoom: u8,
    pub max_zoom: u8,
    /// "terrarium" (default) or "mapbox".
    #[serde(default)]
    pub encoding: String,
    /// 256 or 512.
    pub tile_size: u32,
}

struct Slot {
    cfg: SourceConfig,
    store: Arc<TileStore>,
}

/// Bytes of encoded tiles kept, shared by the sources (Mapterhorn tiles average ~165 KB).
const STORE_BYTES: usize = 320 << 20;

/// Whether the camera height is unknown, for the altitude mode of `solve`. "auto" (the default)
/// searches it when the prior altitude (e.g. the photo's GPS) puts the camera well above the
/// ground, as from an aircraft.
pub fn height_is_searched(mode: Option<&str>, alt: Option<f64>, ground: f64) -> Res<bool> {
    match mode {
        None | Some("auto") => Ok(alt.is_some_and(|a| a - ground >= AUTO_SEARCH_AGL_M)),
        Some("ground") => Ok(false),
        Some("search") => Ok(true),
        Some(m) => Err(format!("unknown altitude mode {m:?}")),
    }
}

/// Terrain over per-source tile stores (in priority order), plus the operations on it.
#[derive(Default)]
pub struct Core {
    slots: Vec<Slot>,
    /// Storage of the slots' tiles, created with the first sources.
    pool: Option<Arc<TilePool>>,
    terrain: Option<Arc<Terrain>>,
    /// Arguments and found cameras (best first; the places of a point search) of the last
    /// height, location or control-point search, so that the rerun after a tile round only
    /// polishes them.
    last_search: Mutex<Option<(String, Vec<Camera>)>>,
    /// The last panorama `render` or `project` rendered with no tile missing, keyed by its
    /// camera argument: the app renders a camera's skyline and then projects onto it.
    last_panorama: Mutex<Option<(String, Arc<Panorama>)>>,
    /// The clip being solved.
    pub clip: Mutex<Clip>,
    /// The pair of photos being solved.
    pub pair: Mutex<Pair>,
}

impl Core {
    pub fn new() -> Self {
        Self::default()
    }

    /// Replaces the source list. Tiles (and wanted sets) of sources that are
    /// no longer listed, or whose settings changed, are dropped.
    pub fn set_sources(&mut self, cfgs: Vec<SourceConfig>) -> Res<()> {
        let pool = self.pool.get_or_insert_with(|| TilePool::new(STORE_BYTES)).clone();
        let mut old: Vec<Slot> = std::mem::take(&mut self.slots);
        let mut slots = Vec::new();
        for cfg in cfgs {
            if cfg.tile_size != 256 && cfg.tile_size != 512 {
                return Err(format!(
                    "source '{}': tile size must be 256 or 512",
                    cfg.key
                ));
            }
            if Encoding::parse(&cfg.encoding_or_default()).is_none() {
                return Err(format!(
                    "source '{}': unknown encoding '{}'",
                    cfg.key, cfg.encoding
                ));
            }
            let reused = old
                .iter()
                .position(|s| s.cfg == cfg)
                .map(|i| old.swap_remove(i));
            let store = reused.map_or_else(
                || {
                    let encoding = Encoding::parse(&cfg.encoding_or_default()).unwrap_or_default();
                    Arc::new(TileStore::in_pool(&pool, encoding))
                },
                |s| s.store,
            );
            slots.push(Slot { cfg, store });
        }
        self.terrain = None;
        *self.last_panorama.lock().unwrap() = None;
        self.clip.lock().unwrap().terrain_changed();
        self.pair.lock().unwrap().terrain_changed();
        self.slots = slots;
        let mut sources: Vec<Box<dyn TileSource>> = Vec::new();
        for s in &self.slots {
            let source = StoreSource {
                store: s.store.clone(),
                min_zoom: s.cfg.min_zoom,
                max_zoom: s.cfg.max_zoom,
                encoding: Encoding::parse(&s.cfg.encoding_or_default()).unwrap_or_default(),
                tile_size: s.cfg.tile_size,
            };
            sources.push(if s.cfg.tile_size == 256 {
                Box::new(
                    Stitched256::new(source).map_err(|e| format!("source '{}': {e}", s.cfg.key))?,
                )
            } else {
                Box::new(source)
            });
        }
        if !sources.is_empty() {
            let t = Terrain::new(sources, DECODED_CACHE_BYTES).map_err(|e| e.to_string())?;
            self.terrain = Some(Arc::new(t));
        }
        Ok(())
    }

    fn terrain(&self) -> Res<Arc<Terrain>> {
        self.terrain
            .clone()
            .ok_or_else(|| "no DEM sources are available".to_string())
    }

    /// Number of encoded tiles held (all sources).
    pub fn tile_count(&self) -> usize {
        self.slots.iter().map(|s| s.store.len()).sum()
    }

    /// Adds a tile of source `source`; empty `bytes` records that it does not exist.
    pub fn add_tile(&self, source: usize, id: TileId, bytes: &[u8]) {
        if let Some(s) = self.slots.get(source) {
            s.store.add(id, bytes);
        }
    }

    /// Like [`Self::add_tile`], with the tile's elevations decoded elsewhere.
    pub fn add_tile_decoded(&self, source: usize, id: TileId, bytes: &[u8], elevations: Vec<f32>) {
        if let Some(s) = self.slots.get(source) {
            s.store.add_decoded(id, bytes, elevations);
        }
    }

    /// Tiles lacked by the last run, as (source index, tile); clears the sets.
    pub fn take_wanted(&self) -> Vec<(usize, TileId)> {
        self.slots
            .iter()
            .enumerate()
            .flat_map(|(i, s)| s.store.take_wanted().into_iter().map(move |t| (i, t)))
            .collect()
    }

    /// Number of tiles the current run has lacked so far.
    fn wanted_count(&self) -> usize {
        self.slots.iter().map(|s| s.store.wanted_count()).sum()
    }

    /// Runs one attempt of an operation. If tiles were missing the result may
    /// be an error or wrong: check `take_wanted()` and rerun.
    pub fn run(&self, op: &str, args: &Value) -> Res<Value> {
        let terrain = self.terrain()?;
        // Absences cached while tiles were missing must not outlive them.
        terrain.forget_absent();
        for s in &self.slots {
            s.store.clear_wanted();
        }
        match op {
            "elevation" => Self::elevation(&terrain, args),
            "solve" => self.solve(&terrain, args),
            "render" => self.render(&terrain, args),
            "project" => self.project(&terrain, args),
            "unproject" => Self::unproject(&terrain, args),
            "clip_register" => {
                let mut clip = self.clip.lock().unwrap();
                clip.register(&terrain, args, &|| self.wanted_count() > 0)
            }
            "pair_register" => {
                let mut pair = self.pair.lock().unwrap();
                pair.register(&terrain, args, &|| self.wanted_count() > 0)
            }
            _ => Err(format!("unknown op '{op}'")),
        }
    }

    /// Runs an operation, supplying wanted tiles with `load` between attempts,
    /// until none are missing or `max_rounds` attempts have been made.
    pub fn run_loading(
        &self,
        op: &str,
        args: &Value,
        max_rounds: usize,
        mut load: impl FnMut(&Core, Vec<(usize, TileId)>),
    ) -> Res<Value> {
        let mut result = Err(String::new());
        for _ in 0..max_rounds {
            result = self.run(op, args);
            let wanted = self.take_wanted();
            if wanted.is_empty() {
                break;
            }
            load(self, wanted);
        }
        result
    }

    fn elevation(terrain: &Terrain, args: &Value) -> Res<Value> {
        let lon = args["lon"].as_f64().ok_or("elevation: lon required")?;
        let lat = args["lat"].as_f64().ok_or("elevation: lat required")?;
        Ok(json!({ "elev": terrain.elevation(lon, lat) }))
    }

    fn panorama(terrain: &Terrain, cam: &Camera) -> Panorama {
        let p = cam.position;
        let agl = terrain.elevation(p.lon, p.lat).map_or(0.0, |g| p.alt - g);
        Panorama::render(
            terrain,
            p,
            cam.refraction_k,
            &HorizonOptions::for_camera(cam).reach_for_height(agl),
        )
    }

    /// [`Self::panorama`] for the camera argument `key`, reusing the last one rendered.
    fn cached_panorama(&self, terrain: &Terrain, cam: &Camera, key: &Value) -> Arc<Panorama> {
        let key = key.to_string();
        if let Some((k, p)) = self.last_panorama.lock().unwrap().as_ref() {
            if *k == key {
                return p.clone();
            }
        }
        let before = self.wanted_count();
        let pano = Arc::new(Self::panorama(terrain, cam));
        if self.wanted_count() == before {
            *self.last_panorama.lock().unwrap() = Some((key, pano.clone()));
        }
        pano
    }

    fn render(&self, terrain: &Terrain, args: &Value) -> Res<Value> {
        let cam = parse::<CameraJson>(&args["camera"])?.camera(terrain)?;
        let pano = self.cached_panorama(terrain, &cam, &args["camera"]);
        let skyline: Vec<Option<f64>> = (0..cam.width)
            .map(|x| skyline_row(&cam, &pano, x as f64 + 0.5).map(round1))
            .collect();
        let ridges: Vec<Value> = ridge_lines(&pano, &cam)
            .into_iter()
            .map(|r| {
                // ~0.1 px, ~0.1 m.
                let pts: Vec<[f64; 2]> = r.pts.iter().map(|p| p.map(round1)).collect();
                let r6 = |v: f64| (v * 1e6).round() / 1e6;
                let world: Vec<[f64; 3]> = r.world.iter().map(|w| [r6(w[0]), r6(w[1]), round1(w[2])]).collect();
                json!({ "pts": pts, "world": world, "dist_m": r.dist_m.round() })
            })
            .collect();
        Ok(json!({ "skyline": skyline, "ridges": ridges }))
    }

    fn solve(&self, terrain: &Arc<Terrain>, args: &Value) -> Res<Value> {
        #[derive(Deserialize)]
        struct Control {
            px: [f64; 2],
            lon: f64,
            lat: f64,
            #[serde(default)]
            alt: Option<f64>,
            /// σ (m) of the map position (e.g. from the zoom of the map click); 0 or absent
            /// for an exact point.
            #[serde(default)]
            map_sigma_m: f64,
            /// An elongated map uncertainty (a point sampled from a ridge), in place of
            /// `map_sigma_m`.
            #[serde(default)]
            map_ellipse: Option<MapEllipse>,
        }
        let prior_json: CameraJson = parse(&args["prior"])?;
        // The photo's own GPS fix (EXIF), when it has one: a soft prior on the ranking of the
        // height and location searches. Separate from the prior, which the user may have moved.
        #[derive(Deserialize)]
        struct GpsJson {
            lon: f64,
            lat: f64,
            alt: f64,
        }
        let gps = match args.get("gps").filter(|v| !v.is_null()) {
            Some(v) => {
                let g: GpsJson = parse(v)?;
                Some(GpsPrior::new(LonLatAlt::new(g.lon, g.lat, g.alt)))
            }
            None => None,
        };
        // `skyline_rows`: a row per column, as `detect` gives them; `skyline`: chosen points.
        let rows: Option<Vec<Option<f64>>> = match args.get("skyline_rows") {
            None | Some(Value::Null) => None,
            Some(r) => Some(parse(r)?),
        };
        let skyline: Vec<[f64; 2]> = match &rows {
            Some(rows) => skyline_points(rows),
            None => parse(&args["skyline"])?,
        };
        let control: Vec<Control> = match args.get("control") {
            None | Some(Value::Null) => Vec::new(),
            Some(c) => parse(c)?,
        };
        // Near-ridge hints: a rendered ridge (its `world` points from `render`) dragged
        // onto the photo edge `stroke` (px).
        #[derive(Deserialize)]
        struct RidgeJson {
            ridge: Vec<[f64; 3]>,
            stroke: Vec<[f64; 2]>,
        }
        let ridges: Vec<RidgeHint> = match args.get("ridges") {
            None | Some(Value::Null) => Vec::new(),
            Some(r) => parse::<Vec<RidgeJson>>(r)?
                .into_iter()
                .map(|r| RidgeHint {
                    ridge: r.ridge.iter().map(|w| LonLatAlt::new(w[0], w[1], w[2])).collect(),
                    stroke: r.stroke,
                })
                .collect(),
        };
        if rows.is_some()
            && skyline.len() < MIN_SKYLINE_POINTS
            && control.len() < ENOUGH_CONTROL
            && ridges.is_empty()
        {
            return Err("too little skyline to solve".into());
        }
        // Around a pose set by hand: a narrow search on the ground, without a search for the
        // position unless there is enough to place the camera anew.
        let refine = args.get("refine").and_then(Value::as_bool).unwrap_or(false);
        let search_deg = |key: &str| {
            let given = args.get(key).and_then(Value::as_f64);
            given.or(refine.then_some(REFINE_SEARCH_DEG))
        };
        let solver = match args.get("solver").and_then(Value::as_str) {
            None if refine && control.len() < ENOUGH_CONTROL && ridges.is_empty() => Some("classic"),
            given => given,
        };
        let yaw_known = prior_json.yaw.is_some();
        let search = match search_deg("yaw_search_deg") {
            Some(s) if yaw_known => s.clamp(1.0, 180.0),
            _ if yaw_known => 25.0,
            _ => 180.0,
        };

        let mut opts = SessionOptions::default();
        opts.solve.yaw_search_deg = search;
        // The photo rarely says how far up it looks, so search a wide pitch band around the prior.
        let pitch_search = search_deg("pitch_search_deg")
            .map_or(DEFAULT_PITCH_SEARCH_DEG, |p| p.clamp(1.0, 60.0));
        opts.solve.pitch_search_deg = pitch_search;
        opts.eye_height_m = EYE_HEIGHT_M;
        let mut sigma = PoseSigma::default();
        sigma.pitch_deg = sigma.pitch_deg.max(pitch_search);
        // A weak heading prior: the skyline and control points decide.
        sigma.yaw_deg = if yaw_known {
            sigma.yaw_deg.max(search)
        } else {
            180.0
        };
        let corr: Vec<Correspondence> = control
            .iter()
            .map(|c| match c.alt {
                Some(alt) => Correspondence::PixelToLonLatAlt {
                    px: c.px,
                    lon: c.lon,
                    lat: c.lat,
                    alt,
                    map_sigma_m: c.map_sigma_m,
                    map_ellipse: c.map_ellipse,
                },
                None => Correspondence::PixelToLonLat {
                    px: c.px,
                    lon: c.lon,
                    lat: c.lat,
                    map_sigma_m: c.map_sigma_m,
                    map_ellipse: c.map_ellipse,
                },
            })
            .collect();
        let ground = terrain
            .elevation(prior_json.lon, prior_json.lat)
            .ok_or_else(|| format!("no terrain data at {}, {}", prior_json.lon, prior_json.lat))?;
        let altitude_mode = args.get("altitude").and_then(Value::as_str).or(refine.then_some("ground"));
        let search_height = height_is_searched(altitude_mode, prior_json.alt, ground)?;
        let mut radius = args
            .get("location_radius_m")
            .and_then(Value::as_f64)
            .filter(|r| *r > 0.0)
            .map(|r| r.min(MAX_LOCATION_RADIUS_M));
        // Enough control points determine the pose by themselves, so they replace the
        // searches; with two, a search that was asked for is run instead.
        let height_known = match (altitude_mode, prior_json.alt) {
            (Some("search"), _) => Some(HeightMode::Unknown),
            (_, Some(_)) => Some(HeightMode::Prior),
            (Some("ground"), None) => Some(HeightMode::Ground),
            _ => None,
        };
        opts.ctrl = match solver {
            // Ridge hints are solved by the point solver only; held on the ground unless the
            // height is known or searched (a ridge says little about it).
            None | Some("auto") if !ridges.is_empty() => Some(ctrl::CtrlOptions {
                height: height_known.unwrap_or(HeightMode::Ground),
                ..ctrl::CtrlOptions::default()
            }),
            None | Some("auto") if control.len() == 2 && radius.is_some() => None,
            None | Some("auto") => {
                ctrl::options_for(control.len(), !skyline.is_empty(), height_known)
            }
            Some("classic") => None,
            Some(s) => return Err(format!("unknown solver {s:?}")),
        };
        let use_ctrl = opts.ctrl.is_some();
        // One or two points with a skyline and a search radius: the points are in the
        // location search from the start (docs/methods.md §5).
        let ctrl1_height = (matches!(solver, None | Some("auto"))
            && ridges.is_empty()
            && (1..=2).contains(&control.len())
            && !skyline.is_empty()
            && radius.is_some())
        .then(|| height_known.unwrap_or(HeightMode::Unknown));
        let search_height = search_height || ctrl1_height == Some(HeightMode::Unknown);
        if let (Some(c), Some(r)) = (opts.ctrl.as_mut(), radius) {
            c.radius_m = r;
        }
        // A search that lacked a few tiles despite the prefetch is rerun after the tile
        // round; the rerun (same arguments) starts where the search ended and only polishes.
        let key = args.to_string();
        let hints = self
            .last_search
            .lock()
            .unwrap()
            .take()
            .filter(|(k, _)| *k == key)
            .map(|(_, h)| h)
            .unwrap_or_default();
        let hint = hints.first().cloned();
        if let (Some(c), Some(_)) = (opts.ctrl.as_mut(), &hint) {
            c.only_starts = true;
        }
        let location_searched = radius.is_some() || use_ctrl;
        let search_height = if let Some(c) = opts.ctrl {
            radius = None;
            c.height == HeightMode::Unknown
        } else {
            search_height
        };
        let (mut lon, mut lat, mut alt) = (prior_json.lon, prior_json.lat, prior_json.alt);
        if radius.is_some() && !search_height {
            // The searched positions keep the prior's height above the ground.
            let agl = match (altitude_mode, alt) {
                (Some("ground"), _) | (_, None) => EYE_HEIGHT_M,
                (_, Some(a)) => (a - ground).max(EYE_HEIGHT_M),
            };
            alt = Some(ground + agl);
        }
        if let (Some(h), false, None) = (&hint, use_ctrl, ctrl1_height) {
            let h = h.position;
            (lon, lat, alt) = (h.lon, h.lat, Some(h.alt));
            radius = None;
        }
        let prior = PosePrior {
            lat,
            lon,
            alt,
            alt_datum: Default::default(),
            yaw_deg: prior_json.yaw.unwrap_or(0.0),
            pitch_deg: prior_json.pitch.unwrap_or(0.0),
            roll_deg: prior_json.roll.unwrap_or(0.0),
            sigma,
        };
        let mut session = Session::new(
            terrain.clone(),
            prior_json.intrinsics()?,
            prior_json.width,
            prior_json.height,
            prior,
            &ZeroGeoid,
            opts,
        )
        .map_err(|e| e.to_string())?;
        session.set_skyline(skyline);
        let ground = terrain.elevation(lon, lat).unwrap_or(ground);
        let prior_alt = session.prior_camera().position.alt;
        if radius.is_some() || (use_ctrl && hint.is_none()) || (search_height && hint.is_none()) {
            // Every tile round reruns the search, so first ask for the tiles it can see
            // (the margin allows for the view moving as the pose is solved): a coarse
            // render each from the prior at the lowest and the highest height searched,
            // and short ones from around the search circle for the nearby terrain.
            let cam = session.prior_camera().clone();
            let sector = (search < 180.0)
                .then(|| horizon::camera_sector(&cam, (search + 15.0).to_radians()))
                .flatten();
            let heights = if search_height {
                vec![HEIGHT_LADDER_M[0], HEIGHT_LADDER_M[HEIGHT_LADDER_M.len() - 1]]
            } else {
                vec![prior_alt - ground]
            };
            let coarse = |agl: f64| {
                let opts = HorizonOptions::default().reach_for_height(agl);
                HorizonOptions {
                    bins: opts.bins / 4,
                    rel_step: opts.rel_step * 4.0,
                    sector,
                    ..opts
                }
            };
            let p = cam.position;
            for &agl in &heights {
                let pos = LonLatAlt::new(p.lon, p.lat, ground + agl);
                Panorama::render(terrain, pos, cam.refraction_k, &coarse(agl));
            }
            if let Some(r) = radius {
                let frame = EnuFrame::new(p);
                let near = HorizonOptions {
                    max_dist: PREFETCH_NEAR_M,
                    ..coarse(heights[0])
                };
                for k in 0..PREFETCH_RING_POINTS {
                    let a = TAU * k as f64 / PREFETCH_RING_POINTS as f64;
                    let q = frame.enu_to_geodetic(&Vector3::new(r * a.sin(), r * a.cos(), 0.0));
                    let g = terrain.elevation(q.lon, q.lat).unwrap_or(ground);
                    let pos = LonLatAlt::new(q.lon, q.lat, g + heights[0]);
                    Panorama::render(terrain, pos, cam.refraction_k, &near);
                }
                // The search also samples the ground at the finest zoom under its sites
                // and steps, which reach a little past the circle, behind the view too.
                // Only for a circle small enough that the prefetch stays well within the
                // stores (a wider search overflows them anyway).
                let reach = r + PREFETCH_GROUND_MARGIN_M;
                let n = (reach / PREFETCH_GROUND_STEP_M).ceil() as i32;
                let grid: Vec<LonLatAlt> = (-n..=n)
                    .flat_map(|i| (-n..=n).map(move |j| [i as f64, j as f64].map(|k| k * PREFETCH_GROUND_STEP_M)))
                    .filter(|en| en[0].hypot(en[1]) <= reach)
                    .map(|en| frame.enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0)))
                    .collect();
                let world = (1u64 << terrain.max_zoom()) as f64;
                let tiles: HashSet<[u64; 2]> = grid
                    .iter()
                    .map(|q| [tile::mercator_x(q.lon), tile::mercator_y(q.lat)].map(|m| (m * world) as u64))
                    .collect();
                if tiles.len() <= PREFETCH_GROUND_TILES {
                    for q in &grid {
                        terrain.elevation(q.lon, q.lat);
                    }
                }
            }
            if self.wanted_count() > 0 {
                return Err("terrain tiles are still loading".into());
            }
        }
        session.add_correspondences(&corr);
        let ridge_camera = match args.get("ridge_camera").filter(|v| !v.is_null()) {
            Some(v) => Some(parse::<CameraJson>(v)?.camera(terrain)?),
            None => None,
        };
        session.set_ridge_hints(ridges, ridge_camera);
        let mut weakest_m = None;
        let mut extra_map_sigma_m = None;
        let mut debug_trials: Vec<[f64; 7]> = Vec::new();
        let mut places: Vec<Value> = Vec::new();
        let mut found_cameras: Vec<Camera> = Vec::new();
        let solved = if use_ctrl {
            let solved = match hint {
                Some(h) => session.solve_from(h),
                None => session.solve(),
            }
            .map_err(|e| e.to_string())?
            .clone();
            weakest_m = session.ctrl_result().map(|r| r.weakest.sigma_m);
            if corr.len() == 2 {
                weakest_m = weakest_m.map(|s| s.hypot(ctrl::TWO_POINT_FLOOR_M));
            }
            extra_map_sigma_m = session.ctrl_result().map(|r| r.extra_map_sigma_m);
            solved
        } else if let (Some(height), Some(radius_m)) = (ctrl1_height, radius) {
            let mut ctrl1_opts = Ctrl1Options {
                radius_m,
                height,
                eye_height_m: EYE_HEIGHT_M,
                ..Ctrl1Options::default()
            };
            if !hints.is_empty() {
                // A rerun only polishes the places found before the tile round.
                ctrl1_opts.sites = 0;
                ctrl1_opts.solves = 0;
                ctrl1_opts.starts = hints.clone();
            }
            let found = session.search_ctrl1(&ctrl1_opts).map_err(|e| e.to_string())?;
            found_cameras = found.places.iter().map(|p| p.camera.clone()).collect();
            places = found
                .places
                .iter()
                .map(|p| {
                    let q = p.camera.position;
                    json!({ "lon": q.lon, "lat": q.lat, "agl_m": p.agl_m, "weight": p.weight })
                })
                .collect();
            let solved = session.solution().expect("search_ctrl1 keeps its solution").clone();
            // Calibrated only with two points (docs/methods.md §5).
            if corr.len() == 2 {
                let s = ctrl1::horizontal_sigma_m(&found.places, &solved.covariance);
                weakest_m = Some(s.hypot(ctrl::TWO_POINT_FLOOR_M));
            }
            solved
        } else if let Some(radius_m) = radius {
            let mut heights_agl = if search_height {
                LOCATION_HEIGHTS_M.to_vec()
            } else {
                vec![prior_alt - ground]
            };
            if search_height && prior_json.alt.is_some() {
                heights_agl.push(prior_alt - ground);
            }
            let found = session
                .search_location(&LocationOptions {
                    radius_m,
                    heights_agl,
                    search_height,
                    gps,
                })
                .map_err(|e| e.to_string())?;
            debug_trials = found
                .trials
                .iter()
                .map(|t| [t.start_en_m[0], t.start_en_m[1], t.start_agl_m, t.en_m[0], t.en_m[1], t.agl_m, t.score_px])
                .collect();
            found.solved
        } else if search_height {
            let mut alt_opts = AltitudeOptions { gps, ..AltitudeOptions::default() };
            if hint.is_some() {
                alt_opts.heights_agl = vec![prior_alt - ground];
            }
            session
                .search_altitude(&alt_opts)
                .map_err(|e| e.to_string())?
                .solved
        } else {
            // The correspondences were added above; `refine` would add them a second time.
            session.solve().map_err(|e| e.to_string())?.clone()
        };
        if (use_ctrl || radius.is_some() || search_height) && self.wanted_count() > 0 {
            if found_cameras.is_empty() {
                found_cameras.push(solved.camera.clone());
            }
            *self.last_search.lock().unwrap() = Some((key, found_cameras));
        }
        // Moved from the photo's own prior, also across a polishing rerun.
        let p = solved.camera.position;
        let moved_m = location_searched.then(|| {
            let d = EnuFrame::new(LonLatAlt::new(prior_json.lon, prior_json.lat, 0.0))
                .geodetic_to_enu(LonLatAlt::new(p.lon, p.lat, 0.0));
            d.x.hypot(d.y)
        });
        let ground = terrain.elevation(p.lon, p.lat).unwrap_or(ground);
        let q = &solved.quality;
        let (misfit, inliers) = if corr.is_empty() {
            (q.skyline_rms_px, q.skyline_points)
        } else {
            (
                q.reprojection_rms_px.or(q.skyline_rms_px),
                q.inliers.iter().filter(|&&i| i).count(),
            )
        };
        // The lens comes back as it was given.
        let camera = match prior_json.lens {
            Some(_) => CameraJson::with_lens(&solved.camera),
            None => CameraJson::from_camera(&solved.camera),
        };
        let points = session.point_misfits();
        let ridge_solve = session.ridge_solve();
        let verdict = verdict::of_solve(&Fit {
            misfit_px: misfit,
            control: control.len(),
            inliers,
            points: &points,
            ridges: ridge_solve.map(|r| (&r.fits[..], r.converged)),
        });
        Ok(json!({
            "camera": camera,
            "verdict": verdict,
            "misfit_px": misfit,
            "inliers": inliers,
            "converged": q.converged,
            "agl_m": solved.camera.position.alt - ground,
            "height_searched": search_height,
            "location_searched": location_searched,
            "moved_m": moved_m,
            "solver": if use_ctrl { "points" } else if ctrl1_height.is_some() { "point-search" } else { "classic" },
            "places": places,
            "position_sigma_m": weakest_m,
            "extra_map_sigma_m": extra_map_sigma_m,
            "ridge_points": session.ridge_control().iter().map(|c| json!({ "px": c.px, "lon": c.world.lon, "lat": c.world.lat, "alt": c.world.alt })).collect::<Vec<_>>(),
            "ridge_fits": ridge_solve.map(|r| json!({
                "converged": r.converged,
                "rounds": r.rounds,
                "hints": r.fits.iter().map(|f| json!({ "samples": f.samples, "paired": f.paired, "rms_px": f.rms_px })).collect::<Vec<_>>(),
            })),
            "point_misfits": points.iter().map(|&(px, sigma_px)| json!({ "px": px, "sigma_px": sigma_px })).collect::<Vec<_>>(),
            "trials": args.get("debug").and_then(Value::as_bool).unwrap_or(false).then_some(debug_trials),
        }))
    }

    /// Casts the ray through pixel `px` of `camera` onto the terrain: `{hit: {lon, lat, alt} or null on sky / no DEM}`.
    fn unproject(terrain: &Terrain, args: &Value) -> Res<Value> {
        let cam = parse::<CameraJson>(&args["camera"])?.camera(terrain)?;
        let px: [f64; 2] = parse(&args["px"])?;
        let hit = unproject(&cam, terrain, px, &ProjectOptions::default().ray);
        Ok(json!({ "hit": hit.map(|h| json!({ "lon": h.lon, "lat": h.lat, "alt": h.alt })) }))
    }

    fn project(&self, terrain: &Terrain, args: &Value) -> Res<Value> {
        let cam = parse::<CameraJson>(&args["camera"])?.camera(terrain)?;
        let drape = args.get("drape").and_then(Value::as_bool).unwrap_or(true);
        let pano = self.cached_panorama(terrain, &cam, &args["camera"]);
        let occ = Occlusion::Panorama(&pano);
        let opts = ProjectOptions::default();
        let line_opts = LineOptions {
            drape,
            ..LineOptions::default()
        };
        let mut sampler = terrain.sampler();
        let mut features = Vec::new();
        for (id, geom) in geojson_features(&args["geojson"]) {
            let Some((kind, parts)) = geometry_parts(geom) else {
                continue;
            };
            let mut runs: Vec<Value> = Vec::new();
            for part in &parts {
                if kind == Kind::Point {
                    let (lon, lat, z) = part[0];
                    let ground = sampler.elevation(lon, lat);
                    let alt = match (drape, z) {
                        (true, z) => ground.unwrap_or(0.0) + z.unwrap_or(0.0),
                        (false, Some(z)) => z,
                        (false, None) => ground.unwrap_or(0.0),
                    };
                    let p = project_point(&cam, LonLatAlt::new(lon, lat, alt), occ, &opts);
                    if p.visibility != Visibility::BehindCamera {
                        runs.push(run_json(&[p.px], p.visibility == Visibility::Visible));
                    }
                    continue;
                }
                let pts: Vec<LonLatAlt> = part
                    .iter()
                    .map(|&(lon, lat, z)| {
                        let alt = match (drape, z) {
                            // project_line adds the ground height itself.
                            (true, z) => z.unwrap_or(0.0),
                            (false, Some(z)) => z,
                            (false, None) => sampler.elevation(lon, lat).unwrap_or(0.0),
                        };
                        LonLatAlt::new(lon, lat, alt)
                    })
                    .collect();
                for r in project_line(&cam, terrain, &pts, occ, &opts, &line_opts) {
                    runs.push(run_json(&r.points, r.visibility == Visibility::Visible));
                }
            }
            features.push(json!({ "id": id, "kind": kind.name(), "runs": runs }));
        }
        Ok(json!({ "features": features }))
    }
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn run_json(pts: &[[f64; 2]], visible: bool) -> Value {
    let pts: Vec<[f64; 2]> = pts.iter().map(|p| [round1(p[0]), round1(p[1])]).collect();
    json!({ "pts": pts, "visible": visible })
}

/// Half-width of the band around a user's skyline hint, as a fraction of the image height.
/// Simulated rough strokes (noise 0.5-3% of the height) on the hand-labelled Kodiak photos:
/// 2% loses columns once strokes are rough, 8% lets wrong lines back in; 4% kept 79-89% of
/// columns within 5 px.
const HINT_BAND: f64 = 0.04;

/// Sky/terrain boundary row per column of an RGBA image.
///
/// `hints` (optional, one entry per column, `null` = none): rows a user stroked roughly
/// along the skyline. In hinted columns the boundary stays within [`HINT_BAND`] of the hint;
/// the whole width is searched again, and the hints steer the other columns too.
/// Returns `{rows, uncertain, diffuse_share}`: `uncertain` when most detected columns have
/// no clear boundary (haze, cloud: ask the user for hints).
pub fn detect(width: u32, height: u32, rgba: &[u8], hints: Option<&[Option<f64>]>) -> Res<Value> {
    if rgba.len() != width as usize * height as usize * 4 {
        return Err(format!(
            "detect: {} bytes is not a {width}x{height} RGBA image",
            rgba.len()
        ));
    }
    let img = ImageRef {
        width,
        height,
        format: PixelFormat::Rgba8,
        data: rgba,
    };
    let opts = DetectOptions::default();
    let mut sky = match hints {
        Some(h) if h.iter().any(Option::is_some) => {
            let hw = HINT_BAND * f64::from(height);
            let band: Vec<Option<(f64, f64)>> = (0..width as usize)
                .map(|x| h.get(x).copied().flatten().map(|y| (y - hw, y + hw)))
                .collect();
            detect_skyline_hinted(&img, &opts, &band)
        }
        _ => detect_skyline(&img, &opts),
    }
    .scaled(width, 1.0);
    sky.reject_jumps((width as usize / 64).max(5), 0.03 * height as f64);
    let share = sky.diffuse_share(f64::from(height));
    let rows: Vec<Option<f64>> = sky.rows.iter().map(|r| r.map(round1)).collect();
    let uncertain = share > MAX_DIFFUSE_SHARE;
    let share = round1(100.0 * share) / 100.0;
    Ok(json!({ "rows": rows, "uncertain": uncertain, "diffuse_share": share }))
}

/// Focal length of a `width` x `height` image from its EXIF (`monoplot::lens`).
///
/// Args: `{width, height, lens_model?, focal_mm?, f35?, digital_zoom?, frame_w?, frame_h?}`
/// (the EXIF `LensModel`, `FocalLength`, `FocalLengthIn35mmFormat`, `DigitalZoomRatio`,
/// `ExifImageWidth`, `ExifImageHeight`). Returns `null` when the EXIF gives no focal,
/// else `{focal_px, hfov_deg, rel_sigma, source: "table"|"equivalent35", note, lens}`,
/// where `lens` = `{model, camera, sensor_width_mm, zoom}` for a table focal, else null.
fn lens_focal(args: &Value) -> Res<Value> {
    use monoplot::lens::{focal_from_exif, FocalSource, LensExif};
    let dim = |k: &str| -> Res<u32> {
        args.get(k)
            .and_then(Value::as_u64)
            .filter(|v| *v > 0 && *v <= u32::MAX as u64)
            .map(|v| v as u32)
            .ok_or_else(|| format!("lens_focal: '{k}' must be a positive integer"))
    };
    let (width, height) = (dim("width")?, dim("height")?);
    let num = |k: &str| args.get(k).and_then(Value::as_f64).filter(|v| v.is_finite());
    let frame = match (num("frame_w"), num("frame_h")) {
        (Some(w), Some(h)) if w >= 1.0 && h >= 1.0 => Some((w as u32, h as u32)),
        _ => None,
    };
    let exif = LensExif {
        lens_model: args
            .get("lens_model")
            .and_then(Value::as_str)
            .map(str::to_owned),
        focal_mm: num("focal_mm"),
        f35: num("f35"),
        digital_zoom: num("digital_zoom"),
        frame,
    };
    let Some(est) = focal_from_exif(&exif, width, height) else {
        return Ok(Value::Null);
    };
    let f = est.intrinsics.fx;
    let hfov_deg = 2.0 * (width as f64 / (2.0 * f)).atan().to_degrees();
    let (source, lens) = match &est.source {
        FocalSource::Table {
            model,
            camera,
            sensor_width_mm,
            zoom,
        } => (
            "table",
            json!({ "model": model, "camera": camera, "sensor_width_mm": sensor_width_mm, "zoom": zoom }),
        ),
        FocalSource::Equivalent35 => ("equivalent35", Value::Null),
    };
    Ok(json!({
        "focal_px": f,
        "hfov_deg": hfov_deg,
        "rel_sigma": est.rel_sigma,
        "source": source,
        "lens": lens,
        "note": est.note,
    }))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Point,
    Line,
    Polygon,
}

impl Kind {
    fn name(self) -> &'static str {
        match self {
            Kind::Point => "point",
            Kind::Line => "line",
            Kind::Polygon => "polygon",
        }
    }
}

type Coord = (f64, f64, Option<f64>);

fn coord(v: &Value) -> Option<Coord> {
    let a = v.as_array()?;
    Some((
        a.first()?.as_f64()?,
        a.get(1)?.as_f64()?,
        a.get(2).and_then(Value::as_f64),
    ))
}

fn coords(v: &Value) -> Vec<Coord> {
    v.as_array()
        .map(|a| a.iter().filter_map(coord).collect())
        .unwrap_or_default()
}

/// Features of a FeatureCollection, a Feature or a bare geometry, with their ids
/// (the feature's `id`, else its index).
fn geojson_features(v: &Value) -> Vec<(Value, &Value)> {
    match v["type"].as_str() {
        Some("FeatureCollection") => v["features"]
            .as_array()
            .into_iter()
            .flatten()
            .enumerate()
            .map(|(i, f)| (feature_id(f, i), &f["geometry"]))
            .collect(),
        Some("Feature") => vec![(feature_id(v, 0), &v["geometry"])],
        Some(_) => vec![(json!(0), v)],
        None => Vec::new(),
    }
}

fn feature_id(f: &Value, index: usize) -> Value {
    match &f["id"] {
        id @ (Value::String(_) | Value::Number(_)) => id.clone(),
        _ => json!(index),
    }
}

/// The parts of a geometry: single-vertex parts for points, lines for line
/// strings, closed rings for polygons.
fn geometry_parts(g: &Value) -> Option<(Kind, Vec<Vec<Coord>>)> {
    let c = &g["coordinates"];
    let list = |v: &Value| v.as_array().cloned().unwrap_or_default();
    let close = |mut r: Vec<Coord>| {
        if r.len() >= 3 && r.first() != r.last() {
            r.push(r[0]);
        }
        r
    };
    let (kind, parts): (Kind, Vec<Vec<Coord>>) = match g["type"].as_str()? {
        "Point" => (Kind::Point, coord(c).map(|p| vec![p]).into_iter().collect()),
        "MultiPoint" => (
            Kind::Point,
            coords(c).into_iter().map(|p| vec![p]).collect(),
        ),
        "LineString" => (Kind::Line, vec![coords(c)]),
        "MultiLineString" => (Kind::Line, list(c).iter().map(coords).collect()),
        "Polygon" => (
            Kind::Polygon,
            list(c).iter().map(|r| close(coords(r))).collect(),
        ),
        "MultiPolygon" => (
            Kind::Polygon,
            list(c)
                .iter()
                .flat_map(|p| list(p).iter().map(|r| close(coords(r))).collect::<Vec<_>>())
                .collect(),
        ),
        _ => return None,
    };
    let min = if kind == Kind::Point { 1 } else { 2 };
    Some((kind, parts.into_iter().filter(|p| p.len() >= min).collect()))
}

impl SourceConfig {
    fn encoding_or_default(&self) -> String {
        if self.encoding.is_empty() {
            "terrarium".into()
        } else {
            self.encoding.clone()
        }
    }
}
