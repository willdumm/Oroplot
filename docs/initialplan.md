# Terrain-Aware Outdoor Map App: Planning Document

*Working name: TBD · Draft 1 · November 2026*

## 1. Vision

This is an offline-first outdoor map app for hiking, ski touring and backcountry travel. A single elevation model drives several features: contour lines, slope-angle shading, terrain analysis, and two photo-based features. The photo features make it stand out:

1. **Trail-map georeferencing.** Photograph a trailhead map board and quickly pin it onto the real map, offline.
2. **Photo monoplotting.** Photograph a real landscape, such as a mountain slope. The app works out exactly where the camera was and which way it was pointing, using the elevation model. It can then draw your live position, a route or any other geometry directly onto the photo. The photo is never warped: map data is projected *into* the photo's perspective.

No consumer app combines these. PeakVisor and PeakFinder label peaks in photos. Research tools such as the WSL Monoplotting Tool, Pic2Map and Smapshot do monoplotting on the desktop. None of them projects a live position or route into your own photo, offline, on a phone.

## 2. Feature set

| Area | Feature | Notes |
|---|---|---|
| Map | 2D vector base map, MapLibre Native | Via MapLibre React Native v11 (new architecture, Expo config plugin) |
| Map | Hillshade, slope-angle shading | Generated from the DEM |
| Map | Contour lines | Generated on the device from the DEM; interval chosen by the user |
| Map | FAA sectionals / other raster charts (optional) | Pre-warped to EPSG:3857, shipped as PMTiles |
| Offline | Region downloads as single files | One PMTiles (or MBTiles) file per layer per region, *not* MapLibre's tile-by-tile offline regions |
| Offline | Storage shared across our apps | iOS App Group container; on Android, a shared folder through the Storage Access Framework, with a signature-protected ContentProvider as a later option |
| Photo | Trail-map georeferencing | Straighten the photo, add control points, fit a transform, overlay it on the map |
| Photo | Monoplotting | Estimate pose from sensors, refine it against the DEM, project geometry into the photo |
| 3D (later) | 3D terrain view | MapLibre GL JS in an Expo DOM component or WebView until MapLibre Native ships terrain |

## 3. Architecture

```
┌───────────────────────── Expo / React Native app ─────────────────────────┐
│  Screens (TS/React)                                                        │
│   ├─ Map screen ─────────────── @maplibre/maplibre-react-native (v11)      │
│   ├─ Trail-map georef screen ── photo view + MapLibre map, control-point UI│
│   └─ Photo monoplot screen ──── image view + react-native-skia overlay     │
│                                                                            │
│  expo-camera / expo-location / expo-sensors  (capture image + pose prior)  │
├────────────────────────────────────────────────────────────────────────────┤
│  Thin platform layer (Swift / Kotlin)                                      │
│   ├─ Tile interceptor: URLProtocol (iOS) / OkHttp interceptor (Android)    │
│   │    serves base/DEM tiles from local PMTiles and generates contour      │
│   │    MVT and slope-shading raster tiles on the fly                       │
│   └─ Shared-storage path resolution (App Group / SAF)                      │
├────────────────────────────────────────────────────────────────────────────┤
│  Rust core (one crate workspace, used everywhere)                          │
│   ├─ terrain     PMTiles reader, Terrarium/WebP decode, tile cache,        │
│   │              elevation sampling, ray casting                           │
│   ├─ tiles       contours (marching squares → MVT), slope/hillshade raster │
│   ├─ monoplot    camera model, horizon renderer, pose solver, projection   │
│   └─ georef      homography / affine / thin-plate-spline fitting           │
│  Bindings: uniffi-bindgen-react-native (TS + JSI Turbo Module),            │
│            UniFFI Swift/Kotlin (for the interceptor), WASM (later, GL JS)  │
└────────────────────────────────────────────────────────────────────────────┘
```

Design principles:

- **The Rust core owns the data.** Large buffers such as DEM tiles, generated tiles and depth maps stay in Rust. Only handles, small structs and final tile bytes cross the FFI boundary. Nothing large is serialized to JSON.
- **The map engine stays 2D.** The photo features don't need 3D rendering in MapLibre. They use the DEM directly.
- **There is one DEM source.** The same Mapterhorn PMTiles file feeds hillshade, slope shading, contours and monoplotting.

---

## 4. Task 1: the Rust monoplotting engine

### 4.1 Goal

Build a standalone, tested Rust library (plus a desktop CLI) that:

1. Loads terrain from **Mapterhorn PMTiles** archives.
2. Takes a **photo**, its **camera intrinsics**, and a **prior pose** (location and orientation from the phone's sensors, with uncertainties).
3. **Refines the pose** by aligning the terrain's skyline and ridgelines with the photo, optionally helped by **user-supplied correspondences** (a photo pixel matched to a map or model point).
4. **Projects geometry into the photo**: points, lines and polygons in geographic coordinates become pixel coordinates, with each part marked visible or occluded by terrain. It also supports the inverse: a photo pixel becomes a ground coordinate.

This task does not include the mobile UI, the app integration or the trail-map georeferencing (see the roadmap). The engine should be usable on its own from the CLI on desktop.

### 4.2 Terrain input: Mapterhorn

- **Format:** PMTiles archives, Terrarium-encoded, WebP, **512×512 px** tiles, Web Mercator.
- **Coverage:**
  - `planet.pmtiles`: global, **z0–z12**, mostly Copernicus GLO-30 (~30 m).
  - Regional archives named `{z}-{x}-{y}.pmtiles` (for example `6-33-22.pmtiles`): high-resolution national data at **z13–z17** where available.
  - Archives can be cut with `pmtiles extract` and combined with `pmtiles merge`.
- **Decoding:** `elevation_m = (R * 256 + G + B / 256) - 32768`.
- **Vertical datum:** Copernicus heights are orthometric (EGM2008). National sources vary. Phone GPS altitude may be ellipsoidal or mean-sea-level depending on the platform API (iOS `altitude` vs `ellipsoidalAltitude`). The engine takes an explicit datum flag and includes a small embedded geoid grid (EGM2008 at a coarse resolution) for conversion. **Verify the datum per Mapterhorn source.**
- **Level of detail:** Sample at a zoom that matches distance from the camera. Use the highest available zoom nearby (within ~2 km), z12–z13 at middle distances, and z10–z11 beyond ~20 km. This keeps memory bounded when the horizon is 100 km away.
- **Attribution:** carry Mapterhorn's attribution through to any exported image.

### 4.3 Inputs

```rust
pub struct PhotoInput {
    pub width: u32,
    pub height: u32,
    /// Optional: pixels (or a downscaled copy) for automatic skyline detection.
    pub image: Option<ImageRef>,
    /// Optional: sky mask from an external segmenter (platform ML), same size or scaled.
    pub sky_mask: Option<MaskRef>,
}

pub struct Intrinsics {
    pub fx: f64, pub fy: f64, pub cx: f64, pub cy: f64,
    pub distortion: Distortion,         // Brown–Conrady k1, k2, p1, p2, (k3)
    pub refine_focal: bool,             // allow small focal refinement if EXIF-derived
}

pub struct PosePrior {
    pub lat: f64, pub lon: f64,
    pub alt: Option<f64>,               // None → DEM height + eye height
    pub alt_datum: VerticalDatum,
    pub yaw_deg: f64, pub pitch_deg: f64, pub roll_deg: f64,
    pub sigma: PoseSigma,               // horizontal m, vertical m, yaw/pitch/roll deg
}

pub enum Correspondence {
    /// User tapped a pixel and a point on the map (elevation from the DEM).
    PixelToLonLat { px: [f64; 2], lon: f64, lat: f64 },
    /// User tapped a pixel and a known feature (peak, hut) with known elevation.
    PixelToLonLatAlt { px: [f64; 2], lon: f64, lat: f64, alt: f64 },
    /// User aligned a pixel with a point on the rendered model overlay.
    PixelToModelPixel { photo_px: [f64; 2], model_px: [f64; 2], model_pose_id: u64 },
}
```

Intrinsics come from `AVCameraCalibrationData` on iOS, `CameraCharacteristics` on Android, or EXIF (35 mm-equivalent focal length as a fallback). Only main-lens photos are supported at first; ultra-wide lenses need a full distortion model.

### 4.4 Outputs (proposed)

The exact output form is still open (see §4.10). The proposal is a layered API, where the app picks what it needs:

1. **The refined camera** (the core output):
   ```rust
   pub struct SolvedCamera {
       pub pose: Pose,                  // ECEF position + orientation
       pub intrinsics: Intrinsics,      // possibly refined focal length
       pub covariance: [[f64; 6]; 6],   // pose uncertainty
       pub quality: SolveQuality,       // residuals, inlier counts, skyline match score
   }
   ```
2. **A projection API**, so the app draws the overlay itself. This is the recommended primary path: the app renders with Skia and keeps full styling control.
   - `project_points(&cam, &[LonLatAlt]) -> Vec<Projected>`, where each result has a pixel position, depth, a visible/occluded/behind-camera flag, and an uncertainty in pixels.
   - `project_lines(&cam, &[LineString], drape: bool) -> Vec<ScreenPolyline>`. The engine densifies the line, drapes 2D geometry onto the DEM, clips it to the view, and splits it into visible and occluded runs.
   - `project_polygons(...)` works the same way, returning visible fill rings.
   - `unproject(&cam, px) -> Option<LonLatAlt>` casts a ray from the pixel to the terrain.
3. **Rendered model layers aligned to the photo** (optional, for alignment UI, debugging and export):
   - The terrain skyline and ridgeline polylines (pixel space).
   - A low-resolution depth map and a hillshade or contour overlay as RGBA, for the "line up the model with the photo" UI.
   - Burn-in export: the photo with the geometry drawn on it, as a PNG or JPEG, for sharing.

### 4.5 Coordinate conventions

- Geographic input is WGS84 longitude, latitude and height (with an explicit datum).
- Internally, positions are in **ECEF**, so Earth curvature is handled exactly. The solver and renderer work in **local ENU** centered on the prior position.
- The camera frame uses the OpenCV convention: x right, y down, z forward. Yaw is measured clockwise from true north. Convert magnetic heading to true north with a declination model (WMM) on the app side or in the engine.
- **Atmospheric refraction:** apply a refraction coefficient (default k = 0.13) to distant terrain. It matters beyond about 10 km.

### 4.6 Pipeline

**Stage A: terrain access (`terrain` crate)**
- PMTiles reader (`pmtiles` crate), WebP decode (`image-webp`) and Terrarium decode into `f32` grids.
- An LRU tile cache with a memory budget. Decoded tiles keep a one-pixel border borrowed from their neighbors.
- `elevation(lon, lat)` with bilinear interpolation, and `ray_cast(origin, dir) -> Option<Hit>` using adaptive step marching with a final bisection step.

**Stage B: horizon renderer**
- For each image column (or each azimuth bin), march outward along the ray's ground track. Track the maximum elevation angle; that gives the **skyline**. Depth jumps along the way give **ridgelines**.
- This costs about O(columns × samples), uses level of detail by distance, and runs in parallel per column with `rayon`.
- Outputs are skyline and ridgeline polylines plus a low-resolution depth map, which is reused for occlusion tests in projection.

**Stage C: photo feature extraction**
- Skyline detection works in this order of preference:
  1. A sky mask supplied by the app (platform ML segmentation).
  2. A built-in fallback: blue/brightness heuristics plus a vertical gradient, then dynamic programming per column for a continuous curve.
- Edge and ridge features are optional (Canny or a structured edge map) and matched against the rendered ridgelines.
- This stage is pluggable. The solver consumes curves and points, not pixels.

**Stage D: pose solve**
- **Parameters:** yaw, pitch, roll, an east/north/up offset, and optionally a focal scale.
- **Cost terms:**
  - The **skyline term**: a robust (Huber or Cauchy) distance between the photo skyline and the rendered skyline, per column.
  - The **correspondence term**: reprojection error for the user's control points.
  - The **prior term**: a Mahalanobis distance to the sensor pose, scaled by the stated uncertainties.
- **Initialization:**
  - Without control points, do a coarse global search over yaw (±25°) and pitch (±5°). Use 1D cross-correlation of the skyline elevation-angle profiles against a 360° horizon panorama rendered once from the prior position. This is cheap and robust.
  - With ≥3 control points, use P3P or EPnP with RANSAC.
- **Refinement:** Levenberg–Marquardt (`levenberg-marquardt` crate, `nalgebra`). Re-render the skyline only when the position has moved more than a threshold.
- **Observability:** a distant skyline pins down orientation well but position only weakly. Position mostly comes from GPS plus control points or nearby ridgelines. The engine reports this through the covariance.

**Stage E: projection and overlay**
- Densify geometry, drape it onto the DEM where needed, transform it to camera space, and apply the distortion model.
- Test occlusion against the depth map, with an exact ray cast near edges.
- Propagate pose covariance into per-vertex pixel uncertainty (for "± N px" display, or to fade low-confidence overlays).

### 4.7 Interactive alignment (user-assisted mode)

The engine supports an iterative loop for the UI:

1. Solve from the sensor prior (plus the skyline if available) and return the camera and a rendered model overlay.
2. The user drags or pins correspondences: a photo pixel to a map point, or a photo pixel to a point on the model overlay.
3. `refine(&mut session, new_correspondences)` re-solves incrementally. **Target: under 100 ms**, so the overlay follows the user's finger.
4. Repeat until it looks right. The camera can be saved with the photo (sidecar JSON or XMP).

A `Session` object holds the terrain cache, the horizon panorama and the last solution, so refinement steps are cheap.

### 4.8 Crate layout

```
terrain-core/                 (cargo workspace)
├─ crates/terrain/            PMTiles, decode, cache, sampling, ray cast
├─ crates/monoplot/           camera, renderer, features, solver, projection
├─ crates/geo-util/           ECEF/ENU, geoid grid, refraction, WMM hook
├─ crates/monoplot-cli/       desktop dev tool (debug overlays, batch eval)
├─ crates/ffi/                UniFFI exports (RN via uniffi-bindgen-react-native,
│                             Swift/Kotlin for the platform layer)
└─ testdata/                  small PMTiles extracts + photos with ground-truth poses
```

Main dependencies: `pmtiles`, `image-webp`, `nalgebra`, `levenberg-marquardt`, `rayon`, `lru`, `serde`, `uniffi`, `image` (CLI only), and optionally `imageproc` for the fallback edge detection.

### 4.9 Milestones

| # | Milestone | Done when |
|---|---|---|
| M1 | Terrain access | Reads Mapterhorn planet and regional archives; `elevation()` matches reference points to within the DEM's stated accuracy; ray cast is tested against synthetic terrain |
| M2 | Camera and projection | Pinhole plus distortion, round-trip tests; projects points and lines with occlusion against a known pose; CLI draws the overlay on a photo |
| M3 | Horizon renderer | Skyline and ridgelines from a known pose visually match real photos; 360° panorama in under 300 ms on a laptop |
| M4 | Correspondence-only solve | Pose from ≥3 user points (PnP plus LM); median reprojection error under 3 px on the test set |
| M5 | Automatic skyline solve | Corrects ±20° heading and ±5° pitch errors to within 0.3° on the test set, with no user input, from a sky mask or the fallback detector |
| M6 | Interactive session API | Incremental refine in under 100 ms; covariance and quality outputs; export with the geometry burned in |
| M7 | FFI and mobile builds | UniFFI bindings; builds for `aarch64-apple-ios`, `aarch64-apple-ios-sim`, `aarch64-linux-android` and `x86_64-linux-android`; benchmarked on a mid-range Android phone |

**Performance budgets (mid-range phone):** full automatic solve under 1 s; incremental refine under 100 ms; projecting 5,000 vertices under 5 ms; peak memory under 150 MB.

### 4.10 Open questions

1. **Output shape.** Should the overlay be screen-space vectors drawn by the app (proposed default), a rendered RGBA layer from Rust, or both? This affects styling, label placement and export.
2. **Sky segmentation.** Which on-device model, and should it run in Rust (with `tract` or `ort`) or in platform ML (Core ML / LiteRT) with only the mask passed in? The default is platform ML plus a mask input.
3. **Focal refinement.** Is EXIF focal length reliable enough across devices, or should focal be a free parameter by default?
4. **Vertical datum.** Confirm the datum for each Mapterhorn source, and choose the geoid grid resolution against its size in the binary.
5. **Photos taken elsewhere.** Should the engine support photos without a GPS prior (historic photos, photos from others)? That needs a position search, not just refinement.
6. **Saved format.** Store the camera with the photo (XMP? sidecar JSON?) so overlays can be re-projected later, for example a live position tomorrow.

### 4.11 Test data and evaluation

- **Synthetic tests:** render a skyline from a known pose, perturb the pose, and check that the solver recovers it. These run in CI with no photos.
- **Real photos:** collect 50–100 phone photos with ground-truth poses. Get the ground truth from summits and benchmarks with surveyed coordinates, plus careful manual control-point solves. Include the Swiss Alps (Mapterhorn z17 coverage) and a US range (z12 / 3DEP-derived where available) to cover both high- and low-resolution DEMs.
- **Metrics:** heading, pitch and roll error; reprojection error of held-out control points; position error of draped route lines; solve time.

### 4.12 Risks

| Risk | Mitigation |
|---|---|
| Compass errors larger than the search window | Widen the yaw search to 360° when the skyline is distinctive; ask for one control point otherwise |
| Flat or featureless horizon (forest, fog, clouds) | Fall back to control points; report low confidence; detect cloud-covered skylines in the sky mask |
| DEM too coarse for nearby terrain | Level of detail by distance; warn when key geometry is within the DEM's resolution limits |
| Foreground objects (trees, people) breaking the skyline | Robust loss, and drop columns where the skyline jumps |
| Cross-compiling and EAS build friction | Build Rust binaries in CI as prebuilt artifacts; keep the FFI surface small |

---

## 5. Roadmap after Task 1

1. **Terrain module in the app.** Bind the Rust core via uniffi-bindgen-react-native in an Expo dev build. Add the tile interceptor (Swift/Kotlin) that serves PMTiles from local storage.
2. **Map and offline regions.** MapLibre React Native map; per-region downloads as single PMTiles files (base, DEM, overlays); a region manager with a SQLite manifest; downloads written atomically (temporary file, then rename).
3. **Derived layers.** Contour MVT and slope-shading raster tiles generated on the fly by the interceptor from the DEM; contour interval chosen by the user; bilinear upsampling past the DEM's native resolution.
4. **Trail-map georeferencing.** Capture (document scanner for straightening), split-screen control-point UI, affine or thin-plate-spline fit in Rust, MapLibre image source overlay, saved georeferenced maps.
5. **Monoplot UI.** Capture with a pose snapshot; automatic solve; alignment UI (drag control points, overlay opacity); live GPS and route projection with a Skia overlay; export.
6. **Shared storage across our apps.** iOS App Group container; Android shared folder through SAF, with a signature-protected ContentProvider evaluated later.
7. **3D view (optional).** MapLibre GL JS (terrain and globe) in an Expo DOM component, reading the same local PMTiles files, with the Rust core compiled to WASM for derived layers. Revisit when MapLibre Native's terrain and globe work stabilizes.
8. **Aviation charts (optional).** FAA sectional pipeline: clip collars, `gdalwarp` to EPSG:3857, tile to PMTiles, publish every 56 days.

## 6. References

Grouped by the phase they matter for. Entries were checked in November 2026. Software projects note what to take from them.

### 6.1 Task 1: monoplotting engine

**Research papers (pose from photo plus DEM)**

- **Baatz, Saurer, Köser, Pollefeys: *Large Scale Visual Geo-Localization of Images in Mountainous Terrain*.** ECCV 2012, LNCS 7573, pp. 517–530. doi:10.1007/978-3-642-33709-3_37. Skyline/contour matching against a DEM, validated across Switzerland. The core reference for the automatic skyline solve (§4.6, stage D).
- **Saurer, Baatz, Köser, Ladický, Pollefeys: *Image Based Geo-localization in the Alps*.** IJCV 116:213–225 (2016). doi:10.1007/s11263-015-0830-0. Journal extension of the above, with more than 1,000 query images with ground-truth position.
- **Baboud, Čadík, Eisemann, Seidel: *Automatic photo-to-terrain alignment for the annotation of mountain pictures*.** CVPR 2011, pp. 41–48. An early paper on orientation from known position, the closest match to our "refine from sensor prior" case.
- **Brejcha, Lukáč, Hold-Geoffroy, Wang, Čadík: *LandscapeAR: Large Scale Outdoor Augmented Reality by Matching Photographs with Terrain Models Using Learned Descriptors*.** ECCV 2020, LNCS 12374, pp. 295–312. doi:10.1007/978-3-030-58526-6_18. Runs on a mobile device, and its demo renders contours, roads and trails into photos using the estimated pose, which is essentially our output. Code: https://github.com/brejchajan/LandscapeAR (check its license before reusing anything).
- **Brejcha, Čadík: *Camera orientation estimation in natural scenes using semantic cues*.** 3DV 2018, pp. 208–217. doi:10.1109/3DV.2018.00033. Relevant to using sky/terrain segmentation for orientation.
- **Golparvar, Wang: *AI-supported Framework of Semi-Automatic Monoplotting for Monocular Oblique Visual Data Analysis*.** arXiv:2111.14021 (2021). https://arxiv.org/abs/2111.14021. Automatic keypoints plus DEM control points plus optimization plus ray tracing.

**Monoplotting tools (manual or semi-automatic georeferencing)**

- **WSL Monoplotting Tool**: https://www.wsl.ch/en/services-produkte/monoplotting-tool/. Paper: Bozzini, Conedera, Krebs, *A new monoplotting tool to extract georeferenced vector data and orthorectified raster data from oblique non-metric photographs*, International Journal of Heritage in the Digital Era (2012). The reference workflow for control-point pose plus drawing DEM contours onto photos.
- **Pic2Map** (QGIS plugin, EPFL): https://github.com/tproduit/pic2map. Based on Produit & Tuia, *An open tool to register landscape oblique images and generate their synthetic models*, OGRS 2012; see also Produit, *Registration of single landscape photographs with 3D landscape models*, EPFL thesis (2015). Open code for the pose solve and synthetic-view rendering.
- **Smapshot** (HEIG-VD): web-based crowdsourced georeferencing. Volunteers click at least 6 correspondences between a historic photo and a 3D globe. Paper: Blanc, Produit, Ingensand, *A semi-automatic tool to georeference historical landscape images*, PeerJ Preprints 6:e27204 (2018), doi:10.7287/peerj.preprints.27204v1. Useful for control-point UX and validation thresholds.

**Datasets**

- **GeoPose3K** (Brejcha & Čadík, *Image and Vision Computing* 66:1–14, 2017, doi:10.1016/j.imavis.2017.05.009): https://cphoto.fit.vutbr.cz/geoPose3K/. More than 3,000 mountain photos with precise camera position and orientation, plus synthetic depth and semantic labels. **Use for M4–M5 evaluation** before collecting our own photos. License: check the dataset terms (the paper manuscript is CC-BY-NC-ND).

**Consumer apps (UX reference)**

- **PeakVisor**: https://peakvisor.com. Photo import aligns a 3D panorama to a GPS-tagged photo with manual move, rotate and zoom adjustment; its web viewer can trace a photo point onto the map. The closest consumer UX to our alignment screen.
- **PeakFinder**: https://www.peakfinder.com. Live AR peak labeling.

**Libraries**

- **OpenCV `solvePnP` docs**: https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html. Reference implementations (P3P, AP3P, EPnP, SQPnP, iterative LM) to validate our Rust solver against in tests.
- **`pmtiles` crate** (Stadia Maps): https://github.com/stadiamaps/pmtiles-rs. PMTiles v3 reader. Note that local-file reading is async (Tokio mmap) in current releases; decide whether to use it as is or wrap a small sync reader for the FFI/interceptor path.
- **`nalgebra`, `levenberg-marquardt`, `rayon`, `image-webp`**: math, solver, parallelism and WebP decoding (see §4.8).

### 6.2 Terrain data and derived layers

- **Mapterhorn**: https://mapterhorn.com. Data at https://download.mapterhorn.com: `planet.pmtiles` (z0–12) plus regional `{z}-{x}-{y}.pmtiles` (z13–17). Terrarium/WebP, 512 px tiles. Merging guide: Protomaps blog, *PMTiles merge* (https://protomaps.com/blog/pmtiles-merge-part-1/).
- **PMTiles spec and CLI** (`extract`, `merge`, `convert`): https://github.com/protomaps/PMTiles
- **`contour` crate** (contour-rs): https://github.com/mthh/contour-rs. Marching squares (ported from d3-contour) producing isolines, contour polygons and isobands as `geo-types` geometries. The planned contour generator for MapLibre's Martin tile server also intends to use this crate.
- **`geozero`** (georust): https://github.com/georust/geozero. Geometry conversion including MVT encoding, for the on-the-fly contour tiles.
- **maplibre-contour** (onthegomap): https://github.com/onthegomap/maplibre-contour. Generates contour vector tiles from raster-dem tiles in GL JS, fetching neighbor tiles so lines are continuous. The reference design for our interceptor-based contour tiles.
- **contour-generator**: https://github.com/TechIdiots-LLC/contour-generator. Command-line generation of contour MVT pyramids from a DEM in PMTiles, using maplibre-contour. Handy for pre-built contour tiles and for comparison tests.

### 6.3 App platform

- **MapLibre React Native v11**: https://maplibre.org/maplibre-react-native/. New architecture only; Expo config plugin.
- **uniffi-bindgen-react-native**: https://jhugman.github.io/uniffi-bindgen-react-native/. Rust to TypeScript plus JSI Turbo Module (and WASM). Announcement: https://hacks.mozilla.org/2024/12/introducing-uniffi-for-react-native-rust-powered-turbo-modules/
- **MapLibre Native terrain/globe status**: Terrain3D roadmap https://maplibre.org/roadmap/maplibre-native/terrain3d; globe pre-releases at https://github.com/maplibre/maplibre-native/releases.

### 6.4 Comparable open-source apps

- **Alpi Maps**: https://github.com/Akylas/alpimaps. Offline hiking app (Carto Mobile SDK) using DEM files for hillshade, slope and elevation queries, plus `contours.mbtiles`. The data layout closest to ours.
- **CoMapeo Mobile** (Digital Democracy): https://github.com/digidem/comapeo-mobile. Offline-first React Native mapping app. See also **comapeo-map-server** (https://github.com/digidem/comapeo-map-server), an embedded tile server that serves offline MapLibre maps from zip-based Styled Map Package files. A reference for offline packaging in React Native.
- **Organic Maps**: https://github.com/organicmaps/organicmaps · **CoMaps** (community fork): https://codeberg.org/comaps/comaps. Per-region offline downloads with contours.
- **OsmAnd**: https://github.com/osmandapp/OsmAnd. Contours, hillshade and slope as separate optional downloads.
- **Trekarta**: https://github.com/andreynovikov/trekarta. Android, VTM engine.

### 6.5 Aviation charts (optional phase)

- **Avare** (Apps4Av): https://github.com/apps4av/avare. Open-source Android EFB that ships FAA charts adapted for mobile. Note: the legacy Avare app was scheduled to leave the Play Store on Oct 1, 2026, superseded by **AvareX** (multi-platform). The source stays on GitHub as a reference for the FAA chart pipeline.
