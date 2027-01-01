# Web demo: engine worker protocol

The page (`static/app.js`) talks to a module Web Worker (`static/worker.js`)
that owns the WASM engine (`terrain-core/crates/engine`, wrapped by `monoplot-wasm`) and fetches
DEM tiles from Mapterhorn
(`https://download.mapterhorn.com/planet.pmtiles`, Terrarium WebP, z ≤ 12).
The photo never leaves the browser.

## Messages

Request: `{id, op, args}`. Responses:
- progress (zero or more): `{id, progress: "fetching 120 terrain tiles"}`
- final: `{id, ok: true, result}` or `{id, ok: false, error: "message"}`

The worker handles one request at a time, in order.

## Camera JSON

```
{lon, lat, alt, yaw, pitch, roll, hfov_deg, width, height, lens?, refraction_k?}
```
Degrees throughout. `yaw` is the compass bearing of the optical axis (0 = N,
90 = E). `pitch` > 0 looks up, and `roll` > 0 is clockwise as seen by the photographer.
`alt` is metres in the DEM datum. `width`/`height` are the **working image
size** in pixels (the photo downscaled so its longer side is ≤ 1024). With `hfov_deg` alone, the
principal point is the image centre and there is no distortion. `lens` (optional) replaces it with a
full lens, as in the oriented photo file: `{model, params, width, height}`, a COLMAP model
(`SIMPLE_PINHOLE`, `PINHOLE`, `SIMPLE_RADIAL`, `RADIAL`, `OPENCV`, or `FULL_OPENCV` with k4 to k6
zero; others are an error) with its parameters for an image of that size, of which the working
image is a resized copy. `solve` then returns the `lens` too, at the working size. The clip and pair
solves take a focal length only. `refraction_k` (optional) is the bending of light in the air, 0.13 when left out. All pixel
coordinates in this protocol are working-image pixels, origin at the top left, y down.

## Ops

- `init {sources?}` → `{max_zoom, sources: [{name, ok, error?, min_zoom,
  max_zoom}]}`: loads the WASM module and opens the DEM sources (the default list
  below if `sources` is omitted).
- `set_sources {sources}` → same result as `init`: replaces the DEM source list,
  dropping cached tiles from sources that are no longer listed.

### DEM sources

`sources` is an ordered list in priority order; the first source with a tile
wins, and coarser zooms fill gaps. Each entry is:
```
{name, kind: "pmtiles-url" | "pmtiles-file" | "xyz" | "mapterhorn-regional",
 url?,          // pmtiles-url: archive URL; xyz: template with {z}/{x}/{y}
 file?,         // pmtiles-file: a File object (structured-cloned to the worker)
 encoding: "terrarium" | "mapbox",   // RGB height encoding
 min_zoom?, max_zoom?,               // xyz: required; pmtiles: from the header
 tile_size?,    // xyz only: 256 or 512 (pmtiles: from the first tile)
 enabled: bool}
```
- Images may be WebP or PNG. Both 256 px and 512 px tiles are accepted; the
  engine adapts 256 px sources to its 512 px grid (a 512 px tile at z is
  stitched from four 256 px tiles at z+1).
- Mapbox Terrain-RGB: h = −10000 + (R·65536 + G·256 + B)·0.1. Terrarium:
  h = R·256 + G + B/256 − 32768.
- `mapterhorn-regional` is the built-in source of Mapterhorn's per-z6
  archives (`https://download.mapterhorn.com/6-{x}-{y}.pmtiles`, z13+), capped
  at the engine's fine-zoom limit.
- Default list: `[mapterhorn-regional, pmtiles-url planet.pmtiles]`, both
  Terrarium.
- Errors opening a source are reported per source; the remaining sources are
  still used. `solve`, `clip_register` and `pair_register` first try the failed sources again; if
  one now opens, their result carries the new report as `sources` (same form as
  the `init` result).
- `elevation {lon, lat}` → `{elev}` (`null` outside the DEM).
- `detect {width, height, rgba: ArrayBuffer, hints?}` (rgba transferred) →
  `{rows: Array<number|null>, uncertain, diffuse_share}`: one sky/terrain
  boundary row per column (null = no skyline in that column). `hints`: optional
  per-column rows (null = none) from a user stroke roughly along the skyline; the
  boundary stays within 4% of the image height of each hint, and the whole width
  is searched again (hints steer the other columns too). `diffuse_share`: share
  of detected columns without a clear boundary; `uncertain` when it exceeds 0.5
  (haze or cloud: ask the user to guide or erase).
- `lens_focal {width, height, lens_model?, focal_mm?, f35?, digital_zoom?,
  frame_w?, frame_h?}` (EXIF `LensModel`, `FocalLength`,
  `FocalLengthIn35mmFormat`, `DigitalZoomRatio`, `ExifImageWidth/Height`) →
  `null` (no focal in the EXIF) or `{focal_px, hfov_deg, rel_sigma, source:
  "table"|"equivalent35", lens: {model, camera, sensor_width_mm, zoom}|null,
  note}`. `table` = lens focal over the sensor width of a known phone camera
  (`monoplot/data/lens_sensors.json`), used when it agrees with the 35 mm
  equivalent within 6%; else the 35 mm equivalent (diagonal convention).
- `photo_motion {width, height, maker_note?, acceleration?, taken?, taken_fraction?, taken_zone?,
  gps_date?, gps_time?, gps_error_m?}` → `{down, gps_age_s, gps_error_m}`, each null when unknown:
  what solves from motion take from a photo. `width`, `height`: the upright image. `maker_note`: its
  bytes (Apple's holds the phone's acceleration), or `acceleration` as read from it. `taken…`: the EXIF
  `DateTimeOriginal`, `SubSecTimeOriginal`, `OffsetTimeOriginal`; `gps_date`, `gps_time` (`[h, m, s]`)
  the GPS stamps. `down`: in the image's camera axes (x right, y down, z forward).
- `pair_track {photos: [shot, shot]}` → null without both fixes, else `{metres, error_m, range: [min,
  max], limit}`: the distance between two photos by their GPS, plausible within `range`; `limit`:
  the longest way possible in the time between, where GPS says more. A `shot` is what a photo's
  metadata says: `{gps: {lon, lat}, alt, taken_s, model}` with `photo_motion`'s result; any may be null.
- `pair_focals {photos: [{width, height, hfov_deg, lens}, …]}` → `[first, second]` for `pair_solve`.
  `lens` as for `lens_focal`. One lens has the first's `hfov_deg` in both photos; the second's may be null.
- `click_sigma {m_per_px}` → σ (m) of a point clicked on a map, for a control point's `map_sigma_m`.
- `undulation {lon, lat}` → metres to subtract from a height above the WGS84 ellipsoid for one above
  the sea (EGM2008, half-degree grid). In the phone engine only; the web build leaves the grid out.
- The oriented photo file (`app/docs/oriented-photo-format.md`). `photo` is its JSON, and each answer is a new one; nothing is changed in place.
  - `photo_read {text}` → `photo`, or an error that says why this file can't be used.
  - `photo_camera {photo, version}` → camera of that version, or of the current one, at the photo's full size.
    For the working image, set `width` and `height` to its size and leave the `lens` as it is.
  - `photo_add_version {photo, camera, lens_source, undulation_m, version: {id, by, at, note, method, solver, evidence, ignored, quality}, evidence: {id: …}}`
    → `photo` with the version as the current one. `camera` as an operation returned it. `parents` defaults to the version that was current.
    Without the geoid grid, `undulation_m` is required.
  - `photo_merge {photo, other}` → `{photo, added: [ids]}`: the other copy's versions and evidence added to this one.
  - `photo_thin {photo, versions: [ids]}` → `photo` with only these versions and the current one, and only the evidence they use.
  - `photo_publish {photo, history, file, sha256}` → the copy for strangers. `file` and its hash are the photo without its metadata; leave both out for a copy without the photo.
- A clip (a short video from a moving camera), one at a time, in this order:
  - `clip_start {}` → `null`: drops the last clip.
  - `clip_frame {width, height, grey: ArrayBuffer}` (grey transferred: 8-bit, row-major,
    upright) → the number of frames so far. Every frame, in display order; wait for each
    result, so that frames do not pile up.
  - `clip_solve {focal_px}` (at the frames' size) → the bundle adjustment's report
    (`{rms_px, frames, tracks_used, …}`). Ends the clip; may be repeated with another focal.
  - `clip_register {lon, lat, alt?, gps?, gps_age_s?, radius?, duration, speed: [min, max], gravity?}` →
    `{camera, solutions: [{cost, yaw, speed_m_s, offset_from_prior_m}, …], verdict}`, best first.
    `camera` is that of the middle frame (index `frames >> 1`) at the frames' size.
    `gps` (`{lon, lat}`), `gps_age_s`: the clip's own fix and its age, which counts only while
    `lon`, `lat` are still that fix; `radius`: how far from the position to search, in m
    (default 3000, also for 0; the way moved in the fix's age is added); `duration`: from the first to the last frame, in s;
    `speed` in m/s; `gravity`: "down" in the middle frame's camera axes (x right, y down,
    z forward); with it, the search over headings is the FFT one.
- Two photos of one scene from different places, one pair at a time, in this order:
  - `pair_start {}` → `null`: drops the last pair.
  - `pair_photo {width, height, grey: ArrayBuffer}` (grey transferred: 8-bit, row-major,
    upright, at most 1600 px a side) → its number of features. Twice; the first photo's
    camera is the one solved.
  - `pair_solve {focal_px: [first, second]}` (each at its photo's size) → `{matches, used,
    rms_px}`. An error says why the pair cannot be used: too few matching features, no common
    camera movement, or taken from the same place. May be repeated with other focals.
  - `pair_register {lon, lat, alt?, altitude?, radius?, distance: [min, max], photos?: [shot, shot]}` →
    `{camera, solutions: [{cost, yaw, baseline_m, offset_from_prior_m, …}, …], verdict}`, best
    first. `lon`, `lat`: where the first photo is taken to be from; its error is the fix's while it is
    still that photo's fix, else 100 m, and the search reaches four times that (at least `radius`,
    500 to 3000 m). The direction to the second photo comes from the `photos`' fixes (`shot` as for
    `pair_track`) if they are further apart than their errors. `distance` between them in m;
    `altitude`: as in `solve` ("ground" holds the cameras near standing height).
  - Both registrations' `verdict` is `{low, code}`: `ok`, or with `low` true `rival_heading` (`yaw`: a
    heading that fits almost as well), `poor_fit`, or `range_end` (the speed or distance is at an end
    of its range, so the terrain did not determine it).
- `solve {prior, skyline_rows, control, yaw_search_deg}` → `{camera, verdict, misfit_px,
  inliers, ms}`
  - `prior`: a Camera JSON whose `alt` may be `null` (= ground + 1.6 m) and
    whose `yaw` may be `null` (= unknown heading: search the full 360°).
  - `skyline_rows`: the skyline's row per column as from `detect`, less what the user erased. With
    fewer than 20 points in it (it uses every 4th column), fewer than 3 control points and no ridges,
    the error is "too little skyline to solve". In its place, `skyline`: chosen points `[[x, y], …]`;
    a column's middle is at x + 0.5.
  - `refine` (optional): the prior was set by hand, so search 5° around its heading and pitch on the
    ground, and for its position only with 3 or more control points or ridges. Search arguments
    that are given take precedence.
  - `verdict`: `{low, code}`, whether to trust the result: `ok`, or with `low` true `ridges_off`
    (`ridges`: indices of hints that miss their stroke, usually the wrong ridge), `ridges_unsettled`,
    `points_missed` (`points`: `[{index, px, sigma_px}]` far beyond their σ, `px` null behind the
    camera) or `loose` (misfit over 8 px, or under half the points kept). The wording is the app's.
  - `control`: `[{px: [x, y], lon, lat, alt: number|null, map_sigma_m?, map_ellipse?}]` (may be
    empty; a null `alt` means on the ground). `map_sigma_m` (optional, default 0 = exact) is the
    σ (m, per horizontal axis) of the map position; the page derives it from the zoom of the
    map click (or the distance of a 3D-view click). It downweights near points, whose image
    moves most with a map error. `map_ellipse` (optional):
    `{sigma_along_m, sigma_across_m, bearing_deg}` (bearing clockwise from north), an elongated
    map uncertainty in place of `map_sigma_m`, e.g. for a point sampled along a ridge.
  - `ridges` (optional): near-ridge hints, `[{ridge: [[lon, lat, alt], …], stroke: [[x, y], …]}]`:
    a ridge line from `render` (its `world` points) dragged onto the edge the photo shows
    (`stroke`, a pixel polyline along it). The solve pairs the stroke with the ridge by image
    column (a point every 40 px, map σ 300 m along the ridge and 10 m across it), solves,
    re-projects the ridge at the solution and pairs and solves again, until the camera
    moves < 3 m (at most 20 rounds, then the best-fitting one is returned); a stroke left
    with hardly a column in common with its ridge is paired as if slid back over it. The first pairing is at `ridge_camera` (optional Camera JSON:
    the pose the ridges are shown at), else at the prior. Ridge hints make
    `"auto"` use the control-point solve, held on the ground unless the height is known
    (prior `alt`) or searched. The result's `ridge_points` (`[{px, lon, lat, alt}]`) are the
    pairs of the returned round, for drawing, and `ridge_fits` (null without hints) is
    `{converged, rounds, hints: [{samples, paired, rms_px}]}`: per hint, its stroke samples,
    those with the ridge in their column at the solution, and their RMS vertical distance from it.
  - `yaw_search_deg`: half-width of the heading search around the prior yaw.
  - `pitch_search_deg` (optional, default 35, max 60): half-width of the pitch search around
    the prior pitch. The page cannot know how far up a photo looks, so it sends pitch 0.
  - `altitude` (optional, default `"auto"`): `"ground"` keeps the camera at the prior
    height, `"search"` searches its height above the ground (1.6 m to 8 km), `"auto"`
    searches when the prior `alt` is at least 50 m above the ground. The result carries
    `agl_m` (height above the ground below the camera) and `height_searched`.
  - `location_radius_m` (optional, default 0 = off, max 5000): searches the camera position
    within this radius of the prior (a hexagonal grid of 61 positions, the best few
    polished), at a held height above the ground or, with the height searched, from 1.6,
    40, 300 and 1500 m. The result carries `location_searched` and `moved_m` (horizontal
    distance from the prior). Slow: tens of seconds, a few minutes with the height searched.
    A narrow view of a distant skyline leaves the position across the view loose (a
    sideways step and a turn fit about as well); control points pin it down.
  - `solver` (optional, default `"auto"`): which solve runs. With 3 or more control points,
    or 2 with a skyline and a height (a prior `alt`, or the ground), `"auto"` uses the
    control-point solve: the points place the camera without the prior position, up to 5 km
    (or `location_radius_m`) from it, and it replaces the height and location searches. With
    1 or 2 points, a skyline and `location_radius_m`, `"auto"` runs the point search
    instead: the points are in the location search from the start, and the height is
    searched unless given (docs/methods.md §5). With 2 points and `altitude: "search"` but
    no radius, the height search is run; the result carries `places` (up to 3
    distinct places, `{lon, lat, agl_m, weight}`, best first; empty otherwise).
    `"classic"` always uses the solve around the prior position. The result carries
    `solver` (`"points"`, `"point-search"` or `"classic"`) and `position_sigma_m` (after a
    control-point solve, the local 1σ of the least certain position direction; after a
    point search with 2 points, the horizontal 1σ widened by the spread of `places`; with 2
    points both include a 10 m floor for DEM and map error; else null. It does not cover a
    wrong basin). After a control-point solve `location_searched` is true,
    and `height_searched` is true if no height was assumed. With 2 or more points beyond the six of the
    pose, the control-point solve also estimates a map σ common to all points from their
    misfits, adds it to each point's own and re-solves; `extra_map_sigma_m` reports it (0 when
    the points fit within their σ, null for the classic solve).
- `render {camera}` → `{skyline: Array<number|null>, ridges: [{pts: [[x, y],
  …], world: [[lon, lat, alt], …], dist_m}], }`: what the terrain model looks like from
  `camera`. The skyline has one row per column, and the ridge lines are visible ridge crests
  as pixel polylines with a representative distance; `world` gives each point's position
  (sent back as a near-ridge hint's `ridge`).
- `project {camera, geojson, drape}` → `{features: [{id, kind:
  "point"|"line"|"polygon", runs: [{pts: [[x, y], …], visible: bool}]}]}`:
  map drawings projected into the photo. Lines and polygon rings are split
  into visible and hidden (behind terrain) runs. A point is a one-point run.
  With `drape` (default true), each vertex sits on the ground (DEM height + `z` if a
  third coordinate is given).
- `unproject {camera, px: [x, y]}` → `{hit: {lon, lat, alt} | null}`: the terrain point
  under pixel `px` (working-image pixels of `camera.width` x `camera.height`), by
  casting the camera ray onto the DEM (`null` on sky). The page uses it for control
  points picked on the 3D view, which renders from the same camera.

## Engine notes (worker side)

Additions to the protocol (all optional for the page to use):
- Results of `elevation`, `solve`, `render`, `project` and `unproject` carry extra timing fields:
  `ms` (time inside WASM, summed over retry rounds), `fetch_ms` (time fetching
  tiles), `tiles` (tile requests made for this request, across sources) and `rounds`.
- DEM sources. `init`/`set_sources` results list each source as `{name, ok, error?,
  enabled, min_zoom, max_zoom, tile_size}` (a disabled source is `ok: true,
  enabled: false`); `max_zoom` is the finest zoom over the working sources (0 =
  none; ops then fail with "no DEM sources are available"). A source whose
  `ok` is false is left out. `set_sources` keeps the cached tiles of sources
  whose kind, URL/file and settings are unchanged and drops all others
  (and their pending requests).
- Fine zooms: the built-in `mapterhorn-regional` source serves z13 to `MAX_ZOOM`
  (16, one constant in `engine.js`; a source entry may lower it with `max_zoom`)
  from the per-z6 archive of each tile. A missing archive (404) or tile is
  remembered as absent and the engine falls back to coarser zooms (planet,
  z12). The engine only asks for fine zooms near the camera (about
  0.002 rad of pixel angle: z16 within roughly 0.5 km, z13 within a few km), so
  a Gornergrat render touches about 8 tiles each of z13 to z16.
  Lidar-derived tiles are surface models: buildings and cables near the camera
  show up as terrain and can hide part of the skyline.
- Source kinds: `pmtiles-file` takes a File (read through pmtiles' `FileSource`);
  `xyz` is checked at open time with one request (a network error or 5xx is an
  open error, a 404 is not); pmtiles sources need PNG or WebP tiles, their
  tile size is read from a tile near the archive centre unless `tile_size` is
  given. 256 px sources are stitched to 512 px tiles one zoom up (needs
  zoom 1 or finer; an incomplete set of four children counts as absent). A
  source is tried for every tile its zoom range covers, so a lower-priority
  source covering the same zooms is fetched too.
- The encoded-tile store holds about 1500 tiles in total (shared between sources),
  oldest first out; decoded tiles are cached separately (384 MiB).
- `solve` also returns `converged: bool`. `misfit_px` is the skyline RMS
  without control points, else the control-point reprojection RMS (`null` if
  unavailable); `inliers` is the number of skyline points used (at most 96; the engine subsamples), or of inlier
  control points when there are control points.
- `solve` with `prior.yaw == null` searches 360 degrees and takes a few tens of
  seconds' worth of tile fetching at worst on the first call; progress messages
  are sent while tiles are fetched.
- `render` ridge polylines are chains of the panorama's ridge crests (adjacent
  azimuth bins with similar elevation angle and distance), clipped to the
  frame; `dist_m` is their median distance.
- `project` ids are the GeoJSON feature `id` if it is a string or number,
  else the feature's index. Points behind the camera give `runs: []`. Polygon
  rings are closed. Multi* geometries are merged into one feature of the
  matching kind. A hidden/visible split uses the terrain horizon.
- `elevation` returns the highest-resolution DEM value, falling back to coarser
  zooms where fine tiles do not exist.
- Errors are reported as `{ok: false, error}` (for example `no terrain data
  at ...`).
