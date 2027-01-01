# Mobile app plan

Draft 1, 2026-12-29. Not reviewed yet. This replaces sections 2, 3 and 5 of
[initialplan.md](../../docs/initialplan.md) (Expo / React Native app). The engine half of that plan
(section 4) is largely built, and this document builds on it as it stands on the `sfm` workspace.

## 1. What the app is

An offline map with two photo tools that share one idea, matching points in a picture to
points on the ground. The user's own data is organized in named maps (section 5b):

- **Offline map:** Protomaps vector basemap, plus hillshade, slope shading and contours made
  on the device from the same elevation data the monoplotting engine uses.
- **Oriented photos** ("monoplots" in older notes and in the code): take or open a landscape photo, solve its camera
  offline, draw on it, see map features and your position in it, and publish it to a public site when online.
- **Georeferenced maps:** place a photographed trailhead board, a scan, a PDF or a
  screenshot, then use it as a map layer, or keep it as it is with your position and routes drawn on it.

## 2. Decisions

| # | Decision | Proposal | Why |
|---|---|---|---|
| 1 | iOS UI | SwiftUI, with UIKit for the photo canvas | Live Photos, camera intrinsics, motion and precise gestures are all native work here |
| 2 | Android UI | Jetpack Compose, later | Same contract as iOS (section 4); no shared UI toolkit |
| 3 | Shared code | Rust: engine, data and the logic of the complex screens. Native: sensing, drawing, Apple’s and Google’s image features ([native-boundary.md](native-boundary.md)) | The second app then only draws screens, forwards events and supplies hints |
| 3b | Plain UI | Screens as JSON in A2UI 1.0 format with our own component catalog (section 4.6) | Short to write, checked by machine, same file on every platform |
| 4 | Bindings | UniFFI for Swift and Kotlin; `wasm-bindgen` stays for the web | One Rust API, three thin wrappers |
| 5 | Map | MapLibre Native (2D) on both | Reads `pmtiles://`; has raster-dem, hillshade and color-relief |
| 6 | Tiles made on the device | A Rust tile server on `127.0.0.1`, to be proven in the first spike | Same style JSON on both platforms (section 5) |
| 7 | Backend | Cloudflare Worker, D1, R2 | Same stack as the existing projects |

### Alternatives not taken

- **Expo / React Native** (the first plan). It is the only option that develops well from
  Linux, and Wingbeat and cud already use it. The cost is that the hardest screens (photo
  canvas, capture, paired point picking) would be native modules anyway. Ruled out by the user at the
  phase 0 gate, 2026-12-31; see section 9.
- **Skip** (SwiftUI to Compose). Needs macOS 15+, and its documentation doesn't show a MapLibre view.
- **Compose Multiplatform with MapLibre Compose.** Its iOS and Android support are marked
  beta, its API may break before 1.0, and the iOS app would not be native SwiftUI.

## 3. Architecture

```
 iOS: SwiftUI + UIKit canvas        Android: Compose (later)       Web: current page
 capture, photos, files, GPS        the same                       fetch, File, workers
        |  events ->   <- view state        |                             |
 -------+-----------------------------------+-----------------------------+------------
   ffi (UniFFI)                                                      monoplot-wasm
 --------------------------------------------------------------------------------------
   app-core    saved areas (done); screen logic, named maps, outbox
   engine      ops: solve, render, project, unproject, clip, pair (done 2026-12-31)
   georef      transforms, residuals, warping, format import      (new)
   tiles       contours, slope shading, warped overlays, server   (new)
   monoplot  sfm-core  skyline  terrain  pmtiles-sync  geo-util    (exist)
```

What the current code means for this:

- The `engine` crate takes an op name and JSON, and returns JSON. `monoplot-wasm` and `mobile-ffi`
  only wrap it.
- `PmtilesSource::open(path)` already reads local archives synchronously. With downloaded
  regions the phone doesn't need the browser's miss, fetch and rerun loop. Online use does.
- `pmtiles-sync` can also write archives, so the app can cut its own regions (section 5).
- The solving logic that lived in `web/static/*.js` is in the engine since 2026-12-31: search
  defaults, skyline sampling, second-photo focal lengths, Live Photo metadata, and whether to trust
  a result. The engine gives that verdict as a code and numbers; the wording stays with each app.
- Use typed UniFFI records for new code. Keep the JSON ops as they are to begin with. Pixels
  and tiles cross as bytes or file paths, never JSON.

## 4. Planning the UI so that Android is a re-draw, not a redesign

The portable thing isn't the view code. It is a written contract with four parts, all in the
repo and three of them checked by machine.

There is no single standard language for describing an app's UI and compiling it to good
SwiftUI and Compose. Common practice is a set of smaller descriptions, which map to the parts below:

| Common practice | Here | Translated |
|---|---|---|
| Design tokens (a W3C community group format, stable since 2025.10) | 4.3 | By a generator |
| Component and state inventory, usually drawn in Figma | 4.2, 4.4 | By hand, checked by snapshots |
| State machine or view model per screen | 4.1 | Shared code, not translated |
| Mockups or a clickable prototype | 4.4, web gallery | By hand |
| Each platform's own design guidelines | platform map in 4.2 | By hand |

Tools that generate whole screens from a drawing are at best a starting point: a drawing
lacks states, gestures and accessibility. Figma is optional here, useful for trying out looks. If
it's used, the repo files remain the reference.

### 4.1 Screen logic in Rust

Each screen is a state machine in `app-core`: `handle(event) -> ViewState`. The view state
says everything the screen shows: which controls are enabled, what the main button says, the
hint, the warnings. The web page's `syncUI()` is already this function, mixed with DOM calls.

```rust
pub enum PairEvent {
    PickedImage { px: [f64; 2] },
    PickedGround { lon: f64, lat: f64, sigma_m: f64 },
    Selected { id: PairId }, Deleted { id: PairId }, Undo, Accept,
}
pub struct PairView {
    pub step: PairStep,              // PickImage | PickGround | Review
    pub pairs: Vec<PairRow>,         // number, both positions, misfit, flagged
    pub prompt: TextKey,             // "pair.pick_ground"
    pub fit: Option<FitSummary>,     // method, typical error, verdict
    pub can_undo: bool, pub can_accept: bool,
}
```

**What stays native:** anything at frame rate (pan, zoom, the loupe, a stroke in progress),
navigation animations, permissions, camera and share sheet. The shell sends an event when a
gesture *ends*. Live overlay updates during a drag call `project` directly.

This logic is tested on Linux with `cargo test`, without a phone or a Mac.

### 4.2 One spec file per screen

`app/docs/ui/<screen>.md`, always with the same headings:

1. **Purpose**, in one sentence, and how the user gets there and leaves.
2. **States:** a table of every state (empty, working, offline, failed, doubtful result, done)
   with what is shown and what can be done.
3. **Regions:** what goes where, for phone portrait, phone landscape and tablet, by role
   ("primary action", "canvas", "inspector") rather than by widget.
4. **Gestures**, each with a non-gesture alternative.
5. **Platform map:** the native element for each role, on iOS and Android.
6. **Text keys and accessibility labels.**

| Role | iOS | Android |
|---|---|---|
| Top-level places | `TabView` | `NavigationBar` / `NavigationRail` |
| Inspector over the canvas | sheet with detents | `BottomSheetScaffold` |
| Tool choice | bottom toolbar | bottom app bar |
| Overflow actions | `Menu` | `DropdownMenu` |
| Pick a photo | `PhotosPicker` | Photo Picker |
| Back | swipe / nav button | system back, predictive |

Write the Android column at the same time as the iOS one. A role with no good Android answer
is a design problem, and is cheap to fix then.

### 4.3 Tokens and text as data

`ui/tokens.json`, in the Design Tokens Community Group format (colors by role in light, dark and high-contrast; spacing; type roles; line styles for
overlays) and `ui/strings/en.json` generate Swift, Kotlin and CSS. Type roles map to each
platform's own text styles, so Dynamic Type and Android font scaling keep working.

### 4.4 Scenarios

`ui/scenarios/<screen>/<state>.json` holds a serialized view state for every row of the states
table. The same files drive:

- Rust tests: a sequence of events must produce exactly this state;
- SwiftUI previews and snapshot tests, and later Compose previews and screenshots;
- a plain **web gallery** showing all screens and states at phone size, generated in the repo.
  This is the wireframe tool: reviewable from Linux or on a phone before any Swift exists.

The Android app is finished when it renders every scenario and passes the same end-to-end flows.

### 4.5 Order of work for each screen

Spec, then scenarios, then gallery (review here), then Rust logic, then SwiftUI. If building
it in SwiftUI changes the behavior, the spec and scenarios change in the same commit.

### 4.6 Screens as JSON

Bars, buttons, lists and sheets are described in `app/ui/screens/*.json`. The picture view, the map view and
capture are native components that the JSON only places.

| Option | Swift | Compose | Verdict |
|---|---|---|---|
| **A2UI 1.0** (Google, Apache 2.0) | Our own small renderer (`app/ios/Sources/ScreenView.swift`). The official one is at 0.14, iOS 17+ | Google’s renderer, alpha, still on 0.9.1 | **Use the format**, with our own catalog |
| json-render (Vercel Labs, Apache 2.0) | SwiftUI renderer | none found | Good, but no Android |
| Our own schema | write it | write it | Same work, no head start |

None of them compiles to SwiftUI source: a renderer in the app reads the JSON. That suits us:

- **A layout change needs no build.** A development build can load screens from the Linux machine
  over the network, so most UI work skips the cloud loop. Releases ship the files inside the app.
- **Whole classes of bugs are caught on Linux.** `app/tools/check-ui.mjs` resolves every screen in every
  recorded state: unknown components, dead bindings, missing text, unlabeled buttons, two
  main buttons, parts that are never shown. It found one in the first screen it ran on.
- **Small.** The pair picker’s whole layout is about 7 KB.

It doesn’t catch gesture, timing or drawing mistakes. Those are most of the work in our two main views, so
they need real testing on a phone.

**Why not the official Swift renderer** (decided 2026-12-30): all 14 components are ours and have to be written by hand either way; it would only
save filling in the values, about 60 lines. Its last three releases all had breaking changes. The file format stays A2UI 1.0,
so switching later stays possible. Our Swift and web versions agree on every value of every recorded state.

**Risks.** The official Swift renderer is before 1.0. Compose is a version
behind. The catalog is ours and small (14 components, 6 functions), so if a renderer gets in
the way we write our own for the same files; the web one is about 100 lines. Keep the
catalog about meaning ("Prompt", "PairChip"), not boxes and padding, or every screen will look foreign on both platforms.

## 5. Offline maps and elevation

**A region is a set of files plus a manifest:** `basemap.pmtiles`, `dem.pmtiles`, optional
extras, and versions, bounds, attribution and hashes. Downloads resume, are verified, and are
renamed into place only when complete. Fonts and sprites ship with the app.

**The elevation file must reach far beyond the region.** The engine looks 150 km out, further
from an aircraft, and picks zoom by distance (pixels of at most 0.002 rad). A region cut at
its border would give false skylines. The margin is cheap because far terrain uses coarse
tiles. Worked out for a 50 km square at 57° N (512 px tiles, counts include the region):

| Zoom | Needed out to | Tiles, about |
|---|---|---|
| 12 | 10 km beyond the edge | 180 |
| 11 | 21 km | 90 |
| 10 | 42 km | 45 |
| 9 | 83 km | 30 |
| 8 | 150 km | 20 |

So about 370 tiles cover the region at z12 with its whole horizon. Fine zooms inside the region
dominate the size: about 400 tiles at z13, and four times more for each further zoom. The download
screen therefore offers a detail level with its size. Measure real sizes in spike A.

The app must know when terrain is missing. A solve that reaches past the downloaded data says so,
rather than fitting to a false horizon.

**Source of the tiles:**

- Protomaps' planet is about 120 GB (z0-15), and they ask apps not to hotlink the daily builds.
  Copy a build to R2.
- Mapterhorn: apps may use, download and store it, also commercially, and cutting areas out of its archives is what it recommends
  ([FAQ](https://mapterhorn.com/faq), read 2026-12-31). Its sources must be credited, so the map links to its list. No mirror is needed for now.
  It also has aerial imagery: Sentinel-2, 10 m, everywhere, and 10 cm in Switzerland. That could be the aerial layer.
- The app cuts any shape itself with range requests, as `pmtiles extract` does. That
  avoids a server job and a fixed list of regions. By default the shape is a rectangle, north up, that the user can resize; it can
  also be a polygon the user draws (asked for 2026-12-31). [`pmtiles extract`](https://docs.protomaps.com/pmtiles/cli) takes such a polygon as GeoJSON with `--region`;
  our own takes the corners (below). Tiles are whole, so the saved part reaches a little beyond the shape.
  The horizon tiles in the table above are added around either shape.
- Decided 2026-12-31 (user): PMTiles files, not MapLibre's built-in offline database. That asks for every tile
  separately; ranges need about 100 requests instead of 2,921 for 50 km of Kodiak ([trials.md](trials.md), A). MapLibre's
  offline packs don't work with PMTiles sources anyway, and the engine reads the same terrain file.
- **Built 2026-12-31:** `app-core::areas`. It finds the tiles of a shape in the archives' indexes, gives the size of every choice, plans the ranges, and writes
  the files in any order, also after the app was closed. The phone only fetches ranges. What may be downloaded and from where is in `app/map/layers.json`.
  `cargo run --release -p app-core --example save_area` does the same on a computer. From the real servers, at standard detail: a 50 km square of Kodiak, 17 requests
  for the sizes and 72 for 69 MB; a five-sided shape at Rainier, 18 and 66 for 39 MB.
- **One tile source for the map** (2026-12-31): the map asks only the app's own server. It answers from a saved area, or else from the online archives
  by range requests. So several areas need no extra map sources, and the map works online too. Without signal, what isn't saved counts as absent. A signal that gives no answer costs one wait: then online tiles fail at once, and every 5 s one request tries again.
- **Downloads:** the core says which parts should be on their way (`Areas::due`); the phone compares that with its running transfers. Pausing, mobile data,
  a full phone and a restart are all changes of that list. iOS goes on with them while the app is closed.
- **The map comes from our copy of Protomaps for North America** (18 GB, zooms 0-14), the one Wingbeat uses. Elsewhere there is terrain and no map until a
  planet copy is hosted.
- Satellite and topo layers in the web demo (Esri, OpenTopoMap) aren't assumed to allow
  offline copies, so they can't be downloaded. Aerial imagery that may be copied is a later extra; the user plans to add it.

**What a download contains is chosen each time** (user, 2026-12-31). The vector map and the elevation are on at first; other layers that
allow it can be added, and either of the two can be left out. Without elevation the app says what won't work there: contours, shading, orienting photos.

**Custom layers** (user, 2026-12-31): the user can add layers of their own by address. **Only layers that the app itself allows can be downloaded.** The list of
those is ours, kept with each layer's license, attribution, size per tile and greatest zoom; a custom layer is never on it, and says "online only". Built 2027-01-01: `app_core::layers`.

**Layers made on the device.** MapLibre Native has hillshade and color relief, but no built-in
contours, and I found no documented custom-protocol hook that works on both platforms. (Android
has a `CustomVectorSource`.) Proposal: `tiles` serves
`http://127.0.0.1:<port>/<token>/{contours,slope,overlay}/...` on demand. The style JSON is then identical
on iOS, Android and web tooling. Risks to prove: restart after iOS suspends the app, Android's
cleartext exception for localhost, battery. Fallback: contours computed at download time.

**3D:** the maintained MapLibre 3D terrain is web only so far; native work is on a branch. Don't
wait for it. The engine's `render` gives the ridgelines needed for alignment. "By hand" pose
adjustment works from ridgelines over the photo, not a textured 3D view.

## 5b. The user's data: named maps

Decided by the user, 2026-12-31.

- **Everything the user makes on the map belongs to a named map:** tracks, routes, points, areas, any other markup. The user creates and names the maps.
- **One named map is selected at a time,** and the Map tab shows only its data. New things go into it, also when they are drawn on a photo.
- **Outside of named maps,** so visible whichever is selected: saved areas, georeferenced maps, oriented photos, custom layers.
- A first map called "My map" exists from the start, so nobody has to create one before saving a place.
- Things can be moved or copied from one map to another.

**Import and export** (user, 2026-12-31): whole maps, and single tracks, routes, points or areas. GPX, KML and GeoJSON in both directions, KMZ only in,
asking on import whether it becomes a new map or goes into the selected one. Built 2027-01-01: [map-format.md](map-format.md).

**Sharing between phones without a network** (user, 2026-12-31): everything in the app can go through the phone's own share sheet, so that AirDrop works:

| What | As |
|---|---|
| A named map | `.oroplotmap`, one file with everything in it, names and colors included ([map-format.md](map-format.md)); opening it on the other phone adds the map |
| A track, route, point or area | GPX, KML or GeoJSON |
| A saved area | `.oroplotarea`: its folder as a zip, with `area.json` and the PMTiles files as they are. The other phone checks that all of it came, gives it an ID of its own, and uses it without downloading. Built 2027-01-01: `app_core::areas`, `exchange.rs` |
| An oriented photo | `.orientedphoto` ([oriented-photo-format.md](oriented-photo-format.md)) |
| A georeferenced map | The original image with its pairs, in one file; format to be chosen, after the oriented photo's example |

The app registers these types, so tapping a received file opens it in Oroplot. Large saved areas must be written to disk piece by piece, not built in memory.
AirDrop is between Apple devices; Android's Quick Share uses the same share sheet there.

## 6. Oriented photos

### 6.1 Flow on a phone

The web page shows every tool at once. The phone shows one step at a time:

1. **Capture or open.** The app's camera saves position and accuracy, heading and accuracy,
   gravity, and the lens intrinsics, all better than EXIF. Keep the Live Photo clip.
   Where the phone can make a sky mask as it takes the picture, it asks for one.
   Imported photos use the web app's EXIF path.
2. **Solve automatically.** Use what is there: skyline, clip, second photo.
3. **Check.** Ridgelines over the photo, with a plain verdict: good, doubtful (and why), or not
   solved. The user confirms by looking, so nothing is called solved until accepted.
4. **Improve, only if needed.** The app suggests one tool: redraw the skyline, match a ridge,
   add a point, or move by hand.
5. **Use.** Draw, measure, show tracks and live position in the photo, export, publish. What is drawn is stored in the selected
   named map, not in the photo.
6. **See what it sees** (user, 2026-12-31). The map can shade the ground that is visible in a photo: not a wedge for the view angle, but the terrain in the
   frame that isn't hidden, computed from the camera and the elevation data. Only ground inside the frame counts (user, 2026-12-31). A new engine operation; it needs elevation out to the horizon, like the solve.

A photo can be saved at any step and finished later, on the phone or on the web.

### 6.2 The file

One format for app, web and server: a folder, zipped for sharing. Built in the engine on 2026-12-31, described in
[oriented-photo-format.md](oriented-photo-format.md). It is built from existing parts: OGC GeoPose for the pose, COLMAP's camera models
for the lens and its distortion. It holds many versions of the solution, by many people, and no drawings. Around them it records what the solve depended on (refraction,
elevation data, datum) and the evidence, so that it can be solved again.

### 6.3 Publishing

- **Offline first:** the UUID is made on the phone and publishing goes into an outbox. Uploads
  are keyed by content hash, so a retry is harmless. Published revisions don't change; an edit is a new revision.
- **Server:** Worker API, D1 for records, R2 for images. The public page is the existing web app
  opened on an oriented photo, with map search beside it.
- **Offline browsing:** a region download can include its public oriented photos (positions, cones and
  thumbnails; full photos optional).
- **Privacy:** an oriented photo *is* the photographer's exact position. It can't be blurred without
  breaking it, so the publish screen shows the position and requires a choice of private, by
  link or public. Private is the default. Strip all other metadata. Warn that people may be identifiable.
- **Public content needs** report, block, takedown, a contact address, in-app account deletion,
  and a license choice per photo. Apple's review checks most of these, so they belong to the first public
  release, not a later one.

## 7. Georeferenced maps

| Input | Path |
|---|---|
| GeoPDF, GeoTIFF, image with world file | Read the georeferencing; the user only checks it |
| Photo of a flat board or paper | Find the corners, straighten, then points |
| Curved, folded or hand-drawn map | Points with a flexible fit |
| Screenshot, PDF or scan without position | Crop, then points |

**Points can come from** the map, coordinates typed from a printed grid or graticule, a saved
waypoint, a line crossing, or "I am here now" by GPS at the board.

**Fits**, by what the points can support:

| Fit | Min. points | For |
|---|---|---|
| Similarity | 2 | North-up digital maps |
| Affine | 3 | Scans, unknown scale |
| Projective | 4 | Photos of flat maps |
| Polynomial, order 2 | 6 | Mild distortion, other projections |
| Thin-plate spline | ~8 in practice | Folded, curved or schematic maps |

The app suggests the fit and never silently picks a spline: a spline passes exactly through every
point, so its misfit is always zero and hides a wrong click. Show **leave-one-out error** instead, and
flag the point that disagrees. The overlay's likely error is shown on the map, and position on
an overlay is drawn with it.

**Also needed:** a mask (cut the legend and margins), opacity, order, several maps from one
image (insets), and re-editing at any time. The original image and points are the
saved form; warped tiles are a cache made by `tiles`.

**Exchange:** import and export IIIF Georeference Annotations, which Allmaps uses. They
require a IIIF image, so this works for published images and not local files. They define
polynomial and thin-plate-spline fits; a projective fit is exported by publishing the straightened image. Also export GeoTIFF
or PMTiles. Sharing overlays publicly is **out of scope at first**: most maps are someone's copyright.

### Two ways to use a georeferenced picture

Asked for by the user, 2026-12-30. Both come from the same saved match, and one button switches between them,
staying on the same place.

| | **On the map** | **In the picture** |
|---|---|---|
| What bends | The picture, warped to Web Mercator as a MapLibre raster layer | Nothing: the picture stays as photographed |
| What is drawn on it | The map's own layers, above or below it | Position, routes, tracks, waypoints and points, projected into the picture. Never the basemap |
| Good for | Comparing with the terrain, combining layers | Reading a board or a landscape photo the way it was made |

Rules for "In the picture":

- **One viewer** for boards, scans and oriented photos. Only the projection differs: the inverse of the fit for a flat map,
  the solved camera and the terrain for a landscape photo. Both sit behind one Rust call, ground points in, picture points out.
- **Lines are cut into short pieces before projecting,** because a straight route is curved in a flexible fit and on terrain.
  They are clipped at the picture's mask, and at the horizon of a perspective fit.
- **Symbols and line widths keep their size on screen.** Text stays upright.
- **Position shows its error:** the GPS error and the match's error, projected, so it can be an ellipse. Off the picture, an
  arrow at the edge gives direction and distance.
- **In a landscape photo,** parts hidden behind terrain are drawn faint, or left out for the position dot, with a note.
- **Tapping the picture** gives the place on the ground, so a point can be added there. Where a flexible fit folds over itself there is no
  single answer, and the app says so.

For landscape photos, "On the map" would lay the photo over the terrain it shows, with gaps where it can't see and heavy stretching far away.
The engine can do it, but it comes after the other three cases.

### The shared part: the pair picker

Control points, ridge matches and georeferencing are the same interaction: pick here,
pick the same thing there, see the error. Design and build it **once** (`PairView` above). On
a phone:

- the two views are stacked in portrait and side by side in landscape, with a divider to drag;
- a fixed crosshair with the picture moving under it, so a finger never hides the point (a press-and-hold lens works alongside it);
- once there is a rough fit, picking on one side moves the other to the predicted place;
- each pair shows its own misfit, and tapping it goes to both places.

It is the riskiest interaction in the app, and is the first screen to prototype.

## 8. Screens

Three places at the bottom, as the user asked on 2026-12-31: Map, Pictures, Settings. Details in [ui/screens.md](ui/screens.md)
and the gallery, approved on 2026-12-31 and then simplified from 16 screens to 8: lists, details and choices are sheets over these, not pages.

| Place | Screens |
|---|---|
| **Map** (start) | Map with the selected named map. Over it: the named maps, what is in the shown one, layers, place, track or area detail; record; draw; search, behind More; import and share |
| **Pictures** | Library of oriented photos and georeferenced maps, told apart by name and filter; capture; match, with the ways to improve it; viewer, with the versions; publish. For maps: import and crop, pair picker, fit review |
| **Settings** | One page: saved areas and storage, custom layers, units, permissions, about. Choosing an area, its detail and layers is the one page behind it |
| **Explore** (phase 5) | Public oriented photos on the map and as a list; profile |

## 9. Building without a daily Mac

Known: a Mac is available for the first setup and now and then, not daily. Routine builds run
in the cloud and reach phones through TestFlight.

**That is enough to ship native Swift. The cost is the edit loop:** each look at a screen
waits for a build, without previews or a debugger. What keeps it workable:

- **Most work doesn't need iOS:** engine, screen logic, specs and gallery are built and tested on Linux.
- **The Xcode project is generated from a text file** (XcodeGen or Tuist), so it can be
  changed from Linux. No storyboards.
- **GitHub Actions is the build service.** Its setup lives in the repo and is edited from
  Linux. Linux jobs run on every push. A macOS job runs when the app changes: builds the Rust
  library and the app, renders every scenario to an image, and attaches the images for review.
  A tag or manual run signs with an App Store Connect API key and uploads to TestFlight.
- **Xcode Cloud is the spare.** 25 hours a month come with the developer membership, but its
  first workflow is set up in Xcode, and building Rust in it is unconfirmed.
- **Screens load from JSON** (section 4.6), so in a development build most layout changes need no
  build at all. This removes much of the need for the tools below.
- **The Mac left on at home as a build machine,** reached over SSH, would be the fastest real build if that’s
  possible. A rented cloud Mac does the same for a fee.
- **xtool** is optional. It builds SwiftPM iOS apps on Linux and installs them on a phone over a cable. If it
  handles MapLibre's binary framework and our Rust library, the loop no longer waits for the cloud.
  It is unofficial, its 2.0 is in beta, hot reload is described only for macOS, and it needs a copy of
  Xcode's files, so check Apple's license terms. A convenience, never the release path.

**Mac session, once:** create the app record and signing, get the generated project running on a
phone, profile the engine (spike B), check the CI build matches. Keep a list for later sessions:
memory and energy profiling, crashes that logs don't explain, gesture tuning.

**Settled 2026-12-31: Swift.** The user's decision. A label change reaches the phone in about 0.5 s without a build, and a
Swift change uploads to TestFlight in 3-7 minutes. Numbers in [trials.md](trials.md), D.

**The gate, as it was set for the end of phase 0:** change a label and a gesture, and time from edit to phone. If xtool
works, or the cloud loop is tolerable, continue in Swift. If not, switch to **Expo**: JavaScript
changes reach a phone in seconds from Linux, `@expo/ui` draws real SwiftUI and Compose controls, and
Android comes largely with it. The photo canvas, capture and engine would still be
native modules with cloud builds. The Rust core and the UI contract carry over unchanged.

## 10. Phases

Each phase ends with something to try, and a test that can fail. Reuse components and code wherever possible (user, 2026-12-31): before adding a
component, screen, type or helper, look for one to extend.

| Phase | Work | Done when |
|---|---|---|
| **0. Spikes** | **A:** MapLibre on an iPhone in airplane mode with local basemap, elevation and tiles from the Rust server. **B:** the engine on an iPhone through UniFFI. **C:** pair picker prototype on the web gallery, used on a phone. **D:** cloud build to TestFlight; the pair picker’s JSON drawn by A2UI’s SwiftUI renderer, reloaded from Linux. **E:** which iPhone photos carry a sky mask, and how good it is | A: works after suspend and resume; region sizes measured. B: solve time, memory and heat recorded on the skyline test photos, and answers match the desktop. C: you can place a point to a few image pixels with a thumb. D: the gate in section 9. E: a yes or no on the skyline test photos |
| **1. Core and contract** | `engine` crate split; logic out of the web page's JS; oriented photo file format; specs, scenarios and gallery for the phase 2-4 screens | Web app runs on the new crates with unchanged results; you have approved the gallery |
| **2. Offline map** | Regions of any shape with chosen layers, custom layers, contours, slope, GPS, named maps with waypoints, tracks, routes and areas, import and export, sharing between phones | A day out in airplane mode |
| **3. Oriented photos, private** | Capture, automatic solve, check, improve, versions, visible-ground shading, draw, export | Photos taken and solved in the field with no signal, and opened on the web |
| **4. Overlays** | Import, pair picker, fits, masks, warped tiles, the picture viewer from phase 3 on flat maps | A trailhead board is usable within a few minutes, standing at it, both as a layer and as the plain photo with position and a route on it |
| **5. Publishing** | Accounts, outbox, public pages, Explore, moderation | First public TestFlight, then the App Store |
| **6. Android** | Compose shell on the same contract | All scenarios render and the same flows pass |

Phase 1 was finished on 2026-12-31. `.github/workflows/android.yml` compiles the core for Android on every change to it.

Phase 2, in this order: saved areas in Rust (done); saved areas on the phone, with the map showing them (done); named maps with import and export (done); recording a track, saving and
drawing places and routes, search, sharing areas between phones (in trial 8, to be tried on a phone); own layers (built, not yet run on a phone).

Phases 3 and 4 share the pair picker, and can swap. The oriented photo file format is fixed in phase
1, because published files can't be changed afterwards. Compile the core for Android in CI from phase 1, so that it never
stops building.

## 11. Risks

| Risk | Plan |
|---|---|
| Solves too slow or hot on a phone. A one-point 1.5 km location search takes 5-11 s in a browser on 4 laptop cores | Spike B first; automatic solve starts with the cheap modes; wide searches show progress and can be cancelled |
| Wrong solve that looks right | User confirms; verdict lists reasons; publish requires acceptance |
| Local tile server is unreliable on iOS | Spike A; fall back to contours made at download |
| Rust screen logic feels heavy for simple screens | Use it for screens with real logic (picker, oriented photos, regions, publish). Settings and lists can be plain native code with a spec |
| The gallery drifts from the app | Same scenario files, checked in CI |
| Hosting cost and abuse once public | Upload limits per account, reduced public image sizes, reporting before launch |
| Size of the whole | Phases 2-4 are useful without accounts or a server |

## 12. Open questions

Settled by the end of 2026: the name, Oroplot; the license, AGPL with a contributor agreement.
Settled 2026-12-29: the Mac is for setup and occasional use, with cloud builds (section 9).
Publishing comes after the basic app; internal TestFlight builds start in phase 0.

1. Which iOS version is the minimum? A2UI needs 17 and the newer Vision requests 18. Proposal: 26, so the current one and the one before.
2. The one-file format for a georeferenced map (section 5b).

## Sources

Checked 2026-12-29:
[MapLibre iOS changelog](https://github.com/maplibre/maplibre-native/blob/main/platform/ios/CHANGELOG.md),
[Android changelog](https://github.com/maplibre/maplibre-native/blob/main/platform/android/CHANGELOG.md),
[Android PMTiles guide](https://maplibre.org/maplibre-native/android/examples/data/PMTiles/) (local archives with `pmtiles://file://`; the iOS equivalent is unconfirmed, part of spike A),
[MapLibre newsletter, March 2026](https://maplibre.org/news/2026-04-01-maplibre-newsletter-march-2026/) (native 3D terrain branch),
[MapLibre Compose](https://maplibre.org/maplibre-compose/),
[Skip](https://skip.dev/docs/gettingstarted/),
[UniFFI changelog](https://github.com/mozilla/uniffi-rs/blob/main/CHANGELOG.md),
[Protomaps downloads](https://docs.protomaps.com/basemaps/downloads),
[IIIF Georeference Extension](https://iiif.io/api/extension/georef/),
[Allmaps](https://allmaps.org/),
[A2UI](https://github.com/a2ui-project/a2ui),
[A2UI for Compose](https://developer.android.com/develop/ui/compose/agentic),
[json-render](https://github.com/vercel-labs/json-render),
[Design tokens format](https://www.designtokens.org/tr/2025.10/),
[xtool releases](https://github.com/xtool-org/xtool/releases),
[Xcode Cloud](https://developer.apple.com/xcode-cloud/get-started/),
[Expo UI](https://docs.expo.dev/versions/latest/sdk/ui/universal/).
From memory, to check before relying on them: Apple's review requirements in 6.3 and the
Android localhost rules in section 5.
