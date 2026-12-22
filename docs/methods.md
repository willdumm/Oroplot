# Methods

What the engine (`terrain-core/`) and the web demo (`web/`) do, why, and what was tried and
dropped. References are keyed `[Name]` and listed at the end. Untested ideas are in
[future-explorations.md](future-explorations.md), the original plan and wider reference
list in [initialplan.md](initialplan.md) (§6), and the evaluation protocol and numbers in
[geopose3k-eval.md](geopose3k-eval.md).

The overall approach is monoplotting: a single photo is registered to a DEM, after which
map geometry can be drawn onto the photo and photo pixels cast back onto the terrain
[Bozzini]. The automatic part uses the skyline (the sky/terrain boundary), which is the
one feature of a mountain photo that a DEM predicts well [Baboud, Baatz]. Our solve is a
local refinement from a rough prior (GPS position, compass orientation), not the
large-scale database search of [Baatz, Saurer].

## 1. Geodesy and refraction (`geo-util`)

- Heights inside the engine are DEM (orthometric) heights. ECEF is computed by treating
  them as ellipsoidal, which only shifts a scene by a near-constant offset. Ellipsoidal
  input altitudes are converted at the boundary through a `GeoidModel`
  (`geo-util/src/datum.rs`). Only a null geoid (ellipsoid = geoid) and a grid-based model
  exist, and no EGM2008 grid is bundled yet, so ellipsoidal inputs can be off by up to
  about 100 m [EGM2008].
- ECEF to geodetic uses Bowring's iteration [Bowring] (`geo-util/src/lib.rs`).
- Inside marching loops the ellipsoid is replaced by its osculating sphere along each
  azimuth (`geo-util/src/sphere.rs`): the normal-section radius from Euler's formula. This
  agrees with exact ENU geometry to well under a metre of height within about 100 km. The
  destination point uses the prime-vertical radius for east-west distance and rescales
  latitude by N/M for north-south, because one radius would skew azimuths by up to about
  0.5%.
- Refraction: coefficient k = 0.13 (`DEFAULT_REFRACTION_K`). Light bends along an arc of
  radius R/k, so terrain at distance d appears lifted by k d²/(2R). It is folded in as an
  effective radius R/(1−k) so rays stay straight. The value 0.13 is a conventional
  geodetic figure and we did not tune or validate it (no citation checked).

## 2. Terrain sampling and level of detail (`terrain`)

- Tiles are Terrarium-encoded (`elevation = R*256 + G + B/256 − 32768`, [Terrarium]) WebP
  or PNG, optionally Mapbox Terrain-RGB, read synchronously from PMTiles v3 archives
  (`pmtiles-sync`, [PMTiles]). The DEM is Mapterhorn (<https://mapterhorn.com>), 512 px
  tiles. `Stitched256` presents 256 px sources as 512 px tiles one zoom up
  (`terrain/src/source.rs`). Sources are tried in priority order, so a regional high-zoom
  archive goes before the planet archive.
- Elevation sits at pixel centres and is sampled bilinearly at one zoom, falling back to
  coarser zooms where tiles are missing (`terrain/src/lib.rs`).
- Level of detail by distance: the sampler takes the coarsest zoom whose pixels subtend at
  most `LodPolicy.angle` (0.002 rad) from the viewer, capped at z17. Far terrain is thus
  read from small coarse tiles, which keeps a 150 km panorama cheap.
- A shared LRU tile cache holds decoded tiles, with a per-thread `Sampler` that keeps a few
  recent tiles to avoid locking the cache per sample.
- `Track` (`terrain/src/track.rs`) precomputes everything that depends only on the azimuth
  and uses short Taylor series for sin/cos of small central angles. Horizon rendering takes
  thousands of samples per azimuth, so this matters.
- Ray casting (`Terrain::ray_cast`) marches with a step proportional to distance and stops
  once a ray is above any terrain and climbing.
- `terrain/src/synthetic.rs` supplies analytic terrain (Gaussian peaks, a mountain ring)
  for tests and for synthetic photos (`monoplot-cli synth-photo`).

## 3. Horizon panoramas and ridges (`monoplot/src/horizon.rs`)

One panorama is a 360° (or sector-limited) set of azimuth bins. For each bin the renderer
marches outward and keeps every sample that rises above the running maximum elevation
angle. This visible-step profile gives three things:

- the skyline (the last step of each bin), used by the solve;
- ridge points: ends of visible runs followed by a depth jump of at least
  `ridge_depth_ratio` (1.15), used for overlays;
- an occlusion test for any (azimuth, elevation, distance): is the maximum elevation angle
  of nearer terrain above the point's?

Details that matter:

- Defaults are 3600 bins (0.1°), 10 m to 150 km, step 0.3% of distance (minimum 2 m).
  The march stops early once the horizon line is above the highest terrain and rising.
- Sectors: the solve only needs the azimuths the camera can see plus its yaw search
  window, so `HorizonOptions.sector` limits marching to those bins (`camera_sector`).
- Offset correction: `skyline_el_from` evaluates the skyline from a point offset from the
  panorama origin, to first order in offset/distance, by treating skyline points as fixed.
  The solve can thus move the camera a few tens of metres without re-rendering.
- Reach for aircraft: `reach_for_height` raises `max_dist` to the camera's sea-level
  horizon distance plus 100 km. From altitude the horizon line starts above all terrain
  and descends, so the early-stop test waits until it passes its lowest point.
- Panoramas are rendered at the prior position, not per candidate pose, so one render
  serves the whole pose search.

Depth maps (`render_depth`) ray-cast per pixel, using the panorama to classify rays above the
skyline as sky without marching.

## 4. Camera model (`monoplot/src/camera.rs`)

- Pinhole with Brown–Conrady distortion [Brown] in the OpenCV convention (x right, y down,
  z forward). Undistortion inverts by fixed-point iteration, as OpenCV does.
- Focal length comes from a 35 mm-equivalent value (defined on the 43.27 mm diagonal) with
  the principal point at the image centre. The web demo uses no distortion.
- Orientation is yaw (compass, clockwise), pitch (up positive) and roll (clockwise
  positive), posed in a local ENU frame. Heights are DEM heights.
- Refraction lifts distant terrain and projected points consistently with the panorama.

## 5. Pose solve (`monoplot/src/solve.rs`, `lm.rs`)

Unknowns: yaw, pitch, roll, optionally an ENU position offset and a log focal scale.
Residuals, all in sigma units:

- control points: reprojection error, Huber-robustified [Huber], pixel sigma 2 px;
- skyline: for each of up to 96 photo skyline points, the elevation-angle difference to the
  panorama skyline in the same azimuth (accounting for position offset), times focal
  length, with sigma 3 px, Huber-robustified;
- a prior: Mahalanobis distance to the sensor pose (defaults: 15 m horizontal, 20 m
  vertical, 15° yaw, 5° pitch, 3° roll).

The minimiser is a small dense Levenberg–Marquardt [Levenberg, Marquardt] with a central
difference Jacobian (at most 7 parameters and a few hundred residuals), so no autodiff is
needed. The covariance (JᵀJ)⁻¹ over the pose feeds per-point pixel uncertainty in
projection.

Initialisation (global, so a bad compass is tolerated):

- With at least 2 control points: orientation from a RANSAC [Fischler] fit of Wahba's
  problem [Wahba], solved with Kabsch's SVD method [Kabsch], on bearing vectors measured
  at the prior position. The angular tolerance of each point widens with the prior's
  position error (about σ/d), and its weight falls, so near points are kept for LM instead
  of being rejected because the prior position is off.
- Otherwise: a grid search over yaw (±`yaw_search_deg`, up to the full circle) and pitch
  (±5°) in 0.25° steps. Rotating about the vertical shifts every ray's azimuth exactly,
  and pitch is approximated as a shift in elevation. The cost is the sum of absolute
  elevation differences, each capped at 1°.
- After each LM, every control point is re-classified against the solution (inlier below
  12 px) and the solve repeats until the inlier set settles (at most 3 times). This
  exists because RANSAC classifies at the prior position.

`PositionMode`:

- `Fixed`: position stays at the prior;
- `Free`: position is solved, held by the prior term;
- `Auto` (default): position is solved only with at least 3 inlier control points, because
  the skyline alone constrains position very weakly.

Focal length is refined only if the intrinsics allow it and there are at least 4 control
points, with a prior of 5% on log scale.

Correspondence types: pixel to map point (height from DEM), pixel to a point of known
height, and pixel to a pixel of a rendered model view (so a user can align the photo to
a 3D render).

Observed behaviour (from [geopose3k-eval.md](geopose3k-eval.md)): given a good skyline and
DEM, 91% of solves land within 1° in yaw. A 50 m start error costs about 0.2° median yaw
but puts many more samples in the wrong yaw basin. The remaining failures are the
detector's, not the solver's (§8).

### Control-point solve (`monoplot/src/ctrl.rs`)

The solve above holds the position with the prior's sigma, so points cannot correct a GPS
fix that is far off. With enough points `ctrl` solves the position too:

1. Pose hypotheses that do not use the prior position: P3P over triples of points (RANSAC,
   with a grid of focal scales if the focal is free) with at least 3 points. With 2 points,
   a known-vertical two-point solve, and, with a skyline and a height (the ground, or the
   prior altitude), places along the curve where the points subtend the right angle, ranked
   by the skyline. The prior pose is always a hypothesis too. Those more than `radius_m` (5 km)
   from the prior are dropped.
2. Each is refined with all parameters free against the points, the skyline (re-rendered
   as the solve moves, keeping the best-scoring round), and the ground constraint or a floor.
   When the points alone determine the pose (K ≥ 3), they are also fitted alone, and while
   the joint solution lies more than 3 σ (of the points' own fit, along any direction) from
   theirs, the skyline σ is doubled, up to 64× (`CtrlOptions::balance_skyline`). A skyline at
   odds with the DEM then gives way to the points instead of pulling them. Exact points, dev
   split, n = 30, horizontal and yaw success, with vs without: ground views 93% vs 80% with
   3 points, 80% vs 80% with 4, 90% vs 90% with 6 (median horizontal error 8 m vs 15 m);
   aerial views 93% vs 90%, 93% vs 93%, 100% vs 100%; with 6 points 30 m off and σ given,
   67% vs 63% (ground) and 97% vs 90% (aerial). A fixed skyline σ × √max(1, K − 2) did
   no better (80%, 77%, 80% on the ground). Held out: ground 93% vs 83% with 3 points, 80%
   vs 83% with 6, 60% vs 53% with 6 points 30 m off; aerial equal with exact points, 67% vs
   73% with 6 points 30 m off. Only the 3-point gain stands out from the noise (±17 points).
   With 6 ground points it raised the estimated map σ (22 m vs 8 m held out), not yet understood.
3. A prior (per parameter, or per principal direction of the position) is kept only if it is
   consistent with the data within 3 combined sigma and the points alone determine that
   direction less well than it does. So over-determining points are not pulled by a prior.
4. The hypothesis with the most inliers, then the lowest misfit, wins. The misfit is the
   mean capped pixel error over skyline and control points together, so the skyline
   dominates it. Re-ranking the rendered hypotheses offline (K = 3, 4, 6; exact and 30 m map
   error, σ given; ground and aerial; dev and held out, n = 30 each, 720 cases) found few
   cases to gain: the rule picked one within 30 m and 1° whenever any was rendered, except in
   6 dev and 7 held-out cases. Weighing the skyline and point means equally recovered 4 dev
   cases and lost 2 net held out; the skyline weighted down by its balance factor, or the points
   alone, did no better. The result carries
   the data-only and posterior sigma, the weakest position direction, and where another
   point would help most (`suggest_point`).

`ctrl::options_for` picks the solve by what is known; the wasm solve op and the CLI use it,
and route one or two points with a skyline and a search radius to `ctrl1` (below).
The library `Session` runs `ctrl` only when `SessionOptions::ctrl` is set.

| points | solve |
|---|---|
| 0 | the prior-position solve (or a height or location search) |
| 1 | `ctrl1` with a skyline and a search radius; otherwise as above |
| 2 | `ctrl1` with a skyline and a search radius; else `ctrl` with a skyline and a height; otherwise as above |
| 3 or more | `ctrl`, height unknown unless given |

The experiments behind this are on the `experiments/pose-search` bookmark
(`docs/experiments/ctrl.md`, success = 30 m, 1° yaw and a height test). Synthetic aerial views with the
prior 0-2 km off and the height unknown, n = 30, `ctrl` vs the prior-position solve: 87% vs
13% with 3 points and 100% vs 13% with 6. GeoPose3K ground views, horizontal and yaw only,
as `ctrl` vs the prior-position solve with the position free: 3 points 80% vs 30% (height
unknown); 2 points on the ground 70% vs 27%. Two points with a GPS altitude, synthetic:
80% vs 30%. It takes about 2 s natively with 3 points, 4-5 s with 2. In
the browser engine 3-4 points took 5-10 s and 2 points 22-44 s, plus tile fetching (one
scene; every tile round reruns the solve). Those points had 2 px
noise and exact map positions.

Map errors. Each point carries a map σ (`ControlPoint::map_sigma_m`, m per horizontal
axis): its pixel covariance is σ_px² I + σ_map² J Jᵀ, J the projection's derivative along
the DEM surface, so a map error weighs on near points and hardly on far ones. A point may
instead carry a map ellipse (`ControlPoint::map_ellipse`: σ along a bearing and across it),
whose 2×2 covariance Σ_map replaces σ_map² I: σ_px² I + J Σ_map Jᵀ. A point sampled from a
ridge whose silhouette the photo shows is known across the ridge but not along it, so a pairing
with the wrong sample along the ridge costs little. The map error enters the
residual weights, the inlier test and the covariances that decide which priors are kept.
The web app sets it from the map zoom of each click (4 screen pixels in metres, at least
3 m; a pick in the 3D view from its distance and the view's angular pixel size). With ≥ 2
residuals beyond the pose's parameters (K ≥ 4), a map σ common to all points is also
estimated: the one that, added in quadrature to each point's own, brings the χ² at a
points-only fit to its degrees of freedom (`CtrlOptions::estimate_map_sigma`,
`CtrlResult::extra_map_sigma_m`). With ≥ 2 such residuals left after dropping a point
(K ≥ 5), it is taken over all points, leaving one out: the smallest of the K estimates
without point j, so one blunder can't inflate it; if it is > 0 the whole search is run
again with it. At K = 4 it is taken over the search's inliers only and the final fit is
re-solved with it. The χ² is taken at the
points' own fit, not the joint one: there a skyline, right or at odds with the DEM, makes
the points look worse than they are (on exact GeoPose3K points the joint-fit estimate read
26 m, the points-only one 10-13 m).

Every point moved 10 or 30 m in a random direction (dev split, n = 30 per cell, 10 each with
the prior 0, 50 and 300 m off; horizontal and yaw success; "σ given" is the true σ, shift/√2):

| views, points | exact | 10 m | 30 m | 10 m, σ given | 30 m, σ given |
|---|---|---|---|---|---|
| ground, 2 (`Ground`) | 70% | 73% | 47% | 67% | 47% |
| ground, 3 | 80% | 70% | 30% | 80% | 63% |
| ground, 4 | 80% | 63% | 33% | 77% | 63% |
| ground, 6 | 90% | 77% | 27% | 70% | 63% |
| aerial, 2 | 73% | 60% | 37% | 57% | 63% |
| aerial, 3 | 90% | 90% | 50% | 90% | 83% |
| aerial, 4 | 93% | 93% | 60% | 97% | 87% |
| aerial, 6 | 100% | 90% | 77% | 100% | 90% |

A given σ is the large gain at 30 m (+30 points from 3 points up). The estimate alone (the
"10 m" and "30 m" columns at K ≥ 4) helps less: at K = 6 and 30 m, 77% vs 47% without it on
aerial views but 27% vs 33% on the ground, and it costs nothing on exact points (90% and
100% either way). With σ given, it changes little (63% vs 60% on the ground at K = 4-6,
30 m). A cell's 95% interval is about ±17 points.

The inliers-only estimate is weak because the search, run with no extra σ, drops the points a
map error moved: on the ground with K = 4 and 30 m shifts, 22 of 30 final fits kept only 3
inliers, so nothing was left to estimate from. Taken over all points the estimate tracks the
error and gains a lot, but one blunder (one point's map position 300-1000 m off, as a wrong
pick) inflates it and the search then loses (exact points with a blunder: 90% → 30-37%);
capping it at 150 or 300 m lost most of the gain. Leaving one out holds against a single
blunder; at K = 4 only 2 residuals remain without a point, too few to tell a blunder from a
map error, so K = 4 keeps the inliers-only estimate. Inliers-only ("inl.") vs leave-one-out
("LOO"), with "+ blunder" the same cases with one point a blunder (n = 30 per cell, as above;
this run is after the 5 km point search, so its inliers-only figures differ a little from
the table above):

| views, points, shift | dev inl. | dev LOO | dev σ given | held-out inl. | held-out LOO |
|---|---|---|---|---|---|
| ground, 5, exact | 80% | 90% | | 80% | 87% |
| ground, 5, 10 m | 67% | 70% | 77% | 73% | 83% |
| ground, 5, 30 m | 27% | 43% | 60% | 37% | 53% |
| ground, 6, exact | 90% | 90% | | 80% | 93% |
| ground, 6, 10 m | 77% | 83% | 83% | 87% | 87% |
| ground, 6, 30 m | 37% | 53% | 67% | 47% | 60% |
| aerial, 5, exact | 97% | 100% | | 93% | 100% |
| aerial, 5, 10 m | 93% | 90% | 100% | 83% | 97% |
| aerial, 5, 30 m | 50% | 70% | 87% | 63% | 60% |
| aerial, 6, exact | 100% | 100% | | 97% | 100% |
| aerial, 6, 10 m | 90% | 100% | 100% | 80% | 97% |
| aerial, 6, 30 m | 67% | 87% | 97% | 57% | 73% |
| ground, 5, exact + blunder | 80% | 87% | | 80% | 73% |
| ground, 5, 30 m + blunder | 27% | 43% | | 20% | 23% |
| ground, 6, exact + blunder | 73% | 77% | | 80% | 77% |
| ground, 6, 30 m + blunder | 23% | 47% | | 37% | 33% |
| aerial, 5, exact + blunder | 87% | 90% | | 90% | 93% |
| aerial, 5, 30 m + blunder | 53% | 60% | | 40% | 43% |
| aerial, 6, exact + blunder | 90% | 93% | | 90% | 93% |
| aerial, 6, 30 m + blunder | 50% | 53% | | 57% | 50% |

Without a blunder, 22 of 24 cells are better or equal (up to +20 points), two are 1 case worse;
with one, dev is better in all 8 and held-out is even (61.8% vs 60.6% pooled, each cell
within 2 cases). A given σ is still ahead at 30 m. The rerun roughly doubles the ctrl time
when the estimate is > 0 (natively a median of about 0.3-0.5 s per search).

One point (`monoplot/src/ctrl1.rs`, `Session::search_ctrl1`). The location search finds
places by the skyline and adds the point afterwards; `ctrl1` has the point in the search from
the start. At each of 37 coarse sites within the radius, a panorama stack over the height
ladder gives, per candidate position and height, the rotation that maps the point's bearing
exactly (yaw and pitch slaved to the point, roll free); the skyline misfit ranks the seeds,
the best are solved jointly (skyline, point, priors) and re-rendered, and the last few are
polished at full resolution. Distinct places (> 60 m apart, at most 3) come back with
softmax weights. The point's pixel σ is its click noise widened by its map σ over the
distance (half of it vertically), a cheaper form of the J Jᵀ term above (for an ellipse,
its larger σ). The kept solution
is evaluated in place: its quality and a covariance with the position free come from one
zero-iteration pass of the prior-position solve at the best place.

K = 1, radius 2500 m, the prior 0, 50 and 300 m off (10 cases each; n = 30 per cell;
horizontal and yaw success; map shifts as above, σ given):

| views | split | `ctrl1` | location search | prior-position solve |
|---|---|---|---|---|
| ground, exact | dev | 47% | 50% | 47% |
| ground, 10 m | dev | 43% | 43% | 37% |
| ground, 30 m | dev | 33% | 20% | 27% |
| aerial, exact | dev | 60% | 50% | 23% |
| aerial, 10 m | dev | 57% | 50% | 20% |
| aerial, 30 m | dev | 47% | 23% | 20% |
| ground, exact | held out | 40% | 43% | 37% |
| ground, 10 m | held out | 53% | 47% | 40% |
| ground, 30 m | held out | 40% | 27% | 27% |
| aerial, exact | held out | 73% | 60% | 20% |
| aerial, 10 m | held out | 73% | 53% | 20% |
| aerial, 30 m | held out | 57% | 37% | 17% |

Pooled over the dev cells `ctrl1` succeeded where the location search failed in 30 cases
and the reverse in 15 (exact sign test p ≈ 0.04); held out 39 and 18 (p ≈ 0.007), 101/180
vs 80/180. Against the prior-position solve 55 and 21 (dev), 66 and 13 (held out).
The prior-position solve wins only with the prior at the truth (0 m: 100% on the ground).
On ground views the height fixed at the ground did not help reliably (dev 10 vs 7
discordant cases for it, held out 7 vs 9 against), so `Ground` is used only when asked for
and `Unknown` otherwise. Natively one case takes a median 11 s vs 28 s for the location
search (one thread). In the browser engine a search that lacked tiles is rerun after each
tile round; the rerun only polishes the places found before (no sites, no seed solves).
One scene (Gornergrat, point 50 m away, prior 500 m off; headless Chromium 157, three runs)
took 53 s of wasm over 4 rounds when every rerun searched afresh, 25 s over 3 rounds with
the polishing rerun (solve 81-91 s vs 110-116 s with the tile fetches; `ctrl1` 121 vs 127 m
off; the location search, in node, 12 s but 1.75 km off).

Beyond 2.5 km the radius covers more ground than 37 sites can, so the sites and the seed
solves grow with the area, (n − 1)·(R / 2500)² + 1 (at 5 km 145 sites and 477 solves). On
ground views at R = 5 km (K = 1, mixed map shifts, the prior 0, 1 and 3 km off; n = 30 per
split) the misses were search coverage: each wrong place scored worse than the right place
that a denser search found.

| sites, solves | split | > 200 m off | horizontal p90 | native s / case |
|---|---|---|---|---|
| 37, 120 | dev | 5 | 474 m | 6.3 |
| 145, 470 | dev | 2 | 114 m | 15.6 |
| 401, 120 | dev | 1 | 103 m | 23.0 |
| 37, 120 | held out | 2 | 96 m | 6.5 |
| 145, 477 | held out | 0 | 101 m | 15.7 |

Horizontal and yaw success did not change (dev 40-43%, held out 50% in both), and at 2.5 km
101 sites did no better than 37. In the browser engine (serial wasm) the 5 km search takes
about twice as long (Gornergrat scene 25 s vs 13.5 s), and that scene stays about 3 km off,
so its miss is not one of coverage alone.

Two points. `ctrl1` takes a second point (the rotation stays slaved to the first). With the
height unknown, each grid node gets its candidate heights from the angle the two points
subtend: the roots in log height of the misfit between that angle and the one of their
pixels (a 40-step scan, then bisection), or, where none crosses, the closest height if it is
within 3 click σ plus the angle's change over one grid step. Roll comes from the second
point, so the seed has no roll step; the seed cost gets a second-point term (0.1 ln(1 +
(e/4σ)²)) and the joint solve its two residuals. The reported horizontal σ
(`position_sigma_m`) is the east/north σ of the zero-iteration solve, widened by the
weighted spread of the places around the best one and by a 10 m floor in quadrature
(`ctrl::TWO_POINT_FLOOR_M`, also added to the `ctrl` σ with two points): without the
floor both were overconfident (median error / σ 1.7 for `ctrl1`, 1.3 for `ctrl`). Fitted
on the dev successes, a σ' = √((kσ)² + f²) came out as k = 0.75 (`ctrl1`) or 0.5
(`ctrl`) with f = 11 m: the floor carries the error the model leaves out (the z12 DEM,
truth and map), and the solved σ (median 8 m) adds little to it.

K = 2, radius 2500 m, the prior 0, 50 and 300 m off (n = 30 per cell, horizontal and yaw
success; the 10 m map shift with σ given; `ctrl` with the height unknown and with
`Ground`, both given the radius):

| views | split | `ctrl1` | `ctrl` | `ctrl`, `Ground` | location search |
|---|---|---|---|---|---|
| ground, exact | dev | 77% | 63% | 70% | 73% |
| ground, 10 m | dev | 67% | 57% | 67% | 70% |
| aerial, exact | dev | 83% | 73% | 33% | 77% |
| aerial, 10 m | dev | 83% | 57% | 23% | 77% |
| ground, exact | held out | 77% | 63% | 67% | 77% |
| ground, 10 m | held out | 77% | 57% | 63% | 77% |
| aerial, exact | held out | 77% | 50% | 47% | 60% |
| aerial, 10 m | held out | 70% | 43% | 37% | 60% |

Pooled over the dev cells `ctrl1` succeeded where `ctrl` failed in 23 cases and the
reverse in 5 (exact sign test p ≈ 0.001), 93/120 vs 75/120; against the location search 11
and 7. Held out 28 and 2 against `ctrl` (90/120 vs 64/120), 14 and 6 against the location
search (82/120). On ground views `ctrl1` with `Ground` tied it (dev 43/60 both, 8 and 8
discordant; held out 44/60 vs 46/60, 6 and 8), so
a known height is used when given, as with one point. With a 2σ test on the horizontal
error the floored σ held 90/93 `ctrl1` successes (67/93 without) and 96/120 of all
cases on dev, 90/90 and 98/118 held out (63/90 and 70/118 without); the misses are wrong places, which the returned places are for. Natively a case
takes a median 10 s (`ctrl` under 2 s, the location search 26 s).

Summits as control points (bench only; nothing in the solver or the web app). Would
clicking named peaks, which are easy to find in a photo, replace clicking arbitrary map
points? The bench (`--ctrl-place summit|summit-below`) takes DEM summits with a prominence
of at least 50 m within 30 km that are in view and not hidden, 200 m or more from the
camera: all of them, or (`summit-below`) only those not on the observed skyline (more than
0.2° from it). The pixel is the summit's projection at the true pose plus 2 px of noise,
which favours summits, and K points are picked by the farthest-point rule used for mixed
points. A median of 7 summits per ground photo were visible (3 of 30 had none) and 14 per
aerial view. Same runs as above (`ctrl1` for K = 1, `ctrl1` with two points for K = 2,
`ctrl` for K = 3; radius 2500 m, prior 0, 50 and 300 m off, height unknown; dev, n up to
30, success on horizontal error and yaw), paired on the cases where every placement found K
points:

| views, K | n | mixed points | summits | summits, below the skyline | summits vs mixed (+/-) |
|---|---|---|---|---|---|
| ground, 1 | 23 | 43% | 30% | 39% | 2/5 |
| ground, 2 | 20 | 70% | 30% | 35% | 2/10 |
| ground, 3 | 14 | 86% | 21% | 29% | 0/9 |
| aerial, 1 | 24 | 54% | 42% | 50% | 1/4 |
| aerial, 2 | 20 | 80% | 45% | 50% | 0/7 |
| aerial, 3 | 19 | 89% | 26% | 37% | 0/12 |

Against the same cases with no point (`ctrl1` with the point hidden, 37% ground and 50%
aerial over all 30), summits won and lost about equally (pooled over K = 1-3: ground 9 and
6, aerial 10 and 10). The summits' horizontal error stays at a median of 40-50 m whatever K
is, against 6-12 m for mixed points from K = 2. A summit is kilometres away and close to
the skyline, so it repeats what the skyline already says about the orientation, and 2 px
there is tens of metres. Mixed points include near terrain, which fixes the position. A
labelled-peaks layer would help a user find the orientation, not the position; held-out
runs were not made.

## 6. Session, projection and occlusion (`monoplot/src/session.rs`, `project.rs`)

- `Session` keeps the terrain, prior, panoramas, control points and latest solution, so
  refinement after each user click is cheap. Two panoramas are kept: one from the prior
  covering the solve's search sector, and one from the current camera for occlusion,
  re-rendered when the camera has moved more than a threshold.
- Projection of geographic geometry: lines are densified (maximum ground spacing), heights
  can be relative to the ground, vertices behind the camera end a run, and each run is
  split into visible and occluded pieces that share boundary vertices so they join on
  screen.
- Occlusion has two modes: a fast panorama lookup, and an exact per-point ray cast. The
  panorama test allows slack (terrain must exceed the line of sight by a margin, and
  terrain within a fraction of the target's distance never occludes it) so surface points
  do not hide themselves.
- Back-projection casts a pixel's ray onto the terrain.
- Each projected point carries a 1-σ pixel uncertainty from the pose covariance.

## 7. Camera height search (`monoplot/src/altitude.rs`)

Problem: for a photo from a small plane, a tower, or a summit the DEM smooths away, the
height above ground is unknown and can be anything from standing height to many
kilometres. The horizon, and so the skyline residual, depends on that height, and the
panorama must be rendered at some height before the solve.

Method:

1. A ladder of 17 heights above ground, roughly geometric from 1.6 m to 8 km (1.6, 5, 10,
   20, 40, 75, 125, 200, 300, 450, 650, 900, 1250, 1750, 2500, 4000, 8000 m), plus
   optional extra absolute altitudes (such as GPS).
2. At each rung, render a panorama at that height and run the full solve with position
   `Free`, so the height is a free LM parameter. Its vertical prior sigma is
   max(prior, 0.3 × height), a weak prior because the height is the thing being searched.
3. The ladder pass uses panoramas 3× coarser in azimuth and march step
   (`COARSE_FACTOR`): it only has to rank the heights and the renders are most of the
   search time.
4. Score = mean capped misfit (each point capped at 20 px, a missing skyline counts as the
   cap) over skyline points and control points, so solves against different panoramas
   compare fairly. Rungs that settle at the same height merge into one candidate.
5. Polish the best 3 candidates: the solve is linearised about the panorama's height, so
   if the height moved far, re-render there and solve again (up to 3 re-renders, stopping
   when the height settles to within 3% or 2 m, or the score stops improving). A candidate
   whose score exceeds 3× the best polished score plus 1.5 px is skipped.
6. Re-render the winner at full resolution and polish again.

Heights are clamped to at least 1 m above the ground. The search is exposed through the
wasm solve op as `altitude: auto|ground|search` and in the web UI.

Abandoned: fixed-height rungs followed by a golden-section refinement of the height. With
the height held fixed, the score's basin around the true height is narrower than the rung
spacing: for a camera 1500 m up, the 1250 m and 1750 m rungs both scored about 11 px, no
better than rungs far away, so the ladder could not even tell which bracket to refine.
Freeing the height inside the LM lets each rung's solve walk to the basin (both of those
rungs then settle within 15 m of the truth). The polish step exists because the
free-height solve is only first-order correct away from the rendered height.

## 8. Skyline detection (`skyline/src/detect.rs`, `mask.rs`)

Two routes produce a per-column skyline: `skyline_from_mask` from a sky-probability mask
(preferred when a segmentation exists) and `detect_skyline` from raw
RGB, which is what the web demo and the evaluation use. The detector runs on a
box-downscaled copy (at most 512 px wide):

1. Seed a sky colour model from the top band and a ground model from the bottom band.
2. Per pixel, the log-odds "ground rather than sky" combines: colour-and-texture
   histograms for both classes (clamped at ±5); a texture term, since sky is smooth at
   working resolution and rock and snow are not (the texture measure takes the smoother of
   the two half-windows on each side per axis, so a sky pixel beside terrain is not
   contaminated by it); and a robust fit of a smooth quadratic sky brightness l(x, y),
   with Tukey-biweight reweighting, whose darkness residual says how much darker a pixel is
   than the sky behind it. A hazy distant ridge is darker than the sky however hazy, while
   clouds and glare are brighter, so only darkness counts as evidence of ground.
3. Per column, the cost of a boundary at row b is the sum of the log-odds above b minus a
   colour edge bonus at b. A dynamic programme over columns with a truncated linear
   smoothness penalty finds the globally optimal path exactly (Viterbi-style), and
   forward-backward min-marginals give a per-column confidence. Columns below 0.2 are
   `None`.
4. Refit both models to the segmentation and repeat for 3 rounds (EM-style).
5. Optionally snap each row to the strongest colour edge at input resolution, with
   sub-pixel parabolic refinement.

Design rationale: the earlier detector (a heuristic; its code is only in version history)
had a median error of about 139 px against the depth skyline on the dev `t_px<5` subset.
The rewrite gets about 5.5 px. A global path, not per-column thresholding, is what
keeps a single wrong column from breaking the curve, and the models are re-estimated per
image because sky colour varies enormously between photos.

Latest change ("smooth-only top-band sky seed, `fit_core`"):

- The top band teaches the sky model only from pixels that are smooth enough for sky
  (texture below twice the floor), so a mountain that reaches the top of the frame no
  longer teaches the model that rock is sky.
- The brightness fit uses only sky pixels in the upper `fit_core` fraction (0.8) of each
  column's sky, so a hazy range just above a wrong, nearer boundary does not pull the fit
  towards itself.
- On the held-out split the p75 / p90 of the per-sample median |Δrow| went from
  34.5 / 118.5 px to 21.2 / 81.5 px. These numbers come from the change's tuning run; the
  tables in [geopose3k-eval.md](geopose3k-eval.md) (p75 / p90 about 31 / 117 px) predate
  it and have not been regenerated.

Known failure mode: in roughly a quarter of samples the detector locks onto another
boundary (nearer ridge, cloud edge, foreground object) and the solve then fits the wrong
curve. Ideas for this are in [future-explorations.md](future-explorations.md). Detector
parameters are tunable with `key=value` overrides (`DetectOptions::with_overrides`).

## 9. GeoPose3K evaluation

See [geopose3k-eval.md](geopose3k-eval.md) for the full protocol and tables [GeoPose3K].
In short, `monoplot-cli eval-geopose3k` scores the detector against the depth-map
skyline, and the pose solve from perturbed starts (yaw ±10–30°, pitch up to 4°, roll up
to 2°) using the ground-truth skyline, a 50 m offset start, and the detector's skyline. A
deterministic hash split (about 20% held out) separated detector tuning from evaluation.
The `--discover` mode scored 192 candidate pose conventions for `info.txt` and picked the
mapping now in `monoplot-cli/src/geopose3k.rs`, instead of trusting the README. The
dataset is used locally only: no photo or derived image is stored in the repository or
shown in the demo.

## 10. Web demo (`web/`)

- Engine in a module worker over WASM (`monoplot-wasm`); protocol in
  [../web/PROTOCOL.md](../web/PROTOCOL.md). The photo never leaves the browser. DEM tiles
  are fetched from Mapterhorn PMTiles (regional z13+ archives first, then the planet
  archive).
- On a cross-origin isolated page (COOP/COEP in `web/static/_headers`) the engine loads a
  multi-threaded build (`pkg-mt/`, the `threads` feature: rayon through
  `wasm-bindgen-rayon`, std rebuilt with atomics) that runs the per-bin marches, the
  per-site panoramas and seeding, the seed solves and the polishes in parallel, merged in a
  fixed order so the answers are bit-identical to the single-threaded build (`pkg/`, used
  anywhere else). Gornergrat K=1 at R=1.5 km, headless Chromium on 4 cores shared with
  other load (load average 3-6): solve wasm 5.3-10.7 s vs 13.3 s single-threaded, with all
  four pool threads busy through the search. Headless Firefox 160 runs it too (cross-origin
  isolated, same answer).
- 3D view (`web/static/terrain3d.js`, `terrainui.js`, `posecontrol.js`): a second,
  non-interactive MapLibre GL map with terrain, driven from the solved camera so it sits
  exactly over the photo. The horizontal FOV is converted to MapLibre's vertical one,
  MapLibre pitch = 90° + our pitch, and bearing = yaw. Modes are overlay (with opacity),
  side by side, and 3D only. The pose can be adjusted directly by drag and keyboard
  gestures, with a Move mode that translates the camera, and re-solved from there.
- Map (`web/static/mapview.js`): camera prior marker, view cone, heading handle, and the
  solved cone, over base layers Streets (OpenFreeMap), Satellite (Esri World
  Imagery) and Topo (OpenTopoMap). Attribution strings are in the source.
- Photo loading handles EXIF and HEIC (`exifr`, `libheif`).

## References

Verified means authors, title, venue and year were confirmed against a catalogue or
publisher record during this writing (November 2026).

- [Baatz] G. Baatz, O. Saurer, K. Köser, M. Pollefeys, *Large Scale Visual Geo-Localization
  of Images in Mountainous Terrain*, ECCV 2012, LNCS 7573, pp. 517–530,
  doi:10.1007/978-3-642-33709-3_37. Verified.
- [Saurer] O. Saurer, G. Baatz, K. Köser, L. Ladický, M. Pollefeys, *Image Based
  Geo-localization in the Alps*, IJCV 116:213–225, 2016, doi:10.1007/s11263-015-0830-0.
  Verified.
- [Baboud] L. Baboud, M. Čadík, E. Eisemann, H.-P. Seidel, *Automatic photo-to-terrain
  alignment for the annotation of mountain pictures*, CVPR 2011, pp. 41–48,
  doi:10.1109/CVPR.2011.5995727. Verified.
- [GeoPose3K] J. Brejcha, M. Čadík, *GeoPose3K: Mountain landscape dataset for camera pose
  estimation in outdoor environments*, Image and Vision Computing 66:1–14, 2017,
  doi:10.1016/j.imavis.2017.05.009; <https://cphoto.fit.vutbr.cz/geoPose3K/>. Verified
  (one catalogue gives a different page range; dblp and the project page agree with 1–14).
- [LandscapeAR] J. Brejcha, M. Lukáč, Y. Hold-Geoffroy, O. Wang, M. Čadík, *LandscapeAR:
  Large Scale Outdoor Augmented Reality by Matching Photographs with Terrain Models Using
  Learned Descriptors*, ECCV 2020, LNCS 12374, pp. 295–312,
  doi:10.1007/978-3-030-58526-6_18. Verified. Background only; not implemented.
- [Brejcha3DV] J. Brejcha, M. Čadík, *Camera Orientation Estimation in Natural Scenes
  Using Semantic Cues*, 3DV 2018, pp. 208–217, doi:10.1109/3DV.2018.00033. Verified.
  Background only; not implemented.
- [Bozzini] C. Bozzini, M. Conedera, P. Krebs, *A new monoplotting tool to extract
  georeferenced vector data and orthorectified raster data from oblique non-metric
  photographs*, International Journal of Heritage in the Digital Era, 2012 (from
  initialplan.md §6). (unverified: the journal article was not found; a related paper by
  the same authors, *A new tool for obtaining cartographic georeferenced data from single
  oblique photos*, exists in the CIPA heritage documentation archive.) WSL tool:
  <https://www.wsl.ch/en/services-produkte/monoplotting-tool/> (page exists).
- [Fischler] M. A. Fischler, R. C. Bolles, *Random sample consensus: a paradigm for model
  fitting with applications to image analysis and automated cartography*, Communications
  of the ACM 24(6):381–395, 1981, doi:10.1145/358669.358692. Verified.
- [Wahba] G. Wahba, *Problem 65-1: A least squares estimate of satellite attitude*, SIAM
  Review 7(3):409, 1965. Verified; the DOI was not settled (sources disagree), so none is
  given.
- [Kabsch] W. Kabsch, *A solution for the best rotation to relate two sets of vectors*,
  Acta Crystallographica A32:922–923, 1976, doi:10.1107/S0567739476001873. Verified.
- [Levenberg] K. Levenberg, *A method for the solution of certain non-linear problems in
  least squares*, Quarterly of Applied Mathematics 2(2):164–168, 1944,
  doi:10.1090/qam/10666. Verified.
- [Marquardt] D. W. Marquardt, *An algorithm for least-squares estimation of nonlinear
  parameters*, J. SIAM 11(2):431–441, 1963, doi:10.1137/0111030. Verified.
- [Huber] P. J. Huber, *Robust estimation of a location parameter*, Annals of Mathematical
  Statistics 35(1):73–101, 1964, doi:10.1214/aoms/1177703732. Verified.
- [Brown] D. C. Brown, *Decentering distortion of lenses*, Photogrammetric Engineering
  32(3):444–462, 1966. Verified for year, volume and issue; the page range comes from one
  bibliographic record only.
- [Bowring] B. R. Bowring, *Transformation from spatial to geographical coordinates*,
  Survey Review 23(181):323–327, 1976. Verified.
- [EGM2008] N. K. Pavlis, S. A. Holmes, S. C. Kenyon, J. K. Factor, *The development and
  evaluation of the Earth Gravitational Model 2008 (EGM2008)*, J. Geophys. Res. Solid Earth
  117, B04406, 2012, doi:10.1029/2011JB008916. Verified. Cited only as the planned geoid
  grid; it is not bundled.
- [Terrarium] Mapzen/Tilezen Terrain Tiles, Terrarium encoding
  (`(R*256 + G + B/256) − 32768`). The formula is verified through third-party
  documentation (the `terrain-codec` crate); Mapzen's own format page was not reached.
  (partly unverified)
- [PMTiles] Protomaps, PMTiles version 3 specification,
  <https://github.com/protomaps/PMTiles> (`spec/v3/spec.md`). Repository verified; the
  spec text itself was not opened. (partly unverified)

Not verified and not cited above: the refraction coefficient 0.13 (a conventional value),
and the other entries of initialplan.md §6 (Pic2Map, Smapshot, Golparvar & Wang, and so
on), which were not re-checked here.
