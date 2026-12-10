# SfM block to DEM registration (experiment)

`monoplot-cli sfm-register` fits a COLMAP TXT model (one SIMPLE_RADIAL camera) to the DEM by a
7-DoF similarity. Residual: point height minus DEM height below it, divided by the point's
distance from the camera path (scale-invariant; plain metres let the block shrink onto the
surface). Soft barriers bound the scale (speed range × duration) and the yaw (compass ± range).
The DEM is sampled on a 10 m local ENU grid with Gaussian copies at 300/100/30 m: grid search
(position, yaw, pitch, roll, scale; vertical offset by median), then LM with a Cauchy loss
coarse to fine. `--map` writes a shaded-relief map. `points.csv` holds per-point misfits.

`monoplot-cli sfm-synth` ray-casts a known camera through a pixel grid and writes a COLMAP model
along a straight path in an arbitrary scaled, rotated frame.

## Results (2026-12-01, Kodiak z13 extract /tank/data/nobackup/scratch/sfm/kodiak-z13.pmtiles)

- Synthetic, exact points, 3 km search: the pose is recovered exactly, also off the search grid
  (yaw 83.3, pitch -27.7, roll 14, offset 600 m): cost 0.02 vs 68 for the next basin.
- IMG_3147 (49 frames, f = 1442 px and k1 = 0 fixed) fits well once all headings are searched:
  median |misfit| 3.1 m, 80% of points within 10 m, 94% within 30 m (r3147-all: 3 km radius,
  360 search, cost 13.6 vs 49.7 for the next basin). Frame 1: yaw 175.1, pitch -10.9, roll 2.6,
  885 m ASL, 198 m AGL, 51 m/s (99 kn, inside the true 90-120 kn). It matches the user's manual
  single-photo fit (yaw 174.4, pitch -10.0, roll 0.7, 889 m) and the skyline overlay lines up.
  The last frame is 40 m from the HEIC's GPS fix; the compass tag (57.2 mag) was off by ~118.
  Residuals are flat (|mean| < 1.5 m) by row, column and distance out to 2 km; points beyond
  4 km (264 of 25k) are biased +184 m. The earlier 3147 "failures" searched only 72 ± 25.
- IMG_3099 (89 frames) fits well too: median |misfit| 3.2 m, 85% within 10 m, 98% within 30 m.
  Frame 1: yaw 324.9, pitch -15.1, roll 3.4, 1085 m ASL, 433 m AGL, 61 m/s (119 kn), ~110 m
  from its GPS fix; the user's manual fit was yaw 323.8, pitch -16.8, roll 4.1, 1039 m.
  The full search first missed it: on the 300 m blur the grid scores the true basin 20.5 against
  17.2 for the best false one, so it was not among the 24 refined seeds. Fix: a prescreen keeps
  300 distinct grid basins, runs a short LM (15 iterations, 500 points) on the 300 m and 100 m
  levels, and refines the best 24 of those (`--prescreen`, `--seeds`). It costs ~4.5 s. With
  it the blind 3 km / 360 search finds 3099 (r3099-pre: cost 7.8 vs 31.8 for the next basin),
  and 3147 (r3147-pre) and syn2 (syn2/reg-pre) still come out as before.
- `projcheck.mjs` confirms the reader's pose convention against COLMAP's observations.
- Rigid-block suspects (stabilisation warps, rolling shutter) do not stop a 3 m fit; both
  earlier failures were search problems (compass prior, then grid ranking).
- Focal length: COLMAP's f = 1442 px at 1920 px wide is 67.3 deg horizontal. The stills
  (4032x2268, 26 mm equivalent) overlay correctly at 67.3 deg too, not at the 71.9 deg that
  the app derives from the 16:9 diagonal: Apple's 35 mm equivalent refers to the 4:3 sensor
  frame. Affects web/static/geo.js hfovFrom35mm and monoplot camera.rs from_35mm_equivalent.
- The still is not the last video frame: by image similarity it is frame 44 of 49 for 3147.
  The camera rolls ~0.7 deg between frames 44 and 49, which at the still's left edge (2016 px
  off centre at full size) is ~25 px. With frame 44's pose and the 67.3 deg FOV, the far
  skyline (snow ridges, tens of km) lines up with the photo as well as the near terrain. So
  a still's pose has to come from its own frame; better, register the still into the SfM
  block as an extra image with its own intrinsics.
- Still in the block (/tank/data/nobackup/scratch/sfm/still3147: run.sh, ba/ = TXT model, 50 images,
  0.31 px). `sfm-register` reads several SIMPLE_RADIAL cameras: the camera with the most
  images is the video (path, timing), the rest are extras, each written with its own
  intrinsics. BA with intrinsics free gives f ~1417 px and k1 0.022 for both cameras.
- Freeing focal in BA made the registration worse. With f 1417 the DEM fit of that block
  (r3147-still) has similar misfit (3.5 m) but pitch -10.06 and 902.5 m, and its skyline sits
  31-45 px (full res) above the photo's and 0-40 px to the side, uniformly over the 2.5 km and
  14 km ridges, so the error is in rotation. Point misfit barely separates pitch from altitude
  over terrain this flat-on: they trade along a valley, and the wrong focal moves the minimum.
- The skyline settles it (single-photo `solve` on the still, 1080p sky mask, scanning the
  values `solve` does not free from a skyline alone; focal is freed only with >= 4 control
  points): skyline rms is lowest at f ~1442 (1.9 px; 2.6 at 1417, 4.4 at 1380); focal and k1
  trade (1430/0.04 ~ 1442/0.03), but pitch stays within -9.20..-9.35 over all of them. With
  altitude scanned too, rms is lowest at ~885-895 m (1.37 px at 885), pitch -8.94 to -9.10,
  yaw 175.57, which is the old fixed-focal frame-44 pose (884 m, pitch -8.92). Full-res
  residuals at that pose are within about 10 px over the whole skyline.
- Holding focal at 1442 with k1 free (still3147/ba1442, r3147-still1442) did NOT fix it:
  still pitch -10.17, 905 m, skyline 46-58 px above the photo. The lever is k1 in BA:
  focal 1442 and k1 fixed at 0 (still3147/fix-0, r3147-fix-0) gives pitch -8.98, 889 m,
  misfit 2.94 m; k1 fixed at 0.03 (fix-0.03) gives -10.24, 906 m, misfit 3.48 m; video 0 /
  still 0.03 (fix-split) gives -9.49, 897 m. A nonzero k1 domes/tilts this narrow-baseline
  block, and the point misfit (2.9-3.5 m in all variants) cannot tell these poses apart,
  while their skylines differ by up to 60 px. The video frames are probably already
  distortion-corrected (stabilisation), so reconstruct them with k1 = 0.
- What works: the k1 = 0 block's frame-44 pose (884 m, yaw 175.54, pitch -8.92, roll 1.74),
  projected with the still's own k1 = 0.03, and yaw/roll re-solved from the skyline at that
  position (yaw +0.14 deg): skyline rms 1.67 px at 1080p; full-res offsets within ~10 px,
  except the 2.4 km ridge in the right corner (16-26 px, likely a few m of position). The
  distant peak at the left edge (25 px off with k1 = 0) is now within 5 px.

## Own pipeline: sfm-track (KLT) + sfm-ba (2026-12-01)

Work dir /tank/data/nobackup/scratch/sfm/klt. Poses are the registered frame (3147: f044, 3099 and
3072: f001), alt m / yaw / pitch / roll. Intrinsics f = 1442, k1 = 0 throughout.

- BA check: on COLMAP's own 2D observations, `sfm-ba` reproduces COLMAP's block (travel
  direction within 0.1 deg, relative rotations within 0.06 deg). An earlier version that
  anchored each point on its first ray with only an inverse depth biased the block 0.5-1.5 deg.
- IMG_3147 (KLT, 951 tracks, median 0.21 px): 878 m, 175.94 / -9.10 / 1.33; COLMAP k1 = 0
  block 889 m, 175.68 / -9.17 / 1.86. The frame's skyline prefers 175.54 / -9.08 / 2.06,
  so KLT is about as good as COLMAP (yaw +0.40, roll -0.7). Both are left with ~0.4 deg of
  yaw that point heights do not fix.
- IMG_3099: KLT 1073 m, 324.81 / -13.94 / 4.28 vs COLMAP 1085 m, 324.89 / -15.07 / 3.45. The
  gap is COLMAP's free k1 (0.0216): `sfm-ba` on COLMAP's observations at k1 = 0 registers to
  1073 m, 324.9 / -14.0 / 4.1, and with the observations undistorted by k1 it reproduces
  COLMAP's block. Same doming as above.
- Track count (3147): 300, 1000 and 3000 tracks give the same block (travel direction within
  0.13 deg, rotations 0.02 deg). A few hundred good tracks are enough. BA time (29 / 66 /
  21 s) depends on LM convergence, not on the number of points.
- Detector (3147): `--detector saddle` (Hessian saddles, sub-pixel at the gradient zero) gives
  the same block as Shi-Tomasi (0.07 deg) and pose within 0.3 deg (yaw 175.66, closer to the
  skyline; pitch -8.85). Tracking 30 s vs ~38 s, mostly because tracks are fewer and shorter.
- DEM-anchored stage (`sfm-ba --register`): 3147 DEM misfit 3.7 -> 2.3 m with reprojection
  unchanged; roll +0.25 deg, skyline rms 2.41 -> 2.13 px; yaw unchanged. A small gain.
- Clouds (IMG_3072, close pass at ~400 m AGL): 1164 m, 294.16 / -15.92 / 1.20 (single-frame
  skyline solve: 1194 m GPS, 296.7 / -18.3 / -3.4, poor fit). Cloud tracks triangulate km
  away, hundreds of m off the DEM. Registration already ignores them (distance-weighted
  residual + Cauchy): removing them there moves the pose < 0.2 deg. The DEM stage now drops
  points off the terrain by > `--cloud-px` (40 px of angle) before solving: 145 of 996 on
  3072 (pose -15.82 pitch, 1158 m), 2 of 951 on 3147 (no change). Cutting every track that
  starts in the top-left band (clouds plus distant terrain) instead gives -15.06 / 1146 m,
  so 3072's pitch depends on the distant points: weight points by their depth uncertainty
  (BA's 3x3 point blocks), not just 1/distance.
- Speed (3 threads): tracking 30-100 s per clip, BA 20-70 s, registration ~45 s. Not fast yet.

## Focal from EXIF (2026-12-02)

`sfm-ba --exif FILE` and `solve --exif FILE` (`exiftool -j` output) replace hard-coded
focals; `lens-focal` prints the value for scripts. `monoplot::lens` takes the lens focal
(mm) over the sensor width from `monoplot/data/lens_sensors.json`, keyed by EXIF
`LensModel` ("iPhone 6s back camera 4.15mm f/2.2" -> iPhone 6s, back), and falls back
to the 35 mm-equivalent when the camera is not listed or the two disagree by more than
6% (a 2x crop, another back camera, a resize). The table holds openMVG's iPhone rows
(through the XS, one width per model, read as the main back camera). TODO: source sensor
widths for iPhone 11 and later, per camera (main, ultra-wide, tele); until then those fall
back to the 35 mm-equivalent. Estimates carry a relative sigma (2% table, 4%
equivalent) for a future focal prior.

The table value differs from the 35 mm-equivalent by about 1% for both cameras here:
IMG_72xx-73xx (iPhone 6s, 1920x1440) 1629.4 vs 1608.6 px; IMG_30xx-31xx (iPhone 13 Pro,
not listed) 1442.2 px. Re-running the ten 2019 pairs (sfm-sweep) at 1629.4 keeps all in the
right basin; cost changes -2.3 to +2.3, except 7317-7318 44.8 -> 36.6 (yaw 107.1, pitch
-21.2, 1254 m), whose far skyline now lies on the photo's.

Why not fit the focal: on IMG_7317-7318 the sweep's registration cost falls steadily
with focal (1500 54.5, 1555 44.8, 1609 44.8, 1665 37.6, 1730 36.1) while the altitude
climbs (1131 -> 1365 m; GPS 1203). The point heights trade focal against altitude, so the
cost does not pick a focal: at 1730 the rendered skyline sits ~100 px above the photo's.
On nine other 2019 pairs 1665 changed the cost by -1.5 to +2.9 and broke 7300-7301
(yaw 312.6, 2 km from GPS). Freeing the focal needs a constraint that separates it from
altitude: the skyline term below, a tighter GPS altitude prior, or frames that rotate.

## Skyline term in sfm-register (2026-12-03)

`sfm-register --sky NAME=PATH` (repeatable; also passed through by `sfm-sweep`) refines the
best few DEM solutions with residuals between each listed frame's skyline and the DEM horizon
seen from its posed camera, and lets the main camera's focal move under the lens prior
(`--focal-prior`, `--focal-sigma`). Design notes are in the header of
`terrain-core/crates/monoplot-cli/src/sfm_sky.rs`.

Why: point-height residuals do not pin the block's pitch against its altitude over terrain
seen at a shallow angle. Above, intrinsics choices moved the registered pitch by 1.3 deg
and the altitude by 20 m while the median misfit stayed at 2.9-3.5 m; the skyline separated
them at once (30-60 px). A skyline spanning near (2.5 km) and far (14 km) ridges fixes the
rotation from the far band and the altitude from near-far parallax, and it would have caught
both the wrong focal and the k1 doming.

What it does:
- Detection is constrained to a band around the horizon each solution predicts
  (`--sky-band`, halved after the first round): the unconstrained detector follows a nearer
  ridge, a cloud bank or the wing on about a quarter of these photos.
- A frame is used only while its detected line has the predicted horizon's shape (a
  likelihood-ratio test against a straight line, columns counted per correlation length,
  false-alarm rate `--sky-alpha`). Flat sea horizons (7317-7318) fail it at the DEM pose,
  and the result falls back to the points alone.
- Points and skyline are both measured likelihoods: each with its own σ and correlation
  length (points over ground distance, skyline over columns), so thousands of correlated
  point heights do not overrule a clean skyline, and a ragged skyline does not overrule
  the points. Kept skyline columns are Gaussian (a coherent 14 px tilt must cost what it
  is worth); the first rounds use a Cauchy for a wider basin.
- Fits are compared (the solutions here, the turn offsets in `sfm-sweep`) under one
  reference noise model and over a fixed extent: the sharpest σ any fit measured, the most
  points and columns any fit had, and a column that does not count (gated, no horizon,
  frame dropped) costs the gate. Each of these fixed a wrong pick: under its own noise a
  bad fit counts fewer, broader observations and scores lower (7293-7294: a 16 m fit with a
  frame dropped beat a 2.5 m fit with both skylines at 4 px); a turn predicting no skyline
  paid nothing for it; and dropping a well-fitting frame cost less than keeping it where
  the detector's spread was large (7300-7301).

The free parameter the skyline mostly fixes is the turn of the two-frame block (rotation
about the axis between the cameras), which tracks barely constrain (4306-4340 inliers over
±0.375° on 7293-7294) and which couples to roll, focal and altitude.

Results on the ten 2019 pairs (`sfm-sweep`, EXIF focal, skylines of both frames; pose
yaw/pitch/altitude, median point misfit, median skyline miss per frame, X = frame dropped):

| pair | turn | yaw / pitch / up | points | skyline px |
|---|---|---|---|---|
| 7276-7278 | +0.938 | 335.1 / -7.6 / 1258 | 9.8 m | 3.6 / 2.9 |
| 7278-7280 | +0.563 | 333.3 / -12.5 / 1262 | 4.9 m | 3.9 / 4.4 |
| 7276-7280 | +1.688 | 334.8 / -7.6 / 1259 | 6.0 m | 3.7 / 4.1 |
| 7293-7294 | -0.188 | 151.5 / -16.0 / 1212 | 3.5 m | 4.1 / 3.6 |
| 7294-7295 | 0 | 146.2 / -17.8 / 1237 | 2.5 m | 6.7 / 6.5 |
| 7300-7301 | +0.563 | 235.9 / -21.2 / 1254 | 22.9 m | 11.4 / X |
| 7301-7302 | -0.375 | 230.7 / -15.7 / 1268 | 8.1 m | X / X |
| 7300-7302 | -0.375 | 234.3 / -21.3 / 1251 | 5.4 m | X / 2.1 |
| 7317-7318 | +2.063 | 107.4 / -21.3 / 1255 | 7.6 m | X / X (flat sea horizon) |
| 7334-7335 | 0 | 196.3 / -7.8 / 1222 | 5.6 m | 6.1 / 5.2 |

With the earlier scoring (each fit under its own noise) the skylines missed by 8-38 px on
seven of these pairs; overlays of every solution that changed were checked by eye. 7317-7318,
whose skylines are a hazy sea horizon, now returns the points-only solution. A sweep takes
2.5-7.5 min per pair with the skyline (about 50 min for the ten).
