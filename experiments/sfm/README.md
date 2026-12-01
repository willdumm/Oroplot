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

## Results (2026-12-01, Kodiak z13 extract /tank/data/scratch/sfm/kodiak-z13.pmtiles)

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
