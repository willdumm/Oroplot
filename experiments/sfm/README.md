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
- IMG_3099 (89 frames) still has no good fit, even with the full 360 search: median |misfit|
  11-18 m, ~45% within 10 m, several basins with similar cost, the best 1.5-3 km from its 29 m
  GPS fix.
  `projcheck.mjs` confirms the reader's pose convention against COLMAP's observations.
- Since 3147 works, rigid-block suspects (stabilisation warps, rolling shutter) are less likely
  as the general cause. Open for 3099: clouds triangulated as points, or a different problem.
