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
- Real IMG_3099 (89 frames) and IMG_3147 (49 frames): no good fit anywhere. Median |misfit|
  11-18 m, only ~45% of points within 10 m, several basins with similar cost, the best 1.5-3 km
  from 3099's 29 m GPS fix, at any heading (full 360 search). Fixing f = 1442 px and k1 = 0
  (re-extracted, ba_refine off) changes nothing, so it is not a radial-distortion bowl.
  `projcheck.mjs` confirms the reader's pose convention against COLMAP's observations.
- So the real blocks do not have the DEM's shape. Open suspects: Live Photo electronic
  stabilisation (per-frame warps, not a fixed pinhole), rolling shutter, or the DEM itself.
