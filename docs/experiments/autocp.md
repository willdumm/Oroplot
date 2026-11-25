# Automatic control points from rendered occlusion contours (autocp)

Workspace `autocp`, November 2026. Literature review and ranked shortlist:
[autocp-literature.md](autocp-literature.md) (this is its rank 1, with a first test of rank 2).
Code: `terrain-core/crates/monoplot/src/autocp.rs`,
`terrain-core/crates/monoplot-cli/src/autocp_probe.rs`. Raw outputs:
`/tank/data/scratch/autocp/` (probes) and `/tank/data/scratch/bench-pose/autocp/` (bench).

## Idea

Skyline-only fits leave a valley of near-equal poses (README finding 5): from the ground,
even the true position drifts 15 m and the height 5–11 m. The DEM predicts more than the
skyline: every silhouette ridge in front of a farther slope is an occlusion edge that the
photo usually shows. At the current estimate, render those ridges, find each one in the
photo, and hand the matches to the existing solve as control points (CPs): pixel ↔ 3D
point on the DEM, position free. Near ridges move by `f·Δpos/d` pixels when the camera
moves, far ones barely, so their relative shifts carry the position information that the
skyline lacks.

## What was built

- **Edge maps** (`EdgeMap`): Sobel gradient → non-maximum suppression along the gradient →
  strength min(1, magnitude / 95th percentile) on the thin pixels → a 1.2 px Gaussian
  spread renormalised so that a thin line peaks near 1. Sources: the photo's luma
  (`from_rgb`, 1.5 px pre-blur); the GeoPose3K depth map's log distance (the **oracle**,
  a perfect occlusion-edge detector that reads the truth: an upper bound); and, for the
  learned-edge test, `from_ridge` (a learned edge probability map, thinned across the
  ridge via the Hessian) and a monocular depth map (log disparity, like the oracle).
- **Contours**: `Panorama::ridges()` projected into the image at the estimate, linked
  across azimuth bins (`rendered_contours`), cut into 80 px segments, ridges nearer than
  300 m skipped (DEM error dominates there).
- **Score**: oriented chamfer, mean of edge strength × |cos| between the segment normal and
  the image gradient, over a window of 2D shifts sized by the expected parallax
  (`f·σ_pos/d + f·σ_ang`, 10–80 px).
- **Two detection modes**:
  - *independent*: a common image shift from the far segments, then each segment on its
    own with a ratio test (best vs best outside 6 px < 0.9);
  - *consistent* (default), hypothesise and verify: hypotheses = horizontal camera
    displacement (radius 250 m, step 25 m, at the estimate's AGL) × common image shift;
    each predicts every segment's shift by reprojecting its middle 3D point; votes = sum
    of (score − map median) over segments, 3×3 max-filtered; at the winner a segment
    becomes a CP if its best score within 3 px of the prediction is ≥ 0.2 and no score
    within 12 px beats it by > 10%.
- **Refinement** (`refine_with_autocp`): 2 rounds of detect → solve (skyline + CPs,
  position free, prior σ 100 m / 30 m / 3°), each round re-rendering at the latest pose.
- **Bench methods** (gp-ground only, they need the photo): `combo-autocp` (combo, then the
  rounds with photo-edge CPs), `combo-autocp-oracle` (oracle edges) and `combo-refine`
  (the same rounds without CPs: the control for "more solve rounds").
- **`autocp-probe`**: per case, from a start (combo's answer, the truth moved 40–400 m with
  the yaw re-fitted to the skyline there = `perturbed`, or the truth), it scores each
  detected CP against the truth (reprojection at the true camera < 5 px; 3D distance to
  the depth map's point < 20 m) and refines with and without the points. Aggregates only
  (GeoPose3K licence). `AUTOCP_PHOTO_EDGES` picks the photo edge source
  (`grad`, `grad:<σ>`, `ridge:<dir>`, `depth:<dir>`; see `photo_edges`).
- Unit tests: synthetic DEM with an oracle edge map (independent: 5 points, 4 within
  0.4 px; consistent: 8 points, all within 2.4 px), straight-edge ambiguity, contour
  linking, ridge-map thinning, resampling.

## Results

### Detection quality (probe, gp-ground dev n 40)

"inliers" = share of CPs within 5 px of where they project at the true camera. "sky" is
the control: the same two refine rounds without CPs. Success as in the bench (horizontal
< 30 m, height < max(5 m, 10% AGL), yaw < 1°); 95% Wilson intervals in brackets.

| run | edges | CPs/case | inliers < 5 px | success refined / sky-only | horiz med refined / sky m | yaw med refined / sky ° |
|---|---|---|---|---|---|---|
| perturbed, independent | photo gradient | 5.9 | 16% | 0 / 2 of 40 | 143 / 76 | 0.63 / 0.53 |
| perturbed, independent | oracle | 7.5 | 47% | 1 / 2 | 81 / 76 | 0.63 / 0.53 |
| perturbed, consistent | photo gradient | 7.3 | 16% | 1 / 2 | 165 / 76 | 0.96 / 0.53 |
| perturbed, consistent | oracle | 10.7 | 45% | 4 / 2 | 58 / 76 | 0.18 / 0.53 |
| from truth, consistent | photo gradient | 8.7 | 13% | 4 (4–23%) / 3 | 76 / 35 | 0.34 / 0.25 |
| from truth, consistent | oracle | 16.2 | 54% | 11 (16–42%) / 3 (3–20%) | 23 / 35 | 0.10 / 0.25 |
| perturbed, consistent | photo gradient, 3 px blur | 6.0 | 20% | 2 / 2 | 136 / 76 | 0.66 / 0.53 |
| perturbed, consistent | PiDiNet (learned edges) | 5.8 | 20% | 0 / 2 | 108 / 76 | 0.72 / 0.53 |
| perturbed, consistent | Depth Anything V2-S (log disparity) | 6.3 | 18% | 1 / 2 | 160 / 76 | 0.86 / 0.53 |

The last three rows are the photo-edge variants of the "perturbed, consistent" run (same
cases, same starts; its oracle rows reproduce exactly).

Detection takes 0.55–0.65 s per case (one thread).

Reading:

- **The matching machinery works when the edges are right.** With oracle edges, CPs
  roughly halve the yaw error and, from the truth, lift success from 3 to 11 of 40 (the
  intervals do not overlap). From a perturbed start the horizontal median drops from 76 to
  58 m.
- **Photo gradient edges are the bottleneck.** Only 13–16% of photo CPs are inliers
  (vs 45–54% for the oracle), and the refined pose is worse than skyline-only in 25–29 of
  40 cases. Texture, snow lines, shadows and forest edges outscore the silhouettes.
- Even the oracle from the true pose gives only 54% inliers: the remainder is the
  DEM / GeoPose3K-depth / camera-model mismatch, a floor that no photo edge map removes.

### End to end (bench-pose gp-ground, n 40, one thread)

All offsets pooled (0/100/300/1000 m, 10 each); success with 95% Wilson intervals; time is
CPU s per case (median). The CP methods start from combo's answer.

Dev split:

| method | success | horiz m med / p90 | \|Δh\| m med | \|yaw\| ° med / p90 | s/case |
|---|---|---|---|---|---|
| combo | 1/40 = 2% (0–13) | 40 / 337 | 14.5 | 0.12 / 3.2 | 6.4 |
| combo-refine (2 rounds, no CPs) | 3/40 = 8% (3–20) | 46 / 347 | 14.4 | 0.17 / 21.5 | 10.3 |
| combo-autocp (photo gradient) | 1/40 = 2% (0–13) | 107 / 343 | 22.1 | 0.27 / 9.0 | 11.2 |
| combo-autocp-oracle | 3/40 = 8% (3–20) | 35 / 339 | 8.7 | 0.12 / 9.3 | 9.3 |

Held-out split (run once, no tuning on it):

| method | success | horiz m med / p90 | \|Δh\| m med | \|yaw\| ° med / p90 | s/case |
|---|---|---|---|---|---|
| combo | 3/40 = 8% (3–20) | 45 / 245 | 14.5 | 0.12 / 0.33 | 7.5 |
| combo-refine (2 rounds, no CPs) | 3/40 = 8% (3–20) | 59 / 246 | 14.4 | 0.15 / 9.1 | 10.0 |
| combo-autocp (photo gradient) | 1/40 = 2% (0–13) | 71 / 260 | 13.6 | 0.34 / 3.6 | 11.2 |
| combo-autocp-oracle | 5/40 = 12% (5–26) | 40 / 141 | 10.0 | 0.09 / 0.76 | 7.6 |

Reading: with n 40 no success difference is significant (all intervals overlap); success
on gp-ground is low for every method (README: 4–5% at n 80). The medians and p90s say more.
Oracle CPs give the best horizontal error on both splits (held-out p90 141 m vs 245 m for
combo) and the best height error; photo CPs give the worst horizontal median on both. The
extra solve rounds alone (combo-refine) do not help and sometimes blow up the yaw (p90
9–21°): the CPs, not the rounds, carry the oracle's gain. The CP rounds add 1–5 s per case
to combo (detection ~0.6 s per round plus a re-render and solve).

## Learned photo edges (the rank-2 lever)

Since the oracle shows that the edge map is the bottleneck, we tried the obvious lever:
off-the-shelf learned maps, precomputed per photo by
`/tank/data/scratch/autocp/learned/run_edges.py` (ONNX Runtime, CPU) into `.f32` files that
the probe reads through `AUTOCP_PHOTO_EDGES`.

- **PiDiNet** (BSDS table-5 model, ONNX export `bdck/PiDiNet_ONNX`; photo resized to 768 px
  on the long side): fused edge probability → `EdgeMap::from_ridge`.
- **Depth Anything V2-Small** (`onnx-community/depth-anything-v2-small`, Apache-2.0;
  518 px short side): relative disparity → log → the same gradient/NMS path as the oracle,
  so a perfect monocular depth would reproduce the oracle.
- DexiNed (OpenCV zoo, 2024sep) was the first choice, but its quantised ONNX file does not
  run in ONNX Runtime 1.24 (malformed per-axis QDQ scales); not pursued.

Two measures on the same 40 dev cases. Edge agreement with the oracle (`autocp-probe
--edges-only`; recall = mean photo strength within 2 px of oracle edge centres, precision =
the reverse; the oracle marks only occlusion edges, so precision is low for every source):

| photo edge map | recall | precision | CP inliers < 5 px (probe) | model size | CPU s/photo (1 thread) |
|---|---|---|---|---|---|
| luma gradient, 1.5 px blur | 0.57 | 0.15 | 16% | – | included in the 0.6 s detection |
| luma gradient, 3 px blur | 0.45 | 0.17 | 20% | – | included in the 0.6 s detection |
| PiDiNet | 0.34 | 0.25 | 20% | 2.9 MB fp32 | 5.1 |
| PiDiNet-tiny | – | – | – | 0.3 MB fp32 | 0.7 |
| Depth Anything V2-S | 0.35 | 0.27 | 18% | 99 MB fp32 | 8.2 |
| oracle (GeoPose3K depth) | 1 | 1 | 45% | – | – |

CPU times were measured on a loaded 4-core machine (load ≈ 4), one ONNX thread, so they
overstate a quiet desktop by perhaps 1.5–2×; PiDiNet-tiny was only timed (5 photos), not
evaluated.

**Result: negative.** The learned maps nearly double the precision against the oracle
(0.15 → 0.25–0.27) but lose recall, and the CP inlier rate moves only from 16% to 18–20%,
the same as simply blurring the gradient more. The refined pose stays worse than
skyline-only (horizontal median 108–160 m vs 76 m). Generic contour detectors (BSDS) and
generic monocular depth do not single out the terrain's occlusion edges: they fire on
snow lines, forest edges and rock bands (PiDiNet) or blur distant ridges into one smooth
depth ramp (Depth Anything, whose relative depth is weakest exactly at the far ridges
that carry the parallax). The gap to the oracle (45%) is still almost all there.

Browser feasibility is not the obstacle: PiDiNet is 3 MB and PiDiNet-tiny 0.3 MB at under
a second per photo on one CPU thread, well within ONNX Runtime Web; Depth Anything V2-S is
99 MB (about 25 MB quantised) at several seconds. The obstacle is that neither model was
trained for this edge class.

## Why not a learned matcher first

- **Domain gap.** Stock dense matchers (LoFTR, RoMa, MASt3R) are trained for photo ↔
  photo. Our map side is a DEM render (depth, normals or a synthetic shade), and
  CrossLocate found that photo ↔ render matching needs training on that pairing. Without
  GeoPose3K-like training pairs we would be testing a model's transfer, not the idea.
- **Size and licence.** RoMa is hundreds of MB (a DINOv2 backbone), MASt3R about 1 GB and
  CC BY-NC-SA (non-commercial); LoFTR is ~45 MB but the weakest of the three on cross-domain
  pairs. None fits a browser download budget; an edge CNN is 1–50 MB.
- **The pipeline already isolates the missing piece.** Rendering, contour extraction,
  hypothesis-and-verify matching and the CP solve all work: with oracle edges they give a
  real gain. The only piece that fails is the photo's occlusion-edge map, so the smallest
  learned component that plugs in is an edge/occlusion map, and the oracle bounds what it
  can be worth. A dense matcher would replace working parts and keep the domain gap.
- **Browser.** A small edge or depth CNN runs in ONNX Runtime Web (WASM/WebGPU) in seconds;
  a dense matcher needs a GPU and memory we cannot assume.

## Dead ends

- Clamped thick edges (blur, then min(1, ·)) made the score a plateau with no peak: 0 CPs.
  Thinning (NMS) plus a renormalised spread fixed it.
- The independent ratio test keeps few points and, on photo edges, mostly wrong ones;
  hypothesise-and-verify keeps more (oracle 7.5 → 10.7 per case, from a perturbed start)
  at the same inlier rate.

## Verdict and next steps

**Mixed: the method works, its input does not yet.** Rendered-contour matching with
hypothesise-and-verify finds correct CPs when the photo-side edge map marks occlusion
edges (oracle: 45–54% inliers; held-out horizontal p90 141 vs 245 m, yaw median 0.09° vs
0.12°). Every photo edge map we have (luma gradients, PiDiNet, Depth Anything V2-S) gives
16–20% inliers, which makes the pose worse than skyline-only. Do not ship
`combo-autocp` with any of them.

Next steps, in order of value:

1. **Train (or fine-tune) an occlusion-edge detector on GeoPose3K-like data.** The oracle
   edge map is free supervision: every GeoPose3K / CrossLocate photo with an aligned
   depth map gives a per-pixel occlusion-edge label. Fine-tuning PiDiNet (3 MB; 0.3 MB
   tiny) on those labels is the smallest model that targets the right edge class and
   stays browser-sized. Measure it with `autocp-probe --edges-only` (precision against the
   oracle) and the probe's inlier rate; the target is the oracle's 45%. Hold out the
   bench's cases from training. **Tried in [autocp2.md](autocp2.md): negative.**
   Fine-tuned PiDiNet-tiny and TEED (with and without a MatchED head) reach precision
   0.40 against the oracle but still only 19–20% inliers; that write-up also tests lake
   shorelines as control points.
2. **Cheap combinations before training:** gradient × PiDiNet or × depth-edge product (each
   has different false positives), and dropping the skyline segments from the CP set (the
   skyline is already in the solve). Expect small gains: the variants here moved the
   inlier rate by at most 4 points.
3. **Score CPs over several places, not one estimate** (shortlist rank 5): the valley of
   near-equal skyline fits is wider than the 250 m hypothesis grid in some cases.
4. Even the oracle from the true pose reaches only 54% inliers: DEM and depth-map
   mismatch sets a floor, so weight CPs by ridge distance and keep the robust loss.
