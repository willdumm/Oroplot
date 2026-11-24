# Learned occlusion edges for automatic control points, and lakes (autocp2)

Workspace `autocp2`, November 2026, on top of [autocp](autocp.md). autocp showed that its
rendered-contour matcher works with oracle occlusion edges (45% of control points (CPs)
within 5 px of the truth) but not with any photo edge map (16–20%). This arm tries to close
that gap with edge detectors fine-tuned on GeoPose3K occlusion-edge labels, screens other
small zero-shot edge sources, and tests a different photo cue: lake shorelines.

**Correction (autocp3, November 2026).** The fine-tunes below ran 600 iterations (about one
pass over the 1900 photos at batch 4; 200 more for MatchED). They were undertrained, and
the labels had a median photo offset of about 3 px (measured later). They say what that
little training does, not what fine-tuned detectors can do. Longer training, the larger
PiDiNet sizes and a properly trained MatchED head were untested here;
[autocp3](autocp3.md) continues them.

Code: Python tools in `tools/occlusion-edges/` (`occlabels.py` labels, `split_ids.py`
split, `train_occ.py` training, `matched.py` MatchED re-implementation, `infer_occ.py` and
`zoo.py` inference, `screen.sh` / `stage.sh` screening, `capped.sh` resource cap,
`pyenv.sh` the nix Python with torch CPU; paths point at /tank); Rust
`monoplot/src/lake.rs`, `monoplot-cli/src/lake_probe.rs` (`lake-probe`), and
`--no-refine` (detection only) / `--photo-only` (skip the oracle pass) flags on
`autocp-probe`. Raw outputs: `/tank/data/scratch/autocp2/` (maps, probes, runs, logs).
No weights, photos or derived maps are in the repo (GeoPose3K licence: aggregate numbers
only).

## Licences

| component | licence | used how |
|---|---|---|
| PiDiNet (code and BSDS table-5 weights) | MIT, with a preamble asking for commercial use to be cleared with the authors (GitHub reports NOASSERTION) | fine-tuned; any product use needs the authors' consent |
| MatchED (CVPR 2026) | repository has **no licence** | none of its code; head and matching target re-implemented from the paper text (arXiv 2602.20689, CC BY 4.0) in `tools/occlusion-edges/matched.py` |
| TEED (BIPED weights) | MIT | zero-shot screen |
| LDC | repository has **no licence** | dropped, not run |
| SegFormer-B0 ADE20K (ONNX export by Xenova) | NVIDIA SegFormer licence: **non-commercial research only** | zero-shot screen (sky / water boundaries) |
| Depth Anything V2-Small | Apache-2.0 | zero-shot screen (depth discontinuities) |
| GeoPose3K | research licence, no redistribution | labels and evaluation; aggregates only |

## Resource limits

The machine (4 cores, 15 GB) was shared with two other agents at load ≈ 9–11. Every
training, inference and probe job ran through `tools/occlusion-edges/capped.sh`:
`systemd-run --user --scope -p MemoryMax=4G -p MemorySwapMax=1G -p CPUQuota=200%`, nice 19,
started only with > 5 GB available, one job at a time, 2 torch threads, no data-loader
workers (data streamed from disk), checkpoints (best and last only) and logs on /tank.
No job was OOM-killed; peak RSS in training was about 2 GB. All CPU times below were
measured under that load and overstate a quiet machine.

## Data

- **Labels** (`occlabels.py`): the oracle's rule on the GeoPose3K depth map: Sobel of
  log distance, 0.7 px blur, non-maximum suppression; strength ≥ 0.5 → edge, 0.2–0.5 →
  ignored, else background. Grid downsampled so the long side is about 768 px (the
  probe's grid). 1946 photos, 0.88% positive pixels.
- **Split** (`split_ids.py`): all 622 held-out ids (FNV-1a % 5 = 0), all 123 gp-ground ids
  that appear in any bench or probe CSV (43 dev, 80 held-out), and 500 more ids within
  1 km of any bench case are excluded; 1901 train, 45 val (20 used). `train_occ.py`
  asserts that no excluded id is used.

## Edge sources (probe, gp-ground dev n 40)

Same measures and cases as autocp's learned-edge table: edge agreement with the oracle
(`autocp-probe --edges-only`, recall / precision within 2 px) and the CP inlier rate
(share of detected CPs within 5 px of their projection at the true camera; perturbed
start, consistent detection, `--no-refine --photo-only`). About 6 CPs per case, so about
240 CPs per row: the 95% interval on an inlier rate near 20% is about ±5 points if CPs are
independent, but about ±10 when whole photos are resampled (corrected in autocp3; a paired
difference between two maps has about ±4–6).
Screening script: `tools/occlusion-edges/screen.sh`.

Fine-tuning: 600 iterations, batch 4, 256 px crops, Adam 5e-4 with cosine decay, RCF
class-balanced BCE on all side outputs (PiDiNet's own loss), ignore band from the labels.
MatchED: the head joins a further 200 iterations from the plain run's best checkpoint
(lr 2e-4), trained on the matching target (τ_d 4 px, τ_c 0.1, α 20). Wall time under the
cap: tiny 37 min (5.3 s/it at load ≈ 10), tiny + MatchED 18 min, TEED 13 min (1.2 s/it at
load ≈ 1.5). Peak RSS 1.3–1.9 GB.

"floor" = the map's per-photo median subtracted (p' = max(0, p − median) / (1 − median)).
The class-balanced loss leaves fine-tuned maps with a background of 0.29–0.37 (BSDS
PiDiNet: 0.01; TEED zero-shot: 0.44). The probe's ridge thinning then keeps texture on that
floor, so the fine-tuned rows are reported both ways; the floor is one fixed rule, not tuned.

| source | zero-shot recall / precision | zero-shot inliers | fine-tuned recall / precision | fine-tuned inliers | size fp32 | CPU s/photo, 1 thread | licence |
|---|---|---|---|---|---|---|---|
| PiDiNet-tiny | 0.35 / 0.24 | 20% | 0.50 / 0.28; floor 0.36 / 0.40 | 16%; floor 19% | 0.34 MB | 1.7–2.0 | MIT + commercial-use caveat |
| PiDiNet-tiny + MatchED head | – | – | 0.50 / 0.24; floor 0.35 / 0.38 | 16%; floor 19% | 0.42 MB | 2.3 | as PiDiNet; head is our code |
| PiDiNet-mini (`pidinet_small`) | 0.35 / 0.24 | 22% | not trained (tiny did not gain) | – | 0.74 MB | 3.5 | MIT + commercial-use caveat |
| PiDiNet full | 0.34 / 0.25 | 21% | not trained (tiny did not gain) | – | 2.84 MB | 11.7 | MIT + commercial-use caveat |
| TEED (BIPED) | 0.71 / 0.12; floor 0.39 / 0.18 | 11%; floor 15% | floor 0.34 / 0.40 | 20% | 0.24 MB | 1.3–1.8 | MIT |
| SegFormer-B0 ADE20K, sky/water/other boundaries | 0.17 / 0.56 | 22% | not trained (ONNX only here; non-commercial) | – | 15.3 MB | 1.3 | NVIDIA, non-commercial |
| Depth Anything V2-S, absolute log-disparity jumps | 0.26 / 0.21 | 6% | not trained | – | 99 MB | 8.2 (autocp) | Apache-2.0 |
| Depth Anything V2-S, log-disparity gradient (autocp) | 0.35 / 0.27 | 18% | – | – | 99 MB | 8.2 | Apache-2.0 |
| oracle (GeoPose3K depth) | 1 / 1 | 45% | – | – | – | – | – |

CPU times are the forward pass on the ~768 px grid, one thread; the first six zero-shot
rows ran at load ≈ 10, the later rows at load ≈ 1.5 (hence the ranges; tiny was 2.0 s at
load 10 and 1.4–1.7 s at load 1.5).

Reading:

- **Every source lands at 15–22% inliers**, inside one confidence interval of the
  luma-gradient baseline (16–20%) and far from the oracle's 45%.
- **After 600 iterations precision has risen, and the inlier rate has not followed.** On
  held-out-from-training dev photos it raises precision against the oracle from 0.24 to
  0.40 (PiDiNet-tiny with floor) and from 0.12–0.18 to 0.40 (TEED), at equal recall. The
  inlier rate moves from 20% to 19% (PiDiNet-tiny) and from 11–15% to 20% (TEED, which
  only catches up with PiDiNet). SegFormer's sky/water boundaries reach precision 0.56
  and still 22%.
- **MatchED added nothing in 200 iterations**: same recall, slightly lower precision, same inliers, and
  0.6 s more per photo. With 200 joint iterations its target (crisp one-to-one matches)
  had little time to act, so this is not evidence about MatchED at convergence.
- **Why precision did not convert (a hypothesis).** Recall stays at 0.34–0.36 for every source that has
  a clean background (as trained here): about two thirds of the oracle's occlusion edges (far ridges against
  slightly farther slopes, at low contrast) are not found by any detector, zero-shot or
  after 600 iterations. The matcher needs those, since the near-vs-far parallax lives
  in them; on this reading extra precision on the edges that are already found (mostly the skyline and
  high-contrast near ridges) would not add correct CPs.

Skipped steps (training order rule: next size only if the previous gains materially):
PiDiNet-mini and full fine-tunes, with and without MatchED, were not run because
tiny gained nothing in its 600 iterations (16–19% vs 20% zero-shot). That rule was too
strong for an undertrained tiny run, so the larger sizes are untested, not excluded. Of the non-PiDiNet sources only TEED was
fine-tuned: it is MIT, 0.24 MB and trainable in this environment; SegFormer screened best
zero-shot but we have it only as ONNX, and its licence rules out product use; the depth
discontinuity rule screened worst (6%). LDC was dropped (no licence).

## Lakes as pose constraints

A lake is a flat DEM region at a known height whose shoreline is usually crisp in a
photo, unlike the far ridges that no edge detector finds. Each shoreline pixel is a
control point at a known height; along a long shore the points span many distances, so
they carry the parallax that the skyline lacks.

Built (`monoplot/src/lake.rs`, 3 unit tests, all pass; `monoplot-cli lake-probe`):
water pixels from GeoPose3K's OSM label map (`labels_crop.png`, class `water`: an oracle
segmentation), placed in the world with the depth map at the true camera; the lake level
is the densest ±1.5 m window of their DEM heights (`flat_level`), and a water pixel
counts as lake if the DEM is within 1 m of that level 40 m east, west, north and south.
True shore pixels are lake-boundary pixels (`mask_boundary`, frame excluded) whose land
neighbour lies within 5% of the water's distance (not sky, not a nearer occluder). A
sample "has a lake" with ≥ 500 lake pixels and ≥ 40 shore pixels.

### Coverage (`lake-probe --all`, all 3111 GeoPose3K samples)

| | samples | share |
|---|---|---|
| any water label | 1370 | 44% |
| flat DEM lake with a visible true shore | 598 | 19% (120 of them held-out ids) |

For the 598: median lake distance 1.5 km (p10 82 m, p90 9.3 km), camera above the lake
level median 286 m (p10 1 m, p90 1303 m), median 890 shore pixels.

### Oracle pose test (gp-ground dev n 40)

13 of the 40 dev cases have a lake shoreline. From the probe's perturbed start (truth
moved 40–400 m, yaw re-fitted to the skyline; median start error 176 m), two solve
rounds as in autocp's refinement with (a) the skyline only, (b) shoreline CPs paired by
ICP (each image shore pixel with the nearest projected world shore point within 60 px,
re-paired each round; no known correspondences), (c) the true correspondences (up to 40
evenly spaced shore pixels with their world points: an upper bound). "better / worse" =
horizontal error at least 5 m smaller / larger than skyline-only on the same case.

| variant | success | horiz m med | \|Δh\| m med | \|yaw\| ° med | better / worse than sky |
|---|---|---|---|---|---|
| skyline only | 1/13 | 72 | 26.6 | 0.84 | – |
| shoreline, ICP pairing | 0/13 | 172 | 35.6 | 0.85 | 0 / 10 |
| shoreline, true correspondences | 4/13 | 2 | 11.0 | 0.06 | 12 / 0 |

Reading:

- **With correspondences the shoreline is a very strong constraint**: horizontal error
  under 10 m in 11 of 13 cases, yaw 0.06°. Part of this is circular (the world points
  come from the GeoPose3K depth map, which is consistent with the true camera by
  construction), so read it as the information content, not as achievable accuracy.
  The height stays 0.5–27 m off even then (median 11 m): the shore heights are the DEM's
  lake level, and the DEM and GeoPose3K's camera altitudes disagree by about that much.
  That is the same height floor that the skyline fits hit (README finding 5).
- **Without correspondences it fails.** From a start 40–400 m away the projected
  shoreline is tens of pixels off and mostly parallel to the image shore, so nearest-point
  pairing slides along it; the solve then locks the wrong pairs and ends worse than
  skyline-only in 10 of 13 cases (172 m vs 72 m median). The constraint needs a pairing
  that is invariant to the start, e.g. matching the shoreline's shape (curvature
  features, ends of the shore at occluders) or a lake-mask overlap score inside the
  location search, not ICP.
- 19% of GeoPose3K photos show a lake shore, so even a working version is a cue for a
  minority of photos, and it needs a water segmentation (SegFormer-B0's ADE20K water
  classes are a non-commercial option; the oracle labels were used here).

## Pose bench

Not run. The rule was to run the dev and held-out bench only if the CP inlier rate rose
materially; no edge source moved it beyond 15–22% (target 45%), and the lake ICP variant
is worse than skyline-only on the probe.

## Verdict and next steps

**No gain from edges at 600 iterations (undertrained; longer training untested), mixed for
lakes.** Fine-tuning small edge detectors
(PiDiNet-tiny, TEED; with and without a MatchED head) on 1900 GeoPose3K occlusion-edge
labels raises their precision against the oracle from 0.12–0.24 to about 0.40 but leaves
the CP inlier rate at 19–20%, inside the noise of the luma-gradient and zero-shot
baselines. No zero-shot source does better (best 22%: PiDiNet-mini, SegFormer-B0). Larger
PiDiNet fine-tunes were skipped by the training-order rule. In these runs the missing piece
is recall on low-contrast far ridges; whether longer training reaches them was not tested. A lake shoreline with
known correspondences pins the horizontal position, but ICP pairing from a 40–400 m
start does not find those correspondences.

Next steps, in order of value:

1. **Score the lake mask, don't pair it.** Inside the existing location search, add a
   term for the overlap between the photo's water mask and the rendered lake (a region
   score, insensitive to pairing), then use shoreline CPs only once the overlap has
   aligned the shore to within a few pixels. Test it with the oracle labels first, on the
   13 dev lake cases, then with SegFormer's water classes. (Done in autocp3.)
2. **For edges, target recall, not precision.** Train with the far-ridge positives
   up-weighted by depth (or on log-depth regression instead of edge classification), and
   measure the recall on oracle edges beyond 2 km. The probe suggests that precision alone
   is not the bottleneck.
3. The pixel-level ceiling stays: even the oracle edges reach 45–54% inliers, and even
   true shoreline correspondences leave about 11 m of height error, from the DEM /
   GeoPose3K mismatch.
