# Lake region overlap and longer edge training (autocp3)

Workspace `autocp2` (same workspace, later commits), November 2026, after
[autocp2](autocp2.md). Two questions: does a region term (photo water mask against the
rendered DEM lakes) help the location search, and do edge detectors trained long enough
raise the control-point (CP) inlier rate? GeoPose3K: aggregate numbers only.

Code: `monoplot/src/lake_region.rs` (lakes from flat DEM regions, lake mask rendered through
the panorama's visibility profiles, signed-distance region deviance, unit tests),
`monoplot-cli lake-search` (`--diagnose`, `--ring`, search). Raw outputs, scripts and the
predictions written before each run: `/tank/data/scratch/round2/autocp3/`.

## Lakes

Every result in this section is **oracle** unless it says SegFormer: the water masks come
from GeoPose3K's label map, which is itself drawn from its DEM and the true pose.

### At the true pose: what the model gets wrong

80 photos with water. Intersection over union (IoU) of the DEM-flat lake pixels with the
label's lake pixels, at the true pose:

- Looking up GeoPose3K's own depth in our lake map (no rendering): median 0.69, and 0.88
  where at least 80% of the water is DEM-flat. So the lake map is adequate.
- Rendered by us: 0.46, and 0.67.
- Our DEM (z12) and GeoPose3K's differ by about 5 m in lake level (median absolute). Near
  shores (camera under 15 m above the lake) move by about 65 px of 1024; shores beyond
  400 m by 1–3 px. For near lakes, the best extra camera height (oracle) raises the IoU
  from 0.37 to 0.86.

**Far lakes (n 35, camera at least 60 m above the lake, at least 80% of the water
DEM-flat).** A 1–3 px level shift cannot explain their IoU, so the residuals were
checked case by case. They are bimodal, not a shore raster error: most cases reach 0.7–0.96, and the rest fail
outright. In about 6 cases the DEM's own foreground hides the whole lake (hidden fraction
0.43–1.00, IoU 0; raising the camera 20 m gives IoU over 0.6 in 3 of the 6), and 2 lakes lie 19–23 km away,
outside the 12 km lake map. Both are model faults, and both were cheap to fix: 25 km map
(25 m cells), and a lake panorama that ignores terrain nearer than 150 m (a value fixed in
advance, not tuned). The remaining low cases are mostly slivers (under 0.5% of the image).

### Does the term separate the truth from nearby poses?

Ring test: cost at the truth against 18 points at 30, 100 and 300 m around it, with the
orientation re-fitted at each (n 80; share of directions the truth beats; 95% bootstrap
over photos). Round 1 of this test, before the two fixes, with 80-column masks:

| variant | 30 m | 100 m | 300 m | truth beats all 100 m | truth cost, median |
|---|---|---|---|---|---|
| skyline only | 0.71 [0.67–0.76] | 0.88 [0.83–0.91] | 0.97 [0.93–0.99] | 0.60 | 14.8 |
| + lake, σ 6 px, bound 25 | 0.68 [0.63–0.73] | 0.86 [0.81–0.90] | 0.96 [0.93–0.99] | 0.57 | 30.3 |
| + lake, σ 12 px, bound 25 | 0.68 | 0.86 [0.81–0.90] | 0.96 | 0.57 | 27.3 |
| + lake, σ 6 px, unbounded | 0.64 | 0.79 [0.73–0.85] | 0.90 | 0.49 | 74 |
| + lake, σ 6 px, bound 25, free camera height | 0.66 | 0.87 [0.82–0.91] | 0.97 | 0.56 | 28.4 |

So at the true pose the oracle lake term was no better than the skyline at separating truth
from nearby poses (n 80).

Rerun once after the fixes, with the prediction written first: a random 40 of the 80 photos
(seeded order; cut from 80 for cost), and a variant in which the lake level is a nuisance
parameter: the offset applied to the lake term's panorama, chosen from −5, 0, +5, +10 m with a
5.5 m prior, and separate from the camera height used by the skyline. (One offset per
photo, not per lake; most photos show one lake.) Paired difference from the skyline, 95%
bootstrap over photos:

| group | variant | IoU at truth | 30 m | 100 m | 300 m |
|---|---|---|---|---|---|
| all (n 40) | skyline only (share) | – | 0.69 | 0.85 | 0.94 |
| | + lake, fixed level | 0.68 | −0.01 [−0.08, +0.05] | +0.00 [−0.02, +0.03] | +0.00 [−0.02, +0.03] |
| | + lake, free level | 0.67 | +0.01 [−0.06, +0.08] | +0.03 [+0.00, +0.06] | 0.00 [−0.04, +0.04] |
| far (n 20) | + lake, fixed level | 0.82 | −0.06 [−0.18, +0.07] | 0.00 [−0.04, +0.04] | +0.01 [−0.03, +0.06] |
| | + lake, free level | 0.82 | −0.03 [−0.15, +0.11] | +0.01 [−0.03, +0.04] | 0.00 [−0.05, +0.05] |
| rest (n 20) | + lake, fixed level | 0.46 | +0.04 [0.00, +0.09] | +0.01 [−0.02, +0.04] | 0.00 [−0.03, +0.03] |
| | + lake, free level | 0.45 | +0.05 [+0.01, +0.10] | +0.05 [+0.02, +0.09] | 0.00 [−0.06, +0.07] |

(IoU at truth is always rendered at zero level offset, so it does not show the free level's
improvement.) The fixes raise the far lakes' median IoU at the truth to 0.82, and the
fixed-level term is still no better than the skyline, far lakes included. A free level gives a small gain at
100 m only (0.85 to 0.88), from the near lakes, where the level error is largest; 1 of the 6
all-photo intervals excludes zero, just, with no correction for the number of comparisons.
It is a hint, not a result, and it is not a reason to search with this cost.

Reading: at the true pose the oracle lake term, with a fixed level, is no better than the
skyline at separating the truth from nearby poses (n 80 before the fixes, n 40 after). This is
a property of this cost and these DEMs (about 5 m lake-level disagreement between our DEM and
the one that drew the masks), so it does not say lakes carry no information.
Region overlap with a better water mask or DEM is **untested**, as is a properly
marginalised level per lake.

A search was not run: the rule written beforehand was that the truth must beat nearby
poses first.

### SegFormer water (no truth)

SegFormer-B0 (ADE20K) misses most of these lakes. At 1024 px (aspect kept) against 512 px,
median IoU with the label on the 80 photos is 0.11 against 0.05 and recall 0.20 against
0.11; a quarter of photos exceed IoU 0.5 at either size. On 27 photos without a lake it
fires on 4 (1024 px) and 6 (512 px) at threshold 0.1. Higher resolution barely helps.

## Edge networks trained longer

Labels: the photo offset of the truth-pose labels was measured first (200 photos): median
3.2 px of a ~768 px image, 31% within 2 px. Land edges nearer than 500 m carry no
signal (label AUC equals the same labels moved 12 px); edges beyond 10 km do. Training
therefore uses labels registered to each photo on sky edges alone, on the 903 of 1946 photos
that pass that gate, with land nearer than 500 m ignored. **Only 14 validation photos pass
the gate**, so the val curve is noisy and selecting the best checkpoint on it is weak: the
last checkpoint is used. Six photos can be memorised to F 0.93, so the model and loss fit.

Dev screen: 40 photos, start perturbed by 40–400 m, share of detected CPs within 5 px of
the truth. Intervals resample photos. The map post-processing (raw, floor, rank) was chosen on
val, not dev; rank won by 0.005 F, which is noise on 14 photos.

| map | val F | dev recall / precision | dev inliers | paired difference from pretrained tiny |
|---|---|---|---|---|
| oracle | – | 1 / 1 | 45% | – |
| tiny, pretrained | 0.363 | 0.35 / 0.24 | 20.1% [11–30] | – |
| mini (`small`), pretrained | – | 0.35 / 0.24 | 21.8% [13–32] | +1.8 [−2.5, +5.9] |
| tiny, 600 it (autocp2, floor) | – | 0.36 / 0.40 | 18.7% [10–29] | −1.4 [−7.2, +4.4] |
| tiny, 4000 it (last, rank) | 0.452 raw, 0.457 rank | 0.46 / 0.23 | 18.4% [11–27] | −1.7 [−8.5, +4.6] |
| TEED, 4000 it | running | | | |
| mini, 2600 it | queued | | | |
| MatchED on the best | queued | | | |

Tiny: val F went 0.363 → 0.447 in the first 250 iterations and stayed at 0.450–0.465 up to 4000
(validation loss flat too), so it was not still improving at the stop. No inlier gain on dev is visible,
and the interval allows −8 to +5 points. Recall at a fixed pixel budget rises
over the pretrained map for land edges beyond 2 km (2–5 km 0.34 → 0.51, 5–10 km 0.34 → 0.53,
10–20 km 0.46 → 0.68), about what the 600-iteration model already had (0.43, 0.51, 0.71); it did not
turn into better CPs. Whether a larger model, MatchED or different labels would do better is
untested. The held-out photos are untouched.
