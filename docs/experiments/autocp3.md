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
1.00, IoU 0; raising the camera 20 m recovers most of them), and 2 lakes lie 19–23 km away,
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
@@RING2@@

A search was not run: the rule written beforehand was that the truth must beat nearby
poses first.

### SegFormer water (no truth)

SegFormer-B0 (ADE20K) misses most of these lakes. At 1024 px (aspect kept) against 512 px,
median IoU with the label on the 80 photos is 0.11 against 0.05 and recall 0.20 against
0.11; a quarter of photos exceed IoU 0.5 at either size. On 27 photos without a lake it
fires on 4 (1024 px) and 6 (512 px) at threshold 0.1. Higher resolution barely helps.

@@EDGES@@
