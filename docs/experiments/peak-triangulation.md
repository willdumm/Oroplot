# Experiment plan: peak identification and triangulation

Status: E1–E3 run 2026-11-23, summit apexes as control points (peaks2) run 2026-11-24 (see both
Results sections); E4–E6 not started. Background and citations:
[autocp-literature.md](autocp-literature.md). Closest prior work in this repo:
[vote.md](vote.md) (skyline fingerprint voting) and [combo.md](combo.md) (the current best
search).

## Idea

Index the shapes of significant DEM peaks as seen from all viewing azimuths. Match the
prominent bumps of the observed skyline to that index, so that each bump gets a hypothesis
about which DEM peak it is. Then get the camera's position from the identified peaks
directly, instead of rendering whole panoramas and moving the camera around until the
whole skyline fits.

In terms of the review, this is a *landmark-keyed* index, where Baatz et al.'s contour words
and our vote.md use a *viewpoint-keyed* one (review §1). It is a hashing ("lost") mode that
gives control points rather than only a place (review, transferable idea 4). Its geometry
is that of Bansal & Daniilidis: landmark hypotheses, then a minimal solver, then skyline
verification (review §1 and rank 3 of §4). The difference from the review's rank 3 is that
peaks are identified by shape, not by projecting them with an already good pose.

## Two uses

**Mode 1: the area is known to tens or hundreds of km.** The index covers every
significant peak in the region and is built offline, once, independent of any prior. For a
distant peak, its silhouette is close to an orthographic projection along the line of
sight, so a scale-normalised profile per viewing azimuth (about 72 per peak) describes it.
Because the focal length is known, the angular size of a matched bump gives its distance d,
and the matched azimuth gives the direction from the peak to the camera. Each match
therefore votes for a blob on the map, about d long and extended along the line of sight
(d is loose, perhaps ±20%). Correct matches agree on one place; chance matches scatter.
The best cells are verified with the existing machinery (vote.md's skyline stacks plus
misfit rescoring). The main risk is distinctiveness: a single generic bump carries few bits.

**Mode 2: the location is known to 0.1–5 km.** This mode replaces blind search over
location and height:

1. *Identify.* Hash-match the observed bumps against peaks within about 50 km of the prior.
   A 5 km offset moves a peak 20 km away by about 14° in azimuth, so plain projection with
   the prior is not enough; matching by shape plus pairwise Δaz consistency is.
2. *Fit each peak on its own (coarse).* Shape and angular size do not depend on yaw and
   pitch, which are still unknown. For each identified peak, render only its local DEM patch
   from candidate (bearing, distance, height) and fit the observed segment. Each peak alone
   gives a rough camera position, used to check the identification and drop outliers.
3. *Resect (precise).* The Δaz between two identified *fixed* summits (below) does not
   depend on yaw and places the camera on a circle through both (inscribed angle theorem).
   Three summits give the horizontal position in closed form (Snellius–Pothenot resection);
   more summits give a least-squares fit. Avoid the danger circle (camera near the circle
   through all three).
4. *Height and pitch.* With the horizontal position fixed, use
   el_i ≈ atan((h_i − z)/d_i) − (1 − k)·d_i/(2R) − pitch,
   with k the refraction coefficient and R the Earth radius. Summits at different distances
   give z and pitch by least squares, with no height ladder.
5. *Polish.* Pass the summits as control points to the existing solve together with the
   skyline term.

## Which bumps count as peaks

Any bump, including a ridge shoulder, can be a large part of a skyline, so "peak" needs a
careful definition. There are two kinds of bump:

- **Fixed points** (sharp summits, pointed corners, notches): the 3D point that makes the
  bump stays the same over a wide range of viewpoints. Only these can be triangulated
  (step 3).
- **Sliding points** (rounded ridge tops, shoulders): the point on the ground that makes the
  bump moves along the ridge as the camera moves. They are still useful for identification
  (step 1) and for per-peak fits by rendering (step 2), but not for resection.

**When a summit is the visible top of its own bump.** A point Δh below the summit and s
nearer the camera hides it when Δh/s < (h_peak − z_cam)/d, the slope of the line of sight.
So the summit stays on top while the ground between it and the camera falls away more
steeply than the line of sight. Far, shallow views almost always pass. Close, steep views
often fail, and then a shoulder is the visible top. This can be precomputed per peak and
viewing azimuth as the range of distances and heights over which the peak is a fixed point,
and stored in the index.

The repo has no extraction of summits from the DEM yet (`monoplot/src/fingerprint.rs` finds
landmarks on skylines only). The experiment needs one: local maxima with topographic
prominence above a threshold, plus the fixed-point ranges above.

## Hypothesis: at short range, local shape gives the azimuth

A distant peak looks about the same over a wide range of viewing azimuths. At short range
(a few km), perspective and the peak's own surroundings — sub-summits, arms of the ridge,
shoulders, the cols on each side — change the silhouette quickly with the azimuth. The
proposal is to include a surrounding patch of the DEM surface, not just the summit, in the
per-peak shape. At short range this should turn step 2's bearing from coarse into useful
precision, which matters most where resection is weakest: near cameras with few summits
in view. Experiment E3 measures this.

## Experiments, in order

Benchmarks as in [../bench-pose.md](../bench-pose.md): `synth-air` and `gp-ground`, true
poses known. Each step can stop the experiment.

**E1. Geometry ceiling (no identification).** Project the true DEM summits that are visible
and are fixed points from the true pose. Add pixel noise (0.5, 1.5, 3 px), resect (step 3)
and fit height and pitch (step 4). Report horizontal, height and yaw error against the
number of summits and their geometry. Stop if the median horizontal error is not clearly
better than vote's 90 m and combo's 44 m on synth-air. Also try a DEM height error at the
summits (10–30 m, typical of SRTM-class data at sharp summits).

**E2. Supply of fixed points.** For each photo, count the summits that are above a
prominence threshold, pass the fixed-point test from the true pose, and lie on the observed
skyline within about 0.2°. Report the fraction of photos with 0, 1, 2 and 3 or more. Compare
with the cases where combo fails: vote.md and the README found the hardest cases are low
cameras and flat horizons with 0–3 landmarks.

**E3. Bearing information from local shape (the short-range hypothesis).** At the true
pose, render only the peak's DEM patch (radius r = 0.5, 1, 2, 5 km) and fit it to the
observed skyline segment while perturbing the camera's bearing from the peak at fixed
distance and height. The curvature of the misfit gives σ_bearing. Report σ_bearing (in
degrees, and in metres at the camera) against the distance to the peak (1–50 km) and r.
Do the same for distance and height. The hypothesis is that σ_bearing drops sharply below a
few km when r includes the surroundings. If it does, the per-peak fit (step 2) carries
position on its own and complements resection. Also compare the bearing information of
fixed and sliding peaks.

**E4. Identification.** Build the per-peak, per-azimuth index for peaks within 50 km of the
prior: orthographic far-field profiles for distant peaks, perspective renders of the patch
for near ones (following E3). Report top-1/5/10 retrieval of the true peak for each observed
bump, with and without pairwise Δaz consistency.

**E5. Mode 2 end to end.** A `bench-pose` method `peaks`: steps 1–5 above, with priors offset
100 m to 5 km (extending the suite's 0–1000 m). Compare with combo on success, error and
CPU time, and record where it fails (no summits, wrong identification, bad geometry).

**E6. Mode 1 (later, only if E4 is good).** Regional index plus voting on the map, with the
prior widened to 10–100 km.

## Existing code to build on

- `monoplot/src/fingerprint.rs`: skyline resampling and landmark detection (observed side).
- `monoplot/src/vote.rs`: `render_stack` (one march gives every height) and the voting
  index (reference for the hashing).
- `monoplot-cli` `bench-pose` and `BENCH_DIAG=1` (scoring at the true pose).
- The control-point path in the solve (`--ctrl`), for step 5.

## Results (E1–E3), 2026-11-23

Workspace `peaks`, jj change `utsyqyxt`. Raw outputs: `/tank/data/scratch/bench-pose/peaks/`
(`e12/` for E1/E2, `e3/` for E3). All numbers are held-out, n 80 per suite, the same cases
as combo's headline table in [README.md](README.md). GeoPose3K: aggregate numbers only.

### What was built

- `monoplot/src/peaks.rs` (unit-tested):
  - `grid_summits`: summits and topographic prominence of a height grid. Cells are added in
    descending height with union-find over 8-neighbours; the cell where two components meet
    is the key col of the one with the lower summit. The grid edge and no-data cells count as
    unknown higher ground, so prominences whose key col lies outside are lower bounds.
  - `dem_summits`: the same on the DEM's own pixels around a point (zoom chosen to keep the
    grid ≤ 4 M cells: z10, ≈ 50 m, for a 100 × 100 km square), each summit then moved to
    the highest finest-zoom pixel of its cell. About 1,100 summits with prominence ≥ 50 m
    per 100 × 100 km of Alps; 5–9 s per square on the shared machine (sorting and union-find
    of 3.6 M cells, then decoding z12 tiles to refine). This is an offline, once-per-region
    cost in the plan, not a per-photo one.
  - `los_clear`: the plan's fixed-point test for one viewpoint: nothing between the camera
    and the summit (sampled at the renderer's level of detail) rises above the line of sight.
    It catches both a nearer ridge and the summit's own flank (the shoulder case).
  - `patch_silhouette`: the upper silhouette of only the DEM within r of a summit.
  - `resect`: pose from ≥ 3 summits with known pixels. A 50 m grid over ±2 km around the
    prior scores horizontal-angle residuals (yaw fitted in closed form, pitch and roll from
    the prior), the best local minima are refined (least-squares Snellius–Pothenot), height
    and a pitch offset follow from the elevation angles by linear least squares (the plan's
    step 4), and a 6-DOF LM on all pixel residuals finishes (refraction and curvature through
    the camera model). 8–150 ms per photo depending on the number of summits.
- `monoplot-cli peaks-probe` (`monoplot-cli/src/peaks_probe.rs`): the oracle experiments
  on the bench-pose cases. It uses the truth, so it is a probe like `vote-probe`, not a
  `bench-pose` method: no `peaks` method exists yet (that is E5).

For each case: summits with prominence ≥ 50 m within 50 km of the true position, in the
true camera's frame and at least 200 m away; *visible* = `los_clear` from the truth (a fixed
point); *skyline* = visible and the observed skyline (median of the observed points within
±8 px of the column) within 0.2° of the summit's true pixel. Only skyline summits can be
seen in a skyline-only problem; visible summits below the skyline would need interior ridge
or peak detection in the photo.

### E2: supply of fixed summits

| skyline summits per photo (prominence ≥ 50 m) | 0 | 1 | 2 | ≥ 3 | median |
|---|---|---|---|---|---|
| synth-air | 19% | 16% | 6% | 59% | 5 |
| gp-ground | 20% | 14% | 5% | 61% | 4 |
| synth-air, any visible (also below the skyline) | 6% | 11% | 8% | 75% | 16 |
| gp-ground, any visible | 8% | 6% | 10% | 76% | 8 |

With a higher prominence threshold the supply drops fast (synth-air ≥ 3: 51% at 100 m, 42%
at 200 m, 20% at 500 m), so "significant peaks" must include small ones (50–100 m) to be
useful. By height (synth-air): ≥ 3 skyline summits in 36% of cameras below 30 m AGL, 58% at
30–300 m, 85% at ≥ 300 m. Low cameras are exactly where the supply is poorest, the same
cases that combo fails most (README finding 6).

Against combo's per-case results on the same held-out cases: combo succeeds in 4 of the 15
synth-air cases with no skyline summit, 8 of 18 with 1–2, and 19 of 47 with ≥ 3. On
gp-ground combo succeeds in 3 of 80 regardless of the count.

### E1: resection ceiling from the true summits

Observed pixel = the true projection of the DEM summit plus Gaussian noise per axis; map
height of each summit perturbed by the DEM error; resection from the bench prior (0–1000 m
off, height unknown, yaw ±30°); three noise draws per case and setting (240 trials). Cases
with < 3 summits count as failures in the success column; the error columns are over the
solved trials. Success is the bench's (horizontal < 30 m, |Δh| < max(5 m, 10% AGL),
|yaw| < 1°).

Skyline summits (what a skyline-only photo offers):

| suite | noise | DEM err | ≥ 3 summits | horiz m med / p90 | \|Δh\| m med / p90 | \|yaw\|° med / p90 | success |
|---|---|---|---|---|---|---|---|
| synth-air | 0.5 px | 0 | 59% | 12.7 / 130 | 6.5 / 45 | 0.02 / 0.22 | 35% |
| synth-air | 0.5 px | ±10 m | 59% | 15.2 / 116 | 14.1 / 70 | 0.02 / 0.22 | 28% |
| synth-air | 1.5 px | ±10 m | 59% | 43.1 / 368 | 20.7 / 142 | 0.06 / 0.53 | 18% |
| synth-air | 3 px | ±10 m | 59% | 57.5 / 622 | 35.9 / 244 | 0.11 / 0.96 | 8% |
| gp-ground | 0.5 px | 0 | 61% | 12.8 / 60 | 5.6 / 25 | 0.02 / 0.17 | 24% |
| gp-ground | 0.5 px | ±10 m | 61% | 13.6 / 56 | 14.4 / 91 | 0.02 / 0.21 | 10% |
| gp-ground | 1.5 px | ±10 m | 61% | 38.9 / 203 | 23.6 / 156 | 0.06 / 0.54 | 5% |
| gp-ground | 3 px | ±10 m | 61% | 70.1 / 369 | 31.2 / 308 | 0.11 / 1.16 | 1% |

All visible summits (if summits below the skyline could also be found in the photo):

| suite | noise | DEM err | ≥ 3 summits | horiz m med / p90 | \|Δh\| m med / p90 | \|yaw\|° med / p90 | success |
|---|---|---|---|---|---|---|---|
| synth-air | 0.5 px | ±10 m | 75% | 5.3 / 72 | 6.8 / 74 | 0.01 / 0.19 | 49% |
| synth-air | 1.5 px | ±10 m | 75% | 13.7 / 241 | 10.3 / 93 | 0.02 / 0.41 | 41% |
| gp-ground | 0.5 px | ±10 m | 76% | 4.9 / 43 | 7.7 / 50 | 0.01 / 0.15 | 25% |
| gp-ground | 1.5 px | ±10 m | 76% | 15.1 / 88 | 9.7 / 70 | 0.03 / 0.24 | 20% |

Baselines on the same cases: combo 39% success on synth-air (horizontal median 44 m), 4% on
gp-ground (horizontal median 44 m); vote's median 90 m.

Horizontal only (horizontal < 30 m and |yaw| < 1°, over all 80 cases; relevant for ground
cameras, whose height follows from the DEM once the position is right):

| | synth-air | gp-ground |
|---|---|---|
| combo | 48% | 26% |
| skyline summits, 0.5 px, DEM ±10 m | 41% | 44% |
| skyline summits, 1.5 px, DEM ±10 m | 24% | 23% |
| visible summits, 1.5 px, DEM ±10 m | 54% | 55% |

Geometry (synth-air, skyline summits, 1.5 px, DEM ±10 m, solved trials): horizontal median
198 m with exactly 3 summits, 137 m with 4–5, 60 m with 6–9, 31 m with ≥ 10; 463 m when the
summits span < 20° of azimuth, 96 m for 20–40°, 28 m for ≥ 40°. A 60° image rarely gives
the wide spread resection needs, and skyline summits are mostly distant (per photo, median
distance 16–17 km, nearest 9 km),
so a pixel of noise is tens of metres at the camera.

Checks. The large errors are information limits, not solver failures: in the synth-air
trials with ≥ 6 skyline summits and > 50 m error at 0.5 px, the final RMS is 0.2–0.5 px,
the noise level (unit test: exact recovery from an 800 m, 12° off prior without noise).
The resection itself is cheap: 8–150 ms.

Verdict on E1, by the plan's criterion (median horizontal error clearly better than vote's
90 m and combo's 44 m on synth-air): **passes only if a summit's apex can be located to
about 0.5 px** (median 13–15 m, about 3× better than combo on the 59% of photos that have
three skyline summits) and **fails at 1.5 px** (43 m, no better than combo). Overall success
is not better than combo's in either case, because 41% of photos have fewer than three
skyline summits and three summits in a narrow sector are poorly conditioned. What resection
adds is complementary: combo or the 0.5 px resection succeeds in 44% of synth-air cases (vs
39% for combo alone), and on gp-ground the resection gets the horizontal position within
30 m in 44% of cases vs 26% for combo. DEM height error (±10–30 m) hurts the height more
than the position.

Locating an apex to 0.5 px from a skyline with 1.5 px noise per column is plausible for
sharp summits (the apex column and row come from a fit over many columns), not for rounded
ones; real photos add DEM–photo mismatch at the summits (the gp-ground depth-map skylines
match our DEM to < 5 px, not 0.5 px).

### E3: bearing information from a summit's own DEM patch (the short-range hypothesis)

E1 and E2 do not pass cleanly (see the verdict above), but E3 was run anyway because it
tests the user's hypothesis directly and addresses where resection is weakest (few, near
summits). Method (`peaks-probe --e3`): for up to the 4 nearest skyline summits per case, at
the true pose, render only the DEM within r of the summit (`patch_silhouette`, 1 px
azimuth bins, finest zoom), keep the columns where that silhouette is the observed skyline
inside the image (within 3 px), and take every 4th column as the observation with 1.5 px
noise (as in the bench). Then move the camera around the summit (bearing), towards it
(distance) or up (height), re-render, and fit away an image shift (±12 px), a constant
elevation offset (pitch) and a linear tilt (roll). σ is the perturbation where Δχ² = 1,
interpolated on √χ², averaged over both signs; "–" means the median is beyond the largest
perturbation tried (20°, 40%, 250 m). r ≥ 0.8 × distance is skipped. Held-out synth-air
n 80 (710 summit × radius rows) and gp-ground n 40 (415 rows); 4–8 s per case.

σ of the bearing from the summit, as metres at the camera (median; n in brackets):

| distance | r 0.5 km | r 1 km | r 2 km | r 5 km |
|---|---|---|---|---|
| synth-air < 2 km | 43 (2) | 25 (2) | | |
| synth-air 2–5 km | 103 (18) | 28 (18) | 10 (17) | |
| synth-air 5–10 km | 715 (49) | 338 (50) | 52 (51) | 14 (35) |
| synth-air 10–20 km | – (67) | 2147 (73) | 446 (76) | 83 (77) |
| synth-air ≥ 20 km | – (35) | – (44) | – (46) | 638 (50) |
| gp-ground 2–5 km | 125 (3) | 17 (3) | 5 (3) | |
| gp-ground 5–10 km | 536 (29) | 210 (31) | 44 (31) | 8 (29) |
| gp-ground 10–20 km | – (55) | 856 (57) | 249 (57) | 38 (57) |
| gp-ground ≥ 20 km | – (13) | 5686 (15) | 3028 (16) | 812 (16) |

The same in degrees (synth-air): r 0.5 km gives 1.4–1.6° below 5 km and > 20° beyond
10 km; r 2 km gives 0.15° at 2–5 km, 0.42° at 5–10 km, 1.8° at 10–20 km.

Distance and height (synth-air, median σ): distance 2.0% (r 0.5 km) → 0.28% (r 2 km) at
2–5 km, 5.9% → 0.76% → 0.25% (r 5 km) at 5–10 km; height 104 m → 12 m at 2–5 km
(r 0.5 → 2 km), 66 m (r 2 km) → 17 m (r 5 km) at 5–10 km, and unconstrained (> 250 m)
by a 0.5–1 km patch beyond 5 km.

Without the skyline/frame mask (the whole patch silhouette, synth-air n 40, 3 summits per
case) the numbers are 4–10× smaller (r 2 km at 5–10 km: 11 m instead of 52 m; r 5 km at
10–20 km: 13 m instead of 83 m): much of a patch's silhouette is hidden behind other
terrain or outside the image, and counting it would overstate the information.

Reading:

1. **The hypothesis holds in its direction, and the surroundings carry the information.**
   At fixed distance, σ_bearing falls 10–50× from r 0.5 km to r 5 km, and at fixed r it
   falls sharply with proximity (r 2 km: 446 m at 10–20 km, 52 m at 5–10 km, 10 m at
   2–5 km on synth-air; 5–8 m below 10 km on gp-ground). The summit alone (r 0.5 km) gives
   a bearing only to 1.5–2° even at 2–5 km, i.e. ≈ 100 m. So a peak's *shape including its
   ridges and cols* does give useful bearing at short range; the summit point does not.
2. **But the "local" patch is not local any more where it helps.** A 2 km patch seen from
   3 km spans ±40° of azimuth, and a 5 km patch from 8 km ±40° too: at those sizes the
   per-peak fit is a fit of a large skyline segment, which is what combo already does with
   the whole skyline. The new part is the bookkeeping (identify the peak, then fit only its
   neighbourhood), not new information.
3. **Height is weakly constrained by one patch** (tens of metres below 10 km with r ≥ 2 km,
   unconstrained beyond), because a constant elevation offset (pitch) is fitted away; it
   needs summits at several distances (E1's step 4).
4. These are local (curvature) bounds at the truth for one summit at a time. They say
   nothing about ambiguity (other bearings that fit as well), which README finding 5 shows
   dominates the failures, and the per-summit bounds are not independent of each other or
   of the full-skyline fit.
5. Not done: the fixed-versus-sliding comparison (needs skyline bumps that are not DEM
   summits as patch centres; `Panorama::skyline()` local maxima would do), and patch fits
   from a wrong prior (only curvature at the truth was measured).

### Verdict and next steps

**Mixed.** Resection from DEM summits is cheap (≈ 10–150 ms once summits are known) and,
with sub-pixel apexes, about 3× more precise horizontally than combo on the ~60% of photos
with ≥ 3 skyline summits, and it complements combo (combo or resection: 44% vs 39% on
synth-air; horizontal < 30 m on gp-ground 44% vs 26%). At 1.5 px it is no better than
combo, 40% of photos (most low cameras) have < 3 skyline summits, and these are oracle
numbers: the summit identification (E4) has not been tried and is the plan's main risk.
E3 confirms that the surroundings of a near peak carry bearing to ~10 m at 2–5 km, but at
that patch size it is skyline-segment information combo already uses.

Recommended next steps, cheapest first:

1. **Summits as control points inside combo (plan step 5), with an oracle identification
   first**: add the true skyline summits' apex pixels (from the observed skyline, not the
   truth) as control points to combo's polish and measure the gain on the same held-out
   cases. This tests the complementarity seen in E1 without solving identification, and it
   tells how precisely apexes can be located from a noisy skyline (the 0.5 vs 1.5 px
   question that decides E1).
2. Only if that helps: E4 (identification by local projection from combo's answer plus
   Δaz consistency, which needs no shape index since combo is already within ~50 m most
   of the time), then a `peaks` bench method.
3. For ground cameras, take the height from the DEM at the resected position (AGL ≈ 1.6 m)
   rather than from the elevation angles: the horizontal resection is the strong part there.
4. The full shape index (Mode 1, E6) is not supported by these numbers: distant peaks
   (where most skyline summits are, median 16–17 km) carry little shape information per
   peak.

How to test the short-range hypothesis further (if wanted): repeat E3 from wrong priors
(bearing offsets of 1–20°) to see whether the patch misfit has a single basin, and compare
fixed summits with sliding shoulders as patch centres.

## Results (peaks2): summit apexes as control points, 2026-11-24

This section covers step 1 of the list above: locate the summit apexes on the observed skyline
and give them to the polish as control points. Workspace `peaks`, jj change `wszyptrm`. Raw outputs and scripts:
`/tank/data/scratch/round2/peaks2/` (`held/`, `dev/`, `tools/`, `PREDICTIONS.md`). Held-out
results are run once, n 80 for apex and polish, n 40 for slide and basin. Square brackets are
95% bootstrap intervals, paired by case, or resampling whole cases where a case has several rows.
GeoPose3K: aggregates only.

**Verdict.** No gain was shown for `fit`, the shape-fitted apexes, over either control on
either suite. The pre-registered condition for step 4 (automatic summit detection and
matching) is not met, so step 4 was not built.

### What was built

- `peaks.rs`: `apex_fit` (a rendered silhouette is shifted in the image until it fits the
  observed skyline; the summit's pixel is its projection plus the shift, with a covariance)
  and `apex_local_max`.
- `anneal.rs`: `polish_from`, combo's last polish rounds from a given camera, with control
  points carrying their own pixel covariance.
- `monoplot-cli peaks-apex` (`peaks_apex.rs`), steps `apex`, `polish`, `slide` and `basin`. All
  are oracle probes; there is no `bench-pose` method.

### What each row takes from the truth

| row | summit list | bump location | pixel | other |
|---|---|---|---|---|
| combo, rounds | none | none | none | none |
| fit | survey at truth | truth + 4 px jitter per axis | measured on the skyline | template from the current pose |
| fit15 | survey at truth | truth + 15 px jitter | measured | template from the current pose |
| fitest | survey at truth | projection in the current pose (no oracle) | measured | template from the current pose |
| fitT | survey at truth | truth + 4 px jitter | measured | template rendered from the truth |
| bare | survey at truth | truth + 4 px jitter | skyline local maximum within 16 px | |
| true05, true15 | survey at truth | | **truth + 0.5 / 1.5 px noise** | oracle references |
| slide, basin | survey at truth | | | true orientation; basin also takes its column mask, and its height when fixed, from the truth |

`rounds` is the same two outer iterations of polishing without points. With no point found, `fit` is
identical to `rounds` (checked: 21 of 21 and 19 of 19 cases).

### Apex precision (held-out)

Shape fit, half-width 4°, template from the truth, bump location truth + 4 px:

| suite | detected | per-axis median px | \|dx\| median / p90 | \|dx\| > 6 px | \|dy\| median / p90 | median \|z\| in x (0.67 expected) |
|---|---|---|---|---|---|---|
| synth-air | 0.60 of 822 | 0.46 [0.39,0.52] | 1.06 / 7.00 | 12% | 0.28 / 0.67 | 1.38 |
| gp-ground | 0.74 of 739 | 0.84 [0.68,1.04] | 1.22 / 3.66 | 4% | 0.63 / 1.64 | 3.13 |

The jittered start is 2.7 px and the bare maximum 2.7–3.0 px per axis, so the fit does measure
something. The template from a camera 100 m away is as good (0.52 and 0.85). The
stop rule (> 1.5 px on synth-air) was not met, so the polish was run.

**The per-axis median flatters the method.** It pools dx and dy, and dx, the axis that fixes
the bearing, is 2–4× worse. The dx core is σ ≈ 1.6 px (1.48 × median), E1's 1.5 px case, which
E1 already found no better than combo, not its 0.5 px case. **The fit covariance is overconfident**:
about 2× on synth-air and 4–5× on gp-ground in x. The polish therefore needs a σ scale.

### Polish (held-out; primary σ scale ×4)

×4 was fixed in `PREDICTIONS.md` before any held-out polish run, from an interim dev look
(synth-air, 35 of 60 cases). Both suites have 80 cases, 17 arm rows per case, no missing,
duplicate or non-finite rows, and every comparison uses the same 80 cases. Success is the
bench's; the ratio is of horizontal errors (geometric mean, floor 1 m; < 1 is better).

synth-air:

| arm (oracle inputs: see above) | points | success | horiz med m | Δ success vs rounds | ratio vs rounds | Δ success vs combo | ratio vs combo |
|---|---|---|---|---|---|---|---|
| combo (no oracle) | – | 0.388 | 44.0 | +0.025 [−0.037,+0.087] | 1.00 [0.87,1.15] | | |
| rounds (no oracle) | – | 0.362 | 43.6 | | | −0.025 [−0.087,+0.037] | 1.00 [0.87,1.15] |
| **fit ×4 (primary)** | 6.0 | 0.400 | 32.2 | **+0.037 [−0.013,+0.100]** | **0.92 [0.75,1.11]** | **+0.013 [−0.037,+0.075]** | **0.92 [0.73,1.12]** |
| fit ×1 | 6.0 | 0.375 | 40.5 | +0.013 [−0.062,+0.100] | 1.00 [0.77,1.25] | −0.013 [−0.100,+0.062] | 1.00 [0.77,1.26] |
| fit15 ×4 | 6.4 | 0.400 | 31.7 | +0.037 [−0.037,+0.113] | 0.92 [0.77,1.09] | +0.013 [−0.050,+0.075] | 0.92 [0.75,1.10] |
| fitest ×4 | 6.4 | 0.388 | 56.1 | +0.025 [−0.037,+0.100] | 1.06 [0.88,1.30] | +0.000 [−0.062,+0.062] | 1.06 [0.87,1.31] |
| fitT ×4 | 6.2 | 0.375 | 36.3 | +0.013 [−0.062,+0.087] | 0.88 [0.74,1.03] | −0.013 [−0.075,+0.050] | 0.88 [0.74,1.04] |
| bare ×1 | 5.7 | 0.312 | 48.7 | −0.050 [−0.125,+0.025] | 1.29 [1.03,1.61] | −0.075 [−0.163,+0.000] | 1.29 [1.05,1.59] |
| bare ×4 | 5.7 | 0.425 | 30.2 | +0.062 [+0.013,+0.125] | 0.87 [0.77,0.98] | +0.037 [−0.025,+0.100] | 0.87 [0.75,1.01] |
| true15 ×4 (oracle pixels) | 10.3 | 0.463 | 26.4 | +0.100 [+0.037,+0.175] | 0.70 [0.56,0.83] | +0.075 [+0.013,+0.150] | 0.70 [0.55,0.86] |
| true05 ×4 (oracle pixels) | 10.3 | 0.625 | 13.7 | +0.263 [+0.175,+0.362] | 0.43 [0.33,0.54] | +0.237 [+0.150,+0.338] | 0.43 [0.33,0.56] |
| true05 ×1 (oracle pixels) | 10.3 | 0.575 | 18.1 | +0.212 [+0.113,+0.312] | 0.52 [0.40,0.66] | +0.188 [+0.087,+0.287] | 0.52 [0.39,0.67] |

gp-ground (success is at its floor: read the ratio):

| arm | points | success | horiz med m | Δ success vs rounds | ratio vs rounds | Δ success vs combo | ratio vs combo |
|---|---|---|---|---|---|---|---|
| combo (no oracle) | – | 0.037 | 45.0 | −0.013 [−0.037,+0.000] | 0.99 [0.91,1.07] | | |
| rounds (no oracle) | – | 0.050 | 49.5 | | | +0.013 [+0.000,+0.037] | 1.01 [0.93,1.09] |
| **fit ×4 (primary)** | 6.6 | 0.037 | 46.6 | **−0.013 [−0.050,+0.025]** | **0.96 [0.90,1.03]** | **+0.000 [−0.037,+0.037]** | **0.97 [0.90,1.04]** |
| fit ×1 | 6.6 | 0.062 | 51.5 | +0.013 [−0.025,+0.062] | 1.05 [0.92,1.18] | +0.025 [−0.025,+0.075] | 1.06 [0.94,1.18] |
| fit15 ×4 | 6.8 | 0.062 | 47.8 | +0.013 [+0.000,+0.037] | 1.00 [0.92,1.08] | +0.025 [+0.000,+0.062] | 1.01 [0.94,1.08] |
| fitest ×4 | 6.7 | 0.037 | 47.8 | −0.013 [−0.050,+0.025] | 1.02 [0.96,1.07] | +0.000 [−0.037,+0.037] | 1.03 [0.95,1.12] |
| fitT ×4 | 6.9 | 0.050 | 46.1 | +0.000 [−0.037,+0.037] | 0.92 [0.83,1.00] | +0.013 [+0.000,+0.037] | 0.93 [0.86,1.01] |
| bare ×1 | 4.5 | 0.025 | 49.5 | −0.025 [−0.075,+0.025] | 1.07 [0.96,1.20] | −0.013 [−0.050,+0.025] | 1.08 [0.94,1.24] |
| bare ×4 | 4.5 | 0.050 | 47.7 | +0.000 [+0.000,+0.000] | 0.95 [0.86,1.01] | +0.013 [+0.000,+0.037] | 0.96 [0.88,1.04] |
| true15 ×4 (oracle pixels) | 9.2 | 0.075 | 37.1 | +0.025 [−0.025,+0.075] | 0.77 [0.66,0.88] | +0.037 [−0.013,+0.100] | 0.78 [0.67,0.90] |
| true05 ×4 (oracle pixels) | 9.2 | 0.113 | 29.7 | +0.062 [+0.013,+0.125] | 0.59 [0.48,0.70] | +0.075 [+0.025,+0.138] | 0.59 [0.48,0.71] |
| true05 ×1 (oracle pixels) | 9.2 | 0.212 | 23.7 | +0.163 [+0.087,+0.250] | 0.47 [0.36,0.60] | +0.175 [+0.100,+0.263] | 0.47 [0.37,0.62] |

Splits by combo's error (< 100 m, n 53 and 61; ≥ 100 m, n 27 and 19) and by summit count
(≥ 3, n 47 and 49) show no `fit` ×4 interval excluding no gain either. An interval with an
end printed as ±0.000 is degenerate (few discordant cases), not evidence.

What this shows: even when told which summits are in view and roughly where, the measured
apexes do not help beyond what the intervals allow. What it does not show: that there is no gain. Success
differences up to about +0.10 (synth-air) and error reductions up to 25% (synth-air) or 10% (gp-ground) fit
the data. Nor does it test automatic matching, which was never run and could only
take information away from these oracle arms. A different localiser (e.g. from image pixels, not the extracted skyline) is
untested.

### Where the gap between `fit` and `true05` comes from

Horizontal-error ratios, ×4, paired, n 80:

| comparison | isolates | synth-air | gp-ground |
|---|---|---|---|
| fit / true05 | the whole gap | 2.13 [1.65,2.88] | 1.64 [1.36,1.98] |
| true15 / true05 | pixel noise 0.5 → 1.5 px, same points, unbiased | 1.62 [1.40,1.89] | 1.32 [1.17,1.50] |
| fit / true15 | the rest: lost points, tails, bias, shared skyline noise | 1.32 [1.04,1.69] | 1.25 [1.10,1.44] |
| fitT / fit | template rendered from the wrong pose | 0.96 [0.81,1.12] | 0.96 [0.91,1.01] |
| fit15 / fit | coarser oracle bump location | 1.00 [0.89,1.14] | 1.04 [0.98,1.13] |
| fitest / fit | no oracle bump location | 1.16 [0.95,1.42] | 1.06 [1.00,1.14] |

1. **Apex pixel noise is the largest identified part**: on a log scale, 64% of the gap on synth-air and
   56% on gp-ground is already there when true pixels get 1.5 px noise, about the dx core of the fit. This is
   attribution by matching noise levels, not a direct measurement.
2. **Template bias differs by suite.** Summits of one photo share little error on synth-air: the case-common
   part of the variance (clipped at 3 px, cases with ≥ 4 summits) is 6% in both axes, and the median signed error is 0.0 px. There
   the observed skyline and the template share a DEM and renderer, so this is optimistic by construction. On
   gp-ground it is 45% (dx) and 71% (dy), with median dx −0.6 and dy +0.6 px: a systematic offset from DEM,
   depth-map or GT-pose error. More pixels do not average it out. Rendering the template from the
   true pose (`fitT`) does not remove it or improve `fit` significantly, so wrong-pose templates are not
   the problem.
3. **Correspondence was only partly tested.** Dropping the oracle bump location costs little
   (fit15 nothing; fitest 1.16 and 1.06, intervals including or touching 1), and it is no help either, so `fit` was not being
   rescued by that oracle. But 23% (synth-air) and 12% (gp-ground) of detected apexes are more
   than 3 px off in x *with* the oracle location, a heavy tail that looks like the
   silhouette locking to the wrong part of a ridge, or sliding along it; I did not inspect these. Which DEM summit a bump is, the real matching
   problem, is given in every arm.
4. **Missing points.** `fit` has 478 of true05's 822 points (synth-air) and 531 of 739 (gp-ground). No arm used
   true pixels for just the detected summits, so this is not separated from tails and shared noise. The
   post-hoc subset with ≥ 75% of points detected has a `fit` ×4 ratio of 0.53 [0.36,0.76] vs rounds on synth-air
   (n 20) and 1.02 [0.92,1.11] on gp-ground (n 30). It is selected on a count taken at the *final*
   pose, so good answers select themselves: it is not evidence of a gain.
5. **true05 is not an attainable ceiling.** Its noise is independent of the skyline's, so it adds
   information that a skyline measurement (already in the polish) cannot. On gp-ground it is also
   projected from the GT pose, and that pose fits the observed skyline worse than the polished one
   (median misfit 2.04 vs 0.84; `rounds` is below the truth in 91% of cases), so those points pull the answer to the GT,
   whatever the photo's skyline says. On synth-air the same check is the other way round (truth 3.03, rounds 3.09; below the truth in 19%),
   so search failures remain there.

Surprising: `bare` ×4 beats `rounds` on synth-air (0.87 [0.77,0.98]), though its apexes are
poor. It is not better than combo (0.87 [0.75,1.01]), is one of 13 secondary rows per suite, and does
not repeat on gp-ground (0.95 [0.86,1.01]). Its window is centred on the truth, so at σ 16 px a "bare" point is
mostly the oracle location, a weak prior towards the truth: likely a leak, but
the control (the window centre alone as a point) was not run.

### Fixed and sliding bumps (held-out, n 40)

Where a skyline bump is re-found after moving the camera, as the distance from the projection of its original
3-D point: summits (within max(150 m, 1.5% of distance) of a DEM summit) vs other bumps. Cases with usable bumps: 36 and 40. Median px (summit / other), ratio of medians other/summit:

| move sideways | synth-air | gp-ground |
|---|---|---|
| 100 m | 0.12 / 0.16, 1.32 [0.99,1.81] | 0.17 / 0.22, 1.28 [1.05,1.47] |
| 300 m | 0.19 / 0.22, 1.16 [0.88,2.05] | 0.29 / 0.43, 1.48 [1.15,1.88] |
| 1000 m | 0.36 / 0.25, 0.70 [0.50,1.35] | 0.59 / 0.54, 0.92 [0.68,1.30] |

Split at 10 km the ratio is 0.9–1.7 near and 0.5–1.4 far, so the pooled gp-ground difference is distance (others are nearer), not
kind. The predicted 3–10× is excluded at 100 and 300 m. Caveats: "towards" moves give 0.35–0.41 px (synth-air) at 100, 300 and
1000 m alike, so much of the metric is a floor (0.025° template bins), not motion; "other" includes real summits below 50 m prominence; taking the nearest bump biases slides down;
hidden bumps (18–28% at 1000 m sideways) and lost ones are excluded, which also biases down.

E3 again with non-summit bumps as patch centres: σ of the bearing (m at the camera, < 10 km) is not worse than for
summits: r 2 km, 33 [13,198] summit vs 13 [8,34] other on synth-air, 39 [22,78] vs 29 [13,47] on gp-ground. Others are nearer (median 4.9 vs 6.0 km
and 5.9 vs 8.2 km), so this does not rank the two.

### Patch basin from wrong positions (held-out synth-air, n 40, 31 cases with usable summits)

One summit's patch fitted from a start 0–1000 m away (50 m height error too, except where the height is
fixed). Oracle: true orientation as start, true column mask, true height when fixed. Only r 2 and 5 km were run. "Returns" = within 50 m of the fit started at the truth:

| patch, summit distance (height fixed at truth) | n | fit from truth: horiz med | returns from 100 / 300 / 1000 m |
|---|---|---|---|
| r 2 km, < 10 km | 31 | 45 m | 0.39 [0.22,0.54] / 0.26 [0.11,0.45] / 0.10 [0.00,0.23] |
| r 5 km, < 10 km | 14 | 26 m | 0.50 [0.20,0.79] / 0.21 [0.06,0.45] / 0.00 of 14 |
| r 2 km, ≥ 10 km | 46 | 772 m | 0.04 / 0.07 / 0.02 |
| r 5 km, ≥ 10 km | 46 | 281 m | 0.28 [0.15,0.46] / 0.13 [0.04,0.23] / 0.07 [0.00,0.15] |

With free height the pattern is the same (r 2 km, < 10 km: 0.45 / 0.16 / 0.03). From 100 m, the r 2 km, < 10 km
fit ends closer to the truth than it started in only 42% of cases. Beyond 10 km even the fit from the
truth drifts hundreds of metres, so a single patch does not fix the position there. Below 10 km it is
partly multiple basins (cost > 5% above the truth-start fit in 23 / 39 / 71% at 100 / 300 / 1000 m, r 2 km) and partly flat valleys; the LM
on a discretely sampled silhouette with forward differences may also stall, which I cannot separate from
the landscape. One fit takes 0.3–5 s.

### Predictions and outcomes

| prediction (written first) | outcome |
|---|---|
| synth-air \|dy\| ≈ 0.4, \|dx\| ≈ 1.2 px; bare < 80% detected | right (0.28, 1.06; 0.52) |
| bare \|dx\| ≈ 4 px | worse: 5.7 |
| gp-ground 1–3 px | 0.84 per axis; \|dx\| 1.22, \|dy\| 0.63: in range in x only |
| sharp summits < 1 px in x, rounded several | partly: 0.67 px in the sharpest third, but 1.2–1.35 px elsewhere, and no trend on gp-ground (1.1–1.3 px) |
| exact pixels gain a lot, shape fit a little at most, extra rounds 0 | right |
| fit ×4 vs rounds within ±0.05 with the interval spanning 0; true05 > +0.1; fitest ≤ 0 | fit right on both; true05 right on synth-air, wrong at ×4 on gp-ground (+0.062); fitest +0.025 and −0.013, not different from 0 |
| fit15 loses half of fit's gain on gross failures | untestable: `fit` has no shown gain |
| bare hurts | right at ×1 on synth-air, wrong at ×4 (see above) |
| non-summit bumps slide 3–10× more | wrong, about 1× |
| basin of a few hundred m for r ≥ 2 km | wrong: half or fewer return from 100 m |
| r 0.5–1 km useless | untested (not run) |

### Failures of reasoning

- The step-1 stop rule used a per-axis median that pools dx and dy. The good dy let it
  pass, though dx sat at E1's "no better than combo" level. A rule on dx alone would have predicted the null polish result.
- true05 was called the ceiling. It carries independent information (point 5 above), so the dev gap
  overstated what a better skyline localiser could recover. No arm with true pixels at only the detected summits was
  planned, so missing points cannot be separated.
- The polish CSV stores only the final point count, not the points, so apex errors inside the polish cannot be
  inspected, and subsets by that count are selected on the outcome.
- ×4 and the 4° half-width came from partial synth-air dev data, before gp-ground dev was run.
- The slide step has no zero-move control, so its floor is inferred.
- `apex_fit`'s covariance assumes independent residuals; the neighbouring columns are not, hence the overconfidence.

### Next steps

1. Do not build automatic summit matching for skyline-only problems: its oracle version shows no gain.
2. Summit apexes may still help from evidence that is *not* the skyline polish's own: labelled
   peaks clicked by the user, or summits below the skyline found in the image (E1's "visible" row). That is
   what true15 stands for (0.70 [0.56,0.83] vs rounds on synth-air, 0.77 [0.66,0.88] on gp-ground), but the
   click precision and the gp-ground GT issue must be checked first.
3. If this is reopened: an arm with true pixels at the detected summits only, a `bare` window-centre control, and the residuals of the > 3 px apexes.
