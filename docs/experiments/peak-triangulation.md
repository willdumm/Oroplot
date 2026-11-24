# Experiment plan: peak identification and triangulation

Status: E1–E3 run 2026-11-23 (see Results at the end); E4–E6 not started. Background and citations:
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
