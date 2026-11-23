# Experiment plan: peak identification and triangulation

Status: planned, 2026-11-23. Nothing is built yet. Background and citations:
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
