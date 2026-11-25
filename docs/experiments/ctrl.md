# Experiment `ctrl`: a control-point solve whose free parameters follow the information

Workspace `ctrl`, 2026-11-23. Code: `terrain-core/crates/monoplot/src/ctrl.rs` (new),
`session.rs` (`SessionOptions.ctrl`, default `None` = old solve), tests in
`crates/monoplot/tests/ctrl.rs`, bench changes in `monoplot-cli/src/bench_pose.rs`.
Bench methods: `ctrl`, `ctrl-ground`, `ctrl-combo`, `solve-auto`. Raw outputs:
`/tank/data/scratch/bench-pose/ctrl/` (`sweep/<suite>/`, `try/` for smoke runs).

## Goal

Make the easy cases easy. With control points (CPs), solve exactly the pose parameters
the information determines, and recover the camera's full 3D position without a good
GPS position or altitude.

## What the information determines

A pose has 6 parameters: yaw, pitch, roll and east, north, up. The focal length is a
7th when it is free. Each CP gives 2 equations. The skyline fixes the rotation well. It
constrains the position only through parallax, which is weak and often ambiguous: places
1–2 km apart can fit equally well (docs/experiments/README.md). "Ground" means the camera
is known to stand on the DEM, which gives 1 equation. A GPS altitude is a prior, not
data.

| K CPs | CPs alone | + ground (or known altitude) | + skyline |
|---|---|---|---|
| 0 | nothing | nothing | rotation; position only by parallax (ambiguous) |
| 1 | 2 eq: 4 directions free | 3 free | rotation; position free along the CP's ray (1 direction, weak); with ground, where that ray meets the DEM |
| 2 | 4 eq: 2 free (the camera lies on a surface where both points subtend the right angle) | 1 free: a curve on the DEM (the *locus*) | determined: known-vertical 2-point solve, or the skyline picks the place on the locus |
| 3 | 6 eq: determined up to 4 discrete poses (P3P); ill-conditioned near the "danger cylinder" | unique | unique, over-determined |
| 4 | over-determined by 2; focal observable (P4Pf); one outlier is *detectable but not identifiable* (every triple leaves one point out) | as left | the skyline identifies the outlier |
| ≥ 5–6 | over-determined; focal and one outlier both identifiable by RANSAC | as left | as left |

The Fisher information at the true pose measures these counts on the bench cases
(`bench-pose --fisher`; median σ, 2 px CPs, 3 px skyline, ground ±3 m):

gp-ground, n 30, dev split (`sweep/gp-ground/gp-ground-ctrl6-mixed-off0_300_2000-fisher.md`; an
earlier n 20 run, `try/gp-ground-ctrl6-mixed-fisher.md`, agrees within a few metres). "horiz" is the
larger horizontal σ, "weakest" the largest σ over all position directions; "pos ≤ 30 m" counts
the cases whose weakest direction has σ ≤ 30 m. ∞ marks σ ≥ 100° or ≥ 1000 m (not determined;
the ridge on the information gives finite but meaningless numbers there).

| K | skyline | ground | yaw ° | pitch ° | roll ° | horiz m | up m | weakest m | pos ≤ 30 m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | yes | no | 0.075 | 0.033 | 0.048 | 24.4 | 6.4 | 24.4 | 20/30 |
| 0 | yes | yes | 0.060 | 0.027 | 0.045 | 17.1 | 2.7 | 16.3 | 24/30 |
| 1 | no | no | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/30 |
| 1 | no | yes | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/30 |
| 1 | yes | no | 0.039 | 0.027 | 0.041 | 13.0 | 3.4 | 11.5 | 25/30 |
| 1 | yes | yes | 0.034 | 0.024 | 0.041 | 9.4 | 2.5 | 8.8 | 27/30 |
| 2 | no | no | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/30 |
| 2 | no | yes | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/30 |
| 2 | yes | no | 0.029 | 0.020 | 0.034 | 6.4 | 1.3 | 6.0 | 28/30 |
| 2 | yes | yes | 0.029 | 0.019 | 0.034 | 6.1 | 1.2 | 5.9 | 29/30 |
| 3 | no | no | 0.140 | 0.133 | 0.374 | 10.8 | 3.5 | 12.9 | 24/30 |
| 3 | no | yes | 0.120 | 0.111 | 0.319 | 10.3 | 2.9 | 9.9 | 27/30 |
| 3 | yes | no | 0.026 | 0.018 | 0.034 | 5.0 | 1.3 | 5.0 | 28/30 |
| 3 | yes | yes | 0.025 | 0.016 | 0.034 | 4.4 | 1.2 | 4.5 | 29/30 |
| 4 | no | no | 0.087 | 0.091 | 0.289 | 2.3 | 1.3 | 2.4 | 29/30 |
| 4 | no | yes | 0.086 | 0.080 | 0.278 | 2.2 | 1.2 | 2.3 | 29/30 |
| 4 | yes | no | 0.023 | 0.016 | 0.033 | 1.6 | 0.832 | 1.6 | 29/30 |
| 4 | yes | yes | 0.023 | 0.015 | 0.033 | 1.5 | 0.828 | 1.6 | 29/30 |
| 6 | no | no | 0.056 | 0.075 | 0.183 | 1.2 | 0.912 | 1.4 | 29/30 |
| 6 | no | yes | 0.056 | 0.069 | 0.183 | 1.2 | 0.873 | 1.4 | 29/30 |
| 6 | yes | no | 0.020 | 0.013 | 0.033 | 1.1 | 0.680 | 1.1 | 29/30 |
| 6 | yes | yes | 0.020 | 0.013 | 0.033 | 1.1 | 0.678 | 1.1 | 29/30 |

What it says:

- **No skyline, K ≤ 2: nothing is determined**, even with the ground. These configs need a
  GPS position and orientation prior, and the solve cannot do better than the prior.
- **The skyline is what makes 1 and 2 CPs useful.** K = 0 + skyline is 24 m (local σ only;
  the global ambiguity between distant basins is not in a Fisher number). One CP halves
  it (13 m), two CPs halve it again (6 m), and the ground adds about as much as a CP at
  K = 0 (17 m) and K = 1 (9 m), and nothing from K = 2 on.
- **K = 3 without skyline is 10–13 m; with skyline 5 m.** K ≥ 4 is 1–2.5 m with or without
  skyline: the points dominate, and the rotation σ falls to the skyline's 0.02°.
- The local σ is small everywhere the skyline is used, so a K = 0–2 failure with a skyline
  is about finding the right basin (search, or the global ambiguity), not about the local
  precision.

## What `ctrl` does

1. **Hypotheses without the GPS position.**
   - With ≥ 3 CPs: P3P over triples (RANSAC). With a free focal and ≥ 4 CPs, over a grid
     of 11 focal scales (±25%), so a focal error does not hide the inliers.
   - With 2 CPs: a known-vertical 2-point solve, with pitch and roll from the prior and
     from the skyline at the prior.
   - With 2 CPs, a skyline, and the ground or a GPS altitude: the *locus*. The camera
     lies on a curve of the height surface. Each place on the curve has one rotation that
     maps both bearings exactly. The curve is traced along 360 rays from the prior; each
     place is scored against one panorama rendered at the prior; the best 6 distinct
     places are refined. It needs no pitch or roll.
   - Always: the prior pose and any caller `starts` (e.g. `combo`'s places).
   - Hypotheses further than `radius_m` from the prior are discarded.
2. **Refine with every parameter free.** Each hypothesis is refined against the CPs, the
   skyline (re-rendered where the solve moves) and the ground or a floor.
3. **Priors only where the information needs them.** A first solve uses weak priors.
   Then each prior (yaw, pitch, roll, focal, and position along each principal direction
   of the data covariance) is kept only if both hold:
   - it is *consistent* with the data: within 3 combined σ of the full data covariance;
   - it is *needed*: the CPs (and ground) alone determine that direction less well than
     the prior does.

   The CP covariance is scaled by a 95% upper bound of the residual variance factor
   (χ²/redundancy, clamped to [0.01, 1]). So noise-free over-determining points outweigh
   every prior, and the pose is exact. The skyline is not trusted the same way: its local
   σ ignores its distant basins and DEM error. So a consistent prior is blended with it
   rather than dropped. A hinge keeps the solution within `radius_m` of the prior; it is
   zero inside, so it never pulls.
4. **Pick and report.** Rank by inliers, then by skyline + CP misfit, each against its own
   render. Report the data-only and posterior σ, the weakest position direction, the
   priors kept, and where one more CP would help most (`suggest_point`).

## What changed in this round (vs the handed-over draft)

- **Exactness.** The draft kept every prior that was "consistent", so noise-free 3- and
  4-point solves were pulled 3–16 m. Priors are now kept only where the points do not
  determine the direction, with the variance factor above. The 3-, 4- and 6-point tests
  are now exact to 1e-8 m.
- **Focal grid in the P3P RANSAC.** With a 10% focal error, the draft's RANSAC kept the
  wrong triples, giving 232 m and −7% focal. Now it is exact.
- **Locus hypotheses for 2 CPs.** With pitch 3° off, the known-vertical 2-point solve
  found no pose within 5 km of the truth. The draft's answer was 9 km off, and the prior
  hypothesis 4.2 km off. The locus needs no attitude, and the test is now exact.
- **Gating by distance from the prior** (`radius_m`, 5 km default, the bench's radius in
  the bench). There is also the radius hinge in the solve.
- **Best polish round, not the last** (after the sweep binary was frozen; see below).
  Each skyline round solves against a panorama rendered where the round started. A far
  move can lower that model's cost while a render at the new place fits worse, and the
  rounds then oscillate. `fit_skyline` now scores every round against a render at its own
  result and keeps the best round. It costs no extra renders.

## Test thresholds: code or test wrong?

Each failing test was checked to see whether the code or the threshold was at fault:

- `three_points_recover_the_pose_from_a_2km_prior`: **code**. It was pulled by kept
  priors. Its old-solve assertion `position_solved` was wrong: at a 2 km-off prior, the
  old RANSAC finds < 3 inliers and never solves the position, which is the point of the
  test. That assertion was removed; the "> 500 m off" check stays.
- `six_points_with_an_outlier_and_unknown_focal`: **code** (priors, then the focal grid).
- `session_keeps_the_old_solve_by_default`: **code** (priors).
- `two_points_skyline_and_ground_recover_the_position`: **code** (no hypothesis near the
  truth; fixed by the locus).
- `one_point_and_skyline_fix_the_orientation`: **test**. It asserted a data-only yaw
  σ < 0.05°. With one CP the position along the view is weak (σ ≈ 50 m), and the yaw
  marginal trades against it (0.25°). The pose itself is right to 0.001°. The test now
  asserts pitch < 0.05°, roll < 0.1°, yaw < 0.5°, and a weakest position σ > 20 m: the
  information content, stated correctly.
- `observability_counts_the_constraints`: **test**. Three points at 1–6 km with 2 px
  noise fix the position to 44–63 m, and the test asserted < 50 m. It is now < 100 m;
  the rank checks (4, 5, 6) are the real test and pass.
- New: `over_determined_noise_free_points_are_exact` (4 points, a consistent prior 20 m
  and 2° off; error < 1 mm, no prior kept).

## The 1-point drift (65–115 m even with the prior at the truth)

Synth-air, K = 1, offset 0, n 4 (dev; `/tank/data/scratch/bench-pose/ctrl/drift/`), with
`--diag` (full-resolution skyline misfit of the estimate and of the truth) and debug
prints of each solve:

- **The GPS prior was not being dropped.** In every case and every round, the second
  solve kept the position prior along all 3 directions. The handoff's guess (pass A
  slides to another basin, then the prior looks inconsistent and is dropped) is wrong for
  the current code.
- **All 3 failures are search failures, not information limits.** The truth fits the
  skyline better than the estimate: 2.1 vs 3.2 px, 3.0 vs 13.6 px, 3.3 vs 6.0 px
  (vertical misfit, full resolution).
- **One was the polish rounds oscillating** (air-0282, AGL 52 m). The rounds went from
  9 m off to (−58, +103) m, then to (+61, −99) m, each lowering the cost of the
  panorama it was solved against. The last round was kept. With the best round kept
  instead (the change above), it is 4.5 m off and a success.
- **The other two are wrong attitude basins with the height free.** air-0281 (AGL 381 m)
  ends with pitch 12° and roll 21° wrong, and is 260–320 m too low. air-0284 (AGL 2338 m)
  ends with pitch 26° wrong, at the ground (−2315 m). This is the height–pitch trade of
  high cameras seen in the baselines. Narrowing the weak attitude prior of the first solve
  (σ × 3 instead of × 10) did not help and made air-0282 worse, so it was reverted. One
  point and a skyline do not move a solve started at the ground up by 2 km. That needs
  height hypotheses (`ctrl-combo`'s places, or a height ladder), or a GPS altitude.

So for K = 1 with the height unknown, expect `ctrl` to fail on high cameras, and
`ctrl-combo` or `--prior-alt gps` to be the configs that matter.

## Results

The sweep (`sweep.sh`, frozen binary `monoplot-cli-sweep1`, i.e. *without* the best-round
fix): dev split, n 30 per config (10 per prior offset 0 / 300 / 2000 m), `--radius 2500`,
`--threads 1 --inner-threads 1`, CPs placed `mixed` (near and far, 2 px noise), height
unknown unless `gps` (prior altitude = truth + N(0, 10 m)). Raw outputs:
`/tank/data/scratch/bench-pose/ctrl/sweep/<suite>/`, grids `sweep/grid-<suite>.tsv`
(`grid.sh`). Cells: success % (Wilson 95%) [per offset 0/300/2000 m]. `solve` and
`solve-auto` never leave the prior position, so they can only succeed at offset 0.
`combo` uses the CPs only in its final LM solve, so it is flat in K.

### synth-air (success: horizontal < 30 m, |Δh| < max(5 m, 10% AGL), |yaw| < 1°)

| config | solve | solve-auto | ctrl | combo | ctrl-combo | location |
|---|---|---|---|---|---|---|
| K0 | 3% (1–17) [10/0/0] | – | 10% (3–26) [0/30/0] | 33% (19–51) [30/50/20] | – | 27% (14–44) [20/40/20] |
| K=1 | 7% (2–21) [20/0/0] | 3% (1–17) [10/0/0] | 27% (14–44) [40/30/10] | 40% (25–58) [40/50/30] | 40% (25–58) [40/50/30] | 50% (33–67) [30/50/70] |
| K=2 | 10% (3–26) [30/0/0] | 7% (2–21) [20/0/0] | 60% (42–75) [50/70/60] | 40% (25–58) [40/50/30] | 73% (56–86) [60/70/90] | – |
| K=3 | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | 87% (70–95) [80/80/100] | 40% (25–58) [40/50/30] | – | – |
| K=4 | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | 87% (70–95) [80/80/100] | 40% (25–58) [40/50/30] | – | – |
| K=6 | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | 100% (89–100) [100/100/100] | 40% (25–58) [40/50/30] | – | – |
| K=1-gps | 20% (10–37) [60/0/0] | 10% (3–26) [30/0/0] | 40% (25–58) [50/40/30] | – | – | – |
| K=2-gps | 30% (17–48) [90/0/0] | 13% (5–30) [40/0/0] | 80% (63–90) [70/90/80] | – | – | – |
| K=3-gps | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 93% (79–98) [100/80/100] | – | – | – |
| K=4-gps | 30% (17–48) [90/0/0] | 30% (17–48) [90/0/0] | 90% (74–97) [100/70/100] | – | – | – |
| K=6-gps | 33% (19–51) [90/10/0] | 33% (19–51) [90/10/0] | 100% (89–100) [100/100/100] | – | – | – |
| K=1-nosky | 7% (2–21) [20/0/0] | 7% (2–21) [20/0/0] | 0% (0–11) [0/0/0] | – | – | – |
| K=2-nosky | 10% (3–26) [30/0/0] | 7% (2–21) [20/0/0] | 0% (0–11) [0/0/0] | – | – | – |
| K=3-nosky | 23% (12–41) [70/0/0] | 20% (10–37) [60/0/0] | 70% (52–83) [70/60/80] | – | – | – |
| K=4-nosky | 17% (7–34) [50/0/0] | 17% (7–34) [50/0/0] | 83% (66–93) [90/60/100] | – | – | – |
| K=6-nosky | 20% (10–37) [60/0/0] | 20% (10–37) [60/0/0] | 97% (83–99) [100/90/100] | – | – | – |
| K=2-nosky-gps | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | – | – | – |
| K=3-nosky-gps | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 73% (56–86) [100/40/80] | – | – | – |
| K=4-nosky-gps | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 87% (70–95) [100/60/100] | – | – | – |
| K=4-out | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | 87% (70–95) [80/80/100] | – | – | – |
| K=6-out | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | 97% (83–99) [100/90/100] | – | – | – |
| K=4-out-nosky | 13% (5–30) [40/0/0] | 13% (5–30) [40/0/0] | 27% (14–44) [10/30/40] | – | – | – |
| K=6-out-nosky | 20% (10–37) [60/0/0] | 20% (10–37) [60/0/0] | 90% (74–97) [100/70/100] | – | – | – |

`-gps`: altitude prior; `-nosky`: no skyline; `-out`: the last CP's map point moved 300–1000 m (a gross outlier).

### gp-ground (horiz + yaw: horizontal < 30 m and |yaw| < 1°)

**The height test is not usable for CP methods on gp-ground.** The bench makes the CPs from
GeoPose3K's GT camera (its own DEM height + eye height) but scores against eye height above
*our* DEM (`gp_ground_case`), which can be metres apart. With 6 CPs and no skyline (Fisher
σ_up 0.9 m) the signed height error is −9 … +33 m, median +5.5 m (mostly *above* our ground):
the solve follows the points, the truth is defined differently. So gp-ground is reported
on horiz + yaw; the full-success table (with height) is in `sweep/tab-gp-ground.md` and tops
out at 33–43% for every method and K.

| config | solve | solve-auto | ctrl | ctrl-ground | combo | ctrl-combo | location |
|---|---|---|---|---|---|---|---|
| K0 | 30% (17–48) [90/0/0] | – | 20% (10–37) [50/10/0] | 27% (14–44) [70/10/0] | 30% (17–48) [50/10/30] | – | 27% (14–44) [40/10/30] |
| K=1 | 33% (19–51) [100/0/0] | 30% (17–48) [90/0/0] | 30% (17–48) [50/40/0] | 40% (25–58) [80/40/0] | 40% (25–58) [50/30/40] | 40% (25–58) [50/50/20] | 53% (36–70) [60/40/60] |
| K=2 | 27% (14–44) [80/0/0] | 30% (17–48) [90/0/0] | 43% (27–61) [60/40/30] | 70% (52–83) [80/70/60] | 40% (25–58) [50/30/40] | 77% (59–88) [80/70/80] | – |
| K=3 | 30% (17–48) [90/0/0] | 30% (17–48) [90/0/0] | 80% (63–90) [100/70/70] | 83% (66–93) [90/90/70] | 40% (25–58) [50/30/40] | – | – |
| K=4 | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 87% (70–95) [80/100/80] | 90% (74–97) [100/100/70] | 40% (25–58) [50/30/40] | – | – |
| K=6 | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 87% (70–95) [80/90/90] | 87% (70–95) [80/90/90] | 40% (25–58) [50/30/40] | – | – |
| K=1-gps | 27% (14–44) [70/10/0] | 17% (7–34) [50/0/0] | 37% (22–54) [80/30/0] | – | – | – | – |
| K=2-gps | 30% (17–48) [90/0/0] | 17% (7–34) [50/0/0] | 80% (63–90) [90/70/80] | – | – | – | – |
| K=3-gps | 30% (17–48) [90/0/0] | 27% (14–44) [80/0/0] | 80% (63–90) [100/70/70] | – | – | – | – |
| K=4-gps | 30% (17–48) [90/0/0] | 30% (17–48) [90/0/0] | 90% (74–97) [90/100/80] | – | – | – | – |
| K=6-gps | 30% (17–48) [90/0/0] | 30% (17–48) [90/0/0] | 90% (74–97) [90/90/90] | – | – | – | – |
| K=1-nosky | 30% (17–48) [90/0/0] | 33% (19–51) [100/0/0] | 0% (0–11) [0/0/0] | 33% (19–51) [100/0/0] | – | – | – |
| K=2-nosky | 33% (19–51) [100/0/0] | 23% (12–41) [70/0/0] | 7% (2–21) [20/0/0] | 30% (17–48) [90/0/0] | – | – | – |
| K=3-nosky | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 90% (74–97) [90/100/80] | 87% (70–95) [90/100/70] | – | – | – |
| K=4-nosky | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 90% (74–97) [80/100/90] | 87% (70–95) [100/100/60] | – | – | – |
| K=6-nosky | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 97% (83–99) [90/100/100] | 100% (89–100) [100/100/100] | – | – | – |
| K=2-nosky-gps | 33% (19–51) [100/0/0] | 23% (12–41) [70/0/0] | 27% (14–44) [80/0/0] | – | – | – | – |
| K=3-nosky-gps | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 90% (74–97) [100/90/80] | – | – | – | – |
| K=4-nosky-gps | 30% (17–48) [90/0/0] | 33% (19–51) [100/0/0] | 87% (70–95) [90/100/70] | – | – | – | – |
| K=4-out | 30% (17–48) [90/0/0] | 30% (17–48) [90/0/0] | 77% (59–88) [90/70/70] | 80% (63–90) [90/90/60] | – | – | – |
| K=6-out | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 90% (74–97) [90/90/90] | 90% (74–97) [100/90/80] | – | – | – |
| K=4-out-nosky | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 27% (14–44) [30/20/30] | 77% (59–88) [80/100/50] | – | – | – |
| K=6-out-nosky | 33% (19–51) [100/0/0] | 33% (19–51) [100/0/0] | 87% (70–95) [70/100/90] | 93% (79–98) [100/100/80] | – | – | – |

`ctrl-ground`: `ctrl` with `HeightMode::Ground` (camera at eye height on the DEM, ±3 m).

### Timing (median s per case, single thread; renders per case)

| | synth-air | gp-ground |
|---|---|---|
| `solve` | 1.6 s, 1 | 1.3 s, 1 |
| `ctrl`, K = 0–1 | 4.0–4.6 s, 7–8 | 1.9–2.1 s, 5 |
| `ctrl`, K = 2 | 3.7 s, 12 | 3.7 s, 12 (`ctrl-ground` 5.4 s, 30: the locus) |
| `ctrl`, K ≥ 3 | 1.8–2.1 s, 5–6 | 1.5–1.6 s, 6 |
| `ctrl`, no skyline | ≤ 0.03 s, 0 | ≤ 0.03 s, 0 |
| `combo` | 6.5–10.4 s, 61–64 | 4.9 s, 45 |
| `ctrl-combo`, K = 1–2 | 9.2–12.6 s, 70–76 | 6.4–7.7 s, 50–56 |
| `location` | 31–33 s, 254 | 25 s, 254 |

`ctrl` with ≥ 3 CPs is the fastest skyline method that leaves the prior (≈ 15× faster than
`location`) and the most accurate: synth-air K = 6 horizontal median 1.7 m (p90 10 m), height
0.7 m; gp-ground K = 6 2.3 m (p90 33 m). Without a skyline it is instant.

### The best-round fix: old vs new binary

`ctrl`/`ctrl-ground`/`ctrl-combo` for K = 0–2 rerun with the current binary (best polish round
kept; `sweep2/<suite>/`, same cases). Totals (success / horiz + yaw, all offsets, n 30):

| suite | config | method | old binary | new binary |
|---|---|---|---|---|
| synth-air | K = 0 | ctrl | 10% / 13% | 10% / 13% |
| synth-air | K = 1 | ctrl | 27% / 27% | 27% / 27% |
| synth-air | K = 1 | ctrl-combo | 40% / 43% | 40% / 43% |
| synth-air | K = 2 | ctrl | 60% / 67% | 60% / 67% |
| synth-air | K = 2 | ctrl-combo | 73% / 80% | 73% / 80% |
| gp-ground | K = 0 | ctrl | 10% / 20% | 10% / 13% |
| gp-ground | K = 0 | ctrl-ground | 27% / 27% | 27% / 27% |
| gp-ground | K = 1 | ctrl | 17% / 30% | 17% / 30% |
| gp-ground | K = 1 | ctrl-ground | 23% / 40% | 23% / 40% |
| gp-ground | K = 1 | ctrl-combo | 17% / 40% | 20% / 43% |
| gp-ground | K = 2 | ctrl | 10% / 43% | 13% / 47% |
| gp-ground | K = 2 | ctrl-ground | 23% / 70% | 23% / 67% |
| gp-ground | K = 2 | ctrl-combo | 23% / 77% | 23% / 77% |

**The fix is neutral in aggregate**: over these 12 rows, 3 cases flip to a pass and 4 to a fail
(horiz + yaw; `cmp.sh`). It fixes the oscillation it was made for (air-0282, offset 0: 115 m →
4 m) and gp-ground K = 2 `ctrl` (223 m → 7 m), but the best-scoring round can also be a far,
wrong basin (air-0209, offset 2000, K = 1: 13 m → 1854 m) — the rounds' scores cannot tell
the basins apart, the same global ambiguity as `location`'s. Two gp-ground K = 0 losses are
27 → 32 m and 24 → 34 m (threshold effects). It stays in: it removes a real failure mode
and costs nothing, but it is not what limits K ≤ 2. The sweep tables above (old binary) stand.

### Search failures vs information limits (`--diag`, new binary, dev, n 30)

For each horiz + yaw failure, the full-resolution vertical skyline misfit of the estimate is
compared with that of the truth (`/tank/data/scratch/bench-pose/ctrl/diag/`). "Search" =
the estimate fits > 0.5 px worse than the truth (a better pose existed and was not found);
"ambiguous" = the estimate fits as well as or better than the truth (the skyline cannot
tell them apart: an information limit for that data).

| config | failures | search | ambiguous |
|---|---|---|---|
| synth-air K = 0, `ctrl` | 26/30 | 23 | 3 |
| synth-air K = 1, `ctrl-combo` | 17/30 | 7 | 10 |
| gp-ground K = 2, `ctrl-combo` | 7/30 | 2 | 5 |

- **K = 0: `ctrl` is the wrong tool.** Almost all its failures are search failures: with no
  CP it has only the prior hypothesis and a local refine, so from 300–2000 m off it stays
  in the prior's basin. `combo`/`location` search places and do 2–3× better.
- **K = 1: mostly ambiguity** (*withdrawn*: this compares the vertical skyline only, not the point,
  and does not re-polish; see [ctrl1.md](ctrl1.md)). With `combo`'s places as starts, 10 of 17 failures fit the
  skyline as well as the truth. One CP fixes one ray, not a place; the remaining 7 are the
  high-camera height–pitch trade (see "The 1-point drift").
- **K = 2 (gp-ground): mostly ambiguity**, 5 of 7: places on the 2-CP locus that the
  skyline (with DEM error) cannot separate. A third CP removes most of them.

### Held-out split (new binary, n 30, same protocol)

| suite | K | `combo` | `ctrl` | `ctrl-ground` | `ctrl-combo` |
|---|---|---|---|---|---|
| synth-air (success) | 2 | 43% (27–61) | 37% (22–54) | – | 60% (42–75) |
| synth-air (success) | 3 | 43% (27–61) | 83% (66–93) | – | 87% (70–95) |
| gp-ground (horiz + yaw) | 2 | 33% (19–51) | 67% (49–81) | 73% (56–86) | 70% (52–83) |
| gp-ground (horiz + yaw) | 3 | 33% (19–51) | 80% (63–90) | 87% (70–95) | 80% (63–90) |

Median time per case (held-out): synth-air K = 3 `ctrl` 2.4 s vs `ctrl-combo` 11.1 s and
`combo` 9.0 s; gp-ground K = 3 `ctrl-ground` 1.6 s vs `combo` 4.7 s. Held-out agrees with
dev at K = 3 (83–87%); at K = 2 synth-air `ctrl` is lower (37% vs 60% dev, CIs overlap) and
`ctrl-combo` stays ahead of it (60% vs 37%).

### What the results say

1. **K ≥ 3 CPs: `ctrl` solves the problem.** 83–100% on synth-air and 80–100% horiz + yaw
   on gp-ground, from priors up to 2 km off, in about 2 s, against 33–43% for `combo` and
   `solve`'s ≤ 33% (offset 0 only). Without a skyline it is as good from K = 4 (83–97%) and
   takes milliseconds. K = 6 is 100% (synth-air) with a 1.7 m horizontal median.
2. **K = 2: worth it with a skyline and a search.** `ctrl-combo` 73% dev / 60% held-out
   (synth-air), 77% / 70% horiz + yaw (gp-ground); `ctrl-ground` (the locus) is as good on the
   ground (70% / 73%) at 5–7 s. A GPS altitude lifts plain `ctrl` to 80% on both suites.
   Without the skyline, K = 2 is undetermined (0–13%; Fisher ∞), as predicted.
3. **K = 1 (replaced by [ctrl1.md](ctrl1.md)).** The old claim here, "no gain, an information limit",
   is withdrawn: `ctrl-combo`'s place search never saw the point. A search that uses it (`ctrl1`) gains, over its
   own K = 0, +22 (+10..+35) on gp-ground held-out (dev +10, −5..+25) and +10 (−3..+24) on synth-air
   held-out (not shown). A point 30 m wrong on the map is worse than none (dev).
4. **K = 0: keep `combo`/`location`.** `ctrl` 10–13%, all search failures.
5. **Outliers behave as the constraint table predicts.** K = 4 with one wrong point: with the
   skyline 87% (synth-air), without it 27% (detectable, not identifiable), *unless* the ground
   identifies it (gp-ground `ctrl-ground` no-skyline 77% vs `ctrl` 27%). K = 6 identifies
   it by itself (90–97%).
6. **The skyline can hurt on real photos at K ≥ 3.** gp-ground horiz + yaw without vs with the
   skyline: K = 3 87–90% vs 80–83%, K = 6 97–100% vs 87%, K = 4 equal. GeoPose3K depth skylines
   and our DEM disagree by
   metres; with enough CPs the skyline adds bias, not information.
7. **The best-round fix is neutral** (+3 / −4 flips over 12 rows); see above.

## Recommended defaults for the session and the web solve

From the results above (dev and held-out, n 30) and the Fisher table:

- **K ≥ 3 CPs: turn `ctrl` on** (`SessionOptions.ctrl = Some(..)`). It finds the pose from a
  prior kilometres off (P3P), 80–100% within 30 m / 1°, in about 2 s, where the old solve
  cannot leave the prior. Over-determining points are exact.
- **K = 2: `ctrl` with a search.** On the ground use `HeightMode::Ground` (the locus;
  `ctrl-ground` 70–73%); otherwise seed it with `combo`'s places (`ctrl-combo` 60–77%). With a
  trusted GPS altitude plain `ctrl` is enough (80%). Without a skyline, 2 CPs do not determine
  the pose: say so in the UI and ask for a third.
- **K = 0: keep the old path** (`combo`, or `location` when 30 s is acceptable). `ctrl` adds nothing.
- **K = 1: ask for a second and third point first.** If one is all there is, `ctrl1` (about 11–15 s) is an
  option for a point known to be exact on the map; it is not a default, because a 30 m map error makes it worse than no point and
  the app cannot see that error. See [ctrl1.md](ctrl1.md).
- **`HeightMode::Ground` for hand-held photos** (the web's default case: someone standing
  on the terrain), `eye_height_m` 1.6, `ground_sigma_m` 3. It also identifies a single bad CP
  among 4 without a skyline (77% vs 27%). Use `Prior` when a GPS altitude is present and
  trusted, and `Unknown` for aircraft, towers and summits the DEM smooths.
- **With ≥ 4 CPs on real photos, consider a lower skyline weight** (or no skyline): on
  gp-ground the CPs alone did as well or better (K = 6: 97–100% vs 87%). Untested as a
  weight; the no-skyline runs are the evidence.
- **`radius_m` and `weak_horizontal_m` from the GPS accuracy**: radius about 3× the
  reported horizontal accuracy, at least 500 m; 5 km when the location was typed in or
  picked on a map. A larger radius only admits more wrong P3P/locus places.
- **Show the diagnostics.** `CtrlResult` gives the weakest position direction and
  `suggest_point` where one more CP would help most. The web can ask for that point when
  the weakest σ is > 30 m.
- Keep `polish_rounds` 2 and `rerender_m` 10 m, with the best round kept (neutral on the
  bench, removes the oscillation failure).

## Next steps

- Fix the gp-ground truth for CP cases: make the CPs from the same camera height the bench
  scores against (eye height above our DEM), or score height against GeoPose3K's altitude,
  so the height test means something for CP methods.
- K = 1–2: rank `ctrl-combo`'s hypotheses with more than one render (the ambiguous failures
  fit the skyline as well as the truth at the prior's render), or ask the user for the CP
  that `suggest_point` names.
- Try a skyline weight that falls with K (finding 6) instead of on/off.
