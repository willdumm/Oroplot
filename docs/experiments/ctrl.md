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

gp-ground, n 20, dev split (`try/gp-ground-ctrl6-mixed-fisher.md`). "horiz" is the
larger horizontal σ, "weakest" the largest σ over all position directions; "pos ≤ 30 m" counts
the cases whose weakest direction has σ ≤ 30 m. ∞ marks σ ≥ 100° or ≥ 1000 m (not determined;
the ridge on the information gives finite but meaningless numbers there).

| K | skyline | ground | yaw ° | pitch ° | roll ° | horiz m | up m | weakest m | pos ≤ 30 m |
|---|---|---|---|---|---|---|---|---|---|
| 0 | yes | no | 0.058 | 0.032 | 0.052 | 22.0 | 5.4 | 21.9 | 14/20 |
| 0 | yes | yes | 0.048 | 0.026 | 0.049 | 9.7 | 2.6 | 8.5 | 17/20 |
| 1 | no | no | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/20 |
| 1 | no | yes | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/20 |
| 1 | yes | no | 0.041 | 0.025 | 0.044 | 11.1 | 2.5 | 11.1 | 17/20 |
| 1 | yes | yes | 0.035 | 0.020 | 0.043 | 9.6 | 1.9 | 8.5 | 20/20 |
| 2 | no | no | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/20 |
| 2 | no | yes | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0/20 |
| 2 | yes | no | 0.028 | 0.019 | 0.034 | 5.4 | 1.1 | 5.3 | 20/20 |
| 2 | yes | yes | 0.025 | 0.017 | 0.034 | 5.2 | 1.0 | 5.1 | 20/20 |
| 3 | no | no | 0.187 | 0.224 | 0.694 | 10.4 | 2.9 | 10.5 | 17/20 |
| 3 | no | yes | 0.170 | 0.199 | 0.647 | 9.5 | 2.2 | 9.0 | 19/20 |
| 3 | yes | no | 0.024 | 0.015 | 0.033 | 2.2 | 1.0 | 2.2 | 20/20 |
| 3 | yes | yes | 0.024 | 0.015 | 0.033 | 2.2 | 0.964 | 2.2 | 20/20 |
| 4 | no | no | 0.108 | 0.121 | 0.408 | 2.5 | 1.5 | 2.5 | 20/20 |
| 4 | no | yes | 0.099 | 0.102 | 0.405 | 2.5 | 1.4 | 2.4 | 20/20 |
| 4 | yes | no | 0.021 | 0.015 | 0.033 | 1.3 | 0.930 | 1.3 | 20/20 |
| 4 | yes | yes | 0.021 | 0.015 | 0.033 | 1.3 | 0.892 | 1.3 | 20/20 |
| 6 | no | no | 0.071 | 0.093 | 0.267 | 1.5 | 1.3 | 1.7 | 20/20 |
| 6 | no | yes | 0.071 | 0.089 | 0.267 | 1.5 | 1.2 | 1.5 | 20/20 |
| 6 | yes | no | 0.021 | 0.015 | 0.033 | 1.1 | 0.877 | 1.2 | 20/20 |
| 6 | yes | yes | 0.020 | 0.014 | 0.033 | 1.1 | 0.846 | 1.1 | 20/20 |

What it says:

- **No skyline, K ≤ 2: nothing is determined**, even with the ground. These configs need a
  GPS position and orientation prior, and the solve cannot do better than the prior.
- **The skyline is what makes 1 and 2 CPs useful.** K = 0 + skyline is 22 m (local σ only;
  the global ambiguity between distant basins is not in a Fisher number). One CP halves
  it (11 m), two CPs halve it again (5 m), and the ground adds about as much as a CP at
  K ≤ 1 (9.6–9.7 m) and nothing from K = 2 on.
- **K = 3 without skyline is 10 m; with skyline 2 m.** K ≥ 4 is 1–2.5 m with or without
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

RESULTS

## Recommended defaults for the session and the web solve (PROVISIONAL)

Provisional until the sweep's success grid is in (RESULTS). This is what the Fisher
table, the tests and the smoke runs support so far:

- **Turn `ctrl` on when there are ≥ 2 CPs** (`SessionOptions.ctrl = Some(..)`). With
  ≥ 3 it finds the pose from a prior kilometres off (P3P), which the old solve cannot,
  and over-determining points are exact. With 2 CPs and a skyline the Fisher σ is 5 m.
  With 0–1 CPs, keep the old path (or `ctrl-combo`, if the sweep shows a gain): the
  skyline alone leaves the basin ambiguous.
- **`HeightMode::Ground` for hand-held photos** (the web's default case: someone standing
  on the terrain), `eye_height_m` 1.6, `ground_sigma_m` 3. Use `Prior` when a GPS altitude
  is present and trusted, and `Unknown` for aircraft, towers and summits the DEM smooths.
- **`radius_m` and `weak_horizontal_m` from the GPS accuracy**: radius about 3× the
  reported horizontal accuracy, at least 500 m; 5 km when the location was typed in or
  picked on a map. A larger radius only admits more wrong P3P/locus places.
- **Show the diagnostics.** `CtrlResult` gives the weakest position direction and
  `suggest_point` where one more CP would help most. The web can ask for that point when
  the weakest σ is > 30 m.
- Keep `polish_rounds` 2 and `rerender_m` 10 m. These are untuned; they are only safe now
  that the best round is kept.

