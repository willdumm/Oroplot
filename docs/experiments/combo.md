# Experiment `combo`: annealed search, fast renders, ranked places, one control point

Workspace `combo`, 2026-11-22. Change on top of the merge of `anneal` (wqwpmnyk), `mipmap`
(kyrkslzt) and `vote` (zouvsvwy). Code: `terrain-core/crates/monoplot/src/combo.rs`, small
additions to `anneal.rs`, bench changes in `monoplot-cli/src/bench_pose.rs` and
`bench_skyline.rs` (`--hull`). Bench methods: `combo` (and `combo-slow`, `combo-ctrl`).
Raw outputs: `/tank/data/scratch/bench-pose/combo/` (`dev1`, `d80`, `d80b`: dev sweeps;
`final/`: held-out runs; `hull-*.log`: renderer probe).

## Idea

1. Take `anneal`'s coarse-to-fine solve (blurred normal-distance residual, log-AGL and
   reparameterised couplings, 7 sites × 5 yaws × 3 heights, polish).
2. Render through `mipmap`'s skyline-only renderer, and spend the time saved on coverage.
3. Return a ranked set of distinct places with weights instead of one winner, since from
   altitude several places 1–1.6 km apart can fit equally well.
4. Measure whether one clicked landmark (a control point) then decides between them.

## Summary

- **Accuracy = anneal's, a bit faster.** Held-out synth-air n 80: `combo` 39% (29–50),
  `anneal` 39%, `dense` 26%, `location` 22%. CPU per case 6.0 s (`anneal` 7.3, `dense`
  19.5, `location` 27.2). gp-ground: all 4–5%, `combo` 4.8 s/case.
- **The speed savings did not buy accuracy.** The fast renderer only helps the
  full-resolution polish (5–6×); anneal's coarse 4 km site render is already as fast as a
  fast stack. Spending the savings on 13–19 sites, 6 polished candidates or per-height-
  band starts moved dev success by 0 to +3 of 80 cases at 1.5–2.3× the time. They went
  instead into polishing every candidate to full resolution, so places compare.
- **The set is an ambiguity detector, not a list that holds the truth.** 21 of 80
  synth-air sets had several places; the top place was right in none of them, and the
  truth was in 1. The places are samples 40–400 m around the truth along a valley of
  near-equal fits. A single place was right 53% of the time.
- **One control point decided nothing for `combo`** (39% → 39%): re-ranking never changed
  the winner, because the ambiguous sets do not contain the truth. It lifted `location`
  from 22% to 32%. Used inside the annealed search, it gave 35%: it fixes gross errors and
  pulls near-misses off. The point is a good *verifier*: > 6 px error flagged 13 of the 48
  wrong answers, with no false alarm on the 31 right ones.
- **Remaining synth-air failures: 28 information limits, 21 search failures** (12 of
  those low cameras sent 0.2–1.9 km away).

## What was built

- **Merge.** The three conflicting files (`lib.rs`, `main.rs`, `bench_pose.rs`) only
  registered modules, subcommands and methods; all of `anneal*`, `dense`, `vote*`,
  `bench-skyline` and `vote-probe` stay available. `run` uses vote's `build_cases` and
  keeps the pool anneal's `--diag` needs.
- **`HeightPanorama::from_skylines` / `render_fast`** (anneal.rs). Builds anneal's
  per-azimuth upper envelope from one `render_skylines` march at a stack of heights:
  each height's skyline sample contributes its line tan el(z) = t + (z_top − z)·w. The
  envelope is exact at the stack's heights (test: < 1e-4°, f32 storage) and, between
  them, misses samples that are on the true envelope only there.
- **`AnnealOptions`** gained (all off by default, so `anneal` is unchanged): `fast`
  (polish renders as fast stacks, `polish_stack` heights from a third of the candidate's
  height through it to the top, then every finalist re-scored against an exact
  `render_skyline` at its pose), `fast_sites`, `band_keep`, `polish_candidates`,
  `polish_all_full` (every candidate polished to full resolution and returned as
  `finalists`), `polish_direct`, `use_control`. `AnnealResult` gained `finalists` and
  `site_s`.
- **`combo.rs`**: `search_combo(input, &ComboOptions) -> ComboResult { places, best,
  found, sigma_px, neff_factor, .. }`, each `Place { camera, agl_m, score_px, delta,
  weight, prob }`, and `rerank_with_control(input, &result, &control, σ)`. Plain data,
  ready for the web worker; the UI is not wired.
- **bench-pose**: `combo`; `--ctrl 1`; set metrics (`set_size`, `set_hit`, weight and
  calibrated probability on the correct place, calibration tables, Brier score, Wilson
  95% intervals on every success rate), a `place_errs` CSV column (each place's errors);
  with `--ctrl`, `combo`'s `score_px` column holds the control point's reprojection
  error at the final camera; `BENCH_IDS` to rerun single cases.
- **bench-skyline `--hull`**: times and checks the two ways of building the envelope.

### The ranked set and its weights

After polishing, finalists that meet the success criterion between themselves (< 30 m,
height within max(5 m, 10%), yaw within 1°) are merged. Each place is scored with a
likelihood of its per-point normal residuals r against an exact render:

- Student-t deviance per point, (ν+1)·ln(1 + r²/(νσ²)), ν = 4: r²/σ² for inliers like a
  Gaussian, logarithmic for the 10% outlier columns the synthetic detector produces.
- σ = 1.4826 × median|r| of the best place (the observed noise floor, ~1.0–1.6 px against
  1.5 px injected noise).
- Neighbouring residuals are correlated, so the deviance difference is multiplied by
  n_eff/n = (1 − ρ₁)/(1 + ρ₁) (AR(1), ρ₁ = lag-1 autocorrelation of the best's inlier
  residuals; typically 0.7–1.0 here).
- Δ = scaled deviance minus the best's is a likelihood-ratio statistic. Places with
  Δ ≤ 9.21 (χ²₂ at 99%: the alternatives differ mainly in two horizontal coordinates)
  are kept, with weights exp(−Δ/2), normalised.

These relative weights are only conditional on the truth being one of the places found.
The dev runs showed it usually is not when the set has several places (see below), so
`ComboResult::found` adds a calibrated probability that the set holds the truth at all,
fitted on 160 dev cases (the final configuration, polish stacks of 8 and of 4 heights): one place 0.78 / 0.74 / 0.43
for best-place AGL < 30 / 30–300 / ≥ 300 m; several places 0.09. `Place::prob` = weight ×
found, and the rest is "somewhere not found".

### One control point (`--ctrl 1`)

For each case the bench renders the true view, takes the ridge points (silhouette edges,
skyline included) inside the image, keeps those between the 30th and 70th percentile of
distance, and picks the highest in the image: a peak of a mid-distance ridge. Its map
point is the DEM point there, its pixel the true projection plus 2 px Gaussian noise per
axis. Methods see it in `Problem::control`.

- `location` uses it in every solve (as it always did with control points).
- `combo` re-ranks its set: Δ + (e/5 px)² per place (e = the point's reprojection
  error at that place, σ = 2 px click ⊕ the place's own pose error), then re-solves the
  best two with skyline + control point (`solve::solve`, position free, against an exact
  skyline-only render) and keeps the better.
- `combo-ctrl` uses it inside the annealed search instead (a robust residual counting as
  4 skyline points, σ = max(2 px, blur scale)), and in the place deviance.

## Renderer: envelope from the top vs fast stack (`bench-skyline --hull`)

Error = |Δ elevation| between the envelope evaluated at 13 heights between the stack's
and a direct full render there (every bin of a 150° sector), 1 thread.

Site renders (coarse 6, top 4 km, stack from 1.6 m, 6 positions):

| envelope | build s (med) | p99 ° | p99.9 ° | max ° | bins > 0.05° |
|---|---|---|---|---|---|
| full render from the top (anneal) | **0.095** | 0.015 | 0.149 | 0.275 | 0.27% |
| fast stack, 8 heights | 0.074 | 0.53 | 2.1 | 4.3 | 5.5% |
| fast stack, 16 heights | 0.114 | 0.087 | 0.48 | 1.2 | 1.4% |
| fast stack, 24 heights | 0.124 | 0.011 | 0.15 | 0.37 | 0.40% |

(The top render's residual 0.27% is a reach difference: from 4 km it sees terrain beyond
the reach a direct render at a lower height is given; it is not an envelope error.)

Polish renders (full resolution, 5 positions):

| envelope | top 450 m, stack from 100 m: s / p99.9 ° / max ° | top 155 m, from 1.6 m: s / p99.9 ° / max ° |
|---|---|---|
| full render from the top | 1.53 / 0 / 0 | 1.36 / 0 / 0 |
| fast stack, 4 heights | 0.23 / 0.56 / 1.7 | 0.24 / 0.84 / 3.0 |
| fast stack, 8 heights | 0.28 / 0.036 / 0.69 | 0.29 / 0.31 / 1.3 |

So the two tricks overlap but win in different places:

- **Sites (coarse, 4 km reach): keep anneal's single render from the top.** It is faster
  than a stack accurate enough to replace it, and exact. The 6× coarse site render is
  cheap (~0.1 s); the site phase is dominated by LM (~3 s of 105 starts).
- **Polish (full resolution, narrow height range): fast stacks, 5–6× faster**, but not
  exact between rungs. To keep the *output* exact, every finalist is re-scored against
  an exact `render_skyline` at its pose (bit-identical to `Panorama::render`, as mipmap
  showed); the stack only steers LM. 4 and 8 heights gave the same dev success (40% vs
  39%, n 80), so `combo` uses 4.

## Dev results (synth-air, `--split dev`, `--threads 3`: wall times inflated, compare within)

| variant (n 80) | success | set_hit | mean set size | wall s/case (med) |
|---|---|---|---|---|
| anneal | 33 (41%, 31–52) | – | 1 | 9.4 |
| combo, polish 3, stack 8 | 31 (39%) | 32 | 1.59 | 7.6 |
| **combo, polish 3, stack 4 (final)** | 32 (40%) | 32 | 1.62 | 6.9 |
| combo, polish 6 | 32 (40%) | 33 | 2.09 | 11.2 |
| combo, 13 sites | 31 (39%) | 36 | 1.62 | 15.4 |
| combo, 19 sites | 34 (42%) | 35 | 1.50 | 16.1 |
| combo, best start per height band (sites and polish) | 32 (40%) | 32 | 1.60 | 9.9 |

n 40 (dev1): anneal 50%, combo (fast polish) 42%, combo-slow (same with full renders) 50%;
the 6 cases that differ moved both ways and changed with the polish stack size alone
(air-0284 succeeds with 4 or 32 heights, fails with 8 or 16): polishing a high camera is
chaotic, not biased by the fast renders. On n 80 combo and anneal are 32 vs 33.

What the savings bought: nothing measurable. More sites (13, 19) and more polished
candidates each cost 1.6–2.3× the time and moved success by −0 to +3 cases (within the
interval), set_hit by +1 to +4. Anneal's suggested fix (best start per height band kept
through σ = 2°, and polished) changed no outcome: the low cameras placed high are not
lost in the start ranking. `combo` therefore keeps 7 sites and 3 polished candidates, and
the savings are spent on polishing every candidate to full resolution (needed for
comparable place scores) and on the exact final re-scores.

Vote's index as an extra proposal source was not tried: building it alone costs
~12 s/case (vote.md), more than a whole `combo` search.

## Held-out results

All four methods ran in one process per suite, `--split heldout --n 80 --threads 3`
(load 3 on 4 cores, no other agent); success with the Wilson 95% interval. Times per
case are from separate `--threads 1` runs (n 12 held-out cases of each suite, all four
methods in one process): mean wall = mean CPU within 0.1 s.

### synth-air, held-out, n 80

| method | success (95% CI) | horiz m med / p90 | \|Δh\| m med / p90 | \|yaw\| ° med / p90 | s/case, threads 1 | panoramas |
|---|---|---|---|---|---|---|
| location | 18 = 22% (15–33) | 71 / 1466 | 23.9 / 302 | 0.21 / 15.0 | 27.2 | 255 |
| dense | 21 = 26% (18–37) | 48 / 1138 | 13.3 / 171 | 0.17 / 14.8 | 19.5 | 1320* |
| anneal | 31 = 39% (29–50) | 43 / 685 | 10.0 / 246 | 0.11 / 5.1 | 7.3 | 15 |
| **combo** | **31 = 39% (29–50)** | 44 / 605 | 9.5 / 208 | 0.13 / 7.4 | **6.0** | 55* |

\* skyline-only panoramas count once per height in a multi-height march.

By true AGL (anneal / combo): < 30 m 32% / 36%, 30–300 m 58% / 62%, ≥ 300 m 27% / 19%
(n 28 / 26 / 26). By offset 0 / 100 / 300 / 1000 m: anneal 40 / 35 / 55 / 25%, combo
30 / 40 / 55 / 30%.

### gp-ground, held-out, n 80

| method | success (95% CI) | horiz m med / p90 | \|Δh\| m med / p90 | \|yaw\| ° med / p90 | s/case, threads 1 |
|---|---|---|---|---|---|
| location | 4 = 5% (2–12) | 47 / 359 | 15.8 / 54.9 | 0.14 / 1.27 | 27.7 |
| dense | 4 = 5% (2–12) | 43 / 174 | 15.9 / 51.0 | 0.12 / 0.62 | 18.0 |
| anneal | 3 = 4% (1–10) | 48 / 313 | 14.9 / 90.8 | 0.13 / 0.74 | 6.6 |
| **combo** | 3 = 4% (1–10) | 45 / 336 | 14.9 / 77.4 | 0.13 / 0.65 | **4.8** |

Ground cases stay DEM-limited for every method (see anneal.md: the GT pose is not the
skyline optimum under our DEM).

### Place sets (held-out)

| suite | top place correct | set holds the truth | mean set size | sets with > 1 place | top right when 1 place | top right when > 1 place | set holds truth when > 1 place |
|---|---|---|---|---|---|---|---|
| synth-air | 31/80 | 32/80 = 40% (30–51) | 1.38 (max 3) | 21 | 31/59 = 53% | 0/21 (0–15%) | 1/21 |
| gp-ground | 3/80 | 3/80 | 1.24 | 17 | 3/63 | 0/17 | 0/17 |

Calibration on synth-air held-out (every place of every set):

| relative weight bin | places | mean weight | fraction correct |
|---|---|---|---|
| 0–0.1 | 10 | 0.04 | 0.00 |
| 0.1–0.3 | 15 | 0.19 | 0.07 |
| 0.3–0.9 | 23 | 0.59 | 0.00 |
| 0.9–1.0 | 62 | 1.00 | 0.50 |

| calibrated probability bin | places | mean | fraction correct (95% CI) |
|---|---|---|---|
| 0–0.1 | 51 | 0.04 | 0.02 (0–10%) |
| 0.3–0.5 | 15 | 0.43 | 0.33 (15–58%) |
| 0.7–0.9 | 44 | 0.76 | 0.59 (44–72%) |

- The relative weights are not calibrated: they rank places correctly only given that
  the truth is among them, which happens in 1 of 21 multi-place sets.
- The calibrated probability is right in direction and order but optimistic on held-out
  data: 41.6 expected correct places against 32 (dev had 63% of single-place sets right,
  held-out 53%). Brier score 0.41 on synth-air; meaningless on gp-ground (0.89), where the
  table, fitted on synthetic cases, predicts 0.77 for single places that are right 5%.
- The useful, robust signal is binary: a set with more than one place means "don't
  trust this", and was right 21 of 21 times on synth-air and 17 of 17 on gp-ground.

### One control point (synth-air held-out, `--ctrl 1`, n 79: one case had no ridge point in view)

| method | without the point (n 80) | with one point | s/case (threads 3) |
|---|---|---|---|
| location | 18 = 22% (15–33) | 25 = 32% (22–43) | 32.6 |
| combo (re-rank set + re-solve best two) | 31 = 39% (29–50) | 31 = 39% (29–50) | 8.1 |
| combo-ctrl (point inside the annealed search) | 31 = 39% | 28 = 35% (26–46) | 7.0 |

- **Re-ranking keeps the right place when it is ranked first** (31 of the 32 sets that
  hold the truth; in the 32nd, air-0098, the correct place was second (19 m off, behind
  one 46 m off) and the point did not swap them), **but it never changes the answer**: in every case the
  re-ranked best was the skyline-only best. The 20 multi-place sets do not contain the
  truth, so there is nothing to pick.
- **The first re-solve version made things worse** (31 → 28): `solve::solve` with the
  point drifted 7 correct places by 20–700 m, and its skyline misfit, evaluated with
  first-order parallax after the move, looked good. Scoring every found and re-solved
  candidate against an exact render at its own pose fixed that (28 → 31); a re-solve now
  wins only when it is better.
- `location` gains 7 cases (+10 points) from the point because it uses it in every one of
  its 255 solves, from many starting positions.
- `combo-ctrl` trades: it fixes gross errors (|Δh| p90 71 m vs 208 m, |yaw| p90 3.4° vs
  7.4°) and wins 7 cases, but loses 10 near-misses (30–90 m off) where a 2 px click on a
  mid-distance point pulls a correct skyline fit by tens of metres.
- **What the multi-place sets are** (checked per place on the 20 held-out multi-place
  sets): mostly 2–3 points 40–400 m from the truth with yaw within 0.3°, i.e. samples
  along an elongated valley of near-equal fits that contains the truth but not at a
  sampled point (e.g. air-0057: places 64, 44 and 104 m off; air-0098: 46 and 19 m). The
  rest (air-0327, -0351, -0301, -0175, -0339) are gross search failures 0.5–2 km off.
- **The point as a verifier**: its reprojection error at the final camera was ≤ 5.6 px
  in all 31 correct cases, and > 6 px in 13 of the 48 wrong ones (up to off-image).
  So "error > 6 px ⇒ reject" catches the gross failures with no false alarm here, but
  one 2 px click on a mid-distance point cannot see the 40–400 m valley errors: they
  move it by less than its noise.

## Remaining failures

`--diag` on the 49 synth-air held-out failures of `combo` (each estimate and the true
camera scored against their own full-resolution render). Information limit: the winner
fits at least as well as the truth (within 2%) under the vertical or normal residual;
search failure: the truth fits better.

| true AGL | information limit | search failure |
|---|---|---|
| < 30 m | 10 | 8 |
| 30–300 m | 4 | 6 |
| ≥ 300 m | 14 | 7 |
| all | **28** (13 of them multi-place sets) | **21** (8 multi-place) |

- The information-limit failures are mostly near misses: median horizontal error ~70 m,
  11 of 28 within 50 m (failing on height or the 30 m radius). No skyline residual
  separates them from the truth (anneal.md found the same with blurred residuals).
- 12 of the 21 search failures are low cameras (< 70 m AGL) placed 200–1900 m away with
  a much worse score (4–9 px vs 2.7–3.4 px at the truth): the truth's basin was never
  reached. The rest are high cameras whose score is 1–3% worse than the truth's, i.e. at
  the edge of the information limit.
- Neither more sites (13, 19), more polished candidates, nor per-height-band starts
  fixed the low-camera search failures on dev.

## What didn't work / caveats

- Speed into coverage: see above; the search is not coverage-limited on these suites.
- The relative weights alone are badly over-confident: a top weight of 0.99 is right 57%
  of the time, because the failures are cases where the truth was never found, not
  cases where it lost a close vote. A set with several places is the useful signal
  (top place right 7% of the time on dev, against 63% for a single place), hence the
  calibrated `found` probability.
- `found` is a 6-cell table fitted on synth-air dev; it has no meaning for real photos
  until refitted there.
- The fast polish is not exact between stack heights; outputs are re-scored exactly, but
  the search path differs from `combo-slow` case by case.

## Next steps

1. **Report a region, not points.** The ambiguous sets are samples of one elongated
   valley around the truth. Return the valley (the final LM's position covariance, or
   the hull of the near-equal places plus their spread) and test coverage of the truth
   by that region; it should be far better calibrated than 2–3 sampled points.
2. **Use the set size as the UI trigger.** "More than one place" was never right on
   held-out data (0/38 over both suites) and costs nothing; show the places and ask for
   a landmark only then. Refit `FOUND_TABLE` on real photos before showing
   probabilities.
3. **Ask for a near or a far-to-the-side landmark, not a mid-distance one.** A 2 px click
   on a mid-distance ridge point moves by less than its noise across the valley. A
   point whose bearing changes most along the valley direction (computable from the set)
   would decide; and two points would also fix the orientation independently.
4. **Low-camera search failures** (12 of 21): the low cameras need starts at ground
   level across the whole disc, e.g. dense's cheap multi-height site screening for
   AGL < 50 m feeding anneal's solve, rather than more anneal sites.
5. Drop the coarse-3 polish stage when polishing with fast stacks (`polish_direct`, not
   measured) and use an analytic Jacobian: the site phase (~3 s of LM) is now most of
   `combo`'s 6 s.
