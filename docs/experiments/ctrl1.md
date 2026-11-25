# Experiment `ctrl1`: what one control point adds to a skyline

**Status: finished. Dev (n 40 per suite) and held-out (n 59 / 60, read once after the freeze) are
reported separately and never pooled. Raw outputs: `/tank/data/scratch/round2/ctrl1/` (`PREDICTIONS.md`).**

## Answer: does one point help?

On the ground photos, yes, if the point is right; from the air it is not shown. `ctrl1` minus its own
K = 0 (same code, point hidden): gp-ground held-out **+22 (+10..+35)**, dev +10 (−5..+25); synth-air
held-out +10 (−3..+24), dev +10 (−8..+28). It is fragile: with the map point 30 m off (dev only, not
run on held-out) success falls to 22% / 15%, **below no point at all** (45% / 40%). Widening the point's
σ for a map error (`ctrl1-map20`) recovers part of that, at a cost on exact points, and still shows no
gain over K = 0. All the points here are exact on the map with 2 px of click noise, which is optimistic.

Code: `terrain-core/crates/monoplot/src/ctrl1.rs`; bench methods `ctrl1`, `ctrl1-k0` (point
hidden, same renders and solves; more seed nodes because of its yaw grid), `ctrl1-rank` (point
only in the final ranking), `ctrl1-ground`, `ctrl1-ground-k0`; flags `--joint`,
`--ctrl-place near|mid|far`, `--ctrl-shift`, `--gp-points`.

## Method

A known map point at a known pixel fixes two rotation angles at every hypothesised position,
so the search runs over position and height, with the rotation slaved to the point. The
skyline scores the rest. Candidates are ranked by one joint cost: Student-t skyline with
measured σ and autocorrelation, point, orientation and height priors, and line of sight.

## Dev results (K = 1, `mixed` placement, offsets 0/300/1000/2000 m, radius 2500 m)

Success % (Wilson 95%) [per offset]; difference = `ctrl1` minus the row, paired on the same
cases (bootstrap 95%; wins/losses, exact sign test).

| suite | method | success | < 100 m | median m | difference |
|---|---|---|---|---|---|
| synth-air (full) | `ctrl1` | 55% (40–69) [50/50/60/60] | 78% | 19.0 | |
| | `ctrl1-k0` | 45% (31–60) [20/50/50/60] | 72% | 33.9 | +10 (−8..+28), 9/5, p 0.42 |
| | `ctrl-combo` | 52% (37–67) [70/30/50/60] | 72% | 22.4 | +2 (−12..+18), 5/4 |
| | `location` (K = 1) | 50% (35–65) [50/30/50/70] | 62% | 26.9 | +5 (−12..+22), 7/5 |
| gp-ground (horiz + yaw, `gt` points) | `ctrl1` | 50% (35–65) [60/50/40/50] | 88% | 29.1 | |
| | `ctrl1-k0` | 40% (26–55) [50/40/40/30] | 85% | 40.9 | +10 (−5..+25), 7/3, p 0.34 |
| | `ctrl-combo` | 35% (22–50) [50/40/20/30] | 75% | 42.3 | +15 (0..+30), 8/2, p 0.11 |
| | `location` (K = 1) | 40% (26–55) [40/40/40/40] | 72% | 44.7 | +10 (−5..+25), 7/3 |

No method is separated from `ctrl1` at n 40. Median time (quiet machine, single thread):
`ctrl1` 14.9 / 10.9 s, `ctrl1-k0` 34.8 / 32.8 s, `ctrl-combo` 10.1 / 7.9 s, `location` 29 / 27 s.

## Held-out results (n 59 synth-air, 60 gp-ground; read once)

Frozen before opening (dev6 `ctrl1` from the final binary equals dev1 on all 80 rows). One synth-air case
(`air-0023`) has no usable point and is dropped from every row. The last two rows ran without `--ctrl`; same
case ids and offsets. Median wall times of the held-out runs are from a loaded machine; CPU medians
(synth-air / gp-ground): `ctrl1` 13.5 / 10.8 s, `ctrl1-k0` 40.8 / 37.9, `ctrl1-rank` 37.7 / 37.8,
`ctrl-combo` 13.1 / 9.2, `location` (K = 1) 30.6 / 31.9.

| method | synth-air (full) | `ctrl1` minus it | gp-ground (horiz + yaw) | `ctrl1` minus it |
|---|---|---|---|---|
| `ctrl1` | 53% (40–65), 17.9 m | | 52% (39–64), 28.9 m | |
| `ctrl1-k0` | 42% (31–55), 31.3 m | +10 (−3..+24), 12/6 | 30% (20–43), 45.5 m | **+22 (+10..+35)**, 15/2, p 0.002 |
| `ctrl-combo` | 36% (25–48) | **+17 (+3..+31)**, 14/4 | 42% (30–54) | +10 (−3..+23), 11/5 |
| `combo-ctrl` | 42% (31–55) | +10 (−3..+24), 12/6 | 37% (26–49) | **+15 (+3..+27)**, 12/3 |
| `location` (K = 1) | 41% (29–53) | +12 (−2..+25), 12/5 | 43% (32–56) | +8 (−2..+18), 8/3 |
| `ctrl1-rank` | 47% (35–60) | +5 (−7..+17), 8/5 | 32% (21–44) | **+20 (+7..+33)**, 15/3 |
| `combo` (K = 1) | 31% (20–43) | **+22 (+5..+39)** | 27% (17–39) | **+25 (+12..+38)** |
| `location`, no point | 25% (16–38) | **+27 (+14..+41)** | 25% (16–37) | **+27 (+15..+38)** |
| `combo`, no point | 27% (17–40) | **+25 (+10..+42)** | 22% (13–34) | **+30 (+17..+43)** |

- `ctrl1` minus `ctrl1-k0` is the only comparison that isolates the point; it was the primary one.
  The secondary rows are many and not corrected for multiplicity. Part of the gain over `combo` and
  `location` without a point is the search, not the point.
- The two suites and splits disagree on size: gp-ground +22 held-out against +10 dev. The intervals
  overlap; the dev one includes 0.
- Dev, the same rows (synth-air / gp-ground, `ctrl1` minus the row): `ctrl1-rank` +12 (−5..+30) / 0
  (−15..+15); `combo-ctrl` −2 (−15..+10) / +8 (−8..+22); `combo` (K = 1) +10 (−8..+28) / +18 (+2..+32);
  `location`, no point +32 (+15..+50) / +15 (−2..+32); `combo`, no point +20 (0..+38) / +20 (+2..+38).
  `combo-ctrl` beat `ctrl1` by a hair on synth-air dev (58% vs 55%) and lost by 10 on held-out: noise, at
  this n. P12 (+10 each; rank-only between K = 0 and K = 1) was right on synth-air and too small on gp-ground.
- The `--joint` audit below was not run on held-out.

## Audit of the failures (oracle: the truth is polished with the same cost)

search = the estimate's joint cost is > 4 above the truth-polished one; precision = fits as
well, within 150 m, but the truth-polished pose fails too (artifact) or not (near);
far = fits as well, > 150 m away.

| suite | method | ok | search | far | precision, near | precision, truth fails too |
|---|---|---|---|---|---|---|
| synth-air | `ctrl1` | 22 | 3 | 5 | 1 | 9 |
| synth-air | `ctrl-combo` | 21 | 6 | 6 | 1 | 6 |
| gp-ground | `ctrl1` | 20 | 5 | 2 | 2 | 11 |
| gp-ground | `ctrl-combo` | 14 | 10 | 2 | 4 | 10 |

- The truth-polished pose itself passes only 23/40 (synth-air) and 24/40 (gp-ground): **most
  failures are not a wrong place and not the search.** Whether they are a flat valley
  (information) or the polish is the subject of Task A below; it is not settled.
  Polishing the truth is an upper reference for this cost, not an information bound.
- A place that beats the truth basin by > 4 is found in 1 of 40: **far ambiguity is rare**. The
  5 "far" synth-air failures include very high cameras (2000 m AGL) whose own valley is
  hundreds of metres long.
- ctrl.md's "mostly ambiguity" counted vertical skyline misfit only, without the point and
  without re-polishing; it does not hold. "ctrl-combo = combo" tested no search that sees
  the point.
- A prediction was wrong: more than half of ctrl-combo's "ambiguous" failures were to be
  search failures; it is 6/19 (synth-air) and 10/26 (gp-ground).

## Which points mode

The observed gp-ground skyline is GeoPose3K's depth map, rendered by its own camera.
`--gp-points gt` (default) keeps the points in that camera, as a real click would;
`truth` moves only the points into the scored camera (eye height over our DEM; the altitudes
differ by −9..+33 m), so the points are exact and the skyline is not. `gt` is the realistic
mode; `truth` is reported for comparison only. synth-air has no such mismatch.

## Tried, no effect (dev, n 40)

Reweighting the last solve with the joint cost's noise and autocorrelation: 52% vs 55%
(synth-air), 50% vs 50% (gp-ground). `HeightMode::Ground` with it: 50%. Both were predicted
to gain.

## Known failure

A point on the far skyline (11 km) of a smooth noise-free scene: 66 m off, and a second place
668 m off at 0.14 px (ignored test `skyline_point_recovers_a_camera_700_m_away`). The joint
cost of the 58 m-off polished pose is 0.893, of the truth 0.904: the data cannot tell them
apart, and a skyline point adds little to a skyline. Moving the test's point nearer is what made the
other test pass; both are kept.

## Task A: why the truth-polished pose misses the bars (dev, oracle start)

Everything in this section starts from the true pose, so it is an oracle. Per-case decomposition of
the frozen polish (`dec.py` over the dev `--joint` files; K = 1, n 40):

| suite | AGL | n | horiz median / p75 m | fail 30 m (of which 30–60 m) | fail height | only height | yaw |
|---|---|---|---|---|---|---|---|
| synth-air | < 60 m | 13 | 11 / 16 | 3 (2) | 3 | 2 | 0 |
| synth-air | 60–400 m | 12 | 11 / 20 | 1 (1) | 1 | 1 | 0 |
| synth-air | 400–1000 m | 4 | 15 / 25 | 0 | 0 | 0 | 0 |
| synth-air | > 1000 m | 11 | 85 / 238 | 10 (2) | 0 | 0 | 0 |
| gp-ground | 1.6 m | 40 | 27 / 49 | 16 (12) | 28 | 14 | 0 |

- Yaw never fails. 10 of the 17 synth-air misses are the 30 m bar at > 1000 m AGL, where the bar
  does not grow with the height. On gp-ground 34 of 40 heights end above the truth.
- K = 0, truth-polished: synth-air 23/40 (K = 1: 23/40), gp-ground 15/40 (K = 1: 24/40). So from the
  truth, one point adds nothing measurable on synth-air and about 22 points on gp-ground.
- The earlier text's "flat valley" explanation was never tested; the following is the test of it.

**Exact polish.** `--polish-audit` re-renders the skyline at every position tried (no height stack, no
parallax approximation). Four synth-air cases:
the frozen polish moves 13 m off the truth (z 2–3 against the cost's own Gauss–Newton σ of 5 m, and
its exact cost is about the truth's); noise-free, 0.3 m median (one case > 8 m). The exact polish moved
0–3 m, but this is **not** evidence of accuracy: started 25 m off the truth it stalls 10–20 m away with
a cost 10 above the truth's and reports convergence (2 cases, the run was stopped there). Likely cause,
untested: the rendered skyline's sampling moves with the position and makes the exact cost bumpy.
Two things that follow: z-scores from any exact-from-truth run are biased low, and the 4-case numbers
must not be quoted as a result.

**Cost profile** (`POLISH_VARIANTS=profile`, n 8 per suite, one random direction per case, rotation
re-solved, 1 m steps, 25 m): that cause is not supported on synth-air. The cost is smooth there (median
second difference at most 0.5, 0–3 local minima and only where the valley is flat); on gp-ground 2 of 8
cases jump by hundreds to thousands. Finer azimuths or a finer ray step change little. Why the exact
polish stalls is therefore unknown (its height direction and its solver were not profiled).

**Surrogate audit** (`--polish-audit`, n 40 per suite, dev). The surrogate (`polish_surrogate`) is a per-azimuth-bin
quadratic in (e, n, z) fitted to 15 renders. "base" is the frozen polish. **Both start at the truth (oracle), which is
favourable to both**; the second number starts 25 m off it, which still gives the right basin. The surrogate arm
also uses all skyline points (median 256 on synth-air, 296 on gp-ground) against at most 96, and measured Student-t
weights against a 3 px Cauchy. Solver, points and weights are confounded in this table; the ablation below separates
the points, not the weights.

| suite | start | base pass | surrogate pass | difference (paired) | horiz median, base / sur |
|---|---|---|---|---|---|
| synth-air | truth | 23/40 | 34/40 | **+28 (+10..+45)**, 13/2 | 15.8 / 5.8 m |
| synth-air | 25 m off | 19/40 | 32/40 | **+32 (+18..+50)**, 14/1 | 22.0 / 9.9 m |
| gp-ground | truth | 24/40 | 29/40 | +12 (−2..+28), 8/3 | 26.8 / 18.8 m |
| gp-ground | 25 m off | 23/40 | 29/40 | +15 (0..+30), 9/3 | 24.5 / 21.4 m |

- **Per-case z** (median, bootstrap 95%; calibrated 2-D is about 0.83): synth-air obs surrogate 0.77 (0.59–1.15),
  sim 1.22 (0.85–1.36); gp-ground sim 1.16 (0.80–1.24), **obs 5.00 (2.62–6.46)**. `base`'s z is against the exact
  cost's σ, not its own, so it is not a calibration figure.
- **sim vs obs on gp-ground** (sim = our DEM's skyline + 1.5 px, no DEM mismatch): surrogate 40/40 vs 29/40 (obs minus sim
  −28, −40..−15; horiz −20 m in sim's favour, −25..−15), base 37/40 vs 24/40 (33 points, 17..50). So on the ground DEM
  mismatch, not the polish, is the remaining error at K = 1; P20 was right. On synth-air the surrogate is 34 in both.
- **Huge z** (> 10, the means are dominated by them and are not used). Synth-air from the truth: 3 obs cases,
  whose ends cost 3–8 *less* than the truth, with Mahalanobis² of thousands: the local quadratic covariance is far too thin
  in one direction, so z overstates the error (a curved valley or a bad surrogate Hessian; not separated). From 25 m off: 5 of 6 end *above* the
  truth's cost (two cameras at 5.6 and 29.5 m AGL with measured σ of 22 and 16 px, neff 0.1–0.2): **real local minima
  of the surrogate**; convergence reports true. Gp-ground obs: every case > 10 costs at least 1 less than the truth from the truth,
  and 7 of 8 from 25 m off: DEM mismatch; about half with neff < 0.25.
- From truth and from 25 m off the surrogate ends < 5 m apart in 22/40 (obs and sim, synth-air; 55%), so P25's 70% is wrong; its pass
  rate barely changes with the start (34 vs 32, gp-ground 29 vs 29).
- The noise-free (`clean`) audit: base 38–39/40, surrogate 39–40/40. Both solvers are right on clean data.
- End to end the gain is smaller (below): the search's start is not the truth, and refinement helps only cases already in the right valley.

**Surrogate or more points?** Ablation (`abl7` against the `pol5` rows; dev, n 40 per suite, same ids and cases,
observed data). **Oracle start**: every row starts at the truth or 25 m off it, so this says nothing about finding
the place. Passes out of 40:

| suite | start | frozen, 96 | frozen, all | surrogate, 96 | surrogate, all |
|---|---|---|---|---|---|
| synth-air | truth | 23 | 25 | 31 | 34 |
| synth-air | 25 m off | 19 | 23 | 29 | 32 |
| gp-ground | truth | 24 | 23 | 29 | 29 |
| gp-ground | 25 m off | 23 | 21 | 29 | 29 |

Paired differences in points (bootstrap 95%; wins/losses):

| suite | start | surrogate − frozen, 96 | surrogate − frozen, all | all − 96, frozen | all − 96, surrogate |
|---|---|---|---|---|---|
| synth-air | truth | **+20 (+2..+38)**, 11/3 | **+22 (+8..+38)**, 10/1 | +5 (−5..+15), 3/1 | +8 (−2..+20), 4/1 |
| synth-air | 25 m off | **+25 (+10..+40)**, 11/1 | **+22 (+8..+38)**, 10/1 | **+10 (+2..+20)**, 4/0 | +8 (0..+18), 3/0 |
| gp-ground | truth | +12 (−2..+28), 7/2 | +15 (0..+30), 8/2 | −2 (−15..+10), 3/4 | 0 (−12..+12), 3/3 |
| gp-ground | 25 m off | +15 (0..+30), 9/3 | **+20 (+5..+35)**, 9/1 | −5 (−15..+5), 1/3 | 0 (0..0), 0/0 |

- **Most of the gain is not the extra points.** At equal point counts the surrogate arm is still 12–25 points ahead.
  On synth-air extra points may add a smaller part (+5..+10; one of four intervals excludes 0); on gp-ground
  they show none. "0 (0..0)" only means that the same 29 cases pass; the poses differ.
- **Whether it is the smoothing is not settled.** The surrogate arm also has measured Student-t weights, its own
  recentring and 6 rounds. Smoothing and weights were not varied apart, and the profile above found no bumps on
  synth-air that smoothing would need to remove. So: smoothing, weights, or both; untested.
- **It survives the 25 m start.** The differences there are as large as from the truth. Both arms lose 2–4 cases on
  synth-air; on gp-ground the surrogate arm loses none net (4 cases gained, 4 lost). The ends agree to < 5 m in
  only 23 / 22 of 40 (96 / all) on synth-air and 17 / 14 on gp-ground (frozen: 25 / 21 and 28 / 32), so it is the
  pass rate that survives, not the exact end.
- On gp-ground the passes are gained near the bar: the median paired change in horizontal error, surrogate minus
  frozen, is −0.8 m (−9.2..+2.7) at 96 points and −5.7 m (−10.7..−2.2) at all, and from 25 m off neither is
  separated from 0. On synth-air it is −5 to −10 m, separated in all four comparisons.
- P29: `base-all` on synth-air, +3 cases predicted, +2 seen: right. The surrogate at 96 points, half of the +11 predicted,
  +8 seen (points then add 3): the split was wrong in the point estimate, though half is inside the interval.
  P17 (all points: synth-air +3, gp-ground 0) was written for this comparison: +2 / −1.
- Sixteen comparisons, not corrected for multiplicity; dev only, nothing was decided on it.

## More dev results (n 40, K = 1, paired against `ctrl1` mixed; difference = `ctrl1` minus the row)

| variant | synth-air (full) | difference | gp-ground (horiz + yaw) | difference |
|---|---|---|---|---|
| mixed (reference) | 55% (40–69) | | 50% (35–65) | |
| near | 48% (33–63) | +8 (−8..+22) | 50% (35–65) | 0 (−18..+18) |
| mid | 52% (37–67) | +2 (−12..+18) | 52% (37–67) | −2 (−18..+12) |
| far | 48% (33–63) | +8 (−8..+22) | 42% (29–58) | +8 (−10..+25) |
| map point 30 m off | 22% (12–38) | **+32 (+12..+50)** | 15% (7–29) | **+35 (+20..+50)** |
| map point 100 m off | 5% (1–17) | **+50 (+32..+65)** | 8% (3–20) | **+42 (+28..+57)** |
| `--gp-points truth` | | | 55% (40–69) | −5 (−20..+10) |

- Placement makes no measurable difference: the predicted +20 for near points (P10) is wrong.
- **A point that is 30 m off on the map is worse than no point** (K = 0 minus shifted, paired: synth-air +22 (+2..+40), gp-ground +25 (+10..+40)). The point's cost allows 2 px and 3 m of height, and has no term for a horizontal map error.
- Denser search (121 sites, 400 solves): search failures 3 → 1 (synth-air) and 5 → 4 (gp-ground),
  success unchanged at 22/40 and 20/40. P11 (about half of the search failures) is right in the count and
  irrelevant to success.
- K = 0 audit: synth-air ok 18, search 3, far 6, near 6, truth fails too 7; gp-ground ok 16,
  search 5, far 1, near 2, truth fails too 16.

## Variants, decided on dev (n 40, paired, rules written before the runs)

| variant | synth-air | gp-ground | rule |
|---|---|---|---|
| `ctrl1-sur` minus `ctrl1`, end to end | 55 → 68%, +12 (0..+25), 6/1, p 0.13 | 50 → 48%, −2 (−10..+5), 1/2 | not met (P27: an interval that excludes 0 on one suite and ≥ 0 on the other) |
| its extra CPU per case (mean) | 10.1 s (9.0..11.1) | 8.9 s (8.0..9.9) | P28 right |
| `ctrl1-map20` minus `ctrl1`, exact points | −8 (−18..0) | −10 (−22..0) | not met (P26: loss < 5) |
| `ctrl1-map20` minus `ctrl1`, 30 m shift | 22 → 38%, **+15 (+2..+28)** | 15 → 35%, **+20 (+10..+32)** | met |
| `ctrl1-map20` at the 30 m shift minus K = 0 | 38 vs 45%, −8 (−25..+10) | 35 vs 40%, −5 (−20..+10) | no gain from the point |

Both fail their rule, so neither had a held-out run, and both are dev-only and exploratory. `map20` costs
no time (−0.3 / −0.1 s). With a map error of 30 m, `map20` makes one point roughly neutral; it does not make it help.
The 20 m was not tuned; 10 m or a heavier-tailed point cost is untested. `ctrl1-sur` is +10 s for a synth-air gain
whose interval touches 0: untested at larger n rather than disproved.
