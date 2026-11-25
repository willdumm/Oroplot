# Experiment `ctrl1`: what one control point adds to a skyline

**Status: dev results only (n 40 per suite); the held-out runs are in progress and have not
been looked at. They will be reported separately from dev, never pooled. Raw outputs: `/tank/data/scratch/round2/ctrl1/` (`HANDOFF.md`, `PREDICTIONS.md`).**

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

## Task A: why the truth-polished pose misses the bars (dev, oracle start; IN PROGRESS)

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

**Candidates built, dev runs pending:** `polish_surrogate`, a per-azimuth-bin quadratic in (e, n, z)
fitted to 15 renders (bench method `ctrl1-sur`: frozen search, winner polished on all 256 skyline points
and kept only if its exact joint cost is lower); and `ctrl1-map20`, a 20 m horizontal map error in the
point's σ. Neither changes the frozen `ctrl1`.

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
