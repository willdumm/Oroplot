# Experiment `ctrl1`: what one control point adds to a skyline

**Status: dev results only (n 40 per suite); the held-out, placement, shift and dense-search
runs are queued. Raw outputs: `/tank/data/scratch/round2/ctrl1/` (`HANDOFF.md`, `PREDICTIONS.md`).**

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
  failures are the 30 m criterion against a flat valley, not a wrong place and not the search.**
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
