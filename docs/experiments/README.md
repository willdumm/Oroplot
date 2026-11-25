# Pose-search experiments (November 2026)

Experiments on fitting camera location and height together with orientation, faster and
more accurately than the height ladder (`monoplot/src/altitude.rs`) and the hex-grid
location search (`monoplot/src/location.rs`). Each method was added next to the existing
code as a `bench-pose` method; nothing existing was replaced. Details are in each write-up.

| write-up | method(s) | jj change | idea |
|---|---|---|---|
| [../bench-pose.md](../bench-pose.md) | `solve`, `ladder`, `location` | `lzsplumr` | the benchmark harness and baselines |
| [anneal.md](anneal.md) | `anneal` | `wqwpmnyk` | coarse-to-fine solve: blurred skylines, normal residual, log AGL |
| [mipmap.md](mipmap.md) | `dense` | `kyrkslzt` | max-height pyramid skyline renderer, dense grid search |
| [vote.md](vote.md) | `vote` | `zouvsvwy` | skyline fingerprint hashing and voting |
| [profile.md](profile.md) | `profile`, `profile1` | `mnvntpqn` | stored terrain profiles, analytic-Jacobian continuous solve |
| [combo.md](combo.md) | `combo` | `nutupqpp` | anneal + fast polish renders + ranked place sets |
| [ctrl.md](ctrl.md) | `ctrl`, `ctrl-ground`, `ctrl-combo`, `solve-auto` | `llymxqpw`, `tylrnlql` | control-point solve whose free parameters and priors follow the information |
| [ctrl1.md](ctrl1.md) | `ctrl1`, `ctrl1-k0`, `ctrl1-rank`, `ctrl1-ground`, `ctrl1-ground-k0`, `ctrl1-map20`, `ctrl1-sur` | `urpktsnw`, `xutouqmu` to `ywrvolsq` | one control point in the search itself; joint-cost and polish audits |
| [autocp.md](autocp.md) | `combo-autocp`, `combo-autocp-oracle`, `combo-refine`, `autocp-probe` | `mvmrrrsk` | automatic control points: rendered ridge contours matched to photo edges ([literature](autocp-literature.md)) |
| [autocp2.md](autocp2.md) | `lake-probe`, `autocp-probe --photo-only` | `oxzsxluy` | occlusion-edge detectors fine-tuned on GeoPose3K (PiDiNet, TEED, MatchED) and lake shorelines as control points |
| [autocp3.md](autocp3.md) | `lake-search`, `autocp-probe` | `loyyrrtk` to `pknyxusq` | lake region overlap; longer edge-detector training |
| [peak-triangulation.md](peak-triangulation.md) | `peaks-probe`, `peaks-apex` (oracle inputs, no method) | `utsyqyxt`, `wszyptrm` | DEM summits: resection, then skyline apexes as control points |

`profile` lives only in the `terrapic-profile` workspace (not merged here). Raw outputs are in
`/tank/data/scratch/bench-pose/<name>/`.

## Benchmark

`monoplot-cli bench-pose` ([../bench-pose.md](../bench-pose.md)). Two suites:

- `synth-air`: skylines rendered by our own renderer from random poses over the Alps DEM,
  2 m to 3 km above ground, with 1.5 px noise and 10% outlier columns.
- `gp-ground`: GeoPose3K depth-map skylines (samples with `terrain_px < 5`).

The prior is offset 0, 100, 300 or 1000 m horizontally, and the height is unknown. Success
means horizontal error < 30 m, height error < max(5 m, 10% AGL) and yaw error < 1°.
`--ctrl 1` adds one control point; `BENCH_DIAG=1` scores the true pose so that information
limits can be told apart from search failures.

## Headline: held-out synth-air, n 80, one process

| method | success (95% Wilson) | horiz med / p90 m | CPU s/case |
|---|---|---|---|
| location | 22% (15–33) | 71 / 1466 | 27.2 |
| dense | 26% (18–37) | 48 / 1138 | 19.5 |
| anneal | 39% (29–50) | 43 / 685 | 7.3 |
| combo | 39% (29–50) | 44 / 605 | 6.0 |

On gp-ground (n 80) every method gets 4–5%.

## Findings

1. **Coarse-to-fine blurring is what helps.** anneal's blur schedule (σ 4° → 0) is the key
   ingredient. Without it, anneal does no better than `location` (25% vs 28% at n 40).
   The normal-distance residual adds more (40% → 52% at n 40). Earlier n 40 numbers (52%)
   overstated the gain; held-out n 80 gives 39%.
2. **One render can give every eye height.** anneal, vote and profile each found a way to
   replace the 17-rung ladder with it:
   - anneal: a 4 km render with a per-azimuth upper envelope of lines;
   - vote: a multi-height march;
   - profile: stored profiles plus near-field DEM mosaics.

   All match a direct render within 0.05°.
3. **The fast renderer is exact and 7.7× faster at full resolution (about 10× from
   altitude), but end to end it is only a modest gain.** anneal's coarse site renders
   already take about 0.1 s. In combo it speeds up polishing 5–6× and the whole search
   18–27%. Its profile of the old renderer: about 35% of the time is Mercator track
   geometry and about 45% bilinear sampling; tile decoding is not the bottleneck.
4. **More coverage does not buy accuracy.** More sites (13, 19), more polished candidates,
   and keeping the best start per height band each moved success by 0 to +3 cases at
   1.5–2.3× the time.
5. **Many failures are information limits, not search failures.** On held-out synth-air,
   28 of combo's 49 failures fit the skyline at least as well as the true pose (11 of
   them within 50 m). On gp-ground the true pose usually fits our DEM *worse* than the
   answer found. Even from the true position, skyline-only solves drift 15 m on the
   ground, and a noise-free skyline fit to 0.08 px 118 m from the truth.
6. **The remaining search failures are mostly low cameras.** 12 of the 21 are cameras under
   70 m AGL placed 0.2–1.9 km away with clearly worse scores (4–9 px vs about 3 px at the
   truth). Nothing tried fixed them.
7. **Ranked place sets flag ambiguity but do not contain the truth.** In 21 of 80 sets with
   more than one place, the top place was wrong every time, and the truth was in the set
   once. The places are samples 40–400 m apart along a valley of near-equal fits. The
   likelihood weights are over-confident: weight 0.9–1.0 was right half the time. Still,
   "more than one place" is a free and reliable trigger for asking the user for help.
8. **One control point helps the grid search, not combo.** It lifts `location` from 22% to
   32%. Re-ranking combo's set with it changes nothing (the truth is not in the set). Adding
   it to combo's solve gives 35%: it fixes gross errors but drags near-misses off by tens
   of metres. As a check it works: all correct answers reproject it within 5.6 px, and 13
   of 48 wrong answers are above 6 px. A mid-distance ridge point cannot see the
   40–400 m valley errors.
9. **Fingerprint voting is a decent proposal generator but a poor ranker.** Full-circle yaw
   voting at the true position gets yaw within 2° about as often as a dense search (90%
   ground, 68% air). Votes alone give 45% top-5 recall of the true cell; rescoring by misfit
   gives 68%. The index costs about 12 s per photo, too slow for combo to use.
10. **Profile's continuous analytic-Jacobian solve wins for low cameras and loses for high
   ones.** In synth-air cases with true AGL < 30 m it gets 64% vs 27% for `location`
   (n 11, suggestive). It falls to 5% at ≥ 300 m. Each evaluation costs about 10 ms and each
   store 25 MB.

## Round 2: control points and automatic features

Differences are paired, with 95% intervals. Held-out was opened once per arm; dev and held-out
are never pooled. Oracle inputs are named.

1. **One exact point helps ground photos; from the air it is not shown** (ctrl1, against the
   same search without the point). Held-out: gp-ground horizontal + yaw 52% vs 30%, +22 [+10, +35]
   (n 60); synth-air 53% vs 42%, +10 [−3, +24] (n 59). The points are exact map points with 2 px
   click noise. This replaces finding 8 for a search that uses the point from the start.
2. **A point 30 m off on the map is worse than no point** (dev: 22% vs 45% and 15% vs 40%). A 20 m
   map-error term brings it back to about neutral but costs 8–10 points on exact points.
3. **The surrogate polish is better from the true pose, not end to end** (dev). From the truth
   (oracle start) synth-air passes 34 vs 23 of 40; end to end it is +12 [0, +25] in the air and
   −2 [−10, +5] on the ground. The larger number of skyline points explains little of it;
   smoothing, weights and rounds are confounded. On the ground it passes 40/40 on skylines from
   our DEM and 29/40 on observed ones: DEM mismatch is the main remaining error there.
4. **Skyline summits as control points: no gain shown** (peaks2, held-out n 80, oracle summit list
   and bump locations). Success changes +0.037 [−0.013, +0.100] on synth-air and
   −0.013 [−0.050, +0.025] on gp-ground. Exact pixels gain +0.26 and +0.06; apex pixel noise is
   the largest identified part of the gap. Automatic matching was not built.
5. **An oracle lake region adds nothing over the skyline at the true pose** with a fixed level
   (+0.004 [−0.021, +0.029]); a free level is a hint (+0.029 [+0.004, +0.058], one of six
   intervals). Better masks or a better DEM are untested.
6. **Edge fine-tuning: no confirmed gain.** TEED gains over its own pretrained weights on dev
   (+9.6 [5.7, 13.8]) but not on held-out (+3.9 [−5.5, +13.1]); mini PiDiNet −0.4 [−7.7, +7.0]
   and MatchED −9.6 [−17.6, −3.1] on dev. Labels are misaligned (median 3.2 px) and only 14
   validation photos pass the gate. Better labels, more photos and longer training are untested.

## Recommended next steps

- Make an anneal-style coarse-to-fine solve (as in combo) the default location and height
  search.
- Report ambiguity as a region (the valley of near-equal fits with a covariance), not as
  sample points.
- When the result is ambiguous, ask for a landmark that discriminates along that valley:
  near points, not mid-distance ridges.
- Use control points to constrain the problem properly. With a few points the pose should
  be determined without a good GPS fix (see the control-point solver work that follows).
- Detect control points automatically from DEM features recognisable in the photo.
