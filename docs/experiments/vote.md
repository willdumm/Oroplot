# Experiment: skyline-fingerprint voting over (location, height, yaw)

Workspace `vote`, 2026-11-22. Direction: [future-explorations.md](../future-explorations.md)
§3 (Shazam-style fingerprints), used as a proposal generator for the joint
location / height / orientation fit benchmarked by [bench-pose.md](../bench-pose.md).

## Idea

For a camera at a fixed position, yaw shifts the skyline el(az) in azimuth and pitch
(roughly) shifts it in elevation. Differences between landmarks on it (Δaz, Δel) are
therefore invariant to both, and can be hashed. Index the landmark pairs of skylines
rendered on a grid of positions × heights around the prior; let the observed skyline's
pairs vote for (grid cell, height, yaw, pitch); verify the best few proposals with the
existing solve. The hope: far fewer LM solves than the `location` grid (255), and a ranked
set of plausible places instead of one winner.

## What was built

All new code; the existing methods are untouched.

- `monoplot/src/fingerprint.rs`: curves el(az) resampled at 0.25° (observed ones median
  filtered against single-column outliers), landmarks at three Gaussian scales (0.75°, 2°,
  5°): peaks and valleys with a prominence threshold, slope breaks away from them. Pairs
  of the same scale within 20° of azimuth are hashed on (kinds, scale, Δaz in 0.5° bins,
  Δel in 0.3° bins); a query looks up neighbouring bins and weights each match by a
  Gaussian of its mismatch (soft binning, wider in Δel for longer pairs to absorb up to ~2°
  of roll). Matches vote into a per-item (yaw 0.5° × pitch 0.5°) accumulator; peaks with
  non-maximum suppression are the candidates. Focal length is exact in this problem, so no
  scale-free ratios; roll is left to soft binning (no triplets). Occlusion junctions were
  not used (the observed side has no depth). Unit tests: resampling and outlier removal,
  landmarks move with yaw/pitch, voting recovers item and offsets on synthetic curves.
- `monoplot/src/vote.rs`:
  - `render_stack`: one terrain march per azimuth gives the skyline at **every** height at
    once, since from eye height z a sample's `tan el = tan el₀ − (z − z₀)/((R+h) sin(d/R))`;
    each sample updates one running maximum per height. Tested against `Panorama::render`
    at 1.6 m, 50 m and 800 m (< 0.05°). So a grid position costs about one coarse
    panorama, whatever the number of heights (12 here, 1.6 m to 4 km).
  - `VoteIndex`: hex grid (4 rings, 61 cells, 375 m spacing for the 1500 m radius) × 12
    heights = 732 skylines in the prior's view sector (prior yaw ± 38° plus the FOV), 0.5°
    bins, 2% march step.
  - `query`: votes; then **rescoring** of every proposal by the capped skyline misfit at its
    cell and height, searching ±1° of yaw/pitch around the voted offset (and, for the best
    100, roll ±2°). No rendering, no solve. Without enough landmarks to vote, a coarse
    dense yaw × pitch search of all 732 skylines replaces the votes.
  - `refine_local` (coarse-to-fine, no solve): for each of the best 4 distinct proposals,
    stacks at the proposal and its 6 hex neighbours at 150 m, then 60 m, at 5 heights
    around it, rescored; the best wins at each level.
  - `search_vote`: the best 3 refined hypotheses get one coarse solve each (`fit_site`,
    position free with σ = 60 m, height free); the best within 1.5 px are polished by
    re-rendering where they settled; the winner is polished at full resolution. Returns the
    verified places ranked by misfit, and a margin (second distinct proposal's misfit over
    the first's).
- `monoplot-cli`: bench methods `vote` (above), `vote-norefine` (6 distinct proposals solved
  directly, no local refinement: the first version), `vote-k8`; and `vote-probe`, a
  diagnostic subcommand that uses the truth (experiments 1 and 2 below).

## Experiment 1: full-circle yaw voting at the true pose

Skyline rendered over 360° at the true position and height (0.25° bins); the observed
skyline converted to directions with the prior orientation (so with the prior's pitch and
roll errors); success = yaw offset within 2° of the truth. Dense = a 0.25° yaw × pitch
search of the same curve with a capped L1 misfit (what `orientation_from_skyline` does,
but over 360°). `--split dev`, n 40.

| suite | voting top-1 | voting top-5 | dense top-1 | dense top-5 |
|---|---|---|---|---|
| gp-ground | 90% | 90% | 90% | 92% |
| synth-air | 68% | 75% | 75% | 78% |
| synth-air, AGL < 30 m | 67% | 67% | 89% | 89% |
| synth-air, AGL 30–300 m | 82% | 91% | 100% | 100% |
| synth-air, AGL ≥ 300 m | 60% | 70% | 55% | 60% |

Voting over the full circle is about as good as the dense search on ground photos and on
high cameras, and a little worse at low heights on synth-air (few landmarks in a 60° view of
distant, smooth ridges). The failures of both from ≥ 300 m are flat, distant horizons where
the 60° view does not pin the yaw: an information limit of a single skyline, not of the
search. So full-circle voting is a workable replacement for the ±25° grid when there is no
compass.

## Experiment 2: is voting a good location + height proposal generator?

The `vote` index around the prior (61 cells × 12 heights); rank of the first proposal that
is *near* the truth: a cell within one spacing (375 m), height within one rung, yaw within
2°. `synth-air --split dev`, n 40.

| ranking | top-1 | top-3 | top-5 | top-10 | top-20 | top-50 | top-100 |
|---|---|---|---|---|---|---|---|
| votes | 18% | 35% | 45% | 50% | 58% | 68% | 80% |
| votes / √(item's total votes) | 20% | 35% | 40% | 50% | 62% | 70% | 82% |
| votes, then rescored by misfit | 35% | 62% | 68% | 72% | 78% | 80% | 85% |

By band (rescored, top-5): AGL < 30 m 67%, 30–300 m 100%, ≥ 300 m 50%; offsets 0 / 100 /
300 / 1000 m: 70 / 70 / 60 / 70%. The nearest cell itself is in the rescored top-5 in 55%
and the top-100 in 98%.

Votes alone are a weak ranker: busy skylines collect many chance matches, and normalising
by an item's total votes barely helps. What works is to use voting for what it is good at,
proposing yaw/pitch offsets for every grid skyline in ~0.3 s, and to rank by a cheap misfit
at those offsets (no render, no solve). The cases never found are mostly the high flat
horizons of experiment 1, plus two low cameras whose observed skyline had 0–3 landmarks.

## End-to-end results

Final runs: `bench-pose --n 40` with `--split all`, the exact cases of the baseline tables in
[bench-pose.md](../bench-pose.md) (one process at a time, `--threads 1 --inner-threads 1`).
The machine was much busier than for the baselines (load average 8–11 on 4 cores, from
other agents), so wall times are inflated; **CPU time** (process user + system, from the
CSVs) is the fairer comparison, and is given for the baselines too.

### synth-air (n 40, split all)

| method | success | horiz m med / p90 | \|Δh\| m med / p90 | \|yaw\| ° med / p90 | CPU s / case | renders | LM solves |
|---|---|---|---|---|---|---|---|
| solve | 2% | 172 / 1001 | 305 / 2089 | 18.9 / 58.4 | ~1.6 | 1 | 1 |
| ladder | 12% | 203 / 992 | 43.4 / 964 | 1.04 / 23.4 | 8.2 | 23 | ~23 |
| location | 28% | 168 / 1351 | 20.6 / 242 | 0.29 / 14.5 | 30.1 | 255 | ~255 |
| **vote** | **30%** | **90.2 / 700** | 14.7 / 580 | **0.13 / 10.8** | **16.9** | 9 (+117 stacks) | **9** |

By offset (vote success / location success): 0 m 20% / 10%, 100 m 20% / 10%, 300 m 20% /
30%, 1000 m 60% / 60%. By true AGL: < 30 m 27% / 27%, 30–300 m 38% / 25%, ≥ 300 m 29% /
29%.

### gp-ground (n 40, split all)

| method | success | horiz m med / p90 | \|Δh\| m med / p90 | \|yaw\| ° med / p90 | CPU s / case | renders | LM solves |
|---|---|---|---|---|---|---|---|
| solve | 12% | 202 / 968 | 29.6 / 156 | 1.01 / 39.5 | 1.5 | 1 | 1 |
| ladder | 8% | 110 / 978 | 18.5 / 341 | 0.50 / 15.1 | 7.2 | 23 | ~23 |
| location | 8% | 53.8 / 185 | 14.7 / 47.5 | 0.20 / 1.11 | 28.5 | 254 | ~254 |
| **vote** | 5% | **50.9 / 149** | **13.1 / 40.4** | **0.13 / 0.61** | **14.2** | 8 (+117 stacks) | **~9** |

On ground photos `vote` finds the orientation and the neighbourhood (p90 horizontal 149 m,
p90 yaw 0.6°, better than `location`) at half the CPU, but like `location` it almost never
lands within 30 m (2 of 40, `location` 3). At offset 0 its winners score the same as
`location`'s (e.g. 1.169 vs 1.170 px, 0.475 vs 0.476 px) at 11–85 m from the truth: on
these DEM-limited ground skylines the misfit is flat over tens of metres, so this is
mostly the information limit already seen in the baselines (even from the truth, the solve
drifts ~15 m), not a search failure.

Not run: `--split heldout` (the baselines exist only for split all; with the machine at
load 8–11 a heldout location baseline would have taken another hour). The dev split
(n 40) was used for tuning; the split-all numbers above overlap it partly (the stratified
pick shares ids such as air-0280…0299).

### Where the time goes (synth-air, mean wall ms per case under load; CPU ≈ 0.6 × wall)

| stage | wall ms | what |
|---|---|---|
| index build | 12 500 | 61 stacks (one march each → 12 heights), landmarks of 732 skylines; ~85% rendering |
| query | 1 000 | voting ~0.3 s, rescoring all ~1–2k proposals by misfit ~0.5 s (dense fallback ~3 s when < 10 votes) |
| local refinement | 4 100 | 4 proposals × 2 levels × 7 stacks (56 stacks, 5 heights each), rescored |
| solves | 9 500 | ~9 `fit_site` solves: 3 coarse, ≤ 2 polished, the winner at full resolution (~3 s of it) |

The index is independent of the photo except for the view sector (prior yaw ± 38° plus the
FOV; no sector at all without a compass, about 2.5× the cost). In the web app it can be
built as soon as the prior is known, while the user looks at the photo; the photo-dependent
part (query + refinement + solves) is then ~8–9 s CPU here, against ~30 s for `location`.
The number of LM solves drops from ~255 to ~9.

### Is the remaining error search or information?

At offset 0, `ladder` sits at the true horizontal position, so its score is close to the
score at the truth. For the 8 offset-0 cases `vote` gets wrong:

| case | AGL m | vote horiz err m | vote score px | ladder (at truth) score px | reading |
|---|---|---|---|---|---|
| air-0216 | 2111 | 1190 | 2.49 | 2.49 | information limit: equal fit 1.2 km away |
| air-0292 | 2170 | 435 | 2.02 | 2.66 | information limit: the wrong place fits better |
| air-0288 | 1882 | 1226 | 4.10 | 4.24 | information limit |
| air-0284 | 2338 | 97 | 3.18 | 3.15 | ≈ limit (0.03 px) |
| air-0204 | 38 | 29 (fails on Δh) | 2.62 | 2.61 | ≈ limit |
| air-0296 | 6 | 29 | 3.94 | 3.74 | near miss (0.2 px) |
| air-0200 | 3 | 286 | 2.79 | 2.71 | search (0.08 px, but the truth fits better) |
| air-0208 | 29 | 645 | 8.45 | 6.56 | search failure |

So from altitude most failures are information limits: one 60° skyline does not fix the
position of a camera 2 km up to within 1.5 km. The verified list makes this visible: e.g.
air-0281 has its best two places 400 m apart at 2.67 and 4.36 px (clear), but air-0288 has
[563,−1036] m at 4.11 px, [939,322] m at 4.15 px and [−563,323] m at 4.20 px (three places
1–1.6 km apart within 0.1 px: ambiguous).

## What didn't work, or not well enough

- **Votes as the ranking.** Raw vote counts put a near-truth proposal in the top 5 only 45%
  of the time (normalised: 40%). Skylines with many landmarks collect chance matches. The
  useful split is: votes propose offsets for every skyline, the misfit ranks them.
- **Verifying grid proposals directly** (`vote-norefine`, the first version: 6 distinct
  proposals, each solved and polished from its grid cell). On `synth-air --split dev`
  (n 40) it reached 22% success at ~21 solves and ~17 s CPU: the right basin was often
  proposed but the solve does not travel the ~200 m from a 375 m grid cell to the truth.
  Coarse-to-fine refinement by rescoring (no solve) before the solves fixed most of that at
  fewer solves; on the first 20 dev cases 4/20 → 5/20, and the many 20–100 m near misses
  remain.
- **Rendering is still the cost.** A skyline stack costs about one coarse panorama (~0.1 s
  CPU for the sector); the 61-cell index is ~60% of the photo-independent plus dependent
  time. Halving it needs either fewer cells (recall drops: 4 rings already replaced 6) or a
  shared far field.
- Low cameras with smooth or short skylines have 0–3 landmarks; the dense fallback (all
  732 skylines × ±35° × ±10° at 1°) handles them but costs ~3 s.
- Not tried: triplets for roll, occlusion junctions (the observed skyline carries no depth;
  the photo could, via the detector's secondary boundaries), learned descriptors.

## Identifiability and the UI

Voting gives a natural answer to "several places fit equally well": `search_vote` returns
every verified place (position, height, yaw, score) ranked by misfit, and the misfit ratio
of the best two distinct proposals. When the best few places are within ~0.2 px of each
other and hundreds of metres apart (the high-altitude failures above), the honest output
is that list, not one winner: the UI could draw the candidates on the map with their
scores and let the user pick, or ask for one control point, which separates them at once.
The margin as implemented (rescored misfit of the second distinct proposal over the first's,
before any solve) is a weak confidence: on synth-air its median is 1.07 for successes and
1.04 for failures, with heavy overlap. The gap between the verified scores of distinct
places is the better signal to try next.

## Verdict and next steps

**Mixed, leaning promising.** As a proposal generator voting + misfit rescoring is good
(near-truth proposal in the top 5 in 68% of synth-air cases, top 10 72%, from ~1 s of
query on a prebuilt index), and the end-to-end method matches or beats `location` on
synth-air accuracy (30% vs 28% success, median horizontal 90 vs 168 m, p90 yaw 10.8° vs
14.5°) at about half its CPU time and ~9 instead of ~255 solves; on gp-ground it is a
little tighter than `location` (p90 horizontal 149 vs 185 m, p90 yaw 0.6° vs 1.1°) at half
the CPU, with the same near-zero 30 m success. It does not solve the
identifiability problem; it exposes it. Its height p90 is worse than `location`'s (580 vs
242 m) because some high cameras land on a wrong, equally good place.

Next steps, most valuable first:

1. **Build the index while the user looks at the photo** (web worker), and cache it per
   prior; the photo-dependent part is then ~8 s CPU. Also skip the index entirely when the
   offset is likely small: start with the centre cell's stack, query, and grow rings only
   if the best misfit is poor.
2. **Finer final step without solves**: one more refinement level (24 m) and a 2D chamfer
   rescoring, so the solve only polishes; most remaining successes-to-be are 20–100 m near
   misses at the same score.
3. **Show the ranked places** in the UI with their scores; ask for a control point when the
   top two are within ~0.2 px.
4. Share the far field between cells (beyond ~20 km the parallax across a 3 km grid is
   < 1° and could be handled by `skyline_el_from`'s first-order shift), to cut the index
   cost several-fold.
