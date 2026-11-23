# Annealed continuous pose search (`anneal`)

Workspace `anneal`, 2026-11-22. Code: `terrain-core/crates/monoplot/src/anneal.rs`. Bench
methods: `anneal` and its variants in `bench_pose.rs`. Raw outputs:
`/tank/data/scratch/bench-pose/anneal/{final,heldout,dev2}/`.

## Idea

Replace the three discrete searches of `location` (a 61-point hex grid of positions × 4
starting heights × the yaw/pitch grid) with a few continuous Levenberg–Marquardt solves
over all six pose DOF. Each solve anneals a blur scale σ on the skyline from wide to none
(graduated non-convexity), so its basin is wide at first. This follows
[future-explorations.md](../future-explorations.md) §4.

## What was built

- **`HeightPanorama`: height without the ladder.** Render one panorama *above* the
  highest height of interest (4 km AGL at the start sites). Lowering the eye raises a near
  sample's elevation angle more than a far one's, so a sample hidden from the top stays
  hidden from below. The skyline from any lower height z is therefore the upper envelope of
  one line per stored sample, tan el(z) = tᵢ + (z_top − z)·wᵢ, with wᵢ = 1/((R+hᵢ) sin θᵢ).
  This is exact for the renderer's spherical model. Each azimuth bin stores that envelope
  as a convex hull, and a lookup is a binary search. One render then serves every height
  at that site, and dz comes from the envelope theorem (the active line). Horizontal moves
  use first-order parallax on the active line (as in `skyline_el_from`), and a candidate
  is re-rendered where it settles. Tests: the hull matches brute force; the skyline at
  1.6–2000 m from a 3000 m render matches a direct render within 0.03°; the parallax at a
  72 m offset matches a re-render within 0.01° (median).
- **Residual: image-plane normal distance, blurred.** For each observed point the vertical
  misfit is divided by √(1 + s²), where s is the slope of the rendered skyline in the
  image. Both skylines are blurred by the same Gaussian along the image columns. In
  practice the per-point vertical misfit is blurred, and so is the rendered row (for s).
  This is the same as blurring both curves on the observed support, with no edge effects.
  The observed rows are median-filtered (5 columns) on the blurred levels so that isolated
  outlier columns do not smear into their neighbours. Each blurred residual is scaled by
  1/√k_eff, where k_eff is the number of points per kernel, so correlated residuals do not
  count k_eff times. The robust kernel is a Cauchy whose scale is max(3 px, σ·f), so it
  narrows with σ.
- **Schedule:** σ = 4°, 2°, 1°, 0.5°, 0.25°, 0. The LM uses a forward-difference Jacobian
  (an option added to `lm.rs`, off by default), 20 iterations per level.
- **Parameters:** yaw, pitch, roll, east, north, and log AGL (agl = 1 m + eˡ, so the camera
  can never go underground). The ground under the moving position comes from the DEM.
- **Couplings taken out by reparameterising,** with the directions frozen per level using
  w̄ = mean 1/d of the active skyline under the points:
  - pitch = pitch_c − (z − z_ref)·w̄;
  - yaw = yaw_c − (e cos a₀ − n sin a₀)·w̄.

  LM then walks along the valleys in which the distant skyline stays put.
- **Starts:** K sites in a sunflower pattern within the radius (prior first), each with one
  render at 6× coarser resolution (as in the location grid). Each site gets 5 yaw starts
  over ±35° × 3 heights (3, 60 and 1000 m). All 15 starts run the σ = 4° level, the best 4
  distinct ones run the rest. The positions stay within a trust radius of the site
  spacing, and a stiff wall stops them at the search radius.
- **Polish:** the 3 best distinct candidates are re-rendered where they settled (top just
  above their height, 3× coarse) and re-annealed from σ = 1°, up to 3 rounds. The winner
  is then polished again at full resolution. The score is the mean capped vertical misfit,
  as in `altitude::score`.
- **`--diag`** (bench flag): for each case, the misfit of the estimate and of the *true*
  camera, each against its own full-resolution render. It uses the vertical, normal and 2D
  chamfer residuals, and the normal residual blurred at 2°, 1° and 0.5°. It writes
  `<suite>-<method>-diag.csv`. These calls are not timed.

## Results (n 40, split all: the same cases as the baselines)

| suite | method | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | success | time s (med) | renders |
|---|---|---|---|---|---|---|---|
| synth-air | solve | 172 / 1001 | 305 / 2089 | 18.9 / 58.4 | 2% | 1.6 | 1 |
| synth-air | ladder | 203 / 992 | 43.4 / 964 | 1.04 / 23.4 | 12% | 7.9 | 23 |
| synth-air | location | 168 / 1351 | 20.6 / 242 | 0.29 / 14.5 | 28% | 30.5 | 255 |
| synth-air | **anneal** | **19.5 / 474** | **4.91 / 165** | **0.10 / 2.82** | **52%** | 17.7* | **16** |
| gp-ground | solve | 202 / 968 | 29.6 / 156 | 1.01 / 39.5 | 12% | 1.6 | 1 |
| gp-ground | ladder | 110 / 978 | 18.5 / 341 | 0.50 / 15.1 | 8% | 7.3 | 23 |
| gp-ground | location | 53.8 / 185 | 14.7 / 47.5 | 0.20 / 1.11 | 8% | 28.6 | 254 |
| gp-ground | **anneal** | 47.6 / 168 | 12.6 / 55.1 | 0.13 / 0.47 | 5% | 6.6 | 14 |

\* The default `anneal` synth-air run shared the machine with a debug `cargo test` build.
In the same configuration, the dev runs took 7.5–12 s, the held-out run 7.6 s, and the
heavier 13-site run 10.2 s. A fair figure is about 8 s/case, a quarter of `location`'s.
About 55–75% of the time goes to rendering: high-reach renders from 4 km cost about 0.3–0.6 s
each. The rest is LM.

synth-air by offset (anneal / location): 0 m 60% / 10%, 100 m 40% / 10%,
300 m 40% / 30%, 1000 m 70% / 60%. By true AGL: < 30 m 82%, 30–300 m 62%, ≥ 300 m 33%
(location: 27 / 25 / 29%).

Held-out split (n 40, no baseline run there): synth-air 48% success (horiz med 34 m,
7.6 s, 16 renders); gp-ground 8% (horiz med 48 m, 6.6 s, 14 renders). The synth-air gain
holds out of sample.

### Success vs number of starts (n 40, split all)

Each site is one render and 15 LM starts (5 yaw × 3 heights), so total starts = 15 × sites.

| sites | LM starts | synth-air success | horiz med m | renders | time s | gp-ground success | gp horiz med m |
|---|---|---|---|---|---|---|---|
| 1 | 15 | 38% | 141 | 10 | 5.5 | 2% | 77 |
| 3 | 45 | 35% | 99 | 12 | 6.3 | 8% | 50 |
| 7 (default) | 105 | 52% | 19.5 | 16 | ~8 | 5% | 48 |
| 13 | 195 | 52% | 24.9 | 21 | 10.2 | 8% | 42 |
| 19 | 285 | 58% | 21.3 | 28 | 12.7 | – | – |
| 7, 3 yaw starts | 63 | 40% | 53 | 16 | 6.8 | – | – |
| location (61 × 4 heights) | 244 | 28% | 168 | 255 | 30.5 | 8% | 54 |

- **Starts needed.** One site (10 renders) already beats `location` on synth-air (38% vs
  28%), and 7 sites (16 renders, 16× fewer) almost double it.
- **Diminishing returns.** Going from 7 to 19 sites adds about 6 points, within the noise
  of n 40. Yaw starts matter: 3 instead of 5 costs 12 points, so the σ = 4° basin is
  narrower than ±12° in yaw.
- **gp-ground.** Annealing matches `location` from 3 sites on (2–3 of 40 cases), which is
  within noise. The horizontal median improves a little (42–50 m vs 54 m).

### Ablations (synth-air, 7 sites)

| variant | success | horiz med m | \|yaw\| p90 ° |
|---|---|---|---|
| anneal (normal residual, blurred) | 52% | 19.5 | 2.8 |
| vertical residual, blurred | 40% | 39.0 | 9.1 |
| normal residual, no blur (robust scale still anneals) | 25% | 147 | 17.4 |

Blurring is the main ingredient: without it the method is no better than `location`. The
normal residual adds about 12 points over the vertical one.

## Identifiability: wrong winner vs truth (`--diag`)

synth-air, anneal, 19 failures out of 40:

- **Information limit (12 of 19).** The wrong winner fits at least as well as the truth
  (within 2%) under the vertical, normal and 2D chamfer residuals. These winners are
  15–570 m off horizontally (median about 140 m), 11 of 12 from ≥ 290 m AGL, with yaw within
  0.8° and scores about 2.1–3.6 px, the noise floor.
- **Blurred residuals do not separate them either.** The normal residual blurred at 2°,
  1° and 0.5° (the skyline *shape* at several scales) rates the winner > 10% worse than
  the truth in only 2 of these 12 cases. It rates the truth > 10% worse than a correct
  winner in 2–3 of the 21 successes, so the multi-scale score is noisier, not more
  discriminating. None of the residuals tried separates them: from altitude the skyline
  carries too little information about horizontal position.
- **Search failures (7 of 19).** The winner scores worse than the truth (3.1–11.6 vs
  2.7–3.8 px). Four are height mistakes: low cameras (3–87 m AGL) put 470–800 m up, with
  a yaw error of 3–14°. One is a 39° yaw error from 2.1 km. These are what more starts,
  or a better height start, could fix.
- **`location` for comparison.** Its winner's score (from its CSV, 96 points) vs the GT
  score from the anneal diag: only 9 of its 29 failures score ≤ the truth, and its mean
  failure scores 1.33× the truth. So most of `location`'s synth-air failures are search
  failures, which annealing fixes. Part of the brief's "many places fit about as well"
  claim holds: about 12 of 40 cases are true information limits for any skyline-only
  residual.

gp-ground: in 36 of 38 failures the *truth* scores worse than the estimate (est/GT about
0.55, e.g. 0.6 vs 1.1 px). Under our DEM the GT pose is not the skyline optimum (the DEM
or GT mismatch, and the 1.6 m height), so gp-ground accuracy is limited by the model, not
by the search. The +10–13 m median height bias is shared with every baseline.

## What didn't work / caveats

- First-order parallax is poor for ground cameras with near terrain. There the trust
  radius (the site spacing) and the re-render polish carry the search, and more sites
  barely help.
- The coarse levels sometimes trade height for yaw in low cameras, which is the main
  remaining search failure. The 1000 m height start helps high cameras and hurts low ones
  in the ranking after σ = 4°.
- LM still uses finite differences (forward, 7 residual evaluations per Jacobian). An
  analytic Jacobian would save part of the 25–45% of time spent outside rendering. It
  is not the bottleneck: the renders from 4 km (reach about 345 km) are.

## Next steps

1. **Cheaper site renders.** Choose the top height per site from a quick ladder-free
   guess, or cap the reach. Share one high render across nearby sites using the hull plus
   parallax.
2. **Fix the height/yaw search failures.** Keep the best start per height band through
   σ = 2°, not the best 4 overall. Or add a 300 m height start.
3. **Accept the information limit and report it.** Return the set of near-equal-score
   positions, or a position covariance from the final Jacobian, instead of one point. The
   12 of 40 cases above have no unique answer from the skyline alone.
4. **Analytic Jacobian** via the hull's active line (dz), the blurred slope (yaw) and
   parallax (e, n).
