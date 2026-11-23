# Experiment `mipmap`: a fast skyline-only renderer and a dense location+height search

Workspace `terrapic-mipmap`, 2026-11-22. Outputs: `/tank/data/scratch/bench-pose/mipmap/`.

## Idea

Every pose search here (height ladder, location grid) is dominated by panorama renders.
`Panorama::render` keeps every visible step along each azimuth, so it has to take every
sample of the march (about 2,000 per bin). A pose search only needs the skyline: the
largest elevation angle per azimuth. With a max-height pyramid over the DEM tiles, most
of the march can be proven unable to beat the best angle found so far and skipped. If
renders get cheap enough, the search can try many more positions and heights.

## What was built

1. **Max-height pyramids** (`terrain/src/maxmip.rs`). `MaxPyramid` holds block maxima
   at levels 1..log2(512) for each tile, built on first use and kept in an LRU next to
   the tile cache. `MaxSampler::rect_max(z, i0..i1, j0..j1)` bounds any pixel rectangle
   at zoom z from at most 2×2 cells. It returns +∞ if a tile is absent, because the
   sampler then falls back to a coarser zoom, which the pyramid does not bound.
2. **Skyline-only renderer** (`monoplot/src/skyline_fast.rs`, `render_skyline`,
   `render_skylines`). It takes exactly the samples of `Panorama::render` (same distance
   sequence, zooms and bilinear sampling), so its skyline matches bit for bit up to ties.
   The march is split per zoom and halved recursively:
   - A stretch is bounded by the pyramid maximum over its chord's bounding box. The box
     is widened for the bilinear footprint, plus a bow term for track curvature that is
     about 0.001 px for short stretches.
   - The ray at the current best angle has its lowest point over a stretch at an end or
     at its vertex (it is convex in distance). If the bound is below that point, the
     stretch is skipped. A parent's bound is tried first, which costs no Mercator
     evaluation.
   - Stretches of at most 4 samples are sampled outright.
   - Each bin first samples ±2 samples around the previous bin's skyline distance, so a
     high threshold is in place before the march starts.
   - `render_skylines` marches several viewpoint heights above one point together. The
     terrain samples are shared; each height keeps its own threshold and reach, and a
     stretch is skipped only if no height can use it.
   - Output is a normal `Panorama` (`Panorama::from_skyline`): one step per bin, so
     `skyline_el`, `skyline_el_from`, the solve and the scores work unchanged.
     `max_el_before` and `is_occluded` see only the skyline point.
3. **`bench-skyline`** CLI command (`monoplot-cli/src/bench_skyline.rs`). It renders
   positions near GeoPose3K GT points at several heights with both renderers. It reports
   times, sample counts, the max and median skyline difference in arcminutes, and an
   optional time breakdown of the full renderer.
4. **Dense search** (`monoplot/src/dense.rs`, `search_dense`; bench method `dense`).
   - Pass 1: a hex grid with 250 m spacing over the 1,500 m disc (about 130 positions).
     One multi-height march per position covers 9 heights (1.6 m to 3.5 km); each
     (position, height) is scored by a yaw/pitch grid fit.
   - The 40 best distinct grid fits are screened again with an LM solve, with the
     position free (σ = spacing) against that panorama.
   - Pass 2: for the 6 best of those, the settled point and 6 neighbours at spacing/3,
     each at 3 heights (×1/1.6, ×1, ×1.6), with LM solves.
   - The 4 best are polished as in `search_location`, with the fast renderer: re-render
     where each settled at coarse 3, then the winner at full resolution.
   - `altitude::fit_site` was split into `site_view` + `fit_on` + `fit_site_with(render)`.
     This is behaviour-preserving for the existing searches.
   - The bench `Method` trait gained an optional `diagnose` hook (printed with
     `BENCH_DIAG=1`). For `dense` it reports the screening score and the final solve score
     at the true pose, which tells search failures from information limits.

## Renderer results

Profile of the full renderer (15 renders, 360°, 3600 bins, 1 thread, warm cache; the
machine was shared, load average about 8 on 4 cores, so absolute times are inflated):

- Track geometry (the Mercator position of each sample): 35% of the time.
- Bilinear sampling, including tile-slot lookup: 45%.
- Elevation angle and max: 7%.
- The rest of the loop: 13%.
- Tile decoding: the first render at a new place is about 2 s slower than a warm one, and
  is otherwise not the bottleneck.

Full resolution (3600 bins, rel_step 0.003), 3 positions × 5 heights, versus
`Panorama::render`. This was measured before the chord-bow margin replaced a fixed 2 px
margin, so it slightly understates the final renderer, which is tighter near the camera
(`skyline-full.log`; the screening-resolution run is `skyline-coarse5.log`).

| AGL m | full s | fast s | speedup (med) | samples full → fast (+bounds) | max / med ΔEl |
|---|---|---|---|---|---|
| 1.6 | 5.44 | 1.71 | 3.5x | 5.7 M → 0.69 M (+0.49 M) | 0 / 0 |
| 30 | 4.01 | 0.79 | 4.6x | 5.9 M → 0.69 M (+0.51 M) | 0 / 0 |
| 300 | 6.40 | 0.63 | 10.2x | 7.0 M → 0.33 M (+0.31 M) | 0 / 0 |
| 1500 | 8.31 | 1.08 | 8.3x | 8.3 M → 0.40 M (+0.30 M) | 0 / 0 |
| 3000 | 9.81 | 0.82 | 10.0x | 8.6 M → 0.48 M (+0.29 M) | 0 / 0 |
| all | 5.66 | 0.82 | 7.7x | | 0 / 0 (0 of 54,000 bins differ) |

At the screening resolution (720 bins, rel_step ×5), 12 heights at one point:

- Single fast renders are 3.3x faster than full ones.
- One multi-height march takes 0.25–0.34 s, against 0.94–1.14 s for 12 single fast
  renders and 2.5–3.3 s for 12 full renders: 10x faster than full.
- All skylines are identical (ΔEl 0).

Ground-level views gain least: the terrain next to the camera fills the near field,
and its pyramid bounds are loose at the 2 m near steps.

## Search results

Both methods ran in one process per suite with `--threads 1 --inner-threads 1`, on the
same machine load (shared with three other agents; load average 8–9 on 4 cores, so all
times are about 1.4x the baseline tables in `docs/bench-pose.md`). Default
`DenseOptions`. Outputs are in `heldout/` and `try4/`.

### Heldout, n 20 per suite

| suite | method | horiz m med / p90 | \|Δh\| m med / p90 | \|yaw\| ° med / p90 | success | time s/case med / p90 |
|---|---|---|---|---|---|---|
| synth-air | location | 70.5 / 659 | 14.0 / 144 | 0.21 / 1.79 | 30% | 41.2 / 47.8 |
| synth-air | **dense** | 35.1 / 350 | 7.65 / 110 | 0.17 / 0.47 | **40%** | **27.5** / 36.4 |
| gp-ground | location | 38.3 / 149 | 11.6 / 49.1 | 0.15 / 0.59 | 15% | 27.6 / 31.8 |
| gp-ground | **dense** | 37.2 / 122 | 11.9 / 46.2 | 0.13 / 0.33 | 15% | **20.4** / 22.7 |

synth-air by offset (success, dense vs location):

| offset | 0 m | 100 m | 300 m | 1000 m |
|---|---|---|---|---|
| dense | 40% | 0% | 60% | 60% |
| location | 20% | 20% | 40% | 40% |

On synth-air, dense halves the median horizontal error, cuts p90 |yaw| from 1.8° to
0.5°, and is 1.5x faster. On gp-ground the accuracy is the same as location (and its
p90s are a little better), and it is 1.35x faster. With n 20, 40% vs 30% is 2 cases, so
treat the success difference as suggestive, not significant.

Dev split, n 8, synth-air: both methods 25% success. Dense took 26 s per case, location
61 s, but location's timing was inflated by a test build running at the same time.

### Information limits vs search failures

`BENCH_DIAG=1` prints, for every case, the final score and the score of the same final
solve started at the true pose. A failed case whose estimate scores no worse than the
truth (within 0.05 px) is an information limit: the skyline does not pick out the truth.

- **synth-air heldout:** 12 failures, of which 7 are information limits. One example is
  872 m off at 4.07 px, against 4.06 px at the truth. The other 5 are search failures:
  5.27 vs 3.59 px, 2.31 vs 2.13, 3.29 vs 3.21, 3.13 vs 3.04 and 2.80 vs 2.72.
- **gp-ground heldout:** 17 failures, of which 15 are information limits. In most of those
  the estimate scores *better* than the truth: errors of 20–160 m at 0.8–2.3 px are
  as good as the truth. The success rate on ground cases is capped by the skyline, not
  by the search.

So the speedup bought a search that rarely misses the best basin. Most of the remaining
failures need more information (control points, a prior, ridges as well as the
skyline), not more search.

## What didn't work

- **Yaw/pitch grid fit as the only screening score.** At the truth it often scored 5–6
  px where the LM solve scored 3.2 px: roll is fixed, and pitch is modelled as a shift
  in elevation. The search then picked wrong basins (try2: 12% success).
- **LM-screening every (position, height)** (try3): accurate but slow, about 1,500 LM
  solves at about 60 ms each, or 120 s per case. Ranking by grid fit and running LM on
  the 40 best distinct grid fits kept the accuracy at a fifth of the cost.
- **Coarse screening panoramas** (0.5° bins, step ×5) cost 0.1–0.3 px on aerial cases.
  They cost up to 1 px on ground cases, where near terrain needs finer steps; the
  diagnostic prints the truth score at 1/1, 2/2, 2/5 and 5/5. Screening ground cases at
  2/2 would make the scores more faithful.
- Not tried:
  - Far-field reuse across nearby positions, and f32 marching. Sample geometry and
    bilinear lookup dominate, not arithmetic.
  - Rendering only the observed azimuths. The yaw search window (±35°) needs the whole
    sector anyway.

## Where the time goes now

Pass 1 is about 130 multi-height marches (720 bins in a ~150° sector, 9 heights), then
about 40 + 6×7×3 LM solves on screening panoramas, then 4 finalists polished with
coarse-3 fast renders and one full-resolution solve. Per case on one loaded core this is
20–28 s, of which roughly half is LM.

## Next steps

1. Screen ground-level heights at finer resolution (bins/step 2/2). Use the grid-fit
   ranking only to choose which fits get LM.
2. Make the LM screening cheaper: a reduced point count (32), or an analytic Jacobian.
   LM, not rendering, is now the bottleneck.
3. The renderer is general. `search_altitude` and `search_location` could take it
   directly through `fit_site_with` (skyline-only panoramas suffice whenever there are no
   control points), for a 3–10x saving on their renders.
4. For the information limit: return the set of near-equal basins (all fits within, say,
   0.1 px of the best) rather than one winner. Then a later stage, or the user, can
   disambiguate with control points or ridges.
