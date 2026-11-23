# Stored terrain profiles: continuous height and position with analytic Jacobians

Workspace `profile`. Code: `terrain-core/crates/monoplot/src/profile.rs` (the store),
`monoplot/src/pose_profile.rs` (the solve), `lm::minimize_with_jacobian` and `lm::cauchy`;
bench methods `profile1` and `profile`; tests in `profile.rs`, `tests/pose_profile.rs` and
the real-terrain validation `tests/profile_real.rs` (ignored; needs `LOC_DEM`).

## Idea

Each height rung of the ladder and each point of the location grid re-renders a panorama.
Instead, build one **profile store** at a site, from which the skyline can be evaluated for
any eye height and any eye position nearby, together with its derivatives. Then run one
Levenberg–Marquardt solve over yaw, pitch, roll, east, north and **log height above
ground**, from a handful of starts.

## What was built

**Store** (`ProfileStore::build`):

- *Far profiles.* For each azimuth bin of the camera's sector, the DEM heights h(d) along
  the ray from the site, on the renderer's own distance grid and LOD (from
  `near_dist − reach` out to the reach of a 6 km high camera). From the site, the far
  skyline for eye height z is max_d atan((h − z)/d − d/2R′). In z, that is an **upper
  envelope of lines** (slope −1/d). The convex-hull trick finds the samples on that
  envelope over the stored height range exactly. Seen from a moved eye, every sample is a
  fixed 3D point that shifts in azimuth and distance. Neighbouring bins are drawn as line
  segments between their samples at equal distance and splatted into bins around the eye,
  so the far skyline moves continuously with the eye (no per-bin jumps).
- *Compressed profile.* A sample is kept if it is on its own bin's envelope (so the store
  is exact at the site), or if, at one of 24 eye heights, it comes within a radial-parallax
  margin of the lowest envelope in the azimuth window it can shift into from an eye up to
  the reach away. That window minimum is a sparse-table range-minimum query.
- *Near field.* The DEM's own pixels around the site, at each zoom the renderer's LOD uses
  out to `near_dist` (one mosaic per zoom), plus a least-squares quadratic map from the
  site's plane to Web Mercator (error of millimetres within 20 km). From any eye within
  reach, terrain nearer than `near_dist` is marched along the queried azimuth with the
  renderer's steps, zooms and bilinear samples, so it reproduces a re-render. My first
  version resampled the DEM onto an 8 m Cartesian grid instead. Its metre-level smoothing
  put 1.6 m eyes on steep ground below the surface (11 px errors at Gornergrat), which is
  why the mosaics replaced it.
- `near_dist` = 12 × reach (reach = 1.5 × valid radius), so far samples shift by at most
  about 5° and their pruning stays effective.

**Derivatives** (envelope theorem): the skyline is a maximum, so its gradient is the
gradient at the arg-max.
- Near field: ∂/∂(e, n) = ∇h/t, ∂/∂z = −1/t, ∂/∂az = ∇h·∂u/∂az, with ∇h the bilinear
  gradient at the arg-max sample.
- Far field: the arg-max segment's point gradients, plus the slide of the bin centre
  along the segment (∂w/∂eye), which carries the lateral parallax.
- They agree with finite differences except at bin centres at zero offset, where the
  azimuth interpolation has a kink of about 1e-6 rad/m (unit test).

**Solve** (`search_profile`):
- Parameters: [yaw, pitch, roll, e, n, s = ln AGL]. The eye altitude is ground(e, n) + eˢ
  on the store's ground, so a camera keeps its height above ground as it moves.
  AGL ∈ [1 m, 6 km].
- Residuals: the skyline residual of the existing solve (σ 3 px, 96 points), robustified
  with a Cauchy kernel annealed 40 → 12 → 4 px. Prior: orientation as in `PoseSigma`,
  horizontal σ = search radius, no height prior.
- Jacobian: analytic for the terrain part; the 3×3 camera rotation is differenced
  numerically (no terrain involved).
- Starts: 4 heights (1.6, 15, 150, 1500 m AGL) per site, each with the yaw/pitch grid
  search of `orientation_from_skyline` run on the store's skyline. `profile1` uses only the
  prior site; `profile` adds 6 sites on a ring at half the radius.
- Sites are searched on stores 2× coarser in azimuth and step, with a valid radius of
  radius/2 = 750 m. The winner is re-solved at the last kernel scale on a full-resolution
  store centred on it. That store is rebuilt (at most twice) while the solution keeps
  leaving its valid range.
- Each store build counts as one render in the bench's `renders` column.

## Validation against true re-renders (real DEM)

`tests/profile_real.rs`: store at 4 Alpine sites (valid radius 750 m, full resolution,
136° sector). The table compares its skyline with `Panorama::render` at the moved eye, over
the sector's bins. Values are |Δ elevation| in px for a 1024 px / 60° camera (f = 887 px):

| eye offset | median px (range over sites and heights 1.6 m – 2 km) | p90 px | max px |
|---|---|---|---|
| 0 m | 0.000–0.002 | ≤ 0.005 | ≤ 0.6 |
| 50–200 m | 0.001–0.13 | ≤ 0.38 | ≤ 1.6 |
| 400 m | 0.008–0.11 | ≤ 0.33 | ≤ 1.8 |
| 800 m | 0.007–0.09 | ≤ 0.31 | ≤ 1.7 |

- So the approximation holds to well under a pixel (p90) out to the 1125 m reach, at every
  height. The error grows mostly for 2 km eyes, whose skyline is far-field.
- Ground and low eyes are dominated by the near field (71–100% of bins), which is
  exact up to the step grid.
- 1200 m was not tested (beyond reach).
- Raw output: `/tank/data/scratch/bench-pose/profile/validate/v750b.txt`.

Cost per store (full resolution, valid radius 750 m):

| item | value |
|---|---|
| near mosaics | 6.0 M cells (z13–z10), 24 MB |
| far profiles | 1362 bins × 1157 samples; 6.6–10% kept after pruning (2.6–3.6 MB of segments, vs 6.3 MB unpruned) |
| memory | 25–26 MB per store |
| build | 4.6–6.7 s on a loaded machine (one thread, including tile decoding) |
| one evaluation (full sector, 96 queries) | 30–45 ms at full resolution |

In the solve (2× coarse stores, far field drawn only over the bins the queries read), an
evaluation costs about 10 ms. On synth-air a case averages 455 evaluations and 2 store
builds (6.4 s of build).

Before the near mosaics, with a 2.25 km near field, pruning kept 25–31% of samples and an
evaluation cost 60–140 ms. Much of that near-mid terrain shifts by tens of degrees from an
eye 1 km away, so no margin can prune it. Lengthening the near field is what made the far
field cheap.

## Results (n 40, split all, same cases as the baselines)

Both suites, n 40, split all, one thread, run on the same cases as the baselines in
[../bench-pose.md](../bench-pose.md). Heldout-only numbers were not run: with n 40 the
split leaves about 8 cases. Each store build counts as one render. The location rows are
the baseline's. Raw output: `/tank/data/scratch/bench-pose/profile/n40/`.

**Summary (success rate, median wall time per case, renders):**

| suite | solve | ladder | location | **profile1** | **profile** |
|---|---|---|---|---|---|
| synth-air | 2%, 1.6 s, 1 | 12%, 7.9 s, 23 | 28%, 30.5 s, 255 | **20%, 11.5 s, 2** | **22%, 48.3 s, 8** |
| synth-air, true AGL < 30 m (n 11) | 9% | 18% | 27% | **55%** | **64%** |
| synth-air, 30–300 m (n 8) | 0% | 12% | 25% | 12% | 12% |
| synth-air, ≥ 300 m (n 21) | 0% | 10% | 29% | 5% | 5% |
| gp-ground | 12%, 1.6 s, 1 | 8%, 7.3 s, 23 | 8%, 28.6 s, 254 | **10%, 15.3 s, 2** | not run |

#### synth-air × profile1 (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 38.1 / 636 | 8.01 / 585 | 0.25 / 6.89 | 0.04 / 0.29 | 40% | 12.0 / 16.6 | 2.00 |
| 100 m | 10 | 208 / 688 | 279 / 1346 | 21.6 / 35.0 | 1.01 / 1.49 | 10% | 11.0 / 20.8 | 2.00 |
| 300 m | 10 | 196 / 376 | 103 / 815 | 3.77 / 25.0 | 0.16 / 1.57 | 10% | 11.7 / 16.2 | 2.00 |
| 1000 m | 10 | 875 / 1278 | 74.3 / 1217 | 16.0 / 27.2 | 0.74 / 5.25 | 20% | 11.9 / 18.4 | 2.00 |
| all | 40 | 200 / 908 | 60.5 / 1217 | 1.66 / 27.2 | 0.16 / 1.57 | 20% | 11.5 / 18.8 | 2.00 |

#### synth-air × profile (prior + 6 ring sites, n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 38.1 / 521 | 8.01 / 539 | 0.25 / 12.1 | 0.04 / 0.30 | 40% | 46.7 / 60.9 | 8.00 |
| 100 m | 10 | 155 / 705 | 44.3 / 180 | 0.33 / 15.0 | 0.03 / 0.39 | 10% | 47.0 / 57.4 | 8.00 |
| 300 m | 10 | 307 / 770 | 19.6 / 139 | 1.10 / 5.86 | 0.16 / 2.10 | 10% | 55.7 / 56.8 | 8.00 |
| 1000 m | 10 | 97.1 / 620 | 18.7 / 41.4 | 0.44 / 12.4 | 0.07 / 0.55 | 30% | 55.1 / 70.2 | 8.00 |
| all | 40 | 110 / 749 | 18.7 / 539 | 0.35 / 15.0 | 0.06 / 0.82 | 22% | 48.3 / 61.9 | 8.00 |

#### gp-ground × profile1 (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 48.3 / 65.9 | 11.3 / 28.8 | 0.16 / 0.35 | 0.07 / 0.15 | 30% | 16.8 / 20.1 | 2.00 |
| 100 m | 10 | 99.4 / 135 | 8.53 / 11.5 | 0.19 / 0.60 | 0.11 / 0.21 | 0% | 13.7 / 14.7 | 2.00 |
| 300 m | 10 | 138 / 274 | 14.7 / 47.0 | 0.18 / 1.69 | 0.11 / 0.57 | 10% | 15.7 / 17.9 | 2.00 |
| 1000 m | 10 | 901 / 1102 | 112 / 332 | 3.39 / 25.2 | 0.91 / 5.28 | 0% | 16.8 / 21.7 | 2.00 |
| all | 40 | 104 / 901 | 11.5 / 148 | 0.33 / 5.16 | 0.12 / 1.15 | 10% | 15.3 / 20.1 | 2.00 |

**Cost per case:**
- `profile1`: 2 stores (the prior's coarse store plus the final full-resolution one) take
  about 6.4 s, including decoding the tiles. The rest is about 455 evaluations at about
  10 ms.
- `profile`: 8 stores take 14 s, plus about 2850 evaluations.
- Peak memory is one store, about 25 MB.

**Search failure or information limit?** I compared each failed case's own score with the
best of the ladder's and location's winning scores on the same case. Scores agree to about
0.1 px between the store and a panorama, so they are comparable.
- synth-air, profile1: 8 successes. 17 failures scored at or below both baselines (the
  skyline does not identify the pose), 15 scored worse (search failures: the basin was not
  reached).
- synth-air, profile: 9 successes, 21 at or below the baselines, 10 worse. So the ring
  sites remove a third of the search failures.
- gp-ground, profile1: 4 / 22 / 14. At offset 0 on gp-ground, the winners fit the
  noise-free depth skyline to 0.5–1.2 px yet sit 17–104 m from the truth.
- The same happens in the synthetic end-to-end test: a noise-free skyline fits to 0.08 px
  118 m from the truth.

So most of what remains is identifiability, not search.

**Checked surprise.** Below 30 m AGL, `profile` gets 7 of 11 cases and location 3 of 11.
In the cases only `profile` gets, location settled 240–2100 m away with a *worse* score
(7.19 vs 2.92 px, 3.86 vs 2.62 px, 2.75 vs 2.58 px). The continuous solve finds the better
basin that location's 6× coarse grid pass misses. With n 11 this is suggestive, not
established.

**Reading.**
- *Near-ground cameras are the win.* Heights, position and orientation come out of one
  solve with 2 stores instead of 23–255 renders.
- *High cameras are the loss* (5% vs location's 29%). From above 300 m the solve finds
  low-score wrong poses 200–900 m away, or misses the basin. Location's dense position grid
  (61 sites × 4 heights) covers more of the multimodal height/position/yaw landscape than
  7 sites × 4 heights do.
- *Ground photos:* `profile1` is marginally better than the baselines (10% vs 8–12%),
  with yaw as good as location's (median 0.33°). Horizontal error stays tens of metres
  because nothing pins the position.
- Note that with the position prior widened to the search radius, `profile1` at offset 0
  drifts further than the plain solve does (48 vs 15 m median on gp-ground).

## What didn't work / caveats

- Pruning with a slope-based margin (|∂skyline/∂az| × shift) kept almost everything for
  reach ≥ 1 km. Replaced by the window-minimum test.
- A single store covering the whole 1.5 km radius (`valid_radius` = radius) needs a 27 km
  near field and still prunes poorly. It took about 50 s per case in the first smoke run.
- Starting at 1500 m AGL often runs to a wrong high basin with a poor score. It costs
  evaluations but is never chosen.
- The camera's orientation is expressed in the store site's ENU frame, not its own. The
  difference is under 0.2 px at 1.5 km.
- The 360° case (no sector) skips the seam bin pair.
- Timings were taken on a machine shared with three other agents (load 2–8) and are noisy.

## Next steps

1. **Keep the store, change the search.** The store is the solid part: one 25 MB store
   reproduces re-renders to under 0.4 px (p90) for any height and for eyes up to 1.1 km
   away. Use it inside the location search, scoring each grid site at all heights from the
   store instead of rendering 4 panoramas per site. That keeps location's coverage at a
   fraction of its render cost.
2. **Make an evaluation cheap enough for many starts.** It costs about 10 ms now, and
   location's coverage needs about 250 starts. Candidates:
   - per-query gathering instead of drawing all far bins;
   - f32/SIMD for the near march;
   - a max-mipmap over the mosaics to skip near-field steps that cannot rise above the
     current best (most steps for high cameras);
   - caching the near march per azimuth across LM steps whose eye moved less than a step.
3. **Store build is about 3 s of tile decoding plus mosaic copies per site.** Share one
   mosaic set across nearby sites (the mosaics depend only on the region, not the eye) and
   rebuild only the far profiles.
4. **Report a ranked set of poses, not one.** The remaining failures fit as well as the
   truth. Report the top poses with their positions and let control points, a GPS prior or
   a second photo decide. This is the identifiability limit the baseline notes describe.
5. Run the heldout split at larger n before drawing conclusions about low cameras (n 11).
