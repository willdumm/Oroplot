# Future explorations

Ideas for improving skyline detection and the pose solve that we have discussed but not
built. Sections 1-4 have not been tested. The citations were written from memory, so check them
before relying on them.

## 1. Joint fit of image boundary and pose

Today the detector picks one boundary per column (`skyline/src/detect.rs`), and the solver
then treats it as the skyline (`monoplot/src/solve.rs`). When the detector locks onto the
wrong boundary, nothing can undo that choice. That is the ~25% tail in
[geopose3k-eval.md](geopose3k-eval.md).

Write both stages as one energy over pose θ and boundary b(x):

```
E(θ, b) = E_image(b) + λ Σ_x ρ(b(x) − s_θ(x)) + E_ctrl(θ) + E_prior(θ)
```

`E_image` is the detector's per-column cost plus its DP smoothness. s_θ(x) is the terrain
skyline rendered at θ, and ρ is a truncated robust penalty.

- **Score poses directly against the image.** `detect_skyline` already builds
  `unary[x, b]`, the cost of column x's boundary at row b. A pose costs about w lookups:
  `Σ_x ρ(unary[x, s_θ(x)] − min_b unary[x, b])`. This could drive the yaw/pitch search, even
  over 360°. The terrain shape then picks which image boundary is the skyline. The gradient
  is `Σ_x lo(x, s_θ(x)) · ∂s_θ/∂θ`, where lo is the per-pixel log-odds. This is how
  region-based pose tracking works: PWP3D (Prisacariu & Reid, IJCV 2012) and RBOT (Tjaden et
  al., 2018).
- **Alternate between the two.** The b-step is the existing exact DP with an extra
  per-column term λρ(b − s_θ). The θ-step is the existing LM. Make ρ truncated and
  asymmetric: foreground objects push the image boundary above the rendered skyline, and
  cloud or snow push it below. Start with a wide, weak tolerance and tighten it.
- **Control points** enter through the existing term. Two more constraints come free from
  the DP. "The skyline passes through this pixel" becomes a hard per-column constraint, and
  "this pixel is on that ridge or peak" becomes an ordinary residual.
- **Code changes:** expose `unary` and the log-odds from `detect.rs`, and let `solve_path`
  take extra per-column costs. Keep the table in `Session` so that refinement stays under
  100 ms.

## 2. Treat foreground ridges as ridges, not as skyline

The detector sometimes finds a nearer ridge instead of the skyline. Assuming it is the
skyline is harmful, but matching it to the right rendered ridge adds information. A nearer
ridge has more parallax, so it helps pin down position.

- `Panorama::ridges()` stores every silhouette per azimuth bin with its distance, and the
  web `render` op already links them into polylines. At pose θ, each column has ordered
  rendered rows: r₀ is the skyline, and r₁, r₂, … are nearer ridges.
- A residual `min_k ρ(b − r_k)` taken per column on its own creates false minima. Constrain
  it:
  - **Assign by segment:** a DP or HMM across columns over the ridge index k, where a
    switch is allowed only where the rendered curves meet or end.
  - **Prefer the skyline:** give k = 0 a lower label cost.
  - **Use the detector's evidence:** hazy, textured or dark "sky" above the boundary
    favours k ≥ 1.
  - **Weight by expected visibility:** under the Koschmieder haze model, contrast is about
    e^(−β·d_near) − e^(−β·d_far).
  - **Weight by distance:** angular DEM error is about the DEM error divided by distance,
    so ridges within a few hundred metres get only a loose term.
- **Several image curves:** take the next-best boundaries from the detector's
  min-marginals, or re-solve the DP with the best path blocked. Align them per column with
  the rendered silhouettes as an order-preserving match. Either side may go unmatched, but
  the order may not cross. Baboud et al. (CVPR 2011) also match all silhouettes, not only
  the skyline.
- **First check:** on GeoPose3K failures (|Δrow| > 20 px), take ground-truth ridges from
  depth jumps in the depth map. Measure the share of detected rows within 5 px of some
  ground-truth ridge. If it is high, most failures are "right silhouette, wrong label".

## 3. Pose-invariant skyline fingerprints (Shazam-style search)

For a level camera at a fixed position, the skyline el(az) moves with pose by shifts
alone: yaw shifts azimuth exactly, pitch roughly shifts elevation, and focal error scales
both. That is the structure Shazam exploits (Wang, 2003): it hashes pairs of landmarks with
values that don't change under a time shift, then votes on the shift.

- **Landmarks:** prominent angular peaks, saddles and curvature extrema, found at several
  smoothing scales. Occlusion junctions, where a nearer ridge meets the skyline, are very
  distinctive and depend strongly on position.
- **Hashes:** (type₁, type₂, Δaz, Δel) for pairs. These don't change with yaw or pitch.
  Ratios such as Δel/Δaz don't change with focal scale, and triplets also allow for roll
  (geometric hashing, Lamdan & Wolfson 1988). Use soft binning to absorb detector and DEM
  noise.
- **Voting:** each matched hash votes for a yaw and pitch offset, or for a (viewpoint, yaw)
  pair. Wrong segments, such as foreground ridges, clouds or trees, give votes that don't
  agree, so a few correct pairs are enough. The top candidates go to the LM refine, and the
  skyline misfit verifies them. The vote margin between the top two candidates gives a
  confidence score.
- **Uses, easiest first:**
  1. Full-circle yaw from the prior-position panorama, which already exists. This could
     replace the ±25° grid in `orientation_from_skyline`.
  2. No GPS: an index of panoramas rendered on a grid. Baatz et al. (ECCV 2012) and Saurer
     et al. (IJCV 2016) did this with "contour words" over Switzerland. The index is
     GB-scale for the Alps at a 1 km grid. Index only distant landmarks, which stay stable
     across the grid, restrict viewpoints to trails or downloaded regions, and ship one
     fingerprint file per region next to the DEM.
  3. Height voting, in place of the ladder in `altitude.rs`.
- **Learned version:** a small 1D network trained contrastively on skyline windows. The
  renderer can generate unlimited labelled data. LandscapeAR (Brejcha et al., ECCV 2020) is
  the cross-domain relative.
- **Pitfalls:** a 2° roll error tilts Δel by about 0.7° over a 20° pair, so limit how far
  apart a pair can be or use triplets. Flat, forested or cloudy horizons have few
  landmarks, and repeating ridges are ambiguous.
- **First experiment:** full-circle yaw voting on GeoPose3K at the ground-truth position,
  using the detector's output. Measure the top-1 and top-5 rates for yaw within 2°, and
  compare with the ±35° grid. Then try a ±2 km grid at 250 m spacing to test search without
  GPS.

## 4. Continuous optimisation in place of the grid searches

The code currently uses three discrete searches:

- the yaw/pitch grid in `orientation_from_skyline` (±25° × ±5° in 0.25° steps);
- the height ladder in `altitude.rs`, which re-renders a panorama for each rung;
- RANSAC over pairs of control points.

LM (`lm.rs`, with a central-difference Jacobian) refines the result locally.

**The loss is not convex.**

- **Yaw:** the skyline is a bumpy curve in azimuth, and over 360° the loss is periodic, so
  it cannot be convex. Its local minima are spaced roughly as far apart as the skyline's
  dominant features (a few degrees), and a capped or truncated robust loss adds more.
- **Position and height:** the skyline is the maximum of the elevation angle over distance.
  That makes it continuous but only piecewise smooth, with kinks where the occluding ridge
  changes. Bilinear DEM interpolation adds kinks of its own.
- **Ill-conditioning:**
  - Pitch and height both shift a distant skyline uniformly, and can only be told apart
    through nearer terrain.
  - East–west position and yaw are coupled in the same way.
  - Focal scale is coupled to the spread of distances.

  These give long, narrow valleys, which are slow for a local solver but are not separate
  minima.

**The structure is still favourable:**

- **At a fixed position, rotation is a 3-DOF registration** of bearing vectors to a curve
  on the sphere, and that has certifiably global solvers. Branch-and-bound over rotation
  space (Hartley & Kahl, IJCV 2009; Go-ICP, Yang et al., TPAMI 2016) works here because
  rotating by at most δ moves every bearing by at most δ. A cell's lower bound is then
  Σ ρ(max(0, dᵢ − δ)), with dᵢ read from a spherical distance transform of the rendered
  skyline. Alternatively, fingerprint voting (section 3) proposes a few starting rotations.
- **Coarse-to-fine smoothing** widens the basin. Blur both skylines in angle at a scale σ,
  solve, then shrink σ (graduated non-convexity, Blake & Zisserman 1987), and also start
  the robust kernel wide and narrow it. The basin then grows roughly with σ, and a few
  starts can replace the 8,241-point grid.
- **Analytic gradients are available.**
  - By the envelope theorem, the derivative of the skyline (a maximum) is the derivative at
    the point that attains the maximum.
  - With respect to yaw, that is the skyline's slope in azimuth.
  - With respect to position, it is the parallax formula `skyline_el_from` already uses.
  - Both are exact apart from the occlusion switches, so they could replace finite
    differences.
- **A better residual:** a 2D chamfer or normal-direction residual is better conditioned
  than the vertical one on steep skyline segments.
- **Continuous height without the ladder:** march each azimuth once and store the full
  terrain profile h(d), not only the visible steps. The skyline from any eye height z is
  then max_d (h(d) − z − d²/2R)/d, where the d²/2R term is the earth-curvature drop. It is
  cheap to evaluate, and its derivative in z comes from the envelope theorem again. Memory
  is about 3,600 bins × ~3,000 samples × 4 bytes ≈ 45 MB for 360°, less within the camera's
  sector. Horizontal moves beyond the first-order range still need a re-render.

**Proposed pipeline:**

1. Find the rotation globally at the prior position, by branch-and-bound or by voting.
2. Run continuous LM over all degrees of freedom with analytic Jacobians, annealing σ and
   the robust scale. Use log height above ground as the height parameter.
3. Re-render only when the solution leaves the first-order range.

The image-based cost from section 1 can stand in for the skyline residual in step 2.

**Note on cost:** the yaw/pitch grid is cheap (about 1M lookups). The slow part is
re-rendering panoramas, which is where the continuous height work pays off most.

## 5. Pose search constrained by the number of control points

Follow-ups to the control-point solve (methods.md §5). Unlike the sections above, these
rest on measurements: `docs/experiments/ctrl.md`, `ctrl1.md` and `mipmap.md` on the
`experiments/pose-search` bookmark, and the map-error table in methods.md. Accuracy and
speed both count: report the time per case, native and in the browser engine, with
every result.

1. **Map-error model (done; methods.md §5).** Each point has a map σ, set in the web app
   from the map zoom of the click, and with K ≥ 4 a common extra σ is estimated from the
   points' redundancy. A given σ gains about 30 points at a 30 m error from K = 3 up. From
   K = 5 the estimate is taken over all points leaving one out and the search reruns with it
   (+13 to +16 points at 30 m on the ground, K = 5-6). Still open: K = 4, where 2 redundant
   residuals can't tell one blunder from a map error, so it keeps the weak inliers-only
   estimate; and K = 1-2 have no redundancy, so they rely on the click σ alone.
2. **K = 2 (done; methods.md §5).** `ctrl1` takes a second point: the height comes from
   the angle the two points subtend and the roll from the second point. `ctrl` scans the
   locus with the skyline when the height is given.
3. **K = 1 with the point in the search from the start (done; `ctrl1`, methods.md §5).**
4. **Evidence independent of the skyline: summits as points (tested; methods.md §5).**
   Summits clicked as control points did no better than no point (bench, dev): they are far
   away and near the skyline, so they fix the orientation the skyline already gives, and the
   position only to 40-50 m. Points on near terrain are what fix the position. Still open:
   evidence that is truly independent of the skyline, such as near-field surfaces from
   several photos (see the multi-photo topic).
5. **A skyline weight that falls with K (done; methods.md §5, `balance_skyline`).** The
   skyline σ is doubled while the joint solution conflicts with points that determine the
   pose: +13 points on the ground with 3 points, never worse. The score that ranks the
   rendered hypotheses (every skyline and control point counted once, so the skyline
   dominates) was checked and left as it is: it picked a good place whenever one was
   rendered in all but 13 of 720 cases (methods.md §5), and no other weighting did better
   on both splits.
6. **Wrong places the result does not flag.** With two points 20-50 m from the camera the
   search once settled 160 m off with a 255 px point misfit. The web app now warns when a
   point misses by more than 5 σ (`Session::point_misfits`). Open: a point that close
   barely constrains the position, so the search itself could still do better.

**Speed** (across all of these; profile first):

Done: the skyline-only renderer is ported, a rerun after a tile round only polishes the
places found, and the browser engine is multi-threaded (methods.md §10). The remaining
large cost is the per-site panorama renders (about 36% of a K = 1 search in the browser);
a big further gain needs an approximation such as sharing the far field between nearby
sites, with its error checked on GeoPose3K. Smaller open items:

- Fewer residual evaluations: forward differences (`LmOptions::forward`), or analytic
  derivatives (section 4).
- Prune hypotheses on a coarse score before rendering for each one.

## 6. Skyline hints drawn by hand

The detector locks onto the wrong boundary (a nearer ridge, a cloud edge, a foreground
object) in about a quarter of photos, which halves orientation success with a known
position (91% → 50% within 1° yaw). Let the user correct it in the web app: brush over the
true skyline, mark a stretch as "not skyline", or draw a rough line. Hints could act as
hard constraints on the detector's DP (forced or forbidden rows per column, as in §1's
`E_image`), or as a band that limits its search. Measure on GeoPose3K with simulated hints
(a few strokes taken from the depth-map skyline) for the gain per stroke. Not started.
