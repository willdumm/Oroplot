# Pose benchmark (`bench-pose`)

`monoplot-cli bench-pose` scores methods that fit a camera's horizontal position, height
and orientation together from a skyline, on fixed, deterministic case sets. It exists so
that new joint location/height/pose methods can be compared with the current ones
(the height ladder of [methods.md](methods.md) §7, the location search of
`monoplot/src/location.rs`, and the plain solve of §5) on exactly the same cases and with
per-core timings. Code: `terrain-core/crates/monoplot-cli/src/bench_pose.rs`.

## Cases

A case is a **problem**, which is everything a method may see, plus a **truth**, which is
used only for scoring:

- problem: observed skyline points (px), control points (empty in both suites for now),
  the prior camera (exact intrinsics and image size, prior position, perturbed
  orientation), a `PoseSigma` (defaults), the search radius (`--radius`, default 1500 m),
  and `SolveOptions` (yaw search ±35°);
- truth: the true camera and its height above our DEM.

Every prior sits **1.6 m above the DEM at the prior position**, whatever the true height:
the height is unknown. The prior position is moved from the truth by a distance from
{0, 100, 300, 1000} m (the *offset bucket*), drawn from the case id, in a random
direction. `--n N` takes N cases spread evenly over the four buckets (round-robin, so a
smaller N is a prefix of a larger one). `--split dev|heldout` keeps the case ids whose
FNV-1a hash is (not) 0 mod 5, as in `eval-geopose3k`.

### `gp-ground`: GeoPose3K ground photos

- Samples with `terrain_px < 5` (1,573 of them; see [geopose3k-eval.md](geopose3k-eval.md)),
  where the GT pose and our DEM agree. `--terrain-px-from <csv>` reads `terrain_px` from an
  earlier `eval-geopose3k --out` CSV; without it every sample is rendered at its GT pose
  first (slow). A copy of the 2026-11-20 full evaluation CSV is at
  `/tank/data/scratch/bench-pose/geopose3k-terrain-px.csv`.
- Skyline: the depth-map skyline, every 4th column. With `--detector`, our detector's
  skyline on the photo instead (suite name `gp-ground-detector`).
- Prior orientation: the GT orientation perturbed as in `eval-geopose3k` (yaw ±10–30°,
  pitch ±0–4°, roll ±0–2°).
- Truth: the GT position and orientation, with the altitude set to 1.6 m above **our**
  DEM. GeoPose3K's own altitude (its DEM plus 1.6 m) can be several metres under our
  ground, where no search that keeps the camera above the ground can reach it.

### `synth-air`: synthetic cameras from 2 m to 3 km

- Pool of 2,000 ids `air-0000`…; the offset bucket is the id number mod 4.
- Position: a random GeoPose3K GT position with `terrain_px < 5` (so DEM tiles exist),
  moved up to 3 km in a random direction. Height above the DEM log-uniform in
  [2 m, 3000 m].
- Orientation: yaw uniform; pitch U(−5°, +5°) − 10° · t with t = log(h/2)/log(1500) (so
  −15°..−5° at 3 km); roll ±3°. Image 1024 × 683, 60° horizontal FOV, no distortion.
- Observation: the skyline of our own panorama rendered at the true position (reach
  raised for the height), projected through the true camera at every 4th column; Gaussian
  noise σ 1.5 px; 10% of columns replaced by a random row lower in the image (a detector
  locking onto a nearer ridge). Cameras with fewer than 40 skyline points are redrawn.
- Prior orientation: yaw ±30°, pitch ±4°, roll ±2° (uniform).

The truth skyline comes from the same renderer and DEM the methods use, so this suite
measures search, not DEM or detector error.

## Metrics

Per case (CSV columns): horizontal error (m), height error (estimated minus true altitude,
m, and relative to the true height above ground), estimated height above ground,
yaw/pitch/roll error (°), the method's own misfit score, wall time (ms), process CPU time
(ms, 10 ms resolution) and panorama renders (a process-wide counter in
`monoplot::horizon::render_count`). CPU time and renders are recorded only with
`--threads 1`, where nothing else runs in the process.

**Success** = horizontal < 30 m and |Δh| < max(5 m, 10% of the true height above ground)
and |yaw| < 1°. A method error counts as a failure (and as +∞ in the quantiles).
The summary and the CSV (`success_hy`) also give **horiz + yaw**: the same without the
height test (on `gp-ground` with control points, the points' heights come from our DEM,
which can be several metres off the true altitude).

The summary (printed, and written as `<suite>-<method>.md`) has median / p90 of
horizontal error, |Δh|, |yaw| and |pitch|, the success rate, median / p90 wall time and
median renders, per offset bucket and per true-height band.

Timing: by default cases run one at a time (`--threads 1`) and each case gets its own
rayon pool of `--inner-threads` (default 1), so times are per core and comparable across
runs even when other jobs share the machine (expect some noise from the machine load).
Case generation is not timed (`--gen-threads`, default 2). Methods in one `--method` list
share the process's tile cache, so the first method pays for reading tiles; on these
suites that is a small part of its time.

## Adding a method

Implement `Method` in `bench_pose.rs` (or a module it imports) and register it:

```rust
struct MyMethod;
impl Method for MyMethod {
    fn name(&self) -> &'static str { "mine" }
    fn run(&self, p: &Problem, terrain: &Terrain) -> Result<Estimate, String> {
        // p.skyline, p.control, p.prior, p.sigma, p.radius_m, p.solve
        Ok(Estimate { camera, score_px: Some(score) })
    }
}
// in method_by_name:  "mine" => Box::new(MyMethod),
// and add "mine" to METHOD_NAMES
```

A method sees only the `Problem` and the terrain; the truth never reaches it.

## Commands

From `terrain-core/` (build once with
`nix develop path:../nix -c cargo build --release -j 2 -p monoplot-cli`):

```sh
B=target/release/monoplot-cli
COMMON="--dem /tank/data/scratch/mapterhorn/alps-z12.pmtiles \
  --data /tank/data/scratch/geopose3k/data/geoPose3K_final_publish \
  --terrain-px-from /tank/data/scratch/bench-pose/geopose3k-terrain-px.csv"
$B bench-pose $COMMON --suite gp-ground --n 40 --method mine --out-dir OUT
$B bench-pose $COMMON --suite synth-air --n 40 --method mine --out-dir OUT
# variants: --detector (gp-ground), --split dev|heldout, --radius 1500, --method a,b,c,
#   --diag (estimate vs truth misfits under several residuals; see experiments/anneal.md)
#   --offsets 0,300,2000 (prior offsets, m), --ctrl K --ctrl-place ridge|mixed (K control
#   points), --ctrl-outlier (one of them wrong), --no-skyline, --prior-alt none|gps,
#   --fisher (Fisher-information σ table at the true pose; see experiments/ctrl.md)
```

The baselines below were run exactly so, with `--method solve,ladder,location`, one
process per suite, two processes at once on the shared 4-core machine. Their CSVs and
summaries are in `/tank/data/scratch/bench-pose/baseline/`. For runs longer than a few
minutes, launch detached:
`setsid -f sh -c '<cmd> > OUT/run.log 2>&1; echo exit $? >> OUT/run.log'`.

## Baselines (2026-11-22, n 40 per suite, split all)

- `solve`: one skyline solve (`PositionMode::Free`) from the prior, panorama at the prior.
- `ladder`: `search_altitude` at the prior position (17 heights, default options).
- `location`: `search_location`, radius 1500 m, starting heights 1.6, 40, 300, 1500 m
  (as in the web demo), height searched.

#### gp-ground × solve (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 15.2 / 29.6 | 4.81 / 17.8 | 0.09 / 0.14 | 0.05 / 0.18 | 50% | 1.93 / 2.54 | 1.00 |
| 100 m | 10 | 97.2 / 107 | 15.3 / 52.9 | 0.44 / 36.7 | 0.21 / 0.55 | 0% | 1.46 / 1.85 | 1.00 |
| 300 m | 10 | 276 / 302 | 47.6 / 123 | 1.34 / 10.5 | 0.43 / 1.31 | 0% | 1.60 / 1.77 | 1.00 |
| 1000 m | 10 | 968 / 1022 | 156 / 270 | 12.8 / 46.5 | 2.39 / 8.00 | 0% | 1.51 / 1.72 | 1.00 |
| all | 40 | 202 / 968 | 29.6 / 156 | 1.01 / 39.5 | 0.23 / 3.00 | 12% | 1.56 / 2.06 | 1.00 |

| true AGL | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| < 30 m | 40 | 202 / 968 | 29.6 / 156 | 1.01 / 39.5 | 0.23 / 3.00 | 12% | 1.56 / 2.06 | 1.00 |

#### gp-ground × ladder (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 15.0 / 30.0 | 11.1 / 25.3 | 0.08 / 0.13 | 0.04 / 0.19 | 30% | 7.30 / 8.46 | 23.0 |
| 100 m | 10 | 86.3 / 102 | 8.46 / 18.5 | 0.34 / 0.59 | 0.21 / 0.27 | 0% | 7.26 / 9.04 | 23.0 |
| 300 m | 10 | 268 / 296 | 79.8 / 1806 | 1.13 / 48.0 | 0.32 / 9.53 | 0% | 7.19 / 8.42 | 23.0 |
| 1000 m | 10 | 978 / 1010 | 183 / 417 | 9.47 / 15.1 | 3.35 / 7.38 | 0% | 8.34 / 9.36 | 23.0 |
| all | 40 | 110 / 978 | 18.5 / 341 | 0.50 / 15.1 | 0.21 / 7.38 | 8% | 7.30 / 9.34 | 23.0 |

| true AGL | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| < 30 m | 40 | 110 / 978 | 18.5 / 341 | 0.50 / 15.1 | 0.21 / 7.38 | 8% | 7.30 / 9.34 | 23.0 |

#### gp-ground × location (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 49.6 / 85.5 | 13.2 / 40.3 | 0.18 / 0.30 | 0.06 / 0.19 | 20% | 28.9 / 32.2 | 255 |
| 100 m | 10 | 130 / 194 | 12.7 / 47.5 | 0.29 / 3.42 | 0.10 / 0.28 | 0% | 27.0 / 34.2 | 256 |
| 300 m | 10 | 61.8 / 99.2 | 31.2 / 53.8 | 0.08 / 0.34 | 0.05 / 0.19 | 10% | 28.5 / 30.8 | 255 |
| 1000 m | 10 | 35.4 / 503 | 19.5 / 33.6 | 0.20 / 0.30 | 0.10 / 0.13 | 0% | 29.6 / 32.6 | 254 |
| all | 40 | 53.8 / 185 | 14.7 / 47.5 | 0.20 / 1.11 | 0.06 / 0.21 | 8% | 28.6 / 33.4 | 254 |

| true AGL | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| < 30 m | 40 | 53.8 / 185 | 14.7 / 47.5 | 0.20 / 1.11 | 0.06 / 0.21 | 8% | 28.6 / 33.4 | 254 |

#### synth-air × solve (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 29.8 / 36.5 | 277 / 2110 | 21.9 / 69.1 | 2.03 / 11.0 | 10% | 1.44 / 1.80 | 1.00 |
| 100 m | 10 | 97.6 / 122 | 567 / 1984 | 19.3 / 30.6 | 4.35 / 5.83 | 0% | 1.71 / 1.77 | 1.00 |
| 300 m | 10 | 305 / 393 | 599 / 1781 | 16.7 / 34.7 | 7.61 / 21.6 | 0% | 1.59 / 1.69 | 1.00 |
| 1000 m | 10 | 1001 / 1035 | 201 / 573 | 23.8 / 38.2 | 3.52 / 16.2 | 0% | 1.59 / 1.76 | 1.00 |
| all | 40 | 172 / 1001 | 305 / 2089 | 18.9 / 58.4 | 3.33 / 16.2 | 2% | 1.59 / 1.77 | 1.00 |

| true AGL | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| < 30 m | 11 | 97.6 / 1019 | 18.3 / 106 | 16.3 / 26.1 | 0.86 / 16.2 | 9% | 1.56 / 1.74 | 1.00 |
| 30–300 m | 8 | 332 / 992 | 115 / 201 | 5.28 / 21.9 | 1.02 / 3.52 | 0% | 1.59 / 1.65 | 1.00 |
| ≥ 300 m | 21 | 133 / 987 | 1063 / 2272 | 23.8 / 59.7 | 5.51 / 21.6 | 0% | 1.59 / 1.80 | 1.00 |

#### synth-air × ladder (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 5.27 / 14.3 | 6.65 / 805 | 0.18 / 7.59 | 0.14 / 0.84 | 50% | 7.53 / 10.6 | 24.0 |
| 100 m | 10 | 91.6 / 101 | 27.6 / 964 | 0.32 / 23.4 | 0.13 / 0.39 | 0% | 8.94 / 10.6 | 24.0 |
| 300 m | 10 | 270 / 299 | 43.4 / 180 | 2.57 / 6.17 | 0.28 / 2.06 | 0% | 8.03 / 9.48 | 23.0 |
| 1000 m | 10 | 992 / 1000 | 167 / 543 | 15.9 / 24.6 | 2.36 / 10.5 | 0% | 7.41 / 9.09 | 23.0 |
| all | 40 | 203 / 992 | 43.4 / 964 | 1.04 / 23.4 | 0.27 / 2.95 | 12% | 7.90 / 10.6 | 23.0 |

| true AGL | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| < 30 m | 11 | 95.3 / 993 | 6.65 / 167 | 0.45 / 17.3 | 0.14 / 2.95 | 18% | 6.83 / 9.09 | 22.0 |
| 30–300 m | 8 | 294 / 991 | 109 / 180 | 2.57 / 6.17 | 0.60 / 2.36 | 12% | 7.71 / 8.03 | 23.0 |
| ≥ 300 m | 21 | 101 / 989 | 69.1 / 2448 | 3.02 / 26.6 | 0.26 / 1.60 | 10% | 8.74 / 11.1 | 24.0 |

#### synth-air × location (n 40)

| offset | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| 0 m | 10 | 1137 / 1383 | 144 / 210 | 1.79 / 14.5 | 0.08 / 2.02 | 10% | 30.5 / 33.5 | 255 |
| 100 m | 10 | 168 / 659 | 40.1 / 242 | 0.18 / 22.9 | 0.09 / 0.49 | 10% | 31.1 / 33.2 | 256 |
| 300 m | 10 | 170 / 306 | 32.2 / 150 | 0.30 / 5.61 | 0.25 / 0.71 | 30% | 31.6 / 32.3 | 255 |
| 1000 m | 10 | 19.4 / 593 | 7.51 / 20.6 | 0.09 / 0.33 | 0.09 / 0.16 | 60% | 30.4 / 33.6 | 255 |
| all | 40 | 168 / 1351 | 20.6 / 242 | 0.29 / 14.5 | 0.09 / 0.58 | 28% | 30.5 / 33.5 | 255 |

| true AGL | n | horiz m (med / p90) | \|Δh\| m | \|yaw\| ° | \|pitch\| ° | success | time s | renders |
|---|---|---|---|---|---|---|---|---|
| < 30 m | 11 | 73.7 / 1351 | 17.6 / 153 | 0.32 / 14.5 | 0.10 / 2.02 | 27% | 29.7 / 32.0 | 254 |
| 30–300 m | 8 | 93.0 / 186 | 8.48 / 98.6 | 0.12 / 0.33 | 0.09 / 0.45 | 25% | 30.9 / 33.6 | 256 |
| ≥ 300 m | 21 | 178 / 1357 | 40.1 / 717 | 0.30 / 22.9 | 0.09 / 0.49 | 29% | 31.4 / 33.4 | 255 |

Columns are median / p90; time is wall seconds per case on one core (the machine was
shared with other jobs). Success is defined under Metrics.

### Reading the baselines

- **Ground cases are hard even from the truth.** From the true position
  (offset 0), `solve` and `ladder` drift a median 15 m on `gp-ground` (the position is free
  with a 15 m prior), and the success rate is 30–50% there. The skyline constrains
  horizontal position weakly, so these numbers leave a lot of room.
- **`solve` and `ladder` cannot leave the prior position.** Their horizontal error is the
  offset (median 86–98 m at 100 m, 270–305 m at 300 m, 970–1000 m at 1000 m), and
  orientation degrades with it: median |yaw| goes from 0.1–0.2° at offset 0 (except `solve` on `synth-air`, which starts at the wrong height) to 9–24° at
  1000 m, the solve absorbing position error as rotation.
- **`location` finds the orientation but not the position.** On `gp-ground` its median
  |yaw| stays at 0.1–0.3° at every offset, yet the median horizontal error is 35–130 m.
  On `synth-air` it does *worse* from the true position (median 1137 m off at offset 0,
  10% success) than from 1000 m away (19 m, 60%). From altitude, many positions within the
  1.5 km radius fit the skyline about as well as the truth, and the cases it gets wrong
  scored 2.4–4.1 px, about the floor set by the 1.5 px noise and the 10% outliers
  (capped at 20 px). In some (e.g. 2.3 km AGL, offset 0) its winner scored worse than
  the ladder's solution at the truth (3.8 vs 3.1 px), so the 6× coarser grid pass also
  misses the right basin. Its p90 |yaw| is 14–23° at offsets 0 and 100 m on `synth-air`.
- **Height and pitch.** On `synth-air` from offset 0, the ladder finds the height to
  within a few metres in half the cases, but its p90 |Δh| is 800 m: some high cameras
  settle 700–3000 m off with yaw 6–60° wrong (a height/yaw/pitch trade-off, not a near
  miss). The plain solve at 1.6 m cannot climb: its median |Δh| at ≥ 300 m AGL is about
  1 km, with |pitch| errors of about 5°, since it explains the lowered horizon with pitch.
- **Cost.** `solve` about 1.6 s (one full-resolution panorama), `ladder` about 7–9 s
  (23 renders), `location` about 29–31 s (255 renders) per case on one core.
