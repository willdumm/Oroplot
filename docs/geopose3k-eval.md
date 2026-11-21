# GeoPose3K evaluation

`monoplot-cli eval-geopose3k` scores the skyline detector and the skyline pose solve
against the GeoPose3K ground truth. This page records how it works and the latest numbers.

## Dataset and licence

GeoPose3K (Brejcha & Čadík, *GeoPose3K: Mountain Landscape Dataset for Camera Pose
Estimation in Outdoor Environments*, Image and Vision Computing 66:1–14, 2017,
doi:10.1016/j.imavis.2017.05.009; <https://cphoto.fit.vutbr.cz/geoPose3K/>) has 3,115
Alps photos, each with a camera pose and with depth maps, normals and labels rendered
from a DEM at that pose.

- The dataset apart from the photos is CC BY-NC 4.0 (from the archive's README).
- Each `photo.*` carries its own Flickr licence in `license.txt`, and many are
  "All Rights Reserved".
- We use the archive locally and never redistribute it. No photo, crop, overlay or other
  image derived from a photo goes into this repository, the web demo or any published
  page. The `--debug-dir` overlays stay on the local machine. Only aggregate numbers,
  like the ones below, are published.

## Pose convention

`info.txt` gives `MANUAL|AUTOMATIC`, yaw, pitch and roll (radians), latitude, longitude,
DEM elevation (m) and FOV (radians). The README says yaw 0 is west and grows
counter-clockwise, and roll grows counter-clockwise. `--discover` scored 192 candidate
mappings by skyline misfit against the depth map, and the winner (`GEOPOSE3K` in
`terrain-core/crates/monoplot-cli/src/geopose3k.rs`) is:

| ours | from info.txt |
|---|---|
| compass yaw | `(270° − yaw) mod 360` |
| pitch (up +) | `+pitch` |
| roll (clockwise +) | `−roll` |
| horizontal FOV | `fov` |
| altitude | `elevation + 1.6 m` (eye height) |

The camera is a centred pinhole on the grid of `pinhole/distance_crop.pfm.gz`, and the
photo is resized to that grid.

## Method

- **Depth skyline.** For each column, the topmost terrain pixel of the depth map. This is
  the target for both the detector and the solves.
- **`terrain_px`.** The median |Δrow| between our DEM's skyline, rendered at the GT pose,
  and the depth skyline. It measures how well the GT pose and our DEM agree. Samples with
  `terrain_px < 5` (`t_px<5` below) are the ones where the depth skyline is a fair target
  for our renderer.
- **Solves.** These start from the GT pose with a deterministic per-sample perturbation:
  yaw ±10–30°, pitch ±0–4° and roll ±0–2°, with a yaw search of ±35°.
  - `skyline`: depth-skyline points, solved from the GT position.
  - `skyline_offset`: the same points, solved from a start moved 50 m horizontally while
    keeping its height above the ground.
  - `detector`: points from our detector on the photo, solved from the GT position.
- **Split.** A sample is held out when the FNV-1a hash of its id is 0 mod 5 (about 20% of
  samples). Detector tuning used only the dev split.
- **DEM.** The DEM is Mapterhorn (<https://mapterhorn.com>) terrain tiles, an Alps
  extract at z12. Elevation data © Mapterhorn and its upstream sources, listed on the
  Mapterhorn site.

Reproduce:

```sh
cd terrain-core
nix develop path:../nix -c cargo run --release -p monoplot-cli -- eval-geopose3k \
  --dem alps-z12.pmtiles --data .../geoPose3K_final_publish --out full.csv
```

Use `--split dev|heldout`, `--detector-only` and `--terrain-px-from <csv>` for fast
detector iterations.

## Results (2026-11-21, all samples)

3,111 sample directories were evaluated. 508 of them fail: in 504 the GT camera's skyline
does not match our DEM (the camera is outside the extract, or the pose disagrees with the
convention), and 4 have no usable depth skyline. Partial results still count. The median
`terrain_px` is 2.53 px over the 2,368 samples that have it, and 1,573 samples have
`t_px<5`.

### Detector vs depth skyline

These figures use the per-sample median |Δrow|. A sample with fewer than 20 matched
columns counts as worst.

| subset | n | median | p75 | p90 | within 5 px (matched cols) | coverage | false cols | bias |
|---|---|---|---|---|---|---|---|---|
| t_px<5 | 1573 | 5.5 px | 30.9 | 116.7 | 42.7% | 97.5% | 0.6% | +0.2 px |
| all | 3107 | 6.2 px | 30.8 | 118.0 | 40.0% | 97.4% | 0.7% | −0.1 px |

The median detection time is 133 ms (max 581 ms) on 4 cores shared with the eval.

The dev and held-out splits give similar numbers, so the tuning did not overfit:

| split | subset | n | median \|Δrow\| | detector-solve median \|yaw\| | within 1° yaw |
|---|---|---|---|---|---|
| dev | t_px<5 | 1259 | 5.6 px | 0.57° | 59% |
| held-out | t_px<5 | 314 | 5.1 px | 0.52° | 62% |
| dev | all | 2489 | 6.4 px | 1.00° | 50% |
| held-out | all | 622 | 5.9 px | 0.93° | 52% |

The previous detector had a median of about 139 px on the dev `t_px<5` subset.

### Pose solves (|error| in degrees, median / p90 / share within 1°)

| solve | subset | n | yaw | pitch |
|---|---|---|---|---|
| skyline | t_px<5 | 1573 | 0.08 / 0.82 / 91% | 0.08 / 0.26 / 97% |
| skyline | all | 2368 | 0.15 / 24.8 / 73% | 0.15 / 5.35 / 80% |
| skyline_offset | t_px<5 | 1573 | 0.27 / 14.3 / 79% | 0.14 / 1.01 / 90% |
| skyline_offset | all | 2368 | 0.41 / 37.3 / 65% | 0.24 / 8.13 / 75% |
| detector | t_px<5 | 1573 | 0.55 / 24.3 / 59% | 0.28 / 5.77 / 67% |
| detector | all | 2368 | 0.97 / 40.6 / 50% | 0.51 / 9.27 / 58% |

MANUAL samples (n 271) do slightly worse than AUTOMATIC ones (n 2097) in every solve.
For example, the skyline solve's yaw within 1° is 69% for MANUAL and 73% for AUTOMATIC.

### Reading the numbers

- With a perfect skyline and a good DEM fit, the solver is accurate: 91% of solves are
  within 1° in yaw.
- The detector's errors are bimodal. When it finds the true skyline, it is accurate (bias
  about 0 px). In roughly a quarter of the samples it locks onto a different boundary,
  such as a nearer ridge, a cloud edge or a foreground object, and these samples make up
  the p75/p90 tail and the detector solve's yaw tail.
- A 50 m position error costs about 0.2° in median yaw, but many more samples land on
  the wrong yaw basin.
