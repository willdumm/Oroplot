//! DEM summits and resection from them (docs/experiments/peak-triangulation.md).
//!
//! - [`grid_summits`]: local maxima of a height grid with their topographic prominence.
//! - [`dem_summits`]: the same on the DEM around a point, positions refined at the finest zoom.
//! - [`los_clear`]: whether a summit is the visible top of its own line of sight from a
//!   viewpoint (not hidden by its own flanks or by nearer terrain): the plan's fixed-point
//!   test, evaluated for one viewpoint.
//! - [`resect`]: camera position, height and orientation from summits whose pixels are known
//!   (a horizontal-angle resection around the prior, a linear height/pitch fit, then a 6-DOF
//!   Levenberg–Marquardt on the pixel residuals).

use crate::camera::{Camera, Orientation};
use crate::lm::{minimize, LmOptions};
use crate::solve::ControlPoint;
use geo_util::{EnuFrame, LocalSphere, LonLatAlt};
use nalgebra::{DVector, Vector3};
use std::f64::consts::{PI, TAU};
use terrain::tile::{mercator_to_lat, mercator_to_lon, mercator_x, mercator_y, pixel_size};
use terrain::{Terrain, TileId};

/// A row-major height grid; non-finite cells have no data.
#[derive(Debug, Clone)]
pub struct Grid {
    pub w: usize,
    pub h: usize,
    pub data: Vec<f32>,
}

/// A local maximum of a [`Grid`] and its topographic prominence (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GridSummit {
    pub col: usize,
    pub row: usize,
    pub height: f32,
    pub prominence: f32,
}

fn find(parent: &mut [u32], mut i: u32) -> u32 {
    while parent[i as usize] != i {
        let p = parent[i as usize];
        parent[i as usize] = parent[p as usize];
        i = p;
    }
    i
}

/// Summits of `g` with prominence ≥ `min_prominence`, highest prominence first.
///
/// Cells are added in descending height and joined to their already-added 8-neighbours
/// (union-find). When a cell joins components, it is the key saddle of every component
/// but the one with the highest summit, whose summits get prominence = summit − cell. The
/// grid edge and no-data cells count as ground higher than anything (an unknown outside),
/// so prominences of summits whose key col lies beyond the grid are lower bounds, and
/// cells on the edge are never summits.
pub fn grid_summits(g: &Grid, min_prominence: f32) -> Vec<GridSummit> {
    let n = g.w * g.h;
    assert!(n < u32::MAX as usize - 1, "grid too large");
    assert_eq!(g.data.len(), n);
    let mut order: Vec<u32> = (0..n as u32)
        .filter(|&i| g.data[i as usize].is_finite())
        .collect();
    order.sort_unstable_by(|&a, &b| {
        g.data[b as usize]
            .total_cmp(&g.data[a as usize])
            .then(a.cmp(&b))
    });
    const UNSEEN: u32 = u32::MAX;
    let outside = n as u32;
    let mut parent = vec![UNSEEN; n + 1];
    // At roots: the component's highest cell (the outside is its own, infinitely high).
    let mut peak = vec![UNSEEN; n + 1];
    parent[n] = outside;
    peak[n] = outside;
    let height = |i: u32| {
        if i == outside {
            f32::INFINITY
        } else {
            g.data[i as usize]
        }
    };
    let mut out = Vec::new();
    let mut roots: Vec<u32> = Vec::with_capacity(9);
    for &c in &order {
        let (col, row) = (c as usize % g.w, c as usize / g.w);
        roots.clear();
        for dr in -1i64..=1 {
            for dc in -1i64..=1 {
                if dr == 0 && dc == 0 {
                    continue;
                }
                let (r2, c2) = (row as i64 + dr, col as i64 + dc);
                let j = if r2 < 0 || c2 < 0 || r2 >= g.h as i64 || c2 >= g.w as i64 {
                    outside
                } else {
                    let j = (r2 as usize * g.w + c2 as usize) as u32;
                    if !g.data[j as usize].is_finite() {
                        outside
                    } else if parent[j as usize] == UNSEEN {
                        continue;
                    } else {
                        j
                    }
                };
                roots.push(find(&mut parent, j));
            }
        }
        roots.sort_unstable();
        roots.dedup();
        parent[c as usize] = c;
        peak[c as usize] = c;
        let Some(&best) = roots.iter().max_by(|&&a, &&b| {
            height(peak[a as usize])
                .total_cmp(&height(peak[b as usize]))
                // Equal heights: the earlier-added summit wins.
                .then(peak[b as usize].cmp(&peak[a as usize]))
        }) else {
            continue; // a new local maximum
        };
        let saddle = g.data[c as usize];
        for &r in &roots {
            if r == best {
                continue;
            }
            let p = peak[r as usize];
            let prom = height(p) - saddle;
            if prom >= min_prominence {
                out.push(GridSummit {
                    col: p as usize % g.w,
                    row: p as usize / g.w,
                    height: height(p),
                    prominence: prom,
                });
            }
            parent[r as usize] = best;
        }
        parent[c as usize] = best;
    }
    out.sort_by(|a, b| b.prominence.total_cmp(&a.prominence));
    out
}

/// A DEM summit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Summit {
    pub lon: f64,
    pub lat: f64,
    /// DEM height at the finest zoom (m).
    pub height: f64,
    /// Topographic prominence (m) on the grid the summit was found on; a lower bound when
    /// its key col lies outside that grid.
    pub prominence: f64,
}

impl Summit {
    pub fn position(&self) -> LonLatAlt {
        LonLatAlt::new(self.lon, self.lat, self.height)
    }
}

/// Raw DEM pixel (`i`, `j` global pixel indices at zoom `z`), if its tile exists.
fn dem_pixel(terrain: &Terrain, z: u8, i: i64, j: i64) -> Option<f32> {
    let s = terrain.tile_size() as i64;
    let world = s << z;
    if j < 0 || j >= world {
        return None;
    }
    let i = i.rem_euclid(world);
    let t = terrain.tile(TileId::new(z, (i / s) as u32, (j / s) as u32))?;
    Some(t.get((i % s) as u32, (j % s) as u32))
}

/// Summits with prominence ≥ `min_prominence` within the square of half-side `radius_m`
/// around (`lon`, `lat`), highest prominence first. The grid is the DEM's own pixels at the
/// finest zoom that keeps it under `max_cells`; each summit is then moved to the highest
/// finest-zoom pixel within its cell.
pub fn dem_summits(
    terrain: &Terrain,
    lon: f64,
    lat: f64,
    radius_m: f64,
    max_cells: usize,
    min_prominence: f64,
) -> Vec<Summit> {
    let ts = terrain.tile_size();
    let zmax = terrain.max_zoom();
    let mut z = zmax;
    while z > 0 && (2.0 * radius_m / pixel_size(lat, z, ts)).powi(2) > max_cells as f64 {
        z -= 1;
    }
    let world = (ts as i64) << z;
    let rp = radius_m / pixel_size(lat, z, ts);
    let (gx, gy) = (mercator_x(lon) * world as f64, mercator_y(lat) * world as f64);
    let (i0, i1) = ((gx - rp).floor() as i64, (gx + rp).ceil() as i64);
    let (j0, j1) = ((gy - rp).floor() as i64, (gy + rp).ceil() as i64);
    let (w, h) = ((i1 - i0) as usize, (j1 - j0) as usize);
    let t0 = std::time::Instant::now();
    let mut data = vec![f32::NAN; w * h];
    let s = ts as i64;
    // Fill tile by tile.
    for ty in j0.div_euclid(s)..=(j1 - 1).div_euclid(s) {
        for tx in i0.div_euclid(s)..=(i1 - 1).div_euclid(s) {
            if ty < 0 || ty >= world / s {
                continue;
            }
            let Some(t) = terrain.tile(TileId::new(z, tx.rem_euclid(world / s) as u32, ty as u32))
            else {
                continue;
            };
            for j in (ty * s).max(j0)..((ty + 1) * s).min(j1) {
                for i in (tx * s).max(i0)..((tx + 1) * s).min(i1) {
                    data[(j - j0) as usize * w + (i - i0) as usize] =
                        t.get((i - tx * s) as u32, (j - ty * s) as u32);
                }
            }
        }
    }
    let grid = Grid { w, h, data };
    let t_fill = t0.elapsed();
    let f = 1i64 << (zmax - z);
    let fine = (ts as i64) << zmax;
    let mut found = grid_summits(&grid, min_prominence as f32);
    let t_find = t0.elapsed();
    drop(grid);
    // Refine tile by tile, so that each finest-zoom tile is decoded once.
    let fs = (s / f).max(1);
    found.sort_by_key(|g| ((g.row as i64 + j0) / fs, (g.col as i64 + i0) / fs));
    let mut out: Vec<Summit> = found
        .into_iter()
        .map(|gs| {
            let (ci, cj) = (gs.col as i64 + i0, gs.row as i64 + j0);
            // The highest finest-zoom pixel in the cell, plus half a cell around it.
            let (mut bi, mut bj, mut bh) = (ci * f + f / 2, cj * f + f / 2, f64::NEG_INFINITY);
            if f > 1 {
                for j in (cj * f - f / 2)..((cj + 1) * f + f / 2) {
                    for i in (ci * f - f / 2)..((ci + 1) * f + f / 2) {
                        if let Some(v) = dem_pixel(terrain, zmax, i, j) {
                            if v as f64 > bh {
                                (bi, bj, bh) = (i, j, v as f64);
                            }
                        }
                    }
                }
            }
            let (pi, pj, ph, world) = if bh.is_finite() {
                (bi, bj, bh, fine)
            } else {
                (ci, cj, gs.height as f64, world)
            };
            Summit {
                lon: mercator_to_lon((pi as f64 + 0.5) / world as f64),
                lat: mercator_to_lat((pj as f64 + 0.5) / world as f64),
                height: ph,
                prominence: gs.prominence as f64,
            }
        })
        .collect();
    out.sort_by(|a, b| b.prominence.total_cmp(&a.prominence));
    if std::env::var_os("PEAKS_DEBUG").is_some() {
        eprintln!(
            "dem_summits: z{z} {w}x{h}, fill {:.0} ms, find {:.0} ms, refine {:.0} ms, {} summits",
            t_fill.as_secs_f64() * 1e3,
            (t_find - t_fill).as_secs_f64() * 1e3,
            (t0.elapsed() - t_find).as_secs_f64() * 1e3,
            out.len()
        );
    }
    out
}

/// Azimuth (rad, clockwise from north) and ground distance (m) of `p` from `from`.
pub fn az_dist(from: LonLatAlt, p: LonLatAlt) -> (f64, f64) {
    let v = EnuFrame::new(from).geodetic_to_enu(LonLatAlt::new(p.lon, p.lat, from.alt));
    (v.x.atan2(v.y).rem_euclid(TAU), v.x.hypot(v.y))
}

/// Whether nothing between `from` and the summit `s` rises above the line of sight to it,
/// with `tol_m` of slack at the summit. Terrain is sampled at the renderer's level of detail
/// for each distance; the last 1.5 DEM pixels before the summit are not tested (they are the
/// summit itself at that level of detail).
pub fn los_clear(terrain: &Terrain, from: LonLatAlt, refraction_k: f64, s: &Summit, tol_m: f64) -> bool {
    let sphere = LocalSphere::new(from, refraction_k);
    let (az, d) = az_dist(from, s.position());
    let el_s = sphere.elevation_angle(az, d, s.height) + tol_m / d.max(1.0);
    let ts = terrain.tile_size();
    let px_at = |dist: f64| pixel_size(from.lat, terrain.zoom_for_distance(from.lat, dist), ts);
    let end = d - (1.5 * px_at(d)).max(20.0);
    let mut sampler = terrain.sampler();
    let mut t = 5.0;
    while t < end {
        let (lon, lat) = sphere.destination(az, t);
        let z = terrain.zoom_for_distance(from.lat, t);
        if let Some(h) = sampler.elevation_at_zoom(lon, lat, z) {
            if sphere.elevation_angle(az, t, h) > el_s {
                return false;
            }
        }
        t += (0.5 * px_at(t)).max(5.0);
    }
    true
}

/// Upper silhouette of the DEM patch within `radius_m` of `centre` (horizontally), seen from
/// `from`: the highest elevation angle (rad) along each azimuth of `az` (rad), `None` where the
/// ray misses the patch. The patch is sampled every `step_m` along each ray at the finest zoom;
/// nothing outside it occludes or contributes.
pub fn patch_silhouette(
    terrain: &Terrain,
    from: LonLatAlt,
    refraction_k: f64,
    centre: LonLatAlt,
    radius_m: f64,
    az: &[f64],
    step_m: f64,
) -> Vec<Option<f64>> {
    let sphere = LocalSphere::new(from, refraction_k);
    let (azc, dc) = az_dist(from, centre);
    let mut sampler = terrain.sampler();
    az.iter()
        .map(|&a| {
            let da = wrap_pi(a - azc);
            if da.abs() >= PI / 2.0 {
                return None;
            }
            let perp = dc * da.sin();
            if perp.abs() >= radius_m {
                return None;
            }
            let half = (radius_m * radius_m - perp * perp).sqrt();
            let (t0, t1) = ((dc * da.cos() - half).max(1.0), dc * da.cos() + half);
            let mut best: Option<f64> = None;
            let mut t = t0;
            while t <= t1 {
                let (lon, lat) = sphere.destination(a, t);
                if let Some(h) = sampler.elevation(lon, lat) {
                    let el = sphere.elevation_angle(a, t, h);
                    best = Some(best.map_or(el, |b: f64| b.max(el)));
                }
                t += step_m;
            }
            best
        })
        .collect()
}

#[derive(Debug, Clone, Copy)]
pub struct ResectOptions {
    /// Half-side (m) of the square around the prior searched for the horizontal start.
    pub search_m: f64,
    /// Grid step (m) of that search.
    pub step_m: f64,
    /// Horizontal starts refined (the best grid cells that are local minima).
    pub starts: usize,
}

impl Default for ResectOptions {
    fn default() -> Self {
        Self {
            search_m: 2000.0,
            step_m: 50.0,
            starts: 4,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Resection {
    pub camera: Camera,
    /// RMS pixel residual over all points (px, per axis).
    pub rms_px: f64,
}

fn wrap_pi(a: f64) -> f64 {
    (a + PI).rem_euclid(TAU) - PI
}

/// Horizontal-angle cost at ENU (x, y): with ψ the circular mean of (bearing − α), the sum of
/// squared angle residuals; returns (cost, ψ).
fn bearing_cost(pts: &[Vector3<f64>], alpha: &[f64], x: f64, y: f64) -> (f64, f64) {
    let (mut sx, mut sy) = (0.0, 0.0);
    let betas: Vec<f64> = pts.iter().map(|p| (p.x - x).atan2(p.y - y)).collect();
    for (b, a) in betas.iter().zip(alpha) {
        sx += (b - a).cos();
        sy += (b - a).sin();
    }
    let psi = sy.atan2(sx);
    let c = betas
        .iter()
        .zip(alpha)
        .map(|(b, a)| wrap_pi(b - a - psi).powi(2))
        .sum();
    (c, psi)
}

/// Camera from the prior by resection on ≥ 3 points (`obs`: pixel and world position).
///
/// 1. Rays through the pixels, levelled with the prior's pitch and roll, give each point's
///    horizontal angle α relative to the (unknown) yaw. A grid over ±`search_m` around the
///    prior scores each place by the angle residuals with the best yaw, and the best local
///    minima are refined (the inscribed-angle resection, in least squares).
/// 2. With the place fixed, the elevation angles give height and a pitch offset by linear
///    least squares (refraction and curvature through the camera model).
/// 3. Levenberg–Marquardt on all pixel residuals over position, height, yaw, pitch, roll.
///
/// The start with the smallest final residual wins.
pub fn resect(prior: &Camera, obs: &[ControlPoint], opts: &ResectOptions) -> Option<Resection> {
    if obs.len() < 3 {
        return None;
    }
    let frame = EnuFrame::new(prior.position);
    let pts: Vec<Vector3<f64>> = obs.iter().map(|o| frame.geodetic_to_enu(o.world)).collect();
    let level = Orientation::new(0.0, prior.orientation.pitch, prior.orientation.roll).enu_from_cam();
    let rays: Vec<Vector3<f64>> = obs
        .iter()
        .map(|o| {
            let (x, y) = prior.intrinsics.from_pixel(o.px);
            (level * Vector3::new(x, y, 1.0)).normalize()
        })
        .collect();
    let alpha: Vec<f64> = rays.iter().map(|r| r.x.atan2(r.y)).collect();

    // 1. Horizontal grid search.
    let n = (opts.search_m / opts.step_m).ceil() as i64;
    let side = (2 * n + 1) as usize;
    let mut costs = vec![f64::INFINITY; side * side];
    for (k, c) in costs.iter_mut().enumerate() {
        let (x, y) = ((k % side) as f64 - n as f64, (k / side) as f64 - n as f64);
        let (x, y) = (x * opts.step_m, y * opts.step_m);
        if pts.iter().any(|p| (p.x - x).hypot(p.y - y) < 2.0 * opts.step_m) {
            continue;
        }
        *c = bearing_cost(&pts, &alpha, x, y).0;
    }
    let mut minima: Vec<(f64, f64, f64)> = (0..costs.len())
        .filter(|&k| {
            let (i, j) = ((k % side) as i64, (k / side) as i64);
            costs[k].is_finite()
                && (-1..=1).all(|dj| {
                    (-1..=1).all(|di| {
                        let (a, b) = (i + di, j + dj);
                        a < 0
                            || b < 0
                            || a >= side as i64
                            || b >= side as i64
                            || costs[(b as usize) * side + a as usize] >= costs[k]
                    })
                })
        })
        .map(|k| {
            (
                costs[k],
                ((k % side) as f64 - n as f64) * opts.step_m,
                ((k / side) as f64 - n as f64) * opts.step_m,
            )
        })
        .collect();
    minima.sort_by(|a, b| a.0.total_cmp(&b.0));
    minima.truncate(opts.starts.max(1));

    let lm = LmOptions {
        max_iters: 100,
        ..LmOptions::default()
    };
    let mut best: Option<Resection> = None;
    for &(_, x0, y0) in &minima {
        // Refine (x, y) on the bearing cost.
        let res = |p: &DVector<f64>| {
            let (_, psi) = bearing_cost(&pts, &alpha, p[0], p[1]);
            DVector::from_iterator(
                pts.len(),
                pts.iter()
                    .zip(&alpha)
                    .map(|(q, a)| wrap_pi((q.x - p[0]).atan2(q.y - p[1]) - a - psi)),
            )
        };
        let h = minimize(res, DVector::from_vec(vec![x0, y0]), &[0.1, 0.1], &lm);
        let (x, y) = (h.x[0], h.x[1]);
        let yaw = bearing_cost(&pts, &alpha, x, y).1.to_degrees().rem_euclid(360.0);

        // 2. Height and pitch offset: d·(tan e + δp·sec²e) = Δz − ΔA, linear in (ΔA, δp).
        let mut ground = frame.enu_to_geodetic(&Vector3::new(x, y, 0.0));
        ground.alt = prior.position.alt;
        let cam0 = prior.with_pose(ground, Orientation::new(yaw, prior.orientation.pitch, prior.orientation.roll));
        let (mut ata, mut atb) = (nalgebra::Matrix2::<f64>::zeros(), nalgebra::Vector2::<f64>::zeros());
        let mut single = Vec::new();
        for o in obs {
            let v = cam0.apparent_enu(o.world);
            let r = cam0.pixel_to_enu_dir(o.px);
            let d = v.x.hypot(v.y);
            let e = r.z.atan2(r.x.hypot(r.y));
            let row = nalgebra::Vector2::new(1.0, d / e.cos().powi(2));
            let b = v.z - d * e.tan();
            ata += row * row.transpose();
            atb += row * b;
            single.push(b);
        }
        let (da, dp) = match ata.try_inverse() {
            Some(inv) if ata.determinant().abs() > 1e-9 * ata.norm_squared() => {
                let s = inv * atb;
                (s[0], s[1])
            }
            _ => {
                single.sort_by(f64::total_cmp);
                (single[single.len() / 2], 0.0)
            }
        };
        let (da, dp) = if dp.abs() < 0.3 {
            (da, dp)
        } else {
            single.sort_by(f64::total_cmp);
            (single[single.len() / 2], 0.0)
        };
        let alt0 = prior.position.alt + da;
        let pitch0 = prior.orientation.pitch + dp.to_degrees();

        // 3. Full pixel LM over [x, y, alt, yaw, pitch, roll].
        let camera_at = |p: &DVector<f64>| {
            let mut pos = frame.enu_to_geodetic(&Vector3::new(p[0], p[1], 0.0));
            pos.alt = p[2];
            prior.with_pose(pos, Orientation::new(p[3], p[4], p[5]))
        };
        let res = |p: &DVector<f64>| {
            let cam = camera_at(p);
            let mut r = DVector::zeros(2 * obs.len());
            for (k, o) in obs.iter().enumerate() {
                let (a, b) = cam.project(o.world).map_or((1e4, 1e4), |q| (q[0] - o.px[0], q[1] - o.px[1]));
                r[2 * k] = a;
                r[2 * k + 1] = b;
            }
            r
        };
        let p0 = DVector::from_vec(vec![x, y, alt0, yaw, pitch0, prior.orientation.roll]);
        let out = minimize(res, p0, &[0.05, 0.05, 0.05, 1e-5, 1e-5, 1e-5], &lm);
        let rms = (2.0 * out.cost / (2 * obs.len()) as f64).sqrt();
        if best.as_ref().is_none_or(|b| rms < b.rms_px) {
            let mut cam = camera_at(&out.x);
            cam.orientation.yaw = cam.orientation.yaw.rem_euclid(360.0);
            let cam = cam.with_pose(cam.position, cam.orientation);
            best = Some(Resection { camera: cam, rms_px: rms });
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Intrinsics;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, Peak};

    fn cones(w: usize, h: usize, cones: &[(f64, f64, f64, f64)], base: f32) -> Grid {
        let mut data = vec![base; w * h];
        for (k, v) in data.iter_mut().enumerate() {
            let (x, y) = ((k % w) as f64, (k / w) as f64);
            for &(cx, cy, top, slope) in cones {
                let z = top - slope * (x - cx).hypot(y - cy);
                *v = v.max(z as f32);
            }
        }
        Grid { w, h, data }
    }

    #[test]
    fn two_cones_prominence() {
        // Cones 100 and 80 m high, 20 cells apart, slope 5 m per cell: they meet at 40 m
        // (column 32), so the lower one has prominence 80 − 40 = 40.
        let g = cones(60, 30, &[(20.0, 15.0, 100.0, 5.0), (40.0, 15.0, 80.0, 5.0)], 0.0);
        let s = grid_summits(&g, 10.0);
        assert_eq!(s.len(), 2, "{s:?}");
        let low = s.iter().find(|s| s.col == 40).unwrap();
        assert_eq!((low.row, low.height), (15, 80.0));
        assert!((low.prominence - 40.0).abs() < 1e-3, "{low:?}");
        // The highest summit's key col is the grid edge: its prominence is the lower bound
        // 100 − (highest edge cell).
        let high = s.iter().find(|s| s.col == 20).unwrap();
        assert!(high.prominence > 40.0 && high.prominence <= 100.0, "{high:?}");
        // A higher threshold drops the lower summit.
        assert_eq!(grid_summits(&g, 45.0).len(), 1);
    }

    #[test]
    fn plateau_and_no_data() {
        // A flat-topped block gives one summit, not one per cell; no-data cells are outside.
        let mut g = cones(30, 30, &[], 0.0);
        for r in 10..15 {
            for c in 10..15 {
                g.data[r * 30 + c] = 50.0;
            }
        }
        g.data[0] = f32::NAN;
        let s = grid_summits(&g, 1.0);
        assert_eq!(s.len(), 1, "{s:?}");
        assert_eq!(s[0].prominence, 50.0);
        // A peak beside a no-data hole: its prominence is limited by the hole's rim.
        let mut g = cones(30, 30, &[(15.0, 15.0, 60.0, 4.0)], 0.0);
        g.data[15 * 30 + 18] = f32::NAN;
        let s = grid_summits(&g, 1.0);
        assert_eq!(s.len(), 1);
        assert!(s[0].prominence < 60.0 - 40.0, "{s:?}");
    }

    #[test]
    fn dem_summits_finds_gaussian_peaks() {
        let (lon, lat): (f64, f64) = (8.0, 46.0);
        let km = |dx: f64, dy: f64| {
            (
                lon + dx * 1000.0 / (111_195.0 * lat.to_radians().cos()),
                lat + dy * 1000.0 / 111_195.0,
            )
        };
        let spec = [(3.0, 2.0, 900.0, 700.0), (-4.0, -1.0, 600.0, 500.0), (0.5, -4.0, 300.0, 400.0)];
        let peaks: Vec<Peak> = spec
            .iter()
            .map(|&(dx, dy, height, sigma)| {
                let (plon, plat) = km(dx, dy);
                Peak { lon: plon, lat: plat, height, sigma }
            })
            .collect();
        let t = terrain_from_fn(peaks_fn(500.0, peaks.clone()), 13);
        let s = dem_summits(&t, lon, lat, 8000.0, 250_000, 50.0);
        assert_eq!(s.len(), 3, "{s:?}");
        let frame = EnuFrame::new(LonLatAlt::new(lon, lat, 0.0));
        for p in &peaks {
            let q = s
                .iter()
                .min_by(|a, b| {
                    let da = (a.lon - p.lon).hypot(a.lat - p.lat);
                    let db = (b.lon - p.lon).hypot(b.lat - p.lat);
                    da.total_cmp(&db)
                })
                .unwrap();
            let d = frame.geodetic_to_enu(q.position()) - frame.geodetic_to_enu(LonLatAlt::new(p.lon, p.lat, q.height));
            // Within a finest-zoom pixel (≈ 13 m at z13) and its height.
            assert!(d.x.hypot(d.y) < 15.0, "{q:?} vs {p:?}");
            assert!((q.height - (500.0 + p.height)).abs() < 2.0, "{q:?}");
        }
    }

    #[test]
    fn los_clear_sees_peak_and_hides_behind_hill() {
        let (lon, lat): (f64, f64) = (8.0, 46.0);
        let at = |dx: f64, dy: f64| {
            (
                lon + dx * 1000.0 / (111_195.0 * lat.to_radians().cos()),
                lat + dy * 1000.0 / 111_195.0,
            )
        };
        let (plon, plat) = at(0.0, 10.0);
        let (hlon, hlat) = at(0.0, 5.0);
        let peaks = vec![
            Peak { lon: plon, lat: plat, height: 1000.0, sigma: 800.0 },
            Peak { lon: hlon, lat: hlat, height: 700.0, sigma: 400.0 },
        ];
        let t = terrain_from_fn(peaks_fn(500.0, peaks), 13);
        let summit = Summit { lon: plon, lat: plat, height: 1500.0, prominence: 500.0 };
        // From high above, the peak shows; from the valley floor the hill hides it.
        assert!(los_clear(&t, LonLatAlt::new(lon, lat, 2500.0), 0.13, &summit, 1.0));
        assert!(!los_clear(&t, LonLatAlt::new(lon, lat, 502.0), 0.13, &summit, 1.0));
    }

    #[test]
    fn patch_silhouette_tops_out_at_the_summit() {
        let (lon, lat): (f64, f64) = (8.0, 46.0);
        let plat = lat + 5000.0 / 111_195.0;
        let peaks = vec![Peak { lon, lat: plat, height: 1000.0, sigma: 600.0 }];
        let t = terrain_from_fn(peaks_fn(500.0, peaks), 13);
        // From above the summit its top is the silhouette top. (From below, a rounded top
        // is not: the near flank shows above it, the plan's sliding point.)
        let from = LonLatAlt::new(lon, lat, 1600.0);
        let centre = LonLatAlt::new(lon, plat, 1500.0);
        let az: Vec<f64> = (-40..=40).map(|k| f64::to_radians(k as f64 * 0.5)).collect();
        let s = patch_silhouette(&t, from, 0.13, centre, 1000.0, &az, 10.0);
        // The patch spans ±asin(1/5) ≈ ±11.5°; outside it there is nothing.
        assert!(s[0].is_none() && s[80].is_none());
        assert!(s[40 - 22].is_some() && s[40 + 22].is_some());
        // The top is at the summit's azimuth and elevation angle, and symmetric.
        let top = s.iter().flatten().cloned().fold(f64::NEG_INFINITY, f64::max);
        assert_eq!(s[40], Some(top));
        let want = LocalSphere::new(from, 0.13).elevation_angle(0.0, 5000.0, 1500.0);
        assert!((top - want).abs() < 2e-4, "{top} vs {want}");
        assert!((s[30].unwrap() - s[50].unwrap()).abs() < 1e-4);
    }

    fn test_camera() -> Camera {
        Camera::new(
            LonLatAlt::new(8.0, 46.0, 1800.0),
            Orientation::new(40.0, -3.0, 1.5),
            Intrinsics::pinhole(900.0, 900.0, 512.0, 341.5),
            1024,
            683,
        )
    }

    fn summits_around(cam: &Camera) -> Vec<ControlPoint> {
        let sphere = cam.sphere();
        // (azimuth from camera °, distance km, height m)
        [(20.0, 8.0, 3000.0), (35.0, 25.0, 3600.0), (48.0, 12.0, 2500.0), (60.0, 40.0, 4000.0), (28.0, 4.0, 2300.0)]
            .iter()
            .map(|&(az, d, h)| {
                let (lon, lat) = sphere.destination(f64::to_radians(az), d * 1000.0);
                let world = LonLatAlt::new(lon, lat, h);
                ControlPoint { px: cam.project(world).unwrap(), world }
            })
            .collect()
    }

    #[test]
    fn resect_recovers_pose_from_offset_prior() {
        let truth = test_camera();
        let obs = summits_around(&truth);
        for o in &obs {
            assert!(truth.in_frame(o.px), "{o:?}");
        }
        // Prior 800 m away, 1.6 m above a 500 m floor, yaw 12° and pitch 3° off.
        let frame = EnuFrame::new(truth.position);
        let mut p = frame.enu_to_geodetic(&Vector3::new(-560.0, 570.0, 0.0));
        p.alt = 501.6;
        let prior = truth.with_pose(p, Orientation::new(52.0, 0.0, 0.0));
        let r = resect(&prior, &obs, &ResectOptions::default()).expect("solves");
        let d = frame.geodetic_to_enu(r.camera.position);
        assert!(d.x.hypot(d.y) < 0.5, "horizontal {d:?}");
        assert!((r.camera.position.alt - truth.position.alt).abs() < 0.5, "{:?}", r.camera.position);
        assert!(wrap_pi((r.camera.orientation.yaw - 40.0).to_radians()).abs() < 1e-4);
        assert!((r.camera.orientation.pitch + 3.0).abs() < 1e-3);
        assert!((r.camera.orientation.roll - 1.5).abs() < 1e-3);
        assert!(r.rms_px < 1e-3, "{}", r.rms_px);
        // Fewer than three points: no answer.
        assert!(resect(&prior, &obs[..2], &ResectOptions::default()).is_none());
    }
}
