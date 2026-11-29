//! Lakes as pose constraints (experiment, docs/experiments/autocp2.md).
//!
//! A lake is a DEM region of constant height whose shoreline is usually crisp in a photo.
//! Given a water mask in the image (a segmentation; in the experiment the GeoPose3K OSM
//! label map, i.e. an oracle) and the lake's shoreline in the world (DEM points at the lake
//! level), the shoreline gives control points at a known height. Without known
//! correspondences they come from an ICP-style loop: project the world shoreline at the
//! current estimate, pair each image shoreline pixel with the nearest projected point,
//! solve, repeat ([`shoreline_control_points`]).

use crate::solve::ControlPoint;
use crate::Camera;
use geo_util::LonLatAlt;

/// The dominant flat level among `heights`: the centre (mean) of the window of width
/// `2 · tol` holding the most heights, and that count. `None` if `heights` is empty.
pub fn flat_level(heights: &[f64], tol: f64) -> Option<(f64, usize)> {
    let mut h: Vec<f64> = heights.iter().copied().filter(|v| v.is_finite()).collect();
    if h.is_empty() {
        return None;
    }
    h.sort_by(f64::total_cmp);
    let (mut best, mut j) = ((0usize, 0usize), 0usize);
    for i in 0..h.len() {
        while h[i] - h[j] > 2.0 * tol {
            j += 1;
        }
        if i + 1 - j > best.1 - best.0 {
            best = (j, i + 1);
        }
    }
    let w = &h[best.0..best.1];
    Some((w.iter().sum::<f64>() / w.len() as f64, w.len()))
}

/// Pixels of `mask` (row-major `width × height`) with a 4-neighbour outside the mask,
/// excluding the image border (where the mask is cut by the frame, not by a shore).
pub fn mask_boundary(mask: &[bool], width: usize, height: usize) -> Vec<[usize; 2]> {
    assert_eq!(mask.len(), width * height);
    let mut out = Vec::new();
    for y in 1..height.saturating_sub(1) {
        for x in 1..width.saturating_sub(1) {
            let i = y * width + x;
            if mask[i] && (!mask[i - 1] || !mask[i + 1] || !mask[i - width] || !mask[i + width]) {
                out.push([x, y]);
            }
        }
    }
    out
}

/// Shoreline control points without known correspondences: each image shoreline pixel is
/// paired with the nearest projection (at `cam`) of a world shoreline point, if it lies
/// within `max_px`. Pixels are subsampled to at most `max_points`, evenly along the list.
pub fn shoreline_control_points(
    cam: &Camera,
    shore_px: &[[f64; 2]],
    shore_world: &[LonLatAlt],
    max_px: f64,
    max_points: usize,
) -> Vec<ControlPoint> {
    let proj: Vec<([f64; 2], LonLatAlt)> = shore_world
        .iter()
        .filter_map(|w| cam.project(*w).map(|p| (p, *w)))
        .collect();
    if proj.is_empty() || shore_px.is_empty() || max_points == 0 {
        return Vec::new();
    }
    let step = (shore_px.len() as f64 / max_points as f64).max(1.0);
    let mut out = Vec::new();
    let mut k = 0.0;
    while (k as usize) < shore_px.len() {
        let q = shore_px[k as usize];
        k += step;
        let (mut best, mut bd) = (None, max_px * max_px);
        for (p, w) in &proj {
            let d = (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2);
            if d < bd {
                bd = d;
                best = Some(*w);
            }
        }
        if let Some(w) = best {
            out.push(ControlPoint { map_sigma_m: 0.0, px: q, world: w });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Intrinsics, Orientation};

    #[test]
    fn flat_level_finds_the_dense_cluster() {
        let mut h = vec![372.1, 372.3, 371.9, 372.0, 372.2, 372.4];
        h.extend([380.0, 395.5, 410.0, f64::NAN]);
        let (lvl, n) = flat_level(&h, 0.5).unwrap();
        assert_eq!(n, 6);
        assert!((lvl - 372.15).abs() < 1e-9, "{lvl}");
        assert!(flat_level(&[], 1.0).is_none());
    }

    #[test]
    fn boundary_of_a_square_skips_the_frame() {
        let (w, h) = (8, 6);
        // Square at x 2..5, y 1..4, plus a strip touching the left border at y 5.
        let mask: Vec<bool> = (0..w * h)
            .map(|i| {
                let (x, y) = (i % w, i / w);
                ((2..5).contains(&x) && (1..4).contains(&y)) || (y == 5 && x < 3)
            })
            .collect();
        let b = mask_boundary(&mask, w, h);
        // 3×3 square: all but its centre (3, 2); the strip is on the frame.
        assert_eq!(b.len(), 8);
        assert!(!b.contains(&[3, 2]));
    }

    #[test]
    fn shoreline_points_pair_with_nearest_projection() {
        let cam = Camera::new(
            LonLatAlt::new(8.0, 46.0, 1000.0),
            Orientation::new(0.0, -5.0, 0.0),
            Intrinsics::pinhole(500.0, 500.0, 320.0, 240.0),
            640,
            480,
        );
        // A shore line 2 km north at 900 m, points every 20 m east-west.
        let world: Vec<LonLatAlt> = (-20..=20)
            .map(|k| cam.frame().enu_to_geodetic(&nalgebra::Vector3::new(20.0 * k as f64, 2000.0, -100.0)))
            .collect();
        let px: Vec<[f64; 2]> = world.iter().map(|w| cam.project(*w).unwrap()).collect();
        // Image shore = projections shifted 1 px down: each pairs with its own world point.
        let shifted: Vec<[f64; 2]> = px.iter().map(|p| [p[0], p[1] + 1.0]).collect();
        let cps = shoreline_control_points(&cam, &shifted, &world, 10.0, 100);
        assert_eq!(cps.len(), world.len());
        for (c, w) in cps.iter().zip(&world) {
            assert!((c.world.lon - w.lon).abs() < 1e-12 && (c.world.lat - w.lat).abs() < 1e-12);
        }
        // Too far: no pairs; and the subsampling cap holds.
        assert!(shoreline_control_points(&cam, &[[5.0, 5.0]], &world, 10.0, 100).is_empty());
        assert_eq!(shoreline_control_points(&cam, &shifted, &world, 10.0, 10).len(), 10);
    }
}
