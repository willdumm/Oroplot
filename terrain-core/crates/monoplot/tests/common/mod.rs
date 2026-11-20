#![allow(dead_code)]

use geo_util::LonLatAlt;
use monoplot::{Camera, Intrinsics, Orientation};
use std::sync::{Arc, OnceLock};
use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};
use terrain::Terrain;

pub const LON: f64 = 8.0;
pub const LAT: f64 = 46.0;
pub const BASE: f64 = 500.0;
pub const W: u32 = 1600;
pub const H: u32 = 1200;

/// Shared synthetic mountain range (tile cache is reused across tests).
pub fn range() -> Arc<Terrain> {
    static T: OnceLock<Arc<Terrain>> = OnceLock::new();
    T.get_or_init(|| Arc::new(terrain_from_fn(peaks_fn(BASE, test_range(LON, LAT)), 15)))
        .clone()
}

pub fn intrinsics() -> Intrinsics {
    Intrinsics::pinhole(1400.0, 1400.0, W as f64 / 2.0, H as f64 / 2.0)
}

/// Ground-truth camera standing on the terrain at the range centre.
pub fn true_camera(terrain: &Terrain, yaw: f64, pitch: f64, roll: f64) -> Camera {
    let alt = terrain.elevation(LON, LAT).unwrap() + 1.6;
    Camera::new(
        LonLatAlt::new(LON, LAT, alt),
        Orientation::new(yaw, pitch, roll),
        intrinsics(),
        W,
        H,
    )
}

pub fn angle_diff(a: f64, b: f64) -> f64 {
    ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs()
}
