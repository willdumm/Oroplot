//! Fast sampling along a fixed azimuth from a viewpoint.
//!
//! Horizon rendering and ray casting take thousands of samples per azimuth,
//! so everything that depends only on the azimuth is precomputed, and the
//! small central angles (< 0.05 rad within ~300 km) use short series instead
//! of trigonometric calls.

use crate::tile::pixel_size;
use crate::{Sampler, Terrain};
use geo_util::LocalSphere;
use std::f64::consts::PI;

/// (sin x, cos x) for |x| < 0.05 by Taylor series (error < 1e-14), else exact.
#[inline]
fn sin_cos_small(x: f64) -> (f64, f64) {
    if x.abs() > 0.05 {
        return x.sin_cos();
    }
    let x2 = x * x;
    (
        x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0)),
        1.0 - x2 / 2.0 * (1.0 - x2 / 12.0 * (1.0 - x2 / 30.0)),
    )
}

#[derive(Debug, Clone, Copy)]
pub struct Track {
    sin_lat: f64,
    cos_lat: f64,
    lon: f64,
    sin_az: f64,
    cos_az: f64,
    lat: f64,
    /// 1 / prime-vertical radius N, and N / meridional radius M.
    inv_n: f64,
    n_over_m: f64,
    inv_eff_radius: f64,
    eff_radius: f64,
    origin_alt: f64,
    /// Zoom-0 pixel size divided by the LOD angle: z(d) = ceil(log2(zoom_scale / d)).
    zoom_scale: f64,
    min_zoom: u8,
    max_zoom: u8,
}

impl Track {
    pub fn new(terrain: &Terrain, sphere: &LocalSphere, azimuth: f64) -> Self {
        let lat = sphere.origin.lat.to_radians();
        let eff_radius = sphere.effective_radius(azimuth);
        Self {
            sin_lat: lat.sin(),
            cos_lat: lat.cos(),
            lon: sphere.origin.lon.to_radians(),
            sin_az: azimuth.sin(),
            cos_az: azimuth.cos(),
            lat,
            inv_n: 1.0 / geo_util::prime_vertical_radius(lat),
            n_over_m: geo_util::prime_vertical_radius(lat) / geo_util::meridional_radius(lat),
            inv_eff_radius: 1.0 / eff_radius,
            eff_radius,
            origin_alt: sphere.origin.alt,
            zoom_scale: pixel_size(sphere.origin.lat, 0, terrain.tile_size) / terrain.lod.angle,
            min_zoom: terrain.min_zoom,
            max_zoom: terrain.lod.max_zoom.min(terrain.max_zoom),
        }
    }

    /// Web Mercator (x, y) at zoom 0 of the point at ground distance `d`.
    #[inline]
    pub fn mercator(&self, d: f64) -> (f64, f64) {
        // Same construction as `LocalSphere::destination`.
        let (sd, cd) = sin_cos_small(d * self.inv_n);
        let sin_lat_s = (self.sin_lat * cd + self.cos_lat * sd * self.cos_az).clamp(-1.0, 1.0);
        let dlat = (sin_lat_s.asin() - self.lat) * self.n_over_m;
        let (sl, cl) = sin_cos_small(dlat);
        let sin_lat2 = (self.sin_lat * cl + self.cos_lat * sl).clamp(-0.999_999_999, 0.999_999_999);
        let dlon = (self.sin_az * sd * self.cos_lat).atan2(cd - self.sin_lat * sin_lat_s);
        let x = ((self.lon + dlon) / (2.0 * PI) + 0.5).rem_euclid(1.0);
        let y = 0.5 - ((1.0 + sin_lat2) / (1.0 - sin_lat2)).ln() / (4.0 * PI);
        (x, y)
    }

    /// Lon/lat in degrees of the point at ground distance `d`.
    pub fn lon_lat(&self, d: f64) -> (f64, f64) {
        let (x, y) = self.mercator(d);
        (
            crate::tile::mercator_to_lon(x),
            crate::tile::mercator_to_lat(y),
        )
    }

    #[inline]
    pub fn zoom(&self, d: f64) -> u8 {
        (self.zoom_scale / d.max(1.0))
            .log2()
            .ceil()
            .clamp(self.min_zoom as f64, self.max_zoom as f64) as u8
    }

    /// Terrain height at ground distance `d`, with level of detail by distance.
    #[inline]
    pub fn elevation(&self, s: &mut Sampler<'_>, d: f64) -> Option<f64> {
        let (x, y) = self.mercator(d);
        s.elevation_mercator(x, y, self.zoom(d))
    }

    /// tan of the apparent elevation angle of height `h` at ground distance
    /// `d` (monotone in the angle, so it can be compared without `atan`).
    #[inline]
    pub fn tan_elevation(&self, d: f64, h: f64) -> f64 {
        self.tan_elevation_from(self.arc(d), h, self.origin_alt)
    }

    /// (sin, cos) of the central angle (effective radius) at ground distance `d`.
    #[inline]
    pub fn arc(&self, d: f64) -> (f64, f64) {
        sin_cos_small(d * self.inv_eff_radius)
    }

    /// [`Self::tan_elevation`] from a viewpoint `origin_alt` m high on the same vertical,
    /// given [`Self::arc`] at the distance: one sample, several viewpoint heights.
    #[inline]
    pub fn tan_elevation_from(&self, (sa, ca): (f64, f64), h: f64, origin_alt: f64) -> f64 {
        (ca - (self.eff_radius + origin_alt) / (self.eff_radius + h)) / sa
    }

    /// Effective earth radius along this azimuth (m).
    pub fn effective_radius(&self) -> f64 {
        self.eff_radius
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::terrain_from_fn;
    use geo_util::LonLatAlt;

    #[test]
    fn series_matches_libm() {
        for x in [-0.049, -0.01, 0.0, 1e-6, 0.02, 0.0499, 0.3] {
            let (s, c) = sin_cos_small(x);
            assert!(
                (s - x.sin()).abs() < 1e-12 && (c - x.cos()).abs() < 1e-12,
                "{x}"
            );
        }
    }

    #[test]
    fn track_matches_sphere_and_sampler() {
        let t = terrain_from_fn(
            |lon, lat| (1000.0 + 300.0 * (lon * 7.0).sin() + 200.0 * (lat * 5.0).cos()) as f32,
            14,
        );
        let sphere = LocalSphere::with_default_refraction(LonLatAlt::new(8.0, 46.0, 1200.0));
        let mut s = t.sampler();
        for az in [0.0, 0.7, 2.5, 4.0, 6.0] {
            let tr = Track::new(&t, &sphere, az);
            for d in [5.0, 800.0, 12_000.0, 90_000.0] {
                let (lon, lat) = sphere.destination(az, d);
                let (tl, tt) = tr.lon_lat(d);
                assert!(
                    (lon - tl).abs() < 1e-9 && (lat - tt).abs() < 1e-9,
                    "{az} {d}"
                );
                assert_eq!(tr.zoom(d), t.zoom_for_distance(46.0, d));
                let h = s.elevation_at_zoom(lon, lat, tr.zoom(d)).unwrap();
                assert!((tr.elevation(&mut s, d).unwrap() - h).abs() < 1e-6);
                let el = sphere.elevation_angle(az, d, h);
                assert!((tr.tan_elevation(d, h).atan() - el).abs() < 1e-12);
            }
        }
    }
}
