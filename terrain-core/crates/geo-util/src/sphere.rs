//! Local spherical Earth model centred on a viewpoint.
//!
//! Along each azimuth the ellipsoid is replaced by its osculating sphere (the
//! normal-section radius of curvature at the viewpoint). Refraction is folded
//! in by enlarging that radius to R/(1-k), so light travels in straight lines.
//! Within ~100 km this matches exact ENU geometry to well under a metre of
//! height, while avoiding ECEF/geodetic conversions inside marching loops.

use crate::{
    azimuth_radius, meridional_radius, prime_vertical_radius, LonLatAlt, DEFAULT_REFRACTION_K,
};

#[derive(Debug, Clone, Copy)]
pub struct LocalSphere {
    pub origin: LonLatAlt,
    /// Refraction coefficient k.
    pub k: f64,
}

impl LocalSphere {
    pub fn new(origin: LonLatAlt, k: f64) -> Self {
        Self { origin, k }
    }

    pub fn with_default_refraction(origin: LonLatAlt) -> Self {
        Self::new(origin, DEFAULT_REFRACTION_K)
    }

    /// Geometric radius of curvature towards `azimuth` (radians, clockwise from north).
    pub fn radius(&self, azimuth: f64) -> f64 {
        azimuth_radius(self.origin.lat.to_radians(), azimuth)
    }

    /// Effective radius including refraction.
    pub fn effective_radius(&self, azimuth: f64) -> f64 {
        self.radius(azimuth) / (1.0 - self.k)
    }

    /// Lon/lat (degrees) of the point at ground distance `d` (m) along `azimuth`.
    ///
    /// Great-circle destination on the prime-vertical sphere (radius N, right
    /// for east-west distances), with the latitude change rescaled by N/M so
    /// north-south distances use the meridional radius. This keeps the
    /// azimuth consistent with exact ENU geometry; a single radius would skew
    /// it by up to (N−M)/M ≈ 0.5%.
    pub fn destination(&self, azimuth: f64, d: f64) -> (f64, f64) {
        let lat1 = self.origin.lat.to_radians();
        let lon1 = self.origin.lon.to_radians();
        let n = prime_vertical_radius(lat1);
        let (sd, cd) = (d / n).sin_cos();
        let (sl, cl) = lat1.sin_cos();
        let sin_lat_s = (sl * cd + cl * sd * azimuth.cos()).clamp(-1.0, 1.0);
        let lat2 = lat1 + (sin_lat_s.asin() - lat1) * n / meridional_radius(lat1);
        let lon2 = lon1 + (azimuth.sin() * sd * cl).atan2(cd - sl * sin_lat_s);
        let mut lon = lon2.to_degrees();
        if lon > 180.0 {
            lon -= 360.0;
        } else if lon < -180.0 {
            lon += 360.0;
        }
        (lon, lat2.to_degrees())
    }

    /// Apparent elevation angle (radians) of a point at ground distance `d` and
    /// height `h`, seen from the origin.
    pub fn elevation_angle(&self, azimuth: f64, d: f64, h: f64) -> f64 {
        let re = self.effective_radius(azimuth);
        let a = d / re;
        let (sa, ca) = a.sin_cos();
        ((re + h) * ca - (re + self.origin.alt)).atan2((re + h) * sa)
    }

    /// Height of a ray leaving the origin at elevation angle `el` when it is
    /// above ground distance `d`. Returns `None` once the ray has turned
    /// "past vertical" relative to the curved surface (el + d/R ≥ 90°).
    pub fn ray_height(&self, azimuth: f64, el: f64, d: f64) -> Option<f64> {
        let re = self.effective_radius(azimuth);
        let a = d / re;
        let c = (el + a).cos();
        (c > 1e-9).then(|| (re + self.origin.alt) * el.cos() / c - re)
    }

    /// Straight-line (slant) distance from the origin to the ray point above
    /// ground distance `d`.
    pub fn ray_slant_distance(&self, azimuth: f64, el: f64, d: f64) -> Option<f64> {
        let re = self.effective_radius(azimuth);
        let a = d / re;
        let c = (el + a).cos();
        (c > 1e-9).then(|| (re + self.origin.alt) * a.sin() / c)
    }

    /// Ground distance below the ray point at slant distance `t`.
    pub fn ground_distance_at_slant(&self, azimuth: f64, el: f64, t: f64) -> f64 {
        let re = self.effective_radius(azimuth);
        let r0 = re + self.origin.alt;
        re * (t * el.cos()).atan2(r0 + t * el.sin())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn ray_and_elevation_angle_agree() {
        let s = LocalSphere::new(LonLatAlt::new(8.0, 46.0, 2000.0), 0.13);
        let az = 1.0;
        for &(d, h) in &[(500.0, 2100.0), (20_000.0, 3500.0), (90_000.0, 1500.0)] {
            let el = s.elevation_angle(az, d, h);
            assert_abs_diff_eq!(s.ray_height(az, el, d).unwrap(), h, epsilon = 1e-6);
        }
    }

    #[test]
    fn horizontal_ray_rises_by_curvature() {
        let s = LocalSphere::new(LonLatAlt::new(0.0, 45.0, 0.0), 0.0);
        let d = 10_000.0;
        let r = s.radius(0.3);
        assert_abs_diff_eq!(
            s.ray_height(0.3, 0.0, d).unwrap(),
            d * d / (2.0 * r),
            epsilon = 0.05
        );
        let with_k = LocalSphere::new(s.origin, 0.13);
        assert_abs_diff_eq!(
            with_k.ray_height(0.3, 0.0, d).unwrap(),
            0.87 * d * d / (2.0 * r),
            epsilon = 0.05
        );
    }

    #[test]
    fn slant_and_ground_distance_invert() {
        let s = LocalSphere::with_default_refraction(LonLatAlt::new(0.0, 45.0, 1000.0));
        let (az, el) = (2.0, -0.05);
        let t = s.ray_slant_distance(az, el, 7000.0).unwrap();
        assert_abs_diff_eq!(
            s.ground_distance_at_slant(az, el, t),
            7000.0,
            epsilon = 1e-6
        );
    }

    #[test]
    fn destination_wraps_antimeridian() {
        let s = LocalSphere::new(LonLatAlt::new(179.99, 0.0, 0.0), 0.0);
        let (lon, lat) = s.destination(std::f64::consts::FRAC_PI_2, 5000.0);
        assert!(lon < -179.9, "{lon}");
        assert_abs_diff_eq!(lat, 0.0, epsilon = 1e-9);
    }
}
