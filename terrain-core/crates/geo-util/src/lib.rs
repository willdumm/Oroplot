//! Geodesy helpers shared by the terrain and monoplot crates.
//!
//! Height convention: every height inside the engine is a DEM (orthometric)
//! height. ECEF coordinates are computed by treating that height as if it were
//! ellipsoidal. The geoid undulation varies by well under a metre per kilometre,
//! so this only shifts the whole scene by a near-constant vertical offset and
//! leaves relative geometry intact. Input altitudes given relative to the
//! ellipsoid are converted to orthometric with a [`GeoidModel`] at the boundary.

pub mod datum;
mod hypot;
pub mod sphere;

pub use hypot::hypot;
#[cfg(feature = "egm2008")]
pub use datum::egm2008;
pub use datum::{GeoidModel, GridGeoid, VerticalDatum, ZeroGeoid};
pub use sphere::LocalSphere;

use nalgebra::{Matrix3, Vector3};
use serde::{Deserialize, Serialize};

/// WGS84 semi-major axis (m).
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS84 flattening.
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// WGS84 first eccentricity squared.
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
/// Default atmospheric refraction coefficient.
pub const DEFAULT_REFRACTION_K: f64 = 0.13;

/// Longitude/latitude in degrees with a height in metres.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LonLatAlt {
    pub lon: f64,
    pub lat: f64,
    pub alt: f64,
}

impl LonLatAlt {
    pub fn new(lon: f64, lat: f64, alt: f64) -> Self {
        Self { lon, lat, alt }
    }
}

/// Prime-vertical radius of curvature N at a geodetic latitude (radians).
pub fn prime_vertical_radius(lat: f64) -> f64 {
    WGS84_A / (1.0 - WGS84_E2 * lat.sin().powi(2)).sqrt()
}

/// Meridional radius of curvature M at a geodetic latitude (radians).
pub fn meridional_radius(lat: f64) -> f64 {
    WGS84_A * (1.0 - WGS84_E2) / (1.0 - WGS84_E2 * lat.sin().powi(2)).powf(1.5)
}

/// Normal-section radius of curvature in direction `azimuth` (radians, clockwise
/// from north), by Euler's formula.
pub fn azimuth_radius(lat: f64, azimuth: f64) -> f64 {
    let m = meridional_radius(lat);
    let n = prime_vertical_radius(lat);
    1.0 / (azimuth.cos().powi(2) / m + azimuth.sin().powi(2) / n)
}

pub fn geodetic_to_ecef(p: LonLatAlt) -> Vector3<f64> {
    let (lat, lon) = (p.lat.to_radians(), p.lon.to_radians());
    let n = prime_vertical_radius(lat);
    Vector3::new(
        (n + p.alt) * lat.cos() * lon.cos(),
        (n + p.alt) * lat.cos() * lon.sin(),
        (n * (1.0 - WGS84_E2) + p.alt) * lat.sin(),
    )
}

/// ECEF to geodetic (Bowring's method with a few fixed-point iterations; sub-mm
/// for terrestrial heights).
pub fn ecef_to_geodetic(v: &Vector3<f64>) -> LonLatAlt {
    let p = (v.x * v.x + v.y * v.y).sqrt();
    let lon = v.y.atan2(v.x);
    let mut lat = v.z.atan2(p * (1.0 - WGS84_E2));
    let mut alt = 0.0;
    for _ in 0..5 {
        let n = prime_vertical_radius(lat);
        alt = p / lat.cos() - n;
        lat = v.z.atan2(p * (1.0 - WGS84_E2 * n / (n + alt)));
    }
    LonLatAlt::new(lon.to_degrees(), lat.to_degrees(), alt)
}

/// Rotation whose rows are the east, north and up unit vectors at (lon, lat):
/// `enu = R * (ecef - origin)`.
pub fn enu_from_ecef_rotation(lon_deg: f64, lat_deg: f64) -> Matrix3<f64> {
    let (lat, lon) = (lat_deg.to_radians(), lon_deg.to_radians());
    let (sl, cl) = lat.sin_cos();
    let (so, co) = lon.sin_cos();
    Matrix3::new(
        -so,
        co,
        0.0, //
        -sl * co,
        -sl * so,
        cl, //
        cl * co,
        cl * so,
        sl,
    )
}

/// A local east-north-up frame anchored at a geodetic origin.
#[derive(Debug, Clone, Copy)]
pub struct EnuFrame {
    pub origin: LonLatAlt,
    pub origin_ecef: Vector3<f64>,
    /// ENU-from-ECEF rotation.
    pub rot: Matrix3<f64>,
}

impl EnuFrame {
    pub fn new(origin: LonLatAlt) -> Self {
        Self {
            origin,
            origin_ecef: geodetic_to_ecef(origin),
            rot: enu_from_ecef_rotation(origin.lon, origin.lat),
        }
    }

    pub fn ecef_to_enu(&self, ecef: &Vector3<f64>) -> Vector3<f64> {
        self.rot * (ecef - self.origin_ecef)
    }

    pub fn enu_to_ecef(&self, enu: &Vector3<f64>) -> Vector3<f64> {
        self.rot.transpose() * enu + self.origin_ecef
    }

    pub fn geodetic_to_enu(&self, p: LonLatAlt) -> Vector3<f64> {
        self.ecef_to_enu(&geodetic_to_ecef(p))
    }

    pub fn enu_to_geodetic(&self, enu: &Vector3<f64>) -> LonLatAlt {
        ecef_to_geodetic(&self.enu_to_ecef(enu))
    }
}

/// Apparent lift of a target at ground distance `d` due to refraction with
/// coefficient `k`: light bends along an arc of radius R/k, so distant terrain
/// appears raised by k·d²/(2R).
pub fn refraction_lift(d: f64, radius: f64, k: f64) -> f64 {
    k * d * d / (2.0 * radius)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn ecef_round_trip() {
        for &(lon, lat, alt) in &[
            (7.6586, 45.9763, 4478.0),
            (-105.6, 40.25, 4345.0),
            (0.0, 0.0, 0.0),
            (179.9, -89.0, -50.0),
        ] {
            let p = LonLatAlt::new(lon, lat, alt);
            let q = ecef_to_geodetic(&geodetic_to_ecef(p));
            assert_abs_diff_eq!(q.lon, lon, epsilon = 1e-9);
            assert_abs_diff_eq!(q.lat, lat, epsilon = 1e-9);
            assert_abs_diff_eq!(q.alt, alt, epsilon = 1e-4);
        }
    }

    #[test]
    fn ecef_known_values() {
        let v = geodetic_to_ecef(LonLatAlt::new(0.0, 0.0, 0.0));
        assert_abs_diff_eq!(v.x, WGS84_A, epsilon = 1e-6);
        let v = geodetic_to_ecef(LonLatAlt::new(0.0, 90.0, 0.0));
        assert_abs_diff_eq!(v.z, 6_356_752.314_245, epsilon = 1e-3);
    }

    #[test]
    fn enu_axes() {
        let f = EnuFrame::new(LonLatAlt::new(8.0, 46.0, 1000.0));
        // A point 100 m higher on the same vertical is straight up.
        let up = f.geodetic_to_enu(LonLatAlt::new(8.0, 46.0, 1100.0));
        assert_abs_diff_eq!(up, Vector3::new(0.0, 0.0, 100.0), epsilon = 1e-6);
        // A point slightly north has positive north and ~zero east.
        let n = f.geodetic_to_enu(LonLatAlt::new(8.0, 46.001, 1000.0));
        assert!(n.y > 110.0 && n.y < 112.0, "{n}");
        assert_abs_diff_eq!(n.x, 0.0, epsilon = 1e-6);
        let e = f.geodetic_to_enu(LonLatAlt::new(8.001, 46.0, 1000.0));
        assert!(e.x > 77.0 && e.x < 78.0, "{e}");
        let rt = f.enu_to_geodetic(&Vector3::new(1234.0, -567.0, 89.0));
        assert_abs_diff_eq!(
            f.geodetic_to_enu(rt),
            Vector3::new(1234.0, -567.0, 89.0),
            epsilon = 1e-5
        );
    }

    #[test]
    fn radii_of_curvature() {
        let lat = 46f64.to_radians();
        let m = meridional_radius(lat);
        let n = prime_vertical_radius(lat);
        assert!(m < n);
        assert_abs_diff_eq!(azimuth_radius(lat, 0.0), m, epsilon = 1e-6);
        assert_abs_diff_eq!(
            azimuth_radius(lat, std::f64::consts::FRAC_PI_2),
            n,
            epsilon = 1e-6
        );
    }

    #[test]
    fn curvature_drop_matches_ellipsoid() {
        // The ENU "up" coordinate of a sea-level point 50 km away should equal
        // the spherical drop with the normal-section radius, to centimetres.
        let o = LonLatAlt::new(8.0, 46.0, 0.0);
        let f = EnuFrame::new(o);
        for az_deg in [0.0f64, 37.0, 90.0, 200.0, 300.0] {
            let s = LocalSphere::new(o, 0.0);
            let (lon, lat) = s.destination(az_deg.to_radians(), 50_000.0);
            let enu = f.geodetic_to_enu(LonLatAlt::new(lon, lat, 0.0));
            let d = (enu.x * enu.x + enu.y * enu.y).sqrt();
            let r = azimuth_radius(o.lat.to_radians(), az_deg.to_radians());
            let expected_up = -d * d / (2.0 * r);
            assert!(
                (enu.z - expected_up).abs() < 1.0,
                "az {az_deg}: {} vs {}",
                enu.z,
                expected_up
            );
            assert!((d - 50_000.0).abs() < 5.0, "az {az_deg}: d = {d}");
            let az = enu.x.atan2(enu.y).to_degrees();
            let err = ((az - az_deg + 180.0).rem_euclid(360.0) - 180.0).abs();
            // Residual second-order skew is ~1e-5 rad (< 1 m laterally) at 50 km.
            assert!(err < 2e-3, "az {az_deg}: ENU azimuth {az}");
        }
    }
}
