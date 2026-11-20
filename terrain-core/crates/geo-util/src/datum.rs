//! Vertical datums and geoid models.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum VerticalDatum {
    /// Height above mean sea level / the geoid (what the DEM uses).
    #[default]
    Orthometric,
    /// Height above the WGS84 ellipsoid (e.g. iOS `ellipsoidalAltitude`).
    Ellipsoidal,
}

/// Geoid undulation N (ellipsoidal minus orthometric height), in metres.
pub trait GeoidModel: Send + Sync {
    fn undulation(&self, lon: f64, lat: f64) -> f64;

    fn to_orthometric(&self, lon: f64, lat: f64, alt: f64, datum: VerticalDatum) -> f64 {
        match datum {
            VerticalDatum::Orthometric => alt,
            VerticalDatum::Ellipsoidal => alt - self.undulation(lon, lat),
        }
    }
}

/// Treats the geoid as the ellipsoid. Used until an EGM2008 grid is bundled;
/// ellipsoidal input altitudes will then be off by up to ~±100 m.
#[derive(Debug, Clone, Copy, Default)]
pub struct ZeroGeoid;

impl GeoidModel for ZeroGeoid {
    fn undulation(&self, _lon: f64, _lat: f64) -> f64 {
        0.0
    }
}

/// A global regular lat/lon grid of undulations, bilinearly interpolated.
/// Rows run from `lat0` northwards in steps of `step` degrees; columns from
/// lon -180 eastwards, wrapping at the antimeridian.
#[derive(Debug, Clone)]
pub struct GridGeoid {
    lat0: f64,
    step: f64,
    rows: usize,
    cols: usize,
    data: Vec<f32>,
}

impl GridGeoid {
    pub fn new(lat0: f64, step: f64, rows: usize, cols: usize, data: Vec<f32>) -> Option<Self> {
        (rows >= 2 && cols >= 2 && data.len() == rows * cols && step > 0.0).then_some(Self {
            lat0,
            step,
            rows,
            cols,
            data,
        })
    }
}

impl GeoidModel for GridGeoid {
    fn undulation(&self, lon: f64, lat: f64) -> f64 {
        let fy = ((lat - self.lat0) / self.step).clamp(0.0, (self.rows - 1) as f64);
        let fx = (lon + 180.0).rem_euclid(360.0) / self.step;
        let (y0, x0) = (fy.floor() as usize, fx.floor() as usize);
        let y1 = (y0 + 1).min(self.rows - 1);
        let (x0, x1) = (x0 % self.cols, (x0 + 1) % self.cols);
        let (ty, tx) = (fy - fy.floor(), fx - fx.floor());
        let at = |y: usize, x: usize| self.data[y * self.cols + x] as f64;
        let top = at(y0, x0) * (1.0 - tx) + at(y0, x1) * tx;
        let bot = at(y1, x0) * (1.0 - tx) + at(y1, x1) * tx;
        top * (1.0 - ty) + bot * ty
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn grid_interpolates_and_wraps() {
        // 3 rows (lat -90, 0, 90) × 4 cols (lon -180, -90, 0, 90) at 90° spacing.
        let data = vec![
            0.0, 0.0, 0.0, 0.0, 10.0, 20.0, 30.0, 40.0, 0.0, 0.0, 0.0, 0.0,
        ];
        let g = GridGeoid::new(-90.0, 90.0, 3, 4, data).unwrap();
        assert_abs_diff_eq!(g.undulation(-90.0, 0.0), 20.0, epsilon = 1e-9);
        assert_abs_diff_eq!(g.undulation(-45.0, 0.0), 25.0, epsilon = 1e-9);
        assert_abs_diff_eq!(g.undulation(135.0, 0.0), 25.0, epsilon = 1e-9); // wraps 40→10
        assert_abs_diff_eq!(g.undulation(0.0, 45.0), 15.0, epsilon = 1e-9);
        assert_abs_diff_eq!(
            g.to_orthometric(0.0, 0.0, 100.0, VerticalDatum::Ellipsoidal),
            70.0,
            epsilon = 1e-9
        );
    }
}
