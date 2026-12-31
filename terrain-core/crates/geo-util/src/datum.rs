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

/// Treats the geoid as the ellipsoid, for input altitudes that are all orthometric;
/// ellipsoidal ones would be off by up to ~±100 m.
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

/// EGM2008 every half degree: 0.22 m (RMS) from the 5' grid, 6.5 m at worst, over 2 m off on
/// 0.07% of the Earth (`data/make-geoid.mjs`).
#[cfg(feature = "egm2008")]
pub fn egm2008() -> &'static GridGeoid {
    static GRID: std::sync::OnceLock<GridGeoid> = std::sync::OnceLock::new();
    GRID.get_or_init(|| {
        let centimetres = include_bytes!("../data/egm2008-30min.i16");
        let data = centimetres
            .chunks_exact(2)
            .map(|b| f32::from(i16::from_le_bytes([b[0], b[1]])) / 100.0)
            .collect();
        GridGeoid::new(-90.0, 0.5, 361, 720, data).expect("the bundled grid has its size")
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[cfg(feature = "egm2008")]
    #[test]
    fn egm2008_matches_the_fine_grid() {
        // From the 5' grid. The low south of Sri Lanka is the lowest of all.
        for (lon, lat, want) in [
            (-152.92, 57.745, 13.03),
            (7.749, 46.021, 54.65),
            (78.7, 4.7, -106.87),
            (179.9, -16.3, 51.81),
        ] {
            assert_abs_diff_eq!(egm2008().undulation(lon, lat), want, epsilon = 1.0);
        }
        // High mountains are where the grid is worst.
        for (lon, lat, want) in [(86.925, 27.988, -28.38), (-70.011, -32.653, 34.34)] {
            assert_abs_diff_eq!(egm2008().undulation(lon, lat), want, epsilon = 6.5);
        }
    }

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
