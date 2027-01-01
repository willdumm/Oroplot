//! A lens as the oriented photo file gives it (`app/docs/oriented-photo-format.md`): a COLMAP camera model by
//! name, with its parameters in COLMAP's order. COLMAP and the engine both put the first pixel's
//! centre at (0.5, 0.5).

use crate::ops::Res;
use monoplot::camera::{Distortion, Intrinsics};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LensJson {
    pub model: String,
    pub params: Vec<f64>,
    /// Size (px) of the image that the parameters are for.
    pub width: u32,
    pub height: u32,
}

/// Largest difference (px) of an image's sides from the lens's, scaled: both are rounded.
const SIZE_ROUNDING_PX: f64 = 1.0;
/// Focal lengths closer than this, relative, differ by rounding only.
const SAME_FOCAL: f64 = 1e-12;

impl LensJson {
    /// The lens for a `width` x `height` image, a resized copy of the one it describes.
    /// A model or parameter that the engine can't represent is an error, not ignored.
    pub fn intrinsics(&self, width: u32, height: u32) -> Res<Intrinsics> {
        let p = &self.params[..];
        let radial = |k1, k2| Distortion { k1, k2, ..Distortion::default() };
        let (fx, fy, cx, cy, distortion) = match (self.model.as_str(), p) {
            ("SIMPLE_PINHOLE", &[f, cx, cy]) => (f, f, cx, cy, radial(0.0, 0.0)),
            ("PINHOLE", &[fx, fy, cx, cy]) => (fx, fy, cx, cy, radial(0.0, 0.0)),
            ("SIMPLE_RADIAL", &[f, cx, cy, k]) => (f, f, cx, cy, radial(k, 0.0)),
            ("RADIAL", &[f, cx, cy, k1, k2]) => (f, f, cx, cy, radial(k1, k2)),
            ("OPENCV", &[fx, fy, cx, cy, k1, k2, p1, p2]) => {
                (fx, fy, cx, cy, Distortion { p1, p2, ..radial(k1, k2) })
            }
            ("FULL_OPENCV", &[fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6]) => {
                if [k4, k5, k6] != [0.0; 3] {
                    return Err("lens: k4, k5 and k6 of FULL_OPENCV are not supported".into());
                }
                (fx, fy, cx, cy, Distortion { p1, p2, k3, ..radial(k1, k2) })
            }
            (model, _) => {
                return Err(format!("lens: {model} with {} parameters is not supported", p.len()));
            }
        };
        if !(fx > 0.0 && fy > 0.0 && p.iter().all(|v| v.is_finite())) {
            return Err("lens: the focal length must be above 0 and every parameter finite".into());
        }
        let (w, h) = (f64::from(width), f64::from(height));
        let (sx, sy) = (w / f64::from(self.width), h / f64::from(self.height));
        let s = sx.max(sy);
        let off = |lens: u32, side: f64| (f64::from(lens) * s - side).abs() > SIZE_ROUNDING_PX;
        if off(self.width, w) || off(self.height, h) {
            return Err(format!(
                "lens: it is for {} x {} px, not a resized {width} x {height}",
                self.width, self.height
            ));
        }
        Ok(Intrinsics {
            distortion,
            ..Intrinsics::pinhole(fx * sx, fy * sy, cx * sx, cy * sy)
        })
    }

    /// The lens `i` of a `width` x `height` image.
    pub fn from_intrinsics(i: &Intrinsics, width: u32, height: u32) -> Self {
        let Distortion { k1, k2, k3, p1, p2 } = i.distortion;
        let (model, params) = if !i.distortion.is_zero() {
            let zeros = [0.0; 3];
            let mut p = vec![i.fx, i.fy, i.cx, i.cy, k1, k2, p1, p2, k3];
            p.extend(zeros);
            ("FULL_OPENCV", p)
        } else if (i.fx - i.fy).abs() > SAME_FOCAL * i.fx {
            ("PINHOLE", vec![i.fx, i.fy, i.cx, i.cy])
        } else {
            ("SIMPLE_PINHOLE", vec![i.fx, i.cx, i.cy])
        };
        Self { model: model.into(), params, width, height }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lens(model: &str, params: &[f64]) -> LensJson {
        LensJson { model: model.into(), params: params.to_vec(), width: 4000, height: 3000 }
    }

    const FULL: [f64; 12] = [3000.0, 3010.0, 1990.0, 1510.0, -0.1, 0.02, 1e-3, -2e-3, 5e-3, 0.0, 0.0, 0.0];

    #[test]
    fn a_lens_scales_with_its_image_and_comes_back() {
        let l = lens("FULL_OPENCV", &FULL);
        let i = l.intrinsics(4000, 3000).unwrap();
        assert_eq!(LensJson::from_intrinsics(&i, 4000, 3000), l);
        let small = l.intrinsics(1000, 750).unwrap();
        assert_eq!((small.fx, small.cy), (750.0, 377.5));
        // The same ray is at a quarter of the pixel coordinates.
        let (x, y) = i.from_pixel([400.0, 2800.0]);
        let q = small.to_pixel(x, y);
        assert!((q[0] - 100.0).hypot(q[1] - 700.0) < 1e-9, "{q:?}");
        // A size rounded to whole pixels is still the same image.
        assert!(l.intrinsics(1023, 767).is_ok());
        assert!(l.intrinsics(1000, 562).unwrap_err().contains("resized"));
    }

    #[test]
    fn simple_models_are_written_simply() {
        for (model, params) in [("SIMPLE_PINHOLE", &[3000.0, 2000.0, 1500.0][..]), ("PINHOLE", &FULL[..4])] {
            let l = lens(model, params);
            let i = l.intrinsics(4000, 3000).unwrap();
            assert_eq!(LensJson::from_intrinsics(&i, 4000, 3000), l);
        }
        let i = lens("SIMPLE_RADIAL", &[3000.0, 2000.0, 1500.0, -0.1]).intrinsics(4000, 3000).unwrap();
        assert_eq!((i.fy, i.distortion.k1), (3000.0, -0.1));
        let i = lens("OPENCV", &FULL[..8]).intrinsics(4000, 3000).unwrap();
        assert_eq!((i.distortion.p2, i.distortion.k3), (-2e-3, 0.0));
    }

    #[test]
    fn what_the_engine_cannot_represent_is_refused() {
        let refused = |model: &str, params: &[f64]| lens(model, params).intrinsics(4000, 3000).unwrap_err();
        let mut rational = FULL;
        rational[9] = 0.1;
        assert!(refused("FULL_OPENCV", &rational).contains("k4"));
        assert!(refused("OPENCV_FISHEYE", &FULL[..8]).contains("not supported"));
        assert!(refused("PINHOLE", &FULL[..3]).contains("not supported"));
        assert!(refused("SIMPLE_PINHOLE", &[0.0, 2000.0, 1500.0]).contains("above 0"));
    }
}
