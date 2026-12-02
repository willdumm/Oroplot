//! Focal length from EXIF: the lens focal (mm) over the sensor width from a table of
//! phone cameras when the camera is known, else the 35 mm-equivalent focal.
//!
//! The table value is checked against the 35 mm-equivalent, which follows crops and
//! digital zoom that the lens focal does not: a 2x crop of the main camera, a shot
//! taken on another back camera than the one listed, or a resize. When the two
//! disagree, the equivalent wins.

use std::sync::OnceLock;

use serde::Deserialize;

use crate::camera::{frame_fit, Intrinsics};

/// Relative 1-sigma of a focal from the sensor table (lens focal rounded to 0.01 mm,
/// unit-to-unit spread, distortion-correction resampling).
pub const TABLE_REL_SIGMA: f64 = 0.02;
/// Relative 1-sigma of a focal from the 35 mm-equivalent (rounded to whole mm; the
/// diagonal-or-width convention differs by a few percent between makers).
pub const EQUIVALENT_REL_SIGMA: f64 = 0.04;
/// A table focal within this fraction of the 35 mm-equivalent one is accepted.
const AGREE: f64 = 0.06;

/// EXIF fields that bear on the focal length.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LensExif {
    /// `LensModel`, e.g. "iPhone 6s back camera 4.15mm f/2.2".
    pub lens_model: Option<String>,
    /// `FocalLength` (mm), the lens's real focal.
    pub focal_mm: Option<f64>,
    /// `FocalLengthIn35mmFormat` (mm).
    pub f35: Option<f64>,
    /// `DigitalZoomRatio` (1 or absent: none).
    pub digital_zoom: Option<f64>,
    /// `ExifImageWidth`, `ExifImageHeight`: the recorded frame the image was cut from.
    pub frame: Option<(u32, u32)>,
}

/// Where a focal estimate came from.
#[derive(Debug, Clone, PartialEq)]
pub enum FocalSource {
    /// Lens focal over a tabulated sensor width; `zoom` is the digital zoom applied.
    Table {
        model: String,
        camera: String,
        sensor_width_mm: f64,
        zoom: f64,
    },
    /// 35 mm-equivalent focal (diagonal convention).
    Equivalent35,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FocalEstimate {
    /// Centred pinhole with the estimated focal, `refine_focal` set.
    pub intrinsics: Intrinsics,
    /// Relative 1-sigma of the focal.
    pub rel_sigma: f64,
    pub source: FocalSource,
    /// Why a table entry was found but not used, if it was.
    pub note: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct LensEntry {
    pub model: String,
    pub camera: String,
    pub sensor_width_mm: f64,
    pub source: String,
}

#[derive(Deserialize)]
struct Table {
    lenses: Vec<LensEntry>,
}

/// The built-in table (`data/lens_sensors.json`).
pub fn lens_table() -> &'static [LensEntry] {
    static T: OnceLock<Vec<LensEntry>> = OnceLock::new();
    T.get_or_init(|| {
        serde_json::from_str::<Table>(include_str!("../data/lens_sensors.json"))
            .expect("data/lens_sensors.json parses")
            .lenses
    })
}

/// Splits an Apple-style `LensModel` into (model, camera, focal mm):
/// "iPhone 12 Pro back triple camera 4.2mm f/1.6" -> ("iPhone 12 Pro", "back", 4.2).
pub fn parse_lens_model(s: &str) -> Option<(String, String, Option<f64>)> {
    let words: Vec<&str> = s.split_whitespace().collect();
    let i = words.iter().position(|w| *w == "back" || *w == "front")?;
    if i == 0 {
        return None;
    }
    let mm = words[i..]
        .iter()
        .find_map(|w| w.strip_suffix("mm")?.parse::<f64>().ok());
    Some((words[..i].join(" "), words[i].to_string(), mm))
}

/// The table entry for a `LensModel`, if any.
pub fn lookup(lens_model: &str) -> Option<&'static LensEntry> {
    let (model, camera, _) = parse_lens_model(lens_model)?;
    lens_table()
        .iter()
        .find(|e| e.model.eq_ignore_ascii_case(&model) && e.camera == camera)
}

/// Focal estimate for a `width` x `height` image from its EXIF, or `None` when the
/// EXIF has neither a usable table entry nor a 35 mm-equivalent focal.
pub fn focal_from_exif(exif: &LensExif, width: u32, height: u32) -> Option<FocalEstimate> {
    let (fw, fh, scale) = frame_fit(width, height, exif.frame);
    let eq = exif
        .f35
        .filter(|f| *f > 0.0)
        .map(|f35| f35 * fw.hypot(fh) * scale / 36f64.hypot(24.0));
    let entry = exif.lens_model.as_deref().and_then(lookup);
    let focal_mm = exif.focal_mm.filter(|f| *f > 0.0).or_else(|| {
        exif.lens_model
            .as_deref()
            .and_then(parse_lens_model)
            .and_then(|p| p.2)
    });
    let mut note = None;
    if let (Some(e), Some(mm)) = (entry, focal_mm) {
        // The frame's long side spans the sensor's width.
        let base = mm / e.sensor_width_mm * fw.max(fh) * scale;
        let zoom = exif.digital_zoom.filter(|z| *z > 1.0).unwrap_or(1.0);
        let pick = match eq {
            None => Some(zoom),
            // The equivalent may or may not include the digital zoom: take whichever
            // reading agrees with it.
            Some(q) => [zoom, 1.0]
                .into_iter()
                .find(|z| ((base * z) / q - 1.0).abs() <= AGREE),
        };
        match pick {
            Some(z) => {
                return Some(FocalEstimate {
                    intrinsics: Intrinsics::centred(base * z, width, height),
                    rel_sigma: TABLE_REL_SIGMA,
                    source: FocalSource::Table {
                        model: e.model.clone(),
                        camera: e.camera.clone(),
                        sensor_width_mm: e.sensor_width_mm,
                        zoom: z,
                    },
                    note: None,
                })
            }
            None => {
                note = Some(format!(
                    "table focal {:.0} px ({} {}, {:.2} mm / {} mm) disagrees with the 35 mm-equivalent {:.0} px; using the equivalent",
                    base * zoom,
                    e.model,
                    e.camera,
                    mm,
                    e.sensor_width_mm,
                    eq.unwrap_or(f64::NAN)
                ))
            }
        }
    }
    eq.map(|f| FocalEstimate {
        intrinsics: Intrinsics::centred(f, width, height),
        rel_sigma: EQUIVALENT_REL_SIGMA,
        source: FocalSource::Equivalent35,
        note,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn iphone_6s() -> LensExif {
        LensExif {
            lens_model: Some("iPhone 6s back camera 4.15mm f/2.2".into()),
            focal_mm: Some(4.15),
            f35: Some(29.0),
            digital_zoom: None,
            frame: Some((4032, 3024)),
        }
    }

    #[test]
    fn parses_apple_lens_models() {
        assert_eq!(
            parse_lens_model("iPhone 12 Pro back triple camera 4.2mm f/1.6"),
            Some(("iPhone 12 Pro".into(), "back".into(), Some(4.2)))
        );
        assert_eq!(
            parse_lens_model("iPhone 13 front camera 2.71mm f/2.2"),
            Some(("iPhone 13".into(), "front".into(), Some(2.71)))
        );
        assert_eq!(parse_lens_model("EF24-70mm f/2.8L"), None);
    }

    #[test]
    fn table_focal_for_a_downscaled_iphone_still() {
        let e = focal_from_exif(&iphone_6s(), 1920, 1440).unwrap();
        // 4.15 / 4.89 mm of a 4032 px frame, scaled to 1920 px.
        let want = 4.15 / 4.89 * 1920.0;
        assert!((e.intrinsics.fx - want).abs() < 1e-9, "{}", e.intrinsics.fx);
        assert_eq!(e.rel_sigma, TABLE_REL_SIGMA);
        assert!(matches!(e.source, FocalSource::Table { zoom, .. } if zoom == 1.0));
    }

    #[test]
    fn a_16_9_crop_keeps_the_focal() {
        // Phones keep the 4:3 sensor frame (and its equivalent) in the EXIF of a 16:9 still.
        let e = focal_from_exif(&iphone_6s(), 1920, 1080).unwrap();
        assert!((e.intrinsics.fx - 4.15 / 4.89 * 1920.0).abs() < 1e-9);
        assert!(matches!(e.source, FocalSource::Table { .. }));
    }

    #[test]
    fn a_2x_crop_follows_the_equivalent() {
        // Digital 2x: the lens focal is unchanged, the equivalent doubles.
        let mut x = iphone_6s();
        x.f35 = Some(58.0);
        x.digital_zoom = Some(2.0);
        let e = focal_from_exif(&x, 1920, 1440).unwrap();
        assert!((e.intrinsics.fx - 2.0 * 4.15 / 4.89 * 1920.0).abs() < 1e-9);
        // Same crop without a recorded zoom ratio: fall back to the equivalent.
        x.digital_zoom = None;
        let e = focal_from_exif(&x, 1920, 1440).unwrap();
        assert_eq!(e.source, FocalSource::Equivalent35);
        assert!(e.note.is_some());
    }

    #[test]
    fn unknown_cameras_use_the_equivalent() {
        let x = LensExif {
            lens_model: Some("iPhone 99 back camera 5mm f/1.8".into()),
            f35: Some(26.0),
            ..Default::default()
        };
        let e = focal_from_exif(&x, 4000, 3000).unwrap();
        assert_eq!(e.source, FocalSource::Equivalent35);
        assert!((e.intrinsics.fx - 26.0 * 5000.0 / 36f64.hypot(24.0)).abs() < 1e-9);
        assert!(focal_from_exif(&LensExif::default(), 4000, 3000).is_none());
    }
}
