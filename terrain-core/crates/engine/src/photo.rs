//! What a photo's metadata says about how it was taken, beyond its lens (`lens_focal`).

use crate::ops::Res;
use serde::Deserialize;
use serde_json::{json, Value};

/// Metadata of a photo as its file gives it; everything but the size may be missing.
#[derive(Deserialize)]
struct Metadata {
    /// Size of the upright image.
    width: u32,
    height: u32,
    /// The Apple maker note's bytes, or the acceleration already read from it.
    maker_note: Option<Vec<u8>>,
    acceleration: Option<[f64; 3]>,
    /// `DateTimeOriginal` ("YYYY:MM:DD HH:MM:SS"), `SubSecTimeOriginal` and `OffsetTimeOriginal`.
    taken: Option<String>,
    taken_fraction: Option<String>,
    taken_zone: Option<String>,
    /// `GPSDateStamp`, `GPSTimeStamp` (hours, minutes, seconds; UTC) and `GPSHPositioningError` (m).
    gps_date: Option<String>,
    gps_time: Option<[f64; 3]>,
    gps_error_m: Option<f64>,
}

/// What solves from motion take from a photo: `{down, gps_age_s, gps_error_m}`, each null when
/// unknown. `down`: in the upright image's camera axes (x right, y down, z forward);
/// `gps_age_s`: how long before the photo its position was measured.
pub fn photo_motion(args: &Value) -> Res<Value> {
    let m: Metadata = crate::ops::parse(args)?;
    let acceleration = m
        .acceleration
        .or_else(|| apple_acceleration(m.maker_note.as_deref()?));
    let down = acceleration.and_then(|a| camera_down(a, m.width, m.height));
    Ok(json!({ "down": down, "gps_age_s": m.gps_age_s(), "gps_error_m": m.gps_error_m }))
}

impl Metadata {
    fn gps_age_s(&self) -> Option<f64> {
        let whole = exif_seconds(self.taken.as_deref()?)? - zone_seconds(self.taken_zone.as_deref()?)?;
        let fraction = self.taken_fraction.as_deref().map_or("0", str::trim);
        let taken = whole + format!("0.{fraction}").parse::<f64>().ok()?;
        let [h, m, s] = self.gps_time?;
        let fix = exif_seconds(&format!("{} 00:00:00", self.gps_date.as_deref()?))?;
        Some(taken - (fix + 3600.0 * h + 60.0 * m + s))
    }
}

/// Seconds from 1970 to EXIF's "YYYY:MM:DD HH:MM:SS", as if in UTC.
fn exif_seconds(text: &str) -> Option<f64> {
    let n: Vec<i64> = text
        .trim()
        .split([':', ' '])
        .map(|p| p.parse().ok())
        .collect::<Option<_>>()?;
    let &[y, month, day, h, m, s] = &n[..] else {
        return None;
    };
    if !(1..=12).contains(&month) || !(1..=31).contains(&day) {
        return None;
    }
    // Days of the Gregorian calendar, in years that start in March.
    let (y, month) = if month > 2 { (y, month - 3) } else { (y - 1, month + 9) };
    let days = 365 * y + y.div_euclid(4) - y.div_euclid(100) + y.div_euclid(400)
        + (153 * month + 2) / 5
        + day
        - 1
        - 719_468;
    Some((days * 86_400 + 3600 * h + 60 * m + s) as f64)
}

/// Seconds east of UTC of a zone like "-08:00".
fn zone_seconds(zone: &str) -> Option<f64> {
    let zone = zone.trim();
    let sign = match zone.as_bytes().first()? {
        b'+' => 1.0,
        b'-' => -1.0,
        _ => return None,
    };
    let (h, m) = zone[1..].split_once(':')?;
    Some(sign * (3600.0 * h.parse::<f64>().ok()? + 60.0 * m.parse::<f64>().ok()?))
}

/// Acceleration (g; x right, y to the top, z out of the screen) from an Apple maker note.
fn apple_acceleration(note: &[u8]) -> Option<[f64; 3]> {
    const ACCELERATION: u16 = 8;
    const SIGNED_RATIONAL: u16 = 10;
    if !note.starts_with(b"Appl") {
        return None;
    }
    let little = note.get(12..14)? == b"II";
    let u16_at = |o: usize| -> Option<u16> {
        let b = note.get(o..o + 2)?.try_into().ok()?;
        Some(if little { u16::from_le_bytes(b) } else { u16::from_be_bytes(b) })
    };
    let u32_at = |o: usize| -> Option<u32> {
        let b = note.get(o..o + 4)?.try_into().ok()?;
        Some(if little { u32::from_le_bytes(b) } else { u32::from_be_bytes(b) })
    };
    // A TIFF directory: 12-byte entries of tag, type, count and offset.
    let entry = (0..u16_at(14)? as usize).map(|i| 16 + 12 * i).find(|&o| {
        (u16_at(o), u16_at(o + 2), u32_at(o + 4)) == (Some(ACCELERATION), Some(SIGNED_RATIONAL), Some(3))
    })?;
    let at = u32_at(entry + 8)? as usize;
    let ratio = |k: usize| -> Option<f64> {
        let [n, d] = [u32_at(at + 8 * k)?, u32_at(at + 8 * k + 4)?].map(|v| v as i32 as f64);
        Some(n / d).filter(|v| v.is_finite())
    };
    Some([ratio(0)?, ratio(1)?, ratio(2)?])
}

/// "Down" in the camera axes of an upright `width` x `height` image, from the phone's
/// acceleration. Of the four ways to hold the phone, the one with gravity most nearly down the
/// image is the one it was shown in; `None` if the image is not stored that way.
fn camera_down([ax, ay, az]: [f64; 3], width: u32, height: u32) -> Option<[f64; 3]> {
    // Landscape, portrait, and both upside down.
    let turns = [[-ay, -ax], [ax, -ay], [ay, ax], [-ax, ay]];
    let best = (1..4).fold(0, |b, i| if turns[i][1] > turns[b][1] { i } else { b });
    let landscape = best % 2 == 0;
    (landscape == (width > height)).then(|| [turns[best][0], turns[best][1], -az])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A big-endian Apple maker note with a run time entry and this acceleration (1/1000 g).
    fn note(acceleration: [i32; 3]) -> Vec<u8> {
        let mut n = b"Apple iOS\0\0\x01MM\0\x02".to_vec();
        for (tag, kind, count, value) in [(1u16, 9u16, 1u32, 14u32), (8, 10, 3, 48)] {
            n.extend(tag.to_be_bytes());
            n.extend(kind.to_be_bytes());
            n.extend(count.to_be_bytes());
            n.extend(value.to_be_bytes());
        }
        n.resize(48, 0);
        for a in acceleration {
            n.extend(a.to_be_bytes());
            n.extend(1000i32.to_be_bytes());
        }
        n
    }

    fn motion(extra: Value) -> Value {
        let mut args = json!({"width": 4032, "height": 3024});
        args.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        photo_motion(&args).unwrap()
    }

    #[test]
    fn down_comes_from_the_maker_note_in_the_images_axes() {
        // Landscape, tilted a little up: gravity along -x of the phone and into its back.
        let v = motion(json!({"maker_note": note([-990, 10, 140])}));
        assert_eq!(v["down"], json!([-0.01, 0.99, -0.14]));
        assert_eq!(v, motion(json!({"acceleration": [-0.99, 0.01, 0.14]})));
        // Held upright, but the image is landscape: it was turned since.
        assert_eq!(motion(json!({"maker_note": note([0, -990, 0])}))["down"], json!(null));
        assert_eq!(motion(json!({"maker_note": &note([-990, 10, 140])[..60]}))["down"], json!(null));
        assert_eq!(motion(json!({"maker_note": b"Nikon"}))["down"], json!(null));
        assert_eq!(motion(json!({})), json!({"down": null, "gps_age_s": null, "gps_error_m": null}));
    }

    #[test]
    fn the_fixs_age_counts_from_the_photo_across_zones_and_midnight() {
        let taken = json!({"taken": "2024:02:29 17:00:03", "taken_fraction": "25",
                           "taken_zone": "-08:00", "gps_date": "2024:03:01",
                           "gps_time": [1.0, 0.0, 1.0], "gps_error_m": 4.5});
        let v = motion(taken.clone());
        assert_eq!((&v["gps_age_s"], &v["gps_error_m"]), (&json!(2.25), &json!(4.5)));
        let mut unzoned = taken;
        unzoned["taken_zone"] = json!(null);
        assert_eq!(motion(unzoned)["gps_age_s"], json!(null));
        assert_eq!(exif_seconds("1970:01:01 00:00:00"), Some(0.0));
        assert_eq!(exif_seconds("2026:12:31 04:49:00"), Some(1_798_692_540.0));
        assert_eq!(exif_seconds("    :  :     :  :  "), None);
    }
}
