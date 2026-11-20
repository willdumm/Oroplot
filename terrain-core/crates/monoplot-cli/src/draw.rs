//! Minimal raster drawing on `RgbImage`: discs, rings, clipped (dashed) polylines, N/E/S/W glyphs.

use image::RgbImage;

pub type Color = [u8; 3];

pub fn blend(img: &mut RgbImage, x: i64, y: i64, c: Color, alpha: f64) {
    if x < 0 || y < 0 || x >= img.width() as i64 || y >= img.height() as i64 || alpha <= 0.0 {
        return;
    }
    let a = alpha.min(1.0);
    let p = img.get_pixel_mut(x as u32, y as u32);
    for (dst, &src) in p.0.iter_mut().zip(&c) {
        *dst = (*dst as f64 * (1.0 - a) + src as f64 * a).round() as u8;
    }
}

/// Fills pixels whose centre distance `f` from (cx, cy) gives non-zero coverage.
fn stamp(
    img: &mut RgbImage,
    cx: f64,
    cy: f64,
    reach: f64,
    c: Color,
    coverage: impl Fn(f64) -> f64,
) {
    if !(cx.is_finite() && cy.is_finite()) {
        return;
    }
    let (x0, x1) = (
        (cx - reach - 1.0).floor() as i64,
        (cx + reach + 1.0).ceil() as i64,
    );
    let (y0, y1) = (
        (cy - reach - 1.0).floor() as i64,
        (cy + reach + 1.0).ceil() as i64,
    );
    for y in y0.max(0)..=y1.min(img.height() as i64 - 1) {
        for x in x0.max(0)..=x1.min(img.width() as i64 - 1) {
            let d = ((x as f64 + 0.5 - cx).powi(2) + (y as f64 + 0.5 - cy).powi(2)).sqrt();
            blend(img, x, y, c, coverage(d));
        }
    }
}

pub fn disc(img: &mut RgbImage, cx: f64, cy: f64, r: f64, c: Color) {
    stamp(img, cx, cy, r, c, |d| (r + 0.5 - d).clamp(0.0, 1.0));
}

pub fn ring(img: &mut RgbImage, cx: f64, cy: f64, r: f64, width: f64, c: Color) {
    let half = width / 2.0;
    stamp(img, cx, cy, r + half, c, |d| {
        (half + 0.5 - (d - r).abs()).clamp(0.0, 1.0)
    });
}

/// Liang-Barsky clip of segment a-b to the box [-m, w+m] x [-m, h+m]; returns the parameter range.
pub fn clip_segment(a: [f64; 2], b: [f64; 2], w: f64, h: f64, m: f64) -> Option<(f64, f64)> {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (p, q) in [
        (-dx, a[0] + m),
        (dx, w + m - a[0]),
        (-dy, a[1] + m),
        (dy, h + m - a[1]),
    ] {
        if p == 0.0 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                t0 = t0.max(r);
            } else {
                t1 = t1.min(r);
            }
        }
    }
    (t0 <= t1).then_some((t0, t1))
}

/// Draws a polyline `width` px wide; `dash` is `(on, off)` lengths in px, continuing along the line.
pub fn polyline(
    img: &mut RgbImage,
    pts: &[[f64; 2]],
    c: Color,
    width: f64,
    dash: Option<(f64, f64)>,
) {
    let (w, h) = (img.width() as f64, img.height() as f64);
    if let [p] = pts {
        disc(img, p[0], p[1], width / 2.0, c);
        return;
    }
    let mut run = 0.0; // arc length so far, keeps the dash phase across segments
    for seg in pts.windows(2) {
        let (a, b) = (seg[0], seg[1]);
        if !(a[0].is_finite() && a[1].is_finite() && b[0].is_finite() && b[1].is_finite()) {
            continue;
        }
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        if let Some((t0, t1)) = clip_segment(a, b, w, h, width + 2.0) {
            let n = (((t1 - t0) * len) / 0.5).ceil().max(1.0) as usize;
            for j in 0..=n {
                let t = t0 + (t1 - t0) * j as f64 / n as f64;
                let on = dash.is_none_or(|(on, off)| (run + t * len) % (on + off) < on);
                if on {
                    disc(
                        img,
                        a[0] + t * (b[0] - a[0]),
                        a[1] + t * (b[1] - a[1]),
                        width / 2.0,
                        c,
                    );
                }
            }
        }
        run += len;
    }
}

const GLYPH_ROWS: usize = 5;

fn glyph_rows(ch: char) -> Option<[&'static str; GLYPH_ROWS]> {
    Some(match ch {
        'N' => ["X...X", "XX..X", "X.X.X", "X..XX", "X...X"],
        'E' => ["XXXXX", "X....", "XXXX.", "X....", "XXXXX"],
        'S' => [".XXXX", "X....", ".XXX.", "....X", "XXXX."],
        'W' => ["X...X", "X...X", "X.X.X", "XX.XX", "X...X"],
        _ => return None,
    })
}

/// Draws a letter (N, E, S or W) with its top-left corner at (x, y), in white with a dark shadow.
pub fn glyph(img: &mut RgbImage, ch: char, x: i64, y: i64, scale: i64) {
    let Some(rows) = glyph_rows(ch) else { return };
    for (shadow, color) in [(1, [0, 0, 0]), (0, [255, 255, 255])] {
        for (r, row) in rows.iter().enumerate() {
            for (cidx, b) in row.bytes().enumerate() {
                if b == b'X' {
                    for dy in 0..scale {
                        for dx in 0..scale {
                            blend(
                                img,
                                x + cidx as i64 * scale + dx + shadow,
                                y + r as i64 * scale + dy + shadow,
                                color,
                                1.0,
                            );
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clipping() {
        assert!(clip_segment([-100.0, -100.0], [-50.0, -90.0], 10.0, 10.0, 2.0).is_none());
        let (t0, t1) = clip_segment([-10.0, 5.0], [20.0, 5.0], 10.0, 10.0, 0.0).unwrap();
        assert!((t0 - 1.0 / 3.0).abs() < 1e-12 && (t1 - 2.0 / 3.0).abs() < 1e-12);
    }

    #[test]
    fn dashes_leave_gaps() {
        let mut img = RgbImage::new(100, 10);
        polyline(
            &mut img,
            &[[0.0, 5.0], [99.0, 5.0]],
            [255, 0, 0],
            3.0,
            Some((10.0, 10.0)),
        );
        let on = (0..100)
            .filter(|&x| img.get_pixel(x, 5).0[0] == 255)
            .count();
        assert!((35..=65).contains(&on), "{on}");
    }

    #[test]
    fn huge_coordinates_are_cheap() {
        let mut img = RgbImage::new(50, 50);
        polyline(
            &mut img,
            &[[-1e12, 25.0], [1e12, 25.0]],
            [255, 255, 255],
            3.0,
            None,
        );
        assert_eq!(img.get_pixel(25, 25).0, [255, 255, 255]);
    }
}
