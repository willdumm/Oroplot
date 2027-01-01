//! Which tiles a shape needs.

use crate::Res;
use serde::{Deserialize, Serialize};
use terrain::tile::{mercator_x, mercator_y, pixel_size};

/// More tiles than this at one zoom is no area for a phone.
const MAX_TILES: f64 = 100_000.0;
pub(crate) const TOO_LARGE: &str = "the area is too large";

/// Corners as `[longitude, latitude]`, without the first one again at the end. Longitudes go on past
/// 180 where the shape crosses that line.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Shape {
    pub corners: Vec<[f64; 2]>,
    /// North up, resized by its sides; otherwise drawn by hand.
    pub rect: bool,
}

type P = [f64; 2];

impl Shape {
    pub fn rect(west: f64, south: f64, east: f64, north: f64) -> Self {
        Self { corners: vec![[west, south], [east, south], [east, north], [west, north]], rect: true }
    }

    /// West, south, east, north, with `beyond_km` around the shape.
    pub fn bounds(&self, beyond_km: f64) -> [f64; 4] {
        let of = |i: usize, f: fn(f64, f64) -> f64| self.corners.iter().map(|c| c[i]).reduce(f).unwrap_or(0.0);
        let (south, north) = (of(1, f64::min), of(1, f64::max));
        let dy = beyond_km / 111.2;
        let dx = dy / south.abs().max(north.abs()).min(85.0).to_radians().cos();
        [of(0, f64::min) - dx, (south - dy).max(-85.0), of(0, f64::max) + dx, (north + dy).min(85.0)]
    }

    /// Whether the point is inside. The sides are straight on the map, as in [`cover`].
    pub fn holds(&self, [lon, lat]: P) -> bool {
        let ring: Vec<P> = self.corners.iter().map(|c| [c[0], mercator_y(c[1])]).collect();
        [-360.0, 0.0, 360.0].iter().any(|turn| inside([lon + turn, mercator_y(lat)], &ring))
    }

    pub fn check(&self) -> Res<()> {
        let fine = self.corners.iter().all(|c| c[0].abs() <= 540.0 && c[1].abs() <= 85.0);
        if self.corners.len() < 3 || !fine {
            return Err("an area needs three corners on the map".into());
        }
        Ok(())
    }
}

/// Distance from the square `[x, x + 1] × [y, y + 1]` to the line from `a` to `b`, 0 if they touch.
fn square_to_line(x: f64, y: f64, a: P, b: P) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    // The part of the line inside the square.
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for (i, s) in [x, y].into_iter().enumerate() {
        if d[i] == 0.0 {
            if a[i] < s || a[i] > s + 1.0 {
                hi = -1.0;
            }
        } else {
            let (t, u) = ((s - a[i]) / d[i], (s + 1.0 - a[i]) / d[i]);
            (lo, hi) = (lo.max(t.min(u)), hi.min(t.max(u)));
        }
    }
    if lo <= hi {
        return 0.0;
    }
    let end = |p: P| (p[0] - p[0].clamp(x, x + 1.0)).hypot(p[1] - p[1].clamp(y, y + 1.0));
    let corner = |p: P| {
        let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(f64::MIN_POSITIVE);
        let t = t.clamp(0.0, 1.0);
        (p[0] - a[0] - t * d[0]).hypot(p[1] - a[1] - t * d[1])
    };
    let corners = [[x, y], [x + 1.0, y], [x, y + 1.0], [x + 1.0, y + 1.0]].map(corner);
    corners.into_iter().fold(end(a).min(end(b)), f64::min)
}

fn inside(p: P, ring: &[P]) -> bool {
    let sides = ring.iter().zip(ring.iter().cycle().skip(1));
    sides.filter(|(a, b)| (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])).count() % 2 == 1
}

/// The tiles `(x, y)` of zoom `z` that reach within `beyond_km` of the shape.
pub fn cover(shape: &Shape, z: u8, beyond_km: f64) -> Res<Vec<(u32, u32)>> {
    shape.check()?;
    let n = (1u64 << z) as f64;
    let ring: Vec<P> = shape.corners.iter().map(|c| [mercator_x(c[0]) * n, mercator_y(c[1]) * n]).collect();
    let [west, south, east, north] = shape.bounds(beyond_km);
    // A tile is narrowest at the latitude farthest from the equator, so this takes rather too many.
    let margin = beyond_km * 1e3 / pixel_size(south.abs().max(north.abs()), z, 1);
    let columns = (mercator_x(west) * n).floor() as i64..=(mercator_x(east) * n).floor() as i64;
    let rows = (mercator_y(north) * n).floor() as i64..=(mercator_y(south) * n).floor() as i64;
    if (columns.end() - columns.start() + 1) as f64 * (rows.end() - rows.start() + 1) as f64 > MAX_TILES {
        return Err(TOO_LARGE.into());
    }
    let near = |x: f64, y: f64| {
        let mut sides = ring.iter().zip(ring.iter().cycle().skip(1));
        sides.any(|(a, b)| square_to_line(x, y, *a, *b) <= margin) || inside([x + 0.5, y + 0.5], &ring)
    };
    let all = columns.flat_map(|x| rows.clone().map(move |y| (x, y)));
    let mut out: Vec<_> = all.filter(|&(x, y)| near(x as f64, y as f64)).map(|(x, y)| (x.rem_euclid(n as i64) as u32, y as u32)).collect();
    out.sort_unstable();
    out.dedup(); // at low zooms the margin can go around the world
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;
    use terrain::tile::{mercator_to_lat, mercator_to_lon};

    /// An L, so that its box holds tiles the shape doesn't need.
    fn bent() -> Shape {
        let corners = [[0.0, 0.0], [0.5, 0.0], [0.5, 0.1], [0.1, 0.1], [0.1, 0.4], [0.0, 0.4]];
        Shape { corners: corners.map(|[x, y]| [x - 153.5, y + 57.4]).to_vec(), rect: false }
    }

    /// The tiles of points spread over the shape, and of points up to `km` away from them.
    fn by_points(shape: &Shape, z: u8, km: f64) -> BTreeSet<(u32, u32)> {
        let [w, s, e, n] = shape.bounds(0.0);
        let (count, scale) = (160, (1u64 << z) as f64);
        let mut out = BTreeSet::new();
        for (i, j) in (0..=count).flat_map(|i| (0..=count).map(move |j| (i, j))) {
            let p = [w + (e - w) * (i as f64 + 0.01) / count as f64, s + (n - s) * (j as f64 + 0.01) / count as f64];
            if !inside(p, &shape.corners) {
                continue;
            }
            let dy = km / 111.2;
            for (k, part) in (0..48).flat_map(|k| [0.0, 0.33, 0.67, 1.0].map(|part| (k, part))) {
                let (a, b) = (k as f64 / 48.0 * std::f64::consts::TAU).sin_cos();
                let (a, b) = (a * part, b * part);
                let (lon, lat) = (p[0] + a * dy / p[1].to_radians().cos(), p[1] + b * dy);
                out.insert((((mercator_x(lon) * scale).floor() as i64).rem_euclid(scale as i64) as u32, (mercator_y(lat) * scale) as u32));
            }
        }
        out
    }

    #[test]
    fn covers_the_shape_and_little_more() {
        for (z, km) in [(13, 0.0), (12, 10.0), (10, 42.0), (8, 150.0)] {
            let got: BTreeSet<_> = cover(&bent(), z, km).unwrap().into_iter().collect();
            let need = by_points(&bent(), z, km);
            assert!(need.is_subset(&got), "zoom {z} lacks {:?}", need.difference(&got).collect::<Vec<_>>());
            assert!(got.len() as f64 <= need.len() as f64 * 1.15 + 2.0, "zoom {z}: {} for {}", got.len(), need.len());
        }
        let whole = Shape::rect(-153.5, 57.4, -153.0, 57.8);
        assert!(cover(&bent(), 13, 0.0).unwrap().len() * 2 < cover(&whole, 13, 0.0).unwrap().len());
    }

    #[test]
    fn rectangle_is_all_tiles_of_its_box() {
        let n = 4096.0;
        let (lon, lat) = (|x: f64| mercator_to_lon(x / n), |y: f64| mercator_to_lat(y / n));
        let shape = Shape::rect(lon(600.5), lat(1210.5), lon(603.5), lat(1208.5));
        let want: Vec<_> = (600..=603).flat_map(|x| (1208..=1210).map(move |y| (x, y))).collect();
        assert_eq!(cover(&shape, 12, 0.0).unwrap(), want);
    }

    #[test]
    fn crosses_the_date_line_and_goes_around_the_world() {
        let shape = Shape::rect(179.9, 51.0, 180.1, 51.1);
        let columns: BTreeSet<_> = cover(&shape, 10, 0.0).unwrap().iter().map(|t| t.0).collect();
        assert_eq!(columns, BTreeSet::from([0, 1023]));
        assert_eq!(cover(&shape, 1, 20_000.0).unwrap().len(), 4);
    }

    #[test]
    fn holds_what_is_inside() {
        let at = |x: f64, y: f64| bent().holds([x - 153.5, y + 57.4]);
        assert!(at(0.05, 0.3) && at(0.4, 0.05) && !at(0.4, 0.3) && !at(-0.01, 0.05));
        let over = Shape::rect(179.9, 51.0, 180.1, 51.1);
        assert!(over.holds([-179.95, 51.05]) && over.holds([179.95, 51.05]) && !over.holds([-179.8, 51.05]));
    }

    #[test]
    fn refuses_the_impossible() {
        assert_eq!(cover(&Shape::rect(-120.0, 30.0, -80.0, 50.0), 14, 0.0).unwrap_err(), TOO_LARGE);
        assert!(cover(&Shape { corners: vec![[0.0, 0.0], [1.0, 1.0]], rect: false }, 5, 0.0).is_err());
        assert!(cover(&Shape::rect(0.0, 0.0, f64::NAN, 1.0), 5, 0.0).is_err());
    }
}
