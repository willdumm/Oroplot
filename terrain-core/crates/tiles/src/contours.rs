//! Contour lines of one map tile, by marching squares.

use crate::mvt::{encode, Lines};
use crate::Gap;
use std::collections::{BTreeMap, HashMap};
use terrain::{Terrain, TileId};

const CELLS: usize = 256;
const EXTENT: u32 = 4096;
const FEET: f64 = 0.3048;

/// Feet between lines at a zoom. Every fifth line is an index line.
pub fn interval(z: u8) -> i64 {
    match z {
        0..=9 => 1000,
        10 => 500,
        11 => 200,
        12 => 100,
        _ => 40,
    }
}

/// Vector tile with layer `contours`; properties `ft` and `index` (0 or 1).
pub fn tile(terrain: &Terrain, id: TileId) -> Result<Vec<u8>, Gap> {
    let n = CELLS + 1;
    let mut h = crate::heights(terrain, id, n, |i| i as f64 / CELLS as f64)?;
    h.iter_mut().for_each(|v| *v = (*v as f64 / FEET) as f32);
    let step = interval(id.z);
    let features: Vec<Lines> = trace(&h, n, step)
        .into_iter()
        .map(|(ft, lines)| Lines { lines, values: vec![ft, (ft % (5 * step) == 0) as i64] })
        .collect();
    Ok(encode("contours", EXTENT, &["ft", "index"], &features))
}

/// Lines at each multiple of `step` above 0 through an `n` x `n` grid, joined end to end, in tile units.
fn trace(h: &[f32], n: usize, step: i64) -> BTreeMap<i64, Vec<Vec<(i32, i32)>>> {
    // Cells' segments by level. A segment joins two grid edges: 2k is the edge right of node k, 2k+1 the one below it.
    let mut segments: BTreeMap<i64, Vec<(usize, usize)>> = BTreeMap::new();
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let k = j * n + i;
            let v = [h[k], h[k + 1], h[k + n + 1], h[k + n]];
            if v.iter().any(|v| v.is_nan()) {
                continue;
            }
            let lo = v.iter().copied().fold(f32::INFINITY, f32::min);
            let hi = v.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            let edges = [2 * k, 2 * (k + 1) + 1, 2 * (k + n), 2 * k + 1]; // top, right, bottom, left
            let mut m = ((lo as f64 / step as f64).floor() as i64 + 1).max(1);
            while (m * step) as f32 <= hi {
                let level = (m * step) as f32;
                let up = v.map(|v| v >= level);
                let cut: Vec<usize> = (0..4).filter(|&e| up[e] != up[(e + 1) % 4]).map(|e| edges[e]).collect();
                let list = segments.entry(m * step).or_default();
                match cut[..] {
                    [a, b] => list.push((a, b)),
                    // A saddle: the middle decides which corners are joined.
                    [top, right, bottom, left] => {
                        if (v.iter().sum::<f32>() / 4.0 >= level) == up[0] {
                            list.extend([(top, right), (bottom, left)]);
                        } else {
                            list.extend([(top, left), (right, bottom)]);
                        }
                    }
                    _ => {}
                }
                m += 1;
            }
        }
    }
    segments.into_iter().map(|(level, s)| (level, join(&s).iter().map(|l| place(l, h, n, level as f32)).collect())).collect()
}

/// Chains segments that share an edge.
fn join(segments: &[(usize, usize)]) -> Vec<Vec<usize>> {
    let mut at: HashMap<usize, [Option<usize>; 2]> = HashMap::with_capacity(segments.len() + 1);
    for (s, &(a, b)) in segments.iter().enumerate() {
        for e in [a, b] {
            let slot = at.entry(e).or_default();
            slot[slot[0].is_some() as usize] = Some(s);
        }
    }
    let mut used = vec![false; segments.len()];
    let mut lines = Vec::new();
    // Lines with ends first, so that what is left are closed rings.
    for ends in [true, false] {
        for (s, &(a, b)) in segments.iter().enumerate() {
            let open = |e: usize| at[&e][1].is_none();
            if used[s] || (ends && !open(a) && !open(b)) {
                continue;
            }
            let (first, mut edge) = if ends && !open(a) { (b, a) } else { (a, b) };
            used[s] = true;
            let mut line = vec![first, edge];
            while let Some(next) = at[&edge].iter().flatten().copied().find(|&s| !used[s]) {
                used[next] = true;
                let (a, b) = segments[next];
                edge = if a == edge { b } else { a };
                line.push(edge);
            }
            lines.push(line);
        }
    }
    lines
}

/// Where the level crosses each edge, without points that change nothing.
fn place(line: &[usize], h: &[f32], n: usize, level: f32) -> Vec<(i32, i32)> {
    let unit = EXTENT as f32 / (n - 1) as f32;
    let mut out: Vec<(i32, i32)> = Vec::with_capacity(line.len());
    for &e in line {
        let (k, down) = (e / 2, e % 2 == 1);
        let (a, b) = (h[k], h[if down { k + n } else { k + 1 }]);
        let t = (level - a) / (b - a);
        let (x, y) = ((k % n) as f32, (k / n) as f32);
        let (x, y) = if down { (x, y + t) } else { (x + t, y) };
        let p = ((x * unit).round() as i32, (y * unit).round() as i32);
        if out.last() == Some(&p) {
            continue;
        }
        if let [.., a, b] = out[..] {
            if (b.0 - a.0) * (p.1 - b.1) == (b.1 - a.1) * (p.0 - b.0) && (b.0 - a.0) * (p.0 - b.0) + (b.1 - a.1) * (p.1 - b.1) > 0 {
                out.pop();
            }
        }
        out.push(p);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(n: usize, f: impl Fn(f32, f32) -> f32) -> Vec<f32> {
        (0..n * n).map(|k| f((k % n) as f32, (k / n) as f32)).collect()
    }

    #[test]
    fn a_cone_gives_one_closed_ring_per_level() {
        let n = 65;
        let h = grid(n, |x, y| 100.0 - 3.0 * (x - 32.0).hypot(y - 32.0));
        let lines = trace(&h, n, 40);
        assert_eq!(lines.keys().copied().collect::<Vec<_>>(), [40, 80]);
        for (level, l) in lines {
            assert_eq!(l.len(), 1, "one ring at {level}");
            assert_eq!(l[0].first(), l[0].last());
            let want = (100.0 - level as f32) / 3.0 * 64.0;
            for &(x, y) in &l[0] {
                let r = (x as f32 - 2048.0).hypot(y as f32 - 2048.0);
                assert!((r - want).abs() < 4.0, "{r} for {want}");
            }
        }
    }

    #[test]
    fn a_plane_gives_straight_lines_and_missing_ground_none() {
        let n = 17;
        let lines = trace(&grid(n, |x, _| 10.0 * x + 5.0), n, 40);
        assert_eq!(lines.len(), 4);
        assert!(lines.values().all(|l| l.len() == 1 && l[0].len() == 2), "{lines:?}");
        assert!(trace(&vec![f32::NAN; n * n], n, 40).is_empty());
        // The sea is flat at 0: no line there.
        assert!(trace(&vec![0.0; n * n], n, 40).is_empty());
    }

    #[test]
    fn saddles_keep_every_segment() {
        let n = 9;
        let lines = trace(&grid(n, |x, y| if (x + y) % 2.0 == 0.0 { 50.0 } else { 30.0 }), n, 40);
        let points: usize = lines[&40].iter().map(|l| l.len()).sum();
        assert!(points > 64, "{points}");
    }
}
