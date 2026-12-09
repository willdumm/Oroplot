//! Max-height pyramids ("max-mipmaps", as in GPU heightfield ray casting) over elevation
//! tiles. Level k of a tile's pyramid holds the maximum of each 2^k × 2^k pixel block, so
//! the maximum of any pixel rectangle at a zoom is bounded by at most four cells. Bilinear
//! samples never exceed the largest of their four pixels, so this bounds every sample a
//! [`crate::Sampler`] can take inside the rectangle at that zoom: a ray march can skip a
//! stretch whose bound cannot rise above what it is looking for.

use crate::tile::ElevationTile;
use crate::{Terrain, TileId};
use std::sync::Arc;

/// A tile and its block maxima.
pub struct MaxPyramid {
    tile: Arc<ElevationTile>,
    /// `levels[k - 1]`: maxima of the (size >> k)² blocks of 2^k × 2^k pixels, row-major,
    /// for k = 1..=log2(size). Empty when the tile size is not a power of two.
    levels: Vec<Vec<f32>>,
}

impl MaxPyramid {
    pub fn new(tile: Arc<ElevationTile>) -> Self {
        let mut levels: Vec<Vec<f32>> = Vec::new();
        let size = tile.size as usize;
        if size.is_power_of_two() {
            let mut n = size;
            while n > 1 {
                let prev: &[f32] = levels.last().map_or(&tile.data, |v| v);
                let m = n / 2;
                // Elevations are finite: a plain compare (no NaN handling) lets this vectorise.
                let max = |a: f32, b: f32| if a > b { a } else { b };
                let mut next = vec![0f32; m * m];
                for (out, rows) in next.chunks_exact_mut(m).zip(prev.chunks_exact(2 * n)) {
                    let (r0, r1) = rows.split_at(n);
                    for ((o, a), b) in out.iter_mut().zip(r0.chunks_exact(2)).zip(r1.chunks_exact(2)) {
                        *o = max(max(a[0], a[1]), max(b[0], b[1]));
                    }
                }
                levels.push(next);
                n = m;
            }
        }
        Self { tile, levels }
    }

    /// Number of block levels above the pixels (log2 of the tile size).
    pub fn depth(&self) -> u32 {
        self.levels.len() as u32
    }

    /// Maximum of block (`ci`, `cj`) at level `k` (`k = 0` is the pixel itself).
    #[inline]
    pub fn cell(&self, k: u32, ci: u32, cj: u32) -> f32 {
        if k == 0 {
            self.tile.get(ci, cj)
        } else {
            let n = self.tile.size >> k;
            self.levels[k as usize - 1][(cj * n + ci) as usize]
        }
    }

    pub fn bytes(&self) -> usize {
        self.levels.iter().map(|l| l.len() * 4).sum()
    }

    /// The tile the pyramid was built from.
    pub fn tile(&self) -> &Arc<ElevationTile> {
        &self.tile
    }
}

const RECENT: usize = 8;

/// Per-thread handle for rectangle-maximum queries, keeping a few recent pyramids to avoid
/// locking the shared cache (like [`crate::Sampler`]).
pub struct MaxSampler<'a> {
    terrain: &'a Terrain,
    recent: Vec<(TileId, Option<Arc<MaxPyramid>>)>,
    next_slot: usize,
    /// Slot of the last pyramid returned: queries mostly stay in one tile.
    last: usize,
}

impl<'a> MaxSampler<'a> {
    pub fn new(terrain: &'a Terrain) -> Self {
        Self {
            terrain,
            recent: Vec::with_capacity(RECENT),
            next_slot: 0,
            last: 0,
        }
    }

    #[inline]
    fn pyramid(&mut self, id: TileId) -> Option<&MaxPyramid> {
        let i = match self.recent.get(self.last) {
            Some((k, _)) if *k == id => self.last,
            _ => match self.recent.iter().position(|(k, _)| *k == id) {
                Some(i) => i,
                None => self.insert(id),
            },
        };
        self.last = i;
        self.recent[i].1.as_deref()
    }

    #[cold]
    fn insert(&mut self, id: TileId) -> usize {
        let p = self.terrain.max_pyramid(id);
        if self.recent.len() < RECENT {
            self.recent.push((id, p));
            self.recent.len() - 1
        } else {
            let i = self.next_slot;
            self.recent[i] = (id, p);
            self.next_slot = (i + 1) % RECENT;
            i
        }
    }

    /// Upper bound on the pixels in columns `i0..=i1`, rows `j0..=j1` (global pixel indices
    /// at zoom `z`; rows are clamped to the world, columns must not wrap), and on every
    /// bilinear sample a [`crate::Sampler`] takes there at zoom `z`. Where a tile is
    /// absent the sampler falls back to the next coarser zoom at the same point, so this
    /// bounds the matching rectangle there too. `+∞` if no zoom down to the coarsest has
    /// the tiles, or if the rectangle is wider than one tile.
    pub fn rect_max(&mut self, z: u8, i0: i64, i1: i64, j0: i64, j1: i64) -> f32 {
        let s = self.terrain.tile_size() as i64;
        let world = s << z;
        let (rows0, rows1) = (j0, j1);
        let (j0, j1) = (j0.clamp(0, world - 1), j1.clamp(0, world - 1));
        if i0 < 0 || i1 >= world || i1 < i0 || j1 < j0 {
            return f32::INFINITY;
        }
        // (i1 >> k) - (i0 >> k) >= (i1 - i0) >> k, so no k below bit_length(span) - 1 fits.
        let span = (i1 - i0).max(j1 - j0) as u64;
        let mut k = (64 - span.leading_zeros()).saturating_sub(1);
        while (i1 >> k) - (i0 >> k) > 1 || (j1 >> k) - (j0 >> k) > 1 {
            k += 1;
        }
        let cells_per_tile = s >> k;
        if cells_per_tile == 0 {
            return f32::INFINITY;
        }
        // Tile and in-tile cell of a (non-negative) cell index.
        let pow2 = cells_per_tile.count_ones() == 1;
        let shift = cells_per_tile.trailing_zeros();
        let split = |c: i64| -> (u32, u32) {
            if pow2 {
                ((c >> shift) as u32, (c & (cells_per_tile - 1)) as u32)
            } else {
                ((c / cells_per_tile) as u32, (c % cells_per_tile) as u32)
            }
        };
        let mut m = f32::NEG_INFINITY;
        let mut absent = false;
        let (ca, cb) = (i0 >> k, i1 >> k);
        let (ra, rb) = (j0 >> k, j1 >> k);
        for cj in ra..=rb {
            let (ty, y) = split(cj);
            for ci in ca..=cb {
                let (tx, x) = split(ci);
                let Some(p) = self.pyramid(TileId::new(z, tx, ty)) else {
                    absent = true;
                    continue;
                };
                if k > p.depth() {
                    return f32::INFINITY;
                }
                m = m.max(p.cell(k, x, y));
            }
        }
        if absent {
            if z <= self.terrain.min_zoom {
                return f32::INFINITY;
            }
            // A sample at x (pixels floor(x), floor(x) + 1 at zoom z, x in i0..i1) is at
            // x / 2 - 1/4 one zoom coarser, which reads pixels (i0 >> 1) - 1 ..= (i1 >> 1) + 1.
            let coarser = self.rect_max(
                z - 1,
                (i0 >> 1) - 1,
                (i1 >> 1) + 1,
                (rows0 >> 1) - 1,
                (rows1 >> 1) + 1,
            );
            m = m.max(coarser);
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::terrain_from_fn;
    use crate::tile::{mercator_x, mercator_y};

    fn bumpy(lon: f64, lat: f64) -> f32 {
        (1000.0 + 400.0 * (lon * 90.0).sin() * (lat * 70.0).cos() + 50.0 * (lon * 900.0).cos())
            as f32
    }

    #[test]
    fn pyramid_levels_are_block_maxima() {
        let t = terrain_from_fn(bumpy, 12);
        let id = TileId::new(
            10,
            (mercator_x(8.0) * 1024.0) as u32,
            (mercator_y(46.0) * 1024.0) as u32,
        );
        let tile = t.tile(id).unwrap();
        let p = MaxPyramid::new(tile.clone());
        assert_eq!(p.depth(), 8);
        for k in [1u32, 3, 8] {
            let b = 1u32 << k;
            for (ci, cj) in [(0, 0), ((256 >> k) - 1, 0), (0, (256 >> k) / 2)] {
                let mut m = f32::NEG_INFINITY;
                for j in cj * b..(cj + 1) * b {
                    for i in ci * b..(ci + 1) * b {
                        m = m.max(tile.get(i, j));
                    }
                }
                assert_eq!(p.cell(k, ci, cj), m, "k {k} cell {ci},{cj}");
            }
        }
    }

    #[test]
    fn rect_max_bounds_pixels_across_tiles() {
        let t = terrain_from_fn(bumpy, 12);
        let mut ms = MaxSampler::new(&t);
        let mut s = t.sampler();
        let z = 11u8;
        let world = 256i64 << z;
        let ci = (mercator_x(8.0) * world as f64) as i64;
        let cj = (mercator_y(46.0) * world as f64) as i64;
        // Rectangles straddling tile edges, of several sizes.
        for (w, h) in [(1, 1), (3, 7), (40, 5), (200, 130)] {
            let (i0, j0) = (ci - ci % 256 - w / 2, cj - cj % 256 - h / 3);
            let (i1, j1) = (i0 + w, j0 + h);
            let bound = ms.rect_max(z, i0, i1, j0, j1);
            let mut m = f32::NEG_INFINITY;
            for j in j0..=j1 {
                for i in i0..=i1 {
                    m = m.max(s.pixel(z, i, j).unwrap());
                }
            }
            assert!(bound >= m, "{w}x{h}: bound {bound} < max {m}");
            if w == 1 && h == 1 {
                assert_eq!(bound, m, "2x2 pixels are bounded exactly");
            }
        }
        // Wider than one tile: no bound.
        assert_eq!(ms.rect_max(z, ci, ci + 600, cj, cj), f32::INFINITY);
    }

    #[test]
    fn rect_max_bounds_samples_that_fall_back_to_a_coarser_zoom() {
        // No tiles at zoom 13, so samples there come from zoom 12.
        let t = terrain_from_fn(bumpy, 12);
        let mut ms = MaxSampler::new(&t);
        let mut s = t.sampler();
        let z = 13u8;
        let world = 256i64 << z;
        let ci = (mercator_x(8.0) * world as f64) as i64;
        let cj = (mercator_y(46.0) * world as f64) as i64;
        for (w, h) in [(1, 1), (3, 7), (40, 5), (200, 130)] {
            let (i0, j0) = (ci - ci % 256 - w / 2, cj - cj % 256 - h / 3);
            let (i1, j1) = (i0 + w, j0 + h);
            let bound = ms.rect_max(z, i0, i1, j0, j1);
            assert!(bound.is_finite(), "{w}x{h}");
            let mut m = f64::NEG_INFINITY;
            for a in 0..=20 {
                for b in 0..=20 {
                    // Points whose zoom-13 pixels lie in the rectangle: x in i0..i1.
                    let x = i0 as f64 + (i1 - i0) as f64 * a as f64 / 20.0 * 0.999;
                    let y = j0 as f64 + (j1 - j0) as f64 * b as f64 / 20.0 * 0.999;
                    let (mx, my) = ((x + 0.5) / world as f64, (y + 0.5) / world as f64);
                    m = m.max(s.elevation_mercator(mx, my, z).unwrap());
                }
            }
            assert!(bound as f64 >= m, "{w}x{h}: bound {bound} < sample {m}");
        }
    }
}
