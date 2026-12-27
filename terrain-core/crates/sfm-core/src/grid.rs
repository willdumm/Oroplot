//! Terrain heights on a square grid around the block, with blurred copies for the coarse
//! levels of the registration.

use crate::par::*;
use geo_util::{EnuFrame, LonLatAlt};
use nalgebra::Vector3;
use std::ops::Range;
use std::sync::{Arc, OnceLock};

/// Terrain height (ENU up of the surface, m) on a square grid of the local ENU plane.
#[derive(Clone)]
pub struct Grid {
    pub half: f64,
    pub step: f64,
    pub n: usize,
    pub(crate) z: Cells,
}

/// A grid's heights: all of them, or computed a chunk at a time on first use (refinement reads
/// only the parts of the fine levels near its candidates).
#[derive(Clone)]
pub(crate) enum Cells {
    Dense(Arc<Vec<f32>>),
    Lazy(Arc<Lazy>),
}

/// The heights of an `n`×`n` grid in square chunks of `CHUNK` cells, each with one more row
/// and column (shared with the next chunk) so that a cell's four corners are in one chunk.
pub(crate) struct Lazy {
    n: usize,
    /// Chunks per side.
    nc: usize,
    chunks: Vec<OnceLock<Vec<f32>>>,
    fill: Fill,
}

/// What a lazy grid's chunks hold.
enum Fill {
    /// The DEM.
    Dem(DemNodes),
    /// [`Grid::blurred`] of another grid of the same nodes, with these box half-widths.
    Blur { src: Cells, radii: [usize; 3] },
}

pub(crate) const CHUNK: usize = 256;

impl Lazy {
    fn new(n: usize, fill: Fill) -> Self {
        let nc = (n - 1).div_ceil(CHUNK);
        Self {
            n,
            nc,
            chunks: (0..nc * nc).map(|_| OnceLock::new()).collect(),
            fill,
        }
    }

    /// The first node of chunk `c` along an axis and its width in nodes.
    fn span(&self, c: usize) -> (usize, usize) {
        let c0 = c * CHUNK;
        (c0, (self.n - 1 - c0).min(CHUNK) + 1)
    }

    /// Chunk (cx, cy), row-major with its own width.
    fn chunk(&self, cx: usize, cy: usize) -> &[f32] {
        self.chunks[cy * self.nc + cx].get_or_init(|| {
            let ((x0, w), (y0, h)) = (self.span(cx), self.span(cy));
            match &self.fill {
                Fill::Dem(d) => d.block(x0..x0 + w, y0..y0 + h),
                Fill::Blur { src, radii } => blur_block(src, self.n, *radii, x0, w, y0, h),
            }
        })
    }
}

impl Cells {
    /// The heights of columns `xs` in rows `ys` of the `n`×`n` grid, row-major.
    pub(crate) fn region(&self, n: usize, xs: Range<usize>, ys: Range<usize>) -> Vec<f32> {
        let mut out = Vec::with_capacity(xs.len() * ys.len());
        for y in ys {
            match self {
                Cells::Dense(z) => out.extend_from_slice(&z[y * n + xs.start..y * n + xs.end]),
                Cells::Lazy(l) => {
                    // The last node of a chunk is also the first of the next: take each from
                    // the lower chunk, except on the grid's last row or column.
                    let cy = (y / CHUNK).min(l.nc - 1);
                    let mut x = xs.start;
                    while x < xs.end {
                        let cx = (x / CHUNK).min(l.nc - 1);
                        let (x0, w) = l.span(cx);
                        let end = xs.end.min(x0 + w);
                        let row = (y - cy * CHUNK) * w;
                        out.extend_from_slice(&l.chunk(cx, cy)[row + x - x0..row + end - x0]);
                        x = end;
                    }
                }
            }
        }
        out
    }
}

/// [`Grid::blurred`] of `src` (an `n`×`n` grid) at the `w`×`h` nodes from (x0, y0): the blur of
/// a copy reaching the boxes' total radius further each way (or to the grid's edge, where the
/// edge values repeat as in the whole grid's blur), cut back.
fn blur_block(
    src: &Cells,
    n: usize,
    radii: [usize; 3],
    x0: usize,
    w: usize,
    y0: usize,
    h: usize,
) -> Vec<f32> {
    let halo: usize = radii.iter().sum();
    let (ex0, ey0) = (x0.saturating_sub(halo), y0.saturating_sub(halo));
    let (ex1, ey1) = ((x0 + w + halo).min(n), (y0 + h + halo).min(n));
    let (ew, eh) = (ex1 - ex0, ey1 - ey0);
    let mut a = src.region(n, ex0..ex1, ey0..ey1);
    let mut t = vec![0f32; ew];
    for row in a.chunks_mut(ew) {
        for r in radii {
            box_pass_1(row, &mut t, r);
            row.copy_from_slice(&t);
        }
    }
    let mut t = vec![0f32; a.len()];
    for r in radii {
        box_pass(&a, &mut t, eh, ew, r);
        std::mem::swap(&mut a, &mut t);
    }
    let (dx, dy) = (x0 - ex0, y0 - ey0);
    (0..h)
        .flat_map(|i| a[(dy + i) * ew + dx..][..w].iter().copied())
        .collect()
}

/// The ENU <-> geodetic conversions of a grid's nodes. They are smooth, so they are done
/// exactly on a lattice every `LAT` nodes and interpolated bilinearly in between (error
/// ~ (LAT·step)² / R, millimetres).
struct DemNodes {
    terrain: Arc<terrain::Terrain>,
    zoom: u8,
    /// Lattice nodes per side.
    m: usize,
    /// Each lattice node's (Web Mercator x, y; ENU height of the sea-level surface).
    nodes: Vec<[f64; 3]>,
}

const LAT: usize = 16;

impl DemNodes {
    fn new(
        terrain: &Arc<terrain::Terrain>,
        frame: &EnuFrame,
        half: f64,
        step: f64,
        n: usize,
    ) -> Self {
        // The zoom whose pixel is nearest the step (in ratio): a finer one is only point-sampled
        // (aliased, and costs four times the tile decodes per zoom), a coarser one loses detail.
        let lat = frame.enu_to_geodetic(&Vector3::zeros()).lat;
        let px0 = terrain::tile::pixel_size(lat, 0, terrain.tile_size());
        let zoom = (px0 / step)
            .log2()
            .round()
            .clamp(0.0, terrain.max_zoom() as f64) as u8;
        let m = (n - 1) / LAT + 2;
        let nodes = (0..m * m)
            .into_par_iter()
            .map(|k| {
                let east = -half + (k % m * LAT) as f64 * step;
                let north = -half + (k / m * LAT) as f64 * step;
                // The surface point's ENU height: convert at sea level, then shift up by
                // the elevation (the tilt of the up axis over a few km is negligible).
                let g = frame.enu_to_geodetic(&Vector3::new(east, north, 0.0));
                let base = frame.geodetic_to_enu(LonLatAlt::new(g.lon, g.lat, 0.0)).z;
                [
                    terrain::tile::mercator_x(g.lon),
                    terrain::tile::mercator_y(g.lat),
                    base,
                ]
            })
            .collect();
        Self {
            terrain: terrain.clone(),
            zoom,
            m,
            nodes,
        }
    }

    /// The heights of columns `xs` in rows `ys`, row-major.
    fn block(&self, xs: Range<usize>, ys: Range<usize>) -> Vec<f32> {
        let (m, zoom) = (self.m, self.zoom);
        let mut s = self.terrain.sampler();
        let mut out = Vec::with_capacity(xs.len() * ys.len());
        // The lattice columns this block needs.
        let (i0, i1) = (xs.start / LAT, (xs.end - 1) / LAT + 2);
        for iy in ys {
            let (j, fy) = (iy / LAT, (iy % LAT) as f64 / LAT as f64);
            // The lattice interpolated to this row once; then linearly along it.
            let (r0, r1) = (
                &self.nodes[j * m..][i0..i1],
                &self.nodes[(j + 1) * m..][i0..i1],
            );
            let r: Vec<[f64; 3]> = r0
                .iter()
                .zip(r1)
                .map(|(a, b)| [0, 1, 2].map(|c| a[c] * (1.0 - fy) + b[c] * fy))
                .collect();
            out.extend(xs.clone().map(|ix| {
                let (i, fx) = (ix / LAT - i0, (ix % LAT) as f64 / LAT as f64);
                let (a, b) = (r[i], r[i + 1]);
                let v = |c: usize| a[c] * (1.0 - fx) + b[c] * fx;
                let h = s.elevation_mercator(v(0), v(1), zoom).unwrap_or(0.0);
                let base = v(2);
                (base + h) as f32
            }));
        }
        out
    }
}

impl Grid {
    pub fn new(half: f64, step: f64, n: usize, z: Vec<f32>) -> Self {
        Self {
            half,
            step,
            n,
            z: Cells::Dense(Arc::new(z)),
        }
    }

    /// All the heights, row-major; panics for a lazy grid.
    pub fn dense(&self) -> &[f32] {
        match &self.z {
            Cells::Dense(z) => z,
            Cells::Lazy(_) => panic!("a lazy grid has no dense heights"),
        }
    }

    /// The heights holding node (ix, iy), which must not be on the last row or column: the
    /// slice, the node's index in it and its row stride.
    #[inline]
    fn cell(&self, ix: usize, iy: usize) -> (&[f32], usize, usize) {
        match &self.z {
            Cells::Dense(z) => (z, iy * self.n + ix, self.n),
            Cells::Lazy(l) => {
                let (cx, cy) = (ix / CHUNK, iy / CHUNK);
                let w = l.span(cx).1;
                (l.chunk(cx, cy), (iy - cy * CHUNK) * w + ix - cx * CHUNK, w)
            }
        }
    }

    /// Every node's height, row by row from the south-west corner.
    pub fn heights(&self) -> Vec<f32> {
        self.z.region(self.n, 0..self.n, 0..self.n)
    }

    /// The DEM on nodes `step` apart within ±`half` of the frame's origin.
    pub fn sample(terrain: &Arc<terrain::Terrain>, frame: &EnuFrame, half: f64, step: f64) -> Self {
        let n = (2.0 * half / step) as usize + 1;
        let d = DemNodes::new(terrain, frame, half, step, n);
        let rows: Vec<Vec<f32>> = (0..n)
            .into_par_iter()
            .map(|iy| d.block(0..n, iy..iy + 1))
            .collect();
        Self::new(half, step, n, rows.concat())
    }

    /// Looks up only every `LAT`th node of [`Self::sample`], far closer together than its
    /// tiles are wide: a cheap way to ask a terrain that loads on demand for those tiles.
    /// Returns whether the terrain has a height at any of them.
    pub fn request(
        terrain: &Arc<terrain::Terrain>,
        frame: &EnuFrame,
        half: f64,
        step: f64,
    ) -> bool {
        let n = (2.0 * half / step) as usize + 1;
        let d = DemNodes::new(terrain, frame, half, step, n);
        // The nodes looked up are the lattice's own.
        (0..n.div_ceil(LAT))
            .into_par_iter()
            .map(|j| {
                let mut s = terrain.sampler();
                let row = &d.nodes[j * d.m..][..n.div_ceil(LAT)];
                // Every node, found or not: each lookup asks for its tile.
                row.iter()
                    .filter(|v| s.elevation_mercator(v[0], v[1], d.zoom).is_some())
                    .count()
            })
            .sum::<usize>()
            > 0
    }

    /// [`Self::sample`], a chunk at a time on first use.
    pub fn lazy_sample(
        terrain: &Arc<terrain::Terrain>,
        frame: &EnuFrame,
        half: f64,
        step: f64,
    ) -> Self {
        let n = (2.0 * half / step) as usize + 1;
        let d = DemNodes::new(terrain, frame, half, step, n);
        Self {
            half,
            step,
            n,
            z: Cells::Lazy(Arc::new(Lazy::new(n, Fill::Dem(d)))),
        }
    }

    /// The half-widths of the three box passes of [`Self::blurred`].
    fn box_radii(&self, sigma: f64) -> [usize; 3] {
        let s = sigma / self.step;
        // Three box passes whose variances (w² − 1)/12 sum to s² (Kovesi): odd widths w and
        // w + 2, so that the blur is close to σ at any step.
        let wl = ((4.0 * s * s + 1.0).sqrt().floor() as usize).max(1);
        let wl = if wl % 2 == 0 { wl - 1 } else { wl };
        let m = ((12.0 * s * s - 3.0 * (wl * wl) as f64 - 12.0 * wl as f64 - 9.0)
            / (-4.0 * wl as f64 - 4.0))
            .round()
            .clamp(0.0, 3.0) as usize;
        std::array::from_fn(|i| if i < m { wl / 2 } else { wl / 2 + 1 })
    }

    /// [`Self::blurred`], a chunk at a time on first use.
    pub fn lazily_blurred(&self, sigma: f64) -> Self {
        let fill = Fill::Blur {
            src: self.z.clone(),
            radii: self.box_radii(sigma),
        };
        Self {
            half: self.half,
            step: self.step,
            n: self.n,
            z: Cells::Lazy(Arc::new(Lazy::new(self.n, fill))),
        }
    }

    /// Gaussian blur with standard deviation `sigma` (m), as three box passes per axis.
    pub fn blurred(&self, sigma: f64) -> Self {
        let n = self.n;
        let radii = self.box_radii(sigma);
        let mut z: Vec<f32> = self.dense().to_vec();
        // The east and north passes commute, so all three east passes run on each row while it
        // is in cache, then all three north passes on bands of columns copied into a scratch.
        z.par_chunks_mut(n).for_each_init(
            || vec![0f32; n],
            |tmp, row| {
                for r in radii {
                    box_pass(row, tmp, n, 1, r);
                    row.copy_from_slice(tmp);
                }
            },
        );
        const BAND: usize = 64;
        let bands: Vec<Vec<f32>> = (0..n.div_ceil(BAND))
            .into_par_iter()
            .map(|b| {
                let (c0, c1) = (b * BAND, ((b + 1) * BAND).min(n));
                let bw = c1 - c0;
                let mut a: Vec<f32> = (0..n)
                    .flat_map(|i| z[i * n + c0..i * n + c1].iter().copied())
                    .collect();
                let mut t = vec![0f32; a.len()];
                for r in radii {
                    box_pass(&a, &mut t, n, bw, r);
                    std::mem::swap(&mut a, &mut t);
                }
                a
            })
            .collect();
        for (b, a) in bands.iter().enumerate() {
            let (c0, bw) = (b * BAND, a.len() / n);
            for i in 0..n {
                z[i * n + c0..i * n + c0 + bw].copy_from_slice(&a[i * bw..(i + 1) * bw]);
            }
        }
        Self::new(self.half, self.step, n, z)
    }

    /// The mean over each `k`×`k` box (`k` odd) centred on every `k`-th node (edge values
    /// repeated): a grid `k` times coarser with the same origin, for a blur far wider than
    /// `k` steps. The box adds a variance of (k² − 1)/12 steps² per axis.
    #[cfg(test)]
    pub fn downsampled(&self, k: usize) -> Self {
        assert!(k % 2 == 1);
        let (n, h) = (self.n, (k / 2) as isize);
        let m = (n - 1) / k + 1;
        let clamp = |i: isize| i.clamp(0, n as isize - 1) as usize;
        let z = self.dense();
        let rows: Vec<Vec<f32>> = (0..m)
            .into_par_iter()
            .map(|iy| {
                let mut acc = vec![0f64; m];
                for d in -h..=h {
                    let row = &z[clamp((iy * k) as isize + d) * n..][..n];
                    for (ix, a) in acc.iter_mut().enumerate() {
                        for e in -h..=h {
                            *a += row[clamp((ix * k) as isize + e)] as f64;
                        }
                    }
                }
                acc.iter().map(|a| (a / (k * k) as f64) as f32).collect()
            })
            .collect();
        Self::new(self.half, self.step * k as f64, m, rows.concat())
    }

    /// Bilinear height at (east, north); `None` outside the grid.
    #[inline]
    /// Terrain slope (∂h/∂e, ∂h/∂n) by central differences over one grid step; zero off
    /// the grid.
    pub fn gradient(&self, e: f64, n: f64) -> (f64, f64) {
        let h = self.step;
        match (
            self.at(e + h, n),
            self.at(e - h, n),
            self.at(e, n + h),
            self.at(e, n - h),
        ) {
            (Some(a), Some(b), Some(c), Some(d)) => ((a - b) / (2.0 * h), (c - d) / (2.0 * h)),
            _ => (0.0, 0.0),
        }
    }

    pub fn at(&self, e: f64, nn: f64) -> Option<f64> {
        let x = (e + self.half) / self.step;
        let y = (nn + self.half) / self.step;
        let last = (self.n - 1) as f64;
        if !(x >= 0.0 && y >= 0.0 && x < last && y < last) {
            return None;
        }
        let (ix, iy) = (x as usize, y as usize);
        let (fx, fy) = (x - ix as f64, y - iy as f64);
        let (z, i, w) = self.cell(ix, iy);
        let a = z[i] as f64 * (1.0 - fx) + z[i + 1] as f64 * fx;
        let b = z[i + w] as f64 * (1.0 - fx) + z[i + w + 1] as f64 * fx;
        Some(a * (1.0 - fy) + b * fy)
    }

    /// [`Self::at`] and its gradient (∂h/∂e, ∂h/∂n) within the same cell.
    #[inline]
    pub fn at_grad(&self, e: f64, nn: f64) -> Option<(f64, f64, f64)> {
        let x = (e + self.half) / self.step;
        let y = (nn + self.half) / self.step;
        let last = (self.n - 1) as f64;
        if !(x >= 0.0 && y >= 0.0 && x < last && y < last) {
            return None;
        }
        let (ix, iy) = (x as usize, y as usize);
        let (fx, fy) = (x - ix as f64, y - iy as f64);
        let (z, i, w) = self.cell(ix, iy);
        let (z00, z10) = (z[i] as f64, z[i + 1] as f64);
        let (z01, z11) = (z[i + w] as f64, z[i + w + 1] as f64);
        let a = z00 * (1.0 - fx) + z10 * fx;
        let b = z01 * (1.0 - fx) + z11 * fx;
        let de = ((z10 - z00) * (1.0 - fy) + (z11 - z01) * fy) / self.step;
        Some((a * (1.0 - fy) + b * fy, de, (b - a) / self.step))
    }
}

/// One box pass of half-width `r` (edge values repeated) along the `n` rows of `src`, each
/// `b` values wide (`b` independent sequences, interleaved), into `dst`.
fn box_pass(src: &[f32], dst: &mut [f32], n: usize, b: usize, r: usize) {
    if b == 1 {
        return box_pass_1(&src[..n], &mut dst[..n], r);
    }
    let w = (2 * r + 1) as f64;
    let row = |i: isize| &src[i.clamp(0, n as isize - 1) as usize * b..][..b];
    let mut acc = vec![0f64; b];
    for i in -(r as isize)..=(r as isize) {
        for (a, v) in acc.iter_mut().zip(row(i)) {
            *a += *v as f64;
        }
    }
    for i in 0..n {
        for (o, a) in dst[i * b..(i + 1) * b].iter_mut().zip(&acc) {
            *o = (*a / w) as f32;
        }
        let (add, sub) = (
            row(i as isize + r as isize + 1),
            row(i as isize - r as isize),
        );
        for ((a, p), m) in acc.iter_mut().zip(add).zip(sub) {
            *a += *p as f64 - *m as f64;
        }
    }
}

/// [`box_pass`] along one sequence (`b` = 1), with the same arithmetic in the same order: the
/// general loop's per-element slices cost several times the sums themselves.
fn box_pass_1(src: &[f32], dst: &mut [f32], r: usize) {
    let n = src.len();
    let w = (2 * r + 1) as f64;
    let at = |i: isize| src[i.clamp(0, n as isize - 1) as usize] as f64;
    let mut acc = 0f64;
    for i in -(r as isize)..=(r as isize) {
        acc += at(i);
    }
    let r = r as isize;
    for (i, o) in dst.iter_mut().enumerate() {
        *o = (acc / w) as f32;
        let i = i as isize;
        acc += at(i + r + 1) - at(i - r);
    }
}

/// [`Grid::at`] for fixed points shifted by every offset of a lattice whose step is `k`
/// grid steps: a point's cell fractions are the same at every offset, so its cell and
/// weights are found once and an offset only shifts the index.
pub struct LatticeLookup<'g> {
    grid: &'g Grid,
    k: i64,
    /// Each point's position in grid steps at offset (0, 0).
    g: Vec<[f64; 2]>,
    /// Its cell's first node index and its fractions within the cell.
    cell: Vec<(i64, [f64; 2])>,
    /// The bounds of `g`.
    lo: [f64; 2],
    hi: [f64; 2],
}

impl<'g> LatticeLookup<'g> {
    pub fn new(grid: &'g Grid, k: i64, pts: impl IntoIterator<Item = [f64; 2]>) -> Self {
        let g: Vec<[f64; 2]> = pts
            .into_iter()
            .map(|[e, n]| [(e + grid.half) / grid.step, (n + grid.half) / grid.step])
            .collect();
        let cell = g
            .iter()
            .map(|&[x, y]| {
                let (ix, iy) = (x.floor(), y.floor());
                (iy as i64 * grid.n as i64 + ix as i64, [x - ix, y - iy])
            })
            .collect();
        let bound = |pick: fn(f64, f64) -> f64, init: f64| {
            g.iter()
                .fold([init; 2], |b, p| [pick(b[0], p[0]), pick(b[1], p[1])])
        };
        Self {
            grid,
            k,
            lo: bound(f64::min, f64::INFINITY),
            hi: bound(f64::max, f64::NEG_INFINITY),
            g,
            cell,
        }
    }

    /// Whether `Grid::at` finds a height for every point at lattice offset (i, j).
    pub fn covers(&self, i: i64, j: i64) -> bool {
        let last = (self.grid.n - 1) as f64;
        let (di, dj) = ((self.k * i) as f64, (self.k * j) as f64);
        self.lo[0] + di >= 0.0
            && self.lo[1] + dj >= 0.0
            && self.hi[0] + di < last
            && self.hi[1] + dj < last
    }

    /// Point `p`'s height at offset (i, j), which `covers` must have accepted.
    #[inline]
    pub fn at(&self, p: usize, i: i64, j: i64) -> f64 {
        let n = self.grid.n;
        let (c, [fx, fy]) = self.cell[p];
        let idx = (c + self.k * (j * n as i64 + i)) as usize;
        let z = self.grid.dense();
        let a = z[idx] as f64 * (1.0 - fx) + z[idx + 1] as f64 * fx;
        let b = z[idx + n] as f64 * (1.0 - fx) + z[idx + n + 1] as f64 * fx;
        a * (1.0 - fy) + b * fy
    }

    /// Point `p`'s height at offset (i, j); `None` off the grid.
    pub fn at_checked(&self, p: usize, i: i64, j: i64) -> Option<f64> {
        let last = (self.grid.n - 1) as f64;
        let [x, y] = self.g[p];
        let (x, y) = (x + (self.k * i) as f64, y + (self.k * j) as f64);
        (x >= 0.0 && y >= 0.0 && x < last && y < last).then(|| self.at(p, i, j))
    }
}
