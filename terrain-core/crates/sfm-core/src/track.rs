//! Frame-to-frame feature tracks for a short video clip.
//!
//! Pyramidal Lucas–Kanade (KLT) on grayscale frames. Corners (Shi–Tomasi, or
//! Hessian saddle points with [`Detector::Saddle`]) are detected one per grid cell and refilled each frame wherever a cell has no
//! live track, so tracks stay spread over the image. A track ends when it
//! leaves the image, when its patch stops matching (mean absolute error after
//! removing the patch mean), or when tracking back from the new frame does not
//! return to within `fb_max` px of where it started (forward–backward check).

use crate::clock::Instant;
use crate::par::*;
use crate::Res;
use std::fmt::Write as _;

/// Options of [`Tracker`]; the defaults are `sfm-track`'s.
#[derive(Clone)]
pub struct Options {
    /// Grid cell size for detection (px); at most one new corner per cell.
    pub cell: usize,
    /// Pyramid levels above full resolution.
    pub levels: usize,
    /// Half-width of the tracking window (px).
    pub half: i32,
    /// Forward–backward error limit (px).
    pub fb_max: f32,
    /// Refine each position against the track's first patch, ending the track if that moves
    /// it more than this (px); 0 = plain frame-to-frame tracking (drifts).
    pub anchor_max: f32,
    /// Patch mismatch limit: mean absolute error (grey levels 0-255) after removing the mean.
    pub err_max: f32,
    pub detector: Detector,
    /// Corner strength floor, relative to the strongest corner in the frame.
    pub quality: f32,
    /// Rectangles x0, y0, x1, y1 (px) where no corners are detected.
    pub masks: Vec<[f32; 4]>,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            cell: 40,
            levels: 2,
            half: 7,
            fb_max: 0.5,
            anchor_max: 1.5,
            err_max: 10.0,
            detector: Detector::ShiTomasi,
            quality: 0.01,
            masks: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Detector {
    /// Min eigenvalue of the structure tensor.
    ShiTomasi,
    /// Negative Hessian determinant, located to sub-pixel at the gradient zero.
    Saddle,
}

/// Feature tracks over a clip's frames.
#[derive(Clone)]
pub struct Tracks {
    pub width: u32,
    pub height: u32,
    pub frames: Vec<String>,
    /// Per track: (frame, u, v) in frame order, COLMAP pixel convention.
    pub obs: Vec<Vec<(usize, f64, f64)>>,
}

/// Grayscale image, grey levels 0-255.
struct Gray {
    w: usize,
    h: usize,
    d: Vec<f32>,
}

impl Gray {
    #[inline]
    fn px(&self, x: isize, y: isize) -> f32 {
        let x = x.clamp(0, self.w as isize - 1) as usize;
        let y = y.clamp(0, self.h as isize - 1) as usize;
        self.d[y * self.w + x]
    }

    /// Bilinear sample at (x, y), pixel centres at integers.
    #[inline]
    fn at(&self, x: f32, y: f32) -> f32 {
        let (fx, fy) = (x.floor(), y.floor());
        let (ax, ay) = (x - fx, y - fy);
        let (ix, iy) = (fx as isize, fy as isize);
        let a = self.px(ix, iy) * (1.0 - ax) + self.px(ix + 1, iy) * ax;
        let b = self.px(ix, iy + 1) * (1.0 - ax) + self.px(ix + 1, iy + 1) * ax;
        a * (1.0 - ay) + b * ay
    }

    /// Half-size copy after a [1 2 1]/4 blur in each axis.
    fn down(&self) -> Gray {
        let (w, h) = (self.w.div_ceil(2), self.h.div_ceil(2));
        let mut d = vec![0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                let (sx, sy) = (2 * x as isize, 2 * y as isize);
                let mut acc = 0.0;
                for (dy, wy) in [(-1, 1.0), (0, 2.0), (1, 1.0)] {
                    for (dx, wx) in [(-1, 1.0), (0, 2.0), (1, 1.0)] {
                        acc += wx * wy * self.px(sx + dx, sy + dy);
                    }
                }
                d[y * w + x] = acc / 16.0;
            }
        }
        Gray { w, h, d }
    }
}

fn pyramid(g: Gray, levels: usize) -> Vec<Gray> {
    let mut p = vec![g];
    for _ in 0..levels {
        let next = p.last().unwrap().down();
        p.push(next);
    }
    p
}

/// Tracks `p` from `a` into `b` starting from the guess `q` (both full-resolution px).
/// Returns the new position and the final patch error, or `None` if it fails.
fn klt(a: &[Gray], b: &[Gray], p: [f32; 2], q: [f32; 2], half: i32) -> Option<([f32; 2], f32)> {
    let top = a.len() - 1;
    let s = (1 << top) as f32;
    let mut d = [(q[0] - p[0]) / s, (q[1] - p[1]) / s];
    let n = ((2 * half + 1) * (2 * half + 1)) as usize;
    let mut tpl = Template::empty(n);
    let mut buf = Vec::with_capacity(n + 4 * (2 * half as usize + 3));
    let mut err = 0f32;
    for l in (0..=top).rev() {
        let s = (1 << l) as f32;
        let (px, py) = (p[0] / s, p[1] / s);
        tpl.fill(&a[l], [px, py], half, &mut buf);
        let [gxx, gxy, gyy] = tpl.g;
        let det = gxx * gyy - gxy * gxy;
        let tr = gxx + gyy;
        let min_eig = 0.5 * (tr - (tr * tr - 4.0 * det).max(0.0).sqrt()) / n as f32;
        if min_eig < 1e-2 {
            return None;
        }
        let (c, e) = tpl.align(&b[l], [px + d[0], py + d[1]], half, 30, true, &mut buf)?;
        err = e;
        d = [c[0] - px, c[1] - py];
        if l > 0 {
            d = [2.0 * d[0], 2.0 * d[1]];
        }
    }
    let r = [p[0] + d[0], p[1] + d[1]];
    let (w, h) = (a[0].w as f32, a[0].h as f32);
    let m = half as f32 + 2.0;
    if r[0] < m || r[1] < m || r[0] > w - m || r[1] > h - m {
        return None;
    }
    Some((r, err))
}

const LANES: usize = 8;

/// Sum with `LANES` independent accumulators, so the loop vectorizes.
fn lane_sum(v: &[f32]) -> f32 {
    let mut acc = [0f32; LANES];
    let mut it = v.chunks_exact(LANES);
    for c in &mut it {
        for l in 0..LANES {
            acc[l] += c[l];
        }
    }
    acc.iter().sum::<f32>() + it.remainder().iter().sum::<f32>()
}

/// For the residuals e = w - t - off: (Σ e·gx, Σ e·gy, Σ |e|), with `LANES` accumulators.
fn residual_sums(w: &[f32], t: &[f32], gx: &[f32], gy: &[f32], off: f32) -> (f32, f32, f32) {
    let n = t.len();
    let (w, gx, gy) = (&w[..n], &gx[..n], &gy[..n]);
    let (mut sx, mut sy, mut sa) = ([0f32; LANES], [0f32; LANES], [0f32; LANES]);
    let full = n / LANES * LANES;
    for k0 in (0..full).step_by(LANES) {
        for l in 0..LANES {
            let k = k0 + l;
            let e = w[k] - t[k] - off;
            sx[l] += e * gx[k];
            sy[l] += e * gy[k];
            sa[l] += e.abs();
        }
    }
    let (mut bx, mut by, mut ba) = (
        sx.iter().sum::<f32>(),
        sy.iter().sum::<f32>(),
        sa.iter().sum::<f32>(),
    );
    for k in full..n {
        let e = w[k] - t[k] - off;
        bx += e * gx[k];
        by += e * gy[k];
        ba += e.abs();
    }
    (bx, by, ba)
}

/// Samples the (2r+1)² patch centred at `c` (pixel centres at integers) into `out`, row-major.
/// Every sample has the same sub-pixel offset, so away from the border the bilinear weights are
/// shared and the rows are read contiguously.
fn sample_patch(img: &Gray, c: [f32; 2], r: i32, out: &mut Vec<f32>) {
    let m = (2 * r + 1) as usize;
    out.resize(m * m, 0.0);
    let (fx, fy) = (c[0].floor(), c[1].floor());
    let (ax, ay) = (c[0] - fx, c[1] - fy);
    let (x0, y0) = (fx as isize - r as isize, fy as isize - r as isize);
    if x0 >= 0 && y0 >= 0 && x0 as usize + m < img.w && y0 as usize + m < img.h {
        let (bx, by) = (1.0 - ax, 1.0 - ay);
        for (j, o) in out.chunks_exact_mut(m).enumerate() {
            let row = (y0 as usize + j) * img.w + x0 as usize;
            let ra = &img.d[row..row + m + 1];
            let rb = &img.d[row + img.w..row + img.w + m + 1];
            for i in 0..m {
                let a = ra[i] * bx + ra[i + 1] * ax;
                let b = rb[i] * bx + rb[i + 1] * ax;
                o[i] = a * by + b * ay;
            }
        }
    } else {
        let mut k = 0;
        for j in -r..=r {
            for i in -r..=r {
                out[k] = img.at(c[0] + i as f32, c[1] + j as f32);
                k += 1;
            }
        }
    }
}

/// Keypoints on pyramid level 1: the strongest per `cell` px cell, skipping occupied and
/// masked cells (occupied cells are not scored, so the quality floor is relative to the free
/// cells). Returns full-resolution positions.
fn detect(
    pyr: &[Gray],
    cell: usize,
    occupied: &[bool],
    masks: &[[f32; 4]],
    quality: f32,
    detector: Detector,
) -> Vec<[f32; 2]> {
    let g = &pyr[1];
    let (w, h) = (g.w, g.h);
    let margin = 12usize;
    let cl = cell / 2; // cell size on level 1
    let cw = w.div_ceil(cl);
    let want = |x: usize, y: usize| !occupied[(y / cl) * cw + x / cl];
    let (score, offset) = match detector {
        Detector::ShiTomasi => (shi_tomasi(g, margin, &want), None),
        Detector::Saddle => {
            let (s, o) = saddle(g, margin, &want);
            (s, Some(o))
        }
    };
    let floor = quality * score.iter().cloned().fold(0f32, f32::max);
    let ch = h.div_ceil(cl);
    let mut best: Vec<(f32, usize)> = vec![(floor, usize::MAX); cw * ch];
    for y in margin..h - margin {
        for x in margin..w - margin {
            let s = score[y * w + x];
            let c = (y / cl) * cw + x / cl;
            if s > best[c].0 {
                best[c] = (s, y * w + x);
            }
        }
    }
    let mut out = Vec::new();
    for (c, &(_, i)) in best.iter().enumerate() {
        if i == usize::MAX || occupied[c] {
            continue;
        }
        let o = offset.as_ref().map_or([0.0, 0.0], |o| o[i]);
        let (x, y) = (((i % w) as f32 + o[0]) * 2.0, ((i / w) as f32 + o[1]) * 2.0);
        if masks
            .iter()
            .any(|m| x >= m[0] && x <= m[2] && y >= m[1] && y <= m[3])
        {
            continue;
        }
        out.push([x, y]);
    }
    out
}

/// Saddle score on a [1 4 6 4 1]/16-blurred copy of `g`: -det(H) where the Hessian determinant
/// is negative (0 elsewhere), and each pixel's sub-pixel offset to the gradient zero, -H⁻¹∇I.
/// Pixels whose saddle centre lies more than 0.5 px away score 0 (a neighbour holds it).
fn saddle(
    g: &Gray,
    margin: usize,
    want: &(dyn Fn(usize, usize) -> bool + Sync),
) -> (Vec<f32>, Vec<[f32; 2]>) {
    let (w, h) = (g.w, g.h);
    let k = [1.0, 4.0, 6.0, 4.0, 1.0];
    let mut t = vec![0f32; w * h];
    t.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for x in 0..w {
            let mut acc = 0.0;
            for (i, kv) in k.iter().enumerate() {
                acc += kv * g.px(x as isize + i as isize - 2, y as isize);
            }
            row[x] = acc / 16.0;
        }
    });
    let mut b = vec![0f32; w * h];
    b.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for x in 0..w {
            let mut acc = 0.0;
            for (i, kv) in k.iter().enumerate() {
                let yy = (y as isize + i as isize - 2).clamp(0, h as isize - 1) as usize;
                acc += kv * t[yy * w + x];
            }
            row[x] = acc / 16.0;
        }
    });
    let mut score = vec![0f32; w * h];
    let mut off = vec![[0f32; 2]; w * h];
    score
        .par_chunks_mut(w)
        .zip(off.par_chunks_mut(w))
        .enumerate()
        .filter(|(y, _)| *y >= margin && *y < h - margin)
        .for_each(|(y, (srow, orow))| {
            for x in margin..w - margin {
                if !want(x, y) {
                    continue;
                }
                let p = |dx: isize, dy: isize| {
                    b[(y as isize + dy) as usize * w + (x as isize + dx) as usize]
                };
                let c = p(0, 0);
                let (gx, gy) = (0.5 * (p(1, 0) - p(-1, 0)), 0.5 * (p(0, 1) - p(0, -1)));
                let hxx = p(1, 0) - 2.0 * c + p(-1, 0);
                let hyy = p(0, 1) - 2.0 * c + p(0, -1);
                let hxy = 0.25 * (p(1, 1) - p(1, -1) - p(-1, 1) + p(-1, -1));
                let det = hxx * hyy - hxy * hxy;
                if det >= 0.0 {
                    continue;
                }
                let dx = -(hyy * gx - hxy * gy) / det;
                let dy = -(hxx * gy - hxy * gx) / det;
                if dx.abs() > 0.5 || dy.abs() > 0.5 {
                    continue;
                }
                srow[x] = -det;
                orow[x] = [dx, dy];
            }
        });
    (score, off)
}

/// Shi–Tomasi score: min eigenvalue of the structure tensor from Sobel gradients summed over a
/// 5x5 box.
fn shi_tomasi(g: &Gray, margin: usize, want: &(dyn Fn(usize, usize) -> bool + Sync)) -> Vec<f32> {
    let (w, h) = (g.w, g.h);
    let mut ix = vec![0f32; w * h];
    let mut iy = vec![0f32; w * h];
    ix.par_chunks_mut(w)
        .zip(iy.par_chunks_mut(w))
        .enumerate()
        .filter(|(y, _)| *y >= 1 && *y < h - 1)
        .for_each(|(y, (rx, ry))| {
            for x in 1..w - 1 {
                let p = |dx: isize, dy: isize| g.px(x as isize + dx, y as isize + dy);
                rx[x] =
                    (p(1, -1) + 2.0 * p(1, 0) + p(1, 1)) - (p(-1, -1) + 2.0 * p(-1, 0) + p(-1, 1));
                ry[x] =
                    (p(-1, 1) + 2.0 * p(0, 1) + p(1, 1)) - (p(-1, -1) + 2.0 * p(0, -1) + p(1, -1));
            }
        });
    let r = 2usize;
    let mut score = vec![0f32; w * h];
    score
        .par_chunks_mut(w)
        .enumerate()
        .filter(|(y, _)| *y >= margin && *y < h - margin)
        .for_each(|(y, row)| {
            for x in margin..w - margin {
                if !want(x, y) {
                    continue;
                }
                let (mut a, mut b, mut c) = (0f32, 0f32, 0f32);
                for yy in y - r..=y + r {
                    for xx in x - r..=x + r {
                        let (gx, gy) = (ix[yy * w + xx], iy[yy * w + xx]);
                        a += gx * gx;
                        b += gx * gy;
                        c += gy * gy;
                    }
                }
                row[x] = 0.5 * (a + c - ((a - c).powi(2) + 4.0 * b * b).sqrt());
            }
        });
    score
}

struct Track {
    obs: Vec<(usize, [f32; 2])>,
    alive: bool,
    /// The patch where the track started, for drift-free refinement.
    anchor: Option<Template>,
}

/// A full-resolution patch with its gradients and Gauss–Newton matrix.
struct Template {
    t: Vec<f32>,
    gx: Vec<f32>,
    gy: Vec<f32>,
    g: [f32; 3],
    mean: f32,
}

impl Template {
    fn empty(n: usize) -> Self {
        Self {
            t: Vec::with_capacity(n),
            gx: Vec::with_capacity(n),
            gy: Vec::with_capacity(n),
            g: [0.0; 3],
            mean: 0.0,
        }
    }

    fn new(img: &Gray, p: [f32; 2], half: i32) -> Self {
        let n = ((2 * half + 1) * (2 * half + 1)) as usize;
        let mut t = Self::empty(n);
        t.fill(img, p, half, &mut Vec::new());
        t
    }

    /// Samples the patch at `p` with central-difference gradients (from one patch one pixel
    /// wider on each side).
    fn fill(&mut self, img: &Gray, p: [f32; 2], half: i32, buf: &mut Vec<f32>) {
        sample_patch(img, p, half + 1, buf);
        let m = (2 * half + 3) as usize;
        let k = (2 * half + 1) as usize;
        self.t.clear();
        self.gx.clear();
        self.gy.clear();
        let mut g = [0f32; 3];
        for j in 1..=k {
            for i in 1..=k {
                let dx = 0.5 * (buf[j * m + i + 1] - buf[j * m + i - 1]);
                let dy = 0.5 * (buf[(j + 1) * m + i] - buf[(j - 1) * m + i]);
                self.t.push(buf[j * m + i]);
                self.gx.push(dx);
                self.gy.push(dy);
                g[0] += dx * dx;
                g[1] += dx * dy;
                g[2] += dy * dy;
            }
        }
        self.g = g;
        self.mean = self.t.iter().sum::<f32>() / self.t.len() as f32;
    }

    /// Lucas–Kanade on one level from `q`: the position in `img` matching the template, and the
    /// final mean absolute error. With `bounded`, fails once the window centre leaves the image.
    fn align(
        &self,
        img: &Gray,
        q: [f32; 2],
        half: i32,
        iters: usize,
        bounded: bool,
        buf: &mut Vec<f32>,
    ) -> Option<([f32; 2], f32)> {
        let n = self.t.len();
        let [gxx, gxy, gyy] = self.g;
        let det = gxx * gyy - gxy * gxy;
        if det <= 0.0 {
            return None;
        }
        let mut c = q;
        let mut err = 0f32;
        for _ in 0..iters {
            if bounded
                && (c[0] < 1.0
                    || c[1] < 1.0
                    || c[0] > (img.w - 2) as f32
                    || c[1] > (img.h - 2) as f32)
            {
                return None;
            }
            sample_patch(img, c, half, buf);
            let off = lane_sum(buf) / n as f32 - self.mean;
            let (bx, by, ea) = residual_sums(buf, &self.t, &self.gx, &self.gy, off);
            err = ea / n as f32;
            let ddx = -(gyy * bx - gxy * by) / det;
            let ddy = -(gxx * by - gxy * bx) / det;
            c[0] += ddx;
            c[1] += ddy;
            if ddx * ddx + ddy * ddy < 1e-4 {
                break;
            }
        }
        Some((c, err))
    }

    /// Lucas–Kanade on full resolution from `q` (see `align`).
    fn refine(&self, img: &Gray, q: [f32; 2], half: i32) -> Option<([f32; 2], f32)> {
        self.align(img, q, half, 20, false, &mut Vec::new())
    }
}

/// A grey frame and its blurred half-size copies.
pub struct Pyramid(Vec<Gray>);

impl Pyramid {
    /// From 8-bit grey pixels, row-major. `levels` as in [`Options`].
    pub fn new(w: usize, h: usize, grey: &[u8], levels: usize) -> Res<Self> {
        if grey.len() != w * h {
            return Err(format!("frame: {} bytes for {w}x{h} pixels", grey.len()).into());
        }
        if w < 64 || h < 64 {
            return Err(format!("frame: {w}x{h} is too small to track").into());
        }
        let d = grey.iter().copied().map(f32::from).collect();
        Ok(Self(pyramid(Gray { w, h, d }, levels.max(1))))
    }
}

/// Tracks features through a clip's frames, pushed one at a time.
pub struct Tracker {
    o: Options,
    prev: Option<Pyramid>,
    size: (usize, usize),
    tracks: Vec<Track>,
    tracked: usize,
    /// Seconds spent tracking (detection included) and detecting.
    pub track_s: f64,
    pub detect_s: f64,
}

impl Tracker {
    pub fn new(o: Options) -> Self {
        Self {
            o,
            prev: None,
            size: (0, 0),
            tracks: Vec::new(),
            tracked: 0,
            track_s: 0.0,
            detect_s: 0.0,
        }
    }

    /// Adds frame `k` of the clip; frames come in order, some may be left out.
    pub fn push(&mut self, k: usize, next: Pyramid) -> Res<()> {
        let (w, h) = (next.0[0].w, next.0[0].h);
        let a = &self.o;
        let (cw, ch) = (w.div_ceil(a.cell), h.div_ceil(a.cell));
        self.tracked += 1;
        let Some(prev) = &self.prev else {
            self.size = (w, h);
            self.tracks = detect(
                &next.0,
                a.cell,
                &vec![false; cw * ch],
                &a.masks,
                a.quality,
                a.detector,
            )
            .into_iter()
            .map(|p| Track {
                obs: vec![(k, p)],
                alive: true,
                anchor: (a.anchor_max > 0.0).then(|| Template::new(&next.0[0], p, a.half)),
            })
            .collect();
            self.prev = Some(next);
            return Ok(());
        };
        if (w, h) != self.size {
            return Err(format!("frame {k} is {w}x{h}, the first is {:?}", self.size).into());
        }
        let cell_of = |p: [f32; 2]| {
            let (x, y) = (
                p[0].max(0.0) as usize / a.cell,
                p[1].max(0.0) as usize / a.cell,
            );
            y.min(ch - 1) * cw + x.min(cw - 1)
        };
        let tt = Instant::now();
        let (prev, img) = (&prev.0, &next.0);
        let moved: Vec<Option<[f32; 2]>> = self
            .tracks
            .par_iter()
            .map(|t| {
                if !t.alive {
                    return None;
                }
                let n = t.obs.len();
                let p = t.obs[n - 1].1;
                // Constant-velocity guess.
                let guess = if n >= 2 {
                    let o = t.obs[n - 2].1;
                    [2.0 * p[0] - o[0], 2.0 * p[1] - o[1]]
                } else {
                    p
                };
                let (q, e) = klt(prev, img, p, guess, a.half)?;
                if e > a.err_max {
                    return None;
                }
                let (back, _) = klt(img, prev, q, p, a.half)?;
                let fb = ((back[0] - p[0]).powi(2) + (back[1] - p[1]).powi(2)).sqrt();
                if fb > a.fb_max {
                    return None;
                }
                // Refine against the first patch: frame-to-frame errors do not accumulate.
                match &t.anchor {
                    Some(tpl) => {
                        let (r, e) = tpl.refine(&img[0], q, a.half)?;
                        let shift = ((r[0] - q[0]).powi(2) + (r[1] - q[1]).powi(2)).sqrt();
                        (shift <= a.anchor_max && e <= a.err_max).then_some(r)
                    }
                    None => Some(q),
                }
            })
            .collect();
        let td = Instant::now();
        let mut occupied = vec![false; cw * ch];
        for (t, m) in self.tracks.iter_mut().zip(moved) {
            match m {
                Some(q) => {
                    t.obs.push((k, q));
                    occupied[cell_of(q)] = true;
                }
                None => t.alive = false,
            }
        }
        for p in detect(img, a.cell, &occupied, &a.masks, a.quality, a.detector) {
            self.tracks.push(Track {
                obs: vec![(k, p)],
                alive: true,
                anchor: (a.anchor_max > 0.0).then(|| Template::new(&img[0], p, a.half)),
            });
        }
        self.detect_s += td.elapsed().as_secs_f64();
        self.track_s += tt.elapsed().as_secs_f64();
        self.prev = Some(next);
        Ok(())
    }

    /// The frames pushed so far, and the tracks alive in the last of them.
    pub fn progress(&self) -> (usize, usize) {
        (self.tracked, self.tracks.iter().filter(|t| t.alive).count())
    }

    /// The tracks seen in two frames or more, positions rounded to 0.001 px (as in
    /// [`Tracks::to_csv`]). `frames` names every frame of the clip.
    pub fn finish(self, frames: Vec<String>) -> Res<Tracks> {
        if frames.len() < 2 {
            return Err("need at least two frames".into());
        }
        // KLT positions are pixel-centre-at-integer; COLMAP uses integer + 0.5.
        let round = |v: f32| -> Res<f64> { Ok(format!("{:.3}", v + 0.5).parse()?) };
        let obs = self
            .tracks
            .iter()
            .filter(|t| t.obs.len() >= 2)
            .map(|t| {
                t.obs
                    .iter()
                    .map(|(f, p)| Ok((*f, round(p[0])?, round(p[1])?)))
                    .collect()
            })
            .collect::<Res<Vec<Vec<_>>>>()?;
        if obs.is_empty() {
            return Err("no track survived two frames (motion too large for KLT?)".into());
        }
        Ok(Tracks {
            width: self.size.0 as u32,
            height: self.size.1 as u32,
            frames,
            obs,
        })
    }
}

impl Tracks {
    /// A header line `# width height` and one line `# frames name,name,...`, then
    /// `track,frame,u,v` rows (pixel centres at integer + 0.5, as in COLMAP).
    pub fn to_csv(&self) -> String {
        let mut csv = format!(
            "# {} {}\n# frames {}\ntrack,frame,u,v\n",
            self.width,
            self.height,
            self.frames.join(",")
        );
        for (i, o) in self.obs.iter().enumerate() {
            for (f, u, v) in o {
                writeln!(csv, "{i},{f},{u:.3},{v:.3}").expect("write to a String");
            }
        }
        csv
    }

    pub fn parse(text: &str) -> Res<Tracks> {
        let mut lines = text.lines();
        let size: Vec<u32> = lines
            .next()
            .ok_or("empty tracks file")?
            .trim_start_matches('#')
            .split_whitespace()
            .map(|t| t.parse())
            .collect::<Result<_, _>>()?;
        let frames: Vec<String> = lines
            .next()
            .ok_or("no frames line")?
            .trim_start_matches("# frames ")
            .split(',')
            .map(str::to_owned)
            .collect();
        let mut obs: Vec<Vec<(usize, f64, f64)>> = Vec::new();
        for l in lines.skip(1) {
            let t: Vec<&str> = l.split(',').collect();
            if t.len() != 4 {
                continue;
            }
            let id: usize = t[0].parse()?;
            if id >= obs.len() {
                obs.resize(id + 1, Vec::new());
            }
            obs[id].push((t[1].parse()?, t[2].parse()?, t[3].parse()?));
        }
        Ok(Tracks {
            width: size[0],
            height: size[1],
            frames,
            obs,
        })
    }
}
