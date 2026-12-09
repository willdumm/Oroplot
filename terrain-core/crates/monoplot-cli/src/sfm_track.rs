//! `sfm-track`: frame-to-frame feature tracks for a short video clip.
//!
//! Pyramidal Lucas–Kanade (KLT) on grayscale frames. Corners (Shi–Tomasi, or
//! Hessian saddle points with `--detector saddle`) are detected one per grid cell and refilled each frame wherever a cell has no
//! live track, so tracks stay spread over the image. A track ends when it
//! leaves the image, when its patch stops matching (mean absolute error after
//! removing the patch mean), or when tracking back from the new frame does not
//! return to within `--fb-max` px of where it started (forward–backward check).
//!
//! Output `tracks.csv`: a header line `# width height` and one line
//! `# frames name,name,...`, then `track,frame,u,v` rows (pixel centres at
//! integer + 0.5, as in COLMAP).

use crate::common::Res;
use clap::Args as ClapArgs;
use rayon::prelude::*;
use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;
use std::time::Instant;

#[derive(ClapArgs)]
pub struct Args {
    /// Directory of frames (PNG or JPEG), processed in name order.
    #[arg(long, required_unless_present = "video", conflicts_with = "video")]
    frames: Option<PathBuf>,
    /// Video file, decoded by ffmpeg to grey frames over a pipe (no frame files). Frames are
    /// named f001.png, f002.png, ... in tracks.csv, as `ffmpeg ... f%03d.png` would name them.
    #[arg(long)]
    video: Option<PathBuf>,
    /// ffmpeg executable for --video (ffprobe, for --step, is looked up next to it).
    #[arg(long, default_value = "ffmpeg")]
    ffmpeg: String,
    /// Track only the frames `sfm-ba --frame-step N` keeps: every Nth counted from the middle
    /// frame, plus the first and last. tracks.csv still lists every frame.
    #[arg(long, default_value_t = 1)]
    step: usize,
    /// Only use names starting with this prefix (e.g. "f" to skip a still in the same folder).
    #[arg(long, default_value = "")]
    prefix: String,
    /// Output CSV.
    #[arg(long)]
    out: PathBuf,
    /// Grid cell size for detection (px); at most one new corner per cell.
    #[arg(long, default_value_t = 40)]
    cell: usize,
    /// Pyramid levels above full resolution.
    #[arg(long, default_value_t = 2)]
    levels: usize,
    /// Half-width of the tracking window (px).
    #[arg(long, default_value_t = 7)]
    half: i32,
    /// Forward–backward error limit (px).
    #[arg(long, default_value_t = 0.5)]
    fb_max: f64,
    /// Refine each position against the track's first patch, ending the track if that moves
    /// it more than this (px); 0 = plain frame-to-frame tracking (drifts).
    #[arg(long, default_value_t = 1.5)]
    anchor_max: f32,
    /// Patch mismatch limit: mean absolute error (grey levels 0-255) after removing the mean.
    #[arg(long, default_value_t = 10.0)]
    err_max: f32,
    /// Keypoint detector: Shi–Tomasi (min eigenvalue of the structure tensor) or saddle points
    /// (negative Hessian determinant, located to sub-pixel at the gradient zero).
    #[arg(long, value_enum, default_value_t = Detector::ShiTomasi)]
    detector: Detector,
    /// Corner strength floor, relative to the strongest corner in the frame.
    #[arg(long, default_value_t = 0.01)]
    quality: f32,
    /// Rectangles X0,Y0,X1,Y1 (px) where no corners are detected; repeatable.
    #[arg(long, allow_hyphen_values = true)]
    mask: Vec<String>,
    /// Rayon threads.
    #[arg(long, default_value_t = 2)]
    threads: usize,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Detector {
    ShiTomasi,
    Saddle,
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

fn load_gray(path: &std::path::Path) -> Res<Gray> {
    let img = image::open(path)
        .map_err(|e| format!("{}: {e}", path.display()))?
        .into_luma8();
    Ok(Gray {
        w: img.width() as usize,
        h: img.height() as usize,
        d: img.into_raw().into_iter().map(f32::from).collect(),
    })
}

/// Video frame count from the container (ffprobe next to `ffmpeg`, else on PATH).
fn probe_frame_count(ffmpeg: &str, video: &std::path::Path) -> Res<usize> {
    let probe = match ffmpeg.strip_suffix("ffmpeg") {
        Some(dir) if !dir.is_empty() => format!("{dir}ffprobe"),
        _ => "ffprobe".to_string(),
    };
    let out = std::process::Command::new(&probe)
        .args(["-v", "error", "-select_streams", "v:0", "-count_packets"])
        .args(["-show_entries", "stream=nb_read_packets", "-of", "csv=p=0"])
        .arg(video)
        .output()
        .map_err(|e| format!("{probe}: {e}"))?;
    let s = String::from_utf8_lossy(&out.stdout);
    // csv output can carry trailing empty fields ("87,").
    s.split(|c: char| c == ',' || c.is_whitespace())
        .find(|t| !t.is_empty())
        .unwrap_or("")
        .parse()
        .map_err(|_| format!("{probe}: no frame count for {} ({s:?})", video.display()).into())
}

/// Reads one binary 8-bit PGM (P5) from a stream; `None` at a clean end of stream.
fn read_pgm(r: &mut impl std::io::BufRead) -> Res<Option<Gray>> {
    let mut fields: Vec<String> = Vec::new();
    let mut tok = Vec::new();
    // Header: magic, width, height, maxval, separated by whitespace (comments start with '#'),
    // then exactly one whitespace byte before the pixels.
    while fields.len() < 4 {
        let mut b = [0u8];
        if r.read(&mut b)? == 0 {
            return if fields.is_empty() && tok.is_empty() {
                Ok(None)
            } else {
                Err("truncated PGM header".into())
            };
        }
        if b[0] == b'#' && tok.is_empty() {
            r.read_until(b'\n', &mut Vec::new())?;
        } else if b[0].is_ascii_whitespace() {
            if !tok.is_empty() {
                fields.push(String::from_utf8_lossy(&tok).into_owned());
                tok.clear();
            }
        } else {
            tok.push(b[0]);
        }
    }
    let num = |i: usize| {
        fields[i]
            .parse::<usize>()
            .map_err(|_| format!("bad PGM header {fields:?}"))
    };
    if fields[0] != "P5" || num(3)? > 255 {
        return Err(format!("expected an 8-bit P5 PGM, got {fields:?}").into());
    }
    let (w, h) = (num(1)?, num(2)?);
    let mut buf = vec![0u8; w * h];
    r.read_exact(&mut buf)?;
    Ok(Some(Gray {
        w,
        h,
        d: buf.into_iter().map(f32::from).collect(),
    }))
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

pub fn run(a: Args) -> Res<()> {
    let t0 = Instant::now();
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let mut names: Vec<String> = match &a.frames {
        Some(dir) => fs::read_dir(dir)?
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| {
                let l = n.to_lowercase();
                n.starts_with(&a.prefix)
                    && (l.ends_with(".png") || l.ends_with(".jpg") || l.ends_with(".jpeg"))
            })
            .collect(),
        None => Vec::new(),
    };
    names.sort();
    if a.frames.is_some() && names.len() < 2 {
        return Err("need at least two frames".into());
    }
    let masks: Vec<[f32; 4]> = a
        .mask
        .iter()
        .map(|m| {
            let v: Vec<f32> = m
                .split(',')
                .map(|t| t.trim().parse().unwrap_or(0.0))
                .collect();
            if v.len() == 4 {
                Ok([v[0], v[1], v[2], v[3]])
            } else {
                Err(format!("--mask X0,Y0,X1,Y1, got '{m}'"))
            }
        })
        .collect::<Result<_, _>>()?;

    // Frames to track: all, or with --step the ones sfm-ba --frame-step keeps (every step-th
    // counted from the middle frame, plus the first and last), which needs the frame count.
    let n_known = match (&a.frames, &a.video) {
        (Some(_), _) => Some(names.len()),
        (None, Some(video)) if a.step > 1 => Some(probe_frame_count(&a.ffmpeg, video)?),
        _ => None,
    };
    let step = a.step.max(1);
    let keep = move |k: usize| match n_known {
        Some(n) if step > 1 => k == 0 || k + 1 == n || k.abs_diff(n / 2) % step == 0,
        _ => true,
    };
    // Decode frames and build pyramids of the kept ones on a separate thread, ahead of the
    // tracking. The loader returns the number of frames in the clip.
    let (tx, rx) = std::sync::mpsc::sync_channel::<Result<(usize, Vec<Gray>), String>>(2);
    let levels = a.levels;
    let send = move |k: usize, g: Res<Gray>| {
        tx.send(
            g.map(|g| (k, pyramid(g, levels)))
                .map_err(|e| e.to_string()),
        )
        .is_ok()
    };
    let loader: std::thread::JoinHandle<Result<usize, String>> = match (&a.frames, &a.video) {
        (Some(dir), _) => {
            let (dir, list) = (dir.clone(), names.clone());
            std::thread::spawn(move || {
                for (k, n) in list.iter().enumerate() {
                    if keep(k) && !send(k, load_gray(&dir.join(n))) {
                        break;
                    }
                }
                Ok(list.len())
            })
        }
        (None, Some(video)) => {
            let mut child = std::process::Command::new(&a.ffmpeg)
                .args(["-v", "error", "-i"])
                .arg(video)
                .args([
                    "-map", "0:v:0", "-fps_mode", "passthrough", "-f", "image2pipe", "-c:v",
                    "pgm", "-pix_fmt", "gray", "-",
                ])
                .stdout(std::process::Stdio::piped())
                .spawn()
                .map_err(|e| format!("{}: {e}", a.ffmpeg))?;
            let out = child.stdout.take().expect("piped stdout");
            std::thread::spawn(move || {
                let mut r = std::io::BufReader::with_capacity(1 << 20, out);
                let mut k = 0;
                loop {
                    match read_pgm(&mut r) {
                        Ok(Some(g)) => {
                            if keep(k) && !send(k, Ok(g)) {
                                break;
                            }
                            k += 1;
                        }
                        Ok(None) => break,
                        Err(e) => {
                            send(k, Err(e));
                            break;
                        }
                    }
                }
                drop(r);
                let st = child.wait().map_err(|e| e.to_string())?;
                if !st.success() {
                    Err(format!("ffmpeg: {st}"))
                } else if n_known.is_some_and(|n| n != k) {
                    Err(format!("ffprobe counted {n_known:?} frames, ffmpeg decoded {k}"))
                } else {
                    Ok(k)
                }
            })
        }
        (None, None) => unreachable!("clap requires --frames or --video"),
    };
    let (_, mut prev) = rx.recv().map_err(|_| "no frames decoded")??;
    let (w, h) = (prev[0].w, prev[0].h);
    let (cw, ch) = (w.div_ceil(a.cell), h.div_ceil(a.cell));
    let cell_of = |p: [f32; 2]| {
        let (x, y) = (
            p[0].max(0.0) as usize / a.cell,
            p[1].max(0.0) as usize / a.cell,
        );
        y.min(ch - 1) * cw + x.min(cw - 1)
    };
    let mut tracks: Vec<Track> = detect(
        &prev,
        a.cell,
        &vec![false; cw * ch],
        &masks,
        a.quality,
        a.detector,
    )
    .into_iter()
    .map(|p| Track {
        obs: vec![(0, p)],
        alive: true,
        anchor: (a.anchor_max > 0.0).then(|| Template::new(&prev[0], p, a.half)),
    })
    .collect();
    let mut load_s = 0.0;
    let mut track_s = 0.0;
    let mut detect_s = 0.0;
    let mut tracked = 1;
    loop {
        let tl = Instant::now();
        let Ok(next) = rx.recv() else { break };
        let (k, next) = next?;
        tracked += 1;
        load_s += tl.elapsed().as_secs_f64();
        let tt = Instant::now();
        let (fb_max, err_max, half) = (a.fb_max as f32, a.err_max, a.half);
        let anchor_max = a.anchor_max;
        let moved: Vec<Option<[f32; 2]>> = pool.install(|| {
            tracks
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
                    let (q, e) = klt(&prev, &next, p, guess, half)?;
                    if e > err_max {
                        return None;
                    }
                    let (back, _) = klt(&next, &prev, q, p, half)?;
                    let fb = ((back[0] - p[0]).powi(2) + (back[1] - p[1]).powi(2)).sqrt();
                    if fb > fb_max {
                        return None;
                    }
                    // Refine against the first patch: frame-to-frame errors do not accumulate.
                    match &t.anchor {
                        Some(tpl) => {
                            let (r, e) = tpl.refine(&next[0], q, half)?;
                            let shift = ((r[0] - q[0]).powi(2) + (r[1] - q[1]).powi(2)).sqrt();
                            (shift <= anchor_max && e <= err_max).then_some(r)
                        }
                        None => Some(q),
                    }
                })
                .collect()
        });
        let td = Instant::now();
        let mut occupied = vec![false; cw * ch];
        for (t, m) in tracks.iter_mut().zip(moved) {
            match m {
                Some(q) => {
                    t.obs.push((k, q));
                    occupied[cell_of(q)] = true;
                }
                None => t.alive = false,
            }
        }
        for p in pool.install(|| detect(&next, a.cell, &occupied, &masks, a.quality, a.detector)) {
            tracks.push(Track {
                obs: vec![(k, p)],
                alive: true,
                anchor: (a.anchor_max > 0.0).then(|| Template::new(&next[0], p, a.half)),
            });
        }
        detect_s += td.elapsed().as_secs_f64();
        track_s += tt.elapsed().as_secs_f64();
        prev = next;
    }

    // The loop ends when the loader closes the channel.
    let n = loader.join().map_err(|_| "frame loader panicked")??;
    if a.frames.is_none() {
        names = (1..=n).map(|i| format!("f{i:03}.png")).collect();
    }
    if names.len() < 2 {
        return Err("need at least two frames".into());
    }
    let kept: Vec<&Track> = tracks.iter().filter(|t| t.obs.len() >= 2).collect();
    if kept.is_empty() {
        return Err("no track survived two frames (motion too large for KLT?)".into());
    }
    let mut csv = format!("# {w} {h}\n# frames {}\ntrack,frame,u,v\n", names.join(","));
    for (i, t) in kept.iter().enumerate() {
        for (f, p) in &t.obs {
            // KLT positions are pixel-centre-at-integer; COLMAP uses integer + 0.5.
            writeln!(csv, "{i},{f},{:.3},{:.3}", p[0] + 0.5, p[1] + 0.5)?;
        }
    }
    fs::write(&a.out, csv)?;
    let mut lens: Vec<usize> = kept.iter().map(|t| t.obs.len()).collect();
    lens.sort_unstable();
    let q = |f: f64| lens[((lens.len() - 1) as f64 * f) as usize];
    let full = lens.iter().filter(|&&l| l == tracked).count();
    eprintln!(
        "{} frames {w}x{h}: {} tracks (len median {}, p90 {}, {} span all frames); load {load_s:.1} s, track {track_s:.1} s (detect {detect_s:.1} s), total {:.1} s",
        names.len(),
        kept.len(),
        q(0.5),
        q(0.9),
        full,
        t0.elapsed().as_secs_f64()
    );
    Ok(())
}
