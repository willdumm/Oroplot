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
    #[arg(long)]
    frames: PathBuf,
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
    #[arg(long, default_value_t = 4)]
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
    let mut tpl = Vec::with_capacity(n);
    let mut gx = Vec::with_capacity(n);
    let mut gy = Vec::with_capacity(n);
    let mut err = 0f32;
    for l in (0..=top).rev() {
        let s = (1 << l) as f32;
        let (px, py) = (p[0] / s, p[1] / s);
        let (ia, ib) = (&a[l], &b[l]);
        tpl.clear();
        gx.clear();
        gy.clear();
        let (mut gxx, mut gxy, mut gyy) = (0f32, 0f32, 0f32);
        for j in -half..=half {
            for i in -half..=half {
                let (x, y) = (px + i as f32, py + j as f32);
                let t = ia.at(x, y);
                let dx = 0.5 * (ia.at(x + 1.0, y) - ia.at(x - 1.0, y));
                let dy = 0.5 * (ia.at(x, y + 1.0) - ia.at(x, y - 1.0));
                tpl.push(t);
                gx.push(dx);
                gy.push(dy);
                gxx += dx * dx;
                gxy += dx * dy;
                gyy += dy * dy;
            }
        }
        let det = gxx * gyy - gxy * gxy;
        let tr = gxx + gyy;
        let min_eig = 0.5 * (tr - (tr * tr - 4.0 * det).max(0.0).sqrt()) / n as f32;
        if min_eig < 1e-2 {
            return None;
        }
        let tmean = tpl.iter().sum::<f32>() / n as f32;
        for _ in 0..30 {
            let (cx, cy) = (px + d[0], py + d[1]);
            if cx < 1.0 || cy < 1.0 || cx > (ib.w - 2) as f32 || cy > (ib.h - 2) as f32 {
                return None;
            }
            let mut warped = Vec::with_capacity(n);
            for j in -half..=half {
                for i in -half..=half {
                    warped.push(ib.at(cx + i as f32, cy + j as f32));
                }
            }
            let wmean = warped.iter().sum::<f32>() / n as f32;
            let (mut bx, mut by) = (0f32, 0f32);
            err = 0.0;
            for k in 0..n {
                let e = (warped[k] - wmean) - (tpl[k] - tmean);
                bx += e * gx[k];
                by += e * gy[k];
                err += e.abs();
            }
            err /= n as f32;
            let ddx = -(gyy * bx - gxy * by) / det;
            let ddy = -(gxx * by - gxy * bx) / det;
            d[0] += ddx;
            d[1] += ddy;
            if ddx * ddx + ddy * ddy < 1e-4 {
                break;
            }
        }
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

/// Keypoints on pyramid level 1: the strongest per `cell` px cell, skipping occupied and
/// masked cells. Returns full-resolution positions.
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
    let (score, offset) = match detector {
        Detector::ShiTomasi => (shi_tomasi(g, margin), None),
        Detector::Saddle => {
            let (s, o) = saddle(g, margin);
            (s, Some(o))
        }
    };
    let floor = quality * score.iter().cloned().fold(0f32, f32::max);
    let cl = cell / 2; // cell size on level 1
    let (cw, ch) = (w.div_ceil(cl), h.div_ceil(cl));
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
fn saddle(g: &Gray, margin: usize) -> (Vec<f32>, Vec<[f32; 2]>) {
    let (w, h) = (g.w, g.h);
    let k = [1.0, 4.0, 6.0, 4.0, 1.0];
    let mut t = vec![0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut acc = 0.0;
            for (i, kv) in k.iter().enumerate() {
                acc += kv * g.px(x as isize + i as isize - 2, y as isize);
            }
            t[y * w + x] = acc / 16.0;
        }
    }
    let mut b = vec![0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut acc = 0.0;
            for (i, kv) in k.iter().enumerate() {
                let yy = (y as isize + i as isize - 2).clamp(0, h as isize - 1) as usize;
                acc += kv * t[yy * w + x];
            }
            b[y * w + x] = acc / 16.0;
        }
    }
    let mut score = vec![0f32; w * h];
    let mut off = vec![[0f32; 2]; w * h];
    for y in margin..h - margin {
        for x in margin..w - margin {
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
            score[y * w + x] = -det;
            off[y * w + x] = [dx, dy];
        }
    }
    (score, off)
}

/// Shi–Tomasi score: min eigenvalue of the structure tensor from Sobel gradients summed over a
/// 5x5 box.
fn shi_tomasi(g: &Gray, margin: usize) -> Vec<f32> {
    let (w, h) = (g.w, g.h);
    let mut ix = vec![0f32; w * h];
    let mut iy = vec![0f32; w * h];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let p = |dx: isize, dy: isize| g.px(x as isize + dx, y as isize + dy);
            ix[y * w + x] =
                (p(1, -1) + 2.0 * p(1, 0) + p(1, 1)) - (p(-1, -1) + 2.0 * p(-1, 0) + p(-1, 1));
            iy[y * w + x] =
                (p(-1, 1) + 2.0 * p(0, 1) + p(1, 1)) - (p(-1, -1) + 2.0 * p(0, -1) + p(1, -1));
        }
    }
    let r = 2usize;
    let mut score = vec![0f32; w * h];
    for y in margin..h - margin {
        for x in margin..w - margin {
            let (mut a, mut b, mut c) = (0f32, 0f32, 0f32);
            for yy in y - r..=y + r {
                for xx in x - r..=x + r {
                    let (gx, gy) = (ix[yy * w + xx], iy[yy * w + xx]);
                    a += gx * gx;
                    b += gx * gy;
                    c += gy * gy;
                }
            }
            score[y * w + x] = 0.5 * (a + c - ((a - c).powi(2) + 4.0 * b * b).sqrt());
        }
    }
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
    fn new(img: &Gray, p: [f32; 2], half: i32) -> Self {
        let (mut t, mut gx, mut gy) = (Vec::new(), Vec::new(), Vec::new());
        let mut g = [0f32; 3];
        for j in -half..=half {
            for i in -half..=half {
                let (x, y) = (p[0] + i as f32, p[1] + j as f32);
                let dx = 0.5 * (img.at(x + 1.0, y) - img.at(x - 1.0, y));
                let dy = 0.5 * (img.at(x, y + 1.0) - img.at(x, y - 1.0));
                t.push(img.at(x, y));
                gx.push(dx);
                gy.push(dy);
                g[0] += dx * dx;
                g[1] += dx * dy;
                g[2] += dy * dy;
            }
        }
        let mean = t.iter().sum::<f32>() / t.len() as f32;
        Self { t, gx, gy, g, mean }
    }

    /// Lucas–Kanade on one level from `q`: the position in `img` matching the template.
    fn refine(&self, img: &Gray, q: [f32; 2], half: i32) -> Option<([f32; 2], f32)> {
        let n = self.t.len();
        let [gxx, gxy, gyy] = self.g;
        let det = gxx * gyy - gxy * gxy;
        if det <= 0.0 {
            return None;
        }
        let mut c = q;
        let mut err = 0f32;
        let mut warped = vec![0f32; n];
        for _ in 0..20 {
            let mut k = 0;
            for j in -half..=half {
                for i in -half..=half {
                    warped[k] = img.at(c[0] + i as f32, c[1] + j as f32);
                    k += 1;
                }
            }
            let wmean = warped.iter().sum::<f32>() / n as f32;
            let (mut bx, mut by) = (0f32, 0f32);
            err = 0.0;
            for k in 0..n {
                let e = (warped[k] - wmean) - (self.t[k] - self.mean);
                bx += e * self.gx[k];
                by += e * self.gy[k];
                err += e.abs();
            }
            err /= n as f32;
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
}

pub fn run(a: Args) -> Res<()> {
    let t0 = Instant::now();
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let mut names: Vec<String> = fs::read_dir(&a.frames)?
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| {
            let l = n.to_lowercase();
            n.starts_with(&a.prefix)
                && (l.ends_with(".png") || l.ends_with(".jpg") || l.ends_with(".jpeg"))
        })
        .collect();
    names.sort();
    if names.len() < 2 {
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

    let load =
        |name: &str| -> Res<Vec<Gray>> { Ok(pyramid(load_gray(&a.frames.join(name))?, a.levels)) };
    let mut prev = load(&names[0])?;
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
    for (k, name) in names.iter().enumerate().skip(1) {
        let tl = Instant::now();
        let next = load(name)?;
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
        for p in detect(&next, a.cell, &occupied, &masks, a.quality, a.detector) {
            tracks.push(Track {
                obs: vec![(k, p)],
                alive: true,
                anchor: (a.anchor_max > 0.0).then(|| Template::new(&next[0], p, a.half)),
            });
        }
        track_s += tt.elapsed().as_secs_f64();
        prev = next;
    }

    let kept: Vec<&Track> = tracks.iter().filter(|t| t.obs.len() >= 2).collect();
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
    let full = lens.iter().filter(|&&l| l == names.len()).count();
    eprintln!(
        "{} frames {w}x{h}: {} tracks (len median {}, p90 {}, {} span all frames); load {load_s:.1} s, track {track_s:.1} s, total {:.1} s",
        names.len(),
        kept.len(),
        q(0.5),
        q(0.9),
        full,
        t0.elapsed().as_secs_f64()
    );
    Ok(())
}
