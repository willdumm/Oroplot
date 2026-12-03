//! Photo skyline detection: per-image sky/ground colour models refined by EM around a
//! globally optimal (dynamic-programming) boundary path.

use crate::{ImageRef, Skyline};

/// Options for [`detect_skyline`].
#[derive(Clone, Copy, Debug)]
pub struct DetectOptions {
    /// Images wider than this are box-downscaled by an integer factor first.
    pub max_width: u32,
    /// Rounds of "fit colour models to the current segmentation, then re-solve the path".
    pub iterations: usize,
    /// Path cost per working-resolution row of vertical change between adjacent columns.
    pub smoothness: f32,
    /// Maximum path cost of one column-to-column jump (lets cliffs and sharp peaks through).
    pub max_step_cost: f32,
    /// Weight of the colour edge across the boundary, relative to the region terms.
    pub edge_weight: f32,
    /// Weight of the "darker than the smooth sky brightness" term.
    pub fit_weight: f32,
    /// Weight of the fixed "textured pixels are not sky" term.
    pub texture_weight: f32,
    /// Local texture (summed colour difference to two neighbours, 0..1 scale) below which
    /// a pixel is smooth enough for sky.
    pub texture_floor: f32,
    /// The sky model learns only from pixels at least this fraction of the height above the
    /// current boundary, so a hazy range wrongly above it cannot teach the model it is sky.
    pub sky_margin: f32,
    /// Pixels darker than the fitted sky by more than this many noise scales get no sky
    /// evidence from the colour histograms.
    pub dark_override: f32,
    /// The sky-brightness fit uses only sky pixels in the upper this-fraction of each
    /// column's sky, so a hazy range just above a wrong (nearer) boundary does not
    /// pull the fit towards itself.
    pub fit_core: f32,
    /// Clamp of the colour-histogram log-odds per pixel.
    pub max_log_odds: f32,
    /// Snap each row to the strongest colour edge nearby at input resolution (when the
    /// image was downscaled).
    pub refine: bool,
    /// Columns whose confidence is below this are `None`.
    pub min_confidence: f32,
}

impl Default for DetectOptions {
    fn default() -> Self {
        DetectOptions {
            max_width: 512,
            iterations: 3,
            smoothness: 0.3,
            max_step_cost: 8.0,
            edge_weight: 6.0,
            fit_weight: 1.0,
            texture_weight: 1.0,
            texture_floor: 0.03,
            sky_margin: 0.01,
            dark_override: 4.0,
            fit_core: 0.8,
            max_log_odds: 5.0,
            refine: true,
            min_confidence: 0.2,
        }
    }
}

impl DetectOptions {
    /// Applies `key=value` overrides separated by commas (for tuning tools), e.g.
    /// `"smoothness=0.5,iterations=4"`.
    pub fn with_overrides(mut self, spec: &str) -> Result<Self, String> {
        for kv in spec.split(',').filter(|s| !s.trim().is_empty()) {
            let (k, v) = kv
                .split_once('=')
                .ok_or_else(|| format!("expected key=value, got {kv:?}"))?;
            let (k, v) = (k.trim(), v.trim());
            let num = |v: &str| v.parse::<f64>().map_err(|e| format!("{k}: {e}"));
            match k {
                "max_width" => self.max_width = num(v)? as u32,
                "iterations" => self.iterations = num(v)? as usize,
                "smoothness" => self.smoothness = num(v)? as f32,
                "max_step_cost" => self.max_step_cost = num(v)? as f32,
                "edge_weight" => self.edge_weight = num(v)? as f32,
                "fit_weight" => self.fit_weight = num(v)? as f32,
                "max_log_odds" => self.max_log_odds = num(v)? as f32,
                "dark_override" => self.dark_override = num(v)? as f32,
                "fit_core" => self.fit_core = num(v)? as f32,
                "sky_margin" => self.sky_margin = num(v)? as f32,
                "texture_weight" => self.texture_weight = num(v)? as f32,
                "texture_floor" => self.texture_floor = num(v)? as f32,
                "min_confidence" => self.min_confidence = num(v)? as f32,
                "refine" => self.refine = num(v)? != 0.0,
                _ => return Err(format!("unknown detector option {k:?}")),
            }
        }
        Ok(self)
    }
}

type Rgb = [f32; 3];

/// Box-downscales by an integer factor so the width is at most `max_width`.
fn downsample(img: &ImageRef, max_width: u32) -> (Vec<Rgb>, usize, usize, usize) {
    let (w, h, bpp) = (img.width as usize, img.height as usize, img.format.bytes());
    let f = w.div_ceil(max_width.max(1) as usize).clamp(1, w.min(h));
    let (dw, dh) = (w / f, h / f);
    let mut out = Vec::with_capacity(dw * dh);
    let norm = 1.0 / (255.0 * (f * f) as f32);
    let mut acc = vec![[0.0f32; 3]; dw];
    for y in 0..dh {
        acc.fill([0.0; 3]);
        for yy in y * f..(y + 1) * f {
            let row = &img.data[yy * w * bpp..];
            for (x, a) in acc.iter_mut().enumerate() {
                for xx in x * f..(x + 1) * f {
                    let p = &row[xx * bpp..xx * bpp + 3];
                    a[0] += f32::from(p[0]);
                    a[1] += f32::from(p[1]);
                    a[2] += f32::from(p[2]);
                }
            }
        }
        out.extend(acc.iter().map(|a| a.map(|v| v * norm)));
    }
    (out, dw, dh, f)
}

fn dist(a: Rgb, b: Rgb) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Histogram bins per colour channel.
const Q: usize = 16;
/// Texture bins (local gradient magnitude).
const T: usize = 3;
const BINS: usize = Q * Q * Q * T;

/// Local texture per pixel. The raw gradient is the colour difference to the right and lower
/// neighbours. Per axis, take the smoother of the two 4-pixel half-windows on either side
/// (excluding the pixel itself); the texture is the larger of the two axes' values. Sky (clear
/// or cloudy) is smooth at working resolution; rock and snow are not. A sky pixel next to
/// terrain has a smooth side on both axes at any skyline slope, so terrain texture does not
/// bleed into it, while a pixel inside a thin textured strip (a distant range) keeps the
/// texture along the strip.
fn texture(rgb: &[Rgb], w: usize, h: usize) -> Vec<f32> {
    const R: usize = 4;
    let g: Vec<f32> = (0..w * h)
        .map(|i| {
            let (x, y) = (i % w, i / w);
            let r = if x + 1 < w { i + 1 } else { i - 1 };
            let d = if y + 1 < h { i + w } else { i - w };
            dist(rgb[i], rgb[r]) + dist(rgb[i], rgb[d])
        })
        .collect();
    let mut out = vec![0.0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let side = |xs: &mut dyn Iterator<Item = usize>| {
                let (mut s, mut n) = (0.0f32, 0u32);
                for i in xs {
                    s += g[i];
                    n += 1;
                }
                if n == 0 {
                    f32::INFINITY
                } else {
                    s / n as f32
                }
            };
            let vert = side(&mut (y.saturating_sub(R)..y).map(|yy| yy * w + x))
                .min(side(&mut (y + 1..(y + 1 + R).min(h)).map(|yy| yy * w + x)));
            let horiz = side(&mut (x.saturating_sub(R)..x).map(|xx| y * w + xx))
                .min(side(&mut (x + 1..(x + 1 + R).min(w)).map(|xx| y * w + xx)));
            let t = match (vert.is_finite(), horiz.is_finite()) {
                (true, true) => vert.max(horiz),
                (true, false) => vert,
                (false, true) => horiz,
                (false, false) => 0.0,
            };
            out[y * w + x] = t;
        }
    }
    out
}

/// Colour-and-texture bin of every pixel.
fn bin_indices(rgb: &[Rgb], tex: &[f32]) -> Vec<u16> {
    let q = |v: f32| ((v * Q as f32) as usize).min(Q - 1);
    rgb.iter()
        .zip(tex)
        .map(|(p, &g)| {
            let t = if g < 0.02 {
                0
            } else if g < 0.06 {
                1
            } else {
                2
            };
            ((((q(p[0]) * Q) + q(p[1])) * Q + q(p[2])) * T + t) as u16
        })
        .collect()
}

/// Normalised, slightly blurred log-density of a weighted histogram.
fn log_density(hist: &[f32]) -> Vec<f32> {
    // [1, 2, 1] blur along each colour axis (texture axis untouched).
    let mut h = hist.to_vec();
    for stride in [Q * Q * T, Q * T, T] {
        let src = h.clone();
        for (i, v) in h.iter_mut().enumerate() {
            let c = (i / stride) % Q;
            let mut s = 2.0 * src[i];
            let mut n = 2.0;
            if c > 0 {
                s += src[i - stride];
                n += 1.0;
            }
            if c + 1 < Q {
                s += src[i + stride];
                n += 1.0;
            }
            *v = s / n;
        }
    }
    let total: f32 = h.iter().sum::<f32>();
    let alpha = 0.5 * total.max(1.0) / BINS as f32 + 1e-3;
    let norm = total + alpha * BINS as f32;
    h.iter().map(|&v| ((v + alpha) / norm).ln()).collect()
}

/// Per-pixel weights for the sky and ground models from the current boundary per column.
/// The top band counts as sky where it is smooth enough for sky (texture below twice the
/// floor, so cloud edges still count but a mountain reaching the top of the frame does not
/// teach the model that rock is sky) and the bottom band as
/// ground, so a wrong first segmentation cannot teach the models that sky is ground (or
/// the reverse).
fn class_weights<'a>(
    w: usize,
    h: usize,
    tex: &'a [f32],
    tex_floor: f32,
    path: Option<&'a [usize]>,
    sky_margin: usize,
    ground_margin: usize,
    band: &'a [Option<(usize, usize)>],
) -> impl Fn(usize, usize) -> (f32, f32) + 'a {
    let (top, bottom) = ((h / 10).max(2), h - (h / 4).max(2));
    move |x, y| {
        let (s, g) = match path {
            None => (false, false),
            Some(p) => (y + sky_margin < p[x], y >= p[x] + ground_margin),
        };
        let smooth = tex[y * w + x] < 2.0 * tex_floor;
        match band.get(x).copied().flatten() {
            // Banded: sky is learnt only from just above the band (half its width), so a
            // wing or cloud higher up does not teach the sky model; ground from below it.
            Some((lo, hi)) => {
                let near = y + (hi - lo).div_ceil(2).max(2) >= lo;
                let seed = y < lo && near && smooth;
                (
                    f32::from(u8::from((s && near) || seed)),
                    f32::from(u8::from(g || y >= hi)),
                )
            }
            None => {
                let seed = y < top && smooth;
                (
                    f32::from(u8::from(s || seed)),
                    f32::from(u8::from(g || y >= bottom)),
                )
            }
        }
    }
}

fn lum([r, g, b]: Rgb) -> f32 {
    0.299 * r + 0.587 * g + 0.114 * b
}

/// Robust least-squares fit of a smooth sky brightness `l(x, y)` (quadratic in both) to the
/// sky pixels. Returns, per pixel, how much darker than the fitted sky it is, in units of the
/// sky's robust noise scale (negative where brighter). Distant ridges stay darker than the sky
/// behind them however hazy, while clouds and sun glare are brighter, so only darkness counts.
fn sky_darkness(rgb: &[Rgb], w: usize, h: usize, sky: &dyn Fn(usize, usize) -> bool) -> Vec<f32> {
    const K: usize = 6;
    let basis = |x: usize, y: usize| {
        let (u, v) = (
            2.0 * x as f64 / w as f64 - 1.0,
            2.0 * y as f64 / h as f64 - 1.0,
        );
        [1.0, u, v, u * u, u * v, v * v]
    };
    let step = ((w * h) / 20000).max(1);
    let samples: Vec<usize> = (0..w * h)
        .step_by(step)
        .filter(|&i| sky(i % w, i / w))
        .collect();
    if samples.len() < 50 {
        return vec![0.0; w * h];
    }
    let mut weights = vec![1.0f64; samples.len()];
    let mut coef = [0.0f64; K];
    let mut sigma = 0.0f32;
    let pred = |coef: &[f64; K], x: usize, y: usize| {
        let f = basis(x, y);
        (0..K).map(|k| coef[k] * f[k]).sum::<f64>() as f32
    };
    // Iteratively reweighted: each Tukey round sheds more of the clouds and mislabelled
    // terrain, which can take many rounds when they cover a large share of the samples.
    const MAX_ROUNDS: usize = 20;
    for round in 0..MAX_ROUNDS {
        let mut a = [[0.0f64; K]; K];
        let mut b = [0.0f64; K];
        for (&i, &wt) in samples.iter().zip(&weights) {
            let f = basis(i % w, i / w);
            let l = f64::from(lum(rgb[i]));
            for r in 0..K {
                for c in 0..K {
                    a[r][c] += wt * f[r] * f[c];
                }
                b[r] += wt * f[r] * l;
            }
        }
        for r in 0..K {
            a[r][r] += 1e-6 * (1.0 + a[r][r]);
        }
        coef = solve_spd(a, b);
        let res: Vec<f32> = samples
            .iter()
            .map(|&i| lum(rgb[i]) - pred(&coef, i % w, i / w))
            .collect();
        let mut abs: Vec<f32> = res.iter().map(|r| r.abs()).collect();
        abs.sort_by(f32::total_cmp);
        let prev = sigma;
        sigma = (abs[abs.len() / 2] * 1.4826).max(0.01);
        if round + 1 == MAX_ROUNDS || (prev - sigma).abs() < 0.01 * sigma {
            break;
        }
        for (wt, r) in weights.iter_mut().zip(&res) {
            let z = f64::from(r / (4.0 * sigma));
            *wt = if z.abs() < 1.0 {
                (1.0 - z * z).powi(2)
            } else {
                0.0
            };
        }
    }
    (0..w * h)
        .map(|i| (pred(&coef, i % w, i / w) - lum(rgb[i])) / sigma)
        .collect()
}

/// Solves `a x = b` for a small symmetric positive-definite `a` (Cholesky).
fn solve_spd<const K: usize>(a: [[f64; K]; K], b: [f64; K]) -> [f64; K] {
    let mut l = [[0.0f64; K]; K];
    for i in 0..K {
        for j in 0..=i {
            let s: f64 = a[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            l[i][j] = if i == j {
                s.max(1e-12).sqrt()
            } else {
                s / l[j][j]
            };
        }
    }
    let mut y = [0.0f64; K];
    for i in 0..K {
        y[i] = (b[i] - (0..i).map(|k| l[i][k] * y[k]).sum::<f64>()) / l[i][i];
    }
    let mut x = [0.0f64; K];
    for i in (0..K).rev() {
        x[i] = (y[i] - (i + 1..K).map(|k| l[k][i] * x[k]).sum::<f64>()) / l[i][i];
    }
    x
}

/// Min-plus transform of `prev` with cost `lam * |dr|` truncated at `cap`.
fn transition(prev: &[f32], lam: f32, cap: f32, f: &mut Vec<f32>) {
    f.clear();
    f.extend_from_slice(prev);
    for r in 1..prev.len() {
        f[r] = f[r].min(f[r - 1] + lam);
    }
    for r in (0..prev.len() - 1).rev() {
        f[r] = f[r].min(f[r + 1] + lam);
    }
    let m = prev.iter().copied().fold(f32::INFINITY, f32::min);
    for v in f.iter_mut() {
        *v = v.min(m + cap);
    }
}

/// Per-pixel features of the working image that stay fixed across the EM rounds.
struct Features<'a> {
    rgb: &'a [Rgb],
    bins: &'a [u16],
    tex: &'a [f32],
    /// Texture below which a pixel is smooth enough for sky.
    tex_floor: f32,
    w: usize,
    h: usize,
    /// Allowed boundary rows per column (empty or `None`: unconstrained).
    band: &'a [Option<(usize, usize)>],
}

/// Per-pixel log-odds "ground rather than sky" from the current segmentation (`None`: the
/// seed bands only, without the sky-brightness term, which would extrapolate from the top
/// band alone).
fn log_odds(feat: &Features, path: Option<&[usize]>, opts: &DetectOptions) -> Vec<f32> {
    let Features {
        rgb,
        bins,
        tex,
        tex_floor,
        w,
        h,
        band,
    } = *feat;
    let ground_margin = (h / 100).max(1);
    let sky_margin = ((opts.sky_margin * h as f32) as usize).max(ground_margin);
    let weight = class_weights(w, h, tex, tex_floor, path, sky_margin, ground_margin, band);
    let (mut hs, mut hg) = (vec![0.0f32; BINS], vec![0.0f32; BINS]);
    for y in 0..h {
        for x in 0..w {
            let (s, g) = weight(x, y);
            let b = bins[y * w + x] as usize;
            hs[b] += s;
            hg[b] += g;
        }
    }
    let (ls, lg) = (log_density(&hs), log_density(&hg));
    let dark = match path {
        Some(p) if opts.fit_weight > 0.0 => sky_darkness(rgb, w, h, &|x, y| {
            weight(x, y).0 > 0.0 && (y as f32) < opts.fit_core * p[x].max(1) as f32
        }),
        _ => vec![0.0; w * h],
    };
    (0..w * h)
        .map(|i| {
            let b = bins[i] as usize;
            let mut hist = (lg[b] - ls[b]).clamp(-opts.max_log_odds, opts.max_log_odds);
            // Far darker than the smooth sky: whatever the colour model learnt (perhaps from
            // a hazy ridge it wrongly called sky), this pixel is not explained as sky.
            if dark[i] > opts.dark_override {
                hist = hist.max(0.0);
            }
            // Within ~2 noise scales of the sky brightness: no evidence; darker: ground.
            let d = (0.5 * (dark[i] - 2.0)).clamp(0.0, 4.0);
            // Texture is evidence against sky whatever the learnt models say.
            let t = ((tex[i] - tex_floor) / 0.04).clamp(0.0, 2.0);
            hist + opts.fit_weight * d + opts.texture_weight * t
        })
        .collect()
}

/// Colour contrast across boundary `r` (between rows `r - 1` and `r`) of column `x`.
fn edge_profile(rgb: &[Rgb], w: usize, h: usize, x: usize, out: &mut [f32]) {
    let px = |y: usize| rgb[y * w + x];
    let mean2 = |a: usize| {
        let (p, q) = (px(a), px(a + 1));
        [0, 1, 2].map(|c| 0.5 * (p[c] + q[c]))
    };
    out.fill(0.0);
    for r in 2..h.saturating_sub(1) {
        out[r] = dist(mean2(r - 2), mean2(r));
    }
}

struct Solved {
    /// Boundary per working column (0 = no sky, h = all sky).
    path: Vec<usize>,
    /// Min-marginals `m[x * (h + 1) + b]`: cost of the best path through `b` at `x`.
    marg: Vec<f32>,
}

/// Globally optimal boundary path for unary costs `unary[x * hh + b]`.
fn solve_path(unary: &[f32], w: usize, hh: usize, opts: &DetectOptions) -> Solved {
    let mut fwd = vec![0.0f32; w * hh];
    let mut tmp = Vec::with_capacity(hh);
    fwd[..hh].copy_from_slice(&unary[..hh]);
    for x in 1..w {
        let (done, rest) = fwd.split_at_mut(x * hh);
        transition(
            &done[(x - 1) * hh..],
            opts.smoothness,
            opts.max_step_cost,
            &mut tmp,
        );
        for b in 0..hh {
            rest[b] = tmp[b] + unary[x * hh + b];
        }
    }
    // Backward pass: bwd(x, b) = cost of columns > x given b at x.
    let mut bwd = vec![0.0f32; hh];
    let mut marg = vec![0.0f32; w * hh];
    let mut nxt = vec![0.0f32; hh];
    for x in (0..w).rev() {
        for b in 0..hh {
            marg[x * hh + b] = fwd[x * hh + b] + bwd[b];
        }
        if x > 0 {
            for b in 0..hh {
                nxt[b] = bwd[b] + unary[x * hh + b];
            }
            transition(&nxt, opts.smoothness, opts.max_step_cost, &mut tmp);
            bwd.copy_from_slice(&tmp);
        }
    }
    let path = (0..w)
        .map(|x| {
            let m = &marg[x * hh..(x + 1) * hh];
            (0..hh).min_by(|&a, &b| m[a].total_cmp(&m[b])).unwrap()
        })
        .collect();
    Solved { path, marg }
}

/// Moves each known row to the strongest colour edge within `radius` input rows, measured at
/// input resolution on a 3-column band, with a parabolic sub-pixel peak. Rows whose window
/// has no clear edge stay where they are.
fn refine_rows(image: &ImageRef, sky: &mut Skyline, radius: usize) {
    let (w, h, bpp) = (
        image.width as usize,
        image.height as usize,
        image.format.bytes(),
    );
    let px = |x: usize, y: usize| {
        let p = (y * w + x) * bpp;
        [0, 1, 2].map(|c| f32::from(image.data[p + c]) / 255.0)
    };
    let mut prof = Vec::new();
    for x in 0..w {
        let Some(y0) = sky.rows[x] else { continue };
        let c = y0.round() as isize;
        let (lo, hi) = (c - radius as isize - 1, c + radius as isize + 1);
        if lo < 2 || hi + 2 > h as isize {
            continue;
        }
        let (lo, hi) = (lo as usize, hi as usize);
        let band = x.saturating_sub(1)..(x + 2).min(w);
        let n = (2 * band.len()) as f32;
        let mean2 = |y: usize| {
            let mut s = [0.0f32; 3];
            for xx in band.clone() {
                for yy in [y, y + 1] {
                    let p = px(xx, yy);
                    for k in 0..3 {
                        s[k] += p[k];
                    }
                }
            }
            s.map(|v| v / n)
        };
        prof.clear();
        prof.extend((lo..=hi).map(|y| dist(mean2(y - 2), mean2(y))));
        // Peak strictly inside the window (the outer entries are only for the parabola).
        let (k, &peak) = prof[1..prof.len() - 1]
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap();
        let k = k + 1;
        if peak < 0.03 {
            continue;
        }
        let (a, b, d) = (prof[k - 1], prof[k], prof[k + 1]);
        let den = a - 2.0 * b + d;
        let off = if den < -1e-6 {
            (0.5 * (a - d) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        sky.rows[x] = Some((lo + k) as f64 + f64::from(off));
    }
}

/// Detects the sky/terrain boundary of a photo, with a confidence per column.
///
/// Pipeline (on a box-downscaled copy, at most `max_width` wide):
/// 1. Seed a sky model from the top band and a ground model from the bottom band.
/// 2. Per pixel, the log-odds "ground rather than sky" from colour-and-texture histograms of
///    both classes plus the residual of a smooth (quadratic in x and y) sky-colour fit, which
///    separates hazy distant ridges from the sky gradient they sit in.
/// 3. Per column, the cost of boundary `b` is the sum of the log-odds above `b` minus a colour
///    edge bonus at `b`; a dynamic programme over columns with a truncated linear smoothness
///    penalty finds the globally best path, and forward-backward min-marginals give each
///    column's confidence (how much worse the best path elsewhere in the column is).
/// 4. Refit both models to the segmentation and repeat (`iterations` rounds).
///
/// Columns with no sky (or only sky), or with confidence below `min_confidence`, are `None`.
/// Rows are returned at input resolution.
pub fn detect_skyline(image: &ImageRef, opts: &DetectOptions) -> Skyline {
    detect(image, opts, None)
}

/// Cost of a boundary row outside the band of [`detect_skyline_in_band`].
const OUT_OF_BAND: f32 = 1e6;
/// Path cost (the detector's units) that makes a boundary e times less likely.
const CONF_SCALE: f32 = 8.0;

/// [`detect_skyline`] with the boundary confined, per input column, to rows
/// `band[x] = Some((lo, hi))` (input pixels). Columns whose band is `None` are `None`.
/// For a skyline predicted from a rough pose (a DEM horizon), so that a wing, a strut or a
/// nearer ridge outside the band cannot capture the boundary. Confidence is measured
/// against other rows inside the band.
pub fn detect_skyline_in_band(
    image: &ImageRef,
    opts: &DetectOptions,
    band: &[Option<(f64, f64)>],
) -> Skyline {
    let mut sky = detect(image, opts, Some(band));
    for (x, b) in band.iter().enumerate().take(sky.rows.len()) {
        let inside = |r: f64| b.is_some_and(|(lo, hi)| r >= lo && r <= hi);
        if !sky.rows[x].is_some_and(inside) {
            sky.rows[x] = None;
            sky.confidence[x] = 0.0;
        }
    }
    sky
}

fn detect(image: &ImageRef, opts: &DetectOptions, band: Option<&[Option<(f64, f64)>]>) -> Skyline {
    let (iw, ih, bpp) = (
        image.width as usize,
        image.height as usize,
        image.format.bytes(),
    );
    let empty = Skyline::empty(iw);
    if iw < 8 || ih < 8 || image.data.len() < iw * ih * bpp {
        return empty;
    }
    let (rgb, w, h, f) = downsample(image, opts.max_width);
    let hh = h + 1;
    let tex = texture(&rgb, w, h);
    // Noise counts as texture too: never charge sky for less than twice the texture typical
    // of the top band (normally sky).
    let tex_floor = {
        let mut t = tex[..w * (h / 10).max(1)].to_vec();
        t.sort_by(f32::total_cmp);
        opts.texture_floor.max(2.0 * t[t.len() / 2])
    };
    let bins = bin_indices(&rgb, &tex);
    // The band in working rows (boundary b = number of sky rows) per working column.
    let wband: Vec<Option<(usize, usize)>> = (0..w)
        .map(|x| {
            let (lo, hi) = band?.get((x * f + f / 2).min(iw - 1)).copied().flatten()?;
            let lo = (lo / f as f64).floor().max(0.0) as usize;
            let hi = ((hi / f as f64).ceil().max(0.0) as usize).min(h);
            (lo <= hi).then_some((lo, hi))
        })
        .collect();
    let in_band = |x: usize, b: usize| wband[x].is_none_or(|(lo, hi)| b >= lo && b <= hi);
    let feat = Features {
        rgb: &rgb,
        bins: &bins,
        tex: &tex,
        tex_floor,
        w,
        h,
        band: &wband,
    };
    let mut edges = vec![0.0f32; w * hh];
    for x in 0..w {
        edge_profile(&rgb, w, h, x, &mut edges[x * hh..(x + 1) * hh]);
    }
    // Edge strength relative to the image's typical contrast.
    let escale = {
        let mut e: Vec<f32> = edges.iter().copied().filter(|&v| v > 0.0).collect();
        e.sort_by(f32::total_cmp);
        e.get(e.len() * 9 / 10).copied().unwrap_or(0.1).max(0.02)
    };

    let mut path: Option<Vec<usize>> = None;
    let mut solved = None;
    let mut unary = vec![0.0f32; w * hh];
    for _ in 0..opts.iterations.max(1) {
        let lo = log_odds(&feat, path.as_deref(), opts);
        for x in 0..w {
            let u = &mut unary[x * hh..(x + 1) * hh];
            u[0] = 0.0;
            for y in 0..h {
                u[y + 1] = u[y] + lo[y * w + x];
            }
            for b in 0..hh {
                u[b] -= opts.edge_weight * (edges[x * hh + b] / escale).min(3.0);
                if !in_band(x, b) {
                    u[b] += OUT_OF_BAND;
                }
            }
        }
        let s = solve_path(&unary, w, hh, opts);
        path = Some(s.path.clone());
        solved = Some(s);
    }
    let Solved { path, marg } = solved.unwrap();

    // Confidence: extra cost of the best path that avoids the chosen boundary's neighbourhood.
    let near = (h / 30).max(2);
    let mut sky = Skyline::empty(w);
    for x in 0..w {
        let b = path[x];
        if b < 2 || b + 2 > h {
            continue;
        }
        let m = &marg[x * hh..(x + 1) * hh];
        let best = m[b];
        let gap = (0..hh)
            .filter(|&r| r.abs_diff(b) > near && in_band(x, r))
            .map(|r| m[r] - best)
            .fold(f32::INFINITY, f32::min);
        let conf = 1.0 - (-gap / CONF_SCALE).exp();
        // Spread: std of the rows weighted by exp(−extra cost / CONF_SCALE).
        let (mut sw, mut s1, mut s2) = (0.0f64, 0.0f64, 0.0f64);
        for r in (0..hh).filter(|&r| in_band(x, r)) {
            let p = f64::from(-(m[r] - best) / CONF_SCALE).exp();
            let d = r as f64 - b as f64;
            sw += p;
            s1 += p * d;
            s2 += p * d * d;
        }
        let spread = if sw > 0.0 {
            (s2 / sw - (s1 / sw).powi(2)).max(0.0).sqrt() as f32
        } else {
            0.0
        };
        // Sub-row refinement on the min-marginal parabola.
        let (a, c, d) = (m[b - 1], m[b], m[b + 1]);
        let den = a - 2.0 * c + d;
        let off = if den > 1e-6 {
            (0.5 * (a - d) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        if conf >= opts.min_confidence {
            sky.rows[x] = Some(f64::from(b as f32 + off));
            sky.confidence[x] = conf;
            sky.spread[x] = spread;
        }
    }
    if (w, f) == (iw, 1) {
        return sky;
    }
    let mut skyline = sky.scaled(iw as u32, f as f64);
    if opts.refine {
        refine_rows(image, &mut skyline, f);
    }
    skyline
}
