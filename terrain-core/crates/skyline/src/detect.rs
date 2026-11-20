use crate::{ImageRef, Skyline};

/// Options for [`detect_skyline`].
#[derive(Clone, Copy, Debug)]
pub struct DetectOptions {
    /// Images wider than this are box-downscaled by an integer factor first.
    pub max_width: u32,
    /// Path cost per row of vertical change between adjacent columns.
    pub smoothness: f32,
    /// Maximum path cost of one column-to-column jump (lets sharp peaks through).
    pub max_step_cost: f32,
    /// Weight of the colour edge strength relative to the sky/not-sky region term.
    pub edge_weight: f32,
    /// Columns with (locally smoothed) confidence below this are `None`.
    pub min_confidence: f32,
    /// Mean sky likelihood the top of a column needs to count as sky.
    pub min_top_sky: f32,
}

impl Default for DetectOptions {
    fn default() -> Self {
        DetectOptions {
            max_width: 640,
            smoothness: 0.4,
            max_step_cost: 6.0,
            edge_weight: 10.0,
            min_confidence: 0.12,
            min_top_sky: 0.5,
        }
    }
}

type Rgb = [f32; 3];

fn lum([r, g, b]: Rgb) -> f32 {
    0.299 * r + 0.587 * g + 0.114 * b
}

fn dist(a: Rgb, b: Rgb) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Box-downscales by an integer factor so the width is at most `max_width`.
fn downsample(img: &ImageRef, max_width: u32) -> (Vec<Rgb>, usize, usize, usize) {
    let (w, h, bpp) = (img.width as usize, img.height as usize, img.format.bytes());
    let f = w.div_ceil(max_width.max(1) as usize).clamp(1, w.min(h));
    let (dw, dh) = (w / f, h / f);
    let mut out = Vec::with_capacity(dw * dh);
    for y in 0..dh {
        for x in 0..dw {
            let mut acc = [0.0f32; 3];
            for yy in y * f..(y + 1) * f {
                for xx in x * f..(x + 1) * f {
                    let p = (yy * w + xx) * bpp;
                    for c in 0..3 {
                        acc[c] += f32::from(img.data[p + c]);
                    }
                }
            }
            out.push(acc.map(|v| v / (255.0 * (f * f) as f32)));
        }
    }
    (out, dw, dh, f)
}

/// Per-pixel sky likelihood in 0..1: blue or bright-and-unsaturated, and low horizontal texture.
fn sky_likelihood(rgb: &[Rgb], w: usize, h: usize) -> Vec<f32> {
    const HALF: usize = 4;
    let mut out = vec![0.0; w * h];
    let (mut s1, mut s2) = (vec![0.0f64; w + 1], vec![0.0f64; w + 1]);
    for y in 0..h {
        let row = &rgb[y * w..(y + 1) * w];
        for (x, &p) in row.iter().enumerate() {
            let l = f64::from(lum(p));
            (s1[x + 1], s2[x + 1]) = (s1[x] + l, s2[x] + l * l);
        }
        for (x, &[r, g, b]) in row.iter().enumerate() {
            let (a, z) = (x.saturating_sub(HALF), (x + HALF + 1).min(w));
            let n = (z - a) as f64;
            let mean = (s1[z] - s1[a]) / n;
            let std = ((s2[z] - s2[a]) / n - mean * mean).max(0.0).sqrt() as f32;
            let tex = ((std - 0.015) / 0.05).clamp(0.0, 1.0);
            let sat = r.max(g).max(b) - r.min(g).min(b);
            let blue =
                ((b - r - 0.03) / 0.08).clamp(0.0, 1.0) * ((b - g + 0.08) / 0.1).clamp(0.0, 1.0);
            let white = ((lum([r, g, b]) - 0.6) / 0.2).clamp(0.0, 1.0)
                * (1.0 - ((sat - 0.06) / 0.12).clamp(0.0, 1.0));
            out[y * w + x] = (blue * (1.0 - 0.3 * tex)).max(white * (1.0 - 0.8 * tex));
        }
    }
    out
}

/// Min-plus transform of `prev` with cost `lam * |dr|` truncated at `cap`; also returns argmins.
fn transition(prev: &[f32], lam: f32, cap: f32, f: &mut Vec<f32>, arg: &mut [u16]) {
    f.clear();
    f.extend_from_slice(prev);
    for (i, a) in arg.iter_mut().enumerate() {
        *a = i as u16;
    }
    for r in 1..prev.len() {
        if f[r - 1] + lam < f[r] {
            (f[r], arg[r]) = (f[r - 1] + lam, arg[r - 1]);
        }
    }
    for r in (0..prev.len() - 1).rev() {
        if f[r + 1] + lam < f[r] {
            (f[r], arg[r]) = (f[r + 1] + lam, arg[r + 1]);
        }
    }
    let (am, &m) = prev
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1))
        .unwrap();
    for r in 0..prev.len() {
        if m + cap < f[r] {
            (f[r], arg[r]) = (m + cap, am as u16);
        }
    }
}

/// Detects the skyline of a photo with a heuristic sky likelihood plus a Viterbi path.
///
/// Pipeline: box-downscale; per-pixel sky likelihood (blueness / bright unsaturated, low
/// texture); per column, a unary cost "sky above, not sky below" minus a colour edge bonus;
/// a dynamic-programming path across columns with a truncated linear smoothness penalty;
/// sub-pixel refinement on the edge profile; confidence from the likelihood and colour contrast
/// across the boundary (box-smoothed over neighbouring known columns). Columns whose top does
/// not look like sky, with no sky/terrain boundary, or with low confidence are `None`. Results
/// are returned at input resolution. Overcast grey skies are not recognised as sky.
pub fn detect_skyline(image: &ImageRef, opts: &DetectOptions) -> Skyline {
    let (iw, ih, bpp) = (
        image.width as usize,
        image.height as usize,
        image.format.bytes(),
    );
    if iw < 8 || ih < 8 || image.data.len() < iw * ih * bpp {
        return Skyline::empty(iw);
    }
    let (rgb, w, h, f) = downsample(image, opts.max_width);
    let s = sky_likelihood(&rgb, w, h);
    let hh = h + 1; // boundary positions 0..=h
    let k = (h / 4).max(6);
    let top = (h * 3 / 100).max(2);

    // Unary costs and edge profiles (g[x*hh + r] = colour contrast across boundary r).
    let mut g = vec![0.0f32; w * hh];
    let mut top_ok = vec![false; w];
    let mut unary = |x: usize, u: &mut Vec<f32>| {
        let gx = &mut g[x * hh..(x + 1) * hh];
        let mut p = vec![0.0f32; hh];
        for y in 0..h {
            p[y + 1] = p[y] + s[y * w + x];
        }
        top_ok[x] = p[top] / top as f32 >= opts.min_top_sky;
        let m = |y: usize| {
            let (a, b) = (rgb[y * w + x], rgb[(y + 1) * w + x]);
            [0, 1, 2].map(|c| 0.5 * (a[c] + b[c]))
        };
        for r in 2..h.saturating_sub(1) {
            gx[r] = dist(m(r - 2), m(r));
        }
        u.clear();
        for r in 0..hh {
            let (lo, hi) = (r.saturating_sub(k), (r + k).min(h));
            let region = (r - lo) as f32 - (p[r] - p[lo]) + (p[hi] - p[r]);
            u.push(if top_ok[x] {
                region - opts.edge_weight * gx[r]
            } else {
                0.0
            });
        }
    };

    let (mut cur, mut u, mut next) = (Vec::new(), Vec::new(), Vec::new());
    let mut back = vec![0u16; w * hh];
    unary(0, &mut cur);
    for x in 1..w {
        unary(x, &mut u);
        transition(
            &cur,
            opts.smoothness,
            opts.max_step_cost,
            &mut next,
            &mut back[x * hh..(x + 1) * hh],
        );
        for (c, (n, u)) in cur.iter_mut().zip(next.iter().zip(&u)) {
            *c = n + u;
        }
    }
    let mut path = vec![0usize; w];
    path[w - 1] = (0..hh).min_by(|&a, &b| cur[a].total_cmp(&cur[b])).unwrap();
    for x in (1..w).rev() {
        path[x - 1] = back[x * hh + path[x]] as usize;
    }

    // Sub-pixel refinement and confidence.
    let mut rows = vec![None; w];
    let mut conf = vec![0.0f32; w];
    for x in 0..w {
        let b = path[x];
        if !top_ok[x] || b < 3 || b + 3 > h {
            continue;
        }
        let gx = &g[x * hh..(x + 1) * hh];
        let pk = (b - 1..=b + 1)
            .max_by(|&a, &c| gx[a].total_cmp(&gx[c]))
            .unwrap();
        let mut y = pk as f64;
        if (2..h - 2).contains(&pk) {
            let (a, c, d) = (
                f64::from(gx[pk - 1]),
                f64::from(gx[pk]),
                f64::from(gx[pk + 1]),
            );
            let den = a - 2.0 * c + d;
            if den < -1e-9 {
                y += (0.5 * (a - d) / den).clamp(-0.5, 0.5);
            }
        }
        let mean =
            |lo: usize, hi: usize| (lo..hi).map(|yy| s[yy * w + x]).sum::<f32>() / (hi - lo) as f32;
        let sdiff = (mean(b - 3, b) - mean(b, (b + 3).min(h))).clamp(0.0, 1.0);
        conf[x] = 0.6 * sdiff + 0.4 * (gx[pk] / 0.25).clamp(0.0, 1.0);
        rows[x] = Some(y);
    }
    let raw = conf.clone();
    let mut sky = Skyline::empty(w);
    for x in 0..w {
        if rows[x].is_none() {
            continue;
        }
        let (lo, hi) = (x.saturating_sub(4), (x + 5).min(w));
        let known: Vec<f32> = (lo..hi)
            .filter(|&i| rows[i].is_some())
            .map(|i| raw[i])
            .collect();
        let c = known.iter().sum::<f32>() / known.len() as f32;
        if c >= opts.min_confidence {
            sky.rows[x] = rows[x];
            sky.confidence[x] = c.min(1.0);
        }
    }
    if (w, f) == (iw, 1) {
        sky
    } else {
        sky.scaled(iw as u32, f as f64)
    }
}
