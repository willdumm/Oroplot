use crate::{MaskRef, Skyline};

/// Options for [`skyline_from_mask`].
#[derive(Clone, Copy, Debug)]
pub struct MaskOptions {
    /// Probability at or above which a pixel counts as sky.
    pub threshold: u8,
    /// A column's top must be sky for at least this fraction of the height to count.
    pub min_sky_run_frac: f64,
}

impl Default for MaskOptions {
    fn default() -> Self {
        MaskOptions {
            threshold: 128,
            min_sky_run_frac: 0.02,
        }
    }
}

/// Extracts the skyline from a sky mask.
///
/// Per column, walks down from the top while the pixel is sky; the first non-sky pixel ends the
/// run. The boundary is refined to sub-pixel by linearly interpolating where the probability
/// crosses the threshold. Columns whose sky run is shorter than `min_sky_run_frac * height`
/// (including columns whose top is not sky), all-sky columns, and malformed input give `None`.
/// Confidence is the mean probability drop across the boundary (3 pixels each side).
pub fn skyline_from_mask(mask: &MaskRef, opts: &MaskOptions) -> Skyline {
    let (w, h) = (mask.width as usize, mask.height as usize);
    let mut out = Skyline::empty(w);
    if w == 0 || h == 0 || mask.data.len() < w * h {
        return out;
    }
    let t = f64::from(opts.threshold);
    let min_run = ((opts.min_sky_run_frac * h as f64).ceil() as usize).max(1);
    let at = |x: usize, y: usize| mask.data[y.min(h - 1) * w + x];
    for x in 0..w {
        let Some(n) = (0..h).find(|&y| f64::from(at(x, y)) < t) else {
            continue;
        };
        if n < min_run {
            continue;
        }
        let (p0, p1) = (f64::from(at(x, n - 1)), f64::from(at(x, n)));
        out.rows[x] = Some(n as f64 - 0.5 + (p0 - t) / (p0 - p1));
        let mean =
            |f: &dyn Fn(usize) -> usize| (0..3).map(|k| f64::from(at(x, f(k)))).sum::<f64>() / 3.0;
        let (above, below) = (mean(&|k| n.saturating_sub(1 + k)), mean(&|k| n + k));
        out.confidence[x] = ((above - below) / 255.0).clamp(0.0, 1.0) as f32;
    }
    out
}
