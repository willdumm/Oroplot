/// Detector spread (fraction of the image height) above which a column has no clear
/// boundary. On the hand-labelled Kodiak set 0.0083 cut columns > 20 px off from 23% to 3%;
/// dropping those columns alone let cloud frames' crisp leftovers pass the gates
/// (IMG_3107-3108: 31 -> 150 m from GPS), hence the frame rule [`MAX_DIFFUSE_SHARE`].
pub const DIFFUSE_SPREAD: f64 = 0.0083;

/// Share of diffuse columns above which a frame's skyline is dropped whole. Frames without a
/// visible skyline (IMG_3074-3110) measured 0.43-1.0 wherever a line was found; the 2019
/// stills' real skylines had per-frame medians 0-0.17 over the sweep's candidates (wrong
/// candidates and wing-covered IMG_7317-7318 went higher). 0.35 and 0.5 gave identical solves
/// on the pair set. Crisp false lines (IMG_3111-3113 cloud edges, share 0) are left to the gates.
pub const MAX_DIFFUSE_SHARE: f64 = 0.5;

/// Per-column skyline: one entry per column of the input (mask or image) resolution.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Skyline {
    /// Sub-pixel row (y down, pixel centres at `i + 0.5`) of the sky-to-terrain boundary, or `None`.
    pub rows: Vec<Option<f64>>,
    /// Confidence in `0..=1` per column (0 where `rows` is `None`).
    pub confidence: Vec<f32>,
    /// Standard deviation (rows) of where the boundary may be in each column, given the rest
    /// of the path: wide where another boundary (a hazy far ridge, a cloud edge) is nearly
    /// as good. 0 where unknown.
    pub spread: Vec<f32>,
}

impl Skyline {
    pub(crate) fn empty(width: usize) -> Self {
        Skyline {
            rows: vec![None; width],
            confidence: vec![0.0; width],
            spread: vec![0.0; width],
        }
    }

    /// Resamples to `new_width` columns and multiplies rows by `scale_y`.
    ///
    /// Columns are linearly interpolated when both neighbours are known; next to a gap the
    /// nearer neighbour is used if it is known, otherwise the column is `None`.
    pub fn scaled(&self, new_width: u32, scale_y: f64) -> Skyline {
        let (n, nw) = (self.rows.len(), new_width as usize);
        if n == 0 {
            return Skyline::empty(nw);
        }
        let mut out = Skyline::empty(nw);
        for j in 0..nw {
            let sx = ((j as f64 + 0.5) * n as f64 / nw as f64 - 0.5).clamp(0.0, (n - 1) as f64);
            let i0 = sx.floor() as usize;
            let i1 = (i0 + 1).min(n - 1);
            let t = sx - i0 as f64;
            let (c0, c1) = (self.confidence[i0], self.confidence[i1]);
            let (s0, s1) = (self.spread[i0], self.spread[i1]);
            let tf = t as f32;
            let (r, c, s) = match (self.rows[i0], self.rows[i1]) {
                (Some(a), Some(b)) => (
                    Some(a + (b - a) * t),
                    c0 + (c1 - c0) * tf,
                    s0 + (s1 - s0) * tf,
                ),
                (Some(a), None) if t < 0.5 => (Some(a), c0, s0),
                (None, Some(b)) if t >= 0.5 => (Some(b), c1, s1),
                _ => (None, 0.0, 0.0),
            };
            out.rows[j] = r.map(|r| r * scale_y);
            out.confidence[j] = c;
            out.spread[j] = s * scale_y as f32;
        }
        out
    }

    /// Sets columns to `None` where the row differs by more than `max_jump_px` from the median
    /// of the known rows within `window` columns on either side (removes thin foreground objects).
    pub fn reject_jumps(&mut self, window: usize, max_jump_px: f64) {
        let n = self.rows.len();
        let orig = self.rows.clone();
        let mut buf = Vec::with_capacity(2 * window + 1);
        for x in 0..n {
            let Some(r) = orig[x] else { continue };
            buf.clear();
            buf.extend(
                orig[x.saturating_sub(window)..(x + window + 1).min(n)]
                    .iter()
                    .flatten(),
            );
            buf.sort_by(f64::total_cmp);
            let med = buf[buf.len() / 2];
            if (r - med).abs() > max_jump_px {
                self.rows[x] = None;
                self.confidence[x] = 0.0;
            }
        }
    }

    /// Share of known columns whose spread exceeds [`DIFFUSE_SPREAD`] of `height` (the
    /// image height in the rows' units); 0 when no column is known. Above
    /// [`MAX_DIFFUSE_SHARE`] the photo most likely shows no clear skyline.
    pub fn diffuse_share(&self, height: f64) -> f64 {
        let limit = DIFFUSE_SPREAD * height;
        let (mut n, mut d) = (0usize, 0usize);
        for (r, s) in self.rows.iter().zip(&self.spread) {
            if r.is_some() {
                n += 1;
                d += usize::from(f64::from(*s) > limit);
            }
        }
        if n == 0 {
            0.0
        } else {
            d as f64 / n as f64
        }
    }

    /// `(column_centre_x, row)` for known columns, taking every `step`-th column (`step` 0 acts as 1).
    pub fn points(&self, step: usize) -> Vec<(f64, f64)> {
        (0..self.rows.len())
            .step_by(step.max(1))
            .filter_map(|x| self.rows[x].map(|r| (x as f64 + 0.5, r)))
            .collect()
    }
}
