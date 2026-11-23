//! Pose-invariant skyline fingerprints (docs/future-explorations.md §3).
//!
//! A skyline is a curve el(az). For a level camera at a fixed position, yaw shifts it in
//! azimuth exactly and pitch shifts it (roughly) in elevation, so the differences (Δaz, Δel)
//! between two landmarks on it (peaks, valleys and slope breaks, found at several smoothing
//! scales) do not depend on yaw or pitch. Pairs of landmarks of rendered skylines are hashed
//! on those differences into an [`Index`]; each pair of the observed skyline looks up its
//! hash and every match votes for one rendered skyline and the (yaw, pitch) offset that
//! would align the two pairs. Wrong landmarks (outliers, foreground ridges) vote everywhere
//! and do not pile up, so a few correct pairs make a peak.
//!
//! Focal length is known in this problem (exact intrinsics), so the hashes use the raw
//! angles rather than scale-free ratios; roll is left to the soft binning (a roll error ρ
//! tilts Δel by about ρ·Δaz, so pairs are kept within [`MAX_PAIR_DAZ_DEG`]).

use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// Resampling step of every curve (deg).
pub const STEP_DEG: f64 = 0.25;
/// Gaussian smoothing scales at which landmarks are found (deg).
pub const SCALES_DEG: [f64; 3] = [0.75, 2.0, 5.0];
/// A peak or valley needs this prominence, as a fraction of its scale.
const PROMINENCE_FRAC: f64 = 0.12;
/// A slope break needs at least this change of slope (dimensionless, dEl/dAz).
const MIN_SLOPE_BREAK: f64 = 0.25;
/// Gaps between observed points wider than this (deg) are not bridged.
const MAX_GAP_DEG: f64 = 1.0;
/// Median filter half-width (samples) applied to observed curves, against single-column
/// outliers.
const MEDIAN_HALF: usize = 3;
/// Pairs span at most this azimuth (deg): further apart, roll error tilts their Δel.
pub const MAX_PAIR_DAZ_DEG: f64 = 20.0;
const MIN_PAIR_DAZ_DEG: f64 = 0.5;
const DAZ_BIN_DEG: f64 = 0.5;
const DEL_BIN_DEG: f64 = 0.3;
/// Soft-binning tolerances (deg): a match is weighted by a Gaussian of its mismatch.
const SIGMA_DAZ_DEG: f64 = 0.35;
const SIGMA_DEL_DEG: f64 = 0.2;
/// Extra Δel tolerance per unit Δaz, for a roll error of about 2°.
const ROLL_SLOPE: f64 = 0.035;
/// Vote accumulator bins (deg).
const YAW_BIN_DEG: f64 = 0.5;
const PITCH_BIN_DEG: f64 = 0.5;
/// Peaks of one skyline's accumulator closer than this in yaw (deg) are one candidate.
const PEAK_SEPARATION_DEG: f64 = 3.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    Peak = 0,
    Valley = 1,
    /// Slope break bending down (a shoulder).
    Convex = 2,
    /// Slope break bending up (a notch or a ridge meeting a higher one).
    Concave = 3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Landmark {
    /// Azimuth and elevation (rad).
    pub az: f64,
    pub el: f64,
    pub kind: Kind,
    /// Index into [`SCALES_DEG`].
    pub scale: u8,
    /// Prominence (rad) or slope change.
    pub strength: f64,
}

/// A skyline el(az) sampled every `step` rad from `az0`; NaN where there is none.
#[derive(Debug, Clone)]
pub struct Curve {
    pub az0: f64,
    pub step: f64,
    pub el: Vec<f64>,
    /// Covers the full circle: indices wrap.
    pub periodic: bool,
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

impl Curve {
    /// Curve through scattered observations `(az, el)` (rad), all within ±π of `center`,
    /// resampled every [`STEP_DEG`] and median filtered (isolated outliers are dropped).
    pub fn from_points(points: &[(f64, f64)], center: f64) -> Self {
        let step = STEP_DEG.to_radians();
        let mut p: Vec<(f64, f64)> = points
            .iter()
            .filter(|(a, e)| a.is_finite() && e.is_finite())
            .map(|&(a, e)| ((a - center + PI).rem_euclid(TAU) - PI, e))
            .collect();
        p.sort_by(|a, b| a.0.total_cmp(&b.0));
        if p.len() < 2 {
            return Self {
                az0: center,
                step,
                el: Vec::new(),
                periodic: false,
            };
        }
        let (lo, hi) = ((p[0].0 / step).ceil(), (p[p.len() - 1].0 / step).floor());
        let max_gap = MAX_GAP_DEG.to_radians();
        let mut el = Vec::new();
        let mut k = 0;
        let mut i = lo;
        while i <= hi {
            let a = i * step;
            while k + 2 < p.len() && p[k + 1].0 < a {
                k += 1;
            }
            let (a0, e0) = p[k];
            let (a1, e1) = p[k + 1];
            el.push(if a1 - a0 > max_gap || a < a0 || a > a1 {
                f64::NAN
            } else if a1 > a0 {
                e0 + (e1 - e0) * (a - a0) / (a1 - a0)
            } else {
                e0
            });
            i += 1.0;
        }
        let mut c = Self {
            az0: center + lo * step,
            step,
            el,
            periodic: false,
        };
        c.median_filter(MEDIAN_HALF);
        c
    }

    /// Curve from `bins` equal azimuth bins over the full circle starting at azimuth 0
    /// (NaN: no skyline), resampled every [`STEP_DEG`].
    pub fn from_bins(el: &[f64]) -> Self {
        let n = el.len();
        let step = STEP_DEG.to_radians();
        let m = (TAU / step).round() as usize;
        let out = (0..m)
            .map(|i| {
                let f = i as f64 * n as f64 / m as f64;
                let i0 = f.floor() as usize % n;
                let i1 = (i0 + 1) % n;
                let t = f - f.floor();
                el[i0] * (1.0 - t) + el[i1] * t
            })
            .collect();
        Self {
            az0: 0.0,
            step: TAU / m as f64,
            el: out,
            periodic: true,
        }
    }

    fn get(&self, i: isize) -> f64 {
        let n = self.el.len() as isize;
        if self.periodic {
            self.el[i.rem_euclid(n) as usize]
        } else if (0..n).contains(&i) {
            self.el[i as usize]
        } else {
            f64::NAN
        }
    }

    fn median_filter(&mut self, half: usize) {
        let h = half as isize;
        let out = (0..self.el.len() as isize)
            .map(|i| {
                if self.get(i).is_nan() {
                    return f64::NAN;
                }
                let mut w: Vec<f64> = (i - h..=i + h)
                    .map(|j| self.get(j))
                    .filter(|v| v.is_finite())
                    .collect();
                median(&mut w)
            })
            .collect();
        self.el = out;
    }

    /// Gaussian smoothing at `sigma` rad; NaN wherever the kernel (±2σ) is not all data.
    pub fn smoothed(&self, sigma: f64) -> Vec<f64> {
        let r = ((2.0 * sigma / self.step).ceil() as isize).max(1);
        let w: Vec<f64> = (-r..=r)
            .map(|k| (-0.5 * (k as f64 * self.step / sigma).powi(2)).exp())
            .collect();
        let ws: f64 = w.iter().sum();
        (0..self.el.len() as isize)
            .map(|i| {
                let mut s = 0.0;
                for (k, wk) in (-r..=r).zip(&w) {
                    let v = self.get(i + k);
                    if v.is_nan() {
                        return f64::NAN;
                    }
                    s += wk * v;
                }
                s / ws
            })
            .collect()
    }

    pub fn azimuth(&self, i: isize) -> f64 {
        let a = self.az0 + i as f64 * self.step;
        if self.periodic {
            a.rem_euclid(TAU)
        } else {
            a
        }
    }

    /// Landmarks at every scale of [`SCALES_DEG`].
    pub fn landmarks(&self) -> Vec<Landmark> {
        let mut out = Vec::new();
        for (si, &sd) in SCALES_DEG.iter().enumerate() {
            let sigma = sd.to_radians();
            let s = Curve {
                el: self.smoothed(sigma),
                ..self.clone()
            };
            out.extend(s.extrema(sigma, si as u8));
        }
        out
    }

    /// Peaks, valleys and slope breaks of an already smoothed curve at scale `sigma`.
    fn extrema(&self, sigma: f64, scale: u8) -> Vec<Landmark> {
        let n = self.el.len() as isize;
        let w = ((sigma / self.step).round() as isize).max(1);
        let min_prom = PROMINENCE_FRAC * sigma;
        let mut out = Vec::new();
        let mut is_extremum = vec![false; n.max(0) as usize];
        for i in 0..n {
            let v = self.get(i);
            if v.is_nan() {
                continue;
            }
            for (kind, sign) in [(Kind::Peak, 1.0), (Kind::Valley, -1.0)] {
                let x = sign * v;
                // Local maximum of x over ±w, ties broken towards the left.
                let local = (1..=w).all(|k| {
                    let (l, r) = (sign * self.get(i - k), sign * self.get(i + k));
                    l.is_finite() && r.is_finite() && x > l && x >= r
                });
                if !local {
                    continue;
                }
                let side_min = |dir: isize| {
                    let mut m = f64::INFINITY;
                    for k in 1..=3 * w {
                        let y = sign * self.get(i + dir * k);
                        if y.is_nan() {
                            return None;
                        }
                        m = m.min(y);
                    }
                    Some(m)
                };
                let (Some(l), Some(r)) = (side_min(-1), side_min(1)) else {
                    continue;
                };
                let prom = x - l.max(r);
                if prom >= min_prom {
                    is_extremum[i as usize] = true;
                    out.push(Landmark {
                        az: self.azimuth(i),
                        el: v,
                        kind,
                        scale,
                        strength: prom,
                    });
                }
            }
        }
        // Slope breaks: extrema of the slope change over ±w, away from peaks and valleys.
        let dslope = |i: isize| {
            let (a, b, c) = (self.get(i - w), self.get(i), self.get(i + w));
            ((c - b) - (b - a)) / (w as f64 * self.step)
        };
        for i in 0..n {
            let c = dslope(i);
            if !c.is_finite() || c.abs() < MIN_SLOPE_BREAK {
                continue;
            }
            let local = (1..=w).all(|k| {
                let (l, r) = (dslope(i - k), dslope(i + k));
                !(l.is_finite() && l.abs() >= c.abs()) && !(r.is_finite() && r.abs() > c.abs())
            });
            let near_extremum = (i - w..=i + w).any(|j| {
                let j = if self.periodic { j.rem_euclid(n) } else { j };
                (0..n).contains(&j) && is_extremum[j as usize]
            });
            if local && !near_extremum {
                out.push(Landmark {
                    az: self.azimuth(i),
                    el: self.get(i),
                    kind: if c < 0.0 { Kind::Convex } else { Kind::Concave },
                    scale,
                    strength: c.abs(),
                });
            }
        }
        out
    }
}

/// A landmark pair: the hash fields and where it sits.
#[derive(Debug, Clone, Copy)]
struct Pair {
    key_kinds: u64,
    daz: f64,
    del: f64,
    az_mid: f64,
    el_mid: f64,
}

fn pairs(lms: &[Landmark], periodic: bool) -> Vec<Pair> {
    let (lo, hi) = (
        MIN_PAIR_DAZ_DEG.to_radians(),
        MAX_PAIR_DAZ_DEG.to_radians(),
    );
    let mut out = Vec::new();
    for a in lms {
        for b in lms {
            if a.scale != b.scale {
                continue;
            }
            let daz = if periodic {
                (b.az - a.az).rem_euclid(TAU)
            } else {
                b.az - a.az
            };
            if !(lo..=hi).contains(&daz) {
                continue;
            }
            out.push(Pair {
                key_kinds: (a.kind as u64) | (b.kind as u64) << 2 | (a.scale as u64) << 4,
                daz,
                del: b.el - a.el,
                az_mid: a.az + 0.5 * daz,
                el_mid: 0.5 * (a.el + b.el),
            });
        }
    }
    out
}

fn key(kinds: u64, qa: i64, qe: i64) -> u64 {
    kinds | ((qa as u64) & 0xffff) << 8 | ((qe as u64) & 0xffff) << 24
}

fn bins(p: &Pair) -> (i64, i64) {
    (
        (p.daz.to_degrees() / DAZ_BIN_DEG).floor() as i64,
        (p.del.to_degrees() / DEL_BIN_DEG).floor() as i64,
    )
}

#[derive(Debug, Clone, Copy)]
struct Entry {
    item: u32,
    az_mid: f32,
    el_mid: f32,
    daz: f32,
    del: f32,
}

/// Hash index of landmark pairs of many rendered skylines (items).
#[derive(Debug, Default)]
pub struct Index {
    map: HashMap<u64, Vec<Entry>>,
    pub items: usize,
    pub pairs: usize,
}

/// One proposal: an item and the yaw and pitch offsets (deg) that align the observation
/// with it (add them to the orientation the observation was converted with).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Candidate {
    pub item: u32,
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    /// Vote weight in the peak.
    pub votes: f64,
    /// All vote weight this item received in the window.
    pub total: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct VoteOptions {
    /// Half-widths of the offset windows (deg); a yaw half-width ≥ 180 is the full circle.
    pub yaw_half_deg: f64,
    pub pitch_half_deg: f64,
    /// Peaks kept per item.
    pub peaks_per_item: usize,
}

impl Index {
    /// Adds the landmarks of rendered skyline `item` (`periodic`: of a full-circle curve).
    pub fn add(&mut self, item: u32, lms: &[Landmark], periodic: bool) {
        self.items = self.items.max(item as usize + 1);
        for p in pairs(lms, periodic) {
            let (qa, qe) = bins(&p);
            self.pairs += 1;
            self.map
                .entry(key(p.key_kinds, qa, qe))
                .or_default()
                .push(Entry {
                    item,
                    az_mid: p.az_mid as f32,
                    el_mid: p.el_mid as f32,
                    daz: p.daz as f32,
                    del: p.del as f32,
                });
        }
    }

    /// Votes of the observed landmarks `obs` (an open curve): candidates of every item,
    /// best first by [`Candidate::votes`].
    pub fn vote(&self, obs: &[Landmark], opts: &VoteOptions) -> Vec<Candidate> {
        let full = opts.yaw_half_deg >= 180.0;
        let yaw_half = opts.yaw_half_deg.min(180.0);
        let mut votes: Vec<(u32, f32, f32, f32)> = Vec::new();
        let (sa, se) = (SIGMA_DAZ_DEG.to_radians(), SIGMA_DEL_DEG.to_radians());
        for p in pairs(obs, false) {
            let (qa, qe) = bins(&p);
            let se = se + ROLL_SLOPE * p.daz;
            let qe_r = (3.0 * se.to_degrees() / DEL_BIN_DEG).ceil() as i64;
            for da in -1..=1 {
                for de in -qe_r..=qe_r {
                    let Some(list) = self.map.get(&key(p.key_kinds, qa + da, qe + de)) else {
                        continue;
                    };
                    for e in list {
                        let ea = (e.daz as f64 - p.daz) / sa;
                        let ee = (e.del as f64 - p.del) / se;
                        let w = (-0.5 * (ea * ea + ee * ee)).exp();
                        if w < 0.01 {
                            continue;
                        }
                        let yaw = ((e.az_mid as f64 - p.az_mid + PI).rem_euclid(TAU) - PI)
                            .to_degrees();
                        let pitch = (e.el_mid as f64 - p.el_mid).to_degrees();
                        if yaw.abs() > yaw_half || pitch.abs() > opts.pitch_half_deg {
                            continue;
                        }
                        votes.push((e.item, yaw as f32, pitch as f32, w as f32));
                    }
                }
            }
        }
        votes.sort_by_key(|v| v.0);
        let ny = (2.0 * yaw_half / YAW_BIN_DEG).ceil() as usize + 1;
        let np = (2.0 * opts.pitch_half_deg / PITCH_BIN_DEG).ceil() as usize + 2;
        let mut acc = vec![0f64; ny * np];
        let mut out = Vec::new();
        for group in votes.chunk_by(|a, b| a.0 == b.0) {
            acc.iter_mut().for_each(|a| *a = 0.0);
            let mut total = 0.0;
            for &(_, y, p, w) in group {
                // Bilinear splat; yaw wraps on the full circle.
                let fy = (y as f64 + yaw_half) / YAW_BIN_DEG;
                let fp = (p as f64 + opts.pitch_half_deg) / PITCH_BIN_DEG;
                let (iy, ip) = (fy.floor(), fp.floor());
                let (ty, tp) = (fy - iy, fp - ip);
                for (dy, wy) in [(0, 1.0 - ty), (1, ty)] {
                    let mut yy = iy as isize + dy;
                    if full {
                        yy = yy.rem_euclid(ny as isize - 1);
                    }
                    if !(0..ny as isize).contains(&yy) {
                        continue;
                    }
                    for (dp, wp) in [(0, 1.0 - tp), (1, tp)] {
                        let pp = ip as usize + dp;
                        if pp < np {
                            acc[yy as usize * np + pp] += w as f64 * wy * wp;
                        }
                    }
                }
                total += w as f64;
            }
            // Peak value: the best 3 × 3 box sum.
            let box_at = |iy: usize, ip: usize| {
                let mut s = 0.0;
                for dy in -1isize..=1 {
                    let mut yy = iy as isize + dy;
                    if full {
                        yy = yy.rem_euclid(ny as isize - 1);
                    }
                    if !(0..ny as isize).contains(&yy) {
                        continue;
                    }
                    for dp in -1isize..=1 {
                        let pp = ip as isize + dp;
                        if (0..np as isize).contains(&pp) {
                            s += acc[yy as usize * np + pp as usize];
                        }
                    }
                }
                s
            };
            // Best pitch per yaw column, then yaw peaks with non-maximum suppression.
            let mut cols: Vec<(f64, usize, usize)> = (0..ny)
                .map(|iy| {
                    (0..np)
                        .map(|ip| (box_at(iy, ip), iy, ip))
                        .max_by(|a, b| a.0.total_cmp(&b.0))
                        .unwrap()
                })
                .collect();
            cols.sort_by(|a, b| b.0.total_cmp(&a.0));
            let sep = PEAK_SEPARATION_DEG / YAW_BIN_DEG;
            let mut kept: Vec<(f64, usize, usize)> = Vec::new();
            for c in cols {
                if kept.len() == opts.peaks_per_item || c.0 <= 0.0 {
                    break;
                }
                let close = kept.iter().any(|k| {
                    let d = (k.1 as f64 - c.1 as f64).abs();
                    let d = if full { d.min((ny - 1) as f64 - d) } else { d };
                    d < sep
                });
                if !close {
                    kept.push(c);
                }
            }
            for (v, iy, ip) in kept {
                out.push(Candidate {
                    item: group[0].0,
                    yaw_deg: wrap_deg(iy as f64 * YAW_BIN_DEG - yaw_half),
                    pitch_deg: ip as f64 * PITCH_BIN_DEG - opts.pitch_half_deg,
                    votes: v,
                    total,
                });
            }
        }
        out.sort_by(|a, b| b.votes.total_cmp(&a.votes));
        out
    }
}

fn wrap_deg(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bumpy synthetic skyline (rad) over the full circle.
    fn sky(az: f64) -> f64 {
        (0.04 * (3.0 * az).sin() + 0.02 * (11.0 * az + 1.0).sin() + 0.012 * (29.0 * az).cos())
            .max(0.01 * (7.0 * az).sin())
    }

    #[test]
    fn observed_curve_resamples_and_drops_outliers() {
        let pts: Vec<(f64, f64)> = (0..200)
            .map(|i| {
                let az = 1.0 + i as f64 * 0.004;
                let el = if i % 17 == 5 { -0.2 } else { sky(az) };
                (az, el)
            })
            .collect();
        let c = Curve::from_points(&pts, 1.4);
        assert!(!c.periodic);
        assert!(c.el.len() > 40);
        for (i, &e) in c.el.iter().enumerate() {
            let az = c.azimuth(i as isize);
            assert!((e - sky(az)).abs() < 0.01, "{i} {e} {}", sky(az));
        }
    }

    #[test]
    fn landmarks_move_with_yaw_and_pitch() {
        let full: Vec<f64> = (0..1440).map(|i| sky(i as f64 * TAU / 1440.0)).collect();
        let a = Curve::from_bins(&full).landmarks();
        assert!(a.len() > 20, "{}", a.len());
        // Observed: a 60° window, shifted by 12° in azimuth and 1° in elevation.
        let (dyaw, dpitch) = (12f64.to_radians(), 1f64.to_radians());
        let pts: Vec<(f64, f64)> = (0..256)
            .map(|i| {
                let az = 2.0 + i as f64 * 60f64.to_radians() / 256.0;
                (az - dyaw, sky(az) - dpitch)
            })
            .collect();
        let b = Curve::from_points(&pts, 2.5).landmarks();
        assert!(b.len() > 3, "{}", b.len());
        // Every observed peak has a rendered peak at the shifted place.
        for l in b.iter().filter(|l| l.kind == Kind::Peak) {
            let hit = a.iter().any(|m| {
                m.kind == Kind::Peak
                    && m.scale == l.scale
                    && (m.az - (l.az + dyaw)).abs() < 0.3f64.to_radians()
                    && (m.el - (l.el + dpitch)).abs() < 0.1f64.to_radians()
            });
            assert!(hit, "{l:?}");
        }
    }

    #[test]
    fn voting_finds_the_item_and_the_offsets() {
        let mut index = Index::default();
        let skies: Vec<Box<dyn Fn(f64) -> f64>> = vec![
            Box::new(|az| 0.5 * sky(az + 0.7)),
            Box::new(sky),
            Box::new(|az| sky(2.0 * az + 0.3) + 0.01),
        ];
        for (i, f) in skies.iter().enumerate() {
            let bins: Vec<f64> = (0..720).map(|k| f(k as f64 * TAU / 720.0)).collect();
            index.add(i as u32, &Curve::from_bins(&bins).landmarks(), true);
        }
        let (dyaw, dpitch) = (-140f64, 2.0f64);
        let pts: Vec<(f64, f64)> = (0..256)
            .map(|i| {
                let az = 4.0 + i as f64 * 60f64.to_radians() / 256.0;
                let el = if i % 9 == 0 { sky(az) - 0.05 } else { sky(az) };
                (az - dyaw.to_radians(), el - dpitch.to_radians())
            })
            .collect();
        let obs = Curve::from_points(&pts, pts[128].0).landmarks();
        let c = index.vote(
            &obs,
            &VoteOptions {
                yaw_half_deg: 180.0,
                pitch_half_deg: 5.0,
                peaks_per_item: 3,
            },
        );
        let best = c[0];
        assert_eq!(best.item, 1, "{c:?}");
        assert!((best.yaw_deg - dyaw).abs() < 1.0, "{best:?}");
        assert!((best.pitch_deg - dpitch).abs() < 0.75, "{best:?}");
        // A clear margin over the next proposal.
        assert!(best.votes > 1.5 * c[1].votes, "{c:?}");
    }
}
