//! FFT shortlist of yaws for the coarse skyline search ([`crate::solve::orientation_from_skyline`]).
//!
//! The coarse search scores every yaw step with the capped-L1 cost
//! sum_i min(|sky(f_i + s) - el_i - dp|, cap) over a pitch grid dp: a full sweep is
//! O(yaws x points x pitches). Made periodic with period T, the capped-L1 kernel is the
//! Fourier series a_0/2 + sum_k a_k cos(k w x), w = 2 pi / T,
//! a_k = 4 (cos(k w cap) - 1) / (T (k w)^2). With x = sky(f_i + s) - el_i - dp,
//! sum_i cos(k w x) = Re[X_k(s) e^{-i k w dp}], where X_k(s) is the circular
//! correlation over panorama bins of the photo points (splatted onto their two bins,
//! value e^{-i k w el_i}) with the panorama phasor e^{i k w sky(b)}: one FFT per
//! harmonic gives an approximate cost at every bin shift and pitch. The search then
//! scores exactly only the yaws near the best few local minima of that cost.

use rustfft::{num_complex::Complex64 as C64, FftPlanner};
use std::cell::RefCell;
use std::f64::consts::TAU;

/// Harmonics of the periodised kernel kept. Fewer smooth the cost too much to rank its
/// minima (K <= 3 lost the exact optimum in 17-66% of searches on Kodiak frames).
pub const HARMONICS: usize = 4;
/// Period T of the periodised kernel, degrees: several times the 1 deg cap, short
/// enough that 4 harmonics resolve the cap's corners.
pub const PERIOD_DEG: f64 = 6.0;
/// Local minima of the approximate cost rescored exactly.
pub const SHORTLIST: usize = 32;
/// Half-width, in panorama bins, of the yaw window rescored around each shortlisted shift
/// (the splatting moves a minimum by up to a bin).
pub const RESCORE_HALF_BINS: f64 = 1.5;

thread_local! {
    static PLANNER: RefCell<FftPlanner<f64>> = RefCell::new(FftPlanner::new());
}

/// Approximate capped-L1 cost (constant dropped) at each panorama shift s in 0..bins,
/// minimised over the pitch grid x0 + j h, j < n. `points` are (azimuth in bins,
/// elevation); `sky` has bins + 1 entries (NaN = none).
pub fn shift_costs(points: &[(f64, f64)], sky: &[f32], x0: f64, h: f64, n: usize, cap: f64) -> Vec<f64> {
    let bins = sky.len() - 1;
    let t = PERIOD_DEG.to_radians();
    let w = TAU / t;
    let (fwd, inv) = PLANNER.with(|p| {
        let mut p = p.borrow_mut();
        (p.plan_fft_forward(bins), p.plan_fft_inverse(bins))
    });
    let mut scratch = vec![C64::default(); fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len())];
    let mut cost = vec![0.0; bins * n];
    let mut pano = vec![C64::default(); bins];
    let mut mask = vec![C64::default(); bins];
    for k in 1..=HARMONICS {
        let kw = k as f64 * w;
        let a = 4.0 * ((kw * cap).cos() - 1.0) / (t * kw * kw);
        for (p, &e) in pano.iter_mut().zip(sky) {
            *p = if e.is_nan() { C64::default() } else { C64::from_polar(1.0, kw * e as f64) };
        }
        // Mask reversed (index -b) so the correlation is a circular convolution.
        mask.fill(C64::default());
        for &(f, el) in points {
            let b0 = f.floor();
            let tt = f - b0;
            let b0 = b0 as usize % bins;
            let b1 = (b0 + 1) % bins;
            let v = C64::from_polar(1.0, -kw * el);
            mask[(bins - b0) % bins] += v * (1.0 - tt);
            mask[(bins - b1) % bins] += v * tt;
        }
        fwd.process_with_scratch(&mut pano, &mut scratch);
        fwd.process_with_scratch(&mut mask, &mut scratch);
        for (p, m) in pano.iter_mut().zip(&mask) {
            *p *= m;
        }
        inv.process_with_scratch(&mut pano, &mut scratch);
        let rot: Vec<C64> = (0..n)
            .map(|j| C64::from_polar(a / bins as f64, -kw * (x0 + j as f64 * h)))
            .collect();
        for (s, x) in pano.iter().enumerate() {
            let row = &mut cost[s * n..(s + 1) * n];
            for (c, r) in row.iter_mut().zip(&rot) {
                *c += x.re * r.re - x.im * r.im;
            }
        }
    }
    cost.chunks_exact(n)
        .map(|r| r.iter().copied().fold(f64::INFINITY, f64::min))
        .collect()
}

/// Shifts at local minima of `cost` (circular) that `allowed` keeps, best first, at most `n`.
pub fn shortlist(cost: &[f64], n: usize, allowed: impl Fn(usize) -> bool) -> Vec<usize> {
    let b = cost.len();
    let mut m: Vec<usize> = (0..b)
        .filter(|&s| allowed(s) && cost[s] <= cost[(s + b - 1) % b] && cost[s] <= cost[(s + 1) % b])
        .collect();
    m.sort_by(|&x, &y| cost[x].total_cmp(&cost[y]));
    m.truncate(n);
    m
}

/// Yaw steps -ny..=ny (`step` deg apart) to score exactly, as a mask indexed iy + ny, or
/// `None` when the shortlist would rescore about as many yaws as the full sweep.
/// `points` and `sky` as for [`shift_costs`]; the pitch grid is x0 + j h, j < n (radians).
#[allow(clippy::too_many_arguments)]
pub fn yaw_candidates(
    points: &[(f64, f64)],
    sky: &[f32],
    x0: f64,
    h: f64,
    n: usize,
    cap: f64,
    step: f64,
    ny: i32,
) -> Option<Vec<bool>> {
    let bins = sky.len() - 1;
    let bin_deg = 360.0 / bins as f64;
    let half = RESCORE_HALF_BINS * bin_deg;
    let per_min = 2.0 * (half / step).ceil() + 1.0;
    if (2 * ny + 1) as f64 <= SHORTLIST as f64 * per_min {
        return None;
    }
    let cost = shift_costs(points, sky, x0, h, n, cap);
    let yaw_of = |s: usize| {
        let y = s as f64 * bin_deg;
        if y > 180.0 { y - 360.0 } else { y }
    };
    let reach = ny as f64 * step + bin_deg;
    let mut want = vec![false; (2 * ny + 1) as usize];
    for s in shortlist(&cost, SHORTLIST, |s| yaw_of(s).abs() <= reach) {
        let c = yaw_of(s);
        let lo = (((c - half) / step).floor() as i32).max(-ny);
        let hi = (((c + half) / step).ceil() as i32).min(ny);
        for iy in lo..=hi {
            want[(iy + ny) as usize] = true;
        }
    }
    Some(want)
}
