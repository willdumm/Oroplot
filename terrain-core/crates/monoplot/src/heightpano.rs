//! The pieces of a continuous position and height search against one render per site
//! (used by [`crate::ctrl1`]; the experiments are docs/experiments/anneal.md and ctrl1.md on
//! the `experiments/pose-search` bookmark).
//!
//! - [`HeightPanorama`]: one panorama rendered *above* the highest height of interest keeps,
//!   per azimuth, every terrain sample visible from up there. Lowering the eye only raises
//!   nearer samples more than farther ones, so a sample hidden from the top stays hidden
//!   and the skyline from any lower eye height is the upper envelope of one line per
//!   sample, tan el(z) = tᵢ + (z_top − z)·wᵢ. Each azimuth keeps that envelope (a convex
//!   hull), so the height is continuous and costs no render. Horizontal moves use
//!   first-order parallax, and the camera is re-rendered where it settles.
//! - [`Observed`] skyline, a Gaussian [`Blur`] along the image columns (the residuals are
//!   blurred at a scale that shrinks to zero as a solve converges), the Cauchy kernel and
//!   the site pattern.

use crate::altitude::MIN_AGL_M;
use crate::camera::Camera;
use crate::horizon::{HorizonOptions, Panorama};
use geo_util::{EnuFrame, LonLatAlt};
use nalgebra::Vector3;
use std::f64::consts::TAU;
use terrain::Terrain;

/// Per-point misfit cap (px) of the scores, as in [`crate::altitude`].
pub const SCORE_CAP_PX: f64 = 20.0;

/// Upper envelope of lines y = t + w·u (one per terrain sample of an azimuth), with the
/// ground distance d of each line, for u = z_top − z.
#[derive(Debug, Clone, Default)]
pub struct Hull {
    /// (t, w, d), slopes w increasing.
    lines: Vec<(f64, f64, f64)>,
    /// `breaks[i]`: the u where `lines[i + 1]` takes over from `lines[i]`.
    breaks: Vec<f64>,
}

impl Hull {
    /// Builds the envelope of `lines` (t, w, d) in any order.
    pub fn new(mut lines: Vec<(f64, f64, f64)>) -> Self {
        lines.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.total_cmp(&b.0)));
        let mut st: Vec<(f64, f64, f64)> = Vec::new();
        let cross = |a: &(f64, f64, f64), b: &(f64, f64, f64)| (a.0 - b.0) / (b.1 - a.1);
        for l in lines {
            // Equal slopes: the later one (sorted by t) is higher.
            if st.last().is_some_and(|s| s.1 == l.1) {
                st.pop();
            }
            while st.len() >= 2 {
                let (a, b) = (&st[st.len() - 2], &st[st.len() - 1]);
                if cross(a, &l) <= cross(a, b) {
                    st.pop();
                } else {
                    break;
                }
            }
            st.push(l);
        }
        let breaks = st.windows(2).map(|p| cross(&p[0], &p[1])).collect();
        Self { lines: st, breaks }
    }

    pub fn is_empty(&self) -> bool {
        self.lines.is_empty()
    }

    pub fn len(&self) -> usize {
        self.lines.len()
    }

    /// Maximum of the lines at `u`, and the distance of the line attaining it.
    pub fn eval(&self, u: f64) -> Option<(f64, f64)> {
        let i = self.breaks.partition_point(|&b| b <= u);
        self.lines.get(i).map(|&(t, w, d)| (t + w * u, d))
    }
}

/// A panorama rendered at `z_top` that gives the skyline from any eye height below it at
/// the same horizontal position (exactly, up to the march's sampling), and from nearby
/// positions to first order (see the module docs).
pub struct HeightPanorama {
    /// Site (lon, lat) and the altitude rendered from.
    pub origin: LonLatAlt,
    pub frame: EnuFrame,
    pub z_top: f64,
    bins: usize,
    hulls: Vec<Hull>,
}

impl HeightPanorama {
    /// Renders at `origin` (its altitude is the top height) with `opts`.
    pub fn render(
        terrain: &Terrain,
        origin: LonLatAlt,
        refraction_k: f64,
        opts: &HorizonOptions,
    ) -> Self {
        Self::from_panorama(&Panorama::render(terrain, origin, refraction_k, opts))
    }

    pub fn from_panorama(p: &Panorama) -> Self {
        let z_top = p.origin().alt;
        let hulls = (0..p.bins)
            .map(|i| {
                let az = p.bin_azimuth(i);
                let re = p.sphere.effective_radius(az);
                Hull::new(
                    p.profile(i)
                        .iter()
                        .filter_map(|s| {
                            let (d, t) = (s.d as f64, (s.el as f64).tan());
                            let (st, ct) = (d / re).sin_cos();
                            // tan el = (cos θ − (R + z)/(R + h)) / sin θ: solve for R + h.
                            let den = ct - t * st;
                            (den > 0.0 && st > 0.0).then(|| {
                                let rh = (re + z_top) / den;
                                (t, 1.0 / (rh * st), d)
                            })
                        })
                        .collect(),
                )
            })
            .collect();
        let o = p.origin();
        Self {
            origin: o,
            frame: EnuFrame::new(LonLatAlt::new(o.lon, o.lat, 0.0)),
            z_top,
            bins: p.bins,
            hulls,
        }
    }

    /// The envelope from skyline-only panoramas of one horizontal position at several
    /// altitudes (as [`crate::skyline_fast::render_skylines`] gives; same bins and sector),
    /// lines relative to the highest of them. Each bin keeps the line of every height's
    /// skyline sample, so the skyline is exact at those heights and, between them, misses
    /// only samples that are on the envelope there and at no rendered height.
    pub fn from_skylines(panos: &[Panorama]) -> Self {
        let top = panos
            .iter()
            .max_by(|a, b| a.origin().alt.total_cmp(&b.origin().alt))
            .expect("at least one panorama");
        let z_top = top.origin().alt;
        let bins = top.bins;
        let hulls = (0..bins)
            .map(|i| {
                let az = top.bin_azimuth(i);
                Hull::new(
                    panos
                        .iter()
                        .flat_map(|p| {
                            let re = p.sphere.effective_radius(az);
                            let z = p.origin().alt;
                            p.profile(i).last().and_then(move |s| {
                                let (d, t) = (s.d as f64, (s.el as f64).tan());
                                let (st, ct) = (d / re).sin_cos();
                                let den = ct - t * st;
                                (den > 0.0 && st > 0.0).then(|| {
                                    let rh = (re + z) / den;
                                    ((ct - (re + z_top) / rh) / st, 1.0 / (rh * st), d)
                                })
                            })
                        })
                        .collect(),
                )
            })
            .collect();
        let o = top.origin();
        Self {
            origin: o,
            frame: EnuFrame::new(LonLatAlt::new(o.lon, o.lat, 0.0)),
            z_top,
            bins,
            hulls,
        }
    }

    /// [`Self::from_skylines`] of one march of the skyline-only renderer at `agls` above
    /// the ground `ground` at (lon, lat), each with its own reach
    /// ([`HorizonOptions::reach_for_height`]); bins, step and sector from `opts`.
    pub fn render_fast(
        terrain: &Terrain,
        lon: f64,
        lat: f64,
        ground: f64,
        agls: &[f64],
        refraction_k: f64,
        opts: &HorizonOptions,
    ) -> Self {
        let views: Vec<(f64, f64)> = agls
            .iter()
            .map(|&a| (ground + a, opts.reach_for_height(a).max_dist))
            .collect();
        let (panos, _) =
            crate::skyline_fast::render_skylines(terrain, lon, lat, &views, refraction_k, opts);
        Self::from_skylines(&panos)
    }

    /// Skyline (tan el, d) of bin `i` from altitude `z` at the site.
    fn bin(&self, i: usize, z: f64) -> Option<(f64, f64)> {
        self.hulls[i % self.bins].eval(self.z_top - z)
    }

    /// Linear interpolation in azimuth of (tan el, 1/d) from altitude `z` at the site.
    fn interp(&self, az: f64, z: f64) -> Option<(f64, f64)> {
        let f = az.rem_euclid(TAU) / TAU * self.bins as f64;
        let i0 = f.floor() as usize % self.bins;
        let t = f - f.floor();
        match (self.bin(i0, z), self.bin(i0 + 1, z)) {
            (Some(a), Some(b)) => Some((a.0 * (1.0 - t) + b.0 * t, (1.0 - t) / a.1 + t / b.1)),
            (Some(a), None) | (None, Some(a)) => Some((a.0, 1.0 / a.1)),
            (None, None) => None,
        }
    }

    /// Skyline elevation angle (rad) and its distance (m) at azimuth `az`, seen from
    /// altitude `z` at horizontal offset `en` (m) from the site.
    pub fn sky(&self, az: f64, z: f64, en: [f64; 2]) -> Option<(f64, f64)> {
        if en == [0.0, 0.0] {
            let (t, inv_d) = self.interp(az, z)?;
            return Some((t.atan(), 1.0 / inv_d));
        }
        let cross = |a: f64| en[0] * a.cos() - en[1] * a.sin();
        // The site azimuth whose skyline point appears at `az` (one fixed-point step).
        let (_, inv_d) = self.interp(az, z)?;
        let az0 = az + cross(az) * inv_d;
        let (t, inv_d0) = self.interp(az0, z)?;
        let d0 = 1.0 / inv_d0;
        let radial = en[0] * az0.sin() + en[1] * az0.cos();
        let d = (d0 - radial).max(0.2 * d0);
        Some(((t * d0 / d).atan(), d))
    }

    /// Whether the panorama has any terrain.
    pub fn is_empty(&self) -> bool {
        self.hulls.iter().all(Hull::is_empty)
    }
}

/// The photo skyline: pixels, camera-frame bearings, a median-filtered copy (for the
/// blurred levels: isolated outlier columns do not smear into their neighbours) and the
/// intrinsics' vertical focal length.
pub struct Observed {
    pub(crate) px: Vec<[f64; 2]>,
    pub(crate) bearings: Vec<Vector3<f64>>,
    pub(crate) bearings_med: Vec<Vector3<f64>>,
    pub(crate) f: f64,
}

impl Observed {
    /// The skyline of a photo taken with `cam`'s intrinsics, evenly thinned to at most
    /// `max_points` (after the median filter, which uses every point).
    pub fn new(cam: &Camera, skyline: &[[f64; 2]], max_points: usize) -> Self {
        let mut all = skyline.to_vec();
        all.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let n = all.len();
        let keep: Vec<usize> = if n <= max_points {
            (0..n).collect()
        } else {
            (0..max_points).map(|i| i * n / max_points).collect()
        };
        let px: Vec<[f64; 2]> = keep.iter().map(|&i| all[i]).collect();
        let bearing = |p: [f64; 2]| {
            let (x, y) = cam.intrinsics.from_pixel(p);
            Vector3::new(x, y, 1.0).normalize()
        };
        let med: Vec<[f64; 2]> = keep
            .iter()
            .map(|&i| {
                let lo = i.saturating_sub(2);
                let hi = (i + 3).min(n);
                let mut ys: Vec<f64> = all[lo..hi].iter().map(|p| p[1]).collect();
                ys.sort_by(f64::total_cmp);
                [all[i][0], ys[ys.len() / 2]]
            })
            .collect();
        Self {
            bearings: px.iter().map(|&p| bearing(p)).collect(),
            bearings_med: med.iter().map(|&p| bearing(p)).collect(),
            px,
            f: cam.intrinsics.fy,
        }
    }

    pub fn len(&self) -> usize {
        self.px.len()
    }

    pub fn is_empty(&self) -> bool {
        self.px.is_empty()
    }
}

/// Gaussian blur along the image columns: for each point, the band of neighbours and
/// their weights, and the factor 1/√k_eff that keeps the blurred residuals (correlated over
/// about k_eff points) from counting k_eff times.
pub(crate) struct Blur {
    pub(crate) band: Vec<(usize, Vec<f64>)>,
    pub(crate) scale: Vec<f64>,
}

impl Blur {
    pub(crate) fn new(xs: &[f64], sigma_px: f64) -> Option<Self> {
        if sigma_px <= 0.0 {
            return None;
        }
        let (mut band, mut scale) = (Vec::new(), Vec::new());
        for &xi in xs {
            let lo = xs.partition_point(|&x| x < xi - 3.0 * sigma_px);
            let hi = xs.partition_point(|&x| x <= xi + 3.0 * sigma_px);
            let w: Vec<f64> = xs[lo..hi]
                .iter()
                .map(|&x| (-(x - xi).powi(2) / (2.0 * sigma_px * sigma_px)).exp())
                .collect();
            let (s1, s2) = w.iter().fold((0.0, 0.0), |(a, b), w| (a + w, b + w * w));
            scale.push((s2 / (s1 * s1)).sqrt());
            band.push((lo, w));
        }
        Some(Self { band, scale })
    }
}

/// Height above the ground (m) of the search's log-height coordinate: agl = MIN_AGL_M + exp(l).
pub fn agl_of(l: f64) -> f64 {
    MIN_AGL_M + l.exp()
}

pub fn l_of(agl: f64) -> f64 {
    (agl - MIN_AGL_M).max(0.01).ln()
}
/// Image-plane slope (dy/dx) of the rendered rows at each point, from its neighbours.
pub(crate) fn slopes(xs: &[f64], rows: &[f64]) -> Vec<f64> {
    let n = xs.len();
    (0..n)
        .map(|i| {
            let a = if i > 0 && rows[i - 1].is_finite() {
                i - 1
            } else {
                i
            };
            let b = if i + 1 < n && rows[i + 1].is_finite() {
                i + 1
            } else {
                i
            };
            if a == b || !rows[a].is_finite() || !rows[b].is_finite() {
                0.0
            } else {
                (rows[b] - rows[a]) / (xs[b] - xs[a])
            }
        })
        .collect()
}

/// Blurs `v` (NaN = missing) with `blur`; a point with no valid neighbour stays NaN.
pub(crate) fn blurred(blur: &Blur, v: &[f64]) -> Vec<f64> {
    blur.band
        .iter()
        .map(|(lo, w)| {
            let (s, sw) = w
                .iter()
                .enumerate()
                .filter(|(k, _)| v[lo + k].is_finite())
                .fold((0.0, 0.0), |(s, sw), (k, w)| (s + w * v[lo + k], sw + w));
            if sw > 1e-9 {
                s / sw
            } else {
                f64::NAN
            }
        })
        .collect()
}

/// Cauchy-robustified residual: r' with r'²/2 = (c²/2)·ln(1 + (r/c)²).
pub(crate) fn cauchy(r: f64, c: f64) -> f64 {
    r.signum() * c * (r / c).powi(2).ln_1p().sqrt()
}

/// Sunflower (Vogel) pattern of `n` offsets (m, east and north) within `radius`, centre first.
pub fn sites(n: usize, radius: f64) -> Vec<[f64; 2]> {
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    (0..n.max(1))
        .map(|k| {
            if k == 0 {
                return [0.0, 0.0];
            }
            let r = radius * ((k as f64 - 0.5) / (n - 1) as f64).sqrt();
            let a = k as f64 * golden;
            [r * a.sin(), r * a.cos()]
        })
        .collect()
}

/// Geometric ladder of `n` heights (m) from `lo` to `hi`.
fn geometric(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    (0..n)
        .map(|k| lo * (hi / lo).powf(k as f64 / (n - 1) as f64))
        .collect()
}

/// Heights (m) of a polish stack for a candidate at `agl` rendered up to `top`: `n` heights
/// from a third of `agl` through `agl` itself (so the envelope is exact where the candidate
/// starts) to `top`.
pub(crate) fn polish_stack(agl: f64, top: f64, n: usize) -> Vec<f64> {
    let agl = agl.clamp(MIN_AGL_M, top);
    let below = (n / 2).max(2);
    let mut h = geometric((agl / 3.0).max(MIN_AGL_M), agl, below);
    h.extend(
        geometric(agl, top, (n + 1 - below).max(2))
            .into_iter()
            .skip(1),
    );
    h.dedup_by(|a, b| (*a - *b).abs() < 0.01);
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hull_matches_brute_force() {
        let mut s = 12345u64;
        let mut rnd = || {
            s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (s >> 11) as f64 / (1u64 << 53) as f64
        };
        for _ in 0..20 {
            let lines: Vec<(f64, f64, f64)> = (0..50)
                .map(|_| {
                    let d = 10.0 + 1e4 * rnd();
                    (rnd() - 0.5, 1.0 / d, d)
                })
                .collect();
            let h = Hull::new(lines.clone());
            for k in 0..200 {
                let u = -3000.0 + 30.0 * k as f64;
                let brute = lines
                    .iter()
                    .map(|l| l.0 + l.1 * u)
                    .fold(f64::NEG_INFINITY, f64::max);
                let (v, _) = h.eval(u).unwrap();
                assert!((v - brute).abs() < 1e-9, "u {u}: {v} vs {brute}");
            }
        }
    }

    #[test]
    fn cauchy_is_quadratic_near_zero() {
        assert!((cauchy(0.01, 1.0) - 0.01).abs() < 1e-5);
        assert!(cauchy(100.0, 1.0) < 4.0);
        assert!(cauchy(-2.0, 1.0) < 0.0);
    }

    #[test]
    fn sites_are_within_the_radius() {
        let s = sites(19, 1500.0);
        assert_eq!(s.len(), 19);
        assert_eq!(s[0], [0.0, 0.0]);
        assert!(s.iter().all(|p| p[0].hypot(p[1]) <= 1500.0 + 1e-9));
    }

    #[test]
    fn blur_weights_preserve_a_constant() {
        let xs: Vec<f64> = (0..50).map(|i| 4.0 * i as f64).collect();
        let b = Blur::new(&xs, 10.0).unwrap();
        let v = vec![2.5; 50];
        assert!(blurred(&b, &v).iter().all(|x| (x - 2.5).abs() < 1e-12));
        // About 2√π σ / spacing ≈ 8.9 points share a kernel.
        assert!(
            (1.0 / b.scale[25].powi(2) - 8.86).abs() < 0.2,
            "{}",
            b.scale[25]
        );
    }
}
