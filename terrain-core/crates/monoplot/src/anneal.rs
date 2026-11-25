//! Annealed continuous pose search (graduated non-convexity): horizontal position, height
//! and orientation are solved together by a few Levenberg–Marquardt runs whose skyline
//! residual is blurred at an angular scale σ that shrinks from a few degrees to zero, with
//! the robust kernel narrowing at the same rate. It stands in for the three discrete
//! searches of [`crate::location`] (hex grid of positions × height ladder × yaw/pitch grid).
//!
//! Pieces:
//! - [`HeightPanorama`]: one panorama rendered *above* the highest height of interest keeps,
//!   per azimuth, every terrain sample visible from up there. Lowering the eye only raises
//!   nearer samples more than farther ones, so a sample hidden from the top stays hidden
//!   and the skyline from any lower eye height is the upper envelope of one line per
//!   sample, tan el(z) = tᵢ + (z_top − z)·wᵢ. Each azimuth keeps that envelope (a convex
//!   hull), so the height is continuous and costs no render (the height ladder goes).
//!   Horizontal moves use the first-order parallax of [`Panorama::skyline_el_from`], and
//!   the camera is re-rendered where it settles.
//! - The residual is the image-plane normal distance between the observed skyline and the
//!   rendered one (the vertical misfit divided by √(1 + slope²)), after both are blurred
//!   by a Gaussian of σ along the image columns, behind a Cauchy kernel of scale ~σ.
//! - Parameters: yaw, pitch, roll, east, north and log height above the ground. The
//!   pitch/height and yaw/cross-track couplings are taken out by reparameterising: when the
//!   height (or the cross-track position) changes, pitch (yaw) moves with it by the angle
//!   through which the distant skyline moves, so LM walks along the valley.
//! - Starts: a few sites (a sunflower pattern within the search radius, each one render),
//!   a few yaws and a few heights at each; the starts are cheap (no render).

use crate::altitude::{AltitudeInput, MIN_AGL_M};
use crate::camera::{Camera, Orientation};
use crate::horizon::{self, HorizonOptions, Panorama};
use crate::lm::{self, LmOptions};
use crate::solve::ControlPoint;
use crate::MonoplotError;
use geo_util::{EnuFrame, LonLatAlt};
use nalgebra::{DVector, Vector3};
use std::f64::consts::TAU;
use terrain::Terrain;

/// Per-point misfit cap (px) of the scores, as in [`crate::altitude`].
pub const SCORE_CAP_PX: f64 = 20.0;
/// Skyline σ (px) the residuals are divided by.
const SKY_SIGMA_PX: f64 = 3.0;
/// Narrowest Cauchy scale (px), used at σ = 0.
const MIN_ROBUST_PX: f64 = 3.0;
/// Site renders are this many times coarser than full resolution (as the location grid);
/// polish renders [`POLISH_COARSE`], the winner full resolution.
const SITE_COARSE: f64 = 6.0;
const POLISH_COARSE: f64 = 3.0;
/// Annealing levels run when polishing a candidate (σ ≤ this, degrees).
const POLISH_FROM_SIGMA_DEG: f64 = 1.0;
/// Re-renders per polished candidate.
const POLISH_ROUNDS: usize = 3;
/// Starts kept per site after the coarsest level.
const KEEP_PER_SITE: usize = 4;
/// Polished candidates.
const POLISH_CANDIDATES: usize = 3;
/// A control point ([`AnnealOptions::use_control`]) counts as this many skyline points, with
/// a pixel σ of [`CONTROL_SIGMA_PX`] (or the blur scale, if larger).
const CONTROL_WEIGHT: f64 = 4.0;
const CONTROL_SIGMA_PX: f64 = 2.0;
/// Cauchy scale (in σ) of [`PolishPoint`] residuals.
const POLISH_POINT_ROBUST: f64 = 3.0;
/// With [`AnnealOptions::polish_all_full`], candidates within this ratio (plus margin) of
/// the best coarse-polished score are polished at full resolution.
const FULL_POLISH_RATIO: f64 = 1.5;
const FULL_POLISH_MARGIN_PX: f64 = 0.5;

#[derive(Debug, Clone)]
pub struct AnnealOptions {
    /// Search radius around the prior position (m).
    pub radius_m: f64,
    /// Horizontal start sites (one render each), the prior first.
    pub sites: usize,
    /// Yaw starts spread over the yaw search window.
    pub yaw_starts: usize,
    /// Starting heights above the ground (m).
    pub heights_agl: Vec<f64>,
    /// Blur scales (degrees), widest first; the last should be 0.
    pub sigmas_deg: Vec<f64>,
    /// Height above the site ground the site panoramas are rendered from (m): heights up to
    /// this are exact.
    pub top_agl_m: f64,
    /// Use the image-plane normal residual (else the vertical one).
    pub normal: bool,
    /// Blur the skylines at the levels with σ > 0 (else every level is unblurred and only
    /// the robust scale anneals).
    pub blur: bool,
    /// Polish with the skyline-only renderer ([`crate::skyline_fast`]): each polish render
    /// is one march at [`Self::polish_stack`] heights (from a third of the candidate's height
    /// through it to the top), whose skyline samples make the envelope
    /// ([`HeightPanorama::from_skylines`]); the finalists are then scored against an exact
    /// skyline-only render at their pose. Else one full render from the top.
    pub fast: bool,
    pub polish_stack: usize,
    /// Site renders as a skyline-only stack of [`Self::stack_heights`] heights (standing
    /// height to the top) instead of one full render from the top.
    pub fast_sites: bool,
    pub stack_heights: usize,
    /// Per site, also keep the best start of each settled-height band (< 30 m, 30–300 m,
    /// ≥ 300 m) after the coarsest level, besides the best few overall.
    pub band_keep: bool,
    /// Distinct candidates polished.
    pub polish_candidates: usize,
    /// Polish every candidate to full resolution (not only the winner) and return them all
    /// as [`AnnealResult::finalists`].
    pub polish_all_full: bool,
    /// Polish candidates at full resolution directly (no coarser polish first).
    pub polish_direct: bool,
    /// Use the first control point of the input as a residual in every solve and score.
    pub use_control: bool,
}

impl Default for AnnealOptions {
    fn default() -> Self {
        Self {
            radius_m: 1500.0,
            sites: 7,
            yaw_starts: 5,
            heights_agl: vec![3.0, 60.0, 1000.0],
            sigmas_deg: vec![4.0, 2.0, 1.0, 0.5, 0.25, 0.0],
            top_agl_m: 4000.0,
            normal: true,
            blur: true,
            fast: false,
            polish_stack: 8,
            fast_sites: false,
            stack_heights: 24,
            band_keep: false,
            polish_candidates: POLISH_CANDIDATES,
            polish_all_full: false,
            polish_direct: false,
            use_control: false,
        }
    }
}

/// A polished candidate.
#[derive(Debug, Clone)]
pub struct Finalist {
    pub camera: Camera,
    pub agl_m: f64,
    /// Mean capped vertical and search-residual misfits (px), as in [`AnnealResult`].
    pub score_px: f64,
    pub normal_score_px: f64,
    /// Per observed point: vertical and image-plane normal misfit (px, NaN = no skyline),
    /// against the candidate's last render.
    pub misfits: Vec<[f64; 2]>,
    /// Control-point reprojection error (px), with [`AnnealOptions::use_control`].
    pub control_px: Option<f64>,
}

/// One annealed run: where it started, where it ended and how well it fits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnnealTrial {
    pub site: usize,
    pub start_yaw_deg: f64,
    pub start_agl_m: f64,
    /// Settled offset from the prior (m, east and north), height above ground.
    pub en_m: [f64; 2],
    pub agl_m: f64,
    pub yaw_deg: f64,
    pub score_px: f64,
}

#[derive(Debug, Clone)]
pub struct AnnealResult {
    pub camera: Camera,
    pub agl_m: f64,
    /// Mean capped vertical misfit (px), comparable with [`crate::altitude`]'s score.
    pub score_px: f64,
    /// Mean capped image-plane normal misfit (px).
    pub normal_score_px: f64,
    /// Horizontal distance from the prior (m).
    pub moved_m: f64,
    pub renders: usize,
    /// Wall time spent rendering, and in the whole search (s).
    pub render_s: f64,
    /// Wall time until the site starts were annealed (s): site renders and their LM.
    pub site_s: f64,
    pub total_s: f64,
    pub trials: Vec<AnnealTrial>,
    /// The polished candidates, best first: only the winner unless
    /// [`AnnealOptions::polish_all_full`].
    pub finalists: Vec<Finalist>,
}

// ---------------------------------------------------------------------------------------
// Height-continuous panorama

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
            (Some(a), Some(b)) => Some((
                a.0 * (1.0 - t) + b.0 * t,
                (1.0 - t) / a.1 + t / b.1,
            )),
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

    /// Skyline (azimuth, elevation angle) of every bin with terrain, from altitude `z` at
    /// the site.
    pub fn skyline_at(&self, z: f64) -> Vec<(f64, f64)> {
        (0..self.bins)
            .filter_map(|i| {
                let (t, _) = self.bin(i, z)?;
                Some((i as f64 * TAU / self.bins as f64, t.atan()))
            })
            .collect()
    }
}

// ---------------------------------------------------------------------------------------
// Diagnostic scores (identifiability)

/// Skyline misfit of one camera under several residuals (px, each per-point value capped at
/// [`SCORE_CAP_PX`], a point without a rendered skyline counting as the cap).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkylineScores {
    /// Vertical misfit, as [`crate::altitude`]'s score.
    pub vertical: f64,
    /// Image-plane normal misfit (vertical / √(1 + slope²)).
    pub normal: f64,
    /// 2D chamfer: distance to the nearest point of the projected rendered skyline.
    pub chamfer: f64,
    /// Normal misfit after blurring both skylines at 2°, 1° and 0.5°.
    pub blurred: [f64; 3],
}

/// Blur scales (degrees) of [`SkylineScores::blurred`].
pub const DIAG_SIGMAS_DEG: [f64; 3] = [2.0, 1.0, 0.5];

/// Scores `cam` against a full-resolution panorama rendered at its position.
pub fn skyline_scores(
    terrain: &Terrain,
    cam: &Camera,
    skyline: &[[f64; 2]],
    horizon: &HorizonOptions,
) -> Option<SkylineScores> {
    let p = cam.position;
    let agl = (p.alt - terrain.elevation(p.lon, p.lat)?).max(0.0);
    let opts = HorizonOptions {
        sector: horizon::camera_sector(cam, 2f64.to_radians()),
        ..horizon.reach_for_height(agl)
    };
    let hp = HeightPanorama::render(terrain, p, cam.refraction_k, &opts);
    let obs = Observed::new(cam, skyline, usize::MAX);
    if obs.is_empty() {
        return None;
    }
    let o = cam.orientation;
    let pose = Pose {
        yaw: o.yaw,
        pitch: o.pitch,
        roll: o.roll,
        en: [0.0, 0.0],
        l: 0.0,
    };
    let m = point_misfits(&hp, &obs, &pose, p.alt);
    let blurred = DIAG_SIGMAS_DEG.map(|s| {
        let b = blurred_misfits(&hp, &obs, &pose, p.alt, s.to_radians() * obs.f, true);
        let b: Vec<[f64; 2]> = b.iter().map(|&v| [v, v]).collect();
        capped_mean(&b, false)
    });
    Some(SkylineScores {
        vertical: capped_mean(&m, false),
        normal: capped_mean(&m, true),
        chamfer: chamfer(cam, &hp.skyline_at(p.alt), &obs.px),
        blurred,
    })
}

/// Mean capped distance (px) from each observed point to the polyline of the rendered
/// skyline (`sky`: azimuth, elevation per bin, in bin order) projected into `cam`.
pub fn chamfer(cam: &Camera, sky: &[(f64, f64)], px: &[[f64; 2]]) -> f64 {
    let bin_step = sky
        .windows(2)
        .map(|w| (w[1].0 - w[0].0).abs())
        .fold(f64::INFINITY, f64::min);
    let pts: Vec<Option<[f64; 2]>> = sky
        .iter()
        .map(|&(az, el)| cam.enu_dir_to_pixel(&crate::camera::az_el_to_enu(az, el)))
        .collect();
    let seg = |a: [f64; 2], b: [f64; 2], q: [f64; 2]| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 {
            (((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (q[0] - a[0] - t * dx).hypot(q[1] - a[1] - t * dy)
    };
    if px.is_empty() {
        return f64::INFINITY;
    }
    px.iter()
        .map(|&q| {
            let mut best = SCORE_CAP_PX;
            for (k, w) in pts.windows(2).enumerate() {
                // Only consecutive bins (no gap in the sector) form a segment.
                if (sky[k + 1].0 - sky[k].0 - bin_step).abs() > 1e-9 {
                    continue;
                }
                if let (Some(a), Some(b)) = (w[0], w[1]) {
                    if a[0].min(b[0]) - SCORE_CAP_PX > q[0] || a[0].max(b[0]) + SCORE_CAP_PX < q[0]
                    {
                        continue;
                    }
                    best = best.min(seg(a, b, q));
                }
            }
            best
        })
        .sum::<f64>()
        / px.len() as f64
}

// ---------------------------------------------------------------------------------------
// Observations and residuals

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

/// A camera pose in the search's own terms: orientation (degrees), offset from the site
/// (m, east and north) and log height above the ground (agl = 1 m + exp(l)).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
    pub en: [f64; 2],
    pub l: f64,
}

pub fn agl_of(l: f64) -> f64 {
    MIN_AGL_M + l.exp()
}

pub fn l_of(agl: f64) -> f64 {
    (agl - MIN_AGL_M).max(0.01).ln()
}

/// Per-point misfits (px) of a pose against a height panorama: vertical (el obs − el sky)
/// and image-plane normal, unblurred, `None` where there is no rendered skyline.
fn misfits(
    hp: &HeightPanorama,
    obs: &Observed,
    pose: &Pose,
    z: f64,
    med: bool,
) -> (Vec<Option<f64>>, Vec<f64>) {
    let r = Orientation::new(pose.yaw, pose.pitch, pose.roll).enu_from_cam();
    let b = if med { &obs.bearings_med } else { &obs.bearings };
    let e: Vec<Option<f64>> = b
        .iter()
        .map(|b| {
            let v = r * b;
            let (az, el) = crate::camera::az_el(&v);
            hp.sky(az, z, pose.en).map(|(s, _)| (el - s) * obs.f)
        })
        .collect();
    // Rendered skyline rows near each observed point, for the slope.
    let rows: Vec<f64> = obs
        .px
        .iter()
        .zip(&e)
        .map(|(p, e)| e.map_or(f64::NAN, |e| p[1] + e))
        .collect();
    (e, rows)
}

/// Image-plane slope (dy/dx) of the rendered rows at each point, from its neighbours.
pub(crate) fn slopes(xs: &[f64], rows: &[f64]) -> Vec<f64> {
    let n = xs.len();
    (0..n)
        .map(|i| {
            let a = if i > 0 && rows[i - 1].is_finite() { i - 1 } else { i };
            let b = if i + 1 < n && rows[i + 1].is_finite() { i + 1 } else { i };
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

/// Unblurred per-point misfits (px, NaN = no skyline): vertical and image-plane normal.
pub fn point_misfits(hp: &HeightPanorama, obs: &Observed, pose: &Pose, z: f64) -> Vec<[f64; 2]> {
    let (e, rows) = misfits(hp, obs, pose, z, false);
    let xs: Vec<f64> = obs.px.iter().map(|p| p[0]).collect();
    let s = slopes(&xs, &rows);
    e.iter()
        .zip(&s)
        .map(|(e, s)| match e {
            Some(e) => [*e, e / (1.0 + s * s).sqrt()],
            None => [f64::NAN, f64::NAN],
        })
        .collect()
}

/// Mean capped misfit (px) over the points: vertical (`normal` false) or normal.
pub fn capped_mean(m: &[[f64; 2]], normal: bool) -> f64 {
    if m.is_empty() {
        return f64::INFINITY;
    }
    let k = usize::from(normal);
    m.iter()
        .map(|v| {
            if v[k].is_finite() {
                v[k].abs().min(SCORE_CAP_PX)
            } else {
                SCORE_CAP_PX
            }
        })
        .sum::<f64>()
        / m.len() as f64
}

/// Blurred misfits (px) at scale `sigma_px` (0 = unblurred): normal or vertical.
pub fn blurred_misfits(
    hp: &HeightPanorama,
    obs: &Observed,
    pose: &Pose,
    z: f64,
    sigma_px: f64,
    normal: bool,
) -> Vec<f64> {
    let xs: Vec<f64> = obs.px.iter().map(|p| p[0]).collect();
    let blur = Blur::new(&xs, sigma_px);
    let (e, rows) = misfits(hp, obs, pose, z, blur.is_some());
    let ev: Vec<f64> = e.iter().map(|e| e.unwrap_or(f64::NAN)).collect();
    let (eb, rb) = match &blur {
        Some(b) => (blurred(b, &ev), blurred(b, &rows)),
        None => (ev, rows),
    };
    let s = slopes(&xs, &rb);
    eb.iter()
        .zip(&s)
        .map(|(e, s)| if normal { e / (1.0 + s * s).sqrt() } else { *e })
        .collect()
}

/// Cauchy-robustified residual: r' with r'²/2 = (c²/2)·ln(1 + (r/c)²).
pub(crate) fn cauchy(r: f64, c: f64) -> f64 {
    r.signum() * c * (r / c).powi(2).ln_1p().sqrt()
}

// ---------------------------------------------------------------------------------------
// One annealing level

/// What a level needs besides the pose.
struct Level<'a> {
    hp: &'a HeightPanorama,
    obs: &'a Observed,
    terrain: &'a Terrain,
    /// Prior orientation (degrees) and its σ.
    prior: (f64, f64, f64),
    prior_sigma: (f64, f64, f64),
    /// Prior position as an offset from the site (m) and its σ.
    prior_en: [f64; 2],
    radius_m: f64,
    /// Horizontal trust radius around the site (m), beyond which first-order parallax is
    /// not trusted.
    trust_m: f64,
    top_agl_m: f64,
    normal: bool,
    blur: bool,
    /// A control point used as a residual (with [`AnnealOptions::use_control`]), and the
    /// camera (intrinsics) to project it with.
    control: Option<&'a ControlPoint>,
    /// Points with their own pixel covariance ([`polish_from`]; empty in the search).
    points: &'a [PolishPoint],
    camera: &'a Camera,
}

/// A control point for [`polish_from`]: the residual is `white` × (projection − `px`), so
/// `whiteᵀ·white` is the inverse pixel covariance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PolishPoint {
    pub point: ControlPoint,
    pub white: [[f64; 2]; 2],
}

impl PolishPoint {
    /// A point with the same σ (px) along both axes.
    pub fn isotropic(point: ControlPoint, sigma_px: f64) -> Self {
        let w = 1.0 / sigma_px;
        Self { point, white: [[w, 0.0], [0.0, w]] }
    }

    /// Whitened residual of a projection (a point behind the camera is a 100σ miss).
    pub fn residual(&self, projection: Option<[f64; 2]>) -> [f64; 2] {
        let Some(p) = projection else { return [100.0; 2] };
        let e = [p[0] - self.point.px[0], p[1] - self.point.px[1]];
        self.white.map(|w| w[0] * e[0] + w[1] * e[1])
    }
}

impl Level<'_> {
    fn ground(&self, en: [f64; 2]) -> f64 {
        let q = self.hp.frame.enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
        self.terrain
            .elevation(q.lon, q.lat)
            .unwrap_or(self.hp.z_top - self.top_agl_m)
    }

    fn z(&self, pose: &Pose) -> f64 {
        self.ground(pose.en) + agl_of(pose.l)
    }

    /// Mean 1/d (1/m) of the skyline under the observed points at `pose`.
    fn mean_inv_d(&self, pose: &Pose) -> f64 {
        let z = self.z(pose);
        let r = Orientation::new(pose.yaw, pose.pitch, pose.roll).enu_from_cam();
        let (n, s) = self
            .obs
            .bearings
            .iter()
            .filter_map(|b| {
                let (az, _) = crate::camera::az_el(&(r * b));
                self.hp.sky(az, z, pose.en).map(|(_, d)| 1.0 / d.max(1.0))
            })
            .fold((0usize, 0.0), |(n, s), v| (n + 1, s + v));
        if n == 0 {
            0.0
        } else {
            s / n as f64
        }
    }

    /// Anneals from `pose` through `sigmas` (degrees).
    fn run(&self, mut pose: Pose, sigmas: &[f64]) -> Pose {
        for &s in sigmas {
            pose = self.solve(pose, s);
        }
        pose
    }

    /// Mean capped blurred misfit (px) of `pose` at `sigma_deg`, for ranking starts.
    fn cost(&self, pose: &Pose, sigma_deg: f64) -> f64 {
        let z = self.z(pose);
        let sigma_px = if self.blur {
            sigma_deg.to_radians() * self.obs.f
        } else {
            0.0
        };
        let m = blurred_misfits(self.hp, self.obs, pose, z, sigma_px, self.normal);
        let m: Vec<[f64; 2]> = m.iter().map(|&v| [v, v]).collect();
        let sky = capped_mean(&m, false);
        match self.control_error(pose, z) {
            // As one more capped point, weighted like CONTROL_WEIGHT skyline points.
            Some(e) => {
                let w = CONTROL_WEIGHT;
                (sky * m.len() as f64 + w * e.min(SCORE_CAP_PX))
                    / (m.len() as f64 + w)
            }
            None => sky,
        }
    }

    /// Pixel offset (px) of the control point's projection from its observed pixel.
    fn control_error(&self, pose: &Pose, z: f64) -> Option<f64> {
        let c = self.control?;
        let q = self
            .hp
            .frame
            .enu_to_geodetic(&Vector3::new(pose.en[0], pose.en[1], 0.0));
        let cam = self.camera.with_pose(
            LonLatAlt::new(q.lon, q.lat, z),
            Orientation::new(pose.yaw, pose.pitch, pose.roll),
        );
        Some(cam.project(c.world).map_or(SCORE_CAP_PX * 10.0, |p| {
            (p[0] - c.px[0]).hypot(p[1] - c.px[1])
        }))
    }

    /// Control-point residuals (x, y), each over a σ that is the click noise or the blur
    /// scale, whichever is larger.
    fn control_residuals(&self, pose: &Pose, z: f64, sigma_px: f64) -> Option<[f64; 2]> {
        let c = self.control?;
        let q = self
            .hp
            .frame
            .enu_to_geodetic(&Vector3::new(pose.en[0], pose.en[1], 0.0));
        let cam = self.camera.with_pose(
            LonLatAlt::new(q.lon, q.lat, z),
            Orientation::new(pose.yaw, pose.pitch, pose.roll),
        );
        let s = sigma_px.max(CONTROL_SIGMA_PX);
        let k = CONTROL_WEIGHT.sqrt();
        Some(match cam.project(c.world) {
            Some(p) => [
                k * cauchy((p[0] - c.px[0]) / s, 3.0),
                k * cauchy((p[1] - c.px[1]) / s, 3.0),
            ],
            None => [k * cauchy(100.0, 3.0); 2],
        })
    }

    /// One LM at blur `sigma_deg`, reparameterised along the pitch/height and
    /// yaw/cross-track valleys.
    fn solve(&self, pose: Pose, sigma_deg: f64) -> Pose {
        let f = self.obs.f;
        let sigma_px = if self.blur {
            sigma_deg.to_radians() * f
        } else {
            0.0
        };
        let c = (sigma_deg.to_radians() * f).max(MIN_ROBUST_PX) / SKY_SIGMA_PX;
        let xs: Vec<f64> = self.obs.px.iter().map(|p| p[0]).collect();
        let blur = Blur::new(&xs, sigma_px);
        // The valley directions, frozen for this level.
        let w = self.mean_inv_d(&pose);
        let a0 = pose.yaw.to_radians();
        let cross = |en: [f64; 2]| en[0] * a0.cos() - en[1] * a0.sin();
        let z_ref = self.z(&pose);
        let x0 = DVector::from_vec(vec![
            pose.yaw + (cross(pose.en) * w).to_degrees(),
            pose.pitch,
            pose.roll,
            pose.en[0],
            pose.en[1],
            pose.l,
        ]);
        let to_pose = |x: &DVector<f64>| -> (Pose, f64) {
            let en = [x[3], x[4]];
            let l = x[5].clamp(-5.0, 9.5);
            let z = self.ground(en) + agl_of(l);
            (
                Pose {
                    yaw: x[0] - (cross(en) * w).to_degrees(),
                    pitch: x[1] - ((z - z_ref) * w).to_degrees(),
                    roll: x[2],
                    en,
                    l,
                },
                z,
            )
        };
        let miss = cauchy(SCORE_CAP_PX / SKY_SIGMA_PX, c);
        let residuals = |x: &DVector<f64>| -> DVector<f64> {
            let (p, z) = to_pose(x);
            let (e, rows) = misfits(self.hp, self.obs, &p, z, blur.is_some());
            let ev: Vec<f64> = e.iter().map(|e| e.unwrap_or(f64::NAN)).collect();
            let (eb, rb, scale) = match &blur {
                Some(b) => (blurred(b, &ev), blurred(b, &rows), Some(&b.scale)),
                None => (ev, rows, None),
            };
            let s = slopes(&xs, &rb);
            let mut r: Vec<f64> = eb
                .iter()
                .enumerate()
                .map(|(i, &e)| {
                    let k = scale.map_or(1.0, |s| s[i]);
                    if !e.is_finite() {
                        return k * miss;
                    }
                    let n = if self.normal {
                        e / (1.0 + s[i] * s[i]).sqrt()
                    } else {
                        e
                    };
                    k * cauchy(n / SKY_SIGMA_PX, c)
                })
                .collect();
            let (py, pp, pr) = self.prior;
            let (sy, sp, sr) = self.prior_sigma;
            let wrap = |a: f64| (a + 180.0).rem_euclid(360.0) - 180.0;
            let dn = (p.en[0] - self.prior_en[0]).hypot(p.en[1] - self.prior_en[1]);
            let out = (p.en[0].hypot(p.en[1]) - self.trust_m).max(0.0);
            let agl = agl_of(p.l);
            r.extend([
                wrap(p.yaw - py) / sy,
                (p.pitch - pp) / sp,
                (p.roll - pr) / sr,
                dn / self.radius_m,
                // The truth is within the search radius: a stiff wall beyond it.
                (dn - self.radius_m).max(0.0) / (0.02 * self.radius_m),
                out / (0.1 * self.trust_m),
                (p.l - 50f64.ln()) / 5.0,
                (agl - self.top_agl_m).max(0.0) / (0.05 * self.top_agl_m),
            ]);
            if let Some(c) = self.control_residuals(&p, z, sigma_px) {
                r.extend(c);
            }
            if !self.points.is_empty() {
                let q = self.hp.frame.enu_to_geodetic(&Vector3::new(p.en[0], p.en[1], 0.0));
                let cam = self.camera.with_pose(
                    LonLatAlt::new(q.lon, q.lat, z),
                    Orientation::new(p.yaw, p.pitch, p.roll),
                );
                for c in self.points {
                    let e = c.residual(cam.project(c.point.world));
                    r.extend(e.map(|v| cauchy(v, POLISH_POINT_ROBUST)));
                }
            }
            DVector::from_vec(r)
        };
        let out = lm::minimize(
            residuals,
            x0,
            &[1e-3, 1e-3, 1e-3, 0.05, 0.05, 1e-3],
            &LmOptions {
                max_iters: 20,
                rel_tol: 1e-5,
                forward: true,
                ..LmOptions::default()
            },
        );
        to_pose(&out.x).0
    }
}

// ---------------------------------------------------------------------------------------
// The search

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

/// A finished start: its pose, the panorama it was solved against and its score.
#[derive(Clone)]
struct Cand {
    pose: Pose,
    /// Absolute position and height above ground.
    pos: LonLatAlt,
    agl: f64,
    /// Mean capped misfit at σ = 0 (normal or vertical, as the search's residual), and the
    /// vertical one.
    score: f64,
    vertical: f64,
    /// Per-point misfits (vertical, normal) at σ = 0.
    misfits: Vec<[f64; 2]>,
    /// Control-point reprojection error (px), with [`AnnealOptions::use_control`].
    control_px: Option<f64>,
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
    h.extend(geometric(agl, top, (n + 1 - below).max(2)).into_iter().skip(1));
    h.dedup_by(|a, b| (*a - *b).abs() < 0.01);
    h
}

/// A mean capped skyline misfit over `n` points with the control-point error `e` (px)
/// added as [`CONTROL_WEIGHT`] more capped points.
fn with_control(score: f64, n: usize, e: Option<f64>) -> f64 {
    match e {
        Some(e) => {
            (score * n as f64 + CONTROL_WEIGHT * e.min(SCORE_CAP_PX)) / (n as f64 + CONTROL_WEIGHT)
        }
        None => score,
    }
}

/// Settled-height band of a candidate (for [`AnnealOptions::band_keep`]).
fn band(agl: f64) -> usize {
    if agl < 30.0 {
        0
    } else if agl < 300.0 {
        1
    } else {
        2
    }
}

/// Continues the full-resolution polish of [`search_anneal`] from `start` (with the fast
/// renderer, as combo), with `points` as extra residuals: up to `rounds` times, render where
/// the camera is and anneal the finer levels. Every round is kept (no score gate), so with
/// no points this is "more solve rounds". The prior terms are the search's.
pub fn polish_from(
    input: &AltitudeInput<'_>,
    opts: &AnnealOptions,
    start: &Camera,
    points: &[PolishPoint],
    rounds: usize,
) -> Option<Camera> {
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let sigmas: Vec<f64> =
        opts.sigmas_deg.iter().copied().filter(|&s| s <= POLISH_FROM_SIGMA_DEG).collect();
    let (o, s) = (input.prior.orientation, input.sigma);
    let mut cam = start.clone();
    for _ in 0..rounds {
        let q = cam.position;
        let ground = input.terrain.elevation(q.lon, q.lat)?;
        let agl = (q.alt - ground).max(MIN_AGL_M + 0.01);
        let top = (1.5 * agl).max(agl + 150.0);
        let search = input.solve.yaw_search_deg + 3.0;
        let h = HorizonOptions {
            sector: (search < 180.0)
                .then(|| horizon::camera_sector(&cam, search.to_radians()))
                .flatten(),
            ..*input.horizon
        };
        let hp = HeightPanorama::render_fast(
            input.terrain,
            q.lon,
            q.lat,
            ground,
            &polish_stack(agl, top, opts.polish_stack),
            input.prior.refraction_k,
            &h,
        );
        if hp.is_empty() {
            return None;
        }
        let prior_pos = input.prior.position;
        let pe = hp.frame.geodetic_to_enu(LonLatAlt::new(prior_pos.lon, prior_pos.lat, 0.0));
        let lv = Level {
            hp: &hp,
            obs: &obs,
            terrain: input.terrain,
            prior: (o.yaw, o.pitch, o.roll),
            prior_sigma: (
                s.yaw_deg.max(input.solve.yaw_search_deg.min(180.0)),
                s.pitch_deg,
                s.roll_deg,
            ),
            prior_en: [pe.x, pe.y],
            radius_m: opts.radius_m,
            trust_m: 500.0,
            top_agl_m: top,
            normal: opts.normal,
            blur: opts.blur,
            control: None,
            points,
            camera: input.prior,
        };
        let pose = lv.run(
            Pose {
                yaw: cam.orientation.yaw,
                pitch: cam.orientation.pitch,
                roll: cam.orientation.roll,
                en: [0.0, 0.0],
                l: l_of(agl),
            },
            &sigmas,
        );
        let p = hp.frame.enu_to_geodetic(&Vector3::new(pose.en[0], pose.en[1], 0.0));
        cam = input.prior.with_pose(
            LonLatAlt::new(p.lon, p.lat, lv.z(&pose)),
            Orientation::new(pose.yaw, pose.pitch, pose.roll),
        );
        let d = lv.mean_inv_d(&pose);
        let settle = if d > 0.0 { (0.005 / d).clamp(5.0, 100.0) } else { 5.0 };
        if pose.en[0].hypot(pose.en[1]) < settle {
            break;
        }
    }
    Some(cam)
}

/// Searches position, height and orientation (see the module docs).
pub fn search_anneal(
    input: &AltitudeInput<'_>,
    opts: &AnnealOptions,
) -> Result<AnnealResult, MonoplotError> {
    let p = input.prior.position;
    input
        .terrain
        .elevation(p.lon, p.lat)
        .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let prior_frame = EnuFrame::new(LonLatAlt::new(p.lon, p.lat, 0.0));
    let obs = Observed::new(input.prior, input.skyline, input.solve.skyline_max_points);
    let mut renders = 0usize;
    let mut trials = Vec::new();
    let o = input.prior.orientation;
    let sigma = input.sigma;
    let yaw_half = input.solve.yaw_search_deg.min(180.0);
    let prior_sigma = (
        sigma.yaw_deg.max(yaw_half),
        sigma.pitch_deg,
        sigma.roll_deg,
    );
    let spacing = if opts.sites > 1 {
        opts.radius_m * (std::f64::consts::PI / (opts.sites - 1) as f64).sqrt()
    } else {
        opts.radius_m
    };

    // Time spent rendering (s), for the render/solve split.
    let render_s = std::cell::Cell::new(0.0);
    let t_start = std::time::Instant::now();
    // Renders a height panorama at (lon, lat) from `top_agl` above the ground there: one
    // full render from the top, or with `stack` (heights above the ground, the top last)
    // one march of the skyline-only renderer at those heights.
    let render = |q: LonLatAlt, top_agl: f64, stack: Option<Vec<f64>>, coarse: f64, yaw: f64, pitch: f64| {
        let ground = input.terrain.elevation(q.lon, q.lat)?;
        let origin = LonLatAlt::new(q.lon, q.lat, ground + top_agl);
        let cam = input.prior.with_pose(origin, Orientation::new(yaw, pitch, o.roll));
        let search = input.solve.yaw_search_deg + 3.0;
        let sector = (search < 180.0)
            .then(|| horizon::camera_sector(&cam, search.to_radians()))
            .flatten();
        let base = HorizonOptions {
            bins: (input.horizon.bins as f64 / coarse).ceil() as usize,
            rel_step: input.horizon.rel_step * coarse,
            sector,
            ..*input.horizon
        };
        let t = std::time::Instant::now();
        let hp = if let Some(agls) = stack {
            HeightPanorama::render_fast(
                input.terrain,
                q.lon,
                q.lat,
                ground,
                &agls,
                input.prior.refraction_k,
                &base,
            )
        } else {
            let h = base.reach_for_height(top_agl);
            HeightPanorama::render(input.terrain, origin, input.prior.refraction_k, &h)
        };
        render_s.set(render_s.get() + t.elapsed().as_secs_f64());
        Some(hp)
    };
    // A level against panorama `hp` (a macro: a closure cannot return a borrow of its
    // argument with the argument's lifetime).
    macro_rules! make_level {
        ($hp:expr, $trust:expr, $top:expr) => {{
            let hp: &HeightPanorama = $hp;
            let pe = hp.frame.geodetic_to_enu(LonLatAlt::new(p.lon, p.lat, 0.0));
            Level {
                hp,
                obs: &obs,
                terrain: input.terrain,
                prior: (o.yaw, o.pitch, o.roll),
                prior_sigma,
                prior_en: [pe.x, pe.y],
                radius_m: opts.radius_m,
                trust_m: $trust,
                top_agl_m: $top,
                normal: opts.normal,
                blur: opts.blur,
                control: if opts.use_control { input.control.first() } else { None },
                points: &[],
                camera: input.prior,
            }
        }};
    }
    let finish = |lv: &Level<'_>, pose: Pose| -> Cand {
        let ground = lv.ground(pose.en);
        let agl = agl_of(pose.l);
        let m = point_misfits(lv.hp, &obs, &pose, ground + agl);
        let control_px = lv.control_error(&pose, ground + agl);
        let pos = lv
            .hp
            .frame
            .enu_to_geodetic(&Vector3::new(pose.en[0], pose.en[1], 0.0));
        Cand {
            pose,
            pos: LonLatAlt::new(pos.lon, pos.lat, ground + agl),
            agl,
            score: with_control(capped_mean(&m, opts.normal), m.len(), control_px),
            vertical: capped_mean(&m, false),
            misfits: m,
            control_px,
        }
    };

    // 1. Sites: one render each; every yaw × height start at the coarsest level, the best
    //    few annealed to σ = 0.
    let sig = &opts.sigmas_deg;
    let yaws: Vec<f64> = (0..opts.yaw_starts.max(1))
        .map(|k| {
            if opts.yaw_starts <= 1 {
                0.0
            } else {
                -yaw_half + 2.0 * yaw_half * (k as f64 + 0.5) / opts.yaw_starts as f64
            }
        })
        .collect();
    let mut cands: Vec<Cand> = Vec::new();
    for (si, en) in sites(opts.sites, opts.radius_m).into_iter().enumerate() {
        let q = prior_frame.enu_to_geodetic(&Vector3::new(en[0], en[1], 0.0));
        let Some(hp) = render(
            q,
            opts.top_agl_m,
            opts.fast_sites
                .then(|| geometric(1.6, opts.top_agl_m, opts.stack_heights)),
            SITE_COARSE,
            o.yaw,
            o.pitch,
        ) else {
            continue;
        };
        renders += 1;
        if hp.is_empty() {
            continue;
        }
        let lv = make_level!(&hp, spacing, opts.top_agl_m);
        let mut starts: Vec<(Pose, f64, f64, f64)> = Vec::new();
        for &dy in &yaws {
            for &h in &opts.heights_agl {
                let start = Pose {
                    yaw: o.yaw + dy,
                    pitch: o.pitch,
                    roll: o.roll,
                    en: [0.0, 0.0],
                    l: l_of(h),
                };
                let pose = lv.run(start, &sig[..1]);
                starts.push((pose, lv.cost(&pose, sig[0]), o.yaw + dy, h));
            }
        }
        starts.sort_by(|a, b| a.1.total_cmp(&b.1));
        let mut kept: Vec<(Pose, f64, f64, f64)> = Vec::new();
        let dup = |kept: &[(Pose, f64, f64, f64)], s: &(Pose, f64, f64, f64)| {
            kept.iter().any(|k| {
                horizon::angle_between(k.0.yaw.to_radians(), s.0.yaw.to_radians())
                    < 0.5f64.to_radians()
                    && (k.0.l - s.0.l).abs() < 0.1
                    && (k.0.en[0] - s.0.en[0]).hypot(k.0.en[1] - s.0.en[1]) < 30.0
            })
        };
        for s in &starts {
            if kept.len() == KEEP_PER_SITE {
                break;
            }
            if !dup(&kept, s) {
                kept.push(*s);
            }
        }
        if opts.band_keep {
            // The best of each settled-height band, if not kept already (`starts` is sorted).
            for b in 0..3 {
                if kept.iter().any(|k| band(agl_of(k.0.l)) == b) {
                    continue;
                }
                if let Some(s) = starts.iter().find(|s| band(agl_of(s.0.l)) == b) {
                    if !dup(&kept, s) {
                        kept.push(*s);
                    }
                }
            }
        }
        for (pose, _, y0, h0) in kept {
            let pose = lv.run(pose, &sig[1..]);
            let c = finish(&lv, pose);
            let e = prior_frame.geodetic_to_enu(c.pos);
            trials.push(AnnealTrial {
                site: si,
                start_yaw_deg: y0,
                start_agl_m: h0,
                en_m: [e.x, e.y],
                agl_m: c.agl,
                yaw_deg: pose.yaw,
                score_px: c.score,
            });
            cands.push(c);
        }
    }
    if cands.is_empty() {
        return Err(MonoplotError::NoTerrain(p.lon, p.lat));
    }

    let site_s = t_start.elapsed().as_secs_f64();
    // 2. Polish the best few distinct candidates: re-render where each settled (just above
    //    its height) and anneal the finer levels again until it stays put.
    cands.sort_by(|a, b| a.score.total_cmp(&b.score));
    let en_of = |c: &Cand| {
        let v = prior_frame.geodetic_to_enu(c.pos);
        [v.x, v.y]
    };
    let mut picked: Vec<Cand> = Vec::new();
    let mut rest: Vec<Cand> = Vec::new();
    for c in cands {
        if picked.len() == opts.polish_candidates {
            rest.push(c);
            continue;
        }
        let (a, ya) = (en_of(&c), c.pose.yaw);
        if picked.iter().all(|k| {
            let b = en_of(k);
            (a[0] - b[0]).hypot(a[1] - b[1]) > 0.25 * spacing
                || horizon::angle_between(ya.to_radians(), k.pose.yaw.to_radians())
                    > 1f64.to_radians()
                || !crate::altitude::settled(c.agl, k.agl)
        }) {
            picked.push(c);
        }
    }
    if opts.band_keep {
        // Also polish the best candidate of each settled-height band that has none yet.
        for b in 0..3 {
            if picked.iter().any(|k| band(k.agl) == b) {
                continue;
            }
            if let Some(c) = rest.iter().find(|c| band(c.agl) == b) {
                picked.push(c.clone());
            }
        }
    }
    let fine: Vec<f64> = sig
        .iter()
        .copied()
        .filter(|&s| s <= POLISH_FROM_SIGMA_DEG)
        .collect();
    let polish = |c: Cand, coarse: f64, renders: &mut usize| -> Cand {
        let mut c = c;
        for round in 0..POLISH_ROUNDS {
            let top = (1.5 * c.agl).max(c.agl + 150.0);
            let Some(hp) = render(
                c.pos,
                top,
                opts.fast.then(|| polish_stack(c.agl, top, opts.polish_stack)),
                coarse,
                c.pose.yaw,
                c.pose.pitch,
            ) else {
                break;
            };
            *renders += 1;
            let lv = make_level!(&hp, spacing.min(500.0), top);
            let start = Pose {
                en: [0.0, 0.0],
                l: l_of(c.agl),
                ..c.pose
            };
            let pose = lv.run(start, &fine);
            let next = finish(&lv, pose);
            let moved = pose.en[0].hypot(pose.en[1]);
            // The first render at a new resolution always replaces the old score.
            if round > 0 && next.score > c.score {
                break;
            }
            c = next;
            let d = lv.mean_inv_d(&pose);
            let settle = if d > 0.0 { (0.005 / d).clamp(5.0, 100.0) } else { 5.0 };
            if moved < settle {
                break;
            }
        }
        c
    };
    let mut best: Option<Cand> = None;
    let mut polished: Vec<Cand> = Vec::new();
    for c in picked {
        if best
            .as_ref()
            .is_some_and(|b| c.score > 3.0 * b.score + 1.5)
        {
            continue;
        }
        let c = polish(
            c,
            if opts.polish_direct { 1.0 } else { POLISH_COARSE },
            &mut renders,
        );
        if best.as_ref().is_none_or(|b| c.score < b.score) {
            best = Some(c.clone());
        }
        polished.push(c);
    }
    let best = best.expect("at least one candidate");
    let mut finals: Vec<Cand> = if opts.polish_all_full {
        // Every candidate near the best goes to full resolution, so their scores compare.
        polished
            .into_iter()
            .filter(|c| c.score <= FULL_POLISH_RATIO * best.score + FULL_POLISH_MARGIN_PX)
            .map(|c| if opts.polish_direct { c } else { polish(c, 1.0, &mut renders) })
            .collect()
    } else {
        vec![polish(best, 1.0, &mut renders)]
    };
    if opts.fast {
        // The polish envelopes are exact only at their stack's heights: score each finalist
        // against an exact skyline-only render at its pose (identical to a full render's).
        for c in &mut finals {
            let cam = input.prior.with_pose(
                c.pos,
                Orientation::new(c.pose.yaw, c.pose.pitch, c.pose.roll),
            );
            let search = input.solve.yaw_search_deg.min(10.0) + 3.0;
            let h = HorizonOptions {
                sector: horizon::camera_sector(&cam, search.to_radians()),
                ..input.horizon.reach_for_height(c.agl)
            };
            let t = std::time::Instant::now();
            let pano = crate::skyline_fast::render_skyline(
                input.terrain,
                c.pos,
                input.prior.refraction_k,
                &h,
            );
            render_s.set(render_s.get() + t.elapsed().as_secs_f64());
            renders += 1;
            let hp = HeightPanorama::from_skylines(std::slice::from_ref(&pano));
            let pose = Pose {
                en: [0.0, 0.0],
                ..c.pose
            };
            let m = point_misfits(&hp, &obs, &pose, c.pos.alt);
            c.score = with_control(capped_mean(&m, opts.normal), m.len(), c.control_px);
            c.vertical = capped_mean(&m, false);
            c.misfits = m;
        }
    }
    finals.sort_by(|a, b| a.score.total_cmp(&b.score));
    let camera_of = |c: &Cand| {
        let po = c.pose;
        input.prior.with_pose(
            c.pos,
            Orientation::new(po.yaw.rem_euclid(360.0), po.pitch, po.roll),
        )
    };
    let finalists: Vec<Finalist> = finals
        .iter()
        .map(|c| Finalist {
            camera: camera_of(c),
            agl_m: c.agl,
            score_px: c.vertical,
            normal_score_px: if opts.normal { c.score } else { f64::NAN },
            misfits: c.misfits.clone(),
            control_px: c.control_px,
        })
        .collect();
    let best = &finals[0];

    // The scores are against the winner's last (full-resolution) render.
    let camera = camera_of(best);
    let moved = prior_frame.geodetic_to_enu(best.pos);
    Ok(AnnealResult {
        camera,
        agl_m: best.agl,
        score_px: best.vertical,
        normal_score_px: if opts.normal { best.score } else { f64::NAN },
        moved_m: moved.x.hypot(moved.y),
        renders,
        render_s: render_s.get(),
        site_s,
        total_s: t_start.elapsed().as_secs_f64(),
        trials,
        finalists,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hull_matches_brute_force() {
        let mut s = 12345u64;
        let mut rnd = || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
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
        assert!((1.0 / b.scale[25].powi(2) - 8.86).abs() < 0.2, "{}", b.scale[25]);
    }

    #[test]
    fn polish_point_residual_is_whitened() {
        let point = ControlPoint { px: [100.0, 50.0], world: LonLatAlt::new(8.0, 46.0, 1000.0) };
        let p = PolishPoint::isotropic(point, 2.0);
        assert_eq!(p.residual(Some([104.0, 49.0])), [2.0, -0.5]);
        // A correlated covariance: rᵀr is the Mahalanobis distance.
        let white = [[0.5, 0.0], [-0.3, 2.0]];
        let r = PolishPoint { point, white }.residual(Some([102.0, 51.0]));
        assert!((r[0] - 1.0).abs() < 1e-12 && (r[1] - 1.4).abs() < 1e-12, "{r:?}");
        assert!(p.residual(None)[0] > 10.0);
    }
}
