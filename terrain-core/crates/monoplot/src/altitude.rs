//! Camera height search. A photo from a small plane (or a tower, or a summit the DEM
//! smooths away) can be any height above the ground, so nothing about the height is
//! assumed: a ladder of heights from standing height to 8 km is tried, the pose is solved
//! at each with the height free, and the best fits are re-rendered at their solved
//! heights until the height settles.

use crate::camera::{az_el, Camera};
use crate::horizon::{self, HorizonOptions, Panorama};
use crate::solve::{
    self, ControlPoint, PoseSigma, PositionMode, SolveInput, SolveOptions, SolvedCamera,
};
use crate::MonoplotError;
use geo_util::{EnuFrame, LonLatAlt};
use terrain::Terrain;

/// Heights above the ground (m) tried by [`search_altitude`]: roughly geometric from
/// standing height to 8 km.
pub const HEIGHT_LADDER_M: [f64; 17] = [
    1.6, 5.0, 10.0, 20.0, 40.0, 75.0, 125.0, 200.0, 300.0, 450.0, 650.0, 900.0, 1250.0, 1750.0,
    2500.0, 4000.0, 8000.0,
];

/// Best ladder fits that are polished by re-rendering at their solved height.
const POLISH_CANDIDATES: usize = 3;
/// Re-renders per polished candidate.
const POLISH_ROUNDS: usize = 3;
/// A solved height this close to the panorama's height (relative, or absolute in m, whichever
/// is larger) needs no re-render.
const SETTLED_REL: f64 = 0.03;
const SETTLED_ABS_M: f64 = 2.0;
/// A candidate whose ladder score is worse than this many times the best polished score
/// (plus [`SKIP_MARGIN_PX`]) is not polished: polishing refines a fit, it rarely rescues one.
pub(crate) const SKIP_RATIO: f64 = 3.0;
pub(crate) const SKIP_MARGIN_PX: f64 = 1.5;
/// Per-point misfit cap (px) of the candidate score, so a few wrong skyline columns
/// cannot outweigh a good fit elsewhere.
const SCORE_CAP_PX: f64 = 20.0;
/// Lowest height (m) a solve may settle at: the eye height of someone on the ground.
pub(crate) const MIN_AGL_M: f64 = 1.0;
/// The ladder pass renders its panoramas this many times coarser in azimuth and in
/// march step than the caller asked for: it only has to rank the heights, and the
/// renders are most of the search time. Only the winner is re-rendered at full resolution.
pub(crate) const COARSE_FACTOR: f64 = 3.0;
/// Vertical prior σ (m) of a solve whose height above the ground is held.
const HELD_VERTICAL_SIGMA_M: f64 = 0.5;
/// Scales of the photo-GPS soft prior ([`GpsPrior`]): the horizontal and vertical distances
/// (m) from the fix at which a term's penalty is [`GPS_PRIOR_WEIGHT_PX`] · ln 2. Phone GPS on
/// aerial stills put the camera within about 170 m horizontally and 90 m vertically of the
/// pose solved from photo pairs (Kodiak 2019 stills).
pub const GPS_HORIZONTAL_SIGMA_M: f64 = 200.0;
pub const GPS_VERTICAL_SIGMA_M: f64 = 100.0;
/// Weight (px) of each GPS prior term. The penalty grows only logarithmically, so a skyline
/// that fits clearly better far from the fix still wins; it decides between near-equal fits
/// near the fix and hundreds of metres away (e.g. a plane's photo matched from the ground).
pub const GPS_PRIOR_WEIGHT_PX: f64 = 2.0;

/// Where the photo's GPS put the camera: a soft prior on the ranking of candidates, not on
/// the solve. Each candidate's score gets [`GPS_PRIOR_WEIGHT_PX`] · ln(1 + (d/σ)²) for its
/// horizontal and for its vertical distance d from the fix.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsPrior {
    pub position: LonLatAlt,
    pub horizontal_sigma_m: f64,
    pub vertical_sigma_m: f64,
}

impl GpsPrior {
    /// A prior at `position` with the default scales.
    pub fn new(position: LonLatAlt) -> Self {
        Self {
            position,
            horizontal_sigma_m: GPS_HORIZONTAL_SIGMA_M,
            vertical_sigma_m: GPS_VERTICAL_SIGMA_M,
        }
    }

    /// Ranking penalty (px) of a camera at `q`.
    pub fn penalty_px(&self, q: LonLatAlt) -> f64 {
        let d = EnuFrame::new(self.position).geodetic_to_enu(q);
        let term = |dist: f64, sigma: f64| (dist / sigma).powi(2).ln_1p();
        GPS_PRIOR_WEIGHT_PX
            * (term(d.x.hypot(d.y), self.horizontal_sigma_m)
                + term(q.alt - self.position.alt, self.vertical_sigma_m))
    }
}

#[derive(Debug, Clone)]
pub struct AltitudeOptions {
    /// Heights above the ground to start from (m).
    pub heights_agl: Vec<f64>,
    /// Extra absolute altitudes to start from (m), e.g. the photo's GPS altitude.
    pub extra_alts: Vec<f64>,
    /// The photo's GPS fix, a soft prior on the ranking.
    pub gps: Option<GpsPrior>,
}

impl Default for AltitudeOptions {
    fn default() -> Self {
        Self {
            heights_agl: HEIGHT_LADDER_M.to_vec(),
            extra_alts: Vec::new(),
            gps: None,
        }
    }
}

/// One solve: the height it started from, where it settled and how well it fits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AltitudeTrial {
    pub start_agl_m: f64,
    pub agl_m: f64,
    /// Ranking score (px): mean capped misfit over skyline points and control points, plus
    /// the GPS prior's penalty when there is one.
    pub score_px: f64,
}

#[derive(Debug, Clone)]
pub struct AltitudeResult {
    pub solved: SolvedCamera,
    /// Height of the solved camera above the ground below the prior (m).
    pub agl_m: f64,
    pub ground_m: f64,
    /// Mean capped misfit (px), without the GPS prior's penalty.
    pub score_px: f64,
    /// Every solve, in the order run.
    pub trials: Vec<AltitudeTrial>,
}

/// What the search needs besides the height: the prior (position, orientation and
/// intrinsics; its altitude is ignored), its uncertainty and the observations.
pub struct AltitudeInput<'a> {
    pub terrain: &'a Terrain,
    pub prior: &'a Camera,
    pub sigma: PoseSigma,
    pub control: &'a [ControlPoint],
    /// Photo skyline points `[x, y]` in pixels.
    pub skyline: &'a [[f64; 2]],
    pub horizon: &'a HorizonOptions,
    pub solve: &'a SolveOptions,
    /// The photo's GPS fix, a soft prior on the ranking of candidates.
    pub gps: Option<GpsPrior>,
}

/// A solve at one panorama position.
#[derive(Clone)]
pub(crate) struct Fit {
    /// Ranking score (px): `misfit` plus the GPS prior's penalty.
    pub score: f64,
    /// Mean capped misfit (px), see [`score`].
    pub misfit: f64,
    /// Where the panorama the solve used was rendered, and its height above the ground.
    pub rendered: LonLatAlt,
    pub rendered_agl: f64,
    /// Where the solve settled: height above the ground, and that ground.
    pub agl: f64,
    pub ground: f64,
    pub solved: SolvedCamera,
}

/// Searches the camera height above the ground below `input.prior` (see the module docs).
pub fn search_altitude(
    input: &AltitudeInput<'_>,
    opts: &AltitudeOptions,
) -> Result<AltitudeResult, MonoplotError> {
    let (lon, lat) = (input.prior.position.lon, input.prior.position.lat);
    let ground = input
        .terrain
        .elevation(lon, lat)
        .ok_or(MonoplotError::NoTerrain(lon, lat))?;
    let mut ladder: Vec<f64> = opts
        .heights_agl
        .iter()
        .copied()
        .chain(opts.extra_alts.iter().map(|a| a - ground))
        .filter(|h| h.is_finite())
        .map(|h| h.max(MIN_AGL_M))
        .collect();
    ladder.sort_by(f64::total_cmp);
    ladder.dedup_by(|a, b| (*a - *b).abs() < 0.5);
    if ladder.is_empty() {
        ladder.push(HEIGHT_LADDER_M[0]);
    }
    // The rungs share one point, so one march renders all their skylines.
    let p = input.prior.position;
    let rungs: Vec<Site> = ladder
        .iter()
        .map(|&agl| Site {
            lon: p.lon,
            lat: p.lat,
            ground,
            agl,
            horizontal_m: None,
            hold_agl: false,
        })
        .collect();
    let mut fits = fit_heights(input, &rungs, COARSE_FACTOR);
    let mut trials: Vec<AltitudeTrial> = ladder
        .iter()
        .zip(&fits)
        .map(|(&h, fit)| AltitudeTrial {
            start_agl_m: h,
            agl_m: fit.agl,
            score_px: fit.score,
        })
        .collect();
    let mut run = |start_agl: f64, from: Option<&SolvedCamera>, coarse: bool| {
        let fit = fit_at(input, ground, start_agl, from, coarse);
        trials.push(AltitudeTrial {
            start_agl_m: start_agl,
            agl_m: fit.agl,
            score_px: fit.score,
        });
        fit
    };
    fits.sort_by(|a, b| a.score.total_cmp(&b.score));
    // Rungs that settled at the same height are one candidate.
    let mut candidates: Vec<Fit> = Vec::new();
    for fit in fits {
        if candidates.len() == POLISH_CANDIDATES {
            break;
        }
        if candidates.iter().all(|c| !settled(c.agl, fit.agl)) {
            candidates.push(fit);
        }
    }

    // The skyline is rendered from the rung's height, so a solve that moved far from it
    // is only first-order right: re-render where it settled and solve again from there.
    // Candidates are polished at the ladder's resolution, so their scores compare; only
    // the winner is re-rendered at full resolution.
    let mut best: Option<Fit> = None;
    for fit in candidates {
        if best
            .as_ref()
            .is_some_and(|b| fit.score > SKIP_RATIO * b.score + SKIP_MARGIN_PX)
        {
            break;
        }
        let fit = polish(fit, true, &mut run);
        if best.as_ref().is_none_or(|b| fit.score < b.score) {
            best = Some(fit);
        }
    }
    let best = best.expect("the ladder is never empty");
    let first = run(best.agl, Some(&best.solved), false);
    let best = polish(first, false, &mut run);
    Ok(AltitudeResult {
        agl_m: best.agl,
        ground_m: ground,
        score_px: best.misfit,
        solved: best.solved,
        trials,
    })
}

/// Solves with the panorama rendered `agl` metres above the ground, height free (and the
/// horizontal position held by its prior), from `from` or with the global initialisation.
fn fit_at(
    input: &AltitudeInput<'_>,
    ground: f64,
    agl: f64,
    from: Option<&SolvedCamera>,
    coarse: bool,
) -> Fit {
    let p = input.prior.position;
    let site = Site {
        lon: p.lon,
        lat: p.lat,
        ground,
        agl,
        horizontal_m: None,
        hold_agl: false,
    };
    fit_site(input, &site, from, if coarse { COARSE_FACTOR } else { 1.0 })
}

/// Where a fit renders its panorama, and how far its pose may move from there.
pub(crate) struct Site {
    pub lon: f64,
    pub lat: f64,
    /// Ground height below (`lon`, `lat`) (m).
    pub ground: f64,
    /// Panorama height above that ground (m).
    pub agl: f64,
    /// Horizontal prior σ (m) around the site when the position is searched (heights then
    /// follow the ground below the solved position); `None` keeps the input's and the site's ground.
    pub horizontal_m: Option<f64>,
    /// Keep the camera `agl` above the ground wherever it settles instead of solving the
    /// height.
    pub hold_agl: bool,
}

/// Solves with the panorama rendered at `site` (`coarse` times coarser in azimuth and
/// march step than `input.horizon`), position free, from `from` or with the global
/// initialisation.
pub(crate) fn fit_site(
    input: &AltitudeInput<'_>,
    site: &Site,
    from: Option<&SolvedCamera>,
    coarse: f64,
) -> Fit {
    let (cam, h_opts) = site_view(input, site, from, coarse);
    // The solve and the score read only the skyline, so the skyline-only renderer serves
    // (the same skyline as Panorama::render, much faster).
    let pano = (!input.skyline.is_empty()).then(|| {
        crate::skyline_fast::render_skyline(input.terrain, cam.position, cam.refraction_k, &h_opts)
    });
    solve_site(input, site, from, cam, pano)
}

/// [`fit_site`] from the global initialisation at several heights above one point:
/// `sites` share lon, lat and ground, and one march renders all their skylines
/// (each the panorama [`fit_site`] would render).
pub(crate) fn fit_heights(input: &AltitudeInput<'_>, sites: &[Site], coarse: f64) -> Vec<Fit> {
    let views: Vec<(Camera, HorizonOptions)> =
        sites.iter().map(|s| site_view(input, s, None, coarse)).collect();
    let Some((cam0, opts0)) = views.first().cloned() else {
        return Vec::new();
    };
    let panos: Vec<Option<Panorama>> = if input.skyline.is_empty() {
        sites.iter().map(|_| None).collect()
    } else {
        let alts: Vec<(f64, f64)> = views.iter().map(|(c, o)| (c.position.alt, o.max_dist)).collect();
        let p = cam0.position;
        let (panos, _) = crate::skyline_fast::render_skylines(
            input.terrain,
            p.lon,
            p.lat,
            &alts,
            cam0.refraction_k,
            &opts0,
        );
        panos.into_iter().map(Some).collect()
    };
    sites
        .iter()
        .zip(views)
        .zip(panos)
        .map(|((site, (cam, opts)), pano)| {
            // Only the reach may differ between heights (render_skylines' contract).
            debug_assert!(
                opts.bins == opts0.bins && opts.rel_step == opts0.rel_step && opts.sector == opts0.sector
            );
            solve_site(input, site, None, cam, pano)
        })
        .collect()
}

/// The camera a fit renders its panorama from, and the render options.
fn site_view(
    input: &AltitudeInput<'_>,
    site: &Site,
    from: Option<&SolvedCamera>,
    coarse: f64,
) -> (Camera, HorizonOptions) {
    let cam = input.prior.with_pose(
        LonLatAlt::new(site.lon, site.lat, site.ground + site.agl),
        from.map_or(input.prior.orientation, |f| f.camera.orientation),
    );
    let search = input.solve.yaw_search_deg + 3.0;
    let sector = (search < 180.0)
        .then(|| horizon::camera_sector(&cam, search.to_radians()))
        .flatten();
    let full = input.horizon.reach_for_height(site.agl);
    let h_opts = HorizonOptions {
        bins: (full.bins as f64 / coarse).ceil() as usize,
        rel_step: full.rel_step * coarse,
        sector,
        ..full
    };
    (cam, h_opts)
}

/// Solves from `cam` with its panorama `pano` (see [`fit_site`]).
fn solve_site(
    input: &AltitudeInput<'_>,
    site: &Site,
    from: Option<&SolvedCamera>,
    cam: Camera,
    pano: Option<Panorama>,
) -> Fit {
    // A searched height has a weak prior, a third of the height; a held one a tight one.
    let sigma = PoseSigma {
        horizontal_m: site.horizontal_m.unwrap_or(input.sigma.horizontal_m),
        vertical_m: if site.hold_agl {
            HELD_VERTICAL_SIGMA_M
        } else {
            input.sigma.vertical_m.max(0.3 * site.agl)
        },
        ..input.sigma
    };
    let solve_opts = SolveOptions {
        position: PositionMode::Free,
        ..*input.solve
    };
    let solve_input = SolveInput {
        prior: &cam,
        sigma,
        control: input.control,
        skyline: input.skyline,
        panorama: pano.as_ref(),
    };
    let mut solved = solve::solve(&solve_input, from.map(|f| &f.camera), &solve_opts);
    // Heights are relative to the ground below where the solve settled. Underground (or
    // below eye height) is not a camera position.
    let q = solved.camera.position;
    let ground = match site.horizontal_m {
        Some(_) => input.terrain.elevation(q.lon, q.lat).unwrap_or(site.ground),
        None => site.ground,
    };
    let alt = if site.hold_agl {
        ground + site.agl
    } else {
        q.alt.max(ground + MIN_AGL_M)
    };
    if alt != q.alt {
        solved.camera = solved
            .camera
            .with_pose(LonLatAlt::new(q.lon, q.lat, alt), solved.camera.orientation);
    }
    let misfit = score(&solved, input.skyline, pano.as_ref(), input.solve);
    let prior = input.gps.map_or(0.0, |g| g.penalty_px(solved.camera.position));
    Fit {
        score: misfit + prior,
        misfit,
        rendered: cam.position,
        rendered_agl: site.agl,
        agl: alt - ground,
        ground,
        solved,
    }
}

/// Whether heights `a` and `b` (m) are within [`SETTLED_REL`] or [`SETTLED_ABS_M`] of
/// each other.
pub(crate) fn settled(a: f64, b: f64) -> bool {
    (a - b).abs() <= (SETTLED_REL * a.max(b)).max(SETTLED_ABS_M)
}

/// Mean misfit (px) over skyline points (against the panorama, no skyline = cap) and
/// control points, each capped at [`SCORE_CAP_PX`], so solves against different
/// panoramas compare fairly.
pub(crate) fn score(
    solved: &SolvedCamera,
    skyline: &[[f64; 2]],
    pano: Option<&Panorama>,
    opts: &SolveOptions,
) -> f64 {
    let cam = &solved.camera;
    let n_sky = skyline.len().min(opts.skyline_max_points);
    let sky = pano.into_iter().flat_map(|p| {
        let offset = EnuFrame::new(p.origin()).geodetic_to_enu(cam.position);
        (0..n_sky).map(move |i| {
            let px = skyline[i * skyline.len() / n_sky];
            let (az, el) = az_el(&cam.pixel_to_enu_dir(px));
            p.skyline_el_from(&offset, az)
                .map_or(SCORE_CAP_PX, |s| ((el - s) * cam.intrinsics.fy).abs())
        })
    });
    let ctl = solved.quality.residuals_px.iter().copied();
    let (n, sum) = sky
        .chain(ctl)
        .fold((0usize, 0.0), |(n, s), r| (n + 1, s + r.min(SCORE_CAP_PX)));
    if n == 0 {
        f64::INFINITY
    } else {
        sum / n as f64
    }
}

/// Re-renders at the height `fit` settled at and solves again from it until the height
/// settles, the score stops improving or [`POLISH_ROUNDS`] re-renders have run.
fn polish(
    mut fit: Fit,
    coarse: bool,
    run: &mut impl FnMut(f64, Option<&SolvedCamera>, bool) -> Fit,
) -> Fit {
    for _ in 0..POLISH_ROUNDS {
        if settled(fit.agl, fit.rendered_agl) {
            break;
        }
        let next = run(fit.agl, Some(&fit.solved), coarse);
        if next.score > fit.score {
            break;
        }
        fit = next;
    }
    fit
}
