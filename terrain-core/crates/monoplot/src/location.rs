//! Camera location search. A photo's position (its GPS, or a pin dropped on the map) can
//! be hundreds of metres off, further than the solve's horizontal prior lets the camera
//! move. The search tries a hexagonal grid of positions within a radius of the prior, each
//! with its own coarse panorama and the position free around it, polishes the best few by
//! re-rendering where they settled, and re-renders the winner at full resolution.

use crate::altitude::{
    fit_heights, fit_site, settled, AltitudeInput, Fit, Site, COARSE_FACTOR, SKIP_MARGIN_PX, SKIP_RATIO,
};
use crate::solve::SolvedCamera;
use crate::MonoplotError;
use geo_util::{EnuFrame, LonLatAlt};
use nalgebra::Vector3;

/// Rings of the hexagonal grid around the prior: the spacing is the radius over this.
pub const GRID_RINGS: i32 = 4;
/// The grid pass renders its panoramas this many times coarser than the caller asked for;
/// the candidates are polished at [`COARSE_FACTOR`], the winner at full resolution.
const SCREEN_FACTOR: f64 = 6.0;
/// Best grid fits that are polished.
const POLISH_CANDIDATES: usize = 3;
/// Re-renders per polish.
const POLISH_ROUNDS: usize = 3;
/// A solve that settled this close (m) to where its panorama was rendered needs no re-render.
const SETTLED_HORIZONTAL_M: f64 = 5.0;

#[derive(Debug, Clone)]
pub struct LocationOptions {
    /// Search radius around the prior position (m).
    pub radius_m: f64,
    /// Heights above the ground tried at each grid position (m).
    pub heights_agl: Vec<f64>,
    /// Solve the height (starting from each of `heights_agl`) instead of holding it.
    pub search_height: bool,
    /// The photo's GPS fix, a soft prior on the ranking.
    pub gps: Option<crate::altitude::GpsPrior>,
}

/// One solve: the grid position and height it started from, and where it settled.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocationTrial {
    /// Start offset from the prior (m, east and north).
    pub start_en_m: [f64; 2],
    pub start_agl_m: f64,
    /// Settled offset from the prior (m, east and north).
    pub en_m: [f64; 2],
    pub agl_m: f64,
    /// Ranking score (px), as in [`crate::altitude::AltitudeTrial`].
    pub score_px: f64,
}

#[derive(Debug, Clone)]
pub struct LocationResult {
    pub solved: SolvedCamera,
    /// Height of the solved camera above the ground below it (m), and that ground.
    pub agl_m: f64,
    pub ground_m: f64,
    /// Horizontal distance of the solved camera from the prior (m).
    pub moved_m: f64,
    /// Mean capped misfit (px), without the GPS prior's penalty.
    pub score_px: f64,
    /// Every solve, in the order run.
    pub trials: Vec<LocationTrial>,
}

/// Grid offsets (m, east and north): a hexagon of [`GRID_RINGS`] rings, its corners on the
/// circle of `radius`, centre first.
pub fn grid(radius: f64) -> Vec<[f64; 2]> {
    let s = radius / GRID_RINGS as f64;
    let mut pts = Vec::new();
    for r in -GRID_RINGS..=GRID_RINGS {
        for q in -GRID_RINGS..=GRID_RINGS {
            if (q + r).abs() <= GRID_RINGS {
                pts.push([s * (q as f64 + 0.5 * r as f64), s * r as f64 * 0.75f64.sqrt()]);
            }
        }
    }
    pts.sort_by(|a, b| a[0].hypot(a[1]).total_cmp(&b[0].hypot(b[1])));
    pts
}

/// Searches the camera position within `opts.radius_m` of `input.prior` (see the module docs).
pub fn search_location(
    input: &AltitudeInput<'_>,
    opts: &LocationOptions,
) -> Result<LocationResult, MonoplotError> {
    let p = input.prior.position;
    input
        .terrain
        .elevation(p.lon, p.lat)
        .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let frame = EnuFrame::new(p);
    let en = |q: LonLatAlt| {
        let v = frame.geodetic_to_enu(q);
        [v.x, v.y]
    };
    let spacing = opts.radius_m.max(1.0) / GRID_RINGS as f64;
    let hold_agl = !opts.search_height;
    let heights = if opts.heights_agl.is_empty() {
        vec![crate::altitude::HEIGHT_LADDER_M[0]]
    } else {
        opts.heights_agl.clone()
    };
    // Each grid point's heights share one march.
    let mut trials = Vec::new();
    let mut fits: Vec<Fit> = Vec::new();
    for [e, n] in grid(opts.radius_m) {
        let pos = frame.enu_to_geodetic(&Vector3::new(e, n, 0.0));
        let Some(ground) = input.terrain.elevation(pos.lon, pos.lat) else {
            continue;
        };
        let sites: Vec<Site> = heights
            .iter()
            .map(|&agl| Site {
                lon: pos.lon,
                lat: pos.lat,
                ground,
                agl,
                horizontal_m: Some(spacing),
                hold_agl,
            })
            .collect();
        for (fit, &h) in fit_heights(input, &sites, SCREEN_FACTOR).into_iter().zip(&heights) {
            trials.push(LocationTrial {
                start_en_m: en(pos),
                start_agl_m: h,
                en_m: en(fit.solved.camera.position),
                agl_m: fit.agl,
                score_px: fit.score,
            });
            fits.push(fit);
        }
    }
    // Solves with the panorama at `pos`, `agl` above the ground there (None: no terrain).
    let mut run = |pos: LonLatAlt, agl: f64, from: Option<&SolvedCamera>, coarse: f64| {
        let ground = input.terrain.elevation(pos.lon, pos.lat)?;
        let site = Site {
            lon: pos.lon,
            lat: pos.lat,
            ground,
            agl,
            horizontal_m: Some(spacing),
            hold_agl,
        };
        let fit = fit_site(input, &site, from, coarse);
        trials.push(LocationTrial {
            start_en_m: en(pos),
            start_agl_m: agl,
            en_m: en(fit.solved.camera.position),
            agl_m: fit.agl,
            score_px: fit.score,
        });
        Some(fit)
    };

    fits.sort_by(|a, b| a.score.total_cmp(&b.score));
    // Grid fits that settled at the same place are one candidate.
    let same = |a: &Fit, b: &Fit| {
        let (pa, pb) = (en(a.solved.camera.position), en(b.solved.camera.position));
        (pa[0] - pb[0]).hypot(pa[1] - pb[1]) < 0.5 * spacing && settled(a.agl, b.agl)
    };
    let mut candidates: Vec<Fit> = Vec::new();
    for fit in fits {
        if candidates.len() == POLISH_CANDIDATES {
            break;
        }
        if candidates.iter().all(|c| !same(c, &fit)) {
            candidates.push(fit);
        }
    }

    // Each candidate is re-rendered where it settled at the polish resolution (so that the
    // candidates' scores compare) and polished there; only the winner goes to full resolution.
    let mut polish = |fit: Fit, coarse: f64| -> Fit {
        let start = run(fit.solved.camera.position, fit.agl, Some(&fit.solved), coarse);
        let Some(mut fit) = start else { return fit };
        for _ in 0..POLISH_ROUNDS {
            let (a, b) = (en(fit.solved.camera.position), en(fit.rendered));
            if (a[0] - b[0]).hypot(a[1] - b[1]) < SETTLED_HORIZONTAL_M
                && settled(fit.agl, fit.rendered_agl)
            {
                break;
            }
            match run(fit.solved.camera.position, fit.agl, Some(&fit.solved), coarse) {
                Some(next) if next.score <= fit.score => fit = next,
                _ => break,
            }
        }
        fit
    };
    let mut best: Option<Fit> = None;
    for fit in candidates {
        if best
            .as_ref()
            .is_some_and(|b| fit.score > SKIP_RATIO * b.score + SKIP_MARGIN_PX)
        {
            break;
        }
        let fit = polish(fit, COARSE_FACTOR);
        if best.as_ref().is_none_or(|b| fit.score < b.score) {
            best = Some(fit);
        }
    }
    let best = best.ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let best = polish(best, 1.0);
    let moved = en(best.solved.camera.position);
    Ok(LocationResult {
        agl_m: best.agl,
        ground_m: best.ground,
        moved_m: moved[0].hypot(moved[1]),
        score_px: best.misfit,
        solved: best.solved,
        trials,
    })
}
