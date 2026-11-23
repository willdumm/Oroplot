//! Dense location and height search with the skyline-only renderer
//! ([`crate::skyline_fast`]).
//!
//! [`crate::location::search_location`] solves at 61 grid positions × 4 heights, each with
//! its own panorama. Here one skyline-only march per grid position renders the skylines
//! of every height at once (they share the terrain samples), which makes it cheap to try
//! many more heights. Each (position, height) is screened by a yaw/pitch grid fit and an
//! LM solve with the position free (as in the location search, against the screening
//! panorama); the best screened fits seed a finer local grid, and the best few after that
//! are polished by re-rendering where they settle, as in the location search.

use crate::altitude::{
    fit_on, fit_site_with, settled, site_view, AltitudeInput, Fit, Site, COARSE_FACTOR,
};
use crate::camera::{az_el, Camera};
use crate::horizon::{HorizonOptions, Panorama};
use crate::skyline_fast::{render_skyline, render_skylines};
use crate::solve::{SolveOptions, SolveQuality, SolvedCamera};
use crate::MonoplotError;
use geo_util::{EnuFrame, LonLatAlt};
use nalgebra::Vector3;

/// Per-point misfit cap (px) of the yaw/pitch grid fit.
const SCREEN_CAP_PX: f64 = 20.0;
/// Yaw/pitch steps (°) of the grid fit: coarse, then fine around the best.
const COARSE_STEP_DEG: f64 = 1.0;
const FINE_STEP_DEG: f64 = 0.2;
/// Most skyline points used by the grid fit.
const SCREEN_POINTS: usize = 64;
/// Re-renders per polish.
const POLISH_ROUNDS: usize = 3;
/// A solve that settled this close (m) to where its panorama was rendered needs no re-render.
const SETTLED_HORIZONTAL_M: f64 = 5.0;
/// Height factor between the refine pass's heights around a seed's.
const REFINE_HEIGHT_FACTOR: f64 = 1.6;

#[derive(Debug, Clone)]
pub struct DenseOptions {
    /// Search radius around the prior position (m).
    pub radius_m: f64,
    /// Spacing of the screening grid (m).
    pub spacing_m: f64,
    /// Heights above the ground screened at each grid position (m).
    pub heights_agl: Vec<f64>,
    /// Screening renders are this many times coarser in azimuth, and in march step, than
    /// `input.horizon`.
    pub screen_bins_coarse: f64,
    pub screen_step_coarse: f64,
    /// Best grid fits of the first pass screened again with LM.
    pub lm_screen: usize,
    /// Best screened fits whose neighbourhood is screened again on a finer grid.
    pub refine_seeds: usize,
    /// Best fits after refinement that are polished.
    pub finalists: usize,
}

impl Default for DenseOptions {
    fn default() -> Self {
        Self {
            radius_m: 1500.0,
            spacing_m: 250.0,
            heights_agl: vec![1.6, 8.0, 30.0, 80.0, 200.0, 450.0, 900.0, 1800.0, 3500.0],
            screen_bins_coarse: 5.0,
            screen_step_coarse: 5.0,
            lm_screen: 40,
            refine_seeds: 6,
            finalists: 4,
        }
    }
}

/// A screened (position, height): where it was rendered and where its solve settled.
#[derive(Debug, Clone)]
pub struct Screened {
    /// Grid offset from the prior (m, east and north) and height above the ground there.
    pub en_m: [f64; 2],
    pub agl_m: f64,
    /// Where the solve settled: offset from the prior and height above the ground there.
    pub settled_en_m: [f64; 2],
    pub settled_agl_m: f64,
    /// Mean capped misfit (px) of the solve, as in the location search.
    pub score_px: f64,
    pub camera: Camera,
}

#[derive(Debug, Clone)]
pub struct DenseResult {
    pub solved: SolvedCamera,
    pub agl_m: f64,
    pub ground_m: f64,
    /// Horizontal distance of the solved camera from the prior (m).
    pub moved_m: f64,
    pub score_px: f64,
    /// Every screened fit, in the order screened.
    pub screened: Vec<Screened>,
    /// Skyline marches of the screening (one per position, all its heights).
    pub marches: usize,
    /// Polish solves (each with its own render).
    pub polish_solves: usize,
}

/// Observed skyline directions at the prior orientation, and the pixel scale.
struct Observed {
    dirs: Vec<(f64, f64)>,
    fy: f64,
}

impl Observed {
    fn new(prior: &Camera, skyline: &[[f64; 2]]) -> Self {
        let n = skyline.len().min(SCREEN_POINTS);
        Self {
            dirs: (0..n)
                .map(|i| az_el(&prior.pixel_to_enu_dir(skyline[i * skyline.len() / n])))
                .collect(),
            fy: prior.intrinsics.fy,
        }
    }

    /// Best (score px, yaw offset °, pitch offset °) over yaw offsets
    /// `yaw0 ± yaw_half` and pitch offsets `pitch0 ± pitch_half` in steps of `step`
    /// (rotation about the vertical exactly, pitch as a shift in elevation angle, as in
    /// [`crate::solve::orientation_from_skyline`]).
    fn fit(
        &self,
        pano: &Panorama,
        (yaw0, yaw_half): (f64, f64),
        (pitch0, pitch_half): (f64, f64),
        step: f64,
    ) -> (f64, f64, f64) {
        let cap = SCREEN_CAP_PX / self.fy;
        let (ny, np) = (
            (yaw_half / step).round() as i32,
            (pitch_half / step).round() as i32,
        );
        let mut best = (f64::INFINITY, yaw0, pitch0);
        let mut sky = vec![0.0; self.dirs.len()];
        for iy in -ny..=ny {
            let dyaw = yaw0 + iy as f64 * step;
            let r = dyaw.to_radians();
            for (s, &(az, _)) in sky.iter_mut().zip(&self.dirs) {
                *s = pano.skyline_el(az + r).unwrap_or(f64::NAN);
            }
            for ip in -np..=np {
                let dp = pitch0 + ip as f64 * step;
                let dpr = dp.to_radians();
                let cost: f64 = self
                    .dirs
                    .iter()
                    .zip(&sky)
                    .map(|(&(_, el), &s)| {
                        let r = (el + dpr - s).abs();
                        if r < cap {
                            r
                        } else {
                            cap
                        }
                    })
                    .sum();
                if cost < best.0 {
                    best = (cost, dyaw, dp);
                }
            }
        }
        (best.0 / self.dirs.len() as f64 * self.fy, best.1, best.2)
    }

    /// Coarse-to-fine yaw/pitch fit within the solve's search windows.
    fn screen(&self, pano: &Panorama, solve: &SolveOptions) -> (f64, f64, f64) {
        let (_, y, p) = self.fit(
            pano,
            (0.0, solve.yaw_search_deg.min(180.0)),
            (0.0, solve.pitch_search_deg),
            COARSE_STEP_DEG,
        );
        self.fit(pano, (y, COARSE_STEP_DEG), (p, COARSE_STEP_DEG), FINE_STEP_DEG)
    }
}

/// Hexagonal grid offsets (m, east and north) with spacing `s` within `radius` of
/// `centre`, centre first.
pub fn hex_grid(centre: [f64; 2], radius: f64, s: f64) -> Vec<[f64; 2]> {
    let rings = (radius / s).floor() as i32 + 1;
    let mut pts = Vec::new();
    for r in -rings..=rings {
        for q in -rings..=rings {
            let p = [s * (q as f64 + 0.5 * r as f64), s * r as f64 * 0.75f64.sqrt()];
            if p[0].hypot(p[1]) <= radius + 1e-6 {
                pts.push([centre[0] + p[0], centre[1] + p[1]]);
            }
        }
    }
    pts.sort_by(|a, b| {
        let d = |p: &[f64; 2]| (p[0] - centre[0]).hypot(p[1] - centre[1]);
        d(a).total_cmp(&d(b))
    });
    pts
}


/// Screens every height in `agls` (m above the ground) at `(east, north)` m from the prior,
/// in one skyline march, each solve sliding (horizontal prior σ) a third of the grid
/// spacing, as in the refine pass (see the module docs). Empty without terrain there.
pub fn screen_at(
    input: &AltitudeInput<'_>,
    opts: &DenseOptions,
    east: f64,
    north: f64,
    agls: &[f64],
) -> Vec<Screened> {
    let obs = Observed::new(input.prior, input.skyline);
    screen_with(input, opts, &obs, east, north, agls, Some(opts.spacing_m / 3.0))
}

fn screen_with(
    input: &AltitudeInput<'_>,
    opts: &DenseOptions,
    obs: &Observed,
    east: f64,
    north: f64,
    agls: &[f64],
    slide_m: Option<f64>,
) -> Vec<Screened> {
    let frame = EnuFrame::new(input.prior.position);
    let pos = frame.enu_to_geodetic(&Vector3::new(east, north, 0.0));
    let Some(ground) = input.terrain.elevation(pos.lon, pos.lat) else {
        return Vec::new();
    };
    let site = |agl: f64| Site {
        lon: pos.lon,
        lat: pos.lat,
        ground,
        agl,
        horizontal_m: None,
        hold_agl: false,
    };
    // Every height shares the sector (it depends on the orientation only) and the steps.
    let (_, h_opts) = site_view(input, &site(agls[0]), None, 1.0);
    let h_opts = HorizonOptions {
        bins: (h_opts.bins as f64 / opts.screen_bins_coarse).ceil() as usize,
        rel_step: h_opts.rel_step * opts.screen_step_coarse,
        ..h_opts
    };
    let views: Vec<(f64, f64)> = agls
        .iter()
        .map(|&h| (ground + h, input.horizon.reach_for_height(h).max_dist))
        .collect();
    let (panos, _) = render_skylines(
        input.terrain,
        pos.lon,
        pos.lat,
        &views,
        input.prior.refraction_k,
        &h_opts,
    );
    let o = input.prior.orientation;
    panos
        .iter()
        .zip(agls)
        .map(|(pano, &agl)| {
            let (grid_px, yaw, pitch) = obs.screen(pano, input.solve);
            let cam = input.prior.with_pose(pano.origin(), o);
            let start = cam.with_pose(
                pano.origin(),
                crate::Orientation::new(o.yaw + yaw, o.pitch + pitch, o.roll),
            );
            let Some(slide_m) = slide_m else {
                return Screened {
                    en_m: [east, north],
                    agl_m: agl,
                    settled_en_m: [east, north],
                    settled_agl_m: agl,
                    score_px: grid_px,
                    camera: start,
                };
            };
            let site = Site {
                horizontal_m: Some(slide_m),
                ..site(agl)
            };
            let fit = fit_on(input, &site, Some(&seed_camera(start)), &cam, Some(pano));
            let v = frame.geodetic_to_enu(fit.solved.camera.position);
            Screened {
                en_m: [east, north],
                agl_m: agl,
                settled_en_m: [v.x, v.y],
                settled_agl_m: fit.agl,
                score_px: fit.score,
                camera: fit.solved.camera,
            }
        })
        .collect()
}

/// Searches position and height within `opts.radius_m` of `input.prior` (see the module docs).
pub fn search_dense(
    input: &AltitudeInput<'_>,
    opts: &DenseOptions,
) -> Result<DenseResult, MonoplotError> {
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
    let obs = Observed::new(input.prior, input.skyline);
    let mut screened: Vec<Screened> = Vec::new();
    let mut marches = 0;
    let mut screen = |e: f64, n: f64, agls: &[f64], slide_m: Option<f64>| -> Vec<Screened> {
        if agls.is_empty() {
            return Vec::new();
        }
        marches += 1;
        let out = screen_with(input, opts, &obs, e, n, agls, slide_m);
        screened.extend_from_slice(&out);
        out
    };
    let by_score = |a: &Screened, b: &Screened| a.score_px.total_cmp(&b.score_px);
    // Fits that settled within `s` m and a height factor of 1.8 of each other are one.
    let near = |a: &Screened, b: &Screened, s: f64| {
        let (pa, pb) = (a.settled_en_m, b.settled_en_m);
        (pa[0] - pb[0]).hypot(pa[1] - pb[1]) < s
            && (a.settled_agl_m / b.settled_agl_m).ln().abs() < 0.6
    };

    // Pass 1: the whole disc at every height, by the yaw/pitch grid fit alone; the best
    // distinct grid fits are then screened again with LM (position sliding a grid step).
    let mut grid_fits = Vec::new();
    for [e, n] in hex_grid([0.0, 0.0], opts.radius_m, opts.spacing_m) {
        grid_fits.extend(screen(e, n, &opts.heights_agl, None));
    }
    grid_fits.sort_by(by_score);
    let mut pass1 = Vec::new();
    for g in distinct(&grid_fits, opts.lm_screen, |a, b| near(a, b, 0.5 * opts.spacing_m)) {
        pass1.extend(screen(g.en_m[0], g.en_m[1], &[g.agl_m], Some(opts.spacing_m)));
    }
    pass1.sort_by(by_score);
    let seeds = distinct(&pass1, opts.refine_seeds, |a, b| {
        near(a, b, 0.5 * opts.spacing_m)
    });

    // Pass 2: the seed and its six neighbours a third of a grid step away, at its settled
    // height and a factor above and below.
    let fine = opts.spacing_m / 3.0;
    let mut pass2: Vec<Screened> = seeds.clone();
    for s in &seeds {
        let h = s.settled_agl_m;
        let hs = [h / REFINE_HEIGHT_FACTOR, h, h * REFINE_HEIGHT_FACTOR];
        for [e, n] in hex_grid(s.settled_en_m, 1.01 * fine, fine) {
            if e.hypot(n) <= opts.radius_m {
                pass2.extend(screen(e, n, &hs, Some(fine)));
            }
        }
    }
    pass2.sort_by(by_score);
    let finalists = distinct(&pass2, opts.finalists, |a, b| near(a, b, 0.5 * fine));

    // Each finalist is re-rendered where it settled at the location search's polish
    // resolution and polished there; the winner at full resolution.
    let mut polish_solves = 0;
    let mut run = |pos: LonLatAlt, agl: f64, from: Option<&SolvedCamera>, coarse: f64| {
        let ground = input.terrain.elevation(pos.lon, pos.lat)?;
        polish_solves += 1;
        let site = Site {
            lon: pos.lon,
            lat: pos.lat,
            ground,
            agl,
            horizontal_m: Some(fine),
            hold_agl: false,
        };
        Some(fit_site_with(input, &site, from, coarse, &render_skyline))
    };
    type Run<'r> = dyn FnMut(LonLatAlt, f64, Option<&SolvedCamera>, f64) -> Option<Fit> + 'r;
    let polish = |mut fit: Fit, coarse: f64, run: &mut Run<'_>| -> Fit {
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
    for f in &finalists {
        let seed = seed_camera(f.camera.clone());
        let Some(fit) = run(f.camera.position, f.settled_agl_m, Some(&seed), COARSE_FACTOR)
        else {
            continue;
        };
        let fit = polish(fit, COARSE_FACTOR, &mut run);
        if best.as_ref().is_none_or(|b| fit.score < b.score) {
            best = Some(fit);
        }
    }
    let best = best.ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let first =
        run(best.solved.camera.position, best.agl, Some(&best.solved), 1.0).unwrap_or(best);
    let best = polish(first, 1.0, &mut run);
    let moved = en(best.solved.camera.position);
    Ok(DenseResult {
        agl_m: best.agl,
        ground_m: best.ground,
        moved_m: moved[0].hypot(moved[1]),
        score_px: best.score,
        solved: best.solved,
        screened,
        marches,
        polish_solves,
    })
}

/// The first `k` of `sorted` that are not `near` an earlier pick.
fn distinct<T: Clone>(sorted: &[T], k: usize, near: impl Fn(&T, &T) -> bool) -> Vec<T> {
    let mut out: Vec<T> = Vec::new();
    for s in sorted {
        if out.len() == k {
            break;
        }
        if out.iter().all(|o| !near(o, s)) {
            out.push(s.clone());
        }
    }
    out
}

/// A start for a solve: only its camera is used.
fn seed_camera(camera: Camera) -> SolvedCamera {
    SolvedCamera {
        camera,
        covariance: [[0.0; 6]; 6],
        quality: SolveQuality {
            residuals_px: Vec::new(),
            inliers: Vec::new(),
            reprojection_rms_px: None,
            skyline_rms_px: None,
            skyline_points: 0,
            position_solved: false,
            focal_solved: false,
            iterations: 0,
            converged: false,
            cost: 0.0,
        },
    }
}

/// The search's final solve (full resolution, position free within a fine grid step)
/// started at `start`, and its score (px): for diagnostics, e.g. at the true pose, to tell
/// information limits from search failures.
pub fn solve_at(
    input: &AltitudeInput<'_>,
    opts: &DenseOptions,
    start: &Camera,
) -> (SolvedCamera, f64) {
    let p = start.position;
    let ground = input.terrain.elevation(p.lon, p.lat).unwrap_or(p.alt);
    let site = Site {
        lon: p.lon,
        lat: p.lat,
        ground,
        agl: (p.alt - ground).max(crate::altitude::MIN_AGL_M),
        horizontal_m: Some(opts.spacing_m / 3.0),
        hold_agl: false,
    };
    let fit = fit_site_with(
        input,
        &site,
        Some(&seed_camera(start.clone())),
        1.0,
        &render_skyline,
    );
    (fit.solved, fit.score)
}
