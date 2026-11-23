//! Location, height and orientation search by skyline-fingerprint voting
//! (docs/future-explorations.md §3, docs/experiments/vote.md).
//!
//! 1. **Index** (independent of the photo apart from the prior's view sector, so it can be
//!    built while the user looks at the photo): skylines rendered on a hexagonal grid of
//!    positions around the prior, each at a ladder of heights above the ground. One terrain
//!    march per azimuth gives the skyline at every height at once ([`render_stack`]), so a
//!    position costs about one coarse panorama whatever the number of heights. The
//!    landmarks of every skyline go into a [`fingerprint::Index`].
//! 2. **Query**: the observed skyline's landmark pairs vote for (position, height, yaw,
//!    pitch).
//! 3. **Verification**: the best few proposals are solved with the position and height
//!    free (the same solve as the location search) and the best misfit wins.

use crate::altitude::{fit_site, settled, AltitudeInput, Fit, Site, COARSE_FACTOR};
use crate::camera::{az_el, Camera, Orientation};
use crate::fingerprint::{Candidate, Curve, Index, VoteOptions};
use crate::horizon::{camera_sector, HorizonOptions};
use crate::par::*;
use crate::solve::{SolveQuality, SolvedCamera};
use crate::MonoplotError;
use geo_util::{EnuFrame, LocalSphere, LonLatAlt};
use nalgebra::Vector3;
use std::f64::consts::TAU;
use std::time::Instant;
use terrain::{Terrain, Track};

/// Heights above the ground (m) of the index: roughly geometric, 1.6 m to 4 km.
pub const INDEX_HEIGHTS_M: [f64; 12] = [
    1.6, 4.0, 10.0, 25.0, 60.0, 130.0, 260.0, 500.0, 900.0, 1500.0, 2500.0, 4000.0,
];

/// Skylines from one horizontal position at several heights above its ground.
#[derive(Debug, Clone)]
pub struct SkylineStack {
    pub lon: f64,
    pub lat: f64,
    pub ground: f64,
    pub heights_agl: Vec<f64>,
    /// Per height: skyline elevation (rad) in each of the 360° azimuth bins (NaN: not
    /// rendered or no terrain).
    pub el: Vec<Vec<f64>>,
    /// Per height: ground distance (m) of the skyline point in each bin.
    pub dist: Vec<Vec<f32>>,
}

#[derive(Debug, Clone, Copy)]
pub struct StackOptions {
    /// Azimuth bins over 360°.
    pub bins: usize,
    /// Only bins within (centre, half-width) rad are marched.
    pub sector: Option<(f64, f64)>,
    pub min_dist: f64,
    pub rel_step: f64,
    pub min_step: f64,
    pub max_terrain_height: f64,
}

impl Default for StackOptions {
    fn default() -> Self {
        let h = HorizonOptions::default();
        Self {
            bins: 720,
            sector: None,
            min_dist: h.min_dist,
            rel_step: 0.02,
            min_step: h.min_step,
            max_terrain_height: h.max_terrain_height,
        }
    }
}

/// Renders the skyline at every height of `heights_agl` (m above the ground at `lon`,
/// `lat`) with one march per azimuth: the elevation of a terrain sample from eye height z
/// is `tan el = tan el₀ − (z − z₀)/((R + h) sin(d/R))`, so each sample updates one running
/// maximum per height. `None` without terrain below the position.
pub fn render_stack(
    terrain: &Terrain,
    lon: f64,
    lat: f64,
    refraction_k: f64,
    heights_agl: &[f64],
    opts: &StackOptions,
) -> Option<SkylineStack> {
    let ground = terrain.elevation(lon, lat)?;
    let z0 = ground + heights_agl[0];
    let sphere = LocalSphere::new(LonLatAlt::new(lon, lat, z0), refraction_k);
    let top = heights_agl.iter().copied().fold(0.0, f64::max);
    let max_dist = HorizonOptions::default().reach_for_height(top).max_dist;
    let nh = heights_agl.len();
    let dz: Vec<f64> = heights_agl.iter().map(|h| h - heights_agl[0]).collect();
    let per_bin: Vec<(Vec<f64>, Vec<f32>)> = (0..opts.bins)
        .into_par_iter()
        .map_init(
            || terrain.sampler(),
            |s, i| {
                let az = i as f64 * TAU / opts.bins as f64;
                if let Some((c, half)) = opts.sector {
                    if crate::horizon::angle_between(az, c) > half {
                        return (vec![f64::NAN; nh], vec![f32::NAN; nh]);
                    }
                }
                let track = Track::new(terrain, &sphere, az);
                let re = sphere.effective_radius(az);
                let mut max_tan = vec![f64::NEG_INFINITY; nh];
                let mut dist = vec![f32::NAN; nh];
                let mut d = opts.min_dist;
                let mut n = 0u32;
                while d <= max_dist {
                    n += 1;
                    // Stop once, from every height, the horizon line is above any terrain
                    // and climbing (as in the panorama renderer).
                    if n.is_multiple_of(16)
                        && (0..nh).all(|k| {
                            if !max_tan[k].is_finite() {
                                return false;
                            }
                            let el = max_tan[k].atan();
                            let a = d / re;
                            let c = (el + a).cos();
                            el + a >= 0.0
                                && (c <= 1e-9
                                    || (re + z0 + dz[k]) * el.cos() / c - re
                                        > opts.max_terrain_height)
                        })
                    {
                        break;
                    }
                    if let Some(h) = track.elevation(s, d) {
                        let t0 = track.tan_elevation(d, h);
                        let inv = 1.0 / ((re + h) * (d / re).sin());
                        for k in 0..nh {
                            let t = t0 - dz[k] * inv;
                            if t > max_tan[k] {
                                max_tan[k] = t;
                                dist[k] = d as f32;
                            }
                        }
                    }
                    d += opts.min_step.max(d * opts.rel_step);
                }
                (
                    max_tan
                        .iter()
                        .map(|t| if t.is_finite() { t.atan() } else { f64::NAN })
                        .collect(),
                    dist,
                )
            },
        )
        .collect();
    let mut el = vec![vec![f64::NAN; opts.bins]; nh];
    let mut dist = vec![vec![f32::NAN; opts.bins]; nh];
    for (i, (e, d)) in per_bin.into_iter().enumerate() {
        for k in 0..nh {
            el[k][i] = e[k];
            dist[k][i] = d[k];
        }
    }
    Some(SkylineStack {
        lon,
        lat,
        ground,
        heights_agl: heights_agl.to_vec(),
        el,
        dist,
    })
}

/// Hexagonal grid offsets (m, east and north) of `rings` rings with corners on the circle
/// of `radius`, centre first.
pub fn hex_grid(radius: f64, rings: i32) -> Vec<[f64; 2]> {
    let s = radius / rings.max(1) as f64;
    let mut pts = Vec::new();
    for r in -rings..=rings {
        for q in -rings..=rings {
            if (q + r).abs() <= rings {
                pts.push([s * (q as f64 + 0.5 * r as f64), s * r as f64 * 0.75f64.sqrt()]);
            }
        }
    }
    pts.sort_by(|a, b| a[0].hypot(a[1]).total_cmp(&b[0].hypot(b[1])));
    pts
}

#[derive(Debug, Clone)]
pub struct IndexOptions {
    pub radius_m: f64,
    pub rings: i32,
    pub heights_agl: Vec<f64>,
    pub stack: StackOptions,
}

impl IndexOptions {
    pub fn spacing(&self) -> f64 {
        self.radius_m.max(1.0) / self.rings.max(1) as f64
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Cell {
    /// Offset from the prior (m, east and north).
    pub en: [f64; 2],
    pub lon: f64,
    pub lat: f64,
    pub ground: f64,
}

/// Fingerprints of the skylines on a grid of positions × heights around a prior.
pub struct VoteIndex {
    pub cells: Vec<Cell>,
    pub heights_agl: Vec<f64>,
    pub index: Index,
    pub spacing_m: f64,
    /// Skyline elevation (rad) per item (cell × height) and 360° azimuth bin.
    pub skylines: Vec<Vec<f32>>,
    /// Wall time of the build (ms), and of its rendering part.
    pub build_ms: f64,
    pub render_ms: f64,
}

/// One proposal from the index.
#[derive(Debug, Clone, Copy)]
pub struct Proposal {
    pub cell: usize,
    pub height: usize,
    pub candidate: Candidate,
    /// Roll offset (deg) and capped mean misfit (px) after [`VoteIndex::rescore`]
    /// (`INFINITY` before).
    pub roll_deg: f64,
    pub misfit_px: f64,
}

/// Fewer voted proposals than this: the skyline has too few landmarks, search densely.
const MIN_VOTED_PROPOSALS: usize = 10;
/// Per-point misfit cap (px) of [`VoteIndex::rescore`], as in the solve's score.
const RESCORE_CAP_PX: f64 = 20.0;
/// Observed points used by the rescoring.
const RESCORE_POINTS: usize = 64;
/// Rescoring searches yaw and pitch within ± this (deg) of a proposal in 0.5° steps, then
/// ±0.5° in 0.25° steps around the best ...
const RESCORE_HALF_DEG: f64 = 1.0;
const RESCORE_STEP_DEG: f64 = 0.25;
/// The best this many (after a coarse pass without roll) get the fine pass with roll ...
const RESCORE_FINE: usize = 100;
/// ... over these roll offsets (deg).
const RESCORE_ROLLS_DEG: [f64; 5] = [-2.0, -1.0, 0.0, 1.0, 2.0];

/// Skyline elevation at azimuth `az` from 360° bins, linearly interpolated.
fn sky_at(sky: &[f32], az: f64) -> f64 {
    let n = sky.len();
    let f = az.rem_euclid(TAU) / TAU * n as f64;
    let i0 = f.floor() as usize % n;
    let t = f - f.floor();
    sky[i0] as f64 * (1.0 - t) + sky[(i0 + 1) % n] as f64 * t
}

/// Capped mean misfit (px) of directions `dirs` against `sky` shifted by `dyaw`, `dpitch`
/// (rad); NaN skyline counts as the cap.
fn misfit(dirs: &[(f64, f64)], sky: &[f32], dyaw: f64, dpitch: f64, fy: f64) -> f64 {
    let s: f64 = dirs
        .iter()
        .map(|&(az, el)| {
            let s = sky_at(sky, az + dyaw);
            if s.is_nan() {
                RESCORE_CAP_PX
            } else {
                ((el + dpitch - s).abs() * fy).min(RESCORE_CAP_PX)
            }
        })
        .sum();
    s / dirs.len().max(1) as f64
}

/// Observed points used for rescoring: at most [`RESCORE_POINTS`], evenly spaced.
fn rescore_points(skyline: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let n = skyline.len();
    let m = n.min(RESCORE_POINTS);
    (0..m).map(|i| skyline[i * n / m]).collect()
}

/// Best capped misfit of `pts` (seen through `cam` with its orientation offset by `start`
/// = [yaw, pitch, roll] deg, then by roll offsets `rolls` relative to `start`'s roll, and
/// yaw and pitch within ±`half` deg in `step`s) against the 360° skyline `sky`:
/// (misfit px, yaw, pitch, roll offsets in deg).
fn best_offsets(
    cam: &Camera,
    pts: &[[f64; 2]],
    sky: &[f32],
    start: [f64; 3],
    rolls: &[f64],
    half: f64,
    step: f64,
) -> (f64, f64, f64, f64) {
    let o = cam.orientation;
    let fy = cam.intrinsics.fy;
    let steps = (half / step).round() as i32;
    let mut best = (f64::INFINITY, start[0], start[1], start[2]);
    for &dr in rolls {
        let roll = dr;
        let rc = cam.with_pose(
            cam.position,
            Orientation::new(o.yaw + start[0], o.pitch + start[1], o.roll + roll),
        );
        let dirs: Vec<(f64, f64)> = pts.iter().map(|&q| az_el(&rc.pixel_to_enu_dir(q))).collect();
        for iy in -steps..=steps {
            let dy = iy as f64 * step;
            for ip in -steps..=steps {
                let dp = ip as f64 * step;
                let s = misfit(&dirs, sky, dy.to_radians(), dp.to_radians(), fy);
                if s < best.0 {
                    best = (s, start[0] + dy, start[1] + dp, roll);
                }
            }
        }
    }
    best
}

/// A hypothesis being refined: position, height above the ground there, orientation
/// offsets from the prior (deg) and rescored misfit (px).
#[derive(Debug, Clone, Copy)]
pub struct Hypothesis {
    pub lon: f64,
    pub lat: f64,
    pub ground: f64,
    pub agl: f64,
    pub offsets: [f64; 3],
    pub misfit_px: f64,
}

/// Levels of local refinement and the spacing ratio between them.
const REFINE_LEVELS: usize = 2;
const REFINE_RATIO: f64 = 2.5;
/// Height factors tried at each refinement point (relative to the hypothesis' altitude
/// above that point's ground).
const REFINE_HEIGHT_FACTORS: [f64; 5] = [0.8, 0.9, 1.0, 1.12, 1.25];
/// Refinement stacks render 0.5° bins over the camera view plus this margin (deg).
const REFINE_BINS: usize = 720;
const REFINE_MARGIN_DEG: f64 = 4.0;

/// Coarse-to-fine refinement of a hypothesis without any solve: at each level, skylines
/// at the hypothesis and its six hexagonal neighbours (`spacing` / 2.5^level away) at a
/// few heights, rescored; the best becomes the hypothesis. Returns it and the stacks
/// rendered.
pub fn refine_local(
    terrain: &Terrain,
    prior: &Camera,
    skyline: &[[f64; 2]],
    mut h: Hypothesis,
    spacing: f64,
) -> (Hypothesis, usize) {
    let pts = rescore_points(skyline);
    let mut renders = 0;
    for level in 1..=REFINE_LEVELS {
        let s = spacing / REFINE_RATIO.powi(level as i32);
        let o = prior.orientation;
        let view = prior.with_pose(
            prior.position,
            Orientation::new(o.yaw + h.offsets[0], o.pitch + h.offsets[1], o.roll + h.offsets[2]),
        );
        let stack_opts = StackOptions {
            bins: REFINE_BINS,
            sector: camera_sector(&view, REFINE_MARGIN_DEG.to_radians()),
            ..StackOptions::default()
        };
        let alt = h.ground + h.agl;
        let frame = EnuFrame::new(LonLatAlt::new(h.lon, h.lat, alt));
        let mut pts_en = vec![[0.0, 0.0]];
        pts_en.extend((0..6).map(|k| {
            let a = k as f64 * TAU / 6.0;
            [s * a.sin(), s * a.cos()]
        }));
        let results: Vec<Option<Hypothesis>> = pts_en
            .par_iter()
            .map(|&[e, n]| {
                let q = frame.enu_to_geodetic(&Vector3::new(e, n, 0.0));
                let ground = terrain.elevation(q.lon, q.lat)?;
                let base = (alt - ground).max(crate::altitude::MIN_AGL_M);
                let heights: Vec<f64> = REFINE_HEIGHT_FACTORS
                    .iter()
                    .map(|f| (base * f).max(crate::altitude::MIN_AGL_M))
                    .collect();
                let st = render_stack(terrain, q.lon, q.lat, prior.refraction_k, &heights, &stack_opts)?;
                let mut best: Option<Hypothesis> = None;
                for (k, el) in st.el.iter().enumerate() {
                    let sky: Vec<f32> = el.iter().map(|&e| e as f32).collect();
                    let (m, y, p, r) =
                        best_offsets(prior, &pts, &sky, h.offsets, &[-0.5, 0.0, 0.5].map(|d| h.offsets[2] + d), 0.5, 0.25);
                    if best.is_none_or(|b| m < b.misfit_px) {
                        best = Some(Hypothesis {
                            lon: q.lon,
                            lat: q.lat,
                            ground,
                            agl: heights[k],
                            offsets: [y, p, r],
                            misfit_px: m,
                        });
                    }
                }
                best
            })
            .collect();
        renders += pts_en.len();
        for r in results.into_iter().flatten() {
            if r.misfit_px < h.misfit_px {
                h = r;
            }
        }
    }
    (h, renders)
}

impl VoteIndex {
    /// Renders and fingerprints the grid around `prior` (its altitude is ignored).
    pub fn build(
        terrain: &Terrain,
        prior: LonLatAlt,
        refraction_k: f64,
        opts: &IndexOptions,
    ) -> Self {
        let t = Instant::now();
        let frame = EnuFrame::new(prior);
        let nh = opts.heights_agl.len();
        let stacks: Vec<(Cell, SkylineStack)> = hex_grid(opts.radius_m, opts.rings)
            .into_iter()
            .filter_map(|[e, n]| {
                let q = frame.enu_to_geodetic(&Vector3::new(e, n, 0.0));
                let st =
                    render_stack(terrain, q.lon, q.lat, refraction_k, &opts.heights_agl, &opts.stack)?;
                Some((
                    Cell {
                        en: [e, n],
                        lon: q.lon,
                        lat: q.lat,
                        ground: st.ground,
                    },
                    st,
                ))
            })
            .collect();
        let render_ms = t.elapsed().as_secs_f64() * 1e3;
        let mut index = Index::default();
        let mut cells = Vec::new();
        let mut skylines = Vec::new();
        for (ci, (cell, st)) in stacks.into_iter().enumerate() {
            for (k, el) in st.el.iter().enumerate() {
                let lms = Curve::from_bins(el).landmarks();
                index.add((ci * nh + k) as u32, &lms, true);
                skylines.push(el.iter().map(|&e| e as f32).collect());
            }
            cells.push(cell);
        }
        Self {
            cells,
            heights_agl: opts.heights_agl.clone(),
            index,
            spacing_m: opts.spacing(),
            skylines,
            build_ms: t.elapsed().as_secs_f64() * 1e3,
            render_ms,
        }
    }

    /// Scores each proposal by the capped skyline misfit at its cell and height, searching
    /// yaw and pitch near the voted offsets and a few roll offsets, and sorts them best
    /// first. Cheap: no rendering and no solve.
    pub fn rescore(&self, cam: &Camera, skyline: &[[f64; 2]], props: &mut [Proposal]) {
        let pts = rescore_points(skyline);
        if pts.is_empty() {
            return;
        }
        let nh = self.heights_agl.len();
        let refine = |p: &mut Proposal, rolls: &[f64], half: f64, step: f64| {
            let sky = &self.skylines[p.cell * nh + p.height];
            let c = p.candidate;
            let (s, y, q, r) = best_offsets(cam, &pts, sky, [c.yaw_deg, c.pitch_deg, p.roll_deg], rolls, half, step);
            p.misfit_px = s;
            p.candidate.yaw_deg = y;
            p.candidate.pitch_deg = q;
            p.roll_deg = r;
        };
        // Coarse for all, then fine (with roll) for the best.
        props
            .par_iter_mut()
            .for_each(|p| {
                let r = [p.roll_deg];
                refine(p, &r, RESCORE_HALF_DEG, 2.0 * RESCORE_STEP_DEG)
            });
        props.sort_by(|a, b| a.misfit_px.total_cmp(&b.misfit_px));
        let k = props.len().min(RESCORE_FINE);
        props[..k].par_iter_mut().for_each(|p| {
            refine(p, &RESCORE_ROLLS_DEG, 2.0 * RESCORE_STEP_DEG, RESCORE_STEP_DEG)
        });
        props.sort_by(|a, b| a.misfit_px.total_cmp(&b.misfit_px));
    }

    /// Without landmarks to vote with: one proposal per item from a coarse dense yaw ×
    /// pitch search (1° steps) within the windows.
    pub fn dense_proposals(
        &self,
        cam: &Camera,
        skyline: &[[f64; 2]],
        vote: &VoteOptions,
    ) -> Vec<Proposal> {
        let n = skyline.len();
        if n == 0 {
            return Vec::new();
        }
        let m = n.min(32);
        let dirs: Vec<(f64, f64)> = (0..m)
            .map(|i| az_el(&cam.pixel_to_enu_dir(skyline[i * n / m])))
            .collect();
        let (ny, np) = (
            vote.yaw_half_deg.min(180.0).round() as i32,
            vote.pitch_half_deg.round() as i32,
        );
        let nh = self.heights_agl.len();
        (0..self.skylines.len())
            .into_par_iter()
            .map(|item| {
                let sky = &self.skylines[item];
                let mut best = (f64::INFINITY, 0.0, 0.0);
                for iy in -ny..=ny {
                    for ip in -np..=np {
                        let s = misfit(
                            &dirs,
                            sky,
                            (iy as f64).to_radians(),
                            (ip as f64).to_radians(),
                            cam.intrinsics.fy,
                        );
                        if s < best.0 {
                            best = (s, iy as f64, ip as f64);
                        }
                    }
                }
                Proposal {
                    cell: item / nh,
                    height: item % nh,
                    candidate: Candidate {
                        item: item as u32,
                        yaw_deg: best.1,
                        pitch_deg: best.2,
                        votes: 0.0,
                        total: 0.0,
                    },
                    roll_deg: 0.0,
                    misfit_px: best.0,
                }
            })
            .collect()
    }

    /// Votes of an observed skyline (pixels, converted to directions with `cam`): the
    /// proposals, best first.
    pub fn propose(&self, cam: &Camera, skyline: &[[f64; 2]], vote: &VoteOptions) -> Vec<Proposal> {
        let lms = observed_landmarks(cam, skyline);
        let nh = self.heights_agl.len();
        self.index
            .vote(&lms, vote)
            .into_iter()
            .map(|c| Proposal {
                cell: c.item as usize / nh,
                height: c.item as usize % nh,
                candidate: c,
                roll_deg: 0.0,
                misfit_px: f64::INFINITY,
            })
            .collect()
    }

    /// The proposals for an observed skyline, best first: the votes, the best `rescore` of
    /// them rescored by misfit (all of them dense-searched instead when the skyline has
    /// too few landmarks to vote).
    pub fn query(
        &self,
        cam: &Camera,
        skyline: &[[f64; 2]],
        vote: &VoteOptions,
        rescore: usize,
    ) -> Vec<Proposal> {
        let mut props = self.propose(cam, skyline, vote);
        if props.len() < MIN_VOTED_PROPOSALS {
            props = self.dense_proposals(cam, skyline, vote);
            props.sort_by(|a, b| a.misfit_px.total_cmp(&b.misfit_px));
        }
        if rescore > 0 {
            let n = rescore.min(props.len());
            self.rescore(cam, skyline, &mut props[..n]);
        }
        props
    }
}

/// Landmarks of a photo skyline seen through `cam`.
pub fn observed_landmarks(cam: &Camera, skyline: &[[f64; 2]]) -> Vec<crate::fingerprint::Landmark> {
    let pts: Vec<(f64, f64)> = skyline
        .iter()
        .map(|&p| az_el(&cam.pixel_to_enu_dir(p)))
        .collect();
    Curve::from_points(&pts, cam.orientation.yaw.to_radians()).landmarks()
}

#[derive(Debug, Clone)]
pub struct VoteSearchOptions {
    pub index: IndexOptions,
    /// Distinct proposals refined locally (or solved directly without `refine`).
    pub verify: usize,
    /// Coarse-to-fine refinement of each proposal by rescoring nearby skylines.
    pub refine: bool,
    /// Best (refined) proposals verified by a solve.
    pub solves: usize,
    /// Proposals (best by votes) rescored by their skyline misfit before verification (0:
    /// rank by votes alone).
    pub rescore: usize,
    /// Pitch window of the vote (deg) beyond the prior.
    pub pitch_half_deg: f64,
}

/// A verified proposal.
#[derive(Debug, Clone, Copy)]
pub struct Verified {
    /// Settled offset from the prior (m, east and north), height above its ground (m).
    pub en_m: [f64; 2],
    pub agl_m: f64,
    pub yaw_deg: f64,
    pub score_px: f64,
    /// The proposal's votes, rescored misfit (px) and rank among the proposals.
    pub votes: f64,
    pub misfit_px: f64,
    pub rank: usize,
}

#[derive(Debug, Clone)]
pub struct VoteResult {
    pub solved: SolvedCamera,
    pub agl_m: f64,
    pub score_px: f64,
    /// Rescored misfit of the second distinct proposal over the first's (> 1: the first
    /// stands out).
    pub vote_margin: f64,
    /// Every verified proposal, best score first: the plausible places.
    pub verified: Vec<Verified>,
    pub index_ms: f64,
    pub query_ms: f64,
    pub verify_ms: f64,
    pub fits: usize,
    /// Skyline stacks rendered by the local refinement, and its wall time (ms, part of
    /// `verify_ms`).
    pub refine_stacks: usize,
    pub refine_ms: f64,
}

/// Verified proposals (best first after one coarse solve) that are polished, if within
/// [`POLISH_MARGIN_PX`] of the best.
const POLISH_CANDIDATES: usize = 2;
const POLISH_MARGIN_PX: f64 = 1.5;
/// Rounds of re-rendering where a fit settled.
const POLISH_ROUNDS: usize = 3;
/// A fit that settled this close (m) to its panorama needs no re-render.
const SETTLED_HORIZONTAL_M: f64 = 5.0;

/// A solved camera that only carries a start pose for [`fit_site`].
fn start(cam: Camera) -> SolvedCamera {
    SolvedCamera {
        camera: cam,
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

/// Builds the index around `input.prior`, votes, and verifies the best proposals (see the
/// module docs).
pub fn search_vote(
    input: &AltitudeInput<'_>,
    opts: &VoteSearchOptions,
) -> Result<VoteResult, MonoplotError> {
    let prior = input.prior;
    let p = prior.position;
    input
        .terrain
        .elevation(p.lon, p.lat)
        .ok_or(MonoplotError::NoTerrain(p.lon, p.lat))?;
    let yaw_half = input.solve.yaw_search_deg + 3.0;
    let mut iopts = opts.index.clone();
    if yaw_half < 180.0 {
        iopts.stack.sector = camera_sector(prior, yaw_half.to_radians());
    }
    let index = VoteIndex::build(input.terrain, p, prior.refraction_k, &iopts);
    let t = Instant::now();
    let vote = VoteOptions {
        yaw_half_deg: input.solve.yaw_search_deg,
        pitch_half_deg: opts.pitch_half_deg,
        peaks_per_item: 2,
    };
    let props = index.query(prior, &input.skyline, &vote, opts.rescore);
    let query_ms = t.elapsed().as_secs_f64() * 1e3;
    let t = Instant::now();
    let frame = EnuFrame::new(p);
    let en = |q: LonLatAlt| {
        let v = frame.geodetic_to_enu(q);
        [v.x, v.y]
    };
    let mut fits = 0usize;
    let mut run = |site: &Site, from: &SolvedCamera, coarse: f64| {
        fits += 1;
        fit_site(input, site, Some(from), coarse)
    };
    let site_at = |q: LonLatAlt, ground: f64, agl: f64| Site {
        lon: q.lon,
        lat: q.lat,
        ground,
        agl,
        horizontal_m: Some(index.spacing_m),
        hold_agl: false,
    };
    // Re-renders where the fit settled until it stays put (as the location search does).
    let polish = |mut fit: Fit, coarse: f64, run: &mut dyn FnMut(&Site, &SolvedCamera, f64) -> Fit| {
        for _ in 0..POLISH_ROUNDS {
            let (a, b) = (en(fit.solved.camera.position), en(fit.rendered));
            if (a[0] - b[0]).hypot(a[1] - b[1]) < SETTLED_HORIZONTAL_M
                && settled(fit.agl, fit.rendered_agl)
            {
                break;
            }
            let next = run(
                &site_at(fit.solved.camera.position, fit.ground, fit.agl),
                &fit.solved,
                coarse,
            );
            if next.score > fit.score {
                break;
            }
            fit = next;
        }
        fit
    };

    // Distinct proposals: none within one grid spacing, one height rung and 2° of yaw of a
    // better one (those would settle at the same place).
    let near = |a: &Proposal, b: &Proposal| {
        let (ea, eb) = (index.cells[a.cell].en, index.cells[b.cell].en);
        (ea[0] - eb[0]).hypot(ea[1] - eb[1]) <= 1.01 * index.spacing_m
            && a.height.abs_diff(b.height) <= 1
            && (a.candidate.yaw_deg - b.candidate.yaw_deg).abs() < 2.0
    };
    let mut chosen: Vec<(usize, Proposal)> = Vec::new();
    for (rank, pr) in props.iter().enumerate() {
        if chosen.len() == opts.verify {
            break;
        }
        if chosen.iter().all(|(_, c)| !near(c, pr)) {
            chosen.push((rank, *pr));
        }
    }
    // Misfit of the second distinct proposal over the first's.
    let vote_margin = match (chosen.first(), chosen.get(1)) {
        (Some(a), Some(b)) if a.1.misfit_px.is_finite() => b.1.misfit_px / a.1.misfit_px.max(1e-9),
        _ => f64::NAN,
    };
    // Each distinct proposal is refined coarse-to-fine by rescoring nearby skylines (no
    // solve); the best few refined hypotheses get one coarse solve each, and only the best
    // of those are polished.
    let mut refined: Vec<(usize, Proposal, Hypothesis)> = Vec::new();
    let mut refine_stacks = 0;
    for (rank, pr) in chosen {
        let cell = index.cells[pr.cell];
        let h0 = Hypothesis {
            lon: cell.lon,
            lat: cell.lat,
            ground: cell.ground,
            agl: index.heights_agl[pr.height],
            offsets: [pr.candidate.yaw_deg, pr.candidate.pitch_deg, pr.roll_deg],
            misfit_px: pr.misfit_px,
        };
        let (h, n) = if opts.refine {
            refine_local(input.terrain, prior, input.skyline, h0, index.spacing_m)
        } else {
            (h0, 0)
        };
        refine_stacks += n;
        refined.push((rank, pr, h));
    }
    refined.sort_by(|a, b| a.2.misfit_px.total_cmp(&b.2.misfit_px));
    let refine_ms = t.elapsed().as_secs_f64() * 1e3;
    let mut verified: Vec<(Verified, Fit)> = Vec::new();
    for &(rank, pr, h) in refined.iter().take(opts.solves) {
        let o = prior.orientation;
        let cam = prior.with_pose(
            LonLatAlt::new(h.lon, h.lat, h.ground + h.agl),
            Orientation::new(
                (o.yaw + h.offsets[0]).rem_euclid(360.0),
                o.pitch + h.offsets[1],
                o.roll + h.offsets[2],
            ),
        );
        let site = Site {
            horizontal_m: Some(if opts.refine {
                index.spacing_m / REFINE_RATIO.powi(REFINE_LEVELS as i32)
            } else {
                index.spacing_m
            }),
            ..site_at(cam.position, h.ground, h.agl)
        };
        let fit = run(&site, &start(cam), COARSE_FACTOR);
        verified.push((
            Verified {
                en_m: [0.0; 2],
                agl_m: 0.0,
                yaw_deg: 0.0,
                score_px: fit.score,
                votes: pr.candidate.votes,
                misfit_px: h.misfit_px,
                rank,
            },
            fit,
        ));
    }
    verified.sort_by(|a, b| a.0.score_px.total_cmp(&b.0.score_px));
    let best_first = verified.first().map_or(f64::INFINITY, |v| v.0.score_px);
    for (i, (v, fit)) in verified.iter_mut().enumerate() {
        if i < POLISH_CANDIDATES && v.score_px <= best_first + POLISH_MARGIN_PX {
            *fit = polish(fit.clone(), COARSE_FACTOR, &mut run);
        }
        v.en_m = en(fit.solved.camera.position);
        v.agl_m = fit.agl;
        v.yaw_deg = fit.solved.camera.orientation.yaw;
        v.score_px = fit.score;
    }
    verified.sort_by(|a, b| a.0.score_px.total_cmp(&b.0.score_px));
    let Some((_, best)) = verified.first().cloned() else {
        // No votes at all: fall back to a plain fit at the prior.
        let ground = input.terrain.elevation(p.lon, p.lat).unwrap_or(0.0);
        let fit = fit_site(
            input,
            &site_at(p, ground, crate::altitude::HEIGHT_LADDER_M[0]),
            None,
            1.0,
        );
        return Ok(VoteResult {
            agl_m: fit.agl,
            score_px: fit.score,
            solved: fit.solved,
            vote_margin,
            verified: Vec::new(),
            index_ms: index.build_ms,
            query_ms,
            verify_ms: t.elapsed().as_secs_f64() * 1e3,
            fits: fits + 1,
            refine_stacks,
            refine_ms,
        });
    };
    let first = run(
        &site_at(best.solved.camera.position, best.ground, best.agl),
        &best.solved,
        1.0,
    );
    let best = polish(first, 1.0, &mut run);
    Ok(VoteResult {
        agl_m: best.agl,
        score_px: best.score,
        solved: best.solved,
        vote_margin,
        verified: verified.into_iter().map(|(v, _)| v).collect(),
        index_ms: index.build_ms,
        query_ms,
        verify_ms: t.elapsed().as_secs_f64() * 1e3,
        fits,
        refine_stacks,
        refine_ms,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::horizon::Panorama;
    use terrain::synthetic::terrain_from_fn;

    fn hills() -> Terrain {
        terrain_from_fn(
            |lon, lat| {
                (1500.0
                    + 600.0 * ((lon - 8.0) * 40.0).sin() * ((lat - 46.0) * 55.0).cos()
                    + 300.0 * ((lon - 8.0) * 130.0 + 1.0).cos())
                .max(900.0) as f32
            },
            13,
        )
    }

    #[test]
    fn stack_matches_panorama_at_each_height() {
        let t = hills();
        let (lon, lat) = (8.01, 46.01);
        let heights = [1.6, 50.0, 800.0];
        let opts = StackOptions {
            bins: 360,
            rel_step: 0.003,
            ..StackOptions::default()
        };
        let st = render_stack(&t, lon, lat, 0.13, &heights, &opts).unwrap();
        for (k, h) in heights.iter().enumerate() {
            let pano = Panorama::render(
                &t,
                LonLatAlt::new(lon, lat, st.ground + h),
                0.13,
                &HorizonOptions {
                    bins: 360,
                    ..HorizonOptions::default().reach_for_height(*h)
                },
            );
            let mut worst = 0f64;
            for i in 0..360 {
                let a = pano.skyline_el(pano.bin_azimuth(i)).unwrap();
                worst = worst.max((a - st.el[k][i]).abs());
            }
            assert!(worst < 0.05f64.to_radians(), "height {h}: {}", worst.to_degrees());
        }
    }

    #[test]
    fn hex_grid_has_centre_first() {
        let g = hex_grid(1000.0, 3);
        assert_eq!(g.len(), 37);
        assert_eq!(g[0], [0.0, 0.0]);
        assert!(g.iter().all(|p| p[0].hypot(p[1]) <= 1000.0 + 1e-9));
    }
}
