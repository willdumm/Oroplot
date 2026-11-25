//! `lake-search`: location search with a lake-region score (monoplot::lake_region) on
//! GeoPose3K cases, docs/experiments/autocp3.md. Aggregate numbers only (GeoPose3K licence).
//!
//! Per case: the perturbed start of `autocp-probe` (truth moved 40–400 m, yaw re-fitted to
//! the skyline), a hex grid of positions within `--search-m` of it (camera at eye height
//! above the DEM), an orientation fit at each, then a pattern search from the best places.
//! Variants differ only in the cost: skyline, lake region, or both, and in the water mask:
//! `lab` = GeoPose3K's label map (rendered from its DEM and true pose: circular), `labN` =
//! the same warped by smooth random displacements of N px sd (1024 px width), `seg` =
//! predicted from the photo (`--seg-dir`, no truth). A `m:` prefix drops the skyline term,
//! a `+h` suffix frees the height, `+l` the lake level (a nuisance offset of the lake term).

use crate::autocp_probe::perturbed_start;
use crate::bench_pose::{self, gp_ground_case, score_camera, Case, CtrlPlace, GpPoints};
use crate::common::Res;
use crate::geopose3k::{gt_camera, Sample, SplitMix, GEOPOSE3K};
use crate::lake_probe::{lake_view, water_mask};
use clap::Args as ClapArgs;
use geo_util::{EnuFrame, LonLatAlt};
use monoplot::horizon::{camera_sector, HorizonOptions, Panorama};
use monoplot::lake_region::{
    fit_orientation, iou, ranged_deviance, region_deviance, render_mask, render_mask_ranges, sky_deviance, LakeMap, LakeMapOptions, LakeSigma, Observed,
    SkySigma, REF_WIDTH,
};
use monoplot::{Camera, PoseSigma};
use nalgebra::Vector3;
use std::cell::Cell;
use std::collections::HashMap;
use std::fmt::Write as _;
use std::io::Write as _;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::Instant;
use terrain::Terrain;

#[derive(ClapArgs, Debug)]
pub struct Args {
    #[command(flatten)]
    pub bench: bench_pose::Args,
    /// GeoPose3K ids, one per line (bypasses --suite/--n/--split).
    #[arg(long)]
    pub ids: PathBuf,
    /// Predicted water probabilities, `<id>.f32` (u32 w, u32 h, f32 row-major).
    #[arg(long)]
    pub seg_dir: Option<PathBuf>,
    #[arg(long, value_delimiter = ',', default_value = "sky,lab,m:lab,lab6")]
    pub variants: Vec<String>,
    #[arg(long, default_value_t = 500.0)]
    pub search_m: f64,
    #[arg(long, default_value_t = 75.0)]
    pub grid_m: f64,
    #[arg(long, default_value_t = 3)]
    pub seeds: usize,
    /// Camera-above-lake height error (m) of the lake term.
    #[arg(long, default_value_t = 0.0)]
    pub height_m: f64,
    /// Water probability threshold of `seg`.
    #[arg(long, default_value_t = 0.5)]
    pub seg_thr: f32,
    #[arg(long, default_value_t = LakeSigma::default().shore_px)]
    pub shore_px: f64,
    #[arg(long, default_value_t = LakeSigma::default().corr_px)]
    pub corr_px: f64,
    #[arg(long)]
    pub csv: PathBuf,
    /// Only the masks at the true pose (IoU, shore deviance): no search.
    #[arg(long)]
    pub masks_only: bool,
    /// Instead of searching: what limits the mask at the true pose (camera height, label
    /// class, flatness tolerance), one CSV row per combination.
    #[arg(long)]
    pub diagnose: bool,
    /// Instead of searching: the cost at the truth and on rings around it (orientation
    /// re-fitted; best of three heights for `+h`). The model is only usable if the truth wins.
    #[arg(long)]
    pub ring: bool,
    /// The lake panorama ignores terrain nearer than this (m): the DEM's foreground is
    /// unreliable and can hide a whole lake.
    #[arg(long, default_value_t = 150.0)]
    pub lake_min_dist: f64,
    /// Instead of searching: cost against height near the true position, position free.
    #[arg(long)]
    pub height_scan: bool,
}

const COLS: usize = 160;
const COARSE: usize = 80;
/// Lattice of the position search (m) and its refinement steps (lattice units).
const LATTICE_M: f64 = 5.0;
const STEPS: [i32; 4] = [8, 4, 2, 1];
/// Heights above ground (m) of the `+h` variants.
const AGLS: [f64; 11] = [1.6, 3.0, 6.0, 10.0, 16.0, 25.0, 40.0, 60.0, 90.0, 140.0, 200.0];
/// Lake-level offsets (m, applied to the lake term's panorama) of the `+l` variants, and
/// their prior standard deviation.
const LEVELS: [f64; 4] = [0.0, -5.0, 5.0, 10.0];
const LEVEL_SD: f64 = 5.5;
/// Less water than this fraction of the image: the lake term is off.
const MIN_WATER: f64 = 0.002;

/// Share of `true` pixels of each cell ≥ ½.
fn shrink(m: &[bool], w: usize, h: usize, cols: usize, rows: usize) -> Vec<bool> {
    let (mut hit, mut n) = (vec![0u32; cols * rows], vec![0u32; cols * rows]);
    for y in 0..h {
        for x in 0..w {
            let k = (y * rows / h) * cols + x * cols / w;
            n[k] += 1;
            hit[k] += m[y * w + x] as u32;
        }
    }
    hit.iter().zip(&n).map(|(a, b)| 2 * a >= *b && *a > 0).collect()
}

/// The mask displaced by a smooth random field: in each axis a sum of six sinusoids with
/// wavelengths 80–600 px (1024 px width) and total standard deviation `sd` px.
fn warp(m: &[bool], w: usize, h: usize, sd: f64, seed: &str) -> Vec<bool> {
    let mut r = SplitMix::new(seed);
    let s = w as f64 / REF_WIDTH;
    let waves: Vec<[f64; 4]> = (0..12)
        .map(|_| {
            let wl = 80.0 * 7.5f64.powf(r.unit()) * s;
            let (dir, ph) = (std::f64::consts::TAU * r.unit(), std::f64::consts::TAU * r.unit());
            let k = std::f64::consts::TAU / wl;
            [k * dir.cos(), k * dir.sin(), ph, 0.0]
        })
        .collect();
    let amp = sd * s * (2.0f64 / 6.0).sqrt();
    let disp = |x: f64, y: f64, q: &[[f64; 4]]| amp * q.iter().map(|v| (v[0] * x + v[1] * y + v[2]).sin()).sum::<f64>();
    (0..w * h)
        .map(|k| {
            let (x, y) = ((k % w) as f64, (k / w) as f64);
            let xx = (x + disp(x, y, &waves[..6])).round().clamp(0.0, w as f64 - 1.0) as usize;
            let yy = (y + disp(x, y, &waves[6..])).round().clamp(0.0, h as f64 - 1.0) as usize;
            m[yy * w + xx]
        })
        .collect()
}

fn read_f32(path: &std::path::Path, w: usize, h: usize, thr: f32) -> Res<Vec<bool>> {
    let b = std::fs::read(path)?;
    let u = |k: usize| u32::from_le_bytes(b[4 * k..4 * k + 4].try_into().unwrap());
    let (sw, sh) = (u(0) as usize, u(1) as usize);
    Ok((0..w * h)
        .map(|k| {
            let (x, y) = ((k % w) * sw / w, (k / w) * sh / h);
            f32::from_bits(u(2 + y * sw + x)) > thr
        })
        .collect())
}

struct Masks {
    fine: Observed,
    coarse: Observed,
}

struct Variant<'a> {
    name: &'a str,
    sky: bool,
    free_h: bool,
    free_l: bool,
    mask: Option<Rc<Masks>>,
    sigma: LakeSigma,
    /// Bound of the lake term (`~B`): J = B d / (B + d), so it can never outvote the skyline by more than B.
    bound: f64,
}

/// Splits `kind[@sigma][~bound]`; without `@`, the command-line sigma; without `~`, unbounded.
fn parse_kind(s: &str, d: LakeSigma) -> Res<(&str, LakeSigma, f64)> {
    let (s, bound) = match s.split_once('~') {
        Some((a, b)) => (a, b.parse()?),
        None => (s, f64::INFINITY),
    };
    let (kind, sigma) = match s.split_once('@') {
        Some((a, b)) => (a, LakeSigma { shore_px: b.parse()?, corr_px: 60.0, cap_px: 100.0, height_m: d.height_m }),
        None => (s, d),
    };
    Ok((kind, sigma, bound))
}

fn bounded(d: f64, bound: f64) -> f64 {
    if bound.is_finite() { bound * d / (bound + d) } else { d }
}

/// The panoramas of a place: the skyline's, and the lake term's at each level offset (the
/// first is zero).
struct View {
    pos: LonLatAlt,
    sky: Panorama,
    lake: Vec<(f64, Panorama)>,
    /// Level in use (index into `lake`); `None`: the best one.
    level: Cell<Option<usize>>,
}

impl View {
    fn at(terrain: &Terrain, cam: &Camera, o: HorizonOptions, levels: &[f64], lake_min_dist: f64) -> Self {
        let pos = cam.position;
        let lake = levels
            .iter()
            .map(|dz| {
                let q = LonLatAlt::new(pos.lon, pos.lat, pos.alt + dz);
                let o = HorizonOptions { min_dist: lake_min_dist, max_dist: 30_000.0, bins: 1800, rel_step: 0.005, ..o };
                (*dz, Panorama::render(terrain, q, cam.refraction_k, &o))
            })
            .collect();
        View { pos, sky: Panorama::render(terrain, pos, cam.refraction_k, &o), lake, level: Cell::new(None) }
    }
}

struct Ctx<'a> {
    levels: &'a [f64],
    lake_min_dist: f64,
    c: &'a Case,
    terrain: &'a Terrain,
    lakes: LakeMap,
    start: Camera,
    frame: EnuFrame,
    cache: HashMap<(i32, i32, usize), Option<Rc<View>>>,
    renders: usize,
}

impl Ctx<'_> {
    fn pano(&mut self, k: (i32, i32, usize)) -> Option<Rc<View>> {
        if let Some(p) = self.cache.get(&k) {
            return p.clone();
        }
        if self.cache.len() > 350 {
            self.cache.clear();
        }
        self.renders += 1;
        let q = self
            .frame
            .enu_to_geodetic(&Vector3::new(k.0 as f64 * LATTICE_M, k.1 as f64 * LATTICE_M, 0.0));
        let p = self.terrain.elevation(q.lon, q.lat).map(|g| {
            let pos = LonLatAlt::new(q.lon, q.lat, g + AGLS[k.2]);
            let cam = self.start.with_pose(pos, self.start.orientation);
            let o = HorizonOptions { sector: camera_sector(&cam, 10f64.to_radians()), ..HorizonOptions::default() };
            Rc::new(View::at(self.terrain, &cam, o, self.levels, self.lake_min_dist))
        });
        self.cache.insert(k, p.clone());
        p
    }

    /// The variant's cost of a camera (plus weak orientation priors around the start).
    fn cost(&self, cam: &Camera, view: &View, v: &Variant, fine: bool) -> f64 {
        let s = PoseSigma::default();
        let (o, p) = (cam.orientation, self.start.orientation);
        let dy = monoplot_wrap(o.yaw - p.yaw) / s.yaw_deg;
        let mut j = dy * dy + ((o.pitch - p.pitch) / s.pitch_deg).powi(2) + ((o.roll - p.roll) / s.roll_deg).powi(2);
        if v.sky {
            j += sky_deviance(cam, &view.sky, &self.c.problem.skyline, &SkySigma::default());
        }
        if let Some(m) = &v.mask {
            let m = if fine { &m.fine } else { &m.coarse };
            let f = cam.intrinsics.fy * REF_WIDTH / cam.width as f64;
            let levels = match view.level.get() {
                _ if !v.free_l => &view.lake[..1],
                Some(k) => &view.lake[k..=k],
                None => &view.lake[..],
            };
            let d = levels.iter().map(|(dz, p)| {
                let (r, ranges) = render_mask_ranges(cam, p, &self.lakes, m.cols, m.rows);
                ranged_deviance(m, &r, Some((&ranges, f)), &v.sigma) + (dz / LEVEL_SD).powi(2)
            });
            j += bounded(d.fold(f64::INFINITY, f64::min), v.bound);
        }
        j
    }

    /// Best orientation of `v` at a lattice place; `from` is a camera with a close orientation
    /// (`None`: the start, scanning yaw).
    fn fit(&mut self, k: (i32, i32, usize), v: &Variant, from: Option<&Camera>, fine: bool) -> Option<(Camera, f64)> {
        let p = self.pano(k)?;
        let cam = self.start.with_pose(p.pos, from.unwrap_or(&self.start).orientation);
        let scan: Vec<f64> = if from.is_none() { (-16..=16).map(|i| i as f64 * 0.5).collect() } else { vec![0.0] };
        let sky = Variant { name: "sky", sky: true, free_h: false, free_l: false, mask: None, sigma: v.sigma, bound: f64::INFINITY };
        let (cam, step, iters) = if v.sky {
            // The skyline is cheap: fit it first, then the joint cost from there.
            let (q, j) = fit_orientation(&cam, &scan, [0.5, 0.3, 0.3], 60, &|q| self.cost(q, &p, &sky, false));
            if v.mask.is_none() {
                return Some((q, j));
            }
            (q, [0.15, 0.1, 0.1], if fine { 30 } else { 15 })
        } else if from.is_none() {
            let yaws: Vec<f64> = (-8..=8).map(|i| i as f64).collect();
            let (q, _) = fit_orientation(&cam, &yaws, [0.5, 0.4, 0.4], 25, &|q| self.cost(q, &p, v, false));
            (q, [0.3, 0.2, 0.2], 10)
        } else {
            (cam, [0.4, 0.2, 0.2], 35)
        };
        Some(self.fit_at(&cam, &p, v, step, iters, fine))
    }

    /// Orientation fit at a place; a free lake level is picked before it and once more after.
    fn fit_at(&self, cam: &Camera, view: &View, v: &Variant, step: [f64; 3], iters: usize, fine: bool) -> (Camera, f64) {
        let cost = |q: &Camera| self.cost(q, view, v, fine);
        if !v.free_l {
            return fit_orientation(cam, &[0.0], step, iters, &cost);
        }
        let mut best = (cam.clone(), f64::INFINITY);
        for n in [iters, iters / 2] {
            let pick = (0..view.lake.len())
                .min_by(|a, b| {
                    let j = |k: usize| {
                        view.level.set(Some(k));
                        cost(&best.0)
                    };
                    j(*a).total_cmp(&j(*b))
                })
                .unwrap();
            view.level.set(Some(pick));
            best = fit_orientation(&best.0, &[0.0], step, n, &cost);
        }
        view.level.set(None);
        best
    }

    fn search(&mut self, v: &Variant, grid: &[((i32, i32), f64, Camera)], seeds: usize) -> Option<(Camera, f64)> {
        let mut order: Vec<usize> = (0..grid.len()).collect();
        order.sort_by(|a, b| grid[*a].1.total_cmp(&grid[*b].1));
        let mut best: Option<(Camera, f64)> = None;
        let mut take = Vec::new();
        for i in order {
            // Seeds at least two grid steps apart.
            let far = |j: &usize| {
                let (a, b) = (grid[i].0, grid[*j].0);
                (a.0 - b.0).pow(2) + (a.1 - b.1).pow(2) > 18 * 18
            };
            if take.iter().all(far) {
                take.push(i);
            }
            if take.len() == seeds {
                break;
            }
        }
        for i in take {
            let z0 = if v.free_h { 2 } else { 0 };
            let mut k = (grid[i].0 .0, grid[i].0 .1, z0);
            let Some(mut cur) = self.fit(k, v, Some(&grid[i].2), true) else { continue };
            for st in STEPS {
                for _ in 0..8 {
                    let mut moves: Vec<(i32, i32, i32)> =
                        [(1, 0), (-1, 0), (0, 1), (0, -1)].iter().map(|(a, b)| (a * st, b * st, 0)).collect();
                    if v.free_h {
                        moves.extend([(0, 0, 1), (0, 0, -1)]);
                    }
                    let mut moved = false;
                    for (dx, dy, dz) in moves {
                        let z = k.2 as i32 + dz;
                        if z < 0 || z as usize >= AGLS.len() {
                            continue;
                        }
                        let q = (k.0 + dx, k.1 + dy, z as usize);
                        if let Some(f) = self.fit(q, v, Some(&cur.0), true) {
                            if f.1 < cur.1 - 1e-6 {
                                (cur, k, moved) = (f, q, true);
                                break;
                            }
                        }
                    }
                    if !moved {
                        break;
                    }
                }
            }
            if best.as_ref().is_none_or(|b| cur.1 < b.1) {
                best = Some(cur);
            }
        }
        best
    }
}

fn monoplot_wrap(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

/// Displacement (px, 1024 wide) of `ren` from `obs`: the rms shore displacement the XOR area
/// implies, `sqrt(2 Σ_XOR distance / shore length)`.
fn shore_rms(obs: &Observed, ren: &[bool]) -> f64 {
    let dev = region_deviance(obs, ren, &LakeSigma { shore_px: 1.0, corr_px: 1.0, cap_px: 200.0, height_m: 0.0 });
    (dev / obs.shore_len().max(1.0)).sqrt()
}

/// `--diagnose`: masks at the true pose under each combination of camera height, flatness
/// tolerance and label class. Uses the truth throughout.
fn diagnose(a: &Args, terrain: &Terrain, ids: &str) -> Res<()> {
    let mut csv = std::fs::OpenOptions::new().create(true).append(true).open(&a.csv)?;
    if csv.metadata()?.len() == 0 {
        writeln!(csv, "id,water,lakefrac,cam_above_m,med_dist_m,dalt_m,pose,tol,label,iou,missed,false,rms")?;
    }
    for id in ids.lines().map(str::trim).filter(|l| !l.is_empty()) {
        let dir = a.bench.data.join(id);
        let Ok(c) = gp_ground_case(&dir, terrain, 1500.0, None, 0, (GpPoints::Gt, CtrlPlace::Mixed)) else { continue };
        let s = Sample::load(&dir)?;
        let (w, h) = (s.depth.width, s.depth.height);
        let label = water_mask(&dir, w, h)?;
        let v = lake_view(&dir, terrain)?;
        let gp = gt_camera(&s.info.pose, &GEOPOSE3K, w, h);
        let t = &c.truth.camera;
        let rows = (COLS * h).div_ceil(w);
        let head = format!(
            "{id},{:.4},{:.3},{:.1},{:.0},{:.2}",
            v.water_px as f64 / (w * h) as f64,
            v.lake_px as f64 / v.water_px.max(1) as f64,
            v.cam_above_m,
            v.med_dist_m,
            gp.position.alt - t.position.alt
        );
        let obs: Vec<(&str, Observed)> = [("water", &label), ("lake", &v.lake)]
            .map(|(n, m)| (n, Observed::new(shrink(m, w, h, COLS, rows), COLS, rows)))
            .into();
        let at = |dz: f64| {
            let mut p = t.position;
            p.alt += dz;
            t.with_pose(p, t.orientation)
        };
        let mut cams = vec![("dem".to_string(), at(0.0)), ("gp".to_string(), gp.clone())];
        cams.extend([-3.0, -1.0, 2.0, 4.0, 7.0, 12.0, 20.0].map(|d| (format!("{d:+}"), at(d))));
        // Where each label lake pixel's world point (GeoPose3K depth, our DEM's height) lands in
        // the camera: vertical displacement (px, 1024 wide), and whether our panorama hides it.
        let mut res = std::fs::OpenOptions::new().create(true).append(true).open(a.csv.with_extension("res.csv"))?;
        for (n, q) in &cams[..2] {
            let p = Panorama::render(terrain, q.position, q.refraction_k, &HorizonOptions::for_camera(q));
            let (mut dv, mut hidden, mut dd) = (Vec::new(), 0, Vec::new());
            for k in (0..w * h).step_by(7).filter(|k| v.lake[*k]) {
                let (x, y) = ((k % w) as f64 + 0.5, (k / w) as f64 + 0.5);
                let g = gp.frame().enu_to_geodetic(&(gp.pixel_to_enu_dir([x, y]) * s.depth.at(k % w, k / w) as f64));
                let Some(z) = terrain.elevation(g.lon, g.lat) else { continue };
                let e = q.frame().geodetic_to_enu(LonLatAlt::new(g.lon, g.lat, z));
                let Some(u) = q.project(LonLatAlt::new(g.lon, g.lat, z)) else { continue };
                dv.push((u[1] - y) * REF_WIDTH / w as f64);
                dd.push(z - g.alt);
                let d = e.x.hypot(e.y);
                let b = ((e.x.atan2(e.y).rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU * p.bins as f64).round()
                    as usize) % p.bins;
                // Hidden if a terrain step nearer than 97 % of the distance reaches above it.
                let pr = p.profile(b);
                let el = monoplot::camera::az_el(&e).1;
                let m = pr.iter().take_while(|s| (s.d as f64) < 0.97 * d).map(|s| s.el as f64).fold(-9.0, f64::max);
                hidden += (m > el + 5e-4) as usize;
            }
            dv.sort_by(f64::total_cmp);
            dd.sort_by(f64::total_cmp);
            let pc = |v: &[f64], q: f64| v.get((v.len() as f64 * q) as usize).copied().unwrap_or(f64::NAN);
            writeln!(
                res,
                "{head},{n},{},{:.2},{:.2},{:.2},{:.3},{:.2}",
                dv.len(), pc(&dv, 0.1), pc(&dv, 0.5), pc(&dv, 0.9), hidden as f64 / dv.len().max(1) as f64, pc(&dd, 0.5)
            )?;
        }
        let panos: Vec<Panorama> = cams
            .iter()
            .map(|(_, q)| Panorama::render(terrain, q.position, q.refraction_k, &HorizonOptions::for_camera(q)))
            .collect();
        for tol in [0.25, 0.5, 1.0] {
            let map = LakeMap::build(terrain, t.position, &LakeMapOptions { flat_tol_m: tol, ..Default::default() });
            let mut masks: Vec<(String, Vec<bool>)> = Vec::new();
            // GeoPose3K's own depth, looked up in the lake map: no rendering of ours involved.
            let depth: Vec<bool> = (0..w * h)
                .map(|k| {
                    let d = s.depth.at(k % w, k / w);
                    d.is_finite() && d > 0.0 && d < 24_900.0 && {
                        let dir = gp.pixel_to_enu_dir([(k % w) as f64 + 0.5, (k / w) as f64 + 0.5]);
                        let p = gp.frame().enu_to_geodetic(&(dir * d as f64));
                        map.is_lake(p.lon, p.lat)
                    }
                })
                .collect();
            masks.push(("depth".into(), shrink(&depth, w, h, COLS, rows)));
            for ((n, q), p) in cams.iter().zip(&panos) {
                masks.push((n.clone(), render_mask(q, p, &map, COLS, rows)));
            }
            for (n, m) in &masks {
                for (l, o) in &obs {
                    let (mut miss, mut fal, mut no, mut nr) = (0, 0, 0, 0);
                    for (x, y) in o.mask.iter().zip(m) {
                        no += *x as usize;
                        nr += *y as usize;
                        miss += (*x && !*y) as usize;
                        fal += (*y && !*x) as usize;
                    }
                    let f = |a: usize, b: usize| a as f64 / b.max(1) as f64;
                    let (i, r) = (iou(&o.mask, m), shore_rms(o, m));
                    writeln!(csv, "{head},{n},{tol},{l},{i:.3},{:.3},{:.3},{r:.2}", f(miss, no), f(fal, nr))?;
                }
            }
        }
        csv.flush()?;
    }
    Ok(())
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.bench.terrain.load()?;
    if a.diagnose {
        return diagnose(&a, &terrain, &std::fs::read_to_string(&a.ids)?);
    }
    std::fs::create_dir_all(a.csv.parent().unwrap())?;
    let mut csv = std::fs::OpenOptions::new().create(true).append(true).open(&a.csv)?;
    if csv.metadata()?.len() == 0 {
        writeln!(
            csv,
            "id,heldout,variant,water,lakes,start_h_m,h_m,dh_m,yaw_deg,agl_m,success,j,j_truth,iou,iou_truth,\
             renders,s"
        )?;
    }
    // Resumable: ids already in the CSV are skipped.
    let done: std::collections::HashSet<String> = std::fs::read_to_string(&a.csv)?
        .lines()
        .skip(1)
        .filter_map(|l| l.split(',').next().map(str::to_owned))
        .collect();
    let ids = std::fs::read_to_string(&a.ids)?;
    for id in ids.lines().map(str::trim).filter(|l| !l.is_empty() && !done.contains(*l)) {
        let mut text = String::new();
        let dir = a.bench.data.join(id);
        let c = match gp_ground_case(&dir, &terrain, 1500.0, None, 0, (GpPoints::Gt, CtrlPlace::Mixed)) {
            Ok(c) => c,
            Err(e) => {
                eprintln!("{id}: {e}");
                continue;
            }
        };
        let s = Sample::load(&dir)?;
        let (w, h) = (s.depth.width, s.depth.height);
        debug_assert_eq!(gt_camera(&s.info.pose, &GEOPOSE3K, w, h).width as usize, w);
        let label = water_mask(&dir, w, h)?;
        let lake_only = lake_view(&dir, &terrain)?.lake;
        let Some((start, _)) = perturbed_start(&c, &terrain) else { continue };
        let lakes = LakeMap::build(&terrain, start.position, &LakeMapOptions::default());
        let (rows, crows) = ((COLS * h).div_ceil(w), (COARSE * h).div_ceil(w));
        let masks = |m: &[bool]| {
            Rc::new(Masks {
                fine: Observed::new(shrink(m, w, h, COLS, rows), COLS, rows),
                coarse: Observed::new(shrink(m, w, h, COARSE, crows), COARSE, crows),
            })
        };
        let mask_of = |kind: &str| -> Res<Rc<Masks>> {
            Ok(match kind {
                "lab" => masks(&label),
                "seg" => masks(&read_f32(
                    &a.seg_dir.as_ref().ok_or("seg variants need --seg-dir")?.join(format!("{id}.f32")),
                    w,
                    h,
                    a.seg_thr,
                )?),
                // The label's DEM-flat pixels only (no rivers).
                "lake" => masks(&lake_only),
                k => {
                    let sd: f64 = k.strip_prefix("lab").ok_or("unknown variant")?.parse()?;
                    masks(&warp(&label, w, h, sd, &format!("warp-{id}")))
                }
            })
        };
        let mut variants = Vec::new();
        for name in &a.variants {
            let free_h = name.ends_with("+h");
            let free_l = name.ends_with("+l");
            let base = name.trim_end_matches("+h").trim_end_matches("+l");
            let sky = !base.starts_with("m:");
            let dflt = LakeSigma { shore_px: a.shore_px, corr_px: a.corr_px, height_m: a.height_m, ..LakeSigma::default() };
            let (kind, sigma, bound) = parse_kind(base.trim_start_matches("m:"), dflt)?;
            // A free level leaves only the DEM's own error (1 m).
            let sigma = if free_l { LakeSigma { height_m: 1.0, ..sigma } } else { sigma };
            let mask = if kind == "sky" { None } else { Some(mask_of(kind)?) };
            // No water: the lake term is off; a mask-only variant has nothing to score.
            let off = mask.as_ref().is_some_and(|m: &Rc<Masks>| m.fine.fraction() < MIN_WATER);
            if off && !sky {
                continue;
            }
            variants.push(Variant { name, sky, free_h, free_l, mask, sigma, bound });
        }
        let levels = if variants.iter().any(|v| v.free_l) { &LEVELS[..] } else { &LEVELS[..1] };
        let t = &c.truth.camera;
        let mut x = Ctx {
            levels,
            lake_min_dist: a.lake_min_dist,
            frame: EnuFrame::new(LonLatAlt::new(start.position.lon, start.position.lat, 0.0)),
            c: &c,
            terrain: &terrain,
            lakes,
            start: start.clone(),
            cache: HashMap::new(),
            renders: 0,
        };
        let tp = View::at(&terrain, t, HorizonOptions::for_camera(t), levels, a.lake_min_dist);
        let at_truth: Vec<(f64, f64)> = variants
            .iter()
            .map(|v| {
                let (q, j) = x.fit_at(t, &tp, v, [0.1, 0.1, 0.1], 60, true);
                let i = v.mask.as_ref().map_or(f64::NAN, |m| {
                    iou(&m.fine.mask, &render_mask(&q, &tp.lake[0].1, &x.lakes, COLS, rows))
                });
                (j, i)
            })
            .collect();
        if a.ring {
            let e = x.frame.geodetic_to_enu(LonLatAlt::new(t.position.lon, t.position.lat, 0.0));
            for (v, at) in variants.iter().zip(&at_truth) {
                let zs: &[usize] = if v.free_h { &[0, 2, 4] } else { &[0] };
                for (r, n) in [(0.0, 1), (30.0, 6), (100.0, 6), (300.0, 6)] {
                    for d in 0..n {
                        let th = std::f64::consts::TAU * d as f64 / n as f64;
                        let k = [e.x + r * th.sin(), e.y + r * th.cos()].map(|v| (v / LATTICE_M).round() as i32);
                        let Some((z, j)) = zs
                            .iter()
                            .filter_map(|z| Some((*z, x.fit((k[0], k[1], *z), v, Some(t), false)?.1)))
                            .min_by(|p, q| p.1.total_cmp(&q.1))
                        else {
                            continue;
                        };
                        let w = v.mask.as_ref().map_or(0.0, |m| m.fine.fraction());
                        writeln!(text, "{id},{},{},{w:.5},{r},{d},{j:.2},{},{:.3}", c.heldout, v.name, AGLS[z], at.1)?;
                    }
                }
            }
            csv.write_all(text.as_bytes())?;
            csv.flush()?;
            continue;
        }
        let start_h = score_camera(&c, &start, &terrain).horizontal_m;
        let head = |v: &Variant, x: &Ctx| {
            format!(
                "{id},{},{},{:.5},{},{start_h:.1}",
                c.heldout,
                v.name,
                v.mask.as_ref().map_or(0.0, |m| m.fine.fraction()),
                x.lakes.lakes
            )
        };
        if a.masks_only {
            for (v, jt) in variants.iter().zip(&at_truth) {
                // IoU and lake term at the true pose, and its IoU with the label mask.
                let lab = mask_of("lab")?;
                let m = v.mask.as_ref().map_or(f64::NAN, |m| iou(&m.fine.mask, &lab.fine.mask));
                let raw = v.mask.as_ref().map_or((f64::NAN, f64::NAN), |m| {
                    let r = render_mask(t, &tp.lake[0].1, &x.lakes, COLS, rows);
                    (iou(&m.fine.mask, &r), region_deviance(&m.fine, &r, &v.sigma))
                });
                writeln!(text, "{},,,,,,{:.2},{:.2},{m:.3},{:.3},,", head(v, &x), raw.1, jt.0, raw.0)?;
            }
        } else if a.height_scan {
            // Position free (pattern search from the truth), height fixed at each rung.
            let e = x.frame.geodetic_to_enu(LonLatAlt::new(t.position.lon, t.position.lat, 0.0));
            let k0 = ((e.x / LATTICE_M).round() as i32, (e.y / LATTICE_M).round() as i32);
            for v in &variants {
                for z in [0, 2, 3, 4, 5, 6, 7] {
                    let mut k = (k0.0, k0.1, z);
                    let Some(mut cur) = x.fit(k, v, Some(t), true) else { continue };
                    for st in [6, 3, 1] {
                        for _ in 0..10 {
                            let mut moved = false;
                            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                                let q = (k.0 + dx * st, k.1 + dy * st, z);
                                if let Some(f) = x.fit(q, v, Some(&cur.0), true) {
                                    if f.1 < cur.1 - 1e-6 {
                                        (cur, k, moved) = (f, q, true);
                                        break;
                                    }
                                }
                            }
                            if !moved {
                                break;
                            }
                        }
                    }
                    let r = score_camera(&c, &cur.0, &terrain);
                    writeln!(
                        text,
                        "{},{:.1},{:.2},{:.3},{:.1},,{:.2},,,,{},",
                        head(v, &x), r.horizontal_m, r.height_m, r.yaw_deg, AGLS[z], cur.1, x.renders
                    )?;
                }
            }
        } else {
            // One grid for every variant (the panoramas are shared).
            let g = (a.grid_m / LATTICE_M).round() as i32;
            let n = (a.search_m / a.grid_m).ceil() as i32 + 1;
            let mut places = Vec::new();
            for j in -n..=n {
                for i in -n - j.abs()..=n + j.abs() {
                    let k = (i * g + j.rem_euclid(2) * g / 2, (j as f64 * g as f64 * 0.866).round() as i32);
                    if ((k.0 * k.0 + k.1 * k.1) as f64).sqrt() * LATTICE_M <= a.search_m {
                        places.push(k);
                    }
                }
            }
            let t0 = Instant::now();
            let mut grids: Vec<Vec<((i32, i32), f64, Camera)>> = variants.iter().map(|_| Vec::new()).collect();
            for k in places {
                let mut sky_fit: Option<Camera> = None;
                for (v, g) in variants.iter().zip(&mut grids) {
                    let from = if v.sky { sky_fit.clone() } else { None };
                    if let Some((q, j)) = x.fit((k.0, k.1, 0), v, from.as_ref(), false) {
                        if v.sky && v.mask.is_none() {
                            sky_fit = Some(q.clone());
                        }
                        g.push((k, j, q));
                    }
                }
                x.cache.clear();
            }
            let grid_s = t0.elapsed().as_secs_f64();
            for ((v, g), jt) in variants.iter().zip(&grids).zip(&at_truth) {
                let (t1, r0) = (Instant::now(), x.renders);
                let off = v.mask.as_ref().is_some_and(|m| m.fine.fraction() < MIN_WATER);
                let plain = Variant { name: v.name, sky: true, free_h: v.free_h, free_l: false, mask: None, sigma: v.sigma, bound: v.bound };
                let (v, g) = if off { (&plain, &grids[0]) } else { (v, g) };
                let Some((q, j)) = x.search(v, g, a.seeds) else { continue };
                let r = score_camera(&c, &q, &terrain);
                let i = v.mask.as_ref().map_or(f64::NAN, |m| {
                    let p = Panorama::render(&terrain, q.position, q.refraction_k, &HorizonOptions::for_camera(&q));
                    iou(&m.fine.mask, &render_mask(&q, &p, &x.lakes, COLS, rows))
                });
                writeln!(
                    text,
                    "{},{:.1},{:.2},{:.3},{:.1},{},{j:.2},{:.2},{i:.3},{:.3},{},{:.1}",
                    head(v, &x),
                    r.horizontal_m,
                    r.height_m,
                    r.yaw_deg,
                    r.est_agl_m,
                    r.success(c.truth.agl_m),
                    jt.0,
                    jt.1,
                    x.renders - r0,
                    t1.elapsed().as_secs_f64()
                )?;
            }
            eprintln!("{id}: grid {grid_s:.0} s, renders {}", x.renders);
        }
        csv.write_all(text.as_bytes())?;
        csv.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn variant_syntax_and_bound() {
        let (k, s, b) = parse_kind("lab6@12~25", LakeSigma::default()).unwrap();
        assert_eq!((k, s.shore_px, b), ("lab6", 12.0, 25.0));
        let (k, s, b) = parse_kind("seg", LakeSigma::default()).unwrap();
        assert_eq!((k, s.shore_px, b.is_infinite()), ("seg", LakeSigma::default().shore_px, true));
        assert_eq!(bounded(7.0, f64::INFINITY), 7.0);
        assert!(bounded(1e9, 25.0) <= 25.0 && (bounded(0.1, 25.0) - 0.1).abs() < 1e-3);
        assert!(bounded(5.0, 25.0) < bounded(6.0, 25.0));
    }

    #[test]
    fn warp_moves_the_edge_by_about_its_sd_and_shrink_keeps_area() {
        let (w, h) = (1024, 512);
        let m: Vec<bool> = (0..w * h).map(|k| k / w >= 256).collect();
        let q = warp(&m, w, h, 6.0, "x");
        // Displacement of the edge per column: first water row minus 256.
        let d: Vec<f64> = (0..w)
            .map(|x| (0..h).find(|y| q[y * w + x]).unwrap() as f64 - 256.0)
            .collect();
        let rms = (d.iter().map(|v| v * v).sum::<f64>() / d.len() as f64).sqrt();
        assert!((1.5..15.0).contains(&rms), "{rms}");
        assert_eq!(warp(&m, w, h, 0.0, "x"), m);
        let s = shrink(&m, w, h, 160, 80);
        assert_eq!(s.iter().filter(|v| **v).count(), 160 * 40);
    }
}
