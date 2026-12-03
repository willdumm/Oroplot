//! Optional skyline term for `sfm-register` (`--sky NAME=PATH`).
//!
//! Point heights do not separate a block's pitch and the camera focal from its altitude over
//! terrain seen at a shallow angle: a longer focal and a higher block fit the points about
//! as well. The skyline does. The far skyline fixes rotation and focal, and the parallax
//! between near and far ridges fixes the altitude. This stage refines a DEM-registered
//! pose with, for some frames, residuals between the photo's skyline and the DEM horizon
//! seen from the posed camera, and lets the focal of the block's main camera move under a
//! prior (the lens estimate, `--focal-prior` ± `--focal-sigma`).
//!
//! Detection: the unconstrained detector fails on about a quarter of photos (a nearer
//! ridge, a cloud edge, a wing; from an aircraft the sky is a thin band under the wing).
//! The DEM pose already predicts the horizon to a few tens of pixels, so a photo's skyline
//! is detected inside a band around the predicted horizon (`--sky-band`), and again in a
//! band half as wide after the first round. A CSV of points (e.g. drawn by hand) is used as
//! given.
//!
//! The term is weak (`--sky-weight`, scaled like the GPS prior), robust (Cauchy), gated per
//! column after each round, and a frame whose skyline does not fit is dropped entirely.
//!
//! The horizon comes from a panorama rendered at each sky frame's position. Small moves of
//! the camera use the panorama's first-order parallax (`Panorama::skyline_el_from`), and
//! the panorama is re-rendered between rounds when the camera has moved far.
//!
//! Caveat: the BA structure was built with the model's focal. Changing the focal here moves
//! only the skyline rays, not the 3D points, which is a first-order approximation for the
//! few-percent changes the prior allows.

use crate::common::{load_photo, Res};
use crate::sfm::{cauchy, residuals, Block, Frame, Grid};
use geo_util::EnuFrame;
use image::RgbImage;
use monoplot::camera::az_el;
use monoplot::horizon::{camera_sector, skyline_row};
use monoplot::lm::{minimize, LmOptions};
use monoplot::{
    Camera, CameraParams, Distortion, HorizonOptions, Intrinsics, Orientation, Panorama,
};
use nalgebra::{DVector, Matrix3, Vector3};
use serde::Serialize;
use skyline::{detect_skyline_in_band, DetectOptions, ImageRef, PixelFormat};
use std::fs;
use std::path::Path;
use terrain::Terrain;

/// Columns missing the horizon by more than the larger of this (px) and GATE_SPREAD times
/// their frame's median miss are dropped for the next round.
const GATE_MIN_PX: f64 = 10.0;
const GATE_SPREAD: f64 = 2.5;
/// A frame whose median miss after the first round exceeds this (px) is dropped: its
/// detected line is not the skyline the DEM shows.
const MAX_MEDIAN_PX: f64 = 30.0;
/// A frame keeping fewer columns than this fraction is dropped.
const MIN_KEPT: f64 = 0.5;
/// Re-render a panorama when its camera has moved this far from it (m).
const RERENDER_M: f64 = 30.0;
/// Extra azimuth rendered on each side of the image (degrees), for rotations during the fit.
const SECTOR_MARGIN_DEG: f64 = 10.0;
/// Columns (camera px) between predicted horizon rows; the band is interpolated between.
const PREDICT_STEP: usize = 8;

/// Options of the skyline term.
#[derive(Clone, Copy)]
pub(crate) struct SkyOpts {
    pub weight: f64,
    pub sigma_px: f64,
    /// Half-width (camera px) of the detection band around the predicted horizon.
    pub band_px: f64,
    /// Prior focal (px) of the main camera and its relative σ; `None` keeps the focal fixed.
    pub focal: Option<(f64, f64)>,
}

enum Source {
    /// Skyline points (camera px) as given.
    Points(Vec<[f64; 2]>),
    /// A photo, detected in a band around the predicted horizon.
    Photo(RgbImage),
}

/// The skyline source of one posed image.
pub(crate) struct SkyObs<'a> {
    pub name: String,
    frame: &'a Frame,
    /// Whether the image uses the main camera, whose focal the fit may move.
    main: bool,
    source: Source,
}

/// Reads `NAME=PATH` specs: PATH is a photo or a CSV of `x,y` skyline points at the
/// camera's resolution.
pub(crate) fn load_obs<'a>(
    specs: &[String],
    image: impl Fn(&str) -> Option<(&'a Frame, bool)>,
) -> Res<Vec<SkyObs<'a>>> {
    let mut out = Vec::new();
    for s in specs {
        let (name, path) = s
            .split_once('=')
            .ok_or_else(|| format!("--sky {s}: expected NAME=PATH"))?;
        let (frame, main) = image(name).ok_or_else(|| format!("--sky {s}: no image {name}"))?;
        let path = Path::new(path);
        let source = if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("csv"))
        {
            let pts = read_points(path)?;
            eprintln!("sky: {name}: {} points from {}", pts.len(), path.display());
            if pts.is_empty() {
                continue;
            }
            Source::Points(pts)
        } else {
            Source::Photo(load_photo(path)?)
        };
        out.push(SkyObs {
            name: name.to_owned(),
            frame,
            main,
            source,
        });
    }
    Ok(out)
}

fn read_points(path: &Path) -> Res<Vec<[f64; 2]>> {
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(text
        .lines()
        .filter_map(|l| {
            let (x, y) = l.split_once(',')?;
            Some([x.trim().parse().ok()?, y.trim().parse().ok()?])
        })
        .collect())
}

/// A panorama, its origin in the block's ENU frame, and the camera it was rendered for.
struct View {
    pano: Panorama,
    at: Vector3<f64>,
    cam: Camera,
}

/// Per-frame result of the skyline term.
#[derive(Serialize, Clone)]
pub(crate) struct SkyFrameStat {
    pub name: String,
    pub points: usize,
    pub kept: usize,
    pub median_abs_px: f64,
    pub used: bool,
}

#[derive(Serialize, Clone)]
pub(crate) struct SkyFit {
    #[serde(skip)]
    pub x: [f64; 7],
    /// Whether any frame's skyline fits.
    pub fits: bool,
    /// Per frame: (name, CSV of x, y, signed miss px, kept) at the final pose.
    #[serde(skip)]
    pub csv: Vec<(String, String)>,
    /// Main camera focal (px) after the fit.
    pub focal_px: f64,
    /// Point-height part of the cost (per point, as `result.cost` without the term).
    pub dem_cost: f64,
    /// Skyline part (per point; dropped and missing columns count at the gate).
    pub sky_cost: f64,
    pub frames: Vec<SkyFrameStat>,
}

/// The skyline term over a block at a fixed DEM level.
pub(crate) struct Sky<'a, 'b> {
    pub block: &'b Block<'a>,
    pub obs: &'b [SkyObs<'a>],
    pub opts: SkyOpts,
    pub terrain: &'b Terrain,
    pub enu: &'b EnuFrame,
    pub grid: &'b Grid,
    /// Cauchy scale of the point residuals (m).
    pub c: f64,
    pub pts: &'b [Vector3<f64>],
}

fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return f64::INFINITY;
    }
    let mid = v.len() / 2;
    *v.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1
}

impl Sky<'_, '_> {
    fn main_f(&self) -> f64 {
        self.block.model.camera.f
    }

    /// Camera rotation (ENU from camera), position (ENU) and intrinsics of `ob` at pose `x`
    /// with the main camera's focal scaled by `fs`.
    fn pose(&self, x: &[f64], fs: f64, ob: &SkyObs) -> (Matrix3<f64>, Vector3<f64>, Intrinsics) {
        let b = self.block;
        let m = b.rotation(x);
        let fr = ob.frame;
        let cam = fr.camera;
        let f = if ob.main { cam.f * fs } else { cam.f };
        let intr = Intrinsics {
            distortion: Distortion {
                k1: cam.k1,
                ..Distortion::default()
            },
            ..Intrinsics::pinhole(f, f, cam.cx, cam.cy)
        };
        let pos = b.place(x, &(fr.centre - b.model.frames[0].centre), &m);
        (m * fr.r.transpose(), pos, intr)
    }

    fn render(&self, x: &[f64], fs: f64, ob: &SkyObs) -> View {
        let (rot, pos, intr) = self.pose(x, fs, ob);
        let params = CameraParams {
            position: self.enu.enu_to_geodetic(&pos),
            orientation: Orientation::from_enu_from_cam(&rot),
            intrinsics: intr,
            width: ob.frame.camera.width,
            height: ob.frame.camera.height,
            refraction_k: geo_util::DEFAULT_REFRACTION_K,
        };
        let cam = Camera::from(params);
        let agl = pos.z - self.grid.at(pos.x, pos.y).unwrap_or(0.0);
        let opts = HorizonOptions {
            sector: camera_sector(&cam, SECTOR_MARGIN_DEG.to_radians()),
            ..HorizonOptions::default()
        }
        .reach_for_height(agl);
        View {
            pano: Panorama::render(self.terrain, params.position, params.refraction_k, &opts),
            at: pos,
            cam,
        }
    }

    /// Skyline points (camera px) of `ob`, detected within `half` px of the horizon that
    /// view `v` predicts (or as given).
    fn points(&self, ob: &SkyObs, v: &View, half: f64) -> Vec<[f64; 2]> {
        let img = match &ob.source {
            Source::Points(p) => return p.clone(),
            Source::Photo(img) => img,
        };
        let (cw, ch) = (ob.frame.camera.width, ob.frame.camera.height);
        let (iw, ih) = img.dimensions();
        let (sx, sy) = (iw as f64 / cw as f64, ih as f64 / ch as f64);
        // Predicted rows every PREDICT_STEP camera columns, then the band per photo column.
        let pred: Vec<Option<f64>> = (0..cw as usize)
            .step_by(PREDICT_STEP)
            .map(|x| skyline_row(&v.cam, &v.pano, x as f64 + 0.5))
            .collect();
        let band: Vec<Option<(f64, f64)>> = (0..iw)
            .map(|xi| {
                let k = ((xi as f64 + 0.5) / sx / PREDICT_STEP as f64).floor() as usize;
                let (a, b) = (
                    pred.get(k).copied().flatten(),
                    pred.get(k + 1).copied().flatten(),
                );
                let t = ((xi as f64 + 0.5) / sx - (k * PREDICT_STEP) as f64) / PREDICT_STEP as f64;
                let y = match (a, b) {
                    (Some(a), Some(b)) => a + (b - a) * t.clamp(0.0, 1.0),
                    (a, b) => a.or(b)?,
                };
                Some(((y - half) * sy, (y + half) * sy))
            })
            .collect();
        let r = ImageRef {
            width: iw,
            height: ih,
            format: PixelFormat::Rgb8,
            data: img.as_raw(),
        };
        let mut sky =
            detect_skyline_in_band(&r, &DetectOptions::default(), &band).scaled(cw, 1.0 / sy);
        sky.reject_jumps((cw as usize / 64).max(5), 0.03 * ch as f64);
        sky.points((cw as usize / 256).max(1))
            .into_iter()
            .map(|(x, y)| [x, y])
            .collect()
    }

    /// Signed misses (px; ray elevation minus horizon elevation, times the focal; the
    /// predicted horizon row is about y + miss) of skyline points `pts` of `ob`, `None`
    /// where the panorama has no horizon.
    fn misses(
        &self,
        x: &[f64],
        fs: f64,
        ob: &SkyObs,
        v: &View,
        pts: &[[f64; 2]],
    ) -> Vec<Option<f64>> {
        let (rot, pos, intr) = self.pose(x, fs, ob);
        let off = pos - v.at;
        pts.iter()
            .map(|&p| {
                let (xn, yn) = intr.from_pixel(p);
                let (az, el) = az_el(&(rot * Vector3::new(xn, yn, 1.0)));
                v.pano.skyline_el_from(&off, az).map(|s| (el - s) * intr.fx)
            })
            .collect()
    }

    /// Refines pose `x0` with the skyline term. `fits` is false when no frame's skyline fits;
    /// the pose is then that of the last round that had one.
    pub fn refine(&self, x0: &[f64; 7]) -> SkyFit {
        let n = self.pts.len() as f64;
        let free_focal = self.opts.focal.is_some();
        let prior_lf = self.opts.focal.map(|(f, s)| ((f / self.main_f()).ln(), s));
        let mut x: Vec<f64> = x0.to_vec();
        x.push(0.0); // ln(focal / model focal)
        let sigma = self.opts.sigma_px;
        let nobs = self.obs.len();
        let mut views: Vec<View> = self.obs.iter().map(|o| self.render(&x, 1.0, o)).collect();
        let mut pts: Vec<Vec<[f64; 2]>> = (0..nobs)
            .map(|i| self.points(&self.obs[i], &views[i], self.opts.band_px))
            .collect();
        let mut keep: Vec<Vec<bool>> = pts.iter().map(|p| vec![true; p.len()]).collect();
        let mut used: Vec<bool> = pts.iter().map(|p| !p.is_empty()).collect();
        let abs_misses = |x: &[f64], views: &[View], pts: &[Vec<[f64; 2]>], i: usize| {
            self.misses(&x[..7], x[7].exp(), &self.obs[i], &views[i], &pts[i])
                .into_iter()
                .map(|r| r.map(f64::abs))
                .collect::<Vec<_>>()
        };
        let mut start: Vec<f64> = (0..nobs)
            .flat_map(|i| abs_misses(&x, &views, &pts, i).into_iter().flatten())
            .collect();
        let med0 = median(&mut start);
        eprintln!(
            "sky: {} points, median miss at the DEM pose {med0:.1} px",
            pts.iter().map(Vec::len).sum::<usize>()
        );

        // Rounds: broad (all columns), gated by the frame's own spread, gated at a fixed width.
        let rounds = [
            (sigma * 4.0).max(med0.min(MAX_MEDIAN_PX)),
            2.0 * sigma,
            sigma,
        ];
        for (round, &s_eff) in rounds.iter().enumerate() {
            let active: usize = (0..nobs)
                .filter(|i| used[*i])
                .map(|i| keep[i].iter().filter(|k| **k).count())
                .sum();
            if active == 0 {
                break;
            }
            let k = self.opts.weight * (n / active as f64).sqrt();
            let nv = if free_focal { 8 } else { 7 };
            let f = |v: &DVector<f64>| -> DVector<f64> {
                let mut xv = v.as_slice().to_vec();
                if !free_focal {
                    xv.push(0.0);
                }
                let mut r = residuals(self.block, self.grid, &xv[..7], self.c, self.pts)
                    .as_slice()
                    .to_vec();
                for (i, ob) in self.obs.iter().enumerate() {
                    let ms = self.misses(&xv[..7], xv[7].exp(), ob, &views[i], &pts[i]);
                    for (j, m) in ms.into_iter().enumerate() {
                        r.push(match m {
                            Some(m) if used[i] && keep[i][j] => k * cauchy(m / s_eff, 1.0),
                            _ => 0.0,
                        });
                    }
                }
                if let Some((lf, s)) = prior_lf {
                    r.push(n.sqrt() * (xv[7] - lf) / s);
                }
                DVector::from_vec(r)
            };
            let steps = [0.02, 0.02, 0.02, 1e-3, 1.0, 1.0, 1.0, 1e-4];
            let out = minimize(
                f,
                DVector::from_column_slice(&x[..nv]),
                &steps[..nv],
                &LmOptions {
                    max_iters: 30,
                    rel_tol: 1e-7,
                    ..LmOptions::default()
                },
            );
            x[..nv].copy_from_slice(out.x.as_slice());

            // Re-render panoramas the cameras have moved away from.
            for (i, ob) in self.obs.iter().enumerate() {
                let (_, pos, _) = self.pose(&x[..7], x[7].exp(), ob);
                if (pos - views[i].at).norm() > RERENDER_M {
                    views[i] = self.render(&x, x[7].exp(), ob);
                }
            }
            if round + 1 == rounds.len() {
                break;
            }
            // After the broad round, detect again in a narrower band around the new horizon.
            if round == 0 {
                for i in 0..nobs {
                    if used[i] {
                        // The view's camera holds the old pose: re-render for the band.
                        views[i] = self.render(&x, x[7].exp(), &self.obs[i]);
                        pts[i] = self.points(&self.obs[i], &views[i], 0.5 * self.opts.band_px);
                    }
                }
            }
            // Gate the columns for the next round, and drop frames that do not fit.
            for i in 0..nobs {
                let ms = abs_misses(&x, &views, &pts, i);
                let mut all: Vec<f64> = ms.iter().flatten().copied().collect();
                let m = median(&mut all);
                // Outliers relative to the frame's own spread (a strut, a cloud, a hazy far
                // ridge), never tighter than GATE_MIN_PX.
                let gate = (5.0 * sigma).max(GATE_MIN_PX).max(GATE_SPREAD * m);
                keep[i] = ms.iter().map(|r| r.is_some_and(|r| r < gate)).collect();
                let kept = keep[i].iter().filter(|k| **k).count();
                if m > MAX_MEDIAN_PX || (kept as f64) < MIN_KEPT * ms.len() as f64 {
                    if used[i] {
                        eprintln!(
                            "sky: {}: dropped after round {round} (median miss {m:.1} px, {kept}/{} columns within {gate:.0} px)",
                            self.obs[i].name,
                            ms.len()
                        );
                    }
                    used[i] = false;
                }
            }
        }

        // Report: the point-height cost and a capped skyline cost that counts dropped and
        // missing columns at the gate, so fits that drop a frame are not cheaper for it.
        let fs = x[7].exp();
        let dem_cost =
            0.5 * residuals(self.block, self.grid, &x[..7], self.c, self.pts).norm_squared() / n;
        let gate = (5.0 * sigma).max(GATE_MIN_PX);
        let total: usize = pts.iter().map(Vec::len).sum();
        let k2 = self.opts.weight.powi(2) * n / total.max(1) as f64;
        let mut sky_cost = 0.0;
        let mut frames = Vec::new();
        let mut csv = Vec::new();
        for (i, ob) in self.obs.iter().enumerate() {
            let signed = self.misses(&x[..7], fs, ob, &views[i], &pts[i]);
            let mut text = String::from("x,y,miss_px,kept\n");
            for ((p, m), k) in pts[i].iter().zip(&signed).zip(&keep[i]) {
                text += &format!(
                    "{:.1},{:.1},{},{}\n",
                    p[0],
                    p[1],
                    m.map_or(String::new(), |m| format!("{m:.2}")),
                    u8::from(used[i] && *k)
                );
            }
            csv.push((ob.name.clone(), text));
            let ms: Vec<Option<f64>> = signed.iter().map(|m| m.map(f64::abs)).collect();
            let mut all: Vec<f64> = ms.iter().flatten().copied().collect();
            let median_abs_px = median(&mut all);
            for m in &ms {
                let r = m.unwrap_or(gate).min(gate) / sigma;
                sky_cost += 0.5 * k2 * (1.0 + r * r).ln();
            }
            frames.push(SkyFrameStat {
                name: ob.name.clone(),
                points: ms.len(),
                kept: if used[i] {
                    keep[i].iter().filter(|k| **k).count()
                } else {
                    0
                },
                median_abs_px,
                used: used[i],
            });
        }
        let mut xo = [0.0; 7];
        xo.copy_from_slice(&x[..7]);
        SkyFit {
            x: xo,
            fits: used.iter().any(|u| *u),
            focal_px: self.main_f() * fs,
            dem_cost,
            sky_cost: sky_cost / n,
            frames,
            csv,
        }
    }
}
