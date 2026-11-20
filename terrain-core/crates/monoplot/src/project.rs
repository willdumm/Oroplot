//! Projecting geographic geometry into the photo, and pixels back onto terrain.

use crate::camera::{az_el, Camera, Orientation};
use crate::horizon::Panorama;
use geo_util::LonLatAlt;
use nalgebra::{Matrix2, SMatrix, Vector3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use terrain::{RayCastOptions, Terrain};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Visibility {
    Visible,
    Occluded,
    BehindCamera,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Projected {
    pub px: [f64; 2],
    /// Straight-line distance from the camera (m).
    pub depth: f64,
    pub visibility: Visibility,
    /// Whether `px` lies inside the image bounds.
    pub in_frame: bool,
    /// 1-σ pixel uncertainty (largest axis) from the pose covariance, if known.
    pub sigma_px: Option<f64>,
}

/// How to decide whether terrain hides a point.
#[derive(Clone, Copy)]
pub enum Occlusion<'a> {
    None,
    /// Fast lookup in a horizon panorama rendered from the camera position.
    Panorama(&'a Panorama),
    /// Exact per-point ray cast.
    RayCast(&'a Terrain),
}

#[derive(Debug, Clone, Copy)]
pub struct ProjectOptions {
    /// Terrain must rise this many metres above the line of sight to occlude.
    pub tolerance_m: f64,
    /// Terrain within this fraction of the target distance never occludes it
    /// (so points on the surface do not hide themselves).
    pub rel_margin: f64,
    pub ray: RayCastOptions,
}

impl Default for ProjectOptions {
    fn default() -> Self {
        Self {
            tolerance_m: 3.0,
            rel_margin: 0.01,
            ray: RayCastOptions::default(),
        }
    }
}

fn is_occluded(cam: &Camera, v: &Vector3<f64>, occ: Occlusion<'_>, opts: &ProjectOptions) -> bool {
    let (az, el) = az_el(v);
    let d = v.x.hypot(v.y);
    let d_check = d - opts.tolerance_m - opts.rel_margin * d;
    if d_check <= opts.ray.min_dist {
        return false;
    }
    match occ {
        Occlusion::None => false,
        Occlusion::Panorama(p) => p.is_occluded(az, el, d_check, opts.tolerance_m),
        Occlusion::RayCast(t) => {
            // Terrain must rise `tolerance_m` above the line of sight (at the
            // target distance) to occlude, so raise the ray by that much.
            let ray = RayCastOptions {
                max_dist: d_check,
                ..opts.ray
            };
            t.sampler()
                .ray_cast(&cam.sphere(), az, el + opts.tolerance_m / d, &ray)
                .is_some()
        }
    }
}

pub fn project_point(
    cam: &Camera,
    p: LonLatAlt,
    occ: Occlusion<'_>,
    opts: &ProjectOptions,
) -> Projected {
    let v = cam.apparent_enu(p);
    let c = cam.enu_to_cam(&v);
    let depth = v.norm();
    match cam.cam_to_pixel(&c) {
        None => Projected {
            px: [f64::NAN; 2],
            depth,
            visibility: Visibility::BehindCamera,
            in_frame: false,
            sigma_px: None,
        },
        Some(px) => Projected {
            px,
            depth,
            visibility: if is_occluded(cam, &v, occ, opts) {
                Visibility::Occluded
            } else {
                Visibility::Visible
            },
            in_frame: cam.in_frame(px),
            sigma_px: None,
        },
    }
}

pub fn project_points(
    cam: &Camera,
    pts: &[LonLatAlt],
    occ: Occlusion<'_>,
    opts: &ProjectOptions,
) -> Vec<Projected> {
    pts.par_iter()
        .map(|&p| project_point(cam, p, occ, opts))
        .collect()
}

/// Pose parameters `[yaw°, pitch°, roll°, east m, north m, up m]` as offsets from `cam`.
pub fn perturbed(cam: &Camera, d: &[f64; 6]) -> Camera {
    let o = cam.orientation;
    let pos = cam.frame().enu_to_geodetic(&Vector3::new(d[3], d[4], d[5]));
    cam.with_pose(
        pos,
        Orientation::new(o.yaw + d[0], o.pitch + d[1], o.roll + d[2]),
    )
}

/// Largest-axis 1-σ pixel uncertainty of a point under a pose covariance over
/// `[yaw°, pitch°, roll°, east m, north m, up m]`.
pub fn pixel_sigma(cam: &Camera, cov: &[[f64; 6]; 6], p: LonLatAlt) -> Option<f64> {
    const STEPS: [f64; 6] = [1e-4, 1e-4, 1e-4, 1e-2, 1e-2, 1e-2];
    let mut j = SMatrix::<f64, 2, 6>::zeros();
    for (k, &h) in STEPS.iter().enumerate() {
        let mut d = [0.0; 6];
        d[k] = h;
        let a = perturbed(cam, &d).project(p)?;
        d[k] = -h;
        let b = perturbed(cam, &d).project(p)?;
        j[(0, k)] = (a[0] - b[0]) / (2.0 * h);
        j[(1, k)] = (a[1] - b[1]) / (2.0 * h);
    }
    let c = SMatrix::<f64, 6, 6>::from_fn(|r, k| cov[r][k]);
    let s: Matrix2<f64> = j * c * j.transpose();
    Some(s.symmetric_eigenvalues().max().max(0.0).sqrt())
}

/// A run of consecutive screen vertices sharing one visibility.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ScreenRun {
    pub visibility: Visibility,
    pub points: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Copy)]
pub struct LineOptions {
    /// Replace each vertex height by the terrain height plus its `alt`
    /// (so `alt` becomes a height above ground).
    pub drape: bool,
    /// Maximum ground spacing between vertices after densification (m).
    pub densify_m: f64,
}

impl Default for LineOptions {
    fn default() -> Self {
        Self {
            drape: true,
            densify_m: 20.0,
        }
    }
}

/// Densifies a line in lon/lat (linear interpolation, fine at these spacings).
pub fn densify(cam: &Camera, line: &[LonLatAlt], spacing: f64) -> Vec<LonLatAlt> {
    let mut out = Vec::with_capacity(line.len());
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = (cam.frame().geodetic_to_enu(a) - cam.frame().geodetic_to_enu(b)).norm();
        let n = (len / spacing).ceil().max(1.0) as usize;
        out.extend((0..n).map(|i| {
            let t = i as f64 / n as f64;
            LonLatAlt::new(
                a.lon + t * (b.lon - a.lon),
                a.lat + t * (b.lat - a.lat),
                a.alt + t * (b.alt - a.alt),
            )
        }));
    }
    out.extend(line.last().copied());
    out
}

/// Projects a line string, splitting it into visible and occluded runs.
/// Vertices behind the camera end the current run. Consecutive runs share
/// their boundary vertex so they join up on screen.
pub fn project_line(
    cam: &Camera,
    terrain: &Terrain,
    line: &[LonLatAlt],
    occ: Occlusion<'_>,
    opts: &ProjectOptions,
    line_opts: &LineOptions,
) -> Vec<ScreenRun> {
    let mut pts = densify(cam, line, line_opts.densify_m);
    if line_opts.drape {
        let mut s = terrain.sampler();
        for p in &mut pts {
            if let Some(h) = s.elevation(p.lon, p.lat) {
                p.alt += h;
            }
        }
    }
    let proj = project_points(cam, &pts, occ, opts);
    let mut runs: Vec<ScreenRun> = Vec::new();
    let mut prev: Option<Projected> = None;
    for p in proj {
        if p.visibility == Visibility::BehindCamera {
            prev = None;
            continue;
        }
        match runs.last_mut() {
            Some(r) if prev.is_some() && r.visibility == p.visibility => r.points.push(p.px),
            _ => {
                let mut points = prev.map(|q| vec![q.px]).unwrap_or_default();
                points.push(p.px);
                runs.push(ScreenRun {
                    visibility: p.visibility,
                    points,
                });
            }
        }
        prev = Some(p);
    }
    runs
}

/// Casts the ray through `px` onto the terrain.
pub fn unproject(
    cam: &Camera,
    terrain: &Terrain,
    px: [f64; 2],
    ray: &RayCastOptions,
) -> Option<LonLatAlt> {
    let (az, el) = az_el(&cam.pixel_to_enu_dir(px));
    let hit = terrain.sampler().ray_cast(&cam.sphere(), az, el, ray)?;
    Some(LonLatAlt::new(hit.lon, hit.lat, hit.height))
}
