//! `sfm-synth`: a synthetic SfM block with a known pose, written as a COLMAP TXT model.
//!
//! Terrain points are ray-cast through a pixel grid of the first frame. Frames
//! move in a straight line with a fixed orientation. Everything is written in
//! an arbitrary frame (rotated, scaled, shifted), as COLMAP would.

use crate::common::{load_camera, Res, TerrainArgs};
use clap::Args as ClapArgs;
use geo_util::LonLatAlt;
use monoplot::camera::az_el;
use monoplot::Camera;
use nalgebra::{Rotation3, UnitQuaternion, Vector3};
use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;
use terrain::RayCastOptions;

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// Ground-truth camera of the first frame (`CameraParams` JSON; refraction is ignored).
    #[arg(long)]
    camera: PathBuf,
    /// Azimuth of the straight flight path (degrees).
    #[arg(long)]
    motion_az: f64,
    /// Distance from the first to the last frame (m).
    #[arg(long)]
    baseline: f64,
    #[arg(long, default_value_t = 30)]
    frames: usize,
    /// Pixel grid columns for the ray-cast points (rows follow the aspect ratio).
    #[arg(long, default_value_t = 120)]
    cols: u32,
    /// Ignore points farther than this (m).
    #[arg(long, default_value_t = 15000.0)]
    max_dist: f64,
    /// Output model directory.
    #[arg(long)]
    out: PathBuf,
}

pub fn run(a: Args) -> Res<()> {
    let truth = load_camera(&a.camera)?;
    let cam = Camera::with_refraction(
        truth.position,
        truth.orientation,
        truth.intrinsics,
        truth.width,
        truth.height,
        0.0,
    );
    let terrain = a.terrain.load()?;
    let mut s = terrain.sampler();
    let sphere = cam.sphere();
    let opts = RayCastOptions {
        max_dist: a.max_dist,
        ..RayCastOptions::default()
    };
    let rows = (a.cols as f64 * cam.height as f64 / cam.width as f64).round() as u32;
    let mut pts = Vec::new();
    for r in 0..rows {
        for c in 0..a.cols {
            let px = [
                (c as f64 + 0.5) * cam.width as f64 / a.cols as f64,
                (r as f64 + 0.5) * cam.height as f64 / rows as f64,
            ];
            let (az, el) = az_el(&cam.pixel_to_enu_dir(px));
            if let Some(h) = s.ray_cast(&sphere, az, el, &opts) {
                pts.push(
                    cam.frame()
                        .geodetic_to_enu(LonLatAlt::new(h.lon, h.lat, h.height)),
                );
            }
        }
    }
    // An arbitrary world frame: world = k Q enu + o.
    let q = Rotation3::from_euler_angles(0.7, -0.4, 1.9).into_inner();
    let (k, o) = (0.1, Vector3::new(3.0, -2.0, 5.0));
    let world = |v: &Vector3<f64>| k * (q * v) + o;
    let az = a.motion_az.to_radians();
    let dir = Vector3::new(az.sin(), az.cos(), 0.0);
    let cam_from_enu = Rotation3::from_matrix_unchecked(nalgebra::Matrix3::from_columns(&[
        cam.enu_to_cam(&Vector3::x()),
        cam.enu_to_cam(&Vector3::y()),
        cam.enu_to_cam(&Vector3::z()),
    ]));
    let r = cam_from_enu.into_inner() * q.transpose();
    let quat = UnitQuaternion::from_matrix(&r);
    fs::create_dir_all(&a.out)?;
    let i = &cam.intrinsics;
    fs::write(
        a.out.join("cameras.txt"),
        format!(
            "1 SIMPLE_RADIAL {} {} {} {} {} {}\n",
            cam.width, cam.height, i.fx, i.cx, i.cy, i.distortion.k1
        ),
    )?;
    let mut imgs = String::new();
    for f in 0..a.frames {
        let p = dir * (a.baseline * f as f64 / (a.frames - 1) as f64);
        let t = -(r * world(&p));
        let (w, x, y, z) = (quat.w, quat.i, quat.j, quat.k);
        writeln!(
            imgs,
            "{} {w} {x} {y} {z} {} {} {} 1 f{:03}.png\n",
            f + 1,
            t.x,
            t.y,
            t.z,
            f + 1
        )?;
    }
    fs::write(a.out.join("images.txt"), imgs)?;
    let mut ptxt = String::new();
    for (j, p) in pts.iter().enumerate() {
        let w = world(p);
        writeln!(
            ptxt,
            "{} {} {} {} 128 128 128 0.3 1 0 2 0 3 0 4 0",
            j + 1,
            w.x,
            w.y,
            w.z
        )?;
    }
    fs::write(a.out.join("points3D.txt"), ptxt)?;
    eprintln!(
        "wrote {} frames and {} points to {}",
        a.frames,
        pts.len(),
        a.out.display()
    );
    Ok(())
}
