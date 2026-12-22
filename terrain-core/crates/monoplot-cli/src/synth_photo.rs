//! Synthetic "photo" data from a ground-truth camera: a sky mask and correspondences.

use crate::common::{load_camera, write_json, Res, TerrainArgs};
use clap::Args as ClapArgs;
use image::GrayImage;
use monoplot::camera::az_el;
use monoplot::horizon::skyline_row;
use monoplot::project::unproject;
use monoplot::{Correspondence, HorizonOptions, Panorama};
use std::path::PathBuf;
use terrain::RayCastOptions;

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// Ground-truth camera JSON (`CameraParams`).
    #[arg(long)]
    camera: PathBuf,
    /// Output grayscale sky mask PNG (sky = 255).
    #[arg(long)]
    out_mask: PathBuf,
    /// Output correspondences JSON.
    #[arg(long)]
    out_points: Option<PathBuf>,
    /// Number of correspondences.
    #[arg(long, default_value_t = 6)]
    n: usize,
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    let cam = load_camera(&a.camera)?;
    let pano = Panorama::render(
        &terrain,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::for_camera(&cam),
    );

    // Per column: the skyline row, or the top edge being sky (no terrain at that azimuth, or above it)
    // versus ground all the way down.
    let rows: Vec<f64> = (0..cam.width)
        .map(|x| {
            let xc = x as f64 + 0.5;
            skyline_row(&cam, &pano, xc).unwrap_or_else(|| {
                let (az, el) = az_el(&cam.pixel_to_enu_dir([xc, 0.0]));
                let all_sky = pano.skyline_el(az).is_none_or(|s| el > s);
                if all_sky {
                    cam.height as f64 + 1.0
                } else {
                    0.0
                }
            })
        })
        .collect();
    // Soft one-pixel edge so the mask's 0.5 crossing sits exactly on the skyline.
    let mask = GrayImage::from_fn(cam.width, cam.height, |x, y| {
        image::Luma([(255.0 * (rows[x as usize] - y as f64).clamp(0.0, 1.0)).round() as u8])
    });
    mask.save(&a.out_mask)
        .map_err(|e| format!("{}: {e}", a.out_mask.display()))?;
    let with_sky = rows.iter().filter(|&&r| r > 0.0).count();
    println!(
        "wrote {} ({}x{}, {with_sky} columns with sky)",
        a.out_mask.display(),
        cam.width,
        cam.height
    );

    if let Some(path) = &a.out_points {
        let ray = RayCastOptions::default();
        let (gx, gy) = (8usize, 8usize);
        let mut cands = Vec::new();
        for j in 0..gy {
            for i in 0..gx {
                let px = [
                    (i as f64 + 0.5) / gx as f64 * cam.width as f64,
                    (0.35 + 0.6 * (j as f64 + 0.5) / gy as f64) * cam.height as f64,
                ];
                if px[1] <= rows[(px[0] as usize).min(rows.len() - 1)] + 5.0 {
                    continue; // at or above the skyline
                }
                if let Some(p) = unproject(&cam, &terrain, px, &ray) {
                    cands.push(Correspondence::PixelToLonLatAlt {
                        px,
                        lon: p.lon,
                        lat: p.lat,
                        alt: p.alt,
                        map_sigma_m: 0.0,
                        map_ellipse: None,
                    });
                }
            }
        }
        if cands.len() < a.n {
            return Err(format!(
                "only {} usable points found, {} requested",
                cands.len(),
                a.n
            )
            .into());
        }
        // Spread the picks evenly over the candidate list (which is ordered row by row).
        let picked: Vec<_> = (0..a.n).map(|k| cands[k * cands.len() / a.n]).collect();
        write_json(path, &picked)?;
        println!(
            "wrote {} ({} correspondences)",
            path.display(),
            picked.len()
        );
    }
    Ok(())
}
