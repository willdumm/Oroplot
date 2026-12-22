//! "Line up the model with the photo": depth shading, skyline and ridge points for a camera.

use crate::common::{
    distance_color, lerp_color, load_camera, load_photo, log_distance_t, peak_rss_mib, save_png,
    timed, Res, TerrainArgs,
};
use crate::draw;
use clap::Args as ClapArgs;
use image::{imageops, Rgb, RgbImage};
use monoplot::camera::{az_el, az_el_to_enu};
use monoplot::horizon::{render_depth, skyline_row};
use monoplot::ridgehint::ridge_lines;
use monoplot::{Camera, HorizonOptions, Panorama};
use std::path::PathBuf;
use terrain::{RayCastOptions, Terrain};

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// Camera JSON (`CameraParams`).
    #[arg(long)]
    camera: PathBuf,
    /// Photo to blend the model over.
    #[arg(long)]
    photo: Option<PathBuf>,
    /// Columns of the ray-cast depth map (rows follow the aspect ratio).
    #[arg(long, default_value_t = 320)]
    depth_cols: u32,
    /// Opacity of the shaded terrain surface when blended over a photo; the skyline and
    /// ridges are always drawn opaque on top, so 0 shows only the lines over the photo.
    #[arg(long, default_value_t = 0.5)]
    alpha: f64,
    #[arg(long)]
    out: PathBuf,
    /// CSV of pixels to ray-cast to the DEM: rows `id,u,v` (a header line is skipped).
    #[arg(long, requires = "cast_out")]
    cast_pixels: Option<PathBuf>,
    /// Output CSV of the hits: `id,u,v,lon,lat,height,slant` (rays that miss are left out).
    #[arg(long, requires = "cast_pixels")]
    cast_out: Option<PathBuf>,
    /// Output JSON of the ridgelines the camera sees, as the web UI draws them:
    /// `[{pts: [[x, y], …], world: [[lon, lat, alt], …], dist_m}]`. A line's `world` with a
    /// stroke along the photo edge is a `solve --ridges` hint.
    #[arg(long)]
    ridges_out: Option<PathBuf>,
}

/// Ray-casts each pixel listed in `input` (`id,u,v` rows) to the terrain; writes the hits to `out`.
fn cast_pixels(cam: &Camera, terrain: &Terrain, input: &PathBuf, out: &PathBuf) -> Res<()> {
    let sphere = cam.sphere();
    let mut s = terrain.sampler();
    let mut csv = String::from("id,u,v,lon,lat,height,slant\n");
    let (mut n, mut hits) = (0, 0);
    for line in std::fs::read_to_string(input)?.lines() {
        let f: Vec<&str> = line.split(',').collect();
        let (Some(id), Some(Ok(u)), Some(Ok(v))) = (
            f.first(),
            f.get(1).map(|x| x.trim().parse::<f64>()),
            f.get(2).map(|x| x.trim().parse::<f64>()),
        ) else {
            continue;
        };
        n += 1;
        let (az, el) = az_el(&cam.pixel_to_enu_dir([u, v]));
        if let Some(h) = s.ray_cast(&sphere, az, el, &RayCastOptions::default()) {
            hits += 1;
            csv += &format!(
                "{id},{u},{v},{:.8},{:.8},{:.2},{:.2}\n",
                h.lon, h.lat, h.height, h.slant_distance
            );
        }
    }
    std::fs::write(out, csv)?;
    println!(
        "cast: {hits}/{n} pixels hit the terrain -> {}",
        out.display()
    );
    Ok(())
}

const SKY_TOP: [u8; 3] = [110, 160, 225];
const SKY_BOTTOM: [u8; 3] = [200, 225, 245];
const NEAR: [u8; 3] = [70, 55, 40];
const FAR: [u8; 3] = [175, 190, 205];

/// Shaded depth map as an image of the camera's size (colours upsampled bilinearly).
pub fn shaded_depth(cam: &Camera, terrain: &Terrain, cols: u32, pano: &Panorama) -> RgbImage {
    let rows = ((cols as f64 * cam.height as f64 / cam.width as f64).round() as u32).max(1);
    let depth = render_depth(
        cam,
        terrain,
        cols,
        rows,
        &RayCastOptions::default(),
        Some(pano),
    );
    let at = |c: i64, r: i64| {
        depth[(r.clamp(0, rows as i64 - 1) as usize) * cols as usize
            + c.clamp(0, cols as i64 - 1) as usize]
    };
    let dtheta = (cam.width as f64 / cols as f64) / cam.intrinsics.fx;
    let mut grid = vec![[0u8; 3]; depth.len()];
    for r in 0..rows as i64 {
        for c in 0..cols as i64 {
            let d = at(c, r);
            grid[(r * cols as i64 + c) as usize] = if d.is_finite() {
                let (l, rt) = (at(c - 1, r), at(c + 1, r));
                let slope = if l.is_finite() && rt.is_finite() {
                    (rt - l) as f64 / (2.0 * d as f64 * dtheta)
                } else {
                    0.0
                };
                let shade = 1.0 - 0.3 * slope.clamp(-1.0, 1.0);
                let base = lerp_color(NEAR, FAR, log_distance_t(d as f64));
                std::array::from_fn(|k| (base[k] as f64 * shade).clamp(0.0, 255.0) as u8)
            } else {
                lerp_color(SKY_TOP, SKY_BOTTOM, r as f64 / rows as f64)
            };
        }
    }
    let (w, h) = (cam.width, cam.height);
    let mut img = RgbImage::new(w, h);
    for y in 0..h {
        let v = ((y as f64 + 0.5) * rows as f64 / h as f64 - 0.5).clamp(0.0, rows as f64 - 1.0);
        let (r0, tv) = (v.floor() as usize, v.fract());
        let r1 = (r0 + 1).min(rows as usize - 1);
        for x in 0..w {
            let u = ((x as f64 + 0.5) * cols as f64 / w as f64 - 0.5).clamp(0.0, cols as f64 - 1.0);
            let (c0, tu) = (u.floor() as usize, u.fract());
            let c1 = (c0 + 1).min(cols as usize - 1);
            let px = |r: usize, c: usize| grid[r * cols as usize + c];
            let top = lerp_color(px(r0, c0), px(r0, c1), tu);
            let bottom = lerp_color(px(r1, c0), px(r1, c1), tu);
            img.put_pixel(x, y, Rgb(lerp_color(top, bottom, tv)));
        }
    }
    img
}

/// Draws the skyline (red) and the ridge points (coloured by distance) of `pano` as seen by `cam`.
pub fn draw_skyline_and_ridges(img: &mut RgbImage, cam: &Camera, pano: &Panorama) {
    let mut run: Vec<[f64; 2]> = Vec::new();
    for x in 0..cam.width {
        match skyline_row(cam, pano, x as f64 + 0.5) {
            Some(y) => run.push([x as f64 + 0.5, y]),
            None => {
                draw::polyline(img, &run, [235, 30, 30], 2.0, None);
                run.clear();
            }
        }
    }
    draw::polyline(img, &run, [235, 30, 30], 2.0, None);
    for r in pano.ridges() {
        if let Some(px) = cam.enu_dir_to_pixel(&az_el_to_enu(r.az, r.el)) {
            if cam.in_frame(px) {
                draw::ring(img, px[0], px[1], 3.0, 1.0, [0, 0, 0]);
                draw::disc(img, px[0], px[1], 2.0, distance_color(r.d));
            }
        }
    }
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    let cam = load_camera(&a.camera)?;
    if let (Some(input), Some(out)) = (&a.cast_pixels, &a.cast_out) {
        cast_pixels(&cam, &terrain, input, out)?;
    }
    let (pano, t_pano) = timed(|| {
        Panorama::render(
            &terrain,
            cam.position,
            cam.refraction_k,
            &HorizonOptions::for_camera(&cam),
        )
    });
    if let Some(out) = &a.ridges_out {
        let lines: Vec<serde_json::Value> = ridge_lines(&pano, &cam)
            .into_iter()
            .map(|r| serde_json::json!({ "pts": r.pts, "world": r.world, "dist_m": r.dist_m.round() }))
            .collect();
        std::fs::write(out, serde_json::to_string(&lines)?)?;
        println!("ridges: {} lines -> {}", lines.len(), out.display());
    }
    let alpha = a.alpha.clamp(0.0, 1.0);
    let (mut model, t_depth) = timed(|| {
        if a.photo.is_some() && alpha == 0.0 {
            RgbImage::new(cam.width, cam.height)
        } else {
            shaded_depth(&cam, &terrain, a.depth_cols, &pano)
        }
    });
    println!(
        "render: depth {t_depth:.2} s, panorama {t_pano:.2} s, peak RSS {} MiB",
        peak_rss_mib().map_or("n/a".into(), |m| format!("{m:.0}"))
    );
    if let Some(p) = &a.photo {
        let mut photo = load_photo(p)?;
        if photo.dimensions() != model.dimensions() {
            eprintln!(
                "note: photo is {}x{} but the camera is {}x{}; resizing the photo",
                photo.width(),
                photo.height(),
                cam.width,
                cam.height
            );
            photo = imageops::resize(
                &photo,
                cam.width,
                cam.height,
                imageops::FilterType::Triangle,
            );
        }
        if alpha > 0.0 {
            for (o, m) in photo.pixels_mut().zip(model.pixels()) {
                *o = Rgb(lerp_color(o.0, m.0, alpha));
            }
        }
        model = photo;
    }
    draw_skyline_and_ridges(&mut model, &cam, &pano);
    save_png(&model, &a.out, a.terrain.needs_attribution())?;
    println!(
        "wrote {} ({}x{})",
        a.out.display(),
        model.width(),
        model.height()
    );
    Ok(())
}
