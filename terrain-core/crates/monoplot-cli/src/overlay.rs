//! Projects GeoJSON lines and points into a photo.

use crate::common::{load_camera, load_photo, save_png, Res, TerrainArgs};
use crate::draw;
use clap::Args as ClapArgs;
use geo_util::LonLatAlt;
use image::{Rgb, RgbImage};
use monoplot::project::{project_line, project_point, Occlusion, ProjectOptions};
use monoplot::{HorizonOptions, LineOptions, Panorama, Visibility};
use serde_json::Value;
use std::path::PathBuf;

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    #[arg(long)]
    camera: PathBuf,
    /// Photo to draw on (default: a blank canvas the size of the camera).
    #[arg(long)]
    photo: Option<PathBuf>,
    #[arg(long)]
    geojson: PathBuf,
    /// Treat GeoJSON altitudes as heights above the ground (missing = 0) instead of absolute DEM-datum heights.
    #[arg(long)]
    drape: bool,
    #[arg(long)]
    out: PathBuf,
}

/// A coordinate as `(lon, lat, optional alt)`.
type Coord = (f64, f64, Option<f64>);

#[derive(Debug, PartialEq)]
enum Geom {
    Line(Vec<Coord>),
    Point(Coord),
}

fn coord(v: &Value) -> Option<Coord> {
    let a = v.as_array()?;
    Some((
        a.first()?.as_f64()?,
        a.get(1)?.as_f64()?,
        a.get(2).and_then(Value::as_f64),
    ))
}

fn coords(v: &Value) -> Vec<Coord> {
    v.as_array()
        .map(|a| a.iter().filter_map(coord).collect())
        .unwrap_or_default()
}

/// Collects LineString, MultiLineString, Point and MultiPoint geometries from any GeoJSON object.
fn collect(v: &Value, out: &mut Vec<Geom>) {
    let kind = v.get("type").and_then(Value::as_str).unwrap_or("");
    let c = v.get("coordinates");
    match kind {
        "FeatureCollection" => v
            .get("features")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .for_each(|f| collect(f, out)),
        "Feature" => v.get("geometry").into_iter().for_each(|g| collect(g, out)),
        "GeometryCollection" => v
            .get("geometries")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .for_each(|g| collect(g, out)),
        "LineString" => out.extend(c.map(coords).filter(|l| l.len() >= 2).map(Geom::Line)),
        "MultiLineString" => {
            for l in c
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .map(coords)
                .filter(|l| l.len() >= 2)
            {
                out.push(Geom::Line(l));
            }
        }
        "Point" => out.extend(c.and_then(coord).map(Geom::Point)),
        "MultiPoint" => out.extend(c.map(coords).into_iter().flatten().map(Geom::Point)),
        _ => {}
    }
}

const VISIBLE: [u8; 3] = [255, 225, 0];
const OCCLUDED: [u8; 3] = [0, 200, 255];
const POINT: [u8; 3] = [255, 70, 70];

pub fn run(a: Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    let cam = load_camera(&a.camera)?;
    let geojson: Value = crate::common::read_json(&a.geojson)?;
    let mut geoms = Vec::new();
    collect(&geojson, &mut geoms);
    if geoms.is_empty() {
        return Err("no LineString, MultiLineString or Point features found".into());
    }

    let (mut img, scale) = match &a.photo {
        Some(p) => {
            let photo = load_photo(p)?;
            let s = photo.width() as f64 / cam.width as f64;
            (photo, s)
        }
        None => (
            RgbImage::from_pixel(cam.width, cam.height, Rgb([40, 44, 52])),
            1.0,
        ),
    };
    let to_img = |p: [f64; 2]| [p[0] * scale, p[1] * scale];

    let pano = Panorama::render(
        &terrain,
        cam.position,
        cam.refraction_k,
        &HorizonOptions::for_camera(&cam),
    );
    let occ = Occlusion::Panorama(&pano);
    let opts = ProjectOptions::default();
    let line_opts = LineOptions {
        drape: a.drape,
        ..LineOptions::default()
    };
    let mut sampler = terrain.sampler();
    let (mut lines, mut points, mut occluded_runs) = (0, 0, 0);

    for g in &geoms {
        match g {
            Geom::Line(l) => {
                let pts: Vec<LonLatAlt> = l
                    .iter()
                    .map(|&(lon, lat, alt)| {
                        let alt = match (a.drape, alt) {
                            (true, alt) => alt.unwrap_or(0.0), // project_line adds the ground height
                            (false, Some(alt)) => alt,
                            (false, None) => sampler.elevation(lon, lat).unwrap_or(0.0),
                        };
                        LonLatAlt::new(lon, lat, alt)
                    })
                    .collect();
                lines += 1;
                for run in project_line(&cam, &terrain, &pts, occ, &opts, &line_opts) {
                    let px: Vec<[f64; 2]> = run.points.iter().map(|&p| to_img(p)).collect();
                    match run.visibility {
                        Visibility::Visible => draw::polyline(&mut img, &px, VISIBLE, 3.0, None),
                        _ => {
                            occluded_runs += 1;
                            draw::polyline(&mut img, &px, OCCLUDED, 3.0, Some((9.0, 6.0)));
                        }
                    }
                }
            }
            Geom::Point((lon, lat, alt)) => {
                let ground = sampler.elevation(*lon, *lat);
                let alt = match (a.drape, alt) {
                    (true, alt) => ground.unwrap_or(0.0) + alt.unwrap_or(0.0),
                    (false, Some(alt)) => *alt,
                    (false, None) => ground.unwrap_or(0.0),
                };
                let proj = project_point(&cam, LonLatAlt::new(*lon, *lat, alt), occ, &opts);
                points += 1;
                let px = to_img(proj.px);
                match proj.visibility {
                    Visibility::BehindCamera => {}
                    Visibility::Visible => {
                        draw::disc(&mut img, px[0], px[1], 8.0, [255, 255, 255]);
                        draw::disc(&mut img, px[0], px[1], 6.0, POINT);
                    }
                    Visibility::Occluded => {
                        draw::ring(&mut img, px[0], px[1], 7.0, 4.0, [255, 255, 255]);
                        draw::ring(&mut img, px[0], px[1], 7.0, 2.0, POINT);
                    }
                }
            }
        }
    }
    println!("overlay: {lines} line(s), {points} point(s), {occluded_runs} occluded run(s)");
    save_png(&img, &a.out, a.terrain.needs_attribution())?;
    println!(
        "wrote {} ({}x{})",
        a.out.display(),
        img.width(),
        img.height()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_feature_collection() {
        let v: Value = serde_json::from_str(
            r#"{"type":"FeatureCollection","features":[
                {"type":"Feature","geometry":{"type":"LineString","coordinates":[[7,46,100],[7.1,46.1]]}},
                {"type":"Feature","geometry":{"type":"MultiLineString","coordinates":[[[1,2],[3,4]],[[5,6]]]}},
                {"type":"Feature","geometry":{"type":"Point","coordinates":[8,47]}},
                {"type":"Feature","geometry":{"type":"Polygon","coordinates":[]}}
            ]}"#,
        )
        .unwrap();
        let mut g = Vec::new();
        collect(&v, &mut g);
        assert_eq!(
            g,
            vec![
                Geom::Line(vec![(7.0, 46.0, Some(100.0)), (7.1, 46.1, None)]),
                Geom::Line(vec![(1.0, 2.0, None), (3.0, 4.0, None)]),
                Geom::Point((8.0, 47.0, None)),
            ]
        );
    }
}
