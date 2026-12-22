//! Solves a camera pose from a prior, a photo skyline and optional correspondences.

use crate::common::{load_photo, read_json, timed, write_json, Res, TerrainArgs};
use clap::Args as ClapArgs;
use geo_util::ZeroGeoid;
use monoplot::ctrl::{self, HeightMode};
use monoplot::ctrl1::Ctrl1Options;
use monoplot::ridgehint::RidgeHint;
use monoplot::{CameraParams, Correspondence, Intrinsics, PosePrior, Session, SessionOptions};
use geo_util::LonLatAlt;
use serde::Deserialize;
use skyline::{
    detect_skyline, skyline_from_mask, DetectOptions, ImageRef, MaskOptions, MaskRef, PixelFormat,
    Skyline,
};
use std::path::PathBuf;

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// `PosePrior` JSON.
    #[arg(long)]
    prior: PathBuf,
    /// `Intrinsics` JSON.
    #[arg(long, conflicts_with = "f35")]
    intrinsics: Option<PathBuf>,
    /// EXIF 35 mm-equivalent focal length (mm); the focal is then refined.
    #[arg(long, conflicts_with = "exif")]
    f35: Option<f64>,
    /// `exiftool -j` output for the photo: focal from the lens focal over the tabulated
    /// sensor width when the camera is listed, else the 35 mm-equivalent; then refined.
    #[arg(long, conflicts_with = "intrinsics")]
    exif: Option<PathBuf>,
    /// The frame (px) that --f35 refers to, when the image is a crop or resize of it:
    /// EXIF ExifImageWidth,ExifImageHeight (PixelXDimension, PixelYDimension).
    #[arg(long, value_name = "W,H", value_parser = parse_size, requires = "f35")]
    f35_frame: Option<(u32, u32)>,
    /// Camera image width in px (default: the photo's or the mask's).
    #[arg(long)]
    width: Option<u32>,
    /// Camera image height in px (default: the photo's or the mask's).
    #[arg(long)]
    height: Option<u32>,
    #[arg(long)]
    photo: Option<PathBuf>,
    /// Grayscale sky mask PNG (sky = bright); preferred over detecting the skyline in the photo.
    #[arg(long)]
    mask: Option<PathBuf>,
    /// JSON array of `Correspondence`.
    #[arg(long)]
    points: Option<PathBuf>,
    /// Near-ridge hints, JSON `[{ridge: [[lon, lat, alt], …], stroke: [[x, y], …]}]`: a
    /// ridge's world points and the photo edge (px) it lies on (web/PROTOCOL.md `ridges`).
    /// They make the solve the control-point solve.
    #[arg(long)]
    ridges: Option<PathBuf>,
    /// `CameraParams` JSON of the pose the ridge hints are paired at first (default the prior).
    #[arg(long, requires = "ridges")]
    ridge_camera: Option<PathBuf>,
    /// Use the prior-position solve whatever the number of correspondences.
    #[arg(long)]
    classic: bool,
    /// With one or two correspondences and a skyline, search the position within this radius (m)
    /// with the points in the search from the start.
    #[arg(long)]
    location_radius: Option<f64>,
    /// Output `CameraParams` JSON.
    #[arg(long)]
    out: PathBuf,
}

/// "W,H" in pixels.
fn parse_size(s: &str) -> Result<(u32, u32), String> {
    let (w, h) = s.split_once(',').ok_or("expected W,H")?;
    let px = |v: &str| v.trim().parse::<u32>().map_err(|e| format!("{v}: {e}"));
    Ok((px(w)?, px(h)?))
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    let prior: PosePrior = read_json(&a.prior)?;
    let photo = a.photo.as_deref().map(load_photo).transpose()?;
    let mask = a
        .mask
        .as_deref()
        .map(|p| {
            image::open(p)
                .map(|i| i.to_luma8())
                .map_err(|e| format!("{}: {e}", p.display()))
        })
        .transpose()?;

    let (width, height) = match (a.width, a.height) {
        (Some(w), Some(h)) => (w, h),
        _ => photo
            .as_ref()
            .map(|p| p.dimensions())
            .or_else(|| mask.as_ref().map(|m| m.dimensions()))
            .ok_or("--width and --height are required without --photo or --mask")?,
    };
    let intrinsics = match (&a.intrinsics, a.f35, &a.exif) {
        (Some(p), _, _) => read_json::<Intrinsics>(p)?,
        (None, Some(f), _) => {
            Intrinsics::from_35mm_equivalent_of_frame(f, width, height, a.f35_frame)
        }
        (None, None, Some(p)) => {
            let x = crate::common::read_lens_exif(p)?;
            let e = monoplot::lens::focal_from_exif(&x, width, height)
                .ok_or("--exif has neither a listed LensModel nor FocalLengthIn35mmFormat")?;
            if let Some(n) = &e.note {
                eprintln!("focal: {n}");
            }
            eprintln!("focal: {:.1} px from {:?}", e.intrinsics.fx, e.source);
            e.intrinsics
        }
        (None, None, None) => return Err("give --intrinsics FILE, --f35 MM or --exif FILE".into()),
    };

    // Skyline at the source resolution, then scaled to the camera resolution.
    let (sky, src_h): (Skyline, u32) = if let Some(m) = &mask {
        let r = MaskRef {
            width: m.width(),
            height: m.height(),
            data: m.as_raw(),
        };
        (skyline_from_mask(&r, &MaskOptions::default()), m.height())
    } else if let Some(p) = &photo {
        let r = ImageRef {
            width: p.width(),
            height: p.height(),
            format: PixelFormat::Rgb8,
            data: p.as_raw(),
        };
        (detect_skyline(&r, &DetectOptions::default()), p.height())
    } else {
        (Skyline::default(), height)
    };
    let mut sky = sky.scaled(width, height as f64 / src_h as f64);
    sky.reject_jumps((width as usize / 64).max(5), 0.03 * height as f64);
    let skyline_px: Vec<[f64; 2]> = sky
        .points((width as usize / 256).max(1))
        .into_iter()
        .map(|(x, y)| [x, y])
        .collect();

    let correspondences: Vec<Correspondence> = match &a.points {
        Some(p) => read_json(p)?,
        None => Vec::new(),
    };
    if skyline_px.is_empty() && correspondences.is_empty() {
        eprintln!("warning: no skyline and no correspondences; the result will be the prior");
    }
    println!(
        "inputs: {width}x{height} px, {} skyline points, {} correspondences",
        skyline_px.len(),
        correspondences.len()
    );

    #[derive(Deserialize)]
    struct RidgeJson {
        ridge: Vec<[f64; 3]>,
        stroke: Vec<[f64; 2]>,
    }
    let ridges: Vec<RidgeHint> = match &a.ridges {
        Some(p) => read_json::<Vec<RidgeJson>>(p)?
            .into_iter()
            .map(|r| RidgeHint {
                ridge: r.ridge.iter().map(|w| LonLatAlt::new(w[0], w[1], w[2])).collect(),
                stroke: r.stroke,
            })
            .collect(),
        None => Vec::new(),
    };
    let ridge_camera = match &a.ridge_camera {
        Some(p) => Some(monoplot::Camera::from(read_json::<CameraParams>(p)?)),
        None => None,
    };
    let opts = SessionOptions {
        ctrl: if a.classic {
            None
        } else if !ridges.is_empty() {
            // As the web solve: held on the ground unless the prior has a height.
            Some(ctrl::CtrlOptions {
                height: prior.alt.map_or(HeightMode::Ground, |_| HeightMode::Prior),
                ..ctrl::CtrlOptions::default()
            })
        } else {
            ctrl::options_for(
                correspondences.len(),
                !skyline_px.is_empty(),
                prior.alt.map(|_| HeightMode::Prior),
            )
        },
        ..SessionOptions::default()
    };
    let mut session = Session::new(terrain, intrinsics, width, height, prior, &ZeroGeoid, opts)?;
    let skyline_empty = skyline_px.is_empty();
    session.set_skyline(skyline_px);
    let n_ridges = ridges.len();
    session.set_ridge_hints(ridges, ridge_camera);
    let ctrl1_radius = a
        .location_radius
        .filter(|_| !a.classic && n_ridges == 0 && (1..=2).contains(&correspondences.len()) && !skyline_empty);
    let (result, secs) = timed(|| {
        if let Some(radius_m) = ctrl1_radius {
            session.add_correspondences(&correspondences);
            let height = if prior.alt.is_some() {
                HeightMode::Prior
            } else {
                HeightMode::Unknown
            };
            session
                .search_ctrl1(&Ctrl1Options {
                    radius_m,
                    height,
                    ..Ctrl1Options::default()
                })
                .map(|_| {
                    session
                        .solution()
                        .expect("search_ctrl1 keeps its solution")
                        .clone()
                })
        } else if correspondences.is_empty() {
            session.solve().cloned()
        } else {
            session.refine(&correspondences).cloned()
        }
    });
    let solved = result?;

    let o = solved.camera.orientation;
    let q = &solved.quality;
    println!("solved in {secs:.3} s");
    println!(
        "yaw {:.3}  pitch {:.3}  roll {:.3} deg (prior {:.3}, {:.3}, {:.3})",
        o.yaw, o.pitch, o.roll, prior.yaw_deg, prior.pitch_deg, prior.roll_deg
    );
    let p = solved.camera.position;
    println!(
        "position lon {:.6} lat {:.6} alt {:.1} m",
        p.lon, p.lat, p.alt
    );
    println!(
        "quality: converged {} after {} iterations, cost {:.3}, position solved {}, focal solved {} (fx {:.1})",
        q.converged, q.iterations, q.cost, q.position_solved, q.focal_solved, solved.camera.intrinsics.fx
    );
    let opt = |v: Option<f64>| v.map_or("n/a".to_string(), |v| format!("{v:.2} px"));
    println!(
        "         reprojection rms {}, skyline rms {} over {} points, {}/{} control points inliers",
        opt(q.reprojection_rms_px),
        opt(q.skyline_rms_px),
        q.skyline_points,
        q.inliers.iter().filter(|&&i| i).count(),
        q.inliers.len()
    );
    if let Some(r) = session.ridge_solve() {
        println!(
            "ridges: {} after {} rounds",
            if r.converged { "converged" } else { "NOT converged, best round kept" },
            r.rounds
        );
        for (i, f) in r.fits.iter().enumerate() {
            println!("         hint {i}: rms {:.2} px, ridge under {}/{} stroke samples", f.rms_px, f.paired, f.samples);
        }
    }
    let sd = |i: usize| solved.covariance[i][i].max(0.0).sqrt();
    println!(
        "sigma: yaw {:.3} pitch {:.3} roll {:.3} deg, east {:.2} north {:.2} up {:.2} m",
        sd(0),
        sd(1),
        sd(2),
        sd(3),
        sd(4),
        sd(5)
    );
    write_json(&a.out, &monoplot::CameraParams::from(&solved.camera))?;
    println!("wrote {}", a.out.display());
    Ok(())
}
