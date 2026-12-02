//! `lens-focal`: print the focal (px) that EXIF gives for an image size, for scripts
//! that need it before `sfm-ba` (e.g. COLMAP camera parameters).

use crate::common::{read_lens_exif, Res};
use clap::Args as ClapArgs;
use std::path::PathBuf;

#[derive(ClapArgs)]
pub struct Args {
    /// `exiftool -j` output for the image.
    #[arg(long)]
    exif: PathBuf,
    /// Width (px) of the image as used (after any resize or crop).
    #[arg(long)]
    width: u32,
    /// Height (px) of the image as used.
    #[arg(long)]
    height: u32,
}

/// Prints `focal_px rel_sigma source` on one line; notes go to stderr.
pub fn run(a: Args) -> Res<()> {
    let x = read_lens_exif(&a.exif)?;
    let e = monoplot::lens::focal_from_exif(&x, a.width, a.height)
        .ok_or("no listed LensModel and no FocalLengthIn35mmFormat")?;
    if let Some(n) = &e.note {
        eprintln!("{n}");
    }
    let src = match &e.source {
        monoplot::lens::FocalSource::Table { model, camera, .. } => {
            format!("table:{model} {camera}")
        }
        monoplot::lens::FocalSource::Equivalent35 => "35mm-equivalent".to_string(),
    };
    println!("{:.2}\t{}\t{}", e.intrinsics.fx, e.rel_sigma, src);
    Ok(())
}
