//! `monoplot-cli`: desktop developer tool for the monoplotting engine.

mod common;
mod draw;
mod elevation;
mod geopose3k;
mod lens_focal;
mod overlay;
mod panorama;
mod render;
pub(crate) mod sfm;
mod sfm_ba;
mod sfm_sky;
mod sfm_sweep;
mod sfm_synth;
mod sfm_track;
mod solve;
mod synth;
mod synth_photo;

use clap::{Parser, Subcommand};

#[derive(Parser)]
#[command(
    name = "monoplot-cli",
    version,
    about = "Monoplotting developer tool: debug overlays, batch evaluation"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Print the DEM elevation at a point.
    Elevation(elevation::Args),
    /// Render the synthetic test range to a Terrarium WebP PMTiles archive.
    Synth(synth::Args),
    /// Render a 360 degree panorama (skyline, ridges) to a PNG.
    Panorama(panorama::Args),
    /// Render what a camera sees (depth map, skyline, ridges), optionally over a photo.
    Render(render::Args),
    /// Project GeoJSON lines and points into a photo.
    Overlay(overlay::Args),
    /// Register a COLMAP SfM block to the DEM (7-DoF similarity).
    SfmRegister(sfm::Args),
    /// Print the focal (px) that an image's EXIF gives (sensor table, else 35 mm-equivalent).
    LensFocal(lens_focal::Args),
    /// Relative bundle adjustment of a clip from sfm-track tracks; writes a COLMAP TXT model.
    SfmBa(sfm_ba::Args),
    /// Fix a sideways two-view block's shape: sweep the ill-determined turn, keep the best DEM registration.
    SfmSweep(sfm_sweep::Args),
    /// Track features through a video clip's frames (KLT).
    SfmTrack(sfm_track::Args),
    /// Write a synthetic SfM block with a known pose as a COLMAP TXT model.
    SfmSynth(sfm_synth::Args),
    /// Solve a camera pose from a prior, a skyline and optional correspondences.
    Solve(solve::Args),
    /// Make a synthetic sky mask (and correspondences) from a ground-truth camera.
    SynthPhoto(synth_photo::Args),
    /// Evaluate against the GeoPose3K dataset (local data only).
    EvalGeopose3k(geopose3k::Args),
}

fn main() {
    let cli = Cli::parse();
    let result = match cli.cmd {
        Cmd::Elevation(a) => elevation::run(a),
        Cmd::Synth(a) => synth::run(a),
        Cmd::Panorama(a) => panorama::run(a),
        Cmd::Render(a) => render::run(a),
        Cmd::Overlay(a) => overlay::run(a),
        Cmd::SfmRegister(a) => sfm::run(a),
        Cmd::SfmSynth(a) => sfm_synth::run(a),
        Cmd::SfmTrack(a) => sfm_track::run(a),
        Cmd::LensFocal(a) => lens_focal::run(a),
        Cmd::SfmBa(a) => sfm_ba::run(a),
        Cmd::SfmSweep(a) => sfm_sweep::run(a),
        Cmd::Solve(a) => solve::run(a),
        Cmd::SynthPhoto(a) => synth_photo::run(a),
        Cmd::EvalGeopose3k(a) => geopose3k::run(a),
    };
    if let Err(e) = result {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
