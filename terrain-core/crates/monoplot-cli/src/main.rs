//! `monoplot-cli`: desktop developer tool for the monoplotting engine.

mod autocp_probe;
mod lake_probe;
mod lake_search;
mod bench_pose;
mod bench_skyline;
mod common;
mod draw;
mod elevation;
mod geopose3k;
mod overlay;
mod panorama;
mod peaks_apex;
mod peaks_probe;
mod render;
mod solve;
mod synth;
mod synth_photo;
mod vote_probe;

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
    /// Solve a camera pose from a prior, a skyline and optional correspondences.
    Solve(solve::Args),
    /// Make a synthetic sky mask (and correspondences) from a ground-truth camera.
    SynthPhoto(synth_photo::Args),
    /// Benchmark joint location / height / pose methods on fixed case suites.
    BenchPose(bench_pose::Args),
    /// Time and check the skyline-only renderer against the full panorama renderer.
    BenchSkyline(bench_skyline::Args),
    /// Evaluate against the GeoPose3K dataset (local data only).
    EvalGeopose3k(geopose3k::Args),
    /// Diagnostics of skyline-fingerprint voting on the bench-pose cases (uses the truth).
    VoteProbe(vote_probe::Args),
    /// Automatic control points on the gp-ground cases: detection quality and refined poses (uses the truth).
    AutocpProbe(autocp_probe::Args),
    /// Lakes in view in GeoPose3K (coverage) and what an oracle shoreline adds to the pose (uses the truth).
    LakeProbe(lake_probe::Args),
    /// Location search with a lake-region score on GeoPose3K cases (scored against the truth).
    LakeSearch(lake_search::Args),
    /// Oracle experiments E1/E2 of peak triangulation on the bench-pose cases (uses the truth).
    PeaksProbe(peaks_probe::Args),
    /// Round 2 of peak triangulation: apex location, control points, sliding and basins (uses the truth).
    PeaksApex(peaks_apex::Args),
}

fn main() {
    let cli = Cli::parse();
    let result = match cli.cmd {
        Cmd::Elevation(a) => elevation::run(a),
        Cmd::Synth(a) => synth::run(a),
        Cmd::Panorama(a) => panorama::run(a),
        Cmd::Render(a) => render::run(a),
        Cmd::Overlay(a) => overlay::run(a),
        Cmd::Solve(a) => solve::run(a),
        Cmd::SynthPhoto(a) => synth_photo::run(a),
        Cmd::EvalGeopose3k(a) => geopose3k::run(a),
        Cmd::BenchPose(a) => bench_pose::run(a),
        Cmd::BenchSkyline(a) => bench_skyline::run(a),
        Cmd::VoteProbe(a) => vote_probe::run(a),
        Cmd::AutocpProbe(a) => autocp_probe::run(a),
        Cmd::LakeProbe(a) => lake_probe::run(a),
        Cmd::LakeSearch(a) => lake_search::run(a),
        Cmd::PeaksProbe(a) => peaks_probe::run(a),
        Cmd::PeaksApex(a) => peaks_apex::run(a),
    };
    if let Err(e) = result {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
