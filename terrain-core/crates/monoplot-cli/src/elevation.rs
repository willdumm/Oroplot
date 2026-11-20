use crate::common::{Res, TerrainArgs};
use clap::Args as ClapArgs;

#[derive(ClapArgs)]
pub struct Args {
    #[command(flatten)]
    terrain: TerrainArgs,
    /// Longitude in degrees.
    #[arg(allow_negative_numbers = true)]
    lon: f64,
    /// Latitude in degrees.
    #[arg(allow_negative_numbers = true)]
    lat: f64,
}

pub fn run(a: Args) -> Res<()> {
    let terrain = a.terrain.load()?;
    match terrain.elevation(a.lon, a.lat) {
        Some(h) => println!("{h:.2}"),
        None => return Err(format!("no terrain data at lon {}, lat {}", a.lon, a.lat).into()),
    }
    Ok(())
}
