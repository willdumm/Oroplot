//! Serves tiles from an elevation file, to look at them in a browser: `serve <dem.pmtiles>`.
use terrain::{PmtilesSource, Terrain};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args().nth(1).ok_or("usage: serve <dem.pmtiles>")?;
    let server = tiles::Server::start(Terrain::new(vec![Box::new(PmtilesSource::open(path)?)], 32 << 20)?, Box::new(|_, _| Ok(None)))?;
    println!("{}", server.address());
    loop {
        std::thread::sleep(std::time::Duration::from_secs(10));
        eprintln!("{:?}", server.stats());
    }
}
