//! Times the tile server with a saved area and no network, as the map would use it: the area, far away, and back.
//!   cargo run --release -p mobile-ffi --example roam -- <layers.json> <folder of areas> <lat> <lon> [ms until a request fails]
use mobile_ffi::{Areas, Fetcher, Reply, Signal, TileServer};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

static ASKED: AtomicUsize = AtomicUsize::new(0);
static WAIT: AtomicUsize = AtomicUsize::new(200);
struct Dead;
impl Fetcher for Dead {
    fn missed(&self, _: String) {}
    fn fetch(&self, _: String, _: u64, _: u64) -> Reply {
        ASKED.fetch_add(1, Relaxed);
        std::thread::sleep(Duration::from_millis(WAIT.load(Relaxed) as u64));
        Reply { status: 0, etag: None, bytes: vec![] }
    }
}

fn screen(lat: f64, lon: f64, z: u8) -> Vec<String> {
    let n = (1u32 << z) as f64;
    let (x, y) = ((terrain::tile::mercator_x(lon) * n) as u32, (terrain::tile::mercator_y(lat) * n) as u32);
    let mut all = vec![];
    for dy in 0..4 {
        for dx in 0..3 {
            let t = format!("{z}/{}/{}", x + dx - 1, y + dy - 2);
            all.extend([format!("file/map/{t}"), format!("file/terrain/{t}")]);
            if z >= 10 {
                all.push(format!("contours/{t}.pbf"));
            }
        }
    }
    all
}

/// 20 at a time, like MapLibre. `quit`: hang up without waiting for the answer.
fn ask(address: &str, paths: &[String], quit: bool) -> String {
    let (host, token) = address.strip_prefix("http://").unwrap().split_once('/').unwrap();
    let (next, tally, t) = (AtomicUsize::new(0), Mutex::new((0, 0, 0, 0u128)), Instant::now());
    std::thread::scope(|s| {
        for _ in 0..20 {
            s.spawn(|| while let Some(p) = paths.get(next.fetch_add(1, Relaxed)) {
                let (one, mut out) = (Instant::now(), Vec::new());
                let Ok(mut c) = TcpStream::connect(host) else { continue };
                let _ = write!(c, "GET /{token}/{p} HTTP/1.1\r\n\r\n");
                if !quit {
                    let _ = c.read_to_end(&mut out);
                }
                let mut a = tally.lock().unwrap();
                match out.get(9..12) {
                    Some(b"200") => a.0 += 1,
                    Some(b"404") => a.1 += 1,
                    _ => a.2 += 1,
                }
                a.3 = a.3.max(one.elapsed().as_millis());
            });
        }
    });
    let a = tally.into_inner().unwrap();
    format!("{:5} ms, 200: {}, 404: {}, other: {}, slowest {} ms", t.elapsed().as_millis(), a.0, a.1, a.2, a.3)
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (lat, lon) = (a[3].parse::<f64>().unwrap(), a[4].parse::<f64>().unwrap());
    a.get(5).inspect(|ms| WAIT.store(ms.parse().unwrap(), Relaxed));
    let areas = Arc::new(Areas::new(a[2].clone(), std::fs::read_to_string(&a[1]).unwrap(), Arc::new(Dead)).unwrap());
    for (name, net) in [("no network", 0), ("network that never answers", 1)] {
        println!("== {name}");
        areas.set_phone(if net == 0 { Signal::None } else { Signal::Wifi }, u64::MAX, "2027-01-01".into());
        let server = TileServer::new(Arc::clone(&areas)).unwrap();
        let (address, asked) = (server.address(), ASKED.load(Relaxed));
        for z in [9, 12] {
            println!("z{z} area     {}", ask(&address, &screen(lat, lon, z), false));
            println!("z{z} far      {}", ask(&address, &screen(lat + 3.0, lon + 9.0, z), false));
            println!("z{z} back     {}", ask(&address, &screen(lat, lon, z), false));
            for i in 0..12 {
                ask(&address, &screen(lat + 0.3 * i as f64, lon + 0.5 * i as f64, z), true);
            }
            println!("z{z} after a fling {}", ask(&address, &screen(lat, lon, z), false));
        }
        println!("refused {}, internet requests {}", server.stats().refused, ASKED.load(Relaxed) - asked);
    }
}
