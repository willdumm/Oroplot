//! A web server for this device only, so that the map can ask for tiles by address on every platform.
//!
//! iOS may take a suspended app's sockets away, so the app calls [`Server::pause`] on the way to
//! the background and [`Server::resume`] on the way back; the address stays the same if it can.

use crate::{contours, slope, Gap};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};
use terrain::{Terrain, TileId};

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Stats {
    pub tiles: u64,
    pub refused: u64,
    /// Time spent making tiles.
    pub busy_ms: f64,
    pub slowest_ms: f64,
    pub starts: u64,
}

/// Tiles made elsewhere, by layer: `None` if there is no such tile, an error if it may be there on another try.
pub type Files = dyn Fn(&str, TileId) -> Result<Option<Vec<u8>>, String> + Send + Sync;

struct Shared {
    terrain: Terrain,
    files: Box<Files>,
    /// Part of every address, so that other apps on the device can't read tiles.
    token: String,
    /// Also part of every address, see [`Server::renew`]. Answers don't depend on it.
    round: AtomicU32,
    port: AtomicU16,
    stats: Mutex<Stats>,
}

struct Listening {
    thread: JoinHandle<()>,
    stop: Arc<AtomicBool>,
    port: u16,
}

pub struct Server {
    shared: Arc<Shared>,
    listening: Mutex<Option<Listening>>,
    /// Requests being answered.
    open: Arc<AtomicU64>,
}

/// More requests at once than the map makes; the rest are turned away. Those that the map gave up still count until they
/// are answered, and on a weak signal they wait long: they must not keep saved tiles from the map.
const MOST_OPEN: u64 = 256;

impl Server {
    pub fn start(terrain: Terrain, files: Box<Files>) -> io::Result<Self> {
        let mut seed = [0u8; 16];
        std::fs::File::open("/dev/urandom")?.read_exact(&mut seed)?;
        let token = seed.iter().map(|b| format!("{b:02x}")).collect();
        let shared = Shared { terrain, files, token, round: AtomicU32::new(0), port: AtomicU16::new(0), stats: Mutex::default() };
        let server = Self { shared: Arc::new(shared), listening: Mutex::new(None), open: Arc::default() };
        server.resume()?;
        Ok(server)
    }

    /// Elevation that was absent may be there now: an area was saved, or the network is back.
    pub fn forget_absent(&self) {
        self.shared.terrain.forget_absent();
    }

    /// Gives the tiles another address. The map keeps a tile that was absent for as long as its address stays, also when
    /// its style is loaded again.
    pub fn renew(&self) {
        self.shared.round.fetch_add(1, Relaxed);
    }

    /// Start of every address: `<address>/contours/{z}/{x}/{y}.pbf`, `<address>/slope/{z}/{x}/{y}.png`,
    /// `<address>/file/<layer>/{z}/{x}/{y}`, `<address>/ping`.
    pub fn address(&self) -> String {
        format!("http://127.0.0.1:{}/{}/{}", self.shared.port.load(Relaxed), self.shared.token, self.shared.round.load(Relaxed))
    }

    pub fn stats(&self) -> Stats {
        self.shared.stats.lock().unwrap().clone()
    }

    /// Stops listening and waits until the port is free.
    pub fn pause(&self) {
        stop(&mut self.listening.lock().unwrap());
    }

    /// Listens again if it isn't, on the same port if possible. True if the address changed.
    pub fn resume(&self) -> io::Result<bool> {
        let mut listening = self.listening.lock().unwrap();
        if listening.as_ref().is_some_and(|l| !l.thread.is_finished() && self.answers()) {
            return Ok(false);
        }
        stop(&mut listening);
        let before = self.shared.port.load(Relaxed);
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, before)).or_else(|_| TcpListener::bind((Ipv4Addr::LOCALHOST, 0)))?;
        let port = listener.local_addr()?.port();
        self.shared.port.store(port, Relaxed);
        self.shared.stats.lock().unwrap().starts += 1;
        let (shared, open, stop) = (self.shared.clone(), self.open.clone(), Arc::new(AtomicBool::new(false)));
        let stopped = stop.clone();
        let thread = std::thread::Builder::new().name("tiles".into()).spawn(move || accept(listener, shared, open, stopped))?;
        *listening = Some(Listening { thread, stop, port });
        Ok(before != 0 && before != port)
    }

    /// Whether a real request gets an answer.
    fn answers(&self) -> bool {
        let ask = || -> io::Result<bool> {
            let mut s = connect(self.shared.port.load(Relaxed))?;
            write!(s, "GET /{}/0/ping HTTP/1.1\r\n\r\n", self.shared.token)?;
            let mut start = [0; 12];
            s.read_exact(&mut start)?;
            Ok(&start == b"HTTP/1.1 200")
        };
        ask().unwrap_or(false)
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        self.pause();
    }
}

fn connect(port: u16) -> io::Result<TcpStream> {
    let s = TcpStream::connect_timeout(&(Ipv4Addr::LOCALHOST, port).into(), Duration::from_millis(300))?;
    s.set_read_timeout(Some(Duration::from_millis(500)))?;
    Ok(s)
}

fn stop(listening: &mut Option<Listening>) {
    if let Some(l) = listening.take() {
        l.stop.store(true, Relaxed);
        // `accept` only looks at the flag after a connection. If none can be made the socket is dead,
        // and waiting for the thread could take forever.
        if l.thread.is_finished() || connect(l.port).is_ok() {
            let _ = l.thread.join();
        }
    }
}

fn accept(listener: TcpListener, shared: Arc<Shared>, open: Arc<AtomicU64>, stop: Arc<AtomicBool>) {
    let mut failures = 0;
    while !stop.load(Relaxed) {
        let Ok((stream, _)) = listener.accept() else {
            // Now and then a caller gives up early; again and again means the socket is gone.
            failures += 1;
            if failures > 20 {
                return;
            }
            std::thread::sleep(Duration::from_millis(5));
            continue;
        };
        failures = 0;
        if stop.load(Relaxed) {
            return;
        }
        if open.fetch_add(1, Relaxed) >= MOST_OPEN {
            open.fetch_sub(1, Relaxed);
            shared.stats.lock().unwrap().refused += 1;
            continue;
        }
        let (shared, done) = (shared.clone(), Finished(open.clone()));
        // If no thread can be made, dropping the closure closes the connection and counts it as finished.
        let _ = std::thread::Builder::new().spawn(move || {
            let _done = done;
            let _ = answer(stream, &shared);
        });
    }
}

struct Finished(Arc<AtomicU64>);
impl Drop for Finished {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Relaxed);
    }
}

fn answer(mut stream: TcpStream, shared: &Shared) -> io::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(5)))?;
    stream.set_write_timeout(Some(Duration::from_secs(5)))?;
    let mut reader = BufReader::new((&stream).take(16 * 1024));
    let mut line = String::new();
    reader.read_line(&mut line)?;
    let mut header = String::new();
    while reader.read_line(&mut header)? > 2 {
        header.clear();
    }
    let path = line.strip_prefix("GET ").and_then(|l| l.split(' ').next());
    let t = Instant::now();
    let asked = path.and_then(|p| Some(p.strip_prefix('/')?.strip_prefix(shared.token.as_str())?.strip_prefix('/')?.split_once('/')?.1));
    let reply = asked.map_or(Ok(None), |p| respond(p, shared));
    let (status, kind, body) = match reply {
        Ok(Some((kind, body))) => ("200 OK", kind, body),
        Ok(None) => ("404 Not Found", "text/plain", Vec::new()),
        // After this the map tries again every few seconds. After a 503 it would wait twice as long each time, and the
        // map would stay gray for minutes once the network is back.
        Err(e) => ("429 Too Many Requests\r\nRetry-After: 5", "text/plain", e.into_bytes()),
    };
    if kind != "text/plain" {
        let (ms, mut s) = (t.elapsed().as_secs_f64() * 1e3, shared.stats.lock().unwrap());
        s.tiles += 1;
        s.busy_ms += ms;
        s.slowest_ms = s.slowest_ms.max(ms);
    }
    write!(stream, "HTTP/1.1 {status}\r\nContent-Type: {kind}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n", body.len())?;
    stream.write_all(&body)
}

type Reply = Option<(&'static str, Vec<u8>)>;

fn respond(path: &str, shared: &Shared) -> Result<Reply, String> {
    if path == "ping" {
        return Ok(Some(("text/plain", b"ok".to_vec())));
    }
    if let Some((layer, id)) = path.strip_prefix("file/").and_then(|p| p.split_once('/')) {
        let Some(id) = tile_id(id) else { return Ok(None) };
        return Ok((shared.files)(layer, id)?.map(|bytes| ("application/octet-stream", bytes)));
    }
    let (Some((kind, rest)), Some((_, suffix))) = (path.split_once('/'), path.rsplit_once('.')) else { return Ok(None) };
    let Some(id) = rest.strip_suffix(suffix).and_then(|r| tile_id(r.strip_suffix('.')?)) else { return Ok(None) };
    let (mime, tile) = match (kind, suffix) {
        ("contours", "pbf") => ("application/x-protobuf", contours::tile(&shared.terrain, id)),
        ("slope", "png") => ("image/png", slope::tile(&shared.terrain, id)),
        _ => return Ok(None),
    };
    let tile = tile.map_err(|Gap| {
        // So that another try loads it again.
        shared.terrain.forget_absent();
        "elevation is missing"
    })?;
    Ok(Some((mime, tile)))
}

/// `z/x/y`
fn tile_id(path: &str) -> Option<TileId> {
    let mut parts = path.split('/');
    let (z, x, y) = (parts.next()?.parse::<u8>().ok()?, parts.next()?.parse::<u32>().ok()?, parts.next()?.parse::<u32>().ok()?);
    (parts.next().is_none() && z <= 20 && x >> z == 0 && y >> z == 0).then(|| TileId::new(z, x, y))
}

#[cfg(test)]
mod tests {
    use super::*;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};

    fn server() -> Server {
        Server::start(terrain_from_fn(peaks_fn(300.0, test_range(-121.7, 46.8)), 12), Box::new(|_, _| Ok(None))).unwrap()
    }

    fn get(address: &str, path: &str) -> io::Result<(String, Vec<u8>)> {
        let rest = address.strip_prefix("http://").unwrap();
        let (host, token) = rest.split_once('/').unwrap();
        let mut s = TcpStream::connect(host)?;
        write!(s, "GET /{token}/{path} HTTP/1.1\r\nHost: {host}\r\n\r\n")?;
        let mut all = Vec::new();
        s.read_to_end(&mut all)?;
        let end = all.windows(4).position(|w| w == b"\r\n\r\n").ok_or(io::ErrorKind::UnexpectedEof)?;
        Ok((String::from_utf8_lossy(&all[..end]).into_owned(), all[end + 4..].to_vec()))
    }

    fn tile_at(lon: f64, lat: f64, z: u8) -> (u32, u32) {
        let n = (1u32 << z) as f64;
        ((terrain::tile::mercator_x(lon) * n) as u32, (terrain::tile::mercator_y(lat) * n) as u32)
    }

    #[test]
    fn serves_tiles_only_to_those_who_know_the_token() {
        let s = server();
        let (x, y) = tile_at(-121.7, 46.8, 12);
        let (head, body) = get(&s.address(), &format!("contours/12/{x}/{y}.pbf")).unwrap();
        assert!(head.starts_with("HTTP/1.1 200") && body.len() > 200, "{head} {}", body.len());
        let (head, body) = get(&s.address(), &format!("slope/12/{x}/{y}.png")).unwrap();
        assert!(head.contains("image/png") && body.starts_with(b"\x89PNG"), "{head}");
        for bad in ["contours/12/9999/1.pbf", "slope/12/1/1.pbf", "contours/12/1", "x", "contours/99/1/1.pbf"] {
            assert!(get(&s.address(), bad).unwrap().0.starts_with("HTTP/1.1 404"), "{bad}");
        }
        let other = format!("http://127.0.0.1:{}/wrong", s.shared.port.load(Relaxed));
        assert!(get(&other, "ping").unwrap().0.starts_with("HTTP/1.1 404"));
        assert_eq!(s.stats().tiles, 2);
    }

    #[test]
    fn passes_files_on_and_says_when_to_try_again() {
        struct Lost;
        impl terrain::TileSource for Lost {
            fn min_zoom(&self) -> u8 {
                0
            }
            fn max_zoom(&self) -> u8 {
                12
            }
            fn tile_size(&self) -> u32 {
                512
            }
            fn fetch(&self, _: TileId) -> Result<Option<terrain::ElevationTile>, terrain::TerrainError> {
                Err(terrain::TerrainError::Config("no signal".into()))
            }
        }
        let files = |layer: &str, id: TileId| match id.z {
            1 => Ok(Some(format!("{layer} {}", id.x).into_bytes())),
            2 => Ok(None),
            _ => Err("no signal".to_string()),
        };
        let s = Server::start(Terrain::new(vec![Box::new(Lost)], 1 << 20).unwrap(), Box::new(files)).unwrap();
        let ask = |path: &str| get(&s.address(), path).unwrap();
        assert_eq!(ask("file/map/1/1/0").1, b"map 1");
        assert!(ask("file/map/2/1/0").0.starts_with("HTTP/1.1 404"));
        let later = ask("file/map/3/1/0").0;
        assert!(later.starts_with("HTTP/1.1 429") && later.contains("Retry-After: 5"), "{later}");
        for _ in 0..2 {
            assert!(ask("contours/12/1/1.pbf").0.starts_with("HTTP/1.1 429"), "each time, as the gap isn't kept");
        }
    }

    /// On a weak signal many loads fail at once, and saved tiles must not pay for the others.
    #[test]
    fn only_a_tile_that_needs_lost_elevation_is_made_again() {
        struct HalfLost;
        impl terrain::TileSource for HalfLost {
            fn min_zoom(&self) -> u8 {
                0
            }
            fn max_zoom(&self) -> u8 {
                12
            }
            fn tile_size(&self) -> u32 {
                4
            }
            fn fetch(&self, id: TileId) -> Result<Option<terrain::ElevationTile>, terrain::TerrainError> {
                if id.x >= (1 << id.z) / 2 {
                    return Err(terrain::TerrainError::Config("no signal".into()));
                }
                Ok(Some(terrain::ElevationTile { size: 4, data: vec![7.0; 16] }))
            }
        }
        let s = Server::start(Terrain::new(vec![Box::new(HalfLost)], 1 << 20).unwrap(), Box::new(|_, _| Ok(None))).unwrap();
        let ask = |path: &str| get(&s.address(), path).unwrap().0;
        // Lost for a request that is still going on.
        assert!(s.shared.terrain.tile(TileId::new(9, 400, 9)).is_none());
        assert!(ask("contours/10/10/18.pbf").starts_with("HTTP/1.1 200"), "needs none of it");
        assert!(ask("contours/10/800/18.pbf").starts_with("HTTP/1.1 429"));
        assert!(ask("slope/10/511/18.png").starts_with("HTTP/1.1 429"), "its border is lost");
    }

    /// Each tile without data once cost a search of all zooms for every point, and kept saved tiles waiting.
    #[test]
    fn a_tile_without_data_looks_for_it_once() {
        struct Nothing;
        impl terrain::TileSource for Nothing {
            fn min_zoom(&self) -> u8 {
                0
            }
            fn max_zoom(&self) -> u8 {
                14
            }
            fn tile_size(&self) -> u32 {
                512
            }
            fn fetch(&self, _: TileId) -> Result<Option<terrain::ElevationTile>, terrain::TerrainError> {
                Ok(None)
            }
        }
        // Room for four tiles, so that looking again would load again.
        let t = Terrain::new(vec![Box::new(Nothing)], 1).unwrap();
        assert!(crate::heights(&t, TileId::new(14, 5, 5), 9, |i| i as f64 / 8.0).unwrap().iter().all(|h| h.is_nan()));
        assert_eq!(t.tile_loads(), 14);
    }

    #[test]
    fn comes_back_at_the_same_address() {
        let s = server();
        let address = s.address();
        assert!(!s.resume().unwrap());
        assert_eq!(s.stats().starts, 1, "a running server is left alone");
        for _ in 0..3 {
            s.pause();
            assert!(get(&address, "ping").is_err());
            assert!(!s.resume().unwrap());
            assert!(get(&address, "ping").unwrap().0.starts_with("HTTP/1.1 200"));
        }
        assert_eq!((s.address(), s.stats().starts), (address, 4));
    }

    #[test]
    fn a_renewed_address_is_another_one_and_the_old_one_still_works() {
        let s = server();
        let before = s.address();
        s.renew();
        assert_ne!(s.address(), before);
        for address in [before, s.address()] {
            assert!(get(&address, "ping").unwrap().0.starts_with("HTTP/1.1 200"));
        }
        assert!(!s.resume().unwrap(), "still the same server");
    }

    #[test]
    fn moves_when_its_port_is_taken() {
        let s = server();
        s.pause();
        let _other = TcpListener::bind((Ipv4Addr::LOCALHOST, s.shared.port.load(Relaxed))).unwrap();
        assert!(s.resume().unwrap());
        assert!(get(&s.address(), "ping").unwrap().0.starts_with("HTTP/1.1 200"));
    }
}
