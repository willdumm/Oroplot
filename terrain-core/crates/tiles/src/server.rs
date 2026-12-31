//! A web server for this device only, so that the map can ask for tiles by address on every platform.
//!
//! iOS may take a suspended app's sockets away, so the app calls [`Server::pause`] on the way to
//! the background and [`Server::resume`] on the way back; the address stays the same if it can.

use crate::{contours, slope};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU64, Ordering::Relaxed};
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

struct Shared {
    terrain: Terrain,
    /// Part of every address, so that other apps on the device can't read tiles.
    token: String,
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

/// More requests at once than the map makes; the rest are turned away.
const MOST_OPEN: u64 = 64;

impl Server {
    pub fn start(terrain: Terrain) -> io::Result<Self> {
        let mut seed = [0u8; 16];
        std::fs::File::open("/dev/urandom")?.read_exact(&mut seed)?;
        let token = seed.iter().map(|b| format!("{b:02x}")).collect();
        let shared = Shared { terrain, token, port: AtomicU16::new(0), stats: Mutex::default() };
        let server = Self { shared: Arc::new(shared), listening: Mutex::new(None), open: Arc::default() };
        server.resume()?;
        Ok(server)
    }

    /// Start of every address: `<address>/contours/{z}/{x}/{y}.pbf`, `<address>/slope/{z}/{x}/{y}.png`, `<address>/ping`.
    pub fn address(&self) -> String {
        format!("http://127.0.0.1:{}/{}", self.shared.port.load(Relaxed), self.shared.token)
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
            write!(s, "GET /{}/ping HTTP/1.1\r\n\r\n", self.shared.token)?;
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
    let reply = path.and_then(|p| p.strip_prefix('/')?.strip_prefix(shared.token.as_str())?.strip_prefix('/')).and_then(|p| respond(p, &shared.terrain));
    let (status, kind, body) = match reply {
        Some((kind, body)) => ("200 OK", kind, body),
        None => ("404 Not Found", "text/plain", Vec::new()),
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

fn respond(path: &str, terrain: &Terrain) -> Option<(&'static str, Vec<u8>)> {
    if path == "ping" {
        return Some(("text/plain", b"ok".to_vec()));
    }
    let mut parts = path.split('/');
    let kind = parts.next()?;
    let (z, x, y) = (parts.next()?.parse::<u8>().ok()?, parts.next()?.parse::<u32>().ok()?, parts.next()?);
    let (y, suffix) = y.split_once('.')?;
    let y = y.parse::<u32>().ok()?;
    if parts.next().is_some() || z > 20 || x >> z != 0 || y >> z != 0 {
        return None;
    }
    let id = TileId::new(z, x, y);
    match (kind, suffix) {
        ("contours", "pbf") => Some(("application/x-protobuf", contours::tile(terrain, id))),
        ("slope", "png") => Some(("image/png", slope::tile(terrain, id))),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use terrain::synthetic::{peaks_fn, terrain_from_fn, test_range};

    fn server() -> Server {
        Server::start(terrain_from_fn(peaks_fn(300.0, test_range(-121.7, 46.8)), 12)).unwrap()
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
    fn moves_when_its_port_is_taken() {
        let s = server();
        s.pause();
        let _other = TcpListener::bind((Ipv4Addr::LOCALHOST, s.shared.port.load(Relaxed))).unwrap();
        assert!(s.resume().unwrap());
        assert!(get(&s.address(), "ping").unwrap().0.starts_with("HTTP/1.1 200"));
    }
}
