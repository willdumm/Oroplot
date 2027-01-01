//! Saves an area on a computer, as the app does on a phone. Fetches with `curl`.
//!   cargo run --release -p app-core --example save_area -- <layers.json> <folder> <level> <width, km> <lat> <lon>
//!   cargo run --release -p app-core --example save_area -- <layers.json> <folder> <level> <shape.json>
use app_core::areas::*;
use std::path::Path;
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

type Res<T> = Result<T, String>;

/// The bytes and version of a range, or `None` if there is no such file. Tries three times; curl's own way to do
/// that would put the second answer behind half of the first.
fn get(r: &ByteRange) -> Res<Option<(Vec<u8>, Option<String>)>> {
    get_once(r).or_else(|_| get_once(r)).or_else(|_| get_once(r))
}

fn get_once(ByteRange { url, offset, length, .. }: &ByteRange) -> Res<Option<(Vec<u8>, Option<String>)>> {
    let range = format!("{offset}-{}", offset + length - 1);
    let out = Command::new("curl").args(["-sS", "--max-time", "120", "-D", "/dev/stderr", "-r", &range, url]).output();
    let out = out.map_err(|e| format!("curl: {e}"))?;
    let head = String::from_utf8_lossy(&out.stderr).to_string();
    let status = head.lines().filter(|l| l.starts_with("HTTP/")).next_back().and_then(|l| l.split(' ').nth(1));
    let etag = head.lines().find_map(|l| l.to_ascii_lowercase().starts_with("etag:").then(|| l[5..].trim().to_string()));
    match status {
        Some("206") if out.status.success() && out.stdout.len() as u64 <= *length => Ok(Some((out.stdout, etag))),
        Some("404") => Ok(None),
        _ => Err(format!("{url}: {head}")),
    }
}

/// Runs `f` on all items, eight at a time.
fn side_by_side<T: Sync>(items: &[T], f: impl Fn(&T) -> Res<()> + Sync) -> Res<()> {
    let next = AtomicUsize::new(0);
    std::thread::scope(|s| {
        let work = || std::iter::from_fn(|| items.get(next.fetch_add(1, Ordering::Relaxed))).try_for_each(&f);
        let threads: Vec<_> = (0..8).map(|_| s.spawn(work)).collect();
        threads.into_iter().try_for_each(|t| t.join().expect("a fetch crashed"))
    })
}

fn main() -> Res<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let read = |path: &str| std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"));
    let [layers, folder, level, rest @ ..] = &args[..] else { return Err("see the top of save_area.rs".into()) };
    let shape = match rest {
        [file] => serde_json::from_str(&read(file)?).map_err(|e| format!("{file}: {e}"))?,
        [width, lat, lon] => {
            let number = |s: &String| s.parse::<f64>().map_err(|e| format!("{s}: {e}"));
            let (lat, lon) = (number(lat)?, number(lon)?);
            let point = Shape { corners: vec![[lon, lat]; 3], rect: true };
            let [w, s, e, n] = point.bounds(number(width)? / 2.0);
            Shape::rect(w, s, e, n)
        }
        _ => return Err("see the top of save_area.rs".into()),
    };

    let (planner, t, mut asked) = (Planner::new(&read(layers)?)?, Instant::now(), 0);
    let survey = loop {
        match planner.survey(&shape)? {
            Answer::Ready(s) => break s,
            Answer::Need(need) => {
                asked += need.len();
                side_by_side(&need, |q| {
                    match get(q)? {
                        Some((bytes, etag)) => planner.give(q, bytes, etag),
                        None => {
                            planner.absent(&q.url);
                            Ok(())
                        }
                    }
                })?;
            }
        }
    };
    println!("survey: {asked} requests, {:.1} s", t.elapsed().as_secs_f64());
    for level in ["light", "standard", "fine"] {
        let mb = |layer| survey.bytes(layer, level) as f64 / 1e6;
        println!("  {level}: map {:.1} MB, terrain {:.1} MB", mb("map"), mb("terrain"));
    }

    let folder = Path::new(folder);
    let name = folder.file_name().unwrap_or_default().to_string_lossy().to_string();
    let layers = vec!["map".into(), "terrain".into()];
    let day = Command::new("date").arg("+%F").output().map_err(|e| e.to_string())?;
    let saved = String::from_utf8_lossy(&day.stdout).trim().to_string();
    let job = survey.job(Choice { id: name.clone(), name, level: level.clone(), layers, saved })?;
    let (t, download) = (Instant::now(), Download::start(folder, job)?);
    let wants = download.wants();
    side_by_side(&wants, |(id, w)| {
        let (bytes, etag) = get(w)?.ok_or_else(|| format!("{} is gone", w.url))?;
        if etag != w.etag {
            return Err(format!("{} changed", w.url));
        }
        download.give(*id, &bytes)
    })?;
    let read = download.progress().of as f64 / 1e6;
    let area = download.finish()?;
    println!("download: {} requests, {read:.1} MB read, {:.1} s", wants.len(), t.elapsed().as_secs_f64());
    for l in area.layers {
        println!("  {}: {:.1} MB", l.file, l.bytes as f64 / 1e6);
    }
    Ok(())
}
