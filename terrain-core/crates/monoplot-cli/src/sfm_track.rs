//! `sfm-track`: frame-to-frame feature tracks for a short video clip.
//!
//! The tracker is `sfm_core::track`; here are the frame loaders. Pyramidal Lucas–Kanade (KLT) on grayscale frames. Corners (Shi–Tomasi, or
//! Hessian saddle points with `--detector saddle`) are detected one per grid cell and refilled each frame wherever a cell has no
//! live track, so tracks stay spread over the image. A track ends when it
//! leaves the image, when its patch stops matching (mean absolute error after
//! removing the patch mean), or when tracking back from the new frame does not
//! return to within `--fb-max` px of where it started (forward–backward check).
//!
//! Output `tracks.csv`: a header line `# width height` and one line
//! `# frames name,name,...`, then `track,frame,u,v` rows (pixel centres at
//! integer + 0.5, as in COLMAP).

use crate::common::Res;
use clap::Args as ClapArgs;
use sfm_core::track::{self, Options, Pyramid, Tracker};
use std::fs;
use std::path::PathBuf;
use std::time::Instant;

#[derive(ClapArgs)]
pub struct Args {
    /// Directory of frames (PNG or JPEG), processed in name order.
    #[arg(long, required_unless_present = "video", conflicts_with = "video")]
    frames: Option<PathBuf>,
    /// Video file, decoded by ffmpeg to grey frames over a pipe (no frame files). Frames are
    /// named f001.png, f002.png, ... in tracks.csv, as `ffmpeg ... f%03d.png` would name them.
    #[arg(long)]
    video: Option<PathBuf>,
    /// ffmpeg executable for --video (ffprobe, for --step, is looked up next to it).
    #[arg(long, default_value = "ffmpeg")]
    ffmpeg: String,
    /// Track only the frames `sfm-ba --frame-step N` keeps: every Nth counted from the middle
    /// frame, plus the first and last. tracks.csv still lists every frame.
    #[arg(long, default_value_t = 1)]
    step: usize,
    /// Only use names starting with this prefix (e.g. "f" to skip a still in the same folder).
    #[arg(long, default_value = "")]
    prefix: String,
    /// Output CSV.
    #[arg(long)]
    out: PathBuf,
    /// Grid cell size for detection (px); at most one new corner per cell.
    #[arg(long, default_value_t = 40)]
    cell: usize,
    /// Pyramid levels above full resolution.
    #[arg(long, default_value_t = 2)]
    levels: usize,
    /// Half-width of the tracking window (px).
    #[arg(long, default_value_t = 7)]
    half: i32,
    /// Forward–backward error limit (px).
    #[arg(long, default_value_t = 0.5)]
    fb_max: f64,
    /// Refine each position against the track's first patch, ending the track if that moves
    /// it more than this (px); 0 = plain frame-to-frame tracking (drifts).
    #[arg(long, default_value_t = 1.5)]
    anchor_max: f32,
    /// Patch mismatch limit: mean absolute error (grey levels 0-255) after removing the mean.
    #[arg(long, default_value_t = 10.0)]
    err_max: f32,
    /// Keypoint detector: Shi–Tomasi (min eigenvalue of the structure tensor) or saddle points
    /// (negative Hessian determinant, located to sub-pixel at the gradient zero).
    #[arg(long, value_enum, default_value_t = Detector::ShiTomasi)]
    detector: Detector,
    /// Corner strength floor, relative to the strongest corner in the frame.
    #[arg(long, default_value_t = 0.01)]
    quality: f32,
    /// Rectangles X0,Y0,X1,Y1 (px) where no corners are detected; repeatable.
    #[arg(long, allow_hyphen_values = true)]
    mask: Vec<String>,
    /// Rayon threads.
    #[arg(long, default_value_t = 2)]
    threads: usize,
}

#[derive(clap::ValueEnum, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Detector {
    ShiTomasi,
    Saddle,
}

impl From<Detector> for track::Detector {
    fn from(d: Detector) -> Self {
        match d {
            Detector::ShiTomasi => Self::ShiTomasi,
            Detector::Saddle => Self::Saddle,
        }
    }
}

/// 8-bit grey pixels, row-major.
struct Gray {
    w: usize,
    h: usize,
    d: Vec<u8>,
}

fn load_gray(path: &std::path::Path) -> Res<Gray> {
    let img = image::open(path)
        .map_err(|e| format!("{}: {e}", path.display()))?
        .into_luma8();
    Ok(Gray {
        w: img.width() as usize,
        h: img.height() as usize,
        d: img.into_raw(),
    })
}

/// Video frame count from the container (ffprobe next to `ffmpeg`, else on PATH).
fn probe_frame_count(ffmpeg: &str, video: &std::path::Path) -> Res<usize> {
    let probe = match ffmpeg.strip_suffix("ffmpeg") {
        Some(dir) if !dir.is_empty() => format!("{dir}ffprobe"),
        _ => "ffprobe".to_string(),
    };
    let out = std::process::Command::new(&probe)
        .args(["-v", "error", "-select_streams", "v:0", "-count_packets"])
        .args(["-show_entries", "stream=nb_read_packets", "-of", "csv=p=0"])
        .arg(video)
        .output()
        .map_err(|e| format!("{probe}: {e}"))?;
    let s = String::from_utf8_lossy(&out.stdout);
    // csv output can carry trailing empty fields ("87,").
    s.split(|c: char| c == ',' || c.is_whitespace())
        .find(|t| !t.is_empty())
        .unwrap_or("")
        .parse()
        .map_err(|_| format!("{probe}: no frame count for {} ({s:?})", video.display()).into())
}

/// Reads one binary 8-bit PGM (P5) from a stream; `None` at a clean end of stream.
fn read_pgm(r: &mut impl std::io::BufRead) -> Res<Option<Gray>> {
    let mut fields: Vec<String> = Vec::new();
    let mut tok = Vec::new();
    // Header: magic, width, height, maxval, separated by whitespace (comments start with '#'),
    // then exactly one whitespace byte before the pixels.
    while fields.len() < 4 {
        let mut b = [0u8];
        if r.read(&mut b)? == 0 {
            return if fields.is_empty() && tok.is_empty() {
                Ok(None)
            } else {
                Err("truncated PGM header".into())
            };
        }
        if b[0] == b'#' && tok.is_empty() {
            r.read_until(b'\n', &mut Vec::new())?;
        } else if b[0].is_ascii_whitespace() {
            if !tok.is_empty() {
                fields.push(String::from_utf8_lossy(&tok).into_owned());
                tok.clear();
            }
        } else {
            tok.push(b[0]);
        }
    }
    let num = |i: usize| {
        fields[i]
            .parse::<usize>()
            .map_err(|_| format!("bad PGM header {fields:?}"))
    };
    if fields[0] != "P5" || num(3)? > 255 {
        return Err(format!("expected an 8-bit P5 PGM, got {fields:?}").into());
    }
    let (w, h) = (num(1)?, num(2)?);
    let mut buf = vec![0u8; w * h];
    r.read_exact(&mut buf)?;
    Ok(Some(Gray { w, h, d: buf }))
}

pub fn run(a: Args) -> Res<()> {
    let t0 = Instant::now();
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build()?;
    let mut names: Vec<String> = match &a.frames {
        Some(dir) => fs::read_dir(dir)?
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| {
                let l = n.to_lowercase();
                n.starts_with(&a.prefix)
                    && (l.ends_with(".png") || l.ends_with(".jpg") || l.ends_with(".jpeg"))
            })
            .collect(),
        None => Vec::new(),
    };
    names.sort();
    if a.frames.is_some() && names.len() < 2 {
        return Err("need at least two frames".into());
    }
    let masks: Vec<[f32; 4]> = a
        .mask
        .iter()
        .map(|m| {
            let v: Vec<f32> = m
                .split(',')
                .map(|t| t.trim().parse().unwrap_or(0.0))
                .collect();
            if v.len() == 4 {
                Ok([v[0], v[1], v[2], v[3]])
            } else {
                Err(format!("--mask X0,Y0,X1,Y1, got '{m}'"))
            }
        })
        .collect::<Result<_, _>>()?;

    // Frames to track: all, or with --step the ones sfm-ba --frame-step keeps (every step-th
    // counted from the middle frame, plus the first and last), which needs the frame count.
    let n_known = match (&a.frames, &a.video) {
        (Some(_), _) => Some(names.len()),
        (None, Some(video)) if a.step > 1 => Some(probe_frame_count(&a.ffmpeg, video)?),
        _ => None,
    };
    let step = a.step.max(1);
    let keep = move |k: usize| match n_known {
        Some(n) if step > 1 => k == 0 || k + 1 == n || k.abs_diff(n / 2) % step == 0,
        _ => true,
    };
    // Decode frames and build pyramids of the kept ones on a separate thread, ahead of the
    // tracking. The loader returns the number of frames in the clip.
    let (tx, rx) = std::sync::mpsc::sync_channel::<Result<(usize, Pyramid), String>>(2);
    let levels = a.levels;
    let send = move |k: usize, g: Res<Gray>| {
        tx.send(
            g.and_then(|g| Ok((k, Pyramid::new(g.w, g.h, &g.d, levels)?)))
                .map_err(|e| e.to_string()),
        )
        .is_ok()
    };
    let loader: std::thread::JoinHandle<Result<usize, String>> = match (&a.frames, &a.video) {
        (Some(dir), _) => {
            let (dir, list) = (dir.clone(), names.clone());
            std::thread::spawn(move || {
                for (k, n) in list.iter().enumerate() {
                    if keep(k) && !send(k, load_gray(&dir.join(n))) {
                        break;
                    }
                }
                Ok(list.len())
            })
        }
        (None, Some(video)) => {
            let mut child = std::process::Command::new(&a.ffmpeg)
                .args(["-v", "error", "-i"])
                .arg(video)
                .args([
                    "-map",
                    "0:v:0",
                    "-fps_mode",
                    "passthrough",
                    "-f",
                    "image2pipe",
                    "-c:v",
                    "pgm",
                    "-pix_fmt",
                    "gray",
                    "-",
                ])
                .stdout(std::process::Stdio::piped())
                .spawn()
                .map_err(|e| format!("{}: {e}", a.ffmpeg))?;
            let out = child.stdout.take().expect("piped stdout");
            std::thread::spawn(move || {
                let mut r = std::io::BufReader::with_capacity(1 << 20, out);
                let mut k = 0;
                loop {
                    match read_pgm(&mut r) {
                        Ok(Some(g)) => {
                            if keep(k) && !send(k, Ok(g)) {
                                break;
                            }
                            k += 1;
                        }
                        Ok(None) => break,
                        Err(e) => {
                            send(k, Err(e));
                            break;
                        }
                    }
                }
                drop(r);
                let st = child.wait().map_err(|e| e.to_string())?;
                if !st.success() {
                    Err(format!("ffmpeg: {st}"))
                } else if n_known.is_some_and(|n| n != k) {
                    Err(format!(
                        "ffprobe counted {n_known:?} frames, ffmpeg decoded {k}"
                    ))
                } else {
                    Ok(k)
                }
            })
        }
        (None, None) => unreachable!("clap requires --frames or --video"),
    };
    let mut tracker = Tracker::new(Options {
        cell: a.cell,
        levels: a.levels,
        half: a.half,
        fb_max: a.fb_max as f32,
        anchor_max: a.anchor_max,
        err_max: a.err_max,
        detector: a.detector.into(),
        quality: a.quality,
        masks,
    });
    let mut load_s = 0.0;
    loop {
        let tl = Instant::now();
        let Ok(next) = rx.recv() else { break };
        let (k, next) = next?;
        load_s += tl.elapsed().as_secs_f64();
        pool.install(|| tracker.push(k, next).map_err(|e| e.to_string()))?;
    }

    // The loop ends when the loader closes the channel.
    let n = loader.join().map_err(|_| "frame loader panicked")??;
    if a.frames.is_none() {
        names = (1..=n).map(|i| format!("f{i:03}.png")).collect();
    }
    let (tracked, _) = tracker.progress();
    let (track_s, detect_s) = (tracker.track_s, tracker.detect_s);
    let tracks = tracker.finish(names)?;
    fs::write(&a.out, tracks.to_csv())?;
    let mut lens: Vec<usize> = tracks.obs.iter().map(Vec::len).collect();
    lens.sort_unstable();
    let q = |f: f64| lens[((lens.len() - 1) as f64 * f) as usize];
    let full = lens.iter().filter(|&&l| l == tracked).count();
    eprintln!(
        "{} frames {}x{}: {} tracks (len median {}, p90 {}, {} span all frames); load {load_s:.1} s, track {track_s:.1} s (detect {detect_s:.1} s), total {:.1} s",
        tracks.frames.len(),
        tracks.width,
        tracks.height,
        tracks.obs.len(),
        q(0.5),
        q(0.9),
        full,
        t0.elapsed().as_secs_f64()
    );
    Ok(())
}
