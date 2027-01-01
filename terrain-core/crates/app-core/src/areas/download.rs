//! Writes an area piece by piece. Until all is there it lives in a folder beside its final place, so
//! an area that exists is always whole, and an update leaves the old one in use until the end.

use super::{Area, ByteRange};
use crate::Res;
use engine::folder::{at, write_json};
use pmtiles_sync::Reader;
use serde::{Deserialize, Serialize};
use std::fs::{self, File, OpenOptions};
use std::io::{Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::sync::Mutex;

const JOB: &str = "job.json";
/// The ranges that are written, one number on each line.
const DONE: &str = "done.txt";
const MODE: &str = "mode.json";
/// Parts that may fail in a row before a download stops and the user is told.
const MISSES: u32 = 8;

/// What one download consists of.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Job {
    pub area: Area,
    pub(super) files: Vec<FileJob>,
    pub(super) ranges: Vec<RangeJob>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub(super) struct FileJob {
    pub name: String,
    pub length: u64,
    /// Written at once, so the job's file leaves it out.
    #[serde(skip)]
    pub head: Vec<u8>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub(super) struct RangeJob {
    pub at: ByteRange,
    pub file: usize,
    /// From, length, to.
    pub pieces: Vec<[u64; 3]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub struct Progress {
    pub got: u64,
    pub of: u64,
}

impl Progress {
    pub fn left(&self) -> u64 {
        self.of - self.got
    }
}

/// When a download may use the network. Kept when the app is closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    #[default]
    Wifi,
    Mobile,
    /// Paused by the user.
    Held,
}

/// Why a download stopped by itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Stop {
    /// The server has another version of the file, so the area has to be planned again.
    Changed,
    /// The server failed again and again.
    Server,
    /// The phone couldn't keep what came.
    Write,
}

#[derive(Default)]
struct Course {
    mode: Mode,
    stop: Option<Stop>,
    misses: u32,
}

pub struct Download {
    /// The area's final folder.
    folder: PathBuf,
    job: Job,
    done: Mutex<Vec<bool>>,
    course: Mutex<Course>,
}

/// `areas/rainier` -> `areas/rainier.part`
fn beside(folder: &Path, ending: &str) -> PathBuf {
    let mut name = folder.as_os_str().to_owned();
    name.push(ending);
    name.into()
}

fn remove(folder: &Path) -> Res<()> {
    if folder.exists() {
        fs::remove_dir_all(folder).map_err(at(folder))?;
    }
    Ok(())
}

/// Tells this range from others: a part that was fetched for an older plan of the same area must not count.
pub(super) fn stamp(r: &ByteRange) -> u64 {
    let mut h = DefaultHasher::new();
    (&r.url, &r.etag, r.offset, r.length).hash(&mut h);
    h.finish()
}

impl Download {
    /// Starts a download into `folder`, in place of an unfinished one.
    pub fn start(folder: &Path, job: Job) -> Res<Self> {
        let part = beside(folder, ".part");
        remove(&part)?;
        fs::create_dir_all(&part).map_err(at(&part))?;
        for f in &job.files {
            let path = part.join(&f.name);
            let mut file = File::create(&path).map_err(at(&path))?;
            file.write_all(&f.head).and_then(|_| file.set_len(f.length)).and_then(|_| file.sync_data()).map_err(at(&path))?;
        }
        // Last, because a folder without it doesn't count.
        write_json(&part.join(JOB), &job)?;
        let done = Mutex::new(vec![false; job.ranges.len()]);
        Ok(Self { folder: folder.into(), job, done, course: Mutex::default() })
    }

    /// Goes on with the unfinished download of `folder`, if there is one. Also cleans up after a stop
    /// in the middle of [`Self::finish`].
    pub fn resume(folder: &Path) -> Res<Option<Self>> {
        let (part, old) = (beside(folder, ".part"), beside(folder, ".old"));
        if old.exists() && !folder.exists() {
            fs::rename(&old, folder).map_err(at(&old))?;
        }
        remove(&old)?;
        let Ok(text) = fs::read_to_string(part.join(JOB)) else {
            remove(&part)?;
            return Ok(None);
        };
        let job: Job = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", part.join(JOB).display()))?;
        let mut done = vec![false; job.ranges.len()];
        // The last line may be cut off, and then it names a wrong range or none.
        let lines = fs::read_to_string(part.join(DONE)).unwrap_or_default();
        for id in lines.split_inclusive('\n').filter_map(|l| l.strip_suffix('\n')?.parse::<usize>().ok()) {
            if let Some(d) = done.get_mut(id) {
                *d = true;
            }
        }
        let mode = fs::read(part.join(MODE)).ok().and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or_default();
        Ok(Some(Self { folder: folder.into(), job, done: Mutex::new(done), course: Mutex::new(Course { mode, ..Course::default() }) }))
    }

    pub fn area(&self) -> &Area {
        &self.job.area
    }

    pub fn mode(&self) -> Mode {
        self.course.lock().unwrap().mode
    }

    pub fn stopped(&self) -> Option<Stop> {
        self.course.lock().unwrap().stop
    }

    /// The user's word on how to go on, which also ends a stop.
    pub fn set_mode(&self, mode: Mode) -> Res<()> {
        write_json(&beside(&self.folder, ".part").join(MODE), &mode)?;
        *self.course.lock().unwrap() = Course { mode, ..Course::default() };
        Ok(())
    }

    pub(super) fn stop(&self, why: Stop) {
        self.course.lock().unwrap().stop = Some(why);
    }

    /// A part came, or failed.
    pub(super) fn came(&self, well: bool) {
        let mut c = self.course.lock().unwrap();
        c.misses = if well { 0 } else { c.misses + 1 };
        if c.misses >= MISSES {
            c.stop = Some(Stop::Server);
        }
    }

    pub(super) fn range(&self, id: usize) -> Option<&ByteRange> {
        self.job.ranges.get(id).map(|r| &r.at)
    }

    /// What is still to be fetched, each with its number for [`Self::give`].
    pub fn wants(&self) -> Vec<(usize, ByteRange)> {
        let done = self.done.lock().unwrap();
        let open = self.job.ranges.iter().enumerate().filter(|(i, _)| !done[*i]);
        open.map(|(id, r)| (id, r.at.clone())).collect()
    }

    pub fn progress(&self) -> Progress {
        let done = self.done.lock().unwrap();
        let sum = |all: bool| self.job.ranges.iter().zip(&*done).filter(|(_, d)| all || **d).map(|(r, _)| r.at.length).sum();
        Progress { got: sum(false), of: sum(true) }
    }

    /// Writes the bytes of the range `id`.
    pub fn give(&self, id: usize, bytes: &[u8]) -> Res<()> {
        let range = self.job.ranges.get(id).ok_or("there is no such range")?;
        if bytes.len() as u64 != range.at.length {
            return Err(format!("{} bytes came instead of {}", bytes.len(), range.at.length));
        }
        let part = beside(&self.folder, ".part");
        let path = part.join(&self.job.files[range.file].name);
        // One at a time: the lock also keeps the lines of the list whole.
        let mut done = self.done.lock().unwrap();
        let mut file = OpenOptions::new().write(true).open(&path).map_err(at(&path))?;
        for &[from, length, to] in &range.pieces {
            let piece = &bytes[from as usize..(from + length) as usize];
            file.seek(SeekFrom::Start(to)).and_then(|_| file.write_all(piece)).map_err(at(&path))?;
        }
        // The bytes must be on the disk before the list says so.
        file.sync_data().map_err(at(&path))?;
        let path = part.join(DONE);
        let mut list = OpenOptions::new().create(true).append(true).open(&path).map_err(at(&path))?;
        writeln!(list, "{id}").map_err(at(&path))?;
        done[id] = true;
        Ok(())
    }

    /// Puts the whole area in its place, over an older one.
    pub fn finish(&self) -> Res<Area> {
        if self.done.lock().unwrap().contains(&false) {
            return Err("the download isn't complete".into());
        }
        let (part, old) = (beside(&self.folder, ".part"), beside(&self.folder, ".old"));
        for f in &self.job.files {
            let path = part.join(&f.name);
            let length = fs::metadata(&path).map_err(at(&path))?.len();
            Reader::open(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            if length != f.length {
                return Err(format!("{}: {length} bytes instead of {}", path.display(), f.length));
            }
        }
        write_json(&part.join(Area::FILE), &self.job.area)?;
        if self.folder.exists() {
            remove(&old)?;
            fs::rename(&self.folder, &old).map_err(at(&self.folder))?;
        }
        fs::rename(&part, &self.folder).map_err(at(&part))?;
        for name in [JOB, DONE, MODE] {
            let _ = fs::remove_file(self.folder.join(name));
        }
        remove(&old)?;
        Ok(self.job.area.clone())
    }

    /// Gives up, and leaves an older area as it is.
    pub fn cancel(&self) -> Res<()> {
        let _nobody_writes = self.done.lock().unwrap();
        remove(&beside(&self.folder, ".part"))
    }
}
