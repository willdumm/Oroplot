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
use std::sync::Mutex;

const JOB: &str = "job.json";
/// The ranges that are written, one number on each line.
const DONE: &str = "done.txt";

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Progress {
    pub got: u64,
    pub of: u64,
}

pub struct Download {
    /// The area's final folder.
    folder: PathBuf,
    job: Job,
    done: Mutex<Vec<bool>>,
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
        Ok(Self { folder: folder.into(), job, done })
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
        Ok(Some(Self { folder: folder.into(), job, done: Mutex::new(done) }))
    }

    pub fn area(&self) -> &Area {
        &self.job.area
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
    pub fn finish(self) -> Res<Area> {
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
        for name in [JOB, DONE] {
            let _ = fs::remove_file(self.folder.join(name));
        }
        remove(&old)?;
        Ok(self.job.area)
    }

    /// Gives up, and leaves an older area as it is.
    pub fn cancel(self) -> Res<()> {
        remove(&beside(&self.folder, ".part"))
    }
}
