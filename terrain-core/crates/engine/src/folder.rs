//! Folders with a JSON file that names the rest: how the apps keep a thing, zipped when it is shared.
//! Files are copied piece by piece, so that a long clip or a large map needs no memory.

use crate::ops::Res;
use serde::Serialize;
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::path::{Component, Path, PathBuf};
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipArchive, ZipWriter};

/// Limits for a received file, far above any real one, so that a crafted zip can't fill the phone.
pub const MAX_JSON_BYTES: u64 = 64 << 20;
const MAX_BYTES: u64 = 4 << 30;
const MAX_FILES: usize = 1000;

pub fn at(path: &Path) -> impl Fn(io::Error) -> String + '_ {
    move |e| format!("{}: {e}", path.display())
}

/// Writes a JSON file in one step, so that a crash leaves the old one or the new one.
pub fn write_json(path: &Path, value: &impl Serialize) -> Res<()> {
    write_whole(path, &serde_json::to_string(value).map_err(|e| e.to_string())?)
}

/// As [`write_json`], for text.
pub fn write_whole(path: &Path, text: &str) -> Res<()> {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let temp = path.with_file_name(format!(".{name}"));
    let mut file = File::create(&temp).map_err(at(&temp))?;
    // On the disk before it takes the old one's place.
    file.write_all(text.as_bytes()).and_then(|_| file.sync_all()).map_err(at(&temp))?;
    fs::rename(&temp, path).map_err(at(path))
}

/// The files below `folder`, without hidden ones.
fn files(folder: &Path, below: &Path, out: &mut Vec<PathBuf>) -> Res<()> {
    let dir = folder.join(below);
    for e in fs::read_dir(&dir).map_err(at(&dir))? {
        let e = e.map_err(at(&dir))?;
        let (name, kind) = (below.join(e.file_name()), e.file_type().map_err(at(&dir))?);
        if e.file_name().to_string_lossy().starts_with('.') {
            continue;
        }
        if kind.is_dir() {
            files(folder, &name, out)?;
        } else if kind.is_file() {
            out.push(name);
        }
    }
    Ok(())
}

/// Zips the whole `folder` into the file `out`, for a direct exchange between phones. `json` is the
/// name of its JSON file.
pub fn pack(folder: &Path, json: &str, out: &Path) -> Res<()> {
    let mut names = Vec::new();
    files(folder, Path::new(""), &mut names)?;
    // The JSON first, so that a reader of the start knows what it has.
    names.sort_by_key(|n| (n != Path::new(json), n.clone()));
    let mut zip = ZipWriter::new(File::create(out).map_err(at(out))?);
    for name in names {
        let path = folder.join(&name);
        // Photos and clips are compressed already.
        let small = name.extension().is_some_and(|e| e == "json");
        let how = if small { CompressionMethod::Deflated } else { CompressionMethod::Stored };
        let parts: Vec<_> = name.components().map(|c| c.as_os_str().to_string_lossy()).collect();
        let mut file = File::open(&path).map_err(at(&path))?;
        let large = file.metadata().map_err(at(&path))?.len() >= u64::from(u32::MAX);
        let options = SimpleFileOptions::default().compression_method(how).large_file(large);
        zip.start_file(parts.join("/"), options).map_err(|e| e.to_string())?;
        io::copy(&mut file, &mut zip).map_err(at(&path))?;
    }
    zip.finish().map_err(|e| e.to_string())?.sync_all().map_err(at(out))
}

/// Unpacks the shared file `zip` into `folder`, which must not exist yet, and reads it with `load`. Nothing
/// is left behind when either fails.
pub fn unpack<T>(zip: &Path, folder: &Path, json: &str, load: impl FnOnce(&Path) -> Res<T>) -> Res<T> {
    fs::create_dir(folder).map_err(at(folder))?;
    let done = unpack_into(zip, folder, json).and_then(|_| load(folder));
    if done.is_err() {
        let _ = fs::remove_dir_all(folder);
    }
    done
}

fn unpack_into(zip: &Path, folder: &Path, json: &str) -> Res<()> {
    let broken = |e: zip::result::ZipError| format!("this file is damaged: {e}");
    let mut archive = ZipArchive::new(File::open(zip).map_err(at(zip))?).map_err(broken)?;
    if archive.len() > MAX_FILES {
        return Err("this file holds too many files".into());
    }
    let mut left = MAX_BYTES;
    for i in 0..archive.len() {
        let entry = archive.by_index(i).map_err(broken)?;
        if entry.is_dir() {
            continue;
        }
        let name = PathBuf::from(entry.name());
        let plain = name.components().all(|c| matches!(c, Component::Normal(_))) && !entry.name().contains('\\');
        if !plain || !entry.is_file() {
            return Err(format!("this file has an unsafe name in it: {}", entry.name()));
        }
        let limit = if name == Path::new(json) { MAX_JSON_BYTES } else { left };
        let path = folder.join(&name);
        fs::create_dir_all(path.parent().expect("it is in the folder")).map_err(at(&path))?;
        let mut file = File::create_new(&path).map_err(at(&path))?;
        // The size in the zip's index can be wrong, so the bytes themselves are counted.
        let n = io::copy(&mut entry.take(limit + 1), &mut file).map_err(at(&path))?;
        if n > limit {
            return Err("this file is too large".into());
        }
        left -= n;
    }
    Ok(())
}

/// The first file with the ending `end` in a zip from elsewhere, as KMZ has one.
pub fn read_packed(zip: &Path, end: &str) -> Res<Vec<u8>> {
    let broken = |e: zip::result::ZipError| format!("this file is damaged: {e}");
    let mut archive = ZipArchive::new(File::open(zip).map_err(at(zip))?).map_err(broken)?;
    let name = archive.file_names().find(|n| Path::new(n).extension().is_some_and(|e| e.eq_ignore_ascii_case(end)));
    let name = name.ok_or_else(|| format!("there is no {end} in this file"))?.to_string();
    let mut bytes = Vec::new();
    archive.by_name(&name).map_err(broken)?.take(MAX_JSON_BYTES + 1).read_to_end(&mut bytes).map_err(at(zip))?;
    if bytes.len() as u64 > MAX_JSON_BYTES {
        return Err("this file is too large".into());
    }
    Ok(bytes)
}
