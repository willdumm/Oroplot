//! The track that is being recorded. Every point goes into a file at once, so that a crash or an empty battery loses nothing.

use super::{distance, About, Item, Kind, Point, P};
use crate::Res;
use engine::folder::at;
use serde::{Deserialize, Serialize};
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};

/// Fixes that may be wrong by more than this, in metres, aren't part of a track.
const USELESS: f64 = 50.0;
/// A shorter step isn't kept, nor one within half the error: who rests would seem to walk.
const STEP: f64 = 5.0;

/// A position from the phone.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct Fix {
    pub at: P,
    pub error_m: f64,
    pub height: Option<f64>,
    /// Milliseconds since 1970. Hosts may write any number as `1.0`.
    pub time: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    #[default]
    On,
    Paused,
    /// It only needs a name and to be saved.
    Done,
}

/// What the screen shows of it.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Recorded {
    pub state: Phase,
    pub time_s: i64,
    pub length_m: f64,
    pub climb_m: f64,
    pub name: String,
}

/// The file has a line for each thing that happened: `p` and a point, `+` for a start or going on, `-` for a pause,
/// `=` for the end, `n` and the name.
pub struct Recording {
    path: PathBuf,
    file: File,
    phase: Phase,
    item: Item,
    about: About,
    /// The last good fix, also if it was too near to be kept.
    latest: Option<Point>,
}

impl Recording {
    pub fn start(path: &Path) -> Res<Self> {
        let _ = fs::remove_file(path);
        let mut new = Self::empty(path)?;
        new.resume()?;
        Ok(new)
    }

    fn empty(path: &Path) -> Res<Self> {
        let file = File::options().create(true).append(true).open(path).map_err(at(path))?;
        let item = Item { kind: Kind::Track, ..Item::default() };
        Ok(Self { path: path.into(), file, phase: Phase::On, item, about: About::default(), latest: None })
    }

    /// The one that the app was closed or crashed with. If it was running it goes on, after a gap.
    pub fn open(path: &Path) -> Option<Self> {
        let text = fs::read(path).ok()?;
        let mut old = Self::empty(path).ok()?;
        for line in String::from_utf8_lossy(&text).lines() {
            let (what, rest) = line.split_at_checked(1).unwrap_or_default();
            match what {
                "+" => old.begin_part(),
                "-" => old.phase = Phase::Paused,
                "=" => old.phase = Phase::Done,
                "n" => old.item.name = rest.trim().into(),
                "p" => old.parts().extend(point(rest)),
                _ => {}
            }
        }
        old.about = old.item.about();
        if old.phase == Phase::On {
            // The last line may have been cut off.
            old.note("").and_then(|()| old.resume()).ok()?;
        }
        Some(old)
    }

    fn begin_part(&mut self) {
        (self.phase, self.latest) = (Phase::On, None);
        self.item.parts.push(Vec::new());
    }

    fn parts(&mut self) -> &mut Vec<Point> {
        if self.item.parts.is_empty() {
            self.item.parts.push(Vec::new());
        }
        self.item.parts.last_mut().unwrap()
    }

    fn note(&mut self, line: &str) -> Res<()> {
        self.file.write_all(format!("{line}\n").as_bytes()).map_err(at(&self.path))
    }

    fn keep(&mut self, p: Point) -> Res<()> {
        self.parts().push(p);
        self.about = self.item.about();
        let height = p.height.map_or("-".into(), |h| h.to_string());
        self.note(&format!("p {} {} {height} {}", p.at[0], p.at[1], p.time.unwrap_or_default()))
    }

    /// Takes a position. True if it became part of the line.
    pub fn take(&mut self, fix: Fix) -> Res<bool> {
        let last = self.latest.and_then(|p| p.time);
        if self.phase != Phase::On || !(0.0..=USELESS).contains(&fix.error_m) || last.is_some_and(|t| fix.time as i64 <= t) {
            return Ok(false);
        }
        let p = Point { at: fix.at, height: fix.height, time: Some(fix.time as i64) };
        self.latest = Some(p);
        let far = self.parts().last().is_none_or(|old| distance(old.at, p.at) >= STEP.max(fix.error_m / 2.0));
        if far {
            self.keep(p)?;
        }
        Ok(far)
    }

    /// Ends the part with where the user is, so that a rest at the end counts in its time.
    fn end_part(&mut self) -> Res<()> {
        match self.latest.take() {
            Some(p) if self.parts().last() != Some(&p) => self.keep(p),
            _ => Ok(()),
        }
    }

    pub fn pause(&mut self) -> Res<()> {
        self.end_part()?;
        self.phase = Phase::Paused;
        self.note("-")
    }

    pub fn resume(&mut self) -> Res<()> {
        self.begin_part();
        self.note("+")
    }

    pub fn finish(&mut self) -> Res<()> {
        self.end_part()?;
        self.phase = Phase::Done;
        self.note("=")
    }

    /// `kept` also over a restart; not needed for every letter that is typed.
    pub fn name(&mut self, name: &str, kept: bool) -> Res<()> {
        self.item.name = name.into();
        if kept { self.note(&format!("n {}", name.replace(['\n', '\r'], " "))) } else { Ok(()) }
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// The line as the map draws it, a part for each stretch without a gap.
    pub fn line(&self) -> Vec<Vec<P>> {
        self.item.parts.iter().map(|part| part.iter().map(|p| p.at).collect()).collect()
    }

    pub fn show(&self) -> Recorded {
        let last = self.item.parts.last().and_then(|p| p.last());
        // While the user rests, only the time goes on.
        let rest = self.latest.zip(last).and_then(|(now, kept)| Some(now.time? - kept.time?)).unwrap_or(0);
        Recorded {
            state: self.phase,
            time_s: self.about.time_s.unwrap_or(0) + rest / 1000,
            length_m: self.about.length_m,
            climb_m: self.about.climb_m.unwrap_or(0.0),
            name: self.item.name.clone(),
        }
    }

    /// The finished track for a map; `None` if it has no line.
    pub fn track(&self) -> Option<Item> {
        let mut item = Item { id: super::new_id(), ..self.item.clone() };
        item.tidy().then_some(item)
    }

    /// Forgets it, after it was saved or given up.
    pub fn delete(self) -> Res<()> {
        fs::remove_file(&self.path).map_err(at(&self.path))
    }
}

fn point(text: &str) -> Option<Point> {
    let mut words = text.split_whitespace();
    let mut number = || words.next()?.parse::<f64>().ok();
    let at = [number()?, number()?];
    let height = number();
    // A line that was cut off has no time, or too early a one.
    let time = words.next()?.parse().ok()?;
    Some(Point { at, height, time: Some(time) })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fix(metres: f64, seconds: i64) -> Fix {
        Fix { at: [-121.7, 46.8 + metres / 111_170.0], error_m: 8.0, height: Some(1000.0 + metres / 10.0), time: (1_783_000_000_000 + seconds * 1000) as f64 }
    }

    #[test]
    fn a_track_survives_a_crash_and_rests_dont_count_as_walking() {
        let dir = std::env::temp_dir().join(format!("recording-{}", super::super::new_id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("track");
        let mut r = Recording::start(&path).unwrap();
        assert!(r.track().is_none());
        for s in 0..=100 {
            r.take(fix(s as f64 * 6.0, s)).unwrap();
        }
        (101..=160).for_each(|s| assert!(!r.take(fix(600.0 + (s % 3) as f64, s)).unwrap(), "trembling"));
        assert!(!r.take(Fix { error_m: 90.0, ..fix(900.0, 161) }).unwrap(), "a bad position");
        assert!(!r.take(fix(500.0, 90)).unwrap(), "an old position");
        let now = r.show();
        assert!((now.time_s, now.length_m.round()) == (160, 600.0) && (55.0..60.1).contains(&now.climb_m), "{now:?}");

        // The app dies in the middle of writing.
        drop(r);
        let whole = fs::read_to_string(&path).unwrap();
        fs::write(&path, format!("{whole}p -121.7 46.")).unwrap();
        let mut r = Recording::open(&path).unwrap();
        assert_eq!((r.phase(), r.line().len()), (Phase::On, 2));
        r.take(fix(5000.0, 9000)).unwrap();
        r.take(fix(5050.0, 9050)).unwrap();
        r.pause().unwrap();
        assert!(!r.take(fix(6000.0, 9500)).unwrap(), "paused");
        let now = Recording::open(&path).unwrap().show();
        assert!((now.state, now.time_s, now.length_m.round()) == (Phase::Paused, 150, 650.0), "without the gaps: {now:?}");
        r.finish().unwrap();
        r.name("Up\nthere", true).unwrap();
        let r = Recording::open(&path).unwrap();
        let track = r.track().unwrap();
        assert_eq!((&*track.name, r.phase(), track.parts.len()), ("Up there", Phase::Done, 2));
        r.delete().unwrap();
        assert!(Recording::open(&path).is_none());
    }
}
