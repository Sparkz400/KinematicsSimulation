//! A line of several machines in the app (`sim_components::line`): its numbers, how many machines it needs, and a
//! recording of the full simulation, which the 3D view plays in place of the machine. They run as jobs of
//! `search_views::Views`; several full simulations at once are too slow to be shown live.

use crate::model::Message;
use sim_components::analysis::Progress;
use sim_components::line::{Line, Repeated, Running, Tried};
use sim_core::Scene;
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};

/// Between two recorded scenes, simulated s.
const FRAME: f64 = 0.02;

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct LineForm {
    pub file: String,
    /// How long the full simulation records, s.
    pub seconds: f64,
}

impl Default for LineForm {
    fn default() -> Self {
        // The installed app has no examples beside it: the field is empty then.
        let example = Some("examples/line.toml").filter(|file| Path::new(file).is_file());
        Self { file: example.unwrap_or_default().into(), seconds: 10.0 }
    }
}

/// `Line::repeated` of a line file.
pub struct Counted {
    pub line: Line,
    pub found: Repeated,
}

/// `Line::size` of a line file, and where the line found was written: beside the file, "-found" after its name.
pub struct Sized {
    pub tried: Vec<Tried>,
    pub written: Option<String>,
}

/// The full simulation's scenes, one every `FRAME`, and where its replay stands.
#[derive(Clone)]
pub struct Recorded {
    pub scenes: Arc<crate::replay::Scenes>,
    /// The full simulation, stopped at its end: `Running::sentences`. Locked, as a machine is not `Sync`.
    pub end: Arc<Mutex<Running>>,
    pub time: f64,
    pub playing: bool,
}

impl Recorded {
    pub fn length(&self) -> f64 {
        (self.scenes.len() - 1) as f64 * FRAME
    }

    pub fn scene(&self) -> Scene {
        crate::replay::at(&self.scenes, self.time).unwrap_or_default()
    }

    /// Plays on by `dt`, from the start again after the end.
    pub fn play(&mut self, dt: f64) {
        if self.playing {
            self.time = if self.time >= self.length() { 0.0 } else { self.time + dt };
        }
    }
}

fn wrong(e: String) -> Message {
    ("ui-line-wrong", e)
}

pub fn count(form: &LineForm) -> Result<Counted, Message> {
    let line = sim_machines::load_line(Path::new(&form.file)).map_err(wrong)?;
    let found = line.repeated().map_err(wrong)?;
    Ok(Counted { line, found })
}

pub fn size(form: &LineForm) -> Result<Sized, Message> {
    let path = Path::new(&form.file);
    let line = sim_machines::load_line(path).map_err(wrong)?;
    let folder = path.parent().unwrap_or(Path::new("."));
    let (tried, best) = line.size(&|m, c, s| sim_machines::line_parts(folder, m, c, s)).map_err(wrong)?;
    let written = match best {
        None => None,
        Some(text) => {
            let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("line");
            let to = path.with_file_name(format!("{stem}-found.toml"));
            sim_core::files::write_atomic(&to, text).map_err(|e| wrong(format!("{}: {e}", to.display())))?;
            Some(to.display().to_string())
        }
    };
    Ok(Sized { tried, written })
}

pub fn record(form: &LineForm, progress: &Progress) -> Result<Recorded, Message> {
    let line = sim_machines::load_line(Path::new(&form.file)).map_err(wrong)?;
    let mut end = Running::new(&line, line.seed).map_err(wrong)?;
    // At most a minute: some 3000 scenes of a few hundred parts.
    let frames = (form.seconds.clamp(FRAME, 60.0) / FRAME).round() as usize;
    progress.total.store(frames as _, Ordering::Relaxed);
    let told = |end: &mut Running, time: f64| (time, Scene { time, ..end.scene() });
    let mut scenes = crate::replay::Scenes::from([told(&mut end, 0.0)]);
    for _ in 0..frames {
        if progress.cancel.load(Ordering::Relaxed) {
            return Err(("ui-line-stopped", String::new()));
        }
        let until = scenes.len() as f64 * FRAME - 1e-9;
        while end.time() < until {
            end.step();
        }
        scenes.push_back(told(&mut end, scenes.len() as f64 * FRAME));
        progress.done.fetch_add(1, Ordering::Relaxed);
    }
    Ok(Recorded { scenes: Arc::new(scenes), end: Arc::new(Mutex::new(end)), time: 0.0, playing: true })
}
