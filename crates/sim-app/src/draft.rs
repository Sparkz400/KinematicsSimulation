//! Unsaved work outlives a crash: the machine, its config and what the fields hold are written beside the settings a
//! moment after they changed, in the background, and taken away once they are saved or the app has ended properly. What
//! a run left that did not end so is offered at the next start (`left`). The user's own file is never written here.

use crate::model::{Inputs, Job, Message, Model, answer};
use serde::{Deserialize, Serialize};
use std::fs::File;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// The work is written once it has stood still this long, and while it goes on changing this often.
const STILL: Duration = Duration::from_secs(2);
const LATEST: Duration = Duration::from_secs(15);

/// The work of a run, as its file has it.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Draft {
    /// The machine's id, and the config or machine file it was opened from ("" for none).
    pub machine: String,
    pub file: String,
    /// When it was written, seconds since 1970.
    pub saved_s: u64,
    /// The config; a machine from a file has its `[machine]` table in it.
    pub text: String,
    /// The schematic, where it was open: it may be drawn half and no machine yet.
    pub drawing: Option<String>,
    pub inputs: Inputs,
    /// The file it was read from.
    #[serde(skip)]
    pub at: PathBuf,
}

impl Draft {
    pub fn read(path: &Path) -> Option<Self> {
        let draft: Self = toml::from_str(&std::fs::read_to_string(path).ok()?).ok()?;
        Some(Self { at: path.to_path_buf(), ..draft })
    }

    /// How long ago it was written, in minutes.
    pub fn minutes_ago(&self) -> u64 {
        now_s().saturating_sub(self.saved_s) / 60
    }
}

fn now_s() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

/// What the work is compared by, each frame.
#[derive(Clone, PartialEq)]
struct Seen {
    version: u64,
    file: String,
    drawing: Option<String>,
    inputs: Inputs,
}

/// Keeps this run's draft. As long as it lives its lock file is held, which tells the others' drafts from a dead run's:
/// the system lets go of it however the app ends.
pub struct Keeper {
    draft: PathBuf,
    lock: Option<File>,
    /// What the fields held at the start: only what is typed since is work.
    fields: Option<Inputs>,
    seen: Option<Seen>,
    /// When the work last changed, and when it first did since it was last written.
    changed: Option<(Instant, Instant)>,
    job: Option<Job<()>>,
    /// A file that cannot be written is said once.
    refused: bool,
}

impl Keeper {
    pub fn start(folder: &Path) -> std::io::Result<Self> {
        std::fs::create_dir_all(folder)?;
        let draft = folder.join(format!("{}-{}.toml", crate::video::now_stamp(), std::process::id()));
        let lock = File::create(draft.with_extension("lock"))?;
        lock.try_lock().map_err(|e| std::io::Error::other(e.to_string()))?;
        Ok(Self { draft, lock: Some(lock), fields: None, seen: None, changed: None, job: None, refused: false })
    }

    /// The drafts in this one's folder whose runs are gone, newest first; what else those left is cleared away.
    pub fn left(&self) -> Vec<PathBuf> {
        let Some(Ok(files)) = self.draft.parent().map(std::fs::read_dir) else { return Vec::new() };
        let mut found = Vec::new();
        for lock in files.flatten().map(|f| f.path()).filter(|f| f.extension().is_some_and(|e| e == "lock")) {
            // Its own is open here, and locked.
            let gone = lock != self.draft.with_extension("lock")
                && File::open(&lock).is_ok_and(|file| file.try_lock().is_ok());
            if gone && lock.with_extension("toml").is_file() {
                found.push(lock.with_extension("toml"));
            } else if gone {
                let _ = std::fs::remove_file(lock);
            }
        }
        found.sort();
        found.reverse();
        found
    }

    /// Looks at the work, every frame, and has it written when it is time.
    pub fn watch(&mut self, model: &Model) -> Option<Message> {
        // A lesson's machine is not the user's work, and one on its way is not there yet.
        let model = model.own();
        if model.opening().is_some() {
            return None;
        }
        let fields = self.fields.get_or_insert_with(|| model.inputs.clone());
        let same = self.seen.as_ref().is_some_and(|seen| {
            seen.version == model.config.version()
                && seen.file == model.file
                && seen.drawing.as_deref() == model.drawing.as_ref().map(|d| d.text.as_str())
                && seen.inputs == model.inputs
        });
        let now = Instant::now();
        if !same {
            self.seen = Some(Seen {
                version: model.config.version(),
                file: model.file.clone(),
                drawing: model.drawing.as_ref().map(|d| d.text.clone()),
                inputs: model.inputs.clone(),
            });
            self.changed = Some((now, self.changed.map_or(now, |(_, first)| first)));
        }
        let mut refused = None;
        if let Some(done) = self.job.as_ref().and_then(answer) {
            self.job = None;
            refused = done.err().filter(|_| !std::mem::replace(&mut self.refused, true));
        }
        let due = self.changed.is_some_and(|(last, first)| now - last >= STILL || now - first >= LATEST);
        if due && self.job.is_none() {
            self.changed = None;
            // The file a field names to open or save is no work; the rest is what was typed.
            let typed = Inputs { config_file: fields.config_file.clone(), ..model.inputs.clone() } != *fields;
            let work = (typed || model.unsaved()).then(|| model.draft());
            let (path, before) = (self.draft.clone(), model.restored.clone());
            self.job = Some(Job::spawn(move |_| {
                let done = match work {
                    None => remove(&path),
                    Some(work) => {
                        let text = toml::to_string(&work()?).map_err(|e| ("ui-draft-refused", e.to_string()))?;
                        sim_core::files::write_atomic(&path, text)
                    }
                };
                done.map_err(|e| ("ui-draft-refused", format!("{}: {e}", path.display())))?;
                // What was restored is in this run's draft now, or saved.
                before.iter().for_each(|old| drop_left(old));
                Ok(())
            }));
        }
        refused
    }

    /// The app ends as it should: nothing is left. What was not saved was asked for.
    pub fn end(&mut self, model: &Model) {
        if let Some(job) = self.job.take() {
            job.wait(Duration::from_secs(5));
        }
        let _ = remove(&self.draft);
        model.restored.iter().for_each(|old| drop_left(old));
        self.lock = None;
        let _ = remove(&self.draft.with_extension("lock"));
    }
}

fn remove(path: &Path) -> std::io::Result<()> {
    match std::fs::remove_file(path) {
        Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(e),
        _ => Ok(()),
    }
}

/// A dead run's draft is not wanted any more.
pub fn drop_left(draft: &Path) {
    let _ = remove(draft);
    let _ = remove(&draft.with_extension("lock"));
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_machines::MACHINES;

    fn folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("sim-app-draft-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    /// Until the keeper has written (or removed) what is due.
    fn kept(keeper: &mut Keeper, model: &Model) {
        keeper.watch(model);
        keeper.changed = keeper.changed.map(|(last, first)| (last - STILL, first));
        assert_eq!(keeper.watch(model), None);
        let done = keeper.job.take().map(|job| job.wait(Duration::from_secs(60)));
        assert!(matches!(done, None | Some(Some(Ok(())))), "{done:?}");
    }

    /// Edits, typed fields and all are written, offered to the next run once this one is gone and not before, and back
    /// as they were: not saved yet, the user's file untouched.
    #[test]
    fn unsaved_work_comes_back_after_a_crash() {
        let dir = folder("back");
        let mut model = Model::new(MACHINES[0], "en");
        let mut keeper = Keeper::start(&dir).unwrap();
        kept(&mut keeper, &model);
        assert!(!keeper.draft.exists(), "nothing was changed: nothing to keep");
        let path = model.config.leaves().into_iter().find(|(p, v)| p.starts_with("mass.") && v.is_float()).unwrap().0;
        let value = 1.25 * model.config.f64(&path).unwrap();
        model.set_param(&path, value.into());
        model.inputs.path_file = "my path.txt".into();
        model.inputs.task.payload_kg = 2.5;
        model.inputs.task.machines = vec![MACHINES[1].id];
        kept(&mut keeper, &model);
        assert!(keeper.draft.is_file());

        // Another run while this one lives: its work is not offered.
        let named = |name: &str| {
            let lock = File::create(dir.join(name).with_extension("lock")).unwrap();
            lock.try_lock().unwrap();
            Keeper {
                draft: dir.join(name),
                lock: Some(lock),
                fields: None,
                seen: None,
                changed: None,
                job: None,
                refused: false,
            }
        };
        let next = named("next.toml");
        assert_eq!(next.left(), Vec::<PathBuf>::new());
        // It crashes: the system lets go of the lock.
        keeper.lock = None;
        assert_eq!(next.left(), vec![keeper.draft.clone()]);

        let draft = Draft::read(&keeper.draft).unwrap();
        assert!(draft.minutes_ago() < 5 && draft.machine == MACHINES[0].id);
        let mut back = Model::new(MACHINES[1], "en");
        back.open_draft(draft);
        assert_eq!((back.entry.id, back.config.f64(&path)), (MACHINES[0].id, Ok(value)), "{:?}", back.messages);
        assert!(back.dirty() && back.unsaved());
        assert_eq!(back.inputs.path_file, "my path.txt");
        assert_eq!((back.inputs.task.payload_kg, &back.inputs.task.machines), (2.5, &vec![MACHINES[1].id]));
        drop_left(&keeper.draft);
        assert_eq!(next.left(), Vec::<PathBuf>::new());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Saved, the draft goes; and so it does at the app's proper end, saved or not.
    #[test]
    fn nothing_is_left_once_saved_or_ended() {
        let dir = folder("gone");
        let mut model = Model::new(MACHINES[0], "en");
        let mut keeper = Keeper::start(&dir).unwrap();
        kept(&mut keeper, &model);
        let path = model.config.leaves().into_iter().find(|(p, v)| p.starts_with("mass.") && v.is_float()).unwrap().0;
        let was = model.config.f64(&path).unwrap();
        model.set_param(&path, (1.25 * was).into());
        kept(&mut keeper, &model);
        assert!(keeper.draft.exists());
        let file = dir.join("mine.toml");
        model.save_config(file.to_str().unwrap());
        kept(&mut keeper, &model);
        assert!(!keeper.draft.exists(), "saved: {:?}", model.messages);
        model.set_param(&path, (1.5 * was).into());
        kept(&mut keeper, &model);
        assert!(keeper.draft.exists());
        // A draft of a file: the work comes back over it, and the file stays as it was saved.
        let saved = std::fs::read_to_string(&file).unwrap();
        let mut back = Model::new(MACHINES[0], "en");
        back.open_draft(Draft::read(&keeper.draft).unwrap());
        assert_eq!((back.file.as_str(), back.dirty()), (file.to_str().unwrap(), true));
        assert_eq!(std::fs::read_to_string(&file).unwrap(), saved);
        keeper.end(&back);
        let left: Vec<_> = std::fs::read_dir(&dir).unwrap().map(|f| f.unwrap().file_name()).collect();
        assert_eq!(left, vec!["mine.toml"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A machine never saved, and a schematic half drawn, come back too.
    #[test]
    fn a_new_machine_and_a_drawing_come_back() {
        let mut model = Model::new(MACHINES[0], "en");
        assert!(!model.unsaved());
        model.new_machine(&crate::model::NewMachine::new(0));
        assert!(model.unsaved() && !model.dirty(), "{:?}", model.messages);
        model.draw(crate::model::Draw::Open(true));
        let node = model.drawing.as_ref().unwrap().nodes.iter().find(|n| n.list == "gearbox").unwrap().id.clone();
        model.draw(crate::model::Draw::Field(node, "motor", Some("\"nobody\"".into())));
        assert!(model.drawing.as_ref().unwrap().refused.is_some());
        let draft = model.draft()().unwrap();
        let text = toml::to_string(&draft).unwrap();
        let mut back = Model::new(MACHINES[0], "en");
        back.open_draft(toml::from_str(&text).unwrap());
        assert_eq!(back.config, *model.config, "{:?}", back.messages);
        assert!(back.unsaved());
        let (drawn, was) = (back.drawing.unwrap(), model.drawing.unwrap());
        assert_eq!((drawn.text, drawn.refused.is_some()), (was.text, true));
    }
}
