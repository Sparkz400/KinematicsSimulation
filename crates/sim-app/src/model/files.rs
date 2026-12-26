//! What comes from files and goes to them: another machine or config opened (in the background, `Opening`), the config
//! saved, the draft, and the exports for CAD, for control design and as a report.

use super::*;
use crate::draft::Draft;
use sim_components::import::decode;

/// What `Model::opened` tells the window to follow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Opened {
    Machine,
    File,
    New,
    Proposal,
    Drawing,
    Lesson,
    /// The same machine, started anew by the simple mode's "Start".
    Start,
}

/// Whether a file is a machine file: any `.json`, or a TOML text with a `[machine]` table (see docs/machine-files.md).
fn is_machine_file(path: &str, text: Option<&str>) -> bool {
    path.to_ascii_lowercase().ends_with(".json")
        || text.and_then(|t| Config::parse(t).ok()).is_some_and(|c| c.get("machine").is_ok_and(|m| m.is_table()))
}

/// The machine and config of a config or machine file, as `Model::open_config` reads it with the machine `shown`,
/// without opening it.
pub(super) fn config_of(shown: &'static MachineEntry, path: &str) -> Result<(&'static MachineEntry, Config), Message> {
    let text =
        sim_core::files::read(path).map(|b| decode(&b)).map_err(|e| ("ui-file-unreadable", format!("{path}: {e}")))?;
    let text = upgrade::read(upgrade::Kind::Config, text, path);
    if is_machine_file(path, Some(&text)) {
        let entry = sim_machines::load_file(std::path::Path::new(path))
            .map_err(|e| (e.error.key(), format!("{path}: {}", e.error.detail())))?;
        return Ok((entry, entry.config()));
    }
    let refused = |e: ConfigError| (e.key(), format!("{path}: {}", e.detail()));
    let entry = std::iter::once(shown)
        .chain(MACHINES.iter().copied())
        .find(|m| sim_components::load_config(m, &text).is_ok())
        .ok_or_else(|| sim_components::load_config(shown, &text).err().map(refused).unwrap_or_default())?;
    Ok((entry, sim_components::load_config(entry, &text).map_err(refused)?))
}

/// A config without the names of its motor, gearbox and drive: what a motor search does not depend on, because it puts its
/// own in (the drive the catalogue pairs with each motor). The belt and axis the config names are part of what it
/// searches on, so naming an axis of the axis search marks the search as computed for an earlier configuration.
pub(super) fn without_parts(config: &Config) -> Config {
    let mut out = config.clone();
    for key in &PARTS[..4] {
        let _ = out.set_text(&format!("parts.{key} = \"\""));
    }
    out
}

/// The config as a file: `text`, the file it was read from, with every value the config has changed written
/// in place, so that its comments and layout stay. Where that does not give the config back (an array was
/// changed), the config is written plainly, without comments.
/// `sim-wasm` has a copy of this (`edited`): the layers below the front ends may not use `toml_edit`
/// (crates/sim-machines/tests/architecture.rs), and a front end cannot use another; keep the two alike.
pub(crate) fn saved_text(config: &Config, text: &str) -> Result<String, Message> {
    let plain = config.to_text().map_err(|e| (e.key(), e.detail().to_string()))?;
    let (Ok(doc), Ok(old)) = (toml_edit::Document::parse(text), Config::parse(text)) else { return Ok(plain) };
    // Each new value replaces the old one's text: a document written out anew would group dotted keys that the file
    // has apart (`ratings.a`, `thermal.b`, `ratings.c` in `[bounds]`), and so change its order.
    let mut edits = Vec::new();
    for (path, value) in config.leaves() {
        // A float the file wrote as `4` is 4.0 in the config (`Config::floats_as_in`): the file's text stays.
        if old.get(&path).is_ok_and(|v| sim_core::config::same_numbers(v, &value)) {
            continue;
        }
        let new = match value {
            Value::Float(x) => toml_edit::Value::from(x),
            Value::Integer(n) => toml_edit::Value::from(n),
            Value::Boolean(on) => toml_edit::Value::from(on),
            Value::String(name) => toml_edit::Value::from(name),
            _ => return Ok(plain),
        };
        let at = |path: &str| path.split('.').try_fold(doc.as_item(), |item, key| item.get(key));
        // The span is the value's own text: the comment behind it stays.
        if let Some(span) = at(&path).and_then(toml_edit::Item::as_value).and_then(toml_edit::Value::span) {
            edits.push((span, new.to_string().trim().to_string()));
            continue;
        }
        // A key the file does not have (a kind of part none was named of): on a line below another value of its table.
        let beside = path.rsplit_once('.').and_then(|(table, key)| {
            let span = at(table)?.as_table()?.iter().find_map(|(_, item)| item.as_value()?.span())?;
            Some((span.end + text[span.end..].find('\n')?, key))
        });
        let Some((end, key)) = beside else { return Ok(plain) };
        edits.push((end..end, format!("\n{key} = {}", new.to_string().trim())));
    }
    edits.sort_by_key(|(span, _)| std::cmp::Reverse(span.start));
    let mut kept = text.to_string();
    for (span, new) in edits {
        kept.replace_range(span, &new);
    }
    Ok(if Config::parse(&kept).is_ok_and(|parsed| parsed.same_as(config)) { kept } else { plain })
}

impl Model {
    /// Has `work` done, in the background where a window waits, and the model take what it gives by `then`, which tells
    /// whether it is in place; what is shown stays and runs on meanwhile. Of two, the newer counts. Whether it is in
    /// place already.
    pub(super) fn open<T: Send + 'static>(
        &mut self,
        kind: Opened,
        work: impl FnOnce() -> Result<T, Message> + Send + 'static,
        then: impl FnOnce(&mut Self, Result<T, Message>) -> bool + Send + Sync + 'static,
    ) -> bool {
        let job = Job::soon(move |_| work());
        let progress = job.progress.clone();
        let mut then = Some(then);
        let take = move |model: &mut Self| answer(&job).and_then(|found| Some(then.take()?(model, found)));
        self.opening = Some(Opening { kind, since: std::time::Instant::now(), progress, take: Box::new(take) });
        self.take_opened()
    }

    /// Puts what was being opened in place, once it is ready (`opened` tells the window so): whether it now is. Every
    /// frame.
    pub fn take_opened(&mut self) -> bool {
        let Some(mut opening) = self.opening.take() else { return false };
        let lang = self.lang;
        let Some(done) = (opening.take)(self) else {
            self.opening = Some(opening);
            return false;
        };
        if done {
            self.opened = Some(opening.kind);
            // Another language was picked meanwhile.
            if self.lang != lang {
                self.set_language(lang);
            }
        }
        done
    }

    /// `open` for a machine of its own, started by `start`, in place of the one shown (`restart`); then `then`, which is
    /// given the one left too.
    pub(super) fn open_machine(
        &mut self,
        kind: Opened,
        start: impl FnOnce() -> Result<Self, Message> + Send + 'static,
        then: impl FnOnce(&mut Self, &mut Self) + Send + Sync + 'static,
    ) -> bool {
        let (entry, config) = (self.entry, self.config.clone());
        let work = move || Ok((start()?, default_sweep_amplitude(entry, &config).ok()));
        self.open(kind, work, |model, opened| match opened {
            Ok((fresh, amplitude)) => {
                let mut left = model.restart(fresh, amplitude);
                then(model, &mut left);
                // A minute of samples takes a while to give back; the rest goes here, and its jobs stop with it.
                let samples = (std::mem::replace(&mut left.history, History::new(1)), left.frozen.take());
                std::thread::spawn(move || drop(samples));
                true
            }
            Err(message) => {
                model.say(message);
                false
            }
        })
    }

    /// The model the app starts with: of the config or machine file `path`, or of the first machine where that is refused,
    /// which is said.
    pub fn of_start_file(path: &str, lang: &'static str) -> Self {
        match Self::of_file(MACHINES[0], lang, path) {
            Ok(model) => model,
            Err(message) => {
                let mut model = Self::new(MACHINES[0], lang);
                model.say(message);
                model
            }
        }
    }

    /// Opens the model `job` makes in place of this one, once it is there.
    pub fn open_later(&mut self, job: Job<Self>) {
        let start = move || job.wait(std::time::Duration::MAX).unwrap_or_else(|| Err(cancelled_message()));
        self.open_machine(Opened::File, start, |_, _| ());
    }

    /// What is being opened (the machine shown stays until it is there), and since when.
    /// Another machine is being opened in place of the one shown.
    pub fn machine_leaves(&self) -> bool {
        self.opening.as_ref().is_some_and(|o| o.kind != Opened::Start)
    }

    pub fn opening(&self) -> Option<(Opened, std::time::Instant)> {
        self.opening.as_ref().map(|o| (o.kind, o.since))
    }

    /// Switching machine restarts the simulation with that machine's default config.
    pub fn set_machine(&mut self, entry: &'static MachineEntry) {
        let lang = self.lang;
        self.open_machine(Opened::Machine, move || Ok(Self::new(entry, lang)), |_, _| ());
    }

    /// Puts a freshly started model in place of this one, keeping how the window is set up and the fields as
    /// typed, except those that belong to the machine and config left: the config file (Save would write the
    /// new config over it), a motor number the new machine may not have, and the sweep amplitude where it is
    /// still the default for the old motors (`old_amplitude`), and the "Export FMU" dialog, which was about the machine
    /// left. The model left is given back.
    pub(super) fn restart(&mut self, fresh: Self, old_amplitude: Option<f64>) -> Self {
        let (paused, speed, exaggeration, window, inputs) =
            (self.paused, self.speed, self.exaggeration, self.window_s, self.inputs.clone());
        // The runs kept are compared across machines and configs: they stay, as do the units.
        // So are the jobs that report on them and what was said (a refusal at start-up).
        let (runs, units, run_jobs) = (std::mem::take(&mut self.runs), self.units, std::mem::take(&mut self.run_jobs));
        let formulas = std::mem::take(&mut self.math.formulas);
        let (report_job, export_jobs, mut messages) =
            (self.report_job.take(), std::mem::take(&mut self.export_jobs), std::mem::take(&mut self.messages));
        let fmu = std::mem::take(&mut self.fmu);
        let left = std::mem::replace(self, fresh);
        (self.runs, self.units, self.run_jobs) = (runs, units, run_jobs);
        self.math.formulas = formulas;
        // The limits said are those of the config left.
        messages.retain(|(key, _)| !key.starts_with("limit-"));
        self.messages.splice(0..0, messages);
        (self.report_job, self.export_jobs) = (report_job, export_jobs);
        self.fmu.keep(fmu);
        let parts = std::mem::take(&mut self.inputs.parts);
        let sweep_motor = inputs.sweep_motor.min(self.session.motors.len().saturating_sub(1));
        let sweep_amplitude = if old_amplitude == Some(inputs.sweep_amplitude) {
            self.inputs.sweep_amplitude
        } else {
            inputs.sweep_amplitude
        };
        // The new one's own, where it is of a file.
        let config_file = std::mem::take(&mut self.inputs.config_file);
        let compare_effect = if self.config.bool(&format!("effects.{}", inputs.compare_effect)).is_ok() {
            inputs.compare_effect.clone()
        } else {
            self.inputs.compare_effect.clone()
        };
        (self.window_s, self.inputs) =
            (window, Inputs { parts, config_file, sweep_motor, sweep_amplitude, compare_effect, fmu: None, ..inputs });
        self.set_paused(paused);
        self.set_speed(speed);
        self.set_exaggeration(exaggeration);
        left
    }

    /// The part fields show the parts the config names.
    pub(super) fn show_parts(&mut self) {
        for (field, key) in self.inputs.parts.iter_mut().zip(PARTS) {
            *field =
                self.config.get(&format!("parts.{key}")).ok().and_then(|name| name.as_str()).unwrap_or("").to_string();
        }
    }

    /// Opens a config file for the machine shown: it replaces the running config, as switching machine does.
    /// A file that cannot be read, or that the machine refuses, is reported and the running config stays.
    /// A config of another machine (one this machine refuses and that one reads) switches to that machine.
    /// A machine file (one with a `[machine]` table, or any `.json`; see docs/machine-files.md) brings its own
    /// machine and replaces the machine shown too.
    pub fn open_config(&mut self, path: &str) {
        let (entry, lang, path) = (self.entry, self.lang, path.to_string());
        self.open_machine(Opened::File, move || Self::of_file(entry, lang, &path), |_, _| ());
    }

    /// The machine and config of the file `path` started; `entry` is the machine shown.
    fn of_file(entry: &'static MachineEntry, lang: &'static str, path: &str) -> Result<Self, Message> {
        let json = path.to_ascii_lowercase().ends_with(".json");
        let text =
            sim_core::files::read(path).map(|b| decode(&b)).map_err(|e| ("ui-file-unreadable", format!("{path}: {e}")));
        // The editor has an older file as this version writes it; Save then writes that.
        let text = if json { text } else { text.map(|text| upgrade::read(upgrade::Kind::Config, text, path)) };
        let (mut fresh, said) = if is_machine_file(path, text.as_deref().ok()) {
            let entry = sim_machines::load_file(std::path::Path::new(path)).map_err(|e| {
                let line = e.line.map_or(String::new(), |l| format!(":{l}"));
                (e.error.key(), format!("{path}{line}: {}", e.error.detail()))
            })?;
            // Save writes over a TOML file's own text, comments and all: the entry's text is the file's with a
            // float key written whole as a float (`Config::floats_as_in`) and without comments then.
            let text = if json { entry.default_config.to_string() } else { text? };
            (Self::with_config(entry, lang, entry.config(), text).map_err(refusal)?, "ui-machine-file-opened")
        } else {
            let text = text?;
            let entry = match sim_components::load_config(entry, &text) {
                Ok(_) => entry,
                Err(e) => *MACHINES
                    .iter()
                    .find(|m| sim_components::load_config(m, &text).is_ok())
                    .ok_or_else(|| (e.key(), e.detail().to_string()))?,
            };
            let config = sim_components::load_config(entry, &text).map_err(refusal)?;
            (Self::with_config(entry, lang, config, text).map_err(refusal)?, "ui-config-opened")
        };
        // A JSON file is held as TOML: Save does not write that over it.
        fresh.inputs.config_file = if json { String::new() } else { path.to_string() };
        fresh.file = path.to_string();
        fresh.messages.push((said, path.to_string()));
        Ok(fresh)
    }

    /// Writes the config as edited to a file: over the text it was read from, so that the comments and layout
    /// of that file stay, wherever only values have changed.
    /// A file that holds a config of another machine, or a machine file (a `[machine]` table), is not overwritten.
    pub fn save_config(&mut self, path: &str) {
        // A machine file is written back by the config that was opened from it (its own `[machine]` table), by no other.
        let machine_of = |text: &str| Config::parse(text).ok().and_then(|c| c.get("machine").ok().cloned());
        // A JSON machine file is read as the TOML it stands for; Save writes TOML, which is no JSON file.
        let json = path.to_ascii_lowercase().ends_with(".json");
        // A file that is there and cannot be read (or, for .json, parsed) is not written over.
        let old = match sim_core::files::read(path) {
            Ok(bytes) => Some(decode(&bytes)),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
            Err(e) => return self.say(("ui-file-unreadable", format!("{path}: {e}"))),
        };
        let toml = match &old {
            Some(old) if json => match sim_machines::json_to_toml(old) {
                Ok(toml) => Some(toml),
                Err(e) => return self.say(("ui-file-unreadable", format!("{path}: {}", e.detail()))),
            },
            old => old.clone(),
        };
        let target = toml.as_deref().and_then(machine_of).filter(|m| m.is_table());
        if target.is_some() && (json || target != machine_of(&self.config_text)) {
            return self.say(("ui-config-machine-file", path.into()));
        }
        let other_machine = old.filter(|old| sim_components::load_config(self.entry, old).is_err()).and_then(|old| {
            MACHINES.iter().find(|m| m.id != self.entry.id && sim_components::load_config(m, &old).is_ok())
        });
        if let Some(other) = other_machine {
            let name = self.tr.tr(other.key).to_string();
            return self.say(("ui-config-other-machine", format!("{path}: {name}")));
        }
        let written = saved_text(&self.config, &self.config_text).and_then(|text| {
            sim_core::files::write_atomic(std::path::Path::new(path), &text)
                .map_err(|e| ("ui-config-save-failed", format!("{path}: {e}")))?;
            Ok(text)
        });
        match written {
            Ok(text) => {
                self.config_text = text;
                self.clean = self.config.clone();
                self.inputs.config_file = path.into();
                self.file = path.into();
                self.say(("ui-config-saved", path.into()));
            }
            Err(message) => self.say(message),
        }
    }

    /// Where Save puts the config without asking: the file last opened or saved to, but not a JSON machine file (the
    /// config is written as TOML); `None` where the file dialog is to be asked.
    pub fn save_target(&self) -> Option<String> {
        Some(self.file.clone()).filter(|f| !f.is_empty() && !f.to_ascii_lowercase().ends_with(".json"))
    }

    /// Where the file dialog starts when Save is asked for over an open and `save_target` has no file: beside the JSON
    /// machine file the config came from, as TOML; nowhere for a config from no file (not the field, which names the
    /// file about to be opened).
    pub fn save_suggestion(&self) -> String {
        if self.file.is_empty() {
            return String::new();
        }
        std::path::Path::new(&self.file).with_extension("toml").display().to_string()
    }

    /// The config differs from what was last opened, saved or taken from the machine's default.
    pub fn dirty(&self) -> bool {
        self.config != self.clean
    }

    /// There is work no file has: edits, or a machine that was made here and never saved.
    pub fn unsaved(&self) -> bool {
        self.dirty() || (self.file.is_empty() && !MACHINES.iter().any(|m| m.id == self.entry.id))
    }

    /// Writes down the work as it is now (`draft`), off the window's thread.
    pub fn draft(&self) -> impl FnOnce() -> Result<Draft, Message> + Send + use<> {
        let (config, text) = (self.config.clone(), self.config_text.clone());
        let mut draft = Draft {
            machine: self.entry.id.to_string(),
            file: self.file.clone(),
            saved_s: 0,
            at: Default::default(),
            text: String::new(),
            drawing: self.drawing.as_ref().map(|d| d.text.clone()),
            inputs: self.inputs.clone(),
        };
        move || {
            draft.text = saved_text(&config, &text)?;
            draft.saved_s = std::time::UNIX_EPOCH.elapsed().map_or(0, |d| d.as_secs());
            Ok(draft)
        }
    }

    /// Opens a draft in place of the machine shown: as unsaved as it was, over the file it was of, which is only read.
    pub fn open_draft(&mut self, draft: Draft) {
        let lang = self.lang;
        let (file, text, id) = (draft.file.clone(), draft.text, draft.machine);
        let start = move || {
            let own = toml::from_str::<toml::Table>(&text).is_ok_and(|t| t.get("machine").is_some_and(Value::is_table));
            let entry = if own {
                sim_machines::load_text(&text, &id).map_err(refusal)?
            } else {
                sim_machines::find(&id).ok_or(("ui-draft-unreadable", id))?
            };
            // Written by the version before, where the crash was before an update.
            let text = if own { text } else { upgrade::read(upgrade::Kind::Config, text, &file) };
            let config =
                if own { entry.config() } else { sim_components::load_config(entry, &text).map_err(refusal)? };
            let mut model = Self::with_config(entry, lang, config, text).map_err(refusal)?;
            // What is saved is the file as it is now; of a machine that was made here and never saved, nothing.
            let saved = std::fs::read(&file).ok().and_then(|bytes| {
                let text = decode(&bytes);
                match own {
                    true => sim_machines::load_text(&text, entry.id).ok().map(|e| e.config()),
                    false => sim_components::load_config(entry, &text).ok(),
                }
            });
            if let Some(saved) = saved.or_else(|| (!own).then(|| entry.config())) {
                model.clean = saved;
            }
            Ok(model)
        };
        let (file, drawing, inputs, at) = (draft.file, draft.drawing, draft.inputs, draft.at);
        self.open_machine(Opened::File, start, move |model, _| {
            let motors = model.session.motors.len().saturating_sub(1);
            let config_file = if file.to_ascii_lowercase().ends_with(".json") { String::new() } else { file.clone() };
            // A family this version has not is of a draft of another.
            let new_machine = inputs.new_machine.clone().filter(|form| form.family < FAMILIES.len());
            let sweep_motor = inputs.sweep_motor.min(motors);
            model.inputs = Inputs { config_file, sweep_motor, new_machine, ..inputs };
            model.file = file;
            model.restored = Some(at);
            if let Some(text) = drawing {
                model.redraw(text);
            }
            model.say(("ui-draft-restored", String::new()));
        });
    }

    /// Runs `write` in a thread of its own; what it says comes with `poll`.
    /// Beside the file it wrote, whose name its message ends with, what that was made with (`provenance::table`), as the
    /// command line does.
    pub(super) fn write_in_background(&mut self, write: impl FnOnce() -> Result<Message, Message> + Send + 'static) {
        let made = self.made_with();
        self.export_jobs.push(Job::spawn(move |_| {
            let done = write()?;
            let (path, made) = (format!("{}.source.toml", done.1), made().map_err(refusal)?);
            let text = sim_components::provenance::table(Some(&made), &[]).to_string();
            sim_core::files::write_atomic(std::path::Path::new(&path), text)
                .map_err(|e| ("ui-export-failed", format!("{path}: {e}")))?;
            Ok(vec![done])
        }));
    }

    /// Works out, off the window's thread, what a result of the config as it is now is made with.
    pub fn made_with(&self) -> impl FnOnce() -> Result<sim_components::provenance::Provenance, ConfigError> + use<> {
        let (entry, config, text) = (self.entry, self.config.clone(), self.config_text.clone());
        move || {
            let resolved = sim_components::catalog::resolve(entry, &config)?;
            sim_components::provenance::Provenance::of(entry, &text, &config, &resolved)
        }
    }

    /// As `write_in_background`, for a file that is there at once where no window waits.
    pub(crate) fn write_soon(&mut self, write: impl FnOnce() -> Vec<Message> + Send + 'static) {
        self.export_jobs.push(Job::soon(move |_| Ok(write())));
        self.take_written();
    }

    /// CSV files still being written.
    pub fn exporting(&self) -> bool {
        !self.export_jobs.is_empty()
    }

    pub fn report_running(&self) -> bool {
        self.report_job.is_some()
    }

    /// Writes the machine as it stands now for a CAD program (`sim_components::cad`), STEP or GLB by the ending.
    pub fn export_cad(&mut self, path: &str) {
        let (path, id, scene) = (path.to_string(), self.entry.id, self.scene.clone());
        self.write_soon(move || {
            let written = match sim_components::cad::file(&path, id, &scene) {
                Some(file) => {
                    sim_core::files::write_atomic(std::path::Path::new(&path), file).map_err(|e| format!("{path}: {e}"))
                }
                None => Err(path.clone()),
            };
            vec![written.map_or_else(|e| ("ui-cad-failed", e), |()| ("cad-written", path))]
        });
    }

    /// Writes the machine or its cycle for another program (`sim_components::export`), by the ending.
    pub fn export_for(&mut self, path: &str) {
        let (entry, config, tr, path) = (self.entry, self.config.clone(), self.tr.clone(), path.to_string());
        self.write_soon(move || {
            vec![match sim_components::export::file(&path, entry, &config, &tr) {
                None => ("ui-export-for-failed", path),
                Some(Err(e)) => refusal(e),
                Some(Ok(bytes)) => match sim_core::files::write_atomic(std::path::Path::new(&path), bytes) {
                    Ok(()) => ("ui-fmu-written", path),
                    Err(e) => ("ui-export-for-failed", format!("{path}: {e}")),
                },
            }]
        });
    }

    /// Writes the mechanics as a linear model at the start pose (`sim_components::linear`), MATLAB or Python by the ending.
    pub fn export_linear(&mut self, path: &str, friction: sim_components::linear::Friction) {
        let (entry, config, tr, path) = (self.entry, self.config.clone(), self.tr.clone(), path.to_string());
        self.write_soon(move || {
            vec![match sim_components::linear::linearise(entry, &config, None, friction) {
                Err(e) => refusal(e),
                Ok(model) => match model.file(&path, entry.id, &tr) {
                    None => ("ui-linear-failed", path),
                    Some(text) => match sim_core::files::write_atomic(std::path::Path::new(&path), text) {
                        Ok(()) => ("ui-linear-written", path),
                        Err(e) => ("ui-linear-failed", format!("{path}: {e}")),
                    },
                },
            }]
        });
    }

    /// Writes the sizing report of the config as it is now (`sim_components::report`) to `path`, as PDF for a name
    /// ending in .pdf and as HTML otherwise, with the error bands and the numerical error where the analysis panel asks
    /// for them. In the background: the runs take a while.
    pub fn export_report(&mut self, path: &str) {
        let (entry, config, text, lang, tr) =
            (self.entry, self.config.clone(), self.config_text.clone(), self.lang, self.tr.clone());
        let source = if self.file.is_empty() { tr.tr("report-default-config").to_string() } else { self.file.clone() };
        let (more, path) = ([self.inputs.bands, self.inputs.numerics], path.to_string());
        self.report_job = Some(Job::spawn(move |_| {
            let write = || -> Result<Message, Message> {
                let report = sim_components::report::make(entry, &text, &source, &config, &config, more, &tr)
                    .map_err(|e| (e.key(), e.detail().to_string()))?;
                let bytes = report.file(&path, lang).map_err(|e| (e.key(), e.detail().to_string()))?;
                sim_core::files::write_atomic(std::path::Path::new(&path), bytes)
                    .map_err(|e| ("ui-report-failed", format!("{path}: {e}")))?;
                Ok(("ui-report-written", path.clone()))
            };
            write()
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::tests::until;

    /// A float the user wrote as `4` is 4.0 in the loaded config; saving leaves that text as it is, comments and all,
    /// until the value changes, and then writes the new value in place.
    #[test]
    fn saving_keeps_a_whole_number_the_user_typed() {
        // The machine file, not the crate: the app names no machine (tests/architecture.rs).
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/single-axis.toml");
        let entry = sim_machines::load_file(std::path::Path::new(file)).unwrap();
        let text = entry.default_config.replacen("carriage_kg = 4.0", "carriage_kg = 4", 1);
        assert_ne!(text, entry.default_config);
        let mut config = sim_components::load_config(entry, &text).unwrap();
        assert_eq!(saved_text(&config, &text).unwrap(), text);
        config.set_text("mass.carriage_kg = 5.5").unwrap();
        assert_eq!(saved_text(&config, &text).unwrap(), text.replacen("carriage_kg = 4", "carriage_kg = 5.5", 1));
        // A part of a kind the file names none of goes onto a line of its own in [parts]; every comment stays.
        sim_components::set_config_text(entry, &mut config, "parts.bearing = \"6205-C\"").unwrap();
        let saved = saved_text(&config, &text).unwrap();
        assert!(saved.contains("\nbearing = \"6205-C\"\n") && saved.lines().count() == text.lines().count() + 1);
    }

    /// A TOML machine file with a float written whole is saved over itself as the user wrote it, comments and all
    /// (the entry's own config text has the float as 4.0 and no comments), and a changed value is written in place.
    #[test]
    fn saving_a_machine_file_keeps_its_text() {
        let shipped = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/single-axis.toml"));
        let text = shipped.unwrap().replacen("carriage_kg = 4.0", "carriage_kg = 4", 1);
        let file = std::env::temp_dir().join(format!("model-machine-file-{}.toml", std::process::id()));
        std::fs::write(&file, &text).unwrap();
        let path = file.display().to_string();
        let mut model = Model::new(sim_machines::MACHINES[0], "en");
        model.open_config(&path);
        assert_eq!(model.file, path, "{:?}", model.messages);
        assert!(model.config.get("mass.carriage_kg").unwrap().is_float());
        model.save_config(&path);
        let saved = std::fs::read_to_string(&file).unwrap();
        model.config.set_text("mass.carriage_kg = 4.5").unwrap();
        model.save_config(&path);
        let changed = std::fs::read_to_string(&file).unwrap();
        std::fs::remove_file(&file).ok();
        assert!(saved == text, "the machine file lost its text on Save");
        assert_eq!(changed, text.replacen("carriage_kg = 4", "carriage_kg = 4.5", 1));
    }

    /// Where a window waits, another machine is built in the background: the one shown stays, takes no edits that would go
    /// with it, and of two picked the newer one comes; called off, neither does.
    #[test]
    fn another_machine_is_built_behind_the_one_shown() {
        let mut model = Model::new(MACHINES[0], "en");
        let before = sim_components::analysis::set_window(sim_components::analysis::Window::Guarded);
        model.set_machine(MACHINES[1]);
        assert_eq!((model.entry.id, model.opened), (MACHINES[0].id, None));
        assert!(model.opening().is_some() && model.catching_up().is_some() && model.working());
        let version = model.config.version();
        model.set_param("drive.peak_torque_nm", Value::Float(1.0));
        assert_eq!((model.config.version(), model.messages.last().unwrap().0), (version, "ui-opening-edit"));
        model.set_machine(MACHINES[2]);
        model.set_language("de");
        until(&mut model, "the machine picked last", |m| m.opened.is_some());
        assert_eq!((model.entry.id, model.lang, model.opened.take()), (MACHINES[2].id, "de", Some(Opened::Machine)));
        assert!(model.opening().is_none());
        model.set_machine(MACHINES[0]);
        model.cancel_job(JobRef::Opening);
        until(&mut model, "the end of it", |m| m.opening().is_none());
        assert_eq!((model.entry.id, model.opened), (MACHINES[2].id, None));
        assert_eq!(model.messages.last().unwrap().0, "ui-job-cancelled");
        sim_components::analysis::set_window(before);
    }
}
