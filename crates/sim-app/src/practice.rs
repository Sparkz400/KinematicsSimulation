//! The commissioning tab: stopping, the safety distance, the stop function's performance level, cables and cabinet, the
//! positioning accuracy, the measuring runs with how exact the model is, the geometry from measured poses, the tolerances,
//! all loops' stability together, the velocity loops tuned to their margins, the parts' strength and the cycle with full physics (`sim_components::{practice, measure,
//! calibrate, tolerances, mimo, strength, full_physics}`). The computations are jobs of `search_views`; here are their
//! inputs, their files and what goes to disk.

use crate::model::{Message, Model};
use crate::search_views::ViewJob;
use sim_components::finding::Findings;
use sim_components::import::{Mapping, decode, import};
use sim_components::practice::{self, How, Study};
use sim_components::trace::{Trace, TraceError};
use sim_components::{accuracy, calibrate, catalog, full_physics, measure, mimo, strength, tolerances, tune};
use sim_core::{Config, ConfigError, MachineEntry};
use std::path::Path;

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PracticeForm {
    /// Moments of the cycle the machine is stopped at.
    pub stops: usize,
    /// Whether the worst stop within the bounds is looked for.
    pub worst: bool,
    /// Runs over what is uncertain that give each row its lowest and highest value; 0: none.
    pub samples: usize,
    /// The recording the model is matched to, those it is only compared with (separated by ";"), and how a drive's own
    /// export is read (a mapping file; "" for the simulator's own columns).
    pub fit_file: String,
    pub check_files: String,
    pub map_file: String,
    pub poses: usize,
    pub poses_file: String,
    pub known_frame: bool,
    /// The margins the velocity loops are tuned to, and whether a notch is tried.
    pub tune: tune::Targets,
    /// The config's keys that rest on estimates, as the full-physics study names them (`Model::assume`).
    pub assumed: Vec<String>,
}

impl Default for PracticeForm {
    fn default() -> Self {
        Self {
            stops: 20,
            worst: true,
            samples: 0,
            fit_file: String::new(),
            check_files: String::new(),
            map_file: String::new(),
            poses: 40,
            poses_file: String::new(),
            known_frame: false,
            tune: tune::Targets::default(),
            assumed: Vec::new(),
        }
    }
}

/// A finished study: the config it was made for, its findings, and the config with what it found where it finds one.
pub struct Studied {
    pub kind: ViewJob,
    pub config: Config,
    pub findings: Findings,
    pub found: Option<Config>,
    /// The tab's inputs it was made from.
    pub form: PracticeForm,
}

impl Studied {
    /// Whether it still answers what the tab asks: the same config and, of its own inputs, the same.
    pub fn current(&self, config: &Config, form: &PracticeForm) -> bool {
        let of = |f: &PracticeForm| match self.kind {
            ViewJob::Safety | ViewJob::Stop => {
                PracticeForm { stops: f.stops, worst: f.worst, samples: f.samples, ..PracticeForm::default() }
            }
            ViewJob::Electrics | ViewJob::Networks | ViewJob::Accuracy | ViewJob::Contact => {
                PracticeForm { samples: f.samples, ..PracticeForm::default() }
            }
            ViewJob::Performance
            | ViewJob::Tolerances
            | ViewJob::CoupledMargins
            | ViewJob::Strength
            | ViewJob::FullPhysics => PracticeForm::default(),
            ViewJob::Tune => PracticeForm { tune: f.tune, ..PracticeForm::default() },
            ViewJob::Calibrate => {
                PracticeForm { poses_file: f.poses_file.clone(), known_frame: f.known_frame, ..PracticeForm::default() }
            }
            _ => PracticeForm {
                fit_file: f.fit_file.clone(),
                check_files: f.check_files.clone(),
                map_file: f.map_file.clone(),
                ..PracticeForm::default()
            },
        };
        self.config == *config && of(&self.form) == of(form)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum File {
    Fit,
    Check,
    Map,
    Poses,
}

/// What the tab asks for besides its jobs; each opens a dialog of the system for the file or folder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PracticeAction {
    Pick(File),
    WriteRuns,
    WritePoses,
    Report(ViewJob),
}

fn refused(e: ConfigError) -> Message {
    (e.key(), e.detail().to_string())
}

/// Runs the study `kind` (one of this tab's).
pub fn study(
    kind: ViewJob,
    entry: &'static MachineEntry,
    config: &Config,
    form: &PracticeForm,
) -> Result<(Findings, Option<Config>), Message> {
    let what = match kind {
        ViewJob::Safety => Some(Study::Safety),
        ViewJob::Stop => Some(Study::Stop(None)),
        ViewJob::Electrics => Some(Study::Electrics),
        ViewJob::Networks => Some(Study::Networks),
        ViewJob::Accuracy => Some(Study::Accuracy(accuracy::Settings::default())),
        ViewJob::Performance => Some(Study::Performance),
        ViewJob::Contact => Some(Study::Contact),
        _ => None,
    };
    if let Some(what) = what {
        let samples = if what == Study::Performance { 0 } else { form.samples };
        let how = How { stops: form.stops, worst: form.worst, samples, ..How::default() };
        return practice::study(entry, config, config, what, how).map(|found| (found, None)).map_err(refused);
    }
    let cfg = catalog::resolve(entry, config).map_err(refused)?;
    match kind {
        ViewJob::Tolerances => {
            tolerances::study(entry, &cfg, tolerances::Settings::default()).map(|f| (f, None)).map_err(refused)
        }
        ViewJob::CoupledMargins => mimo::study(entry, config).map(|f| (f, None)).map_err(refused),
        ViewJob::Tune => {
            let done = tune::velocity_loops(entry, &cfg, &form.tune).map_err(refused)?;
            Ok((done.findings(&form.tune), Some(done.config)))
        }
        ViewJob::Strength => strength::study(entry, config).map(|f| (f, None)).map_err(refused),
        ViewJob::FullPhysics => {
            let assumed: Vec<&str> = form.assumed.iter().map(String::as_str).collect();
            full_physics::study(entry, config, &assumed).map(|f| (f, None)).map_err(refused)
        }
        ViewJob::Calibrate => {
            let text = text_of(&form.poses_file)?;
            let poses = calibrate::parse(entry, &cfg, &text).map_err(refused)?;
            let done = calibrate::fit(entry, &cfg, &poses, form.known_frame).map_err(refused)?;
            Ok((done.findings, Some(done.config)))
        }
        _ => {
            let machine = (entry.build)(&cfg).map_err(refused)?;
            let load = |file: &str| trace_of(file, form.map_file.trim(), machine.motors());
            let fit = load(form.fit_file.trim())?;
            let checks = form.check_files.split(';').map(str::trim).filter(|f| !f.is_empty());
            let checks: Vec<(String, Trace)> =
                checks.map(|file| Ok((measure::name_of(file), load(file)?))).collect::<Result<_, Message>>()?;
            let done = measure::evaluate(entry, &cfg, &fit, &checks).map_err(|e| (e.key, e.detail))?;
            Ok((done.findings, Some(done.config)))
        }
    }
}

fn text_of(file: &str) -> Result<String, Message> {
    let bytes = sim_core::files::read(file.trim()).map_err(|e| ("ui-file-unreadable", format!("{file}: {e}")))?;
    Ok(decode(&bytes))
}

fn trace_of(file: &str, map: &str, motors: &[sim_core::MotorInfo]) -> Result<Trace, Message> {
    let text = text_of(file)?;
    let wrong = |e: TraceError| (e.key, format!("{file}: {}", e.detail));
    let trace = if map.is_empty() {
        Trace::parse(&text, motors).map_err(wrong)?
    } else {
        import(&text, &Mapping::parse(&text_of(map)?).map_err(wrong)?).map_err(wrong)?.trace
    };
    if trace.motors.len() != motors.len() {
        return Err(("error-import-map", format!("{file}: {} / {}", trace.motors.len(), motors.len())));
    }
    Ok(trace)
}

/// `bytes` written to `path`: what is said of it.
pub(crate) fn written(path: &str, bytes: Result<Vec<u8>, Message>) -> Message {
    let done = bytes.and_then(|bytes| {
        sim_core::files::write_atomic(Path::new(path), bytes).map_err(|e| ("ui-report-failed", format!("{path}: {e}")))
    });
    done.map_or_else(|e| e, |()| ("ui-project-written", path.to_string()))
}

impl Model {
    /// Puts the keys that rest on estimates into the tab's inputs, for the full-physics study.
    pub fn assume(&mut self) {
        let keys = self.made_with()().map(|made| made.assumed.into_iter().map(|(key, ..)| key).collect());
        self.inputs.practice.assumed = keys.unwrap_or_default();
    }

    /// The measuring runs and the instructions into `folder`.
    pub fn write_runs(&mut self, folder: &str) {
        let (entry, config, tr, folder) = (self.entry, self.config.clone(), self.tr.clone(), folder.to_string());
        self.write_soon(move || {
            let files = catalog::resolve(entry, &config).and_then(|cfg| {
                let runs = measure::plan(entry, &cfg)?;
                Ok(measure::files((entry.build)(&cfg)?.as_ref(), &runs, &tr))
            });
            let path = |name: String| Path::new(&folder).join(name).display().to_string();
            match files {
                Ok(files) => files.into_iter().map(|(name, bytes)| written(&path(name), Ok(bytes))).collect(),
                Err(e) => vec![refused(e)],
            }
        });
    }

    /// The table of poses to measure into `path`.
    pub fn write_poses(&mut self, path: &str) {
        let (entry, config, n) = (self.entry, self.config.clone(), self.inputs.practice.poses);
        let path = path.to_string();
        self.write_soon(move || {
            let table = catalog::resolve(entry, &config).and_then(|cfg| calibrate::plan(entry, &cfg, n));
            vec![written(&path, table.map(String::into_bytes).map_err(refused))]
        });
    }

    pub fn write_study(&mut self, kind: ViewJob, path: &str) {
        let Some(study) = self.views.studied(kind) else { return };
        let (made, tr, title) = (self.made_with(), self.tr.clone(), self.tr.tr(self.entry.key).to_string());
        let (findings, path, lang) = (study.findings.clone(), path.to_string(), self.lang);
        self.write_soon(move || {
            let file = made().and_then(|made| findings.report(&title, Some(&made), &tr).file(&path, lang));
            vec![written(&path, file.map_err(refused))]
        });
    }
}
