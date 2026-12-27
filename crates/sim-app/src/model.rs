//! Everything the interface shows and edits, without any drawing: the chosen machine and language,
//! the config being edited, the scope history, tuning and analysis results. The window code only draws
//! this and calls its methods.

use crate::runs::{History, Run, RunStore, Thinned, Trace as ScopeTrace, Units};
use crate::scope_math::ScopeMath;
use crate::session::{Event, Request, Session, extend_trail};
use sim_components::Command;
use sim_components::analysis::{
    Band, Comparison, CycleLoad, Optimised, Progress, Sensitivity, SweepPoint, Verdict, Worst, any_not_finite,
    default_sweep_amplitude,
};
use sim_components::catalog::Candidate;
use sim_components::identify::SweepFit;
use sim_components::parameters::{Family, Row as DriveParameter};
use sim_core::{Config, ConfigError, Machine, MachineEntry, Scene, Translations, upgrade};
use sim_machines::{MACHINES, translations};
use std::collections::{HashMap, VecDeque};
use std::sync::{Arc, Mutex};
use toml::Value;

/// Samples kept for the scopes: one minute at one per millisecond.
pub const HISTORY: usize = 60_000;

/// A message for the user, as a translation key and its argument.
pub type Message = (&'static str, String);

mod analyse;
mod edit;
mod files;
mod fmu;
mod kept;
mod labels;
mod new_machine;
mod schematic;
mod scopes;
mod sitting;
mod tables;
mod views;
pub use analyse::*;
pub use edit::*;
pub use files::*;
pub use fmu::{FmuForm, Package};
pub use kept::Edited;
use kept::Kept;
pub use labels::*;
pub use new_machine::{FAMILIES, NewMachine};
pub use schematic::{AXES, Draw, Drawing, Handle};
pub use scopes::*;
pub use sitting::Sitting;
pub use tables::*;
pub use views::*;
mod lesson;
pub use lesson::Course;
mod simple;
pub use simple::{Outcome, Verdicts};

/// What a refused config says.
fn refusal(e: ConfigError) -> Message {
    (e.key(), e.detail().to_string())
}

/// What the views work out from the history or the config, kept until what it was worked out from changes: a frame
/// asks for them some sixty times a second, and building the machine from the config takes milliseconds.
#[derive(Default)]
struct Cache {
    /// Per signal shown its trace over the scopes' window (`Model::trace`), for the view it was taken of
    /// (`Model::view_key`), and what works it out.
    traces: HashMap<usize, (ViewKey, Arc<ScopeTrace>, Thinned)>,
    /// The machine the config builds, for the views that ask it (friction, thermal parts, belt sections).
    machine: Kept<u64, Option<Box<dyn Machine>>>,
    /// What the motors' drives give, for the config (`Model::drives`).
    drives: Kept<u64, Option<Arc<Drives>>>,
    /// The body last asked for with what it is of, and by which drives (`Model::ability`).
    ability: Option<(sim_components::ability::Quantity, Arc<Drives>, Vec<f64>, Option<Arc<Ability>>)>,
    /// The planned time of each segment of the cycle, for the config (`Model::segment_times`).
    plan: Kept<u64, Option<Vec<f64>>>,
    /// The parts list, for the config (`Model::parts`).
    parts: Kept<u64, Vec<sim_components::catalog::Part>>,
    /// The drive parameters, for the config and the family asked for (`Model::drive_parameters`).
    parameters: Kept<(u64, Option<Family>), Result<Vec<DriveParameter>, Message>>,
    /// The workspace map, for the config, the height asked for and the grid.
    workspace: Kept<(u64, Option<u64>, usize), Option<Arc<WorkspaceSlice>>>,
    /// The body of all the places the tool reaches, for the config.
    reach: Kept<u64, Option<Arc<sim_components::reach::Reach>>>,
    /// Per kind of analysis whether its result is outdated, for the config and the result.
    outdated: [Option<(u64, u64, bool)>; 9],
    /// The coloured path, for the quantity and the path run (the address and length of its time column).
    path: Option<((crate::insight::PathQuantity, usize, usize), Option<Arc<crate::insight::PathColours>>)>,
    /// The run comparison's plots (`Model::run_plots`), for the runs' version, the units and the language.
    run_plots: Option<((u64, Units, &'static str), Arc<Vec<RunPlot>>)>,
}

impl Cache {
    /// Takes in what the background has worked out, and tells since when something is still being worked out.
    fn settle(&mut self) -> Option<std::time::Instant> {
        self.machine.settle();
        self.drives.settle();
        self.plan.settle();
        self.parts.settle();
        self.parameters.settle();
        self.workspace.settle();
        self.reach.settle();
        let since = [
            self.machine.since(),
            self.drives.since(),
            self.plan.since(),
            self.parts.since(),
            self.parameters.since(),
            self.workspace.since(),
            self.reach.since(),
        ];
        since.into_iter().flatten().min()
    }
}

/// The config a result was computed for, resolved too where the result's tables read the parts' ratings; its version
/// tells one result from the next.
struct Computed {
    config: Config,
    resolved: Option<Config>,
    version: u64,
}

/// Another machine, or the one shown anew, is being built and started in the background, to take the place of the one
/// shown (`Model::open`).
struct Opening {
    kind: Opened,
    since: std::time::Instant,
    progress: Arc<Progress>,
    /// Puts it in place once it is ready, or says why it cannot be: whether it is in place; `None` before.
    #[allow(clippy::type_complexity)]
    take: Box<dyn FnMut(&mut Model) -> Option<bool> + Send + Sync>,
}

pub struct Model {
    pub entry: &'static MachineEntry,
    pub lang: &'static str,
    pub tr: Translations,
    /// The config as edited. The simulation may yet refuse the last edits.
    pub config: Edited,
    /// The text the config was read from (the machine's default or a file), whose comments and layout a
    /// saved file keeps.
    pub(crate) config_text: String,
    /// The file the config was last opened from or saved to ("" for none): apart from the field a path is typed
    /// into, which may name a file about to be opened. A JSON machine file is held here too (to be reopened at the
    /// next start), though Save does not write over it (`save_target`).
    pub file: String,
    /// The last config the simulation took, to go back to when it refuses one, and the configs sent to it
    /// that it has not answered yet, oldest first.
    accepted: Config,
    sent: VecDeque<Config>,
    /// What is being opened, and what was since the window last asked (`take_opened`).
    opening: Option<Opening>,
    pub opened: Option<Opened>,
    /// How long the last `poll` took.
    pub polled: std::time::Duration,
    /// The config as last opened, saved or taken from the machine's default: `dirty` is a difference from it.
    clean: Config,
    /// The machine's default config, which `changed_params` compares with.
    default: Config,
    /// The configs before each edit (`UNDO_STEPS` at most, oldest first) and those undone, for `undo` and `redo`.
    undone: Vec<Config>,
    redone: Vec<Config>,
    /// The machine as a schematic, while it is open.
    pub drawing: Option<Drawing>,
    /// The path and time of the last edit of one value, so that a drag is one step (`record_edit`).
    last_edit: Option<(String, std::time::Instant)>,
    pub session: Session,
    /// The end of the simulation thread has been reported.
    ended: bool,
    /// What struck since the sound last took it.
    pub switched: Vec<crate::session::Switched>,
    pub scopes: Vec<Scope>,
    pub history: History,
    /// The scopes' window as it was when they were frozen; the simulation runs on meanwhile. Only the window is kept,
    /// not the whole history, which on the six-axis arm is a hundred megabytes.
    pub frozen: Option<History>,
    /// How often the scopes were frozen, so that a cache tells one frozen window from the next.
    freezes: u64,
    /// The runs kept for comparing (`runs`), and the units speeds and lengths are shown in.
    pub runs: RunStore,
    pub units: Units,
    /// The user's formulas over the signals, and the scopes' cursors.
    pub math: ScopeMath,
    /// Runs being recorded (`record_run`), and CSV files being written (`export_traces`, `export_overlay`).
    run_jobs: Vec<Job<Run>>,
    export_jobs: Vec<Job<Vec<Message>>>,
    /// The replayed trace's overlay, worked out once when the trace arrives.
    overlay: Overlay,
    cache: Mutex<Cache>,
    /// When it took its commands and where its tool was, for the run compared beside it.
    pub track: crate::replay::Track,
    /// The segment of the cycle under way and the simulated time it began, where that is known (`Model::segment_now`).
    segment: Option<(usize, Option<f64>)>,
    /// What each segment took when it last ran through under the config in force, s (`Model::segment_times`).
    measured: Vec<Option<f64>>,
    /// Seconds of history the scopes show.
    pub window_s: f64,
    /// The newest scene; and those that came since the view last took them, for it to draw between them (`replay`).
    pub scene: Scene,
    pub arrived: crate::replay::Scenes,
    pub paused: bool,
    pub speed: f64,
    /// How many times larger the 3D view draws the parts' deflections (`Scene::exaggeration`).
    pub exaggeration: f64,
    /// Target of the next point-to-point move, per axis.
    pub target: Vec<f64>,
    pub messages: Vec<Message>,
    /// The draft of another run the work shown is from (`open_draft`), until this run has written its own.
    pub restored: Option<std::path::PathBuf>,
    pub tuning_axis: usize,
    pub tuning: Option<Tuning>,
    tuning_job: Option<Job<Tuning>>,
    /// The sizing report being written; answers with the message to show.
    report_job: Option<Job<Message>>,
    fmu: fmu::Export,
    pub inputs: Inputs,
    /// Results of the analysis panel, each for the config as it was when it was asked for.
    /// With the motors' torque-speed curves, to plot the operating points over.
    pub cycle_report: Option<(CycleLoad, Vec<Verdict>, Curves)>,
    /// The checks of the cycle with their error bands, where the cycle was analysed with them.
    pub bands: Option<Vec<Band>>,
    /// What the cycle's verdicts rest on and what was not judged (`CycleMarks`), with `cycle_report`.
    pub cycle_marks: Option<CycleMarks>,
    /// How many samples those bands are of; 0: each bounded value alone at its low and at its high bound.
    pub band_samples: usize,
    /// Per check the worst corner of the bounds found, and the paths of the bounds in the order its `high` has them.
    pub worst: Option<(Vec<Worst>, Vec<String>)>,
    /// The cycle as configured and the varied parameters, strongest first.
    pub sensitivity: Option<(CycleLoad, Vec<Sensitivity>)>,
    pub optimised: Option<Optimised>,
    /// The way round the obstacles `find_route` found, for the config as it was then; gone with the next edit.
    pub route: Option<RoutePreview>,
    route_job: Option<Job<Option<RoutePreview>>>,
    /// The motors of the search as ranked, and the supply they were searched for.
    pub candidates: Option<(Vec<Candidate>, String)>,
    pub path_run: Option<Arc<PathRun>>,
    /// Where the tool has been in the 3D scene since the machine took the planned path, a point per 0.1 mm of
    /// travel and the newest `session::TRAIL` of them: the path it really took, to draw beside the planned one. `None`
    /// before the machine has taken a path (it may refuse it), and after a reconfigure or the start of a cycle.
    pub trail: Option<Vec<[f64; 3]>>,
    pub trace_fit: Option<TraceFit>,
    /// Per motor the frequency response, at the frequencies `inputs` gave when it was asked for.
    pub sweeps: Option<Vec<Vec<SweepPoint>>>,
    /// Per motor the frequencies its response left out, where the machine drifted (`analysis::left_out`).
    pub sweep_left_out: Vec<Option<String>>,
    /// The measured response's fit, and the motor it was taken on.
    pub sweep_fit: Option<(usize, SweepFit)>,
    /// The effect comparison, with the effect that was switched.
    pub comparison: Option<(String, Comparison)>,
    /// The search's views, the ratio sweep, the kinematics comparison and the path tab's move maps (`search_views`).
    pub views: crate::search_views::Views,
    /// The loop-response tab's measurement and its result (`frequency`).
    pub loop_response: crate::frequency::LoopResponse,
    /// Per kind of analysis (`Analysis as usize`) the config its result was computed for. A result says
    /// nothing about another config: it is marked (`outdated`), and nothing of it is applied to one.
    computed_for: [Option<Computed>; 9],
    /// The jobs under way, each with the config it was started with. They answer with that config resolved too, where
    /// the result's tables need it.
    analysis_jobs: Vec<(Analysis, Config, Job<(Report, Option<Config>)>)>,
    /// The mode list, the band runs over the cycle's traces and their job (`insight`).
    pub insight: crate::insight::Insight,
    /// What the simple mode shows and has under way (`model/simple.rs`).
    pub simple: simple::Simple,
    /// The lesson under way: this model is then the lesson's, and the user's waits in it.
    pub course: Option<Course>,
}

pub fn texts(lang: &str, entry: &MachineEntry) -> Translations {
    let mut tr = translations(lang, entry);
    crate::I18N.iter().chain(sim_fmi::I18N).filter(|(l, _)| *l == lang).for_each(|(_, text)| tr.add(text));
    tr
}

impl Model {
    pub fn new(entry: &'static MachineEntry, lang: &'static str) -> Self {
        Self::with_config(entry, lang, entry.config(), entry.default_config.into())
            .expect("default config of a registered machine must run")
    }

    /// The machine running `config`, which was read from `text`.
    fn with_config(
        entry: &'static MachineEntry,
        lang: &'static str,
        config: Config,
        text: String,
    ) -> Result<Self, ConfigError> {
        let session = Session::start(entry, &config)?;
        Self::with_session(entry, lang, config, text, session)
    }

    fn with_session(
        entry: &'static MachineEntry,
        lang: &'static str,
        config: Config,
        text: String,
        session: Session,
    ) -> Result<Self, ConfigError> {
        let sweep_amplitude = default_sweep_amplitude(entry, &config)?;
        let mut model = Self {
            entry,
            lang,
            tr: texts(lang, entry),
            scopes: scopes_for(&session.signals),
            accepted: config.clone(),
            sent: VecDeque::new(),
            opening: None,
            opened: None,
            polled: Default::default(),
            clean: config.clone(),
            default: entry.config(),
            undone: Vec::new(),
            redone: Vec::new(),
            drawing: None,
            last_edit: None,
            config: Edited::new(config),
            config_text: text,
            file: String::new(),
            session,
            ended: false,
            switched: Vec::new(),
            history: History::new(HISTORY),
            frozen: None,
            freezes: 0,
            runs: RunStore::default(),
            units: Units::default(),
            math: ScopeMath::default(),
            run_jobs: Vec::new(),
            export_jobs: Vec::new(),
            overlay: Vec::new(),
            cache: Mutex::default(),
            track: Default::default(),
            segment: None,
            measured: Vec::new(),
            window_s: 5.0,
            scene: Scene::default(),
            arrived: crate::replay::Scenes::new(),
            paused: false,
            speed: 1.0,
            exaggeration: 1.0,
            target: Vec::new(),
            messages: Vec::new(),
            restored: None,
            tuning_axis: 0,
            tuning: None,
            tuning_job: None,
            report_job: None,
            fmu: Default::default(),
            inputs: Inputs { sweep_amplitude, ..Inputs::default() },
            cycle_report: None,
            cycle_marks: None,
            bands: None,
            band_samples: 0,
            worst: None,
            sensitivity: None,
            optimised: None,
            route: None,
            route_job: None,
            candidates: None,
            path_run: None,
            trail: None,
            trace_fit: None,
            sweeps: None,
            sweep_left_out: Vec::new(),
            sweep_fit: None,
            comparison: None,
            computed_for: Default::default(),
            analysis_jobs: Vec::new(),
            views: Default::default(),
            loop_response: Default::default(),
            insight: Default::default(),
            simple: Default::default(),
            course: None,
        };
        model.target = model.config.f64s("start.pose").unwrap_or_default();
        model.show_parts();
        // Guide friction to compare where the config has it, else the first effect.
        let effects: Vec<String> =
            model.effects().into_iter().map(|(path, ..)| path["effects.".len()..].to_string()).collect();
        model.inputs.compare_effect =
            effects.iter().find(|e| *e == "guide_friction").or(effects.first()).cloned().unwrap_or_default();
        // Here, where no window waits for it: the views ask for it from the first frame on.
        model.with_machine(|_| ());
        Ok(model)
    }

    /// Names the parts typed in `inputs.parts` in the config and applies it to the running simulation, as
    /// the motor search's button does. A name the catalogue does not have is refused; a config without
    /// `[parts]` gets the table, as on the command line.
    pub fn apply_parts(&mut self) {
        let names = self.inputs.parts.clone().map(|name| name.trim().to_string());
        if !names[1].is_empty() && !supplies().contains(&names[1].as_str()) {
            return self.say(("ui-search-bad-supply", names[1].clone()));
        }
        self.name_parts(names.each_ref().map(String::as_str));
    }

    pub fn set_language(&mut self, lang: &'static str) {
        self.lang = lang;
        self.tr = texts(lang, self.entry);
    }

    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
        self.session.send(Request::Pause(paused));
    }

    pub fn set_speed(&mut self, speed: f64) {
        self.speed = speed;
        self.session.send(Request::Speed(speed));
    }

    pub fn set_exaggeration(&mut self, factor: f64) {
        self.exaggeration = factor.clamp(1.0, 1.0e4);
        self.session.send(Request::Exaggeration(self.exaggeration));
    }

    /// Adds a message, unless it only repeats the last one: a refusal that comes back with every edit
    /// would otherwise bury everything else.
    pub fn say(&mut self, message: Message) {
        if self.messages.last() != Some(&message) {
            self.messages.push(message);
        }
    }

    pub fn command(&mut self, command: Command) {
        self.session.send(Request::Command(command));
    }

    /// Takes in what the simulation and a running tuning job have produced since the last frame.
    pub fn poll(&mut self) {
        let started = std::time::Instant::now();
        // What was changed in older files that were opened, here or by a job.
        upgrade::noted().into_iter().for_each(|message| self.say(message));
        self.take_events();
        self.take_answers();
        self.work_scopes();
        self.cache().settle();
        self.polled = started.elapsed();
    }

    fn take_events(&mut self) {
        for event in self.session.drain() {
            self.track.take(&event, self.window_s);
            match event {
                Event::Sample(sample, _) => self.history.push(&sample),
                Event::Scene(scene, _) => {
                    self.arrived.push_back((scene.time, scene.clone()));
                    // Bounded, for a model nobody draws (the tests).
                    self.arrived.drain(..self.arrived.len().saturating_sub(100));
                    self.scene = scene;
                }
                Event::Segment(next, time) => {
                    // The segment left has run from its start to its end only if one follows it.
                    if let (Some((i, since)), Some(_)) = (self.segment, next)
                        && let Some(took) = self.measured.get_mut(i)
                    {
                        *took = since.map(|since| time - since);
                    }
                    self.segment = next.map(|i| (i, Some(time)));
                }
                Event::TrailStart(at) => self.trail = at.map(|at| vec![at]),
                // Not after `clear`: the result the trail belonged to is gone.
                Event::Trail(points) => {
                    if let Some(trail) = &mut self.trail {
                        extend_trail(trail, &points);
                    }
                }
                Event::Refused(key, detail) => self.say((key, detail)),
                Event::Limits(violations) => self.say_limits(violations),
                Event::Superseded => drop(self.sent.pop_front()),
                // Bounded, for a model nobody listens to.
                Event::Switched(what) if self.switched.len() < 16 => self.switched.push(what),
                Event::Switched(_) | Event::Taken(_) => {}
                Event::Configured(answer) => {
                    let config = self.sent.pop_front();
                    match answer {
                        Ok(violations) => {
                            // What the segments took was with the config left, and the one under way is half of each.
                            self.forget_times();
                            self.accepted = config.unwrap_or_else(|| self.accepted.clone());
                            self.say_limits(violations);
                        }
                        // The refused value goes, or it would stay in the config and have every later edit
                        // refused with it.
                        Err(message) => {
                            self.config.replace(self.accepted.clone());
                            self.simple.refused = true;
                            self.say(message);
                        }
                    }
                    // With every answer in, the config shown is the one the simulation runs.
                    if self.sent.is_empty() {
                        self.config.replace(self.accepted.clone());
                    }
                }
            }
        }
        if self.session.ended() && !self.ended {
            self.ended = true;
            self.say(("ui-simulation-ended", String::new()));
        }
    }

    /// Takes in the runs recorded and the files written.
    fn take_written(&mut self) {
        let mut said = Vec::new();
        self.export_jobs.retain(|job| answer(job).map(|r| said.extend(r.unwrap_or_else(|m| vec![m]))).is_none());
        let mut recorded = Vec::new();
        self.run_jobs.retain(|job| answer(job).map(|r| recorded.push(r)).is_none());
        for result in recorded {
            match result {
                Ok(run) => self.runs.add(run),
                Err(message) => said.push(message),
            }
        }
        said.into_iter().for_each(|message| self.say(message));
    }

    /// Takes in what the background jobs have answered.
    fn take_answers(&mut self) {
        self.take_written();
        self.take_modes();
        if let Some(result) = self.route_job.as_ref().and_then(answer) {
            self.route_job = None;
            match result {
                Ok(Some(found)) => self.route = Some(found),
                Ok(None) => self.say(("ui-route-none-needed", String::new())),
                Err(message) => self.say(message),
            }
        }
        if let Some(result) = self.report_job.as_ref().and_then(answer) {
            self.report_job = None;
            self.say(result.unwrap_or_else(|message| message));
        }
        if let Some(message) = self.fmu.poll() {
            self.say(message);
        }
        if let Some(result) = self.tuning_job.as_ref().and_then(answer) {
            self.tuning_job = None;
            match result {
                Ok(tuning) => self.tuning = Some(tuning),
                Err(message) => self.say(message),
            }
        }
        for message in self.views.poll() {
            self.say(message);
        }
        if let Some(message) = self.loop_response.poll() {
            self.say(message);
        }
        if let Some(result) = self.insight.band_job.as_ref().and_then(answer) {
            self.insight.band_job = None;
            match result {
                Ok(runs) => self.insight.band_runs = Some(runs),
                Err(message) => self.say(message),
            }
        }
        if let Some(result) = self.insight.diagnosis_job.as_ref().and_then(answer) {
            self.insight.diagnosis_job = None;
            match result {
                Ok(found) => self.insight.diagnosis = Some(found),
                Err(message) => self.say(message),
            }
        }
        // A job stays until it has answered.
        let mut reports = Vec::new();
        self.analysis_jobs.retain(|(kind, config, job)| {
            answer(job).map(|report| reports.push((*kind, config.clone(), report))).is_none()
        });
        for (kind, config, report) in reports {
            let (report, resolved) = match report {
                Ok(report) => report,
                Err(message) => {
                    self.say(message);
                    continue;
                }
            };
            let tripped = |load: &CycleLoad| load.tripped.then_some(("ui-analysis-tripped", String::new()));
            let note = match report {
                Report::Cycle(load, verdicts, bands, samples, curve, worst, run, marks) => {
                    if let Some(run) = run {
                        self.runs.add(run);
                    }
                    let banded = bands.iter().flatten().map(|b| &b.verdict);
                    let unstable = any_not_finite(verdicts.iter().chain(banded));
                    // Once per analysis: here, where the result comes in, not where it is drawn.
                    if unstable {
                        self.say(("verdict-not-finite", String::new()));
                    }
                    let note = tripped(&load);
                    self.cycle_marks = marks;
                    (self.cycle_report, self.bands, self.band_samples, self.worst) =
                        (Some((load, verdicts, curve)), bands, samples, worst);
                    note
                }
                Report::Sensitivity(nominal, rows) => {
                    self.sensitivity = Some((nominal, rows));
                    None
                }
                Report::Optimised(found) => {
                    self.optimised = Some(found);
                    None
                }
                Report::Search(found, supply) => {
                    self.views.curves = found.curves;
                    self.candidates = Some((found.candidates, supply));
                    None
                }
                Report::Path(run, recorded) => {
                    self.runs.add(recorded);
                    // The machine runs the path as well, if it is still the machine the path was planned
                    // for. It refuses by itself where it has moved since, or is busy.
                    let stale = config != self.config;
                    if !stale {
                        self.command(Command::Trajectory(run.points.clone()));
                    }
                    let note = tripped(&run.load).or(stale.then_some(("ui-analysis-stale", String::new())));
                    self.path_run = Some(Arc::new(run));
                    note
                }
                Report::Trace(fit, file) => {
                    self.overlay = overlay_of(&fit);
                    let file = std::path::Path::new(&file).file_name().map(|f| f.to_string_lossy()).unwrap_or_default();
                    for (trace, key) in [(&fit.measured, "ui-run-measured"), (&fit.simulated, "ui-run-replayed")] {
                        let label = format!("{file} · {}", self.tr.tr(key));
                        self.runs.add(Run::from_trace(label, self.entry.id, &self.session.motors, trace));
                    }
                    self.trace_fit = Some(fit);
                    None
                }
                Report::Sweep(sweeps, left_out) => {
                    (self.sweeps, self.sweep_left_out) = (Some(sweeps), left_out);
                    None
                }
                Report::SweepFit(motor, fit) => {
                    self.sweep_fit = Some((motor, fit));
                    None
                }
                Report::Compare(effect, comparison) => {
                    self.comparison = Some((effect, comparison));
                    None
                }
            };
            self.computed_for[kind as usize] = Some(Computed { config, resolved, version: kept::new_version() });
            if let Some(note) = note {
                self.say(note);
            }
        }
    }

    /// Where the machine's setpoint stands, by the newest sample.
    pub fn standing(&self) -> Option<Vec<f64>> {
        let row = self.history.back()?;
        let signal = |axis: &sim_core::AxisInfo| -> Option<usize> {
            self.session.signals.iter().position(|s| s.id == format!("axis.{}.position_setpoint", axis.id))
        };
        self.session.axes.iter().map(|axis| Some(row[signal(axis)?])).collect()
    }

    fn cache(&self) -> std::sync::MutexGuard<'_, Cache> {
        self.cache.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// `work` on the machine and its config as they are now, for the background.
    fn with_config_of<T, W>(&self, work: W) -> impl FnOnce() -> T + use<T, W>
    where
        W: FnOnce(&'static MachineEntry, Config) -> T,
    {
        let (entry, config) = (self.entry, self.config.clone());
        move || work(entry, config)
    }

    /// The newest sample of a signal, by its id.
    fn latest(&self, id: &str) -> Option<f64> {
        Some(self.history.back()?[self.session.signals.iter().position(|s| s.id == id)?])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    pub(super) fn until(model: &mut Model, what: &str, done: impl Fn(&Model) -> bool) {
        let start = Instant::now();
        while !done(model) {
            assert!(start.elapsed() < Duration::from_secs(120), "{what}: {:?}", model.messages);
            model.poll();
            model.take_opened();
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// A simulation thread that is gone (it panicked) left a frozen view and no message. It is reported, once.
    #[test]
    fn a_simulation_thread_that_ends_is_reported_once() {
        let mut model = Model::new(MACHINES[0], "en");
        model.poll();
        let reports = |model: &Model| model.messages.iter().filter(|m| m.0 == "ui-simulation-ended").count();
        assert_eq!(reports(&model), 0);
        // The thread ends while the session lives, which nothing but a panic does to it otherwise.
        model.session.send(Request::Quit);
        let start = Instant::now();
        while !model.session.ended() && start.elapsed() < Duration::from_secs(5) {
            std::thread::sleep(Duration::from_millis(5));
        }
        model.poll();
        assert_eq!(reports(&model), 1, "{:?}", model.messages);
        model.command(Command::MoveTo(Vec::new()));
        model.set_param("no.such_value", Value::Float(1.0));
        model.poll();
        assert_eq!(reports(&model), 1, "{:?}", model.messages);
    }
}
