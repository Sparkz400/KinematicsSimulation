//! What takes seconds and runs beside the window (`Job`): the analyses with what they are asked (`Inputs`) and what
//! they answer (`Report`), the tuning help, and taking what they found into the config.

use super::*;
use crate::design::{StandForm, TakeOver};
use crate::runs::RunKind;
use sim_components::analysis::{
    Cancelled, OptimiseOptions, SWEEP_POINTS, StepResponse, analyse_cycle_recorded, analyse_trajectory, bandwidth,
    bounds, closed_loop_response, compare_effect, frequency_sweep, in_per_cent, left_out, log_spaced, modes_along,
    on_window, optimise_cycle_with, sensitivity, step_response, verdict_bands, verdict_bands_sampled,
    verdict_worst_and_bands, verdicts, with_progress,
};
use sim_components::identify::{
    AxisFit, BELT_STIFFNESS_KEY, JointFit, MoveStiffness, fit_joints, fit_move_stiffness, fit_rigid, fit_sweep,
    parse_sweep,
};
use sim_components::import::{Mapping, decode, import};
use sim_components::motor_fit::Identified;
use sim_components::numerics::Study;
use sim_components::stand::{Table as StandTable, with_profile};
use sim_components::trace::{Trace, TraceError, differences, per_axis_fit, replay};
use sim_components::{CommandError, Sim, path, set_config_text};
use sim_core::{Mode, MotorInfo};
use std::sync::atomic::Ordering::Relaxed;
use std::sync::mpsc::{Receiver, RecvTimeoutError, TryRecvError, channel};

/// The answer of one axis's position loop to a step and to sines, for choosing gains.
pub struct Tuning {
    pub axis: usize,
    pub step: StepResponse,
    pub response: Vec<SweepPoint>,
    pub bandwidth: Option<f64>,
    /// The modes the machine reports at `MODE_POINTS` places over the axis's stroke, the other axes at the start pose
    /// (`analysis::modes_along`): empty lists where it reports none.
    pub modes: Vec<(f64, Vec<Mode>)>,
}

/// How many places over the stroke the tuning help asks the machine for its modes.
pub const MODE_POINTS: usize = 41;

/// A background job the window shows progress for and can cancel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum JobRef {
    Analysis(Analysis),
    View(crate::search_views::ViewJob),
    Tuning,
    Report,
    Fmu,
    Bands,
    /// "Make it work" of the simple mode.
    Fix,
    Diagnosis,
    /// The machine being opened.
    Opening,
}

/// What the analysis panel can compute. Each takes seconds, so each runs in a thread of its own.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Analysis {
    /// The cycle's loads, judged against what the parts allow.
    Cycle,
    /// The cycle again with each bounded parameter at its low and its high bound.
    Sensitivity,
    /// A shorter cycle that still passes every check.
    Optimise,
    /// The catalogue motors the inputs ask for, each tried on the cycle.
    Search,
    /// A path from a file: planned, run and judged.
    Path,
    /// A drive trace from a file: replayed, and the config fitted to it.
    Trace,
    /// The open-loop frequency response of the mechanics, from each motor's torque to its speed.
    Sweep,
    /// The belt stiffness fitted to a measured frequency response from a file.
    SweepFit,
    /// The cycle with one effect on and off, overlaid.
    Compare,
}

/// What the analysis panel is asked with, as typed.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Inputs {
    /// The cycle analysis also runs the cycle with every bounded value at its bounds, for the error bands.
    pub bands: bool,
    /// For the error bands: how often the cycle is run with all bounded values between their bounds at once.
    /// 0: each value alone at its low and at its high bound.
    pub samples: usize,
    /// With the error bands: also search per check for the worst corner of the bounds (`verdict_worst`).
    pub worst: bool,
    /// The cycle analysis also checks how far the numerics may have its figures wrong (`numerics::study`).
    pub numerics: bool,
    /// Motor search: a supply of `supplies`, how the article numbers start, a gearbox series or nothing, and whether
    /// every axis of the catalogue of the machine's kind is tried too (`search_axes`).
    pub supply: String,
    pub series: String,
    pub gearboxes: String,
    pub axes: bool,
    /// The search's other options, the ratio sweep and the kinematics comparison (`search_views`).
    pub search: crate::search_views::SearchInputs,
    /// The task of the design search (`design::TaskForm`).
    pub task: crate::design::TaskForm,
    /// The path tab's maps of peak torque and following error (`search_views::move_map`).
    pub map: crate::search_views::MapInputs,
    /// Path: the file, whether it holds poses at times and not lines and arcs, and whether lines and arcs
    /// are timed as fast as the motors allow and not within the axis limits.
    pub path_file: String,
    pub path_timed: bool,
    pub time_optimal: bool,
    /// Where the path's workpiece lies, m and degrees, in place of the config's (`program::Reading`); `None`: the config's.
    pub path_frame: Option<[f64; 6]>,
    /// How a drawing is run, in place of the config's: the speed (m/s) and the lift between contours (m).
    pub path_drawing: Option<[f64; 2]>,
    pub trace_file: String,
    /// A mapping file for a vendor's trace export (`sim-cli --map`); "" for a trace in the simulator's columns.
    pub trace_map: String,
    /// Also the belts' stiffness from the trace's moves (`sim-cli fit --stiffness`): some twenty replays more.
    pub trace_stiffness: bool,
    /// The config file to open or save.
    pub config_file: String,
    /// Part names as typed, in the order of `PARTS`: motor article, supply, gearbox, drive, belt, axis and the beam's
    /// profile; "" for none.
    pub parts: [String; PARTS.len()],
    pub stand: StandForm,
    /// What a cycle's error is learnt from, and how (`sim_components::learn`).
    pub learn: sim_components::learn::Settings,
    /// The commissioning tab's files and counts.
    pub practice: crate::practice::PracticeForm,
    /// The STEP file the CAD tab reads.
    pub cad_file: String,
    pub line: crate::line::LineForm,
    pub project: crate::project::ProjectForm,
    /// The "New machine" dialog while it is open (`new_machine::NewMachine`).
    pub new_machine: Option<NewMachine>,
    /// The drive family the parameters are listed for; `None`: the config's drive's.
    #[serde(skip)]
    pub family: Option<Family>,
    /// The "Export FMU" dialog while it is open.
    #[serde(skip)]
    pub fmu: Option<FmuForm>,
    /// Frequency response: lowest and highest frequency in Hz, number of frequencies and torque amplitude in
    /// N m, as `sim-cli sweep` takes them. The amplitude is also the one a measured sweep was taken with.
    pub sweep_from: f64,
    pub sweep_to: f64,
    pub sweep_count: usize,
    pub sweep_amplitude: f64,
    /// A measured frequency response (`frequency_hz`, `gain_rad_s_per_nm`) and the motor it was taken on.
    pub sweep_file: String,
    pub sweep_motor: usize,
    /// The effect comparison: the effect switched (its name in `[effects]`), and the quantity of the scope overlaid.
    pub compare_effect: String,
    pub compare_quantity: String,
    /// The unit of the quantity compared, where a machine has it in two (linear and rotary motors): empty for the first.
    pub compare_unit: String,
    /// The height of the workspace map's slice, in the unit of the third axis; `None`: the middle of its range.
    pub workspace_z: Option<f64>,
    /// What the workspace map is coloured by, and what the path in the 3D view is (`None`: planned and travelled
    /// path as two plain lines).
    pub workspace_by: crate::insight::WorkspaceColour,
    pub path_colour: Option<crate::insight::PathQuantity>,
    /// The sample of the coloured path whose values are read out (a click on the path, or its worst point).
    pub path_probe: Option<usize>,
    /// The parameter panel's "path = value" field, applied by `set_value`.
    pub assignment: String,
    /// The parameter panel's filter: the parameters whose label or dotted path hold it (`param_matches`) are listed.
    pub param_filter: String,
    /// For a run of another config (`record_run`): assignments as `--set` takes them, separated by `;`, and a config
    /// or machine file to start from ("" for the config shown).
    pub run_set: String,
    pub run_file: String,
}

/// As a first start has them; the sweep's torque comes from the machine (`default_sweep_amplitude`).
impl Default for Inputs {
    fn default() -> Self {
        Inputs {
            bands: false,
            samples: 0,
            worst: false,
            numerics: false,
            supply: supplies()[1].into(),
            series: String::new(),
            gearboxes: String::new(),
            axes: false,
            search: Default::default(),
            map: Default::default(),
            task: Default::default(),
            path_file: String::new(),
            path_frame: None,
            path_drawing: None,
            path_timed: false,
            time_optimal: false,
            trace_file: String::new(),
            trace_map: String::new(),
            trace_stiffness: false,
            config_file: String::new(),
            parts: Default::default(),
            stand: StandForm::default(),
            learn: Default::default(),
            practice: Default::default(),
            cad_file: String::new(),
            line: Default::default(),
            project: Default::default(),
            new_machine: None,
            family: None,
            fmu: None,
            sweep_from: 5.0,
            sweep_to: 500.0,
            sweep_count: SWEEP_POINTS,
            sweep_amplitude: 0.0,
            sweep_file: String::new(),
            sweep_motor: 0,
            compare_effect: String::new(),
            compare_quantity: "quantity-torque".into(),
            compare_unit: String::new(),
            workspace_z: None,
            workspace_by: Default::default(),
            path_colour: None,
            path_probe: None,
            assignment: String::new(),
            param_filter: String::new(),
            run_set: String::new(),
            run_file: String::new(),
        }
    }
}

pub use sim_components::catalog::supplies;

/// A path as it was planned, run on a simulation of its own and judged.
pub struct PathRun {
    pub points: Vec<(f64, Vec<f64>)>,
    /// What runs them on any simulation of this machine: with the times of the feed moves, where the process force acts.
    pub command: Command,
    /// The planned poses as places in the 3D scene (`Machine::scene_point`), for drawing the path there.
    /// Empty for a machine without that mapping.
    pub scene_line: Vec<[f64; 3]>,
    pub load: CycleLoad,
    pub verdicts: Vec<Verdict>,
    /// How far the planned path is off the given one, at most: transition curves and arcs off their stated end. That of
    /// the worst run for a program.
    pub deviation: f64,
    /// The deviation of each run of a program from its pieces (one value for a path of one run).
    pub deviations: Vec<f64>,
    /// What is worth knowing about the program (`program::notes`).
    pub notes: Vec<String>,
    /// The motors' torque-speed curves, for its operating points (`torque_speed_curves`).
    pub curves: Curves,
    /// The path as it was run, every signal once per millisecond, with the analysis's distance to the path
    /// (`Run::off_path`): what the 3D view colours the path by (`Model::path_colours`).
    pub run: Run,
}

/// Per motor its torque-speed chart (`charts::TorqueSpeed`), from its own drive (`Run::torque_speed`).
pub type Curves = Vec<sim_components::charts::TorqueSpeed>;

/// A trace replayed and fitted: per motor the RMS and peak difference between the trace and its replay, of
/// torque and of following error, and per axis the fit (none for an axis the trace does not move both ways), or
/// on a machine that is fitted in its motors' coordinates (`per_axis_fit` false) that fit in `joints` and no `fits`.
/// With the trace and its replay, for the overlay, and per motor what the trace says by itself
/// (`sim-cli identify`: inertia, friction, the loops' lags). Where it was asked for, the belts' stiffness from the
/// trace's moves, or why the trace gives none.
pub struct TraceFit {
    pub differences: Vec<[f64; 4]>,
    pub fits: Vec<Option<AxisFit>>,
    pub joints: Option<Option<JointFit>>,
    pub stiffness: Option<Result<MoveStiffness, TraceError>>,
    pub identified: Vec<Identified>,
    pub measured: Trace,
    pub simulated: Trace,
}

#[allow(clippy::large_enum_variant)] // one per finished job, sent once over a channel, never stored in bulk
pub(super) enum Report {
    /// With the error bands, where they were asked for, and the number of samples they are of (0: each
    /// bounded value alone at its bounds).
    /// And the worst corners, where they were searched, with the paths of the bounds they name; and the cycle as a
    /// run for the run store; and what the verdicts rest on.
    Cycle(
        CycleLoad,
        Vec<Verdict>,
        Option<Vec<Band>>,
        usize,
        Curves,
        Option<(Vec<Worst>, Vec<String>)>,
        Option<Run>,
        Option<CycleMarks>,
    ),
    Sensitivity(CycleLoad, Vec<Sensitivity>),
    Optimised(Optimised),
    /// With the supply that was searched.
    Search(crate::search_views::Found, String),
    /// With the path as a run for the run store.
    Path(PathRun, Run),
    /// The fit and the trace file it was made from, as typed when it started.
    Trace(TraceFit, String),
    /// Per motor its response and the frequencies left out of it (`analysis::left_out`).
    Sweep(Vec<Vec<SweepPoint>>, Vec<Option<String>>),
    /// With the motor the sweep was taken on.
    SweepFit(usize, SweepFit),
    /// With the effect that was switched.
    Compare(String, Comparison),
}

/// A background computation: its thread runs as a job (`with_progress`), so the analyses count its runs in `progress`
/// and stop at its `cancel`. Dropping a `Job` cancels it: its result has nowhere to go any more (the machine switched,
/// a file opened, the window closed).
pub struct Job<T> {
    answer: Mutex<Receiver<Result<T, Message>>>,
    pub progress: Arc<Progress>,
}

/// What a cancelled job says: not an error, the earlier results stay as they were.
pub(super) fn cancelled_message() -> Message {
    ("ui-job-cancelled", String::new())
}

impl<T: Send + 'static> Job<T> {
    /// Runs `work` in a thread of its own, given the job's progress for work that counts by itself.
    pub fn spawn(work: impl FnOnce(&Progress) -> Result<T, Message> + Send + 'static) -> Self {
        let (send, receive) = channel();
        let progress = Arc::new(Progress::default());
        let watch = progress.clone();
        std::thread::spawn(move || {
            crate::threads::give_way();
            let _ =
                send.send(with_progress(&watch, || work(&watch)).unwrap_or_else(|Cancelled| Err(cancelled_message())));
        });
        Job { answer: Mutex::new(receive), progress }
    }

    /// `spawn` for work the user's click waits for: a caller no window waits for (a test, the start) has its answer
    /// as soon as the job is there.
    pub fn soon(work: impl FnOnce(&Progress) -> Result<T, Message> + Send + 'static) -> Self {
        if on_window() {
            return Self::spawn(work);
        }
        let (send, receive) = channel();
        let progress = Arc::new(Progress::default());
        let _ = send.send(work(&progress));
        Job { answer: Mutex::new(receive), progress }
    }
}

impl<T> Job<T> {
    /// Stops the job: its runs not yet started are not started, and what it answers is not taken in.
    pub(crate) fn cancel(&self) {
        self.progress.cancel.store(true, Relaxed);
    }

    /// The answer, waited for no longer than `patience`.
    pub fn wait(&self, patience: std::time::Duration) -> Option<Result<T, Message>> {
        let found = self.answer.lock().map(|job| job.recv_timeout(patience));
        match found {
            Ok(Err(RecvTimeoutError::Timeout)) => None,
            Ok(Ok(answer)) => Some(answer),
            _ => Some(Err(("ui-job-ended", String::new()))),
        }
    }

    /// A job over a channel somebody else answers on (a test's).
    #[cfg(test)]
    pub(super) fn of(receiver: Receiver<Result<T, Message>>) -> Self {
        Job { answer: Mutex::new(receiver), progress: Arc::default() }
    }
}

impl<T> Drop for Job<T> {
    fn drop(&mut self) {
        self.cancel();
    }
}

/// What a background job has answered, if it has. A job whose thread is gone without an answer (it
/// panicked) answers with a message, so that it does not leave a spinner turning for ever. A cancelled job answers
/// at once; its thread ends with the runs under way, and what it finds is dropped.
pub fn answer<T>(job: &Job<T>) -> Option<Result<T, Message>> {
    if job.progress.cancel.load(Relaxed) {
        return Some(Err(cancelled_message()));
    }
    match job.answer.lock().map(|job| job.try_recv()) {
        Ok(Err(TryRecvError::Empty)) => None,
        Ok(Ok(answer)) => Some(answer),
        _ => Some(Err(("ui-job-ended", String::new()))),
    }
}

/// The report of a sweep of every motor from each motor's response. A motor at which every frequency was left out (the
/// machine drifted, or never settled) has an empty response with all of them named left out; the sweep is refused only
/// where every motor's was, each motor named with its frequencies.
fn sweep_report(
    responses: Vec<Result<Vec<SweepPoint>, ConfigError>>,
    frequencies: &[f64],
    motors: &[MotorInfo],
    tr: &Translations,
) -> Result<Report, Message> {
    let every_left_out = |r| match r {
        Err(ConfigError::Part("error-sweep-left", _)) => Ok(Vec::new()),
        r => r,
    };
    let sweeps: Vec<_> = responses
        .into_iter()
        .map(every_left_out)
        .collect::<Result<_, _>>()
        .map_err(|e: ConfigError| (e.key(), e.detail().to_string()))?;
    let left_out: Vec<_> = sweeps.iter().map(|points| left_out(frequencies, points)).collect();
    if !frequencies.is_empty() && sweeps.iter().all(Vec::is_empty) {
        let named =
            motors.iter().zip(&left_out).map(|(m, hz)| format!("{}: {}", tr.tr(m.key), hz.as_deref().unwrap_or("")));
        return Err(("error-sweep-left", named.collect::<Vec<_>>().join("; ")));
    }
    Ok(Report::Sweep(sweeps, left_out))
}

/// A run of `kind` from the rows `sim` gave, judged by `verdicts`, labelled with the machine, the kind and `label`.
fn judged_run(
    kind: RunKind,
    label: &str,
    sim: &mut Sim,
    entry: &'static MachineEntry,
    rows: &[Vec<f64>],
    verdicts: &[Verdict],
    tr: &Translations,
) -> Run {
    let label = format!("{} · {} · {label}", tr.tr(entry.key), tr.tr(kind.key()));
    let run =
        Run::from_rows(label, kind, entry.id, sim.signal_infos(), sim.machine.motors(), rows.iter().map(Vec::as_slice));
    Run { verdicts: Some(verdicts.to_vec()), ..run.rated(sim) }
}

/// The configured cycle of `config`: its load, its checks and the two as a judged run (its samples as the analysis
/// measures it, with the path error the analysis found). `refused` words a config the cycle refuses; `rough` is given
/// the load of the first pass on the way (`analyse_cycle_recorded`).
fn judged_cycle(
    entry: &'static MachineEntry,
    config: &Config,
    tr: &Translations,
    refused: &dyn Fn(ConfigError) -> Message,
    rough: &mut dyn FnMut(CycleLoad),
) -> Result<(CycleLoad, Vec<Verdict>, Option<Run>), Message> {
    let mut sim = Sim::new(entry, config).map_err(refused)?;
    let (load, rows) = analyse_cycle_recorded(&mut sim, true, rough).map_err(|e| (e.key, String::new()))?;
    let verdicts = verdicts(config, &load).map_err(refused)?;
    if load.tripped {
        return Ok((load, verdicts, None));
    }
    let run = judged_run(RunKind::Cycle, &config_label(entry, config, tr), &mut sim, entry, &rows, &verdicts, tr);
    let run = Run { off_path: load.path_error_series.clone(), ..run };
    Ok((load, verdicts, Some(run)))
}

/// The configured cycle of `config` as a judged run, the two runs side by side.
pub(super) fn cycle_run(entry: &'static MachineEntry, config: &Config, tr: &Translations) -> Result<Run, Message> {
    let (_, _, run) = judged_cycle(entry, config, tr, &|e| (e.key(), e.detail().to_string()), &mut |_| {})?;
    run.ok_or_else(|| ("error-drive-tripped", String::new()))
}

/// A simulation of `config` whose planned setpoint stands at `pose` (a running machine's setpoint), and the config it
/// starts from. The planning model puts the tool at `start.pose` and its setpoint one rest sag off it (0.26 mm on the
/// planar delta): the tool is moved by what is left until the setpoint is `pose`. A `pose` the machine cannot start
/// at is refused; a push that would put the tool past a stroke's end puts it at that end (the setpoint then stands up
/// to a sag off `pose` along that axis, where no tool on the stroke can put it). A push off the machine's envelope
/// (not a stroke's end) keeps the last start: the tool moves less than a sag between two of them.
pub fn start_at_setpoint(
    entry: &'static MachineEntry,
    config: &Config,
    pose: &[f64],
) -> Result<(Sim, Config), ConfigError> {
    let mut from_here = config.clone();
    from_here.set_text(&format!("start.pose = {pose:?}"))?;
    let mut sim = Sim::new(entry, &from_here)?;
    let mut tool = pose.to_vec();
    for _ in 0..8 {
        let off: Vec<f64> = pose.iter().zip(sim.control.planned_pos()).map(|(want, is)| want - is).collect();
        if off.iter().all(|d| d.abs() < 1e-10) {
            break;
        }
        tool.iter_mut().zip(&off).for_each(|(t, d)| *t += d);
        tool.iter_mut().zip(sim.machine.axes()).for_each(|(t, a)| *t = t.clamp(a.min, a.max));
        let mut closer = from_here.clone();
        closer.set_text(&format!("start.pose = {tool:?}"))?;
        let Ok(started) = Sim::new(entry, &closer) else { break };
        // At a stroke's end the push cannot close the gap: the plan is as close as it gets.
        let settled = started.control.planned_pos() == sim.control.planned_pos();
        (sim, from_here) = (started, closer);
        if settled {
            break;
        }
    }
    Ok((sim, from_here))
}

/// Runs the path `command` on a simulation of `config` and keeps every signal once per millisecond until the trajectory is
/// through at `end`, the time from its start: the path as a run.
fn record_path(sim: &mut Sim, command: Command, end: f64) -> Result<Vec<Vec<f64>>, CommandError> {
    sim.command(command)?;
    let (start, every) = (sim.time(), ((1e-3 / sim.dt).round() as u64).max(1));
    let (mut rows, mut sample) = (Vec::new(), Vec::new());
    // Until the plan is through and a tenth of a second on, for the tool to settle; at most a minute past its end.
    while (sim.control.busy() || sim.time() - start < end + 0.1) && sim.time() - start < end + 60.0 {
        sim.step();
        if sim.step.is_multiple_of(every) {
            sim.sample(&mut sample);
            rows.push(sample.clone());
        }
    }
    Ok(rows)
}

/// What the cycle's verdicts rest on (`sim_components::marks`), worked out once when the result comes in: per verdict
/// of `Model::cycle_report`, in its order, where its limit comes from and its notes; the checks the config asks for
/// that were not judged; and the counts the top bar's summary gives.
pub struct CycleMarks {
    pub sources: Vec<sim_components::marks::Source>,
    pub notes: Vec<Vec<sim_components::marks::Note>>,
    /// The formulas of the value and the limit (`sim_components::explain`), and the unit of both.
    pub explained: Vec<Option<(sim_components::explain::Explained, String)>>,
    pub not_judged: Vec<sim_components::marks::NotJudged>,
    pub counts: sim_components::marks::Counts,
    /// How far the numerics may have the figures and checks wrong; `None`: not checked.
    pub numerics: Option<Study>,
    /// The effects of the real machine the config has off, in words (`full_physics::left_out_lines`).
    pub left_out: Vec<String>,
}

impl CycleMarks {
    /// `None` where the config cannot be resolved or built: the verdicts are then shown without marks.
    fn new(
        entry: &MachineEntry,
        (config, config_text, resolved): (&Config, &str, &Config),
        load: &CycleLoad,
        verdicts: &[Verdict],
        bands: Option<&[Band]>,
        numerics: Option<Study>,
        tr: &Translations,
    ) -> Option<Self> {
        use sim_components::explain::explain;
        use sim_components::marks::{Counts, Origins, not_judged, notes, unit};
        let machine = (entry.build)(resolved).ok()?;
        let origins = Origins::new(entry, config_text, config, resolved).ok()?;
        let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
        let not_judged = not_judged(entry, resolved, verdicts.iter().map(|v| (v.check, v.motor))).ok()?;
        let mut all: Vec<Band> = match bands {
            Some(b) => b.to_vec(),
            None => verdicts.iter().cloned().map(Band::of).collect(),
        };
        if let Some(study) = &numerics {
            study.mark(&mut all);
        }
        let band = |v: &Verdict| {
            let of = all.iter().find(|b| b.verdict.check == v.check && b.verdict.motor == v.motor);
            of.cloned().unwrap_or_else(|| Band::of(v.clone()))
        };
        use sim_components::full_physics::{left_out, left_out_lines};
        Some(CycleMarks {
            left_out: left_out_lines(&left_out(entry, resolved).ok()?, tr),
            sources: verdicts.iter().map(|v| origins.verdict(v, &ids)).collect(),
            notes: verdicts.iter().map(|v| notes(&band(v), bands.is_some(), tr)).collect(),
            explained: verdicts.iter().map(|v| Some((explain(resolved, load, v).ok()?, unit(&*machine, v)))).collect(),
            counts: Counts::of(&all, bands.is_some(), sim_components::marks::open(&not_judged)),
            not_judged,
            numerics,
        })
    }
}

impl Model {
    // ---------------------------------------------------------------------------------------
    // Tuning

    pub fn tuning_running(&self) -> bool {
        self.tuning_job.is_some()
    }

    /// Measures step and frequency response of one axis with the config as it is now, in the
    /// background on a simulation of its own. The running machine is not disturbed.
    pub fn run_tuning(&mut self, axis: usize) {
        let (entry, config) = (self.entry, self.config.clone());
        self.tuning_axis = axis;
        self.tuning_job = Some(Job::spawn(move |_| {
            let measure = || -> Result<Tuning, sim_core::ConfigError> {
                let step = step_response(entry, &config, axis, 0.001, 0.5)?;
                let response = closed_loop_response(entry, &config, axis, &log_spaced(1.0, 200.0, 40), 0.0005)?;
                let sim = Sim::new(entry, &config)?;
                // At the configured start pose, where the tool stands: the plan at rest is the motors' pose by the
                // rigid kinematics, off it by the belt's stretch (46 um in Z on the shipped gantry's belts).
                let mut modes = modes_along(sim.machine.as_ref(), &config.f64s("start.pose")?, axis, MODE_POINTS);
                let resolved = sim_components::catalog::resolve(entry, &config)?;
                let attached = sim_components::attachment_modes(&resolved, sim.machine.as_ref())?;
                sim_components::join_modes(&attached, modes.iter_mut().map(|m| &mut m.1));
                Ok(Tuning { axis, step, bandwidth: bandwidth(&response), response, modes })
            };
            measure().map_err(|e| (e.key(), e.detail().to_string()))
        }));
    }

    // ---------------------------------------------------------------------------------------
    // Analysis

    pub fn analysis_running(&self) -> bool {
        !self.analysis_jobs.is_empty() || self.views.any_running() || self.insight.band_job.is_some()
    }

    pub fn running(&self, kind: Analysis) -> bool {
        self.analysis_jobs.iter().any(|job| job.0 == kind)
    }

    /// Any background job is still under way: its answer comes with `poll`, which the window must go on calling, so
    /// it does not idle meanwhile (`update_mode` in main.rs).
    pub fn working(&self) -> bool {
        self.exporting()
            || self.recording_runs()
            || self.report_running()
            || self.fmu.running()
            || self.tuning_running()
            || self.analysis_running()
            || self.loop_response.running()
            || self.fix_progress().is_some()
            || self.insight.diagnosis_job.is_some()
            || self.views.cad_build.is_some()
            || self.catching_up().is_some()
            || self.inputs.new_machine.as_ref().is_some_and(|form| form.values.is_empty())
    }

    /// Since when the background has been working out what a view shows of the config as it is now (the last it had is
    /// shown meanwhile), or getting a machine ready to be shown.
    pub fn catching_up(&self) -> Option<std::time::Instant> {
        let modes = self.insight.modes_job.as_ref().map(|(_, since)| *since);
        let opening = self.opening.as_ref().map(|o| o.since);
        [opening, self.cache().settle(), self.simple.since(), modes].into_iter().flatten().min()
    }

    /// The progress (runs done and planned so far, the plan grows as the job goes) and the cancel switch of a
    /// background job under way; `None` where there is none.
    pub fn job_progress(&self, job: JobRef) -> Option<Arc<Progress>> {
        match job {
            JobRef::Analysis(kind) => self.analysis_jobs.iter().find(|j| j.0 == kind).map(|j| j.2.progress.clone()),
            JobRef::View(kind) => self.views.progress(kind),
            JobRef::Tuning => self.tuning_job.as_ref().map(|j| j.progress.clone()),
            JobRef::Report => self.report_job.as_ref().map(|j| j.progress.clone()),
            JobRef::Fmu => self.fmu.progress(),
            JobRef::Bands => self.insight.band_job.as_ref().map(|j| j.progress.clone()),
            JobRef::Fix => self.fix_progress(),
            JobRef::Opening => self.opening.as_ref().map(|o| o.progress.clone()),
            JobRef::Diagnosis => self.insight.diagnosis_job.as_ref().map(|j| j.progress.clone()),
        }
    }

    /// Runs done and planned of a job under way. Planned 0: it has not counted anything yet.
    pub fn job_counts(&self, job: JobRef) -> Option<(usize, usize)> {
        self.job_progress(job).map(|p| (p.done.load(Relaxed), p.total.load(Relaxed)))
    }

    /// Stops a background job: it stops starting runs and `poll` takes it as ended, with a message that it was
    /// cancelled; what was computed before stays as it was. A run already started is not interrupted.
    pub fn cancel_job(&self, job: JobRef) {
        if let Some(progress) = self.job_progress(job) {
            progress.cancel.store(true, Relaxed);
        }
    }

    pub fn has_result(&self, kind: Analysis) -> bool {
        self.computed_for[kind as usize].is_some()
    }

    /// The result of this kind was computed for a config that has been changed since. A motor search does
    /// not depend on the parts the config names, so naming one of its motors does not outdate it.
    pub fn outdated(&self, kind: Analysis) -> bool {
        let Some(of) = &self.computed_for[kind as usize] else { return false };
        let (shown, mut cache) = (self.config.version(), self.cache());
        if let Some((config, result, outdated)) = cache.outdated[kind as usize]
            && (config, result) == (shown, of.version)
        {
            return outdated;
        }
        let outdated = match kind {
            Analysis::Search => without_parts(&of.config) != without_parts(&self.config),
            _ => of.config != self.config,
        };
        cache.outdated[kind as usize] = Some((shown, of.version, outdated));
        outdated
    }

    /// Starts one computation of the analysis panel with the config as it is now, in the background on
    /// simulations of its own, like the tuning measurement. The running machine is not disturbed.
    ///
    /// The search, the path and the trace take what `inputs` holds at this moment. A path is planned from
    /// where the machine stands, and when its analysis is back the machine runs it too (see `poll`).
    pub fn run_analysis(&mut self, kind: Analysis) {
        let (entry, config, inputs) = (self.entry, self.config.clone(), self.inputs.clone());
        if kind == Analysis::Search && crate::search_views::supplies(&inputs.search.vendor, &inputs.supply).is_empty() {
            return self.say(("ui-search-bad-supply", inputs.supply));
        }
        let (standing, motors, tr) = (self.standing(), self.session.motors.clone(), self.tr.clone());
        let linear = self.session.motor_linear.first().copied().unwrap_or(false);
        let (started, asked, config_text) = (self.config.clone(), self.config.clone(), self.config_text.clone());
        let rough = simple::Rough::default();
        if kind == Analysis::Cycle {
            self.simple.rough = rough.clone();
        }
        let job = Job::spawn(move |_| {
            // The failing checks of `error-cycle-fails-already` come as ids: said by their labels.
            let refused = |e: ConfigError| match e.key() {
                key @ "error-cycle-fails-already" => {
                    (key, sim_components::report::check_labels(e.detail(), linear, &tr))
                }
                key => (key, e.detail().to_string()),
            };
            let command = |e: CommandError| (e.key, String::new());
            // As the command line reads them (`import::decode`): a file saved by Excel starts with a byte order mark,
            // or is UTF-16, which read as text gave "error-trace-column: time".
            let read = |file: &str| {
                sim_core::files::read(file)
                    .map(|bytes| decode(&bytes))
                    .map_err(|e| ("ui-file-unreadable", format!("{file}: {e}")))
            };
            let label = config_label(entry, &config, &tr);
            let run = || -> Result<Report, Message> {
                Ok(match kind {
                    Analysis::Cycle => {
                        let judge = || {
                            let tell = &mut |load| {
                                if let (Ok(judged), Ok(mut slot)) = (verdicts(&config, &load), rough.lock()) {
                                    *slot = Some((load, judged));
                                }
                            };
                            judged_cycle(entry, &config, &tr, &refused, tell)
                        };
                        // The bands' runs are counted; one cycle alone, a minute on some machines, by its time: two
                        // passes to settle, the measured one and with a warm start mostly one more.
                        let planned =
                            crate::simple::planned(entry, &config).filter(|_| !inputs.bands && !inputs.numerics);
                        let passes = if config.bool("effects.thermal_warm_start").unwrap_or(false) { 4.0 } else { 3.0 };
                        let (load, verdicts, run) = match planned {
                            Some(time) => in_per_cent(passes * time, judge)?,
                            None => judge()?,
                        };
                        // Two more cycles per bounded value, or one per sample (always with the same seed, so
                        // that asking again gives the same bands).
                        let banded = |bounds: Vec<(String, f64, f64)>| match inputs.samples {
                            0 => verdict_bands(entry, &config, &bounds),
                            samples => verdict_bands_sampled(entry, &config, &bounds, samples, 1),
                        };
                        // The search for the worst corners, beside the bands. Its first runs are those of the bands at
                        // their bounds, which it gives back, so that they are not run twice.
                        let (bands, worst) = if inputs.bands && inputs.worst {
                            let bounded = bounds(&config).map_err(refused)?;
                            let (worst, at_bounds, _) =
                                verdict_worst_and_bands(entry, &config, &bounded).map_err(refused)?;
                            let bands = if inputs.samples == 0 {
                                at_bounds
                            } else {
                                banded(bounded.clone()).map_err(refused)?
                            };
                            (Some(bands), Some((worst, bounded.into_iter().map(|bound| bound.0).collect())))
                        } else {
                            (
                                if inputs.bands {
                                    Some(banded(bounds(&config).map_err(refused)?).map_err(refused)?)
                                } else {
                                    None
                                },
                                None,
                            )
                        };
                        let numerics = inputs.numerics.then(|| sim_components::numerics::study(entry, &config));
                        let numerics = numerics.transpose().map_err(refused)?;
                        let marks = sim_components::catalog::resolve(entry, &config).ok().and_then(|resolved| {
                            let of = (&config, config_text.as_str(), &resolved);
                            CycleMarks::new(entry, of, &load, &verdicts, bands.as_deref(), numerics, &tr)
                        });
                        let curve = run.as_ref().map(Run::torque_speed).unwrap_or_default();
                        Report::Cycle(load, verdicts, bands, inputs.samples, curve, worst, run, marks)
                    }
                    Analysis::Sensitivity => {
                        // The values the config calls uncertain: those it gives bounds. Two cycles each.
                        let paths: Vec<String> =
                            bounds(&config).map_err(refused)?.into_iter().map(|bound| bound.0).collect();
                        let (nominal, mut rows) = sensitivity(entry, &config, &paths, 0.2).map_err(refused)?;
                        rows.sort_by(|a, b| b.strength(&nominal).total_cmp(&a.strength(&nominal)));
                        Report::Sensitivity(nominal, rows)
                    }
                    // With the error bands ticked the result has to pass in them too; the front comes with six cycles more.
                    Analysis::Optimise => Report::Optimised(
                        optimise_cycle_with(
                            entry,
                            &config,
                            &OptimiseOptions {
                                max_runs: 40,
                                robust: inputs.bands,
                                pareto: true,
                                worst: inputs.bands && inputs.worst,
                            },
                        )
                        .map_err(refused)?,
                    ),
                    Analysis::Search => {
                        Report::Search(crate::search_views::run_search(entry, &config, &inputs)?, inputs.supply.clone())
                    }
                    Analysis::Path => {
                        let unreadable = |line: String| ("ui-file-line", format!("{}: {line}", inputs.path_file));
                        let text = read(&inputs.path_file)?;
                        let mut config = config;
                        let mut keys = Vec::new();
                        if let Some(f) = inputs.path_frame {
                            keys.push(format!("program.frame_origin_m = {:?}", &f[..3]));
                            keys.push(format!(
                                "program.frame_turn_rad = {:?}",
                                [f[3], f[4], f[5]].map(f64::to_radians)
                            ));
                        }
                        if let Some([speed, lift]) = inputs.path_drawing {
                            keys.push(format!("program.dxf_speed_m_s = {speed:?}"));
                            keys.push(format!("program.dxf_lift_m = {lift:?}"));
                        }
                        for key in &keys {
                            sim_components::set_config_text(entry, &mut config, key).map_err(refused)?;
                        }
                        let mut said = Vec::new();
                        let (mut sim, from_here) = match &standing {
                            Some(pose) => start_at_setpoint(entry, &config, pose).map_err(refused)?,
                            None => (Sim::new(entry, &config).map_err(refused)?, config.clone()),
                        };
                        let (points, deviations) = if inputs.path_timed {
                            (path::parse_trajectory(&text).map_err(unreadable)?, vec![0.0])
                        } else {
                            // A path file, or a G-code or robot program (`program::read`, by the file's extension),
                            // as the config's `[program]` says.
                            let reading = sim_components::program::Reading::of(&config).map_err(refused)?;
                            let runs = sim_components::program::read_with(
                                &inputs.path_file,
                                &text,
                                sim.machine.axes(),
                                sim.control.planned_pos(),
                                &reading,
                            )
                            .map_err(|e| ("ui-file-line", format!("{}:{}: {}", inputs.path_file, e.line, e.detail)))?;
                            said = sim_components::program::notes(&inputs.path_file, &text, &reading);
                            match sim_components::program::as_path(&runs) {
                                Some(pieces) => (
                                    sim.plan_path(pieces, inputs.time_optimal).map_err(command)?,
                                    vec![sim.path_deviation(pieces, inputs.time_optimal).map_err(command)?],
                                ),
                                // A program: the deviation of each run from its pieces, each from where the one
                                // before ends.
                                None => (
                                    sim.plan_program(&runs, inputs.time_optimal).map_err(command)?,
                                    sim.program_deviations(&runs, inputs.time_optimal).map_err(command)?,
                                ),
                            }
                        };
                        let deviation = deviations.iter().copied().fold(0.0, f64::max);
                        let scene_line = points.iter().filter_map(|(_, pose)| sim.machine.scene_point(pose)).collect();
                        // The path's samples for the run store, on a simulation of its own that starts as this one.
                        let mut again = Sim::new(entry, &from_here).map_err(refused)?;
                        let end = points.last().map_or(0.0, |(t, _)| *t);
                        let planned = sim.planned_command(points.clone());
                        let rows = record_path(&mut again, planned.clone(), end).map_err(command)?;
                        let load = analyse_trajectory(&mut sim, points.clone()).map_err(command)?;
                        let verdicts = verdicts(&config, &load).map_err(refused)?;
                        let file = std::path::Path::new(&inputs.path_file).file_name().map(|f| f.to_string_lossy());
                        let label = format!("{} · {label}", file.unwrap_or_default());
                        let recorded = judged_run(RunKind::Path, &label, &mut again, entry, &rows, &verdicts, &tr);
                        let recorded = Run { off_path: load.path_error_series.clone(), ..recorded };
                        Report::Path(
                            PathRun {
                                points,
                                command: planned,
                                scene_line,
                                load,
                                verdicts,
                                deviation,
                                deviations,
                                notes: said.iter().map(|(key, detail)| tr.tr_arg(key, detail)).collect(),
                                curves: recorded.torque_speed(),
                                run: recorded.clone(),
                            },
                            recorded,
                        )
                    }
                    Analysis::Trace => {
                        let unfit = |e: TraceError| (e.key, e.detail);
                        // A vendor's export through its mapping, whose motors are the machine's in its order.
                        let (measured, setpoints) = if inputs.trace_map.is_empty() {
                            let measured = Trace::parse(&read(&inputs.trace_file)?, &motors).map_err(unfit)?;
                            let none = vec![None; measured.motors.len()];
                            (measured, none)
                        } else {
                            let imported = import(
                                &read(&inputs.trace_file)?,
                                &Mapping::parse(&read(&inputs.trace_map)?).map_err(unfit)?,
                            )
                            .map_err(unfit)?;
                            if imported.trace.motors.len() != motors.len() {
                                return Err((
                                    "error-import-map",
                                    format!("{} [[motor]] for {} motors", imported.trace.motors.len(), motors.len()),
                                ));
                            }
                            (imported.trace, imported.torque_setpoints)
                        };
                        let simulated = replay(entry, &config, &measured).map_err(unfit)?;
                        let per_axis = per_axis_fit((entry.build)(&config).map_err(refused)?.as_ref());
                        let fits =
                            if per_axis { fit_rigid(entry, &config, &measured).map_err(unfit)? } else { Vec::new() };
                        let joints =
                            if per_axis { None } else { Some(fit_joints(entry, &config, &measured).map_err(unfit)?) };
                        let stiffness = inputs
                            .trace_stiffness
                            .then(|| fit_move_stiffness(entry, &config, &measured, BELT_STIFFNESS_KEY));
                        let identified = measured
                            .motors
                            .iter()
                            .zip(&setpoints)
                            .map(|(m, s)| Identified::of(&measured.time, m, s.as_deref()))
                            .collect();
                        let fit = TraceFit {
                            differences: differences(&measured, &simulated),
                            fits,
                            joints,
                            stiffness,
                            identified,
                            measured,
                            simulated,
                        };
                        Report::Trace(fit, inputs.trace_file.clone())
                    }
                    Analysis::Sweep => {
                        let frequencies = log_spaced(inputs.sweep_from, inputs.sweep_to, inputs.sweep_count);
                        let sweep =
                            |motor: usize| frequency_sweep(entry, &config, motor, &frequencies, inputs.sweep_amplitude);
                        sweep_report((0..motors.len()).map(sweep).collect(), &frequencies, &motors, &tr)?
                    }
                    Analysis::SweepFit => {
                        let measured = parse_sweep(&read(&inputs.sweep_file)?).map_err(|e| (e.key, e.detail))?;
                        let fit = fit_sweep(entry, &config, inputs.sweep_motor, &measured, inputs.sweep_amplitude)
                            .map_err(refused)?;
                        Report::SweepFit(inputs.sweep_motor, fit.ok_or(("fit-no-resonance", String::new()))?)
                    }
                    Analysis::Compare => Report::Compare(
                        inputs.compare_effect.clone(),
                        compare_effect(entry, &config, &inputs.compare_effect).map_err(refused)?,
                    ),
                })
            };
            let report = run()?;
            let tables = matches!(kind, Analysis::Cycle | Analysis::Path);
            Ok((report, tables.then(|| sim_components::catalog::resolve(entry, &asked).ok()).flatten()))
        });
        self.analysis_jobs.push((kind, started, job));
    }

    /// Forgets the result of one kind of analysis.
    pub fn clear(&mut self, kind: Analysis) {
        match kind {
            Analysis::Cycle => {
                (self.cycle_report, self.bands, self.worst, self.cycle_marks) = (None, None, None, None);
            }
            Analysis::Sensitivity => self.sensitivity = None,
            Analysis::Optimise => self.optimised = None,
            Analysis::Search => self.candidates = None,
            Analysis::Path => (self.path_run, self.trail) = (None, None),
            Analysis::Trace => (self.trace_fit, self.overlay) = (None, Vec::new()),
            Analysis::Sweep => (self.sweeps, self.sweep_left_out) = (None, Vec::new()),
            Analysis::SweepFit => self.sweep_fit = None,
            Analysis::Compare => self.comparison = None,
        }
        self.computed_for[kind as usize] = None;
    }

    pub fn clear_analysis(&mut self) {
        [Analysis::Cycle, Analysis::Sensitivity, Analysis::Optimise].into_iter().for_each(|kind| self.clear(kind));
    }

    /// Names a motor of the search (and its gearbox, where it was searched with one, its drive and its axis, where it
    /// was tried on one) in `[parts]` of the config and applies it to the running simulation: the row of `search_table`
    /// after the header. A row of an axis ruled out has no motor and names nothing. The
    /// candidate passed or failed on the config that was searched, so over a config changed since in
    /// anything but its part names nothing is applied.
    pub fn use_candidate(&mut self, row: usize) {
        let (Some((found, supply)), Some(searched)) = (&self.candidates, &self.computed_for[Analysis::Search as usize])
        else {
            return;
        };
        let Some(candidate) = found.get(row).filter(|c| !c.article.is_empty()) else { return };
        if self.outdated(Analysis::Search) {
            return self.say(("ui-analysis-stale", String::new()));
        }
        // A candidate without a gearbox of its own ran with the one the searched config names.
        // Where it has none of its own (gearbox, drive, axis), it ran with the one the searched config names.
        let own = |key: &str| {
            searched.config.get(&format!("parts.{key}")).ok().and_then(|name| name.as_str()).unwrap_or("").to_string()
        };
        let or_own = |name: &str, key: &str| if name.is_empty() { own(key) } else { name.to_string() };
        let names = PARTS.map(|key| match key {
            "motor" => candidate.article.to_string(),
            // Searched at several supplies (a maker's), each candidate at its own.
            "motor_supply" if candidate.supply.is_empty() => supply.clone(),
            "motor_supply" => candidate.supply.to_string(),
            "gearbox" => or_own(&candidate.gearbox, key),
            "drive" => or_own(candidate.drive, key),
            "axis" => or_own(&candidate.axis, key),
            _ => own(key),
        });
        self.name_parts(names.each_ref().map(String::as_str));
    }

    /// Names the parts (in the order of `PARTS`) in `[parts]` of the config and applies it to the running simulation,
    /// which refuses names the catalogue does not have: then the config is as before.
    pub(super) fn name_parts(&mut self, names: [&str; PARTS.len()]) {
        let mut config = self.config.clone();
        // A config without a key (a machine without a beam, one written before a kind existed) gets it only where one is typed.
        let given = |key: &str, name: &str| !name.is_empty() || self.config.get(&format!("parts.{key}")).is_ok();
        let named = PARTS.iter().zip(names).filter(|(key, name)| given(key, name)).try_for_each(|(key, name)| {
            sim_components::set_config_text(self.entry, &mut config, &format!("parts.{key} = {name:?}"))
        });
        match named {
            Ok(()) => {
                self.edit(config, None);
                self.show_parts();
            }
            Err(e) => self.say(refusal(e)),
        }
    }

    /// Puts the settings the optimiser found into the config and applies it to the running simulation.
    /// They are absolute values, found for the config the optimiser started with: over a config edited
    /// since they would undo an edit, or fail a check they were found to pass. Then nothing is applied; the
    /// result stays, for when the edit is taken back.
    pub fn apply_optimised(&mut self) {
        if self.optimised.is_some() && self.outdated(Analysis::Optimise) {
            return self.say(("ui-analysis-stale", String::new()));
        }
        let Some(found) = self.optimised.take() else { return };
        let mut next = self.config.clone();
        for (path, _, after) in &found.changes {
            if let Err(e) = next.set_text(&format!("{path} = {after}")) {
                self.say(refusal(e));
            }
        }
        self.edit(next, None);
    }

    /// Puts a found change into the running config, as an edit to undo; one found for a config changed since is refused.
    /// A proposal is a machine of its own: `open_proposal`.
    pub fn take_over(&mut self, what: TakeOver) {
        let (found_for, config) = match what {
            TakeOver::Lever(i) => {
                let Some((config, answer)) = &self.views.why else { return };
                let Some(lever) = answer.levers.get(i) else { return };
                (config, lever.change.apply(self.entry, config))
            }
            TakeOver::Order => {
                let Some((config, found)) = &self.views.order else { return };
                (config, Ok(found.config.clone()))
            }
            TakeOver::Place => {
                let Some((config, found)) = &self.views.place else { return };
                (config, Ok(found.config.clone()))
            }
            TakeOver::Stand => {
                let form = &self.inputs.stand;
                let table = self.with_machine(|m| StandTable::place(m)).map(|top| StandTable {
                    size: form.size,
                    top,
                    profile: form.profile.trim().into(),
                });
                match table {
                    Some(table) => (&*self.config, table.under(self.entry, &self.config)),
                    None => return,
                }
            }
            TakeOver::Profile(i) => {
                let Some((config, beam, found)) = &self.views.profiles else { return };
                let Some(choice) = found.get(i) else { return };
                let taken = if *beam {
                    let mut config = config.clone();
                    set_config_text(self.entry, &mut config, &format!("parts.beam = {:?}", choice.name))
                        .map(|()| config)
                } else {
                    with_profile(self.entry, config, &choice.name)
                };
                (config, taken)
            }
            TakeOver::Element(i) => {
                let Some((config, kind, found)) = &self.views.elements else { return };
                let Some(choice) = found.get(i) else { return };
                let mut taken = config.clone();
                let named = set_config_text(self.entry, &mut taken, &format!("parts.{kind} = {:?}", choice.name));
                (config, named.map(|()| taken))
            }
            TakeOver::Study(kind) => {
                let Some(study) = self.views.studied(kind) else { return };
                let Some(found) = &study.found else { return };
                (&study.config, sim_components::catalog::with_found(self.entry, &study.config, found))
            }
            TakeOver::Proposal(_) | TakeOver::Variant(_) => {
                self.open_proposal(what);
                return;
            }
        };
        if *found_for != self.config {
            return self.say(("ui-analysis-stale", String::new()));
        }
        match config {
            Ok(config) => {
                self.edit(config, None);
                self.show_parts();
            }
            Err(e) => self.say((e.key(), e.detail().into())),
        }
    }

    /// Opens a proposal of the design search, or a variant of the project, as the machine shown, not yet in a file. True
    /// where it opened.
    pub fn open_proposal(&mut self, what: TakeOver) -> bool {
        let found = match what {
            TakeOver::Proposal(i) => self.views.design.as_ref().and_then(|d| d.found.all.get(i)).and_then(|p| {
                let entry = MACHINES.iter().copied().find(|m| m.id == p.machine)?;
                Some((entry, p.config.clone(), entry.default_config.to_string()))
            }),
            TakeOver::Variant(i) => self
                .views
                .project
                .as_ref()
                .and_then(|p| p.project.variants.get(i))
                .map(|v| (v.entry, v.config.clone(), v.text.clone())),
            _ => None,
        };
        let Some((entry, config, text)) = found else { return false };
        let lang = self.lang;
        let start = move || Self::with_config(entry, lang, config, text).map_err(refusal);
        self.open_machine(Opened::Proposal, start, |model, left| {
            // The proposals and variants stay, to open another of them.
            (model.views.design, model.views.project) = (left.views.design.take(), left.views.project.take());
            model.say(("ui-design-opened", model.tr.tr(model.entry.key).to_string()));
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A sweep at which every frequency of one motor is left out (the machine drifted, or never settled) and another
    /// motor has its points: the others are shown, the first one's response empty with its frequencies named left out
    /// (it refused the whole sweep, naming no motor). Only where every motor's is left out is the sweep refused, each
    /// motor named with its frequencies.
    #[test]
    fn a_motor_with_every_frequency_left_out_does_not_refuse_the_others() {
        let tr = texts("en", MACHINES[0]);
        let motor = |key| MotorInfo { id: "m", key };
        let motors = [motor("motor-a"), motor("motor-b")];
        let frequencies = [7.955192, 8.269084];
        let drifted = || Err(ConfigError::Part("error-sweep-left", "7.96, 8.27 Hz".into()));
        let point = SweepPoint { frequency: frequencies[1], gain: 2.0, phase_deg: -90.0 };
        let Ok(Report::Sweep(sweeps, left)) =
            sweep_report(vec![drifted(), Ok(vec![point])], &frequencies, &motors, &tr)
        else {
            panic!("refused")
        };
        assert!(sweeps[0].is_empty() && sweeps[1].len() == 1, "{sweeps:?}");
        assert_eq!(left, [Some("7.96, 8.27 Hz".to_string()), Some("7.96 Hz".to_string())]);
        let Err((key, detail)) = sweep_report(vec![drifted(), drifted()], &frequencies, &motors, &tr) else {
            panic!("not refused")
        };
        let (a, b) = (tr.tr("motor-a"), tr.tr("motor-b"));
        assert_eq!((key, detail), ("error-sweep-left", format!("{a}: 7.96, 8.27 Hz; {b}: 7.96, 8.27 Hz")));
    }

    /// A background job whose thread ended without an answer (it panicked) left no message: the analysis
    /// was dropped without a word, and the tuning's spinner turned for ever.
    #[test]
    fn a_job_that_ends_without_an_answer_is_reported() {
        let mut model = Model::new(MACHINES[0], "en");
        // What is left of a thread that panicked: the receiving end of its channel.
        model.analysis_jobs.push((Analysis::Cycle, model.config.clone(), Job::of(channel().1)));
        model.tuning_job = Some(Job::of(channel().1));
        assert!(model.analysis_running() && model.tuning_running());
        model.poll();
        assert!(!model.analysis_running() && !model.tuning_running());
        assert_eq!(model.messages.last(), Some(&("ui-job-ended", String::new())), "{:?}", model.messages);
        // A job that answers is taken as before.
        let (result, job) = channel();
        result.send(Err(("error-busy", String::new()))).unwrap();
        model.analysis_jobs.push((Analysis::Cycle, model.config.clone(), Job::of(job)));
        model.poll();
        assert_eq!((model.analysis_running(), model.messages.last().unwrap().0), (false, "error-busy"));
    }
}
