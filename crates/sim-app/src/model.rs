//! Everything the interface shows and edits, without any drawing: the chosen machine and language,
//! the config being edited, the scope history, tuning and analysis results. The window code only draws
//! this and calls its methods.

use crate::design::{StandForm, TakeOver};
use crate::draft::Draft;
use crate::numbers;
use crate::runs::{Channel, History, Quantity, Run, RunKind, RunStore, Thinned, Trace as ScopeTrace, Units, plot_line};
use crate::scope_math::ScopeMath;
use crate::session::{Event, Request, Session, extend_trail};
use sim_components::analysis::on_window;
use sim_components::analysis::{
    Band, Cancelled, Comparison, CycleLoad, MotorLoad, OptimiseOptions, Optimised, Progress, Sensitivity, Verdict,
    any_not_finite, compare_effect, in_per_cent, with_progress,
};
use sim_components::analysis::{
    SWEEP_POINTS, StepResponse, SweepPoint, bandwidth, closed_loop_response, default_sweep_amplitude, frequency_sweep,
    left_out, log_spaced, modes_along, step_response,
};
use sim_components::analysis::{
    Worst, analyse_cycle_telling, analyse_trajectory, belt_tooth_utilisation, bounds, gearbox_gearing_life_h,
    gearbox_life_h, guide_life_h, guide_life_km, motor_bearing_life_h, optimise_cycle_with, pulley_bearing_life_h,
    record_cycle, sensitivity, verdict_bands, verdict_bands_sampled, verdict_worst_and_bands, verdicts,
};
use sim_components::catalog::Candidate;
use sim_components::identify::{
    AxisFit, BELT_STIFFNESS_KEY, JointFit, MoveStiffness, SweepFit, fit_joints, fit_move_stiffness, fit_rigid,
    fit_sweep, parse_sweep, resonance,
};
use sim_components::import::{Mapping, decode, import};
use sim_components::motor_fit::{Identified, QUANTITIES};
use sim_components::numerics::Study;
use sim_components::parameters::{Family, Row as DriveParameter};
use sim_components::stand::{Table as StandTable, with_profile};
use sim_components::trace::{Trace, TraceError, differences, overlay_csv, per_axis_fit, replay};
use sim_components::{Command, CommandError, Sim, path, set_config_text};
use sim_core::upgrade;
use sim_core::{
    Config, ConfigError, Machine, MachineEntry, Mode, MotorInfo, Scene, SignalInfo, TEMPERATURE_PREFIX, TORQUE_PARTS,
    Translations,
};
use sim_machines::{MACHINES, translations};
use std::collections::{HashMap, VecDeque};
use std::sync::atomic::Ordering::Relaxed;
use std::sync::mpsc::{Receiver, RecvTimeoutError, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use toml::Value;

/// Samples kept for the scopes: one minute at one per millisecond.
pub const HISTORY: usize = 60_000;

/// A message for the user, as a translation key and its argument.
pub type Message = (&'static str, String);

mod fmu;
mod kept;
mod new_machine;
mod schematic;
mod sitting;
pub use fmu::{FmuForm, Package};
pub use kept::Edited;
use kept::Kept;
pub use new_machine::{FAMILIES, NewMachine};
pub use schematic::{AXES, Draw, Drawing, Handle};
pub use sitting::Sitting;
mod lesson;
pub use lesson::Course;
mod simple;
pub use simple::{Outcome, Verdicts};

/// One group of the parameter panel: a config table and its scalar values.
pub struct ParamGroup {
    pub key: String,
    /// (config path, label key, value)
    pub params: Vec<(String, String, Value)>,
}

pub struct ScopeLine {
    /// Index into the signal list.
    pub signal: usize,
    /// A setpoint or command, drawn dashed in the colour of the actual value it belongs to.
    pub reference: bool,
}

/// One scope: one quantity for every axis or motor, actual values together with their setpoints.
pub struct Scope {
    pub quantity_key: String,
    pub unit: String,
    pub lines: Vec<ScopeLine>,
    pub visible: bool,
}

/// What a trace did inside the visible time window.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stats {
    pub min: f64,
    pub max: f64,
    pub rms: f64,
}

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
enum Report {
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
        Run,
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
fn cancelled_message() -> Message {
    ("ui-job-cancelled", String::new())
}

/// What a refused config says.
fn refusal(e: ConfigError) -> Message {
    (e.key(), e.detail().to_string())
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
    fn of(receiver: Receiver<Result<T, Message>>) -> Self {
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

/// The ways round the obstacles that `Model::find_route` found: the cycle's segments with them written in
/// (`Model::apply_route` makes them the config's), which moves they are for, and the lines through their via points as
/// the scene draws them, to show before they are taken.
#[derive(Debug, Clone)]
pub struct RoutePreview {
    pub segments: Vec<Value>,
    pub moved: Vec<usize>,
    pub lines: Vec<Vec<[f64; 3]>>,
}

/// A table for the window to draw as it is, the header first. Every cell is text in the chosen language.
pub type Table = Vec<Vec<String>>;

/// The table headers of the analysis panel, as translation keys.
const CYCLE_KEYS: [&str; 15] = [
    "ui-analysis-cycle-time",
    "ui-analysis-duration",
    "ui-analysis-path-deviation",
    "ui-analysis-path-error",
    "ui-analysis-tracking-error",
    "ui-analysis-dwell-error",
    "ui-analysis-path-angle-error",
    "ui-analysis-tracking-angle-error",
    "ui-analysis-dwell-angle-error",
    "ui-analysis-belt-min",
    "ui-analysis-slack-time",
    "ui-analysis-radial-load",
    "ui-analysis-guide-load",
    "ui-analysis-guide-life",
    "ui-analysis-guide-life-h",
];
/// One row per figure, one column per motor.
const MOTOR_KEYS: [&str; 12] = [
    "ui-analysis-peak-torque",
    "ui-analysis-rms-torque",
    "ui-analysis-cubic-torque",
    "ui-analysis-winding-rise",
    "ui-analysis-energy-in",
    "ui-analysis-energy-back",
    "ui-analysis-resistor-energy",
    "ui-analysis-resistor-power",
    "ui-analysis-dc-link-peak",
    "ui-analysis-mains-energy",
    "ui-analysis-housing-rise",
    "ui-analysis-drive-overload",
];
/// Rows of the motor table that a machine or a config may lack: the lives in hours and the belt's tooth load.
const LIFE_KEYS: [&str; 5] = [
    "ui-analysis-pulley-bearing-life",
    "ui-analysis-gearbox-life",
    "ui-analysis-gearbox-gearing-life",
    "ui-analysis-motor-bearing-life",
    "ui-analysis-belt-tooth",
];
const VERDICT_KEYS: [&str; 7] = [
    "ui-analysis-check",
    "ui-analysis-motor",
    "ui-analysis-value",
    "ui-analysis-limit",
    "ui-analysis-result",
    "ui-analysis-source",
    "ui-analysis-note",
];
const BAND_KEYS: [&str; 7] = [
    "ui-analysis-check",
    "ui-analysis-motor",
    "ui-analysis-band-low",
    "ui-analysis-band-high",
    "ui-analysis-band-worst",
    "ui-analysis-band-share",
    "ui-analysis-band-limit",
];
const NUMERICS_KEYS: [&str; 5] =
    ["ui-analysis-figure", "ui-analysis-motor", "ui-analysis-value", "report-numerical-error", "report-order"];
const WORST_KEYS: [&str; 7] = [
    "ui-analysis-check",
    "ui-analysis-motor",
    "ui-analysis-worst-value",
    "ui-analysis-limit",
    "ui-analysis-result",
    "ui-analysis-worst-high",
    "ui-analysis-worst-low",
];
const SEARCH_KEYS: [&str; 9] = [
    "ui-analysis-motor",
    "ui-search-gearbox",
    "ui-search-axis",
    "ui-search-mass",
    "ui-search-cost",
    "ui-analysis-result",
    "ui-search-tightest",
    "ui-search-share",
    "ui-search-estimated",
];
const TRACE_KEYS: [&str; 4] =
    ["ui-trace-torque-rms", "ui-trace-torque-peak", "ui-trace-error-rms", "ui-trace-error-peak"];
const FIT_KEYS: [&str; 4] = ["ui-trace-quantity", "ui-trace-config", "ui-trace-fitted", "ui-trace-error"];
/// The label of a quantity of `JointFit`: `ui-trace-` and its name with dashes.
fn joint_label(quantity: &str) -> String {
    format!("ui-trace-{}", quantity.replace('_', "-"))
}
/// The four values of `AxisFit`, in its order.
const FIT_QUANTITIES: [&str; 4] = ["ui-trace-mass", "ui-trace-viscous", "ui-trace-coulomb", "ui-trace-constant"];
/// The labels of `identify::FRICTION_DETAILS`: `ui-trace-` and the quantity with dashes.
const FIT_DETAIL_KEYS: [&str; 3] =
    ["ui-trace-held-force-n", "ui-trace-breakaway-force-n", "ui-trace-presliding-stiffness-n-m"];
/// Both of an axis that turns, in N m and kg m² (`identify::fit_units`).
const FIT_QUANTITIES_TURNING: [&str; 4] = [
    "ui-trace-moved-inertia",
    "ui-trace-viscous-friction-nm-s-rad",
    "ui-trace-coulomb-friction-nm",
    "ui-trace-constant-torque-nm",
];
const FIT_DETAIL_KEYS_TURNING: [&str; 3] =
    ["ui-trace-held-torque-nm", "ui-trace-breakaway-torque-nm", "ui-trace-presliding-stiffness-nm-rad"];
/// The table of what the trace says per motor by itself.
const IDENTIFY_KEYS: [&str; 5] =
    ["ui-analysis-motor", "ui-trace-quantity", "ui-identify-value", "ui-trace-error", "ui-identify-interval"];
/// Rows of the frequency response's table and of its fit.
const SWEEP_KEYS: [&str; 2] = ["ui-sweep-resonance", "ui-sweep-damping"];
/// The operating points: motor, speed, torque.
const POINTS_KEYS: [&str; 3] = ["ui-analysis-motor", "ui-points-speed", "ui-points-torque"];
/// The overlay's quantities, in the order of `Model::overlay`.
const OVERLAY_KEYS: [&str; 3] = ["ui-overlay-torque", "ui-overlay-speed", "ui-overlay-error"];

/// The labels of the run store and its comparison, the kinds of run and the quantities compared among them.
const RUN_KEYS: [&str; 27] = [
    "ui-run-motor-side",
    "ui-run-live",
    "ui-run-ghost",
    "ui-run-cycle",
    "ui-run-path",
    "ui-run-trace",
    "ui-run-tool-error",
    "ui-run-default",
    "ui-run-measured",
    "ui-run-replayed",
    "ui-run-reference",
    "ui-run-verdicts",
    "ui-run-peak-speed",
    "ui-run-peak-error",
    "ui-run-rms-error",
    "ui-run-thermal-use",
    "ui-run-peak-use",
    "ui-run-energy",
    "ui-run-tool-error-peak",
    "ui-run-tool-error-rms",
    "ui-plot-saved",
    "quantity-torque",
    "quantity-speed",
    "quantity-following-error",
    "ui-exported",
    "ui-points-speed-rpm",
    "ui-overlay-speed-rpm",
];

/// The overlay of a replayed trace, per quantity of `OVERLAY_KEYS` and per motor: (time, measured) and (time,
/// simulated).
pub type Overlay = Vec<(&'static str, Vec<[Vec<[f64; 2]>; 2]>)>;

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

/// What the scopes show: which history, how much of it had come, whether it is the frozen one and how long the window
/// is (`Model::view_key`).
type ViewKey = (u64, u64, u64, u64);

/// Per motor its drive's highest speed and torque (`DriveParams`), and its limits (`ability::limits`).
struct Drives {
    max_speed: Vec<f64>,
    limits: Vec<sim_components::ability::Limit>,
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

/// The tool's point in the scene and what the motors can do there (`Model::ability`).
pub type Ability = ([f64; 3], sim_components::ability::Body);

/// The ids of a machine's belt sections.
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

fn belt_ids_of(machine: &dyn Machine) -> Vec<&'static str> {
    machine.belt_sections().iter().map(|b| b.id).collect()
}

/// The overlay of a replayed trace (`Overlay`).
fn overlay_of(fit: &TraceFit) -> Overlay {
    let time = &fit.measured.time;
    let line = |values: &[f64]| time.iter().zip(values).map(|(t, v)| [*t, *v]).collect::<Vec<_>>();
    let columns = |m: &sim_components::trace::MotorTrace| [m.torque.clone(), m.speed.clone(), m.following_error()];
    let pairs: Vec<_> =
        fit.measured.motors.iter().zip(&fit.simulated.motors).map(|(m, s)| (columns(m), columns(s))).collect();
    OVERLAY_KEYS
        .iter()
        .enumerate()
        .map(|(q, key)| (*key, pairs.iter().map(|(m, s)| [line(&m[q]), line(&s[q])]).collect()))
        .collect()
}

/// A short label for a config: the values it has other than the machine's default config, the first three of them
/// as `path=value` and how many more; "default" where none.
pub fn config_label(entry: &MachineEntry, config: &Config, tr: &Translations) -> String {
    let default = entry.config();
    let changed: Vec<String> = config
        .leaves()
        .into_iter()
        .filter(|(path, value)| default.get(path).ok() != Some(value))
        .map(|(path, value)| format!("{path}={value}"))
        .collect();
    match changed.len() {
        0 => tr.tr("ui-run-default").to_string(),
        1..=3 => changed.join(", "),
        n => format!("{} +{}", changed[..3].join(", "), n - 3),
    }
}

/// One plot of the run comparison: one quantity of every shown run, and each run's difference from the reference
/// (`RunStore::against_reference`).
pub struct RunPlot {
    pub quantity: Quantity,
    /// The quantity with its unit.
    pub title: String,
    pub lines: Vec<RunLine>,
    pub differences: Vec<RunLine>,
}

/// One line of a `RunPlot`: of which run (its place in the store) and motor (its colour), named, and its points.
pub struct RunLine {
    pub run: usize,
    pub motor: usize,
    pub name: String,
    pub points: Vec<[f64; 2]>,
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
/// the load of the first pass on the way (`analyse_cycle_telling`).
fn judged_cycle(
    entry: &'static MachineEntry,
    config: &Config,
    tr: &Translations,
    refused: &dyn Fn(ConfigError) -> Message,
    rough: &mut dyn FnMut(CycleLoad),
) -> Result<(CycleLoad, Vec<Verdict>, Run), Message> {
    let mut sim = Sim::new(entry, config).map_err(refused)?;
    let (load, rows) = std::thread::scope(|scope| {
        let rows = scope.spawn(|| record_cycle(entry, config));
        (analyse_cycle_telling(&mut sim, true, rough), rows.join().unwrap_or_else(|_| Ok(Vec::new())))
    });
    let (load, rows) = (load.map_err(|e| (e.key, String::new()))?, rows.map_err(refused)?);
    let verdicts = verdicts(config, &load).map_err(refused)?;
    let run = judged_run(RunKind::Cycle, &config_label(entry, config, tr), &mut sim, entry, &rows, &verdicts, tr);
    let run = Run { off_path: load.path_error_series.clone(), ..run };
    Ok((load, verdicts, run))
}

/// The configured cycle of `config` as a judged run, the two runs side by side.
fn cycle_run(entry: &'static MachineEntry, config: &Config, tr: &Translations) -> Result<Run, Message> {
    judged_cycle(entry, config, tr, &|e| (e.key(), e.detail().to_string()), &mut |_| {}).map(|(_, _, run)| run)
}

/// Whether a file is a machine file: any `.json`, or a TOML text with a `[machine]` table (see docs/machine-files.md).
fn is_machine_file(path: &str, text: Option<&str>) -> bool {
    path.to_ascii_lowercase().ends_with(".json")
        || text.and_then(|t| Config::parse(t).ok()).is_some_and(|c| c.get("machine").is_ok_and(|m| m.is_table()))
}

/// The machine and config of a config or machine file, as `Model::open_config` reads it with the machine `shown`,
/// without opening it.
fn config_of(shown: &'static MachineEntry, path: &str) -> Result<(&'static MachineEntry, Config), Message> {
    let text = std::fs::read(path).map(|b| decode(&b)).map_err(|e| ("ui-file-unreadable", format!("{path}: {e}")))?;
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

/// `Model::workspace_slice` at the height `z`.
fn workspace_of(
    entry: &MachineEntry,
    config: &Config,
    machine: &dyn Machine,
    z: Option<f64>,
    n: usize,
) -> Option<WorkspaceSlice> {
    let axes = machine.axes();
    let heights = (axes.get(2)?.min, axes[2].max);
    let z = z.unwrap_or((heights.0 + heights.1) / 2.0).clamp(heights.0, heights.1);
    crate::insight::slice_pose(machine, z)?;
    // Each motor's peak torque, from its own drive (`Run::rated` takes it so too).
    let sim = Sim::new(entry, config).ok()?;
    let peak: Vec<f64> = (0..machine.motors().len()).map(|k| sim.control.drive_params_of(k).peak_torque).collect();
    let slice = crate::insight::workspace_slice(machine, z, n, &peak)?;
    let nodes = slice.condition.iter().copied().zip(slice.goes.iter().copied()).collect();
    let (x, y, acceleration) = (slice.x, slice.y, slice.acceleration);
    let limit = config.f64("ratings.max_condition_number").unwrap_or(10.0);
    Some(WorkspaceSlice { x, y, z, n, nodes, limit, heights, acceleration })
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

/// Runs `points` on a simulation of `config` and keeps every signal once per millisecond until the trajectory is
/// through, the time from its start: the path as a run.
fn record_path(sim: &mut Sim, points: Vec<(f64, Vec<f64>)>) -> Result<Vec<Vec<f64>>, CommandError> {
    let end = points.last().map_or(0.0, |(t, _)| *t);
    sim.command(Command::Trajectory(points))?;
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
/// Messages of the analysis panel, and the reasons a search gives for a motor it did not run.
const NOTES: [&str; 33] = [
    "ui-overlay-exported",
    "ui-report-written",
    "cad-written",
    "ui-cad-failed",
    "ui-report-failed",
    "ui-config-opened",
    "ui-config-saved",
    "ui-config-save-failed",
    "ui-simulation-ended",
    "ui-job-ended",
    "ui-analysis-stale",
    "ui-analysis-tripped",
    "ui-drive-tripped",
    "ui-drive-fault",
    "ui-drive-stopped",
    "ui-search-bad-supply",
    "ui-search-none",
    "ui-search-no-gearbox",
    "ui-search-refused",
    "ui-search-limit-motor-speed",
    "ui-search-limit-motor-torque",
    "ui-search-axis-stroke",
    "ui-search-axis-payload",
    "ui-search-axis-speed",
    "ui-search-bad-duty",
    "ui-search-bad-rank",
    "ui-search-motor-axes",
    "ui-search-unknown-machine",
    "ui-map-move-too-long",
    "ui-map-bad-plane",
    "ui-file-unreadable",
    "ui-file-line",
    "ui-analysis-figure",
];
/// The names of `[parts]`; a motor of the search goes into the first three, its drive and axis into two more.
pub const PARTS: [&str; 21] = sim_components::catalog::PART_KEYS;
const SENSITIVITY_KEYS: [&str; 6] = [
    "ui-analysis-parameter",
    "ui-analysis-low",
    "ui-analysis-high",
    "ui-analysis-peak-change",
    "ui-analysis-rms-change",
    "ui-analysis-time-change",
];
const OPTIMISED_KEYS: [&str; 3] = ["ui-analysis-setting", "ui-analysis-before", "ui-analysis-after"];
/// Every check a cycle can be judged by (`verdicts`); each has a label "check-<name>".
pub const CHECKS: [&str; 104] = [
    "balancer-stroke",
    "balancer-rope",
    "brake-holds-alone",
    "brake-reserve",
    "buffer-energy",
    "buffer-mass",
    "beam-deflection",
    "beam-stress",
    "stand-first-mode",
    "strut-buckling",
    "strut-tension",
    "weld-static",
    "weld-fatigue",
    "bolt-stress",
    "bolt-opening",
    "bolt-slip",
    "bolt-fatigue",
    "stand-buckling",
    "stand-lateral-buckling",
    "stand-fatigue",
    "stand-stress",
    "motor-peak",
    "motor-thermal",
    "stepper-synchronism",
    "stepper-torque-reserve",
    "motor-s1",
    "motor-speed",
    "pulley-torque",
    "gearbox-continuous",
    "gearbox-peak",
    "dc-link-energy",
    "braking-resistor-continuous",
    "braking-resistor-peak",
    "settling",
    "settling-angle",
    "tracking",
    "tracking-angle",
    "belt-tension",
    "belt-least-tension",
    "gearbox-input-speed",
    "gearbox-thermal-speed",
    "gearbox-radial-load",
    "guide-load",
    "dc-link-overvoltage",
    "drive-trip",
    "gearbox-thermal",
    "guide-thermal",
    "line-module-continuous",
    "line-module-peak",
    "pulley-bearing-life",
    "gearbox-life",
    "gearbox-gearing-life",
    "motor-bearing-life",
    "guide-life",
    "belt-tooth-load",
    "belt-tooth-jump",
    "belt-span-resonance",
    "drive-current",
    "drive-peak-current",
    "drive-overload",
    "singularity",
    "screw-speed",
    "screw-dn",
    "screw-buckling",
    "screw-static",
    "screw-life",
    "screw-bearing-static",
    "screw-bearing-speed",
    "screw-bearing-life",
    "rack-feed-force",
    "strain-wave-life",
    "gantry-sync",
    "cam-speed",
    "cam-acceleration",
    "cam-jerk",
    "collision",
    "self-collision",
    "fits-space",
    "supply-power",
    "gripper-hold",
    "part-slip",
    "part-placed",
    "product-tip",
    "product-slip",
    "liquid-spill",
    "press-force",
    "press-overshoot",
    "press-travel",
    "press-margin",
    "thermal-warm-start",
    "thermal-cycle-repeat",
    "pick-tracking",
    "parts-missed",
    "cushion-energy",
    "load-factor",
    "cylinder-following",
    "cylinder-accuracy",
    "cylinder-valve",
    "cylinder-stability",
    "cylinder-pressure",
    "cylinder-speed",
    "cylinder-supply",
    "cylinder-suction",
    "cylinder-buckling",
];
/// The parts of a motor's torque in the effect view, in the order of `TORQUE_PARTS`, and the torque itself.
const BREAKDOWN_KEYS: [&str; 5] = [
    "quantity-torque-inertia",
    "quantity-torque-gravity",
    "quantity-torque-friction",
    "quantity-torque-rest",
    "quantity-torque",
];
/// The parts of a friction force, in the order of `Machine::friction_curve`.
const FRICTION_KEYS: [&str; 3] =
    ["quantity-friction-coulomb", "quantity-friction-viscous", "quantity-friction-stiction"];
/// The labels of the effect view's tables and of the rows of an energy budget that the machine does not name.
const EFFECT_KEYS: [&str; 23] = [
    "ui-effects-part",
    "ui-effects-peak",
    "ui-effects-rms",
    "ui-effects-item",
    "ui-effects-energy",
    "ui-effects-share",
    "ui-effects-now",
    "ui-effects-total",
    "quantity-friction-speed",
    "quantity-friction-load-scale",
    "budget-supply",
    "budget-unaccounted",
    "budget-copper",
    "budget-emf",
    "budget-resistor",
    "budget-windings",
    "budget-capacitors",
    "budget-mains",
    "budget-line-module",
    "budget-payload",
    "budget-crash",
    "budget-fault",
    "budget-discharge",
];

/// The labels of the thermal, belt and comparison views.
const VIEW_KEYS: [&str; 30] = [
    "ui-effects-component",
    "ui-effects-signal",
    "ui-effects-thermal",
    "ui-effects-thermal-hint",
    "ui-effects-thermal-off",
    "ui-effects-rise",
    "ui-effects-settles",
    "ui-effects-rated",
    "ui-effects-of-rated",
    "ui-effects-over-rating",
    "ui-effects-settled-of-rated",
    "ui-effects-cold",
    "ui-effects-above",
    "ui-effects-belt",
    "ui-effects-belt-hint",
    "ui-effects-section",
    "ui-effects-tension",
    "ui-effects-pretension",
    "ui-effects-rating",
    "ui-effects-stretch",
    "ui-effects-slack",
    "ui-effects-double",
    "ui-effects-compare",
    "ui-effects-compare-hint",
    "ui-effects-effect",
    "ui-effects-quantity",
    "ui-effects-run-compare",
    "ui-effects-difference-peak",
    "ui-effects-difference-rms",
    "ui-effects-off",
];

/// The part colours live in the core, so that the browser's 3D view (sim-wasm) colours as this one does.
pub use sim_core::scene::{heat_color, part_color};

/// The temperatures in the effect view: one line per winding and, with effects.part_heating or thermal_feedback, per
/// heated part, over the scopes' window, and the table of where each is now, where it settles on the analysed cycle and
/// what it is rated for.
pub struct ThermalView {
    /// Per motor winding and heated part its name and the points (time, temperature rise in K).
    pub lines: Vec<(String, Vec<[f64; 2]>)>,
    pub table: Table,
    /// Neither the windings nor the parts warm (effects.winding_heating, part_heating and thermal_feedback off).
    pub off: bool,
}

/// The belt sections in the effect view: tension and stretch per section over the scopes' window, the pretension and
/// the rating to compare them with, and the table of the newest sample.
pub struct BeltView {
    /// Per section its name and the points (time, tension in N) and (time, stretch in mm).
    pub tension: Vec<(String, Vec<[f64; 2]>)>,
    pub stretch: Vec<(String, Vec<[f64; 2]>)>,
    pub pretension: f64,
    /// `ratings.belt_max_tension_n`, where the config has it.
    pub rating: Option<f64>,
    pub table: Table,
    /// The titles of the two plots with their units, and the ends of the 3D view's colour scale (no tension, twice
    /// the pretension) with their numbers.
    pub titles: [String; 2],
    pub scale: [String; 2],
}

/// The effect comparison: one scope's quantity with the effect on (solid) and off (dashed), and per line the peak and
/// RMS of the difference.
pub struct CompareView {
    /// The effect's label, and the quantity with its unit.
    pub effect: String,
    pub title: String,
    /// Per signal of the quantity its owner's name and the points (time, value) on and off.
    pub lines: Vec<(String, Vec<[f64; 2]>, Vec<[f64; 2]>)>,
    pub table: Table,
}

/// A horizontal slice through what the machine can reach, for the workspace map (`Model::workspace_slice`).
pub struct WorkspaceSlice {
    /// The span of the first two axes the grid covers, (low, high) each, and the slice's height on the third.
    pub x: (f64, f64),
    pub y: (f64, f64),
    pub z: f64,
    /// Nodes per side: node (i, j) is at x.0 + i (x.1 - x.0) / (n - 1), and likewise in y with j.
    pub n: usize,
    /// Per node, row after row (j outer): the condition number there, `INFINITY` out of reach of the kinematics, and
    /// whether the machine goes there (`Machine::unreachable` has nothing against it: within the envelope and the
    /// joints' stops, and not near a singularity).
    pub nodes: Vec<(f64, bool)>,
    /// Where the colour scale ends: `ratings.max_condition_number`, or 10 where the config has none.
    pub limit: f64,
    /// The range the height can be chosen in: the third axis's.
    pub heights: (f64, f64),
    /// Per node as `nodes`, the largest tool acceleration the motors can give there in the worst direction, m/s^2
    /// (`insight::worst_acceleration`, with each motor's peak torque); NaN out of reach.
    pub acceleration: Vec<f64>,
}

/// One friction contact in the effect view.
pub struct FrictionView {
    /// Whose it is, translated.
    pub title: String,
    /// Steady sliding over the speed, with the levels at the guide load of the newest sample: the friction force
    /// and its Coulomb, viscous and stiction parts, each with its label.
    pub curves: [(String, Vec<[f64; 2]>); 4],
    /// Where the contact is now, by the newest sample: (speed, friction force).
    pub now: Option<[f64; 2]>,
    /// The newest sample as a table: speed, the three parts, the friction force and the load factor.
    pub table: Table,
    /// A joint's bearings: the speed is an angular speed (rad/s) and the force a torque (N m).
    pub rotary: bool,
}

/// The most stretches a band over a trace is drawn in (`Model::band_plots`): each is a filled shape of its own.
pub const BAND_BUCKETS: usize = 600;

/// Rows of the sensitivity ranking that are shown: the parameters that matter most.
const TOP_ROWS: usize = 8;

/// Steps along each straight piece of a way round that the preview draws.
const ROUTE_STEPS: usize = 24;

/// One fault of the config as the panel shows it (`Model::fault_list`): the part and kind, the severity (0 to 1), when it begins and
/// how long it takes to get there (s).
#[derive(Debug, Clone, PartialEq)]
pub struct FaultEntry {
    pub part: String,
    pub kind: String,
    pub severity: f64,
    pub start_s: f64,
    pub ramp_s: f64,
    /// What the panel does not show (the pattern), kept with the entry as it is written back.
    pub rest: toml::Table,
}

/// One entry of the config's `obstacles` as the panel shows it (`Model::obstacle_list`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ObstacleEntry {
    pub name: String,
    pub centre: [f64; 3],
    pub size: [f64; 3],
    /// Its contact stiffness and damping, its motion and whether the cycle waits for it, as the config has them.
    pub rest: toml::Table,
}

/// The least size of an obstacle's edge, m (the config refuses 0), and the edge of a new one.
pub const MIN_OBSTACLE_M: f64 = 1e-3;
const NEW_OBSTACLE_M: f64 = 0.1;

/// How many edits of the config `Model::undo` goes back.
const UNDO_STEPS: usize = 50;

/// Edits of one value this close together are one step: a drag changes it every frame.
const SAME_EDIT: std::time::Duration = std::time::Duration::from_millis(600);

/// A cell for a figure that is not worked out: "–", and after a tab why, which the table shows on hover (`ui::table`).
pub fn off_cell(reason: &str) -> String {
    format!("\u{2013}\t{reason}")
}

/// A number at a readable length, whatever its size: four digits and at most three decimals, so 12.5 reads
/// as 12.50 and 1912.141 as 1912, and 0.0000312 as 3.12e-5; at least three digits, as the exponent has, so 0.0146
/// reads as 0.0146 and not 0.015. Narrow, so that the tables fit the panel.
pub fn short(value: f64) -> String {
    match value.abs() {
        0.0 => "0.000".into(),
        size if (0.01..1e5).contains(&size) => {
            let at = |exponent: i32| format!("{value:.*}", (3 - exponent).clamp(0, 3).max(2 - exponent) as usize);
            let exponent = size.log10().floor() as i32;
            let text = at(exponent);
            // Rounding up into the next power of ten (9.9996) leaves one digit too many.
            let carried = text.parse::<f64>().is_ok_and(|r| r.abs() >= 10f64.powi(exponent + 1));
            if carried { at(exponent + 1) } else { text }
        }
        _ => format!("{value:.2e}"),
    }
}

/// A check's value and limit as `short` writes them; a failing one that would read the same gets as many digits as
/// it takes to tell them apart (1.0004 against 1.000).
pub fn short_pair(value: f64, limit: f64, ok: bool) -> (String, String) {
    let (a, b) = (short(value), short(limit));
    if ok || a != b || value == limit {
        return (a, b);
    }
    let digits = (4..=17).find(|d| format!("{value:.*e}", d - 1) != format!("{limit:.*e}", d - 1)).unwrap_or(17);
    (format!("{value:.*e}", digits - 1), format!("{limit:.*e}", digits - 1))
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
            counts: Counts::of(&all, bands.is_some(), not_judged.len()),
            not_judged,
            numerics,
        })
    }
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

/// A config without the names of its motor, gearbox and drive: what a motor search does not depend on, because it puts its
/// own in (the drive the catalogue pairs with each motor). The belt and axis the config names are part of what it
/// searches on, so naming an axis of the axis search marks the search as computed for an earlier configuration.
fn without_parts(config: &Config) -> Config {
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

pub fn texts(lang: &str, entry: &MachineEntry) -> Translations {
    let mut tr = translations(lang, entry);
    crate::I18N.iter().chain(sim_fmi::I18N).filter(|(l, _)| *l == lang).for_each(|(_, text)| tr.add(text));
    tr
}

/// The quantity a setpoint or command belongs to: "position-setpoint" is drawn with "position".
fn actual_quantity(quantity_key: &str) -> Option<&str> {
    quantity_key.strip_suffix("-setpoint").or_else(|| quantity_key.strip_suffix("-command"))
}

/// The scopes follow from the signal list alone: one per quantity, in order of first appearance,
/// with setpoints and commands joined to the quantity they ask for.
fn scopes_for(signals: &[SignalInfo]) -> Vec<Scope> {
    const SHOWN_AT_START: [&str; 4] =
        ["quantity-position", "quantity-following-error", "quantity-speed", "quantity-torque"];
    let mut scopes: Vec<Scope> = Vec::new();
    for (i, signal) in signals.iter().enumerate().filter(|(_, s)| s.id != "time") {
        let actual = actual_quantity(&signal.quantity_key)
            .filter(|a| signals.iter().any(|s| s.quantity_key == *a && s.unit == signal.unit));
        let key = actual.unwrap_or(&signal.quantity_key);
        let line = ScopeLine { signal: i, reference: actual.is_some() };
        match scopes.iter_mut().find(|s| s.quantity_key == key && s.unit == signal.unit) {
            Some(scope) => scope.lines.push(line),
            None => scopes.push(Scope {
                quantity_key: key.into(),
                unit: signal.unit.clone(),
                lines: vec![line],
                visible: SHOWN_AT_START.contains(&key),
            }),
        }
    }
    scopes
}

/// A factor and an SI prefix that bring a value of this size into a readable range:
/// 0.00004 m reads as 40 µm.
pub fn display_scale(peak: f64, unit: &str) -> (f64, &'static str) {
    // Only plain SI units take a prefix: not %, 1/h, deg or rpm.
    const PREFIXED: [&str; 17] = [
        "m", "s", "N", "W", "V", "A", "J", "Hz", "rad", "N m", "m/s", "m/s2", "m/s²", "rad/s", "rad/s2", "rad/s²",
        "N m/rad",
    ];
    match peak {
        _ if !PREFIXED.contains(&unit) || peak == 0.0 || !peak.is_finite() => (1.0, ""),
        p if p < 1e-3 => (1e6, "µ"),
        p if p < 0.1 => (1e3, "m"),
        p if p >= 1e4 => (1e-3, "k"),
        _ => (1.0, ""),
    }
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

    /// Has `work` done, in the background where a window waits, and the model take what it gives by `then`, which tells
    /// whether it is in place; what is shown stays and runs on meanwhile. Of two, the newer counts. Whether it is in
    /// place already.
    fn open<T: Send + 'static>(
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
    fn open_machine(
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
    fn restart(&mut self, fresh: Self, old_amplitude: Option<f64>) -> Self {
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
    fn show_parts(&mut self) {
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
        let text = std::fs::read(path).map(|b| decode(&b)).map_err(|e| ("ui-file-unreadable", format!("{path}: {e}")));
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
        let old = match std::fs::read(path) {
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

    /// The axis limits that ask too much of the motors, in place of those reported before.
    fn say_limits(&mut self, violations: Vec<sim_components::LimitViolation>) {
        self.messages.retain(|(key, _)| !key.starts_with("limit-"));
        for v in violations {
            let motor = self.tr.tr(self.session.motors[v.motor].key).to_string();
            self.say((v.key, format!("{motor}: {:.4} > {:.4}", v.needed, v.allowed)));
        }
    }

    /// Sends the config as edited to the running simulation. Its answer comes with `poll`.
    fn reconfigure(&mut self) {
        // A way found was for the cycle as it was.
        (self.route, self.route_job) = (None, None);
        self.sent.push_back(self.config.clone());
        self.session.send(Request::Reconfigure(self.config.clone()));
    }

    /// Makes `next` the config, an edit to undo (`same` as `record_edit` has it), and applies it to the running
    /// simulation; one that changes nothing asks nothing of it. None is taken while another machine is on its way in
    /// place of this one: it would go with it.
    fn edit(&mut self, next: Config, same: Option<&str>) {
        if self.opening.is_some() {
            return self.say(("ui-opening-edit", String::new()));
        }
        let version = self.config.version();
        let before = self.config.replace(next);
        self.record_edit(before, same);
        if self.config.version() != version {
            self.reconfigure();
        }
    }

    /// `edit` by `change`; what that refuses is said, and changes nothing.
    fn change(
        &mut self,
        same: Option<&str>,
        change: impl FnOnce(&'static MachineEntry, &mut Config) -> Result<(), ConfigError>,
    ) {
        let mut next = self.config.clone();
        match change(self.entry, &mut next) {
            Ok(()) => self.edit(next, same),
            Err(e) => self.say(refusal(e)),
        }
    }

    /// Edits one config value and applies the config to the running simulation.
    pub fn set_param(&mut self, path: &str, value: Value) {
        self.change(Some(path), |entry, config| sim_components::set_config(entry, config, path, value));
    }

    /// The obstacles of the config as the editor lists them: none where it has none or the list does not read.
    pub fn obstacle_list(&self) -> Vec<ObstacleEntry> {
        if sim_components::collision::obstacles(&self.config).is_err() {
            return Vec::new();
        }
        let number = |v: &Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).unwrap_or(0.0);
        let list = self.config.array("obstacles").cloned().unwrap_or_default();
        let entry = |item: Value| {
            let Value::Table(mut rest) = item else { return ObstacleEntry::default() };
            let mut three = |key: &str| {
                let values =
                    rest.remove(key).and_then(|v| v.as_array().map(|a| a.iter().map(number).collect::<Vec<_>>()));
                values.and_then(|v| v.try_into().ok()).unwrap_or_default()
            };
            let (centre, size) = (three("centre_m"), three("size_m"));
            let name = rest.remove("name").and_then(|n| n.as_str().map(String::from)).unwrap_or_default();
            ObstacleEntry { name, centre, size, rest }
        };
        list.into_iter().map(entry).collect()
    }

    /// Writes `list` as the config's `obstacles`: the edits of a field close together (a drag) are one step to undo.
    pub fn set_obstacles(&mut self, list: &[ObstacleEntry]) {
        self.write_obstacles(list, true);
    }

    /// Takes the obstacle `i` out of the config, a step of its own.
    pub fn remove_obstacle(&mut self, i: usize) {
        let mut list = self.obstacle_list();
        if i < list.len() {
            list.remove(i);
            self.write_obstacles(&list, false);
        }
    }

    /// `list` as the config's `obstacles`, one edit: undo takes it back whole, and with `merge` the edits close
    /// together are one step. A size is kept above `MIN_OBSTACLE_M` (the config refuses 0).
    fn write_obstacles(&mut self, list: &[ObstacleEntry], merge: bool) {
        let triple = |v: [f64; 3]| Value::Array(v.iter().map(|x| Value::Float(*x)).collect());
        let entries = list.iter().map(|o| {
            let mut table = o.rest.clone();
            table.insert("name".into(), Value::String(o.name.clone()));
            table.insert("centre_m".into(), triple(o.centre));
            table.insert("size_m".into(), triple(o.size.map(|s| s.max(MIN_OBSTACLE_M))));
            Value::Table(table)
        });
        let entries = Value::Array(entries.collect());
        self.change(merge.then_some("obstacles"), |entry, config| {
            sim_components::set_config(entry, config, "obstacles", entries)
        });
    }

    /// The faults of the config as the panel lists them: part, kind, severity and the times (none where it has none or the list does not read).
    pub fn fault_list(&self) -> Vec<FaultEntry> {
        let Ok(faults) = self.config.array("fault") else { return Vec::new() };
        let text = |f: &Value, key: &str| f.get(key).and_then(Value::as_str).unwrap_or_default().to_string();
        let number = |f: &Value, key: &str| f.get(key).and_then(Value::as_float).unwrap_or(0.0);
        faults
            .iter()
            .map(|f| FaultEntry {
                part: text(f, "part"),
                kind: text(f, "kind"),
                severity: number(f, "severity"),
                start_s: number(f, "start_s"),
                ramp_s: number(f, "ramp_s"),
                rest: f
                    .as_table()
                    .map(|t| {
                        let shown = ["part", "kind", "severity", "start_s", "ramp_s"];
                        t.iter()
                            .filter(|(k, _)| !shown.contains(&k.as_str()))
                            .map(|(k, v)| (k.clone(), v.clone()))
                            .collect()
                    })
                    .unwrap_or_default(),
            })
            .collect()
    }

    /// What the machine can be given as a fault: each part and its kinds, its own and the drive side's (what `sim-cli faults` lists
    /// before it tries them on the config; one the config refuses is said so when it is added).
    pub fn fault_choices(&self) -> Vec<(String, Vec<&'static str>)> {
        self.with_machine(|m| {
            let mut parts = m.fault_parts();
            parts.extend(sim_components::inject::drive_parts(m));
            parts.into_iter().map(|p| (p.id, p.kinds)).collect()
        })
        .unwrap_or_default()
    }

    /// Writes `list` over the config's `fault`: an entry that is there keeps what the panel does not show (its pattern), the edits
    /// of one field close together are one step to undo, and a refusal of the config (`error-fault-*`) is said and leaves it as it was.
    pub fn set_faults(&mut self, list: &[FaultEntry]) {
        self.write_faults(list, true);
    }

    /// A new fault of `part` and `kind` at severity 1, from the start, a step of its own.
    pub fn add_fault(&mut self, part: &str, kind: &str) {
        let mut list = self.fault_list();
        list.push(FaultEntry {
            part: part.into(),
            kind: kind.into(),
            severity: 1.0,
            start_s: 0.0,
            ramp_s: 0.0,
            rest: Default::default(),
        });
        self.write_faults(&list, false);
    }

    /// Looks in the background for the signal that shows the config's faults best (`diagnose::diagnose`); the answer comes with `poll`.
    pub fn diagnose_faults(&mut self) {
        let (entry, config) = (self.entry, self.config.clone());
        self.insight.diagnosis_job = Some(Job::spawn(move |_| {
            let found = sim_components::diagnose::diagnose(entry, &config);
            found.map(|found| (config, found)).map_err(|e| (e.key(), e.detail().to_string()))
        }));
    }

    /// Takes fault `i` out of the config, a step of its own.
    pub fn remove_fault(&mut self, i: usize) {
        let mut list = self.fault_list();
        if i < list.len() {
            list.remove(i);
            self.write_faults(&list, false);
        }
    }

    fn write_faults(&mut self, list: &[FaultEntry], merge: bool) {
        let entries = list.iter().map(|f| {
            let mut table = f.rest.clone();
            table.insert("part".into(), Value::String(f.part.clone()));
            table.insert("kind".into(), Value::String(f.kind.clone()));
            table.insert("severity".into(), Value::Float(f.severity));
            for (key, value) in [("start_s", f.start_s), ("ramp_s", f.ramp_s)] {
                if value != 0.0 {
                    table.insert(key.into(), Value::Float(value));
                } else {
                    table.remove(key);
                }
            }
            Value::Table(table)
        });
        // The machine's own refusals (`error-fault-*`) come when the simulation takes the config, with `poll`.
        let entries = Value::Array(entries.collect());
        self.change(merge.then_some("fault"), |entry, config| {
            sim_components::set_config(entry, config, "fault", entries)
        });
    }

    /// The targets of the cycle's segments, in order (none where the config has no `cycle.segment`).
    pub fn waypoints(&self) -> Vec<Vec<f64>> {
        let Ok(segments) = self.config.array("cycle.segment") else { return Vec::new() };
        let target = |s: &Value| s.get("target")?.as_array()?.iter().map(Value::as_float).collect::<Option<Vec<f64>>>();
        segments.iter().filter_map(target).collect()
    }

    /// The cycle's segments, where the machine runs them: not with an electronic cam or a conveyor in their place.
    pub fn cycle_segments(&self) -> Option<Vec<Value>> {
        let segments = self.config.array("cycle.segment").ok().filter(|s| !s.is_empty())?;
        let replaced = self.config.bool("conveyor.enabled").unwrap_or(false)
            || self.with_machine(|m| m.cam().is_some()).unwrap_or(true);
        (!replaced).then(|| segments.clone())
    }

    /// How long each segment of the cycle takes, s, and whether that was measured: as the last pass ran them, once each
    /// has run through under this config, before that as planned at the axis limits (`CyclePlan`). `None` where neither
    /// is known (a cycle with via points or waits before its first pass).
    pub fn segment_times(&self) -> Option<(Vec<f64>, bool)> {
        let count = self.config.array("cycle.segment").map_or(0, |s| s.len());
        if let Some(times) = self.measured.iter().copied().collect::<Option<Vec<f64>>>().filter(|t| t.len() == count) {
            return Some((times, true));
        }
        let plan = |entry: &'static MachineEntry, config: Config| {
            let cfg = sim_components::catalog::resolve(entry, &config).ok()?;
            let machine = (entry.build)(&cfg).ok()?;
            Some(sim_components::control::CyclePlan::of(&cfg, machine.as_ref()).ok()??.times(1.0))
        };
        let mut cache = self.cache();
        let times = cache.plan.get(self.config.version(), || self.with_config_of(plan));
        times.cloned().flatten().map(|times| (times, false))
    }

    /// The segment of the cycle under way and for how long, s; `None` while the cycle stands or since when is not known
    /// (the config changed meanwhile).
    pub fn segment_now(&self) -> Option<(usize, f64)> {
        let (i, since) = self.segment?;
        // A segment's start is told at its step, the next sample comes up to a sample later.
        Some((i, (self.history.back()?.first()? - since?).max(0.0)))
    }

    fn forget_times(&mut self) {
        self.measured = vec![None; self.config.array("cycle.segment").map_or(0, |s| s.len())];
        self.segment = self.segment.map(|(i, _)| (i, None));
    }

    /// Where the scene draws the tool at `pose` (`Machine::scene_point`).
    pub fn scene_place(&self, pose: &[f64]) -> Option<[f64; 3]> {
        self.with_machine(|m| m.scene_point(pose)).flatten()
    }

    /// Where the scene draws the cycle's targets (`Machine::scene_point`): the places the clicks made, for the view.
    pub fn waypoint_places(&self) -> Vec<[f64; 3]> {
        let targets = self.waypoints();
        self.with_machine(|m| targets.iter().filter_map(|t| m.scene_point(t)).collect()).unwrap_or_default()
    }

    /// Whether a click in the 3D view can mean a pose: the machine maps its axes into the scene and the config has a
    /// cycle of segments to add to.
    pub fn can_place(&self) -> bool {
        !self.waypoints().is_empty() && self.scene_place(&self.target).is_some()
    }

    /// A click in the view, as the ray it looked along (scene coordinates): the pose that puts the tool on it, found
    /// from the last target (`sim_components::pick`), is added to the cycle as a segment. A ray that no pose within
    /// the axes' limits meets is said in Messages, and nothing is added.
    pub fn place_waypoint(&mut self, origin: [f64; 3], direction: [f64; 3], after: Option<usize>) {
        let waypoints = self.waypoints();
        let Some(seed) = after.and_then(|i| waypoints.get(i)).or(waypoints.last()).cloned() else { return };
        let found = self.with_machine(|m| sim_components::pick::pose_on_ray(m, origin, direction, &seed));
        match found {
            Some(Ok(pose)) => self.add_waypoint(pose, after),
            Some(Err(refusal)) => self.say((refusal.key(), String::new())),
            None => self.say((sim_components::pick::Refusal::NoMapping.key(), String::new())),
        }
    }

    pub fn route_running(&self) -> bool {
        self.route_job.is_some()
    }

    /// Looks for a way round the obstacles for each move of the cycle that comes nearer to one than the clearance
    /// (`sim_components::route`), in the background: the fastest set of ways is kept as `route`, drawn in the view, and
    /// taken into the cycle by `apply_route`. Nothing changes in the config.
    pub fn find_route(&mut self) {
        self.route = None;
        let (entry, config) = (self.entry, self.config.clone());
        self.route_job = Some(Job::spawn(move |_| {
            let refused = |e: ConfigError| (e.key(), e.detail().to_string());
            let Some((found, routes)) = sim_components::route::reroute_cycle(entry, &config).map_err(refused)? else {
                return Ok(None);
            };
            let resolved = sim_components::catalog::resolve(entry, &found).map_err(refused)?;
            let machine = (entry.build)(&resolved).map_err(refused)?;
            let segments = found.array("cycle.segment").map_err(refused)?.clone();
            let targets: Vec<Vec<f64>> = segments
                .iter()
                .filter_map(|s| s.get("target")?.as_array()?.iter().map(Value::as_float).collect())
                .collect();
            // The lines through the via points, each piece of them in steps along the axes, as the scene draws the tool.
            let lines = routes
                .iter()
                .map(|r| {
                    let from = targets[(r.segment + targets.len() - 1) % targets.len()].clone();
                    let corners: Vec<&Vec<f64>> =
                        std::iter::once(&from).chain(&r.via).chain(std::iter::once(&targets[r.segment])).collect();
                    corners
                        .windows(2)
                        .flat_map(|w| {
                            (0..=ROUTE_STEPS).map(|k| {
                                let t = k as f64 / ROUTE_STEPS as f64;
                                let pose: Vec<f64> = w[0].iter().zip(w[1]).map(|(a, b)| a + (b - a) * t).collect();
                                machine.scene_point(&pose)
                            })
                        })
                        .collect::<Option<Vec<_>>>()
                        .ok_or(("error-pick-no-mapping", String::new()))
                })
                .collect::<Result<Vec<_>, _>>()?;
            Ok(Some(RoutePreview { segments, moved: routes.iter().map(|r| r.segment).collect(), lines }))
        }));
    }

    /// Makes the way round found by `find_route` the cycle's: one undo step.
    pub fn apply_route(&mut self) {
        if let Some(route) = self.route.take() {
            self.write_segments(route.segments, None);
        }
    }

    /// Adds a segment to the cycle that goes to `pose`, no dwell, with the payload of the segment it follows: after
    /// segment `after`, or at the end (the way round from the last to the first is the one the cycle takes already).
    /// One undo step.
    pub fn add_waypoint(&mut self, pose: Vec<f64>, after: Option<usize>) {
        let Ok(mut segments) = self.config.array("cycle.segment").cloned() else { return };
        let at = after.map_or(segments.len(), |i| (i + 1).min(segments.len()));
        let payload = at
            .checked_sub(1)
            .and_then(|i| segments.get(i))
            .and_then(|s| s.get("payload"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let mut table = toml::Table::new();
        table.insert("target".into(), Value::Array(pose.into_iter().map(Value::Float).collect()));
        table.insert("dwell_s".into(), Value::Float(0.0));
        table.insert("payload".into(), Value::Boolean(payload));
        segments.insert(at, Value::Table(table));
        self.write_segments(segments, None);
    }

    /// Moves target `i` of the cycle to the pose that puts the tool on the ray of the pointer, as a drag in the view
    /// goes on: the drag's edits are one undo step, and a ray no pose meets leaves the target where it was, without a
    /// message every frame.
    pub fn move_waypoint(&mut self, i: usize, origin: [f64; 3], direction: [f64; 3]) {
        let Ok(mut segments) = self.config.array("cycle.segment").cloned() else { return };
        let Some(seed) = self.waypoints().get(i).cloned() else { return };
        let found = self.with_machine(|m| sim_components::pick::pose_on_ray(m, origin, direction, &seed));
        if let (Some(Ok(pose)), Some(Value::Table(segment))) = (found, segments.get_mut(i)) {
            segment.insert("target".into(), Value::Array(pose.into_iter().map(Value::Float).collect()));
            self.write_segments(segments, Some(&format!("cycle.segment.{i}.target")));
        }
    }

    /// Takes segment `i` out of the cycle, one undo step.
    pub fn remove_waypoint(&mut self, i: usize) {
        let Ok(mut segments) = self.config.array("cycle.segment").cloned() else { return };
        if i < segments.len() {
            segments.remove(i);
            self.write_segments(segments, None);
        }
    }

    /// Makes `segments` the cycle's; `same` names the edit a drag repeats, which is then one step to undo.
    pub fn write_segments(&mut self, segments: Vec<Value>, same: Option<&str>) {
        let segments = Value::Array(segments);
        self.change(same, |entry, config| sim_components::set_config(entry, config, "cycle.segment", segments));
    }

    /// A new obstacle, a cube of `NEW_OBSTACLE_M` beside where the tool is now (0.3 m along the view's x), named after
    /// the ones there.
    pub fn add_obstacle(&mut self) {
        let mut list = self.obstacle_list();
        let name = (list.len() + 1..).map(|n| format!("obstacle-{n}")).find(|n| list.iter().all(|o| &o.name != n));
        let tool = self.scene.tool.unwrap_or([0.0; 3]);
        list.push(ObstacleEntry {
            name: name.unwrap_or_default(),
            centre: [tool[0] + 0.3, tool[1], tool[2]],
            size: [NEW_OBSTACLE_M; 3],
            rest: Default::default(),
        });
        self.write_obstacles(&list, false);
    }

    /// Notes `before` as the state an edit leaves, for `undo`; `same` names the value the edit changed, where
    /// repeated edits of it are one step. An edit that changed nothing is none.
    fn record_edit(&mut self, before: Config, same: Option<&str>) {
        let now = std::time::Instant::now();
        let repeated = same.is_some_and(|path| {
            self.last_edit.as_ref().is_some_and(|(last, at)| last == path && now.duration_since(*at) < SAME_EDIT)
        });
        self.last_edit = same.map(|path| (path.to_string(), now));
        if before == self.config || repeated {
            return;
        }
        self.redone.clear();
        self.undone.push(before);
        if self.undone.len() > UNDO_STEPS {
            self.undone.remove(0);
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

    pub fn can_undo(&self) -> bool {
        !self.undone.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redone.is_empty()
    }

    /// Takes the last edit of the config back, and applies the config to the running simulation.
    pub fn undo(&mut self) {
        self.step_history(true);
    }

    /// Does the edit again that `undo` took back.
    pub fn redo(&mut self) {
        self.step_history(false);
    }

    fn step_history(&mut self, back: bool) {
        if self.opening.is_some() {
            return self.say(("ui-opening-edit", String::new()));
        }
        // A state equal to the present one (an edit the simulation refused and rolled back) is no step.
        while let Some(state) = if back { self.undone.pop() } else { self.redone.pop() } {
            if state == self.config {
                continue;
            }
            let from = self.config.replace(state);
            let to = if back { &mut self.redone } else { &mut self.undone };
            to.push(from);
            self.last_edit = None;
            self.reconfigure();
            self.show_parts();
            return;
        }
    }

    /// Applies one `path = value` (TOML value) to the config and the running simulation, as `sim-cli --set` does:
    /// a key the config does not have, a value of another type or text that is no assignment is refused with the
    /// CLI's message; a value the simulation refuses (outside a bound) comes back with `poll`, as with any edit.
    pub fn set_value(&mut self, assignment: &str) {
        match numbers::assignment(assignment) {
            Ok(assignment) => {
                self.change(None, |entry, config| sim_components::set_config_text(entry, config, &assignment))
            }
            Err(number) => self.say(("ui-number-refused", number)),
        }
    }

    /// `sim-app --set path=value`, each in turn, before the window opens: the machine restarts with them, and a
    /// saved file still has the comments and order of the one read. The first refusal is returned, with nothing
    /// applied.
    pub fn set_at_start(&mut self, assignments: &[String]) -> Result<(), Message> {
        if assignments.is_empty() {
            return Ok(());
        }
        let refused = |e: ConfigError| (e.key(), e.detail().to_string());
        let mut config = self.config.clone();
        for assignment in assignments {
            sim_components::set_config_text(self.entry, &mut config, assignment).map_err(refused)?;
        }
        let fresh = Self::with_config(self.entry, self.lang, config, self.config_text.clone()).map_err(refused)?;
        let (file, opened) = (self.inputs.config_file.clone(), self.file.clone());
        let amplitude = default_sweep_amplitude(self.entry, &self.config).ok();
        self.restart(fresh, amplitude);
        (self.inputs.config_file, self.file) = (file, opened);
        Ok(())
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
            match event {
                Event::Sample(sample) => self.history.push(&sample),
                Event::Scene(scene) => {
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
                Event::Switched(_) => {}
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
                    self.runs.add(run);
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
    fn standing(&self) -> Option<Vec<f64>> {
        let row = self.history.back()?;
        let signal = |axis: &sim_core::AxisInfo| -> Option<usize> {
            self.session.signals.iter().position(|s| s.id == format!("axis.{}.position_setpoint", axis.id))
        };
        self.session.axes.iter().map(|axis| Some(row[signal(axis)?])).collect()
    }

    // ---------------------------------------------------------------------------------------
    // Scopes

    /// Freezing keeps the traces in the window as they are for a closer look; the simulation runs on.
    pub fn set_frozen(&mut self, frozen: bool) {
        self.freezes += 1;
        self.frozen = frozen.then(|| self.history.tail(self.window_start(&self.history)));
    }

    /// The first sample of `rows` in the scopes' window: the last `window_s` seconds.
    fn window_start(&self, rows: &History) -> usize {
        rows.first_at(rows.back().map_or(0.0, |last| last[0] - self.window_s))
    }

    /// The rows the scopes show: the last `window_s` seconds of the live or the frozen history.
    pub fn visible_rows(&self) -> impl DoubleEndedIterator<Item = &[f64]> + ExactSizeIterator + Clone {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        rows.iter().skip(self.window_start(rows))
    }

    /// What the scopes show, as a key for caches: the frozen window or the live history's newest sample, and the
    /// window's length.
    pub(crate) fn view_key(&self) -> ViewKey {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        (rows.id(), rows.pushed(), self.freezes, self.window_s.to_bits())
    }

    /// A signal over the scopes' window: its points for a plot and what it did there, worked out from what has come
    /// since the last frame (`Thinned`) and only for the signals asked for.
    pub fn trace(&self, signal: usize) -> Arc<ScopeTrace> {
        let key = self.view_key();
        let mut cache = self.cache();
        let (kept, trace, thinned) = cache.traces.entry(signal).or_default();
        if *kept != key {
            let rows = self.frozen.as_ref().unwrap_or(&self.history);
            *trace = match signal < self.session.signals.len() {
                true => Arc::new(thinned.trace(rows, signal, self.window_start(rows))),
                false => Arc::default(),
            };
            *kept = key;
        }
        trace.clone()
    }

    /// What a signal did in the scopes' window.
    pub fn stats(&self, signal: usize) -> Option<Stats> {
        self.trace(signal).stats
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

    /// Writes what the scopes show (every signal, the visible time window) as CSV, in the background: a minute of the
    /// six-axis arm is some hundred megabytes of text. The message comes with `poll`.
    pub fn export_traces(&mut self, path: &std::path::Path) {
        let mut header: Vec<String> = self.session.signals.iter().map(|s| format!("{}[{}]", s.id, s.unit)).collect();
        let mut formulas = Vec::new();
        for formula in &self.math.formulas {
            let Ok(parsed) = formula.parse(&self.session.signals) else { continue };
            // What parts the columns or ends the line has no place in a name.
            let name = formula.name.replace([',', ';', '"', '\n', '\r', '\t'], " ");
            header.push(format!("{name}[{}]", parsed.unit));
            formulas.push(parsed);
        }
        let (path, rows, comma) = (path.to_path_buf(), self.shown_rows(), self.units.comma);
        self.write_in_background(move || {
            use std::io::Write;
            let own: Vec<Vec<f64>> = formulas.iter().map(|f| f.over(&rows)).collect();
            let write = || -> std::io::Result<()> {
                sim_core::files::write_atomic_with(&path, |file| {
                    let mut file = std::io::BufWriter::new(file);
                    writeln!(file, "{}", numbers::csv_row(header.join(","), comma, true))?;
                    for (i, row) in rows.iter().enumerate() {
                        let values = row.iter().chain(own.iter().map(|column| &column[i]));
                        let cell = |v: &f64| if v.is_finite() { format!("{v:.9e}") } else { String::new() };
                        let cells: Vec<String> = values.map(cell).collect();
                        writeln!(file, "{}", numbers::csv_row(cells.join(","), comma, false))?;
                    }
                    file.flush()
                })
            };
            match write() {
                Ok(()) => Ok(("ui-exported", path.display().to_string())),
                Err(e) => Err(("ui-export-failed", format!("{}: {e}", path.display()))),
            }
        });
    }

    /// Runs `write` in a thread of its own; what it says comes with `poll`.
    /// Beside the file it wrote, whose name its message ends with, what that was made with (`provenance::table`), as the
    /// command line does.
    fn write_in_background(&mut self, write: impl FnOnce() -> Result<Message, Message> + Send + 'static) {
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

    // ---------------------------------------------------------------------------------------
    // Runs

    /// The first and the last time the scopes show.
    pub fn scopes_span(&self) -> Option<(f64, f64)> {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        let first = rows.iter().nth(self.window_start(rows))?[0];
        rows.back().map(|last| (first, last[0]))
    }

    /// The rows of the scopes' window (live or frozen), to keep or to write.
    pub(crate) fn shown_rows(&self) -> History {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        rows.tail(self.window_start(rows))
    }

    /// Keeps what the scopes show (the live or frozen window) as a run.
    pub fn keep_live(&mut self) {
        let rows = self.shown_rows();
        let end = rows.back().map_or(0.0, |row| row[0]);
        let label = format!(
            "{} · {} · {end:.1} s",
            self.tr.tr(RunKind::Live.key()),
            config_label(self.entry, &self.config, &self.tr),
        );
        let of = (self.session.signals.clone(), self.session.motors.clone());
        self.keep_run(label, RunKind::Live, rows, of, self.config.clone());
    }

    /// Keeps `rows` of a session of this machine, with its signals and motors, as a run named `label`, with what the
    /// machine of `config` says about its motors and resonances (`Run::rated`): in the background, a minute of every
    /// signal is a hundred megabytes.
    pub fn keep_run(
        &mut self,
        label: String,
        kind: RunKind,
        rows: History,
        (signals, motors): (Vec<SignalInfo>, Vec<MotorInfo>),
        config: Config,
    ) {
        let entry = self.entry;
        self.run_jobs.push(Job::soon(move |_| {
            let run = Run::from_rows(label, kind, entry.id, signals, &motors, rows.iter());
            Ok(match Sim::new(entry, &config) {
                Ok(mut sim) => run.rated(&mut sim),
                Err(_) => run,
            })
        }));
        self.take_written();
    }

    /// Records the configured cycle of another config as a run, in the background: the config shown, or the config or
    /// machine file `file` (of any machine), with each of `assignments` applied as `sim-cli --set` does (separated by
    /// `;` or new lines), e.g. another motor through `parts.motor = "1FK2208-4AF"` or another gain. A file or an
    /// assignment that is refused is said, and nothing runs.
    pub fn record_run(&mut self, assignments: &str, file: &str) {
        let (shown, config, tr) = (self.entry, self.config.clone(), self.tr.clone());
        let (assignments, file) = (assignments.to_string(), file.trim().to_string());
        self.run_jobs.push(Job::spawn(move |_| {
            let (entry, mut config) = if file.is_empty() { (shown, config) } else { config_of(shown, &file)? };
            for assignment in assignments.split([';', '\n']).map(str::trim).filter(|a| !a.is_empty()) {
                sim_components::set_config_text(entry, &mut config, assignment).map_err(refusal)?;
            }
            cycle_run(entry, &config, &tr)
        }));
    }

    /// Runs still being recorded.
    pub fn recording_runs(&self) -> bool {
        !self.run_jobs.is_empty()
    }

    /// The shown runs per quantity of `Quantity::ALL` that one of them has (see `RunPlot`), in the chosen units.
    pub fn run_plots(&self) -> Arc<Vec<RunPlot>> {
        let key = (self.runs.version(), self.units, self.lang);
        let mut cache = self.cache();
        if let Some((kept, plots)) = &cache.run_plots
            && *kept == key
        {
            return plots.clone();
        }
        let plots = Arc::new(self.worked_out_run_plots());
        cache.run_plots = Some((key, plots.clone()));
        plots
    }

    fn worked_out_run_plots(&self) -> Vec<RunPlot> {
        let reference = self.runs.reference();
        let mut plots = Vec::new();
        for quantity in Quantity::ALL {
            let (factor, unit) = self.units.scale(quantity.unit());
            let scaled = |values: &[f64], time: &[f64]| plot_line(time.len(), |n| [time[n], values[n] * factor]);
            let mut lines = Vec::new();
            let mut differences = Vec::new();
            for (i, run) in self.runs.iter().enumerate().filter(|(i, _)| self.runs.shown(*i)) {
                for channel in run.channels().into_iter().filter(|c| c.quantity == quantity) {
                    let Some(values) = run.channel(channel) else { continue };
                    let name = self.run_line_name(run, channel);
                    lines.push(RunLine {
                        run: i,
                        motor: channel.motor,
                        name: name.clone(),
                        points: scaled(&values, run.time()),
                    });
                    if let Some(aligned) =
                        self.runs.against_reference(i, channel).filter(|_| self.runs.shown(reference))
                    {
                        differences.push(RunLine {
                            run: i,
                            motor: channel.motor,
                            name,
                            points: scaled(&aligned.difference, &aligned.time),
                        });
                    }
                }
            }
            if !lines.is_empty() {
                let title = format!("{} [{unit}]", self.tr.tr(quantity.key()));
                plots.push(RunPlot { quantity, title, lines, differences });
            }
        }
        plots
    }

    /// "Motor A · run label" for a line of a run, or the run's label alone for the tool's error.
    fn run_line_name(&self, run: &Run, channel: Channel) -> String {
        match channel.quantity {
            Quantity::ToolError if run.tool_error_is_motor_side() => {
                format!("{} · {}", run.label, self.tr.tr("ui-run-motor-side"))
            }
            Quantity::ToolError => run.label.clone(),
            _ => {
                let id = format!("motor.{}.{}", run.motors[channel.motor], channel.quantity.signal().unwrap_or(""));
                let owner = run.signals.iter().find(|s| s.id == id).map_or(String::new(), |s| s.owner_key.clone());
                format!("{} · {}", self.tr.tr(&owner), run.label)
            }
        }
    }

    /// The key figures of the kept runs side by side (`runs::Figures`): one column per run, the reference marked, then
    /// one column per other run with its value less the reference's ("Δ label"; for the verdicts, the failed checks
    /// less the reference's), in the chosen units. `None` with no run kept.
    pub fn runs_table(&self) -> Option<Table> {
        if self.runs.is_empty() {
            return None;
        }
        let tr = |key: &str| self.tr.tr(key).to_string();
        let figures: Vec<_> = self.runs.iter().map(Run::figures).collect();
        let mut header = vec![tr("ui-analysis-figure")];
        for (i, run) in self.runs.iter().enumerate() {
            let mark =
                if i == self.runs.reference() { format!(" ({})", tr("ui-run-reference")) } else { String::new() };
            header.push(format!("{}{mark}", run.label));
        }
        let reference = self.runs.reference();
        let others: Vec<usize> = (0..self.runs.len()).filter(|i| *i != reference).collect();
        header.extend(others.iter().map(|&i| format!("Δ {}", self.runs.get(i).map_or("", |r| r.label.as_str()))));
        let mut table = vec![header];
        let cell = |value: Option<f64>| value.map_or(String::new(), short);
        let signed = |d: f64| if d > 0.0 { format!("+{}", short(d)) } else { short(d) };
        // A row of numbers: each run's value, then each other run's less the reference's.
        let row = |table: &mut Table, label: String, values: Vec<Option<f64>>| {
            let differences = others.iter().map(|&i| match (values[i], values[reference]) {
                (Some(value), Some(of_reference)) => signed(value - of_reference),
                _ => String::new(),
            });
            table.push([vec![label], values.iter().map(|v| cell(*v)).collect(), differences.collect()].concat());
        };
        row(&mut table, tr("ui-analysis-duration"), figures.iter().map(|f| Some(f.duration)).collect());
        let failed = |i: usize| figures[i].verdicts.map(|(_, failed)| failed as f64);
        let verdicts =
            figures.iter().map(|f| f.verdicts.map_or(String::new(), |(ok, failed)| format!("{ok} / {failed}")));
        let failed_more =
            others.iter().map(|&i| failed(i).zip(failed(reference)).map_or(String::new(), |(a, b)| signed(a - b)));
        table.push([vec![tr("ui-run-verdicts")], verdicts.collect(), failed_more.collect()].concat());
        let motors = figures.iter().map(|f| f.motors.len()).max().unwrap_or(0);
        let (speed, speed_unit) = self.units.scale("rad/s");
        for k in 0..motors {
            let name = self
                .runs
                .iter()
                .find_map(|run| {
                    let id = format!("motor.{}.torque", run.motors.get(k)?);
                    run.signals.iter().find(|s| s.id == id).map(|s| tr(&s.owner_key))
                })
                .unwrap_or_else(|| format!("{}", k + 1));
            // A linear motor's numbers are in N, m/s and m.
            let linear = self.session.motor_linear.get(k).copied().unwrap_or(false);
            let (speed, speed_unit) = if linear { (1.0, "m/s".to_string()) } else { (speed, speed_unit.clone()) };
            let length = if linear { "m" } else { "rad" };
            let rows: [(&str, String, fn(&crate::runs::MotorFigures) -> Option<f64>, f64); 8] = [
                ("ui-analysis-peak-torque", "N m".into(), |m| Some(m.peak_torque), 1.0),
                ("ui-analysis-rms-torque", "N m".into(), |m| Some(m.rms_torque), 1.0),
                ("ui-run-peak-speed", speed_unit, |m| Some(m.peak_speed), speed),
                ("ui-run-peak-error", length.into(), |m| Some(m.peak_error), 1.0),
                ("ui-run-rms-error", length.into(), |m| Some(m.rms_error), 1.0),
                ("ui-run-thermal-use", "%".into(), |m| m.utilisation.map(|u| u.0), 100.0),
                ("ui-run-peak-use", "%".into(), |m| m.utilisation.map(|u| u.1), 100.0),
                ("ui-run-energy", "J".into(), |m| m.energy, 1.0),
            ];
            for (key, unit, value, factor) in rows {
                let cells = figures.iter().map(|f| f.motors.get(k).and_then(value).map(|v| v * factor));
                // The unit, unless the label has it already (the torques' are the analysis tables').
                let label = tr(key);
                let label = if label.contains('[') { label } else { format!("{label} [{unit}]") };
                let label = if linear { label.replace("[N m]", "[N]") } else { label };
                row(&mut table, format!("{name} · {label}"), cells.collect());
            }
        }
        let (length, length_unit) = self.units.scale("m");
        for (key, value) in [
            ("ui-run-tool-error-peak", figures.iter().map(|f| f.tool_error_peak).collect::<Vec<_>>()),
            ("ui-run-tool-error-rms", figures.iter().map(|f| f.tool_error_rms).collect()),
        ] {
            // A run without setpoint signals has only the drives' following error: its values get a row of their own.
            let side: Vec<bool> = self.runs.iter().map(Run::tool_error_is_motor_side).collect();
            for motor_side in [false, true] {
                let values: Vec<Option<f64>> =
                    value.iter().zip(&side).map(|(v, s)| v.filter(|_| *s == motor_side).map(|v| v * length)).collect();
                if values.iter().any(Option::is_some) || (!motor_side && !side.contains(&true)) {
                    let name = if motor_side { format!("{} · {}", tr(key), tr("ui-run-motor-side")) } else { tr(key) };
                    row(&mut table, format!("{name} [{length_unit}]"), values);
                }
            }
        }
        Some(table)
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
                let modes = modes_along(sim.machine.as_ref(), &config.f64s("start.pose")?, axis, MODE_POINTS);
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
                std::fs::read(file)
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
                        Report::Cycle(load, verdicts, bands, inputs.samples, run.torque_speed(), worst, run, marks)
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
                        let rows = record_path(&mut again, points.clone()).map_err(command)?;
                        let load = analyse_trajectory(&mut sim, points.clone()).map_err(command)?;
                        let verdicts = verdicts(&config, &load).map_err(refused)?;
                        let file = std::path::Path::new(&inputs.path_file).file_name().map(|f| f.to_string_lossy());
                        let label = format!("{} · {label}", file.unwrap_or_default());
                        let recorded = judged_run(RunKind::Path, &label, &mut again, entry, &rows, &verdicts, &tr);
                        let recorded = Run { off_path: load.path_error_series.clone(), ..recorded };
                        Report::Path(
                            PathRun {
                                points,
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
    fn name_parts(&mut self, names: [&str; PARTS.len()]) {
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

    fn header(&self, keys: &[&str]) -> Vec<String> {
        keys.iter().map(|key| self.tr.tr(key).to_string()).collect()
    }

    /// "X axis · Highest velocity [m/s]" for `axis.x.max_velocity_m_s`, as the parameter panel names it.
    fn param_label(&self, path: &str) -> String {
        match path.rsplit_once('.') {
            Some(("effects", leaf)) => self.tr.tr(&format!("effect-{leaf}")).to_string(),
            Some((table, leaf)) => format!(
                "{} · {}",
                self.tr.tr(&format!("group-{}", table.replace('.', "-"))),
                self.tr.tr(&format!("param-{leaf}"))
            ),
            None => path.to_string(),
        }
    }

    /// "Figure" and the name of every motor: the header of a table with one row per figure.
    fn per_motor(&self) -> Vec<String> {
        [
            self.header(&["ui-analysis-figure"]),
            self.session.motors.iter().map(|m| self.tr.tr(m.key).to_string()).collect(),
        ]
        .concat()
    }

    fn result(&self, ok: bool) -> String {
        self.tr.tr(if ok { "ui-analysis-ok" } else { "ui-analysis-fail" }).to_string()
    }

    /// A run as tables, each narrow enough for the panel: the figures of the machine, one per row; the load
    /// on the motors, one row per figure and one column per motor; one row per check with its value, its
    /// limit and the result; and where there are error bands, a fourth with the lowest and the highest
    /// value of every check, its worst-case result (also of a check that only a bound brings up) and the
    /// share of the runs it passed, in percent. A figure
    /// the machine does not report is left out. `deviation` is that of a path, which has no cycle time and no dwell.
    fn load_tables(
        &self,
        kind: Analysis,
        load: &CycleLoad,
        verdicts: &[Verdict],
        bands: Option<&[Band]>,
        marks: Option<&CycleMarks>,
        deviation: Option<f64>,
    ) -> Vec<Table> {
        let tr = |key: &str| self.tr.tr(key).to_string();
        let path = deviation.is_some();
        // The lives read the ratings of the parts the config names, as the verdicts do.
        let of = self.computed_for[kind as usize].as_ref();
        let resolved = of.and_then(|of| of.resolved.as_ref());
        let life = resolved.and_then(|cfg| guide_life_km(cfg, load));
        // In the order of `CYCLE_KEYS`; lengths in mm, angles in mrad (where the tool has axes in rad: else all 0).
        let turns = load.path_angle_error_peak > 0.0 || load.dwell_angle_error_peak > 0.0;
        let figures = [
            (!path).then_some(load.duration),
            path.then_some(load.duration),
            deviation.map(|d| d * 1e3),
            Some(load.path_error_peak * 1e3),
            path.then_some(load.tracking_error_peak * 1e3),
            (!path).then_some(load.dwell_error_peak * 1e3),
            turns.then_some(load.path_angle_error_peak * 1e3),
            (turns && path).then_some(load.tracking_angle_error_peak * 1e3),
            (turns && !path).then_some(load.dwell_angle_error_peak * 1e3),
            load.belt_tension.map(|(lowest, _)| lowest),
            load.belt_slack_time,
            load.radial_load_peak,
            load.guide_load.map(|(peak, _)| peak),
            life,
            resolved.and_then(|cfg| guide_life_h(cfg, load)),
        ];
        let mut summary = vec![self.header(&["ui-analysis-figure", "ui-analysis-value"])];
        // Guides the model puts no load across have no load or life worked out: "–" and why, not "0" and "inf".
        let unloaded = !load.guides.is_empty() && load.guide_load.is_none();
        let guides = ["ui-analysis-guide-load", "ui-analysis-guide-life", "ui-analysis-guide-life-h"];
        let cap = sim_components::marks::LIFE_CAP_H;
        summary.extend(CYCLE_KEYS.iter().zip(figures).filter_map(|(key, value)| {
            let cell = match value {
                Some(hours) if *key == "ui-analysis-guide-life-h" && hours > cap => format!("> {cap:e}"),
                Some(value) => short(value),
                None if unloaded && guides.contains(key) => off_cell(&tr("not-judged-no-guide-load")),
                None => return None,
            };
            Some(vec![tr(key), cell])
        }));
        // In the order of `MOTOR_KEYS`.
        let values = |m: &MotorLoad| {
            [
                m.peak_torque,
                m.rms_torque,
                m.cubic_mean_torque,
                m.winding_rise,
                m.energy_in,
                m.energy_regenerated,
                m.resistor_energy,
                m.resistor_energy / load.duration,
                m.peak_dc_link_voltage,
                m.mains_energy,
                m.housing_rise,
                m.drive_overload,
            ]
        };
        // A figure whose effect is off reads 0 without being worked out: "–", the switch it needs on hover (`OFF_CELL`).
        let cfg = of.map_or(&*self.config, |of| &of.config);
        let on = |effect: &str| cfg.bool(&format!("effects.{effect}")).unwrap_or(false);
        let needs = |effects: &[&str]| {
            effects
                .iter()
                .find(|e| !on(e))
                .map(|e| off_cell(&self.tr.tr_arg("ui-analysis-effect-off", tr(&format!("effect-{e}")).as_str())))
        };
        // In the order of `MOTOR_KEYS`: the switches each figure needs.
        let switches: [&[&str]; 12] = [
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &["dc_link"],
            &["dc_link"],
            &["dc_link"],
            &["dc_link", "regenerative_supply"],
            &["motor_thermal_nodes"],
            &["drive_overload"],
        ];
        let mut motors = vec![self.per_motor()];
        for (i, key) in MOTOR_KEYS.iter().enumerate() {
            let cell = |m: &MotorLoad| needs(switches[i]).unwrap_or_else(|| short(values(m)[i]));
            motors.push([vec![tr(key)], load.motors.iter().map(cell).collect()].concat());
        }
        // In the order of `LIFE_KEYS`; a row only where some motor has the figure.
        let lives = |m: &MotorLoad| -> [Option<f64>; 5] {
            let Some(cfg) = resolved else { return [None; 5] };
            [
                pulley_bearing_life_h(cfg, m),
                gearbox_life_h(cfg, m),
                gearbox_gearing_life_h(cfg, m),
                motor_bearing_life_h(cfg, m),
                belt_tooth_utilisation(cfg, m).ok().flatten(),
            ]
        };
        for (i, key) in LIFE_KEYS.iter().enumerate() {
            let row: Vec<Option<f64>> = load.motors.iter().map(|m| lives(m)[i]).collect();
            if row.iter().any(Option::is_some) {
                let missing = || off_cell(&tr("ui-analysis-no-rating"));
                motors.push([vec![tr(key)], row.into_iter().map(|v| v.map_or_else(missing, short)).collect()].concat());
            }
        }
        let motor = |k: usize| tr(self.session.motors[k].key);
        let named = |v: &Verdict| vec![tr(&self.check_key(v.check, v.motor)), v.motor.map_or(String::new(), motor)];
        let mut checks = vec![self.header(&VERDICT_KEYS)];
        checks.extend(verdicts.iter().enumerate().map(|(i, v)| {
            let (mut value, limit) = short_pair(v.value, v.limit, v.ok);
            if sim_components::marks::life_above_cap(v) {
                value = format!("> {:e}", sim_components::marks::LIFE_CAP_H);
            }
            let notes = marks.and_then(|m| m.notes.get(i)).map_or(&[][..], Vec::as_slice);
            let within = notes.contains(&sim_components::marks::Note::FailsWithinBounds);
            let undecided = v.ok && notes.contains(&sim_components::marks::Note::WithinNumericalError);
            let result = if within {
                tr("ui-analysis-ok-fails-within-bounds")
            } else if undecided {
                tr("report-undecided")
            } else {
                self.result(v.ok)
            };
            let source = marks.and_then(|m| m.sources.get(i)).map_or(String::new(), |s| tr(&s.key()));
            let notes = notes.iter().map(|n| n.text(&self.tr)).collect::<Vec<_>>().join("; ");
            [named(v), vec![value, limit, result, source, notes]].concat()
        }));
        // The checks the config asks for that were not judged: no value, no limit, and why.
        for n in marks.map_or(&[][..], |m| m.not_judged.as_slice()) {
            let row = [tr(&self.check_key(n.check, n.motor)), n.motor.map_or(String::new(), motor)];
            checks.push(
                [row.to_vec(), vec![String::new(), String::new(), n.text(&self.tr), String::new(), String::new()]]
                    .concat(),
            );
        }
        for (i, line) in marks.map_or(&[][..], |m| m.left_out.as_slice()).iter().enumerate() {
            summary.push(vec![if i == 0 { tr("left-out-title") } else { String::new() }, line.clone()]);
        }
        let mut tables = vec![summary, motors, checks];
        if let Some(bands) = bands {
            let mut banded = vec![self.header(&BAND_KEYS)];
            banded.extend(bands.iter().map(|b| {
                // A limit with bounds of its own shows its range: the worst case may fail on it.
                let limit = if b.limit_low == b.limit_high {
                    short(b.limit_low)
                } else {
                    format!("{} … {}", short(b.limit_low), short(b.limit_high))
                };
                [
                    named(&b.verdict),
                    vec![short(b.low), short(b.high), self.result(b.ok), short(100.0 * b.share_shown(4)), limit],
                ]
                .concat()
            }));
            tables.push(banded);
        }
        tables
    }

    /// The analysed cycle as the tables of `load_tables`. Empty until a cycle was analysed.
    pub fn cycle_tables(&self) -> Vec<Table> {
        let Some((load, verdicts, _)) = &self.cycle_report else { return Vec::new() };
        self.load_tables(Analysis::Cycle, load, verdicts, self.bands.as_deref(), self.cycle_marks.as_ref(), None)
    }

    /// How far the numerics may have every figure and check of the analysed cycle wrong, where that was asked for: its
    /// value, the error in the same unit and the order it closed in with.
    pub fn numerics_table(&self) -> Option<Table> {
        let study = self.cycle_marks.as_ref()?.numerics.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let linear = |k: Option<usize>| k.is_some_and(|k| self.session.motor_linear.get(k).copied().unwrap_or(false));
        let motor = |k: Option<usize>| k.map_or(String::new(), |k| tr(self.session.motors[k].key));
        let row = |name: String, k: Option<usize>, value: f64, n: &sim_components::numerics::Numerical| {
            let order = n.order.map_or("–".into(), |p| format!("{p:.1}"));
            vec![name, motor(k), short(value), format!("± {:.1e}", n.error), order]
        };
        let figures = study
            .figures
            .iter()
            .map(|f| row(format!("{} [{}]", tr(&f.key()), f.unit(linear(f.motor))), f.motor, f.value, &f.numerical));
        let checks = study.checks.iter().map(|(v, n)| row(tr(&self.check_key(v.check, v.motor)), v.motor, v.value, n));
        Some([self.header(&NUMERICS_KEYS)].into_iter().chain(figures).chain(checks).collect())
    }

    /// The worst corners of the bounds, where the cycle was analysed with that search: per check and motor the worst
    /// value found, its limit there and the result, and which bounded values are at their high and which at their
    /// low bound (their config paths, separated by commas).
    pub fn worst_table(&self) -> Option<Table> {
        let (worst, paths) = self.worst.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut rows = vec![self.header(&WORST_KEYS)];
        for w in worst {
            let v = &w.verdict;
            let at = |high: bool| {
                paths
                    .iter()
                    .zip(&w.high)
                    .filter(|(_, h)| **h == Some(high))
                    .map(|(path, _)| path.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            let motor = v.motor.map_or(String::new(), |k| tr(self.session.motors[k].key));
            let (value, limit) = short_pair(v.value, v.limit, v.ok);
            rows.push(vec![
                tr(&self.check_key(v.check, v.motor)),
                motor,
                value,
                limit,
                self.result(v.ok),
                at(true),
                at(false),
            ]);
        }
        Some(rows)
    }

    /// The label key of a check (`report::check_key`): the motor's kind decides its unit; without a motor the first one's.
    pub fn check_key(&self, check: &str, motor: Option<usize>) -> String {
        let linear = self.session.motor_linear.get(motor.unwrap_or(0)).copied().unwrap_or(false);
        sim_components::report::check_key(check, linear)
    }

    /// The motors of the search as ranked: passing ones first, cheapest first. Per motor its gearbox and axis (empty:
    /// the config's own), the mass of motor and gearbox, the installed mass that stands in for the price
    /// (`Candidate::cost`), result, and the check nearest to its limit with value over limit, or why the cycle was
    /// not run. An axis ruled out by its catalogue numbers has a row without motor. No more columns than the panel is
    /// wide: the cycle analysis has the rest.
    pub fn search_table(&self) -> Option<Table> {
        let (found, _) = self.candidates.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut table = vec![self.header(&SEARCH_KEYS)];
        for c in found {
            let reason = format!("ui-search-{}", c.refused);
            let (check, share) = match (c.tightest(), &c.result) {
                (Some((check, share)), _) => (tr(&self.check_key(check, None)), short(share)),
                (None, Some(_)) => (String::new(), String::new()),
                (None, None) => (tr(if self.tr.has(&reason) { &reason } else { "ui-search-refused" }), String::new()),
            };
            let mass = |kg: f64| if kg.is_finite() { short(kg) } else { String::new() };
            table.push(vec![
                c.article.to_string(),
                c.gearbox.clone(),
                c.axis.clone(),
                mass(c.mass),
                mass(c.cost),
                match c.figures.as_ref().and_then(|f| f.unslowed_s.map(|full| (f.cycle_s, full))) {
                    Some((time, full)) => {
                        let times = format!("{} / {}", short(time), short(full));
                        format!("{}, {}", self.result(c.passes()), self.tr.tr_arg("ui-search-slowed", &times))
                    }
                    None => self.result(c.passes()),
                },
                check,
                share,
                // What the row's figures rest on that the catalogue does not print (`Figures::estimated`).
                c.figures
                    .iter()
                    .flat_map(|f| &f.estimated)
                    .map(|e| tr(&format!("estimate-{e}")))
                    .collect::<Vec<_>>()
                    .join(", "),
            ]);
        }
        Some(table)
    }

    /// The path that was run as the three tables of `load_tables`. Empty until a path was run.
    pub fn path_tables(&self) -> Vec<Table> {
        let Some(run) = &self.path_run else { return Vec::new() };
        self.load_tables(Analysis::Path, &run.load, &run.verdicts, None, None, Some(run.deviation))
    }

    /// The planned path for a plot, with the labels of its two directions: the second axis over the first,
    /// or on a machine with one axis its position over the time.
    pub fn path_plot(&self) -> Option<(String, String, Vec<[f64; 2]>)> {
        let run = self.path_run.as_ref()?;
        let axis = |i: usize| format!("{} [{}]", self.tr.tr(self.session.axes[i].key), self.session.axes[i].unit);
        Some(match self.session.axes.len() {
            1 => (
                self.tr.tr("ui-time").to_string(),
                axis(0),
                run.points.iter().map(|(time, pose)| [*time, pose[0]]).collect(),
            ),
            _ => (axis(0), axis(1), run.points.iter().map(|(_, pose)| [pose[0], pose[1]]).collect()),
        })
    }

    /// The replayed trace as two tables: per motor how far the simulation is from the trace (torque and
    /// following error, RMS and peak of the difference), and per axis and fitted value what the config has,
    /// what the trace says and the standard error of that. Empty until a trace was replayed.
    pub fn trace_tables(&self) -> Vec<Table> {
        let Some(fit) = &self.trace_fit else { return Vec::new() };
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut replayed = vec![self.per_motor()];
        for (i, key) in TRACE_KEYS.iter().enumerate() {
            replayed.push([vec![tr(key)], fit.differences.iter().map(|d| short(d[i])).collect()].concat());
        }
        let mut fitted = vec![self.header(&FIT_KEYS)];
        for (axis, fit) in self.session.axes.iter().zip(&fit.fits) {
            let Some(fit) = fit else { continue };
            let (values, details) = if axis.unit == "rad" {
                (FIT_QUANTITIES_TURNING, FIT_DETAIL_KEYS_TURNING)
            } else {
                (FIT_QUANTITIES, FIT_DETAIL_KEYS)
            };
            for (q, key) in values.iter().enumerate() {
                fitted.push(vec![
                    format!("{} · {}", tr(axis.key), tr(key)),
                    short(fit.config[q]),
                    short(fit.fitted[q]),
                    short(fit.error[q]),
                ]);
            }
            // The friction beyond its sliding level, where the trace tells it (`identify::friction_details`).
            for d in &fit.details {
                let q = sim_components::identify::FRICTION_DETAILS.iter().position(|q| *q == d.quantity);
                fitted.push(vec![
                    format!("{} · {}", tr(axis.key), q.map_or(String::new(), |q| tr(details[q]))),
                    short(d.config),
                    short(d.fitted),
                    short(d.error),
                ]);
            }
        }
        // In the motors' coordinates: the payload's factor (or its step), then per motor, then per link by its name.
        for v in fit.joints.iter().flatten().flat_map(|j| &j.values) {
            let of = match self.session.motors.iter().find(|m| m.id == v.of) {
                Some(m) => tr(m.key),
                None if v.of == "payload" => tr("ui-trace-payload"),
                None => v.of.clone(),
            };
            fitted.push(vec![
                format!("{of} · {}", tr(&joint_label(v.quantity))),
                short(v.config),
                short(v.fitted),
                short(v.error),
            ]);
        }
        for (time, error) in fit.joints.iter().flatten().flat_map(|j| j.payload_steps.iter().copied()) {
            fitted.push(vec![tr("ui-trace-payload-step"), String::new(), short(time), short(error)]);
        }
        if let Some(Ok(s)) = &fit.stiffness {
            fitted.push(vec![tr("ui-trace-stiffness-factor"), short(1.0), short(s.factor), short(s.error)]);
        }
        let mut identified = vec![self.header(&IDENTIFY_KEYS)];
        for (motor, found) in self.session.motors.iter().zip(&fit.identified) {
            let named = |name: &str| (tr(motor.key), tr(&format!("identify-{name}")));
            for (name, e) in found.estimates() {
                let (low, high) = e.interval();
                let (motor, quantity) = named(name);
                identified.push(vec![
                    motor,
                    quantity,
                    short(e.value),
                    short(e.error),
                    format!("{} … {}", short(low), short(high)),
                ]);
            }
            for (name, value) in found.qualities() {
                let (motor, quantity) = named(name);
                identified.push(vec![motor, quantity, short(value), String::new(), String::new()]);
            }
        }
        vec![replayed, fitted, identified]
    }

    /// What the fit says to change in the config, one line per value, and which axis it could not fit.
    pub fn trace_advice(&self) -> Vec<String> {
        let Some(fit) = &self.trace_fit else { return Vec::new() };
        let mut lines: Vec<(&str, String)> = self
            .session
            .axes
            .iter()
            .zip(&fit.fits)
            .flat_map(|(axis, fit)| match fit {
                Some(fit) => fit.advice(axis.id).to_vec(),
                None => vec![("fit-axis-skipped", axis.id.to_string())],
            })
            .collect();
        match &fit.joints {
            Some(Some(joints)) => lines.extend(joints.advice()),
            Some(None) => lines.push(("fit-joints-skipped", String::new())),
            None => {}
        }
        match &fit.stiffness {
            Some(Ok(s)) => lines.push(s.advice()),
            Some(Err(e)) => lines.push((e.key, e.detail.clone())),
            None => {}
        }
        lines.into_iter().map(|(key, detail)| self.tr.tr_arg(key, &detail)).collect()
    }

    /// Measured against simulated, per quantity of `OVERLAY_KEYS` (torque, speed, following error at the motor)
    /// and per motor: (time, measured value) and (time, simulated value). Empty until a trace was replayed.
    /// Worked out once, when the trace arrives: a frame used to copy the whole trace for it.
    pub fn overlay(&self) -> &Overlay {
        &self.overlay
    }

    /// Writes the overlay as `sim-cli replay --out` does, in the background; the message comes with `poll`.
    pub fn export_overlay(&mut self, path: &std::path::Path) {
        let Some(fit) = &self.trace_fit else { return };
        let ids: Vec<&str> = self.session.motors.iter().map(|m| m.id).collect();
        let text = numbers::csv(overlay_csv(&ids, &fit.measured, &fit.simulated), self.units.comma);
        let path = path.to_path_buf();
        self.write_in_background(move || match sim_core::files::write_atomic(&path, text) {
            Ok(()) => Ok(("ui-overlay-exported", path.display().to_string())),
            Err(e) => Err(("ui-export-failed", format!("{}: {e}", path.display()))),
        });
    }

    /// The operating points of the analysed cycle, as `sim-cli analyze --points` writes them, motor after motor:
    /// how many there are, and the header with the rows in `rows`. `None` until a cycle was analysed.
    pub fn points_table(&self, rows: std::ops::Range<usize>) -> Option<(usize, Table)> {
        let (load, _, _) = self.cycle_report.as_ref()?;
        // A motor of the other kind than the header's gets its own units in its name cell.
        let header_linear = self.motors_linear();
        let all = self
            .session
            .motors
            .iter()
            .zip(&load.motors)
            .enumerate()
            .flat_map(|(k, (motor, m))| m.points.iter().map(move |p| (k, motor, p)));
        let shown = all.clone().skip(rows.start).take(rows.len()).map(|(k, motor, (speed, torque))| {
            let mut name = self.tr.tr(motor.key).to_string();
            if self.motor_is_linear(k) != header_linear {
                name = format!("{name} [{}; {}]", self.motor_speed_label(k), self.motor_torque_label(k));
            }
            vec![name, short(*speed * self.motor_speed_scale(k)), short(*torque)]
        });
        let mut header = self.header(&POINTS_KEYS);
        (header[1], header[2]) = (self.speed_label(), self.torque_label());
        Some((all.count(), [vec![header], shown.collect()].concat()))
    }

    /// The label of the motor speed's axis in the unit chosen; m/s where every motor is linear.
    pub fn speed_label(&self) -> String {
        self.speed_label_of(self.motors_linear())
    }

    /// The label of the motor torque's axis: a force in N where every motor is linear.
    pub fn torque_label(&self) -> String {
        self.torque_label_of(self.motors_linear())
    }

    /// The speed axis label of a linear (m/s) or a rotary (rad/s or rpm) motor.
    fn speed_label_of(&self, linear: bool) -> String {
        let key = match () {
            _ if linear => "ui-points-speed-linear",
            _ if self.units.rpm => "ui-points-speed-rpm",
            _ => "ui-points-speed",
        };
        self.tr.tr(key).to_string()
    }

    fn torque_label_of(&self, linear: bool) -> String {
        self.tr.tr(if linear { "ui-points-torque-linear" } else { "ui-points-torque" }).to_string()
    }

    /// Whether motor `k` is linear (`Machine::motor_linear`).
    pub fn motor_is_linear(&self, k: usize) -> bool {
        self.session.motor_linear.get(k).copied().unwrap_or(false)
    }

    /// The speed axis label of motor `k`'s chart: a machine with rotary and linear motors has each on its own unit.
    pub fn motor_speed_label(&self, k: usize) -> String {
        self.speed_label_of(self.motor_is_linear(k))
    }

    /// The torque axis label of motor `k`'s chart.
    pub fn motor_torque_label(&self, k: usize) -> String {
        self.torque_label_of(self.motor_is_linear(k))
    }

    /// Whether every motor of the machine is linear (`Machine::motor_linear`): speeds in m/s, forces in N.
    pub fn motors_linear(&self) -> bool {
        !self.session.motor_linear.is_empty() && self.session.motor_linear.iter().all(|l| *l)
    }

    /// The factor of motor `k`'s speeds: 1 for a linear motor (m/s), else the unit chosen.
    pub fn motor_speed_scale(&self, k: usize) -> f64 {
        if self.motor_is_linear(k) { 1.0 } else { self.units.scale("rad/s").0 }
    }

    /// The operating points per motor as (speed, torque), and the torque-speed curves (`Curves`): of the analysed
    /// cycle (`Analysis::Cycle`) or of the path that was run (`Analysis::Path`). `None` until there is one.
    pub fn points_plot(&self, kind: Analysis) -> Option<(Vec<Vec<[f64; 2]>>, Curves)> {
        let (load, curves) = match kind {
            Analysis::Path => self.path_run.as_ref().map(|run| (&run.load, &run.curves))?,
            _ => self.cycle_report.as_ref().map(|(load, _, curves)| (load, curves))?,
        };
        // Speeds in the unit chosen (`units`).
        let points = load
            .motors
            .iter()
            .enumerate()
            .map(|(k, m)| {
                let rpm = self.motor_speed_scale(k);
                m.points.iter().map(|(speed, torque)| [*speed * rpm, *torque]).collect()
            })
            .collect();
        let curves = curves
            .iter()
            .enumerate()
            .map(|(k, chart)| crate::runs::scaled_speeds(chart, self.motor_speed_scale(k)))
            .collect();
        Some((points, curves))
    }

    /// The parts of each motor's torque over the scopes' time window: per motor its name with the unit, and per
    /// part of `TORQUE_PARTS` and then the torque itself the label and the points (time, torque). Empty for a machine
    /// that does not report the parts.
    pub fn breakdown_lines(&self) -> Vec<(String, Vec<(String, Vec<[f64; 2]>)>)> {
        let signals = &self.session.signals;
        let lines = |motor: &sim_core::MotorInfo| -> Option<(String, Vec<(String, Vec<[f64; 2]>)>)> {
            let ids = TORQUE_PARTS
                .iter()
                .map(|part| format!("motor.{}.torque_{part}", motor.id))
                .chain([format!("motor.{}.torque", motor.id)]);
            let places: Vec<usize> = ids.map(|id| signals.iter().position(|s| s.id == id)).collect::<Option<_>>()?;
            let title = format!("{} [{}]", self.tr.tr(motor.key), signals[places[4]].unit);
            Some((
                title,
                places
                    .iter()
                    .zip(BREAKDOWN_KEYS)
                    .map(|(&i, key)| (self.tr.tr(key).to_string(), self.trace(i).points.clone()))
                    .collect(),
            ))
        };
        self.session.motors.iter().filter_map(lines).collect()
    }

    /// The parts of each motor's torque over the analysed cycle: one row per part and one for the torque itself, per
    /// motor its peak and its RMS in N m. `None` until a cycle was analysed, and for a machine that does not report the
    /// parts.
    pub fn breakdown_table(&self) -> Option<Table> {
        let (load, _, _) = self.cycle_report.as_ref()?;
        let parts: Vec<[(f64, f64); 4]> = load.motors.iter().map(|m| m.torque_parts).collect::<Option<_>>()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut header = vec![tr("ui-effects-part")];
        for motor in &self.session.motors {
            header.extend(["ui-effects-peak", "ui-effects-rms"].map(|key| format!("{} · {}", tr(motor.key), tr(key))));
        }
        let mut table = vec![header];
        for (i, key) in BREAKDOWN_KEYS.iter().enumerate() {
            let cells = load.motors.iter().zip(&parts).flat_map(|(m, p)| {
                let (peak, rms) = p.get(i).copied().unwrap_or((m.peak_torque, m.rms_torque));
                [short(peak), short(rms)]
            });
            table.push([vec![tr(key)], cells.collect()].concat());
        }
        Some(table)
    }

    /// Where the energy drawn from the supply over the analysed cycle went: the supply, every row of the budget that
    /// is not exactly zero (an effect that is off), and what is not accounted for; in J and in percent of the supply.
    /// `None` until a cycle was analysed, and for a machine that does not report its losses.
    pub fn budget_table(&self) -> Option<Table> {
        let budget = self.cycle_report.as_ref()?.0.budget.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let line = |label: String, energy: f64| vec![label, short(energy), short(100.0 * energy / budget.supply)];
        let mut table = vec![
            self.header(&["ui-effects-item", "ui-effects-energy", "ui-effects-share"]),
            line(tr("budget-supply"), budget.supply),
        ];
        table.extend(
            budget
                .rows
                .iter()
                .filter(|r| r.energy != 0.0)
                .map(|r| line(format!("{} · {}", tr(&r.owner_key), tr(&r.quantity_key)), r.energy)),
        );
        table.push(line(tr("budget-unaccounted"), budget.unaccounted()));
        Some(table)
    }

    /// The energy budget of the analysed cycle as a flow diagram, in three columns of (label, energy in J), every
    /// energy above zero. The first holds the supply and every store that gave energy back over the cycle (a row of the
    /// budget below zero); the second what the electrical side lost or stored (the rows `EnergyBudget::
    /// electrical_unaccounted` counts, and what that leaves), and last the shaft work, with what the machine's stores
    /// gave back; the third what the machine lost or stored, and what its own balance leaves. So the first column adds
    /// up to the second, the second's last to the third, and the second and third less what the first has beyond the
    /// supply are the supply, as the budget's rows and what it leaves unaccounted are. Rows that are exactly zero (an
    /// effect that is off) are left out, as in `budget_table`. `None` where that has nothing.
    pub fn budget_flows(&self) -> Option<[Vec<(String, f64)>; 3]> {
        let budget = self.cycle_report.as_ref()?.0.budget.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let electrical = |id: &str| {
            id.starts_with("copper.")
                || id.starts_with("emf.")
                || matches!(id, "resistor" | "discharge" | "mains" | "line_module" | "windings" | "capacitors")
        };
        let unaccounted = |energy: f64| (tr("budget-unaccounted"), energy);
        let stage = |side: bool, rest: f64| -> Vec<(String, f64)> {
            let rows = budget.rows.iter().filter(|r| r.energy != 0.0 && electrical(&r.id) == side);
            rows.map(|r| (format!("{} · {}", tr(&r.owner_key), tr(&r.quantity_key)), r.energy))
                .chain([unaccounted(rest)])
                .collect()
        };
        let electrical_rest = budget.electrical_unaccounted();
        let (supplied, machine) = (stage(true, electrical_rest), stage(false, budget.unaccounted() - electrical_rest));
        let given_back = |items: &[(String, f64)]| {
            items.iter().filter(|(_, e)| *e < 0.0).map(|(label, e)| (label.clone(), -e)).collect::<Vec<_>>()
        };
        let taken = |items: &[(String, f64)]| items.iter().filter(|(_, e)| *e > 0.0).cloned().collect::<Vec<_>>();
        let back: f64 = given_back(&machine).iter().map(|(_, e)| e).sum();
        let first = [vec![(tr("budget-supply"), budget.supply)], given_back(&supplied), given_back(&machine)].concat();
        let second = [taken(&supplied), vec![(tr("ui-effects-shaft-work"), budget.shaft_work + back)]].concat();
        Some([first, second, taken(&machine)])
    }

    /// A horizontal slice through what the machine can reach, at the height `inputs.workspace_z` (the middle of the
    /// third axis's range where it is `None`, and within that range), for the workspace map: per node of a grid the
    /// condition number of the kinematics there (`Machine::condition`). The grid spans the first two axes' ranges and
    /// half of their width beyond each end, so that the reach shows where it goes past the travel range. `None` for a
    /// machine with fewer than three axes or no condition to tell, and for a config it does not build.
    /// Worked out once per config, height and grid: 3721 nodes each frame cost the path tab its frame rate.
    pub fn workspace_slice(&self, n: usize) -> Option<Arc<WorkspaceSlice>> {
        let (z, version) = (self.inputs.workspace_z, self.config.version());
        let work = move |entry: &'static MachineEntry, config: Config| {
            crate::insight::build(entry, &config).ok().and_then(|m| workspace_of(entry, &config, m.as_ref(), z, n))
        };
        let mut cache = self.cache();
        let slice = cache.workspace.get((version, z.map(f64::to_bits), n), || {
            let work = self.with_config_of(work);
            move || work().map(Arc::new)
        });
        slice.cloned().flatten()
    }

    /// All the places the machine can take its tool to, as a body in the scene (`reach`), once per config. `None` until it is
    /// worked out, `Some(None)` for a machine that tells no place or only turns its tool.
    pub fn reach(&self) -> Option<Option<Arc<sim_components::reach::Reach>>> {
        let mut cache = self.cache();
        let body = cache.reach.get(self.config.version(), || {
            let work = |entry: &'static MachineEntry, config: Config| {
                sim_components::reach::reach(entry, &config).ok().flatten().map(Arc::new)
            };
            self.with_config_of(work)
        });
        body.cloned()
    }

    /// Per friction contact of the machine its curve of steady sliding and where it is now (see `FrictionView`). The
    /// curve runs over the axis's speed limit both ways, with its points closer together near standstill, where the
    /// Stribeck drop is. Empty for a machine that tells no contacts, or a config it does not build.
    pub fn friction_views(&self) -> Vec<FrictionView> {
        let Some(drives) = self.drives() else { return Vec::new() };
        self.with_machine(|machine| self.friction_of(machine, &drives.max_speed)).unwrap_or_default()
    }

    /// The catalogue parts the config names (`catalog::parts_list`), once per config. Empty for one that names none or
    /// does not build.
    pub fn parts(&self) -> Vec<sim_components::catalog::Part> {
        let list = |entry: &'static MachineEntry, config: Config| {
            let resolved = sim_components::catalog::resolve(entry, &config)?;
            sim_components::catalog::parts_list(entry, &config, &resolved)
        };
        let mut cache = self.cache();
        let parts = cache.parts.get(self.config.version(), || {
            let list = self.with_config_of(list);
            move || list().unwrap_or_default()
        });
        parts.cloned().unwrap_or_default()
    }

    /// The drive settings with the SINAMICS parameter of each (`sim_components::parameters`), once per config; of the
    /// drive's own family where the inputs name none. `None` while they are worked out.
    pub fn drive_parameters(&self) -> Option<Result<Vec<DriveParameter>, Message>> {
        let family = self.inputs.family;
        let list = move |entry: &'static MachineEntry, config: Config| {
            sim_components::parameters::list(entry, &config, family)
                .map_err(|e| (e.message().0, e.message().1.to_string()))
        };
        let mut cache = self.cache();
        cache.parameters.get((self.config.version(), family), || self.with_config_of(list)).cloned()
    }

    /// What the motors' drives give, once per config: the simulation is built for it, which takes longer than a frame.
    /// `None` for a config that does not start.
    fn drives(&self) -> Option<Arc<Drives>> {
        let of = |entry: &'static MachineEntry, config: Config| {
            let sim = Sim::new(entry, &config).ok()?;
            let motors = 0..sim.machine.motors().len();
            Some(Arc::new(Drives {
                max_speed: motors.map(|k| sim.control.drive_params_of(k).max_speed).collect(),
                limits: sim_components::ability::limits(&sim),
            }))
        };
        let mut cache = self.cache();
        cache.drives.get(self.config.version(), || self.with_config_of(of)).cloned().flatten()
    }

    /// What the motors can do at the tool where it is at `time` (the newest sample at `None`): the tool's point in the
    /// scene and the body around it (`ability::body`). `None` for a machine that has none there. Worked out anew where
    /// the pose has moved by a thousandth (of a metre or a radian).
    pub fn ability(&self, time: Option<f64>, quantity: sim_components::ability::Quantity) -> Option<Arc<Ability>> {
        let last = self.history.len().checked_sub(1)?;
        let row = self.history.get(time.map_or(last, |t| self.history.first_at(t).min(last)))?;
        let at = |id: &str| self.session.signals.iter().position(|s| s.id == format!("axis.{id}.position"));
        let pose: Vec<f64> = self.session.axes.iter().map(|a| Some(row[at(a.id)?])).collect::<Option<_>>()?;
        let drives = self.drives()?;
        {
            let cache = self.cache();
            if let Some((of, by, kept, body)) = &cache.ability
                && *of == quantity
                && Arc::ptr_eq(by, &drives)
                && kept.len() == pose.len()
                && kept.iter().zip(&pose).all(|(a, b)| (a - b).abs() < 1e-3)
            {
                return body.clone();
            }
        }
        let body = self.with_machine(|machine| {
            let body = sim_components::ability::body(machine, &pose, &drives.limits, quantity)?;
            Some(Arc::new((machine.scene_point(&pose)?, body)))
        });
        let body = body.flatten();
        self.cache().ability = Some((quantity, drives, pose, body.clone()));
        body
    }

    fn friction_of(&self, machine: &dyn Machine, motor_speed: &[f64]) -> Vec<FrictionView> {
        let tr = |key: &str| self.tr.tr(key).to_string();
        let views = machine.friction_contacts().into_iter().enumerate().map(|(i, contact)| {
            let get = |part: &str| self.latest(&format!("{}.friction_{part}", contact.id));
            let scale = get("load_scale").unwrap_or(1.0);
            // The machine's own limit where it has one (a joint: its motor's top speed over the gearbox), else the
            // contact's axis, else the fastest axis (a carriage on no axis of its own).
            let fastest = self.session.axes.iter().map(|a| a.max_vel).fold(0.0, f64::max);
            let top = machine.friction_speed_limit(i, motor_speed).unwrap_or_else(|| {
                self.session.axes.iter().find(|a| a.key == contact.owner_key).map_or(fastest, |a| a.max_vel)
            });
            let rotary = machine.friction_rotary(i);
            let (speed_unit, force_unit) = if rotary { ("rad/s", "N m") } else { ("m/s", "N") };
            let speeds = (1..=100)
                .rev()
                .map(|j| -top * (j as f64 / 100.0).powi(3))
                .chain((1..=100).map(|j| top * (j as f64 / 100.0).powi(3)));
            let mut points: [Vec<[f64; 2]>; 4] = Default::default();
            for v in speeds {
                let parts = machine.friction_curve(i, v, scale);
                points[0].push([v, parts.iter().sum()]);
                (0..3).for_each(|k| points[k + 1].push([v, parts[k]]));
            }
            let labels = [tr("ui-effects-total")].into_iter().chain(FRICTION_KEYS.map(tr));
            let split: Option<Vec<f64>> = ["coulomb", "viscous", "stiction"].iter().map(|part| get(part)).collect();
            let (speed, total) = (get("speed"), split.as_ref().map(|s| s.iter().sum::<f64>()));
            let mut table = vec![self.header(&["ui-effects-part", "ui-effects-now"])];
            let cell = |value: Option<f64>| value.map_or(String::new(), short);
            table.push(vec![format!("{} [{speed_unit}]", tr("quantity-friction-speed")), cell(speed)]);
            for (k, key) in FRICTION_KEYS.iter().enumerate() {
                table.push(vec![format!("{} [{force_unit}]", tr(key)), cell(split.as_ref().map(|s| s[k]))]);
            }
            let total_key = if rotary { "ui-effects-total-torque" } else { "ui-effects-total" };
            table.push(vec![format!("{} [{force_unit}]", tr(total_key)), cell(total)]);
            table.push(vec![tr("quantity-friction-load-scale"), cell(get("load_scale"))]);
            let mut curves = labels.zip(points);
            FrictionView {
                title: tr(contact.owner_key),
                curves: std::array::from_fn(|_| curves.next().unwrap()),
                now: speed.zip(total).map(|(v, f)| [v, f]),
                table,
                rotary,
            }
        });
        views.collect()
    }

    /// `f` of the machine as the config builds it, for what it tells the views; `None` for a config it does not build.
    /// The machine is built once per config, not once per view and frame; where a window waits, in the background, and
    /// the one from before answers meanwhile.
    pub fn with_machine<T>(&self, f: impl FnOnce(&dyn Machine) -> T) -> Option<T> {
        let mut cache = self.cache();
        let built = cache.machine.get(self.config.version(), || {
            self.with_config_of(|entry, config| crate::insight::build(entry, &config).ok())
        });
        built?.as_deref().map(f)
    }

    /// The ids of the machine's belt sections, for the path's quantities.
    fn belt_ids(&self) -> Vec<&'static str> {
        self.with_machine(belt_ids_of).unwrap_or_default()
    }

    /// The newest sample of a signal, by its id.
    fn latest(&self, id: &str) -> Option<f64> {
        Some(self.history.back()?[self.session.signals.iter().position(|s| s.id == id)?])
    }

    /// The points (time, value times `scale`) of a signal over the scopes' window, its peaks kept (`plot_line`).
    fn line_of(&self, id: &str, scale: f64) -> Vec<[f64; 2]> {
        let Some(i) = self.session.signals.iter().position(|s| s.id == id) else { return Vec::new() };
        self.trace(i).points.iter().map(|[t, v]| [*t, v * scale]).collect()
    }

    /// Gives the motors and the heated parts of a scene the rises the analysed cycle settles them at (`Part::warmth`), and
    /// every other part none; none at all without an analysis.
    pub fn settle(&self, scene: &mut Scene) {
        scene.parts.iter_mut().for_each(|p| p.warmth = None);
        let Some((load, ..)) = &self.cycle_report else { return };
        let mut warm = |id: &str, index: usize, rises: [f64; 2]| {
            if let Some(part) = scene.parts.iter_mut().filter(|p| p.id == id).nth(index) {
                part.warmth = Some(rises.map(|r| r as f32));
            }
        };
        for (k, m) in load.motors.iter().enumerate() {
            // Without the two thermal nodes the motor has one temperature.
            let housing = if m.housing_rise > 0.0 { m.housing_rise } else { m.winding_rise };
            warm(sim_core::scene::MOTOR_PART, k, [m.winding_rise, housing]);
        }
        for (part, rise) in &load.part_rises {
            warm(part.scene_part, part.scene_index, [*rise; 2]);
        }
    }

    /// The thermal view (see `ThermalView`). The windings are rated for `motor.rated_temperature_rise_k`, the parts
    /// for `thermal.<kind>_max_rise_k`; a part settles at its thermal resistance times its mean loss over the analysed
    /// cycle (`CycleLoad::part_rises`), a winding at `MotorLoad::winding_rise`. The share of the rating is that of the
    /// settled rise, which is what the verdicts judge (the rise now is a climb of many minutes); above 100 % it is
    /// marked.
    pub fn thermal_view(&self) -> ThermalView {
        let tr = |key: &str| self.tr.tr(key).to_string();
        let on = |effect: &str| self.config.bool(&format!("effects.{effect}")).unwrap_or(false);
        let load = self.cycle_report.as_ref().map(|r| &r.0);
        let kelvin = |key: &str, unit: &str| format!("{} [{unit}]", tr(key));
        let mut table = vec![vec![
            tr("ui-effects-component"),
            kelvin("ui-effects-now", "K"),
            kelvin("ui-effects-settles", "K"),
            kelvin("ui-effects-rated", "K"),
            kelvin("ui-effects-settled-of-rated", "%"),
        ]];
        let mut lines = Vec::new();
        let mut add = |name: String, id: String, settles: Option<f64>, rated: Option<f64>| {
            let now = self.latest(&id);
            let share = settles.zip(rated).map(|(settles, rated)| 100.0 * settles / rated);
            let mut row: Vec<String> = [name.clone()]
                .into_iter()
                .chain([now, settles, rated, share].map(|v| v.map_or(String::new(), short)))
                .collect();
            if share.is_some_and(|share| share > 100.0) {
                row[4] = format!("{} {}", row[4], tr("ui-effects-over-rating"));
            }
            table.push(row);
            lines.push((name, self.line_of(&id, 1.0)));
        };
        let winding_rated = self.config.positive("motor.rated_temperature_rise_k").ok();
        for (k, motor) in self.session.motors.iter().enumerate() {
            let settles = load.and_then(|l| l.motors.get(k)).map(|m| m.winding_rise);
            add(
                format!("{} · {}", tr(motor.key), tr("quantity-winding-temperature")),
                format!("motor.{}.winding_temperature", motor.id),
                settles,
                winding_rated,
            );
        }
        // The temperature feedback warms the parts too (`sim::heats`).
        let parts = on("part_heating") || on("thermal_feedback");
        if parts {
            for part in self.with_machine(|m| m.thermal_parts()).unwrap_or_default() {
                let key = |name: &str| format!("thermal.{}_{name}", part.kind);
                let settles =
                    load.and_then(|l| l.part_rises.iter().find(|(p, _)| p.id == part.id)).map(|(_, rise)| *rise);
                let name = format!("{} · {}", tr(part.owner_key), tr(&format!("quantity-{}-temperature", part.kind)));
                add(
                    name,
                    format!("{TEMPERATURE_PREFIX}{}", part.id),
                    settles,
                    self.config.positive(&key("max_rise_k")).ok(),
                );
            }
        }
        ThermalView { lines, table, off: !on("winding_heating") && !parts }
    }

    /// The belt view (see `BeltView`); `None` for a machine that tells no belt sections. Stretch in mm.
    pub fn belt_view(&self) -> Option<BeltView> {
        let sections = self.with_machine(|m| m.belt_sections())?;
        let pretension = sections.first()?.pretension;
        let rating = self.config.positive("ratings.belt_max_tension_n").ok();
        let tr = |key: &str| self.tr.tr(key).to_string();
        let unit = |key: &str, unit: &str| format!("{} [{unit}]", tr(key));
        let mut table = vec![vec![
            tr("ui-effects-section"),
            unit("ui-effects-tension", "N"),
            unit("ui-effects-pretension", "N"),
            unit("ui-effects-rating", "N"),
            unit("ui-effects-of-rated", "%"),
            unit("ui-effects-stretch", "mm"),
        ]];
        let (mut tension, mut stretch) = (Vec::new(), Vec::new());
        for section in &sections {
            let (pull, long) = (format!("{}.tension", section.id), format!("{}.stretch", section.id));
            let now = self.latest(&pull);
            let cells = [
                now,
                Some(section.pretension),
                rating,
                now.zip(rating).map(|(t, r)| 100.0 * t / r),
                self.latest(&long).map(|e| e * 1e3),
            ];
            table.push(
                [tr(section.owner_key)].into_iter().chain(cells.map(|v| v.map_or(String::new(), short))).collect(),
            );
            tension.push((tr(section.owner_key), self.line_of(&pull, 1.0)));
            stretch.push((tr(section.owner_key), self.line_of(&long, 1e3)));
        }
        let titles = [unit("ui-effects-tension", "N"), unit("ui-effects-stretch", "mm")];
        let scale = [
            format!("{} 0 N", tr("ui-effects-slack")),
            format!("{} {:.0} N", tr("ui-effects-double"), 2.0 * pretension),
        ];
        Some(BeltView { tension, stretch, pretension, rating, table, titles, scale })
    }

    /// The effect comparison (see `CompareView`) for the quantity `inputs.compare_quantity`; `None` before one was run,
    /// and for a quantity the comparison has no signal of.
    pub fn compare_view(&self) -> Option<CompareView> {
        let (effect, found) = self.comparison.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut scopes = scopes_for(&found.signals);
        scopes.retain(|s| s.quantity_key == self.inputs.compare_quantity);
        let chosen = scopes.iter().position(|s| s.unit == self.inputs.compare_unit).unwrap_or(0);
        let scope = scopes.into_iter().nth(chosen)?;
        let unit = |key: &str| format!("{} [{}]", tr(key), scope.unit);
        let mut table =
            vec![vec![tr("ui-effects-signal"), unit("ui-effects-difference-peak"), unit("ui-effects-difference-rms")]];
        let mut lines = Vec::new();
        for line in scope.lines.iter().filter(|l| !l.reference) {
            let i = line.signal;
            let points = |rows: &Vec<Vec<f64>>| plot_line(rows.len(), |n| [rows[n][0], rows[n][i]]);
            let name = tr(&found.signals[i].owner_key);
            let (peak, rms) = found.difference(i);
            table.push(vec![name.clone(), short(peak), short(rms)]);
            lines.push((name, points(&found.on), points(&found.off)));
        }
        Some(CompareView {
            effect: tr(&format!("effect-{effect}")),
            title: format!("{} [{}]", tr(&scope.quantity_key), scope.unit),
            lines,
            table,
        })
    }

    /// Per motor whose response left frequencies out, a line naming them (`sweep-left-out`).
    pub fn sweep_notes(&self) -> Vec<String> {
        let motors = self.session.motors.iter();
        motors
            .zip(&self.sweep_left_out)
            .filter_map(|(motor, hz)| {
                hz.as_ref().map(|hz| self.tr.tr_arg("sweep-left-out", &format!("{}: {hz}", self.tr.tr(motor.key))))
            })
            .collect()
    }

    /// One row per figure, one column per motor: the resonance of the load on the belt in each frequency
    /// response (`identify::resonance`), and its damping ratio. Empty where a response has no dip with both
    /// flanks. `None` until a sweep was run.
    pub fn sweep_table(&self) -> Option<Table> {
        let sweeps = self.sweeps.as_ref()?;
        let found: Vec<_> = sweeps.iter().map(|points| resonance(points)).collect();
        let cells = |value: fn(&sim_components::identify::Resonance) -> f64| {
            found.iter().map(move |r| r.as_ref().map_or(String::new(), |r| short(value(r))))
        };
        let rows = [
            (SWEEP_KEYS[0], cells(|r| r.frequency).collect::<Vec<_>>()),
            (SWEEP_KEYS[1], cells(|r| r.damping).collect()),
        ];
        Some(
            [
                vec![self.per_motor()],
                rows.into_iter().map(|(key, cells)| [vec![self.tr.tr(key).to_string()], cells].concat()).collect(),
            ]
            .concat(),
        )
    }

    /// The fit of a measured frequency response, as `sim-cli fit --sweep` writes it: resonance and damping of
    /// the config's own response and of the measured one, and the standard error of the frequency.
    pub fn sweep_fit_table(&self) -> Option<Table> {
        let (motor, fit) = self.sweep_fit.as_ref()?;
        let name = |key: &str| format!("{} · {}", self.tr.tr(self.session.motors[*motor].key), self.tr.tr(key));
        Some(vec![
            self.header(&FIT_KEYS),
            vec![
                name(SWEEP_KEYS[0]),
                short(fit.config.frequency),
                short(fit.fitted.frequency),
                short(fit.fitted.frequency_error),
            ],
            vec![name(SWEEP_KEYS[1]), short(fit.config.damping), short(fit.fitted.damping), String::new()],
        ])
    }

    /// What the fit of a measured frequency response says to change in the config.
    pub fn sweep_fit_advice(&self) -> Option<String> {
        let (key, detail) = self.sweep_fit.as_ref()?.1.advice();
        Some(self.tr.tr_arg(key, &detail))
    }

    /// The parameters the cycle depends on most, strongest first: the low and high value each was run
    /// with, and what that did to peak torque, RMS torque and cycle time, in percent.
    pub fn sensitivity_table(&self) -> Option<Table> {
        let (nominal, rows) = self.sensitivity.as_ref()?;
        let mut table = vec![self.header(&SENSITIVITY_KEYS)];
        for row in rows.iter().take(TOP_ROWS) {
            let c = row.changes(nominal).map(|change| change * 100.0);
            let pair = |low: f64, high: f64| format!("{low:+.1} / {high:+.1}");
            table.push(vec![
                self.param_label(&row.path),
                short(row.bounds.0),
                short(row.bounds.1),
                pair(c[0], c[1]),
                pair(c[2], c[3]),
                pair(c[4], c[5]),
            ]);
        }
        Some(table)
    }

    /// The optimiser's result: cycle time and settling before and after, and every setting it would change.
    pub fn optimised_table(&self) -> Option<Table> {
        let found = self.optimised.as_ref()?;
        let mut table = vec![self.header(&OPTIMISED_KEYS)];
        table.push(vec![
            self.tr.tr("ui-analysis-cycle-time").to_string(),
            short(found.before.duration),
            short(found.after.duration),
        ]);
        table.push(vec![
            self.tr.tr("ui-analysis-dwell-error").to_string(),
            short(found.before.dwell_error_peak * 1e3),
            short(found.after.dwell_error_peak * 1e3),
        ]);
        if found.before.dwell_angle_error_peak > 0.0 {
            table.push(vec![
                self.tr.tr("ui-analysis-dwell-angle-error").to_string(),
                short(found.before.dwell_angle_error_peak * 1e3),
                short(found.after.dwell_angle_error_peak * 1e3),
            ]);
        }
        // The new cycle itself is applied whole; its lifts say what changed in it (segments counted from 1).
        for (path, before, after) in found.changes.iter().filter(|c| c.0 != "cycle.segment") {
            table.push(vec![self.param_label(path), before.clone(), after.clone()]);
        }
        // A move given a way round the obstacles: its via points, the lines through them rounded within the corner tolerance.
        for route in &found.routes {
            table.push(vec![
                self.tr.tr_arg("optimised-route", &(route.segment + 1).to_string()),
                String::new(),
                route
                    .via
                    .iter()
                    .map(|point| point.iter().map(|x| short(*x)).collect::<Vec<_>>().join(", "))
                    .collect::<Vec<_>>()
                    .join("; "),
            ]);
        }
        for lift in &found.lifts {
            let segments = lift.segments.map(|i| (i + 1).to_string()).join(", ");
            table.push(vec![self.tr.tr_arg("optimised-lift", &segments), short(lift.before), short(lift.after)]);
            if let Some(via) = &lift.via {
                table.push(vec![
                    self.tr.tr_arg("optimised-via", &segments),
                    String::new(),
                    via.iter()
                        .map(|point| point.iter().map(|x| short(*x)).collect::<Vec<_>>().join(", "))
                        .collect::<Vec<_>>()
                        .join("; "),
                ]);
            }
        }
        // Judged in the error bands: the fastest setting on the config as written, what it fails there, and what the
        // cycle as configured fails there already (not judged).
        if let Some(robust) = &found.robust {
            let checks = |checks: &[&str]| {
                checks.iter().map(|c| self.tr.tr(&self.check_key(c, None)).to_string()).collect::<Vec<_>>().join(", ")
            };
            table.push(vec![
                self.tr.tr("optimised-fastest").to_string(),
                String::new(),
                short(robust.nominal_duration),
            ]);
            table.push(vec![
                self.tr
                    .tr(if robust.worst { "optimised-fastest-fails-worst" } else { "optimised-fastest-fails" })
                    .to_string(),
                String::new(),
                checks(&robust.nominal_fails),
            ]);
            let excused = if robust.worst { "optimised-excused-worst" } else { "optimised-excused" };
            table.push(vec![self.tr.tr(excused).to_string(), String::new(), checks(&robust.excused)]);
        }
        Some(table)
    }

    /// The optimiser's front of energy against cycle time (`Optimised::front`): (cycle time, energy per cycle) of each
    /// point, and the result's cycle time.
    pub fn optimised_front(&self) -> Option<(Vec<[f64; 2]>, f64)> {
        let found = self.optimised.as_ref().filter(|found| !found.front.is_empty())?;
        Some((found.front.iter().map(|p| [p.duration, p.energy]).collect(), found.after.duration))
    }

    // ---------------------------------------------------------------------------------------
    // Labels and panels

    /// "X axis · Following error [m]"
    pub fn signal_label(&self, signal: &SignalInfo) -> String {
        format!("{} · {} [{}]", self.tr.tr(&signal.owner_key), self.tr.tr(&signal.quantity_key), signal.unit)
    }

    /// The effect switches: (config path, label key, on).
    pub fn effects(&self) -> Vec<(String, String, bool)> {
        let leaves = self.config.leaves().into_iter();
        leaves
            .filter_map(|(path, value)| {
                Some((path.clone(), format!("effect-{}", path.strip_prefix("effects.")?), value.as_bool()?))
            })
            .collect()
    }

    /// The parameter panel: every numeric config value, grouped by its table.
    pub fn param_groups(&self) -> Vec<ParamGroup> {
        let mut groups: Vec<ParamGroup> = Vec::new();
        for (path, value) in self.config.leaves() {
            let Some((table, leaf)) = path.rsplit_once('.') else { continue };
            if table == "effects" || !(value.is_float() || value.is_integer()) {
                continue;
            }
            let key = format!("group-{}", table.replace('.', "-"));
            let param = (path.clone(), format!("param-{leaf}"), value);
            match groups.iter_mut().find(|g| g.key == key) {
                Some(group) => group.params.push(param),
                None => groups.push(ParamGroup { key, params: vec![param] }),
            }
        }
        groups
    }

    /// Whether the parameter `path` is listed under `filter`: its label (in the language shown) or its dotted path
    /// holds the filter, in any case. An empty filter lists all.
    pub fn param_matches(&self, path: &str, filter: &str) -> bool {
        let wanted = filter.trim().to_lowercase();
        wanted.is_empty()
            || path.to_lowercase().contains(&wanted)
            || self.param_label(path).to_lowercase().contains(&wanted)
    }

    /// The values of the config that differ from the machine's default: the dotted path, its label, the default
    /// and the value now, in the config's order. Values the default does not have (a machine file's extra keys) are
    /// listed with the default as `None`.
    pub fn changed_params(&self) -> Vec<(String, String, Option<Value>, Value)> {
        self.config
            .leaves()
            .into_iter()
            .filter_map(|(path, value)| {
                let default = self.default.get(&path).ok().cloned();
                (default.as_ref() != Some(&value)).then(|| (path.clone(), self.param_label(&path), default, value))
            })
            .collect()
    }

    // ---------------------------------------------------------------------------------------
    // The mode list, the coloured path and the bands over the cycle's traces (`insight`)

    /// The machine's modes at the pose its setpoint stands at (where it starts, before any sample), each with its shape
    /// and the stiffness it lives in (`insight::mode_views`), for the mode list. The 3D view goes back to the machine's
    /// own mode.
    pub fn find_modes(&mut self) {
        let pose = self.standing().or_else(|| self.config.f64s("start.pose").ok()).unwrap_or_default();
        let (entry, config) = (self.entry, self.config.clone());
        let job = Job::soon(move |_| {
            let views = crate::insight::mode_views(entry, &config, &pose).map_err(refusal)?;
            let small = crate::insight::build(entry, &config)
                .map(|m| m.modes_small_amplitude(&pose).iter().map(|m| m.hz).collect::<Vec<_>>())
                .ok();
            Ok((config, views, small))
        });
        self.insight.modes_job = Some((job, std::time::Instant::now()));
        self.take_modes();
    }

    /// Takes in the modes found.
    fn take_modes(&mut self) {
        let Some(found) = self.insight.modes_job.as_ref().and_then(|(job, _)| answer(job)) else { return };
        self.insight.modes_job = None;
        match found {
            Ok((config, views, small)) => {
                let views_hz: Vec<f64> = views.iter().map(|v| v.hz).collect();
                self.insight.small_modes = small.filter(|s| *s != views_hz);
                self.insight.modes = Some((config, views));
            }
            Err(message) => self.say(message),
        }
        self.pick_mode(None);
    }

    /// Shows mode `i` of the mode list swinging in the 3D view; `None`, the machine's own (`Machine::mode_shape`).
    pub fn pick_mode(&mut self, i: Option<usize>) {
        let shape = i.and_then(|i| Some(self.insight.modes.as_ref()?.1.get(i)?.shape.clone()));
        self.insight.picked = i.filter(|_| shape.is_some());
        self.session.send(Request::ModeShape(shape));
    }

    /// The mode list was found for a config that has changed since.
    pub fn modes_outdated(&self) -> bool {
        self.insight.modes.as_ref().is_some_and(|(config, _)| *config != self.config)
    }

    /// The mode list as a table: per mode its frequency and damping (in %) as the machine reports them, the mode of the
    /// linearised model its shape is of where it is that one's, where the shape comes from, and the kinds of stiffness
    /// that hold at least 5 % of its strain energy, largest first. `None` before the modes were asked for.
    pub fn modes_table(&self) -> Option<Table> {
        let (_, modes) = self.insight.modes.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        // The small-amplitude frequency (a gearbox's hysteresis stiffness) beside the reported one, where it differs.
        let small = self.insight.small_modes.as_ref();
        let mut keys = vec!["ui-modes-mode", "ui-modes-hz"];
        keys.extend(small.map(|_| "ui-modes-small-hz"));
        keys.extend(["ui-modes-damping", "ui-modes-linear", "ui-modes-shape", "ui-modes-stiffness"]);
        let mut table = vec![self.header(&keys)];
        for (i, m) in modes.iter().enumerate() {
            let linear = m.linear.map_or(String::new(), |l| format!("{} · {}", short(l.hz), short(100.0 * l.damping)));
            let source = tr(if m.from_machine { "ui-modes-from-machine" } else { "ui-modes-from-linear" });
            let stiffness: Vec<String> = m
                .stiffness
                .iter()
                .filter(|(_, share)| *share >= 0.05)
                .map(|(kind, share)| format!("{} {:.0} %", tr(&format!("ui-modes-stiffness-{kind}")), 100.0 * share))
                .collect();
            let mut row = vec![(i + 1).to_string(), short(m.hz)];
            row.extend(small.map(|s| s.get(i).map_or(String::new(), |hz| short(*hz))));
            row.extend([short(100.0 * m.damping), linear, source, stiffness.join(", ")]);
            table.push(row);
        }
        Some(table)
    }

    /// What the path that was run can be coloured by: the quantities its run has (`PathQuantity::values`).
    pub fn path_quantities(&self) -> Vec<crate::insight::PathQuantity> {
        use crate::insight::PathQuantity::*;
        let Some(run) = self.path_run.as_ref().map(|p| &p.run) else { return Vec::new() };
        let belts = self.belt_ids();
        let all = [PathError, TrackingError, Speed].into_iter().chain((0..run.motors.len()).map(Utilisation));
        all.chain([BeltTension]).filter(|q| q.values(run, &belts).is_some()).collect()
    }

    /// A quantity's label: motor k's utilisation with the motor's name.
    pub fn path_quantity_label(&self, quantity: crate::insight::PathQuantity) -> String {
        let label = self.tr.tr(quantity.key()).to_string();
        match quantity {
            crate::insight::PathQuantity::Utilisation(k) => match self.session.motors.get(k) {
                Some(motor) => format!("{label} · {}", self.tr.tr(motor.key)),
                None => label,
            },
            crate::insight::PathQuantity::TrackingError
                if self.path_run.as_ref().is_some_and(|p| p.run.tool_error_is_motor_side()) =>
            {
                format!("{label} ({})", self.tr.tr("ui-run-motor-side"))
            }
            _ => label,
        }
    }

    /// The path that was run, coloured by `inputs.path_colour` (`insight::PathColours`): per millisecond of the run the
    /// tool's place in the scene (`Machine::scene_point` of the axes' positions) and the quantity's value there, and the
    /// sample of its highest value. `None` without a path, a quantity, or a place in the scene for the tool.
    pub fn path_colours(&self) -> Option<Arc<crate::insight::PathColours>> {
        let quantity = self.inputs.path_colour?;
        let run = &self.path_run.as_ref()?.run;
        let key = (quantity, run.time().as_ptr() as usize, run.time().len());
        if let Some((kept, colours)) = &self.cache().path
            && *kept == key
        {
            return colours.clone();
        }
        let colours = self
            .with_machine(|machine| {
                let belts = belt_ids_of(machine);
                let values = quantity.values(run, &belts)?;
                let axes = machine.axes();
                let columns: Vec<&[f64]> =
                    axes.iter().map(|a| run.column(&format!("axis.{}.position", a.id))).collect::<Option<_>>()?;
                let mut pose = vec![0.0; axes.len()];
                let points = (0..values.len())
                    .map(|i| {
                        pose.iter_mut().zip(&columns).for_each(|(p, c)| *p = c[i]);
                        machine.scene_point(&pose)
                    })
                    .collect::<Option<Vec<_>>>()?;
                let worst = (0..values.len()).max_by(|&a, &b| values[a].total_cmp(&values[b]))?;
                Some(Arc::new(crate::insight::PathColours {
                    quantity,
                    points,
                    time: run.time().to_vec(),
                    values,
                    worst,
                }))
            })
            .flatten();
        self.cache().path = Some((key, colours.clone()));
        colours
    }

    /// Every quantity of `path_quantities` at sample `i` of the path that was run, with the time, as a table of label,
    /// value and unit.
    pub fn path_values_at(&self, i: usize) -> Table {
        let Some(run) = self.path_run.as_ref().map(|p| &p.run) else { return Vec::new() };
        let belts = self.belt_ids();
        let mut table = vec![vec![
            self.tr.tr("ui-time").to_string(),
            run.time().get(i).map_or(String::new(), |t| short(*t)),
            "s".into(),
        ]];
        for quantity in self.path_quantities() {
            let value = quantity.values(run, &belts).and_then(|v| v.get(i).copied());
            // As the path tab's scale shows them: errors in mm, the utilisation in %.
            let (factor, unit) = match quantity.unit() {
                "" => (100.0, "%"),
                "m" => (1e3, "mm"),
                unit => (1.0, unit),
            };
            let shown = value.map(|v| v * factor);
            table.push(vec![self.path_quantity_label(quantity), shown.map_or(String::new(), short), unit.to_string()]);
        }
        table
    }

    /// Runs the cycle with each bounded value at its bounds in the background and keeps their traces' envelope
    /// (`insight::band_runs`); the answer comes with `poll`.
    pub fn trace_bands(&mut self) {
        let (entry, config) = (self.entry, self.config.clone());
        self.insight.band_job = Some(Job::spawn(move |progress| {
            let runs =
                crate::insight::band_runs(entry, &config, progress).map_err(|e| (e.key(), e.detail().to_string()));
            runs.map(|runs| (config, runs))
        }));
    }

    /// The bounds runs are being run.
    pub fn bands_tracing(&self) -> bool {
        self.insight.band_job.is_some()
    }

    /// The bounds runs are of a config that has changed since.
    pub fn bands_outdated(&self) -> bool {
        self.insight.band_runs.as_ref().is_some_and(|(config, _)| *config != self.config)
    }

    /// The traces of the bounds runs for the plots: per traced signal its title with the unit, the nominal trace
    /// (time, value) with its peaks kept (`plot_line`), and the envelope in at most `BAND_BUCKETS` stretches, each from
    /// its first time to the next one's with the lowest and highest value of the stretch: [t0, t1, low, high].
    pub fn band_plots(&self) -> Vec<(String, Vec<[f64; 2]>, Vec<[f64; 4]>)> {
        let Some((_, runs)) = &self.insight.band_runs else { return Vec::new() };
        runs.traces
            .iter()
            .map(|trace| {
                let title = self.signal_label(&trace.signal);
                let n = trace.low.len().min(trace.time.len());
                let nominal = plot_line(trace.nominal.len(), |i| [trace.time[i], trace.nominal[i]]);
                let every = n.div_ceil(BAND_BUCKETS).max(1);
                let stretches = (0..n)
                    .step_by(every)
                    .map(|from| {
                        let to = (from + every).min(n);
                        let low = trace.low[from..to].iter().copied().fold(f64::INFINITY, f64::min);
                        let high = trace.high[from..to].iter().copied().fold(f64::NEG_INFINITY, f64::max);
                        [trace.time[from], trace.time[to.min(n - 1)], low, high]
                    })
                    .collect();
                (title, nominal, stretches)
            })
            .collect()
    }

    /// Per motor the operating points of the bounds runs (speed in the unit chosen, torque), for the cloud on the
    /// torque-speed view, at most about `most` per motor (every n-th, thinned before they are scaled); empty before the
    /// bounds were run.
    pub fn band_points(&self, most: usize) -> Vec<Vec<[f64; 2]>> {
        let Some((_, runs)) = &self.insight.band_runs else { return Vec::new() };
        runs.points
            .iter()
            .enumerate()
            .map(|(k, points)| {
                let rpm = self.motor_speed_scale(k);
                let every = points.len().div_ceil(most).max(1);
                points.iter().step_by(every).map(|[w, t]| [w * rpm, *t]).collect()
            })
            .collect()
    }

    /// Every translation key the panels and the 3D view can show for the current machine.
    pub fn keys_in_use(&self) -> Vec<String> {
        let mut keys = vec![self.entry.key.to_string()];
        keys.extend(MACHINES.iter().map(|m| m.key.to_string()));
        keys.extend(self.session.signals.iter().flat_map(|s| [s.owner_key.clone(), s.quantity_key.clone()]));
        keys.extend(self.scopes.iter().map(|s| s.quantity_key.clone()));
        keys.extend(self.scene.labels.iter().flat_map(|l| [l.owner_key.to_string(), l.unit_key.to_string()]));
        keys.extend(self.effects().into_iter().map(|(_, key, _)| key));
        for group in self.param_groups() {
            keys.push(group.key);
            keys.extend(group.params.into_iter().map(|(_, key, _)| key));
        }
        let headers = [
            &CYCLE_KEYS[..],
            &MOTOR_KEYS,
            &LIFE_KEYS,
            &VERDICT_KEYS,
            &BAND_KEYS,
            &WORST_KEYS,
            &NUMERICS_KEYS,
            &SENSITIVITY_KEYS,
            &OPTIMISED_KEYS,
            &SEARCH_KEYS,
            &TRACE_KEYS,
            &FIT_KEYS,
            &FIT_QUANTITIES,
            &FIT_DETAIL_KEYS,
            &FIT_QUANTITIES_TURNING,
            &FIT_DETAIL_KEYS_TURNING,
            &IDENTIFY_KEYS,
            &NOTES,
            &SWEEP_KEYS,
            &POINTS_KEYS,
            &OVERLAY_KEYS,
            &BREAKDOWN_KEYS,
            &FRICTION_KEYS,
            &EFFECT_KEYS,
            &VIEW_KEYS,
            &RUN_KEYS,
            &crate::insight::KEYS,
        ];
        keys.extend(headers.concat().into_iter().map(String::from));
        keys.extend(
            [
                "ui-analysis-ok",
                "ui-analysis-fail",
                "fit-axis-skipped",
                "fit-mass",
                "fit-viscous",
                "fit-coulomb",
                "fit-constant",
                "fit-stiffness",
                "fit-no-resonance",
            ]
            .map(String::from),
        );
        keys.extend(
            [
                "fit-joints-skipped",
                "fit-payload",
                "fit-joint-inertia",
                "fit-joint-viscous",
                "fit-joint-coulomb",
                "fit-joint-constant",
                "fit-alike",
                "fit-payload-step",
                "fit-axis-payload-step",
                "fit-link-mass",
                "fit-link-moment",
                "fit-combined",
                "fit-no-effect",
                "ui-trace-payload-step",
            ]
            .map(String::from),
        );
        keys.extend(
            [
                "fit-move-not-excited",
                "fit-move-no-key",
                "fit-move-stiffness",
                "ui-trace-payload",
                "ui-trace-stiffness-factor",
                "ui-trace-stiffness",
                "ui-trace-stiffness-hint",
            ]
            .map(String::from),
        );
        keys.extend(
            ["payload_factor"]
                .iter()
                .chain(&sim_components::identify::PAYLOAD_STEP_QUANTITIES)
                .chain(&sim_components::identify::JOINT_QUANTITIES)
                .chain(&sim_components::identify::LINK_QUANTITIES)
                .map(|q| joint_label(q)),
        );
        keys.extend(CHECKS.iter().map(|check| format!("check-{check}")));
        keys.extend(QUANTITIES.iter().map(|name| format!("identify-{name}")));
        keys.extend(["error-import-map", "error-import-signal", "error-import-unit"].map(String::from));
        let budget = self.cycle_report.as_ref().and_then(|(load, ..)| load.budget.as_ref());
        keys.extend(
            budget.into_iter().flat_map(|b| b.rows.iter().flat_map(|r| [r.owner_key.clone(), r.quantity_key.clone()])),
        );
        keys
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    /// A machine file's motors that have no name of their own read "Motor X" by the axis each drives, in either
    /// language, not "motor-mx" or "Motor mx"; a name the file gives (`key`) or a registered machine has for the default
    /// stays.
    #[test]
    fn a_machine_files_motor_without_a_name_is_called_by_its_axis() {
        let file = |name: &str| {
            let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name);
            sim_machines::load_file(&path).unwrap()
        };
        let names = |model: &Model| -> Vec<String> {
            model.session.motors.iter().map(|m| model.tr.tr(m.key).to_string()).collect()
        };
        let mut model = Model::new(file("five-axis-table.toml"), "en");
        assert_eq!(names(&model), ["Motor X", "Motor Y", "Motor Z", "Motor A", "Motor C"]);
        model.set_language("de");
        assert_eq!(names(&model), ["Motor X", "Motor Y", "Motor Z", "Motor A", "Motor C"]);
        assert_eq!(names(&Model::new(file("corexy.toml"), "en")), ["Motor A", "Motor B"]);
        assert_eq!(names(&Model::new(file("delta-d3.toml"), "de")), ["Motor Arm 1", "Motor Arm 2", "Motor Arm 3"]);
    }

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

    /// 9.9996 rounds up to 10.00 (four digits), not 10.000; a failing 1.0004 against 1.000 shows the difference
    /// (1.0004e0 against 1.0000e0), a passing one does not; only plain SI units take a prefix.
    #[test]
    fn numbers_keep_four_digits_and_failing_checks_show_their_difference() {
        assert_eq!(short(9.9996), "10.00");
        assert_eq!(short(1.0004), "1.000");
        assert_eq!(short_pair(1.0004, 1.0, false), ("1.0004e0".to_string(), "1.0000e0".to_string()));
        assert_eq!(short_pair(1.0004, 1.0, true), ("1.000".to_string(), "1.000".to_string()));
        assert_eq!(display_scale(0.05, "%"), (1.0, ""));
        assert_eq!(display_scale(0.05, "1/h"), (1.0, ""));
        assert_eq!(display_scale(0.05, "m"), (1e3, "m"));
    }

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

    fn until(model: &mut Model, what: &str, done: impl Fn(&Model) -> bool) {
        let start = Instant::now();
        while !done(model) {
            assert!(start.elapsed() < Duration::from_secs(120), "{what}: {:?}", model.messages);
            model.poll();
            model.take_opened();
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// A drag sends an edit a frame, and the simulation applies the newest of those that wait: the model still knows which
    /// config it has, an edit that changes nothing asks nothing of it, and one refused leaves the last one taken.
    #[test]
    fn a_drags_edits_end_in_the_newest_and_a_refused_one_goes_back_to_it() {
        let mut model = Model::new(MACHINES[0], "en");
        let path = "drive.peak_torque_nm";
        let torque = |config: &Config| config.f64(path).unwrap();
        let was = torque(&model.config);
        model.set_param(path, Value::Float(was));
        assert!(model.sent.is_empty() && !model.can_undo(), "nothing changed");
        for i in 1..=50 {
            model.set_param(path, Value::Float(was - 0.001 * f64::from(i)));
        }
        until(&mut model, "the drag taken", |m| m.sent.is_empty());
        assert_eq!((torque(&model.accepted), torque(&model.config)), (was - 0.05, was - 0.05), "{:?}", model.messages);
        let told = model.messages.len();
        model.set_param(path, Value::Float(was - 0.1));
        model.set_param(path, Value::Float(-1.0));
        until(&mut model, "the refusal", |m| m.sent.is_empty());
        assert_eq!((torque(&model.accepted), torque(&model.config)), (was - 0.1, was - 0.1));
        assert_eq!(model.messages.len(), told + 1, "{:?}", model.messages);
    }

    /// An edit does not build the machine, which takes a window several frames: not for a key the config has not got yet
    /// either (a part of a kind it named none of, taken over from a search). A motor's own table asks the machine.
    #[test]
    fn a_key_is_added_without_building_the_machine() {
        let entry = MachineEntry { build: |_| panic!("the machine is built"), ..*MACHINES[0] };
        let mut config = entry.config();
        for key in PARTS {
            set_config_text(&entry, &mut config, &format!("parts.{key} = \"named\"")).unwrap();
            assert_eq!(config.get(&format!("parts.{key}")).unwrap().as_str(), Some("named"));
        }
        sim_components::set_config(&entry, &mut config, "fault", Value::Array(Vec::new())).unwrap();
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

    /// The view "warmth, settled": each motor of the scene has its winding's and its housing's rise from the analysis, one
    /// temperature where the model has one, a heated part its own, and nothing has any before an analysis.
    #[test]
    fn a_scene_takes_the_settled_temperatures_of_the_analysis() {
        let mut model = Model::new(MACHINES[0], "en");
        let motor = || {
            sim_core::Part::new(
                sim_core::scene::MOTOR_PART,
                sim_core::Shape::Box { size: [0.1; 3] },
                [0.0; 3],
                [0.5; 3],
            )
        };
        let mut now = motor();
        now.warmth = Some([1.0, 1.0]);
        let mut scene = Scene { parts: vec![now, motor()], ..Scene::default() };
        model.settle(&mut scene);
        assert!(scene.parts.iter().all(|p| p.warmth.is_none()));
        let rises = [(60.0, 45.0), (50.0, 0.0)];
        let motors =
            rises.map(|(winding_rise, housing_rise)| MotorLoad { winding_rise, housing_rise, ..MotorLoad::default() });
        let load = CycleLoad { duration: 1.0, motors: motors.to_vec(), ..CycleLoad::default() };
        model.cycle_report = Some((load, Vec::new(), Vec::new()));
        model.settle(&mut scene);
        let shown: Vec<_> = scene.parts.iter().map(|p| p.warmth.unwrap()).collect();
        assert_eq!(shown, [[60.0, 45.0], [50.0, 50.0]]);
    }

    #[test]
    fn a_figure_whose_effect_is_off_reads_a_dash_with_the_reason() {
        let mut model = Model::new(MACHINES[0], "en");
        let motors = model.session.motors.iter().map(|m| MotorLoad { id: m.id.into(), ..MotorLoad::default() });
        let load = CycleLoad { duration: 1.0, motors: motors.collect(), ..CycleLoad::default() };
        model.cycle_report = Some((load, Vec::new(), Vec::new()));
        let housing = |model: &Model| {
            let label = model.tr.tr("ui-analysis-housing-rise").to_string();
            model.cycle_tables()[1].iter().find(|row| row[0] == label).expect("housing row")[1].clone()
        };
        model.config.set_text("effects.motor_thermal_nodes = false").unwrap();
        let off = housing(&model);
        assert!(off.starts_with("\u{2013}\t") && off.contains(model.tr.tr("effect-motor_thermal_nodes")), "{off}");
        model.config.set_text("effects.motor_thermal_nodes = true").unwrap();
        assert_eq!(housing(&model), "0.000");
    }
}
