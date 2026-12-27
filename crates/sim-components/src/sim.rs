//! A machine, its controller and the integrator, stepped together. Every front end runs this.

use crate::control::{Command, CommandError, Controller, LimitViolation, check_limits, in_range};
use crate::coupling::{Outside, What};
use sim_core::{
    Config, ConfigError, LOSS_PREFIX, Machine, MachineEntry, Obstacle, Relaxing, Rk4, Scene, SignalInfo,
    TEMPERATURE_PREFIX, ThermalPart,
};

/// A part of the machine that warms with its loss power (`Machine::thermal_parts`, effects.part_heating): one thermal
/// mass with a thermal resistance R to its surroundings, so that its temperature rise follows
/// tau d(rise)/dt = R P - rise and settles at R P under a steady loss P.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct HeatedPart {
    /// The machine's, not written: a simulation built from the same config has it (`Sim::restore`).
    #[serde(skip)]
    pub part: ThermalPart,
    /// Where its loss power is among the machine's loss powers (`Machine::loss_powers`).
    loss: usize,
    /// Its loss power at the end of the last step, W; kept up to date only while it warms (effects.part_heating).
    pub loss_power: f64,
    /// K/W, s, and the rise it is rated for, K.
    pub resistance: f64,
    pub time_constant: f64,
    pub max_rise: f64,
    /// Temperature above the surroundings, K.
    pub rise: f64,
}

/// The parts of `machine` that warm, with their values from the config; the rises start at zero.
fn heated_parts(cfg: &Config, machine: &dyn Machine) -> Result<Vec<HeatedPart>, ConfigError> {
    let infos: Vec<SignalInfo> = machine.signal_infos().into_iter().filter(|s| s.id.starts_with(LOSS_PREFIX)).collect();
    let mut parts = Vec::new();
    for part in machine.thermal_parts() {
        let key = |name: &str| format!("thermal.{}_{name}", part.kind);
        let loss = infos
            .iter()
            .position(|s| s.id == format!("{LOSS_PREFIX}{}", part.id))
            .ok_or_else(|| ConfigError::Invalid(format!("{LOSS_PREFIX}{}", part.id)))?;
        let (resistance, time_constant) = match machine.thermal_values(part.id) {
            Some(own) => own,
            None => (cfg.non_negative(&key("resistance_k_w"))?, cfg.positive(&key("time_constant_s"))?),
        };
        let max_rise = cfg.positive(&key("max_rise_k"))?;
        parts.push(HeatedPart { part, loss, loss_power: 0.0, resistance, time_constant, max_rise, rise: 0.0 });
    }
    Ok(parts)
}

/// How near an obstacle a part has to come before the obstacle's push is worked out (effects.crash, `Sim::pushes`), m:
/// the push acts on the motors through the rigid kinematics, whose parts may be some millimetres from the real ones
/// (a carriage swinging on its belt).
const PUSH_RANGE: f64 = 0.01;

/// How many times finer the integration's sub-steps are over a base step with a push at the tool: the contact's
/// spring then acts on the load's own coordinates (not through the transmission's give), the highest frequency of the
/// machine, and with `sim.substeps` = 4 the fourth-order steps took 3.5e-4 of the supply out of the budget of a belt
/// gantry's move into a slab (2.8e-4 on a six-leg platform; falling with the third and second power of the sub-step),
/// 5e-6 and 1.9e-5 four times finer (`sim-machines`' collision tests).
const PUSH_SUBSTEPS: u32 = 4;
/// The step in a motor's angle (or a linear motor's position) by which the slope of a clearance is worked out, by
/// central differences.
const SLOPE_STEP: f64 = 1e-6;

/// An obstacle's push on the machine over one base step (effects.crash), linear in the motors' angles about where the
/// step starts: the depth of the machine in it there (the clearance of the rigid kinematics at those angles, negated),
/// how the clearance grows with each motor's angle (m/rad), and the obstacle's stiffness and damping.
#[derive(Debug, Clone, PartialEq)]
struct Push {
    depth: f64,
    slope: Vec<f64>,
    stiffness: f64,
    damping: f64,
    /// How fast the clearance grows by the obstacle's own motion, m/s: negative where it comes on; 0 where it stands.
    rate: f64,
    /// A workpiece's force over the depth in place of the stiffness (`press::Workpiece::curve`); empty: the stiffness.
    curve: Vec<[f64; 2]>,
    /// No obstacle but a force held over the step (the liquid's in the payload): `slope` is then what it is on each
    /// coordinate, N or N m.
    held: bool,
}

impl Push {
    /// The obstacle's force at the motor angles `angle` and speeds `speed`, `after` seconds into the step, N: the
    /// stiffness times the depth there plus the damping times the speed of the two into each other, pushing only (an
    /// obstacle does not pull a part back).
    fn force(&self, from: &[f64], angle: &[f64], speed: &[f64], after: f64) -> f64 {
        if self.held {
            return 1.0;
        }
        let moved: f64 = self.slope.iter().zip(angle.iter().zip(from)).map(|(g, (a, f))| g * (a - f)).sum();
        let into = -self.slope.iter().zip(speed).map(|(g, w)| g * w).sum::<f64>() - self.rate;
        let depth = self.depth - moved - self.rate * after;
        if depth <= 0.0 {
            return 0.0;
        }
        let spring =
            if self.curve.is_empty() { self.stiffness * depth } else { crate::press::along(&self.curve, depth) };
        (spring + self.damping * into).max(0.0)
    }
}

/// How deep the tool is in the workpiece at `state`, m; negative before it.
fn depth_in(w: &crate::press::Workpiece, machine: &dyn Machine, state: &[f64]) -> f64 {
    let n = machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    machine.tool_state(state, &mut pos, &mut vel);
    w.direction * (pos[w.axis] - w.position)
}

/// The motor torques of the pushes, added to `out`: each force times its clearance's slope at the motor, which is the
/// force's virtual work per radian. Returns the sum of the forces, N, and the power moving obstacles push with, W.
fn push_torques(
    pushes: &[Push],
    from: &[f64],
    angle: &[f64],
    speed: &[f64],
    after: f64,
    out: &mut [f64],
) -> (f64, f64) {
    let mut total = (0.0, 0.0);
    for push in pushes {
        let force = push.force(from, angle, speed, after);
        total = (total.0 + force, total.1 - force * push.rate);
        for (torque, g) in out.iter_mut().zip(&push.slope) {
            *torque += force * g;
        }
    }
    total
}

/// The pushes' force on the contact coordinates (`Machine::contact_state`, the tool's by default) at `state`, one per
/// coordinate (the generalised force: each push's force times its clearance's slope along it), the coordinates they
/// were worked out at, and the sum of the forces, N.
fn tool_push_forces(
    machine: &dyn Machine,
    pushes: &[Push],
    from: &[f64],
    state: &[f64],
    after: f64,
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = machine.contact_axes();
    let (mut pos, mut vel, mut force, mut total) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], 0.0);
    machine.contact_state(state, &mut pos, &mut vel);
    for push in pushes {
        let f = push.force(from, &pos, &vel, after);
        total += f;
        force.iter_mut().zip(&push.slope).for_each(|(t, g)| *t += f * g);
    }
    (force, pos, total)
}

/// A force on each of the tool's axes as what it is on the machine's contact coordinates at `state` (`Machine::contact_state`), by
/// its virtual work.
pub(crate) fn on_contacts(machine: &dyn Machine, state: &[f64], force: &[f64]) -> Vec<f64> {
    let n = machine.contact_axes();
    let (mut at, mut rate) = (vec![0.0; n], vec![0.0; n]);
    machine.contact_state(state, &mut at, &mut rate);
    let tool_at = |at: &[f64]| {
        let (mut tool, mut state_at, mut rate) = (vec![0.0; force.len()], Vec::new(), vec![0.0; force.len()]);
        machine.contact_placed(state, at, &mut state_at);
        machine.tool_state(&state_at, &mut tool, &mut rate);
        tool
    };
    let along = |m: usize| {
        let (mut up, mut down) = (at.clone(), at.clone());
        (up[m], down[m]) = (at[m] + SLOPE_STEP, at[m] - SLOPE_STEP);
        let moved = tool_at(&up).into_iter().zip(tool_at(&down)).map(|(u, d)| (u - d) / (2.0 * SLOPE_STEP));
        moved.zip(force).map(|(by, f)| f * by).sum()
    };
    (0..n).map(along).collect()
}

/// At one stage of the integration: the pushes' force on the tool at the mechanical state `mech`, given to the machine
/// (`Machine::set_tool_force`), as the motors' pushes are worked out at every stage; returns the power they take out of
/// the machine, -F . v, and the power moving obstacles push with, W. `pos`, `vel` and `force` are buffers as long as the contact coordinates.
fn tool_push_stage(
    machine: &mut dyn Machine,
    pushes: &[Push],
    from: &[f64],
    mech: &[f64],
    after: f64,
    [pos, vel, force]: [&mut Vec<f64>; 3],
) -> (f64, f64) {
    machine.contact_state(mech, pos, vel);
    force.fill(0.0);
    let mut given = 0.0;
    for push in pushes {
        let f = push.force(from, pos, vel, after);
        given -= f * push.rate;
        force.iter_mut().zip(&push.slope).for_each(|(t, g)| *t += f * g);
    }
    machine.set_tool_force(force);
    (-force.iter().zip(vel.iter()).map(|(f, v)| f * v).sum::<f64>(), given)
}

/// Behind the drives' entries of the integrated state: the time into the step (s), the work moving obstacles have pushed
/// with, the work a fault's load torque and that the obstacles' pushes took out of the machine (J).
const STEP_ENTRIES: usize = 4;

/// How often the machine's energy is looked at, s (`Sim::watch`): a run that diverges grows by powers of ten in it.
const WATCH_S: f64 = 1e-3;
/// What it may have gained in that time beyond the drives' work: a share of what went to and fro, for a coarse step's
/// error, and a floor, J, for what no book holds (a cylinder's air).
const WATCH_SHARE: f64 = 0.5;
const WATCH_FLOOR_J: f64 = 100.0;

/// The machine's energy at the last look, less all that was given to it by hand, and since then the drives' work, net and
/// both ways as sizes, J.
#[derive(Default)]
struct Watched {
    outside: Option<Outside>,
    had: Option<f64>,
    work: [f64; 2],
    steps: u32,
}

// Per drive in the integrated state: winding current, and since the start of the step the electrical energy, the
// copper loss and the work on the shaft; then a stepper's or an induction motor's further states.
use crate::drive::{Held, WINDING_STATES};

pub struct Sim {
    pub machine: Box<dyn Machine>,
    pub control: Controller,
    pub state: Vec<f64>,
    pub torque: Vec<f64>,
    pub step: u64,
    /// `analysis::guide_life_law`, for the mean load the tally takes.
    pub guide_law: (f64, f64),
    pub dt: f64,
    substeps: u32,
    /// The error up to which a base step is taken whole instead of in `substeps` (`sim.step_tolerance`, `Rk4::error`); 0:
    /// never.
    step_tolerance: f64,
    /// Whether the next base step is tried whole.
    whole: bool,
    /// How many base steps were taken whole since the start.
    pub whole_steps: u64,
    /// The integrated state at the start of the step, to take it again.
    step_start: Vec<f64>,
    rk: Rk4,
    /// For the steps with the drives enabled: the machine's state and per drive its winding current and the energies
    /// of the step (`DriveParams::winding_rates`), integrated together; with the motors' angles and speeds and
    /// torques at a stage of the integration.
    rk_joint: Rk4,
    joint: Vec<f64>,
    motor_buffers: [Vec<f64>; 4],
    /// Per drive what its winding holds over the step, and the currents that relax (`Drive::held`, `Drive::relaxing`).
    windings: (Vec<Held>, Vec<Relaxing>),
    /// The periodic and position-dependent disturbances of the faults (`disturb`), set at the start of every step; their work is the
    /// budget's row `fault`.
    loads: crate::disturb::Loads,
    pub(crate) coupling: crate::coupling::Network,
    /// The attachments' states that relax over the coming step, by their place among them (`Network::begin`).
    coupled_relaxing: Vec<Relaxing>,
    /// The machine's energy against what it is given (`watch`).
    watched: Watched,
    /// The tool's pose, speed and push force at a stage of the integration (`tool_push_stage`), as long as the axes.
    tool_buffers: [Vec<f64>; 3],
    payload_attached: bool,
    /// The share of the payload the machine carries (`Controller::payload_share`): 0 or 1, between them while a gripper
    /// takes it over or gives it back.
    payload_share: f64,
    /// What switching the payload has added to the machine's energy since the start: a payload picked up brings
    /// its energy along, one put down takes it away, a liquid swinging in it gives and takes, unless the machine keeps it as a free body (the crane's with the
    /// hook block and the floor: letting go books the sling's elastic energy alone, a pick of it where it lies nothing).
    pub payload_energy: f64,
    /// The work the obstacles' pushes took out of the machine since the start (effects.crash, `pushes`): what the
    /// contacts' damping lost and their springs hold. For the energy budget.
    pub crash_energy: f64,
    /// The work moving obstacles have pushed with since the start, J (0 where all stand): what the contacts take of it
    /// is in `crash_energy`, the rest went into the machine.
    pub obstacle_energy: f64,
    /// The faults of the config (`[[fault]]`, `inject`) and what each has been set to at the machine.
    pub injection: crate::inject::Injection,
    /// What setting a fault has added to the machine's energy since the start (a stored belt energy gone with the belt,
    /// the elastic energy of a part that now has less stiffness): like `payload_energy`, a row of the energy budget.
    pub fault_energy: f64,
    /// With a mass fault: what the plant is rebuilt from (`Sim::sync_plant`).
    rebuild: Option<Rebuild>,
    /// `[tool_changer]`, and what is on it (`None` before the first step).
    changer: Option<crate::tool_changer::Changer>,
    load: Option<crate::tool_changer::Load>,
    /// The config without its faults (`sound`), to tell a fault set from any other change (`reconfigure`).
    sound: Config,
    /// What the drawn rods and ropes carry their force over.
    sections: crate::carried::Sections,
    paths: Vec<crate::carried::Route>,
    /// With faults and a controller that does not know of them: the machine built without them, which the controller
    /// plans with (feedforward, friction it expects, the torque it watches). Never stepped: it is given what the machine
    /// keeps between steps (`mirror_model`).
    model: Option<Box<dyn Machine>>,
    /// Why the last pick was refused at the moment of the grip (`Machine::refuses_pick` at the tool's real pose); `None`
    /// again once a cycle is started.
    pub pick_refused: Option<&'static str>,
    /// Axis limits that exceed what the drives allow, found when the config was applied.
    pub limit_violations: Vec<LimitViolation>,
    /// The parts that warm with their losses, and whether they do (effects.part_heating, or effects.thermal_feedback,
    /// which feeds back what this computes: `heats`). Their rises are signals
    /// whether or not; switched off they stay as they are.
    pub heated: Vec<HeatedPart>,
    pub part_heating: bool,
    /// Whether the machine's friction and losses follow the parts' rises (effects.thermal_feedback).
    pub thermal_feedback: bool,
    /// A correction learnt for the cycle's passes or the path (`learn`), added to the position setpoints. Not in a snapshot.
    pub learned: Option<crate::learn::Playing>,
    /// effects.thermal_warm_start: the cycle analysis measures its pass with the windings and parts at the rises they
    /// settle at (`analysis::analyse_cycle_with`), not from cold.
    pub warm_start: bool,
    /// The cycle analysis takes its figures from every so-many-th step (`numerics`: what taking them only then changes).
    pub(crate) tally_stride: u64,
    /// The machine's loss powers, for the heated parts.
    losses: Vec<f64>,
    /// `[strength]`: the parts whose strength the cycle's forces are judged on.
    pub strength: Option<crate::strength::Strength>,
    /// The room the machine is given (`[space]`, `space::given`).
    pub space: Option<sim_core::Aabb>,
    /// The obstacles of the config (`collision::obstacles`), each marked while a part of the machine touches it.
    pub obstacles: Vec<Obstacle>,
    /// effects.crash: an obstacle pushes back on a part that goes into it, with its contact stiffness and damping
    /// (`pushes`), so that the axes in contact are blocked; what trips the drives then is their monitoring
    /// (effects.drive_monitoring).
    pub crash: bool,
    /// `profile.min_clearance_m`: the least clearance to the obstacles a time-optimal path may keep (`plan_path`).
    pub min_clearance: f64,
    /// The same between the machine's own parts (`collision::own_limit`).
    pub min_own_clearance: f64,
    /// The path the config's `[path]` gives in place of the cycle (`with_path`): what the analysis of the cycle runs
    /// instead (`analysis::analyse_cycle_with`), and so the verdicts, the search and the optimiser. `None`: the cycle.
    pub path: Option<PathRun>,
    /// The process force in the path's directions, with effects.process_force.
    path_force: Option<crate::process::PathForce>,
    /// The last program planned: its last pose at its time, how many poses it has, and the times of its feed moves.
    fed: std::sync::Mutex<Option<Fed>>,
    /// With `profile.time_optimal_cycle_limits` the config whose limits over the cycle a time-optimal path keeps too
    /// (`Controller::within_cycle_limits`); `None` without.
    cycle_limits: Option<Config>,
    /// The clearance to the nearest obstacle after the last step, and the least since the start, m; infinite without
    /// obstacles. Checked every base step.
    pub clearance: f64,
    pub least_clearance: f64,
    /// The first contact with an obstacle since the start.
    pub contact: Option<Contact>,
    /// The machine's own parts against each other (`collision::PlanCheck::own`): joined as they are at the start pose,
    /// looked at after the first base step and then every `OWN_PARTS_EVERY_S`, in the simulated state (a load that
    /// swings, a machine that coasts); its least since the start is the verdict "self-collision".
    pub own_parts: crate::collision::PlanCheck,
    /// When the own parts were last looked at (s), `None` before the first look.
    own_at: Option<f64>,
    /// Whether the drives tripped (effects.drive_monitoring) while a part touched an obstacle, and have not been
    /// enabled since. Which monitor, and the stopping distances, are in `control.fault`.
    pub crashed: bool,
    /// The obstacles' force on the machine over the last step (at its end), N.
    pub contact_force: f64,
    /// The workpiece of `[contact]` (`press`), and its force on the machine at the end of the last step, N.
    pub workpiece: Option<crate::press::Workpiece>,
    pub workpiece_force: f64,
    /// The liquid the payload is (`[payload.liquid]`), swinging in its vessel and pushing the machine.
    slosh: Option<crate::liquid::Slosh>,
    /// A part the gripper loses, lets slip or does not let go, where a fault asks for it (`letting_go`).
    letting_go: Option<crate::letting_go::LettingGo>,
    /// The gripper as a moving body with the part on its give (effects.gripper_dynamics), and whether the config has that
    /// switch, on or off: the signals are there with it.
    pub grasp: Option<crate::grasp::Grasp>,
    grips: bool,
    /// Scratch for localising a first contact. Always filled before use.
    approach_state: Vec<f64>,
    /// Per obstacle the clearance after the last step (`check_obstacles`).
    gaps: Vec<f64>,
    /// The obstacles' pushes over the step under way, and the motor angles they are linear about.
    pushes: Vec<Push>,
    push_from: Vec<f64>,
    /// Whether the last of the pushes is the workpiece's.
    on_workpiece: bool,
    /// Whether the pushes of the step under way act on the tool's coordinates (`Machine::set_tool_force`; `push_from` and
    /// the slopes are then about the tool pose) and not on the motors.
    tool_push: bool,
    /// The work the pushes have taken since the first contact, J.
    absorbed: f64,
    /// How many parts each sub-step of the step under way is cut into (`Machine::substeps_wanted`, at most `MOST_CUTS`).
    cuts: u32,
    /// The parts every sub-step is cut into at least, for a plant that a fault has made stiffer than a sub-step resolves
    /// (`cuts_it_needs`). 1 without one.
    least_cuts: u32,
    /// How many base steps were cut finer for the machine (`cuts` above 1) since the start.
    pub refined_steps: u64,
    /// The mean of each loss power (`Machine::loss_powers`) over the last step, W, summed over its sub-steps, where the step
    /// was cut finer; else empty. A stop's damper takes hold at once: the power at the step's end missed it by up to a
    /// base step of its height, 0.6 % of the supply of a toggle press falling onto its stop.
    pub(crate) step_losses: Vec<f64>,
}

/// Adds the machine's loss powers at `state` times `share` (a sub-step's of the step) to `sums` (`Sim::step_losses`).
fn add_losses(machine: &dyn Machine, state: &[f64], torque: &[f64], share: f64, sums: &mut Vec<f64>) {
    let mut now = Vec::new();
    machine.loss_powers(state, torque, &mut now);
    sums.resize(now.len(), 0.0);
    sums.iter_mut().zip(now).for_each(|(sum, power)| *sum += share * power);
}

/// First contact detected at a step boundary, localised inside that step by
/// bisection on the interpolated machine state and the obstacle trajectory.
/// Time in seconds and pose refer to the same point on the contact side.
/// This does not detect a crossing entirely between two clear samples. Also
/// how fast the tool went into it (the length of its speed vector at the start of that step, before a push braked it,
/// axis units per second; for a moving obstacle how fast the two came together, m/s) and which obstacle. With
/// effects.crash, from then on: the largest force of the obstacles on the machine (N) and the impact energy, the most
/// work their pushes had taken out of the machine at any time (J; at the deepest point of a blocked impact, the
/// kinetic energy the impact took).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Contact {
    pub time: f64,
    pub pose: Vec<f64>,
    pub speed: f64,
    pub obstacle: usize,
    pub peak_force: f64,
    pub impact_energy: f64,
}

/// What a running simulation has come to apart from its machine (`Sim::snapshot`): the integrated state, the controller
/// with its drives (loops, filters, windings, thermal and overload images), the parts' warmth and the obstacle record.
/// `Sim::restore` takes it back into a simulation built from the same machine and config; what the machine itself keeps
/// between steps (payload, brakes, dwelling, the parts' temperatures, its `memory`) is set again from it.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct Snapshot {
    #[serde(default)]
    coupling: crate::coupling::Memory,
    control: Controller,
    state: Vec<f64>,
    /// `Machine::memory`: the gearboxes' hysteresis anchors, a tool-space arm's last inverse solution. Without them a
    /// restored delta ran on some micrometres off the run it was taken from, the palletiser by rounding.
    memory: Vec<f64>,
    torque: Vec<f64>,
    step: u64,
    payload_attached: bool,
    #[serde(default)]
    payload_share: Option<f64>,
    #[serde(default)]
    load: Option<crate::tool_changer::Load>,
    payload_energy: f64,
    crash_energy: f64,
    #[serde(default)]
    obstacle_energy: f64,
    /// The severity each fault had at the machine, and the energy setting them took.
    #[serde(default)]
    applied: Vec<f64>,
    #[serde(default)]
    fault_energy: f64,
    /// How far each connection that can come loose has slipped (`sim_core::Loose::slipped`); none in an older snapshot.
    #[serde(default)]
    slipped: Vec<f64>,
    /// `Machine::breakage`.
    #[serde(default)]
    breakage: Vec<f64>,
    heated: Vec<HeatedPart>,
    obstacles: Vec<Obstacle>,
    clearance: f64,
    least_clearance: f64,
    contact: Option<Contact>,
    #[serde(default)]
    own: Option<crate::collision::SelfClearance>,
    #[serde(default)]
    own_at: Option<f64>,
    crashed: bool,
    contact_force: f64,
    #[serde(default)]
    workpiece_force: f64,
    gaps: Vec<f64>,
    absorbed: f64,
    #[serde(default)]
    slosh: Option<crate::liquid::Slosh>,
    #[serde(default)]
    letting_go: Option<crate::letting_go::State>,
    #[serde(default)]
    grasp: Option<crate::grasp::Grasp>,
    /// Whether the next base step is tried whole, and the sizes its error is a share of (`Sim::step_tolerance`).
    #[serde(default)]
    whole: Option<(bool, Vec<f64>)>,
}

/// A path in place of the cycle (`[path]` of a config, see `with_path`): the text of a path file or a program
/// (`program::read`), the file name that says which reader takes it, and whether it is timed as fast as the motors allow.
#[derive(Debug, Clone, PartialEq)]
pub struct PathRun {
    pub file: String,
    pub program: String,
    pub time_optimal: bool,
    /// How the program is read: the config's `[program]`.
    pub reading: crate::program::Reading,
}

/// See `Sim::fed`.
type Fed = ((f64, Vec<f64>), usize, Vec<[f64; 2]>);

/// Why `Sim::plan_run` refused a path: its text does not read, or the controller cannot plan it.
#[derive(Debug)]
pub enum PathRunError {
    Read(crate::program::ProgramError),
    Plan(CommandError),
}

/// The config with `[path]` set: the analysis of the cycle runs this path (file name and text, as `--path FILE` reads
/// it) instead, timed within the axis limits or with `time_optimal` as fast as the motors allow. An optional table
/// (`analysis::RATINGS_BEYOND_DEFAULT`): a config without it runs its cycle.
pub fn with_path(cfg: &Config, file: &str, program: &str, time_optimal: bool) -> Result<Config, ConfigError> {
    let mut path = toml::Table::new();
    path.insert("file".into(), file.into());
    path.insert("program".into(), program.into());
    path.insert("time_optimal".into(), time_optimal.into());
    let mut out = cfg.clone();
    out.table_mut().insert("path".into(), toml::Value::Table(path));
    Ok(out)
}

/// The config's `[path]` (`with_path`), `None` without it or with no program text.
fn path_run(cfg: &Config) -> Result<Option<PathRun>, ConfigError> {
    let text = |key: &str| -> Result<String, ConfigError> {
        let path = format!("path.{key}");
        Ok(cfg
            .get(&path)
            .ok()
            .map(|v| v.as_str().map(str::to_string).ok_or(ConfigError::Type(path)))
            .transpose()?
            .unwrap_or_default())
    };
    let program = text("program")?;
    if program.trim().is_empty() {
        return Ok(None);
    }
    let time_optimal = cfg.get("path.time_optimal").is_ok() && cfg.bool("path.time_optimal")?;
    let reading = crate::program::Reading::of(cfg)?;
    Ok(Some(PathRun { file: text("file")?, program, time_optimal, reading }))
}

/// Whether the parts warm with their losses: effects.part_heating, or effects.thermal_feedback, which needs their
/// temperatures.
pub fn heats(cfg: &Config) -> Result<bool, ConfigError> {
    Ok(cfg.bool("effects.part_heating")? || cfg.bool("effects.thermal_feedback")?)
}

/// effects.thermal_warm_start; a config without the key (one written before 13 November 2026) starts cold.
fn warm_start(cfg: &Config) -> Result<bool, ConfigError> {
    Ok(cfg.get("effects.thermal_warm_start").is_ok() && cfg.bool("effects.thermal_warm_start")?)
}

pub(crate) const MAX_SUBSTEPS: i64 = 1000;

/// The base step, its sub-steps and the error up to which it is taken whole (`Sim::step_tolerance`; a config without the
/// key, one written before 24 December 2026, never does).
fn timing(cfg: &Config) -> Result<(f64, u32, f64), ConfigError> {
    let substeps = cfg.positive("sim.substeps")?;
    // The configs ship 2 to 4; a huge count (1e30 saturated to 4e9 a step) made every step hang.
    if substeps.fract() != 0.0 || substeps > MAX_SUBSTEPS as f64 {
        return Err(ConfigError::Invalid("sim.substeps".into()));
    }
    let key = "sim.step_tolerance";
    let tolerance = if cfg.get(key).is_ok() { cfg.non_negative(key)? } else { 0.0 };
    Ok((cfg.positive("sim.dt_s")?, substeps as u32, tolerance))
}

/// A config file for a machine, as a front end loads it. The machine's default config is the schema: a key
/// it does not have is refused by name, so that a misspelt key cannot pass silently. `[bounds]` has its own
/// check (`analysis::bounds`), and a rating that the default config leaves out may be there.
pub fn load_config(entry: &MachineEntry, text: &str) -> Result<Config, ConfigError> {
    let mut cfg = Config::parse(text)?;
    let schema = schema(entry, &cfg)?;
    cfg.check_keys(&schema, crate::analysis::RATINGS_BEYOND_DEFAULT)?;
    // Whether a key is a count comes from its type in the machine's own config, not from how the file wrote the number.
    cfg.floats_as_in(&schema);
    Ok(cfg)
}

/// `Config::set_text` on a config of `entry`, which also adds a key the config has not got where a file of it may have
/// it (`load_config`): a motor's own value of a shared key (`drive.<id>.velocity_kp_nm_s_rad`), a key of
/// `analysis::RATINGS_BEYOND_DEFAULT`. A misspelt key is refused as by `set_text`.
pub fn set_config_text(entry: &MachineEntry, cfg: &mut Config, assignment: &str) -> Result<(), ConfigError> {
    match cfg.set_text(assignment) {
        // `Unknown`: a key inside a table that is set as a whole, which the schema may still have.
        Err(ConfigError::Missing(_) | ConfigError::Unknown(_)) => {
            added(entry, cfg, |cfg, schema, optional| cfg.set_text_within(assignment, schema, optional))
        }
        done => done,
    }
}

/// Adds a key with `add`, given the keys a file may have. The motors' own tables are asked for only where the key is none
/// of the others: they take the machine built (65 ms for the linkage of four arms), and a window's click waits for this.
fn added(
    entry: &MachineEntry,
    cfg: &mut Config,
    add: impl Fn(&mut Config, &Config, &[&str]) -> Result<(), ConfigError>,
) -> Result<(), ConfigError> {
    let optional = crate::analysis::RATINGS_BEYOND_DEFAULT;
    match add(cfg, &schema_with(entry, cfg, None)?, optional) {
        Err(ConfigError::Missing(_) | ConfigError::Unknown(_)) => add(cfg, &schema(entry, cfg)?, optional),
        done => done,
    }
}

/// `set_config_text` for `Config::set`.
pub fn set_config(entry: &MachineEntry, cfg: &mut Config, path: &str, value: toml::Value) -> Result<(), ConfigError> {
    match cfg.set(path, value.clone()) {
        Err(ConfigError::Missing(_) | ConfigError::Unknown(_)) => {
            added(entry, cfg, |cfg, schema, optional| cfg.set_within(path, value.clone(), schema, optional))
        }
        done => done,
    }
}

/// `Config::hint` with the keys `set_config_text` may add among those a misspelt one is near.
pub fn config_hint(entry: &MachineEntry, cfg: &Config, error: &ConfigError) -> Option<sim_core::ConfigHint> {
    let schema = schema(entry, cfg).unwrap_or_else(|_| entry.config());
    cfg.hint_within(error, &schema, crate::analysis::RATINGS_BEYOND_DEFAULT)
}

/// The keys a config for `entry` may have: its default config's, a proportional valve's, and a motor's own table (`[motor.<id>]` and the rest
/// of `catalog::PER_MOTOR_TABLES`) for every motor of the machine `cfg` builds and any motor `cfg` gives one, with the
/// shared table's keys, though the default has none for that motor (a seven-joint URDF on the arm whose default has six).
/// An id of a table that the machine built from `cfg` has no motor of is refused (`ConfigError::Invalid` with
/// `<table>.<id>`), so a misspelt one is not silently unread. Where `cfg` does not build, the ids are not checked here:
/// building it reports that error itself.
pub fn schema(entry: &MachineEntry, cfg: &Config) -> Result<Config, ConfigError> {
    let motors = crate::catalog::resolve(entry, cfg)
        .and_then(|resolved| (entry.build)(&resolved))
        .ok()
        .map(|machine| machine.motors().iter().map(|m| m.id.to_string()).collect());
    schema_with(entry, cfg, motors)
}

/// `schema` for a machine with `motors`; where they are not known, with the tables `cfg` gives a motor, unchecked.
fn schema_with(entry: &MachineEntry, cfg: &Config, motors: Option<Vec<String>>) -> Result<Config, ConfigError> {
    let default = entry.config();
    let mut all = default.table().clone();
    for table in crate::catalog::PER_MOTOR_TABLES {
        let Some(shared) = default.get(table).ok().and_then(|v| v.as_table()) else { continue };
        let own = cfg.get(table).ok().and_then(|v| v.as_table()).into_iter().flatten();
        // The tables `cfg` gives a motor, and one for every motor it could give one (what `set_within` may add).
        let mut ids: Vec<&str> = own.filter(|(_, v)| v.is_table()).map(|(id, _)| id.as_str()).collect();
        ids.extend(motors.iter().flatten().map(String::as_str).filter(|id| !id.is_empty()));
        ids.sort_unstable();
        ids.dedup();
        for id in ids {
            if !shared.contains_key(id) && motors.as_ref().is_some_and(|m| !m.iter().any(|m| m == id)) {
                return Err(ConfigError::Invalid(format!("{table}.{id}")));
            }
            let Some(tables) = all.get_mut(table).and_then(|v| v.as_table_mut()) else { continue };
            let keys = tables.entry(id).or_insert_with(|| toml::Value::Table(toml::Table::new()));
            // The default's own table for a motor names a few of its keys; a file may give it any of them.
            let Some(keys) = keys.as_table_mut() else { continue };
            for (key, value) in shared.iter().filter(|(_, v)| !v.is_table()) {
                keys.entry(key.clone()).or_insert_with(|| value.clone());
            }
        }
    }
    let text = toml::to_string(&all).map_err(|e| ConfigError::Parse(e.to_string()))?;
    crate::catalog::with_valve_keys(Config::parse(&text)?)
}

/// The configured start pose: one finite position per axis, within its range. A machine set up beyond its
/// stroke stands in its end stops, and one set up nowhere (NaN) has no state at all.
pub(crate) fn start_pose(cfg: &Config, machine: &dyn Machine) -> Result<Vec<f64>, ConfigError> {
    let pose = cfg.f64s("start.pose")?;
    if in_range(machine, &pose) { Ok(pose) } else { Err(ConfigError::Invalid("start.pose".into())) }
}

/// How often the run looks at the machine's own parts (`Sim::own_parts`), s: a look draws the machine's parts, which on
/// an arm costs about as much as a step. At 1 m/s the machine moves a millimetre in this time, the planned path's
/// spacing.
pub const OWN_PARTS_EVERY_S: f64 = 1e-3;

/// The faults of `cfg` for a machine built from it, and the machine without them that the controller plans with (a second
/// build of the config; none where there is no fault or the controller is told of them: `fault_options.controller_knows`).
/// What a fault of a config value rebuilds the plant from (the payload's mass, the air's temperature): the builder, the config as
/// the controller has it, and the values the plant has it at now (`plant_edits`).
struct Rebuild {
    build: fn(&Config) -> Result<Box<dyn Machine>, ConfigError>,
    cfg: Config,
    last: Vec<(String, Vec<f64>)>,
    /// The severities of the faults in steps of 0.05 (`steps`) the edits were last worked out for: the edits are looked for only
    /// when one of them moves, not at every step (a slider has some forty values to look through).
    steps_of: Vec<i64>,
}

/// Whether a config key holds gear ratios: a gearbox's own, or an arm's list of them.
fn is_ratio(key: &str) -> bool {
    key.ends_with(".ratio") || key.ends_with(".gear_ratios")
}

/// The gear ratios among `edits`.
fn ratios(edits: &[(String, Vec<f64>)]) -> Vec<(String, Vec<f64>)> {
    edits.iter().filter(|(key, _)| is_ratio(key)).cloned().collect()
}

impl Rebuild {
    /// Whether the plant now has another gear ratio than its config.
    fn regeared(&self) -> bool {
        self.last
            .iter()
            .filter(|(key, _)| is_ratio(key))
            .any(|(key, values)| numbers(&self.cfg, key).as_ref() != Some(values))
    }
}

/// The severities in steps of 0.05, as `plant_edits` takes them.
fn steps(injection: &crate::inject::Injection) -> Vec<i64> {
    injection.applied.iter().map(|s| (s * 20.0).round() as i64).collect()
}

/// The config without its faults: a change of what is left is a change of the machine or of its control.
fn sound(cfg: &Config) -> Config {
    cfg.without(&["fault", "fault_law", "fault_options", "maintenance"])
}

fn rebuild_of(
    entry: &MachineEntry,
    cfg: &Config,
    injection: &crate::inject::Injection,
    load: Option<Vec<(String, Vec<f64>)>>,
) -> Option<Rebuild> {
    let changes = load.is_some();
    let edits = plant_edits(injection, cfg, load.unwrap_or_default());
    (changes || !edits.is_empty()).then(|| Rebuild {
        build: entry.build,
        cfg: cfg.clone(),
        last: edits,
        steps_of: steps(injection),
    })
}

/// The config values the plant has with the faults as they are set (`Injection::applied`, in steps of 0.05 so that a ramp
/// rebuilds the machine at most 20 times): the payload's mass times 1 + severity × the law's share, the ambient temperature
/// plus severity × the law's rise. Where the config has no such value, the fault has none to change. All of it on top of
/// `edits`, what hangs on the tool changer.
fn plant_edits(
    injection: &crate::inject::Injection,
    cfg: &Config,
    mut edits: Vec<(String, Vec<f64>)>,
) -> Vec<(String, Vec<f64>)> {
    for (fault, &severity) in injection.faults.iter().zip(&injection.applied) {
        let stepped = (severity * 20.0).round() / 20.0;
        let share = fault.full * stepped;
        // (the keys it changes, the factor on each and what is added to it)
        let (keys, factor, rise): (Vec<String>, f64, f64) = match (fault.part.as_str(), fault.kind.as_str()) {
            ("payload", "mass_error") => {
                let table =
                    ["mass", "arm", "platform"].into_iter().find(|t| cfg.f64(&format!("{t}.payload_kg")).is_ok());
                (table.map(|t| format!("{t}.payload_kg")).into_iter().collect(), 1.0 + share, 0.0)
            }
            ("ambient", "rise") => (vec!["thermal_feedback.ambient_c".to_string()], 1.0, share),
            ("ambient", "drop") => (vec!["thermal_feedback.ambient_c".to_string()], 1.0, -share),
            // The belts' build errors: the pretension by the amount worked out for the machine (`inject::belt_change`).
            ("belt", "tooth_short" | "tooth_long" | "tensioner_stuck") => {
                (vec!["belt.pretension_n".to_string()], 1.0, share)
            }
            // The payload's centre of gravity further from the platform's centre, as far as the machine has a value for it.
            ("payload", "cog_shift") => (vec!["mass.payload_offset_m".to_string()], 1.0 + share, 0.0),
            // Every force the process gives, whichever axes the machine names them by.
            ("process", "force_spike") => {
                let forces = cfg.leaves().into_iter().map(|l| l.0).filter(|k| k.starts_with("process.force"));
                (forces.collect(), 1.0 + share, 0.0)
            }
            // Wear and failures (`wear.toml`): each group of values by the law's factor at severity 1 (from 1 at severity 0), or
            // with the amount added; a failure with no half (`discrete`) has all of it from severity 0.5.
            (part, kind) => match crate::wear::resolve(part, kind) {
                Some((rule, selector)) => {
                    let level = if rule.discrete { f64::from(severity >= 0.5) } else { stepped };
                    for (i, group) in rule.groups().iter().enumerate() {
                        let law = if i == 0 { fault.full } else { crate::inject::law(cfg, &group.law).unwrap_or(1.0) };
                        let (factor, rise) = group.change(law, level);
                        change(&mut edits, cfg, group.keys_in(cfg, selector), factor, rise);
                    }
                    continue;
                }
                None => continue,
            },
        };
        change(&mut edits, cfg, keys, factor, rise);
    }
    edits
}

/// `cfg` with the values of `edits`.
fn edited(cfg: &Config, edits: &[(String, Vec<f64>)]) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    for (key, values) in edits {
        let list = cfg.get(key).is_ok_and(toml::Value::is_array);
        let all = || toml::Value::Array(values.iter().map(|v| toml::Value::Float(*v)).collect());
        out.set(key, if list { all() } else { toml::Value::Float(values[0]) })?;
    }
    Ok(out)
}

/// `keys` of the config, each value times `factor` plus `rise`, on top of what `edits` already has for it.
fn change(edits: &mut Vec<(String, Vec<f64>)>, cfg: &Config, keys: Vec<String>, factor: f64, rise: f64) {
    for key in keys {
        let at = edits.iter().position(|e| e.0 == key);
        let Some(base) = at.map(|i| edits[i].1.clone()).or_else(|| numbers(cfg, &key)) else { continue };
        // (A ratio of 1 is a coupling, no gearbox to fit the wrong one of.)
        let coupling = |v: f64| is_ratio(&key) && v == 1.0;
        let value = base.iter().map(|&v| if coupling(v) { v } else { v * factor + rise }).collect();
        match at {
            Some(i) => edits[i].1 = value,
            None => edits.push((key, value)),
        }
    }
}

/// A config value that is a number or a list of them.
fn numbers(cfg: &Config, key: &str) -> Option<Vec<f64>> {
    cfg.f64(key).map(|v| vec![v]).or_else(|_| cfg.f64s(key)).ok()
}

/// The axes' switches (`Switches::from_config`), read off a machine of their own.
fn switches_of(entry: &MachineEntry, cfg: &Config) -> Result<crate::switches::Switches, ConfigError> {
    if crate::switches::Switches::unused(cfg) {
        return Ok(Default::default());
    }
    crate::switches::Switches::from_config(cfg, (entry.build)(cfg)?.as_ref())
}

/// Sets a fault the controller holds (a drive's, the supply's, the DC link's, the load encoder's, the fieldbus's) to
/// `severity`; false for a part the controller does not hold.
fn set_controller_fault(
    control: &mut Controller,
    machine: &dyn Machine,
    fault: &crate::inject::Fault,
    severity: f64,
) -> bool {
    match (crate::inject::drive_of(machine, &fault.part), fault.part.as_str()) {
        (Some(k), _) => control.set_drive_fault(k, &fault.kind, severity, fault.full),
        (None, "supply" | "dc_link") => control.set_supply_fault(&fault.kind, severity, fault.full),
        // (Its attraction on the guide is the plant's, `wear.toml`.)
        (None, "linear_motor") if fault.kind.starts_with("gap_") => {
            for k in (0..machine.motors().len()).filter(|&k| machine.motor_linear(k)) {
                control.set_drive_fault(k, &fault.kind, severity, fault.full);
            }
            true
        }
        (None, "brake") if fault.kind.ends_with("_late") => {
            control.brake_late[usize::from(fault.kind == "releases_late")] = severity * fault.full;
            true
        }
        (None, part) if crate::switches::PARTS.iter().any(|p| part.starts_with(p)) => {
            control.switches.set(part, &fault.kind, severity, fault.full)
        }
        // (A dirty scale is read where it lies: `Injection::scale_dirt`.)
        (None, part) if part.starts_with("load_encoder.") => true,
        (None, "load_encoder" | "fieldbus") => control.set_bus_fault(&fault.kind, severity, fault.full),
        _ => return false,
    };
    true
}

/// The state of the machine `old` on the rebuilt `machine` (`Machine::adopt_state`), with the `memory` the old one had with its faults on (without
/// them a skipped tooth is forgotten), which is there before the
/// state is read with it: an arm's inverse kinematics start from it, and a web's trim is in it. With `keep`, or where the state stays as it
/// was, the memory stays: its gears and frictions stick where they stuck. On another machine it is the new one's.
fn taken_over(machine: &mut dyn Machine, memory: &[f64], old: &dyn Machine, state: &[f64], keep: bool) -> Vec<f64> {
    let fresh = machine.memory();
    if fresh.len() == memory.len() {
        machine.set_memory(memory);
        let adopted = machine.adopt_state(old, state);
        if keep || adopted == state {
            machine.set_memory(memory);
            return adopted;
        }
        machine.set_memory(&fresh);
    }
    machine.adopt_state(old, state)
}

/// `[tool_changer]`, once the machine can be built with everything that may hang on it: `sync_plant` would leave the plant
/// as it was without a word.
fn changer_of(
    entry: &MachineEntry,
    cfg: &Config,
    machine: &dyn Machine,
) -> Result<Option<crate::tool_changer::Changer>, ConfigError> {
    let Some(changer) = crate::tool_changer::Changer::from_config(cfg)? else { return Ok(None) };
    for load in changer.whole_loads() {
        let built = (entry.build)(&edited(cfg, &changer.edits(load))?)?;
        if built.state_len() != machine.state_len() {
            return Err(ConfigError::Part("tool-changer-not-with", entry.id.into()));
        }
    }
    Ok(Some(changer))
}

fn injection_of(
    entry: &MachineEntry,
    cfg: &Config,
    machine: &dyn Machine,
) -> Result<(crate::inject::Injection, Option<Box<dyn Machine>>), ConfigError> {
    let injection = crate::inject::Injection::from_config(cfg, machine, || (entry.build)(cfg))?;
    if !injection.elements.is_empty() {
        // On a copy: whether the machine takes a transmission error at its carriage.
        let mut copy = (entry.build)(cfg)?;
        let (mut state, mut torque) = (Vec::new(), vec![0.0; copy.motors().len()]);
        copy.equilibrium(&start_pose(cfg, machine)?, &mut state, &mut torque);
        for (fault, element) in &injection.elements {
            let part = &injection.faults[*fault].part;
            crate::disturb::check(copy.as_mut(), &state, part, std::slice::from_ref(element))?;
        }
    }
    // The plant the faults make at their full severity has to be one: `sync_plant` would leave the healthy one without a word.
    let mut grown = injection.clone();
    grown.applied = grown.faults.iter().map(|f| f.severity).collect();
    if let Some(grown) = rebuild_of(entry, cfg, &grown, None) {
        let plant = edited(cfg, &grown.last).and_then(|cfg| (entry.build)(&cfg));
        let keys: Vec<&str> = grown.last.iter().map(|(key, _)| key.as_str()).collect();
        // (And with another ratio the same motor angles have to be another pose: an arm takes one joint's ratio from its list, not from
        // `gearbox.4`. Asked of a machine of its own, as an arm starts its next inverse from the last.)
        let (sound, start) = ((entry.build)(cfg)?, start_pose(cfg, machine)?);
        let mut angle = vec![0.0; sound.motors().len()];
        sound.inverse(&start, &mut angle);
        angle.iter_mut().for_each(|a| *a += 0.1);
        let stands = |m: &dyn Machine| {
            let mut pose = vec![0.0; start.len()];
            m.forward(&angle, &mut pose);
            pose
        };
        let other = |p: &dyn Machine| !grown.regeared() || stands(p) != stands(sound.as_ref());
        if !plant.is_ok_and(|p| p.state_len() == machine.state_len() && other(p.as_ref())) {
            return Err(ConfigError::Part("error-fault-no-such-plant", keys.join(", ")));
        }
    }
    let model = if injection.is_empty() || injection.controller_knows { None } else { Some((entry.build)(cfg)?) };
    Ok((injection, model))
}

/// How far each connection of `machine` that can come loose has slipped.
fn slipped(machine: &dyn Machine) -> Vec<f64> {
    machine.loose().iter().map(|(_, l)| l.slipped).collect()
}

/// Gives the connections of a machine all that those of another build of it have come to (limit, play, slip), so that it
/// stands where that one stands and a limit that is still the same has not fallen.
fn hand_loose(machine: &mut dyn Machine, old: &dyn Machine) {
    for (l, (_, was)) in machine.loose_mut().into_iter().zip(old.loose()) {
        *l = sim_core::Loose { end: l.end, geared: l.geared, pin_lever: l.pin_lever, tooth: l.tooth, ..*was };
    }
}

/// Gives the connections of a machine what a snapshot's have slipped (`slipped`).
fn hand_slipped(machine: &mut dyn Machine, slipped: &[f64]) {
    machine.loose_mut().into_iter().zip(slipped).for_each(|(l, s)| l.slipped = *s);
}

fn strength_of(
    cfg: &Config,
    machine: &dyn Machine,
    state: &[f64],
) -> Result<Option<crate::strength::Strength>, ConfigError> {
    crate::strength::Strength::new(cfg, machine.frame_momentum(state).map_or([0.0, 0.0, -9.80665], |f| f.gravity))
}

impl Sim {
    /// The machine at rest at its configured start pose.
    pub fn new(entry: &MachineEntry, cfg: &Config) -> Result<Self, ConfigError> {
        crate::analysis::heavy("Sim::new");
        // Parts the config names bring their catalogue values; the caller's config keeps the names.
        let (resolved, mut machine) = crate::catalog::build_resolved(entry, cfg)?;
        let cfg = &resolved;
        let (injection, mut model) = injection_of(entry, cfg, machine.as_ref())?;
        let changer = changer_of(entry, cfg, machine.as_ref())?;
        let rebuild = rebuild_of(entry, cfg, &injection, changer.as_ref().map(|_| Vec::new()));
        let (dt, substeps, step_tolerance) = timing(cfg)?;
        let start = start_pose(cfg, machine.as_ref())?;
        let min_clearance = cfg.non_negative("profile.min_clearance_m")?;
        let min_own_clearance = crate::collision::own_limit(cfg)?;
        let mut state = Vec::new();
        let mut torque = vec![0.0; machine.motors().len()];
        machine.equilibrium(&start, &mut state, &mut torque);
        let build = || (entry.build)(cfg);
        let own_parts =
            crate::collision::PlanCheck::at_start(min_own_clearance, machine.as_ref(), &state, &start, build)?;
        let mut control = Controller::new(cfg, machine.as_ref(), &state)?;
        let budgets = control.cycle_budgets(cfg, model.as_deref_mut().unwrap_or(machine.as_mut()), carry)?;
        control.set_cycle_budgets(budgets);
        let limit_violations = check_limits(machine.as_ref(), &control.motor_drives(machine.as_ref()));
        let workpiece = crate::press::Workpiece::from_config(cfg, machine.as_ref())?;
        let (heated, part_heating) = (heated_parts(cfg, machine.as_ref())?, heats(cfg)?);
        let motors = torque.len();
        let strength = strength_of(cfg, machine.as_ref(), &state)?;
        let slosh = control.sloshes(cfg, machine.as_ref())?;
        let letting_go = crate::letting_go::LettingGo::from_config(cfg, machine.as_ref(), &injection)?;
        let grasp = crate::grasp::Grasp::from_config(cfg, machine.axes(), control.gripper_closed())?;
        let grips = cfg.get("effects.gripper_dynamics").is_ok();
        let path_force = crate::process::PathForce::of(cfg, machine.axes())?;
        let coupling = crate::coupling::Network::new(cfg, machine.as_ref(), &state, &torque, dt / f64::from(substeps))?;
        let mut sim = Self {
            guide_law: crate::analysis::guide_life_law(cfg),
            strength,
            slosh,
            letting_go,
            grasp,
            grips,
            rk: Rk4::new(state.len()),
            rk_joint: Rk4::new(state.len() + WINDING_STATES * motors + STEP_ENTRIES + coupling.len()),
            coupling,
            coupled_relaxing: Vec::new(),
            watched: Watched::default(),
            joint: Vec::new(),
            motor_buffers: std::array::from_fn(|_| vec![0.0; motors]),
            windings: Default::default(),
            loads: crate::disturb::Loads::new(cfg)?,
            tool_buffers: Default::default(),
            machine,
            control,
            state,
            torque,
            step: 0,
            dt,
            substeps,
            step_tolerance,
            whole: true,
            whole_steps: 0,
            step_start: Vec::new(),
            payload_attached: true,
            payload_share: 1.0,
            payload_energy: 0.0,
            crash_energy: 0.0,
            obstacle_energy: 0.0,
            injection,
            fault_energy: 0.0,
            rebuild,
            changer,
            load: None,
            sound: sound(cfg),
            sections: crate::carried::Sections::new(cfg)?,
            paths: vec![],
            model,
            pick_refused: None,
            limit_violations,
            heated,
            part_heating,
            thermal_feedback: cfg.bool("effects.thermal_feedback")?,
            learned: None,
            warm_start: warm_start(cfg)?,
            tally_stride: 1,
            losses: Vec::new(),
            space: crate::space::given(cfg)?,
            obstacles: crate::collision::obstacles(cfg)?,
            crash: cfg.bool("effects.crash")?,
            min_clearance,
            min_own_clearance,
            path: path_run(cfg)?,
            path_force,
            fed: Default::default(),
            cycle_limits: cycle_limits(cfg)?,
            clearance: f64::INFINITY,
            least_clearance: f64::INFINITY,
            contact: None,
            own_parts,
            own_at: None,
            crashed: false,
            contact_force: 0.0,
            workpiece,
            workpiece_force: 0.0,
            gaps: Vec::new(),
            approach_state: Vec::new(),
            pushes: Vec::new(),
            push_from: Vec::new(),
            on_workpiece: false,
            tool_push: false,
            absorbed: 0.0,
            cuts: 1,
            least_cuts: 1,
            refined_steps: 0,
            step_losses: Vec::new(),
        };
        sim.control.switches = switches_of(entry, cfg)?;
        // Homed on a bad switch from the start on, before the first command is planned from where the drives believe they stand.
        for (i, fault) in sim.injection.faults.iter().enumerate() {
            let severity = sim.injection.severity_at(i, 0.0);
            if severity > 0.0 && fault.part.starts_with(crate::switches::PARTS[0]) {
                sim.control.switches.set(&fault.part, &fault.kind, severity, fault.full);
                sim.control.home(sim.model.as_deref().unwrap_or(sim.machine.as_ref()), &start);
            }
        }
        sim.strength.iter().try_for_each(|s| s.check_signals(&sim.signal_infos()))?;
        if cfg.get("field_path").is_ok() {
            let mut scene = Scene::default();
            sim.scene(&mut scene);
            sim.paths = crate::carried::Route::read(cfg, &sim.signal_infos(), &scene.parts)?;
        }
        Ok(sim)
    }

    /// Injects a fault into the running simulation: `spec` is `PART:KIND[:SEVERITY[:START_S]]` as `--fault` takes it (severity 1
    /// where left out, the start at the time now), added to the faults `cfg` has marked `injected = true`, and the config applied
    /// (`reconfigure`). It replaces the injected faults of its part and kind that started before it, from its start (`Injection::severity_at`); the
    /// config's own faults and the slider's stay and layer with it. `cfg` is the config the
    /// simulation runs on and keeps the fault; a fault the machine refuses leaves both as they were.
    pub fn inject(&mut self, entry: &MachineEntry, cfg: &mut Config, spec: &str) -> Result<(), ConfigError> {
        let spec = crate::inject::Spec::parse(spec)
            .ok_or_else(|| ConfigError::Invalid(format!("fault {spec}: PART:KIND[:SEVERITY[:START_S]]")))?;
        let mut faults = cfg.array("fault").cloned().unwrap_or_default();
        let mut one = toml::Table::new();
        one.insert("part".into(), spec.part.clone().into());
        one.insert("kind".into(), spec.kind.clone().into());
        one.insert("severity".into(), spec.severity.into());
        let start = spec.start_s.unwrap_or_else(|| self.time());
        one.insert("start_s".into(), start.into());
        one.insert("injected".into(), true.into());
        // From now on the new one replaces the injected ones of its part and kind that started no later (`severity_at`): drop
        // them so a PLC ramping a fault every step does not grow the list (`fault_report` then lists the newest only).
        if start <= self.time() {
            let same = |f: &toml::Value| {
                let text = |k| f.get(k).and_then(toml::Value::as_str);
                let at = f.get("start_s").and_then(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)));
                f.get("injected").and_then(toml::Value::as_bool) == Some(true)
                    && text("part") == Some(spec.part.as_str())
                    && text("kind") == Some(spec.kind.as_str())
                    && at.is_some_and(|at| at <= start)
            };
            faults.retain(|f| !same(f));
        }
        faults.push(toml::Value::Table(one));
        let mut next = cfg.clone();
        crate::set_config_text(entry, &mut next, &format!("fault = {}", toml::Value::Array(faults)))?;
        // A fault set or cleared in the run changes the machine's stored energy with no work done (`fault_energy`).
        let before = self.stored_energy();
        self.take_over(entry, &next)?;
        self.fault_energy += self.stored_energy() - before;
        *cfg = next;
        Ok(())
    }

    /// Applies a changed config to the running simulation: parameters and effect switches take
    /// effect from the next step, without a restart. A config that differs in its faults alone is a fault set or cleared, and
    /// what it changes in the machine's stored energy, with no work done, is booked (`fault_energy`).
    pub fn reconfigure(&mut self, entry: &MachineEntry, cfg: &Config) -> Result<(), ConfigError> {
        let (before, was) = (self.stored_energy(), self.sound.clone());
        self.take_over(entry, cfg)?;
        if self.sound == was {
            self.fault_energy += self.stored_energy() - before;
        }
        Ok(())
    }

    /// The machine's energy, asked without a trace: an arm's next inverse starts from the last one.
    fn stored_energy(&mut self) -> f64 {
        let (memory, energy) = (self.machine.memory(), self.machine.energy(&self.state));
        self.machine.set_memory(&memory);
        energy
    }

    /// `reconfigure` with the machine's energy not booked; the drives' (`Controller::fault_jump`) is.
    fn take_over(&mut self, entry: &MachineEntry, cfg: &Config) -> Result<(), ConfigError> {
        let (resolved, mut machine) = crate::catalog::build_resolved(entry, cfg)?;
        let cfg = &resolved;
        let (injection, model) = injection_of(entry, cfg, machine.as_ref())?;
        let (dt, substeps, step_tolerance) = timing(cfg)?;
        if dt != self.dt {
            // The step counter is the clock; a new base step would make time jump.
            return Err(ConfigError::Invalid("sim.dt_s".into()));
        }
        // Not used by a running simulation but for the own parts' joints, and a config it would not start with is
        // refused all the same.
        let start = start_pose(cfg, machine.as_ref())?;
        // Everything that can refuse the config runs before anything changes: a refused reload leaves the old sim.
        let mut heated = heated_parts(cfg, machine.as_ref())?;
        let part_heating = heats(cfg)?;
        let thermal_feedback = cfg.bool("effects.thermal_feedback")?;
        let warm_start = warm_start(cfg)?;
        let path = path_run(cfg)?;
        let (loads, switches) = (crate::disturb::Loads::new(cfg)?, switches_of(entry, cfg)?);
        let space = crate::space::given(cfg)?;
        let workpiece = crate::press::Workpiece::from_config(cfg, machine.as_ref())?;
        let (obstacles, crash, min_clearance) = (
            crate::collision::obstacles(cfg)?,
            cfg.bool("effects.crash")?,
            cfg.non_negative("profile.min_clearance_m")?,
        );
        let min_own_clearance = crate::collision::own_limit(cfg)?;
        // On a machine of their own: this one's state is adopted below, not taken at the start pose.
        let mut spare = (entry.build)(cfg)?;
        let (mut at, mut torque) = (Vec::new(), vec![0.0; spare.motors().len()]);
        spare.equilibrium(&start, &mut at, &mut torque);
        let build = || (entry.build)(cfg);
        let strength = strength_of(cfg, spare.as_ref(), &at)?;
        let network = crate::coupling::Network::new(cfg, spare.as_ref(), &at, &torque, dt / f64::from(substeps))?;
        // Never reinterpret stored elastic energy as another attachment.
        // Routes bind to the signal layout and part order at construction.
        if self.sound.get("field_path").ok() != cfg.get("field_path").ok()
            || (!self.paths.is_empty() && self.sound != sound(cfg))
        {
            return Err(ConfigError::Invalid("field_path".into()));
        }
        if !network.compatible(&self.coupling) {
            return Err(ConfigError::Invalid("coupling".into()));
        }
        let mut own_parts =
            crate::collision::PlanCheck::at_start(min_own_clearance, spare.as_ref(), &at, &start, build)?;
        // A time-optimal cycle is timed anew, by a controller of its own.
        // The same one where the config differs in its faults alone: the controller plans on the machine without them.
        let sound = sound(cfg);
        let budgets = if sound == self.sound {
            self.control.kept_cycle_budgets()
        } else {
            Controller::new(cfg, spare.as_ref(), &at)?.cycle_budgets(cfg, spare.as_mut(), carry)?
        };
        let cycle_limits = cycle_limits(cfg)?;
        // The machine as it stands without its faults (they are set again below), so that a bent or broken one is not taken for
        // one of other kinematics; a state the new machine cannot take over is refused with the rest.
        let breakage = self.machine.breakage();
        // The plant as the new config's faults have it now, so that the state goes over once, from plant to plant: by way of the
        // healthy machine a wrong gearbox that stays would be fitted twice, each time at rest.
        let now = self.time();
        let mut grown = injection.clone();
        grown.applied = (0..grown.faults.len()).map(|i| injection.severity_at(i, now)).collect();
        let changer = changer_of(entry, cfg, machine.as_ref())?;
        let load = self.load.filter(|_| changer.is_some());
        let hangs = || changer.as_ref().map(|c| load.map_or_else(Vec::new, |l| c.edits(l)));
        let carried = match (&changer, load) {
            (Some(changer), Some(load)) => changer.carried(load),
            _ => (self.payload_attached, self.payload_share),
        };
        let (mut rebuild, mut plant) = (rebuild_of(entry, cfg, &grown, hangs()), None);
        if let Some(r) = &mut rebuild {
            match edited(cfg, &r.last).and_then(|cfg| (entry.build)(&cfg)) {
                Ok(built) if built.state_len() == machine.state_len() => plant = Some(built),
                // Not one that can be built on the way there: the config's, until `sync_plant` has one.
                _ => *r = rebuild_of(entry, cfg, &injection, hangs()).expect("the same faults"),
            }
        }
        let fitted = |r: &Option<Rebuild>| r.as_ref().filter(|r| r.regeared()).map(|r| ratios(&r.last));
        let geared = fitted(&self.rebuild) != fitted(&rebuild);
        // The same machine but for its faults goes on with what it keeps between steps (friction's anchors, teeth skipped).
        let same = sound == self.sound && !geared;
        let taking = plant.as_mut().unwrap_or(&mut machine).as_mut();
        hand_payload(taking, carried.0, carried.1);
        hand_slipped(taking, &slipped(self.machine.as_ref()));
        let (motors, memory) = (taking.motors().len(), self.machine.memory());
        let (mut before, mut after, mut speed) = (vec![0.0; motors], vec![0.0; motors], vec![0.0; motors]);
        let adopted = self.as_built(|sim| {
            sim.machine.motor_state(&sim.state, &mut before, &mut speed);
            taken_over(taking, &memory, sim.machine.as_ref(), &sim.state, same)
        });
        // (What is asked of it from here on, at other poses, moves where an inverse starts.)
        let memory = taking.memory();
        // As built again for the controller, which reads the machine with its payload on.
        hand_payload(taking, true, 1.0);
        // (Arms that no longer close round a platform have finite states and an energy that is none.)
        let stands =
            |machine: &dyn Machine, s: &[f64]| s.iter().all(|x| x.is_finite()) && machine.energy(s).is_finite();
        if !stands(taking, &adopted) && stands(self.machine.as_ref(), &self.state) {
            return Err(ConfigError::Part("error-state-not-adopted", entry.id.to_string()));
        }
        // The last fallible step; it changes the controller only once it has checked all it reads.
        self.control.apply_config(cfg, machine.as_ref())?;
        self.control.switches = switches;
        self.control.set_cycle_budgets(budgets);
        self.cycle_limits = cycle_limits;
        // The controller outlives the reconfigure, the machine and the faults' bookkeeping do not: the faults it holds go
        // back to none, so that one the new config drops or sets to 0 is gone from it too (`apply_faults` puts the rest back).
        self.control.fault_jump = 0.0;
        for (fault, &was) in self.injection.faults.iter().zip(&self.injection.applied) {
            // (A gate that has fired does not fire again because something else has changed.)
            let fired = fault.kind == "gate_glitch" && injection.faults.contains(fault);
            if was != 0.0 && !fired {
                set_controller_fault(&mut self.control, self.machine.as_ref(), fault, 0.0);
            }
        }
        own_parts.own = self.own_parts.own.take();
        self.own_parts = own_parts;
        let mut machine = plant.unwrap_or(machine);
        hand_payload(machine.as_mut(), carried.0, carried.1);
        let mut model = model;
        if let Some(model) = &mut model {
            hand_payload(model.as_mut(), self.payload_attached, self.payload_share);
        }
        self.state = adopted;
        machine.motor_state(&self.state, &mut after, &mut speed);
        for k in 0..motors {
            after[k] -= before[k];
        }
        // To or from a plant with the wrong gearbox: homed where it stands (`motors_rehomed`).
        if geared {
            self.control.motors_rehomed(&after);
        } else {
            self.control.motors_shifted(&after);
        }
        self.rk = Rk4::new(self.state.len());
        self.watched = Watched::default();
        // The sizes the states have had stay (`Rk4::error`): a reload that changes nothing is to change no step.
        let fresh = Rk4::new(self.state.len() + WINDING_STATES * motors + STEP_ENTRIES + self.coupling.len());
        let old = std::mem::replace(&mut self.rk_joint, fresh);
        if old.most.len() == self.rk_joint.most.len() {
            self.rk_joint.most = old.most;
        }
        self.motor_buffers = std::array::from_fn(|_| vec![0.0; motors]);
        self.loads = loads;
        self.limit_violations = check_limits(machine.as_ref(), &self.control.motor_drives(machine.as_ref()));
        // A part that is still there keeps its warmth.
        for part in &mut heated {
            part.rise = self.heated.iter().find(|old| old.part.id == part.part.id).map_or(0.0, |old| old.rise);
        }
        (self.heated, self.part_heating) = (heated, part_heating);
        self.thermal_feedback = thermal_feedback;
        (self.warm_start, self.path) = (warm_start, path);
        (self.space, self.obstacles, self.crash, self.min_clearance) = (space, obstacles, crash, min_clearance);
        self.min_own_clearance = min_own_clearance;
        self.strength = strength;
        self.workpiece = workpiece;
        let letting_go = crate::letting_go::LettingGo::from_config(cfg, machine.as_ref(), &injection)?;
        if let (Some(old), Some(new)) = (std::mem::replace(&mut self.letting_go, letting_go), &mut self.letting_go) {
            new.now = old.now;
        }
        let old = std::mem::replace(&mut self.slosh, self.control.sloshes(cfg, machine.as_ref())?);
        if let (Some(new), Some(old)) = (&mut self.slosh, old) {
            new.carry_on(old);
        }
        let closed = self.control.gripper_closed();
        let old = std::mem::replace(&mut self.grasp, crate::grasp::Grasp::from_config(cfg, machine.axes(), closed)?);
        if let (Some(new), Some(old)) = (&mut self.grasp, old) {
            new.carry_on(old);
        }
        self.grips = cfg.get("effects.gripper_dynamics").is_ok();
        let now = self.time();
        self.obstacles.iter_mut().for_each(|o| o.move_to(now));
        let limits: Vec<f64> = self.machine.loose().iter().map(|(_, l)| l.limit).collect();
        self.sound = sound;
        machine.set_memory(&memory);
        self.machine = machine;
        // The faults of the new config, each at the severity it has now (what the rebuilt machine is not yet at).
        let old = std::mem::replace(&mut self.injection, injection);
        self.model = model;
        self.rebuild = rebuild;
        (self.changer, self.load) = (changer, load);
        self.apply_faults_after(false, Some(&old));
        self.machine.set_breakage(&breakage);
        // What the new config has just broken off is not among the pieces kept (a break's event only adds what is missing).
        for (fault, &severity) in self.injection.faults.iter().zip(&self.injection.applied) {
            if severity > 0.0 && crate::inject::BREAKS.contains(&fault.kind.as_str()) {
                self.machine.fault_event(&mut self.state, &fault.part, &fault.kind, severity);
            }
        }
        // The run goes on: a connection the new config loosens lets go of what stands beyond its limit.
        for (l, was) in self.machine.loose_mut().into_iter().zip(limits).filter(|(l, was)| l.limit < *was) {
            l.fell_from = was;
        }
        self.feed_temperatures_back();
        self.fault_energy += std::mem::take(&mut self.control.fault_jump);
        (self.substeps, self.step_tolerance) = (substeps, step_tolerance);
        Ok(())
    }

    pub fn time(&self) -> f64 {
        self.step as f64 * self.dt
    }

    /// The payload as the plant has it (attached, share): as the controller holds it, unless a fault dropped it or keeps it.
    fn plant_payload(&self) -> (bool, f64) {
        // With a tool changer the plant's payload is all that hangs on it, whole.
        if let (Some(changer), Some(load)) = (&self.changer, self.load) {
            return changer.carried(load);
        }
        match &self.letting_go {
            _ if self.injection.dropped() => (false, 0.0),
            Some(l) => l.carried(self.payload_attached, self.payload_share),
            None => (self.payload_attached, self.payload_share),
        }
    }
    /// The share of the payload that is on the tool: the plant's, and one that slides on it, which `plant_payload` leaves out.
    fn payload_there(&self) -> f64 {
        match &self.letting_go {
            Some(l) if !self.injection.dropped() => l.there(self.payload_attached, self.payload_share).1,
            _ => self.plant_payload().1,
        }
    }
    fn hand_plant_payload(&mut self) {
        let (attached, share) = self.plant_payload();
        hand_payload(self.machine.as_mut(), attached, share);
    }

    /// `[tool_changer]` and what is on it now.
    pub fn on_changer(&self) -> Option<(&crate::tool_changer::Changer, Option<crate::tool_changer::Load>)> {
        self.changer.as_ref().map(|c| (c, self.load))
    }

    /// Puts on the plant what the controller has on the tool changer: a rebuild with another payload (`sync_plant`), whose
    /// change of energy is the payload's.
    fn sync_load(&mut self) {
        if self.changer.is_none() {
            return;
        }
        let twentieths = |share: f64| (20.0 * share).round() as i64;
        let (tool, on) = self.control.tool_on();
        let coupled = if tool == 0 { 0 } else { twentieths(on) };
        let load = Some([tool as i64, coupled, twentieths(self.payload_share)]);
        if load != self.load {
            self.load = load;
            let before = self.machine.energy(&self.state);
            self.sync_plant(false);
            self.hand_plant_payload();
            self.payload_energy += self.machine.energy(&self.state) - before;
        }
    }

    /// The part in a faulty gripper over the step that has ended (`letting_go`); what the machine loses with it is the fault's.
    fn let_go(&mut self) {
        let carried = self.plant_payload();
        let Some(l) = &mut self.letting_go else { return };
        l.step(self.machine.as_ref(), &self.state, &self.injection, self.payload_share, self.dt);
        if self.plant_payload() != carried {
            let before = self.machine.energy(&self.state);
            self.hand_plant_payload();
            self.fault_energy += self.machine.energy(&self.state) - before;
        }
    }

    /// Everything but the machine, to go back to with `restore`: a copy, as long as the simulation's state takes to copy.
    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            coupling: self.coupling.memory.clone(),
            control: self.control.clone(),
            state: self.state.clone(),
            memory: self.machine.memory(),
            torque: self.torque.clone(),
            step: self.step,
            payload_attached: self.payload_attached,
            payload_share: Some(self.payload_share),
            load: self.load,
            payload_energy: self.payload_energy,
            crash_energy: self.crash_energy,
            obstacle_energy: self.obstacle_energy,
            applied: self.injection.applied.clone(),
            fault_energy: self.fault_energy,
            slipped: slipped(self.machine.as_ref()),
            breakage: self.machine.breakage(),
            heated: self.heated.clone(),
            obstacles: self.obstacles.clone(),
            clearance: self.clearance,
            least_clearance: self.least_clearance,
            contact: self.contact.clone(),
            own: self.own_parts.own.clone(),
            own_at: self.own_at,
            crashed: self.crashed,
            contact_force: self.contact_force,
            workpiece_force: self.workpiece_force,
            gaps: self.gaps.clone(),
            absorbed: self.absorbed,
            slosh: self.slosh.clone(),
            letting_go: self.letting_go.as_ref().map(|l| l.now.clone()),
            grasp: self.grasp.clone(),
            whole: Some((self.whole, self.rk_joint.most.clone())),
        }
    }

    /// Back to a snapshot of a simulation of the same machine and config (this one, or one built as it was): its next
    /// steps are bit for bit those the snapshot's simulation took. A snapshot of another machine (other state, motor,
    /// part or obstacle counts) is refused and changes nothing. What a machine works out per step for its signals alone
    /// (a belt tooth jump's loss) reads as the machine has it until the next step: sample before restoring if the
    /// signals at the snapshot are wanted.
    pub fn restore(&mut self, s: &Snapshot) -> Result<(), ConfigError> {
        if !self.coupling.accepts(&s.coupling)
            || s.state.len() != self.state.len()
            || s.memory.len() != self.machine.memory().len()
            || s.torque.len() != self.torque.len()
            || !self.control.same_shape(&s.control)
            || s.heated.len() != self.heated.len()
            || s.obstacles.len() != self.obstacles.len()
            || s.applied.len() != self.injection.applied.len()
        {
            return Err(ConfigError::Invalid("snapshot".into()));
        }
        if self.outside().is_some_and(|o| self.pick_refused == Some(o.key())) {
            self.pick_refused = None;
        }
        self.watched = Watched::default();
        self.coupling.memory.clone_from(&s.coupling);
        self.pick_refused = self.outside().map(|o| o.key()).or(self.pick_refused);
        self.control = s.control.clone();
        self.state.clone_from(&s.state);
        self.torque.clone_from(&s.torque);
        (self.step, self.payload_energy, self.crash_energy) = (s.step, s.payload_energy, s.crash_energy);
        (self.fault_energy, self.obstacle_energy) = (s.fault_energy, s.obstacle_energy);
        // Each fault at the severity the snapshot had it.
        for (fault, (now, was)) in self.injection.faults.iter().zip(self.injection.applied.iter_mut().zip(&s.applied)) {
            if now != was {
                // (A drive's faults came back with the controller.)
                if !crate::inject::is_controller_part(self.machine.as_ref(), &fault.part) {
                    self.machine.set_fault(&fault.part, &fault.kind, *was);
                }
                *now = *was;
            }
        }
        self.load = s.load.filter(|_| self.changer.is_some());
        // The plant as the snapshot's faults made it (its payload's mass, its air), before the next step would.
        self.sync_plant(false);
        // (The state and the controller are the snapshot's plant's already: nothing to carry over from the machine before.)
        self.state.clone_from(&s.state);
        self.control = s.control.clone();
        self.loosen(false);
        self.machine.loose_mut().into_iter().for_each(|l| l.slipped = 0.0);
        hand_slipped(self.machine.as_mut(), &s.slipped);
        self.machine.set_breakage(&s.breakage);
        // Each part as this machine has it, warmed as the snapshot's (a deserialized one carries no part).
        for (mine, theirs) in self.heated.iter_mut().zip(&s.heated) {
            *mine = HeatedPart { part: std::mem::take(&mut mine.part), ..theirs.clone() };
        }
        self.obstacles.clone_from(&s.obstacles);
        (self.clearance, self.least_clearance, self.crashed) = (s.clearance, s.least_clearance, s.crashed);
        self.contact.clone_from(&s.contact);
        self.own_parts.own.clone_from(&s.own);
        self.own_at = s.own_at;
        self.gaps.clone_from(&s.gaps);
        (self.contact_force, self.absorbed) = (s.contact_force, s.absorbed);
        self.workpiece_force = s.workpiece_force;
        self.slosh = s.slosh.clone().or(self.slosh.take());
        if let (Some(l), Some(now)) = (&mut self.letting_go, &s.letting_go) {
            l.now = now.clone();
        }
        self.grasp = s.grasp.clone().or(self.grasp.take());
        if let Some((whole, most)) = s.whole.as_ref().filter(|(_, most)| most.len() == self.rk_joint.most.len()) {
            (self.whole, self.rk_joint.most) = (*whole, most.clone());
        }
        // The pushes are those of the next step, which works them out afresh; until then the restored state has none.
        self.pushes.clear();
        // What the machine keeps between steps, as `step` sets it.
        self.payload_attached = s.payload_attached;
        self.payload_share = s.payload_share.unwrap_or(if s.payload_attached { 1.0 } else { 0.0 });
        self.machine.set_memory(&s.memory);
        self.hand_plant_payload();
        self.machine.set_dwelling(self.control.dwell_progress().is_some());
        let fed = self.feed_force();
        self.machine.set_feed_force(fed.as_deref());
        self.machine.set_brake_engaged(self.plant_brake());
        self.feed_temperatures_back();
        if let Some(model) = &mut self.model {
            model.set_memory(&s.memory);
            hand_payload(model.as_mut(), self.payload_attached, self.payload_share);
            model.set_dwelling(self.control.dwell_progress().is_some());
            model.set_feed_force(fed.as_deref());
            model.set_brake_engaged(self.control.brake_engaged());
        }
        Ok(())
    }

    /// The command that runs the poses `points` of `plan_path` or `plan_program`: with the times of its feed moves where
    /// they are those of the last plan. `command` does the same to a `Command::Trajectory`; another simulation has to be
    /// given this one.
    pub fn planned_command(&self, points: Vec<(f64, Vec<f64>)>) -> Command {
        let fed = self.fed.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        match &*fed {
            Some((end, length, feeds)) if *length == points.len() && points.last() == Some(end) => {
                Command::FedTrajectory(points, feeds.clone())
            }
            _ => Command::Trajectory(points),
        }
    }

    pub fn command(&mut self, command: Command) -> Result<(), CommandError> {
        let command = match command {
            Command::Trajectory(points) => self.planned_command(points),
            other => other,
        };
        if let (Some(l), Command::Trajectory(_) | Command::FedTrajectory(..)) = (&mut self.learned, &command) {
            l.origin = Some(self.step);
        }
        if matches!(command, Command::StartCycle) && self.outside().is_none() {
            self.pick_refused = None;
        }
        let planner = self.model.as_deref().unwrap_or(self.machine.as_ref());
        // (A cycle's pass begins as the controller counts it, in `step`.)
        let path =
            matches!(command, Command::Trajectory(_) | Command::FedTrajectory(..) | Command::RatedTrajectory(..));
        let stops = matches!(command, Command::Stop | Command::Disable | Command::Halt(_));
        self.control.command(command, planner)?;
        if path {
            self.coupling.pass_begins(self.time(), false);
        } else if stops {
            self.coupling.pass_stops();
        }
        Ok(())
    }

    /// Puts the attachments' nodes at `rises` (`Network::rises`).
    pub(crate) fn warm_attachments(&mut self, rises: &[f64]) {
        let [angle, speed, ..] = &mut self.motor_buffers;
        self.machine.motor_state(&self.state, angle, speed);
        self.coupling.warm(rises, angle, speed);
    }

    /// What left the range its model holds in, the machine's state or an attachment's; from then on the run has no
    /// result.
    pub fn outside(&self) -> Option<crate::coupling::Outside> {
        // (A runaway attachment takes the machine with it: it is the one to name.)
        self.coupling.outside().or(self.watched.outside)
    }

    /// Refuses a run whose state has left the range its model holds in (`outside`). Asked by every study that steps a
    /// simulation, before it says anything about the run.
    pub fn check(&self) -> Result<(), ConfigError> {
        self.outside().map_or(Ok(()), |o| Err(o.error()))
    }

    /// The error a command or an analysis of this run ended with, with what left its range where that is why.
    pub fn told(&self, e: CommandError) -> ConfigError {
        self.check().err().filter(|own| own.key() == e.key).unwrap_or(ConfigError::Part(e.key, String::new()))
    }

    /// The machine's state after a step: numbers, and no more energy than it was given since the last look, every
    /// `WATCH_S`. A model integrated in steps too long for it makes energy from nowhere, and ever more of it.
    fn watch(&mut self) {
        if self.watched.outside.is_some() {
            return;
        }
        if let Some(x) = self.state.iter().find(|x| !x.is_finite()) {
            self.watched.outside = Some(Outside::new(What::Number, None, *x, [f64::NAN; 2]));
            return;
        }
        for power in self.control.drives.iter().map(|d| d.shaft_power * self.dt) {
            self.watched.work[0] += power;
            self.watched.work[1] += power.abs();
        }
        self.watched.steps += 1;
        if (self.watched.steps as f64) * self.dt < WATCH_S {
            return;
        }
        let given = self.payload_energy + self.fault_energy - self.crash_energy - self.coupling.work();
        let has = self.machine.energy(&self.state) - given;
        let [net, gross] = std::mem::take(&mut self.watched.work);
        self.watched.steps = 0;
        if let Some(had) = self.watched.had.replace(has) {
            let (made, most) = (has - had - net, WATCH_SHARE * gross + WATCH_FLOOR_J);
            if !(made <= most) {
                self.watched.outside = Some(Outside::new(What::Energy, None, made, [f64::NAN, most]));
            }
        }
    }

    /// Puts motor `k`'s drive in `mode`: torque or speed setpoints from an outside controller (`Controller::set_drive_mode`).
    pub fn set_drive_mode(&mut self, k: usize, mode: crate::DriveMode) -> Result<(), CommandError> {
        let planner = self.model.as_deref().unwrap_or(self.machine.as_ref());
        self.control.set_drive_mode(k, mode, planner, &self.state)
    }

    /// The config's `[path]` (`with_path`) planned from where the machine stands, as `sim-cli run --path` plans a file:
    /// one run at the axes' limits as a path, a program with feeds run by run (`plan_program`). `None` without one.
    pub fn plan_configured_path(&self) -> Option<Result<Vec<(f64, Vec<f64>)>, CommandError>> {
        Some(self.plan_run(self.path.as_ref()?).map_err(|e| match e {
            PathRunError::Read(e) => CommandError { key: e.key },
            PathRunError::Plan(e) => e,
        }))
    }

    /// The process force in the path's directions while a path moves at a feed, per axis (`process::PathForce`), with a
    /// force spike's values where one is injected.
    fn feed_force(&self) -> Option<Vec<f64>> {
        let (force, speed) = (self.path_force?, self.control.feeding()?);
        let edits = self.rebuild.as_ref().map_or(&[][..], |r| &r.last);
        let now = |key: &str, own: f64| edits.iter().find(|e| e.0 == key).map_or(own, |e| e.1[0]);
        let [t, n, a] = crate::process::KEYS;
        let force = [now(t, force.tangential), now(n, force.normal), now(a, force.axial)];
        Some(crate::process::PathForce::from_values(force).on(self.machine.axes(), speed))
    }

    /// How long the config's path takes without the limits over the cycle, where they slowed it to `points`, s.
    pub(crate) fn unslowed_path(&mut self, points: &[(f64, Vec<f64>)]) -> Option<f64> {
        let limits = self.cycle_limits.take()?;
        let without = self.plan_configured_path().and_then(Result::ok);
        self.cycle_limits = Some(limits);
        let (slowed, end) = (points.last()?.0, without?.last()?.0);
        (end < slowed).then_some(end)
    }

    /// `run` planned from where the machine stands (see `plan_configured_path`); a text that does not read is refused
    /// with the reader's error, which has the line.
    pub fn plan_run(&self, run: &PathRun) -> Result<Vec<(f64, Vec<f64>)>, PathRunError> {
        let start = self.control.planned_pos();
        let runs = crate::program::read_with(&run.file, &run.program, self.machine.axes(), start, &run.reading)
            .map_err(PathRunError::Read)?;
        match crate::program::as_path(&runs) {
            Some(pieces) => self.plan_path(pieces, run.time_optimal),
            None => self.plan_program(&runs, run.time_optimal),
        }
        .map_err(PathRunError::Plan)
    }

    /// The timing for a path from where the machine stands, to run with `Command::Trajectory`.
    /// A time-optimal path that comes nearer to an obstacle than `profile.min_clearance_m`, or touches one, is refused
    /// (`error-path-collision`), and so is one that brings two of the machine's own parts as near
    /// (`error-path-self-collision`); one timed within the axis limits is planned all the same, and `check_plan` tells.
    pub fn plan_path(
        &self,
        pieces: &[crate::path::Piece],
        time_optimal: bool,
    ) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
        let plan = |budgets: &_| self.control.plan_path(self.planner(), pieces, time_optimal, budgets);
        let points = self.within_cycle_limits(time_optimal, plan)?;
        self.refuse_near(&points, time_optimal)?;
        *self.fed.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = None;
        Ok(points)
    }

    /// The timing for a program (`program::read`) from where the machine stands (`Controller::plan_program`), refused
    /// as `plan_path` refuses a time-optimal path near an obstacle.
    pub fn plan_program(
        &self,
        runs: &[crate::program::Run],
        time_optimal: bool,
    ) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
        // The limits over the cycle may take another plan than the last one tried.
        let mut tried: Vec<Fed> = Vec::new();
        let plan = |budgets: &_| {
            let mut feeds = Vec::new();
            let points = self.control.plan_program(self.planner(), runs, time_optimal, budgets, &mut feeds)?;
            tried.extend(points.last().filter(|_| !feeds.is_empty()).map(|end| (end.clone(), points.len(), feeds)));
            Ok(points)
        };
        // With a feed of its own on every move no budget changes the plan.
        let timed = runs.iter().any(|run| run.feed.is_none() && !run.pieces.is_empty());
        let points = self.within_cycle_limits(time_optimal && timed, plan)?;
        self.refuse_near(&points, time_optimal)?;
        *self.fed.lock().unwrap_or_else(std::sync::PoisonError::into_inner) =
            tried.into_iter().find(|(end, length, _)| *length == points.len() && points.last() == Some(end));
        Ok(points)
    }

    /// What `plan` times, under budgets that keep the limits over the cycle where it is time-optimal and they are on.
    fn within_cycle_limits(
        &self,
        time_optimal: bool,
        mut plan: impl FnMut(&crate::control::cycle::Budgets) -> Result<Vec<(f64, Vec<f64>)>, CommandError>,
    ) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
        match self.cycle_limits.as_ref().filter(|_| time_optimal) {
            Some(cfg) => self.control.within_cycle_limits(cfg, self.planner(), plan),
            None => plan(&Vec::new()),
        }
    }

    /// `plan_path`'s refusal of a time-optimal plan that comes nearer than `profile.min_clearance_m` to an obstacle or
    /// brings two of the machine's own parts nearer than `collision::own_limit`, or touches; nothing to look at without obstacles or own parts.
    fn refuse_near(&self, points: &[(f64, Vec<f64>)], time_optimal: bool) -> Result<(), CommandError> {
        if !time_optimal || (self.obstacles.is_empty() && !self.own_parts.has_pairs()) {
            return Ok(());
        }
        let Some(check) = self.check_points(points) else { return Ok(()) };
        if check.clearance < self.min_clearance || check.contact.is_some() {
            return Err(CommandError { key: "error-path-collision" });
        }
        if check.own_fails(self.min_own_clearance) {
            return Err(CommandError { key: "error-path-self-collision" });
        }
        Ok(())
    }

    /// The path through `poses` checked against the obstacles before it runs, with the payload as it is now
    /// (`collision::check_path`), and the machine's own parts against each other (`PlanCheck::own`, joined as at the
    /// start pose). `None` without obstacles where nothing of the machine's own was checked.
    pub fn check_plan(&self, poses: &[Vec<f64>]) -> Option<crate::collision::PlanCheck> {
        if self.obstacles.is_empty() && !self.own_parts.has_pairs() {
            return None;
        }
        let mut check = self.own_parts.anew();
        crate::collision::check_path(self.machine.as_ref(), &self.obstacles, poses, &mut check);
        (!self.obstacles.is_empty() || check.own.is_some()).then_some(check)
    }

    /// `check_plan` for poses at times, s, run from now: a moving obstacle where it is then (`collision::check_timed`).
    pub fn check_points(&self, points: &[(f64, Vec<f64>)]) -> Option<crate::collision::PlanCheck> {
        if self.obstacles.is_empty() && !self.own_parts.has_pairs() {
            return None;
        }
        let mut check = self.own_parts.anew();
        crate::collision::check_timed(self.machine.as_ref(), &self.obstacles, points, self.time(), &mut check);
        (!self.obstacles.is_empty() || check.own.is_some()).then_some(check)
    }

    /// How far that planned path is from the pieces as given, at most.
    pub fn path_deviation(&self, pieces: &[crate::path::Piece], time_optimal: bool) -> Result<f64, CommandError> {
        self.control.path_deviation(self.planner(), pieces, time_optimal)
    }

    /// `path_deviation` per run of a program (`Controller::program_deviations`).
    pub fn program_deviations(
        &self,
        runs: &[crate::program::Run],
        time_optimal: bool,
    ) -> Result<Vec<f64>, CommandError> {
        self.control.program_deviations(self.planner(), runs, time_optimal)
    }

    /// One base step: the controller sets the windings' voltages, then windings and mechanics go through the step
    /// together (with the drives disabled, the mechanics alone without torque).
    pub fn step(&mut self) {
        // The temperatures the last step ended with; fed back here and not after the parts warm, so that the losses
        // the parts warmed with are those the machine reports after the step. Before the controller, whose model of the
        // machine this is: it saw those of a step earlier, which no snapshot holds.
        self.feed_temperatures_back();
        self.apply_faults(true);
        let place_loss = self.machine.motor_flux_loss(&self.state);
        for (k, drive) in self.control.drives.iter_mut().enumerate() {
            drive.faults.segment_loss = place_loss.get(k).copied().unwrap_or(0.0);
        }
        if self.control.drives.iter().any(crate::drive::Drive::weakened) {
            for (k, at) in self.motor_angles().into_iter().enumerate() {
                let share = self.control.drives[k].phase_share(self.control.drive_params_of(k), at);
                let faults = &mut self.control.drives[k].faults;
                faults.segment_loss = 1.0 - (1.0 - faults.segment_loss) * share;
            }
        }
        self.set_loads();
        self.mirror_model();
        let planner = self.model.as_deref().unwrap_or(self.machine.as_ref());
        let (before, per) = (self.control.cycle_passes(), self.control.profile_steps());
        if let Some(l) = self.learned.as_ref().filter(|_| self.step.is_multiple_of(per)) {
            l.offsets(self.step, per, &mut self.control.setpoint_offset);
        }
        self.control.update(self.step, planner, &self.state, &mut self.torque);
        if let Some(l) = &mut self.learned {
            let now = self.control.cycle_passes();
            // A path's origin is its command's. A stopped cycle has no pass.
            if !self.control.busy() {
                l.origin = None;
            } else if now != before && now >= 2 {
                l.origin = Some(self.step);
            }
        }
        self.unmirror_model();
        if !self.coupling.empty() {
            if self.control.cycle_passes() != before {
                self.coupling.pass_begins(self.time(), true);
            } else if !self.control.busy() {
                self.coupling.pass_ends(self.time(), self.control.fault.is_some());
            }
        }
        // (A setpoint is part of the machine's memory: after what the model gives back.)
        let c = &self.control;
        // With what is added to it (a step response, a learned correction), as the motors' loops have it.
        let offset = c.setpoint_offset.iter().any(|o| *o != 0.0);
        let moved: Option<Vec<f64>> =
            offset.then(|| c.set_pos.iter().zip(&c.setpoint_offset).map(|(p, o)| p + o).collect());
        let set_pos = moved.as_ref().unwrap_or(&c.set_pos);
        self.machine.set_tool_setpoint(c.enabled().then_some([set_pos, &c.set_vel, &c.set_acc]));
        // A pick the machine cannot make where the tool really is (a hook block that hangs inside the payload) is
        // refused as the cycle's segment is at load (`Machine::refuses_pick`), as the grip starts: the step the machine
        // would take its first share of the payload (all of it at once, or the first of the gripper's close time with
        // effects.gripper_time). The payload stays off and the gripper stops.
        // A part that has come out of the gripper (`grasp`) is gone until the next is gripped.
        let lost = self.grasp.as_ref().is_some_and(|g| g.lost());
        let mut share = if lost { 0.0 } else { self.control.payload_share() };
        if self.payload_share == 0.0 && share > 0.0 {
            let motors = self.machine.motors().len();
            let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
            self.machine.motor_state(&self.state, &mut angle, &mut speed);
            let mut tool = vec![0.0; self.machine.axes().len()];
            self.machine.forward(&angle, &mut tool);
            if let Some(why) = self.machine.refuses_pick(&tool) {
                self.pick_refused = Some(why);
                self.control.refuse_pick();
                share = 0.0;
            }
        }
        // With effects.gripper_time the share changes every step while the gripper acts, and with it the energy.
        let attached = self.control.payload_attached && !lost;
        if attached != self.payload_attached || share != self.payload_share {
            (self.payload_attached, self.payload_share) = (attached, share);
            let before = self.machine.energy(&self.state);
            self.hand_plant_payload();
            self.payload_energy += self.machine.energy(&self.state) - before;
            if let Some(model) = &mut self.model {
                hand_payload(model.as_mut(), self.payload_attached, self.payload_share);
            }
        }
        self.sync_load();
        self.machine.set_dwelling(self.control.dwell_progress().is_some());
        let fed = self.feed_force();
        self.machine.set_feed_force(fed.as_deref());
        self.control.step_brake(self.dt);
        self.machine.set_brake_engaged(self.plant_brake());
        for (k, &command) in self.control.valves.iter().enumerate() {
            self.machine.set_valve(k, command);
        }
        if let Some(model) = &mut self.model {
            model.set_dwelling(self.control.dwell_progress().is_some());
            model.set_feed_force(fed.as_deref());
            model.set_brake_engaged(self.control.brake_engaged());
            for (k, &command) in self.control.valves.iter().enumerate() {
                model.set_valve(k, command);
            }
        }
        if self.contact.is_none() && !self.obstacles.is_empty() {
            self.approach_state.clone_from(&self.state);
        }
        self.pushes();
        let disturbed = !self.loads.is_empty();
        let coupled = if self.coupling.empty() {
            1
        } else {
            let times = [self.time(), self.dt, self.dt / f64::from(self.substeps)];
            let relaxing = &mut self.coupled_relaxing;
            self.coupling.begin(self.machine.as_ref(), &self.state, &self.torque, times, relaxing)
        };
        self.cuts = (self.machine.substeps_wanted(&self.state, &self.torque, self.dt, self.substeps))
            .max(self.least_cuts)
            .max(coupled)
            .clamp(1, sim_core::MOST_CUTS);
        self.step_losses.clear();
        if self.control.enabled() {
            self.advance_with_windings();
        } else {
            // A disabled drive's torque (the iron's drag, `Drive::disabled_step`) is held over the step: its work is that
            // torque times the angle turned, which the drive's books take in place of the step start's speed.
            let dragged = self.control.drives.iter().any(|d| d.torque != 0.0).then(|| {
                let [angle, speed, ..] = &mut self.motor_buffers;
                self.machine.motor_state(&self.state, angle, speed);
                angle.clone()
            });
            if self.pushes.is_empty() && !disturbed && self.coupling.empty() && self.cuts == 1 {
                sim_core::advance(
                    self.machine.as_ref(),
                    &mut self.rk,
                    &mut self.state,
                    &self.torque,
                    self.dt,
                    self.substeps,
                );
            } else {
                self.advance_pushed();
            }
            if let Some(before) = dragged {
                let [angle, speed, ..] = &mut self.motor_buffers;
                self.machine.motor_state(&self.state, angle, speed);
                for ((d, a), b) in self.control.drives.iter_mut().zip(angle.iter()).zip(&before) {
                    if d.torque != 0.0 {
                        let work = d.torque * (a - b) / self.dt;
                        (d.shaft_power, d.emf_loss) = (work, -work);
                    }
                }
            }
        }
        if !self.coupling.empty() {
            let at = self.state.len() + WINDING_STATES * self.torque.len();
            let [angle, speed, ..] = &mut self.motor_buffers;
            self.machine.motor_state(&self.state, angle, speed);
            let end = (self.step + 1) as f64 * self.dt;
            self.coupling.accept(&self.joint[at..], angle, speed, end);
        }
        self.refined_steps += u64::from(self.cuts > 1);
        self.machine.after_step(&mut self.state, self.dt);
        let around: Vec<_> = self.obstacles.iter().filter(|o| !o.away).map(|o| o.aabb).collect();
        self.machine.fall(&self.state, self.dt, &around);
        if !self.injection.is_empty() {
            // What the friction of loose connections took over the step.
            let heat = |l: &mut sim_core::Loose| std::mem::take(&mut l.heat);
            self.fault_energy -= self.machine.loose_mut().into_iter().map(heat).sum::<f64>();
        }
        self.fault_energy += self.machine.take_fault_energy();
        if disturbed {
            // The slot before the pushes' (`advance_with_windings`): the work the load torque took out of the machine.
            let at = self.joint.len() - 2;
            self.fault_energy -= self.joint[at];
        }
        let taken = self.pushed();
        self.let_go();
        self.control.pressing.felt(self.workpiece_force);
        // The disturbances' force on the carriages where the step ended, for what is sampled after it.
        if self.loads.on_axes() {
            let motors = self.torque.len();
            let (mut angle, mut speed, mut rest) = (vec![0.0; motors], vec![0.0; motors], vec![0.0; motors]);
            self.machine.motor_state(&self.state, &mut angle, &mut speed);
            self.loads.stage(self.machine.as_mut(), &self.state, self.dt, &angle, &speed, &mut rest);
        }
        if !self.obstacles.is_empty() {
            self.check_obstacles();
        }
        if self.own_parts.has_pairs() {
            self.look_at_own_parts();
        }
        if let Some(contact) = &mut self.contact {
            self.absorbed += taken;
            contact.peak_force = contact.peak_force.max(self.contact_force);
            contact.impact_energy = contact.impact_energy.max(self.absorbed);
        }
        self.crashed = self.control.fault.is_some() && (self.crashed || self.obstacles.iter().any(|o| o.contact));
        if self.part_heating && !self.heated.is_empty() {
            // The loss at the end of the step, held over it: the exact answer of the first-order lag to a held input.
            self.losses.clear();
            let torque = self.machine_torque();
            self.machine.loss_powers(&self.state, &torque, &mut self.losses);
            for part in &mut self.heated {
                part.loss_power = self.losses[part.loss];
                let settled = part.resistance * part.loss_power;
                part.rise += (1.0 - (-self.dt / part.time_constant).exp()) * (settled - part.rise);
            }
        }
        self.watch();
        self.pick_refused = self.outside().map(|o| o.key()).or(self.pick_refused);
        self.step += 1;
        crate::analysis::stepped(self.dt);
    }

    /// The machine's own parts after a base step (`own_parts`), where `OWN_PARTS_EVERY_S` has passed since the last look
    /// or there was none. The pose said with a finding is the setpoint's.
    fn look_at_own_parts(&mut self) {
        let now = self.time();
        if self.own_at.is_some_and(|at| now - at < OWN_PARTS_EVERY_S) {
            return;
        }
        self.own_parts.look_at_own(self.machine.as_ref(), &self.state, &self.control.set_pos);
        self.own_at = Some(now);
    }

    /// Re-evaluate the actual body geometry, including the motion of the
    /// obstacle. An initial overlap has time zero. If several touch in the
    /// same step, the earliest contact wins, not the deepest penetration.
    fn first_hit(&self, obstacle: usize, end: f64) -> (f64, f64) {
        use crate::collision::Bodies;
        let mut object = self.obstacles[obstacle].clone();
        let mut trial = self.approach_state.clone();
        let mut gap = |f: f64| {
            for ((x, &a), &b) in trial.iter_mut().zip(&self.approach_state).zip(&self.state) {
                *x = a + (b - a) * f;
            }
            object.move_to(end - (1. - f) * self.dt);
            if object.away {
                return f64::INFINITY;
            }
            Bodies::of(self.machine.as_ref(), &trial).gap(&object.aabb).map_or(f64::INFINITY, |g| g.2)
        };
        let start = gap(0.);
        if start <= 0. {
            return (0., start);
        }
        let mut lo = 0.0;
        let mut hi = 1.0;
        // Resolution of 2^-20 of the base step on the interpolant.
        for _ in 0..20 {
            let f = (lo + hi) * 0.5;
            if gap(f) <= 0. {
                hi = f;
            } else {
                lo = f;
            }
        }
        (hi, start)
    }

    fn check_obstacles(&mut self) {
        let bodies = crate::collision::Bodies::of(self.machine.as_ref(), &self.state);
        // The step counter moves on after this check. Retain the gap buffer.
        let end = (self.step + 1) as f64 * self.dt;
        self.gaps.clear();
        for obstacle in &mut self.obstacles {
            obstacle.move_to(end);
            let gap = bodies.gap(&obstacle.aabb).filter(|_| !obstacle.away).map_or(f64::INFINITY, |g| g.2);
            obstacle.contact = gap <= 0.0;
            self.gaps.push(gap);
        }
        self.clearance = self.gaps.iter().copied().fold(f64::INFINITY, f64::min);
        self.least_clearance = self.least_clearance.min(self.clearance);
        if self.clearance > 0. || self.contact.is_some() {
            return;
        }
        let hit = self
            .gaps
            .iter()
            .enumerate()
            .filter(|(_, gap)| **gap <= 0.)
            .map(|(i, _)| (i, self.first_hit(i, end)))
            .min_by(|a, b| a.1.0.total_cmp(&b.1.0));
        if let Some((obstacle, (f, start))) = hit {
            let n = self.machine.axes().len();
            let (mut pose, mut vel) = (vec![0.; n], vec![0.; n]);
            self.machine.tool_state(&self.approach_state, &mut pose, &mut vel);
            let speed = if self.obstacles[obstacle].motion.is_some() && start.is_finite() {
                ((start - self.gaps[obstacle]) / self.dt).max(0.)
            } else {
                vel.iter().map(|v| v * v).sum::<f64>().sqrt()
            };
            for (a, &b) in self.approach_state.iter_mut().zip(&self.state) {
                *a += (b - *a) * f;
            }
            self.machine.tool_state(&self.approach_state, &mut pose, &mut vel);
            let time = end - (1. - f) * self.dt;
            self.contact =
                Some(Contact { time, pose, speed, obstacle, peak_force: self.contact_force, impact_energy: 0. });
        }
    }

    /// effects.crash: the obstacles' pushes over the coming step (`Push`), for each obstacle a part comes within
    /// `PUSH_RANGE` of. The depth and its slopes are those of the rigid kinematics at the motors' angles (`forward`,
    /// then `equilibrium`), so that the push is a spring on the motors' angles, which the step integrates with the rest.
    /// A machine that takes a force at its tool (`Machine::set_tool_force`) is pushed there: the push's slopes are then
    /// the clearance's along the tool's coordinates, its depth the clearance of the parts where they are, its force the
    /// generalised force of the contact on them (its virtual work per unit of each, wherever on the moving parts it
    /// touches), worked out at every stage of the integration, and a load on a soft belt stops at the obstacle's face.
    /// A machine without it is pushed at its
    /// motors through the rigid kinematics, so that a load on a soft transmission swings on into the obstacle by the
    /// transmission's give. Either way the work the pushes take is the budget's crash row.
    fn pushes(&mut self) {
        self.pushes.clear();
        self.on_workpiece = false;
        let (axes, contact) = (self.machine.axes().len(), self.machine.contact_axes());
        let swung = match (self.swung(), self.slid()) {
            (Some(a), Some(b)) => Some(a.iter().zip(b).map(|(a, b)| a + b).collect()),
            (a, b) => a.or(b),
        };
        // The probe also clears the force of the last step.
        let slides = self.letting_go.as_ref().is_some_and(|l| l.slides());
        let pushed = self.crash || self.workpiece.is_some() || self.slosh.is_some() || slides || self.grasp.is_some();
        let tool_route = pushed && self.machine.set_tool_force(&vec![0.0; contact]);
        self.tool_push = false;
        let near: Vec<usize> = (0..self.obstacles.len())
            .filter(|&k| self.crash && self.gaps.get(k).is_some_and(|g| *g < PUSH_RANGE))
            .collect();
        let workpiece =
            self.workpiece.as_ref().filter(|w| -depth_in(w, self.machine.as_ref(), &self.state) < PUSH_RANGE);
        if near.is_empty() && workpiece.is_none() && swung.is_none() {
            return;
        }
        let machine = self.machine.as_ref();
        let motors = machine.motors().len();
        let dim = if tool_route { contact } else { motors };
        let (mut angle, mut speed) = (vec![0.0; dim.max(motors)], vec![0.0; dim.max(motors)]);
        if tool_route {
            machine.contact_state(&self.state, &mut angle[..contact], &mut speed[..contact]);
        } else {
            machine.motor_state(&self.state, &mut angle, &mut speed);
        }
        angle.truncate(dim);
        // The liquid's and the grip's force on the tool's axes by its virtual work on these coordinates.
        if let Some(force) = swung {
            let place = |at: &[f64]| -> Vec<f64> {
                let mut tool = vec![0.0; axes];
                if tool_route {
                    machine.contact_tool(&self.state, at, &mut tool);
                } else {
                    machine.forward(at, &mut tool);
                }
                tool
            };
            let slope = (0..dim).map(|m| {
                let mut at = angle.clone();
                at[m] += SLOPE_STEP;
                let up = place(&at);
                at[m] -= 2.0 * SLOPE_STEP;
                let moved = up.iter().zip(place(&at)).map(|(u, d)| (u - d) / (2.0 * SLOPE_STEP));
                force.iter().zip(moved).map(|(f, by)| f * by).sum()
            });
            let slope: Vec<f64> = slope.collect();
            if slope.iter().all(|s| s.is_finite()) {
                let (depth, stiffness, damping, rate) = (0.0, 0.0, 0.0, 0.0);
                self.pushes.push(Push { depth, slope, stiffness, damping, rate, curve: Vec::new(), held: true });
            }
        }
        let (mut tool, mut state, mut torque) = (vec![0.0; axes], Vec::new(), vec![0.0; motors]);
        let mut gaps_at = |at: &[f64]| -> Vec<f64> {
            if tool_route {
                machine.contact_placed(&self.state, at, &mut state);
            } else {
                machine.forward(at, &mut tool);
                machine.equilibrium(&tool, &mut state, &mut torque);
            }
            let own = workpiece.map(|w| -depth_in(w, machine, &state));
            if near.is_empty() {
                return own.into_iter().collect();
            }
            let gap = |&k: &usize| -crate::collision::shared_depth(machine, &state, &self.obstacles[k].aabb);
            near.iter().map(gap).chain(own).collect()
        };
        // At the tool the depth is that of the parts where they are (the clearance after the last step), not where the
        // rigid kinematics put them about the tool: a payload on a leaning axis stands back from its tool point by the
        // lean, and is held at its face where it touches.
        let depths: Vec<f64> = if tool_route {
            let own = workpiece.map(|w| depth_in(w, machine, &self.state));
            let depth = |&k: &usize| crate::collision::shared_depth(machine, &self.state, &self.obstacles[k].aabb);
            near.iter().map(depth).chain(own).collect()
        } else {
            gaps_at(&angle).into_iter().map(|g| -g).collect()
        };
        // The workpiece's behind the obstacles'.
        let mut slopes = vec![vec![0.0; dim]; depths.len()];
        for m in 0..if depths.is_empty() { 0 } else { dim } {
            let mut at = angle.clone();
            at[m] += SLOPE_STEP;
            let up = gaps_at(&at);
            at[m] -= 2.0 * SLOPE_STEP;
            let down = gaps_at(&at);
            for (j, slope) in slopes.iter_mut().enumerate() {
                slope[m] = (up[j] - down[j]) / (2.0 * SLOPE_STEP);
            }
        }
        let own = workpiece.and_then(|w| Some((w, depths.last().copied()?, slopes.last().cloned()?)));
        for ((&k, depth), slope) in near.iter().zip(depths).zip(slopes) {
            let Obstacle { stiffness, damping, velocity, .. } = self.obstacles[k];
            // The clearance as the obstacle alone goes on for a moment and back.
            let after = |t: f64| {
                let mut there = self.obstacles[k].aabb;
                there.centre = std::array::from_fn(|i| there.centre[i] + velocity[i] * t);
                -crate::collision::shared_depth(machine, &self.state, &there)
            };
            let speed = velocity.iter().map(|v| v * v).sum::<f64>().sqrt();
            let rate = if speed > 0.0 {
                (after(SLOPE_STEP / speed) - after(-SLOPE_STEP / speed)) * speed / (2.0 * SLOPE_STEP)
            } else {
                0.0
            };
            if depth.is_finite() && rate.is_finite() && slope.iter().all(|g| g.is_finite()) {
                self.pushes.push(Push { depth, slope, stiffness, damping, rate, curve: Vec::new(), held: false });
            }
        }
        if let Some((w, depth, slope)) = own.filter(|(_, d, s)| d.is_finite() && s.iter().all(|g| g.is_finite())) {
            let (stiffness, damping, curve) = (w.stiffness, w.damping, w.curve.clone());
            self.pushes.push(Push { depth, slope, stiffness, damping, rate: 0.0, curve, held: false });
            self.on_workpiece = true;
        }
        self.push_from = angle;
        self.tool_push = tool_route && !self.pushes.is_empty();
        if self.tool_push {
            self.tool_buffers = std::array::from_fn(|_| vec![0.0; contact]);
        }
    }

    /// What the liquid in the payload (`liquid::Slosh`) and the part on the grip's give (`grasp::Grasp`) add to the payload's
    /// own force on the tool's axes over the coming step, from how the tool moved in the last; `None` without either, or
    /// while the tool holds nothing.
    fn swung(&mut self) -> Option<Vec<f64>> {
        if self.slosh.is_none() && self.grasp.is_none() {
            return None;
        }
        let n = self.machine.axes().len();
        let (mut tool, mut rate) = (vec![0.0; n], vec![0.0; n]);
        self.machine.tool_state(&self.state, &mut tool, &mut rate);
        let (share, dt) = (self.payload_there(), self.dt);
        let mut liquid = self.slosh.as_mut().and_then(|s| s.push(&tool, &rate, share > 0.0, dt));
        liquid.iter_mut().flatten().for_each(|f| *f *= share);
        // (What sticks in the gripper stays on its give; a fault's parts act in the gripper's own model.)
        let stuck = self.letting_go.as_ref().is_some_and(|l| l.now.stuck > 0.0);
        let closed = self.control.gripper_closed() || stuck;
        if let (Some(g), Some(_)) = (&mut self.grasp, &self.letting_go) {
            g.weaken(crate::letting_go::weakened(&self.injection));
        }
        let part = self.grasp.as_mut().and_then(|g| g.push(&tool, &rate, closed, share, dt));
        match (liquid, part) {
            (Some(a), Some(b)) => Some(a.iter().zip(b).map(|(a, b)| a + b).collect()),
            (a, b) => a.or(b),
        }
    }

    /// The same of a part that slides on the tool (`letting_go`).
    fn slid(&self) -> Option<Vec<f64>> {
        let l = self.letting_go.as_ref()?;
        let n = self.machine.axes().len();
        let (mut tool, mut rate) = (vec![0.0; n], vec![0.0; n]);
        self.machine.tool_state(&self.state, &mut tool, &mut rate);
        l.push(self.machine.as_ref(), &tool, self.payload_there())
    }

    /// The step done: the obstacles' force at its end (`contact_force`), and the work their pushes took out of the
    /// machine over it (J), integrated with the motion (the last entry of `joint`), which goes to `crash_energy`.
    fn pushed(&mut self) -> f64 {
        self.workpiece_force = 0.0;
        if self.pushes.is_empty() {
            self.contact_force = 0.0;
            return 0.0;
        }
        if self.on_workpiece
            && let Some(push) = self.pushes.last()
        {
            let n = self.push_from.len();
            let (mut at, mut speed) = (vec![0.0; n], vec![0.0; n]);
            if self.tool_push {
                self.machine.contact_state(&self.state, &mut at, &mut speed);
            } else {
                self.machine.motor_state(&self.state, &mut at, &mut speed);
            }
            self.workpiece_force = push.force(&self.push_from, &at, &speed, self.dt);
        }
        let all = if self.tool_push {
            let (machine, from) = (self.machine.as_ref(), &self.push_from);
            let (force, _, total) = tool_push_forces(machine, &self.pushes, from, &self.state, self.dt);
            // What is sampled after the step (the losses of a gearbox or a guide the push loads) sees the push at its
            // end, not at the integration's last stage.
            self.machine.set_tool_force(&force);
            total
        } else {
            let motors = self.push_from.len();
            let (mut angle, mut speed, mut torque) = (vec![0.0; motors], vec![0.0; motors], vec![0.0; motors]);
            self.machine.motor_state(&self.state, &mut angle, &mut speed);
            push_torques(&self.pushes, &self.push_from, &angle, &speed, self.dt, &mut torque).0
        };
        let held = self.pushes.first().filter(|p| p.held);
        self.contact_force = all - self.workpiece_force - held.map_or(0.0, |_| 1.0);
        let n = self.joint.len();
        let (given, taken) = if n < STEP_ENTRIES { (0.0, 0.0) } else { (self.joint[n - 3], self.joint[n - 1]) };
        // What the liquid and the grip gave is the payload's: its force, held over the step, times the way.
        let taken = taken
            + held.map_or(0.0, |push| {
                let (mut at, mut speed) = (self.push_from.clone(), self.push_from.clone());
                if self.tool_push {
                    self.machine.contact_state(&self.state, &mut at, &mut speed);
                } else {
                    self.machine.motor_state(&self.state, &mut at, &mut speed);
                }
                let work = push.slope.iter().zip(at.iter().zip(&self.push_from)).map(|(f, (a, b))| f * (a - b));
                let work = work.sum::<f64>();
                self.payload_energy += work;
                work
            });
        // What the contacts took: out of the machine, and out of the moving obstacles.
        self.obstacle_energy += given;
        self.crash_energy += taken + given;
        taken + given
    }

    /// The torques the machine's mechanics take at the end of the last step: the drives' plus the obstacles' pushes
    /// (`push_torques`), as the step integrated them. What a machine works out of its torques (a guide's load from the
    /// acceleration they command, its friction and so its loss) is to be sampled with these, or the losses booked and
    /// those the motion had part ways while a part touches an obstacle.
    pub fn machine_torque(&self) -> Vec<f64> {
        let mut out = Vec::new();
        self.machine_torque_into(&mut out);
        out
    }

    /// As machine_torque, reusing the buffer when sampling every integration step.
    pub(crate) fn machine_torque_into(&self, out: &mut Vec<f64>) {
        out.clone_from(&self.torque);
        if !self.coupling.empty() {
            let (mut angle, mut speed) = (vec![0.; out.len()], vec![0.; out.len()]);
            self.machine.motor_state(&self.state, &mut angle, &mut speed);
            self.coupling.react(&angle, &speed, self.time(), out);
        }
        // (Pushes at the tool are the machine's own force, not torques at its motors.)
        if !self.loads.is_empty() {
            let (mut angle, mut speed) = (vec![0.0; out.len()], vec![0.0; out.len()]);
            self.machine.motor_state(&self.state, &mut angle, &mut speed);
            self.loads.clone().forces(self.machine.as_ref(), &self.state, &angle, &speed, out);
        }
        if !self.pushes.is_empty() && !self.tool_push {
            let motors = out.len();
            let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
            self.machine.motor_state(&self.state, &mut angle, &mut speed);
            push_torques(&self.pushes, &self.push_from, &angle, &speed, self.dt, out);
        }
    }

    /// The disturbances of the faults over the coming step (`disturb`): the eccentric loads (`Drive::faults`, the share of the motor's
    /// peak torque, once per revolution) and those of `Injection::elements` at the severities now.
    fn set_loads(&mut self) {
        let (on_axes, shaken, time) = (self.loads.on_axes(), self.loads.shakes(), self.time());
        self.loads.clear();
        let peak = |control: &Controller, k: usize| {
            let p = control.drive_params_of(k);
            p.torque_of(p.max_current)
        };
        for (k, drive) in self.control.drives.iter().enumerate().filter(|(_, d)| d.faults.eccentric_load != 0.0) {
            let amplitude = drive.faults.eccentric_load * peak(&self.control, k);
            self.loads.turn(k, 1.0, crate::disturb::Shape::Wave, amplitude);
        }
        let mut spots = Vec::new();
        for (fault, element) in &self.injection.elements {
            let severity = self.injection.applied[*fault];
            if severity == 0.0 || element.read_only() {
                continue;
            }
            match element {
                &crate::disturb::Element::Turn { motor, .. } => {
                    self.loads.turning(element, severity, peak(&self.control, motor));
                }
                crate::disturb::Element::Gate { .. } => {}
                &crate::disturb::Element::Shake { speed, hz } => self.loads.shake(severity * speed, hz, time),
                spot => spots.push((severity, spot.clone())),
            }
        }
        if !spots.is_empty() {
            self.loads.spots(self.machine.as_ref(), &self.state, &spots);
        }
        // A spot that has gone (its severity back to 0) leaves no force behind.
        if on_axes && !self.loads.on_axes() {
            self.machine.set_axis_force(&vec![0.0; self.machine.axes().len()]);
        }
        if shaken && !self.loads.shakes() {
            self.machine.shake_floor(&self.state, 0.0, 0.0);
        }
    }

    /// A step with the drives disabled and the obstacles pushing: the mechanics alone, the pushes' torques worked out at
    /// every stage of the integration, and the work they take out of the machine integrated with it (as with the
    /// windings, whose entries rest at zero here).
    fn advance_pushed(&mut self) {
        let time = self.time();
        let Self {
            coupling,
            coupled_relaxing: relaxing,
            machine,
            rk_joint,
            joint,
            state,
            torque,
            pushes,
            push_from,
            tool_push,
            cuts,
            step_losses,
            tool_buffers,
            motor_buffers: [angle, speed, stage, push],
            loads,
            dt,
            substeps,
            ..
        } = self;
        let (on_tool, motor_pushes): (bool, &[Push]) = if *tool_push { (true, &[]) } else { (false, pushes) };
        let n = state.len();
        joint.clear();
        joint.extend_from_slice(state);
        let at = WINDING_STATES * torque.len();
        joint.resize(n + at, 0.0);
        coupling.append(joint);
        relaxing.iter_mut().for_each(|r| r.entry += n + at);
        joint.extend([0.; STEP_ENTRIES]);
        let finer = if *tool_push && pushes.iter().any(|p| !p.held) {
            PUSH_SUBSTEPS * machine.push_substeps().max(1)
        } else {
            1
        };
        let substeps = *substeps * finer.max(*cuts);
        let h = *dt / substeps as f64;
        let [pos, vel, force] = tool_buffers;
        for _ in 0..substeps {
            rk_joint.step_relaxing(
                |y, dy| {
                    let (mech, (dmech, rest)) = (&y[..n], dy.split_at_mut(n));
                    machine.motor_state(mech, angle, speed);
                    push.fill(0.0);
                    let after = y[y.len() - STEP_ENTRIES];
                    let (_, mut given) = push_torques(motor_pushes, push_from, angle, speed, after, push);
                    rest.fill(0.0);
                    let last = rest.len() - 1;
                    let [at_motors, on_axes] = loads.stage(machine.as_mut(), mech, after, angle, speed, push);
                    rest[last - 1] = at_motors;
                    for k in 0..stage.len() {
                        stage[k] = torque[k] + push[k];
                    }
                    rest[last] = -push.iter().zip(speed.iter()).map(|(t, w)| t * w).sum::<f64>() - rest[last - 1];
                    rest[last - 1] += on_axes;
                    if on_tool {
                        let buffers = [&mut *pos, &mut *vel, &mut *force];
                        let (taken, by) = tool_push_stage(machine.as_mut(), pushes, push_from, mech, after, buffers);
                        (rest[last], given) = (rest[last] + taken, given + by);
                    }
                    (rest[last - 3], rest[last - 2]) = (1.0, given);
                    if !coupling.empty() {
                        coupling.observe(&y[n + at..]);
                        coupling.rates(&y[n + at..], &mut rest[at..], angle, speed, time + after, stage);
                    }
                    machine.derivatives(mech, stage, dmech);
                },
                joint,
                h,
                relaxing,
            );
            if *cuts > 1 {
                add_losses(machine.as_ref(), &joint[..n], stage, h / *dt, step_losses);
            }
        }
        state.copy_from_slice(&joint[..n]);
    }

    /// Whether the machine's brake is engaged: as the controller commands it, unless a brake fault holds it (`inject`).
    /// The pristine model gets the command.
    pub fn plant_brake(&self) -> bool {
        self.injection.brake_override().unwrap_or_else(|| self.control.brake_engaged())
    }

    /// A number of the config as the faults have changed it in the plant (`plant_edits`); `None` where none has.
    pub(crate) fn plant_value(&self, key: &str) -> Option<f64> {
        self.rebuild.as_ref()?.last.iter().find(|edit| edit.0 == key)?.1.first().copied()
    }

    /// With a fault of a config value, the plant as the faults give it now (`plant_edits`): rebuilt from the config with them,
    /// the state carried over (`adopt_state`), and the machine
    /// told again what it was told since the start (payload, brake, dwell, its memory, its faults). The elastic energy a heavier
    /// payload puts into the belt's stretch is not there at the instant: it comes as the belt gives, with the work of gravity.
    fn sync_plant(&mut self, book: bool) {
        let Some(r) = &mut self.rebuild else { return };
        let mut moved = steps(&self.injection);
        moved.extend(self.load.iter().flatten());
        if moved == r.steps_of {
            return;
        }
        let load = self.changer.as_ref().zip(self.load).map_or_else(Vec::new, |(c, load)| c.edits(load));
        let edits = plant_edits(&self.injection, &r.cfg, load);
        if edits == r.last {
            r.steps_of = moved;
            return;
        }
        let Ok(mut machine) = edited(&r.cfg, &edits).and_then(|cfg| (r.build)(&cfg)) else { return };
        if machine.state_len() != self.machine.state_len() {
            return;
        }
        // Another gear ratio: the motors then stand elsewhere at the same pose.
        let geared = ratios(&r.last) != ratios(&edits);
        (r.last, r.steps_of) = (edits, moved);
        let before = self.machine.energy(&self.state);
        let stood = self.motor_angles();
        hand_loose(machine.as_mut(), self.machine.as_ref());
        let (breakage, memory) = (self.machine.breakage(), self.machine.memory());
        self.state =
            self.as_built(|sim| taken_over(machine.as_mut(), &memory, sim.machine.as_ref(), &sim.state, !geared));
        let (attached, share) = self.plant_payload();
        hand_payload(machine.as_mut(), attached, share);
        machine.set_dwelling(self.control.dwell_progress().is_some());
        machine.set_feed_force(self.feed_force().as_deref());
        machine.set_brake_engaged(self.plant_brake());
        self.machine = machine;
        if geared {
            let shift: Vec<f64> = self.motor_angles().iter().zip(&stood).map(|(now, then)| now - then).collect();
            self.control.motors_rehomed(&shift);
        }
        self.loosen(book);
        self.set_machine_faults();
        self.machine.set_breakage(&breakage);
        self.feed_temperatures_back();
        if book {
            self.fault_energy += self.machine.energy(&self.state) - before;
        }
        let healthy = self.rebuild.as_ref().is_none_or(|r| r.last.is_empty());
        self.least_cuts = if healthy { 1 } else { self.cuts_it_needs() };
    }

    /// The parts a sub-step has to be cut into for the integrator to follow the plant's fastest rate at rest, where friction
    /// is steepest: a seized part's, a thousand times the healthy one, takes a few microseconds to stop it. Past 2.78 a
    /// sub-step (RK4 on a decay) the part would never come to rest and books losses that nobody supplied. The rate is how
    /// fast a small change of the state grows in its own rate of change (power iteration), over an even number of rounds:
    /// in a vibration places and speeds take turns.
    fn cuts_it_needs(&self) -> u32 {
        const SMALL: f64 = 1e-7;
        let mut rest = self.state.clone();
        self.machine.set_tool_velocity(&mut rest, &vec![0.0; self.machine.axes().len()]);
        let (mut still, mut moved) = (vec![0.0; rest.len()], vec![0.0; rest.len()]);
        self.machine.derivatives(&rest, &self.torque, &mut still);
        let mut way = vec![1.0; rest.len()];
        let mut grown = 0.0;
        for round in 0..40 {
            let near: Vec<f64> = rest.iter().zip(&way).map(|(s, w)| s + SMALL * w).collect();
            self.machine.derivatives(&near, &self.torque, &mut moved);
            way.iter_mut().zip(moved.iter().zip(&still)).for_each(|(w, (m, s))| *w = (m - s) / SMALL);
            let long = way.iter().map(|w| w * w).sum::<f64>().sqrt();
            if !(long > 0.0 && long.is_finite()) {
                return 1;
            }
            way.iter_mut().for_each(|w| *w /= long);
            grown += if round < 20 { 0.0 } else { long.ln() / 20.0 };
        }
        let per_step = grown.exp() * self.dt / f64::from(self.substeps);
        if per_step > 2.5 { (per_step / 1.5).ceil() as u32 } else { 1 }
    }

    fn motor_angles(&self) -> Vec<f64> {
        let motors = self.torque.len();
        let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
        self.machine.motor_state(&self.state, &mut angle, &mut speed);
        angle
    }

    /// Sets what the faults in force have loosened in the plant (`Injection::loosen`).
    fn loosen(&mut self, book: bool) {
        let (control, angle) = (&self.control, self.motor_angles());
        self.injection.loosen(self.machine.as_mut(), book, &angle, |k| {
            let p = control.drive_params_of(k);
            p.torque_of(p.max_current)
        });
    }

    /// Hands the machine the severity each fault has at this time (`Injection`) where it has changed since, and books
    /// what that took out of or put into the machine's energy (`fault_energy`), where `book` says so: the machine's
    /// stored energy changes when a part is made softer or is gone, with no work done.
    fn apply_faults(&mut self, book: bool) {
        self.apply_faults_after(book, None);
    }

    /// `read` of the machine as built, without its faults (to hand its state to a rebuilt one); with nothing booked, and the
    /// machine as it was afterwards.
    fn as_built<T>(&mut self, read: impl FnOnce(&Self) -> T) -> T {
        let (breakage, memory) = (self.machine.breakage(), self.machine.memory());
        for (fault, &severity) in self.injection.faults.iter().zip(&self.injection.applied) {
            if severity != 0.0 && !crate::inject::is_controller_part(self.machine.as_ref(), &fault.part) {
                self.machine.set_fault(&fault.part, &fault.kind, 0.0);
            }
        }
        let out = read(self);
        self.set_machine_faults();
        self.machine.set_memory(&memory);
        self.machine.set_breakage(&breakage);
        out
    }

    /// The machine's own faults at the severities applied, on a rebuilt machine.
    fn set_machine_faults(&mut self) {
        for (fault, &severity) in self.injection.faults.iter().zip(&self.injection.applied) {
            if severity != 0.0 && !crate::inject::is_controller_part(self.machine.as_ref(), &fault.part) {
                self.machine.set_fault(&fault.part, &fault.kind, severity);
            }
        }
    }

    /// `apply_faults`; on a machine rebuilt with the state of one that had the faults `old`, a fault that was already there at
    /// the severity it has now changes no state again (`Machine::fault_event`).
    fn apply_faults_after(&mut self, book: bool, old: Option<&crate::inject::Injection>) {
        if self.injection.is_empty() {
            return;
        }
        let t = self.time();
        let (mut payload_touched, mut moved) = (false, false);
        let cooling_before = self.injection.cooling_factor();
        for i in 0..self.injection.faults.len() {
            let (fault, severity) = (&self.injection.faults[i], self.injection.severity_at(i, t));
            let applied = &mut self.injection.applied[i];
            if severity == *applied {
                continue;
            }
            let before = self.machine.energy(&self.state);
            // The drives' faults are the controller's (`inject::drive_parts`), the rest the machine's.
            match fault.part.as_str() {
                _ if set_controller_fault(&mut self.control, self.machine.as_ref(), fault, severity) => {}
                // The brake's faults are read where the brake is set (`plant_brake`), the cooling's below, the gripper's in `let_go`.
                "brake" | "cooling" | "gripper" => {}
                "payload" => {
                    payload_touched |= fault.kind == "drop";
                }
                _ => {
                    self.machine.set_fault(&fault.part, &fault.kind, severity);
                    let there = old.is_some_and(|old| {
                        old.faults
                            .iter()
                            .zip(&old.applied)
                            .any(|(f, s)| (&f.part, &f.kind, *s) == (&fault.part, &fault.kind, severity))
                    });
                    if !there {
                        self.machine.fault_event(&mut self.state, &fault.part, &fault.kind, severity);
                    }
                }
            }
            if book {
                let jump = std::mem::take(&mut self.control.fault_jump);
                self.fault_energy += self.machine.energy(&self.state) - before + jump;
            }
            *applied = severity;
            moved = true;
        }
        if moved {
            self.control.scale_dirt = self.injection.scale_dirt();
        }
        // Fouled cooling: the parts' thermal resistance, and their time constant with it (the heat capacity stays), by the change.
        let cooling = self.injection.cooling_factor() / cooling_before;
        if cooling != 1.0 {
            for part in &mut self.heated {
                part.resistance *= cooling;
                part.time_constant *= cooling;
            }
        }
        if payload_touched {
            let before = self.machine.energy(&self.state);
            self.hand_plant_payload();
            if book {
                self.fault_energy += self.machine.energy(&self.state) - before;
            }
        }
        if moved || self.injection.gated() {
            // A play that opens lets go of what the spring held in it.
            let before = self.machine.energy(&self.state);
            self.loosen(book);
            if book {
                self.fault_energy += self.machine.energy(&self.state) - before;
            }
        }
        self.sync_plant(book);
        // Without power the drives cannot be enabled: a command to enable while it lasts is undone at the next step.
        if self.injection.outage() && self.control.enabled() {
            let _ = self.command(Command::Disable);
        }
    }

    /// What the faults (the config's and those injected) did, one line each: the severity now, whether the run got to its start, and whether the
    /// drives' monitoring tripped after it began (the first trip, with the time from the fault's start to it, which is the
    /// time to detection; its stopping distance is in the trip). Empty without faults.
    pub fn fault_report(&self) -> Vec<crate::inject::FaultLine> {
        let (now, trip) = (self.time(), self.control.fault.as_ref());
        self.injection
            .faults
            .iter()
            .zip(&self.injection.applied)
            .map(|(f, &severity)| crate::inject::FaultLine {
                part: f.part.clone(),
                kind: f.kind.clone(),
                injected: f.injected,
                severity,
                start_s: f.start_s,
                begun: now >= f.start_s,
                detected: trip.filter(|t| t.time >= f.start_s).map(|t| (t.clone(), t.time - f.start_s)),
            })
            .collect()
    }

    /// The machine the controller plans with: the one built without the faults where there are faults it is not told of,
    /// else the machine itself (its feedforward, its limits, its plans, the kinematics it commands by).
    pub fn planner(&self) -> &dyn Machine {
        self.model.as_deref().unwrap_or(self.machine.as_ref())
    }

    /// The memory the planning model has (`Machine::memory`), `None` where the controller plans with the machine itself.
    pub fn planning_memory(&self) -> Option<Vec<f64>> {
        self.model.as_ref().map(|m| m.memory())
    }

    /// Gives the planning model what the machine keeps between steps outside its state, as the machine has it
    /// (`Machine::memory`), so that with no fault in force it is the machine, bit for bit.
    fn mirror_model(&mut self) {
        if let Some(model) = &mut self.model {
            model.set_memory(&self.machine.memory());
        }
    }

    /// Gives the machine back what the planning model's calls left in its memory. A machine whose inverse kinematics walks from
    /// the last solution (the arms: `Machine::memory`) keeps that solution in whichever copy was asked last; with one machine the
    /// controller's calls and the plant's walk on from each other, and this keeps it so with two.
    fn unmirror_model(&mut self) {
        if let Some(model) = &self.model {
            self.machine.set_memory(&model.memory());
        }
    }

    /// With effects.thermal_feedback, tells the machine its parts' rises (`Machine::set_part_temperatures`).
    pub fn feed_temperatures_back(&mut self) {
        if self.thermal_feedback {
            let rises: Vec<f64> = self.heated.iter().map(|h| h.rise).collect();
            self.machine.set_part_temperatures(&rises);
            if let Some(model) = &mut self.model {
                model.set_part_temperatures(&rises);
            }
        }
    }

    /// Windings and mechanics over one base step in one integration, the voltages held as the controller set them: the
    /// motor torque follows the winding current within the step, and the electrical power, the copper loss and the
    /// shaft's work come from the same stages as the motion. The core's integrator sees one state vector.
    fn advance_with_windings(&mut self) {
        let time = self.time();
        let Self {
            coupling,
            coupled_relaxing,
            machine,
            control,
            state,
            torque,
            rk_joint,
            joint,
            motor_buffers: [angle, speed, stage_torque, push],
            windings: (held, relaxing),
            dt,
            substeps,
            step_tolerance,
            whole,
            whole_steps,
            step_start,
            pushes,
            push_from,
            tool_push,
            cuts,
            step_losses,
            tool_buffers: [pos, vel, force],
            loads,
            ..
        } = self;
        let (on_tool, motor_pushes): (bool, &[Push]) = if *tool_push { (true, &[]) } else { (false, pushes) };
        let (n, drives) = (state.len(), &control.drives);
        joint.clear();
        joint.extend_from_slice(state);
        held.clear();
        relaxing.clear();
        for (k, d) in drives.iter().enumerate() {
            let p = control.drive_params_of(k);
            joint.extend(d.winding_states(p));
            held.push(d.held(p));
            let at = n + WINDING_STATES * k;
            let own = d.relaxing(p, held[k]).into_iter().flatten();
            relaxing.extend(own.map(|r| Relaxing { entry: at + r.entry, ..r }));
        }
        // The work the load torque of a fault takes out of the machine over the step, and the obstacles' pushes (`pushed`).
        let coupled = joint.len();
        relaxing.extend(coupled_relaxing.iter().map(|r| Relaxing { entry: coupled + r.entry, ..*r }));
        coupling.append(joint);
        joint.extend([0.0; STEP_ENTRIES]);
        let finer = if *tool_push && pushes.iter().any(|p| !p.held) {
            PUSH_SUBSTEPS * machine.push_substeps().max(1)
        } else {
            1
        };
        let most = *substeps * finer.max(*cuts);
        // Whole where the error allows it (`Rk4::error`); a step in which something touches or the machine asks for finer
        // ones (`Machine::substeps_wanted`) never.
        let tries = coupling.empty() && *step_tolerance > 0.0 && most == *substeps && most > 1 && pushes.is_empty();
        let mut parts = if tries && *whole { 1 } else { most };
        if tries {
            step_start.clone_from(joint);
        }
        loop {
            let h = *dt / f64::from(parts);
            let mut error = 0.0f64;
            for _ in 0..parts {
                rk_joint.step_relaxing(
                    |y, dy| {
                        let ((mech, windings), (dmech, dwindings)) = (y.split_at(n), dy.split_at_mut(n));
                        machine.motor_state(mech, angle, speed);
                        for (k, d) in drives.iter().enumerate() {
                            // A drive whose pulses are off after a trip: no current, no torque (`Controller::react`).
                            if d.pulses_off {
                                // Only the iron's drag acts (`DriveParams::iron_drag`), and a stepper's magnets hold their
                                // detent without current, at the stage's angle; their work is integrated in the winding's
                                // work slot, which `Controller::winding_stepped` books as the shaft's and what the magnets
                                // and the iron gave, as with the drives disabled.
                                let p = control.drive_params_of(k);
                                stage_torque[k] = -p.iron_drag(speed[k]);
                                if let crate::drive::Motor::Stepper(s) = &p.motor {
                                    stage_torque[k] += s.detent_torque(angle[k], d.phases.origin);
                                }
                                dwindings[WINDING_STATES * k..WINDING_STATES * (k + 1)].fill(0.0);
                                dwindings[WINDING_STATES * k + 3] = stage_torque[k] * speed[k];
                                continue;
                            }
                            let range = WINDING_STATES * k..WINDING_STATES * (k + 1);
                            stage_torque[k] = control.drive_params_of(k).motor_rates(
                                d,
                                held[k],
                                &windings[range.clone()],
                                angle[k],
                                speed[k],
                                &mut dwindings[range],
                            );
                        }
                        let after = y[y.len() - STEP_ENTRIES];
                        let work = dwindings.len() - 1;
                        if pushes.is_empty() && loads.is_empty() && !on_tool {
                            dwindings[work - 3..].copy_from_slice(&[1., 0., 0., 0.]);
                        } else {
                            push.fill(0.0);
                            let (_, mut given) = push_torques(motor_pushes, push_from, angle, speed, after, push);
                            let [at_motors, on_axes] = loads.stage(machine.as_mut(), mech, after, angle, speed, push);
                            dwindings[work - 1] = at_motors;
                            for (stage, push) in stage_torque.iter_mut().zip(push.iter()) {
                                *stage += push;
                            }
                            dwindings[work] =
                                -push.iter().zip(speed.iter()).map(|(t, w)| t * w).sum::<f64>() - dwindings[work - 1];
                            dwindings[work - 1] += on_axes;
                            if on_tool {
                                let buffers = [&mut *pos, &mut *vel, &mut *force];
                                let (taken, by) =
                                    tool_push_stage(machine.as_mut(), pushes, push_from, mech, after, buffers);
                                (dwindings[work], given) = (dwindings[work] + taken, given + by);
                            }
                            (dwindings[work - 3], dwindings[work - 2]) = (1.0, given);
                        }
                        if !coupling.empty() {
                            let at = WINDING_STATES * drives.len();
                            coupling.observe(&windings[at..]);
                            coupling.rates(
                                &windings[at..],
                                &mut dwindings[at..],
                                angle,
                                speed,
                                time + after,
                                stage_torque,
                            );
                        }
                        machine.derivatives(mech, stage_torque, dmech);
                    },
                    joint,
                    h,
                    relaxing,
                );
                if *cuts > 1 {
                    add_losses(machine.as_ref(), &joint[..n], stage_torque, h / *dt, step_losses);
                }
                if tries {
                    error = error.max(rk_joint.error(joint, h, relaxing));
                }
            }
            if !tries {
                break;
            }
            if parts == 1 && error > *step_tolerance {
                // Again from its start, in the config's sub-steps.
                joint.clone_from(step_start);
                (*whole, parts) = (false, most);
                continue;
            }
            rk_joint.seen(joint);
            if parts == 1 {
                *whole_steps += 1;
            } else {
                // The error goes with the third power of the step: whole again where it would be well within.
                *whole = error * f64::from(most).powi(3) < 0.5 * *step_tolerance;
            }
            break;
        }
        state.copy_from_slice(&joint[..n]);
        // The rotors where the step leaves them, for a stepper's torque at its end.
        machine.motor_state(state, angle, speed);
        control.winding_stepped(&joint[n..], angle, speed);
        for (torque, d) in torque.iter_mut().zip(&control.drives) {
            *torque = d.torque;
        }
    }

    pub fn run(&mut self, seconds: f64, mut each: impl FnMut(&Self)) {
        for _ in 0..(seconds / self.dt).round() as u64 {
            self.step();
            each(self);
        }
    }

    /// Every signal of the simulation. Scopes, CSV columns and PLC variables are generated from
    /// this list, never written per machine.
    pub fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = vec![
            SignalInfo::new("time", "group-sim", "quantity-time", "s"),
            // The share of the payload the machine carries: 0 or 1, between them while a gripper takes it over or gives it
            // back (effects.gripper_time).
            SignalInfo::new("payload", "effect-payload", "quantity-payload-share", ""),
            // How long the axes' setpoints have been held: the plan now is `position_setpoint` run on by it.
            SignalInfo::new("setpoint_age", "group-sim", "quantity-setpoint-age", "s"),
        ];
        for axis in self.machine.axes() {
            let (unit, rate, rate2) = (axis.unit, format!("{}/s", axis.unit), format!("{}/s²", axis.unit));
            for (name, unit) in [
                ("position", unit),
                ("velocity", rate.as_str()),
                ("position-setpoint", unit),
                ("velocity-setpoint", rate.as_str()),
                ("acceleration-setpoint", rate2.as_str()),
                ("following-error", unit),
            ] {
                out.push(SignalInfo::new(
                    format!("axis.{}.{}", axis.id, name.replace('-', "_")),
                    axis.key,
                    &format!("quantity-{name}"),
                    unit,
                ));
            }
        }
        for (k, motor) in self.machine.motors().iter().enumerate() {
            // A linear motor's angle is a position (m), its speed m/s, its torque a force (N).
            let (pos, rate, load) =
                if self.machine.motor_linear(k) { ("m", "m/s", "N") } else { ("rad", "rad/s", "N m") };
            for (name, unit) in [
                ("angle", pos),
                ("speed", rate),
                ("torque", load),
                ("torque-command", load),
                ("current", "A"),
                ("voltage", "V"),
                ("electrical-power", "W"),
                ("winding-temperature", "K"),
                ("dc-link-voltage", "V"),
                ("braking-resistor-power", "W"),
                ("speed-command", rate),
                ("following-error", pos),
                ("angle-setpoint", pos),
                ("torque-feedforward", load),
                ("torque-feedback", load),
                ("speed-from-position", rate),
                // The electrical and thermal states, 0 where their effect is off.
                ("d-current", "A"),
                ("housing-temperature", "K"),
                ("drive-overload-image", ""),
                ("drive-overload-chip", ""),
                ("iron-loss", "W"),
                ("braking-resistor-temperature", "K"),
            ] {
                out.push(SignalInfo::new(
                    format!("motor.{}.{}", motor.id, name.replace('-', "_")),
                    motor.key,
                    &format!("quantity-{name}"),
                    unit,
                ));
            }
        }
        out.extend(self.machine.signal_infos());
        out.extend(self.heated.iter().map(|h| {
            SignalInfo::new(
                format!("{TEMPERATURE_PREFIX}{}", h.part.id),
                h.part.owner_key,
                &format!("quantity-{}-temperature", h.part.kind),
                "K",
            )
        }));
        // Always there, 0 without faults: a signal list that changed with a config would not do for an FMU.
        out.extend([
            SignalInfo::new("fault.active_count", "group-fault", "quantity-fault-count", ""),
            SignalInfo::new("fault.severity_max", "group-fault", "quantity-fault-severity", ""),
            SignalInfo::new("fault.tripped", "group-fault", "quantity-fault-tripped", ""),
            SignalInfo::new("fault.energy", "group-fault", "quantity-fault-energy", "J"),
            // How far a part has slid on the tool (`payload/slips`).
            SignalInfo::new("fault.part_slid", "group-fault", "quantity-part-slid", "m"),
            // The obstacles' force on the machine (effects.crash) and the workpiece's (`[contact]`), 0 without.
            SignalInfo::new("contact.force", "group-contact", "quantity-contact-force", "N"),
        ]);
        if self.grips {
            let of = |(id, quantity, unit)| SignalInfo::new(id, "group-gripper", quantity, unit);
            out.extend(crate::grasp::SIGNALS.map(of));
        }
        self.coupling.signals(&mut out);
        out
    }

    /// The current value of every signal, in the order of `signal_infos`.
    pub fn sample(&self, out: &mut Vec<f64>) {
        self.sample_common(out);
        self.machine.signals(&self.state, &self.machine_torque(), out);
        out.extend(self.heated.iter().map(|h| h.rise));
        let (count, greatest) = self.injection.active();
        let slid = self.letting_go.as_ref().map_or(0.0, |l| l.slid());
        out.extend([
            count as f64,
            greatest,
            f64::from(u8::from(self.control.fault.is_some())),
            self.fault_energy,
            slid,
        ]);
        out.push(self.contact_force + self.workpiece_force);
        if self.grips {
            out.extend(self.grasp.as_ref().map_or([0.0; crate::grasp::SIGNALS.len()], |g| g.signals()));
        }
        if !self.coupling.empty() {
            let (mut angle, mut speed) = (vec![0.; self.torque.len()], vec![0.; self.torque.len()]);
            self.machine.motor_state(&self.state, &mut angle, &mut speed);
            self.coupling.channels(Some((&angle, &speed, self.time())), |_, _, _, _, x| out.push(x));
        }
    }

    /// The signals of `sample` up to the end of the machine's `base_signals`, in the same places: without those of the
    /// effect views (which cost about one more evaluation of the machine) and the parts' temperatures after them.
    pub fn sample_base(&self, out: &mut Vec<f64>) {
        self.sample_common(out);
        self.machine.base_signals(&self.state, &self.machine_torque(), out);
    }

    /// The signals of `sample` that every machine has, before its own.
    fn sample_common(&self, out: &mut Vec<f64>) {
        let (axes, motors) = (self.machine.axes().len(), self.machine.motors().len());
        let (mut pos, mut vel) = (vec![0.0; axes], vec![0.0; axes]);
        let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
        self.machine.tool_state(&self.state, &mut pos, &mut vel);
        self.machine.motor_state(&self.state, &mut angle, &mut speed);
        let c = &self.control;
        out.clear();
        out.extend([self.time(), self.payload_there(), c.setpoint_age(self.time())]);
        for i in 0..axes {
            out.extend([pos[i], vel[i], c.set_pos[i], c.set_vel[i], c.set_acc[i], c.tool_error[i]]);
        }
        for (k, d) in c.drives.iter().enumerate() {
            out.extend([
                angle[k],
                speed[k],
                d.torque,
                d.torque_command,
                d.current,
                d.phase_voltage(c.drive_params_of(k)),
                d.power,
                d.temperature_rise,
                d.dc_voltage,
                d.resistor_power,
                d.speed_command,
                d.following_error,
                d.position_setpoint,
                d.feedforward_torque,
                d.controller_torque,
                d.position_part,
                d.d_current,
                d.housing_rise,
                d.overload_image,
                d.overload_chip,
                d.iron_loss,
                d.resistor_rise,
            ]);
        }
    }

    /// Position of a signal in a sample.
    pub fn signal_index(&self, id: &str) -> Option<usize> {
        self.signal_infos().iter().position(|s| s.id == id)
    }

    /// The machine's scene, with where the tool is in it.
    /// Where the windings warm (effects.winding_heating), the k-th motor housing (`scene::MOTOR_PART`) is coloured by
    /// motor k's winding rise over its rise at rated current; where the parts warm, each heated part by its rise over
    /// its rated rise.
    pub fn scene(&self, out: &mut Scene) {
        out.tool = None;
        self.machine.scene(&self.state, out);
        let torque = if self.coupling.empty() {
            self.control.drives.iter().map(|d| d.torque).collect()
        } else {
            self.machine_torque()
        };
        self.machine.stresses(&self.state, &torque, &mut out.parts);
        let own = out.arrows.len();
        self.machine.forces(&self.state, &torque, &mut out.arrows);
        self.sections.stress(&out.arrows[own..], &mut out.parts);
        out.time = self.time();
        // Where the machine draws it, with its deflections as large as the parts'; else where it is.
        out.tool = out.tool.or_else(|| self.tool_point());
        out.obstacles.clone_from(&self.obstacles);
        let bodies = crate::collision::Bodies::of(self.machine.as_ref(), &self.state);
        out.clearance = crate::collision::nearest(&bodies, &self.obstacles).map(|(_, gap)| gap);
        out.first_contact = self.contact.as_ref().map(|c| c.time);
        let mut colour = |id: &str, index: usize, heat: f64, warmth: [f64; 2]| {
            if let Some(part) = out.parts.iter_mut().filter(|p| p.id == id).nth(index) {
                (part.heat, part.warmth) = (Some(heat as f32), Some(warmth.map(|w| w as f32)));
            }
        };
        if self.control.drive_params().heating {
            for (k, d) in self.control.drives.iter().enumerate() {
                let (p, inside) = (self.control.drive_params_of(k), d.temperature_rise);
                let housing = if p.thermal_nodes.is_some() { d.housing_rise } else { inside };
                colour(sim_core::scene::MOTOR_PART, k, inside / p.rated_rise, [inside, housing]);
            }
        }
        if self.part_heating {
            for h in &self.heated {
                colour(h.part.scene_part, h.part.scene_index, h.rise / h.max_rise, [h.rise; 2]);
            }
        }
        if let Ok(pitch) = self.sound.f64("belt.tooth_pitch_m") {
            out.parts
                .iter_mut()
                .filter(|p| matches!(p.id, "belt" | "belt-tooth") && p.pitch == 0.0)
                .for_each(|p| p.pitch = pitch as f32);
        }
        self.conveyor_scene(out);
        out.paths.clear();
        if !self.paths.is_empty() {
            let mut values = Vec::new();
            self.sample(&mut values);
            for route in &self.paths {
                if let Some(path) = route.evaluate(&out.parts, &values) {
                    out.paths.push(path);
                }
            }
        }
    }

    /// With `[conveyor]`: the belt as a band under the grip poses, slats across it that run with it, and the parts on
    /// it, where the machine maps tool poses into the scene.
    fn conveyor_scene(&self, out: &mut Scene) {
        let Some((conveyor, pass)) = self.control.conveyor() else { return };
        // A line draws its belts itself.
        if conveyor.seat.is_some() {
            return;
        }
        let along =
            |s: f64| -> Vec<f64> { conveyor.origin.iter().zip(&conveyor.direction).map(|(o, d)| o + d * s).collect() };
        let (Some(start), Some(end)) =
            (self.machine.scene_point(&along(0.0)), self.machine.scene_point(&along(conveyor.length)))
        else {
            return;
        };
        draw_belt(out, start, end, conveyor.belt(self.time()));
        let kinds = |k: u64| conveyor.source.as_ref().and_then(|s| s.kind_number(k)).unwrap_or(0);
        for (k, _) in conveyor.parts_on_belt(self.time(), pass) {
            if let Some(p) = self.machine.scene_point(&conveyor.part_pose(k, self.time())) {
                out.parts.push(belt_part(p, kinds(k)));
            }
        }
    }

    /// Where the tool is in the scene right now; `None` where the machine has no mapping.
    pub fn tool_point(&self) -> Option<[f64; 3]> {
        let axes = self.machine.axes().len();
        let (mut pos, mut vel) = (vec![0.0; axes], vec![0.0; axes]);
        self.machine.tool_state(&self.state, &mut pos, &mut vel);
        self.machine.scene_point(&pos)
    }
}

/// The parts on a belt are drawn as 50 mm cubes under the grip pose; the band lies under them, 300 mm wide.
const BELT_PART_M: f64 = 0.05;

/// A belt between the grip points `start` and `end` that has run `run` metres: the band, and slats across it that run with
/// it, each a strip 10 mm wide square across the belt, however the belt runs.
pub(crate) fn draw_belt(out: &mut Scene, start: [f64; 3], end: [f64; 3], run: f64) {
    use sim_core::scene::{Part, Shape};
    let width = 0.3;
    let below = |p: [f64; 3]| [p[0], p[1], p[2] - BELT_PART_M];
    let band = Shape::Segment { to: below(end), width };
    out.parts.push(Part::new("conveyor-belt", band, below(start), [0.15, 0.15, 0.17]));
    let way: [f64; 3] = std::array::from_fn(|i| end[i] - start[i]);
    let length = way.iter().map(|w| w * w).sum::<f64>().sqrt();
    let norm = way[0].hypot(way[1]).max(1e-9);
    let across = [-way[1] / norm * width / 2.0, way[0] / norm * width / 2.0];
    let spacing = 0.1;
    let shift = run % spacing;
    for i in 0..(length / spacing + 1e-9).floor() as usize {
        let along = (shift + i as f64 * spacing) / length;
        let [x, y, z] = below(std::array::from_fn(|k| start[k] + way[k] * along));
        let (from, to) = ([x - across[0], y - across[1], z], [x + across[0], y + across[1], z]);
        out.parts.push(Part::new("conveyor-slat", Shape::Segment { to, width: 0.01 }, from, [0.35, 0.35, 0.38]));
    }
}

/// A part on a belt with its grip point at `p`, in the colour of its kind (the nth of the belt's).
pub(crate) fn belt_part(p: [f64; 3], kind: usize) -> sim_core::scene::Part {
    const COLOURS: [[f32; 3]; 4] = [[0.9, 0.55, 0.1], [0.2, 0.55, 0.85], [0.35, 0.7, 0.35], [0.75, 0.35, 0.65]];
    let shape = sim_core::scene::Shape::Box { size: [BELT_PART_M; 3] };
    let at = [p[0], p[1], p[2] - BELT_PART_M / 2.0];
    sim_core::scene::Part::new("conveyor-part", shape, at, COLOURS[kind % COLOURS.len()])
}

/// `hand_payload` for a payload carried or not, as a cycle's plan meets it.
fn carry(machine: &mut dyn Machine, attached: bool) {
    hand_payload(machine, attached, if attached { 1.0 } else { 0.0 });
}

/// The config for `Sim::cycle_limits`.
fn cycle_limits(cfg: &Config) -> Result<Option<Config>, ConfigError> {
    Ok(crate::control::cycle::keeps(cfg)?.then(|| cfg.clone()))
}

/// Tells `machine` whether the payload is attached and then the share of it it carries (`Machine::set_payload_share`).
fn hand_payload(machine: &mut dyn Machine, attached: bool, share: f64) {
    machine.set_payload_attached(attached);
    machine.set_payload_share(share);
}
