//! The simulation in its own thread, on its own clock. The interface sends requests and reads
//! samples from a channel; it never blocks the physics, and the physics never waits for a frame.

use sim_components::{Command, LimitViolation, Sim};
use sim_core::{AxisInfo, Config, ConfigError, Label, MachineEntry, MotorInfo, Scene, SignalInfo};
use std::collections::VecDeque;
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

#[derive(Debug, Clone)]
pub enum Request {
    Command(Command),
    /// A changed config for the running simulation: parameters and effect switches.
    Reconfigure(Config),
    Pause(bool),
    /// Simulated seconds per real second: 1 is real time, below 1 slow motion.
    Speed(f64),
    /// The run is so many simulated seconds behind the one it is compared with, and makes them up; below 0 it waits.
    Late(f64),
    /// How many times larger the 3D view draws the parts' deflections (`Scene::exaggeration`).
    Exaggeration(f64),
    /// The 3D view shows the machine swinging in its mode (`mode_scene`) in place of the live state, which waits.
    Mode(bool),
    /// The mode `mode_scene` shows: one picked from the mode list (`insight::mode_views`), or `None` for the one the
    /// machine gives (`Machine::mode_shape`).
    ModeShape(Option<crate::insight::ShownMode>),
    ModePhase(Option<f64>),
    Quit,
}

// A scene goes through the channel at most once a frame: not worth a box of its own.
#[allow(clippy::large_enum_variant)]
#[derive(Debug, Clone)]
pub enum Event {
    /// One row of every signal, in the order of the signal list (the first is the time), and where the tool was.
    Sample(Vec<f64>, Option<[f64; 3]>),
    /// The machine as it is drawn, and where its tool truly is, however much larger its deflections are drawn; `None` in
    /// a mode shown, which is no moment of the run.
    Scene(Scene, Option<[f64; 3]>),
    /// A command that moves or stops the machine was taken, at this simulated time in s.
    Taken(f64),
    /// The travelled path starts anew at this place in the scene: the machine has taken a trajectory. `None`
    /// ends it: the machine was reconfigured, started its cycle, or has no place for its tool in the scene.
    TrailStart(Option<[f64; 3]>),
    /// Where the tool has been since, in order: a point per 0.1 mm of travel, from every simulation step.
    Trail(Vec<[f64; 3]>),
    /// The cycle has gone on to this segment (`None`: it stands), at this simulated time in s.
    Segment(Option<usize>, f64),
    /// A refused command, as a translation key and a detail.
    Refused(&'static str, String),
    Limits(Vec<LimitViolation>),
    /// The answer to `Request::Reconfigure`, one for each, in their order: the config was taken, with the axis limits
    /// that ask too much of the motors under it, or it was refused, with a translation key and a detail.
    Configured(Result<Vec<LimitViolation>, (&'static str, String)>),
    /// The answer to a `Request::Reconfigure` a newer one overtook: it was never applied.
    Superseded,
    Switched(Switched),
}

/// What strikes in the machine and is heard (`sound` of the window).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Switched {
    /// The holding brakes closed or let go.
    Brake,
    /// A pneumatic valve was switched.
    Valve,
}

/// Samples the interface may be behind by: ten seconds at real time. Beyond that the oldest are dropped.
pub const BACKLOG: usize = 10_000;

/// Points of the travelled path that are kept: 10 m of travel. Beyond that the oldest are dropped.
pub const TRAIL: usize = 100_000;

/// Adds points to a travelled path and keeps the newest `TRAIL` of it.
pub fn extend_trail(trail: &mut Vec<[f64; 3]>, points: &[[f64; 3]]) {
    trail.extend_from_slice(points);
    trail.drain(..trail.len().saturating_sub(TRAIL));
}

/// A point of the travelled path with what the 3D view may colour it by: the nearest point of the path the plan drew,
/// in the scene, and how fast the tool went; and the simulated time it was passed, for cutting the path at the
/// timeline's time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailPoint {
    pub at: [f64; 3],
    pub planned: [f64; 3],
    pub speed: f64,
    pub time: f64,
}

/// How many of the newest setpoints the travelled path is measured against (`Runner::trail_point`): 0.2 s of path at
/// one per profile cycle of 1 ms, far more than any tool lags behind its plan.
const DRAWN: usize = 200;

/// Where on the piece from `a` to `b` the point nearest `p` is (0 at `a`, 1 at `b`), and how far that is from `p`.
fn nearest_on_piece(p: &[f64], a: &[f64], b: &[f64]) -> (f64, f64) {
    let length: f64 = a.iter().zip(b).map(|(a, b)| (b - a) * (b - a)).sum();
    let along: f64 = p.iter().zip(a).zip(b).map(|((p, a), b)| (p - a) * (b - a)).sum();
    let along = if length > 0.0 { (along / length).clamp(0.0, 1.0) } else { 0.0 };
    let distance = (0..p.len()).map(|i| (a[i] + along * (b[i] - a[i]) - p[i]).powi(2)).sum::<f64>().sqrt();
    (along, distance)
}

/// What only the window reads, apart from `Event`s (which the model drains): the travelled path's points with
/// their speed and plan, and whether the machine tells a mode to show.
#[derive(Debug, Default)]
pub struct ViewNews {
    /// The path started anew since the last read: what the window holds of it ends.
    pub restarted: bool,
    pub trail: Vec<TrailPoint>,
    pub has_mode: bool,
}

/// Swings per second of the mode in the 3D view: slowed down to about one, so that the eye can follow it.
pub const MODE_SHOWN_HZ: f64 = 1.0;
/// How far the mode's amplitude swings, in m, per time the view draws the deflections larger, and at most: the
/// shape moves by it whichever of carriage and tool moves most (`Machine::mode_shape`). A few millimetres read on a
/// machine of metres, and up to a tenth of a metre the parts still hang together.
pub const MODE_TRAVEL: f64 = 0.004;
pub const MODE_TRAVEL_MOST: f64 = 0.1;

/// The machine at rest at its planned pose plus its mode (`Machine::mode_shape`) swinging at `MODE_SHOWN_HZ`,
/// `seconds` after it started, with the mode's true frequency as a label by the tool. `exaggeration` scales the
/// whole shape through its amplitude, and the scene draws it at true scale (`Scene::exaggeration` 1): the scene
/// draws the carriage's part of the shape at true scale and only the lean larger, which would distort the shape.
/// `None` where the machine tells no mode. With `picked` (a mode of the mode list) that mode at its own pose, its
/// shape complex: the state swings as rest + a (re sin + im cos), every part with its own phase.
pub fn mode_scene(
    sim: &Sim,
    exaggeration: f64,
    seconds: f64,
    picked: Option<&crate::insight::ShownMode>,
) -> Option<Scene> {
    let machine = &sim.machine;
    let (pose, hz, re, im) = match picked.filter(|p| p.re.len() == machine.state_len()) {
        Some(p) => (p.pose.as_slice(), p.hz, p.re.clone(), p.im.clone()),
        None => {
            let (hz, shape) = machine.mode_shape(sim.control.planned_pos())?;
            let n = shape.len();
            (sim.control.planned_pos(), hz, shape, vec![0.0; n])
        }
    };
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(pose, &mut state, &mut torque);
    let (sin, cos) = (std::f64::consts::TAU * MODE_SHOWN_HZ * seconds).sin_cos();
    let amplitude = (MODE_TRAVEL * exaggeration).min(MODE_TRAVEL_MOST);
    state.iter_mut().zip(re.iter().zip(&im)).for_each(|(s, (r, i))| *s += amplitude * (r * sin + i * cos));
    let mut scene = Scene { exaggeration: 1.0, ..Scene::default() };
    machine.scene(&state, &mut scene);
    let (mut pos, mut vel) = (vec![0.0; pose.len()], vec![0.0; pose.len()]);
    machine.tool_state(&state, &mut pos, &mut vel);
    (scene.tool, scene.planned) = (machine.scene_point(&pos), machine.scene_point(pose));
    let at = scene.tool.unwrap_or_default();
    // The live values drawn from the swinging state would show the swing, not the machine: only the mode's label.
    scene.labels.clear();
    scene.labels.push(Label {
        pos: [at[0] + 0.1, at[1], at[2]],
        owner_key: "ui-view-mode-label",
        value: hz,
        unit_key: "unit-hz",
        decimals: 1,
    });
    Some(scene)
}

/// So many scenes wait at most, a quarter of a second of them.
const SCENES: usize = 50;
/// Between two scenes of a run at the speed asked for, s of the user's: more to a second than a screen has pictures.
const SCENE_EVERY: f64 = 0.005;

/// What the simulation has produced and the interface has not read yet. It is bounded, so that a window
/// that stalls costs samples and not memory: of the samples the newest `BACKLOG` are kept, of the scenes
/// newest `SCENES`, of the travelled path the newest `TRAIL` points. Answers to requests are few and are all kept.
#[derive(Debug, Default)]
pub struct Outbox {
    events: VecDeque<Event>,
    samples: usize,
    scenes: usize,
}

impl Outbox {
    pub fn push(&mut self, event: Event) {
        match &event {
            Event::Scene(..) if self.scenes == SCENES => {
                let oldest = self.events.iter().position(|waiting| matches!(waiting, Event::Scene(..)));
                oldest.and_then(|at| self.events.remove(at));
            }
            Event::Scene(..) => self.scenes += 1,
            // The points that wait belong to the path that ends here.
            Event::TrailStart(_) => self.events.retain(|waiting| !matches!(waiting, Event::Trail(_))),
            Event::Trail(points) => {
                if let Some(Event::Trail(waiting)) =
                    self.events.iter_mut().find(|waiting| matches!(waiting, Event::Trail(_)))
                {
                    return extend_trail(waiting, points);
                }
            }
            Event::Sample(..) if self.samples == BACKLOG => {
                let oldest = self.events.iter().position(|waiting| matches!(waiting, Event::Sample(..)));
                oldest.and_then(|at| self.events.remove(at));
            }
            Event::Sample(..) => self.samples += 1,
            _ => {}
        }
        self.events.push_back(event);
    }

    pub fn drain(&mut self) -> Vec<Event> {
        (self.samples, self.scenes) = (0, 0);
        self.events.drain(..).collect()
    }
}

/// The simulation and the handling of requests, without any thread or clock. The session thread
/// drives it; tests drive it directly, which makes them exact.
pub struct Runner {
    pub sim: Sim,
    entry: &'static MachineEntry,
    /// Base steps between two samples: one sample per millisecond.
    sample_every: u64,
    /// A drive has tripped and this has been reported.
    tripped: bool,
    /// The refused pick (`Sim::pick_refused`) that has been reported.
    pick_refused: Option<&'static str>,
    /// A monitor's trip (`Controller::fault`) and the stop after it have been reported.
    fault_told: bool,
    stop_told: bool,
    /// The last point reported of the travelled path; `None` while none is recorded.
    trail: Option<[f64; 3]>,
    /// The travelled path still grows: its trajectory runs. Finished, it stays shown as it is.
    recording: bool,
    /// The points of `Event::Trail` since the session thread last took them, with their speed and plan, and whether
    /// the path started anew meanwhile (`ViewNews`).
    pub trail_points: Vec<TrailPoint>,
    pub trail_restarted: bool,
    /// The setpoints of the path so far, a new one per profile cycle, the newest `DRAWN`, and the simulated time the
    /// newest is for: the path the plan has drawn, which the travelled path is measured against.
    drawn: VecDeque<Vec<f64>>,
    drawn_at: f64,
    /// The pass and segment of the cycle last told (`Event::Segment`): with the pass, one segment alone changes too.
    segment: Option<(u64, usize)>,
    /// The machine has holding brakes; whether they are closed, and what the valves were last told (`Event::Switched`).
    brakes: bool,
    switched: (bool, Vec<f64>),
}

impl Runner {
    pub fn new(entry: &'static MachineEntry, cfg: &Config) -> Result<Self, ConfigError> {
        let sim = Sim::new(entry, cfg)?;
        let sample_every = (1e-3 / sim.dt).round().max(1.0) as u64;
        Ok(Self {
            brakes: cfg.f64("motor.brake_torque_nm").is_ok_and(|torque| torque > 0.0),
            switched: (sim.plant_brake(), sim.control.valves.clone()),
            sim,
            entry,
            sample_every,
            tripped: false,
            pick_refused: None,
            fault_told: false,
            stop_told: false,
            trail: None,
            recording: false,
            trail_points: Vec::new(),
            trail_restarted: false,
            drawn: VecDeque::new(),
            drawn_at: 0.0,
            segment: None,
        })
    }

    pub fn handle(&mut self, request: Request, events: &mut Vec<Event>) {
        match request {
            Request::Command(command) => {
                // A path the machine takes starts the travelled path anew, a cycle ends it; refused, neither.
                let (path, cycle) = (
                    matches!(command, Command::Trajectory(_) | Command::FedTrajectory(..)),
                    matches!(command, Command::StartCycle),
                );
                let running = self.sim.control.busy();
                let turns = !matches!(command, Command::Stop | Command::Enable | Command::Setpoint(_));
                let done = self.sim.command(command);
                if turns && done.is_ok() {
                    events.push(Event::Taken(self.sim.time()));
                }
                match done {
                    Err(e) => events.push(Event::Refused(e.key, String::new())),
                    Ok(()) if path || cycle => {
                        self.start_trail(if path { self.sim.tool_point() } else { None }, events)
                    }
                    // Another command ends the path only if it ends the trajectory (drives off). A stop after the
                    // segment or an enable is taken while it runs and leaves it running.
                    Ok(()) => self.recording &= running && self.sim.control.busy(),
                }
            }
            Request::Reconfigure(cfg) => self.reconfigure(&mut vec![cfg], events),
            Request::Pause(_)
            | Request::Speed(_)
            | Request::Late(_)
            | Request::Exaggeration(_)
            | Request::Mode(_)
            | Request::ModeShape(_)
            | Request::ModePhase(_)
            | Request::Quit => {}
        }
    }

    /// Applies the configs asked for since the last call, oldest first: the newest that is not refused, and of the ones
    /// before it none. An edit takes a machine some hundredths of a second, and a drag sends one a frame.
    pub fn reconfigure(&mut self, waiting: &mut Vec<Config>, events: &mut Vec<Event>) {
        let mut refused = Vec::new();
        while let Some(cfg) = waiting.pop() {
            match self.sim.reconfigure(self.entry, &cfg) {
                Ok(()) => {
                    self.start_trail(None, events);
                    events.extend(waiting.drain(..).map(|_| Event::Superseded));
                    events.push(Event::Configured(Ok(self.sim.limit_violations.clone())));
                }
                Err(e) => refused.push(Event::Configured(Err((e.key(), e.detail().into())))),
            }
        }
        events.extend(refused.into_iter().rev());
    }

    fn start_trail(&mut self, at: Option<[f64; 3]>, events: &mut Vec<Event>) {
        // Nothing to end where nothing is recorded: a parameter edit on a machine that runs no path.
        self.drawn.clear();
        if at.is_some() || self.trail.is_some() {
            events.push(Event::TrailStart(at));
            let first = at.map(|at| self.trail_point(at));
            self.trail_restarted = true;
            self.trail_points.clear();
            self.trail_points.extend(first);
        }
        self.trail = at;
        self.recording = at.is_some();
    }

    /// A point of the travelled path, with the nearest point of the path the plan has drawn and the tool's speed now.
    /// The plan is the setpoints the drives follow, after input shaping, as the cycle analysis measures the path error:
    /// the plan before shaping runs ahead of it by the shaper's delay on purpose, which is not an error. Its newest
    /// setpoint is carried on by its speed to now: it changes once per profile cycle (1 ms), and the tool between two
    /// stood up to its speed times the cycle from the last (0.8 mm at 0.8 m/s), which read as error where there was
    /// none. Measured to the path and not to where the plan is now, the error is the one the path error peak of the
    /// path's analysis is the largest of: a tool on the path but behind the plan is not off it.
    /// The speed is the length of the speeds of the axes in m; a turning axis adds nothing.
    fn trail_point(&self, at: [f64; 3]) -> TrailPoint {
        let axes = self.sim.machine.axes().len();
        let (mut pos, mut vel) = (vec![0.0; axes], vec![0.0; axes]);
        self.sim.machine.tool_state(&self.sim.state, &mut pos, &mut vel);
        let control = &self.sim.control;
        let ahead = if self.drawn.is_empty() { 0.0 } else { self.sim.time() - self.drawn_at };
        let lead: Vec<f64> = control.set_pos.iter().zip(&control.set_vel).map(|(p, v)| p + v * ahead).collect();
        let (mut nearest, mut off) = ((&lead, &lead, 0.0), nearest_on_piece(&pos, &lead, &lead).1);
        let mut newer = &lead;
        for older in self.drawn.iter().rev() {
            let (along, distance) = nearest_on_piece(&pos, older, newer);
            if distance < off {
                (nearest, off) = ((older, newer, along), distance);
            }
            newer = older;
        }
        let (a, b, along) = nearest;
        let nearest: Vec<f64> = a.iter().zip(b).map(|(a, b)| a + along * (b - a)).collect();
        let planned = self.sim.machine.scene_point(&nearest).unwrap_or(at);
        TrailPoint {
            at,
            planned,
            speed: crate::insight::linear_speed(
                self.sim.machine.axes().iter().zip(&vel).map(|(a, v)| (a.unit == "m", *v)),
            ),
            time: self.sim.time(),
        }
    }

    /// The machine as it stands, its deflections drawn `exaggeration` times as large, with where the plan has the tool.
    pub fn scene(&mut self, exaggeration: f64) -> Scene {
        let mut scene = Scene { exaggeration, ..Scene::default() };
        self.sim.scene(&mut scene);
        scene.planned = self.sim.machine.scene_point(self.sim.control.planned_pos());
        scene
    }

    /// Runs whole base steps for `seconds` of simulated time and reports the samples.
    pub fn advance(&mut self, seconds: f64, events: &mut Vec<Event>) {
        let mut travelled = Vec::new();
        for _ in 0..(seconds / self.sim.dt).round() as u64 {
            self.sim.step();
            let control = &self.sim.control;
            let segment = control.cycle_segment().map(|i| (control.cycle_passes(), i));
            if segment != self.segment {
                self.segment = segment;
                events.push(Event::Segment(segment.map(|s| s.1), self.sim.time()));
            }
            let closed = self.sim.plant_brake();
            if closed != self.switched.0 && self.brakes {
                events.push(Event::Switched(Switched::Brake));
            }
            self.switched.0 = closed;
            if self.sim.control.valves != self.switched.1 {
                self.switched.1.clone_from(&self.sim.control.valves);
                events.push(Event::Switched(Switched::Valve));
            }
            // A new setpoint, for the time at the start of the step (the profile runs first in it).
            if self.recording && self.drawn.back() != Some(&self.sim.control.set_pos) {
                if self.drawn.len() == DRAWN {
                    self.drawn.pop_front();
                }
                self.drawn.push_back(self.sim.control.set_pos.clone());
                self.drawn_at = self.sim.time() - self.sim.dt;
            }
            if self.recording
                && let Some(last) = self.trail
                && let Some(tool) = self.sim.tool_point()
                && (0..3).map(|i| (tool[i] - last[i]).powi(2)).sum::<f64>() > 1e-8
            {
                travelled.push(tool);
                let point = self.trail_point(tool);
                self.trail_points.push(point);
                self.trail = Some(tool);
            }
            // The trajectory is through, and what an input shaper still holds back of it: the path ends with it.
            self.recording &= self.sim.control.busy() || self.sim.control.set_vel.iter().any(|v| *v != 0.0);
            if self.sim.step.is_multiple_of(self.sample_every) {
                let mut sample = Vec::new();
                self.sim.sample(&mut sample);
                events.push(Event::Sample(sample, self.sim.tool_point()));
            }
            // A trip takes every drive off, which otherwise shows only as a machine that stops. Said once
            // per trip; the drives stay tripped until they are enabled.
            let tripped = self.sim.control.drives.iter().any(|drive| drive.tripped);
            if tripped && !self.tripped {
                events.push(Event::Refused("ui-drive-tripped", String::new()));
            }
            self.tripped = tripped;
            if let Some(why) = self.sim.pick_refused.filter(|_| self.pick_refused.is_none()) {
                events.push(Event::Refused(why, String::new()));
            }
            self.pick_refused = self.sim.pick_refused;
            // A monitor's trip (effects.drive_monitoring): which, and each drive's fault reaction, at once while the
            // axes ramp down or coast; then how far each axis went until the machine stood.
            if let Some(fault) = &self.sim.control.fault {
                let motors = self.sim.machine.motors();
                if !self.fault_told {
                    let detail = format!("{}, {:.3} s", motors[fault.drive].id, fault.time);
                    events.push(Event::Refused("ui-drive-fault", detail));
                    events.push(Event::Refused(fault.monitor.key(), String::new()));
                    for (k, motor) in motors.iter().enumerate() {
                        events.push(Event::Refused(self.sim.control.fault_reaction(k).key(), motor.id.to_string()));
                    }
                    self.fault_told = true;
                }
                if let (Some(stopped), false) = (fault.stopped, self.stop_told) {
                    let axes = self.sim.machine.axes();
                    let distances: Vec<String> = axes
                        .iter()
                        .zip(&fault.stopping)
                        .map(|(axis, d)| format!("{} {:.1} m{}", axis.id, d * 1e3, axis.unit))
                        .collect();
                    events
                        .push(Event::Refused("ui-drive-stopped", format!("{stopped:.3} s; {}", distances.join(", "))));
                    self.stop_told = true;
                }
            } else {
                (self.fault_told, self.stop_told) = (false, false);
            }
        }
        if !travelled.is_empty() {
            events.push(Event::Trail(travelled));
        }
        // Bounded as the path is, for a runner whose points nobody takes (the tests).
        self.trail_points.drain(..self.trail_points.len().saturating_sub(TRAIL));
    }
}

/// How many pieces each axis's travel is cut into (`travel_lines`): enough for a turning axis's arc to read as one.
const TRAVEL_STEPS: usize = 24;

/// Each axis's travel as a line in the scene: where the tool goes (`Machine::scene_point`) as that axis alone runs
/// from its `min` to its `max` with the others at `pose`. Axes that do not move the tool in the scene (no mapping, or
/// less than a millimetre) and limits that are not numbers have none; the lines come with the index of their axis.
pub fn travel_lines(machine: &dyn sim_core::Machine, pose: &[f64]) -> Vec<(usize, Vec<[f64; 3]>)> {
    let mut lines = Vec::new();
    for (i, axis) in machine.axes().iter().enumerate().filter(|(i, _)| *i < pose.len()) {
        if !(axis.min.is_finite() && axis.max.is_finite() && axis.max > axis.min) {
            continue;
        }
        let line: Option<Vec<[f64; 3]>> = (0..=TRAVEL_STEPS)
            .map(|k| {
                let mut at = pose.to_vec();
                at[i] = axis.min + (axis.max - axis.min) * k as f64 / TRAVEL_STEPS as f64;
                machine.scene_point(&at)
            })
            .collect();
        // How far the line strays from its first point: a turning axis whose end meets its start still has reach.
        let reach = line.as_ref().map_or(0.0, |l| {
            l.iter().map(|p| (0..3).map(|c| (p[c] - l[0][c]).powi(2)).sum::<f64>().sqrt()).fold(0.0, f64::max)
        });
        if let Some(line) = line.filter(|_| reach >= 1e-3) {
            lines.push((i, line));
        }
    }
    lines
}

/// The machine's parts at rest (`Machine::equilibrium`) with each axis in turn at five places from its `min` to its
/// `max` (a turning axis's quarters) and the others at `pose`: where the parts can go.
pub fn reach_parts(machine: &dyn sim_core::Machine, pose: &[f64]) -> Vec<sim_core::Part> {
    let (mut parts, mut state, mut torque) = (Vec::new(), Vec::new(), vec![0.0; machine.motors().len()]);
    for (i, axis) in machine.axes().iter().enumerate().filter(|(i, a)| *i < pose.len() && (a.max - a.min).is_finite()) {
        for k in 0..=4 {
            let mut at = pose.to_vec();
            at[i] = axis.min + (axis.max - axis.min) * k as f64 / 4.0;
            machine.equilibrium(&at, &mut state, &mut torque);
            let mut scene = Scene::default();
            machine.scene(&state, &mut scene);
            parts.append(&mut scene.parts);
        }
    }
    parts
}

pub struct Session {
    requests: Sender<Request>,
    events: Arc<Mutex<Outbox>>,
    /// `None` where a `Driver` runs it.
    thread: Option<JoinHandle<()>>,
    news: Arc<Mutex<ViewNews>>,
    pub signals: Vec<SignalInfo>,
    pub axes: Vec<AxisInfo>,
    /// Where each axis's travel lies in the scene (`travel_lines`) with the other axes where the machine started, with
    /// the index of the axis: for the 3D view's travel limits.
    pub travel: Vec<(usize, Vec<[f64; 3]>)>,
    pub motors: Vec<MotorInfo>,
    /// Per motor: linear (m, m/s, N), `Machine::motor_linear`.
    pub motor_linear: Vec<bool>,
    /// The parts wherever the axes take them (`reach_parts`): for the 3D view to frame.
    pub reach: Vec<sim_core::Part>,
}

/// The simulation of a `Session` where the thread that has it says how far it goes.
pub struct Driver {
    runner: Runner,
    inbox: Receiver<Request>,
    outbox: Arc<Mutex<Outbox>>,
    news: Arc<Mutex<ViewNews>>,
    /// The scenes of the two steps around the moment last asked for.
    scenes: crate::replay::Scenes,
}

impl Driver {
    /// Runs in real time until the session is gone.
    fn live(self) {
        let Self { mut runner, inbox, outbox, news, .. } = self;
        let (mut paused, mut speed, mut owed, mut exaggeration) = (false, 1.0, 0.0, 1.0);
        // When the mode started showing; meanwhile the simulation waits.
        let mut mode: Option<Instant> = None;
        let mut phase_seconds = None;
        let mut picked: Option<crate::insight::ShownMode> = None;
        let (mut last, mut last_scene) = (Instant::now(), Instant::now() - Duration::from_secs(1));
        // The simulated time the next scene is due.
        let mut due = 0.0;
        let mut last_mode = last_scene;
        let (mut batch, mut configs) = (Vec::new(), Vec::new());
        let mut wake = None;
        loop {
            loop {
                let request = wake.take().map_or_else(|| inbox.try_recv(), Ok);
                // Commands stay in their place among the configs.
                if !configs.is_empty() && matches!(request, Ok(Request::Command(_)) | Err(TryRecvError::Empty)) {
                    runner.reconfigure(&mut configs, &mut batch);
                }
                match request {
                    // Asked to end, or nobody is left to ask.
                    Ok(Request::Quit) | Err(TryRecvError::Disconnected) => return,
                    Ok(Request::Pause(on)) => paused = on,
                    Ok(Request::Speed(factor)) => speed = factor.clamp(0.0, 100.0),
                    // A run that waits is told so again at every picture: not one wait after the other.
                    Ok(Request::Late(by)) if by.is_finite() => {
                        owed = if by < 0.0 { f64::min(owed, by) } else { owed + by }
                    }
                    Ok(Request::Exaggeration(factor)) => exaggeration = factor.clamp(1.0, 1.0e4),
                    Ok(Request::Mode(on)) => mode = if on { mode.or(Some(Instant::now())) } else { None },
                    Ok(Request::ModeShape(shape)) => picked = shape,
                    Ok(Request::ModePhase(phase)) => {
                        phase_seconds =
                            phase.filter(|p| p.is_finite()).map(|p| p.rem_euclid(360.0) / (360.0 * MODE_SHOWN_HZ))
                    }
                    Ok(Request::Reconfigure(cfg)) => configs.push(cfg),
                    Ok(other) => runner.handle(other, &mut batch),
                    Err(TryRecvError::Empty) => break,
                }
            }
            // The wall clock only decides how many steps are due; the core never sees it.
            let now = Instant::now();
            if !paused && mode.is_none() {
                owed += (now - last).as_secs_f64() * speed;
            }
            last = now;
            // A machine too slow for the requested speed falls behind instead of piling up work.
            owed = f64::min(owed, 0.05);
            let whole = (owed.max(0.0) / runner.sim.dt).floor() * runner.sim.dt;
            owed -= whole;
            // Scenes at even simulated times, however late this thread wakes: `SCENE_EVERY` apart as the user sees
            // them, so that a slowed run has as many to a second as a fast one.
            let (every, until) = ((SCENE_EVERY * speed).max(runner.sim.dt), runner.sim.time() + whole);
            due = f64::clamp(due, runner.sim.time(), runner.sim.time() + every);
            while due <= until && !paused && mode.is_none() {
                runner.advance(due - runner.sim.time(), &mut batch);
                batch.push(Event::Scene(runner.scene(exaggeration), runner.sim.tool_point()));
                (due, last_scene) = (due + every, now);
            }
            runner.advance(until - runner.sim.time(), &mut batch);
            let still = if mode.is_some() { phase_seconds.is_some() } else { paused || speed == 0.0 };
            if still || now - last_scene > Duration::from_millis(8) {
                let swinging = mode.and_then(|since| {
                    mode_scene(
                        &runner.sim,
                        exaggeration,
                        phase_seconds.unwrap_or_else(|| since.elapsed().as_secs_f64()),
                        picked.as_ref(),
                    )
                });
                batch.push(match swinging {
                    Some(scene) => Event::Scene(scene, None),
                    None => Event::Scene(runner.scene(exaggeration), runner.sim.tool_point()),
                });
                last_scene = now;
            }
            if still || now - last_mode > Duration::from_millis(100) {
                last_mode = now;
                // The eigenproblem can be expensive. Never hold the window's
                // lock while solving it, especially on a multi-leg machine.
                let has_mode =
                    picked.is_some() || runner.sim.machine.mode_shape(runner.sim.control.planned_pos()).is_some();
                if let Ok(mut news) = news.lock() {
                    news.has_mode = has_mode;
                }
            }
            tell_news(&mut runner, &news);
            // Held only to move the batch over: the interface never makes the physics wait for a frame.
            let Ok(mut outbox) = outbox.lock() else { return };
            batch.drain(..).for_each(|event| outbox.push(event));
            drop(outbox);
            // The final scene and mode status are already delivered. An
            // edit, unpause, phase change or Quit wakes us immediately.
            // Never catch up the wall time spent paused.
            if still {
                let Ok(next) = inbox.recv() else { return };
                wake = Some(next);
                last = Instant::now();
            } else {
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }

    /// Where the tool truly is at the last step made for `scene_at`.
    pub fn tool(&self) -> Option<[f64; 3]> {
        self.runner.sim.tool_point()
    }

    /// The machine at the simulated time `time`, which only goes on: between two steps mixed of both, so that a film slowed
    /// down a hundred times moves evenly. What the run told on the way is in the session.
    pub fn scene_at(&mut self, time: f64, exaggeration: f64) -> Scene {
        let mut told = Vec::new();
        while let Ok(request) = self.inbox.try_recv() {
            self.runner.handle(request, &mut told);
        }
        let dt = self.runner.sim.dt;
        // A hair over, so that a moment that is a step's but for its last digit is that step's.
        let before = (time / dt + 1e-6).floor().max(0.0);
        for step in [before, before + 1.0] {
            let to_go = step * dt - self.runner.sim.time();
            if self.scenes.is_empty() || to_go > 0.5 * dt {
                self.runner.advance(to_go.max(0.0), &mut told);
                self.scenes.push_back((self.runner.sim.time(), self.runner.scene(exaggeration)));
            }
        }
        self.scenes.drain(..self.scenes.len().saturating_sub(2));
        tell_news(&mut self.runner, &self.news);
        if let Ok(mut outbox) = self.outbox.lock() {
            told.into_iter().for_each(|event| outbox.push(event));
        }
        crate::replay::at(&self.scenes, time).unwrap_or_default()
    }
}

/// Hands the travelled path's new points on to the window.
fn tell_news(runner: &mut Runner, news: &Mutex<ViewNews>) {
    if let Ok(mut news) = news.lock() {
        if std::mem::take(&mut runner.trail_restarted) {
            (news.restarted, news.trail) = (true, Vec::new());
        }
        news.trail.append(&mut runner.trail_points);
        let over = news.trail.len().saturating_sub(TRAIL);
        news.trail.drain(..over);
    }
}

impl Session {
    /// The machine simulated in real time, on a thread of its own.
    pub fn start(entry: &'static MachineEntry, cfg: &Config) -> Result<Self, ConfigError> {
        let (mut session, driver) = Self::driven(entry, cfg)?;
        session.thread = Some(std::thread::spawn(move || {
            crate::threads::go_first();
            driver.live()
        }));
        Ok(session)
    }

    /// The machine simulated no further than the `Driver` is told to: for a film, whose pictures are of set moments.
    pub fn driven(entry: &'static MachineEntry, cfg: &Config) -> Result<(Self, Driver), ConfigError> {
        let runner = Runner::new(entry, cfg)?;
        let signals = runner.sim.signal_infos();
        let (axes, motors) = (runner.sim.machine.axes().to_vec(), runner.sim.machine.motors().to_vec());
        let motor_linear = (0..motors.len()).map(|k| runner.sim.machine.motor_linear(k)).collect();
        let travel = travel_lines(runner.sim.machine.as_ref(), runner.sim.control.planned_pos());
        let reach = reach_parts(runner.sim.machine.as_ref(), runner.sim.control.planned_pos());
        let (requests, inbox) = channel();
        let events = Arc::new(Mutex::new(Outbox::default()));
        let news = Arc::new(Mutex::new(ViewNews::default()));
        if let Ok(mut outbox) = events.lock() {
            outbox.push(Event::Limits(runner.sim.limit_violations.clone()));
        }
        let driver = Driver { runner, inbox, outbox: events.clone(), news: news.clone(), scenes: Default::default() };
        let session = Self { requests, events, thread: None, news, signals, axes, travel, motors, motor_linear, reach };
        Ok((session, driver))
    }

    /// The travelled path's points with their speed and plan since the last call, whether the path started anew
    /// before them (`ViewNews`), and whether the machine tells a mode to show. Never waits long.
    pub fn view_news(&self) -> ViewNews {
        let take = |news: &mut ViewNews| ViewNews {
            restarted: std::mem::take(&mut news.restarted),
            trail: std::mem::take(&mut news.trail),
            has_mode: news.has_mode,
        };
        self.news.lock().map(|mut news| take(&mut news)).unwrap_or_default()
    }

    /// Everything the simulation has produced since the last call, less what `Outbox` dropped. Never waits.
    pub fn drain(&self) -> Vec<Event> {
        self.events.lock().map(|mut events| events.drain()).unwrap_or_default()
    }

    /// The simulation thread is gone. Nobody asked it to end while the session lives, so it panicked.
    pub fn ended(&self) -> bool {
        self.thread.as_ref().is_some_and(JoinHandle::is_finished)
    }

    pub fn send(&self, request: Request) {
        let _ = self.requests.send(request);
    }
}

impl Drop for Session {
    /// The thread is told to end and left to it. Waiting for it here would hold up the window for as long
    /// as the steps it is in the middle of take, when the machine is switched.
    fn drop(&mut self) {
        self.send(Request::Quit);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    #[test]
    fn a_paused_session_wakes_for_edits_without_repeating_the_scene() {
        let entry = sim_machines::MACHINES[1];
        let (session, driver) = Session::driven(entry, &entry.config()).unwrap();
        // Queue before starting: the first scene is already at rest.
        session.send(Request::Pause(true));
        let thread = std::thread::spawn(move || driver.live());
        let next = || {
            let until = Instant::now() + Duration::from_secs(10);
            loop {
                let events = session.drain();
                if let Some(scene) =
                    events.into_iter().find_map(|e| if let Event::Scene(s, _) = e { Some(s) } else { None })
                {
                    break scene;
                }
                assert!(Instant::now() < until);
                std::thread::sleep(Duration::from_millis(2));
            }
        };
        let first = next();
        std::thread::sleep(Duration::from_millis(100));
        assert!(session.drain().is_empty());
        session.send(Request::Exaggeration(12.));
        let edited = next();
        assert_eq!((edited.time, edited.exaggeration), (first.time, 12.));
        session.send(Request::Pause(false));
        let _ = next();
        session.send(Request::Quit);
        thread.join().unwrap();
    }

    /// A film's simulation goes to the moments asked for and no further, and between two steps the parts are between: at a
    /// hundredth of a step apart the tool goes on evenly. It is the run the machine makes
    /// live: the same samples.
    #[test]
    fn a_driven_session_is_the_same_run_at_the_moments_asked_for() {
        let entry = sim_machines::MACHINES[0];
        let cfg = entry.config();
        let (session, mut driver) = Session::driven(entry, &cfg).unwrap();
        session.send(Request::Command(Command::StartCycle));
        let samples = |events: Vec<Event>| -> Vec<Vec<f64>> {
            events.into_iter().filter_map(|e| if let Event::Sample(s, _) = e { Some(s) } else { None }).collect()
        };
        assert_eq!(driver.scene_at(0.0, 1.0).time, 0.0);
        let mut last = driver.scene_at(0.3, 1.0);
        assert!((0.3..0.3 + 3.0 * driver.runner.sim.dt).contains(&driver.runner.sim.time()));
        let dt = driver.runner.sim.dt;
        let mut ways = Vec::new();
        for k in 1..=200 {
            let scene = driver.scene_at(0.3 + k as f64 * dt / 100.0, 1.0);
            let (a, b) = (last.tool.unwrap(), scene.tool.unwrap());
            ways.push((0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt());
            last = scene;
        }
        let (least, most) = ways.iter().fold((f64::MAX, 0.0f64), |(l, m), w| (l.min(*w), m.max(*w)));
        assert!(least > 0.5 * most && most > 0.0, "{least} {most}");
        let mut runner = Runner::new(entry, &cfg).unwrap();
        let mut events = Vec::new();
        runner.handle(Request::Command(Command::StartCycle), &mut events);
        runner.advance(driver.runner.sim.time(), &mut events);
        let (own, live) = (samples(session.drain()), samples(events));
        assert!(own.len() > 290 && own == live, "{} {}", own.len(), live.len());
        assert!(!session.ended());
    }

    /// A reader that is behind: the queue used to grow without bound. It keeps the newest samples, the
    /// newest scene and every answer.
    #[test]
    fn a_reader_that_is_behind_costs_samples_and_not_memory() {
        let mut outbox = Outbox::default();
        outbox.push(Event::Refused("first", String::new()));
        for n in 0..3 * BACKLOG {
            outbox.push(Event::Sample(vec![n as f64], None));
            if n % 8 == 0 {
                outbox.push(Event::Scene(Scene::default(), None));
            }
            if n == BACKLOG {
                outbox.push(Event::Configured(Ok(Vec::new())));
            }
            assert!(outbox.events.len() <= BACKLOG + SCENES + 2);
        }
        let events = outbox.drain();
        let samples: Vec<f64> =
            events.iter().filter_map(|e| if let Event::Sample(s, _) = e { Some(s[0]) } else { None }).collect();
        assert_eq!(
            (samples.len(), samples[0], samples[BACKLOG - 1]),
            (BACKLOG, (2 * BACKLOG) as f64, (3 * BACKLOG - 1) as f64)
        );
        assert!(samples.windows(2).all(|w| w[1] == w[0] + 1.0), "the samples that are left are out of order");
        assert!((1..=SCENES).contains(&events.iter().filter(|e| matches!(e, Event::Scene(..))).count()));
        assert!(
            matches!(events[0], Event::Refused("first", _))
                && events.iter().any(|e| matches!(e, Event::Configured(Ok(_))))
        );
        // Read, the queue starts anew.
        outbox.push(Event::Sample(vec![0.0], None));
        assert_eq!(outbox.drain().len(), 1);
    }

    /// The same through a session whose reader sleeps until samples have been dropped: what it then reads is bounded and
    /// ends with the newest state, and the simulation thread was never held up. Waited for by what waits in the queue and
    /// not by the clock, so that a loaded machine only takes longer.
    #[test]
    fn a_session_whose_reader_sleeps_still_delivers_the_newest_state() {
        let entry = sim_machines::MACHINES[0];
        let session = Session::start(entry, &entry.config()).unwrap();
        session.send(Request::Speed(100.0));
        let start = Instant::now();
        let patience = || {
            assert!(start.elapsed() < Duration::from_secs(120), "the simulation thread stands still");
            std::thread::sleep(Duration::from_millis(5));
        };
        // Looked at, not read: the oldest sample waiting is of 0.5 s once the first 500 have been dropped.
        let time = |e: &Event| if let Event::Sample(s, _) = e { Some(s[0]) } else { None };
        while session.events.lock().unwrap().events.iter().find_map(time).is_none_or(|oldest| oldest < 0.5) {
            assert!(session.events.lock().unwrap().events.len() <= BACKLOG + SCENES + 1, "more waits than is kept");
            patience();
        }
        session.send(Request::Speed(1.0));
        let events = session.drain();
        let mut times: Vec<f64> = events.iter().filter_map(time).collect();
        assert_eq!(times.len(), BACKLOG);
        assert!(events.len() <= BACKLOG + SCENES + 1, "{} events waited", events.len());
        assert!((1..=SCENES).contains(&events.iter().filter(|e| matches!(e, Event::Scene(..))).count()));
        // What was read first reaches up to where the next read goes on: nothing newer was dropped. (Unless this thread
        // did not run for so long that the queue was full again: then the read after that one tells.)
        let newer = loop {
            let newer: Vec<f64> = session.drain().iter().filter_map(time).collect();
            match newer.len() {
                0 => {}
                BACKLOG => times = newer,
                _ => break newer,
            }
            patience();
        };
        let last = times[times.len() - 1];
        assert!((newer[0] - last - 1e-3).abs() < 1e-9, "{last} then {}", newer[0]);
    }

    /// Edits that pile up, as a drag sends them: only the newest that is not refused is applied, and each has its answer in
    /// its place, which is how the model tells which config the simulation has (`Model::sent`).
    #[test]
    fn of_edits_that_wait_only_the_newest_is_applied() {
        let entry = sim_machines::MACHINES[0];
        let with = |torque: f64| {
            let mut config = entry.config();
            config.set("drive.peak_torque_nm", toml::Value::Float(torque)).unwrap();
            config
        };
        let mut runner = Runner::new(entry, &entry.config()).unwrap();
        let mut events = Vec::new();
        runner.reconfigure(&mut vec![with(3.6), with(0.0), with(3.5), with(0.0)], &mut events);
        assert!(
            matches!(
                events[..],
                [Event::Superseded, Event::Superseded, Event::Configured(Ok(_)), Event::Configured(Err(_))]
            ),
            "{} answers",
            events.len()
        );
        assert_eq!(runner.sim.control.drive_params_of(0).peak_torque, 3.5);
    }

    /// Dropping a session (switching machine) does not wait for the simulation thread. With steps that
    /// take long, the join it used to do held the window up for as long as the thread was busy.
    #[test]
    fn dropping_a_session_does_not_wait_for_its_thread() {
        let entry = sim_machines::MACHINES[0];
        let mut slow = entry.config();
        slow.set_text("sim.substeps = 1000").unwrap();
        let session = Session::start(entry, &slow).unwrap();
        std::thread::sleep(Duration::from_millis(300));
        let start = Instant::now();
        drop(session);
        assert!(start.elapsed() < Duration::from_millis(20), "dropping the session took {:?}", start.elapsed());
    }
}
