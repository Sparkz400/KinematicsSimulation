//! The counting of a pass, step by step, into its load.

use super::*;
use crate::sim::Sim;
use sim_core::{Config, LOSS_PREFIX, RatingCheck, TORQUE_PARTS};

/// The highest a drive's thermal image (`drive::Overload`) reaches when a pass repeats for long. The pass ran from the
/// nodes [slow, chips] `start` and ended at `end` (time, nodes), with `samples` (time, nodes) between. Each node is linear
/// in its start: one started at x0 lies (x0 - start) exp(-t / tau) above the pass's at every t. The start a repeating
/// pass returns to is x0 = f / (1 - exp(-T / tau)), where f = end - start exp(-T / tau) is what the pass itself added.
/// The image is the nodes' sum.
///
/// shortcut: where the image tripped in the pass the drive lowered its current and the image is no longer linear in its
/// start; the peak is then that of the pass as it ran, corrected as if it were. It is at or above the trip anyway.
pub fn repeating_peak(
    o: &crate::drive::Overload,
    start: [f64; 2],
    samples: &[(f64, [f64; 2])],
    (t_end, end): (f64, [f64; 2]),
) -> f64 {
    let decay = |node: usize, t: f64| (-t / o.node_time_constant(node)).exp();
    let x0: [f64; 2] = std::array::from_fn(|n| {
        let added = end[n] - start[n] * decay(n, t_end);
        if t_end > 0.0 { added / (1.0 - decay(n, t_end)) } else { start[n] }
    });
    let at = |t: f64, x: [f64; 2]| (0..2).map(|n| x[n] + (x0[n] - start[n]) * decay(n, t)).sum::<f64>();
    samples.iter().chain([(t_end, end)].iter()).map(|&(t, x)| at(t, x)).fold(x0[0] + x0[1], f64::max)
}

/// What a run adds up step by step, for a cycle or a trajectory, or for any run stepped from outside (a controller of
/// the user's own, `kinematics_sim.Sim`): `step` after each `Sim::step`, then `finish` gives the load the verdicts judge.
/// The path, tracking and dwell errors are measured against the controller's plan.
#[derive(Clone)]
pub struct Tally {
    loads: Vec<MotorLoad>,
    pos: Vec<f64>,
    speed: Vec<f64>,
    pub(super) steps: u64,
    /// The steps since the last one taken, of `Sim::tally_stride`, and the time from one taken to the next, s.
    passed: u64,
    dt: f64,
    /// Steps per millisecond: belt tensions, operating points and the path are sampled that often.
    every: u64,
    /// Per motor with effects.drive_overload: its drive's thermal image when the pass began, and (time, image) once per
    /// millisecond, for `repeating_peak`.
    overload: Vec<([f64; 2], Vec<(f64, [f64; 2])>)>,
    tensions: Vec<usize>,
    /// Signals of the pulley shafts' radial loads and of the guide loads, and the slack-time counter.
    radial: Vec<usize>,
    guides: Vec<usize>,
    slack: Option<usize>,
    /// The jump counters of the driven pulleys and their sum when the measurement began; the spans' detuning signal
    /// and its lowest value at steady speed.
    jumps: Vec<usize>,
    jumps_start: f64,
    detuning: Option<usize>,
    /// The signal of the Jacobian's condition number, and its highest value.
    condition: Option<usize>,
    condition_peak: f64,
    /// The least distance to the walls of `Sim::space` so far.
    space_margin: f64,
    lowest_detuning: f64,
    /// The machine's rating checks, the places of their signal and `pair`, and per check the highest |signal| and the
    /// sums of the signal and its pair, one per sample.
    checks: Vec<(RatingCheck, usize, Option<usize>, f64, [f64; 2])>,
    strength: Option<crate::strength::Watch>,
    /// The checks on `plan.<signal>` (a limit the plan keeps: an arm's flange spin), their places among
    /// `Machine::rating_checks` (and so in `Machine::rigid_checks`), and the highest |value| on the setpoint's rigid
    /// motion, once per sample.
    plan_checks: Vec<(RatingCheck, usize, f64)>,
    sample: Vec<f64>,
    /// Every signal looked at in `sample` is one of `Sim::sample_base`: the effect views need not be sampled.
    base_only: bool,
    belt_tension: Option<(f64, f64)>,
    radial_peak: f64,
    /// Per guide: highest load and the sum of the load cubed times its axis's |speed| (rolling damage goes with distance;
    /// time where the axis is unknown), one per sample; and the sum of that weight.
    guide_loads: Vec<(f64, f64)>,
    /// `guide_life_law`.
    guide_law: (f64, f64),
    guide_weights: Vec<f64>,
    /// Per guide the place of its axis among the machine's axes, and the sum of that axis's |speed|, one per sample.
    guide_axes: Vec<Option<usize>>,
    guide_speeds: Vec<f64>,
    /// Per motor the signal of its pulley shaft's radial load, and the sums of load^3 |speed| and |speed| per sample.
    pulley_radial: Vec<Option<usize>>,
    radial_sums: Vec<(f64, f64)>,
    /// Per motor the highest radial load on its pulley shaft, sampled as `radial_peak`.
    radial_peaks: Vec<f64>,
    /// Per motor: the sum of |speed|^(5/3) over the steps, for `MotorLoad::heat_speed`.
    heat_sums: Vec<f64>,
    /// The slack-time counter when the measurement began.
    slack_start: f64,
    /// Per motor: sums of |torque|^3 |speed| and of |speed|.
    cubic: Vec<(f64, f64)>,
    /// Per motor, where the machine reports the torque at the gearbox output: its place among the machine's
    /// own signals and its sums. Looked at every step: a gear rings faster than once per millisecond.
    gear: Vec<Option<(usize, GearSums)>>,
    machine_signals: Vec<f64>,
    /// Per motor, where the machine reports the parts of its torque: their places among the machine's own signals,
    /// and per part its peak and the sum of its square.
    parts: Vec<Option<[usize; 4]>>,
    part_sums: Vec<[(f64, f64); 4]>,
    /// The energy budget: the places of the machine's loss and energy signals, the energy lost in each, the energy
    /// parts, the windings' and the DC link's stored energy and the payload energy when the measurement began, and
    /// the drives' electrical energy, copper loss per motor, the energies of resistor, rectifier, mains and line module
    /// since. The first `budget_skip` steps are not counted.
    losses: Vec<usize>,
    /// Which of them take hold at once (`TAKES_HOLD`), taken over the sub-steps.
    sudden: Vec<bool>,
    lost: Vec<f64>,
    energies: Vec<usize>,
    start: (Vec<f64>, f64, f64, f64),
    /// The windings', capacitors' and payload energy after the last step counted, where the budget ends: the stores
    /// are read where the flows stop (the machine's from `machine_signals` of that step).
    end: (f64, f64, f64),
    /// `Sim::crash_energy` when the measurement began and after the last step counted.
    crash: (f64, f64),
    /// `Sim::obstacle_energy` likewise.
    pushed: (f64, f64),
    /// `Sim::fault_energy` when the measurement began and after the last step counted.
    fault: (f64, f64),
    coupling: (f64, f64),
    /// The shaft attachments' wear and damage at the start (`Network::worn`).
    worn: Vec<crate::coupling::Worn>,
    supply: f64,
    copper: Vec<f64>,
    /// What each servo winding took beyond copper, shaft and stored energy where its back-EMF constant is not its torque
    /// constant (`Drive::emf_loss`).
    emf: Vec<f64>,
    resistor: f64,
    /// What the DC links of drives switched off lost through their bleeders (`Drive::discharge_power`).
    discharge: f64,
    drawn: f64,
    mains: f64,
    line_loss: f64,
    /// The work of the motor torques on the mechanics, as the drives integrated it.
    work: f64,
    pub(super) budget_skip: u64,
    impulse: Option<Impulse>,
    /// Per heated part the energy it lost since the measurement began, while the parts warm (effects.part_heating).
    heat: Vec<f64>,
    /// Whether the effect views (torque breakdown, energy budget) are added up: they need the machine's
    /// `effect_signals` every step.
    views: bool,
    /// Energy fed back (positive) since each motor last drew power, or drawn (negative) since it last fed back.
    braking: Vec<f64>,
    /// `CycleLoad::braking_power_peak`.
    braking_peak: f64,
    /// The setpoints of the last half second: the piece of the path the tool can be near.
    path: std::collections::VecDeque<Vec<f64>>,
    /// Of the axes in m and of those in rad (`groups`): peak, sum of squares and count; tracking; dwell.
    path_error: [(f64, f64, u64); 2],
    /// [time, place, turn] per sample (`CycleLoad::path_error_series`), the time as the simulation counts it.
    path_series: Vec<[f64; 3]>,
    tracking_error: [f64; 2],
    dwell_error: [f64; 2],
    /// A sample fell in the second half of a dwell; one while the setpoint moved (`CycleLoad::undwelt`, `unmoved`).
    dwelt: bool,
    moved: bool,
    /// The tool's axes in m and those in rad, by index.
    groups: [Vec<usize>; 2],
    /// With `[conveyor]`: the most the tool was from the gripped part along the belt, and the parts missed before.
    pick_tracking: f64,
    missed_before: u64,
    /// How the held part moves, and `CycleLoad::held_accelerations`.
    held_motion: crate::gripper::HeldMotion,
    held: Vec<crate::gripper::Held>,
    liquid: Option<crate::liquid::Watch>,
    grip: Option<[f64; 2]>,
    changer: crate::tool_changer::Watch,
    /// With `limit_plots`: what the held part is judged by, and per check the sample that has asked most so far; `held`
    /// then gets those alone.
    worst_hold: Option<(crate::gripper::Handling, [Option<(f64, crate::gripper::Held)>; 3])>,
    /// The most operating points per motor and path-error rows kept (`limit_plots`); `usize::MAX` keeps every sample.
    plot_limit: usize,
    /// The thinning of each motor's operating points, then of the path-error rows.
    thinning: Vec<Thinning>,
}

/// How a list that is only plotted is kept to a limit: it holds every `stride`th row of those pushed so far, and when
/// it passes the limit every second row goes and the stride doubles.
#[derive(Clone, Copy)]
struct Thinning {
    stride: u64,
    seen: u64,
}

impl Thinning {
    fn push<T>(&mut self, rows: &mut Vec<T>, limit: usize, row: T) {
        if self.seen.is_multiple_of(self.stride) {
            rows.push(row);
            if rows.len() > limit {
                let mut keep = false;
                rows.retain(|_| {
                    keep = !keep;
                    keep
                });
                self.stride *= 2;
            }
        }
        self.seen += 1;
    }
}

/// Distance from `p` to the piece of line between `a` and `b`, in the axes `axes` alone.
fn distance_to_piece(p: &[f64], a: &[f64], b: &[f64], axes: &[usize]) -> f64 {
    // Without closures behind references: the path error asks this 500 times per millisecond.
    let (ab, ap) = (|i: usize| b[i] - a[i], |i: usize| p[i] - a[i]);
    let length = axes.iter().map(|&i| ab(i) * ab(i)).sum::<f64>();
    let along =
        if length > 0.0 { (axes.iter().map(|&i| ap(i) * ab(i)).sum::<f64>() / length).clamp(0.0, 1.0) } else { 0.0 };
    // (+ 0: an empty sum is -0.)
    axes.iter().map(|&i| (ap(i) - along * ab(i)).powi(2)).sum::<f64>().sqrt() + 0.0
}

impl Tally {
    pub fn new(sim: &Sim, views: bool) -> Self {
        let motors = sim.machine.motors().len();
        let infos = sim.signal_infos();
        let named = |start: &str, end: &str| -> Vec<usize> {
            infos
                .iter()
                .enumerate()
                .filter(|(_, s)| s.id.starts_with(start) && s.id.ends_with(end))
                .map(|(i, _)| i)
                .collect()
        };
        let guides = named("axis.", ".guide_load");
        let own = sim.machine.signal_infos();
        let gear = |motor: &sim_core::MotorInfo| {
            Some((own.iter().position(|s| s.id == format!("gearbox.{}.output_torque", motor.id))?, GearSums::default()))
        };
        let parts = |motor: &sim_core::MotorInfo| -> Option<[usize; 4]> {
            let found: Vec<usize> = TORQUE_PARTS
                .iter()
                .filter_map(|part| own.iter().position(|s| s.id == format!("motor.{}.torque_{part}", motor.id)))
                .collect();
            found.try_into().ok()
        };
        // Without the views, only what `base_signals` gives is looked at.
        let own_named = |prefix: &str| {
            own.iter()
                .enumerate()
                .filter(|(_, s)| views && s.id.starts_with(prefix))
                .map(|(i, _)| i)
                .collect::<Vec<_>>()
        };
        let (losses, energies) = (own_named(LOSS_PREFIX), own_named("energy."));
        let mut machine_signals = Vec::new();
        if views {
            sim.machine.signals(&sim.state, &sim.machine_torque(), &mut machine_signals);
        } else {
            sim.machine.base_signals(&sim.state, &sim.machine_torque(), &mut machine_signals);
        }
        let (windings, capacitors) = stored_electrically(sim);
        let (tensions, radial, slack, jumps, detuning) = (
            named("belt.", ".tension"),
            named("pulley.", ".radial_load"),
            infos.iter().position(|s| s.id == "belt.slack_time"),
            named("pulley.", ".tooth_jumps"),
            infos.iter().position(|s| s.id == "belt.span_detuning"),
        );
        let mut base = Vec::new();
        sim.sample_base(&mut base);
        let condition = infos.iter().position(|s| s.id == "kinematics.condition");
        let place = |id: &str| infos.iter().position(|s| s.id == id);
        let checks: Vec<(RatingCheck, usize, Option<usize>, f64, [f64; 2])> = sim
            .machine
            .rating_checks()
            .into_iter()
            .filter_map(|c| {
                let (i, pair) = (
                    place(&c.signal)?,
                    match &c.pair {
                        Some(id) => Some(place(id)?),
                        None => None,
                    },
                );
                Some((c, i, pair, 0.0, [0.0; 2]))
            })
            .collect();
        let check_places: Vec<usize> = checks.iter().flat_map(|c| std::iter::once(c.1).chain(c.2)).collect();
        let plan_checks = sim
            .machine
            .rating_checks()
            .into_iter()
            .enumerate()
            .filter(|(_, c)| c.signal.starts_with("plan.") && !c.life)
            .map(|(i, c)| (c, i, 0.0))
            .collect();
        let strength = sim.strength.as_ref().map(|s| crate::strength::Watch::new(s, &infos));
        let strength_places: Vec<usize> = strength.iter().flat_map(|s| s.places()).collect();
        let base_only = tensions
            .iter()
            .chain(&radial)
            .chain(&guides)
            .chain(&jumps)
            .chain(&slack)
            .chain(&detuning)
            .chain(&condition)
            .chain(&check_places)
            .chain(&strength_places)
            .all(|&i| i < base.len());
        Self {
            gear: sim.machine.motors().iter().map(gear).collect(),
            parts: sim.machine.motors().iter().map(|m| if views { parts(m) } else { None }).collect(),
            part_sums: vec![[(0.0, 0.0); 4]; motors],
            sudden: losses.iter().map(|&i| TAKES_HOLD.contains(&&*own[i].id)).collect(),
            lost: vec![0.0; losses.len()],
            start: (energies.iter().map(|&i| machine_signals[i]).collect(), windings, capacitors, sim.payload_energy),
            end: (windings, capacitors, sim.payload_energy),
            crash: (sim.crash_energy, sim.crash_energy),
            pushed: (sim.obstacle_energy, sim.obstacle_energy),
            fault: (sim.fault_energy, sim.fault_energy),
            coupling: (sim.coupling.work(), sim.coupling.work()),
            worn: sim.coupling.worn(),
            losses,
            energies,
            supply: 0.0,
            copper: vec![0.0; motors],
            emf: vec![0.0; motors],
            resistor: 0.0,
            discharge: 0.0,
            drawn: 0.0,
            mains: 0.0,
            line_loss: 0.0,
            work: 0.0,
            budget_skip: 0,
            impulse: if views && sim.tally_stride == 1 {
                sim.machine.frame_momentum(&sim.state).map(Impulse::new)
            } else {
                None
            },
            heat: vec![0.0; if sim.part_heating { sim.heated.len() } else { 0 }],
            views,
            machine_signals,
            radial,
            slack,
            jumps,
            jumps_start: 0.0,
            detuning,
            lowest_detuning: 1.0,
            condition,
            condition_peak: 0.0,
            space_margin: f64::INFINITY,
            checks,
            strength,
            plan_checks,
            radial_peak: 0.0,
            guide_loads: vec![(0.0, 0.0); guides.len()],
            guide_law: sim.guide_law,
            guide_weights: vec![0.0; guides.len()],
            guide_axes: guides
                .iter()
                .map(|&i| sim.machine.axes().iter().position(|a| infos[i].id == format!("axis.{}.guide_load", a.id)))
                .collect(),
            guide_speeds: vec![0.0; guides.len()],
            pulley_radial: sim
                .machine
                .motors()
                .iter()
                .map(|m| infos.iter().position(|s| s.id == format!("pulley.{}.radial_load", m.id)))
                .collect(),
            radial_sums: vec![(0.0, 0.0); motors],
            radial_peaks: vec![0.0; motors],
            heat_sums: vec![0.0; motors],
            guides,
            slack_start: 0.0,
            cubic: vec![(0.0, 0.0); motors],
            loads: sim
                .machine
                .motors()
                .iter()
                .enumerate()
                .map(|(k, m)| MotorLoad {
                    id: m.id.to_string(),
                    dc_link_account: sim.control.dc_link_room(k).map(LinkAccount::new),
                    ..MotorLoad::default()
                })
                .collect(),
            pos: {
                let (mut pos, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
                sim.machine.motor_state(&sim.state, &mut pos, &mut speed);
                pos
            },
            speed: vec![0.0; motors],
            steps: 0,
            passed: 0,
            dt: sim.dt * sim.tally_stride as f64,
            every: (1e-3 / sim.dt).round().max(1.0) as u64,
            overload: sim.control.drives.iter().map(|d| (d.overload_nodes(), Vec::new())).collect(),
            tensions,
            sample: Vec::new(),
            base_only,
            belt_tension: None,
            braking: vec![0.0; motors],
            braking_peak: 0.0,
            path: std::collections::VecDeque::new(),
            path_error: [(0.0, 0.0, 0); 2],
            path_series: Vec::new(),
            tracking_error: [0.0; 2],
            dwell_error: [0.0; 2],
            dwelt: false,
            moved: false,
            groups: [false, true].map(|turn| {
                sim.machine
                    .axes()
                    .iter()
                    .enumerate()
                    .filter(|(_, a)| (a.unit == "rad") == turn)
                    .map(|(i, _)| i)
                    .collect()
            }),
            pick_tracking: 0.0,
            missed_before: sim.control.conveyor().map_or(0, |(c, _)| c.missed),
            held_motion: crate::gripper::HeldMotion::new(sim.machine.axes()),
            held: Vec::new(),
            grip: None,
            changer: crate::tool_changer::Watch::new(sim.machine.axes()),
            liquid: sim.control.liquid.map(|l| crate::liquid::Watch::new(l, sim.machine.axes())),
            worst_hold: None,
            plot_limit: usize::MAX,
            thinning: vec![Thinning { stride: 1, seen: 0 }; motors + 1],
        }
    }

    fn sample_now(&mut self, sim: &Sim) {
        if self.base_only { sim.sample_base(&mut self.sample) } else { sim.sample(&mut self.sample) }
    }

    /// Keeps at most `limit` operating points per motor and path-error rows (at least 2), thinned evenly over the run,
    /// first row kept: they are only plotted, so a run of any length stays in bounded memory. Of the gripper's held
    /// samples it keeps per check the one that asks most of the cup or the product in `cfg` (their verdicts judge no
    /// other), none where nothing judges them. Every verdict and total is the same as without the limit. Call before the first step.
    ///
    /// The drive's overload samples (effects.drive_overload) are all kept: `repeating_peak` weighs each by how far the
    /// pass's end lies from its start, which is known only at `finish`, so any of them can be the peak.
    pub fn limit_plots(&mut self, limit: usize, cfg: &Config) {
        self.plot_limit = limit.max(2);
        // Where the verdicts refuse the config as it is, every sample is kept as without the limit.
        self.worst_hold = crate::gripper::Handling::from_config(cfg).ok().map(|by| (by, [None; 3]));
    }

    /// Adds the step the simulation has just made.
    pub fn step(&mut self, sim: &Sim) {
        self.passed += 1;
        if self.passed % sim.tally_stride != 1 % sim.tally_stride {
            return;
        }
        sim.machine.motor_state(&sim.state, &mut self.pos, &mut self.speed);
        if let Some((conveyor, Some(pass))) = sim.control.conveyor()
            && let Some(part) = conveyor.gripping(pass, sim.time())
        {
            let n = part.len();
            let (mut tool, mut vel) = (vec![0.0; n], vec![0.0; n]);
            sim.machine.tool_state(&sim.state, &mut tool, &mut vel);
            let along: f64 = tool.iter().zip(&part).zip(&conveyor.direction).map(|((t, p), d)| (t - p) * d).sum();
            self.pick_tracking = self.pick_tracking.max(along.abs());
        }
        // The machine drawn for it: some hundred times a cycle, not every step.
        if let Some(room) = &sim.space
            && self.steps.is_multiple_of(10 * self.every)
            && let Some(of) = crate::space::extent(sim.machine.as_ref(), &sim.state)
        {
            self.space_margin = self.space_margin.min(crate::space::margin(room, &of));
        }
        let sampled = self.steps.is_multiple_of(self.every);
        if sampled {
            self.sample_now(sim);
            for &i in &self.tensions {
                let (low, high) = self.belt_tension.unwrap_or((self.sample[i], self.sample[i]));
                self.belt_tension = Some((low.min(self.sample[i]), high.max(self.sample[i])));
            }
            for &i in &self.radial {
                self.radial_peak = self.radial_peak.max(self.sample[i]);
            }
            for (peak, signal) in self.radial_peaks.iter_mut().zip(&self.pulley_radial) {
                if let Some(i) = *signal {
                    *peak = peak.max(self.sample[i]);
                }
            }
            if let Some(i) = self.condition {
                self.condition_peak = self.condition_peak.max(self.sample[i]);
            }
            let axes = sim.machine.axes().len();
            let (mut tool, mut rate) = (vec![0.0; axes], vec![0.0; axes]);
            sim.machine.tool_state(&sim.state, &mut tool, &mut rate);
            // A motor that drives no belt has no wrap (NaN).
            for (load, wrap) in self.loads.iter_mut().zip(sim.machine.belt_wraps(&tool)).filter(|(_, w)| w.is_finite())
            {
                load.belt_wrap = Some(load.belt_wrap.map_or(wrap, |least| least.min(wrap)));
            }
            for (_, i, pair, peak, sums) in &mut self.checks {
                (*peak, sums[0]) = (peak.max(self.sample[*i].abs()), sums[0] + self.sample[*i]);
                if let Some(j) = pair {
                    sums[1] += self.sample[*j];
                }
            }
            if let Some(strength) = &mut self.strength {
                strength.sample(&self.sample);
            }
            // A limit of the plan on the setpoint as the rigid model moves along it: the simulated machine's own
            // signal counts what the plan cannot hold (the gears' ringing, the servo's steps).
            if !self.plan_checks.is_empty() {
                let mut rigid = Vec::new();
                let c = &sim.control;
                sim.machine.rigid_checks(&c.set_pos, &c.set_vel, &c.set_acc, &mut rigid);
                for (_, i, peak) in &mut self.plan_checks {
                    if let Some(v) = rigid.get(*i).filter(|v| v.is_finite()) {
                        *peak = peak.max(v.abs());
                    }
                }
            }
            for (k, (&i, (peak, cubed))) in self.guides.iter().zip(&mut self.guide_loads).enumerate() {
                let weight = self.guide_axes[k].map_or(1.0, |a| rate[a].abs());
                // The load's size: a guide pressed from the other side wears it alike (ISO 14728-1 takes |F|).
                let load = self.sample[i].abs();
                (*peak, *cubed) = (peak.max(load), *cubed + load.powf(self.guide_law.0) * weight);
                self.guide_weights[k] += weight;
            }
            if let (0, Some(i)) = (self.steps, self.slack) {
                self.slack_start = self.sample[i];
            }
            if self.steps == 0 {
                self.jumps_start = self.jumps.iter().map(|&i| self.sample[i]).sum();
            }
            // Steady speed: no axis accelerates by its setpoint, and one moves. A sweep through a resonance while
            // speeding up is passed in moments; a cruise on it is not.
            let steady = sim.control.set_acc.iter().all(|a| a.abs() <= 1e-9)
                && sim.control.set_vel.iter().any(|v| v.abs() > 1e-9);
            if let (true, Some(i)) = (steady, self.detuning) {
                self.lowest_detuning = self.lowest_detuning.min(self.sample[i]);
            }
            // Path error: how far the tool is from the path the setpoint has drawn, wherever along it.
            // Tracking error: how far it is from where the setpoint is right now.
            for (axis, sum) in self.guide_axes.iter().zip(&mut self.guide_speeds) {
                *sum += axis.map_or(0.0, |a| rate[a].abs());
            }
            let held = sim.control.payload_attached && !sim.control.gripper_acting();
            if let Some(liquid) = &mut self.liquid {
                liquid.sample(&tool, &rate, held, self.every as f64 * self.dt);
            }
            if let Some((changer, load)) = sim.on_changer() {
                self.changer.sample(changer, load, &tool, &rate, self.every as f64 * self.dt);
            }
            if let Some(grasp) = sim.grasp.as_ref().filter(|_| held) {
                let [slip, placed] = self.grip.unwrap_or_default();
                self.grip = Some([slip.max(grasp.slipped()), placed.max(grasp.placed())]);
            }
            if let Some(sample) = self.held_motion.sample(&tool, &rate, held, self.every as f64 * self.dt) {
                match &mut self.worst_hold {
                    None => self.held.push(sample),
                    // As the verdicts ask it, so the samples kept are the ones whose demand they take.
                    Some((by, worst)) => {
                        for (worst, asked) in worst.iter_mut().zip(by.asks(&sample)) {
                            if let Some(asked) = asked.filter(|a| worst.is_none_or(|(most, _)| *a > most)) {
                                *worst = Some((asked, sample));
                            }
                        }
                    }
                }
            }
            for (k, (signal, (cubed, weight))) in self.pulley_radial.iter().zip(&mut self.radial_sums).enumerate() {
                if let Some(i) = *signal {
                    (*cubed, *weight) =
                        (*cubed + self.sample[i].powi(3) * self.speed[k].abs(), *weight + self.speed[k].abs());
                }
            }
            // The oldest setpoint's place is reused for the newest: the plan at this moment, not the setpoint held from
            // the last profile cycle, which would count a tool where the plan is now as off it by up to a cycle's way.
            let mut newest =
                if self.path.len() >= 500 { self.path.pop_front().unwrap_or_default() } else { Vec::new() };
            newest.resize(axes, 0.0);
            sim.control.plan_now(sim.time(), &mut newest);
            self.path.push_back(newest);
            let now = self.path.back().unwrap();
            // The nearest piece, newest first. A piece is at least as far as the tool is beyond its extent along any one
            // axis; one that is further than the nearest so far by more than a picometre (far above rounding) cannot be
            // the nearest, and is skipped. The smallest distance is the same as over all pieces. The place (axes in m)
            // and the turn (axes in rad) each by itself: each its own nearest piece.
            let dwelling = sim.control.dwell_progress().is_some_and(|done| done >= 0.5);
            self.dwelt |= dwelling;
            self.moved |= sim.control.set_vel.iter().any(|v| v.abs() > 1e-9);
            let mut series = [sim.time(), 0.0, 0.0];
            // While it presses or meets a stop the setpoint is not where the tool is to be.
            let gives_way = sim.control.gives_way();
            for (g, group) in self.groups.iter().enumerate().filter(|_| !gives_way) {
                let mut off_path = distance_to_piece(&tool, now, now, group);
                for (b, a) in self.path.iter().rev().zip(self.path.iter().rev().skip(1)) {
                    let beyond = group
                        .iter()
                        .map(|&i| (tool[i] - a[i]).abs() - (b[i] - a[i]).abs())
                        .fold(f64::NEG_INFINITY, f64::max);
                    if !(beyond > off_path + 1e-12) {
                        off_path = off_path.min(distance_to_piece(&tool, a, b, group));
                    }
                }
                let (peak, squares, count) = self.path_error[g];
                self.path_error[g] = (peak.max(off_path), squares + off_path * off_path, count + 1);
                series[g + 1] = off_path;
                self.tracking_error[g] = self.tracking_error[g].max(distance_to_piece(&tool, now, now, group));
                if dwelling {
                    let target = sim.control.planned_pos();
                    self.dwell_error[g] = self.dwell_error[g].max(distance_to_piece(&tool, target, target, group));
                }
            }
            let last = self.thinning.len() - 1;
            self.thinning[last].push(&mut self.path_series, self.plot_limit, series);
        }
        if self.views && (self.parts.iter().any(Option::is_some) || !self.losses.is_empty()) {
            self.machine_signals.clear();
            sim.machine.signals(&sim.state, &sim.machine_torque(), &mut self.machine_signals);
        } else if self.gear.iter().any(Option::is_some) {
            self.machine_signals.clear();
            sim.machine.gear_signals(&sim.state, &sim.machine_torque(), &mut self.machine_signals);
        }
        for (places, sums) in self.parts.iter().zip(&mut self.part_sums).filter_map(|(p, s)| Some((p.as_ref()?, s))) {
            for (&i, (peak, squares)) in places.iter().zip(sums) {
                let value = self.machine_signals[i];
                (*peak, *squares) = (peak.max(value.abs()), *squares + value * value);
            }
        }
        if self.steps >= self.budget_skip {
            if let Some(acc) = &mut self.impulse {
                if let Some(f) = sim.machine.frame_momentum(&sim.state) {
                    acc.advance(f, self.dt);
                } else {
                    self.impulse = None;
                }
            }
            for (k, (&i, lost)) in self.losses.iter().zip(&mut self.lost).enumerate() {
                let finer = sim.step_losses.get(k).filter(|_| self.sudden[k]);
                *lost += finer.unwrap_or(&self.machine_signals[i]) * self.dt;
            }
            // `Sim::step` has worked out the parts' losses of this step already.
            for (part, heat) in sim.heated.iter().zip(&mut self.heat) {
                *heat += part.loss_power * self.dt;
            }
            let drives = &sim.control.drives;
            self.supply += drives.iter().map(|d| d.power).sum::<f64>() * self.dt;
            self.work += drives.iter().map(|d| d.shaft_power).sum::<f64>() * self.dt;
            for ((copper, emf), d) in self.copper.iter_mut().zip(&mut self.emf).zip(drives) {
                *copper += d.copper_loss * self.dt;
                *emf += d.emf_loss * self.dt;
            }
            // A shared DC link has one resistor, rectifier and line module, which every drive reports as its own.
            let shared = sim.control.drive_params().shared_dc_link;
            let link = |power: fn(&crate::drive::Drive) -> f64| -> f64 {
                let total: f64 =
                    if shared { drives.first().map_or(0.0, power) } else { drives.iter().map(power).sum() };
                total * self.dt
            };
            self.resistor += link(|d| d.resistor_power);
            // Each drive discharges its own share of a shared link (`Drive::disabled_step`), so these add up.
            self.discharge += drives.iter().map(|d| d.discharge_power).sum::<f64>() * self.dt;
            self.drawn += link(|d| d.rectifier_power);
            self.mains += link(|d| d.mains_power);
            self.line_loss += link(|d| d.line_loss);
            if !self.losses.is_empty() {
                let (windings, capacitors) = stored_electrically(sim);
                self.end = (windings, capacitors, sim.payload_energy);
                (self.crash.1, self.pushed.1) = (sim.crash_energy, sim.obstacle_energy);
                self.fault.1 = sim.fault_energy;
                if !sim.coupling.empty() {
                    self.coupling.1 = sim.coupling.work();
                }
            }
        }
        for (k, (i, sums)) in self.gear.iter_mut().enumerate().filter_map(|(k, gear)| Some((k, gear.as_mut()?))) {
            sums.add(self.machine_signals[*i].abs(), self.speed[k].abs(), 1.0);
        }
        for (k, load) in self.loads.iter_mut().enumerate() {
            let torque = sim.control.drives[k].torque;
            load.peak_torque = load.peak_torque.max(torque.abs());
            // The RMS phase current: with field weakening the d current flows too.
            let (current, power) = (sim.control.drives[k].phase_current(), sim.control.drives[k].power);
            load.rms_current += current * current;
            let heating = sim.control.drives[k].thermal_current(sim.control.drive_params_of(k));
            load.thermal_current += heating * heating;
            if let crate::drive::Motor::Stepper(s) = &sim.control.drive_params_of(k).motor
                && !s.closed
            {
                let angle = sim.control.drives[k].phases.load_angle.abs();
                load.load_angle = Some(load.load_angle.unwrap_or(0.0).max(angle));
            }
            load.peak_current = load.peak_current.max(current.abs());
            // Each motor's own drive and motor (`[drive.<id>]`, `[motor.<id>]`, `[parts.<id>]`).
            let own = sim.control.drive_params_of(k);
            if own.drive_max_current.is_finite() {
                load.peak_current = load.peak_current.max(own.current_for(sim.control.drives[k].torque_demand).abs());
            }
            // The running stretch: energy fed back (positive) or drawn (negative), pushed as one event when the sign turns.
            let fed = -power * self.dt;
            if self.braking[k] * fed < 0.0 {
                if let Some(account) = &mut load.dc_link_account {
                    account.push(self.braking[k]);
                }
                self.braking[k] = 0.0;
            }
            self.braking[k] += fed;
            if power >= 0.0 {
                load.energy_in += power * self.dt;
            } else {
                load.energy_regenerated -= power * self.dt;
                load.peak_regenerated_power = load.peak_regenerated_power.max(-power);
                load.largest_regeneration = load.largest_regeneration.max(self.braking[k]);
            }
            load.rms_torque += torque * torque;
            load.iron_loss += sim.control.drives[k].housing_loss(sim.control.drive_params_of(k));
            self.cubic[k] =
                (self.cubic[k].0 + torque.abs().powi(3) * self.speed[k].abs(), self.cubic[k].1 + self.speed[k].abs());
            self.heat_sums[k] += self.speed[k].abs().powf(5.0 / 3.0);
            let drive = &sim.control.drives[k];
            load.resistor_energy += drive.resistor_power * self.dt;
            load.discharge_energy += drive.discharge_power * self.dt;
            load.peak_resistor_power = load.peak_resistor_power.max(drive.resistor_power);
            load.peak_dc_link_voltage = load.peak_dc_link_voltage.max(drive.dc_voltage);
            // The line module's load either way, on the DC link's side: drawn into it (the line gives 1 / efficiency of
            // that, `rectifier_power`), or fed back as the DC link gives it (before its losses).
            let efficiency = sim.control.drive_params_of(k).line_efficiency;
            let through = efficiency * drive.rectifier_power + drive.mains_power / efficiency;
            load.mains_energy += drive.mains_power * self.dt;
            load.line_module_energy += through * self.dt;
            load.peak_line_module_power = load.peak_line_module_power.max(through);
            load.peak_speed = load.peak_speed.max(self.speed[k].abs());
            // What the velocity loop asks for, not what the drive delivers: a drive on its torque limit
            // delivers the curve and no more, so the delivered torque would never show a cycle beyond it.
            let demand = drive.torque_demand;
            let available = |search: bool| {
                let (low, high) = sim.control.motor_torque_curve(k, self.speed[k], search);
                (drive.standstill_share(own) * if demand >= 0.0 { high } else { -low }).max(1e-9)
            };
            // The exact curve only where the demand may be the hardest yet: of less there would be used more.
            if demand.abs() / available(false) > load.utilisation {
                let available = available(true);
                let used = demand.abs() / available;
                if used > load.utilisation {
                    (load.utilisation, load.hardest) = (used, [demand.abs(), available]);
                }
            }
            if sampled {
                self.thinning[k].push(&mut load.points, self.plot_limit, (self.speed[k], torque));
                if sim.control.drive_params_of(k).overload.is_some() {
                    self.overload[k].1.push(((self.steps + 1) as f64 * self.dt, drive.overload_nodes()));
                }
            }
        }
        let (drives, p) = (&sim.control.drives, sim.control.drive_params());
        let braking: f64 = match (p.dc_link, p.shared_dc_link) {
            (true, true) => drives.first().map_or(0.0, |d| d.resistor_power),
            (true, false) => drives.iter().map(|d| d.resistor_power).sum(),
            (false, _) => drives.iter().map(|d| (-d.power).max(0.0)).sum(),
        };
        self.braking_peak = self.braking_peak.max(braking);
        self.steps += 1;
    }

    pub fn finish(mut self, sim: &Sim, duration: f64) -> CycleLoad {
        let steps = self.steps.max(1) as f64;
        for (k, load) in self.loads.iter_mut().enumerate() {
            load.rms_torque = (load.rms_torque / steps).sqrt();
            load.rms_current = (load.rms_current / steps).sqrt();
            if let (Some(account), true) = (&mut load.dc_link_account, self.braking[k] != 0.0) {
                account.push(self.braking[k]);
            }
            load.thermal_current = (load.thermal_current / steps).sqrt();
            load.iron_loss /= steps;
            load.cubic_mean_torque = equivalent_load(self.cubic[k].0, self.cubic[k].1);
            load.mean_speed = self.cubic[k].1 / steps;
            load.heat_speed = (self.heat_sums[k] / steps).powf(0.6);
            if let Some((_, sums)) = self.gear[k].take() {
                sums.into_load(steps, self.cubic[k].1, load);
            }
            let (cubed, weight) = self.radial_sums[k];
            let sideways = sim.injection.side_load_factor(k);
            load.radial_load_equivalent = self.pulley_radial[k].map(|_| sideways * equivalent_load(cubed, weight));
            load.radial_load_peak = self.pulley_radial[k].map(|_| self.radial_peaks[k]);
            let p = sim.control.drive_params_of(k);
            load.winding_rise = p.settled_rise(load.thermal_current, load.iron_loss);
            // The housing carries all of the loss through its share of the resistance: the winding's rise less what the
            // winding's own share adds to it of the copper loss, which is the winding's rise less the iron's part.
            if let (true, Some(n)) = (p.heating, &p.thermal_nodes) {
                let (s, iron) = (n.winding_share, p.iron_heating(load.iron_loss));
                load.housing_rise = load.winding_rise - s * (load.winding_rise - (1.0 - s) * iron);
            }
            if let Some(o) = &p.overload {
                let (start, samples) = &self.overload[k];
                let end = (self.steps as f64 * self.dt, sim.control.drives[k].overload_nodes());
                load.drive_overload = repeating_peak(o, *start, samples, end);
            }
            load.thermal_utilisation = load.rms_torque / sim.control.drive_params_of(k).rated_torque;
            load.torque_parts =
                self.parts[k].map(|_| self.part_sums[k].map(|(peak, squares)| (peak, (squares / steps).sqrt())));
            // A tripped drive's DC link stays where it tripped, also when that was before the measured pass.
            load.peak_dc_link_voltage = load.peak_dc_link_voltage.max(sim.control.drives[k].dc_voltage);
        }
        self.sample_now(sim);
        let budget = self.budget(sim);
        let part_rises = sim
            .heated
            .iter()
            .zip(&self.heat)
            .map(|(h, heat)| (h.part.clone(), h.resistance * heat / duration))
            .collect();
        let samples = self.path_error[0].2.max(1) as f64;
        // Per guide: its equivalent load (cubic mean over distance) and mean speed. The life estimate is about the guide
        // that wears out first: life in hours goes with 1/(P^3 v); the peak is the highest of all guides.
        let exponent = self.guide_law.0;
        let equivalent = |g: usize| mean_load(self.guide_loads[g].1, self.guide_weights[g], exponent);
        let speed = |g: usize| self.guide_axes[g].map(|_| self.guide_speeds[g] / samples);
        let wear = |g: usize| equivalent(g).powf(exponent) * speed(g).unwrap_or(1.0);
        // A guide the model puts no load across has no figures worked out (`CycleLoad::guides`).
        let loaded: Vec<usize> = (0..self.guide_loads.len()).filter(|&g| self.guide_loads[g].0 > 0.0).collect();
        let guide = loaded.iter().copied().max_by(|&a, &b| wear(a).total_cmp(&wear(b)));
        let peak = loaded.iter().map(|&g| self.guide_loads[g].0).reduce(f64::max);
        let guide_load = guide.zip(peak).map(|(g, peak)| (peak, equivalent(g)));
        let guide_speed = guide.and_then(speed);
        let guides = (0..self.guide_loads.len())
            .map(|g| GuideLoad { peak: self.guide_loads[g].0, equivalent: equivalent(g), speed: speed(g) })
            .collect();
        CycleLoad {
            duration,
            belt_tension: self.belt_tension,
            belt_slack_time: self.slack.map(|i| self.sample[i] - self.slack_start),
            belt_tooth_jumps: (!self.jumps.is_empty())
                .then(|| self.jumps.iter().map(|&i| self.sample[i]).sum::<f64>() - self.jumps_start),
            held_alone: Vec::new(),
            worn: (self.worn.iter().zip(sim.coupling.worn()))
                .map(|(&(motor, from, limits), (_, to, _))| {
                    (motor, [0, 1].map(|q| (to[q] - from[q]) / duration * 3600.0), limits)
                })
                .collect(),
            held: Vec::new(),
            impacts: Vec::new(),
            belt_span_detuning: self.detuning.map(|_| self.lowest_detuning),
            radial_load_peak: (!self.radial.is_empty()).then_some(self.radial_peak),
            condition_peak: self.condition.map(|_| self.condition_peak),
            guide_load,
            guide_speed,
            guides,
            path_error_peak: self.path_error[0].0,
            path_error_rms: (self.path_error[0].1 / self.path_error[0].2.max(1) as f64).sqrt(),
            tracking_error_peak: self.tracking_error[0],
            dwell_error_peak: self.dwell_error[0],
            unmeasured: self.groups.each_ref().map(Vec::is_empty),
            undwelt: !self.dwelt,
            unslowed: sim.control.unslowed().filter(|_| sim.path.is_none()),
            unmoved: !self.moved,
            // + 0.0: a machine without turning axes keeps the peaks' start of -0.0, which printed as "-0.000e0".
            path_angle_error_peak: self.path_error[1].0 + 0.0,
            path_angle_error_rms: (self.path_error[1].1 / self.path_error[1].2.max(1) as f64).sqrt(),
            tracking_angle_error_peak: self.tracking_error[1] + 0.0,
            dwell_angle_error_peak: self.dwell_error[1] + 0.0,
            path_error_series: {
                let start = self.path_series.first().map_or(0.0, |s| s[0]);
                self.path_series.iter().map(|&[t, place, turn]| [t - start, place, turn]).collect()
            },
            tripped: sim.control.drives.iter().any(|d| d.tripped) || sim.control.fault.is_some(),
            faults: sim.fault_report(),
            motors: self.loads,
            budget,
            part_rises,
            strength: self.strength.take().map(|s| s.finish(duration)).unwrap_or_default(),
            checks: std::mem::take(&mut self.checks)
                .into_iter()
                .map(|(c, _, _, peak, [sum, pair])| {
                    let value = match (c.life, &c.pair) {
                        (false, _) => peak,
                        (true, None) => samples / sum,
                        (true, Some(_)) => paired_life([sum / samples, pair / samples]),
                    };
                    (c, value)
                })
                .chain(std::mem::take(&mut self.plan_checks).into_iter().map(|(c, _, peak)| (c, peak)))
                .chain(cam_checks(sim.machine.as_ref()))
                .collect(),
            clearance: (!sim.obstacles.is_empty()).then_some(sim.least_clearance),
            contact: sim.contact.clone(),
            space_margin: sim.space.is_some().then_some(self.space_margin),
            pressed: sim.control.pressed().to_vec(),
            press_margin: sim.control.press_margin(sim.machine.as_ref()),
            own_clearance: sim.own_parts.own.as_ref().map(|own| own.clearance),
            braking_power_peak: self.braking_peak,
            warm_start: None,
            conveyor: sim.control.conveyor().map(|(c, _)| {
                let missed = c.missed - self.missed_before;
                ConveyorLoad {
                    picks_per_minute: 60.0 / duration,
                    tracking_peak: self.pick_tracking,
                    missed,
                    missed_per_minute: missed_per_minute(missed, c.offered_per_minute(), duration, self.dt),
                }
            }),
            liquid_wave: self.liquid.and_then(|l| l.highest(self.every as f64 * self.dt)),
            grip: self.grip,
            tool_coupling: self.changer.most,
            held_accelerations: match self.worst_hold {
                Some((_, worst)) => worst.into_iter().flatten().map(|(_, held)| held).collect(),
                None => self.held,
            },
        }
    }

    /// The energy budget of the steps counted, where the machine reports its losses.
    fn budget(&self, sim: &Sim) -> Option<EnergyBudget> {
        if self.losses.is_empty() {
            return None;
        }
        let own = sim.machine.signal_infos();
        // The stores where the flows stop, after the last step counted: a cycle's measured pass ends with the step in
        // which the next pass begins, which is not counted, as the step in which it began is not.
        let (now, (windings, capacitors, payload)) = (&self.machine_signals, self.end);
        let row = |id: &str, owner_key: &str, quantity_key: &str, energy: f64| BudgetRow {
            id: id.into(),
            owner_key: owner_key.into(),
            quantity_key: quantity_key.into(),
            energy,
        };
        let mut rows: Vec<BudgetRow> = sim
            .machine
            .motors()
            .iter()
            .zip(&self.copper)
            .map(|(m, copper)| row(&format!("copper.{}", m.id), m.key, "budget-copper", *copper))
            .collect();
        // The magnets' and iron's share of a back-EMF constant that is not the torque constant: only where there is one.
        rows.extend(
            sim.machine
                .motors()
                .iter()
                .zip(&self.emf)
                .filter(|(_, emf)| **emf != 0.0)
                .map(|(m, emf)| row(&format!("emf.{}", m.id), m.key, "budget-emf", *emf)),
        );
        let p = sim.control.drive_params();
        if p.dc_link {
            rows.push(row("resistor", "group-drive", "budget-resistor", self.resistor));
            rows.push(row("discharge", "group-drive", "budget-discharge", self.discharge));
        }
        if p.regenerative {
            rows.push(row("mains", "group-drive", "budget-mains", self.mains));
        }
        // The line module (or an S210's rectifier) loses its share of what it draws whether or not it feeds back.
        if p.dc_link {
            rows.push(row("line_module", "group-drive", "budget-line-module", self.line_loss));
        }
        rows.extend(
            self.losses
                .iter()
                .zip(&self.lost)
                .map(|(&i, lost)| row(&own[i].id, &own[i].owner_key, &own[i].quantity_key, *lost)),
        );
        rows.push(row("windings", "group-drive", "budget-windings", windings - self.start.1));
        if p.dc_link {
            rows.push(row("capacitors", "group-drive", "budget-capacitors", capacitors - self.start.2));
        }
        rows.extend(
            self.energies
                .iter()
                .zip(&self.start.0)
                .map(|(&i, start)| row(&own[i].id, &own[i].owner_key, &own[i].quantity_key, now[i] - start)),
        );
        // A payload picked up brings energy into the machine, one put down takes it away.
        rows.push(row("payload", "group-energy", "budget-payload", self.start.3 - payload));
        // What the stops at obstacles took out of the machine (effects.crash).
        if sim.crash || sim.workpiece.is_some() {
            rows.push(row("crash", "group-energy", "budget-crash", self.crash.1 - self.crash.0));
            if sim.obstacles.iter().any(|o| o.motion.is_some()) {
                rows.push(row("obstacles", "group-energy", "budget-obstacles", self.pushed.0 - self.pushed.1));
            }
        }
        if !sim.coupling.empty() {
            rows.push(row("coupling", "group-energy", "budget-coupling", self.coupling.1 - self.coupling.0));
        }
        // What setting a fault took out of the machine's stored energy (a belt torn with its elastic energy), or put in.
        if !sim.injection.is_empty() {
            rows.push(row("fault", "group-energy", "budget-fault", self.fault.0 - self.fault.1));
        }
        // With the DC link simulated the supply is what the rectifier drew, counted on its own: that the capacitors,
        // the resistor, the line module and the drives account for it is the check of `electrical_unaccounted`.
        let supply = if p.dc_link { self.drawn } else { self.supply };
        Some(EnergyBudget { supply, rows, shaft_work: self.work, impulse: self.impulse })
    }
}

/// Energy in the windings' inductance, and in the DC link capacitors where the DC link is simulated.
fn stored_electrically(sim: &Sim) -> (f64, f64) {
    let p = sim.control.drive_params();
    let drives = &sim.control.drives;
    let windings = drives.iter().enumerate().map(|(k, d)| d.magnetic_energy(sim.control.drive_params_of(k))).sum();
    // A link of its own has its drive's capacitance (a drive named per motor brings its own); a shared one each drive's
    // share of the shared `[drive]`'s, as `drive::shared_dc_link` steps it.
    let capacitance =
        |k: usize| if p.shared_dc_link { p.dc_capacitance } else { sim.control.drive_params_of(k).dc_capacitance };
    let capacitors = drives.iter().enumerate().map(|(k, d)| 0.5 * capacitance(k) * d.dc_voltage * d.dc_voltage).sum();
    (windings, if p.dc_link { capacitors } else { 0.0 })
}

/// A gearbox's output torque over a pass, summed up as its checks need it (`MotorLoad::gearbox_torque` and the three
/// after it), whether from a run (`Tally`) or from a plan's rigid model (`control::cycle`).
#[derive(Debug, Clone, Default)]
pub(crate) struct GearSums {
    peak: f64,
    /// Sums of |torque|^3 |speed| and of |torque|^(10/3) |speed|.
    cubed: f64,
    life: f64,
    /// Its peak per speed band, and the sum of |speed| per torque band.
    bands: Vec<f64>,
    spectrum: Vec<f64>,
}

impl GearSums {
    /// `count` steps at the output torque `torque` and the motor's speed `speed`, both as sizes.
    pub(crate) fn add(&mut self, torque: f64, speed: f64, count: f64) {
        (self.peak, self.cubed) = (self.peak.max(torque), self.cubed + torque.powi(3) * speed * count);
        self.life += torque.powf(10.0 / 3.0) * speed * count;
        // Capped, so that a run gone unstable cannot ask for a band per rad/s up to infinity.
        let band = ((speed / SPEED_BAND) as usize).min(4000);
        if self.bands.len() <= band {
            self.bands.resize(band + 1, 0.0);
        }
        self.bands[band] = self.bands[band].max(torque);
        if torque >= TORQUE_FLOOR && speed > 0.0 {
            let band = (((torque / TORQUE_FLOOR).ln() / TORQUE_BAND.ln()) as usize).min(4000);
            if self.spectrum.len() <= band {
                self.spectrum.resize(band + 1, 0.0);
            }
            self.spectrum[band] += speed * count;
        }
    }

    /// The figures over `steps` steps whose |speed| sums up to `speeds`.
    pub(crate) fn into_load(self, steps: f64, speeds: f64, load: &mut MotorLoad) {
        load.gearbox_torque = Some((self.peak, equivalent_load(self.cubed, speeds)));
        load.gearbox_life_torque = Some(if speeds > 0.0 { (self.life / speeds).powf(0.3) } else { 0.0 });
        load.gearbox_torque_by_speed = self.bands;
        load.gearbox_torque_spectrum = self.spectrum.iter().map(|speed| speed / steps).collect();
    }
}

/// The cubic mean cbrt(sum x^3 w / sum w) with the weight w: a guide's equivalent load (w the |speed|: over distance), a
/// torque's or a pulley's radial load's over the speed; 0 where nothing moved.
fn equivalent_load(cubed_sum: f64, weight_sum: f64) -> f64 {
    if weight_sum > 0.0 { (cubed_sum / weight_sum).cbrt() } else { 0.0 }
}

/// The same with the life's own exponent p: (sum x^p w / sum w)^(1/p).
pub(super) fn mean_load(sum: f64, weight_sum: f64, exponent: f64) -> f64 {
    if exponent == 3.0 {
        equivalent_load(sum, weight_sum)
    } else if weight_sum > 0.0 {
        (sum / weight_sum).powf(1.0 / exponent)
    } else {
        0.0
    }
}

/// The energy a braking resistor takes per cycle, J, and the most the DC link's capacitors would have to hold, J, from the
/// cycle's stretches `events` (`MotorLoad::regeneration_events`: fed back positive, drawn negative) when the capacitors
/// hold `room` J above the bus: the link fills with what is fed back, spills what is above its room into the resistor and
/// empties by what is drawn (to the bus, no lower; its own losses left out, so the estimate errs high). Braking events
/// with too little drawn between them add up. The cycle repeats: the link enters it as the cycle before left it, so the
/// figures are those of a second pass.
pub(super) fn resistor_excess(events: &[f64], room: f64) -> (f64, f64) {
    let mut account = LinkAccount::new(room);
    events.iter().for_each(|&e| account.push(e));
    account.finish()
}

/// The DC link's running account of `resistor_excess`, kept as the stretches come (`Tally`, where the motor's room is
/// known at the run: `Controller::dc_link_room`). Only the stretches until the link's fill no longer depends on how full
/// it entered the cycle are kept: until the pass entered empty and the one entered full meet, which they do the first
/// time the link empties or fills whatever it held (a hanging axis at rest draws, so empties it at once). After that one
/// fill stands for every entry, and what it spills and the most it holds are summed as they come. At most the stretches
/// up to that point, so on a run at rest with noisy power the list stays at the few stretches before the link first
/// emptied, where before it grew by one per sign change of the power (about 90 per cycle). Same figures as the two passes
/// over the whole list, to rounding (the spills are summed in another order).
///
/// A link that neither empties nor fills (what is fed back and drawn stays within less than its room for the whole run)
/// never lets the passes meet. Past `LINK_PREFIX_CAP` stretches the account keeps, instead of them, `LINK_GRID` passes
/// entered at fills spread evenly over the voltage window, 0 to the room, and reads the cycle's figures between the two
/// next to its entry: fill, spill and most are each at most 1:1 in the entry fill (what one enters with more is spilled,
/// drawn less or held), so the figures are off by at most half the grid's step, room / (2 (LINK_GRID − 1)).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LinkAccount {
    /// The room it was kept for, J.
    pub room: f64,
    /// The stretches before the passes entered empty and full met.
    prefix: Vec<f64>,
    /// Past `LINK_PREFIX_CAP` stretches in `prefix`: per entry fill j room / (LINK_GRID − 1) its fill, spill and most
    /// over the stretches until the passes met, in place of them.
    grid: Vec<[f64; 3]>,
    /// The fill of the pass entered empty, and of the one entered full, J; one fill once they have met.
    low: f64,
    high: f64,
    met: bool,
    /// After they met: what the link spilled into the resistor, J, and the most it would have held.
    spilled: f64,
    most: f64,
}

impl LinkAccount {
    pub fn new(room: f64) -> Self {
        Self { room, high: room, ..Default::default() }
    }

    /// One stretch: fed back positive, drawn negative, J.
    pub fn push(&mut self, e: f64) {
        let room = self.room;
        if self.met {
            let fill = (self.low + e).max(0.0);
            (self.spilled, self.most, self.low) =
                (self.spilled + (fill - room).max(0.0), self.most.max(fill), fill.min(room));
            return;
        }
        if self.grid.is_empty() {
            self.prefix.push(e);
            if self.prefix.len() > LINK_PREFIX_CAP {
                self.grid = (0..LINK_GRID)
                    .map(|j| {
                        let mut pass = [j as f64 * room / (LINK_GRID - 1) as f64, 0.0, 0.0];
                        self.prefix.iter().for_each(|&e| link_step(&mut pass, e, room));
                        pass
                    })
                    .collect();
                self.prefix = Vec::new();
            }
        } else {
            self.grid.iter_mut().for_each(|pass| link_step(pass, e, room));
        }
        let step = |fill: f64| (fill + e).max(0.0).min(room);
        (self.low, self.high) = (step(self.low), step(self.high));
        // Both at 0 or both at the room, exactly.
        self.met = self.low == self.high;
    }

    /// What the resistor takes per cycle, J, and the most the link would have to hold, J (`resistor_excess`): the cycle
    /// entered as it left, which is as the pass entered empty left it.
    pub fn finish(&self) -> (f64, f64) {
        let mut pass = [self.low, self.spilled, self.most];
        self.prefix.iter().for_each(|&e| link_step(&mut pass, e, self.room));
        if self.grid.len() >= 2 {
            // Between the two passes of the grid next to the entry fill.
            let at = self.low / self.room * (self.grid.len() - 1) as f64;
            let j = (at.floor() as usize).min(self.grid.len() - 2);
            let (u, [a, b]) = (at - j as f64, [self.grid[j], self.grid[j + 1]]);
            let between = |q: usize| a[q] + u * (b[q] - a[q]);
            (pass[1], pass[2]) = (pass[1] + between(1), pass[2].max(between(2)));
        }
        (pass[1], pass[2])
    }
}

/// Stretches a link account keeps before it keeps passes over the voltage window in their place (`LinkAccount`): some
/// 1500 cycles of a machine at rest whose power changes sign about 90 times per cycle.
pub const LINK_PREFIX_CAP: usize = 1 << 17;

/// Entry fills over the voltage window a link account keeps passes for past `LINK_PREFIX_CAP` (`LinkAccount`).
pub const LINK_GRID: usize = 257;

/// One stretch `e` on a pass of a link of `room` J: its fill, what it spilled and the most it held, J.
fn link_step(pass: &mut [f64; 3], e: f64, room: f64) {
    let fill = (pass[0] + e).max(0.0);
    pass[2] = pass[2].max(fill);
    pass[1] += (fill - room).max(0.0);
    pass[0] = fill.min(room);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A guide at 100 N for 1 s at 1 m/s and at 200 N for 1 s at 3 m/s: the speed-weighted cubic mean is
    /// cbrt((100^3 * 1 + 200^3 * 3) / (1 + 3)) = cbrt(6.25e6) = 184.20 N (time-weighted: 165.1 N). A braking resistor, with the
    /// capacitors holding 2 J: of 5, 1.5 and 3 J fed back with 10 J drawn between each it takes (5 - 2) + 0 + (3 - 2) = 4 J.
    /// With 1 J drawn between, the link enters the 1.5 J and the 3 J 1 J full: the resistor takes 3 + 0.5 + 2 = 5.5 J and
    /// the link would have to hold 5 J. A cycle that ends on 1 J fed back and begins on 1.5 J
    /// enters its first braking 1 J full: 0.5 J spills (the link would hold 2.5 J).
    #[test]
    fn a_guide_load_is_weighted_with_distance_and_the_resistor_takes_what_the_link_cannot() {
        assert!((equivalent_load(100f64.powi(3) + 200f64.powi(3) * 3.0, 4.0) - 184.2).abs() < 0.01);
        assert_eq!(equivalent_load(0.0, 0.0), 0.0);
        let close = |(a, b): (f64, f64), (c, d): (f64, f64)| assert!((a - c).abs() < 1e-12 && (b - d).abs() < 1e-12);
        close(resistor_excess(&[5.0, -10.0, 1.5, -10.0, 3.0, -10.0], 2.0), (4.0, 5.0));
        close(resistor_excess(&[5.0, -1.0, 1.5, -1.0, 3.0, -10.0], 2.0), (5.5, 5.0));
        close(resistor_excess(&[1.5, -3.0, 1.0], 2.0), (0.5, 2.5));
        assert_eq!(resistor_excess(&[], 2.0), (0.0, 0.0));
    }

    /// The running account (`LinkAccount`) gives the two passes over the whole list, and keeps only the stretches until
    /// the link first emptied or filled: here a braking, then 100000 sign changes of noise at rest that draw a little more
    /// than they feed back (as a held axis does), then two more brakings. A 0.5 J and a 2 J link fill on the 2.5 J braking
    /// (the third stretch), and keep those three.
    #[test]
    fn the_dc_link_account_matches_two_passes_over_the_list_and_stays_bounded() {
        let two_passes = |events: &[f64], room: f64| {
            let (mut fill, mut excess, mut most) = (0.0f64, 0.0, 0.0f64);
            for (i, &e) in events.iter().chain(events).enumerate() {
                fill = (fill + e).max(0.0);
                if i >= events.len() {
                    most = most.max(fill);
                    excess += (fill - room).max(0.0);
                }
                fill = fill.min(room);
            }
            (excess, most)
        };
        let mut events = vec![0.3, -0.05, 2.5, -0.2];
        events.extend((0..100_000).map(|i| if i % 2 == 0 { 1e-4 } else { -1.2e-4 }));
        events.extend([1.7, -0.4, 3.1, -5.0]);
        for room in [0.5, 2.0, 10.0] {
            let mut account = LinkAccount::new(room);
            events.iter().for_each(|&e| account.push(e));
            let ((a, b), (c, d)) = (account.finish(), two_passes(&events, room));
            assert!((a - c).abs() < 1e-9 && (b - d).abs() < 1e-12, "room {room}: {a} {b} against {c} {d}");
            // A link of 10 J never fills nor empties here: it keeps them all, as the two passes did.
            assert!(room > 2.0 || account.prefix.len() == 3, "room {room}: {} stretches kept", account.prefix.len());
        }
    }

    /// A link of 10 J that neither empties nor fills over 400 000 stretches of noise (±1e-4 J, no net) keeps the passes
    /// over its voltage window, not the stretches, and gives the two passes' figures within half the grid's step
    /// (10 / 512 J). At both ends of the window: after a 0.3 J braking it sits near empty (by hand: nothing spilled, at
    /// most 0.6001 J held, the cycle entered 0.3 J full), after a 9.99 J one near full (entered 9.99 J full, the braking
    /// spills 9.98 J and the noise's first 1e-4 J: 9.9801 J, at most 19.98 J held). And once the passes meet after the grid
    /// was taken (a 12 J braking and 20 J drawn), the figures are the two passes' to rounding again (2.3 J, 12.3 J).
    #[test]
    fn a_dc_link_that_never_empties_nor_fills_keeps_a_bounded_account_at_both_ends() {
        let two_passes = |events: &[f64], room: f64| {
            let mut pass = [0.0, 0.0, 0.0];
            events.iter().for_each(|&e| link_step(&mut pass, e, room));
            pass[1..].fill(0.0);
            events.iter().for_each(|&e| link_step(&mut pass, e, room));
            (pass[1], pass[2])
        };
        let room = 10.0;
        let noise = (0..400_000).map(|i| if i % 2 == 0 { 1e-4 } else { -1e-4 });
        let cases = [
            (0.3, vec![], false, (0.0, 0.6001)),
            (9.99, vec![], false, (9.9801, 19.98)),
            (0.3, vec![12.0, -20.0], true, (2.3, 12.3)),
        ];
        for (start, end, meets, by_hand) in cases {
            let events: Vec<f64> = std::iter::once(start).chain(noise.clone()).chain(end).collect();
            let mut account = LinkAccount::new(room);
            events.iter().for_each(|&e| account.push(e));
            assert!(account.prefix.is_empty() && account.grid.len() == LINK_GRID && account.met == meets);
            let ((a, b), (c, d)) = (account.finish(), two_passes(&events, room));
            assert!((c - by_hand.0).abs() < 1e-9 && (d - by_hand.1).abs() < 1e-9, "{start}: {c} {d}");
            let tolerance = if meets { 1e-9 } else { room / (2.0 * (LINK_GRID - 1) as f64) };
            assert!((a - c).abs() <= tolerance && (b - d).abs() <= tolerance, "{start}: {a} {b} against {c} {d}");
        }
    }
}
