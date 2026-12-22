//! The limits judged over a whole cycle, kept by the time-optimal plan (`profile.time_optimal_cycle_limits`): the
//! winding's settled temperature, S1, the drive's RMS current, the gearbox's mean torque and lives and the braking
//! resistor's mean power. `path::plan_time_optimal` holds what binds at a point of the path; here the cycle it times is
//! judged as a whole and what each motor may give (`path::PlanLimits::cycle`) is lowered until it passes.
//!
//! The judgement is the verdicts' own (`analysis::verdicts`, with its loss and thermal models), on the load the rigid
//! model puts on the motors along the plan (`Tally`) in place of a simulated one: a simulation of the cycle per step of
//! the search would take seconds each.

use super::{Controller, at_target, near_start};
use crate::analysis::{self, CycleLoad, LinkAccount, MotorLoad, Verdict};
use crate::control::CommandError;
use crate::drive::DriveParams;
use crate::path::PlanLimits;
use sim_core::{Config, ConfigError, Machine, RatingCheck};

/// Poses at times, as `Command::Trajectory` runs them.
type Points = Vec<(f64, Vec<f64>)>;

/// What the limits over the cycle leave each motor (`PlanLimits::cycle`).
pub(crate) type Budgets = Vec<[f64; 2]>;

/// What the torque of the rigid model is raised by for the judgement (`Kept`), for what it leaves out of the simulated
/// cycle (the drive train's swing, the loops' settling, a winding cooler or warmer than its rating): the shipped cycles
/// ran at up to 4 % more RMS torque than it gives where a limit is near (docs/model-reference.md). The energy braked, as
/// a torque squared, by its square.
const TORQUE_KEPT: f64 = 1.05;

/// The same for the gearboxes' output, whose tooth fatigue goes with a high power of the torque's peaks: those swing by
/// some 10 % about the rigid model's (the four-arm delta's first arm, whose gearing's life this decides).
const GEAR_KEPT: f64 = 1.1;

/// The factors on the torque and on the gearboxes' output torque. A cycle that no budget brings within the limits with
/// them (a load whose holding alone takes a motor close to its rating) is judged by the bare rigid model before it is
/// refused.
type Kept = [f64; 2];
const KEPT: [Kept; 2] = [[TORQUE_KEPT, GEAR_KEPT], [1.0, 1.0]];

/// The checks over the whole cycle that a motor's torque budget lowers (0) or its speed (1): heat and wear go with the
/// torque, what is braked per move with the speed squared.
const JUDGED: [(&str, usize); 9] = [
    ("motor-thermal", 0),
    ("motor-s1", 0),
    ("drive-current", 0),
    ("gearbox-continuous", 0),
    ("gearbox-life", 0),
    ("gearbox-gearing-life", 0),
    ("strain-wave-life", 0),
    ("gearbox-thermal-speed", 1),
    ("braking-resistor-continuous", 1),
];

/// The exponent of a strain wave gear's life in the torque (`transmission::StrainWave::damage_rate`).
const LIFE_EXPONENT: i32 = 3;

/// The torque budget from which the search goes down, in peak torques: the parabola's top speed (`path::Place::budget`)
/// is there above the sqrt(a L) that full torque reaches on the way, from 1 / 0.375 of it on.
const TORQUE_TOP: f64 = 3.0;

/// Halvings of a budget before a cycle counts as one that no budget lets pass: a thousandth of the torque makes a move
/// some 30 times as long.
const HALVINGS: i32 = 10;

/// Bisections between budgets that pass and ones up to twice as high that do not: within 2 % of the budget, and so
/// within half that of the time of a move.
const BISECTIONS: usize = 5;

/// A knob whose check uses less than this of its limit is raised on its own once the cycle passes.
const FILLED: f64 = 0.97;

/// One thing the search lowers: the torque (0) or the speed (1) of a motor, or of all of them (`None`: they brake through
/// one resistor).
type Knob = (usize, Option<usize>);

/// The load on the motors along planned poses, by the rigid model (`Machine::rigid_motor_torque`) with the machine's own
/// friction (`Machine::steady_friction`) and the gearbox losses the plan itself counts with (`PlanLimits::gearbox`).
struct Tally<'a> {
    drives: Vec<&'a DriveParams>,
    limits: &'a PlanLimits,
    kept: Kept,
    dt: f64,
    steps: f64,
    motors: Vec<MotorSums>,
    /// Per check of the machine's own (`Machine::rating_checks`) the sum of its value: a life's is its damage rate.
    wear: Vec<(RatingCheck, f64)>,
    /// The DC link's account of the braking per motor, or the one of a shared link, with the stretch under way.
    links: Vec<Option<(LinkAccount, f64)>>,
}

/// A motor's sums over the poses.
#[derive(Default, Clone)]
struct MotorSums {
    torque2: f64,
    current2: f64,
    heating2: f64,
    iron: f64,
    speed: f64,
    speed53: f64,
    gear: analysis::GearSums,
}

impl<'a> Tally<'a> {
    fn new(control: &'a Controller, machine: &dyn Machine, kept: Kept) -> Self {
        let motors = machine.motors().len();
        let room = |k| control.dc_link_room(k);
        let links: Vec<Option<f64>> = if control.drive_params().shared_dc_link {
            vec![(0..motors).map(room).sum()]
        } else {
            (0..motors).map(room).collect()
        };
        Self {
            drives: control.motor_drives(machine),
            limits: &control.plan_limits,
            kept,
            dt: control.profile_cycle,
            steps: 0.0,
            motors: vec![MotorSums::default(); motors],
            wear: Vec::new(),
            links: links.into_iter().map(|room| room.map(|r| (LinkAccount::new(r), 0.0))).collect(),
        }
    }

    /// Along the plan `points`, at rest at both ends.
    fn run(&mut self, machine: &dyn Machine, points: &[(f64, Vec<f64>)]) {
        let last = points.len() - 1;
        let pose = |k: usize| &points[k.min(last)].1;
        // A step of the plan has the speed and the acceleration by differences about its middle pose.
        for k in 0..last {
            self.step(machine, [pose(k.saturating_sub(1)), pose(k), pose(k + 1)], 1.0);
        }
    }

    /// At rest at `pose` for `ticks` profile cycles.
    fn rest(&mut self, machine: &dyn Machine, pose: &[f64], ticks: f64) {
        self.step(machine, [pose; 3], ticks);
    }

    /// `count` profile cycles at the middle one of three poses a cycle apart.
    fn step(&mut self, machine: &dyn Machine, poses: [&[f64]; 3], count: f64) {
        let (n, dt, [kept, gear_kept]) = (self.motors.len(), self.dt, self.kept);
        let rates = |[a, b, c]: [&[f64]; 3]| -> [Vec<f64>; 2] {
            let each = |f: &dyn Fn(usize) -> f64| (0..b.len()).map(f).collect();
            [each(&|i| (c[i] - a[i]) / (2.0 * dt)), each(&|i| (c[i] - 2.0 * b[i] + a[i]) / (dt * dt))]
        };
        let angles = poses.map(|p| {
            let mut out = vec![0.0; n];
            machine.inverse(p, &mut out);
            out
        });
        let [w, alpha] = rates([&angles[0], &angles[1], &angles[2]]);
        let [vel, acc] = rates(poses);
        let mut torque = vec![0.0; n];
        machine.rigid_motor_torque(&angles[1], &w, &alpha, &mut torque);
        let mut steady = vec![0.0; n];
        if w.iter().any(|w| *w != 0.0) {
            machine.steady_friction(poses[1], &vel, &mut steady);
        }
        let mut power = vec![0.0; n];
        for m in 0..n {
            let (p, speed) = (self.drives[m], w[m].abs());
            let gear = self.limits.gearbox.get(m).copied().flatten();
            let [ratio, inertia, _, efficiency] = gear.unwrap_or([1.0, 0.0, 0.0, 1.0]);
            // What the gearbox passes on, and what the motor gives for it: over the efficiency as it drives.
            let load = torque[m] - inertia * alpha[m];
            let through = match load * w[m] {
                x if x > 0.0 => load / efficiency,
                x if x < 0.0 => load * efficiency,
                _ => load,
            };
            let shaft = inertia * alpha[m] + through + steady[m];
            let (current, heating) = p.steady_currents(kept * (shaft + p.iron_drag(w[m])), w[m]);
            let loss = p.resistance_at(p.rated_rise) * (heating / kept).powi(2);
            power[m] = (shaft + p.iron_drag(w[m])) * w[m] + loss;
            let sums = &mut self.motors[m];
            sums.torque2 += count * (kept * shaft).powi(2);
            sums.current2 += count * current * current;
            sums.heating2 += count * heating * heating;
            sums.iron += count * p.iron_loss_at(speed);
            sums.speed += count * speed;
            sums.speed53 += count * speed.powf(5.0 / 3.0);
            if gear.is_some() {
                // The friction behind the gearbox is what the shaft's own does not account for.
                let behind = steady[m] - self.limits.shaft_friction(m, speed) * w[m].signum();
                sums.gear.add((gear_kept * ratio * (load + behind)).abs(), speed, count);
            }
        }
        self.steps += count;
        // The stretches of braking and driving, as the run's tally has them.
        let fed = |power: f64| -power * dt * count * if power < 0.0 { kept.powi(2) } else { 1.0 };
        let fed: Vec<f64> =
            if self.links.len() == n { power.into_iter().map(fed).collect() } else { vec![fed(power.iter().sum())] };
        for ((account, stretch), e) in self.links.iter_mut().zip(fed).filter_map(|(l, e)| Some((l.as_mut()?, e))) {
            if *stretch * e < 0.0 {
                account.push(std::mem::take(stretch));
            }
            *stretch += e;
        }
        let mut values = Vec::new();
        machine.rigid_checks(poses[1], &vel, &acc, &mut values);
        if !values.is_empty() {
            if self.wear.is_empty() {
                self.wear = machine.rating_checks().into_iter().map(|check| (check, 0.0)).collect();
            }
            self.wear.iter_mut().zip(values).for_each(|((_, sum), rate)| *sum += count * rate);
        }
    }

    /// The load as `analysis::verdicts` judges a run's: the figures the checks of `JUDGED` read.
    fn finish(self, machine: &dyn Machine) -> CycleLoad {
        let (steps, duration) = (self.steps, self.steps * self.dt);
        let shared = self.links.len() != self.motors.len();
        let braked: Vec<Option<(LinkAccount, f64)>> = self
            .links
            .into_iter()
            .map(|link| {
                link.map(|(mut account, stretch)| {
                    account.push(stretch);
                    let energy = account.finish().0;
                    (account, energy)
                })
            })
            .collect();
        let motors = self
            .motors
            .iter()
            .enumerate()
            .map(|(m, sums)| {
                let (p, link) = (self.drives[m], braked[if shared { 0 } else { m }].clone());
                let rms = |squares: f64| (squares / steps).sqrt();
                let mut load = MotorLoad {
                    id: machine.motors()[m].id.to_string(),
                    rms_torque: rms(sums.torque2),
                    rms_current: rms(sums.current2),
                    thermal_current: rms(sums.heating2),
                    iron_loss: sums.iron / steps,
                    winding_rise: p.settled_rise(rms(sums.heating2), sums.iron / steps),
                    mean_speed: sums.speed / steps,
                    heat_speed: (sums.speed53 / steps).powf(0.6),
                    peak_dc_link_voltage: p.bus_voltage,
                    resistor_energy: link.as_ref().map_or(0.0, |(_, energy)| *energy),
                    dc_link_account: link.map(|(account, _)| account),
                    ..MotorLoad::default()
                };
                if self.limits.gearbox.get(m).copied().flatten().is_some() {
                    sums.gear.clone().into_load(steps, sums.speed, &mut load);
                }
                load
            })
            .collect();
        // A life whose rate the rigid model leaves out (not a number), or that takes two of them, is not judged here.
        let lives = self.wear.into_iter().filter(|(c, sum)| c.life && c.pair.is_none() && sum.is_finite());
        let checks = lives.map(|(check, sum)| (check, steps / sum / self.kept[0].powi(LIFE_EXPONENT))).collect();
        CycleLoad { duration, motors, checks, undwelt: true, unmoved: true, ..CycleLoad::default() }
    }
}

/// How far the worst check of each knob is over its limit (above 1: over); a knob without a check is left out.
fn over(cfg: &Config, load: &CycleLoad, shared: bool) -> Result<Knobs, ConfigError> {
    let mut out = Knobs::new();
    for v in analysis::verdicts(cfg, load)? {
        let Some(&(_, kind)) = JUDGED.iter().find(|(check, _)| *check == v.check) else { continue };
        let knob = (kind, v.motor.filter(|_| !(shared && kind == 1)));
        let used = used(&v);
        match out.iter_mut().find(|(k, _)| *k == knob) {
            Some((_, most)) => *most = most.max(used),
            None => out.push((knob, used)),
        }
    }
    Ok(out)
}

/// The share of its limit a check uses; infinite where it is not a number (a winding that never settles).
fn used(v: &Verdict) -> f64 {
    let share = analysis::utilisation(v);
    if share.is_nan() { f64::INFINITY } else { share }
}

/// A cycle that no budget lets pass: what holds the load alone is over the limit.
const NO_CYCLE: CommandError = CommandError { key: "error-cycle-limits" };

/// The knobs the search has turned and how far, as shares of where it starts.
type Knobs = Vec<(Knob, f64)>;

/// The budgets of the fastest cycle that keeps the limits over it, and its plan. `plan` times the cycle under budgets
/// and gives its load. Where the cycle passes without any, that is it. Else the budget of each knob whose check fails is
/// halved until all pass: a lower budget makes the cycle slower, which takes load off every motor, so this ends, by
/// `HALVINGS` at the latest. Then all are bisected together back towards the last ones that failed, and each that does
/// not fill its own limit is raised alone. What is returned has passed as a whole.
fn search<T>(
    cfg: &Config,
    control: &Controller,
    mut plan: impl FnMut(&Budgets, Kept) -> Result<(T, CycleLoad), CommandError>,
) -> Result<(Budgets, T), CommandError> {
    let [first, bare] = KEPT;
    match search_keeping(cfg, control, |budgets| plan(budgets, first)) {
        Err(NO_CYCLE) => search_keeping(cfg, control, |budgets| plan(budgets, bare)),
        found => found,
    }
}

/// `search` with the load as `plan` gives it.
fn search_keeping<T>(
    cfg: &Config,
    control: &Controller,
    mut plan: impl FnMut(&Budgets) -> Result<(T, CycleLoad), CommandError>,
) -> Result<(Budgets, T), CommandError> {
    let (motors, shared) = (control.plan_limits.ratings.len(), control.drive_params().shared_dc_link);
    let budgets = |knobs: &Knobs| -> Budgets {
        let share = |kind: usize, m: usize| {
            knobs.iter().find(|((k, motor), _)| *k == kind && motor.is_none_or(|j| j == m)).map(|(_, x)| *x)
        };
        let budget = |m: usize| {
            let p = control.drive_params_of(m);
            let tops = [TORQUE_TOP * p.peak_torque, p.max_speed];
            std::array::from_fn(|kind| share(kind, m).map_or(f64::INFINITY, |x| x * tops[kind]))
        };
        if knobs.is_empty() { Vec::new() } else { (0..motors).map(budget).collect() }
    };
    let mut judge = |knobs: &Knobs| {
        let (planned, load) = plan(&budgets(knobs))?;
        // The config is the one the controller runs with: read before, so no key of it can fail here.
        let over = over(cfg, &load, shared).map_err(|_| CommandError { key: "error-config-invalid" })?;
        Ok::<_, CommandError>((planned, over))
    };
    let passes = |over: &Knobs| over.iter().all(|(_, used)| *used <= 1.0);
    let mut knobs = Knobs::new();
    let (mut planned, mut state) = judge(&knobs)?;
    let mut failed = knobs.clone();
    while !passes(&state) {
        for (knob, _) in state.iter().filter(|(_, used)| *used > 1.0) {
            if !knobs.iter().any(|(k, _)| k == knob) {
                knobs.push((*knob, 1.0));
            }
        }
        failed.clone_from(&knobs);
        for (knob, share) in &mut knobs {
            if state.iter().any(|(k, used)| k == knob && *used > 1.0) {
                *share *= 0.5;
            }
        }
        if knobs.iter().any(|(_, share)| *share < 0.5_f64.powi(HALVINGS)) {
            return Err(NO_CYCLE);
        }
        // A crawl that is refused is slower than any cycle worth planning.
        (planned, state) = judge(&knobs).map_err(|_| NO_CYCLE)?;
    }
    // Between `knobs`, which pass, and `high`, which do not or are not worth trying.
    let mut raise = |knobs: &mut Knobs, mut high: Knobs| {
        for _ in 0..BISECTIONS {
            let middle: Knobs = knobs.iter().zip(&high).map(|((k, a), (_, b))| (*k, (a * b).sqrt())).collect();
            let (plan, over) = judge(&middle)?;
            if passes(&over) {
                (*knobs, planned, state) = (middle, plan, over);
            } else {
                high = middle;
            }
        }
        Ok::<_, CommandError>(state.clone())
    };
    if !knobs.is_empty() {
        let mut state = raise(&mut knobs, failed)?;
        for at in 0..if knobs.len() > 1 { knobs.len() } else { 0 } {
            if state.iter().any(|(k, used)| *k == knobs[at].0 && *used < FILLED) {
                let mut high = knobs.clone();
                high[at].1 = (2.0 * high[at].1).min(1.0);
                state = raise(&mut knobs, high)?;
            }
        }
    }
    Ok((budgets(&knobs), planned))
}

impl Controller {
    /// Plans every segment of the cycle as fast as the motors allow (`profile.cycle_timing = "time_optimal"`), from where
    /// the one before ends and with the payload it carries there, and keeps the limits over the cycle where `cfg`'s
    /// `profile.time_optimal_cycle_limits` asks for it: the budgets that do (`set_cycle_budgets`), empty where nothing
    /// binds. Refused where a segment cannot be planned, or no budget lets the cycle pass (`error-cycle-limits`).
    pub(crate) fn cycle_budgets(
        &self,
        cfg: &Config,
        machine: &mut dyn Machine,
        carry: impl Fn(&mut dyn Machine, bool),
    ) -> Result<Budgets, ConfigError> {
        let n = self.segments.len();
        if !self.cycle_time_optimal || n == 0 {
            return Ok(Vec::new());
        }
        // A cam or a conveyor runs a motion of its own: the segments only have to be ones the planner times.
        let judged = keeps(cfg)? && self.cam.is_none() && self.conveyor.is_none();
        let mut refused = None;
        let mut plan = |budgets: &Budgets, kept: Kept| {
            let mut tally = Tally::new(self, machine, kept);
            for (i, segment) in self.segments.iter().enumerate() {
                let before = &self.segments[(i + n - 1) % n];
                carry(machine, before.payload);
                if !at_target(&before.target, &segment.target) {
                    let planned = self
                        .plan_segment(machine, &before.target, segment, budgets)
                        .ok()
                        .filter(|points| points.iter().all(|(_, pose)| near_start(machine, &before.target, pose)));
                    let Some(points) = planned else {
                        refused = Some(match segment.path {
                            Some(_) => format!("cycle.segment[{i}].via"),
                            None => "profile.cycle_timing".to_string(),
                        });
                        return Err(CommandError { key: "error-path" });
                    };
                    tally.run(machine, &points);
                }
                carry(machine, segment.payload);
                let grips = segment.payload != before.payload;
                let dwell = segment.dwell_ticks.max(if grips { segment.grip_ticks } else { 0 });
                let lag = if dwell > 0 || grips { self.shaper_span(machine, &segment.target).ceil() } else { 0.0 };
                tally.rest(machine, &segment.target, dwell as f64 + lag);
            }
            Ok(((), tally.finish(machine)))
        };
        let found = if judged {
            search(cfg, self, &mut plan)
        } else {
            plan(&Vec::new(), KEPT[0]).map(|(planned, _)| (Vec::new(), planned))
        };
        carry(machine, true);
        match found {
            Ok((budgets, ())) => Ok(budgets),
            Err(NO_CYCLE) => Err(ConfigError::Part(NO_CYCLE.key, "profile.cycle_timing".into())),
            Err(_) => Err(ConfigError::Invalid(refused.unwrap_or_else(|| "profile.cycle_timing".into()))),
        }
    }

    /// Takes what `cycle_budgets` found for the cycle this controller runs.
    pub(crate) fn set_cycle_budgets(&mut self, budgets: Budgets) {
        self.plan_limits.cycle = budgets;
    }

    /// The path or program `plan` times, as fast as the motors allow within the limits over the cycle: judged as
    /// `analysis::analyse_trajectory` judges it, run again and again with its rest after it.
    pub(crate) fn within_cycle_limits(
        &self,
        cfg: &Config,
        machine: &dyn Machine,
        mut plan: impl FnMut(&Budgets) -> Result<Points, CommandError>,
    ) -> Result<Points, CommandError> {
        search(cfg, self, |budgets, kept| {
            let points = plan(budgets)?;
            let mut tally = Tally::new(self, machine, kept);
            tally.run(machine, &points);
            tally.rest(machine, &points[points.len() - 1].1, analysis::TRAJECTORY_REST_S / self.profile_cycle);
            Ok((points, tally.finish(machine)))
        })
        .map(|(_, points)| points)
    }
}

/// `profile.time_optimal_cycle_limits`; on where a config (an older machine file) leaves it out.
pub(crate) fn keeps(cfg: &Config) -> Result<bool, ConfigError> {
    let key = "profile.time_optimal_cycle_limits";
    if cfg.get(key).is_ok() { cfg.bool(key) } else { Ok(true) }
}
