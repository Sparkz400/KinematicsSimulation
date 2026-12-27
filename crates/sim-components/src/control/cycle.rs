//! The limits judged over a whole cycle, kept by the time-optimal plan (`profile.time_optimal_cycle_limits`): the
//! winding's settled temperature, S1, the drive's RMS current, the gearbox's mean torque and lives, the lives of the
//! guides, screws and belt pulleys' and motors' bearings, the rises of the parts that warm and the braking resistor's
//! mean power. `path::plan_time_optimal` holds what binds at a point of the path; here the cycle it times is
//! judged as a whole and what each motor may give (`path::PlanLimits::cycle`) is lowered until it passes.
//!
//! The judgement is the verdicts' own (`analysis::verdicts`, with its loss and thermal models), on the load the rigid
//! model puts on the motors along the plan (`Tally`) in place of a simulated one: a simulation of the cycle per step of
//! the search would take seconds each.

use super::{Controller, all_near_start, at_target};
use crate::analysis::{self, CycleLoad, LinkAccount, MotorLoad, Verdict};
use crate::control::CommandError;
use crate::drive::DriveParams;
use crate::path;
use crate::path::PlanLimits;
use sim_core::{AxisInfo, Config, ConfigError, Machine, RatingCheck, ThermalPart};

/// Poses at times, as `Command::Trajectory` runs them.
type Points = Vec<(f64, Vec<f64>)>;

/// What the limits over the cycle leave each motor (`PlanLimits::cycle`).
pub(crate) type Budgets = Vec<[f64; 2]>;

/// What the torque of the rigid model is raised by for the judgement (`Kept`), for what it leaves out of the simulated
/// cycle, above all the load's swing on the drive train's springs: with effects.joint_elasticity off the RMS torque
/// simulated is within 1.2 % of it, with it up to 7 % above on a motor near a limit (docs/model-reference.md, with the
/// runs this was checked on). How long a swing goes on depends on the loops and the couplings between the motors, which a
/// two-mass model per motor misses by up to 35 % either way: so a share, not a figure per machine. The energy braked,
/// as a torque squared, by its square.
const TORQUE_KEPT: f64 = 1.05;

/// The same for the gearboxes' output, whose tooth fatigue goes with a high power of the torque's peaks: those swing by
/// some 10 % about the rigid model's (the four-arm delta's first arm, whose gearing's life this decides), the mean torque
/// of the D4's first arm by 11.5 % on two lines without a stop.
const GEAR_KEPT: f64 = 1.12;

/// What the load of a belt pulley's bearing, a screw or a strain wave gear is raised by for its life, beside the swing of
/// what accelerates it (`GEAR_KEPT`, which guides and screws take on that part alone: a load that only rests does not
/// swing).
const LIFE_KEPT: f64 = 1.02;

/// The factors on the torque and on the gearboxes' output torque. A cycle that no budget brings within the limits with
/// them (a load whose holding alone takes a motor close to its rating) is judged with 2 % before it is refused: so slow
/// nothing swings, and the simulated torque of such a cycle was 1.6 % over the rigid one (the bare model let an arm
/// through that then failed "gearbox-continuous" by 0.1 %).
type Kept = [f64; 2];
const KEPT: [Kept; 2] = [[TORQUE_KEPT, GEAR_KEPT], [1.02, 1.02]];

/// The checks over the whole cycle that a motor's torque budget lowers (0) or its speed (1): heat and wear go with the
/// torque, what is braked per move with the speed squared, and so does what a gearbox or guide takes of the power through
/// it and of its viscous drag: the time the same heat allows is the shorter with a level speed. The lives go with the
/// load and with how often the cycle runs: the torque lowers both. A check of no one motor (the guides', the parts')
/// lowers them all.
const JUDGED: [(&str, usize); 15] = [
    ("motor-thermal", 0),
    ("motor-s1", 0),
    ("drive-current", 0),
    ("gearbox-continuous", 0),
    ("gearbox-life", 0),
    ("gearbox-gearing-life", 0),
    ("strain-wave-life", 0),
    ("guide-life", 0),
    ("screw-life", 0),
    ("pulley-bearing-life", 0),
    ("motor-bearing-life", 0),
    ("gearbox-thermal", 1),
    ("guide-thermal", 1),
    ("gearbox-thermal-speed", 1),
    ("braking-resistor-continuous", 1),
];

/// The exponent of a life in the load: a strain wave gear's in the torque (`transmission::StrainWave::damage_rate`), a
/// ball bearing's, guide's and screw's in the force.
const LIFE_EXPONENT: i32 = 3;

/// The torque budget from which the search goes down, in peak torques: the parabola's top speed (`path::Place::budget`)
/// is there above the sqrt(a L) that full torque reaches on the way, from 1 / 0.375 of it on.
const TORQUE_TOP: f64 = 3.0;

/// How much slower than the motors allow a cycle is judged before the search (`search`): if it does not pass so slow,
/// what holds the load is over a limit and no budget helps. The least share of a budget goes with it: a move's time goes
/// with one over the root of its torque.
const CRAWL: f64 = 32.0;
const LEAST: f64 = 1.0 / (CRAWL * CRAWL);

/// How much slower the first plan is passed to see whether a belt pulley's bearing gains by it.
const SLOWER: f64 = 1.1;

/// The share of its limit that the search aims a check at, and the one from which on it counts as used up: within 2 %
/// of the limit, and so within 1 % of the time of a move.
const AIM: f64 = 0.99;
const FILLED: f64 = 0.98;

/// Plans the search refines a cycle that passes with, at most, and the change of time from one to the next below
/// which it stops.
const ROUNDS: usize = 12;
const GAIN: f64 = 1e-3;

/// The most poses of a move the load is read at: a longer one is read every so many profile cycles.
const READ_MOST: usize = 256;

/// One thing the search lowers: the torque (0) or the speed (1) of a motor, or of all of them (`None`: they brake through
/// one resistor).
type Knob = (usize, Option<usize>);

/// The load on the motors along planned poses, by the rigid model (`Machine::rigid_motor_torque`) with the machine's own
/// friction (`Machine::steady_friction`), the process (`Machine::process_motor_torque`) and the gearbox losses the plan
/// itself counts with (`PlanLimits::gearbox`).
struct Tally<'a> {
    drives: Vec<&'a DriveParams>,
    limits: &'a PlanLimits,
    kept: Kept,
    dt: f64,
    /// How much slower than planned the poses are passed (`CRAWL`; 1: as planned).
    slow: f64,
    steps: f64,
    motors: Vec<MotorSums>,
    /// Per check of the machine's own (`Machine::rating_checks`) the sum of its value: a life's is its damage rate, that of
    /// two halves that wear apart the sum of theirs, which is up to 2^(1/10) = 1.07 times what `analysis::paired_life`
    /// makes of them.
    wear: Vec<(RatingCheck, f64)>,
    /// The DC link's account of the braking per motor, or the one of a shared link, with the stretch under way.
    links: Vec<Option<(LinkAccount, f64)>>,
    /// Per guide of `Machine::rigid_guide_loads` its axis, its highest load and the sums of load^3 |v| and of |v|.
    guides: Vec<(usize, f64, f64, f64)>,
    /// Per motor where its belt pulley's radial load is among the machine's signals.
    radial: Vec<Option<usize>>,
    parts: Vec<Warmed>,
}

/// A part that warms (`Machine::thermal_parts`), with its resistance to ambient, K/W, and the sum of its loss, W.
struct Warmed {
    part: ThermalPart,
    by: Heat,
    resistance: f64,
    loss: f64,
}

/// What a part's heat is worked out from: the gearbox of a motor, the guide of an axis, or the one a motor alone moves.
enum Heat {
    Gearbox(usize),
    Axis(usize),
    Carriage(usize),
}

/// The parts of `machine` that warm by their gearbox's or guide's loss, where the config judges their rises
/// (`sim::heats`). The k-th guide is where the k-th friction contact is.
fn warmed(cfg: &Config, machine: &dyn Machine) -> Result<Vec<Warmed>, ConfigError> {
    let mut out = Vec::new();
    if !crate::sim::heats(cfg)? {
        return Ok(out);
    }
    let contacts = machine.friction_contacts();
    let mut guides = 0;
    for part in machine.thermal_parts() {
        let by = match part.kind {
            "gearbox" => {
                machine.motors().iter().position(|m| part.id == format!("gearbox_{}", m.id)).map(Heat::Gearbox)
            }
            "guide" => {
                guides += 1;
                let on = contacts.get(guides - 1).map(|c| c.id);
                let axis = |id: &str| machine.axes().iter().position(|a| id == format!("axis.{}", a.id));
                on.map(|id| axis(id).map_or(Heat::Carriage(guides - 1), Heat::Axis))
            }
            _ => None,
        };
        let Some(by) = by else { continue };
        let resistance = match machine.thermal_values(part.id) {
            Some((own, _)) => own,
            None => cfg.non_negative(&format!("thermal.{}_resistance_k_w", part.kind))?,
        };
        out.push(Warmed { part, by, resistance, loss: 0.0 });
    }
    Ok(out)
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
    /// Of its belt pulley's radial load^3 |speed|.
    radial3: f64,
}

impl<'a> Tally<'a> {
    fn new(cfg: &Config, control: &'a Controller, machine: &dyn Machine, kept: Kept, slow: f64) -> Self {
        let motors = machine.motors().len();
        let infos = machine.signal_infos();
        let axis = |id: &str| machine.axes().iter().position(|a| id == format!("axis.{}.guide_load", a.id));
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
            dt: slow * control.profile_cycle,
            slow,
            steps: 0.0,
            motors: vec![MotorSums::default(); motors],
            wear: Vec::new(),
            links: links.into_iter().map(|room| room.map(|r| (LinkAccount::new(r), 0.0))).collect(),
            guides: infos.iter().filter_map(|s| Some((axis(&s.id)?, 0.0, 0.0, 0.0))).collect(),
            radial: machine
                .motors()
                .iter()
                .map(|m| infos.iter().position(|s| s.id == format!("pulley.{}.radial_load", m.id)))
                .collect(),
            // (The controller runs with this config: its keys have been read.)
            parts: warmed(cfg, machine).unwrap_or_default(),
        }
    }

    /// Along the plan `points`, at rest at both ends.
    fn run(&mut self, machine: &dyn Machine, points: &[(f64, Vec<f64>)]) {
        let last = points.len() - 1;
        let pose = |k: usize| &points[k.min(last)].1;
        // A step of the plan has the speed and the acceleration by differences about its middle pose.
        let every = last.div_ceil(READ_MOST);
        for from in (0..last).step_by(every) {
            let count = every.min(last - from);
            let k = from + count / 2;
            self.step(machine, [pose(k.saturating_sub(1)), pose(k), pose(k + 1)], count as f64);
        }
    }

    /// At rest at `pose` for `ticks` profile cycles.
    fn rest(&mut self, machine: &dyn Machine, pose: &[f64], ticks: f64) {
        self.step(machine, [pose; 3], ticks / self.slow);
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
        machine.process_motor_torque(&angles[1], &w, &mut torque);
        let mut steady = vec![0.0; n];
        if w.iter().any(|w| *w != 0.0) {
            machine.steady_friction(poses[1], &vel, &mut steady);
        }
        let mut power = vec![0.0; n];
        // The friction behind a motor's gearbox: what the shaft's own does not account for.
        let behind = |m: usize, steady: f64, w: f64| steady - self.limits.shaft_friction(m, w.abs()) * w.signum();
        // (Of that the gearbox takes its share of what it passes on.)
        let efficiency = |m: usize| self.limits.gearbox.get(m).copied().flatten().map_or(1.0, |g| g[3]);
        for part in &mut self.parts {
            part.loss += count
                * match part.by {
                    // Below, with what the gearbox passes on.
                    Heat::Gearbox(_) => 0.0,
                    Heat::Carriage(m) => behind(m, steady[m], w[m]) * w[m] * efficiency(m),
                    // What the motors give for its guide with the axis moving alone.
                    Heat::Axis(a) if vel[a] != 0.0 => {
                        let alone: Vec<f64> = (0..vel.len()).map(|i| if i == a { vel[a] } else { 0.0 }).collect();
                        let at = |side: f64| {
                            let pose: Vec<f64> = poses[1].iter().zip(&alone).map(|(p, v)| p + side * dt * v).collect();
                            let mut out = vec![0.0; n];
                            machine.inverse(&pose, &mut out);
                            out
                        };
                        let (before, after, mut friction) = (at(-1.0), at(1.0), vec![0.0; n]);
                        machine.steady_friction(poses[1], &alone, &mut friction);
                        let turned = |m: usize| (after[m] - before[m]) / (2.0 * dt);
                        (0..n).map(|m| behind(m, friction[m], turned(m)) * turned(m) * efficiency(m)).sum()
                    }
                    Heat::Axis(_) => 0.0,
                };
        }
        let mut loads = Vec::new();
        if !self.guides.is_empty() {
            machine.rigid_guide_loads(poses[1], &acc, &mut loads);
        }
        for ((axis, peak, cubed, way), [rest, moving]) in self.guides.iter_mut().zip(loads) {
            let (load, v) = ((rest + gear_kept * moving.abs()).abs(), vel[*axis].abs());
            (*peak, *cubed, *way) = (peak.max(load), *cubed + count * load.powi(3) * v, *way + count * v);
        }
        if self.radial.iter().any(Option::is_some) && w.iter().any(|w| *w != 0.0) {
            // The belt as it stands at rest there: what accelerating adds to one side of a pulley it takes from the other.
            let (mut state, mut hold, mut values) = (Vec::new(), vec![0.0; n], Vec::new());
            machine.equilibrium(poses[1], &mut state, &mut hold);
            machine.base_signals(&state, &hold, &mut values);
            for ((sums, at), w) in self.motors.iter_mut().zip(&self.radial).zip(&w) {
                sums.radial3 += at.map_or(0.0, |i| count * values[i].powi(3) * w.abs());
            }
        }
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
            let beside = self.limits.attached.get(m).map_or(0.0, |more| more * alpha[m]);
            let shaft = inertia * alpha[m] + through + steady[m] + beside;
            let (current, heating) = p.steady_currents(kept * (shaft + p.iron_drag(w[m])), w[m]);
            let loss = p.resistance_at(p.rated_rise) * (heating / kept).powi(2);
            // The winding takes and feeds back at its own back-EMF constant, as the run's does (`Drive::winding_stepped`).
            let emf = if p.ke > 0.0 { p.ke / p.kt } else { 1.0 };
            power[m] = emf * (shaft + p.iron_drag(w[m])) * w[m] + loss;
            let sums = &mut self.motors[m];
            sums.torque2 += count * (kept * shaft).powi(2);
            sums.current2 += count * current * current;
            sums.heating2 += count * heating * heating;
            sums.iron += count * p.iron_loss_at(speed);
            sums.speed += count * speed;
            sums.speed53 += count * speed.powf(5.0 / 3.0);
            if gear.is_some() {
                let behind = behind(m, steady[m], w[m]);
                sums.gear.add((gear_kept * ratio * (load + behind)).abs(), speed, count);
            }
            for part in self.parts.iter_mut().filter(|p| matches!(p.by, Heat::Gearbox(k) if k == m)) {
                // What its teeth and those of a rack or screw behind it take of what they pass on, and the drag of its oil
                // and bearings at the input.
                let kept = efficiency * machine.behind_gearbox_efficiency(m);
                // Behind them, the friction with what moves: as it brakes, the friction leaves less to pass back.
                let passed = match (load + kept * behind(m, steady[m], w[m])) * w[m] {
                    x if x > 0.0 => x * (1.0 / kept - 1.0),
                    x => x * (kept - 1.0),
                };
                part.loss += count * (passed + self.limits.gearbox_drag(m, speed) * speed);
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
        let swinging: Vec<f64> = acc.iter().map(|a| gear_kept * a).collect();
        machine.rigid_checks(poses[1], &vel, &swinging, &mut values);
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
                    radial_load_equivalent: self.radial[m]
                        .map(|_| if sums.speed > 0.0 { LIFE_KEPT * (sums.radial3 / sums.speed).cbrt() } else { 0.0 }),
                    ..MotorLoad::default()
                };
                if self.limits.gearbox.get(m).copied().flatten().is_some() {
                    sums.gear.clone().into_load(steps, sums.speed, &mut load);
                }
                load
            })
            .collect();
        // A life whose rate the rigid model leaves out (not a number) is not judged here.
        let lives = self.wear.into_iter().filter(|(c, sum)| c.life && sum.is_finite());
        let checks = lives.map(|(check, sum)| (check, steps / sum / LIFE_KEPT.powi(LIFE_EXPONENT))).collect();
        let guide = |(_, peak, cubed, way): &(usize, f64, f64, f64)| analysis::GuideLoad {
            peak: *peak,
            equivalent: if *way > 0.0 { (cubed / way).cbrt() } else { 0.0 },
            speed: Some(way / steps),
        };
        let guides = self.guides.iter().map(guide).collect();
        let part_rises =
            self.parts.into_iter().map(|p| (p.part, self.kept[0] * p.resistance * p.loss / steps)).collect();
        CycleLoad { duration, motors, checks, guides, part_rises, undwelt: true, unmoved: true, ..CycleLoad::default() }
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

/// A figure per knob: how far the search has turned it, as a share of its top, or how much of its limit it uses.
type Knobs = Vec<(Knob, f64)>;

fn of(knobs: &Knobs, knob: &Knob) -> Option<f64> {
    knobs.iter().find(|(k, _)| k == knob).map(|(_, x)| *x)
}

/// The budgets of the fastest cycle that keeps the limits over it, and its plan. `tops` is what the budgets are shares
/// of, per motor torque and speed, `shared` whether the motors brake through one resistor. `first` is the plan without any, `plan`
/// times the cycle under budgets and `load` gives the load of a plan, passed so many times slower. Where the first
/// passes, that is it; where what a crawl eases fails even there (`CRAWL`), there is none. Else each knob whose check fails is
/// turned until the check uses its limit up (`AIM`), all at once: by the power law through its last two plans, the RMS
/// law's square to begin with. What is returned has passed as a whole.
fn search<T>(
    cfg: &Config,
    (tops, shared): (&[[f64; 2]], bool),
    first: T,
    mut plan: impl FnMut(&Budgets) -> Result<T, CommandError>,
    mut load: impl FnMut(&T, Kept, f64) -> CycleLoad,
) -> Result<(Budgets, T), CommandError> {
    let motors = tops.len();
    let budgets = |knobs: &Knobs| -> Budgets {
        let budget = |m: usize| {
            // The lower of the motor's own and the one of all motors.
            let share = |kind: usize| {
                of(knobs, &(kind, Some(m)))
                    .unwrap_or(f64::INFINITY)
                    .min(of(knobs, &(kind, None)).unwrap_or(f64::INFINITY))
            };
            std::array::from_fn(|kind| share(kind) * tops[m][kind])
        };
        if knobs.is_empty() { Vec::new() } else { (0..motors).map(budget).collect() }
    };
    // The config is the one the controller runs with: read before, so no key of it can fail here.
    let over = |load: &CycleLoad| over(cfg, load, shared).map_err(|_| CommandError { key: "error-config-invalid" });
    let passes = |used: &Knobs| used.iter().all(|(_, used)| *used <= 1.0);
    // Whether the first plan passes at a crawl. Not asked of the belt pulleys' bearings, which a crawl may only harm: slow,
    // their film is thin (`analysis::pulley_bearing_a_iso`), and a cycle a little slower than the first may still pass.
    let crawls = |load: &mut dyn FnMut(&T, Kept, f64) -> CycleLoad, kept: Kept| -> Result<bool, CommandError> {
        let mut slow = load(&first, kept, CRAWL);
        slow.motors.iter_mut().for_each(|m| m.radial_load_equivalent = None);
        Ok(passes(&over(&slow)?))
    };
    let mut judged = (load(&first, KEPT[0], 1.0), KEPT[0]);
    let mut used = over(&judged.0)?;
    if passes(&used) {
        return Ok((Vec::new(), first));
    }
    if !crawls(&mut load, KEPT[0])? {
        judged = (load(&first, KEPT[1], 1.0), KEPT[1]);
        used = over(&judged.0)?;
        if passes(&used) {
            return Ok((Vec::new(), first));
        }
        if !crawls(&mut load, KEPT[1])? {
            return Err(NO_CYCLE);
        }
    }
    let (first_load, kept) = judged;
    // A belt pulley's bearing that slowing only harms (its film thins) is judged with nothing kept back before the
    // budgets slow the cycle for it: they would go down until so little is run that the hours come of standing still.
    let bearings = |mut load: CycleLoad, by: f64| {
        load.motors.iter_mut().filter_map(|m| m.radial_load_equivalent.as_mut()).for_each(|f| *f *= by);
        load
    };
    let only_bearings = passes(&over(&bearings(first_load.clone(), 0.0))?);
    let worst = |used: &Knobs| used.iter().map(|(_, used)| *used).fold(0.0, f64::max);
    if only_bearings && passes(&over(&bearings(first_load.clone(), 1.0 / LIFE_KEPT))?) {
        let slower = over(&load(&first, kept, SLOWER))?;
        if worst(&slower) > worst(&used) {
            return Ok((Vec::new(), first));
        }
    }
    // What of its top a motor uses without a budget: the parabola's RMS torque is 1 / sqrt(3) of the one it starts with.
    let start = |(kind, motor): Knob| {
        let share = |m: usize| {
            let own = &first_load.motors[m];
            [3f64.sqrt() * own.rms_torque, 2.0 * own.mean_speed][kind] / tops[m][kind]
        };
        let most = motor.map_or_else(|| (0..motors).map(share).fold(0.0, f64::max), share);
        most.clamp(LEAST, 1.0)
    };
    let mut knobs = Knobs::new();
    // Each knob's place and use a plan before, for the power between them.
    let mut before: Vec<(Knob, [f64; 2])> = Vec::new();
    let mut best: Option<(f64, Budgets, T)> = None;
    let mut last_time = first_load.duration;
    for round in 1.. {
        for (knob, _) in used.iter().filter(|(_, used)| *used > 1.0) {
            if of(&knobs, knob).is_none() {
                knobs.push((*knob, start(*knob)));
            }
        }
        // Near a load that only holds, a check hardly follows its knob; with several knobs turned down the others'
        // turns are in it too.
        let least = if knobs.iter().filter(|(_, share)| *share < 1.0).count() == 1 { 0.1 } else { 1.0 };
        for (knob, share) in &mut knobs {
            // A check no longer there (nothing is braked any more) leaves its knob room.
            let now = of(&used, knob).unwrap_or(0.0);
            let last = before.iter_mut().find(|(k, _)| k == knob);
            let power = last.as_ref().map(|(_, [x, u])| (now / u).ln() / (*share / x).ln());
            let power = power.filter(|p| p.is_finite()).unwrap_or(2.0).clamp(least, 8.0);
            match last {
                Some((_, last)) => *last = [*share, now],
                None => before.push((*knob, [*share, now])),
            }
            let turn = (AIM / now).powf(1.0 / power).clamp(0.25, 4.0);
            // Plans that go round in circles, or a check that hardly follows its knob: down for certain.
            *share = (*share * if round > ROUNDS && now > 1.0 { 0.5 } else { turn }).min(1.0);
        }
        if knobs.iter().any(|(_, share)| *share < LEAST) {
            return best.map(|(_, budgets, planned)| (budgets, planned)).ok_or(NO_CYCLE);
        }
        let tried = budgets(&knobs);
        // A crawl that is refused is slower than any cycle worth planning.
        let Ok(planned) = plan(&tried) else {
            return best.map(|(_, budgets, planned)| (budgets, planned)).ok_or(NO_CYCLE);
        };
        let load = load(&planned, kept, 1.0);
        used = over(&load)?;
        let full = |(knob, share): &(Knob, f64)| *share >= 1.0 || of(&used, knob).is_some_and(|used| used >= FILLED);
        let mut done = false;
        if passes(&used) {
            // Not against the best: a plan that a knob turned down too far slowed is quicker again a round later.
            done = knobs.iter().all(full) || (load.duration / last_time - 1.0).abs() < GAIN;
            if best.as_ref().is_none_or(|(time, ..)| load.duration < *time) {
                best = Some((load.duration, tried, planned));
            }
        }
        last_time = load.duration;
        if (done || round >= ROUNDS)
            && let Some((_, budgets, planned)) = best.take()
        {
            return Ok((budgets, planned));
        }
    }
    unreachable!("the rounds end by a cycle that passes or a budget below the least")
}

impl Controller {
    /// Plans every segment of the cycle as fast as the motors allow (`profile.cycle_timing = "time_optimal"`), from where
    /// the one before ends and with the payload it carries there, and keeps the limits over the cycle where `cfg`'s
    /// `profile.time_optimal_cycle_limits` asks for it: the budgets that do (`set_cycle_budgets`), empty where nothing
    /// binds, and where they are not the time of the cycle without them. Refused where a segment cannot be planned, or no
    /// budget lets the cycle pass (`error-cycle-limits`).
    pub(crate) fn cycle_budgets(
        &self,
        cfg: &Config,
        machine: &mut dyn Machine,
        carry: impl Fn(&mut dyn Machine, bool),
    ) -> Result<(Budgets, Option<f64>), ConfigError> {
        let n = self.segments.len();
        if !self.cycle_time_optimal || n == 0 {
            return Ok((Vec::new(), None));
        }
        let axes: Vec<AxisInfo> = machine.axes().to_vec();
        let before = |i: usize| &self.segments[(i + n - 1) % n];
        // Per segment its path, read once, and its plan without budgets; none where it stays at its target.
        let (mut paths, mut first): (Vec<_>, Vec<Points>) = (Vec::new(), Vec::new());
        for (i, segment) in self.segments.iter().enumerate() {
            carry(machine, before(i).payload);
            if at_target(&before(i).target, &segment.target) {
                paths.push(None);
                first.push(Vec::new());
                continue;
            }
            let planned = self.read_segment(machine, &before(i).target, segment).and_then(|path| {
                let points = path.timed(&axes, &[], self.profile_cycle)?;
                Ok((path, points))
            });
            let near = |points: &Points| all_near_start(machine, &before(i).target, points);
            let Some((path, points)) = planned.ok().filter(|(_, points)| near(points)) else {
                carry(machine, true);
                return Err(ConfigError::Invalid(match segment.path {
                    Some(_) => format!("cycle.segment[{i}].via"),
                    None => "profile.cycle_timing".into(),
                }));
            };
            paths.push(Some(path));
            first.push(points);
        }
        // A cam or a conveyor runs a motion of its own: the segments only have to be ones the planner times.
        if !keeps(cfg)? || self.cam.is_some() || self.conveyor.is_some() {
            carry(machine, true);
            return Ok((Vec::new(), None));
        }
        let plan = |budgets: &Budgets| {
            let timed = |path: &path::TimeOptimalPath| path.timed(&axes, budgets, self.profile_cycle);
            paths.iter().map(|path| path.as_ref().map_or(Ok(Vec::new()), timed)).collect()
        };
        // The first plan judged is the one without budgets.
        let mut unslowed = None;
        let load = |planned: &Vec<Points>, kept: Kept, slow: f64| {
            let mut tally = Tally::new(cfg, self, machine, kept, slow);
            for (i, (segment, points)) in self.segments.iter().zip(planned).enumerate() {
                if !points.is_empty() {
                    carry(machine, before(i).payload);
                    tally.run(machine, points);
                }
                carry(machine, segment.payload);
                let grips = segment.payload != before(i).payload;
                let dwell = segment.dwell_ticks.max(if grips { segment.grip_ticks } else { 0 });
                let lag = if dwell > 0 || grips { self.shaper_span(machine, &segment.target).ceil() } else { 0.0 };
                tally.rest(machine, &segment.target, dwell as f64 + lag);
            }
            let load = tally.finish(machine);
            unslowed.get_or_insert(load.duration);
            load
        };
        let found = search(cfg, (&self.tops(), self.drive_params().shared_dc_link), first, plan, load);
        carry(machine, true);
        let (budgets, _) = found.map_err(|e| ConfigError::Part(e.key, "profile.cycle_timing".into()))?;
        let unslowed = unslowed.filter(|_| !budgets.is_empty());
        Ok((budgets, unslowed))
    }

    /// The budgets' tops for `search`, per motor.
    fn tops(&self) -> Vec<[f64; 2]> {
        let top = |p: &DriveParams| [TORQUE_TOP * p.peak_torque, p.max_speed];
        (0..self.plan_limits.ratings.len()).map(|m| top(self.drive_params_of(m))).collect()
    }

    /// Takes what `cycle_budgets` found for the cycle this controller runs.
    pub(crate) fn set_cycle_budgets(&mut self, (budgets, unslowed): (Budgets, Option<f64>)) {
        (self.plan_limits.cycle, self.unslowed) = (budgets, unslowed);
    }

    /// What `set_cycle_budgets` was given last.
    pub(crate) fn kept_cycle_budgets(&self) -> (Budgets, Option<f64>) {
        (self.plan_limits.cycle.clone(), self.unslowed)
    }

    /// How long the cycle takes as fast as the motors allow at each point of its path, where the limits over the cycle
    /// slow it, s.
    pub fn unslowed(&self) -> Option<f64> {
        self.unslowed
    }

    /// The path or program `plan` times, as fast as the motors allow within the limits over the cycle: judged as
    /// `analysis::analyse_trajectory` judges it, run again and again with its rest after it.
    pub(crate) fn within_cycle_limits(
        &self,
        cfg: &Config,
        machine: &dyn Machine,
        mut plan: impl FnMut(&Budgets) -> Result<Points, CommandError>,
    ) -> Result<Points, CommandError> {
        let first = plan(&Vec::new())?;
        search(cfg, (&self.tops(), self.drive_params().shared_dc_link), first, plan, |points, kept, slow| {
            let mut tally = Tally::new(cfg, self, machine, kept, slow);
            tally.run(machine, points);
            tally.rest(machine, &points[points.len() - 1].1, analysis::TRAJECTORY_REST_S / self.profile_cycle);
            tally.finish(machine)
        })
        .map(|(_, points)| points)
    }
}

/// `profile.time_optimal_cycle_limits`; on where a config (an older machine file) leaves it out.
pub(crate) fn keeps(cfg: &Config) -> Result<bool, ConfigError> {
    let key = "profile.time_optimal_cycle_limits";
    if cfg.get(key).is_ok() { cfg.bool(key) } else { Ok(true) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cycle of a time T that goes with one over the root of the tightest torque budget (a budget of a third of the top
    /// gives the fastest, T = 1 s, and more changes nothing), whose motors take the RMS currents `held` + `moved` / T^2 of
    /// a drive rated 1 A. How often it is planned, and the time found.
    fn searched(held: [f64; 2], moved: [f64; 2]) -> (usize, Result<f64, &'static str>) {
        let cfg = Config::parse(
            "format_version = 1\n[effects]\nthermal_feedback = false\npart_heating = false\ndc_link = false\n\
             [drive]\nbus_voltage_v = 600.0\nrated_torque_nm = 100.0\nrated_speed_rad_s = 300.0\n\
             [motor]\nrated_temperature_rise_k = 100.0\n[ratings]\ndrive_rated_current_a = 1.0\n",
        )
        .unwrap();
        let mut plans = 0;
        let plan = |budgets: &Budgets| {
            plans += 1;
            let least = budgets.iter().map(|b| b[0] / 10.0).fold(1.0 / 3.0, f64::min);
            Ok((3.0 * least).powf(-0.5))
        };
        let load = |time: &f64, kept: Kept, slow: f64| {
            let time = time * slow;
            let motor = |m: usize| {
                let current = kept[0] * (held[m] + moved[m] / (time * time));
                MotorLoad { rms_torque: current, rms_current: current, ..MotorLoad::default() }
            };
            CycleLoad { duration: time, motors: vec![motor(0), motor(1)], ..CycleLoad::default() }
        };
        let found = search(&cfg, (&[[10.0, 300.0]; 2], false), 1.0, plan, load);
        (plans, found.map(|(_, time)| time).map_err(|e| e.key))
    }

    /// The search plans a cycle a few times, not the 15 to 30 of the halving and bisection it had: 1.05 (0.1 + 3.6 / T^2)
    /// = 1 for the first motor gives T = 2.0551 s; the check is aimed at 0.99 of its limit, T = 2.0667 s, and is used up from
    /// 0.98 on, T = 2.0785 s. The second motor, at 2.6 A in the fastest cycle too, passes with it (0.71 A) or is
    /// slowed alike. A cycle within its limits is not planned again, one that holds 1.1 A at a standstill is refused
    /// without a plan more, and one that holds 0.96 A passes with less kept back.
    #[test]
    fn the_budgets_are_found_in_a_few_plans() {
        let (plans, time) = searched([0.1, 0.1], [3.6, 2.5]);
        let time = time.unwrap();
        assert!((2.0550..2.0786).contains(&time), "{time} s");
        assert!(plans <= 8, "{plans} plans");
        assert_eq!(searched([0.1, 0.1], [0.5, 0.4]), (0, Ok(1.0)));
        assert_eq!(searched([1.1, 0.1], [0.5, 0.4]), (0, Err("error-cycle-limits")));
        // 1.02 (0.96 + 0.5 / T^2) = 1 at T = 4.95 s and 0.99 at 6.87 s.
        let (plans, time) = searched([0.96, 0.1], [0.5, 0.4]);
        assert!((4.95..6.9).contains(&time.unwrap()) && plans <= ROUNDS, "{time:?} s, {plans} plans");
    }
}
