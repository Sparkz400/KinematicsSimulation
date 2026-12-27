//! The measurement package: what to drive on the real machine so that its model can be matched (`plan`), and what the
//! recordings say (`evaluate`): how far the model's motor torques are off as the config has it, what masses and what
//! friction per motor bring them closest, and how far they are off after that on recordings the values were not taken from.
//!
//! A trace cannot tell which of two masses that move together is wrong: the first of them in the config takes it all, and
//! the others are named. Friction goes into the motors' shafts, guides and joints included.

use crate::analysis::{analyse_cycle_with, check_cancelled};
use crate::finding::{Finding, Findings};
use crate::identify::{WEAK, inverse_of};
use crate::report::Plot;
use crate::trace::{Trace, TraceError, differences, replay};
use crate::{Sim, catalog, practice};
use sim_core::{Config, ConfigError, Machine, MachineEntry, Translations};

/// One move of a measuring run: an axis from its place to another at a speed and an acceleration, then a rest.
#[derive(Debug, Clone, PartialEq)]
pub struct Move {
    pub axis: usize,
    pub from: f64,
    pub to: f64,
    pub speed: f64,
    pub acceleration: f64,
}

/// A run to record: its name, its moves and the tool poses at times they come to (`path::parse_trajectory`).
#[derive(Debug, Clone, PartialEq)]
pub struct Run {
    /// "fit" (the values are taken from it) or "check" (they are only tried on it).
    pub name: &'static str,
    pub moves: Vec<Move>,
    pub points: Vec<(f64, Vec<f64>)>,
}

/// How long the machine rests between two moves, s: long enough for the loops to settle and the friction to hold.
pub const REST_S: f64 = 0.4;
/// How long a move may take at its constant speed, s.
const LONG_S: f64 = 1.0;
/// The time between two poses of a run, s.
const STEP_S: f64 = 2e-3;
/// Of a run: the shares of the highest speed and of the highest acceleration of its moves there and back. The first
/// tells friction by speed, its fast moves the inertia; the second lies between, so that it tries what was not fitted.
const RUNS: [(&str, &[[f64; 2]]); 2] =
    [("fit", &[[0.1, 0.3], [0.25, 0.3], [0.5, 0.5], [0.8, 0.8], [0.8, 0.4]]), ("check", &[[0.35, 0.6], [0.65, 0.65]])];

impl Move {
    /// The time a ramp takes and the whole move. The speed rises as 3 u^2 - 2 u^3 of the ramp's time, whose steepest slope
    /// is 1.5 v / t: that is the acceleration.
    fn times(&self) -> (f64, f64) {
        let ramp = 1.5 * self.speed / self.acceleration;
        (ramp, ramp + (self.to - self.from).abs() / self.speed)
    }

    fn at(&self, t: f64) -> f64 {
        let (ramp, end) = self.times();
        // The way in a ramp: v t_r (u^3 - u^4 / 2).
        let way = |t: f64| {
            let u = (t / ramp).clamp(0.0, 1.0);
            self.speed * (ramp * (u.powi(3) - u.powi(4) / 2.0) + (t - ramp).max(0.0))
        };
        let distance = (self.to - self.from).abs();
        let gone = if 2.0 * t <= end { way(t) } else { distance - way((end - t).max(0.0)) };
        self.from + (self.to - self.from).signum() * gone.clamp(0.0, distance)
    }
}

/// The runs to record: every axis on its own from the start pose there and back at rising speeds, at most 40 % of its range
/// to each side and only where the machine reaches. An axis that cannot move is left out.
pub fn plan(entry: &MachineEntry, cfg: &Config) -> Result<Vec<Run>, ConfigError> {
    let cfg = catalog::resolve(entry, cfg)?;
    let machine = (entry.build)(&cfg)?;
    let start = cfg.f64s("start.pose")?;
    let axes = machine.axes();
    // The farthest place along an axis, in steps of a hundredth of its range, up to which every place is reached.
    let reach = |k: usize, sign: f64| {
        let step = (axes[k].max - axes[k].min) / 100.0;
        let ok = |i: i32| {
            let mut pose = start.clone();
            pose[k] += sign * f64::from(i) * step;
            let mut q = vec![0.0; machine.motors().len()];
            machine.inverse(&pose, &mut q);
            let inside = pose[k] >= axes[k].min + step && pose[k] <= axes[k].max - step;
            inside && machine.unreachable(&pose, 0.0).is_none() && q.iter().all(|v| v.is_finite())
        };
        start[k] + sign * step * f64::from((1..=40).take_while(|i| ok(*i)).last().unwrap_or(0))
    };
    let ends: Vec<[f64; 2]> = (0..axes.len()).map(|k| [reach(k, -1.0), reach(k, 1.0)]).collect();
    let mut runs = Vec::new();
    for (name, shares) in RUNS {
        let mut moves = Vec::new();
        for (k, [low, high]) in ends.iter().enumerate().filter(|(_, e)| e[1] - e[0] > 0.0) {
            let mut place = start[k];
            for [speed, acceleration] in shares {
                let acceleration = acceleration * axes[k].max_acc;
                // No farther than it gets in LONG_S at that speed, as near the start as its reach lets it.
                let half = 0.5 * (high - low).min(LONG_S * speed * axes[k].max_vel);
                let middle = start[k].clamp(low + half, (high - half).max(low + half));
                for to in [middle + half, middle - half] {
                    let way = (to - place).abs();
                    // At least a third of the way at the constant speed: the ramps take 1.5 v^2 / a of it.
                    let speed = (speed * axes[k].max_vel).min((acceleration * way / 2.25).sqrt());
                    if speed > 0.0 {
                        moves.push(Move { axis: k, from: place, to, speed, acceleration });
                        place = to;
                    }
                }
            }
            if place != start[k] {
                let (speed, acceleration) = (0.3 * axes[k].max_vel, 0.3 * axes[k].max_acc);
                let speed = speed.min((acceleration * (start[k] - place).abs() / 2.25).sqrt());
                moves.push(Move { axis: k, from: place, to: start[k], speed, acceleration });
            }
        }
        if moves.is_empty() {
            return Err(ConfigError::Invalid("start.pose".into()));
        }
        let (mut points, mut pose, mut from) = (vec![(0.0, start.clone())], start.clone(), REST_S);
        for m in &moves {
            let (_, long) = m.times();
            let steps = (long / STEP_S).ceil();
            for i in 0..=steps as usize {
                pose[m.axis] = m.at(long * i as f64 / steps);
                points.push((from + long * i as f64 / steps, pose.clone()));
            }
            from += long + REST_S;
        }
        points.push((from, pose));
        runs.push(Run { name, moves, points });
    }
    Ok(runs)
}

pub struct Matched {
    pub findings: Findings,
    /// The config with the corrections, where they brought the model closer; else as it was.
    pub config: Config,
}

/// A value the match changes.
#[derive(Debug, Clone, PartialEq)]
enum Value {
    /// A mass of the config (`mass.*_kg`).
    Mass(String),
    /// A motor's rotor inertia, viscous or Coulomb friction, by its place in `KEYS`; without a motor the one value all
    /// share, on a machine that reads no motor's own (`own_values`).
    Motor(Option<usize>, usize),
    /// A torque a motor needs all the time and the model has no key for: a weight, an incline, a cable's pull. It is added
    /// to the replayed torque (`offset`).
    Constant(usize),
}

/// The most a model's torque may be off by, % of the recording's peak (RMS), to be called exact enough. [estimate]
const MOST_OFF: f64 = 10.0;

const KEYS: [&str; 3] = ["rotor_inertia_kgm2", "friction_viscous_nm_s_rad", "friction_coulomb_nm"];

/// The config with one value set, none below zero (a mass or a rotor not below a hundredth of what it was).
fn with(cfg: &mut Config, motors: &[&str], value: &Value, to: f64) -> Result<(), ConfigError> {
    match value {
        Value::Mass(key) => cfg.set(key, toml::Value::Float(to.max(0.01 * cfg.f64(key)?))),
        Value::Constant(_) => Ok(()),
        Value::Motor(k, j) => {
            let id = k.map_or("", |k| motors[k]);
            let own = catalog::motor_config(cfg, id)?;
            let had = own.f64(&format!("motor.{}", KEYS[*j]))?;
            let to = to.max(if *j == 0 { 0.01 * had } else { 0.0 });
            practice::set_motor_value(cfg, motors.len(), id, KEYS[*j], to)?;
            // What breaks loose lies above the sliding friction by as much as before.
            if *j == 2
                && let Ok(b) = own.f64("motor.friction_breakaway_nm")
            {
                let raised = (b + to - had).max(to);
                practice::set_motor_value(cfg, motors.len(), id, "friction_breakaway_nm", raised)?;
            }
            Ok(())
        }
    }
}

/// Whether the machine reads a motor's own value of `KEYS[j]` (`motor.<id>.*`) or only the one all share: whether changing
/// the first motor's changes how the machine answers a torque while it moves.
fn own_value(entry: &MachineEntry, cfg: &Config, motors: &[&str], j: usize) -> Result<bool, ConfigError> {
    if motors.len() < 2 {
        return Ok(false);
    }
    let answer = |cfg: &Config| -> Result<Vec<f64>, ConfigError> {
        let machine = (entry.build)(cfg)?;
        let (mut state, mut torque) = (Vec::new(), vec![0.0; motors.len()]);
        machine.equilibrium(&cfg.f64s("start.pose")?, &mut state, &mut torque);
        let speeds: Vec<f64> = machine.axes().iter().map(|a| 0.1 * a.max_vel).collect();
        machine.set_tool_velocity(&mut state, &speeds);
        torque.iter_mut().for_each(|t| *t += 1.0);
        let mut out = vec![0.0; machine.state_len()];
        machine.derivatives(&state, &torque, &mut out);
        Ok(out)
    };
    let value = Value::Motor(Some(0), j);
    let mut other = cfg.clone();
    with(&mut other, motors, &value, 1.5 * current(cfg, motors, &value)? + if j == 0 { 0.0 } else { 0.1 })?;
    Ok(answer(cfg)? != answer(&other)?)
}

/// How much each of `values` has to change for the model's torques to come closest to the measured ones, with its standard
/// error; `None` for one that the recording does not tell from those before it. The slopes are those of the rigid model at
/// the recorded setpoints, which are free of noise; where they are not quite the machine's (a belt that gives), the next
/// round takes up the rest. Only rows count in which the motor moves: at rest its friction holds any torque. Each motor
/// counts by its peak torque. Neighbouring rows share their error, so the variance is widened by (1 + r) / (1 - r), r the
/// residual's correlation from row to row.
fn changes(
    entry: &MachineEntry,
    cfg: &Config,
    motors: &[&str],
    values: &[Value],
    measured: &Trace,
    now: &Trace,
    diagnostics: Option<&mut Findings>,
) -> Result<Vec<Option<[f64; 2]>>, TraceError> {
    // Slopes over five rows each way: a setpoint recorded in steps of the bus's resolution is not smooth from row to row.
    const H: usize = 5;
    let (t, total) = (&measured.time, measured.time.len());
    if total < 100 * H {
        return Err(TraceError { key: "error-measure-short", detail: format!("{total} / {}", 100 * H) });
    }
    let slope = |x: &[f64]| -> Vec<f64> {
        let at = |i: usize| (x[i + H] - x[i - H]) / (t[i + H] - t[i - H]);
        (0..total).map(|i| if (H..total - H).contains(&i) { at(i) } else { 0.0 }).collect()
    };
    let speed: Vec<Vec<f64>> = measured.motors.iter().map(|m| slope(&m.setpoint)).collect();
    let acceleration: Vec<Vec<f64>> = speed.iter().map(|v| slope(v)).collect();
    let row = |of: &[Vec<f64>], i: usize| of.iter().map(|x| x[i]).collect::<Vec<f64>>();
    let every = total.div_ceil(20_000);
    let used: Vec<usize> = (2 * H..total - 2 * H).step_by(every).collect();
    let top: Vec<f64> = speed.iter().map(|v| peak(v)).collect();
    let picked: Vec<(usize, usize)> = (0..motors.len())
        .flat_map(|k| (0..used.len()).map(move |n| (k, n)))
        .filter(|&(k, n)| speed[k][used[n]].abs() > 0.05 * top[k] && top[k] > 1e-6)
        .collect();
    let weight: Vec<f64> = measured.motors.iter().map(|m| 1.0 / peak(&m.torque)).collect();
    let rows =
        |of: &dyn Fn(usize, usize) -> f64| -> Vec<f64> { picked.iter().map(|&(k, n)| weight[k] * of(k, n)).collect() };
    let rigid = |cfg: &Config| -> Result<Vec<Vec<f64>>, ConfigError> {
        let machine = (entry.build)(cfg)?;
        let mut out = vec![0.0; motors.len()];
        Ok(used
            .iter()
            .map(|&i| {
                let angle: Vec<f64> = measured.motors.iter().map(|m| m.setpoint[i]).collect();
                machine.rigid_motor_torque(&angle, &row(&speed, i), &row(&acceleration, i), &mut out);
                out.clone()
            })
            .collect())
    };
    let plain = rigid(cfg)?;
    let slopes = crate::analysis::on_all_cores(values.len(), |j| -> Result<Vec<f64>, TraceError> {
        let mine = |k: usize, of: &Option<usize>| of.is_none_or(|at| at == k);
        let step = match &values[j] {
            Value::Constant(at) => return Ok(rows(&|k, _| if k == *at { 1.0 } else { 0.0 })),
            Value::Motor(at, 1) => return Ok(rows(&|k, n| if mine(k, at) { speed[k][used[n]] } else { 0.0 })),
            Value::Motor(at, 2) => return Ok(rows(&|k, n| if mine(k, at) { speed[k][used[n]].signum() } else { 0.0 })),
            value => 0.05 * current(cfg, motors, value)?,
        };
        let mut other = cfg.clone();
        with(&mut other, motors, &values[j], 21.0 * step)?;
        let moved = rigid(&other)?;
        // What is only rounding is no slope (a mass the motors do not carry: the base's).
        let least = 1e-9 / weight.iter().fold(0.0f64, |a, w| a.max(*w));
        Ok(rows(&|k, n| {
            if (moved[n][k] - plain[n][k]).abs() > least { (moved[n][k] - plain[n][k]) / step } else { 0.0 }
        }))
    });
    let slopes = slopes.into_iter().collect::<Result<Vec<_>, _>>()?;
    let off = rows(&|k, n| measured.motors[k].torque[used[n]] - now.motors[k].torque[used[n]]);
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
    let norm: Vec<f64> = slopes.iter().map(|s| dot(s, s).sqrt()).collect();
    let n = values.len();
    let live = |j: usize| norm[j].is_finite() && norm[j] > 0.0;
    let mut gram = vec![vec![0.0; n]; n];
    for a in (0..n).filter(|a| live(*a)) {
        for b in (0..n).filter(|b| live(*b)) {
            gram[a][b] = dot(&slopes[a], &slopes[b]) / (norm[a] * norm[b]);
        }
    }
    let of = (0..n).filter(|j| live(*j)).fold(Vec::new(), |chosen: Vec<usize>, j| {
        let mut trial = chosen.clone();
        trial.push(j);
        let apart =
            inverse_of(&gram, &trial).is_some_and(|inv| (0..trial.len()).all(|a| (0.999..=WEAK).contains(&inv[a][a])));
        if apart { trial } else { chosen }
    });
    if let Some(report) = diagnostics {
        // The fit uses the whole inverse Gram matrix. A pairwise cosine
        // explains similar responses but is not a confidence interval.
        let label = |j: usize| match &values[j] {
            Value::Mass(path) => path.clone(),
            Value::Constant(k) => format!("offset.{}", motors[*k]),
            Value::Motor(Some(k), i) => format!("motor.{}.{}", motors[*k], KEYS[*i]),
            Value::Motor(None, i) => format!("motor.{}", KEYS[*i]),
        };
        let mut omitted = Vec::new();
        for j in (0..n).filter(|j| !of.contains(j)) {
            omitted.push(label(j));
            if let Some(&k) =
                of.iter().filter(|_| live(j)).max_by(|&&a, &&b| gram[j][a].abs().total_cmp(&gram[j][b].abs()))
            {
                report.rows.push(Finding::new(
                    "sensitivity_cosine",
                    format!("{} / {}", label(j), label(k)),
                    gram[j][k].clamp(-1., 1.),
                    "1",
                ));
            }
        }
        if !omitted.is_empty() {
            report.note("measure-omitted", omitted.join(", "));
        }
    }
    let mut out = vec![None; n];
    let Some(inverse) = inverse_of(&gram, &of) else { return Ok(out) };
    let right: Vec<f64> = of.iter().map(|&j| dot(&slopes[j], &off) / norm[j]).collect();
    let mut rest = off;
    for (a, &j) in of.iter().enumerate() {
        let change = dot(&inverse[a], &right) / norm[j];
        rest.iter_mut().zip(&slopes[j]).for_each(|(r, s)| *r -= change * s);
        out[j] = Some([change, inverse[a][a].sqrt() / norm[j]]);
    }
    if rest.len() < 2 {
        return Ok(vec![None; n]);
    }
    let square = dot(&rest, &rest);
    let r = (dot(&rest[1..], &rest[..rest.len() - 1]) / square.max(1e-300)).clamp(0.0, 0.9999);
    let sigma = (square / rest.len().saturating_sub(of.len()).max(1) as f64 * (1.0 + r) / (1.0 - r)).sqrt();
    out.iter_mut().flatten().for_each(|o| o[1] *= sigma);
    Ok(out)
}

/// The name of a matched value's change.
fn change_of(quantity: &str) -> &'static str {
    match quantity {
        "matched_mass" => "matched_mass_change",
        "matched_inertia" => "matched_inertia_change",
        "matched_viscous_friction" => "matched_viscous_change",
        _ => "matched_coulomb_change",
    }
}

/// What a value is in the config (a constant torque is in none: 0).
fn current(cfg: &Config, motors: &[&str], value: &Value) -> Result<f64, ConfigError> {
    match value {
        Value::Mass(key) => cfg.f64(key),
        Value::Motor(k, j) => {
            catalog::motor_config(cfg, k.map_or("", |k| motors[k]))?.f64(&format!("motor.{}", KEYS[*j]))
        }
        Value::Constant(_) => Ok(0.0),
    }
}

/// Every motor's torque difference to a replay, root mean square over the motors, each as a share of its peak.
fn off(measured: &Trace, simulated: &Trace) -> f64 {
    let shares: Vec<f64> =
        differences(measured, simulated).iter().zip(&measured.motors).map(|(d, m)| d[0] / peak(&m.torque)).collect();
    (shares.iter().map(|s| s * s).sum::<f64>() / shares.len().max(1) as f64).sqrt()
}

fn peak(x: &[f64]) -> f64 {
    x.iter().fold(1e-12, |a, v| a.max(v.abs()))
}

/// The replay with each motor's constant torque on top. A load that is always there at the shaft shifts the drive's torque
/// and nothing else: with M - c for M the equation of motion is the one without it, friction included.
fn offset(mut replayed: Trace, constant: &[f64]) -> Trace {
    for (m, c) in replayed.motors.iter_mut().zip(constant) {
        m.torque.iter_mut().for_each(|t| *t += c);
    }
    replayed
}

/// The recording with one row per setpoint. A drive recorded finer than its controller hands it setpoints shows each for
/// several rows: a staircase, whose jumps the replay would take for the motion's speed and acceleration.
fn one_per_setpoint(trace: &Trace) -> Trace {
    let rows = trace.time.len();
    let changed = |i: usize| i > 0 && trace.motors.iter().any(|m| m.setpoint[i] != m.setpoint[i - 1]);
    let changes: Vec<usize> = (0..rows).filter(|i| changed(*i)).collect();
    let mut often = std::collections::BTreeMap::<usize, usize>::new();
    changes.windows(2).for_each(|w| *often.entry(w[1] - w[0]).or_default() += 1);
    let step = often.into_iter().max_by_key(|(_, count)| *count).map_or(1, |(step, _)| step);
    if step == 1 {
        return trace.clone();
    }
    // At rest nothing changes: there a row is kept every second step, which no change in between can crowd.
    let mut last = 0;
    let kept: Vec<usize> = (0..rows)
        .filter(|i| {
            let keep = *i == 0 || changed(*i) || i - last >= 2 * step;
            last = if keep { *i } else { last };
            keep
        })
        .collect();
    let of = |v: &[f64]| -> Vec<f64> { kept.iter().filter_map(|i| v.get(*i).copied()).collect() };
    Trace {
        time: of(&trace.time),
        motors: trace
            .motors
            .iter()
            .map(|m| crate::trace::MotorTrace {
                setpoint: of(&m.setpoint),
                angle: of(&m.angle),
                speed: of(&m.speed),
                torque: of(&m.torque),
            })
            .collect(),
        tool_rates: trace.tool_rates.iter().map(|[v, a]| [of(v), of(a)]).collect(),
        loads: trace.loads.iter().map(|v| of(v)).collect(),
    }
}

/// The model matched on the recording `fit` and tried on `checks` (each with its name): torque and following error of the
/// replay before and after, per recording and motor, what was corrected, and whether the cycle's torque reserve covers what
/// the model is still off by.
pub fn evaluate(
    entry: &MachineEntry,
    cfg: &Config,
    fit: &Trace,
    checks: &[(String, Trace)],
) -> Result<Matched, TraceError> {
    let count = (entry.build)(&catalog::resolve(entry, cfg)?)?.motors().len();
    for trace in std::iter::once(fit).chain(checks.iter().map(|(_, t)| t)) {
        trace.validate(count)?;
    }
    let fit = &one_per_setpoint(fit);
    let checks: Vec<(String, Trace)> = checks.iter().map(|(name, t)| (name.clone(), one_per_setpoint(t))).collect();
    let checks = &checks[..];
    for (i, (name, check)) in checks.iter().enumerate() {
        // Compare the channels actually used, independently of paths, clock origins
        // and optional controller columns. A copied run cannot validate its own fit.
        if name.trim().is_empty()
            || name == "fit"
            || check.motors == fit.motors
            || checks[..i].iter().any(|(n, t)| n == name || t.motors == check.motors)
        {
            return Err(TraceError { key: "error-measure-duplicate", detail: name.clone() });
        }
    }
    let mut cfg = catalog::resolve(entry, cfg)?;
    // The runs are driven empty; the cycle at the end has its payload again.
    let loaded = cfg.bool("effects.payload") == Ok(true);
    if loaded {
        cfg.set("effects.payload", false.into())?;
    }
    let machine = (entry.build)(&cfg)?;
    let motors: Vec<&'static str> = machine.motors().iter().map(|m| m.id).collect();
    let linear: Vec<bool> = (0..motors.len()).map(|k| machine.motor_linear(k)).collect();
    let first = replay(entry, &cfg, fit)?;
    let (mut best, mut config, mut closest) = (off(fit, &first), cfg.clone(), first.clone());
    // Friction first, then the masses the config has, then the rotors: they take what the masses cannot (a machine whose
    // links' masses are in a URDF file).
    let per_motor = |j: usize| -> Result<Vec<Value>, ConfigError> {
        let own = own_value(entry, &cfg, &motors, j)?;
        Ok(if own {
            (0..motors.len()).map(|k| Value::Motor(Some(k), j)).collect()
        } else {
            vec![Value::Motor(None, j)]
        })
    };
    // The masses the motors feel: not the base's.
    let start = cfg.f64s("start.pose")?;
    let pull: Vec<f64> = machine.axes().iter().map(|a| a.max_acc).collect();
    let felt = |key: &str| -> Result<bool, ConfigError> {
        let mut heavier = cfg.clone();
        heavier.set(key, toml::Value::Float(1.5 * cfg.f64(key)?))?;
        let (mut a, mut b) = (vec![0.0; motors.len()], vec![0.0; motors.len()]);
        machine.feedforward_torque(&start, &pull, &mut a);
        (entry.build)(&heavier)?.feedforward_torque(&start, &pull, &mut b);
        Ok(a.iter().zip(&b).any(|(a, b)| (a - b).abs() > 1e-6 * a.abs().max(b.abs())))
    };
    let mut values = per_motor(2)?;
    values.extend(per_motor(1)?);
    for key in cfg.number_keys() {
        let mass = key.ends_with("_kg") && !key.starts_with("bounds.") && cfg.f64(&key).is_ok_and(|v| v > 0.0);
        if mass && felt(&key)? {
            values.push(Value::Mass(key));
        }
    }
    values.extend(per_motor(0)?);
    // Last, so that a weight goes into the mass that has it.
    values.extend((0..motors.len()).map(Value::Constant));
    // Friction may be on the machine though the config has the shafts' switched off.
    if config.bool("effects.motor_friction") == Ok(false) {
        config.set("effects.motor_friction", true.into())?;
        closest = replay(entry, &config, fit)?;
    }
    let mut errors = vec![None; values.len()];
    let mut left = vec![0.0; motors.len()];
    // Again from the corrected model, as long as it helps: the torques are not quite linear in the values.
    let mut found = Findings::new("measure-title");
    for iteration in 0..6 {
        check_cancelled();
        let found = changes(entry, &config, &motors, &values, fit, &closest, (iteration == 0).then_some(&mut found))?;
        let mut trial = config.clone();
        let mut constant = left.clone();
        for (value, change) in values.iter().zip(&found) {
            let Some([change, _]) = change else { continue };
            if let Value::Constant(k) = value {
                constant[*k] += change;
            }
            let from = current(&config, &motors, value)?;
            with(&mut trial, &motors, value, from + change)?;
        }
        let again = offset(replay(entry, &trial, fit)?, &constant);
        let now = off(fit, &again);
        if !(now < 0.98 * best) {
            break;
        }
        (best, config, closest, left) = (now, trial, again, constant);
        for (error, change) in errors.iter_mut().zip(&found) {
            *error = change.map(|[_, e]| e).or(*error);
        }
    }
    let improved = errors.iter().any(Option::is_some);
    if !improved {
        (config, closest) = (cfg.clone(), first.clone());
    }

    let unit = |k: usize, rotary: &'static str, line: &'static str| if linear[k] { line } else { rotary };
    let mut worst = vec![[0.0f64; 2]; motors.len()];
    let mut rejected = false;
    let recordings = std::iter::once(("fit".to_string(), fit)).chain(checks.iter().map(|(n, t)| (n.clone(), t)));
    for (i, (name, measured)) in recordings.enumerate() {
        check_cancelled();
        let before = if i == 0 { first.clone() } else { replay(entry, &cfg, measured)? };
        let after = if i == 0 { closest.clone() } else { offset(replay(entry, &config, measured)?, &left) };
        let (b, a) = (differences(measured, &before), differences(measured, &after));
        for (k, id) in motors.iter().enumerate() {
            let of = format!("{name} {id}");
            let top = measured.motors[k].torque.iter().map(|v| v.abs()).fold(0., f64::max);
            if top == 0.0 {
                return Err(TraceError { key: "error-measure-zero", detail: of });
            }
            let load = unit(k, "N m", "N");
            let mut row = |f: Finding| found.rows.push(f);
            let observed = &measured.motors[k].torque;
            let predicted = &after.motors[k].torque;
            let bias = predicted.iter().zip(observed).map(|(p, y)| p - y).sum::<f64>() / observed.len() as f64;
            row(Finding::new("torque_peak", of.clone(), top, load));
            row(Finding::new("torque_rms_residual", of.clone(), a[k][0], load));
            row(Finding::new("torque_peak_residual", of.clone(), a[k][1], load));
            row(Finding::new("torque_bias", of.clone(), bias, load));
            row(Finding::new("torque_off_before", of.clone(), 100.0 * b[k][0] / top, "%"));
            // Only a recording the values were not taken from can say that the model got better; half a percent of the
            // peak is noise.
            let (had, has) = (100.0 * b[k][0] / top, 100.0 * a[k][0] / top);
            let better = if i > 0 && improved { had + 0.5 } else { f64::INFINITY };
            rejected |= !(has <= better);
            row(Finding::new("torque_off_after", of.clone(), has, "%").at_most(better.min(MOST_OFF)));
            row(Finding::new("following_off_before", of.clone(), b[k][2], unit(k, "rad", "m")));
            row(Finding::new("following_off_after", of, a[k][2], unit(k, "rad", "m")));
            if i > 0 || checks.is_empty() {
                worst[k] = [worst[k][0].max(b[k][0] / top), worst[k][1].max(a[k][0] / top)];
            }
        }
        if i == usize::from(!checks.is_empty()) {
            found.plots = plots(&name, &motors, &linear, measured, &before, &after);
        }
    }
    let (mut alike, mut far, mut pulled) = (Vec::new(), Vec::new(), Vec::new());
    for (value, error) in values.iter().zip(&errors) {
        // A value all motors share has no motor's name; its unit is that of the first.
        let at = |k: &Option<usize>| (k.map_or(String::new(), |k| motors[k].into()), k.unwrap_or(0));
        let (quantity, of, unit) = match value {
            Value::Mass(key) => ("matched_mass", key.clone(), "kg"),
            Value::Motor(k, 0) => ("matched_inertia", at(k).0, unit(at(k).1, "kg m²", "kg")),
            Value::Motor(k, 1) => ("matched_viscous_friction", at(k).0, unit(at(k).1, "N m s/rad", "N s/m")),
            Value::Motor(k, _) => ("matched_coulomb_friction", at(k).0, unit(at(k).1, "N m", "N")),
            Value::Constant(k) => ("constant_left", motors[*k].to_string(), unit(*k, "N m", "N")),
        };
        let Some(error) = error else {
            if improved && matches!(value, Value::Mass(_)) {
                alike.push(of);
            }
            continue;
        };
        let now = if let Value::Constant(k) = value { left[*k] } else { current(&config, &motors, value)? };
        found.rows.push(Finding::new(quantity, of.clone(), now, unit).with_error(*error));
        if matches!(value, Value::Constant(_)) && now.abs() > 2.0 * error {
            pulled.push(of.clone());
        }
        if !matches!(value, Value::Constant(_)) {
            let had = current(&cfg, &motors, value)?;
            let change = now - had;
            if matches!(value, Value::Mass(_) | Value::Motor(_, 0)) && change.abs() > 0.5 * had {
                far.push(of.clone());
            }
            found.rows.push(Finding::new(change_of(quantity), of, change, unit).with_error(*error));
        }
    }
    if !alike.is_empty() {
        found.note("measure-not-told-apart", alike.join(", "));
    }
    if !pulled.is_empty() && !rejected {
        found.note("measure-constant", pulled.join(", "));
    }
    if !far.is_empty() {
        found.note("measure-far", far.join(", "));
    }
    if rejected {
        config = cfg.clone();
        left.fill(0.0);
    }
    if loaded {
        config.set("effects.payload", true.into())?;
        found.note("measure-empty", "");
    }
    // Whether the cycle's reserve covers it: twice the RMS error, a design allowance without a coverage probability.
    let mut sim = Sim::new(entry, &config)?;
    if let Ok(load) = analyse_cycle_with(&mut sim, false) {
        for (k, id) in motors.iter().enumerate() {
            // The constant torque is in no config: at the cycle's hardest moment it is taken to come on top.
            let [asked, there] = load.motors[k].hardest;
            let reserve =
                100.0 * (1.0 - load.motors[k].utilisation - if asked > 0.0 { left[k].abs() / there } else { 0.0 });
            found.rows.push(
                Finding::new("torque_reserve", *id, reserve, "%").at_least(200.0 * worst[k][usize::from(!rejected)]),
            );
        }
        found.note("measure-reserve", "");
    } else {
        found.note("measure-no-reserve", "");
    }
    let said = if rejected {
        "measure-rejected"
    } else if improved {
        "measure-corrected"
    } else {
        "measure-as-it-was"
    };
    found.note(said, "");
    if checks.is_empty() {
        found.note("measure-no-check", "");
    }
    found.note("measure-limits", "");
    Ok(Matched { findings: found, config })
}

/// Per motor its torque measured, of the config and of the corrected model, thinned to what a plot shows.
fn plots(name: &str, ids: &[&str], linear: &[bool], measured: &Trace, before: &Trace, after: &Trace) -> Vec<Plot> {
    let every = measured.time.len().div_ceil(3000).max(1);
    let line = |label: &str, torque: &[f64]| {
        let points = measured.time.iter().zip(torque).step_by(every).map(|(t, v)| [*t, *v]).collect();
        (label.to_string(), points, false)
    };
    (0..ids.len())
        .map(|k| Plot {
            title: format!("{name}: {}", ids[k]),
            x_label: "t [s]".into(),
            y_label: if linear[k] { "F [N]" } else { "M [N m]" }.into(),
            series: vec![
                line("measure-line-measured", &measured.motors[k].torque),
                line("measure-line-before", &before.motors[k].torque),
                line("measure-line-after", &after.motors[k].torque),
            ],
        })
        .collect()
}

/// The files to record by: per run the tool poses over the time (`path::parse_trajectory`, `sim-cli run --trajectory`) and
/// the same as motor angles for a controller's table, the moves as a list to program by hand, and what to do.
pub fn files(machine: &dyn Machine, runs: &[Run], tr: &Translations) -> Vec<(String, Vec<u8>)> {
    let (axes, motors) = (machine.axes(), machine.motors());
    let table = |head: String, rows: &mut dyn Iterator<Item = (f64, Vec<f64>)>| -> Vec<u8> {
        let mut out = format!("time[s],{head}\n");
        for (t, values) in rows {
            let cells: Vec<String> = values.iter().map(|v| format!("{v:.9}")).collect();
            out += &format!("{t:.6},{}\n", cells.join(","));
        }
        out.into_bytes()
    };
    let mut out = Vec::new();
    let mut list = String::from("run,move,axis,unit,from,to,speed_per_s,acceleration_per_s2,rest_s\n");
    for run in runs {
        let tool: Vec<String> = axes.iter().map(|a| format!("{}[{}]", a.id, a.unit)).collect();
        out.push((format!("{}-tool.csv", run.name), table(tool.join(","), &mut run.points.iter().cloned())));
        let unit = |k: usize| if machine.motor_linear(k) { "m" } else { "rad" };
        let shafts: Vec<String> =
            motors.iter().enumerate().map(|(k, m)| format!("motor.{}[{}]", m.id, unit(k))).collect();
        let mut angles = run.points.iter().map(|(t, pose)| {
            let mut q = vec![0.0; motors.len()];
            machine.inverse(pose, &mut q);
            (*t, q)
        });
        out.push((format!("{}-motors.csv", run.name), table(shafts.join(","), &mut angles)));
        for (i, m) in run.moves.iter().enumerate() {
            let axis = &axes[m.axis];
            list += &format!(
                "{},{},{},{},{:.6},{:.6},{:.6},{:.6},{REST_S}\n",
                run.name,
                i + 1,
                axis.id,
                axis.unit,
                m.from,
                m.to,
                m.speed,
                m.acceleration
            );
        }
    }
    out.push(("moves.csv".into(), list.into_bytes()));
    let steps: Vec<String> = (1..)
        .map(|n| format!("measure-step-{n}"))
        .take_while(|key| tr.has(key))
        .enumerate()
        .map(|(i, key)| format!("{}. {}\n", i + 1, tr.tr(&key)))
        .collect();
    out.push((format!("{}.txt", tr.tr("measure-steps-file")), steps.concat().into_bytes()));
    out
}

/// What a recording is called in the findings: its file's name without folder and ending.
pub fn name_of(path: &str) -> String {
    let stem = std::path::Path::new(path).file_stem().and_then(|s| s.to_str()).unwrap_or("check");
    stem.replace([',', '"'], " ")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 0.3 m at 0.5 m/s and 2.5 m/s^2: each ramp 1.5 * 0.5 / 2.5 = 0.3 s over 0.075 m, the move 0.3 + 0.3 / 0.5 = 0.9 s.
    /// At the end of the ramp 0.075 m are gone, in the middle half; the steepest slope of the speed is 2.5 m/s^2.
    #[test]
    fn a_move_keeps_its_speed_and_acceleration() {
        let m = Move { axis: 0, from: 1.0, to: 0.7, speed: 0.5, acceleration: 2.5 };
        let (ramp, end) = m.times();
        assert!((ramp - 0.3).abs() < 1e-12 && (end - 0.9).abs() < 1e-12);
        for (t, x) in [(0.0, 1.0), (0.3, 0.925), (0.45, 0.85), (0.9, 0.7)] {
            assert!((m.at(t) - x).abs() < 1e-12, "{t}: {}", m.at(t));
        }
        let h = 1e-4;
        let steepest = (1..8999).map(|i| {
            let t = i as f64 * h;
            ((m.at(t + h) - 2.0 * m.at(t) + m.at(t - h)) / (h * h)).abs()
        });
        assert!((steepest.fold(0.0, f64::max) - 2.5).abs() < 1e-3);
    }
}
