//! Fitting a config to a measured machine, in stages: first the rigid values of each axis from a drive
//! trace (or, where the motors do not turn in proportion to the axes, of each motor: `fit_joints`), then the
//! load's resonance on the belt from a frequency sweep, or its stiffness from a move's trace
//! (`fit_move_stiffness`). Nothing here edits a config; the results say what the config would have to be. `sim-cli fit
//! --write` writes the one result that is a single key of the config (the factor on a stiffness) back, with its error
//! band as `[bounds]`; the others are lumped values of several keys.
//!
//! Every stage runs the same estimate on the measurement and on the config's own simulation of the same
//! run, and reports the two side by side. What the simple estimate gets wrong (gearbox losses that grow
//! with the torque, friction that depends on the load, a resonance that moves with the sweep's amplitude)
//! it gets wrong on both sides, so the difference between them is what the config is off by.

use crate::analysis::SweepPoint;
use crate::trace::{Trace, TraceError, replay};
use sim_core::{Config, ConfigError, Machine, MachineEntry};

/// Rows on either side of a row that are averaged with it: 11 rows in all, 11 ms in a trace from a run.
/// Long enough to average the belt's ringing and the noise, short against a ramp of the profile.
const WINDOW: usize = 5;

/// The least share of the trace's residual that the residual of (trace − replay) is taken to have (`difference_share`).
const REPEATABILITY: f64 = 1e-3;

/// The rigid values of one axis, in this order: moved mass (with rotors and pulleys counted as mass at the
/// axis), viscous friction, Coulomb friction and constant force. In N, kg, s and the axis's unit.
#[derive(Debug, Clone, PartialEq)]
pub struct AxisFit {
    /// What the estimate gives on the config's simulation of the trace's setpoints.
    pub config: [f64; 4],
    /// What it gives on the trace, and the standard error of that.
    pub fitted: [f64; 4],
    pub error: [f64; 4],
    /// How much the moved mass varies over the poses of the trace's rows that the fit takes (the config's inertia there,
    /// as `mass_spread` takes it), in the mass's unit: in `error[0]` (in quadrature), and named in the advice where it is
    /// the larger part of it.
    pub mass_spread: f64,
    /// Where the payload was picked or dropped during the trace (`fit_rigid`), rising: the time and its standard error
    /// in s, then the change of the payload's factor there (+1 for the config's payload picked, −1 for it dropped) and
    /// its standard error. With steps, `fitted` holds the values before the first.
    pub payload_steps: Vec<(f64, f64, f64, f64)>,
    /// What the friction does beyond its sliding level (`friction_details`), those the trace shows; the config's NaN
    /// where its replay does not show it.
    pub details: Vec<FrictionDetail>,
    /// The units of the four values (`fit_units`), for the axis's own unit: kg, N s/m, N, N on a linear axis.
    pub units: [&'static str; 4],
}

/// The units of an axis's four rigid values (moved mass, viscous friction, Coulomb friction, constant force) by the
/// axis's unit (`AxisInfo::unit`): those of a rotary axis ("rad") are kg m², N m s/rad, N m and N m, every other one's kg,
/// N s/m, N and N.
pub fn fit_units(axis_unit: &str) -> [&'static str; 4] {
    if axis_unit == "rad" { ["kg m²", "N m s/rad", "N m", "N m"] } else { ["kg", "N s/m", "N", "N"] }
}

impl AxisFit {
    /// What the fit says to change in the config, as translation keys with their argument: the axis named
    /// `axis` with the change of mass and constant force, and the factors on the two kinds of friction; then each
    /// payload step.
    pub fn advice(&self, axis: &str) -> Vec<(&'static str, String)> {
        let change = |q: usize| {
            format!("{axis}: {:+.3} {} ± {:.3}", self.fitted[q] - self.config[q], self.units[q], self.error[q])
        };
        let factor = |q: usize| {
            format!("{axis}: × {:.3} ± {:.3}", self.fitted[q] / self.config[q], (self.error[q] / self.config[q]).abs())
        };
        let spread = (self.mass_spread > (self.error[0].powi(2) - self.mass_spread.powi(2)).max(0.0).sqrt())
            .then(|| ("fit-mass-spread", format!("{axis}: ± {:.2e} {}", self.mass_spread, self.units[0])));
        [("fit-mass", change(0)), ("fit-viscous", factor(1)), ("fit-coulomb", factor(2)), ("fit-constant", change(3))]
            .into_iter()
            .chain(spread)
            // Viscous friction the trace does not tell from Coulomb friction (`rigid_values`) has no advice.
            .filter(|(key, _)| *key != "fit-viscous" || (self.fitted[1].is_finite() && self.config[1].is_finite()))
            .chain(self.payload_steps.iter().map(|(time, time_error, change, error)| {
                ("fit-axis-payload-step", format!("{axis}: {time:.3} s ± {time_error:.3}, {change:+.3} ± {error:.3}"))
            }))
            .collect()
    }
}

/// One row of the table `fit` gives for a trace (`sim-cli fit`, `kinematics_sim.fit`, the browser's fit): what it is
/// of, and the config's value, the fitted one and the standard error. `config` is `None` where the row has no value of
/// the config (a time); `judged` where the fitted value is compared with the config's (not a change or a time).
#[derive(Debug, Clone, PartialEq)]
pub struct FitRow {
    pub quantity: &'static str,
    pub of: String,
    pub config: Option<f64>,
    pub fitted: f64,
    pub error: f64,
    pub units: &'static str,
    pub judged: bool,
}

/// The rigid values of an axis, in the order of `AxisFit::config`.
pub const RIGID_QUANTITIES: [&str; 4] =
    ["moved_mass_kg", "viscous_friction_n_s_m", "coulomb_friction_n", "constant_force_n"];

impl AxisFit {
    /// Every row of the fit's table for `axis`, in the order the command line writes them: the four rigid values, the
    /// friction beyond its sliding level, then per payload step its time and the change of the payload's factor (a
    /// change, not a value of the config: not judged).
    pub fn rows(&self, axis: &str) -> Vec<FitRow> {
        let row = |quantity, config, fitted, error, units, judged| FitRow {
            quantity,
            of: axis.to_string(),
            config,
            fitted,
            error,
            units,
            judged,
        };
        let mut rows: Vec<FitRow> = RIGID_QUANTITIES
            .iter()
            .enumerate()
            .map(|(q, name)| row(*name, Some(self.config[q]), self.fitted[q], self.error[q], self.units[q], true))
            .collect();
        rows.extend(self.details.iter().map(|d| row(d.quantity, Some(d.config), d.fitted, d.error, "", true)));
        for (time, time_error, change, error) in &self.payload_steps {
            rows.push(row("payload_step_s", None, *time, *time_error, "s", false));
            rows.push(row("payload_factor_change", Some(0.0), *change, *error, "", false));
        }
        rows
    }
}

impl JointFit {
    /// Every row of the fit's table, in the order the command line writes them: the values, then per payload step its
    /// time (`payload` for one step, `payload 1`, `payload 2`, ... for several).
    pub fn rows(&self) -> Vec<FitRow> {
        let mut rows: Vec<FitRow> = self
            .values
            .iter()
            .map(|v| FitRow {
                quantity: v.quantity,
                of: v.of.clone(),
                config: Some(v.config),
                fitted: v.fitted,
                error: v.error,
                units: "",
                judged: true,
            })
            .collect();
        for (j, (time, error)) in self.payload_steps.iter().enumerate() {
            let of = if self.payload_steps.len() == 1 { "payload".to_string() } else { format!("payload {}", j + 1) };
            rows.push(FitRow {
                quantity: "payload_step_s",
                of,
                config: None,
                fitted: *time,
                error: *error,
                units: "s",
                judged: false,
            });
        }
        rows
    }
}

/// Per axis: the force the motors put on it and its speed, both from the trace's motor values through
/// the machine's transformation. Motor angle per axis travel turns motor torques into axis forces
/// (the same power on both sides), so the fit works per axis even where every motor moves every axis.
fn axis_view(machine: &dyn Machine, trace: &Trace) -> Vec<(Vec<f64>, Vec<f64>)> {
    let (axes, motors, h) = (machine.axes().len(), trace.motors.len(), 1e-3);
    let mut out = vec![(Vec::new(), Vec::new()); axes];
    let (mut pose, mut ahead) = (vec![0.0; axes], vec![0.0; axes]);
    let (mut base, mut shifted) = (vec![0.0; motors], vec![0.0; motors]);
    for row in 0..trace.time.len() {
        let angle: Vec<f64> = trace.motors.iter().map(|m| m.angle[row]).collect();
        let moved: Vec<f64> = trace.motors.iter().map(|m| m.angle[row] + h * m.speed[row]).collect();
        machine.forward(&angle, &mut pose);
        machine.forward(&moved, &mut ahead);
        machine.inverse(&pose, &mut base);
        for (i, (force, speed)) in out.iter_mut().enumerate() {
            speed.push((ahead[i] - pose[i]) / h);
            pose[i] += h;
            machine.inverse(&pose, &mut shifted);
            pose[i] -= h;
            force.push((0..motors).map(|k| trace.motors[k].torque[row] * (shifted[k] - base[k]) / h).sum());
        }
    }
    out
}

/// The force on `axis` per unit of each axis's acceleration at a pose: the motor torques per unit of that acceleration
/// (`Machine::feedforward_torque`, as `trace::per_axis_fit` probes them) through the transformation as `axis_view` takes
/// a force. On the axis's own acceleration its moved mass, on the others' what their motion pushes on it.
fn inertia_row(machine: &dyn Machine, pose: &[f64], axis: usize) -> Vec<f64> {
    let (n, motors, h) = (pose.len(), machine.motors().len(), 1e-3);
    let (mut rest, mut moved, mut base, mut shifted) =
        (vec![0.0; motors], vec![0.0; motors], vec![0.0; motors], vec![0.0; motors]);
    let unit = |i: usize| (0..n).map(|j| if j == i { 1.0 } else { 0.0 }).collect::<Vec<f64>>();
    let ahead: Vec<f64> = pose.iter().zip(unit(axis)).map(|(p, a)| p + h * a).collect();
    machine.inverse(pose, &mut base);
    machine.inverse(&ahead, &mut shifted);
    machine.feedforward_torque(pose, &vec![0.0; n], &mut rest);
    (0..n)
        .map(|i| {
            machine.feedforward_torque(pose, &unit(i), &mut moved);
            (0..motors).map(|k| (moved[k] - rest[k]) * (shifted[k] - base[k]) / h).sum()
        })
        .collect()
}

/// How far the inertial force on `axis` strays from one constant mass over the trace's rows that the fit takes
/// (`samples`, every tenth): per row the force the config's inertia puts on the axis at that row's pose and with every
/// axis's acceleration there (`inertia_row`, the accelerations from `travel` smoothed as `rigid_samples` smooths them),
/// less the mass that fits those forces best times the axis's acceleration, as a mass: sqrt(Σ r² / Σ a²). 0 on a machine
/// whose inertia does not change with the pose and does not couple its axes; on one the fit per axis takes although it
/// does (up to `PER_AXIS_SPREAD`: the T-shaped belt gantry's belt, the disc cam without its payload) the fitted mass is a mean over
/// the trace, and what the config's mass is to change by is known no better than this.
fn mass_spread(
    machine: &dyn Machine,
    trace: &Trace,
    travel: &[Vec<f64>],
    samples: &[Sample],
    axis: usize,
    h: usize,
) -> f64 {
    let time = &trace.time;
    let mut pose = vec![0.0; travel.len()];
    let forces: Vec<(f64, f64)> = samples
        .iter()
        .step_by(10)
        .map(|(row, x, _)| {
            machine.forward(&trace.motors.iter().map(|m| m.angle[*row]).collect::<Vec<f64>>(), &mut pose);
            let acc = |i: usize| {
                let slope = |a: usize| (travel[i][a + 1] - travel[i][a]) / (time[a + 1] - time[a]);
                triangle(&|a| 2.0 * (slope(a) - slope(a - 1)) / (time[a + 1] - time[a - 1]), h, *row)
            };
            let force = inertia_row(machine, &pose, axis)
                .iter()
                .enumerate()
                .map(|(i, m)| m * if i == axis { x[0] } else { acc(i) })
                .sum::<f64>();
            (force, x[0])
        })
        .collect();
    let squares: f64 = forces.iter().map(|(_, a)| a * a).sum();
    if squares <= 0.0 {
        return 0.0;
    }
    let mass = forces.iter().map(|(f, a)| f * a).sum::<f64>() / squares;
    (forces.iter().map(|(f, a)| (f - mass * a).powi(2)).sum::<f64>() / squares).sqrt()
}

/// Least squares of force = mass * acceleration + viscous * speed + coulomb * sign(speed) + constant + Σ the `extra`
/// columns (one value per row each, by a value of their own) on the rows where the axis moves: values and standard
/// errors, the four first. Rows slower than 5 % of the top speed are left out, because there friction is neither
/// of the two terms. Viscous friction is NaN where the speeds used hardly vary (`inflation` above `WEAK`), its share then
/// in the Coulomb value. `None` if the axis does not move both ways, since one direction alone cannot tell Coulomb friction
/// from a constant force. The columns are scaled to unit length before the normal matrix is solved, as `solve` does:
/// accelerations and ones differ by orders of magnitude.
///
/// The acceleration is the second difference of the axis's `travel` (an encoder's position is far less noisy than the speed
/// differentiated, and noise on a regressor biases its value towards zero: the mass came out 15 % low on a noisy trace),
/// and the force and every column are smoothed alike by the triangle of half-width `h` (`smoothing`, `per` rows to a
/// measurement), as `regressor` does for `fit_joints`. `basis` fixes the columns used (the trace's, for the config's
/// replay). The rows (`rigid_samples`) are best the same in trace and replay (`common`).
fn rigid_values(samples: &[Sample], per: f64, basis: Option<&[usize]>) -> Option<Solved> {
    let p = samples.first()?.1.len();
    let one_way = |sign: f64| samples.iter().filter(|(_, x, _)| x[2] == sign).count();
    if one_way(1.0).min(one_way(-1.0)) < 10 * (2 * WINDOW + 1) {
        return None;
    }
    let basis: Vec<usize> = match basis {
        // The replay has no payload steps: the trace's columns of them are left out.
        Some(b) => b.iter().copied().filter(|&j| j < p).collect(),
        None => {
            // A column that is zero on every row used (the payload's force on an axis it does not load) has no value.
            let mut basis: Vec<usize> = (0..p).filter(|&j| samples.iter().any(|(_, x, _)| x[j] != 0.0)).collect();
            // At one speed each way (a constant-speed run, measured: inflation 223) the speed is its sign times a constant,
            // and viscous against Coulomb friction is noise: viscous is left out (NaN) and the Coulomb value holds both.
            if inflation(samples, &basis, 1).is_none_or(|f| f > WEAK) {
                basis.retain(|&j| j != 1);
            }
            basis
        }
    };
    solve(samples, Some(&basis), per)
}

/// The rows of `rigid_values`, one per row where the axis moves (`steady`): the acceleration, the speed and its sign,
/// 1, then the `extra` columns, and the force, all smoothed by the triangle of half-width `h`.
fn rigid_samples(
    time: &[f64],
    force: &[f64],
    speed: &[f64],
    travel: &[f64],
    extra: &[Vec<f64>],
    h: usize,
) -> Vec<Sample> {
    let (rows, top) = (time.len(), top_speed(speed));
    let smooth = |x: &[f64], i: usize| triangle(&|r| x[r], h, i);
    let slope = |a: usize| (travel[a + 1] - travel[a]) / (time[a + 1] - time[a]);
    let second = |a: usize| 2.0 * (slope(a) - slope(a - 1)) / (time[a + 1] - time[a - 1]);
    (h + 1..rows.saturating_sub(h + 1))
        .filter_map(|i| {
            let v = steady(speed, top, h, i)?;
            let mut x = vec![triangle(&second, h, i), v, v.signum(), 1.0];
            x.extend(extra.iter().map(|column| smooth(column, i)));
            Some((i, x, smooth(force, i)))
        })
        .collect()
}

/// The samples of the trace and of the replay on the rows (keyed by `key`: the row, and in the motors' coordinates the
/// motor) that both take, in their order. A row that one takes and the other not lies at a stop or a reversal, where the
/// rigid model misses most (the smoothed friction is no longer ± its level): taken by one alone, that misfit does not
/// cancel in fitted − config. The axis's own config to 0.9 m and back with noise of 0.1 rad/s on the speed (0.04 % of
/// the top speed) came out 2 % low on viscous and 2 % high on Coulomb friction (3.7 standard errors) that way: the
/// replay's speed is exactly 0 at rest, sign +1, so it took the rows on the way out whose window reaches into the rest,
/// the trace with its noise did not.
fn common(
    trace: Vec<Sample>,
    replay: Vec<Sample>,
    key: impl Fn(&Sample) -> (usize, usize),
) -> (Vec<Sample>, Vec<Sample>) {
    let keys = |s: &[Sample]| s.iter().map(&key).collect::<std::collections::HashSet<_>>();
    let (in_trace, in_replay) = (keys(&trace), keys(&replay));
    let only = |s: Vec<Sample>, other: &std::collections::HashSet<(usize, usize)>| {
        s.into_iter().filter(|x| other.contains(&key(x))).collect::<Vec<Sample>>()
    };
    (only(trace, &in_replay), only(replay, &in_trace))
}

/// The factor that turns the standard errors of the trace's fit into those of fitted − config, the residuals of trace
/// and replay on the same rows (`common`) and the same basis. What the rigid model misses of the machine is in both alike,
/// so fitted − config does not hold it, only the noise and what else the trace has that the replay has not: their
/// variance is that of the residual of (trace − replay), Σ (r_trace − r_replay)² / (N − m · per) times `per` as in
/// `solve`, and so the factor sqrt(Σ (r_trace − r_replay)² / Σ r_trace²), as N, m and `per` are the trace's. Measured on
/// the one-axis belt drive's own config with the test noise (`the_fit_s_errors_cover_its_noise`, 80 seeds): (fitted − config) /
/// error has a standard deviation of 0.88 to 1.15 for mass, viscous and Coulomb friction (the audit found 0.40 to 0.43
/// with the trace's residual alone). Not below `REPEATABILITY` of the trace's residual, so that a replay identical to
/// its trace does not give an error of zero.
fn difference_share(trace: &[f64], replay: &[f64]) -> f64 {
    let own: f64 = trace.iter().map(|r| r * r).sum();
    let apart: f64 = trace.iter().zip(replay).map(|(t, r)| (t - r).powi(2)).sum();
    if own > 0.0 { (apart / own).sqrt().max(REPEATABILITY) } else { 1.0 }
}

/// What the friction of an axis does beyond the rigid values' sliding level (`friction_details`): its name as the CLI
/// writes it, and as in `AxisFit` the estimate on the config's replay, on the trace, and its standard error.
#[derive(Debug, Clone, PartialEq)]
pub struct FrictionDetail {
    pub quantity: &'static str,
    pub config: f64,
    pub fitted: f64,
    pub error: f64,
}

/// The quantities of `friction_details`, in its order.
pub const FRICTION_DETAILS: [&str; 3] = ["held_force_n", "breakaway_force_n", "presliding_stiffness_n_m"];

/// The mean of `x` and its standard error, the variance of a mean of n rows widened by (1 + ρ) / (1 − ρ) for the lag-one
/// correlation ρ of the rows about it (neighbouring rows of a trace are not independent), as `fit_move_stiffness` does.
fn mean_and_error(x: &[f64]) -> (f64, f64) {
    let n = x.len() as f64;
    let mean = x.iter().sum::<f64>() / n;
    let squares: f64 = x.iter().map(|v| (v - mean).powi(2)).sum();
    let rho = (x.windows(2).map(|w| (w[0] - mean) * (w[1] - mean)).sum::<f64>() / squares.max(f64::MIN_POSITIVE))
        .clamp(0.0, 0.98);
    (mean, (squares / (n - 1.0) / n * (1.0 + rho) / (1.0 - rho)).sqrt())
}

/// Friction beyond the sliding level, from one axis's force, speed and travel along the trace's rows and its rigid values
/// (`rigid_values`: mass, viscous, Coulomb, constant; NaN viscous counts 0): each `None` where the trace does not show it.
///
/// - `held_force_n`: what the axis holds at rest after its last motion, the force less the constant one on the rows of
///   the last stretch at rest (the speed within 1 % of the top speed, averaged over the window) after its first 0.1 s,
///   at least 0.1 s of them. A friction smoothed through zero holds nothing; one that sticks holds what the loops
///   wound up when the axis stopped.
/// - `breakaway_force_n`: the friction at the lowest speeds, sign(v) (F − m a − b v − constant) on the rows whose speed
///   is between 1 % and 5 % of the top speed and falls in size towards a stop or a reversal, keeping its sign across the
///   window; at least ten windows of them. Above the Coulomb value where the friction rises towards rest (stiction and
///   a Stribeck curve), at it where it does not.
/// - `presliding_stiffness_n_m`: at each reversal of the averaged speed, the travel from the turning point (the row of
///   least speed) at which the friction, the force less inertia and constant, has turned from one sliding level through
///   zero; in Dahl's law (`ShaftFriction::presliding_force`) z = g (1 − 2 exp(−σ x / g)) passes zero at x = g ln 2 / σ, so
///   σ = Coulomb ln 2 / x. The median over the reversals, its error 1.25 their spread over the root of their count,
///   as `motor_fit` does for its LuGre bristles; only with two reversals or more and an error below the value. A
///   reversal whose friction does not pass zero within 0.5 s or that crosses in its first row (faster than the trace
///   resolves) is left out. On a machine whose friction has no presliding state it reads, as a Dahl σ, how far the
///   axis travels while its friction turns: the smoothing of its Coulomb step over speed, LuGre bristles, the drive
///   train's give and the loops' lag together. Compared with the replay's by the same estimate, not a value to set.
///
/// Each mean's standard error from `mean_and_error`. A row is reported only where the trace tells it (`None` else):
/// the CLI, Python and the app list the three after an axis's rigid values where they are there.
pub fn friction_details(
    time: &[f64],
    force: &[f64],
    speed: &[f64],
    travel: &[f64],
    rigid: &[f64],
) -> [Option<(f64, f64)>; 3] {
    let (w, rows) = (WINDOW, time.len());
    if rows < 2 * w + 3 {
        return [None; 3];
    }
    let [mass, viscous, coulomb, constant] =
        [rigid[0], rigid[1], rigid[2], rigid[3]].map(|v| if v.is_nan() { 0.0 } else { v });
    let top = speed.iter().fold(0.0, |a: f64, b| a.max(b.abs()));
    let mean = |x: &[f64], i: usize| x[i - w..=i + w].iter().sum::<f64>() / (2 * w + 1) as f64;
    let inner = w..rows - w;
    let v: Vec<f64> = inner.clone().map(|i| mean(speed, i)).collect();
    let at = |i: usize| v[i - w];
    let acc = |i: usize| (speed[i + w] - speed[i - w]) / (time[i + w] - time[i - w]);
    let step = (time[rows - 1] - time[0]) / (rows - 1) as f64;
    let tenth = (0.1 / step).round() as usize;
    // The last stretch at rest after a motion.
    let held = {
        let still = |i: usize| at(i).abs() <= 0.01 * top;
        let end = inner.clone().rev().find(|&i| still(i));
        end.and_then(|end| {
            let start = (inner.start..=end).rev().take_while(|&i| still(i)).last()?;
            let moved = (inner.start..start).any(|i| !still(i));
            let rest: Vec<f64> = (start + tenth..=end).map(|i| force[i] - constant).collect();
            (moved && rest.len() >= tenth).then(|| mean_and_error(&rest))
        })
    };
    let breakaway = {
        let slow: Vec<f64> = inner
            .clone()
            .filter(|&i| {
                let s = at(i);
                (0.01 * top..0.05 * top).contains(&s.abs())
                    && acc(i) * s < 0.0
                    && speed[i - w..=i + w].iter().all(|x| x.signum() == s.signum())
            })
            .map(|i| at(i).signum() * (mean(force, i) - mass * acc(i) - viscous * at(i) - constant))
            .collect();
        (slow.len() >= 10 * (2 * w + 1)).then(|| mean_and_error(&slow))
    };
    let presliding = {
        let mut stiffness = Vec::new();
        for i in inner.start + w + 1..inner.end.saturating_sub(w) {
            let (before, after) = (at(i - 1), at(i));
            if before == 0.0 || after == 0.0 || before.signum() == after.signum() {
                continue;
            }
            let sign = after.signum();
            let turn = (i - w..i + w).min_by(|&a, &b| speed[a].abs().total_cmp(&speed[b].abs())).unwrap_or(i);
            let friction = |k: usize| sign * (force[k] - mass * acc(k) - constant);
            if friction(turn) >= 0.0 {
                continue;
            }
            let crossing = (turn..(turn + 5 * tenth).min(inner.end)).find(|&k| friction(k) >= 0.0);
            if let Some(k) = crossing.filter(|&k| k > turn + 1) {
                // Linear between the rows on either side of the crossing.
                let (f0, f1) = (friction(k - 1), friction(k));
                let x = |r: usize| (travel[r] - travel[turn]).abs();
                let distance = x(k - 1) + (x(k) - x(k - 1)) * (-f0) / (f1 - f0);
                if distance > 0.0 {
                    stiffness.push(coulomb * std::f64::consts::LN_2 / distance);
                }
            }
        }
        stiffness.sort_by(f64::total_cmp);
        let n = stiffness.len();
        // Reported where the trace tells it: two reversals at least, for an error, and that error below the value.
        (n > 1)
            .then(|| {
                let median = stiffness[n / 2];
                let spread = (stiffness.iter().map(|s| (s - median).powi(2)).sum::<f64>() / (n - 1) as f64).sqrt()
                    * 1.25
                    / (n as f64).sqrt();
                (median, spread)
            })
            .filter(|(median, spread)| spread < median)
    };
    [held, breakaway, presliding]
}

/// 1 / (1 − R²) of column `j` on the other columns of `basis`, uncentred and at unit length as `solve` takes them.
fn inflation(samples: &[Sample], basis: &[usize], j: usize) -> Option<f64> {
    let dot = |a: usize, b: usize| samples.iter().map(|(_, x, _)| x[a] * x[b]).sum::<f64>();
    let gram: Vec<Vec<f64>> =
        basis.iter().map(|&a| basis.iter().map(|&b| dot(a, b) / (dot(a, a) * dot(b, b)).sqrt()).collect()).collect();
    let k = basis.iter().position(|&c| c == j)?;
    inverse_of(&gram, &(0..basis.len()).collect::<Vec<_>>()).map(|inverse| inverse[k][k])
}

/// Stage 1: the rigid values of every axis from a trace, next to the config's. `None` for an axis the
/// trace does not move in both directions.
/// The machine has to pass `trace::per_axis_fit` (a linear transformation and an inertia that does not change with the
/// pose); others are refused with `error-trace-not-linear` and go to `fit_joints`.
///
/// A payload picked or dropped during the trace is looked for as `fit_joints` does (`payload_steps`, in the motors'
/// coordinates, against the config's replay); at each step found an axis gets a column of its own, the payload's force
/// on it (the rigid model's with less without the payload, through the transformation) from the step on, whose value
/// is the change of the payload's factor there (`AxisFit::payload_steps`). The axis's values are then those before the
/// first step, the config's those of its replay, which holds the payload all along. Links (`Machine::links`): no
/// machine the fit per axis takes reports any, the per-axis values hold them.
pub fn fit_rigid(entry: &MachineEntry, cfg: &Config, trace: &Trace) -> Result<Vec<Option<AxisFit>>, TraceError> {
    let mut machine = (entry.build)(&crate::catalog::resolve(entry, cfg)?)?;
    if !crate::trace::per_axis_fit(machine.as_ref()) {
        return Err(TraceError { key: "error-trace-not-linear", detail: String::new() });
    }
    let simulated = replay(entry, cfg, trace)?;
    let (h, per) = smoothing(&trace.time, smoothing_span(machine.as_ref(), trace));
    let steps = match (regressor(machine.as_mut(), trace, h), regressor(machine.as_mut(), &simulated, h)) {
        (Some(measured), Some(config)) => {
            let (measured, config) = common(measured, config, |s| (s.0, motor_of(&s.1, trace.motors.len())));
            payload_steps(&measured, &config, &trace.time, h, per)
        }
        _ => Vec::new(),
    };
    // The payload's torque at each motor, row by row, as a trace whose axis view is the payload's force on each axis.
    let mut payload = trace.clone();
    payload.motors.iter_mut().for_each(|m| m.torque.fill(0.0));
    if !steps.is_empty() {
        let n = trace.motors.len();
        let (mut with, mut without) = (vec![0.0; n], vec![0.0; n]);
        for i in 1..trace.time.len() - 1 {
            let t = &trace.time;
            let at = |k: usize, a: usize| trace.motors[k].angle[a];
            let angle: Vec<f64> = (0..n).map(|k| at(k, i)).collect();
            let speed: Vec<f64> = trace.motors.iter().map(|m| m.speed[i]).collect();
            let acc: Vec<f64> = (0..n)
                .map(|k| {
                    let slope = |a: usize| (at(k, a + 1) - at(k, a)) / (t[a + 1] - t[a]);
                    2.0 * (slope(i) - slope(i - 1)) / (t[i + 1] - t[i - 1])
                })
                .collect();
            machine.set_payload_attached(false);
            machine.rigid_motor_torque(&angle, &speed, &acc, &mut without);
            machine.set_payload_attached(true);
            machine.rigid_motor_torque(&angle, &speed, &acc, &mut with);
            for k in 0..n {
                payload.motors[k].torque[i] = with[k] - without[k];
            }
        }
    }
    let carried = axis_view(machine.as_ref(), &payload);
    // Each axis's travel along the rows, for the presliding (`friction_details`).
    let travels = |t: &Trace| -> Vec<Vec<f64>> {
        let mut pose = vec![0.0; machine.axes().len()];
        let mut out = vec![Vec::new(); pose.len()];
        for row in 0..t.time.len() {
            machine.forward(&t.motors.iter().map(|m| m.angle[row]).collect::<Vec<f64>>(), &mut pose);
            out.iter_mut().zip(&pose).for_each(|(o, p)| o.push(*p));
        }
        out
    };
    let (measured_travel, config_travel) = (travels(trace), travels(&simulated));
    let views = axis_view(machine.as_ref(), trace).into_iter().zip(axis_view(machine.as_ref(), &simulated));
    Ok(views
        .zip(&carried)
        .enumerate()
        .map(|(axis, ((measured, config), (force, _)))| {
            // From each step on, the payload's force on the axis.
            let columns: Vec<Vec<f64>> = steps
                .iter()
                .map(|&(step, _)| (0..trace.time.len()).map(|i| if i >= step { force[i] } else { 0.0 }).collect())
                .collect();
            let (samples, replayed) = common(
                rigid_samples(&trace.time, &measured.0, &measured.1, &measured_travel[axis], &columns, h),
                rigid_samples(&trace.time, &config.0, &config.1, &config_travel[axis], &[], h),
                |s| (s.0, 0),
            );
            let fit = rigid_values(&samples, per, None)?;
            // The replay's values on the trace's rows and basis, so that the two differ by the config alone.
            let replay_fit = rigid_values(&replayed, per, Some(&fit.basis))?;
            let share = difference_share(&fit.residuals, &replay_fit.residuals);
            let values = fit.values;
            let mut errors: Vec<f64> = fit.errors.iter().map(|e| e * share).collect();
            // The mass is the mean over the trace's poses of an inertia that may vary with them (`PER_AXIS_SPREAD`): its
            // spread there, in the mass's error.
            let mass_spread = mass_spread(machine.as_ref(), trace, &measured_travel, &samples, axis, h);
            errors[0] = errors[0].hypot(mass_spread);
            let four = |v: &[f64]| -> [f64; 4] { std::array::from_fn(|q| v[q]) };
            let own = four(&replay_fit.values);
            let fitted = friction_details(&trace.time, &measured.0, &measured.1, &measured_travel[axis], &values);
            let replayed = friction_details(&trace.time, &config.0, &config.1, &config_travel[axis], &own);
            let details = FRICTION_DETAILS
                .iter()
                .zip(fitted.iter().zip(&replayed))
                .filter_map(|(quantity, (fitted, replayed))| {
                    let (value, error) = (*fitted)?;
                    Some(FrictionDetail { quantity, config: replayed.map_or(f64::NAN, |r| r.0), fitted: value, error })
                })
                .collect();
            Some(AxisFit {
                config: own,
                fitted: four(&values),
                error: four(&errors),
                mass_spread,
                details,
                units: fit_units(machine.axes()[axis].unit),
                payload_steps: steps
                    .iter()
                    .enumerate()
                    .map(|(j, &(row, time_error))| (trace.time[row], time_error, values[4 + j], errors[4 + j]))
                    .collect(),
            })
        })
        .collect())
}

/// One value of the fit in the motors' coordinates (`fit_joints`): its name as the CLI writes it, of what (a motor's
/// id, a link's name, or `payload`), and as in `AxisFit` the config's estimate, the measured one and its standard error.
/// Per motor in N m, kg m², s and rad at the motor shaft. A base parameter: where the trace cannot tell other values
/// from this one, `combines` names them (as `quantity of`) with the factor their change enters this one's change by, so
/// that fitted less config is the change of this value plus each factor times the change of that one.
#[derive(Debug, Clone, PartialEq)]
pub struct JointValue {
    pub quantity: &'static str,
    pub of: String,
    pub config: f64,
    pub fitted: f64,
    pub error: f64,
    pub combines: Vec<(String, f64)>,
}

impl JointValue {
    /// `quantity of`, as `combines` and the advice name a value.
    pub fn name(&self) -> String {
        format!("{} {}", self.quantity, self.of)
    }
}

/// Stage 1 in the motors' coordinates (`fit_joints`).
#[derive(Debug, Clone, PartialEq)]
pub struct JointFit {
    /// The base parameters: every value the trace tells apart from the others, with what it `combines`.
    pub values: Vec<JointValue>,
    /// Pairs of `values` (their indices) whose measured estimates correlate by more than `ALIKE`: the trace cannot
    /// tell them apart, only a sum (or difference) of them is known, and each one's error band is wide for that.
    pub alike: Vec<(usize, usize)>,
    /// Values (`quantity of`) that are not reported on their own: those a base parameter combines, and those the
    /// rigid torques do not depend on at all (a link's first moment along its own joint's axis).
    pub folded: Vec<String>,
    /// Where the payload was picked or dropped during the trace, rising: each time and its standard error, in s. The
    /// payload's factor is then fitted per stretch between them: before the first (`payload_factor_before`) and from each
    /// on (`payload_factor_after`, of `payload` for one step, `payload 1`, `payload 2`, ... for several).
    pub payload_steps: Vec<(f64, f64)>,
}

/// Above this correlation of two estimates the trace does not tell them apart.
pub const ALIKE: f64 = 0.95;

/// No value's variance may be inflated by more than this by the others' (1 / (1 − R²) of its column on all the others):
/// less than a tenth of its column outside what the others explain (and no less than 1, which rounding gives where the
/// columns are exactly dependent). A column that would make one so is not fitted on
/// its own but folded into those before it (`solve`): exactly where the rigid model only knows their sum (a link
/// turning about a fixed axis adds to its motor's inertia and nothing else), nearly where the trace does not move the
/// joints that would tell them apart (an elbow held still, a link never tilted against gravity).
pub const WEAK: f64 = 100.0;

/// The payload's factor has to differ before and after a step by this many of its standard errors for the step to
/// count (`JointFit::payload_steps`), more than the trace's after less before differs from the config's replay's. Well
/// above 3, as the search tries some hundred splits and keeps the best; on the swings with the payload held (delta,
/// SCARA, arm) none was found, on the delta's pick the difference was some 70 standard errors.
pub const PAYLOAD_STEP_SIGMAS: f64 = 6.0;

/// The quantities of `fit_joints` per motor, after the factor on the payload (`payload_factor`).
pub const JOINT_QUANTITIES: [&str; 4] =
    ["added_inertia_kg_m2", "viscous_friction_nm_s_rad", "coulomb_friction_nm", "constant_torque_nm"];

/// The quantities of `fit_joints` per link of a chain (`Machine::links`), after the motors': the factor on its mass,
/// first moment and inertia together, and the change of its first moment along x, y and z of its frame, its mass and
/// its inertia about its frame kept.
pub const LINK_QUANTITIES: [&str; 4] =
    ["link_mass_factor", "link_first_moment_x_kg_m", "link_first_moment_y_kg_m", "link_first_moment_z_kg_m"];

/// The payload's factor before the first step and from each step on (`JointFit::payload_steps`), in place of
/// `payload_factor`.
pub const PAYLOAD_STEP_QUANTITIES: [&str; 2] = ["payload_factor_before", "payload_factor_after"];

impl JointFit {
    /// What the fit says to change in the config, as translation keys with their argument: the factor on the payload
    /// (or its step), per motor the changes of inertia, friction and constant torque at its shaft, per link its mass
    /// factor and first moment; then what each base parameter combines, what has no effect and the pairs that cannot
    /// be told apart.
    pub fn advice(&self) -> Vec<(&'static str, String)> {
        let factor = |v: &JointValue| format!("× {:.3} ± {:.3}", v.fitted / v.config, (v.error / v.config).abs());
        let mut out: Vec<(&'static str, String)> = Vec::new();
        // The stretches' factors lead the values, in order of time.
        let stretches: Vec<&JointValue> =
            self.values.iter().filter(|v| PAYLOAD_STEP_QUANTITIES.contains(&v.quantity)).collect();
        for (j, (time, error)) in self.payload_steps.iter().enumerate() {
            let at = |s: usize| stretches.get(s).map(|v| factor(v)).unwrap_or_default();
            out.push(("fit-payload-step", format!("{time:.3} s ± {error:.3}: {} → {}", at(j), at(j + 1))));
        }
        out.extend(self.values.iter().filter_map(|v| {
            let change = |unit: &str| format!("{}: {:+.4} {unit} ± {:.4}", v.of, v.fitted - v.config, v.error);
            Some(match v.quantity {
                "payload_factor" => ("fit-payload", factor(v)),
                "payload_factor_before" | "payload_factor_after" => return None,
                "added_inertia_kg_m2" => {
                    ("fit-joint-inertia", format!("{}: {:+.3e} kg m² ± {:.1e}", v.of, v.fitted - v.config, v.error))
                }
                "viscous_friction_nm_s_rad" => {
                    ("fit-joint-viscous", format!("{}: {:+.2e} N m s/rad ± {:.1e}", v.of, v.fitted - v.config, v.error))
                }
                "coulomb_friction_nm" => ("fit-joint-coulomb", change("N m")),
                "constant_torque_nm" => ("fit-joint-constant", change("N m")),
                "link_mass_factor" => ("fit-link-mass", format!("{}: {}", v.of, factor(v))),
                axis => ("fit-link-moment", format!("{} {}", &axis[18..19], change("kg m"))),
            })
        }));
        for v in self.values.iter().filter(|v| !v.combines.is_empty()) {
            let parts: Vec<String> = v.combines.iter().map(|(name, c)| format!("{c:+.3e} × {name}")).collect();
            out.push(("fit-combined", format!("{}: {}", v.name(), parts.join(", "))));
        }
        let combined: Vec<&String> = self.values.iter().flat_map(|v| v.combines.iter().map(|(n, _)| n)).collect();
        let no_effect: Vec<&str> = self.folded.iter().filter(|f| !combined.contains(f)).map(String::as_str).collect();
        if !no_effect.is_empty() {
            out.push(("fit-no-effect", no_effect.join(", ")));
        }
        out.extend(
            self.alike
                .iter()
                .map(|&(a, b)| ("fit-alike", format!("{} / {}", self.values[a].name(), self.values[b].name()))),
        );
        out
    }
}

/// The first moment's change the links' columns are taken over (kg m): the torques are linear in it, so the size only
/// sets the rounding.
const MOMENT_STEP: f64 = 0.01;

/// One row of the stacked regressor: the trace's row, the regressor Y and the torque the rigid model leaves over.
type Sample = (usize, Vec<f64>, f64);

/// The span over which the regressor's rows are smoothed, s: a triangle of this half-width (`smoothing`). A gear's ringing
/// above 1 / 0.04 s = 25 Hz is all but gone from it (the triangle's response is sinc², below 0.05 beyond its first zero),
/// the slow swings of an exciting trajectory pass (0.995 at 1 Hz), and as the torque and every column are smoothed alike
/// the fit holds whatever passes. Set by the six-axis arm's gears (their ringing at some 30 Hz); shorter only where a
/// trace leaves too few rows at it (`smoothing_span`).
pub const SMOOTHING_S: f64 = 0.04;

/// The shortest span (`smoothing_span`) on a machine without modes: the rigid fit's own window of 11 rows at 1 ms
/// (`WINDOW`), which averages the noise but has no ringing to take out.
pub const RIGID_SPAN_S: f64 = 0.011;

/// The span a machine's trace is smoothed over, s: `SMOOTHING_S` where every motor turns each way long enough at it
/// (`turns_both_ways`); else the longest span at which they do, in whole rows of the trace's step, but not shorter than
/// one period of the machine's lowest mode (`Machine::modes`, at the forward kinematics of the motor angles at ten rows
/// spread over the trace), where the triangle's first zero takes its ringing out. `SMOOTHING_S` where none does (or
/// where the lowest mode is below 25 Hz): the trace is then not fitted. The four-arm delta's lifts last some 60 ms and its
/// arms 2 and 4 reverse in each traverse: at 40 ms its motor 2 kept its sign forward for 198 of the 810 rows a direction
/// needs; its lowest mode, 44 Hz without the payload, allows down to 23 ms.
///
/// A machine that reports no mode at all may go down to `RIGID_SPAN_S`: the cycle of a planar two-arm picker with friction
/// feedforward from its model (15 November 2026) keeps motor 1 turning backwards for 808 of the 810 rows 40 ms needs,
/// and its fit was skipped.
pub fn smoothing_span(machine: &dyn Machine, trace: &Trace) -> f64 {
    let (n, rows, longest) = (machine.axes().len(), trace.time.len(), smoothing(&trace.time, SMOOTHING_S).0);
    if turns_both_ways_within(trace, longest) {
        return SMOOTHING_S;
    }
    let lowest = (0..10)
        .map(|k| k * rows.saturating_sub(1) / 9)
        .filter(|&r| r < rows)
        .filter_map(|r| {
            let angles: Vec<f64> = trace.motors.iter().map(|m| m.angle[r]).collect();
            let mut pose = vec![0.0; n];
            machine.forward(&angles, &mut pose);
            machine.modes(&pose).first().map(|m| m.hz).filter(|hz| hz.is_finite() && *hz > 0.0)
        })
        .fold(f64::INFINITY, f64::min);
    // A machine that reports no mode (the planar delta, rigid) has no ringing to smooth away: down to `RIGID_SPAN_S`.
    let shortest_span = if lowest.is_finite() { 1.0 / lowest } else { RIGID_SPAN_S };
    let (shortest, step) = (smoothing(&trace.time, shortest_span).0, median_step(&trace.time).unwrap_or(1.0));
    (shortest..longest).rev().find(|&h| turns_both_ways_within(trace, h)).map_or(SMOOTHING_S, |h| h as f64 * step)
}

/// A trace's step, the median of its rows' spacing; `None` for fewer than two rows.
fn median_step(time: &[f64]) -> Option<f64> {
    let mut steps: Vec<f64> = time.windows(2).map(|p| p[1] - p[0]).collect();
    steps.sort_by(f64::total_cmp);
    steps.get(steps.len() / 2).copied()
}

/// The triangle's half-width `h` in rows of a trace's step (the median) for a span in s, and how many rows of a series
/// smoothed by it count as one measurement: (Σ w)² / Σ w² for the weights w = h − |j|, |j| < h (h⁴ / (h² + 2 Σ (h −
/// j)²), about 1.5 h; for a moving average of 2w + 1 rows the same formula gives 2w + 1).
fn smoothing(time: &[f64], span: f64) -> (usize, f64) {
    let h = median_step(time).map_or(1, |step| ((span / step).round() as usize).max(1));
    let squares = (h * h) as f64 + 2.0 * (1..h).map(|j| ((h - j) * (h - j)) as f64).sum::<f64>();
    (h, (h * h) as f64 * (h * h) as f64 / squares)
}

/// The triangle (h − |j|) / h² about row i of a series, |j| < h: its weights sum to 1.
fn triangle(at: &dyn Fn(usize) -> f64, h: usize, i: usize) -> f64 {
    (1..h).map(|j| (h - j) as f64 * (at(i - j) + at(i + j))).sum::<f64>() / (h * h) as f64 + at(i) / h as f64
}

fn top_speed(speed: &[f64]) -> f64 {
    speed.iter().fold(0.0, |a: f64, b| a.max(b.abs()))
}

/// A motor's speed at row i smoothed by the triangle of half-width `h`, where that is above 5 % of its `top` speed and
/// the speed keeps its sign across the window (sign q̇ smoothed over a reversal is no longer ±1); `None` elsewhere. A
/// standing motor's sign is chance (0 counts as +, 1e-3 rad/s of creep as either): it has none below 1e-4 of the top speed.
fn steady(speed: &[f64], top: f64, h: usize, i: usize) -> Option<f64> {
    let v = triangle(&|r| speed[r], h, i);
    (v.abs() > 0.05 * top && speed[i + 1 - h..i + h].iter().all(|s| s * v.signum() > 1e-4 * top)).then_some(v)
}

/// Whether `fit_joints` can fit the machine's trace: every motor turns each way for at least ten windows' worth of rows
/// that it takes (`steady`, over the machine's `smoothing_span`), else its Coulomb friction cannot be told from a
/// constant torque.
pub fn turns_both_ways(machine: &dyn Machine, trace: &Trace) -> bool {
    turns_both_ways_within(trace, smoothing(&trace.time, smoothing_span(machine, trace)).0)
}

/// `turns_both_ways` with the triangle's half-width `h` in rows.
fn turns_both_ways_within(trace: &Trace, h: usize) -> bool {
    let rows = trace.time.len();
    trace.motors.iter().all(|m| {
        let (mut ways, top) = ([0usize; 2], top_speed(&m.speed));
        for v in (h + 1..rows.saturating_sub(h + 1)).filter_map(|i| steady(&m.speed, top, h, i)) {
            ways[usize::from(v > 0.0)] += 1;
        }
        ways[0].min(ways[1]) >= 10 * (2 * h + 1)
    })
}

/// The stacked regressor of the motor torques on the machine's rigid model, τ − τ_rigid = Y θ, in the motors' own
/// coordinates: per motor k a row
///
/// [τ_k,rigid − τ_k,rigid without payload, then per motor q̈_k, q̇_k, sign q̇_k, 1 at motor k's own place, then per
/// link (`Machine::links`) the change of τ_k,rigid with the link's inertial parameters doubled and with 0.01 kg m more
/// first moment along x, y and z, per unit],
///
/// the rigid torques from `Machine::rigid_split_torque` at each row's load motion with the rotors at their own
/// acceleration, linear in each of these. The load: each motor's angle less the twist of its train that its torque
/// holds (`Machine::twist`, zeros where the trains are rigid), a two-mass model per joint; its speed the measured one
/// less the twist's slope, its acceleration the second difference of the load's angle (an encoder's angle is far less
/// noisy than the speed differentiated, and noise on a regressor biases its value towards zero). Then the torque and
/// every column are smoothed alike along the rows by a triangle of half-width `h` (`smoothing`): the equation holds as
/// well smoothed, and what the rigid model does not have, the gears' ringing and the noise, is smoothed away. Before 14
/// November the rigid model was taken at the motors' angles, the acceleration was the second difference across ±5 rows
/// and the torque their mean: on the six-axis arm with its gears elastic a link's mass factor came out −11.8 for
/// +0.57 (smoothing alone: −9.4; with the twist: + 0.558). A motor's row only where its smoothed speed is above 5 % of its top speed and its speed keeps its sign across
/// the window (sign q̇ smoothed over a reversal is no longer ±1). A link's column that changes the stacked rigid torque
/// by less than 1e-9 of it is set to zeros: rounding, of a parameter that has no effect. `None` where a motor does not
/// turn both ways.
fn regressor(machine: &mut dyn Machine, trace: &Trace, h: usize) -> Option<Vec<Sample>> {
    let (rows, n, links) = (trace.time.len(), trace.motors.len(), machine.links().len());
    let p = 1 + 4 * n + 4 * links;
    if rows < 2 * h + 5 || !turns_both_ways_within(trace, h) {
        return None;
    }
    let t = &trace.time;
    let top: Vec<f64> = trace.motors.iter().map(|m| top_speed(&m.speed)).collect();
    // Per motor, row by row as measured: the columns, the torque the rigid model leaves over and the rigid torque.
    let mut raw = vec![vec![0.0; rows * p]; n];
    let (mut left, mut stacked) = (vec![vec![0.0; rows]; n], vec![vec![0.0; rows]; n]);
    let (mut with, mut without, mut changed) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    let steps = [
        (2.0, [0.0; 3]),
        (1.0, [MOMENT_STEP, 0.0, 0.0]),
        (1.0, [0.0, MOMENT_STEP, 0.0]),
        (1.0, [0.0, 0.0, MOMENT_STEP]),
    ];
    // The second difference of a series per motor at row a (rows 1 to rows − 2).
    let second = |x: &dyn Fn(usize) -> f64, a: usize| {
        2.0 * ((x(a + 1) - x(a)) / (t[a + 1] - t[a]) - (x(a) - x(a - 1)) / (t[a] - t[a - 1])) / (t[a + 1] - t[a - 1])
    };
    // Each motor's acceleration and the twist of its train (`Machine::twist_at`), row by row: the load is where the motor's
    // angle less the twist puts it, a two-mass model per joint whose spring's force the motor's torque tells.
    let rotor_acc: Vec<Vec<f64>> = (0..rows)
        .map(|i| {
            (0..n)
                .map(|k| if i == 0 || i == rows - 1 { 0.0 } else { second(&|a| trace.motors[k].angle[a], i) })
                .collect()
        })
        .collect();
    let twist: Vec<Vec<f64>> = (0..rows)
        .map(|i| {
            let mut out = vec![0.0; n];
            let angle: Vec<f64> = trace.motors.iter().map(|m| m.angle[i]).collect();
            let torque: Vec<f64> = trace.motors.iter().map(|m| m.torque[i]).collect();
            machine.twist_at(&angle, &torque, &rotor_acc[i], &mut out);
            out
        })
        .collect();
    let load = |k: usize, a: usize| trace.motors[k].angle[a] - twist[a][k];
    for i in 2..rows - 2 {
        let angle: Vec<f64> = (0..n).map(|k| load(k, i)).collect();
        let speed: Vec<f64> = (0..n)
            .map(|k| trace.motors[k].speed[i] - (twist[i + 1][k] - twist[i - 1][k]) / (t[i + 1] - t[i - 1]))
            .collect();
        let acc: Vec<f64> = (0..n).map(|k| second(&|a| load(k, a), i)).collect();
        machine.set_payload_attached(false);
        machine.rigid_split_torque(&angle, &speed, &acc, &rotor_acc[i], &mut without);
        machine.set_payload_attached(true);
        machine.rigid_split_torque(&angle, &speed, &acc, &rotor_acc[i], &mut with);
        for k in 0..n {
            let x = &mut raw[k][i * p..(i + 1) * p];
            x[0] = with[k] - without[k];
            x[1 + 4 * k..5 + 4 * k].copy_from_slice(&[acc[k], speed[k], speed[k].signum(), 1.0]);
            (left[k][i], stacked[k][i]) = (trace.motors[k].torque[i] - with[k], with[k]);
        }
        for l in 0..links {
            for (c, (factor, moment)) in steps.iter().enumerate() {
                machine.set_link_change(l, *factor, *moment);
                machine.rigid_split_torque(&angle, &speed, &acc, &rotor_acc[i], &mut changed);
                let size = if c == 0 { 1.0 } else { MOMENT_STEP };
                for k in 0..n {
                    raw[k][i * p + 1 + 4 * n + 4 * l + c] = (changed[k] - with[k]) / size;
                }
            }
            machine.set_link_change(l, 1.0, [0.0; 3]);
        }
    }
    let smooth = |at: &dyn Fn(usize) -> f64, i: usize| triangle(at, h, i);
    let mut samples: Vec<Sample> = Vec::new();
    // The stacked rigid torque's and each link column's change's sum of squares, for the columns of no effect.
    let (mut rigid, mut link_change) = (0.0, vec![0.0; 4 * links]);
    for i in h + 1..rows - h - 1 {
        for k in 0..n {
            if steady(&trace.motors[k].speed, top[k], h, i).is_none() {
                continue;
            }
            let x: Vec<f64> = (0..p).map(|c| smooth(&|r| raw[k][r * p + c], i)).collect();
            for (c, change) in link_change.iter_mut().enumerate() {
                let size = if c % 4 == 0 { 1.0 } else { MOMENT_STEP };
                *change += (x[1 + 4 * n + c] * size).powi(2);
            }
            rigid += smooth(&|r| stacked[k][r], i).powi(2);
            samples.push((i, x, smooth(&|r| left[k][r], i)));
        }
    }
    for (c, change) in link_change.iter().enumerate() {
        if change.sqrt() <= 1e-9 * rigid.sqrt() {
            samples.iter_mut().for_each(|(_, x, _)| x[1 + 4 * n + c] = 0.0);
        }
    }
    Some(samples)
}

/// Which of the `motors` a row of `regressor` belongs to: the one whose constant column holds its 1.
fn motor_of(x: &[f64], motors: usize) -> usize {
    (0..motors).find(|&k| x[4 + 4 * k] > 0.5).unwrap_or(0)
}

/// The regressor with the payload's column split at the trace's rows `steps`: one column for each stretch between them.
fn split(samples: &[Sample], steps: &[usize]) -> Vec<Sample> {
    samples
        .iter()
        .map(|(row, x, y)| {
            // One column per stretch between the steps (rising rows); a row in stretch s has the payload's in column s.
            let mut out = vec![0.0; steps.len() + 1];
            out[steps.partition_point(|s| s <= row)] = x[0];
            out.extend_from_slice(&x[1..]);
            (*row, out, *y)
        })
        .collect()
}

/// A least-squares fit of the stacked regressor on its base parameters.
struct Solved {
    /// Per column: the value (NaN outside the basis), its standard error, and for a column of the basis the columns it
    /// combines with their factors.
    values: Vec<f64>,
    errors: Vec<f64>,
    combines: Vec<Vec<(usize, f64)>>,
    covariance: Vec<Vec<f64>>,
    basis: Vec<usize>,
    /// What the fit leaves over, per sample in the order given.
    residuals: Vec<f64>,
}

/// Least squares on the base parameters: the columns, in their order, that the trace tells apart from those already
/// taken (each column taken where with it no value's variance inflation, the diagonal of the inverse normal matrix of
/// the columns scaled to unit length, is above `WEAK`), or the `basis` given (the trace's, for the config's replay). The payload's and the motors' columns come first, so a link's
/// parameter that the motors' own values already hold is folded into those, and the links' parameters are reported
/// only for what the motors' cannot hold. Each dropped column j is X_j = Σ X_i B_ij + r_j over the basis, B the least
/// squares projection, r_j orthogonal to every column of the basis (zero where the model only knows the sum); so its
/// value enters each base value i with the factor B_ij (`combines`) and its r_j only the residual, not the base values.
/// Standard errors as `rigid_values`, the variance widened by `per` rows to a measurement (`smoothing`). `None` where
/// the normal matrix cannot be solved.
fn solve(samples: &[Sample], basis: Option<&[usize]>, per: f64) -> Option<Solved> {
    let p = samples.first()?.1.len();
    let norm: Vec<f64> = (0..p).map(|j| samples.iter().map(|(_, x, _)| x[j] * x[j]).sum::<f64>().sqrt()).collect();
    let live: Vec<usize> = (0..p).filter(|&j| norm[j] > 0.0).collect();
    let (mut gram, mut right) = (vec![vec![0.0; p]; p], vec![0.0; p]);
    for (_, x, y) in samples {
        for &a in &live {
            let za = x[a] / norm[a];
            right[a] += za * y;
            for &b in &live {
                gram[a][b] += za * x[b] / norm[b];
            }
        }
    }
    let basis: Vec<usize> = match basis {
        Some(b) => b.to_vec(),
        None => live.iter().fold(Vec::new(), |chosen: Vec<usize>, &j| {
            let mut trial = chosen.clone();
            trial.push(j);
            let told_apart = inverse_of(&gram, &trial)
                .is_some_and(|inv| (0..trial.len()).all(|a| (1.0 - 1e-6..=WEAK).contains(&inv[a][a])));
            if told_apart { trial } else { chosen }
        }),
    };
    let m = basis.len();
    let inverse = inverse_of(&gram, &basis)?;
    let mut values = vec![f64::NAN; p];
    for (a, &j) in basis.iter().enumerate() {
        values[j] = (0..m).map(|b| inverse[a][b] * right[basis[b]]).sum::<f64>() / norm[j];
    }
    let mut combines = vec![Vec::new(); p];
    for &j in live.iter().filter(|j| !basis.contains(j)) {
        for (a, &i) in basis.iter().enumerate() {
            let scaled: f64 = (0..m).map(|b| inverse[a][b] * gram[basis[b]][j]).sum();
            // Shares below 1 % of the folded column are left out of what is reported: rounding, or next to nothing.
            if scaled.abs() > 0.01 {
                combines[i].push((j, scaled * norm[j] / norm[i]));
            }
        }
    }
    let residuals: Vec<f64> =
        samples.iter().map(|(_, x, y)| y - basis.iter().map(|&j| values[j] * x[j]).sum::<f64>()).collect();
    let residual: f64 = residuals.iter().map(|r| r * r).sum();
    // Neighbouring rows share most of their smoothing, so only every `per`th row counts as a measurement; and each value
    // fitted takes `per` rows' worth of the residual's freedom, not one (the columns vary slowly against the smoothing):
    // with N − m the axis's own config with the test noise gave (fitted − config) / error a standard deviation of 1.22.
    let variance = residual / (samples.len() as f64 - m as f64 * per).max(1.0) * per;
    let mut covariance = vec![vec![f64::NAN; p]; p];
    for (a, &i) in basis.iter().enumerate() {
        for (b, &j) in basis.iter().enumerate() {
            covariance[i][j] = variance * inverse[a][b] / (norm[i] * norm[j]);
        }
    }
    let errors = (0..p).map(|j| covariance[j][j].sqrt()).collect();
    Some(Solved { values, errors, combines, covariance, basis, residuals })
}

/// The standard errors of the values a fit on `samples` (`solve`) gives on the columns `basis`, from the residual `e`
/// per sample taken row by row (White 1980: Σ (A'A)⁻¹ a_i e_i² a_i' (A'A)⁻¹, widened by `per` and the freedom as
/// `solve` widens its variance), indexed by column as `Solved::errors`; NaN outside the basis. Where the residual sits
/// in a few rows of high leverage, it is larger than the residual's mean square over all rows gives.
fn row_errors(samples: &[Sample], basis: &[usize], e: &[f64], per: f64) -> Vec<f64> {
    let p = samples.first().map_or(0, |s| s.1.len());
    let m = basis.len();
    let norm: Vec<f64> = (0..p).map(|j| samples.iter().map(|(_, x, _)| x[j] * x[j]).sum::<f64>().sqrt()).collect();
    let mut gram = vec![vec![0.0; p]; p];
    for (_, x, _) in samples {
        for &a in basis {
            for &b in basis {
                gram[a][b] += x[a] / norm[a] * x[b] / norm[b];
            }
        }
    }
    let mut errors = vec![f64::NAN; p];
    let Some(inverse) = inverse_of(&gram, basis) else { return errors };
    let mut sum = vec![0.0; m];
    for ((_, x, _), e) in samples.iter().zip(e) {
        let z: Vec<f64> = basis.iter().map(|&j| x[j] / norm[j]).collect();
        for (a, s) in sum.iter_mut().enumerate() {
            *s += (e * (0..m).map(|b| inverse[a][b] * z[b]).sum::<f64>()).powi(2);
        }
    }
    let freedom = samples.len() as f64 / (samples.len() as f64 - m as f64 * per).max(1.0);
    for (a, &j) in basis.iter().enumerate() {
        errors[j] = (sum[a] * per * freedom).sqrt() / norm[j];
    }
    errors
}

/// The inverse of the normal matrix `gram` on the columns `of`; `None` where it has none.
pub(crate) fn inverse_of(gram: &[Vec<f64>], of: &[usize]) -> Option<Vec<Vec<f64>>> {
    let m = of.len();
    let normal: Vec<f64> = of.iter().flat_map(|&a| of.iter().map(move |&b| gram[a][b])).collect();
    let unit = |a: usize| (0..m).map(|b| if a == b { 1.0 } else { 0.0 }).collect::<Vec<f64>>();
    (0..m).map(|a| crate::chain::solve(&normal, &unit(a))).collect()
}

/// Where in the stretch `within` (rows, the ends kept out) the payload's column `column` of the regressor is best split
/// in two: the column split at every row in turn, on the base parameters `basis` of the fit with the steps found so far
/// (the column one of them), and the row whose split leaves the least sum of squares; every `coarse`th row, then every
/// row about the best (`coarse` = 2h + 1 of `smoothing`). Its standard error is how far from it the sum of squares stays
/// within one variance (as `solve` takes it, `per` rows to a measurement) of its least. In: the regressor split at the
/// steps so far, its basis, the column, the stretch, the trace's times; out: the row and the time's error.
///
/// A sum of squares per split from running sums along the rows: only the split column changes with the split, and it
/// is zero outside its stretch.
#[allow(clippy::too_many_arguments)]
fn best_split(
    samples: &[Sample],
    basis: &[usize],
    column: usize,
    within: std::ops::Range<usize>,
    time: &[f64],
    coarse: usize,
    per: f64,
) -> Option<(usize, f64)> {
    let at = basis.iter().position(|&j| j == column)?;
    let (m, rows) = (basis.len(), time.len());
    let norm: Vec<f64> =
        basis.iter().map(|&j| samples.iter().map(|(_, x, _)| x[j] * x[j]).sum::<f64>().sqrt()).collect();
    let (mut gram, mut right, mut yy) = (vec![0.0; m * m], vec![0.0; m], 0.0);
    // Per row of the trace: the split column's products with every column and with the torque, summed up to it.
    let mut running = vec![vec![0.0; m + 1]; rows + 1];
    let mut by_row = vec![vec![0.0; m + 1]; rows];
    for (row, x, y) in samples {
        let z: Vec<f64> = basis.iter().zip(&norm).map(|(&j, n)| x[j] / n).collect();
        for a in 0..m {
            right[a] += z[a] * y;
            for b in 0..m {
                gram[a * m + b] += z[a] * z[b];
            }
            by_row[*row][a] += z[at] * z[a];
        }
        by_row[*row][m] += z[at] * y;
        yy += y * y;
    }
    for row in 0..rows {
        running[row + 1] = (0..=m).map(|c| running[row][c] + by_row[row][c]).collect();
    }
    let others: Vec<usize> = (0..m).filter(|&a| a != at).collect();
    // The sum of squares left with the split before `row`: the column before, after, then the basis's others.
    let left = |row: usize| -> Option<f64> {
        let s = &running[row];
        let k = m + 1;
        let (mut normal, mut rhs) = (vec![0.0; k * k], vec![0.0; k]);
        normal[0] = s[at];
        normal[k + 1] = gram[at * m + at] - s[at];
        rhs[0] = s[m];
        rhs[1] = right[at] - s[m];
        for (o, &a) in others.iter().enumerate() {
            let r = o + 2;
            normal[r] = s[a];
            normal[r * k] = s[a];
            normal[k + r] = gram[at * m + a] - s[a];
            normal[r * k + 1] = gram[at * m + a] - s[a];
            rhs[r] = right[a];
            for (o2, &b) in others.iter().enumerate() {
                normal[r * k + o2 + 2] = gram[a * m + b];
            }
        }
        let theta = crate::chain::solve(&normal, &rhs)?;
        Some(yy - theta.iter().zip(&rhs).map(|(t, r)| t * r).sum::<f64>())
    };
    let (from, to) = (within.start, within.end);
    let best_of = |rows: &mut dyn Iterator<Item = usize>| {
        rows.filter_map(|r| left(r).map(|s| (r, s))).min_by(|a, b| a.1.total_cmp(&b.1))
    };
    let (rough, _) = best_of(&mut (from..to).step_by(coarse))?;
    let near = rough.saturating_sub(coarse).max(from)..(rough + coarse).min(to);
    let (row, least) = best_of(&mut near.clone())?;
    let variance = least / (samples.len() - m - 1) as f64 * per;
    let spread = near
        .filter(|&r| left(r).is_some_and(|s| s - least <= variance))
        .map(|r| (time[r] - time[row]).abs())
        .fold(0.0, f64::max);
    Some((row, spread.max(time[row] - time[row - 1])))
}

/// At most this many payload steps are looked for in one trace.
pub const MAX_PAYLOAD_STEPS: usize = 8;

/// Where the payload was picked or dropped during the trace, as rows with the time's standard error, rising. One step
/// at a time: in each stretch between the steps found so far (a tenth of the trace kept from its ends and from every
/// step) the best split (`best_split`); the regressor split there is fitted on the trace and, on that basis, on the
/// config's replay (which holds the payload all along), and the split counts where the factor's change across it on the
/// trace less that on the replay is more than `PAYLOAD_STEP_SIGMAS` of its standard error. Of the stretches' splits that
/// count, the one with the most standard errors is taken, then the search goes on, up to `MAX_PAYLOAD_STEPS`.
fn payload_steps(measured: &[Sample], config: &[Sample], time: &[f64], h: usize, per: f64) -> Vec<(usize, f64)> {
    let (rows, margin) = (time.len(), time.len() / 10);
    let mut steps: Vec<(usize, f64)> = Vec::new();
    // The stretches' columns all fitted on their own, ahead of every other.
    let leading = |fit: &Solved, stretches: usize| {
        fit.basis.len() >= stretches && (0..stretches).eq(fit.basis[..stretches].iter().copied())
    };
    while steps.len() < MAX_PAYLOAD_STEPS {
        let at: Vec<usize> = steps.iter().map(|s| s.0).collect();
        let current = split(measured, &at);
        let Some(fit) = solve(&current, None, per).filter(|f| leading(f, at.len() + 1)) else { break };
        let ends: Vec<usize> = std::iter::once(0).chain(at.iter().copied()).chain(std::iter::once(rows)).collect();
        let mut best: Option<(f64, usize, f64)> = None;
        for (stretch, pair) in ends.windows(2).enumerate() {
            let within = pair[0] + margin..pair[1].saturating_sub(margin);
            if within.is_empty() {
                continue;
            }
            let Some((row, error)) = best_split(&current, &fit.basis, stretch, within, time, 2 * h + 1, per) else {
                continue;
            };
            let mut trial = at.clone();
            trial.insert(stretch, row);
            let Some(split_fit) = solve(&split(measured, &trial), None, per).filter(|f| leading(f, trial.len() + 1))
            else {
                continue;
            };
            let Some(own) = solve(&split(config, &trial), Some(&split_fit.basis), per) else { continue };
            let (a, b, c) = (stretch, stretch + 1, &split_fit.covariance);
            let sigma = (c[a][a] + c[b][b] - 2.0 * c[a][b]).sqrt();
            let change = (split_fit.values[b] - split_fit.values[a]) - (own.values[b] - own.values[a]);
            let sigmas = change.abs() / sigma;
            if sigmas > PAYLOAD_STEP_SIGMAS && best.is_none_or(|(most, ..)| sigmas > most) {
                best = Some((sigmas, row, error));
            }
        }
        let Some((_, row, error)) = best else { break };
        steps.push((row, error));
        steps.sort_by_key(|s| s.0);
    }
    steps
}

/// Stage 1 in the motors' own coordinates, for every machine, and the only one for a machine whose motors do not turn
/// in proportion to its axes (the delta's arms, a SCARA, an arm): the motor torques regressed on the machine's own
/// rigid model (`regressor`), on the trace and on the config's replay of it, on the trace's base parameters (`solve`).
/// For the config the payload's factor and each link's come out near 1 and the added inertias and first moments near
/// 0, friction and constant torque as the config has them at the motor shaft, gearbox losses and all, so that the
/// difference is what the config is off by. `None` where a motor does not turn both ways in the trace.
///
/// Each motor's added inertia stands for what its rotor and its link add about the joint alone; a link's mass factor
/// and first moments are reported where they act otherwise (on other joints, against gravity, with the pose), else
/// folded into the motors' values (`JointValue::combines`). What else it cannot tell apart depends on the moves and is
/// folded or listed in `alike`; a trace that swings every axis over much of its range at several frequencies
/// (docs/measurement-procedure.md) leaves none of the motors'. Elastic gears (`effects.joint_elasticity`): their
/// ringing is smoothed out of the torque and of the rigid model alike (`regressor`, `SMOOTHING_S`); the slow twist
/// under the load is left out (on the six-axis arm 1.5 mrad of a joint's angle under 100 N m), a shortcut that holds
/// while the swings stay well below the gears' resonance.
///
/// Payloads picked or dropped during the trace (no gripper column in a trace, so from its torques: `payload_steps`)
/// are fitted per stretch between the steps: `payload_factor_before` up to the first step, `payload_factor_after` from
/// each step on (of `payload` for one step, `payload 1`, `payload 2`, ... for several). The config's replay keeps its
/// payload and is fitted with the same split; a step counts where the trace's change of the factor across it differs
/// from the replay's by more than `PAYLOAD_STEP_SIGMAS` standard errors, so that what the rigid model misses of the
/// machine over the trace, the same in both, is not taken for one.
///
/// A factor on the rest of the rigid model (arms, platform, rotors) is not fitted: on the delta it correlated by more
/// than 0.95 with the motors' added inertias and constant torques together (gravity is nearly constant over a trace,
/// and each arm's inertia sits on its own motor), so it made all of them unknown.
pub fn fit_joints(entry: &MachineEntry, cfg: &Config, trace: &Trace) -> Result<Option<JointFit>, TraceError> {
    let simulated = replay(entry, cfg, trace)?;
    let mut machine = (entry.build)(&crate::catalog::resolve(entry, cfg)?)?;
    let ids: Vec<String> = machine.motors().iter().map(|m| m.id.to_string()).collect();
    let links = machine.links();
    let (h, per) = smoothing(&trace.time, smoothing_span(machine.as_ref(), trace));
    let (Some(measured), Some(config)) =
        (regressor(machine.as_mut(), trace, h), regressor(machine.as_mut(), &simulated, h))
    else {
        return Ok(None);
    };
    // Trace and replay on the same rows of each motor (`common`).
    let (measured, config) = common(measured, config, |s| (s.0, motor_of(&s.1, ids.len())));
    let steps = payload_steps(&measured, &config, &trace.time, h, per);
    let at: Vec<usize> = steps.iter().map(|s| s.0).collect();
    let Some(fitted) = solve(&split(&measured, &at), None, per) else { return Ok(None) };
    let Some(replayed) = solve(&split(&config, &at), Some(&fitted.basis), per) else { return Ok(None) };
    // The standard errors are those of fitted less config (`difference_share`), not the trace's alone, whose residual
    // holds what the rigid model misses of the machine in both; and at least those of the same difference taken row by
    // row (`row_errors`): on the cable-driven platforms, whose gearbox mesh friction sticks at rest, a replay breaks away a row
    // before or after its trace at a move's start (0.03 N m for a row), which the mean square over all rows spread thin:
    // their own traces missed the config by 4.0 (planar) and 5.8 (spatial) standard errors, 0.89 and 0.85 with it.
    let share = difference_share(&fitted.residuals, &replayed.residuals);
    let apart: Vec<f64> = fitted.residuals.iter().zip(&replayed.residuals).map(|(t, r)| t - r).collect();
    let by_row = row_errors(&split(&measured, &at), &fitted.basis, &apart, per);
    let payload: Vec<(&'static str, String)> = match steps.len() {
        0 => vec![("payload_factor", "payload".to_string())],
        1 => PAYLOAD_STEP_QUANTITIES.iter().map(|q| (*q, "payload".to_string())).collect(),
        many => std::iter::once((PAYLOAD_STEP_QUANTITIES[0], "payload".to_string()))
            .chain((1..=many).map(|j| (PAYLOAD_STEP_QUANTITIES[1], format!("payload {j}"))))
            .collect(),
    };
    let factors = payload.len();
    let names: Vec<(&'static str, String)> = payload
        .into_iter()
        .chain(ids.iter().flat_map(|id| JOINT_QUANTITIES.map(|q| (q, id.clone()))))
        .chain(links.iter().flat_map(|l| LINK_QUANTITIES.map(|q| (q, l.clone()))))
        .collect();
    // Factors are fitted as a change, as the rest; the config's own counts 1.
    let shift = |j: usize| if j < factors || names[j].0 == "link_mass_factor" { 1.0 } else { 0.0 };
    let label = |j: usize| format!("{} {}", names[j].0, names[j].1);
    let values: Vec<JointValue> = fitted
        .basis
        .iter()
        .map(|&j| JointValue {
            quantity: names[j].0,
            of: names[j].1.clone(),
            config: replayed.values[j] + shift(j),
            fitted: fitted.values[j] + shift(j),
            error: (fitted.errors[j] * share).max(by_row[j]),
            combines: fitted.combines[j].iter().map(|&(i, c)| (label(i), c)).collect(),
        })
        .collect();
    let mut alike = Vec::new();
    let c = &fitted.covariance;
    for (a, &i) in fitted.basis.iter().enumerate() {
        for (b, &j) in fitted.basis.iter().enumerate().skip(a + 1) {
            if (c[i][j] / (c[i][i] * c[j][j]).sqrt()).abs() > ALIKE {
                alike.push((a, b));
            }
        }
    }
    let folded = (0..names.len()).filter(|j| !fitted.basis.contains(j)).map(label).collect();
    let payload_steps = steps.iter().map(|&(row, error)| (trace.time[row], error)).collect();
    Ok(Some(JointFit { values, alike, folded, payload_steps }))
}

// The load swinging on the belt against the motor, read from a frequency sweep.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Resonance {
    pub frequency: f64,
    /// Damping ratio from the width of the dip. Friction and the gearbox widen it too, so this is not
    /// the belt's damping alone.
    pub damping: f64,
    /// Half the distance between the sweep's points at the dip: the frequency is not known better.
    pub frequency_error: f64,
}

/// Stage 2: the resonance of the load on the belt, from a frequency sweep of motor torque to motor speed
/// (`frequency_sweep`, or a drive's measurement of the mechanical system). Where the load resonates the
/// motor hardly moves, which shows as a dip. Its frequency squared is stiffness over load mass, so with
/// the masses right, measured over config frequency, squared, is the factor the stiffness is off by.
///
/// The dip is not read off a move's trace: the closed loops and friction damp the ringing, and the belt's stiffness
/// changes along the way; `fit_move_stiffness` replays such a trace instead. A sweep that does not have the dip and
/// both its flanks gives `None`.
///
/// A machine with more than one spring shows more than one dip (the first default machine has three,
/// near 22, 62 and 107 Hz); this is the lowest in frequency, the load swinging on the whole drive train, so that the config's
/// sweep and the measured one are compared at the same dip. The points may come in any order.
pub fn resonance(sweep: &[SweepPoint]) -> Option<Resonance> {
    dips(sweep, std::f64::consts::SQRT_2).into_iter().next()
}

/// How far the response has to rise on both sides of a faint dip, in gain (1.5 dB): one that a stiffness may put a mode on
/// (`fit_sweep`), not one that is read.
const FAINT: f64 = 1.189;

/// Every dip of a sweep with both its flanks (as `resonance` reads one, where the response has risen by the factor `rise`),
/// rising in frequency.
fn dips(sweep: &[SweepPoint], rise: f64) -> Vec<Resonance> {
    let mut sweep = sweep.to_vec();
    sweep.sort_by(|a, b| a.frequency.total_cmp(&b.frequency));
    // Gain times frequency is level for a pure inertia, so the dip is not hidden in the 1 / f slope.
    let level: Vec<f64> = sweep.iter().map(|p| p.gain * p.frequency).collect();
    // The flanks, where the response has twice the power of the lowest point (`rise` √2), are steep: noise moves
    // them little, where it can move the lowest point by a whole step.
    let flanks = |lowest: usize| {
        let limit = level[lowest] * rise;
        let below = (0..lowest).rev().find(|&i| level[i] > limit)?;
        let above = (lowest + 1..level.len()).find(|&i| level[i] > limit)?;
        // Not a dip of its own where a deeper point lies between its flanks.
        level[below..=above].iter().all(|&l| l >= level[lowest]).then_some((limit, below, above))
    };
    let mut out: Vec<Resonance> = Vec::new();
    let mut last = None;
    for (limit, below, above) in (0..level.len()).filter_map(flanks) {
        // Two equal lowest points of one dip give it once.
        if last == Some((below, above)) {
            continue;
        }
        last = Some((below, above));
        let crossing = |outside: usize, inside: usize| {
            let share = (limit - level[inside]) / (level[outside] - level[inside]);
            sweep[inside].frequency + share * (sweep[outside].frequency - sweep[inside].frequency)
        };
        let (low, high) = (crossing(below, below + 1), crossing(above, above - 1));
        let frequency = (low * high).sqrt();
        let step = (sweep[below + 1].frequency - sweep[below].frequency)
            .max(sweep[above].frequency - sweep[above - 1].frequency);
        out.push(Resonance { frequency, damping: (high - low) / (2.0 * frequency), frequency_error: 0.5 * step });
    }
    out
}

/// A frequency response as `sim-cli sweep` writes it: the columns `frequency_hz` and `gain_rad_s_per_nm`. A
/// phase is not read; the fit does not use it. A frequency that is not finite and above zero is refused, as `sweep` refuses
/// it: before, a file with 0 Hz in it got past to the fit, and was refused only when it had a dip.
pub fn parse_sweep(text: &str) -> Result<Vec<SweepPoint>, TraceError> {
    let table = crate::trace::columns(text, &["frequency_hz".to_string(), "gain_rad_s_per_nm".to_string()])?;
    crate::analysis::check_frequencies(&table[0])?;
    Ok(table[0]
        .iter()
        .zip(&table[1])
        .map(|(&frequency, &gain)| SweepPoint { frequency, gain, phase_deg: 0.0 })
        .collect())
}

/// Stage 2 done: the resonance of the config's own sweep and that of the measured one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepFit {
    pub config: Resonance,
    pub fitted: Resonance,
    /// The factor on the belt's stiffness at which the config's dip lies at the measured frequency (`fit_sweep`).
    pub factor: f64,
    /// d ln f / d ln k of the dip there: 1/2 for a mode the belt carries alone, less for one it shares.
    pub exponent: f64,
}

impl SweepFit {
    /// The factor the belt stiffness is off by, and its standard error: the measured frequency's, carried through
    /// f ~ k^exponent, factor x (error / f) / exponent (with the pure belt's 1/2: twice the frequency's relative error).
    pub fn stiffness(&self) -> (f64, f64) {
        (self.factor, self.factor * self.fitted.frequency_error / self.fitted.frequency / self.exponent)
    }

    /// What to change in the config, as a translation key with its argument.
    pub fn advice(&self) -> (&'static str, String) {
        let (factor, error) = self.stiffness();
        ("fit-stiffness", format!("× {factor:.3} ± {error:.3}"))
    }
}

/// Stage 2 on a measured sweep, taken on `motor` with a torque `amplitude`: a dip of the measured sweep, and of the
/// config's own sweep the dip of the same mode. The config's sweep has the measured frequencies and,
/// at the step of each end, more beyond them up to a factor of √2: its dip of the same mode may lie near an end, where
/// the range misses one of its flanks. `None` too where the config with another stiffness, from a quarter to four times its
/// own, is nearer to the measured curve than with the found one (T-shaped belt gantry, belt 2.5 times as stiff, 50 to 130 Hz: its dip, 123 Hz, lacks a flank, and 73.5 Hz, another
/// mode's, read × 0.839 ± 0.021 until 27 December 2026). Before, the config's lowest dip with both flanks was taken: on the T-shaped belt gantry with
/// its belt at 0.8 of the stiffness, swept from 50 to 130 Hz, its dip at 55 Hz missed its lower flank by 0.1 of 726,
/// and the next one, at 94 Hz, was set against the measured 61.5 Hz (factor 0.42 for 1.25). `None` where the measured
/// sweep shows no dip with both flanks, or the config's none at all.
///
/// Which dip is the measured mode is told by how the config's dips move with the stiffness, not by being the nearest (that
/// holds only while the stiffness is off by less than the ratio of neighbouring dips' frequencies, 61.5 and 103 Hz on the
/// T-shaped belt gantry: a factor of 1.3 either way). The config is swept a second time with `BELT_STIFFNESS_KEY` raised
/// by `STIFFNESS_PROBE`, and each dip matched to the nearest dip of that sweep gives its exponent s in f ~ k^s: 1/2 for a
/// mode the belt carries alone, less for one it shares, 0 for one it does not carry. Each dip with s of at least 1/4 is
/// tried as each of the measured sweep's dips: the stiffness that puts it there moves every dip by its own exponent, and the
/// pair is taken whose moved dips meet the measured sweep's dips best (the sum of the log distances, each measured dip to
/// the nearest moved one and each moved one inside the measured range to the nearest measured one, faint ones (`FAINT`)
/// too; of equal sums the nearer). (Without the faint ones a belt half as stiff read × 0.204 ± 0.009 there, 25 December 2026:
/// its second mode's dip, 70 Hz, rises by only 1.33 to the peak below it, and so spoke against the right pair.) Before, the measured sweep's lowest dip was the one: on the T-shaped belt gantry swept from 5 to 500 Hz that is
/// a 22 Hz mode the belt hardly moves, and it was set against the config's 60 Hz belt mode (× 0.103 for 1). With no
/// such dip, or no key `BELT_STIFFNESS_KEY` in the config, the nearest dip of all. The cost is a second sweep of the
/// config, up to four of the secant and ten of a third of the points. On the T-shaped belt gantry swept from 30 to 200 Hz this takes the 60 Hz dip for a belt from half to 2.5
/// times as stiff (`sweep.rs`); the nearest dip took the 102 Hz one beyond 1.8 times. The factor (`SweepFit::factor`) is
/// then the one at which the config's dip lies at the measured frequency, found by sweeping the config at it (a secant,
/// `SECANT_STEPS` sweeps at most); without the key, the pure belt law (f_measured / f_config)^2.
pub fn fit_sweep(
    entry: &MachineEntry,
    cfg: &Config,
    motor: usize,
    measured: &[SweepPoint],
    amplitude: f64,
) -> Result<Option<SweepFit>, ConfigError> {
    let rise = std::f64::consts::SQRT_2;
    let (measured_dips, faint) = (dips(measured, rise), dips(measured, FAINT));
    let Some(&lowest) = measured_dips.first() else { return Ok(None) };
    let mut frequencies: Vec<f64> = measured.iter().map(|p| p.frequency).collect();
    frequencies.sort_by(f64::total_cmp);
    let n = frequencies.len();
    let mut wider = frequencies.clone();
    if n >= 2 {
        let (low, high) = (frequencies[0], frequencies[n - 1]);
        let (down, up) = (frequencies[1] / low, high / frequencies[n - 2]);
        let mut f = low / down;
        while down > 1.001 && f >= low / std::f64::consts::SQRT_2 {
            wider.push(f);
            f /= down;
        }
        let mut f = high * up;
        while up > 1.001 && f <= high * std::f64::consts::SQRT_2 {
            wider.push(f);
            f *= up;
        }
    }
    let config_sweep = crate::analysis::frequency_sweep(entry, cfg, motor, &wider, amplitude)?;
    let apart = |r: &Resonance, m: &Resonance| (r.frequency / m.frequency).ln().abs();
    let all = dips(&config_sweep, rise);
    let nearest = || all.iter().copied().min_by(|a, b| apart(a, &lowest).total_cmp(&apart(b, &lowest)));
    let belt_law = |config: Resonance| SweepFit {
        config,
        fitted: lowest,
        factor: (lowest.frequency / config.frequency).powi(2),
        exponent: 0.5,
    };
    let Ok(base) = cfg.f64(BELT_STIFFNESS_KEY) else {
        return Ok(nearest().map(belt_law));
    };
    let mut stiffer = cfg.clone();
    stiffer.set_text(&format!("{BELT_STIFFNESS_KEY} = {:?}", base * STIFFNESS_PROBE))?;
    let probe = dips(&crate::analysis::frequency_sweep(entry, &stiffer, motor, &wider, amplitude)?, rise);
    // Each dip's exponent s of f ~ k^s: by how far the probe's dip of the same mode (the nearest, taken only within a
    // factor 1.2) lies from it; 0 where the probe has none there.
    let exponent = |r: &Resonance| {
        probe
            .iter()
            .map(|q| (q.frequency / r.frequency).ln())
            .filter(|m| m.abs() < 1.2f64.ln())
            .min_by(|a, b| a.abs().total_cmp(&b.abs()))
            .map_or(0.0, |moved| moved / STIFFNESS_PROBE.ln())
    };
    let modes: Vec<(Resonance, f64)> = all.iter().map(|r| (*r, exponent(r))).collect();
    let (low, high) = (frequencies[0], frequencies[n - 1]);
    let log_gap =
        |f: f64, set: &mut dyn Iterator<Item = f64>| set.map(|g| (f / g).ln().abs()).fold(f64::INFINITY, f64::min);
    // The config's dips moved to the stiffness at which dip `i` is the measured dip `j`, against the measured dips both
    // ways (each measured dip to the nearest moved one, each moved one inside the measured range to the nearest measured).
    let mismatch = |(i, j): (usize, usize)| {
        let (r, s) = modes[i];
        let k_log = (measured_dips[j].frequency / r.frequency).ln() / s;
        let moved: Vec<f64> = modes.iter().map(|(q, t)| q.frequency * (t * k_log).exp()).collect();
        let to_moved: f64 = measured_dips.iter().map(|m| log_gap(m.frequency, &mut moved.iter().copied())).sum();
        let to_measured: f64 = moved
            .iter()
            .filter(|f| (low..=high).contains(*f))
            .map(|f| log_gap(*f, &mut faint.iter().map(|m| m.frequency)))
            .sum();
        to_moved + to_measured
    };
    // Each mode the belt carries against each measured dip: the measured sweep's lowest dip may be a mode the belt does
    // not carry (a frame's), which no stiffness moves the config's belt mode to.
    let candidates: Vec<(usize, usize)> = (0..modes.len())
        .filter(|&i| modes[i].1 >= 0.25)
        .flat_map(|i| (0..measured_dips.len()).map(move |j| (i, j)))
        .collect();
    let gap = |(i, j): (usize, usize)| apart(&modes[i].0, &measured_dips[j]);
    let best =
        candidates.into_iter().min_by(|&a, &b| mismatch(a).total_cmp(&mismatch(b)).then(gap(a).total_cmp(&gap(b))));
    let Some((i, j)) = best else { return Ok(nearest().map(belt_law)) };
    let fitted = measured_dips[j];
    // The factor at which the config's dip is the measured one, by sweeping the config at it: a secant on ln f over
    // ln k from the config's own and the probe's dip, each step a sweep at the factor the last two give, its dip the
    // one nearest where the secant puts it (within a factor 1.2). A mode the belt shares does not move as sqrt(k)
    // (k^0.37 to k^0.45 on the T-shaped belt gantry), so the exponent the probe measures at 1.1 does not hold at 2.5.
    let (config, s) = modes[i];
    let target = fitted.frequency.ln();
    let mut points =
        vec![(0.0, config.frequency.ln()), (STIFFNESS_PROBE.ln(), config.frequency.ln() + s * STIFFNESS_PROBE.ln())];
    for _ in 0..SECANT_STEPS {
        let ((ka, fa), (kb, fb)) = (points[points.len() - 2], points[points.len() - 1]);
        let slope = (fb - fa) / (kb - ka);
        if (target - fb).abs() < 1e-5 || (target - fa).abs() < 1e-5 || slope < 0.05 {
            break;
        }
        let k = kb + (target - fb) / slope;
        let mut at = cfg.clone();
        at.set_text(&format!("{BELT_STIFFNESS_KEY} = {:?}", base * k.exp()))?;
        let expected = fb + slope * (k - kb);
        let Some(f) = dips(&crate::analysis::frequency_sweep(entry, &at, motor, &wider, amplitude)?, rise)
            .iter()
            .map(|q| q.frequency.ln())
            .filter(|f| (f - expected).abs() < 1.2f64.ln())
            .min_by(|a, b| (a - expected).abs().total_cmp(&(b - expected).abs()))
        else {
            break;
        };
        points.push((k, f));
    }
    // The last two points' secant read at the measured frequency (the nearer of them to it, when it is that).
    let ((ka, fa), (kb, fb)) = (points[points.len() - 2], points[points.len() - 1]);
    let slope = (fb - fa) / (kb - ka);
    let k = if (target - fa).abs() < 1e-5 { ka } else { kb + (target - fb) / slope };
    // The exponent there, for the error: the chord from the solution to the nearest swept point at least the probe's
    // step away (two points closer than that, as the secant's last ones are, give the dip's resolution, not its slope:
    // 0.04 for 0.41 at 2.5 times on the gantry; at half the step, 1.8 % in frequency against the sweep's 3.9 % between
    // points, still 0.23 there where the modes move as k^0.37).
    let exponent = points
        .iter()
        .filter(|(kp, _)| (kp - k).abs() >= STIFFNESS_PROBE.ln())
        .min_by(|a, b| (a.0 - k).abs().total_cmp(&(b.0 - k).abs()))
        .map_or(slope, |(kp, fp)| (target - fp) / (k - kp));
    // No linear mode rises faster than the root of one spring's stiffness (Rayleigh: s is half that spring's share of the
    // mode's energy). A dip that does has jumped, as the backlash opens or closes, and says nothing about the belt (single
    // axis, 3 N m: s = 1.87, × 0.954 ± 0.019 for a true 0.776). Where the dips' resolution only makes s a little more, 1/2
    // counts, so that the error is not too small.
    if exponent > 0.75 {
        return Ok(None);
    }
    let exponent = exponent.min(0.5);
    // The whole measured curve has the last word: where the right mode's dip lies outside the measured range, another's
    // was taken for it, and the config at another stiffness, from 1/4 to 4, meets the measurement better than at that one.
    // Every third frequency tells them apart (by 0.13 and more of 0.45 to 0.48 on the T-shaped belt gantry); a step that
    // happens on the true stiffness is not better by enough.
    let some: Vec<f64> = frequencies.iter().copied().step_by(3).collect();
    let off = |k: f64| -> Result<f64, ConfigError> {
        let mut at = cfg.clone();
        at.set_text(&format!("{BELT_STIFFNESS_KEY} = {:?}", base * k.exp()))?;
        Ok(misfit(&crate::analysis::frequency_sweep(entry, &at, motor, &some, amplitude)?, measured))
    };
    let found = off(k)?;
    for step in -4..=4 {
        if off(f64::from(step) * 0.5 * std::f64::consts::LN_2)? < 0.9 * found - 0.02 {
            return Ok(None);
        }
    }
    Ok(Some(SweepFit { config, fitted, factor: k.exp(), exponent }))
}

/// How far a sweep's curve is from the measured one: the RMS of ln(gain / gain) over the frequencies both have, less its
/// mean (a wrong mass or torque constant shifts the whole curve).
fn misfit(sweep: &[SweepPoint], measured: &[SweepPoint]) -> f64 {
    let logs: Vec<f64> = measured
        .iter()
        .filter_map(|m| sweep.iter().find(|p| p.frequency == m.frequency).map(|p| (p.gain / m.gain).ln()))
        .filter(|l| l.is_finite())
        .collect();
    let mean = logs.iter().sum::<f64>() / logs.len().max(1) as f64;
    (logs.iter().map(|l| (l - mean).powi(2)).sum::<f64>() / logs.len().max(1) as f64).sqrt()
}

/// The most sweeps `fit_sweep` takes to put the config's dip on the measured one after the probe.
const SECANT_STEPS: usize = 4;

/// The factor `fit_sweep` raises the stiffness by for its second sweep: small enough that a mode stays near where it was,
/// large enough to tell a shift of 5 % from the sweep's resolution.
const STIFFNESS_PROBE: f64 = 1.1;

/// Above this standard error, over the factor, a trace is taken not to excite the mode enough (`fit_move_stiffness`).
pub const MOVE_STIFFNESS_LIMIT: f64 = 0.1;

/// Below this ratio of the trace's ringing power to what the fitted replay leaves of it, a trace is taken not to ring
/// above its noise (`fit_move_stiffness`): 1.25 is the replay explaining an RMS of at least half what it leaves,
/// ringing² − residual² ≥ (residual / 2)².
pub const MOVE_RINGING_RATIO: f64 = 1.25;

/// The config key `fit_move_stiffness` scales unless told another: the belts' stiffness, of every belt machine.
pub const BELT_STIFFNESS_KEY: &str = "belt.stiffness_ea_n";

/// Stage 2 from an ordinary move's trace (`fit_move_stiffness`): the factor on the stiffness and its standard error,
/// and the ringing the fit compares, RMS over the motors in N m: in the trace, and what the config's replay with the
/// factor leaves of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoveStiffness {
    pub factor: f64,
    pub error: f64,
    pub ringing: f64,
    pub residual: f64,
}

impl MoveStiffness {
    /// What to change in the config, as a translation key with its argument.
    pub fn advice(&self) -> (&'static str, String) {
        ("fit-move-stiffness", format!("× {:.3} ± {:.3}", self.factor, self.error))
    }
}

/// Stretches of the trace the jackknife of `fit_move_stiffness` leaves out in turn.
const STRETCHES: usize = 10;

/// What is left of each motor torque after its mean over 10 ms on either side is taken off: the ringing of the load on
/// its springs (12 ms a period at 84 Hz), without the rigid motion (ramps of tens of ms and more), which a wrong mass or
/// friction would put in. Rows within the window of either end are left out.
fn ringing(trace: &Trace) -> Vec<f64> {
    let rows = trace.time.len();
    let step = (trace.time[rows - 1] - trace.time[0]) / (rows - 1) as f64;
    let w = ((0.01 / step).round() as usize).max(1);
    let mut out = Vec::new();
    for m in &trace.motors {
        out.extend(
            (w..rows.saturating_sub(w))
                .map(|i| m.torque[i] - m.torque[i - w..=i + w].iter().sum::<f64>() / (2 * w + 1) as f64),
        );
    }
    out
}

/// Stage 2 from an ordinary move's trace, no sweep: an output-error fit of the stiffness. The config is replayed with
/// the value at `key` (the belts' stiffness, `BELT_STIFFNESS_KEY`, or another spring between motor and load) times a
/// factor, and the factor is the one whose replay's motor torques ring as the trace's do (`ringing`: least squares over
/// every motor and row). The replay has the config's loops, filters, delays and friction, which damp the ringing of a
/// move in the trace as they do in the machine, so that they need not be fitted as well; a free two-mass fit of the
/// torque took the drive's own lag, at 51 Hz on the belt axis, for the belt. The masses have to be right first (stage
/// 1), as for a sweep.
///
/// The factor is searched from 1/4 to 4: nine replays a factor of 1.41 apart, then a parabola through seven replays
/// between the neighbours of the best, and another through seven within ±10 % of its vertex (24 replays in all). Its
/// standard error from the curvature 2 a of the last parabola: var(ln factor) = 2 σ² / (2 a), σ² = S / (N − 1) widened
/// by (1 + ρ) / (1 − ρ) for the lag-one correlation ρ of the residuals (the ringing of neighbouring rows is not
/// independent), plus the variance of the vertex from the points' scatter about the parabola (on a trace without noise
/// that is all there is: 0.70 on the belt axis came out 0.681 ± 0.001 without it). Where the jackknife over ten stretches
/// of the trace gives more, that is the error: what the config does not repeat (when the gearbox's play is taken up)
/// shifts one stretch's ringing and not another's, and the residuals of all of it together do not show that. Where a rest
/// has no minimum within ±10 % (which rounding decided on the belt axis' single move: 0.70 ± inf on Linux, 27 December
/// 2026), the jackknife of the first, wider parabola stands. On the
/// belt axis the factor lay up to 3.7 standard errors off without it.
///
/// Refused with `fit-move-not-excited` where that error is above `MOVE_STIFFNESS_LIMIT` of the factor, the best
/// factor lies at an end of the range, or the trace's ringing power is below `MOVE_RINGING_RATIO` times what the
/// fitted replay leaves (the standard error alone let a move that rings at its noise level through): the trace's moves did not ring the load enough against its noise (a gentle
/// move, a low jerk, a heavily damped mode). With `fit-move-no-key` where the config has no number at `key`.
pub fn fit_move_stiffness(
    entry: &MachineEntry,
    cfg: &Config,
    trace: &Trace,
    key: &str,
) -> Result<MoveStiffness, TraceError> {
    let base = cfg.f64(key).map_err(|_| TraceError { key: "fit-move-no-key", detail: key.to_string() })?;
    let measured = ringing(trace);
    // The replays: 9 on the grid, 7 per parabola (two), and the one at the result.
    crate::analysis::plan_steps(9 + 2 * 7 + 1);
    let cost = |u: f64| -> Result<(f64, Vec<f64>), TraceError> {
        crate::analysis::check_cancelled();
        let mut scaled = cfg.clone();
        scaled.set_text(&format!("{key} = {:?}", base * u.exp()))?;
        let residuals: Vec<f64> =
            ringing(&replay(entry, &scaled, trace)?).iter().zip(&measured).map(|(s, m)| m - s).collect();
        crate::analysis::step_done();
        Ok((residuals.iter().map(|r| r * r).sum(), residuals))
    };
    let not_excited = |detail: String| TraceError { key: "fit-move-not-excited", detail };
    let grid: Vec<f64> = (0..9).map(|i| (i as f64 - 4.0) * 0.5 * std::f64::consts::LN_2).collect();
    let costs = grid.iter().map(|&u| cost(u).map(|c| c.0)).collect::<Result<Vec<f64>, _>>()?;
    let best = (0..grid.len()).min_by(|&a, &b| costs[a].total_cmp(&costs[b])).unwrap_or(0);
    if best == 0 || best + 1 == grid.len() {
        return Err(not_excited(format!("× {:.2}", grid[best].exp())));
    }
    // Parabolas through evenly spaced replays, not golden sections: the sum of squares is jagged on a small scale (a belt
    // tooth or the gearbox's play meets a little earlier or later), which a parabola through several points averages
    // over. First between the grid's neighbours of its best point, then ±0.1 about that vertex.
    // Vertex, curvature (twice the square term) and the vertex's standard error from how far the points scatter about
    // the parabola: σ_p² (AᵀA)⁻¹ for the linear term over twice the square term, squared.
    let parabola = |from: f64, to: f64| -> Result<Option<(f64, f64, f64, f64)>, TraceError> {
        let mid = 0.5 * (from + to);
        // Each replay's sum of squares, whole and by stretch of the trace.
        let points = (0..7)
            .map(|i| from + (to - from) * i as f64 / 6.0)
            .map(|u| {
                let (all, residuals) = cost(u)?;
                let stretch = residuals.len().div_ceil(STRETCHES).max(1);
                let parts: Vec<f64> = residuals.chunks(stretch).map(|r| r.iter().map(|x| x * x).sum()).collect();
                Ok((u - mid, all, parts))
            })
            .collect::<Result<Vec<_>, TraceError>>()?;
        let mut a = vec![0.0; 9];
        for (x, ..) in &points {
            let row = [1.0, *x, x * x];
            (0..9).for_each(|k| a[k] += row[k / 3] * row[k % 3]);
        }
        let through = |costs: &dyn Fn(usize) -> f64| {
            let mut b = vec![0.0; 3];
            for (i, (x, ..)) in points.iter().enumerate() {
                [1.0, *x, x * x].iter().zip(&mut b).for_each(|(row, b)| *b += row * costs(i));
            }
            crate::chain::solve(&a, &b).filter(|v| v[2] > 0.0)
        };
        let Some(v) = through(&|i| points[i].1) else { return Ok(None) };
        let scatter = points.iter().map(|(x, c, _)| (c - v[0] - v[1] * x - v[2] * x * x).powi(2)).sum::<f64>()
            / (points.len() - 3) as f64;
        let linear = crate::chain::solve(&a, &[0.0, 1.0, 0.0]).map_or(f64::INFINITY, |column| column[1]);
        // The jackknife: the vertex without each stretch in turn. Without a minimum the stretch decided it alone.
        let n = points[0].2.len();
        let left: Option<Vec<f64>> =
            (0..n).map(|k| through(&|i| points[i].1 - points[i].2[k]).map(|v| -0.5 * v[1] / v[2])).collect();
        let by_stretch = left.map_or(f64::INFINITY, |left| {
            let mean = left.iter().sum::<f64>() / n as f64;
            ((n - 1) as f64 / n as f64 * left.iter().map(|u| (u - mean).powi(2)).sum::<f64>()).sqrt()
        });
        Ok(Some((
            (mid - 0.5 * v[1] / v[2]).clamp(from, to),
            2.0 * v[2],
            (scatter * linear).sqrt() / (2.0 * v[2]),
            by_stretch,
        )))
    };
    let curved = |found: Option<(f64, f64, f64, f64)>| {
        found.ok_or_else(|| not_excited(format!("× {:.2} ± inf", grid[best].exp())))
    };
    let (first, _, _, wide) = curved(parabola(grid[best - 1], grid[best + 1])?)?;
    let (u, curvature, jagged, near) = curved(parabola(first - 0.1, first + 0.1)?)?;
    // Where a move's two ramps carry all the ringing, one without the other can be too jagged for a minimum this near.
    let by_stretch = if near.is_finite() { near } else { wide };
    let (s, residuals) = cost(u)?;
    let rho = (residuals.windows(2).map(|w| w[0] * w[1]).sum::<f64>() / s.max(f64::MIN_POSITIVE)).clamp(0.0, 0.98);
    let variance = s / (residuals.len() - 1) as f64 * (1.0 + rho) / (1.0 - rho);
    let factor = u.exp();
    let error = factor * (2.0 * variance / curvature + jagged * jagged).sqrt().max(by_stretch);
    let rms = |x: &[f64]| (x.iter().map(|v| v * v).sum::<f64>() / x.len().max(1) as f64).sqrt();
    let (ringing, residual) = (rms(&measured), rms(&residuals));
    if !(error <= MOVE_STIFFNESS_LIMIT * factor && ringing * ringing >= MOVE_RINGING_RATIO * residual * residual) {
        return Err(not_excited(format!("× {factor:.2} ± {error:.2}")));
    }
    Ok(MoveStiffness { factor, error, ringing, residual })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The table's rows for a payload pick: the four rigid values, a friction detail, then the step's time (no config
    /// value, in s) and its factor change (config 0, not judged); a joints fit gives its values and then the step's time
    /// as `payload`, or `payload 1`, `payload 2` for several. The command line, `kinematics_sim.fit` and the browser
    /// all take their rows from these.
    #[test]
    fn fit_rows_carry_the_payload_step_rows() {
        let fit = AxisFit {
            config: [1.0, 2.0, 3.0, 4.0],
            fitted: [1.5, 2.5, 3.5, 4.5],
            error: [0.1, 0.2, 0.3, 0.4],
            mass_spread: 0.0,
            payload_steps: vec![(0.8, 0.01, 1.0, 0.05)],
            details: vec![FrictionDetail { quantity: "held_force_n", config: 5.0, fitted: 6.0, error: 0.5 }],
            units: ["kg", "N s/m", "N", "N"],
        };
        let rows = fit.rows("x");
        let names: Vec<_> = rows.iter().map(|r| r.quantity).collect();
        assert_eq!(
            names,
            [RIGID_QUANTITIES.as_slice(), &["held_force_n", "payload_step_s", "payload_factor_change"]].concat()
        );
        let (time, change) = (&rows[5], &rows[6]);
        assert_eq!((time.config, time.fitted, time.error, time.units, time.judged), (None, 0.8, 0.01, "s", false));
        assert_eq!((change.config, change.fitted, change.error, change.judged), (Some(0.0), 1.0, 0.05, false));
        assert!(rows[..5].iter().all(|r| r.judged && r.of == "x"));

        let joints = JointFit {
            values: vec![JointValue {
                quantity: "added_inertia_kg_m2",
                of: "a".into(),
                config: 0.0,
                fitted: 1.0,
                error: 0.1,
                combines: Vec::new(),
            }],
            alike: Vec::new(),
            folded: Vec::new(),
            payload_steps: vec![(0.5, 0.02), (1.5, 0.03)],
        };
        let of: Vec<_> = joints.rows().iter().map(|r| (r.quantity, r.of.clone(), r.fitted)).collect();
        assert_eq!(
            of,
            [
                ("added_inertia_kg_m2", "a".to_string(), 1.0),
                ("payload_step_s", "payload 1".to_string(), 0.5),
                ("payload_step_s", "payload 2".to_string(), 1.5)
            ]
        );
    }

    /// The dip of a response with a known resonance: gain * f = |fa^2 - f^2 + 2 j d fa f| has its lowest
    /// point at fa and twice that power where f^2 = fa^2 (1 -+ 2 d).
    #[test]
    fn resonance_reads_frequency_and_damping_off_a_known_dip() {
        let (fa, d) = (80.0f64, 0.05);
        let sweep: Vec<SweepPoint> = crate::analysis::log_spaced(50.0, 130.0, 60)
            .into_iter()
            .map(|f| SweepPoint { frequency: f, gain: (fa * fa - f * f).hypot(2.0 * d * fa * f) / f, phase_deg: 0.0 })
            .collect();
        let found = resonance(&sweep).unwrap();
        assert!((found.frequency - fa).abs() < found.frequency_error && found.frequency_error < 0.01 * fa, "{found:?}");
        assert!((found.damping - d).abs() < 0.05 * d, "{found:?}");
        // Half a dip is none.
        assert_eq!(resonance(&sweep[..25]), None);
        // From high to low frequency, the same dip. The damping came out negative.
        let falling: Vec<SweepPoint> = sweep.iter().rev().copied().collect();
        assert_eq!(resonance(&falling), Some(found));
    }

    /// Of two dips the lowest in frequency is reported, also where the one above it is deeper: the first default machine's
    /// dips at 22 and 62 Hz are about as deep, and which was the deepest changed with the amplitude and the
    /// stiffness, so a fit could compare the config's one dip with the other one measured.
    #[test]
    fn of_two_dips_the_lowest_in_frequency_is_reported() {
        let dip = |f: f64, fa: f64, d: f64| (fa * fa - f * f).hypot(2.0 * d * fa * f) / (fa * fa);
        let sweep: Vec<SweepPoint> = crate::analysis::log_spaced(10.0, 200.0, 200)
            .into_iter()
            .map(|f| SweepPoint {
                frequency: f,
                gain: 1000.0 * dip(f, 22.0, 0.05).min(1.0) * dip(f, 62.0, 0.01).min(1.0) / f,
                phase_deg: 0.0,
            })
            .collect();
        // The dip at 62 Hz goes down to 0.02, the one at 22 Hz to 0.1.
        let found = resonance(&sweep).unwrap();
        assert!((found.frequency - 22.0).abs() < 0.5 && (found.damping - 0.05).abs() < 0.01, "{found:?}");
    }

    /// Measured, the ISW ball screw bench (datasets/isw-ball-screw-axis, CC BY 4.0), at the motor (rad through the lead
    /// of 0.04 m), against the same estimates worked out by hand from the CSV (numpy, rows as stated):
    /// - held: the S-profile's rows 5000 to 6219; its top speed there 33.58 rad/s, at rest (the 11-row mean within 1 %)
    ///   from 5.214 s to the end; its torque after the first 0.1 s of that, 901 rows, averages -1.44440 N m.
    /// - presliding: the sine's rows 2300 to 7800 with mass 0.0199 kg m², Coulomb 2.0 N m, no constant: the reversals at
    ///   2.503 s and 7.504 s, the friction through zero 1.0797e-3 and 1.0625e-3 rad on, so sigma = 2.0 ln 2 / x = 1284.0
    ///   and 1304.7 N m/rad (3.2e7 N/m at the table); the median of two the upper, 1304.7, its error
    ///   1.25 * 20.7 / sqrt 2 = 18.3. One reversal alone (rows 2300 to 2800) gives no row: no error.
    /// - breakaway: the sine's rows 1000 to 19000, the same values: 262 rows between 1 % and 5 % of the top speed
    ///   (9.962 rad/s) slowing down average 1.63760 N m, below the Coulomb level: the linear drive's force at the ends of
    ///   the sine (-75 N at 350 mm, +67 N at 150 mm; docs/validation.md) is not in the torque's model.
    #[test]
    fn held_force_breakaway_and_presliding_of_the_measured_ball_screw() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../datasets/isw-ball-screw-axis/");
        let read = |name: &str| std::fs::read_to_string(format!("{dir}{name}")).unwrap();
        let mapping = crate::import::Mapping::parse(&read("map.toml")).unwrap();
        let rows_of = |name: &str, rows: std::ops::Range<usize>, rigid: [f64; 4]| {
            let trace = crate::import::import(&read(name), &mapping).unwrap().trace;
            let m = &trace.motors[0];
            let r = rows.clone();
            friction_details(&trace.time[r.clone()], &m.torque[r.clone()], &m.speed[r.clone()], &m.angle[r], &rigid)
        };
        // The map shifts the setpoint by a row (time_offset_s), the import then starts 1 ms in: row i of the file is row
        // i - 1 here.
        let [held, ..] = rows_of("s-profile-v300.csv", 4999..6219, [0.0; 4]);
        let (value, error) = held.unwrap();
        // Its standard error, 0.037 N m, is mostly the integrator unwinding slowly (-1.70 to -1.53 N m) against the friction.
        assert!((value + 1.44440).abs() < 1e-4 && error > 0.0 && error < 0.05, "{value} {error}");
        let [_, _, presliding] = rows_of("sine-a100-v100.csv", 2299..7799, [0.0199, 0.0, 2.0, 0.0]);
        let (value, error) = presliding.unwrap();
        assert!((value - 1304.7).abs() < 2.5 && (error - 18.3).abs() < 3.0, "{value} {error}");
        let [_, _, one] = rows_of("sine-a100-v100.csv", 2299..2799, [0.0199, 0.0, 2.0, 0.0]);
        assert_eq!(one, None);
        let [_, breakaway, _] = rows_of("sine-a100-v100.csv", 999..18999, [0.0199, 0.0, 2.0, 0.0]);
        let (value, error) = breakaway.unwrap();
        // The import resamples onto its own grid (from + i step), a little off the file's times: 1e-3 here, 2.5 and 3
        // above (1303.2 +- 16.5 against 1304.7 +- 18.3 by hand).
        assert!((value - 1.63760).abs() < 1e-3 && error < 0.05, "{value} {error}");
    }

    /// Measured: the ISW ball screw bench (datasets/isw-ball-screw-axis, CC BY 4.0) at 0.1 m/s out and back, 5 s each
    /// side of the reversal. At one speed each way viscous and Coulomb friction are one value: the viscous column's
    /// inflation is 279 here (223 on the whole file, 16 on the S-profile), so viscous is left out and Coulomb holds
    /// both. Hand calculation from the rows at full speed (|v| > 0.099 m/s): mean torque 2.8292 N m out, -2.6337 N m
    /// back, so
    /// Coulomb (with the viscous share) (2.8292 + 2.6337) / 2 = 2.7314 N m and constant (2.8292 - 2.6337) / 2 = 0.0977
    /// N m. Before, viscous was fitted from the ramps alone, and on the whole file the fit advised a factor of -8.6.
    #[test]
    fn at_one_speed_each_way_viscous_friction_is_left_in_the_coulomb_value() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../datasets/isw-ball-screw-axis/");
        let read = |name: &str| std::fs::read_to_string(format!("{dir}{name}")).unwrap();
        let mapping = crate::import::Mapping::parse(&read("map.toml")).unwrap();
        let trace = crate::import::import(&read("constant-speed-v100.csv"), &mapping).unwrap().trace;
        let rows = 2000..12000;
        let motor = &trace.motors[0];
        let (h, per) = smoothing(&trace.time[rows.clone()], RIGID_SPAN_S);
        let samples = rigid_samples(
            &trace.time[rows.clone()],
            &motor.torque[rows.clone()],
            &motor.speed[rows.clone()],
            &motor.angle[rows],
            &[],
            h,
        );
        let fit = rigid_values(&samples, per, None).unwrap();
        let (values, errors) = (fit.values, fit.errors);
        assert!(values[1].is_nan() && errors[1].is_nan(), "{values:?}");
        assert!((values[2] - 2.7314).abs() < 0.03 * 2.7314, "{values:?} {errors:?}");
        assert!((values[3] - 0.0977).abs() < 0.02, "{values:?} {errors:?}");
        let fit = AxisFit {
            config: values.clone().try_into().unwrap(),
            fitted: values.try_into().unwrap(),
            error: [0.0; 4],
            mass_spread: 0.0,
            payload_steps: Vec::new(),
            details: Vec::new(),
            units: fit_units("m"),
        };
        assert!(fit.advice("x").iter().all(|(key, _)| *key != "fit-viscous"));
    }

    /// A sine of 0.1 m at 1 Hz (4 s, 1 ms rows) on a 2 kg axis: F = 2 x'' + 0.5 x' + 1 sign(x') + 0.3 N from the exact
    /// travel, while the speed column carries noise of ±0.05 m/s (10 % of the top speed 0.628 m/s). The acceleration comes
    /// from the travel's second difference, so the mass is 2.0 whatever the speed column's noise (from the speed's slope
    /// it came out some 15 % low on a measured sine). `difference_share`: the same residual twice leaves no more than
    /// `REPEATABILITY` of the band, a replay residual of zero the whole band (factor 1).
    #[test]
    fn the_mass_comes_from_the_travel_and_not_from_a_noisy_speed() {
        let rows = 4000;
        let time: Vec<f64> = (0..rows).map(|i| i as f64 * 1e-3).collect();
        let w = 2.0 * std::f64::consts::PI;
        let travel: Vec<f64> = time.iter().map(|t| 0.1 * (w * t).sin()).collect();
        let noise = |i: usize| 0.05 * (((i * 7919) % 13) as f64 - 6.0) / 6.0;
        let speed: Vec<f64> = time.iter().enumerate().map(|(i, t)| 0.1 * w * (w * t).cos() + noise(i)).collect();
        let force: Vec<f64> = time
            .iter()
            .map(|t| {
                let v = 0.1 * w * (w * t).cos();
                2.0 * -0.1 * w * w * (w * t).sin() + 0.5 * v + v.signum() + 0.3
            })
            .collect();
        let (h, per) = smoothing(&time, SMOOTHING_S);
        let fit = rigid_values(&rigid_samples(&time, &force, &speed, &travel, &[], h), per, None).unwrap();
        assert!((fit.values[0] - 2.0).abs() < 0.02, "{:?}", fit.values);
        assert_eq!(difference_share(&fit.residuals, &fit.residuals), REPEATABILITY);
        assert_eq!(difference_share(&fit.residuals, &vec![0.0; fit.residuals.len()]), 1.0);
        assert_eq!(fit_units("rad")[0], "kg m²");
    }
}
