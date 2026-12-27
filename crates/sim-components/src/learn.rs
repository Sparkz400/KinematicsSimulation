//! Learning control (iterative learning): a machine that repeats its cycle makes the same following error each time, so what
//! it did wrong in one pass is put right in the next. After each pass the correction u, added to the position setpoint of
//! each tool axis (`Controller::setpoint_offset`), becomes
//!
//! ```text
//! u+ = Q (u + L e),   L = gain / J
//! ```
//!
//! e is the pass's error, J the closed loop from the setpoint to what the error is read from, measured here by a small
//! step, and Q a low-pass without phase shift, 1 / (1 + (f / f_c)^4). Both are applied to the pass's spectrum, which the
//! repeating makes exact: the pass ends where the next begins.
//!
//! The error at each frequency shrinks from pass to pass by |Q (1 - L J')| where J' is the loop as it is at that moment. On a
//! machine of several axes J is a matrix, since a step of one axis moves the others too, and the factor its largest singular
//! value. J' is measured at `PLACES` places of the pass and the worst taken; the filter is lowered until it is at most
//! `SAFE` at every frequency, and a gain for which no filter does it is refused (`Refused::Unstable`). Beyond the
//! frequencies J is known at L is 0 and the factor is Q itself.
//!
//! That is the linear machine. One whose drives reach their torque limit in the cycle, or whose play knocks, may still do
//! worse in a pass: then the corner is lowered and it goes on from the best pass there was (`Learned::lowered`).
//!
//! What it learns from decides what it can put right: the motors' encoders do not see the belt stretch, a scale on the load
//! does, the tool itself is an ideal no machine has (`Source`). Each pass's error is told from all three.
//!
//! Only a pass that repeats can be learnt: two passes without a correction must have the same setpoints to `SAME` and the
//! same length. What still differs between their errors (`floor`) no learning takes away.

use crate::analysis::{TRAJECTORY_REST_S, check_cancelled, on_all_cores};
use crate::shapes::mul;
use crate::sim::Sim;
use crate::{Command, CommandError};
use sim_core::{Config, ConfigError, Machine, MachineEntry};
use std::f64::consts::TAU;
use std::sync::Arc;

type C = [f64; 2];

/// What the error is read from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Source {
    /// The motors' encoders through the rigid kinematics: every machine has them.
    Encoder,
    /// Scales on the load (`Machine::scale_state`).
    Scale,
    /// The tool itself: no machine measures it; for comparison.
    Tool,
}

impl Source {
    pub const ALL: [Self; 3] = [Self::Encoder, Self::Scale, Self::Tool];

    pub fn name(self) -> &'static str {
        match self {
            Self::Encoder => "encoder",
            Self::Scale => "scale",
            Self::Tool => "tool",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|s| s.name() == name)
    }

    /// The key of the sentence on it.
    pub fn key(self) -> &'static str {
        match self {
            Self::Encoder => "learn-source-encoder",
            Self::Scale => "learn-source-scale",
            Self::Tool => "learn-source-tool",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Settings {
    pub source: Source,
    /// How much of the error a pass is to take away, 1: all of it.
    pub gain: f64,
    /// The highest corner of Q to try, Hz.
    pub cutoff_hz: f64,
    pub passes: usize,
}

impl Default for Settings {
    fn default() -> Self {
        Self { source: Source::Encoder, gain: 0.7, cutoff_hz: 100.0, passes: 10 }
    }
}

/// The error may shrink by no less than to this share per pass, at any frequency.
pub const SAFE: f64 = 0.9;
/// Below this corner nothing of a cycle is learnt: it is refused.
pub const LOWEST_CUTOFF_HZ: f64 = 5.0;
/// The highest corner that may be asked for, Hz: above any loop of a servo axis, and the work grows with it.
pub const HIGHEST_CUTOFF_HZ: f64 = 500.0;
/// At how many places of the pass the loop is measured.
const PLACES: usize = 6;
/// How far two setpoints of passes that repeat may lie apart, in the axis's unit.
const SAME: f64 = 1e-9;
/// The step the loop is measured with, m or rad, and for how long, s.
const STEP: f64 = 1e-4;
const STEP_S: f64 = 1.0;
/// What a rad of a turning axis counts for beside one in m: the way at this distance from its axis.
const TURN_LEVER_M: f64 = 0.1;

/// The correction of every tool axis over a pass, a value per profile cycle, for `Sim::learned`.
#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    pub axes: Vec<Vec<f64>>,
    /// The profile cycle, s.
    pub cycle: f64,
}

/// A table at work: where in the pass the simulation is.
#[derive(Debug, Clone)]
pub struct Playing {
    pub table: Arc<Table>,
    /// The base step the pass began with; `None` before the first pass that repeats.
    pub origin: Option<u64>,
}

impl Playing {
    pub fn new(table: Table) -> Self {
        Self { table: Arc::new(table), origin: None }
    }

    /// The offsets at base step `step`, `per` base steps to a profile cycle.
    pub fn offsets(&self, step: u64, per: u64, out: &mut [f64]) {
        let Some(origin) = self.origin else { return out.fill(0.0) };
        let k = (step.saturating_sub(origin) / per) as usize;
        for (o, axis) in out.iter_mut().zip(&self.table.axes) {
            *o = if axis.is_empty() { 0.0 } else { axis[k % axis.len()] };
        }
    }
}

/// A pass's error: of the tool's place over the machine's axes in m (of a machine without one, over its angles in rad),
/// read from each `Source::ALL`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PassError {
    pub rms: [f64; 3],
    pub peak: [f64; 3],
}

#[derive(Debug, Clone)]
pub struct Learned {
    pub settings: Settings,
    /// The corner Q was lowered to, Hz.
    pub cutoff_hz: f64,
    /// Per frequency, Hz, the worst factor over the axes and places the error is left with after a pass.
    pub factor: Vec<(f64, f64)>,
    /// The errors, the first without a correction.
    pub passes: Vec<PassError>,
    /// The pass with the least error of the source, from 0; `table` is what it ran with.
    pub best: usize,
    /// The corner is lower than the measured loop would allow: a pass was worse than one before it, and learning lower went
    /// on from there.
    pub lowered: bool,
    /// RMS of the difference between two passes without a correction, of the source.
    pub floor: f64,
    /// The errors are in rad.
    pub angle: bool,
    pub table: Table,
}

impl Learned {
    /// What it learnt from, how far it came, and how the checks stand with it, in sentences.
    pub fn sentences(&self, verdicts: &[crate::analysis::Verdict], tr: &sim_core::Translations) -> Vec<String> {
        let unit = if self.angle { "µrad" } else { "µm" };
        let (first, best) = (&self.passes[0], &self.passes[self.best]);
        let mut out = vec![tr.tr(self.settings.source.key()).to_string()];
        for s in [self.settings.source as usize, Source::Tool as usize] {
            let line = format!("{:.2} {unit} → {:.2} {unit}", 1e6 * first.rms[s], 1e6 * best.rms[s]);
            let key = if s == Source::Tool as usize { "learn-at-tool" } else { "learn-at-source" };
            let line = tr.tr_arg(key, &line);
            if out.last() != Some(&line) {
                out.push(line);
            }
        }
        if self.best == 0 {
            out.push(tr.tr("learn-nothing").to_string());
        }
        out.push(tr.tr_arg("learn-floor", &format!("{:.3} {unit}", 1e6 * self.floor)));
        out.push(tr.tr_arg("learn-cutoff", &format!("{:.0}", self.cutoff_hz)));
        if self.lowered {
            out.push(tr.tr("learn-lowered").to_string());
        }
        let mut failed: Vec<String> =
            verdicts.iter().filter(|v| !v.ok).map(|v| tr.tr(&format!("check-{}", v.check)).to_string()).collect();
        failed.dedup();
        out.push(match failed.is_empty() {
            true => tr.tr("learn-verdicts-pass").to_string(),
            false => tr.tr_arg("learn-verdicts", &failed.join(", ")),
        });
        out
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Refused {
    /// The passes do not repeat.
    Changing,
    /// At no corner is the factor at most `SAFE`; the factor at the lowest, and where, Hz.
    Unstable { factor: f64, hz: f64 },
}

impl Refused {
    pub fn error(&self) -> ConfigError {
        match self {
            Self::Changing => ConfigError::Part("error-learn-changing", String::new()),
            Self::Unstable { factor, hz } if factor.is_nan() => {
                ConfigError::Part("error-learn-dead", format!("{hz:.0} Hz"))
            }
            Self::Unstable { factor, hz } => {
                ConfigError::Part("error-learn-unstable", format!("{factor:.2} ({hz:.0} Hz)"))
            }
        }
    }
}

/// The spectrum of `x`, bins 0 to `bins` - 1 of its length.
fn spectrum(x: &[f64], bins: usize) -> Vec<C> {
    let n = x.len();
    let turn: Vec<C> = (0..n).map(|k| (TAU * k as f64 / n as f64).sin_cos()).map(|(s, c)| [c, -s]).collect();
    (0..bins)
        .map(|m| {
            check_cancelled();
            x.iter().enumerate().fold([0.0, 0.0], |sum, (k, v)| {
                let t = turn[m * k % n];
                [sum[0] + v * t[0], sum[1] + v * t[1]]
            })
        })
        .collect()
}

/// The real signal of length `n` whose spectrum's lower bins are `s`, the others 0.
fn signal(s: &[C], n: usize) -> Vec<f64> {
    let turn: Vec<C> = (0..n).map(|k| (TAU * k as f64 / n as f64).sin_cos()).map(|(s, c)| [c, s]).collect();
    (0..n)
        .map(|k| {
            check_cancelled();
            let sum: f64 = s
                .iter()
                .enumerate()
                .map(|(m, v)| {
                    let twice = if m == 0 || 2 * m == n { 1.0 } else { 2.0 };
                    twice * mul(*v, turn[m * k % n])[0]
                })
                .sum();
            sum / n as f64
        })
        .collect()
}

pub fn low_pass(hz: f64, cutoff: f64) -> f64 {
    1.0 / (1.0 + (hz / cutoff).powi(4))
}

/// How many bins of a pass of `n` values `cycle` apart are learnt: up to three times the corner, below half the sampling.
fn bins(n: usize, cycle: f64, cutoff: f64) -> usize {
    ((3.0 * cutoff * n as f64 * cycle) as usize + 1).min(n.div_ceil(2))
}

/// A matrix per frequency, row after row: [axis read][axis moved].
type M = Vec<Vec<C>>;

/// The next correction of every axis: u+ = Q (u + gain J^-1 e), with J's inverse at the bins' frequencies.
pub fn next(u: &[Vec<f64>], e: &[Vec<f64>], inverse: &[M], gain: f64, cutoff: f64, cycle: f64) -> Vec<Vec<f64>> {
    let (n, bins) = (u[0].len(), inverse.len());
    let of = |x: &[Vec<f64>]| -> Vec<Vec<C>> { x.iter().map(|x| spectrum(x, bins)).collect() };
    let (us, es) = (of(u), of(e));
    (0..u.len())
        .map(|a| {
            let out: Vec<C> = (0..bins)
                .map(|m| {
                    let q = low_pass(m as f64 / (n as f64 * cycle), cutoff);
                    let sum = (0..e.len()).fold(us[a][m], |sum, b| {
                        let part = mul(inverse[m][a][b], es[b][m]);
                        [sum[0] + gain * part[0], sum[1] + gain * part[1]]
                    });
                    [q * sum[0], q * sum[1]]
                })
                .collect();
            signal(&out, n)
        })
        .collect()
}

/// What a pass leaves of the error at `hz` at worst, whatever axis it is in: the largest singular value of
/// Q (1 - gain J' J^-1), J' the loop as it is and `inverse` that of the loop it is taken for. `size`: per axis what one of its
/// units counts for (a turn beside a way).
pub fn factor(hz: f64, cutoff: f64, gain: f64, inverse: &M, real: &M, size: &[f64]) -> f64 {
    let n = real.len();
    let q = low_pass(hz, cutoff);
    let matrix: M = (0..n)
        .map(|a| {
            (0..n)
                .map(|b| {
                    let part = (0..n).fold([0.0, 0.0], |s: C, k| {
                        let p = mul(real[a][k], inverse[k][b]);
                        [s[0] + p[0], s[1] + p[1]]
                    });
                    let own = if a == b { 1.0 } else { 0.0 };
                    let scale = q * size[a] / size[b];
                    [scale * (own - gain * part[0]), -scale * gain * part[1]]
                })
                .collect()
        })
        .collect();
    // The power method on M^H M, from a start with a part of every direction.
    let mut x: Vec<C> = (0..n).map(|i| [1.0, 0.37 * (i as f64 + 1.0).sin()]).collect();
    let long = |x: &[C]| x.iter().map(|x| x[0] * x[0] + x[1] * x[1]).sum::<f64>().sqrt();
    let mut value = 0.0;
    for _ in 0..60 {
        let size = long(&x);
        if !(size > 0.0) {
            return value;
        }
        x.iter_mut().for_each(|x| *x = [x[0] / size, x[1] / size]);
        let add = |s: C, p: C| [s[0] + p[0], s[1] + p[1]];
        let y: Vec<C> =
            matrix.iter().map(|r| r.iter().zip(&x).fold([0.0; 2], |s, (m, x)| add(s, mul(*m, *x)))).collect();
        value = long(&y);
        x = (0..n)
            .map(|b| (0..n).fold([0.0; 2], |s, a| add(s, mul([matrix[a][b][0], -matrix[a][b][1]], y[a]))))
            .collect();
    }
    value
}

fn inverse(m: &M) -> Option<M> {
    let n = m.len();
    let own = |i: usize| (0..n).map(move |j| [if i == j { 1.0 } else { 0.0 }, 0.0]);
    crate::linear::solve(m.iter().enumerate().map(|(i, row)| row.iter().copied().chain(own(i)).collect()).collect())
}

/// A loop as its answer to a unit step from rest, a value per profile cycle.
struct Answer {
    impulse: Vec<f64>,
    cycle: f64,
}

impl Answer {
    fn at(&self, hz: f64) -> C {
        self.impulse.iter().enumerate().fold([0.0, 0.0], |sum, (k, h)| {
            let (s, c) = (TAU * hz * k as f64 * self.cycle).sin_cos();
            [sum[0] + h * c, sum[1] - h * s]
        })
    }
}

/// Where the tool is, read from each source.
fn read(machine: &dyn Machine, state: &[f64], steps: &[f64]) -> [Vec<f64>; 3] {
    let (axes, motors) = (machine.axes().len(), machine.motors().len());
    let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
    machine.motor_state(state, &mut angle, &mut speed);
    angle.iter_mut().zip(steps).for_each(|(a, step)| *a = crate::drive::quantise(*a, *step));
    let (mut tool, mut scale, mut rate) = (vec![0.0; axes], vec![0.0; axes], vec![0.0; axes]);
    machine.tool_state(state, &mut tool, &mut rate);
    machine.scale_state(state, &mut scale, &mut rate);
    // The kinematics may have more than one answer: the one near the tool.
    let mut encoder = tool.clone();
    machine.forward(&angle, &mut encoder);
    [encoder, scale, tool]
}

/// The answer of every axis (the first index) to a step of every axis's setpoint (the second) at `pose`, read from `source`, without friction as a machine in motion has it.
fn answers(entry: &MachineEntry, cfg: &Config, pose: &[f64], source: Source) -> Result<Vec<Vec<Answer>>, ConfigError> {
    let mut cfg = crate::linear::in_motion(cfg)?;
    cfg.set("start.pose", toml::Value::Array(pose.iter().map(|&x| x.into()).collect()))?;
    let axes = pose.len();
    let moved: Vec<Vec<Answer>> = (0..axes)
        .map(|axis| {
            let mut sim = Sim::new(entry, &cfg)?;
            sim.control.unrounded_encoders();
            sim.run(0.3, |_| {});
            let steps = vec![0.0; sim.machine.motors().len()];
            let at = |sim: &Sim| read(&*sim.machine, &sim.state, &steps)[source as usize].clone();
            let (start, per) = (at(&sim), sim.control.profile_steps());
            while !sim.step.is_multiple_of(per) {
                sim.step();
            }
            sim.control.setpoint_offset[axis] = STEP;
            let cycle = per as f64 * sim.dt;
            let (mut impulses, mut last) = (vec![Vec::new(); axes], start);
            for _ in 0..(STEP_S / cycle).round() as usize {
                let now = at(&sim);
                for ((impulse, now), last) in impulses.iter_mut().zip(&now).zip(&last) {
                    impulse.push((now - last) / STEP);
                }
                last = now;
                (0..per).for_each(|_| sim.step());
            }
            sim.check()?;
            Ok(impulses.into_iter().map(|impulse| Answer { impulse, cycle }).collect())
        })
        .collect::<Result<_, ConfigError>>()?;
    // By the axis read, then by the axis moved.
    let mut moved: Vec<_> = moved.into_iter().map(Vec::into_iter).collect();
    Ok((0..axes).map(|_| moved.iter_mut().filter_map(Iterator::next).collect()).collect())
}

/// A pass as it was run: per profile cycle the setpoint and the errors read from each source, per axis.
#[derive(Default)]
pub(crate) struct Pass {
    pub(crate) set: Vec<Vec<f64>>,
    pub(crate) errors: [Vec<Vec<f64>>; 3],
}

impl Pass {
    fn sample(&mut self, sim: &Sim, steps: &[f64]) {
        let mut set = vec![0.0; sim.machine.axes().len()];
        sim.control.plan_now(sim.time(), &mut set);
        for (errors, at) in self.errors.iter_mut().zip(read(&*sim.machine, &sim.state, steps)) {
            errors.push(set.iter().zip(&at).map(|(s, a)| s - a).collect());
        }
        self.set.push(set);
    }

    fn axis(&self, source: Source, axis: usize) -> Vec<f64> {
        self.errors[source as usize].iter().map(|e| e[axis]).collect()
    }

    /// Rms and peak of the way the error puts the tool off by.
    fn error(&self, ways: &Ways) -> PassError {
        let mut out = PassError::default();
        for (s, errors) in self.errors.iter().enumerate() {
            let long = errors.iter().zip(&self.set).map(|(e, set)| length(&ways.of(set, e)));
            out.rms[s] = (long.clone().map(|x| x * x).sum::<f64>() / errors.len().max(1) as f64).sqrt();
            out.peak[s] = long.fold(0.0, f64::max);
        }
        out
    }
}

pub(crate) fn length(e: &[f64]) -> f64 {
    e.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// How far an error of the axes puts the tool off.
pub(crate) struct Ways<'a> {
    machine: &'a dyn Machine,
    turning: Vec<bool>,
    /// In rad: a machine of one turning axis, or of turning axes whose tool has no place.
    pub(crate) angle: bool,
}

impl<'a> Ways<'a> {
    pub(crate) fn new(machine: &'a dyn Machine, pose: &[f64]) -> Self {
        let turning: Vec<bool> = machine.axes().iter().map(|a| a.unit != "m").collect();
        let alone = turning.len() == 1 || machine.scene_point(pose).is_none();
        Self { machine, angle: alone && turning.iter().all(|t| *t), turning }
    }

    /// The error itself where no axis turns, or in rad; else the way of the tool's point, which a turn of an arm's joint
    /// moves too (without a point: the axes in m alone).
    pub(crate) fn of(&self, pose: &[f64], e: &[f64]) -> Vec<f64> {
        if self.angle || !self.turning.contains(&true) {
            return e.to_vec();
        }
        let off: Vec<f64> = pose.iter().zip(e).map(|(p, e)| p - e).collect();
        match self.machine.scene_point(pose).zip(self.machine.scene_point(&off)) {
            Some((p, q)) => (0..3).map(|k| p[k] - q[k]).collect(),
            None => e.iter().zip(&self.turning).map(|(e, t)| if *t { 0.0 } else { *e }).collect(),
        }
    }

    /// Per axis what one of its units counts for beside the others: a turn beside a way is `TURN_LEVER_M`.
    fn sizes(&self) -> Vec<f64> {
        self.turning.iter().map(|turns| if *turns && !self.angle { TURN_LEVER_M } else { 1.0 }).collect()
    }

    /// What learning goes by, m^2 (rad^2): the way's square and that of the turns, a rad as `TURN_LEVER_M`. A turn about the
    /// tool's own axis, or two joints that turn against each other, move no point and may still grow from pass to pass.
    fn square(&self, pose: &[f64], e: &[f64]) -> f64 {
        let turned = |(x, t): (&f64, &bool)| if *t && !self.angle { (TURN_LEVER_M * x).powi(2) } else { 0.0 };
        length(&self.of(pose, e)).powi(2) + e.iter().zip(&self.turning).map(turned).sum::<f64>()
    }
}

/// The machine at its passes, one after the other: a cycle runs through, a path is started again from rest each time.
pub(crate) struct Runner {
    pub(crate) sim: Sim,
    path: Option<(Vec<(f64, Vec<f64>)>, crate::sim::Snapshot)>,
    steps: Vec<f64>,
}

impl Runner {
    pub(crate) fn new(entry: &MachineEntry, cfg: &Config) -> Result<Self, ConfigError> {
        let sim = Sim::new(entry, cfg)?;
        let steps = (0..sim.machine.motors().len()).map(|k| sim.control.drive_params_of(k).encoder_step).collect();
        let failed = |e: CommandError| ConfigError::Part(e.key, String::new());
        let path = sim.plan_configured_path().transpose().map_err(failed)?;
        let path = path.map(|points| (points, sim.snapshot()));
        let mut out = Self { sim, path, steps };
        if out.path.is_none() {
            out.sim.command(Command::StartCycle).map_err(failed)?;
            // The way to the cycle's place and its first pass, up to where the second starts.
            let from = out.sim.control.cycle_passes();
            while out.sim.control.cycle_passes() < from + 2 {
                out.step()?;
            }
        }
        Ok(out)
    }

    fn step(&mut self) -> Result<(), ConfigError> {
        self.sim.step();
        self.sim.check()?;
        if self.sim.step.is_multiple_of(4096) {
            check_cancelled();
        }
        let failed = |key| Err(ConfigError::Part(key, String::new()));
        if !self.sim.control.enabled() {
            return failed("error-learn-tripped");
        }
        if self.sim.time() > crate::analysis::LONGEST_RUN_S {
            return failed("error-cycle-timeout");
        }
        if self.path.is_none() && !self.sim.control.busy() {
            return Err(Refused::Changing.error());
        }
        Ok(())
    }

    /// One pass with `table`, or without.
    pub(crate) fn pass(&mut self, table: Option<&Table>) -> Result<Pass, ConfigError> {
        let (mut out, per) = (Pass::default(), self.sim.control.profile_steps());
        // The cycle's pass has just begun: its first setpoint is out.
        let origin = self.sim.learned.as_ref().and_then(|l| l.origin);
        self.sim.learned = table.map(|t| Playing { origin, ..Playing::new(t.clone()) });
        if let Some((points, start)) = &self.path {
            self.sim.restore(start).map_err(|_| ConfigError::Invalid("start.pose".into()))?;
            let end = points.last().map_or(0.0, |p| p.0) + TRAJECTORY_REST_S;
            self.sim
                .command(Command::Trajectory(points.clone()))
                .map_err(|e| ConfigError::Part(e.key, String::new()))?;
            for i in 0..(end / self.sim.dt).round() as u64 {
                if i.is_multiple_of(per) {
                    out.sample(&self.sim, &self.steps);
                }
                self.step()?;
            }
            return Ok(out);
        }
        if let Some(l) = self.sim.learned.as_mut().filter(|l| l.origin.is_none()) {
            l.origin = Some(self.sim.step - 1);
        }
        let now = self.sim.control.cycle_passes();
        while self.sim.control.cycle_passes() == now {
            if self.sim.step.is_multiple_of(per) {
                out.sample(&self.sim, &self.steps);
            }
            self.step()?;
        }
        // The last sample stands at the step the next pass began with, where this one's correction starts over.
        out.set.rotate_right(1);
        out.errors.iter_mut().for_each(|e| e.rotate_right(1));
        Ok(out)
    }
}

/// Learns `cfg`'s cycle, or its path.
pub fn learn(entry: &MachineEntry, cfg: &Config, settings: Settings) -> Result<Learned, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    for (name, bad) in [
        ("gain", !(settings.gain > 0.0 && settings.gain.is_finite())),
        ("cutoff_hz", !(LOWEST_CUTOFF_HZ..=HIGHEST_CUTOFF_HZ).contains(&settings.cutoff_hz)),
        ("passes", settings.passes == 0 || settings.passes > 200),
    ] {
        if bad {
            return Err(ConfigError::Invalid(name.into()));
        }
    }
    if cfg.get("effects.fieldbus_jitter").is_ok() && cfg.bool("effects.fieldbus_jitter")? {
        return Err(Refused::Changing.error());
    }
    let mut run = Runner::new(entry, cfg)?;
    let (first, second) = (run.pass(None)?, run.pass(None)?);
    let apart = |a: &[Vec<f64>], b: &[Vec<f64>]| {
        a.iter().zip(b).flat_map(|(a, b)| a.iter().zip(b)).fold(0.0, |most: f64, (a, b)| most.max((a - b).abs()))
    };
    let n = first.set.len();
    if n < 4 || second.set.len() != n || apart(&first.set, &second.set) > SAME {
        return Err(Refused::Changing.error());
    }
    let machine = (entry.build)(&crate::catalog::resolve(entry, cfg)?)?;
    let ways = Ways::new(&*machine, &first.set[0]);
    let source = settings.source;
    let between = |k: usize| -> f64 {
        let (a, b) = (&first.errors[source as usize][k], &second.errors[source as usize][k]);
        length(&ways.of(&first.set[k], &a.iter().zip(b).map(|(a, b)| a - b).collect::<Vec<_>>())).powi(2)
    };
    let floor = ((0..n).map(between).sum::<f64>() / n as f64).sqrt();

    // The loop at places of the pass; what L takes it for is their mean.
    let cycle = run.sim.control.profile_steps() as f64 * run.sim.dt;
    let places = on_all_cores(PLACES, |i| answers(entry, cfg, &first.set[i * n / PLACES], source));
    let places: Vec<Vec<Vec<Answer>>> = places.into_iter().collect::<Result<_, _>>()?;
    let axes = machine.axes().len();
    let hz = |m: usize| m as f64 / (n as f64 * cycle);
    // Per bin the loop at every place, and the inverse of their mean.
    let loops: Vec<(Vec<M>, M)> = (0..bins(n, cycle, settings.cutoff_hz))
        .map(|m| {
            check_cancelled();
            let at = |p: &Vec<Vec<Answer>>| p.iter().map(|r| r.iter().map(|x| x.at(hz(m))).collect()).collect();
            let all: Vec<M> = places.iter().map(at).collect();
            let mean = |a: usize, b: usize| {
                let sum = all.iter().fold([0.0, 0.0], |s, x| [s[0] + x[a][b][0], s[1] + x[a][b][1]]);
                [sum[0] / all.len() as f64, sum[1] / all.len() as f64]
            };
            let mean: M = (0..axes).map(|a| (0..axes).map(|b| mean(a, b)).collect()).collect();
            // Where the loop is dead there is nothing to turn round; the filter must have ended before.
            let none = vec![vec![[f64::NAN; 2]; axes]; axes];
            (all, inverse(&mean).unwrap_or(none))
        })
        .collect();
    let size = ways.sizes();
    let judged = |cutoff: f64| -> Vec<(f64, f64)> {
        let worst = |m: usize| {
            check_cancelled();
            let (all, inverse) = &loops[m];
            all.iter()
                .map(|real| factor(hz(m), cutoff, settings.gain, inverse, real, &size))
                .fold(0.0, |w, f| if f > w || f.is_nan() { f } else { w })
        };
        (0..bins(n, cycle, cutoff)).map(|m| (hz(m), worst(m))).collect()
    };
    let mut cutoff = settings.cutoff_hz;
    let mut factors = loop {
        let factors = judged(cutoff);
        let worst = factors.iter().fold((0.0, 0.0), |w, f| if f.1 > w.1 || f.1.is_nan() { *f } else { w });
        if worst.1 <= SAFE {
            break factors;
        }
        if cutoff <= LOWEST_CUTOFF_HZ {
            return Err(Refused::Unstable { factor: worst.1, hz: worst.0 }.error());
        }
        cutoff = (0.8 * cutoff).max(LOWEST_CUTOFF_HZ);
    };

    let inverses: Vec<M> = loops.iter().map(|(_, inverse)| inverse.clone()).collect();
    let of = |p: &Pass| p.errors[source as usize].iter().zip(&p.set).map(|(e, set)| ways.square(set, e)).sum::<f64>();
    let (mut passes, mut least) = (vec![second.error(&ways)], of(&second));
    let (mut table, mut best) = (Table { axes: vec![vec![0.0; n]; axes], cycle }, 0);
    // The corner the best pass had been learnt with, and how many passes in a row have been worse since.
    let (measured, mut helped, mut missed) = (cutoff, cutoff, 0);
    // What the best pass so far was wrong by, to go on from.
    let mut wrong: Vec<Vec<f64>> = (0..axes).map(|a| second.axis(source, a)).collect();
    for _ in 0..settings.passes {
        let next = next(&table.axes, &wrong, &inverses[..factors.len()], settings.gain, cutoff, cycle);
        let tried = Table { axes: next, cycle };
        let error = match run.pass(Some(&tried)) {
            Ok(pass) if pass.set.len() != n => return Err(Refused::Changing.error()),
            Ok(pass) => {
                let (error, size) = (pass.error(&ways), of(&pass));
                if size < least {
                    (table, best, helped, missed, least) = (tried, passes.len(), cutoff, 0, size);
                    wrong = (0..axes).map(|a| pass.axis(source, a)).collect();
                    passes.push(error);
                    continue;
                }
                error
            }
            // Its drives tripped: a machine switched on again.
            Err(e) if e.key() == "error-learn-tripped" => {
                run = Runner::new(entry, cfg)?;
                PassError { rms: [f64::INFINITY; 3], peak: [f64::INFINITY; 3] }
            }
            Err(e) => return Err(e),
        };
        // Worse than the best: at its floor, or the machine is not as linear as measured (a drive at its torque limit, play
        // that knocks). Lower, and on from the best; twice in a row, and it is the floor.
        passes.push(error);
        missed += 1;
        if missed == 2 || cutoff <= LOWEST_CUTOFF_HZ {
            break;
        }
        cutoff = (0.6 * cutoff).max(LOWEST_CUTOFF_HZ);
        factors = judged(cutoff);
    }
    let (factor, lowered) = (judged(helped), helped < measured);
    Ok(Learned { settings, cutoff_hz: helped, factor, passes, best, lowered, floor, angle: ways.angle, table })
}

/// The cycle's figures with the correction learnt: what the verdicts are judged on.
pub fn analysed(
    entry: &MachineEntry,
    cfg: &Config,
    learned: &Learned,
) -> Result<crate::analysis::CycleLoad, ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    sim.learned = Some(Playing::new(learned.table.clone()));
    crate::analysis::analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::{div, tests::Probe};

    /// A loop of first order, y+ = a y + (1 - a) r, that repeats a move of `N` values without end. By hand: with the loop
    /// J' = (1 - a) / (z - a), the error E = (1 - J') R - J' U and U+ = Q (U + g E / J), what one pass changed the next
    /// changes by the factor Q (1 - g J' / J). Learnt with a loop taken for half as slow as it is (a = 0.95 for 0.975), every
    /// harmonic up to the corner does that within a millionth; and `factor` says it. With the gain 5 the factor is over 1 at
    /// once and the error grows.
    #[test]
    fn each_harmonic_of_the_error_shrinks_by_the_factor_worked_out_by_hand() {
        const N: usize = 400;
        let (real, taken, cycle, cutoff) = (0.975, 0.95, 1e-3, 40.0);
        let set: Vec<f64> = (0..N).map(|k| 0.5 - 0.5 * (TAU * k as f64 / N as f64).cos().powi(3)).collect();
        // The loop at the end of a dozen passes: repeated to rounding (0.975^4800).
        let error = |u: &[f64]| -> Vec<f64> {
            let (mut y, mut out) = (0.0, Vec::new());
            for k in 0..12 * N {
                if k >= 11 * N {
                    out.push(set[k % N] - y);
                }
                y = real * y + (1.0 - real) * (set[k % N] + u[k % N]);
            }
            out
        };
        let at = |a: f64, m: usize| {
            let (s, c) = (TAU * m as f64 / N as f64).sin_cos();
            div([1.0 - a, 0.0], [c - a, s])
        };
        let count = bins(N, cycle, cutoff);
        let single = |c: C| -> M { vec![vec![c]] };
        let inverses: Vec<M> = (0..count).map(|m| inverse(&single(at(taken, m))).unwrap()).collect();
        let run = |gain: f64| {
            let mut u = vec![0.0; N];
            let mut errors = vec![error(&u)];
            for _ in 0..3 {
                u = next(&[u], &errors[errors.len() - 1..], &inverses, gain, cutoff, cycle).remove(0);
                errors.push(error(&u));
            }
            errors
        };
        let errors = run(0.7);
        let change = |i: usize| -> Vec<C> {
            let d: Vec<f64> = errors[i + 1].iter().zip(&errors[i]).map(|(a, b)| a - b).collect();
            spectrum(&d, count)
        };
        let (one, two) = (change(0), change(1));
        for m in [1, 3] {
            let hz = m as f64 / (N as f64 * cycle);
            let r = div(at(real, m), at(taken, m));
            let q = 1.0 / (1.0 + (hz / 40.0_f64).powi(4));
            let by_hand = q * ((1.0 - 0.7 * r[0]).powi(2) + (0.7 * r[1]).powi(2)).sqrt();
            let ratio = two[m][0].hypot(two[m][1]) / one[m][0].hypot(one[m][1]);
            assert!((ratio - by_hand).abs() < 1e-6, "{hz} Hz: {ratio} against {by_hand}");
            assert!((factor(hz, cutoff, 0.7, &inverses[m], &single(at(real, m)), &[1.0]) - by_hand).abs() < 1e-12);
        }
        let size = |e: &[f64]| e.iter().map(|x| x * x).sum::<f64>().sqrt();
        assert!(size(&errors[3]) < 0.15 * size(&errors[0]), "{} of {}", size(&errors[3]), size(&errors[0]));
        let wild = run(5.0);
        assert!(
            factor(2.5, cutoff, 5.0, &inverses[1], &single(at(real, 1)), &[1.0]) > 1.0
                && size(&wild[3]) > size(&wild[0])
        );
    }

    /// Two axes of which the first drags the second along by half: J = [1, 0; 0.5, 1], taken for the unit matrix. At the
    /// gain 1 what is left is [0, 0; -0.5, 0], whose largest singular value is 0.5; taken for what it is, nothing is.
    #[test]
    fn axes_that_drag_each_other_count_in_the_factor() {
        let real: M = vec![vec![[1.0, 0.0], [0.0, 0.0]], vec![[0.5, 0.0], [1.0, 0.0]]];
        let unit: M = vec![vec![[1.0, 0.0], [0.0, 0.0]], vec![[0.0, 0.0], [1.0, 0.0]]];
        assert!((factor(0.0, 50.0, 1.0, &unit, &real, &[1.0, 1.0]) - 0.5).abs() < 1e-12);
        assert!(factor(0.0, 50.0, 1.0, &inverse(&real).unwrap(), &real, &[1.0, 1.0]) < 1e-12);
        // An axis that turns, a rad of it a tenth of a metre, drags ten times less.
        assert!((factor(0.0, 50.0, 1.0, &unit, &real, &[1.0, 0.1]) - 0.05).abs() < 1e-12);
    }

    /// Eight values one after the other of +1 and -1, on top of a mean of 2: bin 0 and bin 4, the highest there is, which is its
    /// own mirror image and so counts once, as the mean does. The signal comes back as it was.
    #[test]
    fn a_signal_comes_back_from_its_spectrum() {
        let x: Vec<f64> = (0..8).map(|k| if k % 2 == 0 { 3.0 } else { 1.0 }).collect();
        for (back, x) in signal(&spectrum(&x, 5), 8).iter().zip(&x) {
            assert!((back - x).abs() < 1e-12, "{back} {x}");
        }
    }

    /// 3 mm along an axis and 0.04 rad about another, a rad counting as 0.1 m: 3^2 + 4^2 = 25 mm^2, and the way itself is
    /// the 3 mm. Where the machine only turns, its error is in rad and counts as it is.
    #[test]
    fn a_way_and_a_turn_count_together() {
        let axis = |unit| sim_core::AxisInfo {
            id: "",
            key: "",
            unit,
            min: -1.0,
            max: 1.0,
            max_vel: 1.0,
            max_acc: 1.0,
            max_jerk: 1.0,
        };
        let both = Probe(vec![axis("m"), axis("rad")], Vec::new());
        let ways = Ways::new(&both, &[0.0; 2]);
        assert_eq!((ways.of(&[0.0; 2], &[3e-3, 0.04]), ways.sizes()), (vec![3e-3, 0.0], vec![1.0, 0.1]));
        assert!((ways.square(&[0.0; 2], &[3e-3, 0.04]) - 25e-6).abs() < 1e-15);
        let turns = Probe(vec![axis("rad")], Vec::new());
        let ways = Ways::new(&turns, &[0.0]);
        assert!(ways.angle && ways.sizes() == [1.0] && (ways.square(&[0.0], &[0.04]) - 1.6e-3).abs() < 1e-15);
    }

    /// A pass of a table and what lies outside it.
    #[test]
    fn a_table_is_played_from_the_step_its_pass_began_with() {
        let mut p = Playing::new(Table { axes: vec![vec![1.0, 2.0, 3.0]], cycle: 1e-3 });
        let at = |p: &Playing, step| {
            let mut out = [9.0];
            p.offsets(step, 8, &mut out);
            out[0]
        };
        assert_eq!(at(&p, 16), 0.0);
        p.origin = Some(16);
        assert_eq!([at(&p, 16), at(&p, 24), at(&p, 32), at(&p, 40)], [1.0, 2.0, 3.0, 1.0]);
    }
}
