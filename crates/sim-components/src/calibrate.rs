//! Geometric calibration: from tool poses measured from outside (a laser tracker, a measuring arm, a touch probe) and the
//! motors' readings at them, the machine's real dimensions, each motor's zero and where the measuring frame lies. Least
//! squares over the difference of the measured pose and the machine's own `forward`, by Gauss-Newton with difference
//! quotients, so that it holds for every machine; a fifth of the poses is kept out of the fit and only checked.
//!
//! On a parallel machine whose motors each drive a leg of their own (`Machine::own_legs`) every leg gets its own
//! dimensions, though the config has one for all: motor k's angle depends on leg k alone, so it is taken from a machine
//! built with that leg's dimensions, and the pose is the one all the legs agree on (`Model::forward`).
//!
//! Not found this way: joints that are skewed or off their plane, deflection under load, and the lengths a URDF file
//! holds (there the zeros are).

use crate::finding::{Finding, Findings};
use crate::identify::inverse_of;
use sim_core::{AxisInfo, Config, ConfigError, Machine, MachineEntry};
use std::f64::consts::{PI, TAU};

/// One measured pose: the motors' readings and what was measured of each tool axis, in the measuring frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Pose {
    pub motors: Vec<f64>,
    pub measured: Vec<Option<f64>>,
}

pub struct Calibration {
    pub findings: Findings,
    /// The config with the fitted dimensions; of a machine with legs of their own the mean over the legs.
    pub config: Config,
}

/// A dimension of the config: its key, and the place in its list, or in its list of points, where it has one.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Key {
    pub(crate) path: String,
    at: Vec<usize>,
}

impl Key {
    pub(crate) fn get(&self, cfg: &Config) -> Option<f64> {
        crate::line::number(self.at.iter().try_fold(cfg.get(&self.path).ok()?, |v, i| v.get(*i))?)
    }

    /// The size its tolerance goes by: a point's coordinates all have that of its distance.
    pub(crate) fn size(&self, cfg: &Config) -> f64 {
        let own = self.get(cfg).unwrap_or(0.0).abs();
        let [row, _] = self.at[..] else { return own };
        let of = |i: usize| Key { path: self.path.clone(), at: vec![row, i] }.get(cfg);
        (0..3).filter_map(of).map(|v| v * v).sum::<f64>().sqrt()
    }

    pub(crate) fn set(&self, cfg: &mut Config, v: f64) -> Result<(), ConfigError> {
        let mut value = cfg.get(&self.path)?.clone();
        if let Some(place) = self.at.iter().try_fold(&mut value, |v, i| v.get_mut(*i)) {
            *place = toml::Value::Float(v);
        }
        cfg.set(&self.path, value)
    }

    pub(crate) fn name(&self) -> String {
        self.path.clone() + &self.at.iter().map(|i| format!("[{i}]")).collect::<String>()
    }

    pub(crate) fn unit(&self) -> &'static str {
        if self.path.ends_with("_deg") {
            "°"
        } else if self.path.ends_with("_rad") {
            "rad"
        } else {
            "m"
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Parameter {
    /// The measuring frame against the machine's: along x, y, z (m), then about them (rad).
    Frame(usize),
    /// What a motor's reading lacks to its true angle: true = reading + zero.
    Zero(usize),
    /// A dimension, of one leg or of the machine.
    Length(Key, Option<usize>),
}

/// The tables whose lengths are no dimension of the kinematics; the search for those that move the tool
/// (`dimensions`) would find that itself, only slower.
const NOT_GEOMETRY: [&str; 14] = [
    "ratings",
    "bounds",
    "start",
    "cycle",
    "effects",
    "safety",
    "wiring",
    "cabinet",
    "profile",
    "tolerances",
    "stop_function",
    "stop_input",
    "stop_logic",
    "stop_output",
];
/// A value that makes another's variance grow by more than this is not told apart from it and stays as the config has it.
const TOLD_APART: f64 = 1e4;
/// Every fifth pose is a check.
const CHECK_EVERY: usize = 5;

pub(crate) struct Model<'a> {
    entry: &'a MachineEntry,
    cfg: &'a Config,
    pub(crate) parameters: Vec<Parameter>,
    pub(crate) values: Vec<f64>,
    /// The machine with the shared dimensions, or of the config where the legs have their own; then the legs' machines.
    pub(crate) machine: Box<dyn Machine>,
    pub(crate) legs: Vec<Box<dyn Machine>>,
    /// How many metres of miss a radian counts as (`weigh`).
    radian: f64,
}

impl<'a> Model<'a> {
    pub(crate) fn new(entry: &'a MachineEntry, cfg: &'a Config) -> Result<Self, ConfigError> {
        let machine = (entry.build)(cfg)?;
        let n = if machine.own_legs() { machine.motors().len() } else { 0 };
        let legs = (0..n).map(|_| (entry.build)(cfg)).collect::<Result<_, _>>()?;
        Ok(Self { entry, cfg, parameters: Vec::new(), values: Vec::new(), machine, legs, radian: 1.0 })
    }

    /// The machine with the dimensions of `leg` (`None`: the shared ones).
    fn build(&self, leg: Option<usize>) -> Result<Box<dyn Machine>, ConfigError> {
        let mut cfg = self.cfg.clone();
        for (p, v) in self.parameters.iter().zip(&self.values) {
            if let Parameter::Length(key, of) = p
                && *of == leg
            {
                key.set(&mut cfg, *v)?;
            }
        }
        (self.entry.build)(&cfg)
    }

    /// Sets all the values and builds every machine once.
    pub(crate) fn set_all(&mut self, values: Vec<f64>) -> Result<(), ConfigError> {
        self.values = values;
        if self.legs.is_empty() {
            self.machine = self.build(None)?;
        }
        for k in 0..self.legs.len() {
            self.legs[k] = self.build(Some(k))?;
        }
        Ok(())
    }

    /// Sets one value and builds again what hangs on it.
    pub(crate) fn set(&mut self, i: usize, v: f64) -> Result<(), ConfigError> {
        self.values[i] = v;
        if let Parameter::Length(_, leg) = &self.parameters[i] {
            let built = self.build(*leg)?;
            match leg {
                Some(k) => self.legs[*k] = built,
                None => self.machine = built,
            }
        }
        Ok(())
    }

    /// The tool pose in the machine's frame at true motor angles.
    fn forward(&self, q: &[f64]) -> Vec<f64> {
        let mut tool = vec![0.0; self.machine.axes().len()];
        self.machine.forward(q, &mut tool);
        if self.legs.is_empty() {
            return tool;
        }
        // The pose at which every leg's own inverse gives its motor's angle, from the shared machine's by its slopes.
        let slopes = forward_slopes(&*self.machine, q);
        let mut motors = vec![0.0; q.len()];
        for _ in 0..30 {
            let mut miss = vec![0.0; q.len()];
            for (k, leg) in self.legs.iter().enumerate() {
                leg.inverse(&tool, &mut motors);
                miss[k] = q[k] - motors[k];
            }
            for (x, row) in tool.iter_mut().zip(&slopes) {
                *x += row.iter().zip(&miss).map(|(s, m)| s * m).sum::<f64>();
            }
            if miss.iter().all(|m| m.abs() < 1e-13) || miss.iter().any(|m| !m.is_finite()) {
                break;
            }
        }
        tool
    }

    /// The pose as the measuring frame sees it.
    fn seen(&self, readings: &[f64]) -> Vec<f64> {
        let (mut q, mut frame) = (readings.to_vec(), [0.0; 6]);
        for (p, v) in self.parameters.iter().zip(&self.values) {
            match p {
                Parameter::Zero(k) => q[*k] += v,
                Parameter::Frame(i) => frame[*i] = *v,
                Parameter::Length(..) => {}
            }
        }
        into_frame(self.machine.axes(), &frame, &self.forward(&q))
    }

    /// Measured less modelled at each axis of a pose, `None` where it was not measured. Angles are taken the short way
    /// round: the device may count its turns from elsewhere, and a rotation vector near a half turn has two signs.
    pub(crate) fn misses(&self, p: &Pose) -> Vec<Option<f64>> {
        use crate::rigid::{exp, log, matmul, transpose};
        let (axes, seen) = (self.machine.axes(), self.seen(&p.motors));
        let mut out: Vec<Option<f64>> = p.measured.iter().zip(&seen).map(|(m, s)| m.map(|m| m - s)).collect();
        for (v, _) in out.iter_mut().zip(axes).filter(|(_, a)| a.unit == "rad") {
            *v = v.map(|v| (v + PI).rem_euclid(TAU) - PI);
        }
        if let [Some(a), Some(b), Some(c)] = places(axes, ["rx", "ry", "rz"], "rad")
            && let (Some(x), Some(y), Some(z)) = (p.measured[a], p.measured[b], p.measured[c])
        {
            let off = log(&matmul(&exp([x, y, z]), &transpose(&exp([seen[a], seen[b], seen[c]]))));
            (out[a], out[b], out[c]) = (Some(off[0]), Some(off[1]), Some(off[2]));
        }
        out
    }

    /// The misses of all poses in a row, in metres: an angle's times `radian`.
    fn residuals(&self, poses: &[&Pose]) -> Vec<f64> {
        let axes = self.machine.axes();
        let weighed = |p: &&Pose| -> Vec<f64> {
            let of = self.misses(p).into_iter().zip(axes);
            of.filter_map(|(v, a)| v.map(|v| if a.unit == "rad" { self.radian * v } else { v })).collect()
        };
        poses.iter().flat_map(weighed).collect()
    }

    /// Lets each kind count by its own scatter: a radian as many metres as the places' RMS miss has against the angles'.
    /// Kept where one of them was not measured or fits to the last digit. Whether it changed by more than a hundredth.
    fn weigh(&mut self, poses: &[&Pose]) -> bool {
        let axes = self.machine.axes().to_vec();
        let mut sums = [(0.0, 0usize); 2];
        for (v, a) in poses.iter().flat_map(|p| self.misses(p).into_iter().zip(&axes)) {
            if let Some(v) = v {
                let sum = &mut sums[usize::from(a.unit == "rad")];
                *sum = (sum.0 + v * v, sum.1 + 1);
            }
        }
        let [place, angle] = sums.map(|(sum, n)| (sum / n.max(1) as f64).sqrt());
        if place < 1e-11 || angle < 1e-11 {
            return false;
        }
        let before = std::mem::replace(&mut self.radian, (place / angle).clamp(1e-3, 1e3));
        (self.radian / before - 1.0).abs() > 0.01
    }
}

/// The parameters of the measuring frame that a machine with `axes` can show: along the axes it has, and the turns that
/// keep the tool among them; a machine in a plane has the one about the plane's normal.
fn frame_parameters(axes: &[AxisInfo]) -> Vec<usize> {
    let has: Vec<usize> = (0..3).filter(|k| places(axes, ["x", "y", "z"], "m")[*k].is_some()).collect();
    let turns = match has[..] {
        [_, _, _] => vec![3, 4, 5],
        [a, b] => vec![3 + (3 - a - b)],
        _ => Vec::new(),
    };
    [has, turns].concat()
}

/// The config with an arm's axes in tool coordinates (`kinematics.tool_space`), which is what a measuring device sees;
/// as it was where the machine has no such switch.
pub(crate) fn seen_from_outside(entry: &MachineEntry, cfg: &Config) -> Config {
    let mut tool = cfg.clone();
    let switched = cfg.bool("kinematics.tool_space") == Ok(false)
        && tool.set("kinematics.tool_space", true.into()).is_ok()
        && (entry.build)(&tool).is_ok();
    if switched { tool } else { cfg.clone() }
}

/// d tool / d motor, row by row.
pub(crate) fn forward_slopes(machine: &dyn Machine, q: &[f64]) -> Vec<Vec<f64>> {
    const H: f64 = 1e-6;
    let n = machine.axes().len();
    let mut slopes = vec![vec![0.0; q.len()]; n];
    for k in 0..q.len() {
        let at = |h: f64| {
            let (mut moved, mut tool) = (q.to_vec(), vec![0.0; n]);
            moved[k] += h;
            machine.forward(&moved, &mut tool);
            tool
        };
        let (up, down) = (at(H), at(-H));
        for i in 0..n {
            slopes[i][k] = (up[i] - down[i]) / (2.0 * H);
        }
    }
    slopes
}

/// The places of the axes `ids` among the machine's, where it has them in `unit`.
pub(crate) fn places(axes: &[AxisInfo], ids: [&str; 3], unit: &str) -> [Option<usize>; 3] {
    ids.map(|id| axes.iter().position(|a| a.id == id && a.unit == unit))
}

/// A tool pose seen from the measuring frame: turned about x, y, z by the rotation vector `frame[3..]`, then shifted. A
/// pose with a rotation vector rx, ry, rz is turned with it; one with a turn about z alone gets the frame's.
fn into_frame(axes: &[AxisInfo], frame: &[f64; 6], tool: &[f64]) -> Vec<f64> {
    use crate::rigid::{exp, log, matmul, mul};
    let mut out = tool.to_vec();
    let turn = exp([frame[3], frame[4], frame[5]]);
    let place = places(axes, ["x", "y", "z"], "m");
    let at = mul(&turn, place.map(|i| i.map_or(0.0, |i| tool[i])));
    for (k, i) in place.iter().enumerate() {
        if let Some(i) = i {
            out[*i] = at[k] + frame[k];
        }
    }
    let mut tilt = places(axes, ["rx", "ry", "rz"], "rad");
    tilt[2] = tilt[2].or(axes.iter().position(|a| a.id == "c" && a.unit == "rad"));
    if let [Some(a), Some(b), Some(c)] = tilt {
        let turned = log(&matmul(&turn, &exp([tool[a], tool[b], tool[c]])));
        (out[a], out[b], out[c]) = (turned[0], turned[1], turned[2]);
    } else if let Some(c) = tilt[2] {
        out[c] += frame[5];
    }
    out
}

/// The config's dimensions that move the tool at any of `readings`, each found by changing it a little; those in the lists
/// `points` of points too.
pub(crate) fn dimensions(
    entry: &MachineEntry,
    cfg: &Config,
    readings: &[&[f64]],
    points: &[String],
) -> Result<Vec<Key>, ConfigError> {
    let machine = (entry.build)(cfg)?;
    let at = |m: &dyn Machine| -> Vec<f64> {
        let of = |q: &&[f64]| {
            let mut tool = vec![0.0; m.axes().len()];
            m.forward(q, &mut tool);
            tool
        };
        readings.iter().flat_map(of).collect()
    };
    let before = at(&*machine);
    let mut found = Vec::new();
    for path in cfg.number_keys().into_iter().chain(points.iter().cloned()) {
        let table = path.split('.').next().unwrap_or("");
        let length = ["_m", "_deg", "_rad"].iter().any(|u| path.ends_with(u));
        if !length || NOT_GEOMETRY.contains(&table) {
            continue;
        }
        let places: Vec<Vec<usize>> = match cfg.get(&path)?.as_array() {
            Some(list) => {
                let of = |(i, v): (usize, &toml::Value)| match v.as_array() {
                    Some(point) => (0..point.len()).map(|j| vec![i, j]).collect(),
                    None => vec![vec![i]],
                };
                list.iter().enumerate().flat_map(of).collect()
            }
            None => vec![Vec::new()],
        };
        for at_place in places {
            crate::analysis::check_cancelled();
            let key = Key { path: path.clone(), at: at_place };
            let Some(v) = key.get(cfg) else { continue };
            let mut changed = cfg.clone();
            if key.set(&mut changed, v + step(v)).is_err() {
                continue;
            }
            let Ok(other) = (entry.build)(&changed) else { continue };
            if at(&*other).iter().zip(&before).any(|(a, b)| (a - b).abs() > 1e-9) {
                found.push(key);
            }
        }
    }
    Ok(found)
}

/// How far a value is changed for its slope.
fn step(v: f64) -> f64 {
    1e-5 * v.abs().max(0.1)
}

/// A measurement file: a header, then a row per pose, with `motor.<id>` [rad or m] the motors' readings, or in their
/// place `command.<axis>` the pose the controller was told (the readings then follow from the config's kinematics), and
/// `measured.<axis>` [m or rad] for the axes that were measured. Rows with nothing measured are passed over, as in a list
/// of poses (`plan`) that is filled in part.
pub fn parse(entry: &MachineEntry, cfg: &Config, text: &str) -> Result<Vec<Pose>, ConfigError> {
    let machine = (entry.build)(&seen_from_outside(entry, cfg))?;
    let bad = |detail: String| ConfigError::Part("error-calibrate-file", detail);
    let mut lines = text.lines().enumerate().filter(|(_, l)| !l.trim().is_empty());
    let header = lines.next().map_or("", |(_, l)| l);
    let names: Vec<&str> = header.split(',').map(|h| h.split('[').next().unwrap_or("").trim()).collect();
    let place = |kind: &str, id: &str| names.iter().position(|n| n.strip_prefix(kind) == Some(id));
    let motors: Vec<Option<usize>> = machine.motors().iter().map(|m| place("motor.", m.id)).collect();
    let commands: Vec<Option<usize>> = machine.axes().iter().map(|a| place("command.", a.id)).collect();
    let measured: Vec<Option<usize>> = machine.axes().iter().map(|a| place("measured.", a.id)).collect();
    let by_motor = motors.iter().all(Option::is_some);
    if !by_motor && !commands.iter().all(Option::is_some) {
        return Err(bad("motor.<id> / command.<axis>".into()));
    }
    if measured.iter().all(Option::is_none) {
        return Err(bad("measured.<axis>".into()));
    }
    let mut poses = Vec::new();
    for (i, line) in lines {
        let cells: Vec<&str> = line.split(',').map(str::trim).collect();
        let cell = |at: &Option<usize>| -> Result<Option<f64>, ConfigError> {
            match at.and_then(|at| cells.get(at)).filter(|c| !c.is_empty()) {
                None => Ok(None),
                Some(c) => {
                    let v = c.parse().ok().filter(|v: &f64| v.is_finite());
                    v.map(Some).ok_or_else(|| bad(format!("{}: {c}", i + 1)))
                }
            }
        };
        let measured = measured.iter().map(cell).collect::<Result<Vec<_>, _>>()?;
        if measured.iter().all(Option::is_none) {
            continue;
        }
        let wanted = if by_motor { &motors } else { &commands };
        let given: Option<Vec<f64>> = wanted.iter().map(cell).collect::<Result<Vec<_>, _>>()?.into_iter().collect();
        let given = given.ok_or_else(|| bad(format!("{}", i + 1)))?;
        let motors = if by_motor {
            given
        } else {
            let mut q = vec![0.0; machine.motors().len()];
            machine.inverse(&given, &mut q);
            if q.iter().any(|v| !v.is_finite()) {
                return Err(bad(format!("{}", i + 1)));
            }
            q
        };
        poses.push(Pose { motors, measured });
    }
    Ok(poses)
}

/// `n` poses spread evenly over what the machine reaches (Halton's sequence over the axes' ranges, 5 % off their ends),
/// for the measurement: a CSV that `parse` reads once its `measured` columns are filled in.
pub fn plan(entry: &MachineEntry, cfg: &Config, n: usize) -> Result<String, ConfigError> {
    let machine = (entry.build)(&seen_from_outside(entry, cfg))?;
    let (axes, motors) = (machine.axes(), machine.motors());
    let names = |kind: &str, ids: Vec<(&str, &str)>| -> Vec<String> {
        ids.iter().map(|(id, unit)| format!("{kind}.{id}[{unit}]")).collect()
    };
    let ids: Vec<(&str, &str)> = axes.iter().map(|a| (a.id, a.unit)).collect();
    let motor_ids = motors.iter().enumerate();
    let motor_ids = motor_ids.map(|(k, m)| (m.id, if machine.motor_linear(k) { "m" } else { "rad" })).collect();
    let columns = [names("command", ids.clone()), names("motor", motor_ids), names("measured", ids)].concat();
    let mut out = columns.join(",") + "\n";
    for (pose, q) in sampled(&*machine, n)? {
        let cells: Vec<String> = pose.iter().chain(&q).map(|v| format!("{v:.9}")).collect();
        out += &format!("{}{}\n", cells.join(","), ",".repeat(axes.len()));
    }
    Ok(out)
}

/// `n` poses spread evenly over the workspace, each with its motor readings: those of a Halton sequence the machine reaches,
/// 5 % of an axis's range off its ends.
pub(crate) fn sampled(machine: &dyn Machine, n: usize) -> Result<Vec<(Vec<f64>, Vec<f64>)>, ConfigError> {
    const PRIMES: [u32; 10] = [2, 3, 5, 7, 11, 13, 17, 19, 23, 29];
    let halton = |mut i: u32, base: u32| {
        let (mut f, mut r) = (1.0, 0.0);
        while i > 0 {
            f /= f64::from(base);
            r += f * f64::from(i % base);
            i /= base;
        }
        r
    };
    let mut kept = Vec::new();
    // An axis past the tenth stays in the middle.
    for i in 1..=(400 * n as u32) {
        let at = |(k, a): (usize, &AxisInfo)| {
            let share = PRIMES.get(k).map_or(0.5, |p| halton(i, *p));
            a.min + (a.max - a.min) * (0.05 + 0.9 * share)
        };
        let pose: Vec<f64> = machine.axes().iter().enumerate().map(at).collect();
        let mut q = vec![0.0; machine.motors().len()];
        machine.inverse(&pose, &mut q);
        if machine.unreachable(&pose, 0.0).is_some() || q.iter().any(|v| !v.is_finite()) {
            continue;
        }
        kept.push((pose, q));
        if kept.len() == n {
            return Ok(kept);
        }
    }
    Err(ConfigError::Part("error-calibrate-reach", format!("{} / {n}", kept.len())))
}

/// The RMS and the largest of the poses' errors over the axes in `unit`.
fn spread(axes: &[AxisInfo], model: &Model, poses: &[&Pose], unit: &str) -> Option<[f64; 2]> {
    if !poses.iter().any(|p| p.measured.iter().zip(axes).any(|(m, a)| m.is_some() && a.unit == unit)) {
        return None;
    }
    let errors: Vec<f64> = poses
        .iter()
        .map(|p| {
            let of = model.misses(p).into_iter().zip(axes).filter(|(_, a)| a.unit == unit);
            of.filter_map(|(v, _)| v.map(|v| v * v)).sum::<f64>().sqrt()
        })
        .collect();
    let rms = (errors.iter().map(|e| e * e).sum::<f64>() / errors.len() as f64).sqrt();
    Some([rms, errors.iter().copied().fold(0.0, f64::max)])
}

/// Gauss-Newton over the model's parameters: which of them the poses tell apart (the others keep their values), their
/// standard errors. Which they are stays in `basis`, `None` before the first fit.
fn solve(model: &mut Model, poses: &[&Pose], basis: &mut Option<Vec<usize>>) -> Result<Vec<Option<f64>>, ConfigError> {
    let n = model.parameters.len();
    let mut errors = vec![None; n];
    for _ in 0..12 {
        crate::analysis::check_cancelled();
        let rest = model.residuals(poses);
        if rest.iter().any(|r| !r.is_finite()) {
            return Err(ConfigError::Part("error-calibrate-diverged", String::new()));
        }
        let mut columns = vec![Vec::new(); n];
        for i in basis.clone().unwrap_or_else(|| (0..n).collect()) {
            let v = model.values[i];
            let h = step(v);
            model.set(i, v + h)?;
            let moved = model.residuals(poses);
            model.set(i, v)?;
            columns[i] = rest.iter().zip(&moved).map(|(a, b)| (a - b) / h).collect();
        }
        let norm: Vec<f64> = columns.iter().map(|c| c.iter().map(|v| v * v).sum::<f64>().sqrt()).collect();
        let mut gram = vec![vec![0.0; n]; n];
        for a in 0..n {
            for b in 0..n {
                if norm[a] > 1e-9 && norm[b] > 1e-9 {
                    let dot: f64 = columns[a].iter().zip(&columns[b]).map(|(x, y)| x * y).sum();
                    gram[a][b] = dot / (norm[a] * norm[b]);
                }
            }
        }
        let of = basis.get_or_insert_with(|| {
            (0..n).filter(|&j| norm[j] > 1e-9).fold(Vec::new(), |chosen: Vec<usize>, j| {
                let mut trial = chosen.clone();
                trial.push(j);
                let apart = inverse_of(&gram, &trial)
                    .is_some_and(|inv| (0..trial.len()).all(|a| (1.0 - 1e-6..=TOLD_APART).contains(&inv[a][a])));
                if apart { trial } else { chosen }
            })
        });
        if rest.len() <= of.len() {
            return Err(ConfigError::Part("error-calibrate-few", format!("{} / {}", rest.len(), of.len() + 1)));
        }
        let inverse =
            inverse_of(&gram, of).ok_or_else(|| ConfigError::Part("error-calibrate-diverged", String::new()))?;
        let right: Vec<f64> =
            of.iter().map(|&j| columns[j].iter().zip(&rest).map(|(x, r)| x * r).sum::<f64>() / norm[j]).collect();
        let variance = rest.iter().map(|r| r * r).sum::<f64>() / (rest.len() - of.len()) as f64;
        let mut largest = 0.0f64;
        for (a, &j) in of.clone().iter().enumerate() {
            let change = inverse[a].iter().zip(&right).map(|(i, r)| i * r).sum::<f64>() / norm[j];
            errors[j] = Some((variance * inverse[a][a]).sqrt() / norm[j]);
            largest = largest.max((change * norm[j]).abs());
            model.set(j, model.values[j] + change)?;
        }
        if largest < 1e-10 {
            break;
        }
    }
    Ok(errors)
}

/// The calibration from measured poses. `known_frame`: the poses were measured in the machine's own frame, so that it is
/// not fitted; else a zero offset that only moves the whole picture (each axis of a gantry) cannot be told from it.
pub fn fit(entry: &MachineEntry, cfg: &Config, poses: &[Pose], known_frame: bool) -> Result<Calibration, ConfigError> {
    let given = crate::catalog::resolve(entry, cfg)?;
    let cfg = seen_from_outside(entry, &given);
    let checks: Vec<&Pose> = poses.iter().skip(CHECK_EVERY - 1).step_by(CHECK_EVERY).collect();
    let fitted: Vec<&Pose> =
        poses.iter().enumerate().filter(|(i, _)| i % CHECK_EVERY != CHECK_EVERY - 1).map(|(_, p)| p).collect();
    if checks.is_empty() {
        return Err(ConfigError::Part("error-calibrate-few", format!("{} / {CHECK_EVERY}", poses.len())));
    }
    // The frame alone first: without it the config's own error would be that of where the tracker stands.
    let mut model = Model::new(entry, &cfg)?;
    if !known_frame {
        let (first, of) = (first_frame(&model, &fitted), frame_parameters(model.machine.axes()));
        model.values = of.iter().map(|i| first[*i]).collect();
        model.parameters = of.into_iter().map(Parameter::Frame).collect();
        if model.parameters.is_empty() {
            return Err(ConfigError::Part("error-calibrate-axes", String::new()));
        }
        solve(&mut model, &fitted, &mut None)?;
    }
    let axes = model.machine.axes().to_vec();
    let spreads = |model: &Model| {
        ["m", "rad"].map(|unit| [spread(&axes, model, &fitted, unit), spread(&axes, model, &checks, unit)])
    };
    let before = spreads(&model);

    let readings: Vec<&[f64]> = fitted.iter().take(3).map(|p| &p.motors[..]).collect();
    let keys = dimensions(entry, &cfg, &readings, &[])?;
    let motors: Vec<(&'static str, bool)> =
        model.machine.motors().iter().enumerate().map(|(k, m)| (m.id, model.machine.motor_linear(k))).collect();
    let mut add = |parameter, value| {
        model.parameters.push(parameter);
        model.values.push(value);
    };
    // The zeros first: where one cannot be told from a length, the zero is what a controller can take.
    (0..motors.len()).for_each(|k| add(Parameter::Zero(k), 0.0));
    let legs = if model.legs.is_empty() { vec![None] } else { (0..motors.len()).map(Some).collect() };
    for leg in &legs {
        for key in &keys {
            add(Parameter::Length(key.clone(), *leg), key.get(&cfg).unwrap_or(0.0));
        }
    }
    let mut basis = None;
    let mut errors = solve(&mut model, &fitted, &mut basis)?;
    // Places and angles have scatters of their own: weighed by them and fitted again until the weight stays. What the poses
    // tell apart does not change with it: angles that count a hundred times as much as places hide what only these show.
    for _ in 0..10 {
        if !model.weigh(&fitted) {
            break;
        }
        errors = solve(&mut model, &fitted, &mut basis)?;
    }
    let after = spreads(&model);

    let mut found = Findings::new("calibrate-title");
    found.rows.push(Finding::new("poses_fitted", "", fitted.len() as f64, ""));
    found.rows.push(Finding::new("poses_checked", "", checks.len() as f64, ""));
    for (unit, before, after) in [("m", before[0], after[0]), ("rad", before[1], after[1])] {
        let names: [&'static str; 3] = if unit == "m" {
            ["pose_error_before", "pose_error_after", "pose_error_worst"]
        } else {
            ["pose_angle_before", "pose_angle_after", "pose_angle_worst"]
        };
        for (of, b, a) in [("fit", before[0], after[0]), ("check", before[1], after[1])] {
            let (Some(b), Some(a)) = (b, a) else { continue };
            found.rows.push(Finding::new(names[0], of, b[0], unit));
            let row = Finding::new(names[1], of, a[0], unit);
            // On the poses kept out the fit has to be the better one, or it only learnt the noise.
            found.rows.push(if of == "check" { row.at_most(b[0]) } else { row });
            found.rows.push(Finding::new(names[2], of, a[1], unit));
        }
    }
    // Kept out of the fit and yet no better: the values found are not the machine's.
    let rejected = found.rows.iter().any(|r| r.ok == Some(false));
    let mut config = given.clone();
    let mut means: Vec<(Key, f64, usize, f64)> = Vec::new();
    let mut unknown = [Vec::new(), Vec::new(), Vec::new()];
    for ((p, value), error) in model.parameters.iter().zip(&model.values).zip(&errors) {
        let (quantity, of, unit) = match p {
            Parameter::Frame(i) if *i < 3 => ("frame_shift", ["x", "y", "z"][*i].to_string(), "m"),
            Parameter::Frame(i) => ("frame_turn", ["x", "y", "z"][*i - 3].to_string(), "rad"),
            Parameter::Zero(k) => ("zero_offset", motors[*k].0.to_string(), if motors[*k].1 { "m" } else { "rad" }),
            Parameter::Length(key, leg) => {
                let of = leg.map_or(key.name(), |k| format!("{} {}", key.name(), motors[k].0));
                // One the poses do not show stays as the config has it, without an error.
                let square = error.map_or(0.0, |e| e * e);
                match means.iter_mut().find(|m| m.0 == *key) {
                    Some(m) => (m.1, m.2, m.3) = (m.1 + value, m.2 + 1, m.3 + square),
                    None => means.push((key.clone(), *value, 1, square)),
                }
                ("dimension", of, key.unit())
            }
        };
        let Some(error) = error else {
            unknown[match p {
                Parameter::Frame(_) => 0,
                Parameter::Zero(_) => 1,
                Parameter::Length(..) => 2,
            }]
            .push(of);
            continue;
        };
        found.rows.push(Finding::new(quantity, of.clone(), *value, unit).with_error(*error));
        if let Parameter::Length(key, _) = p {
            let change = value - key.get(&cfg).unwrap_or(0.0);
            found.rows.push(Finding::new("dimension_change", of, change, unit).with_error(*error));
        }
    }
    let mut within = Vec::new();
    for (key, sum, n, squares) in means.into_iter().filter(|_| !rejected) {
        let (mean, error) = (sum / n as f64, squares.sqrt() / n as f64);
        // Written all the same: the values were fitted together, one of them left out would spoil the others.
        if (mean - key.get(&cfg).unwrap_or(mean)).abs() < error {
            within.push(key.name());
        }
        key.set(&mut config, mean)?;
    }
    (entry.build)(&config)?;
    let keys = ["calibrate-not-told-frame", "calibrate-not-told-zeros", "calibrate-not-told-apart"];
    for (key, names) in keys.into_iter().zip(unknown).filter(|(_, names)| !names.is_empty()) {
        found.note(key, names.join(", "));
    }
    let mut misses: Vec<(f64, usize)> = poses
        .iter()
        .enumerate()
        .map(|(i, p)| (model.residuals(&[p]).iter().map(|v| v * v).sum::<f64>().sqrt(), i + 1))
        .collect();
    misses.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Of evenly noisy poses the worst of some hundred is about three times the middle one.
    if let Some(&(worst, pose)) = misses.last()
        && worst > (5.0 * misses[misses.len() / 2].0).max(1e-6)
    {
        found.note("calibrate-outlier", pose.to_string());
    }
    if rejected {
        found.note("calibrate-rejected", "");
    }
    if !within.is_empty() {
        found.note("calibrate-within-error", within.join(", "));
    }
    if !model.legs.is_empty() {
        found.note("calibrate-legs", "");
    }
    found.note("calibrate-zero-use", "");
    Ok(Calibration { findings: found, config })
}

/// Where the measuring frame roughly lies, for Gauss-Newton to start from: the turn that brings the modelled places
/// onto the measured ones best (Horn's quaternion, by power iteration), then their middles onto each other. Nothing where a
/// place was not measured whole or the machine has no x, y, z.
fn first_frame(model: &Model, poses: &[&Pose]) -> Vec<f64> {
    use crate::rigid::{exp, mul};
    let place = places(model.machine.axes(), ["x", "y", "z"], "m");
    if place.iter().flatten().count() < 2 {
        return vec![0.0; 6];
    }
    let pairs: Option<Vec<([f64; 3], [f64; 3])>> = poses
        .iter()
        .map(|p| {
            let tool = model.forward(&p.motors);
            // An axis the machine does not have is 0 on both sides: the turn found then lies in the other two's plane.
            let mut seen = [0.0; 3];
            for (v, i) in seen.iter_mut().zip(place) {
                *v = i.map_or(Some(0.0), |i| p.measured[i])?;
            }
            Some((place.map(|i| i.map_or(0.0, |i| tool[i])), seen))
        })
        .collect();
    let Some(pairs) = pairs else { return vec![0.0; 6] };
    let n = pairs.len() as f64;
    let middle = |of: fn(&([f64; 3], [f64; 3])) -> [f64; 3]| -> [f64; 3] {
        std::array::from_fn(|k| pairs.iter().map(|p| of(p)[k]).sum::<f64>() / n)
    };
    let (a, b) = (middle(|p| p.0), middle(|p| p.1));
    let mut s = [[0.0; 3]; 3];
    for (p, q) in &pairs {
        for (i, row) in s.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v += (p[i] - a[i]) * (q[j] - b[j]);
            }
        }
    }
    let m = [
        [s[0][0] + s[1][1] + s[2][2], s[1][2] - s[2][1], s[2][0] - s[0][2], s[0][1] - s[1][0]],
        [s[1][2] - s[2][1], s[0][0] - s[1][1] - s[2][2], s[0][1] + s[1][0], s[2][0] + s[0][2]],
        [s[2][0] - s[0][2], s[0][1] + s[1][0], s[1][1] - s[0][0] - s[2][2], s[1][2] + s[2][1]],
        [s[0][1] - s[1][0], s[2][0] + s[0][2], s[1][2] + s[2][1], s[2][2] - s[0][0] - s[1][1]],
    ];
    // Shifted by its size, the largest eigenvalue is the one of the largest amount.
    let shift: f64 = m.iter().flatten().map(|v| v * v).sum::<f64>().sqrt().max(1e-30);
    let mut q = [1.0, 0.1, 0.1, 0.1];
    for _ in 0..2000 {
        let next: [f64; 4] = std::array::from_fn(|i| shift * q[i] + (0..4).map(|j| m[i][j] * q[j]).sum::<f64>());
        let length = next.iter().map(|v| v * v).sum::<f64>().sqrt();
        q = next.map(|v| v / length);
    }
    let q = if q[0] < 0.0 { q.map(|v| -v) } else { q };
    let sine = (q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    let angle = 2.0 * sine.atan2(q[0]);
    let turn = if sine > 1e-12 { [q[1], q[2], q[3]].map(|v| v / sine * angle) } else { [0.0; 3] };
    let turned = mul(&exp(turn), a);
    vec![b[0] - turned[0], b[1] - turned[1], b[2] - turned[2], turn[0], turn[1], turn[2]]
}
