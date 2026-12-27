//! How far the tool stands off because no part is made or fitted exactly to its drawing: the config's `[tolerances]` on the
//! dimensions, the motors' zeros, the drives' pitch and the axes' lean and straightness, carried to the tool pose.
//!
//! Two ways to the same figure. Monte Carlo builds the machine again and again with every dimension drawn from its
//! tolerance, sends the motors to the angles the controller has worked out from the drawing, and looks where the tool is.
//! The linear sum takes the slope J of the tool over each error alone: sigma^2 = sum (J_i sigma_i)^2. It shows what matters
//! most, checks the first way, and is the error budget's bar (`Geometry::spread`).
//!
//! The dimensions are those `calibrate` finds: every length and angle of the config that moves the tool, on a machine whose
//! motors each drive a leg of their own one per leg. A dimension that only scales a motor's reading is no length to be made
//! but the size of a pulley, pinion or lead: there the pitch error stands in its place, one per motor. One that only
//! shifts the readings (a rail's stroke) is where the axis is set to its zero, and that has a tolerance of its own.
//!
//! A robot out of a URDF file has no lengths in its config; there every joint's place against the one before has one tolerance,
//! and the flange's against the last joint.
//!
//! On a parallel machine the lengths of the config place a leg's joints in some directions only. In the others
//! (`sim_core::Leg`) each fitted part has the tolerance of a joint's place, and an arm's axis or a carriage's rail that of
//! being square. Either counts by its part along the leg, which is what the leg's drive would have to make up for: with n
//! the unit vector from the leg's upper joint to its lower, d the joint's error and s the travel along n that a unit of the
//! motor's reading gives, the tool stands as if the motor stood n . d / s further.
//!
//! An error is taken against the machine's own frame, with the axes' lean, bow and pitch measured from the axis's zero.
//! What a robot is taught at the place is free of the part that does not change with the pose.

use crate::analysis::{check_cancelled, on_all_cores};
use crate::calibrate::{Key, Model, Parameter, Pose, dimensions, forward_slopes, places, sampled, seen_from_outside};
use crate::finding::{Finding, Findings};
use crate::learn::Ways;
use crate::parts::unit;
use crate::practice::{choice, number};
use crate::rigid::{exp, log, matmul, transpose};
use sim_core::{Config, ConfigError, Leg, Machine, MachineEntry};
use std::f64::consts::{FRAC_PI_2, TAU};

/// The accuracy classes for lengths, `tolerances.class`: ISO 2768-1 fine, medium, coarse, very coarse.
pub const CLASSES: [&str; 4] = ["f", "m", "c", "v"];
pub const DISTRIBUTIONS: [&str; 2] = ["normal", "uniform"];
/// The permissible deviation, mm, up to each length, mm, as amesweb.info gives ISO 2768-1:1989, table 1. Where the table
/// has none (v up to 3 mm, f over 2 m) the nearest that it has. It ends at 4 m.
const LENGTHS: [(f64, [f64; 4]); 8] = [
    (3.0, [0.05, 0.1, 0.2, 0.5]),
    (6.0, [0.05, 0.1, 0.3, 0.5]),
    (30.0, [0.1, 0.2, 0.5, 1.0]),
    (120.0, [0.15, 0.3, 0.8, 1.5]),
    (400.0, [0.2, 0.5, 1.2, 2.5]),
    (1000.0, [0.3, 0.8, 2.0, 4.0]),
    (2000.0, [0.5, 1.2, 3.0, 6.0]),
    (4000.0, [2.0, 2.0, 4.0, 8.0]),
];
/// Monte Carlo and the linear sum are said to differ from here on.
const DIFFER: f64 = 0.05;
/// Causes shown by name; the others are summed.
const SHOWN: usize = 12;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// Poses over the workspace, besides the one the cycle starts at.
    pub poses: usize,
    /// Machines drawn.
    pub samples: usize,
    pub seed: u64,
}

impl Default for Settings {
    fn default() -> Self {
        Self { poses: 20, samples: 2000, seed: 1 }
    }
}

/// The tolerance of a length of `nominal` m in class `class`, m, and whether the standard's table has it. Beyond the table's
/// 4 m its last row grows with the length: more than the rows before grow (from 2 to 4 m by 1.67 in class m), so on the
/// safe side.
pub fn of_length(class: usize, nominal: f64) -> (f64, bool) {
    let mm = 1e3 * nominal.abs();
    let last = LENGTHS[LENGTHS.len() - 1];
    let (up_to, row) = *LENGTHS.iter().find(|(up_to, _)| mm <= *up_to + 1e-9).unwrap_or(&last);
    let beyond = mm > up_to + 1e-9;
    let blank = (class == 0 && up_to > 2000.0) || (class == 3 && up_to <= 3.0);
    (1e-3 * row[class] * if beyond { mm / up_to } else { 1.0 }, !beyond && !blank)
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Source {
    /// A value of the model: a dimension or a zero. Where the machine refuses it on one side of the nominal value (a
    /// distance of 0 cannot be less), the error lies on the other.
    Value { at: usize, one_sided: bool },
    /// Motor k's reading, relative to its travel from zero.
    Pitch(usize),
    /// Axis `of` leans towards axis `to`.
    Lean { of: usize, to: usize, zero: f64 },
    /// Axis `of` runs in a bow towards axis `to`: a sine or a cosine over its travel, so that the spread is the same all
    /// along it.
    Bow { of: usize, to: usize, from: f64, travel: f64, turned: bool },
    /// A joint stands off its place against the one before, along x, y or z: it moves the tool as far in every pose.
    Shift(usize),
    /// The axis of joint k leans, about one of two lines square to it.
    Tilt { motor: usize, about: usize },
    /// A part of leg `leg` (`Machine::leg_lines`) is off.
    Leg { leg: usize, part: LegPart },
}

/// What of a leg is off, by its place in the lists of `sim_core::Leg`.
#[derive(Debug, Clone, Copy, PartialEq)]
enum LegPart {
    Top(usize),
    Foot(usize),
    Lean(usize),
}

struct Cause {
    source: Source,
    /// Its finding, and what it is of.
    quantity: &'static str,
    of: String,
    /// The standard deviation, in the source's own unit.
    sigma: f64,
}

/// A pose of the tool and the motor readings the controller sends for it; per joint that turns the tool about an axis, the
/// tool's place from the axis's nearest point and two directions square to the axis; per leg `along_legs`.
struct Place {
    pose: Vec<f64>,
    motors: Vec<f64>,
    joints: Vec<Option<[[f64; 3]; 3]>>,
    legs: Vec<LegPull>,
}

/// A leg at a pose, and how far its motor's reading goes per metre that its upper joint is off along the leg.
struct LegPull {
    leg: Leg,
    per_m: [f64; 3],
}

impl LegPull {
    /// What the motor's reading would have to be more by for the same tool pose, per unit of `part`'s error.
    fn of(&self, part: LegPart) -> f64 {
        let along = |v: [f64; 3]| self.per_m.iter().zip(&v).map(|(a, b)| a * b).sum::<f64>();
        match part {
            LegPart::Top(i) => along(self.leg.top_off[i]),
            LegPart::Foot(i) => -along(self.leg.foot_off[i]),
            LegPart::Lean(i) => {
                let arm = std::array::from_fn(|k| self.leg.top[k] - self.leg.pivot[k]);
                along(cross(self.leg.leans[i], arm))
            }
        }
    }
}

/// The legs of `machine` at the tool pose `pose`. The leg's lower joint moves with the tool by F, its motor by f, over the tool's
/// axes; n . F = s f in each of them, which gives s, the travel along the leg per unit of the motor's reading.
fn along_legs(machine: &dyn Machine, pose: &[f64]) -> Vec<LegPull> {
    const H: f64 = 1e-6;
    let legs = machine.leg_lines(pose);
    if legs.is_empty() {
        return Vec::new();
    }
    let at = |j: usize, h: f64| {
        let (mut pose, mut motors) = (pose.to_vec(), vec![0.0; machine.motors().len()]);
        pose[j] += h;
        machine.inverse(&pose, &mut motors);
        (machine.leg_lines(&pose), motors)
    };
    let moved: Vec<_> = (0..pose.len()).map(|j| (at(j, H), at(j, -H))).collect();
    let pull = |(i, leg): (usize, Leg)| {
        let line: [f64; 3] = std::array::from_fn(|k| leg.foot[k] - leg.top[k]);
        let n = line.map(|v| v / norm(&line));
        let (mut both, mut square) = (0.0, 0.0);
        for ((up, q_up), (down, q_down)) in &moved {
            let (Some(up), Some(down)) = (up.get(i), down.get(i)) else { continue };
            let foot: f64 = (0..3).map(|k| n[k] * (up.foot[k] - down.foot[k])).sum();
            let motor = q_up[leg.motor] - q_down[leg.motor];
            if motor.is_finite() {
                (both, square) = (both + foot * motor, square + motor * motor);
            }
        }
        // n . F = s f by least squares: s = both / square.
        let per_m = if both == 0.0 { [0.0; 3] } else { n.map(|v| v * square / both) };
        LegPull { leg, per_m }
    };
    legs.into_iter().enumerate().map(pull).collect()
}

/// The machine with its tolerances.
pub struct Geometry<'a> {
    entry: &'a MachineEntry,
    cfg: Config,
    nominal: Vec<f64>,
    parameters: Vec<Parameter>,
    causes: Vec<Cause>,
    uniform: bool,
    notes: Vec<(&'static str, String)>,
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// How the tool moves and turns with motor k: m and rad per unit of its reading.
fn motion(machine: &dyn Machine, motors: &[f64], k: usize, slopes: &[Vec<f64>]) -> [[f64; 3]; 2] {
    const H: f64 = 1e-5;
    let axes = machine.axes();
    let column = |ids, unit| places(axes, ids, unit).map(|i| i.map_or(0.0, |i| slopes[i][k]));
    let moves = column(["x", "y", "z"], "m");
    if let [Some(a), Some(b), Some(c)] = places(axes, ["rx", "ry", "rz"], "rad") {
        let at = |h: f64| {
            let (mut q, mut tool) = (motors.to_vec(), vec![0.0; axes.len()]);
            q[k] += h;
            machine.forward(&q, &mut tool);
            exp([tool[a], tool[b], tool[c]])
        };
        return [moves, log(&matmul(&at(H), &transpose(&at(-H)))).map(|w| w / (2.0 * H))];
    }
    let mut turns = column(["rx", "ry", "rz"], "rad");
    if let Some(c) = axes.iter().position(|a| a.id == "c" && a.unit == "rad") {
        turns[2] = slopes[c][k];
    }
    [moves, turns]
}

impl<'a> Geometry<'a> {
    /// `cfg` with its parts resolved.
    pub fn new(entry: &'a MachineEntry, cfg: &Config) -> Result<Self, ConfigError> {
        let cfg = seen_from_outside(entry, cfg);
        let mut model = Model::new(entry, &cfg)?;
        let axes = model.machine.axes().to_vec();
        let poses = sampled(&*model.machine, 8)?;
        let readings: Vec<&[f64]> = poses.iter().map(|p| &p.1[..]).collect();
        let slopes: Vec<Vec<Vec<f64>>> = readings.iter().map(|q| forward_slopes(&*model.machine, q)).collect();
        let motors: Vec<&'static str> = model.machine.motors().iter().map(|m| m.id).collect();

        let class = choice(&cfg, "tolerances.class", &CLASSES)?;
        let uniform = choice(&cfg, "tolerances.distribution", &DISTRIBUTIONS)? == 1;
        let spread = if uniform { 3f64.sqrt() } else { 3.0 };
        let least = |key: &str| number(&cfg, &format!("tolerances.{key}"), 0.0);
        let own = own_tolerances(&cfg)?;
        let is_own = |key: &Key| own.iter().any(|(n, _)| *n == key.path || *n == key.name());
        let pitch = least("pitch_m_per_m")?;
        let square = least("squareness_rad")?;
        let straight = least("straightness_m_per_m")?;
        let mut causes: Vec<Cause> = Vec::new();
        let mut add = |source, quantity, of: String, tolerance: f64| {
            if tolerance > 0.0 {
                causes.push(Cause { source, quantity, of, sigma: tolerance / spread });
            }
        };

        // The dimensions, and which of them only scale the motors' readings.
        let mut pitched: Vec<Option<f64>> = vec![None; motors.len()];
        let mut lengths = Vec::new();
        let (mut unnamed, mut off_table) = (Vec::new(), Vec::new());
        for key in dimensions(entry, &cfg, &readings, &point_lists(&cfg)?)? {
            match alike(entry, &cfg, &key, &poses)? {
                Alike::Scales(of) => {
                    let v = key.get(&cfg).unwrap_or(0.0).abs();
                    let per_turn = if key.path.ends_with("lead_m") { v / TAU } else { v };
                    let known = ["lead_m", "radius_m"].iter().any(|u| key.path.ends_with(u));
                    for k in of {
                        if known || pitched[k].is_none() {
                            pitched[k] = Some(if known { per_turn } else { f64::NAN });
                        }
                    }
                }
                // Where the axis is set to its zero counts, not where the drawing has it, unless the config says otherwise.
                Alike::Shifts if !is_own(&key) => {}
                // The classes start at half a millimetre: a foil's thickness is its maker's to say.
                _ if key.unit() == "m" && (1e-9..5e-4).contains(&key.size(&cfg)) && !is_own(&key) => {
                    unnamed.push(key.name());
                }
                _ => lengths.push(key),
            }
        }
        (0..motors.len()).filter(|k| model.machine.motor_linear(*k)).for_each(|k| pitched[k] = Some(1.0));
        if let Some(unknown) =
            own.iter().find(|(name, _)| !lengths.iter().any(|k| k.path == *name || k.name() == *name))
        {
            return Err(ConfigError::Part("error-tolerance-of", unknown.0.clone()));
        }
        let legs = if model.legs.is_empty() { vec![None] } else { (0..motors.len()).map(Some).collect() };
        for leg in &legs {
            for key in &lengths {
                let nominal = key.get(&cfg).unwrap_or(0.0);
                let given = own.iter().find(|(n, _)| *n == key.name()).or(own.iter().find(|(n, _)| *n == key.path));
                let tolerance = match (given, key.unit()) {
                    (Some((_, t)), _) => *t,
                    // A toothed or wound part holds its pitch, and with it its size.
                    (None, "m") if wound(key) => pitch * nominal.abs(),
                    (None, "m") => {
                        let (tolerance, in_table) = of_length(class, key.size(&cfg));
                        if !in_table && !off_table.contains(&key.name()) {
                            off_table.push(key.name());
                        }
                        tolerance
                    }
                    (None, unit) => {
                        let angle = least("angle_rad")?;
                        if unit == "rad" { angle } else { angle.to_degrees() }
                    }
                };
                let at = model.parameters.len();
                model.parameters.push(Parameter::Length(key.clone(), *leg));
                model.values.push(nominal);
                let mut fits = |v: f64| {
                    let fits = model.set(at, v).is_ok();
                    model.values[at] = nominal;
                    fits
                };
                let (up, down) = (fits(nominal + tolerance), fits(nominal - tolerance));
                if !up {
                    return Err(ConfigError::Part("error-tolerance-build", key.name()));
                }
                model.set(at, nominal)?;
                add(Source::Value { at, one_sided: !down }, "tolerance_share_dimension", key.name(), tolerance);
            }
        }

        // A motor that moves the tool the same way everywhere drives a straight axis.
        let column = |i: usize, k: usize| -> Vec<f64> { slopes[i].iter().map(|row| row[k]).collect() };
        let even: Vec<bool> = (0..motors.len())
            .map(|k| {
                let first = column(0, k);
                (1..slopes.len()).all(|i| {
                    let off: Vec<f64> = column(i, k).iter().zip(&first).map(|(a, b)| a - b).collect();
                    norm(&off) <= 1e-4 * norm(&first)
                })
            })
            .collect();
        let part = |k: usize, unit: &str| {
            norm(&column(0, k).iter().zip(&axes).filter(|(_, a)| a.unit == unit).map(|(v, _)| *v).collect::<Vec<_>>())
        };
        let turns = |k: usize| motion(&*model.machine, readings[0], k, &slopes[0])[1];
        let (zero_m, zero_rad) = (least("zero_m")?, least("zero_rad")?);
        for (k, id) in motors.iter().enumerate() {
            let ratio = crate::catalog::motor_config(&cfg, id)?.f64("gearbox.ratio").unwrap_or(1.0);
            let zero = match pitched[k].filter(|t| t.is_finite()) {
                _ if even[k] && part(k, "m") > 0.0 => zero_m / part(k, "m"),
                _ if even[k] && part(k, "rad") > 0.0 => zero_rad / part(k, "rad"),
                Some(1.0) if model.machine.motor_linear(k) => zero_m,
                Some(per_rad) => zero_m * ratio / per_rad,
                None if model.legs.is_empty() && norm(&turns(k)) > 1e-9 => zero_rad / norm(&turns(k)),
                None => zero_rad * ratio,
            };
            let at = model.parameters.len();
            model.parameters.push(Parameter::Zero(k));
            model.values.push(0.0);
            add(Source::Value { at, one_sided: false }, "tolerance_share_zero", id.to_string(), zero);
            if pitched[k].is_some() {
                add(Source::Pitch(k), "tolerance_share_pitch", id.to_string(), pitch);
            }
        }

        // The straight axes against each other and against those that are not, and their guides.
        let xyz: Vec<usize> = places(&axes, ["x", "y", "z"], "m").into_iter().flatten().collect();
        let is_straight = |a: usize| {
            let mut of = (0..motors.len()).filter(|k| slopes[0][a][*k].abs() > 1e-9 * part(*k, "m")).peekable();
            of.peek().is_some() && of.all(|k| even[k])
        };
        for (i, &of) in xyz.iter().enumerate().filter(|(_, a)| is_straight(**a)) {
            let (from, travel) = (axes[of].min, axes[of].max - axes[of].min);
            for (j, &to) in xyz.iter().enumerate().filter(|(j, _)| *j != i) {
                // Two straight axes are out of square once, not each towards the other.
                if j < i || !is_straight(to) {
                    // From where its motors read 0, as their pitch errors.
                    let read: f64 = slopes[0][of].iter().zip(readings[0]).map(|(slope, q)| slope * q).sum();
                    let zero = poses[0].0[of] - read;
                    let name = format!("{}-{}", axes[of].id, axes[to].id);
                    add(Source::Lean { of, to, zero }, "tolerance_share_square", name, square);
                }
                for turned in [false, true] {
                    let name = format!("{} ({})", axes[of].id, axes[to].id);
                    // The band is from peak to peak.
                    let half = 0.5 * straight * travel;
                    add(Source::Bow { of, to, from, travel, turned }, "tolerance_share_straight", name, half);
                }
            }
        }
        // A joint that moves the tool about its axis and not along it: not a parallel machine's motor.
        let turning = |k: usize| {
            readings.iter().zip(&slopes).all(|(q, s)| {
                let [v, w] = motion(&*model.machine, q, k, s);
                let along: f64 = v.iter().zip(&w).map(|(a, b)| a * b).sum();
                norm(&w) > 1e-9 && along.abs() <= 1e-6 * norm(&w) * (norm(&v) + 1e-3)
            })
        };
        let joint = least("joint_place_m")?;
        // A robot out of a URDF file has its lengths there and not in the config.
        let places_unknown = model.legs.is_empty()
            && (lengths.is_empty() || cfg.get("arm.urdf_file").is_ok_and(|f| f.as_str() != Some("")));
        // The legs of a parallel machine: what of them moves the tool, at any of the poses.
        let pulls: Vec<Vec<LegPull>> = poses.iter().map(|p| along_legs(&*model.machine, &p.0)).collect();
        for (i, LegPull { leg, .. }) in pulls[0].iter().enumerate() {
            let parts = |n: usize, part: fn(usize) -> LegPart| (0..n).map(part);
            let places = parts(leg.top_off.len(), LegPart::Top).chain(parts(leg.foot_off.len(), LegPart::Foot));
            let places = places.map(|part| (part, "tolerance_share_place", joint));
            let leans = parts(leg.leans.len(), LegPart::Lean).map(|part| (part, "tolerance_share_tilt", square));
            for (part, quantity, tolerance) in places.chain(leans) {
                let moves = |p: &Vec<LegPull>| p.get(i).is_some_and(|l| l.of(part).abs() > 1e-9 * norm(&l.per_m));
                if pulls.iter().any(moves) {
                    add(Source::Leg { leg: i, part }, quantity, motors[leg.motor].to_string(), tolerance);
                }
            }
        }
        let mut placed = false;
        let mut lean_unknown = Vec::new();
        for (k, id) in motors.iter().enumerate().filter(|(k, _)| !even[*k]) {
            if places_unknown {
                placed = true;
                (0..3).for_each(|i| add(Source::Shift(i), "tolerance_share_place", id.to_string(), joint));
            }
            if pulls[0].iter().any(|l| l.leg.motor == k) {
                continue;
            }
            if !model.legs.is_empty() || !turning(k) {
                lean_unknown.push(id.to_string());
                continue;
            }
            for about in 0..2 {
                add(Source::Tilt { motor: k, about }, "tolerance_share_tilt", id.to_string(), square);
            }
        }

        // The last link too: the flange off its place against the last joint.
        if placed {
            (0..3).for_each(|i| add(Source::Shift(i), "tolerance_share_place", "tool".into(), joint));
        }

        let mut notes = Vec::new();
        let mut assumed = Vec::new();
        for (key, used) in [
            ("class", lengths.iter().any(|k| k.unit() == "m" && !wound(k) && !is_own(k))),
            ("angle_rad", lengths.iter().any(|k| k.unit() != "m" && !is_own(k))),
            ("joint_place_m", causes.iter().any(|c| c.quantity == "tolerance_share_place")),
            ("zero_m", (0..motors.len()).any(|k| pitched[k].is_some() || (even[k] && part(k, "m") > 0.0))),
            ("zero_rad", (0..motors.len()).any(|k| pitched[k].is_none() && !(even[k] && part(k, "m") > 0.0))),
            ("pitch_m_per_m", pitched.iter().any(Option::is_some) || lengths.iter().any(wound)),
            (
                "squareness_rad",
                causes.iter().any(|c| ["tolerance_share_square", "tolerance_share_tilt"].contains(&c.quantity)),
            ),
            ("straightness_m_per_m", causes.iter().any(|c| matches!(c.source, Source::Bow { .. }))),
        ] {
            if used && cfg.get(&format!("tolerances.{key}")).is_err() {
                assumed.push(key);
            }
        }
        if !assumed.is_empty() {
            notes.push(("tolerances-assumed", assumed.join(", ")));
        }
        if !lean_unknown.is_empty() {
            notes.push(("tolerances-no-lean", lean_unknown.join(", ")));
        }
        if !unnamed.is_empty() {
            notes.push(("tolerances-too-small", unnamed.join(", ")));
        }
        if !off_table.is_empty() {
            notes.push(("tolerances-off-table", off_table.join(", ")));
        }
        if lengths.is_empty() && !placed && !lean_unknown.is_empty() {
            notes.push(("tolerances-no-dimensions", String::new()));
        }
        let (nominal, parameters) = (model.values.clone(), model.parameters.clone());
        drop(model);
        Ok(Self { entry, cfg, nominal, parameters, causes, uniform, notes })
    }

    fn model(&self) -> Result<Model<'_>, ConfigError> {
        let mut model = Model::new(self.entry, &self.cfg)?;
        (model.parameters, model.values) = (self.parameters.clone(), self.nominal.clone());
        Ok(model)
    }

    /// The place of the tool at the motor readings `motors`.
    fn place(&self, machine: &dyn Machine, motors: Vec<f64>) -> Place {
        let mut pose = vec![0.0; machine.axes().len()];
        machine.forward(&motors, &mut pose);
        let slopes = forward_slopes(machine, &motors);
        let joints = (0..motors.len()).map(|k| {
            let tilts = |c: &Cause| matches!(c.source, Source::Tilt { motor, .. } if motor == k);
            self.causes.iter().any(tilts).then(|| {
                let [v, w] = motion(machine, &motors, k, &slopes);
                let (size, square) = (norm(&w), norm(&w).powi(2));
                // v = w x arm with the arm square to w.
                let arm = cross(v, w).map(|x| x / square);
                let along = w.map(|x| x / size);
                let far = if along[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
                let first = cross(along, far);
                let first = first.map(|x| x / norm(&first));
                [arm, first, cross(along, first)]
            })
        });
        let joints = joints.collect();
        let legs = along_legs(machine, &pose);
        Place { pose, motors, joints, legs }
    }

    /// The tool less where it should be, with the errors `drawn`; the model has its values from them (`apply`).
    fn off(&self, model: &Model, drawn: &[f64], place: &Place) -> Vec<f64> {
        let mut motors = place.motors.clone();
        for (c, e) in self.causes.iter().zip(drawn) {
            match c.source {
                Source::Pitch(k) => motors[k] += e * place.motors[k],
                Source::Leg { leg, part } => {
                    if let Some(l) = place.legs.get(leg) {
                        motors[l.leg.motor] += e * l.of(part);
                    }
                }
                _ => {}
            }
        }
        let measured = place.pose.iter().map(|v| Some(*v)).collect();
        let mut out: Vec<f64> =
            model.misses(&Pose { motors, measured }).into_iter().map(|m| -m.unwrap_or(0.0)).collect();
        let axes = model.machine.axes();
        for (c, e) in self.causes.iter().zip(drawn).filter(|(_, e)| **e != 0.0) {
            match c.source {
                Source::Value { .. } | Source::Pitch(_) | Source::Leg { .. } => {}
                Source::Lean { of, to, zero } => out[to] += e * (place.pose[of] - zero),
                Source::Bow { of, to, from, travel, turned } => {
                    let phase = TAU * (place.pose[of] - from) / travel + if turned { FRAC_PI_2 } else { 0.0 };
                    out[to] += e * phase.sin();
                }
                Source::Shift(k) => places(axes, ["x", "y", "z"], "m")[k].into_iter().for_each(|i| out[i] += e),
                Source::Tilt { motor, about } => {
                    let Some(joint) = place.joints[motor] else { continue };
                    let turn = joint[1 + about].map(|x| x * e);
                    let moved = cross(turn, joint[0]);
                    for (i, k) in places(axes, ["x", "y", "z"], "m").into_iter().zip(0..) {
                        i.into_iter().for_each(|i| out[i] += moved[k]);
                    }
                    for (i, k) in places(axes, ["rx", "ry", "rz"], "rad").into_iter().zip(0..) {
                        i.into_iter().for_each(|i| out[i] += turn[k]);
                    }
                    if let Some(c) = axes.iter().position(|a| a.id == "c" && a.unit == "rad") {
                        out[c] += turn[2];
                    }
                }
            }
        }
        out
    }

    /// Gives the model the dimensions and zeros of `drawn`.
    fn apply(&self, model: &mut Model, drawn: &[f64]) -> Result<(), ConfigError> {
        let mut values = self.nominal.clone();
        for (c, e) in self.causes.iter().zip(drawn) {
            if let Source::Value { at, one_sided } = c.source {
                values[at] += if one_sided { e.abs() } else { *e };
            }
        }
        model.set_all(values)
    }

    /// Per cause, what one standard deviation of it moves the tool by at each place.
    fn slopes(&self, spots: &[Place]) -> Result<Vec<Vec<Vec<f64>>>, ConfigError> {
        let of = |i: usize| -> Result<Vec<Vec<f64>>, ConfigError> {
            let (mut model, mut drawn) = (self.model()?, vec![0.0; self.causes.len()]);
            let mut at = |e: f64| -> Result<Vec<Vec<f64>>, ConfigError> {
                drawn[i] = e;
                self.apply(&mut model, &drawn)?;
                Ok(spots.iter().map(|p| self.off(&model, &drawn, p)).collect())
            };
            let sigma = self.causes[i].sigma;
            // One-sided: |e| has no slope at 0, but its square has the mean that the variance needs.
            if matches!(self.causes[i].source, Source::Value { one_sided: true, .. }) {
                return at(sigma);
            }
            let (up, down) = (at(sigma)?, at(-sigma)?);
            let half = |(a, b): (Vec<f64>, Vec<f64>)| a.iter().zip(&b).map(|(a, b)| 0.5 * (a - b)).collect();
            Ok(up.into_iter().zip(down).map(half).collect())
        };
        on_all_cores(self.causes.len(), of).into_iter().collect()
    }

    /// The rms of the tool's error along `direction` that the tolerances make at `pose` of `machine`, by the linear sum. The
    /// direction and the pose are as the error budget has them (`Ways`).
    pub(crate) fn spread(&self, machine: &dyn Machine, pose: &[f64], direction: &[f64]) -> Result<f64, ConfigError> {
        let model = self.model()?;
        let mut motors = vec![0.0; machine.motors().len()];
        machine.inverse(pose, &mut motors);
        let spot = self.place(&*model.machine, motors);
        let (own, ids) = (model.machine.axes(), |m: &dyn Machine| m.axes().iter().map(|a| a.id).collect::<Vec<_>>());
        let same = ids(machine) == ids(&*model.machine);
        let ways = Ways::new(machine, pose);
        let xyz = places(own, ["x", "y", "z"], "m");
        let slopes = self.slopes(std::slice::from_ref(&spot))?;
        let along = slopes.iter().map(|s| {
            let way = if same { ways.of(pose, &s[0]) } else { xyz.map(|i| i.map_or(0.0, |i| s[0][i])).to_vec() };
            way.iter().zip(direction).map(|(a, b)| a * b).sum::<f64>()
        });
        Ok(along.map(|a| a * a).sum::<f64>().sqrt())
    }

    /// The errors of machine `n`.
    fn draw(&self, seed: u64, n: usize) -> Vec<f64> {
        let one = |(i, c): (usize, &Cause)| {
            let (a, b) = (unit(seed, 2 * i as u64, n as u64), unit(seed, 2 * i as u64 + 1, n as u64));
            let e = if self.uniform {
                3f64.sqrt() * (2.0 * a - 1.0)
            } else {
                (-2.0 * (1.0 - a).ln()).sqrt() * (TAU * b).cos()
            };
            c.sigma * e
        };
        self.causes.iter().enumerate().map(one).collect()
    }
}

/// The dotted paths of the lists of points, as `Config::number_keys` has those of the numbers.
fn point_lists(cfg: &Config) -> Result<Vec<String>, ConfigError> {
    fn walk(prefix: &str, table: &toml::Table, out: &mut Vec<String>) {
        for (key, value) in table {
            let path = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
            match value {
                toml::Value::Table(t) => walk(&path, t, out),
                toml::Value::Array(a) if !a.is_empty() && a.iter().all(|v| v.is_array()) => out.push(path),
                _ => {}
            }
        }
    }
    let mut out = Vec::new();
    let table = cfg.to_text()?.parse::<toml::Table>().map_err(|e| ConfigError::Invalid(e.to_string()))?;
    walk("", &table, &mut out);
    Ok(out)
}

/// `[[tolerances.of]]`: a dimension's own tolerance, `key` and `plus_minus` in the unit of the key.
fn own_tolerances(cfg: &Config) -> Result<Vec<(String, f64)>, ConfigError> {
    let Ok(list) = cfg.array("tolerances.of") else { return Ok(Vec::new()) };
    let bad = |what: &str| ConfigError::Invalid(format!("tolerances.of.{what}"));
    let one = |entry: &toml::Value| {
        let table = entry.as_table().ok_or_else(|| ConfigError::Type("tolerances.of".into()))?;
        if let Some(key) = table.keys().find(|k| !["key", "plus_minus"].contains(&k.as_str())) {
            return Err(ConfigError::Unknown(format!("tolerances.of.{key}")));
        }
        let key = table.get("key").and_then(|v| v.as_str()).ok_or_else(|| bad("key"))?;
        let given = table.get("plus_minus").and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64)));
        Ok((key.to_string(), given.filter(|v| v.is_finite() && *v >= 0.0).ok_or_else(|| bad("plus_minus"))?))
    };
    list.iter().map(one).collect()
}

/// Parts of a key's name that say its length is that of a toothed or wound part.
const WOUND: [&str; 5] = ["pinion", "pulley", "drum", "sprocket", "lead_m"];

fn wound(key: &Key) -> bool {
    WOUND.iter().any(|w| key.path.contains(w))
}

/// What a dimension does to the motors' readings: scales those of some motors and nothing else, only shifts them (the same
/// at every pose, so it is the motors' zero), or more.
enum Alike {
    Scales(Vec<usize>),
    Shifts,
    More,
}

fn alike(entry: &MachineEntry, cfg: &Config, key: &Key, poses: &[(Vec<f64>, Vec<f64>)]) -> Result<Alike, ConfigError> {
    const MORE: f64 = 1e-3;
    let v = key.get(cfg).unwrap_or(0.0);
    let mut changed = cfg.clone();
    key.set(&mut changed, if v == 0.0 { 1e-4 } else { v * (1.0 + MORE) })?;
    let Ok(machine) = (entry.build)(&changed) else { return Ok(Alike::More) };
    let mut of = Vec::new();
    let (mut scaled, mut shifted) = (v != 0.0, true);
    // By how much each motor's reading is scaled, from the first pose where it has one.
    let mut ratio: Vec<Option<f64>> = vec![None; poses[0].1.len()];
    let mut first: Option<Vec<f64>> = None;
    for (pose, before) in poses {
        let mut after = vec![0.0; before.len()];
        machine.inverse(pose, &mut after);
        let by: Vec<f64> = after.iter().zip(before).map(|(a, b)| a - b).collect();
        let first = first.get_or_insert_with(|| by.clone());
        shifted &= by.iter().zip(first).all(|(a, b)| (a - *b).abs() <= 1e-4 * b.abs() + 1e-10);
        for (k, (a, b)) in after.iter().zip(before).enumerate() {
            if (a - b).abs() > 1e-9 {
                let by = *ratio[k].get_or_insert(a / b);
                scaled &= (a - by * b).abs() < 1e-7 * b.abs();
                if !of.contains(&k) {
                    of.push(k);
                }
            }
        }
    }
    Ok(match of.is_empty() {
        false if scaled => Alike::Scales(of),
        false if shifted => Alike::Shifts,
        _ => Alike::More,
    })
}

/// The value `share` of the sorted `values` do not go over.
pub(crate) fn quantile(sorted: &[f64], share: f64) -> f64 {
    let at = (share * sorted.len() as f64).ceil() as usize;
    sorted.get(at.saturating_sub(1)).copied().unwrap_or(f64::NAN)
}

/// What the tolerances of `cfg` make at the tool, at the pose the cycle starts at and over the workspace.
pub fn study(entry: &MachineEntry, cfg: &Config, settings: Settings) -> Result<Findings, ConfigError> {
    let cfg = crate::catalog::resolve(entry, cfg)?;
    let geometry = Geometry::new(entry, &cfg)?;
    let model = geometry.model()?;
    let axes = model.machine.axes().to_vec();
    // The start pose is in the config's own axes, a robot's joints or its tool; the motors stand the same.
    let mut motors = vec![0.0; model.machine.motors().len()];
    (entry.build)(&cfg)?.inverse(&cfg.f64s("start.pose")?, &mut motors);
    let chosen = sampled(&*model.machine, settings.poses.max(1))?.into_iter().map(|p| p.1);
    let spots: Vec<Place> = std::iter::once(motors).chain(chosen).map(|q| geometry.place(&*model.machine, q)).collect();
    let units: Vec<&'static str> = ["m", "rad"].into_iter().filter(|u| axes.iter().any(|a| a.unit == *u)).collect();
    let size = |off: &[f64], unit: &str| {
        off.iter().zip(&axes).filter(|(_, a)| a.unit == unit).map(|(v, _)| v * v).sum::<f64>().sqrt()
    };

    // Monte Carlo: per machine drawn, per place, per unit.
    const TOGETHER: usize = 25;
    let batches = on_all_cores(settings.samples.div_ceil(TOGETHER), |b| -> Result<Vec<Vec<Vec<f64>>>, ConfigError> {
        let mut model = geometry.model()?;
        let numbers = b * TOGETHER..((b + 1) * TOGETHER).min(settings.samples);
        numbers
            .map(|n| {
                check_cancelled();
                let drawn = geometry.draw(settings.seed, n);
                geometry.apply(&mut model, &drawn)?;
                let sizes = |p: &Place| {
                    let off = geometry.off(&model, &drawn, p);
                    units.iter().map(|u| size(&off, u)).collect()
                };
                Ok(spots.iter().map(sizes).collect())
            })
            .collect()
    });
    let drawn: Vec<Vec<Vec<f64>>> = batches.into_iter().collect::<Result<Vec<_>, _>>()?.into_iter().flatten().collect();
    let slopes = geometry.slopes(&spots)?;

    let mut out = Findings::new("tolerances-title");
    let name = |p: &Place| {
        let one = |(v, a): (&f64, &sim_core::AxisInfo)| format!("{}={}", a.id, crate::finding::shown(*v));
        p.pose.iter().zip(&axes).map(one).collect::<Vec<_>>().join(" ")
    };
    let mut lost = 0;
    let mut differ = Vec::new();
    for (u, unit) in units.iter().enumerate() {
        let names: [&'static str; 5] = if *unit == "m" {
            ["tolerance_mean", "tolerance_95", "tolerance_997", "tolerance_rms", "tolerance_rms_linear"]
        } else {
            [
                "tolerance_angle_mean",
                "tolerance_angle_95",
                "tolerance_angle_997",
                "tolerance_angle_rms",
                "tolerance_angle_rms_linear",
            ]
        };
        // The errors at the given places, the smallest first.
        let sorted = |of: &[usize]| {
            let mut all: Vec<f64> = drawn.iter().flat_map(|m| of.iter().map(|p| m[*p][u])).collect();
            let before = all.len();
            all.retain(|v| v.is_finite());
            all.sort_by(f64::total_cmp);
            (all.len(), before - all.len(), all)
        };
        let workspace: Vec<usize> = (1..spots.len()).collect();
        let mut tell = |of: &str, which: &[usize]| -> [f64; 2] {
            let (count, missing, all) = sorted(which);
            if of == "workspace" {
                lost = lost.max(missing);
            }
            let mean = all.iter().sum::<f64>() / count as f64;
            for (quantity, v) in names.iter().zip([mean, quantile(&all, 0.95), quantile(&all, 0.997)]) {
                out.rows.push(Finding::new(quantity, of, v, unit));
            }
            let rms = (all.iter().map(|v| v * v).sum::<f64>() / count as f64).sqrt();
            let linear: f64 =
                which.iter().map(|p| slopes.iter().map(|s| size(&s[*p], unit).powi(2)).sum::<f64>()).sum();
            [rms, (linear / which.len() as f64).sqrt()]
        };
        let [rms, linear] = tell("workspace", &workspace);
        for (i, p) in spots.iter().enumerate() {
            let _ = tell(&if i == 0 { format!("start {}", name(p)) } else { name(p) }, &[i]);
        }
        out.rows.push(Finding::new(names[3], "workspace", rms, unit));
        out.rows.push(Finding::new(names[4], "workspace", linear, unit));
        // Three deviations of what chance does to the rms of so few machines are no curvature.
        if (rms - linear).abs() > DIFFER.max(3.0 / (2.0 * settings.samples as f64).sqrt()) * linear {
            differ.push(format!("{:+.0} % ({unit})", 100.0 * (rms / linear - 1.0)));
        }
        // Each cause's part of the variance over the workspace; a cause's two directions and its legs together.
        let mut shares: Vec<(&'static str, String, f64)> = Vec::new();
        for (c, s) in geometry.causes.iter().zip(&slopes) {
            let part: f64 = workspace.iter().map(|p| size(&s[*p], unit).powi(2)).sum::<f64>();
            match shares.iter_mut().find(|(q, of, _)| *q == c.quantity && *of == c.of) {
                Some(known) => known.2 += part,
                None => shares.push((c.quantity, c.of.clone(), part)),
            }
        }
        let whole: f64 = shares.iter().map(|s| s.2).sum();
        shares.retain(|s| s.2 > 1e-6 * whole);
        shares.sort_by(|a, b| b.2.total_cmp(&a.2));
        let of_unit = |of: &str| if units.len() > 1 { format!("{of} [{unit}]") } else { of.to_string() };
        for (quantity, of, part) in shares.iter().take(SHOWN) {
            out.rows.push(Finding::new(quantity, of_unit(of), 100.0 * part / whole, "%"));
        }
        if shares.len() > SHOWN {
            let rest: f64 = shares[SHOWN..].iter().map(|s| s.2).sum();
            out.rows.push(Finding::new("tolerance_share_rest", of_unit(""), 100.0 * rest / whole, "%"));
        }
    }
    out.notes.extend(geometry.notes.iter().cloned());
    if !differ.is_empty() {
        out.note("tolerances-not-linear", differ.join(", "));
    }
    if lost > 0 {
        out.note("tolerances-lost", format!("{lost} / {}", settings.samples * settings.poses.max(1)));
    }
    out.note("tolerances-frame", String::new());
    Ok(out)
}

/// Whether the config gives tolerances: without them the error budget has no bar for them.
pub(crate) fn given(cfg: &Config) -> bool {
    cfg.get("tolerances").is_ok()
}

#[cfg(test)]
mod tests {
    use super::of_length;

    /// ISO 2768-1 table 1, class m: 2 mm from 2 to 4 m. It ends there: 10 m get 2 mm * 10 / 4 = 5 mm and are not of the table.
    /// Class f has no value over 2 m, class v none up to 3 mm.
    #[test]
    fn a_length_beyond_the_table_is_said_to_be() {
        let near = |(t, inside): (f64, bool), mm: f64, wanted: bool| {
            assert!((1e3 * t - mm).abs() < 1e-9 && inside == wanted, "{t} {inside}");
        };
        near(of_length(1, 0.3), 0.5, true);
        near(of_length(1, 4.0), 2.0, true);
        near(of_length(1, 10.0), 5.0, false);
        near(of_length(3, -8.0), 16.0, false);
        near(of_length(0, 1.5), 0.5, true);
        near(of_length(0, 3.0), 2.0, false);
        near(of_length(3, 0.002), 0.5, false);
    }
}
