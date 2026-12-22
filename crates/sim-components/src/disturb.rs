//! Disturbances that come back: once per revolution of a motor, a gear, a pulley, an idler, a screw or a roll, at the frequencies a
//! damaged bearing or tooth shows at, or at one place of an axis's travel (`disturb.toml` lists them, `faults.toml` has their size).
//! Two elements, whatever the part is called:
//!
//! - `Turn`: a torque at a motor's shaft that is a function of the motor's angle, n times per revolution (`Order`), beside the
//!   motor's own torque.
//! - `Spot`: along an axis, a friction or a jolt as a force on the carriage (`Machine::set_tool_force`), or an error e(x) of the
//!   transmission: the carriage stands e ahead of where its motors put it. With the drive train's stiffness K at the carriage that
//!   is the force pair + K e on the carriage and - J^T K e on the motors, from the spring's energy 1/2 K (x - J theta - e)^2, so that
//!   at rest the carriage is off by e whatever K is; dry friction (the guide's, the gear's) holds a part of it back, as it does any
//!   small push. Left out is the pull F e'(x) of the transmitted force on the slope of the error (a few per cent of F at the
//!   steepest of the shipped ones).
//!
//! Every work goes to the energy budget's row `fault`; at severity 0 there is no element and the step is the healthy one.

use crate::wear::matches;
use sim_core::{Config, ConfigError, Machine};
use std::f64::consts::{PI, TAU};
use std::sync::OnceLock;

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Shape {
    Wave,
    Bump,
    Drag,
    Spot,
    Jolt,
    Pulse,
    Step,
    Cyclic,
    Slope,
}

impl Shape {
    /// Along an axis's travel (`Spot`), not round a shaft (`Turn`).
    fn on_travel(self) -> bool {
        !matches!(self, Self::Wave | Self::Bump | Self::Drag)
    }
    /// An error of the transmission, m (else a force, N).
    fn is_error(self) -> bool {
        matches!(self, Self::Pulse | Self::Step | Self::Cyclic | Self::Slope)
    }
}

/// What a turning disturbance counts by: how often it comes per revolution of the motor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Order {
    /// Not at all: the same at every angle.
    Steady,
    Twice,
    /// The gearbox's output (and the pulley, screw or roll on it).
    Output,
    SunTooth,
    RingTooth,
    ToothMesh,
    WaveGenerator,
    OuterRace,
    InnerRace,
    BallSpin,
    Cage,
    Idler,
    IdlerBearing,
    ScrewSpot,
    ScrewReturn,
    ScrewBearing,
}

/// One kind of disturbance (`disturb.toml`).
#[derive(Debug, Clone, serde::Deserialize)]
pub struct Rule {
    pub part: String,
    pub kind: String,
    pub law: String,
    pub shape: Shape,
    pub order: Option<Order>,
    /// The law of a spot's length.
    pub width: Option<String>,
    #[serde(default)]
    pub needs: Vec<String>,
    /// The config value the amplitude is a multiple of (for a spot, the axis's own where the key has a `?`); none: a turning one is a
    /// share of the motor's peak torque, an error in its own unit.
    #[serde(default)]
    pub base: Vec<String>,
}

pub fn rules() -> &'static [Rule] {
    #[derive(serde::Deserialize)]
    struct File {
        disturbance: Vec<Rule>,
    }
    static RULES: OnceLock<Vec<Rule>> = OnceLock::new();
    RULES.get_or_init(|| {
        toml::from_str::<File>(include_str!("../disturb.toml")).expect("disturb.toml reads").disturbance
    })
}

/// The rule of a part and kind, and the motor or axis the part names after the dot (`guide.x`, `bearing.m1`).
pub fn resolve<'a>(part: &'a str, kind: &str) -> Option<(&'static Rule, Option<&'a str>)> {
    let find = |part: &str| rules().iter().find(|r| r.part == part && r.kind == kind);
    if let Some(rule) = find(part) {
        return Some((rule, None));
    }
    let (base, selector) = part.split_once('.')?;
    find(base).map(|rule| (rule, Some(selector)))
}

/// One element of a fault: what acts where, at severity 1.
#[derive(Debug, Clone, PartialEq)]
pub enum Element {
    Turn {
        motor: usize,
        order: f64,
        shape: Shape,
        /// N m, or with `of_peak` the share of the motor's peak torque.
        full: f64,
        of_peak: bool,
    },
    Spot {
        axis: usize,
        /// The middle of the spot, m.
        at: f64,
        width: f64,
        shape: Shape,
        /// N, m, or m per m.
        full: f64,
    },
}

/// How each axis's travel follows the motors' angles at `angle` in the rigid kinematics, dx_i / d theta_k, by central differences.
fn jacobian(machine: &dyn Machine, angle: &[f64]) -> Vec<Vec<f64>> {
    let (axes, motors) = (machine.axes().len(), machine.motors().len());
    let mut out = vec![vec![0.0; motors]; axes];
    let (mut up, mut down, mut at) = (vec![0.0; axes], vec![0.0; axes], angle.to_vec());
    const H: f64 = 1e-5;
    for k in 0..motors {
        at[k] = angle[k] + H;
        machine.forward(&at, &mut up);
        at[k] = angle[k] - H;
        machine.forward(&at, &mut down);
        at[k] = angle[k];
        for i in 0..axes {
            out[i][k] = (up[i] - down[i]) / (2.0 * H);
        }
    }
    out
}

/// Which of the motors move axis `i`.
fn drives(row: &[f64]) -> impl Iterator<Item = usize> + '_ {
    let most = row.iter().fold(0.0f64, |m, j| m.max(j.abs()));
    (0..row.len()).filter(move |&k| most > 0.0 && row[k].abs() > 1e-6 * most)
}

/// The value of `<table>.<motor>.<key>` or `<table>.<key>`, a joint machine's motors by their number (`gearbox.4.ratio`).
fn of_motor(cfg: &Config, table: &str, motor: &str, key: &str) -> Option<f64> {
    let number = motor.trim_start_matches(|c: char| !c.is_ascii_digit());
    [format!("{table}.{motor}.{key}"), format!("{table}.{number}.{key}"), format!("{table}.{key}")]
        .iter()
        .find_map(|path| cfg.f64(path).ok())
}

/// How often `order` comes per revolution of `motor`, or the config key it lacks for that.
fn order(cfg: &Config, order: Order, motor: &str, axis: Option<&str>) -> Result<Result<f64, String>, ConfigError> {
    let law = |name: &str| crate::inject::law(cfg, name);
    let ratio = of_motor(cfg, "gearbox", motor, "ratio").unwrap_or(1.0);
    // Ball bearing: balls, and ball over pitch diameter.
    let (balls, slim) = (law("bearing_balls")?, law("bearing_ball_diameter_m")? / law("bearing_pitch_diameter_m")?);
    let outer = 0.5 * balls * (1.0 - slim);
    // A planetary gearbox: not on a strain-wave gear (its high ratio in one stage), a worm or a direct drive.
    let strain_wave = cfg.f64("strain_wave.rated_torque_nm").is_ok() && ratio >= 30.0;
    let planetary = |n: f64| {
        let plain = ratio > 1.0 && !strain_wave && !cfg.number_keys().iter().any(|k| k.starts_with("worm"));
        if plain { Ok(n) } else { Err("gearbox.ratio".to_string()) }
    };
    let screw = |sign: f64| -> Result<Result<f64, String>, ConfigError> {
        let own = axis.map(|a| format!("screw_{a}.nominal_diameter_m"));
        let Some(pitch) = own
            .and_then(|k| cfg.f64(&k).ok())
            .or_else(|| cfg.f64("screw.nominal_diameter_m").ok())
            .filter(|d| *d > 0.0)
        else {
            return Ok(Err("screw.nominal_diameter_m".into()));
        };
        let ball = law("screw_ball_diameter_m")?;
        Ok(Ok(0.5 * PI * pitch / ball * (1.0 + sign * ball / pitch) / ratio))
    };
    let idler = match (cfg.f64("geometry.pulley_radius_m"), cfg.f64("idler.radius_m")) {
        (Ok(pulley), Ok(idler)) if idler > 0.0 => Ok(pulley / idler / ratio),
        _ => Err("idler.radius_m".to_string()),
    };
    Ok(match order {
        Order::Steady => Ok(0.0),
        Order::Twice => Ok(2.0),
        Order::Output => Ok(1.0 / ratio),
        Order::SunTooth => planetary(law("gear_planets")? * (1.0 - 1.0 / ratio)),
        Order::RingTooth => planetary(law("gear_planets")? / ratio),
        Order::ToothMesh => planetary(law("gear_sun_teeth")? * (1.0 - 1.0 / ratio)),
        Order::WaveGenerator => {
            if strain_wave {
                Ok(2.0)
            } else {
                Err("strain_wave.rated_torque_nm".into())
            }
        }
        Order::OuterRace => Ok(outer),
        Order::InnerRace => Ok(balls - outer),
        Order::BallSpin => Ok((1.0 - slim * slim) / slim),
        Order::Cage => Ok(outer / balls),
        Order::Idler => idler,
        Order::IdlerBearing => idler.map(|n| n * outer),
        Order::ScrewBearing => Ok(outer / ratio),
        Order::ScrewSpot => screw(1.0)?,
        Order::ScrewReturn => screw(-1.0)?,
    })
}

/// The axes a table of the config drives or guides: those with a table of their own (`rack_x`), else, for a table without a letter, the
/// linear axes that no other drive's table claims.
fn axes_of(cfg: &Config, machine: &dyn Machine, table: &str) -> Vec<usize> {
    let keys = cfg.number_keys();
    let has = |start: String| keys.iter().any(|k| k.starts_with(&start));
    let axes = machine.axes();
    let own: Vec<usize> = (0..axes.len()).filter(|&i| has(format!("{table}_{}.", axes[i].id))).collect();
    if !own.is_empty() {
        return own;
    }
    let claimed = |id: &str| ["screw", "rack"].iter().any(|t| *t != table && has(format!("{t}_{id}.")));
    (0..axes.len()).filter(|&i| axes[i].unit == "m" && !claimed(axes[i].id)).collect()
}

/// The elements of the fault `part`/`kind`, `None` where no rule here has it. `place` is the entry's `position_m`.
pub fn elements(
    cfg: &Config,
    machine: &dyn Machine,
    part: &str,
    kind: &str,
    place: Option<f64>,
) -> Result<Option<Vec<Element>>, ConfigError> {
    let Some((rule, selector)) = resolve(part, kind) else { return Ok(None) };
    let lacking = |keys: &[String]| ConfigError::Part("error-fault-needs-value", keys.join(", "));
    let value = |keys: &[String], axis: Option<&str>| -> Option<f64> {
        let wanted: Vec<String> =
            keys.iter().map(|k| axis.map_or(k.clone(), |a| k.replace("_?.", &format!("_{a}.")))).collect();
        let found = cfg.number_keys().into_iter().filter(|k| !k.starts_with("bounds."));
        let mut hit = found.filter(|k| wanted.iter().any(|w| matches(w, k)));
        hit.find_map(|k| cfg.f64(&k).ok().filter(|v| *v > 0.0))
    };
    if !rule.needs.is_empty() && value(&rule.needs, None).is_none() {
        return Err(lacking(&rule.needs));
    }
    let law = crate::inject::law(cfg, &rule.law)?;
    let (axes, motors) = (machine.axes(), machine.motors());
    // Which motor moves which axis, in the middle of the travels.
    let middle: Vec<f64> = axes.iter().map(|a| 0.5 * (a.min + a.max)).collect();
    let mut angle = vec![0.0; motors.len()];
    machine.inverse(&middle, &mut angle);
    let moves = jacobian(machine, &angle);
    let unknown = || ConfigError::Part("error-fault-unknown-part", part.to_string());
    let named = selector.map(|s| axes.iter().position(|a| a.id == s));
    let mut out = Vec::new();
    if rule.shape.on_travel() {
        let table = if rule.part == "guide" { "friction" } else { rule.part.as_str() };
        let mut places = axes_of(cfg, machine, table);
        // One chain on a gantry: the first axis's.
        if rule.part == "cable_chain" && selector.is_none() {
            places.truncate(1);
        }
        if let Some(axis) = named {
            let axis = axis.ok_or_else(unknown)?;
            places.retain(|&i| i == axis);
        }
        for i in places {
            let full = if rule.base.is_empty() {
                law
            } else {
                match value(&rule.base, Some(axes[i].id)) {
                    Some(v) => law * v,
                    None => continue,
                }
            };
            let at = place.unwrap_or(middle[i]);
            if !(axes[i].min..=axes[i].max).contains(&at) {
                return Err(ConfigError::Invalid("fault.position_m".into()));
            }
            let width = rule.width.as_ref().map_or(Ok(1.0), |w| crate::inject::law(cfg, w))?;
            out.push(Element::Spot { axis: i, at, width, shape: rule.shape, full });
        }
        let keys = if rule.base.is_empty() { &rule.needs } else { &rule.base };
        return if out.is_empty() { Err(lacking(keys)) } else { Ok(Some(out)) };
    }
    // A part on every drive, or one on the drives of some axes.
    let on_axes = matches!(rule.part.as_str(), "pulley" | "idler" | "screw" | "roll");
    let places = match (on_axes, rule.part.as_str()) {
        (false, _) => Vec::new(),
        (true, "screw") => axes_of(cfg, machine, "screw"),
        (true, _) => axes_of(cfg, machine, "belt"),
    };
    let motor_named = selector.map(|s| motors.iter().position(|m| m.id == s));
    if let (Some(None), Some(None)) = (motor_named, named) {
        return Err(unknown());
    }
    let mut missing = Vec::new();
    for (k, motor) in motors.iter().enumerate().filter(|(k, _)| !machine.motor_linear(*k)) {
        let axis = places.iter().copied().find(|&i| drives(&moves[i]).any(|d| d == k));
        if on_axes && axis.is_none() {
            continue;
        }
        let chosen = match (motor_named, named) {
            (Some(Some(m)), _) => m == k,
            (_, Some(Some(a))) => drives(&moves[a]).any(|d| d == k),
            _ => true,
        };
        if !chosen {
            continue;
        }
        let count = rule.order.expect("a turning disturbance has an order (disturb.toml)");
        match order(cfg, count, motor.id, axis.map(|i| axes[i].id))? {
            Ok(order) => {
                let (full, of_peak) = if rule.base.is_empty() {
                    (law, true)
                } else {
                    (law * value(&rule.base, None).ok_or_else(|| lacking(&rule.base))?, false)
                };
                out.push(Element::Turn { motor: k, order, shape: rule.shape, full, of_peak });
            }
            Err(key) => missing.push(key),
        }
    }
    if out.is_empty() {
        missing.dedup();
        return Err(lacking(if missing.is_empty() { &rule.needs } else { &missing }));
    }
    Ok(Some(out))
}

/// Whether the push a machine takes at its contact coordinates (`Machine::set_tool_force`) is one on the carriage of its axis `i`: at rest
/// that coordinate stands where the axis does (a web's dancer does not).
fn takes_axis_force(machine: &mut dyn Machine, state: &[f64], i: usize) -> bool {
    let (contact, n) = (machine.contact_axes(), machine.axes().len());
    if i >= contact || !machine.set_tool_force(&vec![0.0; contact]) {
        return false;
    }
    let (mut tool, mut rate) = (vec![0.0; n], vec![0.0; n]);
    let (mut at, mut speed) = (vec![0.0; contact], vec![0.0; contact]);
    machine.tool_state(state, &mut tool, &mut rate);
    machine.contact_state(state, &mut at, &mut speed);
    (tool[i] - at[i]).abs() < 1e-6
}

/// Whether the machine can take the elements: a spot needs a force at the carriage, a transmission error a drive train that gives too.
pub fn check(machine: &mut dyn Machine, state: &[f64], part: &str, elements: &[Element]) -> Result<(), ConfigError> {
    let motors = machine.motors().len();
    let (mut angle, mut speed, mut pose) = (vec![0.0; motors], vec![0.0; motors], vec![0.0; machine.axes().len()]);
    machine.motor_state(state, &mut angle, &mut speed);
    machine.forward(&angle, &mut pose);
    for element in elements {
        if let Element::Spot { axis, shape, .. } = element
            && (!takes_axis_force(machine, state, *axis)
                || (shape.is_error() && stiffness(machine, &pose, &jacobian(machine, &angle)[*axis]).is_none()))
        {
            return Err(ConfigError::Part("error-fault-needs-elastic", part.to_string()));
        }
    }
    Ok(())
}

/// The drive train's stiffness at an axis with its motors held, N/m: each motor's K_k at its shaft (`Machine::trains`) through its travel
/// per radian J_k, in series: 1 / K = sum J_k^2 / K_k. `None` where one of them is rigid.
fn stiffness(machine: &dyn Machine, pose: &[f64], row: &[f64]) -> Option<f64> {
    let trains = machine.trains(pose);
    let inertia = crate::control::rigid_inertias(machine, pose);
    let give = drives(row).map(|k| {
        let train = trains.get(k).copied().flatten()?;
        let at_motor = (TAU * train.hz).powi(2) * train.load_share * inertia[k];
        Some(row[k] * row[k] / at_motor)
    });
    give.sum::<Option<f64>>().filter(|g| *g > 0.0).map(|g| 1.0 / g)
}

#[derive(Debug, Clone)]
struct Turn {
    motor: usize,
    order: f64,
    shape: Shape,
    amplitude: f64,
}

#[derive(Debug, Clone)]
struct Spot {
    axis: usize,
    at: f64,
    width: f64,
    shape: Shape,
    amplitude: f64,
    /// d axis / d motor.
    row: Vec<f64>,
    /// For an error: the stiffness its force is worked out with, N/m.
    stiffness: f64,
}

/// The disturbances in force over a step.
#[derive(Debug, Clone, Default)]
pub struct Loads {
    turns: Vec<Turn>,
    spots: Vec<Spot>,
    /// The speeds a drag turns round within, rad/s and m/s, and the share of its period a bump lasts.
    smoothing: [f64; 2],
    bump: f64,
    /// The force on the contact coordinates at the last stage (`stage`), and the buffers it is worked out in.
    pub force: Vec<f64>,
    pos: Vec<f64>,
    vel: Vec<f64>,
}

impl Loads {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let law = |name: &str| crate::inject::law(cfg, name);
        Ok(Self {
            smoothing: [law("disturbance_smoothing_rad_s")?, law("disturbance_smoothing_m_s")?],
            bump: law("disturbance_bump_share")?.min(1.0),
            ..Self::default()
        })
    }

    pub fn clear(&mut self) {
        self.turns.clear();
        self.spots.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.turns.is_empty() && self.spots.is_empty()
    }

    /// Whether some of it acts at the machine's contact coordinates.
    pub fn on_tool(&self) -> bool {
        !self.spots.is_empty()
    }

    /// The force on the contact coordinates at the last stage, empty where nothing acts there.
    pub fn at_tool(&self) -> &[f64] {
        if self.on_tool() { &self.force } else { &[] }
    }

    /// A torque of `amplitude` (N m) at `motor`, `order` times per revolution.
    pub fn turn(&mut self, motor: usize, order: f64, shape: Shape, amplitude: f64) {
        self.turns.push(Turn { motor, order, shape, amplitude });
    }

    /// The spots `elements` (each with its severity) of the machine at `state` over the coming step.
    pub fn spots(&mut self, machine: &dyn Machine, state: &[f64], elements: &[(f64, Element)]) {
        let motors = machine.motors().len();
        let (mut angle, mut speed, mut pose) = (vec![0.0; motors], vec![0.0; motors], vec![0.0; machine.axes().len()]);
        machine.motor_state(state, &mut angle, &mut speed);
        machine.forward(&angle, &mut pose);
        let moves = jacobian(machine, &angle);
        for (severity, element) in elements {
            let &Element::Spot { axis, at, width, shape, full } = element else { continue };
            let row = moves[axis].clone();
            let stiffness = if shape.is_error() { stiffness(machine, &pose, &row).unwrap_or(0.0) } else { 0.0 };
            self.spots.push(Spot { axis, at, width, shape, amplitude: severity * full, row, stiffness });
        }
        let contact = machine.contact_axes();
        (self.force, self.pos, self.vel) = (vec![0.0; contact], vec![0.0; contact], vec![0.0; contact]);
    }

    /// The torques at the motors' angles and speeds and the machine's state `mech`, added to `out`, and the force on the contact
    /// coordinates (`force`). Returns the power they take out of the machine at the motors and at the contact coordinates, W.
    pub fn stage(
        &mut self,
        machine: &dyn Machine,
        mech: &[f64],
        angle: &[f64],
        speed: &[f64],
        out: &mut [f64],
    ) -> [f64; 2] {
        let mut taken = [0.0; 2];
        for t in &self.turns {
            let (turned, w) = (t.order * angle[t.motor], speed[t.motor]);
            let torque = match t.shape {
                Shape::Bump => {
                    let share = (turned / TAU).rem_euclid(1.0) / self.bump;
                    if share < 1.0 { t.amplitude * (TAU * share).sin() } else { 0.0 }
                }
                Shape::Drag => -t.amplitude * 0.5 * (1.0 + turned.cos()) * (w / self.smoothing[0]).tanh(),
                _ => t.amplitude * turned.sin(),
            };
            out[t.motor] += torque;
            taken[0] -= torque * w;
        }
        if self.spots.is_empty() {
            return taken;
        }
        self.force.fill(0.0);
        machine.contact_state(mech, &mut self.pos, &mut self.vel);
        for s in &self.spots {
            let v = self.vel[s.axis];
            let from = self.pos[s.axis] - s.at;
            // How far through the spot, 0 to 1.
            let u = from / s.width + 0.5;
            let within = (0.0..1.0).contains(&u);
            let shape = match s.shape {
                Shape::Spot if within => -(PI * u).sin().powi(2) * (v / self.smoothing[1]).tanh(),
                Shape::Jolt if within => (TAU * u).sin(),
                Shape::Pulse if within => (PI * u).sin().powi(2),
                Shape::Step => (0.5 * PI * u.clamp(0.0, 1.0)).sin().powi(2),
                Shape::Cyclic => (TAU * from / s.width).sin(),
                Shape::Slope => from,
                _ => 0.0,
            };
            let force = s.amplitude * shape * if s.shape.is_error() { s.stiffness } else { 1.0 };
            self.force[s.axis] += force;
            taken[1] -= force * v;
            // An error's reaction at the motors.
            if s.shape.is_error() {
                out.iter_mut().zip(&s.row).for_each(|(t, j)| *t -= force * j);
                taken[0] += force * s.row.iter().zip(speed).map(|(j, w)| j * w).sum::<f64>();
            }
        }
        taken
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every rule has laws the shipped file has, an order exactly where it turns, and a name no other rule of either file has.
    #[test]
    fn every_disturbance_names_shipped_laws_and_a_name_of_its_own() {
        let cfg = Config::parse(&format!("format_version = {}\n", sim_core::config::FORMAT_VERSION)).unwrap();
        for (i, r) in rules().iter().enumerate() {
            for law in std::iter::once(&r.law).chain(&r.width) {
                assert!(crate::inject::law(&cfg, law).is_ok(), "{}/{}: {law}", r.part, r.kind);
            }
            assert_eq!(r.order.is_some(), !r.shape.on_travel(), "{}/{}", r.part, r.kind);
            assert!(rules()[..i].iter().all(|o| (&o.part, &o.kind) != (&r.part, &r.kind)), "{}/{}", r.part, r.kind);
            assert!(crate::wear::find(&r.part, &r.kind).is_none(), "{}/{} is in wear.toml too", r.part, r.kind);
        }
    }

    /// The orders by hand. Bearing with n = 9, d / D = 7.94 / 39.04 = 0.20338: outer race 4.5 (1 - 0.20338) = 3.5848, inner race
    /// 4.5 x 1.20338 = 5.4152 (together the 9 balls), ball 1 / 0.20338 - 0.20338 = 4.7135, cage 3.5848 / 9 = 0.39831. Gearbox 5 : 1 with
    /// 3 planets and an 18-tooth sun: 3 x 0.8 = 2.4, 3 / 5 = 0.6 and 18 x 0.8 = 14.4 per revolution, its output 0.2. A 25 mm screw
    /// behind it on 3.175 mm balls: pi 25 / 3.175 = 24.737 balls a turn, 12.368 x (1 + 0.127) / 5 = 2.7878 and x 0.873 / 5 = 2.1596.
    /// An idler of 12 mm at a pulley of 20 mm: 20 / 12 / 5 = 0.33333.
    #[test]
    fn the_orders_are_those_of_the_geometry() {
        let text = format!(
            "format_version = {}\n[gearbox]\nratio = 5.0\n[screw]\nnominal_diameter_m = 0.025\n[geometry]\n\
             pulley_radius_m = 0.02\n[idler]\nradius_m = 0.012\n",
            sim_core::config::FORMAT_VERSION
        );
        let cfg = Config::parse(&text).unwrap();
        for (which, hand) in [
            (Order::OuterRace, 3.58478),
            (Order::InnerRace, 5.41522),
            (Order::BallSpin, 4.71349),
            (Order::Cage, 0.398309),
            (Order::SunTooth, 2.4),
            (Order::RingTooth, 0.6),
            (Order::ToothMesh, 14.4),
            (Order::Output, 0.2),
            (Order::ScrewSpot, 2.78782),
            (Order::ScrewReturn, 2.15954),
            (Order::Idler, 0.333333),
        ] {
            let got = order(&cfg, which, "m", None).unwrap().unwrap();
            assert!((got / hand - 1.0).abs() < 2e-5, "{which:?}: {got}, by hand {hand}");
        }
        assert_eq!(order(&cfg, Order::WaveGenerator, "m", None).unwrap(), Err("strain_wave.rated_torque_nm".into()));
    }
}
