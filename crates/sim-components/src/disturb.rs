//! Disturbances that come back: once per revolution of a motor, a gear, a pulley, an idler, a screw or a roll, at the frequencies a
//! damaged bearing or tooth shows at, or at one place of an axis's travel (`disturb.toml` lists them, `faults.toml` has their size).
//! Two elements, whatever the part is called:
//!
//! - `Turn`: a torque at a motor's shaft that is a function of the motor's angle, n times per revolution (`Order`), beside the
//!   motor's own torque.
//! - `Spot`: along an axis, a friction or a jolt as a force between the carriage and what carries it (`Machine::set_axis_force`: the
//!   frame under it does not feel a force from nothing), or an error e(x) of the transmission: the carriage stands e ahead of where its
//!   motors put it. With the drive trains' stiffness K at the carriages (a matrix: one belt round two motors holds both axes) that is the
//!   force pair + K e on the carriages and - J^T K e on the motors, from the springs' energy 1/2 (x - J theta - e)^T K (x - J theta - e),
//!   so that at rest the carriage is off by e whatever K is, and the other axes stay; dry friction (the guide's, the gear's) holds a part
//!   of it back, as it does any small push. The error may be a function of another axis's place (a rail that is not straight), or of the
//!   drive train's own deflection d: e = d within a clearance c either way and c beyond it is a play. Left out is the pull F e'(x) of the transmitted force on the slope of the error (a few per cent of F at the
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
    Whirl,
    Climb,
    Runout,
    Bow,
    Play,
    Reading,
    Shake,
    Stop,
    Hose,
    Snag,
}

impl Shape {
    /// Along an axis's travel (`Spot`), not round a shaft (`Turn`).
    fn on_travel(self) -> bool {
        !matches!(self, Self::Wave | Self::Bump | Self::Drag | Self::Whirl)
    }
    /// What a scale loses along its place: nothing of the machine's.
    fn read_only(self) -> bool {
        self == Self::Reading
    }
    /// An error of the transmission, m (else a force, N).
    fn is_error(self) -> bool {
        matches!(self, Self::Pulse | Self::Step | Self::Cyclic | Self::Slope | Self::Runout | Self::Bow | Self::Play)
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
    /// The teeth of the belt's pulley.
    PulleyTooth,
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
    /// For a turning one with a `base` that is a force: the radius it acts at, on the gearbox's output.
    pub lever: Option<String>,
    /// For one along the travel: the radius whose circumference is its length, in place of `width`.
    pub turn_of: Option<String>,
    /// The place is on the part's own axis and the error on the other linear ones, which its carriage carries across it.
    #[serde(default)]
    pub across: bool,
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
        /// A shaft that whirls: the speed of its first bending mode at the motor, rad/s, and its damping ratio there.
        whirl: [f64; 2],
    },
    /// The stretch of belt at a motor's pulley, as the motor's angles between which it is on it: the connection it loosens
    /// (`inject::LOOSE_KINDS`) is loose there alone.
    Gate { motor: usize, at: f64, half: f64 },
    /// A spring (N/m, N m/rad) with a damper between axis `axis` and the frame, on the axis's own coordinate: beyond `at` on the side `side`
    /// (+1 above it, -1 below), where it only pushes back; 0 pulls to `at` from both sides. The severity moves `at` by `moves` where
    /// that is not 0, else it is the share of the spring there is.
    Stay { axis: usize, at: f64, moves: f64, side: f64, stiffness: f64, damping: f64 },
    /// The floor under a compliant base (`Machine::shake_floor`) swings to and fro, `hz` a second at up to `speed` m/s.
    Shake { speed: f64, hz: f64 },
    Spot {
        axis: usize,
        /// The middle of the spot, m, as the axis reports it (the tool's), and how far the axis's own coordinate (`Machine::axis_state`)
        /// is ahead of that there: the tool's tip hangs below the slide.
        at: f64,
        ahead: f64,
        width: f64,
        shape: Shape,
        /// N, m, or m per m.
        full: f64,
        /// The axis whose place it goes by (the same, but for a rail's error across its travel), where that axis's travel begins (on its
        /// own coordinate) and how long it is, m.
        along: usize,
        from: f64,
        run: f64,
    },
}

impl Element {
    /// It is the scale's reading that is off (`Injection::scale_dirt`), not the machine.
    pub fn read_only(&self) -> bool {
        matches!(self, Self::Spot { shape, .. } if shape.read_only())
    }
}

/// How each axis's own coordinate follows the motors' angles at `angle` in the rigid kinematics, dx_i / d theta_k: the machine's
/// (`Machine::axis_drive`), else by central differences. One row per axis, one column per motor, in the axis's unit (m or
/// rad, `AxisInfo::unit`) per radian of the motor (per metre of a linear motor): rows of different units must not be
/// added up into one length. With `effects.cable_stretch` it is that of the platform hanging on its stretched cables.
pub fn jacobian(machine: &dyn Machine, angle: &[f64]) -> Vec<Vec<f64>> {
    let (axes, motors) = (machine.axes().len(), machine.motors().len());
    let mut pose = vec![0.0; axes];
    machine.forward(angle, &mut pose);
    if let Some(drive) = machine.axis_drive(&pose) {
        return drive.moves;
    }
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
pub(crate) fn drives(row: &[f64]) -> impl Iterator<Item = usize> + '_ {
    let most = row.iter().fold(0.0f64, |m, j| m.max(j.abs()));
    (0..row.len()).filter(move |&k| most > 0.0 && row[k].abs() > 1e-6 * most)
}

/// The value of `<table>.<motor>.<key>` or `<table>.<key>`, a joint machine's motors by their number (`gearbox.4.ratio`).
pub(crate) fn of_motor(cfg: &Config, table: &str, motor: &str, key: &str) -> Option<f64> {
    let number = motor.trim_start_matches(|c: char| !c.is_ascii_digit());
    [format!("{table}.{motor}.{key}"), format!("{table}.{number}.{key}"), format!("{table}.{key}")]
        .iter()
        .find_map(|path| cfg.f64(path).ok())
}

/// The highest speed `motor` turns at, rad/s, as its drive has it (`DriveParams::max_speed`).
pub fn top_speed(cfg: &Config, motor: &str) -> Result<f64, ConfigError> {
    let own = crate::catalog::motor_config(cfg, motor)?;
    own.positive("drive.max_speed_rad_s").or_else(|_| own.positive("drive.no_load_speed_rad_s"))
}

/// How often `order` comes per revolution of `motor`, or the config key it lacks for that.
pub fn order(cfg: &Config, order: Order, motor: &str, axis: Option<&str>) -> Result<Result<f64, String>, ConfigError> {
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
        Order::PulleyTooth => match (cfg.f64("geometry.pulley_radius_m"), cfg.f64("belt.tooth_pitch_m")) {
            (Ok(pulley), Ok(pitch)) if pitch > 0.0 => Ok(TAU * pulley / pitch / ratio),
            _ => Err("belt.tooth_pitch_m".into()),
        },
        Order::ScrewBearing => Ok(outer / ratio),
        Order::ScrewSpot => screw(1.0)?,
        Order::ScrewReturn => screw(-1.0)?,
    })
}

/// The axes a table of the config drives or guides: those with a table of their own (`rack_x`), else, for a table without a letter, the
/// linear axes that no other drive's table claims; of these, for a screw, those that travel its lead per turn (`moves`: a wafer
/// handler's lift, not its arm's reach; none of a platform on screw legs).
fn axes_of(cfg: &Config, machine: &dyn Machine, table: &str, moves: &[Vec<f64>]) -> Vec<usize> {
    let keys = cfg.number_keys();
    let has = |start: String| keys.iter().any(|k| k.starts_with(&start));
    let axes = machine.axes();
    let own: Vec<usize> = (0..axes.len()).filter(|&i| has(format!("{table}_{}.", axes[i].id))).collect();
    if !own.is_empty() {
        return own;
    }
    let claimed = |id: &str| ["screw", "rack"].iter().any(|t| *t != table && has(format!("{t}_{id}.")));
    let screw = (table == "screw").then(|| cfg.f64("screw.lead_m").ok()).flatten();
    let on_screw = |i: usize| {
        let ratio = |k: usize| of_motor(cfg, "gearbox", machine.motors()[k].id, "ratio").unwrap_or(1.0);
        let per_radian: f64 = moves[i].iter().enumerate().map(|(k, j)| j.abs() * ratio(k)).sum();
        screw.is_none_or(|lead| (per_radian * TAU / lead - 1.0).abs() < 1e-3)
    };
    (0..axes.len()).filter(|&i| axes[i].unit == "m" && !claimed(axes[i].id) && on_screw(i)).collect()
}

/// A screw shaft that turns `order` times per revolution of its motor, of the axis `axis`'s table or the plain one: the damping of its
/// first bending mode, N m s per m^2 of bow, and that mode's speed at the motor (rad/s) with its damping ratio. The shaft's mass counts
/// half, as that of a uniform beam bent into a half sine; its critical speed is the one its rating check has (`BallScrew`).
fn whirling_shaft(cfg: &Config, axis: Option<&str>, order: f64) -> Result<(f64, [f64; 2]), ConfigError> {
    use crate::transmission::{Mounting, STEEL_DENSITY, STEEL_E};
    let own = axis.map(|a| format!("screw_{a}")).filter(|t| cfg.get(&format!("{t}.length_m")).is_ok());
    let table = own.unwrap_or("screw".into());
    let of = |key: &str| {
        let key = format!("{table}.{key}");
        cfg.f64(&key).ok().filter(|v| *v > 0.0).ok_or(ConfigError::Part("error-fault-needs-value", key))
    };
    let (root, length) = (of("root_diameter_m")?, of("length_m")?);
    let key = format!("{table}.mounting");
    let mounting = cfg.get(&key).ok().and_then(|v| v.as_str()).and_then(Mounting::parse);
    let mode = mounting.ok_or(ConfigError::Part("error-fault-needs-value", key))?.mode_factor() / length;
    // sqrt(E I / (rho A)) of a round shaft is sqrt(E / rho) d / 4.
    let critical = mode * mode * (STEEL_E / STEEL_DENSITY).sqrt() * root / 4.0;
    let mass = 0.5 * STEEL_DENSITY * 0.25 * PI * root * root * length;
    let damping = crate::inject::law(cfg, "screw_whirl_damping")?;
    Ok((2.0 * damping * mass * critical, [critical / order, damping]))
}

/// The angles of the motor `motor` between which the place `place` of a belt (its axis's middle without one) runs over its pulley, the
/// stretch as long as the law `width` says; `None` where no axis goes by that motor.
pub fn gate(
    cfg: &Config,
    machine: &dyn Machine,
    motor: usize,
    place: Option<f64>,
    width: &str,
) -> Result<Option<Element>, ConfigError> {
    let axes = machine.axes();
    let mut there: Vec<f64> = axes.iter().map(|a| 0.5 * (a.min + a.max)).collect();
    let mut angle = vec![0.0; machine.motors().len()];
    machine.inverse(&there, &mut angle);
    let moves = jacobian(machine, &angle);
    let Some(axis) = (0..axes.len()).find(|&i| axes[i].unit == "m" && drives(&moves[i]).any(|k| k == motor)) else {
        return Ok(None);
    };
    if let Some(at) = place {
        if !(axes[axis].min..=axes[axis].max).contains(&at) {
            return Err(ConfigError::Invalid("fault.position_m".into()));
        }
        there[axis] = at;
        machine.inverse(&there, &mut angle);
    }
    let half = 0.5 * crate::inject::law(cfg, width)? / moves[axis][motor].abs();
    Ok(Some(Element::Gate { motor, at: angle[motor], half }))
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
    if rule.shape.read_only() && cfg.bool("effects.load_encoder") != Ok(true) {
        return Err(ConfigError::Part("error-fault-needs-effect", "effects.load_encoder".into()));
    }
    let law = crate::inject::law(cfg, &rule.law)?;
    if rule.shape == Shape::Shake {
        if cfg.bool("effects.base_compliance") != Ok(true) {
            return Err(ConfigError::Part("error-fault-needs-effect", "effects.base_compliance".into()));
        }
        let hz = crate::inject::law(cfg, rule.width.as_deref().unwrap_or_default())?;
        return Ok(Some(vec![Element::Shake { speed: law, hz }]));
    }
    let (axes, motors) = (machine.axes(), machine.motors());
    // Which motor moves which axis, in the middle of the travels.
    let middle: Vec<f64> = axes.iter().map(|a| 0.5 * (a.min + a.max)).collect();
    let mut angle = vec![0.0; motors.len()];
    machine.inverse(&middle, &mut angle);
    let moves = jacobian(machine, &angle);
    let unknown = || ConfigError::Part("error-fault-unknown-part", part.to_string());
    let named = selector.map(|s| axes.iter().position(|a| a.id == s));
    if matches!(rule.shape, Shape::Stop | Shape::Hose | Shape::Snag) {
        return stays(cfg, machine, rule, named.map(|a| a.ok_or_else(unknown)).transpose()?, place, law).map(Some);
    }
    let mut out = Vec::new();
    if rule.shape.on_travel() {
        let table = if rule.part == "guide" { "friction" } else { rule.part.as_str() };
        let mut places = axes_of(cfg, machine, table, &moves);
        if rule.shape.read_only() {
            // A scale lies along every axis, the turning ones too.
            places = (0..axes.len()).collect();
        }
        // One chain on a gantry: the first axis's.
        if rule.part == "cable_chain" && selector.is_none() {
            places.truncate(1);
        }
        if rule.part == "linear_motor" {
            places.retain(|&i| drives(&moves[i]).any(|k| machine.motor_linear(k)));
        }
        if let Some(axis) = named {
            let axis = axis.ok_or_else(unknown)?;
            places.retain(|&i| i == axis);
        }
        // (The place, and the axis that is off there.)
        let others = |i: usize| (0..axes.len()).filter(move |&j| j != i && axes[j].unit == "m").map(move |j| (i, j));
        let pairs: Vec<(usize, usize)> = match (rule.across, rule.shape) {
            (false, _) => places.iter().map(|&i| (i, i)).collect(),
            // Clearances in a row add up to one.
            (true, Shape::Play) => {
                let mut all: Vec<(usize, usize)> = places.iter().flat_map(|&i| others(i)).collect();
                all.sort_by_key(|p| p.1);
                all
            }
            (true, _) => places.iter().flat_map(|&i| others(i)).collect(),
        };
        if pairs.is_empty() && !places.is_empty() {
            return Err(ConfigError::Part("error-fault-needs-cross-axis", format!("{part}: {kind}")));
        }
        for (i, off) in pairs {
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
            let width = match (&rule.width, &rule.turn_of) {
                (Some(w), _) => crate::inject::law(cfg, w)?,
                (_, Some(radius)) => TAU * cfg.f64(radius).map_err(|_| lacking(std::slice::from_ref(radius)))?,
                _ => 1.0,
            };
            // (The other axes at the start pose: a tool off its turning axis is then where the config puts it.)
            let mut there = crate::sim::start_pose(cfg, machine)?;
            there[i] = at;
            let (mut state, mut torque) = (Vec::new(), vec![0.0; motors.len()]);
            machine.equilibrium(&there, &mut state, &mut torque);
            let (mut own, mut rate) = (vec![0.0; axes.len()], vec![0.0; axes.len()]);
            machine.axis_state(&state, &mut own, &mut rate);
            if let (Shape::Play, Some(Element::Spot { axis, full: play, .. })) = (rule.shape, out.last_mut())
                && *axis == off
            {
                *play += full;
                continue;
            }
            let travel = axes[i].max - axes[i].min;
            // A belt is as long as its loop, whose two pulleys stand beyond the travel's ends (`Shape::Runout`).
            let (run, beyond) = match rule.shape {
                Shape::Runout => {
                    let of_travel = crate::inject::law(cfg, "belt_loop_per_travel")?;
                    (of_travel * travel, 0.25 * (of_travel - 2.0) * travel)
                }
                _ => (travel, 0.0),
            };
            out.push(Element::Spot {
                axis: off,
                at,
                ahead: own[off] - there[off],
                width,
                shape: rule.shape,
                full,
                along: i,
                from: axes[i].min + own[i] - at - beyond,
                run,
            });
        }
        let keys = if rule.base.is_empty() { &rule.needs } else { &rule.base };
        return if out.is_empty() { Err(lacking(keys)) } else { Ok(Some(out)) };
    }
    // A part on every drive, or one on the drives of some axes.
    let on_axes = matches!(rule.part.as_str(), "belt" | "pulley" | "idler" | "screw" | "roll");
    let places = match (on_axes, rule.part.as_str()) {
        (false, _) => Vec::new(),
        (true, "screw") => axes_of(cfg, machine, "screw", &moves),
        (true, _) => axes_of(cfg, machine, "belt", &moves),
    };
    let motor_named = selector.map(|s| motors.iter().position(|m| m.id == s));
    if let (Some(None), Some(None)) = (motor_named, named) {
        return Err(unknown());
    }
    let mut missing = Vec::new();
    for (k, motor) in motors.iter().enumerate().filter(|(k, _)| !machine.motor_linear(*k)) {
        let axis = places.iter().copied().find(|&i| drives(&moves[i]).any(|d| d == k));
        // (Screws that drive no axis alone are a platform's legs, one per motor.)
        if on_axes && axis.is_none() && !(rule.part == "screw" && places.is_empty()) {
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
                // Faster at the motor's top speed than two base steps a period, it would show as a slow ripple that is not there.
                let sharp = if rule.shape == Shape::Bump {
                    crate::inject::law(cfg, "disturbance_bump_share")?.min(1.0)
                } else {
                    1.0
                };
                let (hz, most) = (order / sharp * top_speed(cfg, motor.id)? / TAU, 0.5 / cfg.positive("sim.dt_s")?);
                if hz > most {
                    let which = format!("{part}/{kind}: {hz:.0} Hz > {most:.0} Hz (sim.dt_s)");
                    return Err(ConfigError::Part("error-fault-too-fast", which));
                }
                let whirling = rule.shape == Shape::Whirl;
                let (full, of_peak) = if rule.base.is_empty() {
                    (law, !whirling)
                } else {
                    (law * value(&rule.base, None).ok_or_else(|| lacking(&rule.base))?, false)
                };
                // A force at a wheel on the gearbox's output, as a torque at the motor.
                let lever = match &rule.lever {
                    Some(key) => {
                        let ratio = of_motor(cfg, "gearbox", motor.id, "ratio").unwrap_or(1.0);
                        cfg.f64(key).map_err(|_| lacking(std::slice::from_ref(key)))? / ratio
                    }
                    None => 1.0,
                };
                let (full, whirl) = if whirling {
                    let (drag, whirl) = whirling_shaft(cfg, axis.map(|i| axes[i].id), order)?;
                    (drag * law * law, whirl)
                } else {
                    (full * lever, [0.0; 2])
                };
                out.push(Element::Turn { motor: k, order, shape: rule.shape, full, of_peak, whirl });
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

/// The springs of a stop in the wrong place and of a hose package, on the axes that have one: the hoses where an axis turns, the stops
/// where the config has theirs. `law` is the way a stop has moved in, m (`stop_moved_at_full_rad` on a turning axis), or a stiffness.
fn stays(
    cfg: &Config,
    machine: &dyn Machine,
    rule: &Rule,
    named: Option<usize>,
    place: Option<f64>,
    law: f64,
) -> Result<Vec<Element>, ConfigError> {
    let (axes, motors) = (machine.axes(), machine.motors());
    let lacking = |keys: &str| ConfigError::Part("error-fault-needs-value", keys.into());
    let there = crate::sim::start_pose(cfg, machine)?;
    let (mut state, mut torque) = (Vec::new(), vec![0.0; motors.len()]);
    machine.equilibrium(&there, &mut state, &mut torque);
    let (mut own, mut rate) = (vec![0.0; axes.len()], vec![0.0; axes.len()]);
    machine.axis_state(&state, &mut own, &mut rate);
    if rule.shape == Shape::Stop && cfg.bool("effects.hard_stops") != Ok(true) {
        return Err(ConfigError::Part("error-fault-needs-effect", "effects.hard_stops".into()));
    }
    let mut out = Vec::new();
    for (axis, a) in axes.iter().enumerate().filter(|(i, _)| named.is_none_or(|n| n == *i)) {
        let turns = a.unit == "rad";
        if place.is_some_and(|x| !(a.min..=a.max).contains(&x)) {
            return Err(ConfigError::Invalid("fault.position_m".into()));
        }
        let ahead = own[axis] - there[axis];
        let middle = 0.5 * (a.min + a.max);
        match rule.shape {
            Shape::Stop => {
                let first = |keys: &[&str]| keys.iter().find_map(|k| cfg.f64(k).ok().filter(|v| *v > 0.0));
                let (stiffness, damping) = if turns {
                    (first(&["joint.stop_stiffness_nm_rad"]), first(&["joint.stop_damping_nm_s_rad"]))
                } else {
                    let of = |what: &str| {
                        let own =
                            [format!("hard_stop.{what}"), format!("slide.stop_{what}"), format!("leg.stop_{what}")];
                        own.iter().find_map(|k| cfg.f64(k).ok().filter(|v| *v > 0.0))
                    };
                    (of("stiffness_n_m"), of("damping_n_s_m"))
                };
                let Some(stiffness) = stiffness else { continue };
                let moves = if turns { crate::inject::law(cfg, "stop_moved_at_full_rad")? } else { law };
                let (at, damping) = (a.max + ahead, damping.unwrap_or(0.0));
                out.push(Element::Stay { axis, at, moves: -moves, side: 1.0, stiffness, damping });
            }
            Shape::Hose if turns => {
                let at = place.unwrap_or(there[axis]) + ahead;
                out.push(Element::Stay { axis, at, moves: 0.0, side: 0.0, stiffness: law, damping: 0.0 });
            }
            Shape::Snag if turns => {
                let at = place.unwrap_or(middle) + ahead;
                out.push(Element::Stay { axis, at, moves: 0.0, side: 1.0, stiffness: law, damping: 0.0 });
            }
            _ => {}
        }
    }
    match rule.shape {
        _ if !out.is_empty() => Ok(out),
        Shape::Stop => Err(lacking("hard_stop.stiffness_n_m, slide.stop_stiffness_n_m, joint.stop_stiffness_nm_rad")),
        _ => Err(ConfigError::Part("error-fault-not-modelled", format!("{}: {}", rule.part, rule.kind))),
    }
}

/// Whether the machine can take the elements: a spot needs a force at the carriage, a transmission error a drive train that gives too.
pub fn check(machine: &mut dyn Machine, state: &[f64], part: &str, elements: &[Element]) -> Result<(), ConfigError> {
    let motors = machine.motors().len();
    let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
    machine.motor_state(state, &mut angle, &mut speed);
    for element in elements {
        if matches!(element, Element::Shake { .. }) && machine.shake_floor(state, 0.0, 0.0).is_none() {
            return Err(ConfigError::Part("error-fault-needs-elastic", part.to_string()));
        }
        if let &Element::Stay { axis, .. } = element {
            let mut unit = vec![0.0; machine.axes().len()];
            unit[axis] = 1.0;
            if !machine.set_axis_force(&unit) {
                return Err(ConfigError::Part("error-fault-not-modelled", part.to_string()));
            }
        }
        if let &Element::Spot { axis, shape, .. } = element
            && !element.read_only()
        {
            let mut unit = vec![0.0; machine.axes().len()];
            unit[axis] = 1.0;
            let taken = machine.set_axis_force(&unit);
            if !taken || (shape.is_error() && holding(machine, &angle, axis).is_none()) {
                return Err(ConfigError::Part("error-fault-needs-elastic", part.to_string()));
            }
        }
    }
    Ok(())
}

/// The drive trains' compliance at the axes with the motors held at `angle`, m/N: C of `holding`, its row and column `i`
/// at least. `None` where the train of axis `i` is not known.
pub(crate) fn compliance(machine: &dyn Machine, angle: &[f64], i: usize) -> Option<Vec<Vec<f64>>> {
    let mut pose = vec![0.0; machine.axes().len()];
    machine.forward(angle, &mut pose);
    match machine.axis_drive(&pose) {
        Some(drive) => Some(drive.compliance),
        None => {
            let (trains, inertia) = (machine.trains(&pose), crate::control::rigid_inertias(machine, &pose));
            let give = |k: usize| {
                let train = trains.get(k).copied().flatten()?;
                Some(1.0 / ((TAU * train.hz).powi(2) * train.load_share * inertia[k]))
            };
            let moves = jacobian(machine, angle);
            let mut out = vec![vec![0.0; pose.len()]; pose.len()];
            for k in drives(&moves[i]) {
                let give = give(k)?;
                for (row, a) in out.iter_mut().zip(&moves) {
                    row.iter_mut().zip(&moves).for_each(|(c, b)| *c += give * a[k] * b[k]);
                }
            }
            Some(out)
        }
    }
}

/// The forces on the axes that move axis `i` alone by 1 m with the motors held at `angle`, N/m: the column of K = C^-1, C the drive
/// trains' compliance there (`Machine::axis_drive`), else each motor's K_k at its shaft (`Machine::trains`) through its travel per
/// radian, C = J diag(1 / K_k) J^T. `None` where the axis's train is rigid.
fn holding(machine: &dyn Machine, angle: &[f64], i: usize) -> Option<Vec<f64>> {
    let compliance = compliance(machine, angle, i)?;
    if !(compliance[i][i] > 0.0) {
        return None;
    }
    // The axes that share a belt or a motor with it.
    let with: Vec<usize> = (0..compliance.len())
        .filter(|&j| compliance[i][j].abs() > 1e-9 * (compliance[i][i] * compliance[j][j]).sqrt())
        .collect();
    let block: Vec<f64> =
        with.iter().flat_map(|&a| with.iter().map(move |&b| (a, b))).map(|(a, b)| compliance[a][b]).collect();
    let unit: Vec<f64> = with.iter().map(|&j| f64::from(u8::from(j == i))).collect();
    let solved = crate::chain::solve(&block, &unit)?;
    let mut out = vec![0.0; compliance.len()];
    with.iter().zip(solved).for_each(|(&j, f)| out[j] = f);
    Some(out)
}

#[derive(Debug, Clone)]
struct Turn {
    motor: usize,
    order: f64,
    shape: Shape,
    amplitude: f64,
    whirl: [f64; 2],
}

#[derive(Debug, Clone)]
struct Spot {
    axis: usize,
    /// On the axis's own coordinate.
    at: f64,
    width: f64,
    shape: Shape,
    amplitude: f64,
    severity: f64,
    along: usize,
    from: f64,
    run: f64,
    /// The force on each axis per newton of the spot, or per metre of an error, and what an error's pair puts on each motor.
    on_axes: Vec<f64>,
    on_motors: Vec<f64>,
}

/// The disturbances in force over a step.
#[derive(Debug, Clone, Default)]
pub struct Loads {
    turns: Vec<Turn>,
    spots: Vec<Spot>,
    /// Per `Element::Stay` its axis, place, side, stiffness and damping.
    stays: Vec<(usize, [f64; 4])>,
    /// The floor's swings (`Element::Shake`), each its highest speed, m/s, and its angular frequency, rad/s; and the time the step begins at, s.
    shakes: Vec<[f64; 2]>,
    since: f64,
    /// The speeds a drag turns round within, rad/s and m/s, and the share of its period a bump lasts.
    smoothing: [f64; 2],
    bump: f64,
    /// The force on the axes' own coordinates at the last stage (`stage`), and the buffers it is worked out in.
    pub force: Vec<f64>,
    pos: Vec<f64>,
    vel: Vec<f64>,
    /// Where the rigid drive trains would have the axes (`Shape::Play`).
    rigid: Vec<f64>,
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
        self.stays.clear();
        self.shakes.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.turns.is_empty() && self.spots.is_empty() && self.stays.is_empty() && self.shakes.is_empty()
    }

    /// The floor swings `hz` times a second at up to `speed` m/s; the step begins at `time`.
    pub fn shake(&mut self, speed: f64, hz: f64, time: f64) {
        self.shakes.push([speed, TAU * hz]);
        self.since = time;
    }

    pub fn shakes(&self) -> bool {
        !self.shakes.is_empty()
    }

    /// Whether some of it acts on the axes' own coordinates (`Machine::set_axis_force`).
    pub fn on_axes(&self) -> bool {
        !(self.spots.is_empty() && self.stays.is_empty())
    }

    /// A torque of `amplitude` (N m) at `motor`, `order` times per revolution.
    pub fn turn(&mut self, motor: usize, order: f64, shape: Shape, amplitude: f64) {
        self.turns.push(Turn { motor, order, shape, amplitude, whirl: [0.0; 2] });
    }

    /// The turning element `element` of a fault at `severity`, of a motor with the peak torque `peak`.
    pub fn turning(&mut self, element: &Element, severity: f64, peak: f64) {
        let &Element::Turn { motor, order, shape, full, of_peak, whirl } = element else { return };
        // (The drag of a shaft that whirls goes with the square of its bow.)
        let severity = if shape == Shape::Whirl { severity * severity } else { severity };
        let amplitude = severity * if of_peak { full * peak } else { full };
        self.turns.push(Turn { motor, order, shape, amplitude, whirl });
    }

    /// The spots `elements` (each with its severity) of the machine at `state` over the coming step.
    pub fn spots(&mut self, machine: &dyn Machine, state: &[f64], elements: &[(f64, Element)]) {
        let motors = machine.motors().len();
        let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
        machine.motor_state(state, &mut angle, &mut speed);
        let (moves, axes) = (jacobian(machine, &angle), machine.axes().len());
        for (severity, element) in elements {
            if let &Element::Stay { axis, at, moves, side, stiffness, damping } = element {
                let share = if moves == 0.0 { *severity } else { 1.0 };
                self.stays.push((axis, [at + severity * moves, side, share * stiffness, share * damping]));
            }
            let &Element::Spot { axis, at, ahead, width, shape, full, along, from, run } = element else { continue };
            let (mut on_axes, mut on_motors) = (vec![0.0; axes], vec![0.0; motors]);
            if shape.is_error() {
                on_axes = holding(machine, &angle, axis).unwrap_or(on_axes);
                for (row, f) in moves.iter().zip(&on_axes) {
                    on_motors.iter_mut().zip(row).for_each(|(t, j)| *t -= f * j);
                }
            } else {
                on_axes[axis] = 1.0;
            }
            self.spots.push(Spot {
                axis,
                at: if shape == Shape::Play { ahead } else { at + ahead },
                width,
                shape,
                amplitude: if shape == Shape::Climb { full } else { severity * full },
                severity: *severity,
                along,
                from,
                run,
                on_axes,
                on_motors,
            });
        }
        (self.force, self.pos, self.vel) = (vec![0.0; axes], vec![0.0; axes], vec![0.0; axes]);
        self.rigid = vec![0.0; axes];
    }

    /// The torques at the motors' angles and speeds and the machine's state `mech`, added to `out`, and the forces on the axes
    /// given to the machine, and the floor put where it is `after` the step's begin (s). Returns the power they take out of the
    /// machine at the motors and at the axes (and the floor), W.
    pub fn stage(
        &mut self,
        machine: &mut dyn Machine,
        mech: &[f64],
        after: f64,
        angle: &[f64],
        speed: &[f64],
        out: &mut [f64],
    ) -> [f64; 2] {
        let mut taken = self.forces(machine, mech, angle, speed, out);
        if self.on_axes() {
            machine.set_axis_force(&self.force);
        }
        if self.shakes() {
            let (mut place, mut rate) = (0.0, 0.0);
            for [most, omega] in &self.shakes {
                let (sin, cos) = (omega * (self.since + after)).sin_cos();
                place += most / omega * sin;
                rate += most * cos;
            }
            taken[1] -= machine.shake_floor(mech, place, rate).unwrap_or(0.0);
        }
        taken
    }

    /// `stage` without giving the machine anything.
    pub fn forces(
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
                // A shaft of bow e swings round at y = e / |1 - rho^2 + 2 i zeta rho|, rho the speed over its critical one (m y'' + c y' +
                // k (y - e exp(i omega t)) = 0); its damping takes c (omega y)^2 of the drive, a torque c omega y^2 at the shaft.
                Shape::Whirl => {
                    let ([critical, damping], squared) = (t.whirl, (w / t.whirl[0]).powi(2));
                    let near = (1.0 - squared).powi(2) + (2.0 * damping * w / critical).powi(2);
                    -t.amplitude * t.order * t.order * w / near
                }
                Shape::Drag => -t.amplitude * 0.5 * (1.0 + turned.cos()) * (w / self.smoothing[0]).tanh(),
                _ => t.amplitude * turned.sin(),
            };
            out[t.motor] += torque;
            taken[0] -= torque * w;
        }
        if !self.on_axes() {
            return taken;
        }
        self.force.fill(0.0);
        machine.axis_state(mech, &mut self.pos, &mut self.vel);
        if self.spots.iter().any(|s| s.shape == Shape::Play) {
            machine.forward(angle, &mut self.rigid);
        }
        for &(axis, [at, side, stiffness, damping]) in &self.stays {
            let (beyond, v) = (self.pos[axis] - at, self.vel[axis]);
            let push = -stiffness * beyond - damping * v;
            // (One that stands on one side pushes back and never holds on, as the machine's own stops, `HardStop::force`.)
            if side == 0.0 || (side * beyond > 0.0 && side * push < 0.0) {
                self.force[axis] += push;
                taken[1] -= push * v;
            }
        }
        for s in &self.spots {
            let v = self.vel[s.axis];
            let from = self.pos[s.along] - s.at;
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
                // A belt that steers to one side by its travel from the place it runs true at meets the flange at `width` over the
                // severity, and has climbed it after as much again.
                Shape::Climb => {
                    -(s.severity * from.abs() / s.width - 1.0).clamp(0.0, 1.0) * (v / self.smoothing[1]).tanh()
                }
                // The idler lengthens the belt by twice its throw; of that the carriage gives way by the share of the loop that is on
                // the side without the idler (the two springs EA / L).
                Shape::Runout => {
                    2.0 * ((self.pos[s.along] - s.from) / s.run).clamp(0.0, 1.0) * (TAU * from / s.width).sin()
                }
                Shape::Bow => (PI * ((self.pos[s.along] - s.from) / s.run).clamp(0.0, 1.0)).sin(),
                // (`at` is what the axis's own coordinate has beyond the tool's.)
                Shape::Play => ((self.pos[s.axis] - self.rigid[s.axis] - s.at) / s.amplitude).clamp(-1.0, 1.0),
                _ => 0.0,
            };
            let size = s.amplitude * shape;
            for ((f, on), v) in self.force.iter_mut().zip(&s.on_axes).zip(&self.vel) {
                *f += size * on;
                taken[1] -= size * on * v;
            }
            // An error's reaction at the motors.
            for ((t, on), w) in out.iter_mut().zip(&s.on_motors).zip(speed) {
                *t += size * on;
                taken[0] -= size * on * w;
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
