//! `ScissorMachine`: a scissor lift from a machine file's `[[machine.scissor]]` node. n stages of crossed arm pairs,
//! each arm L from pin to pin, stand on the base; a screw, turned by the motor through its gearbox, pulls the sliding
//! foot of the lowest stage towards the fixed one and so raises the platform. The tool is the platform's height z.
//!
//! With u the span between the feet, a stage stands s = sqrt(L^2 - u^2) high and the platform h = n s. The gearbox's
//! output turns the screw by theta, which moves the foot by c theta, c = lead / (2 pi): u = u_0 - c theta, u_0 the span
//! at the lowest height. So
//!
//! ```text
//! h = n s,   dh/dtheta = n c u / s,   d2h/dtheta2 = -n c^2 L^2 / s^3
//! ```
//!
//! and by virtual work the screw pulls the foot with F = W dh/du = W n u / s = W n cot(alpha) for a weight W on the
//! platform, alpha the arms' angle to the base: the force ratio grows without bound as the lift folds flat.
//!
//! Dynamics in theta, as the linkage's: M(theta) theta'' + m h' h'' theta'^2 = tau_gear + Q_g, M = J_screw + m h'^2,
//! Q_g = -g m_g h'. m counts the platform, the payload and the arms' vertical motion, arms (4 n^2 - 1) / (12 n^2) (the
//! centres of stage k's arms at (k - 1/2) h / n); m_g the platform, the payload and half the arms.
//! The arms are uniform rods of mass m_a = arms / 2n, all 2n centres at the horizontal u / 2 (the stages stack on the
//! same two feet columns) and at the heights (k - 1/2) s, the feet's rollers without mass of their own. Beside their
//! vertical motion (m above) the centres move sideways at u' / 2 = -c theta' / 2, and each arm turns at
//! alpha' = s' / u (tan alpha = s / u) about its centre, I = m_a L^2 / 12, with s' = c u theta' / s. Their kinetic
//! energy 2n (m_a/2)(u'/2)^2 + 2n (I/2) alpha'^2 adds
//!
//! ```text
//! M_a = arms c^2 (1/4 + L^2 / (12 s^2)),   1/2 dM_a/dtheta theta'^2 = -arms c^3 L^2 u theta'^2 / (12 s^4)
//! ```
//!
//! to M and to the speed term (about 16 % of the vertical motion's share at mid height).
//!
//! The joint is a `RotaryJoint` on the motor's own config (motor, gearbox, brake), without joint friction or stops of its
//! own (the lift's stops are k in the platform's height at either end, k h'^2 on the screw's angle there): the
//! screw's efficiency counts with the gearbox's (effects.gearbox_efficiency); elastic or rigid with
//! effects.joint_elasticity, as the linkage.

use crate::machine::intern;
use crate::netlist::{AxisNode, Kind, MotorNode, NODES, Netlist, Node, Transmission, number};
use sim_components::catalog::motor_config;
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction, ThermalFeedback};
use sim_core::{
    AxisInfo, Config, ConfigError, ENERGY_PARTS, LOSS_PREFIX, Label, Machine, MotorInfo, Part, Scene, Shape,
    SignalInfo, TORQUE_PARTS, ThermalPart,
};
use toml::Value;

const G: f64 = 9.80665;

/// The scissor node, read and checked: its numbers by name (an optional one left out is 0, the screw's efficiency 1)
/// and its gearbox's id.
pub struct ScissorNode {
    pub id: String,
    pub gearbox: String,
    values: Vec<(&'static str, f64)>,
}

impl ScissorNode {
    pub fn value(&self, name: &str) -> f64 {
        self.values.iter().find(|(n, _)| *n == name).map_or(0.0, |(_, v)| *v)
    }
}

/// The netlist of a file with a scissor lift: one axis (its height), one motor, the gearbox and the scissor node; no
/// other node and no belt effect.
pub(crate) fn read(
    cfg: &Config,
    axes: &[Node],
    motors: &[Node],
    gearboxes: &[Node],
    scissors: &[Node],
    others: &[&[Node]],
) -> Result<Netlist, ConfigError> {
    let node = match scissors {
        [node] => node,
        _ => return Err(ConfigError::Invalid(format!("{} (one scissor per file)", scissors[1].path))),
    };
    if let Some(other) = others.iter().find_map(|nodes| nodes.first()) {
        return Err(ConfigError::Invalid(format!(
            "{} (a file with a scissor lift has an axis, a motor, a gearbox and the scissor only)",
            other.path
        )));
    }
    let effects = cfg.get("effects").ok().and_then(Value::as_table);
    for (effect, on) in effects.into_iter().flatten() {
        if effect.starts_with("belt_") && on.as_bool() == Some(true) {
            return Err(ConfigError::Invalid(format!("effects.{effect} (a scissor lift has no belt: switch it off)")));
        }
    }
    let id_of = |n: &Node| n.table["id"].as_str().unwrap_or_default().to_string();
    let one = |nodes: &[Node], field: &str, list: &str| -> Result<usize, ConfigError> {
        let id = node.text(field)?.unwrap_or_default();
        match nodes.iter().position(|n| n.table["id"].as_str() == Some(id)) {
            Some(i) if nodes.len() == 1 => Ok(i),
            Some(_) => Err(ConfigError::Invalid(format!("{} (one machine.{list} node)", node.at(field)))),
            None => Err(ConfigError::Invalid(format!("{} = \"{id}\"", node.at(field)))),
        }
    };

    let fields = NODES.iter().find(|(list, ..)| *list == "scissor").map_or(&[][..], |(_, _, f)| *f);
    let (mut refs, mut values) = (Vec::new(), Vec::new());
    for f in fields.iter().filter(|f| f.kind == Kind::Number) {
        let v = node.get(f.name).map(|v| number(cfg, v, &node.at(f.name), &mut refs)).transpose()?;
        let v = v.unwrap_or(if f.name == "screw_efficiency" { 1.0 } else { 0.0 });
        let positive = !["payload_kg", "screw_inertia_kgm2", "arms_kg", "stop_stiffness_n_m", "stop_damping_n_s_m"]
            .contains(&f.name);
        if if positive { !(v > 0.0) } else { !(v >= 0.0) } {
            return Err(ConfigError::Invalid(node.at(f.name)));
        }
        values.push((f.name, v));
    }
    let value = |name: &str| values.iter().find(|(n, _)| *n == name).map_or(0.0, |(_, v)| *v);
    let stages = value("stages");
    for (field, bad, why) in [
        ("stages", stages.fract() != 0.0, "a whole number"),
        ("screw_efficiency", value("screw_efficiency") > 1.0, "at most 1"),
        ("max_height_m", value("max_height_m") <= value("min_height_m"), "above min_height_m"),
        ("max_height_m", value("max_height_m") >= stages * value("arm_m"), "below stages times arm_m"),
    ] {
        if bad {
            return Err(ConfigError::Invalid(format!("{} ({why})", node.at(field))));
        }
    }

    let axis = &axes[one(axes, "axis", "axis")?];
    for field in ["stroke_m", "stroke_rad", "incline_deg", "cable_chain"] {
        if axis.get(field).is_some() {
            return Err(ConfigError::Invalid(format!(
                "{} (a scissor lift's axis takes its range from min_height_m and max_height_m)",
                axis.at(field)
            )));
        }
    }
    let axis_id = id_of(axis);
    let axis_key = axis.text("key")?.map_or_else(|| format!("axis-{axis_id}"), str::to_string);
    let gearbox = &gearboxes[one(gearboxes, "gearbox", "gearbox")?];
    let motor_id = gearbox.text("motor")?.unwrap_or_default();
    let motor = match motors.iter().position(|n| n.table["id"].as_str() == Some(motor_id)) {
        Some(m) if motors.len() == 1 => &motors[m],
        _ => return Err(ConfigError::Invalid(format!("{} = \"{motor_id}\" (the one motor)", gearbox.at("motor")))),
    };
    let key = motor.text("key")?.map_or_else(|| format!("motor-{motor_id}"), str::to_string);
    Ok(Netlist {
        arm: None,
        axes: vec![AxisNode {
            id: axis_id,
            key: axis_key,
            stroke: value("max_height_m") - value("min_height_m"),
            incline_deg: 90.0,
            cable_chain: false,
            rotary: false,
        }],
        // What drives the platform is the scissor, which the netlist's transmissions do not describe.
        motors: vec![MotorNode {
            id: motor_id.to_string(),
            key,
            radius: 1.0,
            inertia: 0.0,
            pulley: String::new(),
            at: None,
            drawn_at: None,
            body: None,
            clockwise: false,
            transmission: Transmission::Belt,
            axis: None,
            worm: None,
        }],
        sections: Vec::new(),
        bodies: Vec::new(),
        guides: Vec::new(),
        idlers: Vec::new(),
        frame: None,
        spans: Vec::new(),
        lean: None,
        refs,
        values: Vec::new(),
        linkage: None,
        scissor: Some(ScissorNode { id: id_of(node), gearbox: id_of(gearbox), values }),
        gantry: None,
        tcp: None,
    })
}

/// Effects that take energy out or put it in: the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 6] =
    ["motor_friction", "gearbox_efficiency", "gearbox_drag", "gearbox_lost_motion", "torque_ripple", "holding_brake"];

// Elastic state: [theta, omega, rotor angle, rotor speed, brake]; rigid: [theta, omega, brake].
const N_ELASTIC: usize = 5;
const N_RIGID: usize = 3;

/// The stages' geometry: their number n, the arms' length L, the screw's lever c = lead / (2 pi) (m of the foot per
/// rad of the screw) and the feet's span u_0 at the angle 0, the lowest height.
#[derive(Debug, Clone, Copy)]
pub struct Stages {
    pub stages: f64,
    pub arm: f64,
    pub lever: f64,
    pub span_low: f64,
}

impl Stages {
    /// The platform's height and its first and second derivative by the screw's angle theta.
    pub fn height(&self, theta: f64) -> [f64; 3] {
        let (n, c, l) = (self.stages, self.lever, self.arm);
        let u = self.span_low - c * theta;
        let s = (l * l - u * u).max(0.0).sqrt();
        [n * s, n * c * u / s, -n * c * c * l * l / s.powi(3)]
    }

    /// What the arms' turning and sideways motion add at the screw angle theta, for arms of total mass `arms`: to the
    /// mass M (arms c^2 (1/4 + L^2 / (12 s^2))) and to the speed term (1/2 dM/dtheta, per theta'^2).
    pub fn arm_motion(&self, theta: f64, arms: f64) -> (f64, f64) {
        let (c, l) = (self.lever, self.arm);
        let u = self.span_low - c * theta;
        let s = (self.height(theta)[0] / self.stages).max(1e-9);
        (arms * c * c * (0.25 + l * l / (12.0 * s * s)), -arms * c.powi(3) * l * l * u / (12.0 * s.powi(4)))
    }

    /// The screw's angle for a height; NaN out of reach.
    pub fn angle(&self, h: f64) -> f64 {
        let s = h / self.stages;
        let u = (self.arm * self.arm - s * s).sqrt();
        if h > 0.0 && u.is_finite() { (self.span_low - u) / self.lever } else { f64::NAN }
    }

    /// The force the screw pulls the foot with to hold the weight `w` (N) at the height h: W n u / s = W n cot(alpha).
    pub fn actuator_force(&self, w: f64, h: f64) -> f64 {
        let s = h / self.stages;
        w * self.stages * (self.arm * self.arm - s * s).sqrt() / s
    }
}

pub struct ScissorMachine {
    geometry: Stages,
    min_height: f64,
    max_height: f64,
    /// The screw's inertia at the gearbox output; the moving mass m (without the payload) and the weight's mass m_g.
    screw_inertia: f64,
    m_moving: f64,
    /// The arms' total mass, for their turning and sideways motion.
    arms: f64,
    m_weight: f64,
    m_payload: f64,
    /// The share of the payload on the platform (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    brake_engaged: bool,
    /// An obstacle's push on the platform along z (`Machine::set_tool_force`), N; held until changed.
    tool_push: f64,
    /// The screw's efficiency (1 with effects.gearbox_efficiency off), which the gearbox's carries.
    screw_efficiency: f64,
    joint: RotaryJoint,
    /// The stops on the screw's angle at the lowest and the highest height (`from_node`).
    stops: [HardStop; 2],
    thermal: Option<ThermalFeedback>,
    elastic: bool,
    g: f64,
    axes: [AxisInfo; 1],
    motors: [MotorInfo; 1],
    gearbox_id: &'static str,
    id: &'static str,
    rest_slack: f64,
}

impl ScissorMachine {
    pub fn from_node(cfg: &Config, net: &Netlist, node: &ScissorNode) -> Result<Self, ConfigError> {
        let v = |name: &str| node.value(name);
        let (stages, arm, lever) = (v("stages"), v("arm_m"), v("lead_m") / std::f64::consts::TAU);
        let (min_height, max_height) = (v("min_height_m"), v("max_height_m"));
        let span_low = (arm * arm - (min_height / stages).powi(2)).sqrt();
        let own = motor_config(cfg, &net.motors[0].id)?;
        let theta_max = (span_low - (arm * arm - (max_height / stages).powi(2)).sqrt()) / lever;
        let free = ShaftFriction::NONE;
        // The stops are those of the platform's height, carried to the screw's angle through h' at each end: k_theta =
        // k h'^2 (and the damper alike), the spring's energy and force being the same in either coordinate. h' differs
        // between the ends (3.1 times on the shipped lift), so each end has its own; the joint has none.
        let on = cfg.bool("effects.hard_stops")?;
        let stop = |theta: f64| {
            let squared = if on { Stages { stages, arm, lever, span_low }.height(theta)[1].powi(2) } else { 0.0 };
            HardStop {
                stiffness: v("stop_stiffness_n_m") * squared,
                damping: v("stop_damping_n_s_m") * squared,
                ..HardStop::NONE
            }
        };
        let stops = [stop(0.0), stop(theta_max)];
        let none = HardStop::NONE;
        let mut joint = RotaryJoint::with(&own, free, none, (0.0, theta_max))?;
        let counts = cfg.bool("effects.gearbox_efficiency")?;
        let screw_efficiency = if counts { v("screw_efficiency") } else { 1.0 };
        joint.gearbox.efficiency *= screw_efficiency;
        let axis = &net.axes[0];
        let arms = v("arms_kg");
        let mut machine = Self {
            geometry: Stages { stages, arm, lever, span_low },
            min_height,
            max_height,
            screw_inertia: v("screw_inertia_kgm2"),
            m_moving: v("platform_kg") + arms * (4.0 * stages * stages - 1.0) / (12.0 * stages * stages),
            arms,
            m_weight: v("platform_kg") + 0.5 * arms,
            m_payload: if cfg.bool("effects.payload")? { v("payload_kg") } else { 0.0 },
            payload_share: 1.0,
            brake_engaged: false,
            tool_push: 0.0,
            screw_efficiency,
            joint,
            stops,
            thermal: ThermalFeedback::from_config(cfg)?,
            elastic: cfg.bool("effects.joint_elasticity")?,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            axes: [AxisInfo {
                id: intern(&axis.id),
                key: intern(&axis.key),
                unit: "m",
                min: min_height,
                max: max_height,
                max_vel: cfg.positive(&format!("axis.{}.max_velocity_m_s", axis.id))?,
                max_acc: cfg.positive(&format!("axis.{}.max_acceleration_m_s2", axis.id))?,
                max_jerk: cfg.positive(&format!("axis.{}.max_jerk_m_s3", axis.id))?,
            }],
            motors: [MotorInfo { id: intern(&net.motors[0].id), key: intern(&net.motors[0].key) }],
            // The warmth's id is that of the gearbox's loss.
            gearbox_id: intern(&format!("gearbox_{}", net.motors[0].id)),
            id: intern(&node.id),
            rest_slack: 0.0,
        };
        machine.rest_slack = machine.rest_sag();
        // The least inertia the screw drives over the stroke, the platform empty (`Gearbox::fit_switch`).
        machine.payload_share = 0.0;
        let least =
            (0..=32).map(|i| machine.load(theta_max * f64::from(i) / 32.0, 0.0).0).fold(f64::INFINITY, f64::min);
        machine.payload_share = 1.0;
        machine.joint.gearbox.fit_switch(least);
        Ok(machine)
    }

    fn height(&self, theta: f64) -> [f64; 3] {
        self.geometry.height(theta)
    }
    fn angle(&self, h: f64) -> f64 {
        self.geometry.angle(h)
    }

    fn m_nt(&self) -> f64 {
        self.m_moving + self.payload_share * self.m_payload
    }
    fn m_g(&self) -> f64 {
        self.m_weight + self.payload_share * self.m_payload
    }

    /// M, the velocity term m h' h'' w^2 and Q_g at theta and its speed w.
    fn load(&self, theta: f64, w: f64) -> (f64, f64, f64) {
        let [_, d1, d2] = self.height(theta);
        let (turn, turn_rate) = self.geometry.arm_motion(theta, self.arms);
        (
            self.screw_inertia + self.m_nt() * d1 * d1 + turn,
            (self.m_nt() * d1 * d2 + turn_rate) * w * w,
            -self.g * self.m_g() * d1,
        )
    }

    /// An obstacle's push F on the platform (`set_tool_force`) on the arms' angle, h' F: in the equations of motion
    /// only, not in the feedforward or the state at rest.
    fn push(&self, theta: f64) -> f64 {
        self.tool_push * self.height(theta)[1]
    }

    /// The stop of the end the screw's angle `theta` is nearer to (0 at the lowest height, the joint's top at the highest).
    fn stop(&self, theta: f64) -> &HardStop {
        &self.stops[usize::from(theta > 0.5 * self.joint.range.1)]
    }

    /// The torque of the joint (no friction of its own) and of the stops on the screw at `theta` turning at `w`.
    fn joint_torque(&self, theta: f64, w: f64) -> f64 {
        self.joint.output_torque(theta, w) + self.stop(theta).force(theta, w, self.joint.range.1)
    }

    fn rotor(&self, s: &[f64]) -> (f64, f64) {
        if self.elastic { (s[2], s[3]) } else { (self.joint.ratio() * s[0], self.joint.ratio() * s[1]) }
    }
    fn brake(&self, s: &[f64]) -> f64 {
        s[if self.elastic { 4 } else { 2 }]
    }

    /// Rigid model: theta'', the torque into the gearbox (after the rotor's own acceleration) and out of it.
    fn rigid_solve(&self, s: &[f64], torque: f64) -> (f64, f64, f64) {
        let (theta, w) = (s[0], s[1]);
        let (rotor, rotor_speed) = self.rotor(s);
        let (mass, velocity, gravity) = self.load(theta, w);
        let j = &self.joint;
        let drive = j.rigid_drive(torque, rotor, rotor_speed, self.brake(s), self.brake_engaged).0;
        let rest = gravity + self.push(theta) - velocity + self.joint_torque(theta, w);
        let first = (drive + rest) / (mass + j.reflected_inertia());
        let loss = j.gearbox.loss_factor(drive - j.reflected_inertia() * first, w);
        let acc = (loss * drive + rest) / (mass + loss * j.reflected_inertia());
        let into = drive - j.reflected_inertia() * acc;
        (acc, into, loss * into)
    }

    fn acceleration(&self, s: &[f64], torque: f64) -> f64 {
        let mut d = [0.0; N_ELASTIC];
        self.derivatives(s, &[torque], &mut d);
        d[1]
    }

    fn gear(&self, s: &[f64], torque: f64) -> f64 {
        if self.elastic {
            self.joint.gearbox.torque(s[2], s[3], s[0], s[1]).output
        } else {
            self.rigid_solve(s, torque).2
        }
    }

    /// The shaft's friction with the brake, the gearbox's loss, and what the ripple gives off (W); and the gearbox's
    /// loss as a torque at the rotor.
    fn losses(&self, s: &[f64], torque: f64) -> ([f64; 3], f64) {
        let (theta, w) = (s[0], s[1]);
        let (rotor, rotor_speed) = self.rotor(s);
        let j = &self.joint;
        let [_, stop, shaft, drag] = j.losses(theta, w, rotor_speed, self.brake(s), self.brake_engaged);
        let stop = stop + self.stop(theta).loss_power(theta, w, j.range.1);
        let (gear, at_rotor) = if self.elastic {
            let g = j.gearbox.torque(s[2], s[3], theta, w);
            (j.gearbox.loss_power(s[2], s[3], theta, w), g.rotor - g.output / j.ratio())
        } else {
            let (_, into, out) = self.rigid_solve(s, torque);
            ((into - out) * w, (into - out) / j.ratio())
        };
        ([shaft, gear + drag, (torque - j.ripple.apply(torque, rotor)) * rotor_speed + stop], at_rotor)
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let (theta, w) = (s[0], s[1]);
        let (mass, ..) = self.load(theta, w);
        let mut kinetic = 0.5 * mass * w * w;
        let potential = self.g * self.m_g() * self.height(theta)[0];
        let mut elastic = self.joint.stop_energy(theta) + self.stop(theta).energy(theta, self.joint.range.1);
        if self.elastic {
            kinetic += 0.5 * self.joint.rotor_inertia * s[3] * s[3];
            elastic += self.joint.gearbox.energy(s[2], s[0]);
        } else {
            kinetic += 0.5 * self.joint.reflected_inertia() * w * w;
        }
        [kinetic, potential, elastic]
    }

    /// How far the motor's pose can be from the platform's at rest: the gearbox twisted by what it holds over its
    /// stiffness and half its backlash, through dh/dtheta, over 21 heights, payload on; plus a tenth. At least 0.1 mm;
    /// that alone in the rigid model.
    fn rest_sag(&self) -> f64 {
        if !self.elastic {
            return 1e-4;
        }
        let gear = &self.joint.gearbox;
        let most = (0..=20)
            .map(|k| self.min_height + (self.max_height - self.min_height) * k as f64 / 20.0)
            .map(|h| {
                let [_, d1, _] = self.height(self.angle(h));
                let held = self.g * (self.m_weight + self.m_payload) * d1;
                d1 * (held / gear.stiffness + gear.half_backlash)
            })
            .fold(0.0, f64::max);
        (1.1 * most).max(1e-4)
    }
}

impl Machine for ScissorMachine {
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        motors[0] = self.joint.ratio() * self.angle(tool[0]);
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        tool[0] = self.height(motors[0] / self.joint.ratio())[0];
    }
    fn state_len(&self) -> usize {
        if self.elastic { N_ELASTIC } else { N_RIGID }
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let theta = self.angle(tool[0]);
        let (_, _, gravity) = self.load(theta, 0.0);
        let j = &self.joint;
        let out = -gravity - self.joint_torque(theta, 0.0);
        let rotor = j.ratio() * (theta + if self.elastic { j.gearbox.static_twist_at(theta, out) } else { 0.0 });
        state.clear();
        state.extend([theta, 0.0]);
        if self.elastic {
            state.extend([rotor, 0.0]);
        }
        state.push(0.0);
        torque[0] = j.ripple.invert(out / j.ratio(), rotor);
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let j = &self.joint;
        if !self.elastic {
            let (acc, ..) = self.rigid_solve(s, torque[0]);
            let rotor_speed = self.rotor(s).1;
            out[..3].copy_from_slice(&[s[1], acc, j.brake.torque(self.brake_engaged, rotor_speed, s[2]).1]);
            return;
        }
        let (theta, w) = (s[0], s[1]);
        let (mass, velocity, gravity) = self.load(theta, w);
        let (gear, rotor_acc, brake_rate) = j.rotor(torque[0], s[2], s[3], theta, w, s[4], self.brake_engaged);
        let acc = (gear.output + gravity + self.push(theta) - velocity + self.joint_torque(theta, w)) / mass;
        out[..5].copy_from_slice(&[w, acc, s[3], rotor_acc, brake_rate]);
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let [h, d1, _] = self.height(s[0]);
        (pos[0], vel[0]) = (h, d1 * s[1]);
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        s[1] = vel[0] / self.height(s[0])[1];
        if self.elastic {
            s[3] = self.joint.ratio() * s[1];
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        (pos[0], vel[0]) = self.rotor(s);
    }

    /// Rigid, loss-free, at rest: theta'' = z'' / h', M theta'' - Q_g over the ratio, plus the rotor's J i theta''.
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        let theta = self.angle(pos[0]);
        let (mass, _, gravity) = self.load(theta, 0.0);
        let acc = acc[0] / self.height(theta)[1];
        let j = &self.joint;
        out[0] = (mass * acc - gravity) / j.ratio() + j.rotor_inertia * j.ratio() * acc;
    }

    /// With the speed: theta' = z' / h', theta'' = (z'' - h'' theta'^2) / h', and J_screw theta'' + m h' z'' - Q_g at
    /// the screw, plus the arms' turning and sideways motion, M_a theta'' + 1/2 dM_a/dtheta theta'^2.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let theta = self.angle(pos[0]);
        let [_, d1, d2] = self.height(theta);
        let (_, _, gravity) = self.load(theta, 0.0);
        let w = vel[0] / d1;
        let theta_acc = (acc[0] - d2 * w * w) / d1;
        let (turn, turn_rate) = self.geometry.arm_motion(theta, self.arms);
        let j = &self.joint;
        out[0] = (self.screw_inertia * theta_acc + self.m_nt() * d1 * acc[0] + turn * theta_acc + turn_rate * w * w
            - gravity)
            / j.ratio()
            + j.rotor_inertia * j.ratio() * theta_acc;
    }

    /// The rigid model at theta'' = 0: the shaft's friction and the gearbox's and the screw's loss on the weight
    /// (`Gearbox::friction_at_rotor`; the joint has no friction of its own).
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let theta = self.angle(pos[0]);
        let (w, j) = (vel[0] / self.height(theta)[1], &self.joint);
        out[0] = j.shaft.torque(j.ratio() * w) + j.gearbox.friction_at_rotor(0.0, -self.load(theta, 0.0).2, w);
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }
    /// What moves on the frame, as the dynamics have it (the module): the platform with the payload at its height h,
    /// rising at h'; per stage k its two arms' centres (2 m_a, m_a = arms / 2n), crossing at the horizontal x_f + u / 2
    /// from the fixed foot x_f (where the drawing has it at the lowest height, -u_0 / 2) and at (k - 1/2) s, moving at
    /// u' / 2 = -c theta' / 2 and (k - 1/2) s'; the two arms of a stage turn opposite ways, so their spins cancel; the
    /// screw (along x, at theta') and the rotor spin about x. An obstacle's push is not in its outside force: a
    /// compliant base takes it through the tool's shift (`base::Based`).
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        use sim_components::base::{add_point, add_spin};
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let Stages { stages, lever, span_low, .. } = self.geometry;
        let (theta, w) = (s[0], s[1]);
        let [h, d1, _] = self.height(theta);
        let (u, du) = (span_low - lever * theta, -lever * w);
        let (stage, rise) = (h / stages, d1 * w / stages);
        let platform = self.m_weight - 0.5 * self.arms + self.payload_share * self.m_payload;
        add_point(&mut f, platform, [0.0, 0.0, h], [0.0, 0.0, d1 * w]);
        let pair = self.arms / stages;
        for k in 0..stages as usize {
            let up = k as f64 + 0.5;
            add_point(&mut f, pair, [-0.5 * span_low + 0.5 * u, 0.0, up * stage], [0.5 * du, 0.0, up * rise]);
        }
        add_spin(&mut f, [1.0, 0.0, 0.0], self.screw_inertia, w);
        add_spin(&mut f, [1.0, 0.0, 0.0], self.joint.rotor_inertia, self.rotor(s).1);
        Some(f)
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    /// The push acts on the platform, the tool (`push`): h' F on the arms' angle, whose power is F times the platform's
    /// speed.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.tool_push = force[0];
        true
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        self.stop(s[0]).substeps(s[0], s[1], self.joint.range.1, dt)
    }
    /// The gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`).
    fn after_step(&mut self, s: &mut [f64], _dt: f64) {
        if self.elastic {
            self.joint.gearbox.commit(s[2], s[0]);
        }
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        vec![(0, &self.joint.gearbox.loose)]
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        vec![&mut self.joint.gearbox.loose]
    }
    fn memory(&self) -> Vec<f64> {
        self.joint.gearbox.anchor.to_vec()
    }
    fn set_memory(&mut self, memory: &[f64]) {
        sim_components::mech::Gearbox::set_anchors([&mut self.joint.gearbox], memory)
    }

    fn set_part_temperatures(&mut self, rises: &[f64]) {
        if let (Some(law), Some(rise), false) = (&self.thermal, rises.first(), self.joint.gearbox.is_coupling()) {
            self.joint.gearbox.efficiency = law.gearbox_efficiency(*rise) * self.screw_efficiency;
        }
    }
    fn setpoint_slack(&self) -> f64 {
        self.rest_slack
    }
    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        let inside = tool.len() == 1 && tool[0] >= self.min_height - slack && tool[0] <= self.max_height + slack;
        (!inside).then_some("error-target-out-of-range")
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let (motor, axis) = (&self.motors[0], &self.axes[0]);
        let mut out = vec![
            SignalInfo::new(format!("gearbox.{}.output_torque", motor.id), motor.key, "quantity-gearbox-torque", "N m"),
            SignalInfo::new(format!("scissor.{}.actuator_force", self.id), axis.key, "quantity-joint-force", "N"),
        ];
        out.extend(TORQUE_PARTS.map(|part| {
            SignalInfo::new(
                format!("motor.{}.torque_{part}", motor.id),
                motor.key,
                &format!("quantity-torque-{part}"),
                "N m",
            )
        }));
        let gear = if self.joint.gearbox.is_coupling() {
            "quantity-coupling-loss-power"
        } else {
            "quantity-gearbox-loss-power"
        };
        out.extend([
            SignalInfo::new(
                format!("{LOSS_PREFIX}shaft_{}", motor.id),
                motor.key,
                "quantity-shaft-friction-power",
                "W",
            ),
            SignalInfo::new(format!("{LOSS_PREFIX}gearbox_{}", motor.id), motor.key, gear, "W"),
            SignalInfo::new(format!("{LOSS_PREFIX}other"), "loss-other", "quantity-power-given-off", "W"),
        ]);
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        out
    }

    /// The gearbox's output torque, and the force on the sliding foot, the screw's torque over its lever c. The joint's
    /// gearbox carries the screw's loss too, so `gear` is the torque after the screw: the gearbox's own shaft carries
    /// more of it while it drives (gear / eta_s) and less while the load drives it back (gear eta_s), as the registered
    /// screw axes report.
    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let gear = self.gear(s, torque[0]);
        let shaft = shaft_torque(gear, s[1], self.screw_efficiency);
        out.extend([shaft, gear / self.geometry.lever]);
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (theta, w) = (s[0], s[1]);
        let j = &self.joint;
        let (mass, velocity, gravity) = self.load(theta, w);
        let acc = self.acceleration(s, torque[0]);
        let (powers, gear_at_rotor) = self.losses(s, torque[0]);
        let rotor_speed = self.rotor(s).1;
        let held = j.brake.torque(self.brake_engaged, rotor_speed, self.brake(s)).0;
        let parts = [
            (mass * acc + velocity + j.reflected_inertia() * acc) / j.ratio(),
            -gravity / j.ratio(),
            j.shaft.torque(rotor_speed) + held + gear_at_rotor,
        ];
        out.extend(parts);
        out.push(torque[0] - parts.iter().sum::<f64>());
        out.extend(powers);
        out.extend(self.energy_parts(s));
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque[0]).0);
    }

    fn thermal_parts(&self) -> Vec<ThermalPart> {
        if self.joint.gearbox.is_coupling() {
            return Vec::new();
        }
        vec![ThermalPart {
            id: self.gearbox_id,
            kind: "gearbox",
            owner_key: self.motors[0].key,
            scene_part: "gearbox",
            scene_index: 0,
        }]
    }

    /// The lift from the front: the base, the motor and gearbox at the fixed foot, the screw through the nut on the sliding
    /// foot's axle, the crossed arms of every stage in two planes, each pair on its pins, the platform and the payload on it.
    /// The left ends stand one over the other; the right ones slide as the arms rise.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, Motor, facing, inclined, scale};
        let h = self.height(s[0])[0];
        let (rotor, rotor_speed) = self.rotor(s);
        let Stages { stages, arm, lever, .. } = self.geometry;
        let (n, u) = (stages as usize, (arm * arm - (h / stages).powi(2)).max(0.0).sqrt());
        let (grey, steel) = ([0.62, 0.64, 0.68], [0.7, 0.7, 0.74]);
        out.parts.clear();
        out.labels.clear();
        let width = arm.max(0.2);
        // The pins lie half an arm's width off the base and the platform.
        let (pins, left) = (-0.02, -0.5 * width);
        let slide = left + u;
        let base = Shape::Box { size: [width + 0.2, 0.44, 0.04] };
        out.parts.push(Part::new("base", base, [0.0, 0.0, pins - 0.04], grey));
        // A positive screw angle draws the sliding foot in, towards the motor: a right-hand thread's nut goes the way the
        // screw's turn, clockwise seen from the motor, drives it.
        let (up, inwards) = ([0.0, 0.0, 1.0], facing([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]));
        let motor = Motor {
            size: [0.09, 0.14, 0.09],
            gearbox: Some([0.04, 0.06]),
            rotor,
            reversed: false,
            color: [0.9, 0.45, 0.1],
        };
        let output = [left - 0.15, 0.0, pins];
        draw::motor(&mut out.parts, motor, &inwards, output);
        let plug = motor.plug(&inwards, output);
        let aside = |y: f64, z: f64| [plug[1][0], y, z];
        draw::motor_cable(
            &mut out.parts,
            &[plug[0], plug[1], aside(-0.09, 0.03), aside(-0.12, -0.065), aside(-0.3, -0.07)],
        );
        let (from, to) = (left - 0.1, 0.5 * width + 0.02);
        let screw = Shape::Screw { radius: 0.008, length: to - from, lead: std::f64::consts::TAU * lever };
        let thread = Part::new("screw", screw, [0.5 * (from + to), 0.0, pins], [0.5, 0.5, 0.55]);
        out.parts.push(thread.facing(inwards).turned(s[0]));
        draw::coupling(&mut out.parts, &inwards, [left - 0.125, 0.0, pins], 0.018, 0.04, s[0]);
        for x in [left - 0.08, to] {
            draw::bearing_block(&mut out.parts, &inwards, [x, 0.0, pins], 0.009);
        }
        let nut = Shape::Box { size: [0.05, 0.05, 0.034] };
        out.parts.push(Part::new("nut", nut, [slide, 0.0, pins], [0.35, 0.37, 0.42]).seen());
        let stage = h / stages;
        let tilt = stage.atan2(u);
        for (k, side) in (0..n).flat_map(|k| [(k, -0.19), (k, 0.19)]) {
            let (low, high) = (pins + k as f64 * stage, pins + (k + 1) as f64 * stage);
            // The two arms of a pair side by side, the one that rises to the right outside.
            for (y, a, b, turn) in [(1.0, left, slide, tilt), (-1.0, slide, left, -tilt)] {
                let y = side + 0.012 * y * f64::signum(side);
                let shape = Shape::Box { size: [arm + 0.03, 0.02, 0.03] };
                let part = Part::new("arm", shape, [0.5 * (a + b), y, 0.5 * (low + high)], [0.2, 0.22, 0.26]);
                out.parts.push(part.facing(inclined(turn)));
            }
            let pin = Shape::Cylinder { radius: 0.007, length: 0.052 };
            for at in [[left, side, low], [slide, side, low], [left + 0.5 * u, side, 0.5 * (low + high)]] {
                out.parts.push(Part::new("joint-pin", pin.clone(), at, steel).seen());
            }
            if k + 1 == n {
                for x in [left, slide] {
                    out.parts.push(Part::new("joint-pin", pin.clone(), [x, side, high], steel).seen());
                }
            }
        }
        for z in [pins, pins + h] {
            let axle = Shape::Cylinder { radius: 0.007, length: 0.36 };
            out.parts.push(Part::new("joint-pin", axle, [slide, 0.0, z], steel).seen());
        }
        for z in [pins, h + pins] {
            // The brackets that hold the fixed ends' pins on the base and under the platform.
            for y in [-0.155, 0.155] {
                let bracket = Shape::Box { size: [0.03, 0.012, 0.04] };
                out.parts.push(Part::new("bracket", bracket, [left, y, z], grey).seen());
            }
        }
        let ends = [self.min_height, self.max_height].map(|h| (arm * arm - (h / stages).powi(2)).max(0.0).sqrt());
        for (end, way, gap) in [(ends[0], -1.0, 0.035), (ends[1], 1.0, -0.035)] {
            draw::limit_stop(&mut out.parts, [left + end + gap, 0.06, pins], [way, 0.0, 0.0], scale(up, -0.02));
        }
        let plate = Shape::Box { size: [width + 0.04, 0.44, 0.03] };
        out.parts.push(Part::new("platform", plate, [0.0, 0.0, h + 0.015], [0.55, 0.55, 0.6]));
        if self.payload_share > 0.0 && self.m_payload > 0.0 {
            out.parts.push(Part::new(
                "payload",
                Shape::Box { size: [0.2, 0.2, 0.15] },
                [0.0, 0.0, h + 0.105],
                [0.2, 0.7, 0.3],
            ));
        }
        out.labels.push(Label {
            pos: [left - 0.28, 0.0, 0.1],
            owner_key: self.motors[0].key,
            value: rotor_speed * 60.0 / std::f64::consts::TAU,
            unit_key: "unit-rpm",
            decimals: 0,
        });
        out.labels.push(Label {
            pos: [0.5 * width + 0.1, 0.0, h],
            owner_key: self.axes[0].key,
            value: h,
            unit_key: "unit-m",
            decimals: 3,
        });
    }

    /// What the arms lift the platform with, and what the screw draws the sliding foot in with.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let h = self.height(s[0])[0];
        let acc = sim_components::base::tool_rates(self, s, torque)[0];
        let lift = self.m_nt() * acc + self.m_g() * self.g - self.tool_push;
        out.push(sim_core::Arrow { pos: [0.0, 0.0, h], force: [0.0, 0.0, lift], owner_key: "force-rod" });
        let Stages { stages, arm, lever, .. } = self.geometry;
        let u = (arm * arm - (h / stages).powi(2)).max(0.0).sqrt();
        let pull = self.gear(s, torque[0]) / lever;
        let foot = [u - 0.5 * arm.max(0.2), 0.0, -0.02];
        out.push(sim_core::Arrow { pos: foot, force: [-pull, 0.0, 0.0], owner_key: "force-screw" });
    }

    /// The base with the drive, the arms, the platform and the payload. The two arms of a pair cross on one pin, side by side,
    /// and each stands on the ends of the pair below; the lowest on the base, the highest under the platform.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        let scene = Scene::solid(|out| self.scene(s, out));
        let stages = self.geometry.stages as usize;
        // Arm `which` (0, 1) of stage k on side `side`: drawn stage by stage, side by side.
        let arm = |k: usize, side: usize, which: usize| 3 + 4 * k + 2 * side + which;
        let mut joints = vec![(1, 2)];
        for (k, side) in (0..stages).flat_map(|k| [(k, 0), (k, 1)]) {
            joints.push((arm(k, side, 0), arm(k, side, 1)));
            for which in [0, 1] {
                joints.extend((k == 0).then_some((0, arm(k, side, which))));
                joints.extend((k + 1 == stages).then_some((1, arm(k, side, which))));
                // Its upper end is the lower end of the other one above.
                joints.extend((k + 1 < stages).then_some((arm(k, side, which), arm(k + 1, side, 1 - which))));
            }
        }
        sim_core::OwnParts::drawn(&scene.parts, joints, |part, k| match part.id {
            "base" | "motor" | "gearbox" | "screw" => Some(0),
            "platform" => Some(1),
            "payload" => Some(2),
            "arm" => Some(3 + k),
            _ => None,
        })
    }
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        Some([0.0, 0.0, tool_pose[0] + 0.03])
    }
}

/// The gearbox's own output torque from the torque after the screw: more while it drives, less while driven back.
fn shaft_torque(after_screw: f64, speed: f64, screw_efficiency: f64) -> f64 {
    after_screw * if after_screw * speed >= 0.0 { 1.0 / screw_efficiency } else { screw_efficiency }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two stages of 1 m arms, lead 10 mm: at h = 0.6 m a stage stands 0.3 m, the feet u = sqrt(1 - 0.09) = 0.953939 m
    /// apart; a weight W = 1000 N on the platform takes F = W n u / s = 1000 * 2 * 0.953939 / 0.3 = 6359.59 N at the
    /// foot (cot alpha = 3.17980). At h = 1.6 m (s = 0.8, u = 0.6): F = 1000 * 2 * 0.6 / 0.8 = 1500 N, cot alpha = 0.75.
    /// The ratio of the two, 4.23973, is the price of lifting from low down. By virtual work, F = W dh/du: the
    /// derivative of `height` by theta over the lever c gives the same.
    #[test]
    fn the_scissor_force_ratio_is_n_cot_alpha_at_two_heights() {
        let lift = Stages { stages: 2.0, arm: 1.0, lever: 0.01 / std::f64::consts::TAU, span_low: 0.99f64.sqrt() };
        for (h, by_hand, cot) in [(0.6, 6359.59, 3.179_797), (1.6, 1500.0, 0.75)] {
            let force = lift.actuator_force(1000.0, h);
            assert!((force - by_hand).abs() < 0.01, "h = {h}: {force} N against {by_hand}");
            assert!((force - 1000.0 * 2.0 * cot).abs() < 0.001, "h = {h}: n cot alpha");
            let theta = lift.angle(h);
            let [height, d1, _] = lift.height(theta);
            assert!((height - h).abs() < 1e-12, "{height}");
            assert!((1000.0 * d1 / lift.lever - force).abs() < 1e-6, "virtual work at h = {h}");
        }
        let ratio = lift.actuator_force(1000.0, 0.6) / lift.actuator_force(1000.0, 1.6);
        assert!((ratio - 4.239_73).abs() < 1e-5, "{ratio}");
        // d2h/dtheta2 against central differences of dh/dtheta.
        let theta = lift.angle(1.0);
        let step = 1e-3;
        let numeric = (lift.height(theta + step)[1] - lift.height(theta - step)[1]) / (2.0 * step);
        assert!((lift.height(theta)[2] - numeric).abs() < 1e-9 * numeric.abs().max(1e-9), "{numeric}");
    }
    /// The arms' turning and sideways motion, by hand: two stages of 1 m arms, 40 kg of arms, lever c = 0.01 m/rad, at
    /// h = 1 m (s = 0.5, u = 0.866025). Sideways: 2n (m_a / 2) (c / 2)^2 per theta'^2 = arms c^2 / 8 = 5e-4, so M = 1e-3;
    /// turning: 2n (m_a L^2 / 24) (s' / u)^2 with s' = c u / s gives arms L^2 c^2 / (24 s^2) = 40 * 1e-4 / 6 =
    /// 6.6667e-4, M = 1.33333e-3: M_a = 2.33333e-3 kg m^2. The speed term is half the slope of M_a, which a central
    /// difference of the mass confirms.
    #[test]
    fn the_arms_turning_and_sideways_motion_add_their_inertia() {
        let lift = Stages { stages: 2.0, arm: 1.0, lever: 0.01, span_low: 0.99f64.sqrt() };
        let theta = lift.angle(1.0);
        let (m, rate) = lift.arm_motion(theta, 40.0);
        assert!((m - 2.333_333e-3).abs() < 1e-8, "{m}");
        let step = 1e-4;
        let slope = (lift.arm_motion(theta + step, 40.0).0 - lift.arm_motion(theta - step, 40.0).0) / (2.0 * step);
        assert!((rate - 0.5 * slope).abs() < 1e-6 * rate.abs(), "{rate} against {}", 0.5 * slope);
    }
    /// Screw 0.9, gearbox 0.96, ratio 20, the weight needing F c = 27.780 N m after both (motor 1.60763 N m lifting:
    /// 1.60763 * 20 * 0.96 * 0.9). Lifting the gearbox's own shaft carries 27.780 / 0.9 = 30.867 N m; lowering
    /// (same holding torque, speed reversed) 27.780 * 0.9 = 25.002 N m.
    #[test]
    fn the_gearbox_shaft_carries_the_screws_loss() {
        assert!((shaft_torque(27.780, 0.05, 0.9) - 30.867).abs() < 1e-3);
        assert!((shaft_torque(27.780, -0.05, 0.9) - 25.002).abs() < 1e-3);
    }
}
