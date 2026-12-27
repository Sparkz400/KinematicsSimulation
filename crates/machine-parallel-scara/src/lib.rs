//! Parallel SCARA: two motor-driven arms turning about vertical axes in the horizontal x-y plane, one at each side of
//! the base, each carrying a pair of forearms to a plate that keeps its orientation (a five-bar whose outer links are
//! parallelograms), as Mitsubishi's RP series or the parallel SCARAs with a five-bar. At the plate an optional Z stroke
//! on a ball screw (`[z_axis]`, motor 3) and an optional turn of the tool about z (`[tool_turn]`, motor 4). The tool
//! pose is (x, y[, z][, c]).
//!
//! The five-bar is the D2's (the planar delta picker), laid flat: `sim_netlist::linkage`, shared (its z is the y here). Leg i points along s_i x (s_1 = +1, s_2 = -1); e = base radius - platform radius (the
//! plate's offset folded into the base, as it never turns), the arm angle theta_i (0 along x, positive towards -y),
//! upper arm L_a, forearm L_b:
//!
//! ```text
//! elbow     c_i = (s_i (e + L_a cos theta), -L_a sin theta)
//! constraint |p - c_i|^2 = L_b^2
//! inverse   A cos theta + B sin theta + C = 0, A = -2 L_a (x' - e), B = 2 L_a y, C = (x' - e)^2 + y^2 + L_a^2 - L_b^2
//!           theta = 2 atan((-B - sqrt(A^2 + B^2 - C^2)) / (C - A)) = 2 atan2(A + C, sqrt(A^2 + B^2 - C^2) - B), the form
//!           used for B <= 0 as it stays finite where C = A     (elbow out; x' = s_i x)
//! forward   p = the one of the two points at L_b from both elbows further from the shoulders (two circles)
//! Jacobian  J_x p' = J_q theta', J_x rows u_i = p - c_i, J_q = diag(u_i . dc_i/dtheta_i); p' = J theta', J = J_x^-1 J_q
//!           J_x p'' = J_q theta'' + w, w_i = theta_i'^2 (u_i . c_i'') - |p' - c_i' theta_i'|^2
//! ```
//!
//! Dynamics (Codourey 1998, Olsson 2009): each forearm pair's mass split, a share r at the elbow and 1 - r at the
//! plate; two arms about their joints plus a point mass at the plate, m_nt = plate + payload + 2 (1 - r) m_fb + what
//! the plate carries (the Z and C units, the carriage), and
//!
//! ```text
//! M(theta) theta'' = tau_gear - m_nt J^T J_x^-1 w + tau_joint,   M = I_b 1 + m_nt J^T J
//! I_b = I_arm + L_a^2 (m_elbow + r m_fb)
//! ```
//!
//! With effects.forearm_inertia (on as shipped) each pair is the slender rod it is, of the kinetic energy
//! m_fb (v_e^2 + v_e . v_p + v_p^2) / 6: a third of its mass at each end and the ends' coupling (`load`).
//!
//! Gravity acts along -z, out of the plane, on the joints' bearings: it gives the arms no torque. Each arm's joint is a
//! `RotaryJoint`, elastic or rigid (effects.joint_elasticity). The Z stroke and the tool's turn are rigid
//! `RotaryJoint`s from their motors' own config (`[motor.<id>]`, `[gearbox.<id>]`): the stroke's nut lifts the
//! carriage, m_z q'' = F - m_z g, the turn spins the tool, J_c c'' = T. Both are perpendicular to the plane and about
//! its normal, so the plane's motors feel their masses (in m_nt) and nothing else. With effects.joint_elasticity both
//! are elastic as the arms' joints are (`Extra`): the rotor is a body of its own and the gearbox's spring (the screw's
//! and the coupling's stiffness in series for the stroke) passes the force between rotor and carriage.

use sim_components::catalog::motor_config;
use sim_components::joint::RotaryJoint;
use sim_components::mech::{GearTorque, Gearbox, HardStop, ShaftFriction, ThermalFeedback};
use sim_components::transmission::BallScrew;
use sim_core::{
    AxisInfo, Config, ConfigError, ENERGY_PARTS, LOSS_PREFIX, Label, Machine, MachineEntry, MotorInfo, Part,
    RatingCheck, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};
use sim_netlist::linkage::{Legs, M2, SIDE, V2, condition_number, dot, inverse, mul, norm, sub, transpose};

const I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

pub static ENTRY: MachineEntry = MachineEntry {
    id: "parallel-scara",
    key: "machine-parallel-scara",
    default_config: include_str!("../default.toml"),
    i18n: I18N,
    simple: include_str!("../simple.toml"),
    design: "",
    build,
    suite_configs,
};

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off. The stops stay, without their
/// damping.
pub const LOSSY_EFFECTS: [&str; 7] = [
    "joint_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "holding_brake",
];

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(ParallelScara::new(cfg)?))
}

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 13] = [
    // The rotor without its brake, as the hand calculations have it.
    "motor.rotor_inertia_kgm2 = 1.7e-4",
    "motor.3.rotor_inertia_kgm2 = 9.3e-6",
    "motor.4.rotor_inertia_kgm2 = 9.3e-6",
    "mass.upper_arm_inertia_kgm2 = 0.064",
    "mass.upper_arm_kg = 1.2",
    "mass.upper_arm_cg_m = 0.2",
    "screw.nominal_diameter_m = 0.016",
    "screw.root_diameter_m = 0.0135",
    "screw.nut_stiffness_n_m = 2.0e+08",
    "screw.preload_n = 200.0",
    "screw.dynamic_load_rating_n = 7000.0",
    "screw.static_load_rating_n = 12000.0",
    "screw.max_dn = 70000.0",
];

/// The shipped config with `HAND_VALUES`: the gearbox's drag and lost motion and the shaft's breaking away, on here since
/// before `sim_core::testkit::by_hand` came, are in the tests' hand calculations.
pub fn hand_config() -> Config {
    let mut cfg = ENTRY.config();
    HAND_VALUES.iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    for key in ["gearbox.damping_nm_s_rad", "joint.stop_damping_nm_s_rad", "slide.stop_damping_n_s_m"] {
        cfg.set_text(&format!("{key} = 0.0")).unwrap();
    }
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload, and the elastic one with part heating and the
/// temperature feedback (no loss, so the gearboxes stay at ambient).
fn suite_configs() -> Vec<Config> {
    let mut out = Vec::new();
    for (elastic, payload) in [(false, true), (false, false), (true, true), (true, false)] {
        let mut cfg = lossless_config();
        cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
        cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
        cfg.set_text(&format!("effects.part_heating = {}", elastic && payload)).unwrap();
        cfg.set_text(&format!("effects.thermal_feedback = {}", elastic && payload)).unwrap();
        out.push(cfg);
    }
    out
}

/// A gearbox's stiffness for a mode: K1, the stiffness of the moves that excite it; for a small vibration (`small`)
/// with hysteresis K1 + sigma, which a reversal shows.
fn spring(g: &sim_components::mech::Gearbox, small: bool) -> f64 {
    g.stiffness + if small && g.hysteresis > 0.0 { g.dahl_stiffness } else { 0.0 }
}

/// The shape v of (K - lambda M) v = 0, K = diag(k): orthogonal to the larger row; any shape where both rows vanish
/// (M a multiple of K).
fn mode_vector(k: V2, m: &M2, lambda: f64) -> V2 {
    let rows = [[k[0] - lambda * m[0][0], -lambda * m[0][1]], [-lambda * m[1][0], k[1] - lambda * m[1][1]]];
    let row = if norm(rows[0]) >= norm(rows[1]) { rows[0] } else { rows[1] };
    if norm(row) > 0.0 { [-row[1], row[0]] } else { [1.0, 0.0] }
}

/// An axis at the plate beside the plane's two: the Z stroke on its ball screw (in N and m), or the
/// tool's turn about z. Its state is [position, speed, brake]; with effects.joint_elasticity also [rotor angle, rotor
/// speed]: the joint's gearbox (stiffness, damping and backlash as configured; for the stroke `Converter::apply` has put
/// the nut's, the shaft's (at its softest place) and the bearings' stiffness in series with the coupling's, K = 1 / (1 /
/// K_coupling + 1 / K_screw) in N/m) is a spring between the rotor (a body of its own, J_rotor) and the carriage (the
/// tool): m q'' = F_gear + stops and friction + weight, J_rotor w' = motor torque - gear torque, as the arms' joints
/// have it. With the rotor held the carriage rings at sqrt(K / m) / 2 pi (`Machine::modes`); at rest the spring carries
/// the weight, a twist F / K (`equilibrium`). The coupling's damper bridges its own spring, not the screw's: with it the
/// state ends in the gear's Maxwell arm's (`Gearbox::arm`), and so does every extra axis's.
struct Extra {
    elastic: bool,
    joint: RotaryJoint,
    /// What it moves (kg on the stroke, kg m^2 on the turn), and the payload's share while it is held.
    load: f64,
    payload: f64,
    /// Gravity along it: g on the stroke, 0 on the turn.
    g: f64,
    /// The stroke's screw; `None` on the turn.
    screw: Option<BallScrew>,
    thermal: Option<ThermalFeedback>,
    /// An obstacle's push on its axis of the tool (`Machine::set_tool_force`), N or N m, held until changed.
    push: f64,
}

impl Extra {
    fn mass(&self, share: f64) -> f64 {
        self.load + share * self.payload
    }

    /// The weight along the joint (negative: down).
    fn weight(&self, share: f64) -> f64 {
        -self.g * self.mass(share)
    }

    fn ratio(&self) -> f64 {
        self.joint.ratio()
    }

    /// The rotor's angle and speed.
    fn rotor(&self, x: &[f64]) -> (f64, f64) {
        if self.elastic { (x[3], x[4]) } else { (x[0] * self.ratio(), x[1] * self.ratio()) }
    }

    /// The gear has a Maxwell arm (a damped coupling before the screw), its state x[5].
    fn relaxes(&self) -> bool {
        self.elastic && self.joint.gearbox.relax_stiffness > 0.0
    }

    fn arm(&self, x: &[f64]) -> f64 {
        if self.relaxes() { x[5] } else { 0.0 }
    }

    /// The elastic gear's torques, its arm with them.
    fn gear(&self, x: &[f64]) -> GearTorque {
        self.joint.gearbox.torque_with(x[3], x[4], x[0], x[1], self.arm(x))
    }

    /// The acceleration, and the force (torque) into the gearbox after the rotor's own acceleration and out of it. Rigid,
    /// as the arms' `rigid_solve`: (m + eta i^2 J_rotor) q'' = eta drive + weight + stops and friction. Elastic: the
    /// gearbox's spring between the rotor and the carriage, m q'' = F_gear + weight + stops and friction.
    fn solve(&self, x: &[f64], torque: f64, engaged: bool, share: f64) -> (f64, f64, f64) {
        let (j, i) = (&self.joint, self.ratio());
        if self.elastic {
            let gear = self.gear(x);
            let acc = (gear.output + j.output_torque(x[0], x[1]) + self.weight(share) + self.push) / self.mass(share);
            return (acc, gear.rotor * i, gear.output);
        }
        let drive = j.rigid_drive(torque, x[0] * i, x[1] * i, x[2], engaged).0;
        let rest = self.weight(share) + j.output_torque(x[0], x[1]) + self.push;
        let (m, r) = (self.mass(share), j.reflected_inertia());
        // The loss factor of the torque going in, at its fixed point (`mech::settled_loss`).
        let solve = |loss: f64| (loss * drive + rest) / (m + loss * r);
        let [loss] =
            sim_components::mech::settled_loss([1.0], |&[loss]| [j.gearbox.loss_factor(drive - r * solve(loss), x[1])]);
        let acc = (loss * drive + rest) / (m + loss * r);
        let into = drive - r * acc;
        (acc, into, loss * into)
    }

    /// Kinetic, potential and elastic (stops) energy.
    fn energy(&self, x: &[f64], share: f64) -> [f64; 3] {
        if self.elastic {
            let kinetic = 0.5 * self.mass(share) * x[1] * x[1] + 0.5 * self.joint.rotor_inertia * x[4] * x[4];
            let spring = self.joint.stop_energy(x[0]) + self.joint.gearbox.energy_with(x[3], x[0], self.arm(x));
            return [kinetic, -self.weight(share) * x[0], spring];
        }
        let kinetic = 0.5 * (self.mass(share) + self.joint.reflected_inertia()) * x[1] * x[1];
        [kinetic, -self.weight(share) * x[0], self.joint.stop_energy(x[0])]
    }

    /// Powers lost in its friction, its motor's friction with the brake, its gearbox (coupling and screw), its stops
    /// and what the ripple gives off; and the gearbox's loss as a torque at the rotor.
    fn losses(&self, x: &[f64], torque: f64, engaged: bool, share: f64) -> ([f64; 5], f64) {
        let i = self.ratio();
        let (rotor, speed) = self.rotor(x);
        let [friction, stop, shaft, drag] = self.joint.losses(x[0], x[1], speed, x[2], engaged);
        let other = (torque - self.joint.ripple.apply(torque, rotor)) * speed;
        if self.elastic {
            let g = self.gear(x);
            let loss = self.joint.gearbox.loss_power_with(rotor, speed, x[0], x[1], self.arm(x));
            return ([friction, shaft, loss + drag, stop, other], g.rotor - g.output / i);
        }
        let (_, into, out) = self.solve(x, torque, engaged, share);
        ([friction, shaft, (into - out) * x[1] + drag, stop, other], (into - out) / i)
    }

    /// The motor torque's parts (`TORQUE_PARTS`), as the arms'.
    fn torque_parts(&self, x: &[f64], torque: f64, engaged: bool, share: f64) -> [f64; 4] {
        let (j, i) = (&self.joint, self.ratio());
        let (acc, ..) = self.solve(x, torque, engaged, share);
        let (_, gear_at_rotor) = self.losses(x, torque, engaged, share);
        let speed = self.rotor(x).1;
        let held = j.brake.torque(engaged, speed, x[2]).0;
        // Elastic, the rotor accelerates on its own: m q'' / i + J_rotor w'.
        let inertia = if self.elastic {
            let rotor_acc = j.rotor_under(torque, x[3], x[4], self.gear(x), x[2], engaged).0;
            self.mass(share) * acc / i + j.rotor_inertia * rotor_acc
        } else {
            (self.mass(share) + j.reflected_inertia()) * acc / i
        };
        let parts = [
            inertia,
            -self.weight(share) / i,
            j.shaft.torque(speed) + held + gear_at_rotor + j.friction.torque(x[1]) / i,
        ];
        [parts[0], parts[1], parts[2], torque - parts.iter().sum::<f64>()]
    }

    /// Rigid, loss-free: (m q'' - weight) / i + J_rotor i q'' (also for the elastic joint, as the arms': the spring's
    /// twist is not known to the feed-forward).
    fn feedforward(&self, acc: f64, share: f64) -> f64 {
        (self.mass(share) * acc - self.weight(share)) / self.ratio() + self.joint.rotor_inertia * self.ratio() * acc
    }
}

/// How far the tool's flange hangs below the plate with the stroke at its top (or without a stroke), m, and how thick it
/// is down to its underside, the tool's place: as drawn, and where the arms are over the tool on a compliant base
/// (`frame_momentum`). [estimate] a flange clear of the forearms' joints.
const TOOL_DROP: f64 = 0.1;
const FLANGE: f64 = 0.02;

pub struct ParallelScara {
    legs: Legs,
    /// The geometry as configured, for the scene: base and platform radius, the rods' spacing.
    base_radius: f64,
    platform_radius: f64,
    rod_spacing: f64,
    elastic: bool,
    /// The Z stroke and the tool's turn, where there are, in that order: axes and motors 3 and 4 on.
    extras: Vec<Extra>,
    required_life: Option<f64>,
    /// I_b without the rotor, plate mass without and with payload (forearm share and what it carries included).
    arm_inertia: f64,
    /// The arm's first moment about its joint, elbow share included (for `frame_momentum`), and gravity.
    arm_moment: f64,
    g: f64,
    m_platform: f64,
    /// Each forearm pair's mass, the shares of it the inertia puts at the elbow and at the plate, and the mass that
    /// couples the two (effects.forearm_inertia: a sixth of the pair's; 0 lumped).
    m_forearms: f64,
    forearm_shares: [f64; 2],
    m_coupled: f64,
    m_payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    brake_engaged: bool,
    /// An obstacle's push on the tool in the plane (`Machine::set_tool_force`), held until changed; the extra axes'
    /// parts are theirs.
    push: V2,
    joints: [RotaryJoint; 2],
    thermal: Option<ThermalFeedback>,
    /// The working range: half width, its near edge (y), its far arc's centre and radius; the condition number refused
    /// above.
    half_width: f64,
    top: f64,
    circle: (f64, f64),
    max_condition: f64,
    axes: Vec<AxisInfo>,
    motors: Vec<MotorInfo>,
    /// `Machine::setpoint_slack`, worked out once (`rest_sag`).
    rest_slack: f64,
}

// Elastic state: [theta 1, 2, omega 1, 2, rotor angle 1, 2, rotor speed 1, 2, brake 1, 2].
const N_ELASTIC: usize = 10;
// Rigid state: [theta 1, 2, omega 1, 2, brake 1, 2].
const N_RIGID: usize = 6;

/// The losses of one moment: per joint its friction, its motor's friction with the brake, its gearbox; the stops and
/// what the ripple gives off; and per joint the gearbox loss as a torque at the rotor.
struct Losses {
    powers: [f64; 8],
    gear_at_rotor: V2,
}

impl ParallelScara {
    /// The plate at the tool pose, the quill hanging from it down to the tool's flange, and the payload under that, as
    /// `scene` draws them.
    fn on_platform(&self, tool: &[f64]) -> Vec<Part> {
        let (p, size) = ([tool[0], tool[1]], 2.4 * self.platform_radius.max(0.03));
        {
            let flange = self.flange_z(tool);
            let mut parts = vec![
                Part::new(
                    "platform",
                    Shape::Box { size: [size, 0.06, self.rod_spacing.max(0.06) + 0.03] },
                    [p[0], p[1], 0.0],
                    [0.55, 0.55, 0.6],
                ),
                Part::new("quill", Shape::Box { size: [0.025, 0.025, -flange] }, [p[0], p[1], 0.5 * flange], [0.7; 3]),
                Part::new("tool", Shape::Box { size: [0.06, 0.06, 0.02] }, [p[0], p[1], flange - 0.01], [0.3; 3])
                    .facing(self.tool_attitude(tool)),
            ];
            if self.payload_share > 0.0 && self.m_payload > 0.0 {
                let load = Shape::Box { size: [0.12, 0.12, 0.1] };
                let part = Part::new("payload", load, [p[0], p[1], flange - 0.07], [0.2, 0.7, 0.3]);
                let part = part.facing(self.tool_attitude(tool));
                sim_core::draw::gripper(&mut parts, [p[0], p[1], flange - 0.02], &part, 0.04);
                parts.push(part);
            }
            parts
        }
    }

    /// How the tool stands: turned about the vertical by its own axis, where it has one.
    fn tool_attitude(&self, tool: &[f64]) -> sim_core::draw::M3 {
        let turn = self.extras.iter().position(|x| x.screw.is_none()).map_or(0.0, |e| tool[2 + e]);
        sim_core::draw::about([0.0, 0.0, 1.0], turn)
    }

    /// The height of the tool's flange in the scene, the stroke's top `TOOL_DROP` below the plate.
    fn flange_z(&self, tool: &[f64]) -> f64 {
        match self.extras.iter().position(|x| x.screw.is_some()) {
            Some(e) => tool[2 + e] - self.axes[2 + e].max - TOOL_DROP,
            None => -TOOL_DROP,
        }
    }

    /// The tool pose of a state: the plate's, then the stroke's and the turn's positions.
    fn tool_pose(&self, s: &[f64]) -> Vec<f64> {
        let (p, _) = self.pose(self.arms(s).0);
        let mut tool = p.to_vec();
        tool.extend((0..self.extras.len()).map(|e| self.extra_state(s, e)[0]));
        tool
    }

    /// The state of extra axis `e`: [position, speed, brake] and with elastic gearboxes [rotor angle, rotor speed], after
    /// the arms', and where an extra axis's gear has a Maxwell arm (`Extra::relaxes`) each one's arm (0 on the others).
    fn extra_state<'a>(&self, s: &'a [f64], e: usize) -> &'a [f64] {
        let at = self.planar_len() + self.extra_len() * e;
        &s[at..at + self.extra_len()]
    }

    /// The number of states of each extra axis: 3, 5 with elastic gearboxes, 6 with an arm.
    fn extra_len(&self) -> usize {
        if self.extras.iter().any(Extra::relaxes) {
            6
        } else if self.elastic {
            5
        } else {
            3
        }
    }

    fn planar_len(&self) -> usize {
        if self.elastic { N_ELASTIC } else { N_RIGID }
    }

    /// The Z stroke (motor 3): the carriage on a ball screw behind a coupling, `[slide]` and `[screw]` as for a screw
    /// axis, with motor 3's own config; the unit (Z motor, screw, housing) and the carriage at the plate.
    fn z_axis(cfg: &Config, payload: f64, g: f64) -> Result<(Extra, AxisInfo, f64), ConfigError> {
        let own = motor_config(cfg, "3")?;
        let mut joint = RotaryJoint::linear_from_config(&own)?;
        let screw = BallScrew::from_config(&own)?;
        if screw.length < joint.range.1 {
            return Err(ConfigError::Invalid("screw.length_m".into()));
        }
        let carriage = cfg.non_negative("z_axis.carriage_kg")?;
        // The carriage on the nut's spring, without the payload (`Converter::apply_back`'s damper of the screw).
        screw.converter(screw.softest_position()).apply_to(&own, &mut joint, carriage)?;
        // The nut's preload drags like friction in the guides, as a force at the nut.
        if own.bool("effects.joint_friction")? {
            joint.friction.coulomb += screw.preload_torque() * screw.ratio();
        }
        let axis = Self::axis_info(cfg, "z", "axis-z", "m", joint.range)?;
        let carried = cfg.non_negative("z_axis.unit_kg")? + carriage;
        let elastic = cfg.bool("effects.joint_elasticity")?;
        let extra = Extra { elastic, joint, load: carriage, payload, g, screw: Some(screw), thermal: None, push: 0.0 };
        Ok((extra, axis, carried))
    }

    /// The tool's turn (motor 4) through its gearbox, with no stops: the tool, and the payload's inertia while held;
    /// the unit (C motor and gearbox) at the plate.
    fn tool_turn(cfg: &Config, payload: bool) -> Result<(Extra, AxisInfo, f64), ConfigError> {
        let own = motor_config(cfg, "4")?;
        let on = cfg.bool("effects.joint_friction")?;
        let friction = ShaftFriction {
            coulomb: if on { cfg.non_negative("tool_turn.friction_coulomb_nm")? } else { 0.0 },
            viscous: if on { cfg.non_negative("tool_turn.friction_viscous_nm_s_rad")? } else { 0.0 },
            smoothing: cfg.positive("tool_turn.friction_smoothing_rad_s")?,
            ..ShaftFriction::NONE
        };
        let range = (cfg.f64("axis.c.min_angle_deg")?.to_radians(), cfg.f64("axis.c.max_angle_deg")?.to_radians());
        if range.0 >= range.1 {
            return Err(ConfigError::Invalid("axis.c.max_angle_deg".into()));
        }
        let joint = RotaryJoint::with(&own, friction, HardStop::NONE, range)?;
        let extra = Extra {
            elastic: cfg.bool("effects.joint_elasticity")?,
            joint,
            load: cfg.positive("tool_turn.inertia_kgm2")?,
            payload: if payload { cfg.non_negative("tool_turn.payload_inertia_kgm2")? } else { 0.0 },
            g: 0.0,
            screw: None,
            thermal: ThermalFeedback::from_config(&own)?,
            push: 0.0,
        };
        Ok((extra, Self::axis_info(cfg, "c", "axis-c", "rad", range)?, cfg.non_negative("tool_turn.unit_kg")?))
    }

    /// An axis from `[axis.<id>]`, its limits in m or rad.
    fn axis_info(
        cfg: &Config,
        id: &'static str,
        key: &'static str,
        unit: &'static str,
        (min, max): (f64, f64),
    ) -> Result<AxisInfo, ConfigError> {
        Ok(AxisInfo {
            id,
            key,
            unit,
            min,
            max,
            max_vel: cfg.positive(&format!("axis.{id}.max_velocity_{unit}_s"))?,
            max_acc: cfg.positive(&format!("axis.{id}.max_acceleration_{unit}_s2"))?,
            max_jerk: cfg.positive(&format!("axis.{id}.max_jerk_{unit}_s3"))?,
        })
    }

    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let base_radius = cfg.positive("geometry.base_radius_m")?;
        let platform_radius = cfg.non_negative("geometry.platform_radius_m")?;
        let (la, lb) = (cfg.positive("geometry.upper_arm_m")?, cfg.positive("geometry.forearm_m")?);
        if lb <= la {
            return Err(ConfigError::Invalid("geometry.forearm_m".into()));
        }
        let share = cfg.non_negative("mass.forearm_elbow_share")?;
        if share > 1.0 {
            return Err(ConfigError::Invalid("mass.forearm_elbow_share".into()));
        }
        let i_arm = cfg.positive("mass.upper_arm_inertia_kgm2")?;
        let (m_elbow, m_fb) = (cfg.non_negative("mass.elbow_kg")?, cfg.non_negative("mass.forearm_pair_kg")?);
        // A slender rod's kinetic energy m (v_e^2 + v_e . v_p + v_p^2) / 6: a third of it at each end and a coupling.
        // Off where a config written before 24 December 2026 does not name it.
        let rods = cfg.get("effects.forearm_inertia").is_ok() && cfg.bool("effects.forearm_inertia")?;
        let (shares, m_coupled) = if rods { ([1.0 / 3.0; 2], m_fb / 6.0) } else { ([share, 1.0 - share], 0.0) };
        let elbow = m_elbow + shares[0] * m_fb;
        let (half_width, top) = (cfg.positive("workspace.half_width_m")?, cfg.f64("workspace.near_y_m")?);
        let (edge, centre) = (cfg.positive("workspace.depth_edge_m")?, cfg.positive("workspace.depth_centre_m")?);
        if centre < edge {
            return Err(ConfigError::Invalid("workspace.depth_centre_m".into()));
        }
        // The far edge ("bottom", "top" the near edge): a circle through the centre's depth and both edges; straight
        // where both depths are the same.
        let sag = centre - edge;
        let circle = if sag > 0.0 {
            let r = (half_width * half_width + sag * sag) / (2.0 * sag);
            (top - centre + r, r)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };
        let joint = RotaryJoint::from_config(cfg)?;
        let g = if cfg.bool("effects.gravity")? { G } else { 0.0 };
        let payload = cfg.bool("effects.payload")?;
        let m_payload = if payload { cfg.non_negative("mass.payload_kg")? } else { 0.0 };
        let mut axes = vec![
            Self::axis_info(cfg, "x", "axis-x", "m", (-half_width, half_width))?,
            Self::axis_info(cfg, "y", "axis-y", "m", (top - centre, top))?,
        ];
        let mut motors = vec![MotorInfo { id: "1", key: "motor-arm-1" }, MotorInfo { id: "2", key: "motor-arm-2" }];
        let (mut extras, mut carried) = (Vec::new(), 0.0);
        let mut add = |(extra, axis, mass): (Extra, AxisInfo, f64), motor: MotorInfo| {
            extras.push(extra);
            axes.push(axis);
            motors.push(motor);
            carried += mass;
        };
        if cfg.bool("z_axis.enabled")? {
            add(Self::z_axis(cfg, m_payload, g)?, MotorInfo { id: "3", key: "motor-z" });
        }
        if cfg.bool("tool_turn.enabled")? {
            add(Self::tool_turn(cfg, payload)?, MotorInfo { id: "4", key: "motor-tool" });
        }
        let mut scara = Self {
            legs: Legs::new(base_radius - platform_radius, la, lb),
            base_radius,
            platform_radius,
            rod_spacing: cfg.non_negative("geometry.forearm_spacing_m")?,
            elastic: cfg.bool("effects.joint_elasticity")?,
            extras,
            required_life: cfg.f64("ratings.required_life_h").ok(),
            arm_inertia: i_arm + la * la * elbow,
            // The tube's first moment m c about its joint (as on the D3). Its weight is out of the plane, so only the
            // frame's momentum takes it.
            arm_moment: cfg.positive("mass.upper_arm_kg")? * cfg.non_negative("mass.upper_arm_cg_m")? + la * elbow,
            g,
            m_platform: cfg.positive("mass.platform_kg")? + 2.0 * shares[1] * m_fb + carried,
            m_forearms: m_fb,
            forearm_shares: shares,
            m_coupled,
            m_payload,
            payload_share: 1.0,
            brake_engaged: false,
            push: [0.0; 2],
            joints: [joint.clone(), joint],
            thermal: ThermalFeedback::from_config(cfg)?,
            half_width,
            top,
            circle,
            max_condition: cfg.positive("workspace.max_condition_number")?,
            axes,
            motors,
            rest_slack: 0.0,
        };
        // A clearance in the elbows' pins or ball joints is the arm's play over its length.
        scara.joints.iter_mut().for_each(|j| j.gearbox.loose.pin_lever = Some(la));
        scara.rest_slack = scara.rest_sag();
        Ok(scara)
    }

    /// How far the motors' pose can be from the tool's at rest anywhere in the working range: each gearbox at either
    /// side of its backlash (all four combinations; nothing loads them at rest, gravity being out of the plane),
    /// through the forward kinematics. Over a grid of the range, 41 columns of 9 depths and the far edge; plus a tenth for what
    /// the grid steps over and the joints' friction. The stroke's screw twisted by the carriage's and the payload's weight
    /// (`Gearbox::static_twist`, m, with the screw where it is softest on the stroke, `Gearbox::softest`) and the turn at
    /// either side of its play (rad: nothing loads it), each on its own axis, where more. At least the default 0.1 mm;
    /// that alone in the rigid model.
    fn rest_sag(&self) -> f64 {
        if !self.elastic {
            return 1e-4;
        }
        let twist = |x: &Extra| {
            let gear = x.joint.gearbox.softest(x.joint.range);
            gear.static_twist(-x.weight(1.0)).abs().max(gear.half_backlash)
        };
        let mut most = self.extras.iter().map(twist).fold(0f64, f64::max);
        for column in 0..=40 {
            let x = self.half_width * (column as f64 / 20.0 - 1.0);
            let lowest = self.bottom(x);
            for z in (0..=8).map(|k| lowest + (self.top - lowest) * k as f64 / 8.0) {
                let p = [x, z];
                if !self.in_envelope(&p, 1e-9) {
                    continue;
                }
                let Some(t) = self.legs.inverse(p) else { continue };
                for signs in 0..4 {
                    let half =
                        |k: usize| if signs >> k & 1 == 1 { 1.0 } else { -1.0 } * self.joints[k].gearbox.half_backlash;
                    if let Some(q) = self.legs.forward(std::array::from_fn(|k| t[k] + half(k))) {
                        most = most.max(norm(sub(q, p)));
                    }
                }
            }
        }
        (1.1 * most).max(1e-4)
    }

    /// The plane's two modes with the motors held: the arms on their gearboxes' springs K = diag(k_1, k_2) against the
    /// load's mass matrix M at the pose (`load`), the roots of det(K - lambda M) = det M lambda^2 - (k_1 M_22 + k_2 M_11)
    /// lambda + k_1 k_2 = 0, w^2 = lambda, lowest first; each with its shape v from (K - lambda M) v = 0 and the damping
    /// ratio v'Cv / (2 w v'Mv), C = diag(c_1, c_2) (as `sim-netlist`'s spatial delta takes it). Empty in the rigid model
    /// or out of reach.
    fn plane_modes(&self, tool: &[f64], small: bool) -> Vec<(sim_core::Mode, V2)> {
        let Some(t) = self.legs.inverse([tool[0], tool[1]]).filter(|_| self.elastic) else { return Vec::new() };
        let (m, _) = self.load(t, [0.0; 2]);
        let k: V2 = std::array::from_fn(|i| spring(&self.joints[i].gearbox, small));
        let (det, b) = (m[0][0] * m[1][1] - m[0][1] * m[1][0], k[0] * m[1][1] + k[1] * m[0][0]);
        let root = (b * b - 4.0 * det * k[0] * k[1]).max(0.0).sqrt();
        // The lower root as 2 c / (b + root): no cancellation.
        [2.0 * k[0] * k[1] / (b + root), (b + root) / (2.0 * det)]
            .map(|lambda| {
                let v = mode_vector(k, &m, lambda);
                let w = lambda.sqrt();
                let damped: f64 = (0..2).map(|i| self.joints[i].gearbox.damping * v[i] * v[i]).sum();
                let damping = damped / (2.0 * w * dot(v, mul(&m, v)));
                (sim_core::Mode { hz: w / std::f64::consts::TAU, damping }, v)
            })
            .into_iter()
            .filter(|(mode, _)| mode.hz.is_finite())
            .collect()
    }

    /// With elastic gearboxes: the plane's two (`plane_modes`), and the stroke's carriage on its screw and the tool on
    /// its turn gearbox, each with its rotor held, sqrt(K / m) / 2 pi, K the gearbox's stiffness at the joint (the
    /// screw's and the coupling's in series, N/m) and m what it moves, damping ratio c / (2 sqrt(K m)); lowest first.
    /// `small`: with the hysteresis stiffness (`spring`). Each with its shape in the state.
    fn modes_at(&self, tool: &[f64], small: bool) -> Vec<(sim_core::Mode, Vec<f64>)> {
        let shape = |at: usize, moves: &[f64]| {
            let mut shape = vec![0.0; self.state_len()];
            shape[at..at + moves.len()].copy_from_slice(moves);
            shape
        };
        let mut modes: Vec<_> = self.plane_modes(tool, small).into_iter().map(|(m, v)| (m, shape(0, &v))).collect();
        if self.elastic {
            modes.extend(self.extras.iter().enumerate().map(|(e, x)| {
                let (k, m) = (spring(&x.joint.gearbox.at(tool[2 + e]), small), x.mass(self.payload_share));
                let mode = sim_core::Mode {
                    hz: (k / m).sqrt() / std::f64::consts::TAU,
                    damping: x.joint.gearbox.at(tool[2 + e]).damping_at((k / m).sqrt()) / (2.0 * (k * m).sqrt()),
                };
                (mode, shape(self.planar_len() + self.extra_len() * e, &[1.0]))
            }));
        }
        modes.retain(|(mode, _)| mode.hz.is_finite());
        modes.sort_by(|a, b| a.0.hz.total_cmp(&b.0.hz));
        modes
    }

    pub fn legs(&self) -> &Legs {
        &self.legs
    }

    fn ratio(&self) -> f64 {
        self.joints[0].ratio()
    }

    /// The point mass at the plate.
    pub fn m_nt(&self) -> f64 {
        self.m_platform + self.payload_share * self.m_payload
    }

    /// The arm's inertia about its joint, elbow share of the forearms included, rotor not.
    pub fn arm_inertia(&self) -> f64 {
        self.arm_inertia
    }

    /// Arm angles and speeds of a state.
    fn arms(&self, s: &[f64]) -> (V2, V2) {
        ([s[0], s[1]], [s[2], s[3]])
    }

    /// Rotor angles and speeds of a state.
    fn rotors(&self, s: &[f64]) -> (V2, V2) {
        if self.elastic {
            ([s[4], s[5]], [s[6], s[7]])
        } else {
            let i = self.ratio();
            ([s[0] * i, s[1] * i], [s[2] * i, s[3] * i])
        }
    }

    fn brakes(&self, s: &[f64]) -> V2 {
        let at = if self.elastic { 8 } else { 4 };
        [s[at], s[at + 1]]
    }

    /// Where the plate is and the Jacobian there, for arm angles; NaN where the legs cannot be assembled.
    fn pose(&self, t: V2) -> (V2, M2) {
        self.legs
            .forward(t)
            .and_then(|p| Some((p, self.legs.jacobian(t, p)?)))
            .unwrap_or(([f64::NAN; 2], [[f64::NAN; 2]; 2]))
    }

    /// The load's mass matrix M and the velocity term m_nt J^T J' theta' at arm angles t and speeds w; the rods' coupling
    /// m_c v_e . v_p adds m_c (E^T J + J^T E) and m_c (E^T J' theta' + J^T sum c_i'' theta_i'^2), E's columns c_i'.
    fn load(&self, t: V2, w: V2) -> (M2, V2) {
        let (p, j) = self.pose(t);
        let jt = transpose(&j);
        let (m, mc) = (self.m_nt(), self.m_coupled);
        let [e0, e1] = [0, 1].map(|i| self.legs.elbow(i, t[i]));
        let e = [e0[1], e1[1]];
        let mass: M2 = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                m * dot(jt[r], jt[c])
                    + mc * (dot(e[r], jt[c]) + dot(jt[r], e[c]))
                    + if r == c { self.arm_inertia } else { 0.0 }
            })
        });
        let pv = mul(&j, w);
        let turned: V2 = std::array::from_fn(|i| e0[2][i] * w[0] * w[0] + e1[2][i] * w[1] * w[1]);
        let velocity = self.legs.velocity_term(t, p, w, pv).map_or([f64::NAN; 2], |a| {
            std::array::from_fn(|r| m * dot(jt[r], a) + mc * (dot(e[r], a) + dot(jt[r], turned)))
        });
        (mass, velocity)
    }

    /// Rigid model: the arms' acceleration, and per joint the torque into its gearbox (after the rotor's own
    /// acceleration) and out of it, at the arm.
    /// The push at the tool in the plane on the arms: its virtual power per unit of each arm's speed, through the
    /// Jacobian (`sim_core::tool_force_on_rates`); zero without a push.
    fn pushed(&self, s: &[f64]) -> V2 {
        let force = [self.push[0], self.push[1], 0.0, 0.0];
        let force = &force[..2 + self.extras.len()];
        sim_core::tool_force_on_rates(self, s, force, 2..4).map_or([0.0; 2], |q| [q[0], q[1]])
    }

    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> (V2, V2, V2) {
        let (t, w) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, velocity) = self.load(t, w);
        let drive: V2 = std::array::from_fn(|k| {
            self.joints[k].rigid_drive(torque[k], rotor[k], rotor_speed[k], brakes[k], self.brake_engaged).0
        });
        let push = self.pushed(s);
        let rest: V2 = std::array::from_fn(|k| self.joints[k].output_torque(t[k], w[k]) - velocity[k] + push[k]);
        let solve = |loss: V2| -> V2 {
            let m: M2 = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    mass[r][c] + if r == c { loss[r] * self.joints[r].reflected_inertia() } else { 0.0 }
                })
            });
            let rhs: V2 = std::array::from_fn(|k| loss[k] * drive[k] + rest[k]);
            inverse(&m).map_or([f64::NAN; 2], |inv| mul(&inv, rhs))
        };
        // The loss factors of the torques going in, at their fixed point (`mech::settled_loss`).
        let loss = sim_components::mech::settled_loss([1.0; 2], |loss| {
            let acc = solve(*loss);
            std::array::from_fn(|k| {
                self.joints[k].gearbox.loss_factor(drive[k] - self.joints[k].reflected_inertia() * acc[k], w[k])
            })
        });
        let acc = solve(loss);
        let into: V2 = std::array::from_fn(|k| drive[k] - self.joints[k].reflected_inertia() * acc[k]);
        (acc, into, std::array::from_fn(|k| loss[k] * into[k]))
    }

    /// The arms' acceleration in either model.
    fn arm_acceleration(&self, s: &[f64], torque: &[f64]) -> V2 {
        if self.elastic {
            let mut d = vec![0.0; self.state_len()];
            self.derivatives(s, torque, &mut d);
            [d[2], d[3]]
        } else {
            self.rigid_solve(s, torque).0
        }
    }

    /// The torque each gearbox passes to its arm.
    fn gear_output(&self, s: &[f64], torque: &[f64]) -> V2 {
        if self.elastic {
            std::array::from_fn(|k| self.joints[k].gearbox.torque(s[4 + k], s[6 + k], s[k], s[2 + k]).output)
        } else {
            self.rigid_solve(s, torque).2
        }
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let (t, w) = self.arms(s);
        let (mass, ..) = self.load(t, w);
        let mut kinetic = 0.5 * dot(w, mul(&mass, w));
        // Nothing in the plane rises or falls: the potential energy is the Z stroke's alone.
        let potential = 0.0;
        let mut elastic: f64 = (0..2).map(|k| self.joints[k].stop_energy(t[k])).sum();
        if self.elastic {
            for k in 0..2 {
                kinetic += 0.5 * self.joints[k].rotor_inertia * s[6 + k] * s[6 + k];
                elastic += self.joints[k].gearbox.energy(s[4 + k], s[k]);
            }
        } else {
            kinetic += 0.5 * (0..2).map(|k| self.joints[k].reflected_inertia() * w[k] * w[k]).sum::<f64>();
        }
        let mut parts = [kinetic, potential, elastic];
        for (e, x) in self.extras.iter().enumerate() {
            let own = x.energy(self.extra_state(s, e), self.payload_share);
            (0..3).for_each(|i| parts[i] += own[i]);
        }
        parts
    }

    fn losses(&self, s: &[f64], torque: &[f64]) -> Losses {
        let (t, w) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let mut powers = [0.0; 8];
        let mut gear_at_rotor = [0.0; 2];
        let rigid = (!self.elastic).then(|| self.rigid_solve(s, torque));
        let (mut stops, mut other) = (0.0, 0.0);
        for k in 0..2 {
            let joint = &self.joints[k];
            let [friction, stop, shaft, drag] = joint.losses(t[k], w[k], rotor_speed[k], brakes[k], self.brake_engaged);
            let gear = match &rigid {
                Some((_, into, out)) => {
                    gear_at_rotor[k] = (into[k] - out[k]) / joint.ratio();
                    (into[k] - out[k]) * w[k]
                }
                None => {
                    let g = joint.gearbox.torque(s[4 + k], s[6 + k], s[k], s[2 + k]);
                    gear_at_rotor[k] = g.rotor - g.output / joint.ratio();
                    joint.gearbox.loss_power(s[4 + k], s[6 + k], s[k], s[2 + k])
                }
            };
            powers[3 * k..3 * k + 3].copy_from_slice(&[friction, shaft, gear + drag]);
            stops += stop;
            other += (torque[k] - joint.ripple.apply(torque[k], rotor[k])) * rotor_speed[k];
        }
        // The extra axes' own losses are their signals; their stops and ripple join the arms'.
        for (e, x) in self.extras.iter().enumerate() {
            let ([.., stop, ripple], _) =
                x.losses(self.extra_state(s, e), torque[2 + e], self.brake_engaged, self.payload_share);
            stops += stop;
            other += ripple;
        }
        powers[6] = stops;
        powers[7] = other;
        Losses { powers, gear_at_rotor }
    }

    /// The working range's bottom below x: on the circle, or flat.
    fn bottom(&self, x: f64) -> f64 {
        let (centre, r) = self.circle;
        if centre.is_finite() { centre - (r * r - x * x).max(0.0).sqrt() } else { self.axes[1].min }
    }

    /// Whether a pose is within the working range (the band |x| <= half width below the top, above the bottom
    /// circle), widened by `slack`.
    fn in_envelope(&self, p: &[f64], slack: f64) -> bool {
        let (centre, r) = self.circle;
        let above =
            if centre.is_finite() { p[0].hypot(p[1] - centre) <= r + slack } else { p[1] >= self.axes[1].min - slack };
        p[0].abs() <= self.half_width + slack && p[1] <= self.top + slack && above
    }

    /// The torque breakdown, loss powers, energies of the effect views.
    fn view_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (t, w) = self.arms(s);
        let (_, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, velocity) = self.load(t, w);
        let acc = self.arm_acceleration(s, torque);
        let moving = mul(&mass, acc);
        let losses = self.losses(s, torque);
        for k in 0..2 {
            let joint = &self.joints[k];
            let i = joint.ratio();
            let held = joint.brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).0;
            let parts = [
                (moving[k] + velocity[k] + joint.reflected_inertia() * acc[k]) / i,
                // Gravity acts out of the plane, on the joints' bearings.
                0.0,
                joint.shaft.torque(rotor_speed[k]) + held + losses.gear_at_rotor[k] + joint.friction.torque(w[k]) / i,
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(losses.powers);
        out.extend(self.energy_parts(s));
        for (e, x) in self.extras.iter().enumerate() {
            let (state, at) = (self.extra_state(s, e), (torque[2 + e], self.brake_engaged, self.payload_share));
            out.extend(x.torque_parts(state, at.0, at.1, at.2));
            out.extend(&x.losses(state, at.0, at.1, at.2).0[..3]);
        }
        for k in 0..2 {
            out.extend(self.joints[k].friction_signals(w[k]));
        }
    }

    /// The extra axes' loss powers, in the order of their signals.
    fn extra_losses(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        for (e, x) in self.extras.iter().enumerate() {
            let state = self.extra_state(s, e);
            out.extend(&x.losses(state, torque[2 + e], self.brake_engaged, self.payload_share).0[..3]);
        }
    }

    /// The torque parts and loss powers of motor `motor` (the arms' with `joint` their arm's key).
    fn motor_infos(motor: &MotorInfo, joint: &str, coupled: bool) -> (Vec<SignalInfo>, Vec<SignalInfo>) {
        let parts = TORQUE_PARTS.map(|part| {
            SignalInfo::new(
                format!("motor.{}.torque_{part}", motor.id),
                motor.key,
                &format!("quantity-torque-{part}"),
                "N m",
            )
        });
        let gear = if coupled { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" };
        let losses = vec![
            SignalInfo::new(format!("{LOSS_PREFIX}joint_{}", motor.id), joint, "quantity-friction-power", "W"),
            SignalInfo::new(
                format!("{LOSS_PREFIX}shaft_{}", motor.id),
                motor.key,
                "quantity-shaft-friction-power",
                "W",
            ),
            SignalInfo::new(format!("{LOSS_PREFIX}gearbox_{}", motor.id), motor.key, gear, "W"),
        ];
        (parts.to_vec(), losses)
    }

    fn effect_infos(&self, out: &mut Vec<SignalInfo>) {
        let arms: Vec<_> = (0..2)
            .map(|k| Self::motor_infos(&self.motors[k], ["arm-1", "arm-2"][k], self.joints[k].gearbox.is_coupling()))
            .collect();
        out.extend(arms.iter().flat_map(|(parts, _)| parts.clone()));
        out.extend(arms.into_iter().flat_map(|(_, losses)| losses));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}hard_stops"), "group-joint", "quantity-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}other"), "loss-other", "quantity-power-given-off", "W"));
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        for (e, x) in self.extras.iter().enumerate() {
            let (parts, losses) = Self::motor_infos(&self.motors[2 + e], self.axes[2 + e].key, x.joint.coupled);
            out.extend(parts);
            out.extend(losses);
        }
        for k in 0..2 {
            out.extend(RotaryJoint::friction_infos(JOINT_CONTACTS[k], ARMS[k]));
        }
    }
}

/// The ids of the arms' friction contacts (`<id>.friction_<part>`) and their keys, in the motors' order.
const JOINT_CONTACTS: [&str; 2] = ["joint.1", "joint.2"];
const ARMS: [&str; 2] = ["arm-1", "arm-2"];

impl Machine for ParallelScara {
    fn own_legs(&self) -> bool {
        true
    }
    /// The radii place the joints along the line between the arms' axes: axes and plate joints can be off square to it.
    /// An axis that leans takes its elbow out of the arms' plane alone, square to the forearm.
    fn leg_lines(&self, tool: &[f64]) -> Vec<sim_core::Leg> {
        let p = [tool[0], tool[1]];
        let Some(t) = self.legs.inverse(p) else { return Vec::new() };
        let of = |v: V2| [v[0], v[1], 0.0];
        let leg = |i: usize| sim_core::Leg {
            motor: i,
            top: of(self.legs.elbow(i, t[i])[0]),
            foot: of(p),
            top_off: vec![of([0.0, 1.0])],
            foot_off: vec![of([0.0, 1.0])],
            pivot: of([SIDE[i] * self.legs.e, 0.0]),
            leans: Vec::new(),
        };
        (0..2).map(leg).collect()
    }
    /// In the tool's frame (x, y in the plane, z up): the plate with all it carries at the tool's (x, y), of it the Z
    /// stroke's carriage and payload moving up at the tool's z; the rest in the arms' plane, which lies above every place of
    /// the tool (`flange_z`); the arms turning about their joints at +-base radius, about -+z, their rotors with them; the stroke's rotor, the tool's turn and its rotor about z.
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        use sim_components::base::{add_point, add_spin, add_turning};
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let (t, w) = self.arms(s);
        let (p, j) = self.pose(t);
        let pv = mul(&j, w);
        let mut plate = self.m_nt();
        let plane = FLANGE - self.flange_z(&vec![0.0; self.axes.len()]);
        let rotor_speed = self.rotors(s).1;
        for (e, x) in self.extras.iter().enumerate() {
            let state = self.extra_state(s, e);
            let (q, v, spin) = (state[0], state[1], x.rotor(state).1);
            if x.screw.is_some() {
                let moved = x.mass(self.payload_share);
                plate -= moved;
                add_point(&mut f, moved, [p[0], p[1], q], [pv[0], pv[1], v]);
            } else {
                add_spin(&mut f, [0.0, 0.0, 1.0], x.mass(self.payload_share), v);
            }
            add_spin(&mut f, [0.0, 0.0, 1.0], x.joint.spin(), spin);
        }
        // The forearms as the rods they are, whatever share of their inertia the lumped dynamics put at the elbow: a
        // sixth at each end and two thirds at the middle give a rod's momentum, first moment and angular momentum. What
        // the split puts at the elbow and at the plate beyond those sixths:
        let (la, m_fb) = (self.legs.la, self.m_forearms);
        let (at_elbow, at_plate) =
            ((self.forearm_shares[0] - 1.0 / 6.0) * m_fb, (self.forearm_shares[1] - 1.0 / 6.0) * m_fb);
        add_point(&mut f, plate - 2.0 * at_plate, [p[0], p[1], plane], [pv[0], pv[1], 0.0]);
        for k in 0..2 {
            let (side, (sin, cos)) = (SIDE[k], t[k].sin_cos());
            let (dir, ddir) = ([side * cos, -sin, 0.0], [-side * sin, -cos, 0.0]);
            let joint = [side * self.base_radius, 0.0, plane];
            let (inertia, moment) = (self.arm_inertia - la * la * at_elbow, self.arm_moment - la * at_elbow);
            add_turning(&mut f, joint, dir, ddir, w[k], inertia, moment);
            let end = [p[0] + side * self.platform_radius, p[1], plane];
            let middle: [f64; 3] = std::array::from_fn(|i| 0.5 * (joint[i] + la * dir[i] + end[i]));
            let speed: [f64; 3] = std::array::from_fn(|i| 0.5 * (la * w[k] * ddir[i] + [pv[0], pv[1], 0.0][i]));
            add_point(&mut f, 2.0 / 3.0 * m_fb, middle, speed);
            add_spin(&mut f, [0.0, 0.0, -side], self.joints[k].rotor_inertia, rotor_speed[k]);
        }
        Some(f)
    }
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        let (t, w) = self.arms(s);
        let mass = self.load(t, w).0;
        let mut all = sim_components::base::SpeedMass::new(speeds, out);
        all.add(&[2, 3], |r, c| mass[r][c]);
        for (k, joint) in self.joints.iter().enumerate() {
            if self.elastic {
                all.add_own(6 + k, joint.rotor_inertia);
            } else {
                all.add_own(2 + k, joint.reflected_inertia());
            }
        }
        for (e, x) in self.extras.iter().enumerate() {
            let at = self.planar_len() + self.extra_len() * e;
            all.add_own(at + 1, x.mass(self.payload_share));
            if self.elastic {
                all.add_own(at + 4, x.joint.rotor_inertia);
            } else {
                all.add_own(at + 1, x.joint.reflected_inertia());
            }
        }
        true
    }
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }

    /// NaN where the pose is out of reach: the controller never asks for one (see `unreachable`).
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        let t = self.legs.inverse([tool[0], tool[1]]).unwrap_or([f64::NAN; 2]);
        for k in 0..2 {
            motors[k] = self.ratio() * t[k];
        }
        for (e, x) in self.extras.iter().enumerate() {
            motors[2 + e] = x.ratio() * tool[2 + e];
        }
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let i = self.ratio();
        let p = self.legs.forward([motors[0] / i, motors[1] / i]).unwrap_or([f64::NAN; 2]);
        tool[..2].copy_from_slice(&p);
        for (e, x) in self.extras.iter().enumerate() {
            tool[2 + e] = motors[2 + e] / x.ratio();
        }
    }

    fn state_len(&self) -> usize {
        self.planar_len() + self.extra_len() * self.extras.len()
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let t = self.legs.inverse([tool[0], tool[1]]).unwrap_or([f64::NAN; 2]);
        state.clear();
        state.extend(t);
        state.extend([0.0; 2]);
        for k in 0..2 {
            let joint = &self.joints[k];
            // At rest the gearbox holds the arm against the stops; gravity gives it nothing to hold.
            let out = -joint.output_torque(t[k], 0.0);
            let rotor =
                joint.ratio() * (t[k] + if self.elastic { joint.gearbox.static_twist_at(t[k], out) } else { 0.0 });
            if self.elastic {
                state.push(rotor);
            }
            torque[k] = joint.ripple.invert(out / joint.ratio(), rotor);
        }
        // Rotor speeds and brakes at rest.
        state.resize(self.planar_len(), 0.0);
        for (e, x) in self.extras.iter().enumerate() {
            // The stroke holds the carriage's weight; the turn holds nothing.
            let (q, i) = (tool[2 + e], x.ratio());
            let out = -x.weight(self.payload_share) - x.joint.output_torque(q, 0.0);
            // Elastic, the spring holds it: the rotor is ahead by the static twist (`Gearbox::static_twist`).
            let rotor = i * (q + if self.elastic { x.joint.gearbox.static_twist_at(q, out) } else { 0.0 });
            let held = if self.elastic { x.joint.gearbox.held_at(q, out) } else { out };
            torque[2 + e] = x.joint.ripple.invert(held / i, rotor);
            state.extend([q, 0.0, 0.0]);
            if self.elastic {
                state.extend([rotor, 0.0]);
            }
            if self.extra_len() == 6 {
                state.push(x.joint.gearbox.arm_rest(rotor, q));
            }
        }
    }

    /// As `Machine::adopt_state`, the same tool pose and speed with the gears as at rest there; but from an elastic
    /// model to an elastic one each arm's gearbox keeps the twist it had at its motor: laid flat, nothing holds an arm
    /// to one side of its play, and rebuilt at rest one driven on a flank was put back in the middle of it (the tool
    /// lost 0.121 mm taking the play up anew after a 1 % change of the ratio during a move).
    fn adopt_state(&self, old: &dyn Machine, old_state: &[f64]) -> Vec<f64> {
        let (m, n) = (self.axes.len(), self.motors.len());
        let (mut pos, mut vel, mut before, mut after) = (vec![0.0; m], vec![0.0; m], vec![0.0; n], vec![0.0; n]);
        old.tool_state(old_state, &mut pos, &mut vel);
        old.inverse(&pos, &mut before);
        self.inverse(&pos, &mut after);
        if old_state.len() == self.state_len() && before == after {
            return old_state.to_vec();
        }
        let mut state = Vec::new();
        self.equilibrium(&pos, &mut state, &mut vec![0.0; n]);
        self.set_tool_velocity(&mut state, &vel);
        if self.elastic && old_state.len() == self.state_len() {
            let (mut rotor, mut speed) = (vec![0.0; n], vec![0.0; n]);
            old.motor_state(old_state, &mut rotor, &mut speed);
            for k in 0..2 {
                state[4 + k] = after[k] + rotor[k] - before[k];
            }
            // The stroke's and the turn's gearboxes the same way, their rotor angle after position, speed and brake.
            for e in 0..self.extras.len() {
                let at = self.planar_len() + self.extra_len() * e + 3;
                state[at] = after[2 + e] + rotor[2 + e] - before[2 + e];
                // The gear's arm keeps its stretch over the twist it had.
                if self.extras[e].relaxes() {
                    let (g, q) = (&self.extras[e].joint.gearbox, state[at - 3]);
                    let stretch = g.arm_rest(old_state[at], old_state[at - 3]) - old_state[at + 2];
                    state[at + 2] = g.arm_rest(state[at], q) - stretch;
                }
            }
        }
        state
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        for (e, x) in self.extras.iter().enumerate() {
            let (state, at) = (self.extra_state(s, e), self.planar_len() + self.extra_len() * e);
            out[at] = state[1];
            out[at + 1] = x.solve(state, torque[2 + e], self.brake_engaged, self.payload_share).0;
            out[at + 2] = x.joint.brake.torque(self.brake_engaged, x.rotor(state).1, state[2]).1;
            if self.elastic {
                let (j, engaged) = (&x.joint, self.brake_engaged);
                let rotor_acc = j.rotor_under(torque[2 + e], state[3], state[4], x.gear(state), state[2], engaged).0;
                (out[at + 3], out[at + 4]) = (state[4], rotor_acc);
                if self.extra_len() == 6 {
                    out[at + 5] = j.gearbox.arm(state[3], state[0], x.arm(state)).1;
                }
            }
        }
        if !self.elastic {
            let (acc, ..) = self.rigid_solve(s, torque);
            let (_, rotor_speed) = self.rotors(s);
            let brakes = self.brakes(s);
            out[..2].copy_from_slice(&s[2..4]);
            out[2..4].copy_from_slice(&acc);
            for k in 0..2 {
                out[4 + k] = self.joints[k].brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).1;
            }
            return;
        }
        let (t, w) = self.arms(s);
        let (mass, velocity) = self.load(t, w);
        let (mut rhs, push) = ([0.0; 2], self.pushed(s));
        for k in 0..2 {
            let joint = &self.joints[k];
            let (gear, rotor_acc, brake_rate) =
                joint.rotor(torque[k], s[4 + k], s[6 + k], t[k], w[k], s[8 + k], self.brake_engaged);
            rhs[k] = gear.output - velocity[k] + joint.output_torque(t[k], w[k]) + push[k];
            out[4 + k] = s[6 + k];
            out[6 + k] = rotor_acc;
            out[8 + k] = brake_rate;
        }
        let acc = inverse(&mass).map_or([f64::NAN; 2], |inv| mul(&inv, rhs));
        out[..2].copy_from_slice(&s[2..4]);
        out[2..4].copy_from_slice(&acc);
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (t, w) = self.arms(s);
        let (p, j) = self.pose(t);
        pos[..2].copy_from_slice(&p);
        vel[..2].copy_from_slice(&mul(&j, w));
        for e in 0..self.extras.len() {
            (pos[2 + e], vel[2 + e]) = (self.extra_state(s, e)[0], self.extra_state(s, e)[1]);
        }
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let (t, _) = self.arms(s);
        let (_, j) = self.pose(t);
        let w = inverse(&j).map_or([f64::NAN; 2], |inv| mul(&inv, [vel[0], vel[1]]));
        s[2..4].copy_from_slice(&w);
        if self.elastic {
            for k in 0..2 {
                s[6 + k] = self.joints[k].ratio() * w[k];
            }
        }
        for (e, x) in self.extras.iter().enumerate() {
            let at = self.planar_len() + self.extra_len() * e;
            s[at + 1] = vel[2 + e];
            if self.elastic {
                s[at + 4] = x.ratio() * vel[2 + e];
            }
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (rotor, speed) = self.rotors(s);
        pos[..2].copy_from_slice(&rotor);
        vel[..2].copy_from_slice(&speed);
        for (e, x) in self.extras.iter().enumerate() {
            (pos[2 + e], vel[2 + e]) = x.rotor(self.extra_state(s, e));
        }
    }

    /// Rigid, loss-free, at rest: M theta'' at the arm over the ratio, plus the rotor's own J_rotor i theta''; the Z
    /// stroke's and the turn's (m q'' - weight) / i + J_rotor i q''.
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        let t = self.legs.inverse([pos[0], pos[1]]).unwrap_or([f64::NAN; 2]);
        let (mass, _) = self.load(t, [0.0; 2]);
        let (_, j) = self.pose(t);
        let arm_acc = inverse(&j).map_or([f64::NAN; 2], |inv| mul(&inv, [acc[0], acc[1]]));
        let at_arm = mul(&mass, arm_acc);
        for k in 0..2 {
            let joint = &self.joints[k];
            out[k] = at_arm[k] / joint.ratio() + joint.rotor_inertia * joint.ratio() * arm_acc[k];
        }
        for (e, x) in self.extras.iter().enumerate() {
            out[2 + e] = x.feedforward(acc[2 + e], self.payload_share);
        }
    }

    /// With the speed: θ̇ = J⁻¹ ṗ, θ̈ = J⁻¹ (p̈ − J_x⁻¹ w), and at the arm M θ̈ and the velocity term (`load`), over the ratio,
    /// plus the rotor's own J_rotor i θ̈.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let p = [pos[0], pos[1]];
        let t = self.legs.inverse(p).unwrap_or([f64::NAN; 2]);
        let (_, j) = self.pose(t);
        let inv = inverse(&j).unwrap_or([[f64::NAN; 2]; 2]);
        let (pv, pa) = ([vel[0], vel[1]], [acc[0], acc[1]]);
        let w = mul(&inv, pv);
        let bend = self.legs.velocity_term(t, p, w, pv).unwrap_or([f64::NAN; 2]);
        let arm_acc = mul(&inv, [pa[0] - bend[0], pa[1] - bend[1]]);
        let (mass, velocity) = self.load(t, w);
        let at_arm = mul(&mass, arm_acc);
        for k in 0..2 {
            let joint = &self.joints[k];
            out[k] = (at_arm[k] + velocity[k]) / joint.ratio() + joint.rotor_inertia * joint.ratio() * arm_acc[k];
        }
        // The stroke and the turn are linear: nothing for the speed.
        for (e, x) in self.extras.iter().enumerate() {
            out[2 + e] = x.feedforward(acc[2 + e], self.payload_share);
        }
    }

    /// The rigid model at theta'' = 0: each arm at theta' = J^-1 p', the stroke and the turn at their own speeds; per
    /// joint the motor shaft's friction (with the gearbox's drag) at i q' and the joint's own friction (bearings, the
    /// Z guides and the nut's preload) with the gearbox's loss on it and on the weight (`Gearbox::friction_at_rotor`).
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let t = self.legs.inverse([pos[0], pos[1]]).unwrap_or([f64::NAN; 2]);
        let (_, j) = self.pose(t);
        let w = inverse(&j).map_or([f64::NAN; 2], |inv| mul(&inv, [vel[0], vel[1]]));
        let extras = self.extras.iter().zip(&vel[2..]).map(|(x, v)| (&x.joint, *v, -x.weight(self.payload_share)));
        for (k, (joint, v, load)) in self.joints.iter().zip(w).map(|(j, w)| (j, w, 0.0)).chain(extras).enumerate() {
            out[k] = joint.shaft.torque(joint.ratio() * v)
                + joint.gearbox.friction_at_rotor(joint.friction.torque(v), load, v);
        }
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        let (t, w) = self.arms(s);
        let extras = self.extras.iter().enumerate().map(|(e, x)| {
            let state = self.extra_state(s, e);
            x.joint.stop_substeps(state[0], state[1], dt)
        });
        (0..2).map(|k| self.joints[k].stop_substeps(t[k], w[k], dt)).chain(extras).max().unwrap_or(1)
    }
    /// The push acts on the arms beyond their gearboxes (`pushed`) and on each extra axis's load, in either model; its
    /// power is the budget's crash row.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push = [force[0], force[1]];
        self.extras.iter_mut().zip(&force[2..]).for_each(|(x, f)| x.push = *f);
        true
    }

    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        let extras = self.extras.iter().map(|x| &x.joint);
        self.joints.iter().chain(extras).enumerate().map(|(k, j)| (k, &j.gearbox.loose)).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        let extras = self.extras.iter_mut().map(|x| &mut x.joint);
        self.joints.iter_mut().chain(extras).map(|j| &mut j.gearbox.loose).collect()
    }

    fn memory(&self) -> Vec<f64> {
        let extras = self.extras.iter().map(|x| &x.joint);
        Gearbox::anchors(self.joints.iter().chain(extras).map(|j| &j.gearbox))
    }
    fn set_memory(&mut self, memory: &[f64]) {
        let extras = self.extras.iter_mut().map(|x| &mut x.joint);
        Gearbox::set_anchors(self.joints.iter_mut().chain(extras).map(|j| &mut j.gearbox), memory)
    }

    /// The arms' gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`).
    fn after_step(&mut self, s: &mut [f64], _dt: f64) {
        if self.elastic {
            for k in 0..2 {
                self.joints[k].gearbox.commit(s[4 + k], s[k]);
            }
            let (at, n) = (self.planar_len(), self.extra_len());
            for (e, x) in self.extras.iter_mut().enumerate() {
                let u = x.arm(&s[at + n * e..]);
                x.joint.gearbox.commit_with(s[at + n * e + 3], s[at + n * e], u);
            }
        }
    }

    /// The gearboxes, in the order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some(law) = &self.thermal else { return };
        let mut rises = rises.iter();
        if !self.joints[0].gearbox.is_coupling() {
            for (joint, rise) in self.joints.iter_mut().zip(rises.by_ref()) {
                joint.gearbox.efficiency = law.gearbox_efficiency(*rise);
            }
        }
        for x in self.extras.iter_mut().filter(|x| !x.joint.coupled) {
            if let (Some(law), Some(rise)) = (&x.thermal, rises.next()) {
                x.joint.gearbox.efficiency = law.gearbox_efficiency(*rise) * x.joint.extra_efficiency;
            }
        }
    }

    /// With elastic gearboxes, the motors held (`modes_at`), lowest first.
    fn modes(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        self.mode_shapes(tool_pose).into_iter().map(|(mode, _)| mode).collect()
    }
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(sim_core::Mode, Vec<f64>)> {
        self.modes_at(tool_pose, false)
    }
    /// `modes` with the gearboxes' hysteresis stiffness added (K1 + sigma): the frequencies of a small ringing.
    fn modes_small_amplitude(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        self.modes_at(tool_pose, true).into_iter().map(|(mode, _)| mode).collect()
    }
    /// With effects.joint_elasticity: per arm its gearbox's spring between the rotor and the rest of the motor's rigid
    /// inertia at the pose (`RotaryJoint::train`); the stroke's and the turn's trains are left out.
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        if !self.elastic {
            return Vec::new();
        }
        let whole = sim_components::control::rigid_inertias(self, tool_pose);
        let mut out: Vec<_> = self.joints.iter().zip(whole).map(|(j, whole)| j.train(whole)).collect();
        out.resize(self.motors().len(), None);
        out
    }

    /// The plane's lowest mode, which an input shaper on the path is for; the stroke's and the turn's are in `modes`.
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.plane_modes(tool_pose, false).first().map(|(m, _)| m.hz)
    }

    /// The mode of `resonance_hz` and its shape: the arms' angles along its eigenvector v of (K - lambda M) v = 0
    /// (`plane_modes`), the rotors held (their angles 0 in it), the stroke and the turn still; scaled so that the plate
    /// moves 1 m along x (J v), or, where the mode moves it across x alone, 1 m along y.
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        let hz = self.resonance_hz(tool_pose)?;
        let t = self.legs.inverse([tool_pose[0], tool_pose[1]])?;
        let (m, _) = self.load(t, [0.0; 2]);
        let k: V2 = std::array::from_fn(|i| spring(&self.joints[i].gearbox, false));
        let lambda = (std::f64::consts::TAU * hz).powi(2);
        let v = mode_vector(k, &m, lambda);
        let (_, j) = self.pose(t);
        let moved = mul(&j, v);
        let along = if moved[0].abs() > 1e-9 * norm(moved) { moved[0] } else { moved[1] };
        let mut shape = vec![0.0; self.state_len()];
        (shape[0], shape[1]) = (v[0] / along, v[1] / along);
        Some((hz, shape))
    }

    /// What the gearboxes can sag at rest anywhere in the working range (`rest_sag`).
    fn setpoint_slack(&self) -> f64 {
        self.rest_slack
    }

    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        if tool.len() != self.axes.len() {
            return Some("error-target-out-of-range");
        }
        let p = [tool[0], tool[1]];
        if !self.in_envelope(&p, slack) {
            return Some("error-delta-outside-envelope");
        }
        let Some(t) = self.legs.inverse(p) else { return Some("error-delta-out-of-reach") };
        let (min, max) = self.joints[0].range;
        if t.iter().any(|a| *a < min || *a > max) {
            return Some("error-delta-joint-stop");
        }
        match self.legs.jacobian(t, p) {
            Some(j) if condition_number(&j) <= self.max_condition => None,
            _ => Some("error-delta-singularity"),
        }
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for (k, motor) in self.motors[..2].iter().enumerate() {
            let arm = ["arm-1", "arm-2"][k];
            out.push(SignalInfo::new(format!("arm.{}.angle", motor.id), arm, "quantity-arm-angle", "rad"));
            out.push(SignalInfo::new(
                format!("gearbox.{}.output_torque", motor.id),
                motor.key,
                "quantity-gearbox-torque",
                "N m",
            ));
        }
        out.push(SignalInfo::new("kinematics.condition", "group-kinematics", "quantity-condition-number", ""));
        // The stroke's force on its nut and its screw's speed, d n and life; the turn's gearbox torque.
        for (e, x) in self.extras.iter().enumerate() {
            let (axis, motor) = (&self.axes[2 + e], &self.motors[2 + e]);
            match &x.screw {
                Some(screw) => {
                    let force = format!("joint.{}.force", axis.id);
                    out.push(SignalInfo::new(force, axis.key, "quantity-joint-force", "N"));
                    out.extend(screw.signal_infos(axis.id, axis.key));
                }
                None => out.push(SignalInfo::new(
                    format!("gearbox.{}.output_torque", motor.id),
                    motor.key,
                    "quantity-gearbox-torque",
                    "N m",
                )),
            }
        }
        self.effect_infos(&mut out);
        out
    }

    /// The stroke's ball screw: its speed, d n, buckling, static load and life.
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let screws = self.extras.iter().enumerate().filter_map(|(e, x)| Some((e, x.screw.as_ref()?)));
        screws.flat_map(|(e, screw)| screw.rating_checks(self.axes[2 + e].id, 2 + e, self.required_life)).collect()
    }

    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (t, _) = self.arms(s);
        let gear = self.gear_output(s, torque);
        for k in 0..2 {
            out.extend([t[k], gear[k]]);
        }
        let (_, j) = self.pose(t);
        out.push(condition_number(&j));
        for (e, x) in self.extras.iter().enumerate() {
            let state = self.extra_state(s, e);
            let (.., force) = x.solve(state, torque[2 + e], self.brake_engaged, self.payload_share);
            out.push(force);
            if let Some(screw) = &x.screw {
                screw.signals(state[1], force, out);
            }
        }
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque).powers);
        self.extra_losses(s, torque, out);
    }

    /// The two arms' bearing friction, rotary contacts (N m over rad/s at the arm).
    fn friction_contacts(&self) -> Vec<sim_core::FrictionContact> {
        (0..2).map(|k| sim_core::FrictionContact { id: JOINT_CONTACTS[k], owner_key: ARMS[k] }).collect()
    }
    fn friction_rotary(&self, _i: usize) -> bool {
        true
    }
    fn friction_curve(&self, i: usize, speed: f64, _load_scale: f64) -> [f64; 3] {
        self.joints.get(i).filter(|_| i < 2).map_or([0.0; 3], |j| j.friction_split(speed))
    }
    /// The arm turns at its motor's highest speed over the gearbox's ratio.
    fn friction_speed_limit(&self, i: usize, motor_speed: &[f64]) -> Option<f64> {
        if i < 2 { Some(motor_speed.get(i)? / self.joints[i].ratio()) } else { None }
    }

    /// The two gearboxes, where there are gearboxes (not on a direct drive); then the extra axes' (not behind a
    /// coupling), drawn after the arms'.
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        let planar = if self.joints[0].gearbox.is_coupling() {
            &[][..]
        } else {
            &[("gearbox_1", "motor-arm-1"), ("gearbox_2", "motor-arm-2")][..]
        };
        let extras = self.extras.iter().zip(&self.motors[2..]).filter(|(x, _)| !x.joint.coupled);
        let extras = extras.map(|(_, m)| (if m.id == "3" { "gearbox_3" } else { "gearbox_4" }, m.key));
        planar
            .iter()
            .copied()
            .zip(0..)
            .chain(extras.zip(2..))
            .map(|((id, owner_key), scene_index)| ThermalPart {
                id,
                kind: "gearbox",
                owner_key,
                scene_part: "gearbox",
                scene_index,
            })
            .collect()
    }

    /// The machine in the plane z = 0 of the scene: base beam, on it per arm the motor over its shoulder, its gearbox through
    /// the beam, the arm, the forearm pair's two rods (apart along z, the joints' axis), the plate; through the plate the quill, a
    /// screw spline whose two nuts the Z and the C motor beside it turn over belts, down to the tool's flange with the payload,
    /// and a bar across the flange turned with the tool. The motors' cables and the vacuum hose go along the left arm.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, Motor, V3, add, compose, facing, mix};
        let (t, _) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let tool = self.tool_pose(s);
        let p = [tool[0], tool[1]];
        out.parts.clear();
        out.labels.clear();
        let (grey, steel, orange) = ([0.62, 0.64, 0.68], [0.7, 0.7, 0.74], [0.9, 0.45, 0.1]);
        let beam = Shape::Box { size: [2.0 * self.base_radius + 0.2, 0.2, 0.04] };
        out.parts.push(Part::new("base", beam, [0.0, 0.0, 0.1], grey));
        // A motor over what it drives: its shaft points down.
        let down = facing([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]);
        let pin = |at: V3, length: f64| {
            let shape = Shape::Cylinder { radius: 0.008, length };
            Part::new("joint-pin", shape, at, steel).facing(down).seen()
        };
        let mut elbows = [[0.0; 3]; 2];
        for k in 0..2 {
            let side = SIDE[k];
            let shoulder = [side * self.base_radius, 0.0, 0.0];
            // The elbow drawn where the arm ends: the legs' elbow is at e, the arm's end at the base radius.
            let [elbow, ..] = self.legs.elbow(k, t[k]);
            let arm_end = [elbow[0] + side * self.platform_radius, elbow[1], 0.0];
            elbows[k] = arm_end;
            let at = |z: f64| [side * self.base_radius, 0.0, z];
            // The right arm's angle runs from +x towards the tool's side, clockwise seen from above, the left one's mirrored.
            let motor = Motor {
                size: [0.08, 0.13, 0.08],
                gearbox: Some([0.038, 0.09]),
                rotor: rotor[k],
                reversed: side < 0.0,
                color: orange,
            };
            draw::motor(&mut out.parts, motor, &down, at(0.03));
            let plug = motor.plug(&down, at(0.03));
            let way = [plug[0], plug[1], [0.5 * plug[1][0], 0.05, 0.24], [0.0, 0.08, 0.2], [0.0, 0.09, 0.14]];
            draw::motor_cable(&mut out.parts, &way);
            let hub = Shape::Cylinder { radius: 0.03, length: 0.05 };
            out.parts.push(Part::new("arm-hub", hub, shoulder, [0.3, 0.32, 0.36]).facing(down).seen());
            out.parts.push(Part::new("arm", Shape::Segment { to: arm_end, width: 0.04 }, shoulder, [0.2, 0.22, 0.26]));
            let foot = [p[0] + side * self.platform_radius, p[1], 0.0];
            out.parts.extend([pin(arm_end, self.rod_spacing + 0.02), pin(foot, self.rod_spacing + 0.02)]);
            for half in [-0.5 * self.rod_spacing, 0.5 * self.rod_spacing] {
                let (from, to) = ([arm_end[0], arm_end[1], half], [foot[0], foot[1], half]);
                out.parts.push(Part::new("forearm", Shape::Segment { to, width: 0.012 }, from, [0.15, 0.15, 0.15]));
            }
            out.labels.push(Label {
                pos: at(0.3),
                owner_key: self.motors[k].key,
                value: rotor_speed[k] * 60.0 / std::f64::consts::TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        let flange = self.flange_z(&tool);
        let top = 0.5 * self.rod_spacing.max(0.06) + 0.015;
        let stroke = self.extras.iter().position(|x| x.screw.is_some()).map(|e| &self.axes[2 + e]);
        let long = stroke.map_or(0.0, |a| a.max - a.min) + TOOL_DROP + top + 0.05;
        for mut part in self.on_platform(&tool) {
            if part.id == "quill" {
                let lead = self.extras.iter().find_map(|x| x.screw.as_ref()).map(|screw| screw.lead);
                part.shape = match lead {
                    Some(lead) => Shape::Screw { radius: 0.0125, length: long, lead },
                    None => Shape::Cylinder { radius: 0.0125, length: long },
                };
                part.pos[2] = flange + 0.5 * long;
                part.rot = compose(&self.tool_attitude(&tool), &facing([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]));
            }
            out.parts.push(part);
        }
        let below = [p[0], p[1], flange - 0.17];
        out.labels.push(Label {
            pos: below,
            owner_key: self.axes[1].key,
            value: p[1],
            unit_key: "unit-m",
            decimals: 3,
        });
        // From the plate back along the left rods and arm to the base; the hose starts at the quill's upper end, the way the
        // vacuum goes through it.
        let (elbow, shoulder) = (elbows[0], [SIDE[0] * self.base_radius, 0.0, 0.0]);
        let above = |at: V3, z: f64| add(at, [0.0, 0.0, z]);
        let clear = 0.5 * self.rod_spacing + 0.03;
        let home = move |from: [V3; 2], z: f64| {
            let foot = [p[0] + SIDE[0] * 0.05, p[1], 0.0];
            let away = [0.0, 0.11 + z, 0.13];
            let rods = [above(mix(foot, elbow, 0.4), clear + z), above(elbow, clear + z)];
            [
                from[0],
                from[1],
                rods[0],
                rods[1],
                above(mix(elbow, shoulder, 0.7), clear + z),
                add(mix(shoulder, [0.0; 3], 0.4), away),
            ]
        };
        for (e, x) in self.extras.iter().enumerate() {
            let k = 2 + e;
            let state = self.extra_state(s, e);
            let lift = x.screw.is_some();
            let y = if lift { 0.075 } else { -0.075 };
            // The nut climbs the quill as the motor turns: up for a turn clockwise seen from above. The tool's angle runs the
            // other way.
            let motor = Motor {
                size: [0.05, 0.08, 0.05],
                gearbox: (!x.joint.coupled).then_some([0.022, 0.035]),
                rotor: x.rotor(state).0,
                reversed: !lift,
                color: orange,
            };
            let output = [p[0], p[1] + y, top + 0.024];
            draw::motor(&mut out.parts, motor, &down, output);
            let case = Shape::Box { size: [0.045, 0.12, 0.022] };
            out.parts.push(Part::new("belt-case", case, [p[0], p[1] + 0.5 * y, top + 0.012], [0.3; 3]).seen());
            draw::motor_cable(&mut out.parts, &home(motor.plug(&down, output), 0.012 * e as f64));
            out.labels.push(Label {
                pos: [p[0], p[1] + y, 0.23],
                owner_key: self.motors[k].key,
                value: x.rotor(state).1 * 60.0 / std::f64::consts::TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
            if !lift {
                let (c, z) = (state[0], flange - 0.025);
                let (dx, dy) = (0.05 * c.cos(), 0.05 * c.sin());
                let to = [p[0] + dx, p[1] + dy, z];
                let bar = Shape::Segment { to, width: 0.01 };
                out.parts.push(Part::new("tool-bar", bar, [p[0] - dx, p[1] - dy, z], [0.9, 0.8, 0.1]));
            }
        }
        let end = [p[0], p[1], flange + long];
        draw::hose(&mut out.parts, &home([end, above(end, 0.04)], -0.012));
    }

    /// On the plate the push of each forearm pair: together they move it and hold what pushes on the tool in the plane.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let t = self.arms(s).0;
        let p = self.pose(t).0;
        let acc = sim_components::base::tool_rates(self, s, torque);
        let rods: [_; 2] = std::array::from_fn(|k| {
            let ([elbow, ..], out) = (self.legs.elbow(k, t[k]), SIDE[k] * self.platform_radius);
            [[elbow[0] + out, elbow[1], 0.0], [p[0] + out, p[1], 0.0]]
        });
        let needed = |i: usize| self.m_nt() * acc[i] - self.push[i];
        sim_components::base::rod_arrows(&rods, [needed(0), needed(1), 0.0], out);
    }

    /// The underside of the tool's flange.
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        Some([tool_pose[0], tool_pose[1], self.flange_z(tool_pose) - FLANGE])
    }

    /// The base with the arms' drives, the two arms with their forearms, the plate with the tool's drives, and the tool.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        let scene = Scene::solid(|out| self.scene(s, out));
        let joints = vec![(0, 1), (0, 2), (1, 3), (2, 4), (3, 5), (4, 5), (5, 6)];
        sim_core::OwnParts::drawn(&scene.parts, joints, |part, k| match part.id {
            "base" => Some(0),
            "motor" | "gearbox" => Some(if k < 2 { 0 } else { 5 }),
            "arm" => Some(1 + k),
            "forearm" => Some(3 + k / 2),
            "platform" => Some(5),
            "quill" | "tool" | "payload" => Some(6),
            _ => None,
        })
    }
    /// The plate, the quill, the tool's flange and the payload under it, where `scene` draws them. The forearms are left
    /// out.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        sim_core::scene::scene_boxes(&self.on_platform(&self.tool_pose(s)), &["platform", "quill", "tool", "payload"])
    }
    fn collision_turns(&self, s: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        sim_core::scene::scene_turns(&self.on_platform(&self.tool_pose(s)), &["platform", "quill", "tool", "payload"])
    }
}

#[cfg(test)]
mod tests;
