//! Delta picker D4: the three-arm delta of `machine-delta-d3` with a fourth axis that turns the tool about the
//! vertical, as in the four-axis pickers (ABB IRB 360 with its fourth axis, Autonox's four-axis deltas): a fourth motor
//! with its gearbox on the base, in its centre, drives a telescopic shaft through a cardan (universal) joint, and the
//! shaft drives the tool's shaft in a bearing of the platform through a second cardan joint. The tool is the
//! platform's centre and the tool's turn, x, y, z, c.
//!
//! The arms are the D3's (`machine_delta_d3::Delta`, its kinematics, dynamics, rods, bending arms, modes, collision
//! rods), built from this config with the shaft's share of mass at the platform added to it. What the fourth axis adds:
//!
//! ```text
//! shaft     d = p + (0, 0, h) - (0, 0, z_u)      upper cardan on the base's axis at z_u, lower one h above the platform
//!           L = |d|,  beta = angle(d, -z),  psi = atan2(d_y, d_x)    (length, cardan angle at both joints, bending plane)
//! cardan    tan chi = tan phi / cos beta     one joint, phi and chi from the bending plane (the input yoke's pin in it
//!           chi' / phi' = cos beta / (1 - sin^2 beta cos^2 phi)       at phi = 0): the shaft turns unevenly
//! pair      tan phi_out = cos beta tan chi = tan phi                 the second joint in phase undoes the first
//! ```
//!
//! The pair cancels exactly here: the motor's shaft and the tool's shaft are both vertical (the platform never tilts),
//! so the two joints are bent by the same beta in one plane, the Z arrangement; with the intermediate shaft's yokes
//! in phase the tool turns as the gearbox's output, c = theta_out, at any pose. Only the intermediate shaft turns
//! unevenly, between cos beta and 1 / cos beta of the tool's speed (the signal shaft.speed).
//!
//! Dynamics. The tool's turn is a rotary joint (`RotaryJoint`: motor, gearbox, brake, the tool bearing's friction), its
//! load the tool and gripper, the payload (with effects.payload) and the shaft's spin, J_c = J_tool + J_payload + J_s,
//! with no stops (the turn is endless):
//!
//! ```text
//! J_c c'' = tau_gear + tau_bearing
//! ```
//!
//! Nothing turns the arms' parallelograms, so the turn and the arms are coupled only through the shaft: its weight at
//! the platform (a share of its mass, effects.shaft_mass, added to the D3's platform mass) and the telescope's sliding
//! friction along the shaft against its lengthening, F = -f(L') u (effects.telescope_friction, a `PlatformDrag` on
//! the D3, J^T F at the arms). The torque the shaft passes and the cardans' bending moments on the platform do no work
//! on the arms: the parallelograms hold the platform level.
//!
//! Each arm reads its own `[motor.<id>]`, `[gearbox.<id>]` and `[parts.<id>]` over the shared tables (ids 1 to 3, the
//! tool's 4); without them the three share `[motor]` and `[gearbox]`. Each arm's modes take its own gearbox.
//!
//! With effects.joint_elasticity the tool's gearbox twists, and with effects.shaft_torsion the shaft twists in series
//! with it: one spring 1 / (1/k_gear + 1/k_shaft) between the gearbox and the tool, with the shaft's damping (the
//! shaft's spin inertia sits at the tool and the gearbox's output has none, so the two springs are one). The shaft is
//! in series with the whole gear as a screw's or a rack's converter is (`transmission::Converter`, lever 1): with
//! effects.gearbox_lost_motion it stretches over the band too (`Gearbox::band_compliance`) and the hysteresis and its
//! reversal stiffness are those of the series spring.
//!
//! With effects.tool_gearbox_body (and both of those) the gearbox's output is a body of its own, `J_o`
//! (`tool.gearbox_output_inertia_kgm2`: the planet carrier and output flange), between the two springs. The
//! catalogue's inertia at the input holds it as J_o / i^2, so that much leaves the rotor: the chain's inertia is the
//! same with the body as without it.
//!
//! ```text
//! J_o th_o'' = T_gear(rotor, th_o) - T_s        T_s = k_s (th_o - c) + c_s (th_o' - c')   the shaft's torque
//! J_c  c''   = T_s + tau_bearing                 the gearbox keeps its own stiffness and damping
//! rotor held:  det(K - lambda M) = 0,  M = diag(J_o, J_c),  K = [[k_g + k_s, -k_s], [-k_s, k_s]]
//!              J_o J_c lambda^2 - (J_c (k_g + k_s) + J_o k_s) lambda + k_g k_s = 0
//! ```
//!
//! Two modes: the tool's (the lower, the series spring's when J_o -> 0: lambda -> k_g k_s / (J_c (k_g + k_s))) and
//! the gearbox's against the shaft's spring (about (k_g + k_s) / J_o, above 1 kHz). Energy: the shaft's spring and
//! J_o's kinetic energy are stored, the shaft's damping c_s (th_o' - c')^2 is booked with the gearbox's loss. The
//! damping ratios are the undamped shapes' (phi^T C phi / (2 w phi^T M phi)): the tool's 0.02272 against 0.02267 of the
//! damped system's roots (41.068 Hz against 41.083), and the gearbox's own 2.7 says it is overdamped (the roots are
//! real, -1786 and -48963 1/s, with the gearbox's 5 N m s/rad on J_o = 1e-4). RK4 at the 15.6 us sub-step holds the
//! fast root for h lambda < 2.785: 0.77 as shipped, 2.17 at the bounds' corner (10 N m s/rad on 7.2e-5 kg m^2).

use machine_delta_d3::{Arms, Delta, PlatformDrag};
use sim_components::catalog::motor_config;
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, HoldingBrake, ShaftFriction, ThermalFeedback};
use sim_components::transmission::Converter;
use sim_core::draw::{self, Motor};
use sim_core::{
    Arrow, AxisInfo, Config, ConfigError, LOSS_PREFIX, Label, Machine, MachineEntry, Mode, MotorInfo, Part, Scene,
    Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "delta-d4",
    key: "machine-delta-d4",
    default_config: include_str!("../default.toml"),
    // The arms are the D3's, and so are their labels; the D4's own come after them and win where both have a key.
    i18n: &[
        ("en", include_str!("../../machine-delta-d3/i18n/en.ftl")),
        ("de", include_str!("../../machine-delta-d3/i18n/de.ftl")),
        ("en", include_str!("../i18n/en.ftl")),
        ("de", include_str!("../i18n/de.ftl")),
    ],
    simple: include_str!("../simple.toml"),
    design: include_str!("../design.toml"),
    build,
    suite_configs,
};

/// Effects that take energy out or put it in; the standard suite runs with them off: the D3's and the telescope's
/// sliding friction.
pub const LOSSY_EFFECTS: [&str; 8] = [
    "joint_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "holding_brake",
    "telescope_friction",
];

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(Delta4::new(cfg)?))
}

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 8] = [
    // The rotor without its brake, as the hand calculations have it.
    "parts.motor_brake = false",
    "motor.rotor_inertia_kgm2 = 1.7e-4",
    "motor.4.rotor_inertia_kgm2 = 3.5e-5",
    "mass.upper_arm_kg = 0.9",
    "mass.upper_arm_cg_m = 0.2",
    "mass.upper_arm_inertia_kgm2 = 0.048",
    "mass.forearm_rod_spin_inertia_kgm2 = 1.3e-5",
    "shaft.spin_inertia_kgm2 = 8e-5",
];

/// The shipped config with `HAND_VALUES`, without what `by_hand` leaves out.
pub fn hand_config() -> Config {
    let mut cfg = sim_core::testkit::by_hand(ENTRY.config());
    HAND_VALUES.iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    for damping in [
        "gearbox.damping_nm_s_rad",
        "joint.stop_damping_nm_s_rad",
        "upper_arm.bending_damping_nm_s_rad",
        "upper_arm.lateral_damping_n_s_m",
        "gearbox.4.damping_nm_s_rad",
        "shaft.torsional_damping_nm_s_rad",
    ] {
        cfg.set_text(&format!("{damping} = 0.0")).unwrap();
    }
    cfg
}

/// The start pose and the cycle's targets moved by `dz` in z, the tool's turn kept.
fn lowered(cfg: &mut Config, dz: f64) {
    let s = cfg.f64s("start.pose").unwrap();
    cfg.set_text(&format!("start.pose = [{:?}, {:?}, {:?}, {:?}]", s[0], s[1], s[2] + dz, s[3])).unwrap();
    let segments: Vec<String> = cfg
        .array("cycle.segment")
        .unwrap()
        .iter()
        .map(|s| {
            let t: Vec<f64> = s["target"].as_array().unwrap().iter().map(|v| v.as_float().unwrap()).collect();
            format!(
                "{{ target = [{:?}, {:?}, {:?}, {:?}], dwell_s = {:?}, payload = {} }}",
                t[0],
                t[1],
                t[2] + dz,
                t[3],
                s["dwell_s"].as_float().unwrap(),
                s["payload"].as_bool().unwrap()
            )
        })
        .collect();
    cfg.set_text(&format!("cycle.segment = [{}]", segments.join(", "))).unwrap();
}

/// As the D3's (see `machine_delta_d3`): loss-free rigid and elastic models, with and without the payload, the working
/// range 175 mm lower, where the delta held by constant torques is stable in its vertical mode. The shaft's torsion
/// is on in the elastic ones.
fn suite_configs() -> Vec<Config> {
    let mut out = Vec::new();
    for (elastic, payload) in [(false, true), (false, false), (true, true), (true, false)] {
        let mut cfg = lossless_config();
        cfg.set_text("workspace.top_z_m = -0.85").unwrap();
        lowered(&mut cfg, -0.175);
        cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
        cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
        cfg.set_text(&format!("effects.part_heating = {}", elastic && payload)).unwrap();
        cfg.set_text(&format!("effects.thermal_feedback = {}", elastic && payload)).unwrap();
        out.push(cfg);
    }
    out
}

type V3 = [f64; 3];

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `a` moved by whole turns to lie within half a turn of `near`.
fn unwrap_near(a: f64, near: f64) -> f64 {
    a + std::f64::consts::TAU * ((near - a) / std::f64::consts::TAU).round()
}

/// One cardan joint bent by `beta`: the output's angle for the input's `phi`, both from the bending plane (the plane of
/// the two shafts), the input yoke's pin lying in that plane at phi = 0: tan chi = tan phi / cos beta.
pub fn cardan(beta: f64, phi: f64) -> f64 {
    unwrap_near(phi.sin().atan2(beta.cos() * phi.cos()), phi)
}

/// The second joint of a pair whose intermediate shaft has its yokes in phase, bent by the same `beta` in the same
/// plane: the output's angle for the intermediate shaft's `chi`, tan phi_out = cos beta tan chi (the first joint
/// backwards).
pub fn cardan_back(beta: f64, chi: f64) -> f64 {
    unwrap_near((beta.cos() * chi.sin()).atan2(chi.cos()), chi)
}

/// The speed of a cardan joint's output over its input's at the input's angle `phi` from the bending plane:
/// cos beta / (1 - sin^2 beta cos^2 phi), between cos beta (phi = 90 degrees) and 1 / cos beta (phi = 0).
pub fn cardan_speed_ratio(beta: f64, phi: f64) -> f64 {
    beta.cos() / (1.0 - (beta.sin() * phi.cos()).powi(2))
}

/// The telescopic shaft between its two cardan joints.
#[derive(Debug, Clone)]
pub struct Shaft {
    /// The upper joint's height on the base's axis, and the lower joint's above the platform's centre, m.
    pub upper_z: f64,
    pub lower_offset: f64,
    /// Shortest and longest the telescope can be, m; the largest bend of a joint, rad.
    pub min_length: f64,
    pub max_length: f64,
    pub max_angle: f64,
}

impl Shaft {
    /// The upper and the lower joint with the platform's centre at p.
    pub fn joints(&self, p: V3) -> (V3, V3) {
        ([0.0, 0.0, self.upper_z], [p[0], p[1], p[2] + self.lower_offset])
    }

    /// Length, the cardan angle (both joints) and the bending plane's azimuth with the platform's centre at p.
    pub fn geometry(&self, p: V3) -> (f64, f64, f64) {
        let d = [p[0], p[1], p[2] + self.lower_offset - self.upper_z];
        let across = d[0].hypot(d[1]);
        (dot(d, d).sqrt(), across.atan2(-d[2]), d[1].atan2(d[0]))
    }
}

pub struct Delta4 {
    /// The three arms: the D3 with the shaft's share at its platform and the telescope's friction on it.
    arms: Delta,
    /// How many of the state's entries and of the base signals are the arms'.
    n3: usize,
    arm_base_signals: usize,
    /// Where the arms' kinetic, potential and elastic energy stand among their effect signals.
    arm_energy_at: usize,
    /// The tool's turn: motor, gearbox (twisted together with the shaft), brake, the tool bearing's friction.
    tool: RotaryJoint,
    elastic: bool,
    /// With effects.tool_gearbox_body: the gearbox output's inertia J_o, and the shaft's spring and damping between it
    /// and the tool (two more states, th_o and its speed); `out_inertia` is 0 without it.
    out_inertia: f64,
    k_shaft: f64,
    c_shaft: f64,
    /// Tool and gripper with the shaft's spin (kg m^2), and the payload's about the tool's axis.
    j_tool: f64,
    j_payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    brake_engaged: bool,
    /// An obstacle's torque on the tool about its turn (`Machine::set_tool_force`, its c component), N m.
    turn_push: f64,
    shaft: Shaft,
    /// The telescope's friction as the D3 has it, for its loss power; `None` with effects.telescope_friction off.
    drag: Option<PlatformDrag>,
    thermal: Option<ThermalFeedback>,
    axes: [AxisInfo; 4],
    motors: [MotorInfo; 4],
}

/// The tool's losses of one moment: its bearing (and stops: none), its motor's friction with the brake, its gearbox,
/// the telescope's sliding, the ripple's; and the gearbox's loss as a torque at the rotor.
struct ToolLosses {
    powers: [f64; 5],
    gear_at_rotor: f64,
}

impl Delta4 {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let shaft = Shaft {
            upper_z: cfg.f64("shaft.upper_joint_z_m")?,
            lower_offset: cfg.non_negative("shaft.lower_joint_offset_m")?,
            min_length: cfg.positive("shaft.min_length_m")?,
            max_length: cfg.positive("shaft.max_length_m")?,
            max_angle: cfg.positive("shaft.max_cardan_angle_deg")?.to_radians(),
        };
        if shaft.max_length <= shaft.min_length {
            return Err(ConfigError::Invalid("shaft.max_length_m".into()));
        }
        let share = cfg.non_negative("shaft.platform_share")?;
        if share > 1.0 {
            return Err(ConfigError::Invalid("shaft.platform_share".into()));
        }
        let with_mass = cfg.bool("effects.shaft_mass")?;
        // The arms: the D3 with the shaft's share of mass on its platform (the share of the inner shaft and the lower
        // joint, which the platform carries; the outer tube hangs from the upper joint).
        let mut inner = cfg.clone();
        if with_mass {
            let platform = cfg.positive("mass.platform_kg")? + share * cfg.non_negative("shaft.mass_kg")?;
            inner.set_text(&format!("mass.platform_kg = {platform:?}"))?;
        }
        // The arms are the D3's (`Delta::build`) with, per arm, the joint of its own motor's config
        // (`catalog::motor_config`: `[motor.<id>]`, `[gearbox.<id>]`, `[parts.<id>]` over the shared tables; absent =
        // the shared ones, as before).
        let mut drives = Arms::shared(&inner, [("x", "axis-x"), ("y", "axis-y"), ("z", "axis-z")])?;
        for (k, id) in ["1", "2", "3"].into_iter().enumerate() {
            drives.joints[k] = RotaryJoint::from_config(&motor_config(&inner, id)?)?;
        }
        let mut arms = Delta::build(&inner, &inner, drives)?;
        let drag = if cfg.bool("effects.telescope_friction")? {
            let friction = ShaftFriction {
                coulomb: cfg.non_negative("shaft.slide_friction_n")?,
                viscous: cfg.non_negative("shaft.slide_friction_viscous_n_s_m")?,
                smoothing: cfg.positive("shaft.slide_friction_smoothing_m_s")?,
                ..ShaftFriction::NONE
            };
            Some(PlatformDrag { pivot: [0.0, 0.0, shaft.upper_z], offset: [0.0, 0.0, shaft.lower_offset], friction })
        } else {
            None
        };
        arms.set_platform_drag(drag.clone());
        // The tool's joint: motor 4's own motor and gearbox, `[motor.4]` and `[gearbox.4]` over the shared tables
        // (`catalog::motor_config`), as its drive and its verdicts read them.
        let tcfg = motor_config(cfg, "4")?;
        let bearing = cfg.bool("effects.joint_friction")?;
        let friction = ShaftFriction {
            coulomb: if bearing { cfg.non_negative("tool.friction_coulomb_nm")? } else { 0.0 },
            viscous: if bearing { cfg.non_negative("tool.friction_viscous_nm_s_rad")? } else { 0.0 },
            smoothing: cfg.positive("tool.friction_smoothing_rad_s")?,
            ..ShaftFriction::NONE
        };
        let (min, max) = (cfg.f64("axis.c.min_angle_deg")?.to_radians(), cfg.f64("axis.c.max_angle_deg")?.to_radians());
        if min >= max {
            return Err(ConfigError::Invalid("axis.c.max_angle_deg".into()));
        }
        // No stops: the turn is endless, the axis range is the controller's.
        let mut tool = RotaryJoint::with(&tcfg, friction, HardStop::NONE, (min, max))?;
        tool.gearbox.loose.end = sim_core::LooseEnd::Telescope;
        let (k_shaft, c_shaft) =
            (cfg.positive("shaft.torsional_stiffness_nm_rad")?, cfg.non_negative("shaft.torsional_damping_nm_s_rad")?);
        let elastic = cfg.bool("effects.joint_elasticity")?;
        let torsion = cfg.bool("effects.shaft_torsion")?;
        let body = cfg.bool("effects.tool_gearbox_body")? && elastic && torsion;
        if torsion && !body {
            // One spring in series, damped by the shaft (the softer by far): the gearbox's output has no inertia.
            let shaft = Converter {
                lever: 1.0,
                stiffness: k_shaft,
                backlash: 0.0,
                efficiency: 1.0,
                inertia: 0.0,
                damping_ratio: 0.0,
            };
            shaft.apply_to(&tcfg, &mut tool, cfg.positive("tool.inertia_kgm2")?)?;
            // The shaft's damper across the series spring in place of the gear's (no Maxwell arm, `Gearbox::arm`).
            (tool.gearbox.damping, tool.gearbox.relax_stiffness) = (c_shaft, 0.0);
        }
        let out_inertia = if body { cfg.positive("tool.gearbox_output_inertia_kgm2")? } else { 0.0 };
        if body {
            // The body's share of the catalogue's inertia at the input leaves the rotor.
            let share = out_inertia / (tool.ratio() * tool.ratio());
            if share >= tcfg.non_negative("gearbox.inertia_at_input_kgm2")? {
                return Err(ConfigError::Invalid("tool.gearbox_output_inertia_kgm2".into()));
            }
            tool.rotor_inertia -= share;
            tool.brake = HoldingBrake::from_config(&tcfg, tool.rotor_inertia)?;
        }
        let j_shaft = if with_mass { cfg.non_negative("shaft.spin_inertia_kgm2")? } else { 0.0 };
        let mut axes: Vec<AxisInfo> = arms.axes().to_vec();
        axes.push(AxisInfo {
            id: "c",
            key: "axis-c",
            unit: "rad",
            min,
            max,
            max_vel: cfg.positive("axis.c.max_velocity_rad_s")?,
            max_acc: cfg.positive("axis.c.max_acceleration_rad_s2")?,
            max_jerk: cfg.positive("axis.c.max_jerk_rad_s3")?,
        });
        let motors = [
            MotorInfo { id: "1", key: "motor-arm-1" },
            MotorInfo { id: "2", key: "motor-arm-2" },
            MotorInfo { id: "3", key: "motor-arm-3" },
            MotorInfo { id: "4", key: "motor-tool" },
        ];
        // The arms' share of the base signals, counted at rest in the middle of the range.
        let mid: Vec<f64> = arms.axes().iter().map(|a| 0.5 * (a.min + a.max)).collect();
        let (mut state, mut torque, mut signals) = (Vec::new(), [0.0; 3], Vec::new());
        arms.equilibrium(&[0.0, 0.0, mid[2]], &mut state, &mut torque);
        arms.base_signals(&state, &torque, &mut signals);
        let infos = arms.signal_infos();
        let arm_energy_at =
            infos.iter().position(|i| i.id == "energy.kinetic").expect("the arms report their energy") - signals.len();
        Ok(Self {
            n3: arms.state_len(),
            arm_base_signals: signals.len(),
            arm_energy_at,
            arms,
            elastic,
            out_inertia,
            k_shaft,
            c_shaft,
            j_tool: cfg.positive("tool.inertia_kgm2")? + j_shaft,
            j_payload: if cfg.bool("effects.payload")? { cfg.non_negative("tool.payload_inertia_kgm2")? } else { 0.0 },
            payload_share: 1.0,
            brake_engaged: false,
            turn_push: 0.0,
            shaft,
            drag,
            thermal: ThermalFeedback::from_config(&tcfg)?,
            tool,
            axes: axes.try_into().map_err(|_| ConfigError::Invalid("axis".into()))?,
            motors,
        })
    }

    /// The arms, a D3.
    pub fn arms(&self) -> &Delta {
        &self.arms
    }

    pub fn shaft(&self) -> &Shaft {
        &self.shaft
    }

    pub fn tool_joint(&self) -> &RotaryJoint {
        &self.tool
    }

    /// What the tool's joint turns: tool, gripper, shaft spin and, while held, the payload.
    pub fn tool_inertia(&self) -> f64 {
        self.j_tool + self.payload_share * self.j_payload
    }

    /// The tool's turn and its speed.
    fn turn(&self, s: &[f64]) -> (f64, f64) {
        (s[self.n3], s[self.n3 + 1])
    }

    /// The tool motor's rotor angle and speed.
    fn rotor(&self, s: &[f64]) -> (f64, f64) {
        if self.elastic {
            (s[self.n3 + 2], s[self.n3 + 3])
        } else {
            let (c, w) = self.turn(s);
            (self.tool.ratio() * c, self.tool.ratio() * w)
        }
    }

    fn brake(&self, s: &[f64]) -> f64 {
        s[self.n3 + if self.elastic { 4 } else { 2 }]
    }

    /// Whether the gearbox's output is a body of its own (effects.tool_gearbox_body).
    fn has_body(&self) -> bool {
        self.out_inertia > 0.0
    }

    /// The angle and speed the tool's gearbox turns its output at: the body's, or the tool's without a body.
    fn gear_out(&self, s: &[f64]) -> (f64, f64) {
        if self.has_body() { (s[self.n3 + 5], s[self.n3 + 6]) } else { self.turn(s) }
    }

    /// The torque the shaft's spring and damper pass from the gearbox's output to the tool, and the power the damper
    /// takes. Both 0 without a body, where the two turn together.
    fn shaft_torque(&self, s: &[f64]) -> (f64, f64) {
        let ((c, w), (go, gw)) = (self.turn(s), self.gear_out(s));
        (self.k_shaft * (go - c) + self.c_shaft * (gw - w), self.c_shaft * (gw - w).powi(2))
    }

    /// The platform's centre and speed.
    fn platform(&self, s: &[f64]) -> (V3, V3) {
        let (mut p, mut v) = ([0.0; 3], [0.0; 3]);
        self.arms.tool_state(&s[..self.n3], &mut p, &mut v);
        (p, v)
    }

    /// Rigid model: the turn's acceleration, and the torque into the gearbox (after the rotor's own acceleration)
    /// and out of it, as the D3's arms (`Delta::rigid_solve`).
    fn rigid_solve(&self, s: &[f64], torque: f64) -> (f64, f64, f64) {
        let ((c, w), (rotor, speed)) = (self.turn(s), self.rotor(s));
        let j = &self.tool;
        let drive = j.rigid_drive(torque, rotor, speed, self.brake(s), self.brake_engaged).0;
        let rest = j.output_torque(c, w) + self.turn_push;
        let solve = |loss: f64| (loss * drive + rest) / (self.tool_inertia() + loss * j.reflected_inertia());
        // The loss factor of the torque going in, at its fixed point (`mech::settled_loss`).
        let [loss] = sim_components::mech::settled_loss([1.0], |&[loss]| {
            [j.gearbox.loss_factor(drive - j.reflected_inertia() * solve(loss), w)]
        });
        let acc = solve(loss);
        let into = drive - j.reflected_inertia() * acc;
        (acc, into, loss * into)
    }

    /// The tool's derivatives into `out` (its part of the state).
    fn tool_rates(&self, s: &[f64], torque: f64, out: &mut [f64]) {
        let (c, w) = self.turn(s);
        out[0] = w;
        if self.elastic {
            let o = self.n3;
            let (go, gw) = self.gear_out(s);
            let (gear, rotor_acc, brake_rate) =
                self.tool.rotor(torque, s[o + 2], s[o + 3], go, gw, s[o + 4], self.brake_engaged);
            let into_tool = if self.has_body() { self.shaft_torque(s).0 } else { gear.output };
            out[1] = (into_tool + self.tool.output_torque(c, w) + self.turn_push) / self.tool_inertia();
            out[2] = s[o + 3];
            out[3] = rotor_acc;
            out[4] = brake_rate;
            if self.has_body() {
                out[5] = gw;
                out[6] = (gear.output - into_tool) / self.out_inertia;
            }
        } else {
            out[1] = self.rigid_solve(s, torque).0;
            let (_, speed) = self.rotor(s);
            out[2] = self.tool.brake.torque(self.brake_engaged, speed, self.brake(s)).1;
        }
    }

    /// The torque the tool's gearbox passes to the tool.
    fn tool_gear_output(&self, s: &[f64], torque: f64) -> f64 {
        let ((go, gw), (rotor, speed)) = (self.gear_out(s), self.rotor(s));
        if self.elastic { self.tool.gearbox.torque(rotor, speed, go, gw).output } else { self.rigid_solve(s, torque).2 }
    }

    /// The tool's kinetic, potential (none) and elastic energy, the rotor's included.
    fn tool_energy(&self, s: &[f64]) -> [f64; 3] {
        let ((c, w), (rotor, speed)) = (self.turn(s), self.rotor(s));
        let mut kinetic = 0.5 * self.tool_inertia() * w * w;
        let mut elastic = self.tool.stop_energy(c);
        if self.elastic {
            let (go, gw) = self.gear_out(s);
            kinetic += 0.5 * self.tool.rotor_inertia * speed * speed;
            elastic += self.tool.gearbox.energy(rotor, go);
            if self.has_body() {
                kinetic += 0.5 * self.out_inertia * gw * gw;
                elastic += 0.5 * self.k_shaft * (go - c).powi(2);
            }
        } else {
            kinetic += 0.5 * self.tool.reflected_inertia() * w * w;
        }
        [kinetic, 0.0, elastic]
    }

    /// The telescope's sliding power, W: its friction times the rate at which it lengthens.
    pub fn telescope_power(&self, s: &[f64]) -> f64 {
        let Some(drag) = &self.drag else { return 0.0 };
        let (p, v) = self.platform(s);
        -dot(drag.force(p, v), v)
    }

    fn tool_losses(&self, s: &[f64], torque: f64) -> ToolLosses {
        let ((c, w), (rotor, speed)) = (self.turn(s), self.rotor(s));
        let j = &self.tool;
        let [friction, stop, shaft, drag] = j.losses(c, w, speed, self.brake(s), self.brake_engaged);
        let (gear, gear_at_rotor) = if self.elastic {
            let (go, gw) = self.gear_out(s);
            let g = j.gearbox.torque(rotor, speed, go, gw);
            (j.gearbox.loss_power(rotor, speed, go, gw) + self.shaft_torque(s).1, g.rotor - g.output / j.ratio())
        } else {
            let (_, into, out) = self.rigid_solve(s, torque);
            ((into - out) * w, (into - out) / j.ratio())
        };
        let other = (torque - j.ripple.apply(torque, rotor)) * speed;
        ToolLosses { powers: [friction + stop, shaft, gear + drag, self.telescope_power(s), other], gear_at_rotor }
    }

    /// The torsional mode of the tool with its motor held: the gearbox's spring (with the shaft's in series,
    /// effects.shaft_torsion) against J_c, w^2 = k / J_c, damping ratio c / (2 sqrt(k J_c)). `None` in the rigid model.
    pub fn tool_mode(&self) -> Option<Mode> {
        if !self.elastic {
            return None;
        }
        if self.has_body() {
            return self.body_modes().first().copied();
        }
        let (k, j) = (self.tool.gearbox.stiffness, self.tool_inertia());
        Some(Mode {
            hz: (k / j).sqrt() / std::f64::consts::TAU,
            damping: self.tool.gearbox.damping / (2.0 * (k * j).sqrt()),
        })
    }

    /// With the gearbox's output body, the two modes of the chain rotor (held), gearbox spring k_g, J_o, shaft spring
    /// k_s, J_c, lowest first: the roots lambda of J_o J_c lambda^2 - b lambda + k_g k_s = 0, b = J_c (k_g + k_s) +
    /// J_o k_s, each with the shape phi = ((k_s - lambda J_c) / k_s, 1) of the second row of (K - lambda M) phi = 0 and
    /// the damping ratio phi^T C phi / (2 w phi^T M phi), C the gearbox's and the shaft's dampers. Empty without a body.
    pub fn body_modes(&self) -> Vec<Mode> {
        if !self.has_body() {
            return Vec::new();
        }
        let (kg, cg) = (self.tool.gearbox.stiffness, self.tool.gearbox.damping);
        let (ks, cs, jo, jc) = (self.k_shaft, self.c_shaft, self.out_inertia, self.tool_inertia());
        let b = jc * (kg + ks) + jo * ks;
        let root = (b * b - 4.0 * jo * jc * kg * ks).sqrt();
        // The small root without the cancellation of b - root.
        let lambdas = [2.0 * kg * ks / (b + root), (b + root) / (2.0 * jo * jc)];
        lambdas
            .map(|l| {
                let (w, phi) = (l.sqrt(), (ks - l * jc) / ks);
                let (damper, mass) = (cg * phi * phi + cs * (phi - 1.0).powi(2), jo * phi * phi + jc);
                Mode { hz: w / std::f64::consts::TAU, damping: damper / (2.0 * w * mass) }
            })
            .to_vec()
    }

    /// The telescope as drawn with the platform's centre at p: the outer tube down from the upper joint and the inner
    /// shaft up from the lower one, each as long as the shortest shaft less 50 mm (they overlap), with their widths.
    fn telescope(&self, p: V3) -> [(V3, V3, f64); 2] {
        let (upper, lower) = self.shaft.joints(p);
        let (length, ..) = self.shaft.geometry(p);
        let u: V3 = std::array::from_fn(|k| (lower[k] - upper[k]) / length);
        let part = (self.shaft.min_length - 0.05).min(length);
        [
            (upper, std::array::from_fn(|k| upper[k] + part * u[k]), TUBE_WIDTH),
            (lower, std::array::from_fn(|k| lower[k] - part * u[k]), INNER_WIDTH),
        ]
    }

    /// The telescope's tube and inner shaft as collision capsules, each of half its width along the segment drawn.
    fn shaft_capsules(&self, p: V3) -> Vec<sim_core::Capsule> {
        self.telescope(p)
            .into_iter()
            .map(|(from, to, width)| sim_core::Capsule { from, to, radius: width / 2.0 })
            .collect()
    }
}

/// The telescope's outer tube and inner shaft as drawn and as collision capsules (twice their radius), m.
const TUBE_WIDTH: f64 = 0.03;
const INNER_WIDTH: f64 = 0.016;
/// The tool motor and its gearbox on the base's axis as drawn and as collision boxes (centre and size, m).
const MOTOR_BOX: sim_core::Aabb = sim_core::Aabb { centre: [0.0, 0.0, 0.16], size: [0.09, 0.09, 0.12] };
const GEARBOX_BOX: sim_core::Aabb = sim_core::Aabb { centre: [0.0, 0.0, 0.065], size: [0.08, 0.08, 0.05] };

impl Machine for Delta4 {
    fn own_legs(&self) -> bool {
        true
    }
    fn leg_lines(&self, tool: &[f64]) -> Vec<sim_core::Leg> {
        self.arms.leg_lines(&tool[..3])
    }
    /// The D3's, plus the tool's turn (tool, gripper, payload and the shaft's spin) and its rotor about z.
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        let mut f = self.arms.frame_momentum(&s[..self.n3])?;
        sim_components::base::add_spin(&mut f, [0.0, 0.0, 1.0], self.tool_inertia(), self.turn(s).1);
        sim_components::base::add_spin(&mut f, [0.0, 0.0, 1.0], self.tool.rotor_inertia, self.rotor(s).1);
        sim_components::base::add_spin(&mut f, [0.0, 0.0, 1.0], self.out_inertia, self.gear_out(s).1);
        Some(f)
    }
    /// The arms' (the D3's): the tool turns about the platform's centre.
    fn speed_momenta(
        &self,
        s: &[f64],
        speeds: &[usize],
        nu: Option<&[f64; 6]>,
        out: &mut [[f64; 6]],
        turning: &mut [f64],
    ) -> bool {
        self.arms.speed_momenta(&s[..self.n3], speeds, nu, out, turning)
    }
    /// The arms' (the D3's), the turn, its rotor and its gearbox's output.
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        if !self.arms.speed_mass(&s[..self.n3], speeds, out) {
            return false;
        }
        let inertia = if self.elastic { 0.0 } else { self.tool.reflected_inertia() };
        let mut add = |at: usize, m: f64| {
            if let Some(k) = speeds.iter().position(|s| *s == self.n3 + at) {
                out[k * (speeds.len() + 1)] += m;
            }
        };
        add(1, self.tool_inertia() + inertia);
        if self.elastic {
            add(3, self.tool.rotor_inertia);
            if self.has_body() {
                add(6, self.out_inertia);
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

    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        self.arms.inverse(&tool[..3], &mut motors[..3]);
        motors[3] = self.tool.ratio() * tool[3];
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        self.arms.forward(&motors[..3], &mut tool[..3]);
        tool[3] = motors[3] / self.tool.ratio();
    }

    /// The arms' state (the D3's), then the turn and its speed, the rotor's angle and speed (elastic) and the brake.
    fn state_len(&self) -> usize {
        self.n3 + if self.elastic { 5 } else { 3 } + if self.has_body() { 2 } else { 0 }
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        self.arms.equilibrium(&tool[..3], state, &mut torque[..3]);
        // Nothing holds the turn at rest: no weight turns it.
        let gear = &self.tool.gearbox;
        // Ahead of the tool by the transmission error alone (0 without one).
        let ahead = if self.elastic { gear.static_twist_at(tool[3], 0.0) - gear.static_twist(0.0) } else { 0.0 };
        let rotor = self.tool.ratio() * (tool[3] + ahead);
        state.extend([tool[3], 0.0]);
        if self.elastic {
            state.extend([rotor, 0.0]);
        }
        state.push(0.0);
        if self.has_body() {
            state.extend([tool[3], 0.0]);
        }
        torque[3] = self.tool.ripple.invert(0.0, rotor);
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let n = self.n3;
        self.arms.derivatives(&s[..n], &torque[..3], &mut out[..n]);
        self.tool_rates(s, torque[3], &mut out[n..]);
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.arms.tool_state(&s[..self.n3], &mut pos[..3], &mut vel[..3]);
        (pos[3], vel[3]) = self.turn(s);
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let n = self.n3;
        self.arms.set_tool_velocity(&mut s[..n], &vel[..3]);
        s[n + 1] = vel[3];
        if self.elastic {
            s[n + 3] = self.tool.ratio() * vel[3];
        }
        if self.has_body() {
            s[n + 6] = vel[3];
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.arms.motor_state(&s[..self.n3], &mut pos[..3], &mut vel[..3]);
        (pos[3], vel[3]) = self.rotor(s);
    }

    /// The arms' (the D3's), and the turn's J_c c'' / i + J_rotor i c''.
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        self.arms.feedforward_torque(&pos[..3], &acc[..3], &mut out[..3]);
        let i = self.tool.ratio();
        out[3] = (self.tool_inertia() + self.out_inertia) * acc[3] / i + self.tool.rotor_inertia * i * acc[3];
    }
    /// The arms' with the speed (the D3's, loss-free: without the telescope's friction), the turn's as without it.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        self.arms.feedforward_torque_moving(&pos[..3], &vel[..3], &acc[..3], &mut out[..3]);
        let i = self.tool.ratio();
        out[3] = (self.tool_inertia() + self.out_inertia) * acc[3] / i + self.tool.rotor_inertia * i * acc[3];
    }

    /// The arms' (the D3's, the telescope's sliding included), and the turn's: the tool bearing's friction f(c') through
    /// the gearbox, f / (i loss), plus the tool motor shaft's at i c'.
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        self.arms.steady_friction(&pos[..3], &vel[..3], &mut out[..3]);
        let (j, w) = (&self.tool, vel[3]);
        let bearing = j.friction.torque(w);
        out[3] = j.shaft.torque(j.ratio() * w) + bearing / (j.ratio() * j.gearbox.loss_factor(bearing, w));
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.arms.energy(&s[..self.n3]) + self.tool_energy(s).iter().sum::<f64>()
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
        self.arms.set_payload_attached(attached);
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
        self.arms.set_payload_share(share);
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
        self.arms.set_brake_engaged(engaged);
    }
    /// The arms' stops (the tool's turn has none).
    fn substeps_wanted(&self, s: &[f64], torque: &[f64], dt: f64, substeps: u32) -> u32 {
        self.arms.substeps_wanted(&s[..self.n3], &torque[..3], dt, substeps)
    }
    /// The push on x, y and z goes to the arms (the D3's, at the platform); the torque about c turns the tool.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.turn_push = force[3];
        self.arms.set_tool_force(&force[..3])
    }

    fn fall(&mut self, s: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        self.arms.fall(&s[..self.n3], dt, around);
    }
    /// The arms' gearboxes, then the tool's: their hysteresis states move on to where the step ended.
    fn after_step(&mut self, s: &mut [f64], dt: f64) {
        self.arms.after_step(&mut s[..self.n3], dt);
        if self.elastic {
            let ((c, _), (rotor, _)) = (self.gear_out(s), self.rotor(s));
            self.tool.gearbox.commit(rotor, c);
        }
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        let tool = (3, &self.tool.gearbox.loose);
        self.arms.loose().into_iter().chain([tool]).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        self.arms.loose_mut().into_iter().chain([&mut self.tool.gearbox.loose]).collect()
    }
    /// The arms' and the rods' (the D3's); a loose platform's tilt leaves the tool's turn alone.
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        self.arms.fault_parts()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        self.arms.set_fault(part, kind, severity)
    }
    fn fault_event(&mut self, state: &mut [f64], part: &str, kind: &str, severity: f64) {
        self.arms.fault_event(&mut state[..self.n3], part, kind, severity);
    }
    fn breakage(&self) -> Vec<f64> {
        self.arms.breakage()
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.arms.set_breakage(breakage);
    }
    fn loose_states(&self) -> Option<usize> {
        self.arms.loose_states()
    }

    /// The arms' gearboxes, then the tool's.
    fn memory(&self) -> Vec<f64> {
        [self.arms.memory(), self.tool.gearbox.anchor.to_vec()].concat()
    }
    fn set_memory(&mut self, memory: &[f64]) {
        let arms = memory.len().saturating_sub(2);
        self.arms.set_memory(&memory[..arms]);
        sim_components::mech::Gearbox::set_anchors([&mut self.tool.gearbox], &memory[arms..]);
    }

    /// The arms' three gearboxes, then the tool's.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        self.arms.set_part_temperatures(&rises[..rises.len().min(3)]);
        if let (Some(law), Some(rise)) = (&self.thermal, rises.get(3))
            && !self.tool.gearbox.is_coupling()
        {
            self.tool.gearbox.efficiency = law.gearbox_efficiency(*rise);
            self.tool.shaft.set_oil(law.viscosity_factor(*rise));
        }
    }

    /// The arms' modes (the D3's) and the tool's torsion (`tool_mode`), lowest first.
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        let mut out = self.arms.modes(&tool_pose[..3]);
        out.extend(self.tool_mode());
        out.extend(self.body_modes().into_iter().skip(1));
        out.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        out
    }
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        let mut out = self.arms.mode_shapes(&tool_pose[..3]);
        out.iter_mut().filter(|(_, s)| !s.is_empty()).for_each(|(_, s)| s.resize(self.state_len(), 0.0));
        let turns = self.tool_mode().into_iter().chain(self.body_modes().into_iter().skip(1));
        out.extend(turns.map(|mode| {
            let mut shape = vec![0.0; self.state_len()];
            shape[self.n3] = 1.0;
            if self.has_body() {
                // phi of `body_modes`, the gearbox's output against the tool.
                let l = (std::f64::consts::TAU * mode.hz).powi(2);
                shape[self.n3 + 5] = (self.k_shaft - l * self.tool_inertia()) / self.k_shaft;
            }
            (mode, shape)
        }));
        out.sort_by(|a, b| a.0.hz.total_cmp(&b.0.hz));
        out
    }
    /// The arms' (the D3's) and, with effects.joint_elasticity, the tool's gearbox spring between its rotor and the rest
    /// of its rigid inertia; the shaft's torsion is left out.
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        if !self.elastic {
            return Vec::new();
        }
        let mut out = self.arms.trains(&tool_pose[..3]);
        out.resize(3, None);
        out.push(self.tool.train(sim_components::control::rigid_inertias(self, tool_pose)[3]));
        out
    }
    /// The arms' lowest mode, which an input shaper on the path is for; the tool's torsion is in `modes`.
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.arms.resonance_hz(&tool_pose[..3])
    }
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        let (hz, mut shape) = self.arms.mode_shape(&tool_pose[..3])?;
        shape.resize(self.state_len(), 0.0);
        Some((hz, shape))
    }

    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        if tool.len() != 4 {
            return Some("error-target-out-of-range");
        }
        if let Some(why) = self.arms.unreachable(&tool[..3], slack) {
            return Some(why);
        }
        let (length, beta, _) = self.shaft.geometry([tool[0], tool[1], tool[2]]);
        if length < self.shaft.min_length - slack || length > self.shaft.max_length + slack {
            return Some("error-delta-shaft-stroke");
        }
        (beta > self.shaft.max_angle).then_some("error-delta-cardan-angle")
    }

    fn condition(&self, tool: &[f64]) -> Option<f64> {
        self.arms.condition(&tool[..3])
    }

    fn setpoint_slack(&self) -> f64 {
        self.arms.setpoint_slack()
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let arms = self.arms.signal_infos();
        let (base, effects) = arms.split_at(self.arm_base_signals);
        let mut out = base.to_vec();
        out.push(SignalInfo::new("tool.angle", "group-tool", "quantity-tool-angle", "rad"));
        out.push(SignalInfo::new("gearbox.4.output_torque", "motor-tool", "quantity-gearbox-torque", "N m"));
        out.push(SignalInfo::new("shaft.length", "group-shaft", "quantity-shaft-length", "m"));
        out.push(SignalInfo::new("shaft.cardan_angle", "group-shaft", "quantity-cardan-angle", "rad"));
        out.push(SignalInfo::new("shaft.speed", "group-shaft", "quantity-shaft-speed", "rad/s"));
        out.extend_from_slice(effects);
        out.extend(TORQUE_PARTS.map(|part| {
            SignalInfo::new(format!("motor.4.torque_{part}"), "motor-tool", &format!("quantity-torque-{part}"), "N m")
        }));
        let gear = if self.tool.gearbox.is_coupling() {
            "quantity-coupling-loss-power"
        } else {
            "quantity-gearbox-loss-power"
        };
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}joint_4"), "group-tool", "quantity-friction-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}shaft_4"), "motor-tool", "quantity-shaft-friction-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}gearbox_4"), "motor-tool", gear, "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}telescope"), "group-shaft", "quantity-friction-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}other_4"), "loss-other", "quantity-power-given-off", "W"));
        out
    }

    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.arms.base_signals(&s[..self.n3], &torque[..3], out);
        let (c, w) = self.turn(s);
        let (length, beta, azimuth) = self.shaft.geometry(self.platform(s).0);
        out.extend([c, self.tool_gear_output(s, torque[3]), length, beta, w * cardan_speed_ratio(beta, c - azimuth)]);
    }

    /// The arms' effect signals with the tool's energy added to theirs, then the tool motor's torque parts and the
    /// tool's losses.
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let at = out.len() + self.arm_energy_at;
        self.arms.effect_signals(&s[..self.n3], &torque[..3], out);
        for (k, e) in self.tool_energy(s).into_iter().enumerate() {
            out[at + k] += e;
        }
        let j = &self.tool;
        let ((_, w), (_, speed)) = (self.turn(s), self.rotor(s));
        let mut rates = [0.0; 7];
        self.tool_rates(s, torque[3], &mut rates);
        let losses = self.tool_losses(s, torque[3]);
        let held = j.brake.torque(self.brake_engaged, speed, self.brake(s)).0;
        let parts = [
            ((self.tool_inertia() + j.reflected_inertia()) * rates[1] + self.out_inertia * rates[6]) / j.ratio(),
            0.0,
            j.shaft.torque(speed) + held + losses.gear_at_rotor + j.friction.torque(w) / j.ratio(),
        ];
        out.extend(parts);
        out.push(torque[3] - parts.iter().sum::<f64>());
        out.extend(losses.powers);
    }

    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.arms.loss_powers(&s[..self.n3], &torque[..3], out);
        out.extend(self.tool_losses(s, torque[3]).powers);
    }

    /// The arms' three gearboxes and the tool's (none on direct drives).
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        let mut out = self.arms.thermal_parts();
        if !self.tool.gearbox.is_coupling() {
            out.push(ThermalPart {
                id: "gearbox_4",
                kind: "gearbox",
                owner_key: "motor-tool",
                scene_part: "gearbox",
                scene_index: 3,
            });
        }
        out
    }

    /// The arms' (the D3's).
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<Arrow>) {
        self.arms.forces(&s[..self.n3], &torque[..3], out);
    }

    /// The D3's scene, then the tool's motor and gearbox in the base's centre, the telescope (outer tube from the upper
    /// joint, inner shaft from the lower), the two joints, and a bar under the platform turned with the tool.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        self.arms.scene(&s[..self.n3], out);
        let (p, _) = self.platform(s);
        let (c, _) = self.turn(s);
        let (rotor, speed) = self.rotor(s);
        let (upper, lower) = self.shaft.joints(p);
        let [(tube_from, tube_to, tube), (inner_from, inner_to, inner)] = self.telescope(p);
        // The motor stands on the base with its shaft down; its rotor's positive turn is the tool's, about z.
        let motor = Motor {
            size: [MOTOR_BOX.size[0], MOTOR_BOX.size[2], MOTOR_BOX.size[1]],
            // Up to the motor's flange, 10 mm over the box the collisions have.
            gearbox: Some([0.5 * GEARBOX_BOX.size[0], GEARBOX_BOX.size[2] + 0.01]),
            rotor,
            reversed: true,
            color: [0.9, 0.45, 0.1],
        };
        let (down, foot) = (draw::facing([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), [0.0, 0.0, 0.04]);
        draw::motor(&mut out.parts, motor, &down, foot);
        let plug = motor.plug(&down, foot);
        // Onto the plate beside the arms' cables.
        let [x, y, z] = self.arms.cable_box();
        let end = [0.8 * x, 0.8 * y, z];
        let mut way = plug.to_vec();
        way.extend(draw::led_round([1.2 * plug[1][0], 1.2 * plug[1][1], 0.15], end));
        draw::motor_cable(&mut out.parts, &way);
        // The telescope turns by the first joint's angle and hands the second joint the tool's turn again.
        let u = draw::unit(draw::sub(lower, upper));
        let (_, beta, azimuth) = self.shaft.geometry(p);
        let spun = azimuth + cardan(beta, c - azimuth);
        let upright = draw::facing([0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
        let bend = draw::about([-azimuth.sin(), azimuth.cos(), 0.0], -beta);
        let along = draw::compose(&bend, &upright);
        for (id, from, to, width, color) in [
            ("shaft-tube", tube_from, tube_to, tube, [0.7, 0.72, 0.75]),
            ("shaft-inner", inner_from, inner_to, inner, [0.5, 0.5, 0.52]),
        ] {
            out.parts.push(Part::new(id, Shape::Segment { to, width }, from, color).facing(along));
        }
        let dark = [0.25, 0.25, 0.28];
        for (at, way) in [(upper, 1.0), (lower, -1.0)] {
            // The cross between the yoke on the upright shaft and the one on the telescope.
            let cross = Shape::Box { size: [0.035, 0.035, 0.035] };
            out.parts.push(Part::new("cardan", cross, at, dark).facing(upright).turned(c));
            let yoke = Shape::Box { size: [0.04, 0.03, 0.02] };
            let place = draw::add(at, draw::scale(u, 0.022 * way));
            out.parts.push(Part::new("yoke", yoke, place, [0.55, 0.55, 0.6]).facing(along).turned(spun).seen());
        }
        // The lower joint's shaft goes through the platform to the tool.
        let shaft = Shape::Cylinder { radius: 0.008, length: lower[2] - p[2] + 0.025 };
        let middle = [lower[0], lower[1], 0.5 * (lower[2] + p[2] - 0.025)];
        out.parts.push(Part::new("tool-shaft", shaft, middle, [0.5, 0.5, 0.52]).facing(upright).turned(c).seen());
        // The gripper turns with the tool.
        let turned = draw::about([0.0, 0.0, 1.0], c);
        out.parts.iter_mut().filter(|p| p.id == "payload").for_each(|p| p.rot = draw::compose(&p.rot, &turned));
        let half = [0.06 * c.cos(), 0.06 * c.sin(), 0.0];
        let under = [p[0], p[1], p[2] - 0.025];
        out.parts.push(Part::new(
            "tool",
            Shape::Segment { to: std::array::from_fn(|k| under[k] + half[k]), width: 0.015 },
            std::array::from_fn(|k| under[k] - half[k]),
            [0.85, 0.75, 0.2],
        ));
        // The tool motor's speed after the arms' three (the D3's z label is not in rpm).
        let rpm = Label {
            pos: [0.0, 0.0, 0.3],
            owner_key: "motor-tool",
            value: speed * 60.0 / std::f64::consts::TAU,
            unit_key: "unit-rpm",
            decimals: 0,
        };
        let at = out.labels.iter().rposition(|l| l.unit_key == "unit-rpm").map_or(out.labels.len(), |i| i + 1);
        out.labels.insert(at, rpm);
    }

    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        self.arms.scene_point(&tool_pose[..3])
    }

    /// The D3's boxes (platform and payload) and the tool motor and its gearbox above the base's centre, where `scene`
    /// draws them (they stand still with the base).
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        let mut out = self.arms.collision_bodies(&s[..self.n3]);
        // The payload turns with the tool: the box round it is wider by |cos c| + |sin c|.
        let (sin, cos) = self.turn(s).0.sin_cos();
        let held = usize::from(!self.arms.is_loose(&s[..self.n3]));
        out.iter_mut().skip(held).for_each(|load| (0..2).for_each(|i| load.size[i] *= sin.abs() + cos.abs()));
        out.extend([MOTOR_BOX, GEARBOX_BOX]);
        out
    }
    fn collision_turns(&self, s: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        let held = usize::from(!self.arms.is_loose(&s[..self.n3]));
        let carried = self.arms.collision_bodies(&s[..self.n3]);
        let turn = |i: usize| if i < held { 0.0 } else { self.turn(s).0 };
        let mut out: Vec<_> = carried
            .iter()
            .enumerate()
            .map(|(i, b)| (b.size, sim_core::draw::about([0.0, 0.0, 1.0], turn(i))))
            .collect();
        out.extend([MOTOR_BOX, GEARBOX_BOX].map(|b| (b.size, sim_core::draw::about([0.0, 0.0, 1.0], 0.0))));
        out
    }

    /// The D3's capsules (forearm rods, upper arms) and the telescopic shaft between its joints.
    fn collision_capsules(&self, s: &[f64]) -> Vec<sim_core::Capsule> {
        let mut out = self.arms.collision_capsules(&s[..self.n3]);
        out.extend(self.shaft_capsules(self.platform(s).0));
        out
    }
}

#[cfg(test)]
mod tests;
