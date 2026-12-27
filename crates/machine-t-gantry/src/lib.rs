//! T-gantry: transformation, belt routing, assembly, scene description.
//!
//! Two fixed motors A (left) and B (right) at the ends of the X beam drive one belt. The belt ends are
//! clamped at the top of the Z axis and it runs around an idler at the bottom of the Z axis:
//!
//! clamp -> carriage idler -> motor A -> carriage idler -> Z-bottom idler -> carriage idler -> motor B
//! -> carriage idler -> clamp
//!
//! With pulley angles a and b after the gearbox: x = r/2 (a + b), z = r/2 (a - b).
//! Both motors the same way moves X, against each other moves Z.
//!
//! The two motor pulleys cut the belt into three sections of uniform tension:
//!
//! | section | from -> to            | geometric length      | belt fed in by |
//! | ------- | --------------------- | --------------------- | -------------- |
//! | 1       | clamp -> motor A      | const + x + z         | + r a          |
//! | 2       | motor A -> motor B    | const - 2 z           | - r a + r b    |
//! | 3       | motor B -> clamp      | const - x + z         | - r b          |
//!
//! Belt forces: Fx = T3 - T1, Fz = 2 T2 - T1 - T3, pulley A: r (T1 - T2), pulley B: r (T2 - T3).
//!
//! Belt speed past the idlers, as each idler sees it. The top of pulley A moves at vx + vz, the carriage
//! at vx, so belt passes the two upper carriage idlers at vz (it only follows the clamp up and down). The
//! lower run comes back from the pulleys at vx + vz and vx - vz against the carriage, so belt passes the
//! lower carriage idlers at 2 vx + vz (left) and 2 vx - vz (right), and the Z-bottom idler, which rises
//! with z, at 2 vx.

use sim_components::chain::{Short, generalized_eigen};
use sim_components::mech::{
    Belt, CableChain, Gearbox, HardStop, HoldingBrake, JUMP_STATES, Lugre, Ripple, SectionForce, ShaftFriction,
    ThermalFeedback, ToothJump, ToothMesh, drive_excitations, span_detuning, span_frequency, wrap_angle,
};
use sim_core::balance::{Balance, Balancer};
use sim_core::draw::Motor;
use sim_core::{
    Arrow, AxisInfo, BeltSection, Config, ConfigError, ENERGY_PARTS, FRICTION_SIGNALS, FrictionContact, LOSS_PREFIX,
    Label, Machine, MachineEntry, Mode, MotorInfo, Part, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "t-gantry",
    key: "machine-t-gantry",
    default_config: include_str!("../default.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: include_str!("../design.toml"),
    build,
    suite_configs,
};

const G: f64 = 9.80665;

/// A real machine as a config for `--config`: a Festo EXCT-30 with Siemens 1FK2 motors on SINAMICS S210.
pub const EXCT_30_CONFIG: &str = include_str!("../exct-30.toml");

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 13] = [
    "belt_damping",
    "guide_friction",
    "load_dependent_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "tooth_meshing",
    "temperature",
    "process_force",
    "holding_brake",
    "beam_vertical_mode",
];

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(TGantry::new(cfg)?))
}

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 9] = [
    "geometry.pulley_radius_m = 0.02",
    "belt.stiffness_ea_n = 500000.0",
    "belt.mass_kg_m = 0.1",
    "tool_flex.z_axis_bending_stiffness_nm2 = 14000.0",
    "beam.bending_stiffness_nm2 = 84000.0",
    "beam.mass_kg_m = 3.5",
    "ratings.belt_max_tension_n = 1500.0",
    "ratings.guide_max_load_n = 2000.0",
    "ratings.guide_dynamic_load_rating_n = 5000.0",
];

/// The shipped config with `HAND_VALUES`, without what `by_hand` leaves out.
pub fn hand_config() -> Config {
    let mut cfg = sim_core::testkit::by_hand(ENTRY.config());
    HAND_VALUES.iter().chain(&sim_core::testkit::HAND_DRIVE_TRAIN).for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    // It loses nothing, but the references have a straight beam; a config that wants it switches it on.
    cfg.set_text("effects.beam_sag = false").unwrap();
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    cfg.set_text("frame.damping_n_s_m = 0.0").unwrap();
    cfg.set_text("tool_flex.damping_n_s_m = 0.0").unwrap();
    cfg.set_text("idler.friction_nm = 0.0").unwrap();
    cfg.set_text("cable_chain.drag_n = 0.0").unwrap();
    cfg.set_text("hard_stop.damping_n_s_m = 0.0").unwrap();
    cfg.set_text("beam.damping_ratio = 0.0").unwrap();
    cfg
}

/// Loss-free rigid reference, loss-free full model, and the full model with the loss-free parts of the
/// belt details and loads on top.
fn suite_configs() -> Vec<Config> {
    let mut rigid = lossless_config();
    rigid.set_text("effects.belt_stretch = false").unwrap();
    let mut loaded = lossless_config();
    for effect in [
        "belt_tooth_stiffness",
        "idlers",
        "cable_chain",
        "part_heating",
        "thermal_feedback",
        "belt_tooth_jump",
        "belt_span_vibration",
        "belt_wrap",
    ] {
        loaded.set_text(&format!("effects.{effect} = true")).unwrap();
    }
    vec![rigid, lossless_config(), loaded]
}

pub struct TGantry {
    elastic: bool,
    r: f64,
    /// Unstretched belt fed per radian of pulley. The pulley radius holds at pretension, where the
    /// belt is already stretched, so that the kinematics are exact for an evenly tensioned belt.
    r_mat: f64,
    span_min: f64,
    z_com_drop: f64,
    z_tool_drop: f64,
    guide_spacing: f64,
    m_carriage: f64,
    m_z_axis: f64,
    m_payload: f64,
    j_rotor: f64,
    /// Pulley inertia including its share of the belt mass.
    j_pulley: f64,
    /// The belt lumped on each motor pulley, J = mu L / 2 r^2 (in `j_pulley`): its energy at the pulley's speed, not a spin
    /// about the pulley (the runs carry the belt's angular momentum, `belt_angular`).
    j_lump: f64,
    g: f64,
    belt: Belt,
    /// Unstretched belt per section at x = z = 0 with the pulleys at angle 0.
    mat0: [f64; 3],
    /// The belt's two ends in their clamps on the Z axis, section 1's and 3's (section 2 runs from pulley to pulley: its
    /// entry stays sound).
    clamps: [sim_core::Loose; 3],
    friction_x: Lugre,
    friction_z: Lugre,
    shaft: [ShaftFriction; 2],
    ripple: Ripple,
    mesh: ToothMesh,
    gearbox: Gearbox,
    /// The gearbox of each motor: `gearbox` with its own efficiency once that follows its temperature
    /// (effects.thermal_feedback).
    gears: [Gearbox; 2],
    /// With effects.thermal_feedback: the law, and the X and Z guides' viscous coefficients at the reference temperature.
    thermal: Option<(ThermalFeedback, [f64; 2])>,
    /// With effects.belt_tooth_jump (elastic model only): the law, and the energy the last step's jumps took, J/s.
    jump: Option<ToothJump>,
    jump_loss: f64,
    /// A fault (`set_fault`): the belt sections that have torn, which pull on nothing and hold no energy. Elastic model.
    cut: [bool; 3],
    /// With effects.belt_span_vibration: the belt's mass per metre, for the spans' string frequencies.
    span_mass: Option<f64>,
    /// With effects.belt_wrap: the carriage idlers' radius, for the belt's wrap at the motor pulleys (`belt_wraps`).
    wrap_idler: Option<f64>,
    /// The idlers' radius (`idler.radius_m`), where the belt's runs lie (`belt_angular`).
    idler_radius: f64,
    /// The first moment of the belt's runs with both axes at 0 (`belt_pieces`).
    belt_at_zero: [f64; 2],
    frame: Option<Frame>,
    flex: Option<ToolFlex>,
    /// With effects.beam_sag: the X beam sagging under the carriage.
    beam: Option<Beam>,
    /// Idler inertia as mass on [X, Z]: with m = J / r^2 per idler and the belt speeds of the module
    /// comment, 1/2 m (2 vz^2 + (2 vx + vz)^2 + (2 vx - vz)^2 + (2 vx)^2) = 1/2 (12 m) vx^2 + 1/2 (4 m) vz^2.
    m_idlers: [f64; 2],
    balance: Balance,
    /// One idler's inertia over its radius, kg m (0 with the effect off): the idlers' angular momentum is this times the
    /// belt's speed past them over their radius (`idler_angular`).
    idler_spin: f64,
    /// Belt force that one idler's bearing friction takes, and the belt speed below which it fades out.
    idler_drag: f64,
    idler_smoothing: f64,
    chain: CableChain,
    /// Force on the tool in [X, Z] while the cycle dwells.
    process: [f64; 2],
    dwelling: bool,
    /// What the process adds to `process` along a path's feed move (`Machine::set_feed_force`), N.
    feed_force: Option<[f64; 2]>,
    /// An obstacle's push on the contact coordinates (`Machine::set_tool_force`): the tool's [X, Z], or with the lean the
    /// elastic model's `coordinates`. Held until changed.
    push: Short<f64, MAX_COORDINATES>,
    /// The forces between the carriages and their rails or belts (`Machine::set_axis_force`), along x and z.
    axis_push: [f64; 2],
    stops: HardStop,
    /// Holding brake of one motor shaft.
    brake: HoldingBrake,
    brake_engaged: bool,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    axes: [AxisInfo; 2],
    motors: [MotorInfo; 2],
}

struct Frame {
    mass: f64,
    stiffness: f64,
    damping: f64,
}

/// The Z axis leaning against the carriage: its centre of mass moves sideways by u against a spring.
/// The guide gives way sideways (lateral) and in tilt; a force at the distance h from the carriage
/// tilts with the arm h, so the compliance at the centre of mass is 1 / lateral + h^2 / tilt. With
/// effects.z_axis_bending the Z axis bends too, a cantilever from the carriage of bending stiffness EI: h^3 / (3 EI)
/// more at its centre of mass, and a force there moves the tool, at h_t, by h^2 (3 h_t - h) / (6 EI). With
/// effects.tool_flex off the guide is rigid (infinite stiffnesses) and the Z axis only bends.
struct ToolFlex {
    lateral: f64,
    tilt: f64,
    damping: f64,
    ei: f64,
    /// How far the belt's two upper vertical runs (sections 1 and 3) reach the clamp to either side of the Z axis's line,
    /// m (`TGantry::lean_offset`).
    belt_offset: f64,
    /// How far the Z axis goes to either side before its spring holds it (`tool/loose_on_flange`), m: now and at severity 1.
    play: f64,
    play_at_full: f64,
}

impl ToolFlex {
    /// The part of the lean `u` that lies in the play, which strains nothing.
    fn idle(&self, u: f64) -> f64 {
        u.clamp(-self.play, self.play)
    }
}

/// The X beam between the posts (effects.beam_sag, effects.beam_vertical_mode): a simple span of `span` m and bending
/// stiffness `ei` N m^2, the carriage `start` m from the left post at x = 0. The carriage and the Z axis with what it
/// carries, m g, sag it under the carriage at a by m g a^2 b^2 / (3 EI L) (`beam::span_compliance`), which lowers the tool.
/// With `mode` the beam is not quasi-static: its deflection under the carriage w is a state (`BeamMode`).
struct Beam {
    span: f64,
    start: f64,
    ei: f64,
    mode: Option<BeamMode>,
    /// The beam's own weight, N/m, for its stress.
    own_weight: f64,
    ratings: sim_components::beam::BeamRatings,
}

/// The beam's first vertical mode with the carriage on it (effects.beam_vertical_mode), one more coordinate w, the
/// beam's deflection under the carriage, down. Its shape is the beam's static deflection under a point load at the
/// carriage, taken to 1 under it: stiffness k = 1 / `span_compliance` (so that m g / k is the quasi-static sag, exactly),
/// modal mass M = mu integral of the shape squared (`Beam::modal_mass`: 17 / 35 mu L in the middle) and the damping
/// c = 2 zeta sqrt(k (m_c + m_z + M)), so that zeta is the mode's damping ratio with the carriage on the beam. The carriage, the Z axis and the payload move with w (mass m_c + m_z + M; the Z axis's own z is
/// relative to the carriage, so its speed over ground is z' - w'), so a Z move's acceleration drives it, and the carriage's
/// weight, riding along the beam, drives it as k(x) changes (V = 1/2 k(x) w^2 - m g w, a force on x of -1/2 k' w^2).
/// The Lagrangian keeps T = 1/2 M(x) w'^2 and drops what the shape's change with x adds: the coupling 1/2 M' w x' w'
/// (w / L = 5e-5 of the kept terms at the 59 um sag) and 1/2 mu integral of (phi_x w x')^2 (1e-9). The belt rides on w
/// too (`belt_on_beam`, since 21 November 2026): its vertical runs, mu (4 s + 2 sz) = 0.16 kg, go down with the carriage
/// whole (their speed over ground z' - w' as the Z axis's), and its horizontal runs, from the posts' pulleys to the
/// carriage's idlers, tilt with it: a third of them, 0.087 kg, in the kinetic energy, half in the weight. That lowers
/// the mode by 0.93 % (59.32 to 58.77 Hz in the middle). The runs' lengths change with w only to second order (w^2 / 2l),
/// which is left out.
struct BeamMode {
    mass_per_m: f64,
    damping_ratio: f64,
}

impl Beam {
    /// The carriage's distance from the left post at x, kept off the posts where the span's stiffness is infinite.
    fn at(&self, x: f64) -> f64 {
        (self.start + x).clamp(1e-3 * self.span, (1.0 - 1e-3) * self.span)
    }
    /// The stiffness under the carriage at x, N/m.
    fn stiffness(&self, x: f64) -> f64 {
        1.0 / sim_components::beam::span_compliance(self.ei, self.span, self.at(x))
    }
    /// The modal mass at x for the mass per metre `mu`: mu times the integral of the static shape squared, phi = 1 under
    /// the load at a (b = L - a): phi = s (L^2 - b^2 - s^2) / (2 a^2 b) left of it, mirrored right of it. With
    /// I(a, c) = integral over 0..a of s^2 (c - s^2)^2 = c^2 a^3 / 3 - 2 c a^5 / 5 + a^7 / 7:
    /// M = mu (I(a, L^2 - b^2) / (4 a^4 b^2) + I(b, L^2 - a^2) / (4 a^2 b^4)). In the middle 17 mu L / 35.
    fn modal_mass(&self, mu: f64, x: f64) -> f64 {
        let (a, l) = (self.at(x), self.span);
        let b = l - a;
        let i = |a: f64, c: f64| c * c * a.powi(3) / 3.0 - 2.0 * c * a.powi(5) / 5.0 + a.powi(7) / 7.0;
        mu * (i(a, l * l - b * b) / (4.0 * a.powi(4) * b * b) + i(b, l * l - a * a) / (4.0 * a * a * b.powi(4)))
    }
    /// The beam's own moments of its shape at x for the mass per metre `mu`, [mu integral of phi, mu integral of s phi]
    /// (s from the left post): its vertical momentum is the first times -w', and its points s along it move by -phi w.
    /// Left of the load int_0^a s (c - s^2) = c a^2 / 2 - a^4 / 4 and int_0^a s^2 (c - s^2) = c a^3 / 3 - a^5 / 5 over
    /// 2 a^2 b (c = L^2 - b^2); right of it the same in s' = L - s over 2 a b^2 (c = L^2 - a^2). In the middle 5 mu L / 8.
    fn shape_moments(&self, mu: f64, x: f64) -> [f64; 2] {
        let (a, l) = (self.at(x), self.span);
        let b = l - a;
        let (c_left, c_right) = (l * l - b * b, l * l - a * a);
        let (one, two) = (
            |a: f64, c: f64| c * a * a / 2.0 - a.powi(4) / 4.0,
            |a: f64, c: f64| c * a.powi(3) / 3.0 - a.powi(5) / 5.0,
        );
        let (left, right) = (2.0 * a * a * b, 2.0 * a * b * b);
        [
            mu * (one(a, c_left) / left + one(b, c_right) / right),
            mu * (two(a, c_left) / left + (l * one(b, c_right) - two(b, c_right)) / right),
        ]
    }
}

/// The slope of `f` at x by a central difference.
fn slope(f: impl Fn(f64) -> f64, x: f64) -> f64 {
    (f(x + 1e-6) - f(x - 1e-6)) / 2e-6
}

// Elastic state: positions [x, z, a, b, pa, pb, q, u, w], their rates, the friction states [sx, sz], the
// seconds a belt section has spent without tension, and the friction states of the two brakes.
// a, b: pulley angles. pa, pb: motor shaft angles. q: frame deflection in X; x is the carriage relative to
// the frame. u: the Z axis's centre of mass in X relative to the carriage. w: with effects.beam_vertical_mode the
// beam's deflection under the carriage, down (z is then relative to the carriage); 0 without derivative otherwise.
const X: usize = 0;
const Z: usize = 1;
const A: usize = 2;
const PA: usize = 4;
const Q: usize = 6;
const U: usize = 7;
const W: usize = 8;
const V: usize = 9;
const S: usize = 18;
const SLACK: usize = 20;
const BRAKE: usize = 21;
const N_ELASTIC: usize = 23;
// With effects.belt_tooth_jump the elastic state goes on with the slip states of pulley A, then of pulley B
// (`JUMP_STATES` each).
const JUMP: usize = N_ELASTIC;
// Rigid state: [x, z, vx, vz, sx, sz], and the deflections of the two brakes.
const RIGID_BRAKE: usize = 6;
const N_RIGID: usize = 8;
/// The most coordinates that carry mass in the elastic model: x, z, the sway q, the lean u and the beam's deflection w.
const MAX_COORDINATES: usize = 5;

impl TGantry {
    /// The rigid model at a steady speed: the guides at their steady level (loads at rest), the idlers and the cable
    /// chain give F_x and F_z against the motion; motor a's belt force carries (F_x + F_z) / 2 and b's (F_x - F_z) / 2,
    /// each through its gearbox, r / (i loss) (F + W) - r W / i with W = ±W_z / 2 the weight on Z (`z_weight`) on that
    /// belt force,
    /// plus the motor shaft's friction (with the gearbox's drag) at its speed. The loss factor is the one of what the
    /// gearbox passes, the weight with the friction, as in `rigid_solve`; the weight itself is the rigid feedforward's,
    /// its loss is here.
    /// `guide` gives a guide's force from its number, contact, speed and load scale: `steady_friction`'s or, with the
    /// bristles' state, `planned_friction`'s.
    fn friction_torques(
        &self,
        pos: &[f64],
        vel: &[f64],
        mut guide: impl FnMut(usize, &Lugre, f64, f64) -> f64,
        out: &mut [f64],
    ) {
        let (r, ratio, (vx, vz)) = (self.r, self.gearbox.ratio, (vel[0], vel[1]));
        let (scale_x, scale_z) = self.load_scales(pos[1], 0.0);
        let (idler_x, idler_z) = self.idler_friction(vx, vz);
        let fx = guide(0, &self.friction_x, vx, scale_x) + idler_x + self.chain_drag(vx);
        let fz = guide(1, &self.friction_z, vz, scale_z) + idler_z + self.balance.drag(1, pos[1], vz);
        let lift = self.z_load(pos[1]) / 2.0;
        let mut speed = [0.0; 2];
        self.inverse(vel, &mut speed);
        for (k, (force, weight)) in [((fx + fz) / 2.0, lift), ((fx - fz) / 2.0, -lift)].into_iter().enumerate() {
            let loss = self.gears[k].loss_factor((force + weight) * r, speed[k] / ratio);
            out[k] = self.shaft[k].torque(speed[k]) + r / ratio * ((force + weight) / loss - weight);
        }
    }

    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let axis = |id: &'static str, key: &'static str, stroke: f64| -> Result<AxisInfo, ConfigError> {
            Ok(AxisInfo {
                id,
                key,
                unit: "m",
                min: 0.0,
                max: stroke,
                max_vel: cfg.positive(&format!("axis.{id}.max_velocity_m_s"))?,
                max_acc: cfg.positive(&format!("axis.{id}.max_acceleration_m_s2"))?,
                max_jerk: cfg.positive(&format!("axis.{id}.max_jerk_m_s3"))?,
            })
        };
        let belt = Belt::from_config(cfg)?;
        let r = cfg.positive("geometry.pulley_radius_m")?;
        let frame = if cfg.bool("effects.frame_compliance")? {
            Some(Frame {
                mass: cfg.positive("frame.mass_kg")?,
                stiffness: cfg.positive("frame.stiffness_n_m")?,
                damping: cfg.non_negative("frame.damping_n_s_m")?,
            })
        } else {
            None
        };
        let (lean, bend) = (cfg.bool("effects.tool_flex")?, cfg.bool("effects.z_axis_bending")?);
        let flex = if lean || bend {
            let stiff =
                |on: bool, key: &str| Ok::<f64, ConfigError>(if on { cfg.positive(key)? } else { f64::INFINITY });
            Some(ToolFlex {
                lateral: stiff(lean, "tool_flex.lateral_stiffness_n_m")?,
                tilt: stiff(lean, "tool_flex.tilt_stiffness_nm_rad")?,
                damping: cfg.non_negative("tool_flex.damping_n_s_m")?,
                ei: stiff(bend, "tool_flex.z_axis_bending_stiffness_nm2")?,
                play: 0.0,
                play_at_full: sim_components::inject::law(cfg, "tool_play_at_full_m")?,
                belt_offset: if lean && cfg.bool("effects.belt_run_offset")? {
                    cfg.non_negative("tool_flex.belt_offset_m")?
                } else {
                    0.0
                },
            })
        } else {
            None
        };
        let vertical = cfg.bool("effects.beam_vertical_mode")?;
        let beam = if cfg.bool("effects.beam_sag")? || vertical {
            Some(Beam {
                span: cfg.positive("beam.span_m")?,
                start: cfg.non_negative("beam.carriage_at_zero_m")?,
                ei: cfg.positive("beam.bending_stiffness_nm2")?,
                mode: if vertical {
                    Some(BeamMode {
                        mass_per_m: cfg.positive("beam.mass_kg_m")?,
                        damping_ratio: cfg.non_negative("beam.damping_ratio")?,
                    })
                } else {
                    None
                },
                own_weight: cfg.positive("beam.mass_kg_m")? * sim_components::beam::G,
                ratings: sim_components::beam::BeamRatings::of(cfg)?,
            })
        } else {
            None
        };
        let on = |effect: &str, value: f64| -> Result<f64, ConfigError> {
            Ok(if cfg.bool(&format!("effects.{effect}"))? { value } else { 0.0 })
        };
        let idler_radius = cfg.positive("idler.radius_m")?;
        let shaft = ShaftFriction::from_config(cfg)?;
        // The gearbox's own inertia turns with the rotor.
        let j_rotor = cfg.positive("motor.rotor_inertia_kgm2")? + cfg.non_negative("gearbox.inertia_at_input_kgm2")?;
        let brake = HoldingBrake::from_config(cfg, j_rotor)?;
        let idler_mass = on("idlers", cfg.non_negative("idler.inertia_kgm2")? / (idler_radius * idler_radius))?;
        let mut m = Self {
            elastic: cfg.bool("effects.belt_stretch")?,
            r,
            r_mat: belt.rest_length(r),
            span_min: cfg.positive("geometry.span_min_m")?,
            z_com_drop: cfg.f64("geometry.z_com_drop_m")?,
            z_tool_drop: cfg.f64("geometry.z_tool_drop_m")?,
            guide_spacing: cfg.positive("geometry.guide_spacing_m")?,
            m_carriage: cfg.positive("mass.carriage_kg")?,
            m_z_axis: cfg.positive("mass.z_axis_kg")?,
            m_payload: if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 },
            j_rotor,
            j_pulley: cfg.positive("pulley.inertia_kgm2")?,
            j_lump: 0.0,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            mat0: [0.0; 3],
            clamps: [sim_core::Loose { end: sim_core::LooseEnd::Clamp, ..Default::default() }; 3],
            friction_x: Lugre::from_config(cfg, "friction_x")?,
            friction_z: Lugre::from_config(cfg, "friction_z")?,
            m_idlers: [12.0 * idler_mass, 4.0 * idler_mass],
            idler_spin: on("idlers", cfg.non_negative("idler.inertia_kgm2")? / idler_radius)?,
            idler_drag: on("idlers", cfg.non_negative("idler.friction_nm")? / idler_radius)?,
            idler_smoothing: shaft.smoothing * idler_radius,
            chain: CableChain::from_config(cfg)?,
            process: [
                on("process_force", cfg.f64("process.force_x_n")?)?,
                on("process_force", cfg.f64("process.force_z_n")?)?,
            ],
            dwelling: false,
            feed_force: None,
            push: Short::zeros(2),
            axis_push: [0.0; 2],
            stops: HardStop::from_config(cfg)?,
            brake,
            brake_engaged: false,
            shaft: [shaft.clone(), shaft],
            ripple: Ripple::from_config(cfg)?,
            mesh: ToothMesh::from_config(cfg)?,
            gearbox: Gearbox::from_config(cfg)?,
            gears: [Gearbox::from_config(cfg)?, Gearbox::from_config(cfg)?],
            thermal: match ThermalFeedback::from_config(cfg)? {
                Some(law) => Some((
                    law,
                    [cfg.non_negative("friction_x.viscous_n_s_m")?, cfg.non_negative("friction_z.viscous_n_s_m")?],
                )),
                None => None,
            },
            jump: None,
            cut: [false; 3],
            jump_loss: 0.0,
            span_mass: if cfg.bool("effects.belt_span_vibration")? {
                Some(cfg.positive("belt.mass_kg_m")?)
            } else {
                None
            },
            wrap_idler: if cfg.bool("effects.belt_wrap")? { Some(idler_radius) } else { None },
            idler_radius,
            belt_at_zero: [0.0; 2],
            frame,
            flex,
            beam,
            payload_share: 1.0,
            axes: [
                axis("x", "axis-x", cfg.positive("geometry.stroke_x_m")?)?,
                axis("z", "axis-z", cfg.positive("geometry.stroke_z_m")?)?,
            ],
            motors: [MotorInfo { id: "a", key: "motor-a" }, MotorInfo { id: "b", key: "motor-b" }],
            belt,
            balance: Balance::default(),
        };
        let geo = m.geo(0.0, 0.0);
        m.mat0 = geo.map(|g| m.belt.rest_length(g));
        m.gears.iter_mut().for_each(|g| g.loose.end = sim_core::LooseEnd::Pulley);
        if m.elastic {
            // Half the belt's mass is lumped on each motor pulley (below).
            m.jump = ToothJump::from_config(
                cfg,
                r,
                0.5 * m.belt.mass_per_m * (geo.iter().sum::<f64>() - 4.0 * m.belt.tooth_length),
            )?;
        }
        // Belt mass: the belt's horizontal runs move at pulley surface speed, so half of the free belt is lumped on each
        // pulley; what the vertical runs have more is `belt_mass`.
        m.j_lump = 0.5 * m.belt.mass_per_m * (geo.iter().sum::<f64>() - 4.0 * m.belt.tooth_length) * r * r;
        let runs = m.belt_pieces(0.0, 0.0, 0.0);
        m.belt_at_zero = std::array::from_fn(|k| runs.iter().map(|(m, at)| m * at[k]).sum());
        m.j_pulley += m.j_lump;
        Ok(m)
    }

    fn payload(&self) -> f64 {
        self.payload_share * self.m_payload
    }
    /// Everything that moves in Z: the vertical axis and what it carries.
    fn m_z(&self) -> f64 {
        self.m_z_axis + self.payload()
    }
    /// The weight the belt holds the Z axis up against: its own and that of the belt's vertical runs. Those hang from
    /// the clamp, s + z long down to the upper idlers, and from the lower idlers down to the Z bottom, s + sz - z long,
    /// so the belt's potential is mu g ((s + z)^2 - (s + sz - z)^2) + const = mu g (2 s + sz)(2 z - sz) + const, whose
    /// rate in z is mu (4 s + 2 sz) g (`belt_sway`'s cross mass, 0.16 kg by default), whatever x: the horizontal runs
    /// keep their heights. Up the runs the tension grows by mu g per metre, so the sections' tensions where they leave
    /// the pulleys hold it: 2 T2 - T1 - T3 = (m_z + mu (4 s + 2 sz)) g at rest.
    fn z_weight(&self) -> f64 {
        (self.m_z() + self.belt_sway().0) * self.g
    }
    /// `z_weight` at z less what a balancer takes of it.
    fn z_load(&self, z: f64) -> f64 {
        self.z_weight() - self.balance.force(1, z)
    }
    /// What the Z axis moves without lifting it: its idlers' spin and a counterweight, which goes down as Z goes up.
    fn idle_z(&self) -> f64 {
        self.m_idlers[1] + self.balance.inertia(1)
    }
    /// The carriage with the counterweight that rides on it.
    fn carriage(&self) -> f64 {
        self.m_carriage + self.balance.carried(0)
    }
    fn balance_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        if !self.balance.is_empty() {
            let (mut rate, v) = (vec![0.0; self.state_len()], if self.elastic { V } else { 2 });
            self.derivatives(s, torque, &mut rate);
            self.balance.signals(&s[..2], &s[v..v + 2], &rate[v..v + 2], out);
        }
    }
    /// What the balancer's friction takes, where it has some.
    fn balance_loss(&self, s: &[f64]) -> Option<f64> {
        let vz = if self.elastic { s[V + Z] } else { s[3] };
        self.balance.has_friction().then(|| self.balance.drag(1, s[Z], vz) * vz)
    }
    /// Everything that moves in X: the carriage and the whole Z axis on it.
    fn m_x(&self) -> f64 {
        self.carriage() + self.m_z()
    }
    /// Inertia per motor at the pulley: pulley plus rotor seen through the gearbox.
    fn j(&self) -> f64 {
        self.j_pulley + self.gearbox.ratio * self.gearbox.ratio * self.j_rotor
    }
    /// Both motors reflected onto one tool axis: 2 J / r^2.
    fn m_motors(&self) -> f64 {
        2.0 * self.j() / (self.r * self.r)
    }

    /// What the belt's kinetic energy has beyond the half of it lumped on each pulley, as a mass matrix on the carriage's
    /// speed vx along the beam and the Z axis's vz: (xx, xz) of T = 1/2 xx vx^2 + xz vx vz (zz stays at the lumps').
    ///
    /// Run by run along the belt path of the module comment, the carriage at s + x from motor A (at 0) and s + sx - x from
    /// motor B, the clamp s + z above the beam, the Z-bottom idler s + sz - z below it. Each straight run moves as a
    /// whole: across itself with the wheels at its ends, along itself at the belt's speed there, which keeps through
    /// each wrap relative to the wheel's own body. Over ground:
    ///
    /// | run                                   | length     | velocity (X, Z)     |
    /// | ------------------------------------- | ---------- | ------------------- |
    /// | 1: clamp down to upper left idler     | s + z      | (vx, vz)            |
    /// | 1: upper left idler to motor A        | s + x      | (vx + vz, 0)        |
    /// | 2: motor A to lower left idler        | s + x      | (-(vx + vz), 0)     |
    /// | 2: lower left idler down to Z bottom  | s + sz - z | (vx, 2 vx + vz)     |
    /// | 2: Z bottom up to lower right idler   | s + sz - z | (vx, -(2 vx - vz))  |
    /// | 2: lower right idler to motor B       | s + sx - x | (-(vx - vz), 0)     |
    /// | 3: motor B to upper right idler       | s + sx - x | (vx - vz, 0)        |
    /// | 3: upper right idler up to clamp      | s + z      | (vx, vz)            |
    ///
    /// (Belt material leaves the clamp at its speed (vx, vz): relative to the carriage it slides up at vz, so the upper
    /// left run moves at vx + vz, which is pulley A's surface speed, as x = r/2 (a + b), z = r/2 (a - b) say; the lower run
    /// comes back from A at -(vx + vz), 2 vx + vz past the carriage, which it keeps up the Z axis's left run; round the
    /// bottom idler, rising at vz, at 2 vx; down the right run at vz - 2 vx; and back to B at -(vx - vz).) So
    /// 2 T / mu = 2 (s + z)(vx^2 + vz^2) + 2 (s + x)(vx + vz)^2 + 2 (s + sx - x)(vx - vz)^2 + (s + sz - z)(10 vx^2 + 2 vz^2)
    ///           = L (vx^2 + vz^2) + 8 (s + sz - z) vx^2 + 4 (2 x - sx) vx vz,
    /// L = 8 s + 2 sx + 2 sz the free belt. The lumps, mu L / 2 r^2 on each pulley turning at (vx +- vz) / r, are
    /// 1/2 mu L (vx^2 + vz^2): what is left is xx = 8 mu (s + sz - z) (the X coefficient mu (L + 8 (s + sz - z)) in all)
    /// and the cross term 2 mu (2 x - sx) vx vz of T, xz = 2 mu (2 x - sx). (The 4 mu of the audit is that of 2 T / mu.)
    fn belt_mass(&self, x: f64, z: f64) -> (f64, f64) {
        let (mu, s) = (self.belt.mass_per_m, self.span_min);
        (8.0 * mu * (s + self.axes[1].max - z), 2.0 * mu * (2.0 * x - self.axes[0].max))
    }
    /// With effects.beam_vertical_mode: the belt's runs that ride on the beam's mode w (`BeamMode`), as (inertia,
    /// weight) in kg. The vertical runs, mu (4 s + 2 sz) (`belt_sway`'s cross mass), go down with w whole; the horizontal
    /// ones, mu (4 s + 2 sx) from the posts' pulleys to the carriage's idlers, tilt with it, their point at the share xi of
    /// the way to the carriage going down by xi w: a third of their mass in the kinetic energy, half in the weight and the
    /// first moment. Default gantry: 0.16 + 0.26 / 3 and 0.16 + 0.26 / 2. The weight sags the beam quasi-statically too
    /// (effects.beam_sag, `sag`).
    fn belt_on_beam(&self) -> (f64, f64) {
        let (mu, s, sx) = (self.belt.mass_per_m, self.span_min, self.axes[0].max);
        let (vertical, flat) = (self.belt_sway().0, mu * (4.0 * s + 2.0 * sx));
        (vertical + flat / 3.0, vertical + flat / 2.0)
    }

    /// The belt's runs when the frame sways at q' along X (effects.frame_compliance): everything on the frame sways with
    /// it, the belt too, so its speed over ground is the table's plus (q', 0). That adds q' mu sum(length x X speed) =
    /// mu (4 s + 2 sz) q' vx (the horizontal runs cancel; the vertical ones, 4 s + 2 sz long, move at vx) and
    /// 1/2 mu L q'^2: (cross, sway) = (mu (4 s + 2 sz), mu L). Constant, so they bring no speed terms.
    fn belt_sway(&self) -> (f64, f64) {
        let (mu, s, sx, sz) = (self.belt.mass_per_m, self.span_min, self.axes[0].max, self.axes[1].max);
        (mu * (4.0 * s + 2.0 * sz), mu * (8.0 * s + 2.0 * sx + 2.0 * sz))
    }
    /// The speed terms of `belt_mass`'s Lagrange equations at the carriage's speed vx along the beam and the Z axis's vz,
    /// as forces on the right side of the X and the Z equation. With dxx/dz = -8 mu and dxz/dx = 4 mu:
    /// d/dt dT/dvx - dT/dx = xx ax + xz az - 8 mu vz vx (the 4 mu vx vz of d xz / dt and of dT/dx cancel), and
    /// d/dt dT/dvz - dT/dz = xz ax + 4 mu vx^2 + 4 mu vx^2: (8 mu vx vz, -8 mu vx^2).
    fn belt_speed_terms(&self, vx: f64, vz: f64) -> (f64, f64) {
        let mu = self.belt.mass_per_m;
        (8.0 * mu * vx * vz, -8.0 * mu * vx * vx)
    }

    /// The elastic model's coordinates that carry mass, in the order of `elastic_mass`: x (the carriage on the frame), z,
    /// with effects.frame_compliance the frame's sway q, with a flexible Z axis its lean u.
    fn coordinates(&self) -> Short<usize, MAX_COORDINATES> {
        let mut at = Short::default();
        at.push(X);
        at.push(Z);
        if self.frame.is_some() {
            at.push(Q);
        }
        if self.flex.is_some() {
            at.push(U);
        }
        if self.vertical().is_some() {
            at.push(W);
        }
        at
    }

    /// The elastic model's mass matrix over `coordinates` at (x, z), row by row: T = 1/2 v' M v of all but the pulleys
    /// and rotors, which turn on their own states. With w = x' + q' the carriage's speed over ground:
    ///   1/2 (mc + chain) w^2 + 1/2 mz (w + u')^2 + 1/2 (mz + idlers' Z share) z'^2 + 1/2 mf q'^2 + 1/2 (idlers' X share) x'^2,
    /// exactly: the chain's moving run goes with the carriage over ground (w, and its growth m' of the Lagrange
    /// equations is in `elastic_derivatives`), but an idler's spin follows the belt's speed past the carriage (module
    /// comment), the difference of two speeds over ground in which the frame's sway q' cancels, so the idlers ride on x'.
    ///   and the belt's 1/2 xx x'^2 + xz x' z' + cross q' x' + 1/2 sway q'^2   (`belt_mass`, `belt_sway`)
    /// (without the lean mz rides on w). The derivatives, the energy, the modes and the frame's momentum all take this.
    fn elastic_mass(&self, x: f64, z: f64) -> Short<f64, { MAX_COORDINATES * MAX_COORDINATES }> {
        let at = self.coordinates();
        let n = at.len();
        let index = |coordinate: usize| at.iter().position(|&c| c == coordinate);
        let mut mass = Short::zeros(n * n);
        // v v' times `weight`, v given by the (coordinate, factor) of its non-zero entries; and a cross term.
        let add = |mass: &mut [f64], v: &[(usize, f64)], weight: f64| {
            for &(i, a) in v {
                for &(j, b) in v {
                    mass[i * n + j] += weight * a * b;
                }
            }
        };
        let cross = |mass: &mut [f64], i: usize, j: usize, value: f64| {
            mass[i * n + j] += value;
            mass[j * n + i] += value;
        };
        let mut carriage: Short<(usize, f64), 3> = Short::default();
        carriage.push((0, 1.0));
        if let Some(q) = index(Q) {
            carriage.push((q, 1.0));
        }
        add(&mut mass, &carriage, self.m_x() - self.m_z() + self.chain.mass(x).0);
        // The idlers spin with the belt's speed past the carriage, which the frame's sway does not change: x' alone.
        add(&mut mass, &[(0, 1.0)], self.m_idlers[0]);
        if let Some(u) = index(U) {
            carriage.push((u, 1.0));
        }
        add(&mut mass, &carriage, self.m_z());
        add(&mut mass, &[(1, 1.0)], self.m_z() + self.idle_z());
        let (xx, xz) = self.belt_mass(x, z);
        add(&mut mass, &[(0, 1.0)], xx);
        cross(&mut mass, 0, 1, xz);
        if let (Some(f), Some(q)) = (&self.frame, index(Q)) {
            let (belt_cross, belt) = self.belt_sway();
            add(&mut mass, &[(q, 1.0)], f.mass + belt);
            cross(&mut mass, 0, q, belt_cross);
        }
        // The beam's mode: the carriage, the Z axis and the payload move with w, the Z axis's z is relative to the carriage
        // (its speed over ground z' - w'), and the beam's own modal mass.
        // The belt's vertical runs move at z' - w' in Z with the Z axis (their x-speeds cancel: `belt_mass`'s table).
        if let Some(w) = index(W) {
            add(&mut mass, &[(w, 1.0)], self.carriage() + self.m_z() + self.beam_mode(x)[1] + self.belt_on_beam().0);
            cross(&mut mass, 1, w, -self.m_z() - self.belt_sway().0 + self.balance.coupling(1, 0));
        }
        mass
    }

    /// The small oscillations of the elastic model about the pose, lowest first, with each one's shape in the layout of
    /// the state: the generalised eigenvalues K v = w^2 M v over `coordinates`, x (the carriage on the frame), z, with
    /// effects.frame_compliance the frame's sway q, with a flexible Z axis its lean u. The pulleys are taken as held, so
    /// their inertia and the belt lumped on them are not in M; the belt's runs beyond the lumps are (`elastic_mass`).
    ///   V = 1/2 sum k_i (g_i . (x, z))^2 + 1/2 kf q^2 + 1/2 kz u^2, the belt's three sections, k_i = EA / l_i (l_i the
    ///   section's unstretched belt at rest there), with g_1 = (1, 1), g_2 = (0, -2), g_3 = (-1, 1) (the sections'
    ///   lengths change with x + z, -2 z, -x + z),
    /// so K_xx = k_1 + k_3, K_xz = k_1 - k_3, K_zz = k_1 + 4 k_2 + k_3. Each one's damping ratio is that of its shape v
    /// in the same coordinates, v'Cv / (2 w v'Mv), with C the belt's sections (`belt.damping_n_s_m` each, or with
    /// effects.belt_material_damping `belt.damping_time_s` k_i more) on the same g_i, `frame.damping_n_s_m` on q and
    /// `tool_flex.damping_n_s_m` on u; the cross terms of a damping that is not proportional are left out.
    ///
    /// K also carries what the lean's own dynamics have beyond the spring (second order in the deflection, exact at the
    /// pose): the Z axis hangs like a pendulum, its weight rising as it leans (`lean_weight_stiffness`), the belt runs'
    /// geometric stiffness (`lean_runs`, at the sections' tensions at rest) and the process force's vertical part riding
    /// the leaning axis (`rise_coefficients`: the tip rises by a u^2, V = -F_z a u^2) are on the lean's spring k: k_u(z).
    /// All of it changes with z, and so does the tip's travel per u, so at the lean u0 = tip F_x / k_u that the pose's
    /// sideways process force holds, K_uz = k_u' u0 - F_x tip' and K_zz = k_u'' u0^2 / 2 - F_x tip'' u0.
    /// With effects.beam_vertical_mode the beam's deflection w is a
    /// coordinate: V = 1/2 k(x) w^2 - m g w, so at the pose's w0 = m g / k: K_ww = k, K_xw = k' w0, K_xx += k'' w0^2 / 2;
    /// the tool moves by z - w in Z.
    fn modal(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        if !self.elastic {
            return Vec::new();
        }
        // At rest at the pose, as `equilibrium` has it: the Z axis on its belt above the beam's sag, each section's
        // unstretched belt what carries the weight; dT/dL = EA / l of `Belt::section` with l that belt.
        let (x, z) = (tool_pose[0], tool_pose[1] + self.sag(tool_pose[0]).0);
        let geo = self.geo(x, z);
        let rest = self.belt.static_material(&geo, &[0.0, self.z_load(z) / 2.0, 0.0], self.held().iter().sum());
        let at = self.coordinates();
        let n = at.len();
        let index = |coordinate: usize| at.iter().position(|&c| c == coordinate);
        // v v' times `weight`, v given by the (coordinate, factor) of its non-zero entries.
        let add = |matrix: &mut [f64], v: &[(usize, f64)], weight: f64| {
            for &(i, a) in v {
                for &(j, b) in v {
                    matrix[i * n + j] += weight * a * b;
                }
            }
        };
        let mass = self.elastic_mass(x, z);
        let (mut stiffness, mut damping) = (vec![0.0; n * n], vec![0.0; n * n]);
        // With the lean, sections 1 and 3 change with u by -+ the runs' offset (`lean_offset`).
        let offset = index(U).map(|u| (u, self.lean_offset(z)));
        let side = |sign: f64| offset.map(|(u, e)| (u, sign * e));
        let one: Vec<(usize, f64)> = [(0, 1.0), (1, 1.0)].into_iter().chain(side(-1.0)).collect();
        let three: Vec<(usize, f64)> = [(0, -1.0), (1, 1.0)].into_iter().chain(side(1.0)).collect();
        let sections = [one.as_slice(), &[(1, -2.0)], three.as_slice()];
        for (g, length) in sections.into_iter().zip(rest.iter().copied()) {
            let k = self.belt.ea / length;
            add(&mut stiffness, g, k);
            add(&mut damping, g, self.belt.damping + self.belt.damping_time * k);
        }
        if let (Some(f), Some(q)) = (&self.frame, index(Q)) {
            add(&mut stiffness, &[(q, 1.0)], f.stiffness);
            add(&mut damping, &[(q, 1.0)], f.damping);
        }
        if let (Some(f), Some(u)) = (&self.flex, index(U)) {
            add(&mut damping, &[(u, 1.0)], f.damping);
            let [process_x, process_z] = self.process_force();
            // The lean's own stiffness at height z: its spring, the weight's pendulum stiffness, the belt runs' geometric
            // stiffness (at the tensions of the pose) and the process force's vertical part on the tip's rise, so that
            // V = 1/2 k_u(z) u^2 - F_x tip(z) u. At the lean u0 = tip F_x / k_u that the pose's sideways process force
            // holds: K_uu = k_u, K_uz = k_u' u0 - F_x tip', K_zz = 1/2 k_u'' u0^2 - F_x tip'' u0 (central differences
            // over 1e-4 m).
            let tensions: [f64; 3] = std::array::from_fn(|i| self.belt.section(geo[i], rest[i], 0.0, 0.0).tension);
            let k_u = |z: f64| {
                let runs = self.lean_runs(z);
                self.flex_at(z).0 + self.lean_weight_stiffness(z) + (0..3).map(|i| tensions[i] * runs[i]).sum::<f64>()
                    - 2.0 * process_z * self.rise_coefficients(z)[0]
            };
            let (here, ahead, behind, step) = (k_u(z), k_u(z + 1e-4), k_u(z - 1e-4), 1e-4);
            let (u0, [dtip, ddtip]) = (self.flex_at(z).2 * process_x / here, self.tip_slope(z));
            let uz = (ahead - behind) / (2.0 * step) * u0 - process_x * dtip;
            stiffness[u * n + u] += here;
            stiffness[u * n + 1] += uz;
            stiffness[n + u] += uz;
            stiffness[n + 1] += 0.5 * (ahead - 2.0 * here + behind) / (step * step) * u0 * u0 - process_x * ddtip * u0;
        }
        if let (Some(w), Some(_)) = (index(W), self.vertical()) {
            let [k, _, c, dk, _] = self.beam_mode(x);
            let w0 = self.on_beam_weight() / k;
            let ddk = (self.beam_mode(x + 1e-4)[3] - self.beam_mode(x - 1e-4)[3]) / 2e-4;
            add(&mut stiffness, &[(w, 1.0)], k);
            add(&mut damping, &[(w, 1.0)], c);
            stiffness[w * n] += dk * w0;
            stiffness[w] += dk * w0;
            stiffness[0] += 0.5 * ddk * w0 * w0;
        }
        // Only modes the tool moves in, along X by x + q + tip u (`tool_state`) or along Z: one it stands still in is
        // neither seen nor shaped at the tool (it does at a single height, where tip u cancels x + q).
        let tip = self.flex_at(z).2;
        let moves_tool = |v: &[f64]| {
            let get = |c: usize| index(c).map_or(0.0, |i| v[i]);
            let largest = v.iter().fold(0.0, |a: f64, b| a.max(b.abs()));
            (get(X) + get(Q) + tip * get(U)).hypot(get(Z) - get(W)) > 1e-9 * largest
        };
        let mut pairs = generalized_eigen(&mass, &stiffness, n).unwrap_or_default();
        pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
        pairs
            .into_iter()
            .filter(|(w2, v)| *w2 > 0.0 && w2.is_finite() && moves_tool(v))
            .map(|(w2, v)| {
                let quadratic = |m: &[f64]| (0..n * n).map(|rc| v[rc / n] * m[rc] * v[rc % n]).sum::<f64>();
                let w = w2.sqrt();
                let damping = quadratic(&damping) / (2.0 * w * quadratic(&mass));
                let mut shape = vec![0.0; self.state_len()];
                for (c, value) in at.iter().zip(v) {
                    shape[*c] = value;
                }
                (Mode { hz: w / std::f64::consts::TAU, damping }, shape)
            })
            .collect()
    }

    /// How far a point at distance `d` below the carriage rises as the Z axis leans under a sideways force F at its
    /// centre of mass, `h` below the carriage, per F^2: 1/2 times the integral of theta(s)^2 ds over 0..d (a hanging bar
    /// turned by theta is shortened by theta^2 / 2 per length). theta(s) / F is the guide's tilt h / tilt plus the
    /// bending's F (h s - s^2 / 2) / EI up to the load (s' = clamp(s, 0, h)), constant beyond it; the integrand is a
    /// polynomial of degree 4, which the 3-point Gauss rule integrates exactly.
    fn lean_rise(&self, d: f64, h: f64) -> f64 {
        let Some(f) = &self.flex else { return 0.0 };
        let (a, b, hb) = (h / f.tilt, 1.0 / f.ei, h.max(0.0));
        let theta = |s: f64| {
            let s = s.clamp(0.0, hb);
            a + b * (hb * s - 0.5 * s * s)
        };
        let m = d.min(hb);
        let spread = 0.5 * 0.6_f64.sqrt();
        let inner: f64 = [(0.5 - spread, 5.0 / 18.0), (0.5, 8.0 / 18.0), (0.5 + spread, 5.0 / 18.0)]
            .iter()
            .map(|&(node, weight)| weight * m * theta(node * m).powi(2))
            .sum();
        0.5 * (inner + (d - m).max(0.0) * theta(hb).powi(2))
    }

    /// The weight's geometric stiffness of the lean: the Z axis's weight m_z g at its centre of mass rises by F^2
    /// `lean_rise` as the spring's force F = k u holds it out, V = m_z g F^2 r = 1/2 c u^2 with c = 2 k^2 m_z g r, the
    /// Z axis hanging like a pendulum (c > 0 where its centre of mass is below the carriage). 0 without the lean or gravity.
    fn lean_weight_stiffness(&self, z: f64) -> f64 {
        let (k, h) = (self.flex_at(z).0, self.z_com_drop - z);
        2.0 * k * k * self.m_z() * self.g * self.lean_rise(h, h)
    }

    /// d c / d z of `lean_weight_stiffness`, by central difference (the force on Z of the lean's weight term).
    fn lean_weight_rise_with_z(&self, z: f64) -> f64 {
        if self.flex.is_none() || self.g == 0.0 {
            return 0.0;
        }
        let step = 1e-6;
        (self.lean_weight_stiffness(z + step) - self.lean_weight_stiffness(z - step)) / (2.0 * step)
    }

    /// The spring that holds the Z axis upright at height z: (stiffness k at the centre of mass, dk/dz,
    /// tool-tip travel per u). All zero with the effect off.
    fn flex_at(&self, z: f64) -> (f64, f64, f64) {
        let Some(f) = &self.flex else { return (0.0, 0.0, 0.0) };
        let (h, h_tool) = (self.z_com_drop - z, self.z_tool_drop - z);
        let b = h.max(0.0);
        let k = 1.0 / (1.0 / f.lateral + h * h / f.tilt + b.powi(3) / (3.0 * f.ei));
        // The force k u shifts the guide by k u / lateral and tilts it by k u h / tilt, and bends the Z axis.
        (
            k,
            k * k * (2.0 * h / f.tilt + b * b / f.ei),
            k * (1.0 / f.lateral + h * h_tool / f.tilt + b * b * (3.0 * h_tool - b) / (6.0 * f.ei)),
        )
    }

    /// How the tool tip's travel per u (`flex_at`) changes with z: [d tip / dz, d2 tip / dz2] by central differences over
    /// 1e-4 m. The process force's sideways part works on tip(z) u, so it pushes on Z with F_x tip' u.
    fn tip_slope(&self, z: f64) -> [f64; 2] {
        let (step, tip) = (1e-4, |z: f64| self.flex_at(z).2);
        let (here, ahead, behind) = (tip(z), tip(z + step), tip(z - step));
        [(ahead - behind) / (2.0 * step), (ahead - 2.0 * here + behind) / (step * step)]
    }

    /// The weight on the beam under the carriage (N): the carriage, the Z axis with its payload and the belt's share riding
    /// on it (`belt_on_beam`; since 21 November 2026, 0.29 kg of 11.29 on the default gantry).
    fn on_beam_weight(&self) -> f64 {
        (self.carriage() + self.m_z() + self.belt_on_beam().1) * self.g
    }

    /// How far the carriage stands low on the beam in state `s`, m.
    fn beam_low(&self, s: &[f64]) -> f64 {
        match self.vertical() {
            _ if !self.elastic => 0.0,
            Some(_) => s[W],
            None => self.sag(s[X]).0,
        }
    }

    /// With effects.beam_sag: how far the beam sags under the carriage at x, and its rate of change with x.
    fn sag(&self, x: f64) -> (f64, f64) {
        let Some(beam) = &self.beam else { return (0.0, 0.0) };
        let weight = self.on_beam_weight();
        let at = |x: f64| weight * sim_components::beam::span_compliance(beam.ei, beam.span, beam.start + x);
        (at(x), (at(x + 1e-6) - at(x - 1e-6)) / 2e-6)
    }

    /// The beam's deflection under the carriage and, where its section modulus is known, the bending stress there: from
    /// the mode's spring force k w, or the weight on the beam where it only sags, and the beam's own weight.
    fn beam_signals(&self, s: &[f64], out: &mut Vec<f64>) {
        let Some(beam) = &self.beam else { return };
        let (deflection, force) = match self.vertical() {
            Some(_) => (s[W], beam.stiffness(s[X]) * s[W]),
            None => (self.sag(s[X]).0, self.on_beam_weight()),
        };
        out.push(deflection);
        out.extend(self.beam_stress(beam, force, s[X], beam.at(s[X])));
    }

    /// The beam's bending stress at its edges, `at` from its left post, Pa, with `force` on it under a carriage at `x`.
    fn beam_stress(&self, beam: &Beam, force: f64, x: f64, at: f64) -> Option<f64> {
        let moment = sim_components::beam::span_moment_at(force, beam.own_weight, beam.span, beam.at(x), at);
        beam.ratings.modulus.map(|w| moment / w)
    }

    /// With effects.beam_vertical_mode (elastic model): the beam and its mode, whose deflection w is a state.
    fn vertical(&self) -> Option<(&Beam, &BeamMode)> {
        let beam = self.beam.as_ref()?;
        if self.elastic { beam.mode.as_ref().map(|mode| (beam, mode)) } else { None }
    }

    /// How much lower the beam's point `x` along the drawing stands than without load, for a carriage at `cx` that hangs `w`
    /// lower, between posts at `posts`: a simple span's bending under a load (`Beam::modal_mass`), and straight on beyond
    /// the posts.
    fn beam_drop([left, right]: [f64; 2], cx: f64, w: f64, x: f64) -> f64 {
        let l = right - left;
        let a = (cx - left).clamp(1e-3 * l, (1.0 - 1e-3) * l);
        // `s` from the post on the load's side of the point, the load `a` from it.
        let phi = |s: f64, a: f64| {
            let c = l * l - (l - a) * (l - a);
            let scale = 2.0 * a * a * (l - a);
            if s < 0.0 { s * c / scale } else { s * (c - s * s) / scale }
        };
        w * if x <= left + a { phi(x - left, a) } else { phi(right - x, l - a) }
    }

    /// The beam mode at x: (stiffness k, modal mass M, damping c, dk/dx, dM/dx), 0 without the mode.
    fn beam_mode(&self, x: f64) -> [f64; 5] {
        let Some((beam, mode)) = self.vertical() else { return [0.0; 5] };
        let (k, mass) = (beam.stiffness(x), beam.modal_mass(mode.mass_per_m, x));
        // The key is the mode's damping ratio, the carriage and the Z axis on it.
        let riding = self.carriage() + self.m_z() + self.belt_on_beam().0;
        let damping = 2.0 * mode.damping_ratio * (k * (mass + riding)).sqrt();
        [k, mass, damping, slope(|x| beam.stiffness(x), x), slope(|x| beam.modal_mass(mode.mass_per_m, x), x)]
    }

    /// The beam mode's damping loss, W: c w'^2.
    fn beam_loss(&self, s: &[f64]) -> f64 {
        self.beam_mode(s[X])[2] * s[V + W].powi(2)
    }

    /// How far a point at the signed distance `d` below the carriage (above it where negative) is out sideways, per newton
    /// at the Z axis's centre of mass, `h` below the carriage: the guide's give 1 / lateral, the guide's tilt h d / tilt
    /// (a rigid bar, above the carriage too) and, below it, the cantilever's bending, (h d^2 / 2 - d^3 / 6) / EI up to the load
    /// and (h^2 d / 2 - h^3 / 6) / EI beyond (the angle h^2 / (2 EI) stays). At the tool, d = z_tool_drop - z, it is
    /// `flex_at`'s tip travel per u over k.
    fn lean_reach(&self, d: f64, h: f64) -> f64 {
        let Some(f) = &self.flex else { return 0.0 };
        let b = h.max(0.0);
        let bend = if d <= 0.0 {
            0.0
        } else if d <= b {
            0.5 * b * d * d - d.powi(3) / 6.0
        } else {
            0.5 * b * b * d - b.powi(3) / 6.0
        };
        1.0 / f.lateral + h * d / f.tilt + bend / f.ei
    }

    /// The belt runs' geometric stiffness (`lean_runs`): how much longer the Z axis's vertical runs get as it leans, to second
    /// order. A run goes from a carriage idler (at the carriage's height, where the guide tilts) to a point of the Z axis at
    /// the signed distance d below the carriage: the clamp (d = -(s + z), the upper runs of sections 1 and 3) or the bottom
    /// idler (d = s + sz - z, the two lower runs of section 2). Under the spring's force F = k u that point is out sideways
    /// by delta = F `lean_reach`(d) and has risen by F^2 `lean_rise`(d) along the Z axis, so the run of length |d| is longer
    /// by delta^2 / (2 |d|) - sign(d) rise: c = k^2 (reach^2 / |d| - 2 sign(d) lean_rise) per 1/2 u^2. A guide that only
    /// tilts turns the end about the run's other end and leaves the run as long as it was (reach = h d / tilt, rise =
    /// (h / tilt)^2 d / 2: c = 0); what is left is the guide's sideways give, 1 / lateral, and the Z axis's bending. The energy
    /// of the belt (its tension, its force on the lean and on Z, its damping) follows from the lengths. Zero without the
    /// leaning Z axis.
    fn lean_runs(&self, z: f64) -> [f64; 3] {
        if self.flex.is_none() {
            return [0.0; 3];
        }
        let (s, sz) = (self.span_min, self.axes[1].max);
        let (k, h) = (self.flex_at(z).0, self.z_com_drop - z);
        let run = |d: f64| k * k * (self.lean_reach(d, h).powi(2) / d.abs() - 2.0 * d.signum() * self.lean_rise(d, h));
        let upper = run(-(s + z));
        [upper, 2.0 * run(s + sz - z), upper]
    }

    /// The belt's upper vertical runs off the Z axis's line (`ToolFlex::belt_offset` e, to either side): the clamp, above
    /// the carriage where the leaning Z axis is a rigid bar turned by the guide's tilt theta = F h / tilt (F = k u the
    /// spring's force, h = z_com_drop - z), lifts the right run's end (section 3) by e theta and lowers the left one's
    /// (section 1): section 3 longer by e theta, section 1 shorter, first order in u. Per u: e k h / tilt (0 with a rigid
    /// guide or without the lean). The tensions then put the moment (T1 - T3) e theta' on the lean, the energy, modes and
    /// damping following from the lengths.
    fn lean_offset(&self, z: f64) -> f64 {
        let Some(f) = &self.flex else { return 0.0 };
        f.belt_offset * self.flex_at(z).0 * (self.z_com_drop - z) / f.tilt
    }

    /// How much longer `lean_runs` and `lean_offset` make the three belt sections at the state's lean u and height z, and
    /// the rate of that.
    fn lean_lengths(&self, s: &[f64]) -> ([f64; 3], [f64; 3]) {
        if self.flex.is_none() {
            return ([0.0; 3], [0.0; 3]);
        }
        let (u, z) = (s[U], s[Z]);
        let (c, ahead, behind) = (self.lean_runs(z), self.lean_runs(z + 1e-6), self.lean_runs(z - 1e-6));
        let (e, de) = (self.lean_offset(z), (self.lean_offset(z + 1e-6) - self.lean_offset(z - 1e-6)) / 2e-6);
        let side = [-1.0, 0.0, 1.0];
        let longer = std::array::from_fn(|i| 0.5 * c[i] * u * u + side[i] * e * u);
        let rate = std::array::from_fn(|i| {
            c[i] * u * s[V + U]
                + 0.5 * (ahead[i] - behind[i]) / 2e-6 * s[V + Z] * u * u
                + side[i] * (e * s[V + U] + de * s[V + Z] * u)
        });
        (longer, rate)
    }

    /// The tool's rise as the Z axis leans: the tip, `z_tool_drop - z` below the carriage, rises by (k u)^2 `lean_rise`
    /// (the leaning bar is shortened, the same rise as the weight's `lean_weight_stiffness` has). rho = a(z) u^2:
    /// [a, da/dz, d2a/dz2], 0 without the leaning Z axis.
    fn rise_coefficients(&self, z: f64) -> [f64; 3] {
        if self.flex.is_none() {
            return [0.0; 3];
        }
        let a = |z: f64| {
            let k = self.flex_at(z).0;
            k * k * self.lean_rise(self.z_tool_drop - z, self.z_com_drop - z)
        };
        let step = 1e-4;
        let (here, ahead, behind) = (a(z), a(z + step), a(z - step));
        [here, (ahead - behind) / (2.0 * step), (ahead - 2.0 * here + behind) / (step * step)]
    }

    /// The Z axis and what hangs from it, as `scene` draws them before the frame sways, and their lean: with
    /// effects.tool_flex they turn about the carriage so that the tool moves by its flex travel, `exaggeration` times
    /// (`Scene::exaggeration`; deflections are micrometres).
    fn hanging(&self, s: &[f64], exaggeration: f64) -> (Vec<Part>, f64) {
        let (x, z, span) = (s[0], s[1], self.span_min);
        let (y, cx, half) = (-0.05, span + x, 0.03);
        let (top, bottom) = (span + z, z - self.axes[1].max - span);
        let part = Part::new;
        let mut hanging = vec![
            part(
                "z-axis",
                Shape::Box { size: [0.04, 0.03, top - bottom] },
                [cx, y, (top + bottom) / 2.0],
                [0.78, 0.8, 0.84],
            ),
            part("clamp", Shape::Box { size: [0.09, 0.035, 0.03] }, [cx, y, top + 0.015], [0.85, 0.3, 0.2]),
            // The tool: drawn where `scene_point` says, at the carriage's place on the beam.
            part(
                "flange",
                Shape::Box { size: [0.07, 0.05, 0.02] },
                self.scene_point(&[x, z]).unwrap_or_default(),
                [0.3, 0.3, 0.33],
            ),
        ];
        if self.payload() > 0.0 {
            let load = Shape::Box { size: [0.1, 0.1, 0.1] };
            let load = part("payload", load, [cx, y, bottom - half - 0.072], [0.2, 0.7, 0.3]);
            sim_core::draw::gripper(&mut hanging, [cx, y, load.pos[2] + 0.06], &load, 0.03);
            hanging.push(load);
        }
        let hose =
            [[cx + 0.012, y - 0.022, top + 0.02], [cx + 0.012, y - 0.022, bottom], [cx, y - 0.02, bottom - 0.035]];
        sim_core::draw::hose(&mut hanging, &hose);
        sim_core::scene::idler(&mut hanging, [cx, bottom], y, half - 0.002, -2.0 * x / half);
        let u = if self.elastic { s[U] } else { 0.0 };
        let tool_arm = -self.scene_point(&[x, z]).unwrap_or_default()[2];
        let lean = (exaggeration * self.flex_at(z).2 * u / tool_arm.max(0.05)).clamp(-0.5, 0.5).asin();
        let (sin, cos) = lean.sin_cos();
        for p in &mut hanging {
            let turned = |p: [f64; 3]| [cx + (p[0] - cx) * cos - p[2] * sin, p[1], (p[0] - cx) * sin + p[2] * cos];
            p.pos = turned(p.pos);
            match &mut p.shape {
                Shape::Segment { to, .. } => *to = turned(*to),
                _ => p.angle += lean,
            }
        }
        (hanging, lean)
    }

    /// Whether an obstacle's push acts on the elastic model's coordinates themselves (`contact_state`): with the lean,
    /// whose parts stand back from the tool's point each by its own lever (the payload 0.06 m below the flange, the Z
    /// axis's foot above it), so that no one point is where they touch. On the coordinates the clearance's slopes along
    /// each are those of whichever part touches, and so are the generalised forces.
    fn pushes_on_coordinates(&self) -> bool {
        self.elastic && self.flex.is_some()
    }

    /// Bearing friction of the idlers as forces opposing (vx, vz): each idler holds back the belt that
    /// passes it (see the module comment for the speeds).
    fn idler_friction(&self, vx: f64, vz: f64) -> (f64, f64) {
        let sign = |v: f64| (v / self.idler_smoothing).tanh();
        let (left, right) = (sign(2.0 * vx + vz), sign(2.0 * vx - vz));
        (2.0 * self.idler_drag * (left + right + sign(2.0 * vx)), self.idler_drag * (2.0 * sign(vz) + left - right))
    }

    /// The five idlers' angular momentum about y (positive as x grows, the sense of the pulleys' `spin`), N m s. An idler
    /// turns with the belt's speed past it over its radius, signed by which way the belt turns round it along the belt
    /// path of the module comment (+ for a right turn seen with the path's heading, the pulleys' sense): the upper left
    /// one -vz / r (path down, then left), the lower left -(2 vx + vz) / r (right, then down), the Z-bottom one
    /// +2 vx / r (down, round, up), the lower right -(2 vx - vz) / r (up, then right), the upper right +vz / r (left,
    /// then up). Their sum is -2 vx / r: with J / r = `idler_spin`, -2 idler_spin vx. (The same rule gives motor pulley A
    /// (vx + vz) / r, its angle's rate.) vx is along the beam, relative to the frame.
    fn idler_angular(&self, vx: f64) -> f64 {
        -2.0 * self.idler_spin * vx
    }

    /// The belt's runs' angular momentum about y, all of the belt's (the lumps on the pulleys, `j_lump`, are not in their
    /// `spin` in `frame_momentum`), for the carriage at `xc` over ground along the beam (the frame swayed by `sway`), the Z axis's point at
    /// (xc, z), with the carriage's speed along the beam vx, the Z axis's vz and the frame's sway speed vq. Each run's
    /// mass, mu times its length of `belt_mass` (the clamp to an upper idler s + z, an upper idler to its motor pulley
    /// s + x and s + sx - x, a motor pulley to a lower idler alike, a lower idler to the bottom idler s + sz - z), at the
    /// middle of its straight piece between the wheels (`belt_pieces`), moves at its speed of `belt_mass` with the sway's vq
    /// along the beam: m (Z Vx - X Vz) each. The wheels stand as `belt_wraps` has them (and the 3D view and the machine
    /// file draw them): the motor pulleys at the posts, level with the carriage's idlers' middle, the four carriage idlers
    /// 0.03 m + r_i beside the carriage and r + r_i above and below that level, so the runs from them to the pulleys leave
    /// level at +-r; the clamp of the belt's ends s above the Z axis's point and the bottom idler s + sz under it, where
    /// the lengths of the runs to them have them. Heights and moments count from that level, the carriage's.
    fn belt_angular(pieces: &[(f64, [f64; 2]); 8], v: [f64; 3]) -> f64 {
        let [vx, vz, vq] = v;
        let velocity = [
            [vx, vz],
            [vx + vz, 0.0],
            [-(vx + vz), 0.0],
            [vx, 2.0 * vx + vz],
            [vx, -(2.0 * vx - vz)],
            [-(vx - vz), 0.0],
            [vx - vz, 0.0],
            [vx, vz],
        ];
        pieces.iter().zip(velocity).map(|((m, middle), [ux, uz])| m * (middle[1] * (ux + vq) - middle[0] * uz)).sum()
    }

    /// The mass of each of the belt's runs and the middle of its straight piece (`runs`, `belt_angular`).
    fn belt_pieces(&self, xc: f64, sway: f64, z: f64) -> [(f64, [f64; 2]); 8] {
        let (mu, s, sx, sz, x) = (self.belt.mass_per_m, self.span_min, self.axes[0].max, self.axes[1].max, xc - sway);
        let lengths = [s + z, s + x, s + x, s + sz - z, s + sz - z, s + sx - x, s + sx - x, s + z];
        let runs = self.runs(xc, sway, z);
        std::array::from_fn(|k| {
            let [a, b] = runs[k];
            (mu * lengths[k], [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])])
        })
    }

    /// How far the carriage's idlers stand to its sides, centre from the carriage's x: 0.03 m and their radius, as the 3D
    /// view draws them.
    fn idler_side(&self) -> f64 {
        0.03 + self.idler_radius
    }

    /// The belt's eight straight runs, each from where it leaves one wheel to where it meets the next, (x, height) over
    /// ground along the beam, for the carriage at `xc` with the frame swayed by `sway` and the Z axis's point at height
    /// `z` (`belt_angular`), in the order of the belt's path: the clamp to the upper left idler to motor pulley A to the
    /// lower left idler to the bottom idler to the lower right idler to motor pulley B to the upper right idler to the
    /// clamp. A run touches a wheel where the wheel's centre lies to its left (the belt round it anticlockwise, the
    /// pulleys and the bottom idler) or right (clockwise, the carriage idlers): with the run's direction t and l it turned
    /// left by 90 degrees, at c - rho l, rho the radius signed by that sense.
    fn runs(&self, xc: f64, sway: f64, z: f64) -> [[[f64; 2]; 2]; 8] {
        let (r, ri, s, sx) = (self.r, self.idler_radius, self.span_min, self.axes[0].max);
        let (side, up) = (self.idler_side(), r + ri);
        let wheel = |x: f64, h: f64, rho: f64| ([x, h], rho);
        let clamp = wheel(xc, z + s, 0.0);
        let path = [
            clamp,
            wheel(xc - side, up, -ri),
            wheel(sway - s, 0.0, r),
            wheel(xc - side, -up, -ri),
            wheel(xc, z - s - self.axes[1].max, ri),
            wheel(xc + side, -up, -ri),
            wheel(sway + s + sx, 0.0, r),
            wheel(xc + side, up, -ri),
            clamp,
        ];
        std::array::from_fn(|k| {
            let ((ca, ra), (cb, rb)) = (path[k], path[k + 1]);
            let d = [cb[0] - ca[0], cb[1] - ca[1]];
            let length = (d[0] * d[0] + d[1] * d[1]).sqrt();
            let e = [d[0] / length, d[1] / length];
            let sin = (-(rb - ra) / length).clamp(-1.0, 1.0);
            let cos = (1.0 - sin * sin).sqrt();
            let t = [cos * e[0] - sin * e[1], cos * e[1] + sin * e[0]];
            let left = [-t[1], t[0]];
            [[ca[0] - ra * left[0], ca[1] - ra * left[1]], [cb[0] - rb * left[0], cb[1] - rb * left[1]]]
        })
    }

    /// Chain drag opposing vx; it fades out at rest like the guide friction's Stribeck speed.
    fn chain_drag(&self, vx: f64) -> f64 {
        self.chain.drag(vx, self.friction_x.stribeck_v)
    }

    fn process_force(&self) -> [f64; 2] {
        match self.feed_force {
            Some(more) => std::array::from_fn(|i| self.process[i] + more[i]),
            None if self.dwelling => self.process,
            None => [0.0; 2],
        }
    }

    /// Force of the end stops on an axis.
    fn stop_force(&self, axis: usize, pos: f64, vel: f64) -> f64 {
        self.stops.force(pos, vel, self.axes[axis].max)
    }
    fn stop_energy(&self, x: f64, z: f64) -> f64 {
        self.stops.energy(x, self.axes[0].max) + self.stops.energy(z, self.axes[1].max)
    }

    /// Geometric length of the three belt sections. Sections 1 and 3 end at one motor pulley, section 2
    /// at both; the teeth in mesh there count as more belt (see `Belt::tooth_length`).
    fn geo(&self, x: f64, z: f64) -> [f64; 3] {
        let (sx, sz, s, teeth) = (self.axes[0].max, self.axes[1].max, self.span_min, self.belt.tooth_length);
        [2.0 * s + x + z + teeth, 4.0 * s + sx + 2.0 * sz - 2.0 * z + 2.0 * teeth, 2.0 * s + sx - x + z + teeth]
    }

    /// Unstretched belt in the three sections for pulley angles a and b.
    fn mat(&self, a: f64, b: f64) -> [f64; 3] {
        let (r, mat0) = (self.r_mat, self.held());
        [mat0[0] + r * a, mat0[1] - r * a + r * b, mat0[2] - r * b]
    }

    /// `mat0` with the belt that has slid out of the clamps into each section.
    fn held(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.mat0[i] + self.clamps[i].slipped)
    }

    /// The pulley angles as far as the belt sections see them: each pulley's angle plus the belt's slip over it
    /// (effects.belt_tooth_jump) over the radius, and their rates.
    fn fed_angles(&self, s: &[f64]) -> ([f64; 2], [f64; 2]) {
        let mut out = ([s[A], s[A + 1]], [s[V + A], s[V + A + 1]]);
        if self.jump.is_some() {
            for k in 0..2 {
                out.0[k] += s[JUMP + JUMP_STATES * k] / self.r;
                out.1[k] += s[JUMP + JUMP_STATES * k + 1] / self.r;
            }
        }
        out
    }

    fn sections(&self, s: &[f64]) -> [SectionForce; 3] {
        let ([a, b], [va, vb]) = self.fed_angles(s);
        let (mut geo, mat, r) = (self.geo(s[X], s[Z]), self.mat(a, b), self.r_mat);
        let (vx, vz) = (s[V + X], s[V + Z]);
        let (longer, longer_rate) = self.lean_lengths(s);
        let mut geo_rate = [vx + vz, -2.0 * vz, vz - vx];
        for i in 0..3 {
            geo[i] += longer[i];
            geo_rate[i] += longer_rate[i];
        }
        let mat_rate = [r * va, r * (vb - va), -r * vb];
        // A torn section pulls on nothing: its tension and the force on its material are 0 (shortcut: the belt's mass in a
        // torn section still moves with the pulleys and the carriage as before, `belt_speed_terms`).
        std::array::from_fn(|i| {
            if self.cut[i] {
                SectionForce::default()
            } else {
                self.belt.section_held(geo[i], mat[i], geo_rate[i], mat_rate[i], self.clamps[i].limit)
            }
        })
    }

    /// Loads on the X and the Z guide at an X acceleration of the Z axis.
    ///
    /// The X guide carries the weight and the tilting moment of the overhanging Z axis; the Z guide
    /// carries the side force that drags the Z axis along and the same moment.
    fn guide_loads(&self, z: f64, ax: f64) -> (f64, f64) {
        let side = self.m_z() * ax;
        let tilt = 2.0 * side * (self.z_com_drop - z) / self.guide_spacing;
        (self.m_x() * self.g + tilt.abs(), side.abs() + tilt.abs())
    }

    /// Friction level factors for the X and Z guides at an X acceleration of the Z axis.
    fn load_scales(&self, z: f64, ax: f64) -> (f64, f64) {
        let (load_x, load_z) = self.guide_loads(z, ax);
        (
            self.friction_x.load_scale(load_x, (self.m_carriage + self.m_z_axis) * self.g),
            self.friction_z.load_scale(load_z, 0.0),
        )
    }

    /// The X acceleration that the motor torques would give a loss-free rigid machine at (x, z): what the guide
    /// loads are worked out with. Over the rigid model's mass matrix (`rigid_solve` with no losses): the moved masses,
    /// idlers, chain, rotors and pulleys, and the belt's runs with their coupling to Z. With the Z axis's weight, as
    /// `rigid_solve` has it (M a = F + gravity): through the belt runs' coupling the torque that holds the Z axis up would
    /// else accelerate X.
    fn commanded_ax(&self, x: f64, z: f64, torque: &[f64]) -> f64 {
        let k = self.gearbox.ratio / self.r;
        let (fx, fz) = (k * (torque[0] + torque[1]), k * (torque[0] - torque[1]) - self.z_load(z));
        let (xx, xz) = self.belt_mass(x, z);
        let mx = self.m_x() + self.m_motors() + self.m_idlers[0] + self.chain.mass(x).0 + xx;
        let mz = self.m_z() + self.m_motors() + self.idle_z();
        (fx * mz - xz * fz) / (mx * mz - xz * xz)
    }

    /// Guide friction forces and friction state rates: (fx, fz, dsx, dsz).
    ///
    /// The guide load uses the X acceleration that the motor torques would give a loss-free rigid
    /// machine. The true acceleration would make friction depend on itself, and its absolute value
    /// would turn every belt vibration into extra friction.
    fn guide_friction(&self, x: f64, z: f64, v: [f64; 2], sx: f64, sz: f64, torque: &[f64]) -> (f64, f64, f64, f64) {
        let ([vx, vz], (scale_x, scale_z)) = (v, self.load_scales(z, self.commanded_ax(x, z, torque)));
        let (fx, dsx) = self.friction_x.eval(vx, sx, scale_x);
        let (fz, dsz) = self.friction_z.eval(vz, sz, scale_z);
        (fx, fz, dsx, dsz)
    }

    fn elastic_derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let r = self.r;
        let sec = self.sections(s);
        let fx_belt = sec[2].tension - sec[0].tension;
        let fz_belt = 2.0 * sec[1].tension - sec[0].tension - sec[2].tension;
        let (ffx, ffz, dsx, dsz) = self.guide_friction(s[X], s[Z], [s[V + X], s[V + Z]], s[S], s[S + 1], torque);
        out[..V].copy_from_slice(&s[V..S]);
        let (vx, vz) = (s[V + X], s[V + Z]);
        let (idler_x, idler_z) = self.idler_friction(vx, vz);
        let [process_x, process_z] = self.process_force();
        // Belt, guide, idlers, chain and end stop act between the carriage and the beam.
        let fx = fx_belt - ffx - idler_x - self.chain_drag(vx) + self.stop_force(0, s[X], vx);
        // The chain's mass m(x) grows as the carriage moves: of 1/2 m w^2, d/dt (m w) - m' w^2 / 2 on x and d/dt (m w) on
        // the frame's q, which leaves m' w (w / 2 - vx) and -m' vx w on their right sides.
        let chain_growth = self.chain.mass(s[X]).1;
        let w = vx + s[V + Q];
        let (belt_x, belt_z) = self.belt_speed_terms(vx, vz);
        let (k, dk_dz, tip) = self.flex_at(s[Z]);
        // Lagrange's equations over `coordinates`, M a = F (`elastic_mass`). The process force acts at the tool tip, at
        // x + q + tip(z) u: on each of them, and with tip' u on z. The lean's spring acts between the carriage and the Z axis, on u alone; it gets
        // stiffer as the Z axis rises, which pushes back on Z: -dV/dz of k u^2 / 2. The idlers add inertia in Z but no
        // weight.
        //
        // The belt runs' geometric stiffness (`lean_runs`) is in the section tensions through the lengths: it holds the lean
        // back with sum T_i c_i u and pushes on Z with -1/2 u^2 sum T_i c_i'. The process force's vertical part works on the
        // tip's rise rho = a u^2 (`rise_coefficients`): 2 a u on the lean, a' u^2 on Z.
        let [rise, d_rise, _] = self.rise_coefficients(s[Z]);
        let tensions: [f64; 3] = std::array::from_fn(|i| sec[i].tension);
        let (runs, ahead, behind) = (self.lean_runs(s[Z]), self.lean_runs(s[Z] + 1e-6), self.lean_runs(s[Z] - 1e-6));
        // The runs' offset (`lean_offset`, sections 3 longer and 1 shorter by e u): (T3 - T1) e on the lean, its change
        // with z on Z.
        let (offset, offset_dz) =
            (self.lean_offset(s[Z]), (self.lean_offset(s[Z] + 1e-6) - self.lean_offset(s[Z] - 1e-6)) / 2e-6);
        let on_lean: f64 =
            (0..3).map(|i| tensions[i] * runs[i]).sum::<f64>() * s[U] + (tensions[2] - tensions[0]) * offset;
        let on_z: f64 = (0..3).map(|i| tensions[i] * (ahead[i] - behind[i]) / 2e-6).sum::<f64>() * 0.5 * s[U] * s[U]
            + (tensions[2] - tensions[0]) * offset_dz * s[U];
        // The beam mode (`BeamMode`): M(x) w'' + M' x' w' + c w' + k w = W - F_z, W the weight on it (`on_beam_weight`:
        // carriage, Z axis and the belt riding on it), and on x the speed term
        // 1/2 M' w'^2 less the stiffness's change with x, 1/2 k' w^2.
        let [beam_k, _, beam_c, beam_dk, beam_dm] = self.beam_mode(s[X]);
        let beam_x = if self.vertical().is_some() {
            0.5 * beam_dm * s[V + W].powi(2) - 0.5 * beam_dk * s[W] * s[W]
        } else {
            0.0
        };
        // A tool loose on its flange: the spring holds what is beyond the play only.
        let idle = self.flex.as_ref().map_or(0.0, |f| f.idle(s[U]));
        let mut force: Short<f64, MAX_COORDINATES> = Short::default();
        force.push(fx + process_x + chain_growth * w * (0.5 * w - vx) + belt_x + beam_x);
        force.push(
            fz_belt - on_z - ffz - 0.5 * s[U] * s[U] * (dk_dz + self.lean_weight_rise_with_z(s[Z])) - idler_z
                + process_z * (1.0 + d_rise * s[U] * s[U])
                + process_x * self.tip_slope(s[Z])[0] * s[U]
                + self.stop_force(1, s[Z], vz)
                - self.z_load(s[Z])
                - self.balance.drag(1, s[Z], vz)
                + belt_z
                + 0.5 * dk_dz * idle * (2.0 * s[U] - idle),
        );
        if let Some(f) = &self.frame {
            force.push(-f.stiffness * s[Q] - f.damping * s[V + Q] + process_x - chain_growth * vx * w);
        }
        if let Some(f) = &self.flex {
            force.push(
                tip * process_x + 2.0 * process_z * rise * s[U]
                    - on_lean
                    - (k + self.lean_weight_stiffness(s[Z])) * s[U]
                    - f.damping * s[V + U]
                    + k * idle,
            );
        }
        if self.vertical().is_some() {
            force.push(self.on_beam_weight() - process_z - beam_k * s[W] - beam_c * s[V + W] - beam_dm * vx * s[V + W]);
        }
        let at = self.coordinates();
        // An obstacle's push at the tool (`Machine::set_tool_force`): its virtual power per unit of each coordinate's rate,
        // through the tip's place on all of them as `tool_state` has it (lean, sway, rise, the beam's deflection).
        if let Some(push) = sim_core::tool_force_on_rates(self, s, &self.push, V..S) {
            force.iter_mut().zip(at.iter()).for_each(|(f, c)| *f += push[*c]);
        }
        // (x and z are relative to what carries them: the first two coordinates, and nothing on the others.)
        force.iter_mut().zip(self.axis_push).for_each(|(f, p)| *f += p);
        // `chain::solve` without its copies: the same elimination on the stack.
        let mut mass = self.elastic_mass(s[X], s[Z]);
        let mut acc = force;
        if !sim_components::chain::solve_in_place(&mut mass, &mut acc) {
            acc.iter_mut().for_each(|a| *a = f64::NAN);
        }
        for c in [Q, U, W] {
            (out[c], out[V + c]) = (0.0, 0.0);
        }
        for (&c, &a) in at.iter().zip(acc.iter()) {
            (out[c], out[V + c]) = (s[V + c], a);
        }
        let belt_torque =
            [self.r_mat * (sec[0].material - sec[1].material), self.r_mat * (sec[1].material - sec[2].material)];
        for k in 0..2 {
            let (theta, w_theta, phi, w_phi) = (s[A + k], s[V + A + k], s[PA + k], s[V + PA + k]);
            let gear = self.gears[k].torque(phi, w_phi, theta, w_theta);
            let (brake, brake_rate) = self.brake.torque(self.brake_engaged, w_phi, s[BRAKE + k]);
            // While its teeth are out of mesh the pulley feels only the ridge it holds the sliding belt back with.
            let on_pulley = self
                .jump
                .as_ref()
                .map_or(belt_torque[k], |j| j.pulley_torque(&s[JUMP + JUMP_STATES * k..], belt_torque[k], r));
            let j_pulley = self
                .jump
                .as_ref()
                .map_or(self.j_pulley, |j| j.pulley_inertia(&s[JUMP + JUMP_STATES * k..], self.j_pulley, r));
            out[V + A + k] = (gear.output + on_pulley + r * self.mesh.force(r * theta)) / j_pulley;
            if let Some(jump) = &self.jump {
                let at = JUMP + JUMP_STATES * k;
                jump.rates(&s[at..], belt_torque[k] / r, r * out[V + A + k], &mut out[at..]);
            }
            out[V + PA + k] =
                (self.ripple.apply(torque[k], phi) - gear.rotor - self.shaft[k].torque(w_phi) - brake) / self.j_rotor;
            out[BRAKE + k] = brake_rate;
        }
        out[S] = dsx;
        out[S + 1] = dsz;
        out[SLACK] = if sec.iter().any(|f| f.tension <= 0.0) { 1.0 } else { 0.0 };
    }

    /// Rigid model: accelerations, guide friction forces, friction state rates, the torques at the two
    /// gearbox outputs and the torques that go into them before their losses,
    /// [ax, az, ffx, ffz, dsx, dsz, gear a, gear b, into gear a, into gear b].
    ///
    /// The gearbox loses torque only on what it transmits, which is the motor torque minus what
    /// accelerates the rotor itself. That depends on the acceleration being solved for: the loss factors are taken at
    /// their fixed point (`mech::settled_loss`).
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> [f64; 10] {
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let (mut pos, mut vel) = ([0.0; 2], [0.0; 2]);
        self.inverse(&s[0..2], &mut pos);
        self.inverse(&s[2..4], &mut vel);
        // Belt force each motor would give with a loss-free gearbox and a massless rotor; a brake holds the rotor.
        let brake: [f64; 2] =
            std::array::from_fn(|k| self.brake.torque(self.brake_engaged, vel[k], s[RIGID_BRAKE + k]).0);
        let drive: [f64; 2] = std::array::from_fn(|k| {
            ratio * (self.ripple.apply(torque[k], pos[k]) - self.shaft[k].torque(vel[k]) - brake[k]) / r
        });
        let mesh: [f64; 2] = std::array::from_fn(|k| self.mesh.force(r * pos[k] / ratio));
        let rotor = ratio * ratio * self.j_rotor / (r * r);
        let pulleys = 2.0 * self.j_pulley / (r * r);
        let (chain_mass, chain_growth) = self.chain.mass(s[0]);
        let (belt_xx, belt_xz) = self.belt_mass(s[0], s[1]);
        let (mx, mz) =
            (self.m_x() + pulleys + self.m_idlers[0] + chain_mass + belt_xx, self.m_z() + pulleys + self.idle_z());
        let (belt_x, belt_z) = self.belt_speed_terms(s[2], s[3]);
        let (ffx, ffz, dsx, dsz) = self.guide_friction(s[0], s[1], [s[2], s[3]], s[4], s[5], torque);
        // Idlers, chain, process and end stops; the growing chain takes m' vx^2 / 2 (see the elastic model).
        let (idler_x, idler_z) = self.idler_friction(s[2], s[3]);
        let [process_x, process_z] = self.process_force();
        let extra_x = process_x + self.push[0] + self.axis_push[0] + self.stop_force(0, s[0], s[2])
            - idler_x
            - self.chain_drag(s[2])
            - 0.5 * chain_growth * s[2] * s[2];
        let extra_z = process_z + self.push[1] + self.axis_push[1] + self.stop_force(1, s[1], s[3])
            - idler_z
            - self.balance.drag(1, s[1], s[3]);
        // One pass with the loss factors `loss`: the solution, and the factors of the torques it puts into the gearboxes.
        let pass = |loss: &[f64; 2]| -> ([f64; 10], [f64; 2]) {
            let bx = loss[0] * drive[0] + loss[1] * drive[1] + mesh[0] + mesh[1] - ffx + extra_x + belt_x;
            let bz = loss[0] * drive[0] - loss[1] * drive[1] + mesh[0] - mesh[1] - ffz - self.z_load(s[1])
                + extra_z
                + belt_z;
            // (mx + p) ax + q az = bx,  q ax + (mz + p) az = bz
            let (p, q) = (rotor * (loss[0] + loss[1]), rotor * (loss[0] - loss[1]) + belt_xz);
            let det = (mx + p) * (mz + p) - q * q;
            let (ax, az) = ((bx * (mz + p) - q * bz) / det, ((mx + p) * bz - q * bx) / det);
            let through_gear = [drive[0] - rotor * (ax + az), drive[1] - rotor * (ax - az)];
            // The gearbox outputs carry what the rotors' own acceleration and the losses of this pass leave.
            let out = [
                ax,
                az,
                ffx,
                ffz,
                dsx,
                dsz,
                loss[0] * through_gear[0] * r,
                loss[1] * through_gear[1] * r,
                through_gear[0] * r,
                through_gear[1] * r,
            ];
            (out, std::array::from_fn(|k| self.gears[k].loss_factor(through_gear[k] * r, vel[k] / ratio)))
        };
        // The loss factors at their fixed point (`mech::settled_loss`); three passes left up to 1.5e-4 of the acceleration
        // on the shipped configs' rigid model.
        pass(&sim_components::mech::settled_loss([1.0; 2], |loss| pass(loss).1)).0
    }

    fn rigid_derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let [ax, az, _, _, dsx, dsz, ..] = self.rigid_solve(s, torque);
        let (mut vel, mut brake) = ([0.0; 2], [0.0; 2]);
        self.inverse(&s[2..4], &mut vel);
        for k in 0..2 {
            brake[k] = self.brake.torque(self.brake_engaged, vel[k], s[RIGID_BRAKE + k]).1;
        }
        out.copy_from_slice(&[s[2], s[3], ax, az, dsx, dsz, brake[0], brake[1]]);
    }

    /// Kinetic, potential and elastic energy (see `ENERGY_PARTS`).
    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let potential = self.z_weight() * s[Z] + self.balance.potential(1, s[Z]);
        if !self.elastic {
            let (belt_xx, belt_xz) = self.belt_mass(s[0], s[1]);
            let kinetic = 0.5
                * (self.m_x() + self.m_motors() + self.m_idlers[0] + self.chain.mass(s[0]).0 + belt_xx)
                * s[2]
                * s[2]
                + 0.5 * (self.m_z() + self.m_motors() + self.idle_z()) * s[3] * s[3]
                + belt_xz * s[2] * s[3];
            return [kinetic, potential, self.stop_energy(s[0], s[1])];
        }
        let ([a, b], _) = self.fed_angles(s);
        let (geo, mat, longer) = (self.geo(s[X], s[Z]), self.mat(a, b), self.lean_lengths(s).0);
        let belt: f64 = (0..3).filter(|&i| !self.cut[i]).map(|i| self.belt.energy(geo[i] + longer[i], mat[i])).sum();
        let gears: f64 = (0..2).map(|k| self.gears[k].energy(s[PA + k], s[A + k])).sum();
        let slip = self
            .jump
            .as_ref()
            .map_or(0.0, |j| (0..2).map(|k| j.slip_energy(&s[JUMP + JUMP_STATES * k..], self.r * s[V + A + k])).sum());
        let turning: f64 = slip
            + (0..2)
                .map(|k| 0.5 * self.j_pulley * s[V + A + k].powi(2) + 0.5 * self.j_rotor * s[V + PA + k].powi(2))
                .sum::<f64>();
        let frame = self.frame.as_ref().map_or(0.0, |f| 0.5 * f.stiffness * s[Q].powi(2));
        let at = self.coordinates();
        let mut speeds: Short<f64, MAX_COORDINATES> = Short::default();
        at.iter().for_each(|&c| speeds.push(s[V + c]));
        let mass = self.elastic_mass(s[X], s[Z]);
        let n = speeds.len();
        let kinetic = 0.5 * (0..n * n).map(|rc| speeds[rc / n] * mass[rc] * speeds[rc % n]).sum::<f64>() + turning;
        let mut potential = potential + 0.5 * self.lean_weight_stiffness(s[Z]) * s[U] * s[U];
        let mut elastic =
            0.5 * self.flex_at(s[Z]).0 * s[U] * s[U] + self.stop_energy(s[X], s[Z]) + belt + gears + frame;
        let idle = self.flex.as_ref().map_or(0.0, |f| f.idle(s[U]));
        elastic -= 0.5 * self.flex_at(s[Z]).0 * idle * (2.0 * s[U] - idle);
        if let Some((beam, mode)) = self.vertical() {
            // The Z axis's weight at z - w, the carriage's at -w, the beam's own at -phi w (its first moment, -p0 w,
            // `frame_momentum`); the beam's spring, which holds the stress of the beam's own sag: its cross term with
            // the mode is +g p0 w by virtual work (EI u'''' = mu g), so the beam's weight does no work on w in all.
            let own = self.g * beam.shape_moments(mode.mass_per_m, s[X])[0] * s[W];
            potential -= self.on_beam_weight() * s[W] + own;
            elastic += 0.5 * self.beam_mode(s[X])[0] * s[W] * s[W] + own;
        }
        [kinetic, potential, elastic]
    }

    /// The loss powers in the order of `effect_infos`, and per motor the gearbox loss as a torque at the rotor and the
    /// brake torque, which the torque breakdown takes too. No derivatives: cheap enough for every step.
    fn losses(&self, s: &[f64], torque: &[f64]) -> ([f64; 13], [f64; 2], [f64; 2]) {
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let v = if self.elastic { V } else { 2 };
        let (z, vx, vz) = (s[Z], s[v + X], s[v + Z]);
        let (sx, sz) = if self.elastic { (s[S], s[S + 1]) } else { (s[4], s[5]) };
        let (ffx, ffz, ..) = self.guide_friction(s[X], z, [vx, vz], sx, sz, torque);
        let (idler_x, idler_z) = self.idler_friction(vx, vz);
        let drag = self.chain_drag(vx);
        let [process_x, process_z] = self.process_force();
        let (mut angle, mut speed) = ([0.0; 2], [0.0; 2]);
        self.motor_state(s, &mut angle, &mut speed);
        // Per motor: gearbox loss as a torque at the rotor and as a power, brake torque, and the power the tooth
        // meshing puts in; the damping losses.
        let (mut gear_loss, mut gear_power, mut brake, mut mesh_in) = ([0.0; 2], [0.0; 2], [0.0; 2], 0.0);
        let (process_in, damping) = if self.elastic {
            for k in 0..2 {
                let (theta, w_theta, phi, w_phi) = (s[A + k], s[V + A + k], s[PA + k], s[V + PA + k]);
                let gear = self.gears[k].torque(phi, w_phi, theta, w_theta);
                gear_loss[k] = gear.rotor - gear.output / ratio;
                gear_power[k] = self.gears[k].loss_power(phi, w_phi, theta, w_theta);
                brake[k] = self.brake.torque(self.brake_engaged, w_phi, s[BRAKE + k]).0;
                mesh_in += r * self.mesh.force(r * theta) * w_theta;
            }
            // The rates of `sections`.
            let ([a, b], [va, vb]) = self.fed_angles(s);
            let (rm, (mut geo, mat)) = (self.r_mat, (self.geo(s[X], z), self.mat(a, b)));
            let (mut geo_rate, mat_rate) = ([vx + vz, -2.0 * vz, vz - vx], [rm * va, rm * (vb - va), -rm * vb]);
            let (longer, longer_rate) = self.lean_lengths(s);
            for i in 0..3 {
                geo[i] += longer[i];
                geo_rate[i] += longer_rate[i];
            }
            let belt: f64 = (0..3)
                .filter(|&i| !self.cut[i])
                .map(|i| self.belt.loss_power_held(geo[i], mat[i], geo_rate[i], mat_rate[i], self.clamps[i].limit))
                .sum();
            let frame = self.frame.as_ref().map_or(0.0, |f| f.damping * s[V + Q].powi(2));
            let flex = self.flex.as_ref().map_or(0.0, |f| f.damping * s[V + U].powi(2));
            // The tool's velocity (`tool_state`): along X with the sway and the lean, along Z with the beam's deflection
            // and the leaning tip's rise.
            let tool_vx = vx + s[V + Q] + self.flex_at(z).2 * s[V + U] + self.tip_slope(z)[0] * s[U] * vz;
            let [rise, d_rise, _] = self.rise_coefficients(z);
            let tool_vz = vz + 2.0 * rise * s[U] * s[V + U] + d_rise * s[U] * s[U] * vz
                - if self.vertical().is_some() { s[V + W] } else { 0.0 };
            (process_x * tool_vx + process_z * tool_vz, [belt, frame, flex])
        } else {
            let solved = self.rigid_solve(s, torque);
            for k in 0..2 {
                let sign = [1.0, -1.0][k];
                brake[k] = self.brake.torque(self.brake_engaged, speed[k], s[RIGID_BRAKE + k]).0;
                gear_loss[k] = (solved[8 + k] - solved[6 + k]) / ratio;
                gear_power[k] = gear_loss[k] * speed[k];
                mesh_in += self.mesh.force(r * angle[k] / ratio) * (vx + sign * vz);
            }
            (process_x * vx + process_z * vz, [0.0; 3])
        };
        // The gearboxes' drag acts on the rotors but is the gearboxes' loss.
        let gear_drag: [f64; 2] = std::array::from_fn(|k| self.shaft[k].drag_power(speed[k]));
        let shaft: [f64; 2] =
            std::array::from_fn(|k| (self.shaft[k].torque(speed[k]) + brake[k]) * speed[k] - gear_drag[k]);
        let ripple: f64 = (0..2).map(|k| (torque[k] - self.ripple.apply(torque[k], angle[k])) * speed[k]).sum();
        let stops = self.stops.loss_power(s[X], vx, self.axes[0].max) + self.stops.loss_power(z, vz, self.axes[1].max);
        let [belt, frame, flex] = damping;
        let powers = [
            ffx * vx,
            ffz * vz,
            idler_x * vx + idler_z * vz,
            drag * vx,
            shaft[0],
            shaft[1],
            gear_power[0] + gear_drag[0],
            gear_power[1] + gear_drag[1],
            belt,
            frame,
            flex,
            stops,
            ripple - mesh_in - process_in,
        ];
        (powers, gear_loss, brake)
    }

    /// The signals of the effect views, in the order of `effect_infos`: per motor the parts of its torque, the
    /// loss powers, the energy parts and per guide its friction split.
    ///
    /// Torque parts. Per motor k = A, B with s_k = +1, -1 and the rigid model's transpose k_r = r / (2 i):
    /// inertia = k_r (I_x + s_k I_z), with I what accelerates every moved mass at its own acceleration (carriage,
    /// leaning Z axis, idlers, chain with what picking it up costs) and both rotors and pulleys at the acceleration
    /// of the carriage along the beam and of the Z axis, as a rigid machine would turn them;
    /// gravity = s_k k_r W_z (`z_weight`);
    /// friction = shaft friction + brake + gearbox loss at the rotor + k_r (F_x + s_k F_z), F the guide, idler and
    /// chain drag forces; rest = motor torque less these. So rotors and pulleys ringing against the load on the belt
    /// and in the gearbox backlash are in the rest.
    fn view_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let kr = self.r / (2.0 * self.gearbox.ratio);
        let v = if self.elastic { V } else { 2 };
        let (z, vx, vz) = (s[Z], s[v + X], s[v + Z]);
        let (sx, sz) = if self.elastic { (s[S], s[S + 1]) } else { (s[4], s[5]) };
        let (scales, (ffx, ffz, ..)) = (
            self.load_scales(z, self.commanded_ax(s[X], z, torque)),
            self.guide_friction(s[X], z, [vx, vz], sx, sz, torque),
        );
        let (idler_x, idler_z) = self.idler_friction(vx, vz);
        let drag = self.chain_drag(vx);
        let (chain_mass, chain_growth) = self.chain.mass(s[X]);
        let (mut angle, mut speed) = ([0.0; 2], [0.0; 2]);
        self.motor_state(s, &mut angle, &mut speed);
        let (powers, gear_loss, brake) = self.losses(s, torque);
        // The inertia forces in X and Z.
        let (motors, idlers) = (self.m_motors(), [self.m_idlers[0], self.idle_z()]);
        let inertia = if self.elastic {
            let mut d = [0.0; N_ELASTIC + 2 * JUMP_STATES];
            self.elastic_derivatives(s, torque, &mut d[..self.state_len()]);
            // The X and the Z rows of M a (`elastic_mass`), the rotors and pulleys at ax and az, less the speed terms.
            let (at, mass) = (self.coordinates(), self.elastic_mass(s[X], z));
            let row = |i: usize| at.iter().enumerate().map(|(j, &c)| mass[i * at.len() + j] * d[V + c]).sum::<f64>();
            let w = vx + s[V + Q];
            let (belt_x, belt_z) = self.belt_speed_terms(vx, vz);
            [
                row(0) + motors * d[V + X] + chain_growth * w * (vx - 0.5 * w) - belt_x,
                row(1) + motors * d[V + Z] - belt_z,
            ]
        } else {
            let solved = self.rigid_solve(s, torque);
            let (belt_xx, belt_xz) = self.belt_mass(s[X], z);
            let (belt_x, belt_z) = self.belt_speed_terms(vx, vz);
            let inertia_x = (self.m_x() + motors + idlers[0] + chain_mass + belt_xx) * solved[0]
                + belt_xz * solved[1]
                + 0.5 * chain_growth * vx * vx
                - belt_x;
            [inertia_x, (self.m_z() + motors + idlers[1]) * solved[1] + belt_xz * solved[0] - belt_z]
        };
        let friction = [ffx + idler_x + drag, ffz + idler_z + self.balance.drag(1, z, vz)];
        for k in 0..2 {
            let sign = [1.0, -1.0][k];
            let parts = [
                kr * (inertia[0] + sign * inertia[1]),
                sign * kr * self.z_load(z),
                self.shaft[k].torque(speed[k]) + brake[k] + gear_loss[k] + kr * (friction[0] + sign * friction[1]),
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(powers);
        if self.jump.is_some() {
            out.push(self.jump_loss);
        }
        if self.vertical().is_some() {
            out.push(self.beam_loss(s));
        }
        out.extend(self.balance_loss(s));
        out.extend(self.energy_parts(s));
        for (friction, v, state, scale) in [(&self.friction_x, vx, sx, scales.0), (&self.friction_z, vz, sz, scales.1)]
        {
            out.push(v);
            out.extend(friction.split(v, state, scale));
            out.push(scale);
        }
        // Stretch per belt section: its length less its unstretched belt; in the rigid model that of pretension.
        let geo = self.geo(s[X], z);
        let mat = if self.elastic {
            let ([a, b], _) = self.fed_angles(s);
            self.mat(a, b)
        } else {
            geo.map(|g| self.belt.rest_length(g))
        };
        out.extend((0..3).map(|i| geo[i] - mat[i]));
    }

    /// The first-mode frequency of each free belt span (`span_frequency`) and how far the nearest of them is from what
    /// the two drives excite (`span_detuning`). The spans run between the clamps, the idlers and the motor pulleys, in
    /// the order of the belt from the left clamp: 1 and 2 are section 1, 3 to 6 section 2, 7 and 8 section 3; their
    /// lengths are those of `geo` without the teeth in mesh.
    fn span_signals(&self, s: &[f64], mass: f64, out: &mut Vec<f64>) {
        let (x, z, sx, sz, span) = (s[X], s[Z], self.axes[0].max, self.axes[1].max, self.span_min);
        let t = if self.elastic { self.sections(s).map(|f| f.tension) } else { [self.belt.pretension; 3] };
        let (down, left, right) = (span + sz - z, span + x, span + sx - x);
        let spans = [
            (span + z, t[0]),
            (left, t[0]),
            (left, t[1]),
            (down, t[1]),
            (down, t[1]),
            (right, t[1]),
            (right, t[2]),
            (span + z, t[2]),
        ];
        let (mut angle, mut speed) = ([0.0; 2], [0.0; 2]);
        self.motor_state(s, &mut angle, &mut speed);
        let mut excitations = Vec::with_capacity(6);
        for k in 0..2 {
            let pulley = if self.elastic { s[V + A + k] } else { speed[k] / self.gearbox.ratio };
            drive_excitations(self.mesh.pitch, self.r * pulley, &self.ripple, speed[k], &mut excitations);
        }
        let frequencies = spans.map(|(length, tension)| span_frequency(length, tension, mass));
        out.extend(frequencies);
        out.push(frequencies.iter().map(|f| span_detuning(*f, &excitations)).fold(1.0, f64::min));
    }

    /// The signal list of `effect_signals`.
    fn effect_infos(&self, out: &mut Vec<SignalInfo>) {
        for motor in &self.motors {
            out.extend(TORQUE_PARTS.map(|part| {
                SignalInfo::new(
                    format!("motor.{}.torque_{part}", motor.id),
                    motor.key,
                    &format!("quantity-torque-{part}"),
                    "N m",
                )
            }));
        }
        let friction = "quantity-friction-power";
        let mut powers = vec![
            ("guide_x", "axis-x", friction),
            ("guide_z", "axis-z", friction),
            ("idlers", "group-idler", friction),
            ("cable_chain", "group-cable_chain", friction),
        ];
        powers.extend([
            ("shaft_a", "motor-a", "quantity-shaft-friction-power"),
            ("shaft_b", "motor-b", "quantity-shaft-friction-power"),
        ]);
        let gear =
            if self.gearbox.is_coupling() { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" };
        powers.extend([("gearbox_a", "motor-a", gear), ("gearbox_b", "motor-b", gear)]);
        let damping = "quantity-damping-power";
        powers.extend([
            ("belt", "group-belt", damping),
            ("frame", "frame", damping),
            ("tool_flex", "group-tool_flex", damping),
            ("hard_stops", "group-hard_stop", damping),
        ]);
        powers.push(("other", "loss-other", "quantity-power-given-off"));
        if self.jump.is_some() {
            powers.push(("tooth_jump", "group-belt", "quantity-tooth-jump-power"));
        }
        if self.vertical().is_some() {
            powers.push(("beam", "group-beam", damping));
        }
        if self.balance.has_friction() {
            powers.push(("balancer", "group-balancer", friction));
        }
        out.extend(
            powers
                .into_iter()
                .map(|(id, owner, quantity)| SignalInfo::new(format!("{LOSS_PREFIX}{id}"), owner, quantity, "W")),
        );
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        for contact in self.friction_contacts() {
            for part in FRICTION_SIGNALS {
                let unit = match part {
                    "speed" => "m/s",
                    "load_scale" => "",
                    _ => "N",
                };
                out.push(SignalInfo::new(
                    format!("{}.friction_{part}", contact.id),
                    contact.owner_key,
                    &format!("quantity-friction-{}", part.replace('_', "-")),
                    unit,
                ));
            }
        }
        out.extend(
            self.belt_sections()
                .iter()
                .map(|b| SignalInfo::new(format!("{}.stretch", b.id), b.owner_key, "quantity-section-stretch", "m")),
        );
    }
}

impl Machine for TGantry {
    /// The carriage on the beam and the Z axis on it, the pulleys and idlers with the belt lumped on them at the joints;
    /// each motor turns with both (`inverse`). The frame, the beam and the Z axis stay stiff.
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        use sim_core::model::{AxisJoint, Body, Model, Motor};
        if !self.balance.is_empty() {
            return Err("error-export-coupled");
        }
        let joint = |k: usize, axis: [f64; 3], guide: &Lugre| AxisJoint {
            name: self.axes[k].id.into(),
            axis,
            range: Some((self.axes[k].min, self.axes[k].max)),
            machine_axis: Some(k),
            inertia: 2.0 * self.j_pulley / (self.r * self.r) + self.m_idlers[k],
            viscous: if guide.on { guide.viscous } else { 0.0 },
            coulomb: if guide.on { guide.coulomb } else { 0.0 },
            ..Default::default()
        };
        let x = joint(0, [1.0, 0.0, 0.0], &self.friction_x);
        let z = joint(1, [0.0, 0.0, 1.0], &self.friction_z);
        let mut bodies = vec![
            Body::sliding("carriage", None, self.m_carriage, x),
            Body::sliding("z-axis", Some(0), self.m_z_axis, z),
        ];
        if self.payload() > 0.0 {
            bodies.push(Body::payload(1, self.payload(), [0.0; 3], [[0.0; 3]; 3]));
        }
        let k = self.gearbox.ratio / self.r;
        let motor = |i: usize, z: f64| Motor {
            per: vec![(0, k), (1, z * k)],
            inertia: self.j_rotor,
            viscous: self.shaft[i].viscous,
            coulomb: self.shaft[i].coulomb,
        };
        Ok(Model { gravity: self.g, bodies, motors: vec![motor(0, 1.0), motor(1, -1.0)], ..Default::default() })
    }
    /// In the tool pose's frame (x along the beam, z up; the tool's tip at the height z, so the carriage and the belt's
    /// plane `z_tool_drop` up and the Z axis's centre of mass z_tool_drop - z_com_drop over the tip). Summed up from the
    /// carriage's level and moved there at the end: the carriage with the
    /// chain's moving run at x + q, the Z axis's centre of mass at x + q + u and z - z_com_drop, the portal's own frame mass with
    /// effects.frame_compliance at its sway q, and the pulleys and rotors turning about y, positive as x grows.
    /// The idlers' spin (`idler_angular`) and the belt's runs' angular momentum (`belt_angular`) are in the angular
    /// momentum; the frame's own mass stands still but for its sway q, so its first moment is `frame` q (its place at rest
    /// is constant, which the base's load against the start pose cancels).
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        let cross = |r: [f64; 3], p: [f64; 3]| {
            [r[1] * p[2] - r[2] * p[1], r[2] * p[0] - r[0] * p[2], r[0] * p[1] - r[1] * p[0]]
        };
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let (x, z, vx, vz, q, vq, u, vu, spin) = if self.elastic {
            let spin =
                (self.j_pulley - self.j_lump) * (s[V + A] + s[V + A + 1]) + self.j_rotor * (s[V + PA] + s[V + PA + 1]);
            (s[X], s[Z], s[V + X], s[V + Z], s[Q], s[V + Q], s[U], s[V + U], spin)
        } else {
            let pulleys = 2.0 * s[2] / r;
            (s[0], s[1], s[2], s[3], 0.0, 0.0, 0.0, 0.0, (self.j_pulley - self.j_lump + ratio * self.j_rotor) * pulleys)
        };
        // With effects.beam_vertical_mode the carriage hangs w lower and the Z axis with it (z is relative to the
        // carriage).
        let (w, vw) = if self.vertical().is_some() { (s[W], s[V + W]) } else { (0.0, 0.0) };
        // The beam's own mass moves with its mode too: its point s from the left post, at s - start + q along the beam
        // and at the carriage's height, by -phi(s; x) w, at -(phi w' + phi_x x' w) (`Beam::shape_moments`, the x-rates by
        // central differences): vertical momentum -(p0 w' + p0' x' w), about y (p1 + (q - start) p0) w' and the same
        // of the x-rates times x' w; first moment -p0 w.
        let (beam_vertical, beam_angular, beam_moment) = match self.vertical() {
            Some((beam, mode)) => {
                let moments = |x: f64| beam.shape_moments(mode.mass_per_m, x);
                let ([p0, p1], arm) = (moments(x), q - beam.start);
                let (dp0, dp1) = (slope(|x| moments(x)[0], x), slope(|x| moments(x)[1], x));
                (-(p0 * vw + dp0 * vx * w), (p1 + arm * p0) * vw + (dp1 + arm * dp0) * vx * w, -p0 * w)
            }
            None => (0.0, 0.0, 0.0),
        };
        let chain = self.chain.mass(x).0;
        let chain_moment = self.chain.mass_per_m * (self.chain.length0 * x + 0.25 * x * x);
        let (m_carriage, m_z) = (self.carriage() + chain, self.m_z());
        let frame = self.frame.as_ref().map_or(0.0, |f| f.mass);
        // The chain lies on the beam and does not ride on the beam's mode (it is not on w in `elastic_mass`).
        let carriage = ([x + q, 0.0, -w], [m_carriage * (vx + vq), 0.0, -self.carriage() * vw]);
        let z_axis = ([x + q + u, 0.0, z - self.z_com_drop - w], [m_z * (vx + vq + vu), 0.0, m_z * (vz - vw)]);
        let (lc, lz) = (cross(carriage.0, carriage.1), cross(z_axis.0, z_axis.1));
        // The counterweight on the carriage goes down by its ratio per metre of Z: what that adds to the carriage's.
        let hung = self.balance.coupling(1, 0);
        let process = self.process_force();
        let mut tool = [0.0; 2];
        self.tool_state(s, &mut tool, &mut [0.0; 2]);
        // The belt (`belt_mass`'s runs): its horizontal runs' momenta cancel, its vertical ones, (4 s + 2 sz) long, move at
        // (vx, vz) with the carriage and the Z axis, and all of it sways with the frame (`belt_sway`); its first moment
        // moves with x and z alike, mu (4 s + 2 sz) (x, z), and with the frame, from where its runs are at x = z = 0.
        let (belt_cross, belt) = self.belt_sway();
        let (belt_at_zero, pieces) = (self.belt_at_zero, self.belt_pieces(x + q, q, z));
        // With the beam's mode the belt rides on w (`belt_on_beam`): the vertical runs at the carriage's x, down by w,
        // their momentum -cross w'; the horizontal ones tilt, a point at the share xi of the way from its post's pulley
        // (motor A at q - s, motor B at q + s + sx) to the carriage's idler (at xc -/+ d, `idler_side`) going down by xi w:
        // momentum -flat w' / 2, about y mu w' (len_A (x_A / 6 + (xc - d) / 3) + len_B (x_B / 6 + (xc + d) / 3)). Lowered, the runs' momenta along X (the vertical
        // runs' cross (vx + vq), the horizontal ones' sway flat vq) are w lower (the horizontal ones w / 2 on average).
        let (_, riding) = self.belt_on_beam();
        let belt_beam_angular = if self.vertical().is_some() {
            let (mu, s, sx, xc, d) = (self.belt.mass_per_m, self.span_min, self.axes[0].max, x + q, self.idler_side());
            let flat = mu * (4.0 * s + 2.0 * sx);
            let tilting = mu
                * vw
                * (2.0 * (s + x) * ((q - s) / 6.0 + (xc - d) / 3.0)
                    + 2.0 * (s + sx - x) * ((q + s + sx) / 6.0 + (xc + d) / 3.0));
            belt_cross * xc * vw + tilting - w * belt_cross * (vx + vq) - 0.5 * w * flat * vq
        } else {
            0.0
        };
        // The carriage with the chain, the Z axis and each of the belt's runs at its middle, on the beam's mode the vertical
        // ones down by w and the tilting ones by half of it; what the counterweight changes of it is small and left out.
        let belt_runs = pieces.into_iter().enumerate().map(|(k, (m, [along, up]))| {
            let share = if matches!(k, 0 | 3 | 4 | 7) { 1.0 } else { 0.5 };
            (m, [along, 0.0, up - share * w])
        });
        let mut inertia = [[0.0; 3]; 3];
        for (m, at) in [(m_carriage, carriage.0), (m_z, z_axis.0)].into_iter().chain(belt_runs) {
            let more = sim_components::base::point_inertia(m, at);
            inertia = std::array::from_fn(|i| std::array::from_fn(|j| inertia[i][j] + more[i][j]));
        }
        let f = sim_core::FrameMomentum {
            inertia,
            linear: [
                carriage.1[0] + z_axis.1[0] + frame * vq + belt_cross * vx + belt * vq,
                0.0,
                carriage.1[2] + z_axis.1[2] + belt_cross * vz + beam_vertical - riding * vw - hung * vz,
            ],
            angular: [
                0.0,
                lc[1]
                    + chain * (vx + vq) * w
                    + lz[1]
                    + spin
                    + self.idler_angular(vx)
                    + Self::belt_angular(&pieces, [vx, vz, vq])
                    + beam_angular
                    + belt_beam_angular
                    + hung * ((x + q) * vz - z * (vx + vq)),
                0.0,
            ],
            mass: m_carriage + m_z + belt,
            // The chain's moving run as on the one-axis machine: mu (L0 x + x^2 / 4), whose rate is its mass times vx.
            first_moment: [
                self.carriage() * (x + q)
                    + chain * q
                    + chain_moment
                    + m_z * (x + q + u)
                    + frame * q
                    + belt_at_zero[0]
                    + belt_cross * x
                    + belt * q,
                0.0,
                -self.carriage() * w + m_z * z_axis.0[2] + belt_at_zero[1] + belt_cross * z + beam_moment
                    - riding * w
                    - hung * z,
            ],
            gravity: [0.0, 0.0, -self.g],
            // An obstacle's push is not in it: a compliant base takes it through the tool's shift (`base::Based`).
            external: [process[0], 0.0, process[1]],
            external_at: [tool[0], 0.0, tool[1] - self.z_tool_drop],
        };
        Some(f.moved([0.0, 0.0, self.z_tool_drop]))
    }
    /// Of a base that shifts, the slopes of `frame_momentum`'s linear momentum.
    fn speed_momenta(
        &self,
        s: &[f64],
        speeds: &[usize],
        nu: Option<&[f64; 6]>,
        out: &mut [[f64; 6]],
        _turning: &mut [f64],
    ) -> bool {
        if nu.is_some() {
            return false;
        }
        out.fill([0.0; 6]);
        let mut add = |at: usize, x: f64, z: f64| {
            sim_components::base::add_momentum(speeds, out, at, [x, 0.0, z]);
        };
        let (x, m_z, (belt_cross, belt)) = (s[0], self.m_z(), self.belt_sway());
        let along = self.carriage() + self.chain.mass(x).0 + m_z;
        let (vx, vz) = if self.elastic { (V + X, V + Z) } else { (2, 3) };
        add(vx, along + belt_cross, 0.0);
        add(vz, 0.0, m_z + belt_cross - self.balance.coupling(1, 0));
        if self.elastic {
            add(V + Q, along + self.frame.as_ref().map_or(0.0, |f| f.mass) + belt, 0.0);
            add(V + U, m_z, 0.0);
        }
        if let Some((beam, mode)) = self.vertical() {
            let p0 = |x: f64| beam.shape_moments(mode.mass_per_m, x)[0];
            add(vx, 0.0, -slope(p0, x) * s[W]);
            add(V + W, 0.0, -(self.carriage() + m_z + p0(x) + self.belt_on_beam().1));
        }
        true
    }
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        let mut mass = sim_components::base::SpeedMass::new(speeds, out);
        if !self.elastic {
            let (xx, xz) = self.belt_mass(s[0], s[1]);
            let own = [
                self.m_x() + self.m_motors() + self.m_idlers[0] + self.chain.mass(s[0]).0 + xx,
                self.m_z() + self.m_motors() + self.idle_z(),
            ];
            mass.add(&[2, 3], |r, c| if r == c { own[r] } else { xz });
            return true;
        }
        let (at, whole) = (self.coordinates(), self.elastic_mass(s[X], s[Z]));
        let rates: Short<usize, MAX_COORDINATES> = at.iter().map(|c| V + c).collect();
        mass.add(&rates, |r, c| whole[r * rates.len() + c]);
        for k in 0..2 {
            mass.add_own(V + A + k, self.j_pulley);
            mass.add_own(V + PA + k, self.j_rotor);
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
        let k = self.gearbox.ratio / self.r;
        motors[0] = k * (tool[0] + tool[1]);
        motors[1] = k * (tool[0] - tool[1]);
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let k = self.r / (2.0 * self.gearbox.ratio);
        tool[0] = k * (motors[0] + motors[1]);
        tool[1] = k * (motors[0] - motors[1]);
    }

    fn state_len(&self) -> usize {
        if !self.elastic {
            N_RIGID
        } else if self.jump.is_some() {
            N_ELASTIC + 2 * JUMP_STATES
        } else {
            N_ELASTIC
        }
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let (x, z, r, ratio) = (tool[0], tool[1], self.r, self.gearbox.ratio);
        if !self.elastic {
            *state = vec![x, z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            let mut angle = [0.0; 2];
            self.inverse(tool, &mut angle);
            let lift = self.z_load(z) * r / 2.0;
            for (k, at_pulley) in [lift, -lift].into_iter().enumerate() {
                let shaft = (at_pulley - r * self.mesh.force(r * angle[k] / ratio)) / ratio;
                torque[k] = self.ripple.invert(shaft, angle[k]);
            }
            return;
        }
        // X balance: T1 = T3. Z balance: 2 T2 - T1 - T3 = W_z (`z_weight`). The belt total fixes the level.
        // The beam's sag lowers the tool under the Z axis's place on its belt: the belt holds the state's Z, not z.
        let geo = self.geo(x, z + self.sag(x).0);
        let mat = self.belt.static_material(
            &geo,
            &[0.0, self.z_load(z + self.sag(x).0) / 2.0, 0.0],
            self.held().iter().sum(),
        );
        let (a, b) = ((mat[0] - self.held()[0]) / self.r_mat, (self.held()[2] - mat[2]) / self.r_mat);
        let m: [f64; 3] = std::array::from_fn(|i| self.belt.section(geo[i], mat[i], 0.0, 0.0).material);
        *state = vec![0.0; self.state_len()];
        state[X] = x;
        state[Z] = z + self.sag(x).0;
        if self.vertical().is_some() {
            // The beam rests at its quasi-static sag: k w = (m_c + m_z) g.
            state[W] = self.sag(x).0;
        }
        for (k, (theta, belt_torque)) in
            [(a, self.r_mat * (m[0] - m[1])), (b, self.r_mat * (m[1] - m[2]))].into_iter().enumerate()
        {
            let gear = -belt_torque - r * self.mesh.force(r * theta);
            let phi = ratio * (theta + self.gears[k].static_twist_at(theta, gear));
            state[A + k] = theta;
            state[PA + k] = phi;
            torque[k] = self.ripple.invert(gear / ratio, phi);
        }
    }

    fn derivatives(&self, state: &[f64], torque: &[f64], out: &mut [f64]) {
        if self.elastic {
            self.elastic_derivatives(state, torque, out)
        } else {
            self.rigid_derivatives(state, torque, out)
        }
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let v = if self.elastic { V } else { 2 };
        pos.copy_from_slice(&s[0..2]);
        vel.copy_from_slice(&s[v..v + 2]);
        if self.elastic {
            // The tool is at the tip of the leaning Z axis, not at the carriage, and the carriage rides on the
            // frame: the workpiece stands on the floor, so the frame's sway is the tool's too.
            let tip = self.flex_at(s[Z]).2;
            pos[0] += tip * s[U] + s[Q];
            vel[0] += tip * s[V + U] + self.tip_slope(s[Z])[0] * s[U] * s[V + Z] + s[V + Q];
            // The leaning Z axis's tip rises by a u^2 (`rise_coefficients`).
            let [rise, d_rise, _] = self.rise_coefficients(s[Z]);
            pos[1] += rise * s[U] * s[U];
            vel[1] += 2.0 * rise * s[U] * s[V + U] + d_rise * s[U] * s[U] * s[V + Z];
            if self.vertical().is_some() {
                // The beam's deflection is a state: the carriage, and the tool with it, hangs w lower.
                pos[1] -= s[W];
                vel[1] -= s[V + W];
            } else {
                let (sag, slope) = self.sag(s[X]);
                pos[1] -= sag;
                vel[1] -= slope * s[V + X];
            }
        }
    }
    /// The carriage on the beam, against the frame: neither the frame's sway nor the Z axis's lean is in it.
    fn scale_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let v = if self.elastic { V } else { 2 };
        pos.copy_from_slice(&s[0..2]);
        vel.copy_from_slice(&s[v..v + 2]);
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        if !self.elastic {
            return s[2..4].copy_from_slice(vel);
        }
        // On a sagging beam the Z axis takes up the slope the carriage rides along (`tool_state`).
        let ride = if self.vertical().is_some() { 0.0 } else { self.sag(s[X]).1 * vel[0] };
        let vel = [vel[0], vel[1] + ride];
        s[V + X..V + X + 2].copy_from_slice(&vel);
        let mut rotors = [0.0; 2];
        self.inverse(&vel, &mut rotors);
        for k in 0..2 {
            (s[V + A + k], s[V + PA + k]) = (rotors[k] / self.gearbox.ratio, rotors[k]);
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        if self.elastic {
            pos.copy_from_slice(&s[PA..PA + 2]);
            vel.copy_from_slice(&s[V + PA..V + PA + 2]);
        } else {
            self.inverse(&s[0..2], pos);
            self.inverse(&s[2..4], vel);
        }
    }

    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        self.feedforward_torque_moving(pos, &[0.0; 2], acc, out);
    }
    /// The loss-free rigid model's (`rigid_solve`) torques for the tool's acceleration at its speed: its mass matrix, the
    /// belt's speed terms (`belt_speed_terms`), the growing chain's m' vx^2 / 2 and the weight.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let (belt_xx, belt_xz) = self.belt_mass(pos[0], pos[1]);
        let (belt_x, belt_z) = self.belt_speed_terms(vel[0], vel[1]);
        let (chain_mass, chain_growth) = self.chain.mass(pos[0]);
        let fx = (self.m_x() + self.m_motors() + self.m_idlers[0] + chain_mass + belt_xx) * acc[0]
            + belt_xz * acc[1]
            + 0.5 * chain_growth * vel[0] * vel[0]
            - belt_x;
        let fz =
            (self.m_z() + self.m_motors() + self.idle_z()) * acc[1] + belt_xz * acc[0] + self.z_load(pos[1]) - belt_z;
        let [px, pz] = self.feed_force.map_or([0.0; 2], |_| self.process_force());
        let (fx, fz) = (fx - px, fz - pz);
        let k = self.r / (2.0 * self.gearbox.ratio);
        out[0] = k * (fx + fz);
        out[1] = k * (fx - fz);
    }

    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        self.friction_torques(pos, vel, |_, guide, v, scale| guide.steady(v, scale).iter().sum(), out);
    }
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        _acc: &[f64],
        dt: f64,
        bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        bristles.resize(2, 0.0);
        self.friction_torques(pos, vel, |i, guide, v, scale| guide.planned(v, &mut bristles[i], scale, dt), out);
    }

    /// F_x = T3 - T1 on the carriage and F_z = 2 T2 - T1 - T3 on the Z axis carry the moved masses (without the pulleys
    /// and rotors of `feedforward_torque`), and the belt keeps its length: sum (T_i - P) L_i = 0 over the geometric
    /// section lengths L_i (the elastic law T = EA (L - l) / l to first order in T / EA). With d_i = T_i - P:
    /// d1 = -((F_x + F_z) L2 / 2 + F_x L3) / (L1 + L2 + L3), d3 = d1 + F_x, d2 = d1 + (F_x + F_z) / 2.
    fn rigid_tensions(&self, pos: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let fx = (self.m_x() + self.m_idlers[0] + self.chain.mass(pos[0]).0) * acc[0];
        let fz = (self.m_z() + self.idle_z()) * acc[1] + self.z_load(pos[1]);
        let l = self.geo(pos[0], pos[1]);
        let d1 = -((fx + fz) * l[1] / 2.0 + fx * l[2]) / (l[0] + l[1] + l[2]);
        let p = self.belt.pretension;
        out.extend([p + d1, p + d1 + (fx + fz) / 2.0, p + d1 + fx]);
    }

    /// `guide_loads` at the X acceleration of the tool: the X guide m_x g + |tilt|, the Z guide |side| + |tilt|, with
    /// side = m_z a_x and tilt = side 2 (z_com_drop - z) / guide_spacing.
    fn rigid_guide_loads(&self, pos: &[f64], acc: &[f64], out: &mut Vec<[f64; 2]>) {
        let (side, arm) = (self.m_z() * acc[X], 2.0 * (self.z_com_drop - pos[Z]) / self.guide_spacing);
        out.extend([[self.m_x() * self.g, side * arm], [0.0, side * (1.0 + arm.abs())]]);
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    /// Elastic: per motor its gearbox's spring in series with the two belt sections its pulley feeds and takes from (a:
    /// sections 1 and 2, b: 2 and 3), dT/dL = EA / l at the belt that carries the weight at rest at the pose (as `modal`),
    /// r r_mat sum EA / l at the pulley; the rotor (and gearbox input) on the motor's side, the pulley with the load (so
    /// the load's share and frequency err high and low: more is kept back). Referred to the motor over the ratio.
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        if !self.elastic {
            return Vec::new();
        }
        let (x, z) = (tool_pose[0], tool_pose[1] + self.sag(tool_pose[0]).0);
        let geo = self.geo(x, z);
        let rest = self.belt.static_material(&geo, &[0.0, self.z_load(z) / 2.0, 0.0], self.held().iter().sum());
        let k = |i: usize| self.belt.ea / rest[i];
        let whole = sim_components::control::rigid_inertias(self, tool_pose);
        [k(0) + k(1), k(1) + k(2)]
            .iter()
            .enumerate()
            .map(|(m, belt)| {
                let (gear, i2) = (&self.gears[m], self.gearbox.ratio * self.gearbox.ratio);
                let spring = 1.0 / (1.0 / gear.stiffness + gear.band_compliance + 1.0 / (self.r * self.r_mat * belt));
                sim_core::Train::of(spring / i2, self.j_rotor, whole[m])
            })
            .collect()
    }

    /// The lowest of `modes`: the lowest mode that moves the tool, which the input shaper aims at (with the default frame
    /// the frame swaying with the carriage on it, 18.7 Hz at (0.9, 0.05)).
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.modes(tool_pose).first().map(|mode| mode.hz)
    }

    /// Every mode of `modal` (those that move the tool), lowest first, so that the second shaper's `modes()[1]` is the
    /// next one that does: with the default frame and the leaning Z axis four, the frame swaying with the carriage on it,
    /// the carriage swaying against the frame with the Z axis leaning, the Z axis on its belt, and the Z axis's lean
    /// against the carriage (18.75, 30.68, 76.05 and 116.30 Hz at (0.9, 0.05)).
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.modal(tool_pose).into_iter().map(|(mode, _)| mode).collect()
    }
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        self.modal(tool_pose)
    }

    /// With effects.belt_wrap: the wrap at each motor pulley, from where `scene` puts the wheels next to it, the carriage
    /// idlers (`idler.radius_m`) beside the carriage (0.03 m either side of its middle) at the heights r + ri and
    /// -(r + ri). The spans to them are inner tangents that leave level, atan2(r + ri, d) = asin((r + ri) / D), at every
    /// pose: half a turn on each pulley wherever the carriage is (`mech::wrap_angle`). Only a wheel at another height
    /// would make it change with x.
    fn belt_wraps(&self, tool_pose: &[f64]) -> Vec<f64> {
        let Some(ri) = self.wrap_idler else { return Vec::new() };
        let (r, end, cx) = (self.r, 2.0 * self.span_min + self.axes[0].max, self.span_min + tool_pose[0]);
        [cx - 0.03 - ri, end - cx - 0.03 - ri]
            .iter()
            .map(|&d| wrap_angle(r, [d, r + ri, ri], [d, r + ri, ri]))
            .collect()
    }

    /// The mode of `resonance_hz`: the lowest eigenvector of `modal` in the layout of the state (x, z, q and u move, as far
    /// as the model has them), scaled so that the largest of the carriage's travel x, the Z axis's z and the tool's travel
    /// x + q + tip u (`tool_state`) is 1 m, and signed so that the larger of the first and the last is positive. Not to
    /// the tool's alone: high on the Z axis tip turns negative and the tool stands still in a mode at one height, where
    /// that scale would be infinite.
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        let (mode, mut shape) = self.modal(tool_pose).into_iter().next()?;
        let tool = shape[X] + shape[Q] + self.flex_at(tool_pose[1]).2 * shape[U];
        let largest = shape[X].abs().max(shape[Z].abs()).max(shape[W].abs()).max(tool.abs());
        let sign = if shape[X].abs() >= tool.abs() { shape[X].signum() } else { tool.signum() };
        shape.iter_mut().for_each(|v| *v *= sign / largest);
        Some((mode.hz, shape))
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn set_dwelling(&mut self, dwelling: bool) {
        self.dwelling = dwelling;
    }
    fn set_feed_force(&mut self, force: Option<&[f64]>) {
        self.feed_force = force.map(|f| [f[0], f[1]]);
    }
    /// The push acts on the contact point (`contact_state`) in either model; its power is the budget's crash row, not
    /// the process's.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push = Short::default();
        force.iter().for_each(|f| self.push.push(*f));
        true
    }
    fn set_axis_force(&mut self, force: &[f64]) -> bool {
        self.axis_push = [force[0], force[1]];
        true
    }
    /// The carriage on the beam and the Z axis on the carriage.
    fn axis_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let v = if self.elastic { V } else { 2 };
        pos.copy_from_slice(&s[..2]);
        vel.copy_from_slice(&s[v..v + 2]);
    }
    /// One belt round both motors: with the pulleys held x and z hang on its three sections together, V = sum EA / l (c . (x, z))^2 / 2
    /// with c = (1, 1), (0, -2), (-1, 1) (`modal`), beside the twist of the gearboxes: C = (sum EA / l c c^T)^-1 + J G^-1 J^T.
    fn axis_drive(&self, tool_pose: &[f64]) -> Option<sim_core::AxisDrive> {
        let (x, z) = (tool_pose[0], tool_pose[1] + self.sag(tool_pose[0]).0);
        let j = 0.5 * self.r / self.gearbox.ratio;
        let moves = vec![vec![j, j], vec![j, -j]];
        if !self.elastic {
            return Some(sim_core::AxisDrive { moves, compliance: vec![vec![0.0; 2]; 2] });
        }
        let rest =
            self.belt.static_material(&self.geo(x, z), &[0.0, self.z_load(z) / 2.0, 0.0], self.mat0.iter().sum());
        let k = |i: usize| self.belt.ea / rest[i];
        let (xx, zz, xz) = (k(0) + k(2), k(0) + 4.0 * k(1) + k(2), k(0) - k(2));
        let det = xx * zz - xz * xz;
        let mut compliance = vec![vec![zz / det, -xz / det], vec![-xz / det, xx / det]];
        for (m, gear) in self.gears.iter().enumerate() {
            let twist = (1.0 / gear.stiffness + gear.band_compliance) * self.gearbox.ratio * self.gearbox.ratio;
            for a in 0..2 {
                for b in 0..2 {
                    compliance[a][b] += twist * moves[a][m] * moves[b][m];
                }
            }
        }
        Some(sim_core::AxisDrive { moves, compliance })
    }
    /// The tool's two axes, or with the lean the elastic model's coordinates (`pushes_on_coordinates`).
    fn contact_axes(&self) -> usize {
        if self.pushes_on_coordinates() { self.coordinates().len() } else { 2 }
    }
    /// With the lean the elastic model's coordinates and their rates (`pushes_on_coordinates`); a payload pushed at
    /// its own point stood back by the lean from the Z axis's foot, which then went into the obstacle unheld (the
    /// T-gantry's move into a slab sprang back with 107 J out of the crash row). Else the tool's.
    fn contact_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        if !self.pushes_on_coordinates() {
            return self.tool_state(s, pos, vel);
        }
        for (k, &c) in self.coordinates().iter().enumerate() {
            (pos[k], vel[k]) = (s[c], s[V + c]);
        }
    }
    /// With the lean the contact's spring holds the lean through its lever, a mode faster than the load's on the belt:
    /// the move into a slab left 6.3e-5 of its supply out of the budget at the simulation's own refinement (4 times
    /// `sim.substeps`), 3.3e-5 at 8 times and 2.3e-5 at 16, near the 1.9e-5 that finer steps still leave.
    fn push_substeps(&self) -> u32 {
        if self.pushes_on_coordinates() { 4 } else { 1 }
    }
    /// The state with the coordinates at `at`, the rest as it is; else the rest at the tool pose `at`.
    fn contact_placed(&self, s: &[f64], at: &[f64], out: &mut Vec<f64>) {
        if !self.pushes_on_coordinates() {
            let mut torque = vec![0.0; self.motors().len()];
            return self.equilibrium(at, out, &mut torque);
        }
        out.clear();
        out.extend_from_slice(s);
        for (&c, &a) in self.coordinates().iter().zip(at) {
            out[c] = a;
        }
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        let v = if self.elastic { [s[V + X], s[V + Z]] } else { [s[2], s[3]] };
        (0..2).map(|k| self.stops.substeps(s[k], v[k], self.axes[k].max, dt)).max().unwrap_or(1)
    }

    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        let clamps = [0, 2].map(|i| (i, &self.clamps[i]));
        self.gears.iter().enumerate().map(|(k, g)| (k, &g.loose)).chain(clamps).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        let [first, _, last] = &mut self.clamps;
        self.gears.iter_mut().map(|g| &mut g.loose).chain([first, last]).collect()
    }

    fn memory(&self) -> Vec<f64> {
        Gearbox::anchors(&self.gears)
    }
    fn set_memory(&mut self, memory: &[f64]) {
        Gearbox::set_anchors(&mut self.gears, memory)
    }

    /// Belt tooth jump at each motor pulley (`ToothJump`): a positive slip of pulley A feeds section 1, of pulley B
    /// section 2.
    fn after_step(&mut self, s: &mut [f64], dt: f64) {
        self.jump_loss = 0.0;
        // The gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`).
        if self.elastic {
            for k in 0..2 {
                self.gears[k].commit(s[PA + k], s[A + k]);
            }
            let ([a, b], _) = self.fed_angles(s);
            let (geo, mat, longer) = (self.geo(s[X], s[Z]), self.mat(a, b), self.lean_lengths(s).0);
            for i in (0..3).filter(|&i| !self.cut[i]) {
                self.belt.pay_out(geo[i] + longer[i], mat[i], &mut self.clamps[i]);
            }
        }
        let Some(mut jump) = self.jump.clone() else { return };
        let wraps = self.belt_wraps(&[s[X], s[Z]]);
        for k in 0..2 {
            if let Some(&wrap) = wraps.get(k) {
                jump.set_wrap(wrap);
            }
            let (before, t) = (self.energy(s), self.sections(s).map(|f| f.tension));
            let at = JUMP + JUMP_STATES * k;
            let (rest, mut v) = ((self.j_pulley / (self.r * self.r)) - jump.mass, self.r * s[V + A + k]);
            if jump.update(&mut s[at..at + JUMP_STATES], t[k], t[k + 1], rest, &mut v) {
                s[V + A + k] = v / self.r;
                self.jump_loss += (before - self.energy(s)) / dt;
            }
        }
    }

    /// The belt's three sections, which can tear (`belt.1` from the left clamp round the pulleys to `belt.3`); the torn
    /// section is gone from the belt's forces and energy, so it needs the elastic belt. And the tool on its flange.
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        (1..=3)
            .map(|i| sim_core::FaultPart { id: format!("belt.{i}"), kinds: vec!["cut"], needs: Some("belt_stretch") })
            .chain([sim_core::FaultPart {
                id: "tool".into(),
                kinds: vec!["loose_on_flange"],
                needs: Some("tool_flex"),
            }])
            .chain(self.balance.fault_parts())
            .collect()
    }
    /// On the Z axis; a counterweight's rope runs over the carriage, so the carriage has to carry it.
    fn set_balance(&mut self, items: Vec<Balancer>) -> Result<(), String> {
        if let Some(n) = items.iter().position(|b| b.axis != "z") {
            return Err(format!("balancer[{n}].axis"));
        }
        if let Some(n) = items.iter().position(|b| b.mass > 0.0 && b.carried_by != ["x"]) {
            return Err(format!("balancer[{n}].carried_by"));
        }
        self.balance = Balance::placed(items, &[("x", "m"), ("z", "m")])?;
        Ok(())
    }

    /// A belt section is torn from severity 0.5 up and whole below it: a tear has no half, and a severity that ramps
    /// tears the belt where it passes the middle.
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        if (part, kind) == ("tool", "loose_on_flange") {
            self.flex.iter_mut().for_each(|f| f.play = severity * f.play_at_full);
            return self.flex.is_some();
        }
        let Some(i) = part.strip_prefix("belt.").and_then(|n| n.parse::<usize>().ok()).filter(|i| (1..=3).contains(i))
        else {
            return self.balance.set_fault(part, kind, severity);
        };
        if kind != "cut" {
            return false;
        }
        self.cut[i - 1] = severity >= 0.5;
        true
    }

    /// The gearboxes (where there are some) and the X and Z guides, in the order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some((law, viscous)) = &self.thermal else { return };
        let gearboxes = if self.gearbox.is_coupling() { 0 } else { 2 };
        // Each motor's seal and drag follow its own gearbox's oil, as a machine file's do.
        for k in 0..gearboxes {
            self.gears[k].efficiency = law.gearbox_efficiency(rises[k]);
            self.shaft[k].set_oil(law.viscosity_factor(rises[k]));
        }
        self.friction_x.viscous = viscous[0] * law.viscosity_factor(rises[gearboxes]);
        self.friction_z.viscous = viscous[1] * law.viscosity_factor(rises[gearboxes + 1]);
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out: Vec<SignalInfo> = (1..=3)
            .map(|i| {
                SignalInfo::new(format!("belt.{i}.tension"), &format!("belt-section-{i}"), "quantity-tension", "N")
            })
            .collect();
        for axis in &self.axes {
            out.push(SignalInfo::new(format!("axis.{}.belt_stretch", axis.id), axis.key, "quantity-belt-stretch", "m"));
            out.push(SignalInfo::new(format!("axis.{}.friction", axis.id), axis.key, "quantity-friction-force", "N"));
        }
        out.push(SignalInfo::new("frame.deflection", "frame", "quantity-deflection", "m"));
        out.push(SignalInfo::new("axis.x.tool_deflection", "axis-x", "quantity-tool-deflection", "m"));
        out.push(SignalInfo::new("belt.slack_time", "group-belt", "quantity-slack-time", "s"));
        for motor in &self.motors {
            out.push(SignalInfo::new(
                format!("pulley.{}.radial_load", motor.id),
                motor.key,
                "quantity-radial-load",
                "N",
            ));
        }
        for axis in &self.axes {
            out.push(SignalInfo::new(format!("axis.{}.guide_load", axis.id), axis.key, "quantity-guide-load", "N"));
        }
        for motor in &self.motors {
            out.push(SignalInfo::new(
                format!("gearbox.{}.output_torque", motor.id),
                motor.key,
                "quantity-gearbox-torque",
                "N m",
            ));
        }
        if self.jump.is_some() {
            for motor in &self.motors {
                out.push(SignalInfo::new(
                    format!("pulley.{}.tooth_jumps", motor.id),
                    motor.key,
                    "quantity-tooth-jumps",
                    "",
                ));
                out.push(SignalInfo::new(
                    format!("pulley.{}.tooth_slip", motor.id),
                    motor.key,
                    "quantity-tooth-slip",
                    "m",
                ));
            }
        }
        if self.span_mass.is_some() {
            out.extend((1..=8).map(|i| {
                SignalInfo::new(
                    format!("belt.span.{i}.frequency"),
                    &format!("belt-span-{i}"),
                    "quantity-span-frequency",
                    "Hz",
                )
            }));
            out.push(SignalInfo::new("belt.span_detuning", "group-belt", "quantity-span-detuning", ""));
        }
        if let Some(beam) = &self.beam {
            out.push(SignalInfo::new("beam.deflection", "group-beam", "quantity-deflection", "m"));
            if beam.ratings.modulus.is_some() {
                out.push(SignalInfo::new("beam.stress", "group-beam", "quantity-bending-stress", "Pa"));
            }
        }
        out.extend(self.balance.signal_infos());
        self.effect_infos(&mut out);
        out
    }

    fn rating_checks(&self) -> Vec<sim_core::RatingCheck> {
        self.beam.iter().flat_map(|b| b.ratings.checks()).chain(self.balance.checks()).collect()
    }

    /// The two guides. Their speeds are those of the carriage along the beam and of the Z axis.
    fn friction_contacts(&self) -> Vec<FrictionContact> {
        vec![
            FrictionContact { id: "axis.x", owner_key: "axis-x" },
            FrictionContact { id: "axis.z", owner_key: "axis-z" },
        ]
    }
    fn friction_curve(&self, i: usize, speed: f64, load_scale: f64) -> [f64; 3] {
        [&self.friction_x, &self.friction_z].get(i).map_or([0.0; 3], |f| f.steady(speed, load_scale))
    }

    /// The three belt sections, in the order of the signals `belt.<i>.tension`.
    fn belt_sections(&self) -> Vec<BeltSection> {
        ["belt-section-1", "belt-section-2", "belt-section-3"]
            .iter()
            .zip(["belt.1", "belt.2", "belt.3"])
            .map(|(&owner_key, id)| BeltSection { id, owner_key, pretension: self.belt.pretension })
            .collect()
    }

    /// Both gearboxes, where there are gearboxes (not on a direct drive, see `Gearbox::is_coupling`), and both guides.
    /// The X guide is shown by the carriage, the Z guide by the Z axis's column.
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        let part =
            |id, kind, owner_key, scene_part, scene_index| ThermalPart { id, kind, owner_key, scene_part, scene_index };
        let gearboxes = [
            part("gearbox_a", "gearbox", "motor-a", "gearbox", 0),
            part("gearbox_b", "gearbox", "motor-b", "gearbox", 1),
        ];
        let mut parts = if self.gearbox.is_coupling() { Vec::new() } else { gearboxes.to_vec() };
        parts.extend([
            part("guide_x", "guide", "axis-x", "carriage", 0),
            part("guide_z", "guide", "axis-z", "z-axis", 0),
        ]);
        parts
    }

    /// The rigid model has no belt stretch: it reports pretension, zero stretch, zero deflection and no slack.
    /// The belt wraps each motor pulley by half a turn, so the two sections that end there pull its shaft
    /// the same way: the radial load is the sum of their tensions. The gearbox torques are those at the
    /// outputs, positive where they turn the pulley forwards: in the elastic model what the gear's spring
    /// passes on to the pulley, in the rigid one what its solver works out.
    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (load_x, load_z) = self.guide_loads(s[Z], self.commanded_ax(s[X], s[Z], torque));
        if !self.elastic {
            let [_, _, ffx, ffz, _, _, gear_a, gear_b, ..] = self.rigid_solve(s, torque);
            out.extend([self.belt.pretension; 3]);
            out.extend([0.0, ffx, 0.0, ffz, 0.0, 0.0, 0.0]);
            out.extend([2.0 * self.belt.pretension, 2.0 * self.belt.pretension, load_x, load_z, gear_a, gear_b]);
            if let Some(mass) = self.span_mass {
                self.span_signals(s, mass, out);
            }
            self.beam_signals(s, out);
            self.balance_signals(s, torque, out);
            return;
        }
        let sec = self.sections(s);
        let (ffx, ffz, ..) = self.guide_friction(s[X], s[Z], [s[V + X], s[V + Z]], s[S], s[S + 1], torque);
        let (a, b) = (s[A], s[A + 1]);
        out.extend(sec.iter().map(|f| f.tension));
        out.extend([
            s[X] - self.r / 2.0 * (a + b),
            ffx,
            s[Z] - self.r / 2.0 * (a - b),
            ffz,
            s[Q],
            self.flex_at(s[Z]).2 * s[U],
            s[SLACK],
        ]);
        out.extend([sec[0].tension + sec[1].tension, sec[1].tension + sec[2].tension, load_x, load_z]);
        out.extend((0..2).map(|k| self.gears[k].torque(s[PA + k], s[V + PA + k], s[A + k], s[V + A + k]).output));
        if self.jump.is_some() {
            for k in 0..2 {
                out.extend([s[JUMP + JUMP_STATES * k + 4], s[JUMP + JUMP_STATES * k]]);
            }
        }
        if let Some(mass) = self.span_mass {
            self.span_signals(s, mass, out);
        }
        self.beam_signals(s, out);
        self.balance_signals(s, torque, out);
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque).0);
        if self.jump.is_some() {
            out.push(self.jump_loss);
        }
        if self.vertical().is_some() {
            out.push(self.beam_loss(s));
        }
        out.extend(self.balance_loss(s));
    }

    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, ARC, UPRIGHT, facing, inclined, round_pulleys};
        use sim_core::scene::{Stress, belt_along, drive_unit, idler};
        use std::f64::consts::{PI, TAU};
        let (x, z, r, ratio) = (s[0], s[1], self.r, self.gearbox.ratio);
        let (sx, sz, span) = (self.axes[0].max, self.axes[1].max, self.span_min);
        let (mut rotor, mut rotor_speed) = ([0.0; 2], [0.0; 2]);
        self.motor_state(s, &mut rotor, &mut rotor_speed);
        let pulley = if self.elastic { [s[A], s[A + 1]] } else { rotor.map(|p| p / ratio) };
        // Belt colour: tension relative to pretension, per section.
        let tension = if self.elastic { self.sections(s).map(|f| f.tension) } else { [self.belt.pretension; 3] };
        let shade =
            tension.map(|t| ((t - self.belt.pretension) / self.belt.pretension.max(1.0)).clamp(-1.0, 1.0) as f32);

        // The belt runs in one plane in front of the beam; the motors sit behind it at both ends.
        // The carriage rides on the beam at height 0; the Z axis hangs through it and rises with z.
        let y = -0.05;
        let (end, cx, half) = (2.0 * span + sx, span + x, 0.03);
        let (left, right, top, bottom) = (cx - half, cx + half, span + z, z - sz - span);
        let floor = -(sz + 2.0 * span + 0.2);
        // The beam has the height of the EXCT's profile, 170 mm; the posts stand under the ends of the carriage's
        // travel, where the EXCT's mounting plates are.
        let beam_half = 0.085;
        let part = Part::new;
        out.labels.clear();
        out.parts.clear();
        out.arrows.clear();
        let post = Shape::Box { size: [0.06, 0.06, -beam_half - floor] };
        // The beam sags under the carriage, and what rides on it with it.
        let drop = out.exaggeration * self.beam_low(s);
        let low = |at: f64| -Self::beam_drop([span, end - span], cx, drop, at);
        let pieces = if self.beam.is_some() { BEAM_PIECES } else { 1 };
        let long = (end - 0.14) / pieces as f64;
        let force = match (&self.beam, self.vertical()) {
            (Some(beam), Some(_)) => beam.stiffness(x) * self.beam_low(s),
            _ => self.on_beam_weight(),
        };
        // It hangs through: its upper edge is pressed, its lower one pulled.
        let stress = |from: f64, to: f64| {
            let beam = self.beam.as_ref()?;
            let [a, b] = [from, to].map(|at| self.beam_stress(beam, force, x, at - span));
            let ends = [a?, b?].map(|edge| [0.0, 0.0, -edge, 0.0]);
            Some(Stress { size: [0.07, 2.0 * beam_half], round: false, ends })
        };
        for k in 0..pieces {
            let (from, to) = (0.07 + k as f64 * long, 0.07 + (k + 1) as f64 * long);
            let (a, b) = (low(from), low(to));
            let rot = inclined((b - a).atan2(long));
            let mut along = |id, size: [f64; 2], y, z, color| {
                let shape = Shape::Box { size: [long, size[0], size[1]] };
                let part = part(id, shape, [0.5 * (from + to), y, z + 0.5 * (a + b)], color).facing(rot);
                out.parts.push(part.stressed(if id == "beam" { stress(from, to) } else { None }));
            };
            along("beam", [0.07, 2.0 * beam_half], 0.045, 0.0, [0.62, 0.64, 0.68]);
            for z in [-0.065, 0.065] {
                along("rail", [0.014, 0.02], 0.003, z, [0.75, 0.75, 0.79]);
            }
        }
        out.parts.extend([
            part("post", post.clone(), [span, 0.045, (floor - beam_half) / 2.0], [0.45, 0.47, 0.5]),
            part("post", post, [end - span, 0.045, (floor - beam_half) / 2.0], [0.45, 0.47, 0.5]),
            part("carriage", Shape::Box { size: [0.16, 0.02, 0.16] }, [cx, -0.02, -drop], [0.2, 0.22, 0.26]),
        ]);
        for (at, way) in [(span - 0.11, 1.0), (end - span + 0.11, -1.0)] {
            draw::limit_stop(&mut out.parts, [at, -0.02, 0.05], [way, 0.0, 0.0], [0.0, 0.03, 0.0]);
        }
        // The buffers stand on arms along the beam's front, out past its ends.
        for x in [0.5 * (span - 0.14 + 0.1), end - 0.5 * (span - 0.14 + 0.1)] {
            let size = [(0.1 - (span - 0.14)).abs().max(0.03), 0.016, 0.014];
            out.parts
                .push(part("limit-stop-bracket", Shape::Box { size }, [x, 0.002, 0.043], [0.6, 0.62, 0.65]).seen());
        }
        let from = out.parts.len();
        cable_chain(&mut out.parts, end, x, cx, beam_half, self.chain.length0);
        out.parts[from..].iter_mut().for_each(|p| p.pos[2] += low(p.pos[0]));
        let (mut hanging, lean) = self.hanging(s, out.exaggeration);
        for p in &mut hanging {
            p.pos[2] -= drop;
            if let Shape::Segment { to, .. } = &mut p.shape {
                to[2] -= drop;
            }
        }
        out.tool = hanging.iter().find(|p| p.id == "flange").map(|p| p.pos);
        let q = if self.elastic { s[Q] } else { 0.0 };
        let turn = |p: [f64; 2]| {
            let (sin, cos) = lean.sin_cos();
            [cx + (p[0] - cx) * cos - p[1] * sin, (p[0] - cx) * sin + p[1] * cos - drop]
        };
        out.parts.extend(hanging);
        // The Z axis's own chain in front of it, from the carriage to the Z axis's top.
        let (fixed, clamp, reach) = ([cx + 0.075, -0.095, 0.07 - drop], turn([cx - 0.015, top + 0.015]), 0.045);
        let from = out.parts.len();
        let (down, back) = ([0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]);
        let length = sz + span + 0.01 + PI * reach;
        draw::cable_chain(&mut out.parts, fixed, [clamp[0], -0.095, clamp[1]], down, back, reach, length);
        out.parts[from..].iter_mut().for_each(|p| p.id = "z-cable-chain");
        let dark = [0.16, 0.16, 0.17];
        let arm = Shape::Box { size: [0.03, 0.09, 0.012] };
        out.parts.push(part("chain-arm", arm, [cx + 0.065, -0.065, 0.07 - drop], dark).seen());
        let arm = Shape::Box { size: [0.03, 0.05, 0.02] };
        out.parts.push(part("chain-arm", arm, [clamp[0], -0.09, clamp[1]], dark).turned(lean).seen());
        // A counterweight behind the beam, a steel plate 160 by 40 mm on its rope from the Z axis's foot over two sheaves on
        // the carriage: down as Z goes up.
        for (_, _, mass, ratio) in self.balance.weights() {
            let height = mass / (7850.0 * 0.16 * 0.04);
            let (side, over, sheave) = (cx + 0.13, beam_half + 0.07 - drop, 0.02);
            let (at, foot) = (-beam_half - ratio * z - drop, turn([cx, bottom - 0.03]));
            let arm = Shape::Box { size: [side - foot[0], 0.02, 0.012] };
            out.parts.push(part("rope-arm", arm, [0.5 * (side + foot[0]), -0.075, foot[1]], dark).seen());
            let plate = Shape::Box { size: [0.012, 0.21, 0.03] };
            out.parts.push(part("rope-arm", plate, [side - 0.012, 0.028, over], dark).seen());
            let foot_plate = Shape::Box { size: [side - cx, 0.012, 0.03] };
            out.parts.push(part("rope-arm", foot_plate, [0.5 * (cx + side), -0.02, 0.095 - drop], dark).seen());
            let up = Shape::Box { size: [0.012, 0.012, over - 0.08 + drop] };
            out.parts.push(part("rope-arm", up, [side - 0.012, -0.02, 0.5 * (over + 0.08 - drop)], dark).seen());
            // In the plane across the beam, seen from -x: over the front sheave and the back one.
            let sheaves = [([0.055, over], -sheave), ([-0.11, over], -sheave)];
            let way = [([0.075, foot[1]], 0.0), sheaves[0], sheaves[1], ([-0.13, at], 0.0)];
            let (points, _) = round_pulleys(&way, false);
            for pair in points.windows(2) {
                let [a, b] = [pair[0], pair[1]].map(|p| [side, -p[0], p[1]]);
                let rope = Shape::Segment { to: b, width: 0.006 };
                out.parts.push(part("balancer-rope", rope, a, [0.3, 0.3, 0.33]));
            }
            // A rope running over to the back turns them about the axis across it.
            for ([y, up], _) in sheaves {
                let wheel = Shape::Cylinder { radius: sheave - 0.003, length: 0.012 };
                let rot = facing([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
                let part = part("sheave", wheel, [side, -y, up], [0.5, 0.5, 0.55]).facing(rot);
                out.parts.push(part.turned(-ratio * z / sheave).seen());
            }
            let weight = Shape::Box { size: [0.16, 0.04, height] };
            out.parts.push(part("counterweight", weight, [side, 0.13, at - height / 2.0], [0.3, 0.32, 0.36]));
        }
        // Positive pulley angles turn clockwise seen from the front (the top of the pulley moves right).
        // The belt runs over the top to the right as a rotor turns forwards: clockwise seen from the front.
        let ends = [[0.0, low(0.0)], [end, low(end)]];
        for (k, color) in [[0.9, 0.45, 0.1], [0.1, 0.45, 0.9]].into_iter().enumerate() {
            let motor = Motor::geared(rotor[k], true, color);
            drive_unit(&mut out.parts, ends[k], y, r, -pulley[k], motor);
            // Its cable, along the beam's back and down the post.
            let plug = motor.plug(&UPRIGHT, [ends[k][0], y + 0.015, ends[k][1]]);
            let post = if k == 0 { span } else { end - span };
            let way =
                [plug[0], plug[1], [post, 0.1, 0.03], [post, 0.085, -0.15], [post, 0.085, floor + 0.5 * draw::PLUG[1]]];
            draw::motor_cable(&mut out.parts, &way);
        }
        // Carriage idlers turn the belt from the beam into the Z axis; the idler at the bottom of
        // the Z axis turns it around. Each rolls with the belt that passes it (see the module comment): as Z rises, the
        // belt on its left goes up past the right side of the idlers there.
        let ri = 0.012;
        let beside = [-1.0, 1.0].map(|side| cx + side * (half + ri));
        for (ix, side, lower_travel) in [(beside[0], 1.0, z + 2.0 * x), (beside[1], -1.0, z - 2.0 * x)] {
            idler(&mut out.parts, [ix, r + ri - drop], y, ri, side * z / ri);
            idler(&mut out.parts, [ix, -r - ri - drop], y, ri, side * lower_travel / ri);
        }

        // The belt path from the clamp on the left to the clamp on the right: over the carriage, round the left motor's
        // pulley, back to the carriage, round the Z axis's foot, and the same on the right. Its length does not depend on
        // the pose, so teeth at fixed belt length travel around the pulleys by themselves. The Z axis's ends lean with it.
        let way = [
            (turn([left, top]), 0.0),
            ([beside[0], r + ri - drop], -ri),
            (ends[0], r),
            ([beside[0], -r - ri - drop], -ri),
            (turn([cx, bottom]), half),
            ([beside[1], -r - ri - drop], -ri),
            (ends[1], r),
            ([beside[1], r + ri - drop], -ri),
            (turn([right, top]), 0.0),
        ];
        let (points, lengths) = round_pulleys(&way, false);
        // Pulley k (from 1) has the points from here on, `ARC + 1` of them. The section of the belt changes in the middle of
        // each motor pulley; the free horizontal spans between those and the carriage sag.
        let first = |k: usize| 1 + (k - 1) * (ARC + 1);
        let section_of = |i: usize| [first(2), first(6)].iter().filter(|&&at| i >= at + ARC / 2).count();
        let level = [first(2), first(3), first(6), first(7)];
        // Sagging spans get points along their sag, drawn larger like the other deflections, but never deeper than a
        // quarter of the span. Each span has a pulley or idler under one end (the motor pulley under the upper spans,
        // the lower carriage idler under the lower ones) and one above or level at the other. It leaves the end with
        // the wheel under it level, as a belt does off a wrap, so the sag cannot cut into that wheel: the shape is
        // 27/4 t^2 (1 - t), deepest at a third of the span from the other end, at the depth of the parabola's middle.
        // The belt length of every point is that of the straight path, so the teeth keep their places on the belt
        // (`belt_along`).
        let weight = self.belt.mass_per_m * self.g;
        let (mut path, mut along, mut section) = (vec![points[0]], vec![0.0], Vec::new());
        for i in 1..points.len() {
            let (p, q, sec) = (points[i - 1], points[i], section_of(i - 1));
            let length = lengths[i] - lengths[i - 1];
            // The motor pulleys stand at the ends: an upper span has its pulley under the end at a pulley, a lower span its
            // idler under the end away from it.
            let sags = level.contains(&i);
            let level_at_q = i == level[0] || i == level[1];
            let sag =
                if sags { (out.exaggeration * span_sag(weight, length, tension[sec])).min(length / 4.0) } else { 0.0 };
            let pieces = if sags { SAG_PIECES } else { 1 };
            for k in 1..=pieces {
                let t = k as f64 / pieces as f64;
                let shape = if level_at_q { 6.75 * (1.0 - t) * (1.0 - t) * t } else { 6.75 * t * t * (1.0 - t) };
                path.push([p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]) - sag * shape]);
                along.push(lengths[i - 1] + t * length);
                section.push(sec);
            }
        }
        belt_along(&mut out.parts, &path, &along, y, 0.025, 0.04, |i| shade[section[i]]);

        // The belt's pull: on the carriage along X, on the Z axis along Z, and on each motor pulley's shaft, where
        // both sections that leave it pull the same way.
        let [t1, t2, t3] = tension;
        out.arrows.extend([
            Arrow { pos: [cx, y, 0.0], force: [t3 - t1, 0.0, 0.0], owner_key: self.axes[0].key },
            Arrow { pos: [cx, y, bottom], force: [0.0, 0.0, 2.0 * t2 - t1 - t3], owner_key: self.axes[1].key },
            Arrow { pos: [0.0, y, 0.0], force: [t1 + t2, 0.0, 0.0], owner_key: self.motors[0].key },
            Arrow { pos: [end, y, 0.0], force: [-(t2 + t3), 0.0, 0.0], owner_key: self.motors[1].key },
        ]);

        let rpm = |speed: f64| speed * 60.0 / TAU;
        out.labels.extend([
            Label {
                pos: [0.0, y, 0.11],
                owner_key: self.motors[0].key,
                value: rpm(rotor_speed[0]),
                unit_key: "unit-rpm",
                decimals: 0,
            },
            Label {
                pos: [end, y, 0.11],
                owner_key: self.motors[1].key,
                value: rpm(rotor_speed[1]),
                unit_key: "unit-rpm",
                decimals: 0,
            },
            Label { pos: [cx, y, top + 0.08], owner_key: self.axes[0].key, value: x, unit_key: "unit-m", decimals: 3 },
            Label {
                pos: [cx + 0.12, y, bottom],
                owner_key: self.axes[1].key,
                value: z,
                unit_key: "unit-m",
                decimals: 3,
            },
        ]);

        // The frame sways by q (x is the carriage on the frame): all of it moves, and the posts lean from the floor.
        let sway = out.exaggeration * q;
        let post_tilt = -(sway / (-beam_half - floor)).atan();
        for p in &mut out.parts {
            if p.id == "post" {
                p.pos[0] += sway / 2.0;
                p.angle = post_tilt;
            } else if let ("motor-cable", Shape::Segment { to, .. }) = (p.id, &mut p.shape) {
                // The cables down the posts lean with them.
                let share = |z: f64| ((z - floor) / (-beam_half - floor)).clamp(0.0, 1.0);
                p.pos[0] += sway * share(p.pos[2]);
                to[0] += sway * share(to[2]);
            } else {
                p.pos[0] += sway;
                if let Shape::Segment { to, .. } = &mut p.shape {
                    to[0] += sway;
                }
            }
        }
        out.labels.iter_mut().for_each(|l| l.pos[0] += sway);
        out.arrows.iter_mut().for_each(|a| a.pos[0] += sway);
        out.tool.iter_mut().for_each(|tool| tool[0] += sway);
    }

    /// The flange under the idler at the bottom of the Z axis, in the belt plane.
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        Some([self.span_min + tool_pose[0], -0.05, tool_pose[1] - self.axes[1].max - self.span_min - 0.042])
    }

    /// The frame, the carriage on its beam, the Z axis through it, what hangs from that and a counterweight.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        let scene = Scene::solid(|out| self.scene(s, out));
        let joints = vec![(0, 1), (1, 2), (2, 3), (1, 4)];
        sim_core::OwnParts::drawn(&scene.parts, joints, |part, _| match part.id {
            "beam" | "post" | "motor" | "gearbox" => Some(0),
            "carriage" => Some(1),
            "z-axis" => Some(2),
            "flange" | "payload" => Some(3),
            "counterweight" => Some(4),
            _ => None,
        })
    }
    /// What hangs from the carriage and moves through the work area: the Z axis, the flange and the payload, where
    /// `scene` draws them (unexaggerated), without drawing the rest: the live check asks for them every base step.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        let (sway, low) = (if self.elastic { s[Q] } else { 0.0 }, self.beam_low(s));
        let mut boxes = sim_core::scene::scene_boxes(&self.hanging(s, 1.0).0, &["z-axis", "flange", "payload"]);
        boxes.iter_mut().for_each(|b| (b.centre[0], b.centre[2]) = (b.centre[0] + sway, b.centre[2] - low));
        boxes
    }
}

/// How deep a slack belt span is drawn (before `Scene::exaggeration`), and the most any span sags in the drawing.
const SLACK_SAG: f64 = 0.015;
/// Straight pieces a beam that sags is drawn in.
const BEAM_PIECES: usize = 24;
/// Strips per sagging span: their lengthening over the chord is a little short of the smooth sag's.
const SAG_PIECES: usize = 6;

/// The sag at the middle of a horizontal belt span of `span` metres under `tension`, its weight `weight` N/m: the
/// shallow catenary's w L^2 / (8 T). A span without tension is drawn at `SLACK_SAG`.
fn span_sag(weight: f64, span: f64, tension: f64) -> f64 {
    if tension <= 0.0 { SLACK_SAG } else { (weight * span * span / (8.0 * tension)).min(SLACK_SAG) }
}

/// The cable chain on top of the beam, link by link, as on the EXCT: fixed near the right end, its lower run lies
/// on the beam, turns up in a loop and comes back on top to a bracket on the carriage. Its length stays, so the
/// loop moves half as far as the carriage (its upper run is length_at_zero + x / 2 long), and each link keeps its place
/// along the chain from the fixed end.
/// It is the model's chain (`effects.cable_chain`, `CableChain`): the run that moves with the carriage is
/// `length_at_zero + x / 2` long, so it is drawn with exactly that upper run; the chain's fixed end sits at the far end of
/// the beam (its loop is between that end and the bracket, half as far from it as the carriage), which is the same chain
/// as the model's (the moving run grows by half of every metre the carriage travels).
fn cable_chain(parts: &mut Vec<Part>, end: f64, x: f64, cx: f64, beam_half: f64, length0: f64) {
    use std::f64::consts::PI;
    // The EXCT-30's chain: 49 mm wide, 24 mm links, a loop of 90 mm radius just left of the bracket at x = 0.
    let (radius, height, width, pitch, depth) = (0.09, 0.024, 0.049, 0.03, 0.05);
    let (fixed, moving) = (end - 0.07, cx - 0.1);
    let upper = length0 + x / 2.0;
    let turn = moving - upper;
    let (low, high) = (beam_half + height / 2.0, beam_half + height / 2.0 + 2.0 * radius);
    let lower = fixed - turn;
    let colour = [0.16, 0.16, 0.17];
    // The links share the chain's length evenly, so the last one ends at the bracket.
    let length = lower + PI * radius + upper;
    let links = (length / pitch).round().max(1.0) as usize;
    let pitch = length / links as f64;
    parts.extend((0..links).map(|i| {
        let along = (i as f64 + 0.5) * pitch;
        let (pos, angle) = if along < lower {
            ([fixed - along, low], 0.0)
        } else if along < lower + PI * radius {
            let round = (along - lower) / radius;
            ([turn - radius * round.sin(), (low + high) / 2.0 - radius * round.cos()], -round)
        } else {
            ([turn + along - lower - PI * radius, high], -PI)
        };
        Part::new("cable-chain", Shape::Box { size: [0.9 * pitch, width, height] }, [pos[0], depth, pos[1]], colour)
            .turned(angle)
    }));
    // The bracket that carries the chain's end on the carriage.
    let (base, lift) = (0.08, high - height / 2.0);
    parts.push(Part::new(
        "chain-bracket",
        Shape::Box { size: [0.02, width, lift - base] },
        [moving, depth, (base + lift) / 2.0],
        colour,
    ));
}

#[cfg(test)]
mod scene_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_beam;
