//! Overhead crane: a bridge travelling on a runway (x), a trolley travelling along the bridge's girder (y), a hoist on
//! the trolley winding the rope on its drum, and the load hanging from the rope's end as a spherical pendulum on an
//! elastic rope. Each drive is a servo motor behind a gearbox, its wheel or drum the lever (`joint::RotaryJoint` with a
//! `transmission::Converter`): the motor turns i / r rad per metre of travel or of rope.
//!
//! The tool is the hook as the drives place it: the bridge's x, the trolley's y and the height z the drum's rope gives
//! the empty hook (m); the sway is the load's own (signals `load.*`, verdict residual-sway). The rope leaves the trolley's sheave at
//! T = (x_b, y_t, H) (`crane.rope_exit_height_m`) and runs straight to the load's point P (hook and load one point mass):
//!
//! ```text
//! L = |P - T|, u = (P - T) / L                   the rope's length and direction, sheave to load
//! e = L - l                                      its stretch over its free length l, paid out by the drum
//! t = EA e / l + c / l (L' - l')  if e > 0, else 0, and never below 0 (the rope goes slack: it cannot push)
//! V = EA e^2 / (2 l)                             its elastic energy while taut
//! ```
//!
//! The rope pulls the load with -t u, the trolley with t u (its x on the bridge, its y on the trolley; its z goes into
//! the rails), and the drum, through dV/dl, with t (1 + e / (2 l)) out (the damper's share as it is): the sway acts
//! back on both travel drives and the swing's stretch on the hoist. Equations of motion, rigid drives with the
//! rotors' inertia at the axis (i^2 J_rotor), the gearbox's efficiency on the power it passes (`Gearbox::loss_factor`):
//!
//! ```text
//! (m_b + m_t) x'' = drive_x + t u_x - F_roll,x + stops      m_t y'' = drive_y + t u_y - F_roll,y + stops
//! J_drum / r^2 l'' = drive_l + t (1 + e / (2 l)) + stops    m P'' = -t u - m g e_z
//! F_roll = w N tanh(v / v_s), N = (wheels' mass) g + t (-u_z)   (effects.guide_friction)
//! ```
//!
//! The pendulum's small swing has the period 2 pi sqrt(L / g) (`Machine::resonance_hz`, which the input shaper follows
//! with effects.shaper_follows_pose: the period of the rope's length where the plan stands, so a move that hoists while
//! it travels is shaped for the length as it changes). At rest the load hangs under the sheave on a rope stretched by
//! its weight, l = L / (1 + m g / EA); the motor angles of a pose (`inverse`) count on the empty hook's weight alone
//! (`kinematic_stretch`), so the drum stands still when the payload goes on or off. Pick and set-down are quasi-static
//! (`after_step`), or, with effects.floor_contact, the load stands on the floor until the rope carries it (`motion`).
//! With effects.rope_stretch off the rope is rigid, L = l, its tension the constraint force (`motion`); with the floor,
//! the load stands on it with the rope slack, and a rope that comes taut lifts it at once (`after_step`).
//!
//! What the model leaves out: the rope's bending at the sheave and the load's own turning (a bulky load twisting on its
//! sling: the load is a point mass).
//!
//! Four further effects, each its own switch (off: the model above, exactly), solved together by one mass matrix
//! (`full.rs`) over the coordinates x_c (bridge), y, l, the hook block's point P1 (3), with the effects the sling's span
//! d = P2 - P1 (3) and the bridge's yaw psi; the rigid rope there is the constraint L = l on these coordinates, its
//! tension the multiplier:
//!
//! - effects.rope_mass: a rope of mass mu per metre (`rope.mass_per_m_kg_m`, 0.0035 d^2 kg/m for a steel wire rope of d mm).
//!   A straight rope of free length l from the sheave S to P1, its material's velocity linear along it from v_A = v_S + l'
//!   u (the rope runs off the sheave at the drum's speed) to v_P, has the kinetic energy
//!   K = mu l / 6 (|v_A|^2 + v_A . v_P + |v_P|^2); the rope wound on the drum, mu (capacity - l) of it, moves with the
//!   trolley and the drum's surface, K = mu (capacity - l) (|v_S|^2 + l'^2) / 2. Its weight is
//!   V = mu g [l (H + z_P) / 2 + (capacity - l) H] (the hanging part at its middle). Lagrange's equations (the mass mu l
//!   grows with the paid-out l, so d/dt of the momentum has the mu l' terms and dK/dl is a force on the drum) give the
//!   mass matrix and the speed terms of `full.rs`; nothing is booked as loss. The tension differs along the rope by the
//!   weight below: at the drum the load's weight plus mu g times the height hanging, (m + mu l) g, at the hook m g; the
//!   signal `rope.tension` is the drum's end (the highest), `rope.shortfall` is judged at the hook's end.
//! - effects.hook_block: the hook block (`crane.hook_mass_kg`) hangs on the rope at P1, the load under it at P2 = P1 + d
//!   on a sling of length l_s (`crane.sling_length_m`): a spherical double pendulum. The sling is a rope of the main
//!   rope's EA and damping, t_s = EA e_s / l_s + c e_s' / l_s, e_s = |d| - l_s, never below 0 and 0 while e_s <= 0: it
//!   goes slack where the load stands on the floor and the hook block goes lower, or in a bounce, and takes the jerk in
//!   its stretch when it comes taut again. Signals of the load (sway, position) are P2's.
//! - effects.joint_elasticity: each drive is the elastic joint other machines use (`RotaryJoint::rotor`): the gearbox's
//!   stiffness, damping and backlash between the rotor (an angle and a speed of its own) and the wheel or drum.
//! - effects.bridge_skew: the bridge a rigid girder on two end carriages, each with a drive of the bridge's motor config
//!   (the bridge's command shared equally between them), the wheels' lateral stiffness holding the yaw psi =
//!   (x_B - x_A) / gauge with the moment k_psi psi, k_psi = k_lat b^2 / 2. The trolley at y on the girder is at x = x_c +
//!   psi (y - y_c); its place shares the load between the two sides.
//!
//! With effects.floor_contact the standing load rubs on the floor with Coulomb friction mu_f N (smoothed over
//! `crane.rolling_smoothing_m_s`), N the floor's push; the rigid rope respects the floor too (`motion`).

use sim_components::catalog::motor_config;
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction, ThermalFeedback};
use sim_components::rigid::{V3, add, dot};
use sim_components::transmission::Converter;
use sim_core::{
    AxisInfo, Config, ConfigError, ENERGY_PARTS, LOSS_PREFIX, Label, Machine, MachineEntry, MotorInfo, Part,
    RatingCheck, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};
use std::f64::consts::TAU;

mod full;

pub static ENTRY: MachineEntry = MachineEntry {
    id: "overhead-crane",
    key: "machine-overhead-crane",
    default_config: include_str!("../config/crane.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: "",
    build,
    suite_configs,
};

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 8] = [
    "guide_friction",
    "rope_damping",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "holding_brake",
];

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a named part's since 26 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 50] = [
    "drive.hoist.back_emf_constant_v_s_rad = 1.3162",
    "drive.hoist.current_kp_v_a = 67.58",
    "drive.hoist.current_tn_s = 0.01331",
    "drive.hoist.max_speed_rad_s = 502.5",
    "drive.hoist.no_load_speed_rad_s = 502.5",
    "drive.hoist.peak_torque_nm = 24.0",
    "drive.hoist.rated_torque_nm = 6.6",
    "drive.hoist.velocity_kp_nm_s_rad = 0.15",
    "gearbox.efficiency = 0.94",
    "gearbox.hoist.efficiency = 0.92",
    "gearbox.hoist.efficiency_torque_nm = 300.0",
    "gearbox.hoist.inertia_at_input_kgm2 = 0.0001",
    "gearbox.inertia_at_input_kgm2 = 5e-05",
    "gearbox.no_load_torque_nm = 0.1",
    "gearbox.ratio = 30.0",
    "gearbox.trolley.efficiency = 0.94",
    "gearbox.trolley.inertia_at_input_kgm2 = 5e-05",
    "motor.brake_torque_nm = 4.0",
    "motor.hoist.brake_torque_nm = 12.0",
    "motor.hoist.cogging_nm = 0.03",
    "motor.hoist.d_inductance_h = 0.02703",
    "motor.hoist.friction_breakaway_nm = 0.09",
    "motor.hoist.friction_coulomb_nm = 0.06",
    "motor.hoist.friction_viscous_nm_s_rad = 0.0002",
    "motor.hoist.inductance_h = 0.02703",
    "motor.hoist.max_current_a = 24.0",
    "motor.hoist.rated_current_a = 5.6",
    "motor.hoist.resistance_ohm = 2.031",
    "motor.hoist.rotor_inertia_kgm2 = 0.00035",
    "motor.hoist.stall_current_a = 6.7",
    "motor.hoist.thermal_time_constant_s = 2400.0",
    "motor.hoist.torque_constant_at_max_current_nm_a = 1.0",
    "motor.hoist.torque_constant_nm_a = 1.19403",
    "gearbox.stiffness_nm_rad = 20000.0",
    "gearbox.stiffness_k2_nm_rad = 20000.0",
    "gearbox.stiffness_k3_nm_rad = 20000.0",
    "gearbox.stiffness_t1_nm = 10.0",
    "gearbox.stiffness_t2_nm = 30.0",
    "gearbox.hoist.stiffness_nm_rad = 20000.0",
    "gearbox.hoist.stiffness_k2_nm_rad = 20000.0",
    "gearbox.hoist.stiffness_k3_nm_rad = 20000.0",
    "gearbox.hoist.stiffness_t1_nm = 10.0",
    "gearbox.hoist.stiffness_t2_nm = 30.0",
    "gearbox.trolley.stiffness_nm_rad = 20000.0",
    "gearbox.trolley.stiffness_k2_nm_rad = 20000.0",
    "gearbox.trolley.stiffness_k3_nm_rad = 20000.0",
    "gearbox.trolley.stiffness_t1_nm = 10.0",
    "gearbox.trolley.stiffness_t2_nm = 30.0",
    "gearbox.efficiency_torque_nm = 40.0",
    "gearbox.trolley.efficiency_torque_nm = 40.0",
];

/// The shipped config with `HAND_VALUES`.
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
    cfg.set_text("crane.stop_damping_n_s_m = 0.0").unwrap();
    cfg.set_text("hoist.stop_damping_n_s_m = 0.0").unwrap();
    cfg
}

/// Loss-free elastic and rigid ropes, with and without the payload. Gravity stays on: without it the load has nothing
/// to hang by.
fn suite_configs() -> Vec<Config> {
    [(true, true), (true, false), (false, true), (false, false)]
        .into_iter()
        .map(|(elastic, payload)| {
            let mut cfg = lossless_config();
            cfg.set_text(&format!("effects.rope_stretch = {elastic}")).unwrap();
            cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
            cfg
        })
        .collect()
}

/// The shipped config with the input shaper on (the travel moves shaped against the sway, its period following the
/// rope's length): what `sim-cli verdicts overhead-crane --set effects.input_shaping=true` runs.
pub fn shaped_config() -> Config {
    let mut cfg = ENTRY.config();
    cfg.set_text("effects.input_shaping = true").unwrap();
    cfg
}

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(Crane::new(cfg)?))
}

const MOTOR_IDS: [&str; 3] = ["bridge", "trolley", "hoist"];
const MOTOR_KEYS: [&str; 3] = ["motor-bridge", "motor-trolley", "motor-hoist"];
const GEARBOX_IDS: [&str; 3] = ["gearbox_bridge", "gearbox_trolley", "gearbox_hoist"];
const AXIS_IDS: [&str; 3] = ["x", "y", "z"];
const AXIS_KEYS: [&str; 3] = ["axis-x", "axis-y", "axis-z"];

/// The state: bridge x, trolley y, the rope's free length l, their rates; the load's place P and its speed; the three
/// brakes' deflections. With the new effects more follow (`Layout`): the bridge's yaw, its rate and the second carriage's
/// brake; the sling's span and its rate; the rotors' angles and speeds.
const RATES: usize = 3;
const LOAD: usize = 6;
const LOAD_SPEED: usize = 9;
const BRAKES: usize = 12;
const STATE_LEN: usize = 15;
/// How far over the floor (m), and how fast up from it (m/s), the payload on the sling still stands: its height and speed
/// P1 + d, P1' + d' round by an ulp of P1's.
const FLOOR_ROUNDING: f64 = 1e-12;
/// The hook block's and the payload's boxes as the scene draws them, centred on their points (m, x y z).
const HOOK_BOX: V3 = [0.12, 0.08, 0.16];
const PAYLOAD_BOX: V3 = [0.6, 0.6, 0.4];
/// Without the sling the payload hangs right under the hook block.
const PAYLOAD_UNDER: V3 = [0.0, 0.0, -0.3];
/// The rope as drawn, m: twice as thick as a steel rope of 0.126 kg/m is, or it is not seen at a crane's distance.
const ROPE_WIDTH: f64 = 0.012;

/// Where the states of the new effects sit, and the generalised coordinates of `full.rs`.
#[derive(Debug, Clone)]
struct Layout {
    /// effects.bridge_skew: the state index of the yaw psi (then psi', the second carriage's brake).
    skew: Option<usize>,
    /// effects.hook_block: the sling's span d = P2 - P1 from the hook block to the payload, and its rate.
    sling: Option<usize>,
    /// effects.joint_elasticity: the rotors' angles, then their speeds (one each per drive).
    rotor: Option<usize>,
    /// Number of drives (3, and the second bridge carriage's with the skew) and of states.
    drives: usize,
    len: usize,
    /// Per generalised coordinate: its place in the state and its rate's.
    pos: Vec<usize>,
    vel: Vec<usize>,
}

impl Layout {
    fn new(skew: bool, sling: bool, elastic: bool) -> Self {
        let mut len = STATE_LEN;
        let drives = 3 + skew as usize;
        let mut pos: Vec<usize> = vec![0, 1, 2, LOAD, LOAD + 1, LOAD + 2];
        let mut vel: Vec<usize> = vec![RATES, RATES + 1, RATES + 2, LOAD_SPEED, LOAD_SPEED + 1, LOAD_SPEED + 2];
        let mut take = |n: usize| {
            len += n;
            len - n
        };
        let sk = skew.then(|| take(3));
        let sl = sling.then(|| take(6));
        let ro = elastic.then(|| take(2 * drives));
        if let Some(a) = sl {
            pos.extend([a, a + 1, a + 2]);
            vel.extend([a + 3, a + 4, a + 5]);
        }
        if let Some(k) = sk {
            pos.push(k);
            vel.push(k + 1);
        }
        Self { skew: sk, sling: sl, rotor: ro, drives, len, pos, vel }
    }
}

/// The bridge on two end carriages (effects.bridge_skew).
#[derive(Debug, Clone, Copy)]
struct Skew {
    /// The rails' distance, the girder's yaw inertia m_b gauge^2 / 12, the wheels' holding moment per rad and its damper.
    gauge: f64,
    inertia: f64,
    stiffness: f64,
    damping: f64,
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// The rope at one moment.
#[derive(Debug, Clone, Copy)]
pub struct Rope {
    /// Its length L from the sheave to the load, and the unit vector u along it.
    pub length: f64,
    pub u: V3,
    /// L' and the stretch e = L - l.
    pub rate: f64,
    pub stretch: f64,
    /// The tension on its ends (on the load and the trolley), its pull on the drum (dV/dl plus the damper), and the
    /// damper's share of both.
    pub tension: f64,
    pub drum: f64,
    pub damper: f64,
}

/// The accelerations and gearbox forces of one moment.
struct Motion {
    /// x'', y'', l''.
    acc: [f64; 3],
    load_acc: V3,
    /// Per drive: the force into its gearbox (after the rotor's acceleration) and out of it, at the axis (N).
    into: [f64; 3],
    out: [f64; 3],
    brake_rates: [f64; 3],
    /// What the rope gives each axis (its pull, the drum's for the hoist) and the rolling resistance (N).
    rope: [f64; 3],
    rolling: [f64; 3],
    /// The floor's push on the load (N), 0 unless it stands on it, and the power its friction takes (W).
    floor_force: f64,
    floor_power: f64,
    rope_state: Rope,
    /// What `full.rs` solved besides: per drive and per generalised coordinate.
    full: Option<Box<full::Extra>>,
}

#[derive(Clone)]
pub struct Crane {
    /// Bridge, trolley, hoist: each in N and m at its axis.
    drives: [RotaryJoint; 3],
    /// The masses each axis moves (bridge with trolley, trolley, the drum's inertia at the rope).
    masses: [f64; 3],
    bridge: f64,
    trolley: f64,
    hook: f64,
    payload: f64,
    attached: bool,
    /// The payload went on or off since the last step: `after_step` sets the rope to its weight.
    picked: bool,
    /// What that took out of the energy over the last step (W), booked with `power.other`.
    pick_loss: f64,
    /// effects.floor_contact: the height of the load's point when it stands on the floor (`crane.floor_height_m`).
    floor: Option<f64>,
    /// Coulomb friction coefficient between the standing load and the floor.
    floor_friction: f64,
    /// crane.hook_block_friction_coefficient: the hook block rubbing along the payload's faces.
    hook_friction: f64,
    height: f64,
    /// Where the girder's middle is along the trolley's y (the yaw turns about it).
    y_centre: f64,
    /// The rope's mass per metre (effects.rope_mass; 0 off) and the rope the drum holds.
    rope_mass: f64,
    capacity: f64,
    /// effects.hook_block: the sling's length.
    sling: Option<f64>,
    /// effects.hook_block with the floor: the payload was let go and is a free body in the equations (its place P2 = P1 +
    /// d, the span's coordinates, its weight and the contacts of the floor and the hook block the only forces on it: it
    /// falls, lands on the floor, stands, the hook block meets its box, `faces`) until the next pick. A pick takes it
    /// where it is if the sling reaches it (`reach` at most the sling's length: `in_place`), else this one is gone and
    /// the next load appears under the hook block (`appear`), as the first pick's did.
    free: bool,
    in_place: bool,
    appear: bool,
    /// The span at the last `after_step` while the payload is a mass in the equations: its length and its part along the
    /// floor (m).
    reach: [f64; 2],
    /// effects.joint_elasticity.
    elastic_drives: bool,
    /// effects.bridge_skew: the yaw and the second end carriage's drive (the first is `drives[0]`).
    skew: Option<Skew>,
    side_b: Option<RotaryJoint>,
    /// One of the four effects above is on: the motion is `full.rs`'s.
    full: bool,
    layout: Layout,
    /// effects.rope_stretch: the elastic rope; off, the rigid reference.
    elastic: bool,
    ea: f64,
    damping: f64,
    t_min: f64,
    t_max: f64,
    rolling: f64,
    rolling_smoothing: f64,
    g: f64,
    sway_limit: f64,
    brake_limit: f64,
    drum_radius: f64,
    /// For the scene: the bridge's and the trolley's wheels' radius and the bridge's wheelbase, m.
    wheels: [f64; 2],
    wheelbase: f64,
    strokes: [f64; 2],
    /// How far in the end stop of a travel stands at severity 1 of `stop.x/moved`, m.
    stop_moved_at_full: f64,
    /// `hook/caught`: what the hook block hangs on gives way by that at severity 1, N/m (the law), how stiff it is now, and where it
    /// caught.
    snag_at_full: f64,
    snag: Option<(f64, V3)>,
    dwelling: bool,
    brake_engaged: bool,
    /// An obstacle's push on the contact coordinates (`contact_state`: the load's point, and with the hook block the
    /// payload's), held until changed; empty for none.
    push: Vec<f64>,
    thermal: Option<ThermalFeedback>,
    axes: Vec<AxisInfo>,
    motors: Vec<MotorInfo>,
}

impl Crane {
    /// What each gearbox gives its wheel or drum, N m: its force at the axis on that lever. Of a skewing bridge's two
    /// gearboxes (`skew`) the one that gives more.
    fn gear_torques(&self, s: &[f64], torque: &[f64]) -> [f64; 3] {
        let force = match self.layout.rotor.filter(|_| self.full) {
            Some(r0) => {
                let of = |d: usize| {
                    let (pos, speed) = self.travel(s, d);
                    self.drive(d).gearbox.torque(s[r0 + d], s[r0 + self.layout.drives + d], pos, speed).output
                };
                let bridge = match self.skew {
                    Some(_) if of(3).abs() > of(0).abs() => of(3),
                    _ => of(0),
                };
                [bridge, of(1), of(2)]
            }
            None => self.motion(s, torque).out,
        };
        std::array::from_fn(|k| force[k] * [self.wheels[0], self.wheels[1], self.drum_radius][k])
    }

    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let stops = |table: &str| -> Result<HardStop, ConfigError> {
            Ok(if cfg.bool("effects.hard_stops")? {
                HardStop {
                    stiffness: cfg.positive(&format!("{table}.stop_stiffness_n_m"))?,
                    damping: cfg.non_negative(&format!("{table}.stop_damping_n_s_m"))?,
                    ..HardStop::NONE
                }
            } else {
                HardStop::NONE
            })
        };
        let wheel_radii = [cfg.positive("crane.bridge_wheel_radius_m")?, cfg.positive("crane.trolley_wheel_radius_m")?];
        let strokes = [cfg.positive("crane.bridge_stroke_m")?, cfg.positive("crane.trolley_stroke_m")?];
        let drum_radius = cfg.positive("hoist.drum_radius_m")?;
        let levers = [wheel_radii[0], wheel_radii[1], drum_radius];
        let ranges = [(0.0, strokes[0]), (0.0, strokes[1]), (0.0, cfg.positive("hoist.capacity_m")?)];
        let tables = ["crane", "crane", "hoist"];
        // What each drive's wheel or drum moves rigidly, at its travel: the mesh friction's bristle is capped by the
        // lighter of it and the rotor (`Converter::apply_to`); the load hangs on the elastic rope.
        let (bridge, trolley) = (cfg.positive("crane.bridge_mass_kg")?, cfg.positive("crane.trolley_mass_kg")?);
        let masses =
            [bridge + trolley, trolley, cfg.positive("hoist.drum_inertia_kgm2")? / (drum_radius * drum_radius)];
        let mut drives = Vec::new();
        for k in 0..3 {
            // Each drive with its own motor, gearbox and drive tables (`[motor.hoist]` over `[motor]`).
            let own = motor_config(cfg, MOTOR_IDS[k])?;
            let mut joint = RotaryJoint::with(&own, ShaftFriction::NONE, stops(tables[k])?, ranges[k])?;
            Converter {
                lever: levers[k],
                stiffness: f64::INFINITY,
                backlash: 0.0,
                efficiency: 1.0,
                inertia: 0.0,
                damping_ratio: 0.0,
            }
            .apply_to(&own, &mut joint, masses[k])?;
            if k < 2 {
                joint.gearbox.loose.end = sim_core::LooseEnd::Wheel;
            }
            drives.push(joint);
        }
        let drives: [RotaryJoint; 3] = drives.try_into().map_err(|_| ConfigError::Invalid("motor".into()))?;
        let height = cfg.positive("crane.rope_exit_height_m")?;
        let (min, max) = (cfg.f64s("workspace.tool_min")?, cfg.f64s("workspace.tool_max")?);
        let inside = |k: usize, lo: f64, hi: f64| min[k] >= lo && max[k] <= hi && min[k] < max[k];
        if min.len() != 3 || max.len() != 3 || !inside(0, 0.0, strokes[0]) || !inside(1, 0.0, strokes[1]) {
            return Err(ConfigError::Invalid("workspace.tool_max".into()));
        }
        if !(inside(2, 0.0, height) && height - min[2] < ranges[2].1) {
            return Err(ConfigError::Invalid("workspace.tool_min".into()));
        }
        let axes = (0..3)
            .map(|k| {
                let get = |what: &str, rate: &str| cfg.positive(&format!("axis.{}.max_{what}_m_{rate}", AXIS_IDS[k]));
                Ok(AxisInfo {
                    id: AXIS_IDS[k],
                    key: AXIS_KEYS[k],
                    unit: "m",
                    min: min[k],
                    max: max[k],
                    max_vel: get("velocity", "s")?,
                    max_acc: get("acceleration", "s2")?,
                    max_jerk: get("jerk", "s3")?,
                })
            })
            .collect::<Result<Vec<_>, ConfigError>>()?;
        let t_min = cfg.non_negative("rope.min_tension_n")?;
        let t_max = cfg.positive("rope.breaking_load_n")? / cfg.positive("rope.safety_factor")?;
        let hoist = motor_config(cfg, "hoist")?;
        let flag = |name: &str| -> Result<bool, ConfigError> {
            let key = format!("effects.{name}");
            Ok(cfg.get(&key).is_ok() && cfg.bool(&key)?)
        };
        let (rope_mass_on, hook_block, elastic_drives, skew_on) =
            (flag("rope_mass")?, flag("hook_block")?, flag("joint_elasticity")?, flag("bridge_skew")?);
        let full = rope_mass_on || hook_block || elastic_drives || skew_on;
        let mass_per_m = cfg.non_negative("rope.mass_per_m_kg_m")?;
        let sling = cfg.positive("crane.sling_length_m")?;
        let (gauge, wheelbase) = (cfg.positive("crane.bridge_gauge_m")?, cfg.positive("crane.bridge_wheelbase_m")?);
        let lateral = cfg.positive("crane.bridge_wheel_lateral_stiffness_n_m")?;
        let ratio = cfg.non_negative("crane.bridge_skew_damping_ratio")?;
        let yaw_inertia = bridge * gauge * gauge / 12.0;
        let yaw_stiffness = lateral * wheelbase * wheelbase / 2.0;
        let skew = skew_on.then(|| Skew {
            gauge,
            inertia: yaw_inertia,
            stiffness: yaw_stiffness,
            damping: if cfg.bool("effects.guide_friction").unwrap_or(false) {
                2.0 * ratio * (yaw_stiffness * yaw_inertia).sqrt()
            } else {
                0.0
            },
        });
        let side_b = skew.is_some().then(|| drives[0].clone());
        Ok(Self {
            floor_friction: cfg.non_negative("crane.floor_friction_coefficient")?,
            hook_friction: cfg.non_negative("crane.hook_block_friction_coefficient")?,
            y_centre: 0.5 * strokes[1],
            rope_mass: if rope_mass_on { mass_per_m } else { 0.0 },
            capacity: cfg.positive("hoist.capacity_m")?,
            sling: hook_block.then_some(sling),
            elastic_drives,
            layout: Layout::new(skew.is_some(), hook_block, elastic_drives),
            skew,
            side_b,
            full,
            masses,
            drives,
            bridge,
            trolley,
            hook: cfg.positive("crane.hook_mass_kg")?,
            payload: if cfg.bool("effects.payload")? { cfg.non_negative("crane.payload_kg")? } else { 0.0 },
            attached: true,
            free: false,
            in_place: false,
            appear: false,
            reach: [0.0; 2],
            picked: false,
            pick_loss: 0.0,
            floor: if cfg.bool("effects.floor_contact")? {
                Some(cfg.non_negative("crane.floor_height_m")?)
            } else {
                None
            },
            height,
            elastic: cfg.bool("effects.rope_stretch")?,
            ea: cfg.positive("rope.ea_n")?,
            damping: if cfg.bool("effects.rope_damping")? {
                cfg.non_negative("rope.specific_damping_n_s")?
            } else {
                0.0
            },
            t_min,
            t_max,
            rolling: if cfg.bool("effects.guide_friction")? {
                cfg.non_negative("crane.rolling_coefficient")?
            } else {
                0.0
            },
            rolling_smoothing: cfg.positive("crane.rolling_smoothing_m_s")?,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            sway_limit: cfg.positive("crane.residual_sway_max_m")?,
            brake_limit: hoist.non_negative("motor.brake_torque_nm")? / cfg.positive("hoist.brake_safety_factor")?,
            drum_radius,
            wheels: wheel_radii,
            wheelbase,
            strokes,
            stop_moved_at_full: sim_components::inject::law(cfg, "stop_moved_at_full_m")?,
            snag_at_full: sim_components::inject::law(cfg, "hook_snag_stiffness_at_full_n_m")?,
            snag: None,
            dwelling: false,
            brake_engaged: false,
            push: Vec::new(),
            thermal: ThermalFeedback::from_config(cfg)?,
            axes,
            motors: (0..3).map(|k| MotorInfo { id: MOTOR_IDS[k], key: MOTOR_KEYS[k] }).collect(),
        })
    }

    /// What is not the crane's own on the hook's point (an obstacle's push, `set_tool_force`, and what the hook has caught on) and, with
    /// the hook block, on the payload's (N).
    fn push_on(&self, s: &[f64]) -> (V3, V3) {
        let at = |k: usize| self.push.get(k).copied().unwrap_or(0.0);
        let (mut hook, payload) = ([at(0), at(1), at(2)], [at(3), at(4), at(5)]);
        if self.snag.is_some() {
            hook = add(hook, self.snagged(s).0);
        }
        (hook, payload)
    }

    /// The force of what the hook has caught on, k (x0 - x), and its energy k |x0 - x|^2 / 2 (N, J).
    fn snagged(&self, s: &[f64]) -> (V3, f64) {
        let Some((k, place)) = self.snag.filter(|(_, at)| !at[0].is_nan()) else { return ([0.0; 3], 0.0) };
        let off: V3 = std::array::from_fn(|i| place[i] - s[LOAD + i]);
        (off.map(|v| k * v), 0.5 * k * dot(off, off))
    }

    /// Hook and, while attached, payload.
    pub fn load_mass(&self) -> f64 {
        self.hook + if self.attached { self.payload } else { 0.0 }
    }

    /// The rope's stretch factor at rest under the load's weight (and half the free rope's, which hangs on the load: the
    /// spring's tension is the mean of its two ends'): L = l (1 + (m g + mu g l / 2) / EA).
    fn rest_stretch(&self, l: f64) -> f64 {
        if self.elastic { 1.0 + (self.load_mass() * self.g + 0.5 * self.rope_mass * self.g * l) / self.ea } else { 1.0 }
    }

    /// The pull on the drum of `mass` hanging at rest on the free length `l` under the sheave (N): the rope's tension at
    /// the hook's end t = (mass + mu l / 2) g on the spring (its mean), with the spring's dV/dl share t (1 + e / 2l), e =
    /// t l / EA, and the other half of the hanging rope's weight, mu g L / 2.
    fn rest_pull(&self, l: f64, mass: f64) -> f64 {
        let t = (mass + 0.5 * self.rope_mass * l) * self.g;
        let e = if self.elastic { t * l / self.ea } else { 0.0 };
        t * (1.0 + e / (2.0 * l)) + 0.5 * self.rope_mass * self.g * (l + e)
    }

    /// The payload's mass while it hangs on the hook.
    fn payload_mass(&self) -> f64 {
        if self.attached { self.payload } else { 0.0 }
    }

    /// The payload's mass while it is a mass in the equations: on the hook, or let go and free (`free`).
    fn body_mass(&self) -> f64 {
        if self.attached || self.free { self.payload } else { 0.0 }
    }

    /// How far the payload is from the hook block at the end of a step (`after_step`), where the next grip finds it:
    /// within the sling's length it is picked where it lies (`set_payload_attached`). Taken before the step's landing on
    /// the floor, a payload let go under a stretched sling (1.0017 m) and set on the floor 0.35 m below the hook block
    /// in that step counted as out of reach, and the grip made it a new payload under the hook block at the hook
    /// block's speed: 250 / 2 x 0.0102^2 = 0.013 J booked.
    fn measure_reach(&mut self, s: &[f64]) {
        if self.body_mass() > 0.0 {
            self.reach = self.payload_span(s).map_or([0.0; 2], |(d, _)| [norm(d), d[0].hypot(d[1])]);
        }
    }

    /// Where the payload hangs at rest under the hook block when it goes on there (`after_step`): plumb at the sling's
    /// stretched length, or standing on the floor where that is lower, with the sling slack.
    fn appear_span(&self, s: &[f64]) -> V3 {
        let rest = self.sling_rest().unwrap_or(0.0);
        [0.0, 0.0, self.floor.map_or(-rest, |floor| (-rest).max(floor - s[LOAD + 2]))]
    }

    /// The stretch the motor angles count on (`inverse`, `forward`): the empty hook's, whatever hangs on it. So the
    /// motors stand still when the payload goes on or off, as a hoist's drum does, and the payload hangs lower than the
    /// pose by its own stretch, m g L / EA (6.8 mm for the 250 kg on 4 m of rope; `setpoint_slack`). Counting the payload
    /// in would step the hoist's setpoint by that much when the hook lets go, and the drum, paying it out faster than the
    /// hook can fall, would slacken the rope.
    fn kinematic_stretch(&self) -> f64 {
        if self.elastic { 1.0 + self.hook * self.g / self.ea } else { 1.0 }
    }

    /// The small swing's angular frequency of a rope of length L; `None` without gravity. The point load on a rope of mass
    /// mu per metre: w^2 = g (m + mu L / 2) / (L (m + mu L / 3)) (sqrt(g / L) for a light rope); with the hook block and a
    /// payload on its sling the lower root of m1 l1 l2 w^4 - (m1 + m2) g (l1 + l2) w^2 + (m1 + m2) g^2 = 0.
    pub fn sway_omega(&self, length: f64) -> Option<f64> {
        self.sway_omegas(length).map(|(lower, _)| lower)
    }

    /// `sway_omega` and, with the hook block and a payload on its sling, the double pendulum's upper root, where hook
    /// block and payload swing against each other.
    fn sway_omegas(&self, length: f64) -> Option<(f64, Option<f64>)> {
        if !(self.g > 0.0 && length > 0.0) {
            return None;
        }
        if let Some(l2) = self.sling_rest().filter(|_| self.payload_mass() > 0.0) {
            let (m1, m2, g) = (self.hook, self.payload_mass(), self.g);
            let b = (m1 + m2) * g * (length + l2);
            let root = (b * b - 4.0 * m1 * length * l2 * (m1 + m2) * g * g).sqrt();
            let w2 = |sign: f64| ((b + sign * root) / (2.0 * m1 * length * l2)).sqrt();
            return Some((w2(-1.0), Some(w2(1.0))));
        }
        let (m, rope) = (self.load_mass(), self.rope_mass * length);
        Some(((self.g / length * (1.0 + rope / (2.0 * m)) / (1.0 + rope / (3.0 * m))).sqrt(), None))
    }

    /// effects.bridge_skew: the girder's yaw, which no loop holds (the carriages share the bridge's command, its loop
    /// holds their mean, x_c): the girder's m_b g^2 / 12 and the trolley's m_t d^2 (at d from the middle, `y` the trolley's
    /// place) on the wheels' k_psi and damper; rigid with the rotors' R g^2 / 2 on the yaw (R = J i^2 per carriage), elastic
    /// those on the rotors' differential delta, tied to the yaw by the gearboxes' k g^2 / 2 and c g^2 / 2 on psi - delta.
    fn skew_modes(&self, y: f64) -> Vec<sim_core::Mode> {
        let Some(skew) = self.skew else { return Vec::new() };
        let (j, d, half) = (&self.drives[0], y - self.y_centre, 0.5 * skew.gauge * skew.gauge);
        let (yaw, rotors) = (skew.inertia + self.trolley * d * d, j.reflected_inertia() * half);
        let modes = sim_components::chain::matrix_modes;
        if !self.elastic_drives {
            return modes(&[yaw + rotors], &[skew.stiffness], &[skew.damping], 1);
        }
        let (k, c) = (j.gearbox.stiffness * half, j.gearbox.damping * half);
        modes(&[yaw, 0.0, 0.0, rotors], &[skew.stiffness + k, -k, -k, k], &[skew.damping + c, -c, -c, c], 2)
    }

    /// The modes along the rope and of the elastic drives with the motors held (the convention of `Machine::modes`), at
    /// the drum's free length l of the pose. Along the rope, down positive: the drum (with effects.joint_elasticity, on
    /// the hoist gearbox's k_g and damper, its J / r^2 and the wound rope mu (capacity - l)), the hook (the hook block
    /// with effects.hook_block, else hook and payload) and the payload on its sling. The elastic rope's V = EA e^2 / 2l, e
    /// = L - l, linearised at the rest stretch: K = EA / l [L^2 / l^2, -L / l; -L / l, 1] on (l, L), its damper c / l on
    /// L' - l', and its own mass mu l / 6 [2, 1; 1, 2] (K = mu l / 6 (l'^2 + l' L' + L'^2), the drum's end at l'); the rigid
    /// rope ties the hook to the drum (all of mu l with it). The sling EA / l_s and c / l_s between hook block and payload.
    /// Held rigid drives hold the drum. The travels with effects.joint_elasticity: each axis on its gearbox (both
    /// carriages' with effects.bridge_skew) with what it carries, its own masses, the wound rope and the free rope's mu l
    /// / 3 at the sheave; the load on its pendulum stays behind (its swing's stiffness m g / L is 1e-4 of the gearbox's).
    fn held_modes(&self, l: f64) -> Vec<sim_core::Mode> {
        let modes = sim_components::chain::matrix_modes;
        let (mu, j) = (self.rope_mass, &self.drives[2]);
        let (sling, m2) = match self.sling {
            Some(ls) if self.payload_mass() > 0.0 => (Some(ls), self.payload_mass()),
            _ => (None, 0.0),
        };
        let m1 = self.load_mass() - m2;
        // Coordinates: [drum], [hook on the elastic rope], [payload on the sling]. On the rigid rope the hook moves with
        // the drum, or is held with it.
        let (drum, hook) = (self.elastic_drives, self.elastic);
        let at_hook = drum as usize;
        let n = drum as usize + hook as usize + sling.is_some() as usize;
        let (mut m, mut k, mut c) = (vec![0.0; n * n], vec![0.0; n * n], vec![0.0; n * n]);
        let put = |a: &mut Vec<f64>, r: usize, col: usize, v: f64| a[r * n + col] += v;
        if drum {
            put(&mut m, 0, 0, self.masses[2] + mu * (self.capacity - l));
            put(&mut k, 0, 0, j.gearbox.stiffness);
            put(&mut c, 0, 0, j.gearbox.damping);
        }
        if self.elastic {
            let length = l * self.rest_stretch(l);
            let (ea, damper) = (self.ea / l, self.damping / l);
            put(&mut m, at_hook, at_hook, m1 + mu * l / 3.0);
            put(&mut k, at_hook, at_hook, ea);
            put(&mut c, at_hook, at_hook, damper);
            if drum {
                let r = length / l;
                put(&mut m, 0, 0, mu * l / 3.0);
                put(&mut k, 0, 0, ea * r * r);
                put(&mut c, 0, 0, damper);
                for (a, b) in [(0, 1), (1, 0)] {
                    put(&mut m, a, b, mu * l / 6.0);
                    put(&mut k, a, b, -ea * r);
                    put(&mut c, a, b, -damper);
                }
            }
        } else if drum {
            put(&mut m, 0, 0, m1 + mu * l);
        }
        if let Some(ls) = sling {
            // Between the payload and the hook, which is held where neither the rope nor the drum gives.
            let (p, (ks, cs)) = (n - 1, (self.ea / ls, self.damping / ls));
            put(&mut m, p, p, m2);
            put(&mut k, p, p, ks);
            put(&mut c, p, p, cs);
            if hook || drum {
                let q = if hook { at_hook } else { 0 };
                for (a, b, sign) in [(q, q, 1.0), (p, q, -1.0), (q, p, -1.0)] {
                    put(&mut k, a, b, sign * ks);
                    put(&mut c, a, b, sign * cs);
                }
            }
        }
        let mut out = if n > 0 { modes(&m, &k, &c, n) } else { Vec::new() };
        if self.elastic_drives {
            // The travels: the bridge's on both carriages' gearboxes with the skew.
            let rope = mu * (self.capacity - l) + mu * l / 3.0;
            let carriages = if self.skew.is_some() { 2.0 } else { 1.0 };
            for (d, mass) in [(0, self.bridge + self.trolley + rope), (1, self.trolley + rope)] {
                let (box_, k) = (&self.drives[d].gearbox, if d == 0 { carriages } else { 1.0 });
                out.extend(modes(&[mass], &[k * box_.stiffness], &[k * box_.damping], 1));
            }
        }
        out
    }

    /// The bridge's yaw and its rate (0 without effects.bridge_skew).
    fn yaw(&self, s: &[f64]) -> (f64, f64) {
        self.layout.skew.map_or((0.0, 0.0), |k| (s[k], s[k + 1]))
    }

    /// Where the rope leaves the trolley: on a girder yawed by psi the trolley at y is at x = x_c + psi (y - y_c).
    fn sheave(&self, s: &[f64]) -> V3 {
        let (psi, _) = self.yaw(s);
        [s[0] + psi * (s[1] - self.y_centre), s[1], self.height]
    }

    /// The sheave's velocity.
    fn sheave_speed(&self, s: &[f64]) -> V3 {
        let (psi, rate) = self.yaw(s);
        [s[RATES] + rate * (s[1] - self.y_centre) + psi * s[RATES + 1], s[RATES + 1], 0.0]
    }

    /// The rope's geometry at a state, and with effects.rope_stretch its tension; the rigid rope's tension comes from
    /// the motion (`motion`), and is 0 here.
    pub fn rope(&self, s: &[f64]) -> Rope {
        let d = sub([s[LOAD], s[LOAD + 1], s[LOAD + 2]], self.sheave(s));
        let length = norm(d);
        let u = if length > 0.0 { d.map(|v| v / length) } else { [0.0, 0.0, -1.0] };
        let vs = self.sheave_speed(s);
        let relative = [s[LOAD_SPEED] - vs[0], s[LOAD_SPEED + 1] - vs[1], s[LOAD_SPEED + 2]];
        let rate = dot(u, relative);
        let (l, l_rate) = (s[2], s[RATES + 2]);
        let stretch = length - l;
        let (mut tension, mut drum, mut damper) = (0.0, 0.0, 0.0);
        if self.elastic && stretch > 0.0 {
            let spring = self.ea * stretch / l;
            tension = (spring + self.damping / l * (rate - l_rate)).max(0.0);
            damper = tension - spring;
            drum = spring * (1.0 + stretch / (2.0 * l)) + damper;
        }
        Rope { length, u, rate, stretch, tension, drum, damper }
    }

    /// The accelerations at a state under the motor torques. Each axis k: a_k = (eta_k D_k + F_k + p_k) / (M_k +
    /// eta_k J_k), D the drive's force through the gearbox, F the stops and the rolling, p the rope's pull, eta the
    /// gearbox's loss factor at the power it passes (from a first pass with eta = 1, as on every rigid drive).
    ///
    /// The rigid rope (effects.rope_stretch off) keeps L = l: its tension t is what makes L'' = l''. With each a_k =
    /// alpha_k + beta_k t (beta = (u_x, u_y, 1) / (M + eta J)) and the load's P'' = -t u / m - g e_z,
    /// L'' = u . (P'' - T'') + (|d'|^2 - (u . d')^2) / L, d' = P' - T', is linear in t:
    /// t = (kappa - g u_z - u_x alpha_x - u_y alpha_y - alpha_l) / (1 / m + u_x beta_x + u_y beta_y + beta_l).
    /// It is a bilateral constraint: where the load would leave the rope slack, t comes out below zero (the rope
    /// pushes). The reference for a taut rope; the elastic model is the one that goes slack.
    fn motion(&self, s: &[f64], torque: &[f64]) -> Motion {
        if self.full {
            return self.full_motion(s, torque);
        }
        let mut rope = self.rope(s);
        // An obstacle's push on the load (`set_tool_force`), beside its weight; in the rigid rope's tension too.
        let push = self.push_on(s).0;
        let m = self.load_mass();
        let u = rope.u;
        let (mut drive, mut brake_rates) = ([0.0; 3], [0.0; 3]);
        for k in 0..3 {
            let j = &self.drives[k];
            let (q, v) = (s[k], s[RATES + k]);
            (drive[k], brake_rates[k]) =
                j.rigid_drive(torque[k], j.ratio() * q, j.ratio() * v, s[BRAKES + k], self.brake_engaged);
        }
        let d_rate = [s[LOAD_SPEED] - s[RATES], s[LOAD_SPEED + 1] - s[RATES + 1], s[LOAD_SPEED + 2]];
        let kappa = (dot(d_rate, d_rate) - rope.rate * rope.rate) / rope.length;
        // The rigid rope with the floor: the load that would sink stands on it (`stand`), its rope slack (a gap beyond
        // rounding) or taut.
        let stand = self.floor.filter(|&floor| !self.elastic && s[LOAD + 2] <= floor && s[LOAD_SPEED + 2] <= 0.0);
        let slack = rope.stretch < -1e-6;
        let speed_h = [s[LOAD_SPEED], s[LOAD_SPEED + 1]];
        // One pass: the rolling at tension `t_roll`, the gearboxes' loss factors `loss`: (tension, rolling, a, the
        // standing rigid load's floor push and friction).
        let pass = |t_roll: f64, loss: [f64; 3]| -> (f64, [f64; 3], [f64; 3], Option<(f64, [f64; 2])>) {
            let down = t_roll * -u[2];
            let wheels = [(self.bridge + self.trolley) * self.g + down, self.trolley * self.g + down];
            let mut rolling = [0.0; 3];
            for k in 0..2 {
                rolling[k] = self.rolling * wheels[k].max(0.0) * (s[RATES + k] / self.rolling_smoothing).tanh();
            }
            let (mut alpha, mut beta) = ([0.0; 3], [0.0; 3]);
            for k in 0..3 {
                let j = &self.drives[k];
                let denominator = self.masses[k] + loss[k] * j.reflected_inertia();
                let force = -rolling[k] + j.output_torque(s[k], s[RATES + k]);
                alpha[k] = (loss[k] * drive[k] + force) / denominator;
                beta[k] = [u[0], u[1], 1.0][k] / denominator;
            }
            let mut floor = None;
            let tension = if self.elastic {
                rope.tension
            } else {
                let free = (kappa - self.g * u[2] + dot(u, push) / m - u[0] * alpha[0] - u[1] * alpha[1] - alpha[2])
                    / (1.0 / m + u[0] * beta[0] + u[1] * beta[1] + beta[2]);
                if stand.is_some() && (slack || (push[2] - free * u[2]) / m - self.g < 0.0) {
                    // Standing: the floor holds the load's height (a_z = 0), so L'' = l'' gives t from the horizontal
                    // part alone, t (u_x^2 + u_y^2 + ...) = kappa + u . F / m - u_x alpha_x - u_y alpha_y - alpha_l, F the
                    // floor's friction, which takes the floor's push N = m g + t u_z. A slack rope pulls nothing.
                    let denominator = (u[0] * u[0] + u[1] * u[1]) / m + u[0] * beta[0] + u[1] * beta[1] + beta[2];
                    let base = kappa - u[0] * alpha[0] - u[1] * alpha[1] - alpha[2];
                    let (mut t, mut n, mut f) = (0.0, m * self.g, [0.0; 2]);
                    for _ in 0..6 {
                        t = if slack {
                            0.0
                        } else {
                            ((base + (u[0] * (f[0] + push[0]) + u[1] * (f[1] + push[1])) / m) / denominator).max(0.0)
                        };
                        n = (m * self.g + t * u[2] - push[2]).max(0.0);
                        f = self.floor_friction_force(n, speed_h);
                    }
                    floor = Some((n, f));
                    t
                } else {
                    free
                }
            };
            let pull = [tension * u[0], tension * u[1], if self.elastic { rope.drum } else { tension }];
            let acc = std::array::from_fn(|k| {
                alpha[k] + pull[k] / (self.masses[k] + loss[k] * self.drives[k].reflected_inertia())
            });
            (tension, rolling, acc, floor)
        };
        let guess = if self.elastic { rope.tension } else { m * self.g * -u[2] };
        // The loss factors of the torques going in, which depend on the accelerations they give: to the fixed point
        // (`mech::settled_loss`), from the loss-free pass, the rigid rope's tension along.
        let mut first_tension = guess;
        let loss = sim_components::mech::settled_loss([1.0; 3], |loss| {
            let (tension, _, acc, _) = pass(first_tension, *loss);
            first_tension = tension;
            std::array::from_fn(|k| {
                let j = &self.drives[k];
                j.gearbox.loss_factor(drive[k] - j.reflected_inertia() * acc[k], s[RATES + k])
            })
        });
        // The rigid rope's tension depends on the loss factors (the hoist's eta moves it by some percent) and on the
        // rolling, which takes the tension: iterated to the fixed point (the rolling changes the tension by some 1e-5 of
        // itself, so three passes reach 1e-12). The losses are booked with the rolling of the last pass.
        let (tension, rolling, acc, floor_info) = if self.elastic {
            pass(first_tension, loss)
        } else {
            let mut t = pass(first_tension, loss).0;
            let mut last = pass(t, loss);
            for _ in 0..8 {
                if (last.0 - t).abs() <= 1e-12 * (1.0 + t.abs()) {
                    break;
                }
                t = last.0;
                last = pass(t, loss);
            }
            last
        };
        if !self.elastic {
            (rope.tension, rope.drum) = (tension, tension);
        }
        let into: [f64; 3] = std::array::from_fn(|k| drive[k] - self.drives[k].reflected_inertia() * acc[k]);
        let out = std::array::from_fn(|k| loss[k] * into[k]);
        let mut load_acc =
            [(push[0] - tension * u[0]) / m, (push[1] - tension * u[1]) / m, (push[2] - tension * u[2]) / m - self.g];
        // The floor under the load (one-sided: it pushes, never pulls): standing on it and sinking, the floor takes
        // what keeps the load at its height, and its friction (Coulomb, smoothed) acts along it.
        let standing = if self.elastic {
            self.floor.is_some_and(|floor| s[LOAD + 2] <= floor && s[LOAD_SPEED + 2] <= 0.0 && load_acc[2] < 0.0).then(
                || {
                    let n = -m * load_acc[2];
                    (n, self.floor_friction_force(n, speed_h))
                },
            )
        } else {
            floor_info
        };
        let (mut floor_force, mut floor_power) = (0.0, 0.0);
        if let Some((n, f)) = standing {
            floor_force = n;
            load_acc[2] = 0.0;
            if self.elastic {
                load_acc[0] += f[0] / m;
                load_acc[1] += f[1] / m;
            } else {
                load_acc[0] = (push[0] - tension * u[0] + f[0]) / m;
                load_acc[1] = (push[1] - tension * u[1] + f[1]) / m;
            }
            floor_power = -(f[0] * speed_h[0] + f[1] * speed_h[1]);
        }
        let pull = [tension * u[0], tension * u[1], rope.drum];
        Motion {
            acc,
            load_acc,
            into,
            out,
            brake_rates,
            rope: pull,
            rolling,
            floor_force,
            floor_power,
            rope_state: rope,
            full: None,
        }
    }

    /// Puts the rope's lower end on the rope's line at `length` from the sheave and its speed along it to the drum's
    /// (the rope's own factor `factor` of the paid-out speed), the speed across the rope kept.
    fn place_on_rope(&self, s: &mut [f64], length: f64, factor: f64) {
        let (rope, sheave, trolley) = (self.rope(s), self.sheave(s), self.sheave_speed(s));
        let speed = [s[LOAD_SPEED], s[LOAD_SPEED + 1], s[LOAD_SPEED + 2]];
        let along = dot(rope.u, trolley) + s[RATES + 2] * factor - dot(rope.u, speed);
        for k in 0..3 {
            s[LOAD + k] = sheave[k] + rope.u[k] * length;
            s[LOAD_SPEED + k] += rope.u[k] * along;
        }
    }

    /// The floor's Coulomb friction on the standing load that pushes it with `n` and slides at the horizontal speed `v`
    /// (N): mu n tanh(|v| / v_s) against the motion, smoothed over `crane.rolling_smoothing_m_s` like the wheels'.
    fn floor_friction_force(&self, n: f64, v: [f64; 2]) -> [f64; 2] {
        self.coulomb(self.floor_friction, n, v)
    }

    /// Coulomb friction mu n tanh(|v| / v_s) against the horizontal speed `v`, as `floor_friction_force` has it.
    fn coulomb(&self, mu: f64, n: f64, v: [f64; 2]) -> [f64; 2] {
        let speed = v[0].hypot(v[1]);
        if speed == 0.0 || mu == 0.0 {
            return [0.0; 2];
        }
        let f = -mu * n * (speed / self.rolling_smoothing).tanh() / speed;
        [f * v[0], f * v[1]]
    }

    /// The load's horizontal offset from under the sheave and its rate.
    fn sway(&self, s: &[f64]) -> ([f64; 2], [f64; 2]) {
        let (sheave, speed) = (self.sheave(s), self.sheave_speed(s));
        let (load, v) = self.lower(s);
        ([load[0] - sheave[0], load[1] - sheave[1]], [v[0] - speed[0], v[1] - speed[1]])
    }

    /// The sway's amplitude, sqrt(d^2 + (d' / w)^2) of the horizontal offset d at w = sqrt(g / L): where a free
    /// pendulum swinging like this would turn back.
    pub fn sway_amplitude(&self, s: &[f64]) -> f64 {
        let (d, rate) = self.sway(s);
        let offset = d[0].hypot(d[1]);
        match self.sway_omega(self.rope(s).length) {
            Some(w) => (offset * offset + (rate[0].hypot(rate[1]) / w).powi(2)).sqrt(),
            None => offset,
        }
    }

    /// The rope's pull `drum` on the drum at the hoist's motor (N m): what its brake holds.
    fn brake_load(&self, drum: f64) -> f64 {
        drum.abs() / self.drives[2].ratio()
    }

    /// Per drive the powers lost in its motor's friction with the brake and in its gearbox; then the wheels' rolling of
    /// bridge and trolley, the rope's damper, the stops, and what the ripple gives off. And per drive the gearbox's loss
    /// as a torque at the rotor.
    fn losses(&self, s: &[f64], torque: &[f64], motion: &Motion) -> ([f64; 11], [f64; 3]) {
        if let Some(extra) = &motion.full {
            return self.full_losses(s, torque, motion, extra);
        }
        let mut powers = [0.0; 11];
        let mut at_rotor = [0.0; 3];
        for k in 0..3 {
            let j = &self.drives[k];
            let (q, v) = (s[k], s[RATES + k]);
            let [_, stop, shaft, drag] = j.losses(q, v, j.ratio() * v, s[BRAKES + k], self.brake_engaged);
            at_rotor[k] = (motion.into[k] - motion.out[k]) / j.ratio();
            powers[2 * k] = shaft;
            powers[2 * k + 1] = (motion.into[k] - motion.out[k]) * v + drag;
            powers[9] += stop;
            powers[10] += (torque[k] - j.ripple.apply(torque[k], j.ratio() * q)) * j.ratio() * v;
        }
        powers[10] += self.pick_loss + motion.floor_power;
        powers[6] = motion.rolling[0] * s[RATES];
        powers[7] = motion.rolling[1] * s[RATES + 1];
        let rope = &motion.rope_state;
        powers[8] = rope.damper * (rope.rate - s[RATES + 2]);
        (powers, at_rotor)
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let caught = self.snagged(s).1;
        if self.full {
            let [kinetic, potential, elastic] = self.full_energy(s);
            return [kinetic, potential, elastic + caught];
        }
        let m = self.load_mass();
        let v = [s[LOAD_SPEED], s[LOAD_SPEED + 1], s[LOAD_SPEED + 2]];
        let mut kinetic = 0.5 * m * dot(v, v);
        let mut elastic = caught;
        for k in 0..3 {
            let j = &self.drives[k];
            kinetic += 0.5 * (self.masses[k] + j.reflected_inertia()) * s[RATES + k].powi(2);
            elastic += j.stop_energy(s[k]);
        }
        let stretch = self.rope(s).stretch;
        if self.elastic && stretch > 0.0 {
            elastic += 0.5 * self.ea * stretch * stretch / s[2];
        }
        [kinetic, m * self.g * s[LOAD + 2], elastic]
    }
}

impl Machine for Crane {
    /// Bridge (at the middle of its girder), trolley, hook block, load on its sling and the rope (the free rope a point of
    /// its mass at its middle, moving with the mean of its ends' material: the exact momentum of a linear velocity; the
    /// wound rope at the sheave) as points; the drives' spin, and the wound rope's turning with the drum, are left out.
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let add_point = sim_components::base::add_point;
        add_point(&mut f, self.bridge, [s[0], 0.5 * self.strokes[1], self.height], [s[RATES], 0.0, 0.0]);
        let (sheave, sheave_speed) = (self.sheave(s), self.sheave_speed(s));
        add_point(&mut f, self.trolley, sheave, sheave_speed);
        let load = [s[LOAD], s[LOAD + 1], s[LOAD + 2]];
        let speed = [s[LOAD_SPEED], s[LOAD_SPEED + 1], s[LOAD_SPEED + 2]];
        let hook = if self.sling.is_some() { self.hook } else { self.load_mass() };
        add_point(&mut f, hook, load, speed);
        if self.sling.is_some() && self.body_mass() > 0.0 {
            let (place, v) = self.body(s);
            add_point(&mut f, self.body_mass(), place, v);
        }
        if self.rope_mass > 0.0 {
            // The free rope's top end runs off the sheave at the drum's speed along the rope; the wound rope at the sheave.
            let (u, paid) = (self.rope(s).u, s[RATES + 2]);
            let mid = std::array::from_fn(|k| 0.5 * (sheave[k] + load[k]));
            let v = std::array::from_fn(|k| 0.5 * (sheave_speed[k] + paid * u[k] + speed[k]));
            add_point(&mut f, self.rope_mass * s[2], mid, v);
            add_point(&mut f, self.rope_mass * (self.capacity - s[2]), sheave, sheave_speed);
        }
        if self.snag.is_some() {
            (f.external, f.external_at) = (self.snagged(s).0, load);
        }
        Some(f)
    }

    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }

    /// The rope's highest tension against its rating, how far it fell below the least (none: no slack), the sway left
    /// at a dwell, and the rope's pull on the hoist's brake.
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let check = |check, signal: &str, motor, limit, keys: &[&str]| RatingCheck {
            check,
            signal: signal.into(),
            motor,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(keys),
        };
        vec![
            check(
                "rope-max-tension",
                "rope.tension",
                Some(2),
                self.t_max,
                &["rope.breaking_load_n", "rope.safety_factor"],
            ),
            // No slack at all.
            check("rope-min-tension", "rope.shortfall", Some(2), 0.0, &[]),
            check("residual-sway", "load.residual_sway", None, self.sway_limit, &["crane.residual_sway_max_m"]),
            check(
                "hoist-brake",
                "hoist.brake_load",
                Some(2),
                self.brake_limit,
                &["motor.brake_torque_nm", "hoist.brake_safety_factor"],
            ),
        ]
    }

    /// Bridge and trolley under the load, the rope's free length that the empty hook stretches to H - z.
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        let l = (self.height - tool[2]) / self.kinematic_stretch();
        for (k, q) in [tool[0], tool[1], l].into_iter().enumerate() {
            motors[k] = self.drives[k].ratio() * q;
        }
    }

    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let q: Vec<f64> = (0..3).map(|k| motors[k] / self.drives[k].ratio()).collect();
        tool[..3].copy_from_slice(&[q[0], q[1], self.height - q[2] * self.kinematic_stretch()]);
    }

    fn state_len(&self) -> usize {
        self.layout.len
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        if self.full {
            return self.full_equilibrium(tool, state, torque);
        }
        // The drum where the motors stand for the pose (`inverse`), the load on it at its own stretch: it hangs below the
        // pose by what the payload stretches the rope more than the empty hook.
        let l = (self.height - tool[2]) / self.kinematic_stretch();
        let load = self.height - l * self.rest_stretch(l);
        state.clear();
        state.extend([tool[0], tool[1], l, 0.0, 0.0, 0.0, tool[0], tool[1], load]);
        state.resize(STATE_LEN, 0.0);
        // The rigid rope holds the load's weight as it is.
        let drum = if self.elastic { self.rope(state).drum } else { self.load_mass() * self.g };
        let pull = [0.0, 0.0, drum];
        for k in 0..3 {
            let j = &self.drives[k];
            // At rest the gearbox holds the axis against the rope and the stops.
            let held = -pull[k] - j.output_torque(state[k], 0.0);
            torque[k] = j.ripple.invert(held / j.ratio(), j.ratio() * state[k]);
        }
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        if self.full {
            return self.full_derivatives(s, torque, out);
        }
        let motion = self.motion(s, torque);
        out[..3].copy_from_slice(&s[RATES..RATES + 3]);
        out[RATES..RATES + 3].copy_from_slice(&motion.acc);
        out[LOAD..LOAD + 3].copy_from_slice(&s[LOAD_SPEED..LOAD_SPEED + 3]);
        out[LOAD_SPEED..LOAD_SPEED + 3].copy_from_slice(&motion.load_acc);
        out[BRAKES..BRAKES + 3].copy_from_slice(&motion.brake_rates);
    }

    /// Where the drives put the hook (`forward` of their angles): the bridge's x, the trolley's y, the height the drum's
    /// rope gives the empty hook. The load's sway and its bounce on the rope are not in the tool pose (a crane is
    /// positioned by its drives, as its following error and settling say); they have their own signals and the verdict
    /// residual-sway.
    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let stretch = self.kinematic_stretch();
        pos[..3].copy_from_slice(&[s[0], s[1], self.height - s[2] * stretch]);
        vel[..3].copy_from_slice(&[s[RATES], s[RATES + 1], -s[RATES + 2] * stretch]);
    }

    /// Everything moves with the load: bridge and trolley under it, the drum paying out as the rope at its rest stretch.
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        s[RATES..RATES + 3].copy_from_slice(&[vel[0], vel[1], -vel[2] / self.kinematic_stretch()]);
        s[LOAD_SPEED..LOAD_SPEED + 3].copy_from_slice(&vel[..3]);
        if let Some(r0) = self.layout.rotor {
            let nd = self.layout.drives;
            let axis = [s[RATES], s[RATES + 1], s[RATES + 2], s[RATES]];
            for d in 0..nd {
                s[r0 + nd + d] = self.drive(d).ratio() * axis[d];
            }
        }
    }

    /// The motors' angles: the rotors' with the elastic drives (the bridge's the mean of its two carriages'), else the
    /// travels times the ratios.
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        if let Some(r0) = self.layout.rotor {
            let nd = self.layout.drives;
            for k in 0..3 {
                (pos[k], vel[k]) = (s[r0 + k], s[r0 + nd + k]);
            }
            if nd == 4 {
                pos[0] = 0.5 * (s[r0] + s[r0 + 3]);
                vel[0] = 0.5 * (s[r0 + nd] + s[r0 + nd + 3]);
            }
            return;
        }
        for k in 0..3 {
            pos[k] = self.drives[k].ratio() * s[k];
            vel[k] = self.drives[k].ratio() * s[RATES + k];
        }
    }

    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        self.feedforward_torque_moving(pos, &[0.0; 3], acc, out);
    }

    /// The rigid model: the load carried along with the trolley (no sway), the rope at its rest stretch; the rope's
    /// tension m (g + z'') on the drum with its dV/dl share. Its speed asks nothing (the motor angles are linear in the
    /// pose but for the stretch).
    fn feedforward_torque_moving(&self, pos: &[f64], _vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let m = self.load_mass();
        let tension = m * (self.g + acc[2]);
        let l = (self.height - pos[2]) / self.kinematic_stretch();
        let stretch = if self.elastic { l * tension / self.ea } else { 0.0 };
        // The rope's own mass (effects.rope_mass): all of it travels with the trolley, the hanging part's weight and
        // inertia pull on the drum, the wound part turns with it.
        let (rope, wound) = (self.rope_mass * self.capacity, self.rope_mass * (self.capacity - l));
        let drum = tension * (1.0 + stretch / (2.0 * l)) + self.rope_mass * l * (self.g + acc[2]);
        let axis_acc = [acc[0], acc[1], -acc[2] / self.kinematic_stretch()];
        let force = [
            (self.masses[0] + m + rope) * acc[0],
            (self.masses[1] + m + rope) * acc[1],
            (self.masses[2] + wound) * axis_acc[2] - drum,
        ];
        for k in 0..3 {
            let j = &self.drives[k];
            // The bridge's two carriages' rotors turn for the one command (shared equally).
            let rotors = if k == 0 && self.skew.is_some() { 2.0 } else { 1.0 };
            out[k] = force[k] / j.ratio() + rotors * j.rotor_inertia * j.ratio() * axis_acc[k];
        }
    }

    /// At a steady speed: the motor shaft's friction, the wheels' rolling under the load hanging still, and the gearbox's
    /// loss on it and on the hoisted weight (`Gearbox::friction_at_rotor`).
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let mut held = [0.0; 3];
        self.feedforward_torque(pos, &[0.0; 3], &mut held);
        let down = self.load_mass() * self.g;
        let wheels = [(self.bridge + self.trolley) * self.g + down, self.trolley * self.g + down, 0.0];
        let speeds = [vel[0], vel[1], -vel[2] / self.kinematic_stretch()];
        for (k, j) in self.drives.iter().enumerate() {
            let (i, v) = (j.ratio(), speeds[k]);
            let rolling = self.rolling * wheels[k] * (v / self.rolling_smoothing).tanh();
            let shaft = if k == 0 && self.skew.is_some() { 2.0 } else { 1.0 } * j.shaft.torque(i * v);
            out[k] = shaft + j.gearbox.friction_at_rotor(rolling, i * held[k], v);
        }
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    /// With the hook block and the floor a payload let go stays in the machine as a free body (`free`); a pick takes it
    /// where it is when the sling reaches it (`in_place`), else this payload is gone and the next appears under the hook
    /// block (`appear`). Without them it leaves with the grip, as the payload of a pick did.
    fn set_payload_attached(&mut self, attached: bool) {
        if attached == self.attached {
            return;
        }
        self.picked = true;
        if attached {
            self.in_place = self.free && self.sling.is_some_and(|ls| self.reach[0] <= ls);
            self.appear = self.free && !self.in_place;
            self.free = false;
        } else {
            self.free = self.payload > 0.0 && self.sling.is_some() && self.floor.is_some();
        }
        self.attached = attached;
    }

    /// With the hook block and the floor: the payload stands on the floor under the hook block (`after_step`), so a hook
    /// block hanging lower over the floor than the two boxes' half heights (0.28 m, `full::faces`) would already be
    /// inside it, which pushing it out would make energy; and one hanging higher over it than the sling is long does not
    /// reach it. Nor does one whose sling could reach over the payload let go (`free`) along the floor but, swung aside or
    /// too high, ends short of it. A payload lying further off than that was set down elsewhere: the pick is of the next.
    fn refuses_pick(&self, tool_pose: &[f64]) -> Option<&'static str> {
        let floor = self.floor.filter(|_| self.layout.sling.is_some() && tool_pose.len() == 3)?;
        let (over, sling) = (tool_pose[2] - floor, self.sling?);
        if over < 0.5 * (HOOK_BOX[2] + PAYLOAD_BOX[2]) {
            return Some("error-pick-hook-in-payload");
        }
        let short = self.free && self.reach[1] <= sling && self.reach[0] > sling;
        (over > sling + FLOOR_ROUNDING || short).then_some("error-pick-out-of-sling-reach")
    }

    /// Pick and set-down are quasi-static: a load slung on the floor goes on as the hoist takes its weight up slowly,
    /// and comes off as it is set down. So once the payload went on or off, the load moves along the rope to where the
    /// rope's free length holds the new mass at rest, L = l (1 + m g / EA), and its speed along the rope to the drum's
    /// (the rest across the rope, its sway, is kept). Not done, the rope would snatch the new load from rest (to twice its
    /// weight) and fling the empty hook up off a slack rope. What that changes in the energy (the floor's share of the
    /// lift, some 0.1 J) is booked with `power.other` over this step.
    ///
    /// With effects.floor_contact the floor is modelled where the load stands on it (`motion`: the floor force N >= 0,
    /// N = -m a_z of the free load, which then stays at `crane.floor_height_m`): a payload's mass goes on without a jump
    /// of the rope (the floor carries it), the rope's tension takes the weight over as the drum winds (the snatch of a
    /// fast lift is the rope's stretch at the drum's speed, t = EA e / l, until t |u_z| = m g), and a slack rope on
    /// lowering leaves the load standing. The load's fall onto the floor is plastic: its downward speed is lost
    /// (m v^2 / 2, booked with `power.other`). Above the floor the pick is quasi-static as before.
    ///
    /// The standing load rubs on the floor with Coulomb friction mu_f N (`motion`), N the floor's push; the plain rigid rope
    /// respects the floor too: its load stands with the rope slack (the drum paying out, nothing pulls), and where the rope
    /// comes taut (L > l) the load is lifted to l at once with its speed along the rope made the drum's, a plastic
    /// impact whose energy is booked with `power.other`. With the sling the payload's point is the one that stands.
    fn after_step(&mut self, s: &mut [f64], dt: f64) {
        self.pick_loss = 0.0;
        if let Some(r0) = self.layout.rotor {
            for d in 0..self.layout.drives {
                let (pos, _) = self.travel(s, d);
                self.drive_mut(d).gearbox.commit(s[r0 + d], pos);
            }
        }
        let picked = std::mem::take(&mut self.picked);
        let in_place = std::mem::take(&mut self.in_place);
        // The payload carried through the grip where it is (let go: free; picked again where it lies): it keeps its
        // place and speed when the rope takes the hook block to its new rest.
        let keep = self.free || in_place;
        if !picked && self.floor.is_none() && self.faces(s).is_empty() {
            self.measure_reach(s);
            return;
        }
        let (before, empty) = (self.energy(s), self.body_mass() == 0.0);
        if let (true, Some(a0)) = (empty || (picked && self.attached && !in_place), self.layout.sling) {
            // The payload goes on plumb under the hook block at its speed, the sling at its rest stretch (the sling at
            // rest when it was picked: what the payload's energy was counted at); turning the sling into the rope's line
            // here would lift the payload and spin it at the rope's rate, energy from nowhere. Nothing on it, the sling
            // rests plumb at its length. Neither below the floor: a payload picked there stands on it, the sling slack,
            // and the empty sling's span follows the floor so that the payload is counted where it stands. A payload let
            // go is a body of the equations and stays where it is; one picked where it lies likewise (`in_place`).
            let [x, y, z] = self.appear_span(s);
            s[a0..a0 + 6].copy_from_slice(&[x, y, z, 0.0, 0.0, 0.0]);
        }
        self.appear = false;
        let mut standing = false;
        if let Some(floor) = self.floor {
            let (low, low_v) = self.body(s);
            // P2 = P1 + d rounds: the sling's payload stands within 1e-12 m of the floor.
            standing = low[2] <= floor + FLOOR_ROUNDING;
            if standing && (low[2] < floor || low_v[2] < 0.0) {
                // With the sling the payload stands (its span shortens, the sling going slack), not the hook block.
                let (at, rate, (base, base_v)) = match self.layout.sling {
                    Some(a0) if self.body_mass() > 0.0 => (a0 + 2, a0 + 5, (s[LOAD + 2], s[LOAD_SPEED + 2])),
                    _ => (LOAD + 2, LOAD_SPEED + 2, (0.0, 0.0)),
                };
                s[at] = floor - base;
                if low_v[2] < 0.0 {
                    s[rate] = -base_v;
                }
            }
        }
        // The hook block's box into the payload's within this step, through its top, its bottom or a side (`faces`; the
        // top first where both qualify, else the shallowest): plastic, put back on that face (the payload where it is; a
        // payload that fell onto the hook block's top is put back up on it, the hook block where it is) and the two at
        // one speed across it: on the top the payload's where it stands on the floor, else their common momentum's.
        // Booked with the pick's loss. Only what came in within this step: a hook block already deeper (a payload
        // picked under a hook block hanging lower than 0.28 m over it) is left as it was, which pushing it out would
        // make energy.
        let landed = self
            .faces(s)
            .into_iter()
            .filter(|f| (f.depth > 0.0 || f.rate > 0.0) && f.depth <= f.rate.max(0.0) * dt + FLOOR_ROUNDING)
            .min_by(|a, b| (a.k != 2).cmp(&(b.k != 2)).then(a.depth.total_cmp(&b.depth)));
        if let Some(f) = landed {
            let k = f.k;
            match self.layout.sling.filter(|_| self.body_mass() > 0.0) {
                Some(a0) => {
                    let from_above = k == 2 && f.sigma < 0.0;
                    if !from_above {
                        s[LOAD + k] += f.sigma * f.depth;
                    }
                    s[a0 + k] -= f.sigma * f.depth;
                    let (v1, v2) = (s[LOAD_SPEED + k], s[LOAD_SPEED + k] + s[a0 + 3 + k]);
                    let (m1, m2) = (self.hook, self.body_mass());
                    let v = if standing && k == 2 && !from_above { v2 } else { (m1 * v1 + m2 * v2) / (m1 + m2) };
                    (s[LOAD_SPEED + k], s[a0 + 3 + k]) = (v, 0.0);
                }
                None => {
                    s[LOAD + k] += f.sigma * f.depth;
                    s[LOAD_SPEED + k] = 0.0;
                }
            }
        }
        if self.floor.is_some() && !self.elastic && self.rope(s).stretch > 1e-9 {
            // The taut rope lifts the hook block alone: the payload stays where it is, its span (an elastic sling) taking
            // the move; carried along it was lifted with it, through its own landing or off the floor.
            let before: Vec<f64> = (0..3).flat_map(|k| [s[LOAD + k], s[LOAD_SPEED + k]]).collect();
            self.place_on_rope(s, s[2], 1.0);
            if let Some(a0) = self.layout.sling {
                for k in 0..3 {
                    s[a0 + k] -= s[LOAD + k] - before[2 * k];
                    s[a0 + 3 + k] -= s[LOAD_SPEED + k] - before[2 * k + 1];
                }
            }
        }
        // Not on a slack rope: the hook block rests on something (the payload set down), nothing hangs on the rope.
        if picked && !standing && self.rope(s).stretch >= 0.0 {
            if self.layout.rotor.is_some() {
                // The hoist's gearbox takes the new weight as quasi-statically as the rope: the servo holds the rotor,
                // the drum gives by the change of the static twist (0.78 mm for the 250 kg at the shipped stiffness).
                let j = &self.drives[2];
                let old = self.load_mass() + if self.attached { -self.payload } else { self.payload };
                let twist =
                    |mass: f64, l: f64| j.gearbox.static_twist(-self.rest_pull(l, mass) - j.output_torque(l, 0.0));
                let shift = twist(self.load_mass(), s[2]) - twist(old, s[2]);
                s[2] -= shift;
            }
            let factor = self.rest_stretch(s[2]);
            let carried = self.layout.sling.filter(|_| keep && self.body_mass() > 0.0).map(|a0| (a0, self.body(s)));
            self.place_on_rope(s, s[2] * factor, factor);
            if let Some((a0, (place, speed))) = carried {
                for k in 0..3 {
                    s[a0 + k] = place[k] - s[LOAD + k];
                    s[a0 + 3 + k] = speed[k] - s[LOAD_SPEED + k];
                }
            }
        }
        self.pick_loss += (before - self.energy(s)) / dt;
        self.measure_reach(s);
    }

    /// The end stops of the two travels, and the hook block, which can catch on something.
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let stop =
            |axis| sim_core::FaultPart { id: format!("stop.{axis}"), kinds: vec!["moved"], needs: Some("hard_stops") };
        let mut parts: Vec<_> = ["x", "y"].map(stop).into();
        parts.push(sim_core::FaultPart { id: "hook".into(), kinds: vec!["caught"], needs: None });
        parts
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        if (part, kind) == ("hook", "caught") {
            let place = self.snag.map_or([f64::NAN; 3], |(_, place)| place);
            self.snag = (severity > 0.0).then_some((severity * self.snag_at_full, place));
            return true;
        }
        let Some(k) = ["stop.x", "stop.y"].iter().position(|p| *p == part).filter(|_| kind == "moved") else {
            return false;
        };
        let end = self.strokes[k] - severity * self.stop_moved_at_full;
        self.drives[k].range.1 = end;
        self.side_b.iter_mut().filter(|_| k == 0).for_each(|j| j.range.1 = end);
        true
    }
    /// It catches where it is.
    fn fault_event(&mut self, s: &mut [f64], part: &str, _kind: &str, _severity: f64) {
        if let Some((_, place)) = self.snag.as_mut().filter(|(_, at)| part == "hook" && at[0].is_nan()) {
            place.copy_from_slice(&s[LOAD..LOAD + 3]);
        }
    }
    fn breakage(&self) -> Vec<f64> {
        self.snag.map_or(Vec::new(), |(_, place)| place.to_vec())
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        if let (Some((_, place)), Ok(kept)) = (&mut self.snag, breakage.try_into()) {
            *place = kept;
        }
    }

    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic_drives {
            return Vec::new();
        }
        // The bridge's second side turns with motor 0's drive.
        let side = self.side_b.iter().map(|j| (0, &j.gearbox.loose));
        self.drives.iter().enumerate().map(|(k, j)| (k, &j.gearbox.loose)).chain(side).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic_drives {
            return Vec::new();
        }
        self.drives.iter_mut().chain(self.side_b.iter_mut()).map(|j| &mut j.gearbox.loose).collect()
    }

    /// What the gearboxes' hysteresis carries between steps (elastic drives only).
    fn memory(&self) -> Vec<f64> {
        if !self.elastic_drives {
            return Vec::new();
        }
        sim_components::mech::Gearbox::anchors(self.drives.iter().chain(self.side_b.iter()).map(|j| &j.gearbox))
    }
    fn set_memory(&mut self, memory: &[f64]) {
        if self.elastic_drives {
            sim_components::mech::Gearbox::set_anchors(
                self.drives.iter_mut().chain(self.side_b.iter_mut()).map(|j| &mut j.gearbox),
                memory,
            );
        }
    }
    fn set_dwelling(&mut self, dwelling: bool) {
        self.dwelling = dwelling;
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        if self.full {
            let at = |d: usize| (self.travel(s, d), self.drive(d));
            return (0..self.layout.drives)
                .map(at)
                .map(|((pos, speed), j)| j.stop_substeps(pos, speed, dt))
                .max()
                .unwrap_or(1);
        }
        (0..3).map(|k| self.drives[k].stop_substeps(s[k], s[RATES + k], dt)).max().unwrap_or(1)
    }
    /// The push acts where the parts that touch are: on the hook's point (with it the payload under it), and with the
    /// hook block on the hook block's and the payload's at the sling's end (`push_on`); its power is the crash row.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push.clear();
        self.push.extend_from_slice(force);
        true
    }
    fn contact_axes(&self) -> usize {
        if self.sling.is_some() { 6 } else { 3 }
    }
    /// The hook's point P (the payload hangs on it, 0.3 m below), and with the hook block the payload's P2 = P1 + d.
    fn contact_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        pos[..3].copy_from_slice(&s[LOAD..LOAD + 3]);
        vel[..3].copy_from_slice(&s[LOAD_SPEED..LOAD_SPEED + 3]);
        if let Some(a) = self.layout.sling {
            for k in 0..3 {
                (pos[3 + k], vel[3 + k]) = (s[LOAD + k] + s[a + k], s[LOAD_SPEED + k] + s[a + 3 + k]);
            }
        }
    }
    fn contact_placed(&self, s: &[f64], at: &[f64], out: &mut Vec<f64>) {
        out.clear();
        out.extend_from_slice(s);
        out[LOAD..LOAD + 3].copy_from_slice(&at[..3]);
        if let Some(a) = self.layout.sling {
            for k in 0..3 {
                out[a + k] = at[3 + k] - at[k];
            }
        }
    }

    /// The gearboxes, in the order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some(law) = &self.thermal else { return };
        for (drive, rise) in self.drives.iter_mut().filter(|d| !d.coupled).zip(rises) {
            drive.gearbox.efficiency = law.gearbox_efficiency(*rise) * drive.extra_efficiency;
            drive.shaft.set_oil(law.viscosity_factor(*rise));
        }
        // The second carriage's gearbox is the bridge's twin and warms with it.
        if let (Some(b), Some(rise)) = (self.side_b.as_mut(), rises.first()) {
            b.gearbox.efficiency = law.gearbox_efficiency(*rise) * b.extra_efficiency;
            b.shaft.set_oil(law.viscosity_factor(*rise));
        }
    }

    /// The payload's own stretch on the longest rope (`kinematic_stretch`), and the default's 0.1 mm.
    fn setpoint_slack(&self) -> f64 {
        (self.height - self.axes[2].min) * self.payload * self.g / self.ea + 1e-4
    }

    /// The load's sway on its rope at the pose: sqrt(g / L) / (2 pi), L = H - z.
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.sway_omega(self.height - tool_pose[2]).map(|w| w / TAU)
    }

    /// The swing of `resonance_hz` and, with the hook block, the double pendulum's upper mode (`sway_omegas`), with the
    /// trolley held as `resonance_hz` has it (the swing has no damper of its own); the load's bounce on the elastic rope
    /// (and the sling), with effects.joint_elasticity the drives' modes, with the motors held (`held_modes`); with
    /// effects.bridge_skew the girder's yaw (`skew_modes`). Lowest first.
    fn modes(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        let length = self.height - tool_pose[2];
        let (lower, upper) = self.sway_omegas(length).map_or((None, None), |(lower, upper)| (Some(lower), upper));
        let mut out: Vec<sim_core::Mode> =
            [lower, upper].into_iter().flatten().map(|w| sim_core::Mode { hz: w / TAU, damping: 0.0 }).collect();
        out.extend(self.held_modes(length / self.kinematic_stretch()));
        out.extend(self.skew_modes(tool_pose[1]));
        out.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        out
    }

    /// The swings alone (the shaper acts on them, not on the bounce, the drives or the skew): the load's, and with the
    /// hook block the double pendulum's upper one.
    fn sway_modes(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        let (lower, upper) = self.sway_omegas(self.height - tool_pose[2]).map_or((None, None), |(l, u)| (Some(l), u));
        [lower, upper].into_iter().flatten().map(|w| sim_core::Mode { hz: w / TAU, damping: 0.0 }).collect()
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = vec![
            SignalInfo::new("rope.tension", "group-rope", "quantity-rope-tension", "N"),
            SignalInfo::new("rope.shortfall", "group-rope", "quantity-rope-shortfall", "N"),
            SignalInfo::new("rope.length", "group-rope", "quantity-rope-length", "m"),
            SignalInfo::new("load.sway_angle", "group-load", "quantity-sway-angle", "rad"),
            SignalInfo::new("load.sway", "group-load", "quantity-sway", "m"),
            SignalInfo::new("load.residual_sway", "group-load", "quantity-residual-sway", "m"),
            SignalInfo::new("load.floor_force", "group-load", "quantity-floor-force", "N"),
            SignalInfo::new("hoist.brake_load", "group-hoist", "quantity-brake-load", "N m"),
        ];
        if self.sling.is_some() {
            out.push(SignalInfo::new("load.sling_angle", "group-load", "quantity-sling-angle", "rad"));
        }
        if self.skew.is_some() {
            out.extend([
                SignalInfo::new("bridge.skew_angle", "group-bridge", "quantity-skew-angle", "rad"),
                SignalInfo::new("bridge.travel_a", "group-bridge", "quantity-bridge-travel", "m"),
                SignalInfo::new("bridge.travel_b", "group-bridge", "quantity-bridge-travel", "m"),
                SignalInfo::new("bridge.torque_a", "group-bridge", "quantity-bridge-torque", "N m"),
                SignalInfo::new("bridge.torque_b", "group-bridge", "quantity-bridge-torque", "N m"),
            ]);
        }
        for motor in &self.motors {
            out.push(SignalInfo::new(
                format!("gearbox.{}.output_torque", motor.id),
                motor.key,
                "quantity-gearbox-torque",
                "N m",
            ));
        }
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
        for k in 0..3 {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}shaft_{}", MOTOR_IDS[k]),
                MOTOR_KEYS[k],
                "quantity-shaft-friction-power",
                "W",
            ));
            let quantity =
                if self.drives[k].coupled { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" };
            out.push(SignalInfo::new(format!("{LOSS_PREFIX}gearbox_{}", MOTOR_IDS[k]), MOTOR_KEYS[k], quantity, "W"));
        }
        out.push(SignalInfo::new(
            format!("{LOSS_PREFIX}rolling_bridge"),
            "group-bridge",
            "quantity-friction-power",
            "W",
        ));
        out.push(SignalInfo::new(
            format!("{LOSS_PREFIX}rolling_trolley"),
            "group-trolley",
            "quantity-friction-power",
            "W",
        ));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}rope"), "group-rope", "quantity-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}hard_stops"), "group-crane", "quantity-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}other"), "loss-other", "quantity-power-given-off", "W"));
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        out
    }

    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        // The rigid rope's tension is the motion's; `half` below adds the rope's weight to it.
        let mut rope = self.rope(s);
        if !self.elastic {
            rope.tension = self.motion(s, torque).rope_state.tension;
            rope.drum = rope.tension;
        }
        let (d, _) = self.sway(s);
        let offset = d[0].hypot(d[1]);
        let residual = if self.dwelling { self.sway_amplitude(s) } else { 0.0 };
        let floor = if self.floor.is_some() { self.motion(s, torque).floor_force } else { 0.0 };
        // With the rope's own mass the tension grows down to up by the weight below: the signal is the drum's end
        // (the highest), the shortfall is judged at the hook's end (the least); `rope.tension` is their mean.
        let half = 0.5 * self.rope_mass * self.g * (self.height - s[LOAD + 2]);
        out.extend([
            rope.tension + half,
            (self.t_min - (rope.tension - half)).max(0.0),
            rope.length,
            offset.atan2(self.height - self.lower(s).0[2]),
            offset,
            residual,
            floor,
            self.brake_load(rope.drum + half),
        ]);
        if let Some(sl) = self.sling_state(s) {
            out.push(sl.u[2].abs().min(1.0).acos());
        }
        if let (Some(_), Some(i)) = (self.skew, self.layout.skew) {
            let torque_of = |d: usize| {
                let j = self.drive(d);
                let rotor = self.layout.rotor.map_or(j.ratio() * self.travel(s, d).0, |r0| s[r0 + d]);
                j.ripple.apply(self.command(torque, d), rotor)
            };
            out.extend([s[i], self.travel(s, 0).0, self.travel(s, 3).0, torque_of(0), torque_of(3)]);
        }
        out.extend(self.gear_torques(s, torque));
    }

    /// Torque breakdown per motor: inertia (the axis's own mass and rotor), gravity (the rope's pull on the axis: the
    /// load's weight on the hoist, the swing's pull on the travel drives), friction (motor shaft, brake, gearbox loss,
    /// the wheels' rolling), the rest (ripple, stops). Then the loss powers and the energies.
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let motion = self.motion(s, torque);
        let (powers, at_rotor) = self.losses(s, torque, &motion);
        for k in 0..3 {
            let j = &self.drives[k];
            let a = motion.acc[k];
            let (speed, rotor_acc) = match (&motion.full, self.layout.rotor) {
                (Some(ex), Some(r0)) => (s[r0 + self.layout.drives + k], j.rotor_inertia * ex.rotor_acc[k]),
                _ => (j.ratio() * s[RATES + k], j.rotor_inertia * j.ratio() * a),
            };
            let held = j.brake.torque(self.brake_engaged, speed, s[BRAKES + k]).0;
            let parts = [
                self.masses[k] * a / j.ratio() + rotor_acc,
                -motion.rope[k] / j.ratio(),
                j.shaft.torque(speed) + held + at_rotor[k] + motion.rolling[k] / j.ratio(),
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(powers);
        out.extend(self.energy_parts(s));
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque, &self.motion(s, torque)).0);
    }

    fn thermal_parts(&self) -> Vec<ThermalPart> {
        (0..3)
            .filter(|k| !self.drives[*k].coupled)
            .enumerate()
            .map(|(i, k)| ThermalPart {
                id: GEARBOX_IDS[k],
                kind: "gearbox",
                owner_key: MOTOR_KEYS[k],
                scene_part: "gearbox",
                scene_index: i,
            })
            .collect()
    }

    fn behind_gearbox_efficiency(&self, motor: usize) -> f64 {
        self.drives[motor].extra_efficiency
    }

    /// The runway's rails on their columns, the bridge on the wheels of its end carriages, under its girder's lower flange the
    /// trolley with its hoist, the rope off the drum's rim through its guide, coloured by its tension against the load's weight,
    /// the hook block and the load on its sling. A skew turns the bridge with all that hangs on it.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, Motor, UPRIGHT, about, facing, hanging, line, mix, sub};
        out.parts.clear();
        out.labels.clear();
        // The rigid rope's tension needs the torques, which a scene does not have: it shows the load's weight.
        let mut rope = self.rope(s);
        if !self.elastic {
            rope.tension = self.load_mass() * self.g;
        }
        let (h, up) = (self.height, [0.0, 0.0, 1.0]);
        let [length, span] = [self.strokes[0], self.strokes[1]];
        let (steel, dark, yellow) = ([0.55, 0.57, 0.6], [0.25, 0.25, 0.28], [0.85, 0.65, 0.1]);
        let orange = [0.9, 0.45, 0.1];
        let shine = [0.7, 0.7, 0.74];
        let [bridge_wheel, trolley_wheel, r] = [self.wheels[0], self.wheels[1], self.drum_radius];
        // With the sling the payload's own point stands on the floor (`crane.floor_height_m`), else the hook's 0.3 m over it.
        let ground = match (self.sling, self.floor) {
            (Some(_), Some(floor)) => floor - 0.5 * PAYLOAD_BOX[2],
            _ => 0.0,
        };
        let rail = h + 0.25;
        let half = 0.5 * self.wheelbase + 0.15;
        let [first, last] = [-half - 0.2, length + half + 0.2];
        for side in [-0.3, span + 0.3] {
            let rails = Shape::Box { size: [last - first, 0.15, 0.15] };
            out.parts.push(Part::new("rail", rails, [0.5 * length, side, rail], steel));
            for (end, inward) in [(first, 1.0), (last, -1.0)] {
                let column = Shape::Box { size: [0.2, 0.2, rail - 0.075 - ground] };
                out.parts.push(Part::new("column", column, [end, side, 0.5 * (rail - 0.075 + ground)], steel));
                // The buffer the end carriage runs against, 50 mm beyond its last place.
                let block = Shape::Box { size: [0.05, 0.12, 0.2] };
                let at = [end + 0.025 * inward, side, rail + 0.175];
                out.parts.push(Part::new("limit-stop-bracket", block, at, steel).seen());
                let rubber = Shape::Cylinder { radius: 0.04, length: 0.1 };
                let at = [end + 0.1 * inward, side, rail + 0.18];
                let along = facing([1.0, 0.0, 0.0], up);
                out.parts.push(Part::new("limit-stop", rubber, at, [0.12; 3]).facing(along).seen());
            }
        }
        // The bridge, in its own frame: y along the girder from its middle, over the rails' ends at y = -c and c.
        let psi = self.yaw(s).0;
        let (turned, stand) = (about(up, -psi), [s[0], self.y_centre, 0.0]);
        let marks = out.marks();
        let parts = &mut out.parts;
        let c = 0.5 * span + 0.3;
        let (lower, flange) = (h + 0.325, 0.03);
        let corner = |x: f64, z: f64| [x, z - 0.175];
        let outline = vec![
            corner(-0.15, 0.0),
            corner(0.15, 0.0),
            corner(0.15, flange),
            corner(0.03, flange),
            corner(0.03, 0.35 - flange),
            corner(0.15, 0.35 - flange),
            corner(0.15, 0.35),
            corner(-0.15, 0.35),
            corner(-0.15, 0.35 - flange),
            corner(-0.03, 0.35 - flange),
            corner(-0.03, flange),
            corner(-0.15, flange),
        ];
        let girder = Shape::Prism { outline, length: span + 0.9 };
        parts.push(Part::new("bridge", girder, [0.0, 0.0, h + 0.5], yellow));
        let wheel = |radius: f64, width: f64| Shape::Cylinder { radius, length: width };
        let spoke = |radius: f64, width: f64| Shape::Box { size: [1.7 * radius, width + 0.006, 0.25 * radius] };
        let axle = rail + 0.075 + bridge_wheel;
        for side in [-c, c] {
            let carriage = Shape::Box { size: [2.0 * half, 0.14, 0.2] };
            parts.push(Part::new("end-carriage", carriage, [0.0, side, axle + 0.045], yellow).seen());
            for x in [-0.5, 0.5] {
                let at = [x * self.wheelbase, side, axle];
                let angle = -s[0] / bridge_wheel;
                parts.push(Part::new("wheel", wheel(bridge_wheel, 0.15), at, dark).turned(angle).seen());
                parts.push(Part::new("wheel-spoke", spoke(bridge_wheel, 0.15), at, shine).turned(angle).seen());
            }
        }
        // The trolley, on the girder at y.
        let y = s[1] - self.y_centre;
        let on = lower + flange + trolley_wheel;
        let place = |x: f64, along: f64, z: f64| [x, y + along, z];
        let plate = Shape::Box { size: [0.4, 0.5, 0.03] };
        parts.push(Part::new("trolley", plate, place(0.0, 0.0, h + 0.285), dark));
        let across = facing([1.0, 0.0, 0.0], up);
        for x in [-1.0, 1.0] {
            let hanger = Shape::Box { size: [0.02, 0.5, on + 0.04 - h - 0.3] };
            parts.push(
                Part::new("trolley-side", hanger, place(0.18 * x, 0.0, 0.5 * (on + 0.04 + h + 0.3)), dark).seen(),
            );
            for along in [-0.2, 0.2] {
                let (at, angle) = (place(0.12 * x, along, on), s[1] / trolley_wheel);
                let disc = Part::new("wheel", wheel(trolley_wheel, 0.05), at, steel).facing(across);
                parts.push(disc.turned(angle).seen());
                let bar = Part::new("wheel-spoke", spoke(trolley_wheel, 0.05), at, shine).facing(across);
                parts.push(bar.turned(angle).seen());
            }
        }
        // The drum beside the rope, which leaves its rim plumb over the guide it swings from.
        let (centre, wound) = (place(r, 0.0, h + 0.15), s[2] / r);
        parts.push(Part::new("drum", wheel(r, 0.3), centre, [0.75, 0.75, 0.78]).turned(wound));
        let bar = Shape::Box { size: [1.7 * r, 0.306, 0.2 * r] };
        parts.push(Part::new("drum-bar", bar, centre, dark).turned(wound).seen());
        // What is wound on: the rope's turns side by side.
        let left = (self.capacity - s[2]).max(0.0) / (TAU * r) * ROPE_WIDTH;
        let coil = wheel(r + 0.5 * ROPE_WIDTH, left.clamp(0.005, 0.28));
        parts.push(Part::new("rope-wound", coil, centre, sim_core::scene::BELT_COLOR).turned(wound).seen());
        parts.push(Part::new("joint-pin", wheel(0.02, 0.36), centre, steel).seen());
        for along in [-0.17, 0.17] {
            let cheek = Shape::Box { size: [0.12, 0.02, 0.2] };
            parts.push(Part::new("drum-cheek", cheek, place(r, along, h + 0.18), dark).seen());
        }
        let guide = Shape::Box { size: [0.06, 0.32, 0.012] };
        parts.push(Part::new("rope-guide", guide, place(-0.045, 0.0, h), steel).seen());
        parts.push(
            Part::new("rope-guide", Shape::Box { size: [0.02, 0.32, 0.27] }, place(-0.07, 0.0, h + 0.135), dark).seen(),
        );
        // The drives: each behind the wheel or drum it turns, the bridge's outside the first rail.
        let drive = |k: usize, size: V3, gearbox: [f64; 2]| {
            let j = &self.drives[k];
            let rotor = self.layout.rotor.map_or(j.ratio() * s[k], |at| s[at + k]);
            Motor { size, gearbox: Some(gearbox), rotor, reversed: false, color: orange }
        };
        let units = [
            (
                drive(0, [0.14, 0.22, 0.14], [0.065, 0.12]),
                facing([0.0, -1.0, 0.0], up),
                [0.5 * self.wheelbase, -c - 0.08, axle],
            ),
            (drive(1, [0.1, 0.18, 0.1], [0.045, 0.08]), across, place(0.19, 0.2, on)),
            (drive(2, [0.15, 0.24, 0.15], [0.07, 0.14]), UPRIGHT, place(r, 0.18, h + 0.15)),
        ];
        for (k, (motor, rot, at)) in units.iter().enumerate() {
            draw::motor(&mut out.parts, *motor, rot, *at);
            out.labels.push(Label {
                pos: add(*at, [0.0, 0.0, 0.3]),
                owner_key: MOTOR_KEYS[k],
                value: self.drives[k].ratio() * s[RATES + k] * 60.0 / TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        // The cables: in loops on runners along the girder to the trolley, along the rail to the bridge.
        let loops = |parts: &mut Vec<Part>, from: V3, to: V3, longest: f64, count: usize| {
            // Their sag costs more than the rest of the crane.
            if draw::only_solid() {
                return;
            }
            let first = parts.len();
            for i in 0..count {
                let [a, b] = [i, i + 1].map(|i| mix(from, to, i as f64 / count as f64));
                line(parts, "motor-cable", &hanging(a, b, 1.15 * longest / count as f64, 8), 0.014, draw::CABLE_COLOR);
            }
            parts[first..].iter_mut().for_each(|part| part.visual = true);
        };
        let festoon = [-0.22, h + 0.32];
        let start = [festoon[0], -c - 0.1, festoon[1]];
        loops(&mut out.parts, start, [festoon[0], y - 0.25, festoon[1]], span + 0.6, 8);
        for (motor, rot, at) in &units[1..] {
            let plug = motor.plug(rot, *at);
            let way = [
                plug[0],
                plug[1],
                place(0.2, 0.28, h + 0.33),
                place(-0.1, 0.27, h + 0.31),
                [festoon[0], y - 0.25, festoon[1]],
            ];
            draw::motor_cable(&mut out.parts, &way);
        }
        let (motor, rot, at) = &units[0];
        let plug = motor.plug(rot, *at);
        draw::motor_cable(&mut out.parts, &[plug[0], plug[1], add(start, [0.2, -0.1, 0.15]), start]);
        out.carry_since(marks, &turned, stand);
        let end = add(draw::apply(&turned, start), stand);
        loops(&mut out.parts, [first, end[1], end[2]], end, last - first, 12);
        // The box on the first column the cables come from.
        let (at, size) = ([first, end[1], end[2]], [0.12, 0.08, 0.16]);
        out.parts.push(Part::new("cable-plug", Shape::Box { size }, at, [0.2, 0.21, 0.23]).seen());
        let parts = &mut out.parts;
        let (sheave, load) = (self.sheave(s), [s[LOAD], s[LOAD + 1], s[LOAD + 2]]);
        let sway = self.sway(s);
        let weight = (self.load_mass() * self.g).max(1.0);
        let shade = ((rope.tension - weight) / weight).clamp(-1.0, 1.0) as f32;
        let eye = add(load, [0.0, 0.0, 0.5 * HOOK_BOX[2]]);
        // Longer than the way to the load, a slack rope hangs through.
        let slack = if self.elastic && rope.stretch < 0.0 { -rope.stretch } else { 0.0 };
        let way = hanging(sheave, eye, draw::norm(sub(eye, sheave)) + slack, 8);
        for pair in std::iter::once([add(sheave, [0.0, 0.0, 0.15]), sheave]).chain(way.windows(2).map(|p| [p[0], p[1]]))
        {
            let shape = Shape::Segment { to: pair[1], width: ROPE_WIDTH };
            parts.push(Part::new("rope", shape, pair[0], sim_core::scene::BELT_COLOR).highlighted(shade));
        }
        // The hook block, as large as its box: the weight above, the hook under it.
        let block = Shape::Box { size: [HOOK_BOX[0], HOOK_BOX[1], 0.09] };
        parts.push(Part::new("hook", block, add(load, [0.0, 0.0, 0.035]), [0.9, 0.75, 0.1]));
        let mut curve = vec![[0.0, 0.0, 0.0], [0.0, 0.0, -0.016]];
        curve.extend((0..=8).map(|i| {
            let a = 0.5 * std::f64::consts::PI - f64::from(i) * 0.15 * std::f64::consts::PI;
            [0.026 * a.cos(), 0.0, -0.045 + 0.026 * a.sin()]
        }));
        let curve: Vec<V3> = curve.into_iter().map(|p| add(load, p)).collect();
        line(parts, "hook-iron", &curve, 0.016, [0.3, 0.3, 0.33]);
        let crate_at = |place: V3, id: &'static str, parts: &mut Vec<Part>| {
            parts.push(Part::new(id, Shape::Box { size: PAYLOAD_BOX }, place, [0.2, 0.5, 0.75]));
            for x in [-0.2, 0.2] {
                let [_, wide, high] = PAYLOAD_BOX;
                let strap = Shape::Box { size: [0.04, wide + 0.006, high + 0.006] };
                parts.push(Part::new("strap", strap, add(place, [x, 0.0, 0.0]), [0.15; 3]).seen());
            }
        };
        if self.attached && self.payload > 0.0 {
            let eye = add(load, [0.0, 0.0, -0.066]);
            if self.sling.is_some() {
                let low = self.lower(s).0;
                crate_at(low, "payload", parts);
                for [x, y] in [[-0.5, -0.5], [0.5, -0.5], [-0.5, 0.5], [0.5, 0.5]] {
                    let corner = add(low, [x * PAYLOAD_BOX[0], y * PAYLOAD_BOX[1], 0.5 * PAYLOAD_BOX[2]]);
                    let leg = Shape::Segment { to: corner, width: 0.012 };
                    parts.push(Part::new("sling", leg, eye, sim_core::scene::BELT_COLOR));
                }
            } else {
                let place = add(load, PAYLOAD_UNDER);
                crate_at(place, "payload", parts);
                let bail = [[-0.05, -0.1], [-0.05, -0.06], [0.05, -0.06], [0.05, -0.1]];
                let bail: Vec<V3> = bail.iter().map(|[y, z]| add(load, [0.0, *y, *z])).collect();
                line(parts, "sling", &bail, 0.014, [0.3, 0.3, 0.33]);
            }
        }
        if self.free {
            crate_at(self.body(s).0, "payload-set-down", parts);
        }
        out.labels.push(Label {
            pos: add(self.sheave(s), [0.0, 0.0, -0.5 * rope.length]),
            owner_key: "group-rope",
            value: rope.tension,
            unit_key: "unit-n",
            decimals: 0,
        });
        out.labels.push(Label {
            pos: add(load, [0.4, 0.0, 0.0]),
            owner_key: "group-load",
            value: sway.0[0].hypot(sway.0[1]) * 1e3,
            unit_key: "unit-mm",
            decimals: 0,
        });
    }

    /// On the hook what the rope pulls, on the trolley the same back; on the load the floor it stands on.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let motion = self.motion(s, torque);
        let (load, pull) = ([s[LOAD], s[LOAD + 1], s[LOAD + 2]], motion.rope_state.tension);
        let force = motion.rope_state.u.map(|u| -u * pull);
        out.push(sim_core::Arrow { pos: load, force, owner_key: "force-rope" });
        out.push(sim_core::Arrow { pos: self.sheave(s), force: force.map(|f| -f), owner_key: "force-rope" });
        if motion.floor_force > 0.0 {
            let force = [0.0, 0.0, motion.floor_force];
            out.push(sim_core::Arrow { pos: self.body(s).0, force, owner_key: "force-contact" });
        }
    }

    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some([tool[0], tool[1], tool[2]])
    }
    /// The runway, the bridge, the trolley, the hook and the load on its rope.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        let scene = Scene::solid(|out| self.scene(s, out));
        let joints = vec![(0, 1), (1, 2), (3, 4)];
        sim_core::OwnParts::drawn(&scene.parts, joints, |part, k| match part.id {
            "rail" | "column" => Some(0),
            "bridge" => Some(1),
            // The bridge's drive, then the trolley's and the hoist's.
            "motor" | "gearbox" => Some(if k == 0 { 1 } else { 2 }),
            "trolley" | "drum" => Some(2),
            "hook" => Some(3),
            "payload" => Some(4),
            _ => None,
        })
    }
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        let load = [s[LOAD], s[LOAD + 1], s[LOAD + 2]];
        let mut out = vec![sim_core::Aabb { centre: load, size: HOOK_BOX }];
        if self.attached && self.payload > 0.0 {
            let centre = if self.sling.is_some() { self.lower(s).0 } else { add(load, PAYLOAD_UNDER) };
            out.push(sim_core::Aabb { centre, size: PAYLOAD_BOX });
        }
        out
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_full;
