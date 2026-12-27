//! Machines built from one motor-driven joint per axis (`sim_components::chain::JointMachine`), one for each kind of
//! transmission and mechanism the components offer, so that each can be run and sized:
//!
//! - `screw-axis`: a carriage on a ball screw (`slide`).
//! - `rack-axis`: a carriage driven by a pinion on a rack through a planetary gearbox (`slide`).
//! - `linear-motor-axis`: a carriage on an ironcore linear motor, no transmission (`slide`).
//! - `rotary-table`: an indexing table behind a strain wave or worm gear (`table`).
//! - `urdf-arm`: a serial six-axis arm whose bodies come from a URDF file (`arm`).
//! - `scara`: a SCARA arm from a URDF file, its vertical joint on a ball screw (`arm`).
//! - `dual-scara`: two SCARA arms on one base that keep clear of each other (`dual`).
//! - `palletiser`: a four-axis palletiser from a URDF file, a parallelogram keeping its flange level (`arm`).
//! - `arm-on-track`: the six-axis arm on a carriage that runs on a floor track, a seventh joint driven by a rack and
//!   pinion, its guide blocks loaded by the arm's reaction (`arm`).
//! - `stacker-crane`: a storage and retrieval machine with a mast that sways (`crane`).
//! - `belt-conveyor`: a belt conveyor with its drive drum, whose belt and goods can slip (`conveyor`).
//! - `planar-motor`: a mover that floats over a floor of coils, six direct drives (`planar`).
//!
//! Each has its own default config in `config/`, whole or in two parts: `config/common.toml` with what all share, then the machine's file.

mod arm;
mod conveyor;
mod crane;
mod dual;
mod planar;
mod slide;
mod table;
mod tool;

use sim_components::catalog::motor_config;
use sim_components::chain::{JOINT_KEYS, JointMachine, JointSpec, MOTOR_IDS, MOTOR_KEYS, Mechanism};
use sim_components::joint::RotaryJoint;
use sim_components::mech::{Gearbox, ThermalFeedback};
use sim_components::rigid::Chain;
use sim_core::{AxisInfo, Config, ConfigError, Machine, MachineEntry, MotorInfo};

const I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

macro_rules! entry {
    ($name:ident, $id:literal, $file:literal, $build:expr) => {
        entry!($name, $id, whole concat!(
            include_str!("../config/common.toml"),
            "\n",
            include_str!(concat!("../config/", $file))
        ), $build);
    };
    ($name:ident, $id:literal, whole $config:expr, $build:expr) => {
        pub static $name: MachineEntry = MachineEntry {
            id: $id,
            key: concat!("machine-", $id),
            default_config: $config,
            i18n: I18N,
            simple: include_str!(concat!("../simple/", $id, ".toml")),
            design: "",
            build: |cfg| sim_components::base::mount(cfg, ($build)(cfg)?),
            suite_configs: || suite_configs(&$name),
        };
    };
}

entry!(SCREW, "screw-axis", "screw.toml", |cfg| slide::build(cfg, slide::Kind::Screw));
entry!(RACK, "rack-axis", "rack.toml", |cfg| slide::build(cfg, slide::Kind::Rack));
entry!(LINEAR_MOTOR, "linear-motor-axis", "linear-motor.toml", |cfg| slide::build(cfg, slide::Kind::LinearMotor));
entry!(ROTARY_TABLE, "rotary-table", "table.toml", table::build);
entry!(URDF_ARM, "urdf-arm", "arm.toml", arm::build);
entry!(SCARA, "scara", "scara.toml", arm::build);
entry!(DUAL_SCARA, "dual-scara", "dual-scara.toml", dual::build);
entry!(STACKER_CRANE, "stacker-crane", whole include_str!("../config/stacker-crane.toml"), crane::build);
entry!(
    BELT_CONVEYOR,
    "belt-conveyor",
    whole include_str!("../config/belt-conveyor.toml"),
    conveyor::build
);
entry!(PLANAR_MOTOR, "planar-motor", whole include_str!("../config/planar-motor.toml"), planar::build);
entry!(PALLETISER, "palletiser", "palletiser.toml", arm::build);
entry!(ARM_ON_TRACK, "arm-on-track", "arm-on-track.toml", arm::build);

/// The arm of a chain wired in a machine file, joint by joint, with its joints' gear ratios; `cfg` as the arms above.
pub fn build_chain(cfg: &Config, chain: Chain, ratios: Vec<f64>) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, arm::build_chain(cfg, chain, ratios)?)
}

/// The full configs of the SCARA and the six-axis arm in tool space (`kinematics.tool_space = true`), with a cycle of
/// straight lines of the tool: for `--config`.
pub const SCARA_TOOL_CONFIG: &str = include_str!("../config/scara-tool.toml");
pub const ARM_TOOL_CONFIG: &str = include_str!("../config/arm-tool.toml");
/// The five-axis and the seven-axis (redundant) example arms in tool space (`urdf/five-axis.urdf`,
/// `urdf/seven-axis.urdf`), for `--config` with the `urdf-arm` machine.
pub const ARM5_TOOL_CONFIG: &str = include_str!("../config/arm5-tool.toml");
pub const ARM7_TOOL_CONFIG: &str = include_str!("../config/arm7-tool.toml");
/// Two real seven-axis arms in tool space, for `--config` with the `urdf-arm` machine: the Franka Research 3
/// (`urdf/franka-fr3.urdf`) and the KUKA LBR iiwa 14 (`urdf/kuka-iiwa14.urdf`).
pub const FR3_CONFIG: &str = include_str!("../config/franka-fr3.toml");
pub const IIWA14_CONFIG: &str = include_str!("../config/kuka-iiwa14.toml");
/// The six-axis arm on its track in tool space: the track's position beside the flange's pose.
pub const ARM_ON_TRACK_TOOL_CONFIG: &str = include_str!("../config/arm-on-track-tool.toml");

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 10] = [
    "joint_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_mesh_friction",
    "gearbox_efficiency",
    "torque_ripple",
    "holding_brake",
    // Of the belt conveyor alone.
    "belt_slip",
    "load_slip",
];

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub fn hand_values(entry: &MachineEntry) -> &'static [&'static str] {
    match entry.id {
        "rack-axis" => &[
            "rack.teeth = 30.0",
            "rack.pinion_inertia_kgm2 = 1.0e-04",
            "rack.rated_feed_force_n = 3000.0",
            "gearbox.efficiency = 0.97",
            "gearbox.stiffness_nm_rad = 35752.6",
            "gearbox.inertia_at_input_kgm2 = 4.06e-5",
            "gearbox.efficiency_torque_nm = 120.0",
            "gearbox.stiffness_t1_nm = 120.0",
            "gearbox.stiffness_t2_nm = 120.0",
            "gearbox.stiffness_k2_nm_rad = 35752.6",
            "gearbox.stiffness_k3_nm_rad = 35752.6",
            "ratings.gearbox_rated_torque_nm = 120.0",
            "ratings.gearbox_max_torque_nm = 192.0",
        ],
        "screw-axis" => &[
            "screw.root_diameter_m = 0.0212",
            "screw.nut_stiffness_n_m = 3.5e+08",
            "screw.preload_n = 390.0",
            "screw.dynamic_load_rating_n = 13000.0",
            "screw.static_load_rating_n = 26000.0",
            "screw.max_dn = 70000.0",
        ],
        "linear-motor-axis" => &[
            "linear_motor.attraction_force_n = 2500.0",
            "motor.rotor_inertia_kgm2 = 3.0",
            "ratings.guide_dynamic_load_rating_n = 60000.0",
            "ratings.guide_max_load_n = 20000.0",
        ],
        "stacker-crane" => &["mast.mass_per_m_kg_m = 46.5"],
        "arm-on-track" => {
            &["rack.teeth = 30.0", "rack.pinion_inertia_kgm2 = 1.0e-04", "rack.rated_feed_force_n = 3000.0"]
        }
        _ => &[],
    }
}

/// The entry's shipped config with `hand_values`, without what `by_hand` leaves out.
pub fn hand_config(entry: &MachineEntry) -> Config {
    let mut cfg = sim_core::testkit::by_hand(entry.config());
    hand_values(entry).iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config(entry: &MachineEntry) -> Config {
    let mut cfg = hand_config(entry);
    for effect in LOSSY_EFFECTS.map(|effect| format!("effects.{effect}")) {
        if cfg.get(&effect).is_ok() {
            cfg.set_text(&format!("{effect} = false")).unwrap();
        }
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    // And a joint's own gearbox's (`[gearbox.<k>]`, catalog::motor_config).
    let own: Vec<String> = cfg
        .get("gearbox")
        .ok()
        .and_then(|g| g.as_table())
        .map(|t| t.iter().filter(|(_, v)| v.get("damping_nm_s_rad").is_some()).map(|(k, _)| k.clone()).collect())
        .unwrap_or_default();
    for id in own {
        cfg.set_text(&format!("gearbox.{id}.damping_nm_s_rad = 0.0")).unwrap();
    }
    // Both where a machine has both (the SCARA's joints and its slide).
    for stops in [
        "slide.stop_damping_n_s_m",
        "joint.stop_damping_nm_s_rad",
        "travel.stop_damping_n_s_m",
        "hoist.stop_damping_n_s_m",
        "fork.stop_damping_n_s_m",
        "mast.damping_ratio",
        // The converters' own dampers.
        "travel.damping_ratio",
        "hoist.damping_ratio",
        "fork.damping_ratio",
        "drum.coupling_damping_ratio",
        "mover.stop_damping_n_s_m",
    ] {
        if cfg.get(stops).is_ok() {
            cfg.set_text(&format!("{stops} = 0.0")).unwrap();
        }
    }
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload; the elastic one with the payload also with part
/// heating and the temperature feedback (no loss, so nothing warms).
///
/// The six-axis arm without gravity: held by constant torques, as the suite holds it after its pulse, an arm whose
/// upper arm stands up is an inverted pendulum and falls away from the pose, and the energy it then trades between
/// height and speed dwarfs the pulse's (a real property, not a numerical one: the position loops hold it). Gravity's
/// part of the dynamics is checked on the default config (static hold, loss budget) and in `rigid`'s tests.
fn suite_configs(entry: &MachineEntry) -> Vec<Config> {
    [(false, true), (false, false), (true, true), (true, false)]
        .into_iter()
        .map(|(elastic, payload)| {
            let mut cfg = lossless_config(entry);
            cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
            cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
            cfg.set_text(&format!("effects.part_heating = {}", elastic && payload)).unwrap();
            cfg.set_text(&format!("effects.thermal_feedback = {}", elastic && payload)).unwrap();
            if ["urdf-arm", "palletiser", "arm-on-track"].contains(&entry.id) {
                cfg.set_text("effects.gravity = false").unwrap();
            }
            cfg
        })
        .collect()
}

fn gravity(cfg: &Config) -> Result<f64, ConfigError> {
    Ok(if cfg.bool("effects.gravity")? { G } else { 0.0 })
}

fn payload(cfg: &Config, key: &str) -> Result<f64, ConfigError> {
    Ok(if cfg.bool("effects.payload")? { cfg.non_negative(key)? } else { 0.0 })
}

/// An axis whose limits are `axis.<id>.max_velocity_<unit>_s`, `max_acceleration_<unit>_s2` and `max_jerk_<unit>_s3`.
fn axis(
    cfg: &Config,
    id: &'static str,
    key: &'static str,
    unit: &'static str,
    (min, max): (f64, f64),
) -> Result<AxisInfo, ConfigError> {
    let get = |what: &str, rate: &str| cfg.positive(&format!("axis.{id}.max_{what}_{unit}_{rate}"));
    Ok(AxisInfo {
        id,
        key,
        unit,
        min,
        max,
        max_vel: get("velocity", "s")?,
        max_acc: get("acceleration", "s2")?,
        max_jerk: get("jerk", "s3")?,
    })
}

/// A joint machine of `joints` (each with its gear lever, `None` where the joint is driven without a converter, and
/// its unit, "m" or "rad") and `axes`, one motor per joint.
fn machine<M: Mechanism + 'static>(
    cfg: &Config,
    mechanism: M,
    joints: Vec<(RotaryJoint, Option<f64>, &'static str)>,
    axes: Vec<AxisInfo>,
) -> Result<Box<dyn Machine>, ConfigError> {
    let specs = joints
        .into_iter()
        .enumerate()
        .map(|(k, (drive, gear_lever, unit))| JointSpec {
            drive,
            id: MOTOR_IDS[k],
            key: JOINT_KEYS[k],
            gear_lever,
            unit,
        })
        .collect::<Vec<_>>();
    let motors = (0..specs.len()).map(|k| MotorInfo { id: MOTOR_IDS[k], key: MOTOR_KEYS[k] }).collect();
    // Each joint's gearbox warms from its own efficiency (`[gearbox.<k>]` over `[gearbox]`).
    let gear_efficiencies = (0..specs.len())
        .map(|k| Gearbox::configured_efficiency(&motor_config(cfg, MOTOR_IDS[k])?))
        .collect::<Result<_, _>>()?;
    let mut machine = JointMachine::new(
        mechanism,
        specs,
        cfg.bool("effects.joint_elasticity")?,
        ThermalFeedback::from_config(cfg)?,
        axes,
        motors,
    );
    machine.gear_efficiencies = gear_efficiencies;
    Ok(Box::new(machine))
}

/// `ratings.required_life_h`, where it is set.
fn required_life(cfg: &Config) -> Option<f64> {
    cfg.f64("ratings.required_life_h").ok()
}

#[cfg(test)]
mod tests;
