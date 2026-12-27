//! Crank and cam mechanisms, the core cases of a servo sizing tool, each a motor-driven joint
//! (`sim_components::chain::JointMachine`) that can run an electronic cam (`sim_components::cam`) as its cycle:
//!
//! - `slider-crank`: a crank, a connecting rod and a slider on a guide, as in presses and pushers (`crank`).
//! - `rotary-knife`: a knife roll cutting a moving web to format (`knife`).
//! - `flying-saw`: a saw on a carriage that runs with the material while it cuts and returns (`saw`).
//! - `disc-cam`: a cam disc turned by the servo lifting a roller follower on a slide against its spring (`disc`): the
//!   mechanical cam, its lift law, contact force and pressure angle.
//! - `toggle-press`: a crank pushing the knee of two links in line between the frame and the ram, a knuckle-joint press:
//!   the force amplification towards the links' dead centre, the frame's stretch, the force capacity over the stroke
//!   (`toggle`). `toggle-press-screw`: the same links, the knee on the nut of a ball screw.
//! - `geneva-drive` and `cam-indexer`: a rotary indexing table stepped on a station per turn of its driver, by a Geneva
//!   wheel (its infinite jerk at the pin's entry) or by a cam index drive with the modified sine (`indexer`): the
//!   contact force, the index accuracy in the dwell and the table's settling after each index.
//!
//! With `cam.run = false` (as shipped) the cycle is the config's `[[cycle.segment]]`, as on every machine: the crank
//! swings through its working stroke and back as a servo press in pendulum mode does, the knife indexes, the saw's
//! carriage moves. With `cam.run = true` the controller runs the mechanism's cam instead: the master (virtual, or the
//! web or material) comes up to speed in `cam.ramp_s` and the slave follows; one pass is one master period.
//!
//! Each has its config in `config/`: `config/common.toml` with what all share, then the machine's file; beside it
//! `<id>-cam.toml`, the same config with `cam.run = true`, a whole config to load.

mod crank;
mod disc;
mod draw;
mod indexer;
mod knife;
mod pin;
mod saw;
mod toggle;

use sim_components::chain::{JOINT_KEYS, JointMachine, JointSpec, MOTOR_IDS, MOTOR_KEYS, Mechanism};
use sim_components::joint::RotaryJoint;
use sim_components::mech::ThermalFeedback;
use sim_core::{AxisInfo, Config, ConfigError, Machine, MachineEntry, MotorInfo};

pub use crank::SliderCrank;
pub use disc::DiscCam;
pub use indexer::{Drive, Indexer, modified_sine};
pub use knife::RotaryKnife;
pub use saw::FlyingSaw;
pub use toggle::{Knee, TogglePress};

const I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

/// The effects of `common.toml` that the machine does not model, refused switched on (`refuse_unmodelled`): the table's
/// twist is the indexers', the follower's lift-off the disc cam's, and none has links to bend.
const NO_TWIST_LIFT_OFF_OR_LINKS: &[&str] =
    &["table_twist", "follower_lift_off", "link_bending", "link_bending_reaction"];

macro_rules! entry {
    ($name:ident, $id:literal, $file:literal, $build:expr, $unmodelled:expr) => {
        pub static $name: MachineEntry = MachineEntry {
            id: $id,
            key: concat!("machine-", $id),
            default_config: concat!(
                include_str!("../config/common.toml"),
                "\n",
                include_str!(concat!("../config/", $file))
            ),
            i18n: I18N,
            simple: include_str!(concat!("../simple/", $id, ".toml")),
            design: "",
            build: |cfg| {
                sim_components::refuse_unmodelled(cfg, $unmodelled)?;
                $build(cfg)
            },
            suite_configs: || suite_configs(&$name),
        };
    };
}

entry!(SLIDER_CRANK, "slider-crank", "slider-crank.toml", crank::build, NO_TWIST_LIFT_OFF_OR_LINKS);
entry!(ROTARY_KNIFE, "rotary-knife", "rotary-knife.toml", knife::build, NO_TWIST_LIFT_OFF_OR_LINKS);
entry!(FLYING_SAW, "flying-saw", "flying-saw.toml", saw::build, NO_TWIST_LIFT_OFF_OR_LINKS);
entry!(DISC_CAM, "disc-cam", "disc-cam.toml", disc::build, &["table_twist", "link_bending", "link_bending_reaction"]);
entry!(TOGGLE_PRESS, "toggle-press", "toggle-press.toml", toggle::build, NO_TWIST_LIFT_OFF_OR_LINKS);
entry!(
    TOGGLE_PRESS_SCREW,
    "toggle-press-screw",
    "toggle-press-screw.toml",
    toggle::build_screw,
    NO_TWIST_LIFT_OFF_OR_LINKS
);
const INDEXER: &[&str] = &["follower_lift_off", "link_bending", "link_bending_reaction"];
entry!(GENEVA_DRIVE, "geneva-drive", "geneva-drive.toml", indexer::build_geneva, INDEXER);
entry!(CAM_INDEXER, "cam-indexer", "cam-indexer.toml", indexer::build_cam, INDEXER);

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 8] = [
    "joint_friction",
    "motor_friction",
    "gearbox_efficiency",
    "gearbox_drag",
    "gearbox_lost_motion",
    "torque_ripple",
    "holding_brake",
    "process_force",
];

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
///
/// The disc cam and the indexers have the rotor without its brake: the suite's pulse then lasts a whole number of
/// periods of the gearbox's own mode (some 2 kHz) and hardly rings it. With the brake it does, and the integrator damps
/// that ringing away within the suite's 10 s (up to 1.3 % of the pulse's 1.2 mJ), which the energy check would count.
pub fn hand_values(entry: &MachineEntry) -> &'static [&'static str] {
    match entry.id {
        "flying-saw" => &[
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
        "toggle-press-screw" => &[
            "screw.root_diameter_m = 0.0212",
            "screw.nut_stiffness_n_m = 3.5e+08",
            "screw.preload_n = 390.0",
            "screw.dynamic_load_rating_n = 13000.0",
            "screw.static_load_rating_n = 26000.0",
            "screw.max_dn = 70000.0",
        ],
        "geneva-drive" => &[
            "motor.rotor_inertia_kgm2 = 1.7e-4",
            "gearbox.efficiency = 0.97",
            "indexer.wheel_inertia_kgm2 = 0.03",
            "table.inertia_kgm2 = 0.4",
        ],
        "cam-indexer" => &[
            "motor.rotor_inertia_kgm2 = 1.7e-4",
            "gearbox.efficiency = 0.97",
            "indexer.driver_inertia_kgm2 = 0.012",
            "table.inertia_kgm2 = 0.4",
        ],
        "disc-cam" => &["motor.rotor_inertia_kgm2 = 1.7e-4"],
        "rotary-knife" => &["knife.inertia_kgm2 = 0.08"],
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
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    let stops = if cfg.get("slide.stop_damping_n_s_m").is_ok() {
        "slide.stop_damping_n_s_m"
    } else {
        "joint.stop_damping_nm_s_rad"
    };
    cfg.set_text(&format!("{stops} = 0.0")).unwrap();
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload.
fn suite_configs(entry: &MachineEntry) -> Vec<Config> {
    [(false, true), (false, false), (true, true), (true, false)]
        .into_iter()
        .map(|(elastic, payload)| {
            let mut cfg = lossless_config(entry);
            cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
            cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
            // The hanging ram makes the suite's middle of the stroke (265 degrees) unstable under a constant torque:
            // -g m_x x'' = -4.50 N m/rad against J = 0.171 kg m^2, growing at 5.1 per second, so the crank fell over and
            // rang in its stops. The drive's loop holds it; the default config, with gravity, takes the suite's short runs.
            if entry.id == SLIDER_CRANK.id {
                cfg.set_text("effects.gravity = false").unwrap();
            }
            cfg
        })
        .collect()
}

fn gravity(cfg: &Config) -> Result<f64, ConfigError> {
    Ok(if cfg.bool("effects.gravity")? { G } else { 0.0 })
}

fn payload(cfg: &Config) -> Result<f64, ConfigError> {
    Ok(if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 })
}

/// The master of `[cam]` where `cam.run` is on: its speed, the period of `cam`, and `cam.ramp_s`.
fn master(cfg: &Config, speed: f64, period: f64) -> Result<Option<sim_core::CamMaster>, ConfigError> {
    if !cfg.bool("cam.run")? {
        return Ok(None);
    }
    Ok(Some(sim_core::CamMaster { speed, period, ramp_s: cfg.positive("cam.ramp_s")? }))
}

/// The axis `id` over `range`, its limits `axis.<id>.max_velocity_<unit>_s`, `max_acceleration_<unit>_s2` and
/// `max_jerk_<unit>_s3`.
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

/// A joint machine of one joint (with its gear lever, `None` where it has no converter, and its unit) and its axis.
/// A joint that turns on (`turns_on`: a crank, a knife roll, a disc, an indexer's driver) has no stops of its own: the
/// axis range (`joint.min_angle_deg`, `max_angle_deg`) is what the cycle and paths may use, and a cam may run it on
/// past that range, or ramp it down there when it is taken away. End stops are optional: `joint.stop_min_deg` /
/// `joint.stop_max_deg` put the joint's stops (`effects.hard_stops`, `joint.stop_*`) at those angles, either alone or
/// both.
fn machine<M: Mechanism + 'static>(
    cfg: &Config,
    mechanism: M,
    (mut drive, gear_lever, unit): (RotaryJoint, Option<f64>, &'static str),
    axis: AxisInfo,
    turns_on: bool,
) -> Result<Box<dyn Machine>, ConfigError> {
    if turns_on {
        let stop = |key: &str, none: f64| -> Result<f64, ConfigError> {
            if cfg.get(key).is_ok() { cfg.f64(key).map(f64::to_radians) } else { Ok(none) }
        };
        drive.range = (stop("joint.stop_min_deg", -1e12)?, stop("joint.stop_max_deg", 1e12)?);
        if drive.range.0 >= drive.range.1 {
            return Err(ConfigError::Invalid("joint.stop_min_deg".into()));
        }
    }
    let spec = JointSpec { drive, id: MOTOR_IDS[0], key: JOINT_KEYS[0], gear_lever, unit };
    sim_components::base::mount(
        cfg,
        Box::new(JointMachine::new(
            mechanism,
            vec![spec],
            cfg.bool("effects.joint_elasticity")?,
            ThermalFeedback::from_config(cfg)?,
            vec![axis],
            vec![MotorInfo { id: MOTOR_IDS[0], key: MOTOR_KEYS[0] }],
        )),
    )
}

/// A table of `<prefix>.<at>` against `<prefix>.<value>`, two arrays of the same length with `at` rising: linear between
/// its points and 0 outside them (a press force that starts and ends with the table).
#[derive(Debug, Clone, Default)]
struct Table {
    at: Vec<f64>,
    value: Vec<f64>,
}

impl Table {
    fn from_config(cfg: &Config, at: &str, value: &str) -> Result<Self, ConfigError> {
        let read = |key: &str| -> Result<Vec<f64>, ConfigError> {
            cfg.array(key)?
                .iter()
                .map(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)))
                .map(|f| f.filter(|f| sim_core::config::number(*f, key).is_ok()))
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| ConfigError::Type(key.into()))
        };
        let (a, v) = (read(at)?, read(value)?);
        if a.is_empty() || a.len() != v.len() || a.windows(2).any(|w| w[1] <= w[0]) {
            return Err(ConfigError::Invalid(at.into()));
        }
        Ok(Self { at: a, value: v })
    }

    fn at(&self, x: f64) -> f64 {
        let (a, v) = (&self.at, &self.value);
        if a.is_empty() || x < a[0] || x > a[a.len() - 1] {
            return 0.0;
        }
        let i = a.partition_point(|p| *p <= x).clamp(1, a.len().max(2) - 1);
        if a.len() == 1 {
            return v[0];
        }
        let u = (x - a[i - 1]) / (a[i] - a[i - 1]);
        v[i - 1] + u * (v[i] - v[i - 1])
    }
}

/// The share of a process force that acts at speed `v` in the direction it works in: 0 at rest, below `smoothing` and
/// backwards, 1 from twice `smoothing` on, linear between: the force fades out where the motion turns, not in a step,
/// and a tool at rest in the material does not chatter against it on the speed loop's noise.
fn forwards(v: f64, smoothing: f64) -> f64 {
    (v / smoothing - 1.0).clamp(0.0, 1.0)
}

#[cfg(test)]
mod disc_tests;
#[cfg(test)]
mod indexer_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod toggle_screw_tests;
#[cfg(test)]
mod toggle_tests;
