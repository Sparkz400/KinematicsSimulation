//! Fault injection: what a config's `[[fault]]` entries ask for, and when each is in force.
//!
//! A fault names a part the machine lists (`Machine::fault_parts`), a kind of failure, a severity from 0 (healthy) to 1,
//! when it begins, how long it takes to grow, and whether it holds or comes and goes. `Injection` works out the
//! severity of each at a time; `Sim::step` hands a changed severity to the machine (`Machine::set_fault`), which works
//! the faulted values out from those it was built with. The controller does not know of a fault (it plans with a
//! machine built without them) unless `fault_options.controller_knows` says so.

use sim_core::{Config, ConfigError, FaultPart, Loose, LooseEnd, Machine};
use toml::Value;

/// The laws that turn a severity into a change of a part (`faults.toml`), each an [estimate].
const LAWS: &str = include_str!("../faults.toml");

/// The value of the law `name`: the config's `fault_law.<name>` where it has one, else the shipped one (`faults.toml`).
/// A factor at severity 1, so positive.
pub fn law(cfg: &Config, name: &str) -> Result<f64, ConfigError> {
    let path = format!("fault_law.{name}");
    if cfg.get(&path).is_ok() {
        return cfg.positive(&path);
    }
    static SHIPPED: std::sync::OnceLock<Config> = std::sync::OnceLock::new();
    let shipped = SHIPPED.get_or_init(|| {
        Config::parse(&format!("format_version = {}\n{LAWS}", sim_core::config::FORMAT_VERSION))
            .expect("faults.toml reads")
    });
    shipped.positive(name).map_err(|_| ConfigError::Missing(path))
}

/// The maintenance slider (`[maintenance] level`, 0 well kept to 1 neglected, from `start_s` over `ramp_s`): every kind of wear
/// the config has values for, at that one severity, each through its own law. Kinds whose effect is off are left out (the slider
/// is for every machine, so a switch off is no error), and so are the ones with no value in the config.
fn maintenance(cfg: &Config) -> Result<Vec<Fault>, ConfigError> {
    let number = |key: &str, default: f64| match cfg.get(&format!("maintenance.{key}")) {
        Err(_) => Ok(default),
        Ok(v) => v
            .as_float()
            .or_else(|| v.as_integer().map(|n| n as f64))
            .filter(|x| x.is_finite())
            .ok_or_else(|| ConfigError::Type(format!("maintenance.{key}"))),
    };
    let mut level = number("level", 0.0)?;
    // The age of the machine instead of a level: the share of its service life, to the power of the wear's shape. The life and the
    // shape are laws (`faults.toml`, [estimate]) that a config replaces by `maintenance.life_hours` and `.wear_exponent`.
    if cfg.get("maintenance.hours").is_ok() {
        if cfg.get("maintenance.level").is_ok() {
            return Err(ConfigError::Invalid("maintenance.hours".into()));
        }
        let hours = number("hours", 0.0)?;
        let life = if cfg.get("maintenance.life_hours").is_ok() {
            number("life_hours", 0.0)?
        } else {
            law(cfg, "service_life_h")?
        };
        let shape = if cfg.get("maintenance.wear_exponent").is_ok() {
            number("wear_exponent", 1.0)?
        } else {
            law(cfg, "wear_exponent")?
        };
        if !(hours >= 0.0) {
            return Err(ConfigError::Invalid("maintenance.hours".into()));
        }
        if !(life > 0.0) {
            return Err(ConfigError::Invalid("maintenance.life_hours".into()));
        }
        if !(shape > 0.0) {
            return Err(ConfigError::Invalid("maintenance.wear_exponent".into()));
        }
        level = (hours / life).powf(shape).min(1.0);
    }
    if !(0.0..=1.0).contains(&level) {
        return Err(ConfigError::Invalid("maintenance.level".into()));
    }
    let (start_s, ramp_s) = (number("start_s", 0.0)?, number("ramp_s", 0.0)?);
    if !(start_s >= 0.0 && ramp_s >= 0.0) {
        return Err(ConfigError::Invalid("maintenance.start_s".into()));
    }
    if level == 0.0 {
        return Ok(Vec::new());
    }
    let wear = crate::wear::rules()
        .iter()
        .filter(|r| r.slider && !r.discrete && r.active(cfg, None))
        .map(|r| (r.part.as_str(), r.kind.as_str(), r.law.as_str()));
    // The cooling's fouling is the simulation's (the parts' thermal resistance), where the machine has parts that warm.
    let cooling =
        (cfg.bool("effects.part_heating") == Ok(true)).then_some(("cooling", "fouling", "cooling_resistance_at_full"));
    wear.chain(cooling)
        .map(|(part, kind, law_name)| {
            let full = law(cfg, law_name)?;
            Ok(Fault {
                part: part.into(),
                kind: kind.into(),
                severity: level,
                start_s,
                ramp_s,
                pattern: Pattern::Steady,
                full,
                injected: false,
            })
        })
        .collect()
}

/// What a loose connection (`sim_core::Loose`) gets from a fault of severity s, `full` its law at severity 1.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Loosens {
    /// It passes at most `full` / s of the motor's peak torque.
    Torque,
    /// Its teeth pass at most `full` / s of the motor's peak torque, then ride over each other to the next mesh
    /// (`sim_core::Loose::ride`).
    Teeth,
    /// It holds at most `full` / s of the belt's pretension (`Fault::full` is then the force).
    Tension,
    /// The web's friction on the roller is `full` / s, over the half turn it is wrapped.
    Web,
    /// It has a play of s `full` more, in the output's unit.
    Play,
    /// The belt's way on the carriage is s `full` more, over the pulley's radius (`Fault::full` is then the angle).
    Plate,
    /// Its pins have a clearance of s `full` more, a play of the drive's output over their lever.
    Pin,
}

/// Which connections a kind loosens.
type Fits = fn(&Loose) -> bool;

/// The kinds of what comes loose: part, kind, law, what it does and to which connections (`Machine::loose`). A machine lists
/// those it has a connection for.
const LOOSE_KINDS: [(&str, &str, &str, Loosens, Fits); 17] = [
    ("pulley", "slip", "clamp_torque_share_at_full", Loosens::Torque, |l| l.end == LooseEnd::Pulley),
    ("pulley", "bore_wear", "pulley_play_at_full_rad", Loosens::Play, |l| l.end == LooseEnd::Pulley),
    ("pinion", "slip", "clamp_torque_share_at_full", Loosens::Torque, |l| l.end == LooseEnd::Pinion),
    // A greasy or wet rail; `wheel.side_b` the wheels at the second side alone, which then lags.
    ("wheel", "slip", "wheel_grip_share_at_full", Loosens::Torque, |l| l.end == LooseEnd::Wheel),
    ("coupling", "slip", "clamp_torque_share_at_full", Loosens::Torque, on_a_shaft),
    ("gearbox", "teeth_stripped", "teeth_torque_share_at_full", Loosens::Torque, |l| on_a_shaft(l) && l.geared),
    ("gearbox", "ratcheting", "ratcheting_torque_share_at_full", Loosens::Teeth, |l| on_a_shaft(l) && l.tooth > 0.0),
    ("screw", "nut_loose", "nut_play_at_full_m", Loosens::Play, |l| l.end == LooseEnd::Screw),
    ("screw", "bearing_play", "bearing_play_at_full_m", Loosens::Play, |l| l.end == LooseEnd::Screw),
    ("clamp", "slip", "belt_clamp_share_at_full", Loosens::Tension, |l| l.end == LooseEnd::Clamp),
    // The plate that holds both ends of the belt slides on the carriage as far as its screws let it.
    ("clamp", "plate_loose", "clamp_plate_play_at_full_m", Loosens::Plate, |l| l.end == LooseEnd::Pulley),
    // A stretch of belt without teeth: only while it lies on the pulley (`disturb::Element::Gate`).
    ("belt", "bald_spot", "bald_spot_torque_share_at_full", Loosens::Torque, |l| l.end == LooseEnd::Pulley),
    ("web", "slip", "web_friction_at_full", Loosens::Web, |l| l.end == LooseEnd::Web),
    ("joint", "pin_wear", "pin_clearance_at_full_m", Loosens::Pin, |l| l.pin_lever.is_some()),
    ("telescope", "worn", "telescope_play_at_full_rad", Loosens::Play, |l| l.end == LooseEnd::Telescope),
    ("cardan", "worn", "cardan_play_at_full_rad", Loosens::Play, |l| l.end == LooseEnd::Telescope),
    // The bolts that hold a link or an arm on its gearbox's flange.
    ("joint", "bolts_loose", "link_bolt_play_at_full_rad", Loosens::Play, |l| l.end == LooseEnd::Shaft && l.geared),
];

/// The kind of `LOOSE_KINDS` that is loose at one place only.
const GATED: &str = "bald_spot";

/// The connection is in a drive train, not at a belt's end or under a web.
fn on_a_shaft(l: &Loose) -> bool {
    !matches!(l.end, LooseEnd::Clamp | LooseEnd::Web)
}

/// The row of `LOOSE_KINDS` a part and kind name, and the selector where the part is one of a kind (`pulley.x`).
fn loose_kind<'a>(part: &'a str, kind: &str) -> Option<(usize, Option<&'a str>)> {
    let (base, selector) = part.split_once('.').map_or((part, None), |(base, one)| (base, Some(one)));
    LOOSE_KINDS.iter().position(|k| k.0 == base && k.1 == kind).map(|i| (i, selector))
}

/// The connections of `machine` (their places in `Machine::loose`) that row `row` of `LOOSE_KINDS` loosens: a drive's by its
/// motor's id where a selector is given, a clamp's by its belt section's (`belt.2`: `2`). A linear motor has no shaft.
fn loosened(machine: &dyn Machine, row: usize, selector: Option<&str>) -> Vec<usize> {
    let sections = machine.belt_sections();
    let sound = machine.loose();
    let named = |i: usize, of: usize, l: &Loose| match (selector, l.end) {
        (None, _) => true,
        (Some("side_b"), LooseEnd::Wheel) => sound[..i].iter().any(|(first, _)| *first == of),
        (Some(_), LooseEnd::Web) => false,
        (Some(s), LooseEnd::Clamp) => sections.get(of).is_some_and(|b| b.id.rsplit('.').next() == Some(s)),
        (Some(s), _) => machine.motors().get(of).is_some_and(|m| m.id == s),
    };
    let fits = |&(i, (of, l)): &(usize, &(usize, &Loose))| {
        LOOSE_KINDS[row].4(l) && named(i, *of, l) && !(on_a_shaft(l) && machine.motor_linear(*of))
    };
    sound.iter().enumerate().filter(fits).map(|(i, _)| i).collect()
}

/// The effect switches under which a drive train, a belt or a web is elastic, one of which each machine has: a connection
/// slips when what it carries has wound up to its limit, which nothing in a rigid model does.
const ELASTIC: [&str; 4] = ["belt_stretch", "joint_elasticity", "cable_stretch", "web_stretch"];

/// The faults every machine's drives can have, from its motors: part `motor.<id>`, with the kinds of `Drive::faults`. They are
/// the controller's, not the machine's (`Controller::set_drive_fault`): `magnet_loss`, `current_limit`, `encoder_offset`.
///
/// And the supply the drives share, in two parts: `supply` (`mains_sag`, `outage`) and `dc_link` (`capacitor_ageing`,
/// `resistor_open`, which need the DC link simulated, `effects.dc_link`).
pub fn drive_parts(machine: &dyn Machine) -> Vec<FaultPart> {
    let names = |kinds: &[(&'static str, Option<&str>)]| kinds.iter().map(|(kind, _)| *kind).collect();
    let mut parts: Vec<FaultPart> = machine
        .motors()
        .iter()
        .enumerate()
        .map(|(k, m)| {
            let mut kinds: Vec<&'static str> = names(DRIVE_KINDS);
            kinds.retain(|kind| !(*kind == "eccentric_load" && machine.motor_linear(k)));
            FaultPart { id: format!("motor.{}", m.id), kinds, needs: None }
        })
        .collect();
    for (kinds, needs) in [(&OVERLOAD_KINDS[..], "drive_overload"), (&WARM_KINDS[..], "winding_heating")] {
        let of = |m: &sim_core::MotorInfo| FaultPart {
            id: format!("motor.{}", m.id),
            kinds: names(kinds),
            needs: Some(needs),
        };
        parts.extend(machine.motors().iter().map(of));
    }
    for (place, _) in crate::switches::places(machine) {
        let [reference, limit] = crate::switches::PARTS;
        parts.push(FaultPart { id: format!("{reference}.{place}"), kinds: names(&SWITCH_KINDS), needs: None });
        parts.push(FaultPart { id: format!("{limit}.{place}"), kinds: names(&SWITCH_KINDS), needs: None });
    }
    parts.push(FaultPart { id: "supply".into(), kinds: names(&SUPPLY_KINDS), needs: None });
    parts.push(FaultPart { id: "supply".into(), kinds: names(&RECTIFIER_KINDS), needs: Some("dc_link") });
    parts.push(FaultPart { id: "supply".into(), kinds: names(&FEEDBACK_KINDS), needs: Some("regenerative_supply") });
    parts.push(FaultPart { id: "dc_link".into(), kinds: names(&LINK_KINDS), needs: Some("dc_link") });
    let heating = Some("braking_resistor_heating");
    parts.push(FaultPart { id: "dc_link".into(), kinds: names(&RESISTOR_KINDS), needs: heating });
    parts.push(FaultPart { id: "brake".into(), kinds: names(&BRAKE_KINDS), needs: Some("holding_brake") });
    parts.push(FaultPart { id: "load_encoder".into(), kinds: names(&SCALE_KINDS), needs: Some("load_encoder") });
    parts.push(FaultPart { id: "fieldbus".into(), kinds: names(&BUS_KINDS), needs: None });
    parts.push(FaultPart { id: "payload".into(), kinds: names(&PAYLOAD_KINDS), needs: Some("payload") });
    let gripper = names(&crate::letting_go::GRIPPER_KINDS);
    parts.push(FaultPart { id: "gripper".into(), kinds: gripper, needs: Some("payload") });
    parts.push(FaultPart { id: "ambient".into(), kinds: names(&AMBIENT_KINDS), needs: Some("thermal_feedback") });
    parts.push(FaultPart { id: "process".into(), kinds: names(&PROCESS_KINDS), needs: Some("process_force") });
    parts.push(FaultPart { id: "cooling".into(), kinds: names(&COOLING_KINDS), needs: Some("part_heating") });
    // The wear of the parts whose values a rule finds in the config (`wear.toml`), the disturbances (`disturb.toml`) and the belt's
    // build errors; a machine with none of the values refuses them. A part of both files, or of the drives too, is one part.
    let ruled = crate::wear::parts().into_iter();
    let disturbed = crate::disturb::rules().iter().map(|r| (r.part.as_str(), vec![r.kind.as_str()]));
    for (id, kinds) in ruled.chain(disturbed).chain([("belt", names(&BELT_KINDS))]) {
        match parts.iter_mut().find(|p| p.id == id) {
            Some(part) => part.kinds.extend(kinds),
            None => parts.push(FaultPart { id: id.into(), kinds, needs: None }),
        }
    }
    parts.extend(STAND_PARTS.iter().zip(STAND_KINDS).map(|(id, kind)| FaultPart {
        id: (*id).into(),
        kinds: vec![kind],
        needs: None,
    }));
    // What can come loose in it, beside the other kinds of the part.
    for (row, (id, kind, ..)) in LOOSE_KINDS.iter().enumerate() {
        if !loosened(machine, row, None).is_empty() {
            match parts.iter_mut().find(|p| p.id == *id) {
                Some(p) => p.kinds.push(kind),
                None => parts.push(FaultPart { id: (*id).into(), kinds: vec![kind], needs: None }),
            }
        }
    }
    parts
}

/// The config's faults as an assignment (`fault = [...]`) that `set_config_text` takes back, empty where there are none.
pub fn faults_assignment(cfg: &Config) -> String {
    cfg.array("fault")
        .ok()
        .filter(|faults| !faults.is_empty())
        .map_or(String::new(), |faults| format!("fault = {}", toml::Value::Array(faults.clone())))
}

/// The kinds a drive takes and the law each reads (`faults.toml`), if it has one.
const DRIVE_KINDS: &[(&str, Option<&str>)] = &[
    ("magnet_loss", Some("magnet_loss_at_full")),
    ("current_limit", Some("current_limit_at_full")),
    ("encoder_offset", Some("encoder_offset_at_full_rad")),
    ("amplifier_dead_band", Some("dead_band_at_full")),
    // A dropout is a freeze with an intermittent `pattern`.
    ("encoder_freeze", None),
    ("encoder_noise", Some("encoder_noise_at_full_rad")),
    ("encoder_eccentricity", Some("encoder_eccentricity_at_full_rad")),
    // A torque once per revolution of the motor shaft on the load (`Sim::disturbance`); a rotary motor's only.
    ("eccentric_load", Some("eccentric_load_at_full")),
    // A phase of a stepper's winding (what steps it then misses is what torque it has left, `Stepper::control`) or of an
    // induction motor's (single-phasing, `Induction::reframe`).
    ("phase_open", None),
    // A servo's phase open or weak, at the torque's level: its torque falls with the electrical angle (`Drive::phase_share`).
    ("phase_lost", Some("phase_lost_at_full")),
    // A servo's commutation off by an angle: the cosine of it is left of the torque.
    ("commutation_offset", Some("commutation_offset_at_full_rad")),
    ("loop_gain_low", Some("loop_gain_left_at_full")),
    ("winding_resistance_up", Some("winding_resistance_up_at_full")),
    ("resolver_mismatch", Some("resolver_mismatch_at_full_rad")),
    ("encoder_resolution_loss", Some("encoder_step_at_full_rad")),
    // Inside the motor and its drive (`motor_faults`).
    ("turn_short", Some("turns_shorted_at_full")),
    ("ground_short", None),
    ("rotor_bar_broken", Some("rotor_bar_resistance_at_full")),
    ("phases_swapped", None),
    ("transistor_open", Some("transistor_open_at_full")),
    ("drive_fan_stopped", Some("drive_sink_resistance_added")),
    ("loop_gain_high", Some("loop_gain_up_at_full")),
    ("current_gain_low", Some("current_gain_left_at_full")),
    ("current_gain_high", Some("current_gain_up_at_full")),
    ("gate_glitch", Some("gate_glitch_at_full_s")),
    ("current_offset", Some("current_offset_at_full")),
    ("current_gain", Some("current_sensor_gain_at_full")),
    ("hall_steps", None),
    ("hall_stuck", None),
    // The drive's clock against the controller's, whose setpoints it takes.
    ("sync_lost", Some("clock_drift_at_full")),
];
/// Those that need an effect to show in: a second part of the same name each.
const OVERLOAD_KINDS: [(&str, Option<&str>); 1] = [("overload_early", Some("overload_room_left_at_full"))];
const WARM_KINDS: [(&str, Option<&str>); 2] = [
    ("temperature_sensor_high", Some("temperature_sensor_off_at_full_k")),
    ("temperature_sensor_low", Some("temperature_sensor_off_at_full_k")),
];
/// The drive kinds that only a servo's model has a place for (its magnets' torque).
const SERVO_KINDS: [&str; 6] =
    ["magnet_loss", "phase_lost", "commutation_offset", "transistor_open", "hall_steps", "hall_stuck"];
/// Those of one phase of a servo, which need to know where it lies (`motor.pole_pairs`).
const PHASE_KINDS: [&str; 7] =
    ["transistor_open", "turn_short", "phases_swapped", "hall_steps", "hall_stuck", "current_offset", "current_gain"];
/// Those of a velocity loop and of the reading it follows, which an open-loop drive (a stepper, V/f) does not have, and those of a current
/// loop, which V/f does not have.
const SPEED_LOOP_KINDS: [&str; 4] = ["loop_gain_low", "loop_gain_high", "resolver_mismatch", "encoder_resolution_loss"];
const CURRENT_LOOP_KINDS: [&str; 4] = ["current_gain_low", "current_gain_high", "current_offset", "current_gain"];
/// Build errors of the belts: a tooth too few or too many in the loop, a tensioner that does not follow the frame's growth. Each changes
/// the pretension by the belt's stiffness times a strain (`belt_strain`).
const BELT_KINDS: [(&str, Option<&str>); 3] = [("tooth_short", None), ("tooth_long", None), ("tensioner_stuck", None)];
/// The payload the plant carries is not the one the controller believes it does: heavier (or lighter), or gone.
const PAYLOAD_KINDS: [(&str, Option<&str>); 5] = [
    ("mass_error", Some("payload_mass_at_full")),
    ("drop", None),
    ("cog_shift", Some("cog_shift_at_full")),
    ("stuck", None),
    ("slips", Some("pad_friction_left_at_full")),
];
/// The air round the machine is warmer than the config says (a cabinet whose fan failed, a hot summer).
/// Or colder: the grease is thick (a start in an unheated hall).
const AMBIENT_KINDS: [(&str, Option<&str>); 2] =
    [("rise", Some("ambient_rise_at_full_k")), ("drop", Some("ambient_drop_at_full_k"))];
/// The force the process puts on the tool (pressing, cutting, a jam) is more than the controller's feedforward counts on.
const PROCESS_KINDS: [(&str, Option<&str>); 1] = [("force_spike", Some("process_force_at_full"))];
/// One row of `fault_table`: a part and kind, and whether a fault of it at severity 1 is taken on the config or refused (with
/// `error-fault-needs-effect` naming the switch, `error-fault-needs-value` naming the keys, `error-fault-not-modelled`).
#[derive(Debug, Clone, PartialEq)]
pub struct FaultRow {
    pub part: String,
    pub kind: String,
    /// `None`: the config takes it. Else the refusal's message key and its detail.
    pub refused: Option<(&'static str, String)>,
}

/// Every part and kind the machine takes (its own `fault_parts` and the drive side's), each tried on `cfg` at severity 1: what
/// `sim-cli faults` writes and the Python and MCP front ends list. An error of the config itself comes back as it is.
pub fn fault_table(entry: &sim_core::MachineEntry, cfg: &Config) -> Result<Vec<FaultRow>, ConfigError> {
    let sim = crate::Sim::new(entry, cfg)?;
    let mut parts = sim.machine.fault_parts();
    parts.extend(drive_parts(sim.machine.as_ref()));
    let mut rows = Vec::new();
    for part in &parts {
        for kind in &part.kinds {
            let mut with = cfg.clone();
            let text = format!(r#"fault = [{{ part = "{}", kind = "{kind}", severity = 1.0 }}]"#, part.id);
            let refused = crate::set_config_text(entry, &mut with, &text)
                .and_then(|()| crate::Sim::new(entry, &with).map(drop))
                .err()
                .map(|e| (e.key(), e.detail().to_string()));
            rows.push(FaultRow { part: part.id.clone(), kind: kind.to_string(), refused });
        }
    }
    Ok(rows)
}

/// Kinds of failure where a part breaks off: on a machine without a model of itself broken that way they are refused with their own
/// message (`error-fault-not-modelled`), not as an unknown kind. Which machines have one: `Machine::fault_parts`
/// (`docs/development/fault-implementation-plan.md`, Phase 5).
pub(crate) const BREAKS: [&str; 5] = ["rod_break", "arm_break", "link_break", "arm_fall", "bar_break"];

/// What is wrong with where the machine stands (`base::Standing`), on every machine: it is not level, or its frame has grown warm.
pub(crate) const STAND_KINDS: [&str; 2] = ["not_level", "warmed"];
const STAND_PARTS: [&str; 2] = ["base", "frame"];

/// Whether `cfg` lists a fault of kind `kind` with a severity above 0, for a machine whose broken state needs states of its own.
pub fn asked_for(cfg: &Config, kind: &str) -> bool {
    let severity = |f: &Value| match f.get("severity") {
        None => 1.0,
        Some(v) => v.as_float().or_else(|| v.as_integer().map(|n| n as f64)).unwrap_or(0.0),
    };
    cfg.array("fault")
        .is_ok_and(|all| all.iter().any(|f| f.get("kind").and_then(Value::as_str) == Some(kind) && severity(f) > 0.0))
}

/// Fouled cooling paths (dust on the fins, a fan that turns slower): the thermal resistance of every part that warms is higher.
const COOLING_KINDS: [(&str, Option<&str>); 1] = [("fouling", Some("cooling_resistance_at_full"))];
const SCALE_KINDS: [(&str, Option<&str>); 1] = [("offset", Some("load_encoder_offset_at_full"))];
const BUS_KINDS: [(&str, Option<&str>); 4] = [
    ("frame_loss", Some("frame_loss_at_full")),
    ("latency", Some("latency_cycles_at_full")),
    ("plc_slow", Some("plc_slow_cycles_at_full")),
    ("clock_drift", Some("clock_drift_at_full")),
];
/// The size of `moved` goes by the switch's unit (`switches::full`).
const SWITCH_KINDS: [(&str, Option<&str>); 3] = [("moved", None), ("stuck", None), ("lost", None)];
const SUPPLY_KINDS: [(&str, Option<&str>); 3] =
    [("mains_sag", Some("mains_sag_at_full")), ("outage", None), ("mains_high", Some("mains_high_at_full"))];
const RECTIFIER_KINDS: [(&str, Option<&str>); 1] = [("phase_loss", None)];
const FEEDBACK_KINDS: [(&str, Option<&str>); 1] = [("regen_failed", None)];
/// A brake that stays open never holds; one that stays shut drags on the shaft with the drives on.
/// One whose coil or relay is slow holds and lets go late.
const BRAKE_KINDS: [(&str, Option<&str>); 4] = [
    ("stuck_open", None),
    ("stuck_closed", None),
    ("engages_late", Some("brake_late_at_full_s")),
    ("releases_late", Some("brake_late_at_full_s")),
];
const LINK_KINDS: [(&str, Option<&str>); 3] = [
    ("capacitor_ageing", Some("capacitance_left_at_full")),
    ("resistor_open", None),
    ("resistor_undersized", Some("resistor_size_left_at_full")),
];
const RESISTOR_KINDS: [(&str, Option<&str>); 1] = [("resistor_fouled", Some("resistor_cooling_left_at_full"))];

/// Whether `part` is one of the controller's (`drive_parts`), not the machine's.
pub fn is_controller_part(machine: &dyn Machine, part: &str) -> bool {
    matches!(
        part,
        "supply"
            | "dc_link"
            | "brake"
            | "load_encoder"
            | "fieldbus"
            | "payload"
            | "gripper"
            | "ambient"
            | "process"
            | "cooling"
    ) || part.starts_with("load_encoder.")
        || crate::switches::PARTS.iter().any(|p| part.strip_prefix(p).is_some_and(|rest| rest.starts_with('.')))
        || drive_of(machine, part).is_some()
}

/// The drive of a part `motor.<id>` of `machine`, as the index of its motor.
pub fn drive_of(machine: &dyn Machine, part: &str) -> Option<usize> {
    let id = part.strip_prefix("motor.")?;
    machine.motors().iter().position(|m| m.id == id)
}

/// How a fault's severity runs over time once it has begun.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Pattern {
    /// Holds its severity.
    Steady,
    /// On for `duty` of each `period_s` (from the fault's start), off for the rest: a loose connector, a belt that
    /// skips now and then.
    Intermittent { period_s: f64, duty: f64 },
}

/// One `[[fault]]` entry.
#[derive(Debug, Clone, PartialEq)]
pub struct Fault {
    pub part: String,
    pub kind: String,
    /// The severity it reaches, 0 to 1.
    pub severity: f64,
    /// When it begins, s: of the simulation's clock (the cycle analyses do not restart it).
    pub start_s: f64,
    /// How long the severity takes to grow from 0 to its value, s; 0 is a step.
    pub ramp_s: f64,
    pub pattern: Pattern,
    /// The part's law at severity 1 where the controller's drives take the fault (`drive_parts`: share of flux lost, share
    /// of the limit left, rad); 0 where the machine does.
    pub full: f64,
    /// Injected into a running simulation (`Sim::inject`, the entry's `injected = true`): replaces the injected fault of its
    /// part and kind that started before it, from its start (`Injection::severity_at`). Faults of the config and the slider
    /// layer instead.
    pub injected: bool,
}

impl Fault {
    /// The severity at time `t` (s).
    pub fn severity_at(&self, t: f64) -> f64 {
        let age = t - self.start_s;
        if age < 0.0 {
            return 0.0;
        }
        let grown = if self.ramp_s > 0.0 { (age / self.ramp_s).min(1.0) } else { 1.0 };
        let on = match self.pattern {
            Pattern::Steady => true,
            Pattern::Intermittent { period_s, duty } => age % period_s < duty * period_s,
        };
        if on { self.severity * grown } else { 0.0 }
    }
}

/// One line of the fault report (`Sim::fault_report`): a fault of the config or injected at run time, what it is doing now
/// and whether a drive's monitoring has caught it.
#[derive(Debug, Clone, PartialEq)]
pub struct FaultLine {
    pub part: String,
    pub kind: String,
    /// Injected into the running simulation (`Fault::injected`), not one of the config's own.
    pub injected: bool,
    /// The severity the machine has now (0 before the fault begins, and between the bursts of an intermittent one).
    pub severity: f64,
    pub start_s: f64,
    /// The run got to `start_s`.
    pub begun: bool,
    /// The first trip of a drive's monitoring (effects.drive_monitoring), if it came after the fault began, and how long
    /// after (s). With several faults begun before it, every one of them carries it: the monitor cannot say which it saw.
    pub detected: Option<(crate::fault::Fault, f64)>,
}

/// The faults of a config, and which severity each has been given the machine.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Injection {
    pub faults: Vec<Fault>,
    /// `fault_options.controller_knows`: the controller plans with the faulted machine, as a controller that has been
    /// told. Off (the default), it plans with a healthy one.
    pub controller_knows: bool,
    /// The severity each fault has at the machine now (what `set_fault` was last given).
    pub applied: Vec<f64>,
    /// The periodic and position-dependent disturbances of the faults (`disturb`), each with its fault's index.
    pub elements: Vec<(usize, crate::disturb::Element)>,
    /// The law `belt_side_load_at_full`: a pulley bearing's side load over its radial one at severity 1 (`side_load_factor`).
    pub side_load: f64,
    /// The law `ratcheting_torque_riding`: what a strain wave gear's teeth pass while they ride over each other.
    pub riding: f64,
}

/// Whether the machine's config takes a switch, on or off.
fn has_switch(cfg: &Config, switch: &str) -> bool {
    cfg.bool(switch).is_ok() || crate::analysis::RATINGS_BEYOND_DEFAULT.contains(&switch)
}

/// The strain a build error puts on the belts, and the change of the pretension that makes, N: a tooth too few or too many over the
/// loop's length (`belt_loop_per_travel` times the longest linear travel), or the growth the tensioner did not follow. A belt that
/// is too long keeps a twentieth of its pretension: it hangs, it does not push.
fn belt_change(cfg: &Config, machine: &dyn Machine, kind: &str) -> Result<f64, ConfigError> {
    let lacks = |key: &str| ConfigError::Part("error-fault-needs-value", key.to_string());
    let ea = cfg.f64("belt.stiffness_ea_n").map_err(|_| lacks("belt.stiffness_ea_n"))?;
    let pretension = cfg.f64("belt.pretension_n").map_err(|_| lacks("belt.pretension_n"))?;
    if !["belt_stretch", "belt_slack", "belt_damping"].iter().any(|e| cfg.bool(&format!("effects.{e}")) == Ok(true)) {
        return Err(ConfigError::Part("error-fault-needs-effect", "effects.belt_stretch".into()));
    }
    if kind == "tensioner_stuck" {
        return Ok(ea * law(cfg, "tensioner_stuck_strain")?);
    }
    let pitch = cfg.f64("belt.tooth_pitch_m").map_err(|_| lacks("belt.tooth_pitch_m"))?;
    let travels = machine.axes().iter().filter(|a| a.unit == "m").map(|a| a.max - a.min);
    let length = law(cfg, "belt_loop_per_travel")? * travels.fold(0.0, f64::max);
    if !(length > 0.0) {
        return Err(lacks("belt.tooth_pitch_m"));
    }
    let change = ea * pitch / length;
    Ok(if kind == "tooth_short" { change } else { -change.min(0.95 * pretension) })
}

/// A fault as it is written on a command line, in a PLC variable or a Python call: `PART:KIND[:SEVERITY[:START_S]]`, severity 1
/// and the start (the time now, for a running simulation; 0 in a config) where left out. The one grammar of every front end.
#[derive(Debug, Clone, PartialEq)]
pub struct Spec {
    pub part: String,
    pub kind: String,
    pub severity: f64,
    pub start_s: Option<f64>,
}

impl Spec {
    /// The spec in `text`, or `None` where it is not one: names of letters, digits and `._-`, finite numbers, at most four words.
    pub fn parse(text: &str) -> Option<Self> {
        let words: Vec<&str> = text.split(':').collect();
        let name = |s: &str| !s.is_empty() && s.chars().all(|c| c.is_ascii_alphanumeric() || "._-".contains(c));
        let number = |s: &str| s.parse::<f64>().ok().filter(|v| v.is_finite());
        let (part, kind) = (words.first().copied()?, words.get(1).copied()?);
        if words.len() > 4 || !name(part) || !name(kind) {
            return None;
        }
        let severity = words.get(2).map_or(Some(1.0), |s| number(s))?;
        let start_s = words.get(3).map(|s| number(s)).map_or(Some(None), |v| v.map(Some))?;
        Some(Self { part: part.into(), kind: kind.into(), severity, start_s })
    }
}

impl Injection {
    /// The severity of fault `i` at time `t`: its own (`Fault::severity_at`), unless it was injected and another injected fault
    /// of the same part and kind with a later start (at the same start: later in the list) has begun, which replaces it from
    /// its start (so that an injected severity 0 clears an injected fault, and a new one does not add to the old; one injected
    /// to start earlier does not cancel one still to come). Faults of the config and the slider are left to layer.
    pub fn severity_at(&self, i: usize, t: f64) -> f64 {
        let f = &self.faults[i];
        let replaced = f.injected
            && self.faults.iter().enumerate().any(|(j, l)| {
                l.injected && l.part == f.part && l.kind == f.kind && t >= l.start_s && (l.start_s, j) > (f.start_s, i)
            });
        if replaced { 0.0 } else { f.severity_at(t) }
    }

    /// The faults of `cfg`: none where it has no `fault` key. Each is checked against `machine`: its part, its kind
    /// for that part, and the effect switch the model of that failure needs (`cfg`'s `effects.<name>`). `build` gives another machine of
    /// `cfg`, to work a disturbance out on.
    pub fn from_config(
        cfg: &Config,
        machine: &dyn Machine,
        build: impl Fn() -> Result<Box<dyn Machine>, ConfigError>,
    ) -> Result<Self, ConfigError> {
        let controller_knows = match cfg.get("fault_options.controller_knows") {
            Ok(v) => v.as_bool().ok_or_else(|| ConfigError::Type("fault_options.controller_knows".into()))?,
            Err(_) => false,
        };
        let no_entries = Vec::new();
        let entries = match cfg.array("fault") {
            Ok(entries) => entries,
            Err(_) if cfg.get("fault").is_ok() => return Err(ConfigError::Type("fault".into())),
            Err(_) => &no_entries,
        };
        let machine_parts = machine.fault_parts();
        let mut parts = machine_parts.clone();
        parts.extend(drive_parts(machine));
        let mut faults = Vec::with_capacity(entries.len());
        let mut elements = Vec::new();
        for (i, entry) in entries.iter().enumerate() {
            let at = |key: &str| format!("fault[{i}].{key}");
            let text = |key: &str| -> Result<String, ConfigError> {
                entry
                    .get(key)
                    .ok_or_else(|| ConfigError::Missing(at(key)))?
                    .as_str()
                    .map(str::to_owned)
                    .ok_or_else(|| ConfigError::Type(at(key)))
            };
            let number = |key: &str, default: Option<f64>| -> Result<f64, ConfigError> {
                match entry.get(key) {
                    None => default.ok_or_else(|| ConfigError::Missing(at(key))),
                    Some(Value::Float(f)) => Ok(*f),
                    Some(Value::Integer(n)) => Ok(*n as f64),
                    Some(_) => Err(ConfigError::Type(at(key))),
                }
            };
            let (part, kind) = (text("part")?, text("kind")?);
            let severity = number("severity", Some(1.0))?;
            let (start_s, ramp_s) = (number("start_s", Some(0.0))?, number("ramp_s", Some(0.0))?);
            let injected = match entry.get("injected") {
                None => false,
                Some(v) => v.as_bool().ok_or_else(|| ConfigError::Type(at("injected")))?,
            };
            if !(0.0..=1.0).contains(&severity) {
                return Err(ConfigError::Invalid(at("severity")));
            }
            if !(start_s.is_finite() && start_s >= 0.0) {
                return Err(ConfigError::Invalid(at("start_s")));
            }
            if !(ramp_s.is_finite() && ramp_s >= 0.0) {
                return Err(ConfigError::Invalid(at("ramp_s")));
            }
            let pattern = match entry.get("pattern").map(|v| v.as_str()) {
                None | Some(Some("steady")) => Pattern::Steady,
                Some(Some("intermittent")) => {
                    let (period_s, duty) = (number("period_s", None)?, number("duty", Some(0.5))?);
                    if !(period_s.is_finite() && period_s > 0.0) {
                        return Err(ConfigError::Invalid(at("period_s")));
                    }
                    if !(duty > 0.0 && duty <= 1.0) {
                        return Err(ConfigError::Invalid(at("duty")));
                    }
                    Pattern::Intermittent { period_s, duty }
                }
                Some(_) => return Err(ConfigError::Invalid(at("pattern"))),
            };
            // What has broken off does not come back.
            if BREAKS.contains(&kind.as_str()) && matches!(pattern, Pattern::Intermittent { .. }) {
                return Err(ConfigError::Invalid(at("pattern")));
            }
            // Wear and failures of the parts whose values a rule finds in the config (`wear.toml`), unless the machine has a part
            // of that name and kind itself (a belt section `belt.1`): refused where the config has no value for it, or where
            // the effect that makes the model read it is off.
            let machine_owns = machine_parts.iter().any(|p| p.id == part && p.kinds.contains(&kind.as_str()));
            if !machine_owns && let Some((rule, selector)) = crate::wear::resolve(&part, &kind) {
                // Of the switches the rule names those this machine has: without one it has no such part.
                let switches: Vec<String> =
                    rule.needs_any.iter().map(|e| format!("effects.{e}")).filter(|e| has_switch(cfg, e)).collect();
                if !rule.effect_on(cfg) && !switches.is_empty() {
                    return Err(ConfigError::Part("error-fault-needs-effect", switches.join(" / ")));
                }
                if !rule.effect_on(cfg) || !rule.active(cfg, selector) {
                    let keys: Vec<String> = rule.groups().iter().flat_map(|g| g.keys.clone()).collect();
                    return Err(ConfigError::Part("error-fault-needs-value", keys.join(", ")));
                }
                // A coupling (ratio 1) is no gearbox.
                if kind == "wrong_ratio" {
                    let ratios = |k: &String| cfg.f64(k).map(|v| vec![v]).or_else(|_| cfg.f64s(k)).unwrap_or_default();
                    let keys = rule.keys_for(cfg, selector);
                    if keys.iter().flat_map(ratios).all(|v| v == 1.0) {
                        return Err(ConfigError::Part("error-fault-needs-value", keys.join(", ")));
                    }
                }
                // A stepper's field stands with its rotor: another gearbox under it would tear it out of step where the motor is
                // put elsewhere.
                if kind == "wrong_ratio" && cfg.get("motor.kind").ok().and_then(|v| v.as_str()) == Some("stepper") {
                    return Err(ConfigError::Part("error-fault-not-this-motor", format!("{part}: {kind}")));
                }
                faults.push(Fault {
                    part,
                    kind,
                    severity,
                    start_s,
                    ramp_s,
                    pattern,
                    full: law(cfg, &rule.law)?,
                    injected,
                });
                continue;
            }
            // A disturbance once per revolution or at one place (`disturb.toml`), its place the entry's `position_m`.
            let place = entry.get("position_m").map(|_| number("position_m", None)).transpose()?;
            if place.is_some_and(|x| !x.is_finite()) {
                return Err(ConfigError::Invalid(at("position_m")));
            }
            let found = if machine_owns || crate::disturb::resolve(&part, &kind).is_none() {
                None
            } else {
                // On a machine of its own: an arm keeps its last inverse solution, and the plant has to start as the healthy one.
                crate::disturb::elements(cfg, build()?.as_ref(), &part, &kind, place).map_err(|e| match e {
                    ConfigError::Invalid(_) => ConfigError::Invalid(at("position_m")),
                    other => other,
                })?
            };
            if let Some(found) = found {
                elements.extend(found.into_iter().map(|e| (faults.len(), e)));
                // (Its size is in the elements.)
                faults.push(Fault { part, kind, severity, start_s, ramp_s, pattern, full: 0.0, injected });
                continue;
            }
            // (`position_m` says where along an axis: nothing else has a place.)
            if place.is_some() && !(part.split('.').next() == Some("belt") && kind == GATED) {
                return Err(ConfigError::Invalid(at("position_m")));
            }
            if part == "belt" && !machine_owns && BELT_KINDS.iter().any(|(k, _)| *k == kind) {
                let full = belt_change(cfg, machine, &kind)?;
                faults.push(Fault { part, kind, severity, start_s, ramp_s, pattern, full, injected });
                continue;
            }
            // Something loose: the machine has to have such a connection, and its elastic model on for it to slip or rattle.
            if !machine_owns && let Some((row, selector)) = loose_kind(&part, &kind) {
                if loosened(machine, row, selector).is_empty() {
                    let rigid = |e: &&&str| cfg.bool(&format!("effects.{e}")) == Ok(false);
                    return Err(match ELASTIC.iter().find(rigid).filter(|_| machine.loose().is_empty()) {
                        Some(e) => ConfigError::Part("error-fault-needs-effect", format!("effects.{e}")),
                        None => ConfigError::Part("error-fault-not-modelled", format!("{part}: {kind}")),
                    });
                }
                let (_, _, law_name, loosens, _) = LOOSE_KINDS[row];
                let mut full = law(cfg, law_name)?;
                if loosens == Loosens::Plate {
                    let radius = "geometry.pulley_radius_m";
                    let lacks = |_| ConfigError::Part("error-fault-needs-value", radius.into());
                    full /= cfg.positive(radius).map_err(lacks)?;
                }
                if kind == GATED {
                    let of: Vec<usize> =
                        loosened(machine, row, selector).iter().map(|&i| machine.loose()[i].0).collect();
                    let other = build()?;
                    for k in of {
                        let gate = crate::disturb::gate(cfg, other.as_ref(), k, place, "bald_spot_width_m");
                        let gate = gate.map_err(|e| match e {
                            ConfigError::Invalid(_) => ConfigError::Invalid(at("position_m")),
                            other => other,
                        })?;
                        elements.extend(gate.map(|g| (faults.len(), g)));
                    }
                }
                if loosens == Loosens::Tension {
                    full *= cfg.f64("belt.pretension_n")?;
                    if full == 0.0 {
                        return Err(ConfigError::Part("error-fault-needs-value", "belt.pretension_n".into()));
                    }
                }
                faults.push(Fault { part, kind, severity, start_s, ramp_s, pattern, full, injected });
                continue;
            }
            // A part may be listed more than once, its kinds needing different effects.
            let has = |p: &&FaultPart| p.id == part && p.kinds.contains(&kind.as_str());
            let Some(listed) = parts.iter().find(has).or_else(|| parts.iter().find(|p| p.id == part)) else {
                let mut all: Vec<&str> = parts.iter().map(|p| p.id.as_str()).collect();
                all.dedup();
                return Err(ConfigError::Part("error-fault-unknown-part", format!("{part} ({})", all.join(", "))));
            };
            if !has(&listed) {
                let key = if BREAKS.contains(&kind.as_str()) {
                    "error-fault-not-modelled"
                } else {
                    "error-fault-unknown-kind"
                };
                let kinds = parts.iter().filter(|p| p.id == part).flat_map(|p| &p.kinds).copied();
                let kinds: Vec<&str> = kinds.collect();
                return Err(ConfigError::Part(key, format!("{part}: {kind} ({})", kinds.join(", "))));
            }
            // A controller told of a broken machine would have to plan with one that no longer reaches its poses. (A crack breaks
            // through under load.)
            if controller_knows && (BREAKS.contains(&kind.as_str()) || kind == "crack") {
                return Err(ConfigError::Part("error-fault-cannot-plan", format!("{part}: {kind}")));
            }
            if let Some(needs) = listed.needs {
                let switch = if needs.contains('.') { needs.to_string() } else { format!("effects.{needs}") };
                if cfg.bool(&switch) != Ok(true) {
                    let has = has_switch(cfg, &switch);
                    let key = if has { "error-fault-needs-effect" } else { "error-fault-needs-value" };
                    return Err(ConfigError::Part(key, switch));
                }
            }
            // A stepper's and an induction motor's models have no magnet flux to lose: refused, not silently without effect.
            // (A closed-loop stepper commutates, so it can do that wrong.)
            let closed_stepper = crate::analysis::closed_loop_stepper(cfg);
            let motor_kind = cfg.get("motor.kind").ok().and_then(|v| v.as_str().map(str::to_owned));
            if SERVO_KINDS.contains(&kind.as_str())
                && !(closed_stepper && kind == "commutation_offset")
                && drive_of(machine, &part).is_some()
                && motor_kind.as_deref().is_some_and(|k| k != "servo")
            {
                return Err(ConfigError::Part("error-fault-not-this-motor", format!("{part}: {kind}")));
            }
            // (Nor has an open-loop stepper; a closed-loop one has both loops.)
            let voltage = motor_kind.as_deref() == Some("induction")
                && cfg.get("drive.induction_control").ok().and_then(|v| v.as_str()) == Some("vf");
            let stepper = motor_kind.as_deref() == Some("stepper") && !closed_stepper;
            if drive_of(machine, &part).is_some()
                && ((SPEED_LOOP_KINDS.contains(&kind.as_str()) && (stepper || voltage))
                    || (CURRENT_LOOP_KINDS.contains(&kind.as_str()) && voltage)
                    || (kind == "rotor_bar_broken" && motor_kind.as_deref() != Some("induction")))
            {
                return Err(ConfigError::Part("error-fault-not-this-motor", format!("{part}: {kind}")));
            }
            if let Some(k) = drive_of(machine, &part) {
                let own = crate::catalog::motor_config(cfg, machine.motors()[k].id)?;
                let servo = !matches!(motor_kind.as_deref(), Some("stepper" | "induction"));
                let needed = [
                    (servo && PHASE_KINDS.contains(&kind.as_str()), "motor.pole_pairs"),
                    (kind.starts_with("temperature_sensor"), "drive.motor_temperature_trip_rise_k"),
                ];
                if let Some((_, key)) = needed.iter().find(|(asked, key)| *asked && own.positive(key).is_err()) {
                    return Err(ConfigError::Part("error-fault-needs-value", key.to_string()));
                }
            }
            // A servo's winding is one lumped current (no phases to open); a stepper's two phases and an induction motor's three
            // each have their model of it (`Stepper::control`, `Induction::reframe`).
            if kind == "phase_open"
                && drive_of(machine, &part).is_some()
                && !matches!(motor_kind.as_deref(), Some("stepper" | "induction"))
            {
                return Err(ConfigError::Part("error-fault-not-this-motor", format!("{part}: {kind}")));
            }
            // The centre of gravity is a value few machines have (`mass.payload_offset_m`): refused where there is none.
            if kind == "cog_shift" && cfg.f64s("mass.payload_offset_m").is_err() {
                return Err(ConfigError::Part("error-fault-needs-value", "mass.payload_offset_m".into()));
            }
            if ["payload", "gripper"].contains(&part.as_str())
                && let Some(key) = crate::letting_go::lacks(cfg, &kind)
            {
                return Err(ConfigError::Part("error-fault-needs-value", key));
            }
            // (By the part: a kind's name is only its part's, `payload` and `ambient` both have a `drop`.)
            let of = |tables: &[&[(&'static str, Option<&'static str>)]]| {
                tables.iter().flat_map(|t| t.iter()).find(|(k, _)| *k == kind).and_then(|(_, name)| *name)
            };
            let named = match part.as_str() {
                "supply" => of(&[&SUPPLY_KINDS]),
                "dc_link" => of(&[&LINK_KINDS, &RESISTOR_KINDS]),
                "brake" => of(&[&BRAKE_KINDS]),
                "load_encoder" => of(&[&SCALE_KINDS]),
                "fieldbus" => of(&[&BUS_KINDS]),
                "payload" => of(&[&PAYLOAD_KINDS]),
                "gripper" => of(&[&crate::letting_go::GRIPPER_KINDS]),
                "ambient" => of(&[&AMBIENT_KINDS]),
                "process" => of(&[&PROCESS_KINDS]),
                "cooling" => of(&[&COOLING_KINDS]),
                _ if drive_of(machine, &part).is_some() => of(&[DRIVE_KINDS, &OVERLOAD_KINDS, &WARM_KINDS]),
                _ => None,
            };
            let switch = crate::switches::PARTS.iter().any(|p| part.split('.').next() == Some(p));
            let full = match named {
                Some(name) => law(cfg, name)?,
                None if switch => crate::switches::full(cfg, machine, &part, &kind)?,
                None => 0.0,
            };
            faults.push(Fault { part, kind, severity, start_s, ramp_s, pattern, full, injected });
        }
        faults.extend(maintenance(cfg)?);
        let applied = vec![0.0; faults.len()];
        let side_load = law(cfg, "belt_side_load_at_full")?;
        let riding = law(cfg, "ratcheting_torque_riding")?;
        Ok(Self { faults, controller_knows, applied, elements, side_load, riding })
    }

    /// The factor the cooling's fouling puts on the thermal resistance of the parts that warm, from the severities now (1 healthy).
    pub fn cooling_factor(&self) -> f64 {
        self.faults
            .iter()
            .zip(&self.applied)
            .filter(|(f, _)| f.part == "cooling" && f.kind == "fouling")
            .map(|(f, &s)| 1.0 + s * (f.full - 1.0))
            .product()
    }

    /// A power outage is in force (`supply`, `outage`, from severity 0.5): the drives stay disabled while it lasts.
    pub fn outage(&self) -> bool {
        self.faults.iter().zip(&self.applied).any(|(f, &s)| f.part == "supply" && f.kind == "outage" && s >= 0.5)
    }

    /// What a brake fault makes of the brake's engagement (`brake`, from severity 0.5), whatever the controller commands.
    pub fn brake_override(&self) -> Option<bool> {
        self.faults.iter().zip(&self.applied).filter(|(f, s)| f.part == "brake" && **s >= 0.5).find_map(
            |(f, _)| match f.kind.as_str() {
                "stuck_open" => Some(false),
                "stuck_closed" => Some(true),
                _ => None,
            },
        )
    }

    /// Sets the limits and plays of `machine`'s connections (`Machine::loose`) as the faults have them now: the least limit
    /// and the sum of the plays where several act on one; sound ones without a fault. `peak` gives motor k's peak torque.
    /// A limit that falls in the run (`book`, not where a state is set again) lets go of what stands beyond it.
    /// `angle` is where the motors stand, for a connection that is loose at one place only (`disturb::Element::Gate`).
    pub fn loosen(&self, machine: &mut dyn Machine, book: bool, angle: &[f64], peak: impl Fn(usize) -> f64) {
        let mut now: Vec<(usize, f64, f64)> = machine.loose().iter().map(|(of, _)| (*of, f64::INFINITY, 0.0)).collect();
        let mut ride = vec![0.0; now.len()];
        let levers: Vec<f64> = machine.loose().iter().map(|(_, l)| l.pin_lever.unwrap_or(1.0)).collect();
        for (n, (f, &s)) in self.faults.iter().zip(&self.applied).enumerate().filter(|(_, (_, s))| **s > 0.0) {
            let Some((row, selector)) = loose_kind(&f.part, &f.kind) else { continue };
            for i in loosened(machine, row, selector) {
                let (of, limit, play) = &mut now[i];
                let off_it = |(fault, element): &(usize, crate::disturb::Element)| match *element {
                    crate::disturb::Element::Gate { motor, at, half } => {
                        *fault == n && motor == *of && (angle[motor] - at).abs() > half
                    }
                    _ => false,
                };
                if self.elements.iter().any(off_it) {
                    continue;
                }
                match LOOSE_KINDS[row].3 {
                    Loosens::Torque => *limit = limit.min(f.full * peak(*of) / s),
                    Loosens::Teeth => {
                        *limit = limit.min(f.full * peak(*of) / s);
                        ride[i] = self.riding;
                    }
                    Loosens::Tension => *limit = limit.min(f.full / s),
                    Loosens::Web => *limit = limit.min(std::f64::consts::PI * f.full / s),
                    Loosens::Play | Loosens::Plate => *play += 0.5 * f.full * s,
                    Loosens::Pin => *play += 0.5 * f.full * s / levers[i],
                }
            }
        }
        for ((l, (_, limit, play)), ride) in machine.loose_mut().into_iter().zip(now).zip(ride) {
            if book && limit < l.limit {
                l.fell_from = l.fell_from.max(l.limit);
            }
            (l.limit, l.half_play, l.ride) = (limit, play, ride);
        }
    }

    /// The places the load-side scale reads wrong now (`load_encoder`, `dirt`): the axis, the place's middle and length, and what is lost.
    pub fn scale_dirt(&self) -> Vec<(usize, [f64; 3])> {
        let lost = |(fault, element): &(usize, crate::disturb::Element)| match *element {
            crate::disturb::Element::Spot { axis, at, width, shape: crate::disturb::Shape::Reading, full, .. } => {
                Some((axis, [at, width, full * self.applied[*fault]])).filter(|(_, [.., lost])| *lost != 0.0)
            }
            _ => None,
        };
        self.elements.iter().filter_map(lost).collect()
    }

    /// Whether a connection is loose at one place only, so that `loosen` has to look every step.
    pub fn gated(&self) -> bool {
        let gate = |(fault, element): &(usize, crate::disturb::Element)| {
            matches!(element, crate::disturb::Element::Gate { .. }) && self.applied[*fault] > 0.0
        };
        self.elements.iter().any(gate)
    }

    /// The factor on the equivalent load of motor `k`'s pulley bearing where a pulley out of line or a belt on its flange pushes it
    /// sideways, by ISO 281 for a deep groove ball bearing: P = X Fr + Y Fa with X = 0.56 and Y = 1.99 where Fa / Fr is above
    /// e = 0.22 (the row of light axial loads, Fa / C0 = 0.014), Fr below it.
    pub fn side_load_factor(&self, k: usize) -> f64 {
        let sideways = |(fault, element): &&(usize, crate::disturb::Element)| {
            let kind = self.faults[*fault].kind.as_str();
            matches!(*element, crate::disturb::Element::Turn { motor, .. } if motor == k)
                && ((kind == "misaligned" && self.faults[*fault].part.starts_with("pulley")) || kind == "flange_rub")
        };
        let share = self.side_load * self.elements.iter().filter(sideways).map(|(i, _)| self.applied[*i]).sum::<f64>();
        if share > 0.22 { (0.56 + 1.99 * share).max(1.0) } else { 1.0 }
    }

    /// The payload is gone from the plant (`payload`, `drop`, from severity 0.5), whatever the controller thinks.
    pub fn dropped(&self) -> bool {
        self.faults.iter().zip(&self.applied).any(|(f, &s)| f.part == "payload" && f.kind == "drop" && s >= 0.5)
    }

    pub fn is_empty(&self) -> bool {
        self.faults.is_empty()
    }

    /// How many faults are in force now, and the greatest severity among them.
    pub fn active(&self) -> (usize, f64) {
        let count = self.applied.iter().filter(|&&s| s > 0.0).count();
        (count, self.applied.iter().fold(0.0, |m, &s| f64::max(m, s)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fault(start_s: f64, ramp_s: f64, pattern: Pattern) -> Fault {
        Fault { part: "p".into(), kind: "k".into(), severity: 0.8, start_s, ramp_s, pattern, full: 0.0, injected: true }
    }

    /// By hand: severity 0.8 starting at 2 s, growing over 4 s: 0 before 2 s, 0.8 * (1 / 4) = 0.2 at 3 s, 0.8 * (2 / 4)
    /// = 0.4 at 4 s, 0.8 from 6 s on.
    #[test]
    fn a_ramp_grows_linearly_from_its_start_to_its_severity() {
        let f = fault(2.0, 4.0, Pattern::Steady);
        let at = |t: f64| f.severity_at(t);
        assert_eq!(at(1.999), 0.0);
        assert!((at(3.0) - 0.2).abs() < 1e-12);
        assert!((at(4.0) - 0.4).abs() < 1e-12);
        assert!((at(6.0) - 0.8).abs() < 1e-12);
        assert!((at(100.0) - 0.8).abs() < 1e-12);
    }

    /// By hand: period 1 s, duty 0.25, starting at 1 s: on for 1.0 to 1.25 s, off to 2.0 s, on again 2.0 to 2.25 s.
    #[test]
    fn an_intermittent_fault_is_on_for_its_duty_of_each_period() {
        let f = fault(1.0, 0.0, Pattern::Intermittent { period_s: 1.0, duty: 0.25 });
        assert_eq!(f.severity_at(0.5), 0.0);
        assert_eq!(f.severity_at(1.1), 0.8);
        assert_eq!(f.severity_at(1.3), 0.0);
        assert_eq!(f.severity_at(2.1), 0.8);
        assert_eq!(f.severity_at(2.5), 0.0);
    }
    /// The one grammar of `--fault`, `command.fault` and the Python and app injections: severity 1 and no start where left out.
    #[test]
    fn a_fault_spec_reads_part_kind_severity_and_start() {
        let spec = |text: &str| Spec::parse(text);
        let want = |part: &str, kind: &str, severity: f64, start_s: Option<f64>| {
            Some(Spec { part: part.into(), kind: kind.into(), severity, start_s })
        };
        assert_eq!(spec("belt.2:cut"), want("belt.2", "cut", 1.0, None));
        assert_eq!(spec("guide:friction:0.5"), want("guide", "friction", 0.5, None));
        assert_eq!(spec("a_b-c:d:0:2.5"), want("a_b-c", "d", 0.0, Some(2.5)));
        for bad in ["", "x", "a:b:c", "a:b:nan", "a:b:1:inf", ":b", "a:", "a:b:1:2:3", "a b:c", "a\"b:c"] {
            assert_eq!(spec(bad), None, "{bad}");
        }
    }

    /// A later injected fault of the same part and kind replaces the earlier injected one from its start, whatever its severity;
    /// another kind is left alone, and faults of the config (not injected) layer.
    #[test]
    fn a_later_injected_fault_of_the_same_part_and_kind_supersedes_the_earlier_from_its_start() {
        let mut injection = Injection {
            faults: vec![fault(0.0, 0.0, Pattern::Steady), fault(2.0, 0.0, Pattern::Steady)],
            ..Default::default()
        };
        injection.faults[1].severity = 0.0;
        assert_eq!(injection.severity_at(0, 1.0), 0.8);
        assert_eq!(injection.severity_at(0, 2.0), 0.0);
        assert_eq!(injection.severity_at(1, 3.0), 0.0);
        injection.faults[1].kind = "other".into();
        assert_eq!(injection.severity_at(0, 3.0), 0.8);
        injection.faults[1].kind = "k".into();
        for (earlier, later) in [(false, false), (false, true), (true, false)] {
            (injection.faults[0].injected, injection.faults[1].injected) = (earlier, later);
            assert_eq!(injection.severity_at(0, 3.0), 0.8, "{earlier} {later}");
        }
    }

    /// Of the injected faults of one part and kind, the one in force at t is the one with the latest start up to t (the later
    /// in the list at a tie), in whichever order they were injected: 0.4 from 0.1 s and 0.9 from 0.4 s give 0.4 at 0.2 s and
    /// 0.9 at 0.5 s.
    #[test]
    fn the_injected_fault_with_the_latest_start_is_in_force_whatever_the_order() {
        let at = |start_s: f64, severity: f64| Fault { severity, ..fault(start_s, 0.0, Pattern::Steady) };
        for faults in [vec![at(0.4, 0.9), at(0.1, 0.4)], vec![at(0.1, 0.4), at(0.4, 0.9)]] {
            let injection = Injection { faults, ..Default::default() };
            let total = |t: f64| (0..2).map(|i| injection.severity_at(i, t)).sum::<f64>();
            assert_eq!((total(0.05), total(0.2), total(0.5)), (0.0, 0.4, 0.9), "{:?}", injection.faults);
        }
        let tie = Injection { faults: vec![at(0.1, 0.4), at(0.1, 0.9)], ..Default::default() };
        assert_eq!((tie.severity_at(0, 0.2), tie.severity_at(1, 0.2)), (0.0, 0.9));
    }
}
