//! The machine elements of the catalogue that one name in `[parts]` puts into a config beside the motor, the gearbox and
//! the belt: couplings, holding brakes, pinions and racks, pneumatic valves, suction cups and ejectors, bearings,
//! roller chains, linear encoders, cable chains, shock absorbers, screw bearings, wire ropes, timing belt pulleys, and the
//! protective device and the safety relay of the safety study. A part for which the config has no place is refused, with the key that says so.

use super::mechanics::tables_with;
use super::{Row, in_unit, number, own, rows, set, set_if_present, set_or_add, table, table_names, unknown};
use sim_core::{Config, ConfigError, Machine, MachineEntry};
use std::f64::consts::PI;

/// A kind of element: its key in `[parts]`, how the files of its tables begin, and whether each motor can have one of its
/// own (`[parts.<motor id>]`).
pub struct Element {
    pub key: &'static str,
    pub(super) begins: &'static str,
    pub per_motor: bool,
}

const fn element(key: &'static str, begins: &'static str, per_motor: bool) -> Element {
    Element { key, begins, per_motor }
}

/// The kinds, in the order they go into a config.
pub const ELEMENTS: [Element; 17] = [
    element("coupling", "couplings", true),
    element("brake", "holding_brakes", true),
    element("pinion", "pinions_", false),
    element("rack", "racks", false),
    element("valve", "valves", false),
    element("cup", "suction_cups", false),
    element("ejector", "vacuum_generators", false),
    element("bearing", "deep_groove_bearings", false),
    element("chain", "roller_chains", false),
    element("scale", "linear_encoders", false),
    element("cable_chain", "cable_chains", false),
    element("buffer", "shock_absorbers", false),
    element("screw_bearing", "screw_bearings", false),
    element("rope", "wire_ropes", false),
    element("pulley", "timing_pulleys", false),
    element("safety_device", "safety_devices", false),
    element("safety_relay", "safety_relays", false),
];

/// The keys that tell the table of a rack from the others, and that of a pneumatic cylinder.
pub(super) const RACK_KEYS: [&str; 3] = ["module_m", "teeth", "helix_angle_deg"];
pub(super) const VALVE_KEYS: [&str; 3] = ["valve_c_dm3_s_bar", "valve_b", "valve_switch_time_s"];

/// What a proportional valve's sheet has no number for, as `pneumatic::servo` reads it: a damping ratio [estimate], and the
/// overlap as a share of the spool's travel, read from the curve of flow over set value that Festo prints for the series
/// MPYE (catalogue 2021/08, p. 6: next to no flow until 0.35 to 0.55 V off the 5 V of the centre, of 5 V of travel).
const SPOOL_ESTIMATES: [(&str, f64); 2] = [("valve_damping_ratio", 0.7), ("valve_overlap", 0.1)];

/// The modulus of a steel wire rope over its metallic area, Pa, with a steel and with a fibre core [estimate]: no maker of
/// `wire_ropes` prints one; round-strand ropes lie at some 100 and 80 kN/mm2 (the order Eurocode 3 part 1-11 gives them),
/// a new rope lower until it has bedded in.
const ROPE_MODULUS_PA: [f64; 2] = [100e9, 80e9];

/// Where a machine has a rope: its stiffness EA, mass per metre and least breaking load.
const ROPES: [[&str; 3]; 2] = [
    ["rope.ea_n", "rope.mass_per_m_kg_m", "rope.breaking_load_n"],
    ["cable.ea_n", "cable.mass_per_m_kg", "cable.breaking_load_n"],
];

/// What a config with a toothed belt's pulley has.
const PULLEY_KEYS: [&str; 3] = ["geometry.pulley_radius_m", "pulley.inertia_kgm2", "belt.tooth_pitch_m"];

/// Ambient pressure an ejector's vacuum, printed as a share of it, is taken of, Pa.
const AMBIENT_PA: f64 = 101_325.0;

/// Every row of a kind, with its table.
fn all(kind: &str) -> impl Iterator<Item = (&'static str, Row)> {
    let begins = ELEMENTS.iter().find(|e| e.key == kind).map(|e| e.begins);
    table_names()
        .filter(move |name| begins.is_some_and(|b| name.split_once('/').is_some_and(|(_, file)| file.starts_with(b))))
        .flat_map(|name| rows(table(name)).into_iter().map(move |r| (name, r)))
}

/// The names `parts.<kind>` can take (a cup's without the number of them), in the order of the tables; empty for a kind
/// that is none of `ELEMENTS`.
pub fn element_names(kind: &str) -> Vec<&'static str> {
    all(kind).map(|(_, r)| r["part_number"]).collect()
}

/// An element by its name, how many of it and the table it is in. A cup's name may have the number of cups after it,
/// "VAS-30-1/8-NBRx4", as a guide's has its carriages.
pub(super) fn find(kind: &str, name: &str) -> Option<(Row, f64, &'static str)> {
    let get = |name: &str| all(kind).find(|(_, r)| r["part_number"] == name);
    if let Some((file, row)) = get(name) {
        return Some((row, 1.0, file));
    }
    let (part, count) = name.rsplit_once('x').filter(|_| kind == "cup")?;
    let count: f64 = count.parse().ok().filter(|n: &f64| *n >= 1.0 && n.fract() == 0.0)?;
    get(part).map(|(file, row)| (row, count, file))
}

/// The weight of one piece, kg, where its row has one.
pub(super) fn mass(row: &Row) -> Option<f64> {
    number(row, "mass_kg").or_else(|| Some(2.0 * number(row, "hub_mass_kg")? + number(row, "element_mass_kg")?))
}

/// Whether the row is of the company's own.
pub(super) fn is_own(row: &Row) -> bool {
    row.get(own::OWN) == Some(&"1")
}

/// The part is one of the catalogue's, but this machine cannot take it: `why` is a key of the config and what it has.
pub(super) fn no_place(kind: &str, name: &str, why: impl std::fmt::Display) -> ConfigError {
    ConfigError::Part("error-config-part-no-place", format!("parts.{kind} = \"{name}\" ({why})"))
}

/// The values the config keeps although a part of this kind is named, because the row has none: what a front end tells its
/// user (`estimate-<name>`).
pub fn estimated_element_data(kind: &str, name: &str) -> Vec<&'static str> {
    let Some((row, _, _)) = find(kind, name) else { return Vec::new() };
    let lacks = |column: &str| number(&row, column).is_none();
    let mut out = Vec::new();
    match kind {
        "coupling" => out.push("coupling-damping"),
        // The hose to the ejector is not in the cup's volume, nor what the part's surface is made of.
        "cup" => out.push("cup-hose-friction"),
        "brake" if lacks("engage_delay_s") => out.push("brake-engage-delay"),
        // No maker prints a pinion's inertia: that of a solid disc, and the config's own where the weight is missing.
        "pinion" => out.push("pinion-inertia"),
        "valve" if lacks("switch_off_time_s") && lacks("switchover_time_s") => out.push("valve-spool"),
        "ejector" if lacks("max_vacuum") => out.push("ejector-vacuum"),
        "bearing" if lacks("fatigue_load_limit_n") => out.push("bearing-fatigue-limit"),
        "chain" => out.extend(["chain-stiffness", "chain-tension"]),
        "scale" => out.push("scale-mounting"),
        "cable_chain" => out.push("cable-chain-fill"),
        "buffer" => out.push("buffer-damping"),
        "screw_bearing" => out.push("screw-bearing-seat"),
        "rope" => out.extend(["rope-modulus", "rope-damping"]),
        "pulley" => out.extend(["pulley-inertia", "pulley-profile"]),
        "safety_device" => out.push("safety-device-response"),
        "safety_relay" => out.push("safety-relay-response"),
        _ => {}
    }
    out
}

/// Whether a config's machine has a place for a kind of element: what a front end offers its names for.
pub fn has_place(cfg: &Config, kind: &str) -> bool {
    match kind {
        "coupling" => cfg.f64("gearbox.ratio") == Ok(1.0),
        "brake" => cfg.get("motor.brake_torque_nm").is_ok(),
        "pinion" | "rack" => !rack_tables(cfg).is_empty(),
        "valve" => !tables_with(cfg, &VALVE_KEYS).is_empty(),
        "cup" | "ejector" => cfg.get("gripper.kind").ok().and_then(|v| v.as_str()) == Some("vacuum"),
        "bearing" | "chain" => cfg.get("belt.stiffness_ea_n").is_ok(),
        "scale" => carriage(cfg),
        "cable_chain" => cfg.get("cable_chain.mass_kg_m").is_ok(),
        "buffer" => cfg.get("hard_stop.stiffness_n_m").is_ok(),
        "screw_bearing" => cfg.get("screw.bearing_stiffness_n_m").is_ok(),
        "rope" => ROPES.iter().any(|keys| cfg.get(keys[0]).is_ok()),
        "pulley" => PULLEY_KEYS.iter().all(|key| cfg.get(key).is_ok()),
        // Every machine can stand behind a light curtain.
        "safety_device" | "safety_relay" => true,
        _ => false,
    }
}

/// Whether an axis of the machine is a carriage a linear encoder can be put beside: behind a belt, a screw or a rack, or
/// on a linear motor.
fn carriage(cfg: &Config) -> bool {
    let driven = ["belt.stiffness_ea_n", "screw.lead_m", "linear_motor.attraction_force_n"];
    cfg.get("drive.load_encoder_step").is_ok()
        && (driven.iter().any(|key| cfg.get(key).is_ok()) || !rack_tables(cfg).is_empty())
}

/// The first tool axis in m that the motors do not follow in proportion, as a SCARA's or a delta's x: there is no carriage
/// that runs along it, and so no place for its scale.
fn bent_axis(machine: &dyn Machine, start: &[f64]) -> Option<&'static str> {
    let motors = machine.motors().len();
    machine.axes().iter().enumerate().filter(|(_, a)| a.unit == "m").find_map(|(k, a)| {
        let step = 0.01 * (a.max - a.min) * if start[k] > 0.5 * (a.min + a.max) { -1.0 } else { 1.0 };
        let at = |steps: f64| {
            let (mut pose, mut out) = (start.to_vec(), vec![0.0; motors]);
            pose[k] += steps * step;
            machine.inverse(&pose, &mut out);
            out
        };
        let (from, middle, to) = (at(0.0), at(1.0), at(2.0));
        let bent = |m: usize| {
            let (one, two) = (middle[m] - from[m], to[m] - middle[m]);
            (two - one).abs() > 1e-6 * one.abs().max(two.abs())
        };
        (0..motors).any(bent).then_some(a.id)
    })
}

/// Puts an element into a config; "" names none. With the machine the part is also held against its axes.
pub(super) fn apply(
    cfg: &mut Config,
    kind: &'static str,
    name: &str,
    entry: Option<&MachineEntry>,
) -> Result<(), ConfigError> {
    if name.is_empty() {
        return Ok(());
    }
    let (row, count, _) = find(kind, name).ok_or_else(|| unknown(kind, name))?;
    let need = |column: &str| number(&row, column).ok_or_else(|| unknown(kind, name));
    let refuse = |why: String| no_place(kind, name, why);
    match kind {
        "coupling" => coupling(cfg, &row, &need, &refuse),
        "brake" => brake(cfg, &row, &need),
        "pinion" => pinion(cfg, &row, &need, &refuse),
        "rack" => rack(cfg, &need, &refuse),
        "valve" => valve(cfg, &row, &need, &refuse),
        "cup" => cup(cfg, count, &need, &refuse),
        "ejector" => ejector(cfg, &row, &need, &refuse),
        "bearing" => bearing(cfg, &row, &need, &refuse),
        "chain" => chain(cfg, &need, &refuse),
        "scale" => scale(cfg, &need, &refuse, entry),
        "cable_chain" => cable_chain(cfg, &need, &refuse, entry),
        "buffer" => buffer(cfg, &need, &refuse),
        "screw_bearing" => screw_bearing(cfg, &need, &refuse),
        "pulley" => pulley(cfg, &row, &need, &refuse),
        "safety_device" => safety_device(cfg, &row, &need),
        "safety_relay" => safety_relay(cfg, &need),
        _ => rope(cfg, &row, &need, &refuse),
    }
}

type Need<'a> = &'a dyn Fn(&str) -> Result<f64, ConfigError>;
type Refuse<'a> = &'a dyn Fn(String) -> ConfigError;

/// A coupling between the motor and what it turns, in place of a gearbox (`[gearbox]` of ratio 1): the static torsional
/// stiffness (the softer of the two an elastomer has), no play and no loss, the inertia of the whole coupling, and its
/// rated and largest torque and speed as the ratings the verdicts hold the gearbox to.
fn coupling(cfg: &mut Config, row: &Row, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    let ratio = cfg.f64("gearbox.ratio").map_err(|_| refuse("[gearbox]".into()))?;
    if ratio != 1.0 {
        return Err(refuse(format!("gearbox.ratio = {ratio}")));
    }
    let (stiffness, rated) = (need("torsional_stiffness_nm_rad")?, need("rated_torque_nm")?);
    // Printed for the whole coupling, or two hubs and what joins them.
    let inertia = match number(row, "inertia_kgm2") {
        Some(whole) => whole,
        None => 2.0 * need("hub_inertia_kgm2")? + need("element_inertia_kgm2")?,
    };
    let guide_before = super::guide_feedforward(cfg);
    set(cfg, "gearbox.stiffness_nm_rad", stiffness)?;
    set(cfg, "gearbox.inertia_at_input_kgm2", inertia)?;
    for (key, value) in [
        ("efficiency", 1.0),
        ("backlash_rad", 0.0),
        ("lost_motion_band_rad", 0.0),
        ("hysteresis_rad", 0.0),
        ("no_load_torque_nm", 0.0),
        ("efficiency_torque_nm", rated),
        ("stiffness_t1_nm", rated),
        ("stiffness_t2_nm", rated),
        ("stiffness_k2_nm_rad", stiffness),
        ("stiffness_k3_nm_rad", stiffness),
    ] {
        set_if_present(cfg, &format!("gearbox.{key}"), value)?;
    }
    set_or_add(cfg, "ratings.gearbox_rated_torque_nm", rated)?;
    set_or_add(cfg, "ratings.gearbox_max_torque_nm", need("max_torque_nm")?)?;
    set_or_add(cfg, "ratings.gearbox_max_input_speed_rpm", in_unit(need("max_speed_rad_s")?, 30.0 / PI))?;
    super::move_guide_share(cfg, guide_before)
}

/// A brake on the motor's shaft: the least torque its tolerance allows holds the axis, its rotor turns with the motor's, and
/// its switching times are the brake's.
fn brake(cfg: &mut Config, row: &Row, need: Need) -> Result<(), ConfigError> {
    let least = need("holding_torque_nm")? * (1.0 + number(row, "torque_tolerance_low").unwrap_or(0.0));
    set(cfg, "motor.brake_torque_nm", in_unit(least, 1.0))?;
    let rotor = cfg.positive("motor.rotor_inertia_kgm2")? + need("inertia_kgm2")?;
    set(cfg, "motor.rotor_inertia_kgm2", rotor)?;
    for (key, column) in [("engage_delay_s", "engage_delay_s"), ("release_delay_s", "release_delay_s")] {
        if let Some(delay) = number(row, column) {
            set_if_present(cfg, &format!("brake.{key}"), delay)?;
        }
    }
    Ok(())
}

fn rack_tables(cfg: &Config) -> Vec<String> {
    tables_with(cfg, &RACK_KEYS)
}

/// A pinion on every rack of the machine: module, teeth and helix angle, which make its radius m z / (2 cos beta), the
/// largest feed force, and as inertia that of a disc of its weight and pitch diameter, m r^2 / 2 [estimate].
fn pinion(cfg: &mut Config, row: &Row, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    let racks = rack_tables(cfg);
    if racks.is_empty() {
        return Err(refuse("[rack]".into()));
    }
    for rack in racks {
        set(cfg, &format!("{rack}.module_m"), need("module_m")?)?;
        set(cfg, &format!("{rack}.teeth"), need("teeth")?)?;
        set(cfg, &format!("{rack}.helix_angle_deg"), in_unit(need("helix_angle_rad")?, 180.0 / PI))?;
        set(cfg, &format!("{rack}.rated_feed_force_n"), need("max_feed_force_n")?)?;
        if let Some(mass) = number(row, "mass_kg") {
            let radius = need("pitch_diameter_m")? / 2.0;
            set(cfg, &format!("{rack}.pinion_inertia_kgm2"), 0.5 * mass * radius * radius)?;
        }
    }
    Ok(())
}

/// A rack changes no value: it has to have the module and the helix angle of the pinion the config runs.
fn rack(cfg: &Config, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    let racks = rack_tables(cfg);
    if racks.is_empty() {
        return Err(refuse("[rack]".into()));
    }
    for rack in racks {
        for (key, value) in
            [("module_m", need("module_m")?), ("helix_angle_deg", in_unit(need("helix_angle_rad")?, 180.0 / PI))]
        {
            let own = cfg.f64(&format!("{rack}.{key}"))?;
            if (own - value).abs() > 1e-3 * value.max(1e-3) {
                return Err(refuse(format!("{rack}.{key} = {own}, {value}")));
            }
        }
    }
    Ok(())
}

/// A valve on every pneumatic cylinder of the machine: C and b, its function, and the longer of its switching times. A
/// proportional one (`pneumatic::servo`) brings its bandwidth and hysteresis in their place; its spool's damping and overlap,
/// which no sheet gives as a number, stay the file's, or where it has none `SPOOL_ESTIMATES`.
fn valve(cfg: &mut Config, row: &Row, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    let cylinders = tables_with(cfg, &VALVE_KEYS);
    if cylinders.is_empty() {
        return Err(refuse("valve_c_dm3_s_bar".into()));
    }
    let function = row.get("function").copied().unwrap_or_default();
    // A 3/2 valve feeds one port: a double-acting cylinder needs both.
    if !matches!(function, "5/2" | "5/3") {
        return Err(refuse(format!("valve = \"{function}\"")));
    }
    let times = ["switch_on_time_s", "switch_off_time_s", "switchover_time_s"].map(|c| number(row, c));
    let slowest = times.into_iter().flatten().reduce(f64::max);
    let proportional = row.get("actuation").copied() == Some("proportional");
    for cylinder in cylinders {
        let kind = if proportional { "proportional" } else { function };
        cfg.set_text(&format!("{cylinder}.valve = \"{kind}\""))?;
        set(cfg, &format!("{cylinder}.valve_c_dm3_s_bar"), in_unit(need("sonic_conductance_m3_s_pa")?, 1e8))?;
        set(cfg, &format!("{cylinder}.valve_b"), need("critical_pressure_ratio")?)?;
        if !proportional {
            set(
                cfg,
                &format!("{cylinder}.valve_switch_time_s"),
                slowest.map_or_else(|| need("switch_off_time_s"), Ok)?,
            )?;
            continue;
        }
        let of = |key: &str| format!("{cylinder}.{key}");
        for (key, value) in SPOOL_ESTIMATES {
            if cfg.get(&of(key)).is_err() {
                set_or_add(cfg, &of(key), value)?;
            }
        }
        for (key, column) in [("valve_bandwidth_hz", "bandwidth_hz"), ("valve_hysteresis", "hysteresis")] {
            set_or_add(cfg, &of(key), need(column)?)?;
        }
    }
    Ok(())
}

/// A schema with the keys a proportional valve brings to each pneumatic cylinder (`valve`).
pub(crate) fn with_valve_keys(mut schema: Config) -> Result<Config, ConfigError> {
    for cylinder in tables_with(&schema, &VALVE_KEYS) {
        for key in ["valve_bandwidth_hz", "valve_hysteresis"].into_iter().chain(SPOOL_ESTIMATES.map(|(key, _)| key)) {
            let path = format!("{cylinder}.{key}");
            if schema.get(&path).is_err() {
                set_or_add(&mut schema, &path, 0.0)?;
            }
        }
    }
    Ok(schema)
}

fn vacuum_gripper(cfg: &Config, refuse: Refuse) -> Result<(), ConfigError> {
    let kind = cfg.get("gripper.kind").ok().and_then(|v| v.as_str());
    if kind == Some("vacuum") { Ok(()) } else { Err(refuse("gripper.kind = \"vacuum\"".into())) }
}

/// The cups of a vacuum gripper: the area the printed holding force has at its vacuum, and the air inside, times the cups.
fn cup(cfg: &mut Config, count: f64, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    vacuum_gripper(cfg, refuse)?;
    let area = count * need("holding_force_n")? / need("force_vacuum_pa")?;
    set(cfg, "gripper.cup_area_m2", in_unit(area, 1.0))?;
    set(cfg, "gripper.cup_volume_m3", in_unit(count * need("volume_m3")?, 1.0))
}

/// The ejector of a vacuum gripper: its suction flow, its vacuum, and as the flow it is vented with the one that brings
/// 1 litre from that vacuum p to the printed rest in the printed time, Q = V ln(p / rest) / t (`gripper`'s own law).
fn ejector(cfg: &mut Config, row: &Row, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    vacuum_gripper(cfg, refuse)?;
    set(cfg, "gripper.generator_flow_m3_s", need("max_suction_flow_m3_s")?)?;
    if let Some(share) = number(row, "max_vacuum") {
        set(cfg, "gripper.vacuum_pa", in_unit(share, AMBIENT_PA))?;
    }
    let vacuum = cfg.positive("gripper.vacuum_pa")?;
    let vent = 1e-3 * (vacuum / need("vent_residual_vacuum_pa")?).ln() / need("vent_time_1_litre_s")?;
    set(cfg, "gripper.vent_flow_m3_s", in_unit(vent, 1.0))
}

/// The bearing that takes the belt's pull on a pulley's shaft: C, the fatigue load limit and the mean diameter.
fn bearing(cfg: &mut Config, row: &Row, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    if cfg.get("belt.stiffness_ea_n").is_err() {
        return Err(refuse("[belt]".into()));
    }
    set_or_add(cfg, "ratings.pulley_bearing_load_rating_n", need("dynamic_load_rating_n")?)?;
    if let Some(limit) = number(row, "fatigue_load_limit_n") {
        set_if_present(cfg, "ratings.pulley_bearing_fatigue_limit_n", limit)?;
    }
    let mean = in_unit((need("bore_m")? + need("outside_diameter_m")?) / 2.0, 1e3);
    set_if_present(cfg, "ratings.pulley_bearing_mean_diameter_mm", mean)
}

/// A roller chain in the place of the toothed belt: its weight and pitch. The maker prints a breaking load and neither a
/// stiffness nor a load for running: the config's stay, and an allowed tension above the breaking load is refused.
fn chain(cfg: &mut Config, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    if cfg.get("belt.stiffness_ea_n").is_err() {
        return Err(refuse("[belt]".into()));
    }
    let breaking = need("min_tensile_strength_n")?;
    if let Some(allowed) = cfg.f64("ratings.belt_max_tension_n").ok().filter(|allowed| *allowed >= breaking) {
        return Err(refuse(format!("ratings.belt_max_tension_n = {allowed}, {breaking} N")));
    }
    // The tooth load is the belt's: a chain has none.
    super::set_curve(cfg, "ratings", ["belt_tooth_load_rpm", "belt_tooth_load_n_cm"], &[])?;
    set(cfg, "belt.mass_kg_m", need("mass_kg_m")?)?;
    set(cfg, "belt.tooth_pitch_m", need("pitch_m")?)
}

/// Switches an effect on, which a config may lack.
fn switch_on(cfg: &mut Config, effect: &str) -> Result<(), ConfigError> {
    let path = format!("effects.{effect}");
    if cfg.get(&path).is_ok() {
        return cfg.set(&path, true.into());
    }
    cfg.set_text_within(&format!("{path} = true"), &cfg.clone(), &[&path])
}

/// A linear encoder beside the carriages: the position loops close on it (effects.load_encoder) at its measuring step, and
/// the positioning test (`accuracy`) has its accuracy grade and its interpolation error (effects.scale_error). With the
/// machine, one whose longest version is shorter than an axis's travel is refused.
fn scale(cfg: &mut Config, need: Need, refuse: Refuse, entry: Option<&MachineEntry>) -> Result<(), ConfigError> {
    if !carriage(cfg) {
        return Err(refuse("drive.load_encoder_step, [belt], [screw], [rack]".into()));
    }
    let longest = need("max_measuring_length_m")?;
    if let Some(machine) = entry.and_then(|entry| (entry.build)(cfg).ok()) {
        let long = machine.axes().iter().find(|a| a.unit == "m" && a.max - a.min > longest);
        if let Some(a) = long {
            return Err(refuse(format!("{}: {:.3} m, {longest} m", a.id, a.max - a.min)));
        }
        if let Some(a) = bent_axis(machine.as_ref(), &cfg.f64s("start.pose")?) {
            return Err(refuse(format!("{a}: tool axis, not a carriage")));
        }
    }
    switch_on(cfg, "load_encoder")?;
    switch_on(cfg, "scale_error")?;
    set(cfg, "drive.load_encoder_step", need("measuring_step_m")?)?;
    for (key, column) in [
        ("scale_error_m", "accuracy_m"),
        ("scale_error_length_m", "accuracy_length_m"),
        ("scale_interpolation_error_m", "interpolation_error_m"),
    ] {
        set_or_add(cfg, &format!("accuracy.{key}"), need(column)?)?;
    }
    Ok(())
}

/// A cable chain (effects.cable_chain): its own mass per metre with the cables in it, `cable_chain.cables_kg_m` where the
/// config has them, else the filling the maker's unsupported length is stated for [estimate]. The run that moves with the
/// carriage is at least half the bend, pi R / 2. A bend tighter than the cables bear (`cable_chain.min_bend_radius_m`) is
/// refused, and with the machine one no axis drags.
fn cable_chain(cfg: &mut Config, need: Need, refuse: Refuse, entry: Option<&MachineEntry>) -> Result<(), ConfigError> {
    if cfg.get("cable_chain.mass_kg_m").is_err() {
        return Err(refuse("[cable_chain]".into()));
    }
    let radius = need("bend_radius_m")?;
    if let Some(least) = cfg.f64("cable_chain.min_bend_radius_m").ok().filter(|least| radius < *least) {
        return Err(refuse(format!("cable_chain.min_bend_radius_m = {least}, {radius} m")));
    }
    let cables = if cfg.get("cable_chain.cables_kg_m").is_ok() {
        cfg.non_negative("cable_chain.cables_kg_m")?
    } else {
        need("clearance_fill_kg_m")?
    };
    let before = cfg.clone();
    switch_on(cfg, "cable_chain")?;
    set(cfg, "cable_chain.mass_kg_m", in_unit(need("mass_kg_m")? + cables, 1.0))?;
    let run = cfg.non_negative("cable_chain.length_at_zero_m")?.max(in_unit(PI * radius / 2.0, 1.0));
    set(cfg, "cable_chain.length_at_zero_m", run)?;
    if let Some(entry) = entry {
        let mut without = before;
        without.set("effects.cable_chain", false.into())?;
        let moved = |cfg: &Config| super::torque_per_acceleration(entry, cfg);
        if moved(&without)? == moved(cfg)? {
            return Err(refuse("cable_chain = true".into()));
        }
    }
    Ok(())
}

/// A shock absorber ahead of every end stop (`mech::Buffer`): its stroke, the return spring that has its largest force at the
/// end of it, a damping that stops the energy per stroke for every mass it is made for [estimate], and that energy and
/// those masses as what the verdicts judge ("buffer-energy", "buffer-mass").
fn buffer(cfg: &mut Config, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    if cfg.get("hard_stop.stiffness_n_m").is_err() {
        return Err(refuse("[hard_stop]".into()));
    }
    switch_on(cfg, "hard_stops")?;
    let (stroke, energy) = (need("stroke_m")?, need("energy_per_stroke_j")?);
    let mass = need("max_effective_mass_kg")?;
    for (key, value) in [
        ("stroke_m", stroke),
        ("stiffness_n_m", need("return_force_max_n")? / stroke),
        ("damping_n_s_m", crate::mech::Buffer::damping_for(energy, mass, stroke)),
        ("energy_j", energy),
        ("mass_min_kg", need("min_effective_mass_kg")?),
        ("mass_max_kg", mass),
    ] {
        set_or_add(cfg, &format!("hard_stop.buffer_{key}"), in_unit(value, 1.0))?;
    }
    Ok(())
}

/// The bearing that takes a ball screw's thrust: its axial stiffness in the screw's chain of springs, and its ratings,
/// preload and speed for the checks "screw-bearing-life", "-static" and "-speed" (`transmission::ThrustBearing`).
fn screw_bearing(cfg: &mut Config, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    if cfg.get("screw.bearing_stiffness_n_m").is_err() {
        return Err(refuse("[screw]".into()));
    }
    set(cfg, "screw.bearing_stiffness_n_m", need("axial_stiffness_n_m")?)?;
    for (key, column) in [
        ("dynamic_load_rating_n", "dynamic_load_rating_n"),
        ("static_load_rating_n", "static_load_rating_n"),
        ("preload_n", "preload_n"),
    ] {
        set_or_add(cfg, &format!("screw.bearing_{key}"), need(column)?)?;
    }
    set_or_add(cfg, "screw.bearing_max_speed_rpm", in_unit(need("limiting_speed_rad_s")?, 30.0 / PI))
}

/// A steel wire rope: EA of its metallic area (`ROPE_MODULUS_PA`), its mass per metre and its least breaking load, which
/// the rope's safety factor divides into the tension it may have.
fn rope(cfg: &mut Config, row: &Row, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    let Some([ea, mass, breaking]) = ROPES.into_iter().find(|keys| cfg.get(keys[0]).is_ok()) else {
        return Err(refuse("[rope], [cable]".into()));
    };
    let modulus = ROPE_MODULUS_PA[usize::from(row.get("core") == Some(&"fibre"))];
    set(cfg, ea, in_unit(need("metallic_area_m2")? * modulus, 1.0))?;
    set_or_add(cfg, mass, need("mass_kg_m")?)?;
    set(cfg, breaking, need("min_breaking_force_n")?)
}

/// A timing belt pulley on every motor's shaft: half its pitch diameter as the radius, half its teeth in mesh, and as inertia
/// that of a disc of its weight and pitch diameter, m r^2 / 2 [estimate]: no maker of `timing_pulleys` prints one, and a
/// pulley with a web or arms has more of its weight at the rim. It has to have the belt's pitch and take its width.
fn pulley(cfg: &mut Config, row: &Row, need: Need, refuse: Refuse) -> Result<(), ConfigError> {
    if let Some(key) = PULLEY_KEYS.into_iter().find(|key| cfg.get(key).is_err()) {
        return Err(refuse(key.into()));
    }
    let (pitch, own) = (need("tooth_pitch_m")?, cfg.positive("belt.tooth_pitch_m")?);
    if (own - pitch).abs() > 1e-3 * pitch {
        return Err(refuse(format!("belt.tooth_pitch_m = {own}, {pitch}")));
    }
    let width = in_unit(need("belt_width_m")?, 1e3);
    if let Some(belt) = cfg.f64("ratings.belt_width_mm").ok().filter(|belt| *belt > width + 1e-9) {
        return Err(refuse(format!("ratings.belt_width_mm = {belt}, {width}")));
    }
    let radius = in_unit(need("pitch_diameter_m")? / 2.0, 1.0);
    let guide_before = super::guide_feedforward(cfg);
    set(cfg, "geometry.pulley_radius_m", radius)?;
    if let Some(mass) = number(row, "mass_kg") {
        set(cfg, "pulley.inertia_kgm2", in_unit(0.5 * mass * radius * radius, 1.0))?;
    }
    set_if_present(cfg, "ratings.belt_teeth_in_mesh", need("teeth")? / 2.0)?;
    super::move_guide_share(cfg, guide_before)
}

/// The protective device of the safety study (`safety`, `performance`): what it is, its detection capability (the config's,
/// brought within what a scanner can be set to), its response time, the supplement Z its manual asks for, and its PFHd.
fn safety_device(cfg: &mut Config, row: &Row, need: Need) -> Result<(), ConfigError> {
    let device = if row.get("kind") == Some(&"laser scanner") { "scanner" } else { "light-curtain" };
    cfg.set_text_within(&format!("safety.device = \"{device}\""), &cfg.clone(), &["safety.device"])?;
    let detects = crate::practice::number(cfg, "safety.detection_capability_m", 0.0)?;
    let detects = detects.clamp(need("resolution_min_m")?, need("resolution_max_m")?);
    set_or_add(cfg, "safety.detection_capability_m", detects)?;
    set_or_add(cfg, "safety.device_response_s", need("response_time_s")?)?;
    if let Some(supplement) = number(row, "distance_supplement_m") {
        set_or_add(cfg, "safety.supplement_z_m", supplement)?;
    }
    set_or_add(cfg, "stop_input.pfh_per_h", need("pfh_per_h")?)
}

/// The safety relay between the device and the drives: its response time and its PFHd.
fn safety_relay(cfg: &mut Config, need: Need) -> Result<(), ConfigError> {
    set_or_add(cfg, "safety.controller_response_s", need("response_time_s")?)?;
    set_or_add(cfg, "stop_logic.pfh_per_h", need("pfh_per_h")?)
}
