//! The parts of the catalogue beside servo motors, gearboxes and belts, each named in `[parts]` and held against what its row
//! gives worked out by hand: couplings, brakes, pinions, racks, valves, cups, ejectors, bearings, chains, stepper and
//! induction motors.

use sim_components::analysis::{Verdict, analyse_cycle, verdicts};
use sim_components::catalog::{
    ELEMENTS, PART_KEYS, Parts, apply_motor, candidate_config, element_names, estimated_element_data, has_place,
    induction_circuit, motor_config, parts_list, resolve, resolve_but, search, search_elements,
};
use sim_components::drive::{DriveParams, Motor};
use sim_components::{Sim, load_config, set_config_text};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::load_file;
use std::f64::consts::PI;
use std::path::Path;

fn file(name: &str) -> &'static MachineEntry {
    load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name))
        .unwrap_or_else(|e| panic!("{e}"))
}

/// A machine's default config with parts named, (key, name) each.
fn named(entry: &MachineEntry, parts: &[(&str, &str)]) -> Config {
    let mut cfg = entry.config();
    for (key, name) in parts {
        set_config_text(entry, &mut cfg, &format!("parts.{key} = \"{name}\""))
            .unwrap_or_else(|e| panic!("{key}: {e:?}"));
    }
    cfg
}

fn resolved(entry: &MachineEntry, parts: &[(&str, &str)]) -> Config {
    resolve(entry, &named(entry, parts)).unwrap_or_else(|e| panic!("{parts:?}: {e:?}"))
}

#[track_caller]
fn has(cfg: &Config, key: &str, value: f64) {
    let own = cfg.f64(key).unwrap_or_else(|e| panic!("{key}: {e:?}"));
    assert!((own - value).abs() <= 1e-4 * value.abs(), "{key} = {own}, by hand {value}");
}

fn refusal(entry: &MachineEntry, parts: &[(&str, &str)]) -> (&'static str, String) {
    match resolve(entry, &named(entry, parts)) {
        Err(ConfigError::Part(key, detail)) => (key, detail),
        other => panic!("{parts:?}: {:?}", other.map(|_| "taken")),
    }
}

/// mayr ROBA-ES 24 with the 98 Sh A element (K.940): static 3700 N m/rad (dynamic 7600), 60 and 120 N m, 7000 r/min, two hubs
/// of 76e-6 and an element of 6.7e-6 kg m2: 158.7e-6, as printed for the whole. ROBA-DS 16 prints no whole: 2 x 0.27e-3 +
/// 0.08e-3 = 0.62e-3 kg m2. The names are gone after `resolve`, and naming it on a gearbox of ratio 5 is refused.
#[test]
fn a_coupling_is_the_gearbox_of_ratio_one() {
    let entry = &machine_joint_kit::SCREW;
    let cfg = resolved(entry, &[("coupling", "ROBA-ES-24-98ShA")]);
    has(&cfg, "gearbox.stiffness_nm_rad", 3700.0);
    has(&cfg, "gearbox.stiffness_k3_nm_rad", 3700.0);
    has(&cfg, "gearbox.inertia_at_input_kgm2", 158.7e-6);
    has(&cfg, "gearbox.efficiency", 1.0);
    has(&cfg, "gearbox.backlash_rad", 0.0);
    has(&cfg, "ratings.gearbox_rated_torque_nm", 60.0);
    has(&cfg, "ratings.gearbox_max_torque_nm", 120.0);
    has(&cfg, "ratings.gearbox_max_input_speed_rpm", 7000.0);
    assert_eq!(Parts::of(&cfg).unwrap().element("coupling"), "");
    // Its bounds move with the value: 9000 with 6000 to 12000 before.
    let bounds = cfg.f64s("bounds.gearbox.stiffness_nm_rad").unwrap();
    assert!(
        (bounds[0] - 3700.0 * 6.0 / 9.0).abs() < 0.1 && (bounds[1] - 3700.0 * 12.0 / 9.0).abs() < 0.1,
        "{bounds:?}"
    );
    has(&resolved(entry, &[("coupling", "ROBA-DS-16")]), "gearbox.inertia_at_input_kgm2", 0.62e-3);
    let (key, detail) = refusal(&machine_joint_kit::RACK, &[("coupling", "ROBA-DS-16")]);
    assert_eq!(key, "error-config-part-no-place");
    assert!(detail.contains("gearbox.ratio = 10"), "{detail}");
    assert_eq!(refusal(entry, &[("coupling", "ROBA-DS-17")]).0, "error-config-part-coupling");
}

/// mayr ROBA-stop-M 8, type 891.10 (K.891): 16 N m with -20 %: 12.8 N m at least; rotor and hub 0.067e-3 kg m2 on the
/// motor's own; opens in 1.4 x 54 ms = 75.6 ms; no closing time printed, the config's stays and is named.
#[test]
fn a_brake_holds_its_least_torque_and_turns_with_the_rotor() {
    let entry = &machine_joint_kit::SCREW;
    let own = entry.config();
    let cfg = resolved(entry, &[("brake", "ROBA-stop-M-8-891.10")]);
    has(&cfg, "motor.brake_torque_nm", 12.8);
    has(&cfg, "motor.rotor_inertia_kgm2", own.f64("motor.rotor_inertia_kgm2").unwrap() + 0.067e-3);
    has(&cfg, "brake.release_delay_s", 0.0756);
    has(&cfg, "brake.engage_delay_s", own.f64("brake.engage_delay_s").unwrap());
    assert_eq!(estimated_element_data("brake", "ROBA-stop-M-8-891.10"), ["brake-engage-delay"]);
    has(&resolved(entry, &[("brake", "ROBA-stop-M-8-891.01")]), "brake.engage_delay_s", 0.020);
}

/// Neugart PK1, module 2, 22 helical teeth, for the gearbox frame 90: r = m z / (2 cos 19.5283) = 22 / 0.942475 = 23.343 mm,
/// 8559 N, 0.31 kg or so on it as a disc: m r^2 / 2. The rack NRS of module 2 fits it, one of module 3 does not.
#[test]
fn a_pinion_makes_the_radius_and_a_rack_has_to_fit_it() {
    let entry = &machine_joint_kit::RACK;
    let cfg = resolved(entry, &[("pinion", "PK1-2-22H-090")]);
    has(&cfg, "rack.module_m", 0.002);
    has(&cfg, "rack.teeth", 22.0);
    has(&cfg, "rack.helix_angle_deg", 19.5283);
    has(&cfg, "rack.rated_feed_force_n", 8559.0);
    let rack = sim_components::transmission::RackPinion::from_config(&cfg).unwrap();
    assert!((rack.radius() - 0.023343).abs() < 1e-6, "{}", rack.radius());
    let mass = parts_list(entry, &named(entry, &[("pinion", "PK1-2-22H-090")]), &cfg).unwrap()[0].mass_kg.unwrap();
    assert!((0.2..0.5).contains(&mass), "{mass} kg");
    has(&cfg, "rack.pinion_inertia_kgm2", 0.5 * mass * 0.023343 * 0.023343);
    let of = |module: &str| *element_names("rack").iter().find(|n| n.contains(module) && n.ends_with("R1")).unwrap();
    let (two, three) = (of("NRS2"), of("NRS3"));
    resolved(entry, &[("pinion", "PK1-2-22H-090"), ("rack", two)]);
    let (key, detail) = refusal(entry, &[("rack", three)]);
    assert_eq!(key, "error-config-part-no-place");
    assert!(detail.contains("rack.module_m = 0.002, 0.003"), "{detail}");
    assert_eq!(refusal(&machine_joint_kit::SCREW, &[("pinion", "PK1-2-22H-090")]).0, "error-config-part-no-place");
}

/// Festo VUVS-L20 5/2 with a spring: C 2.9 l/(s bar), b 0.35, on 12 ms, off 44 ms: the slower. MPYE-5-1/8-HF: C 3.1, b 0.26,
/// 95 Hz, 0.4 %: a proportional valve, whose spool's damping and overlap are ours. A 3/2 valve feeds one port of the cylinder only and is refused.
#[test]
fn a_valve_goes_onto_every_cylinder() {
    let entry = file("pneumatic-axis.toml");
    let table = {
        let own = entry.config();
        let (path, _) = own.leaves().into_iter().find(|(path, _)| path.ends_with(".valve_b")).unwrap();
        path.trim_end_matches(".valve_b").to_string()
    };
    let cfg = resolved(entry, &[("valve", "VUVS-L20-M52-MD-G18-F7")]);
    has(&cfg, &format!("{table}.valve_c_dm3_s_bar"), 2.9);
    has(&cfg, &format!("{table}.valve_b"), 0.35);
    has(&cfg, &format!("{table}.valve_switch_time_s"), 0.044);
    let cfg = resolved(entry, &[("valve", "MPYE-5-1/8-HF-010-B")]);
    has(&cfg, &format!("{table}.valve_c_dm3_s_bar"), 3.1);
    has(&cfg, &format!("{table}.valve_bandwidth_hz"), 95.0);
    has(&cfg, &format!("{table}.valve_hysteresis"), 0.004);
    has(&cfg, &format!("{table}.valve_overlap"), 0.1);
    assert_eq!(cfg.get(&format!("{table}.valve")).unwrap().as_str(), Some("proportional"));
    assert_eq!(estimated_element_data("valve", "MPYE-5-1/8-HF-010-B"), ["valve-spool"]);
    Sim::new(entry, &cfg).unwrap();
    assert!(refusal(entry, &[("valve", "VUVS-L20-M32C-MD-G18-F7")]).1.contains("3/2"));
}

/// Four Festo VAS-30 of NBR: 34 N each at 0.7 bar, an area of 4 x 34 / 70000 = 1.942857e-3 m2 and 4 x 1.29 cm3; the VN-07-H
/// draws 16 l/min to 88 % of 1.01325 bar = 89166 Pa and vents 1 litre to 50 mbar in 1.9 s: ln(89166 / 5000) / 1.9 =
/// 1.51639 l/s. The grip is made after V / Q ln(p / (p - 60 kPa)) = 5.16e-6 / 2.66667e-4 x ln(89166 / 29166) = 21.62 ms.
#[test]
fn cups_and_an_ejector_make_the_vacuum_gripper() {
    let entry = &machine_joint_kit::SCREW;
    let mut own = entry.config();
    for line in [
        "kind = \"vacuum\"",
        "cup_volume_m3 = 2.0e-5",
        "generator_flow_m3_s = 1.6666666666666666e-4",
        "vacuum_pa = 80000.0",
        "holding_pressure_pa = 60000.0",
        "vent_flow_m3_s = 6.666666666666667e-4",
        "release_pressure_pa = 10000.0",
        "cup_area_m2 = 7.0686e-4",
        "friction_coefficient = 0.5",
        "lever_m = 0.0",
    ] {
        set_config_text(entry, &mut own, &format!("gripper.{line}")).unwrap_or_else(|e| panic!("{line}: {e:?}"));
    }
    set_config_text(entry, &mut own, "effects.gripper_time = true").unwrap();
    assert!(has_place(&own, "cup") && !has_place(&entry.config(), "cup"));
    for (key, name) in [("cup", "VAS-30-1/8-NBRx4"), ("ejector", "VN-07-H")] {
        set_config_text(entry, &mut own, &format!("parts.{key} = \"{name}\"")).unwrap();
    }
    let cfg = resolve(entry, &own).unwrap();
    has(&cfg, "gripper.cup_area_m2", 1.942857e-3);
    has(&cfg, "gripper.cup_volume_m3", 5.16e-6);
    has(&cfg, "gripper.generator_flow_m3_s", 16.0 / 60_000.0);
    has(&cfg, "gripper.vacuum_pa", 89_166.0);
    has(&cfg, "gripper.vent_flow_m3_s", 1.51639e-3);
    let gripper = sim_components::gripper::Gripper::from_config(&cfg).unwrap().unwrap();
    assert!((gripper.close_s - 0.02162).abs() < 1e-5, "{}", gripper.close_s);
    let parts = parts_list(entry, &own, &cfg).unwrap();
    let cups = parts.iter().find(|p| p.kind == "cup").unwrap();
    assert_eq!((cups.name.as_str(), cups.count, cups.table), ("VAS-30-1/8-NBR", 4.0, "festo/suction_cups.csv"));
    assert!((cups.mass_kg.unwrap() - 4.0 * 0.013).abs() < 1e-12);
    assert_eq!(refusal(entry, &[("cup", "VAS-30-1/8-NBR")]).0, "error-config-part-no-place");
}

/// Schaeffler 6205-C: C 15900 N, Cu 530 N, mean diameter (25 + 52) / 2 = 38.5 mm. iwis 08B-1: 12.7 mm, 0.69 kg/m, breaking load
/// 17800 N; the belt's tooth load is gone with the belt. On the belt axis rated for 1500 N it goes, a chain that breaks
/// below the allowed tension does not (05B-1: 4400 N, asked for 5000).
#[test]
fn a_bearing_and_a_chain_take_the_place_of_the_belts() {
    let entry = file("stepper-axis.toml");
    let cfg = resolved(entry, &[("bearing", "6205-C"), ("chain", "08B-1")]);
    has(&cfg, "ratings.pulley_bearing_load_rating_n", 15_900.0);
    has(&cfg, "ratings.pulley_bearing_fatigue_limit_n", 530.0);
    has(&cfg, "ratings.pulley_bearing_mean_diameter_mm", 38.5);
    has(&cfg, "belt.tooth_pitch_m", 0.0127);
    has(&cfg, "belt.mass_kg_m", 0.69);
    assert!(cfg.get("ratings.belt_tooth_load_rpm").is_err() && cfg.get("ratings.belt_tooth_load_n_cm").is_err());
    let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    assert!(verdicts(&cfg, &load).unwrap().iter().all(|v| v.check != "belt-tooth-load"));
    let mut strong = named(entry, &[("chain", "05B-1")]);
    strong.set_text("ratings.belt_max_tension_n = 5000.0").unwrap();
    let e = resolve(entry, &strong).unwrap_err();
    assert!(e.detail().contains("5000, 4400 N"), "{e:?}");
}

/// HEIDENHAIN LIC 4113, +-3 um over any metre, +-20 nm within a signal period, 1 nm steps, up to 3.04 m: beside the screw
/// axis (0.8 m) the position loop closes on it, and its error runs from -3.02 um at 0 to +3.02 um at 0.8 m, 0 in the
/// middle. The version of up to 1.04 m does not go beside the rack axis's 3 m, and the tool axes
/// of a delta on rails are no carriages: x moves all three at once and not in proportion.
#[test]
fn a_linear_encoder_closes_the_loop_and_has_its_own_error() {
    let entry = &machine_joint_kit::SCREW;
    let cfg = resolved(entry, &[("scale", "LIC-4113-3UM")]);
    has(&cfg, "drive.load_encoder_step", 1e-9);
    assert!(cfg.bool("effects.load_encoder").unwrap() && cfg.bool("effects.scale_error").unwrap());
    let errors = |cfg: &Config| sim_components::accuracy::axis_errors(cfg, &Sim::new(entry, cfg).unwrap()).unwrap();
    let found = errors(&cfg);
    assert_eq!(found.len(), 1);
    for (x, error) in [(0.0, -3.02e-6), (0.4, 0.0), (0.8, 3.02e-6)] {
        assert!((found[0].offset(x, 0.0) - error).abs() < 1e-12, "{x}: {}", found[0].offset(x, 0.0));
    }
    let mut ideal = cfg.clone();
    ideal.set("effects.scale_error", false.into()).unwrap();
    assert!(errors(&ideal).is_empty());
    // Twice the metre the grade holds over: twice the grade.
    let long = resolved(&machine_joint_kit::RACK, &[("scale", "LIC-4113-3UM")]);
    let sim = Sim::new(&machine_joint_kit::RACK, &long).unwrap();
    let e = sim_components::accuracy::axis_errors(&long, &sim).unwrap()[0].offset(3.0, 0.0);
    assert!((e - 9.02e-6).abs() < 1e-12, "{e}");
    let (key, why) = refusal(&machine_joint_kit::RACK, &[("scale", "LIC-4117-3UM")]);
    assert!(key == "error-config-part-no-place" && why.contains("3.000 m, 1.04 m"), "{why}");
    assert_eq!(refusal(&machine_delta_linear::ENTRY, &[("scale", "LIC-4113-3UM")]).0, "error-config-part-no-place");
}

/// igus 2400.02.250.0: 0.77 kg/m, filled with 1.5 kg/m for its unsupported length, bent at 250 mm. The run that moves with
/// the carriage at 0 is at least half the bend, pi 0.25 / 2 = 0.392699 m (the gantry's config has 0.3). With cables of
/// 0.5 kg/m 1.27 kg/m; cables that need 300 mm refuse it. No axis of the portal drags a chain.
#[test]
fn a_cable_chain_is_as_heavy_as_its_cables_make_it() {
    let entry = file("t-gantry.toml");
    let cfg = resolved(entry, &[("cable_chain", "2400.02.250.0")]);
    has(&cfg, "cable_chain.mass_kg_m", 2.27);
    has(&cfg, "cable_chain.length_at_zero_m", 0.125 * std::f64::consts::PI);
    assert!(cfg.bool("effects.cable_chain").unwrap());
    let mut own = named(entry, &[("cable_chain", "2400.02.250.0")]);
    set_config_text(entry, &mut own, "cable_chain.cables_kg_m = 0.5").unwrap();
    has(&resolve(entry, &own).unwrap(), "cable_chain.mass_kg_m", 1.27);
    set_config_text(entry, &mut own, "cable_chain.min_bend_radius_m = 0.3").unwrap();
    assert!(resolve(entry, &own).unwrap_err().detail().contains("min_bend_radius_m = 0.3, 0.25 m"));
    let (_, why) = refusal(file("xyz-portal.toml"), &[("cable_chain", "2400.02.250.0")]);
    assert!(why.contains("cable_chain = true"), "{why}");
}

/// ACE MC3325EUM-1: 23.2 mm, 155 J per stroke, 9 to 40 kg, 90 N of return force at its end: 3879.31 N/m, and c = 4799.8
/// N s/m (`Buffer::damping_for`). 20 kg at 1.5 m/s pushed with 100 N bring 22.5 + 2.32 = 24.82 J, an effective mass
/// 2 E / v^2 = 22.0622 kg: 0.551556 of the most, 9 kg being 0.40794 of it. 5 kg without a push are 9 / 5 = 1.8 times too light.
/// The single axis's own mass: carriage and payload (its belt left out), the rotor and the gearbox over (r / i)^2 and the
/// pulley over r^2.
#[test]
fn a_shock_absorber_is_judged_by_the_energy_and_the_mass_it_takes() {
    let entry = file("single-axis.toml");
    let mut cfg = resolved(entry, &[("buffer", "MC3325EUM-1")]);
    has(&cfg, "hard_stop.buffer_stiffness_n_m", 3879.31);
    has(&cfg, "hard_stop.buffer_damping_n_s_m", 4799.8);
    for off in ["belt_mass", "cable_chain"] {
        cfg.set(&format!("effects.{off}"), false.into()).unwrap();
    }
    let mut load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    let v = |key: &str| cfg.f64(key).unwrap();
    let r = v("geometry.pulley_radius_m") / v("gearbox.ratio");
    let turning = v("motor.rotor_inertia_kgm2") + v("gearbox.inertia_at_input_kgm2");
    let wheel = v("geometry.pulley_radius_m");
    let [mass, _, push] = load.impacts[0];
    let by_hand =
        v("mass.carriage_kg") + v("mass.payload_kg") + turning / (r * r) + v("pulley.inertia_kgm2") / (wheel * wheel);
    assert!((mass / by_hand - 1.0).abs() < 2e-3, "{mass} kg, by hand {by_hand}");
    assert!((push / (v("drive.peak_torque_nm") / r) - 1.0).abs() < 1e-6, "{push} N");
    let mut judged = |impact: [f64; 3]| {
        load.impacts = vec![impact];
        let found = verdicts(&cfg, &load).unwrap();
        ["buffer-energy", "buffer-mass"].map(|check| found.iter().find(|v| v.check == check).unwrap().clone())
    };
    let [energy, share] = judged([20.0, 1.5, 100.0]);
    assert!(energy.ok && (energy.value - 24.82).abs() < 1e-9 && energy.limit == 155.0, "{energy:?}");
    assert!(share.ok && (share.value - 0.551556).abs() < 1e-6, "{share:?}");
    let [_, light] = judged([5.0, 1.5, 0.0]);
    assert!(!light.ok && (light.value - 1.8).abs() < 1e-9, "{light:?}");
    assert!(!judged([200.0, 1.5, 0.0])[0].ok);
}

/// SKF BEAS 020052-2RS: 650 N/um, C 26 kN, C0 46.5 kN, preload 1650 N, 3400 r/min. On the screw axis its three checks stand
/// beside the nut's, C0 over the static safety 2 = 23 250 N.
#[test]
fn a_screw_bearing_brings_its_stiffness_and_its_ratings() {
    let entry = &machine_joint_kit::SCREW;
    let mut named_config = named(entry, &[("screw_bearing", "BEAS 020052-2RS")]);
    named_config.set_text("ratings.required_life_h = 20000.0").unwrap();
    let cfg = resolve(entry, &named_config).unwrap();
    has(&cfg, "screw.bearing_stiffness_n_m", 6.5e8);
    has(&cfg, "screw.bearing_preload_n", 1650.0);
    has(&cfg, "screw.bearing_max_speed_rpm", 3400.0);
    let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    let found = verdicts(&cfg, &load).unwrap();
    let limit = |check: &str| found.iter().find(|v| v.check == check).unwrap_or_else(|| panic!("{check}")).limit;
    assert_eq!(limit("screw-bearing-static"), 23_250.0);
    assert!((limit("screw-bearing-speed") - 3400.0).abs() < 1e-6);
    assert_eq!(limit("screw-bearing-life"), 20_000.0);
    let part = parts_list(entry, &named_config, &cfg).unwrap();
    assert_eq!(part.iter().find(|p| p.kind == "screw_bearing").unwrap().count, 1.0);
}

/// Certex 6 mm 6x19M-FC of 1770 N/mm2: 12.9 mm2 at the 80 kN/mm2 of a fibre core: EA 1.032 MN, 0.13 kg/m, 19.6 kN, over
/// the crane's safety 4.5 4355.6 N. With a steel core (6x19M-WSC, 1960): 15 mm2 at 100 kN/mm2, 1.5 MN. The cable robot
/// takes one too, the screw axis has none.
#[test]
fn a_wire_rope_brings_its_stiffness_weight_and_breaking_load() {
    let entry = &machine_overhead_crane::ENTRY;
    let cfg = resolved(entry, &[("rope", "S14-6-1770")]);
    has(&cfg, "rope.ea_n", 1.032e6);
    has(&cfg, "rope.mass_per_m_kg_m", 0.13);
    let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    let tension = verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "rope-max-tension").unwrap();
    assert!((tension.limit - 19_600.0 / 4.5).abs() < 1e-6 && tension.ok, "{tension:?}");
    has(&resolved(entry, &[("rope", "S33-6-1960")]), "rope.ea_n", 1.5e6);
    let robot = sim_machines::find("cable-planar").unwrap();
    has(&resolved(robot, &[("rope", "SS-2-1570")]), "cable.breaking_load_n", 2440.0);
    assert_eq!(refusal(&machine_joint_kit::SCREW, &[("rope", "S14-6-1770")]).0, "error-config-part-no-place");
}

/// Festo EMMT-ST-57-M: 1.12 N m held at 6.6 A: kt = 0.169697 N m/A; Ke 13.1 mV min per phase (RMS): sqrt(2) x 0.125096 =
/// 0.176912 V s; 0.17 ohm, Lq 0.5 mH, 50 teeth, 48 V, 0.03e-3 kg m2; the drive at the rated 5.4 A. The detent torque is the
/// config's share of the holding torque, 0.04 / (0.318 x 3.96) x 1.12 = 0.035576 N m.
#[test]
fn a_stepper_motor_of_the_catalogue_runs_the_belt_axis() {
    let entry = file("stepper-axis.toml");
    let config = named(entry, &[("motor", "EMMT-ST-57-M")]);
    let cfg = resolve(entry, &config).unwrap();
    for (key, value) in [
        ("motor.torque_constant_nm_a", 0.169697),
        ("drive.back_emf_constant_v_s_rad", 0.176912),
        ("motor.resistance_ohm", 0.17),
        ("motor.inductance_h", 0.5e-3),
        ("motor.rotor_teeth", 50.0),
        ("motor.rotor_inertia_kgm2", 0.03e-3),
        ("motor.rated_current_a", 6.6),
        ("drive.stepper_current_a", 5.4),
        ("drive.bus_voltage_v", 48.0),
        ("drive.max_speed_rad_s", 2600.0 * PI / 30.0),
        ("motor.detent_torque_nm", 0.035576),
    ] {
        has(&cfg, key, value);
    }
    // The torque at speed is the maker's curve (0.47 N m at 1915 r/min), where the circuit alone still gives the full
    // 0.169697 x 5.4 = 0.916 N m; at standstill the drive's current holds it below the curve's 1.1 N m.
    let p = DriveParams::from_config(&cfg, 62.5e-6, 125.0e-6).unwrap();
    let Motor::Stepper(stepper) = &p.motor else { panic!("a stepper") };
    let speed = 1915.0 * PI / 30.0;
    assert!((stepper.pull_out(&p, speed, 48.0) - 0.9164).abs() < 1e-3);
    assert!(
        (stepper.torque_curve(&p, speed, 48.0).1 - 0.47).abs() < 2e-3,
        "{:?}",
        stepper.torque_curve(&p, speed, 48.0)
    );
    assert!((stepper.torque_curve(&p, 0.0, 48.0).1 - 0.9164).abs() < 1e-3);
    // The file's drive, 4.2 A, is too small for the motor's 5.4 A and the verdict says so; with one of 6 A all pass.
    let load = analyse_cycle(&mut Sim::new(entry, &config).unwrap()).unwrap();
    let failed =
        |cfg: &Config| verdicts(cfg, &load).unwrap().into_iter().filter(|v| !v.ok).map(|v| v.check).collect::<Vec<_>>();
    assert_eq!(failed(&cfg), ["drive-current"]);
    let mut driven = cfg.clone();
    driven.set_text("ratings.drive_rated_current_a = 6.0").unwrap();
    assert!(failed(&driven).is_empty(), "{:?}", failed(&driven));
    // With its brake: 0.0324e-3 kg m2 and 1.3 N m; an EMMS-ST has no curve, and the list says what is estimated.
    let mut braked = config.clone();
    braked.set_text("parts.motor_brake = true").unwrap();
    let braked = resolve(entry, &braked).unwrap();
    has(&braked, "motor.rotor_inertia_kgm2", 0.0324e-3);
    let config = named(entry, &[("motor", "EMMS-ST-57-M")]);
    let cfg = resolve(entry, &config).unwrap();
    assert!(cfg.get("motor.pull_out_speed_rad_s").is_err());
    let list = parts_list(entry, &config, &cfg).unwrap();
    assert_eq!((list[0].table, list[0].mass_kg), ("festo/stepper_motors.csv", Some(1.1)));
    assert!(list[0].estimated.contains(&"motor-pull-out") && list[0].estimated.contains(&"motor-detent"));
}

/// The same motor behind a drive that closes its loops: up to its printed 1.1 N m (6.48 A of its 8 A), over the maker's curve
/// without field weakening (0.47 N m at 1915 r/min, nothing past 2600) or with it (0.6 N m at 1999 r/min, 0.242 at 3782). The
/// d-q model alone gives more at speed, as the open loop's circuit does.
#[test]
fn a_closed_loop_stepper_of_the_catalogue_has_the_makers_two_curves() {
    let entry = file("stepper-servo-axis.toml");
    let curve = |weakening: bool, rpm: f64| {
        let mut config = entry.config();
        config.set_text(&format!("effects.field_weakening = {weakening}")).unwrap();
        let cfg = resolve(entry, &config).unwrap();
        has(&cfg, "drive.peak_torque_nm", 1.1);
        DriveParams::from_config(&cfg, 62.5e-6, 125.0e-6).unwrap().torque_curve(rpm * PI / 30.0).1
    };
    for (weakening, rpm, torque) in [
        (false, 0.0, 1.1),
        (false, 1915.0, 0.47),
        (false, 2600.0, 0.0),
        (true, 0.0, 1.1),
        (true, 1999.0, 0.6),
        (true, 3782.0, 0.242),
    ] {
        let found = curve(weakening, rpm);
        assert!((found - torque).abs() < 2e-3, "{found} N m at {rpm} r/min, field weakening {weakening}");
    }
}

/// Siemens 1LE1003-0EB4: 1.5 kW, 1445 r/min, 10 N m, 3.15 A, breakdown 3.6. At its rated slip the simulator's machine gives the
/// rated 1500 / 151.32 = 9.913 N m within 2 % and draws the printed 3.15 A within 5 %; its breakdown torque is 3.6 x 9.913 =
/// 35.7 N m within 2 %. It lifts what the shipped motor lifts.
#[test]
fn an_induction_motor_by_its_name_plate_gives_the_plates_torques() {
    let entry = file("induction-lift.toml");
    let config = named(entry, &[("motor", "1LE1003-0EB4")]);
    let cfg = resolve(entry, &config).unwrap();
    has(&cfg, "motor.rotor_inertia_kgm2", 0.0049);
    has(&cfg, "motor.pole_pairs", 2.0);
    has(&cfg, "drive.rated_torque_nm", 10.0);
    has(&cfg, "motor.rated_current_a", 3.15);
    let p = DriveParams::from_config(&cfg, 62.5e-6, 125.0e-6).unwrap();
    let Motor::Induction(motor) = &p.motor else { panic!("an induction motor") };
    let (u, w) = (400.0 * (2.0f64 / 3.0).sqrt(), 100.0 * PI);
    let x = motor.steady(p.resistance, [0.0, u], w, 2.0 * 1445.0 * PI / 30.0);
    let torque = motor.torque(&x);
    assert!((torque / 9.913 - 1.0).abs() < 0.02, "{torque} N m at the rated slip");
    let current = motor.currents(&x).0;
    let rms = current[0].hypot(current[1]) / 2f64.sqrt();
    assert!((rms / 3.15 - 1.0).abs() < 0.05, "{rms} A at the rated slip");
    let breakdown = motor.breakdown(p.resistance, u, w);
    assert!((breakdown / 35.7 - 1.0).abs() < 0.02, "{breakdown} N m");
    // With the iron loss off all of the printed losses are the windings': the plate's own circuit.
    let mut plain = config.clone();
    plain.set_text("effects.iron_loss = false").unwrap();
    let c = induction_circuit("1LE1003-0EB4").unwrap();
    has(&resolve(entry, &plain).unwrap(), "motor.magnetizing_inductance_h", c.magnetizing / w);
    let load = analyse_cycle(&mut Sim::new(entry, &config).unwrap()).unwrap();
    let failed: Vec<_> = verdicts(&cfg, &load).unwrap().into_iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
}

/// A motor of another kind than the config's is refused with the kind it needs, both ways.
#[test]
fn a_motor_goes_only_into_a_config_of_its_kind() {
    for (machine, article, kind) in [
        ("stepper-axis.toml", "1LE1003-0EB4", "induction"),
        ("induction-lift.toml", "EMMT-ST-57-M", "stepper"),
        ("single-axis.toml", "EMMT-ST-57-M", "stepper"),
        ("stepper-axis.toml", "1FK2205-2AF", "stepper"),
    ] {
        let (key, detail) = refusal(file(machine), &[("motor", article)]);
        assert_eq!(key, "error-config-part-no-place", "{machine} {article}");
        assert!(detail.contains(&format!("motor.kind = \"{kind}\"")), "{detail}");
    }
}

/// `siemens/motor_bearings_1fk2.csv`: 1000 N at 1500 r/min for 25000 h, C = 1000 (25000 x 60 x 1500 / 10^6)^(1/3) = 13104 N, comes
/// with every 1FK2205 and with no other motor.
#[test]
fn a_1fk2205_brings_the_rating_of_its_bearings() {
    let key = "ratings.motor_bearing_load_rating_n";
    let mut cfg = machine_joint_kit::SCREW.config();
    assert!(cfg.get(key).is_err());
    apply_motor(&mut cfg, "1FK2104-4AF", "400v").unwrap();
    assert!(cfg.get(key).is_err());
    apply_motor(&mut cfg, "1FK2205-2AF", "400v").unwrap();
    has(&cfg, key, 1000.0 * (25_000.0f64 * 60.0 * 1500.0 / 1e6).cbrt());
}

/// One motor of a machine takes its own coupling (`[parts.<id>]`): the Z drive of the screw portal, ratio 1; a pinion there is
/// refused, as it is the machine's.
#[test]
fn one_motor_takes_its_own_coupling() {
    let entry = file("screw-portal.toml");
    let mut text = entry.config().to_text().unwrap().parse::<toml::Table>().unwrap();
    let mut own = toml::Table::new();
    own.insert("coupling".into(), "ROBA-ES-14-98ShA".into());
    text["parts"].as_table_mut().unwrap().insert("mz".into(), own.into());
    let config = Config::parse(&toml::to_string(&text).unwrap()).unwrap();
    let cfg = resolve(entry, &config).unwrap();
    let mz = motor_config(&cfg, "mz").unwrap();
    has(&mz, "gearbox.stiffness_nm_rad", 120.0);
    let other = cfg.f64("gearbox.stiffness_nm_rad").unwrap();
    assert_eq!(other, entry.config().f64("gearbox.stiffness_nm_rad").unwrap());
    let list = parts_list(entry, &config, &cfg).unwrap();
    assert_eq!(list.iter().filter(|p| p.kind == "coupling").map(|p| p.count).collect::<Vec<_>>(), [1.0]);
    let mut wrong = text.clone();
    wrong["parts"]["mz"].as_table_mut().unwrap().insert("pinion".into(), "PK1-2-22H-090".into());
    let wrong = Config::parse(&toml::to_string(&wrong).unwrap()).unwrap();
    assert!(motor_config(&wrong, "mz").unwrap_err().detail().contains("parts.mz.pinion"));
    // The shared brake's rotor is in the shared motor's inertia: a brake of its own on that same motor would be a second
    // one, so it is refused.
    let mut two = text.clone();
    two["parts"].as_table_mut().unwrap().insert("brake".into(), "ROBA-stop-M-8-891.10".into());
    two["parts"]["mz"].as_table_mut().unwrap().insert("brake".into(), "ROBA-stop-M-16-891.10".into());
    let two = Config::parse(&toml::to_string(&two).unwrap()).unwrap();
    let refused = resolve(entry, &two).unwrap_err();
    assert_eq!(refused.key(), "error-config-part-no-place");
    assert!(refused.detail().contains("parts.mz.motor"), "{}", refused.detail());
}

/// The search tries every pinion on the rack axis, the passing ones first, the lightest at the top; and every stepper of the
/// catalogue on the stepper axis, once however many supplies are asked for.
#[test]
fn the_searches_find_pinions_and_steppers() {
    let entry = &machine_joint_kit::RACK;
    let found = search_elements(entry, &entry.config(), "pinion").unwrap();
    assert_eq!(found.len(), element_names("pinion").len());
    let passing = found.iter().take_while(|c| c.passes()).count();
    assert!(passing > 0 && found[passing..].iter().all(|c| !c.passes()), "{passing}");
    let masses: Vec<f64> = found[..passing].iter().map(|c| c.mass_kg.unwrap_or(0.0)).collect();
    assert!(masses.windows(2).all(|m| m[0] <= m[1]), "{masses:?}");
    assert!(found.iter().all(|c| c.maker == "neugart"));
    assert!(search_elements(entry, &entry.config(), "motor").is_err());
    // The bearings share one run of the cycle: each has the verdicts it gets in a run of its own.
    let entry = file("stepper-axis.toml");
    let found = search_elements(entry, &entry.config(), "bearing").unwrap();
    let values = |v: &[Verdict]| v.iter().map(|v| (v.check, v.value, v.limit)).collect::<Vec<_>>();
    for c in found.iter().filter(|c| c.refused.is_empty()).step_by(100) {
        let config = named(entry, &[("bearing", &c.name)]);
        let load = analyse_cycle(&mut Sim::new(entry, &config).unwrap()).unwrap();
        assert_eq!(
            values(&c.verdicts),
            values(&verdicts(&resolve(entry, &config).unwrap(), &load).unwrap()),
            "{}",
            c.name
        );
    }
    let entry = file("stepper-axis.toml");
    let options = sim_components::catalog::Options::default();
    let found = search(entry, &entry.config(), &["230v", "400v"], &|a| a.starts_with("EMMT"), &options).unwrap();
    assert_eq!(found.len(), 7);
    assert!(found[0].passes(), "{:?}", found[0].tightest());
}

/// A motor search keeps the config's named brake on each candidate: the 1FK2104-4AF's own rotor and the ROBA-stop-M 8's
/// 0.067e-3 kg m2 and 12.8 N m. `resolve_but`, which the command line's search starts from, leaves the brake named and its
/// values out, so that they are not added twice.
#[test]
fn a_named_brake_stays_on_the_motors_of_a_search() {
    let entry = &machine_joint_kit::SCREW;
    let config = named(entry, &[("brake", "ROBA-stop-M-8-891.10")]);
    let base = resolve_but(entry, &config, "brake").unwrap();
    let own = entry.config();
    has(&base, "motor.rotor_inertia_kgm2", own.f64("motor.rotor_inertia_kgm2").unwrap());
    assert_eq!(resolve(entry, &base).unwrap().to_text().unwrap(), resolve(entry, &config).unwrap().to_text().unwrap());
    let options = sim_components::catalog::Options::default();
    let mut bare = own.clone();
    apply_motor(&mut bare, "1FK2104-4AF", "400v").unwrap();
    let rotor = bare.f64("motor.rotor_inertia_kgm2").unwrap();
    for from in [&config, &base] {
        let found = search(entry, from, &["400v"], &|a| a == "1FK2104-4AF", &options).unwrap();
        let cfg = resolve(entry, &candidate_config(entry, from, &found[0]).unwrap()).unwrap();
        has(&cfg, "motor.rotor_inertia_kgm2", rotor + 0.067e-3);
        has(&cfg, "motor.brake_torque_nm", 12.8);
    }
}

/// Optibelt ZRS 26 teeth 5M for belts of 25 mm: 41.38 mm pitch diameter, 0.300 kg: r = 20.69 mm, J = 0.300 * 0.02069^2 / 2 =
/// 6.4211e-5 kg m2, 13 teeth in mesh. One for a belt of 9 mm does not take the axis's 25 mm, and an 8M not its pitch of 5 mm.
#[test]
fn a_pulley_brings_its_radius_and_its_inertia() {
    let entry = &machine_single_axis::ENTRY;
    let cfg = resolved(entry, &[("pulley", "ZRS-26-5M-25")]);
    has(&cfg, "geometry.pulley_radius_m", 0.02069);
    has(&cfg, "pulley.inertia_kgm2", 6.4211e-5);
    has(&cfg, "ratings.belt_teeth_in_mesh", 13.0);
    Sim::new(entry, &cfg).unwrap();
    let list = parts_list(entry, &named(entry, &[("pulley", "ZRS-26-5M-25")]), &cfg).unwrap();
    assert_eq!((list[0].table, list[0].count, list[0].mass_kg), ("optibelt/timing_pulleys.csv", 1.0, Some(0.3)));
    assert_eq!(list[0].estimated, ["pulley-inertia", "pulley-profile"]);
    assert!(refusal(entry, &[("pulley", "ZRS-26-5M-9")]).1.contains("ratings.belt_width_mm = 25, 9"));
    assert!(refusal(entry, &[("pulley", "ZRS-40-8M-30")]).1.contains("belt.tooth_pitch_m = 0.005, 0.008"));
    assert_eq!(refusal(&machine_joint_kit::SCREW, &[("pulley", "ZRS-26-5M-25")]).0, "error-config-part-no-place");
}

/// The safety study with a deTec4 of 0.6 m and 14 mm (13 ms, 1.53e-8 per hour) and a 3SK1121-1AB40 (40 ms, 2.5e-9 per hour) in
/// the place of 15 and 30 ms: 13 + 40 - 45 = 8 ms more of stopping time, and at 14 mm S = K T with K = 2 m/s below 0.5 m, 1.6 above.
/// The scanner of 9 m: 90 ms, the supplement of 0.1 m, and 30 mm as its finest resolution.
#[test]
fn a_protective_device_and_a_relay_go_into_the_safety_study() {
    use sim_components::practice::{How, Study, study};
    let entry = &machine_single_axis::ENTRY;
    let how = How { stops: 0, worst: false, samples: 0, seed: 1 };
    let of = |parts: &[(&str, &str)], what: Study, row: &str, of: &str| {
        let cfg = named(entry, parts);
        study(entry, &cfg, &cfg, what, how).unwrap().get(row, of).unwrap_or_else(|| panic!("{row}, {of}")).value
    };
    let parts = [("safety_device", "C4P-SA06011A00+C4P-EA06011C00"), ("safety_relay", "3SK1121-1AB40")];
    let time = |parts: &[(&str, &str)]| of(parts, Study::Safety, "total_stopping_time", "");
    assert!((of(&parts, Study::Safety, "device_response", "") - 0.013).abs() < 1e-12);
    assert!((of(&parts, Study::Safety, "controller_response", "") - 0.040).abs() < 1e-12);
    assert!((time(&parts) - time(&[]) - 0.008).abs() < 1e-9, "{} {}", time(&parts), time(&[]));
    assert!((of(&parts, Study::Performance, "dangerous_failures", "input PL e") - 1.53e-8).abs() < 1e-14);
    assert!((of(&parts, Study::Performance, "dangerous_failures", "logic PL e") - 2.5e-9).abs() < 1e-15);
    // The distance rests on the fastest setting and a typical time, and says so; without the parts there is nothing to say.
    let said = |parts: &[(&str, &str)]| {
        let cfg = named(entry, parts);
        let notes = study(entry, &cfg, &cfg, Study::Safety, how).unwrap().notes;
        notes
            .into_iter()
            .filter(|n| ["safety-device-fastest", "safety-relay-typical"].contains(&n.0))
            .collect::<Vec<_>>()
    };
    let wanted = [("safety-device-fastest", parts[0].1.into()), ("safety-relay-typical", parts[1].1.into())];
    assert_eq!(said(&parts), wanted);
    assert_eq!(said(&[]), []);
    let cfg = resolved(entry, &[("safety_device", "MICS3-AAAZ90AZ1P01")]);
    assert_eq!(cfg.get("safety.device").unwrap().as_str(), Some("scanner"));
    has(&cfg, "safety.device_response_s", 0.09);
    has(&cfg, "safety.supplement_z_m", 0.1);
    has(&cfg, "safety.detection_capability_m", 0.03);
    // A coarser setting of the config's within the scanner's own stays.
    let mut own = named(entry, &[("safety_device", "MICS3-AAAZ90AZ1P01")]);
    set_config_text(entry, &mut own, "safety.detection_capability_m = 0.07").unwrap();
    has(&resolve(entry, &own).unwrap(), "safety.detection_capability_m", 0.07);
}

/// Every key of `[parts]` has a table with names, each name is one of one table only, and every name is a part the machine
/// that has a place for it takes or refuses with a reason: none is unknown.
#[test]
fn every_name_of_every_kind_is_known() {
    assert_eq!(PART_KEYS[7..], ELEMENTS.map(|e| e.key));
    for (kind, count) in [
        ("coupling", 52),
        ("brake", 22),
        ("pinion", 28),
        ("rack", 16),
        ("valve", 35),
        ("cup", 53),
        ("ejector", 16),
        ("bearing", 302),
        ("chain", 47),
        ("scale", 21),
        ("cable_chain", 1387),
        ("buffer", 40),
        ("screw_bearing", 46),
        ("rope", 87),
        ("pulley", 141),
        ("safety_device", 29),
        ("safety_relay", 10),
    ] {
        let mut names = element_names(kind);
        assert_eq!(names.len(), count, "{kind}");
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), count, "{kind}: a name twice");
    }
}

/// A config with a part's values in it is one the program takes: each key a part brings is one a file may have. Python
/// checks it after each part set, and a config found by a search is written so. (A cup and an ejector bring no key.)
#[test]
fn what_a_part_brings_a_config_file_may_have() {
    let mut taken = Vec::new();
    for entry in [
        &machine_joint_kit::SCREW,
        &machine_joint_kit::RACK,
        file("pneumatic-axis.toml"),
        file("stepper-axis.toml"),
        file("t-gantry.toml"),
        &machine_overhead_crane::ENTRY,
    ] {
        let elements =
            ELEMENTS.iter().flat_map(|e| element_names(e.key).into_iter().take(60).map(|name| (e.key, name)));
        for (kind, name) in elements.chain([("gearbox", "SP100-05-20")]) {
            let Ok(cfg) = resolve(entry, &named(entry, &[(kind, name)])) else { continue };
            let read = load_config(entry, &cfg.to_text().unwrap());
            assert!(read.is_ok(), "{} with the {kind} {name}: {:?}", entry.id, read.err());
            taken.push(kind);
        }
    }
    taken.sort_unstable();
    taken.dedup();
    assert_eq!(
        taken,
        [
            "bearing",
            "brake",
            "buffer",
            "cable_chain",
            "chain",
            "coupling",
            "gearbox",
            "pinion",
            "pulley",
            "rack",
            "rope",
            "safety_device",
            "safety_relay",
            "scale",
            "screw_bearing",
            "valve"
        ]
    );
}
