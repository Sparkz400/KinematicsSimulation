//! A company's own parts over the catalogue (`catalog::use_directories`). Its own test binary: an accepted folder holds for
//! the whole process, so the refusals come first, in one test.

use sim_components::catalog::{
    PriceList, apply_motor, motor_articles_for, own_prices, paired_drive, parts_list, resolve, supplies,
    use_directories,
};
use std::path::PathBuf;

const MOTORS: &str = "part_number,line_voltage_v,static_torque_nm,stall_current_a,rated_torque_nm,rated_current_a,\
    rated_speed_rad_s,max_torque_nm,max_current_a,max_speed_rad_s,torque_constant_nm_a,rotor_inertia_kgm2,mass_kg,\
    paired_drive\n\
    HM-40,400,2.0,2.0,1.8,1.9,314.159,6.0,6.5,500.0,1.0,0.00004,2.4,HD-3\n";
const DRIVES: &str =
    "part_number,line_voltage_v,axes,rated_output_current_a,max_output_current_a\nHD-3,400,1,3.0,9.0\n";

/// A table with the first row of the catalogue's `like`, its part number begun with "own-", its maker "house" and `changes` (column, value) made.
fn row_like(like: &str, changes: &[(&str, &str)]) -> String {
    let table = std::fs::read_to_string(format!("{}/../../catalog/{like}", env!("CARGO_MANIFEST_DIR"))).unwrap();
    let (header, first) = (table.lines().next().unwrap(), table.lines().nth(1).unwrap());
    let mut fields: Vec<String> = first.split(',').map(String::from).collect();
    let at = |column: &str| header.split(',').position(|c| c == column).unwrap_or_else(|| panic!("{like}: {column}"));
    // A gearbox's row is named by its size, and has no maker of its own.
    if header.starts_with("part_number,vendor,") {
        fields[0].insert_str(0, "own-");
        fields[1] = "house".into();
    }
    changes.iter().for_each(|(column, value)| fields[at(column)] = value.to_string());
    format!("{header}\n{}\n", fields.join(","))
}

/// The machine elements and motors of `[parts]`, each with a change its check refuses: (own file, the catalogue's table, the
/// column, a wrong value). "" is a value the simulator needs; the others contradict the row's own physics.
const ELEMENTS: [(&str, &str, &str, &str); 21] = [
    ("couplings.csv", "mayr/couplings.csv", "max_torque_nm", "1"),
    ("holding_brakes.csv", "mayr/holding_brakes.csv", "inertia_kgm2", ""),
    ("pinions_x.csv", "neugart/pinions_pk1.csv", "pitch_diameter_m", "0.5"),
    ("racks.csv", "neugart/racks.csv", "module_m", ""),
    ("valves.csv", "festo/valves.csv", "critical_pressure_ratio", "0.97"),
    ("suction_cups.csv", "festo/suction_cups.csv", "holding_force_n", "3400"),
    ("vacuum_generators.csv", "festo/vacuum_generators.csv", "max_suction_flow_m3_s", ""),
    ("deep_groove_bearings.csv", "schaeffler/deep_groove_bearings.csv", "bore_m", "5"),
    ("roller_chains.csv", "iwis/roller_chains.csv", "min_tensile_strength_n", ""),
    ("linear_encoders.csv", "heidenhain/linear_encoders.csv", "measuring_step_m", "0.001"),
    ("cable_chains.csv", "igus/cable_chains.csv", "outer_width_m", "0.002"),
    ("shock_absorbers.csv", "ace/shock_absorbers.csv", "min_effective_mass_kg", "5000"),
    ("screw_bearings.csv", "skf/screw_bearings.csv", "axial_stiffness_n_m", ""),
    ("wire_ropes.csv", "certex/wire_ropes.csv", "min_breaking_force_n", "90000"),
    ("electric_cylinders.csv", "festo/electric_cylinders.csv", "max_input_torque_nm", "0.1"),
    ("safety_devices.csv", "sick/safety_devices.csv", "response_time_s", "11"),
    ("safety_relays.csv", "siemens/safety_relays.csv", "pfh_per_h", ""),
    ("timing_pulleys.csv", "optibelt/timing_pulleys.csv", "pitch_diameter_m", "0.0382"),
    ("worm_gearboxes.csv", "wittenstein/worm_gearboxes.csv", "efficiency_full_load", "93"),
    ("stepper_motors.csv", "festo/stepper_motors.csv", "phase_resistance_ohm", ""),
    ("induction_motors_x.csv", "siemens/induction_motors_1le1003.csv", "rated_power_w", "75000"),
];

/// Own rows are held to the catalogue's schema and plausibility, each refusal with its file and line; the accepted ones are
/// a supply of their own, are found by their part number, replace the catalogue's row of the same key, and are marked in
/// the parts list.
#[test]
fn own_parts_are_checked_and_stand_over_the_catalogues() {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("catalog-own");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("house")).unwrap();
    let refused = |file: &str, text: &str, says: &[&str]| {
        let path = dir.join(file);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, text).unwrap();
        let error = use_directories(None, Some(&dir)).unwrap_err();
        std::fs::remove_file(&path).unwrap();
        for part in says {
            assert!(error.detail().contains(part), "{part}: {}", error.detail());
        }
    };
    let motors = "house/motors_hm.csv";
    refused("house/motor.csv", MOTORS, &["house/motor.csv", "motors_"]);
    refused("ho-use/motors_hm.csv", MOTORS, &["a-z"]);
    refused("siemens/motors_new.csv", MOTORS, &["siemens/motors_new.csv"]);
    refused(motors, &MOTORS.replace("mass_kg", "weight_kg"), &["weight_kg"]);
    refused(motors, &MOTORS.replace("part_number,", "").replace("HM-40,", ""), &["part_number"]);
    refused(motors, &MOTORS.replace(",HD-3", ""), &["line 2", "13 fields"]);
    refused(motors, &MOTORS.replace("0.00004", "-0.00004"), &["line 2", "rotor_inertia_kgm2 = -0.00004", "kg m2"]);
    refused(motors, &MOTORS.replace("0.00004", "nan"), &["rotor_inertia_kgm2 = nan"]);
    refused(motors, &MOTORS.replace("0.00004", ""), &["rotor_inertia_kgm2"]);
    // 3000 r/min written where rad/s belong, above the highest speed; a torque in N cm; a drive no table has.
    refused(motors, &MOTORS.replace("314.159", "3000"), &["rated_speed_rad_s = 3000"]);
    refused(motors, &MOTORS.replace(",2.0,2.0,1.8,", ",200,2.0,1.8,"), &["max_torque_nm = 6"]);
    refused(motors, MOTORS, &["HM-40", "paired_drive = HD-3"]);
    let row = MOTORS.lines().nth(1).unwrap();
    refused(motors, &format!("{MOTORS}{row}\n"), &["line 3", "HM-40"]);
    refused("house/drives_hd.csv", &DRIVES.replace("9.0", "2.0"), &["max_output_current_a = 2"]);
    for (file, like, column, wrong) in ELEMENTS {
        refused(&format!("house/{file}"), &row_like(like, &[(column, wrong)]), &[file, column]);
    }
    std::fs::remove_dir_all(dir.join("ho-use")).ok();
    std::fs::remove_dir_all(dir.join("siemens")).ok();
    assert!(use_directories(None, Some(&dir)).is_err(), "a folder without a table");
    assert_eq!(supplies(), sim_components::catalog::SUPPLIES, "nothing of a refused folder is kept");

    std::fs::create_dir_all(dir.join("house")).unwrap();
    std::fs::create_dir_all(dir.join("beckhoff")).unwrap();
    std::fs::write(dir.join(motors), MOTORS).unwrap();
    std::fs::write(dir.join("house/drives_hd.csv"), DRIVES).unwrap();
    // The catalogue's first motor of that table, with another rotor.
    let table = include_str!("../../../catalog/beckhoff/motors_am8000.csv");
    let (header, first) = (table.lines().next().unwrap(), table.lines().nth(1).unwrap());
    let place = header.split(',').position(|c| c == "rotor_inertia_kgm2").unwrap();
    let mut fields: Vec<&str> = first.split(',').collect();
    let braked = header.split(',').position(|c| c == "rotor_inertia_with_brake_kgm2").unwrap();
    (fields[place], fields[braked]) = ("0.000123", "");
    std::fs::write(dir.join("beckhoff/motors_am8000.csv"), format!("{header}\n{}\n", fields.join(","))).unwrap();
    for (file, like, ..) in ELEMENTS {
        std::fs::write(dir.join("house").join(file), row_like(like, &[])).unwrap();
    }
    std::fs::write(dir.join("prices.csv"), "part_number,price,currency,date\nHM-40,410,EUR,2026-12-01\n").unwrap();
    use_directories(None, Some(&dir)).unwrap();

    assert_eq!(supplies().last(), Some(&"house-400v"));
    assert_eq!(motor_articles_for("house-400v"), ["HM-40"]);
    assert_eq!(paired_drive("HM-40", "house-400v"), "HD-3");
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = entry.config();
    apply_motor(&mut cfg, "HM-40", "house-400v").unwrap();
    assert_eq!(cfg.f64("motor.rotor_inertia_kgm2").unwrap(), 0.00004);

    let supply = format!("beckhoff-{}v", fields[header.split(',').position(|c| c == "line_voltage_v").unwrap()]);
    let count = motor_articles_for(&supply).iter().filter(|a| **a == fields[0]).count();
    assert_eq!(count, 1, "the own row in place of the catalogue's, not beside it");
    let mut cfg = entry.config();
    apply_motor(&mut cfg, fields[0], &supply).unwrap();
    assert_eq!(cfg.f64("motor.rotor_inertia_kgm2").unwrap(), 0.000123);

    let mut named = entry.config();
    for set in ["parts.motor = \"HM-40\"", "parts.motor_supply = \"house-400v\"", "parts.drive = \"HD-3\""] {
        sim_components::set_config_text(entry, &mut named, set).unwrap();
    }
    let list = parts_list(entry, &named, &resolve(entry, &named).unwrap()).unwrap();
    assert_eq!(list[0].source(), "house/motors_hm.csv (own)");
    assert_eq!((list[0].maker(), list[0].mass_kg, list[1].own), ("house", Some(2.4), true));
    // An own coupling by name, the catalogue's first under another number: 17000 N m/rad.
    let screw = &machine_joint_kit::SCREW;
    let mut coupled = screw.config();
    sim_components::set_config_text(screw, &mut coupled, "parts.coupling = \"own-ROBA-DS-3\"").unwrap();
    let with = resolve(screw, &coupled).unwrap();
    assert_eq!(with.f64("gearbox.stiffness_nm_rad").unwrap(), 17_000.0);
    let coupling = parts_list(screw, &coupled, &with).unwrap().into_iter().find(|p| p.kind == "coupling").unwrap();
    assert_eq!((coupling.source().as_str(), coupling.own), ("house/couplings.csv (own)", true));
    let prices = PriceList::parse(own_prices().unwrap()).unwrap();
    assert_eq!((prices.of(&list[0]), prices.of(&list[1])), (Some(410.0), None));
    assert_eq!((prices.currency.as_str(), prices.date("HM-40")), ("EUR", "2026-12-01"));
}

#[test]
fn a_price_list_has_one_currency_and_real_days() {
    let key = |rows: &str| PriceList::parse(&format!("part_number,price,currency,date\n{rows}\n")).unwrap_err().1;
    assert_eq!(key("a,1,EUR,2026-12-01\nb,2,USD,2026-12-01"), "cli-error-prices-currency");
    assert_eq!(key("a,1,eur,2026-12-01"), "cli-error-prices-currency");
    for day in ["2026-02-29", "2026-13-01", "01.12.2026", "2026-1-01", ""] {
        assert_eq!(key(&format!("a,1,EUR,{day}")), "cli-error-prices-date", "{day}");
    }
    assert!(PriceList::parse("part_number,price,currency,date\na,1,EUR,2028-02-29\n").is_ok());
}

/// A screw axis with the coupling ROBA-DS-3 and an ESBF-BS-40-10P at 0.8 m of stroke, 1.237 + 0.8 * 4.7 = 4.997 kg. At 5 kg of
/// CO2 per kg of cylinder and 2.5 kg per coupling: 24.985 + 2.5 = 27.485 kg. A part without a figure leaves no sum and is
/// named, and so is one whose CO2 is given per kg but whose weight no table has (a drive).
#[test]
fn the_users_co2_figures_sum_up_and_a_missing_one_is_never_zero() {
    let entry = &machine_joint_kit::SCREW;
    let mut named = entry.config();
    for part in ["parts.coupling = \"ROBA-DS-3\"", "parts.axis = \"ESBF-BS-40-10P\""] {
        sim_components::set_config_text(entry, &mut named, part).unwrap();
    }
    let list = parts_list(entry, &named, &resolve(entry, &named).unwrap()).unwrap();
    let both = "part_number,price,co2_kg,co2_kg_per_kg\nROBA-DS-3,90,2.5,\nESBF-BS-40-10P,,,5\n";
    let given = PriceList::parse(both).unwrap();
    assert!((given.co2_total(&list).unwrap() - 27.485).abs() < 1e-9, "{:?}", given.co2_total(&list));
    assert_eq!(given.total(&list), Err(vec!["ESBF-BS-40-10P".to_string()]));
    let one = PriceList::parse("part_number,price,currency,date,co2_kg\nROBA-DS-3,,,,2.5\n").unwrap();
    assert_eq!(one.co2_total(&list), Err(vec!["ESBF-BS-40-10P".to_string()]));
    let mut drive = list[0].clone();
    (drive.name, drive.mass_kg) = ("ESBF-BS-40-10P".into(), None);
    assert_eq!(given.co2_kg(&drive), None);
    assert!(!PriceList::parse("part_number,price\nROBA-DS-3,90\n").unwrap().has_co2);
    let key =
        |text: &str| PriceList::parse(&format!("part_number,price,co2_kg,co2_kg_per_kg\n{text}\n")).unwrap_err().1;
    for wrong in ["a,1,0,", "a,1,-2,", "a,1,x,", "a,1,2,3"] {
        assert_eq!(key(wrong), "cli-error-prices-co2", "{wrong}");
    }
    // Without a price a line needs its CO2, and a price is still held to be one.
    assert_eq!(key("a,,,"), "cli-error-prices-value");
    assert_eq!(key("a,0,2,"), "cli-error-prices-value");
    assert_eq!(PriceList::parse("part_number,price,co2_kg_per_kg\na,1,2\n").unwrap_err().1, "cli-error-prices-header");
}
