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
