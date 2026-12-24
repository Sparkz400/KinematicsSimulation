//! The two supply networks (`sim_components::networks`): which supply, fuses and cross-sections the 24 V side takes, what a
//! short circuit leaves of it, and the line with every axis at its highest power, against hand values. More of it is in
//! `practice.rs`, the formulas beside the code.

use sim_components::finding::{Finding, Findings};
use sim_components::{electrics, networks, set_config_text};
use sim_core::{Config, ConfigError};
use sim_machines::find;

/// The single axis' config with these settings. Its 24 V loads: controller 2 A, drive 1.2 A, brake 0.35 A held and 1.2 A as it
/// opens, valve 0.1 A, the rest 1 A.
fn config(settings: &[&str]) -> Config {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    // Without the runs that settle its warmth.
    cfg.set("effects.thermal_warm_start", false.into()).unwrap();
    settings.iter().for_each(|text| set_config_text(entry, &mut cfg, text).unwrap());
    cfg
}

fn study(settings: &[&str]) -> Result<Findings, ConfigError> {
    let cfg = config(settings);
    networks::study(find("single-axis").unwrap(), &cfg, &cfg)
}

fn row<'a>(found: &'a Findings, quantity: &str, of: &str) -> &'a Finding {
    found.get(quantity, of).unwrap_or_else(|| panic!("{quantity} {of}:\n{}", found.csv()))
}

/// A controller of 8 A behind 40 m needs 19.2 V of 24 V less 3 %, 23.28 V: V (23.28 - V) / R = 192 W. 4 mm^2 have R = 2 *
/// 0.02063 * 40 / 4 = 0.4126 ohm and leave 11.64 + sqrt(135.49 - 79.22) = 19.14 V, 6 mm^2 0.27507 ohm and 20.73 V. All loads
/// are 10.65 A: 2.65 beside the controller. A short circuit at its end, from the 20 A supply (23 A for long, 60 A for 25 ms):
/// a module set to 8 A holds it to 12 A, the 24 V stay, off after 0.1 s. A breaker C10 gets 57.35 A for a moment, not the
/// 150 A of its magnet, then 20.35 A, 20.35 * 0.27507 = 5.60 V for all: an hour, where the controller bridges 5 ms.
/// The brake takes 4 A as it opens: a module set to 3 A (4.5 A), a C1 (5 A), a B2 (6 A, a B1 has 3 A); its two cores of
/// 1.5 mm^2 over 10 m, 0.27507 ohm too, leave its coil of 6 ohm 23.28 * 6 / 6.27507 = 22.26 V.
/// The valve's 0.1 A behind 10 m of 0.75 mm^2, 0.55013 ohm: a short circuit takes 43.6 A, a B1's magnet needs 7.5: 15 ms.
#[test]
fn each_branch_has_its_fuse_its_cable_and_its_short_circuit() {
    let of = |protection: &str| {
        let loads = ["supply_24v.controller_a = 8.0", "supply_24v.controller_cable_m = 40.0"];
        study(&[loads[0], loads[1], "supply_24v.brake_opening_a = 4.0", protection]).unwrap()
    };
    let near = |found: &Findings, quantity: &str, of: &str, hand: f64| {
        let value = row(found, quantity, of).value;
        assert!((value - hand).abs() < 0.01, "{quantity} {of}: {value}, by hand {hand}\n{}", found.csv());
    };
    let module = of("supply_24v.protection = \"electronic\"");
    let b = of("supply_24v.protection = \"breaker-b\"");
    let c = of("supply_24v.protection = \"breaker-c\"");
    for (found, controller, brakes) in [(&module, 8.0, 3.0), (&b, 10.0, 2.0), (&c, 10.0, 1.0)] {
        near(found, "branch_fuse", "controller", controller);
        near(found, "branch_fuse", "brakes", brakes);
        near(found, "branch_section", "controller", 6.0);
        near(found, "branch_voltage", "controller", 20.733);
        near(found, "branch_voltage", "brakes", 22.2595);
    }
    near(&module, "short_24v_left", "controller", 24.0);
    near(&module, "short_24v_off", "controller", 0.1);
    assert_eq!(row(&module, "short_24v_off", "controller").limit, Some(5.0));
    near(&c, "short_24v_left", "controller", 5.598);
    near(&c, "short_24v_off", "controller", 3600.0);
    let off = row(&c, "short_24v_off", "controller");
    assert_eq!((off.limit, off.ok), (Some(0.005), Some(false)));
    near(&b, "short_24v_left", "valves", 24.0);
    assert_eq!(row(&b, "short_24v_off", "valves").value, 0.015);
}

/// Three phases have supplies of 20 A (30 A for 5 s) and 40 A (60 A). The loads are 4.65 A, 29.3 A as a brake of 25 A opens and
/// 30.3 A with one of 26 A. With 20 A of other loads they are 23.65 A, with 50 A more than any gives.
#[test]
fn the_supply_is_the_smallest_that_carries_all_and_opens_the_brakes() {
    let of = |text: &str| study(&[text]).unwrap();
    let missing = |f: &Findings| f.notes.iter().any(|n| n.0 == "networks-no-supply");
    for (text, rated, steady, peak) in [
        ("supply_24v.brake_opening_a = 25.0", 20.0, 4.65, 29.3),
        ("supply_24v.brake_opening_a = 26.0", 40.0, 4.65, 30.3),
        ("supply_24v.other_a = 20.0", 40.0, 23.65, 24.5),
        ("supply_24v.other_a = 50.0", 40.0, 53.65, 54.5),
    ] {
        let found = of(text);
        let supply = found.rows.iter().find(|r| r.quantity == "supply_24v").unwrap();
        assert!(supply.value == rated && (supply.limit.unwrap() - steady).abs() < 1e-9, "{text}: {supply:?}");
        assert!((row(&found, "supply_24v_peak", "").value - peak).abs() < 1e-9, "{text}\n{}", found.csv());
        assert_eq!(missing(&found), steady > rated, "{text}");
    }
}

/// Every axis at its highest power P at once: the line's current is that of P, the drives' losses and the other 200 W, over
/// sqrt(3) 400 V 0.65, and the link's voltage V, below the U it has without load, solves V (U - V) / R = P,
/// with R the cable's 2 * 0.02063 * 20 m / A and 3 / pi of the reactance 230.94 V / 10 kA. The breaker opens at five times
/// its rated current. One axis' way until it stands is the tool's.
#[test]
fn the_line_with_every_axis_at_its_highest_power() {
    let entry = find("single-axis").unwrap();
    let cfg = config(&[]);
    let (found, feed) = (study(&[]).unwrap(), electrics::study(entry, &cfg, &cfg).unwrap());
    let current = row(&found, "line_current", "all-axes");
    let power = current.value * 3f64.sqrt() * 400.0 * 0.65 - row(&feed, "drive_loss", "").value - 200.0;
    let mut with = cfg.clone();
    with.set("effects.dc_link", true.into()).unwrap();
    let open = sim_components::Sim::new(entry, &with).unwrap().control.drive_params().bus_voltage;
    let ohm =
        2.0 * 0.02063 * 20.0 / row(&feed, "supply_cable_section", "").value + 3.0 / std::f64::consts::PI * 0.023094;
    let volts = row(&found, "link_lowest", "all-axes").value;
    assert!(
        power > 10.0 && volts < open && (volts * (open - volts) / ohm / power - 1.0).abs() < 1e-3,
        "{power} W, {open} V, {volts} V"
    );
    assert_eq!(current.limit, Some(5.0 * row(&feed, "fuse", "").value));
    let way = row(&found, "outage_way", "").value;
    assert!(way > 0.0 && (row(&found, "outage_axis_way", "x").value - way).abs() < 1e-12, "{}", found.csv());
    // More than the whole voltage is no dip, nor is one longer than the longest stop looked at.
    for (text, key) in [("mains.dip_share = 1.1", "mains.dip_share"), ("mains.dip_s = 10.1", "mains.dip_s")] {
        assert_eq!(study(&[text]).unwrap_err().detail(), key);
    }
}
