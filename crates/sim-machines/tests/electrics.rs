//! The study from the motor back to the cabinet (`sim_components::electrics`): the supply's breaker, cable and short circuit,
//! and the cabinet's cooling, against hand values. Written for what the mutation run of 24 December 2026 found that no test
//! noticed; the motors' cables are in `practice.rs`, the tables beside the code.

mod hand;

use sim_components::finding::{Finding, Findings};
use sim_components::{electrics, set_config_text};
use sim_core::{Config, ConfigError};
use sim_machines::find;

/// The single axis' study with these settings, without the runs that settle its warmth; `drive` names its drive.
fn study(settings: &[&str], drive: &str) -> Result<Findings, ConfigError> {
    let entry = find("single-axis").unwrap();
    let mut cfg: Config = hand::config(entry);
    cfg.set("effects.thermal_warm_start", false.into()).unwrap();
    settings.iter().for_each(|text| set_config_text(entry, &mut cfg, text).unwrap());
    let mut named = cfg.clone();
    named.set("parts.drive", drive.into()).unwrap();
    electrics::study(entry, &named, &sim_components::catalog::resolve(entry, &named)?)
}

fn row<'a>(found: &'a Findings, quantity: &str) -> &'a Finding {
    found.rows.iter().find(|r| r.quantity == quantity).unwrap_or_else(|| panic!("{quantity}:\n{}", found.csv()))
}

fn near(a: f64, b: f64, share: f64) -> bool {
    (a / b - 1.0).abs() < share
}

/// 20 kW of other loads on 400 V at a power factor of 0.65: 20 000 / (sqrt(3) 400 0.65) = 44.4 A, beside which the axis is
/// small, so the RMS value is that of the mean power within 1 %. Charging 1 ohm draws sqrt(2) 400 = 565.7 A at the peak, 400 A
/// as an RMS value: above 5 * 63, not above 5 * 80 A, a breaker of 80 A, which way C carries from 25 mm^2 (84 A) on.
/// 200 m of it drop sqrt(3) 0.02063 200 / 25 = 0.2859 ohm times the current, 3.2 % of 400 V, within 5 %, but a fault to
/// earth meets 0.02063 200 (1 / 25 + 1 / 16) = 0.4229 ohm and the supply's 230.9 / 10 000 = 0.0231: 518 A, less than
/// the 800 A that open an 80 A breaker at once. 35 mm^2 (with 17.5) 613 A, 50 mm^2 (with 25) 0.2475 ohm, 853 A: 50 mm^2.
/// 100 m: 25 mm^2 let 984 A through, and drop 1.6 %; where no more than 1 % may drop, 35 mm^2 (1.15 %) are too thin too.
#[test]
fn the_supply_cable_is_the_first_that_holds_the_voltage_and_opens_the_breaker() {
    let of = |length: &str, drop: &str| {
        let load = ["wiring.other_power_w = 20000.0", "wiring.precharge_ohm = 1.0"];
        study(&[load[0], load[1], length, drop], "").unwrap()
    };
    let long = of("wiring.supply_cable_length_m = 200.0", "wiring.max_voltage_drop = 0.05");
    let value = |q: &str| row(&long, q).value;
    let amps = value("supply_power") / (3f64.sqrt() * 400.0 * 0.65);
    assert!(amps > 44.4 && near(value("supply_current"), amps, 0.01), "{amps}\n{}", long.csv());
    assert!(near(value("inrush_current"), 565.7, 1e-4) && value("fuse") == 80.0, "{}", long.csv());
    assert!(near(row(&long, "inrush_current").limit.unwrap(), 2f64.sqrt() * 400.0, 1e-9));
    assert_eq!(value("supply_cable_section"), 50.0);
    let drop = row(&long, "supply_voltage_drop");
    assert!(near(drop.value, 100.0 * 3f64.sqrt() * 0.02063 * 200.0 / 50.0 * value("supply_current") / 400.0, 1e-3));
    assert_eq!(drop.limit, Some(5.0));
    // To earth: 0.2475 + 0.0231 ohm; the breaker needs 230.9 / 800 = 0.2887.
    let earth = row(&long, "loop_impedance");
    assert!(near(earth.value, 0.2706, 1e-3) && near(earth.limit.unwrap(), 0.2887, 1e-3), "{earth:?}");
    // All lines on each other, the copper cold: 200 / 58 / 50 = 0.06897 ohm across 0.02309, 0.07273 together.
    assert!(near(value("short_circuit_current"), 3.175, 1e-3), "{}", long.csv());
    assert_eq!((value("disconnecting_time"), row(&long, "disconnecting_time").limit), (0.1, Some(5.0)));

    let short = of("wiring.supply_cable_length_m = 100.0", "wiring.max_voltage_drop = 0.01");
    assert_eq!(row(&short, "supply_cable_section").value, 50.0);
    let short = of("wiring.supply_cable_length_m = 100.0", "wiring.max_voltage_drop = 0.05");
    assert_eq!(row(&short, "supply_cable_section").value, 25.0);
}

/// One phase of 230 V with 3 kW beside the axis: P / (230 * 0.65). The current goes out and back, on a given 6 mm^2
/// 2 * 0.02063 * 20 / 6 = 0.13753 ohm, and so does a fault to earth, with 230 / 10 000 = 0.023 ohm of the supply before it: 0.1605.
/// Charging 50 ohm draws sqrt(2) 230 / 50 = 6.505 A.
#[test]
fn one_phase_has_its_return_and_the_whole_voltage_to_earth() {
    let phase = ["wiring.phases = 1", "wiring.line_voltage_v = 230.0", "wiring.other_power_w = 3000.0"];
    let found = study(&[phase[0], phase[1], phase[2], "wiring.supply_cable_mm2 = 6.0"], "").unwrap();
    let value = |q: &str| row(&found, q).value;
    let amps = value("supply_current");
    assert!(near(amps, value("supply_power") / (230.0 * 0.65), 0.03), "{}", found.csv());
    assert!(near(value("supply_voltage_drop"), 100.0 * 0.13753 * amps / 230.0, 1e-3), "{}", found.csv());
    assert!(near(value("loop_impedance"), 0.1605, 1e-3) && near(value("inrush_current"), 6.505, 1e-3));
}

/// A cabinet with 500 W of other heat gives off 5.5 * 1.996 = 10.978 W/K: over 60 degC in air of 30. Held at 40, its
/// walls take 109.8 W and a cooler the rest; a fan moves 3.1 / 10 m^3/h per watt of all the heat. In air of 45 degC no fan
/// brings it to 40, and the walls let 54.9 W in.
#[test]
fn a_cabinet_too_warm_needs_a_fan_or_a_cooler() {
    let found = study(&["cabinet.other_heat_w = 500.0"], "").unwrap();
    let heat = row(&found, "cabinet_heat").value;
    assert!(heat > 500.0 && near(row(&found, "cabinet_temperature").value, 30.0 + heat / 10.978, 1e-9));
    assert!(near(row(&found, "fan_airflow").value, 0.31 * heat, 1e-9), "{}", found.csv());
    assert!((row(&found, "cooling_power").value - (heat - 109.78)).abs() < 1e-6, "{}", found.csv());
    let hot = study(&["cabinet.other_heat_w = 500.0", "cabinet.ambient_c = 45.0"], "").unwrap();
    assert!((row(&hot, "cooling_power").value - (heat + 54.89)).abs() < 1e-6, "{}", hot.csv());
    assert!(hot.rows.iter().all(|r| r.quantity != "fan_airflow"));
    // With the braking resistor in it, its heat comes on top; a small DC link leaves it some where the gear's drag and the
    // stiction do not take the braking energy first.
    let of = |inside: &str| {
        let free = ["effects.gearbox_drag = false", "effects.motor_stiction = false"];
        study(&[free[0], free[1], "ratings.dc_link_capacitance_uf = 47.0", inside], "").unwrap()
    };
    let (outside, inside) = (of("cabinet.resistor_inside = false"), of("cabinet.resistor_inside = true"));
    let resistor = row(&inside, "resistor_heat").value;
    let more = row(&inside, "cabinet_heat").value - row(&outside, "cabinet_heat").value;
    assert!(resistor > 0.1 && near(more, resistor, 1e-9), "{more}\n{}", inside.csv());
    // A cool one needs neither.
    let cool = study(&["cabinet.other_heat_w = 0.0"], "").unwrap();
    assert!(cool.rows.iter().all(|r| r.quantity != "cooling_power"), "{}", cool.csv());
}

/// Siemens' S210 converter of 2.4 A: 38.5 W of printed loss instead of the estimate, 50 m of cable, 25 of them without a
/// further line filter. At 40 degC in the cabinet it has its rated current.
#[test]
fn a_named_drive_is_judged_by_its_maker_s_figures() {
    let of = |metres: &str| study(&[metres], "6SL3210-5HB10-4UF0").unwrap();
    let filter = |f: &Findings| f.notes.iter().any(|n| n.0 == "electrics-line-filter");
    let (short, exact) = (of("wiring.motor_cable_length_m = 20.0"), of("wiring.motor_cable_length_m = 25.0"));
    let (long, beyond) = (of("wiring.motor_cable_length_m = 50.0"), of("wiring.motor_cable_length_m = 51.0"));
    assert_eq!([&short, &exact, &long, &beyond].map(filter), [false, false, true, false]);
    assert_eq!(
        [&short, &long, &beyond].map(|f| row(f, "motor_cable_length").ok),
        [Some(true), Some(true), Some(false)]
    );
    assert_eq!((row(&short, "drive_loss").value, row(&short, "drive_current_in_cabinet").limit), (38.5, Some(2.4)));
    // Neither its cable's limit nor its loss is estimated.
    assert!(short.notes.iter().all(|n| n.0 != "electrics-cable-limit-estimated" && n.0 != "electrics-loss-estimated"));
    assert_eq!(row(&short, "motor_cable_loss_total").value, row(&short, "motor_cable_loss").value);
}

/// Thin or warm air takes from what a motor gives for ever, not from its peak: at 50 degC and 2000 m it keeps 0.86 of its S1
/// torque, so one that uses 89.3 % of it in cool air is at 89.3 / 0.86 = 103.8 % there, though its peak has room. The rise it may
/// have falls with the copper loss, by 0.86^2 = 0.7396 of its 100 K. A motor without S1 data has its warmth judged alone, and
/// the study names it.
#[test]
fn thin_air_takes_from_the_continuous_torque() {
    let entry = find("single-axis").unwrap();
    let load = ["mass.payload_kg = 27.0", "geometry.incline_deg = 90.0", "wiring.motor_cable_length_m = 0.0"];
    let mut cfg = hand::config(entry);
    cfg.set("effects.thermal_warm_start", false.into()).unwrap();
    load.iter().for_each(|text| set_config_text(entry, &mut cfg, text).unwrap());
    let judged = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap()).unwrap();
    let s1 = sim_components::analysis::verdicts(&cfg, &judged).unwrap();
    let s1 = s1.iter().find(|v| v.check == "motor-s1").unwrap();
    let used = 100.0 * s1.value / s1.limit;
    assert!(used > 86.0 && used < 100.0, "{used}");
    let air = ["wiring.motor_ambient_c = 50.0", "wiring.altitude_m = 2000.0"];
    let thin = study(&[&load[..], &air].concat(), "").unwrap();
    let air = row(&thin, "motor_torque_in_air");
    assert!(near(air.value, used / 0.86, 1e-9) && air.ok == Some(false), "{used}: {air:?}");
    assert!(row(&thin, "torque_use_with_cable").value < 86.0, "{}", thin.csv());
    let rise = row(&thin, "motor_rise_in_air");
    assert!(near(rise.limit.unwrap(), 73.96, 1e-9) && rise.value == judged.motors[0].winding_rise, "{rise:?}");
    assert!(thin.notes.iter().all(|n| n.0 != "electrics-no-s1"));

    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/stepper-axis.toml");
    let stepper = sim_machines::load_file(&path).unwrap();
    let cfg = stepper.config();
    let found = electrics::study(stepper, &cfg, &sim_components::catalog::resolve(stepper, &cfg).unwrap()).unwrap();
    assert!(found.rows.iter().all(|r| r.quantity != "motor_torque_in_air"), "{}", found.csv());
    assert!(found.notes.iter().any(|n| n.0 == "electrics-no-s1") && row(&found, "motor_rise_in_air").ok.is_some());
}

/// What the drives lose comes on top of what the motors take, in every millisecond: 1000 W more of it idle raise the highest
/// current by 1000 / (sqrt(3) 400 0.65) = 2.2206 A. That highest one is of means over 1 ms, 16 steps of the axis' 62.5 us, worked
/// out here from the rectifier over the same pass, plus the 25 W idle and 10 W/A of the drive.
#[test]
fn the_highest_current_is_of_a_millisecond_and_has_the_drives_loss_in_it() {
    let of =
        |idle: &str| study(&["wiring.other_power_w = 0.0", "wiring.motor_cable_length_m = 0.0", idle], "").unwrap();
    let (little, much) = (of("cabinet.drive_loss_idle_w = 25.0"), of("cabinet.drive_loss_idle_w = 1025.0"));
    let peak = |f: &Findings| row(f, "supply_current_peak").value;
    assert!((peak(&much) - peak(&little) - 2.2206).abs() < 1e-4, "{} {}", peak(&much), peak(&little));
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set("effects.thermal_warm_start", false.into()).unwrap();
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    assert_eq!(sim.dt, 1.0 / 16000.0);
    sim.command(sim_components::Command::StartCycle).unwrap();
    let mut steps = Vec::new();
    while sim.control.cycle_passes() < 3 {
        let judged = sim.control.cycle_passes() == 2;
        sim.step();
        if judged {
            steps.push(sim.control.drives[0].rectifier_power);
        }
    }
    let most = steps.as_chunks::<16>().0.iter().map(|ms| ms.iter().sum::<f64>() / 16.0).fold(0.0, f64::max);
    let hand = (most + row(&little, "drive_loss").value) / (3f64.sqrt() * 400.0 * 0.65);
    assert!(near(peak(&little), hand, 1e-9), "{} {hand}", peak(&little));
}

/// The braking resistor's heat is its energy over the pass's time. The rectifier's harmonics are what its power factor lacks
/// beyond 0.98: sqrt((0.98 / 0.65)^2 - 1) = 112.83 % without a choke, sqrt((0.98 / 0.9)^2 - 1) = 43.09 % with one, none at 1. The supply's
/// 10 kA are what the breaker has to break. Cross-sections of 0 are chosen, so not named among what was assumed.
#[test]
fn the_study_s_plain_figures_by_hand() {
    let brakes = [
        "effects.gearbox_drag = false",
        "effects.motor_stiction = false",
        "ratings.dc_link_capacitance_uf = 47.0",
        "wiring.motor_cable_length_m = 0.0",
    ];
    let found = study(&brakes, "").unwrap();
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set("effects.thermal_warm_start", false.into()).unwrap();
    brakes.iter().for_each(|text| set_config_text(entry, &mut cfg, text).unwrap());
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap()).unwrap();
    let heat = row(&found, "resistor_heat").value;
    assert!(heat > 0.1 && near(heat, load.motors[0].resistor_energy / load.duration, 1e-9), "{heat}");
    let harmonics = |f: &Findings| -> Vec<f64> {
        f.rows.iter().filter(|r| r.quantity == "line_harmonics").map(|r| (r.value * 100.0).round() / 100.0).collect()
    };
    assert_eq!(harmonics(&found), [112.83, 43.09]);
    assert_eq!(harmonics(&study(&["wiring.power_factor = 1.0"], "").unwrap())[0], 0.0);
    let front = row(&found, "short_circuit_at_breaker");
    assert_eq!((front.value, front.limit, front.ok), (10.0, Some(10.0), Some(true)));
    let assumed = &found.notes.iter().find(|n| n.0 == "practice-assumed").unwrap().1;
    assert!(assumed.contains("wiring.line_voltage_v") && !assumed.contains("_mm2"), "{assumed}");
}

/// Where the air in the hall is as warm as it may be in the cabinet, no fan cools it. A supply of 5 km opens no breaker, whatever
/// its cable: none is found, and the study says so though breaker and motor cable are in the tables.
#[test]
fn what_no_fan_and_no_cable_can_do_is_said() {
    let hot = study(&["cabinet.other_heat_w = 500.0", "cabinet.ambient_c = 40.0"], "").unwrap();
    assert!(hot.rows.iter().all(|r| r.quantity != "fan_airflow"), "{}", hot.csv());
    assert!(near(row(&hot, "cooling_power").value, row(&hot, "cabinet_heat").value, 1e-12));
    let far = study(&["wiring.supply_cable_length_m = 5000.0"], "").unwrap();
    assert!(row(&far, "fuse").value.is_finite() && row(&far, "motor_cable_section").value.is_finite());
    assert!(far.notes.iter().any(|n| n.0 == "electrics-beyond-table"), "{}", far.csv());
}

/// A path is studied as the cycle is, over its whole run: 0.3 m out and back draw more than what the drive loses.
#[test]
fn a_path_draws_its_power_too() {
    let entry = find("single-axis").unwrap();
    let mut cfg = sim_components::sim::with_path(&entry.config(), "p.csv", "line,0.4\nline,0.2\n", false).unwrap();
    set_config_text(entry, &mut cfg, "wiring.other_power_w = 0.0").unwrap();
    let found = electrics::study(entry, &cfg, &sim_components::catalog::resolve(entry, &cfg).unwrap()).unwrap();
    let value = |q: &str| row(&found, q).value;
    assert!(value("supply_power") > value("drive_loss") + 1.0, "{}", found.csv());
}

/// Air above 60 degC and more than 14 cables together are beyond the tables, a power factor above 1 is none: refused by the
/// key at fault. No breaker holds the 220 A of 100 kW: the study says so, also where the cable is given.
#[test]
fn cables_beyond_the_tables_are_refused_by_their_key() {
    for (text, key) in [
        ("wiring.ambient_c = 61.0", "wiring.ambient_c"),
        ("wiring.cables_together = 15", "wiring.cables_together"),
        ("wiring.motor_ambient_c = 56.0", "wiring.motor_ambient_c"),
        ("wiring.altitude_m = 4001.0", "wiring.altitude_m"),
        ("wiring.power_factor = 1.1", "wiring.power_factor"),
    ] {
        assert_eq!(study(&[text], "").unwrap_err().detail(), key);
    }
    // The tables' last values are in them: the other key is at fault then.
    let both = |texts: &[&str]| study(texts, "").unwrap_err().detail().to_string();
    assert_eq!(both(&["wiring.ambient_c = 60.0", "wiring.cables_together = 15"]), "wiring.cables_together");
    assert_eq!(both(&["wiring.motor_ambient_c = 55.0", "wiring.altitude_m = 4001.0"]), "wiring.altitude_m");
    assert!(study(&["wiring.ambient_c = 60.0", "wiring.cables_together = 14"], "").is_ok());
    let beyond = study(&["wiring.other_power_w = 100000.0", "wiring.supply_cable_mm2 = 50.0"], "").unwrap();
    assert!(row(&beyond, "fuse").value.is_nan() && beyond.notes.iter().any(|n| n.0 == "electrics-beyond-table"));
}

/// A breaker holds 1.13 times its rated current for ever: 14.69 A with 13 A, so a bimetal as warm as 14.4 A make it. The 651.4 A of
/// a fault to earth behind 20 m of 2.5 mm^2 (0.33008 ohm and 0.023 of the supply at 230 V) are 2.17 times 300 A, which
/// the bimetal switches off within an hour, and 1.30 times 500 A: never.
#[test]
fn a_breaker_s_bimetal_at_its_limits() {
    // In a cabinet at 40 °C it keeps 0.94 of its rated current: 13.8 A are too few, the next size's 17.0 A are enough.
    assert_eq!([1.0, 0.94].map(|keeps| electrics::breaker(11.0, 20.0, 14.4 * 14.4, keeps)), [13.0, 16.0]);
    let feed = electrics::Feed { to_earth_v: 230.0, short_circuit_a: 1e4, length_m: 20.0, let_through_a2s: 55e3 };
    assert_eq!([300.0, 500.0].map(|rated| feed.off_after(2.5, rated)), [3600.0, f64::INFINITY]);
    // 100 m: 230 / (1.6504 + 0.023) = 137.4 A, 4.3 times 32 A and 3.4 times 40 A, whose bimetal may take twice as long.
    // Between the lines 230 / hypot(100 / 58 / 2.5, 0.023) = 333.3 A for 0.1 s are less than what the breaker lets through:
    // 333.3 sqrt(0.1) / 115 = 0.9166 mm^2.
    let long = electrics::Feed { length_m: 100.0, ..feed };
    assert_eq!([32.0, 40.0].map(|rated| long.off_after(2.5, rated)), [60.0, 120.0]);
    assert!(near(long.least_section(2.5), 0.9166, 1e-3), "{}", long.least_section(2.5));
    // 402 V between three lines are 232.1 V to earth, within 1 % of the table's 230.
    assert_eq!([232.1, 233.0].map(|volts| electrics::off_within(16.0, volts)), [0.4, 0.2]);
}

/// 10, 5 and 0 A for as long each as the bimetal takes to halve (4.574 s ln 2), for ever: from x on it stands at 50 + x / 2,
/// 37.5 + x / 4 and 18.75 + x / 8 A^2, which is x again at 150 / 7 = 21.43. Warmest after the 10 A: 60.71 A^2.
#[test]
fn a_bimetal_warms_with_the_order_of_the_currents() {
    let warmest = electrics::bimetal(&[10.0, 5.0, 0.0], 4.574 * 2f64.ln());
    assert!(near(warmest, 60.71, 1e-3), "{warmest}");
}

/// What the mains give is what the motors take and what the line module loses, less what it feeds back: with a load of 6 kg
/// upright the regenerative supply gives some back in each pass. The motors' power is measured here over the same pass, their
/// cables are 0 m long, the module's loss is what the cabinet warms with beside the drives and the other 50 W.
#[test]
fn what_is_fed_back_is_not_drawn() {
    let entry = find("single-axis").unwrap();
    let load = ["effects.regenerative_supply = true", "geometry.incline_deg = 90.0", "mass.payload_kg = 6.0"];
    let found = study(&[load[0], load[1], load[2], "wiring.motor_cable_length_m = 0.0"], "").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set("effects.thermal_warm_start", false.into()).unwrap();
    load.iter().for_each(|text| set_config_text(entry, &mut cfg, text).unwrap());
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    sim.command(sim_components::Command::StartCycle).unwrap();
    let first = sim.control.cycle_passes();
    let (mut power, mut back, mut steps) = (0.0, 0.0, 0.0);
    while sim.control.cycle_passes() < first + 3 {
        let judged = sim.control.cycle_passes() == first + 2;
        sim.step();
        if judged {
            (power, back) = (power + sim.control.drives[0].power, back + sim.control.drives[0].mains_power);
            steps += 1.0;
        }
    }
    let value = |q: &str| row(&found, q).value;
    let line = value("supply_power") - value("drive_loss") - 200.0;
    let module = value("cabinet_heat") - value("drive_loss") - 50.0;
    let (power, back) = (power / steps, back / steps);
    assert!(back > 0.5 && (line - power - module).abs() < 0.1 * back, "{line} W, {power}, {module}, {back} back");
}

/// The supply is judged by a pass that repeats: the way the axis first goes to where its cycle begins is not in it. Without other
/// loads, from 0.1 m, where the cycle begins, and from 0.9 m it is the same to a milliwatt.
/// A pass of 2.2 s is short beside the bimetal's 4.57 s, which so keeps to the current's mean square and not to its peaks, whose
/// square is over twice as much.
#[test]
fn the_supply_is_that_of_a_pass_that_repeats() {
    let of = |start: &str| study(&["wiring.other_power_w = 0.0", start], "").unwrap();
    let (at_it, away) = (of("start.pose = [0.1]"), of("start.pose = [0.9]"));
    let value = |q: &str| row(&at_it, q).value;
    assert!((value("supply_power") - row(&away, "supply_power").value).abs() < 1e-3, "{}", away.csv());
    let square = value("supply_current").powi(2);
    let warm = value("fuse_warmth") / 100.0 * (1.13 * value("fuse_in_cabinet")).powi(2);
    assert!(value("supply_current_peak").powi(2) > 1.3 * square, "{}", at_it.csv());
    assert!(warm >= square && warm < 1.1 * square, "{warm} A^2, mean {square}");
}

/// Each rectifier of the delta's two drives charges through 50 ohm, sqrt(2) 400 / 50 = 11.31 A. With a DC link in common there is one;
/// with one each there are two, 22.63 A, and also without a link in the model, whatever the config says of sharing it.
#[test]
fn every_rectifier_charges_at_once() {
    let entry = find("delta-d2").unwrap();
    for (link, shared, hand) in [(true, true, 11.314), (true, false, 22.627), (false, true, 22.627)] {
        let mut cfg = hand::config(entry);
        cfg.set("effects.dc_link", link.into()).unwrap();
        cfg.set("effects.shared_dc_link", shared.into()).unwrap();
        let found = electrics::study(entry, &cfg, &sim_components::catalog::resolve(entry, &cfg).unwrap()).unwrap();
        assert!(near(row(&found, "inrush_current").value, hand, 1e-4), "{link} {shared}: {}", found.csv());
    }
}
