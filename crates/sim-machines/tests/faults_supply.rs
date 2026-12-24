//! The faults of the supply the drives share (`supply`: `mains_sag`, `outage`; `dc_link`: `capacitor_ageing`,
//! `resistor_open`), on the single axis, against hand calculations.

use sim_components::{Command, Sim};
use sim_machines::find;

fn sim(edits: &[&str], faults: &[&str]) -> Sim {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    for e in edits {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap();
    }
    if !faults.is_empty() {
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{}]", faults.join(", "))).unwrap();
    }
    Sim::new(entry, &cfg).unwrap()
}

fn fault(part: &str, kind: &str, severity: f64, start: f64) -> String {
    format!(r#"{{ part = "{part}", kind = "{kind}", severity = {severity:?}, start_s = {start:?} }}"#)
}

fn position(sim: &Sim) -> f64 {
    let (mut pos, mut vel) = (vec![0.0], vec![0.0]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos[0]
}

/// The speed at which the voltage limit leaves a drive no torque (its free speed U / k_e): found by bisection on the torque
/// range, which is 0 beyond it.
fn free_speed(sim: &Sim) -> f64 {
    let p = sim.control.motor_drives(sim.machine.as_ref())[0];
    let (mut low, mut high) = (0.0, 5000.0);
    for _ in 0..60 {
        let mid = 0.5 * (low + high);
        if p.torque_range(mid).1 > 1e-9 { low = mid } else { high = mid }
    }
    low
}

/// A mains that sags to 0.7 of its voltage (severity 1 of the shipped 0.7) leaves the winding 0.7 of its voltage, and the
/// speed at which that voltage is used up by the back-EMF, U / k_e, is 0.7 of what it was.
#[test]
fn a_sagging_mains_lowers_the_speed_the_voltage_reaches_in_proportion() {
    let edits = ["effects.dc_link = false", "effects.voltage_limit = true"];
    let healthy = sim(&edits, &[]);
    let mut sagged = sim(&edits, &[&fault("supply", "mains_sag", 1.0, 0.0)]);
    let before = free_speed(&sagged);
    sagged.step();
    let (h, s) = (free_speed(&healthy), free_speed(&sagged));
    assert!((before / h - 1.0).abs() < 1e-6, "before the first step the supply is healthy");
    // (The iron loss and the saturation do not scale with the voltage: the free speed lands 1.5 % under the 0.7.)
    assert!((s / h - 0.7).abs() < 0.02, "{s} rad/s against {h} rad/s, by hand 0.7");
}

/// A power outage at 0.1 s disables the drives (the brake, where there is one, takes the shaft), and they stay disabled
/// when told to enable. Without the brake the carriage falls: in 0.1 s it falls at most the free fall of 0.049 m and at least
/// that of its 4 kg against the 1.9 kg its rotor weighs at the carriage (0.3e-4 kg m2 x 5^2 / 0.02^2), 0.033 m; with the brake
/// (1 N m at the motor, over the 4 to 6 kg weight's 0.4 to 0.6 N m) it holds to a millimetre.
#[test]
fn a_power_outage_lets_the_carriage_fall_unless_the_brake_holds_it() {
    let fall = |extra: &[&str]| {
        let mut edits = vec!["geometry.incline_deg = 90.0"];
        edits.extend(extra);
        let mut sim = sim(&edits, &[&fault("supply", "outage", 1.0, 0.1)]);
        sim.run(0.1, |_| {});
        let before = position(&sim);
        assert!(sim.control.enabled());
        sim.run(0.1, |_| {});
        let _ = sim.command(Command::Enable);
        sim.step();
        assert!(!sim.control.enabled(), "enabled again with the power out");
        before - position(&sim)
    };
    let free = fall(&[]);
    assert!(free > 0.030 && free < 0.050, "fell {free} m");
    let held = fall(&["effects.holding_brake = true"]);
    assert!(held < 1e-3, "the brake let it fall {held} m");
}

/// The single axis's DC link (470 uF, held at 155.13 V by the rectifier, the chopper at 224.65 V) over one cycle: the peak
/// of its voltage and the energy its braking resistor burned, with the faults.
fn link(faults: &[String]) -> (f64, f64) {
    let refs: Vec<&str> = faults.iter().map(String::as_str).collect();
    let mut sim = sim(&["effects.dc_link = true"], &refs);
    sim.command(Command::StartCycle).unwrap();
    let (mut peak, mut burned) = (0.0f64, 0.0f64);
    while sim.time() < 4.0 {
        sim.step();
        let d = &sim.control.drives[0];
        peak = peak.max(d.dc_voltage);
        burned += d.resistor_power * sim.dt;
    }
    (peak, burned)
}

const BUS: f64 = 155.13;
const THRESHOLD: f64 = 224.65;
const FARADS: f64 = 470e-6;
/// The shipped law leaves 0.6 of the capacitance at severity 1.
const AGED: f64 = 0.6 * FARADS;

fn stored(c: f64, volts: f64) -> f64 {
    0.5 * c * (volts * volts - BUS * BUS)
}

/// The braking of the cycle puts a fixed energy into the link above what the rectifier holds: healthy, the 470 uF take it
/// at a peak of 203 V, below the chopper's 224.65 V, so nothing is burned. That energy is E = C (U^2 - 155.13^2) / 2, and
/// with 0.6 of the capacitance the same energy needs U^2 = 155.13^2 + 2 E / (0.6 C): 229.7 V. The chopper holds the link at
/// 224.65 V and burns the rest, E less what the aged capacitors hold up to there, at each of the cycle's two brakings.
#[test]
fn aged_capacitors_reach_the_chopper_and_the_braking_resistor_burns_the_rest() {
    let (healthy, burned) = link(&[]);
    assert!(healthy < THRESHOLD && burned == 0.0, "{healthy} V, {burned} J");
    let energy = stored(FARADS, healthy);
    let by_hand = 2.0 * (energy - stored(AGED, THRESHOLD));
    let (peak, burned) = link(&[fault("dc_link", "capacitor_ageing", 1.0, 0.0)]);
    assert!((peak - THRESHOLD).abs() < 1e-6, "{peak} V");
    assert!((burned / by_hand - 1.0).abs() < 0.05, "{burned} J, by hand {by_hand} J");
}

/// With the braking resistor open as well the chopper has nothing to burn it in and the link takes the whole energy: the
/// peak is the 229.7 V of the aged capacitors above, past the chopper's threshold.
#[test]
fn an_open_braking_resistor_lets_the_link_rise_past_the_chopper() {
    let healthy = link(&[]).0;
    let by_hand = (BUS * BUS + 2.0 * stored(FARADS, healthy) / AGED).sqrt();
    let (peak, burned) =
        link(&[fault("dc_link", "capacitor_ageing", 1.0, 0.0), fault("dc_link", "resistor_open", 1.0, 0.0)]);
    assert!(burned == 0.0, "{burned} J burned in an open resistor");
    assert!((peak / by_hand - 1.0).abs() < 1e-3 && peak > THRESHOLD, "{peak} V, by hand {by_hand} V");
}

/// A brake that stays open: the drives are disabled, which would engage the brake, and the carriage falls as it does with
/// the power out, by hand 0.030 to 0.050 m in 0.1 s, where the working brake holds it within a millimetre.
#[test]
fn a_brake_stuck_open_lets_the_disabled_axis_fall() {
    let fall = |faults: &[String]| {
        let refs: Vec<&str> = faults.iter().map(String::as_str).collect();
        let mut sim = sim(&["geometry.incline_deg = 90.0", "effects.holding_brake = true"], &refs);
        sim.run(0.1, |_| {});
        sim.command(Command::Disable).unwrap();
        let before = position(&sim);
        sim.run(0.1, |_| {});
        before - position(&sim)
    };
    assert!(fall(&[]) < 1e-3);
    let fell = fall(&[fault("brake", "stuck_open", 1.0, 0.0)]);
    assert!(fell > 0.030 && fell < 0.050, "fell {fell} m");
}

/// A worn brake lining (`motor`/`brake_wear`, here with the law set to 0.05 of the torque at severity 1: the shipped 0.4 still holds this axis) is the brake with 0.05 of its torque: the slide
/// is that of the config with `motor.brake_torque_nm` times 0.05, and the disabled vertical axis that the healthy
/// brake holds within a millimetre now slides some 38 mm in 0.3 s (to 1e-3: the controller keeps the brake torque it was built with, the config's controller has the new one).
#[test]
fn a_worn_brake_holds_by_the_torque_the_law_leaves_it() {
    let fall = |edits: &[&str], faults: &[&str]| {
        let mut all = vec!["geometry.incline_deg = 90.0", "effects.holding_brake = true"];
        all.extend_from_slice(edits);
        let mut sim = sim(&all, faults);
        sim.run(0.1, |_| {});
        sim.command(Command::Disable).unwrap();
        let before = position(&sim);
        sim.run(0.3, |_| {});
        (before - position(&sim), sim.state.clone())
    };
    let torque = machine_single_axis::lossless_config().f64("motor.brake_torque_nm").unwrap();
    let (healthy, _) = fall(&[], &[]);
    let by_hand_text = format!("motor.brake_torque_nm = {:?}", 0.05 * torque);
    let (by_hand, _) = fall(&[by_hand_text.as_str()], &[]);
    let worn = fault("motor", "brake_wear", 1.0, 0.0);
    let (slid, _) = fall(&["fault_law.brake_torque_left_at_full = 0.05"], &[worn.as_str()]);
    assert!(healthy < 1e-3, "{healthy} m");
    assert!(slid > 0.03 && (slid / by_hand - 1.0).abs() < 1e-3, "{slid} m, by hand {by_hand} m");
}

/// A brake that stays shut with the drives on drags at every speed: the move's peak speed is where the profile has no
/// acceleration, and there a healthy lossless drive gives no torque while this one gives what the brake holds, by hand the
/// `motor.brake_torque_nm` of the config, 1 N m.
#[test]
fn a_brake_stuck_closed_makes_the_drive_push_against_it_at_every_speed() {
    let cruise = |faults: &[String]| {
        let refs: Vec<&str> = faults.iter().map(String::as_str).collect();
        let mut sim = sim(&["effects.holding_brake = true"], &refs);
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        let (mut fastest, mut torque) = (0.0f64, 0.0);
        while sim.time() < 0.5 {
            sim.step();
            let d = &sim.control.drives[0];
            if d.measured_speed().abs() > fastest {
                (fastest, torque) = (d.measured_speed().abs(), d.torque);
            }
        }
        torque
    };
    assert!(cruise(&[]).abs() < 0.05);
    let held = cruise(&[fault("brake", "stuck_closed", 1.0, 0.0)]);
    assert!((held - 1.0).abs() < 0.02, "{held} N m, by hand 1");
}

/// The same on an arm, the palletiser's Z joint with its brake open and the drives disabled: it falls, by less than free fall
/// (the rotor's inertia through the gearbox is in the way, a bound of 1/2 g t^2 = 0.44 m in 0.3 s) and by more than a centimetre,
/// where the working brake holds the tool within a tenth of a millimetre.
#[test]
fn an_arm_with_its_brakes_stuck_open_falls_and_the_working_brake_holds_it() {
    let entry = find("palletiser").unwrap();
    let fall = |faults: &str| {
        let mut cfg = entry.config();
        sim_components::set_config_text(entry, &mut cfg, "effects.holding_brake = true").unwrap();
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{faults}]")).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim.run(0.1, |_| {});
        sim.command(Command::Disable).unwrap();
        let height = |sim: &Sim| {
            let (mut pos, mut vel) = (vec![0.0; 4], vec![0.0; 4]);
            sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
            pos[2]
        };
        let before = height(&sim);
        sim.run(0.3, |_| {});
        before - height(&sim)
    };
    assert!(fall("").abs() < 1e-4, "{} m", fall(""));
    let fell = fall(&fault("brake", "stuck_open", 1.0, 0.0));
    assert!(fell > 0.01 && fell < 0.5 * 9.80665 * 0.3 * 0.3, "fell {fell} m");
}

/// A mains that sags to 0.7 leaves the DC link 0.7 of its 155.13 V, 108.6 V. A drive that switches off below 110 V does so on the
/// way there and says why; without the rating it runs on.
#[test]
fn a_drive_switches_off_on_a_dc_link_too_low() {
    use sim_components::fault::Monitor;
    let sag = fault("supply", "mains_sag", 1.0, 0.05);
    let ran = |edits: &[&str]| {
        let mut sim = sim(edits, &[&sag]);
        sim.command(Command::StartCycle).unwrap();
        while sim.time() < 0.6 {
            sim.step();
        }
        sim
    };
    let rated = ran(&["effects.dc_link = true", "ratings.dc_link_undervoltage_v = 110.0"]);
    let trip = rated.control.fault.as_ref().expect("a trip");
    assert!(trip.monitor == Monitor::Undervoltage && trip.time > 0.05 && !rated.control.enabled(), "{trip:?}");
    let runs = ran(&["effects.dc_link = true"]);
    assert!(runs.control.fault.is_none() && runs.control.enabled());
}
