//! The faults inside motors, drives, brakes and the supply (`sim_components::motor_faults`), against hand calculations. The single axis
//! without a loss of its own unless a test says otherwise: a servo of 0.45 N m/A and V s/rad, 4 Ohm, 10 mH and 4 pole pairs on a DC
//! link of 155.13 V.

use sim_components::fault::Monitor;
use sim_components::{Command, DriveMode, Sim};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::find;
use std::f64::consts::PI;

fn with(entry: &MachineEntry, mut cfg: Config, edits: &[&str]) -> Config {
    for e in edits {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap_or_else(|why| panic!("{e}: {why:?}"));
    }
    cfg
}

fn lossless(edits: &[&str]) -> Sim {
    let entry = find("single-axis").unwrap();
    Sim::new(entry, &with(entry, machine_single_axis::lossless_config(), edits)).unwrap()
}

/// The machine of the file `machines/<name>.toml`.
fn from_file(name: &str, edits: &[&str]) -> Sim {
    let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../machines/{name}.toml"));
    let entry = sim_machines::load_file(&file).unwrap_or_else(|e| panic!("{e}"));
    Sim::new(entry, &with(entry, entry.config(), edits)).unwrap()
}

fn one(part: &str, kind: &str, severity: f64, start: f64) -> String {
    format!(r#"{{ part = "{part}", kind = "{kind}", severity = {severity:?}, start_s = {start:?} }}"#)
}

fn fault(part: &str, kind: &str) -> String {
    format!("fault = [{}]", one(part, kind, 1.0, 0.0))
}

fn position(sim: &Sim) -> f64 {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos[0]
}

/// By hand: a twentieth of one phase shorted, at 60 rad/s on the lumped winding (27 V of EMF): the loop burns 2/3 x 0.05 x 27^2 / 4 x sin^2,
/// 3.04 W on average, a drag of 0.0506 N m; and the phase makes 2/3 x 0.05 sin^2 less of the torque, 1.7 % on average.
#[test]
fn shorted_turns_brake_the_motor_that_turns_them() {
    let mean = |edits: &[&str]| {
        let mut sim = lossless(edits);
        sim.set_drive_mode(0, DriveMode::Velocity(60.0)).unwrap();
        sim.run(0.5, |_| {});
        let (mut sum, mut n) = (0.0, 0.0);
        sim.run(10.0 * 2.0 * PI / 4.0 / 60.0, |s| (sum, n) = (sum + s.control.drives[0].torque_command, n + 1.0));
        sum / n
    };
    let (sound, shorted) = (mean(&[]), mean(&[&fault("motor.m", "turn_short")]));
    assert!(sound.abs() < 1e-3, "{sound} N m");
    assert!((shorted / (0.0506 * 1.017) - 1.0).abs() < 0.04, "{shorted} N m, by hand 0.0515");
}

/// A short to the frame trips the drive in the step it comes, whatever is watched beside it, and again as soon as it is enabled.
#[test]
fn a_short_to_the_frame_trips_the_drive_and_keeps_it_off() {
    let short = format!("fault = [{}]", one("motor.m", "ground_short", 1.0, 0.1));
    let mut sim = lossless(&["effects.drive_monitoring = false", &short]);
    sim.run(0.0999, |_| {});
    assert!(sim.control.fault.is_none());
    sim.run(0.001, |_| {});
    let trip = sim.control.fault.clone().expect("no trip");
    assert!(trip.monitor == Monitor::GroundFault && (trip.time - 0.1).abs() < 2.0 * sim.dt, "{trip:?}");
    assert!(!sim.control.enabled() && sim.torque[0] == 0.0);
    sim.command(Command::Enable).unwrap();
    sim.run(0.001, |_| {});
    assert!(!sim.control.enabled(), "enabled on a shorted winding");
}

/// By hand: with the drives off a brake a tenth of a second late lets the upright carriage fall as one that never comes does, then holds it.
/// One that lets go a tenth late holds the carriage that long against a drive already on.
#[test]
fn a_late_brake_drops_the_axis_first_and_holds_the_drive_back_later() {
    let upright = [
        "geometry.incline_deg = 90.0",
        "start.pose = [0.8]",
        "effects.holding_brake = true",
        "motor.brake_torque_nm = 10.0",
    ];
    let falls = |kind: &str| {
        let mut sim = lossless(&[&upright[..], &[&fault("brake", kind)]].concat());
        sim.run(0.05, |_| {});
        sim.command(Command::Disable).unwrap();
        let from = position(&sim);
        [0.0999, 0.1, 0.1].map(|t| {
            sim.run(t, |_| {});
            from - position(&sim)
        })
    };
    let (late, open) = (falls("engages_late"), falls("stuck_open"));
    assert!(open[0] > 0.03 && (late[0] / open[0] - 1.0).abs() < 1e-9, "{late:?} m, {open:?} m");
    // (Held, it swings a few millimetres on the belt, which nothing damps here.)
    assert!((late[2] - late[0]).abs() < 5e-3 && open[2] > 5.0 * open[0], "{late:?} m, {open:?} m");
    let mut sim = lossless(&[&upright[..], &[&fault("brake", "releases_late")]].concat());
    sim.command(Command::Disable).unwrap();
    sim.run(0.05, |_| {});
    let from = position(&sim);
    sim.command(Command::Enable).unwrap();
    sim.command(Command::MoveTo(vec![0.6])).unwrap();
    sim.run(0.0999, |_| {});
    assert!((position(&sim) - from).abs() < 2e-4, "{} m", position(&sim) - from);
    sim.run(0.6, |_| {});
    assert!(position(&sim) - from < -0.1);
}

/// By hand: two phases crossed are the motor in a mirror. A stepper behind its step generator goes as far the other way; a servo, whose drive
/// turns its current by the rotor's angle, gets -cos 2 e of the torque and never comes to its target.
#[test]
fn crossed_phases_turn_a_stepper_backwards_and_leave_a_servo_shaking() {
    let way = |edits: &[&str]| {
        let mut sim = from_file("stepper-axis", edits);
        let from = position(&sim);
        sim.command(Command::MoveTo(vec![from + 0.05])).unwrap();
        sim.run(1.0, |_| {});
        position(&sim) - from
    };
    let (sound, crossed) = (way(&[]), way(&[&fault("motor.m", "phases_swapped")]));
    assert!((sound - 0.05).abs() < 1e-3 && (crossed + 0.05).abs() < 1e-3, "{sound} m, crossed {crossed} m");
    let mut sim = lossless(&[&fault("motor.m", "phases_swapped")]);
    sim.command(Command::MoveTo(vec![0.3])).unwrap();
    sim.run(1.0, |_| {});
    assert!(sim.control.drives[0].following_error.abs() > 1.0, "{} rad", sim.control.drives[0].following_error);
}

/// By hand: with one line voltage left the rectifier gives |sin 2 pi 50 t| of its peak. In between the 470 uF feed the drive, 60 W at the
/// shaft and 1 N m over 0.45 N m/A in 4 Ohm, 79.8 W: U^2 falls from 155.13^2 by 2 P t / C until the next half wave meets it.
#[test]
fn a_lost_mains_phase_leaves_the_link_to_its_capacitors_between_the_half_waves() {
    let (peak, farads, watts) = (155.13f64, 470e-6, 60.0 + (1.0f64 / 0.45).powi(2) * 4.0);
    let link = |t: f64| (peak * peak - 2.0 * watts * t / farads).sqrt();
    let (mut low, mut high) = (0.005, 0.01);
    for _ in 0..50 {
        let t = 0.5 * (low + high);
        if peak * (100.0 * PI * t).cos().abs() < link(t) { low = t } else { high = t }
    }
    let run = |faults: &[String]| {
        let list = format!("fault = [{}]", faults.join(", "));
        let mut sim = lossless(&["effects.dc_link = true", "effects.holding_brake = true", &list]);
        sim.set_drive_mode(0, DriveMode::Velocity(60.0)).unwrap();
        sim.run(0.4, |_| {});
        let mut least = f64::INFINITY;
        sim.run(0.05, |s| least = least.min(s.control.drives[0].dc_voltage));
        least
    };
    let drag = one("brake", "stuck_closed", 1.0, 0.0);
    let (three, one) = (run(std::slice::from_ref(&drag)), run(&[drag, one("supply", "phase_loss", 1.0, 0.0)]));
    assert!((three - peak).abs() < 1e-9, "{three} V");
    assert!((one / link(low) - 1.0).abs() < 0.01 && one < 0.96 * peak, "{one} V, by hand {} V", link(low));
}

/// By hand: 1.15 of the mains is 1.15 of the speed at which the back-EMF uses the voltage up (the iron loss and the saturation do not scale
/// with it).
#[test]
fn a_high_mains_raises_the_speed_the_voltage_reaches() {
    let free = |edits: &[&str]| {
        let mut sim = lossless(&[&["effects.dc_link = false", "effects.voltage_limit = true"], edits].concat());
        sim.step();
        let p = sim.control.drive_params_of(0);
        (0..60)
            .fold((0.0, 5000.0), |(low, high), _| {
                let mid = 0.5 * (low + high);
                if p.torque_range(mid).1 > 1e-9 { (mid, high) } else { (low, mid) }
            })
            .0
    };
    let share = free(&[&fault("supply", "mains_high")]) / free(&[]);
    assert!((share - 1.15).abs() < 0.02, "{share}");
}

/// One cycle and 20 s more with capacitors that dried out, whose braking energy the resistor has to burn: the highest voltage of the link, the
/// most the resistor took, and how warm it is at the end.
fn braked(rest: f64, edits: &[&str], also: &[String]) -> [f64; 3] {
    let list = format!("fault = [{}]", [&[one("dc_link", "capacitor_ageing", 1.0, 0.0)], also].concat().join(", "));
    let on = ["effects.dc_link = true", "effects.braking_resistor_heating = true"];
    let mut sim = lossless(&[&on[..], edits, &[&list]].concat());
    sim.command(Command::StartCycle).unwrap();
    let (mut volts, mut watts) = (0.0f64, 0.0f64);
    sim.run(4.0, |s| {
        let d = &s.control.drives[0];
        (volts, watts) = (volts.max(d.dc_voltage), watts.max(d.resistor_power));
    });
    sim.command(Command::Stop).unwrap();
    sim.run(rest, |_| {});
    [volts, watts, sim.control.drives[0].resistor_rise]
}

/// By hand: dust on the braking resistor leaves it 0.4 of its cooling and its heat capacity as it was, so its time constant of 60 s becomes 150 s:
/// it warms as far, and 20 s later is still exp(20 / 60 - 20 / 150) = 1.221 times as warm. A resistor a hundredth of the size
/// takes 5 W of its 500 and the link rises beyond the chopper's 224.65 V.
#[test]
fn a_braking_resistor_that_is_dusty_stays_warm_and_a_small_one_lets_the_link_rise() {
    let ([volts, _, sound], [_, _, dusty]) =
        (braked(20.0, &[], &[]), braked(20.0, &[], &[one("dc_link", "resistor_fouled", 1.0, 0.0)]));
    assert!((volts - 224.65).abs() < 1e-6 && sound > 0.0, "{volts} V, {sound} K");
    assert!((dusty / sound / 1.221 - 1.0).abs() < 0.02, "{dusty} K against {sound} K");
    let small = [one("dc_link", "resistor_undersized", 1.0, 0.0)];
    let [volts, watts, _] = braked(0.0, &["fault_law.resistor_size_left_at_full = 0.01"], &small);
    assert!((watts / 5.0 - 1.0).abs() < 1e-9 && volts > 225.0, "{watts} W, {volts} V");
}

/// By hand: a line module that feeds nothing back leaves the braking energy where it is without one, in the capacitors.
#[test]
fn a_line_module_that_feeds_nothing_back_lets_the_link_rise_as_without_one() {
    let peak = |edits: &[&str]| {
        let mut sim = lossless(&[&["effects.dc_link = true"], edits].concat());
        sim.command(Command::StartCycle).unwrap();
        let mut peak = 0.0f64;
        sim.run(2.0, |s| peak = peak.max(s.control.drives[0].dc_voltage));
        peak
    };
    let (without, back) = (peak(&[]), peak(&["effects.regenerative_supply = true"]));
    let failed = peak(&["effects.regenerative_supply = true", &fault("supply", "regen_failed")]);
    assert!(back < 156.0 && without > 190.0 && (failed / without - 1.0).abs() < 1e-6, "{without}, {back}, {failed} V");
}

/// By hand: half a period of 10 kHz with the whole link on the winding, sqrt(3 / 2) x 155.13 V = 190 V over 10 mH, is 0.95 A at once.
#[test]
fn a_gate_that_fires_by_itself_puts_the_whole_link_on_the_winding() {
    let glitch = format!("fault = [{}]", one("motor.m", "gate_glitch", 1.0, 0.05));
    let mut sim = lossless(&[&glitch]);
    sim.run(0.0499, |_| {});
    let before = sim.control.drives[0].current;
    let mut most = 0.0f64;
    sim.run(0.0005, |s| most = most.max((s.control.drives[0].current - before).abs()));
    assert!((most / 0.95 - 1.0).abs() < 0.06, "{most} A, by hand 0.95 A");
    // Once, whatever else changes while the simulation runs: the current is back a hundredth of a second later and stays.
    let mut later = 0.0f64;
    let entry = find("single-axis").unwrap();
    let more = with(entry, machine_single_axis::lossless_config(), &[&glitch, "drive.kv_1_s = 40.0"]);
    sim.reconfigure(entry, &more).unwrap();
    sim.run(0.02, |_| {});
    sim.run(0.02, |s| later = later.max((s.control.drives[0].current - before).abs()));
    assert!(later < 0.02, "{later} A");
}

/// By hand: a drive whose clock loses a hundredth of a cycle in each is a whole cycle behind every hundred: its setpoint is up to 0.99 of the
/// millisecond's way short and then right again. The fieldbus's clock does it to every drive.
#[test]
fn clocks_that_run_apart_leave_the_setpoint_up_to_a_cycle_behind() {
    let run = |edits: &[&str]| {
        let mut sim = lossless(edits);
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        let mut all = Vec::new();
        sim.run(0.5, |s| all.push((s.control.drives[0].pos_set, s.control.drives[0].vel_set)));
        all
    };
    let sound = run(&[]);
    for (part, kind) in [("motor.m", "sync_lost"), ("fieldbus", "clock_drift")] {
        let apart = run(&["fault_law.clock_drift_at_full = 0.01", &fault(part, kind)]);
        let late = sound.iter().zip(&apart).filter(|(s, _)| s.1 > 100.0).map(|(s, a)| (s.0 - a.0) / (s.1 * 1e-3));
        let (low, high) = late.fold((1.0f64, 0.0f64), |(low, high), x| (low.min(x), high.max(x)));
        assert!(low.abs() < 0.02 && (high - 0.99).abs() < 0.02, "{part}/{kind}: {low} to {high} of a cycle");
    }
}

/// What a motor or a config has no place for is refused with the reason.
#[test]
fn a_motor_fault_without_its_place_says_why() {
    let refused = |edits: &[&str], part: &str, kind: &str| {
        let entry = find("single-axis").unwrap();
        let mut cfg = with(entry, machine_single_axis::lossless_config(), edits);
        let named = sim_components::set_config_text(entry, &mut cfg, &fault(part, kind))
            .and_then(|()| Sim::new(entry, &cfg).map(drop));
        let Err(ConfigError::Part(key, _)) = named else { panic!("{part}/{kind}: {named:?}") };
        key
    };
    assert_eq!(refused(&[], "motor.m", "rotor_bar_broken"), "error-fault-not-this-motor");
    assert_eq!(refused(&["effects.drive_overload = false"], "motor.m", "overload_early"), "error-fault-needs-effect");
    assert_eq!(refused(&["effects.dc_link = false"], "supply", "phase_loss"), "error-fault-needs-effect");
    let warm = ["effects.winding_heating = true"];
    assert_eq!(refused(&warm, "motor.m", "temperature_sensor_low"), "error-fault-needs-value");
}

/// By hand: a motor of 4 pole pairs whose current sensor is off, or that misses the half waves of one sign, swings 4 times a revolution, one
/// with shorted turns 8 times. The diagnosis finds that in the motor's load and says the order the pole pairs give.
#[test]
fn the_diagnosis_names_the_order_of_a_winding_fault() {
    use sim_components::diagnose::{Expected, Place, diagnose};
    let entry = find("single-axis").unwrap();
    for (kind, by_hand) in [("current_offset", 4.0), ("transistor_open", 4.0), ("turn_short", 8.0)] {
        // Twice the shipped law's offset: at 5 % of the rated current the catalogue motor's own cogging, of the same order,
        // hides it, and the diagnosis says it cannot tell.
        let law = "fault_law.current_offset_at_full = 0.1";
        let found = diagnose(entry, &with(entry, entry.config(), &[law, &fault("motor.m", kind)])).unwrap();
        println!("PROBE {kind}: {:?} {:?}", found.place, found.expected);
        let [Expected::Winding { motor: 0, order, .. }] = found.expected[..] else { panic!("{:?}", found.expected) };
        assert_eq!(order, by_hand, "{kind}");
        let Place::Turning { motor: 0, order, .. } = found.place else { panic!("{kind}: {:?}", found.place) };
        assert!((order - by_hand).abs() < 0.05, "{kind}: {order} per revolution, by hand {by_hand}");
    }
}
