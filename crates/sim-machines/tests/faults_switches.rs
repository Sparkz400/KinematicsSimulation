//! The faults of what the control goes by (`sim_components::switches`, the load-side scale, the temperature sensor, the current sensor, a
//! slow controller), against hand calculations; the single axis without a loss of its own unless a test says otherwise.

use sim_components::fault::Monitor;
use sim_components::{Command, DriveMode, Sim};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::find;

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

fn fault(part: &str, kind: &str, extra: &str) -> String {
    format!(r#"fault = [{{ part = "{part}", kind = "{kind}"{extra} }}]"#)
}

fn pose(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

/// Where the carriage comes to rest that is sent to `to`.
fn sent(sim: &mut Sim, to: f64) -> f64 {
    sim.command(Command::MoveTo(vec![to])).unwrap();
    sim.run(1.5, |_| {});
    pose(sim)[0]
}

/// The axis's id and travel.
fn axis() -> (String, f64, f64) {
    let sim = lossless(&[]);
    let a = &sim.machine.axes()[0];
    (a.id.to_string(), a.min, a.max)
}

/// By hand: a scale that loses 0.2 mm of its lines over a dirty place at 0.2 m has the axis 0.2 mm too far beyond it, and right before it.
/// Without the gearbox's play, in which an axis without losses knocks on without an end (some 4 um, another place on every platform).
#[test]
fn a_dirty_scale_sends_the_axis_past_its_target_beyond_the_dirt() {
    let dirt = fault("load_encoder", "dirt", ", position_m = 0.2");
    let (on, tight) = ("effects.load_encoder = true", "effects.gearbox_backlash = false");
    for (to, by_hand) in [(0.15, 0.0), (0.3, 2e-4)] {
        let off = sent(&mut lossless(&[on, tight, &dirt]), to) - sent(&mut lossless(&[on, tight]), to);
        assert!((off - by_hand).abs() < 1e-7, "sent to {to}: {off} m, by hand {by_hand}");
    }
}

/// By hand: a reference switch that sits a millimetre further on has every place read a millimetre short, so the axis goes a millimetre too far. One
/// pressed all the time has the axis take where it stands for its lower end. One that never comes leaves the drives off. A fault that comes
/// with the machine homed shows at the next homing.
#[test]
fn an_axis_homed_on_a_bad_switch_is_off_by_as_much() {
    let (id, low, _) = axis();
    let part = format!("reference_switch.{id}");
    let start = pose(&lossless(&[]))[0];
    let sound = sent(&mut lossless(&[]), 0.3);
    let moved = sent(&mut lossless(&[&fault(&part, "moved", "")]), 0.3);
    assert!((moved - sound - 1e-3).abs() < 1e-5, "{} m, by hand 1e-3", moved - sound);
    let stuck = sent(&mut lossless(&[&fault(&part, "stuck", "")]), low + 0.1);
    assert!((stuck - start - 0.1).abs() < 1e-4, "{stuck} m, by hand {}", start + 0.1);
    let mut lost = lossless(&[&fault(&part, "lost", "")]);
    assert!(!lost.control.enabled());
    lost.command(Command::Enable).unwrap();
    assert!(!lost.control.enabled());
    let mut later = lossless(&[&fault(&part, "moved", ", start_s = 0.1")]);
    let before = sent(&mut later, 0.3);
    later.command(Command::Disable).unwrap();
    later.command(Command::Enable).unwrap();
    let after = sent(&mut later, 0.2) - sent(&mut lossless(&[]), 0.2);
    assert!((before - sound).abs() < 1e-6 && (after - 1e-3).abs() < 3e-5, "{} m, then {after} m", before - sound);
}

/// By hand: on a delta the switch is an arm's: 0.005 rad further on at the gearbox's output puts the platform where the arms' angles are with that one
/// 0.005 rad on.
#[test]
fn an_arm_of_a_delta_homed_wrong_puts_the_platform_off() {
    let entry = find("delta-d3").unwrap();
    let first = Sim::new(entry, &entry.config()).unwrap().machine.motors()[0].id;
    let part = format!("reference_switch.{first}");
    let rest = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, entry.config(), edits)).unwrap();
        sim.run(0.5, |_| {});
        sim
    };
    let (sound, off) = (rest(&[]), rest(&[&fault(&part, "moved", "")]));
    // Standing where it was homed it takes the same arm angles for others.
    let believed = |sim: &Sim| sim.control.drives.iter().map(|d| d.pos_set).collect::<Vec<_>>();
    let ratio = entry.config().f64("gearbox.ratio").unwrap();
    let by: Vec<f64> = believed(&off).iter().zip(believed(&sound)).map(|(a, b)| a - b).collect();
    assert!((by[0] + 0.005 * ratio).abs() < 1e-9 && by[1].abs() < 1e-9 && by[2].abs() < 1e-9, "{by:?} rad");
    // Sent to the pose the sound one is sent to, it is off by that angle's way.
    let target: Vec<f64> =
        sound.machine.axes().iter().zip(pose(&sound)).map(|(a, x)| x + 0.1 * (a.max - a.min).min(0.3)).collect();
    let at = |mut sim: Sim| {
        sim.command(Command::MoveTo(target.clone())).unwrap();
        sim.run(1.5, |_| {});
        pose(&sim)
    };
    let (sound, off) = (at(sound), at(off));
    let machine = (entry.build)(&entry.config()).unwrap();
    let (mut angle, mut here, mut there) = (vec![0.0; 3], vec![0.0; 3], vec![0.0; 3]);
    machine.inverse(&target, &mut angle);
    machine.forward(&angle, &mut here);
    angle[0] += 0.005 * ratio;
    machine.forward(&angle, &mut there);
    for i in 0..3 {
        let (is, by_hand) = (off[i] - sound[i], there[i] - here[i]);
        assert!((is - by_hand).abs() < 3e-5, "axis {i}: {is} m, by hand {by_hand} m");
    }
}

/// By hand: an axis whose reference sits 50 mm too far on, sent to the end of its travel, runs 50 mm beyond it, onto the limit switch 10 mm beyond:
/// it trips there. With the limit switch dead it goes on. A pressed one lets it go nowhere, and one 50 mm further in stops a sound axis 40 mm
/// before its end.
#[test]
fn a_limit_switch_stops_an_axis_that_runs_on_unless_it_is_the_one_that_failed() {
    let (id, _, high) = axis();
    let limit = format!("limit_switch.{id}");
    let far = format!(r#"{{ part = "reference_switch.{id}", kind = "moved" }}"#);
    let run = |faults: &[String]| {
        let on = ["limit_switch.overtravel_m = 0.01", "fault_law.reference_switch_moved_at_full_m = 0.05"];
        let list = format!("fault = [{}]", faults.join(", "));
        let mut sim = lossless(&[&on[..], &["effects.hard_stops = false", &list]].concat());
        sim.command(Command::MoveTo(vec![high])).unwrap();
        sim.run(1.5, |_| {});
        (sim.control.fault.clone(), pose(&sim)[0])
    };
    let bad = |kind: &str| format!(r#"{{ part = "{limit}", kind = "{kind}" }}"#);
    let (none, at) = run(&[]);
    assert!(none.is_none() && (at - high).abs() < 1e-3, "{none:?} at {at} m");
    let (caught, _) = run(std::slice::from_ref(&far));
    let caught = caught.expect("no trip");
    assert!(caught.monitor == Monitor::LimitSwitch && (caught.pose[0] - high - 0.01).abs() < 1e-4, "{caught:?}");
    let (none, at) = run(&[far, bad("lost")]);
    assert!(none.is_none() && (at - high - 0.05).abs() < 1e-3, "{none:?} at {at} m");
    assert_eq!(run(&[bad("stuck")]).0.unwrap().monitor, Monitor::LimitSwitch);
    let moved = run(&[bad("moved")]).0.unwrap();
    assert!((moved.pose[0] - high + 0.04).abs() < 1e-3, "{moved:?}");
}

/// By hand: a winding 100 K warm behind a trip at 120 K: a sensor that reads 40 K too much trips the drive at once, a sound one does not. At a trip of 80 K
/// the sound one trips and one that reads 40 K too little lets the winding cook.
#[test]
fn a_temperature_sensor_that_is_off_trips_too_soon_or_not_at_all() {
    let trips = |most: f64, kind: Option<&str>| {
        let list = kind.map_or("fault = []".into(), |k| fault("motor.m", k, ""));
        let most = format!("drive.motor_temperature_trip_rise_k = {most:?}");
        let mut sim =
            lossless(&["effects.winding_heating = true", "motor.start_temperature_rise_k = 100.0", &most, &list]);
        sim.run(0.01, |_| {});
        sim.control.fault.as_ref().map(|f| f.monitor)
    };
    let hot = Some(Monitor::MotorTemperature);
    assert_eq!((trips(120.0, None), trips(120.0, Some("temperature_sensor_high"))), (None, hot));
    assert_eq!((trips(80.0, None), trips(80.0, Some("temperature_sensor_low"))), (hot, None));
}

/// By hand: phase a's sensor 0.05 of the rated 2.822 A off is 2/3 of that along the phase, so the drive's current is wrong by 0.0941 A x sin 4 theta:
/// 0.0423 N m, four times a revolution. One that reads a tenth too much takes 2/3 x 0.1 x sin^2 of the current away: 1/30 of 0.1 N m on average.
#[test]
fn a_current_sensor_that_is_off_makes_the_torque_swing_with_the_electrical_angle() {
    let run = |kind: &str| {
        let mut sim = lossless(&[&fault("motor.m", kind, "")]);
        sim.set_drive_mode(0, DriveMode::Torque(0.1)).unwrap();
        let (mut angle, mut speed) = (vec![0.0], vec![0.0]);
        sim.run(0.05, |_| {});
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        let from = angle[0];
        let mut sums = [0.0; 4];
        // (Over whole electrical turns: weighted by the way, not by the time.)
        while angle[0] - from < 8.0 * std::f64::consts::PI {
            sim.step();
            sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
            let (e, way) = (4.0 * angle[0], speed[0] * sim.dt);
            let torque = sim.torque[0];
            sums = [
                sums[0] + torque * way,
                sums[1] + torque * e.sin() * way,
                sums[2] + torque * e.cos() * way,
                sums[3] + way,
            ];
        }
        [sums[0] / sums[3], 2.0 * sums[1].hypot(sums[2]) / sums[3]]
    };
    let [mean, swing] = run("current_offset");
    assert!((swing / 0.0423 - 1.0).abs() < 0.05 && (mean - 0.1).abs() < 2e-3, "{swing} N m on {mean} N m");
    let [mean, _] = run("current_gain");
    assert!((mean / (0.1 * (1.0 - 1.0 / 30.0)) - 1.0).abs() < 3e-3, "{mean} N m");
}

/// By hand: a controller that computes a setpoint every fourth cycle changes it 75 times in the 300 cycles of 0.3 s.
#[test]
fn a_slow_controller_gives_a_setpoint_every_fourth_cycle() {
    let changes = |edits: &[&str]| {
        let mut sim = lossless(edits);
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        let (mut last, mut n) = (f64::NAN, 0);
        sim.run(0.3, |s| {
            let now = s.control.drives[0].pos_set;
            n += usize::from(now != last);
            last = now;
        });
        n
    };
    let (sound, slow) = (changes(&[]), changes(&[&fault("fieldbus", "plc_slow", "")]));
    assert!(sound >= 290 && slow.abs_diff(sound / 4) <= 2, "{slow} of {sound}");
}

/// By hand: a dancer whose sensor reads 5 mm too much is trimmed to 5 mm on the other side of its middle.
#[test]
fn a_dancer_whose_sensor_drifts_stands_as_far_off_its_middle() {
    let entry = find("winder").unwrap();
    let rest = |edits: &[&str]| {
        let mut sim =
            Sim::new(entry, &with(entry, entry.config(), &[&["effects.dancer_friction = false"], edits].concat()))
                .unwrap();
        sim.run(8.0, |_| {});
        sim.state[2]
    };
    let off = rest(&[&fault("dancer", "sensor_drift", "")]) - rest(&[]);
    assert!((off + 5e-3).abs() < 2e-4, "{off} m, by hand -5e-3 m");
}

/// A fault of a switch the machine or the config does not have says so.
#[test]
fn a_switch_that_is_not_there_is_refused() {
    let (id, ..) = axis();
    let refused = |part: &str, kind: &str| {
        let entry = find("single-axis").unwrap();
        let mut cfg = machine_single_axis::lossless_config();
        let named = sim_components::set_config_text(entry, &mut cfg, &fault(part, kind, ""))
            .and_then(|()| Sim::new(entry, &cfg).map(drop));
        let Err(ConfigError::Part(key, _)) = named else { panic!("{part}/{kind}: {named:?}") };
        key
    };
    assert_eq!(refused(&format!("limit_switch.{id}"), "lost"), "error-fault-needs-value");
    assert_eq!(refused("reference_switch.nowhere", "moved"), "error-fault-unknown-part");
    assert_eq!(refused("load_encoder", "dirt"), "error-fault-needs-effect");
}
