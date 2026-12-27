//! Pressing on a workpiece with a force, and driving to a fixed stop at a limited torque (`sim_components::press`).

mod hand;

use sim_components::{Command, Sim, StopCategory, analysis, load_config, set_config_text};
use sim_core::Config;
use sim_machines::find;

/// The belt axis with a workpiece whose face is at 0.5 m, `segment` its one way there and a second one back.
fn axis(contact: &str, segment: &str) -> Config {
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    for line in contact.lines().filter(|l| !l.is_empty()) {
        set_config_text(entry, &mut cfg, line).unwrap_or_else(|e| panic!("{line}: {e:?}"));
    }
    let back = "{ target = [0.4], dwell_s = 0.2, payload = true }";
    set_config_text(entry, &mut cfg, &format!("cycle.segment = [{segment}, {back}]")).unwrap();
    cfg
}

/// Without friction, elasticity and every other loss: what the hand calculations below are for.
fn bare(cfg: &mut Config) {
    let on = ["velocity_feedforward", "torque_feedforward", "fine_interpolation", "torque_limit"];
    let effects: Vec<String> = cfg.get("effects").unwrap().as_table().unwrap().keys().cloned().collect();
    for name in effects {
        cfg.set(&format!("effects.{name}"), on.contains(&name.as_str()).into()).unwrap();
    }
}

const FACE: &str = "contact.axis = 'x'\ncontact.direction = 1\ncontact.position_m = 0.5\n\
    contact.stiffness_n_per_m = 1e6\ncontact.damping_ns_per_m = 0";
const SENSOR: &str = "force_control.source = 'sensor'\nforce_control.gain_m_per_ns = 2e-5\n\
    force_control.sensor_delay_s = 0\nforce_control.sensor_noise_n = 0\nforce_control.tolerance_n = 4";
const PRESS: &str = "{ target = [0.5], dwell_s = 0, payload = true, press = { force_n = 200, approach_m_s = 0.05, max_travel_m = 0.01, hold_s = 0.5 } }";

fn started(cfg: &Config) -> Sim {
    let entry = find("single-axis").unwrap();
    let mut sim = Sim::new(entry, &{
        let mut cfg = cfg.clone();
        cfg.set("cycle.start", toml::Value::Array(vec![0.4.into()])).ok();
        cfg
    })
    .unwrap();
    sim.control.command(Command::StartCycle, sim.machine.as_ref()).unwrap();
    sim
}

/// v = K_f (F_set - F) and F = k x make dF/dt = K_f k (F_set - F): a first order lag of T = 1 / (5e-4 * 1e4) = 200 ms
/// on a workpiece so soft that the servo counts for nothing beside it. From 10 % of the force on it takes T until the 90 %
/// left are down to 90 / e; it never goes over 200 N, and the way is 200 / 1e4 = 20 mm.
#[test]
fn the_force_rises_with_the_time_constant_of_the_gain_and_the_stiffness() {
    let soft = format!("{FACE}\n{SENSOR}\ncontact.stiffness_n_per_m = 1e4\nforce_control.gain_m_per_ns = 5e-4");
    let mut cfg = axis(&soft, &PRESS.replace("0.05,", "0.5,").replace("0.01,", "0.05,").replace("0.5 } }", "2 } }"));
    bare(&mut cfg);
    let mut sim = started(&cfg);
    let (mut reached, mut peak) = (Vec::new(), 0f64);
    while sim.control.pressed().is_empty() && sim.time() < 5.0 {
        sim.step();
        peak = peak.max(sim.workpiece_force);
        for share in [0.1, 1.0 - 0.9 / std::f64::consts::E] {
            if sim.workpiece_force >= 200.0 * share && !reached.iter().any(|(s, _)| *s == share) {
                reached.push((share, sim.time()));
            }
        }
    }
    let t = reached[1].1 - reached[0].1;
    assert!((t - 0.2).abs() < 0.005, "{t} s for the time constant of 200 ms: {reached:?}");
    let p = &sim.control.pressed()[0];
    assert!(p.found && (p.end - 200.0).abs() < 0.2 && peak < 200.5, "{p:?}, peak {peak}");
    assert!((p.travel - 0.02).abs() < 2e-4, "{p:?}");
}

/// The margin the check judges is the one the axis has: settled first, with the gain at which it is 10 degrees what is left
/// of the swing dies away to nothing, with the one at which it is -10 it grows from rounding a hundred thousand times. On
/// 1e6 N/m the servo is no stiffer than the workpiece; 90 degrees less the dead time alone would promise 85 at both.
#[test]
fn the_force_swings_on_where_its_margin_ends() {
    let entry = find("single-axis").unwrap();
    let with = |gain: f64| {
        let mut cfg = axis(&format!("{FACE}\n{SENSOR}\nforce_control.gain_m_per_ns = {gain:e}"), PRESS);
        bare(&mut cfg);
        let long = PRESS.replace("hold_s = 0.5", "hold_s = 4").replace("0.05,", "0.5,");
        set_config_text(entry, &mut cfg, &format!("cycle.segment = [{long}]")).unwrap();
        cfg
    };
    let margin = |gain: f64| {
        let sim = Sim::new(entry, &with(gain)).unwrap();
        sim.control.press_margin(sim.machine.as_ref()).unwrap()
    };
    let gain_for = |wanted: f64| {
        let (mut low, mut high) = (1e-6f64, 1e-2f64);
        for _ in 0..40 {
            let middle = (low * high).sqrt();
            if margin(middle) > wanted { low = middle } else { high = middle }
        }
        low
    };
    // Settled with a small gain first, then a second and a half with this one: the swing over its last 0.2 s.
    let swing = |gain: f64| {
        let mut sim = started(&with(2e-5));
        sim.run(2.5, |_| ());
        sim.reconfigure(entry, &with(gain)).unwrap();
        let mut ends = [f64::INFINITY, f64::NEG_INFINITY];
        sim.run(1.5, |sim| {
            if sim.time() >= 3.8 {
                ends = [ends[0].min(sim.workpiece_force), ends[1].max(sim.workpiece_force)];
            }
        });
        ends[1] - ends[0]
    };
    let (dies, grows) = (swing(gain_for(10.0)), swing(gain_for(-10.0)));
    assert!(dies < 1e-9 && grows > 1e-5, "{dies} {grows}");
}

/// 20 % of the motor's 3.8 N m through the ratio 5 on the pulley of 19.8944 mm radius: 0.76 * 5 / 0.0198944 = 191.01 N at the stop.
/// Without the limit the same way presses with what the motor has.
#[test]
fn at_the_stop_the_axis_pushes_with_its_limited_torque() {
    let stop = "{ target = [0.6], dwell_s = 0.3, payload = true, torque_limit = 0.2, until = 'contact', contact_error_m = 0.002 }";
    let mut cfg = axis(&format!("{FACE}\ncontact.damping_ns_per_m = 2000"), stop);
    bare(&mut cfg);
    let mut sim = started(&cfg);
    let mut held = Vec::new();
    while sim.time() < 3.0 && sim.control.cycle_segment() == Some(0) || sim.time() < 0.05 {
        sim.step();
        if sim.control.dwell_progress().is_some_and(|d| d > 0.9) && sim.control.cycle_segment() == Some(0) {
            held.push(sim.workpiece_force);
        }
    }
    let p = sim.control.pressed()[0].clone();
    assert!(p.found && p.travel < 0.11, "{p:?}");
    assert!(!held.is_empty() && (held[held.len() - 1] - 191.01).abs() < 1.0, "{:?}", held.last());
    // On its way back it leaves the stop and reaches its target.
    sim.run(0.4, |_| ());
    assert!(sim.workpiece_force == 0.0, "{}", sim.workpiece_force);
}

/// A stop by category 1 on the way to a fixed stop brakes with the motor's whole torque, as the ramp (OFF3) of a drive that
/// trips does: the segment's limit was for the push at the stop. The axis runs as far on as without the limit.
/// By hand, the speed v at 80 mm of the way and 5 % of the 3.8 N m: 0.19 * 5 / 0.02 = 47.5 N on some 8 kg is 6 m/s2,
/// v^2 / 12 of way; the whole torque's 950 N would stop it in a twentieth of that.
#[test]
fn a_category_one_stop_brakes_with_the_whole_torque_also_on_the_way_to_a_stop() {
    let runs_on = |limit: &str| {
        let way = format!("{{ target = [0.6], dwell_s = 0.3, payload = true{limit} }}");
        let mut cfg = axis(&FACE.replace("0.5", "1.0"), &way);
        bare(&mut cfg);
        let mut sim = started(&cfg);
        let place = |sim: &Sim| {
            let (mut at, mut speed) = ([0.0], [0.0]);
            sim.machine.tool_state(&sim.state, &mut at, &mut speed);
            (at[0], speed[0])
        };
        while place(&sim).0 < 0.48 {
            sim.step();
            assert!(sim.time() < 3.0, "{:?}", place(&sim));
        }
        let (from, speed) = place(&sim);
        sim.command(Command::Halt(StopCategory::One)).unwrap();
        let mut most = from;
        while sim.control.enabled() && sim.time() < 6.0 {
            sim.step();
            most = most.max(place(&sim).0);
        }
        (most - from, speed)
    };
    let (free, limited) = (runs_on(""), runs_on(", torque_limit = 0.05"));
    println!("{free:?} {limited:?}");
    // (Up to here the limit slows the axis itself: the ways are compared by the speed they begin with.)
    let per = |(way, speed): (f64, f64)| way / (speed * speed);
    assert!(per(limited) < 1.5 * per(free), "{limited:?} m on and m/s, without the limit {free:?}");
}

/// The whole axis with its friction, belt and drive: the force is held within its tolerance, the checks pass, and the
/// monitoring that would trip on a blocked axis stays quiet at a stop. A workpiece that is not there fails the way.
#[test]
fn a_press_is_judged_by_its_force_its_overshoot_and_its_way() {
    let entry = find("single-axis").unwrap();
    let with = "ratings.press_max_overshoot = 0.1\nratings.press_min_phase_margin_deg = 45.0";
    let cfg = axis(&format!("{FACE}\n{SENSOR}\n{with}"), PRESS);
    let judged = |cfg: &Config| {
        analysis::verdicts(cfg, &analysis::analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap()).unwrap()
    };
    let all = judged(&cfg);
    for check in ["press-force", "press-overshoot", "press-travel", "press-margin"] {
        let v = all.iter().find(|v| v.check == check).unwrap_or_else(|| panic!("{check}"));
        assert!(v.ok, "{v:?}");
    }
    let mut away = cfg.clone();
    set_config_text(entry, &mut away, "contact.position_m = 0.52").unwrap();
    let all = judged(&away);
    let v = all.iter().find(|v| v.check == "press-travel").unwrap();
    assert!(!v.ok && v.limit == 0.01, "{v:?}");
    // The drives' monitoring lets the stop be.
    let stop = "{ target = [0.6], dwell_s = 0.3, payload = true, torque_limit = 0.3, until = 'contact', contact_error_m = 0.002 }";
    let cfg = axis(&format!("{FACE}\neffects.drive_monitoring = true"), stop);
    let load = analysis::analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    assert!(!load.tripped && load.pressed[0].found, "{:?}", load.pressed);
}

/// From the motor's current the force is read with the friction's error: more than the sensor's, less than the friction.
#[test]
fn the_current_reads_the_force_with_the_frictions_error() {
    let entry = find("single-axis").unwrap();
    let current = SENSOR.replace("'sensor'", "'current'").replace("tolerance_n = 4", "tolerance_n = 20");
    let mut cfg = axis(&format!("{FACE}\n{current}"), &PRESS.replace("0.5 } }", "2 } }"));
    let off = |cfg: &Config| {
        let p = analysis::analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap().pressed[0].clone();
        assert!(p.found, "{p:?}");
        (p.end - 200.0).abs()
    };
    let with_friction = off(&cfg);
    bare(&mut cfg);
    let without = off(&cfg);
    assert!(without < 5.0 && with_friction > 2.0 * without, "{with_friction} {without}");
}

#[test]
fn a_press_needs_its_force_control_and_a_stop_its_torque_limit() {
    let entry = find("single-axis").unwrap();
    let refused = |cfg: &Config| {
        let e = Sim::new(entry, cfg).err().unwrap();
        (e.key(), e.detail().to_string())
    };
    assert_eq!(refused(&axis(FACE, PRESS)).1, "force_control");
    let typo = PRESS.replace("hold_s", "holds");
    assert_eq!(refused(&axis(&format!("{FACE}\n{SENSOR}"), &typo)).1, "cycle.segment[0].press.holds");
    let far = PRESS.replace("max_travel_m = 0.01", "max_travel_m = 2.0");
    assert!(refused(&axis(&format!("{FACE}\n{SENSOR}"), &far)).1.contains("max_travel_m"));
    let stop = "{ target = [0.6], dwell_s = 0.3, payload = true, until = 'contact', contact_error_m = 0.002 }";
    assert_eq!(refused(&axis(FACE, stop)).1, "cycle.segment[0].torque_limit");
    // A file may have the tables, and a misspelt key of them is refused.
    let text = axis(&format!("{FACE}\n{SENSOR}"), PRESS).to_text().unwrap();
    load_config(entry, &text).unwrap();
    assert!(load_config(entry, &text.replace("tolerance_n", "tolerance")).is_err());
}
