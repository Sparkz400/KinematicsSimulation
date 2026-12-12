//! The faults of the sensors and the fieldbus (`motor.<id>`: `encoder_freeze`, `encoder_noise`, `encoder_eccentricity`;
//! `load_encoder`: `offset`; `fieldbus`: `frame_loss`, `latency`), on the single axis with every loss off, against hand
//! calculations.

use sim_components::{Command, Sim};
use sim_machines::find;

fn sim(edits: &[&str], faults: &[String]) -> Sim {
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

fn fault(part: &str, kind: &str, extra: &str) -> String {
    format!(r#"{{ part = "{part}", kind = "{kind}", severity = 1.0, {extra} }}"#)
}

fn position(sim: &Sim) -> f64 {
    let (mut pos, mut vel) = (vec![0.0], vec![0.0]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos[0]
}

fn motor_angle(sim: &Sim) -> f64 {
    let (mut pos, mut vel) = (vec![0.0], vec![0.0]);
    sim.machine.motor_state(&sim.state, &mut pos, &mut vel);
    pos[0]
}

/// A stuck encoder keeps its last reading while the motor runs on (the loop, reading a motor that stands still, drives it
/// away: the reading is off by tens of rad), and a dropout, the same fault intermittent, is off only while it lasts: on from 0.05
/// to 0.15 s of every 0.2 s, the profile alone (1250 rad/s2 from rest) takes the motor 1250 / 2 (0.149^2 - 0.05^2) = 12 rad
/// in that time, which the reading is behind by at least (the loop, seeing no motion, pushes harder), and by 0.17 s, in the
/// healthy part, it reads right again (the drive then trips on the overshoot the blind spell caused).
#[test]
fn a_frozen_encoder_stops_reading_and_a_dropout_only_for_a_while() {
    let error_at = |faults: &[String], times: &[f64]| {
        let mut sim = sim(&[], faults);
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        let (mut out, mut reading, mut held) = (Vec::new(), f64::NAN, true);
        while sim.time() < 0.6 {
            sim.step();
            let d = &sim.control.drives[0];
            if sim.time() > 0.12 && sim.time() < 0.5 {
                reading = if reading.is_nan() { d.encoder() } else { reading };
                held &= d.encoder() == reading;
            }
            if times.iter().any(|t| (sim.time() - t).abs() < 0.5 * sim.dt) {
                out.push((d.encoder() - motor_angle(&sim)).abs());
            }
        }
        (out, held)
    };
    // (The reading is the sample from the start of the step: a healthy one lags by the motor's way in a step, 0.03 rad.)
    assert!(error_at(&[], &[0.149, 0.17, 0.55]).0.iter().all(|e| *e < 0.05));
    let (stuck, held) = error_at(&[fault("motor.m", "encoder_freeze", "start_s = 0.05")], &[0.55]);
    assert!(held, "the reading moved while the encoder was frozen");
    assert!(stuck[0] > 30.0, "{} rad off", stuck[0]);
    let dropout =
        fault("motor.m", "encoder_freeze", r#"start_s = 0.05, pattern = "intermittent", period_s = 0.2, duty = 0.5"#);
    let (e, _) = error_at(&[dropout], &[0.149, 0.17]);
    assert!(e[0] > 12.0 && e[1] < 0.5, "{e:?} rad off, by hand at least 12 and about 0");
}

/// Noise on the reading, by hand: at rest the reading differs from the motor's angle by the noise alone, whose standard
/// deviation is severity 1 times the law's, here set to 1 mrad. A few thousand independent samples fix it to about 2 %.
#[test]
fn a_noisy_encoder_reads_the_motor_with_the_noise_the_law_gives() {
    let mut sim = sim(&["fault_law.encoder_noise_at_full_rad = 0.001"], &[fault("motor.m", "encoder_noise", "")]);
    sim.run(0.05, |_| {});
    let mut errors = Vec::new();
    for _ in 0..4000 {
        sim.step();
        // (A new sample every second step, the velocity loop's cycle: twice the same one is counted once.)
        if ((sim.time() / sim.dt).round() as u64).is_multiple_of(2) {
            errors.push(sim.control.drives[0].encoder() - motor_angle(&sim));
        }
    }
    let mean = errors.iter().sum::<f64>() / errors.len() as f64;
    let sd = (errors.iter().map(|e| (e - mean).powi(2)).sum::<f64>() / errors.len() as f64).sqrt();
    assert!((sd / 0.001 - 1.0).abs() < 0.06, "{sd} rad, by hand 0.001");
}

/// An eccentric disc reads the angle plus amplitude × sin(angle): over a move of 50 rad, eight revolutions, the reading's error
/// goes through the whole amplitude, 10 mrad at severity 1, and never beyond (the healthy reading's lag is 0.03 rad, so the move
/// is compared with the healthy one step by step).
#[test]
fn an_eccentric_encoder_is_off_by_its_amplitude_once_a_revolution() {
    let worst = |faults: &[String]| {
        let mut sim = sim(&[], faults);
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        let mut worst = 0.0f64;
        while sim.time() < 0.6 {
            sim.step();
            worst = worst.max((sim.control.drives[0].encoder() - motor_angle(&sim)).abs());
        }
        worst
    };
    // The speed here is 250 rad/s at most, so that the lag is at most 0.03 rad: the amplitude shows beside it as a sum of both.
    let (healthy, eccentric) = (worst(&[]), worst(&[fault("motor.m", "encoder_eccentricity", "")]));
    assert!(eccentric - healthy > 0.0095 && eccentric - healthy < 0.0105 + 0.002, "{healthy} -> {eccentric} rad");
}

/// The scale on the load slipped by 0.5 mm: the position loop closes on it, so the carriage rests 0.5 mm short of the target
/// (the scale reads 0.5 mm more than the carriage is).
#[test]
fn a_slipped_load_scale_leaves_the_carriage_short_by_the_slip() {
    let rest = |faults: &[String]| {
        let mut sim = sim(&["effects.load_encoder = true"], faults);
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        sim.run(3.0, |_| {});
        position(&sim) - 0.3
    };
    assert!(rest(&[]).abs() < 3e-5);
    let off = rest(&[fault("load_encoder", "offset", "")]);
    assert!((off + 0.0005).abs() < 3e-5, "{off} m, by hand -0.0005");
}

/// (how often the drive's setpoint changed in 0.3 s, the longest it went without a fresh frame in s)
fn pos_set_changes(faults: &[String], edits: &[&str]) -> (usize, f64) {
    let mut sim = sim(edits, faults);
    sim.command(Command::MoveTo(vec![0.3])).unwrap();
    let (mut last, mut changes, mut stale) = (f64::NAN, 0, 0.0f64);
    while sim.time() < 0.3 {
        sim.step();
        let now = sim.control.drives[0].pos_set;
        if now != last {
            changes += 1;
        }
        last = now;
        stale = stale.max(sim.control.drives[0].since_setpoint);
    }
    (changes, stale)
}

/// Frame loss: with the law at 0.5 half the frames are lost and the drives keep the one before, so their setpoint changes
/// in half the profile cycles of a move that changes it in every one: 0.5 of the 300 cycles of 0.3 s, by hand 150 (the
/// stream is pseudo-random, so within 25). At 1 no frame after the first gets through.
#[test]
fn a_lossy_fieldbus_holds_the_last_setpoint_in_the_share_of_cycles_it_loses() {
    let all = pos_set_changes(&[], &[]).0;
    assert!(all >= 290, "{all} changes in 300 cycles");
    let half = pos_set_changes(&[fault("fieldbus", "frame_loss", "")], &["fault_law.frame_loss_at_full = 0.5"]).0;
    assert!((half as f64 - 0.5 * all as f64).abs() < 25.0, "{half} changes of {all}");
    let (none, stale) =
        pos_set_changes(&[fault("fieldbus", "frame_loss", "")], &["fault_law.frame_loss_at_full = 1.0"]);
    assert!(none <= 3, "{none} changes with every frame lost");
    // A lost frame is no fresh setpoint: the drive's clock since the last one runs on, to most of the 0.3 s.
    assert!(stale > 0.2, "the clock since the last setpoint was reset: {stale} s");
}

/// Latency: 4 profile cycles of 1 ms more in every frame, so that at the move's peak speed (250 rad/s, no acceleration
/// there) the setpoint the drive has is 4 ms older: 1 rad behind the healthy one.
#[test]
fn a_slow_fieldbus_makes_the_setpoint_old_by_the_cycles_it_adds() {
    let at_peak = |faults: &[String], edits: &[&str], when: Option<f64>| {
        let mut sim = sim(edits, faults);
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        let (mut fastest, mut time, mut set) = (0.0f64, 0.0, 0.0);
        while sim.time() < 0.5 {
            sim.step();
            let d = &sim.control.drives[0];
            let at = when.map_or(d.measured_speed().abs() > fastest, |t| (sim.time() - t).abs() < 0.5 * sim.dt);
            if at {
                (fastest, time, set) = (d.measured_speed().abs(), sim.time(), d.pos_set);
            }
        }
        (time, set)
    };
    let (time, healthy) = at_peak(&[], &[], None);
    let (_, late) =
        at_peak(&[fault("fieldbus", "latency", "")], &["fault_law.latency_cycles_at_full = 4.0"], Some(time));
    assert!(((healthy - late) - 1.0).abs() < 0.05, "{} rad behind at {time} s, by hand 1", healthy - late);
}
