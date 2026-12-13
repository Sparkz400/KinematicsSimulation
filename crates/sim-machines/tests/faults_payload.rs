//! The faults of the payload (`payload`: `mass_error`, `drop`), on the single axis standing vertical with every loss off,
//! against hand calculations. The controller believes the payload it was configured with.

use sim_components::Sim;
use sim_machines::find;

fn sim(edits: &[&str], fault: Option<&str>) -> Sim {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    sim_components::set_config_text(entry, &mut cfg, "geometry.incline_deg = 90.0").unwrap();
    for e in edits {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap();
    }
    if let Some(f) = fault {
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{f}]")).unwrap();
    }
    Sim::new(entry, &cfg).unwrap()
}

fn fault(kind: &str, start_s: f64) -> String {
    format!(r#"{{ part = "payload", kind = "{kind}", severity = 1.0, start_s = {start_s:?} }}"#)
}

/// What the drive holds the carriage with, N m, after 4 s, and its speed (the lossless axis never quite settles).
fn hold(sim: &mut Sim) -> (f64, f64) {
    sim.run(4.0, |_| {});
    let d = &sim.control.drives[0];
    assert!(d.measured_speed().abs() < 0.1, "still moving: {} rad/s", d.measured_speed());
    (d.torque, d.measured_speed())
}

/// A payload that weighs 0.5 more than the controller thinks (the shipped law at severity 1): the carriage of 4 kg and the
/// payload of 2 kg become 4 and 3, and the weight the drive holds goes 6 to 7 kg, by hand 7 / 6 = 1.1667 times the torque
/// (0.2354 N m: 6 kg times 9.81 times the 0.02 m pulley radius over the ratio of 5).
#[test]
fn a_payload_heavier_than_believed_takes_that_much_more_torque_to_hold() {
    let healthy = hold(&mut sim(&[], None)).0;
    assert!((healthy - 0.2354).abs() < 0.002, "{healthy} N m");
    let heavy = hold(&mut sim(&[], Some(&fault("mass_error", 0.0)))).0;
    assert!((heavy / healthy - 7.0 / 6.0).abs() < 0.01, "{heavy} N m against {healthy} N m, by hand 7/6");
}

/// A payload dropped at 0.1 s while the controller goes on thinking it holds it: the weight is 4 kg, not 6, by hand 2 / 3 of
/// the torque, and the potential energy of the 2 kg it lost, 2 kg times 9.81 times the carriage's height of 0.1 m above its
/// zero, 1.96 J, leaves the machine and is the energy budget's row `fault`.
#[test]
fn a_dropped_payload_makes_the_drive_hold_less_and_the_energy_goes_to_the_fault_row() {
    let healthy = hold(&mut sim(&[], None)).0;
    let mut dropped = sim(&[], Some(&fault("drop", 0.1)));
    let torque = hold(&mut dropped).0;
    assert!((torque / healthy - 2.0 / 3.0).abs() < 0.01, "{torque} N m against {healthy} N m, by hand 2/3");
    assert!((dropped.fault_energy + 1.962).abs() < 0.05, "{} J, by hand -1.962", dropped.fault_energy);
}

/// Without the payload effect there is no payload to fail: refused, naming the effect.
#[test]
fn a_payload_fault_without_the_payload_effect_is_refused() {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    sim_components::set_config_text(entry, &mut cfg, "effects.payload = false").unwrap();
    sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{}]", fault("drop", 0.0))).unwrap();
    assert!(Sim::new(entry, &cfg).is_err());
}

/// A snapshot taken with the heavy payload, restored into a simulation that has not run yet, has the heavy plant again, so
/// that the carriage is held with the heavy payload's torque and not the configured one's.
#[test]
fn a_restore_brings_back_the_plant_with_the_mass_it_had() {
    let fault = fault("mass_error", 0.0);
    let mut a = sim(&[], Some(&fault));
    a.run(1.0, |_| {});
    let snapshot = a.snapshot();
    let mut b = sim(&[], Some(&fault));
    b.restore(&snapshot).unwrap();
    // At once, before any step: the machine's energy is the one the heavy payload has at the snapshot's state.
    let (ea, eb) = (a.machine.energy(&a.state), b.machine.energy(&b.state));
    assert!((ea - eb).abs() < 1e-9 * ea.abs().max(1.0), "{eb} J against {ea} J");
    let (held, _) = hold(&mut b);
    assert!((held - 0.2354 * 7.0 / 6.0).abs() < 0.004, "{held} N m, by hand 0.2746");
}

fn cruise_torque(edits: &[&str], fault: Option<&str>) -> (f64, f64) {
    let mut sim = {
        let entry = find("single-axis").unwrap();
        let mut cfg = machine_single_axis::lossless_config();
        for e in edits {
            sim_components::set_config_text(entry, &mut cfg, e).unwrap();
        }
        if let Some(f) = fault {
            sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{f}]")).unwrap();
        }
        Sim::new(entry, &cfg).unwrap()
    };
    sim.command(sim_components::Command::MoveTo(vec![0.3])).unwrap();
    let (mut fastest, mut torque) = (0.0f64, 0.0);
    while sim.time() < 0.5 {
        sim.step();
        let d = &sim.control.drives[0];
        if d.measured_speed().abs() > fastest {
            (fastest, torque) = (d.measured_speed().abs(), d.torque);
        }
    }
    (torque, fastest)
}

/// Air 25 K warmer (the shipped law at severity 1, 20 to 45 degC): the guide's viscous coefficient follows the lubricant's
/// viscosity, exp(B (1/T - 1/T_ref)) with B = 4000 K, which at 45 degC is 0.3422 of the reference one. At the move's peak speed,
/// where nothing accelerates, the drive's torque is the friction's, so it falls by (1 - 0.3422) times the viscous force 20 N s/m
/// times the speed, at the motor through r / ratio, 0.02 / 5.
#[test]
fn a_warmer_air_thins_the_guide_oil_and_the_drive_needs_less_torque_at_speed() {
    let edits = ["effects.guide_friction = true", "effects.thermal_feedback = true"];
    let (cold, w) = cruise_torque(&edits, None);
    let fault = r#"{ part = "ambient", kind = "rise", severity = 1.0 }"#;
    let (warm, _) = cruise_torque(&edits, Some(fault));
    let viscous_at_peak = 20.0 * (w * 0.02 / 5.0) * 0.02 / 5.0;
    let by_hand = viscous_at_peak * (1.0 - (4000.0f64 * (1.0 / 318.15 - 1.0 / 293.15)).exp());
    assert!(((cold - warm) / by_hand - 1.0).abs() < 0.05, "{} N m less, by hand {by_hand} N m", cold - warm);
}

/// The mean torque the drive gives over the last part of the cycle's dwells, N m.
fn dwell_torque(fault: Option<&str>, edits: &[&str]) -> f64 {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    for e in ["effects.process_force = true", "geometry.incline_deg = 0.0"].iter().chain(edits) {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap();
    }
    if let Some(f) = fault {
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{f}]")).unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(sim_components::Command::StartCycle).unwrap();
    let (mut sum, mut n) = (0.0, 0);
    while sim.time() < 4.0 {
        sim.step();
        if sim.control.dwell_progress().is_some_and(|p| p > 0.8) {
            sum += sim.control.drives[0].torque.abs();
            n += 1;
        }
    }
    assert!(n > 100, "no dwell seen");
    sum / n as f64
}

/// A process force 3 times what it was configured at (the shipped law of 2 at severity 1) while the cycle dwells: on the
/// level axis the drive holds the 20 N configured against the carriage at the motor torque 20 N times r / ratio = 0.08 N m,
/// and the faulty process force of 60 N at 0.24 N m.
#[test]
fn a_process_force_spike_makes_the_drive_hold_that_much_more_while_the_cycle_dwells() {
    let healthy = dwell_torque(None, &[]);
    assert!((healthy - 0.08).abs() < 0.004, "{healthy} N m, by hand 0.08");
    let spike = r#"{ part = "process", kind = "force_spike", severity = 1.0 }"#;
    let spiked = dwell_torque(Some(spike), &[]);
    assert!((spiked - 0.24).abs() < 0.008, "{spiked} N m, by hand 0.24");
}

/// The motor torques the tripod holds its platform with after 3 s, for a payload centre of gravity shifted by a fault.
fn tripod_hold(severity: Option<f64>) -> Vec<f64> {
    let entry = find("tripod").unwrap();
    let mut cfg = machine_tripod::lossless_config();
    if let Some(s) = severity {
        let fault = format!(r#"{{ part = "payload", kind = "cog_shift", severity = {s:?} }}"#);
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{fault}]")).unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.run(3.0, |_| {});
    sim.control.drives.iter().map(|d| d.torque).collect()
}

/// The platform holds the payload with torques that are linear in where its centre is (the moment of its weight about the
/// platform): at the shipped law of 2, severity 1 puts the centre at 3 times its offset, severity 0.5 at 2 times, so that the
/// change of each motor's torque from the healthy one is twice as large at 1 as at 0.5, by hand 2 (0.5 and 1 are steps of the
/// plant's rebuild, 0.05, exactly).
#[test]
fn a_payload_centre_of_gravity_shifted_changes_the_hold_torques_in_proportion_to_the_shift() {
    let healthy = tripod_hold(None);
    let (half, full) = (tripod_hold(Some(0.5)), tripod_hold(Some(1.0)));
    let (d_half, d_full): (Vec<f64>, Vec<f64>) =
        (0..healthy.len()).map(|k| (half[k] - healthy[k], full[k] - healthy[k])).unzip();
    let most = d_full.iter().fold(0.0f64, |m, d| m.max(d.abs()));
    assert!(most > 0.05, "the shift changed no torque: {d_full:?}");
    for (h, f) in d_half.iter().zip(&d_full) {
        assert!((f - 2.0 * h).abs() < 0.02 * most, "{f} against twice {h}");
    }
}

/// A machine with no value for the payload's centre cannot have it shifted: refused, naming the value.
#[test]
fn a_centre_of_gravity_fault_on_a_machine_without_one_is_refused() {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{}]", fault("cog_shift", 0.0))).unwrap();
    let error = Sim::new(entry, &cfg).err().expect("refused");
    assert!(matches!(error, sim_core::ConfigError::Part("error-fault-needs-value", _)), "{error:?}");
}

/// The single axis standing vertical, with the faults `specs` injected one after the other at the start (`Sim::inject`, as the
/// FMU, OPC UA and Python do), held for 4 s: the torque that holds the carriage, N m.
fn injected_hold(specs: &[&str]) -> f64 {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    sim_components::set_config_text(entry, &mut cfg, "geometry.incline_deg = 90.0").unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    for spec in specs {
        sim.inject(entry, &mut cfg, spec).unwrap();
    }
    hold(&mut sim).0
}

/// The same fault injected twice is the fault once, not a payload that is 0.5 heavier twice over: by hand the weight goes 6 to
/// 7 kg, 7 / 6 of 0.2354 N m = 0.2746 N m (compounded, 2 kg x 1.5 x 1.5 = 4.5 kg, 8.5 / 6 = 0.3335 N m). A later one of the same
/// part and kind replaces the earlier from its start, so that severity 0 clears the fault and 0.5 replaces severity 1.
#[test]
fn a_fault_injected_again_replaces_the_earlier_one_of_its_part_and_kind() {
    let once = injected_hold(&["payload:mass_error:1"]);
    assert!((once - 0.2354 * 7.0 / 6.0).abs() < 0.004, "{once} N m, by hand 0.2746");
    let twice = injected_hold(&["payload:mass_error:1", "payload:mass_error:1"]);
    assert!((twice - once).abs() < 1e-9, "{twice} N m twice, {once} N m once");
    let cleared = injected_hold(&["payload:mass_error:1", "payload:mass_error:0"]);
    assert!((cleared - 0.2354).abs() < 0.002, "{cleared} N m, by hand 0.2354 (healthy)");
    // Weight 4 + 2 x 1.25 = 6.5 kg: 6.5 / 6 of 0.2354 N m = 0.2550 N m.
    let half = injected_hold(&["payload:mass_error:1", "payload:mass_error:0.5"]);
    assert!((half - 0.2354 * 6.5 / 6.0).abs() < 0.004, "{half} N m, by hand 0.2550");
}
