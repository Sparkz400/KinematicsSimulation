//! The faults of a machine's drives (`sim_components::inject::drive_parts`, `Drive::faults`), on the single axis with every
//! loss off, against hand calculations. The controller keeps its own parameters, so it does not know of them.

use sim_components::{Command, Sim};
use sim_machines::find;

fn sim(edits: &[&str], fault: Option<&str>) -> Sim {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    for e in edits {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap();
    }
    if let Some(f) = fault {
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{f}]")).unwrap();
    }
    Sim::new(entry, &cfg).unwrap()
}

fn fault_at(kind: &str, severity: f64, start_s: f64) -> String {
    format!(r#"{{ part = "motor.m", kind = "{kind}", severity = {severity:?}, start_s = {start_s:?} }}"#)
}

fn fault(kind: &str, severity: f64) -> String {
    format!(r#"{{ part = "motor.m", kind = "{kind}", severity = {severity:?} }}"#)
}

fn position(sim: &Sim) -> f64 {
    let (mut pos, mut vel) = (vec![0.0], vec![0.0]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos[0]
}

/// A demagnetised rotor, by hand: the axis stands vertical and holds its carriage still, which takes the same torque
/// whatever the motor is (the weight times the pulley radius over the ratio), so the drive, which still counts on the
/// catalogue's torque constant, ends at the current that makes it: severity 0.5 of the shipped 0.4 loses 0.2 of the flux, so
/// the motor makes 0.8 of the torque for its current and holds at 1 / 0.8 = 1.25 times the current, at the same torque.
#[test]
fn a_motor_that_lost_flux_holds_the_same_torque_at_more_current() {
    let hold = |fault: Option<String>| {
        let mut sim = sim(&["geometry.incline_deg = 90.0"], fault.as_deref());
        sim.run(4.0, |_| {});
        let d = &sim.control.drives[0];
        (d.current, d.torque, d.measured_speed())
    };
    let (healthy, worn) = (hold(None), hold(Some(fault("magnet_loss", 0.5))));
    // (With every loss off nothing damps the axis's last swing: it holds within a few hundredths of a rad/s.)
    assert!(healthy.2.abs() < 0.1 && worn.2.abs() < 0.1, "still moving: {healthy:?} {worn:?}");
    assert!((worn.1 / healthy.1 - 1.0).abs() < 0.01, "the torque held: {} against {}", worn.1, healthy.1);
    assert!((worn.0 / healthy.0 - 1.25).abs() < 0.01, "current {} against {} A, by hand 1.25 times", worn.0, healthy.0);
}

/// A drive that cannot give its current, by hand: with the law set to 0.05 (a twentieth of the limit left at severity 1) the
/// torque limit of 3.8 N m is 0.19 N m, and over a cycle that asks 0.34 N m of a healthy drive the faulty one never commands
/// more than that.
#[test]
fn a_drive_that_derates_never_commands_more_than_what_is_left_of_its_limit() {
    let peak = |fault: Option<String>| {
        let mut sim = sim(&["fault_law.current_limit_at_full = 0.05"], fault.as_deref());
        sim.command(Command::StartCycle).unwrap();
        let mut peak = 0.0f64;
        while sim.time() < 3.0 {
            sim.step();
            peak = peak.max(sim.control.drives[0].torque_command.abs());
        }
        let limit = sim.control.motor_drives(sim.machine.as_ref())[0].torque_range(0.0).1;
        (peak, limit)
    };
    let ((healthy, limit), (worn, _)) = (peak(None), peak(Some(fault("current_limit", 1.0))));
    assert!(healthy > 0.05 * limit * 1.5, "the healthy drive commands {healthy} N m of a limit of {limit} N m");
    assert!(worn <= 0.05 * limit * (1.0 + 1e-9), "{worn} N m beyond 0.05 of {limit} N m");
}

/// An encoder that reads 0.2 rad too much (severity 1 of the shipped 0.2 rad) makes the position loop hold the motor 0.2 rad
/// short of where the setpoint is, so the carriage rests that angle short, over the ratio and times the pulley radius:
/// 0.2 * 0.02 / 5 = 0.8 mm, towards where the offset says it already is (negative); the healthy axis stays within 5 um (the last swing nothing damps), so the check is to 2 %.
#[test]
fn an_encoder_with_an_offset_leaves_the_carriage_short_by_the_offset_over_the_ratio() {
    let moved = |fault: Option<String>| {
        let mut sim = sim(&[], fault.as_deref());
        let start = position(&sim);
        sim.run(4.0, |_| {});
        position(&sim) - start
    };
    assert!(moved(None).abs() < 1e-5, "{}", moved(None)); // (the swing of a loss-free axis, 4 um)
    let by_hand = -0.2 * 0.02 / 5.0;
    let worn = moved(Some(fault("encoder_offset", 1.0)));
    assert!((worn - by_hand).abs() < 0.02 * by_hand.abs(), "{worn} m, by hand {by_hand} m");
}

/// A drive fault is the controller's: refused on a motor the machine does not have, on a kind it does not know, and
/// seen in the report as any other.
#[test]
fn a_drive_fault_on_a_motor_that_is_not_there_is_refused() {
    let entry = find("single-axis").unwrap();
    for bad in [r#"{ part = "motor.nope", kind = "magnet_loss" }"#, r#"{ part = "motor.m", kind = "no_such_kind" }"#] {
        let mut cfg = entry.config();
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{bad}]")).unwrap();
        assert!(Sim::new(entry, &cfg).is_err(), "{bad}");
    }
}

/// A restored snapshot has its drive faults as they were (they live in the controller, which the snapshot carries), and a
/// run with a motor that lost flux still closes its energy budget: the winding's back-EMF and the torque both follow the
/// flux, so what the supply gives is what the copper takes, the mechanics get and the winding stores.
#[test]
fn drive_faults_survive_a_restore_and_the_energy_budget_still_closes() {
    let mut a = sim(&[], Some(&fault("magnet_loss", 1.0)));
    a.run(0.2, |_| {});
    let snapshot = a.snapshot();
    assert!((a.control.drives[0].faults.flux_loss - 0.4).abs() < 1e-12);
    let mut b = sim(&[], Some(&fault("magnet_loss", 1.0)));
    b.restore(&snapshot).unwrap();
    assert!((b.control.drives[0].faults.flux_loss - 0.4).abs() < 1e-12 && b.injection.applied == a.injection.applied);

    let mut c = sim(&[], Some(&fault("magnet_loss", 1.0)));
    let load = sim_components::analysis::analyse_cycle_with(&mut c, true).unwrap();
    let budget = load.budget.unwrap();
    assert!(
        budget.unaccounted().abs() < sim_components::analysis::BUDGET_TOLERANCE * budget.supply.abs(),
        "{} of {} J",
        budget.unaccounted(),
        budget.supply
    );
}

/// A stepper has no magnet flux the model could lose: the fault is refused with a message, not left without effect.
#[test]
fn magnet_loss_on_a_stepper_is_refused() {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    sim_components::set_config_text(entry, &mut cfg, "motor.kind = \"stepper\"").unwrap();
    sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{}]", fault("magnet_loss", 1.0))).unwrap();
    let error = Sim::new(entry, &cfg).err().expect("refused");
    assert!(matches!(error, sim_core::ConfigError::Part("error-fault-not-this-motor", _)), "{error:?}");
}

/// The vertical induction lift (machines/induction-lift.toml, field-oriented) with phase a open from 0.42 s into a 0.3 m
/// move, where its current is near a crest (at 0.4 s, near a zero, 1.3 mJ leave the winding).
fn open_phase_lift(open: bool) -> (Sim, sim_components::analysis::CycleLoad) {
    let entry = sim_machines::load_file(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/induction-lift.toml"),
    )
    .unwrap();
    let mut cfg = entry.config();
    if open {
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{}]", fault_at("phase_open", 1.0, 0.42)))
            .unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let start = sim.control.set_pos[0];
    let points = sim.plan_path(&[sim_components::path::Piece::Line(vec![start + 0.3])], false).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    (sim, load)
}

/// An induction motor with a phase open cannot carry its payload up: the drive (no phase-loss monitoring) goes on, and the
/// carriage ends well short of its target while the healthy one is within a millimetre; the interrupted phase's current is the
/// energy that leaves the winding at the onset, in the budget's row `fault` (about 0.17 J of 205 J supplied), and the budget
/// closes to 3e-4 J, where the 0.17 J, left out, would show.
#[test]
fn an_induction_lift_with_an_open_phase_falls_short_and_books_the_interrupted_current() {
    let reach = |sim: &Sim| position(sim) - 0.1;
    let (healthy, _) = open_phase_lift(false);
    assert!((reach(&healthy) - 0.3).abs() < 1e-3, "{}", reach(&healthy));
    let (sim, load) = open_phase_lift(true);
    assert!(reach(&sim) < 0.25, "the carriage went {} m of 0.3", reach(&sim));
    let budget = load.budget.unwrap();
    let row = budget.rows.iter().find(|r| r.id == "fault").map(|r| r.energy).unwrap();
    assert!(row > 0.05 && row < 0.5 && (sim.fault_energy + row).abs() < 1e-9, "{row} J, {}", sim.fault_energy);
    assert!(budget.unaccounted().abs() < 1e-5 * budget.supply, "{} of {} J", budget.unaccounted(), budget.supply);
}

/// An enable replaces each drive (`Controller::hold_here`) with one at rest, magnetised, with current in phase a: the open
/// phase is put on it again with no current in phase a, and a restore carries the state in the stator's frame as it was.
#[test]
fn an_open_phase_carries_through_an_enable_and_a_restore() {
    let entry = sim_machines::load_file(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/induction-lift.toml"),
    )
    .unwrap();
    let mut cfg = entry.config();
    sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{}]", fault_at("phase_open", 1.0, 0.1)))
        .unwrap();
    let alpha_current = |sim: &Sim| {
        let sim_components::drive::Motor::Induction(m) = &sim.control.drive_params_of(0).motor else { unreachable!() };
        m.currents(&sim.control.drives[0].phases.x).0[0]
    };
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.run(0.3, |_| {});
    assert!(sim.control.drives[0].faults.phase_open && alpha_current(&sim).abs() < 1e-9, "{}", alpha_current(&sim));
    sim.command(Command::Disable).unwrap();
    sim.run(0.05, |_| {});
    sim.command(Command::Enable).unwrap();
    assert!(sim.control.drives[0].faults.phase_open && alpha_current(&sim).abs() < 1e-12, "{}", alpha_current(&sim));
    sim.run(0.05, |_| {});
    assert!(alpha_current(&sim).abs() < 1e-9, "{}", alpha_current(&sim));
    let snapshot = sim.snapshot();
    let mut other = Sim::new(entry, &cfg).unwrap();
    other.restore(&snapshot).unwrap();
    assert!(other.control.drives[0].faults.phase_open && alpha_current(&other).abs() < 1e-9);
    assert_eq!(other.control.drives[0].phases.x, sim.control.drives[0].phases.x);
}

/// An open phase has a model on a stepper (two phases) and on an induction motor (three), not on a servo (its winding is one
/// lumped current): there it is refused, with a message.
#[test]
fn an_open_phase_on_a_servo_is_refused_and_on_a_stepper_is_not() {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{}]", fault("phase_open", 1.0))).unwrap();
    let error = Sim::new(entry, &cfg).err().expect("refused");
    assert!(matches!(error, sim_core::ConfigError::Part("error-fault-not-this-motor", _)), "{error:?}");
    sim_components::set_config_text(entry, &mut cfg, "motor.kind = \"stepper\"").unwrap();
    let refused = Sim::new(entry, &cfg)
        .err()
        .is_some_and(|e| matches!(e, sim_core::ConfigError::Part("error-fault-not-this-motor", _)));
    assert!(!refused);
}

/// Disabling the drives and enabling them again replaces each `Drive` with a new one at rest; a motor that lost flux has not
/// regained it by being switched off and on.
#[test]
fn a_motor_that_lost_flux_has_not_regained_it_after_an_enable() {
    let mut sim = sim(&[], Some(&fault("magnet_loss", 1.0)));
    sim.run(0.1, |_| {});
    sim.command(Command::Disable).unwrap();
    sim.run(0.1, |_| {});
    sim.command(Command::Enable).unwrap();
    sim.run(0.1, |_| {});
    assert!((sim.control.drives[0].faults.flux_loss - 0.4).abs() < 1e-12, "{:?}", sim.control.drives[0].faults);
}

/// An inverter with a dead zone, by hand: the vertical axis holds a weight, which takes the same torque whatever the drive
/// is, so the drive's integrator winds up until the torque it gives, its demand less the band, is that torque. With 0.05
/// of the peak torque (the drive's current limit through its torque constant) at severity 1, the demand is the hold torque
/// plus that band.
#[test]
fn an_inverter_with_a_dead_zone_commands_the_hold_torque_plus_the_band() {
    let hold = |fault: Option<String>| {
        let mut sim = sim(&["geometry.incline_deg = 90.0"], fault.as_deref());
        sim.run(4.0, |_| {});
        let p = sim.control.motor_drives(sim.machine.as_ref())[0];
        let peak = p.torque_of(p.max_current);
        let d = &sim.control.drives[0];
        (d.torque_demand, d.torque, peak, d.measured_speed())
    };
    let (healthy, worn) = (hold(None), hold(Some(fault("amplifier_dead_band", 1.0))));
    assert!(healthy.3.abs() < 0.1 && worn.3.abs() < 0.1, "still moving: {healthy:?} {worn:?}");
    assert!((worn.1 / healthy.1 - 1.0).abs() < 0.01, "the torque held: {} against {}", worn.1, healthy.1);
    let by_hand = healthy.0 + 0.05 * healthy.2;
    assert!((worn.0 / by_hand - 1.0).abs() < 0.02, "demands {} N m, by hand {by_hand} N m", worn.0);
}

fn motor_angle(sim: &Sim) -> f64 {
    let (mut angle, mut speed) = (vec![0.0], vec![0.0]);
    sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
    angle[0]
}

/// A once-per-revolution load on the shaft (`eccentric_load`), by hand: the shipped law puts 0.25 of the motor's peak torque on it as
/// A sin(theta), so a drive holding the axis at rest takes the opposite, -A sin(theta), at the angle it rests at (to 2 % of A), and
/// the machine loses nothing it did not have: over a move from theta0 to theta1 the load does A (cos theta0 - cos theta1) of work,
/// which is the budget's row `fault` (a source, so negative), and the budget closes.
#[test]
fn a_once_per_revolution_load_is_held_against_and_its_work_is_the_fault_row() {
    let law = |sim: &Sim| {
        let p = sim.control.drive_params_of(0);
        0.25 * p.torque_of(p.max_current)
    };
    let mut held = sim(&[], Some(&fault("eccentric_load", 1.0)));
    let amplitude = law(&held);
    held.run(1.0, |_| {});
    let theta = motor_angle(&held);
    assert!(theta.sin().abs() > 0.1, "rests at {theta} rad, where the load is small");
    let drive = held.control.drives[0].torque;
    assert!(
        (drive + amplitude * theta.sin()).abs() < 0.02 * amplitude,
        "{drive} N m, by hand {}",
        -amplitude * theta.sin()
    );
    let mut healthy = sim(&[], None);
    healthy.run(1.0, |_| {});
    assert!(healthy.control.drives[0].torque.abs() < 0.02 * amplitude);

    // Without the gearbox's play: undamped, as no loss is on, it knocks through it for good, and the integration loses some uJ
    // at every flank, more or fewer with the rounding (7.1 mJ of 2.44 J on Windows, 7.6 on macOS; without it 0.1 uJ).
    let mut sim = sim(&["effects.gearbox_backlash = false"], Some(&fault("eccentric_load", 1.0)));
    let theta0 = motor_angle(&sim);
    let target = vec![sim.control.set_pos[0] + 0.05];
    let points = sim.plan_path(&[sim_components::path::Piece::Line(target)], false).unwrap();
    let budget = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap().budget.unwrap();
    sim.run(1.0, |_| {});
    let theta1 = motor_angle(&sim);
    let by_hand = amplitude * (theta0.cos() - theta1.cos());
    assert!(
        (sim.fault_energy - by_hand).abs() < 0.02 * amplitude,
        "{} J booked, by hand {by_hand} J",
        sim.fault_energy
    );
    assert!(budget.unaccounted().abs() < 1e-4 * budget.supply, "{} of {}", budget.unaccounted(), budget.supply);
}

/// A gear's tooth skip (`gearbox`/`tooth_skip`), by hand: at rest the input jumps by one tooth, 0.314 rad, ahead of the flanks. The springs
/// see the twist they had, so nothing moves at the jump and no energy is booked; the drive meets 0.314 rad of error in the motor
/// angle and takes it out, so the carriage ends 0.314 rad over the ratio (5), times the pulley radius (0.02 m), 1.256 mm, away (to 3 %).
#[test]
fn a_gear_tooth_skip_moves_the_carriage_by_the_tooth_over_the_ratio_and_books_no_energy() {
    let fault = r#"{ part = "gearbox", kind = "tooth_skip", severity = 1.0 }"#;
    let mut sim = sim(&[], Some(fault));
    let start = position(&sim);
    sim.run(4.0, |_| {});
    let moved = (position(&sim) - start).abs();
    let by_hand = 0.314 * 0.02 / 5.0;
    assert!((moved - by_hand).abs() < 0.03 * by_hand, "{moved} m, by hand {by_hand} m");
    assert!(sim.fault_energy.abs() < 1e-9, "{} J booked", sim.fault_energy);
}
