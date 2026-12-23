//! Fault injection (`sim_components::inject`, `Sim::apply_faults`) against hand calculations, on the single axis's guide
//! friction: the one fault Phase 0 gives a machine, to carry the machinery's checks. What a fault does to a part is
//! tested where the part is; here the schedule, the planning model, snapshots and reconfiguring.

use sim_components::{Command, Sim};
use sim_core::{Config, ConfigError};
use sim_machines::find;

const GUIDE: &str = r#"{ part = "guide", kind = "friction", severity = 0.5"#;

fn config(extra: &[&str], fault: Option<&str>) -> Config {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    for s in extra {
        cfg.set_text(s).unwrap();
    }
    if let Some(f) = fault {
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{f}]")).unwrap();
    }
    cfg
}

fn sim(extra: &[&str], fault: Option<&str>) -> Sim {
    Sim::new(find("single-axis").unwrap(), &config(extra, fault)).unwrap()
}

/// The guide's steady friction force at 0.5 m/s with its load scale 1 (`Machine::friction_curve`).
fn friction(sim: &Sim) -> f64 {
    sim.machine.friction_curve(0, 0.5, 1.0).iter().sum()
}

/// By hand: the shipped law is 5 at severity 1, so at severity 0.5 the friction (Coulomb, stiction and viscous alike) is
/// 1 + 0.5 (5 - 1) = 3 times the healthy guide's, at every speed.
#[test]
fn a_guide_friction_fault_scales_the_friction_by_the_law() {
    let healthy = sim(&[], None);
    let mut faulty = sim(&[], Some(&format!("{GUIDE} }}")));
    assert_eq!(friction(&faulty), friction(&healthy), "before its first step the machine is healthy");
    faulty.step();
    let ratio = friction(&faulty) / friction(&healthy);
    assert!((ratio - 3.0).abs() < 1e-12, "{ratio}");
    for speed in [0.01, 0.2, 1.0] {
        let (f, h) = (faulty.machine.friction_curve(0, speed, 1.0), healthy.machine.friction_curve(0, speed, 1.0));
        for k in 0..3 {
            assert!((f[k] - 3.0 * h[k]).abs() <= 1e-12 * h[k].abs().max(1.0), "{speed} {k}: {f:?} {h:?}");
        }
    }
}

/// A config's own law replaces the shipped one: at_full = 2 and severity 0.5 give 1.5.
#[test]
fn a_config_law_replaces_the_shipped_one() {
    let healthy = sim(&[], None);
    let entry = find("single-axis").unwrap();
    let mut cfg = config(&[], Some(&format!("{GUIDE} }}")));
    sim_components::set_config_text(entry, &mut cfg, "fault_law.guide_friction_at_full = 2.0").unwrap();
    let mut faulty = Sim::new(entry, &cfg).unwrap();
    faulty.step();
    assert!((friction(&faulty) / friction(&healthy) - 1.5).abs() < 1e-12);
}

/// By hand: severity 0.5 starting at 0.01 s and growing over 0.1 s is 0 before 0.01 s, and 0.5 * 0.5 = 0.25 at 0.06 s
/// (halfway), where the friction is 1 + 0.25 * 4 = 2 times the healthy one; from 0.11 s on severity 0.5.
#[test]
fn the_severity_follows_the_start_and_the_ramp() {
    let fault = format!("{GUIDE}, start_s = 0.01, ramp_s = 0.1 }}");
    let healthy = sim(&[], None);
    let mut faulty = sim(&[], Some(&fault));
    let dt = faulty.dt;
    // The step that begins at time t hands the machine the severity at t.
    let until = |faulty: &mut Sim, t: f64| {
        while faulty.time() < t - dt / 2.0 {
            faulty.step();
        }
    };
    until(&mut faulty, 0.005);
    assert_eq!(friction(&faulty), friction(&healthy));
    until(&mut faulty, 0.06 + dt);
    let at = faulty.time() - dt;
    let expected = 0.5 * ((at - 0.01) / 0.1);
    assert!((faulty.injection.applied[0] - expected).abs() < 1e-12, "{}", faulty.injection.applied[0]);
    assert!((friction(&faulty) / friction(&healthy) - (1.0 + expected * 4.0)).abs() < 1e-9);
    until(&mut faulty, 0.12);
    assert!((friction(&faulty) / friction(&healthy) - 3.0).abs() < 1e-12);
}

/// A fault at severity 0 is no fault: the run, with the planning model of the controller in it, is bit for bit the
/// healthy run, on a machine with thermal feedback and its payload switched by a cycle.
#[test]
fn a_fault_at_severity_zero_leaves_the_run_bit_for_bit_as_it_was() {
    // The machine's own friction as the feedforward, so that the guide's temperature and the payload reach the planner.
    let extra = [
        "effects.thermal_feedback = true",
        "effects.part_heating = true",
        "effects.belt_tooth_jump = true",
        "effects.friction_feedforward = true",
        "drive.friction_feedforward_model = \"machine\"",
    ];
    let mut healthy = sim(&extra, None);
    let mut faulty = sim(&extra, Some(r#"{ part = "guide", kind = "friction", severity = 0.0 }"#));
    healthy.command(Command::StartCycle).unwrap();
    faulty.command(Command::StartCycle).unwrap();
    // 3 s: the cycle's first move ends and the payload is let go at about 1.3 s.
    for _ in 0..48_000 {
        healthy.step();
        faulty.step();
    }
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert!(healthy.time() > 2.99 && healthy.payload_energy != 0.0, "the payload was not switched");
    assert_eq!(bits(&healthy.state), bits(&faulty.state));
    assert_eq!(bits(&healthy.torque), bits(&faulty.torque));
}

/// The controller plans with a healthy machine: with the machine's own friction as its feedforward, the faulted run asks
/// the drive for what the healthy run does at the same time, and the controller told of the fault asks for more.
#[test]
fn the_controller_plans_with_a_healthy_machine_unless_told() {
    let extra = [
        "effects.friction_feedforward = true",
        "drive.friction_feedforward_model = \"machine\"",
        "effects.thermal_feedback = false",
    ];
    let fault = format!("{GUIDE} }}");
    let feedforward = |fault: Option<&str>, knows: bool| {
        let mut cfg = config(&extra, fault);
        if knows {
            sim_components::set_config_text(
                find("single-axis").unwrap(),
                &mut cfg,
                "fault_options.controller_knows = true",
            )
            .unwrap();
        }
        let mut sim = Sim::new(find("single-axis").unwrap(), &cfg).unwrap();
        sim.command(Command::MoveTo(vec![0.3])).unwrap();
        // Early in the move, at a planned speed of some cm/s, where the friction is most of the feedforward.
        sim.run(0.02, |_| {});
        sim.control.drives[0].feedforward_torque
    };
    let healthy = feedforward(None, false);
    let blind = feedforward(Some(&fault), false);
    let told = feedforward(Some(&fault), true);
    assert!(healthy != 0.0);
    assert_eq!(healthy, blind, "a controller that is not told plans as for the healthy machine");
    assert!(told.abs() > healthy.abs() * 1.001, "{told} against {healthy}");
}

/// Restoring a snapshot puts each fault back at the severity it had there, and the run on from it is the first one's, bit
/// for bit.
#[test]
fn a_restored_snapshot_has_its_faults_as_they_were() {
    let fault = format!("{GUIDE}, start_s = 0.0, ramp_s = 0.1 }}");
    let healthy = sim(&[], None);
    let mut faulty = sim(&[], Some(&fault));
    faulty.command(Command::MoveTo(vec![0.3])).unwrap();
    faulty.run(0.03, |_| {});
    let (shot, applied) = (faulty.snapshot(), faulty.injection.applied.clone());
    let ratio = friction(&faulty) / friction(&healthy);
    faulty.run(0.05, |_| {});
    let first = faulty.state.clone();
    assert!(friction(&faulty) / friction(&healthy) > ratio + 0.1);
    faulty.restore(&shot).unwrap();
    assert_eq!(faulty.injection.applied, applied);
    assert!((friction(&faulty) / friction(&healthy) - ratio).abs() < 1e-12);
    faulty.run(0.05, |_| {});
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&first), bits(&faulty.state));
}

/// Reconfiguring a running simulation keeps the fault in force: the rebuilt machine is given the severity it has now.
#[test]
fn reconfiguring_keeps_the_fault_in_force() {
    let entry = find("single-axis").unwrap();
    let fault = format!("{GUIDE} }}");
    let healthy = sim(&[], None);
    let mut faulty = sim(&[], Some(&fault));
    faulty.run(0.01, |_| {});
    let mut cfg = config(&[], Some(&fault));
    cfg.set_text("mass.payload_kg = 2.0").unwrap();
    faulty.reconfigure(entry, &cfg).unwrap();
    assert!((friction(&faulty) / friction(&healthy) - 3.0).abs() < 1e-12);
    // And the fault taken out of the config is gone from the machine and from the list.
    faulty.reconfigure(entry, &config(&[], None)).unwrap();
    assert!(faulty.injection.is_empty());
    assert!((friction(&faulty) / friction(&healthy) - 1.0).abs() < 1e-12);
}

/// A fault the machine cannot take is refused, with the reason, and a config of none runs as before.
#[test]
fn a_fault_the_machine_does_not_have_is_refused() {
    let entry = find("single-axis").unwrap();
    let refused = |fault: &str| {
        let mut cfg = entry.config();
        sim_components::set_config_text(entry, &mut cfg, &format!("fault = [{fault}]")).unwrap();
        match Sim::new(entry, &cfg) {
            Err(e) => e,
            Ok(_) => panic!("{fault} was taken"),
        }
    };
    let key = |e: &ConfigError| (e.key(), e.detail().to_string());
    assert_eq!(key(&refused(r#"{ part = "wheel", kind = "friction" }"#)), ("error-fault-unknown-part", "wheel".into()));
    assert_eq!(key(&refused(r#"{ part = "guide", kind = "cut" }"#)), ("error-fault-unknown-kind", "guide: cut".into()));
    assert_eq!(key(&refused(r#"{ part = "guide", kind = "friction", severity = 1.5 }"#)).0, "error-config-invalid");
    assert_eq!(key(&refused(r#"{ part = "guide", kind = "friction", start_s = -1.0 }"#)).0, "error-config-invalid");
    assert_eq!(key(&refused(r#"{ kind = "friction" }"#)).0, "error-config-missing");
}

/// The signals are there with and without faults, and tell how many are in force and how bad: severity 0.5 of one fault.
#[test]
fn the_fault_signals_are_always_there() {
    let mut faulty = sim(&[], Some(&format!("{GUIDE} }}")));
    let healthy = sim(&[], None);
    let names: Vec<_> = faulty.signal_infos().iter().map(|s| s.id.clone()).collect();
    assert_eq!(names, healthy.signal_infos().iter().map(|s| s.id.clone()).collect::<Vec<_>>());
    faulty.step();
    let (mut a, mut b) = (Vec::new(), Vec::new());
    faulty.sample(&mut a);
    healthy.sample(&mut b);
    let at = |id: &str| names.iter().position(|n| n == id).unwrap();
    assert_eq!((a[at("fault.active_count")], a[at("fault.severity_max")]), (1.0, 0.5));
    assert_eq!((b[at("fault.active_count")], b[at("fault.severity_max")]), (0.0, 0.0));
    assert_eq!((a[at("fault.tripped")], a[at("fault.energy")]), (0.0, 0.0));
}

/// A belt torn in the middle of a move (0.3 s in): section 2 carries the Z axis, so the Z axis falls to its stop while
/// the motors go on as planned; nothing trips (the drives watch the motors, and the controller does not know the belt
/// is gone), and the tool ends at the bottom of its stroke, 0.35 m under where it stood. The energy section 2 held
/// leaves the machine at the tear, in the budget's row `fault`: a bar's T^2 L / (2 EA) with the pretension 300 N (35 N
/// more with half the Z axis's weight) as T, L = 4 * 0.15 + 1.0 + 2 * 0.5 - 2 z = 1.9 m at z = 0.35 m, EA = 5e5 N:
/// 0.171 to 0.213 J. The slack law is on, as shipped: a belt that cannot go slack would hold the Z axis up by the
/// other two sections' compression. The budget closes to 0.3 % of the supply without the hard stops and to 1.5 % with
/// them: the stop's damper (5000 N s/m, 2.6 m/s) switches on at the contact, a jump of 34 kW in the loss power, and the
/// budget takes the losses at the end of each base step (`BUDGET_TOLERANCE`), so the jump's error is up to its size times
/// the step, of either sign by where the contact falls in a step: -0.43 J at 62.5 us, +0.17 J at 31 us, 0.0008 J at 15.6 us,
/// and 0.013 J when the same fall is integrated with the loss at every 2 us. It is the budget's sampling, not the model.
#[test]
fn a_belt_torn_mid_move_drops_the_z_axis_and_its_energy_is_booked() {
    let entry = find("t-gantry").unwrap();
    let run = |stops: bool| {
        let mut cfg = entry.config();
        cfg.set_text(&format!("effects.hard_stops = {stops}")).unwrap();
        sim_components::set_config_text(
            entry,
            &mut cfg,
            r#"fault = [{ part = "belt.2", kind = "cut", severity = 1.0, start_s = 0.3 }]"#,
        )
        .unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let start = sim.control.set_pos.clone();
        let target = vec![0.9, start[1]];
        let points = sim.plan_path(&[sim_components::path::Piece::Line(target)], false).unwrap();
        let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
        (sim, load, start)
    };
    let (sim, load, start) = run(true);
    let (mut pos, mut vel) = (vec![0.0; 2], vec![0.0; 2]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    assert!(pos[1].abs() < 1e-3 && start[1] > 0.34, "the Z axis stands at {} m, from {} m", pos[1], start[1]);
    assert!(sim.control.fault.is_none(), "the drives watch the motors, which went on as planned");
    let budget = load.budget.unwrap();
    let row = budget.rows.iter().find(|r| r.id == "fault").map(|r| r.energy).unwrap();
    assert!(row > 0.171 * 0.98 && row < 0.213 * 1.02, "{row} J held by section 2, by hand 0.171 to 0.213 J");
    assert!((sim.fault_energy + row).abs() < 1e-12, "{} {row}", sim.fault_energy);
    println!("{} of {} J with the stops", budget.unaccounted(), budget.supply);
    assert!(budget.unaccounted().abs() < 0.003 * budget.supply, "{} of {}", budget.unaccounted(), budget.supply);
    let (_, load, _) = run(false);
    let budget = load.budget.unwrap();
    println!("{} of {} J without", budget.unaccounted(), budget.supply);
    assert!(budget.unaccounted().abs() < 0.003 * budget.supply, "{} of {}", budget.unaccounted(), budget.supply);
}

/// A sheared drive train on the D3, a whole cycle with it: the arm that lost its drive falls and the tool is nowhere near
/// its setpoint, the energy budget closes to its tolerance (the gearbox's spring energy at the break is the row `fault`,
/// positive: it left the machine), and the signals say one fault.
#[test]
fn a_sheared_drive_train_on_the_d3_is_booked_and_the_tool_misses_its_setpoint() {
    let entry = find("delta-d3").unwrap();
    let mut cfg = entry.config();
    sim_components::set_config_text(
        entry,
        &mut cfg,
        r#"fault = [{ part = "drive.1", kind = "shear", severity = 1.0, start_s = 0.2 }]"#,
    )
    .unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let start = sim.control.set_pos.clone();
    let points =
        sim.plan_path(&[sim_components::path::Piece::Line(vec![start[0] + 0.1, start[1], start[2]])], false).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    let budget = load.budget.unwrap();
    let row = budget.rows.iter().find(|r| r.id == "fault").map(|r| r.energy).unwrap();
    let (mut pos, mut vel) = (vec![0.0; 3], vec![0.0; 3]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    let miss = ((0..3).map(|k| (pos[k] - sim.control.set_pos[k]).powi(2)).sum::<f64>()).sqrt();
    println!("fault row {row} J, miss {miss} m, unaccounted {} of {} J", budget.unaccounted(), budget.supply);
    assert!(miss > 0.05, "the tool is {miss} m from its setpoint");
    assert!(row > 0.0 && (sim.fault_energy + row).abs() < 1e-9, "{row} {}", sim.fault_energy);
    assert!(
        budget.unaccounted().abs() < sim_components::analysis::BUDGET_TOLERANCE * budget.supply.abs(),
        "{} of {}",
        budget.unaccounted(),
        budget.supply
    );
}

/// The fault report, line by line. A worn guide on the single axis (5 times the friction at severity 1, from 0.5 s) takes
/// more torque than the controller, which does not know of it, expects: the drive's torque band (a twentieth of the peak
/// torque, effects.drive_monitoring) trips at the first monitoring step after the fault begins, which the report gives as
/// the time from the fault's start to the trip, by hand under a millisecond (the start's severity step is felt at once, the
/// base step is 62.5 us);  with the severity 0 nothing trips. A drive train sheared on the
/// D3 is felt by no monitor: each drive still tracks its own rotor, the arm goes its own way (the tool is 0.15 m off in
/// `a_sheared_drive_train_on_the_d3_is_booked_and_the_tool_misses_its_setpoint`), so the report says it was not caught; and a
/// fault that starts after the run is over has not begun.
#[test]
fn the_fault_report_says_what_the_monitoring_made_of_each_fault() {
    use sim_components::fault::Monitor;
    let worn = |severity: f64| {
        let entry = find("single-axis").unwrap();
        let mut cfg = entry.config();
        for e in [
            "effects.drive_monitoring = true",
            "drive.torque_band = 0.05",
            "drive.torque_feedforward_model = \"inertia\"",
        ] {
            cfg.set_text(e).unwrap();
        }
        sim_components::set_config_text(
            entry,
            &mut cfg,
            &format!(r#"fault = [{{ part = "guide", kind = "friction", severity = {severity:?}, start_s = 0.5 }}]"#),
        )
        .unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim_components::analysis::analyse_cycle_with(&mut sim, false).unwrap().faults
    };
    let report = worn(1.0);
    assert!(report[0].begun && report[0].severity == 1.0, "{report:?}");
    let (trip, after) = report[0].detected.as_ref().expect("the torque band did not trip");
    assert_eq!(trip.monitor, Monitor::TorqueBand);
    assert!(*after > 0.0 && *after < 1e-3 && (after - (trip.time - 0.5)).abs() < 1e-12, "{after}");
    assert_eq!(trip.stopping.len(), 1, "a stopping distance per axis");
    assert!(worn(0.0)[0].detected.is_none(), "a fault at severity 0 tripped the drive");

    let entry = find("delta-d3").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("effects.drive_monitoring = true").unwrap();
    sim_components::set_config_text(
        entry,
        &mut cfg,
        r#"fault = [{ part = "drive.1", kind = "shear", start_s = 0.2 }, { part = "drive.2", kind = "shear", start_s = 90.0 }]"#,
    )
    .unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let start = sim.control.set_pos.clone();
    let points =
        sim.plan_path(&[sim_components::path::Piece::Line(vec![start[0] + 0.1, start[1], start[2]])], false).unwrap();
    let report = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap().faults;
    assert!(report[0].begun && report[0].severity == 1.0 && report[0].detected.is_none(), "{report:?}");
    assert!(!report[1].begun && report[1].severity == 0.0 && report[1].detected.is_none(), "{report:?}");
}

/// The modes of a D3 whose drive train has sheared: the free arm is no vibration (its turn is left out) and the machine has two
/// modes where it had three, each of the remaining arms still on its own gearbox; before the shear, three.
#[test]
fn the_modes_of_a_sheared_d3_leave_out_the_free_arm() {
    let entry = find("delta-d3").unwrap();
    let modes = |fault: &str| {
        let mut cfg = entry.config();
        cfg.set_text("effects.joint_elasticity = true").unwrap();
        sim_components::set_config_text(entry, &mut cfg, fault).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim.step();
        sim.machine.modes(&sim.control.set_pos)
    };
    let healthy = modes("fault = []");
    let sheared = modes(r#"fault = [{ part = "drive.1", kind = "shear", severity = 1.0 }]"#);
    assert_eq!((healthy.len(), sheared.len()), (3, 2));
    assert!(sheared.iter().all(|m| m.hz > 1.0), "{:?}", sheared.iter().map(|m| m.hz).collect::<Vec<_>>());
}

/// A D3 with the backlash on (its gearboxes keep a play position as memory) and a fault at severity 0, which is planned with a model of
/// its own, runs a move bit for bit as the D3 with no fault does, and ends with the same memory. A guard: no planner here reads the
/// gearboxes' play (the feedforward is the rigid model's), so the run alone would not notice the mirror; the next test does.
#[test]
fn the_planning_model_follows_the_machines_memory_bit_for_bit() {
    let entry = find("delta-d3").unwrap();
    let run = |fault: &str| {
        let mut cfg = entry.config();
        cfg.set_text("effects.joint_elasticity = true").unwrap();
        cfg.set_text("effects.gearbox_backlash = true").unwrap();
        sim_components::set_config_text(entry, &mut cfg, fault).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let start = sim.control.set_pos.clone();
        let there = vec![start[0] + 0.08, start[1] - 0.05, start[2]];
        let back = start.clone();
        let points = sim
            .plan_path(&[sim_components::path::Piece::Line(there), sim_components::path::Piece::Line(back)], false)
            .unwrap();
        sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
        (sim.machine.memory(), sim.state.iter().map(|x| x.to_bits()).collect::<Vec<_>>())
    };
    let (memory, state) = run("fault = []");
    assert!(memory.iter().any(|m| *m != 0.0), "the move leaves the gearboxes' play somewhere: {memory:?}");
    let (memory_with, state_with) = run(r#"fault = [{ part = "drive.1", kind = "shear", severity = 0.0 }]"#);
    assert_eq!(memory_with, memory);
    assert_eq!(state_with, state);
}

/// The planning model begins every step with the memory the machine has: its gearboxes' play moves in the plant alone, and after a step
/// the model's is what the plant's was when the step began. Without `Sim::mirror_model` the model keeps the play it was built with.
#[test]
fn the_planning_model_begins_each_step_with_the_machines_memory() {
    let entry = find("delta-d3").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("effects.joint_elasticity = true").unwrap();
    cfg.set_text("effects.gearbox_backlash = true").unwrap();
    sim_components::set_config_text(
        entry,
        &mut cfg,
        r#"fault = [{ part = "drive.1", kind = "shear", severity = 0.0 }]"#,
    )
    .unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let start = sim.control.set_pos.clone();
    let there = vec![start[0] + 0.08, start[1] - 0.05, start[2]];
    let points = sim.plan_path(&[sim_components::path::Piece::Line(there)], false).unwrap();
    sim.command(sim_components::Command::Trajectory(points)).unwrap();
    let mut moved = false;
    for _ in 0..4000 {
        let before = sim.machine.memory();
        sim.step();
        // Bits: a play not yet touched is NaN, which is not equal to itself.
        let bits = |m: &[f64]| m.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&sim.planning_memory().unwrap()), bits(&before));
        moved |= before.iter().any(|m| *m != 0.0 && !m.is_nan());
    }
    assert!(moved, "the play never moved: the test would not notice a missing mirror");
}

/// An arm whose inverse kinematics walks from the last solution (the palletiser) with a fault at severity 0 is the healthy run bit
/// for bit: the controller's copy and the plant's go on from each other's last solution as one machine's calls do. Without
/// `Sim::unmirror_model` the two copies walk from different solutions and end 2.3e-10 apart, the solver's tolerance.
#[test]
fn an_arm_with_a_fault_at_severity_zero_walks_its_inverse_from_the_plants_last_solution() {
    let entry = find("palletiser").unwrap();
    let run = |fault: &str| {
        let mut cfg = entry.config();
        cfg.set_text("effects.load_encoder = true").unwrap();
        sim_components::set_config_text(entry, &mut cfg, fault).unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim.run(0.02, |_| {});
        sim.state.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
    };
    let healthy = run("fault = []");
    assert_eq!(run(r#"fault = [{ part = "fieldbus", kind = "latency", severity = 0.0 }]"#), healthy);
}

/// A broken delta arm or rod is asked for by name and refused with its own message (not an unknown kind), saying that a lost drive
/// train is what the machine has; the refusal is the same for the other kinds of a part that breaks off.
#[test]
fn a_part_that_breaks_off_is_refused_as_not_modelled() {
    let entry = find("delta-d3").unwrap();
    for kind in ["rod_break", "arm_break", "link_break", "arm_fall"] {
        let mut cfg = entry.config();
        let text = format!(r#"fault = [{{ part = "drive.1", kind = "{kind}", severity = 1.0 }}]"#);
        sim_components::set_config_text(entry, &mut cfg, &text).unwrap();
        assert!(
            matches!(Sim::new(entry, &cfg), Err(ConfigError::Part(key, _)) if key == "error-fault-not-modelled"),
            "{kind}"
        );
    }
    let mut cfg = entry.config();
    sim_components::set_config_text(
        entry,
        &mut cfg,
        r#"fault = [{ part = "drive.1", kind = "bogus", severity = 1.0 }]"#,
    )
    .unwrap();
    assert!(matches!(Sim::new(entry, &cfg), Err(ConfigError::Part(key, _)) if key == "error-fault-unknown-kind"));
}

/// A fault injected into the running simulation (`Sim::inject`, what the FMU, OPC UA and the app use) begins at the time it is
/// injected, takes the severity it is given, is kept in the config for the next injection (one of the same part and kind
/// injected later replaces it there), and a refused one changes nothing.
#[test]
fn a_fault_injected_into_a_running_simulation_begins_now_and_a_refused_one_changes_nothing() {
    let entry = &sim_machines::MACHINES[0];
    let mut cfg = entry.config();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.run(0.05, |_| {});
    assert!(sim.fault_report().is_empty());
    let part =
        sim_components::inject::fault_table(entry, &cfg).unwrap().into_iter().find(|r| r.refused.is_none()).unwrap();
    sim.inject(entry, &mut cfg, &format!("{}:{}:0.5", part.part, part.kind)).unwrap();
    sim.run(0.01, |_| {});
    let report = sim.fault_report();
    assert_eq!(report.len(), 1);
    assert!(report[0].begun && (report[0].severity - 0.5).abs() < 1e-12, "{report:?}");
    assert!((report[0].start_s - 0.05).abs() < 2e-4, "{} s", report[0].start_s);
    assert_eq!(cfg.array("fault").unwrap().len(), 1);
    // A second one of the same part and kind replaces the first (`Sim::inject`); a part the machine has not, a malformed one and
    // a severity that is not a number are refused.
    sim.inject(entry, &mut cfg, &format!("{}:{}", part.part, part.kind)).unwrap();
    assert_eq!(cfg.array("fault").unwrap().len(), 1);
    assert!((sim.fault_report()[0].severity - 1.0).abs() < 1e-12, "{:?}", sim.fault_report());
    for bad in ["nothing:here", "x", "a:b:c:d", "a:b:nan", ":b"] {
        assert!(sim.inject(entry, &mut cfg, bad).is_err(), "{bad}");
    }
    assert_eq!(cfg.array("fault").unwrap().len(), 1);
    assert_eq!(sim.fault_report().len(), 1);
    // The fourth word is the start, as `--fault` takes it: of the simulation's clock, not the time now. One that starts later
    // is added: the one before stays in force until then.
    sim.inject(entry, &mut cfg, &format!("{}:{}:0.5:0.2", part.part, part.kind)).unwrap();
    assert_eq!(sim.fault_report().len(), 2);
    assert_eq!(sim.fault_report()[1].start_s, 0.2);
}

/// Injecting the same part and kind 100 times (a PLC ramping a fault each step) leaves one injected entry, not 100, and the
/// severity in force is the last one injected: by hand 0.01 * 100 = 1.0 for the last, as `severity_at` gives it from before.
#[test]
fn injecting_one_fault_again_and_again_keeps_one_entry() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    for k in 1..=100 {
        sim.inject(entry, &mut cfg, &format!("guide:friction:{}", 0.01 * k as f64)).unwrap();
    }
    assert_eq!(cfg.array("fault").unwrap().len(), 1);
    assert_eq!(sim.injection.faults.len(), 1);
    sim.step();
    assert!((sim.injection.applied[0] - 1.0).abs() < 1e-12, "{}", sim.injection.applied[0]);
}

/// A fault the controller holds (a drive's encoder offset, the fieldbus's frame loss) injected at 0.8 and then at 0 is
/// gone: the run goes on bit for bit as one that was only given the 0. (The controller outlives the reconfigure of each
/// injection; it kept the 0.8, as the new config's faults start from none.)
#[test]
fn a_controller_fault_injected_again_at_0_is_gone() {
    let entry = find("single-axis").unwrap();
    for fault in ["motor.m:encoder_offset", "fieldbus:frame_loss"] {
        let run = |first: bool| {
            let mut cfg = entry.config();
            let mut sim = Sim::new(entry, &cfg).unwrap();
            sim.command(Command::StartCycle).unwrap();
            sim.run(0.005, |_| {});
            if first {
                sim.inject(entry, &mut cfg, &format!("{fault}:0.8")).unwrap();
            }
            sim.inject(entry, &mut cfg, &format!("{fault}:0")).unwrap();
            sim.run(0.05, |_| {});
            sim.state.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
        };
        assert!(run(true) == run(false), "{fault}");
    }
}
