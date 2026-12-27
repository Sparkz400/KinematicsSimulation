//! A time-optimal plan passes the verdicts it keeps within (15 November 2026): every machine with paths, its cycle timed
//! as fast as the motors allow (`profile.cycle_timing = "time_optimal"`), simulated with the config as shipped.

mod hand;

use sim_components::analysis::{analyse_cycle_with, verdicts};
use sim_components::path::Piece;
use sim_components::{Sim, load_config};
use sim_core::{Config, MachineEntry};
use sim_machines::MACHINES;

/// The verdicts whose limits the time-optimal plan reads (`path::plan_time_optimal`): the motor's curve, speed and the
/// drive's current, the gearbox's and the pulley's torque and the gearbox's input speed, the guides, the belt and the
/// braking resistor; from "motor-thermal" on those over the whole cycle (`profile.time_optimal_cycle_limits`), whose load
/// the plan predicts from the rigid model with 5 % of the torque kept back. Besides them the machine's own checks that
/// the rigid model gives (`Machine::rigid_checks`), the lives by their damage rates.
const KEPT: [&str; 23] = [
    "motor-peak",
    "motor-speed",
    "drive-peak-current",
    "gearbox-peak",
    "pulley-torque",
    "gearbox-input-speed",
    "guide-load",
    "belt-tension",
    "belt-least-tension",
    "braking-resistor-peak",
    "motor-thermal",
    "motor-s1",
    "drive-current",
    "gearbox-continuous",
    "gearbox-life",
    "gearbox-gearing-life",
    "gearbox-thermal-speed",
    "braking-resistor-continuous",
    "guide-life",
    "pulley-bearing-life",
    "motor-bearing-life",
    "gearbox-thermal",
    "guide-thermal",
];

/// The machine's cycle, each segment timed as fast as the motors allow, run and judged: every verdict the plan keeps
/// within passes. A machine whose cycle is a cam has no path, and is left out.
fn keeps_its_verdicts(entry: &'static MachineEntry) {
    let mut cfg = entry.config();
    cfg.set_text("profile.cycle_timing = \"time_optimal\"").unwrap();
    let sim = Sim::new(entry, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
    if sim.machine.cam().is_some() {
        return;
    }
    // The machine's own checks that the rigid model gives a value for, at its start pose.
    let (start, zero) = (sim.control.planned_pos().to_vec(), vec![0.0; sim.machine.axes().len()]);
    let mut values = Vec::new();
    sim.machine.rigid_checks(&start, &zero, &zero, &mut values);
    let own: Vec<&'static str> =
        sim.machine.rating_checks().iter().zip(&values).filter(|(_, v)| v.is_finite()).map(|(c, _)| c.check).collect();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let load = analyse_cycle_with(&mut sim, false).unwrap_or_else(|e| panic!("{}: {}", entry.id, e.key));
    let failed: Vec<String> = verdicts(&cfg, &load)
        .unwrap()
        .into_iter()
        .filter(|v| !v.ok && (KEPT.contains(&v.check) || own.contains(&v.check)))
        .map(|v| format!("{} (motor {:?}): {} against {}", v.check, v.motor, v.value, v.limit))
        .collect();
    eprintln!("{}: cycle {:.4} s", entry.id, load.duration);
    assert!(failed.is_empty(), "{}: {failed:?}", entry.id);
}

/// A 4 kg vertical carriage with a 19.8944 mm pulley, ratio 5 and 0.45 N m/A
/// needs 4*9.81*0.0198944/(5*0.45) = 0.347 A just to hold. Even an
/// infinitely slow cycle cannot pass at 105 % of that, but it can at 102 %.
/// The complete simulation still has the elastic belt, current loop,
/// backlash, winding heating, settling and the machine's own checks.
#[test]
fn a_vertical_cycle_needing_the_two_percent_allowance_passes_in_simulation() {
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set("profile.cycle_timing", "time_optimal".into()).unwrap();
    cfg.set_text("geometry.incline_deg = 90.0").unwrap();
    for off in [
        "payload",
        "guide_friction",
        "motor_friction",
        "gearbox_efficiency",
        "gearbox_drag",
        "motor_stiction",
        "torque_ripple",
        "iron_loss",
        "torque_saturation",
        "belt_mass",
        "friction_feedforward",
        "tooth_meshing",
    ] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    let limit = 0.361;
    cfg.set("ratings.drive_rated_current_a", limit.into()).unwrap();
    let holding = 4. * 9.81 * 0.0198944 / (5. * 0.45);
    assert!(1.02 * holding < limit && limit < 1.05 * holding);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let load = analyse_cycle_with(&mut sim, false).unwrap();
    assert!(load.unslowed.is_some_and(|first| first < load.duration));
    let checks = verdicts(&cfg, &load).unwrap();
    let current = checks.iter().find(|v| v.check == "drive-current").unwrap();
    assert!(current.value > holding && current.value <= limit);
    assert!(checks.iter().any(|v| v.check == "motor-thermal"));
    assert!(checks.iter().any(|v| v.check == "settling"));
    let failed: Vec<_> = checks.iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
}

/// The belt pulleys' bearings last the longer the faster the gantry runs, their film grows with the speed: where they are
/// the only limit near, slowing the path is no remedy. The user guide's spline path took 5.096 s that way until 27 December
/// 2026, against 1.637 s without the limits over the cycle, at which the bearings last 22,851 h of the 20,000 h asked for.
#[test]
fn a_path_is_not_slowed_for_bearings_that_slowing_only_harms() {
    let entry = sim_machines::find("t-gantry").unwrap();
    let path = "line,0.3,0.35\nspline,0.45,0.3\nspline,0.55,0.15\nline,0.55,0.05";
    let time = |limits: bool| {
        let mut cfg = entry.config();
        cfg.set("profile.time_optimal_cycle_limits", limits.into()).unwrap();
        let sim = Sim::new(entry, &cfg).unwrap();
        let points = sim.plan_path(&sim_components::path::parse(path).unwrap(), true).unwrap();
        points[points.len() - 1].0
    };
    let (kept, free) = (time(true), time(false));
    assert!((kept - free).abs() < 1e-9 && free < 1.7, "{kept} s against {free} s");
}

/// Asked for 1.3 times the hours its shortest-lived guide, screw, pulley bearing or gear lasts at full speed, a cycle runs
/// slower and lasts them in the simulation: the plan's prediction of the lives, against the run it is made for. On the
/// linear delta (belts and guides), the platform on screws, the screw axis and the arm on strain wave gears. The belt
/// gantry's pulley bearings last the longer the faster it runs, 1.11e6 h at full speed and 0.47e6 h at the axes' limits,
/// for their film grows with the speed (ISO 281's a_ISO): asked for more, 1.3 times the 1.01e6 h of its guides at full
/// speed, no slower cycle has it and it is refused.
#[test]
fn a_cycle_is_slowed_to_the_life_asked_for() {
    let mut left = Vec::new();
    for id in ["delta-linear", "hexapod", "screw-axis", "scara", "t-gantry"] {
        let entry = sim_machines::find(id).unwrap();
        let mut cfg = hand::config(entry);
        for e in ["profile.cycle_timing = \"time_optimal\"", "effects.part_heating = true"] {
            cfg.set_text(e).unwrap();
        }
        let run = |cfg: &Config| {
            let load = analyse_cycle_with(&mut Sim::new(entry, cfg).unwrap(), false).unwrap();
            let lives = verdicts(cfg, &load).unwrap().into_iter().filter(|v| v.check.ends_with("-life"));
            let shortest = lives.min_by(|a, b| a.value.total_cmp(&b.value)).unwrap();
            (load.duration, shortest)
        };
        let (quick, at_full) = run(&cfg);
        let asked = 1.3 * at_full.value;
        cfg.set_text(&format!("ratings.required_life_h = {asked:?}")).unwrap();
        if id == "t-gantry" {
            assert!(asked > 1.2e6 && Sim::new(entry, &cfg).is_err());
            continue;
        }
        let (slowed, life) = run(&cfg);
        println!(
            "{id}: {} {:.0} h in {quick:.3} s, {} {:.0} h of {asked:.0} in {slowed:.3} s",
            at_full.check, at_full.value, life.check, life.value
        );
        // (Slower than it has to be by the shares kept back, not by much more.)
        if !(life.ok && slowed > quick && life.value < 1.5 * asked) {
            left.push(format!("{id}: {life:?}, {quick} s to {slowed} s"));
        }
    }
    assert!(left.is_empty(), "{left:#?}");
}

/// One test per machine of `MACHINES` by its place in the list, as in the command line's tests.
macro_rules! per_machine {
    ($($test:ident $index:literal),*) => {
        $(#[test]
        fn $test() {
            keeps_its_verdicts(MACHINES[$index]);
        })*
        const PER_MACHINE_TESTS: usize = [$($index),*].len();
    };
}

per_machine!(machine_00 0, machine_01 1, machine_02 2, machine_03 3, machine_04 4, machine_05 5, machine_06 6,
    machine_07 7, machine_08 8, machine_09 9, machine_10 10, machine_11 11, machine_12 12, machine_13 13, machine_14 14,
    machine_15 15, machine_16 16, machine_17 17, machine_18 18, machine_19 19, machine_20 20, machine_21 21,
    machine_22 22,
    machine_23 23,
    machine_24 24,
    machine_25 25,
    machine_26 26,
    machine_27 27,
    machine_28 28,
    machine_29 29,
    machine_30 30,
    machine_31 31,
    machine_32 32, machine_33 33, machine_34 34, machine_35 35, machine_36 36);

#[test]
fn every_machine_has_its_test() {
    assert_eq!(MACHINES.len(), PER_MACHINE_TESTS, "add or take out a `machine_NN` in `per_machine!`");
}

/// A turn about one rotary tool axis alone, a tenth of its range from the start pose, is timed as fast as the motors
/// allow on every machine that has one (the platforms' rx, ry, rz, the tripod's tilts, the four-axis delta's turn, the
/// arms' joints, and the arms in tool space): until 15 November a turn about z alone of the six-axis platform on cranks
/// was refused as a crawl (`error-path-singular`), because the speed curve fell faster than the jerk could follow.
#[test]
fn a_turn_about_one_rotary_axis_alone_is_timed_on_every_machine() {
    let root = std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."));
    let mut configs: Vec<(&MachineEntry, Config)> = MACHINES.iter().map(|e| (*e, e.config())).collect();
    for (id, file) in [("urdf-arm", "arm-tool.toml"), ("scara", "scara-tool.toml")] {
        let entry = sim_machines::find(id).unwrap();
        let text = std::fs::read_to_string(root.join("crates/machine-joint-kit/config").join(file)).unwrap();
        configs.push((entry, load_config(entry, &text).unwrap()));
    }
    let mut failed = Vec::new();
    for (entry, cfg) in &configs {
        let sim = Sim::new(entry, cfg).unwrap();
        if sim.machine.cam().is_some() {
            continue;
        }
        let start = sim.control.planned_pos().to_vec();
        for (i, axis) in sim.machine.axes().iter().enumerate().filter(|(_, a)| a.unit == "rad") {
            let mut target = start.clone();
            let turn = 0.1 * (axis.max - axis.min);
            target[i] = if start[i] + turn <= axis.max { start[i] + turn } else { start[i] - turn };
            if sim.machine.unreachable(&target, 0.0).is_some() {
                continue;
            }
            if let Err(e) = sim.plan_path(&[Piece::Line(target)], true) {
                failed.push(format!("{} {}: {}", entry.id, axis.id, e.key));
            }
        }
    }
    assert!(failed.is_empty(), "{failed:?}");
}

/// The corner of the belt gantry (line, quarter arc, line from (0.1, 0.35)) timed as fast as the motors allow with the
/// axes' jerk at 2000 m/s^3, 20 times the shipped: the belts' twist ran the motors to 420.7 and 423.5 rad/s past the
/// drive's 420 while the plan kept back only the velocity loops' 1 %. With the trains' allowance (`Machine::trains`,
/// `path::train_speed`) the plan keeps more back and the motors stay below 420, within 3 % of it. At 1e5 m/s^3 the ramps
/// are steps for the trains (the motors reached 444.0 and 442.7 rad/s): the allowance is then the swing after a step of
/// the motor's most acceleration (28 % kept back, the motors at 323 and 330 rad/s), not the twist at that jerk, which
/// kept back the most there is, half (the motors at 231 rad/s). The step's acceleration is the motor's own torque on
/// its rigid inertia, more than the belts' tension limits let the plan use, so more is kept back than the 6 % the
/// motors overshot by.
#[test]
fn a_jerky_corner_on_the_belt_gantry_keeps_its_motors_within_their_speed() {
    let entry = sim_machines::find("t-gantry").unwrap();
    for (jerk, least) in [(2000.0, 0.97), (1e5, 0.7)] {
        let mut cfg = entry.config();
        cfg.set_text(&format!("axis.x.max_jerk_m_s3 = {jerk:?}")).unwrap();
        cfg.set_text(&format!("axis.z.max_jerk_m_s3 = {jerk:?}")).unwrap();
        let top = cfg.f64("drive.max_speed_rad_s").unwrap();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        let pieces = [
            Piece::Line(vec![0.5, 0.35]),
            Piece::Arc { to: vec![0.6, 0.25], centre: vec![0.5, 0.25], clockwise: true, plane: None },
            Piece::Line(vec![0.6, 0.05]),
        ];
        let points = sim.plan_path(&pieces, true).unwrap();
        let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
        for (k, motor) in load.motors.iter().enumerate() {
            let peak = motor.peak_speed;
            assert!(peak < top && peak > least * top, "jerk {jerk}, motor {k}: {peak} rad/s");
        }
    }
}

/// A fault set in the run leaves the cycle as it was timed: the controller plans on the machine without faults. (It is not
/// timed anew for that, which takes up to a second.) A changed config times it anew, as a start with that config does.
#[test]
fn a_fault_in_the_run_keeps_the_timed_cycle_and_a_changed_config_times_it_anew() {
    let entry = sim_machines::find("rotary-table").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("profile.cycle_timing = \"time_optimal\"").unwrap();
    let setpoints = |sim: &mut Sim| -> Vec<Vec<f64>> {
        sim.command(sim_components::Command::StartCycle).unwrap();
        let step = |sim: &mut Sim| {
            sim.step();
            sim.control.planned_pos().to_vec()
        };
        (0..1000).map(|_| step(sim)).collect()
    };
    let mut healthy = Sim::new(entry, &cfg).unwrap();
    let unslowed = healthy.control.unslowed();
    assert!(unslowed.is_some(), "the limits over the cycle do not slow this machine: nothing is tested");
    let mut hurt = Sim::new(entry, &cfg).unwrap();
    let part = format!("motor.{}:magnet_loss:0.05", hurt.machine.motors()[0].id);
    hurt.inject(entry, &mut cfg.clone(), &part).unwrap();
    assert_eq!(hurt.control.unslowed(), unslowed);
    assert_eq!(setpoints(&mut hurt), setpoints(&mut healthy));

    let mut other = cfg.clone();
    other
        .set("table.payload_inertia_kgm2", toml::Value::Float(1.5 * cfg.f64("table.payload_inertia_kgm2").unwrap()))
        .unwrap();
    let mut changed = Sim::new(entry, &cfg).unwrap();
    changed.reconfigure(entry, &other).unwrap();
    let mut fresh = Sim::new(entry, &other).unwrap();
    assert_ne!(fresh.control.unslowed(), unslowed);
    assert_eq!(setpoints(&mut changed), setpoints(&mut fresh));
}
