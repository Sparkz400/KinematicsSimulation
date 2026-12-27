//! The faults of belts and what they run over that `faults_disturb`, `faults_loose` and `faults_wear` have not: flanges, tracking, dirt, a bent
//! idler, a bald stretch, a loose clamping plate, a wrinkled web and a roll off its axis, against hand calculations. The single axis
//! unless a test says otherwise: a belt of 300 N pretension on a pulley of 20 mm behind a gearbox 5 : 1.

mod hand;

use sim_components::analysis::analyse_cycle_with;
use sim_components::{Command, DriveMode, Sim};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::find;
use std::f64::consts::PI;

const M_PER_RAD: f64 = 0.02 / 5.0;

fn with(entry: &MachineEntry, mut cfg: Config, edits: &[&str]) -> Config {
    for e in edits {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap_or_else(|why| panic!("{e}: {why:?}"));
    }
    cfg
}

/// The single axis without a loss of its own.
fn lossless(edits: &[&str]) -> Sim {
    let entry = find("single-axis").unwrap();
    Sim::new(entry, &with(entry, machine_single_axis::lossless_config(), edits)).unwrap()
}

fn fault(part: &str, kind: &str, severity: f64) -> String {
    format!(r#"fault = [{{ part = "{part}", kind = "{kind}", severity = {severity:?} }}]"#)
}

fn pose(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

fn speed(sim: &Sim) -> f64 {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    vel[0]
}

/// By hand: a side force's friction of 0.03 of 300 N at the pulley's 20 mm is 0.18 N m, 0.036 N m at the motor through 5 : 1; half of
/// it at severity 0.5. At a constant speed the motor of a lossless axis turns against that alone.
#[test]
fn a_belt_on_its_flange_costs_its_friction() {
    for (severity, by_hand) in [(0.0, 0.0), (0.5, 0.018), (1.0, 0.036)] {
        let mut sim = lossless(&["effects.belt_stretch = false", &fault("belt", "flange_rub", severity)]);
        sim.set_drive_mode(0, DriveMode::Velocity(60.0)).unwrap();
        sim.run(1.0, |_| {});
        let torque = sim.torque[0];
        assert!((torque - by_hand).abs() < 2e-4, "severity {severity}: {torque} N m, by hand {by_hand}");
    }
}

/// By hand, ISO 281 for a deep groove ball bearing: a side load of half the radial one makes P = 0.56 Fr + 1.99 x 0.5 Fr = 1.555 Fr; one of
/// 0.2 Fr (severity 0.4) is under e = 0.22 and changes nothing. The life goes with the cube, 1.555^3 = 3.76 times shorter.
#[test]
fn a_pulley_out_of_line_loads_its_bearing_sideways() {
    let entry = find("single-axis").unwrap();
    let load = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, entry.config(), edits)).unwrap();
        analyse_cycle_with(&mut sim, false).unwrap().motors[0].radial_load_equivalent.unwrap()
    };
    let sound = load(&[]);
    for (part, kind) in [("pulley", "misaligned"), ("belt", "flange_rub")] {
        let factor = |s| load(&[&fault(part, kind, s)]) / sound;
        // (The rub itself pulls at the belt a little: a hundredth.)
        assert!((factor(1.0) / 1.555 - 1.0).abs() < 0.01, "{part}/{kind}: {}", factor(1.0));
        assert!((factor(0.4) - 1.0).abs() < 0.01, "{part}/{kind}: {}", factor(0.4));
    }
}

/// By hand: a belt that steers 5 mm a metre has used up its millimetre of clearance 0.2 m from where it runs true, and has climbed the flange
/// at 0.4 m, where it drags with twice its pretension, 600 N. Between them the friction takes 600 x 0.2 / 2 = 60 J, before them nothing; at
/// severity 0.5 the flange is 0.4 m away.
#[test]
fn a_belt_that_steers_aside_climbs_its_flange_and_jams() {
    let run = |severity: f64, to: f64| {
        let entry = find("single-axis").unwrap();
        let start = pose(&Sim::new(entry, &machine_single_axis::lossless_config()).unwrap())[0];
        let off = format!(
            r#"fault = [{{ part = "belt", kind = "tracking_off", severity = {severity:?}, position_m = {start:?} }}]"#
        );
        let mut sim = lossless(&["geometry.stroke_m = 2.0", &off]);
        sim.set_drive_mode(0, DriveMode::Velocity(0.4 / M_PER_RAD)).unwrap();
        while pose(&sim)[0] < start + to && sim.time() < 3.0 {
            sim.step();
        }
        assert!(sim.time() < 3.0, "{} m", pose(&sim)[0] - start);
        -sim.fault_energy
    };
    assert_eq!(run(1.0, 0.19), 0.0);
    let climbed = run(1.0, 0.4);
    assert!((climbed / 60.0 - 1.0).abs() < 0.01, "{climbed} J, by hand 60 J");
    assert_eq!(run(0.5, 0.39), 0.0);
}

/// By hand: the teeth of a pulley of 20 mm at 5 mm of pitch are 2 pi 20 / 5 = 25.13, 5.0265 to a turn of the motor through 5 : 1; dirt in them
/// swings the torque by 0.03 of the peak of 3.8 N m, 0.114 N m.
#[test]
fn a_dirty_belt_ripples_with_the_teeth_of_its_pulley() {
    let mut sim = lossless(&["effects.belt_stretch = false", &fault("belt", "contaminated", 1.0)]);
    sim.set_drive_mode(0, DriveMode::Velocity(60.0)).unwrap();
    sim.run(0.3, |_| {});
    let inertia = sim_components::control::rigid_inertias(sim.machine.as_ref(), &pose(&sim))[0];
    let (dt, mut before, mut sums) = (sim.dt, speed(&sim) / M_PER_RAD, [0.0; 3]);
    let order = 2.0 * PI * 0.02 / 0.005 / 5.0;
    // (Ten periods of the teeth at 60 rad/s.)
    sim.run(10.0 * 2.0 * PI / order / 60.0, |s| {
        let now = speed(s) / M_PER_RAD;
        let (load, turned) = (s.torque[0] - inertia * (now - before) / dt, order * pose(s)[0] / M_PER_RAD);
        before = now;
        sums = [sums[0] + load * turned.sin(), sums[1] + load * turned.cos(), sums[2] + 1.0];
    });
    let height = 2.0 * sums[0].hypot(sums[1]) / sums[2];
    assert!((height / 0.114 - 1.0).abs() < 0.05, "{height} N m, by hand 0.114");
}

/// By hand: an idler thrown by 0.2 mm lengthens the belt by up to 0.4 mm. The carriage gives way by the share of the loop on the side without
/// the idler: the loop is 2.2 travels long, its pulleys 0.05 travels beyond the ends, so in the middle of the travel (0.5 + 0.05) / 2.2 = 1/4 of
/// it, 0.1 mm, a quarter of a turn of the idler (12 mm of radius: 18.85 mm) from the place it is true at.
#[test]
fn a_bent_idler_moves_the_carriage_by_its_share_of_the_belt() {
    let entry = find("t-gantry").unwrap();
    let off =
        ["effects.guide_friction = false", "effects.gearbox_efficiency = false", "effects.gearbox_backlash = false"];
    let mut base = with(entry, entry.config(), &off);
    let axis = Sim::new(entry, &base).unwrap().machine.axes()[0].clone();
    let middle = 0.5 * (axis.min + axis.max);
    base = with(entry, base, &[&format!("start.pose = [{middle:?}, 0.35]")]);
    let stands = |from: f64| {
        let true_at = middle - from;
        let text = format!(r#"fault = [{{ part = "idler.x", kind = "runout", position_m = {true_at:?} }}]"#);
        let mut sim = Sim::new(entry, &with(entry, base.clone(), &[&text])).unwrap();
        sim.run(2.5, |_| {});
        pose(&sim)[0]
    };
    let moved = stands(0.25 * 2.0 * PI * 0.012) - stands(0.0);
    assert!((moved - 1e-4).abs() < 4e-6, "{moved} m, by hand 1e-4 m");
}

/// By hand: with the shipped law the bald stretch passes 0.05 x 3.8 N m x 5 / 0.02 m = 47.5 N, which moves 6 kg and the pulley's 0.25 kg at
/// 7.60 m/s^2 where the move asks for 10. Before the stretch comes to the pulley the belt has not slipped, on it it slips, and beyond it no
/// more. (Here 0.12 m long, the move under full acceleration over all of it.)
#[test]
fn a_bald_stretch_of_belt_slips_only_while_it_is_on_the_pulley() {
    let entry = find("single-axis").unwrap();
    let bare = [
        "axis.x.max_velocity_m_s = 2.5",
        "effects.guide_friction = false",
        "effects.gearbox_efficiency = false",
        "effects.tooth_meshing = false",
        "effects.belt_mass = false",
        "effects.drive_monitoring = false",
        "fault_law.bald_spot_width_m = 0.12",
    ];
    let start = pose(&Sim::new(entry, &with(entry, hand::config(entry), &bare)).unwrap())[0];
    let at = start + 0.15;
    let bald = format!(r#"fault = [{{ part = "belt", kind = "bald_spot", position_m = {at:?} }}]"#);
    let mut sim = Sim::new(entry, &with(entry, hand::config(entry), &[&bare[..], &[&bald]].concat())).unwrap();
    sim.command(Command::MoveTo(vec![start + 0.8])).unwrap();
    let motor = |sim: &Sim| {
        let (mut angle, mut speed) = ([0.0], [0.0]);
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        angle[0] * M_PER_RAD
    };
    let (first, slid) = (motor(&sim), |sim: &Sim| sim.machine.loose()[0].1.slipped);
    let run_to = |sim: &mut Sim, place: f64| {
        while motor(sim) - first < place {
            sim.step();
        }
    };
    run_to(&mut sim, 0.088);
    assert_eq!(slid(&sim), 0.0);
    run_to(&mut sim, 0.11);
    let (v0, t0) = (speed(&sim), sim.time());
    run_to(&mut sim, 0.19);
    let a = (speed(&sim) - v0) / (sim.time() - t0);
    assert!((a / 7.6 - 1.0).abs() < 0.02, "{a} m/s^2, by hand 7.60");
    run_to(&mut sim, 0.213);
    let over = slid(&sim);
    assert!(over.abs() > 1e-3, "{over} rad");
    run_to(&mut sim, 0.4);
    assert_eq!(slid(&sim), over);
}

/// By hand: a clamping plate with 0.5 mm of clearance on the carriage, against the friction of the guide, is 0.5 mm of lost motion at a
/// reversal; and it bangs: when the drive reverses the carriage runs free through the gap, so for a while nothing brakes it.
#[test]
fn a_loose_clamping_plate_loses_its_clearance_at_a_reversal() {
    let entry = find("single-axis").unwrap();
    let lost = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, entry.config(), edits)).unwrap();
        let start = pose(&sim)[0];
        let mut lag = |target: f64| {
            sim.command(Command::MoveTo(vec![target])).unwrap();
            sim.run(0.5, |_| {});
            let (mut angle, mut speed, mut rigid) = ([0.0], [0.0], [0.0]);
            sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
            sim.machine.forward(&angle, &mut rigid);
            let lag = pose(&sim)[0] - rigid[0];
            sim.run(2.5, |_| {});
            lag
        };
        let there = lag(start + 0.1);
        lag(start) - there
    };
    let slow = "axis.x.max_velocity_m_s = 0.05";
    let play = lost(&[slow, &fault("clamp", "plate_loose", 1.0)]) - lost(&[slow]);
    assert!((play / 5e-4 - 1.0).abs() < 0.03, "{play} m, by hand 5e-4 m");
}

/// By hand: a web of 4 GPa x 50 um x 0.4 m = 80 kN on two spans of 1 m under the dancer is 160 kN/m, and with the 1 kN/m of its air spring
/// 161 kN/m; in wrinkles half its width carries, 81 kN/m, and the dancer swings at sqrt(81 / 161) = 0.7093 of its frequency.
#[test]
fn a_wrinkled_web_carries_on_half_its_width() {
    let entry = find("winder").unwrap();
    let hz = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, entry.config(), edits)).unwrap();
        sim.step();
        sim.machine.modes(&[1.0])[0].hz
    };
    let share = hz(&[&fault("web", "wrinkled", 1.0)]) / hz(&[]);
    assert!((share - (81.0f64 / 161.0).sqrt()).abs() < 1e-3, "{share}");
}

/// By hand: the rewind's core 1 mm off its shaft winds up 1 mm x sin(phi) more and less than a round one; the dancer hangs on two spans and
/// takes half of it, 0.5 mm. At 1 m/s on some 47 mm of radius that is 3.4 times a second, far below the dancer's 26 Hz, which adds
/// (3.4 / 26)^2 = 2 %. (Its position loop, which would trim the slow part away, is off.)
#[test]
fn a_roll_off_its_axis_swings_the_dancer_by_half_its_throw() {
    let entry = find("winder").unwrap();
    let swing = |edits: &[&str]| {
        let still =
            ["dancer.position_loop = false", "axis.web.max_velocity_m_s = 1.0", "effects.dancer_friction = false"];
        let mut sim = Sim::new(entry, &with(entry, entry.config(), &[&still[..], edits].concat())).unwrap();
        sim.command(Command::MoveTo(vec![5.0])).unwrap();
        sim.run(1.0, |_| {});
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        sim.run(0.35, |s| (low, high) = (low.min(s.state[2]), high.max(s.state[2])));
        0.5 * (high - low)
    };
    let (round, off) = (swing(&[]), swing(&[&fault("roll.rewind", "eccentric", 1.0)]));
    assert!(round < 2e-5, "the round roll swings it by {round} m");
    assert!((off / 5.1e-4 - 1.0).abs() < 0.05, "{off} m, by hand 5.1e-4 m");
}

/// A machine without the part says what it lacks.
#[test]
fn a_belt_fault_without_the_belt_is_refused() {
    let refused = |id: &str, part: &str, kind: &str| {
        let entry = find(id).unwrap();
        match Sim::new(entry, &with(entry, entry.config(), &[&fault(part, kind, 1.0)])).err() {
            Some(ConfigError::Part(key, _)) => key,
            other => panic!("{id} {part}/{kind}: {other:?}"),
        }
    };
    assert_eq!(refused("screw-axis", "belt", "flange_rub"), "error-fault-needs-value");
    assert_eq!(refused("single-axis", "idler", "runout"), "error-fault-needs-value");
    assert_eq!(refused("screw-axis", "belt", "bald_spot"), "error-fault-not-modelled");
}
