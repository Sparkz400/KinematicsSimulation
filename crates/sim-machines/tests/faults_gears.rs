//! The faults of gearboxes, screws, guides and linear motors that `faults_disturb`, `faults_loose` and `faults_wear` have not, against hand
//! calculations: a strain wave gear that ratchets, a bent screw, guides with play, bowed or without a support, chips and the air gap.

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

fn sim(id: &str, edits: &[&str]) -> Sim {
    let entry = find(id).unwrap();
    Sim::new(entry, &with(entry, entry.config(), edits)).unwrap_or_else(|e| panic!("{id} {edits:?}: {e:?}"))
}

fn fault(part: &str, kind: &str) -> String {
    format!(r#"fault = [{{ part = "{part}", kind = "{kind}" }}]"#)
}

fn pose(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

/// By hand: the first joint of the SCARA behind its strain wave gear of 100 : 1, whose teeth ride over at a twentieth of the motor's peak torque where
/// the move asks for more: it is off by what the teeth jumped, more than one of pi / 100 = 31.4 mrad, and the drive ends the move with no
/// error it could see. A sound gear loses nothing. (By whole teeth, and the energy of a jump: `mech`.)
#[test]
fn a_strain_wave_gear_that_ratchets_leaves_the_joint_off_by_what_it_jumped() {
    let entry = find("scara").unwrap();
    let still = ["effects.drive_monitoring = false", "fault_law.ratcheting_torque_share_at_full = 0.05"];
    let ends = |edits: &[&str]| {
        let mut sim =
            Sim::new(entry, &with(entry, sim_core::testkit::by_hand(entry.config()), &[&still[..], edits].concat()))
                .unwrap();
        let mut target = pose(&sim);
        target[0] -= 0.4;
        sim.command(Command::MoveTo(target.clone())).unwrap();
        sim.run(4.0, |_| {});
        let loose = *sim.machine.loose()[0].1;
        let off = pose(&sim)[0] - target[0];
        (off, loose.slipped, loose.tooth, sim.control.drives[0].following_error, sim.fault_energy)
    };
    let (off, jumped, tooth, error, energy) = ends(&[&fault("gearbox", "ratcheting")]);
    assert!((tooth - PI / 100.0).abs() < 1e-15 && jumped.abs() > tooth, "{jumped} rad at {tooth} a tooth");
    assert!((off.abs() - jumped.abs()).abs() < 0.03 * jumped.abs(), "{off} rad off, {jumped} rad jumped");
    assert!(error.abs() < 1e-2 && energy < 0.0, "{error} rad, {energy} J");
    let (off, jumped, ..) = ends(&[]);
    assert!(off.abs() < 1e-3 && jumped == 0.0, "{off} rad off, {jumped} rad jumped");
}

/// By hand: a screw 21.744 mm thick at the root and 1 m long, fixed and supported, has its first critical speed at 3.9266^2 sqrt(E / rho) d / 4 =
/// 15.418 x 5122.7 x 0.005436 = 429.4 rad/s, and half its mass is 1.4575 kg: with a damping ratio of 0.03 c = 2 x 0.03 x 1.4575 x 429.4 =
/// 37.55 N s/m. Bowed by 0.3 mm it swings out to y^2 = 9e-8 / ((1 - 0.4882)^2 + (0.06 x 0.6987)^2) = 3.413e-7 m^2 at 300 rad/s and takes
/// c omega y^2 = 3.845e-3 N m; at the critical speed y^2 = 9e-8 / 0.06^2 = 2.5e-5 m^2 and it takes 0.4030 N m.
#[test]
fn a_bent_screw_runs_away_at_its_critical_speed() {
    let torque = |speed: f64, edits: &[&str]| {
        let long = ["effects.hard_stops = false", "effects.torque_ripple = false", "effects.drive_monitoring = false"];
        let mut sim = sim("screw-axis", &[&long[..], edits].concat());
        sim.set_drive_mode(0, DriveMode::Velocity(speed)).unwrap();
        sim.run(1.2, |_| {});
        let (mut sum, mut n) = (0.0, 0.0);
        sim.run(0.2, |s| (sum, n) = (sum + s.torque[0], n + 1.0));
        sum / n
    };
    for (speed, by_hand) in [(300.0, 3.845e-3), (429.35, 0.4030)] {
        let more = torque(speed, &[&fault("screw", "bent")]) - torque(speed, &[]);
        assert!((more / by_hand - 1.0).abs() < 0.03, "{speed} rad/s: {more} N m, by hand {by_hand}");
    }
}

/// By hand, on the gantry: a guide of the X axis with 50 um of clearance either way lets the Z axis, which hangs on it, down by 50 um; one
/// whose rail is bowed by 0.2 mm has it 0.2 mm up in the middle of the travel and sin(pi / 4) of that in its first quarter. The X axis stays.
#[test]
fn a_guide_with_play_or_a_bow_shows_across_its_travel() {
    let entry = find("t-gantry").unwrap();
    let off =
        ["effects.guide_friction = false", "effects.gearbox_efficiency = false", "effects.gearbox_backlash = false"];
    let base = with(entry, entry.config(), &off);
    let x = Sim::new(entry, &base).unwrap().machine.axes()[0].clone();
    let moved = |through: f64, kind: &str| {
        let at = x.min + through * (x.max - x.min);
        let cfg = with(entry, base.clone(), &[&format!("start.pose = [{at:?}, 0.35]")]);
        let stands = |edits: &[&str]| {
            let mut sim = Sim::new(entry, &with(entry, cfg.clone(), edits)).unwrap();
            sim.run(2.5, |_| {});
            pose(&sim)
        };
        let (faulty, sound) = (stands(&[&fault("guide.x", kind)]), stands(&[]));
        [faulty[0] - sound[0], faulty[1] - sound[1]]
    };
    for (through, kind, by_hand) in
        [(0.5, "play", -5e-5), (0.5, "rail_bowed", 2e-4), (0.25, "rail_bowed", 2e-4 * (PI / 4.0).sin())]
    {
        let [along, across] = moved(through, kind);
        assert!((across - by_hand).abs() < 0.02 * by_hand.abs(), "{kind} at {through}: {across} m, by hand {by_hand}");
        assert!(along.abs() < 2e-6, "{kind}: {along} m along the travel");
    }
}

/// By hand: a rail over twice its span sags 2^3 = 8 times as far under the same carriage (F L^3 / (48 E I)); the control, which goes by the
/// beam as it was built, takes one of the eight back, and the tool hangs seven of them low.
#[test]
fn a_rail_without_its_support_sags_eight_times_as_far() {
    let stands = |edits: &[&str]| {
        let mut sim = sim("t-gantry", &[&["effects.beam_sag = true"], edits].concat());
        sim.run(1.0, |_| {});
        let mut all = Vec::new();
        sim.sample(&mut all);
        [all[sim.signal_index("beam.deflection").unwrap()], pose(&sim)[1]]
    };
    let ([sag, level], [broken, low]) = (stands(&[]), stands(&[&fault("guide", "rail_sag")]));
    assert!(sag > 1e-5 && (broken / sag / 8.0 - 1.0).abs() < 1e-6, "{broken} m against {sag} m");
    assert!(((level - low) / (7.0 * sag) - 1.0).abs() < 0.02, "{} m low, by hand {}", level - low, 7.0 * sag);
}

/// By hand: chips on 30 mm of a linear motor's magnets drag with 0.02 of the attraction A at their middle, over a sin^2: driving over them takes
/// 0.02 A x 0.03 / 2 of the carriage.
#[test]
fn chips_on_the_magnets_take_their_drag_over_their_length() {
    let entry = find("linear-motor-axis").unwrap();
    let attraction = entry.config().f64("linear_motor.attraction_force_n").unwrap();
    let start = pose(&sim("linear-motor-axis", &[]))[0];
    let at = start + 0.1;
    let chips = format!(r#"fault = [{{ part = "linear_motor", kind = "chips", position_m = {at:?} }}]"#);
    let mut sim = sim("linear-motor-axis", &[&chips]);
    sim.command(Command::MoveTo(vec![start + 0.2])).unwrap();
    sim.run(2.0, |_| {});
    let by_hand = 0.02 * attraction * 0.015;
    assert!((-sim.fault_energy / by_hand - 1.0).abs() < 0.02, "{} J, by hand {by_hand}", -sim.fault_energy);
}

/// By hand: the attraction goes with the square of the field and the force constant with the field. A gap that has closed (1.3 of the attraction)
/// leaves the mover's current at 1 / sqrt(1.3) = 0.877 of what it held with, one that has opened (0.7) at 1 / sqrt(0.7) = 1.195.
#[test]
fn the_air_gap_moves_the_force_constant_with_the_root_of_the_attraction() {
    let holds = |edits: &[&str]| {
        let mut sim = sim("mover-track", edits);
        sim.run(0.5, |_| {});
        sim.control.drives[0].current
    };
    let sound = holds(&[]);
    for (kind, factor) in [("gap_closed", 1.3f64), ("gap_opened", 0.7)] {
        let share = holds(&[&fault("linear_motor", kind)]) / sound;
        assert!((share * factor.sqrt() - 1.0).abs() < 0.01, "{kind}: {share}");
    }
}

/// What a machine cannot show is refused with the reason.
#[test]
fn a_fault_the_machine_has_no_place_for_says_why() {
    let refused = |id: &str, part: &str, kind: &str| {
        let entry = find(id).unwrap();
        match Sim::new(entry, &with(entry, entry.config(), &[&fault(part, kind)])).err() {
            Some(ConfigError::Part(key, _)) => key,
            other => panic!("{id} {part}/{kind}: {other:?}"),
        }
    };
    let gantry = find("t-gantry").unwrap();
    assert_eq!(refused("single-axis", "guide", "play"), "error-fault-needs-cross-axis");
    assert_eq!(refused("single-axis", "gearbox", "ratcheting"), "error-fault-not-modelled");
    assert_eq!(refused("single-axis", "screw", "bent"), "error-fault-needs-value");
    let straight = with(gantry, sim_core::testkit::by_hand(gantry.config()), &[&fault("guide", "rail_sag")]);
    assert!(matches!(Sim::new(gantry, &straight).err(), Some(ConfigError::Part("error-fault-needs-effect", _))));
}
