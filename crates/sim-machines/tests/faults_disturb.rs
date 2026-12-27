//! The faults that come back: once per revolution, tooth or ball, or at one place of the travel (`sim_components::disturb`), and the
//! parameter faults beside them, against hand calculations. The single axis unless a test says otherwise: a belt axis with a pulley of
//! 20 mm behind a gearbox 5 : 1, so 4 mm of travel per radian of the motor.

mod hand;

use sim_components::analysis::{BUDGET_TOLERANCE, analyse_cycle_with};
use sim_components::{DriveMode, Sim};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::find;
use std::f64::consts::TAU;

const M_PER_RAD: f64 = 0.02 / 5.0;

fn single(edits: &[&str]) -> (&'static MachineEntry, Config) {
    let entry = find("single-axis").unwrap();
    (entry, with(entry, machine_single_axis::lossless_config(), edits))
}

fn with(entry: &MachineEntry, mut cfg: Config, edits: &[&str]) -> Config {
    for e in edits {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap();
    }
    cfg
}

fn file(name: &str) -> (&'static MachineEntry, Config) {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name);
    let entry = sim_machines::load_file(&path).unwrap();
    (entry, entry.config())
}

fn fault(part: &str, kind: &str) -> String {
    format!(r#"fault = [{{ part = "{part}", kind = "{kind}" }}]"#)
}

fn refusal(entry: &MachineEntry, cfg: &Config) -> &'static str {
    match Sim::new(entry, cfg).err() {
        Some(ConfigError::Part(key, _)) => key,
        other => panic!("{other:?}"),
    }
}

fn pose(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

/// What the motor turns against over 0.8 s at 60 rad/s (0.24 m/s, 0.19 m), after 0.3 s to get there, on the rigid drive train: its
/// torque less J dw/dt, which is the part of the ripple the velocity loop lets through. Rows of (angle, torque).
fn at_constant_speed(edits: &[&str]) -> (Vec<[f64; 2]>, f64) {
    let rigid = ["effects.belt_stretch = false"];
    let (entry, cfg) = single(&[&rigid[..], edits].concat());
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.set_drive_mode(0, DriveMode::Velocity(60.0)).unwrap();
    sim.run(0.3, |_| {});
    let mut rows = Vec::new();
    let angle = sim.signal_index("motor.m.angle").unwrap();
    let mut row = Vec::new();
    let inertia = sim_components::control::rigid_inertias(sim.machine.as_ref(), &pose(&sim))[0];
    let speed_of = |s: &Sim| {
        let (mut a, mut w) = ([0.0], [0.0]);
        s.machine.motor_state(&s.state, &mut a, &mut w);
        w[0]
    };
    let (mut before, dt) = (speed_of(&sim), sim.dt);
    sim.run(0.8, |s| {
        s.sample_base(&mut row);
        let now = speed_of(s);
        rows.push([row[angle], s.torque[0] - inertia * (now - before) / dt]);
        before = now;
    });
    let p = sim.control.drive_params_of(0);
    (rows, p.torque_of(p.max_current))
}

/// The amplitude of the torque's part that comes `order` times per revolution.
fn line(rows: &[[f64; 2]], order: f64) -> f64 {
    let mean = rows.iter().map(|r| r[1]).sum::<f64>() / rows.len() as f64;
    let (mut c, mut s) = (0.0, 0.0);
    for r in rows {
        c += (r[1] - mean) * (order * r[0]).cos();
        s += (r[1] - mean) * (order * r[0]).sin();
    }
    2.0 * c.hypot(s) / rows.len() as f64
}

/// The order between `low` and `high` where the line is highest, in steps of 0.01 (0.8 s at 60 rad/s are 7.6 revolutions: lines are
/// 0.13 wide), and its height.
fn strongest(rows: &[[f64; 2]], low: f64, high: f64) -> (f64, f64) {
    let steps = ((high - low) / 0.01).round() as usize;
    (0..=steps).map(|i| low + 0.01 * i as f64).map(|n| (n, line(rows, n))).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap()
}

/// The ripple of the motor's torque at constant speed comes as often as the geometry says. By hand, per revolution of the motor: a pitted
/// outer race 9 / 2 (1 - 7.94 / 39.04) = 3.585, an inner race 5.415, a shaft out of line 2, a pitted tooth face of the planetary gearbox
/// 18 (1 - 1/5) = 14.4 (at 60 rad/s: 34.2 Hz, 51.7 Hz, 19.1 Hz and 137.5 Hz). What the motor's torque does not turn the inertia with is the
/// load's: A = 0.1 of the peak torque for the shaft, and half of A for a drag A (1 + cos) / 2, 0.02 of the peak for a race.
#[test]
fn the_ripple_at_constant_speed_has_the_frequency_of_the_geometry() {
    let (quiet, _) = at_constant_speed(&[]);
    for (part, kind, hand, share) in [
        ("bearing", "outer_race", 3.585, 0.02),
        ("bearing", "inner_race", 5.415, 0.02),
        ("coupling", "misaligned", 2.0, 0.1),
        ("gearbox", "pitting", 14.4, 0.025),
    ] {
        let (rows, peak) = at_constant_speed(&[&fault(part, kind)]);
        let (order, height) = strongest(&rows, 1.0, 20.0);
        println!("{part}/{kind}: order {order} (by hand {hand}), {height} N m of {} N m", share * peak);
        assert!((order - hand).abs() < 0.03, "{part}/{kind}: {order} per revolution, by hand {hand}");
        assert!(line(&quiet, hand) < 0.05 * height, "{part}/{kind}: the healthy run has it too");
        assert!((height / (share * peak) - 1.0).abs() < 0.05, "{part}/{kind}: {height} N m");
    }
}

/// A sun tooth that is broken out meets one of three planets 3 (1 - 1/5) = 2.4 times per revolution, each time for a tenth of the way: the
/// torque has lines at the multiples of 2.4 and none between them.
#[test]
fn a_broken_tooth_has_the_lines_of_its_passes() {
    let (rows, _) = at_constant_speed(&[&fault("gearbox", "broken_tooth")]);
    let (order, height) = strongest(&rows, 1.0, 40.0);
    let passes = order / 2.4;
    println!("strongest at {order}: {passes} times 2.4, {height} N m");
    assert!((passes - passes.round()).abs() < 0.02, "{order} is no multiple of 2.4");
    assert!(line(&rows, order + 1.2) < 0.15 * height, "between two passes: {}", line(&rows, order + 1.2));
}

/// The friction work over a dent, by hand: 10 times the guide's Coulomb friction of 15 N is 150 N at its worst, over 20 mm as sin^2, whose
/// mean is a half: 150 x 0.02 / 2 = 1.5 J, once for each crossing (the drag turns round within 0.01 m/s, the axis runs at 0.24 m/s). The
/// budget's row `fault` has it, and the motor pays it.
#[test]
fn a_dent_in_the_rail_takes_its_friction_work_and_the_budget_has_it() {
    let (entry, cfg) = single(&[]);
    let start = pose(&Sim::new(entry, &cfg).unwrap())[0];
    let at = start + 0.1;
    let dent = format!(r#"fault = [{{ part = "guide.x", kind = "dent", position_m = {at:?} }}]"#);
    let mut sim = Sim::new(entry, &with(entry, cfg, &[&dent])).unwrap();
    sim.set_drive_mode(0, DriveMode::Velocity(0.24 / M_PER_RAD)).unwrap();
    while pose(&sim)[0] < at - 0.011 {
        sim.step();
    }
    assert_eq!(sim.fault_energy, 0.0, "before the dent");
    while pose(&sim)[0] < at + 0.02 {
        sim.step();
    }
    println!("{} J", sim.fault_energy);
    assert!((sim.fault_energy + 1.5).abs() < 0.01, "{} J, by hand -1.5 J", sim.fault_energy);
}

/// A pitted race brakes whichever way the shaft turns: its drag swings between nothing and 0.04 of the motor's peak torque, on the mean by
/// hand 0.02 of it, against the motion. (Measured 2 to 4 % more: the shaft is slower where the drag is high, and longer there.)
#[test]
fn a_damaged_bearing_brakes_both_ways() {
    let (entry, cfg) = single(&[]);
    let mean = |speed: f64, edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, cfg.clone(), edits)).unwrap();
        sim.set_drive_mode(0, DriveMode::Velocity(speed)).unwrap();
        sim.run(0.3, |_| {});
        let (mut sum, mut n) = (0.0, 0);
        // Eight passes of the race.
        sim.run(8.0 * TAU / (3.58478 * speed.abs()), |s| (sum, n) = (sum + s.torque[0], n + 1));
        sum / n as f64
    };
    let drive = Sim::new(entry, &cfg).unwrap().control.drive_params_of(0).clone();
    let hand = 0.02 * drive.torque_of(drive.max_current);
    for speed in [60.0, -20.0] {
        let more = mean(speed, &[&fault("bearing", "outer_race")]) - mean(speed, &[]);
        println!("{speed} rad/s: {more} N m, by hand {hand} against the motion");
        assert!((more - hand * speed.signum()).abs() < 0.05 * hand, "{speed} rad/s: {more} N m, by hand {hand}");
    }
}

/// A step between two rails pushes the carriage back and then on, a sine over its length: at rest a quarter of the way in, by hand its whole
/// force, 10 times the guide's 15 N, so the motor holds 150 N x 4 mm/rad = 0.6 N m, and none in the middle.
#[test]
fn a_rail_step_pushes_the_carriage_at_rest() {
    let (entry, cfg) = single(&[]);
    let start = pose(&Sim::new(entry, &cfg).unwrap())[0];
    let width = sim_components::inject::law(&cfg, "rail_step_width_m").unwrap();
    let held = |by: f64| {
        let at = start + by * width;
        let step = format!(r#"fault = [{{ part = "guide", kind = "rail_step", position_m = {at:?} }}]"#);
        let mut sim = Sim::new(entry, &with(entry, cfg.clone(), &[&step])).unwrap();
        sim.run(1.5, |_| {});
        sim.torque[0]
    };
    // (In at a quarter: the step's middle is a quarter of its width further on.)
    let (quarter, middle) = (held(0.25), held(0.0));
    let hand = -150.0 * M_PER_RAD;
    println!("{quarter} N m, in the middle {middle}");
    assert!(
        (quarter - hand).abs() < 0.01 * hand.abs() && middle.abs() < 1e-3,
        "{quarter} N m, by hand {hand}, {middle}"
    );
}

/// A place of the belt with broken cords, at rest over it: the carriage stands 0.2 mm (`cord_break_error_m`) off where the motor holds it,
/// than with the spot elsewhere, whatever the belt's stiffness is.
#[test]
fn a_carriage_at_rest_stands_off_by_the_error_of_its_belt() {
    let stands = |position: f64, edits: &[&str]| {
        let entry = find("single-axis").unwrap();
        let mut cfg = with(entry, hand::config(entry), &["effects.guide_friction = false"]);
        cfg = with(entry, cfg, edits);
        let start = pose(&Sim::new(entry, &cfg).unwrap())[0];
        let spot =
            format!(r#"fault = [{{ part = "belt", kind = "cord_break", position_m = {:?} }}]"#, start + position);
        let mut sim = Sim::new(entry, &with(entry, cfg, &[&spot])).unwrap();
        sim.run(2.0, |_| {});
        pose(&sim)[0] - start
    };
    for edits in [&[][..], &["belt.stiffness_ea_n = 200000.0"]] {
        let (on, off) = (stands(0.0, edits), stands(0.1, edits));
        println!("on the spot {on} m, beside it {off} m");
        assert!((on - off - 2e-4).abs() < 2e-6, "{on} m and {off} m, by hand 2e-4 m apart");
    }
}

/// A screw whose lead is 0.1 mm a metre long: the Z axis of the portal, sent 0.1 m beyond the middle of its travel, stands 0.01 mm
/// further. (The tool's tip is 0.15 m below the slide, so the drive train's stiffness has to be
/// the screw's at the slide, not at the tip: `Machine::trains` had it at the tip and put it 25 % too soft. Without the friction of the guide and of
/// the nut, `effects.gearbox_efficiency`, which hold a part of it back at rest.)
#[test]
fn a_screw_with_a_lead_error_goes_wrong_with_the_travel() {
    let (entry, base) = file("portal-c.toml");
    let base = with(entry, base, &["effects.guide_friction = false", "effects.gearbox_efficiency = false"]);
    let z = Sim::new(entry, &base).unwrap().machine.axes().iter().position(|a| a.id == "z").unwrap();
    let reached = |edits: &[&str], by: f64| {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
        let axis = &sim.machine.axes()[z];
        let mut target = pose(&sim);
        target[z] = 0.5 * (axis.min + axis.max) + by;
        sim.command(sim_components::Command::MoveTo(target)).unwrap();
        sim.run(1.5, |_| {});
        pose(&sim)[z]
    };
    let error = reached(&[&fault("screw.z", "lead_error")], 0.1) - reached(&[], 0.1);
    println!("{error} m");
    assert!((error - 1e-5).abs() < 2e-7, "{error} m, by hand 1e-5 m");
}

/// The energy budget of a cycle closes with every element in it: a drag and a wave round the shaft, a dent, a rail step and a belt spot on
/// the way.
#[test]
fn the_energy_budget_closes_with_every_kind_of_disturbance() {
    let entry = find("single-axis").unwrap();
    let names = [("bearing", "inner_race"), ("pulley", "eccentric"), ("gearbox", "broken_tooth"), ("guide", "dent")];
    let more = [("guide", "rail_step"), ("belt", "cord_break"), ("cable_chain", "snag")];
    let list: Vec<String> =
        names.iter().chain(&more).map(|(p, k)| format!(r#"{{ part = "{p}", kind = "{k}" }}"#)).collect();
    let cfg = with(entry, entry.config(), &[&format!("fault = [{}]", list.join(", "))]);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let budget = analyse_cycle_with(&mut sim, true).unwrap().budget.unwrap();
    println!("{} J of {} J", budget.unaccounted(), budget.supply);
    assert!(sim.fault_energy < -1.0, "{} J", sim.fault_energy);
    assert!(budget.unaccounted().abs() < BUDGET_TOLERANCE * budget.supply.abs(), "{} J", budget.unaccounted());
}

/// The wrong gearbox (4 : 1 where the controller counts on 5 : 1), homed where it stands: the axis goes 5 / 4 as far as it is told, 125 mm for 100 mm, and
/// the drive sees no following error of it.
#[test]
fn a_wrong_gear_ratio_travels_wrong_by_the_ratio() {
    let entry = find("single-axis").unwrap();
    let cfg = with(entry, entry.config(), &[&fault("gearbox", "wrong_ratio")]);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let start = pose(&sim)[0];
    sim.run(0.2, |_| {});
    assert!((pose(&sim)[0] - start).abs() < 1e-4, "it moved as the gearbox was put on: {} m", pose(&sim)[0] - start);
    sim.command(sim_components::Command::MoveTo(vec![start + 0.1])).unwrap();
    sim.run(2.5, |_| {});
    let gone = pose(&sim)[0] - start;
    println!("{gone} m, following error {} rad", sim.control.drives[0].following_error);
    assert!((gone - 0.125).abs() < 2e-4, "{gone} m, by hand 0.125 m");
    // A snapshot of it restored into a fresh simulation is the same run.
    let mut other = Sim::new(entry, &cfg).unwrap();
    other.restore(&sim.snapshot()).unwrap();
    sim.run(0.1, |_| {});
    other.run(0.1, |_| {});
    assert!(sim.state == other.state, "the restored run is another one");
    // Taken off again (the config's fault gone), the axis stays where it is and goes right from there.
    let at = pose(&sim)[0];
    sim.reconfigure(entry, &entry.config()).unwrap();
    sim.run(0.2, |_| {});
    assert!((pose(&sim)[0] - at).abs() < 2e-4, "{} m", pose(&sim)[0] - at);
}

/// Cold grease: the lubricant's viscosity goes with exp(B (1 / T - 1 / T_ref)) (`thermal_feedback.viscosity_slope_k`), so 25 K colder air
/// makes the gearbox's drag exp(B (1 / (T - 25) - 1 / T)) times what it was.
#[test]
fn cold_air_thickens_the_grease_by_the_viscosity_law() {
    let entry = find("single-axis").unwrap();
    let base = with(entry, entry.config(), &["effects.thermal_feedback = true"]);
    let factor = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
        sim.set_drive_mode(0, DriveMode::Velocity(60.0)).unwrap();
        sim.run(0.5, |_| {});
        sim.control.drives[0].torque
    };
    let slope = base.f64("thermal_feedback.viscosity_slope_k").unwrap();
    let ambient = base.f64("thermal_feedback.ambient_c").unwrap() + 273.15;
    let hand = (slope * (1.0 / (ambient - 25.0) - 1.0 / ambient)).exp();
    let (warm, cold) = (factor(&[]), factor(&[&fault("ambient", "drop")]));
    println!("{warm} N m warm, {cold} N m cold; the viscosity {hand} times");
    // Coulomb friction does not follow the viscosity: the whole grows, by less than the viscosity does.
    assert!(cold > 1.1 * warm && cold < hand * warm, "{cold} N m against {warm} N m");
}

/// A belt a tooth too short, by hand: 5 mm over a loop of 2.2 times the travel, times EA, on the pretension; a tooth too long takes
/// it off, down to a twentieth at most.
#[test]
fn a_belt_a_tooth_short_has_the_pretension_of_the_missing_tooth() {
    let entry = find("single-axis").unwrap();
    let base = with(entry, entry.config(), &["effects.guide_friction = false"]);
    let axis = Sim::new(entry, &base).unwrap().machine.axes()[0].clone();
    let tension = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
        sim.run(1.0, |_| {});
        let mut row = Vec::new();
        sim.sample(&mut row);
        let ids: Vec<usize> = (0..row.len()).filter(|&i| sim.signal_infos()[i].id.ends_with(".tension")).collect();
        ids.iter().map(|&i| row[i]).sum::<f64>() / ids.len() as f64
    };
    let (ea, set) = (base.f64("belt.stiffness_ea_n").unwrap(), base.f64("belt.pretension_n").unwrap());
    let more = ea * 0.005 / (2.2 * (axis.max - axis.min));
    let (healthy, short) = (tension(&[]), tension(&[&fault("belt", "tooth_short")]));
    let long = tension(&[&fault("belt", "tooth_long")]);
    println!("{healthy} N, short {short} N, long {long} N; by hand {more} N more");
    assert!((short - healthy - more).abs() < 0.02 * more, "{short} N, by hand {} N", healthy + more);
    assert!((long - (healthy - more.min(0.95 * set))).abs() < 0.02 * set, "{long} N");
}

/// One belt of a CoreXY, torn or slack: its sections have the tension of the fault, the other belt keeps its own.
#[test]
fn one_belt_of_a_corexy_goes_and_the_other_stays() {
    let (entry, base) = file("corexy.toml");
    let base = with(entry, base, &["effects.guide_friction = false"]);
    let tensions = |edits: &[&str]| -> Vec<f64> {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
        sim.run(1.0, |_| {});
        let mut row = Vec::new();
        sim.sample(&mut row);
        let at = |id: &str| row[sim.signal_index(id).unwrap()];
        ["belt.a1.tension", "belt.a2.tension", "belt.b1.tension", "belt.b2.tension"].map(at).to_vec()
    };
    let healthy = tensions(&[]);
    let slack = tensions(&[&fault("belt.a1", "pretension_loss")]);
    let cut = tensions(&[&fault("belt.a1", "cut")]);
    println!("healthy {healthy:?}\nslack {slack:?}\ncut {cut:?}");
    // By hand: 0.4 of the pretension is left in the slack belt (`belt_pretension_left_at_full`), in both its sections.
    for i in 0..2 {
        assert!((slack[i] / healthy[i] - 0.4).abs() < 0.02, "{slack:?} against {healthy:?}");
        assert!((slack[2 + i] / healthy[2 + i] - 1.0).abs() < 0.02, "{slack:?} against {healthy:?}");
    }
    assert_eq!(cut[0], 0.0);
    assert!(cut[2] > 0.5 * healthy[2], "{cut:?}");
}

/// A servo with a lost phase makes torque x (1 - sin^2) of the electrical angle, half on the mean; with its commutation 0.5 rad off,
/// cos 0.5 = 0.878 of it. Turning at a constant speed against a steady friction, the current then has to be 1 / 0.878 of the healthy one.
#[test]
fn a_commutation_that_is_off_costs_current_by_its_cosine() {
    let current = |edits: &[&str]| {
        let friction = ["effects.motor_friction = true"];
        let all: Vec<&str> = friction.iter().chain(edits).copied().collect();
        let (entry, cfg) = single(&all);
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim.set_drive_mode(0, DriveMode::Velocity(60.0)).unwrap();
        sim.run(0.5, |_| {});
        let (mut sum, mut n) = (0.0, 0);
        sim.run(0.5, |s| (sum, n) = (sum + s.control.drives[0].current, n + 1));
        sum / n as f64
    };
    let (healthy, off) = (current(&[]), current(&[&fault("motor.m", "commutation_offset")]));
    println!("{healthy} A, off {off} A");
    assert!((healthy / off / 0.5f64.cos() - 1.0).abs() < 0.01, "{healthy} A against {off} A");
    let lost = current(&[&fault("motor.m", "phase_lost")]);
    println!("a phase lost: {lost} A");
    assert!(lost > 1.2 * healthy, "{lost} A");
}

/// What a machine does not have it refuses, each with a message of its own: a wave generator on a planetary gearbox, a rack on a belt
/// axis, an axis that is not there, a belt's error on a belt that does not give, and a place for a fault that has none.
#[test]
fn a_disturbance_the_machine_has_no_part_for_is_refused() {
    for (edits, key) in [
        (vec![fault("gearbox", "wave_generator_worn")], "error-fault-needs-value"),
        (vec![fault("rack", "broken_tooth")], "error-fault-needs-value"),
        (vec![fault("guide.nope", "dent")], "error-fault-unknown-part"),
        (vec![fault("bearing.nope", "cage")], "error-fault-unknown-part"),
        (vec!["effects.belt_stretch = false".into(), fault("belt", "cord_break")], "error-fault-needs-elastic"),
    ] {
        let edits: Vec<&str> = edits.iter().map(String::as_str).collect();
        let (entry, cfg) = single(&edits);
        assert_eq!(refusal(entry, &cfg), key, "{edits:?}");
    }
    for bad in [
        r#"fault = [{ part = "guide", kind = "dent", position_m = 99.0 }]"#,
        r#"fault = [{ part = "motor.m", kind = "magnet_loss", position_m = 0.1 }]"#,
    ] {
        let (entry, cfg) = single(&[bad]);
        assert!(matches!(Sim::new(entry, &cfg), Err(ConfigError::Invalid(k)) if k == "fault[0].position_m"), "{bad}");
    }
    // The angle the tests above count in.
    assert!((TAU * M_PER_RAD - 0.0251327).abs() < 1e-6);
}

/// What the encoder's and the drive's faults do, by hand: a resolver's reading swings by 0.0015 rad twice per electrical revolution, a
/// coarse encoder reads whole steps of 2 pi / 2048, the winding has twice its resistance, and the velocity loop answers a step of its
/// setpoint with 0.3 of its Kp.
#[test]
fn the_reading_the_winding_and_the_loop_gain_follow_their_laws() {
    let (entry, base) = single(&["effects.encoder_resolution = false"]);
    let faulty = |kind: &str| {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), &[&fault("motor.m", kind)])).unwrap();
        sim.set_drive_mode(0, DriveMode::Velocity(20.0)).unwrap();
        sim.run(0.2, |_| {});
        sim
    };
    // The reading less the angle, over the angle.
    let mut resolver = faulty("resolver_mismatch");
    let mut rows = Vec::new();
    resolver.run(0.6, |s| {
        let (mut a, mut w) = ([0.0], [0.0]);
        s.machine.motor_state(&s.state, &mut a, &mut w);
        rows.push([a[0], s.control.drives[0].encoder() - a[0]]);
    });
    let order = 2.0 * resolver.control.drive_params_of(0).pole_pairs;
    let height = line(&rows, order);
    println!("resolver: {height} rad at {order} per revolution");
    assert!((height / 0.0015 - 1.0).abs() < 0.1, "{height} rad, by hand 0.0015");
    let mut coarse = faulty("encoder_resolution_loss");
    coarse.run(0.1, |s| {
        let steps = s.control.drives[0].encoder() / 0.003068;
        assert!((steps - steps.round()).abs() < 1e-6, "{steps} steps");
    });
    // (Against the copper at the warmth the same run has given it.)
    let up = faulty("winding_resistance_up");
    let (p, drive) = (up.control.drive_params_of(0), &up.control.drives[0]);
    let ratio = drive.winding_resistance(p) / p.resistance_at(drive.temperature_rise);
    assert!((ratio - 2.0).abs() < 1e-9, "{ratio} times the resistance");
    // The jump of the controller's torque at a step of the setpoint by 0.5 rad/s: gain * Kp * 0.5 (the integral adds a cycle's worth).
    let jump = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
        sim.set_drive_mode(0, DriveMode::Velocity(0.0)).unwrap();
        sim.run(0.05, |_| {});
        let before = sim.control.drives[0].controller_torque;
        sim.set_drive_mode(0, DriveMode::Velocity(0.5)).unwrap();
        while (sim.control.drives[0].speed_command - 0.5).abs() > 1e-9 {
            sim.step();
        }
        (sim.control.drives[0].controller_torque - before) / (0.5 * sim.control.drive_params_of(0).kp)
    };
    let (soft, sound) = (jump(&[&fault("motor.m", "loop_gain_low")]), jump(&[]));
    println!("loop: {soft} of Kp against {sound}");
    assert!((soft - 0.3).abs() < 0.01 && (sound - 1.0).abs() < 0.01, "{soft} of Kp, by hand 0.3; healthy {sound}");
}

/// Working a disturbance out asks a machine for its inverse, and an arm starts its next one from the last: the plant must not be the
/// machine asked. A palletiser with a cracked race of severity 0 runs bit for bit as the healthy one.
#[test]
fn a_disturbance_of_severity_0_leaves_an_arm_where_it_was() {
    let entry = find("palletiser").unwrap();
    let run = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, entry.config(), edits)).unwrap();
        sim.run(0.02, |_| {});
        sim.state
    };
    let zero = r#"fault = [{ part = "bearing", kind = "outer_race", severity = 0.0 }]"#;
    assert!(run(&[zero]) == run(&[]));
}

/// The diagnosis finds what the elements put in: the dent at its place (20 mm at the middle of the travel), a cracked inner race at 5.415
/// times per revolution, and a fault of severity 0 nowhere.
#[test]
fn the_diagnosis_names_the_place_of_a_dent_and_the_order_of_a_bearing() {
    use sim_components::diagnose::{Place, diagnose};
    let entry = find("single-axis").unwrap();
    let look = |fault: &str| diagnose(entry, &with(entry, entry.config(), &[fault])).unwrap();
    let axis = Sim::new(entry, &entry.config()).unwrap().machine.axes()[0].clone();
    let dent = look(&fault("guide", "dent"));
    let middle = 0.5 * (axis.min + axis.max);
    println!("{:?} {:?}", dent.place, dent.findings);
    let Place::Along { axis: 0, from, to, share } = dent.place else { panic!("{:?}", dent.place) };
    assert!(from <= middle && middle <= to && to - from < 0.15 * (axis.max - axis.min) && share >= 0.8);
    let race = look(&fault("bearing", "inner_race"));
    println!("{:?} {:?}", race.place, race.findings);
    let Place::Turning { motor: 0, order, .. } = race.place else { panic!("{:?}", race.place) };
    assert!((order - 5.415).abs() < 0.05, "{order} per revolution, by hand 5.415");
    // More friction everywhere has neither, and the motion's own slowest swing is not a line of it.
    let dry = look(&fault("friction", "lubrication_loss"));
    assert_eq!(dry.place, Place::Everywhere, "{dry:?}");
    let level = diagnose(entry, &with(entry, entry.config(), &["maintenance.level = 0.5"])).unwrap();
    assert!(!level.findings.is_empty(), "a neglected machine shows nowhere");
    let none = look(r#"fault = [{ part = "guide", kind = "dent", severity = 0.0 }]"#);
    assert!(none.findings.is_empty(), "severity 0 shows in {:?}", none.findings);
    assert!(diagnose(entry, &entry.config()).is_err(), "no fault to diagnose");
}

/// A signal of the base set or the machine's own, now.
fn signal(sim: &Sim, id: &str) -> f64 {
    let mut row = Vec::new();
    sim.sample(&mut row);
    row[sim.signal_index(id).unwrap_or_else(|| panic!("no signal {id}"))]
}

/// An error of the belt is a force between the carriage and its motors and none on anything else, by hand: at rest and without friction the X
/// carriage stands e = 0.2 mm off (`cord_break_error_m`) and nothing else moves. That is so on a frame that gives and with a tool that
/// leans (a force on the tool from nothing pushed the frame 0.38 mm and the tool 2.0 mm away), with a cylinder on the carriage (whose wrapper refused the fault), with one belt round two motors that also holds Z (its
/// stiffness taken a motor at a time gave 0.31 mm and moved Z by 0.04 mm), and on a portal whose tool is off the axes' centre (0.21 mm on Y).
#[test]
fn an_error_of_a_belt_moves_its_own_axis_only() {
    let crates = find("t-gantry").unwrap();
    let (gantry, on_file) = file("t-gantry.toml");
    let (portal, on_portal) = file("portal-c.toml");
    let (wrapped, on_wrapped) = file("pneumatic-axis.toml");
    for (entry, base, effect, part) in [
        (crates, crates.config(), None, "belt.x"),
        (gantry, on_file.clone(), Some("effects.frame_compliance = true"), "belt.x"),
        (gantry, on_file, Some("effects.tool_flex = true"), "belt.x"),
        (portal, on_portal, None, "belt.x"),
        (wrapped, on_wrapped, None, "belt"),
    ] {
        // (Nor a gearbox's play, on one side of which the pair pushes: 17 um here.)
        let off = ["guide_friction", "gearbox_efficiency", "gearbox_backlash"];
        let off: Vec<String> = (off.iter().filter(|e| base.bool(&format!("effects.{e}")).is_ok()))
            .map(|e| format!("effects.{e} = false"))
            .collect();
        let edits: Vec<&str> = off.iter().map(String::as_str).chain(effect).collect();
        let base = with(entry, base, &edits);
        let start = pose(&Sim::new(entry, &base).unwrap());
        let stands = |by: f64| {
            let at = start[0] + by;
            let spot = format!(r#"fault = [{{ part = "{part}", kind = "cord_break", position_m = {at:?} }}]"#);
            let mut sim = Sim::new(entry, &with(entry, base.clone(), &[&spot])).unwrap();
            sim.run(2.5, |_| {});
            pose(&sim)
        };
        let off: Vec<f64> = stands(0.0).iter().zip(stands(0.06)).map(|(on, beside)| on - beside).collect();
        println!("{} {effect:?}: {off:?} m", entry.id);
        assert!((off[0] - 2e-4).abs() < 6e-6, "{} {effect:?}: {off:?}, by hand 2e-4 m on X", entry.id);
        assert!(off[1..].iter().all(|o| o.abs() < 6e-6), "{} {effect:?}: {off:?}, by hand X alone", entry.id);
    }
}

/// The energy budget of a cycle closes with forces between the carriage and its beam on a machine that is not fixed: a dent, a rail step, a belt's
/// broken cords and an eccentric pulley on the gantry whose frame gives.
#[test]
fn the_energy_budget_closes_on_a_frame_that_gives() {
    let (entry, base) = file("t-gantry.toml");
    let names = [("guide", "dent"), ("guide", "rail_step"), ("belt", "cord_break"), ("pulley", "eccentric")];
    let list: Vec<String> = names.iter().map(|(p, k)| format!(r#"{{ part = "{p}", kind = "{k}" }}"#)).collect();
    let faults = format!("fault = [{}]", list.join(", "));
    let mut sim = Sim::new(entry, &with(entry, base, &["effects.frame_compliance = true", &faults])).unwrap();
    let budget = analyse_cycle_with(&mut sim, true).unwrap().budget.unwrap();
    println!("{} J of {} J, faults {} J", budget.unaccounted(), budget.supply, sim.fault_energy);
    assert!(sim.fault_energy < -1.0, "{} J", sim.fault_energy);
    assert!(budget.unaccounted().abs() < BUDGET_TOLERANCE * budget.supply.abs(), "{} J", budget.unaccounted());
}

/// The Z screw of the portal at the slide, by hand: E A / L of the 12.869 mm root over the length to the fixed bearing at 0.375 m, in series
/// with the nut (1.965e8 N/m), the bearing (3e8) and the coupling (230 N m/rad over (0.01 / 2 pi)^2: 9.08e7). With the slide at 0.2 m,
/// L = 0.175 m and E A = 2.06e11 x 1.3007e-4 = 2.679e7 N: 1 / (6.53e-9 + 5.09e-9 + 3.33e-9 + 1.101e-8) = 3.85e7 N/m. The tool's tip hangs
/// 0.15 m below; taken at the tip, L was 0.325 m and the screw 3.17e7 N/m.
#[test]
fn the_screw_of_a_portal_has_its_stiffness_at_the_slide() {
    let (entry, cfg) = file("portal-c.toml");
    let sim = Sim::new(entry, &cfg).unwrap();
    let machine = sim.machine.as_ref();
    let at = |id: &str| machine.axes().iter().position(|a| a.id == id).unwrap();
    let motor = machine.motors().iter().position(|m| m.id == "mz").unwrap();
    let (z, radius) = (at("z"), 0.01 / TAU);
    // The slide at 0.2 m: the tip's pose that puts the motor 0.2 m of travel from where the slide's zero is.
    let mut tool = pose(&sim);
    let mut angle = vec![0.0; machine.motors().len()];
    machine.inverse(&tool, &mut angle);
    tool[z] += 0.2 - angle[motor] * radius;
    let train = machine.trains(&tool)[motor].unwrap();
    let inertia = sim_components::control::rigid_inertias(machine, &tool)[motor];
    let stiffness = (TAU * train.hz).powi(2) * train.load_share * inertia / radius.powi(2);
    let coupling = 230.0 / radius.powi(2);
    let hand = |length: f64| {
        1.0 / (length / (2.06e11 * 0.25 * TAU * 0.5 * 0.012869f64.powi(2)) + 1.0 / 1.965e8 + 1.0 / 3e8 + 1.0 / coupling)
    };
    println!("{stiffness} N/m at the slide, by hand {}, at the tip {}", hand(0.175), hand(0.325));
    assert!((stiffness / hand(0.175) - 1.0).abs() < 0.01, "{stiffness} N/m, by hand {}", hand(0.175));
}

/// A wrong gearbox stays as it is while something else is set: an unrelated fault of severity 0, put in while the axis moves, leaves the run
/// bit for bit (it was fitted anew at rest, 64 um beside where the carriage was). And an arm's gears and frictions stick where they stuck,
/// which the reconfigure of an unchanged config forgot (1.6 mm on the palletiser within 0.1 s).
#[test]
fn setting_another_fault_leaves_a_wrong_gearbox_and_the_frictions_alone() {
    for (id, own) in [("single-axis", Some("gearbox:wrong_ratio:1")), ("palletiser", None)] {
        let entry = find(id).unwrap();
        let mut cfg = entry.config();
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        sim.run(0.1, |_| {});
        if let Some(own) = own {
            sim.inject(entry, &mut cfg, own).unwrap();
        }
        sim.run(0.1, |_| {});
        let mut other = Sim::new(entry, &cfg).unwrap();
        other.restore(&sim.snapshot()).unwrap();
        other.inject(entry, &mut cfg, "coupling:misaligned:0").unwrap();
        sim.run(0.05, |_| {});
        other.run(0.05, |_| {});
        assert!(sim.state == other.state, "{id}: {:?} against {:?}", pose(&sim), pose(&other));
    }
}

/// A reload that leaves the machine's state alone leaves what it remembers too: the coils of a mover track, warm from 0.3 s of the cycle,
/// stay as warm when a switch that does not act there is flipped (they went back to 0 K).
#[test]
fn a_reload_keeps_what_the_machine_remembers() {
    let entry = find("mover-track").unwrap();
    let cfg = entry.config();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(sim_components::Command::StartCycle).unwrap();
    sim.run(0.3, |_| {});
    let warm = signal(&sim, "track.max_settled_rise");
    let flipped = format!("effects.field_weakening = {}", !cfg.bool("effects.field_weakening").unwrap());
    sim.reconfigure(entry, &with(entry, cfg, &[&flipped])).unwrap();
    assert!(warm > 0.0 && signal(&sim, "track.max_settled_rise") == warm, "{warm} K before");
}

/// A wrong gearbox put on, taken off, put on and taken off again at rest leaves the axis where it stood, and it still goes where it is told.
#[test]
fn a_wrong_gearbox_put_on_and_off_twice_leaves_the_axis_where_it_was() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.run(0.1, |_| {});
    let start = pose(&sim)[0];
    for severity in [1, 0, 1, 0] {
        sim.inject(entry, &mut cfg, &format!("gearbox:wrong_ratio:{severity}")).unwrap();
        sim.run(0.1, |_| {});
        assert!((pose(&sim)[0] - start).abs() < 5e-6, "severity {severity}: {} m", pose(&sim)[0] - start);
    }
    sim.command(sim_components::Command::MoveTo(vec![start + 0.1])).unwrap();
    sim.run(2.5, |_| {});
    assert!((pose(&sim)[0] - start - 0.1).abs() < 5e-5, "{} m", pose(&sim)[0] - start);
}

/// An arm's ratios stand in a list (`arm.gear_ratios`): the wrong gearboxes go on all its geared joints, by hand each motor at 0.8 of
/// the angle for the same pose, and the joint with a coupling (ratio 1, the SCARA's screw) keeps it. One joint's alone is not in the table the arm reads, and is
/// refused instead of left without effect.
#[test]
fn a_wrong_gearbox_reaches_the_ratios_of_an_arm() {
    let entry = find("scara").unwrap();
    let angles = |sim: &Sim| {
        let n = sim.torque.len();
        let (mut a, mut w) = (vec![0.0; n], vec![0.0; n]);
        sim.machine.motor_state(&sim.state, &mut a, &mut w);
        a
    };
    let mut wrong = Sim::new(entry, &with(entry, entry.config(), &[&fault("gearbox", "wrong_ratio")])).unwrap();
    wrong.step();
    let healthy = angles(&Sim::new(entry, &entry.config()).unwrap());
    for (k, (w, h)) in angles(&wrong).iter().zip(&healthy).enumerate() {
        let hand = if k == 2 { 1.0 } else { 0.8 };
        assert!((w - hand * h).abs() < 2e-3 * h.abs().max(1.0), "motor {k}: {w} rad for {h}, by hand {hand} of it");
    }
    let one = with(entry, entry.config(), &[&fault("gearbox.4", "wrong_ratio")]);
    assert_eq!(refusal(entry, &one), "error-fault-no-such-plant");
}

/// A screw's faults are refused where there is none or where it does not drive the axis alone (a platform's legs).
#[test]
fn a_fault_of_a_screw_goes_where_the_screw_is() {
    for (id, kind, key) in [
        ("t-gantry", "support_bearing", "error-fault-needs-value"),
        ("hexapod", "lead_error", "error-fault-needs-value"),
    ] {
        let entry = find(id).unwrap();
        assert_eq!(refusal(entry, &with(entry, entry.config(), &[&fault("screw", kind)])), key, "{id} {kind}");
    }
    let entry = find("wafer-handler").unwrap();
    let sim = Sim::new(entry, &with(entry, entry.config(), &[&fault("screw", "lead_error")])).unwrap();
    let on: Vec<usize> = sim
        .injection
        .elements
        .iter()
        .map(|(_, e)| match e {
            sim_components::disturb::Element::Spot { axis, .. } => *axis,
            other => panic!("{other:?}"),
        })
        .collect();
    let lift = sim.machine.axes().iter().position(|a| a.id == "z").unwrap();
    assert_eq!(on, [lift], "the lift's screw is not the arm's reach");
}

/// A ripple faster than two base steps a period is refused, by hand: a mesh of 200 teeth, 200 x 0.8 = 160 per revolution, at the drive's top speed
/// w is 160 w / 2 pi Hz, against 1 / (2 dt) = 8 kHz. Taken, it would show as a slow ripple that no part of the machine makes.
#[test]
fn a_ripple_the_base_step_cannot_resolve_is_refused() {
    let entry = find("single-axis").unwrap();
    let base = entry.config();
    let top = Sim::new(entry, &base).unwrap().control.drive_params_of(0).max_speed;
    let most = 0.5 / base.f64("sim.dt_s").unwrap();
    let hz = |teeth: f64| 0.8 * teeth * top / TAU;
    let mesh = |teeth: f64| {
        let teeth = format!("fault_law.gear_sun_teeth = {teeth:?}");
        with(entry, base.clone(), &[&teeth, &fault("gearbox", "pitting")])
    };
    let (slow, fast) = ((0.95 * most / hz(1.0)).floor(), (1.05 * most / hz(1.0)).ceil());
    println!("{slow} teeth: {} Hz, {fast}: {} Hz, of {most} Hz", hz(slow), hz(fast));
    assert!(Sim::new(entry, &mesh(slow)).is_ok());
    assert_eq!(refusal(entry, &mesh(fast)), "error-fault-too-fast");
}

/// The sizes of the kinds no test above has, each by hand.
///
/// - A screw's preload twice as high adds its drag once more (THK): K P l / (2 pi), K = 0.05 / sqrt(tan beta), tan beta = l / (pi d). The motor
///   turning steadily pays that much more, through the screw's efficiency of 0.9.
/// - One seized block of four makes a guide of 15 N Coulomb friction (3 + 40) / 4 = 10.75 times as heavy: 9.75 x 15 N x 4 mm/rad / the
///   gearbox's efficiency more at the motor.
#[test]
fn a_tight_nut_and_a_seized_block_cost_their_torque() {
    let steady = |entry: &'static MachineEntry, base: &Config, speed: f64, edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
        sim.set_drive_mode(0, DriveMode::Velocity(speed)).unwrap();
        sim.run(0.4, |_| {});
        let (mut sum, mut n) = (0.0, 0);
        sim.run(0.2, |s| (sum, n) = (sum + s.torque[0], n + 1));
        sum / n as f64
    };
    let screw = find("screw-axis").unwrap();
    let base = screw.config();
    let of = |key: &str| base.f64(key).unwrap();
    let tan_beta = of("screw.lead_m") / (0.5 * TAU * of("screw.nominal_diameter_m"));
    let hand = 0.05 / tan_beta.sqrt() * of("screw.preload_n") * of("screw.lead_m") / TAU / of("screw.efficiency");
    let more = steady(screw, &base, 60.0, &[&fault("screw", "preload_high")]) - steady(screw, &base, 60.0, &[]);
    println!("preload: {more} N m more, by hand {hand}");
    assert!((more / hand - 1.0).abs() < 0.01, "{more} N m more, by hand {hand}");

    let (axis, base) = single(&["effects.guide_friction = true"]);
    let hand = 9.75 * base.f64("friction_x.coulomb_n").unwrap() * M_PER_RAD;
    let more = steady(axis, &base, 60.0, &[&fault("guide", "block_seized")]) - steady(axis, &base, 60.0, &[]);
    println!("seized block: {more} N m more, by hand {hand}");
    assert!((more / hand - 1.0).abs() < 0.05, "{more} N m more, by hand {hand}");
}

/// A web whose dancer has lost its air runs at 0.3 of its tension: 100 N set, 30 N left, in the span at rest.
#[test]
fn a_slack_web_has_the_tension_that_is_left() {
    let entry = find("winder").unwrap();
    let tension = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, entry.config(), edits)).unwrap();
        sim.run(1.0, |_| {});
        let id = sim.signal_infos().iter().map(|s| s.id.to_string()).find(|i| i.ends_with("tension")).unwrap();
        signal(&sim, &id)
    };
    let (sound, slack) = (tension(&[]), tension(&[&fault("web", "slack")]));
    println!("{sound} N, slack {slack} N");
    assert!((slack / sound - 0.3).abs() < 0.01, "{slack} N of {sound} N, by hand 0.3");
}

/// A cylinder at rest at the end of its stroke: its full chamber stands at the ambient air's pressure and the supply's 6 bar, with the pressure low at
/// 0.6 of them. And with the seal of its cushion gone the piston runs into its end cover nearly as if it had none; a sound cushion takes
/// most of its speed.
#[test]
fn a_cylinder_has_the_pressure_and_the_cushion_that_are_left() {
    let (entry, base) = file("pneumatic-axis.toml");
    let ambient = base.f64("cylinder_z.ambient_pressure_pa").unwrap();
    for (edits, share) in [(vec![], 1.0), (vec![fault("cylinder", "supply_low")], 0.6)] {
        let edits: Vec<&str> = edits.iter().map(String::as_str).collect();
        let mut sim = Sim::new(entry, &with(entry, base.clone(), &edits)).unwrap();
        sim.run(1.0, |_| {});
        let full = signal(&sim, "cylinder.z.pressure_cap").max(signal(&sim, "cylinder.z.pressure_rod"));
        let hand = ambient + share * 6e5;
        println!("{full} Pa, by hand {hand}");
        assert!((full / hand - 1.0).abs() < 0.01, "{full} Pa, by hand {hand}");
    }
    // The first stroke of the cycle, to its end.
    let hits = |edits: &[&str]| {
        let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        let mut hit = 0.0;
        while hit == 0.0 && sim.time() < 3.0 {
            sim.run(0.02, |_| {});
            hit = signal(&sim, "cylinder.z.end_speed");
        }
        println!("{hit} m/s at {} s", sim.time());
        hit
    };
    let (sound, failed) = (hits(&[]), hits(&[&fault("cylinder", "cushion_failed")]));
    let bare = hits(&["effects.cylinder_cushion = false"]);
    assert!(failed > 0.7 * bare && failed > 2.0 * sound, "{failed} m/s of {bare} and {sound}");
}

/// The rack's errors, at rest and by hand: over a broken tooth the carriage stands 0.3 mm off, beyond a joint 0.1 mm, and a pitch that wanders
/// with the 0.5 m of a segment has it 0.05 mm sin(2 pi x / 0.5) off, at an eighth of a period 0.0354 mm.
#[test]
fn a_rack_puts_the_carriage_off_by_its_error() {
    let entry = find("rack-axis").unwrap();
    let base = with(
        entry,
        sim_core::testkit::by_hand(entry.config()),
        &["effects.joint_friction = false", "effects.gearbox_efficiency = false", "effects.gearbox_backlash = false"],
    );
    let start = pose(&Sim::new(entry, &base).unwrap())[0];
    let off = |kind: &str, by: f64| {
        let reached = |edits: &[&str]| {
            let mut sim = Sim::new(entry, &with(entry, base.clone(), edits)).unwrap();
            sim.run(1.5, |_| {});
            pose(&sim)[0]
        };
        let at = start - by;
        let one = format!(r#"fault = [{{ part = "rack", kind = "{kind}", position_m = {at:?} }}]"#);
        reached(&[&one]) - reached(&[])
    };
    for (kind, by, hand) in
        [("broken_tooth", 0.0, 3e-4), ("segment_joint", 0.05, 1e-4), ("pitch_error", 0.0625, 0.5f64.sqrt() * 5e-5)]
    {
        let got = off(kind, by);
        println!("{kind}: {got} m, by hand {hand}");
        assert!((got - hand).abs() < 0.03 * hand, "{kind}: {got} m, by hand {hand}");
    }
}

/// A roll out of round turns with the gearbox's output: once in 7 turns of the winder's motor, a tenth of its peak torque; an eccentric
/// idler of 12 mm at the gantry's pulley of 19.8944 mm (25 teeth) behind 5 : 1 comes 19.8944 / 12 / 5 = 0.3316 times.
#[test]
fn a_roll_and_an_idler_come_as_often_as_they_turn() {
    use sim_components::disturb::Element;
    for (id, part, kind, hand) in
        [("winder", "roll", "out_of_round", 1.0 / 7.0), ("t-gantry", "idler", "eccentric", 0.0198944 / 0.012 / 5.0)]
    {
        let entry = find(id).unwrap();
        let sim = Sim::new(entry, &with(entry, entry.config(), &[&fault(part, kind)])).unwrap();
        assert_eq!(sim.injection.elements.len(), 2, "{id}: one on each motor");
        for (_, e) in &sim.injection.elements {
            let &Element::Turn { order, full, of_peak: true, .. } = e else { panic!("{e:?}") };
            assert!((order - hand).abs() < 1e-9 && (full - 0.1).abs() < 1e-12, "{id}: {order}, {full}");
        }
    }
}

/// Where a fault shows neither a pattern nor a place the diagnosis says so. By hand: a pitted tooth of the delta's gearbox comes 18 x 0.95 = 17.1
/// times per revolution, but in this cycle its arms turn 1.1 to 1.9 revolutions back and forth and never keep a speed, so no stretch of X is right (it named one); a friction is a level,
/// and a fault no drive can read is too small. What it does name is right: the same tooth on the single axis, 14.4, and a broken one 2.4.
#[test]
fn the_diagnosis_names_no_place_it_is_not_sure_of() {
    use sim_components::diagnose::{Expected, Place, diagnose};
    let look = |id: &str, fault: &str| {
        let entry = find(id).unwrap();
        diagnose(entry, &with(entry, entry.config(), &[fault])).unwrap().place
    };
    assert_eq!(look("single-axis", &fault("friction", "lubrication_loss")), Place::Everywhere);
    assert_eq!(look("single-axis", &fault("belt", "over_tension")), Place::TooSmall);
    assert_eq!(look("single-axis", &fault("belt", "hardening")), Place::Unclear);
    // (Each of these was given a stretch at the start of the travel, where the motion speeds up.)
    for (part, kind) in [("motor.m", "encoder_offset"), ("gearbox", "tooth_skip"), ("belt", "tooth_long")] {
        let place = look("single-axis", &fault(part, kind));
        assert!(!matches!(place, Place::Along { .. } | Place::Turning { .. }), "{part}/{kind}: {place:?}");
    }
    // (These two have most of the difference in one stretch, but at the end of the travel, where the axis turns round.)
    for (part, kind) in [("gearbox", "stiffness_loss"), ("screw", "nut_wear")] {
        assert_eq!(look("screw-axis", &fault(part, kind)), Place::Unclear, "{part}/{kind}");
    }
    for (kind, hand) in [("pitting", 14.4), ("broken_tooth", 2.4)] {
        let Place::Turning { motor: 0, order, .. } = look("single-axis", &fault("gearbox", kind)) else {
            panic!("{kind}")
        };
        assert!((order - hand).abs() < 0.02, "{kind}: {order} per revolution, by hand {hand}");
    }
    // On a portal whose head turns while X travels, the dent is in the axis whose motor feels it and not in the turn.
    let (portal, cfg) = file("portal-c.toml");
    let dent = diagnose(portal, &with(portal, cfg, &[&fault("guide.x", "dent")])).unwrap();
    let Place::Along { axis: 0, from, to, .. } = dent.place else { panic!("{:?}", dent.place) };
    let [Expected::Along { axis: 0, at }] = dent.expected[..] else { panic!("{:?}", dent.expected) };
    assert!((from..=to).contains(&at), "{from} to {to} m, the dent at {at}");
    // A broken rod moves the platform along Y, where the healthy one stands to 1e-14 m: that is all of the signal, not 5e13 % of it.
    let entry = find("delta-d3").unwrap();
    let broken = diagnose(entry, &with(entry, entry.config(), &[&fault("rod.1", "rod_break")])).unwrap();
    assert!(broken.place == Place::Unclear && broken.findings.iter().all(|f| f.share < 1e3), "{:?}", broken.findings);
    let delta = look("delta-d3", &fault("gearbox", "pitting"));
    let right = matches!(delta, Place::Turning { order, .. } if (order - 17.1).abs() < 0.2);
    assert!(right || delta == Place::Unclear, "{delta:?}");
}
