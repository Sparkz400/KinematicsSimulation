//! What comes loose in a drive train, at a belt's clamp and under a web (`inject::LOOSE_KINDS`, `mech::Gearbox::loose`,
//! `Belt::pay_out`, the winder's `grip`), against hand calculations: the force a slipping connection passes gives the
//! carriage's acceleration, a play its lost motion at a reversal, and the energy the friction takes is the budget's row
//! `fault`.

use sim_components::{Command, Sim};
use sim_core::{Config, ConfigError, MachineEntry};

/// A registered machine, or the shipped machine file of that name.
fn find(id: &str) -> Option<&'static MachineEntry> {
    let file = || std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../machines/{id}.toml"));
    sim_machines::find(id).or_else(|| sim_machines::load_file(&file()).ok())
}

fn with(id: &str, texts: &[&str]) -> Config {
    let entry = find(id).unwrap();
    let mut cfg = entry.config();
    for text in texts {
        sim_components::set_config_text(entry, &mut cfg, text).unwrap();
    }
    cfg
}

fn fault(part: &str, kind: &str, severity: f64) -> String {
    format!(r#"fault = [{{ part = "{part}", kind = "{kind}", severity = {severity:?} }}]"#)
}

fn sim(id: &str, texts: &[&str]) -> Sim {
    Sim::new(find(id).unwrap(), &with(id, texts)).unwrap()
}

fn tool(sim: &Sim) -> (Vec<f64>, Vec<f64>) {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    (pos, vel)
}

fn slipped(sim: &Sim) -> Vec<f64> {
    sim.machine.loose().iter().map(|(_, l)| l.slipped).collect()
}

/// The single axis with nothing in its drive that takes a force but the masses: no friction, no efficiency, no ripple.
const BARE: [&str; 6] = [
    "axis.x.max_velocity_m_s = 1.5",
    "effects.guide_friction = false",
    "effects.gearbox_efficiency = false",
    "effects.tooth_meshing = false",
    "effects.belt_mass = false",
    "effects.drive_monitoring = false",
];

/// The mean acceleration of the axis from 110 to 140 ms into a move, where it asks for its 10 m/s^2 (there after 0.1 s of
/// jerk, up to 1.5 m/s after 0.15 s).
fn acceleration(sim: &mut Sim) -> f64 {
    sim.command(Command::MoveTo(vec![0.9])).unwrap();
    sim.run(0.11, |_| {});
    let v0 = tool(sim).1[0];
    sim.run(0.03, |_| {});
    (tool(sim).1[0] - v0) / 0.03
}

/// By hand: the shipped law 0.05 of the motor's peak torque 0.40 N m/A x 9.5 A = 3.8 N m is 0.19 N m at the motor, through
/// i = 5 and r = 0.02 m 47.5 N at the belt. It moves the carriage and its payload of 6 kg and the pulley, 1e-4 / 0.02^2 =
/// 0.25 kg: 7.60 m/s^2, under the 10 m/s^2 the move asks for, so the hub turns on the shaft and the axis stays behind.
#[test]
fn a_loose_pulley_gives_the_carriage_what_its_hub_holds() {
    let limited = 47.5 / (6.0 + 0.25);
    let healthy = acceleration(&mut sim("single-axis", &BARE));
    assert!(healthy > 9.5, "{healthy} m/s^2: the move does not ask for its 10");
    for (part, kind) in [("pulley", "slip"), ("pulley.m", "slip"), ("coupling", "slip")] {
        let loose = fault(part, kind, 1.0);
        let mut slipping = sim("single-axis", &[&BARE[..], &[&loose]].concat());
        let a = acceleration(&mut slipping);
        assert!((a / limited - 1.0).abs() < 0.01, "{part}: {a} m/s^2, by hand {limited}");
        assert!(slipped(&slipping)[0] > 0.0);
    }
}

/// By hand: a clamp that holds a tenth of the 300 N pretension lets the belt out at rest until both sections pull 30 N, then
/// on the pulling side until the other hangs slack: 30 N on the carriage and its payload of 6 kg, 5 m/s^2, whatever the
/// pulley does.
#[test]
fn a_loose_belt_clamp_pulls_the_carriage_with_what_it_holds() {
    let loose = fault("clamp", "slip", 1.0);
    let texts = [&BARE[..], &["fault_law.belt_clamp_share_at_full = 0.1", &loose]].concat();
    let mut slipping = sim("single-axis", &texts);
    let a = acceleration(&mut slipping);
    assert!((a / 5.0 - 1.0).abs() < 0.01, "{a} m/s^2, by hand 5");
    let paid = slipped(&slipping);
    assert!(paid[0] == 0.0 && paid[1] > 0.0 && paid[2] > 0.0, "{paid:?}");
}

/// Where the carriage is against where the rigid kinematics put it for its motor, m, in the steady run of a slow move there
/// and of the same move back: the guide's friction holds the flanks on one side, then on the other.
fn lost_motion(id: &str, texts: &[&str]) -> f64 {
    let mut sim = sim(id, texts);
    let start = tool(&sim).0;
    let mut lag = |target: f64| {
        sim.command(Command::MoveTo(vec![target])).unwrap();
        sim.run(0.5, |_| {});
        let (mut angle, mut speed, mut rigid) = ([0.0], [0.0], [0.0]);
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        sim.machine.forward(&angle, &mut rigid);
        assert!(speed[0].abs() > 0.0, "{id}: the move is over");
        let lag = tool(&sim).0[0] - rigid[0];
        sim.run(2.5, |_| {});
        lag
    };
    let there = lag(start[0] + 0.1);
    let back = lag(start[0]);
    back - there
}

/// By hand: a play is lost at a reversal in full. A bore worn by 0.01 rad on a pulley of 20 mm is 0.2 mm at the belt, a nut
/// loose by 0.2 mm and a bearing with 0.1 mm of axial play are just that on the screw's carriage, more than the healthy
/// drive's own lost motion.
#[test]
fn a_play_is_lost_motion_at_a_reversal() {
    let slow = "axis.x.max_velocity_m_s = 0.05";
    for (id, part, kind, by_hand) in [
        ("single-axis", "pulley", "bore_wear", 0.02 * 0.01),
        ("screw-axis", "screw", "nut_loose", 2e-4),
        ("screw-axis", "screw", "bearing_play", 1e-4),
    ] {
        let healthy = lost_motion(id, &[slow]);
        let play = lost_motion(id, &[slow, &fault(part, kind, 1.0)]) - healthy;
        assert!((play / by_hand - 1.0).abs() < 0.01, "{id} {kind}: {play} m, by hand {by_hand} m ({healthy} healthy)");
    }
}

/// By hand: a clearance c in the elbows is c over the upper arm's length of play at the drive, half of it either way, and at
/// half the severity half of that.
#[test]
fn a_pins_clearance_is_a_play_over_its_lever() {
    for id in ["parallel-scara", "delta-d2", "delta-d3", "delta-h4", "delta-d4"] {
        let texts = fault("joint", "pin_wear", 0.5);
        let mut worn = sim(id, &[&texts]);
        worn.step();
        let arm = with(id, &[]).f64("geometry.upper_arm_m").unwrap();
        let plays: Vec<f64> = worn.machine.loose().iter().map(|(_, l)| l.half_play).filter(|p| *p > 0.0).collect();
        assert!(!plays.is_empty(), "{id}");
        assert!(plays.iter().all(|p| (p * 2.0 * arm / 1e-4 - 1.0).abs() < 1e-12), "{id}: {plays:?} over {arm} m");
    }
}

/// By hand: with a friction of 0.01 round half the dancer's roller the tighter span pulls at most k = exp(0.01 pi) = 1.032 times
/// the other; the dancer sets their sum, 200 N, so the looser one has 200 / (1 + k) = 98.4 N and the web gives the roller 3.1 N,
/// against the 5 N its inertia of 2e-3 kg m^2 at 40 mm takes at the line's 4 m/s^2 and the bearing's 0.5 N: the roller speeds up
/// by 0.04^2 / 2e-3 times what is left and stays behind the web. (The dancer's own friction, 3 N, is the tolerance.)
#[test]
fn a_web_that_floats_leaves_the_roller_behind() {
    let texts = ["effects.web_damping = false", &fault("web", "slip", 1.0)];
    let mut slipping = sim("winder", &texts);
    slipping.command(Command::MoveTo(vec![5.9])).unwrap();
    slipping.run(0.2, |_| {});
    let before = slipping.state[6];
    slipping.run(0.05, |_| {});
    let rim = 0.04 * (slipping.state[6] - before) / 0.05;
    let k = (0.01 * std::f64::consts::PI).exp();
    let pull = 200.0 / (1.0 + k) * (k - 1.0);
    let by_hand = 0.04 * 0.04 / 2e-3 * (pull - (0.02 + 1e-4 * before) / 0.04);
    assert!((rim / by_hand - 1.0).abs() < 0.03, "{rim} m/s^2, by hand {by_hand}");
    assert!(slipped(&slipping)[0] != 0.0);
}

/// The energy budget closes with something loose, a move there on each kind of machine, and what slipped shows in its row
/// `fault`. The clamps hold a tenth of the pretension here: one that holds all of it lets belt out on the first pass and has
/// none to let out on the measured one.
fn closes(id: &str, part: &str, kind: &str, severity: f64) {
    let mut sim = sim(id, &["fault_law.belt_clamp_share_at_full = 0.1", &fault(part, kind, severity)]);
    let mut target = sim.control.set_pos.clone();
    target[0] += if id == "winder" { 3.0 } else { 0.1 };
    let points = sim.plan_path(&[sim_components::path::Piece::Line(target)], false).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    let budget = load.budget.unwrap();
    let row = budget.rows.iter().find(|r| r.id == "fault").map(|r| r.energy).unwrap();
    println!("{id} {part}/{kind}: fault {row} J, {} J of {} open", budget.unaccounted(), budget.supply);
    let open = budget.unaccounted().abs() / budget.supply.abs();
    assert!(open < sim_components::analysis::BUDGET_TOLERANCE, "{id} {part}/{kind}: {open}");
    let slides = !matches!(kind, "bore_wear" | "nut_loose" | "bearing_play" | "pin_wear");
    assert!(row > 0.0 || !slides, "{id} {part}/{kind}: {row} J");
}

#[test]
fn the_energy_budget_closes_with_a_loose_drive_train() {
    closes("single-axis", "pulley", "slip", 1.0);
    closes("single-axis", "pulley", "bore_wear", 1.0);
    closes("t-gantry", "pulley.a", "slip", 1.0);
    closes("rack-axis", "pinion", "slip", 1.0);
    closes("screw-axis", "coupling", "slip", 1.0);
    closes("screw-axis", "screw", "nut_loose", 1.0);
}

#[test]
fn the_energy_budget_closes_with_stripped_teeth_and_worn_pins() {
    closes("rotary-table", "gearbox", "teeth_stripped", 1.0);
    closes("parallel-scara", "joint", "pin_wear", 1.0);
    // Half: with nothing to hold the arms the budget is open by 0.02 J before they fall, as it is with `drive.1` sheared.
    closes("delta-d3", "gearbox", "teeth_stripped", 0.5);
}

#[test]
fn the_energy_budget_closes_with_a_loose_clamp_and_a_floating_web() {
    closes("single-axis", "clamp", "slip", 1.0);
    closes("corexy", "clamp", "slip", 1.0);
    closes("winder", "web", "slip", 1.0);
}

/// What has slipped stays slipped: a restored snapshot runs on bit for bit, and a config that tightens the hub again leaves the
/// carriage where it stands.
#[test]
fn what_slipped_outlives_a_snapshot_and_a_reconfigure() {
    let loose = fault("pulley", "slip", 1.0);
    let cfg = with("single-axis", &[&loose]);
    let entry = find("single-axis").unwrap();
    let mut first = Sim::new(entry, &cfg).unwrap();
    first.command(Command::MoveTo(vec![0.9])).unwrap();
    first.run(0.2, |_| {});
    let snapshot = first.snapshot();
    let slip = slipped(&first)[0];
    assert!(slip != 0.0);
    let mut second = Sim::new(entry, &cfg).unwrap();
    second.restore(&snapshot).unwrap();
    first.run(0.1, |_| {});
    second.run(0.1, |_| {});
    assert_eq!((&first.state, slipped(&first)), (&second.state, slipped(&second)));
    assert!(first.fault_energy == second.fault_energy && first.fault_energy < 0.0);

    let before = tool(&first).0[0];
    let kept = slipped(&first)[0];
    first.reconfigure(entry, &with("single-axis", &[])).unwrap();
    assert_eq!(slipped(&first)[0], kept);
    first.step();
    assert!((tool(&first).0[0] - before).abs() < 2e-4, "the carriage jumped");
}

/// A rigid model winds nothing up to a limit: it refuses with the switch it needs, and a machine without such a part says so.
#[test]
fn a_rigid_model_and_a_machine_without_the_part_refuse() {
    let refusal = |id: &str, texts: &[&str]| match Sim::new(find(id).unwrap(), &with(id, texts)).map(drop) {
        Err(ConfigError::Part(key, detail)) => (key, detail),
        other => panic!("{id}: {other:?}"),
    };
    for (id, part, kind, switch) in [
        ("single-axis", "pulley", "slip", "belt_stretch"),
        ("single-axis", "clamp", "slip", "belt_stretch"),
        ("rack-axis", "pinion", "slip", "joint_elasticity"),
        ("winder", "web", "slip", "web_stretch"),
        ("corexy", "pulley", "bore_wear", "belt_stretch"),
    ] {
        let off = format!("effects.{switch} = false");
        let refused = refusal(id, &[&off, &fault(part, kind, 1.0)]);
        assert_eq!(refused, ("error-fault-needs-effect", format!("effects.{switch}")), "{id}");
    }
    for (id, part, kind) in [("single-axis", "web", "slip"), ("rotary-table", "pinion", "slip")] {
        assert_eq!(refusal(id, &[&fault(part, kind, 1.0)]).0, "error-fault-not-modelled", "{id}");
    }
}
