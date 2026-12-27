//! What comes loose in a drive train, at a belt's clamp and under a web (`inject::LOOSE_KINDS`, `mech::Gearbox::loose`,
//! `Belt::pay_out`, the winder's `grip`), against hand calculations: the force a slipping connection passes gives the
//! carriage's acceleration, a play its lost motion at a reversal, and the energy the friction takes is the budget's row
//! `fault`.

mod hand;

use sim_components::{Command, Sim};
use sim_core::{Config, ConfigError, MachineEntry};

/// A registered machine, or the shipped machine file of that name.
fn find(id: &str) -> Option<&'static MachineEntry> {
    let file = || std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../machines/{id}.toml"));
    sim_machines::find(id).or_else(|| sim_machines::load_file(&file()).ok())
}

fn with(id: &str, texts: &[&str]) -> Config {
    let entry = find(id).unwrap();
    let mut cfg = hand::config(entry);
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
/// The web's damping changes none of it: a web that slides at a steady rate is not strained further. (Taken from the strain
/// rate of a web that sticks, it pulled the spans 24 N apart where the friction holds 3 N.)
#[test]
fn a_web_that_floats_leaves_the_roller_behind() {
    web_that_floats("effects.web_damping = false");
    web_that_floats("effects.web_damping = true");
}

fn web_that_floats(damping: &str) {
    // Severity 0.5 of the law's 0.005.
    let mut slipping = sim("winder", &[damping, &fault("web", "slip", 0.5)]);
    slipping.command(Command::MoveTo(vec![5.9])).unwrap();
    slipping.run(0.2, |_| {});
    let before = slipping.state[6];
    slipping.run(0.05, |_| {});
    let rim = 0.04 * (slipping.state[6] - before) / 0.05;
    let k = (0.01 * std::f64::consts::PI).exp();
    let pull = 200.0 / (1.0 + k) * (k - 1.0);
    let by_hand = 0.04 * 0.04 / 2e-3 * (pull - (0.02 + 1e-4 * before) / 0.04);
    assert!((rim / by_hand - 1.0).abs() < 0.03, "{damping}: {rim} m/s^2, by hand {by_hand}");
    assert!(slipped(&slipping)[0] != 0.0);
    slipping.run(0.15, |_| {});
    let mut row = Vec::new();
    slipping.machine.signals(&slipping.state, &slipping.machine_torque(), &mut row);
    let infos = slipping.machine.signal_infos();
    let [t1, t2] =
        ["web.span.1.tension", "web.span.2.tension"].map(|id| row[infos.iter().position(|i| i.id == id).unwrap()]);
    assert!((t2 / t1 / k - 1.0).abs() < 1e-3, "{damping}: {t2} N against {t1} N, by hand {k} times");
}

/// By hand: a vertical ball screw (25 kg, the brake on, nothing else that takes energy) whose coupling comes loose over 0.2 s,
/// down to 0.03 x 15 N m x 2 pi / 0.02 m = 141.4 N, holds its 245.2 N until the limit falls under them, then falls, in the
/// end by g - 141.4 / 25 = 4.15 m/s^2, and the coupling takes the energy that is not in the fall: m g d - m v^2 / 2. (Booked by
/// what the springs would have wound up to within each step, it was 30 % too much.)
#[test]
fn a_load_slides_down_as_its_coupling_comes_loose() {
    let ramp = r#"fault = [{ part = "coupling", kind = "slip", severity = 1.0, start_s = 0.02, ramp_s = 0.2 }]"#;
    let texts = [
        "slide.incline_deg = 90.0",
        "start.pose = [0.7]",
        "fault_law.clamp_torque_share_at_full = 0.03",
        "effects.joint_friction = false",
        "effects.motor_friction = false",
        "effects.gearbox_efficiency = false",
        ramp,
    ];
    let (g, limit) = (9.80665, 0.03 * 15.0 * std::f64::consts::TAU / 0.02);
    let mut lift = sim("screw-axis", &texts);
    lift.command(Command::Disable).unwrap();
    let from = tool(&lift).0[0];
    lift.run(0.11, |_| {});
    assert!((tool(&lift).0[0] - from).abs() < 1e-5, "it slid under a limit of over 260 N");
    lift.run(0.12, |_| {});
    let v = tool(&lift).1[0];
    lift.run(0.05, |_| {});
    let (pos, vel) = tool(&lift);
    let a = (vel[0] - v) / 0.05;
    assert!((a / (limit / 25.0 - g) - 1.0).abs() < 1e-3, "{a} m/s^2, by hand {}", limit / 25.0 - g);
    let by_hand = 25.0 * (g * (from - pos[0]) - 0.5 * vel[0] * vel[0]);
    assert!((-lift.fault_energy / by_hand - 1.0).abs() < 1e-3, "{} J, by hand {by_hand}", lift.fault_energy);
}

/// Half the severity of the shipped laws is enough to be seen in the shipped cycle: a clamp that holds the belt's pretension and
/// no more, a web at 0.01 on its roller.
#[test]
fn a_loose_clamp_and_a_floating_web_slip_at_half_severity() {
    for (id, part) in [("single-axis", "clamp"), ("winder", "web")] {
        let mut sim = sim(id, &[&fault(part, "slip", 0.5)]);
        sim.command(Command::StartCycle).unwrap();
        sim.run(1.0, |_| {});
        let most = slipped(&sim).iter().fold(0.0f64, |m, s| m.max(s.abs()));
        assert!(most > 1e-5, "{id} {part}: {most} m slipped");
    }
}

/// A fault injected or cleared in the run books what it does to the machine's stored energy, as one that begins there by
/// itself: a worn bore made good while the drive hangs in its play winds the belt up.
#[test]
fn an_injected_fault_books_the_energy_it_changes() {
    let entry = find("single-axis").unwrap();
    let mut cfg = with("single-axis", &[]);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let mut most = 0.0f64;
    for severity in [1.0, 0.0, 1.0, 0.0] {
        let (energy, booked) = (sim.machine.energy(&sim.state), sim.fault_energy);
        sim.inject(entry, &mut cfg, &format!("pulley:bore_wear:{severity}")).unwrap();
        let change = sim.machine.energy(&sim.state) - energy;
        assert!((sim.fault_energy - booked - change).abs() < 1e-9, "{change} J, {} booked", sim.fault_energy - booked);
        most = most.max(change.abs());
        sim.run(0.05, |_| {});
    }
    assert!(most > 1e-3, "{most} J");
}

/// By hand: a clamp that is let go at rest from the belt's 300 N to 150 N takes what the two sections' energy falls by, the
/// mean 225 N times the way (not 150 N times it), injected into the run as well as begun in it.
#[test]
fn a_clamp_loosened_at_rest_takes_the_belts_energy() {
    let entry = find("single-axis").unwrap();
    let mut cfg = with("single-axis", &[]);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.run(0.01, |_| {});
    let booked = sim.fault_energy;
    sim.inject(entry, &mut cfg, "clamp:slip:1.0").unwrap();
    sim.run(sim.dt * 1.01, |_| {});
    let paid: f64 = slipped(&sim).iter().sum();
    let heat = booked - sim.fault_energy;
    assert!(paid > 1e-5 && (heat / (225.0 * paid) - 1.0).abs() < 0.01, "{heat} J over {paid} m");
}

/// The energy budget closes with something loose, a move there on each kind of machine, and what slipped shows in its row
/// `fault`. The clamps hold a tenth of the pretension here: one that holds all of it lets belt out on the first pass and has
/// none to let out on the measured one.
fn closes(id: &str, part: &str, kind: &str, severity: f64) {
    let mut sim = sim(id, &["fault_law.belt_clamp_share_at_full = 0.1", &fault(part, kind, severity)]);
    let mut target = sim.control.set_pos.clone();
    target[0] += match id {
        "winder" => 3.0,
        "hexapod-rotary" => 0.05,
        _ => 0.1,
    };
    let points = sim.plan_path(&[sim_components::path::Piece::Line(target)], false).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    let budget = load.budget.unwrap();
    let row = budget.rows.iter().find(|r| r.id == "fault").map(|r| r.energy).unwrap();
    println!("{id} {part}/{kind}: fault {row} J, {} J of {} open", budget.unaccounted(), budget.supply);
    // Of what the move turned over: a load that falls gives more than the drives do.
    let most = budget.rows.iter().map(|r| r.energy.abs()).fold(budget.supply.abs(), f64::max);
    let open = budget.unaccounted().abs() / most;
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

/// The toggle press with a loose coupling and nothing to press: the crank overruns and falls onto its end stop. The stop's
/// damper (100 N m s/rad) takes hold in the middle of a step, so its power taken at the step's end missed up to a step of
/// it: with half a step of 62.5 us at 15 rad/s, 0.5 * 62.5e-6 s * 100 * 15^2 W = 0.7 J a hit at most. 0.24, 0.04 and 0.20 J
/// of 32 J were open at these severities, 0.7 % and more by where in a step the hit fell; the losses summed over the
/// sub-steps the step is cut into there (64 to a step) leave less than a hundredth.
#[test]
fn the_energy_budget_closes_where_a_press_falls_onto_its_end_stop() {
    for severity in [0.9, 0.95, 1.0] {
        let mut sim = sim("toggle-press", &["effects.process_force = false", &fault("coupling", "slip", severity)]);
        let budget = sim_components::analysis::analyse_cycle(&mut sim).unwrap().budget.unwrap();
        let stops = budget.rows.iter().find(|r| r.id == "power.hard_stops").unwrap().energy;
        println!("{severity}: {} J open, {stops} J in the stops, of {} J", budget.unaccounted(), budget.supply);
        assert!(stops > 0.5, "{stops} J: the crank met no stop");
        assert!(budget.unaccounted().abs() < 3e-4 * budget.supply, "{} J", budget.unaccounted());
    }
}

#[test]
fn the_energy_budget_closes_with_stripped_teeth_and_worn_pins() {
    closes("rotary-table", "gearbox", "teeth_stripped", 1.0);
    closes("parallel-scara", "joint", "pin_wear", 1.0);
    closes("delta-d3", "gearbox", "teeth_stripped", 0.5);
    // Here the teeth hold less than the gearboxes' own hysteresis, which then holds no more than they do.
    closes("delta-d3", "gearbox", "teeth_stripped", 1.0);
    // Its platform falls 0.24 m onto the cranks' stops, whose dampers take 71 J in a few milliseconds: their power jumps
    // where a crank meets its stop, and summed at the steps' ends the budget missed 0.5 J of the 276 J it falls by
    // (`Sim::step_losses`: 6 mJ, one sub-step's of the first contact).
    closes("hexapod-rotary", "coupling", "slip", 1.0);
    closes("hexapod-rotary", "gearbox", "teeth_stripped", 1.0);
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
