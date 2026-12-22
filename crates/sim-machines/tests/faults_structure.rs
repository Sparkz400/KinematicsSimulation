//! Structural failures against hand calculations: links bent, cracked and broken, a parallelogram's rod snapped. What each does
//! is told where it is modelled (`machine_joint_kit::arm::failures`).

use sim_components::analysis::{BUDGET_TOLERANCE, EnergyBudget, analyse_trajectory};
use sim_components::fallen::FALLEN_PART;
use sim_components::path::Piece;
use sim_components::{Sim, set_config_text};
use sim_core::{Config, ConfigError, Scene};
use sim_machines::find;

const G: f64 = 9.80665;

fn config(id: &str, edits: &[&str], faults: &str) -> Config {
    let entry = find(id).unwrap();
    // The SCARA in tool space, where its flange's pose is the machine's.
    let mut cfg = match id {
        "scara" => sim_components::load_config(entry, machine_joint_kit::SCARA_TOOL_CONFIG).unwrap(),
        _ => entry.config(),
    };
    for e in edits {
        set_config_text(entry, &mut cfg, e).unwrap();
    }
    set_config_text(entry, &mut cfg, &format!("fault = [{faults}]")).unwrap();
    cfg
}

fn sim(id: &str, edits: &[&str], faults: &str) -> Sim {
    Sim::new(find(id).unwrap(), &config(id, edits, faults)).unwrap()
}

fn fault(part: &str, kind: &str, severity: f64, start_s: f64) -> String {
    format!(r#"{{ part = "{part}", kind = "{kind}", severity = {severity:?}, start_s = {start_s:?} }}"#)
}

fn tool(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

/// Where the first piece that broke off starts in the scene.
fn fallen(sim: &Sim) -> Option<[f64; 3]> {
    let mut scene = Scene::default();
    sim.scene(&mut scene);
    scene.parts.iter().find(|p| p.id == FALLEN_PART).map(|p| p.pos)
}

fn fault_row(budget: &EnergyBudget) -> f64 {
    budget.rows.iter().find(|r| r.id == "fault").map_or(0.0, |r| r.energy)
}

/// By hand: the SCARA's first arm, 0.325 m, with a kink of 0.02 rad (severity 1) in its middle: its end sits at 0.1625 (1 +
/// e^{0.02 i}) turned by joint 1, and the second arm of 0.275 m and the flange are turned by 0.02 rad more. The controller does
/// not know: the joints stand where it wants them, the flange is off by 0.02 x (0.1625 + 0.275) = 8.75 mm on a stretched arm,
/// less with the elbow bent. It stays so once the arm has moved.
#[test]
fn a_bent_link_puts_the_flange_off_by_its_kink_times_the_lever() {
    let mut sim = sim("scara", &[], &fault("link.1", "bent", 1.0, 0.0));
    let start = sim.control.set_pos.clone();
    let target = vec![start[0], start[1] + 0.05, start[2], start[3]];
    let points = sim.plan_path(&[Piece::Line(target.clone())], false).unwrap();
    sim.command(sim_components::Command::Trajectory(points)).unwrap();
    sim.run(2.0, |_| {});
    // The joints for the target of the arm as the controller knows it: elbow "right", joint 2 positive.
    let (a, b): (f64, f64) = (0.325, 0.275);
    let (x, y) = (target[0], target[1]);
    let q2 = ((x * x + y * y - a * a - b * b) / (2.0 * a * b)).acos();
    let q1 = y.atan2(x) - (b * q2.sin()).atan2(a + b * q2.cos());
    let kink: f64 = 0.02;
    let at = |f: fn(f64) -> f64| a / 2.0 * (f(q1) + f(q1 + kink)) + b * f(q1 + q2 + kink);
    let by_hand = [at(f64::cos), at(f64::sin), target[2], target[3] + kink];
    let pos = tool(&sim);
    for k in 0..4 {
        assert!((pos[k] - by_hand[k]).abs() < 2e-5, "{k}: {pos:?}, by hand {by_hand:?}");
    }
    let miss = (pos[0] - x).hypot(pos[1] - y);
    assert!(miss > 0.005 && miss < 0.00875, "{miss} m");
    assert!(sim.control.fault.is_none());
}

/// By hand: the six-axis arm standing still with its forearm (link 4, 0.4 m, 4 kg) broken in its middle. Half the forearm (2 kg,
/// centre at 0.3 m), the wrist (2 kg), the flange (1.5 kg) and the payload (6 kg) leave with their height's energy, the row
/// `fault`; the piece falls g t^2 / 2 = 0.1103 m in 0.15 s, and is still there; the arm's own energy is the rest.
#[test]
fn a_broken_link_drops_what_it_carried_and_books_its_energy() {
    let broken = fault("link.4", "link_break", 1.0, 0.1);
    let mut sim = sim("urdf-arm", &[], &broken);
    sim.run(0.1, |_| {});
    assert!(fallen(&sim).is_none() && sim.fault_energy == 0.0);
    let q = tool(&sim);
    // Rotations about y and x on a vector.
    let ry = |a: f64, v: [f64; 3]| [a.cos() * v[0] + a.sin() * v[2], v[1], -a.sin() * v[0] + a.cos() * v[2]];
    let rx = |a: f64, v: [f64; 3]| [v[0], a.cos() * v[1] - a.sin() * v[2], a.sin() * v[1] + a.cos() * v[2]];
    let elbow = 0.65 + 0.6 * q[1].cos();
    let in_forearm = |v: [f64; 3]| elbow + ry(q[1] + q[2], v)[2];
    let along = |x: f64| in_forearm([0.25 + x, 0.0, 0.12]);
    // From joint 5, x along the wrist.
    let wrist = |x: f64| {
        let v = rx(q[3], ry(q[4], [x, 0.0, 0.0]));
        in_forearm([0.65 + v[0], v[1], 0.12 + v[2]])
    };
    let heights = 2.0 * along(0.3) + 2.0 * wrist(0.03) + 1.5 * wrist(0.09) + 6.0 * wrist(0.15);
    let dt = sim.dt;
    sim.step();
    sim.step();
    let started = fallen(&sim).expect("a piece came off");
    assert!((sim.fault_energy + G * heights).abs() < 0.02, "{} J, by hand {}", sim.fault_energy, -G * heights);
    assert!((started[2] - along(0.2)).abs() < 1e-4, "{started:?}, by hand {} m high", along(0.2));
    let t0 = sim.time() - 0.1;
    let steps = (0.15 / dt).round() as usize;
    (0..steps).for_each(|_| sim.step());
    let t = sim.time() - 0.1;
    let by_hand = 0.5 * G * (t * t - t0 * t0);
    let drop = started[2] - fallen(&sim).unwrap()[2];
    assert!((drop - by_hand).abs() < 1e-3, "{drop} m, by hand {by_hand}");
    sim.run(2.0, |_| {});
    assert!(sim.state.iter().all(|v| v.is_finite()));
}

/// The energy budget closes to its tolerance across a break in the middle of a move, on every arm, with the links' bending and
/// the rod's spring on too; the flange is then nowhere near its setpoint.
fn budget_of_arms(only: &[&str], part: &str) {
    let bending = "effects.link_bending = true";
    let reaction = "effects.link_bending_reaction = true";
    let rocking = "effects.bar_rocking = true";
    let cases: [(&str, &[&str], String); 7] = [
        ("urdf-arm", &[], fault("link.3", "link_break", 1.0, 0.05)),
        ("urdf-arm", &[bending], fault("link.4", "link_break", 1.0, 0.05)),
        ("urdf-arm", &[bending, reaction], fault("link.4", "link_break", 1.0, 0.05)),
        ("scara", &[bending, reaction], fault("link.2", "link_break", 1.0, 0.05)),
        ("palletiser", &[rocking, bending, reaction], fault("link.3", "link_break", 1.0, 0.05)),
        ("palletiser", &[rocking], fault("bar.2", "bar_break", 1.0, 0.05)),
        ("arm-on-track", &[], fault("link.5", "link_break", 1.0, 0.05)),
    ];
    for (id, edits, broken) in cases.into_iter().filter(|c| only.contains(&c.0) && c.2.contains(part)) {
        let mut sim = sim(id, edits, &broken);
        let start = sim.control.set_pos.clone();
        let target: Vec<f64> = start.iter().enumerate().map(|(k, p)| if k < 3 { p + 0.01 } else { *p }).collect();
        let points = sim.plan_path(&[Piece::Line(target)], false).unwrap();
        let load = analyse_trajectory(&mut sim, points).unwrap();
        let budget = load.budget.unwrap();
        let off = budget.unaccounted() / budget.supply;
        println!("{id} {broken}: row {} J, unaccounted {off} of {} J", fault_row(&budget), budget.supply);
        assert!(fallen(&sim).is_some(), "{id}");
        assert!(fault_row(&budget) != 0.0, "{id}");
        assert!((sim.fault_energy + fault_row(&budget)).abs() < 1e-9);
        assert!(off.abs() < BUDGET_TOLERANCE, "{id}: {off} of {} J", budget.supply);
        assert!(sim.state.iter().all(|v| v.is_finite()));
    }
}

#[test]
fn the_budget_closes_across_a_break_on_the_six_axis_arm() {
    budget_of_arms(&["urdf-arm"], "");
}

#[test]
fn the_budget_closes_across_a_break_on_the_scara_and_the_arm_on_a_track() {
    budget_of_arms(&["scara", "arm-on-track"], "");
}

#[test]
fn the_budget_closes_across_a_broken_link_of_the_palletiser() {
    budget_of_arms(&["palletiser"], "link.3");
}

#[test]
fn the_budget_closes_across_the_palletisers_snapped_bar() {
    budget_of_arms(&["palletiser"], "bar.2");
}

/// By hand: the palletiser's rod snaps with the arm at rest. The forearm (20 kg, 2.5 kg m^2 about its centre 0.55 m out) with
/// the wrist, flange and carton (33 kg, held level, so a point mass at 1.2 m) turns about the elbow with 2.5 + 20 x 0.55^2 + 33 x
/// 1.2^2 = 56.07 kg m^2 under g x (20 x 0.55 + 33 x 1.2) = 496.2 N m times the cosine of its angle: 8.85 rad/s^2 cos. The flange,
/// 1.2 m out, falls 1.2 cos x (8.85 cos) t^2 / 2.
#[test]
fn a_snapped_palletiser_bar_lets_the_forearm_fall_about_the_elbow() {
    let edits = ["effects.bar_rocking = true"];
    let mut sim = sim("palletiser", &edits, &fault("bar.2", "bar_break", 1.0, 0.1));
    sim.run(0.1, |_| {});
    let before = tool(&sim);
    sim.run(0.05, |_| {});
    let t = sim.time() - 0.1;
    let after = tool(&sim);
    // The forearm's angle from the flange's pose: the elbow is where the upper arm puts it, 1 m from (0.25, 0.75) in the arm's
    // plane, the flange 0.25 m under the forearm's end.
    let (r, z) = (before[0].hypot(before[1]) - 0.25, before[2] + 0.25 - 0.75);
    let d = r.hypot(z);
    let upper = ((1.0 + d * d - 1.44) / (2.0 * d)).acos() + z.atan2(r);
    let cos = (r - upper.cos()) / 1.2;
    let by_hand = 1.2 * cos * 8.85 * cos * t * t / 2.0;
    let drop = before[2] - after[2];
    assert!((drop / by_hand - 1.0).abs() < 0.08, "{drop} m, by hand {by_hand} m");
    assert!(fallen(&sim).is_some(), "the rod is not drawn");
    sim.run(2.0, |_| {});
    assert!(sim.state.iter().all(|v| v.is_finite()));
}

/// By hand: the six-axis arm at rest with link 2 leaning by its joint 2; the moment about link 2's foot is g times the masses
/// times their distances from it in the arm's plane, less for link 2's own weight. The nominal stress M D / (2 I) of its tube of
/// 140 x 8 mm (I = pi / 64 (0.14^4 - 0.124^4) = 7.25e-6 m^4). A crack whose strength is a tenth above it holds, a tenth below it runs
/// through and the link breaks.
#[test]
fn a_cracked_link_holds_below_its_strength_and_breaks_above_it() {
    let edits = ["effects.link_bending = true"];
    let healthy = sim("urdf-arm", &edits, "");
    let q = tool(&healthy);
    // In the arm's plane, x outwards: a piece along x and z of the frame pitched by p.
    let out = |p: f64, x: f64, z: f64| p.cos() * x + p.sin() * z;
    let (p2, p3) = (q[1], q[1] + q[2]);
    let elbow = out(p2, 0.0, 0.6);
    // Joint 5's turn seen past joint 4's roll: the part in the arm's plane.
    let along = |x: f64| {
        let v = [q[4].cos() * x, -q[4].sin() * x];
        elbow + out(p3, 0.65 + v[0], 0.12 + q[3].cos() * v[1])
    };
    let moment = G
        * (12.0 * out(p2, 0.0, 0.3)
            + 7.0 * (elbow + out(p3, 0.08, 0.08))
            + 4.0 * (elbow + out(p3, 0.45, 0.12))
            + 2.0 * along(0.03)
            + 1.5 * along(0.09)
            + 6.0 * along(0.15));
    let stress = moment.abs() * 0.07 / (std::f64::consts::PI / 64.0 * (0.14f64.powi(4) - 0.124f64.powi(4)));
    // Grown over 0.3 s: at once, the link would swing past its new sag by half the stress.
    let grown = fault("link.2", "crack", 1.0, 0.0).replace(" }", ", ramp_s = 0.3 }");
    let run = |share: f64, reaction: bool| {
        let strength = format!("fault_law.crack_fracture_stress_at_full_pa = {:?}", share * stress);
        let mut sim =
            sim("urdf-arm", &[edits[0], &strength, &format!("effects.link_bending_reaction = {reaction}")], &grown);
        sim.run(0.5, |_| {});
        assert!(sim.state.iter().all(|v| v.is_finite()));
        (fallen(&sim).is_some(), sim.fault_energy != 0.0)
    };
    // Where the bending acts back on the joints it is the machine's, and the energy the softer link gives up is booked.
    for reaction in [false, true] {
        assert_eq!(run(1.1, reaction), (false, reaction), "holds at {stress} Pa");
        assert_eq!(run(0.9, reaction), (true, true), "breaks at {stress} Pa");
    }
}

/// A snapshot taken after a break brings the piece, where it is, and the plant back: the restored run is bit for bit the one it
/// was taken from. Reconfiguring keeps both too.
#[test]
fn a_broken_arm_survives_a_restore_and_a_reconfigure() {
    let broken = fault("link.4", "link_break", 1.0, 0.05);
    let mut a = sim("urdf-arm", &[], &broken);
    a.run(0.1, |_| {});
    let snapshot = a.snapshot();
    let mut b = sim("urdf-arm", &[], &broken);
    b.restore(&snapshot).unwrap();
    assert_eq!(fallen(&a), fallen(&b));
    a.run(0.1, |_| {});
    b.run(0.1, |_| {});
    let bits = |s: &Sim| s.state.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&a), bits(&b));
    assert_eq!(fallen(&a), fallen(&b));
    let (at, energy) = (fallen(&a), a.fault_energy);
    let mut cfg = config("urdf-arm", &[], &broken);
    cfg.set_text("joint.stop_damping_nm_s_rad = 11.0").unwrap();
    a.reconfigure(find("urdf-arm").unwrap(), &cfg).unwrap();
    assert_eq!((fallen(&a), a.fault_energy), (at, energy));
    a.run(0.1, |_| {});
    assert!(a.state.iter().all(|v| v.is_finite()) && a.fault_energy == energy);
}

/// A controller that knew of the break would have no motion to plan with: refused.
#[test]
fn a_controller_told_of_a_broken_link_is_refused() {
    let cfg = config("urdf-arm", &["fault_options.controller_knows = true"], &fault("link.4", "link_break", 1.0, 0.0));
    let refused = Sim::new(find("urdf-arm").unwrap(), &cfg);
    assert!(matches!(refused, Err(ConfigError::Part(key, _)) if key == "error-fault-cannot-plan"));
}

/// The deltas' cases: machine, edits, broken part and kind.
const DELTAS: [(&str, &[&str], &str, &str); 11] = [
    ("delta-d3", &[], "rod.1", "rod_break"),
    ("delta-d3", &["effects.link_elasticity = true"], "rod.4", "rod_break"),
    ("delta-d3", &["effects.joint_elasticity = false"], "rod.1", "rod_break"),
    ("delta-d3", &["effects.link_elasticity = false"], "arm.2", "arm_break"),
    ("delta-d3", &["effects.link_elasticity = true"], "arm.2", "arm_break"),
    ("delta-d3", &["effects.forearm_inertia = false"], "rod.6", "rod_break"),
    ("delta-d4", &[], "rod.3", "rod_break"),
    ("delta-linear", &["effects.belt_stretch = true"], "rod.1", "rod_break"),
    ("delta-linear", &["effects.belt_stretch = false"], "rod.4", "rod_break"),
    ("delta-h4", &[], "rod.3", "rod_break"),
    ("delta-h4", &["effects.arm_bending = true", "effects.forearm_inertia = false"], "rod.8", "rod_break"),
];

/// The budget closes across a break in the middle of a move, the drives go on, nothing becomes NaN, and what broke off is drawn.
fn budget_of(delta: &str, failure: &str) {
    for (id, edits, part, kind) in DELTAS.into_iter().filter(|d| d.0 == delta && d.3 == failure) {
        let mut sim = sim(id, edits, &fault(part, kind, 1.0, 0.05));
        let mut target = sim.control.set_pos.clone();
        target[0] -= 0.02;
        let points = sim.plan_path(&[Piece::Line(target)], false).unwrap();
        let load = analyse_trajectory(&mut sim, points).unwrap();
        let budget = load.budget.unwrap();
        let off = budget.unaccounted() / budget.supply;
        println!("{id} {edits:?} {part}: row {} J, unaccounted {off:e} of {} J", fault_row(&budget), budget.supply);
        assert!(fallen(&sim).is_some() && fault_row(&budget) != 0.0, "{id} {part}");
        assert!(off.abs() < BUDGET_TOLERANCE, "{id} {part}: {off} of {} J", budget.supply);
        assert!(sim.state.iter().all(|v| v.is_finite()), "{id} {part}");
        assert!(sim.machine.energy(&sim.state).is_finite(), "{id} {part}");
    }
}

#[test]
fn the_budget_closes_across_a_broken_rod_of_the_delta() {
    budget_of("delta-d3", "rod_break");
}

#[test]
fn the_budget_closes_across_a_broken_arm_of_the_delta() {
    budget_of("delta-d3", "arm_break");
}

#[test]
fn the_budget_closes_across_a_break_on_the_four_axis_delta() {
    budget_of("delta-d4", "rod_break");
}

#[test]
fn the_budget_closes_across_a_break_on_the_linear_delta() {
    budget_of("delta-linear", "rod_break");
}

#[test]
fn the_budget_closes_across_a_break_on_the_four_arm_delta() {
    budget_of("delta-h4", "rod_break");
}

/// By hand: the machine at rest loses a rod: its weight's energy m g z at its middle goes, the row `fault`. A rod is half a pair.
#[test]
fn a_broken_rod_takes_its_weight_with_it() {
    for (id, edits, pair) in [
        ("delta-d3", &["effects.forearm_inertia = false"][..], 0.5),
        ("delta-d3", &["effects.link_elasticity = true"], 0.5),
        ("delta-linear", &[], 0.35),
        ("delta-h4", &["effects.arm_bending = true"], 0.7),
        ("delta-h4", &["effects.forearm_inertia = false"], 0.7),
    ] {
        let mut sim = sim(id, edits, &fault("rod.3", "rod_break", 1.0, 0.1));
        sim.run(0.1, |_| {});
        assert!(sim.fault_energy == 0.0);
        sim.step();
        sim.step();
        let mut scene = Scene::default();
        sim.scene(&mut scene);
        let rod = scene.parts.iter().find(|p| p.id == FALLEN_PART).expect("the rod is drawn");
        let sim_core::Shape::Segment { to, .. } = rod.shape else { panic!("a rod is a segment") };
        let by_hand = -0.5 * pair * G * 0.5 * (rod.pos[2] + to[2]);
        assert!(
            (sim.fault_energy - by_hand).abs() < 1e-3 * by_hand.abs(),
            "{id}: {} J, by hand {by_hand}",
            sim.fault_energy
        );
    }
}

/// The four-arm delta keeps its plate level on seven rods (its crate's doc), so it goes on as before but for the rod's mass; the
/// three-arm one's platform leaves its place. A second rod would let the four-arm's plate go: refused.
#[test]
fn four_arms_carry_on_with_a_rod_less_and_three_do_not() {
    let off = |id: &str| {
        let mut sim = sim(id, &[], &fault("rod.1", "rod_break", 1.0, 0.1));
        sim.run(0.6, |_| {});
        let (pos, set) = (tool(&sim), &sim.control.set_pos);
        (0..3).map(|k| (pos[k] - set[k]).powi(2)).sum::<f64>().sqrt()
    };
    let (four, three) = (off("delta-h4"), off("delta-d3"));
    assert!(four < 1e-3, "{four} m");
    assert!(three > 0.02, "{three} m");
    let two = [fault("rod.1", "rod_break", 1.0, 0.1), fault("rod.5", "rod_break", 1.0, 0.1)].join(", ");
    let refused = Sim::new(find("delta-h4").unwrap(), &config("delta-h4", &[], &two));
    assert!(matches!(refused, Err(ConfigError::Part(key, _)) if key == "error-fault-not-modelled"));
}

/// Until it breaks the machine is the healthy one bit for bit, though it carries the loose platform's states along; a break put in
/// while it runs does what one from the start does; and a snapshot brings the platform and the pieces back.
#[test]
fn a_delta_is_the_healthy_one_until_it_breaks_and_survives_restore_and_reconfigure() {
    let bits = |s: &[f64]| s.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    for id in ["delta-d3", "delta-d4", "delta-linear"] {
        let broken = fault("rod.2", "rod_break", 1.0, 0.1);
        let (mut healthy, mut late) = (sim(id, &[], ""), sim(id, &[], &broken));
        healthy.run(0.09, |_| {});
        late.run(0.09, |_| {});
        // The states are where the machine says; without them it is the healthy one's.
        let at = late.machine.loose_states().unwrap();
        let mut same = late.state.clone();
        assert!(same.drain(at..at + 13).all(|v| v == 0.0));
        assert_eq!(bits(&healthy.state), bits(&same), "{id}");
        healthy.reconfigure(find(id).unwrap(), &config(id, &[], &broken)).unwrap();
        assert_eq!(bits(&healthy.state), bits(&late.state), "{id}");
        healthy.run(0.1, |_| {});
        late.run(0.1, |_| {});
        assert!(fallen(&late).is_some());
        // (The rebuilt controller's rounding is some 1e-8 off.)
        let near = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-5 * b.abs().max(1.0));
        assert!(near(&fallen(&healthy).unwrap(), &fallen(&late).unwrap()), "{id}");
        assert!(near(&tool(&healthy), &tool(&late)), "{id}");
        let mut again = sim(id, &[], &broken);
        again.restore(&late.snapshot()).unwrap();
        again.run(0.05, |_| {});
        late.run(0.05, |_| {});
        assert_eq!(bits(&again.state), bits(&late.state), "{id}");
        assert_eq!(fallen(&again), fallen(&late), "{id}");
        // The same config anew keeps the loose platform and what fell where they are, and does not book the break again.
        late.reconfigure(find(id).unwrap(), &config(id, &[], &broken)).unwrap();
        assert_eq!(bits(&again.state), bits(&late.state), "{id}");
        assert_eq!((fallen(&again), again.fault_energy), (fallen(&late), late.fault_energy), "{id}");
        late.run(0.05, |_| {});
        assert!(late.state.iter().all(|v| v.is_finite()) && late.fault_energy == again.fault_energy, "{id}");
    }
}

/// What has broken off does not come back every other second.
#[test]
fn an_intermittent_break_is_refused() {
    let on_off = fault("rod.1", "rod_break", 1.0, 0.1).replace(" }", r#", pattern = "intermittent", period_s = 1.0 }"#);
    let refused = Sim::new(find("delta-d3").unwrap(), &config("delta-d3", &[], &on_off));
    assert!(matches!(refused, Err(ConfigError::Invalid(at)) if at.contains("pattern")));
}

fn signal(sim: &Sim, id: &str) -> f64 {
    let at = sim.machine.signal_infos().iter().position(|s| s.id == id).unwrap_or_else(|| panic!("no signal {id}"));
    let mut out = Vec::new();
    sim.machine.signals(&sim.state, &sim.torque, &mut out);
    out[at]
}

/// The planar cable robot at rest at `target` (its start is x 0, z 0.8) with the law and the fault given.
fn planar_at(target: [f64; 2], law: &str, faults: &str) -> Sim {
    let mut edits = vec!["effects.cable_stretch = true", "cable.mass_per_m_kg = 0.0"];
    edits.extend((!law.is_empty()).then_some(law));
    let mut sim = sim("cable-planar", &edits, faults);
    let points = sim.plan_path(&[Piece::Line(target.to_vec())], false).unwrap();
    sim.command(sim_components::Command::Trajectory(points)).unwrap();
    sim.run(2.0, |_| {});
    sim
}

/// By hand: where the drums stand still and cable k is e_k longer than it has to be, the platform goes to where the cables' springs
/// k_k = EA / l_k balance again: K d = sum of -k_k e_k u_k, K = sum of k_k u_k u_k^T, u_k from the platform to the pulley.
fn platform_goes(sim: &Sim, e: [f64; 4]) -> [f64; 2] {
    let at = tool(sim);
    let (mut k, mut f) = ([[0.0; 2]; 2], [0.0; 2]);
    for (i, exit) in [[-1.0, 1.6], [1.0, 1.6], [1.0, 0.0], [-1.0, 0.0]].iter().enumerate() {
        let line = [exit[0] - at[0], exit[1] - at[1]];
        let u = line.map(|v| v / line[0].hypot(line[1]));
        let stiffness = 1e5 / signal(sim, &format!("cable.{}.length", i + 1));
        for r in 0..2 {
            f[r] -= stiffness * e[i] * u[r];
            (0..2).for_each(|c| k[r][c] += stiffness * u[r] * u[c]);
        }
    }
    let det = k[0][0] * k[1][1] - k[0][1] * k[1][0];
    [(k[1][1] * f[0] - k[0][1] * f[1]) / det, (k[0][0] * f[1] - k[1][0] * f[0]) / det]
}

/// By hand: the first cable's pulley, at (-1, 1.6), has given way by 1 mm towards the middle (+x): the cable is longer than it has to
/// be by the 1 mm's part along it, and the platform goes where the springs say (`platform_goes`), on both sides of the way.
#[test]
fn a_shifted_cable_anchor_moves_the_platform_as_its_springs_say() {
    let law = "fault_law.cable_anchor_shift_at_full_m = 0.001";
    let healthy = planar_at([0.1, 0.9], law, "");
    let shifted = planar_at([0.1, 0.9], law, &fault("cable.1", "anchor_shift", 1.0, 0.0));
    let (from, to) = (tool(&healthy), tool(&shifted));
    let along = (from[0] + 1.0) / (from[0] + 1.0).hypot(1.6 - from[1]);
    let by_hand = platform_goes(&healthy, [1e-3 * along, 0.0, 0.0, 0.0]);
    let size = by_hand[0].hypot(by_hand[1]);
    assert!(size > 2e-4, "{by_hand:?}");
    for k in 0..2 {
        assert!((to[k] - from[k] - by_hand[k]).abs() < 0.05 * size, "{k}: {from:?} to {to:?}, by hand {by_hand:?}");
    }
    assert!(shifted.control.fault.is_none());
}

/// By hand: the third cable lies on its own turns, its drum's radius 0.2 % larger. Wound right at the start, it is off by 0.2 % of
/// what the drum has paid out since, and the platform goes where the springs say; at the start pose it is where it should be.
#[test]
fn a_cable_wound_on_its_own_turns_is_off_by_what_it_has_run() {
    let law = "fault_law.drum_radius_added_at_full = 0.002";
    let wound = fault("cable.3", "spooling", 1.0, 0.0);
    let (home, start) = (planar_at([0.0, 0.8], law, ""), planar_at([0.0, 0.8], law, &wound));
    let off = (0..2).map(|k| (tool(&home)[k] - tool(&start)[k]).abs()).fold(0.0, f64::max);
    assert!(off < 5e-6, "{off} m at the start pose");
    let (healthy, fouled) = (planar_at([-0.25, 1.0], law, ""), planar_at([-0.25, 1.0], law, &wound));
    let run = signal(&healthy, "cable.3.length") - signal(&home, "cable.3.length");
    let by_hand = platform_goes(&healthy, [0.0, 0.0, 0.002 * run, 0.0]);
    let (from, to, size) = (tool(&healthy), tool(&fouled), by_hand[0].hypot(by_hand[1]));
    assert!(size > 1e-4, "{by_hand:?}");
    for k in 0..2 {
        assert!((to[k] - from[k] - by_hand[k]).abs() < 0.05 * size, "{k}: {from:?} to {to:?}, by hand {by_hand:?}");
    }
}

/// The budget closes with either cable fault coming on during a move, at full severity, on both cable robots.
fn budget_of_cables(id: &str) {
    for kind in ["anchor_shift", "spooling"] {
        for ramp in ["", ", ramp_s = 0.05"] {
            let broken = fault("cable.2", kind, 1.0, 0.05).replace(" }", &format!("{ramp} }}"));
            let mut sim = sim(id, &["effects.cable_stretch = true"], &broken);
            let mut target = sim.control.set_pos.clone();
            target[0] += 0.03;
            let points = sim.plan_path(&[Piece::Line(target)], false).unwrap();
            let budget = analyse_trajectory(&mut sim, points).unwrap().budget.unwrap();
            let off = budget.unaccounted() / budget.supply;
            println!("{id} {broken}: row {} J, unaccounted {off:e} of {} J", fault_row(&budget), budget.supply);
            assert!(off.abs() < BUDGET_TOLERANCE, "{id} {kind}: {off} of {} J", budget.supply);
            assert!(sim.state.iter().all(|v| v.is_finite()), "{id} {kind}");
        }
    }
}

#[test]
fn the_budget_closes_with_the_planar_cable_faults() {
    budget_of_cables("cable-planar");
}

#[test]
fn the_budget_closes_with_the_spatial_cable_faults() {
    budget_of_cables("cable-spatial");
}

/// Broken by hand while it runs and then told to be whole again, or broken in a second place: refused, or carried on without a NaN.
#[test]
fn a_break_injected_and_taken_back_leaves_a_machine_that_runs() {
    for (id, edits, one, other) in [
        ("delta-d3", &[][..], "rod.1:rod_break", "rod.4:rod_break"),
        ("delta-d3", &["effects.link_elasticity = true"], "arm.1:arm_break", "rod.4:rod_break"),
        ("delta-linear", &[], "rod.1:rod_break", "rod.6:rod_break"),
        ("delta-h4", &[], "rod.1:rod_break", "rod.4:rod_break"),
        ("urdf-arm", &[], "link.4:link_break", "link.2:link_break"),
        ("palletiser", &["effects.bar_rocking = true"], "bar.2:bar_break", "link.2:link_break"),
    ] {
        let entry = find(id).unwrap();
        let whole = format!("{one}:0");
        for next in [vec![whole.as_str()], vec![other, whole.as_str()]] {
            let mut cfg = config(id, edits, "");
            let mut sim = Sim::new(entry, &cfg).unwrap();
            sim.run(0.02, |_| {});
            sim.inject(entry, &mut cfg, one).unwrap();
            sim.run(0.1, |_| {});
            assert!(fallen(&sim).is_some(), "{id} {one}");
            for next in next {
                let said = sim.inject(entry, &mut cfg, next);
                let before = sim.machine.energy(&sim.state);
                sim.run(0.05, |_| {});
                let energy = sim.machine.energy(&sim.state);
                println!("{id} {one} then {next}: {said:?}, tool {:?}, energy {before} to {energy} J", tool(&sim));
                assert!(
                    sim.state.iter().all(|v| v.is_finite()) && energy.is_finite(),
                    "{id} {one} then {next}: {said:?}"
                );
            }
        }
    }
}

/// A break put into the config of a running simulation (the app does so, with `reconfigure`) is in the row `fault` as one the
/// config has from the start, for the energy that left; whole again it is taken back, and any other change books nothing.
#[test]
fn a_break_put_into_a_running_simulation_is_booked_as_one_from_the_start() {
    for (id, part, kind) in [
        ("delta-d3", "rod.1", "rod_break"),
        ("delta-h4", "rod.3", "rod_break"),
        ("urdf-arm", "link.4", "link_break"),
        // (Its inverse is found by iteration: the state comes over as it is all the same, its gears wound up by the motion.)
        ("palletiser", "link.3", "link_break"),
    ] {
        let entry = find(id).unwrap();
        let mut own = sim(id, &[], &fault(part, kind, 1.0, 0.05));
        own.command(sim_components::Command::StartCycle).unwrap();
        own.run(0.051, |_| {});
        assert!(own.fault_energy.abs() > 0.5, "{id}: {} J", own.fault_energy);
        let mut late = sim(id, &[], "");
        late.command(sim_components::Command::StartCycle).unwrap();
        while late.time() < 0.05 - 1e-9 {
            late.step();
        }
        let broken = config(id, &[], &fault(part, kind, 1.0, 0.05));
        late.reconfigure(entry, &broken).unwrap();
        let booked = late.fault_energy;
        assert!((booked - own.fault_energy).abs() < 1e-6, "{id}: {booked} J, from the start {}", own.fault_energy);
        let mut stiffer = broken.clone();
        set_config_text(entry, &mut stiffer, "mass.payload_kg = 0.5")
            .or_else(|_| set_config_text(entry, &mut stiffer, "arm.payload_kg = 0.5"))
            .unwrap();
        late.reconfigure(entry, &stiffer).unwrap();
        assert_eq!(late.fault_energy, booked, "{id}: another change");
        late.reconfigure(entry, &broken).unwrap();
        late.reconfigure(entry, &config(id, &[], "")).unwrap();
        assert!(late.fault_energy.abs() < 1e-2 * booked.abs(), "{id}: {} J left of {booked}", late.fault_energy);
    }
}

/// A config given to a running machine that is the one it has leaves its state alone, bit for bit: the palletiser's iterated inverse
/// and the winder's trimmed web both read as "another machine" and put gears, web and dancer back to rest.
#[test]
fn the_same_config_leaves_a_running_machine_as_it_is() {
    for id in ["palletiser", "winder", "delta-d3"] {
        let cfg = config(id, &[], "");
        let mut sim = Sim::new(find(id).unwrap(), &cfg).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        while sim.time() < 0.05 {
            sim.step();
        }
        let before = sim.state.clone();
        sim.reconfigure(find(id).unwrap(), &cfg).unwrap();
        assert_eq!(sim.state, before, "{id}");
    }
}

/// A config refused while something is broken leaves the broken machine as it was, bit for bit.
#[test]
fn a_refused_config_leaves_a_broken_machine_broken() {
    for (id, edits, part, kind) in [
        ("delta-d3", &[][..], "rod.1", "rod_break"),
        ("palletiser", &["effects.bar_rocking = true"], "bar.2", "bar_break"),
    ] {
        let cfg = config(id, edits, &fault(part, kind, 1.0, 0.01));
        let mut sims = [(); 2].map(|()| Sim::new(find(id).unwrap(), &cfg).unwrap());
        sims.iter_mut().for_each(|s| s.run(0.03, |_| {}));
        let mut refused = cfg.clone();
        refused.set_text("profile.path_tolerance_m = -1.0").unwrap();
        sims[0].reconfigure(find(id).unwrap(), &refused).unwrap_err();
        assert!(fallen(&sims[0]).is_some(), "{id}");
        sims.iter_mut().for_each(|s| s.run(0.02, |_| {}));
        assert_eq!(sims[0].state, sims[1].state, "{id}");
        assert_eq!(fallen(&sims[0]), fallen(&sims[1]), "{id}");
    }
}

/// The four-arm delta made whole again has its rod back, none lying about, and then loses another one, which falls from its own place.
#[test]
fn a_mended_four_arm_delta_can_lose_another_rod() {
    let entry = find("delta-h4").unwrap();
    let mut cfg = config("delta-h4", &[], "");
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.inject(entry, &mut cfg, "rod.1:rod_break").unwrap();
    sim.run(0.05, |_| {});
    let first = fallen(&sim).unwrap();
    // The rod that fell stands in no obstacle's way any more: of the plate's parts, eight rods, arms and bar one has no length.
    let short = |sim: &Sim| {
        let capsules = sim.machine.collision_capsules(&sim.state);
        capsules.iter().map(|c| c.from == c.to).collect::<Vec<_>>()
    };
    assert_eq!((0..15).map(|i| i == 2).collect::<Vec<_>>(), short(&sim));
    sim.inject(entry, &mut cfg, "rod.1:rod_break:0").unwrap();
    assert!(fallen(&sim).is_none() && !short(&sim).contains(&true));
    sim.inject(entry, &mut cfg, "rod.4:rod_break").unwrap();
    let second = fallen(&sim).unwrap();
    assert!((0..2).any(|k| (first[k] - second[k]).abs() > 0.1), "{first:?} {second:?}");
    assert!(sim.inject(entry, &mut cfg, "rod.5:rod_break").is_err());
}

/// A belt that has skipped a tooth does not skip again each time another fault rebuilds the plant (a payload ramped up).
#[test]
fn a_tooth_skips_once_while_another_fault_rebuilds_the_plant() {
    // The skip comes at half its ramp, 0.05 s, and its severity goes on growing.
    let skip = fault("belt", "tooth_skip", 1.0, 0.0).replace(" }", ", ramp_s = 0.1 }");
    let ramp = fault("payload", "mass_error", 1.0, 0.03).replace(" }", ", ramp_s = 0.05 }");
    let booked = |faults: &str| {
        let mut sim = sim("single-axis", &["effects.belt_tooth_jump = true"], faults);
        sim.run(0.12, |_| {});
        sim.fault_energy
    };
    let (alone, both) = (booked(&skip), booked(&format!("{skip}, {ramp}")));
    assert!(alone > 1.0 && (both / alone - 1.0).abs() < 0.01, "{alone} J alone, {both} J with the ramp");
}

/// By hand: a controller told that a cable lies on its own turns, its drum's radius 8 % larger, has to hold the same tension with 8 %
/// more torque; at rest with a weightless cable nothing else is in it.
#[test]
fn a_controller_told_of_a_fouled_drum_holds_its_cable_with_the_larger_radius() {
    let entry = find("cable-planar").unwrap();
    let mut machine = (entry.build)(&config("cable-planar", &["effects.cable_stretch = true"], "")).unwrap();
    let torques = |m: &dyn sim_core::Machine| {
        let mut out = vec![0.0; 4];
        m.feedforward_torque_moving(&[0.2, 0.9], &[0.0; 2], &[0.0; 2], &mut out);
        out
    };
    let healthy = torques(machine.as_ref());
    assert!(machine.set_fault("cable.2", "spooling", 1.0));
    let fouled = torques(machine.as_ref());
    for k in 0..4 {
        let by_hand = healthy[k] * if k == 1 { 1.08 } else { 1.0 };
        assert!((fouled[k] - by_hand).abs() < 1e-9 * by_hand.abs(), "{k}: {fouled:?}, healthy {healthy:?}");
    }
}

/// The mode shapes of a delta whose config breaks a rod later are the healthy one's: the platform still held is no loose one.
#[test]
fn a_break_to_come_leaves_the_mode_shapes_alone() {
    let entry = find("delta-d4").unwrap();
    let pose = entry.config().f64s("start.pose").unwrap();
    let views =
        |faults: &str| sim_components::shapes::mode_views(entry, &config("delta-d4", &[], faults), &pose).unwrap();
    let (healthy, later) = (views(""), views(&fault("rod.1", "rod_break", 1.0, 5.0)));
    assert_eq!(healthy.len(), later.len());
    for (a, b) in healthy.iter().zip(&later) {
        assert!((a.hz - b.hz).abs() < 1e-6 * a.hz);
        for (x, y) in a.shape.re.iter().zip(&b.shape.re) {
            assert!((x - y).abs() < 1e-6, "{} Hz: {:?} and {:?}", a.hz, a.shape.re, b.shape.re);
        }
    }
}
