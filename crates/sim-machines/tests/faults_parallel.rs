//! What is wrong with one leg of a delta (`sim_components::loose`, `sim_components::lengths`) or one cable of a cable robot
//! (`machine_cable_robot::faults`), on the machines, against hand calculations. The rods' own mechanics are tested where they are
//! modelled.

use sim_components::analysis::{BUDGET_TOLERANCE, analyse_trajectory};
use sim_components::path::Piece;
use sim_components::{Sim, set_config_text};
use sim_core::Config;
use sim_machines::find;

fn config(id: &str, edits: &[&str], faults: &str) -> Config {
    let entry = find(id).unwrap();
    let mut cfg = entry.config();
    for e in edits.iter().copied().chain([format!("fault = [{faults}]").as_str()]) {
        set_config_text(entry, &mut cfg, e).unwrap_or_else(|x| panic!("{e}: {x:?}"));
    }
    cfg
}

fn sim(id: &str, edits: &[&str], faults: &str) -> Sim {
    Sim::new(find(id).unwrap(), &config(id, edits, faults)).unwrap()
}

fn fault(part: &str, kind: &str, start_s: f64) -> String {
    format!(r#"{{ part = "{part}", kind = "{kind}", start_s = {start_s:?} }}"#)
}

fn tool(sim: &Sim) -> Vec<f64> {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos
}

fn rests(id: &str, edits: &[&str], faults: &str) -> Vec<f64> {
    let mut sim = sim(id, edits, faults);
    sim.run(3.0, |_| {});
    tool(&sim)
}

/// A delta's legs at its start pose: the unit vector along each forearm (elbow to platform) and along each upper arm, from the arms'
/// angles t: the elbow is e + L_a cos t out and L_a sin t down.
fn legs(id: &str, azimuths: &[f64], e: f64, la: f64, at: &[f64]) -> Vec<([f64; 3], [f64; 3])> {
    let cfg = config(id, &[], "");
    let sim = sim(id, &[], "");
    let mut motors = vec![0.0; sim.machine.motors().len()];
    sim.machine.inverse(&sim.control.set_pos, &mut motors);
    let ratio = cfg.f64("gearbox.ratio").unwrap();
    (azimuths.iter().zip(motors))
        .map(|(deg, motor)| {
            let ((sin, cos), (down, out)) = (deg.to_radians().sin_cos(), (motor / ratio).sin_cos());
            let arm = [cos * out, sin * out, -down];
            let elbow = [cos * e + la * arm[0], sin * e + la * arm[1], la * arm[2]];
            let line: [f64; 3] = std::array::from_fn(|k| at[k] - elbow[k]);
            let l = line.iter().map(|v| v * v).sum::<f64>().sqrt();
            (line.map(|v| v / l), arm)
        })
        .collect()
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// By hand: the motors hold the arms' angles. A leg's forearm, along u, is as long as before (or longer by d), so the platform goes by
/// dp with u . dp = u . a d for the arm that is too long by d = 0.5 mm along a, u . dp = d for the leg whose forearm is too long, 0 for the
/// others. On the D3 both rods of a pair too long (the platform stays level), on the D2 one of them (half of it).
#[test]
fn a_leg_made_too_long_puts_the_platform_where_the_others_let_it() {
    let both = format!("{}, {}", fault("rod.1", "length_error", 0.0), fault("rod.2", "length_error", 0.0));
    let one = fault("rod.1", "length_error", 0.0);
    let d3 = ("delta-d3", &[0.0, 120.0, 240.0][..], 0.15, 0.4);
    let d2 = ("delta-d2", &[0.0, 180.0][..], 0.1, 0.4);
    // (A rod that may come loose gives a little under the load, a sound one not at all: against rods hardly too long.)
    let hardly = |faults: &str| faults.replace("kind", "severity = 1e-9, kind");
    for ((id, azimuths, e, la), faults, of_arm, of_rod) in [
        (d3, fault("arm.1", "length_error", 0.0), 5e-4, 0.0),
        (d3, both, 0.0, 5e-4),
        (d2, fault("arm.1", "length_error", 0.0), 5e-4, 0.0),
        (d2, one, 0.0, 2.5e-4),
    ] {
        let (sound, off) = (rests(id, &[], &hardly(&faults)), rests(id, &[], &faults));
        // (The D2's plane is x and z.)
        let flat = |p: &[f64]| if p.len() == 2 { [p[0], 0.0, p[1]] } else { [p[0], p[1], p[2]] };
        let (at, to) = (flat(&sound), flat(&off));
        let by: [f64; 3] = std::array::from_fn(|k| to[k] - at[k]);
        for (i, (u, arm)) in legs(id, azimuths, e, la, &at).into_iter().enumerate() {
            let by_hand = if i == 0 { of_arm * dot(u, arm) + of_rod } else { 0.0 };
            let along = dot(u, by);
            println!("{id} {faults}, leg {i}: {along} m, by hand {by_hand} (dp {by:?})");
            assert!(
                (along - by_hand).abs() < 0.01 * (of_arm + of_rod),
                "{id} {faults}, leg {i}: {along} m, by hand {by_hand}"
            );
        }
    }
}

/// By hand: with the motors held the H4's plate parts go by dp + s h d_h (s = -1, -1, 1, 1, d_h along (1, -1, 0) / sqrt 2): four legs, four
/// moves, as above. A bow of 10 mm in one rod of 1.1 m makes its pair (pi 0.01)^2 / (8 x 1.1) = 0.112 mm too short.
#[test]
fn a_leg_of_the_h4_made_wrong_turns_its_tool_too() {
    for (faults, of_arm, of_rod) in [
        (fault("arm.2", "length_error", 0.0), 5e-4, 0.0),
        (fault("rod.4", "bent", 0.0), 0.0, -(std::f64::consts::PI * 0.01).powi(2) / 8.8),
    ] {
        let (sound, off) = (rests("delta-h4", &[], ""), rests("delta-h4", &[], &faults));
        let [at, to] = [&sound, &off].map(|t| {
            // The parts' slide h from the tool's turn, c = 1.2 h / 0.04.
            ([t[0], t[1], t[2]], t[3] / 30.0)
        });
        let by: [f64; 3] = std::array::from_fn(|k| to.0[k] - at.0[k]);
        let slide = std::f64::consts::FRAC_1_SQRT_2 * (to.1 - at.1);
        for (i, side) in [-1.0, -1.0, 1.0, 1.0].into_iter().enumerate() {
            let place = std::f64::consts::FRAC_1_SQRT_2 * at.1 * side;
            let end = [at.0[0] + place, at.0[1] - place, at.0[2]];
            let (u, arm) = legs("delta-h4", &[0.0, 90.0, 180.0, 270.0], 0.18, 0.5, &end)[i];
            let by_hand = if i == 1 { of_arm * dot(u, arm) + of_rod } else { 0.0 };
            let along = dot(u, [by[0] + side * slide, by[1] - side * slide, by[2]]);
            println!("{faults}, leg {i}: {along} m, by hand {by_hand} (dp {by:?}, dh {slide})");
            assert!((along - by_hand).abs() < 3e-6, "{faults}, leg {i}: {along} m, by hand {by_hand}");
        }
    }
}

fn budget_closes(id: &str, part: &str, kind: &str, edits: &[&str]) {
    let mut sim = sim(id, edits, &fault(part, kind, 0.03));
    let mut target = sim.control.set_pos.clone();
    target[0] -= 0.05;
    let points = sim.plan_path(&[Piece::Line(target)], false).unwrap();
    let budget = analyse_trajectory(&mut sim, points).unwrap().budget.unwrap();
    let off = budget.unaccounted() / budget.supply;
    println!("{id} {part}/{kind}: unaccounted {off:e} of {} J", budget.supply);
    assert!(off.abs() < BUDGET_TOLERANCE, "{id} {part}/{kind}: {off} of {} J", budget.supply);
    assert!(sim.state.iter().all(|v| v.is_finite()), "{id} {part}/{kind}");
}

const ROD_KINDS: [&str; 6] = ["bent", "length_error", "joint_seized", "joint_worn", "springs_weak", "joint_released"];

/// The budget closes with every fault of a rod coming on during a move, on every delta whose platform can come loose.
#[test]
fn the_budget_closes_with_a_bad_rod_on_the_d3() {
    ROD_KINDS.iter().for_each(|kind| budget_closes("delta-d3", "rod.3", kind, &[]));
    budget_closes("delta-d3", "rod.3", "joint_worn", &["effects.link_elasticity = true"]);
    budget_closes("delta-d3", "arm.2", "length_error", &[]);
}

#[test]
fn the_budget_closes_with_a_bad_rod_on_the_d4() {
    ["length_error", "joint_worn", "joint_released"].iter().for_each(|k| budget_closes("delta-d4", "rod.3", k, &[]));
}

#[test]
fn the_budget_closes_with_a_bad_rod_on_the_linear_delta() {
    ROD_KINDS.iter().for_each(|kind| budget_closes("delta-linear", "rod.3", kind, &[]));
}

#[test]
fn the_budget_closes_with_a_bad_leg_on_the_d2_and_the_h4() {
    budget_closes("delta-d2", "arm.1", "length_error", &[]);
    budget_closes("delta-h4", "rod.3", "bent", &[]);
}
