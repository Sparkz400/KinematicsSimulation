use super::*;
use crate::STACKER_CRANE;
use crate::tests::{lagrange_bias, near};
use sim_components::{Command, Sim};

fn crane() -> Crane {
    assemble(&crate::hand_config(&STACKER_CRANE)).unwrap().0
}

/// The mast by hand, the lift carriage with its tote (110 + 12 + 10 + 50 = 182 kg) at z = 4 m, 4.7 m up the mast of 9 m:
/// s = 0.52222, phi = (3 s^2 - s^3) / 2 = 0.337865, G = 3 s^3 - 9/4 s^4 + 9/20 s^5 = 0.277391. The mast weighs 9 * 46.5 =
/// 418.5 kg, its top 30 kg: M = 33/140 * 418.5 + 30 + 0.337865^2 * 182 = 149.4222 kg; k = 3 * 2.1e11 * 7.575e-5 / 9^3 =
/// 65462.96 N/m, less g / 9 * (1.2 * 30 + 3/8 * 418.5 + 0.277391 * 182) = 265.24 N/m that the weights take: 65197.72 N/m,
/// 3.32452 Hz. A travel at 1 m/s^2 pulls it with (3/8 * 418.5 + 30 + 0.337865 * 182) = 248.4289 N: 3.81039 mm at the top.
#[test]
fn the_mast_has_the_hand_calculated_frequency_and_deflection() {
    let c = crane();
    let q = |u: f64| [2.0, 4.0, 0.0, u];
    let at = |u: f64| {
        let (mut mass, mut bias) = ([0.0; 16], [0.0; 4]);
        c.dynamics(&q(u), &[0.0; 4], &mut mass, &mut bias);
        (mass, bias)
    };
    let (mass, bias) = at(1e-3);
    let spring = c.passive_joints()[0].0 + bias[3] / 1e-3;
    near(mass[15], 149.4222, 1e-6, "modal mass");
    near(spring, 65197.72, 1e-6, "stiffness");
    near((spring / mass[15]).sqrt() / TAU, 3.32452, 1e-5, "frequency");
    near(mass[3] / spring, 3.81039e-3, 1e-5, "deflection");
}

/// Lagrange's equation gives the same velocity and gravity terms as the formulas, at a state with everything moving.
#[test]
fn the_velocity_terms_follow_from_the_energies() {
    let c = crane();
    let (q, qd) = ([3.0, 5.0, 0.4, 0.03], [1.5, -1.1, 0.6, 0.2]);
    let (mut mass, mut bias) = ([0.0; 16], [0.0; 4]);
    c.dynamics(&q, &qd, &mut mass, &mut bias);
    for (k, (h, by_energy)) in bias.iter().zip(lagrange_bias(&c, &q, &qd)).enumerate() {
        assert!((h - by_energy).abs() < 1e-4, "joint {k}: {h}, from the energies {by_energy}");
    }
}

/// By hand at z = 4 m, the mast straight, travelling at 1 m/s^2: the crane weighs 280 + 418.5 + 30 + 182 = 910.5 kg, of
/// whose 8928.95 N the driven wheel carries 65 % = 5803.82 N, less the moment of the inertia about the rail over the 3 m between
/// the wheels, (30 * 9 + 418.5 * 4.5 + 182 * 4.7) / 3 = 1002.88 N: 4800.94 N. It pushes 910.5 N: 0.189651. The top 5 mm off
/// bends the foot with 1.5 * 2.1e11 * 0.3 / 81 * 0.005 = 5.83333 N/mm2, and the lift carriage with 0.337865 * 5 = 1.68932 mm.
#[test]
fn adhesion_stress_and_sway_are_the_hand_calculated_ones() {
    let c = crane();
    let read = |q: [f64; 4]| {
        let mut out = Vec::new();
        c.signals(&q, &[0.0; 4], &[1.0, 0.0, 0.0, 0.0], &[910.5, 0.0, 0.0], &mut out);
        out
    };
    near(read([2.0, 4.0, 0.0, 0.0])[3], 0.189651, 1e-5, "adhesion");
    let bent = read([2.0, 4.0, 0.3, 0.005]);
    near(bent[2], 5.83333e6, 1e-5, "stress");
    near(bent[0], 1.68932e-3, 1e-5, "sway");
    assert_eq!(bent[0], bent[1], "with the fork out");
    assert_eq!(read([2.0, 4.0, 0.0, 0.005])[1], 0.0, "with the fork in");
}

/// How far the lift carriage still swings in the second after a travel of 3 m at the top of the mast has ended.
fn rings(shaped: bool) -> f64 {
    let mut cfg = STACKER_CRANE.config();
    cfg.set_text(&format!("effects.input_shaping = {shaped}")).unwrap();
    cfg.set_text("start.pose = [2.0, 7.0, 0.0]").unwrap();
    let mut sim = Sim::new(&STACKER_CRANE, &cfg).unwrap();
    let sway = sim.signal_index("mast.sway").unwrap();
    let top = sim.signal_index("mast.deflection").unwrap();
    sim.command(Command::MoveTo(vec![5.0, 7.0, 0.0])).unwrap();
    let (mut sample, mut last, mut bend) = (Vec::new(), 0.0f64, 0.0f64);
    // 1.2 s along at 2.5 m/s, 2.5 s to speed up and 0.25 s of jerk, and the shaper's half second: 4.4 s.
    sim.run(6.0, |s| {
        sample.clear();
        s.sample(&mut sample);
        bend = bend.max(sample[top].abs());
        if s.time() > 5.0 {
            last = last.max(sample[sway].abs());
        }
    });
    assert!(bend > 2e-3, "the mast bends by {bend} m as it speeds up");
    last
}

/// The shaper, which follows the mast's frequency with the lift carriage's height, leaves a third of the sway at most, and
/// what the fork may miss its bay by is kept with a margin.
#[test]
fn the_shaped_travel_leaves_the_mast_at_rest() {
    let (shaped, plain) = (rings(true), rings(false));
    assert!(shaped < plain / 3.0 && shaped < 0.5e-3, "shaped {shaped} m, plain {plain} m");
}

/// The mast's stress drawn along it: with its top 3.81039 mm forwards 3 E u e / H^2 = 3 x 2.1e11 x 3.81039e-3 x 0.15 / 81 =
/// 4.44546 MPa at its foot, falling in a straight line to none at the top, pressed on the side it leans to.
#[test]
fn the_masts_stress_is_drawn_along_it() {
    let c = crane();
    let q = [2.0, 4.0, 0.0, 3.81039e-3];
    let mut scene = Scene::default();
    c.scene(&q, &[0.0; 3], &[0.0; 3], &mut scene);
    c.stresses(Moving { q: &q, qd: &[0.0; 4], qdd: &[0.0; 4], force: &[0.0; 4], push: [0.0; 3] }, &mut scene.parts);
    let mast: Vec<_> = scene.parts.iter().filter(|p| p.id == "mast").collect();
    for (i, part) in mast.iter().enumerate() {
        let Shape::Segment { to, .. } = part.shape else { panic!() };
        let forwards = part.strip(to).0[2][0];
        for (end, s) in part.stress.as_ref().unwrap().ends.iter().zip([i, i + 1]) {
            let by_hand = -4.445_46e6 * (1.0 - s as f64 / mast.len() as f64);
            assert!((end[2] * forwards - by_hand).abs() < 1e3, "{end:?} {by_hand}");
        }
    }
}
