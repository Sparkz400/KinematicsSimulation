use super::*;
use crate::tests::{judged, near, value};
use crate::{DUAL_SCARA, SCARA};

/// The arms of 0.5 m between their feet, mirrored: what the first reaches at (x, y) the second reaches at (x, -y), with the
/// opposite angles; and forward gives back what inverse was asked for.
#[test]
fn the_arms_are_each_others_mirror_image() {
    let m = assemble(&DUAL_SCARA.config()).unwrap().0;
    let tool: [f64; 8] = [0.35, 0.4, 0.1, 0.7, 0.35, -0.4, 0.1, -0.7];
    let mut q = [0.0; 8];
    assert!(m.inverse(&tool, &mut q));
    for (a, b) in [(0, 4), (1, 5), (3, 7)] {
        near(q[a], -q[b], 1e-12, "mirrored joints");
    }
    near(q[2], q[6], 1e-12, "quills");
    let mut back = [0.0; 8];
    m.forward(&q, &mut back);
    tool.iter().zip(back).for_each(|(a, b)| assert!((a - b).abs() < 1e-12, "{a}, {b}"));
}

/// Each arm is the SCARA of its own file: the masses it feels are that machine's at the same joints, the other arm adds none.
#[test]
fn each_arm_feels_the_scaras_own_mass_matrix() {
    let dual = assemble(&DUAL_SCARA.config()).unwrap().0;
    let mut cfg = SCARA.config();
    cfg.set_text("arm.payload_kg = 2.0").unwrap();
    cfg.set_text("arm.payload_inertia_kgm2 = [0.0029167, 0.0029167, 0.0025, 0.0, 0.0, 0.0]").unwrap();
    let ratios = cfg.f64s("arm.gear_ratios").unwrap();
    let mut arm = arm::assemble(&cfg, arm::chain(&cfg).unwrap(), ratios, 0).unwrap().0;
    let mut own = |loaded: bool| {
        arm.set_payload_attached(loaded);
        arm.set_payload_share(if loaded { 1.0 } else { 0.0 });
        let (mut mass, mut bias) = ([0.0; 16], [0.0; 4]);
        arm.dynamics(&[0.3, 0.8, 0.05, 0.4], &[1.0, -2.0, 0.1, 3.0], &mut mass, &mut bias);
        (mass, bias)
    };
    let ((first, h1), (second, h2)) = (own(true), own(false));
    let (mut both, mut h) = ([0.0; 64], [0.0; 8]);
    let (q, qd) = ([0.3, 0.8, 0.05, 0.4, 0.3, 0.8, 0.05, 0.4], [1.0, -2.0, 0.1, 3.0, 1.0, -2.0, 0.1, 3.0]);
    dual.dynamics(&q, &qd, &mut both, &mut h);
    h.iter().zip(h1.iter().chain(&h2)).for_each(|(a, b)| assert!((a - b).abs() < 1e-9, "{a}, by one arm {b}"));
    for r in 0..8 {
        for c in 0..8 {
            let own = match (r / 4, c / 4) {
                (0, 0) => first[r * 4 + c],
                (1, 1) => second[(r - 4) * 4 + c - 4],
                _ => 0.0,
            };
            assert!((both[r * 8 + c] - own).abs() < 1e-9, "{r}, {c}: {}, by one arm {own}", both[r * 8 + c]);
        }
    }
}

/// The shipped cycle lets one arm into the middle at a time and keeps them well apart; both at once bring the grippers to one
/// place, and the check of the machine's own parts tells it.
#[test]
fn arms_that_take_turns_keep_clear_and_arms_that_do_not_are_told() {
    let cfg = DUAL_SCARA.config();
    let (_, shipped) = judged(&DUAL_SCARA, &cfg);
    assert!(value(&shipped, "self-collision") > 0.1, "{}", value(&shipped, "self-collision"));
    assert!(shipped.iter().all(|v| v.ok));
    // Both to the middle, 0.10 m apart, where the flanges with their loads are wider.
    let mut both = cfg.clone();
    let segments = "cycle.segment = [{ target = [0.45, 0.05, 0.1, 0.0, 0.45, -0.05, 0.1, 0.0], dwell_s = 0.1, payload = true }, \
                    { target = [0.35, 0.5, 0.1, 0.0, 0.35, -0.5, 0.1, 0.0], dwell_s = 0.1, payload = true }]";
    both.set_text(segments).unwrap();
    let (_, told) = judged(&DUAL_SCARA, &both);
    let check = told.iter().find(|v| v.check == "self-collision").unwrap();
    assert!(!check.ok, "{} m", check.value);
}
