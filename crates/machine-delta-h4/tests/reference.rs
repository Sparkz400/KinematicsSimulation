//! The four-arm delta's rigid, loss-free dynamics against an independent reference: a Lagrangian in the arm angles and
//! the places of the plate's two parts, the carriage and the tool's turn, 14 coordinates joined by 10 constraints with
//! multipliers (`reference/lagrange_reference.py`). The crate has the arm angles alone, through its Jacobian.

use machine_delta_h4::{H4, lossless_config};
use sim_core::Machine;

/// Motor torques (`feedforward_torque_moving`) at 60 random poses, turns, speeds and accelerations in the working range
/// against the Lagrangian's, to 1e-8 of the largest torque at each state, with lumped forearms and with rods.
#[test]
fn h4_inverse_dynamics_matches_the_lagrangian() {
    let reference: Vec<Vec<f64>> = include_str!("../reference/inverse_dynamics.csv")
        .lines()
        .filter(|l| !l.starts_with(['#', 'x']))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(reference.len(), 60);
    for (rods, column) in [(false, 12), (true, 16)] {
        let mut cfg = lossless_config();
        for (effect, on) in [("joint_elasticity", false), ("amplifier_compliance", false), ("forearm_inertia", rods)] {
            cfg.set_text(&format!("effects.{effect} = {on}")).unwrap();
        }
        let m = H4::new(&cfg).unwrap();
        for row in &reference {
            let mut ours = [0.0; 4];
            m.feedforward_torque_moving(&row[..4], &row[4..8], &row[8..12], &mut ours);
            let theirs = &row[column..column + 4];
            let scale = theirs.iter().fold(0.0f64, |m, t| m.max(t.abs()));
            for k in 0..4 {
                sim_core::testkit::record_check(
                    &format!("rods {rods}, motor {k} torque, N m"),
                    theirs[k],
                    ours[k],
                    1e-8 * scale,
                );
                assert!(
                    (ours[k] - theirs[k]).abs() <= 1e-8 * scale,
                    "rods {rods}, state {:?}: motor {k} {} N m against {} N m",
                    &row[..12],
                    ours[k],
                    theirs[k]
                );
            }
        }
    }
}
