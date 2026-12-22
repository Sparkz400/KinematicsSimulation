//! The four-axis delta's rigid, loss-free dynamics against an independent reference: a Lagrangian in the arm angles,
//! the platform's place and the tool's turn, with the legs' constraints through multipliers
//! (`reference/lagrange_reference.py`), its shaft once as the crate has it and once as two tubes between cardan joints.

use machine_delta_d4::{Delta4, lossless_config};
use sim_core::Machine;

/// The reference's states, and its motor torques from `column` on beside the crate's (`feedforward_torque_moving`).
fn torques(rods: bool, column: usize) -> Vec<(Vec<f64>, [f64; 4], [f64; 4])> {
    let mut cfg = lossless_config();
    cfg.set_text("effects.joint_elasticity = false").unwrap();
    cfg.set_text(&format!("effects.forearm_inertia = {rods}")).unwrap();
    let m = Delta4::new(&cfg).unwrap();
    let rows: Vec<_> = include_str!("../reference/inverse_dynamics.csv")
        .lines()
        .filter(|l| !l.starts_with(['#', 'x']))
        .map(|l| {
            let row: Vec<f64> = l.split(',').map(|v| v.parse().unwrap()).collect();
            let mut ours = [0.0; 4];
            m.feedforward_torque_moving(&row[..4], &row[4..8], &row[8..12], &mut ours);
            (row[..12].to_vec(), row[column..column + 4].try_into().unwrap(), ours)
        })
        .collect();
    assert_eq!(rows.len(), 60);
    rows
}

/// The model as documented (the platform's share of the shaft's mass at the platform, its spin with the tool), to 1e-8
/// of the largest torque at each state, with lumped forearms and with rods.
#[test]
fn d4_inverse_dynamics_matches_the_lagrangian() {
    for (rods, column) in [(false, 12), (true, 16)] {
        for (state, theirs, ours) in torques(rods, column) {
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
                    "rods {rods}, state {state:?}: motor {k} {} N m against {} N m",
                    ours[k],
                    theirs[k]
                );
            }
        }
    }
}

/// What the lumped shaft leaves out, at the axes' full speed and acceleration: two swinging tubes that turn unevenly
/// between the cardan joints ask up to 0.458 N m less or more of an arm's motor (4.2 % of the largest arm torque,
/// 10.9 N m) and 5.3 mN m of the tool's (0.7 % of 0.722 N m).
#[test]
fn the_lumped_shaft_costs_little() {
    let (mut arm, mut tool) = (0.0f64, 0.0f64);
    for (_, theirs, ours) in torques(true, 20) {
        (0..3).for_each(|k| arm = arm.max((ours[k] - theirs[k]).abs()));
        tool = tool.max((ours[3] - theirs[3]).abs());
    }
    sim_core::testkit::record_check("shaft as bodies, arm motors, N m", 0.458, arm, 0.001);
    sim_core::testkit::record_check("shaft as bodies, tool motor, N m", 0.00527, tool, 0.00005);
    assert!((arm - 0.458).abs() < 0.001, "{arm}");
    assert!((tool - 0.00527).abs() < 0.00005, "{tool}");
}
