//! The arm's own numerics.

use super::*;

fn arm(cfg: &Config) -> Arm {
    assemble(cfg, chain(cfg).unwrap(), cfg.f64s("arm.gear_ratios").unwrap(), 0).unwrap().0
}

fn edited(default: &str, edits: &[&str]) -> Config {
    let mut cfg = Config::parse(default).unwrap();
    edits.iter().for_each(|e| cfg.set_text(e).unwrap());
    cfg
}

/// The bars' share of the mass matrix and the bias by finite differences of the bodies' own speeds (`Arm::bodies`): a
/// bar's Jacobian columns are its speeds at unit speed of one joint, and its accelerations at q'' = 0 the central
/// difference of its speeds at q' over the poses q -+ h q'.
fn by_differences(arm: &Arm, q: &[f64], qd: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let (all, h) = (q.len(), 1e-5);
    let bars = |q: &[f64], qd: &[f64]| arm.bodies(q, qd).split_off(arm.moving.len());
    let at = |s: f64| bars(&q.iter().zip(qd).map(|(q, v)| q + s * v).collect::<Vec<_>>(), qd);
    let (now, behind, ahead) = (at(0.0), at(-h), at(h));
    let columns: Vec<_> =
        (0..all).map(|j| bars(q, &(0..all).map(|c| f64::from(u8::from(c == j))).collect::<Vec<_>>())).collect();
    let (mut mass, mut bias) = (vec![0.0; all * all], vec![0.0; all]);
    for (b, bar) in now.iter().enumerate() {
        let m = bar.inertial.mass;
        let inertia = matmul(&matmul(&bar.rot, &bar.inertial.inertia), &transpose(&bar.rot));
        let rate = |x: V3, y: V3| -> V3 { std::array::from_fn(|i| (y[i] - x[i]) / (2.0 * h)) };
        let (a0, turning) = (rate(behind[b].velocity, ahead[b].velocity), rate(behind[b].spin, ahead[b].spin));
        let force = [m * a0[0], m * a0[1], m * (a0[2] + arm.g)];
        let moment = add(mul(&inertia, turning), cross(bar.spin, mul(&inertia, bar.spin)));
        for i in 0..all {
            let (vi, wi) = (columns[i][b].velocity, columns[i][b].spin);
            bias[i] += dot(vi, force) + dot(wi, moment);
            for j in 0..all {
                let (vj, wj) = (columns[j][b].velocity, columns[j][b].spin);
                mass[i * all + j] += m * dot(vi, vj) + dot(wi, mul(&inertia, wj));
            }
        }
    }
    (mass, bias)
}

/// The bars' closed-form share of the dynamics (`Arm::bar_dynamics`) is its finite differences': the palletiser's rod and
/// crank through its joint coupling, the same with the rod rocking (the crank at the joints without it), and a four-bar
/// of unequal links on a SCARA whose quill moves too. The share is what the dynamics have more than those of the arm with
/// weightless bars. Tolerance 1e-8 of the largest entry: the central difference's own error at h = 1e-5 s, h^2 / 6 of
/// the speeds' third derivative, is about 2e-11 s^2 x 100 m/s^4 beside accelerations of 10 m/s^2.
#[test]
fn the_bars_share_of_the_dynamics_is_its_finite_differences() {
    let four_bar = [
        "arm.four_bar_ground_on = 1",
        "arm.four_bar_ground_pin_m = [0.15, 0.06, 0.0]",
        "arm.four_bar_crank_on = 2",
        "arm.four_bar_crank_pin_m = [0.08, 0.0, 0.0]",
        "arm.four_bar_normal = [0.0, 0.0, 1.0]",
        "arm.four_bar_lengths_m = [0.2, 0.12]",
        "arm.four_bar_masses_kg = [0.5, 0.3]",
        "arm.four_bar_branch = 1",
    ];
    for (default, edits) in [
        (crate::PALLETISER.default_config, &[][..]),
        (crate::PALLETISER.default_config, &["effects.bar_rocking = true"][..]),
        (crate::SCARA.default_config, &four_bar[..]),
    ] {
        let cfg = edited(default, edits);
        let (arm, mut light) = (arm(&cfg), arm(&cfg));
        assert!(!arm.bars.is_empty());
        light.bars.iter_mut().for_each(|b| b.inertial = Inertial::default());
        let all = arm.ratios.len() + arm.passive_joints().len();
        let (at, speeds) = ([0.3, 0.2, -0.25, 0.4, 0.01, 0.02, -0.03], [0.9, -1.3, 1.1, 2.0, 0.2, -0.1, 0.3]);
        let (q, qd) = (&at[..all], &speeds[..all]);
        let run = |arm: &Arm| {
            let (mut mass, mut bias) = (vec![0.0; all * all], vec![0.0; all]);
            arm.dynamics(q, qd, &mut mass, &mut bias);
            (mass, bias)
        };
        let ((mass, bias), (mass_0, bias_0), (mass_d, bias_d)) = (run(&arm), run(&light), by_differences(&arm, q, qd));
        for (what, with, without, wanted) in [("M", mass, mass_0, mass_d), ("h", bias, bias_0, bias_d)] {
            let size = wanted.iter().chain(&with).fold(0.0f64, |m, v| m.max(v.abs()));
            assert!(wanted.iter().any(|v| v.abs() > 1e-3), "{edits:?}: no share");
            for (k, want) in wanted.iter().enumerate() {
                let got = with[k] - without[k];
                assert!((got - want).abs() < 1e-8 * size, "{edits:?} {what}[{k}]: {got}, by differences {want}");
            }
        }
    }
}

/// The links' stress without `effects.link_bending`, from the forces that hold and move the bodies: at every joint the moment
/// it stands for, over the section's modulus, has the joint's torque M q'' + h as its share about the joint's axis, on a
/// six-axis arm that swings all its joints with its payload; and between the link's ends the pull and the bending are the
/// tube's of `strength`'s section (`Section::of_round`: pi / 4 (D^2 - d^2), pi / 32 (D^4 - d^4) / D).
#[test]
fn a_links_stress_stands_for_the_joints_torque() {
    let mut arm = arm(&edited(crate::URDF_ARM.default_config, &["effects.link_bending = false"]));
    arm.set_payload_attached(true);
    let (q, qd, qdd) =
        ([0.3, -0.5, 0.9, 0.4, 0.7, -0.2], [1.0, -0.8, 1.2, 0.5, -1.5, 2.0], [3.0, 5.0, -4.0, 2.0, 6.0, -7.0]);
    let (mut mass, mut torque) = (vec![0.0; 36], vec![0.0; 6]);
    arm.dynamics(&q, &qd, &mut mass, &mut torque);
    (0..6).for_each(|i| torque[i] += (0..6).map(|j| mass[6 * i + j] * qdd[j]).sum::<f64>());
    let mut scene = Scene::default();
    arm.scene(&q, &[0.0; 6], &[0.0; 6], &mut scene);
    let moving = sim_components::chain::Moving { q: &q, qd: &qd, qdd: &qdd, force: &[0.0; 6], push: [0.0; 3] };
    arm.stresses(moving, &mut scene.parts);
    let frames = arm.chain.frames(&arm.full(&q));
    let mut judged = 0;
    for (body, part) in scene.parts.iter().filter(|p| p.id == "link").skip(1).enumerate() {
        let (Some(stress), Shape::Segment { to, .. }) = (&part.stress, &part.shape) else { continue };
        let (outer, wall) = (arm.tubes[body], arm.walls[body]);
        let modulus = std::f64::consts::PI / 32.0 * (outer.powi(4) - (outer - 2.0 * wall).powi(4)) / outer;
        let ([x, y, z], [_, bend_y, bend_z, twist]) = (part.strip(*to).0, stress.ends[0]);
        let moment = add(add(draw_scale(x, 2.0 * twist), draw_scale(y, -bend_z)), draw_scale(z, bend_y));
        let axis = mul(&frames[body].0, arm.chain.bodies[body].axis);
        let about = modulus * dot(moment, axis);
        assert!((about - torque[body]).abs() < 1e-3 * torque[body].abs().max(1.0), "{body}: {about} {}", torque[body]);
        judged += 1;
    }
    assert_eq!(judged, 4);
}

fn draw_scale(v: V3, by: f64) -> V3 {
    v.map(|v| v * by)
}
