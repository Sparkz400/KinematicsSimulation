//! The planar delta against hand calculations: kinematics, holding torques, an inertia torque, the working range's
//! edge, the cycle's time and verdicts.

use super::*;
use sim_core::Scene;
use sim_netlist::linkage::{M2, V2, mul, norm};

const G: f64 = 9.80665;
use sim_components::{Command, Sim};

fn delta(edits: &[&str]) -> Delta2 {
    let mut cfg = ENTRY.config();
    for e in edits {
        cfg.set_text(e).unwrap();
    }
    Delta2::new(&cfg).unwrap()
}

#[track_caller]
fn close(a: f64, b: f64, tolerance: f64, what: &str) {
    sim_core::testkit::record_check(what, b, a, tolerance * b.abs().max(1e-12));
    assert!((a - b).abs() <= tolerance * b.abs().max(1e-12), "{what}: {a} against {b} by hand");
}

#[test]
fn the_planar_delta_passes_the_standard_suite() {
    sim_core::testkit::run_standard_suite(&ENTRY);
}

/// Forward of inverse is the pose to 1e-12 m over a grid of the working range in steps of 10 mm, and the Jacobian is
/// the derivative of the forward kinematics, by central differences of 1e-6 rad, to 1e-7 m/rad.
#[test]
fn the_kinematics_round_trip_and_the_jacobian_is_the_derivative_of_the_forward_kinematics() {
    let d = delta(&[]);
    let mut tried = 0;
    for i in 0..=80 {
        for k in 0..=48 {
            let p = [-0.4 + 0.01 * i as f64, -0.877 + 0.01 * k as f64];
            if d.unreachable(&p, 0.0).is_some() {
                continue;
            }
            tried += 1;
            let t = d.legs().inverse(p).unwrap();
            let back = d.legs().forward(t).unwrap();
            for a in 0..2 {
                assert!((back[a] - p[a]).abs() < 1e-12, "{p:?} back as {back:?}");
            }
            let jac = d.legs().jacobian(t, p).unwrap();
            let h = 1e-6;
            for c in 0..2 {
                let (mut up, mut down) = (t, t);
                up[c] += h;
                down[c] -= h;
                let (pu, pd) = (d.legs().forward(up).unwrap(), d.legs().forward(down).unwrap());
                for r in 0..2 {
                    assert!((jac[r][c] - (pu[r] - pd[r]) / (2.0 * h)).abs() < 1e-7, "{p:?}: J[{r}][{c}]");
                }
            }
        }
    }
    assert!(tried > 2500, "{tried} poses");
}

/// The arm angle where the half-angle equation's leading coefficient vanishes. Leg 0 solves a cos t + b sin t + c = 0
/// with a = -2 L_a (x - e), b = 2 L_a z, c = (x - e)^2 + z^2 + L_a^2 - L_b^2; c = a where (x - e + L_a)^2 + z^2 = L_b^2,
/// and the half-angle root (-b - sqrt d) / (c - a) is then 0 / 0 (sqrt d = |b| = -b below the base): NaN before.
/// Legs of binary-exact lengths e = 0.25, L_a = 0.5, L_b = 1.25 at the plate (0.5, -1.0): x - e + L_a = 0.75 and
/// 0.75^2 + 1^2 = 1.25^2, so a = c = -0.25 exactly, b = -1, d = 1, and the elbows-out root is tan(t / 2) =
/// (a + c) / (sqrt d - b) = -1/4: cos t = 15/17, sin t = -8/17 (check: -0.25 15/17 + 8/17 - 0.25 = 0). On the D2's own
/// legs (e = 0.1, L_a = 0.4, L_b = 0.7) the plate (0.12, -0.56) has 0.42^2 + 0.56^2 = 0.7^2, c = a to rounding. Both
/// round trip through `forward` to 1e-12 m.
#[test]
fn the_inverse_is_exact_where_the_half_angle_equations_leading_coefficient_vanishes() {
    let legs = Legs::new(0.25, 0.5, 1.25);
    let t = legs.inverse([0.5, -1.0]).unwrap();
    assert!((t[0] - 2.0 * (-0.25f64).atan()).abs() < 1e-15, "{t:?}");
    assert!((t[0].cos() - 15.0 / 17.0).abs() < 1e-15 && (t[0].sin() + 8.0 / 17.0).abs() < 1e-15, "{t:?}");
    let d = delta(&[]);
    for (legs, p) in [(&legs, [0.5, -1.0]), (d.legs(), [0.12, -0.56])] {
        let t = legs.inverse(p).unwrap();
        let back = legs.forward(t).unwrap();
        assert!((back[0] - p[0]).abs() < 1e-12 && (back[1] - p[1]).abs() < 1e-12, "{p:?}: {t:?} gives {back:?}");
    }
}

/// The arm angle at the centre, from the leg's own equation solved by halving: (e + L_a cos t)^2 + (z + L_a sin t)^2 =
/// L_b^2, and the plate's height per arm angle when both turn together: differentiating that, dz/dt = -L_a cos t +
/// (e + L_a cos t) L_a sin t / (z + L_a sin t), half of it per arm.
fn centre_by_hand(d: &Delta2, z: f64) -> (f64, f64) {
    let (e, la, lb) = (d.legs().e, d.legs().la, d.legs().lb);
    let f = |t: f64| (e + la * t.cos()).powi(2) + (z + la * t.sin()).powi(2) - lb * lb;
    let (mut lo, mut hi) = (-60f64.to_radians(), 90f64.to_radians());
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if f(lo) * f(mid) <= 0.0 { hi = mid } else { lo = mid }
    }
    let t = 0.5 * (lo + hi);
    let dz = -la * t.cos() + (e + la * t.cos()) * la * t.sin() / (z + la * t.sin());
    (t, dz / 2.0)
}

/// Static hold at the centre, 100 mm below the top: the plate's weight shares out evenly. By hand (default config):
/// e = 0.1 m, t = 1.4290 degrees, dz/dt per arm = -0.20503 m/rad, m_nt = 1.0 + 5 + 2 (1/3) 0.6 = 6.4 kg, m_LG =
/// 1.2 * 0.2 + 0.4 (0.4 + 1/3 0.6) = 0.480 kg m for the inertia (a rod's thirds). The weight splits a forearm half and half (a rod's
/// mass is at its middle): m_LG,w = 1.2 * 0.2 + 0.4 (0.4 + 0.3) = 0.520 kg m, m_w = 1.0 + 5 + 0.6 = 6.6 kg. Each gearbox
/// holds -(g m_LG,w cos t) + m_w g dz/dt = -5.098 - 13.270 = -18.368 N m (negative: the arm is held up), the motor
/// that over 20: -0.9184 N m.
#[test]
fn the_holding_torque_at_the_centre_is_the_plates_weight_shared_out_and_the_arms_own() {
    let d = delta(&["effects.torque_ripple = false"]);
    let z = -0.5;
    let (t, dz) = centre_by_hand(&d, z);
    let (m_nt, m_lg) = (1.0 + 5.0 + 0.6 / 3.0 * 2.0, 1.2 * 0.2 + 0.4 * (0.4 + 0.6 / 3.0));
    close(m_nt, d.m_nt(), 1e-12, "m_nt");
    close(m_lg, d.arm_moment(), 1e-12, "m_LG");
    let (m_lg_w, m_w) = (1.2 * 0.2 + 0.4 * (0.4 + 0.3), 1.0 + 5.0 + 0.6);
    let by_hand = -G * m_lg_w * t.cos() + m_w * G * dz;
    println!(
        "centre: t = {:.4} deg, dz/dt per arm {dz:.5} m/rad, holding {by_hand:.4} N m at each gearbox",
        t.to_degrees()
    );
    let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
    d.equilibrium(&[0.0, z], &mut state, &mut torque);
    for k in 0..2 {
        close(state[k], t, 1e-9, "arm angle");
        close(torque[k], by_hand / 20.0, 1e-4, "motor torque");
    }
    assert!((t.to_degrees() - 1.4290).abs() < 1e-3 && (by_hand + 18.368).abs() < 0.002, "{by_hand} N m");
}

/// The forearms are rods: their momentum and first moment are their mass at their middles, as their weight is, whatever
/// share of their inertia the lumped model puts at the elbow. Along a motion the potential energy changes as -g . dc/dt
/// (`testkit::weight_is_at_the_first_moment`), and at the centre 100 mm below the top 0.1 kg more on each forearm pair
/// moves the first moment by 0.1 kg times the sum of the rods' middles (elbow at +-(R + L_a cos t), -L_a sin t, plate
/// joint at +-r, z): x cancels, z = 0.1 (z - L_a sin t) = 0.1 (-0.5 - 0.4 sin 1.4290 deg) = -0.050998 kg m. With the
/// inertia's share 2/3 at the elbow it took 0.2 (2/3 (-0.009976) + 1/3 (-0.5)) = -0.034664 kg m.
#[test]
fn the_forearms_momentum_and_first_moment_are_at_their_middles() {
    let lumped = "effects.forearm_inertia = false";
    for (rods, share) in [
        ("effects.forearm_inertia = true", "mass.forearm_elbow_share = 0.6667"),
        (lumped, "mass.forearm_elbow_share = 0.6667"),
        (lumped, "mass.forearm_elbow_share = 0.5"),
    ] {
        sim_core::testkit::weight_is_at_the_first_moment(&delta(&[rods, share]));
        let z = -0.5;
        let moment = |m: &str| {
            let d = delta(&[rods, share, m]);
            let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
            d.equilibrium(&[0.0, z], &mut state, &mut torque);
            d.frame_momentum(&state).unwrap().first_moment
        };
        let (a, b) = (moment("mass.forearm_pair_kg = 0.6"), moment("mass.forearm_pair_kg = 0.7"));
        let d = delta(&[]);
        let (t, _) = centre_by_hand(&d, z);
        let by_hand = 0.1 * (z - d.legs().la * t.sin());
        close(b[2] - a[2], by_hand, 1e-9, "the first moment's height per 0.1 kg of forearm");
        assert!((b[0] - a[0]).abs() < 1e-12 && (by_hand + 0.050998).abs() < 1e-6, "{by_hand}");
    }
}

/// Static hold at the edge, x = 0.4 m, 100 mm below the top: by the Jacobian's transpose with the Jacobian from central
/// differences of the forward kinematics (not the machine's own), tau_k = -g m_LG,w cos t_k + m_w g dz/dt_k (weights
/// as above), at each gearbox. The arm on the far side (arm 2, at 62.5 degrees) carries little: -25.73 N m on arm 1
/// (at -29.7 degrees), -4.06 N m on arm 2 (by hand with the script of the hand calculation, the same sum).
#[test]
fn the_holding_torque_at_the_edge_is_the_weight_through_the_jacobians_transpose() {
    let d = delta(&["effects.torque_ripple = false"]);
    let p = [0.4, -0.5];
    let t = d.legs().inverse(p).unwrap();
    let (m_lg, m_w) = (1.2 * 0.2 + 0.4 * (0.4 + 0.3), 1.0 + 5.0 + 0.6);
    let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
    d.equilibrium(&p, &mut state, &mut torque);
    let mut by_hand = [0.0; 2];
    for k in 0..2 {
        let (mut up, mut down) = (t, t);
        up[k] += 1e-6;
        down[k] -= 1e-6;
        let dz = (d.legs().forward(up).unwrap()[1] - d.legs().forward(down).unwrap()[1]) / 2e-6;
        by_hand[k] = -G * m_lg * t[k].cos() + m_w * G * dz;
        close(torque[k] * 20.0, by_hand[k], 1e-6, "gearbox torque");
    }
    println!("edge: {by_hand:?} N m at {:?} degrees", t.map(f64::to_degrees));
    assert!((by_hand[0] + 25.73).abs() < 0.01 && (by_hand[1] + 4.06).abs() < 0.01, "{by_hand:?}");
    // The rigid model held there stays put; so does the elastic one.
    for elastic in [false, true] {
        let d = delta(&[&format!("effects.joint_elasticity = {elastic}")]);
        let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
        d.equilibrium(&p, &mut state, &mut torque);
        let mut rates = vec![0.0; d.state_len()];
        d.derivatives(&state, &torque, &mut rates);
        assert!(rates.iter().all(|r| r.abs() < 1e-6), "elastic {elastic}: {rates:?}");
    }
}

/// A vertical acceleration of 10 m/s^2 at the centre, 500 mm down: the arms turn together, t'' = a / (2 dz/dt per arm)
/// = -24.387 rad/s^2. I_b = 0.064 + 0.16 (0.4 + 1/3 0.6) = 0.160 kg m^2, m_nt = 6.4 kg, and the rods' coupling
/// m_c = 0.1 kg between each elbow, which moves by e' = L_a (-sin t, -cos t) = (-0.0100, -0.3999) m/rad (its x outwards), and the
/// plate. At the arm I_b t'' + m_nt a dz/dt = -3.902 - 13.122, the elbow's m_c a e'_z = -0.400 and the plate's
/// m_c (2 e'_z t'') dz/dt = -0.400: -17.824 N m; at the motor over 20 plus the rotor's own (1.7 + 0.70) 1e-4 * 20 * t'' =
/// -0.1171: -1.0083 N m (lumped, 2/3 at the elbow: -1.0073 N m; the SP+ 100's 0.70 kg cm2 at the input).
/// The feedforward says so, and the rigid model given that torque accelerates the plate at 10 m/s^2 with no sideways part.
#[test]
fn a_vertical_acceleration_at_the_centre_takes_the_hand_calculated_inertia_torque() {
    let d = delta(&[
        "effects.joint_friction = false",
        "effects.motor_friction = false",
        "effects.torque_ripple = false",
        "effects.gearbox_efficiency = false",
        "effects.joint_elasticity = false",
    ]);
    let z = -0.5;
    let (t, dz) = centre_by_hand(&d, z);
    let i_b = 0.064 + 0.16 * (0.4 + 0.6 / 3.0);
    close(i_b, d.arm_inertia(), 1e-12, "I_b");
    let acc = 10.0 / (2.0 * dz);
    let elbow = -0.4 * t.cos();
    let at_arm = i_b * acc + d.m_nt() * 10.0 * dz + 0.1 * (10.0 * elbow + 2.0 * elbow * acc * dz);
    let at_motor = at_arm / 20.0 + (1.7e-4 + 7.0e-5) * 20.0 * acc;
    println!("t'' = {acc:.3} rad/s^2, {at_arm:.4} N m at the arm, {at_motor:.4} N m at the motor");
    let (mut moving, mut still) = ([0.0; 2], [0.0; 2]);
    d.feedforward_torque(&[0.0, z], &[0.0, 10.0], &mut moving);
    d.feedforward_torque(&[0.0, z], &[0.0; 2], &mut still);
    for k in 0..2 {
        close(moving[k] - still[k], at_motor, 1e-6, "inertia torque");
    }
    assert!((at_motor + 1.0083).abs() < 1e-4, "{at_motor}");
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    d.equilibrium(&[0.0, z], &mut state, &mut hold);
    let mut rates = vec![0.0; d.state_len()];
    d.derivatives(&state, &moving, &mut rates);
    let (_, j) = d.pose([state[0], state[1]]);
    let plate = mul(&j, [rates[2], rates[3]]);
    assert!(plate[0].abs() < 1e-9 && (plate[1] - 10.0).abs() < 1e-9, "{plate:?}");
}

/// Sideways by 10 m/s^2 at the centre, 500 mm down, from rest, with the forearms the slender rods they are: Newton and Euler
/// for each body. t = 1.4290 degrees; arm 1's elbow is at (0.499876, -0.009975) m, its forearm runs u = (-0.499876, -0.490025) m to
/// the plate. The rod keeps its length, u . (a_p - a_e) = 0, with a_e = t'' (-0.009975, -0.399876): t''_1 = -24.8774 rad/s^2, and arm
/// 2 turns the other way. Along the plate's coordinates the rods' virtual power takes 2 m_fb/3 more than the plate's 6 kg and
/// m_c = m_fb/6 = 0.1 kg of each elbow's own acceleration (0.2482 m/s^2): 6.4 x 10 + 2 x 0.1 x 0.2482 = 64.050 N, through the plate's
/// 0.20098 m per rad of arm 1: -12.8729 N m. The arm with elbow and a third of the rod, 0.128 t'' = -3.1843; the rod's elbow end
/// m_c (2 x 0.16 t'' + a . e') = -0.8061. Together -16.8632 N m, over 20 and with the rotor's 2.4e-4 x 20 t'' = -0.1194:
/// **-0.96257 N m** (the lumped model said -1.00138, 4 % more).
#[test]
fn a_sideways_acceleration_at_the_centre_takes_the_rods_inertia_worked_out_by_hand() {
    let torque = |rods: bool| {
        let d = delta(&[&format!("effects.forearm_inertia = {rods}"), "effects.joint_elasticity = false"]);
        let (mut moving, mut still) = ([0.0; 2], [0.0; 2]);
        d.feedforward_torque(&[0.0, -0.5], &[10.0, 0.0], &mut moving);
        d.feedforward_torque(&[0.0, -0.5], &[0.0; 2], &mut still);
        [moving[0] - still[0], moving[1] - still[1]]
    };
    let (rods, lumped) = (torque(true), torque(false));
    close(rods[0], -0.962574, 2e-5, "arm 1, rods");
    close(rods[1], 0.962574, 2e-5, "arm 2, rods");
    close(lumped[0], -1.001383, 2e-5, "arm 1, lumped");
}

/// The working range's edge at a height, by hand: the bottom is the arc through both edges, 250 mm below the top, and
/// the centre, 477 mm below: radius r = (0.4^2 + 0.227^2) / (2 * 0.227) = 0.465923 m about z_c = -0.4 - 0.477 + r =
/// -0.411077 m. At z = -0.8 the edge is at |x| = sqrt(r^2 - (z - z_c)^2) = 0.256560 m; at z = -0.6, above the edges'
/// height (-0.65), it is the half width, 0.4 m.
#[test]
fn the_edge_of_the_working_range_at_a_height_is_where_the_bottom_arc_cuts_it() {
    let d = delta(&[]);
    let r = (0.4f64 * 0.4 + 0.227 * 0.227) / (2.0 * 0.227);
    let z_c = -0.4 - 0.477 + r;
    let edge = (r * r - (-0.8 - z_c).powi(2)).sqrt();
    assert!((edge - 0.256560).abs() < 1e-6, "{edge}");
    for side in [1.0, -1.0] {
        assert_eq!(d.unreachable(&[side * (edge - 1e-5), -0.8], 0.0), None);
        assert_eq!(d.unreachable(&[side * (edge + 1e-5), -0.8], 0.0), Some("error-delta-outside-envelope"));
        assert_eq!(d.unreachable(&[side * 0.4, -0.6], 0.0), None);
        assert_eq!(d.unreachable(&[side * 0.40001, -0.6], 0.0), Some("error-delta-outside-envelope"));
    }
    // The top, and the bottom at the centre.
    assert_eq!(d.unreachable(&[0.0, -0.39999], 0.0), Some("error-delta-outside-envelope"));
    assert_eq!(d.unreachable(&[0.0, -0.87699], 0.0), None);
    assert_eq!(d.unreachable(&[0.0, -0.87701], 0.0), Some("error-delta-outside-envelope"));
}

/// Targets the delta cannot go to are refused with the reason: outside the band, below the bottom arc, in reach but
/// beyond an arm's stop (arm 2 at 62.5 degrees at the edge), out of reach of a shorter forearm (L_a + L_b = 0.85 m
/// against 0.883 m from the folded shoulder to the bottom's centre), and above the condition number (1.23 at the edge).
#[test]
fn targets_outside_the_working_range_are_refused_with_their_reason() {
    let mut sim = Sim::new(&ENTRY, &ENTRY.config()).unwrap();
    let refused = |sim: &mut Sim, p: [f64; 2]| sim.command(Command::MoveTo(p.to_vec())).err().map(|e| e.key);
    assert_eq!(refused(&mut sim, [0.45, -0.5]), Some("error-target-out-of-range"));
    assert_eq!(refused(&mut sim, [0.4, -0.75]), Some("error-delta-outside-envelope"));
    assert_eq!(refused(&mut sim, [0.0, -0.45]), None);
    assert_eq!(delta(&["joint.max_angle_deg = 60.0"]).unreachable(&[0.4, -0.5], 0.0), Some("error-delta-joint-stop"));
    assert_eq!(
        delta(&["geometry.forearm_m = 0.45"]).unreachable(&[0.0, -0.877], 0.0),
        Some("error-delta-out-of-reach")
    );
    let d = delta(&["workspace.max_condition_number = 1.2"]);
    assert_eq!(d.unreachable(&[0.4, -0.5], 0.0), Some("error-delta-singularity"));
    assert_eq!(d.unreachable(&[0.0, -0.5], 0.0), None);
}

/// The Adept cycle's time in the plane, against the S-curve by hand, at 3 m/s, 50 m/s^2 and 2500 m/s^3 along x and z,
/// the D3's limits and lengths: the 305 mm traverse t = d/v + v/a + a/j = 0.18167 s, the 25 mm lift 4 (d / (2 j))^(1/3)
/// = 0.068399 s. On the 1 ms profile cycle: 4 * 69 + 2 * 182 + 4 * 2 + 2 * (35 + 1) = 720 cycles, 0.720 s.
#[test]
fn the_adept_cycle_takes_the_hand_calculated_time() {
    let (v, a, j): (f64, f64, f64) = (3.0, 50.0, 2500.0);
    let traverse = 0.305 / v + v / a + a / j;
    let lift = 4.0 * (0.025 / (2.0 * j)).cbrt();
    let mut sim = Sim::new(&ENTRY, &ENTRY.config()).unwrap();
    let load = sim_components::analysis::analyse_cycle_with(&mut sim, false).unwrap();
    let cycles = |t: f64| (t / 1e-3 - 1e-9).ceil();
    let ticked = 4.0 * (cycles(lift) + 2.0) + 2.0 * (cycles(traverse) + 2.0) + 2.0 * (35.0 + 1.0 - 2.0);
    println!("Adept cycle 25/305/25 in the plane: {:.4} s simulated, {ticked} cycles by hand", load.duration);
    assert!((load.duration - ticked * 1e-3).abs() < 1e-9 && ticked == 720.0, "{} s, {ticked} cycles", load.duration);
}

/// The default cycle passes every verdict, the singularity check among them: the cycle's highest condition number from
/// the signal, between the 1.02 of the centre and the 1.11 of the pick and place poses by hand (1.136 simulated, with
/// the lifts' tops), against the rating 5. A rating of 1.05 fails it.
#[test]
fn the_default_cycle_passes_its_verdicts() {
    let cfg = ENTRY.config();
    let load = sim_components::analysis::analyse_cycle_with(&mut Sim::new(&ENTRY, &cfg).unwrap(), false).unwrap();
    let verdicts = sim_components::analysis::verdicts(&cfg, &load).unwrap();
    let failed: Vec<_> = verdicts.iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
    let peak = load.condition_peak.unwrap();
    let v = verdicts.iter().find(|v| v.check == "singularity").unwrap();
    assert!(v.value == peak && v.limit == 5.0 && peak > 1.1 && peak < 1.2, "{v:?}");
    let mut tight = cfg.clone();
    tight.set_text("ratings.max_condition_number = 1.05").unwrap();
    assert!(
        !sim_components::analysis::verdicts(&tight, &load)
            .unwrap()
            .iter()
            .find(|v| v.check == "singularity")
            .unwrap()
            .ok
    );
}

/// The condition number of a matrix whose singular values are known: diag(1, 4) turned has 4.
#[test]
fn the_condition_number_is_the_ratio_of_the_singular_values() {
    let (c, s) = (0.6f64, 0.8f64);
    let m: M2 = [[c * 1.0, -s * 4.0], [s * 1.0, c * 4.0]];
    close(condition_number(&m), 4.0, 1e-12, "condition");
    close(condition_number(&[[2.0, 0.0], [0.0, 2.0]]), 1.0, 1e-12, "identity");
}

/// Held by constant torques (the holding torques of the pose), the stiffness of the potential gravity less torque
/// times angle, by second differences, in the symmetric mode (both arms together, the plate up and down) a + b and the
/// sideways mode a - b of [[a, b], [b, a]]. At the middle of the default range, 638.5 mm down: a + b = -3.778 N m/rad,
/// unstable; at 788.5 mm, the standard suite's middle, +7.428; a - b = 13.714 and 19.125, stable (by hand with a
/// script of the same potential, V = m_nt g z - g m_LG (sin t_1 + sin t_2), the forearms' weight a half at each end:
/// m_nt = 1 + 5 + 0.6 = 6.6 kg, m_LG = 1.2 * 0.2 + 0.4 (0.4 + 0.3) = 0.52 kg m; the plate from the two circles).
#[test]
fn the_vertical_mode_under_constant_torques_is_unstable_high_up() {
    let mut cfg = lossless_config();
    cfg.set_text("effects.joint_elasticity = false").unwrap();
    let m = Delta2::new(&cfg).unwrap();
    let stiffness = |z: f64| {
        let (mut s, mut hold) = (Vec::new(), [0.0; 2]);
        m.equilibrium(&[0.0, z], &mut s, &mut hold);
        let tau: Vec<f64> = hold.iter().map(|t| t * 20.0).collect();
        let at = |t: V2| {
            let mut st = s.clone();
            st[..2].copy_from_slice(&t);
            m.energy(&st) - (0..2).map(|k| tau[k] * t[k]).sum::<f64>()
        };
        let (t0, h) = ([s[0], s[1]], 1e-4);
        let second = |i: usize, j: usize| {
            let f = |a: f64, b: f64| {
                let mut t = t0;
                t[i] += a;
                t[j] += b;
                at(t)
            };
            (f(h, h) - f(h, -h) - f(-h, h) + f(-h, -h)) / (4.0 * h * h)
        };
        (second(0, 0) + second(0, 1), second(0, 0) - second(0, 1))
    };
    let ((up, side_up), (down, side_down)) = (stiffness(-0.6385), stiffness(-0.7885));
    println!("638.5 mm: {up:.3}, {side_up:.3}; 788.5 mm: {down:.3}, {side_down:.3} N m/rad");
    assert!((up + 3.778).abs() < 0.005 && (down - 7.428).abs() < 0.005, "{up} {down}");
    assert!((side_up - 13.714).abs() < 0.005 && (side_down - 19.125).abs() < 0.005, "{side_up} {side_down}");
}

/// The feedforward with the speed is the rigid, loss-free model's torque: given it at a pose where the plate moves at
/// (2, -1) m/s, the model accelerates the plate at the asked (10, -20) m/s^2 (to 1e-9 m/s^2), the velocity term
/// included. Without the speed it misses by that term's effect, here more than 1 m/s^2.
#[test]
fn the_feedforward_with_the_speed_gives_the_asked_acceleration() {
    let d = delta(&[
        "effects.joint_friction = false",
        "effects.motor_friction = false",
        "effects.gearbox_drag = false",
        "effects.torque_ripple = false",
        "effects.gearbox_efficiency = false",
        "effects.joint_elasticity = false",
    ]);
    let (p, v, a) = ([0.2, -0.6], [2.0, -1.0], [10.0, -20.0]);
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    d.equilibrium(&p, &mut state, &mut hold);
    d.set_tool_velocity(&mut state, &v);
    let plate = |torque: &[f64]| {
        let mut rates = vec![0.0; d.state_len()];
        d.derivatives(&state, torque, &mut rates);
        let t = [state[0], state[1]];
        let (_, j) = d.pose(t);
        let bend = d.legs().velocity_term(t, p, [state[2], state[3]], v).unwrap();
        let along = mul(&j, [rates[2], rates[3]]);
        [along[0] + bend[0], along[1] + bend[1]]
    };
    let (mut moving, mut still) = ([0.0; 2], [0.0; 2]);
    d.feedforward_torque_moving(&p, &v, &a, &mut moving);
    d.feedforward_torque(&p, &a, &mut still);
    let (with, without) = (plate(&moving), plate(&still));
    assert!((0..2).all(|i| (with[i] - a[i]).abs() < 1e-9), "{with:?}");
    assert!((without[0] - a[0]).hypot(without[1] - a[1]) > 1.0, "{without:?}");
    d.feedforward_torque_moving(&p, &[0.0; 2], &a, &mut moving);
    assert!((0..2).all(|k| (moving[k] - still[k]).abs() < 1e-12));
}

/// The setpoint at rest is where the motors stand; the plate's weight twists the gearboxes and sits them at a side of
/// their backlash. `setpoint_slack` (`rest_sag`) is 0.340 mm with the SP+ 100 (the same grid: twist, half the
/// lost-motion band and half the 2.25 arcmin either way, plus a tenth; 0.420 mm by hand with the NRB080's stiffness and
/// 1 arcmin before 14 November 2026, the new figure is `rest_sag`'s) and covers what the simulation shows after 0.5 s
/// at rest at six poses, at most 0.287 mm (at 0.3 m, 750 mm down); without backlash and with stiff gearboxes it is the
/// default 0.1 mm.
#[test]
fn the_setpoint_slack_covers_the_sag_at_rest() {
    let slack = delta(&[]).setpoint_slack();
    assert!((slack - 3.397e-4).abs() < 2e-6, "{slack}");
    let mut most = 0f64;
    for pose in [[0.4, -0.5], [0.0, -0.877], [0.1525, -0.525], [-0.4, -0.65], [0.3, -0.75], [0.2565, -0.8]] {
        let mut cfg = ENTRY.config();
        cfg.set_text(&format!("start.pose = {pose:?}")).unwrap();
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        sim.run(0.5, |_| {});
        let mut out = Vec::new();
        sim.sample(&mut out);
        let at = |id: &str| out[sim.signal_index(id).unwrap()];
        let off = ["x", "z"].map(|a| at(&format!("axis.{a}.position_setpoint")) - at(&format!("axis.{a}.position")));
        println!("{pose:?}: setpoint {:.3} mm off the tool", norm(off) * 1e3);
        most = most.max(norm(off));
    }
    assert!(most <= slack && slack <= 1.4 * most, "{most} m at rest, slack {slack} m");
    assert_eq!(delta(&["effects.gearbox_backlash = false", "gearbox.stiffness_nm_rad = 1e12"]).setpoint_slack(), 1e-4);
}

/// The slack is for where a path starts, not for where it goes: a line to x = 0.4014, 1.4 mm beyond the range's 0.4 m,
/// is refused as the move there is; one to 0.4 runs.
#[test]
fn a_path_may_not_use_the_setpoint_slack_away_from_its_start() {
    let mut sim = Sim::new(&ENTRY, &ENTRY.config()).unwrap();
    let line = |x: f64| sim_components::path::parse(&format!("line,{x},-0.5")).unwrap();
    assert_eq!(
        sim.command(Command::MoveTo(vec![0.4014, -0.5])).err().map(|e| e.key),
        Some("error-target-out-of-range")
    );
    for time_optimal in [false, true] {
        assert_eq!(sim.plan_path(&line(0.4014), time_optimal).err().map(|e| e.key), Some("error-path-range"));
        assert!(sim.plan_path(&line(0.4), time_optimal).is_ok());
    }
}

/// The scene draws the machine in the plane y = 0 and the collision bodies are the plate and the payload, where the
/// scene draws them: the plate's box centred on the tool at (x, 0, z).
#[test]
fn the_collision_bodies_are_the_plate_and_the_payload_at_the_tool() {
    let d = delta(&[]);
    let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
    d.equilibrium(&[0.1525, -0.525], &mut state, &mut torque);
    let bodies = d.collision_bodies(&state);
    assert_eq!(bodies.len(), 2);
    let (mut pos, mut vel) = ([0.0; 2], [0.0; 2]);
    d.tool_state(&state, &mut pos, &mut vel);
    assert!(
        (bodies[0].centre[0] - pos[0]).abs() < 1e-12
            && bodies[0].centre[1] == 0.0
            && (bodies[0].centre[2] - pos[1]).abs() < 1e-12
    );
    assert!((bodies[1].centre[2] - (pos[1] - 0.07)).abs() < 1e-12);
    let mut scene = Scene::default();
    d.scene(&state, &mut scene);
    assert_eq!(scene.parts.iter().filter(|p| p.id == "forearm").count(), 4);
}

/// Friction feedforward from the machine's own model (`steady_friction`), by hand, with the plate at x = 0, z = -0.6 m
/// going down at 0.5 m/s. Each arm (e = 0.1, L_a = 0.4, L_b = 0.7): 2 e L_a cos t + 2 z L_a sin t + e^2 + z^2 + L_a^2 -
/// L_b^2 = 0, elbow out t = 0.247441 rad, and t' = -(2 L_a sin t + 2 z) z' / (2 z L_a cos t - 2 e L_a sin t) =
/// 1.035169 rad/s. The joint: 0.3 tanh(t' / 0.01) + 0.05 t' = 0.351758 N m. The rotor at 20 t' = 20.70339 rad/s: 0.05
/// (the breakaway's Stribeck part exp(-(20.7 / 2)^2) nothing) + 2e-4 x 20.703 = 0.004141, and the gearbox's drag
/// 0.93 (20.703 / 314.159)^(2/3) = 0.151732: 0.205873 N m. The teeth lose nothing (the drag takes the catalogue's whole
/// loss, `GearDrag::tooth_efficiency`), so 0.205873 + 0.351758 / 20 = 0.223461 N m per arm. In a vertical cruise of the
/// shipped (elastic) delta at 0.5 m/s the velocity loops' integrators then carry almost nothing; without the
/// feedforward they carry the friction.
#[test]
fn the_machine_friction_feedforward_is_the_steady_friction_and_the_integrator_carries_nothing() {
    let m = (ENTRY.build)(&ENTRY.config()).unwrap();
    let mut out = [0.0; 2];
    m.steady_friction(&[0.0, -0.6], &[0.0, -0.5], &mut out);
    for f in out {
        assert!((f - 0.223461).abs() < 1e-5, "{out:?}");
    }
    let cruise = |model: bool| {
        let mut cfg = ENTRY.config();
        cfg.set_text("effects.friction_feedforward = true").unwrap();
        let source = if model { "machine" } else { "characteristic" };
        cfg.set_text(&format!("drive.friction_feedforward_model = \"{source}\"")).unwrap();
        cfg.set_text("start.pose = [0.0, -0.45]").unwrap();
        cfg.set_text("axis.z.max_velocity_m_s = 0.5").unwrap();
        let mut sim = Sim::new(&ENTRY, &cfg).unwrap();
        let at = sim.control.set_pos.clone();
        sim.command(Command::MoveTo(vec![at[0], -0.8])).unwrap();
        let (mut ff, mut integrator, mut n) = (0.0, 0.0, 0);
        sim.run(0.7, |s| {
            if s.time() > 0.15 && s.control.set_acc[1] == 0.0 && (s.control.set_vel[1] + 0.5).abs() < 1e-12 {
                n += 1;
                for k in 0..2 {
                    ff += s.control.drives[k].friction_ff;
                    integrator += s.control.drives[k].controller_torque;
                }
            }
        });
        assert!(n > 1000, "{n} samples in the cruise");
        (ff / (2 * n) as f64, integrator / (2 * n) as f64)
    };
    let ((ff, with), (_, without)) = (cruise(true), cruise(false));
    assert!(with.abs() < 0.03 * ff, "the integrators carry {with} N m of {ff}");
    assert!((without - with - ff).abs() < 0.03 * ff, "without: {without} N m, with {with}, of {ff}");
}
