use super::*;
use std::f64::consts::{PI, TAU};

#[test]
fn geneva_drive_passes_the_standard_suite() {
    sim_core::testkit::run_standard_suite(&GENEVA_DRIVE);
}
#[test]
fn cam_indexer_passes_the_standard_suite() {
    sim_core::testkit::run_standard_suite(&CAM_INDEXER);
}

/// The Geneva drive with the table shaft the hand calculations here take, 2e5 N m/rad. The shipped one has 8e5 since
/// 13 December 2026, stiff enough that its ring stays within the tolerance and has no settling time to check.
fn hand_geneva() -> sim_core::Config {
    let mut cfg = hand_config(&GENEVA_DRIVE);
    cfg.set_text("table.stiffness_nm_rad = 200000.0").unwrap();
    cfg
}

fn geneva(n: usize) -> Indexer {
    let mut cfg = hand_geneva();
    cfg.set_text(&format!("indexer.stations = {n}")).unwrap();
    Indexer::from_config(&cfg, false).unwrap()
}

/// Largest phi' and |phi''| over the index, on a grid of 200001 points.
fn peaks(ix: &Indexer) -> (f64, f64) {
    (0..=200_000).map(|i| -ix.half + 2.0 * ix.half * i as f64 / 200_000.0).fold((0.0f64, 0.0f64), |(v, a), x| {
        let [_, p1, p2] = ix.motion(x);
        (v.max(p1), a.max(p2.abs()))
    })
}

/// The Geneva wheel of n slots by hand. lambda = sin(pi / n). The pin is in a slot over 2 h = pi - 2 pi / n of the
/// crank's turn: the wheel moves over (n - 2) / (2 n) of it and dwells over (n + 2) / (2 n) (the "(n - 2) / (2 n)" one
/// sometimes reads as the dwell is the index's share): n = 4: 1/4 and 3/4; 6: 1/3, 2/3; 8: 3/8, 5/8.
/// Peak speed ratio at x = 0, lambda / (1 - lambda): 4: 0.70711 / 0.29289 = 2.41421; 6: 0.5 / 0.5 = 1; 8: 0.38268 /
/// 0.61732 = 0.61991. Peak acceleration ratio where cos(x) = sqrt(k^2 + 2) - k, k = (1 + lambda^2) / (4 lambda):
/// n = 4: k = 0.53033, cos x = 0.98005 (11.46 degrees), lambda (1 - lambda^2) sin x / (1 - 2 lambda cos x +
/// lambda^2)^2 = 0.70711 * 0.5 * 0.19875 / 0.11401^2 = 5.4070; n = 6: x = 22.90 degrees, 1.3496; n = 8: x = 31.64
/// degrees, 0.69976 (the textbooks' 5.41, 1.35, 0.700).
#[test]
fn the_geneva_s_dwell_share_and_peak_speed_and_acceleration_ratios_match_the_textbook() {
    for (n, moving, speed, acc) in
        [(4, 0.25, 2.414_213_56, 5.406_981), (6, 1.0 / 3.0, 1.0, 1.349_637), (8, 0.375, 0.619_914_40, 0.699_757)]
    {
        let ix = geneva(n);
        assert!((2.0 * ix.half / TAU - moving).abs() < 1e-12, "{n}");
        assert!((1.0 - 2.0 * ix.half / TAU - (n as f64 + 2.0) / (2.0 * n as f64)).abs() < 1e-12, "{n}");
        // In the dwell the wheel stands, a station on per turn.
        let after = ix.motion(ix.half + 0.1);
        assert_eq!([after[1], after[2]], [0.0, 0.0]);
        assert!((after[0] - TAU / n as f64).abs() < 1e-12 && ix.motion(-ix.half - 0.1)[0].abs() < 1e-12);
        assert!((ix.motion(ix.half + TAU + 0.1)[0] - 2.0 * TAU / n as f64).abs() < 1e-12);
        let (v, a) = peaks(&ix);
        assert!((v - speed).abs() < 1e-8, "{n}: {v}");
        assert!((a - acc).abs() < 1e-5, "{n}: {a}");
        // The wheel's angle is continuous into and out of the dwell, and phi' is the slope of phi.
        let x = 0.3;
        let slope = (ix.motion(x + 1e-6)[0] - ix.motion(x - 1e-6)[0]) / 2e-6;
        assert!((slope - ix.motion(x)[1]).abs() < 1e-8);
        assert!((ix.motion(ix.half - 1e-12)[0] - TAU / n as f64).abs() < 1e-9);
    }
}

/// At the pin's entry the wheel is at rest (phi' = cos(x) - lambda = 0 at cos(h) = sin(pi / n) = lambda) but its
/// acceleration jumps from 0 to lambda (1 - lambda^2) cos(pi / n) / cos^4(pi / n) = tan(pi / n): 1 for n = 4, 0.57735 for
/// n = 6. The shipped wheel at 60 turns a minute (theta' = 2 pi): J_t = 0.03 + 0.4 + 3 * 0.2^2 = 0.55 kg m^2, its torque
/// steps to 0.55 * 0.57735 * 39.4784 = 12.536 N m, the pin's force on the slot (r = C cos(pi / n) = 0.12 * 0.86603 =
/// 0.103923 m) to 120.63 N; the crank's torque J phi' phi'' theta'^2 stays 0.
#[test]
fn the_geneva_s_acceleration_jumps_at_the_pin_s_entry_and_the_torque_on_the_wheel_with_it() {
    let ix = Indexer::from_config(&hand_geneva(), false).unwrap();
    let w = TAU;
    let before = ix.loads(-ix.half - 1e-9, w, 0.0);
    let after = ix.loads(-ix.half + 1e-9, w, 0.0);
    assert_eq!(before, [0.0, 0.0]);
    assert!((ix.motion(-ix.half + 1e-9)[2] - (PI / 6.0).tan()).abs() < 1e-7);
    assert!((after[0] - 12.536).abs() < 1e-3, "{after:?}");
    assert!((after[1] - 120.63).abs() < 1e-2, "{after:?}");
    let (mut mass, mut bias) = ([0.0], [0.0]);
    ix.dynamics(&[-ix.half + 1e-9], &[w], &mut mass, &mut bias);
    assert!(bias[0].abs() < 1e-6 && (mass[0] - 0.01).abs() < 1e-12, "{bias:?} {mass:?}");
    // Leaving, the acceleration falls from -tan(pi / n) to 0: the step that sets the table ringing.
    assert!((ix.motion(ix.half - 1e-9)[2] + (PI / 6.0).tan()).abs() < 1e-7);
}

/// The modified sine (VDI 2143): peak acceleration 4 pi^2 / (4 + pi) = 39.4784 / 7.14159 = 5.52796 at u = 1/8, peak speed
/// 4 pi / (4 + pi) = 1.75960 at u = 1/2; continuous in s, s', s'' at 1/8 and 7/8, 0 to 1, no acceleration at the ends.
#[test]
fn the_modified_sine_s_peak_acceleration_is_5_53_and_its_peak_speed_1_76() {
    let [s0, v0, a0] = modified_sine(0.0);
    let [s1, v1, a1] = modified_sine(1.0);
    assert!(s0.abs() < 1e-15 && (s1 - 1.0).abs() < 1e-15 && v0.abs() < 1e-15 && v1.abs() < 1e-15);
    assert!(a0.abs() < 1e-14 && a1.abs() < 1e-12);
    assert!((modified_sine(0.125)[2] - 5.527_957).abs() < 1e-6);
    assert!((modified_sine(0.5)[1] - 1.759_603).abs() < 1e-6);
    assert!((modified_sine(0.5)[0] - 0.5).abs() < 1e-15);
    for u in [0.125, 0.875] {
        let (a, b) = (modified_sine(u - 1e-12), modified_sine(u + 1e-12));
        for k in 0..3 {
            assert!((a[k] - b[k]).abs() < 1e-9, "{u} {k}");
        }
    }
    let peak = (0..=100_000).map(|i| modified_sine(i as f64 / 100_000.0)[2].abs()).fold(0.0, f64::max);
    assert!((peak - 5.527_957).abs() < 1e-6);
}

/// The shipped cam indexer: a station (60 degrees, 1.0472 rad) over 120 degrees of the cam (2.0944 rad): peak phi'' =
/// 1.047198 * 5.527957 / 2.094395^2 = 1.319707, peak phi' = 1.0472 * 1.75960 / 2.0944 = 0.87980; against the six-slot Geneva's
/// 1.3496 and 1.0, over the same third of the turn.
#[test]
fn the_cam_indexer_s_peaks_are_the_modified_sine_s_over_its_index_angle() {
    let ix = Indexer::from_config(&hand_config(&CAM_INDEXER), true).unwrap();
    let (v, a) = peaks(&ix);
    assert!((v - 0.879_802).abs() < 1e-6, "{v}");
    assert!((a - 1.319_707).abs() < 1e-5, "{a}");
    assert_eq!(ix.motion(-ix.half - 1e-9)[2], 0.0);
    assert!(ix.motion(-ix.half + 1e-9)[2].abs() < 1e-6);
}

/// The table's ring after an index at 60 turns a minute: the table side (0.4 + 3 * 0.2^2 = 0.52 kg m^2) twists against
/// the wheel the cam holds, w_n = sqrt(2e5 / 0.52) = 620.17 rad/s, zeta 0.03. The Geneva's step of -tan(pi / 6)
/// theta'^2 = -22.794 rad/s^2 at the exit leaves the table's twist ringing by 22.794 / 620.17^2 = 5.927e-5 rad (the
/// entry's step has died by exp(-0.03 * 620 / 3) = 0.002 by then): 11.9 um at 0.2 m, beyond the 10 um tolerance (5e-5
/// rad) for ln(5.94 / 5) / (0.03 * 620.17) = 9.26 ms by the envelope (5.94e-5 rad as the ring works it out, the
/// entry's step on top). On the twist itself the last peak beyond 5e-5 is the one half a period (pi / w_d = 5.07 ms) on,
/// 5.94e-5 * exp(-0.03 pi) = 5.40e-5, and it falls under 5e-5 0.6 ms after it: 5.68 ms, the twist's own settling (9.26
/// ms by the envelope, 8.94 ms by a blend of the two, before). The modified sine ends without a step in acceleration, with its
/// jerk s''' = 16 pi^3 / (4 + pi) = 69.466: phi''' theta'^3 = 69.466 * 1.047198 / 2.094395^3 * 248.050 = 1964.1 rad/s^3
/// leaves j / w_n^3 = 1964.1 / 2.3853e8 = 8.23e-6 rad, 1.6 um: within the tolerance when the index ends.
#[test]
fn the_geneva_leaves_the_table_ringing_by_its_acceleration_step_and_the_cam_indexer_does_not() {
    let wheel = Indexer::from_config(&hand_geneva(), false).unwrap();
    let a = wheel.residual(TAU);
    assert!((a / 5.927e-5 - 1.0).abs() < 0.03, "{a}");
    let t = wheel.settling_time(TAU);
    assert!((t - 0.00568).abs() < 0.0003, "{t}");
    // Twice as fast: four times the step, its envelope ln(4 * 5.927 / 5) / 18.605 = 83.7 ms; the twist's own last time
    // beyond the band is up to a period (10.1 ms) earlier: 81.20 ms by RK4 (`the_settling_time_is_the_twist_s_own_...`).
    assert!((wheel.settling_time(2.0 * TAU) - 0.0812).abs() < 0.003, "{}", wheel.settling_time(2.0 * TAU));
    let cam = Indexer::from_config(&hand_config(&CAM_INDEXER), true).unwrap();
    // Its largest twist after the index is within a half period of the ring's end: between 8.23e-6 and 8.23e-6
    // exp(-0.03 pi) = 7.50e-6 rad (7.75e-6 by RK4, `the_settling_time_is_the_twist_s_own_...`).
    let ring = cam.residual(TAU);
    assert!((7.50e-6 * 0.99..=8.23e-6 * 1.01).contains(&ring), "{ring}");
    assert_eq!(cam.settling_time(TAU), 0.0);
}

/// The cam's pressure angle by hand, shipped cam indexer (r_p 0.08 m, R_c 0.10 m, J_t = 0.02 + 0.4 + 3 * 0.2^2 = 0.54 kg m2):
/// in the middle of the index phi' = (2 pi / 6) * (4 pi / (4 + pi)) / (2 pi / 3) = 2 pi / (4 + pi) = 0.87980, so tan(alpha)
/// = 0.08 * 0.87980 / 0.10 = 0.70384, cos(alpha) = 0.81775 (alpha = 35.1 degrees). At theta'' = 100 rad/s2 (phi'' = 0 there)
/// the wheel's torque is 0.54 * 0.87980 * 100 = 47.509 N m, along the tangent 47.509 / 0.08 = 593.9 N, along the normal
/// 593.9 / 0.81775 = 726.2 N. Without the key the force stays 593.9 N.
#[test]
fn the_cam_s_pressure_angle_raises_the_contact_force_by_one_over_its_cosine() {
    let ix = Indexer::from_config(&hand_config(&CAM_INDEXER), true).unwrap();
    assert!((ix.pressure_angle(0.0).to_degrees() - 35.1).abs() < 0.05, "{}", ix.pressure_angle(0.0).to_degrees());
    let [torque, force] = ix.loads(0.0, 0.0, 100.0);
    assert!((torque - 47.509).abs() < 0.01 && (force - 726.2).abs() < 0.5, "{torque} {force}");
    let mut cfg = hand_config(&CAM_INDEXER);
    cfg.set_text("indexer.cam_radius_m = 1e9").unwrap();
    let flat = Indexer::from_config(&cfg, true).unwrap().loads(0.0, 0.0, 100.0)[1];
    assert!((flat - 593.9).abs() < 0.1, "{flat}");
    // The Geneva has no cam: no angle, and no change.
    assert_eq!(geneva(6).pressure_angle(0.0), 0.0);
    // At 60 turns a minute (theta'' = 0) the peak moves to where phi'' and the angle together are largest, u = 0.84696
    // in the deceleration: |phi''| / cos(alpha) = 1.34716 against phi'' 1.31970 at u = 7/8 (both on a grid of 1e5 by
    // hand), 0.54 * 39.478 / 0.08 times them: 358.99 N against 351.67 N, 2.08 % more (the shipped cam cycle's verdict
    // moves from 352.5 to 359.8 N, the segment cycle's from 888.8 to 906.3 N, of 2000).
    let peak = |ix: &Indexer| {
        (0..=100_000)
            .map(|i| ix.loads(-ix.half + 2.0 * ix.half * i as f64 / 1e5, TAU, 0.0)[1].abs())
            .fold(0.0, f64::max)
    };
    let flat = Indexer::from_config(&cfg, true).unwrap();
    assert!((peak(&ix) - 358.99).abs() < 0.01 && (peak(&flat) - 351.67).abs() < 0.01, "{} {}", peak(&ix), peak(&flat));
}

/// effects.table_twist: the mass matrix of the doc comment by hand at the middle of the index (J_d 0.012, J_w 0.02, J_s =
/// 0.4 + 0.12 = 0.52, J_t = 0.54, phi' = 0.87980): M00 = 0.012 + 0.54 * 0.77405 = 0.42999, M01 = 0.52 * 0.87980 = 0.45750,
/// M11 = 0.52; phi'' = 0 there, so no speed terms. The joint's spring is 2e5 N m/rad and its damper 2 * 0.03 * sqrt(2e5 *
/// 0.52) = 19.35 N m s/rad, and the state has the joint's angle and speed beyond the rigid machine's.
#[test]
fn the_table_twist_is_a_joint_of_its_own_with_the_matrix_of_the_two_inertias() {
    let mut cfg = hand_config(&CAM_INDEXER);
    cfg.set_text("effects.table_twist = true").unwrap();
    let ix = Indexer::from_config(&cfg, true).unwrap();
    let (mut mass, mut bias) = ([0.0; 4], [0.0; 2]);
    ix.dynamics(&[0.0, 0.0], &[3.0, 0.0], &mut mass, &mut bias);
    for (got, want) in mass.iter().zip([0.42999, 0.45750, 0.45750, 0.52]) {
        assert!((got - want).abs() < 2e-5, "{mass:?}");
    }
    assert!(bias.iter().all(|b| b.abs() < 1e-9), "{bias:?}");
    let (k, c) = ix.passive_joints()[0];
    assert!((k - 2e5).abs() < 1e-6 && (c - 19.35).abs() < 0.01, "{k} {c}");
    // Off, the machine has no such joint; on, two more states.
    let on = (CAM_INDEXER.build)(&cfg).ok().unwrap();
    let off = (CAM_INDEXER.build)(&hand_config(&CAM_INDEXER)).ok().unwrap();
    assert_eq!(on.state_len(), off.state_len() + 2);
    assert!(Indexer::from_config(&hand_config(&CAM_INDEXER), true).unwrap().passive_joints().is_empty());
    // The cam turns the wheel alone, the shaft's k x + c x' on it: at theta'' = 100 rad/s2 with x = 1e-4, x' = 0, J_w a_w
    // - k x = 0.02 * 87.980 - 20 = -18.240 N m (J_t a_w = 47.509 N m with the twist held, as the rigid plan sees it).
    let mut out = Vec::new();
    ix.signals(&[0.0, 1e-4], &[0.0, 0.0], &[100.0, 0.0], &[0.0], &mut out);
    assert!((out[3] + 18.240).abs() < 1e-3, "{out:?}");
    out.clear();
    ix.signals(&[0.0], &[0.0], &[100.0], &[0.0], &mut out);
    assert!((out[3] - 47.509).abs() < 1e-3, "{out:?}");
}

/// The twist joint in the machine, rigid and elastic chains, lossless and with the payload: it rests at zero (the
/// standard static hold), the standard energy and loss budgets close (its damper's power the row `power.table_twist`,
/// its spring's energy elastic), its signal is `table.twist`. The mode by hand: in the dwell (phi' = 0) the joint is
/// free of the driver, J_s x'' = -k x - c x', w_n = sqrt(2e5 / 0.52) = 620.17 rad/s, zeta 0.03: a twist of 1e-4 rad
/// rings at w_d = 619.89 rad/s (period 10.136 ms) and its peaks fall by exp(-2 pi 0.03 / sqrt(1 - 0.03^2)) = 0.82814
/// a period. Both on a shaft of 2e5 N m/rad: the Geneva drive's config has 8e5 since 13 December 2026, whose mode
/// (1240 rad/s) the standard budgets, stepped at the base step without the config's four substeps, lose 0.29 % of
/// over 10 s to RK4's own damping (it goes as (w h)^6: 64 times that of 2e5); the simulation steps four times finer.
#[test]
fn the_table_twist_rings_at_its_mode_by_hand_and_its_budgets_close_rigid_and_elastic() {
    for (entry, cam) in [(&GENEVA_DRIVE, false), (&CAM_INDEXER, true)] {
        for elastic in [false, true] {
            let mut cfg = lossless_config(entry);
            cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
            cfg.set_text("table.stiffness_nm_rad = 200000.0").unwrap();
            cfg.set_text("effects.table_twist = true").unwrap();
            let m = (entry.build)(&cfg).ok().unwrap();
            let ids: Vec<String> = m.signal_infos().iter().map(|s| s.id.to_string()).collect();
            for id in ["table.twist", "power.table_twist"] {
                assert!(ids.iter().filter(|i| *i == id).count() == 1, "{id} in {ids:?}");
            }
            assert!(!ids.iter().any(|i| i.starts_with("swing.") || i == "power.payload_swing"), "{ids:?}");
            sim_core::testkit::static_hold(m.as_ref());
            sim_core::testkit::energy_conservation(m.as_ref());
            sim_core::testkit::loss_budget(m.as_ref());
            // From the middle of a dwell (theta = pi), the twist let go at 1e-4 rad.
            let (mut s, mut hold) = (Vec::new(), vec![0.0; 1]);
            m.equilibrium(&[PI], &mut s, &mut hold);
            let at = if elastic { 5 } else { 3 };
            s[at] = 1e-4;
            let mut rk = sim_core::Rk4::new(s.len());
            let h = 62.5e-6 / 4.0;
            let (mut t, mut last, mut ups, mut peaks) = (0.0, 1e-4, Vec::new(), Vec::new());
            let mut slope = 0.0;
            while t < 0.06 {
                rk.step(|y, out| m.derivatives(y, &hold, out), &mut s, h);
                t += h;
                let x = s[at];
                if last < 0.0 && x >= 0.0 {
                    ups.push(t - h * x / (x - last));
                }
                if slope > 0.0 && x < last {
                    peaks.push(last);
                }
                (slope, last) = (x - last, x);
            }
            let period = (ups[ups.len() - 1] - ups[0]) / (ups.len() - 1) as f64;
            let fall = (peaks[peaks.len() - 1] / peaks[0]).powf(1.0 / (peaks.len() - 1) as f64);
            assert!((period / 10.136e-3 - 1.0).abs() < 1e-4, "{} {cam} {elastic}: period {period}", entry.id);
            assert!((fall / 0.82814 - 1.0).abs() < 1e-4, "{} {cam} {elastic}: fall {fall}", entry.id);
        }
    }
}

/// The ring beside the dynamics against the joint: the Geneva at 60 turns a minute under its cam with the twist as a
/// joint (the shipped, elastic chain) leaves the table ringing after an index by what `residual` works out beside at
/// that speed, 5.93e-5 rad (by hand in the test above): its amplitude sqrt(x^2 + ((x' + zeta w_n x) / w_d)^2) at the
/// first sample of the dwell, where the table's speed is the twist's x'. The run: 5.930e-5 against 5.940e-5 beside.
#[test]
fn the_geneva_s_ring_as_a_joint_is_the_ring_worked_out_beside() {
    let mut cfg = hand_geneva();
    cfg.set_text("cam.run = true").unwrap();
    cfg.set_text("effects.table_twist = true").unwrap();
    let mut sim = sim_components::Sim::new(&GENEVA_DRIVE, &cfg).unwrap();
    sim.command(sim_components::Command::StartCycle).unwrap();
    sim.run(1.6, |_| {});
    let at = |id: &str| sim.signal_index(id).unwrap();
    let (twist, speed, theta) = (at("table.twist"), at("table.speed"), at("joint.1.position"));
    let ix = Indexer::from_config(&cfg, false).unwrap();
    let (w, zeta) = ix.mode;
    let wd = w * (1.0 - zeta * zeta).sqrt();
    let dwell = |x: f64| (x + ix.half).rem_euclid(TAU) >= 2.0 * ix.half;
    let mut out = Vec::new();
    let (mut moving, mut ring) = (false, None);
    while ring.is_none() {
        sim.step();
        out.clear();
        sim.sample(&mut out);
        if moving && dwell(out[theta]) {
            ring = Some((out[twist].hypot((out[speed] + zeta * w * out[twist]) / wd), out[theta]));
        }
        moving = !dwell(out[theta]);
        assert!(sim.time() < 4.0);
    }
    let (ring, x) = ring.unwrap();
    let beside = ix.residual(TAU);
    assert!((ring / beside - 1.0).abs() < 0.01, "joint {ring} rad, beside {beside} rad (at {x} rad)");
}

/// effects.table_twist among the machine's modes (`Machine::modes`: the app's marks, `identify`, a shaper following its
/// mode k; it listed the gearbox's alone). In the dwell (theta = pi, phi' = 0) the twist is free of the driver: w_n =
/// sqrt(2e5 / 0.52) = 620.17 rad/s, 98.704 Hz, zeta 0.03 (c = 2 zeta sqrt(k J_s) over 2 sqrt(k J_s)), the lowest, so
/// `resonance_hz` too; beside it the gearbox's two-mass mode as without the twist, with the gearbox's damper c = 5 N m
/// s/rad: zeta = c / (2 sqrt(k mu)) = c w / (2 k), mu = k / w^2 (reported 0 before).
#[test]
fn the_table_twist_is_among_the_modes_with_its_damping() {
    let mut cfg = hand_config(&CAM_INDEXER);
    let off = (CAM_INDEXER.build)(&cfg).ok().unwrap().modes(&[PI]);
    cfg.set_text("effects.table_twist = true").unwrap();
    let m = (CAM_INDEXER.build)(&cfg).ok().unwrap();
    let on = m.modes(&[PI]);
    assert!(off.len() == 1 && on.len() == 2, "{off:?} {on:?}");
    let gear = 5.0 * TAU * off[0].hz / (2.0 * 35752.6);
    assert!((off[0].damping / gear - 1.0).abs() < 1e-9, "{off:?} against zeta {gear}");
    let twist = (2e5f64 / 0.52).sqrt() / TAU;
    assert!((on[0].hz / twist - 1.0).abs() < 1e-6 && (on[0].damping - 0.03).abs() < 1e-6, "{on:?} against {twist} Hz");
    assert!((on[1].hz / off[0].hz - 1.0).abs() < 1e-9 && (on[1].damping / gear - 1.0).abs() < 1e-9, "{on:?} {off:?}");
    assert_eq!(m.resonance_hz(&[PI]), Some(on[0].hz));
}

/// The frame momentum (effects.base_compliance) by hand, in the middle of the index (theta = 0) at theta' = 2 rad/s with
/// the rotor's spin 0.01 N m s. Geneva of six slots: phi' = lambda / (1 - lambda) = 1, the table side (wheel 0.03, table
/// 0.4, six parts of 0.5 kg at 0.2 m: 0.55 kg m^2) 1.1 N m s about +y, the crank (0.01 kg m^2) and the rotor against it,
/// 1.1 - 0.02 - 0.01 = 1.07. With the table's twist turning at 0.5 rad/s on top the table and parts (0.52) turn at 2.5:
/// 0.03 * 2 + 0.52 * 2.5 - 0.03 = 1.33. The cam indexer's modified sine over 120 degrees: phi' = (pi / 3) 1.759603 /
/// (2 pi / 3) = 0.879802, 0.54 * 0.879802 * 2 = 0.950186 about +y, its shaft (0.012 kg m^2) square to it, 0.024 + 0.01
/// = 0.034 about z. The parts sit evenly round the table: no momentum, their first moment at its centre, 3 kg.
#[test]
fn the_frame_momentum_is_the_hand_calculated_one() {
    let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9);
    let mut cfg = hand_geneva();
    let f = Indexer::from_config(&cfg, false).unwrap().frame_momentum(&[0.0], &[2.0], &[0.01]).unwrap();
    assert!(near(f.angular, [0.0, 1.07, 0.0]) && near(f.linear, [0.0; 3]), "{f:?}");
    assert!(near(f.first_moment, [0.0; 3]) && (f.mass - 3.0).abs() < 1e-12, "{f:?}");
    cfg.set_text("effects.table_twist = true").unwrap();
    let f = Indexer::from_config(&cfg, false).unwrap().frame_momentum(&[0.0, 0.0], &[2.0, 0.5], &[0.01]).unwrap();
    assert!(near(f.angular, [0.0, 1.33, 0.0]), "{f:?}");
    let f = Indexer::from_config(&hand_config(&CAM_INDEXER), true)
        .unwrap()
        .frame_momentum(&[0.0], &[2.0], &[0.01])
        .unwrap();
    assert!((f.angular[1] - 0.950186).abs() < 1e-6 && (f.angular[2] - 0.034).abs() < 1e-12, "{f:?}");
    // Its first moment moves at its momentum with the twist too (`frame_momentum_moves_its_first_moment`; the standard
    // suite's runs without it).
    sim_core::testkit::frame_momentum_moves_its_first_moment((GENEVA_DRIVE.build)(&cfg).ok().unwrap().as_ref());
}

/// A table damped to zeta 1 or over has no ring, and its settling time was NaN (w_d = 0 or imaginary). The free decay
/// from a twist of 1 (rate 0) with the tolerance at 0.01, w_n = 620.17 rad/s: x(t) = e^(-sigma t) (cosh qt + sigma / q
/// sinh qt), q = w_n sqrt(zeta^2 - 1). zeta = 1: (1 + w t) e^(-w t) = 0.01 at w t = 6.6386 (7.6386 * 0.0013091 = 0.0100),
/// t = 10.704 ms. zeta = 2: sigma = 1240.34, q = 1074.2, slow exponent sigma - q = 166.1 /s with the slow mode's weight
/// (1 + sigma / q) / 2 = 1.077: 1.077 e^(-166.1 t) = 0.01 at t = 28.2 ms (28.161 ms with the fast mode's tail). Neither
/// swings past its start, so the largest twist is the start's.
#[test]
fn a_table_damped_critically_or_over_settles_by_its_own_decay_not_nan() {
    for (zeta, ms) in [(1.0, 10.704), (2.0, 28.161)] {
        let mut ix = geneva(6);
        ix.mode = (620.17, zeta);
        ix.tolerance = 0.01;
        let (peak, t) = ix.decay(1.0, 0.0);
        assert!((peak - 1.0).abs() < 1e-12 && (t * 1e3 / ms - 1.0).abs() < 2e-3, "zeta {zeta}: {peak} {t}");
    }
}

/// The Geneva's ring above at zeta 1: 5.927e-5 rad at the exit's acceleration step with no rate, so the largest twist
/// is that; it is beyond the 5e-5 rad tolerance until (1 + u) e^-u = 5 / 5.927 = 0.8436, u = 0.70, 1.13 ms.
#[test]
fn the_geneva_s_ring_at_critical_damping_is_its_exit_step_and_finite_over_it() {
    let mut ix = Indexer::from_config(&hand_geneva(), false).unwrap();
    ix.mode.1 = 1.0;
    let (a, t) = (ix.residual(TAU), ix.settling_time(TAU));
    assert!((a / 5.927e-5 - 1.0).abs() < 0.06, "{a}");
    assert!((t * 1e3 / 1.13 - 1.0).abs() < 0.2, "{t}");
    ix.mode.1 = 2.0;
    assert!(ix.residual(TAU).is_finite() && ix.settling_time(TAU).is_finite());
}

/// The settling time is the twist's own: its last time beyond the tolerance after the index, at light damping as well.
/// Reference of its own: RK4 in steps of 2e-7 s on x'' + 2 zeta w_n x' + w_n^2 x = -phi''(theta) theta'^2 through the
/// whole index from rest (theta from -h to h at the driver's speed, steps ending on its ends, where the Geneva's
/// acceleration jumps), then on the free decay for 0.1 s; its last time with |x| beyond 5e-5 rad after the index's end
/// and its largest |x| there. Geneva at 60 a minute (w_n = 620.17 rad/s): settling 40.90, 5.673, 0.912, 0.971, 1.109
/// ms at zeta 0.01, 0.03, 0.1, 0.3, 0.7 (the review's RK4 got the same). At zeta 0.03 by hand: the last peak beyond 5e-5
/// rad is half a period after the index's end, 5.94e-5 exp(-0.03 pi) = 5.40e-5, under 5e-5 0.6 ms after it, 5.68 ms;
/// the envelope's ln(5.94 / 5) / (0.03 w_n) = 9.26 ms and the blend of the two (8.94 ms), shipped before, are not the
/// twist's. At twice the speed, zeta 0.03: 81.20 ms (this RK4; 83.7 ms by the envelope, 81.44 by the blend). The cam
/// indexer's ring stays within the band (settling 0); its largest twist after the index is the residual, which lies
/// up to a half period on (`decay` looked 1 / w_n = 1.6 ms on, less than the quarter period, 2.5 ms).
#[test]
fn the_settling_time_is_the_twist_s_own_last_time_beyond_the_tolerance() {
    let geneva = [
        (0.01, TAU, 40.90e-3),
        (0.03, TAU, 5.673e-3),
        (0.1, TAU, 0.912e-3),
        (0.3, TAU, 0.971e-3),
        (0.7, TAU, 1.109e-3),
    ];
    let cases = geneva.map(|(z, s, t)| (false, z, s, t)).into_iter().chain([(false, 0.03, 2.0 * TAU, 81.20e-3)]);
    for (cam, zeta, speed, hand) in cases.chain([(true, 0.03, TAU, 0.0)]) {
        let mut ix = Indexer::from_config(&if cam { hand_config(&CAM_INDEXER) } else { hand_geneva() }, cam).unwrap();
        let (w, tolerance, half) = (ix.mode.0, ix.tolerance, ix.half);
        ix.mode.1 = zeta;
        let steps = (2.0 * half / speed / 2e-7).round() as usize;
        let h = 2.0 * half / speed / steps as f64;
        let acc = |t: Option<f64>, x: f64, v: f64| {
            let force = t.map_or(0.0, |t| -ix.motion(-half + speed * t)[2] * speed * speed);
            force - 2.0 * zeta * w * v - w * w * x
        };
        let rk4 = |t: Option<f64>, x: f64, v: f64, h: f64| {
            let mid = t.map(|t| t + h / 2.0);
            let (k1x, k1v) = (v, acc(t, x, v));
            let (k2x, k2v) = (v + h / 2.0 * k1v, acc(mid, x + h / 2.0 * k1x, v + h / 2.0 * k1v));
            let (k3x, k3v) = (v + h / 2.0 * k2v, acc(mid, x + h / 2.0 * k2x, v + h / 2.0 * k2v));
            let (k4x, k4v) = (v + h * k3v, acc(t.map(|t| t + h), x + h * k3x, v + h * k3v));
            (x + h / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x), v + h / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v))
        };
        let (mut x, mut v) = (0.0, 0.0);
        for i in 0..steps {
            (x, v) = rk4(Some(i as f64 * h), x, v, h);
        }
        let (mut peak, mut last) = (x.abs(), 0.0);
        let (h, mut t) = (2e-7, 0.0);
        while t < 0.1 {
            (x, v) = rk4(None, x, v, h);
            t += h;
            peak = peak.max(x.abs());
            if x.abs() > tolerance {
                last = t;
            }
        }
        let (a, s) = (ix.residual(speed), ix.settling_time(speed));
        assert!((s - last).abs() <= 2e-3 * last, "zeta {zeta}: settling {s} against RK4 {last}");
        assert!((last - hand).abs() <= 2e-3 * hand, "zeta {zeta}: RK4 {last} against {hand}");
        assert!((a / peak - 1.0).abs() < 2e-3, "zeta {zeta}: residual {a} against RK4 {peak}");
    }
}

/// The ring's figures run on through zeta = 1. They took the envelope sqrt(x^2 + ((x' + zeta w x) / w_d)^2) below it,
/// which grows without bound as w_d -> 0: at the Geneva's 60 turns a minute 1.38e-4 rad at zeta 0.9, 1.35e-3 at 0.999,
/// 0.135 at 0.9999999 against 6.14e-5 at 1, settling 12.7 ms against 1.24 ms. By hand at zeta 1: the ring leaves x =
/// 6.140e-5 rad and x' = -6.673e-4 rad/s, b = x' + w x = 0.03741 rad/s, x(t) = (x + b t) e^(-w t) falls from its start
/// (b < w x), so the largest twist is x, under the 5e-5 rad tolerance where (6.140e-5 + 6.032e-5 u) e^-u = 5e-5, u = w t
/// = 0.767: 1.237 ms. Around it a reference of its own: RK4 on x'' + 2 zeta w x' + w^2 x = 0 from the ring's x and x'
/// in steps of 1e-7 s, its largest |x| and its last time beyond the tolerance.
#[test]
fn the_ring_s_figures_run_on_through_critical_damping() {
    let mut ix = Indexer::from_config(&hand_geneva(), false).unwrap();
    let (w, tolerance) = (ix.mode.0, ix.tolerance);
    for zeta in [0.9, 0.999, 0.9999999, 1.0, 1.001] {
        ix.mode.1 = zeta;
        let (x0, v0) = ix.ring(TAU).unwrap();
        let acc = |x: f64, v: f64| -2.0 * zeta * w * v - w * w * x;
        let (mut x, mut v, h, mut t) = (x0, v0, 1e-7, 0.0);
        let (mut peak, mut last) = (x0.abs(), 0.0);
        while t < 0.01 {
            let (k1x, k1v) = (v, acc(x, v));
            let (k2x, k2v) = (v + h / 2.0 * k1v, acc(x + h / 2.0 * k1x, v + h / 2.0 * k1v));
            let (k3x, k3v) = (v + h / 2.0 * k2v, acc(x + h / 2.0 * k2x, v + h / 2.0 * k2v));
            let (k4x, k4v) = (v + h * k3v, acc(x + h * k3x, v + h * k3v));
            x += h / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x);
            v += h / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
            t += h;
            peak = peak.max(x.abs());
            if x.abs() > tolerance {
                last = t;
            }
        }
        let (a, s) = (ix.residual(TAU), ix.settling_time(TAU));
        assert!(
            (a / peak - 1.0).abs() < 0.01 && (s / last - 1.0).abs() < 0.01,
            "zeta {zeta}: {a} {s} against {peak} {last}"
        );
        assert!((a / 6.14e-5 - 1.0).abs() < 0.01 && (s / 1.237e-3 - 1.0).abs() < 0.05, "zeta {zeta}: {a} {s}");
    }
}
