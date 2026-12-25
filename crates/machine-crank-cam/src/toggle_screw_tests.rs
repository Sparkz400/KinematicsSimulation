//! The screw-driven toggle press by hand. The shipped geometry: links a = b = 0.15 m, the trunnion T = (0.32, -0.15) m from the
//! top pivot, the links stretched at 95 mm of the nut's travel q, so the nut is l = 0.225 m + q from T. The independent
//! numbers come from the knee where the circle of a about O meets that of l about T, the ram by Pythagoras and central
//! differences for the rates.

use super::*;
use sim_components::Sim;
use std::f64::consts::PI;

const DEAD_CENTRE: f64 = 0.095;

fn shipped(changes: &[&str]) -> Config {
    let mut cfg = crate::hand_config(&TOGGLE_PRESS_SCREW);
    for c in changes {
        cfg.set_text(c).unwrap();
    }
    cfg
}

fn press(changes: &[&str]) -> TogglePress {
    TogglePress::screw_from_config(&shipped(changes)).unwrap()
}

#[test]
fn screw_toggle_press_passes_the_standard_suite() {
    sim_core::testkit::run_standard_suite(&TOGGLE_PRESS_SCREW);
}

/// 21 mm before the dead centre l = 0.299 m, phi = 0.1404860, the ram 2 a (1 - cos phi) = 2.955582 mm up, x' = 0.2830365;
/// 85 mm before it, l = 0.235 m, phi = 0.6156138, 55.07426 mm, x' = 1.554132. At the dead centre phi = 0, phi' = -1 / a
/// = -6.666667 1/m, x' = 0, x'' = -(1 / a + 1 / b) = -13.333333 1/m, and the screw lies level and does not turn there:
/// alpha' = 0, alpha'' = -1 / (a e) = -20.833333 1/m^2.
#[test]
fn the_nut_moves_the_ram_as_the_hand_worked_triangle() {
    let p = press(&[]);
    for (before, phi, height, x1) in
        [(0.021, 0.1404860, 2.955582e-3, 0.2830365), (0.085, 0.6156138, 55.07426e-3, 1.554132)]
    {
        let q = DEAD_CENTRE - before;
        let pose = p.pose(q);
        assert!((pose.phi[0] - phi).abs() < 1e-7 && (0.3 - pose.x[0] - height).abs() < 1e-8, "{before}: {pose:?}");
        assert!((pose.x[1] - x1).abs() < 1e-6, "{before}: {pose:?}");
        let reach = (pose.knee[0] - 0.32).hypot(pose.knee[1] + 0.15);
        assert!((reach - 0.225 - q).abs() < 1e-12 && (pose.knee[0].hypot(pose.knee[1]) - 0.15).abs() < 1e-12);
        assert!((p.joint_at(0.3 - pose.x[0], true).unwrap() - q).abs() < 1e-9, "{before}");
        let h = 1e-6;
        let (lo, hi) = (p.pose(q - h), p.pose(q + h));
        for (of, name) in
            [((|p| p.phi) as fn(crate::toggle::Pose) -> [f64; 3], "phi"), (|p| p.x, "x"), (|p| p.swing, "alpha")]
        {
            let (lo, hi, at) = (of(lo), of(hi), of(pose));
            assert!(((hi[0] - lo[0]) / (2.0 * h) - at[1]).abs() < 1e-6 * at[1].abs().max(1.0), "{name}' at {before}");
            assert!(((hi[1] - lo[1]) / (2.0 * h) - at[2]).abs() < 1e-5 * at[2].abs().max(1.0), "{name}'' at {before}");
        }
    }
    let dc = p.pose(DEAD_CENTRE);
    assert!(dc.phi[0].abs() < 1e-12 && (dc.phi[1] + 6.6666667).abs() < 1e-6, "{dc:?}");
    assert!((dc.x[0] - 0.3).abs() < 1e-12 && dc.x[1].abs() < 1e-12 && (dc.x[2] + 13.3333333).abs() < 1e-6, "{dc:?}");
    assert!(dc.swing[1].abs() < 1e-12 && (dc.swing[2] + 20.8333333).abs() < 1e-6, "{dc:?}");
}

/// The screw turns against the way its nut goes (a right-hand thread, the nut held from turning by the knee:
/// theta = -2 pi q / lead about the way out). At the dead centre the screw lies level from the trunnion towards -x; the nut
/// going out at 0.1 m/s goes along -x, so motor, coupling and screw turn about +x at 2 pi 0.1 / 0.01 = 62.83185 rad/s, with
/// 1.7e-4 + 0.2e-4 + pi 7850 0.36 0.025^4 / 32 = 2.983757e-4 kg m^2: 0.01874750 N m s about x; the rest turns about y.
#[test]
fn the_screw_turns_against_its_nut() {
    let cfg = shipped(&["effects.joint_elasticity = false"]);
    let m = (TOGGLE_PRESS_SCREW.build)(&cfg).unwrap();
    let (mut state, mut torque) = (Vec::new(), [0.0]);
    m.equilibrium(&cfg.f64s("start.pose").unwrap(), &mut state, &mut torque);
    (state[0], state[1]) = (DEAD_CENTRE, 0.1);
    let l = m.frame_momentum(&state).unwrap().angular;
    assert!((l[0] - 0.01874750).abs() < 1e-8 && l[2].abs() < 1e-12, "{l:?}");
}

/// The mass at the nut at the dead centre: x' = 0 and alpha' = 0, so (m_up / 3 + m_knee) a^2 / a^2 = 2 / 3 + 1.5 + 1 kg. The
/// thrust of the screw by the forces on ram, links, knee and housing is the one by the work of the whole: J q'' + the
/// speed terms, gravity and the press force's F x', wherever the nut is and however it moves (two derivations of one
/// force, the first with the housing's side force on the knee).
#[test]
fn the_screw_s_thrust_by_the_forces_is_the_one_by_the_work() {
    let p = press(&[]);
    assert!((p.inertia(DEAD_CENTRE) - 3.1666667).abs() < 1e-6, "{}", p.inertia(DEAD_CENTRE));
    for (q, speed, acc) in
        [(0.02, 0.3, -6.0), (0.06, 0.35, 5.0), (0.074, 0.1, 2.0), (0.09, 0.02, -8.0), (0.099, -0.1, 3.0)]
    {
        let (mut mass, mut bias, mut process) = ([0.0], [0.0], [0.0]);
        p.dynamics(&[q], &[speed], &mut mass, &mut bias);
        p.process_torque(&[q], &[speed], &mut process);
        let by_work = mass[0] * acc + bias[0] - process[0];
        let [.., thrust] = p.link_forces(q, speed, acc);
        assert!((thrust - by_work).abs() < 1e-6 * by_work.abs().max(1.0), "{q}: {thrust} against {by_work}");
        let h = 1e-6;
        let slope = (p.inertia(q + h) - p.inertia(q - h)) / (2.0 * h);
        let (mut still, mut none) = ([0.0], [0.0]);
        p.dynamics(&[q], &[0.0], &mut none, &mut still);
        assert!((bias[0] - still[0] - slope * speed * speed / 2.0).abs() < 1e-6, "{q}: {bias:?} {slope}");
        let weight = (p.potential(&[q + h]) - p.potential(&[q - h])) / (2.0 * h);
        assert!((still[0] - weight).abs() < 1e-5, "{q}: {still:?} {weight}");
    }
}

/// Holding the press force 12.2 mm before the dead centre, where the links put the ram 0.993979 mm up and x' = 0.1632345.
/// The frame's 5e7 N/m lift it past 1 mm, onto the table's segment from 10 to 6 kN over the next: F = (10000 + 4e6 (1e-3 -
/// 0.993979e-3)) / (1 + 4e6 / 5e7) = 9281.56 N (185.6 um of stretch), so the screw pushes with F x' = 1515.07 N and the motor, through 10 mm
/// a turn, gives F x' 0.01 / (2 pi) = 2.41131 N m (no weight, no friction, no loss): the screw's thrust is multiplied by 6.1,
/// at 2 mm to the dead centre by 37.5. In the running machine the drive holds the motor, and the nut gives way by the
/// 13 um the screw is pressed together: 8 N less at the ram, 1 N at the screw.
#[test]
fn the_motor_holds_the_press_force_through_the_screw_and_the_knee() {
    let still = [
        "effects.gravity = false",
        "effects.joint_friction = false",
        "effects.motor_friction = false",
        "effects.gearbox_efficiency = false",
        "effects.torque_ripple = false",
        "start.pose = [0.0828]",
        "cycle.segment = []",
    ];
    let mut sim = Sim::new(&TOGGLE_PRESS_SCREW, &shipped(&still)).unwrap();
    let place = |id: &str| sim.signal_index(id).unwrap();
    let [force, thrust, joint] = ["press.force", "screw.1.thrust", "joint.1.force"].map(place);
    sim.run(1.0, |_| {});
    let mut now = Vec::new();
    sim.sample(&mut now);
    assert!((now[force] - 9281.56 + 8.0).abs() < 1.0, "{} N", now[force]);
    assert!(
        (now[thrust] - 1515.07).abs() < 1.5 && (now[joint] - now[thrust]).abs() < 1e-3,
        "{} {}",
        now[thrust],
        now[joint]
    );
    assert!((sim.torque[0] - 2.41131).abs() < 3e-3, "{} N m", sim.torque[0]);
    let p = press(&still);
    assert!((1.0 / p.pose(DEAD_CENTRE - 0.002).x[1] - 37.5).abs() < 0.1);
}

/// What the press can give at the nut's travel: 15 N m through 0.01 m a turn at 0.9 are 8482.30 N of thrust, below the
/// screw's 13 kN (C0a 26 kN over 2) and its buckling load over 2: 0.25 pi^2 E I / l^2 with I = pi (21.2 mm)^4 / 64 =
/// 9.9155e-9 m^4, l = 0.36 m and E = 206 GPa: 38.889 kN, 19.44 kN. 85 mm before the dead centre that is 8482.30 / 1.554132
/// = 5457.9 N at the ram, 21 mm before it the rated 20 kN. The critical speed of the free shaft (1.8751 / 0.36)^2
/// sqrt(E I / (rho A)) = 736.58 rad/s = 7034 r/min, 0.8 of it allowed.
#[test]
fn the_screw_is_checked_for_speed_and_buckling_and_bounds_the_press_force() {
    let p = press(&[]);
    assert!((p.drive_force - 8482.30).abs() < 0.01, "{}", p.drive_force);
    assert!((p.capacity(0.01) - 5457.9).abs() < 0.1, "{}", p.capacity(0.01));
    assert_eq!(p.capacity(0.074), 20000.0);
    let m = (TOGGLE_PRESS_SCREW.build)(&shipped(&[])).unwrap();
    let checks = m.rating_checks();
    let names: Vec<&str> = checks.iter().map(|c| c.check).collect();
    assert_eq!(
        names,
        [
            "screw-speed",
            "screw-buckling",
            "screw-static",
            "screw-dn",
            "screw-life",
            "press-capacity",
            "upper-link-force",
            "lower-link-force",
            "frame-deflection"
        ]
    );
    assert!((checks[1].limit - 19444.0).abs() < 5.0 && checks[2].limit == 13000.0, "{:?}", &checks[..3]);
    let speed = 0.8 * (1.875104f64 / 0.36).powi(2) * (2.06e11 * 0.0212f64.powi(2) / 16.0 / 7850.0).sqrt() * 30.0 / PI;
    assert!((checks[0].limit - speed).abs() < 1.0, "{} against {speed}", checks[0].limit);
}

/// A geometry that does not go together is refused by the key at fault.
#[test]
fn a_screw_too_short_or_a_trunnion_out_of_place_is_refused() {
    for (change, key) in [
        ("screw.length_m = 0.32", "screw.length_m"),
        ("toggle.travel_at_dead_centre_m = 0.2", "toggle.travel_at_dead_centre_m"),
        ("toggle.trunnion_distance_m = 0.09", "toggle.trunnion_distance_m"),
        ("toggle.screw_swing_inertia_kgm2 = 0.01", "toggle.screw_swing_inertia_kgm2"),
        ("toggle.lower_link_m = 0.1", "toggle.lower_link_m"),
    ] {
        match (TOGGLE_PRESS_SCREW.build)(&shipped(&[change])) {
            Err(ConfigError::Invalid(at)) => assert_eq!(at, key, "{change}"),
            other => panic!("{change}: {:?}", other.err()),
        }
    }
}
