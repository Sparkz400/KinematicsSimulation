//! `disturb::jacobian`, the tool's travel per motor angle of any machine: against every machine's own way from the
//! tool's speed to its motors' (`Machine::set_tool_velocity`), and against a hand calculation.

use sim_components::disturb::jacobian;
use sim_machines::MACHINES;

/// Puts each machine at rest off the middle of its range, gives the tool a speed along each axis in turn and takes the
/// motors' speeds from the machine: the Jacobian has to lead back to the tool's speed. The machines' own Jacobians are
/// analytic, this one mostly central differences of the forward kinematics.
#[test]
fn the_jacobian_undoes_every_machines_own_speeds() {
    let mut off = Vec::new();
    for entry in MACHINES {
        let mut cfg = entry.config();
        // The cable robots' forward kinematics hangs the platform on its stretched cables, whose pull turns with the
        // pose, while their motors' speeds are those of cables that keep their stretch: the same thing only for rigid ones.
        if entry.id.starts_with("cable-") {
            cfg.set_text("effects.cable_stretch = false").unwrap();
        }
        // The T-gantry's Z motor takes up the slope of its sagging beam, the forward kinematics is a straight one's.
        if entry.id == "t-gantry" {
            cfg.set_text("effects.beam_sag = false").unwrap();
        }
        let m = (entry.build)(&cfg).unwrap();
        let (axes, motors) = (m.axes().len(), m.motors().len());
        let mut pose = sim_core::testkit::mid_pose(m.as_ref());
        for (p, a) in pose.iter_mut().zip(m.axes()) {
            *p += 0.03 * (a.max - a.min).min(1.0);
        }
        if m.unreachable(&pose, 0.0).is_some() {
            pose = sim_core::testkit::mid_pose(m.as_ref());
        }
        let mut angle = vec![0.0; motors];
        m.inverse(&pose, &mut angle);
        let j = jacobian(m.as_ref(), &angle);
        assert_eq!((j.len(), j[0].len()), (axes, motors), "{}", entry.id);
        let (mut state, mut hold) = (Vec::new(), vec![0.0; motors]);
        for axis in 0..axes {
            m.equilibrium(&pose, &mut state, &mut hold);
            let mut want = vec![0.0; axes];
            want[axis] = 0.1;
            m.set_tool_velocity(&mut state, &want);
            let (mut at, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
            m.motor_state(&state, &mut at, &mut speed);
            for (i, row) in j.iter().enumerate() {
                let got: f64 = row.iter().zip(&speed).map(|(j, w)| j * w).sum();
                if (got - want[i]).abs() > 1e-7 {
                    off.push(format!("{}: axis {axis} at 0.1, axis {i} {got}", entry.id));
                }
            }
        }
    }
    assert!(off.is_empty(), "{off:#?}");
}

/// The tool's speed a machine reports (`Machine::tool_state`, the arms and platforms through a Jacobian of their own
/// formulas) is the one its forward kinematics gives: motors moved on at the speeds they have for 20 us either way.
#[test]
fn the_tools_speed_is_the_forward_kinematics_rate() {
    let mut off = Vec::new();
    for entry in MACHINES {
        let mut cfg = entry.config();
        // As above: the elastic cable robots' tool is where the platform is, not where the motors would hold it.
        if entry.id.starts_with("cable-") {
            cfg.set_text("effects.cable_stretch = false").unwrap();
        }
        let m = (entry.build)(&cfg).unwrap();
        let (axes, motors) = (m.axes().len(), m.motors().len());
        let mut pose = sim_core::testkit::mid_pose(m.as_ref());
        for (p, a) in pose.iter_mut().zip(m.axes()) {
            *p += 0.03 * (a.max - a.min).min(1.0);
        }
        if m.unreachable(&pose, 0.0).is_some() {
            pose = sim_core::testkit::mid_pose(m.as_ref());
        }
        let mut angle = vec![0.0; motors];
        m.inverse(&pose, &mut angle);
        let (mut state, mut hold) = (Vec::new(), vec![0.0; motors]);
        for axis in 0..axes {
            m.equilibrium(&pose, &mut state, &mut hold);
            let want: Vec<f64> = (0..axes).map(|i| if i == axis { 0.1 } else { 0.0 }).collect();
            m.set_tool_velocity(&mut state, &want);
            let (mut at, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
            m.motor_state(&state, &mut at, &mut speed);
            let (mut pos, mut vel) = (vec![0.0; axes], vec![0.0; axes]);
            m.tool_state(&state, &mut pos, &mut vel);
            const DT: f64 = 2e-5;
            let forward = |sign: f64| {
                let (moved, mut tool): (Vec<f64>, _) =
                    (angle.iter().zip(&speed).map(|(a, w)| a + sign * DT * w).collect(), vec![0.0; axes]);
                m.forward(&moved, &mut tool);
                tool
            };
            for (i, (up, down)) in forward(1.0).iter().zip(forward(-1.0)).enumerate() {
                let by_differences = (up - down) / (2.0 * DT);
                // At the elastic machines' rest the gears stand off the motors' pose by some milliradians.
                if (vel[i] - by_differences).abs() > 1e-3 * 0.1 {
                    off.push(format!("{}: axis {axis} at 0.1, axis {i} {} against {by_differences}", entry.id, vel[i]));
                }
            }
        }
    }
    assert!(off.is_empty(), "{off:#?}");
}

/// The single axis: a belt pulley of radius r behind a gearbox of ratio i moves the carriage r / i per radian.
#[test]
fn a_belt_axis_moves_its_pulley_radius_over_the_ratio() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = entry.config();
    let m = (entry.build)(&cfg).unwrap();
    let by_hand = cfg.f64("geometry.pulley_radius_m").unwrap() / cfg.f64("gearbox.ratio").unwrap();
    let j = jacobian(m.as_ref(), &[0.0]);
    sim_core::testkit::record_check("travel per motor radian, m/rad", by_hand, j[0][0], 1e-10);
    assert!((j[0][0] - by_hand).abs() < 1e-10, "{} against {by_hand}", j[0][0]);
}
