//! Machine-specific checks: kinematics, static hold on Z, constant torque, rigid limit,
//! and the comparison against the independent SciPy implementation.

use super::*;
use sim_core::testkit::{DT, PulseRun};
use sim_core::{Rk4, advance};

fn machine(mut cfg: Config, edit: &[&str]) -> TGantry {
    for e in edit {
        cfg.set_text(e).unwrap();
    }
    TGantry::new(&cfg).unwrap()
}

fn rigid(edit: &[&str]) -> TGantry {
    let mut all = vec!["effects.belt_stretch = false"];
    all.extend(edit);
    machine(lossless_config(), &all)
}

#[test]
fn kinematics_follow_the_plan() {
    let m = rigid(&["gearbox.ratio = 1.0"]);
    let mut tool = [0.0; 2];
    // Both motors the same way: X only. Against each other: Z only.
    m.forward(&[1.0, 1.0], &mut tool);
    assert!((tool[0] - m.r).abs() < 1e-15 && tool[1].abs() < 1e-15);
    m.forward(&[1.0, -1.0], &mut tool);
    assert!(tool[0].abs() < 1e-15 && (tool[1] - m.r).abs() < 1e-15);
}

/// Static hold on Z: each motor holds (m_z + m_runs) g r / 2 at the pulley, with opposite signs. m_runs is the belt's
/// vertical runs, mu (4 s + 2 sz) = 0.1 (0.6 + 1.0) = 0.16 kg, whose potential mu g ((s + z)^2 - (s + sz - z)^2) rises
/// by that weight per metre of z (`TGantry::z_weight`): 2 T2 - T1 - T3 = 7.16 g = 70.216 N.
#[test]
fn static_hold_on_z_needs_opposite_torques() {
    let weight = (5.0 + 2.0 + 0.1 * (4.0 * 0.15 + 2.0 * 0.5)) * G;
    let expected = weight * 0.02 / 2.0 / 5.0;
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    let m = rigid(&[]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    assert!((hold[0] - expected).abs() < 1e-12 && (hold[1] + expected).abs() < 1e-12, "{hold:?}");
    let mut d = [0.0; N_RIGID];
    m.derivatives(&state, &hold, &mut d);
    assert!(d.iter().all(|v| v.abs() < 1e-12), "{d:?}");

    // The elastic model agrees to within the belt strain (see Belt::section) and is at rest too.
    let m = machine(lossless_config(), &[]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    assert!((hold[0] - expected).abs() < 1e-3 * expected && (hold[1] + expected).abs() < 1e-3 * expected, "{hold:?}");
    let mut d = [0.0; N_ELASTIC];
    m.derivatives(&state, &hold, &mut d);
    assert!(d.iter().all(|v| v.abs() < 1e-6), "{d:?}");
    // Belt tensions at rest: sections 1 and 3 equal, section 2 higher by (m_z + m_runs) g / 2.
    let t = m.sections(&state).map(|f| f.tension);
    assert!((t[0] - t[2]).abs() < 1e-6 && (t[1] - t[0] - weight / 2.0).abs() < 1e-6, "{t:?}");
    assert!((weight - 70.216).abs() < 1e-3);
}

/// The belt's weight is where its first moment is: along a motion the potential energy changes as -g . dc/dt
/// (`testkit::weight_is_at_the_first_moment`), rigid and elastic, with and without the beam's vertical mode. Without
/// the vertical runs' weight in the potential V + g . c drifted by 0.16 kg g per metre of z.
#[test]
fn the_belts_weight_is_at_its_first_moment() {
    sim_core::testkit::weight_is_at_the_first_moment(&rigid(&[]));
    sim_core::testkit::weight_is_at_the_first_moment(&machine(lossless_config(), &[]));
    sim_core::testkit::weight_is_at_the_first_moment(&machine(ENTRY.config(), &["effects.beam_vertical_mode = true"]));
}

/// With the beam's vertical mode the beam's own mass moves with it, -p0(x) w in the first moment (p0 = mu integral of the
/// shape, `Beam::shape_moments`), so its weight is in the potential, -g p0 w; the beam's spring holds the stress of its
/// own sag, whose cross term with the mode is +g p0 w by virtual work (EI u'''' = mu g), so the total and the dynamics
/// keep what they had. Off the middle p0 changes with x: at x = 0.255 the potential fell at 1.572830 W against
/// -g dc/dt 1.572586 W, and V + g . c drifted 2.5e-4 J over a free second from there (1.3e-8 J with the mode off).
#[test]
fn the_beams_own_weight_is_at_its_first_moment_off_the_middle() {
    let edits = ["effects.beam_vertical_mode = true"];
    for pose in [[0.255, 0.187], [0.15, 0.1], [0.8, 0.3]] {
        sim_core::testkit::weight_is_at_the_first_moment_at(&machine(ENTRY.config(), &edits), &pose);
    }
    for edits in [&[][..], &edits[..]] {
        let m = machine(ENTRY.config(), edits);
        let potential = m.signal_infos().iter().position(|s| s.id == "energy.potential").unwrap();
        let invariant = |s: &[f64], torque: &[f64]| {
            let mut out = Vec::new();
            m.signals(s, torque, &mut out);
            let f = m.frame_momentum(s).unwrap();
            out[potential] + (0..3).map(|k| f.gravity[k] * f.first_moment[k]).sum::<f64>()
        };
        let mut run = sim_core::testkit::PulseRun::new(&m, 62.5e-6, 0.5, 0.1);
        let start = invariant(&run.state, &run.torque);
        let mut drift = 0.0f64;
        run.run(1.0, |r| drift = drift.max((invariant(&r.state, &r.torque) - start).abs()));
        assert!(drift < 1e-7, "{edits:?}: V + g . c drifted by {drift} J");
    }
}

/// Constant torque: acceleration equals force divided by effective mass.
#[test]
fn constant_torque_gives_force_over_effective_mass() {
    let m = rigid(&["effects.belt_mass = false"]);
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.1, 0.1], &mut state, &mut hold);
    let mut rk = Rk4::new(N_RIGID);
    // Extra torque: 0.1 N m on both for X, and +-0.05 N m for Z on top.
    let torque = [hold[0] + 0.1 + 0.05, hold[1] + 0.1 - 0.05];
    let t_end = 0.25;
    for _ in 0..(t_end / DT) as usize {
        advance(&m, &mut rk, &mut state, &torque, DT, 4);
    }
    let m_motors = 2.0 * (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02);
    let ax = (2.0 * 0.1 * 5.0 / 0.02) / (11.0 + m_motors);
    let az = (2.0 * 0.05 * 5.0 / 0.02) / (7.0 + m_motors);
    assert!((state[0] - 0.1 - 0.5 * ax * t_end * t_end).abs() < 1e-9, "x {}", state[0]);
    assert!((state[1] - 0.1 - 0.5 * az * t_end * t_end).abs() < 1e-9, "z {}", state[1]);
    assert!((state[2] - ax * t_end).abs() < 1e-9 && (state[3] - az * t_end).abs() < 1e-9);
}

#[test]
fn payload_switch_and_release_change_the_load() {
    let mut m = rigid(&[]);
    assert_eq!(m.m_z(), 7.0);
    m.set_payload_attached(false);
    assert_eq!(m.m_z(), 5.0);
    assert_eq!(rigid(&["effects.payload = false"]).m_z(), 5.0);
}

#[test]
fn belt_length_does_not_depend_on_the_pose() {
    let m = rigid(&[]);
    let total = |x, z| m.geo(x, z).iter().sum::<f64>();
    assert!((total(0.0, 0.0) - total(1.0, 0.5)).abs() < 1e-12);
    assert!((total(0.0, 0.5) - total(1.0, 0.0)).abs() < 1e-12);
}

#[test]
fn guide_friction_grows_with_acceleration_and_overhang() {
    let m = machine(ENTRY.config(), &[]);
    let (x_rest, z_rest) = m.load_scales(0.25, 0.0);
    let (x_acc, z_acc) = m.load_scales(0.25, 8.0);
    // At rest the X guide carries the payload on top of the nominal weight; the Z guide only preload.
    assert!((x_rest - (200.0 + 11.0 * G) / (200.0 + 9.0 * G)).abs() < 1e-12);
    assert_eq!(z_rest, 1.0);
    assert!(x_acc > x_rest && z_acc > 1.0);
    // Less overhang (z raised to the centre of mass) means less tilting moment.
    assert!(m.load_scales(0.3, 8.0).0 < x_acc);
}

/// Rigid limit: with very high belt stiffness the full model matches the rigid reference within 1 %.
#[test]
fn stiff_belt_converges_to_the_rigid_reference() {
    let travel = |edit: &[&str], substeps: u32| {
        let mut all =
            vec!["effects.gearbox_backlash = false", "effects.frame_compliance = false", "effects.tool_flex = false"];
        all.extend(edit);
        let m = machine(sim_core::testkit::by_hand(ENTRY.config()), &all);
        let mut run = PulseRun::new(&m, DT, 1.0, 0.2);
        run.substeps = substeps;
        let start = run.tool_pos();
        run.run(1.0, |_| {});
        let end = run.tool_pos();
        [end[0] - start[0], end[1] - start[1]]
    };
    let rigid = travel(&["effects.belt_stretch = false"], 4);
    let stiff = travel(&["belt.stiffness_ea_n = 5.0e7", "gearbox.stiffness_nm_rad = 1.0e6"], 16);
    let soft = travel(&[], 4);
    for axis in 0..2 {
        assert!(rigid[axis] > 0.02, "the reference move is too small: {rigid:?}");
        assert!((stiff[axis] - rigid[axis]).abs() < 0.01 * rigid[axis], "stiff {stiff:?}, rigid {rigid:?}");
    }
    // The default belt is visibly softer, otherwise the check above would prove nothing.
    let gap = |a: [f64; 2]| (a[0] - rigid[0]).abs() + (a[1] - rigid[1]).abs();
    assert!(gap(soft) > gap(stiff), "soft {soft:?}, stiff {stiff:?}, rigid {rigid:?}");
}

/// The torque pattern of the reference move: a push, a pause, a pull back.
fn reference_pulse(t: f64) -> f64 {
    let bump =
        |t0: f64| if t > t0 && t < t0 + 0.15 { (std::f64::consts::PI * (t - t0) / 0.15).sin().powi(2) } else { 0.0 };
    bump(0.0) - bump(0.3)
}

/// Independent reference: one move matches a SciPy implementation of the same equations.
/// The trace comes from `reference/scipy_reference.py`, which reads the same default config.
#[test]
fn reference_move_matches_scipy() {
    // The SciPy implementation has no leaning Z axis.
    let m = machine(hand_config(), &["effects.tool_flex = false"]);
    let pose = [0.5, 0.25];
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&pose, &mut state, &mut hold);
    let (mut with, mut without) = ([0.0; 2], [0.0; 2]);
    m.feedforward_torque(&pose, &[m.axes[0].max_acc, m.axes[1].max_acc], &mut with);
    m.feedforward_torque(&pose, &[0.0; 2], &mut without);

    let mut rk = Rk4::new(N_ELASTIC);
    let mut trace = vec![(0.0, pose[0], pose[1])];
    for step in 0..(0.6 / DT).round() as usize {
        let p = reference_pulse((step as f64 + 0.5) * DT);
        let torque = [hold[0] + (with[0] - without[0]) * p, hold[1] + (with[1] - without[1]) * p];
        advance(&m, &mut rk, &mut state, &torque, DT, 4);
        if (step + 1) % 16 == 0 {
            trace.push(((step + 1) as f64 * DT, state[X], state[Z]));
        }
    }

    let reference: Vec<Vec<f64>> = include_str!("../reference/scipy_trace.csv")
        .lines()
        .filter(|l| !l.starts_with('#') && !l.starts_with('t'))
        .map(|l| l.split(',').map(|v| v.trim().parse().unwrap()).collect())
        .collect();
    assert_eq!(reference.len(), trace.len(), "the reference trace has a different length");
    let travel = |i: usize| reference.iter().map(|r| (r[i] - pose[i - 1]).abs()).fold(0.0, f64::max);
    let (travel_x, travel_z) = (travel(1), travel(2));
    assert!(travel_x > 0.02 && travel_z > 0.01, "the reference move is too small");
    for (ours, theirs) in trace.iter().zip(&reference) {
        assert!((ours.0 - theirs[0]).abs() < 1e-9);
        assert!((ours.1 - theirs[1]).abs() < 0.002 * travel_x, "x at t={}: {} vs SciPy {}", ours.0, ours.1, theirs[1]);
        assert!((ours.2 - theirs[2]).abs() < 0.002 * travel_z, "z at t={}: {} vs SciPy {}", ours.0, ours.2, theirs[2]);
    }
}

/// The EXCT-30 config against the catalogue files it was derived from, and against Festo's own
/// formula for the motor torque at 45 degrees travel, where motor A carries both axes.
#[test]
fn exct_30_config_agrees_with_the_catalogue() {
    let cfg = Config::parse(EXCT_30_CONFIG).unwrap();
    let close = |a: f64, b: f64, tolerance: f64| (a - b).abs() <= tolerance * b.abs();
    // A row of a catalogue table (schema 1, SI units) by its first columns, as a lookup of its numbers.
    let row = |text: &'static str, starts: &str| -> Box<dyn Fn(&str) -> f64> {
        let mut lines = text.lines();
        let header: Vec<&str> = lines.next().unwrap().split(',').collect();
        let row: Vec<&str> = lines.find(|l| l.starts_with(starts)).unwrap().split(',').collect();
        Box::new(move |column| row[header.iter().position(|h| *h == column).unwrap()].parse().unwrap())
    };
    let f = row(include_str!("../../../catalog/festo/belt_axes.csv"), "EXCT,30,");
    assert!(close(cfg.f64("geometry.pulley_radius_m").unwrap(), f("pulley_effective_diameter_m") / 2.0, 1e-3));
    let ea = f("belt_elongation_force_n") / f("belt_elongation");
    assert!(close(cfg.f64("belt.stiffness_ea_n").unwrap(), ea, 1e-3), "belt stiffness {ea}");
    assert!(close(cfg.f64("belt.tooth_pitch_m").unwrap(), f("belt_pitch_m"), 1e-9));
    assert_eq!(cfg.f64("drive.peak_torque_nm").unwrap(), f("max_pulley_torque_nm"));
    assert_eq!(cfg.f64("mass.payload_kg").unwrap(), f("rated_payload_kg"));
    assert!(cfg.f64("axis.x.max_velocity_m_s").unwrap() <= f("max_speed_m_s"));
    assert!(cfg.f64("axis.x.max_acceleration_m_s2").unwrap() <= f("max_acceleration_m_s2"));
    assert_eq!(cfg.f64("gearbox.ratio").unwrap(), 1.0);

    // The motor, from the row of the 1FK2205-4AF in the Siemens file.
    let motor = row(include_str!("../../../catalog/siemens/motors_s210.csv"), "1FK2205-4AF,");
    assert!(close(cfg.f64("motor.rotor_inertia_kgm2").unwrap(), motor("rotor_inertia_kgm2"), 1e-9));
    assert!(close(
        cfg.f64("motor.torque_constant_nm_a").unwrap(),
        motor("static_torque_nm") / motor("stall_current_a"),
        1e-3
    ));
    assert_eq!(cfg.f64("motor.stall_current_a").unwrap(), motor("stall_current_a"));
    assert!(cfg.f64("drive.peak_torque_nm").unwrap() <= motor("max_torque_nm"));
    assert!(close(cfg.f64("drive.rated_speed_rad_s").unwrap(), motor("rated_speed_400v_rad_s"), 1e-3));

    // Festo: M = a (c_load m_L + c_motor J_m + c) + c_g (m_g + m_L), for the Z stroke of the config (SI: J_m in kg m2).
    let stroke = cfg.f64("geometry.stroke_z_m").unwrap();
    let c = row(include_str!("../../../catalog/festo/belt_axis_torque_formula.csv"), &format!("EXCT,30,{stroke:?},"));
    assert_eq!(cfg.f64("mass.z_axis_kg").unwrap(), c("gravity_mass_kg"));
    for (a, load) in [(5.0, 0.0), (25.0, 0.0), (5.0, 3.0), (25.0, 3.0), (40.0, 6.0)] {
        let gantry = machine(cfg.clone(), &[&format!("mass.payload_kg = {load:?}")]);
        let mut torque = [0.0; 2];
        gantry.feedforward_torque(&[0.5, 0.1], &[a / 2f64.sqrt(), a / 2f64.sqrt()], &mut torque);
        let festo_torque = a
            * (c("load_factor_m") * load
                + c("motor_inertia_factor_1_m") * motor("rotor_inertia_kgm2")
                + c("constant_kg_m"))
            + c("gravity_factor_nm_kg") * (c("gravity_mass_kg") + load);
        assert!(
            close(torque[0], festo_torque, 0.02),
            "a = {a}, load = {load}: {} against Festo's {festo_torque}",
            torque[0]
        );
    }
}

/// The leaning Z axis against a hand calculation at two heights: carriage and Z axis are two masses on a
/// spring k = 1 / (1 / lateral + h^2 / tilt), so a deflection u swings back with u k (1 / m_z + 1 / m_c),
/// and the tool tip is off by k u (1 / lateral + h h_tool / tilt).
///
/// The carriage carries the belt's runs beyond the lumps on the pulleys (`belt_mass`): moving it along the beam with Z
/// held moves the vertical runs sideways and section 2's down the Z axis at 2 vx, 8 mu (s + sz - z) more mass on X, and at
/// x = 0.5 m the X-Z cross term 2 mu (2 x - sx) is nil. So m_c = 4 + 0.8 (0.65 - z) kg: 4.48 kg at z = 0.05 m, 4.32 kg at
/// 0.25 m (u k (1 / 7 + 1 / 4) = 7.47 m/s^2 at z = 0.05 without it, 6.96 with it).
#[test]
fn leaning_z_axis_matches_the_two_mass_hand_calculation() {
    let m = machine(lossless_config(), &["effects.frame_compliance = false"]);
    let (lateral, tilt, m_z, u) = (2.0e7, 1.2e4, 7.0, 1e-4);
    let mut softer = 0.0;
    for z in [0.05, 0.25] {
        let m_c = 4.0 + 8.0 * 0.1 * (0.15 + 0.5 - z);
        let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
        m.equilibrium(&[0.5, z], &mut state, &mut hold);
        state[U] = u;
        let mut d = [0.0; N_ELASTIC];
        m.derivatives(&state, &hold, &mut d);
        let (h, h_tool) = (0.3 - z, 0.7 - z);
        let k = 1.0 / (1.0 / lateral + h * h / tilt);
        // The lean's own spring k, the pendulum stiffness of the Z axis's weight and the belt runs' geometric stiffness
        // (T / l per run: `lean_runs`) hold it back together.
        let tensions = m.sections(&state).map(|f| f.tension);
        let runs = m.lean_runs(z);
        let k_lean = k + m.lean_weight_stiffness(z) + (0..3).map(|i| tensions[i] * runs[i]).sum::<f64>();
        assert!(
            (d[V + U] + u * k_lean * (1.0 / m_z + 1.0 / m_c)).abs() < 1e-6 * u * k_lean,
            "z = {z}: {} m/s2",
            d[V + U]
        );
        let (mut pos, mut vel) = ([0.0; 2], [0.0; 2]);
        m.tool_state(&state, &mut pos, &mut vel);
        assert!(
            (pos[0] - 0.5 - k * u * (1.0 / lateral + h * h_tool / tilt)).abs() < 1e-12,
            "tip at z = {z}: {}",
            pos[0] - 0.5
        );
        // Lower down the arm is longer and the axis leans more easily.
        let hz = (k * (1.0 / m_z + 1.0 / m_c)).sqrt() / std::f64::consts::TAU;
        assert!(hz > softer && hz > 20.0 && hz < 400.0, "{hz} Hz at z = {z}");
        softer = hz;
    }
    // Switched off, the Z axis is rigid on the carriage again.
    let rigid = machine(lossless_config(), &["effects.tool_flex = false"]);
    let (mut state, mut hold, mut d) = (Vec::new(), [0.0; 2], [0.0; N_ELASTIC]);
    rigid.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    state[U] = u;
    rigid.derivatives(&state, &hold, &mut d);
    assert_eq!((d[U], d[V + U]), (0.0, 0.0));
}

/// Sensitivity: more mass to lift needs more torque and less needs less, and it matters more to the
/// cycle than the tooth pitch of the belt does.
#[test]
fn sensitivity_shows_that_the_lifted_mass_matters_and_the_tooth_pitch_hardly() {
    let paths = ["mass.z_axis_kg".to_string(), "belt.tooth_pitch_m".to_string()];
    let (nominal, rows) = sim_components::analysis::sensitivity(&ENTRY, &ENTRY.config(), &paths, 0.2).unwrap();
    let peak =
        |load: &sim_components::analysis::CycleLoad| load.motors[0].peak_torque / nominal.motors[0].peak_torque - 1.0;
    let (mass, pitch) = (&rows[0], &rows[1]);
    assert!(peak(&mass.low) < -0.03 && peak(&mass.high) > 0.03, "{} and {}", peak(&mass.low), peak(&mass.high));
    assert!(peak(&pitch.low).abs() < peak(&mass.high) && peak(&pitch.high).abs() < peak(&mass.high));
}

/// Path error against a hand calculation: on a circle at constant speed, a position loop with gain Kv and
/// no feedforward follows each axis with the gain 1 / sqrt(1 + (w / Kv)^2), so the tool runs a smaller
/// circle. It is off the path by R (1 - gain) and behind its setpoint by R (w / Kv) gain.
#[test]
fn path_error_on_a_circle_matches_the_hand_calculation() {
    let mut cfg = lossless_config();
    for e in [
        "effects.belt_stretch = false",
        "effects.velocity_feedforward = false",
        "effects.encoder_resolution = false",
        "effects.velocity_filter = false",
        "effects.torque_filter = false",
        "effects.drive_delay = false",
        "start.pose = [0.55, 0.25]",
    ] {
        cfg.set_text(e).unwrap();
    }
    // The circle: radius 50 mm around (0.5, 0.25), sped up over half a second, two turns at 5 rad/s, slowed down.
    let (radius, w, ramp, turns) = (0.05, 5.0, 0.5, 2.0);
    let steady = turns * std::f64::consts::TAU / w;
    let (mut points, mut angle, dt) = (Vec::new(), 0.0, 1e-3);
    let steps = ((2.0 * ramp + steady) / dt).round() as usize;
    for i in 0..=steps {
        let t = i as f64 * dt;
        points.push((t, vec![0.5 + radius * f64::cos(angle), 0.25 + radius * f64::sin(angle)]));
        let share = if t < ramp {
            t / ramp
        } else if t > ramp + steady {
            (2.0 * ramp + steady - t) / ramp
        } else {
            1.0
        };
        angle += w * (std::f64::consts::FRAC_PI_2 * share.clamp(0.0, 1.0)).sin().powi(2) * dt;
    }
    let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    let kv = cfg.f64("drive.kv_1_s").unwrap();
    let gain = 1.0 / (1.0 + (w / kv).powi(2)).sqrt();
    let (off_path, behind) = (radius * (1.0 - gain), radius * (w / kv) * gain);
    assert!(
        (load.path_error_peak - off_path).abs() < 0.1 * off_path,
        "{} m off the path, by hand {off_path} m",
        load.path_error_peak
    );
    assert!(
        (load.tracking_error_peak - behind).abs() < 0.1 * behind,
        "{} m behind, by hand {behind} m",
        load.tracking_error_peak
    );
    assert!(load.path_error_rms < load.path_error_peak && load.path_error_peak < 0.1 * load.tracking_error_peak);

    // A path that starts elsewhere, or runs backwards in time, is refused.
    let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let refused = |sim: &mut sim_components::Sim, points| {
        sim.command(sim_components::Command::Trajectory(points)).unwrap_err().key
    };
    assert_eq!(refused(&mut sim, vec![(0.0, vec![0.3, 0.25]), (1.0, vec![0.4, 0.25])]), "error-trajectory-start");
    assert_eq!(refused(&mut sim, vec![(0.0, vec![0.55, 0.25]), (0.0, vec![0.5, 0.25])]), "error-trajectory");
    // A spline that swings out of the travel range between via points inside it is refused as a path that
    // leaves the range, by both planners.
    let sim = sim_components::Sim::new(&ENTRY, &ENTRY.config()).unwrap();
    let bulge = sim_components::path::parse(
        "spline,0.3,0.5
spline,0.5,0.5
spline,0.7,0.35",
    )
    .unwrap();
    assert_eq!([false, true].map(|fast| sim.plan_path(&bulge, fast).unwrap_err().key), ["error-path-range"; 2]);
    // Its deviation from the path as given is refused the same way: it was reported for a path whose transition
    // curves are allowed 0.1 mm and whose arc leaves the range, and the plan refused afterwards.
    let mut cfg = ENTRY.config();
    cfg.set_text("profile.path_tolerance_m = 0.0001").unwrap();
    let sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let out = sim_components::path::parse(
        "line,0.5,0.35
arc,0.25,0.1,0.5,0.1,cw
line,0.25,0.3",
    )
    .unwrap();
    for (pieces, fast) in [(&bulge, false), (&bulge, true), (&out, false), (&out, true)] {
        assert_eq!(
            (sim.plan_path(pieces, fast).unwrap_err().key, sim.path_deviation(pieces, fast).unwrap_err().key),
            ("error-path-range", "error-path-range"),
            "time-optimal {fast}"
        );
    }
}

/// The resonance of the Z axis with payload (7 kg) leaning on its guide at the height z, by hand: the
/// spring is k = 1 / (1 / lateral + h^2 / tilt) with h = 0.3 m - z.
fn leaning_resonance(z: f64) -> f64 {
    let k = 1.0 / (1.0 / 2.0e7 + (0.3 - z) * (0.3 - z) / 1.2e4);
    (k / 7.0f64).sqrt() / std::f64::consts::TAU
}

/// The largest tool-tip deflection in the 0.3 s after a fast X traverse at the height z, with the shaper as
/// `edit` sets it up.
fn swing_after_a_traverse(z: f64, edit: &[String]) -> f64 {
    let mut cfg = ENTRY.config();
    // A sharp profile, so that the plain move does start the swing. Without the friction feedforward, as these hand
    // calculations were made: with it the shaped moves leave about twice the swing (17 um at z = 0.15 m), the
    // guides' friction no longer taking the carriage's last motion off before the plan stops.
    for e in [
        "effects.frame_compliance = false".to_string(),
        "effects.friction_feedforward = false".to_string(),
        format!("start.pose = [0.1, {z:?}]"),
        "axis.x.max_jerk_m_s3 = 2000.0".to_string(),
    ]
    .iter()
    .chain(edit)
    {
        cfg.set_text(e).unwrap();
    }
    let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let deflection = sim.signal_index("axis.x.tool_deflection").unwrap();
    sim.command(sim_components::Command::MoveTo(vec![0.9, z])).unwrap();
    while sim.control.busy() {
        sim.step();
    }
    // The shaper finishes one period after the plan, at most that of the lowest height; then the swing
    // that is left shows.
    sim.run(1.2 / leaning_resonance(0.05), |_| {});
    let (mut sample, mut largest) = (Vec::new(), 0f64);
    sim.run(0.3, |s| {
        s.sample(&mut sample);
        largest = largest.max(sample[deflection].abs());
    });
    largest
}

/// Input shaping: after a fast traverse low down, where the Z axis leans most easily, the tool tip keeps
/// swinging. With the shaper set to the hand-calculated resonance of the Z axis on its guide, less than a
/// tenth of that swing is left.
#[test]
fn input_shaping_leaves_under_a_tenth_of_the_tool_swing() {
    let resonance = leaning_resonance(0.05);
    assert!((resonance - 26.2).abs() < 0.2, "{resonance} Hz");
    let swing = |shaping: bool| {
        swing_after_a_traverse(
            0.05,
            &[format!("effects.input_shaping = {shaping}"), format!("profile.shaper_frequency_hz = {resonance:?}")],
        )
    };
    let (plain, shaped) = (swing(false), swing(true));
    assert!(plain > 2e-6, "the plain move hardly swings: {plain} m");
    assert!(shaped < 0.1 * plain, "{shaped} m left of {plain} m");
}

/// The shaper that follows the pose. The machine reports its lowest mode that moves the tool; with the frame off, as in
/// the runs below, that of the carriage on the belt with the Z axis leaning on it. By hand, two masses in a row: the
/// carriage, 4 kg and the belt's runs on it (`belt_mass`, 0.8 (0.65 - z) kg), on the belt, kb = EA / l1 + EA / l3, and
/// the Z axis with payload (7 kg) on its guide, kz; w^4 m1 m2 - w^2 (m2 (kb + kz) + m1 kz) + kb kz = 0. At the end of the
/// traverse, x = 0.9 m:
/// z = 0.05 m: kb = 5e5 (1 / 1.25 + 1 / 0.45) (1 + 279.6 / 5e5) = 1.512e6 N/m (the sections' unstretched belt at their
///   tension), kz = 1 / (1 / 2e7 + 0.25^2 / 1.2e4) = 1.902e5 N/m, m1 = 4.48 kg: 24.62 Hz.
/// z = 0.15 m: kb = 5e5 (1 / 1.35 + 1 / 0.55) (1 + 281.2 / 5e5) = 1.280e6 N/m, kz = 1 / (1 / 2e7 + 0.15^2 / 1.2e4) =
///   5.195e5 N/m, m1 = 4.40 kg: 35.52 Hz.
/// At x = 0.9 m the two sections differ (k1 - k3 = -7.1e5 N/m) and so does the belt's X-Z mass, 2 mu (2 x - sx): the X
/// mode pulls the Z axis on its belt along, which lowers it to 24.344 Hz and 34.590 Hz (`modes`, which
/// `the_modes_are_those_of_the_linearised_derivatives_with_the_pulleys_held` checks against the model's own equations).
/// A shaper fixed at 34.59 Hz suits the higher pose, but at 24.34 Hz its three copies are only 24.34 / 34.59 =
/// 0.70 half periods apart and leave cos^2(pi / 2 * 0.70) = 0.21 of the swing. The shaper that takes the frequency from
/// the machine leaves about a tenth at both heights: 0.048 at z = 0.05 m, 0.120 at 0.15 m, where the swing in the run,
/// with the pulleys held by the servo and not fixed as `modes` takes them, is a little faster: fixed shapers at 34.59 /
/// 36 / 38 Hz leave 0.121 / 0.111 / 0.128 of it, none less than 0.11 (it was 0.102 before the belt's runs had their
/// mass); 0.13 is allowed.
#[test]
fn a_shaper_that_follows_the_height_leaves_about_a_tenth_at_both_heights() {
    let m = machine(hand_config(), &["effects.frame_compliance = false"]);
    for (z, model, by_hand) in [(0.05, 24.344, 24.62), (0.15, 34.590, 35.52)] {
        let told = m.resonance_hz(&[0.9, z]).unwrap();
        assert!(
            (told - model).abs() < 0.005 && (told - by_hand).abs() < 1.0,
            "{told} Hz at z = {z}, by hand {by_hand} Hz without the X-Z coupling"
        );
    }
    // The rigid model has no mode; without the leaning Z axis the carriage on the belt is the lowest.
    let upright = machine(hand_config(), &["effects.tool_flex = false", "effects.frame_compliance = false"]);
    assert!(upright.resonance_hz(&[0.9, 0.05]).unwrap() > 40.0);
    assert!(rigid(&[]).resonance_hz(&[0.9, 0.05]).is_none());

    let fixed = m.resonance_hz(&[0.9, 0.15]).unwrap();
    let swing = |z: f64, shaping: bool, follows: bool| {
        swing_after_a_traverse(
            z,
            &[
                format!("effects.input_shaping = {shaping}"),
                format!("effects.shaper_follows_pose = {follows}"),
                format!("profile.shaper_frequency_hz = {fixed:?}"),
            ],
        )
    };
    for (z, fixed_is_enough) in [(0.15, true), (0.05, false)] {
        let (plain, fixed, following) = (swing(z, false, false), swing(z, true, false), swing(z, true, true));
        println!(
            "z = {z} m: swing {plain:.3e} m plain, {fixed:.3e} m with the shaper fixed at 34.59 Hz, {following:.3e} m with the shaper following"
        );
        assert!(plain > 2e-6, "z = {z}: the plain move hardly swings: {plain} m");
        assert!(following < 0.13 * plain, "z = {z}: following, {following} m left of {plain} m");
        assert!(
            if fixed_is_enough { fixed < 0.13 * plain } else { fixed > 0.2 * plain },
            "z = {z}: fixed, {fixed} m left of {plain} m"
        );
    }

    // A move that changes the height changes the shaper's period on the way. Its weights still add up to
    // one, so the setpoint ends on the target exactly.
    let mut cfg = hand_config();
    for e in ["effects.input_shaping = true", "effects.shaper_follows_pose = true", "start.pose = [0.1, 0.05]"] {
        cfg.set_text(e).unwrap();
    }
    let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    sim.command(sim_components::Command::MoveTo(vec![0.9, 0.3])).unwrap();
    while sim.control.busy() {
        sim.step();
    }
    sim.run(0.1, |_| {});
    let c = &sim.control;
    assert!(
        (c.set_pos[0] - 0.9).abs() < 1e-15
            && (c.set_pos[1] - 0.3).abs() < 1e-15
            && c.set_vel == [0.0, 0.0]
            && c.set_acc == [0.0, 0.0],
        "{:?}",
        c.set_pos
    );
}

/// Guide loads and the radial load on the pulley shafts against a hand calculation. 0.1 N m more on both
/// motors is 50 N in X, which would accelerate the loss-free rigid machine (11 kg and 4.25 kg of motors) at
/// 3.279 m/s^2. The Z axis with payload (7 kg) then pulls sideways with 22.95 N, at z = 0.05 m on an arm of
/// 0.25 m: on guide blocks 0.12 m apart that is 2 * 22.95 * 0.25 / 0.12 = 95.63 N per block pair. The X guide
/// carries that and the weight of 11 kg, 107.87 N; the Z guide carries it and the side force.
/// At rest at (0.5, 0.05) the three belt sections are 0.85 m, 2.5 m and 0.85 m long and the middle one holds
/// half the weight of the Z axis more, 34.32 N. The belt keeps its length, so the outer ones are at
/// 300 - 34.32 * 2.5 / 4.2 = 279.57 N, and each pulley shaft is pulled by 2 * 279.57 + 34.32 = 593.46 N.
#[test]
fn guide_loads_and_shaft_loads_match_the_hand_calculation() {
    let value = |m: &TGantry, state: &[f64], torque: &[f64], id: &str| {
        let mut values = Vec::new();
        m.signals(state, torque, &mut values);
        values[m.signal_infos().iter().position(|s| s.id == id).unwrap()]
    };
    let m = rigid(&["effects.belt_mass = false"]);
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.5, 0.05], &mut state, &mut hold);
    assert!(
        (value(&m, &state, &hold, "axis.x.guide_load") - 11.0 * G).abs() < 1e-9
            && value(&m, &state, &hold, "axis.z.guide_load").abs() < 1e-9
    );
    let pushed = [hold[0] + 0.1, hold[1] + 0.1];
    let (x, z) = (value(&m, &state, &pushed, "axis.x.guide_load"), value(&m, &state, &pushed, "axis.z.guide_load"));
    assert!((x - (107.87 + 95.63)).abs() < 0.01 && (z - (22.95 + 95.63)).abs() < 0.01, "X guide {x} N, Z guide {z} N");
    // The rigid model's belt stays at pretension.
    assert_eq!(value(&m, &state, &hold, "pulley.a.radial_load"), 600.0);

    let m = machine(lossless_config(), &["effects.belt_mass = false"]);
    m.equilibrium(&[0.5, 0.05], &mut state, &mut hold);
    for id in ["pulley.a.radial_load", "pulley.b.radial_load"] {
        let radial = value(&m, &state, &hold, id);
        assert!((radial - 593.46).abs() < 0.02, "{id}: {radial} N");
    }
}

/// One idler as mass at the belt: J / r^2 = 2e-6 / 0.012^2 kg.
const M_IDLER: f64 = 2.0e-6 / (0.012 * 0.012);
/// Both motors and pulleys as mass on one axis, without belt mass: 2 (J_pulley + i^2 J_rotor) / r^2.
const M_MOTORS: f64 = 2.0 * (1.0e-4 + 25.0 * 0.3e-4) / (0.02 * 0.02);

/// Idlers against a hand calculation. Belt passes the two upper carriage idlers at vz, the two lower ones
/// at 2 vx + vz and 2 vx - vz and the Z-bottom idler at 2 vx. In an X move three idlers turn at twice the
/// carriage speed: 3 * 2^2 = 12 idler masses and 3 * 2 = 6 friction forces. In a Z move four turn at the
/// speed of the Z axis: 4 masses, 4 friction forces. One friction force is 0.002 N m / 0.012 m = 1/6 N.
#[test]
fn idlers_add_the_hand_calculated_mass_and_drag() {
    let edit = ["effects.idlers = true", "idler.friction_nm = 0.002", "effects.belt_mass = false"];
    let m = rigid(&edit);
    let (mut state, mut hold, mut d) = (Vec::new(), [0.0; 2], [0.0; N_RIGID]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    // 0.1 N m more on both motors is 50 N in X; 0.05 N m more on A and less on B is 25 N in Z.
    m.derivatives(&state, &[hold[0] + 0.1, hold[1] + 0.1], &mut d);
    assert!((d[2] - 50.0 / (11.0 + M_MOTORS + 12.0 * M_IDLER)).abs() < 1e-9 && d[3].abs() < 1e-9, "{d:?}");
    m.derivatives(&state, &[hold[0] + 0.05, hold[1] - 0.05], &mut d);
    assert!((d[3] - 25.0 / (7.0 + M_MOTORS + 4.0 * M_IDLER)).abs() < 1e-9 && d[2].abs() < 1e-9, "{d:?}");
    // Coasting under the holding torques, only the bearings brake: 1 N in X, 2/3 N in Z.
    state[2] = 0.5;
    m.derivatives(&state, &hold, &mut d);
    assert!((d[2] + 1.0 / (11.0 + M_MOTORS + 12.0 * M_IDLER)).abs() < 1e-9 && d[3].abs() < 1e-9, "{d:?}");
    (state[2], state[3]) = (0.0, 0.3);
    m.derivatives(&state, &hold, &mut d);
    assert!((d[3] + (2.0 / 3.0) / (7.0 + M_MOTORS + 4.0 * M_IDLER)).abs() < 1e-9 && d[2].abs() < 1e-9, "{d:?}");
    // The feedforward knows the mass.
    let (mut with, mut without) = ([0.0; 2], [0.0; 2]);
    m.feedforward_torque(&[0.5, 0.25], &[8.0, 0.0], &mut with);
    rigid(&["effects.belt_mass = false"]).feedforward_torque(&[0.5, 0.25], &[8.0, 0.0], &mut without);
    assert!((with[0] - without[0] - 12.0 * M_IDLER * 8.0 * 0.02 / 10.0).abs() < 1e-12);

    // The elastic model: the carriage alone (11 kg with Z axis and payload) carries the idlers.
    let mut all = vec!["effects.frame_compliance = false", "effects.tool_flex = false"];
    all.extend(edit);
    let m = machine(lossless_config(), &all);
    let mut d = [0.0; N_ELASTIC];
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    state[V + X] = 0.5;
    m.derivatives(&state, &hold, &mut d);
    assert!((d[V + X] + 1.0 / (11.0 + 12.0 * M_IDLER)).abs() < 1e-6, "{}", d[V + X]);
    (state[V + X], state[V + Z]) = (0.0, 0.3);
    m.derivatives(&state, &hold, &mut d);
    assert!((d[V + Z] + (2.0 / 3.0) / (7.0 + 4.0 * M_IDLER)).abs() < 1e-6, "{}", d[V + Z]);
}

/// Cable chain against a hand calculation at two positions. The chain is fixed at x = 0, so 0.3 m + x / 2
/// of it moves with the carriage: 0.5 kg/m * 0.35 m = 0.175 kg at x = 0.1 m, 0.5 * 0.75 = 0.375 kg at 0.9 m.
/// Accelerating at 8 m/s2 takes 1.4 N and 3.0 N more. At 0.5 m/s the chain drags with 3 N, and picking up
/// 0.25 kg per metre takes another 0.25 * 0.5^2 / 2 N.
#[test]
fn cable_chain_adds_the_hand_calculated_force_at_two_positions() {
    let m = rigid(&["effects.cable_chain = true", "cable_chain.drag_n = 3.0", "effects.belt_mass = false"]);
    let plain = rigid(&["effects.belt_mass = false"]);
    for (x, chain) in [(0.1, 0.175), (0.9, 0.375)] {
        let (mut with, mut without) = ([0.0; 2], [0.0; 2]);
        m.feedforward_torque(&[x, 0.25], &[8.0, 0.0], &mut with);
        plain.feedforward_torque(&[x, 0.25], &[8.0, 0.0], &mut without);
        // Force to motor torque: r / (2 i) per motor.
        let extra_force = (with[0] - without[0]) * 10.0 / 0.02;
        assert!((extra_force - chain * 8.0).abs() < 1e-9, "x = {x}: {extra_force} N");
        // The model answers that torque (it holds the Z axis too) with that acceleration.
        let (mut state, mut hold, mut d) = (Vec::new(), [0.0; 2], [0.0; N_RIGID]);
        m.equilibrium(&[x, 0.25], &mut state, &mut hold);
        m.derivatives(&state, &with, &mut d);
        assert!((d[2] - 8.0).abs() < 1e-9 && d[3].abs() < 1e-9, "x = {x}: {d:?}");
        state[2] = 0.5;
        m.derivatives(&state, &hold, &mut d);
        assert!((d[2] + (3.0 + 0.25 * 0.25 / 2.0) / (11.0 + M_MOTORS + chain)).abs() < 1e-9, "x = {x}: {}", d[2]);
    }
}

/// Process force against a hand calculation. While the cycle dwells the tool is pushed with 10 N in X and
/// 20 N in Z. The motors hold against it: A with r / (2 i) (Fx + Fz) = 0.002 m * 30 N = 0.06 N m less, B with
/// r / (2 i) (Fx - Fz) = 0.02 N m more. Friction would take a share of a force this small, so it is off.
#[test]
fn process_force_changes_the_holding_torque_by_the_hand_calculated_amount() {
    let dwell_torque = |process: bool| {
        let mut cfg = Config::parse(&ENTRY.default_config.replace("dwell_s = 0.1", "dwell_s = 1.0")).unwrap();
        for effect in ["guide_friction", "motor_friction", "gearbox_efficiency", "torque_ripple", "tooth_meshing"] {
            cfg.set_text(&format!("effects.{effect} = false")).unwrap();
        }
        cfg.set_text(&format!("effects.process_force = {process}")).unwrap();
        cfg.set_text("process.force_x_n = 10.0").unwrap();
        let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
        let index = ["a", "b"].map(|id| sim.signal_index(&format!("motor.{id}.torque")).unwrap());
        sim.command(sim_components::Command::StartCycle).unwrap();
        // Mean torque over the second half of the first dwell.
        let (mut sum, mut n, mut sample) = ([0.0; 2], 0.0, Vec::new());
        loop {
            sim.step();
            match sim.control.dwell_progress() {
                Some(done) if done > 0.5 => {
                    sim.sample(&mut sample);
                    sum = [sum[0] + sample[index[0]], sum[1] + sample[index[1]]];
                    n += 1.0;
                }
                None if n > 0.0 => return [sum[0] / n, sum[1] / n],
                _ => assert!(sim.time() < 10.0, "the cycle never dwells"),
            }
        }
    };
    let (with, without) = (dwell_torque(true), dwell_torque(false));
    assert!((with[0] - without[0] + 0.06).abs() < 0.02 * 0.06, "motor A: {} N m", with[0] - without[0]);
    assert!((with[1] - without[1] - 0.02).abs() < 0.02 * 0.06, "motor B: {} N m", with[1] - without[1]);
}

/// Hard stops against a hand calculation. Both motors push the carriage into the stop at x = 0 with 0.1 N m
/// each, which is 2 * 0.1 * 5 / 0.02 = 50 N; a stop of 1e6 N/m gives way by 50 um. Against the upper Z stop
/// 0.05 N m on each motor is 25 N and 25 um. Friction would hold part of the force, so it is off.
#[test]
fn a_carriage_pushed_into_the_hard_stop_rests_at_the_hand_calculated_depth() {
    let m = machine(
        ENTRY.config(),
        &[
            "effects.guide_friction = false",
            "effects.motor_friction = false",
            "effects.torque_ripple = false",
            "effects.tooth_meshing = false",
        ],
    );
    for (pose, push, axis, depth) in [([0.0, 0.25], [-0.1, -0.1], X, -50e-6), ([0.5, 0.5], [0.05, -0.05], Z, 25e-6)] {
        let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
        m.equilibrium(&pose, &mut state, &mut hold);
        let torque = [hold[0] + push[0], hold[1] + push[1]];
        let mut rk = Rk4::new(N_ELASTIC);
        for _ in 0..(2.0 / DT) as usize {
            advance(&m, &mut rk, &mut state, &torque, DT, 4);
        }
        let beyond = state[axis] - pose[axis];
        assert!(
            (beyond - depth).abs() < 0.01 * depth.abs(),
            "axis {axis}: {beyond} m beyond the stroke, by hand {depth} m"
        );
        assert!(state[V + axis].abs() < 1e-6, "axis {axis} still moves at {} m/s", state[V + axis]);
    }
}

/// Holding brakes against a hand calculation. Disabled, each motor has to hold m_z g r / (2 i) =
/// 7 * 9.80665 * 0.02 / 10 = 0.137 N m. A brake of 0.15 N m holds the Z axis. One of 0.12 N m slips with its
/// torque: the two brakes carry 2 * 0.12 * 5 / 0.02 = 60 N of the 68.6 N weight, and the rest accelerates the
/// Z axis and both motors, a = 8.65 N / (7 + 4.25) kg = 0.77 m/s2, so it falls 96 mm in half a second. The same in
/// the elastic and in the rigid model (`effects.belt_stretch = false`), where the brakes act on the rotors as they do
/// in the elastic one.
#[test]
fn holding_brakes_hold_the_z_axis_when_they_are_strong_enough() {
    use sim_components::Command;
    for elastic in [true, false] {
        let disabled = |brake_torque: f64| {
            let mut cfg = lossless_config();
            for e in [
                "effects.holding_brake = true",
                "effects.belt_mass = false",
                &format!("motor.brake_torque_nm = {brake_torque:?}"),
                &format!("effects.belt_stretch = {elastic}"),
            ] {
                cfg.set_text(e).unwrap();
            }
            let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
            sim.command(Command::Disable).unwrap();
            sim.run(0.5, |_| {});
            sim
        };
        let z = |sim: &sim_components::Sim| sim.state[Z];
        let mut held = disabled(0.15);
        assert!((z(&held) - 0.35).abs() < 1e-4, "elastic {elastic}: held at {} m", z(&held));
        // Nothing moves a disabled machine; enabled again, the drives hold where it stands.
        assert_eq!(held.command(Command::MoveTo(vec![0.5, 0.2])).unwrap_err().key, "error-disabled");
        held.command(Command::Enable).unwrap();
        held.run(0.3, |_| {});
        assert!((z(&held) - 0.35).abs() < 1e-4 && held.command(Command::MoveTo(vec![0.5, 0.2])).is_ok());

        let fell = 0.35 - z(&disabled(0.12));
        let by_hand = 0.5 * (7.0 * G - 2.0 * 0.12 * 5.0 / 0.02) / (7.0 + M_MOTORS) * 0.5 * 0.5;
        assert!((fell - by_hand).abs() < 0.03 * by_hand, "elastic {elastic}: fell {fell} m, by hand {by_hand} m");
        println!("elastic {elastic}: fell {fell} m, by hand {by_hand} m");
    }
}

/// Fitting: both motors move both axes, yet the fit tells the axes apart. The measured machine has a
/// carriage and a payload 1 kg heavier each (2 kg more for X, 1 kg more for Z and 9.81 N more to hold)
/// and 1.3 times the Coulomb friction; its trace, with noise, is fitted against the unchanged config.
///
/// Each within three standard errors, which hold the noise alone (`identify::difference_share`), and what the rigid
/// model mixes up between the values of a changed machine: the mass by 20 % of its change, the Coulomb factor by 0.03 and
/// the constant force by 3 % of the axis's Coulomb friction. Measured without noise (16 November 2026): X + 2.332 kg
/// (the heavier carriage and payload alone gave + 2.062 kg and 5.6 % more Coulomb friction; the friction 1.3 times as
/// well adds the other 0.27 kg),
/// Coulomb × 1.327, constant − 1.02 N; Z + 1.006 kg, × 1.278, + 9.955 N; the config's own trace fits itself to within
/// one standard error.
#[test]
fn the_fit_tells_the_two_axes_apart() {
    let mut truth = sim_core::testkit::by_hand(ENTRY.config());
    for (path, value) in [
        ("mass.carriage_kg", 5.0),
        ("mass.payload_kg", 3.0),
        ("friction_x.coulomb_n", 19.5),
        ("friction_x.stiction_n", 26.0),
        ("friction_z.coulomb_n", 13.0),
        ("friction_z.stiction_n", 18.2),
        ("motor.friction_coulomb_nm", 0.026),
    ] {
        truth.set_text(&format!("{path} = {value:?}")).unwrap();
    }
    // One axis at a time, each there and back: moving both at once leaves too little to tell them apart.
    let mut sim = sim_components::Sim::new(&ENTRY, &truth).unwrap();
    let mut trace = sim_components::trace::Trace::default();
    for target in [[0.6, 0.35], [0.6, 0.1], [0.1, 0.1], [0.1, 0.35]] {
        sim.command(sim_components::Command::MoveTo(target.to_vec())).unwrap();
        for _ in 0..1300 {
            trace.record(&sim);
            sim.run(1e-3, |_| {});
        }
    }
    let mut noise = sim_core::testkit::Noise(1);
    for m in &mut trace.motors {
        for row in 0..m.torque.len() {
            m.torque[row] += 0.005 * noise.next();
            m.speed[row] += 0.1 * noise.next();
            m.angle[row] += 1e-5 * noise.next();
        }
    }
    let fits =
        sim_components::identify::fit_rigid(&ENTRY, &sim_core::testkit::by_hand(ENTRY.config()), &trace).unwrap();
    // Per axis: more mass in kg, the factor on the Coulomb friction, more constant force in N.
    for (fit, expected) in fits.iter().zip([[2.0, 1.3, 0.0], [1.0, 1.3, G]]) {
        let fit = fit.as_ref().unwrap();
        let found = [fit.fitted[0] - fit.config[0], fit.fitted[2] / fit.config[2], fit.fitted[3] - fit.config[3]];
        let errors = [fit.error[0], fit.error[2] / fit.config[2], fit.error[3]];
        let model = [0.2 * expected[0], 0.03, 0.03 * fit.config[2]];
        for q in 0..3 {
            assert!(
                (found[q] - expected[q]).abs() < 3.0 * errors[q] + model[q],
                "value {q}: {} ± {}, expected {}",
                found[q],
                errors[q],
                expected[q]
            );
        }
        assert!(errors[0] < 0.2 && errors[1] < 0.05 && errors[2] < 0.6, "{errors:?}");
    }
}

/// The circle of `path_error_on_a_circle_matches_the_hand_calculation`, given as two full turns (after a `line`
/// to the start, which a full turn as the first piece needs) and timed by
/// the path planner instead of by hand. With both axes limited to 0.25 m/s the planner runs the circle of
/// radius 50 mm at that speed, which is the 5 rad/s of the hand calculation, so the path error and the
/// distance behind the setpoint are the same as there.
#[test]
fn a_circle_timed_by_the_planner_gives_the_hand_calculated_path_error() {
    let mut cfg = lossless_config();
    for e in [
        "effects.belt_stretch = false",
        "effects.velocity_feedforward = false",
        "effects.encoder_resolution = false",
        "effects.velocity_filter = false",
        "effects.torque_filter = false",
        "effects.drive_delay = false",
        "start.pose = [0.55, 0.25]",
        "axis.x.max_velocity_m_s = 0.25",
        "axis.z.max_velocity_m_s = 0.25",
    ] {
        cfg.set_text(e).unwrap();
    }
    let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let turns =
        sim_components::path::parse("line,0.55,0.25\narc,0.55,0.25,0.5,0.25,ccw\narc,0.55,0.25,0.5,0.25,ccw").unwrap();
    let points = sim.plan_path(&turns, false).unwrap();
    // Two turns at 0.25 m/s take 2.51 s; the planner adds the two ramps, and every pose is on the circle.
    let (radius, w) = (0.05, 0.25 / 0.05);
    let steady = 2.0 * std::f64::consts::TAU / w;
    let duration = points[points.len() - 1].0;
    assert!(duration > steady && duration < steady + 0.4, "{duration} s");
    assert!(points.iter().all(|(_, p)| ((p[0] - 0.5).hypot(p[1] - 0.25) - radius).abs() < 1e-12));
    let fastest =
        points.windows(2).map(|w| (w[1].1[0] - w[0].1[0]).hypot(w[1].1[1] - w[0].1[1]) / 1e-3).fold(0.0, f64::max);
    assert!((fastest - 0.25).abs() < 1e-4, "{fastest} m/s");

    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    let kv = cfg.f64("drive.kv_1_s").unwrap();
    let gain = 1.0 / (1.0 + (w / kv).powi(2)).sqrt();
    let (off_path, behind) = (radius * (1.0 - gain), radius * (w / kv) * gain);
    assert!(
        (load.path_error_peak - off_path).abs() < 0.1 * off_path,
        "{} m off the path, by hand {off_path} m",
        load.path_error_peak
    );
    assert!(
        (load.tracking_error_peak - behind).abs() < 0.1 * behind,
        "{} m behind, by hand {behind} m",
        load.tracking_error_peak
    );
}

/// Time-optimal timing of a path: a line, an arc of radius 0.1 m and a line, tangent to each other.
/// (a) It is shorter than the plan within the axis limits: 1.395 s against 1.83 s (1.429 s with one limit per
/// piece). (The plan without a jerk limit took 0.69 s and asked the motors for more than they have on a tight
/// arc.) (b) No pose uses more than the plan promises, by differences (`plan_use`, margin 0.1 %): the motors'
/// share of the torque-speed curve (`profile.torque_reserve`, 0.8), their rated speed (the maximum speed is set to it
/// here) and the jerk limits of the axes. (c) A limit is active, used to 97 % or more, at over 60 % of the poses. With
/// the config's motor that is the jerk at 59 % and the rated speed at 10 %; the torque stays at 0.16 of its share,
/// because at 100 m/s^3 the lines are too short to reach it. With a motor of 0.6 N m and a jerk limit of 2000 m/s^3
/// (and no motor friction or gearbox loss, which the plan keeps back) it is the torque at
/// 33 % of the poses, the speed at 38 % and the jerk at 5 %. The other poses are on the arc, where the ramps get
/// 0.4 of the jerk and the jerk the curve takes holds the speed below what the motors allow, and the steady
/// cycles on either side of a junction. (d) Run on the full model with
/// all default effects, the plan stays on the torque-speed curve.
#[test]
fn the_time_optimal_plan_is_shorter_keeps_a_limit_active_and_stays_on_the_torque_speed_curve() {
    let pieces = sim_components::path::parse(
        "line,0.5,0.35
arc,0.6,0.25,0.5,0.25,cw
line,0.6,0.05",
    )
    .unwrap();
    // The plan of a config, its duration, the share of its poses with a limit active and the most each limit is used.
    let plan = |edits: &[&str]| {
        let mut cfg = ENTRY.config();
        // The motors' maximum speed at their rated speed: above it the plan would follow their curves (limits.rs).
        cfg.set_text("drive.max_speed_rad_s = 314.0").unwrap();
        for e in edits {
            cfg.set_text(e).unwrap();
        }
        let sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
        let points = sim.plan_path(&pieces, true).unwrap();
        // The speed as a share of what the plan may use, 0.99 of the maximum as before the belts' share (`kept`).
        let jerk = ["x", "z"].map(|a| cfg.f64(&format!("axis.{a}.max_jerk_m_s3")).unwrap());
        let scale = 0.99 / (1.0 - kept(&sim, jerk, 314.0));
        let used: Vec<_> = plan_use(&sim, &cfg, &points)
            .into_iter()
            .map(|mut u| {
                u[1] *= scale;
                u
            })
            .collect();
        let active = |limit: usize| used.iter().filter(|u| u[limit] >= 0.97).count() as f64 / used.len() as f64;
        let share = used.iter().filter(|u| u.iter().any(|u| *u >= 0.97)).count() as f64 / used.len() as f64;
        let most = most_used(&used);
        println!(
            "{edits:?}: {} s, a limit active at {share} of the poses (torque {}, speed {}, jerk {}), most used {most:?}",
            points[points.len() - 1].0,
            active(0),
            active(1),
            active(2)
        );
        assert!(
            share > 0.6 && most.iter().all(|m| *m <= 1.001),
            "{edits:?}: a limit active at {share} of the poses, used to {most:?}"
        );
        (sim, points, most)
    };
    let (mut sim, points, most) = plan(&[]);
    // The speed to the 0.99 of what the plan may use (`path::SPEED_KEPT`, the belts' `kept` scaled out above).
    assert!(most[1] > 0.989 && most[2] > 0.999, "speed and jerk used to {most:?}");
    let (duration, within_axis_limits) = (points[points.len() - 1].0, sim.plan_path(&pieces, false).unwrap());
    let slow = within_axis_limits[within_axis_limits.len() - 1].0;
    assert!(duration < 0.8 * slow, "{duration} s as fast as the motors allow, {slow} s within the axis limits");
    // Without the motors' friction and the gearboxes' loss, which the plan keeps back from the curve (0.02 N m and more, a
    // twentieth of the small motor's 0.48 N m; 5 % of what passes the gearbox) and the loss-free rigid torque does not
    // show.
    let most = plan(&[
        "drive.peak_torque_nm = 0.6",
        "axis.x.max_jerk_m_s3 = 2000.0",
        "axis.z.max_jerk_m_s3 = 2000.0",
        "effects.motor_friction = false",
        "effects.gearbox_efficiency = false",
    ])
    .2;
    // The speed to the 0.99 of the motors' maximum the plan keeps (`path::SPEED_KEPT`).
    assert!(
        most[0] > 0.999 && most[1] > 0.989 && most[2] > 0.999,
        "a small motor: torque, speed and jerk used to {most:?}"
    );

    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    for m in &load.motors {
        assert!(
            m.utilisation < 0.6 && m.peak_speed < 1.03 * 314.0,
            "utilisation {}, {} rad/s",
            m.utilisation,
            m.peak_speed
        );
    }
    assert!(load.path_error_peak < 1e-3, "{} m off the path", load.path_error_peak);
}

/// With `profile.path_tolerance_m` both planners time the same path: the one with transition curves, whose arc
/// has moved in by the tolerance. Each plan's poses are nowhere further from the given line, arc and line
/// than the 0.1 mm the simulator reports, reach that on the arc, and end on the target; within the axis
/// limits the path takes 1.59 s where it took 1.83 s, and as fast as the motors allow 1.10 s (1.20 s with one limit
/// per piece).
#[test]
fn both_planners_time_the_path_with_its_transition_curves() {
    let pieces = sim_components::path::parse("line,0.5,0.35\narc,0.6,0.25,0.5,0.25,cw\nline,0.6,0.05").unwrap();
    let mut cfg = ENTRY.config();
    let given = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    assert_eq!(given.path_deviation(&pieces, false).unwrap(), 0.0);
    cfg.set_text("profile.path_tolerance_m = 1.0e-4").unwrap();
    let sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let reported = sim.path_deviation(&pieces, false).unwrap();
    assert!((reported - 1e-4).abs() < 1e-9, "{reported} m");
    let off = |p: &[f64]| {
        if p[0] <= 0.5 {
            (p[1] - 0.35).abs()
        } else if p[1] <= 0.25 {
            (p[0] - 0.6).abs()
        } else {
            ((p[0] - 0.5).hypot(p[1] - 0.25) - 0.1).abs()
        }
    };
    let mut durations = Vec::new();
    for time_optimal in [false, true] {
        let points = sim.plan_path(&pieces, time_optimal).unwrap();
        let furthest = points.iter().map(|p| off(&p.1)).fold(0.0, f64::max);
        // The setpoint the path starts from is a few micrometres from the configured start pose.
        assert!(
            furthest <= reported + 1e-5 && furthest > 0.99 * reported,
            "time-optimal {time_optimal}: {furthest} m off the given path"
        );
        let last = &points[points.len() - 1];
        assert!((last.1[0] - 0.6).abs() < 1e-9 && (last.1[1] - 0.05).abs() < 1e-9, "ends at {:?}", last.1);
        durations.push(last.0);
    }
    let slow = given.plan_path(&pieces, false).unwrap();
    let slow = slow[slow.len() - 1].0;
    assert!(
        durations[0] < 0.9 * slow && durations[1] < 0.8 * durations[0],
        "{durations:?} s with transition curves, {slow} s without"
    );
}

/// How much each pose of a plan uses of what the time-optimal planner promises, from the planned poses by
/// differences over one cycle, at rest before and after: the largest motor torque of the rigid model over
/// `profile.torque_reserve` times the torque-speed curve, motor speed over the maximum speed (`drive.max_speed_rad_s`,
/// up to which the plan may turn a motor along its curve since 14 November), and axis jerk over the axis's limit.
fn plan_use(sim: &sim_components::Sim, cfg: &Config, points: &[(f64, Vec<f64>)]) -> Vec<[f64; 3]> {
    let (c, reserve, fastest) =
        (1e-3, cfg.f64("profile.torque_reserve").unwrap(), cfg.f64("drive.max_speed_rad_s").unwrap());
    let pose = |i: isize| &points[i.clamp(0, points.len() as isize - 1) as usize].1;
    // The motor gives the load's torque (the rigid one less what turns rotor and gearbox input) over the gearbox's
    // efficiency where it drives the load, times it where the load drives it (braking).
    let eta =
        if cfg.bool("effects.gearbox_efficiency").unwrap() { cfg.f64("gearbox.efficiency").unwrap() } else { 1.0 };
    let inertia =
        cfg.f64("motor.rotor_inertia_kgm2").unwrap() + cfg.f64("gearbox.inertia_at_input_kgm2").unwrap_or(0.0);
    let mut all = Vec::new();
    for i in 0..points.len() as isize {
        let mut used = [0f64; 3];
        let (a, p, b, b2) = (pose(i - 1), pose(i), pose(i + 1), pose(i + 2));
        let acc = [(b[0] - 2.0 * p[0] + a[0]) / (c * c), (b[1] - 2.0 * p[1] + a[1]) / (c * c)];
        let (mut torque, mut ahead, mut here, mut behind) = ([0.0; 2], [0.0; 2], [0.0; 2], [0.0; 2]);
        sim.machine.feedforward_torque(p, &acc, &mut torque);
        sim.machine.inverse(b, &mut ahead);
        sim.machine.inverse(p, &mut here);
        sim.machine.inverse(a, &mut behind);
        for k in 0..2 {
            let speed = (ahead[k] - here[k]) / c;
            let rotor = inertia * (ahead[k] - 2.0 * here[k] + behind[k]) / (c * c);
            let load = torque[k] - rotor;
            torque[k] = rotor + if load * speed >= 0.0 { load / eta } else { load * eta };
            let (low, high) = sim.control.torque_curve(speed);
            let jerk = (b2[k] - 3.0 * b[k] + 3.0 * p[k] - a[k]) / (c * c * c);
            used = [
                used[0].max(torque[k] / (reserve * if torque[k] >= 0.0 { high } else { low })),
                used[1].max(speed.abs() / fastest),
                used[2].max(jerk.abs() / sim.machine.axes()[k].max_jerk),
            ];
        }
        all.push(used);
    }
    all
}

/// The belt's tension is a limit of the time-optimal plan. Default config, jerk 300 m/s^3, a line along X from (0.7,
/// 0.35) to (0.95, 0.35), and `ratings.belt_max_tension_n` = 400 N. The rigid model: the belt pulls the carriage, Z
/// axis and payload, m = 4 + 5 + 2 = 11 kg, F_x = m a, and holds the Z axis and the belt's vertical runs, F_z = (7 +
/// 0.16) kg * g = 70.22 N; the sections are L1 = 0.3 + x + z, L2 = 2.6 - 2 z, L3 = 1.3 - x + z long (4.2 m together at
/// z = 0.35), and with sum (T_i - P) L_i = 0 section 3 carries T = 300 - 70.22 * 0.95 / 4.2 + m a (L1 + 0.95) / 4.2
/// accelerating. At rest that is 284.12 N; at x = 0.95 (L1 = 1.6, the pose of the line where it rises most) by 6.679 N
/// per m/s^2, and with `profile.tension_margin_n` = 31 N and `profile.tension_reserve` = 0.5 the plan may use 0.5 *
/// (400 - 31 - 284.12) = 42.44 N of it: a = 6.355 m/s^2. The plan without the belt as a limit goes to 19.3 m/s^2 and
/// fails `belt-tension` on the full model (425 N). The plan with it takes the limit at each pose (`belt_bound`): where
/// it accelerates, x = 0.7 to 0.8, 42.44 N / (11 kg * 2.3 / 4.2) = 7.05 m/s^2 at x = 0.7, more than the 6.355 m/s^2 of
/// the far end (the plan with one limit per piece took that all along); no pose accelerates harder than its bound by
/// 0.2 % and one reaches it within 0.5 %; its rigid tension reaches the 326.6 N the plan allows within 1 %, and the
/// full model, friction and belt vibration on top, passes `belt-tension`.
#[test]
fn the_time_optimal_plan_keeps_the_belt_within_its_tension_limit() {
    let pieces = sim_components::path::parse("line,0.95,0.35").unwrap();
    let run = |rated: f64| {
        let mut cfg = hand_config();
        for e in ["axis.x.max_jerk_m_s3 = 300.0", "axis.z.max_jerk_m_s3 = 300.0", "start.pose = [0.7, 0.35]"] {
            cfg.set_text(e).unwrap();
        }
        cfg.set_text(&format!("ratings.belt_max_tension_n = {rated:?}")).unwrap();
        let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
        let points = sim.plan_path(&pieces, true).unwrap();
        // The most acceleration along X, the most of it against the bound at its pose and the most tension of the rigid
        // model, by differences over the planned poses.
        let (c, mut most_acc, mut most_used, mut most_tension) = (1e-3, 0f64, 0f64, 0f64);
        for w in points.windows(3) {
            let acc = [(w[2].1[0] - 2.0 * w[1].1[0] + w[0].1[0]) / (c * c), 0.0];
            let mut tensions = Vec::new();
            sim.machine.rigid_tensions(&w[1].1, &acc, &mut tensions);
            most_acc = most_acc.max(acc[0].abs());
            most_used = most_used.max(acc[0].abs() / belt_bound(w[1].1[0]));
            most_tension = tensions.iter().fold(most_tension, |m, t| m.max(*t));
        }
        let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
        let mut judged = cfg.clone();
        judged.set_text("ratings.belt_max_tension_n = 400.0").unwrap();
        let verdict = sim_components::analysis::verdicts(&judged, &load)
            .unwrap()
            .into_iter()
            .find(|v| v.check == "belt-tension")
            .unwrap();
        println!(
            "limit {rated} N: {most_acc} m/s^2, {most_used} of the bound, rigid {most_tension} N, simulated {} N",
            verdict.value
        );
        (most_acc, most_used, most_tension, verdict)
    };
    // The tension law of the rigid model, by hand, at rest and accelerating at x = 0.9.
    let machine = (ENTRY.build)(&hand_config()).unwrap();
    let mut at = Vec::new();
    machine.rigid_tensions(&[0.9, 0.35], &[10.0, 0.0], &mut at);
    // At x = 0.9: L1 = 1.55, L3 = 0.75.
    let weight = 7.16 * 9.80665;
    assert!((at[2] - (300.0 - weight * 0.95 / 4.2 + 110.0 * 1.55 / 4.2 + 110.0 * 0.95 / 4.2)).abs() < 1e-9, "{at:?}");
    assert!((at[0] - (300.0 - weight * 0.95 / 4.2 - 110.0 * (0.95 + 0.75) / 4.2)).abs() < 1e-9, "{at:?}");
    let (still, room) = (300.0 - weight * 0.95 / 4.2, 0.5 * (400.0 - 31.0 - (300.0 - weight * 0.95 / 4.2)));
    let allowed = room / (11.0 * (1.6 + 0.95) / 4.2);
    assert!((allowed - 6.3548).abs() < 5e-4 && (still + room - 326.559).abs() < 0.01, "{allowed}");
    assert!(
        (belt_bound(0.95) - allowed).abs() < 1e-9 && (belt_bound(0.7) - 7.0456).abs() < 5e-4,
        "{} {}",
        belt_bound(0.95),
        belt_bound(0.7)
    );
    let (old_acc, ..) = run(1e12);
    assert!(old_acc > 1.3 * allowed && !run(1e12).3.ok, "{old_acc} m/s^2");
    let (acc, used, tension, new) = run(400.0);
    assert!(
        used <= 1.002 && used > 0.995 && acc > 1.05 * allowed,
        "{acc} m/s^2, {used} of the bound at its pose, the far end allows {allowed}"
    );
    assert!(tension <= (still + room) * 1.001 && tension >= 0.99 * (still + room), "{tension} N");
    assert!(new.ok, "{new:?}");
}

/// The share of a motor's top speed `top` that the time-optimal plan keeps back on the T-gantry with the axes' jerk
/// limits `jerk` (X, Z): the velocity loops' 1 % (`path::SPEED_KEPT`, the precontrol full) and the belt trains' twist
/// (`Machine::trains`, `path::train_speed`) at the motors' jerk (jx + jz) ratio / r, each motor turning (x +- z) ratio
/// / r, the more of the two motors. The jerks these tests use are far slower than the trains' swing, so the jerk binds,
/// not a step of the motors' acceleration.
fn kept(sim: &sim_components::Sim, jerk: [f64; 2], top: f64) -> f64 {
    let j = (jerk[0] + jerk[1]) * 5.0 / 0.02;
    let trains = sim.machine.trains(sim.control.planned_pos());
    let most =
        trains.iter().flatten().map(|t| sim_components::path::train_speed(*t, j, f64::INFINITY)).fold(0.0, f64::max);
    0.01 + most / top
}

/// The most acceleration along X that the belt allows the time-optimal plan at x on the default T-gantry (z = 0.35) rated
/// 400 N, by hand: each section may change by 0.5 * (400 - 31 - 284.12) = 42.44 N either way (see the test above), and
/// accelerating 11 kg along X changes section 3 by 11 (L1 + 0.95) / 4.2 = 11 (1.6 + x) / 4.2 and section 1 by
/// 11 (L3 + 0.95) / 4.2 = 11 (2.6 - x) / 4.2 per m/s^2.
fn belt_bound(x: f64) -> f64 {
    let room = 0.5 * (400.0 - 31.0 - (300.0 - 7.16 * 9.80665 * 0.95 / 4.2));
    room / (11.0 * (1.6 + x).max(2.6 - x) / 4.2)
}

/// Limits that change within a piece: a line along X from (0.1, 0.35) to (0.9, 0.35) at 300 m/s^3, the belt rated
/// 400 N. The belt allows 42.44 N / (11 kg * 2.5 / 4.2) = 6.482 m/s^2 at both ends and up to 7.7 m/s^2 in the middle
/// (with the belt's vertical runs' 0.16 kg in the weight since 21 November; 6.455 m/s^2 before, which the times below
/// were worked out with: now 0.8583 s for the one-limit plan)
/// (`belt_bound`). The plan with one limit per piece took 6.455 m/s^2 all along: distance / v + v / a + a / j =
/// 0.8 / 1.2559 + 1.2559 / 6.455 + 6.455 / 300 = 0.8531 s (v the rated speed; it planned that; since 15 November the
/// rated speed less 1 %, 1.2433 m/s, 0.8576 s; since 20 November less 1.31 % with the belts' twist (`kept`), 1.2394 m/s,
/// 0.8590 s; and the point-by-point plan is quicker by less than the 1 ms it is read to). The plan point by
/// point accelerates as the bound rises along its ramp, 6.455 m/s^2 at x = 0.1 to 6.73 m/s^2 at x = 0.23 where the ramp
/// ends: the ramp takes the integral of dv / a(x), with x = 0.1 + v^2 / (2 * 6.6), 1.2559 * 2.5 / 16.137 - 1.2559^3 /
/// (6 * 6.6) / 16.137 = 0.1915 s instead of 0.1946 s, but covers less of the line at the top speed, so the line takes
/// 1.4 ms less (0.8517 s). Every planned pose keeps the acceleration within its bound (0.2 %), the rigid tensions within 42.26 N
/// of holding, the motors within torque and speed and the axes within their jerk limit (`plan_use`). The plan that
/// follows the limit (14 November) takes the bound at each place between places as straight instead of the lowest of
/// three places: 0.851565 s against the 0.851693 s of 13 November (`sim-cli`, before rounding up to the cycle), told
/// apart here on a profile cycle of 125 us, where the earlier plan ended at 0.85175 s.
#[test]
fn the_time_optimal_plan_takes_the_belt_limit_where_it_is_along_a_line() {
    let mut cfg = hand_config();
    // The motors' maximum speed at their rated speed: above it the plan would follow their curves (limits.rs).
    for e in [
        "axis.x.max_jerk_m_s3 = 300.0",
        "axis.z.max_jerk_m_s3 = 300.0",
        "ratings.belt_max_tension_n = 400.0",
        "drive.max_speed_rad_s = 314.0",
    ] {
        cfg.set_text(e).unwrap();
    }
    let sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let points = sim.plan_path(&sim_components::path::parse("line,0.9,0.35").unwrap(), true).unwrap();
    let duration = points[points.len() - 1].0;
    // The top speed: the rated 1.2559 m/s less what the plan keeps back of a speed rating (15 November: 1 %; 20 November
    // the belts' twist on top, `kept`).
    let v = (1.0 - kept(&sim, [300.0, 300.0], 314.0)) * 1.2559;
    let by_hand = 0.8 / v + v / belt_bound(0.9) + belt_bound(0.9) / 300.0;
    assert!(
        (belt_bound(0.9) - 6.4819).abs() < 1e-3 && (by_hand - 0.8583).abs() < 1e-4,
        "{} m/s^2, {by_hand} s",
        belt_bound(0.9)
    );
    assert!(duration < by_hand && duration > by_hand - 2.5e-3, "{duration} s, with one limit per piece {by_hand} s");
    let (c, mut of_bound, mut hardest, mut most_change) = (1e-3, 0f64, 0f64, 0f64);
    for w in points.windows(3) {
        let acc = [(w[2].1[0] - 2.0 * w[1].1[0] + w[0].1[0]) / (c * c), 0.0];
        let (mut moving, mut still) = (Vec::new(), Vec::new());
        sim.machine.rigid_tensions(&w[1].1, &acc, &mut moving);
        sim.machine.rigid_tensions(&w[1].1, &[0.0, 0.0], &mut still);
        most_change = moving.iter().zip(&still).fold(most_change, |m, (a, b)| m.max((a - b).abs()));
        of_bound = of_bound.max(acc[0].abs() / belt_bound(w[1].1[0]));
        hardest = hardest.max(acc[0].abs());
    }
    let room = 0.5 * (400.0 - 31.0 - (300.0 - 7.16 * 9.80665 * 0.95 / 4.2));
    assert!(
        of_bound <= 1.002 && of_bound > 0.995 && hardest > 1.03 * belt_bound(0.9),
        "{of_bound} of the bound, {hardest} m/s^2"
    );
    assert!(most_change <= 1.001 * room && most_change > 0.99 * room, "{most_change} N of {room} N");
    let used = most_used(&plan_use(&sim, &cfg, &points));
    assert!(used.iter().all(|u| *u <= 1.001), "torque, speed and jerk used to {used:?}");
    println!(
        "{duration} s (one limit per piece {by_hand} s), {of_bound} of the bound, hardest {hardest} m/s^2, {most_change} N"
    );
    for e in ["profile.cycle_s = 125.0e-6", "profile.setpoint_interval_s = 125.0e-6"] {
        cfg.set_text(e).unwrap();
    }
    let fine = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let points = fine.plan_path(&sim_components::path::parse("line,0.9,0.35").unwrap(), true).unwrap();
    let duration = points[points.len() - 1].0;
    // Before 15 November (top speed 1.2559 m/s) 0.851565 s against the 0.851693 s of 13 November; since then 0.8561 s
    // at 1.2434 m/s, quicker than one limit per piece.
    assert!(duration < by_hand - 1e-3 && duration > by_hand - 2.5e-3, "{duration} s, one limit per piece {by_hand} s");
}

/// The guides' load rating limits the time-optimal plan (`Machine::rigid_guide_loads`): along X at z = 0.35 m the Z axis
/// and its payload (7 kg) tilt on the X carriage, 2 * 7 kg * a * (0.3 - 0.35) / 0.12 m, so the X guide carries the weight
/// of all it moves (11 kg * 9.80665 = 107.87 N) and 5.833 kg times the X acceleration; the Z guide 7 kg * a * (1 +
/// 0.8333) = 12.833 kg times it. Rated 150 N, of which the plan keeps `profile.torque_reserve` (0.8, as of the motors'
/// torques: 120 N), the X guide binds: a = (120 - 107.87) / 5.833 = 2.0789 m/s^2 (the motors allow 11.2, the Z guide
/// 120 / 12.833 = 9.35). The line 0.1 -> 0.9 m at the rated speed 1.2559 m/s and 100 m/s^3 then takes
/// 0.8 / 1.2559 + 1.2559 / 2.0789 + 2.0789 / 100 = 1.2619 s. (Before 14 November the guides kept no reserve: 7.222 m/s^2.)
#[test]
fn the_guide_load_rating_limits_the_time_optimal_acceleration() {
    let mut cfg = ENTRY.config();
    cfg.set_text("ratings.guide_max_load_n = 150.0").unwrap();
    let a: f64 = (0.8 * 150.0 - 11.0 * 9.80665) / (7.0 * 2.0 * 0.05 / 0.12);
    let by_hand: f64 = 0.8 / 1.2559 + 1.2559 / a + a / 100.0;
    assert!((a - 2.0789).abs() < 1e-4 && (by_hand - 1.2619).abs() < 1e-4, "{a} m/s^2, {by_hand} s");
    let sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    let points = sim.plan_path(&sim_components::path::parse("line,0.9,0.35").unwrap(), true).unwrap();
    let (c, mut hardest, mut heaviest) = (1e-3, 0f64, 0f64);
    for w in points.windows(3) {
        let acc = [(w[2].1[0] - 2.0 * w[1].1[0] + w[0].1[0]) / (c * c), 0.0];
        let mut loads = Vec::new();
        sim.machine.rigid_guide_loads(&w[1].1, &acc, &mut loads);
        hardest = hardest.max(acc[0].abs());
        heaviest = loads.iter().fold(heaviest, |m, [rest, moving]| m.max(rest + moving.abs()));
    }
    let duration = points[points.len() - 1].0;
    assert!((hardest - a).abs() < 2e-3 * a && heaviest <= 120.0 * 1.0005, "{hardest} m/s^2, {heaviest} N");
    // The acceleration to 2e-3 of the hand value is v / a to 2e-3 too: 1.2 ms of the 0.6 s at it.
    assert!((duration - by_hand).abs() < 2.5e-3, "{duration} s, by hand {by_hand} s");
    let used = most_used(&plan_use(&sim, &cfg, &points));
    assert!(used.iter().all(|u| *u <= 1.001), "torque, speed and jerk used to {used:?}");
    // The loads as `guide_loads` gives them to the signals.
    let mut loads = Vec::new();
    sim.machine.rigid_guide_loads(&[0.5, 0.35], &[2.0, 0.0], &mut loads);
    assert!(
        (loads[0][0] - 107.873).abs() < 1e-3
            && (loads[0][1] + 11.667).abs() < 1e-3
            && (loads[1][1] - 25.667).abs() < 1e-3
    );
}

/// The tenth review's paths, as fast as the motors and a belt rated 330 to 1500 N allow (330 N with the default axis
/// limits, the others with them raised to 40 m/s^2, 2000 m/s^3 and 2 m/s so that the belt is what limits): with the share alone (0.8, no margin) the full
/// model went 1.4 to 6.9 N above the rating and the slack side to 0 N. A ramp of acceleration quick against the belt's
/// period overshoots by up to the change itself, so the rigid model may use half the room, less the friction the
/// belt pulls (`profile.tension_margin_n`): the full model keeps both ratings on every one, or the plan is refused as
/// the holding tension leaves no room (340 N: up to 310 N held, less 31 N margin).
#[test]
fn the_full_model_keeps_the_belt_ratings_on_a_time_optimal_plan_at_high_jerk() {
    let reviewed = "line,0.9,0.3\nline,0.1,0.05\nline,0.5,0.4";
    let refused = |rated: f64| rated <= 340.0;
    for (path, rated, fast) in [
        (reviewed, 330.0, false),
        (reviewed, 340.0, true),
        (reviewed, 360.0, true),
        (reviewed, 400.0, true),
        (reviewed, 1500.0, true),
        ("line,0.7,0.35\nline,0.95,0.35\nline,0.2,0.1\nline,0.9,0.05\nline,0.5,0.35", 400.0, true),
    ] {
        let mut cfg = ENTRY.config();
        if fast {
            for (axis, key, value) in ["x", "z"].into_iter().flat_map(|a| {
                [(a, "max_jerk_m_s3", 2000.0), (a, "max_acceleration_m_s2", 40.0), (a, "max_velocity_m_s", 2.0)]
            }) {
                cfg.set_text(&format!("axis.{axis}.{key} = {value:?}")).unwrap();
            }
        }
        cfg.set_text(&format!("ratings.belt_max_tension_n = {rated:?}")).unwrap();
        let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
        let points = match sim.plan_path(&sim_components::path::parse(path).unwrap(), true) {
            Ok(points) => points,
            Err(e) => {
                assert!(e.key == "error-path-tension" && refused(rated), "{rated} N: {}", e.key);
                continue;
            }
        };
        assert!(!refused(rated), "{rated} N planned");
        let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
        let (low, high) = load.belt_tension.unwrap();
        println!("{rated} N, fast {fast}: {low:.2} to {high:.2} N");
        assert!(high <= rated && low > 0.0, "{rated} N, fast {fast}: {low} to {high} N");
    }
}

/// The most that any pose of `plan_use` uses of each of the three limits.
fn most_used(used: &[[f64; 3]]) -> [f64; 3] {
    used.iter().fold([0.0; 3], |most, u| [most[0].max(u[0]), most[1].max(u[1]), most[2].max(u[2])])
}

/// The third review's scenario: a line, a quarter turn of 5 mm radius and a line, as fast as the motors allow,
/// as given and with transition curves. The plan's moving mean carried the speed of the lines through the
/// arc: 10.5 times the torque-speed curve on the full model. Now every planned pose keeps the motors within
/// the reserve and the rated speed and the axes within their jerk limits (by differences, margin 1 %), the
/// path ends on its end point, and on the full model with all default effects the motors stay on the curve.
#[test]
fn a_time_optimal_plan_through_a_tight_arc_stays_within_torque_speed_and_jerk() {
    let pieces = sim_components::path::parse("line,0.5,0.35\narc,0.505,0.345,0.5,0.345,cw\nline,0.505,0.05").unwrap();
    for tolerance in [0.0, 1e-4, 1e-3] {
        let mut cfg = ENTRY.config();
        cfg.set_text(&format!("profile.path_tolerance_m = {tolerance:?}")).unwrap();
        let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
        let points = sim.plan_path(&pieces, true).unwrap();
        let (used, last) = (most_used(&plan_use(&sim, &cfg, &points)), &points[points.len() - 1]);
        assert!(used.iter().all(|u| *u <= 1.001), "tolerance {tolerance} m: torque, speed and jerk used to {used:?}");
        assert!((last.1[0] - 0.505).abs() < 1e-9 && (last.1[1] - 0.05).abs() < 1e-9, "ends at {:?}", last.1);
        let duration = last.0;
        let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
        let utilisation = load.motors.iter().map(|m| m.utilisation).fold(0.0, f64::max);
        assert!(utilisation < 1.0, "tolerance {tolerance} m: utilisation {utilisation}");
        println!("tolerance {tolerance} m: {duration} s, used {used:?}, utilisation {utilisation}");
    }
}

/// 200 paths of two to five lines, arcs and splines that leave each other tangentially, inside the workspace:
/// arcs of 2 mm to 300 mm radius, pieces of 1 mm to 400 mm, splines of one to three via points, each up to
/// 0.6 rad off the direction to the one before. Half of them have a path tolerance, and half a motor of
/// 0.6 N m with a jerk limit of 2000 m/s^3, so that the torque limits the plan (with the config's values the
/// jerk does). Every plan as fast as the motors allow keeps torque, speed and jerk within their limits at
/// every planned pose (`plan_use`, margin 0.1 %) and ends on the end of the path.
#[test]
fn time_optimal_plans_of_random_paths_stay_within_torque_speed_and_jerk() {
    use sim_components::path::Piece;
    let mut noise = sim_core::testkit::Noise(3);
    // The generator's own last draw: evenly spread, which the sum that `next` returns is not.
    let mut uniform = |low: f64, high: f64| {
        noise.next();
        low + (high - low) * (noise.0 >> 11) as f64 / (1u64 << 53) as f64
    };
    let (mut worst, mut planned, mut longest) = ([0f64; 3], 0, 0f64);
    while planned < 200 {
        let mut cfg = ENTRY.config();
        cfg.set_text(&format!("start.pose = [{:?}, {:?}]", uniform(0.05, 0.95), uniform(0.05, 0.45))).unwrap();
        let tolerance = if planned % 2 == 1 { 10f64.powf(uniform(-5.0, -3.0)) } else { 0.0 };
        cfg.set_text(&format!("profile.path_tolerance_m = {tolerance:?}")).unwrap();
        if planned / 2 % 2 == 1 {
            for e in ["drive.peak_torque_nm = 0.6", "axis.x.max_jerk_m_s3 = 2000.0", "axis.z.max_jerk_m_s3 = 2000.0"] {
                cfg.set_text(e).unwrap();
            }
        }
        let sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
        let (mut here, mut heading) = (sim.control.planned_pos().to_vec(), uniform(0.0, std::f64::consts::TAU));
        let inside = |p: &[f64]| p.iter().zip(sim.machine.axes()).all(|(p, a)| *p > a.min + 1e-3 && *p < a.max - 1e-3);
        let (mut pieces, mut fits) = (Vec::new(), true);
        for _ in 0..uniform(2.0, 6.0) as usize {
            let length = uniform(1e-3f64.ln(), 0.4f64.ln()).exp();
            let kind = uniform(0.0, 3.0);
            if kind < 1.0 {
                here = vec![here[0] + length * heading.cos(), here[1] + length * heading.sin()];
                pieces.push(Piece::Line(here.clone()));
            } else if kind < 2.0 {
                // Via points of a spline, each `length / count` on from the last; the piece after the spline
                // leaves in a direction of its own, which the spline then ends with.
                let count = uniform(1.0, 4.0) as usize;
                for _ in 0..count {
                    heading += uniform(-0.6, 0.6);
                    here = vec![
                        here[0] + length / count as f64 * heading.cos(),
                        here[1] + length / count as f64 * heading.sin(),
                    ];
                    fits &= inside(&here);
                    pieces.push(Piece::Spline(here.clone()));
                }
                heading += uniform(-0.6, 0.6);
            } else {
                let (radius, turn) =
                    (uniform(2e-3f64.ln(), 0.3f64.ln()).exp(), if uniform(0.0, 1.0) < 0.5 { 1.0 } else { -1.0 });
                let sweep = (length / radius).min(4.5);
                // The centre is to the left of the heading for a turn counter-clockwise.
                let centre = vec![here[0] - turn * radius * heading.sin(), here[1] + turn * radius * heading.cos()];
                let on =
                    |angle: f64| vec![centre[0] + turn * radius * angle.sin(), centre[1] - turn * radius * angle.cos()];
                fits &= (1..16).all(|i| inside(&on(heading + turn * sweep * i as f64 / 16.0)));
                heading += turn * sweep;
                here = on(heading);
                pieces.push(Piece::Arc { to: here.clone(), centre, clockwise: turn < 0.0, plane: None });
            }
            fits &= inside(&here);
        }
        if !fits {
            continue;
        }
        let points = sim.plan_path(&pieces, true).unwrap();
        let (used, last) = (most_used(&plan_use(&sim, &cfg, &points)), &points[points.len() - 1]);
        assert!(
            used.iter().all(|u| *u <= 1.001),
            "path {planned}, tolerance {tolerance} m, {pieces:?}: torque, speed and jerk used to {used:?}"
        );
        assert!(
            (last.1[0] - here[0]).hypot(last.1[1] - here[1]) < 1e-9,
            "path {planned}: ends at {:?}, not at {here:?}",
            last.1
        );
        for (worst, used) in worst.iter_mut().zip(used) {
            *worst = worst.max(used);
        }
        (planned, longest) = (planned + 1, longest.max(last.0));
    }
    println!("most used of torque, speed and jerk: {worst:?}; longest plan {longest} s");
}

/// The holding brake gives its torque and no more, also when it engages at speed. By hand: a rotor of
/// 0.3 kg cm2 under a brake of 1 N m slows down with 1 / 0.3e-4 = 33333 rad/s2 more than without it.
/// In a traverse at 0.8 m/s both motors turn at 200 rad/s. Two brakes of 1 N m are 2 * 1 * 5 / 0.02 = 500 N
/// at the belt, which stop 11 kg and the motors' 4.25 kg with 32.8 m/s2: over 0.8^2 / (2 * 32.8) = 9.8 mm.
/// Gravity is off, because brakes that slip carry nothing of the Z axis's weight, and the frame is rigid,
/// because a frame that gives way takes a share of the carriage's momentum. As a friction contact with
/// bristle damping the brake gave many times its torque here (244 to 153 rad/s in one step on the EXCT-30),
/// and above 178 rad/s its state was too stiff for the step.
#[test]
fn a_brake_that_engages_at_speed_stops_the_axis_with_its_torque_and_no_more() {
    use sim_components::Command;
    let mut cfg = lossless_config();
    for e in [
        "effects.holding_brake = true",
        "effects.belt_mass = false",
        "effects.gravity = false",
        "effects.belt_damping = true",
        "effects.frame_compliance = false",
        "start.pose = [0.1, 0.25]",
    ] {
        cfg.set_text(e).unwrap();
    }
    let mut m = machine(cfg.clone(), &[]);
    let (mut state, mut hold, mut free, mut braked) = (Vec::new(), [0.0; 2], [0.0; N_ELASTIC], [0.0; N_ELASTIC]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    state[V + PA] = 244.0;
    m.derivatives(&state, &hold, &mut free);
    m.set_brake_engaged(true);
    m.derivatives(&state, &hold, &mut braked);
    assert!((braked[V + PA] - free[V + PA] + 1.0 / 0.3e-4).abs() < 1e-6, "{} rad/s2", braked[V + PA] - free[V + PA]);
    for speed in [-400.0, -200.0, -1e-3, 0.0, 1e-3, 200.0, 400.0] {
        for deflection in [-0.02, -1e-3, 0.0, 5e-4, 0.02] {
            assert!(
                m.brake.torque(m.brake_engaged, speed, deflection).0.abs() <= 1.0,
                "{} N m at {speed} rad/s, {deflection} rad",
                m.brake.torque(m.brake_engaged, speed, deflection).0
            );
        }
    }

    let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    sim.command(Command::MoveTo(vec![0.9, 0.25])).unwrap();
    while sim.control.set_vel[0] < 0.8 - 1e-9 {
        sim.step();
    }
    sim.run(0.05, |_| {});
    let (x, v, w) = (sim.state[X], sim.state[V + X], sim.state[V + PA]);
    assert!((v - 0.8).abs() < 0.01 && (w - 200.0).abs() < 2.0, "{v} m/s, {w} rad/s");
    sim.command(Command::Disable).unwrap();
    // The fastest a rotor can lose speed: the brake and, wound up against it, the gearbox at its full twist.
    let mut last = w;
    sim.run(0.5, |s| {
        let now = s.state[V + PA];
        assert!(now.is_finite() && (now - last).abs() < 10.0, "{last} to {now} rad/s in one step at {} s", s.time());
        last = now;
    });
    let (stopped_after, by_hand) = (sim.state[X] - x, v * v / (2.0 * 500.0 / (11.0 + M_MOTORS)));
    assert!((stopped_after - by_hand).abs() < 0.05 * by_hand, "stopped after {stopped_after} m, by hand {by_hand} m");
    assert!(
        sim.state[V + X].abs() < 1e-3 && sim.state[V + PA].abs() < 0.1,
        "still moving: {} m/s, {} rad/s",
        sim.state[V + X],
        sim.state[V + PA]
    );
}

/// The reported tool position counts the frame's sway: the workpiece stands on the floor, the carriage rides
/// on the frame. x of the state is the carriage along the beam; the tool is at x + q + the lean of the Z axis.
/// In the default cycle the frame sways by some tenths of a millimetre, which path error, tracking error
/// and the settling verdict now see.
#[test]
fn the_tool_position_includes_the_frame_deflection() {
    let m = machine(lossless_config(), &[]);
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    (state[Q], state[V + Q]) = (1e-4, 0.01);
    let (mut pos, mut vel) = ([0.0; 2], [0.0; 2]);
    m.tool_state(&state, &mut pos, &mut vel);
    assert!(
        (pos[0] - 0.5001).abs() < 1e-15 && (vel[0] - 0.01).abs() < 1e-15 && pos[1] == 0.25 && vel[1] == 0.0,
        "{pos:?}, {vel:?}"
    );

    let mut sim = sim_components::Sim::new(&ENTRY, &sim_core::testkit::by_hand(ENTRY.config())).unwrap();
    let [position, frame, lean] =
        ["axis.x.position", "frame.deflection", "axis.x.tool_deflection"].map(|id| sim.signal_index(id).unwrap());
    sim.command(sim_components::Command::StartCycle).unwrap();
    let (mut sample, mut sway) = (Vec::new(), 0f64);
    sim.run(4.0, |s| {
        s.sample(&mut sample);
        assert!((sample[position] - (s.state[X] + sample[frame] + sample[lean])).abs() < 1e-15);
        sway = sway.max(sample[frame].abs());
    });
    assert!(sway > 1e-4, "the frame sways by {sway} m only");
}

/// The optimiser switches input shaping on where it is what a faster cycle needs. A traverse low down,
/// where the Z axis leans most easily, with a dwell at both ends; the axes start at 0.5 m/s and 0.25 m/s.
/// Use the previous velocity gain of 0.037 N m s/rad. At 1.5 times the speed
/// the tool misses by 0.188 mm in the second half of the dwell, beyond the allowed 0.18 mm.
/// With shaping it misses by 0.096 mm. At the newer gain of 0.029 even the unshaped move
/// passes at 0.177 mm (26 December 2026), so it no longer exercises this branch. The optimiser
/// used to try the shaper only at unchanged limits, where it makes the cycle longer and never was taken.
#[test]
fn the_optimiser_switches_input_shaping_on_where_a_faster_cycle_fails_settling() {
    use sim_components::analysis::{analyse_cycle, optimise_cycle, verdicts};
    let text = ENTRY.default_config;
    let cycle = "[[cycle.segment]]\ntarget = [0.9, 0.05]\ndwell_s = 0.1\npayload = true\n\n[[cycle.segment]]\ntarget = [0.1, 0.05]\ndwell_s = 0.1\npayload = true\n";
    // Cut at the first segment's line (a comment of [profile] names "[[cycle.segment]]" too).
    let mut cfg = Config::parse(&format!("{}{cycle}", &text[..=text.find("\n[[cycle.segment]]").unwrap()])).unwrap();
    for e in [
        "start.pose = [0.1, 0.05]",
        "axis.x.max_velocity_m_s = 0.5",
        "axis.z.max_velocity_m_s = 0.25",
        "drive.velocity_kp_nm_s_rad = 0.037",
        "ratings.settling_tolerance_m = 1.8e-4",
    ] {
        cfg.set_text(e).unwrap();
    }
    let found = optimise_cycle(&ENTRY, &cfg, 12).unwrap();
    assert!(
        found.after.duration < 0.8 * found.before.duration,
        "{} s to {} s",
        found.before.duration,
        found.after.duration
    );
    assert!(
        found.changes.contains(&("effects.input_shaping".to_string(), "false".to_string(), "true".to_string())),
        "{:?}",
        found.changes
    );
    // The settings it reports pass, and the same limits without the shaper fail on settling alone.
    let mut faster = cfg.clone();
    for (path, _, after) in &found.changes {
        faster.set_text(&format!("{path} = {after}")).unwrap();
    }
    let failing = |cfg: &Config| -> Vec<&'static str> {
        let load = analyse_cycle(&mut sim_components::Sim::new(&ENTRY, cfg).unwrap()).unwrap();
        verdicts(cfg, &load).unwrap().iter().filter(|v| !v.ok).map(|v| v.check).collect()
    };
    assert!(failing(&faster).is_empty());
    faster.set_text("effects.input_shaping = false").unwrap();
    assert_eq!(failing(&faster), ["settling"]);
}

/// The optimiser lowers the lifts of the cycle to the clearance. Default cycle (blending and shaping off), with
/// `profile.min_clearance_m` = 0.1 m: both lifts go from 0.35 m to 0.05 + 0.1 = 0.15 m, the first thing it tries (two
/// runs: the cycle as configured, then this). Each of the four Z moves (lift and lower at pick and place) is jerk-limited
/// with v = 0.4 m/s, a = 6 m/s^2, j = 100 m/s^3 (v j = 40 >= a^2 = 36, and both distances above v (v/a + a/j) = 0.0507 m,
/// so the speed is reached): t = d/v + v/a + a/j, 0.8767 s for 0.3 m and 0.3767 s for 0.1 m. The cycle shortens by
/// 4 * 0.2 m / 0.4 m/s = 2.000 s, within 5 ms (each segment arrives on a whole profile cycle).
#[test]
fn the_optimiser_lowers_the_lifts_to_the_clearance_and_saves_the_hand_calculated_time() {
    use sim_components::analysis::optimise_cycle;
    let mut cfg = ENTRY.config();
    cfg.set_text("profile.min_clearance_m = 0.1").unwrap();
    let found = optimise_cycle(&ENTRY, &cfg, 2).unwrap();
    assert_eq!(found.lifts.len(), 2, "{:?}", found.lifts);
    for lift in &found.lifts {
        assert!(lift.before == 0.35 && (lift.after - 0.15).abs() < 1e-12 && lift.via.is_none(), "{lift:?}");
    }
    assert_eq!(found.lifts.iter().map(|l| l.segments).collect::<Vec<_>>(), [[1, 2, 3], [4, 5, 0]]);
    let t = |d: f64| d / 0.4 + 0.4 / 6.0 + 6.0 / 100.0;
    let saved = 4.0 * (t(0.3) - t(0.1));
    assert!((saved - 2.0).abs() < 1e-12);
    let shorter = found.before.duration - found.after.duration;
    assert!(
        (shorter - saved).abs() < 5e-3,
        "{} s to {} s: {shorter} s saved",
        found.before.duration,
        found.after.duration
    );
    // "Apply" writes the cycle with the lower lifts; it is the one the optimiser ran.
    let (path, _, after) = found.changes.iter().find(|c| c.0 == "cycle.segment").unwrap();
    cfg.set_text(&format!("{path} = {after}")).unwrap();
    assert_eq!(cfg.f64s("start.pose").unwrap().len(), 2);
    let targets: Vec<Vec<f64>> = cfg
        .array("cycle.segment")
        .unwrap()
        .iter()
        .map(|s| s["target"].as_array().unwrap().iter().map(|v| v.as_float().unwrap()).collect())
        .collect();
    assert_eq!(targets.iter().filter(|t| (t[1] - 0.15).abs() < 1e-12).count(), 4, "{targets:?}");
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(&ENTRY, &cfg).unwrap()).unwrap();
    assert!((load.duration - found.after.duration).abs() < 1e-12);
}

/// A lift rounded through a via point: the segment with `via` runs the planned path up from the pick, through the
/// via point and down to the place (`control::via_pieces`), without a stop at the corners, and arrives where its
/// target is before the dwell. A via point outside the stroke is refused by the config.
#[test]
fn a_cycle_segment_runs_its_path_through_via_points() {
    let cfg = |via: &str| {
        let text = ENTRY.default_config;
        let cycle = format!(
            "[[cycle.segment]]
target = [0.1, 0.05]
dwell_s = 0.1
payload = true

[[cycle.segment]]
target = [0.9, 0.05]
dwell_s = 0.1
payload = false
via = {via}
"
        );
        let mut cfg =
            Config::parse(&format!("{}{cycle}", &text[..=text.find("\n[[cycle.segment]]").unwrap()])).unwrap();
        cfg.set_text("start.pose = [0.1, 0.05]").unwrap();
        cfg
    };
    let rounded = cfg("[[0.1, 0.15], [0.5, 0.3], [0.9, 0.15]]");
    let mut sim = sim_components::Sim::new(&ENTRY, &rounded).unwrap();
    sim.command(sim_components::Command::StartCycle).unwrap();
    let (mut highest, mut stopped_above, mut arrived) = (0f64, false, false);
    sim.run(6.0, |s| {
        let c = &s.control;
        highest = highest.max(c.set_pos[1]);
        // Between the two vertical lines the plan never stands still.
        if c.set_pos[0] > 0.11 && c.set_pos[0] < 0.89 && c.set_vel.iter().all(|v| v.abs() < 1e-9) {
            stopped_above = true;
        }
        if c.dwell_progress().is_some() && c.cycle_segment() == Some(1) {
            arrived |= (c.set_pos[0] - 0.9).abs() < 1e-9 && (c.set_pos[1] - 0.05).abs() < 1e-9 && !c.payload_attached;
        }
    });
    assert!(
        highest > 0.29 && highest < 0.35 && !stopped_above && arrived,
        "highest {highest}, stopped {stopped_above}, arrived {arrived}"
    );
    // Outside the stroke the config is refused, naming the via points.
    let outside = sim_components::Sim::new(&ENTRY, &cfg("[[0.1, 0.15], [0.5, 9.0], [0.9, 0.15]]"));
    assert_eq!(outside.err().map(|e| e.detail().to_string()), Some("cycle.segment[1].via".to_string()));
}

/// The torque at the gearbox outputs against a hand calculation. Each pulley carries half the weight of the Z
/// axis with payload, 7 kg * 9.80665 m/s^2 * 0.02 m / 2 = 0.6865 N m, A lifting and B the other way round.
/// With a gearbox of 0.9 efficiency a motor gives 0.6865 / (5 * 0.9) N m to lift at a steady speed and holds
/// back with 0.9 * 0.6865 / 5 N m to lower; the output carries 0.6865 N m both times, which the motor torque
/// times the ratio reads a ninth too high or a tenth too low. At rest the elastic model's gear springs pass
/// on the same torque.
#[test]
fn gearbox_torque_is_the_load_at_the_pulleys_whichever_way_it_is_driven() {
    let value = |m: &TGantry, state: &[f64], torque: &[f64], id: &str| {
        let mut values = Vec::new();
        m.signals(state, torque, &mut values);
        values[m.signal_infos().iter().position(|s| s.id == id).unwrap()]
    };
    let lossy = ["effects.gearbox_efficiency = true", "gearbox.efficiency = 0.9", "effects.belt_mass = false"];
    let (m, by_hand) = (rigid(&lossy), 7.0 * G * 0.02 / 2.0);
    for (vz, motor) in [(0.3, by_hand / (5.0 * 0.9)), (-0.3, 0.9 * by_hand / 5.0)] {
        let (state, torque, mut d) = ([0.5, 0.25, 0.0, vz, 0.0, 0.0, 0.0, 0.0], [motor, -motor], [0.0; N_RIGID]);
        m.derivatives(&state, &torque, &mut d);
        let (a, b) = (
            value(&m, &state, &torque, "gearbox.a.output_torque"),
            value(&m, &state, &torque, "gearbox.b.output_torque"),
        );
        assert!(d[2].abs() < 1e-9 && d[3].abs() < 1e-9, "vz = {vz}: {d:?}");
        assert!(
            (a - by_hand).abs() < 1e-9 && (b + by_hand).abs() < 1e-9 && (by_hand - 0.6865).abs() < 1e-4,
            "vz = {vz}: {a} N m and {b} N m"
        );
    }
    let m = machine(lossless_config(), &lossy);
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    let (a, b) =
        (value(&m, &state, &hold, "gearbox.a.output_torque"), value(&m, &state, &hold, "gearbox.b.output_torque"));
    assert!(
        (a - by_hand).abs() < 1e-3 * by_hand && (b + by_hand).abs() < 1e-3 * by_hand,
        "at rest: {a} N m and {b} N m"
    );
}

/// The mapping from a tool pose into the scene, for drawing paths there: it is where the scene draws the
/// tool (the flange under the Z axis). By hand at (0.3, 0.1): the beam starts 0.15 m left of x = 0, so
/// 0.45 m across; in the belt plane at -0.05 m; and 0.1 - 0.5 - 0.15 m to the idler at the bottom of the Z
/// axis and 0.042 m more to the flange, -0.592 m. Moving the tool moves the point by as much.
#[test]
fn the_scene_point_of_a_tool_pose_is_where_the_scene_draws_the_tool() {
    for m in [rigid(&[]), machine(ENTRY.config(), &[])] {
        let at = m.scene_point(&[0.3, 0.1]).unwrap();
        assert!((at[0] - 0.45).abs() < 1e-12 && at[1] == -0.05 && (at[2] + 0.592).abs() < 1e-12, "{at:?}");
        for pose in [[0.0, 0.0], [0.3, 0.1], [0.5, 0.25], [1.0, 0.5], [0.9, 0.03]] {
            let (mut state, mut scene) = (Vec::new(), Scene::default());
            m.equilibrium(&pose, &mut state, &mut [0.0; 2]);
            m.scene(&state, &mut scene);
            let flange = scene.parts.iter().find(|p| p.id == "flange").unwrap().pos;
            let (mut tool, mut speed) = ([0.0; 2], [0.0; 2]);
            m.tool_state(&state, &mut tool, &mut speed);
            let mapped = m.scene_point(&tool).unwrap();
            assert!(
                (0..3).all(|i| (mapped[i] - flange[i]).abs() < 1e-12),
                "at {pose:?}: mapped {mapped:?}, drawn {flange:?}"
            );
            assert!(
                (mapped[0] - at[0] - (pose[0] - 0.3)).abs() < 1e-12
                    && (mapped[2] - at[2] - (pose[1] - 0.1)).abs() < 1e-12
            );
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Effect views

fn machine_config(edit: &[&str]) -> Config {
    let mut cfg = hand_config();
    for e in edit {
        cfg.set_text(e).unwrap();
    }
    cfg
}

fn effect_signal(m: &dyn Machine, state: &[f64], torque: &[f64], id: &str) -> f64 {
    let mut values = Vec::new();
    m.signals(state, torque, &mut values);
    values[m.signal_infos().iter().position(|s| s.id == id).unwrap()]
}

/// The four parts of one motor's torque, in the order of `TORQUE_PARTS`.
fn torque_parts(m: &dyn Machine, state: &[f64], torque: &[f64], motor: &str) -> [f64; 4] {
    TORQUE_PARTS.map(|part| effect_signal(m, state, torque, &format!("motor.{motor}.torque_{part}")))
}

/// Pure inertia, by hand. Loss-free rigid model without gravity and belt mass; 0.1 N m on both motors accelerates
/// X at 2 * 0.1 * 5 / 0.02 / (11 + 4.25) = 3.27869 m/s^2 (both motors reflected: 2 (1e-4 + 25 * 0.3e-4) / 0.02^2 =
/// 4.25 kg), so each rotor at 5 / 0.02 * 3.27869 = 819.672 rad/s^2. Per motor the inertia seen is
/// J = (0.02 / 5)^2 (11 + 2 * 1e-4 / 0.02^2) / 2 + 0.3e-4 = 1.22e-4 kg m^2, and J * alpha = 0.1000 N m: all of the
/// torque is inertia, gravity and friction are zero. With 0.15 and 0.05 N m (Z as well) the parts are the torques.
#[test]
fn a_pure_inertia_move_is_all_inertia() {
    let m = rigid(&["effects.belt_mass = false", "effects.gravity = false"]);
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.4, 0.2], &mut state, &mut hold);
    state[2] = 0.3;
    let mut d = [0.0; N_RIGID];
    m.derivatives(&state, &[0.1, 0.1], &mut d);
    let alpha = 5.0 / 0.02 * d[2];
    assert!((d[2] - 3.27869).abs() < 1e-5 && (alpha - 819.672).abs() < 1e-3, "{} m/s^2", d[2]);
    for motor in ["a", "b"] {
        let [inertia, gravity, friction, rest] = torque_parts(&m, &state, &[0.1, 0.1], motor);
        assert!((inertia - 1.22e-4 * alpha).abs() < 1e-12 && (inertia - 0.1).abs() < 1e-12, "{motor}: {inertia} N m");
        assert!(gravity == 0.0 && friction == 0.0 && rest.abs() < 1e-12, "{motor}: {gravity}, {friction}, {rest}");
    }
    let torque = [0.15, 0.05];
    for (motor, expected) in [("a", 0.15), ("b", 0.05)] {
        let parts = torque_parts(&m, &state, &torque, motor);
        assert!(
            (parts[0] - expected).abs() < 1e-12 && parts[1..].iter().all(|p| p.abs() < 1e-12),
            "{motor}: {parts:?}"
        );
    }
}

/// Holding Z, by hand: each motor holds W_z r / (2 i), W_z = (m_z + mu (4 s + 2 sz)) g the Z axis's weight and that of
/// the belt's vertical runs (`TGantry::z_weight`): 7.16 * 9.80665 * 0.02 / 10 = 0.140431 N m, A up and B down, which
/// is the gravity part of the full elastic model at rest. Over 50 ms of standing (the controller dithers on
/// the encoder counts, so one step alone is off by up to 0.5 %) the motor torque is the gravity part to within
/// 0.2 %, and inertia, friction and the rest are below 0.2 % of it. Ripple, cogging and tooth meshing are off: they
/// are part of the rest. The copper loss of that hold is R i^2 = 4 * (0.140431 / 0.45)^2 = 0.38955 W per motor.
#[test]
fn holding_z_is_all_gravity() {
    let by_hand = 7.16 * G * 0.02 / 10.0;
    assert!((by_hand - 0.140431).abs() < 1e-6);
    let sim_config = machine_config(&["effects.torque_ripple = false", "effects.tooth_meshing = false"]);
    let mut sim = sim_components::Sim::new(&ENTRY, &sim_config).unwrap();
    sim.run(0.2, |_| {});
    let (mut mean, mut torque, mut copper, steps) = ([[0.0; 4]; 2], [0.0; 2], [0.0; 2], 800.0);
    sim.run(steps * sim.dt, |sim| {
        for (k, motor) in ["a", "b"].into_iter().enumerate() {
            let parts = torque_parts(sim.machine.as_ref(), &sim.state, &sim.torque, motor);
            (0..4).for_each(|i| mean[k][i] += parts[i] / steps);
            torque[k] += sim.torque[k] / steps;
            copper[k] += sim.control.drives[k].copper_loss / steps;
        }
    });
    for (k, (motor, sign)) in [("a", 1.0), ("b", -1.0)].into_iter().enumerate() {
        let [inertia, gravity, friction, rest] = mean[k];
        assert!((gravity - sign * by_hand).abs() < 1e-12, "{motor}: {gravity} N m");
        assert!(
            (torque[k] - gravity).abs() < 2e-3 * by_hand,
            "{motor}: torque {} N m, parts {inertia} {friction} {rest}",
            torque[k]
        );
        assert!(
            [inertia, friction, rest].iter().all(|p| p.abs() < 2e-3 * by_hand),
            "{motor}: {inertia}, {friction}, {rest}"
        );
        assert!((copper[k] - 0.38955).abs() < 2e-3 * 0.38955, "{motor}: {} W", copper[k]);
    }
}

/// Constant speed, by hand: on the rigid model with guide friction alone (not load dependent), X at 0.8 m/s takes
/// 15 N Coulomb and 20 * 0.8 = 16 N viscous at the X guide (the Stribeck part is 5 exp(-6400), nothing). Both
/// motors together give r / i (15 + 20 v) = 0.004 * 31 = 0.124 N m to it, and in the cruise that is all the motors
/// give beside holding Z: the Z guide's part and gravity cancel between the two motors.
#[test]
fn a_constant_speed_move_is_coulomb_plus_viscous_friction() {
    let mut cfg = lossless_config();
    cfg.set_text("effects.belt_stretch = false").unwrap();
    cfg.set_text("effects.guide_friction = true").unwrap();
    let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
    sim.command(sim_components::Command::MoveTo(vec![0.9, 0.35])).unwrap();
    while sim.state[0] < 0.5 {
        sim.step();
    }
    let v = sim.state[2];
    assert!((v - 0.8).abs() < 1e-3, "{v} m/s");
    let m = sim.machine.as_ref();
    let (a, b) = (torque_parts(m, &sim.state, &sim.torque, "a"), torque_parts(m, &sim.state, &sim.torque, "b"));
    assert!((a[2] + b[2] - 0.004 * (15.0 + 20.0 * v)).abs() < 1e-9, "{} N m", a[2] + b[2]);
    assert!((a[2] + b[2] - 0.124).abs() < 1e-4);
    assert!((sim.torque[0] + sim.torque[1] - 0.124).abs() < 0.02 * 0.124, "{:?}", sim.torque);
    let split = ["coulomb", "viscous", "stiction"]
        .map(|part| effect_signal(m, &sim.state, &sim.torque, &format!("axis.x.friction_{part}")));
    assert!((split[0] - 15.0).abs() < 1e-6 && (split[1] - 20.0 * v).abs() < 1e-9 && split[2].abs() < 1e-6, "{split:?}");
    assert!((split.iter().sum::<f64>() - effect_signal(m, &sim.state, &sim.torque, "axis.x.friction")).abs() < 1e-9);
}

/// The friction view's curves are the formula with the config's values. X guide: Fc 15 N, Fs 20 N, b 20 N s/m,
/// vs 0.01 m/s; at 0.5 m/s 15, 10 and 0 N, at 0.01 m/s 15, 0.2 and 5 / e = 1.83940 N. Z guide: Fc 10 N, Fs 14 N,
/// b 15 N s/m; at -0.2 m/s with the levels doubled -20, -3 and 0 N, at 0.005 m/s 10, 0.075 and 4 exp(-0.25) =
/// 3.11520 N.
#[test]
fn the_friction_curves_are_the_formula() {
    let m = machine(ENTRY.config(), &[]);
    assert_eq!(m.friction_contacts().iter().map(|c| c.id).collect::<Vec<_>>(), ["axis.x", "axis.z"]);
    for (contact, speed, scale, expected) in [
        (0, 0.5, 1.0, [15.0, 10.0, 0.0]),
        (0, 0.01, 1.0, [15.0, 0.2, 1.83940]),
        (1, -0.2, 2.0, [-20.0, -3.0, 0.0]),
        (1, 0.005, 1.0, [10.0, 0.075, 3.11520]),
    ] {
        let curve = m.friction_curve(contact, speed, scale);
        assert!(
            curve.iter().zip(&expected).all(|(a, b)| (a - b).abs() < 1e-5),
            "contact {contact} at {speed} m/s: {curve:?}"
        );
    }
}

/// The sizing report on the EXCT-30 config names where each value comes from: the comments' tags, where several sit
/// close together, a CAD value, one set on top, and those a motor named in [parts] brings.
#[test]
fn the_report_names_the_source_of_each_exct_30_value() {
    use sim_components::report::{Block, make, sources};
    let tags = sources(EXCT_30_CONFIG);
    let tag = |path: &str| tags.get(path).map(String::as_str);
    assert_eq!(tag("drive.encoder_counts_per_rev"), Some("[catalogue]"));
    assert_eq!(tag("drive.velocity_filter_s"), Some("[chosen]"), "the encoder's tag is not the filters'");
    assert_eq!(tag("geometry.span_min_m"), Some("[cad]"));
    assert_eq!(tag("geometry.z_com_drop_m"), Some("[estimate]"), "a [cad] line marks one key");
    assert_eq!(tag("thermal.guide_resistance_k_w"), Some("[estimate]"), "a tag at the end of the line");
    assert_eq!(tag("thermal_feedback.reference_c"), Some("[catalogue]"));
    assert_eq!(tag("mass.carriage_kg"), Some("[catalogue]"));

    let tr = sim_core::Translations::parse(sim_components::I18N.iter().find(|(lang, _)| *lang == "en").unwrap().1);
    let source = |text: &str, named: &Config, cfg: &Config, path: &str| -> String {
        let report = make(&ENTRY, text, "test", named, cfg, [false; 2], &tr).unwrap();
        let mut found = Vec::new();
        for block in &report.blocks {
            if let Block::Table(_, rows) = block {
                found.extend(rows.iter().filter(|(cells, _)| cells[0] == path).map(|(cells, _)| cells[2].clone()));
            }
        }
        // The last table, the inputs, has every path; the machine's table before it has some of them too.
        found.pop().unwrap_or_else(|| panic!("{path} not in the report"))
    };
    let text = EXCT_30_CONFIG.replacen("z_axis_kg = 4.7", "# [cad] gantry.step: m=4.7 kg\nz_axis_kg = 4.7", 1);
    let named = Config::parse(&text).unwrap();
    let mut cfg = sim_components::catalog::resolve(&ENTRY, &named).unwrap();
    cfg.set_text("mass.payload_kg = 2.5").unwrap();
    assert_eq!(source(&text, &named, &cfg, "mass.z_axis_kg"), "[cad]");
    assert_eq!(source(&text, &named, &cfg, "mass.payload_kg"), "set for this run");
    // The file already holds the catalogue's value of the motor it names.
    assert_eq!(source(&text, &named, &cfg, "motor.rotor_inertia_kgm2"), "[catalogue]");

    // The default config with that motor named for the run: its values come from the catalogue.
    let mut named = ENTRY.config();
    named.set_text("parts.motor = \"1FK2205-4AF\"").unwrap();
    let cfg = sim_components::catalog::resolve(&ENTRY, &named).unwrap();
    assert_eq!(source(ENTRY.default_config, &named, &cfg, "motor.rotor_inertia_kgm2"), "[catalogue] part in [parts]");
    assert_eq!(source(ENTRY.default_config, &named, &cfg, "parts.motor"), "set for this run");
}

/// The modes of the carriage on the belt and the frame (`modes`), by hand from the default config without the leaning Z
/// axis, at x = 0.5 m, z = 0.25 m. The carriage with the Z axis, 4 + 5 + 2 = 11 kg, rides on the two sections that end
/// at the clamp, both 1.05 m long and at the same tension, so the X-Z coupling k1 - k3 is nil there; they carry the
/// base tension, 300 N less the weight on Z (the Z axis's and the belt's vertical runs', 7.16 kg) on section 2 shared
/// out over the belt, 300 - 35.1078 x 2.1 / 4.2 = 282.446 N, on l = 1.05 / (1 + 282.446 / 5e5) of unstretched belt
/// each: kb = 2 x 5e5 / l = 952 919 N/m. The belt's runs on the carriage (`belt_mass`) add 8 x 0.1 x (0.15 + 0.5 -
/// 0.25) = 0.32 kg on x (the X-Z cross term 2 mu (2 x - sx) is nil), and with the frame (30 kg on 7.4e5 N/m) the whole
/// belt, 0.42 kg, sways, its vertical runs, 1.6 m, coupling q' and x' (`belt_sway`). In the coordinates (x on the
/// frame, frame q): M = [[11.32, 11.16], [11.16, 41.42]], K = diag(kb, 7.4e5), det(K - w^2 M) = 0: 20.60 and 55.64 Hz.
/// The Z axis on its belt is a third mode above them. With the leaning Z axis the model has one more coordinate, so
/// four modes. Without the frame and the lean: the carriage on the belt, sqrt(kb / 11.32) / 2 pi = 46.18 Hz.
#[test]
fn the_modes_are_the_generalised_eigenvalues_of_the_carriage_the_frame_and_the_z_axis() {
    let kb = 2.0 * 5e5 / (1.05 / (1.0 + (300.0 - 7.16 * G / 2.0 * 2.1 / 4.2) / 5e5));
    let (mx, mxq, mq, kq) = (11.32, 11.16, 41.42, 7.4e5);
    // a w^4 - b w^2 + c = 0.
    let (a, b, c) = (mx * mq - mxq * mxq, kb * mq + kq * mx, kb * kq);
    let root = (b * b - 4.0 * a * c).sqrt();
    let by_hand = [(b - root) / (2.0 * a), (b + root) / (2.0 * a)].map(|w2: f64| w2.sqrt() / std::f64::consts::TAU);
    let m = machine(hand_config(), &["effects.tool_flex = false"]);
    let modes = m.modes(&[0.5, 0.25]);
    assert_eq!(modes.len(), 3, "{modes:?}");
    for (mode, hz) in modes.iter().zip(by_hand) {
        assert!((mode.hz - hz).abs() < 1e-3, "{mode:?}, by hand {hz} Hz");
    }
    assert!((by_hand[0] - 20.60).abs() < 0.005 && (by_hand[1] - 55.64).abs() < 0.005, "{by_hand:?}");
    assert!(modes[2].hz > modes[1].hz);
    assert_eq!(m.resonance_hz(&[0.5, 0.25]), Some(modes[0].hz));
    let flexible = machine(hand_config(), &[]).modes(&[0.5, 0.25]);
    assert_eq!(flexible.len(), 4);
    assert!(flexible.windows(2).all(|w| w[0].hz <= w[1].hz));
    let plain = machine(hand_config(), &["effects.tool_flex = false", "effects.frame_compliance = false"]);
    let hz = (kb / 11.32).sqrt() / std::f64::consts::TAU;
    assert!((hz - 46.18).abs() < 0.005 && (plain.modes(&[0.5, 0.25])[0].hz - hz).abs() < 1e-3, "{hz}");
    assert!(rigid(&[]).modes(&[0.5, 0.25]).is_empty());
}

/// With the shaper following the pose, the first shaper takes the machine's lowest mode that moves the tool where the plan
/// stands, the second the next one (`modes`, which `the_modes_are_those_of_the_linearised_derivatives_with_the_pulleys_held`
/// checks): with the default frame at x = 0.9 m the frame swaying with the carriage on it, 18.7481 Hz at z = 0.05 m and
/// 20.1208 Hz at 0.15 m, and the carriage swaying against the frame with the Z axis leaning, 30.6839 Hz and 41.5342 Hz, in
/// place of the configured 25 Hz and 100 Hz. Not following, both stay as configured.
#[test]
fn the_second_shaper_follows_the_second_mode_at_each_pose() {
    let shaper = |follows: bool| {
        let mut cfg = hand_config();
        for edit in [
            "effects.input_shaping = true",
            "profile.shaper2_frequency_hz = 100.0",
            &format!("effects.shaper_follows_pose = {follows}"),
        ] {
            cfg.set_text(edit).unwrap();
        }
        sim_components::Sim::new(&ENTRY, &cfg).unwrap()
    };
    let hz = |half: f64| 0.5 / (half * (1.0f64 - 0.03 * 0.03).sqrt() * 1e-3);
    let sim = shaper(true);
    for (z, first, second) in [(0.05, 18.7481, 30.6839), (0.15, 20.1208, 41.5342)] {
        let (half, half2) = sim.control.shaper_halves(sim.machine.as_ref(), &[0.9, z]).unwrap();
        assert!(
            (hz(half) - first).abs() < 1e-3 && (hz(half2) - second).abs() < 1e-3,
            "z = {z}: {} Hz and {} Hz",
            hz(half),
            hz(half2)
        );
    }
    let sim = shaper(false);
    let (half, half2) = sim.control.shaper_halves(sim.machine.as_ref(), &[0.9, 0.05]).unwrap();
    assert!((hz(half) - 25.0).abs() < 1e-6 && (hz(half2) - 100.0).abs() < 1e-6);
}

/// The belt's wrap at the motor pulleys (effects.belt_wrap). The carriage idlers (ri = 0.012 m) stand beside the carriage
/// at the heights +-(r + ri) = +-0.032 m. At x = 0.1 m the idler next to pulley A is d = 0.15 + 0.1 - 0.03 - 0.012 = 0.208 m
/// along: the span leans by atan2(0.032, 0.208) - asin(0.032 / hypot(0.208, 0.032)) = 0.152649 - 0.152649 = 0; next to
/// pulley B, d = 1.3 - 0.25 - 0.042 = 1.008 m, again 0; at x = 0.9 m, d = 1.008 m and 0.208 m. Half a turn, pi, on both
/// pulleys at both poses: wherever the carriage is, the spans leave level.
///
/// The teeth then climb out above k pi = 2.4 pi = 7.5398 times the slack side's tension, against k z_m p / r =
/// 2.4 * 10 * 0.005 / 0.02 = 6 with the configured 10 teeth: with section 2 pulling 8 times section 1 at pulley A,
/// T2 - T1 = 7 T1 lies between the two, so the teeth jump with the configured teeth and hold with the wrap.
#[test]
fn the_belt_wraps_both_motor_pulleys_by_half_a_turn_and_the_teeth_climb_out_at_k_pi() {
    let m = machine(ENTRY.config(), &["effects.belt_wrap = true"]);
    for x in [0.1, 0.9] {
        let wraps = m.belt_wraps(&[x, 0.2]);
        assert!(
            wraps.len() == 2 && wraps.iter().all(|w| (w - std::f64::consts::PI).abs() < 1e-12),
            "x = {x}: {wraps:?}"
        );
    }
    assert!(machine(ENTRY.config(), &[]).belt_wraps(&[0.5, 0.2]).is_empty());

    let jumps = |wrap: bool| {
        let m = machine(ENTRY.config(), &["effects.belt_tooth_jump = true", &format!("effects.belt_wrap = {wrap}")]);
        let (mut s, mut torque) = (Vec::new(), [0.0; 2]);
        m.equilibrium(&[0.5, 0.2], &mut s, &mut torque);
        // More belt fed into section 1 by pulley A slackens it and tightens section 2: T2 / T1 = 8, by bisection.
        let (mut low, mut high) = (s[A], s[A] + 0.03);
        for _ in 0..60 {
            s[A] = 0.5 * (low + high);
            let t = m.sections(&s).map(|f| f.tension);
            if t[1] < 8.0 * t[0] { low = s[A] } else { high = s[A] }
        }
        let mut m = m;
        m.after_step(&mut s, DT);
        s[JUMP + 2] != 0.0
    };
    assert!(jumps(false), "with the configured teeth the teeth climb out above 6 times the slack side");
    assert!(!jumps(true), "with the wrap they hold up to 7.54 times");
}

/// The X beam as a simple span (effects.beam_sag): with the carriage in its middle (x = 0.5 m, 0.15 + 0.5 = 0.65 m from
/// the left post of the 1.3 m span) carriage, Z axis and payload and the belt's runs riding on it (`belt_on_beam`: the
/// vertical runs' 0.16 kg and half of the horizontal ones' 0.26 kg), (4 + 5 + 2 + 0.29) 9.80665 = 110.717 N, sag it by
/// F L^3 / (48 E I) = 110.717 x 1.3^3 / (48 x 8.4e4) = 60.33 um (58.78 um before 21 November, without the belt). At rest
/// with the tool at a pose the Z axis stands that much higher on its belt, and the tool is where it was asked to be.
#[test]
fn the_beam_sags_under_a_central_carriage_by_f_l3_over_48_ei() {
    let m = machine(hand_config(), &["effects.beam_sag = true"]);
    let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut torque);
    let weight = (11.0 + 0.16 + 0.13) * 9.80665;
    let sag = weight * 1.3f64.powi(3) / (48.0 * 8.4e4);
    assert!((weight - 110.717_08).abs() < 1e-5 && (sag - 60.329e-6).abs() < 1e-9, "{weight} N, {sag} m");
    assert!((state[Z] - 0.25 - sag).abs() < 1e-12, "the Z axis stands {} higher", state[Z] - 0.25);
    let (mut pos, mut vel) = ([0.0; 2], [0.0; 2]);
    m.tool_state(&state, &mut pos, &mut vel);
    assert!((pos[1] - 0.25).abs() < 1e-12 && (pos[0] - 0.5).abs() < 1e-12, "{pos:?}");
    // At the end of the stroke, 0.15 m from the post: a^2 b^2 / (3 E I L) = 0.0225 x 1.3225 / (3 x 8.4e4 x 1.3) per
    // newton, 110.717 times that: 10.06 um.
    m.equilibrium(&[0.0, 0.25], &mut state, &mut torque);
    assert!((state[Z] - 0.25 - weight * 0.0225 * 1.3225 / (3.0 * 8.4e4 * 1.3)).abs() < 1e-12);
}

/// The Z axis bends as a cantilever from the carriage (effects.z_axis_bending, E I = 1.4e4 N m^2). Alone (no guide
/// give): its centre of mass, h = 0.3 m below the carriage at z = 0, gives way 3 E I / h^3 = 4.2e4 / 0.027 =
/// 1.5556e6 N/m, and the tool, 0.7 m below, moves (3 h_t - h) / (2 h) = (2.1 - 0.3) / 0.6 = 3 times as far. With the
/// guide's give in series: 1 / (1 / 2e7 + 0.3^2 / 1.2e4 + 0.3^3 / 4.2e4) = 1.22058e5 N/m.
#[test]
fn the_z_axis_bends_as_a_cantilever_from_the_carriage() {
    let alone = machine(hand_config(), &["effects.tool_flex = false", "effects.z_axis_bending = true"]);
    let (k, _, tip) = alone.flex_at(0.0);
    assert!((k - 1.555_556e6).abs() < 1.0, "{k}");
    assert!((tip - 3.0).abs() < 1e-12, "{tip}");
    let both = machine(hand_config(), &["effects.z_axis_bending = true"]);
    assert!((both.flex_at(0.0).0 - 1.220_575e5).abs() < 0.1, "{}", both.flex_at(0.0).0);
    // dk/dz against central differences: the spring stiffens as the Z axis rises.
    let (h, dk) = (1e-6, both.flex_at(0.1).1);
    let numeric = (both.flex_at(0.1 + h).0 - both.flex_at(0.1 - h).0) / (2.0 * h);
    assert!((dk - numeric).abs() < 1e-6 * numeric.abs(), "{dk} against {numeric}");
}

/// With the beam sag the state's Z stands higher than the tool's, and the belt is solved for that Z: at rest the Z axis does
/// not accelerate. (Solved for the tool's z instead it started at -16 m/s^2: the 59 um of sag is 59e-6 x about 1.6e6 N/m of
/// the Z axis's belt = 94 N on 7 kg, 13 m/s^2 and the rest from the guides' extra load.)
#[test]
fn the_sagging_beam_equilibrium_is_at_rest_in_z() {
    let m = machine(ENTRY.config(), &["effects.beam_sag = true"]);
    let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut torque);
    let mut rates = vec![0.0; state.len()];
    m.derivatives(&state, &torque, &mut rates);
    assert!(rates[V + Z].abs() < 1e-3, "the Z axis accelerates at {} m/s^2", rates[V + Z]);
}

/// effects.frame_compliance is a two-way base along X: the beam (frame.mass_kg, 30 kg) on its spring (7.4e5 N/m,
/// 190 N s/m) with the carriage and the Z axis riding on it. The frame mode off and a coupled base along X instead
/// (effects.base_reaction), of everything that sways along X, M = 30 + 4 + 5 + 2 + 0.336 = 41.336 kg (beam, carriage, Z
/// axis, payload, belt), with the frame's stiffness and damping ratio 190 / (2 sqrt(7.4e5 x 41.336)) = 0.01718, are the
/// same equations (the belt's vertical runs move with the carriage and the Z axis, and its momentum in X is theirs:
/// `frame_momentum` has it as the frame mode's mass matrix does):
/// the base's momentum balance is the beam's, its acceleration on carriage and Z axis the beam's. A move from the start
/// (0.1, 0.35) to (0.9, 0.05) under the controller gives the same tool position and sway over 1.5 s: measured 6.9e-15 m
/// apart against the sway's 0.145 mm (the order of the floating-point sums), asked within 1e-9 of it. One-way the base
/// is 0.123 mm off the frame's sway. The steps are the same in both (`sim.step_tolerance` 0): whether a base step is taken
/// whole is judged by the state's error, and the two states are not laid out alike (1.5e-9 m apart with it). Without the gears' lost motion (`by_hand`): its soft
/// band, knocked through again and again, lets the last bits grow to 2e-12 m.
#[test]
fn a_coupled_base_along_x_moves_as_the_frame_mode() {
    let mut cfg = sim_core::testkit::by_hand(ENTRY.config());
    cfg.set_text("sim.step_tolerance = 0.0").unwrap();
    let (k, c) = (cfg.f64("frame.stiffness_n_m").unwrap(), cfg.f64("frame.damping_n_s_m").unwrap());
    let parts = ["frame.mass_kg", "mass.carriage_kg", "mass.z_axis_kg", "mass.payload_kg"];
    let mass: f64 = parts.iter().map(|key| cfg.f64(key).unwrap()).sum();
    assert_eq!(mass, 41.0);
    // The belt sways with the frame too (`belt_sway`): 0.08 kg/m on 8 x 0.15 + 2 x 1.0 + 2 x 0.5 = 4.2 m.
    let mass = mass + 0.336;
    let mut based = cfg.clone();
    for e in [
        "effects.frame_compliance = false".to_string(),
        "effects.base_compliance = true".into(),
        "effects.base_reaction = true".into(),
        format!("base.mass_kg = {mass:?}"),
        format!("base.stiffness_x_n_m = {k:?}"),
        "base.stiffness_y_n_m = 0.0".into(),
        "base.stiffness_z_n_m = 0.0".into(),
        format!("base.damping_ratio_x = {:?}", c / (2.0 * (k * mass).sqrt())),
    ] {
        based.set_text(&e).unwrap();
    }
    let run = |cfg: &Config, sway: &str| {
        let mut sim = sim_components::Sim::new(&ENTRY, cfg).unwrap();
        let (x, sway) = (sim.signal_index("axis.x.position").unwrap(), sim.signal_index(sway).unwrap());
        sim.command(sim_components::Command::MoveTo(vec![0.9, 0.05])).unwrap();
        let (mut sample, mut out) = (Vec::new(), Vec::new());
        sim.run(1.5, |s| {
            s.sample(&mut sample);
            out.push([sample[x], sample[sway]]);
        });
        out
    };
    let (frame, base) = (run(&cfg, "frame.deflection"), run(&based, "base.x"));
    let peak = frame.iter().map(|s| s[1].abs()).fold(0.0, f64::max);
    let off = frame.iter().zip(&base).map(|(a, b)| (a[0] - b[0]).abs().max((a[1] - b[1]).abs())).fold(0.0, f64::max);
    println!("sway peak {peak:.4e} m, the base off it by {off:.3e} m");
    assert!(peak > 1e-5 && off < 1e-9 * peak, "sway peak {peak} m, the base off it by {off} m");
}

/// Friction feedforward from the machine's own model (`steady_friction`), by hand, in an X traverse at 0.8 m/s with the
/// Z axis at 0.35 m. The X guide carries m_x g = 11 kg x 9.80665 = 107.873 N against its rated 9 kg: load scale (200 +
/// 107.873) / (200 + 88.260) = 1.068040; it slides at 15 N x 1.068040 + 20 N s/m x 0.8 m/s = 32.0206 N (the Stribeck
/// part exp(-(0.8 / 0.01)^2) is nothing), the Z guide stands. Each belt force carries half, 16.0103 N, through r / i =
/// 0.02 / 5. The gearbox's loss factor is that of the whole belt force it passes, the friction and the Z axis's weight
/// W = ±W_z / 2 = ±35.1078 N (the Z axis's and the belt's vertical runs'; motor a lifts it, b holds it back), and the
/// loss is on all of it, r / i ((F + W) / loss - W) with the weight's own r W / i in the rigid feedforward: a drives
/// (F + W = 51.1181 N, / 0.95), b is driven back (F + W = -19.0975 N, x 0.95). The shafts at 0.8 / 0.02 x 5 = 200 rad/s:
/// 0.02 tanh(400) + 1e-4 x 200 = 0.04 N m. So a: 0.04 + 0.004 (51.1181 / 0.95 - 35.1078) = 0.114803 N m, b: 0.04 +
/// 0.004 (-19.0975 x 0.95 + 35.1078) = 0.107861 N m. In the cruise the feedforward takes exactly that off the velocity
/// loop's integrator (to 2 %, shipped elastic machine and rigid one); in the rigid one what stays is a little more X
/// guide friction from the tilt the guide loads take from the torques' acceleration (under 3 % of the friction).
#[test]
fn the_machine_friction_feedforward_is_the_steady_friction_and_the_integrator_carries_nothing() {
    let cruise = |model: bool, elastic: bool| {
        let mut cfg = hand_config();
        cfg.set_text("effects.friction_feedforward = true").unwrap();
        cfg.set_text(&format!("effects.belt_stretch = {elastic}")).unwrap();
        let source = if model { "machine" } else { "characteristic" };
        cfg.set_text(&format!("drive.friction_feedforward_model = \"{source}\"")).unwrap();
        let mut sim = sim_components::Sim::new(&ENTRY, &cfg).unwrap();
        // At the height the setpoint stands at: it starts 46 um above the start pose, and a move to 0.35 would slide the
        // Z guide at 4e-5 m/s, which the steady model takes at its full breakaway level.
        let z = sim.control.set_pos[1];
        sim.command(sim_components::Command::MoveTo(vec![0.95, z])).unwrap();
        let (mut ff, mut integrator, mut n) = ([0.0; 2], [0.0; 2], 0);
        sim.run(1.2, |s| {
            if s.time() > 0.5 && s.control.set_acc[0] == 0.0 && (s.control.set_vel[0] - 0.8).abs() < 1e-12 {
                assert!(s.control.set_vel[1] == 0.0, "the Z axis moves at {} m/s", s.control.set_vel[1]);
                n += 1;
                for k in 0..2 {
                    ff[k] = s.control.drives[k].friction_ff;
                    integrator[k] += s.control.drives[k].controller_torque;
                }
            }
        });
        assert!(n > 1000, "{n} samples in the cruise");
        (ff, integrator.map(|i| i / n as f64))
    };
    // The loss factor is the one of the whole torque the gearbox passes (belt force 16.0103 N with the weight W =
    // +-35.1078 N = +-W_z / 2, the Z axis's 7 kg and the belt's vertical runs' 0.16 kg): r / i ((F + W) / loss - W), a:
    // 0.004 (51.1181 / 0.95 - 35.1078) = 0.074803, b (F + W = -19.0975 N is generating): 0.004 (-19.0975 x 0.95 +
    // 35.1078) = 0.067861 N m on top of the shaft's 0.04.
    let expected = [0.04 + 0.074803, 0.04 + 0.067861];
    for elastic in [true, false] {
        let ((ff, with), (_, without)) = (cruise(true, elastic), cruise(false, elastic));
        for k in 0..2 {
            let e = expected[k];
            assert!((ff[k] - e).abs() < 1e-4 * e, "motor {k}: feedforward {ff:?}, by hand {expected:?}");
            assert!((without[k] - with[k] - e).abs() < 0.02 * e, "motor {k}: with {with:?}, without {without:?}");
            if !elastic {
                assert!(with[k].abs() < 0.03 * e, "motor {k}: the integrator carries {with:?}");
            }
        }
    }
}

/// The gearbox's loss on the Z axis's weight is in the friction feedforward (`steady_friction`). Rigid model at (0.5,
/// 0.25) m, no guide friction, eta = 0.95, r / i = 0.004 m, the weight on each belt ±W_z / 2 = ±35.1078 N (the Z axis's
/// 7 kg and the belt's vertical runs' 0.16 kg). Z up at 0.5 m/s: motor a lifts (drives, / eta), motor b is driven
/// forwards on its negative speed with a negative torque (also drives): ±0.004 x 35.1078 / 0.95 = ±0.147822 N m with
/// the weight's own 0.140431 in the rigid feedforward (it gave ±0.140431). Down, the gearboxes are driven back: ±0.004
/// x 35.1078 x 0.95 = ±0.133410 N m. The model's own answer agrees: the torques under which the rigid model's
/// `derivatives` give X and Z no acceleration at that speed (Newton, the Jacobian by differences) are the totals to
/// 1e-9 N m.
#[test]
fn the_steady_friction_has_the_gearbox_loss_on_the_weight() {
    let m = rigid(&["effects.gearbox_efficiency = true", "gearbox.efficiency = 0.95"]);
    for (vz, by_hand) in [(0.5, 0.147822), (-0.5, 0.133410)] {
        let (mut weight, mut friction) = ([0.0; 2], [0.0; 2]);
        m.feedforward_torque(&[0.5, 0.25], &[0.0, 0.0], &mut weight);
        m.steady_friction(&[0.5, 0.25], &[0.0, vz], &mut friction);
        let total = [weight[0] + friction[0], weight[1] + friction[1]];
        assert!(
            (total[0] - by_hand).abs() < 1e-5 && (total[1] + by_hand).abs() < 1e-5,
            "{vz} m/s: {total:?}, by hand ±{by_hand}"
        );
        let acc = |t: [f64; 2]| {
            let mut d = [0.0; N_RIGID];
            m.derivatives(&[0.5, 0.25, 0.0, vz, 0.0, 0.0, 0.0, 0.0], &t, &mut d);
            [d[2], d[3]]
        };
        let mut t = total;
        for _ in 0..20 {
            let a = acc(t);
            let j: [[f64; 2]; 2] = std::array::from_fn(|c| {
                let mut s = t;
                s[c] += 1e-6;
                let b = acc(s);
                [(b[0] - a[0]) / 1e-6, (b[1] - a[1]) / 1e-6]
            });
            // a + J dt = 0, J[c] the column of motor c.
            let det = j[0][0] * j[1][1] - j[1][0] * j[0][1];
            t[0] -= (a[0] * j[1][1] - a[1] * j[1][0]) / det;
            t[1] -= (j[0][0] * a[1] - j[0][1] * a[0]) / det;
        }
        let a = acc(t);
        assert!(a[0].abs() < 1e-9 && a[1].abs() < 1e-9, "{vz} m/s: {a:?}");
        assert!(
            (t[0] - total[0]).abs() < 1e-9 && (t[1] - total[1]).abs() < 1e-9,
            "{vz} m/s: Newton {t:?}, feedforward and steady friction {total:?}"
        );
    }
}

/// The belt's kinetic energy run by run (`belt_mass`): with the belt's mass per metre doubled the rigid model's kinetic
/// energy grows by that of the belt, 1/2 mu sum of (length x speed^2 over ground) per run. Section 1 and 3's vertical
/// runs move with the clamp, (vx, vz), 2 (s + z) long together; the horizontal runs next to pulley A, 2 (s + x), at
/// vx + vz, and next to B, 2 (s + sx - x), at vx - vz; section 2's vertical runs, s + sz - z each, at (vx, 2 vx + vz) and
/// (vx, -(2 vx - vz)). Evaluated at x = 0.3, z = 0.1, vx = 0.6, vz = 0.2 m/s from the config's lengths. (Its X
/// coefficient at z = 0 is mu (L + 8 (s + sz)) with L the free belt length, against the lumps' mu L.)
#[test]
fn the_belts_kinetic_energy_is_the_sum_over_its_runs() {
    let kinetic = |mu: f64| {
        let m = rigid(&[&format!("belt.mass_kg_m = {mu}")]);
        m.energy_parts(&[0.3, 0.1, 0.6, 0.2, 0.0, 0.0, 0.0, 0.0])[0]
    };
    let m = rigid(&[]);
    let (s, sx, sz, x, z, vx, vz) = (m.span_min, m.axes[0].max, m.axes[1].max, 0.3f64, 0.1f64, 0.6f64, 0.2f64);
    let runs = 2.0 * (s + x) * (vx + vz).powi(2)
        + 2.0 * (s + sx - x) * (vx - vz).powi(2)
        + 2.0 * (s + z) * (vx * vx + vz * vz)
        + (s + sz - z) * ((vx * vx + (2.0 * vx + vz).powi(2)) + (vx * vx + (2.0 * vx - vz).powi(2)));
    let by_hand = 0.5 * 0.1 * runs;
    let belt = kinetic(0.2) - kinetic(0.1);
    assert!((belt - by_hand).abs() < 1e-9 * by_hand, "the belt carries {belt} J, by hand {by_hand} J");
}

/// The loss-free T-gantry keeps its energy: the motors' power, sum of torque x rotor speed, is the rate of the energy it
/// holds (kinetic, potential, elastic: `Machine::energy`) along its own derivatives, to 1e-7 of that power. Rigid, rigid
/// with the idlers and the cable chain, elastic (with the frame and the leaning Z axis), and elastic with the idlers, the
/// chain, the belt's tooth stiffness, the Z axis's bending and the beam's sag; each at two moving states off rest (every
/// state moved a little: belts stretched, the lean and the frame out). The rate by Richardson's central difference over
/// +-0.1 and 0.2 us along the derivatives, whose error is far below that.
#[test]
fn the_motors_power_is_the_rate_of_the_energy_in_every_loss_free_configuration() {
    let configs: [(&str, &[&str]); 6] = [
        ("rigid", &["effects.belt_stretch = false"]),
        (
            "rigid, idlers, chain",
            &["effects.belt_stretch = false", "effects.idlers = true", "effects.cable_chain = true"],
        ),
        ("elastic", &[]),
        (
            "elastic, all",
            &[
                "effects.idlers = true",
                "effects.cable_chain = true",
                "effects.belt_tooth_stiffness = true",
                "effects.z_axis_bending = true",
                "effects.beam_sag = true",
            ],
        ),
        // The beam's vertical mode, loss-free (`lossless_config` has its damping off): w carries the carriage, the Z axis
        // and the beam's modal mass, the weight of the carriage riding along the beam works on x through k(x).
        ("elastic, beam mode", &["effects.beam_vertical_mode = true"]),
        (
            "elastic, beam mode, all",
            &[
                "effects.idlers = true",
                "effects.cable_chain = true",
                "effects.belt_tooth_stiffness = true",
                "effects.z_axis_bending = true",
                "effects.beam_vertical_mode = true",
            ],
        ),
    ];
    for (name, edit) in configs {
        let m = machine(lossless_config(), edit);
        for (pose, vel) in [([0.3, 0.1], [0.6, 0.2]), ([0.8, 0.4], [-0.5, 0.3])] {
            let (mut s, mut hold) = (Vec::new(), [0.0; 2]);
            m.equilibrium(&pose, &mut s, &mut hold);
            m.set_tool_velocity(&mut s, &vel);
            for (i, x) in s.iter_mut().enumerate() {
                *x += 1e-5 * (1.0 + (i % 5) as f64);
            }
            let torque = [hold[0] + 0.7, hold[1] - 0.3];
            let mut rate = vec![0.0; s.len()];
            m.derivatives(&s, &torque, &mut rate);
            let energy = |h: f64| m.energy(&s.iter().zip(&rate).map(|(x, r)| x + h * r).collect::<Vec<_>>());
            let h = 1e-7;
            let rate_of_energy = (8.0 * (energy(h) - energy(-h)) - (energy(2.0 * h) - energy(-2.0 * h))) / (12.0 * h);
            let (mut angle, mut speed) = ([0.0; 2], [0.0; 2]);
            m.motor_state(&s, &mut angle, &mut speed);
            let power = torque[0] * speed[0] + torque[1] * speed[1];
            let off = (rate_of_energy - power) / power;
            println!("{name} at {pose:?}: power {power:.6} W, dE/dt {rate_of_energy:.6} W, off {off:.2e}");
            assert!(off.abs() < 1e-7, "{name} at {pose:?}: power {power} W, dE/dt {rate_of_energy} W");
        }
    }
}

/// The rigid model's feedforward at speed (`feedforward_torque_moving`, with the belt's speed terms and the chain's
/// growth) gives the commanded acceleration (3, -2) m/s^2 back through `rigid_solve`, loss-free, with and without the
/// idlers and the chain, at rest and moving at (0.6, -0.4) m/s.
#[test]
fn the_feedforward_at_speed_gives_the_commanded_acceleration() {
    for edit in [&[][..], &["effects.idlers = true", "effects.cable_chain = true"]] {
        let m = rigid(edit);
        for vel in [[0.0, 0.0], [0.6, -0.4]] {
            let (pos, acc) = ([0.3, 0.1], [3.0, -2.0]);
            let mut torque = [0.0; 2];
            m.feedforward_torque_moving(&pos, &vel, &acc, &mut torque);
            let mut d = [0.0; N_RIGID];
            m.derivatives(&[pos[0], pos[1], vel[0], vel[1], 0.0, 0.0, 0.0, 0.0], &torque, &mut d);
            assert!(
                (d[2] - acc[0]).abs() < 1e-9 && (d[3] - acc[1]).abs() < 1e-9,
                "{edit:?} at {vel:?}: ({}, {})",
                d[2],
                d[3]
            );
        }
    }
}

/// The modes (`modal`) are those of the elastic model's own linearised equations with the pulleys held: at rest at the
/// pose, the derivatives' accelerations of x, z, q and u per unit of each of them (central differences over 1e-7)
/// are -M^-1 K, and each mode's shape v satisfies K v = w^2 M v. Loss-free default with the backlash off, at the four
/// poses of the audit, against an independent reference (`reference/modes_reference.py`: K and M built from the physics,
/// the belt's eight runs summed one by one, the sections' unstretched belt at rest found by bisection, the Z axis's
/// pendulum stiffness k^2 m_z g h^3 / tilt^2 and the belt runs' geometric stiffness of the guide's give), with the belt's
/// mass and without. The audit's own figures (18.81 / 30.77 / 78.51 / 119.46 Hz at (0.9, 0.05) without the belt's mass)
/// are 0.002 to 0.04 Hz below these: it had no pendulum stiffness. The reference is printed to six places, so 1e-5 Hz.
#[test]
fn the_modes_are_those_of_the_linearised_derivatives_with_the_pulleys_held() {
    let poses = [[0.9, 0.05], [0.5, 0.25], [0.5, 0.05], [0.1, 0.45]];
    let reference = [
        [
            [18.748084, 30.683934, 76.045975, 116.302811],
            [20.531127, 53.225401, 83.046572, 201.018051],
            [18.689210, 30.622670, 84.594794, 92.682836],
            [19.888172, 39.812840, 82.116597, 103.463182],
        ],
        [
            [18.809186, 30.786054, 78.517072, 119.467942],
            [20.642238, 53.908083, 83.046572, 206.559075],
            [18.749948, 30.723047, 84.594807, 98.349870],
            [19.983371, 39.921081, 83.240821, 103.705298],
        ],
    ];
    for (mass_per_m, audit) in [0.1, 0.0].into_iter().zip(reference) {
        let m = machine(
            lossless_config(),
            &["effects.gearbox_backlash = false", &format!("belt.mass_kg_m = {mass_per_m:?}")],
        );
        for (pose, audit) in poses.iter().zip(audit) {
            let (mut rest, mut torque) = (Vec::new(), [0.0; 2]);
            m.equilibrium(pose, &mut rest, &mut torque);
            let at = m.coordinates();
            let n = at.len();
            // J[i][j]: acceleration of coordinate i per unit of coordinate j.
            let mut jacobian = vec![0.0; n * n];
            for (j, &c) in at.iter().enumerate() {
                let acc = |h: f64| {
                    let mut s = rest.clone();
                    s[c] += h;
                    let mut d = vec![0.0; s.len()];
                    m.derivatives(&s, &torque, &mut d);
                    at.iter().map(|&i| d[V + i]).collect::<Vec<_>>()
                };
                let (ahead, behind) = (acc(1e-7), acc(-1e-7));
                for i in 0..n {
                    jacobian[i * n + j] = (ahead[i] - behind[i]) / 2e-7;
                }
            }
            let mass = m.elastic_mass(pose[0], pose[1]);
            // K = -M J.
            let k: Vec<f64> = (0..n * n)
                .map(|rc| -(0..n).map(|p| mass[rc / n * n + p] * jacobian[p * n + rc % n]).sum::<f64>())
                .collect();
            let modes = m.modal(pose);
            assert_eq!(modes.len(), 4, "{pose:?}");
            let mut line = format!("belt {mass_per_m} kg/m at {pose:?}:");
            for ((mode, shape), hand) in modes.iter().zip(audit) {
                let v: Vec<f64> = at.iter().map(|&c| shape[c]).collect();
                let w2 = (std::f64::consts::TAU * mode.hz).powi(2);
                let times = |a: &[f64], i: usize| (0..n).map(|j| a[i * n + j] * v[j]).sum::<f64>();
                let (kv, mv): (Vec<f64>, Vec<f64>) = (0..n).map(|i| (times(&k, i), w2 * times(&mass, i))).unzip();
                let size = mv.iter().fold(0.0, |a: f64, b| a.max(b.abs()));
                assert!(
                    kv.iter().zip(&mv).all(|(a, b)| (a - b).abs() < 1e-6 * size),
                    "{pose:?} {} Hz: K v {kv:?}, w^2 M v {mv:?}",
                    mode.hz
                );
                assert!((mode.hz - hand).abs() < 1e-5, "{pose:?}: {} Hz against the reference's {hand}", mode.hz);
                line += &format!(" {:.2}", mode.hz);
            }
            println!("{line}");
        }
    }
}

/// The idlers' inertia rides on the carriage's speed along the beam alone, not on its speed over ground: with the frame's
/// sway on, the mass matrix with the idlers differs from the one without by m_idlers[0] at (x, x), their Z share
/// m_idlers[1] at (z, z) (the upper idlers turn with vz, the lower ones with 2 vx +- vz) and nowhere else.
#[test]
fn the_idlers_ride_on_the_speed_along_the_beam_alone() {
    let sway = ["effects.frame_compliance = true", "effects.tool_flex = true"];
    let with = machine(lossless_config(), &[&sway[..], &["effects.idlers = true"][..]].concat());
    let without = machine(lossless_config(), &[&sway[..], &["effects.idlers = false"][..]].concat());
    let (a, b) = (with.elastic_mass(0.4, 0.2), without.elastic_mass(0.4, 0.2));
    let n = with.coordinates().len();
    assert!(n >= 4 && with.m_idlers[0] > 0.0);
    for rc in 0..n * n {
        // x on x (12 idler masses), z on z (4): nothing on the sway, the lean, or between them.
        let want = match rc {
            0 => with.m_idlers[0],
            _ if rc == n + 1 => with.m_idlers[1],
            _ => 0.0,
        };
        assert!((a[rc] - b[rc] - want).abs() < 1e-12, "entry {rc}: {} against {want}", a[rc] - b[rc]);
    }
}

/// The belt's angular momentum about y where the lengths of its runs have it: at Z = 0 the clamp span_min = 0.15 m over the
/// beam and the bottom idler 0.15 + 0.5 = 0.65 m under it. X at 2 m/s, mu = 0.1 kg/m, each run m (Z Vx - X Vz):
/// - to the motor pulleys at +-0.02 m, out along one side and back along the other: 0.1 x (2 x 0.15 + 1) x 0.02 x 2 x 2 =
///   0.0104;
/// - down to the bottom idler, 0.065 kg each, from the carriage idlers' flanks (0.030 m beside the middle, 0.032 m under the
///   beam) to its own (0.012 m, 0.65 m): middle at 0.021 m and -0.341 m, going along at 2 and down and up at 4 m/s:
///   2 x 0.065 x (-0.341 x 2 + 0.021 x 4) = -0.07774;
/// - up to the clamp, 0.015 kg each, from the idlers' flanks (0.032 m up, 0.029 where the slanting run leaves) to
///   0.15 m: 2 x 0.015 x 0.0895 x 2 = 0.00537.
///
/// Together -0.0620 N m s, to 1 %. With the bottom idler 0.08 m under the Z axis's point and the clamp
/// at it, as it was until 24 December 2026, it was +0.0074.
#[test]
fn the_belt_hangs_as_deep_as_its_runs_are_long() {
    let m = machine(lossless_config(), &[]);
    assert!(m.belt.mass_per_m == 0.1 && m.span_min == 0.15 && m.axes[0].max == 1.0 && m.axes[1].max == 0.5);
    let l = TGantry::belt_angular(&m.belt_pieces(0.5, 0.0, 0.0), [2.0, 0.0, 0.0]);
    assert!((l + 0.0620).abs() < 6e-4, "{l} N m s");
}

/// The belt's runs where the wheels stand (`runs`): r = 0.02 m, r_i = 0.012 m, the carriage at 0.9 m (the frame swayed by
/// 0.01 m), the Z axis's point at 0.35 m. The four runs to the motor pulleys are level at +-r = +-0.02 m, from the posts
/// (-0.14 and 1.16 m with the sway) to the carriage idlers' sides 0.9 -+ 0.042 m; every run's end lies on its wheel and
/// square to its radius there (tangent). Their angular momentum about y is each run's mass, mu times its length of
/// `belt_mass`, at the middle of the run with its speed: by hand from those ends.
#[test]
fn the_belt_angular_momentum_is_the_sum_over_its_runs() {
    let m = machine(lossless_config(), &["effects.frame_compliance = true"]);
    let (mu, s, sx, sz) = (m.belt.mass_per_m, m.span_min, m.axes[0].max, m.axes[1].max);
    let (xc, sway, z, vx, vz, vq) = (0.9, 0.01, 0.35, 0.8, -0.3, 0.05);
    assert!(m.r == 0.02 && m.idler_radius == 0.012);
    let runs = m.runs(xc, sway, z);
    let level = [(1, [0.858, 0.02], [-0.14, 0.02]), (2, [-0.14, -0.02], [0.858, -0.02])];
    let level = level.into_iter().chain([(5, [0.942, -0.02], [1.16, -0.02]), (6, [1.16, 0.02], [0.942, 0.02])]);
    for (k, a, b) in level {
        for (got, want) in runs[k].iter().zip([a, b]) {
            assert!((got[0] - want[0]).abs() < 1e-12 && (got[1] - want[1]).abs() < 1e-12, "run {k}: {runs:?}");
        }
    }
    // The wheels' centres and radii along the path, each run between two of them.
    let wheels = [
        ([xc, z + s], 0.0),
        ([xc - 0.042, 0.032], 0.012),
        ([sway - s, 0.0], 0.02),
        ([xc - 0.042, -0.032], 0.012),
        ([xc, z - s - sz], 0.012),
        ([xc + 0.042, -0.032], 0.012),
        ([sway + s + sx, 0.0], 0.02),
        ([xc + 0.042, 0.032], 0.012),
        ([xc, z + s], 0.0),
    ];
    for (k, [a, b]) in runs.iter().enumerate() {
        let t = [b[0] - a[0], b[1] - a[1]];
        for (p, (c, radius)) in [(a, wheels[k]), (b, wheels[k + 1])] {
            let off = [p[0] - c[0], p[1] - c[1]];
            assert!((off[0].hypot(off[1]) - radius).abs() < 1e-12, "run {k} off its wheel");
            assert!((off[0] * t[0] + off[1] * t[1]).abs() < 1e-12, "run {k} not tangent");
        }
    }
    let lengths =
        [s + z, s + xc - sway, s + xc - sway, s + sz - z, s + sz - z, s + sx - xc + sway, s + sx - xc + sway, s + z];
    let speeds = [
        [vx, vz],
        [vx + vz, 0.0],
        [-(vx + vz), 0.0],
        [vx, 2.0 * vx + vz],
        [vx, -(2.0 * vx - vz)],
        [-(vx - vz), 0.0],
        [vx - vz, 0.0],
        [vx, vz],
    ];
    let by_hand: f64 = (0..8)
        .map(|k| {
            let [a, b] = runs[k];
            let (mx, mz) = (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]));
            mu * lengths[k] * (mz * (speeds[k][0] + vq) - mx * speeds[k][1])
        })
        .sum();
    let got = TGantry::belt_angular(&m.belt_pieces(xc, sway, z), [vx, vz, vq]);
    assert!((got - by_hand).abs() < 1e-15 * by_hand.abs().max(1.0), "{got} against {by_hand}");
}

/// The idlers' spin in the frame's angular momentum: -2 (J / r) vx, the five idlers' turning with the belt past them
/// (+2 vx at the Z-bottom one, -(2 vx + vz), -(2 vx - vz) at the lower ones, -+vz at the upper ones).
#[test]
fn the_idlers_spin_is_in_the_frame_momentum() {
    let cfg = ENTRY.config();
    let (j, r) = (cfg.f64("idler.inertia_kgm2").unwrap(), cfg.f64("idler.radius_m").unwrap());
    let angular = |idlers: bool| {
        let m = machine(lossless_config(), &[&format!("effects.idlers = {idlers}")]);
        let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
        m.equilibrium(&[0.5, 0.3], &mut state, &mut torque);
        state[V + X] = 0.7;
        state[V + Z] = 0.2;
        m.frame_momentum(&state).unwrap().angular[1]
    };
    let hand = -2.0 * j / r * 0.7;
    assert!((angular(true) - angular(false) - hand).abs() < 1e-12, "{} against {hand}", angular(true) - angular(false));
}

/// How far the leaning Z axis raises its weight (`lean_rise`), by hand. Guide tilt only (no bending): the bar turns by
/// F h / tilt along its whole length, so the point at h rises by 1/2 (h / tilt)^2 h per F^2. Bending only: theta =
/// F (h s - s^2 / 2) / EI, 1/2 integral of theta^2 = h^5 / (15 EI^2) F^2 at the load, and beyond it, at a constant angle
/// F h^2 / (2 EI), 1/2 (d - h) h^4 / (4 EI^2) more. The pendulum stiffness of the weight is then c = 2 k^2 m_z g rise.
#[test]
fn the_lean_raises_the_weight_by_the_hand_formula() {
    let tilt_only = machine(lossless_config(), &["effects.tool_flex = true", "effects.z_axis_bending = false"]);
    let h = tilt_only.z_com_drop;
    let tilt = tilt_only.flex.as_ref().unwrap().tilt;
    let by_hand = 0.5 * (h / tilt).powi(2) * h;
    assert!((tilt_only.lean_rise(h, h) - by_hand).abs() < 1e-12 * by_hand, "{}", tilt_only.lean_rise(h, h));
    let k = tilt_only.flex_at(0.0).0;
    let c = 2.0 * k * k * tilt_only.m_z() * tilt_only.g * by_hand;
    assert!((tilt_only.lean_weight_stiffness(0.0) - c).abs() < 1e-9 * c);
    let bend_only = machine(lossless_config(), &["effects.tool_flex = false", "effects.z_axis_bending = true"]);
    let ei = bend_only.flex.as_ref().unwrap().ei;
    let at_load = h.powi(5) / (15.0 * ei * ei);
    assert!((bend_only.lean_rise(h, h) - at_load).abs() < 1e-12 * at_load);
    let d = bend_only.z_tool_drop;
    let beyond = at_load + 0.5 * (d - h) * h.powi(4) / (4.0 * ei * ei);
    assert!((bend_only.lean_rise(d, h) - beyond).abs() < 1e-12 * beyond, "{}", bend_only.lean_rise(d, h));
}

/// A pose's sideways process force changes the modes through the lean it holds (the k' u0 cross term).
#[test]
fn a_sideways_process_force_moves_the_modes() {
    let edit = ["effects.tool_flex = true", "effects.z_axis_bending = true", "effects.process_force = true"];
    let mut m = machine(lossless_config(), &edit);
    let hz = |m: &TGantry| m.modal(&[0.5, 0.3]).iter().map(|(mode, _)| mode.hz).collect::<Vec<f64>>();
    let free = hz(&m);
    m.dwelling = true;
    m.process = [500.0, 0.0];
    let loaded = hz(&m);
    assert_eq!(free.len(), loaded.len());
    assert!(free.iter().zip(&loaded).any(|(a, b)| (a - b).abs() > 1e-9 * a), "{free:?} {loaded:?}");
}

/// A torn belt, by hand. The carriage on its X guide, with every loss off and the belt's mass off, has nothing left to
/// push it once all three sections are torn: it coasts at the speed it had, x = x0 + v0 t, to within the integration's
/// error, over the 0.1 s before the Z axis (which falls at 9.8 m/s2) can reach its stop 0.25 m below; the intact belt
/// decelerates it by its spring, its speed after the same time off by well over a millimetre per second.
#[test]
fn a_carriage_whose_belt_is_torn_coasts_at_the_speed_it_had() {
    let edit = ["effects.belt_mass = false", "effects.idlers = false", "effects.cable_chain = false"];
    let (x0, v0) = (0.3, 0.5);
    let coast = |torn: bool| {
        let mut m = machine(lossless_config(), &edit);
        let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
        m.equilibrium(&[x0, 0.25], &mut state, &mut hold);
        state[V + X] = v0;
        if torn {
            for i in 1..=3 {
                assert!(m.set_fault(&format!("belt.{i}"), "cut", 1.0));
            }
        }
        let mut rk = Rk4::new(N_ELASTIC);
        for _ in 0..(0.1 / DT) as usize {
            advance(&m, &mut rk, &mut state, &hold, DT, 4);
        }
        (state[X], state[V + X])
    };
    let (x, v) = coast(true);
    assert!((v - v0).abs() < 1e-9, "{v}");
    assert!((x - (x0 + v0 * 0.1)).abs() < 1e-9, "{x}");
    let (_, intact) = coast(false);
    assert!((intact - v0).abs() > 1e-3, "{intact}");
}

/// What a torn belt takes out of the machine's stored energy, by hand: each section holds the strain energy of a bar,
/// T^2 L / (2 EA), at its tension T and length L (the belt's own function reads the same off the strain and the unstretched
/// length), and the machine's energy falls by that sum for the sections torn: all three here, the weights' potential and
/// the rest unchanged. A severity below one half tears nothing.
#[test]
fn tearing_the_belt_takes_its_strain_energy_out_of_the_machine() {
    let mut m = machine(lossless_config(), &["effects.belt_mass = false"]);
    let (mut state, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.5, 0.25], &mut state, &mut hold);
    let before = m.energy(&state);
    assert!(m.set_fault("belt.2", "cut", 0.4));
    assert_eq!(m.energy(&state), before, "a severity below one half tears nothing");
    let ea = m.belt.ea;
    let (tension, geo) = (m.sections(&state).map(|f| f.tension), m.geo(state[X], state[Z]));
    let stored: f64 = (0..3).map(|i| 0.5 * tension[i] * tension[i] * geo[i] / ea).sum();
    for i in 1..=3 {
        assert!(m.set_fault(&format!("belt.{i}"), "cut", 1.0));
    }
    let lost = before - m.energy(&state);
    assert!(stored > 0.0 && (lost - stored).abs() < 0.01 * stored, "{lost} J lost, by hand {stored} J");
    // And a part the machine does not have is not taken.
    assert!(!m.set_fault("belt.4", "cut", 1.0) && !m.set_fault("belt.1", "friction", 1.0));
}

/// Everything a base feels, in the tool pose's frame, by hand. At (0.5, 0.2) m without the belt's mass: the tip is at 0.2 m,
/// the carriage (4 kg) 0.7 m over the tip's 0, the Z axis with its payload (7 kg) at 0.2 + 0.7 - 0.3 = 0.6 m. X at 2 m/s and Z at
/// 1 m/s, the wheels held still: about y 4 x 0.7 x 2 + 7 (0.6 x 2 - 0.5 x 1) = 10.5 N m s; the first moment
/// (11 x 0.5, 0, 4 x 0.7 + 7 x 0.6) = (5.5, 0, 7) kg m; the inertia about y 11 x 0.25 + 4 x 0.49 + 7 x 0.36 = 7.23 kg m^2 and
/// off the diagonal -0.5 x 7 = -3.5; the process force at the tip. (With the Z axis at z, the carriage at 0.3 m and the force
/// 0.4 m under the tip: 1.7 N m s, 2.6 kg m, a lever of -0.2 m.)
/// The belt adds its 0.42 kg: 0.26 kg level with the carriage, the runs up to the clamp 2 x 0.015 kg at 0.0895 m over it and down to the
/// bottom idler 2 x 0.065 kg at 0.341 m under it at z = 0 (`the_belt_hangs_as_deep_as_its_runs_are_long`): 0.42 x 0.7 +
/// 0.002685 - 0.04433 = 0.25235 kg m, and 0.16 kg per metre of z.
#[test]
fn the_base_feels_the_t_gantry_in_the_tool_poses_frame() {
    let at = |belt: bool, z: f64| {
        let on = format!("effects.belt_mass = {belt}");
        let mut m = machine(lossless_config(), &[&on, "effects.process_force = true", "process.force_x_n = 7.0"]);
        m.set_dwelling(true);
        let (mut s, mut torque) = (Vec::new(), [0.0; 2]);
        m.equilibrium(&[0.5, z], &mut s, &mut torque);
        (s[V + X], s[V + Z]) = (2.0, 1.0);
        m.frame_momentum(&s).unwrap()
    };
    let near =
        |got: f64, want: f64, by: f64, what: &str| assert!((got - want).abs() < by, "{what}: {got}, by hand {want}");
    let f = at(false, 0.2);
    near(f.angular[1], 10.5, 1e-9, "N m s about y");
    near(f.first_moment[0], 5.5, 1e-9, "kg m along x");
    near(f.first_moment[2], 7.0, 1e-9, "kg m along z");
    near(f.inertia[1][1], 7.23, 1e-9, "kg m^2 about y");
    near(f.inertia[0][2], -3.5, 1e-9, "kg m^2 xz");
    assert_eq!((f.external[0], f.external_at[1]), (7.0, 0.0));
    near(f.external_at[0], 0.5, 1e-9, "the tip's x");
    near(f.external_at[2], 0.2, 1e-9, "the tip's height");
    let belt = |z: f64| at(true, z).first_moment[2] - at(false, z).first_moment[2];
    near(belt(0.0), 0.25235, 1e-4, "kg m of belt");
    near(belt(0.2) - belt(0.0), 0.16 * 0.2, 1e-9, "kg m more at z = 0.2 m");
}

/// The stress drawn over the X beam: at x = 0.35 m the carriage hangs 0.5 m from the left post of a span of 1.3 m. With F on it and q = 5.33 x 9.80665
/// N/m of its own, M(x) = F x 0.8 / 1.3 + q x (1.3 - x) / 2 before it and F 0.5 (1.3 - x) / 1.3 + ... behind it: the
/// highest under the carriage, what `beam.stress` says; nothing at the posts; the upper edge pressed, and so the lower pulled.
#[test]
fn the_beams_stress_is_drawn_along_it_as_its_moment_by_hand() {
    let m = machine(ENTRY.config(), &["beam.section_modulus_m3 = 3.0e-5", "effects.beam_sag = true"]);
    let (mut s, mut hold) = (Vec::new(), [0.0; 2]);
    m.equilibrium(&[0.35, 0.1], &mut s, &mut hold);
    let mut values = Vec::new();
    Machine::signals(&m, &s, &hold, &mut values);
    let told = values[m.signal_infos().iter().position(|i| i.id == "beam.stress").unwrap()];
    let force = m.on_beam_weight();
    let by_hand = |x: f64| {
        let load = if x < 0.5 { x * 0.8 } else { 0.5 * (1.3 - x) } * force / 1.3;
        (load + 0.5 * 5.33 * 9.80665 * x * (1.3 - x)) / 3.0e-5
    };
    let mut scene = Scene::default();
    m.scene(&s, &mut scene);
    let post = scene.parts.iter().find(|p| p.id == "post").unwrap().pos[0];
    let beam: Vec<_> = scene.parts.iter().filter(|p| p.id == "beam").collect();
    for part in &beam {
        let sim_core::Shape::Box { size } = &part.shape else { panic!() };
        for (end, side) in part.stress.as_ref().unwrap().ends.iter().zip([-0.5, 0.5]) {
            let hand = by_hand((part.pos[0] + side * size[0] - post).clamp(0.0, 1.3));
            assert!(end[2] <= 0.0 && (end[2] + hand).abs() < 1e-6 * told, "{end:?} for {hand}");
        }
    }
    let highest = beam.iter().flat_map(|p| p.stress.as_ref().unwrap().ends).map(|e| -e[2]).fold(0.0, f64::max);
    assert!((by_hand(0.5) / told - 1.0).abs() < 1e-9 && highest > 0.95 * told && highest <= told, "{highest} {told}");
}
