//! The mechanics as a linear model (`sim_components::linear`).

mod hand;

use sim_components::analysis::frequency_sweep;
use sim_components::linear::{Friction, Linear, linearise};
use sim_core::{AxisInfo, Config, Machine, MachineEntry, MotorInfo, Scene, SignalInfo};
use sim_machines::{LANGUAGES, MACHINES, find, translations};

/// The belt axis with its belt's stretch and damping and nothing else.
fn two_masses() -> Config {
    let mut cfg = hand::config(find("single-axis").unwrap());
    let effects: Vec<String> = cfg.get("effects").unwrap().as_table().unwrap().keys().cloned().collect();
    for name in effects {
        cfg.set(
            &format!("effects.{name}"),
            ["belt_stretch", "belt_damping", "payload"].contains(&name.as_str()).into(),
        )
        .unwrap();
    }
    cfg
}

/// Two masses on a spring by hand: the rotor with the pulley behind the ratio 5, J = 0.3e-4 + 1e-4 / 25 = 3.4e-5 kg m^2, and
/// the carriage with its payload, m = 6 kg, at the lever r / i = 4 mm. Between them the belt (its k + jw c from the mode with
/// the pulley held: k = m w^2, c = 2 d w m) in series with the gearbox's 1e4 N m/rad at the pulley's 20 mm, 2.5e7 N/m. From torque to motor speed G = (m s^2 + k) / (s (J m s^2 + (J + m l^2) k)). The
/// model gives that from 5 to 500 Hz within 3 % (the pulley's inertia really lies between the two springs, which counts next to the resonance at 180 Hz), and so does the simulated sweep of the same machine at a small torque.
#[test]
fn the_belt_axis_is_the_two_masses_worked_out_by_hand_and_the_sweep_agrees() {
    let entry = find("single-axis").unwrap();
    let cfg = two_masses();
    let model = linearise(entry, &cfg, None, Friction::None).unwrap();
    let machine = (entry.build)(&cfg).unwrap();
    let mode = machine.modes(&model.pose)[0];
    let (j, m, l) = (3.4e-5, 6.0, 0.004);
    let w0 = std::f64::consts::TAU * mode.hz;
    let (belt, c, gearbox) = (m * w0 * w0, 2.0 * mode.damping * w0 * m, 1e4 / (0.02 * 0.02));
    let by_hand = |hz: f64| {
        let w = std::f64::consts::TAU * hz;
        // (belt + j w c) in series with the gearbox, as re + j im.
        let (sum, d) = (belt + gearbox, w * c);
        let of = sum * sum + d * d;
        let (re, im) = (gearbox * (belt * sum + d * d) / of, gearbox * gearbox * d / of);
        let share = j + m * l * l;
        (re - m * w * w).hypot(im) / (w * (share * re - j * m * w * w).hypot(share * im))
    };
    let speed = model.outputs.iter().position(|o| o.ends_with(".speed")).unwrap();
    let hz = [5.0, 15.0, 30.0, 60.0, 120.0, 300.0, 500.0];
    let swept = frequency_sweep(entry, &cfg, 0, &hz, 0.05).unwrap();
    for (f, point) in hz.iter().zip(&swept) {
        let [re, im] = model.response(speed, 0, *f).unwrap();
        let (gain, hand) = (re.hypot(im), by_hand(*f));
        assert!((gain / hand - 1.0).abs() < 0.03, "{f} Hz: {gain} against {hand} by hand");
        assert!((point.gain / gain - 1.0).abs() < 0.02, "{f} Hz: {gain} against {} swept", point.gain);
        let phase = im.atan2(re).to_degrees() - point.phase_deg;
        assert!((phase - 360.0 * (phase / 360.0).round()).abs() < 2.0, "{f} Hz: {phase} deg apart");
    }
}

/// Stuck, the friction holds the carriage and the shaft like springs: pushed slowly the motor hardly turns, and without
/// friction it runs away. The file says which of the two it is.
#[test]
fn friction_at_rest_is_a_spring_or_nothing_as_asked() {
    let entry = find("single-axis").unwrap();
    let cfg = entry.config();
    let slow = |friction| {
        let model = linearise(entry, &cfg, None, friction).unwrap();
        let [re, im] = model.response(0, 0, 0.1).unwrap();
        re.hypot(im)
    };
    let (stuck, free) = (slow(Friction::Stuck), slow(Friction::None));
    assert!(free > 100.0 * stuck, "{stuck} rad per N m stuck, {free} free");
    for lang in LANGUAGES {
        let tr = translations(lang, entry);
        let text = |f| linearise(entry, &cfg, None, f).unwrap().matlab(entry.id, &tr);
        assert!(text(Friction::Stuck).contains(tr.tr("linear-friction-stuck")));
        assert!(text(Friction::None).contains(tr.tr("linear-friction-none")));
    }
    assert!(linearise(entry, &cfg, Some(&[7.0]), Friction::None).is_err());
}

/// A machine file's ids are its writer's text: none of it gets out of the comment or the string it stands in.
#[test]
fn an_id_with_a_line_break_or_a_quote_stays_inside_its_comment() {
    let entry = find("single-axis").unwrap();
    let mut l = linearise(entry, &entry.config(), None, Friction::None).unwrap();
    l.inputs[0] = "m'); system('x".into();
    let tr = translations("en", entry);
    for text in [l.matlab("a\nsystem('x')", &tr), l.python("a\nimport os", &tr)] {
        assert!(
            !text.contains("system('x") && !text.lines().any(|l| l.starts_with("system") || l.contains("import os"))
        );
    }
}

/// A mass on a spring and a damper by hand, x'' = -4 x - 2 x' + u1 + 3 u2, at 1 rad/s: x / u1 = 1 / (4 - 1 + 2j) = (3 - 2j) / 13,
/// and x' = j x. So x' / u1 = (2 + 3j) / 13, and x / u2 = (9 - 6j) / 13, with 0.5 of u2 straight through on top. The file
/// a controller is designed with holds these very matrices, row after row.
#[test]
fn the_response_and_the_files_are_those_of_the_matrices() {
    let entry = find("single-axis").unwrap();
    let mut l = linearise(entry, &entry.config(), None, Friction::None).unwrap();
    let names = |of: [&str; 2]| of.map(String::from).to_vec();
    (l.states, l.inputs, l.outputs) = (names(["x", "v"]), names(["u1", "u2"]), names(["y1", "y2"]));
    (l.a, l.b) = (vec![0.0, 1.0, -4.0, -2.0], vec![0.0, 0.0, 1.0, 3.0]);
    (l.c, l.d) = (vec![1.0, 0.0, 0.0, 1.0], vec![0.0, 0.5, 0.0, 0.0]);
    let at = |output, input, re: f64, im: f64| {
        let [r, i] = l.response(output, input, 1.0 / std::f64::consts::TAU).unwrap();
        assert!((r - re).abs() < 1e-12 && (i - im).abs() < 1e-12, "{output} {input}: {r} {i}");
    };
    at(0, 0, 3.0 / 13.0, -2.0 / 13.0);
    at(1, 0, 2.0 / 13.0, 3.0 / 13.0);
    at(0, 1, 9.0 / 13.0 + 0.5, -6.0 / 13.0);
    let tr = translations("en", entry);
    // An id of letters, digits and _-. stays as it is.
    assert!(l.file("model.m", "axis-2_b.c", &tr).unwrap().contains("axis-2_b.c, ["));
    let matlab = l.file("model.m", "m", &tr).unwrap();
    for part in ["A = [\n  0e0 1e0\n  -4e0 -2e0\n];", "B = [\n  0e0 0e0\n  1e0 3e0\n];", "D = [\n  0e0 5e-1\n"] {
        assert!(matlab.contains(part), "{part}\n{matlab}");
    }
    let python = l.file("model.py", "m", &tr).unwrap();
    for part in ["A = np.array([\n    [0e0, 1e0],\n    [-4e0, -2e0],\n])", "C = np.array([\n    [1e0, 0e0],"] {
        assert!(python.contains(part), "{part}\n{python}");
    }
    assert_eq!(l.file("model.xls", "m", &tr), None);
}

/// The belt axis without friction: the carriage, the pulley and the rotor, a place and a rate each; the seventh number the
/// machine integrates, the guide's bristles, is joined to nothing and left out. Stuck it is there. The torque turns the
/// rotor and the gearbox's input alone, B = 1 / (4.3e-5 + 4.23e-5) kg m^2.
#[test]
fn a_state_joined_to_nothing_is_left_out() {
    let entry = find("single-axis").unwrap();
    let of = |friction| linearise(entry, &entry.config(), None, friction).unwrap();
    let (free, stuck) = (of(Friction::None), of(Friction::Stuck));
    let six = ["tool.x.place", "inner.2", "motor.m.angle", "tool.x.rate", "inner.5", "motor.m.speed"];
    assert_eq!(free.states, six);
    assert_eq!((&stuck.states[..6], &stuck.states[6..]), (&six.map(String::from)[..], &["inner.7".to_string()][..]));
    assert!(free.b[..5].iter().all(|b| *b == 0.0) && (free.b[5] * 8.53e-5 - 1.0).abs() < 1e-6, "{:?}", free.b);
}

/// Every shipped machine gives a model of finite numbers whose widths fit and whose names are each there once.
#[test]
fn every_machine_has_a_linear_model() {
    for entry in MACHINES {
        for friction in [Friction::Stuck, Friction::None] {
            let l: Linear = linearise(entry, &entry.config(), None, friction).unwrap();
            let (n, m, p) = (l.states.len(), l.inputs.len(), l.outputs.len());
            assert_eq!([l.a.len(), l.b.len(), l.c.len(), l.d.len()], [n * n, n * m, p * n, p * m], "{}", entry.id);
            assert!([&l.a, &l.b, &l.c].iter().all(|x| x.iter().all(|x| x.is_finite())), "{}", entry.id);
            let names: std::collections::BTreeSet<_> = l.states.iter().collect();
            assert!(n > 0 && names.len() == n, "{}: {:?}", entry.id, l.states);
            assert_eq!(l.drives.len(), m);
        }
    }
}

/// Six states, each tied to the rest in one way alone or in none: the place x' = drift; a sum' = x that nothing reads; a
/// heat' = torque that nothing reads; the drift, which never changes; a speed that only the motor's sensor sees; and
/// lost' = -lost, which nothing moves and nobody sees.
struct Loose(Vec<AxisInfo>, Vec<MotorInfo>);

impl Machine for Loose {
    fn axes(&self) -> &[AxisInfo] {
        &self.0
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.1
    }
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        motors.copy_from_slice(tool);
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        tool.copy_from_slice(motors);
    }
    fn state_len(&self) -> usize {
        6
    }
    fn equilibrium(&self, pose: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        *state = vec![pose[0], 0.0, 0.0, 0.0, 0.0, 0.0];
        torque.fill(0.0);
    }
    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        out.copy_from_slice(&[s[3], s[0], torque[0], 0.0, 0.0, -s[5]]);
    }
    fn tool_state(&self, s: &[f64], place: &mut [f64], rate: &mut [f64]) {
        (place[0], rate[0]) = (s[0], 0.0);
    }
    fn set_tool_velocity(&self, _: &mut [f64], _: &[f64]) {}
    fn motor_state(&self, s: &[f64], angle: &mut [f64], speed: &mut [f64]) {
        (angle[0], speed[0]) = (0.0, s[4]);
    }
    fn feedforward_torque(&self, _: &[f64], _: &[f64], _: &mut [f64]) {}
    fn energy(&self, _: &[f64]) -> f64 {
        0.0
    }
    fn set_payload_attached(&mut self, _: bool) {}
    fn signal_infos(&self) -> Vec<SignalInfo> {
        Vec::new()
    }
    fn base_signals(&self, _: &[f64], _: &[f64], _: &mut Vec<f64>) {}
    fn scene(&self, _: &[f64], _: &mut Scene) {}
}

/// One tie is enough for a state to stay in the model, whichever it is; only the last, with none, goes.
#[test]
fn a_state_stays_that_anything_moves_or_that_moves_anything() {
    let build = |_: &Config| -> Result<Box<dyn Machine>, sim_core::ConfigError> {
        let x =
            AxisInfo { id: "x", key: "x", unit: "m", min: -1.0, max: 1.0, max_vel: 1.0, max_acc: 1.0, max_jerk: 1.0 };
        Ok(Box::new(Loose(vec![x], vec![MotorInfo { id: "m", key: "m" }])))
    };
    let entry = MachineEntry { build, ..*find("single-axis").unwrap() };
    let l = linearise(&entry, &entry.config(), Some(&[0.0]), Friction::None).unwrap();
    assert_eq!(l.states, ["tool.x.place", "inner.2", "inner.3", "inner.4", "motor.m.speed"]);
}

/// The belt axis under a force on its carriage with its loops closed. The speed loop's integral part holds the motor, so a
/// slow force meets the belt, m w^2 with the mode the machine gives with the pulley held, in series with the gearbox's
/// 1e4 N m/rad at the pulley's 19.8944 mm, 2.5266e7 N/m. A force far above that mode meets the carriage's 4 kg alone: x / F =
/// -1 / (m w^2).
#[test]
fn a_machine_gives_way_as_its_springs_when_slow_and_as_its_mass_when_fast() {
    use sim_components::milling::machine_tip;
    use std::f64::consts::TAU;
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set_text("effects.payload = false").unwrap();
    let built = (entry.build)(&cfg).unwrap();
    let first = built.modes(&cfg.f64s("start.pose").unwrap())[0].hz;
    let axis = built.axes()[0].id;
    let fast = 200.0 * first;
    let found = machine_tip(entry, &cfg, axis, &[1e-3, fast]).unwrap();
    let mass = -1.0 / (found[1].1[0] * (TAU * fast).powi(2));
    assert!((mass / 4.0 - 1.0).abs() < 1e-3, "{mass} kg");
    let (belt, slow) = (4.0 * (TAU * first).powi(2), 1.0 / found[0].1[0]);
    let by_hand = 1.0 / (1.0 / belt + 1.0 / 2.5266e7);
    assert!((slow / by_hand - 1.0).abs() < 2e-3, "{slow} N/m against {by_hand}");
    assert!(machine_tip(entry, &cfg, "nothing", &[1.0]).is_err());
}

/// Every machine but the crane (whose hanging load is what can be pushed, not its trolley) says how it gives way along each of
/// its axes. The hexapod takes forces on its legs, each of which gives way alike: along x as along y, about rx as about ry,
/// and least along z, where its legs stand steepest.
#[test]
fn every_machine_gives_way_to_a_force_along_its_own_axes() {
    let hz = [0.5, 300.0];
    for entry in MACHINES {
        let cfg = entry.config();
        let found: Vec<_> = (entry.build)(&cfg)
            .unwrap()
            .axes()
            .iter()
            .map(|a| sim_components::milling::machine_tip(entry, &cfg, a.id, &hz))
            .collect();
        if entry.id == "overhead-crane" {
            assert!(found.iter().all(|f| f.is_err()), "{found:?}");
            continue;
        }
        let found: Vec<_> = found.into_iter().map(|f| f.unwrap()).collect();
        let sizes = |i: usize| found[i].iter().map(|(_, g)| g[0].hypot(g[1])).collect::<Vec<_>>();
        for i in 0..found.len() {
            assert!(sizes(i).iter().all(|g| g.is_finite() && *g > 0.0), "{} {i}: {:?}", entry.id, found[i]);
        }
        if entry.id == "hexapod" {
            for (a, b) in [(0, 1), (3, 4)] {
                assert!(sizes(a).iter().zip(sizes(b)).all(|(a, b)| (a / b - 1.0).abs() < 1e-6), "{found:?}");
            }
            assert!(sizes(2)[0] < 0.2 * sizes(0)[0], "{found:?}");
        }
    }
}
