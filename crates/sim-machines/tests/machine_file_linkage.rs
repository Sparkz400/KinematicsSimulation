//! The linkage node of machine files (crates/sim-netlist/src/linkage.rs and spatial.rs): the planar delta written as a
//! netlist in machines/planar-delta.toml and the spatial one in machines/delta-d3.toml are their crates' machines with
//! every effect the crates have (crate and file build one implementation, read from tables or from the node), their
//! cycles give the crates' signals and verdicts, the planar one passes the standard suite, and its kinematics and
//! holding torque are the hand's.

use sim_components::Sim;
use sim_components::analysis::{analyse_cycle, verdicts};
use sim_components::control::Command;
use sim_core::{Config, ConfigError, Machine, MachineEntry};
use sim_machines::{MACHINES, find, load_file};
use std::path::{Path, PathBuf};

const G: f64 = 9.80665;

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn file() -> &'static MachineEntry {
    load_file(&root().join("machines/planar-delta.toml")).unwrap_or_else(|e| panic!("{e}"))
}

fn spatial_file() -> &'static MachineEntry {
    load_file(&root().join("machines/delta-d3.toml")).unwrap_or_else(|e| panic!("{e}"))
}

/// The crate and the file, each with the same changes.
fn pair(changes: &[&str]) -> [(&'static MachineEntry, Config); 2] {
    pair_of("delta-d2", file(), changes)
}

/// A crate by its id and a file, each with the same changes.
fn pair_of(krate: &str, from_file: &'static MachineEntry, changes: &[&str]) -> [(&'static MachineEntry, Config); 2] {
    let krate = find(krate).unwrap();
    let (mut a, mut b) = (krate.config(), from_file.config());
    for change in changes {
        a.set_text(change).unwrap();
        b.set_text(change).unwrap();
    }
    [(krate, a), (from_file, b)]
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * (1.0 + a.abs().max(b.abs())) || (a.is_nan() && b.is_nan())
}

fn assert_close(what: &str, a: &[f64], b: &[f64], tol: f64) {
    assert_eq!(a.len(), b.len(), "{what}: lengths");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert!(close(*x, *y, tol), "{what}[{i}]: crate {x}, file {y}\n crate {a:?}\n file  {b:?}");
    }
}

/// Every effect of the crate's config, each switched from its default (the comparison below runs once per entry).
fn flipped() -> Vec<String> {
    flipped_of("delta-d2")
}

fn flipped_of(krate: &str) -> Vec<String> {
    let cfg = find(krate).unwrap().config();
    let effects = cfg.get("effects").unwrap().as_table().unwrap().clone();
    effects.iter().map(|(name, on)| format!("effects.{name} = {}", !on.as_bool().unwrap())).collect()
}

/// The two machines agree to 1e-9: their axes and motors, kinematics, the state at rest and the torque that holds it,
/// the derivatives of a moving state under torques, energy, feedforward, every signal (by id and value), the parts'
/// warmth and what the working range refuses; with the payload held, set down, and the brakes holding, the gearboxes
/// 10 and 20 K warm.
fn same_machine(changes: &[&str], what: &str) {
    let poses = [[0.1525, -0.5], [-0.3, -0.6], [0.05, -0.8]];
    let refused = [[0.0, -0.5], [0.45, -0.5], [0.3, -0.87], [0.0, -1.5], [0.0, -0.39]];
    same_machine_of(pair(changes), what, &poses, [[0.4, -0.3], [3.0, -2.0]], &refused);
}

/// `same_machine` for a pair of N axes: the poses to compare at, a tool velocity and acceleration, and poses to ask
/// the working range about.
fn same_machine_of<const N: usize>(
    pair: [(&'static MachineEntry, Config); 2],
    what: &str,
    poses: &[[f64; N]],
    [vel, acc]: [[f64; N]; 2],
    refused: &[[f64; N]],
) {
    let [(ea, ca), (eb, cb)] = pair;
    let (mut a, mut b) = ((ea.build)(&ca).unwrap(), (eb.build)(&cb).unwrap());
    let ids = |m: &dyn Machine| {
        (
            m.axes().iter().map(|a| (a.id, a.key, a.min, a.max, a.max_vel, a.max_acc, a.max_jerk)).collect::<Vec<_>>(),
            m.motors().iter().map(|m| (m.id, m.key)).collect::<Vec<_>>(),
            m.thermal_parts().iter().map(|p| (p.id, p.owner_key, p.scene_index)).collect::<Vec<_>>(),
            m.state_len(),
            m.setpoint_slack(),
        )
    };
    assert_eq!(ids(a.as_ref()), ids(b.as_ref()), "{what}");
    for machine in [&mut a, &mut b] {
        machine.set_part_temperatures(&[10.0, 20.0, 30.0][..N]);
    }
    for (k, &pose) in poses.iter().enumerate() {
        for machine in [&mut a, &mut b] {
            machine.set_payload_attached(k != 1);
            machine.set_brake_engaged(k == 2);
        }
        let (mut ma, mut mb) = ([0.0; N], [0.0; N]);
        a.inverse(&pose, &mut ma);
        b.inverse(&pose, &mut mb);
        assert_close(&format!("{what}: inverse"), &ma, &mb, 1e-12);
        let mut back = [0.0; N];
        b.forward(&mb, &mut back);
        assert_close(&format!("{what}: forward"), &pose, &back, 1e-12);

        let (mut sa, mut sb, mut ta, mut tb) = (Vec::new(), Vec::new(), [0.0; N], [0.0; N]);
        a.equilibrium(&pose, &mut sa, &mut ta);
        b.equilibrium(&pose, &mut sb, &mut tb);
        assert_close(&format!("{what}: equilibrium state"), &sa, &sb, 1e-9);
        assert_close(&format!("{what}: holding torque"), &ta, &tb, 1e-9);
        a.set_tool_velocity(&mut sa, &vel);
        b.set_tool_velocity(&mut sb, &vel);
        assert_close(&format!("{what}: moving state"), &sa, &sb, 1e-12);
        for (i, x) in sb.iter_mut().enumerate() {
            *x += 1e-5 * (1.0 + (i % 5) as f64);
        }
        sa.clone_from(&sb);
        let torque: [f64; N] = std::array::from_fn(|k| ta[k] + [0.7, 0.2, -0.4][k]);
        let (mut da, mut db) = (vec![0.0; sa.len()], vec![0.0; sb.len()]);
        a.derivatives(&sa, &torque, &mut da);
        b.derivatives(&sb, &torque, &mut db);
        assert_close(&format!("{what}: derivatives"), &da, &db, 1e-9);
        assert!(close(a.energy(&sa), b.energy(&sb), 1e-9), "{what}: energy");

        let (mut fa, mut fb) = ([0.0; N], [0.0; N]);
        a.feedforward_torque(&pose, &acc, &mut fa);
        b.feedforward_torque(&pose, &acc, &mut fb);
        assert_close(&format!("{what}: feedforward"), &fa, &fb, 1e-9);
        a.feedforward_torque_moving(&pose, &vel, &acc, &mut fa);
        b.feedforward_torque_moving(&pose, &vel, &acc, &mut fb);
        assert_close(&format!("{what}: feedforward moving"), &fa, &fb, 1e-9);

        let names = |m: &dyn Machine| m.signal_infos().iter().map(|s| s.id.clone()).collect::<Vec<_>>();
        assert_eq!(names(a.as_ref()), names(b.as_ref()), "{what}: signals");
        let (mut va, mut vb) = (Vec::new(), Vec::new());
        a.signals(&sa, &torque, &mut va);
        b.signals(&sb, &torque, &mut vb);
        assert_close(&format!("{what}: signal values"), &va, &vb, 1e-9);
    }
    // What the working range refuses, and why: inside, outside the band, below the bottom arc, beyond reach.
    for pose in refused {
        assert_eq!(a.unreachable(pose, 0.0), b.unreachable(pose, 0.0), "{what}: {pose:?}");
    }
}

/// Every effect of the planar delta's crate switched from its default, one at a time, and the default: the file's
/// machine is the crate's to 1e-9. Its hand checks are the crate's (crates/machine-delta-d2/src/tests.rs); the
/// linkage node has to give the same numbers.
#[test]
fn the_planar_delta_file_is_its_crate_with_every_effect() {
    same_machine(&[], "default");
    for change in flipped() {
        same_machine(&[&change], &change);
    }
}

/// The spatial delta written as a file (machines/delta-d3.toml) is its crate's machine, with every effect the crate has
/// switched from its default one at a time: the same numbers to 1e-9 (the same code, read from the node in place of the
/// crate's tables). The crate's working range is 1.2 m across, its top 0.675 m below the shoulders, 0.2 m high at the
/// edge and 0.386 m at the centre (its bottom a sphere's cap through z = -1.061 m at the centre): the refused poses lie
/// above the top, outside the cylinder, below the cap (0.907 m down at 0.55 m out), and far below.
#[test]
fn the_spatial_delta_file_is_its_crate_with_every_effect() {
    let check = |changes: &[&str], what: &str| {
        let poses = [[0.1, 0.05, -0.8], [-0.3, 0.2, -0.85], [0.0, -0.4, -0.75]];
        let refused = [[0.0, 0.0, -0.8], [0.0, 0.0, -0.6], [0.65, 0.0, -0.8], [0.55, 0.0, -1.0], [0.0, 0.0, -2.5]];
        let motion = [[0.4, -0.3, 0.2], [3.0, -2.0, 1.5]];
        same_machine_of(pair_of("delta-d3", spatial_file(), changes), what, &poses, motion, &refused);
    };
    check(&[], "default");
    for change in flipped_of("delta-d3") {
        check(&[&change], &change);
    }
}

/// The spatial delta's default cycle run in full by the crate and the file: every signal at every 16th step of the
/// first 0.3 s, and the cycle's analysis and verdicts, to 1e-9.
#[test]
fn the_spatial_delta_file_runs_its_crates_cycle() {
    let [(ea, ca), (eb, cb)] = pair_of("delta-d3", spatial_file(), &[]);
    let (mut a, mut b) = (Sim::new(ea, &ca).unwrap(), Sim::new(eb, &cb).unwrap());
    let ids = |s: &Sim| s.signal_infos().iter().map(|i| i.id.clone()).collect::<Vec<_>>();
    assert_eq!(ids(&a), ids(&b), "signals");
    for sim in [&mut a, &mut b] {
        sim.command(Command::StartCycle).unwrap();
    }
    let (mut va, mut vb) = (Vec::new(), Vec::new());
    for step in 0..(0.3 / ca.f64("sim.dt_s").unwrap()) as usize {
        a.step();
        b.step();
        if step % 16 == 0 {
            a.sample(&mut va);
            b.sample(&mut vb);
            assert_close(&format!("step {step}"), &va, &vb, 1e-9);
            va.clear();
            vb.clear();
        }
    }
    let ((names, crate_values), (file_names, values)) = (cycle_numbers(ea, &ca), cycle_numbers(eb, &cb));
    assert_eq!(names, file_names, "the same numbers, limits and verdicts");
    assert_close("cycle", &crate_values, &values, 1e-9);
}

/// Every number of a cycle's analysis and verdicts: the motor loads, then each verdict's value.
fn cycle_numbers(entry: &'static MachineEntry, cfg: &Config) -> (Vec<String>, Vec<f64>) {
    let load = analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap();
    let (mut names, mut values) = (vec!["duration".to_string()], vec![load.duration]);
    for (k, m) in load.motors.iter().enumerate() {
        for (name, v) in [
            ("peak torque", m.peak_torque),
            ("rms torque", m.rms_torque),
            ("peak speed", m.peak_speed),
            ("utilisation", m.utilisation),
            ("rms current", m.rms_current),
            ("peak current", m.peak_current),
            ("energy in", m.energy_in),
            ("energy regenerated", m.energy_regenerated),
        ] {
            names.push(format!("motor {k} {name}"));
            values.push(v);
        }
    }
    for v in verdicts(cfg, &load).unwrap() {
        names.push(format!("verdict {} {:?} (limit {}, ok {})", v.check, v.motor, v.limit, v.ok));
        values.push(v.value);
    }
    (names, values)
}

/// The default cycle run in full (controller, drives, DC link, winding heat) by the crate and the file: every signal
/// at every 16th step of the first cycle, and the cycle's analysis and verdicts, to 1e-9. Elastic and rigid, and with
/// the effects that are off by default switched on together (part heating with its feedback, the fieldbus, noise,
/// shaping, the shared DC link, ...). The two compute the same sums in the same order, so they agree to the bit; the
/// encoder's counts stay on.
#[test]
fn the_planar_delta_file_runs_its_crates_cycle() {
    let off_by_default: Vec<String> = flipped().into_iter().filter(|c| c.ends_with("true")).collect();
    let all: Vec<&str> = off_by_default.iter().map(String::as_str).collect();
    let variants: [Vec<&str>; 3] = [vec![], vec!["effects.joint_elasticity = false"], all];
    for changes in &variants {
        let what = format!("{changes:?}");
        let [(ea, ca), (eb, cb)] = pair(changes);
        let (mut a, mut b) = (Sim::new(ea, &ca).unwrap(), Sim::new(eb, &cb).unwrap());
        let ids = |s: &Sim| s.signal_infos().iter().map(|i| i.id.clone()).collect::<Vec<_>>();
        assert_eq!(ids(&a), ids(&b), "{what}: signals");
        for sim in [&mut a, &mut b] {
            sim.command(Command::StartCycle).unwrap();
        }
        let (mut va, mut vb) = (Vec::new(), Vec::new());
        let steps = (0.5 / ca.f64("sim.dt_s").unwrap()) as usize;
        for step in 0..steps {
            a.step();
            b.step();
            if step % 16 == 0 {
                a.sample(&mut va);
                b.sample(&mut vb);
                assert_close(&format!("{what}: step {step}"), &va, &vb, 1e-9);
                va.clear();
                vb.clear();
            }
        }
        let ((names, crate_values), (file_names, values)) = (cycle_numbers(ea, &ca), cycle_numbers(eb, &cb));
        assert_eq!(names, file_names, "{what}: the same numbers, limits and verdicts");
        assert_close(&format!("{what}: cycle"), &crate_values, &values, 1e-9);
    }
}

/// The start pose and the cycle's targets moved by `dz` in z, as the crate's `suite_configs` lowers them.
fn lowered(cfg: &mut Config, dz: f64) {
    let start = cfg.f64s("start.pose").unwrap();
    cfg.set_text(&format!("start.pose = [{:?}, {:?}]", start[0], start[1] + dz)).unwrap();
    let segments: Vec<String> = cfg
        .array("cycle.segment")
        .unwrap()
        .iter()
        .map(|s| {
            let t: Vec<f64> = s["target"].as_array().unwrap().iter().map(|v| v.as_float().unwrap()).collect();
            format!(
                "{{ target = [{:?}, {:?}], dwell_s = {:?}, payload = {} }}",
                t[0],
                t[1] + dz,
                s["dwell_s"].as_float().unwrap(),
                s["payload"].as_bool().unwrap()
            )
        })
        .collect();
    cfg.set_text(&format!("cycle.segment = [{}]", segments.join(", "))).unwrap();
}

/// The standard suite on the file, with the crate's loss-free configs: every loss off, the working range 150 mm lower
/// (where the plate's vertical mode under constant torques is stable, see the crate), rigid and elastic, with and
/// without the payload, the elastic one with the payload also with part heating and its feedback.
#[test]
fn the_planar_delta_file_passes_the_standard_suite() {
    use std::sync::Mutex;
    static LOSSLESS: Mutex<Vec<Config>> = Mutex::new(Vec::new());
    fn lossless() -> Vec<Config> {
        LOSSLESS.lock().unwrap().clone()
    }
    let shipped = file();
    let mut configs = Vec::new();
    for (elastic, payload) in [(false, true), (false, false), (true, true), (true, false)] {
        let mut cfg = shipped.config();
        for effect in sim_netlist::linkage::LOSSY_EFFECTS {
            cfg.set_text(&format!("effects.{effect} = false")).unwrap();
        }
        cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
        cfg.set_text("joint.stop_damping_nm_s_rad = 0.0").unwrap();
        cfg.set_text("workspace.top_z_m = -0.55").unwrap();
        lowered(&mut cfg, -0.15);
        cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
        cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
        cfg.set_text(&format!("effects.part_heating = {}", elastic && payload)).unwrap();
        cfg.set_text(&format!("effects.thermal_feedback = {}", elastic && payload)).unwrap();
        configs.push(cfg);
    }
    *LOSSLESS.lock().unwrap() = configs;
    sim_core::testkit::run_standard_suite(&MachineEntry { suite_configs: lossless, ..*shipped });
}

/// The inverse kinematics at (x, z) = (0.1, -0.5) m by hand (e = 0.15 - 0.05 = 0.1 m, L_a = 0.4 m, L_b = 0.7 m).
/// Arm 1 sees x' = x = e, so its equation A cos t + B sin t + C = 0 has A = 0: B = 2 L_a z = -0.4, C = 0.5^2 + 0.4^2 -
/// 0.7^2 = -0.08, sin t = -C / B = -0.2, t_1 = -asin(0.2) = -0.2013579 rad (-11.537 deg; the elbow out, cos t > 0).
/// Arm 2 sees x' = -0.1: A = -2 L_a (x' - e) = 0.16, B = -0.4, C = 0.2^2 + 0.5^2 + 0.4^2 - 0.7^2 = -0.04, so
/// 0.16 cos t - 0.4 sin t = 0.04; with R = sqrt(0.16^2 + 0.4^2) = 0.430813 and phi = atan2(0.4, 0.16) = 1.190290,
/// cos(t + phi) = 0.04 / R = 0.092848, t + phi = 1.477815, t_2 = 0.287525 rad (16.474 deg; the other root, -2.668 rad,
/// is the elbow in). The motors turn 20 times that. Both elbows then lie 0.7 m from the plate.
#[test]
fn the_linkage_inverse_kinematics_at_a_pose_is_the_hand_calculation() {
    let machine = (file().build)(&file().config()).unwrap();
    let mut motors = [0.0; 2];
    machine.inverse(&[0.1, -0.5], &mut motors);
    let t = motors.map(|m| m / 20.0);
    assert!((t[0] + 0.2f64.asin()).abs() < 1e-12, "arm 1: {}", t[0]);
    assert!((t[0] + 0.2013579).abs() < 1e-7 && (t[1] - 0.287525).abs() < 1e-6, "{t:?}");
    let (r, phi) = (0.16f64.hypot(0.4), 0.4f64.atan2(0.16));
    assert!((t[1] - ((0.04 / r).acos() - phi)).abs() < 1e-12, "arm 2: {}", t[1]);
    for (k, side) in [(0, 1.0), (1, -1.0)] {
        let elbow = [side * (0.1 + 0.4 * t[k].cos()), -0.4 * t[k].sin()];
        assert!(((0.1 - elbow[0]).hypot(-0.5 - elbow[1]) - 0.7).abs() < 1e-12, "forearm {k}");
    }
    let mut back = [0.0; 2];
    machine.forward(&motors, &mut back);
    assert!((back[0] - 0.1).abs() < 1e-12 && (back[1] + 0.5).abs() < 1e-12, "{back:?}");
}

/// Static hold at the centre, 100 mm below the top, as the crate's test works it out: the arm angle from
/// (e + L_a cos t)^2 + (z + L_a sin t)^2 = L_b^2 by halving, dz/dt per arm = (-L_a cos t + (e + L_a cos t) L_a sin t /
/// (z + L_a sin t)) / 2. The weight splits each forearm pair (0.6 kg) a half to the elbow and a half to the plate,
/// whatever the inertia share (0.6667): m_nt = 1.0 + 5 + 2 (1/2) 0.6 = 6.6 kg, m_LG = 1.2 * 0.2 + 0.4 (0.4 + 0.5 * 0.6) =
/// 0.520 kg m. Each gearbox holds -(g m_LG cos t) + m_nt g dz/dt = -5.098 - 13.270 = -18.368 N m at t = 1.4290 deg
/// (negative: the arm is held up), the motor that over 20: -0.91840 N m.
#[test]
fn the_linkage_holds_the_plate_at_the_centre_with_the_hand_calculated_torque() {
    let mut cfg = file().config();
    cfg.set_text("effects.torque_ripple = false").unwrap();
    let machine = (file().build)(&cfg).unwrap();
    let (e, la, lb, z) = (0.1f64, 0.4f64, 0.7f64, -0.5f64);
    let f = |t: f64| (e + la * t.cos()).powi(2) + (z + la * t.sin()).powi(2) - lb * lb;
    let (mut lo, mut hi) = (-60f64.to_radians(), 90f64.to_radians());
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if f(lo) * f(mid) <= 0.0 { hi = mid } else { lo = mid }
    }
    let t = 0.5 * (lo + hi);
    let dz = (-la * t.cos() + (e + la * t.cos()) * la * t.sin() / (z + la * t.sin())) / 2.0;
    let (m_nt, m_lg) = (1.0 + 5.0 + 2.0 * 0.5 * 0.6, 1.2 * 0.2 + 0.4 * (0.4 + 0.5 * 0.6));
    let by_hand = -G * m_lg * t.cos() + m_nt * G * dz;
    assert!((t.to_degrees() - 1.4290).abs() < 1e-3 && (by_hand + 18.368).abs() < 0.002, "{by_hand} N m");
    let (mut state, mut torque) = (Vec::new(), [0.0; 2]);
    machine.equilibrium(&[0.0, z], &mut state, &mut torque);
    for k in 0..2 {
        assert!((state[k] - t).abs() < 1e-9, "arm angle {}", state[k]);
        assert!((torque[k] - by_hand / 20.0).abs() < 1e-6, "motor torque {} against {}", torque[k], by_hand / 20.0);
    }
}

/// The friction feedforward (`Machine::steady_friction`) carries the gearbox's loss on the weight too: on the rigid
/// linkage with its losses, moving the plate at a steady 0.05 m/s up and down and sideways, the torques that leave the
/// plate without acceleration (a Newton solve of the rigid model: the plate's acceleration from the tool's velocity a
/// microsecond along the model's rates, the Jacobian by differences) are the loss-free feedforward plus
/// `steady_friction`: as shipped (the gearbox's drag on, its efficiency at part load near 1) and with a plain efficiency
/// of 0.94, where lifting takes more than lowering gives back (the loss on the weight), to 1e-11 of the torque (1.1e-12
/// at most, the Newton solve's rounding). Until 17 November the rigid model took the efficiency's fade over the power at
/// the loss-free acceleration and `linkage::steady_loss` stopped after four rounds: 5.5e-5 at 0.05 m/s aslant and
/// 1.3e-4 at 0.01 m/s, 2.4e-8 with the model at its fixed point; both now at theirs (`mech::settled_loss`).
#[test]
fn the_linkage_friction_feedforward_takes_the_loss_on_the_weight() {
    for drag in [true, false] {
        let mut cfg = file().config();
        for line in [
            "effects.joint_elasticity = false",
            "effects.torque_ripple = false",
            &format!("effects.gearbox_drag = {drag}"),
        ] {
            cfg.set_text(line).unwrap();
        }
        let machine = (file().build)(&cfg).unwrap();
        let pos = [0.05, -0.55];
        let mut vertical = Vec::new();
        for vel in [[0.0, 0.05], [0.0, -0.05], [0.05, 0.0], [-0.05, 0.02], [0.0, 0.01], [0.0, -0.01], [-0.01, 0.004]] {
            let (mut state, mut held) = (Vec::new(), [0.0; 2]);
            machine.equilibrium(&pos, &mut state, &mut held);
            machine.set_tool_velocity(&mut state, &vel);
            let acc = |t: [f64; 2]| {
                let mut rates = vec![0.0; machine.state_len()];
                machine.derivatives(&state, &t, &mut rates);
                let velocity = |h: f64| {
                    let s: Vec<f64> = state.iter().zip(&rates).map(|(s, r)| s + h * r).collect();
                    let (mut p, mut v) = ([0.0; 2], [0.0; 2]);
                    machine.tool_state(&s, &mut p, &mut v);
                    v
                };
                let (ahead, behind) = (velocity(1e-6), velocity(-1e-6));
                [(ahead[0] - behind[0]) / 2e-6, (ahead[1] - behind[1]) / 2e-6]
            };
            let mut t = held;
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
            assert!(a[0].abs() < 1e-7 && a[1].abs() < 1e-7, "{a:?}");
            let (mut ff, mut friction) = ([0.0; 2], [0.0; 2]);
            machine.feedforward_torque_moving(&pos, &vel, &[0.0; 2], &mut ff);
            machine.steady_friction(&pos, &vel, &mut friction);
            for k in 0..2 {
                println!(
                    "drag {drag}, {vel:?}: motor {k}: off {:.2e} of the torque",
                    (t[k] - ff[k] - friction[k]) / t[k]
                );
                assert!(
                    (t[k] - ff[k] - friction[k]).abs() < 1e-11 * t[k].abs(),
                    "drag {drag}, {vel:?}: motor {k}: {t:?} against {ff:?} + {friction:?}"
                );
            }
            if vel[0] == 0.0 {
                vertical.push(friction[0]);
            }
        }
        // Up and down: the loss on the weight is what the two frictions do not cancel.
        let net = vertical[0] + vertical[1];
        println!("drag {drag}: friction up {} and down {} N m", vertical[0], vertical[1]);
        // Without the loss on the weight they would cancel: lifting -g (1 / eta - 1) more, lowering -g (1 - eta) less, net
        // -g (1 / eta + eta - 2) = 1.037 * 0.00383 = 0.0040 N m (and the friction's own loss).
        assert!(drag || net < -0.003, "{net}");
    }
}

/// A broken linkage is refused with its key and line.
#[test]
fn a_broken_linkage_is_refused_with_its_key_and_line() {
    let text = std::fs::read_to_string(root().join("machines/planar-delta.toml")).unwrap().replace("\r\n", "\n");
    let known: Vec<Config> = MACHINES.iter().map(|m| m.config()).collect();
    let refused = |from: &str, to: &str| -> (ConfigError, Option<usize>) {
        let broken = text.replacen(from, to, 1);
        assert_ne!(broken, text, "the change applies");
        match sim_netlist::from_text(&broken, true, "broken", &known, sim_machines::build_arm) {
            Ok(_) => panic!("a broken file loaded: {to}"),
            Err(e) => e,
        }
    };
    let line_with = |needle: &str| text.lines().position(|l| l.contains(needle)).unwrap() + 1;

    // A forearm no longer than the upper arm cannot reach under it.
    let (e, line) = refused("forearm_m = 0.7\n", "forearm_m = 0.35\n");
    assert_eq!(e, ConfigError::Invalid("machine.linkage[delta].forearm_m (longer than the upper arm)".into()));
    assert_eq!(line, Some(line_with("forearm_m = \"geometry.forearm_m\"")));
    // An arm's gearbox that is not there, and one arm twice.
    let (e, _) = refused("arms = [\"gearbox_1\", \"gearbox_2\"]", "arms = [\"gearbox_1\", \"gearbox_3\"]");
    assert_eq!(e, ConfigError::Invalid("machine.linkage[delta].arms = \"gearbox_3\"".into()));
    let (e, _) = refused("arms = [\"gearbox_1\", \"gearbox_2\"]", "arms = [\"gearbox_1\", \"gearbox_1\"]");
    assert!(matches!(e, ConfigError::Invalid(d) if d.starts_with("machine.linkage[delta].arms (two")));
    // A stroke on a linkage's axis, and a belt node beside the linkage.
    let (e, line) = refused("id = \"x\"\n", "id = \"x\"\nstroke_m = 0.8\n");
    assert_eq!(
        e,
        ConfigError::Invalid(
            "machine.axis[x].stroke_m (a linkage's axes take their range from the linkage's working range)".into()
        )
    );
    assert_eq!(line, Some(line_with("id = \"x\"") + 1));
    let (e, _) = refused(
        "[[machine.linkage]]",
        "[[machine.body]]\nid = \"plate\"\nmass_kg = 1.0\naxes = [\"x\"]\n\n[[machine.linkage]]",
    );
    assert_eq!(
        e,
        ConfigError::Invalid(
            "machine.body[plate] (a file with a linkage has axes, motors, gearboxes and the linkage only)".into()
        )
    );
    // A belt effect switched on: a linkage has no belt, and the effect would be ignored without a word.
    let (e, line) = refused("[effects]\n", "[effects]\nbelt_wrap = true\n");
    assert_eq!(e, ConfigError::Invalid("effects.belt_wrap (a linkage has no belt: switch it off)".into()));
    assert_eq!(line, Some(line_with("[effects]") + 1));
    // A spatial linkage's value on the planar one.
    let (e, _) = refused("height_edge_m = \"", "radius_m = 0.4\nheight_edge_m = \"");
    assert_eq!(e, ConfigError::Invalid("machine.linkage[delta].radius_m (not for a linkage of two arms)".into()));
    // A misspelt field of the node.
    let (e, _) = refused("upper_arm_kg = \"", "upper_arm_kgs = \"");
    assert_eq!(e, ConfigError::Unknown("machine.linkage[delta].upper_arm_kgs".into()));
}

fn scissor_file() -> &'static MachineEntry {
    load_file(&root().join("machines/scissor-lift.toml")).unwrap_or_else(|e| panic!("{e}"))
}

/// The scissor lift of machines/scissor-lift.toml held at two heights, rigid, without the screw's and gearbox's loss
/// and the ripple, by hand. The weight is the platform, the payload and half the arms: W = (60 + 200 + 20) 9.80665 =
/// 2745.862 N. Two stages of 1 m arms stand s = h / 2 high with the feet u = sqrt(1 - s^2) apart; the screw pulls the
/// foot with F = W n u / s = W 2 cot(alpha):
/// - at h = 0.6 m: u = 0.953939, cot = 3.179797, F = 17462.57 N, the screw (lead 10 mm, c = 1.591549 mm/rad) holds
///   F c = 27.79254 N m, the motor behind ratio 20 1.389627 N m;
/// - at h = 1.4 m: u = 0.714143, cot = 1.020204, F = 5602.68 N, 8.916941 N m, the motor 0.445847 N m.
///
/// The force ratio between the two, 3.116825, is cot over cot: the lift needs three times the force low down.
#[test]
fn the_scissor_lift_holds_its_platform_with_the_hand_calculated_force_at_two_heights() {
    let mut cfg = scissor_file().config();
    for off in ["joint_elasticity", "gearbox_efficiency", "torque_ripple"] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    let machine = (scissor_file().build)(&cfg).unwrap();
    for (h, force, motor) in [(0.6, 17_462.57, 1.389_627), (1.4, 5602.68, 0.445_847)] {
        let (mut state, mut torque) = (Vec::new(), [0.0]);
        machine.equilibrium(&[h], &mut state, &mut torque);
        assert!((torque[0] - motor).abs() < 1e-6, "h = {h}: motor {} N m against {motor}", torque[0]);
        let mut values = Vec::new();
        machine.signals(&state, &torque, &mut values);
        let at = machine.signal_infos().iter().position(|s| s.id == "scissor.scissor.actuator_force").unwrap();
        assert!((values[at] - force).abs() < 0.01, "h = {h}: {} N on the foot against {force}", values[at]);
        let (mut pos, mut vel) = ([0.0], [0.0]);
        machine.tool_state(&state, &mut pos, &mut vel);
        assert!((pos[0] - h).abs() < 1e-12, "{pos:?}");
    }
    assert!((3.179_797 / 1.020_204f64 - 3.116_825).abs() < 1e-5);
}

/// The scissor lift with its brake and every loss off, let go at 0.65 m with no torque, falls onto its end stop at
/// 0.6 m and comes to rest on the stop's spring (it fell on without end before: 0.6 m below the lowest height).
/// By hand, rigid: the weight W = (60 + 200 + 20) 9.80665 = 2745.862 N on the stop spring k = 1e6 N/m
/// (`lift.stop_stiffness_n_m`, at the platform): the spring is pressed W / k = 2.745862 mm, so the platform rests at
/// 0.6 - 0.002745862 = 0.597254 m. (On the screw's angle the spring is k h'(0)^2 and the weight -g m_g h'; their
/// balance gives the same compression, to the 0.5 % by which h' changes over the 0.27 rad the screw turns.)
#[test]
fn the_scissor_lift_let_fall_comes_to_rest_on_its_end_stop() {
    use sim_core::{Rk4, advance_refined, testkit::DT};
    let mut cfg = scissor_file().config();
    for off in [
        "joint_elasticity",
        "gearbox_efficiency",
        "torque_ripple",
        "motor_friction",
        "holding_brake",
        "gearbox_backlash",
    ] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    let machine = (scissor_file().build)(&cfg).unwrap();
    let (mut state, mut hold) = (Vec::new(), [0.0]);
    machine.equilibrium(&[0.65], &mut state, &mut hold);
    let mut rk = Rk4::new(state.len());
    let (mut lowest, mut pos, mut vel) = (f64::MAX, [0.0], [0.0]);
    for _ in 0..(3.0 / DT) as usize {
        advance_refined(machine.as_ref(), &mut rk, &mut state, &[0.0], DT, 4);
        machine.tool_state(&state, &mut pos, &mut vel);
        lowest = lowest.min(pos[0]);
    }
    let by_hand = 0.6 - 280.0 * 9.80665 / cfg.f64("lift.stop_stiffness_n_m").unwrap();
    assert!((pos[0] - by_hand).abs() < 5e-5, "rests at {} m, by hand {by_hand} m", pos[0]);
    assert!(lowest > 0.6 - 0.03, "the fall went down to {lowest} m");
}

/// The top stop is k = 1e6 N/m in the platform's height (`lift.stop_stiffness_n_m`), as the bottom one: it took the
/// bottom's lever, k h'(0)^2 on the screw's angle, 9.71 times too stiff at the top (h'(0) / h'(top) = 3.117). By hand,
/// rigid, without gravity and every loss: the motor's 0.4 N m behind ratio 20 push the screw with 8 N m into the stop. At
/// the top (h = 1.4 m, s = 0.7, u = 0.714143, c = 0.01 / 2 pi = 1.591549e-3 m/rad) h' = n c u / s = 3.247410e-3 m/rad,
/// k_theta = 1e6 h'^2 = 10.54567 N m/rad, the screw 8 / 10.54567 = 0.758605 rad beyond, the foot c 0.758605 = 1.207 mm
/// on: u = 0.712935, s = sqrt(1 - u^2) = 0.701230, h = 2 s = 1.402459 m, 2.459 mm above the top (F / k = 8 / h' / k =
/// 2.464 mm, less the lever's fall over the turn). The run rested 0.2535 mm above it before.
#[test]
fn the_scissor_lift_s_top_stop_is_as_stiff_in_height_as_its_bottom_stop() {
    use sim_core::{Rk4, advance_refined, testkit::DT};
    let mut cfg = scissor_file().config();
    for off in [
        "joint_elasticity",
        "gearbox_efficiency",
        "torque_ripple",
        "motor_friction",
        "holding_brake",
        "gearbox_backlash",
        "gravity",
    ] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    let machine = (scissor_file().build)(&cfg).unwrap();
    let (mut state, mut hold) = (Vec::new(), [0.0]);
    machine.equilibrium(&[1.399], &mut state, &mut hold);
    let mut rk = Rk4::new(state.len());
    let (mut pos, mut vel) = ([0.0], [0.0]);
    for _ in 0..(10.0 / DT) as usize {
        advance_refined(machine.as_ref(), &mut rk, &mut state, &[0.4], DT, 4);
    }
    machine.tool_state(&state, &mut pos, &mut vel);
    assert!((pos[0] - 1.402459).abs() < 5e-6, "rests at {} m, by hand 1.402459 m", pos[0]);
}

/// The gearbox's output torque on the scissor lift carries the screw's loss: rigid, at h = 0.6 m moving at +-0.05 m/s,
/// the motor's 1.60763 N m lifting and 1.20009 N m lowering pass the gearbox (ratio 20, 0.96) and the screw (0.9) as
/// 27.780 N m after both (1.60763 * 20 * 0.96 * 0.9 and 1.20009 * 20 / (0.96 * 0.9)); the gearbox's own shaft
/// carries 27.780 / 0.9 = 30.867 N m lifting and 27.780 * 0.9 = 25.002 N m lowering.
#[test]
fn the_scissor_lifts_gearbox_carries_the_screws_loss_both_ways() {
    let mut cfg = scissor_file().config();
    for off in ["joint_elasticity", "torque_ripple", "motor_friction"] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    let machine = (scissor_file().build)(&cfg).unwrap();
    let at =
        machine.signal_infos().iter().position(|s| s.id.starts_with("gearbox.") && s.id.ends_with(".output_torque"));
    for (speed, motor, by_hand) in [(0.05, 1.60763, 30.867), (-0.05, 1.20009, 25.002)] {
        let (mut state, mut held) = (Vec::new(), [0.0]);
        machine.equilibrium(&[0.6], &mut state, &mut held);
        machine.set_tool_velocity(&mut state, &[speed]);
        let mut values = Vec::new();
        machine.signals(&state, &[motor], &mut values);
        let output = values[at.unwrap()];
        println!("{speed} m/s, {motor} N m: output {output} N m, held {held:?}");
        assert!((output - by_hand).abs() < 2e-3, "{speed} m/s: {output} N m against {by_hand}");
    }
}

/// The scissor lift takes its load over and gives it back over the `[gripper]`'s times (effects.gripper_time), linearly,
/// not in one step. Its cycle gives the 200 kg back at the top (h = 1.4 m) and takes it over at the bottom (0.6 m), at
/// rest, each over 0.3 s. With the share s of the payload on, the weight is W = (60 + 20 + 200 s) 9.80665 N and the foot
/// carries F = W 2 cot(alpha) (see above), 2 cot = 2.040408 at the top and 6.359594 at the bottom:
/// - at the top, s = 3/4, 1/2, 1/4 a quarter, half and three quarters into the time: 4602.20, 3601.72, 2601.24 N;
/// - at the bottom, s = 1/4, 1/2, 3/4: 8107.62, 11225.94, 14344.25 N.
///
/// Within 1 % of the payload's share of the force (4001.91 and 12473.26 N): the drive holds the platform to some
/// micrometres on its end stops. As a step the force stayed at s = 1 (s = 0) until the time was over. The signal
/// `payload` shows the share, to a base step of the 0.3 s (it showed whether the payload was attached: 1 and 0 until
/// the time was over).
#[test]
fn the_scissor_lift_takes_its_load_over_linearly_over_the_gripper_time() {
    let cfg = scissor_file().config();
    assert!(cfg.bool("effects.gripper_time").unwrap() && cfg.f64("gripper.close_s").unwrap() == 0.3);
    assert_eq!(cfg.f64("gripper.open_s").unwrap(), 0.3);
    let mut sim = Sim::new(scissor_file(), &cfg).unwrap();
    let (force, share) =
        (sim.signal_index("scissor.scissor.actuator_force").unwrap(), sim.signal_index("payload").unwrap());
    sim.command(Command::StartCycle).unwrap();
    // Each gripper action: when it started, and the force at the quarters of its time.
    let mut actions: Vec<(f64, Vec<(f64, f64)>)> = Vec::new();
    let mut values = Vec::new();
    sim.run(36.0, |s| {
        if !s.control.gripper_acting() {
            return;
        }
        if actions.last().is_none_or(|(start, _)| s.time() > start + 0.3) {
            actions.push((s.time(), Vec::new()));
        }
        let (start, seen) = actions.last_mut().unwrap();
        if s.time() >= *start + 0.075 * (seen.len() + 1) as f64 && seen.len() < 3 {
            s.sample(&mut values);
            seen.push((values[force], values[share]));
        }
    });
    let by_hand = [
        ([4602.20, 3601.72, 2601.24], 4001.91, [0.75, 0.5, 0.25]),
        ([8107.62, 11225.94, 14344.25], 12473.26, [0.25, 0.5, 0.75]),
    ];
    assert_eq!(actions.len(), 2, "{actions:?}");
    for ((_, seen), (expected, payload, shares)) in actions.iter().zip(by_hand) {
        for ((seen, carried), (expected, s)) in seen.iter().zip(expected.iter().zip(shares)) {
            assert!((seen - expected).abs() < 0.01 * payload, "{seen} N against {expected} N: {actions:?}");
            assert!((carried - s).abs() < 2.0 * sim.dt / 0.3, "payload {carried} against {s}: {actions:?}");
        }
    }
}

/// The energy the scissor lift's load brings and takes while it is taken over and given back (effects.gripper_time)
/// is booked every step, in the budget's payload row: the cycle's budget closes to 0.1 % of the supply (6e-8 measured;
/// 54 % unaccounted with the share's energy booked only when the gripper is done).
#[test]
fn the_scissor_lifts_budget_closes_while_the_load_is_taken_over() {
    let budget =
        analyse_cycle(&mut Sim::new(scissor_file(), &scissor_file().config()).unwrap()).unwrap().budget.unwrap();
    assert!(budget.unaccounted().abs() < 1e-3 * budget.supply, "{} J of {} J", budget.unaccounted(), budget.supply);
}

/// The scissor lift passes the standard suite (round trip, static hold, determinism, energy without losses, the loss
/// budget with them), rigid and elastic, with and without the payload. The loss-free configs leave gravity out: held
/// by a constant torque the lift is unstable at every height, as it needs less torque the higher it stands (the
/// gravity's stiffness -g m_g h'' is negative, h'' < 0); at mid height (s = 0.5 m) that is 2746 N * 4.05e-5 m/rad2 =
/// 0.111 N m/rad against the 0.094 kg m2 the screw sees (mostly the rotor, 20^2 * 2.1e-4), growing at
/// sqrt(0.111 / 0.094) = 1.09 per second, e^11 over the suite's 10 s: out of its range. The drive's position loop holds
/// it; the default config, with gravity, takes the suite's short runs.
#[test]
fn the_scissor_lift_file_passes_the_standard_suite() {
    use std::sync::Mutex;
    static LOSSLESS: Mutex<Vec<Config>> = Mutex::new(Vec::new());
    fn lossless() -> Vec<Config> {
        LOSSLESS.lock().unwrap().clone()
    }
    let shipped = scissor_file();
    let mut configs = Vec::new();
    for (elastic, payload) in [(false, true), (false, false), (true, true), (true, false)] {
        let mut cfg = shipped.config();
        for effect in sim_netlist::scissor::LOSSY_EFFECTS {
            cfg.set_text(&format!("effects.{effect} = false")).unwrap();
        }
        cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
        cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
        cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
        cfg.set_text("effects.gravity = false").unwrap();
        configs.push(cfg);
    }
    *LOSSLESS.lock().unwrap() = configs;
    sim_core::testkit::run_standard_suite(&MachineEntry { suite_configs: lossless, ..*shipped });
}

/// The scissor lift's moving feedforward is the inverse of its dynamics, the arms' turning and sideways motion included:
/// rigid and loss-free at h = 1 m rising at 0.2 m/s, the torque it gives for 1.5 m/s^2 makes the derivatives accelerate
/// the platform at 1.5 m/s^2.
#[test]
fn the_scissor_lifts_moving_feedforward_reaches_its_acceleration() {
    let mut cfg = scissor_file().config();
    for effect in sim_netlist::scissor::LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("effects.joint_elasticity = false").unwrap();
    let machine = (scissor_file().build)(&cfg).unwrap();
    let (pos, vel, acc) = ([1.0], [0.2], [1.5]);
    let (mut state, mut held) = (Vec::new(), [0.0]);
    machine.equilibrium(&pos, &mut state, &mut held);
    machine.set_tool_velocity(&mut state, &vel);
    let mut torque = [0.0];
    machine.feedforward_torque_moving(&pos, &vel, &acc, &mut torque);
    let mut rate = vec![0.0; state.len()];
    machine.derivatives(&state, &torque, &mut rate);
    let speed = |h: f64| {
        let (mut p, mut v) = ([0.0], [0.0]);
        machine.tool_state(&state.iter().zip(&rate).map(|(x, r)| x + h * r).collect::<Vec<_>>(), &mut p, &mut v);
        v[0]
    };
    let reached = (speed(1e-6) - speed(-1e-6)) / 2e-6;
    assert!((reached - acc[0]).abs() < 1e-6 * acc[0], "{reached} m/s^2 against {}", acc[0]);
}

/// An obstacle pushed into by the tool of a linkage, delta or scissor file (`Machine::set_tool_force`): a slab
/// `side` the tool (-1 below, +1 above along z) with its face `gap` m from the nearest part at the start, and a move
/// `travel` m along z, past the face. Returns the contact force and depth at the end of a 1.5 s run, and the crash
/// row with the energy not accounted for and the supply of the same move planned and analysed.
fn push_into_slab(
    entry: &'static MachineEntry,
    changes: &[&str],
    side: f64,
    gap: f64,
    travel: f64,
) -> (f64, f64, f64, f64, f64) {
    use sim_components::path::Piece;
    let slab = |centre: f64| {
        let mut cfg = entry.config();
        cfg.set_text(&format!(
            "obstacles = [{{ name = \"slab\", centre_m = [0.0, 0.0, {centre}], size_m = [4.0, 4.0, 1.0] }}]"
        ))
        .unwrap();
        cfg.set_text("effects.crash = true").unwrap();
        changes.iter().for_each(|c| cfg.set_text(c).unwrap());
        cfg
    };
    // Where the parts are at the start, from a slab far off, then the slab moved to `gap` from them.
    let far = side * 2.0;
    let mut probe = Sim::new(entry, &slab(far)).unwrap();
    probe.step();
    let cfg = slab(far - side * (probe.clearance - gap));
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let (mut pos, mut vel) = (vec![0.0; sim.machine.axes().len()], vec![0.0; sim.machine.axes().len()]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    let z = pos.len() - 1;
    pos[z] += side * travel;
    sim.command(Command::MoveTo(pos.clone())).unwrap();
    sim.run(1.5, |_| {});
    let (force, depth) = (sim.contact_force, -sim.clearance);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let points = sim.plan_path(&[Piece::Line(pos)], false).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    let budget = load.budget.unwrap();
    let crash = budget.rows.iter().find(|r| r.id == "crash").unwrap().energy;
    (force, depth, crash, budget.unaccounted(), budget.supply)
}

/// The planar delta file on its compliant base (effects.base_compliance, two-way): the push on the plate reaches the base
/// once, through the tool's shift (`base::Based`), not also through the machine's outside force
/// (`FrameMomentum::external`), where it pushed the base a second time. The plate lowered onto a slab 0.02 m under it as
/// in `push_into_slab`: at rest the base stands F / k_z back along z (k_z = 1.9e7 N/m), within 5 %.
#[test]
fn on_its_compliant_base_the_planar_delta_file_holds_the_push_once() {
    on_its_compliant_base_the_push_is_held_once(file(), -1.0, 1.9e7);
}

/// The scissor lift's file on its compliant base, two-way (its frame momentum: platform, arms, screw and rotor, the
/// first moment and gravity): the platform raised into a ceiling 0.02 m over it, the base stands F / k_z back along z
/// (k_z = 1.5e7 N/m), within 5 %; and the budget of the move closes as shipped, to 1e-6 of the supply. On the swaying
/// base the platform's speed crosses zero at the 27 kN hold again and again, and with it the gearbox's switch between
/// driving and driven back, which within 0.5 W the integration did not resolve (1.9e-4 off); with the base steps cut
/// finer where it is near zero power at that torque (`Machine::substeps_wanted`), it is 5.3e-8.
#[test]
fn on_its_compliant_base_the_scissor_file_holds_the_push_once() {
    on_its_compliant_base_the_push_is_held_once(scissor_file(), 1.0, 1.5e7);
    let changes = ["effects.base_compliance = true", "effects.base_reaction = true"];
    let (force, depth, crash, rest, supply) = push_into_slab(scissor_file(), &changes, 1.0, 0.02, 0.04);
    println!("{force} N, {depth} m in, crash {crash} J, {rest} J of {supply} J");
    assert!((depth - force / 1e7).abs() < 0.05 * depth, "depth {depth} m against F / k");
    assert!(crash > 0.0 && rest.abs() < 1e-6 * supply, "{rest} J of {supply} J");
}

/// The scissor lift's frame momentum is that of its dynamics: its first moment moves at its linear momentum
/// (`testkit::frame_momentum_moves_its_first_moment`) and its weight sits at the first moment
/// (`testkit::weight_is_at_the_first_moment`), rigid and elastic, with the payload.
#[test]
fn the_scissor_files_frame_momentum_is_its_dynamics() {
    for elastic in ["effects.joint_elasticity = true", "effects.joint_elasticity = false"] {
        let mut cfg = scissor_file().config();
        cfg.set_text(elastic).unwrap();
        let machine = (scissor_file().build)(&cfg).unwrap();
        sim_core::testkit::frame_momentum_moves_its_first_moment(machine.as_ref());
        sim_core::testkit::weight_is_at_the_first_moment(machine.as_ref());
    }
}

/// An obstacle's push on the tool of `entry` on its compliant base (two-way): the tool moved 0.04 m to `side` along z
/// into a slab 0.02 m from its parts; at rest the base (its directions x, y, z) stands F / k_z back along z.
fn on_its_compliant_base_the_push_is_held_once(entry: &'static MachineEntry, side: f64, k_z: f64) {
    let changes = ["effects.base_compliance = true", "effects.base_reaction = true"];
    let slab = |centre: f64| {
        let mut cfg = entry.config();
        cfg.set_text(&format!(
            "obstacles = [{{ name = \"slab\", centre_m = [0.0, 0.0, {centre}], size_m = [4.0, 4.0, 1.0] }}]"
        ))
        .unwrap();
        cfg.set_text("effects.crash = true").unwrap();
        changes.iter().for_each(|c| cfg.set_text(c).unwrap());
        cfg
    };
    let far = side * 2.0;
    let mut probe = Sim::new(entry, &slab(far)).unwrap();
    probe.step();
    let mut sim = Sim::new(entry, &slab(far - side * (probe.clearance - 0.02))).unwrap();
    let (mut pos, mut vel) = (vec![0.0; sim.machine.axes().len()], vec![0.0; sim.machine.axes().len()]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    let z = pos.len() - 1;
    pos[z] += side * 0.04;
    sim.command(Command::MoveTo(pos)).unwrap();
    sim.run(1.5, |_| {});
    // The base's directions x, y, z: deflections, then rates, end the state.
    let (force, base) = (sim.contact_force, sim.state[sim.state.len() - 4]);
    println!("{}: {force} N, base along z {base} m against F / k_z {} m", entry.id, force / k_z);
    assert!(force > 100.0, "{force} N");
    assert!((base.abs() - force / k_z).abs() < 0.05 * force / k_z, "base {base} m, F / k_z {}", force / k_z);
}

/// The linkage, delta and scissor files take an obstacle's push at their tool (`set_tool_force`): its generalised
/// forces through their kinematics' Jacobian, J^T F on the arms (P^T F on the elbows beyond the tubes where the D3's
/// arms bend; h' F on the scissor's arm angle), and their power is F times the tool's speed, which the crash row takes.
/// So the tool stands in the obstacle by the contact spring's give alone, F / k (k = 1e7 N/m, within 5 %), where pushed
/// at the motors the arms and gearboxes gave way on top of it. The push's power goes into the motion exactly: at the
/// start pose moving at 0.05 m/s along each axis, a push changes the rate of the machine's energy (`energy`'s gradient
/// times the change of the state's rates) by F . v_tool, to 1e-6 (central differences of the energy). The budget of the
/// move into the obstacle closes with the crash row as the same move without a contact does (to that move's rest, or
/// 1e-6 of the supply where that is less): planar delta 1.9e-7 of the supply, 9.1e-6 without a contact; D3 1.2e-6,
/// 3.5e-5 without. The scissor lift's screw holds 28 kN against the ceiling, where its gearbox's efficiency changes
/// between driving and driven back within 0.5 W (`Gearbox::loss_factor`), a few mm/s of the platform's speed at that
/// force: 4 substeps of 15.6 us did not follow it, and the move's rest was 2.3e-4 of the supply (1.2e-4 with 8,
/// 6.9e-6 with 16, 4.2e-8 with 32 and 64; 4.6e-8 with 4 and effects.gearbox_efficiency off): the integration's. The
/// steps are now cut finer where a gear is near zero power at a torque that makes its switch stiffer than the sub-step
/// resolves (`Machine::substeps_wanted`), and the shipped file closes to 4.2e-8, its hold force the 64-substep run's to
/// 1e-6. Planar delta and D3: the plate lowered 0.04 m onto a slab 0.02 m under its lowest part; the scissor lift's
/// platform raised 0.04 m into a ceiling 0.02 m over it.
#[test]
fn the_linkage_delta_and_scissor_files_are_pushed_at_their_tool() {
    // Per file the least share of the supply its budget is held to, beside the move's own rest without a contact.
    for (entry, side, floor) in [(file(), -1.0, 1e-6), (spatial_file(), -1.0, 1e-6), (scissor_file(), 1.0, 1e-6)] {
        let id = entry.id;
        let (force, depth, crash, rest, supply) = push_into_slab(entry, &[], side, 0.02, 0.04);
        let (_, _, _, free_rest, free_supply) = push_into_slab(entry, &[], side, 0.5, 0.04);
        println!(
            "{id}: {force} N, {depth} m in, F / k {} m; crash {crash} J, {rest} J of {supply} J ({free_rest} J of \
             {free_supply} J without the contact)",
            force / 1e7
        );
        assert!(force > 10.0, "{id}: {force} N");
        assert!((depth - force / 1e7).abs() < 0.05 * depth, "{id}: depth {depth} m against F / k");
        let tolerance = (free_rest / free_supply).abs().max(floor);
        assert!(crash > 0.0 && rest.abs() < tolerance * supply, "{id}: {rest} J of {supply} J");

        // The power identity as shipped, rigid without the gearbox loss (whose factor follows the load the push puts on
        // it), and on the D3 with its arms bending (the push on the elbows' angles and
        // moves beyond the tubes).
        let mut models = vec![vec![], vec!["effects.joint_elasticity = false", "effects.gearbox_efficiency = false"]];
        if entry.id == spatial_file().id {
            models.push(vec!["effects.link_elasticity = true"]);
        }
        for changes in models {
            let mut cfg = entry.config();
            changes.iter().for_each(|c| cfg.set_text(c).unwrap());
            let Sim { mut machine, state, .. } = Sim::new(entry, &cfg).unwrap();
            let (n, len) = (machine.axes().len(), machine.state_len());
            let push: Vec<f64> = (0..n).map(|i| 50.0 * (1.0 + i as f64)).collect();
            let mut s = state[..len].to_vec();
            machine.set_tool_velocity(&mut s, &vec![0.05; n]);
            let torque = vec![0.0; machine.motors().len()];
            let (mut pushed, mut free) = (vec![0.0; len], vec![0.0; len]);
            assert!(machine.set_tool_force(&push), "{id}");
            machine.derivatives(&s, &torque, &mut pushed);
            machine.set_tool_force(&vec![0.0; n]);
            machine.derivatives(&s, &torque, &mut free);
            let rate: f64 = (0..len)
                .map(|i| {
                    let h = 1e-6 * s[i].abs().max(1.0);
                    let (mut up, mut down) = (s.clone(), s.clone());
                    (up[i], down[i]) = (s[i] + h, s[i] - h);
                    (machine.energy(&up) - machine.energy(&down)) / (2.0 * h) * (pushed[i] - free[i])
                })
                .sum();
            let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
            machine.tool_state(&s, &mut pos, &mut vel);
            let power: f64 = push.iter().zip(&vel).map(|(f, v)| f * v).sum();
            println!("{id} {changes:?}: {rate} W against F . v = {power} W");
            assert!(
                power.abs() > 1e-3 && (rate - power).abs() < 1e-6 * power.abs().max(1.0),
                "{id} {changes:?}: {rate} W, not {power} W"
            );
        }
    }
}
