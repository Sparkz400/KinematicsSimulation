//! The machine and its cycle for other programs (`sim_components::export`): what the files hold against hand calculation,
//! and read back by the simulator's own readers.

use sim_components::path::Piece;
use sim_components::program::{Reading, Run, read_with};
use sim_components::rigid::Chain;
use sim_components::sim::with_path;
use sim_components::{Sim, export};
use sim_core::Config;
use sim_machines::{find, translations};

fn file(machine: &str, cfg: &Config, name: &str) -> Result<Vec<u8>, String> {
    let entry = find(machine).unwrap();
    export::file(name, entry, cfg, &translations("en", entry)).unwrap().map_err(|e| e.key().to_string())
}

fn text(machine: &str, cfg: &Config, name: &str) -> String {
    String::from_utf8(file(machine, cfg, name).unwrap()).unwrap()
}

fn set(machine: &str, values: &[&str]) -> Config {
    let mut cfg = find(machine).unwrap().config();
    values.iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The numbers of attribute `name` in the first element after `from` that has it.
fn attr(text: &str, from: &str, name: &str) -> Vec<f64> {
    let rest = &text[text.find(from).unwrap_or_else(|| panic!("no {from}"))..];
    let value = rest.split(&format!(" {name}=\"")).nth(1).unwrap().split('"').next().unwrap();
    value.split(' ').map(|v| v.parse().unwrap()).collect()
}

fn near(a: f64, b: f64, share: f64) {
    assert!((a - b).abs() <= share * b.abs().max(1e-9), "{a} is not {b}");
}

/// r = 0.02 m, i = 5, J_pulley = 1e-4 kg m2 (two per belt side), J_rotor = 3e-5 kg m2, no idlers and a belt
/// without weight (a real one's whole mass runs along with either axis):
/// per joint 2 J_pulley / r^2 = 0.5 kg and from two rotors 2 J_rotor (i / r)^2 = 2 * 3e-5 * 250^2 = 3.75 kg: 4.25 kg.
/// The motor's angle is 250 x + 250 z rad, the other's 250 x - 250 z.
#[test]
fn a_gantrys_mujoco_model_is_its_hand_calculation() {
    let cfg = set(
        "t-gantry",
        &[
            "geometry.pulley_radius_m = 0.02",
            "gearbox.ratio = 5.0",
            "pulley.inertia_kgm2 = 1e-4",
            "motor.rotor_inertia_kgm2 = 3e-5",
            "gearbox.inertia_at_input_kgm2 = 0.0",
            "belt.mass_kg_m = 1e-9",
            "effects.idlers = false",
            "mass.carriage_kg = 4.0",
            "mass.payload_kg = 2.0",
        ],
    );
    let model = text("t-gantry", &cfg, "a.xml");
    near(attr(&model, "<joint name=\"x\"", "armature")[0], 4.25, 1e-7);
    near(attr(&model, "<joint name=\"z\"", "armature")[0], 4.25, 1e-7);
    near(attr(&model, "<body name=\"carriage\"", "mass")[0], 4.0, 1e-12);
    near(attr(&model, "<body name=\"carried-payload\"", "mass")[0], 2.0, 1e-12);
    near(attr(&model, "<fixed name=\"b\"", "coef")[0], 250.0, 1e-9);
    near(attr(&model, "<joint joint=\"z\" coef=\"-", "coef")[0], -250.0, 1e-9);
    near(attr(&model, "<option", "gravity")[2], -9.80665, 1e-9);
}

/// The machine files whose axes stand on each other, as bodies on slides (refused before): what the file's bodies, joint
/// inertias and motors ask for at an acceleration is what the machine's own motors give. Half the difference of the
/// torques at +a and -a, from rest and with lossless gears, is M a alone. The portal's Y carriage rides on its bridge
/// and carries the Z slide.
#[test]
fn a_machine_file_of_stacked_axes_is_written_as_its_bodies() {
    let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    for name in ["xyz-portal", "gripper-portal", "screw-portal", "rack-gantry", "h-bot", "t-gantry", "induction-lift"] {
        let entry = sim_machines::load_file(&folder.join(format!("{name}.toml"))).unwrap();
        let mut cfg = entry.config();
        cfg.set_text("effects.gearbox_efficiency = false").unwrap();
        let mut machine = (entry.build)(&cfg).unwrap();
        machine.set_payload_attached(true);
        let model = machine.rigid_model().unwrap();
        let (n, axes) = (machine.axes().len(), machine.axes().to_vec());
        let on = |mut k: usize| {
            let mut path = vec![k];
            while let Some(up) = model.bodies[k].parent {
                path.push(up);
                k = up;
            }
            path
        };
        let armatures = model.armatures().unwrap();
        let middle: Vec<f64> = axes.iter().map(|a| 0.5 * (a.min + a.max)).collect();
        let torques = |acc: &[f64]| {
            let mut out = vec![0.0; model.motors.len()];
            machine.feedforward_torque_moving(&middle, &vec![0.0; n], acc, &mut out);
            out
        };
        for j in 0..n {
            let mut acc = vec![0.0; n];
            acc[j] = 1.0;
            let up = torques(&acc);
            acc[j] = -1.0;
            let down = torques(&acc);
            for (k, body) in model.bodies.iter().enumerate() {
                let Some(joint) = body.axis_joint() else { continue };
                let force: f64 = model
                    .motors
                    .iter()
                    .zip(up.iter().zip(&down))
                    .map(|(m, (u, d))| {
                        let per: f64 = m.per.iter().filter(|(b, _)| *b == k).map(|(_, per)| per).sum();
                        per * 0.5 * (u - d)
                    })
                    .sum();
                let other = model.bodies.iter().position(|b| b.axis_joint().is_some_and(|a| a.machine_axis == Some(j)));
                let other = other.unwrap();
                let along: f64 =
                    (0..3).map(|i| joint.axis[i] * model.bodies[other].axis_joint().unwrap().axis[i]).sum();
                let both = (0..model.bodies.len()).filter(|b| on(*b).contains(&k) && on(*b).contains(&other));
                let mass = along * both.map(|b| model.bodies[b].mass).sum::<f64>()
                    + if k == other { armatures[k] } else { 0.0 };
                assert!((force - mass).abs() < 1e-6 * mass.abs().max(1.0), "{name} {k} {j}: {force} N, {mass} kg");
            }
        }
        if name == "xyz-portal" {
            let parents: Vec<_> = model.bodies.iter().map(|b| (b.name.as_str(), b.parent)).collect();
            let chain =
                [("carriage-x", None), ("carriage-y", Some(0)), ("carriage-z", Some(1)), ("carried-payload", Some(2))];
            assert_eq!(parents, chain);
        }
    }
}

/// The URDF of an arm read by `Chain::from_urdf`: the torques at rest are the machine's own seen through the gears, and the
/// limits are the axes'.
#[test]
fn an_arms_urdf_reads_back_as_the_same_arm() {
    let entry = find("urdf-arm").unwrap();
    let cfg = entry.config();
    let urdf = text("urdf-arm", &cfg, "arm.urdf");
    let chain = Chain::from_urdf(&urdf).unwrap();
    let mut machine = (entry.build)(&cfg).unwrap();
    machine.set_payload_attached(false);
    let model = machine.rigid_model().unwrap();
    let q = [0.3, -0.5, 0.7, 0.4, -0.6, 0.2];
    let angles: Vec<f64> = model.motors.iter().zip(&q).map(|(m, q)| m.per[0].1 * q).collect();
    let mut torque = vec![0.0; q.len()];
    machine.rigid_motor_torque(&angles, &[0.0; 6], &[0.0; 6], &mut torque);
    let mut largest = 0.0f64;
    for k in 0..q.len() {
        let at = |d: f64| {
            let mut q = q;
            q[k] += d;
            chain.potential(&q, model.gravity, None)
        };
        let (h, joint) = (1e-4, torque[k] * model.motors[k].per[0].1);
        largest = largest.max(joint.abs());
        // (The difference quotient is good to h^2 of the torque; the file's twelve digits are finer.)
        assert!((((at(h) - at(-h)) / (2.0 * h)) - joint).abs() < 1e-5, "joint {k}: {joint} N m");
        let (low, high) =
            (attr(&urdf, &format!("<joint name=\"{}\"", machine.axes()[k].id), "lower"), machine.axes()[k].max);
        near(low[0], machine.axes()[k].min, 1e-9);
        near(attr(&urdf, &format!("<joint name=\"{}\"", machine.axes()[k].id), "upper")[0], high, 1e-9);
    }
    assert!(largest > 1.0, "the arm has weight: {largest}");
}

/// A chain that closes on itself is closed in the file or refused with the reason; the URDF, a tree, refuses the delta.
#[test]
fn a_closed_chain_is_closed_or_refused() {
    let cfg = |m: &str| find(m).unwrap().config();
    let delta = text("delta-d3", &cfg("delta-d3"), "a.xml");
    // Three arms, each with its pair of rods as one body: the platform keeps level, so a pair moves as one.
    assert_eq!(delta.matches("<connect ").count(), 3);
    assert_eq!(delta.matches("type=\"hinge\"").count(), 3);
    assert_eq!(file("delta-d3", &cfg("delta-d3"), "a.urdf"), Err("error-export-tree".into()));
    assert_eq!(file("delta-d3", &cfg("delta-d3"), "a.zip"), Err("error-export-tree".into()));
    for machine in ["hexapod", "tripod", "delta-d2", "cable-spatial", "slider-crank"] {
        for name in ["a.xml", "a.urdf", "a.zip", "a.yaml"] {
            assert_eq!(file(machine, &cfg(machine), name), Err("error-export-no-bodies".into()), "{machine} {name}");
        }
    }
    assert_eq!(file("palletiser", &cfg("palletiser"), "a.xml"), Err("error-export-coupled".into()));
}

/// The runs of a program as today's reader has them, from the machine's start pose.
fn runs(machine: &str, cfg: &Config, name: &str, program: &str) -> Vec<Run> {
    let sim = Sim::new(find(machine).unwrap(), cfg).unwrap();
    read_with(name, program, sim.machine.axes(), &cfg.f64s("start.pose").unwrap(), &Reading::default()).unwrap()
}

fn ends(runs: &[Run]) -> Vec<Vec<f64>> {
    let end = |p: &Piece| match p {
        Piece::Line(to) | Piece::Arc { to, .. } | Piece::Spline(to) => to.clone(),
    };
    runs.iter().flat_map(|r| &r.pieces).map(end).collect()
}

/// The cycle's targets and dwells come back from all three languages, every point within the files' tenth of a micrometre.
#[test]
fn a_cycle_as_a_robot_program_reads_back_with_its_points_and_waits() {
    let cfg = find("delta-d3").unwrap().config();
    let segments = cfg.array("cycle.segment").unwrap();
    let mut wanted = vec![cfg.f64s("start.pose").unwrap()];
    let number = |v: &toml::Value| v.as_float().unwrap_or_else(|| v.as_integer().unwrap() as f64);
    wanted.extend(segments.iter().map(|s| s["target"].as_array().unwrap().iter().map(number).collect::<Vec<_>>()));
    wanted.dedup();
    for name in ["a.src", "a.mod", "a.nc"] {
        let program = text("delta-d3", &cfg, name);
        let runs = runs("delta-d3", &cfg, name, &program);
        let mut found = ends(&runs);
        found.dedup();
        // (The way to the start pose, which the machine stands on already.)
        if found.len() + 1 == wanted.len() {
            found.insert(0, wanted[0].clone());
        }
        assert_eq!(found.len(), wanted.len(), "{name}\n{program}");
        for (a, b) in found.iter().zip(&wanted) {
            assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-7), "{name}: {a:?} {b:?}");
        }
        let grips = ["$OUT[1] = ", "SetDO doGripper", "\nM1"].iter().map(|w| program.matches(w).count()).max();
        assert_eq!(grips, Some(3), "{name}: as it stands, open, close\n{program}");
        assert!(program.contains("low speed"), "{name}");
    }
}

/// The gantry comes down on its part with the gripper open, takes it at 50 mm and lets it go at 50 mm on the other side: the
/// simulation starts holding the part, a real gripper must not.
#[test]
fn a_program_comes_down_on_its_part_with_an_open_gripper() {
    let program = text("t-gantry", &find("t-gantry").unwrap().config(), "a.nc");
    let place =
        |line: &str| line.split_whitespace().filter(|w| w.starts_with(['X', 'Z'])).collect::<Vec<_>>().join(" ");
    let mut at = String::new();
    let mut grips = Vec::new();
    for line in program.lines() {
        match line {
            "M10" | "M11" => grips.push((line, at.clone())),
            _ if line.starts_with("G1 ") => at = place(line),
            _ => (),
        }
    }
    let wanted = [("M11", "X100 Z350"), ("M10", "X100 Z50"), ("M11", "X900 Z50")];
    assert_eq!(grips, wanted.map(|(m, at)| (m, at.to_string())), "{program}");
}

/// A path with feeds, rounded corners, an arc and a dwell: exported and read back it is the same path and takes the same time,
/// from G-code within 0.02 s of 3.0 s.
#[test]
fn a_path_as_a_robot_program_reads_back_in_the_same_time() {
    let path = "G21 G90 G94\nG61\nG1 X0 Y0 Z-800 F12000\nG64 P2\nG1 X100 F18000\nG1 Y80\nG1 X20 Y80\nG61\n\
                G3 X-60 Y0 I0 J-80 F9000\nG4 P0.25\nG1 Z-780 F6000\nM2\n";
    let entry = find("delta-d3").unwrap();
    let cfg = with_path(&entry.config(), "a.nc", path, false).unwrap();
    let time = |name: &str, program: &str| {
        let cfg = with_path(&entry.config(), name, program, false).unwrap();
        let points = Sim::new(entry, &cfg).unwrap().plan_configured_path().unwrap().unwrap();
        points.last().unwrap().0
    };
    let wanted = ends(&runs("delta-d3", &cfg, "a.nc", path));
    let whole = time("a.nc", path);
    for name in ["b.src", "b.mod", "b.nc"] {
        let program = text("delta-d3", &cfg, name);
        let back = runs("delta-d3", &cfg, name, &program);
        // (The first move goes to the start pose.)
        let found = ends(&back);
        let found = &found[found.len() - wanted.len()..];
        for (a, b) in found.iter().zip(&wanted) {
            assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-7), "{name}: {a:?} {b:?}\n{program}");
        }
        // The plan starts 35 um beside the start pose, where the arms sag to: the way back takes 14 ms. A KRL or RAPID
        // program's rounding is not read (the config's tolerance stands, as `program::notes` says): here it stops instead.
        let off = time(name, &program) - whole;
        let late = if name == "b.nc" { 0.02 } else { 0.1 };
        assert!((0.0..late).contains(&off), "{name}: {off} s of {whole} s\n{program}");
    }
}

/// What a language cannot say is refused, with the reason.
#[test]
fn a_robot_program_is_refused_where_it_does_not_fit() {
    let cfg = |m: &str| find(m).unwrap().config();
    let refused = |m: &str, cfg: &Config, name: &str| file(m, cfg, name).unwrap_err();
    // Two axes, and an arm in joint space, are no tool in space; G-code has no letter for a rotation vector.
    assert_eq!(refused("t-gantry", &cfg("t-gantry"), "a.src"), "error-export-robot-axes");
    assert_eq!(refused("scara", &cfg("scara"), "a.mod"), "error-export-robot-axes");
    assert_eq!(refused("hexapod", &cfg("hexapod"), "a.nc"), "error-export-gcode-axes");
}

/// A program's numbers keep their zeros: 0.1 m/s is F6000 and v100.
#[test]
fn the_way_to_the_start_is_slow_but_not_a_thousandth_of_it() {
    let cfg = find("delta-d3").unwrap().config();
    assert!(text("delta-d3", &cfg, "a.nc").contains(" F6000\n"));
    assert!(text("delta-d3", &cfg, "a.mod").contains(", v100, fine"));
}

/// The trajectory is the whole pass: from the start pose to the last target, at rest at both ends, and its speeds are the
/// slopes of its positions.
#[test]
fn the_trajectory_is_one_whole_pass() {
    let cfg = find("t-gantry").unwrap().config();
    let yaml = text("t-gantry", &cfg, "a.yaml");
    let rows = |key: &str| -> Vec<Vec<f64>> {
        let row = |l: &str| l.split(['[', ']']).nth(1).unwrap().split(", ").map(|v| v.parse().unwrap()).collect();
        yaml.lines().filter(|l| l.contains(key)).map(row).collect()
    };
    let (positions, velocities) = (rows("positions: "), rows("velocities: "));
    let times: Vec<f64> = yaml
        .lines()
        .filter_map(|l| l.split("{sec: ").nth(1)?.trim_end_matches('}').split_once(", nanosec: "))
        .map(|(s, n)| s.parse::<f64>().unwrap() + 1e-9 * n.parse::<f64>().unwrap())
        .collect();
    assert!(positions.len() == times.len() && times.len() == velocities.len() && times.len() > 50, "{}", times.len());
    let segments = cfg.array("cycle.segment").unwrap();
    let last = segments.last().unwrap()["target"].as_array().unwrap();
    for (a, b) in positions.last().unwrap().iter().zip(last) {
        near(*a, b.as_float().unwrap(), 1e-6);
    }
    assert!(velocities[0].iter().chain(velocities.last().unwrap()).all(|v| *v == 0.0));
    // The trapezoid of the speeds is the way but for h^3 / 12 times the jerk: 1e-6 / 12 * 100 m/s3 = 8 um.
    for k in 1..times.len() {
        for i in 0..2 {
            let way = 0.5 * (velocities[k][i] + velocities[k - 1][i]) * (times[k] - times[k - 1]);
            assert!((positions[k][i] - positions[k - 1][i] - way).abs() < 2e-5, "point {k}: {way}");
        }
    }
}
