//! One frame per machine for what a compliant base needs of it (`FrameMomentum`, `Machine::base_shift`,
//! `Machine::tool_place`): over the whole registry and every file of `machines/`, the tool, the masses and the outside
//! force stand in the same coordinates. No energy or momentum balance can tell: those hold in any frame.
use sim_core::{BASE_AXES, FrameMomentum, Machine, MachineEntry, Scene, Shape, testkit::mid_pose};
use std::path::Path;

type V3 = [f64; 3];

fn subjects() -> Vec<(String, &'static MachineEntry)> {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let mut files: Vec<_> = std::fs::read_dir(folder).unwrap().map(|f| f.unwrap().path()).collect();
    files.retain(|f| f.extension().is_some_and(|e| e == "toml"));
    files.sort();
    let named = |f: &std::path::PathBuf| f.file_name().unwrap().to_string_lossy().to_string();
    // The files with rotary axes ship without a process force on them, which effects.process_force asks for.
    let known: Vec<sim_core::Config> = sim_machines::MACHINES.iter().map(|m| m.config()).collect();
    let load = |f: &std::path::PathBuf| {
        let text = std::fs::read_to_string(f).unwrap().replace("\r\n", "\n");
        let rotary = |a: &str| text.contains(&format!("\n[axis.{a}]\n"));
        let forces: String = ["a", "c"].iter().filter(|a| rotary(a)).map(|a| format!("force_{a}_n = 0.0\n")).collect();
        let text = text.replace("\n[process]\n", &format!("\n[process]\n{forces}"));
        sim_netlist::from_text(&text, true, "base-frame", &known, sim_machines::build_arm).unwrap()
    };
    let files = files.iter().map(|f| (named(f), load(f)));
    sim_machines::MACHINES.iter().map(|m| (m.id.to_string(), *m)).chain(files).collect()
}

/// The machine with a process force of 7 N along each axis that can have one, at work, and a pose off the middle.
fn at_work(entry: &MachineEntry) -> (Box<dyn Machine>, Vec<f64>) {
    let mut cfg = entry.config();
    for axis in (entry.build)(&cfg).unwrap().axes() {
        let key = format!("process.force_{}_n", axis.id);
        if cfg.f64(&key).is_ok() {
            cfg.set_text(&format!("{key} = 7.0")).unwrap();
            cfg.set_text("effects.process_force = true").unwrap();
        }
    }
    let mut m = (entry.build)(&cfg).unwrap();
    m.set_dwelling(true);
    let middle = mid_pose(m.as_ref());
    let start = cfg.f64s("start.pose").unwrap_or_else(|_| middle.clone());
    let pose = middle.iter().zip(start).map(|(a, b)| 0.7 * a + 0.3 * b).collect();
    (m, pose)
}

/// The momentum at rest at `pose`, and with `vel` on the tool axes.
fn still(m: &dyn Machine, pose: &[f64], vel: Option<&[f64]>) -> (FrameMomentum, Vec<f64>) {
    let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
    m.equilibrium(pose, &mut state, &mut torque);
    if let Some(vel) = vel {
        m.set_tool_velocity(&mut state, vel);
    }
    (m.frame_momentum(&state).unwrap(), state)
}

fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn off(pose: &[f64], i: usize, by: f64) -> Vec<f64> {
    pose.iter().enumerate().map(|(k, x)| if k == i { x + by } else { *x }).collect()
}

/// Where the payload's own centre of mass is off the tool: as its config says, along the tool.
fn payload_off_the_tool(name: &str) -> V3 {
    match name {
        "palletiser" => [0.0, 0.0, -0.2], // the box hangs in the gripper, link.payload_com_m under the flange
        "tripod" => [0.05, 0.0, 0.1],     // the workpiece stands on the platform, geometry.payload_centre_m
        "hexapod-rotary" => [0.0, 0.0, 0.3], // the same
        "t-gantry" | "t-gantry.toml" => [0.0, 0.0, 0.4], // held in the Z axis, whose centre is 0.7 - 0.3 m over the tip
        _ => [0.0; 3],
    }
}

/// For a tilt theta = 1 mrad about each axis through a pivot, `base_shift` moves the tool's x, y and z by theta x (r -
/// pivot), r where the machine puts an outside force at the tool, and in every machine where it puts what the tool
/// carries (its first moment's change over the payload's mass, less where the payload's own centre is off the tool): to
/// 1e-6 m of r. The T-gantry had r at the tip and the force 0.4 m under it, the flying saw its saw 0.35 m over the tool.
/// A machine whose table carries the workpiece takes both along: no shift, and a force between them is none from outside.
#[test]
fn a_tilt_moves_the_tool_where_the_forces_and_masses_have_it() {
    let (theta, pivot) = (1e-3, [0.3, -0.2, 0.5]);
    let (mut by_force, mut by_mass, mut wrong) = (0, 0, Vec::new());
    for (name, entry) in subjects() {
        let (mut m, pose) = at_work(entry);
        let ids = BASE_AXES[0].map(|id| m.axes().iter().position(|a| a.id == id));
        if ids.iter().all(Option::is_none) {
            continue;
        }
        let shift = |m: &dyn Machine, k: usize| {
            let (mut turn, mut out) = ([0.0; 6], vec![0.0; pose.len()]);
            turn[3 + k] = theta;
            m.base_shift(&pose, pivot, &turn, &mut out);
            out
        };
        let f = still(m.as_ref(), &pose, None).0;
        if name == "five-axis-table.toml" {
            assert!((0..3).all(|k| shift(m.as_ref(), k).iter().all(|v| *v == 0.0)) && f.external == [0.0; 3]);
            // The tip in the machine, not the pose on the turned table: drawn 0.06 m up and 0.03 m in front of its place.
            let (place, drawn) = (m.tool_place(&pose), m.scene_point(&pose).unwrap());
            let off: V3 = std::array::from_fn(|k| drawn[k] - place[k]);
            assert!((0..3).all(|k| (off[k] - [0.0, -0.03, 0.06][k]).abs() < 1e-12), "{place:?} {drawn:?}");
            continue;
        }
        let mut check = |m: &dyn Machine, r: V3, what: &str| {
            for k in 0..3 {
                let turn: V3 = std::array::from_fn(|i| if i == k { theta } else { 0.0 });
                let want = cross(turn, std::array::from_fn(|i| r[i] - pivot[i]));
                let got = shift(m, k);
                for (i, id) in ids.iter().enumerate() {
                    let Some(at) = id else { continue };
                    // The servo cylinder's stroke, a tool axis, counts down.
                    let sense = if name == "servo-pneumatic-axis.toml" && i == 2 { -1.0 } else { 1.0 };
                    if (sense * got[*at] - want[i]).abs() >= 1e-6 * theta {
                        wrong.push(format!("{name}: {what} at {r:?}, about {k}: {got:?}"));
                    }
                }
            }
        };
        if f.external != [0.0; 3] {
            check(m.as_ref(), f.external_at, "the outside force");
            by_force += 1;
        }
        m.set_payload_share(0.0);
        let empty = still(m.as_ref(), &pose, None).0;
        m.set_payload_share(1.0);
        let full = still(m.as_ref(), &pose, None).0;
        let (carried, own) = (full.mass - empty.mass, payload_off_the_tool(&name));
        // The pneumatic axis's payload hangs on a cylinder that is no tool axis and stands 0.4 mm out at rest; on a rotary
        // head it is in the head's body, whose centre is not the tip.
        let elsewhere = ["pneumatic-axis.toml", "five-axis.toml", "portal-c.toml"];
        if carried > 1e-9 && !elsewhere.contains(&&name[..]) {
            let r = |k: usize| (full.first_moment[k] - empty.first_moment[k]) / carried - own[k];
            check(m.as_ref(), std::array::from_fn(r), "the payload");
            by_mass += 1;
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
    assert!(by_force >= 12 && by_mass >= 20, "only {by_force} by a force, {by_mass} by the payload");
}

/// The first moment moves with each tool axis as the mass that axis moves: over +-1 mm of the axis at rest its change per
/// metre (or radian) is the momentum at that axis's unit speed, to 1 g per kg of what moves.
#[test]
fn the_first_moment_moves_with_each_axis_as_its_mass() {
    let mut wrong = Vec::new();
    for (name, entry) in subjects() {
        let (m, pose) = at_work(entry);
        let m = m.as_ref();
        for (i, axis) in m.axes().iter().enumerate() {
            let h = 1e-3;
            let at = |by: f64| still(m, &off(&pose, i, by), None).0;
            let (before, after, now) = (at(-h), at(h), at(0.0));
            let mut unit = vec![0.0; pose.len()];
            unit[i] = 1e-3;
            let moving = still(m, &pose, Some(&unit)).0.linear.map(|p| p / 1e-3);
            for k in 0..3 {
                let moved = (after.first_moment[k] - before.first_moment[k]) / (2.0 * h);
                if (moved - moving[k]).abs() >= 1e-3 * now.mass.max(1.0) {
                    let p = moving[k];
                    wrong.push(format!(
                        "{name} {}: {k}: the first moment moves by {moved} kg, {p} N s at 1 m/s",
                        axis.id
                    ));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Seen in the picture the centre of mass of what moves lies among the drawn parts that move: the frame laid into the
/// scene as a base's sway is drawn (the tool at `scene_point`), within the box round every part that some axis moves, 50
/// mm wider: masses stand on their guides' lines, and a carriage is drawn beside its guide, half its own depth off.
#[test]
fn the_centre_of_mass_is_among_the_drawn_moving_parts() {
    let (mut seen, mut wrong) = (0, Vec::new());
    for (name, entry) in subjects() {
        let (m, pose) = at_work(entry);
        let m = m.as_ref();
        let draw = |pose: &[f64]| {
            let mut scene = Scene::default();
            m.scene(&still(m, pose, None).1, &mut scene);
            scene.parts
        };
        let f = still(m, &pose, None).0;
        // Rolls and turntables turn in place, no mass of theirs moves (the winder's dancer stands still too).
        let Some(tool) = m.scene_point(&pose).filter(|_| f.mass > 0.0) else { continue };
        let mut shown = [[0.0; 3]; 3];
        for (k, column) in shown.iter_mut().enumerate() {
            let (mut unit, mut by) = ([0.0; 6], vec![0.0; pose.len()]);
            unit[k] = 1e-4;
            m.base_shift(&pose, [0.0; 3], &unit, &mut by);
            let to = m.scene_point(&pose.iter().zip(&by).map(|(p, d)| p + d).collect::<Vec<_>>()).unwrap();
            *column = std::array::from_fn(|i| ((to[i] - tool[i]) / 1e-4 * 1e6).round() / 1e6);
        }
        let axes = sim_components::base::whole_frame(shown);
        // Joints for tool axes: the frame is the scene's.
        let place = if m.axes().iter().any(|a| BASE_AXES[0].contains(&a.id)) { m.tool_place(&pose) } else { tool };
        let com: V3 = std::array::from_fn(|i| {
            tool[i] + (0..3).map(|k| axes[k][i] * (f.first_moment[k] / f.mass - place[k])).sum::<f64>()
        });
        let parts = draw(&pose);
        let mut bounds = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
        for i in 0..pose.len() {
            let (a, b) = (draw(&off(&pose, i, -1e-3)), draw(&off(&pose, i, 1e-3)));
            for (part, (a, b)) in parts.iter().zip(a.iter().zip(&b)).filter(|(p, _)| !p.visual) {
                if (0..3).all(|k| (a.pos[k] - b.pos[k]).abs() < 1e-9) {
                    continue;
                }
                let half = part.half_extent();
                let mut ends = vec![part.pos];
                if let Shape::Segment { to, .. } = &part.shape {
                    ends.push(*to);
                }
                for (end, k) in ends.iter().flat_map(|e| (0..3).map(move |k| (e, k))) {
                    bounds[0][k] = bounds[0][k].min(end[k] - half[k]);
                    bounds[1][k] = bounds[1][k].max(end[k] + half[k]);
                }
            }
        }
        seen += 1;
        if !(0..3).all(|k| com[k] > bounds[0][k] - 0.05 && com[k] < bounds[1][k] + 0.05) {
            wrong.push(format!("{name}: the centre of mass is drawn at {com:.3?}, the moving parts in {bounds:.3?}"));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
    assert!(seen >= 35, "only {seen} machines");
}

/// A machine alone on a base with one compliant direction, its state at rest at `pose`, and where in it the base's
/// deflection is (the state that signal `base.<name>` shows).
fn on_a_base(entry: &MachineEntry, name: &str, stiffness: &str, pose: &[f64]) -> (Box<dyn Machine>, Vec<f64>, usize) {
    let mut cfg = entry.config();
    cfg.set_text("effects.base_compliance = true").unwrap();
    for axis in ["x", "y", "z"] {
        cfg.set_text(&format!("base.stiffness_{axis}_n_m = 0.0")).unwrap();
        cfg.set_text(&format!("base.tilt_stiffness_{axis}_nm_rad = 0.0")).unwrap();
    }
    cfg.set_text(&format!("base.{stiffness} = 1.0e6")).unwrap();
    let m = (entry.build)(&cfg).unwrap();
    let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
    m.equilibrium(pose, &mut state, &mut torque);
    let shown = m.signal_infos().iter().position(|s| s.id == format!("base.{name}")).unwrap();
    let base = |s: &[f64]| {
        let mut out = Vec::new();
        m.signals(s, &torque, &mut out);
        out[shown]
    };
    let rest = base(&state);
    let bumped =
        |i: usize| state.iter().enumerate().map(|(k, x)| if k == i { x + 1e-3 } else { *x }).collect::<Vec<_>>();
    let at = (0..state.len()).find(|&i| (base(&bumped(i)) - rest - 1e-3).abs() < 1e-12).unwrap();
    (m, state, at)
}

/// The picture of a tilting base turns about its pivot (the origin of the tool pose's frame), every part by theta x (p - P).
/// The T-gantry's file: P is 0.7 m under where the scene has the carriage at 0, (0, -0.03, 0.06) (it turned about
/// that place itself). The wafer handler about z: P on the column's axis, whatever the arm's reach (it was off by that).
#[test]
fn the_picture_tilts_about_the_pivot() {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/t-gantry.toml");
    let gantry = sim_machines::load_file(&folder).unwrap();
    let wafer = sim_machines::find("wafer-handler").unwrap();
    for (entry, axis, pose, p) in
        [(gantry, 1, vec![0.4, 0.2], [0.0, -0.03, 0.06 - 0.7]), (wafer, 2, vec![0.4, 0.7, 0.1], [0.0; 3])]
    {
        let id = ["x", "y", "z"][axis];
        let (m, state, at) = on_a_base(entry, &format!("r{id}"), &format!("tilt_stiffness_{id}_nm_rad"), &pose);
        let draw = |by: f64| {
            let mut s = state.clone();
            s[at] += by;
            let mut scene = Scene::default();
            m.scene(&s, &mut scene);
            scene
        };
        let (still, tilted) = (draw(0.0), draw(1e-3));
        let theta: V3 = std::array::from_fn(|k| if k == axis { 1e-3 * still.exaggeration } else { 0.0 });
        assert!(still.parts.len() > 10);
        for (a, b) in still.parts.iter().zip(&tilted.parts) {
            let want = cross(theta, std::array::from_fn(|k| a.pos[k] - p[k]));
            assert!(
                (0..3).all(|k| (b.pos[k] - a.pos[k] - want[k]).abs() < 1e-7),
                "{} {}: {:?} to {:?}, by hand by {want:?}",
                entry.id,
                a.id,
                a.pos,
                b.pos
            );
        }
    }
}

/// A cylinder on a machine on a base, by hand. The pneumatic axis at x = 0.38 m tilting about y through the pose's
/// origin: per radian the tool goes down by 0.38 m, along the cylinder's stroke down that much, and along x by its
/// height 0 (0.06, with the scene's place of the tool taken for the frame's). The servo cylinder's stroke is a tool
/// axis counted down: the base 1 mm up has it 1 mm back, and a tilt about y through (0, 0, 0.5) moves the tool, 0.04 m out, along x by -0.54 m per rad.
#[test]
fn a_cylinder_rides_on_the_base_at_the_tool() {
    let file = |name: &str| {
        sim_machines::load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name)).unwrap()
    };
    let (m, state, _) = on_a_base(file("pneumatic-axis.toml"), "ry", "tilt_stiffness_y_nm_rad", &[0.38]);
    let slope = |dir: V3| m.base_ride(&state, &[0.0], dir).unwrap().0[0];
    let (down, along) = (slope([0.0, 0.0, -1.0]), slope([1.0, 0.0, 0.0]));
    assert!((down - 0.38).abs() < 1e-9 && along.abs() < 1e-9, "{down} {along}");

    let (m, mut state, at) = on_a_base(file("servo-pneumatic-axis.toml"), "z", "stiffness_z_n_m", &[0.38, 0.04]);
    let tool = |s: &[f64]| {
        let (mut pos, mut vel) = ([0.0; 2], [0.0; 2]);
        m.tool_state(s, &mut pos, &mut vel);
        pos
    };
    let before = tool(&state);
    state[at] += 1e-3;
    let after = tool(&state);
    assert!(
        (after[0] - before[0]).abs() < 1e-12 && (after[1] - before[1] + 1e-3).abs() < 1e-12,
        "{before:?} {after:?}"
    );
    let mut out = [0.0; 2];
    m.base_shift(&[0.38, 0.04], [0.0, 0.0, 0.5], &[0.0, 0.0, 0.0, 0.0, 1e-3, 0.0], &mut out);
    assert!((out[0] + 0.54e-3).abs() < 1e-12 && (out[1] - 0.38e-3).abs() < 1e-12, "{out:?}");
}
