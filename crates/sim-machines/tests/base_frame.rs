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
        let rotary = |a: &str| text.contains(&format!("\n[axis.{a}]"));
        let forces: String = ["a", "c"].iter().filter(|a| rotary(a)).map(|a| format!("force_{a}_n = 0.0\n")).collect();
        // Behind the header's line, which may end in a comment.
        let at = text.find("\n[process]").and_then(|h| Some(h + 1 + text[h + 1..].find('\n')? + 1));
        let text = at.map_or(text.clone(), |at| format!("{}{forces}{}", &text[..at], &text[at..]));
        sim_netlist::from_text(&text, true, "base-frame", &known, sim_machines::build_arm).unwrap()
    };
    let files = files.iter().map(|f| (named(f), load(f)));
    sim_machines::MACHINES.iter().map(|m| (m.id.to_string(), *m)).chain(files).collect()
}

/// The machine with a process force of 7 N along each axis that can have one, at work, and a pose off the middle.
fn at_work(entry: &MachineEntry) -> (Box<dyn Machine>, Vec<f64>) {
    let mut cfg = sim_core::testkit::by_hand(entry.config());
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
        "planar-motor" => [0.0, 0.0, 0.03985], // the tool is the mover's underside: 9.85 mm of mover, half the 60 mm box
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
                    let servo = ["servo-pneumatic-axis.toml", "hydraulic-axis.toml"].contains(&name.as_str());
                    let sense = if servo && i == 2 { -1.0 } else { 1.0 };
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

/// The tool in the picture goes with the parts of a base that gives way, as much larger as they are drawn: a base that
/// shifts by 1 mm and turns by 1 mrad moves it by e (1 mm + theta x (p - P)), as the parts beside it, on a machine that
/// fills in its tool itself (it stayed) and on one that leaves it to its tool pose (it moved, but not as much larger).
#[test]
fn the_drawn_tool_rides_on_the_base() {
    for id in ["palletiser", "arm-on-track", "linear-motor-axis", "delta-h4", "t-gantry", "single-axis", "delta-d3"] {
        let entry = sim_machines::find(id).unwrap();
        let mut cfg = entry.config();
        let edits =
            ["effects.base_compliance = true", "base.stiffness_x_n_m = 5e5", "base.tilt_stiffness_y_nm_rad = 2e5"];
        edits.iter().for_each(|e| cfg.set_text(e).unwrap());
        let m = (entry.build)(&cfg).unwrap();
        let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
        m.equilibrium(&mid_pose(m.as_ref()), &mut state, &mut torque);
        let own = (entry.build)(&entry.config()).unwrap().state_len();
        let draw = |state: &[f64]| {
            let mut scene = Scene { exaggeration: 20.0, ..Default::default() };
            m.scene(state, &mut scene);
            scene
        };
        let still = draw(&state);
        // Every place of the base by 1e-3, its speeds not.
        let springs = (state.len() - own) / 2;
        state[own..own + springs].iter_mut().for_each(|x| *x += 1e-3);
        let moved = draw(&state);
        let (from, to) = (still.tool.unwrap(), moved.tool.unwrap());
        // The move of any point is a shift and a turn, linear in the place: fitted on the parts, read at the tool.
        let shift = |p: V3, k: usize| -> f64 {
            let rows: Vec<([f64; 4], f64)> = still
                .parts
                .iter()
                .zip(&moved.parts)
                .map(|(a, b)| ([1.0, a.pos[0], a.pos[1], a.pos[2]], b.pos[k] - a.pos[k]))
                .collect();
            let mut normal = [[0.0; 5]; 4];
            for (row, value) in &rows {
                for i in 0..4 {
                    (0..4).for_each(|j| normal[i][j] += row[i] * row[j]);
                    normal[i][4] += row[i] * value;
                }
            }
            for i in 0..4 {
                normal[i][i] += 1e-12;
                for j in (0..4).filter(|&j| j != i) {
                    let by = normal[j][i] / normal[i][i];
                    (0..5).for_each(|c| normal[j][c] -= by * normal[i][c]);
                }
            }
            let fit = |i: usize| normal[i][4] / normal[i][i];
            fit(0) + (0..3).map(|c| fit(c + 1) * p[c]).sum::<f64>()
        };
        let want: V3 = std::array::from_fn(|k| shift(from, k));
        let size = want.iter().fold(0.0f64, |a, w| a.max(w.abs()));
        assert!(size > 0.01, "{id}: the parts moved by {want:?}");
        let near = (0..3).all(|k| (to[k] - from[k] - want[k]).abs() < 1e-6);
        assert!(near, "{id}: the tool {from:?} to {to:?}, the parts there by {want:?}");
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

/// What a base that turns puts on a machine's speeds where the machine says it itself (`Machine::speed_momenta`) is what
/// its momentum has, by Lagrange's equations of T(v, nu) = 1/2 v M v + nu . A v + 1/2 nu . M_L nu with nu held:
/// nu . dA_j/dt - d/dq_j (nu . A v + 1/2 nu . M_L nu), by central differences of +-1 us, to 1e-6 of the largest (their
/// rounding, 1e-16 / 1e-6 of a momentum in motion, and their h^2).
#[test]
fn a_machine_says_what_a_turning_base_puts_on_its_speeds() {
    let mut said = Vec::new();
    for (id, entry) in subjects() {
        let m = (entry.build)(&entry.config()).unwrap();
        let m = m.as_ref();
        let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
        m.equilibrium(&mid_pose(m), &mut state, &mut torque);
        if m.frame_momentum(&state).is_none() {
            continue;
        }
        let (speeds, _) = sim_components::base::speeds_of(m, &state, &torque);
        let rates_at = |s: &[f64]| {
            let mut out = vec![0.0; s.len()];
            m.derivatives(s, &torque, &mut out);
            out
        };
        // The places each speed moves, per unit of it.
        let rest = rates_at(&state);
        let ways: Vec<Vec<f64>> = speeds
            .iter()
            .map(|&j| {
                let mut s = state.clone();
                s[j] += 1e-3;
                let out = rates_at(&s);
                (0..s.len()).map(|i| if speeds.contains(&i) { 0.0 } else { (out[i] - rest[i]) / 1e-3 }).collect()
            })
            .collect();
        for (i, x) in state.iter_mut().enumerate() {
            *x += if speeds.contains(&i) { 0.5 * (1.0 + i as f64).cos() } else { 1e-3 * (1.0 + i as f64).sin() };
        }
        let nu = [0.3, -0.2, 0.1, 0.5, 0.4, -0.7];
        let mut got = vec![0.0; speeds.len()];
        if !m.speed_momenta(&state, &speeds, Some(&nu), &mut vec![[0.0; 6]; speeds.len()], &mut got) {
            continue;
        }
        said.push(id.clone());
        let dot = |a: &[f64; 3], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
        // nu . A v + 1/2 nu . M_L nu: 1/2 (m V^2 + 2 V . (W x S) + W . J W) with the first moment S and the inertia J.
        let carried = |s: &[f64], whole: f64| {
            let f = m.frame_momentum(s).unwrap();
            let (v, w) = ([nu[0], nu[1], nu[2]], [nu[3], nu[4], nu[5]]);
            let ws = cross(w, f.first_moment);
            let jw: f64 = (0..3).map(|i| w[i] * dot(&f.inertia[i], &w)).sum();
            dot(&f.linear, &v) + dot(&f.angular, &w) + whole * (0.5 * f.mass * dot(&v, &v) + dot(&ws, &v) + 0.5 * jw)
        };
        let moved = |by: &[f64], h: f64| state.iter().zip(by).map(|(s, r)| s + h * r).collect::<Vec<f64>>();
        let h = 1e-6;
        let along: Vec<f64> =
            (0..state.len()).map(|i| speeds.iter().zip(&ways).map(|(&j, w)| state[j] * w[i]).sum()).collect();
        let want: Vec<f64> = (0..speeds.len())
            .map(|k| {
                let momentum = |h: f64| {
                    let mut s = moved(&along, h);
                    speeds.iter().for_each(|&j| s[j] = 0.0);
                    s[speeds[k]] = 1.0;
                    carried(&s, 0.0)
                };
                let place = |h: f64| carried(&moved(&ways[k], h), 1.0);
                (momentum(h) - momentum(-h) - place(h) + place(-h)) / (2.0 * h)
            })
            .collect();
        let size = want.iter().fold(0.0f64, |a, w| a.max(w.abs()));
        assert!(size > 0.0, "{id}");
        // A platform's turn in space is no coordinate's rate, which Lagrange's equations take: its three speeds are left
        // to the test of the body itself (`rigid::Carried`).
        let turn = if id == "cable-spatial" { 3..6 } else { 0..0 };
        let near = |k: usize| turn.contains(&k) || (got[k] - want[k]).abs() <= 1e-6 * size;
        assert!((0..want.len()).all(near), "{id}: {got:?}, by the momentum {want:?}");
    }
    assert!(
        ["scara", "dual-scara", "urdf-arm", "palletiser", "arm-on-track"].iter().all(|id| said.iter().any(|s| s == id)),
        "{said:?}"
    );
}

/// What a machine says at once of its speeds, its mass matrix and the momentum of each (`Machine::speed_mass`,
/// `Machine::speed_momenta`), is what its energy and its momentum have: for every machine and file, with each of its
/// effects switched the other way, off the middle of its range and in motion. By polarisation, exact for a kinetic
/// energy quadratic in the speeds: M_kl = E(k and l) - E(k) - E(l) + E(none), to what the energies are rounded to.
#[test]
fn a_machine_says_the_mass_matrix_its_energy_has() {
    let mut silent = Vec::new();
    for (id, entry) in subjects() {
        let cfg = entry.config();
        let effects = cfg.get("effects").ok().and_then(|e| e.as_table()).into_iter().flat_map(|t| t.iter());
        let switched = effects.filter_map(|(k, on)| on.as_bool().map(|on| format!("effects.{k} = {}", !on)));
        for edit in std::iter::once(String::new()).chain(switched) {
            let mut cfg = entry.config();
            if edit.contains("base_") || (!edit.is_empty() && cfg.set_text(&edit).is_err()) {
                continue;
            }
            let Ok(m) = (entry.build)(&cfg) else { continue };
            let m = m.as_ref();
            let (mut state, mut torque) = (Vec::new(), vec![0.0; m.motors().len()]);
            m.equilibrium(&mid_pose(m), &mut state, &mut torque);
            if m.frame_momentum(&state).is_none() {
                continue;
            }
            let (speeds, _) = sim_components::base::speeds_of(m, &state, &torque);
            for (i, x) in state.iter_mut().enumerate() {
                *x += 1e-3 * (1.0 + i as f64).sin();
            }
            let n = speeds.len();
            assert!(n > 0, "{id} {edit}");
            let still: Vec<f64> =
                state.iter().enumerate().map(|(i, x)| if speeds.contains(&i) { 0.0 } else { *x }).collect();
            let at = |on: &[usize], v: f64| {
                let mut s = still.clone();
                on.iter().for_each(|&k| s[speeds[k]] = v);
                s
            };
            let mut mass = vec![0.0; n * n];
            if m.speed_mass(&state, &speeds, &mut mass) {
                let none = m.energy(&still);
                let own: Vec<f64> = (0..n).map(|k| m.energy(&at(&[k], 1.0)) - none).collect();
                for (k, l) in (0..n).flat_map(|k| (0..=k).map(move |l| (k, l))) {
                    // (A belt off its teeth has a term in its pulley's speed itself, which cancels.)
                    let want = if k == l {
                        own[k] + m.energy(&at(&[k], -1.0)) - none
                    } else {
                        m.energy(&at(&[k, l], 1.0)) - none - own[k] - own[l]
                    };
                    let rounding = 1e-9 * (own[k] * own[l]).sqrt() + 1e-14 * none.abs();
                    let got = [mass[k * n + l], mass[l * n + k]];
                    assert!(
                        got.iter().all(|got| (got - want).abs() <= rounding),
                        "{id} {edit}: states {} and {}: {got:?}, by the energy {want}",
                        speeds[k],
                        speeds[l]
                    );
                }
            } else if edit.is_empty() {
                silent.push(id.clone());
            }
            for turns in [false, true] {
                let mut momenta = vec![[0.0; 6]; n];
                let nu = turns.then_some([0.0; 6]);
                if !m.speed_momenta(&state, &speeds, nu.as_ref(), &mut momenta, &mut vec![0.0; n]) {
                    continue;
                }
                let told = if turns { 6 } else { 3 };
                for (k, got) in momenta.iter().enumerate() {
                    // (Less what a mode that is switched off has of its perturbed rate.)
                    let [f, none] = [at(&[k], 1.0), still.clone()].map(|s| {
                        let f = m.frame_momentum(&s).unwrap();
                        f.linear.into_iter().chain(f.angular).collect::<Vec<f64>>()
                    });
                    let want: Vec<f64> = f.iter().zip(&none).map(|(a, b)| a - b).take(told).collect();
                    let size = want.iter().fold(0.0f64, |a, w| a.max(w.abs()));
                    assert!(
                        got.iter().zip(&want).all(|(a, b)| (a - b).abs() <= 1e-9 * size),
                        "{id} {edit}, turning {turns}: state {}: {got:?}, by the momentum {want:?}",
                        speeds[k]
                    );
                }
            }
        }
    }
    // Few speeds or an energy that costs next to nothing: the base asks that. (A cylinder's machine stands on its base
    // without the cylinder, which has no base under itself.)
    let others = [
        "overhead-crane",
        "hydraulic-axis.toml",
        "pneumatic-axis.toml",
        "scissor-lift.toml",
        "servo-pneumatic-axis.toml",
    ];
    assert_eq!(silent, others);
}
