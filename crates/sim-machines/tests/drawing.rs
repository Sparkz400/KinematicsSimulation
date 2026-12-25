//! What the 3D view draws of every machine and machine file, over its cycle: nothing floats, what is bolted together stays
//! together, a belt runs as fast as its pulleys' faces, and every part whose warmth is shown is there.

use sim_components::{Command, Sim};
use sim_core::draw::{add, cross, dot, norm, scale, sub};
use sim_core::{MachineEntry, Part, Scene, Shape};
use std::path::Path;

type V3 = [f64; 3];

/// Every machine and every file of `machines/`.
fn subjects() -> Vec<&'static MachineEntry> {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let mut files: Vec<_> = std::fs::read_dir(folder).unwrap().map(|f| f.unwrap().path()).collect();
    files.retain(|f| f.extension().is_some_and(|e| e == "toml"));
    files.sort();
    let files = files.iter().map(|f| sim_machines::load_file(f).unwrap_or_else(|e| panic!("{e}")));
    sim_machines::MACHINES.iter().copied().chain(files).collect()
}

fn scene(sim: &mut Sim) -> Scene {
    let mut scene = Scene::default();
    sim.scene(&mut scene);
    scene
}

/// `check` on every subject, a thread each; what they find wrong, all of it.
fn over_all(check: impl Fn(&'static MachineEntry) -> Vec<String> + Sync) {
    let wrong: Vec<String> = std::thread::scope(|scope| {
        let check = &check;
        let work: Vec<_> = subjects().into_iter().map(|e| (e.id, scope.spawn(move || check(e)))).collect();
        let found = |(id, work): (&str, std::thread::ScopedJoinHandle<Vec<String>>)| {
            work.join().unwrap().into_iter().map(|w| format!("{id}: {w}")).collect::<Vec<_>>()
        };
        work.into_iter().flat_map(found).collect()
    });
    assert!(wrong.is_empty(), "{} wrong:\n{}", wrong.len(), wrong.join("\n"));
}

/// The nearest point of a part's solid to `p`.
fn nearest(part: &Part, p: V3) -> V3 {
    let within = |v: f64, half: f64| v.clamp(-half, half);
    let place = |axes: [V3; 3], middle: V3, own: &dyn Fn(V3) -> V3| {
        let d = sub(p, middle);
        let q = own(axes.map(|a| dot(a, d)));
        (0..3).fold(middle, |at, i| add(at, scale(axes[i], q[i])))
    };
    let round = |radius: f64, length: f64| {
        move |v: V3| {
            let far = (v[0].hypot(v[2]) / radius).max(1.0);
            [v[0] / far, within(v[1], length / 2.0), v[2] / far]
        }
    };
    match &part.shape {
        Shape::Box { size } => {
            place(part.axes(), part.pos, &|v| std::array::from_fn(|i| within(v[i], size[i].abs() / 2.0)))
        }
        Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => {
            place(part.axes(), part.pos, &round(*radius, *length))
        }
        Shape::Segment { to, width } => {
            let ([along, across, through], length) = part.strip(*to);
            let middle = scale(add(part.pos, *to), 0.5);
            if part.is_round() {
                place([across, along, through], middle, &round(width / 2.0, length))
            } else {
                let half = [length / 2.0, width / 2.0, part.thickness(*width) / 2.0];
                place([along, across, through], middle, &|v| std::array::from_fn(|i| within(v[i], half[i])))
            }
        }
        Shape::Prism { outline, length } => place(part.axes(), part.pos, &|v| {
            let (mut inside, mut best) = (false, (f64::INFINITY, [0.0; 2]));
            for (i, a) in outline.iter().enumerate() {
                let b = outline[(i + 1) % outline.len()];
                if (a[1] > v[2]) != (b[1] > v[2]) && v[0] < a[0] + (v[2] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                    inside = !inside;
                }
                let d = [b[0] - a[0], b[1] - a[1]];
                let t = ((v[0] - a[0]) * d[0] + (v[2] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18);
                let q = [a[0] + t.clamp(0.0, 1.0) * d[0], a[1] + t.clamp(0.0, 1.0) * d[1]];
                let far = (q[0] - v[0]).hypot(q[1] - v[2]);
                if far < best.0 {
                    best = (far, q);
                }
            }
            let [x, z] = if inside { [v[0], v[2]] } else { best.1 };
            [x, within(v[1], length / 2.0), z]
        }),
    }
}

/// A part's middle and how far it reaches from there.
fn ball(part: &Part) -> (V3, f64) {
    match &part.shape {
        Shape::Box { size } => (part.pos, norm(*size) / 2.0),
        Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => {
            (part.pos, radius.hypot(length / 2.0))
        }
        Shape::Segment { to, width } => (scale(add(part.pos, *to), 0.5), norm(sub(*to, part.pos)) / 2.0 + width),
        Shape::Prism { outline, length } => {
            (part.pos, outline.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max).hypot(length / 2.0))
        }
    }
}

/// The gap between two parts, by going to and fro between their nearest points; at most a little too large. Infinite where
/// it is over `most` for certain.
fn gap(a: &Part, b: &Part, most: f64) -> f64 {
    let ((ca, ra), (cb, rb)) = (ball(a), ball(b));
    if norm(sub(ca, cb)) - ra - rb > most {
        return f64::INFINITY;
    }
    let ends = |p: &Part| match &p.shape {
        Shape::Segment { to, .. } => vec![p.pos, *to],
        _ => vec![ball(p).0],
    };
    let from = ends(a).into_iter().chain(ends(b));
    from.map(|mut p| {
        let mut d = f64::INFINITY;
        for _ in 0..200 {
            let q = nearest(b, p);
            p = nearest(a, q);
            let now = norm(sub(p, q));
            if now < GAP || d - now < 1e-9 {
                return now;
            }
            d = now;
        }
        d
    })
    .fold(f64::INFINITY, f64::min)
}

/// Two parts closer than this are taken to touch, m.
const GAP: f64 = 0.004;

/// The parts of `scene` that hang together with none of its others but few, group by group; the largest is the machine.
fn afloat(scene: &Scene) -> Vec<Vec<usize>> {
    let parts = &scene.parts;
    let mut group: Vec<usize> = (0..parts.len()).collect();
    fn root(group: &[usize], mut i: usize) -> usize {
        while group[i] != i {
            i = group[i];
        }
        i
    }
    for i in 0..parts.len() {
        for j in 0..i {
            let (a, b) = (root(&group, i), root(&group, j));
            if a != b && gap(&parts[i], &parts[j], GAP) < GAP {
                group[a] = b;
            }
        }
    }
    let mut found = std::collections::BTreeMap::<usize, Vec<usize>>::new();
    (0..parts.len()).for_each(|i| found.entry(root(&group, i)).or_default().push(i));
    let mut found: Vec<_> = found.into_values().collect();
    found.sort_by_key(|g| std::cmp::Reverse(g.len()));
    found.split_off(1)
}

/// Every part touches another, and all of them together hang on one structure, at rest and in three places of the cycle.
#[test]
fn nothing_floats() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        let mut wrong = Vec::new();
        for at in [0.0, 0.3, 0.8, 1.7] {
            if at > 0.0 && sim.time() == 0.0 {
                sim.command(Command::StartCycle).unwrap();
            }
            sim.run(at - sim.time(), |_| {});
            let scene = scene(&mut sim);
            for group in afloat(&scene) {
                let ids: Vec<&str> = group.iter().map(|&i| scene.parts[i].id).collect();
                let others = (0..scene.parts.len()).filter(|i| !group.contains(i));
                let pairs = others.flat_map(|j| group.iter().map(move |&i| (i, j)));
                let far = pairs.map(|(i, j)| (gap(&scene.parts[i], &scene.parts[j], 0.2), i, j));
                let (far, i, j) = far.min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
                let [i, j] = [i, j].map(|i| scene.parts[i].id);
                wrong.push(format!("at {at} s {i} is {:.1} mm off {j}: {ids:?} float", 1e3 * far));
            }
        }
        wrong
    });
}

/// Every number of the drawing is one, each part's attitude is a turn and nothing else, and the parts whose warmth is shown
/// (`ThermalPart::scene_part`) are there.
#[test]
fn every_part_is_a_solid_in_a_place() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(Command::StartCycle).unwrap();
        let mut wrong = Vec::new();
        for _ in 0..5 {
            sim.run(0.3, |_| {});
            let scene = scene(&mut sim);
            for (i, part) in scene.parts.iter().enumerate() {
                let [x, y, z] = part.axes();
                let right = norm(sub(cross(x, y), z)) < 1e-9 && (norm(x) - 1.0).abs() < 1e-9 && dot(x, y).abs() < 1e-9;
                if !right || !part.pos.iter().all(|v| v.is_finite()) || !ball(part).1.is_finite() {
                    wrong.push(format!("part {i} {}: {part:?}", part.id));
                }
            }
            for warm in sim.machine.thermal_parts() {
                if scene.parts.iter().filter(|p| p.id == warm.scene_part).count() <= warm.scene_index {
                    wrong.push(format!("no {} number {} for {}", warm.scene_part, warm.scene_index, warm.id));
                }
            }
        }
        wrong
    });
}

/// A part's place and axes as another part has them.
fn seen_from(a: &Part, b: &Part) -> [V3; 4] {
    let own = |v: V3| a.axes().map(|x| dot(x, v));
    let [x, y, z] = b.axes();
    [own(sub(b.pos, a.pos)), own(x), own(y), own(z)]
}

/// What `draw::motor` and the machines bolt together keeps its place on one another over the cycle: a gearbox on its motor,
/// the hub at the motor's end (but for its turn), the payload on the part that carries it.
#[test]
fn what_is_bolted_together_stays_together() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        let first = scene(&mut sim);
        // The parts drawn right after a motor's housing are its own.
        let mut pairs: Vec<(usize, usize)> = Vec::new();
        for (i, part) in first.parts.iter().enumerate().filter(|(_, p)| p.id == "motor") {
            let own = first.parts[i + 1..].iter().take_while(|p| ["gearbox", "rotor-hub", "rotor-bar"].contains(&p.id));
            pairs.extend((1..=own.count()).map(|k| (i, i + k)));
            assert_eq!(part.angle, 0.0, "{}: a motor's housing does not spin", entry.id);
        }
        sim.command(Command::StartCycle).unwrap();
        let mut wrong = Vec::new();
        for _ in 0..12 {
            sim.run(0.15, |_| {});
            let now = scene(&mut sim);
            if now.parts.len() != first.parts.len() {
                continue;
            }
            for &(i, k) in &pairs {
                let (was, is) = (seen_from(&first.parts[i], &first.parts[k]), seen_from(&now.parts[i], &now.parts[k]));
                // A gear in an arm's joint turns with what it drives.
                let spins = first.parts[k].id.starts_with("rotor") || first.parts[k].angle != now.parts[k].angle;
                let same = |c: usize| norm(sub(was[c], is[c])) < 1e-6;
                if !same(0) || !same(2) || !(spins || same(1)) {
                    wrong.push(format!("at {:.2} s {} {k} moved on its motor", sim.time(), first.parts[k].id));
                }
            }
        }
        wrong
    });
}

/// Rolling: over a millisecond a tooth of the belt on a pulley goes as far as the pulley's face does, and the same way.
#[test]
fn a_belt_runs_as_fast_as_its_pulleys() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(Command::StartCycle).unwrap();
        let (mut wrong, mut met, mut fastest) = (Vec::new(), 0, 0f64);
        for _ in 0..12 {
            sim.run(0.2, |_| {});
            let before = scene(&mut sim);
            sim.run(1e-3, |_| {});
            let after = scene(&mut sim);
            let teeth = |s: &Scene| -> Vec<Part> { s.parts.iter().filter(|p| p.id == "belt-tooth").cloned().collect() };
            let (from, to) = (teeth(&before), teeth(&after));
            for (i, wheel) in before.parts.iter().enumerate().filter(|(_, p)| p.is(&["pulley", "idler"])) {
                let Shape::Cylinder { radius, length } = wheel.shape else { continue };
                let (Some(later), axis) = (after.parts.get(i).filter(|p| p.id == wheel.id), wheel.axes()[1]) else {
                    continue;
                };
                // The part turns from its x towards its z: right-handed about its -y.
                let spin = scale(axis, wheel.angle - later.angle);
                for tooth in &from {
                    let arm = sub(tooth.pos, wheel.pos);
                    let arm = sub(arm, scale(axis, dot(arm, axis)));
                    let along = tooth.axes()[0];
                    let tooth = &tooth.pos;
                    if (norm(arm) - radius).abs() > 1.5e-3 || dot(sub(*tooth, wheel.pos), axis).abs() > 0.5 * length {
                        continue;
                    }
                    let face = add(cross(spin, arm), sub(later.pos, wheel.pos));
                    let went = to
                        .iter()
                        .map(|t| sub(t.pos, *tooth))
                        .min_by(|a, b| norm(sub(*a, face)).total_cmp(&norm(sub(*b, face))));
                    let Some(went) = went else { continue };
                    (met, fastest) = (met + 1, fastest.max(norm(went)));
                    // A tooth on the drawn arc's chords, and the belt's own stretch.
                    if dot(sub(went, face), along).abs() > 5e-5 + 0.03 * norm(face) {
                        wrong.push(format!(
                            "at {:.2} s {} {i}: a tooth goes {went:.6?} on a face that goes {face:.6?}",
                            sim.time(),
                            wheel.id
                        ));
                    }
                }
            }
        }
        if !sim.machine.belt_sections().is_empty() && (met == 0 || fastest < 1e-5) {
            wrong.push(format!("{met} teeth on pulleys, {fastest} m at most: nothing seen to run"));
        }
        wrong.truncate(6);
        wrong
    });
}

/// The rods, links and arms end on what they are pinned to: each end lies within another part.
#[test]
fn rods_end_on_their_joints() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        let mut wrong = Vec::new();
        for at in [0.0, 0.4, 1.1] {
            if at > 0.0 && sim.time() == 0.0 {
                sim.command(Command::StartCycle).unwrap();
            }
            sim.run(at - sim.time(), |_| {});
            let scene = scene(&mut sim);
            for (i, part) in scene.parts.iter().enumerate() {
                let Shape::Segment { to, .. } = part.shape else { continue };
                if !part.is(&["rod", "lever", "forearm", "link", "arm", "cable", "rope", "hose", "chain", "web"]) {
                    continue;
                }
                for (end, name) in [(part.pos, "start"), (to, "end")] {
                    let others = scene.parts.iter().enumerate().filter(|(k, _)| *k != i);
                    let d = others.map(|(_, p)| norm(sub(nearest(p, end), end))).fold(f64::INFINITY, f64::min);
                    if d > 0.005 {
                        wrong.push(format!("at {at} s the {name} of {} {i} hangs {:.1} mm off", part.id, 1e3 * d));
                    }
                }
            }
        }
        wrong
    });
}

/// Newton on what the force arrows hold: over the cycle the arrows on the platform (hook, plate) add up to M (a + g) + s m
/// (b + g), M its mass and a the acceleration of where the drawn tool goes, m the payload's, b that of where it is drawn
/// and s the share of it that is held; the arrow of a grip is the payload's part alone. The accelerations are (p(t + h) -
/// 2 p(t) + p(t - h)) / h^2 of the drawn places, which is the mean of a over t - h .. t + h, weighed from nothing at its ends
/// to the most at t; the arrows are taken over the same time with the same weights. The masses are the best for all moments; no moment strays from them by over
/// 6 % of the largest force.
#[test]
fn the_arrows_on_the_tool_move_it_and_carry_it() {
    // What the arrows on the tool are named, and whether each has its opposite right after it.
    let of = |id: &str| match id {
        "delta-d2" | "delta-d3" | "delta-h4" | "delta-linear" | "hexapod" | "hexapod-rotary" | "tripod"
        | "parallel-scara" => Some(("force-rod", 2)),
        "cable-planar" | "cable-spatial" => Some(("force-cable", 2)),
        "overhead-crane" => Some(("force-rope", 2)),
        "urdf-arm" | "scara" | "palletiser" | "wafer-handler" => Some(("force-grip", 1)),
        _ => None,
    };
    let met = std::sync::atomic::AtomicUsize::new(0);
    over_all(|entry| {
        let Some((key, step)) = of(entry.id) else { return Vec::new() };
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(Command::StartCycle).unwrap();
        let (mut held, h) = (Vec::new(), 2e-3);
        for _ in 0..40 {
            sim.run(0.03, |_| {});
            const N: usize = 8;
            let mut seen: Vec<(Scene, f64)> = Vec::new();
            for k in 0..=2 * N {
                sim.run(if k == 0 { 0.0 } else { h / N as f64 }, |_| {});
                let mut row = Vec::new();
                sim.sample_base(&mut row);
                seen.push((scene(&mut sim), row[1]));
            }
            let [a, b, c] = [0, N, 2 * N].map(|k| &seen[k].0);
            let share = seen[N].1;
            let needs = |place: &dyn Fn(&Scene) -> Option<V3>| -> Option<V3> {
                let [p, q, r] = [place(a)?, place(b)?, place(c)?];
                Some(std::array::from_fn(|i| (p[i] - 2.0 * q[i] + r[i]) / (h * h) + if i == 2 { 9.81 } else { 0.0 }))
            };
            let mut force = [0.0; 3];
            for (k, (scene, _)) in seen.iter().enumerate() {
                let weight = (1.0 - k.abs_diff(N) as f64 / N as f64) / N as f64;
                let arrows = scene.arrows.iter().filter(|a| a.owner_key == key).step_by(step);
                force = arrows.fold(force, |sum, a| add(sum, scale(a.force, weight)));
            }
            let Some(own) = needs(&|s| s.tool) else { continue };
            let load = needs(&|s| s.parts.iter().find(|p| ["payload", "wafer"].contains(&p.id)).map(|p| p.pos));
            // Taken up or set down meanwhile.
            if load.is_none() && share > 0.0 {
                continue;
            }
            let load = load.unwrap_or_default();
            if norm(force) > 0.0 {
                held.push((sim.time(), force, scale(own, f64::from(step == 2)), scale(load, share)));
            }
        }
        // What holds in the level plane only leaves the weight to the joints.
        if held.iter().all(|(_, f, ..)| f[2] == 0.0) {
            held.iter_mut().for_each(|(_, _, a, b)| (a[2], b[2]) = (0.0, 0.0));
        }
        // The least squares' normal equations; two that move alike share the mass between them.
        let sum = |f: &dyn Fn(&(f64, V3, V3, V3)) -> f64| held.iter().map(f).sum::<f64>();
        let (aa, bb) = (sum(&|(_, _, a, _)| dot(*a, *a)), sum(&|(_, _, _, b)| dot(*b, *b)));
        let (ab, slight) = (sum(&|(_, _, a, b)| dot(*a, *b)), 1e-9 * (aa + bb));
        let (fa, fb) = (sum(&|(_, f, a, _)| dot(*f, *a)), sum(&|(_, f, _, b)| dot(*f, *b)));
        let det = (aa + slight) * (bb + slight) - ab * ab;
        let (own, load) = ((fa * (bb + slight) - fb * ab) / det, (fb * (aa + slight) - fa * ab) / det);
        let most = held.iter().map(|(_, f, ..)| norm(*f)).fold(0.0, f64::max);
        let moved = held.iter().map(|(_, _, a, b)| norm(*a).max(norm(*b))).fold(0.0, f64::max);
        println!("{}: {} moments, {own:.3} + {load:.3} kg, {moved:.2} m/s2 at most", entry.id, held.len());
        met.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let left = |(_, f, a, b): &(f64, V3, V3, V3)| sub(*f, add(scale(*a, own), scale(*b, load)));
        let far = held.iter().filter(|h| norm(left(h)) > 0.06 * most);
        let far = far.map(|h| format!("at {:.3} s {:.2?} N, {:.2?} N too much, held {:.2?}", h.0, h.1, left(h), h.3));
        let mut wrong: Vec<String> = far.collect();
        if held.len() < 5 || own < -0.1 || load < -0.1 || own + load <= 0.0 {
            wrong.push(format!("{} moments, {own} + {load} kg: nothing to see", held.len()));
        }
        wrong.truncate(5);
        wrong
    });
    assert!(met.into_inner() >= 14, "machines renamed?");
}

/// Every machine shows forces while it works, but for those that only turn.
#[test]
fn every_machine_shows_its_forces() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(Command::StartCycle).unwrap();
        let mut most = 0f64;
        for _ in 0..20 {
            sim.run(0.1, |_| {});
            for arrow in &scene(&mut sim).arrows {
                assert!(arrow.force.iter().chain(&arrow.pos).all(|v| v.is_finite()), "{}: {arrow:?}", entry.id);
                most = most.max(norm(arrow.force));
            }
        }
        let turns_only = sim.machine.axes().iter().all(|a| a.unit != "m") && entry.id.contains("table");
        if most > 0.5 || turns_only { Vec::new() } else { vec![format!("{most} N at most")] }
    });
}

/// Belts, ropes, cables and webs go round the wheels they run on and never through them: no straight piece of one comes
/// nearer to a wheel's axis than its radius, less the 1.5 % an arc drawn as chords is inside it.
#[test]
fn belts_ropes_and_webs_go_round_their_wheels() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        sim.command(Command::StartCycle).unwrap();
        let mut wrong = Vec::new();
        for _ in 0..8 {
            sim.run(0.25, |_| {});
            let scene = scene(&mut sim);
            let bends = |p: &&Part| p.is(&["belt", "web", "rope", "cable"]) && !p.visual;
            for wheel in scene.parts.iter().filter(|p| p.is(&["pulley", "idler", "roll", "roller", "drum", "sheave"])) {
                let Shape::Cylinder { radius, length } = wheel.shape else { continue };
                let axis = wheel.axes()[1];
                for strip in scene.parts.iter().filter(bends) {
                    let Shape::Segment { to, .. } = strip.shape else { continue };
                    let (from, way) = (sub(strip.pos, wheel.pos), sub(to, strip.pos));
                    if dot(way, axis).abs() > 1e-3 * norm(way) || dot(from, axis).abs() > 0.5 * length {
                        continue;
                    }
                    let flat = sub(from, scale(axis, dot(from, axis)));
                    let share = (-dot(flat, way) / dot(way, way).max(1e-18)).clamp(0.0, 1.0);
                    let near = norm(add(flat, scale(way, share)));
                    if near < 0.985 * radius - 1e-4 {
                        wrong.push(format!(
                            "at {:.2} s a {} runs {:.2} mm from the axis of a {} of {:.2} mm",
                            sim.time(),
                            strip.id,
                            1e3 * near,
                            wheel.id,
                            1e3 * radius
                        ));
                    }
                }
            }
        }
        wrong.truncate(4);
        wrong
    });
}

/// A machine with `set` in its config over its cycle, in `n` scenes `dt` apart.
fn over_cycle(id: &str, set: &str, n: usize, dt: f64) -> Vec<Scene> {
    let entry = sim_machines::find(id).unwrap();
    let mut cfg = entry.config();
    set.lines().for_each(|line| sim_components::set_config_text(entry, &mut cfg, line).unwrap());
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    (0..n)
        .map(|_| {
            sim.run(dt, |_| {});
            scene(&mut sim)
        })
        .collect()
}

fn one<'a>(scene: &'a Scene, id: &str) -> &'a Part {
    scene.parts.iter().find(|p| p.id == id).unwrap_or_else(|| panic!("no {id}"))
}

/// The disc cam is cut as its lift law and roller have it: wherever it stands, its contour is the roller's radius from the
/// roller's middle, within 0.05 mm. So is one worn by 0.3 mm.
#[test]
fn the_follower_s_roller_touches_the_cam_at_every_angle() {
    let run = |fault| over_cycle("disc-cam", &format!("cam.run = true\n{fault}"), 400, 0.01);
    let scenes = [run(""), run("fault = [{ part = \"cam\", kind = \"worn\" }]")];
    let turned = |s: &Scene| one(s, "disc").angle;
    assert!((turned(&scenes[0][399]) - turned(&scenes[0][0])).abs() > std::f64::consts::TAU, "the cam goes round once");
    for s in scenes.iter().flatten() {
        let (cam, roller) = (one(s, "disc"), one(s, "roller"));
        let Shape::Cylinder { radius, .. } = roller.shape else { panic!("a roller is round") };
        let off = norm(sub(nearest(cam, roller.pos), roller.pos)) - radius;
        assert!(off.abs() < 5e-5, "{:.4} mm off at {:.3} rad", 1e3 * off, turned(s));
    }
}

/// The Geneva drive's pin lies in a slot of the wheel or clear of it, never in its metal, and touches the slot's side while it
/// indexes.
#[test]
fn the_geneva_pin_runs_in_the_slots() {
    let (mut inside, mut index) = (f64::INFINITY, 0);
    for s in over_cycle("geneva-drive", "", 400, 0.005) {
        let (wheel, pin) = (one(&s, "wheel"), one(&s, "pin"));
        let Shape::Cylinder { radius, .. } = pin.shape else { panic!("a pin is round") };
        let clear = norm(sub(nearest(wheel, pin.pos), pin.pos)) - radius;
        inside = inside.min(clear);
        index += usize::from(clear < 1e-4);
    }
    assert!(inside > -2e-4, "{:.3} mm in the metal", 1e3 * inside);
    assert!(index > 20, "in a slot in {index} of 400 scenes");
}

/// No motor's cable runs through a motor, at rest and over the cycle. It may be 1 cm in: the last two motors of an arm stand
/// so close that the plug of one is in the other.
#[test]
fn the_motors_cables_go_round_the_motors() {
    over_all(|entry| {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        let mut worst = std::collections::BTreeMap::<usize, (f64, String)>::new();
        for at in [0.0, 0.3, 0.8, 1.7] {
            if at > 0.0 && sim.time() == 0.0 {
                sim.command(Command::StartCycle).unwrap();
            }
            sim.run(at - sim.time(), |_| {});
            let parts = scene(&mut sim).parts;
            for (i, cable) in parts.iter().enumerate().filter(|(_, p)| p.id == "motor-cable") {
                let Shape::Segment { to, .. } = cable.shape else { panic!("{}", cable.id) };
                for (j, motor) in parts.iter().enumerate().filter(|(_, p)| p.id == "motor") {
                    let Shape::Box { size } = motor.shape else { continue };
                    let deep = |p: V3| {
                        let own = motor.axes().map(|a| dot(a, sub(p, motor.pos)));
                        (0..3).map(|k| 0.5 * size[k] - own[k].abs()).fold(f64::INFINITY, f64::min)
                    };
                    let on_the_way = (0..=20).map(|k| add(cable.pos, scale(sub(to, cable.pos), 0.05 * k as f64)));
                    let deep = on_the_way.map(deep).fold(f64::NEG_INFINITY, f64::max);
                    if deep > 0.01 && worst.get(&j).is_none_or(|w| w.0 < deep) {
                        worst.insert(j, (deep, format!("at {at} s piece {i} is {:.0} mm in motor {j}", 1e3 * deep)));
                    }
                }
            }
        }
        worst.into_values().map(|w| w.1).collect()
    });
}

/// The machine files whose motors ride on axes or stand at a beam: no cable, chain, tray or bracket of theirs passes through a
/// part, over all the travel of the straight axes (0, 1/6 .. 1 of each, all with all, the tables at rest) and each table's turn
/// (the straight axes at their ends and middles), and over the shipped cycle. Where a line begins or ends it may be in what it
/// plugs into. No motor, gearbox, table or bracket of the machine is in its beam, in its bar across or in another drive in any of
/// them, and no slider in a drive, but those that always are, being bolted there; and no motor is ever in a bar or slider. Each file's number is how many poses of the travel that is: all 343 with
/// three straight axes, 532 with a table on them and 721 with two, but for `five-axis-table`, whose turned table asks for places
/// beyond the straight axes' travel (`Machine::unreachable`) in 340 of the 721. And no cable of theirs hangs: none is lower than
/// 6 cm under the lowest of its machine's other parts.
#[test]
fn the_gantries_cables_pass_through_nothing_over_the_travel() {
    const FILES: [(&str, usize); 10] = [
        ("corexy", 49),
        ("dual-gantry", 49),
        ("five-axis", 721),
        ("five-axis-table", 381),
        ("gripper-portal", 343),
        ("h-bot", 49),
        ("portal-c", 532),
        ("rack-gantry", 49),
        ("screw-portal", 343),
        ("xyz-portal", 343),
    ];
    let asked = std::sync::Mutex::new(std::collections::BTreeMap::new());
    over_all(|entry| {
        if !FILES.iter().any(|f| f.0 == entry.id) {
            return Vec::new();
        }
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        // The shipped cycle as it is planned, 20 poses a second.
        sim.command(Command::StartCycle).unwrap();
        let mut cycle = vec![sim.control.planned_pos().to_vec()];
        while sim.control.cycle_passes() < 2 && cycle.len() < 400 {
            sim.run(0.05, |_| {});
            cycle.push(sim.control.planned_pos().to_vec());
        }
        let (axes, machine) = (sim.machine.axes().to_vec(), sim.machine);
        let straight = axes.iter().filter(|a| a.unit == "m").count();
        let place = |shares: &[f64]| -> Vec<f64> {
            let at = |(i, a): (usize, &sim_core::AxisInfo)| {
                shares.get(i).map_or(0f64.clamp(a.min, a.max), |s| a.min + s * (a.max - a.min))
            };
            axes.iter().enumerate().map(at).collect()
        };
        let scene_at = |at: &[f64]| {
            let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
            machine.equilibrium(at, &mut state, &mut torque);
            let mut scene = Scene::default();
            machine.scene(&state, &mut scene);
            scene.parts
        };
        let laid = |p: &Part| ["motor-cable", "cable-chain", "cable-plug", "chain-tray", "chain-arm"].contains(&p.id);
        const STEPS: usize = 6;
        let mut poses: Vec<Vec<f64>> = (0..(STEPS + 1).pow(straight as u32))
            .map(|n| {
                (0..straight).map(|i| (n / (STEPS + 1).pow(i as u32) % (STEPS + 1)) as f64 / STEPS as f64).collect()
            })
            .collect();
        let grid = poses.len();
        // Each table over its turn, the straight axes at their ends and middles.
        let rest: Vec<f64> = axes.iter().map(|a| (0f64.clamp(a.min, a.max) - a.min) / (a.max - a.min)).collect();
        for turning in straight..axes.len() {
            for n in 0..3usize.pow(straight as u32) * (STEPS + 1) {
                let mut pose = rest.clone();
                for (i, share) in pose.iter_mut().enumerate().take(straight) {
                    *share = (n / 3usize.pow(i as u32) % 3) as f64 / 2.0;
                }
                pose[turning] = (n / 3usize.pow(straight as u32)) as f64 / STEPS as f64;
                poses.push(pose);
            }
        }
        let mut poses: Vec<Vec<f64>> = poses.iter().map(|shares| place(shares)).collect();
        let set = poses.len();
        poses.extend(cycle);
        // What of the machine is in its beam: what always is, is bolted there.
        let in_beam = |parts: &[Part]| -> std::collections::BTreeSet<(usize, usize)> {
            // The axis across starts in the slider along the beam too.
            let slider = parts.iter().position(|p| p.id == "carriage");
            let of = |ids: &'static [&'static str]| parts.iter().enumerate().filter(move |(_, p)| ids.contains(&p.id));
            // What rides up and down does so along its own upright bar, the last one.
            let upright = parts.iter().rposition(|p| p.id == "guide").filter(|_| straight == 3);
            let level = of(&["beam", "guide"]).filter(|b| Some(b.0) != upright).collect::<Vec<_>>();
            let drive = |p: &Part| ["motor", "gearbox", "table"].contains(&p.id);
            let drives = of(&["motor", "gearbox", "table", "bracket"]).flat_map(|m| {
                // Nor is one drive in another.
                let others = parts.iter().enumerate().filter(move |b| b.0 < m.0 && drive(m.1) && drive(b.1));
                level.iter().copied().chain(others).map(move |b| (m, b, 1e-3))
            });
            let bars = of(&["guide", "screw"]).flat_map(|m| {
                parts.iter().enumerate().filter(|b| b.1.id == "beam" || Some(b.0) == slider).map(move |b| (m, b, 5e-3))
            });
            // Nor does a slider run into a drive at an end of its travel, or into the slider under it.
            let met = of(&["carriage", "slider"]).flat_map(|m| {
                let others = of(&["motor", "gearbox", "pulley", "bearing-block", "carriage"]);
                others.filter(move |b| b.0 != m.0).map(move |b| (m, b, 1e-3))
            });
            // 5 mm: a bar flush with its slider is on it, however the machine sags.
            drives
                .chain(bars)
                .chain(met)
                .filter(|(m, b, near)| gap(m.1, b.1, 0.0) < *near)
                .map(|(m, b, _)| (m.0, b.0))
                .collect()
        };
        let scenes: Vec<Vec<Part>> = poses.iter().map(|p| scene_at(p)).collect();
        let within: Vec<_> = scenes.iter().map(|s| in_beam(s)).collect();
        let always = within[1..grid].iter().fold(within[0].clone(), |a, b| &a & b);
        // What each tray and bracket (they are drawn in one order) touches in every pose it is bolted to.
        let touched = |parts: &[Part]| -> std::collections::BTreeMap<(usize, usize), (V3, V3)> {
            let (held, machine): (Vec<&Part>, Vec<&Part>) =
                parts.iter().filter(|p| !laid(p) || ["chain-tray", "chain-arm"].contains(&p.id)).partition(|p| laid(p));
            // 1 mm less on every side: a joint's faces lie on each other.
            let slim = |p: &Part| {
                let Shape::Box { size } = p.shape else { return p.clone() };
                Part { shape: Shape::Box { size: size.map(|s| s - 0.002) }, ..p.clone() }
            };
            let held: Vec<Part> = held.into_iter().map(slim).collect();
            // A tool that dips through its own table (`five-axis`) is the machine's own matter.
            let tables: Vec<&&Part> = machine.iter().filter(|p| p.id == "table").collect();
            let dips = |p: &Part| p.id == "tool" && tables.iter().any(|t| gap(p, t, 0.0) < 1e-3);
            let pairs = held.iter().enumerate().flat_map(|a| machine.iter().enumerate().map(move |b| (a, b)));
            pairs
                .filter(|(a, b)| gap(a.1, b.1, 0.0) < 1e-4 && !dips(b.1))
                .map(|(a, b)| ((a.0, b.0), (a.1.pos, b.1.pos)))
                .collect()
        };
        let bolted = scenes[..grid].iter().zip(&within).filter(|(_, w)| w.is_subset(&always)).map(|(s, _)| touched(s));
        let bolted =
            bolted.reduce(|a, b| a.into_iter().filter(|(k, _)| b.contains_key(k)).collect()).unwrap_or_default();
        // A turned table asks for other places of the straight axes (`machine.tcp`), some beyond their travel.
        let travels = |at: &[f64]| machine.unreachable(at, 2e-3).is_none();
        let mut wrong = std::collections::BTreeMap::new();
        // Bolted or not: no motor is inside a bar across or a slider.
        for &(m, b) in &always {
            let ids = [scenes[0][m].id, scenes[0][b].id];
            if ids.contains(&"motor") && ids.iter().any(|id| ["guide", "carriage", "slider"].contains(id)) {
                wrong.insert(format!("a {} in a {}", ids[0], ids[1]), "always".to_owned());
            }
        }
        for (n, ((shares, parts), within)) in poses.iter().zip(&scenes).zip(&within).enumerate() {
            let missed = if !within.is_subset(&always) { "cuts itself" } else { "goes beyond its travel" };
            if !within.is_subset(&always) || !travels(shares) {
                // Of its own cycle every pose is asked.
                if n >= set {
                    wrong.entry(format!("the machine {missed} in its cycle")).or_insert(format!("at {shares:.3?}"));
                }
                continue;
            }
            if n < set {
                *asked.lock().unwrap().entry(entry.id).or_insert(0) += 1;
            }
            for ((held, met), (at, to)) in touched(parts) {
                if !bolted.contains_key(&(held, met)) {
                    let id = parts.iter().filter(|p| !laid(p)).nth(met).unwrap().id;
                    let what = format!("bracket {held} in a {id}");
                    wrong.entry(what).or_insert(format!("at {at:.3?}, the axes at {shares:.2?}, the part at {to:.3?}"));
                }
            }
            let lowest = |cable: bool| {
                let some = parts.iter().filter(|p| (p.id == "motor-cable") == cable);
                some.map(|p| p.pos[2] - p.half_extent()[2]).fold(f64::INFINITY, f64::min)
            };
            if lowest(true) < lowest(false) - 0.06 {
                wrong.entry("a cable hangs".to_owned()).or_insert(format!("{shares:?}"));
            }
            let plugs: Vec<V3> = parts.iter().filter(|p| p.id == "cable-plug").map(|p| p.pos).collect();
            let before = |i: usize| {
                i == 0 || parts[i - 1].id != "motor-cable" || {
                    let Shape::Segment { to, .. } = parts[i - 1].shape else { return true };
                    norm(sub(to, parts[i].pos)) > 1e-6
                }
            };
            let begins: Vec<V3> =
                (0..parts.len()).filter(|&i| parts[i].id == "motor-cable" && before(i)).map(|i| parts[i].pos).collect();
            // Where the axis up runs right through a table (`portal-c`), the cable beside that axis is in the table too, and in
            // the slider that turns with it: there, within 8 cm of the screw, not asked.
            let screws: Vec<&Part> = parts.iter().filter(|p| p.id == "screw").collect();
            let pierced = |p: &Part| p.id == "table" && screws.iter().any(|s| gap(s, p, 0.0) < 1e-3);
            let on_it = parts.iter().rposition(|p| p.id == "carriage").filter(|_| parts.iter().any(pierced));
            let beside = |p: &V3| screws.iter().any(|s| (p[0] - s.pos[0]).hypot(p[1] - s.pos[1]) < 0.08);
            for line in parts.iter().filter(|p| ["motor-cable", "cable-chain"].contains(&p.id)) {
                let on: Vec<V3> = match line.shape {
                    Shape::Segment { to, .. } => {
                        (0..=8).map(|k| add(line.pos, scale(sub(to, line.pos), k as f64 / 8.0))).collect()
                    }
                    _ => vec![line.pos],
                };
                for (i, other) in parts
                    .iter()
                    .enumerate()
                    .filter(|(_, p)| !laid(p) || (p.id.starts_with("chain") && line.id == "motor-cable"))
                {
                    let holed = pierced(other) || Some(i) == on_it || on_it.is_some() && other.id == "index-mark";
                    let inside = |p: &&V3| {
                        norm(sub(**p, nearest(other, **p))) < 1e-9
                            && !(holed && beside(p))
                            && !plugs.iter().chain(&begins).any(|e| norm(sub(**p, *e)) < 0.04)
                    };
                    if let Some(p) = on.iter().find(inside) {
                        let what = format!("a {} in a {} {:.2?}", line.id, other.id, other.color);
                        wrong
                            .entry(what)
                            .or_insert(format!("at {p:.3?}, the axes at {shares:.2?}, the part at {:.3?}", other.pos));
                    }
                }
            }
        }
        wrong.into_iter().map(|(what, first)| format!("{what} {first}")).collect()
    });
    let asked = asked.into_inner().unwrap();
    assert!(FILES.iter().all(|(file, least)| asked.get(file).is_some_and(|n| n >= least)), "{asked:?}");
}

/// A gantry's axes are drawn beside each other, as plates hold them, but what a file says of places stays: at a pose the tool
/// begins where the axes put it, by hand the view's [0, -0.03, 0.06] and x, y, z; the turning table's disc of `five-axis-table`
/// is 35 mm under where its axes meet, [0.5, 0.25, -0.2] (`table_pivot_m`); and a screw's motor is at the end the file has the
/// fixed bearing at, above the stroke (0.375 m of 0.3 m).
#[test]
fn a_gantrys_tool_table_and_screw_motor_are_drawn_where_its_file_has_them() {
    let at = |id: &str, pose: &[f64]| {
        let entry = subjects().into_iter().find(|e| e.id == id).unwrap();
        let machine = Sim::new(entry, &entry.config()).unwrap().machine;
        let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
        machine.equilibrium(pose, &mut state, &mut torque);
        let mut scene = Scene::default();
        machine.scene(&state, &mut scene);
        scene.parts
    };
    let near = |p: V3, by_hand: V3| assert!(norm(sub(p, by_hand)) < 1e-3, "{p:?} {by_hand:?}");
    // Its tip at [0.4, 0.2, -0.1], the tool 0.2 m long and upright at A = C = 0: the axes at [0.4, 0.2, 0.1].
    for id in ["five-axis", "five-axis-table"] {
        let parts = at(id, &[0.4, 0.2, -0.1, 0.0, 0.0]);
        let tool = parts.iter().find(|p| p.id == "tool").unwrap();
        near(tool.pos, [0.4, 0.17, 0.16]);
        let Shape::Segment { to, .. } = tool.shape else { panic!("{id}") };
        near(to, [0.4, 0.17, -0.04]);
        if id == "five-axis-table" {
            let level = |p: &&Part| p.id == "table" && p.half_extent()[2] < 0.03;
            near(parts.iter().find(level).unwrap().pos, [0.5, 0.22, -0.175]);
        }
    }
    let parts = at("screw-portal", &[0.4, 0.2, 0.1]);
    near(parts.iter().rfind(|p| p.id == "carriage").unwrap().pos, [0.4, 0.17, 0.16]);
    let screw = parts.iter().find(|p| p.id == "screw").unwrap().pos;
    assert!(parts.iter().any(|p| p.id == "motor" && (p.pos[0] - screw[0]).abs() < 1e-3 && p.pos[2] > screw[2] + 0.3));
}

/// The hoses of a power unit go over the edge of its lid, never through its tank, wherever the cylinder rides.
#[test]
fn the_hoses_keep_out_of_the_tank() {
    let units = std::sync::atomic::AtomicUsize::new(0);
    over_all(|entry| {
        let sim = Sim::new(entry, &entry.config()).unwrap();
        let (mut state, mut torque) = (Vec::new(), vec![0.0; sim.machine.motors().len()]);
        let (axes, machine) = (sim.machine.axes().to_vec(), sim.machine);
        let mut wrong = Vec::new();
        for share in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let at: Vec<f64> = axes.iter().map(|a| a.min + share * (a.max - a.min)).collect();
            if at.iter().any(|x| !x.is_finite()) {
                continue;
            }
            machine.equilibrium(&at, &mut state, &mut torque);
            let mut scene = Scene::default();
            machine.scene(&state, &mut scene);
            let Some(tank) = scene.parts.iter().find(|p| p.id == "unit-tank") else { break };
            units.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            for hose in scene.parts.iter().filter(|p| p.id == "hose") {
                let Shape::Segment { to, .. } = hose.shape else { panic!("{}", hose.id) };
                let (from, way) = (hose.pos, sub(to, hose.pos));
                let on = (0..=20).map(|k| add(from, scale(way, 0.05 * k as f64)));
                if on.into_iter().any(|p| norm(sub(p, nearest(tank, p))) < 1e-9) {
                    wrong.push(format!("a hose in the tank at {from:?}, the axes at {at:?}"));
                }
            }
        }
        wrong
    });
    assert_eq!(units.into_inner(), 5, "one machine has a power unit");
}

/// The holder on the floor holds every line that begins there, the gripper's hose too: by hand, n lines 10 mm apart and
/// as much of it again outside the first and the last make it 10 (n + 1) mm wide.
#[test]
fn an_arm_s_lines_all_begin_in_their_holder() {
    for id in ["urdf-arm", "palletiser", "scara"] {
        let entry = sim_machines::find(id).unwrap();
        let parts = scene(&mut Sim::new(entry, &entry.config()).unwrap()).parts;
        let holder = parts.iter().find(|p| p.id == "bracket").unwrap();
        let Shape::Box { size } = holder.shape else { panic!("{id}") };
        // A motor's cable is drawn from the motor on and ends here.
        let ends = parts.iter().filter(|p| ["motor-cable", "hose"].contains(&p.id)).flat_map(|p| match p.shape {
            Shape::Segment { to, .. } => vec![p.pos, to],
            _ => vec![p.pos],
        });
        let here = |p: &V3| norm(sub(*p, holder.pos)) < 0.1 && (p[0] - holder.pos[0]).abs() < 1e-9;
        let lines: Vec<f64> = ends.filter(here).map(|p| p[1] - holder.pos[1]).collect();
        assert!(
            lines.len() > 2 && (size[1] - 0.01 * (lines.len() + 1) as f64).abs() < 1e-9,
            "{id}: {size:?} {lines:?}"
        );
        assert!(lines.iter().all(|y| y.abs() < 0.5 * size[1] - 0.009), "{id}: {size:?} {lines:?}");
    }
}

/// The CoreXY's far pulleys stand across from the gantry's beams (0.6 m by its file): each wheel that stands still in the drawing
/// has a beam or a bar from it within its reach (the wheel's radius and half a beam), none hangs in its belt alone.
#[test]
fn a_wheel_across_from_the_beams_is_carried() {
    let entry = subjects().into_iter().find(|e| e.id == "corexy").unwrap();
    let mut sim = Sim::new(entry, &entry.config()).unwrap();
    let first = scene(&mut sim).parts;
    sim.command(Command::StartCycle).unwrap();
    sim.run(0.5, |_| {});
    let later = scene(&mut sim).parts;
    let wheels = first.iter().zip(&later).filter(|(a, b)| ["pulley", "idler"].contains(&a.id) && a.pos == b.pos);
    let carried: Vec<f64> = wheels
        .map(|(wheel, _)| {
            let bars = first.iter().filter(|p| ["beam", "strut"].contains(&p.id));
            bars.map(|b| norm(sub(nearest(b, wheel.pos), wheel.pos))).fold(f64::INFINITY, f64::min)
        })
        .collect();
    println!("{carried:?}");
    assert!(carried.len() > 3 && carried.iter().all(|d| *d < 0.1), "{carried:?}");
}

/// Where a press's frame stretches under the force, the tool's point stays on the ram as it is drawn, a thousand times as
/// far off too: on top of the ram, which is 60 mm high and drawn about its middle.
#[test]
fn a_presss_tool_stays_on_its_ram_however_large_the_stretch_is_drawn() {
    let mut presses = 0;
    for entry in sim_machines::MACHINES.iter().filter(|e| e.id.contains("press")) {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        let at = |sim: &Sim, exaggeration: f64| {
            let mut scene = Scene { exaggeration, ..Scene::default() };
            sim.scene(&mut scene);
            let ram = scene.parts.iter().find(|p| p.id == "ram").unwrap().pos;
            (scene.tool.unwrap(), [ram[0], ram[1], ram[2] + 0.03])
        };
        presses += 1;
        sim.command(Command::StartCycle).unwrap();
        let mut most = 0.0f64;
        for _ in 0..40 {
            sim.run(0.05, |_| {});
            let (true_size, (tool, ram)) = (at(&sim, 1.0).1, at(&sim, 1000.0));
            most = most.max(ram[2] - true_size[2]);
            assert!((0..3).all(|i| (tool[i] - ram[i]).abs() < 1e-9), "{}: {tool:?} {ram:?}", entry.id);
        }
        assert!(most > 0.05, "{}: the frame did not stretch: {most}", entry.id);
    }
    assert!(presses > 0);
}
