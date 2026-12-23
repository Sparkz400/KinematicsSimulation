//! A plain stand under a machine whose fixed parts hang in the air (a delta's base plate, a lone beam): stage dressing,
//! like the floor. The scene has no such parts, so nothing of it is computed with, collides, carries a label or can be
//! picked. Which parts are fixed is told by where the axes take them (`Session::reach`), never by the machine.

use crate::extent;
use crate::look::{Design, design, is};
use crate::solid::{Solid, bevelled};
use bevy::prelude::*;
use sim_core::Part;

/// A box of the stand: its middle and its size.
type Beam = (Vec3, Vec3);

/// The least and the greatest corner of a part.
type Room = (Vec3, Vec3);

/// The parts of `parts` no axis moves, and where the others and these go, from `reach`: the same parts again and again,
/// with the axes elsewhere. None where the two do not match part by part.
fn fixed(parts: &[Part], reach: &[Part]) -> Option<(Vec<usize>, Vec<Room>)> {
    // The live scene may hold a payload the resting poses do not, or the other way round: matched from the front.
    let len = (1..=reach.len()).find(|n| {
        reach.len().is_multiple_of(*n)
            && reach.chunks(*n).all(|c| c[0].id == reach[0].id)
            && reach.chunks(*n).all(|c| c.iter().zip(reach).all(|(a, b)| a.id == b.id))
    })?;
    let poses: Vec<Vec<Room>> = reach.chunks(len).map(|pose| pose.iter().map(extent).collect()).collect();
    let middle = |r: &Room| (r.0 + r.1) / 2.0;
    let still = (0..len.min(parts.len()))
        // Half a centimetre: a beam sags under a load that moves along it, and is fixed for that.
        .filter(|&i| {
            reach[i].id == parts[i].id && poses.iter().all(|p| middle(&p[i]).distance(middle(&poses[0][i])) < 5e-3)
        })
        .collect();
    Some((still, poses.into_iter().flatten().collect()))
}

/// Where the floor is: under everything the machine reaches; but a machine that stands on a fixed part of its own, with
/// nothing below it where it starts, stands on the floor with that, though its joints would let it reach well below (an
/// arm on its base plate).
pub fn floor(parts: &[Part], reach: &[Part]) -> f32 {
    let low = |parts: &mut dyn Iterator<Item = &Part>| parts.map(|p| extent(p).0.y).fold(f32::MAX, f32::min);
    let (start, deepest) = (low(&mut parts.iter()), low(&mut parts.iter().chain(reach)));
    let stands = fixed(parts, reach).is_some_and(|(still, _)| {
        !beams(parts, reach, deepest).is_empty() && still.iter().any(|&i| extent(&parts[i]).0.y < start + 1e-3)
    });
    if stands { start } else { deepest }
}

/// The stand's beams for a machine that stands over a floor at the height `floor`: none for one whose fixed parts reach
/// down to it, or that has none.
pub fn beams(parts: &[Part], reach: &[Part], floor: f32) -> Vec<Beam> {
    let Some((still, rooms)) = fixed(parts, reach) else { return Vec::new() };
    let all = rooms.iter().fold((Vec3::MAX, Vec3::MIN), |(l, h), r| (l.min(r.0), h.max(r.1)));
    let lowest = still.iter().map(|&i| extent(&parts[i]).0.y).fold(f32::MAX, f32::min);
    // What it holds: the largest fixed part that is no drive.
    let drive = |p: &Part| matches!(design(p, parts), Design::Motor | Design::RoundMotor | Design::Gearbox);
    let held = still
        .iter()
        .map(|&i| &parts[i])
        .filter(|p| !drive(p) && !is(p, &["belt", "rope", "cable", "web", "payload", "material"]))
        .map(extent);
    let volume = |r: &Room| (r.1 - r.0).element_product();
    let Some((low, high)) = held.max_by(|a, b| volume(a).total_cmp(&volume(b))) else { return Vec::new() };
    if lowest - floor < 0.08 * (all.1.y - floor) {
        return Vec::new();
    }
    let w = (0.045 * (low.y - floor)).clamp(0.03, 0.2);
    let between = |a: Vec3, b: Vec3| ((a + b) / 2.0, (b - a).abs());
    let clear = |(at, size): &Beam| {
        let half = *size / 2.0 - 1e-3;
        !rooms.iter().any(|(l, h)| (*at - half).cmplt(*h).all() && (*at + half).cmpgt(*l).all())
    };
    // A foot and a post on it, from the floor up to `top`.
    let post = |x: f32, z: f32, top: f32| {
        let foot = 0.2 * w;
        [
            between(Vec3::new(x - 1.3 * w, floor, z - 1.3 * w), Vec3::new(x + 1.3 * w, floor + foot, z + 1.3 * w)),
            between(Vec3::new(x - w / 2.0, floor + foot, z - w / 2.0), Vec3::new(x + w / 2.0, top, z + w / 2.0)),
        ]
    };
    // Straight under what it holds, where nothing passes there: near the ends of a beam, the corners of a plate.
    let places = |low: f32, high: f32, inset: f32| {
        if high - low < 4.0 * w {
            vec![(low + high) / 2.0]
        } else {
            vec![low + inset * (high - low), high - inset * (high - low)]
        }
    };
    for inset in [0.06, 0.12, 0.2, 0.3] {
        let posts: Vec<Beam> = places(low.x, high.x, inset)
            .into_iter()
            .flat_map(|x| places(low.z, high.z, inset).into_iter().map(move |z| (x, z)))
            .flat_map(|(x, z)| post(x, z, low.y))
            .collect();
        // Two posts at least, or what they hold would stand on one leg.
        if posts.len() >= 4 && posts.iter().all(clear) {
            return posts;
        }
    }
    // Else round everything the machine reaches: four posts, a ring on them, and two beams across it that hold the part
    // from its sides, or from above or below where something passes there.
    let (l, h) = (all.0 - 1.2 * w, all.1 + 1.2 * w);
    let heights = [(low.y + high.y) / 2.0, high.y + w / 2.0, low.y - w / 2.0];
    let across = |y: f32| {
        let beside = if y == heights[0] { w / 2.0 } else { -w / 2.0 };
        [low.z - beside, high.z + beside]
            .map(|z| between(Vec3::new(l.x, y - w / 2.0, z - w / 2.0), Vec3::new(h.x, y + w / 2.0, z + w / 2.0)))
    };
    let y = heights.into_iter().find(|y| across(*y).iter().all(clear)).unwrap_or(heights[0]);
    let mut beams: Vec<Beam> = [(l.x, l.z), (l.x, h.z), (h.x, l.z), (h.x, h.z)]
        .into_iter()
        .flat_map(|(x, z)| post(x, z, y + w / 2.0))
        .collect();
    let long = |a: Vec3, b: Vec3| between(a - Vec3::splat(w / 2.0), b + Vec3::splat(w / 2.0));
    for z in [l.z, h.z] {
        beams.push(long(Vec3::new(l.x + w, y, z), Vec3::new(h.x - w, y, z)));
    }
    for x in [l.x, h.x] {
        beams.push(long(Vec3::new(x, y, l.z + w), Vec3::new(x, y, h.z - w)));
    }
    beams.extend(across(y));
    beams
}

/// The beams as one mesh.
pub fn mesh(beams: &[Beam]) -> Mesh {
    let mut all = Solid::new(Vec3::Y);
    for (at, size) in beams {
        all.add(&bevelled(*size, 0.06 * size.min_element()), Transform::from_translation(*at));
    }
    all.mesh()
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_machines::MACHINES;

    /// The stand of a machine as it ships, and the height of the floor under it.
    fn of(id: &str) -> (Vec<Beam>, Vec<Part>, f32) {
        let entry = MACHINES.iter().find(|m| m.id == id).unwrap();
        let runner = sim_app::session::Runner::new(entry, &entry.config()).unwrap();
        let machine = runner.sim.machine.as_ref();
        let reach = sim_app::session::reach_parts(machine, runner.sim.control.planned_pos());
        let mut scene = sim_core::Scene::default();
        runner.sim.scene(&mut scene);
        let parts = scene.parts;
        let floor = floor(&parts, &reach);
        (beams(&parts, &reach, floor), parts, floor)
    }

    /// Of every shipped machine: one that stands on the floor gets no stand, and what a stand holds hangs in the air;
    /// a stand reaches the floor, and nothing the axes move ever passes through a post of it.
    #[test]
    fn only_a_machine_in_the_air_gets_a_stand_and_nothing_passes_through_it() {
        let (mut hanging, mut standing) = (0, 0);
        for entry in MACHINES {
            let (beams, parts, floor) = of(entry.id);
            // Nothing is in the floor where the machine starts.
            assert!(parts.iter().all(|p| extent(p).0.y > floor - 1e-3), "{}", entry.id);
            let runner = sim_app::session::Runner::new(entry, &entry.config()).unwrap();
            let reach = sim_app::session::reach_parts(runner.sim.machine.as_ref(), runner.sim.control.planned_pos());
            // How high its lowest fixed part is over the floor, as a share of the whole height.
            let (still, rooms) = fixed(&parts, &reach).unwrap();
            let lowest = still.iter().map(|&i| extent(&parts[i]).0.y).fold(f32::MAX, f32::min);
            let share = (lowest - floor) / (rooms.iter().map(|r| r.1.y).fold(f32::MIN, f32::max) - floor);
            if !still.is_empty() && share > 0.3 {
                hanging += 1;
                assert!(!beams.is_empty(), "{} hangs in the air", entry.id);
            }
            if share < 0.01 {
                standing += 1;
                assert!(beams.is_empty(), "{} stands on the floor", entry.id);
            }
            for (at, size) in beams.iter().filter(|(_, size)| size.y > size.x.max(size.z)) {
                assert!((at.y - size.y / 2.0 - floor) < 0.1 * size.y, "{}: a post in the air", entry.id);
                for part in &reach {
                    let (low, high) = extent(part);
                    let half = *size / 2.0 - 2e-3;
                    assert!(
                        !((at - half).cmplt(high).all() && (at + half).cmpgt(low).all()),
                        "{}: {}",
                        entry.id,
                        part.id
                    );
                }
            }
        }
        assert!(hanging >= 3 && standing >= 5, "{hanging} machines hang, {standing} stand");
    }

    /// A rod that breaks off falls to the floor the view draws, on every machine that knows that fault: the piece's floor is
    /// that one to 2 mm, and after 4 s it lies still on it or higher up on the machine, never in it.
    #[test]
    fn a_broken_rod_lies_on_the_drawn_floor() {
        let (mut seen, mut down) = (0, 0);
        for entry in MACHINES {
            let mut cfg = entry.config();
            let mut runner = sim_app::session::Runner::new(entry, &cfg).unwrap();
            let breaks = |f: &sim_core::FaultPart| f.kinds.iter().any(|kind| *kind == "rod_break");
            let Some(rod) = runner.sim.machine.fault_parts().iter().find(|f| breaks(f)).map(|f| f.id.to_string())
            else {
                continue;
            };
            let floor = of(entry.id).2;
            runner.sim.inject(entry, &mut cfg, &format!("{rod}:rod_break")).unwrap();
            runner.sim.run(4.0, |_| {});
            let mut scene = sim_core::Scene::default();
            runner.sim.scene(&mut scene);
            let pieces = scene.parts.iter().filter(|p| p.id == sim_components::fallen::FALLEN_PART);
            let low = pieces.map(|p| extent(p).0.y).fold(f32::MAX, f32::min);
            let kept = runner.sim.machine.breakage();
            // A bar's 21 numbers, on some machines after which rod it is.
            let piece = sim_components::fallen::Fallen::read(&mut &kept[kept.len() - 21..]).unwrap();
            println!("{}: lies at {low}, floor {floor}, its own {}, {:?}", entry.id, piece.floor, piece.velocity);
            assert!((piece.floor as f32 - floor).abs() < 2e-3, "{}: {} and {floor}", entry.id, piece.floor);
            assert!(low > floor - 2e-3 && piece.velocity == [0.0; 3], "{}: {low}, {piece:?}", entry.id);
            (seen, down) = (seen + 1, down + usize::from(low < floor + 2e-3));
        }
        assert!(seen >= 4 && down >= 1, "{seen} machines with rods that break, {down} rods on the floor");
    }
}
