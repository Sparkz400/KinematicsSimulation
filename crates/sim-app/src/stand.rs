//! A plain stand under a machine whose fixed parts hang in the air (a delta's base plate, a lone beam): stage dressing,
//! like the floor. The scene has no such parts, so nothing of it is computed with, collides, carries a label or can be
//! picked. Which parts are fixed is told by where the axes take them (`Session::reach`), never by the machine.

use crate::extent;
use crate::frame::{self, Bar, Body};
use crate::look::{Design, design, is, place};
use crate::solid::{Solid, anchor, bead, bevelled, hollow, mitred};
use bevy::prelude::*;
use sim_core::{Part, Shape};

/// A box of the stand: its middle and its size.
pub type Beam = (Vec3, Vec3);

/// The least and the greatest corner of a part.
pub type Room = (Vec3, Vec3);

/// Whether a machine can stand on a part: not on its drives, on what is soft, on what it handles, on the power unit beside
/// it or on the trays its cables lie in.
fn holds(part: &Part) -> bool {
    let not = ["motor", "rotor", "gearbox", "belt", "rope", "web", "payload", "material", "unit"];
    !is(part, &not) && !loose(part)
}

/// Cables, hoses and chains that are only to be seen: they hold nothing up and stand in nobody's way.
fn loose(part: &Part) -> bool {
    part.visual && is(part, &["cable", "plug", "hose", "pipe"])
}

/// The parts of `parts` no axis moves on which the machine can stand, and where all of them go, from `reach`: the same
/// parts again and again, with the axes elsewhere. None where the two do not match part by part.
pub fn fixed(parts: &[Part], reach: &[Part]) -> Option<(Vec<usize>, Vec<Room>)> {
    // A belt's teeth go from one run to the other as it moves, and a cable goes through fewer points where an arm is folded,
    // so that their pieces do not match.
    let same = |p: &Part| !is(p, &["belt"]) && !loose(p);
    let own: Vec<usize> = (0..parts.len()).filter(|&i| same(&parts[i])).collect();
    let (all, reach): (_, Vec<&Part>) = (reach, reach.iter().filter(|p| same(p)).collect());
    // The live scene may hold a payload the resting poses do not, or the other way round: matched from the front.
    // One pose alone would tell nothing of what moves.
    let len = (1..reach.len()).find(|n| {
        reach.len().is_multiple_of(*n)
            && reach.chunks(*n).all(|c| c[0].id == reach[0].id)
            && reach.chunks(*n).all(|c| c.iter().zip(&reach).all(|(a, b)| a.id == b.id))
    })?;
    let poses: Vec<Vec<Room>> = reach.chunks(len).map(|pose| pose.iter().map(|p| extent(p)).collect()).collect();
    let middle = |r: &Room| (r.0 + r.1) / 2.0;
    // A pulley turns where it is: nothing stands on it.
    let turned = |a: &Part, b: &Part| {
        let rot = a.rot.iter().flatten().zip(b.rot.iter().flatten());
        (a.angle - b.angle).abs().max(rot.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)) > 0.02
    };
    let still = (0..len.min(own.len()))
        // Half a centimetre: a beam sags under a load that moves along it, and is fixed for that.
        .filter(|&i| {
            holds(&parts[own[i]])
                && reach[i].id == parts[own[i]].id
                && poses.iter().all(|p| middle(&p[i]).distance(middle(&poses[0][i])) < 5e-3)
                && !reach.chunks(len).any(|p| turned(p[i], reach[i]))
        })
        .map(|i| own[i])
        .collect();
    Some((still, all.iter().filter(|p| !loose(p)).map(extent).collect()))
}

/// How high the lowest of the fixed parts is over the floor, and whether that is high enough for a stand; less needs feet.
fn hangs(parts: &[Part], still: &[usize], rooms: &[Room], floor: f32) -> (f32, bool) {
    let trays = |i: &&usize| !is(&parts[**i], &["chain"]);
    let lowest = still.iter().filter(trays).map(|&i| extent(&parts[i]).0.y).fold(f32::MAX, f32::min);
    let top = rooms.iter().map(|r| r.1.y).fold(f32::MIN, f32::max);
    (lowest - floor, lowest - floor >= 0.08 * (top - floor))
}

/// How high over the floor an axis is set up whose lowest part is a bar that lies along: no axis is run on the bare floor.
/// [estimate] the height of the posts a shipped belt axis brings, 0.355 m, rounded.
const BENCH: f32 = 0.35;

/// Where the floor is: under everything the machine reaches; but a machine that stands on a fixed part of its own, with
/// nothing below it where it starts, stands on the floor with that, though its joints would let it reach well below (an
/// arm on its base plate).
pub fn floor(parts: &[Part], reach: &[Part]) -> f32 {
    // A connector that lies a little lower than the plate beside it does not lift the machine off the floor.
    let low = |parts: &mut dyn Iterator<Item = &Part>| {
        parts.filter(|p| !loose(p)).map(|p| extent(p).0.y).fold(f32::MAX, f32::min)
    };
    let (start, deepest) = (low(&mut parts.iter()), low(&mut parts.iter().chain(reach)));
    let stands = fixed(parts, reach).is_some_and(|(still, rooms)| {
        hangs(parts, &still, &rooms, deepest).1 && still.iter().any(|&i| extent(&parts[i]).0.y < start + 1e-3)
    });
    let floor = if stands { start } else { deepest };
    // Its cable trays hang on the bar.
    let bench = fixed(parts, reach).and_then(|(still, _)| {
        let own = || still.iter().map(|&i| &parts[i]).filter(|p| !is(p, &["chain"]));
        let lowest = low(&mut own());
        let bar = own().filter(|p| extent(p).0.y < lowest + 2e-3).all(|p| is(p, &["beam"]) && lying(&extent(p)));
        (bar && lowest < f32::MAX).then_some(lowest - BENCH)
    });
    bench.map_or(floor, |bench| floor.min(bench))
}

/// Whether a room is that of a bar along the floor.
fn lying((low, high): &Room) -> bool {
    let size = *high - *low;
    size.xz().max_element() > 4.0 * size.y
}

/// Whether two rooms are less than 2 cm apart.
fn touch(a: &Room, b: &Room) -> bool {
    (a.0 - 0.02).cmple(b.1).all() && (b.0 - 0.02).cmple(a.1).all()
}

/// Feet for a machine whose lowest fixed parts are less over the floor than a stand is for: a block under the ends of a bar,
/// the corners of a plate, further in where something passes there.
fn feet(lowest: impl Iterator<Item = Part>, floor: f32, clear: impl Fn(&Beam) -> bool) -> Vec<Beam> {
    let mut out: Vec<Beam> = Vec::new();
    for part in lowest {
        let (low, high) = extent(&part);
        let (size, gap) = ((high - low).xz(), low.y - floor);
        let w = match part.shape {
            Shape::Segment { width, .. } => width as f32,
            _ => size.min_element(),
        }
        .clamp(0.03, 0.1);
        let ends = |low: f32, high: f32| {
            if high - low < 2.5 * w { vec![(low + high) / 2.0] } else { vec![low + w / 2.0, high - w / 2.0] }
        };
        let spots: Vec<Vec2> = match part.shape {
            Shape::Segment { to, .. } if size.max_element() > 2.5 * w => {
                [part.pos, to].map(|p| crate::to_bevy(p).xz()).into()
            }
            _ => ends(low.x, high.x)
                .into_iter()
                .flat_map(|x| ends(low.z, high.z).into_iter().map(move |z| Vec2::new(x, z)))
                .collect(),
        };
        let middle = spots.iter().sum::<Vec2>() / spots.len() as f32;
        for spot in spots {
            let foot = [0.0, 0.1, 0.2, 0.3, 0.4].into_iter().find_map(|inwards| {
                let at = spot.lerp(middle, inwards);
                let foot = (Vec3::new(at.x, floor + gap / 2.0, at.y), Vec3::new(w, gap, w));
                clear(&foot).then_some(foot)
            });
            out.extend(foot.filter(|foot| out.iter().all(|f| f.0.distance(foot.0) > 1.5 * w)));
        }
    }
    out
}

/// The stand's beams for a machine that stands over a floor at the height `floor`: none for one whose fixed parts reach
/// down to it, or that has none.
pub fn beams(parts: &[Part], reach: &[Part], floor: f32) -> Vec<Beam> {
    let Some((still, rooms)) = fixed(parts, reach) else { return Vec::new() };
    let all = rooms.iter().fold((Vec3::MAX, Vec3::MIN), |(l, h), r| (l.min(r.0), h.max(r.1)));
    // What it holds: the fixed part with the largest footprint, a base plate before the column on it.
    let held = still.iter().filter(|&&i| !is(&parts[i], &["chain"])).map(|&i| extent(&parts[i]));
    let foot = |r: &Room| (r.1 - r.0).xz().element_product();
    let Some((low, high)) = held.max_by(|a, b| foot(a).total_cmp(&foot(b))) else { return Vec::new() };
    let w = (0.045 * (low.y - floor)).clamp(0.03, 0.2);
    let between = |a: Vec3, b: Vec3| ((a + b) / 2.0, (b - a).abs());
    let clear = |(at, size): &Beam| {
        let half = *size / 2.0 - 1e-3;
        !rooms.iter().any(|(l, h)| (*at - half).cmplt(*h).all() && (*at + half).cmpgt(*l).all())
    };
    let (gap, high_up) = hangs(parts, &still, &rooms, floor);
    if gap < 2e-3 {
        return Vec::new();
    }
    if !high_up {
        // Higher parts too where something passes under the lowest: the ring its legs stand on instead of their joints.
        let under = |more: f32| {
            let lowest = still.iter().map(|&i| &parts[i]).filter(|p| !is(p, &["chain"]));
            let lowest = lowest.filter(|p| extent(p).0.y < floor + gap + more);
            feet(lowest.cloned(), floor, clear)
        };
        return Some(under(0.01)).filter(|feet| feet.len() >= 2).unwrap_or_else(|| under(0.05));
    }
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
    let on_posts = |(low, high): Room| {
        [0.06, 0.12, 0.2, 0.3].into_iter().find_map(|inset| {
            let posts: Vec<Beam> = places(low.x, high.x, inset)
                .into_iter()
                .flat_map(|x| places(low.z, high.z, inset).into_iter().map(move |z| (x, z)))
                .flat_map(|(x, z)| post(x, z, low.y))
                .collect();
            // Two posts at least, or what they hold would stand on one leg.
            (posts.len() >= 4 && posts.iter().all(clear)).then_some(posts)
        })
    };
    if let Some(mut posts) = on_posts((low, high)) {
        // As long a part that touches nothing held yet needs its own: a gantry's second rail.
        let long = |r: &Room| (r.1 - r.0).max_element();
        let mut done = vec![(low, high)];
        for room in still.iter().map(|&i| extent(&parts[i])).filter(|r| long(r) > 0.5 * long(&(low, high))) {
            if !done.iter().any(|d| touch(d, &room)) {
                posts.extend(on_posts(room).unwrap_or_default());
            }
            done.push(room);
        }
        return posts;
    }
    // A column a little over the floor stands on one post, whose foot is as wide as such a column needs, a third of its height,
    // or as wide as what moves beside it lets it be.
    let tall = high.y - low.y;
    if tall > 2.0 * (high - low).xz().max_element() && low.y - floor < 0.3 * tall {
        let (at, size) = ((low + high) / 2.0, high - low);
        let thick = 0.02f32.min(0.3 * (low.y - floor));
        let one = [0.33 * tall, 0.25 * tall, 1.6 * size.xz().max_element()].into_iter().find_map(|wide| {
            let half = Vec3::new(0.5 * wide, 0.0, 0.5 * wide);
            let one = [
                between(at.with_y(floor) - half, at.with_y(floor + thick) + half),
                between(low.with_y(floor + thick), high.with_y(low.y)),
            ];
            one.iter().all(clear).then_some(one)
        });
        if let Some(one) = one {
            return one.into();
        }
    }
    // Else round everything the machine reaches: four posts, a ring on them with mitred corners, and two beams across
    // it that hold the part from its sides, or from above or below where something passes there.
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
        .flat_map(|(x, z)| post(x, z, y - w / 2.0))
        .collect();
    let long = |a: Vec3, b: Vec3| between(a - Vec3::splat(w / 2.0), b + Vec3::splat(w / 2.0));
    for z in [l.z, h.z] {
        beams.push(long(Vec3::new(l.x, y, z), Vec3::new(h.x, y, z)));
    }
    for x in [l.x, h.x] {
        beams.push(long(Vec3::new(x, y, l.z), Vec3::new(x, y, h.z)));
    }
    beams.extend(across(y));
    beams
}

/// The stand as it is drawn, in the scene's own place: its bars of hollow section, mitred where two meet in a corner, the
/// plates of its feet, and what joins them to one another, to `held` (what of the machine stands on it) and to the floor.
pub fn whole(beams: &[Beam], held: &[Part], rooms: &[Room], floor: f32) -> Solid {
    let mut all = Solid::new(Vec3::Y);
    let mut put = |solid: &Solid, place: Transform| all.add(solid, place);
    // A plate or a short foot: no bar.
    let is_bar = |size: &Vec3| size.max_element() > 2.5 * (size.element_sum() - size.max_element()) / 2.0;
    let bodies: Vec<Body> = beams.iter().map(|(at, size)| Body::of(*at - *size / 2.0, *at + *size / 2.0)).collect();
    let on = held.iter().map(extent).map(|(low, high)| Body::of(low, high));
    let on: Vec<Body> = bodies.iter().copied().chain(on).collect();
    for (i, ((at, size), body)) in beams.iter().zip(&bodies).enumerate() {
        if !is_bar(size) {
            let bevel = (0.06 * size.min_element()).min(0.004);
            put(&bevelled(*size, bevel), Transform::from_translation(*at));
            // The plate a post stands on is held to the floor.
            if size.y < 0.5 * size.x && at.y - size.y / 2.0 < floor + 1e-3 {
                let thread = (0.05 * size.x).clamp(0.006, 0.02);
                let to = (*size / 2.0 - 1.8 * thread).with_y(size.y / 2.0);
                for corner in [[1.0, 1.0], [-1.0, 1.0], [1.0, -1.0], [-1.0, -1.0]] {
                    let place = *at + to * Vec3::new(corner[0], 1.0, corner[1]);
                    put(&anchor(thread), Transform::from_translation(place));
                }
            }
            continue;
        }
        // The bars it meets in a corner, both going on to the other's outer side.
        let (thick, long) = (body.size.x, body.size.y);
        let corner = |b: &Body, s: f32| b.place.transform_point(Vec3::Y * s * (b.size.y - b.size.x) / 2.0);
        let mut cuts = Vec::new();
        for s in [1.0f32, -1.0] {
            let here = corner(body, s);
            for (k, other) in bodies.iter().enumerate().filter(|(k, _)| *k != i && is_bar(&beams[*k].1)) {
                let met = [1.0, -1.0].into_iter().find(|t| corner(other, *t).distance(here) < 2e-3);
                if let Some(t) = met {
                    let away = body.place.rotation.inverse() * (other.place.rotation * Vec3::Y * -t);
                    cuts.push((s, away));
                    // The weld of the corner, on top of it and below, laid once.
                    if i < k {
                        let diagonal = away * thick - Vec3::Y * s * thick;
                        let turn = Quat::from_rotation_arc(Vec3::Y, diagonal.normalize());
                        for up in [0.5, -0.5] {
                            let middle = Vec3::Y * s * (long - thick) / 2.0 + away.cross(Vec3::Y) * up * thick;
                            let place = body.place * Transform::from_translation(middle).with_rotation(turn);
                            put(&bead(diagonal.length() * 0.96, 0.03 * thick), place);
                        }
                    }
                }
            }
        }
        let made = mitred(hollow(body.size.x, long, body.size.z), long, &cuts, thick);
        put(&made, body.place);
        if cuts.is_empty() {
            let others: Vec<Body> = on.iter().enumerate().filter(|(k, _)| *k != i).map(|(_, b)| *b).collect();
            for (_, solid) in frame::ends(&Bar { body: *body, slotted: false }, &others, rooms, floor) {
                put(&solid, Transform::IDENTITY);
            }
        }
    }
    all
}

/// How near a connector has to lie over what a junction box stands on, m: the floor, or a level face of the machine's own.
const LIES: f32 = 0.06;
/// A junction box's length and width for one cable, and its height, m.
const BOX: [f32; 2] = [0.09, 0.07];
/// How far from a fixed part a cable's end may be for a box on that part to reach it, m.
const REACHES: f32 = 0.1;

/// A junction box: the place of its middle, its size, and whether it stands on feet or is fixed to the machine's side.
pub struct Junction {
    pub place: Transform,
    pub size: Vec3,
    stands: bool,
}

/// The junction boxes the machine's cables end in, where those stay and nothing else is or comes: on the floor, or on the
/// fixed part their connectors lie on, one for those side by side; and on the side of the fixed part a connector hangs at.
pub fn junctions(parts: &[Part], reach: &[Part], floor: f32) -> Vec<Junction> {
    let Some((still, rooms)) = fixed(parts, reach) else { return Vec::new() };
    let plugs =
        |of: &[Part]| -> Vec<Transform> { of.iter().filter(|p| design(p, &[]) == Design::Plug).map(place).collect() };
    let everywhere = plugs(reach);
    let here = plugs(parts);
    // Where it is in every pose.
    let stays = |p: &Transform| {
        let there = everywhere.iter().filter(|e| e.translation.distance(p.translation) < 5e-3).count();
        there * here.len() >= everywhere.len()
    };
    let held: Vec<Room> = still.iter().map(|&i| extent(&parts[i])).collect();
    let inside = |(l, h): &Room, p: Vec3| l.cmplt(p).all() && h.cmpgt(p).all();
    // Whether nothing is or comes where a box is; one fixed to the machine's side may stand in what stays there.
    let free = |(l, h): &Room, stands: bool| {
        let own = |r: &Room| held.iter().any(|on| r.0.distance(on.0).max(r.1.distance(on.1)) < 5e-3);
        !rooms.iter().filter(|r| stands || !own(r)).any(|r| (l + 2e-3).cmplt(r.1).all() && (h - 2e-3).cmpgt(r.0).all())
    };
    // Those that end in one box: on what they lie, and each connector with where in the box it ends.
    let mut groups: Vec<(f32, Vec<(Transform, Vec3)>)> = Vec::new();
    let level = |plug: &Transform| (plug.rotation * Vec3::NEG_Z).with_y(0.0);
    let mut up = Vec::new();
    for plug in here.iter().copied().filter(stays) {
        let at = plug.translation + (0.02 + BOX[0] / 2.0) * level(&plug);
        // What is under it: the highest of the floor and the fixed parts' tops.
        let below =
            held.iter().filter(|(l, h)| inside(&(l.with_y(at.y - 1.0), h.with_y(at.y + 1.0)), at) && h.y < at.y);
        let on = below.map(|(_, h)| h.y).fold(floor, f32::max);
        if plug.translation.y - on > LIES {
            up.push(plug);
            continue;
        }
        let near = |g: &&mut (f32, Vec<(Transform, Vec3)>)| g.0 == on && g.1.iter().any(|(_, a)| a.distance(at) < 0.2);
        match groups.iter_mut().find(near) {
            Some((_, all)) => all.push((plug, at)),
            None => groups.push((on, vec![(plug, at)])),
        }
    }
    let mut out: Vec<Junction> = Vec::new();
    for (on, all) in groups {
        // One from above goes in through the lid.
        let along = all.iter().map(|a| level(&a.0)).find(|w| w.length() > 0.5).unwrap_or(Vec3::Z).normalize();
        let turn = Quat::from_mat3(&Mat3::from_cols(along.cross(Vec3::Y), Vec3::Y, -along));
        let own = all.iter().map(|(_, p)| turn.inverse() * *p);
        let (low, high) = own.fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(p), h.max(p)));
        let size = (high - low + BOX[0]).with_y(BOX[1]);
        let middle = (turn * ((low + high) / 2.0)).with_y(on + BOX[1] / 2.0);
        let turned = Mat3::from_quat(turn);
        let half = (turned.x_axis.abs() * size.x + turned.z_axis.abs() * size.z + Vec3::Y * size.y) / 2.0;
        if free(&(middle - half, middle + half), true) {
            let place = Transform::from_translation(middle).with_rotation(turn);
            out.push(Junction { place, size, stands: true });
        } else {
            up.extend(all.into_iter().map(|a| a.0));
        }
    }
    // Up on the machine, or where no box can stand: one from the connector's tip to the nearest fixed part; those that would
    // stand in one another are one.
    let mut fixed: Vec<Room> = Vec::new();
    for plug in up {
        let mut at = plug.translation + (0.02 + BOX[1] / 2.0) * (plug.rotation * Vec3::NEG_Z);
        let gap = |r: &&Room| at.distance(at.clamp(r.0, r.1));
        let Some(on) = held.iter().min_by(|a, b| gap(a).total_cmp(&gap(b))).filter(|r| gap(r) < REACHES) else {
            continue;
        };
        if gap(&on) == 0.0 {
            // It points into the part it lies at: out of the face it lies before, by a little less than half the box.
            let from = plug.translation;
            let out = (from - on.1).max(on.0 - from);
            let k = out.max_position();
            if out[k] < 0.0 {
                continue; // It is in the part already.
            }
            let less = BOX[1] / 2.0 - 0.01;
            at[k] = if from[k] > on.1[k] { on.1[k] + less } else { on.0[k] - less };
        }
        let touches = at.clamp(on.0, on.1);
        let mut room = ((at - BOX[1] / 2.0).min(touches), (at + BOX[1] / 2.0).max(touches));
        if !free(&room, false) {
            continue;
        }
        while let Some(k) = fixed.iter().position(|r| r.0.cmplt(room.1).all() && r.1.cmpgt(room.0).all()) {
            let other = fixed.swap_remove(k);
            room = (room.0.min(other.0), room.1.max(other.1));
        }
        fixed.push(room);
    }
    out.extend(fixed.into_iter().map(|(low, high)| {
        let place = Transform::from_translation((low + high) / 2.0);
        Junction { place, size: high - low, stands: false }
    }));
    out
}

/// The junction boxes as they are drawn: a housing under a lid that stands over it, on two feet where it stands.
pub fn boxes(at: &[Junction]) -> Solid {
    let mut all = Solid::new(Vec3::Y);
    for Junction { place, size, stands } in at {
        let mut put = |size: Vec3, up: f32| {
            all.add(&bevelled(size, 0.002), *place * Transform::from_translation(Vec3::Y * up));
        };
        put(Vec3::new(size.x, 0.84 * size.y, size.z), -0.08 * size.y);
        put(Vec3::new(size.x + 0.008, 0.16 * size.y, size.z + 0.008), 0.42 * size.y);
        if *stands {
            put(Vec3::new(size.x + 0.04, 0.06 * size.y, 0.4 * size.z), -0.47 * size.y);
        }
    }
    all
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_machines::MACHINES;

    /// Every machine and every machine file.
    fn all() -> Vec<&'static sim_core::MachineEntry> {
        let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines");
        let files = std::fs::read_dir(folder).unwrap().map(|f| f.unwrap().path());
        let files = files.filter(|f| f.extension().is_some_and(|e| e == "toml"));
        let files = files.map(|f| sim_machines::load_file(&f).unwrap_or_else(|e| panic!("{e}")));
        MACHINES.iter().copied().chain(files).collect()
    }

    /// The stand of a machine as it ships, and the height of the floor under it.
    fn of(entry: &'static sim_core::MachineEntry) -> (Vec<Beam>, Vec<Part>, f32) {
        let runner = sim_app::session::Runner::new(entry, &entry.config()).unwrap();
        let machine = runner.sim.machine.as_ref();
        let reach = sim_app::session::reach_parts(machine, runner.sim.control.planned_pos());
        let mut scene = sim_core::Scene::default();
        runner.sim.scene(&mut scene);
        let parts = scene.parts;
        let floor = floor(&parts, &reach);
        (beams(&parts, &reach, floor), parts, floor)
    }

    /// Every part of every machine is a sound solid: made without a panic, and about as large as the part (screw heads on a
    /// thin sheet stand out by several times its thickness). A link of no length, as the twin SCARA has one, once had no
    /// section at all, and then round ends that were drawn out for metres.
    #[test]
    fn every_part_of_every_machine_is_a_sound_solid() {
        for entry in all() {
            let (_, parts, _) = of(entry);
            for part in &parts {
                let made = crate::look::pieces(crate::look::design(part, &parts), crate::look::size_of(part), part);
                for (_, solid) in made.into_iter().flatten() {
                    let mesh = solid.mesh();
                    let places = mesh.attribute(Mesh::ATTRIBUTE_POSITION).and_then(|p| p.as_float3()).unwrap();
                    let far = places.iter().fold(Vec3::ZERO, |far, p| far.max(Vec3::from(*p).abs()));
                    let room = 100.0 * crate::look::size_of(part);
                    let own = matches!(part.shape, sim_core::Shape::Prism { .. });
                    let sound = places.iter().flatten().all(|v| v.is_finite());
                    assert!(sound && (own || far.cmple(room).all()), "{}: {part:?} {far}", entry.id);
                }
            }
        }
    }

    /// Every stand carries its machine: one of its beams ends under a fixed part or lies against a side of the one with the
    /// largest footprint, over a real piece of it, and none goes into a fixed part.
    #[test]
    fn a_stand_touches_what_it_holds() {
        for entry in all() {
            let (beams, parts, _) = of(entry);
            if beams.is_empty() {
                continue;
            }
            let runner = sim_app::session::Runner::new(entry, &entry.config()).unwrap();
            let reach = sim_app::session::reach_parts(runner.sim.machine.as_ref(), runner.sim.control.planned_pos());
            let (still, _) = fixed(&parts, &reach).unwrap();
            let rooms: Vec<Room> =
                still.iter().filter(|&&i| !is(&parts[i], &["chain"])).map(|&i| extent(&parts[i])).collect();
            let foot = |r: &Room| (r.1 - r.0).xz().element_product();
            let main = rooms.iter().max_by(|a, b| foot(a).total_cmp(&foot(b))).unwrap();
            // How far two rooms overlap along each axis.
            let shared = |(at, size): &Beam, r: &Room| (*at + *size / 2.0).min(r.1) - (*at - *size / 2.0).max(r.0);
            let under = |b: &Beam, r: &Room| {
                let s = shared(b, r);
                (b.0.y + b.1.y / 2.0 - r.0.y).abs() < 2e-3 && s.x > 5e-3 && s.z > 5e-3
            };
            let beside = |b: &Beam, r: &Room| {
                let s = shared(b, r);
                s.x.abs().min(s.z.abs()).min(s.y.abs()) < 2e-3
                    && s.to_array().iter().filter(|v| **v > 5e-3).count() == 2
            };
            assert!(
                beams.iter().any(|b| rooms.iter().any(|r| under(b, r)) || beside(b, main)),
                "{}: its stand touches nothing: {beams:?}, {main:?}",
                entry.id
            );
            for (b, r) in beams.iter().flat_map(|b| rooms.iter().map(move |r| (b, r))) {
                assert!(shared(b, r).min_element() < 5e-3, "{}: {b:?} goes into {r:?}", entry.id);
            }
        }
    }

    /// An arm on its base plate stands on the floor with it, though its cable's plug lies 8 mm lower; and over a floor what
    /// is held is the plate, not the column on it that has more volume.
    #[test]
    fn an_arm_stands_on_its_plate_not_on_a_plug_or_its_column() {
        let bar = |id, size, z| Part::new(id, Shape::Box { size }, [0.0, 0.0, z], [0.6; 3]);
        let arm = |x: f64| {
            let mut hand = bar("link", [0.1; 3], 1.0);
            hand.pos[0] = x;
            let plug = Part { visual: true, pos: [0.3, 0.0, 0.0], ..bar("cable-plug", [0.03, 0.05, 0.016], 0.0) };
            vec![bar("base", [0.4, 0.4, 0.02], 0.01), bar("column", [0.2, 0.2, 0.6], 0.32), plug, hand]
        };
        let (parts, reach) = (arm(0.4), [arm(0.4), arm(-0.4)].concat());
        let on = floor(&parts, &reach);
        assert!(on.abs() < 1e-6, "the floor lies {on} m high");
        assert!(beams(&parts, &reach, on).is_empty());
        // Half a metre up it stands on posts that end under the plate, at 0, at its corners.
        let held = beams(&parts, &reach, -0.5);
        assert!(held.iter().any(|(at, size)| (at.y + size.y / 2.0).abs() < 1e-4), "{held:?}");
    }

    /// Of every shipped machine and machine file: one that stands on the floor gets no stand, and what a stand holds hangs in
    /// the air, a little over the floor on feet; a stand reaches the floor, and nothing the axes move ever passes through a
    /// post of it. Cables, which hang out of the way, do not count.
    #[test]
    fn only_a_machine_in_the_air_gets_a_stand_and_nothing_passes_through_it() {
        let (mut hanging, mut standing) = (0, 0);
        for entry in all() {
            let (beams, parts, floor) = of(entry);
            // Nothing is in the floor where the machine starts.
            assert!(parts.iter().all(|p| extent(p).0.y > floor - 1e-3), "{}", entry.id);
            let runner = sim_app::session::Runner::new(entry, &entry.config()).unwrap();
            let reach = sim_app::session::reach_parts(runner.sim.machine.as_ref(), runner.sim.control.planned_pos());
            // How high its lowest fixed part is over the floor, as a share of the whole height.
            let (still, rooms) = fixed(&parts, &reach).unwrap();
            // A cable's tray holds nothing up.
            let bearing = still.iter().map(|&i| &parts[i]).filter(|p| !is(p, &["chain"]));
            let lowest = bearing.map(|p| extent(p).0.y).fold(f32::MAX, f32::min);
            println!("{}: {:.4} m over the floor, {} beams", entry.id, lowest - floor, beams.len());
            let share = (lowest - floor) / (rooms.iter().map(|r| r.1.y).fold(f32::MIN, f32::max) - floor);
            // On two feet at least, or it would stand on one leg.
            if !still.is_empty() && lowest - floor > 2e-3 {
                assert!(beams.len() >= 2, "{} floats: {} beams", entry.id, beams.len());
            }
            if !still.is_empty() && share > 0.3 {
                hanging += 1;
                assert!(!beams.is_empty(), "{} hangs in the air", entry.id);
            }
            if lowest - floor < 2e-3 {
                standing += 1;
                assert!(beams.is_empty(), "{} stands on the floor", entry.id);
            }
            for (at, size) in beams.iter().filter(|(_, size)| size.y > size.x.max(size.z)) {
                // On the floor or on its foot, a fifth of its width high.
                assert!((at.y - size.y / 2.0 - floor) < 0.21 * size.x, "{}: a post in the air", entry.id);
                for part in reach.iter().filter(|p| !p.visual) {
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

    /// No cable ends in the air, on any machine or machine file: each connector lies on a part of the machine or on the
    /// floor, and so does the fixed end of each cable chain.
    #[test]
    fn cables_end_on_something() {
        let mut loose_ends = Vec::new();
        for entry in all() {
            let (_, parts, floor) = of(entry);
            let solid: Vec<Room> = parts.iter().filter(|p| !loose(p)).map(extent).collect();
            let link = |p: &Part| p.id == "cable-chain";
            let chain: Vec<Room> = parts.iter().filter(|p| link(p)).map(extent).collect();
            for (i, part) in parts.iter().enumerate() {
                // A chain is drawn from its fixed end on.
                let held = match part.id {
                    "cable-plug" => &chain[..],
                    "cable-chain" if i == 0 || !link(&parts[i - 1]) => &[],
                    _ => continue,
                };
                let room = extent(part);
                if room.0.y - floor > 0.02 && !solid.iter().chain(held).any(|s| touch(s, &room)) {
                    loose_ends.push(format!(
                        "{}: {} at {:?}, {:.3} m up",
                        entry.id,
                        part.id,
                        part.pos,
                        room.0.y - floor
                    ));
                }
            }
        }
        assert!(loose_ends.is_empty(), "{}", loose_ends.join("\n"));
    }

    /// A connector that stays 3 cm over the floor gets a box round it with its cable's way in at a face: 0.02 + 0.09 / 2 =
    /// 65 mm on from it, 90 mm wide, on the floor; also where its cable goes through more points in one pose than in another. One 50 mm beside it goes into the same box, 140 mm wide; one on a plate gets its own, on the
    /// plate; one that ends 80 mm beside the plate, 95 mm up, gets one from the plate's edge at 0.2 to 35 mm beyond it at
    /// 0.28, its middle 20 + 35 mm on from it; none is for one 0.3 m up, nor for one that moves.
    #[test]
    fn a_cable_on_the_floor_ends_in_a_junction_box() {
        use sim_core::draw::motor_cable;
        let scene = |ends: &[[f64; 3]]| {
            let mut parts = vec![Part::new("base", Shape::Box { size: [0.4, 0.4, 0.1] }, [0.0, 0.0, 0.05], [0.5; 3])];
            for &[x, y, z] in ends {
                motor_cable(&mut parts, &[[x, y - 0.3, z], [x, y - 0.15, z], [x, y, z]]);
            }
            parts
        };
        let boxes = |start: &[[f64; 3]], end: &[[f64; 3]]| {
            junctions(&scene(start), &[scene(start), scene(end), scene(start)].concat(), 0.0)
        };
        let still = |ends: &[[f64; 3]]| boxes(ends, ends);
        let near = |a: Vec3, b: [f32; 3]| assert!(a.distance(b.into()) < 5e-3, "{a} for {b:?}");
        let one = still(&[[1.0, 1.0, 0.03]]);
        assert_eq!(one.len(), 1);
        near(one[0].place.translation, [1.0, 0.035, -1.065]);
        near(one[0].size, [0.09, 0.07, 0.09]);
        let through = |points: &[[f64; 3]]| {
            let mut parts = scene(&[]);
            motor_cable(&mut parts, &[points, &[[1.0, 0.85, 0.03], [1.0, 1.0, 0.03]]].concat());
            parts
        };
        let (short, long) = (through(&[[1.0, 0.6, 0.03]]), through(&[[0.8, 0.3, 0.3], [1.0, 0.6, 0.03]]));
        assert_ne!(short.len(), long.len());
        assert_eq!(junctions(&short, &[&short[..], &long, &long].concat(), 0.0).len(), 1);
        let two = still(&[[1.0, 1.0, 0.03], [1.05, 1.0, 0.03]]);
        assert_eq!(two.len(), 1);
        near(two[0].size, [0.14, 0.07, 0.09]);
        let on_plate = still(&[[0.0, 0.0, 0.13]]);
        assert_eq!(on_plate.len(), 1);
        near(on_plate[0].place.translation, [0.0, 0.135, -0.065]);
        assert!(still(&[[1.0, 1.0, 0.3]]).is_empty(), "in the air");
        let beside = still(&[[0.28, -0.1, 0.095]]);
        assert_eq!(beside.len(), 1);
        near(beside[0].place.translation, [0.2575, 0.095, 0.045]);
        near(beside[0].size, [0.115, 0.07, 0.07]);
        assert!(boxes(&[[1.0, 1.0, 0.03]], &[[1.2, 1.0, 0.03]]).is_empty(), "it moves");
    }

    /// A rod that breaks off falls to the floor the view draws, on every machine that knows that fault: the piece's floor is
    /// that one to 2 mm, and after 4 s it lies still on it or higher up on the machine, never in it.
    #[test]
    fn a_broken_rod_lies_on_the_drawn_floor() {
        let (mut seen, mut down) = (0, 0);
        for entry in MACHINES {
            let mut cfg = entry.config();
            let mut runner = sim_app::session::Runner::new(entry, &cfg).unwrap();
            let breaks = |f: &sim_core::FaultPart| f.kinds.contains(&"rod_break");
            let Some(rod) = runner.sim.machine.fault_parts().iter().find(|f| breaks(f)).map(|f| f.id.to_string())
            else {
                continue;
            };
            let floor = of(entry).2;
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
