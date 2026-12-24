//! How the bars of a frame are joined and stand: weld beads and gussets where steel meets steel, bolted angles where an
//! aluminium profile meets something, a base plate with its anchors on the floor. Told by where the bars' ends are, never by
//! the machine, and only at parts no axis moves (`stand::fixed`). Only to be seen: a piece that would stand where anything
//! passes is left out. The proportions are those of common steelwork and profile systems [estimate].

use crate::extent;
use crate::look::{self, Design, is};
use crate::solid::{Pieces, Skin, Solid, anchor, angle, bead, bevelled, gusset};
use crate::stand::Room;
use bevy::prelude::*;
use sim_core::{Part, Shape};

/// A bar or anything one may end on: a box, its y along a bar.
#[derive(Debug, Clone, Copy)]
pub struct Body {
    pub place: Transform,
    pub size: Vec3,
}

/// A bar of a frame, and whether it is an aluminium profile with T-slots; else it is steel.
#[derive(Debug, Clone, Copy)]
pub struct Bar {
    pub body: Body,
    pub slotted: bool,
}

impl Body {
    /// The box from one corner to the other, its y along its longest edge.
    pub fn of(low: Vec3, high: Vec3) -> Self {
        let size = high - low;
        let turn = crate::solid::upright(Vec3::AXES[crate::solid::longest(size)]);
        Self {
            place: Transform::from_translation((low + high) / 2.0).with_rotation(turn),
            size: (turn.inverse() * size).abs(),
        }
    }

    fn holds(&self, p: Vec3, more: f32) -> bool {
        let own = self.place.rotation.inverse() * (p - self.place.translation);
        own.abs().cmple(self.size / 2.0 + more).all()
    }

    /// How far it reaches from `p` along `way`, m.
    fn reaches(&self, p: Vec3, way: Vec3) -> f32 {
        let turn = self.place.rotation.inverse();
        let (own, way) = (turn * (p - self.place.translation), turn * way);
        let out =
            |i: usize| if way[i].abs() < 1e-3 { f32::MAX } else { self.size[i] / 2.0 / way[i].abs() - own[i] / way[i] };
        (0..3).map(out).fold(f32::MAX, f32::min)
    }
}

/// The bar a part of a frame is, if it is one.
fn bar(part: &Part, parts: &[Part]) -> Option<Bar> {
    if !is(part, &["frame", "post", "column", "beam", "leg"]) {
        return None;
    }
    let (size, place) = (look::size_of(part), look::place(part));
    let along = |axis: usize, slotted: bool| {
        let turn = crate::solid::upright(Vec3::AXES[axis]);
        let body = Body { place: place * Transform::from_rotation(turn), size: (turn.inverse() * size).abs() };
        Some(Bar { body, slotted })
    };
    match look::design(part, parts) {
        Design::Profile(axis) => along(axis, true),
        Design::Hollow(axis) => along(axis, false),
        Design::ProfileBeam => along(1, true),
        _ => None,
    }
}

/// What a part fills, to end on.
fn body(part: &Part) -> Body {
    match part.shape {
        Shape::Prism { .. } => {
            let (low, high) = extent(part);
            Body::of(low, high)
        }
        _ => Body { place: look::place(part), size: look::size_of(part) },
    }
}

/// The pieces that join the bars among the `still` ones of `parts`, by the bar, in the scene's own place; `rooms`: where all
/// parts go (`stand::fixed`).
pub fn joints(parts: &[Part], still: &[usize], rooms: &[Room], floor: f32) -> Vec<(usize, Pieces)> {
    let bodies: Vec<(usize, Body)> = still.iter().map(|&i| (i, body(&parts[i]))).collect();
    let bars = still.iter().filter_map(|&i| Some((i, bar(&parts[i], parts)?)));
    let joined = bars.map(|(i, bar)| {
        let others: Vec<Body> = bodies.iter().filter(|(k, _)| *k != i).map(|(_, b)| *b).collect();
        (i, ends(&bar, &others, rooms, floor))
    });
    joined.filter(|(_, pieces)| !pieces.is_empty()).collect()
}

/// The box round points.
fn room(points: impl IntoIterator<Item = Vec3>) -> Room {
    points.into_iter().fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(p), h.max(p)))
}

/// What either end of `bar` is joined to `others` and the floor with.
pub fn ends(bar: &Bar, others: &[Body], rooms: &[Room], floor: f32) -> Pieces {
    let Body { place, size } = bar.body;
    let (w, d) = (size.x, size.z);
    let (thick, thin) = (w.max(d), w.min(d));
    let mut all = [Skin::Body, Skin::Steel, Skin::Bolt].map(|skin| (skin, Solid::new(Vec3::Y)));
    let [body, steel, bolts] = &mut all;
    let own = room(corners(&bar.body));
    // Nothing goes through a piece, and nothing stands there but the bar and what it ends on.
    let clear = |piece: Room, on: Option<Room>| {
        let same = |a: &Room, b: &Room| a.0.distance(b.0) + a.1.distance(b.1) < 0.02;
        let (low, high) = (piece.0 + 1e-3, piece.1 - 1e-3);
        !rooms.iter().any(|r| {
            r.0.cmplt(high).all() && r.1.cmpgt(low).all() && !same(r, &own) && !on.is_some_and(|on| same(r, &on))
        })
    };
    for s in [1.0f32, -1.0] {
        let out = place.rotation * Vec3::Y * s;
        let end = place.translation + out * size.y / 2.0;
        let sides = [(Vec3::X, w, d), (Vec3::NEG_X, w, d), (Vec3::Z, d, w), (Vec3::NEG_Z, d, w)]
            .map(|(side, wide, across)| (place.rotation * side, wide, across));
        let on = others.iter().find(|b| b.holds(end + out * 0.006, 0.0));
        if on.is_none() && out.y < -0.99 && (end.y - floor).abs() < 0.012 {
            // On the floor: a base plate, as far beyond the bar as there is room, and an anchor in each corner.
            let found = [0.5, 0.35, 0.25].into_iter().find_map(|more| {
                let margin = (more * thick).clamp(0.03, 0.12);
                let plate = Vec3::new(w + 2.0 * margin, (0.1 * thick).clamp(0.008, 0.02), d + 2.0 * margin);
                let half = place.rotation * (plate.with_y(0.0) / 2.0);
                let half = Vec3::new(half.x.abs(), 0.0, half.z.abs());
                clear((end - half, end + half + Vec3::Y * 4.0 * plate.y), None).then_some((margin, plate))
            });
            let Some((margin, plate)) = found else { continue };
            let at = Transform::from_translation(end.with_y(floor + plate.y / 2.0)).with_rotation(place.rotation);
            let of = if bar.slotted { &mut *steel } else { &mut *body };
            of.1.add(&bevelled(plate, 0.1 * plate.y), at);
            let thread = (0.25 * margin).clamp(0.008, 0.024);
            let to = (plate / 2.0 - 0.5 * margin).with_y(plate.y / 2.0);
            for corner in [Vec3::ONE, Vec3::new(-1.0, 1.0, 1.0), Vec3::new(1.0, 1.0, -1.0), Vec3::new(-1.0, 1.0, -1.0)]
            {
                steel.1.add(&anchor(thread), Transform::from_translation(at.transform_point(to * corner)));
            }
            for (side, wide, across) in sides {
                let foot = end.with_y(floor + plate.y) + side * wide / 2.0;
                if !bar.slotted {
                    weld(&mut body.1, foot, side.cross(Vec3::Y), across, 0.035 * thick);
                    // A stouter column has a rib to each side.
                    if thick > 0.12 {
                        let rib = gusset(0.85 * margin, 1.7 * margin, 0.08 * thick);
                        body.1.add(&rib, Transform::from_translation(foot).with_rotation(corner_turn(side, Vec3::Y)));
                    }
                }
            }
            continue;
        }
        let Some(on) = on else { continue };
        let back = -out;
        for (side, wide, across) in sides {
            let edge = end + side * wide / 2.0;
            // What it ends on goes on past this side, or stops flush with it.
            let far = on.reaches(end + out * 0.004, side) - wide / 2.0;
            if far < -0.002 {
                continue;
            }
            if !bar.slotted {
                weld(&mut body.1, edge, side.cross(out), across, 0.035 * thick);
            }
            let leg = if bar.slotted { 0.95 * thin } else { 0.9 * thin };
            // Room for the corner piece on both, and nothing passes there.
            if far < 0.9 * leg || size.y < 4.0 * leg {
                continue;
            }
            let along = side.cross(out).normalize();
            let broad = if bar.slotted { 0.42 * thin } else { 0.05 * thin };
            let box_ = room([edge - along * broad, edge + along * broad, edge + side * leg, edge + back * leg]);
            if !clear(box_, Some(room(corners(on)))) {
                continue;
            }
            let turn = Transform::from_translation(edge).with_rotation(corner_turn(side, back));
            if bar.slotted {
                for (skin, solid) in angle(leg, 2.0 * broad) {
                    if skin == Skin::Bolt { &mut *bolts } else { &mut *steel }.1.add(&solid, turn);
                }
            } else {
                body.1.add(&gusset(leg, leg, 2.0 * broad), turn);
            }
        }
    }
    all.into_iter().filter(|(_, solid)| !solid.is_empty()).collect()
}

/// The turn for a corner piece (`solid::gusset`): its x to `side`, its -z along `back`.
fn corner_turn(side: Vec3, back: Vec3) -> Quat {
    Quat::from_mat3(&Mat3::from_cols(side, side.cross(back), -back))
}

fn weld(on: &mut Solid, middle: Vec3, along: Vec3, long: f32, thick: f32) {
    let turn = Quat::from_rotation_arc(Vec3::Y, along.normalize_or(Vec3::Y));
    on.add(&bead(long, thick.clamp(0.0015, 0.006)), Transform::from_translation(middle).with_rotation(turn));
}

fn corners(body: &Body) -> [Vec3; 8] {
    std::array::from_fn(|i| {
        let sign = Vec3::new([-0.5, 0.5][i & 1], [-0.5, 0.5][i >> 1 & 1], [-0.5, 0.5][i >> 2]);
        body.place.transform_point(sign * body.size)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bar(low: [f32; 3], high: [f32; 3], slotted: bool) -> Bar {
        Bar { body: Body::of(low.into(), high.into()), slotted }
    }

    fn reach(pieces: &Pieces, skin: Skin) -> Option<Room> {
        pieces.iter().find(|(s, _)| *s == skin).map(|(_, solid)| room(solid.points().map(|(p, _)| p)))
    }

    /// A steel post of 0.2 m, 3 m high, on the floor under a girder 0.2 m wide that goes on to both sides along x: a base
    /// plate 0.1 m wider all round and 20 mm thick, its anchors standing on it, and above two gussets of 0.9 * 0.2 m
    /// along the girder. Where a trolley passes on one side the gusset there is left out, and the one opposite stays.
    #[test]
    fn a_post_stands_on_its_plate_and_is_welded_under_its_girder() {
        let post = bar([-0.1, 0.0, -0.1], [0.1, 3.0, 0.1], false);
        let girder = Body::of(Vec3::new(-2.0, 3.0, -0.1), Vec3::new(2.0, 3.2, 0.1));
        let rooms = [room(corners(&post.body)), room(corners(&girder))];
        let pieces = ends(&post, &[girder], &rooms, 0.0);
        let (low, high) = reach(&pieces, Skin::Body).unwrap();
        assert!(low.distance(Vec3::new(-0.28, 0.0, -0.2)) < 1e-3, "{low}");
        let foot = &pieces.iter().find(|(s, _)| *s == Skin::Body).unwrap().1;
        let plate = room(foot.points().map(|(p, _)| p).filter(|p| p.y < 0.0201));
        assert!((plate.1 - plate.0).distance(Vec3::new(0.4, 0.02, 0.4)) < 1e-3, "{plate:?}");
        assert!((high.y - 3.006).abs() < 1e-3 && (high.x - 0.28).abs() < 0.021, "{high}");
        let anchors = reach(&pieces, Skin::Steel).unwrap();
        assert!((anchors.0.y - 0.02).abs() < 1e-3 && anchors.1.x < 0.2, "{anchors:?}");
        let ribs = |pieces: &Pieces, side: f32| {
            let (_, solid) = pieces.iter().find(|(s, _)| *s == Skin::Body).unwrap();
            solid.points().filter(|(p, _)| p.y > 2.9 && p.x * side > 0.2).count()
        };
        assert!(ribs(&pieces, 1.0) > 0 && ribs(&pieces, -1.0) > 0);
        let trolley = (Vec3::new(0.15, 2.9, -0.3), Vec3::new(1.0, 2.95, 0.3));
        let pieces = ends(&post, &[girder], &[rooms[0], rooms[1], trolley], 0.0);
        assert!(ribs(&pieces, 1.0) == 0 && ribs(&pieces, -1.0) > 0);
    }

    /// A profile between two others is held by a bolted angle to each side of each end where the other goes on, and by no
    /// weld; one that ends in the air has nothing.
    #[test]
    fn a_profile_is_bolted_not_welded() {
        let bar = bar([0.0, 0.0, 0.0], [1.0, 0.04, 0.04], true);
        let across = |x: f32| Body::of(Vec3::new(x, 0.0, -0.5), Vec3::new(x + 0.04, 0.04, 0.5));
        let pieces = ends(&bar, &[across(-0.04), across(1.0)], &[], -1.0);
        assert!(reach(&pieces, Skin::Body).is_none());
        let (low, high) = reach(&pieces, Skin::Steel).unwrap();
        // 0.95 of the profile's 40 mm to either side of it: 38 mm.
        assert!((low.z + 0.038).abs() < 1e-4 && (high.z - 0.078).abs() < 1e-4 && low.x > -1e-4, "{low} {high}");
        assert!(low.y > 0.0 && high.y < 0.04);
        assert!(ends(&bar, &[], &[], -1.0).is_empty());
    }
}
