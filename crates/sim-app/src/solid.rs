//! The meshes the 3D view draws parts with, made here at a part's true size (metres), so that a bevel, a groove or a
//! bolt keeps its shape whatever the part's proportions: a unit box stretched to a beam would stretch them with it. A
//! mesh is a few flat pieces put together (`Solid`): boxes with bevelled edges, turned parts, extruded sections.
//!
//! Every vertex has a texture coordinate in metres along and across the grain of the metal, and the tangent that goes
//! with it, so that brushed and turned surfaces carry their marks at the same size on every part.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use std::f32::consts::{PI, TAU};

/// What a piece of a part is made of. The body takes the part's own colour and finish; the others are the same on
/// every part.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Skin {
    Body,
    /// Bright machined steel: flanges, shaft ends, ball joints.
    Steel,
    /// Black plastic or rubber: connectors, encoder caps, seals.
    Black,
    /// Black oxide steel: bolts and the holes they sit in.
    Bolt,
    /// What is there half the time, over a turn: teeth and threads too fast to follow (`motion`).
    Haze,
}

/// The pieces of one part, each with what it is made of.
pub type Pieces = Vec<(Skin, Solid)>;

/// A mesh being put together. Faces are wound counter-clockwise seen from outside.
#[derive(Clone)]
pub struct Solid {
    position: Vec<[f32; 3]>,
    normal: Vec<[f32; 3]>,
    uv: Vec<[f32; 2]>,
    tangent: Vec<[f32; 4]>,
    index: Vec<u32>,
    /// The direction the surface is brushed in: along a bar.
    grain: Vec3,
}

impl Solid {
    pub fn new(grain: Vec3) -> Self {
        Self { position: Vec::new(), normal: Vec::new(), uv: Vec::new(), tangent: Vec::new(), index: Vec::new(), grain }
    }

    fn vertex(&mut self, p: Vec3, n: Vec3, uv: [f32; 2], t: Vec3) -> u32 {
        self.position.push(p.into());
        self.normal.push(n.into());
        self.uv.push(uv);
        self.tangent.push([t.x, t.y, t.z, 1.0]);
        self.position.len() as u32 - 1
    }

    /// A vertex of a flat or bevelled piece: brushed along the grain, or across it where the face looks along the grain.
    fn brushed(&mut self, p: Vec3, n: Vec3) -> u32 {
        let along = self.grain - n * self.grain.dot(n);
        let t = if along.length() > 0.1 { along.normalize() } else { n.any_orthonormal_vector() };
        self.vertex(p, n, [p.dot(t), p.dot(n.cross(t))], t)
    }

    fn quad(&mut self, p: [Vec3; 4], n: [Vec3; 4]) {
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| self.brushed(p[i], n[i]));
        self.index.extend([a, b, c, a, c, d]);
    }

    fn triangle(&mut self, p: [Vec3; 3], n: [Vec3; 3]) {
        let corners = [0, 1, 2].map(|i| self.brushed(p[i], n[i]));
        self.index.extend(corners);
    }

    /// A flat face with its corners in order, seen from either side.
    pub fn face(&mut self, corners: &[Vec3]) {
        let Some((first, rest)) = corners.split_first() else { return };
        for pair in rest.windows(2) {
            let n = (pair[0] - first).cross(pair[1] - first).normalize_or(Vec3::Y);
            self.triangle([*first, pair[0], pair[1]], [n; 3]);
        }
    }

    /// `other`, turned and moved by `place` (a rotation and a translation), as part of this one.
    pub fn add(&mut self, other: &Solid, place: Transform) {
        let first = self.position.len() as u32;
        self.position.extend(other.position.iter().map(|p| <[f32; 3]>::from(place.transform_point(Vec3::from(*p)))));
        self.normal.extend(other.normal.iter().map(|n| <[f32; 3]>::from(place.rotation * Vec3::from(*n))));
        self.uv.extend(&other.uv);
        self.tangent.extend(other.tangent.iter().map(|t| {
            let turned = place.rotation * Vec3::new(t[0], t[1], t[2]);
            [turned.x, turned.y, turned.z, t[3]]
        }));
        self.index.extend(other.index.iter().map(|i| i + first));
    }

    pub fn with(mut self, other: &Solid, place: Transform) -> Self {
        self.add(other, place);
        self
    }

    pub fn moved(self, place: Transform) -> Self {
        Solid::new(place.rotation * self.grain).with(&self, place)
    }

    pub fn is_empty(&self) -> bool {
        self.index.is_empty()
    }

    /// Every vertex with its normal.
    #[cfg(test)]
    pub fn points(&self) -> impl Iterator<Item = (Vec3, Vec3)> + '_ {
        self.position.iter().zip(&self.normal).map(|(p, n)| (Vec3::from(*p), Vec3::from(*n)))
    }

    #[cfg(test)]
    pub fn triangles(&self) -> impl Iterator<Item = [usize; 3]> + '_ {
        self.index.chunks(3).map(|t| [t[0] as usize, t[1] as usize, t[2] as usize])
    }

    pub fn mesh(self) -> Mesh {
        Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.position)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.normal)
            .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, self.uv)
            .with_inserted_attribute(Mesh::ATTRIBUTE_TANGENT, self.tangent)
            .with_inserted_indices(Indices::U32(self.index))
    }
}

/// The longest edge of a box: 0 x, 1 y, 2 z.
pub fn longest(size: Vec3) -> usize {
    (0..3).fold(0, |best, i| if size[i] > size[best] { i } else { best })
}

/// A box about the origin with its edges bevelled by `bevel` (at most a third of the shortest edge). The bevels take the
/// normals of the faces beside them, so that they catch the light as a rounded edge does.
pub fn bevelled(size: Vec3, bevel: f32) -> Solid {
    let half = size.abs().max(Vec3::splat(1e-5)) / 2.0;
    let bevel = bevel.min(half.min_element() * 0.66);
    let inner = half - Vec3::splat(bevel);
    let mut solid = Solid::new(Vec3::AXES[longest(half)]);
    // The corner towards `sign`, on the face that looks along `axis`.
    let corner = |sign: Vec3, axis: usize| {
        let mut p = inner * sign;
        p[axis] = half[axis] * sign[axis];
        p
    };
    let normal = |sign: Vec3, axis: usize| Vec3::AXES[axis] * sign[axis];
    for axis in 0..3 {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        for s in [1.0f32, -1.0] {
            // u, v, axis is a right-handed turn: counter-clockwise from outside for s = 1, the other way round for -1.
            let at = |a: f32, b: f32| {
                let mut sign = Vec3::ZERO;
                (sign[axis], sign[u], sign[v]) = (s, a * s, b);
                sign
            };
            let signs = [at(-1.0, -1.0), at(1.0, -1.0), at(1.0, 1.0), at(-1.0, 1.0)];
            solid.quad(signs.map(|g| corner(g, axis)), signs.map(|g| normal(g, axis)));
            // The bevel between this face and the one along u, on both of its sides.
            for t in [1.0f32, -1.0] {
                let at = |w: f32| {
                    let mut sign = Vec3::ZERO;
                    (sign[axis], sign[u], sign[v]) = (s, t, w);
                    sign
                };
                let flip = s * t;
                let (a, b) = (at(-flip), at(flip));
                solid.quad(
                    [corner(a, axis), corner(a, u), corner(b, u), corner(b, axis)],
                    [normal(a, axis), normal(a, u), normal(b, u), normal(b, axis)],
                );
            }
        }
    }
    for i in 0..8 {
        let sign = Vec3::new([-1.0, 1.0][i & 1], [-1.0, 1.0][(i >> 1) & 1], [-1.0, 1.0][i >> 2]);
        let order = if sign.x * sign.y * sign.z > 0.0 { [0, 1, 2] } else { [0, 2, 1] };
        solid.triangle(order.map(|axis| corner(sign, axis)), order.map(|axis| normal(sign, axis)));
    }
    solid
}

/// How many sides a turned part of this radius gets: enough that its outline reads as round.
fn sides(radius: f32) -> usize {
    match radius {
        r if r < 0.006 => 12,
        r if r < 0.02 => 20,
        r if r < 0.06 => 36,
        _ => 56,
    }
}

/// A turned part about y: `outline` from the bottom's middle to the top's as (radius, height), each piece of it a cone,
/// a cylinder or a flat ring. Its grain runs round it, as the tool leaves it.
pub fn turned(outline: &[[f32; 2]]) -> Solid {
    let widest = outline.iter().map(|p| p[0]).fold(0.0, f32::max);
    let n = sides(widest);
    let mut solid = Solid::new(Vec3::Y);
    let round = |a: f32| Vec3::new(a.cos(), 0.0, -a.sin());
    for pair in outline.windows(2) {
        let ([r0, y0], [r1, y1]) = (pair[0], pair[1]);
        let steep = Vec2::new(y1 - y0, r0 - r1);
        if steep.length() < 1e-9 {
            continue;
        }
        let steep = steep.normalize();
        let first = solid.position.len() as u32;
        for i in 0..=n {
            let a = TAU * i as f32 / n as f32;
            let (out, t) = (round(a), Vec3::new(-a.sin(), 0.0, -a.cos()));
            let normal = out * steep.x + Vec3::Y * steep.y;
            for (r, y) in [(r0, y0), (r1, y1)] {
                // Along the turn at the part's widest, so that the marks do not crowd towards the middle.
                solid.vertex(out * r + Vec3::Y * y, normal, [a * widest, y + r], t);
            }
        }
        for i in 0..n as u32 {
            let (a, b) = (first + 2 * i, first + 2 * i + 2);
            if r0 > 0.0 {
                solid.index.extend([a, b, a + 1]);
            }
            if r1 > 0.0 {
                solid.index.extend([b, b + 1, a + 1]);
            }
        }
    }
    solid
}

/// A plain cylinder about y with bevelled rims.
pub fn round_bar(radius: f32, length: f32, bevel: f32) -> Solid {
    let (h, b) = (length / 2.0, bevel.min(radius * 0.5).min(length * 0.3));
    turned(&[[0.0, -h], [radius - b, -h], [radius, -h + b], [radius, h - b], [radius - b, h], [0.0, h]])
}

/// A cylinder about y with a ring of bolts round the middle of either face.
pub fn bolted_disc(radius: f32, length: f32, bevel: f32) -> Pieces {
    let thread = (0.08 * radius).clamp(0.002, 0.012);
    let ring = |y: f32| {
        (0..6).map(move |i| Quat::from_rotation_y(TAU * i as f32 / 6.0) * Vec3::X * 0.55 * radius + Vec3::Y * y)
    };
    let mut heads = bolts(thread, Vec3::Y, ring(length / 2.0));
    heads.add(&bolts(thread, Vec3::NEG_Y, ring(-length / 2.0)), Transform::IDENTITY);
    vec![(Skin::Body, round_bar(radius, length, bevel)), (Skin::Bolt, heads)]
}

/// How deep a screw's groove is.
pub fn groove(radius: f32, lead: f32) -> f32 {
    (0.12 * radius).min(0.25 * lead.abs().max(1e-3))
}

/// A screw about y: its right-handed thread, a round groove, climbs `lead` a turn.
pub fn screw(radius: f32, length: f32, lead: f32) -> Solid {
    const ROUND: usize = 20;
    let (lead, h) = (lead.abs().max(1e-3), length / 2.0);
    // Eight rings a thread, fewer on a screw so long and fine that nobody could tell.
    let rings = (8.0 * length / lead).ceil().clamp(1.0, 1200.0) as usize;
    let deep = groove(radius, lead);
    let mut solid = round_bar(radius - deep, length, 0.0);
    let point = |i: usize, k: usize| {
        let (a, y) = (TAU * k as f32 / ROUND as f32, length * i as f32 / rings as f32 - h);
        let phase = (y / lead - k as f32 / ROUND as f32).rem_euclid(1.0);
        // From -0.5 to 0.5 across the groove, half a lead wide.
        let across = ((phase - 0.5) / 0.25).clamp(-1.0, 1.0);
        let groove = 1.0 - across * across;
        let slope = if across.abs() < 1.0 { 2.0 * across * deep / (0.25 * lead) } else { 0.0 };
        let out = Vec3::new(a.cos(), 0.0, -a.sin());
        (out * (radius - deep * groove) + Vec3::Y * y, (out - Vec3::Y * slope).normalize())
    };
    for i in 0..rings {
        for k in 0..ROUND {
            let corners = [point(i, k), point(i, k + 1), point(i + 1, k + 1), point(i + 1, k)];
            solid.quad(corners.map(|c| c.0), corners.map(|c| c.1));
        }
    }
    solid
}

/// A ball about the origin.
pub fn ball(radius: f32) -> Solid {
    let outline: Vec<_> = (0..=10)
        .map(|i| (i as f32 / 10.0 - 0.5) * PI)
        .map(|a| [if a.abs() > 1.57 { 0.0 } else { radius * a.cos() }, radius * a.sin()])
        .collect();
    turned(&outline)
}

/// The triangles that fill a simple polygon (counter-clockwise), as places in `outline`.
fn ears(outline: &[Vec2]) -> Vec<[usize; 3]> {
    sim_core::draw::ears(&outline.iter().map(|p| [p.x as f64, p.y as f64]).collect::<Vec<_>>())
}

/// The closed `outline` (counter-clockwise in x and z seen from above, z downwards) drawn out along y by `length`, about
/// the origin.
pub fn extruded(outline: &[Vec2], length: f32) -> Solid {
    let mut solid = Solid::new(Vec3::Y);
    let h = length / 2.0;
    // (u, v) to (x, y, -z): u, v and the height then make a right-handed turn.
    let at = |p: Vec2, y: f32| Vec3::new(p.x, y, -p.y);
    for (i, &a) in outline.iter().enumerate() {
        let b = outline[(i + 1) % outline.len()];
        let side = b - a;
        if side.length() < 1e-7 {
            continue;
        }
        let n = at(Vec2::new(side.y, -side.x).normalize(), 0.0);
        solid.quad([at(a, -h), at(b, -h), at(b, h), at(a, h)], [n; 4]);
    }
    for [a, b, c] in ears(outline) {
        let [a, b, c] = [outline[a], outline[b], outline[c]];
        solid.triangle([at(a, h), at(b, h), at(c, h)], [Vec3::Y; 3]);
        solid.triangle([at(a, -h), at(c, -h), at(b, -h)], [Vec3::NEG_Y; 3]);
    }
    solid
}

/// The turn that takes y to `axis` and, where that lies level, z to up: motors carry their connectors on top.
pub fn upright(axis: Vec3) -> Quat {
    let up = if axis.y.abs() > 0.9 { Vec3::Z } else { Vec3::Y };
    let z = (up - axis * up.dot(axis)).normalize();
    Quat::from_mat3(&Mat3::from_cols(axis.cross(z), axis, z))
}

/// One side of an extruded aluminium profile's section, `width` long from its left corner (at the origin, to the right,
/// the profile above it): a T-slot in the middle of each `module` of it.
fn slotted_side(width: f32, module: f32, corner: f32) -> Vec<Vec2> {
    let count = (width / module).round().max(1.0) as usize;
    let step = width / count as f32;
    let mut side = vec![Vec2::new(corner, 0.0)];
    for i in 0..count {
        let middle = (i as f32 + 0.5) * step;
        // Opening, lip and depth of a 40 mm profile's 8 mm slot, in proportion.
        let (opening, inner, lip, depth) = (0.1 * module, 0.24 * module, 0.09 * module, 0.27 * module);
        side.extend(
            [
                [-opening, 0.0],
                [-opening, lip],
                [-inner, lip],
                [-opening, depth],
                [opening, depth],
                [inner, lip],
                [opening, lip],
                [opening, 0.0],
            ]
            .map(|[x, y]| Vec2::new(middle + x, y)),
        );
    }
    side.push(Vec2::new(width - corner, 0.0));
    side
}

/// The closed outline of a section `w` by `d` about the origin with the same kind of side all round.
fn section(w: f32, d: f32, side: impl Fn(f32) -> Vec<Vec2>) -> Vec<Vec2> {
    let (w2, d2) = (w / 2.0, d / 2.0);
    let turned = [
        (w, Vec2::new(-w2, -d2), Vec2::X, Vec2::Y),
        (d, Vec2::new(w2, -d2), Vec2::Y, Vec2::NEG_X),
        (w, Vec2::new(w2, d2), Vec2::NEG_X, Vec2::NEG_Y),
        (d, Vec2::new(-w2, d2), Vec2::NEG_Y, Vec2::X),
    ];
    turned
        .into_iter()
        .flat_map(|(width, from, along, into)| {
            side(width).into_iter().map(move |p| from + along * p.x + into * p.y).collect::<Vec<_>>()
        })
        .collect()
}

/// An aluminium profile along y with T-slots on every side, closed by its own section.
pub fn profile(w: f32, length: f32, d: f32) -> Solid {
    let module = w.min(d);
    extruded(&section(w, d, |width| slotted_side(width, module, 0.04 * module)), length)
}

/// A bolt's head with its hexagon socket, standing on the origin along y: 1.6 times the thread's diameter wide.
fn bolt(thread: f32) -> Solid {
    let (r, h) = (0.8 * thread, 0.55 * thread);
    turned(&[[r, 0.0], [r, h * 0.8], [r * 0.85, h], [r * 0.5, h], [r * 0.5, h * 0.3], [0.0, h * 0.3]])
}

/// Bolts of `thread` at `places` on the face that looks along `normal`.
fn bolts(thread: f32, normal: Vec3, places: impl IntoIterator<Item = Vec3>) -> Solid {
    let (turn, one) = (Quat::from_rotation_arc(Vec3::Y, normal), bolt(thread));
    let mut all = Solid::new(normal);
    places.into_iter().for_each(|p| all.add(&one, Transform::from_translation(p).with_rotation(turn)));
    all
}

/// The four corners of a face, `inset` from its edges: `half` from the middle along u and v.
fn corners(u: Vec3, v: Vec3) -> [Vec3; 4] {
    [u + v, u - v, -u + v, -u - v]
}

/// A plate or a block with bevelled edges and a bolt in each corner of its two widest faces.
pub fn bolted(size: Vec3) -> Pieces {
    let size = size.abs();
    let thin = (0..3).fold(0, |best, i| if size[i] < size[best] { i } else { best });
    let (u, v) = ((thin + 1) % 3, (thin + 2) % 3);
    let least = size[u].min(size[v]);
    let mut pieces = vec![(Skin::Body, bevelled(size, bevel_of(size)))];
    if least > 0.03 {
        let thread = (0.09 * least).clamp(0.003, 0.012);
        let axis = |i: usize| Vec3::AXES[i];
        let edge = 1.7 * thread;
        let (a, b) = (axis(u) * (size[u] / 2.0 - edge), axis(v) * (size[v] / 2.0 - edge));
        let mut all = Solid::new(axis(thin));
        for s in [1.0, -1.0] {
            let n = axis(thin) * s;
            all.add(&bolts(thread, n, corners(a, b).map(|p| p + n * size[thin] / 2.0)), Transform::IDENTITY);
        }
        pieces.push((Skin::Bolt, all));
    }
    pieces
}

/// The bevel a box of this size gets: a twelfth of its shortest edge, between a hair and 4 mm.
pub fn bevel_of(size: Vec3) -> f32 {
    (size.abs().min_element() / 12.0).clamp(0.0002, 0.004)
}

/// A servo motor in the box of `size`, its flange at the end `towards` (along its longest edge): finned body, flange
/// with bolts, black encoder cap and two connectors.
pub fn square_motor(size: Vec3, towards: Vec3) -> Pieces {
    let axis = longest(towards.abs());
    let turn = upright(towards);
    // The box's edges as the upright motor has them.
    let own = (turn.inverse() * size.abs()).abs();
    let (w, length, d) = (own.x, size[axis].abs(), own.z);
    let (flange, cap) = (0.09 * length.min(2.0 * w), 0.17 * length);
    let (bw, bd) = (0.86 * w, 0.86 * d);
    let fin = |width: f32| {
        // Seven ribs a side with grooves between them, a twentieth of the body deep.
        let (n, r) = (7, 0.08 * width);
        let step = (width - 2.0 * r) / n as f32;
        let deep = 0.05 * width;
        let mut side = vec![Vec2::new(r, 0.0)];
        for i in 0..n - 1 {
            let x = r + (i as f32 + 0.72) * step;
            side.extend([
                Vec2::new(x, 0.0),
                Vec2::new(x + 0.08 * step, deep),
                Vec2::new(x + 0.48 * step, deep),
                Vec2::new(x + 0.56 * step, 0.0),
            ]);
        }
        side.push(Vec2::new(width - r, 0.0));
        side
    };
    let up = |y: f32| Transform::from_translation(Vec3::Y * y);
    let body = length - flange - cap;
    let top = length / 2.0;
    let mut steel = bevelled(Vec3::new(w, flange, d), 0.12 * flange).moved(up(top - flange / 2.0));
    let thread = 0.06 * w.min(d);
    let edge = 0.075;
    // The pilot of the flange, just proud of it as the shaft leaves it.
    steel.add(&round_bar(0.3 * w.min(d), 0.02 * length, 0.001), up(top));
    let mut black = bevelled(Vec3::new(0.8 * w, cap, 0.8 * d), 0.1 * cap).moved(up(-top + cap / 2.0));
    // The connectors: a socket on top each, a plug leaning back out of it.
    for (along, r) in [(-0.17, 0.085), (0.02, 0.07)] {
        let base = Vec3::new(0.0, along * length - 0.06 * length, 0.43 * d);
        let r = r * w;
        let socket = round_bar(r, 0.13 * d, 0.1 * r);
        black.add(&socket, Transform::from_translation(base).with_rotation(Quat::from_rotation_x(PI / 2.0)));
    }
    let bolt_at = corners(Vec3::X * (0.5 - edge) * w, Vec3::Z * (0.5 - edge) * d).map(|p| p + Vec3::Y * (top - flange));
    let pieces = [
        (Skin::Body, extruded(&section(bw, bd, fin), body).moved(up(-top + cap + body / 2.0))),
        (Skin::Steel, steel),
        (Skin::Black, black),
        (Skin::Bolt, bolts(thread, Vec3::NEG_Y, bolt_at)),
    ];
    pieces.map(|(skin, solid)| (skin, solid.moved(Transform::from_rotation(turn)))).to_vec()
}

/// A motor in a cylinder about y, its flange at the end `up` says (1 the top, -1 the bottom): ribs along the body, a
/// flange as wide as the cylinder, a black cap and a connector on its side.
pub fn round_motor(radius: f32, length: f32, up: f32) -> Pieces {
    let (r, top) = (0.88 * radius, length / 2.0);
    let (flange, cap) = (0.1 * length, 0.16 * length);
    let ribs = 28;
    let outline: Vec<Vec2> = (0..ribs)
        .flat_map(|i| {
            [(0.0, 1.0), (0.55, 1.0), (0.62, 0.94), (0.93, 0.94)]
                .map(|(f, k)| Vec2::from_angle(TAU * (i as f32 + f) / ribs as f32) * r * k)
        })
        .collect();
    let at = |y: f32| Transform::from_translation(Vec3::Y * y);
    let body = length - flange - cap;
    let ring = (0..6).map(|i| Quat::from_rotation_y(TAU * i as f32 / 6.0) * Vec3::X * 0.93 * radius);
    let thread = 0.05 * radius;
    let mut black = round_bar(0.94 * r, cap, 0.1 * cap).moved(at(-top + cap / 2.0));
    black.add(
        &round_bar(0.16 * radius, 0.2 * radius, 0.01 * radius),
        Transform::from_xyz(0.0, -top + cap + 0.15 * body, 0.89 * radius)
            .with_rotation(Quat::from_rotation_x(PI / 2.0)),
    );
    let pieces = [
        (Skin::Body, extruded(&outline, body).moved(at(-top + cap + body / 2.0))),
        (Skin::Steel, round_bar(radius, flange, 0.1 * flange).moved(at(top - flange / 2.0))),
        (Skin::Black, black),
        (Skin::Bolt, bolts(thread, Vec3::NEG_Y, ring.map(|p| p + Vec3::Y * (top - flange)))),
    ];
    let turn = if up < 0.0 { Quat::from_rotation_x(PI) } else { Quat::IDENTITY };
    pieces.map(|(skin, solid)| (skin, solid.moved(Transform::from_rotation(turn)))).to_vec()
}

/// A planetary gearbox in a cylinder about y: a stepped housing with a ring gear's groove, bolted at both ends.
pub fn gearbox(radius: f32, length: f32) -> Pieces {
    let (r, h) = (radius, length / 2.0);
    let b = 0.04 * r;
    let housing = turned(&[
        [0.0, -h],
        [r - b, -h],
        [r, -h + b],
        [r, -0.62 * h],
        [0.93 * r, -0.6 * h],
        [0.93 * r, -0.05 * h],
        [0.96 * r, 0.0],
        [0.96 * r, 0.5 * h],
        [r, 0.54 * h],
        [r, h - b],
        [r - b, h],
        [0.0, h],
    ]);
    let ring = |y: f32| {
        (0..8).map(move |i| Quat::from_rotation_y(TAU * i as f32 / 8.0) * Vec3::X * 0.8 * radius + Vec3::Y * y)
    };
    let mut heads = bolts(0.09 * r, Vec3::Y, ring(h));
    heads.add(&bolts(0.09 * r, Vec3::NEG_Y, ring(-h)), Transform::IDENTITY);
    vec![(Skin::Body, housing), (Skin::Bolt, heads)]
}

/// How many teeth a pulley has whose belt runs at `radius` and has its teeth `pitch` apart.
pub fn teeth(radius: f32, pitch: f32) -> usize {
    (TAU * radius / pitch).round().max(6.0) as usize
}

/// Where the middle of a pulley's gap is, as a share of a tooth from the tooth's start.
pub const GAP: f32 = 0.725;

/// How far out a pulley's teeth and the ground between them stand.
pub fn tooth(radius: f32) -> (f32, f32) {
    (radius - 0.0006, radius - 0.0024_f32.min(0.2 * radius))
}

/// A toothed pulley about y: `radius` to where the belt runs, with a flange either side that holds the belt.
pub fn pulley(radius: f32, length: f32, pitch: f32) -> Pieces {
    let teeth = teeth(radius, pitch);
    let (outer, inner) = tooth(radius);
    let gear: Vec<Vec2> = (0..teeth)
        .flat_map(|i| {
            [(0.0, outer), (0.45, outer), (0.55, inner), (0.9, inner)]
                .map(|(f, r)| Vec2::from_angle(TAU * (i as f32 + f) / teeth as f32) * r)
        })
        .collect();
    vec![(Skin::Body, wheel(radius, length, extruded(&gear, 0.84 * length)))]
}

/// `body` between a pulley's two flanges.
pub fn wheel(radius: f32, length: f32, mut body: Solid) -> Solid {
    let (rim, h) = (radius + 0.0035_f32.min(0.15 * radius), length / 2.0);
    let wall = 0.08 * length;
    // A dish in either face, down to the hub.
    let flange = turned(&[
        [0.0, -0.5 * wall],
        [rim - 0.3 * wall, -0.5 * wall],
        [rim, 0.0],
        [rim - 0.3 * wall, 0.5 * wall],
        [0.8 * radius, 0.5 * wall],
        [0.76 * radius, 0.0],
        [0.42 * radius, 0.0],
        [0.4 * radius, 0.6 * wall],
        [0.0, 0.6 * wall],
    ]);
    body.add(&flange, Transform::from_translation(Vec3::Y * (h - 0.6 * wall)));
    let below = Transform::from_translation(Vec3::NEG_Y * (h - 0.6 * wall)).with_rotation(Quat::from_rotation_x(PI));
    body.add(&flange, below);
    body
}

/// A guide rail in the box of `size` along its longest edge: waisted on its narrow sides, with the holes of its bolts.
pub fn rail(size: Vec3) -> Pieces {
    let size = size.abs();
    let axis = longest(size);
    let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
    // Seen along the rail: the wide faces above and below, the waist left and right.
    let (wide, high) = if size[u] >= size[v] { (u, v) } else { (v, u) };
    let (w, h, length) = (size[wide], size[high], size[axis]);
    let (cut, bevel) = (0.16 * w.min(2.0 * h), 0.06 * w.min(h));
    let half = [
        [w / 2.0 - bevel, -h / 2.0],
        [w / 2.0, -h / 2.0 + bevel],
        [w / 2.0, -0.2 * h],
        [w / 2.0 - cut, -0.05 * h],
        [w / 2.0 - cut, 0.05 * h],
        [w / 2.0, 0.2 * h],
        [w / 2.0, h / 2.0 - bevel],
        [w / 2.0 - bevel, h / 2.0],
    ];
    let outline: Vec<Vec2> = half.into_iter().chain(half.map(|[x, y]| [-x, -y])).map(Vec2::from).collect();
    let axes = [axis, wide].map(|i| Vec3::AXES[i]);
    // y to the rail's length and x to its wide side.
    let turn = Quat::from_mat3(&Mat3::from_cols(axes[1], axes[0], axes[1].cross(axes[0])));
    let every = (4.0 * w).clamp(0.04, 0.12).max(length / 40.0);
    let count = (length / every).floor().max(1.0) as usize;
    let mut holes = Solid::new(Vec3::Z);
    let hole = turned(&[[0.24 * w, 0.0], [0.22 * w, 0.0004], [0.14 * w, 0.0002], [0.0, 0.0002]]);
    for i in 0..count {
        let y = (i as f32 - (count - 1) as f32 / 2.0) * every;
        for s in [1.0, -1.0] {
            let face = Transform::from_xyz(0.0, y, s * h / 2.0).with_rotation(Quat::from_rotation_x(s * PI / 2.0));
            holes.add(&hole, face);
        }
    }
    let place = Transform::from_rotation(turn);
    vec![(Skin::Body, extruded(&outline, length).moved(place)), (Skin::Bolt, holes.moved(place))]
}

/// A thin tube about y with a ball joint at each end.
pub fn jointed_rod(radius: f32, length: f32) -> Pieces {
    let end = (1.7 * radius).min(0.2 * length);
    let sleeve = round_bar(1.18 * radius, (5.0 * radius).min(0.15 * length), 0.2 * radius);
    let mut steel = Solid::new(Vec3::Y);
    for s in [1.0, -1.0] {
        steel.add(&ball(end), Transform::from_translation(Vec3::Y * s * length / 2.0));
        steel.add(&sleeve, Transform::from_translation(Vec3::Y * s * (length / 2.0 - 1.2 * end - 2.0 * radius)));
    }
    vec![(Skin::Body, round_bar(radius, length, 0.1 * radius)), (Skin::Steel, steel)]
}

/// An arrow from the origin along y, its shaft `r` thick (half).
pub fn straight_arrow(length: f32, r: f32) -> Solid {
    let head = (6.0 * r).min(0.6 * length);
    turned(&[[0.0, 0.0], [r, 0.0], [r, length - head], [0.4 * head, length - head], [0.0, length]])
}

/// An arrow bent round y at `radius`, over the angle `sweep` (its sign the way round), its shaft `r` thick (half).
pub fn bent_arrow(radius: f32, r: f32, sweep: f32) -> Solid {
    let (n, m) = ((sweep.abs() * 10.0).ceil() as usize + 1, 10);
    let mut solid = Solid::new(Vec3::Y);
    let out = |a: f32| Quat::from_rotation_y(a) * Vec3::X;
    let at = |i: usize, j: usize| {
        let (a, b) = (sweep * i as f32 / n as f32, TAU * j as f32 / m as f32);
        let normal = out(a) * b.cos() + Vec3::Y * b.sin();
        (out(a) * radius + normal * r, normal)
    };
    for i in 0..n {
        for j in 0..m {
            let mut corners = [at(i, j), at(i, j + 1), at(i + 1, j + 1), at(i + 1, j)];
            if sweep > 0.0 {
                corners.reverse();
            }
            solid.quad(corners.map(|c| c.0), corners.map(|c| c.1));
        }
    }
    let along = |a: f32| Quat::from_rotation_y(a) * Vec3::NEG_Z * sweep.signum();
    let end = Quat::from_rotation_arc(Vec3::Y, along(sweep));
    solid.add(&straight_arrow(6.0 * r, r), Transform::from_translation(out(sweep) * radius).with_rotation(end));
    let start = Quat::from_rotation_arc(Vec3::Y, -along(0.0));
    solid.add(&turned(&[[r, 0.0], [0.0, 0.0]]), Transform::from_translation(out(0.0) * radius).with_rotation(start));
    solid
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every triangle of every kind of part faces the way its vertices' normals point, which is outwards (made by hand, a
    /// face would otherwise be drawn inside out), and no part reaches further out of the size the scene gives it than the
    /// little that stands on its faces (a bolt's head, a pulley's rim, a rod's ball).
    #[test]
    fn the_drawn_meshes_face_outwards_and_keep_their_size() {
        let size = Vec3::new(0.08, 0.05, 0.14);
        let up = Vec3::Y * 0.1;
        let parts: Vec<(&str, Pieces, Vec3, f32)> = vec![
            ("box", vec![(Skin::Body, bevelled(size, 0.003))], size, 0.0),
            ("bolted", bolted(size), size, 0.007),
            ("profile", vec![(Skin::Body, profile(0.08, 1.0, 0.04))], Vec3::new(0.08, 1.0, 0.04), 0.0),
            ("motor", square_motor(size, Vec3::Z), size, 0.005),
            ("motor the other way", square_motor(size, Vec3::NEG_Z), size, 0.005),
            ("round motor", round_motor(0.05, 0.1, -1.0), Vec3::splat(0.1), 0.003),
            ("gearbox", gearbox(0.05, 0.1), Vec3::splat(0.1), 0.004),
            ("pulley", pulley(0.03, 0.03, 0.005), Vec3::new(0.06, 0.03, 0.06), 0.004),
            ("rail", rail(Vec3::new(0.02, 0.8, 0.015)), Vec3::new(0.02, 0.8, 0.015), 0.001),
            ("rod", jointed_rod(0.006, 0.4), Vec3::new(0.012, 0.4, 0.012), 0.011),
            ("bar", vec![(Skin::Body, round_bar(0.02, 0.1, 0.002))], Vec3::new(0.04, 0.1, 0.04), 0.0),
            ("ball", vec![(Skin::Body, ball(0.05))], up, 0.06),
            ("arrow", vec![(Skin::Body, straight_arrow(0.1, 0.004))], up * 2.0, 0.02),
            ("bent", vec![(Skin::Body, bent_arrow(0.05, 0.004, 4.0))], Vec3::splat(0.1), 0.02),
            ("bent back", vec![(Skin::Body, bent_arrow(0.05, 0.004, -4.0))], Vec3::splat(0.1), 0.02),
        ];
        for (name, pieces, size, over) in parts {
            for (skin, solid) in &pieces {
                let points: Vec<(Vec3, Vec3)> = solid.points().collect();
                assert!(!points.is_empty(), "{name} {skin:?}");
                for (p, n) in &points {
                    let out = (p.abs() - size / 2.0).max_element();
                    assert!(out <= over + 1e-5, "{name} {skin:?}: {p} is {out} m outside {size}");
                    assert!((n.length() - 1.0).abs() < 1e-3, "{name} {skin:?}: normal {n}");
                }
                for t in solid.triangles() {
                    let [a, b, c] = t.map(|i| points[i]);
                    let face = (b.0 - a.0).cross(c.0 - a.0);
                    let out = a.1 + b.1 + c.1;
                    assert!(face.length() < 1e-10 || face.dot(out) > 0.0, "{name} {skin:?}: a face is inside out");
                }
            }
        }
    }

    /// By hand: a box is closed when the signed volumes of its triangles' tetrahedra to the origin add up to its volume.
    /// A 0.08 x 0.05 x 0.14 m box is 5.6e-4 m^3, of which bevels of 1 mm on the twelve edges take
    /// 4 (0.08 + 0.05 + 0.14) x 0.001^2 / 2 = 5.4e-7 m^3. A 40 x 40 mm profile is a square less its four slots: open and
    /// closed at both ends alike, so its volume is its section's area times its length.
    #[test]
    fn the_solids_are_closed() {
        let volume = |solid: &Solid| -> f32 {
            let p: Vec<Vec3> = solid.points().map(|(p, _)| p).collect();
            solid.triangles().map(|[a, b, c]| p[a].dot(p[b].cross(p[c])) / 6.0).sum()
        };
        let got = volume(&bevelled(Vec3::new(0.08, 0.05, 0.14), 0.001));
        assert!((got - (5.6e-4 - 5.4e-7)).abs() < 1e-8, "{got}");
        let outline = section(0.04, 0.04, |w| slotted_side(w, 0.04, 0.0016));
        let area: f32 = (0..outline.len()).map(|i| outline[i].perp_dot(outline[(i + 1) % outline.len()]) / 2.0).sum();
        // The square is 1.6e-3 m^2, the slots take under a third of it.
        assert!(area > 1.6e-3 * 2.0 / 3.0 && area < 1.6e-3, "{area}");
        let got = volume(&profile(0.04, 0.5, 0.04));
        assert!((got - area * 0.5).abs() < 1e-7, "{got} against {}", area * 0.5);
    }

    /// The two edges a turned part's skin is closed at lie apart by rounding. A section right through them, as the one the
    /// app begins with is, finds the whole face all the same, the bar's length times its width, however the rounding of the
    /// part's place falls.
    #[test]
    fn a_section_through_the_seam_finds_the_whole_face() {
        let bar = round_bar(0.05, 0.6, 0.0);
        let corners = |t: &[u32; 3]| t.map(|i| Vec3::from(bar.position[i as usize]));
        for (x, y, at) in (0..1331).map(|k| (k % 11 - 5, k / 11 % 11 - 5, k / 121 - 5)) {
            let way = Vec3::new(x as f32 * 3e-9, y as f32 * 3e-9, 1.0);
            let face = sim_app::slice::slice(bar.index.as_chunks().0.iter().map(corners), way, at as f32 * 2e-9);
            let area: f32 = face.iter().map(|[a, b, c]| (b - a).cross(c - a).dot(way) / 2.0).sum();
            assert!((area - 0.06).abs() < 1e-4, "{x} {y} {at}: {area}");
        }
    }
}
