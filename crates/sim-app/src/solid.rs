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
    /// The tape, strap or print round a load, in one colour on every load, so that what a machine handles is known at once.
    Strap,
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
    /// Of a line swept (`sweep`), whose strips each have their own colour; else none.
    color: Vec<[f32; 4]>,
    index: Vec<u32>,
    /// The direction the surface is brushed in: along a bar.
    grain: Vec3,
}

impl Solid {
    pub fn new(grain: Vec3) -> Self {
        let (position, normal, uv, tangent) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        Self { position, normal, uv, tangent, color: Vec::new(), index: Vec::new(), grain }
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

    /// A vertex with a colour of its own, of a body whose every vertex has one; and triangles between such.
    pub fn coloured(&mut self, p: Vec3, n: Vec3, [r, g, b]: [f32; 3]) -> u32 {
        self.color.push([r, g, b, 1.0]);
        self.brushed(p, n)
    }

    pub fn join(&mut self, corners: [u32; 6]) {
        self.index.extend(corners);
    }

    /// A flat pane from corner to corner, `size` wide and high, its picture in metres from its low left one.
    pub fn pane(&mut self, p: [Vec3; 4], size: Vec2) {
        let along = (p[1] - p[0]).normalize_or(Vec3::X);
        let n = along.cross(p[3] - p[0]).normalize_or(Vec3::Y);
        let uv = [[0.0, 0.0], [size.x, 0.0], [size.x, size.y], [0.0, size.y]];
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| self.vertex(p[i], n, uv[i], along));
        self.join([a, b, c, a, c, d]);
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
        self.color.extend(&other.color);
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

    /// Allocated vertex and index buffer capacity retained by a mesh.
    pub fn bytes(&self) -> usize {
        fn allocated<T>(v: &Vec<T>) -> usize {
            v.capacity() * size_of::<T>()
        }
        allocated(&self.position)
            + allocated(&self.normal)
            + allocated(&self.uv)
            + allocated(&self.tangent)
            + allocated(&self.color)
            + allocated(&self.index)
    }

    pub fn mesh(self) -> Mesh {
        let mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.position)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.normal)
            .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, self.uv)
            .with_inserted_attribute(Mesh::ATTRIBUTE_TANGENT, self.tangent)
            .with_inserted_indices(Indices::U32(self.index));
        if self.color.is_empty() { mesh } else { mesh.with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, self.color) }
    }

    /// A round line, `radius` thick (half), through the rings of `way`, each strip between two of them in its colour. Its
    /// ends are closed.
    pub fn sweep(&mut self, way: &[Ring], radius: f32, sides: usize) {
        let Some(first) = way.first() else { return };
        let mut across = first.along.any_orthonormal_vector();
        let (mut before, mut long) = (first, 0.0);
        let mut last = 0;
        for (i, ring) in way.iter().enumerate() {
            // Carried on without a twist.
            across = (Quat::from_rotation_arc(before.along, ring.along) * across).reject_from(ring.along).normalize();
            long += ring.at.distance(before.at);
            before = ring;
            let (up, start) = (ring.along.cross(across), self.position.len() as u32);
            for k in 0..=sides {
                let a = TAU * k as f32 / sides as f32;
                let out = across * a.cos() + up * a.sin();
                self.vertex(ring.at + out * radius, out, [long, a * radius], ring.along);
                self.color.push(ring.color);
            }
            if i > 0 {
                for k in 0..sides as u32 {
                    let (a, b) = (last + k, start + k);
                    self.index.extend([a, a + 1, b, b, a + 1, b + 1]);
                }
            }
            last = start;
        }
        for (ring, way) in [(first, -1.0), (before, 1.0)] {
            let n = ring.along * way;
            let u = n.any_orthonormal_vector();
            let v = n.cross(u);
            let middle = self.vertex(ring.at, n, [0.0; 2], u);
            self.color.push(ring.color);
            for k in 0..=sides {
                let a = TAU * k as f32 / sides as f32;
                self.vertex(ring.at + (u * a.cos() + v * a.sin()) * radius, n, [a * radius, 0.0], u);
                self.color.push(ring.color);
            }
            (0..sides as u32).for_each(|k| self.index.extend([middle, middle + 1 + k, middle + 2 + k]));
        }
    }
}

/// A place a line is swept through: where, which way it goes there, and the colour of the strip from there on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ring {
    pub at: Vec3,
    pub along: Vec3,
    pub color: [f32; 4],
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

/// A stacking tote of plastic in the box of `size`, y up: its body a little narrower than its rim, two ribs on each side, its
/// lid sunk into the rim. With `angles` it stands on two steel angles in a rack, the lowest part of the box
/// (`UNDER_TOTE`), between which a fork reaches under it.
pub fn tote(size: Vec3, angles: bool) -> Pieces {
    let foot = if angles { UNDER_TOTE * size.y } else { 0.0 };
    let (tall, middle) = (size.y - foot, foot / 2.0);
    let mut body = Solid::new(Vec3::X);
    let mut put = |size: Vec3, at: Vec3| {
        body.add(&bevelled(size, bevel_of(size)), Transform::from_translation(at + Vec3::Y * middle));
    };
    let rim = 0.16 * tall;
    put(Vec3::new(0.93 * size.x, 0.97 * tall, 0.95 * size.z), Vec3::NEG_Y * 0.015 * tall);
    let (wide, thick) = (Vec3::new(size.x, rim, size.z), 0.05 * size.x);
    for (axis, across) in [(0, 2), (2, 0)] {
        for side in [-1.0, 1.0] {
            let mut bar = wide;
            bar[axis] = thick;
            let mut at = Vec3::Y * (tall - rim) / 2.0;
            at[axis] = side * (wide[axis] - thick) / 2.0;
            put(bar, at);
            for by in [-0.22, 0.22] {
                let mut rib = Vec3::new(0.0, tall - rim, 0.0);
                (rib[axis], rib[across]) = (thick, 0.05 * size.x);
                let mut at = Vec3::Y * -rim / 2.0;
                (at[axis], at[across]) = (side * (0.985 * wide[axis] - thick) / 2.0, by * wide[across]);
                put(rib, at);
            }
        }
    }
    let mut all = vec![(Skin::Body, body)];
    if angles {
        let mut steel = Solid::new(Vec3::Z);
        for side in [-1.0, 1.0] {
            let at = Vec3::new(side * 0.45 * size.x, (foot - size.y) / 2.0, 0.0);
            steel.add(&bevelled(Vec3::new(0.075 * size.x, foot, size.z), 1e-3), Transform::from_translation(at));
        }
        all.push((Skin::Steel, steel));
    }
    all
}

/// How much of its box's height the angles under a tote take: 85 of 405 mm.
const UNDER_TOTE: f32 = 0.21;

/// How far the straight side of a turned part's outline may lie inside its circle, m: less than a pixel from 10 cm away.
const CHORD: f32 = 4e-5;

/// How many sides a turned part of this radius gets: a chord of n sides lies r (1 - cos(pi / n)) inside its circle.
pub fn sides(radius: f32) -> usize {
    let n = PI / (1.0 - (CHORD / radius.max(1e-6)).min(0.5)).acos();
    (n.ceil() as usize).next_multiple_of(4).clamp(12, 192)
}

/// A turned part about y: `outline` from the bottom's middle to the top's as (radius, height), each piece of it a cone,
/// a cylinder or a flat ring. Its grain runs round it, as the tool leaves it.
pub fn turned(outline: &[[f32; 2]]) -> Solid {
    let widest = outline.iter().map(|p| p[0]).fold(0.0, f32::max);
    turned_by(outline, widest, sides(widest))
}

/// `turned` with `n` sides, its widest radius given.
fn turned_by(outline: &[[f32; 2]], widest: f32, n: usize) -> Solid {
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
/// the profile above it): a T-slot in the middle of each `module` of it, its corners rounded. The proportions are those of
/// slot 8 on the module 40: 8.2 mm open, 20 mm wide inside behind lips of 4.5 mm, 12.25 mm deep.
fn slotted_side(width: f32, module: f32, corner: f32) -> Vec<Vec2> {
    let count = (width / module).round().max(1.0) as usize;
    let step = width / count as f32;
    // A quarter of the circle at either corner belongs to each side: the half of it next to this one.
    let round = |a: f32| Vec2::new(corner * (1.0 - a.sin()), corner * (1.0 - a.cos()));
    let mut side = vec![round(PI / 4.0), round(PI / 8.0), Vec2::new(corner, 0.0)];
    for i in 0..count {
        let middle = (i as f32 + 0.5) * step;
        let [open, inner, floor] = [0.1025, 0.25, 0.115].map(|f| f * module);
        let [lip, wall, depth] = [0.1125, 0.17, 0.306].map(|f| f * module);
        let half = [[open, 0.0], [open, lip], [inner, lip], [inner, wall], [floor, depth]];
        side.extend(half.map(|[x, y]| Vec2::new(middle - x, y)));
        side.extend(half.into_iter().rev().map(|[x, y]| Vec2::new(middle + x, y)));
    }
    side.push(Vec2::new(width - corner, 0.0));
    let last = round(PI / 8.0);
    side.push(Vec2::new(width - last.x, last.y));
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

/// An aluminium profile along y with T-slots on every side, a black cap in either end.
pub fn profile(w: f32, length: f32, d: f32) -> Pieces {
    let module = w.min(d);
    let cap = (0.06 * module).min(0.1 * length);
    let slots = section(w, d, |width| slotted_side(width, module, 0.075 * module));
    let mut caps = Solid::new(Vec3::Y);
    for s in [0.5, -0.5] {
        let plate = extruded(&section(w, d, |width| plain_side(width, 0.075 * module)), cap);
        caps.add(&plate, Transform::from_translation(Vec3::Y * s * (length - cap)));
    }
    vec![(Skin::Body, extruded(&slots, length - 2.0 * cap)), (Skin::Black, caps)]
}

/// One side of a plain section with rounded corners, as `slotted_side` has its own.
fn plain_side(width: f32, corner: f32) -> Vec<Vec2> {
    let round = |a: f32| Vec2::new(corner * (1.0 - a.sin()), corner * (1.0 - a.cos()));
    let [a, b, last] = [PI / 4.0, PI / 8.0, PI / 8.0].map(round);
    vec![a, b, Vec2::new(corner, 0.0), Vec2::new(width - corner, 0.0), Vec2::new(width - last.x, last.y)]
}

/// A hollow section of steel along y, its corners rounded as they are rolled: a tenth of its narrow side.
pub fn hollow(w: f32, length: f32, d: f32) -> Solid {
    extruded(&section(w, d, |width| plain_side(width, 0.1 * w.min(d))), length)
}

/// `solid` along y with its ends cut to a mitre: at the upper (1) or the lower end (-1), towards where the bar it meets
/// there goes, across which it is `wide`.
pub fn mitred(mut solid: Solid, length: f32, cuts: &[(f32, Vec3)], wide: f32) -> Solid {
    for p in &mut solid.position {
        let own = Vec3::from(*p);
        for (end, towards) in cuts {
            if own.y * end > length / 4.0 {
                p[1] -= end * (own.dot(*towards) + wide / 2.0);
            }
        }
    }
    solid
}

/// The bead of a weld along y, `thick` (half), rippled as the welder lays it.
pub fn bead(length: f32, thick: f32) -> Solid {
    let n = 2 * (length / (1.6 * thick)).ceil().max(1.0) as usize;
    let outline: Vec<[f32; 2]> =
        (0..=n).map(|i| [thick * [0.82, 1.0][i % 2], length * (i as f32 / n as f32 - 0.5)]).collect();
    turned_by(&outline, thick, 10)
}

/// A rib in a corner: `out` along x and `up` along -z, `thick` along y, its sharp ends cut and the corner itself left open
/// for the weld.
pub fn gusset(out: f32, up: f32, thick: f32) -> Solid {
    let (a, b, c) = (0.14 * out, 0.14 * up, 0.12 * out.min(up));
    let outline = [[c, 0.0], [out, 0.0], [out, b], [a, up], [0.0, up], [0.0, c]];
    extruded(&outline.map(Vec2::from), thick)
}

/// The angle that holds two profiles, in the corner as `gusset`: two legs with a cap screw each between two ribs.
pub fn angle(leg: f32, wide: f32) -> Pieces {
    let (t, rib) = (0.13 * leg, 0.09 * wide);
    let mut body = extruded(&[[0.0, 0.0], [leg, 0.0], [leg, t], [t, t], [t, leg], [0.0, leg]].map(Vec2::from), wide);
    for s in [0.5, -0.5] {
        let side = extruded(&[[t, t], [0.96 * leg, t], [t, 0.96 * leg]].map(Vec2::from), rib);
        body.add(&side, Transform::from_translation(Vec3::Y * s * (wide - rib)));
    }
    let thread = (0.2 * leg).min(0.3 * wide);
    let mut heads = bolts(thread, Vec3::NEG_Z, [Vec3::new(0.62 * leg, 0.0, -t)]);
    heads.add(&bolts(thread, Vec3::X, [Vec3::new(t, 0.0, -0.62 * leg)]), Transform::IDENTITY);
    vec![(Skin::Steel, body), (Skin::Bolt, heads)]
}

/// An anchor bolt out of the floor through a base plate, standing on the plate along y: washer, nut and the stud's end, in
/// the proportions of ISO 7089 and ISO 4032 (twice and 1.5 times the thread wide, 0.15 and 0.8 of it high).
pub fn anchor(thread: f32) -> Solid {
    let up = |y: f32| Transform::from_translation(Vec3::Y * y * thread);
    let mut all = round_bar(thread, 0.15 * thread, 0.02 * thread).moved(up(0.075));
    all.add(&extruded(&nut(1.5 * thread, 6), 0.8 * thread), up(0.55));
    all.add(&round_bar(0.5 * thread, 0.5 * thread, 0.08 * thread), up(1.2));
    all
}

/// A cap screw's head with its hexagon socket, standing on the origin along y, in the proportions of DIN 7984: 1.5 times the
/// thread's diameter wide, 0.6 of it high.
fn bolt(thread: f32) -> Solid {
    const N: usize = 18;
    let (r, h, key) = (0.75 * thread, 0.6 * thread, 0.35 * thread);
    let mut head = turned_by(&[[r, 0.0], [r, h * 0.85], [r * 0.9, h]], r, N);
    let at = |k: usize, r: f32, y: f32| Quat::from_rotation_y(TAU * k as f32 / N as f32) * (Vec3::X * r) + Vec3::Y * y;
    // The hexagon as wide across its flats as twice `key`.
    let flat = |k: usize| key / ((k % 3) as f32 * TAU / N as f32 - PI / 6.0).cos();
    for k in 0..N {
        let j = k + 1;
        let [a, b] = [k, j].map(|k| at(k, r * 0.9, h));
        let [c, d] = [at(k, flat(k), h), at(j, flat(j), h)];
        head.quad([a, b, d, c], [Vec3::Y; 4]);
        let [e, f] = [c, d].map(|p| p - Vec3::Y * 0.6 * h);
        let inwards = (d - c).cross(Vec3::Y).normalize();
        let inwards = if inwards.dot(c) > 0.0 { -inwards } else { inwards };
        head.quad([c, d, f, e], [inwards; 4]);
        head.triangle([e, f, Vec3::Y * 0.4 * h], [Vec3::Y; 3]);
    }
    head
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
/// with bolts, black encoder cap and, where the scene's cable begins (`sim_core::draw::Motor::plug`), its connector: one
/// cable for power and encoder.
pub fn square_motor(size: Vec3, towards: Vec3) -> Pieces {
    let axis = longest(towards.abs());
    let turn = upright(towards);
    // The box's edges as the upright motor has them.
    let own = (turn.inverse() * size.abs()).abs();
    let (w, length, d) = (own.x, size[axis].abs(), own.z);
    let (flange, cap) = (0.09 * length.min(2.0 * w), 0.1 * length);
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
    let black = bevelled(Vec3::new(0.8 * w, cap, 0.8 * d), 0.1 * cap).moved(up(-top + cap / 2.0));
    let socket = 0.09 * d;
    let r = (0.1 * w).min(0.13 * length);
    let turned_up = Quat::from_rotation_x(PI / 2.0);
    let on_top = Transform::from_xyz(0.0, -0.36 * length, 0.5 * (d - socket)).with_rotation(turned_up);
    steel.add(&round_bar(r, socket, 0.1 * r), on_top);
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

/// The section of a casting `1` wide: a square with well rounded corners, counter-clockwise in x and z as `extruded` has it, and
/// the way its skin looks there.
fn cast_section() -> Vec<(Vec2, Vec2)> {
    const CORNER: f32 = 0.34;
    (0..4)
        .flat_map(|side| {
            let turn = Vec2::from_angle(TAU * side as f32 / 4.0);
            (0..=6).map(move |k| {
                let out = Vec2::from_angle(PI / 2.0 * k as f32 / 6.0);
                (turn.rotate(Vec2::splat(0.5 - CORNER) + out * CORNER), turn.rotate(out))
            })
        })
        .collect()
}

/// A robot's link along y, cast as a hollow beam as wide as `size.x` in its middle: it widens by a quarter towards the joints
/// at its ends, has a raised cover on two sides, screwed on, and goes round the joint at those of its ends that are `round`. Of
/// a link drawn in pieces, the one from the share `piece[0]` to `piece[1]` of it.
pub fn casting(size: Vec3, piece: [f32; 2], round: [bool; 2]) -> Pieces {
    let (w, [from, to]) = (size.x, piece);
    let whole = size.y / (to - from).max(1e-3);
    // How wide it is at the share `u`, and how fast that changes along it.
    let reach = (0.9 * w).min(0.32 * whole) / whole;
    let wide = |u: f32| {
        let near = (1.0 - u.min(1.0 - u) / reach).clamp(0.0, 1.0);
        w * (1.0 + 0.25 * near * near * (3.0 - 2.0 * near))
    };
    let mut cuts: Vec<f32> = (0..=8).flat_map(|k| [reach * k as f32 / 8.0, 1.0 - reach * k as f32 / 8.0]).collect();
    cuts.extend([from, to]);
    cuts.retain(|u| (from..=to).contains(u));
    cuts.sort_by(f32::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-5);
    let ring = cast_section();
    // Each cut's height, how wide it is there and how fast that grows with the height.
    let mut cuts: Vec<[f32; 3]> = cuts
        .into_iter()
        .map(|u| [(u - 0.5 * (from + to)) * whole, wide(u), (wide(u + 1e-3) - wide(u - 1e-3)) / (2e-3 * whole)])
        .collect();
    // The dome round a joint, half as far beyond its axis as the link is wide.
    let dome = |s: f32, [y, wide, _]: [f32; 3]| {
        (1..=6).map(move |k| {
            let (sin, cos) = (1.4 * k as f32 / 6.0).sin_cos();
            [y + s * 0.5 * w * sin, wide * (0.4 + 0.6 * cos), -s * 0.6 * wide * sin / (0.5 * w * cos)]
        })
    };
    if round[1] && to == 1.0 {
        cuts.extend(dome(1.0, cuts[cuts.len() - 1]));
    }
    if round[0] && from == 0.0 {
        cuts.splice(0..0, dome(-1.0, cuts[0]).collect::<Vec<_>>().into_iter().rev());
    }
    let mut body = Solid::new(Vec3::Y);
    let point = |[y, wide, grows]: [f32; 3], k: usize| {
        let (p, n) = ring[k % ring.len()];
        let (slope, p) = (grows * p.dot(n), p * wide);
        (Vec3::new(p.x, y, -p.y), Vec3::new(n.x, -slope, -n.y).normalize())
    };
    for pair in cuts.windows(2) {
        for k in 0..ring.len() {
            let corners = [point(pair[0], k), point(pair[0], k + 1), point(pair[1], k + 1), point(pair[1], k)];
            body.quad(corners.map(|c| c.0), corners.map(|c| c.1));
        }
    }
    for (cut, s) in [(cuts[0], -1.0f32), (cuts[cuts.len() - 1], 1.0)] {
        for k in 0..ring.len() {
            let [a, b] = [k, k + 1].map(|k| point(cut, k).0);
            let (a, b) = if s > 0.0 { (a, b) } else { (b, a) };
            body.triangle([a, b, Vec3::Y * cut[0]], [Vec3::Y * s; 3]);
        }
    }
    let mut pieces = vec![(Skin::Body, body)];
    let long = (1.0 - 2.0 * reach) * whole - 0.2 * w;
    if from == 0.0 && to == 1.0 && long > 0.6 * w {
        let (thick, thread) = (0.03 * w, (0.05 * w).clamp(0.002, 0.006));
        let cover = bevelled(Vec3::new(0.6 * w, long, 2.0 * thick), 0.4 * thick);
        let mut heads = Solid::new(Vec3::Y);
        for s in [1.0, -1.0] {
            let face = Vec3::Z * s * w / 2.0;
            pieces[0].1.add(&cover, Transform::from_translation(face));
            let edge = corners(Vec3::X * (0.3 * w - 1.6 * thread), Vec3::Y * (0.5 * long - 1.6 * thread));
            heads.add(&bolts(thread, Vec3::Z * s, edge.map(|p| p + face + Vec3::Z * s * thick)), Transform::IDENTITY);
        }
        pieces.push((Skin::Bolt, heads));
    }
    pieces
}

/// A robot's tool flange in the box of `size`, its tool side up along y: a neck out of the wrist and the round plate with the
/// bolt circle and the pilot of ISO 9409-1, whose size 50 is 63 mm across with four M6 on 50 mm.
pub fn flange(size: Vec3) -> Pieces {
    let (r, h) = (0.5 * size.x.min(size.z), 0.5 * size.y);
    let plate = 0.3 * h;
    let body = turned(&[
        [0.0, -h],
        [0.86 * r, -h],
        [0.8 * r, -0.2 * h],
        [0.72 * r, h - 2.2 * plate],
        [0.72 * r, h - plate],
        [0.0, h - plate],
    ]);
    let steel = turned(&[
        [0.0, h - plate],
        [r, h - plate],
        [r, h - 0.1 * plate],
        [0.96 * r, h],
        [0.5 * r, h],
        [0.5 * r, h - 0.3 * plate],
        [0.0, h - 0.3 * plate],
    ]);
    let ring = (0..4).map(|i| Quat::from_rotation_y(TAU * (i as f32 + 0.5) / 4.0) * Vec3::X * 0.79 * r + Vec3::Y * h);
    vec![(Skin::Body, body), (Skin::Steel, steel), (Skin::Bolt, bolts((0.19 * r).min(0.012), Vec3::Y, ring))]
}

/// What a load is, by its size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Load {
    /// Small and stout: a machined block of metal with a bore in each of its two largest faces.
    Block,
    /// Small and flat: a pouch, sealed at its edges.
    Pouch,
    /// Up to 0.9 m: a carton, taped.
    Carton,
    /// Larger: a crate of boards.
    Crate,
}

impl Load {
    pub fn of(size: Vec3) -> Self {
        let mut s = size.to_array();
        s.sort_by(f32::total_cmp);
        match s {
            [_, _, long] if long > 0.9 => Self::Crate,
            [thin, ..] if thin >= 0.1 => Self::Carton,
            [thin, middle, _] if thin < 0.4 * middle && middle > 0.05 => Self::Pouch,
            _ => Self::Block,
        }
    }
}

/// A strap round a box of `size` in the plane its `across` axis stands on, `wide` and a hair proud of its faces.
fn strap(size: Vec3, across: usize, wide: f32) -> Solid {
    let proud = (0.006 * size.min_element()).clamp(0.0004, 0.002);
    let mut all = Solid::new(Vec3::Y);
    let (u, v) = ((across + 1) % 3, (across + 2) % 3);
    for (thin, long) in [(u, v), (v, u)] {
        for s in [0.5, -0.5] {
            let (mut own, mut at) = (Vec3::ZERO, Vec3::ZERO);
            (own[across], own[thin], own[long]) = (wide, 2.0 * proud, size[long] + 2.0 * proud);
            at[thin] = s * size[thin];
            all.add(&bevelled(own, 0.3 * proud), Transform::from_translation(at));
        }
    }
    all
}

/// The load `kind` in the box of `size`, y up.
pub fn load(kind: Load, size: Vec3) -> Pieces {
    let size = size.abs();
    let across = if size.x >= size.z { 0 } else { 2 };
    match kind {
        Load::Block => {
            let thin = (0..3).fold(0, |best, i| if size[i] < size[best] { i } else { best });
            let (n, r) = (Vec3::AXES[thin], 0.24 * size[(thin + 1) % 3].min(size[(thin + 2) % 3]));
            let deep = 0.2 * r;
            // A turned recess with a dark bore in it, lying on the face.
            let ring = turned(&[
                [1.25 * r, 0.0],
                [1.2 * r, deep * 0.3],
                [r, deep * 0.3],
                [0.96 * r, 0.0002],
                [0.7 * r, 0.0002],
            ]);
            let bore = turned(&[[0.7 * r, 0.0002], [0.0, 0.0002]]);
            let (mut steel, mut dark) = (Solid::new(n), Solid::new(n));
            for s in [1.0, -1.0] {
                let on = Transform::from_translation(n * s * size[thin] / 2.0)
                    .with_rotation(Quat::from_rotation_arc(Vec3::Y, n * s));
                steel.add(&ring, on);
                dark.add(&bore, on);
            }
            let long = longest(size);
            let mut mark = strap(size, long, 0.12 * size[long]);
            // Beside the bore, not over it.
            mark = mark.moved(Transform::from_translation(Vec3::AXES[long] * 0.38 * size[long]));
            vec![
                (Skin::Body, bevelled(size, 0.05 * size.min_element())),
                (Skin::Steel, steel),
                (Skin::Black, dark),
                (Skin::Strap, mark),
            ]
        }
        Load::Pouch => {
            let thin = (0..3).fold(0, |best, i| if size[i] < size[best] { i } else { best });
            let turn = upright(Vec3::AXES[thin]);
            let own = (turn.inverse() * size).abs();
            let (body, print) = (pouch(own, 1.0, 1.0), pouch(own, 1.012, 0.16));
            let turn = Transform::from_rotation(turn);
            vec![(Skin::Body, body.moved(turn)), (Skin::Strap, print.moved(turn))]
        }
        Load::Carton => {
            let mut body = bevelled(size, 0.0015);
            // The two flaps of its top meet along it, under the tape.
            let (mut seam, wide) = (size, 0.12 * size[2 - across].min(0.4));
            (seam.y, seam[2 - across]) = (0.0008, 0.004);
            body.add(&bevelled(seam, 0.0002), Transform::from_translation(Vec3::Y * size.y / 2.0));
            vec![(Skin::Body, body), (Skin::Strap, strap(size, 2 - across, wide))]
        }
        Load::Crate => {
            let board = (0.03 * size.min_element()).clamp(0.008, 0.03);
            let inner = size - Vec3::splat(2.0 * board);
            let mut body = Solid::new(Vec3::X);
            let rows = (size.y / 0.14).round().clamp(2.0, 12.0);
            let step = size.y / rows;
            for (thin, long) in [(0, 2), (2, 0)] {
                for s in [0.5, -0.5] {
                    let side = |row: f32, at: f32, high: f32, long_: f32| {
                        let (mut own, mut place) = (Vec3::ZERO, Vec3::ZERO);
                        (own[thin], own[long], own.y) = (board, long_, high);
                        (place[thin], place[long], place.y) = (s * (size[thin] - board), at, row);
                        (own, place)
                    };
                    let boards = (0..rows as usize)
                        .map(|k| side((k as f32 + 0.5) * step - size.y / 2.0, 0.0, 0.94 * step, size[long]));
                    for (own, place) in boards {
                        body.add(&bevelled(own, 0.1 * board), Transform::from_translation(place));
                    }
                }
            }
            let across_top = (size.x / 0.14).round().clamp(2.0, 12.0);
            let step = size.x / across_top;
            for s in [0.5, -0.5] {
                for k in 0..across_top as usize {
                    let own = Vec3::new(0.94 * step, board, size.z);
                    let at = Vec3::new((k as f32 + 0.5) * step - size.x / 2.0, s * (size.y - board), 0.0);
                    body.add(&bevelled(own, 0.1 * board), Transform::from_translation(at));
                }
            }
            let dark = bevelled(inner, 0.001);
            vec![(Skin::Body, body), (Skin::Black, dark), (Skin::Strap, strap(size, across, 0.05 * size[across]))]
        }
    }
}

/// A filled pouch lying in the box of `size`, y up, sealed flat round its edge; `out` as far as it is thick there and only the
/// middle `share` of its length.
fn pouch(size: Vec3, out: f32, share: f32) -> Solid {
    const N: usize = 14;
    let half = size / 2.0;
    // From -1 to 1 along either edge, close together at the seam.
    let at = |i: usize| (PI * (i as f32 / N as f32 - 0.5)).sin();
    let high = |u: f32, v: f32| {
        let full = (1.0 - u.powi(6)).max(0.0) * (1.0 - v.powi(6)).max(0.0);
        half.y * out * (0.02 + 0.98 / out * full.powf(0.6)).min(1.0)
    };
    let mut all = Solid::new(Vec3::X);
    let along_x = size.x >= size.z;
    for s in [1.0f32, -1.0] {
        let point = |i: usize, j: usize| {
            let (u, v) = (at(i), at(j));
            let (u, v) = if along_x { (u * share, v) } else { (u, v * share) };
            let e = 1e-3;
            let slope = |a: f32, b: f32, c: f32, d: f32, h: f32| (high(a, b) - high(c, d)) / (2.0 * e * h);
            let n = Vec3::new(-slope(u + e, v, u - e, v, half.x), 1.0, -slope(u, v + e, u, v - e, half.z));
            (Vec3::new(u * half.x, s * high(u, v), v * half.z), (n * Vec3::new(1.0, s, 1.0)).normalize())
        };
        for i in 0..N {
            for j in 0..N {
                let mut c = [point(i, j), point(i, j + 1), point(i + 1, j + 1), point(i + 1, j)];
                if s < 0.0 {
                    c.reverse();
                }
                all.quad(c.map(|c| c.0), c.map(|c| c.1));
            }
        }
    }
    all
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

/// How far a toothed belt's back lies outside the line it runs on, and how far the ground between its teeth and their tips lie
/// inside it, as shares of its pitch: a T5's belt is 2.2 mm thick with teeth of 1.2 mm, 0.5 mm inside its line, a T10's 4.5,
/// 2.5 and 1.0 mm (DIN 7721-1).
pub const BELT: [f32; 3] = [0.1, 0.1, 0.345];

/// How far out the teeth of a pulley and the ground between them stand, under a belt of this pitch that runs at `radius`: the
/// teeth a hair under the belt's own ground, theirs a little below its teeth's tips.
pub fn tooth(radius: f32, pitch: f32) -> (f32, f32) {
    (radius - ((BELT[1] + 0.01) * pitch).min(0.1 * radius), radius - ((BELT[2] + 0.085) * pitch).min(0.3 * radius))
}

/// A toothed pulley about y: `radius` to where the belt runs, with a flange either side that holds the belt.
pub fn pulley(radius: f32, length: f32, pitch: f32) -> Pieces {
    let teeth = teeth(radius, pitch);
    let (outer, inner) = tooth(radius, pitch);
    let gear: Vec<Vec2> = (0..teeth)
        .flat_map(|i| {
            [(0.0, outer), (0.45, outer), (0.55, inner), (0.9, inner)]
                .map(|(f, r)| Vec2::from_angle(TAU * (i as f32 + f) / teeth as f32) * r)
        })
        .collect();
    vec![(Skin::Body, wheel(radius, length, extruded(&gear, 0.88 * length)))]
}

/// The angle at which a gear's flanks push, 20 degrees (ISO 53), and how far its teeth stand out of the pitch circle and the
/// ground between them lies inside it, in modules.
const PUSH: f32 = 20.0 * PI / 180.0;
const HEAD: f32 = 1.0;
const FOOT: f32 = 1.25;

/// A pinion about y whose pitch circle has `radius`, its teeth `pitch` apart on it, with involute flanks; the middle of a gap
/// lies at the angle 0. A hub on either face.
pub fn pinion(radius: f32, length: f32, pitch: f32) -> Pieces {
    let n = teeth(radius, pitch);
    let m = 2.0 * radius / n as f32;
    let (tip, ground, base) = (radius + HEAD * m, (radius - FOOT * m).max(0.3 * radius), radius * PUSH.cos());
    let involute = |a: f32| a.tan() - a;
    // Half the angle a tooth takes at `r`: a quarter of the pitch at the pitch circle, less a hair of play.
    let half = |r: f32| {
        let at = 0.98 * PI / (2.0 * n as f32) + involute(PUSH) - involute((base / r).min(1.0).acos());
        at.max(0.05 / n as f32)
    };
    const STEPS: usize = 5;
    let first = base.max(ground);
    let flank = |k: usize| first + (tip - first) * k as f32 / STEPS as f32;
    let outline: Vec<Vec2> = (0..n)
        .flat_map(|i| {
            let middle = TAU * (i as f32 + 0.5) / n as f32;
            let up = (0..=STEPS).map(move |k| (flank(k), middle - half(flank(k))));
            let down = (0..=STEPS).rev().map(move |k| (flank(k), middle + half(flank(k))));
            let foot = half(first);
            [(ground, middle - foot)].into_iter().chain(up).chain(down).chain([(ground, middle + foot)])
        })
        .map(|(r, a)| Vec2::from_angle(a) * r)
        .collect();
    let (hub, thread) = (0.62 * ground, 0.12 * ground);
    let mut heads = Solid::new(Vec3::Y);
    for s in [1.0, -1.0] {
        let ring = (0..4).map(|i| Quat::from_rotation_y(TAU * i as f32 / 4.0) * Vec3::X * 0.62 * hub);
        heads.add(&bolts(thread, Vec3::Y * s, ring.map(|p| p + Vec3::Y * s * 0.54 * length)), Transform::IDENTITY);
    }
    let steel = round_bar(hub, 1.08 * length, 0.02 * length);
    vec![(Skin::Body, extruded(&outline, length)), (Skin::Steel, steel), (Skin::Bolt, heads)]
}

/// A rack in the box of `size` with its teeth on the face `up` (along one of the axes), whose plane is its pitch line: they stand
/// a module out of the box and their ground lies 1.25 of it inside. One stands at the box's middle, the others `pitch` apart
/// along its longest edge.
pub fn rack(size: Vec3, pitch: f32, up: Vec3) -> Solid {
    let along = Vec3::AXES[longest(size)];
    let across = along.cross(up);
    let [long, high, wide] = [along, up, across].map(|a| (a.abs() * size).element_sum());
    let m = pitch / PI;
    let (top, ground) = (high / 2.0 + HEAD * m, high / 2.0 - FOOT * m);
    let half = |by: f32| 0.98 * pitch / 4.0 - by * m * PUSH.tan();
    let (tip, foot) = (half(HEAD), half(-FOOT));
    let body = Vec3::new(long, high - FOOT * m, wide);
    let mut own = bevelled(body, bevel_of(body)).moved(Transform::from_translation(Vec3::NEG_Y * 0.5 * FOOT * m));
    let count = ((long / 2.0 - foot) / pitch).floor() as i32;
    let (dy, dx) = (top - ground, foot - tip);
    for k in -count..=count {
        let x = k as f32 * pitch;
        let at = |x_: f32, y: f32, z: f32| Vec3::new(x + x_, y, z * wide / 2.0);
        own.quad([at(-tip, top, 1.0), at(tip, top, 1.0), at(tip, top, -1.0), at(-tip, top, -1.0)], [Vec3::Y; 4]);
        for s in [1.0, -1.0] {
            let n = Vec3::new(s * dy, dx, 0.0).normalize();
            let flank = [at(s * foot, ground, s), at(s * foot, ground, -s), at(s * tip, top, -s), at(s * tip, top, s)];
            own.quad(flank, [n; 4]);
            let end = [at(-s * foot, ground, s), at(s * foot, ground, s), at(s * tip, top, s), at(-s * tip, top, s)];
            own.quad(end, [Vec3::Z * s; 4]);
        }
    }
    own.moved(Transform::from_rotation(Quat::from_mat3(&Mat3::from_cols(along, up, across))))
}

/// `body` between a pulley's two flanges.
pub fn wheel(radius: f32, length: f32, mut body: Solid) -> Solid {
    let (rim, h) = (radius + 0.0035_f32.min(0.15 * radius), length / 2.0);
    let wall = 0.08 * length;
    // Pressed discs with a turned-out rim; the outer face is flat, the turn's mark is painted on it.
    let flange = turned(&[
        [0.0, -0.5 * wall],
        [radius, -0.5 * wall],
        [rim, 0.0],
        [rim, 0.3 * wall],
        [rim - 0.2 * wall, 0.5 * wall],
        [0.0, 0.5 * wall],
    ]);
    body.add(&flange, Transform::from_translation(Vec3::Y * (h - 0.5 * wall)));
    let below = Transform::from_translation(Vec3::NEG_Y * (h - 0.5 * wall)).with_rotation(Quat::from_rotation_x(PI));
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

/// `count` corners round y as an outline, `flats` across from one flat to the other: a nut.
fn nut(flats: f32, count: usize) -> Vec<Vec2> {
    let r = 0.5 * flats / (PI / count as f32).cos();
    (0..count).map(|i| Vec2::from_angle(TAU * i as f32 / count as f32) * r).collect()
}

/// What holds a cable where it goes into a housing: a gland of nickelled brass, y along the cable from its end, for a cable
/// 1 m thick (half). [estimate] an M16's proportions on a cable of 9 mm: 20 mm across the flats, 24 mm long.
pub fn gland() -> Pieces {
    let up = |y: f32| Transform::from_translation(Vec3::Y * y);
    let mut brass = turned(&[[0.0, -0.4], [2.35, -0.4], [2.35, 0.3], [0.0, 0.3]]);
    brass.add(&extruded(&nut(4.4, 6), 1.5), up(1.05));
    brass.add(&turned(&[[2.0, 1.8], [2.0, 2.2], [0.0, 2.2]]), Transform::IDENTITY);
    brass.add(&extruded(&nut(4.4, 6), 1.8), up(3.1));
    brass.add(&turned(&[[2.15, 4.0], [1.95, 4.6], [1.5, 5.0], [1.25, 5.05], [1.25, 4.8]]), Transform::IDENTITY);
    vec![(Skin::Steel, brass), (Skin::Black, turned(&[[1.25, 4.8], [1.2, 5.3], [1.0, 5.35]]))]
}

/// The push-in fitting at a hose's end, y along the hose from it, for a hose 1 m thick (half). [estimate] the proportions of
/// a G1/8 fitting on a hose of 8 mm: 14 mm across the flats, 21 mm long, with its black release ring.
pub fn push_in() -> Pieces {
    let mut brass = turned(&[[0.0, -0.6], [1.6, -0.6], [1.6, 0.2], [0.0, 0.2]]);
    brass.add(&extruded(&nut(3.5, 6), 1.3), Transform::from_xyz(0.0, 0.85, 0.0));
    brass.add(&turned(&[[1.7, 1.5], [1.7, 3.9], [1.55, 4.1], [1.0, 4.1]]), Transform::IDENTITY);
    let ring = turned(&[[1.3, 4.1], [1.3, 4.35], [1.5, 4.4], [1.5, 4.75], [1.35, 4.9], [1.02, 4.9]]);
    vec![(Skin::Steel, brass), (Skin::Black, ring)]
}

/// The round connector at a cable's end, `radius` thick (half) and `length` long along z (the cable comes from its +z): an
/// M23's coupling with its knurled ring.
pub fn plug(radius: f32, length: f32) -> Pieces {
    let (r, h) = (radius, length / 2.0);
    let ribs = 40;
    let knurl: Vec<Vec2> = (0..ribs)
        .flat_map(|i| {
            [(0.0, 1.0), (0.5, 1.0), (0.6, 0.955), (0.9, 0.955)]
                .map(|(f, k)| Vec2::from_angle(TAU * (i as f32 + f) / ribs as f32) * r * k)
        })
        .collect();
    let mut body = turned(&[
        [0.0, -h],
        [0.8 * r, -h],
        [0.88 * r, -0.92 * h],
        [0.88 * r, 0.3 * h],
        [0.8 * r, 0.4 * h],
        [0.8 * r, 0.62 * h],
        [0.62 * r, 0.8 * h],
        [0.0, 0.8 * h],
    ]);
    body.add(&extruded(&knurl, 0.62 * h), Transform::from_translation(Vec3::NEG_Y * 0.4 * h));
    let seal = turned(&[[0.5 * r, 0.8 * h], [0.46 * r, h], [0.0, h]]);
    let along = Transform::from_rotation(Quat::from_rotation_x(PI / 2.0));
    vec![(Skin::Body, body.moved(along)), (Skin::Black, seal.moved(along))]
}

/// A link of a cable chain in the box of `size`, along x, its pins along z and its height along y: two cranked side plates,
/// round at their ends about the pins, which the next link's go over, and a crossbar above and below. The links' boxes leave
/// a twelfth of the pitch between them, and the plates reach over it to the next pin.
pub fn chain_link(size: Vec3) -> Solid {
    let (half, h, w) = (0.5 * size.x / 0.92, size.y / 2.0, size.z / 2.0);
    let t = (0.055 * size.z).clamp(0.0012, 0.004);
    let mut link = Solid::new(Vec3::X);
    // From (u, v, y) of `extruded` to x, y and across.
    let lying = |z: f32| Transform::from_xyz(0.0, 0.0, z).with_rotation(Quat::from_rotation_x(PI / 2.0));
    // Half a plate: from beside the middle to round the pin at `end`.
    let lobe = |end: f32, r: f32, from: f32| -> Vec<Vec2> {
        let round = (0..=10).map(|i| Vec2::from_angle(PI * (i as f32 / 10.0 - 0.5)) * r + Vec2::X * end);
        [Vec2::new(from, -r)].into_iter().chain(round).chain([Vec2::new(from, r)]).collect()
    };
    let back = |outline: Vec<Vec2>| -> Vec<Vec2> { outline.into_iter().map(|p| -p).collect() };
    for s in [1.0, -1.0] {
        link.add(&extruded(&lobe(half, h, -0.25 * half), t), lying(s * (w - 0.5 * t)));
        link.add(&extruded(&back(lobe(half, 0.96 * h, -0.45 * half)), t), lying(s * (w - 1.6 * t)));
        // The pin's head, and the ring round it.
        let pin =
            turned(&[[0.62 * h, 0.0], [0.6 * h, 0.12 * t], [0.4 * h, 0.12 * t], [0.38 * h, -0.2 * t], [0.0, -0.2 * t]]);
        let out = Quat::from_rotation_arc(Vec3::Y, Vec3::Z * s);
        link.add(&pin, Transform::from_xyz(half, 0.0, s * w).with_rotation(out));
    }
    for s in [1.0, -1.0] {
        let bar = bevelled(Vec3::new(0.8 * half, 0.16 * h, 2.0 * (w - t)), 0.05 * h);
        link.add(&bar, Transform::from_xyz(-0.1 * half, s * 0.9 * h, 0.0));
    }
    link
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

    /// A pinion of module 2 mm with 20 teeth, by hand: tips at r + m = 22 mm, ground at r - 1.25 m = 17.5 mm, and on the
    /// pitch circle of 20 mm a tooth 0.98 of half the pitch pi m wide: 3.079 mm, so its flanks 8.82 degrees apart, about
    /// 9 degrees from a gap's middle at 0. The rack's teeth are as wide on its face, the pitch line, so that the two fit.
    #[test]
    fn a_pinions_teeth_fit_the_racks() {
        let pitch = 0.002 * PI;
        let gear = &pinion(0.02, 0.02, pitch)[0].1;
        let far = |s: &Solid| s.position.iter().map(|p| Vec3::from(*p).xz().length()).fold(0.0, f32::max);
        assert!((far(gear) - 0.022).abs() < 1e-5, "{}", far(gear));
        // Where the outline of the first tooth crosses the pitch circle, from the points of its face to either side of it.
        let mut flank: Vec<(f32, f32)> = gear
            .position
            .iter()
            .map(|p| (Vec2::new(p[0], -p[2]).length(), (-p[2]).atan2(p[0]).to_degrees()))
            .filter(|(r, a)| (0.0..9.0).contains(a) && *r > 0.0188)
            .collect();
        flank.sort_by(|a, b| a.0.total_cmp(&b.0));
        let above = flank.iter().find(|p| p.0 >= 0.02).unwrap();
        let below = flank.iter().rev().find(|p| p.0 < 0.02).unwrap();
        let at = below.1 + (above.1 - below.1) * (0.02 - below.0) / (above.0 - below.0);
        assert!((at - (9.0 - 4.41)).abs() < 0.05, "the flank crosses the pitch circle at {at} degrees");
        let bar = rack(Vec3::new(0.2, 0.02, 0.02), pitch, Vec3::Y);
        let high = bar.position.iter().map(|p| p[1]).fold(f32::MIN, f32::max);
        assert!((high - 0.012).abs() < 1e-6, "a module over the pitch line at 10 mm: {high}");
        // The middle tooth: 3.079 / 2 -+ tan 20 of its height from its middle, at its tip and at its ground.
        let tip = bar.position.iter().filter(|p| (p[1] - high).abs() < 1e-6 && p[0].abs() < 0.003);
        let half = tip.map(|p| p[0].abs()).fold(0.0, f32::max);
        assert!((half - (0.0015394 - 0.002 * PUSH.tan())).abs() < 1e-6, "{half}");
    }

    /// What a machine handles is known by its size: a hand's width of metal, a flat pouch, a carton, and over 0.9 m a crate.
    #[test]
    fn a_load_looks_like_what_is_made_in_its_size() {
        let of = |x, y, z| Load::of(Vec3::new(x, y, z));
        assert_eq!([of(0.06, 0.04, 0.06), of(0.2, 0.03, 0.15)], [Load::Block, Load::Pouch]);
        assert_eq!([of(0.3, 0.12, 0.3), of(1.2, 0.8, 0.8)], [Load::Carton, Load::Crate]);
        for size in [Vec3::new(0.06, 0.04, 0.06), Vec3::new(0.2, 0.03, 0.15), Vec3::splat(0.3), Vec3::ONE] {
            let pieces = load(Load::of(size), size);
            assert!(pieces.iter().any(|p| p.0 == Skin::Strap), "{size}: no strap to know it by");
        }
    }

    /// A line of 10 mm that goes 0.11 m along x and turns up.
    fn swept() -> Solid {
        let mut line = Solid::new(Vec3::Y);
        let ring = |x: f32, y: f32, along: Vec3| Ring { at: Vec3::new(x, y, 0.0), along, color: [1.0; 4] };
        let turn = Vec3::new(1.0, 1.0, 0.0).normalize();
        line.sweep(&[ring(0.0, 0.0, Vec3::X), ring(0.1, 0.0, turn), ring(0.11, 0.1, Vec3::Y)], 0.01, 12);
        line
    }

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
            ("profile", profile(0.08, 1.0, 0.04), Vec3::new(0.08, 1.0, 0.04), 0.0),
            ("hollow", vec![(Skin::Body, hollow(0.08, 1.0, 0.04))], Vec3::new(0.08, 1.0, 0.04), 0.0),
            ("weld", vec![(Skin::Body, bead(0.1, 0.004))], Vec3::new(0.008, 0.1, 0.008), 0.0),
            ("gusset", vec![(Skin::Body, gusset(0.1, 0.2, 0.01))], Vec3::new(0.2, 0.01, 0.4), 0.0),
            ("angle", angle(0.04, 0.03), Vec3::new(0.08, 0.03, 0.08), 0.0),
            ("anchor", vec![(Skin::Steel, anchor(0.01))], Vec3::new(0.02, 0.03, 0.02), 0.0),
            ("motor", square_motor(size, Vec3::Z), size, 0.005),
            ("motor the other way", square_motor(size, Vec3::NEG_Z), size, 0.005),
            ("round motor", round_motor(0.05, 0.1, -1.0), Vec3::splat(0.1), 0.003),
            ("gearbox", gearbox(0.05, 0.1), Vec3::splat(0.1), 0.004),
            ("pulley", pulley(0.03, 0.03, 0.005), Vec3::new(0.06, 0.03, 0.06), 0.004),
            // A module of 2 mm stands out of the pitch circle and the pitch line; the hub's screws a little out of the faces.
            ("pinion", pinion(0.02, 0.025, 0.002 * PI), Vec3::new(0.04, 0.025, 0.04), 0.0024),
            (
                "rack",
                vec![(Skin::Body, rack(Vec3::new(0.5, 0.02, 0.03), 0.002 * PI, Vec3::NEG_Z))],
                Vec3::new(0.5, 0.02, 0.03),
                0.00201,
            ),
            // A quarter wider at its joints, an eighth on each side.
            ("casting", casting(Vec3::new(0.1, 0.6, 0.1), [0.0, 1.0], [false; 2]), Vec3::new(0.1, 0.6, 0.1), 0.0126),
            ("piece", casting(Vec3::new(0.1, 0.1, 0.1), [0.0, 0.125], [false; 2]), Vec3::new(0.1, 0.1, 0.1), 0.0126),
            // Round a joint it goes on for half its width.
            ("joint", casting(Vec3::new(0.1, 0.6, 0.1), [0.0, 1.0], [true; 2]), Vec3::new(0.1, 0.6, 0.1), 0.05),
            ("flange", flange(Vec3::splat(0.06)), Vec3::splat(0.06), 0.004),
            ("block", load(Load::Block, size), size, 0.0013),
            ("pouch", load(Load::Pouch, size), size, 0.001),
            ("carton", load(Load::Carton, 3.0 * size), 3.0 * size, 0.0021),
            ("crate", load(Load::Crate, 9.0 * size), 9.0 * size, 0.0021),
            ("rail", rail(Vec3::new(0.02, 0.8, 0.015)), Vec3::new(0.02, 0.8, 0.015), 0.001),
            ("rod", jointed_rod(0.006, 0.4), Vec3::new(0.012, 0.4, 0.012), 0.011),
            ("bar", vec![(Skin::Body, round_bar(0.02, 0.1, 0.002))], Vec3::new(0.04, 0.1, 0.04), 0.0),
            (
                "link",
                vec![(Skin::Body, chain_link(Vec3::new(0.0276, 0.025, 0.04)))],
                Vec3::new(0.055, 0.025, 0.04),
                0.001,
            ),
            ("plug", plug(0.013, 0.05), Vec3::new(0.026, 0.026, 0.05), 0.0),
            ("gland", gland(), Vec3::new(5.2, 11.0, 5.2), 0.0),
            ("fitting", push_in(), Vec3::new(4.2, 10.0, 4.2), 0.0),
            ("line", vec![(Skin::Body, swept())], Vec3::new(0.24, 0.24, 0.02), 1e-3),
            ("tote", tote(Vec3::new(0.4, 0.32, 0.6), false), Vec3::new(0.4, 0.32, 0.6), 0.0),
            ("tote on angles", tote(Vec3::new(0.4, 0.405, 0.6), true), Vec3::new(0.4, 0.405, 0.6), 0.0),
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
        let outline = section(0.04, 0.04, |w| slotted_side(w, 0.04, 0.003));
        let area: f32 = (0..outline.len()).map(|i| outline[i].perp_dot(outline[(i + 1) % outline.len()]) / 2.0).sum();
        // The square is 1600 mm^2. A slot, by its proportions: 8.2 x 4.5 mm between the lips, 20 x 2.3 behind them and a
        // trapezium of 5.44 mm from 20 to 9.2 mm, 37 + 46 + 79 = 162 mm^2, and four of them 649: 951 mm^2 are left, less
        // (4 - 8 sin 22.5 deg) x 3^2 = 8.4 at the corners, rounded in four pieces each.
        assert!((area - 0.9423e-3).abs() < 1e-7, "{area}");
        // Its caps are 0.06 x 40 mm thick each.
        let long = 0.5 - 2.0 * 0.0024;
        let got = volume(&profile(0.04, 0.5, 0.04)[0].1);
        assert!((got - area * long).abs() < 1e-7, "{got} against {}", area * long);
    }

    /// By hand: a bar 1 m long of 0.1 x 0.1 m, each end cut at 45 degrees towards +x, is 1 m long on its outer side and
    /// 0.8 m on its inner one: its volume is that of the mean, 0.9 m, and two such at right angles share their cut's plane.
    /// Corners of 10 mm, rounded in four pieces, leave 0.01 - 0.9385e-4 m^2 of its section: 8.9155e-3 m^3.
    #[test]
    fn a_mitre_takes_half_the_corner() {
        let square = extruded(&section(0.1, 0.1, |w| plain_side(w, 0.01)), 1.0);
        let cut = mitred(square, 1.0, &[(1.0, Vec3::X), (-1.0, Vec3::X)], 0.1);
        let p: Vec<Vec3> = cut.points().map(|(p, _)| p).collect();
        let volume: f32 = cut.triangles().map(|[a, b, c]| p[a].dot(p[b].cross(p[c])) / 6.0).sum();
        assert!((volume - 8.9155e-3).abs() < 1e-7, "{volume}");
        let long = |x: f32| p.iter().filter(|p| (p.x - x).abs() < 1e-6).map(|p| p.y).fold(0.0, f32::max);
        assert!((long(-0.05) - 0.5).abs() < 1e-6 && (long(0.05) - 0.4).abs() < 1e-6);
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
