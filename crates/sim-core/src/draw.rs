//! What the machines' scenes are drawn with (`scene`): turns and vectors, belts and ropes laid tangentially round their
//! pulleys, motors with their gearbox and shaft, hoses, cables and cable chains. Coordinates as in `scene`.

use crate::scene::{MOTOR_PART, Part, Shape};
use std::f64::consts::{PI, TAU};

pub type V3 = [f64; 3];
/// A turn: the columns are the turned frame's axes, `m[row][column]`.
pub type M3 = [[f64; 3]; 3];

/// Stands as the scene does.
pub const UPRIGHT: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
/// A quarter turn about x, (x, y, z) to (x, z, -y): what stood facing the front then faces up (`Part::lay_flat`).
pub const FLAT: M3 = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]];

pub fn add(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] + b[i])
}
pub fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] - b[i])
}
pub fn scale(a: V3, k: f64) -> V3 {
    a.map(|v| v * k)
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
/// `a` at length 1; of no length, x.
pub fn unit(a: V3) -> V3 {
    let n = norm(a);
    if n > 1e-12 { scale(a, 1.0 / n) } else { [1.0, 0.0, 0.0] }
}
/// The point the share `f` of the way from `a` to `b`.
pub fn mix(a: V3, b: V3, f: f64) -> V3 {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * f)
}
/// Where to draw what stands at `at` on a drive that would hold it at `held` if it gave nothing, its give drawn `k` times as
/// large. A drive gives by a few hundredths of a millimetre: of a larger gap (a coupling that slips) only the first
/// millimetre is, so that the part does not fly off.
pub fn give(held: f64, at: f64, k: f64) -> f64 {
    at + (k - 1.0) * (at - held).clamp(-1e-3, 1e-3)
}
pub fn apply(m: &M3, v: V3) -> V3 {
    m.map(|row| dot(row, v))
}
/// First `b`, then `a`.
pub fn compose(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
/// The same turn back.
pub fn transpose(m: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}
pub fn columns(m: &M3) -> [V3; 3] {
    transpose(m)
}
/// The turn by `angle` about `axis` (of length 1), right-handed.
pub fn about(axis: V3, angle: f64) -> M3 {
    let ((s, c), [x, y, z]) = (angle.sin_cos(), axis);
    let t = 1.0 - c;
    [
        [c + t * x * x, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, c + t * y * y, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, c + t * z * z],
    ]
}

/// The frame whose own y points along `y` and whose own z as near to `up` as it goes.
pub fn facing(y: V3, up: V3) -> M3 {
    let y = unit(y);
    let level = |up: V3| sub(up, scale(y, dot(up, y)));
    let z = if norm(level(up)) > 1e-6 { level(up) } else { level([1.0, 0.0, 0.0]) };
    let z = unit(if norm(z) > 1e-6 { z } else { level([0.0, 0.0, 1.0]) });
    transpose(&[cross(y, z), y, z])
}

/// A plane inclined by `angle`: what lay along x rises towards +z.
pub fn inclined(angle: f64) -> M3 {
    let (s, c) = angle.sin_cos();
    [[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]]
}

/// The turn the share `f` of the way from `a` to `b`, the shorter way round at an even speed.
pub fn between_turns(a: &M3, b: &M3, f: f64) -> M3 {
    if a == b {
        return *a;
    }
    let way = compose(b, &transpose(a));
    let axis = [way[2][1] - way[1][2], way[0][2] - way[2][0], way[1][0] - way[0][1]];
    let angle = f64::atan2(norm(axis), way[0][0] + way[1][1] + way[2][2] - 1.0);
    // Half a turn has no shorter way round, and next to none needs none.
    if angle < 1e-9 || angle > PI - 1e-6 {
        return if f < 0.5 { *a } else { *b };
    }
    compose(&about(unit(axis), angle * f), a)
}

/// The triangles that fill a simple polygon (counter-clockwise), by cutting its ears off; as places in `outline`.
pub fn ears(outline: &[[f64; 2]]) -> Vec<[usize; 3]> {
    let mut left: Vec<usize> = (0..outline.len()).collect();
    let mut triangles = Vec::new();
    let turn = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
    while left.len() > 3 {
        let n = left.len();
        let ear = (0..n).find(|&i| {
            let (ia, ib, ic) = (left[(i + n - 1) % n], left[i], left[(i + 1) % n]);
            let (a, b, c) = (outline[ia], outline[ib], outline[ic]);
            turn(a, b, c) > 1e-12
                && left.iter().filter(|&&j| j != ia && j != ib && j != ic).all(|&j| {
                    let p = outline[j];
                    !(turn(a, b, p) >= 0.0 && turn(b, c, p) >= 0.0 && turn(c, a, p) >= 0.0)
                })
        });
        // A sliver no ear is found in: the corner is dropped, which leaves a hair of the end face out.
        let i = ear.unwrap_or(0);
        if ear.is_some() {
            triangles.push([left[(i + n - 1) % n], left[i], left[(i + 1) % n]]);
        }
        left.remove(i);
    }
    if left.len() == 3 {
        triangles.push([left[0], left[1], left[2]]);
    }
    triangles
}

/// Pieces an arc of a belt or rope round a pulley is drawn with (`round_pulleys`: `ARC + 1` points a pulley). The same at every pose, so that each piece stays the same
/// piece from one scene to the next.
pub const ARC: usize = 16;

/// The way of a belt, rope or web round pulleys, in a plane (x and z of the front view): the points it is drawn through and
/// the length from the start to each. `round` are the pulleys in the order it meets them, each with its centre and the
/// radius of the belt's line on it, positive where the belt goes round it counter-clockwise (seen from the front, from +x
/// towards +z), negative clockwise; radius 0 is a point it goes through. Between two it runs straight, on their common
/// tangent; the lengths on a pulley are those of the arc, not of its chords. A closed belt comes back to its start.
pub fn round_pulleys(round: &[([f64; 2], f64)], closed: bool) -> (Vec<[f64; 2]>, Vec<f64>) {
    let n = round.len();
    // The direction of the straight run from pulley i to the next: the belt's line keeps r to the right of each centre it
    // goes round counter-clockwise, so the centres' offset across the run is the difference of the two radii.
    let run = |i: usize| {
        let ((a, r), (b, q)) = (round[i % n], round[(i + 1) % n]);
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        dz.atan2(dx) - ((q - r) / dx.hypot(dz).max(1e-12)).clamp(-1.0, 1.0).asin()
    };
    let on = |i: usize, run: f64| -> [f64; 2] {
        let (c, r) = round[i];
        [c[0] + r * run.sin(), c[1] - r * run.cos()]
    };
    let (mut points, mut along) = (Vec::<[f64; 2]>::new(), Vec::<f64>::new());
    let mut step = |p: [f64; 2], length: Option<f64>| {
        let before = points.last().map_or((0.0, p), |q| (along[along.len() - 1], *q));
        let straight = (p[0] - before.1[0]).hypot(p[1] - before.1[1]);
        points.push(p);
        along.push(before.0 + length.unwrap_or(straight));
    };
    for i in 0..n {
        let (first, last) = (!closed && i == 0, !closed && i + 1 == n);
        let r = round[i].1;
        if n < 2 || r == 0.0 {
            step(round[i].0, None);
            continue;
        }
        let out = if last { run(i - 1) } else { run(i) };
        let into = if first { out } else { run(i + n - 1) };
        // How far it goes round: never all the way for a run that only touches.
        let turn = ((out - into) * r.signum()).rem_euclid(TAU);
        let turn = if turn > TAU - 1e-6 { 0.0 } else { turn };
        step(on(i, into), None);
        for k in 1..=ARC {
            let part = turn / ARC as f64;
            step(on(i, into + r.signum() * part * k as f64), Some(r.abs() * part));
        }
    }
    if closed {
        let first = points[0];
        let back = points.last().map_or(0.0, |p| (first[0] - p[0]).hypot(first[1] - p[1]));
        points.push(first);
        along.push(along.last().copied().unwrap_or(0.0) + back);
    }
    (points, along)
}

/// A line hanging between `a` and `b`, `length` long: a parabola, for a hose or a cable that carries itself (a catenary's
/// length to a few per cent of its sag). Shorter than the way between them it is straight.
pub fn hanging(a: V3, b: V3, length: f64, pieces: usize) -> Vec<V3> {
    let at = |sag: f64, f: f64| {
        let p = mix(a, b, f);
        [p[0], p[1], p[2] - 4.0 * sag * f * (1.0 - f)]
    };
    let long = |sag: f64| -> f64 {
        (0..32).map(|i| norm(sub(at(sag, (i + 1) as f64 / 32.0), at(sag, i as f64 / 32.0)))).sum()
    };
    // The sag that makes it as long: the length rises with it.
    let (mut low, mut high) = (0.0, length.max(0.0));
    for _ in 0..40 {
        let middle = 0.5 * (low + high);
        if long(middle) < length { low = middle } else { high = middle }
    }
    (0..=pieces.max(1)).map(|i| at(low, i as f64 / pieces.max(1) as f64)).collect()
}

/// From `a` to `b` round the vertical axis through the origin, the shorter way, in steps of at most an eighth of a turn: a
/// cable led round what stands in the middle of a plate.
pub fn led_round(a: V3, b: V3) -> Vec<V3> {
    let turn = (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]);
    let steps = (turn.abs() / (0.25 * PI)).ceil().max(1.0) as usize;
    let (from, [ra, rb]) = (a[1].atan2(a[0]), [a, b].map(|p| p[0].hypot(p[1])));
    let at = |k: usize| {
        let f = k as f64 / steps as f64;
        let (sin, cos) = (from + f * turn).sin_cos();
        let r = ra + f * (rb - ra);
        [r * cos, r * sin, a[2] + f * (b[2] - a[2])]
    };
    (0..=steps).map(at).collect()
}

/// A line laid through `points` as a cable or a hose lies: straight on its way from one to the next and, at each point
/// between, in a bend that begins `bend` before it (or half way, where that is nearer) and ends as far behind it. It is a
/// uniform cubic B-spline, so that its curvature has no jump anywhere. It begins and ends at the ends and passes a corner's
/// point by at most 0.24 `bend`; the tightest radius of a square corner is 0.33 `bend`. In `pieces` from each point to the next.
pub fn laid(points: &[V3], bend: f64, pieces: usize) -> Vec<V3> {
    let (Some(first), Some(last)) = (points.first(), points.last()) else { return Vec::new() };
    if points.len() == 1 {
        return vec![*first];
    }
    // What pulls the line: every point, and one either side of it where its bend begins and ends.
    let mut poles = vec![*first];
    for way in points.windows(2) {
        let share = (bend / norm(sub(way[1], way[0])).max(1e-9)).min(0.5);
        poles.extend([mix(way[0], way[1], share), mix(way[1], way[0], share), way[1]]);
    }
    // One beyond either end, as far as the next is before it: the line then ends at the end itself, and straight.
    let n = poles.len();
    let beyond = |end: V3, next: V3| sub(scale(end, 2.0), next);
    let pole = |i: isize| match i {
        -1 => beyond(poles[0], poles[1]),
        i if i as usize >= n => beyond(poles[n - 1], poles[n - 2]),
        i => poles[i as usize],
    };
    let count = pieces.max(1) * (points.len() - 1);
    let mut out: Vec<V3> = (0..count)
        .map(|k| {
            let t = k as f64 / count as f64 * (n - 1) as f64;
            let (i, u) = (t.floor() as isize, t.fract());
            let v = 1.0 - u;
            let weights = [
                v * v * v / 6.0,
                (3.0 * u * u * u - 6.0 * u * u + 4.0) / 6.0,
                (3.0 * v * v * v - 6.0 * v * v + 4.0) / 6.0,
                u * u * u / 6.0,
            ];
            (0..4).fold([0.0; 3], |sum, j| add(sum, scale(pole(i - 1 + j as isize), weights[j])))
        })
        .collect();
    out.push(*last);
    out
}

/// One piece after another from point to point.
pub fn line(out: &mut Vec<Part>, id: &'static str, points: &[V3], width: f64, color: [f32; 3]) {
    out.extend(points.windows(2).map(|p| Part::new(id, Shape::Segment { to: p[1], width }, p[0], color)));
}

thread_local! {
    static ONLY_SOLID: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Whether what is only to be seen may be left out of the drawing (`Scene::solid`): the machine's cables, hoses and cable
/// chains here, and in a machine what costs as much.
pub fn only_solid() -> bool {
    ONLY_SOLID.get()
}

impl crate::Scene {
    /// What `draw` draws, for a look at what can touch: without the cables and hoses, whose way round the motors costs
    /// more than the rest of a machine and which no collision check takes.
    pub fn solid(draw: impl FnOnce(&mut Self)) -> Self {
        struct Back(bool);
        impl Drop for Back {
            fn drop(&mut self) {
                ONLY_SOLID.set(self.0);
            }
        }
        let _back = Back(ONLY_SOLID.replace(true));
        let mut out = Self::default();
        draw(&mut out);
        out
    }
}

/// The colours of a cable's and a hose's jacket.
pub const CABLE_COLOR: [f32; 3] = [0.95, 0.45, 0.05];
pub const HOSE_COLOR: [f32; 3] = [0.15, 0.35, 0.75];

/// A motor's cable through `points`, laid in bends of some 5 cm; only to be seen. [estimate] 9 mm thick, a servo motor's
/// hybrid cable of some 1.5 mm2, which may be bent to six times that where it stays. It goes round the motors drawn so far.
pub fn motor_cable(out: &mut Vec<Part>, points: &[V3]) {
    if only_solid() {
        return;
    }
    let from = out.len();
    let mut way = laid(points, 0.15, 6);
    let before = way.clone();
    let motors: Vec<&Part> = out.iter().filter(|p| p.id == MOTOR_PART).collect();
    motors.iter().for_each(|motor| go_round(&mut way, motor));
    if way != before {
        ease(&mut way, &motors);
    }
    line(out, "motor-cable", &way, 0.009, CABLE_COLOR);
    out[from..].iter_mut().for_each(|p| p.visual = true);
    // Its connector where it leaves the machine or goes into a chain, along the cable's end.
    if let [.., before, end] = way[..] {
        // One that comes down at a slant to where it ends lies there level, not with its nose in the floor.
        let on = sub(end, before);
        let before = if on[2].abs() < on[0].hypot(on[1]) { [before[0], before[1], end[2]] } else { before };
        let plug = Part::new("cable-plug", Shape::Box { size: PLUG }, end, [0.2, 0.21, 0.23]);
        out.push(plug.facing(facing(sub(end, before), [0.0, 0.0, 1.0])).seen());
    }
}

/// The size of a cable's connector, along the cable its own y. [estimate] an M17's coupling, 20 mm across: a cable that ends 1 cm
/// over the floor, as the machines lay it, lies on it.
pub const PLUG: V3 = [0.02, 0.05, 0.02];

/// Rounds the corners a line got on its way round `motors`, and keeps it 8 mm off them all the same. Its ends, and how it
/// leaves them, stay.
fn ease(line: &mut [V3], motors: &[&Part]) {
    const OFF: f64 = 0.008;
    for _ in 0..12 {
        let was = line.to_vec();
        for k in 2..line.len().saturating_sub(2) {
            let mut p = mix(was[k], mix(was[k - 1], was[k + 1], 0.5), 0.5);
            for part in motors {
                let Shape::Box { size } = part.shape else { continue };
                let axes = part.axes();
                // How deep a point is in the motor, and the way out by its nearest side.
                let out = |q: V3| -> (f64, V3) {
                    let own = axes.map(|a| dot(a, sub(q, part.pos)));
                    let deep: V3 = std::array::from_fn(|i| 0.5 * size[i].abs() + OFF - own[i].abs());
                    let side = (1..3).fold(0, |least, i| if deep[i] < deep[least] { i } else { least });
                    (deep[side], scale(axes[side], deep[side] * own[side].signum()))
                };
                // The pieces to either side too: two points beside the motor may have its corner between them.
                let on = [k - 1, k + 1].into_iter().flat_map(|n| (0..8).map(move |i| (n, 0.125 * i as f64)));
                let deepest = on.map(|(n, share)| out(mix(p, was[n], share))).max_by(|a, b| a.0.total_cmp(&b.0));
                if let Some((_, away)) = deepest.filter(|d| d.0 > 0.0) {
                    p = add(p, away);
                }
            }
            line[k] = p;
        }
    }
}

/// Leads what of a line runs through a box past its nearest side, 2 cm off where there is room, with as many points as
/// before. The line may begin and end on the box.
fn go_round(line: &mut [V3], part: &Part) {
    let Shape::Box { size } = part.shape else { return };
    let axes = part.axes();
    let own = |p: V3| axes.map(|a| dot(a, sub(p, part.pos)));
    let off = |p: &V3| (0..3).map(|k| own(*p)[k].abs() - 0.5 * size[k].abs()).fold(f64::NEG_INFINITY, f64::max);
    // Closer where it ends beside another motor's plug, in less room than that.
    let near = [line.first(), line.last()].into_iter().flatten().map(off).filter(|d| *d > 0.005);
    let room = near.fold(0.02, f64::min);
    let half = size.map(|s| 0.5 * s.abs() + room);
    let back = |p: V3| (0..3).fold(part.pos, |at, k| add(at, scale(axes[k], p[k])));
    // Whether the way from a to b passes through: the span of it that lies between each pair of sides.
    let through = |a: V3, b: V3| {
        let (mut from, mut to) = (0.0f64, 1.0f64);
        for k in 0..3 {
            let run = b[k] - a[k];
            if run.abs() < 1e-12 {
                if a[k].abs() >= half[k] {
                    return false;
                }
                continue;
            }
            let ends = [(-half[k] - a[k]) / run, (half[k] - a[k]) / run];
            from = from.max(ends[0].min(ends[1]));
            to = to.min(ends[0].max(ends[1]));
        }
        to - from > 1e-6
    };
    let points: Vec<V3> = line.iter().map(|p| own(*p)).collect();
    let outside = |p: &V3| (0..3).any(|k| p[k].abs() >= half[k]);
    let (Some(first), Some(last)) = (points.iter().position(outside), points.iter().rposition(outside)) else { return };
    let crosses = |i: &usize| through(points[*i], points[*i + 1]);
    let (Some(mut i), Some(j)) = ((first..last).find(crosses), (first..last).rfind(crosses)) else { return };
    let mut j = j + 1;
    // Two corners need two points between.
    while j - i < 3 {
        match (j < last, i > first) {
            (true, _) => j += 1,
            (_, true) => i -= 1,
            _ => return,
        }
    }
    let (a, b) = (points[i], points[j]);
    let sides = (0..6).filter_map(|side| {
        let (k, at) = (side / 2, if side % 2 == 0 { half[side / 2] } else { -half[side / 2] });
        let [c, d] = [a, b].map(|mut p| {
            // One that is further out there stays.
            p[k] = if p[k] * at.signum() > at.abs() { p[k] } else { at };
            p
        });
        let long = norm(sub(c, a)) + norm(sub(d, c)) + norm(sub(b, d));
        (!through(a, c) && !through(d, b)).then_some((long, c, d))
    });
    let Some((_, c, d)) = sides.min_by(|x, y| x.0.total_cmp(&y.0)) else { return };
    let between = (j - i - 2) as f64;
    for (n, p) in line[i + 1..j].iter_mut().enumerate() {
        *p = back(mix(c, d, n as f64 / between));
    }
}

/// A vacuum or air hose through `points`; only to be seen. [estimate] 8 mm outside, the common size for a small gripper.
pub fn hose(out: &mut Vec<Part>, points: &[V3]) {
    if only_solid() {
        return;
    }
    let from = out.len();
    line(out, "hose", &laid(points, 0.12, 6), 0.008, HOSE_COLOR);
    out[from..].iter_mut().for_each(|p| p.visual = true);
}

/// A cable chain (energy chain) between a bracket that stands at `fixed` and one that moves at `moving`: two straight runs
/// along `along` (of length 1), `2 * radius` apart towards `side`, and the half circle between them, `length` long in all. The
/// moving bracket is taken at its place along `along`; the loop lies ahead of both, and moves half as far as it does. Only to
/// be seen. Gives the place of the moving end.
pub fn cable_chain(out: &mut Vec<Part>, fixed: V3, moving: V3, along: V3, side: V3, radius: f64, length: f64) -> V3 {
    let (along, side) = (unit(along), unit(side));
    let way = dot(sub(moving, fixed), along);
    let runs = (length - PI * radius).max(way.abs());
    // From the fixed end `first` to the loop, back to the moving end: first + (first - way) = runs.
    let first = 0.5 * (runs + way);
    let at = |s: f64| -> (V3, V3) {
        let (u, v, turn) = if s < first {
            (s, 0.0, 0.0)
        } else if s < first + PI * radius {
            let a = (s - first) / radius;
            (first + radius * a.sin(), radius * (1.0 - a.cos()), a)
        } else {
            (first - (s - first - PI * radius), 2.0 * radius, PI)
        };
        let spot = add(fixed, add(scale(along, u), scale(side, v)));
        (spot, add(scale(along, turn.cos()), scale(side, turn.sin())))
    };
    // Links some 30 mm long, as many at every pose.
    let links = (length / 0.03).round().clamp(4.0, 160.0) as usize;
    let link = (runs + PI * radius) / links as f64;
    let across = cross(along, side);
    for k in (0..links).filter(|_| !only_solid()) {
        let (spot, heading) = at((k as f64 + 0.5) * link);
        let rot = facing(across, cross(heading, across));
        let size = [0.92 * link, 0.04, 0.025f64.min(1.2 * radius)];
        out.push(Part::new("cable-chain", Shape::Box { size }, spot, [0.1, 0.1, 0.11]).facing(rot).seen());
    }
    add(fixed, add(scale(along, way), scale(side, 2.0 * radius)))
}

/// A motor as it is drawn (`motor`).
#[derive(Debug, Clone, Copy)]
pub struct Motor {
    /// Its housing: across, along the shaft and up, m.
    pub size: V3,
    /// Radius and length of the gearbox between it and what it drives.
    pub gearbox: Option<[f64; 2]>,
    /// How far its rotor has turned, rad.
    pub rotor: f64,
    /// Its rotor's positive turn is drawn clockwise as seen from the driven end, not counter-clockwise.
    pub reversed: bool,
    pub color: [f32; 3],
}

impl Motor {
    /// A servo motor of a frame 75 mm across with its planetary gearbox: how a machine that says nothing of its motors'
    /// sizes draws them. [estimate] some 750 W.
    pub fn geared(rotor: f64, reversed: bool, color: [f32; 3]) -> Self {
        Self { size: [0.075, 0.13, 0.075], gearbox: Some([0.035, 0.07]), rotor, reversed, color }
    }
}

impl Motor {
    /// Where its cable leaves it, on the housing's top near the far end, and a point 60 mm further out, for a motor that
    /// stands as `motor` draws it.
    pub fn plug(&self, rot: &M3, at: V3) -> [V3; 2] {
        let geared = self.gearbox.map_or(0.0, |[_, length]| length);
        [0.5, 0.5 + 0.06 / self.size[2]]
            .map(|up| add(apply(rot, [0.0, geared + 0.86 * self.size[1], up * self.size[2]]), at))
    }
}

/// Draws a motor whose output stands at `at`: its own -y, the way its shaft points, and its up are those of `rot`. Behind the
/// output the gearbox, then the housing, and on the housing's far end a hub with a bar that turns with the rotor. Seen looking at
/// the shaft's end, a positive turn of the rotor goes counter-clockwise, or clockwise where it is `reversed`; the torque's
/// arrow is drawn the same way (`Part::reversed`).
pub fn motor(out: &mut Vec<Part>, m: Motor, rot: &M3, at: V3) {
    let geared = m.gearbox.map_or(0.0, |[_, length]| length);
    let back = geared + m.size[1];
    let hub = 0.32 * m.size[0].min(m.size[2]);
    let mut housing = Part::new(MOTOR_PART, Shape::Box { size: m.size }, [0.0, geared + 0.5 * m.size[1], 0.0], m.color);
    housing.reversed = m.reversed;
    let turned = if m.reversed { -m.rotor } else { m.rotor };
    let mut parts = vec![housing];
    if let Some([radius, length]) = m.gearbox {
        let shape = Shape::Cylinder { radius, length };
        parts.push(Part::new("gearbox", shape, [0.0, 0.5 * length, 0.0], [0.25, 0.25, 0.28]));
    }
    let hub_shape = Shape::Cylinder { radius: hub, length: 0.008 };
    let bar = Shape::Box { size: [1.8 * hub, 0.004, 0.4 * hub] };
    parts.push(Part::new("rotor-hub", hub_shape, [0.0, back + 0.004, 0.0], [0.95, 0.75, 0.1]).turned(turned));
    parts.push(Part::new("rotor-bar", bar, [0.0, back + 0.010, 0.0], [0.1, 0.1, 0.1]).turned(turned));
    out.extend(parts.into_iter().map(|p| p.carried(rot, at)));
}

/// A motor that swings an arm whose shoulder is at `at`, about `axis` (of length 1, a positive turn right-handed about
/// it): the arm's hub, `wide` along the axis, and behind it the motor, its up towards `up`, with a bracket up to `height`
/// above the shoulder. Gives the motor's plug.
pub fn swing_drive(out: &mut Vec<Part>, at: V3, axis: V3, up: V3, wide: f64, height: f64, m: Motor) -> [V3; 2] {
    let rot = facing(scale(axis, -1.0), up);
    let place = add(at, scale(axis, -0.5 * wide));
    let hub = Shape::Cylinder { radius: 0.55 * wide, length: 1.04 * wide };
    out.push(Part::new("arm-hub", hub, at, [0.3, 0.32, 0.36]).facing(rot).seen());
    motor(out, m, &rot, place);
    let half = 0.5 * m.size[2];
    if height > half {
        // Over the gearbox and the housing's near end.
        let long = m.gearbox.map_or(0.0, |[_, l]| l) + 0.4 * m.size[1];
        let size = [0.8 * m.size[0], long, height - half];
        let middle = [0.0, 0.5 * long, half + 0.5 * size[2]];
        out.push(Part::new("bracket", Shape::Box { size }, middle, [0.5, 0.52, 0.55]).carried(&rot, place).seen());
    }
    m.plug(&rot, place)
}

/// A bar clamped at `from` that would end at `straight` and is bent to end at `to`, as a load at its end bends it, w(xi) =
/// (3 xi^2 - xi^3) / 2 of the end's deflection.
pub fn bent_bar(from: V3, straight: V3, to: V3, pieces: usize) -> Vec<V3> {
    (0..=pieces)
        .map(|i| {
            let xi = i as f64 / pieces as f64;
            add(mix(from, straight, xi), scale(sub(to, straight), xi * xi * (1.5 - 0.5 * xi)))
        })
        .collect()
}

/// An electric cylinder between the joints at `base` and `end`, its housing on the base's: `closed` long at its shortest,
/// its housing `width` across and its rod half that. Its motor stands beside it, towards `side`, and drives the screw over a
/// belt at the foot: a positive turn of a screw with a right-hand thread, anticlockwise seen from the joint below, pushes the
/// rod out. Gives the motor's plug.
pub fn electric_cylinder(
    out: &mut Vec<Part>,
    [base, end]: [V3; 2],
    closed: f64,
    width: f64,
    side: V3,
    m: Motor,
) -> [V3; 2] {
    let u = unit(sub(end, base));
    let (rot, silver) = (facing(u, side), [0.85, 0.86, 0.9]);
    let at = |up: f64, beside: f64| add(base, apply(&rot, [0.0, up, beside]));
    let foot = 0.9 * width;
    let housing = Shape::Segment { to: at(0.9 * closed, 0.0), width };
    out.push(Part::new("cylinder", housing, at(foot, 0.0), [0.75, 0.75, 0.78]).facing(rot));
    let rod = Shape::Segment { to: end, width: 0.5 * width };
    out.push(Part::new("rod", rod, sub(end, scale(u, 0.95 * closed - foot)), silver).facing(rot));
    let beside = 0.5 * width + 0.5 * m.size[2] + 0.008;
    let case = Shape::Box { size: [m.size[0], 0.035, beside + 0.5 * width + 0.5 * m.size[2]] };
    let middle = 0.5 * (beside + 0.5 * m.size[2] - 0.5 * width);
    out.push(Part::new("belt-case", case, at(foot + 0.0175, middle), [0.3, 0.32, 0.36]).facing(rot).seen());
    let place = at(foot + 0.035, beside);
    motor(out, m, &rot, place);
    // The fork the foot turns in, and a ball at each joint.
    let fork = Shape::Segment { to: at(foot, 0.0), width: 0.55 * width };
    out.push(Part::new("fork", fork, base, [0.4, 0.42, 0.46]).facing(rot).seen());
    for (joint, id) in [(base, "base-joint"), (end, "ball-joint")] {
        let ball = Shape::Cylinder { radius: 0.45 * width, length: 0.8 * width };
        out.push(Part::new(id, ball, joint, [0.7, 0.7, 0.74]).facing(facing(cross(u, side), u)).seen());
    }
    m.plug(&rot, place)
}

/// What holds the box `load` at the flange `from`, `wide` across; only to be seen. Where there is room between them, a stem
/// with a plate of four suction cups on the load's nearest face; where they touch, two jaws about its narrower sides.
pub fn gripper(out: &mut Vec<Part>, from: V3, load: &Part, wide: f64) {
    let Shape::Box { size } = load.shape else { return };
    let (alloy, half) = ([0.35, 0.36, 0.4], size.map(|s| 0.5 * s));
    // All in the load's own frame, from its middle; `up` is the edge along which the flange lies outside it.
    let tool = apply(&transpose(&load.rot), sub(from, load.pos));
    let up = (1..3).fold(0, |a, b| if tool[b].abs() * half[a] > tool[a].abs() * half[b] { b } else { a });
    let (u, v) = ((up + 1) % 3, (up + 2) % 3);
    let gap = tool[up].abs() - half[up];
    let on = |by: f64, a: f64, b: f64| {
        let mut p = [0.0; 3];
        (p[up], p[u], p[v]) = (if tool[up] < 0.0 { -by } else { by }, a, b);
        p
    };
    let slab = |id, size: V3, at| Part::new(id, Shape::Box { size: size.map(f64::abs) }, at, alloy);
    let mut parts = Vec::new();
    if gap > 0.02 {
        let (deep, plate) = ((0.35 * gap).min(0.03), (0.7 * size[u].min(size[v])).clamp(0.02, 0.3));
        let near = |i: usize| tool[i].clamp(0.5 * plate - half[i], half[i] - 0.5 * plate);
        let (a, b) = (near(u), near(v));
        parts.push(slab("gripper-plate", on(0.4 * deep, plate, plate), on(half[up] + 0.8 * deep, a, b)));
        for (s, t) in [(-0.3, -0.3), (0.3, -0.3), (-0.3, 0.3), (0.3, 0.3)] {
            let cup = Shape::Cylinder { radius: 0.17 * plate, length: 0.6 * deep };
            let at = on(half[up] + 0.3 * deep, a + s * plate, b + t * plate);
            let axis = facing(on(1.0, 0.0, 0.0), on(0.0, 1.0, 0.0));
            parts.push(Part::new("gripper-cup", cup, at, [0.12; 3]).facing(axis));
        }
        let end = on(half[up] + deep, a, b);
        let stem = Shape::Cylinder { radius: 0.5 * wide, length: norm(sub(tool, end)) };
        let along = facing(sub(tool, end), on(0.0, 1.0, 0.0));
        parts.push(Part::new("gripper", stem, mix(tool, end, 0.5), alloy).facing(along));
    } else {
        // Across the narrower side, on the jaws' own bar.
        let narrow = size[u] <= size[v];
        let side = |by: f64, a: f64, b: f64| if narrow { on(by, a, b) } else { on(by, b, a) };
        let (reach, thick) = (half[if narrow { u } else { v }], 0.012);
        let broad = (0.5 * size[if narrow { v } else { u }]).min(0.05);
        parts.push(slab("gripper", side(thick, 2.0 * (reach + thick), broad), side(half[up] + 0.5 * thick, 0.0, 0.0)));
        for s in [-1.0, 1.0] {
            let at = side(0.7 * half[up], s * (reach + 0.5 * thick), 0.0);
            parts.push(slab("gripper-jaw", side(0.6 * half[up], thick, broad), at));
        }
    }
    out.extend(parts.into_iter().map(|p| p.carried(&load.rot, load.pos).seen()));
}

/// A plate with its corners at `corners`, in order round it; only to be seen.
pub fn deck(out: &mut Vec<Part>, corners: &[V3], thickness: f64, color: [f32; 3]) {
    let centre = scale(corners.iter().fold([0.0; 3], |sum, p| add(sum, *p)), 1.0 / corners.len() as f64);
    let round = |i: usize| cross(sub(corners[i], centre), sub(corners[(i + 1) % corners.len()], centre));
    let normal = (0..corners.len()).map(round).fold([0.0; 3], add);
    // Counter-clockwise in its own (x, z) is clockwise about its own y.
    let rot = facing(scale(normal, -1.0), sub(corners[0], centre));
    let own = transpose(&rot);
    let flat = |p: &V3| {
        let p = apply(&own, sub(*p, centre));
        [p[0], p[2]]
    };
    let shape = Shape::Prism { outline: corners.iter().map(flat).collect(), length: thickness };
    out.push(Part::new("platform-deck", shape, centre, color).facing(rot).seen());
}

/// A limit stop: a rubber buffer on a bracket, its face at `at`, pointing along `towards`, the bracket reaching from it by
/// `foot` to what it is bolted to; only to be seen.
pub fn limit_stop(out: &mut Vec<Part>, at: V3, towards: V3, foot: V3) {
    let (rot, reach) = (facing(scale(towards, -1.0), scale(foot, -1.0)), norm(foot));
    let bracket = Shape::Box { size: [0.03, 0.006, reach + 0.012] };
    out.extend(
        [
            Part::new("limit-stop", Shape::Cylinder { radius: 0.009, length: 0.016 }, [0.0, 0.008, 0.0], [0.12; 3]),
            Part::new("limit-stop-bracket", bracket, [0.0, 0.019, 0.5 * (0.012 - reach)], [0.6, 0.62, 0.65]),
        ]
        .map(|p| p.carried(&rot, at).seen()),
    );
}

/// The feet of a plate that stands on edge across the scene's depth: at each of the places `at` along x a bar on the floor
/// at the height `floor`, `reach` before the plate's front and behind its back (`faces`, their y), each with a rib up the
/// plate; only to be seen.
pub fn wall_feet(out: &mut Vec<Part>, at: [f64; 2], faces: [f64; 2], floor: f64, reach: [f64; 2]) {
    const BAR: f64 = 0.05;
    for x in at {
        for (face, way, reach) in [(faces[0], -1.0, reach[0]), (faces[1], 1.0, reach[1])] {
            let bar = Shape::Box { size: [BAR, reach, BAR] };
            let middle = [x, face + way * 0.5 * reach, floor + 0.5 * BAR];
            out.push(Part::new("brace-beam", bar, middle, [0.2, 0.22, 0.26]).seen());
            // A right-angled triangle about the middle of its room, seen from the side: along the bar and up the plate.
            let (long, high) = (0.8 * reach, 1.1 * reach);
            let corners = [[0.0, 0.0], [long, 0.0], [0.0, high]].map(|[u, v]| [u - 0.5 * long, v - 0.5 * high]);
            let place = [x, face + way * 0.5 * long, floor + BAR + 0.5 * high];
            // The own x away from the plate, the own z up.
            let rot = facing([-way, 0.0, 0.0], [0.0, 0.0, 1.0]);
            let rib = Shape::Prism { outline: corners.into(), length: 0.01 };
            out.push(Part::new("brace-rib", rib, place, [0.2, 0.22, 0.26]).facing(rot).seen());
        }
    }
}

/// How high a `levelling_foot` is, m.
pub const FOOT: f64 = 0.055;

/// The levelling foot of a leg, its plate on the floor at `at` and its spindle up into the leg, which ends `FOOT` higher; only
/// to be seen.
pub fn levelling_foot(out: &mut Vec<Part>, at: V3) {
    let up = facing([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]);
    for (id, radius, low, high) in [("foot", 0.035, 0.0, 0.014), ("foot-spindle", 0.008, 0.014, FOOT + 0.01)] {
        let shape = Shape::Cylinder { radius, length: high - low };
        let part = Part::new(id, shape, add(at, [0.0, 0.0, 0.5 * (low + high)]), [0.1; 3]);
        out.push(part.facing(up).seen());
    }
}

/// A bearing block for a screw or shaft of `radius` that runs along the own y of `rot` through `at`; only to be seen.
pub fn bearing_block(out: &mut Vec<Part>, rot: &M3, at: V3, radius: f64) {
    let size = [4.0 * radius, (1.6 * radius).max(0.012), 4.0 * radius];
    let ring = Shape::Cylinder { radius: 1.6 * radius, length: 1.12 * size[1] };
    out.extend(
        [
            Part::new("bearing-block", Shape::Box { size }, [0.0; 3], [0.5, 0.52, 0.55]),
            Part::new("bearing", ring, [0.0; 3], [0.72, 0.72, 0.75]),
        ]
        .map(|p| p.carried(rot, at).seen()),
    );
}

/// A coupling between a motor's shaft and what it drives, about `at` along the own y of `rot`, turned by `angle`; only to be
/// seen.
pub fn coupling(out: &mut Vec<Part>, rot: &M3, at: V3, radius: f64, length: f64, angle: f64) {
    let hub = |y: f64, share: f64, color| {
        Part::new("coupling", Shape::Cylinder { radius, length: share * length }, [0.0, y * length, 0.0], color)
            .turned(angle)
    };
    let (alloy, spider) = ([0.7, 0.71, 0.74], [0.75, 0.15, 0.1]);
    let screw = {
        let (s, c) = angle.sin_cos();
        let shape = Shape::Box { size: [0.12 * radius, 0.2 * length, 0.3 * radius] };
        Part::new("coupling-mark", shape, [radius * c, 0.3 * length, radius * s], [0.1; 3]).turned(angle)
    };
    // The two shaft ends it joins.
    let shaft = Shape::Cylinder { radius: 0.5 * radius, length: 1.7 * length };
    let shaft = Part::new("shaft", shaft, [0.0; 3], [0.75, 0.75, 0.78]).turned(angle);
    let parts = [hub(-0.29, 0.42, alloy), hub(0.0, 0.16, spider), hub(0.29, 0.42, alloy), screw, shaft];
    out.extend(parts.map(|p| p.carried(rot, at).seen()));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{Arrow, Scene};

    fn near(a: V3, b: V3) -> bool {
        norm(sub(a, b)) < 1e-9
    }

    /// A load of 0.1 x 0.1 x 0.08 m whose top is 60 mm under the flange hangs on cups: their mouths lie on its top, at
    /// z = -0.06, however the load is turned with its flange. One right under the flange is held between two jaws that touch
    /// its sides, 0.05 m from its middle.
    #[test]
    fn a_gripper_touches_its_load() {
        for turn in [UPRIGHT, facing([0.6, 0.0, 0.8], [0.0, 1.0, 0.0])] {
            let load = |z: f64| {
                let shape = Shape::Box { size: [0.1, 0.1, 0.08] };
                Part::new("payload", shape, apply(&turn, [0.0, 0.0, z]), [0.2, 0.7, 0.3]).facing(turn)
            };
            let own = |p: &Part| apply(&transpose(&turn), p.pos);
            let mut out = Vec::new();
            gripper(&mut out, [0.0; 3], &load(-0.1), 0.04);
            let cups: Vec<_> = out.iter().filter(|p| p.id == "gripper-cup").collect();
            assert_eq!(cups.len(), 4);
            for cup in cups {
                let Shape::Cylinder { length, .. } = cup.shape else { panic!() };
                assert!((own(cup)[2] - 0.5 * length + 0.06).abs() < 1e-9, "{:?}", own(cup));
                assert!(own(cup)[0].abs() < 0.05 && own(cup)[1].abs() < 0.05);
            }
            let mut out = Vec::new();
            gripper(&mut out, [0.0; 3], &load(-0.05), 0.04);
            for jaw in out.iter().filter(|p| p.id == "gripper-jaw") {
                let Shape::Box { size } = jaw.shape else { panic!() };
                let (at, thick) = (own(jaw), size[0].min(size[1]));
                let aside = at[0].abs().max(at[1].abs());
                assert!((aside - 0.5 * thick - 0.05).abs() < 1e-9, "{at:?}");
                assert!(at[2] < -0.01 && at[2] > -0.09);
            }
            assert!(out.iter().all(|p| p.visual));
        }
    }

    /// Two pulleys of radius 0.05 and 0.03 m, 0.4 m apart, a closed belt round both counter-clockwise: by hand its length is
    /// 2 sqrt(0.4^2 - 0.02^2) + pi (0.05 + 0.03) + 2 * 0.02 asin(0.02 / 0.4) = 0.7989994 + 0.2513274 + 0.0020008 =
    /// 1.0523276 m. Crossed (the second the other way round): 2 sqrt(0.4^2 - 0.08^2) + (pi + 2 asin(0.2)) 0.08 =
    /// 0.7838367 + 0.2835451 = 1.0673818 m. Every point is on a pulley's circle or between two that are, and every straight run is
    /// square to the radius it leaves at.
    #[test]
    fn a_belt_runs_tangentially_round_its_pulleys() {
        for (second, by_hand) in [(0.03, 1.0523276), (-0.03, 1.0673818)] {
            let round = [([0.0, 0.0], 0.05), ([0.4, 0.0], second)];
            let (points, along) = round_pulleys(&round, true);
            assert!((along.last().unwrap() - by_hand).abs() < 1e-6, "{second}: {}", along.last().unwrap());
            for (k, (c, r)) in round.iter().enumerate() {
                let on = &points[k * (ARC + 1)..(k + 1) * (ARC + 1)];
                assert!(on.iter().all(|p| ((p[0] - c[0]).hypot(p[1] - c[1]) - r.abs()).abs() < 1e-12), "{on:?}");
                let (leaves, next) = (on[ARC], points[(k + 1) * (ARC + 1)]);
                let square = (leaves[0] - c[0]) * (next[0] - leaves[0]) + (leaves[1] - c[1]) * (next[1] - leaves[1]);
                assert!(square.abs() < 1e-12, "{square}");
            }
        }
        // From a clamp on the left under a roller of 0.1 m to a point straight above its right side: a quarter turn.
        let (points, along) = round_pulleys(&[([-1.0, -0.1], 0.0), ([0.0, 0.0], 0.1), ([0.1, 1.0], 0.0)], false);
        assert!((along.last().unwrap() - (2.0 + 0.1 * PI / 2.0)).abs() < 1e-12, "{along:?}");
        assert!((points[1][0]).abs() < 1e-12 && (points[1][1] + 0.1).abs() < 1e-12, "{:?}", points[1]);
    }

    /// A quarter turn about y half way is an eighth of one; a frame that faces somewhere keeps its handedness.
    #[test]
    fn turns_go_evenly_and_frames_are_right_handed() {
        let quarter = about([0.0, 1.0, 0.0], PI / 2.0);
        let half = between_turns(&UPRIGHT, &quarter, 0.5);
        assert!(near(apply(&half, [1.0, 0.0, 0.0]), [0.5f64.sqrt(), 0.0, -(0.5f64.sqrt())]), "{half:?}");
        for y in [[0.0, 0.0, 1.0], [0.3, -0.5, 0.2], [1.0, 0.0, 0.0]] {
            let [a, b, c] = columns(&facing(y, [0.0, 0.0, 1.0]));
            assert!(near(cross(a, b), c) && near(b, unit(y)), "{y:?}");
        }
        assert_eq!(FLAT, facing([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]).map(|r| r.map(|v| v + 0.0)));
    }

    /// A nut the screw would hold at 0.5 m stands 0.02 mm short of it: 100 times as large that is 2 mm. One that has slipped
    /// 5 mm is drawn there and the first millimetre of it 99 times more, not all of it.
    #[test]
    fn a_drives_give_is_drawn_larger_and_a_slip_is_not() {
        assert!((give(0.5, 0.49998, 100.0) - 0.498).abs() < 1e-12 && give(0.5, 0.49998, 1.0) == 0.49998);
        assert!((give(0.5, 0.495, 100.0) - (0.495 - 0.099)).abs() < 1e-12);
    }

    /// From the x axis to 170 degrees at 1 m, by hand in steps of 42.5 degrees: every point 1 m from the middle, rising
    /// evenly, the last where it should end; to 190 degrees it goes round the other side.
    #[test]
    fn a_cable_is_led_round_the_middle() {
        let at = |deg: f64, z: f64| [deg.to_radians().cos(), deg.to_radians().sin(), z];
        for (deg, by_hand) in [(170.0, 42.5), (190.0, -42.5)] {
            let way = led_round([1.0, 0.0, 0.0], at(deg, 0.4));
            assert_eq!(way.len(), 5);
            for (k, p) in way.iter().enumerate() {
                assert!(norm(sub(*p, at(k as f64 * by_hand, 0.1 * k as f64))) < 1e-12, "{deg}, {k}: {p:?}");
            }
        }
    }

    /// A chain of 1 m and a radius of 0.05 m: its runs are 1 - 0.05 pi = 0.842920 m. With the moving end 0.3 m on, the loop
    /// begins (0.842920 + 0.3) / 2 = 0.571460 m from the fixed end and reaches 0.621460 m; moved on by 0.2 m it goes 0.1 m.
    /// A line of 1.2 m between points 1 m apart level is as long (to the parabola's 32 chords).
    #[test]
    fn chains_and_hoses_keep_their_length() {
        let far = |way: f64| {
            let mut parts = Vec::new();
            let end = cable_chain(&mut parts, [0.0; 3], [way, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.05, 1.0);
            assert!(near(end, [way, 0.0, 0.1]) && parts.len() == 33 && parts.iter().all(|p| p.visual));
            parts.iter().map(|p| p.pos[0]).fold(0.0, f64::max)
        };
        assert!((far(0.3) - 0.62146).abs() < 0.002, "{}", far(0.3));
        assert!((far(0.5) - far(0.3) - 0.1).abs() < 0.002);
        let hose = hanging([0.0; 3], [1.0, 0.0, 0.0], 1.2, 32);
        let long: f64 = hose.windows(2).map(|p| norm(sub(p[1], p[0]))).sum();
        assert!((long - 1.2).abs() < 1e-6 && hose[16][2] < -0.25, "{long} {:?}", hose[16]);
    }

    /// Up 1 m and along 1 m with bends of 0.1 m, 60 pieces each. The corner's pole and those 0.1 m either side of it: the line
    /// passes at (0.1, 0) / 6 + 4 (0, 0) / 6 + (0, -0.1) / 6 from the corner, 0.1 sqrt(2) / 6 = 23.6 mm off. There its first
    /// derivative is half of what lies between those two, 0.1 / sqrt(2), and its second 0.1 sqrt(2) square to it: a radius of
    /// (0.1 / sqrt(2))^2 / (0.1 sqrt(2)) = 35.36 mm. A little to either side, 0.055 of a span off, the same formula has its
    /// tightest: 33.04 mm. Its bend begins from nothing and has no jump: cut 20 times finer, the greatest step from one piece to
    /// the next is 20 times smaller, where a corner or an arc set to a straight would keep its step.
    #[test]
    fn a_cable_lies_in_even_bends() {
        let corner = [[0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0]];
        let way = laid(&corner, 0.1, 60);
        assert_eq!(way.len(), 121);
        assert!(near(way[0], [0.0; 3]) && near(way[120], [1.0, 0.0, 1.0]));
        assert!(near(sub(way[60], [0.0, 0.0, 1.0]), [0.1 / 6.0, 0.0, -0.1 / 6.0]), "{:?}", way[60]);
        let bends = |way: &[V3]| -> Vec<f64> {
            let bend = |p: &[V3]| {
                let (a, b) = (sub(p[1], p[0]), sub(p[2], p[1]));
                2.0 * norm(cross(a, b)) / (norm(a) * norm(b) * norm(sub(p[2], p[0])))
            };
            way.windows(3).map(bend).collect()
        };
        // Finer, for the radii: a circle through three points reads the mean of what lies between them.
        let fine = bends(&laid(&corner, 0.1, 1200));
        let tightest = 1.0 / fine.iter().copied().fold(0.0, f64::max);
        assert!((1.0 / fine[1199] - 0.1 * 0.125f64.sqrt()).abs() < 1e-4, "{} m", 1.0 / fine[1199]);
        assert!((tightest - 0.03304).abs() < 1e-5, "{tightest} m");
        let step = |bends: &[f64]| bends.windows(2).map(|b| (b[1] - b[0]).abs()).fold(0.0, f64::max);
        let coarse = bends(&way);
        let finer = step(&coarse) / step(&fine);
        assert!(finer > 18.0 && finer < 25.0 && coarse[0] < 1e-6, "{finer}");
    }

    /// A cable that would run straight through a motor's housing, 0.1 m wide: it goes round it, never nearer than the 8 mm, and
    /// nowhere turns by more than half a right angle from one piece to the next.
    #[test]
    fn a_cable_goes_round_a_motor_without_a_kink() {
        let mut out = vec![Part::new(MOTOR_PART, Shape::Box { size: [0.1; 3] }, [0.0; 3], [0.5; 3])];
        motor_cable(&mut out, &[[-0.4, 0.0, 0.01], [-0.2, 0.0, 0.01], [0.2, 0.0, 0.01], [0.4, 0.0, 0.01]]);
        let way: Vec<V3> = out.iter().filter(|p| p.id == "motor-cable").map(|p| p.pos).collect();
        assert_eq!(way.len(), 18);
        assert!(way.iter().all(|p| p.iter().any(|v| v.abs() > 0.05 + 0.0079)), "{way:?}");
        let turn = |p: &[V3]| dot(unit(sub(p[1], p[0])), unit(sub(p[2], p[1])));
        assert!(way.windows(3).all(|p| turn(p) > 0.5f64.sqrt()), "{way:?}");
    }

    /// A motor whose shaft points along +x: its gearbox lies behind the output, its housing behind that, the hub at the far
    /// end; its rotor's positive turn goes counter-clockwise seen looking at the shaft's end, that is about +x, right-handed:
    /// by a quarter turn the bar, first along the own x, goes to the own z.
    #[test]
    fn a_motor_stands_behind_its_output_and_turns_about_its_shaft() {
        let shaft = [1.0, 0.0, 0.0];
        let rot = facing(scale(shaft, -1.0), [0.0, 0.0, 1.0]);
        let drawn = |rotor: f64, reversed: bool| {
            let mut out = Vec::new();
            let size = [0.08, 0.14, 0.08];
            motor(
                &mut out,
                Motor { size, gearbox: Some([0.03, 0.06]), rotor, reversed, color: [0.5; 3] },
                &rot,
                [1.0, 2.0, 3.0],
            );
            out
        };
        let parts = drawn(0.0, false);
        let at = |id: &str| parts.iter().find(|p| p.id == id).unwrap().pos;
        assert!(near(at("gearbox"), [0.97, 2.0, 3.0]) && near(at("motor"), [0.87, 2.0, 3.0]), "{parts:?}");
        assert!(at("rotor-bar")[0] < 0.8);
        for (reversed, sense) in [(false, 1.0), (true, -1.0)] {
            let bar = |rotor| drawn(rotor, reversed).pop().unwrap().axes()[0];
            assert!(dot(cross(bar(0.0), bar(0.1)), shaft) * sense > 0.0);
        }
    }

    /// Between two scenes 10 ms apart, at 4 ms: a place goes 0.4 of the way, a turn of 5 rad 0.4 of it (not the short way
    /// back), a force too. What jumped 2 m in that time stays where the nearer scene has it, what only one of the two has is
    /// there while that one is the nearer, and parts are matched by which one of their name they are.
    #[test]
    fn a_scene_between_two_goes_evenly_from_one_to_the_other() {
        let part = |id, x: f64| Part::new(id, Shape::Box { size: [0.1; 3] }, [x, 0.0, 0.0], [0.5; 3]);
        let arrow = |f: f64| Arrow { pos: [0.0; 3], force: [f, 0.0, 0.0], owner_key: "a" };
        let a = Scene {
            time: 1.0,
            parts: vec![part("a", 0.0), part("b", 0.0), part("b", 1.0)],
            arrows: vec![arrow(10.0)],
            tool: Some([0.0; 3]),
            ..Default::default()
        };
        let b = Scene {
            time: 1.01,
            parts: vec![part("new", 9.0), part("a", 0.1).turned(5.0), part("b", 0.2), part("b", 3.0)],
            arrows: vec![arrow(20.0)],
            tool: Some([0.1, 0.0, 0.0]),
            ..Default::default()
        };
        let at = |t: f64| a.between(&b, t);
        let (early, late) = (at(1.004), at(1.006));
        let x = |s: &Scene, id: &str, nth: usize| s.parts.iter().filter(|p| p.id == id).nth(nth).unwrap().pos[0];
        assert!((x(&early, "a", 0) - 0.04).abs() < 1e-9 && (early.parts[0].angle - 2.0).abs() < 1e-9);
        assert!((x(&early, "b", 0) - 0.08).abs() < 1e-9 && x(&early, "b", 1) == 1.0 && x(&late, "b", 1) == 3.0);
        assert!(early.parts.len() == 3 && late.parts.len() == 4);
        assert!((early.arrows[0].force[0] - 14.0).abs() < 1e-9 && (early.tool.unwrap()[0] - 0.04).abs() < 1e-9);
        assert!((late.time - 1.006).abs() < 1e-12 && at(0.5).parts == a.parts && at(2.0).parts == b.parts);
    }
}
