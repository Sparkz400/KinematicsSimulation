//! Edges into points and faces into triangles. An edge is sampled once, by its curve, and both faces at it take the same
//! points; a face is laid out flat in the parameters of its surface, cut open where the surface closes on itself, and
//! filled there. Every edge of a triangle also has its middle on the true curve or surface: through the six points runs
//! a curved triangle, and the mass figures are integrated over those (`moments`), some hundred times nearer to the truth
//! than over the flat ones that are drawn.

use super::geom::{Curve, Frame, SAME, Shape, Surface, away};
use super::part21::File;
use super::triangulate::{P2, area, inside, triangulate, turn};
use super::{sub, unit};
use crate::rigid::{V3, add, cross, dot};
use std::f64::consts::PI;

/// The points of an edge, and one on the curve between each two.
pub struct Edge {
    pub points: Vec<V3>,
    pub mids: Vec<V3>,
}

fn middle(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| 0.5 * (a[i] + b[i]))
}

/// The most a curve is turned within one piece, however small it is: twelve pieces a turn.
const BEND: f64 = PI / 6.0;

/// Into how many equal pieces `a` to `b` has to be cut for each to stay within `tolerance` of its chord. `None` where the
/// work allowed is used up.
fn pieces(at: &dyn Fn(f64) -> V3, a: f64, b: f64, tolerance: f64, file: &File) -> Option<usize> {
    const MOST: usize = 1000;
    let mut n = 1;
    loop {
        let mut more: f64 = 1.0;
        if !file.burn(200 * n) {
            return None;
        }
        for i in 0..n {
            let p = [0.0, 0.25, 0.5, 0.75, 1.0].map(|k| at(a + (b - a) * (i as f64 + k) / n as f64));
            let chord = sub(p[4], p[0]);
            let long = dot(chord, chord);
            for q in &p[1..4] {
                let d = sub(*q, p[0]);
                let s = if long > 0.0 { (dot(d, chord) / long).clamp(0.0, 1.0) } else { 0.0 };
                more = more.max((away(d, chord.map(|c| c * s)) / tolerance).sqrt());
            }
            // A corner never gets blunter: from some pieces on only the distance counts.
            if let (Some(first), Some(second), true) = (unit(sub(p[2], p[0])), unit(sub(p[4], p[2])), n < 24) {
                more = more.max(dot(first, second).clamp(-1.0, 1.0).acos() / (0.5 * BEND));
            }
        }
        if !(more > 1.0 + 1e-6) || n >= MOST {
            return Some(n);
        }
        n = ((n as f64 * more).ceil() as usize).clamp(n + 1, MOST);
    }
}

/// The edge from `from` to `to` along `curve`, run backwards where `back`. One point where it has no length. `None` where the
/// work allowed is used up.
pub fn edge(curve: &Curve, back: bool, from: V3, to: V3, tolerance: f64, file: &File) -> Option<Edge> {
    let point = Edge { points: vec![from], mids: Vec::new() };
    if let Curve::Line(..) = curve {
        let line = || Edge { points: vec![from, to], mids: vec![middle(from, to)] };
        return Some(if from == to { point } else { line() });
    }
    let (mut a, mut b) = (curve.find(from, file), curve.find(to, file));
    match (curve.period(), curve.ends()) {
        (Some(period), _) if from == to => b = if back { a - period } else { a + period },
        (Some(period), _) => {
            if back && b >= a {
                b -= period * ((b - a) / period).floor().max(0.0);
                b -= if b >= a { period } else { 0.0 };
            } else if !back && b <= a {
                b += period * ((a - b) / period).floor().max(0.0);
                b += if b <= a { period } else { 0.0 };
            }
        }
        (None, Some([start, end])) if from == to => {
            if away(curve.eval(start).0, curve.eval(end).0) > 10.0 * SAME {
                return Some(point);
            }
            (a, b) = if back { (end, start) } else { (start, end) };
        }
        _ if from == to => return Some(point),
        _ => {}
    }
    let mut stops = curve.breaks(a.min(b), a.max(b), file)?;
    if b < a {
        stops.reverse();
    }
    stops.insert(0, a);
    stops.push(b);
    let at = |t: f64| curve.eval(t).0;
    let mut out = Edge { points: vec![from], mids: Vec::new() };
    for w in stops.windows(2) {
        // Two at least: an edge of one piece could fall on another edge between the same corners.
        let n = pieces(&at, w[0], w[1], tolerance, file)?.max(if stops.len() == 2 { 2 } else { 1 });
        for i in 0..n {
            let t = |k: f64| w[0] + (w[1] - w[0]) * (i as f64 + k) / n as f64;
            out.mids.push(at(t(0.5)));
            out.points.push(at(t(1.0)));
        }
    }
    *out.points.last_mut().expect("it has one") = to;
    Some(out)
}

pub struct FaceMesh {
    pub points: Vec<V3>,
    /// By `Su x Sv`.
    pub normals: Vec<V3>,
    /// Counter-clockwise seen against the normal. Some have two corners in one place, at a pole.
    pub triangles: Vec<[u32; 3]>,
    /// The points on the true surface between the corners 0 and 1, 1 and 2, 2 and 0.
    pub mids: Vec<[V3; 3]>,
}

/// A corner of the face laid out flat.
#[derive(Debug, Clone, Copy)]
struct Corner {
    uv: P2,
    at: V3,
    /// The point on the edge to the next corner; `None`: the surface's at the middle.
    mid: Option<V3>,
}

/// A closed line of corners, and how many turns it makes round the surface in u and v.
#[derive(Debug, Clone)]
struct Ring {
    corners: Vec<Corner>,
    turns: [i32; 2],
}

/// The u (0) or v (1) of the corners between `from` and `to`, in that order: a pole is given as many corners, for the
/// lines from it to run straight, as on a cone.
fn row(corners: &[Corner], i: usize, from: f64, to: f64, period: Option<f64>) -> Vec<f64> {
    let (low, high) = (from.min(to), from.max(to));
    let near = 1e-6 * (high - low);
    let own = corners.iter().map(|c| c.uv[i]).map(|u| period.map_or(u, |p| low + (u - low).rem_euclid(p)));
    let mut out: Vec<f64> = own.filter(|u| *u > low + near && *u < high - near).collect();
    out.sort_by(f64::total_cmp);
    out.dedup_by(|a, b| *a - *b < near);
    if from > to {
        out.reverse();
    }
    out
}

impl Ring {
    /// Laid out on the surface, one corner after the other the shorter way. A corner on a pole becomes two: the line
    /// arrives there at one u and leaves at another.
    fn new(surface: &Surface, line: &[(V3, V3)], file: &File) -> Option<Ring> {
        let periods = surface.periods();
        // (the parameter that is fixed at the pole, its value there, where it is)
        let mut poles: Vec<(usize, f64, V3)> = Vec::new();
        for v in surface.poles().into_iter().flatten() {
            poles.push((1, v, surface.eval([0.0, v]).0));
        }
        for u in surface.poles_across().into_iter().flatten() {
            poles.push((0, u, surface.eval([u, 0.0]).0));
        }
        let pole = |p: V3| poles.iter().find(|(_, _, at)| away(p, *at) < SAME);
        let start = line.iter().position(|(p, _)| pole(*p).is_none())?;
        let mut corners: Vec<Corner> = Vec::with_capacity(line.len() + 2);
        let mut waiting: Option<(usize, f64, V3, V3)> = None;
        for k in 0..=line.len() {
            let (at, mid) = line[(start + k) % line.len()];
            if let Some((fixed, value, _)) = pole(at) {
                waiting = Some((*fixed, *value, at, mid));
                continue;
            }
            let mut uv =
                if k == line.len() { corners[0].uv } else { surface.find(at, corners.last().map(|c| c.uv), file) };
            if !uv.iter().all(|v| v.is_finite()) || !file.burn(50) {
                return None;
            }
            if let Some(last) = corners.last().copied() {
                for i in 0..2 {
                    if let Some(period) = periods[i] {
                        uv[i] += ((last.uv[i] - uv[i]) / period).round() * period;
                        // A thread runs round a shaft some dozen times, and none as often as a file has references.
                        if (uv[i] - corners[0].uv[i]).abs() > 1000.0 * period {
                            return None;
                        }
                    }
                }
                if let Some((fixed, value, at, mid)) = waiting.take() {
                    let free = 1 - fixed;
                    if let Some(period) = periods[free] {
                        // The face lies left of its edges: past a pole at low v the line goes on at higher u, and so on.
                        let on = (last.uv[fixed] > value) == (fixed == 1);
                        let ahead = (uv[free] - last.uv[free]).rem_euclid(period);
                        let near = ahead < 1e-6 || period - ahead < 1e-6;
                        uv[free] = last.uv[free]
                            + match (near, on) {
                                (true, true) => period,
                                (true, false) => -period,
                                (false, true) => ahead,
                                (false, false) => ahead - period,
                            };
                    }
                    let mut arrive = last.uv;
                    arrive[fixed] = value;
                    let mut leave = uv;
                    leave[fixed] = value;
                    corners.push(Corner { uv: arrive, at, mid: Some(at) });
                    corners.push(Corner { uv: leave, at, mid: Some(mid) });
                }
            }
            corners.push(Corner { uv, at, mid: Some(mid) });
        }
        let end = corners.pop()?.uv;
        let turns =
            [0, 1].map(|i| periods[i].map_or(0, |period| ((end[i] - corners[0].uv[i]) / period).round() as i32));
        Some(Ring { corners, turns })
    }

    /// With u and v changed about; run the other way for the face to stay at its left.
    fn swap(&mut self) {
        self.corners.iter_mut().for_each(|c| c.uv.swap(0, 1));
        self.turns.swap(0, 1);
        self.reverse();
    }

    /// Run the other way.
    fn reverse(&mut self) {
        let mids: Vec<_> = self.corners.iter().map(|c| c.mid).collect();
        self.corners.reverse();
        let n = mids.len();
        for (i, c) in self.corners.iter_mut().enumerate() {
            c.mid = mids[(2 * n - 2 - i) % n];
        }
        self.turns = self.turns.map(|t| -t);
    }

    fn flat(&self) -> Vec<P2> {
        self.corners.iter().map(|c| c.uv).collect()
    }

    /// The mean v of a line round the surface, by the area below it: exact however it winds on its way.
    fn height(&self, period: f64) -> f64 {
        let along = self.from(0, period);
        let below: f64 = along.windows(2).map(|w| (w[1].uv[0] - w[0].uv[0]) * 0.5 * (w[0].uv[1] + w[1].uv[1])).sum();
        below / (f64::from(self.turns[0]) * period)
    }

    /// The least and the greatest u (0) or v (1).
    fn range(&self, i: usize) -> [f64; 2] {
        self.corners.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], c| [a.min(c.uv[i]), b.max(c.uv[i])])
    }

    fn shift(&mut self, by: P2) {
        for c in &mut self.corners {
            c.uv = [c.uv[0] + by[0], c.uv[1] + by[1]];
        }
    }

    /// The corners once round from corner `i` back to it, a period further.
    fn from(&self, i: usize, period: f64) -> Vec<Corner> {
        let n = self.corners.len();
        let along = f64::from(self.turns[0]) * period;
        (i..=i + n)
            .map(|k| {
                let mut c = self.corners[k % n];
                c.uv[0] += if k >= n { along } else { 0.0 };
                c
            })
            .collect()
    }
}

/// The sphere with its poles where the edges are far from them, so that one edge at least goes round: a sphere has none
/// of its own.
fn best_sphere(f: Frame, r: f64, lines: &[Vec<(V3, V3)>], file: &File) -> Option<Shape> {
    let mut axes: Vec<V3> = vec![f.z, f.x, f.y];
    axes.extend([[1.0, 1.0, 1.0], [1.0, 1.0, -1.0], [1.0, -1.0, 1.0], [-1.0, 1.0, 1.0]]);
    for line in lines {
        axes.push(line.iter().fold([0.0; 3], |sum, (p, _)| add(sum, sub(*p, f.o))));
        // A great circle's middle says nothing, its plane does.
        let turned = line.iter().zip(line.iter().cycle().skip(1));
        axes.push(turned.fold([0.0; 3], |sum, (a, b)| add(sum, cross(sub(a.0, f.o), sub(b.0, f.o)))));
    }
    if !file.burn(axes.len() * lines.iter().map(Vec::len).sum::<usize>()) {
        return None;
    }
    let mut ranked: Vec<(f64, V3)> = axes
        .into_iter()
        .filter_map(unit)
        .map(|axis| {
            let near = lines.iter().flatten().map(|(p, _)| dot(sub(*p, f.o), axis).abs() / r).fold(0.0, f64::max);
            (near, axis)
        })
        .collect();
    ranked.sort_by(|a, b| a.0.total_cmp(&b.0));
    ranked.into_iter().take(12).map(|(_, axis)| Shape::Sphere(Frame::new(f.o, axis, f.x), r)).find(|shape| {
        let surface = Surface { shape: shape.clone(), swapped: false };
        lines.is_empty()
            || lines.iter().any(|line| Ring::new(&surface, line, file).is_some_and(|ring| ring.turns[0] != 0))
    })
}

/// The face on `shape` within `lines` (points, each with the one on the edge to the next), the face to the left of each
/// seen against `Su x Sv`. Without lines the whole of a closed surface. `None` where that makes no face.
pub fn face(shape: &Shape, lines: &[Vec<(V3, V3)>], tolerance: f64, file: &File) -> Option<FaceMesh> {
    let shape = if let Shape::Sphere(f, r) = shape { best_sphere(*f, *r, lines, file)? } else { shape.clone() };
    let mut surface = Surface { shape, swapped: false };
    let mut rings = lines.iter().map(|l| Ring::new(&surface, l, file)).collect::<Option<Vec<_>>>()?;
    if rings.iter().any(|r| r.turns[1] != 0) || (rings.is_empty() && surface.periods()[0].is_none()) {
        surface.swapped = true;
        rings.iter_mut().for_each(Ring::swap);
    }
    if rings.iter().any(|r| r.turns[1] != 0) {
        return None;
    }
    let (mut around, mut holes): (Vec<Ring>, Vec<Ring>) = rings.into_iter().partition(|r| r.turns[0] != 0);
    // Slits and points take nothing away.
    let lined = !holes.is_empty();
    holes.retain(|r| r.corners.len() > 2);
    let largest = (0..holes.len()).max_by(|&a, &b| {
        let size = |i: usize| area(&holes[i].flat()).abs();
        size(a).total_cmp(&size(b))
    });
    let whole = around.is_empty()
        && match largest {
            None if lined => {
                return Some(FaceMesh { points: vec![], normals: vec![], triangles: vec![], mids: vec![] });
            }
            None => true,
            // A hole and no edge about it: in a surface that is closed.
            Some(i) => area(&holes[i].flat()) < 0.0 && closed(&surface),
        };
    if whole && surface.periods()[1].is_some() {
        // Closed both ways: cut along a line first that meets no hole, one way or the other.
        let line = along(&surface, &holes, tolerance, file);
        around = if line.is_some() {
            line
        } else {
            surface.swapped = !surface.swapped;
            holes.iter_mut().for_each(Ring::swap);
            along(&surface, &holes, tolerance, file)
        }?;
    }
    let mut outer = if around.is_empty() && !whole {
        let mut outer = holes.swap_remove(largest?);
        if area(&outer.flat()) < 0.0 {
            outer.reverse();
        }
        outer.corners
    } else {
        band(&surface, around, &holes, tolerance, file)?
    };
    let flat: Vec<P2> = outer.iter().map(|c| c.uv).collect();
    let mut rings = vec![std::ops::Range { start: 0, end: outer.len() }];
    let periods = surface.periods();
    for mut hole in holes {
        if area(&hole.flat()) > 0.0 {
            hole.reverse();
        }
        // The hole's own turn of the surface may be another than the face's.
        let turns =
            |i: usize| periods[i].map_or(vec![0.0], |p| [0.0, 1.0, -1.0, 2.0, -2.0, 3.0].map(|k| k * p).to_vec());
        let shifts = turns(0).into_iter().flat_map(|u| turns(1).into_iter().map(move |v| [u, v]));
        let within = |by: &P2| {
            if !file.burn(25 * flat.len()) {
                return false;
            }
            let count = hole.corners.iter().step_by(hole.corners.len().div_ceil(5));
            let (all, odd) = count.fold((0, 0), |(all, odd), c| {
                (all + 1, odd + usize::from(inside(&flat, [c.uv[0] + by[0], c.uv[1] + by[1]])))
            });
            2 * odd > all
        };
        let by = shifts.into_iter().find(within)?;
        hole.shift(by);
        rings.push(outer.len()..outer.len() + hole.corners.len());
        outer.extend(hole.corners);
    }
    fill(&surface, outer, rings, tolerance, file)
}

/// Closed without any edge.
fn closed(surface: &Surface) -> bool {
    surface.periods()[0].is_some() && (surface.periods()[1].is_some() || surface.poles().iter().all(Option::is_some))
}

/// A value of u (0) or v (1) that no hole reaches over.
fn clear(holes: &[Ring], i: usize, period: f64, file: &File) -> Option<f64> {
    let corners: usize = holes.iter().map(|h| h.corners.len()).sum();
    let blocked = |at: f64| {
        !file.burn(corners)
            || holes.iter().any(|h| {
                let [from, to] = h.range(i);
                (to - at).div_euclid(period) != (from - at).div_euclid(period)
            })
    };
    (0..200).map(|k| period * f64::from(k) / 200.0).find(|at| !blocked(*at))
}

/// A line of one v round the surface that meets no hole, as the lower and the upper edge of a face.
fn along(surface: &Surface, holes: &[Ring], tolerance: f64, file: &File) -> Option<Vec<Ring>> {
    let [Some(period), Some(high)] = surface.periods() else { return None };
    let v = clear(holes, 1, high, file)?;
    let at = |s: f64| surface.eval([s, v]).0;
    let mut stops = vec![0.0];
    stops.extend(surface.breaks(0, 0.0, period, file)?);
    stops.push(period);
    let mut corners = Vec::new();
    for w in stops.windows(2) {
        let n = pieces(&at, w[0], w[1], tolerance, file)?;
        corners.extend((0..n).map(|i| {
            let s = w[0] + (w[1] - w[0]) * i as f64 / n as f64;
            Corner { uv: [s, v], at: at(s), mid: None }
        }));
    }
    let lower = Ring { corners, turns: [1, 0] };
    let mut upper = lower.clone();
    upper.shift([0.0, high]);
    upper.reverse();
    Some(vec![lower, upper])
}

/// Whether the segments a-b and c-d touch.
fn touch(a: P2, b: P2, c: P2, d: P2) -> bool {
    let apart = |i: usize| a[i].max(b[i]) < c[i].min(d[i]) || c[i].max(d[i]) < a[i].min(b[i]);
    !apart(0) && !apart(1) && turn(a, b, c) * turn(a, b, d) <= 0.0 && turn(c, d, a) * turn(c, d, b) <= 0.0
}

/// A face that goes all round the surface, cut open: between two edges that go round, from one to a pole, or the whole
/// surface. The outline runs along the lower edge a full turn, up the cut, back along the upper edge and down the cut.
fn band(surface: &Surface, around: Vec<Ring>, holes: &[Ring], tolerance: f64, file: &File) -> Option<Vec<Corner>> {
    let [Some(period), high] = surface.periods() else { return None };
    if around.iter().any(|r| r.turns[0].abs() != 1) || around.len() > 2 {
        return None;
    }
    let (mut lower, mut upper): (Vec<Ring>, Vec<Ring>) = around.into_iter().partition(|r| r.turns[0] > 0);
    // Two that run the same way: one of them is wrong in the file.
    if lower.len() == 2 {
        let mut other = lower.pop()?;
        other.reverse();
        upper.push(other);
    } else if upper.len() == 2 {
        let mut other = upper.pop()?;
        other.reverse();
        lower.push(other);
    }
    let (mut lower, mut upper) = (lower.pop(), upper.pop());
    if let (Some(a), Some(b)) = (&mut lower, &mut upper) {
        if let Some(high) = high {
            // On a surface closed that way too, the upper is the next one above.
            let up = b.height(period) - a.height(period);
            b.shift([0.0, -high * (up / high - 1e-9).floor()]);
        } else if a.height(period) > b.height(period) {
            a.reverse();
            b.reverse();
            (lower, upper) = (upper, lower);
        }
    }
    let poles = |above: bool, v: f64| surface.poles().into_iter().flatten().find(|p| (*p > v) == above);
    let one = |ring: &Ring| ring.height(period);
    // The poles that close it, `None` where an edge does.
    let (mut south, mut north) = (None, None);
    match (&lower, &upper) {
        (Some(_), Some(_)) => {}
        (Some(a), None) => {
            north = poles(true, one(a));
            if north.is_none() {
                // Only the other side ends somewhere: the edge runs the wrong way in the file.
                south = Some(poles(false, one(a))?);
                let mut ring = lower.take()?;
                ring.reverse();
                upper = Some(ring);
            }
        }
        (None, Some(b)) => {
            south = poles(false, one(b));
            if south.is_none() {
                north = Some(poles(true, one(b))?);
                let mut ring = upper.take()?;
                ring.reverse();
                lower = Some(ring);
            }
        }
        (None, None) => {
            if let ([Some(a), Some(b)], None) = (surface.poles(), high) {
                (south, north) = (Some(a.min(b)), Some(a.max(b)));
            }
        }
    }
    // A pole from u on once round, a corner to each of the edge across.
    let tip = |u: f64, v: f64, way: f64, across: &[Corner]| -> Vec<Corner> {
        let to = u + way * period;
        let mut us = row(across, 0, u, to, Some(period));
        us.insert(0, u);
        us.push(to);
        let at = surface.eval([u, v]).0;
        us.into_iter().map(|u| Corner { uv: [u, v], at, mid: Some(at) }).collect()
    };
    let walls: Vec<&Ring> = holes.iter().chain(&lower).chain(&upper).collect();
    // The cut meets nothing but its two ends.
    let free = |a: P2, b: P2| {
        file.burn(100 * walls.iter().map(|w| w.corners.len()).sum::<usize>())
            && !walls.iter().any(|w| {
                let n = w.corners.len();
                (0..n).any(|i| {
                    let (c, mut d) = (w.corners[i].uv, w.corners[(i + 1) % n].uv);
                    d[0] += if i + 1 == n { f64::from(w.turns[0]) * period } else { 0.0 };
                    let ups = high.map_or(vec![0.0], |h| (-2..=3).map(|k| f64::from(k) * h).collect());
                    [-2.0, -1.0, 0.0, 1.0, 2.0].iter().any(|k| {
                        ups.iter().any(|up| {
                            let move_by = |p: P2| [p[0] + k * period, p[1] + up];
                            let (c, d) = (move_by(c), move_by(d));
                            let shared = |p: P2| {
                                [a, b].iter().any(|e| (e[0] - p[0]).abs() + (e[1] - p[1]).abs() < 1e-9 * (1.0 + period))
                            };
                            !shared(c) && !shared(d) && touch(a, b, c, d)
                        })
                    })
                })
            })
    };
    let few = |n: usize| (0..n).step_by(n.div_ceil(200));
    let (mut a, mut b): (Vec<Corner>, Vec<Corner>);
    match (&lower, &upper) {
        (Some(low), Some(up)) => {
            let cut = |i: usize, j: usize| {
                let (from, to) = (low.corners[i].uv, up.corners[j].uv);
                let turns = ((from[0] - to[0]) / period).round() * period;
                ((to[0] + turns - from[0]).abs(), i, j, turns)
            };
            let first = |mut cuts: Vec<(f64, usize, usize, f64)>| {
                cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
                cuts.into_iter().find(|(_, i, j, turns)| {
                    let to = up.corners[*j].uv;
                    free(low.corners[*i].uv, [to[0] + turns, to[1]])
                })
            };
            // From each corner below to the one above that is nearest in u; aslant only where holes are in the way of all.
            let straight = few(low.corners.len()).filter_map(|i| {
                file.burn(up.corners.len());
                (0..up.corners.len()).map(|j| cut(i, j)).min_by(|x, y| x.0.total_cmp(&y.0))
            });
            let aslant = || few(low.corners.len()).flat_map(|i| few(up.corners.len()).map(move |j| (i, j)));
            let (_, i, j, turns) =
                first(straight.collect()).or_else(|| first(aslant().map(|(i, j)| cut(i, j)).collect()))?;
            a = low.from(i, period);
            b = up.from(j, period);
            b.iter_mut().for_each(|c| c.uv[0] += turns + period);
        }
        (Some(low), None) => {
            let v = north?;
            let i = few(low.corners.len()).find(|&i| free(low.corners[i].uv, [low.corners[i].uv[0], v]))?;
            a = low.from(i, period);
            b = tip(a[0].uv[0] + period, v, -1.0, &a);
        }
        (None, Some(up)) => {
            let v = south?;
            let j = few(up.corners.len()).find(|&j| free(up.corners[j].uv, [up.corners[j].uv[0], v]))?;
            b = up.from(j, period);
            b.iter_mut().for_each(|c| c.uv[0] += period);
            a = tip(b[0].uv[0] - period, v, 1.0, &b);
        }
        (None, None) => {
            let u = clear(holes, 0, period, file)?;
            let even = |i| Corner { uv: [u + period * f64::from(i) / 32.0, 0.0], at: [0.0; 3], mid: None };
            let even: Vec<Corner> = (0..32).map(even).collect();
            a = tip(u, south?, 1.0, &even);
            b = tip(u + period, north?, -1.0, &even);
        }
    }
    let (from, to) = (a.last()?.uv, b[0].uv);
    let on = |s: f64| [from[0] + s * (to[0] - from[0]), from[1] + s * (to[1] - from[1])];
    let n = pieces(&|s| surface.eval(on(s)).0, 0.0, 1.0, tolerance, file)?;
    let cut: Vec<Corner> = (1..n)
        .map(|i| {
            let uv = on(i as f64 / n as f64);
            Corner { uv, at: surface.eval(uv).0, mid: None }
        })
        .collect();
    a.last_mut()?.mid = None;
    b.last_mut()?.mid = None;
    let back = cut.iter().rev().map(|c| Corner { uv: [c.uv[0] - period, c.uv[1]], ..*c });
    let back: Vec<Corner> = back.collect();
    a.extend(cut);
    a.append(&mut b);
    a.extend(back);
    Some(a)
}

/// The lines of u (0) or v (1) between which the surface stays within the tolerance of its chords. `None` where the work
/// allowed is used up.
fn lines(surface: &Surface, dir: usize, ranges: [[f64; 2]; 2], tolerance: f64, file: &File) -> Option<Vec<f64>> {
    let ([a, b], [low, high]) = (ranges[dir], ranges[1 - dir]);
    let mut stops = vec![a];
    stops.extend(surface.breaks(dir, a, b, file)?);
    stops.push(b);
    let mut out = vec![a];
    for w in stops.windows(2) {
        let mut n = 1;
        for i in 0..=8 {
            let other = low + (high - low) * f64::from(i) / 8.0;
            let at = |s: f64| surface.eval(if dir == 0 { [s, other] } else { [other, s] }).0;
            n = n.max(pieces(&at, w[0], w[1], tolerance, file)?);
        }
        out.extend((1..=n).map(|i| w[0] + (w[1] - w[0]) * i as f64 / n as f64));
    }
    Some(out)
}

/// The outline filled with triangles, with points of the surface inside where it is curved.
fn fill(
    surface: &Surface,
    corners: Vec<Corner>,
    rings: Vec<std::ops::Range<usize>>,
    tolerance: f64,
    file: &File,
) -> Option<FaceMesh> {
    const MOST: usize = 100_000;
    let all = Ring { corners, turns: [0; 2] };
    let ranges = [all.range(0), all.range(1)];
    let corners = all.corners;
    // The plane between is measured in cells of the lines: there the surface is as curved one way as the other.
    let cells: [Vec<f64>; 2] = if let Shape::Plane(_) = surface.shape {
        let size = (ranges[0][1] - ranges[0][0]).max(ranges[1][1] - ranges[1][0]);
        ranges.map(|r| vec![r[0], r[0] + size])
    } else {
        // Curved both ways, both add up in the middle of a cell.
        let both = matches!(surface.shape, Shape::Sphere(..) | Shape::Torus(..) | Shape::Turned(..) | Shape::Sheet(_));
        let tolerance = if both { 0.5 * tolerance } else { tolerance };
        let mut cells = [lines(surface, 0, ranges, tolerance, file)?, lines(surface, 1, ranges, tolerance, file)?];
        while cells[0].len() * cells[1].len() > MOST {
            for lines in &mut cells {
                let last = lines.len() - 1;
                let mut i = 0;
                lines.retain(|_| {
                    i += 1;
                    (i - 1) % 2 == 0 || i - 1 == last
                });
            }
        }
        cells
    };
    let to_cells = |uv: P2| -> P2 {
        std::array::from_fn(|i| {
            let lines = &cells[i];
            let k = lines.partition_point(|l| *l <= uv[i]).clamp(1, lines.len() - 1);
            let wide = lines[k] - lines[k - 1];
            (k - 1) as f64 + if wide > 0.0 { (uv[i] - lines[k - 1]) / wide } else { 0.0 }
        })
    };
    let mut flat: Vec<P2> = corners.iter().map(|c| to_cells(c.uv)).collect();
    let mut uvs: Vec<P2> = corners.iter().map(|c| c.uv).collect();
    let mut points: Vec<V3> = corners.iter().map(|c| c.at).collect();
    let mut after: Vec<Option<usize>> = vec![None; corners.len()];
    for r in &rings {
        r.clone().for_each(|i| after[i] = Some(if i + 1 == r.end { r.start } else { i + 1 }));
    }
    let half = |a: P2, b: P2| [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
    // Near a pole a line straight in u and v is bent: beside such an edge of the face a point can be inside in u and v
    // and yet lie past the chord. (start, chord, how far the two lines are apart)
    let mut bent: Vec<(V3, V3, f64)> = Vec::new();
    for (i, c) in corners.iter().enumerate() {
        if let (Some(mid), Some(j)) = (c.mid, after[i]) {
            let off = away(surface.eval(half(c.uv, corners[j].uv)).0, mid);
            if off > tolerance && c.at != corners[j].at {
                bent.push((c.at, sub(corners[j].at, c.at), off));
            }
        }
    }
    let fits = |uv: P2| {
        let (p, su, sv) = surface.eval(uv);
        let up = unit(cross(su, sv)).unwrap_or([0.0; 3]);
        file.burn(100 + 10 * bent.len())
            && !bent.iter().any(|(start, chord, off)| {
                let (d, long) = (sub(p, *start), dot(*chord, *chord).sqrt());
                let (along, left) = (dot(d, *chord) / (long * long), dot(cross(*chord, d), up) / long);
                (-0.1..1.1).contains(&along) && left < tolerance && left > -3.0 * off
            })
    };
    for [i, j] in grid(&flat, &rings, [cells[0].len(), cells[1].len()], file)? {
        if !file.burn(300) {
            return None;
        }
        let uv = [cells[0][i], cells[1][j]];
        if !fits(uv) {
            continue;
        }
        flat.push([i as f64, j as f64]);
        uvs.push(uv);
        points.push(surface.eval(uv).0);
    }
    let mut net = triangulate(flat, &rings, file)?;
    // Where a flat triangle still leaves the surface, by a twist or between far edges, a point is added at the spot.
    let limit = if let Shape::Plane(_) = surface.shape { 0 } else { 12 };
    let mut most = usize::MAX;
    for _ in 0..limit {
        let mut more: Vec<P2> = Vec::new();
        for t in net.corners.iter().filter(|t| net.height(**t) > 3e-4) {
            let [a, b, c] = t.map(|i| i as usize);
            let border = |a: usize, b: usize| after.get(a) == Some(&Some(b));
            let mut check = |uv: P2, flat: V3| {
                if away(surface.eval(uv).0, flat) > 1.5 * tolerance && fits(uv) {
                    more.push(uv);
                }
            };
            for (a, b) in [(a, b), (b, c), (c, a)] {
                if a < b && points[a] != points[b] && !border(a, b) && !border(b, a) {
                    check(half(uvs[a], uvs[b]), middle(points[a], points[b]));
                }
            }
            let third = |i: usize| (uvs[a][i] + uvs[b][i] + uvs[c][i]) / 3.0;
            check([third(0), third(1)], std::array::from_fn(|i| (points[a][i] + points[b][i] + points[c][i]) / 3.0));
        }
        // Many more each time: it leads nowhere.
        if more.is_empty()
            || more.len() > most
            || !file.burn(100 * net.corners.len())
            || uvs.len() + more.len() > 2 * MOST
        {
            break;
        }
        most = 4 * more.len();
        for uv in more {
            uvs.push(uv);
            points.push(surface.eval(uv).0);
            net.add(to_cells(uv), file)?;
        }
    }
    let mut triangles = net.corners;
    let mid = |a: u32, b: u32| {
        let (a, b) = (a as usize, b as usize);
        let own = if after.get(a) == Some(&Some(b)) { corners[a].mid } else { None };
        own.unwrap_or_else(|| surface.eval(half(uvs[a], uvs[b])).0)
    };
    let mut mids: Vec<[V3; 3]> = triangles.iter().map(|[a, b, c]| [mid(*a, *b), mid(*b, *c), mid(*c, *a)]).collect();
    let centre = ranges.map(|r| 0.5 * (r[0] + r[1]));
    let mut normals: Vec<V3> = uvs
        .iter()
        .map(|&[u, v]| {
            let near = |x: f64, c: f64| x + 1e-3 * (c - x);
            // At a pole the surface has no normal: the one beside it.
            [[u, v], [u, near(v, centre[1])], [near(u, centre[0]), v]]
                .into_iter()
                .find_map(|uv| {
                    let (_, su, sv) = surface.eval(uv);
                    let n = cross(su, sv);
                    unit(n).filter(|_| dot(n, n) > 1e-16 * dot(su, su).max(1e-20) * dot(sv, sv).max(1e-20))
                })
                .unwrap_or([0.0, 0.0, 1.0])
        })
        .collect();
    if surface.swapped {
        normals.iter_mut().for_each(|n| *n = n.map(|v| -v));
        triangles.iter_mut().for_each(|t| t.swap(1, 2));
        mids.iter_mut().for_each(|m| m.swap(0, 2));
    }
    Some(FaceMesh { points, normals, triangles, mids })
}

/// The crossings of the lines (`size` of them each way) that lie in the polygon and not close to its edges.
fn grid(flat: &[P2], rings: &[std::ops::Range<usize>], size: [usize; 2], file: &File) -> Option<Vec<[usize; 2]>> {
    const CLOSE: f64 = 0.35;
    if size[0] < 3 || size[1] < 3 {
        return Some(Vec::new());
    }
    // For each line of v: where the polygon crosses it, and what is too near to an edge.
    let mut crossed: Vec<Vec<f64>> = vec![Vec::new(); size[1]];
    let mut taken: Vec<Vec<[f64; 2]>> = vec![Vec::new(); size[1]];
    for ring in rings {
        for i in ring.clone() {
            let (a, b) = (flat[i], flat[if i + 1 == ring.end { ring.start } else { i + 1 }]);
            let (a, b) = if a[1] < b[1] { (a, b) } else { (b, a) };
            let first = (a[1] - CLOSE).ceil().max(0.0) as usize;
            let past = ((b[1] + CLOSE).max(0.0) as usize + 1).min(size[1]);
            if !file.burn(50 * past.saturating_sub(first)) {
                return None;
            }
            for j in first..past {
                let v = j as f64;
                if v > b[1] + CLOSE {
                    break;
                }
                let high = b[1] - a[1];
                let at = |v: f64| {
                    let s = if high > 0.0 { ((v - a[1]) / high).clamp(0.0, 1.0) } else { 0.0 };
                    a[0] + s * (b[0] - a[0])
                };
                if a[1] <= v && b[1] > v {
                    crossed[j].push(at(v));
                }
                let (p, q) = if high > 0.0 { (at(v - CLOSE), at(v + CLOSE)) } else { (a[0], b[0]) };
                taken[j].push([p.min(q) - CLOSE, p.max(q) + CLOSE]);
            }
        }
    }
    let mut out = Vec::new();
    for j in 1..size[1] - 1 {
        crossed[j].sort_by(f64::total_cmp);
        taken[j].sort_by(|a, b| a[0].total_cmp(&b[0]));
        let start = out.len();
        let (mut near, mut end) = (0, f64::NEG_INFINITY);
        for pair in crossed[j].as_chunks::<2>().0 {
            for i in (pair[0].ceil().max(1.0) as usize)..size[0] - 1 {
                let u = i as f64;
                if u > pair[1] {
                    break;
                }
                while near < taken[j].len() && taken[j][near][0] <= u {
                    end = end.max(taken[j][near][1]);
                    near += 1;
                }
                if u > end {
                    out.push([i, j]);
                }
            }
        }
        // There and back: each point is looked for from the one before.
        if j % 2 == 0 {
            out[start..].reverse();
        }
    }
    Some(out)
}

/// Of a body within curved triangles (corners and the middles between 0 and 1, 1 and 2, 2 and 0), what each adds to: the
/// volume, the integrals of x, y, z, and of xx, yy, zz, xy, yz, zx, by the divergence theorem. `out` is relative to `o`.
pub fn moments(corners: [V3; 3], mids: [V3; 3], o: V3, out: &mut [f64; 10]) {
    // Gauss-Legendre on 0..1: five points are exact for the curved one's degree 9, three for the flat one's 5.
    const FIVE: [(f64, f64); 5] = [
        (0.046_910_077_030_668, 0.118_463_442_528_094_5),
        (0.230_765_344_947_158_5, 0.239_314_335_249_683_2),
        (0.5, 0.284_444_444_444_444_4),
        (0.769_234_655_052_841_5, 0.239_314_335_249_683_2),
        (0.953_089_922_969_332, 0.118_463_442_528_094_5),
    ];
    const THREE: [(f64, f64); 3] = [
        (0.112_701_665_379_258_3, 0.277_777_777_777_777_8),
        (0.5, 0.444_444_444_444_444_4),
        (0.887_298_334_620_741_7, 0.277_777_777_777_777_8),
    ];
    let p = corners.map(|p| sub(p, o));
    let m = mids.map(|p| sub(p, o));
    let bulge = [0, 1, 2].map(|i| sub(m[i], middle(p[i], p[(i + 1) % 3])));
    let size = away(p[0], p[1]).max(away(p[1], p[2])).max(away(p[2], p[0]));
    let flat = bulge.iter().all(|b| dot(*b, *b) < 1e-24 * size * size);
    let rule: &[(f64, f64)] = if flat { &THREE } else { &FIVE };
    let (e1, e2) = (sub(p[1], p[0]), sub(p[2], p[0]));
    for (s, ws) in rule {
        for (r, wr) in rule {
            let (b, c) = (*s, (1.0 - s) * r);
            let a = 1.0 - b - c;
            // The flat triangle and what the middles stand out of it, 4 a b and so on.
            let mut x = [0.0; 3];
            let (mut by_b, mut by_c) = (e1, e2);
            for i in 0..3 {
                x[i] = a * p[0][i]
                    + b * p[1][i]
                    + c * p[2][i]
                    + 4.0 * (a * b * bulge[0][i] + b * c * bulge[1][i] + c * a * bulge[2][i]);
                by_b[i] += 4.0 * ((a - b) * bulge[0][i] + c * bulge[1][i] - c * bulge[2][i]);
                by_c[i] += 4.0 * (-b * bulge[0][i] + b * bulge[1][i] + (a - c) * bulge[2][i]);
            }
            let n = cross(by_b, by_c).map(|v| v * ws * wr * (1.0 - s));
            out[0] += dot(x, n) / 3.0;
            for i in 0..3 {
                let j = (i + 1) % 3;
                out[1 + i] += 0.5 * x[i] * x[i] * n[i];
                out[4 + i] += x[i] * x[i] * x[i] * n[i] / 3.0;
                out[7 + i] += 0.5 * x[i] * x[i] * x[j] * n[i];
            }
        }
    }
}
