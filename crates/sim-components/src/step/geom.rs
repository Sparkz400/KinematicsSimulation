//! The curves and surfaces of a STEP file (ISO 10303-42): read, evaluated with their first derivatives, and the parameters
//! of a point on them found. All lengths in m, angles in rad. The surfaces run as the norm has them, so that `Su x Sv` is
//! the surface's normal and a face's `same_sense` means what it says.

use super::part21::{Entity, File, Value};
use super::{Fail, sub, unit};
use crate::rigid::{V3, add, cross, dot};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Coordinates past this are damage, m.
const FAR: f64 = 1e5;
/// Points nearer than this are one, m: a surface that closes to it closes, one that shrinks to it has a pole.
pub const SAME: f64 = 1e-6;
const MAX_DEGREE: usize = 25;

fn times(a: V3, k: f64) -> V3 {
    a.map(|v| v * k)
}
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
pub fn away(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}

/// A right-handed frame: where it is and its unit axes.
#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub o: V3,
    pub x: V3,
    pub y: V3,
    pub z: V3,
}

impl Frame {
    /// With z along `z`, x as near to `x` as that allows (without a usable one: any).
    pub fn new(o: V3, z: V3, x: V3) -> Frame {
        let z = unit(z).unwrap_or([0.0, 0.0, 1.0]);
        // One along z leaves nothing but rounding.
        let square = |x: V3| unit(sub(x, times(z, dot(x, z))).map(|v| if v.abs() < 1e-9 { 0.0 } else { v }));
        let any = if z[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let x = square(x).or_else(|| square(any)).unwrap_or([1.0, 0.0, 0.0]);
        Frame { o, x, y: cross(z, x), z }
    }
    pub fn out(&self, p: V3) -> V3 {
        add(self.o, self.turn(p))
    }
    fn turn(&self, p: V3) -> V3 {
        std::array::from_fn(|i| self.x[i] * p[0] + self.y[i] * p[1] + self.z[i] * p[2])
    }
    fn local(&self, p: V3) -> V3 {
        let d = sub(p, self.o);
        [dot(d, self.x), dot(d, self.y), dot(d, self.z)]
    }
}

/// The basis functions of `degree` that are not 0 at `t` in the span from knot `span`, and their derivatives.
fn basis(knots: &[f64], degree: usize, span: usize, t: f64) -> ([f64; MAX_DEGREE + 1], [f64; MAX_DEGREE + 1]) {
    let (mut n, mut lower) = ([0.0; MAX_DEGREE + 1], [0.0; MAX_DEGREE + 1]);
    n[0] = 1.0;
    for p in 1..=degree {
        lower = n;
        let mut carried = 0.0;
        for i in 0..p {
            let (left, right) = (knots[span + 1 + i - p], knots[span + 1 + i]);
            let part = if right > left { lower[i] / (right - left) } else { 0.0 };
            n[i] = carried + (right - t) * part;
            carried = (t - left) * part;
        }
        n[p] = carried;
    }
    let mut d = [0.0; MAX_DEGREE + 1];
    for i in 0..degree {
        let wide = knots[span + 1 + i] - knots[span + 1 + i - degree];
        let part = if wide > 0.0 { degree as f64 * lower[i] / wide } else { 0.0 };
        d[i] -= part;
        d[i + 1] += part;
    }
    (n, d)
}

/// One direction of a B-spline: degree and knots, the domain from the knots, closed or not.
#[derive(Debug, Clone)]
struct Knots {
    degree: usize,
    knots: Vec<f64>,
    from: f64,
    to: f64,
    closed: bool,
}

impl Knots {
    fn new(degree: usize, knots: Vec<f64>, points: usize) -> Option<Knots> {
        let fits = (1..=MAX_DEGREE).contains(&degree) && points > degree && knots.len() == points + degree + 1;
        if !fits || knots.windows(2).any(|k| k[1] < k[0]) {
            return None;
        }
        let (from, to) = (knots[degree], knots[points]);
        (to > from).then_some(Knots { degree, knots, from, to, closed: false })
    }
    /// `t` in the domain: turned round a closed one, else at its nearer end.
    fn inside(&self, t: f64) -> f64 {
        if t >= self.from && t <= self.to {
            t
        } else if self.closed {
            self.from + (t - self.from).rem_euclid(self.to - self.from)
        } else {
            t.max(self.from).min(self.to)
        }
    }
    fn span(&self, t: f64) -> usize {
        let last = self.knots.len() - self.degree - 1;
        (self.degree + self.knots[self.degree..last].partition_point(|k| *k <= t)).saturating_sub(1).max(self.degree)
    }
    /// The turns of a closed one from `a` to `b`.
    fn turns(&self, a: f64, b: f64) -> std::ops::RangeInclusive<i64> {
        let turn = |t: f64| ((t - self.from) / (self.to - self.from)).floor() as i64;
        if self.closed { turn(a)..=turn(b) } else { 0..=0 }
    }
    /// `between` where the work allowed is enough for it: the knots of each turn are counted before they are listed.
    fn breaks(&self, a: f64, b: f64, file: &File) -> Option<Vec<f64>> {
        let turns = self.turns(a, b).count();
        file.burn(turns.saturating_mul(100 * self.knots.len())).then(|| self.between(a, b))
    }
    /// The knots strictly between `a` < `b`, over the seam of a closed one too.
    fn between(&self, a: f64, b: f64) -> Vec<f64> {
        let period = self.to - self.from;
        let mut out: Vec<f64> = Vec::new();
        for turn in self.turns(a, b) {
            let own = self.knots[self.degree..self.knots.len() - self.degree].iter().map(|k| k + turn as f64 * period);
            for k in own {
                if k > a + 1e-9 * period && k < b - 1e-9 * period && out.last().is_none_or(|l| k > l + 1e-9 * period) {
                    out.push(k);
                }
            }
        }
        out
    }
    /// Parameters to look for a nearest point from: `each` per span, not more than some hundred.
    fn seeds(&self, each: usize) -> Vec<f64> {
        let mut breaks = vec![self.from];
        breaks.extend(self.between(self.from, self.to));
        breaks.push(self.to);
        let each = each.min(400 / breaks.len()).max(1);
        let mut out: Vec<f64> = breaks
            .windows(2)
            .flat_map(|w| (0..each).map(move |i| w[0] + (w[1] - w[0]) * i as f64 / each as f64))
            .collect();
        out.push(self.to);
        out
    }
}

/// A rational B-spline curve, its points as (w x, w y, w z, w).
#[derive(Debug, Clone)]
pub struct Spline {
    along: Knots,
    points: Vec<[f64; 4]>,
}

/// Point and derivatives from the weighted sums.
fn project4(p: [f64; 4], d: [f64; 4]) -> (V3, V3) {
    let at: V3 = std::array::from_fn(|i| p[i] / p[3]);
    (at, std::array::from_fn(|i| (d[i] - at[i] * d[3]) / p[3]))
}

impl Spline {
    fn eval(&self, t: f64) -> (V3, V3) {
        let t = self.along.inside(t);
        let span = self.along.span(t);
        let (n, d) = basis(&self.along.knots, self.along.degree, span, t);
        let (mut p, mut dp) = ([0.0; 4], [0.0; 4]);
        for i in 0..=self.along.degree {
            let q = self.points[span - self.along.degree + i];
            for k in 0..4 {
                p[k] += n[i] * q[k];
                dp[k] += d[i] * q[k];
            }
        }
        project4(p, dp)
    }
}

#[derive(Debug, Clone)]
pub enum Curve {
    /// A point and the unit direction.
    Line(V3, V3),
    /// The half axes along x and y; a circle has two alike.
    Ellipse(Frame, f64, f64),
    Parabola(Frame, f64),
    Hyperbola(Frame, f64, f64),
    Spline(Spline),
}

impl Curve {
    pub fn eval(&self, t: f64) -> (V3, V3) {
        match self {
            Curve::Line(p, d) => (add(*p, times(*d, t)), *d),
            Curve::Ellipse(f, a, b) => {
                let (s, c) = t.sin_cos();
                (f.out([a * c, b * s, 0.0]), f.turn([-a * s, b * c, 0.0]))
            }
            Curve::Parabola(f, k) => (f.out([k * t * t, 2.0 * k * t, 0.0]), f.turn([2.0 * k * t, 2.0 * k, 0.0])),
            Curve::Hyperbola(f, a, b) => {
                let (s, c) = (t.sinh(), t.cosh());
                (f.out([a * c, b * s, 0.0]), f.turn([a * s, b * c, 0.0]))
            }
            Curve::Spline(s) => s.eval(t),
        }
    }

    pub fn period(&self) -> Option<f64> {
        match self {
            Curve::Ellipse(..) => Some(TAU),
            Curve::Spline(s) if s.along.closed => Some(s.along.to - s.along.from),
            _ => None,
        }
    }

    /// The ends of a curve that has some.
    pub fn ends(&self) -> Option<[f64; 2]> {
        if let Curve::Spline(s) = self { Some([s.along.from, s.along.to]) } else { None }
    }

    /// The parameter of the point of the curve that is nearest to `p` (for the conics: of `p` where it is on them).
    pub fn find(&self, p: V3, file: &File) -> f64 {
        match self {
            Curve::Line(o, d) => dot(sub(p, *o), *d),
            Curve::Ellipse(f, a, b) => {
                let q = f.local(p);
                (q[1] / b).atan2(q[0] / a)
            }
            Curve::Parabola(f, k) => f.local(p)[1] / (2.0 * k),
            Curve::Hyperbola(f, _, b) => (f.local(p)[1] / b).asinh(),
            Curve::Spline(s) => {
                // An end first: the vertices of an edge are the ends of its curve as a rule, and exactly.
                let (a, b) = (s.along.from, s.along.to);
                let t = self.nearest(|c, d| (sub(c, p), d), file);
                let to = |t: f64| away(self.eval(t).0, p);
                [a, b].into_iter().find(|end| to(*end) <= to(t) + 1e-9).unwrap_or(t)
            }
        }
    }

    /// The parameter where the residual, made of point and derivative with its own derivative, is smallest: by
    /// Gauss-Newton from the best of some seeds. Of a curve with ends or one that closes.
    fn nearest(&self, residual: impl Fn(V3, V3) -> (V3, V3), file: &File) -> f64 {
        let seeds = match self {
            Curve::Spline(s) => s.along.seeds(2 * s.along.degree),
            _ => (0..=16).map(|i| TAU * f64::from(i) / 16.0).collect(),
        };
        if !file.burn(40 * seeds.len()) {
            return seeds[0];
        }
        let square = |t: f64| {
            let (p, d) = self.eval(t);
            let (r, dr) = residual(p, d);
            (dot(r, r), dot(r, dr), dot(dr, dr))
        };
        let mut starts: Vec<(f64, f64)> = seeds.into_iter().map(|t| (square(t).0, t)).collect();
        starts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut best = (f64::INFINITY, 0.0);
        for (_, mut t) in starts.into_iter().take(4) {
            let mut now = square(t);
            for _ in 0..30 {
                let mut step = if now.2 > 0.0 { -now.1 / now.2 } else { 0.0 };
                let mut then = now;
                for _ in 0..8 {
                    then = square(t + step);
                    if then.0 <= now.0 {
                        break;
                    }
                    step *= 0.5;
                }
                if !(then.0 <= now.0) || step == 0.0 {
                    break;
                }
                t = if let Curve::Spline(s) = self { s.along.inside(t + step) } else { t + step };
                let gain = now.0 - then.0;
                now = then;
                if gain <= 1e-15 * now.0 || now.0 < 1e-26 {
                    break;
                }
            }
            if now.0 < best.0 {
                best = (now.0, t);
            }
            if best.0 < 1e-20 {
                break;
            }
        }
        best.1
    }

    /// Where the curve may bend anew between `a` < `b`: the pieces to sample it by. `None` where the work allowed is used up.
    pub fn breaks(&self, a: f64, b: f64, file: &File) -> Option<Vec<f64>> {
        match self {
            Curve::Spline(s) => s.along.breaks(a, b, file),
            Curve::Ellipse(..) => Some(quarters(a, b)),
            _ => Some(Vec::new()),
        }
    }
}

/// `a` to `b` in equal pieces of a quarter turn at most, without the ends.
fn quarters(a: f64, b: f64) -> Vec<f64> {
    let n = (((b - a) / FRAC_PI_2 - 1e-6).ceil() as usize).clamp(1, 100);
    (1..n).map(|i| a + (b - a) * i as f64 / n as f64).collect()
}

/// A rational B-spline surface, its points by u, then v.
#[derive(Debug, Clone)]
pub struct Sheet {
    dirs: [Knots; 2],
    points: Vec<Vec<[f64; 4]>>,
    /// Points of the surface to look for a nearest one from: (u, v, point).
    seeds: Vec<(f64, f64, V3)>,
}

impl Sheet {
    fn eval(&self, u: f64, v: f64) -> (V3, V3, V3) {
        let [ku, kv] = &self.dirs;
        let (u, v) = (ku.inside(u), kv.inside(v));
        let (su, sv) = (ku.span(u), kv.span(v));
        let ((nu, du), (nv, dv)) = (basis(&ku.knots, ku.degree, su, u), basis(&kv.knots, kv.degree, sv, v));
        let (mut p, mut pu, mut pv) = ([0.0; 4], [0.0; 4], [0.0; 4]);
        for i in 0..=ku.degree {
            let row = &self.points[su - ku.degree + i];
            let (mut r, mut rv) = ([0.0; 4], [0.0; 4]);
            for j in 0..=kv.degree {
                let q = row[sv - kv.degree + j];
                for k in 0..4 {
                    r[k] += nv[j] * q[k];
                    rv[k] += dv[j] * q[k];
                }
            }
            for k in 0..4 {
                p[k] += nu[i] * r[k];
                pu[k] += du[i] * r[k];
                pv[k] += nu[i] * rv[k];
            }
        }
        let (at, by_u) = project4(p, pu);
        (at, by_u, project4(p, pv).1)
    }

    fn find(&self, p: V3, near: Option<[f64; 2]>, file: &File) -> [f64; 2] {
        let to = |u: f64, v: f64| {
            let (s, su, sv) = self.eval(u, v);
            (sub(p, s), su, sv)
        };
        let refine = |mut u: f64, mut v: f64| {
            let (mut d, mut su, mut sv) = to(u, v);
            for _ in 0..40 {
                file.burn(10 * (self.dirs[0].degree + 1) * (self.dirs[1].degree + 1));
                let (a, b, c) = (dot(su, su), dot(su, sv), dot(sv, sv));
                let (e, f) = (dot(d, su), dot(d, sv));
                let soft = 1e-12 * (a + c) + 1e-300;
                let det = (a + soft) * (c + soft) - b * b;
                let (mut hu, mut hv) = (((c + soft) * e - b * f) / det, ((a + soft) * f - b * e) / det);
                let mut better = false;
                for _ in 0..8 {
                    let (nu, nv) = (self.dirs[0].inside(u + hu), self.dirs[1].inside(v + hv));
                    let then = to(nu, nv);
                    if dot(then.0, then.0) < dot(d, d) {
                        (u, v, (d, su, sv)) = (nu, nv, then);
                        better = true;
                        break;
                    }
                    (hu, hv) = (0.5 * hu, 0.5 * hv);
                }
                if !better || dot(d, d) < 1e-24 {
                    break;
                }
            }
            (dot(d, d), [u, v])
        };
        let mut best = (f64::INFINITY, [self.dirs[0].from, self.dirs[1].from]);
        if let Some([u, v]) = near {
            best = refine(u, v);
            if best.0 < 1e-14 {
                return best.1;
            }
        }
        file.burn(5 * self.seeds.len());
        let mut starts: Vec<(f64, f64, f64)> = self.seeds.iter().map(|(u, v, s)| (away(*s, p), *u, *v)).collect();
        let few = starts.len().min(6);
        starts.select_nth_unstable_by(few - 1, |a, b| a.0.total_cmp(&b.0));
        starts.truncate(few);
        starts.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, u, v) in starts {
            let found = refine(u, v);
            if found.0 < best.0 {
                best = found;
            }
            if best.0 < 1e-18 {
                break;
            }
        }
        best.1
    }
}

#[derive(Debug, Clone)]
pub enum Shape {
    Plane(Frame),
    Cylinder(Frame, f64),
    /// The radius at the frame's origin and the tangent of the half angle: v runs along the axis.
    Cone(Frame, f64, f64),
    Sphere(Frame, f64),
    /// Around z: the ring's radius and the tube's.
    Torus(Frame, f64, f64),
    /// u along the curve, v along the unit direction.
    Extruded(Curve, V3),
    /// The curve turned round z by u.
    Turned(Frame, Curve),
    Sheet(Sheet),
}

/// A surface with u and v changed about where `swapped`: what goes round once goes round in u then.
#[derive(Debug, Clone)]
pub struct Surface {
    pub shape: Shape,
    pub swapped: bool,
}

impl Surface {
    /// The point and its derivatives by u and v.
    pub fn eval(&self, [u, v]: [f64; 2]) -> (V3, V3, V3) {
        let (u, v) = if self.swapped { (v, u) } else { (u, v) };
        let (p, pu, pv) = match &self.shape {
            Shape::Plane(f) => (f.out([u, v, 0.0]), f.x, f.y),
            Shape::Cylinder(f, r) => {
                let (s, c) = u.sin_cos();
                (f.out([r * c, r * s, v]), f.turn([-r * s, r * c, 0.0]), f.z)
            }
            Shape::Cone(f, r, k) => {
                let ((s, c), r) = (u.sin_cos(), r + k * v);
                (f.out([r * c, r * s, v]), f.turn([-r * s, r * c, 0.0]), f.turn([k * c, k * s, 1.0]))
            }
            Shape::Sphere(f, r) => {
                let ((s, c), (sv, cv)) = (u.sin_cos(), v.sin_cos());
                (
                    f.out([r * cv * c, r * cv * s, r * sv]),
                    f.turn([-r * cv * s, r * cv * c, 0.0]),
                    f.turn([-r * sv * c, -r * sv * s, r * cv]),
                )
            }
            Shape::Torus(f, major, r) => {
                let ((s, c), (sv, cv)) = (u.sin_cos(), v.sin_cos());
                let ring = major + r * cv;
                (
                    f.out([ring * c, ring * s, r * sv]),
                    f.turn([-ring * s, ring * c, 0.0]),
                    f.turn([-r * sv * c, -r * sv * s, r * cv]),
                )
            }
            Shape::Extruded(curve, along) => {
                let (p, d) = curve.eval(u);
                (add(p, times(*along, v)), d, *along)
            }
            Shape::Turned(f, curve) => {
                let ((s, c), (p, d)) = (u.sin_cos(), curve.eval(v));
                let (p, d) = (f.local(p), [dot(d, f.x), dot(d, f.y), dot(d, f.z)]);
                let round = |p: V3| [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]];
                let q = round(p);
                (f.out(q), f.turn([-q[1], q[0], 0.0]), f.turn(round(d)))
            }
            Shape::Sheet(sheet) => sheet.eval(u, v),
        };
        if self.swapped { (p, pv, pu) } else { (p, pu, pv) }
    }

    /// The parameters of a point on the surface, looked for from `near` on where that helps.
    pub fn find(&self, p: V3, near: Option<[f64; 2]>, file: &File) -> [f64; 2] {
        let round = |q: V3| if q[0] == 0.0 && q[1] == 0.0 { 0.0 } else { q[1].atan2(q[0]) };
        let near = near.map(|[u, v]| if self.swapped { [v, u] } else { [u, v] });
        let [u, v] = match &self.shape {
            Shape::Plane(f) => {
                let q = f.local(p);
                [q[0], q[1]]
            }
            Shape::Cylinder(f, _) => {
                let q = f.local(p);
                [round(q), q[2]]
            }
            Shape::Cone(f, r, k) => {
                let q = f.local(p);
                let other = r + k * q[2] < 0.0;
                [if other { round([-q[0], -q[1], 0.0]) } else { round(q) }, q[2]]
            }
            Shape::Sphere(f, _) => {
                let q = f.local(p);
                [round(q), q[2].atan2(q[0].hypot(q[1]))]
            }
            Shape::Torus(f, major, _) => {
                let q = f.local(p);
                [round(q), q[2].atan2(q[0].hypot(q[1]) - major)]
            }
            Shape::Extruded(curve, along) => {
                let flat = |a: V3| sub(a, times(*along, dot(a, *along)));
                file.burn(20_000);
                let u = curve.nearest(|c, d| (flat(sub(c, p)), flat(d)), file);
                [u, dot(sub(p, curve.eval(u).0), *along)]
            }
            Shape::Turned(f, curve) => {
                let q = f.local(p);
                let far = q[0].hypot(q[1]);
                let v = if let Curve::Line(o, d) = curve {
                    // Never square to the axis: that is read as a plane.
                    (q[2] - f.local(*o)[2]) / dot(*d, f.z)
                } else {
                    file.burn(20_000);
                    let off = |c, d| {
                        let c = f.local(c);
                        let r = c[0].hypot(c[1]);
                        let dr = if r > 0.0 { (c[0] * dot(d, f.x) + c[1] * dot(d, f.y)) / r } else { 0.0 };
                        ([r - far, c[2] - q[2], 0.0], [dr, dot(d, f.z), 0.0])
                    };
                    curve.nearest(off, file)
                };
                let base = f.local(curve.eval(v).0);
                [round(q) - round(base), v]
            }
            Shape::Sheet(sheet) => sheet.find(p, near, file),
        };
        if self.swapped { [v, u] } else { [u, v] }
    }

    /// The periods of u and v.
    pub fn periods(&self) -> [Option<f64>; 2] {
        let turn = Some(TAU);
        let [u, v] = match &self.shape {
            Shape::Plane(_) => [None, None],
            Shape::Cylinder(..) | Shape::Cone(..) | Shape::Sphere(..) => [turn, None],
            Shape::Torus(_, major, r) => [turn, if r < major { turn } else { None }],
            Shape::Extruded(curve, _) => [curve.period(), None],
            Shape::Turned(_, curve) => [turn, curve.period()],
            Shape::Sheet(sheet) => sheet.dirs.each_ref().map(|k| k.closed.then_some(k.to - k.from)),
        };
        if self.swapped { [v, u] } else { [u, v] }
    }

    /// Where in v the surface shrinks to a point for every u.
    pub fn poles(&self) -> [Option<f64>; 2] {
        self.poles_of(self.swapped)
    }

    /// The same of the other direction: where in u for every v.
    pub fn poles_across(&self) -> [Option<f64>; 2] {
        self.poles_of(!self.swapped)
    }

    fn poles_of(&self, swapped: bool) -> [Option<f64>; 2] {
        let ends = |k: &Knots, at: &dyn Fn(f64, f64) -> V3, other: &Knots| {
            [k.from, k.to].map(|end| {
                let first = at(end, other.from);
                (1..=8)
                    .all(|i| away(at(end, other.from + (other.to - other.from) * f64::from(i) / 8.0), first) < SAME)
                    .then_some(end)
            })
        };
        match &self.shape {
            Shape::Sheet(s) if swapped => ends(&s.dirs[0], &|u, v| s.eval(u, v).0, &s.dirs[1]),
            Shape::Sheet(s) => ends(&s.dirs[1], &|v, u| s.eval(u, v).0, &s.dirs[0]),
            _ if swapped => [None, None],
            Shape::Cone(_, r, k) => [Some(-r / k), None],
            Shape::Sphere(..) => [Some(-FRAC_PI_2), Some(FRAC_PI_2)],
            Shape::Torus(_, major, r) if r >= major => {
                let end = PI - (major / r).acos();
                [Some(-end), Some(end)]
            }
            Shape::Turned(f, Curve::Spline(s)) if !s.along.closed => [s.along.from, s.along.to].map(|end| {
                let q = f.local(s.eval(end).0);
                (q[0].hypot(q[1]) < SAME).then_some(end)
            }),
            Shape::Turned(f, Curve::Line(p, d)) => {
                // Through the axis where it lies in a plane with it: the tip of a cone.
                let (q, d) = (f.local(*p), [dot(*d, f.x), dot(*d, f.y), dot(*d, f.z)]);
                let flat = d[0] * d[0] + d[1] * d[1];
                let t = -(q[0] * d[0] + q[1] * d[1]) / flat;
                let tip = flat > 1e-18 && (q[0] + t * d[0]).hypot(q[1] + t * d[1]) < SAME;
                [tip.then_some(t), None]
            }
            _ => [None, None],
        }
    }

    /// Where the surface may bend anew between `a` < `b` of u (`dir` 0) or v (1). `None` where the work allowed is used up.
    pub fn breaks(&self, dir: usize, a: f64, b: f64, file: &File) -> Option<Vec<f64>> {
        match (&self.shape, dir ^ usize::from(self.swapped)) {
            (Shape::Extruded(curve, _), 0) | (Shape::Turned(_, curve), 1) => curve.breaks(a, b, file),
            (Shape::Sheet(s), dir) => s.dirs[dir].breaks(a, b, file),
            (Shape::Plane(_), _) | (Shape::Cylinder(..) | Shape::Cone(..) | Shape::Extruded(..), 1) => Some(Vec::new()),
            _ => Some(quarters(a, b)),
        }
    }
}

/// The entities of a representation's file in its units: m per unit of length, rad per unit of angle.
#[derive(Clone, Copy)]
pub struct Reader<'a, 'f> {
    pub file: &'f File<'a>,
    pub length: f64,
    pub angle: f64,
}

/// References in references: more than any file has.
const DEEPEST: usize = 12;

impl<'a> Reader<'a, '_> {
    pub fn get(&self, id: u64) -> Result<Entity<'a>, Fail> {
        self.file.get(id).ok_or(Fail(id))
    }

    fn triple(&self, id: u64, kind: &str) -> Result<V3, Fail> {
        let entity = self.get(id)?;
        let list = entity.part(kind).and_then(|a| a.get(1)?.list()).ok_or(Fail(id))?;
        // Two coordinates: a point in a plane, which is none of a solid.
        let v: Vec<f64> = list.iter().filter_map(Value::num).collect();
        v.try_into().map_err(|_| Fail(id))
    }

    pub fn point(&self, id: u64) -> Result<V3, Fail> {
        let p = self.triple(id, "CARTESIAN_POINT")?.map(|v| v * self.length);
        if p.iter().all(|v| v.abs() < FAR) { Ok(p) } else { Err(Fail(id)) }
    }

    fn direction(&self, id: u64) -> Result<V3, Fail> {
        unit(self.triple(id, "DIRECTION")?).ok_or(Fail(id))
    }

    /// AXIS2_PLACEMENT_3D or AXIS1_PLACEMENT.
    pub fn frame(&self, id: u64) -> Result<Frame, Fail> {
        let e = self.get(id)?;
        if !matches!(e.kind(), "AXIS2_PLACEMENT_3D" | "AXIS1_PLACEMENT") {
            return Err(Fail(id));
        }
        let o = self.point(e.arg(1).id().ok_or(Fail(id))?)?;
        let axis = |i: usize| e.arg(i).id().map(|d| self.direction(d)).transpose();
        Ok(Frame::new(o, axis(2)?.unwrap_or([0.0, 0.0, 1.0]), axis(3)?.unwrap_or([1.0, 0.0, 0.0])))
    }

    /// A length greater than 0.
    fn size(&self, e: &Entity, i: usize, id: u64) -> Result<f64, Fail> {
        e.arg(i).num().map(|v| v * self.length).filter(|v| *v > 1e-9 && *v < FAR).ok_or(Fail(id))
    }

    /// The curve, and whether it is run backwards.
    pub fn curve(&self, id: u64) -> Result<(Curve, bool), Fail> {
        self.curve_in(id, 0)
    }

    fn curve_in(&self, id: u64, depth: usize) -> Result<(Curve, bool), Fail> {
        if depth > DEEPEST {
            return Err(Fail(id));
        }
        let e = self.get(id)?;
        let to = |i: usize| e.arg(i).id().ok_or(Fail(id));
        let curve = match e.kind() {
            "LINE" => {
                let vector = self.get(to(2)?)?;
                Curve::Line(self.point(to(1)?)?, self.direction(vector.arg(1).id().ok_or(Fail(id))?)?)
            }
            "CIRCLE" => {
                let r = self.size(&e, 2, id)?;
                Curve::Ellipse(self.frame(to(1)?)?, r, r)
            }
            "ELLIPSE" => Curve::Ellipse(self.frame(to(1)?)?, self.size(&e, 2, id)?, self.size(&e, 3, id)?),
            "PARABOLA" => Curve::Parabola(self.frame(to(1)?)?, self.size(&e, 2, id)?),
            "HYPERBOLA" => Curve::Hyperbola(self.frame(to(1)?)?, self.size(&e, 2, id)?, self.size(&e, 3, id)?),
            "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" => return self.curve_in(to(1)?, depth + 1),
            // The ends are those of the edge.
            "TRIMMED_CURVE" => {
                let (curve, back) = self.curve_in(to(1)?, depth + 1)?;
                return Ok((curve, back != (e.arg(4).flag() == Some(false))));
            }
            "POLYLINE" => {
                let points = self.points(e.arg(1), id)?;
                let mut knots: Vec<f64> = (0..points.len()).map(|i| i as f64).collect();
                knots.insert(0, 0.0);
                knots.push(points.len() as f64 - 1.0);
                spline(1, knots, points).ok_or(Fail(id))?
            }
            _ => {
                let base = usize::from(e.0.len() == 1);
                let part = e.part("B_SPLINE_CURVE").or_else(|| (base == 1).then(|| e.0[0].1.as_slice()));
                let (Some(part), true) = (part, is_spline(&e, "CURVE")) else { return Err(Fail(id)) };
                let degree = degree(part.get(base)).ok_or(Fail(id))?;
                let mut points = self.points(part.get(base + 1).unwrap_or(&Value::Null), id)?;
                if let Some(weights) = e.part("RATIONAL_B_SPLINE_CURVE") {
                    let weights = weights.last().and_then(Value::list).ok_or(Fail(id))?;
                    weigh(&mut points, weights).ok_or(Fail(id))?;
                }
                let named = e.part("B_SPLINE_CURVE_WITH_KNOTS").and_then(|a| {
                    let a = &a[a.len().checked_sub(3)?..];
                    Some((&a[0], &a[1]))
                });
                let knots = knots(&e, named, degree, points.len()).ok_or(Fail(id))?;
                spline(degree, knots, points).ok_or(Fail(id))?
            }
        };
        Ok((curve, false))
    }

    fn points(&self, list: &Value, id: u64) -> Result<Vec<[f64; 4]>, Fail> {
        let list = list.list().ok_or(Fail(id))?;
        list.iter()
            .map(|v| {
                let p = self.point(v.id().ok_or(Fail(id))?)?;
                Ok([p[0], p[1], p[2], 1.0])
            })
            .collect()
    }

    /// The surface, and whether its normal is the other way than `Su x Sv`.
    pub fn surface(&self, id: u64) -> Result<(Shape, bool), Fail> {
        self.surface_in(id, 0)
    }

    fn surface_in(&self, id: u64, depth: usize) -> Result<(Shape, bool), Fail> {
        if depth > DEEPEST {
            return Err(Fail(id));
        }
        let e = self.get(id)?;
        let to = |i: usize| e.arg(i).id().ok_or(Fail(id));
        let shape = match e.kind() {
            "PLANE" => Shape::Plane(self.frame(to(1)?)?),
            "CYLINDRICAL_SURFACE" => Shape::Cylinder(self.frame(to(1)?)?, self.size(&e, 2, id)?),
            "CONICAL_SURFACE" => {
                let r = e.arg(2).num().map(|r| r * self.length).filter(|r| (0.0..FAR).contains(r)).ok_or(Fail(id))?;
                let angle = e.arg(3).num().map(|a| a * self.angle).ok_or(Fail(id))?;
                if !(angle.abs() > 1e-6 && angle.abs() < FRAC_PI_2 - 1e-6) {
                    return Err(Fail(id));
                }
                Shape::Cone(self.frame(to(1)?)?, r, angle.tan())
            }
            "SPHERICAL_SURFACE" => Shape::Sphere(self.frame(to(1)?)?, self.size(&e, 2, id)?),
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" if e.arg(4).flag() != Some(false) => {
                Shape::Torus(self.frame(to(1)?)?, self.size(&e, 2, id)?, self.size(&e, 3, id)?)
            }
            "RECTANGULAR_TRIMMED_SURFACE" => {
                let (shape, back) = self.surface_in(to(1)?, depth + 1)?;
                let turned = [6, 7].iter().filter(|i| e.arg(**i).flag() == Some(false)).count() == 1;
                return Ok((shape, back != turned));
            }
            "SURFACE_OF_LINEAR_EXTRUSION" => {
                let (curve, back) = self.curve_in(to(1)?, depth + 1)?;
                let along = self.direction(self.get(to(2)?)?.arg(1).id().ok_or(Fail(id))?)?;
                return match curve {
                    Curve::Line(p, d) => {
                        let normal = unit(cross(d, along)).ok_or(Fail(id))?;
                        Ok((Shape::Plane(Frame::new(p, normal, d)), back))
                    }
                    Curve::Ellipse(f, a, b) if a == b && dot(f.z, along).abs() > 1.0 - 1e-12 => {
                        Ok((Shape::Cylinder(f, a), back != (dot(f.z, along) < 0.0)))
                    }
                    Curve::Parabola(..) | Curve::Hyperbola(..) => Err(Fail(id)),
                    curve => Ok((Shape::Extruded(curve, along), back)),
                };
            }
            "SURFACE_OF_REVOLUTION" => {
                let (curve, back) = self.curve_in(to(1)?, depth + 1)?;
                let f = self.frame(to(2)?)?;
                return match curve {
                    Curve::Line(p, d) => {
                        let (q, up) = (f.local(p), dot(d, f.z));
                        let r = q[0].hypot(q[1]);
                        if up.abs() < 1e-9 {
                            // A disc: outwards by the line, its normal is down (tangent x radius).
                            let outward = q[0] * dot(d, f.x) + q[1] * dot(d, f.y) >= 0.0;
                            Ok((Shape::Plane(Frame::new(add(f.o, times(f.z, q[2])), f.z, f.x)), back != outward))
                        } else if up.abs() > 1.0 - 1e-12 && r > 1e-9 {
                            Ok((Shape::Cylinder(f, r), back != (up < 0.0)))
                        } else {
                            Ok((Shape::Turned(f, curve), back))
                        }
                    }
                    Curve::Ellipse(c, a, b) if a == b && dot(c.z, f.z).abs() < 1e-9 => {
                        // Seen from the axis: a circle in a plane with it makes a torus, one about it a sphere twice.
                        let q = f.local(c.o);
                        let ring = q[0].hypot(q[1]);
                        let round = unit(cross(f.z, sub(c.o, f.o))).filter(|_| ring > SAME).ok_or(Fail(id))?;
                        if dot(round, c.z).abs() < 1.0 - 1e-9 {
                            return Ok((Shape::Turned(f, curve), back));
                        }
                        let f = Frame::new(add(f.o, times(f.z, q[2])), f.z, f.x);
                        Ok((Shape::Torus(f, ring, a), back != (dot(round, c.z) > 0.0)))
                    }
                    Curve::Parabola(..) | Curve::Hyperbola(..) => Err(Fail(id)),
                    curve => Ok((Shape::Turned(f, curve), back)),
                };
            }
            _ => Shape::Sheet(self.sheet(&e, id)?),
        };
        Ok((shape, false))
    }

    fn sheet(&self, e: &Entity, id: u64) -> Result<Sheet, Fail> {
        let base = usize::from(e.0.len() == 1);
        let part = e.part("B_SPLINE_SURFACE").or_else(|| (base == 1).then(|| e.0[0].1.as_slice()));
        let (Some(part), true) = (part, is_spline(e, "SURFACE")) else { return Err(Fail(id)) };
        let (du, dv) = (degree(part.get(base)).ok_or(Fail(id))?, degree(part.get(base + 1)).ok_or(Fail(id))?);
        let rows = part.get(base + 2).and_then(Value::list).ok_or(Fail(id))?;
        let mut points = rows.iter().map(|row| self.points(row, id)).collect::<Result<Vec<_>, _>>()?;
        let wide = points.first().map_or(0, Vec::len);
        if points.iter().any(|row| row.len() != wide) {
            return Err(Fail(id));
        }
        if let Some(weights) = e.part("RATIONAL_B_SPLINE_SURFACE") {
            let weights = weights.last().and_then(Value::list).filter(|w| w.len() == points.len()).ok_or(Fail(id))?;
            for (row, weights) in points.iter_mut().zip(weights) {
                weigh(row, weights.list().ok_or(Fail(id))?).ok_or(Fail(id))?;
            }
        }
        let named = e.part("B_SPLINE_SURFACE_WITH_KNOTS").and_then(|a| Some(&a[a.len().checked_sub(5)?..]));
        let along = |i: usize, degree: usize, points: usize| {
            let own = named.map(|a| (&a[i], &a[i + 2]));
            Knots::new(degree, knots(e, own, degree, points)?, points)
        };
        let dirs = [along(0, du, points.len()).ok_or(Fail(id))?, along(1, dv, wide).ok_or(Fail(id))?];
        let mut sheet = Sheet { dirs, points, seeds: Vec::new() };
        let [us, vs] = sheet.dirs.each_ref().map(|k| {
            let few = k.seeds(2);
            let step = few.len().div_ceil(60);
            few.into_iter().step_by(step).collect::<Vec<_>>()
        });
        for &u in &us {
            for &v in &vs {
                sheet.seeds.push((u, v, sheet.eval(u, v).0));
            }
        }
        self.file.burn(10 * sheet.seeds.len() * (du + 1) * (dv + 1));
        for dir in 0..2 {
            let (own, other) = (sheet.dirs[dir].clone(), &sheet.dirs[1 - dir]);
            let at = |a: f64, b: f64| if dir == 0 { sheet.eval(a, b).0 } else { sheet.eval(b, a).0 };
            let closed = (0..=16).all(|i| {
                let b = other.from + (other.to - other.from) * f64::from(i) / 16.0;
                away(at(own.from, b), at(own.to, b)) < SAME
            });
            sheet.dirs[dir].closed = closed;
        }
        Ok(sheet)
    }
}

fn degree(value: Option<&Value>) -> Option<usize> {
    value?.num().filter(|d| (1.0..=MAX_DEGREE as f64).contains(d)).map(|d| d as usize)
}

/// `#1=B_SPLINE_CURVE_WITH_KNOTS(..)`, `BEZIER_CURVE` and the like, or a complex instance with B_SPLINE_CURVE.
fn is_spline(e: &Entity, what: &str) -> bool {
    e.0.iter().any(|(name, _)| {
        name.strip_suffix(what)
            .is_some_and(|kind| matches!(kind, "B_SPLINE_" | "BEZIER_" | "UNIFORM_" | "QUASI_UNIFORM_"))
            || name.strip_suffix("_WITH_KNOTS").and_then(|n| n.strip_suffix(what)) == Some("B_SPLINE_")
    })
}

fn weigh(points: &mut [[f64; 4]], weights: &[Value]) -> Option<()> {
    if points.len() != weights.len() {
        return None;
    }
    for (p, w) in points.iter_mut().zip(weights) {
        let w = w.num().filter(|w| *w > 1e-12 && *w < 1e12)?;
        *p = p.map(|v| v * w);
    }
    Some(())
}

/// The knots written out: from multiplicities and values, or what the kind of the spline says.
fn knots(e: &Entity, named: Option<(&Value, &Value)>, degree: usize, points: usize) -> Option<Vec<f64>> {
    let all = points + degree + 1;
    if let Some((counts, values)) = named {
        let (counts, values) = (counts.list()?, values.list()?);
        let mut out = Vec::new();
        for (count, value) in counts.iter().zip(values) {
            let count = count.num().filter(|c| *c >= 1.0 && *c <= (all - out.len()) as f64)?;
            out.extend(std::iter::repeat_n(value.num()?, count as usize));
        }
        return (counts.len() == values.len()).then_some(out);
    }
    let is = |start: &str| e.0.iter().any(|(name, _)| name.starts_with(start));
    let inner = if is("BEZIER") {
        // Pieces of `degree` + 1 points that share their ends.
        |i: usize, degree: usize| (i - 1) / degree
    } else if is("QUASI_UNIFORM") {
        |i: usize, degree: usize| i - degree
    } else {
        return Some((0..all).map(|i| i as f64 - degree as f64).collect());
    };
    let last = if is("BEZIER") { (points - 1) / degree } else { points.checked_sub(degree)? };
    Some((0..all).map(|i| if i <= degree { 0.0 } else { inner(i, degree).min(last) as f64 }).collect())
}

fn spline(degree: usize, knots: Vec<f64>, points: Vec<[f64; 4]>) -> Option<Curve> {
    let along = Knots::new(degree, knots, points.len())?;
    let mut spline = Spline { along, points };
    let (from, to) = (spline.along.from, spline.along.to);
    spline.along.closed = away(spline.eval(from).0, spline.eval(to).0) < SAME;
    Some(Curve::Spline(spline))
}
