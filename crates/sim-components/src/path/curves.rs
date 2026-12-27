//! The curves a path is laid in: a line, an arc, a span of a spline and a turn, each with its places, directions and
//! rates along it.

/// A piece with its start and its length worked out.
#[derive(Clone)]
pub(super) enum Geo {
    Line {
        from: Vec<f64>,
        dir: Vec<f64>,
        length: f64,
    },
    /// A line of a tool whose axes are x, y, z and a rotation vector rx, ry, rz: the place on the straight line from
    /// `from` to `to`, the orientation by slerp between theirs, both at the share s / `length` of the way; `length` the
    /// straight distance between the two poses, as a `Line` has it. `at`: the index of rx (3; 4 on an arm on a track, whose
    /// track axis comes first).
    Slerp {
        from: Vec<f64>,
        to: Vec<f64>,
        length: f64,
        at: usize,
    },
    /// `turn` is 1 counter-clockwise and -1 clockwise.
    Arc {
        centre: [f64; 2],
        radius: f64,
        from_angle: f64,
        turn: f64,
        length: f64,
    },
    /// An arc in space: at the angle phi = s / radius from its start the point centre + radius (cos phi u + sin phi w),
    /// u from the centre to its start, w at right angles to it in its plane, in the direction it turns.
    Arc3 {
        centre: [f64; 3],
        u: [f64; 3],
        w: [f64; 3],
        radius: f64,
        length: f64,
    },
    /// A transition curve (clothoid): from the point `from` in the direction `heading`, the curvature goes
    /// evenly with the distance from `k0` to `k1`. Curvature is 1 / radius, positive counter-clockwise. On three axes
    /// `plane` is where the curve lies: a point (the origin of `from`) and the two directions of its first and second
    /// coordinate; `None` on two axes.
    Clothoid {
        from: [f64; 2],
        heading: f64,
        k0: f64,
        k1: f64,
        length: f64,
        plane: Option<[[f64; 3]; 3]>,
    },
    /// One span of a spline, from one via point to the next, or a part of one: the polynomial c0 + c1 u + ... +
    /// c5 u^5 for u from 0 to `h` (a cubic, c4 = c5 = 0, but where a spline is eased into a line or an arc,
    /// `ease`). `travelled` is the distance along it at `SPLINE_PARTS` + 1 evenly spaced u, the last being the
    /// length; `tightest` and `rate` are the most its curvature and the change of curvature per distance get, and
    /// `binormal` the most kappa tau (curvature times torsion) gets: the jerk at the speed v along the binormal is
    /// `binormal` v^3, which is 0 on two axes. `dims` is the number of axes it runs in, two to `WIDEST` (the coefficients of the axes beyond are zero).
    Spline {
        c: Box<Poly>,
        h: f64,
        travelled: Vec<f64>,
        tightest: f64,
        rate: f64,
        binormal: f64,
        dims: usize,
    },
    /// An arc on a machine with more than three axes (`arc_on`): `arc` (an `Arc3`) on the first three, and the others
    /// going from `from` by `by`, evenly with the distance along the arc. The distance along this piece counts all
    /// axes, as a line's does: the piece is `length` = sqrt(L^2 + |by|^2) long for the arc's L, and at the distance s it
    /// is at s L / length on the arc and at from + by s / length on the other axes. `turn`: the index in `from` of rx
    /// where the other axes end in an orientation as a rotation vector (`shape` sets it on an arm in tool space): the
    /// orientation then goes by slerp from `from` to `from + by`, as `Slerp` has it, and not evenly per component.
    Carried {
        arc: Box<Geo>,
        from: Vec<f64>,
        by: Vec<f64>,
        length: f64,
        turn: Option<usize>,
    },
}

/// The most axes a spline (and a rounded corner, `round_corners`) runs in: the six of an arm in tool space.
pub(super) const WIDEST: usize = 6;

/// A vector on up to `WIDEST` axes, zeros after the axes it has.
pub(super) type Wide = [f64; WIDEST];

/// The coefficients of a spline span's polynomial in u, per power, for up to `WIDEST` axes.
pub(super) type Poly = [Wide; 6];

pub(super) fn norm3(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

pub(super) fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub(super) fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `dot3` and `norm3` on any number of axes (the sums of a three-axis vector with zeros after it are the same).
pub(super) fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

pub(super) fn norm(a: &[f64]) -> f64 {
    dot(a, a).sqrt()
}

/// The first three of a spline's rates, for the cross products of a span on up to three axes.
fn first3(a: &Wide) -> [f64; 3] {
    [a[0], a[1], a[2]]
}

/// A vector as a `Wide` one: zeros after its axes. `None` with more axes than `WIDEST`.
pub(super) fn wide(v: &[f64]) -> Option<Wide> {
    (v.len() <= WIDEST).then(|| std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0)))
}

/// A spline span's table of distance travelled has this many parts.
const SPLINE_PARTS: usize = 64;
/// The curvature of a spline span and its rate of change are looked at at 4 * `SPLINE_PARTS` + 1 places; what
/// they reach in between is covered by raising the largest found by this factor.
pub(super) const SPLINE_MARGIN: f64 = 1.05;

/// Derivatives of a spline span's polynomial by u: first, second, third.
pub(super) fn poly_rates(c: &Poly, u: f64) -> [Wide; 3] {
    // The k-th derivative: sum over m of m! / (m - k)! c_m u^(m - k).
    let rate = |k: usize, i: usize| {
        (k..6).rev().fold(0.0, |sum, m| sum * u + c[m][i] * ((m - k + 1)..=m).map(|f| f as f64).product::<f64>())
    };
    [1, 2, 3].map(|k| std::array::from_fn(|i| rate(k, i)))
}

/// The same polynomial with u counted from `from`: its coefficients around that point.
pub(super) fn poly_shift(c: &Poly, from: f64) -> Poly {
    let mut out = [[0.0; WIDEST]; 6];
    for (m, cm) in c.iter().enumerate() {
        // (u + from)^m = sum over k of m! / (k! (m - k)!) u^k from^(m - k)
        let mut binomial = 1.0;
        for (k, o) in out.iter_mut().enumerate().take(m + 1) {
            for i in 0..WIDEST {
                o[i] += cm[i] * binomial * from.powi((m - k) as i32);
            }
            binomial *= (m - k) as f64 / (k + 1) as f64;
        }
    }
    out
}

/// Distance travelled on a spline span between two values of u: five-point Gauss-Legendre, exact to rounding
/// for a part of a 64th of a span.
fn poly_distance(c: &Poly, from: f64, to: f64) -> f64 {
    const NODES: [(f64, f64); 5] = [
        (0.0, 0.568_888_888_888_888_9),
        (0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
        (-0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
        (0.906_179_845_938_664, 0.236_926_885_056_189_1),
        (-0.906_179_845_938_664, 0.236_926_885_056_189_1),
    ];
    let (mid, half) = (0.5 * (from + to), 0.5 * (to - from));
    half * NODES
        .iter()
        .map(|(x, w)| {
            let [d, ..] = poly_rates(c, mid + half * x);
            w * norm(&d)
        })
        .sum::<f64>()
}

/// A spline span of the polynomial `c` for u from 0 to `h`, with its table of distance travelled and the most its
/// curvature and the change of curvature per distance get. `None` for a curve that nearly stops and turns on the
/// spot somewhere (its speed by u, 1 on average, falls below 0.05).
pub(super) fn span(c: Poly, h: f64, dims: usize) -> Option<Geo> {
    let part = h / SPLINE_PARTS as f64;
    let mut travelled = vec![0.0];
    for k in 0..SPLINE_PARTS {
        travelled.push(travelled[k] + poly_distance(&c, k as f64 * part, (k + 1) as f64 * part));
    }
    let (mut tightest, mut rate, mut binormal) = (0f64, 0f64, 0f64);
    for k in 0..=4 * SPLINE_PARTS {
        let [d, d2, d3] = poly_rates(&c, k as f64 * part / 4.0);
        let speed = norm(&d);
        if speed < 0.05 {
            return None;
        }
        // Curvature k = |d x d2| / speed^3, and its derivative by u over the speed: d|n|/du = n . (d x d3) / |n| with
        // n = d x d2 (on two axes n has a z part only, and this is the size of the signed formula). On more than three
        // axes by Lagrange's identity: |n|^2 = |d|^2 |d2|^2 - (d . d2)^2 and n . (d x d3) = |d|^2 (d2 . d3) - (d . d2)
        // (d . d3).
        let (size, along) = if dims <= 3 {
            let (n, turn) = (cross3(first3(&d), first3(&d2)), cross3(first3(&d), first3(&d3)));
            let size = norm3(n);
            (size, if size > 0.0 { dot3(n, turn) / size } else { norm3(turn) })
        } else {
            let (dd2, dd3) = (dot(&d, &d2), dot(&d, &d3));
            let size = (speed * speed * dot(&d2, &d2) - dd2 * dd2).max(0.0).sqrt();
            let turn = (speed * speed * dot(&d3, &d3) - dd3 * dd3).max(0.0).sqrt();
            (size, if size > 0.0 { (speed * speed * dot(&d2, &d3) - dd2 * dd3) / size } else { turn })
        };
        let curvature = size / speed.powi(3);
        let by_u = along / speed.powi(3) - 3.0 * curvature * dot(&d, &d2) / (speed * speed);
        (tightest, rate) = (tightest.max(curvature), rate.max((by_u / speed).abs()));
        // The jerk's binormal part kappa tau v^3: the part of d3 at right angles to d and d2 (the rest of d3 is along
        // them, which `tightest` and `rate` cover), per speed^3; on three axes that is |d3 . n| / (|n| speed^3) =
        // kappa |tau|. Nil on two axes and where d2 is along d (a straight stretch, an inflection: no binormal there).
        if dims >= 3 {
            let p2: Wide = std::array::from_fn(|i| d2[i] - dot(&d2, &d) / (speed * speed) * d[i]);
            let size = norm(&p2);
            if size > 1e-6 * norm(&d2) {
                let (a1, a2) = (dot(&d3, &d) / (speed * speed), dot(&d3, &p2) / (size * size));
                let rest: Wide = std::array::from_fn(|i| d3[i] - a1 * d[i] - a2 * p2[i]);
                binormal = binormal.max(norm(&rest) / speed.powi(3));
            }
        }
    }
    Some(Geo::Spline {
        c: Box::new(c),
        h,
        travelled,
        tightest: SPLINE_MARGIN * tightest,
        rate: SPLINE_MARGIN * rate,
        binormal: SPLINE_MARGIN * binormal,
        dims,
    })
}

impl Geo {
    pub(super) fn length(&self) -> f64 {
        match self {
            Geo::Line { length, .. }
            | Geo::Slerp { length, .. }
            | Geo::Arc { length, .. }
            | Geo::Arc3 { length, .. }
            | Geo::Clothoid { length, .. }
            | Geo::Carried { length, .. } => *length,
            Geo::Spline { travelled, .. } => travelled[SPLINE_PARTS],
        }
    }

    /// Pose, direction and curvature at the distance s from the start of the piece: the pose and its first
    /// and second derivative by the distance travelled.
    pub(super) fn at(&self, s: f64) -> [Vec<f64>; 3] {
        match self {
            Geo::Line { from, dir, .. } => {
                [from.iter().zip(dir).map(|(p, d)| p + d * s).collect(), dir.clone(), vec![0.0; dir.len()]]
            }
            Geo::Slerp { from, to, length, at } => {
                let (at, n) = (*at, from.len());
                let turns = |i: usize| (at..at + 3).contains(&i);
                let dir: Vec<f64> = from.iter().zip(to).map(|(f, t)| (t - f) / length).collect();
                // Both orientations about one axis, on its same side: the turn goes along that axis, and its rotation
                // vector along the straight line between them, with no bend. By the differences below its rounding
                // (2e-8 rad/m^2 on a turn of 0.2 rad) marked it as bending, and the time-optimal plan gave its ramps
                // 0.4 of those axes' jerk.
                let (a, b) = ([from[at], from[at + 1], from[at + 2]], [to[at], to[at + 1], to[at + 2]]);
                if one_axis(a, b) {
                    return [from.iter().zip(&dir).map(|(p, d)| p + d * s).collect(), dir.clone(), vec![0.0; n]];
                }
                let pose = |s: f64| -> Vec<f64> {
                    let turned = crate::rigid::slerp(
                        [from[at], from[at + 1], from[at + 2]],
                        [to[at], to[at + 1], to[at + 2]],
                        s / length,
                    );
                    (0..n).map(|i| if turns(i) { turned[i - at] } else { from[i] + s * dir[i] }).collect()
                };
                // The orientation's rates in closed form (`rigid::slerp_rates`, past the ends too). The place's are exact
                // as well: by differences they were bends of rounding noise on every axis, which `piece_limits` cannot
                // pass.
                let here = pose(s);
                let [_, turn, bend] = crate::rigid::slerp_rates(
                    [from[at], from[at + 1], from[at + 2]],
                    [to[at], to[at + 1], to[at + 2]],
                    s / length,
                );
                let first = (0..n).map(|i| if turns(i) { turn[i - at] / length } else { dir[i] }).collect();
                let second = (0..n).map(|i| if turns(i) { bend[i - at] / (length * length) } else { 0.0 }).collect();
                [here, first, second]
            }
            Geo::Arc { centre, radius, from_angle, turn, .. } => {
                let (sin, cos) = (from_angle + turn * s / radius).sin_cos();
                [
                    vec![centre[0] + radius * cos, centre[1] + radius * sin],
                    vec![-turn * sin, turn * cos],
                    vec![-cos / radius, -sin / radius],
                ]
            }
            Geo::Arc3 { centre, u, w, radius, .. } => {
                let (sin, cos) = (s / radius).sin_cos();
                [
                    (0..3).map(|i| centre[i] + radius * (cos * u[i] + sin * w[i])).collect(),
                    (0..3).map(|i| -sin * u[i] + cos * w[i]).collect(),
                    (0..3).map(|i| -(cos * u[i] + sin * w[i]) / radius).collect(),
                ]
            }
            Geo::Clothoid { from, heading, k0, k1, length, plane } => {
                let angle = |u: f64| heading + k0 * u + 0.5 * (k1 - k0) * u * u / length;
                // The pose is the direction added up along the curve, which has no closed form: Simpson's
                // rule over 64 intervals, exact to far below a nanometre for the turns a blend makes.
                let (n, h) = (64, s / 64.0);
                let (mut x, mut y) = (0.0, 0.0);
                for i in 0..=n {
                    let weight = if i == 0 || i == n {
                        1.0
                    } else if i % 2 == 1 {
                        4.0
                    } else {
                        2.0
                    };
                    let (sin, cos) = angle(i as f64 * h).sin_cos();
                    (x, y) = (x + weight * cos, y + weight * sin);
                }
                let ((sin, cos), k) = (angle(s).sin_cos(), k0 + (k1 - k0) * s / length);
                let flat = [[from[0] + x * h / 3.0, from[1] + y * h / 3.0], [cos, sin], [-k * sin, k * cos]];
                match plane {
                    None => flat.map(|v| v.to_vec()),
                    // In space: the pose from the plane's point, direction and curvature along its two directions.
                    Some([o, e1, e2]) => {
                        let lift = |v: [f64; 2], point: f64| {
                            (0..3).map(|i| point * o[i] + v[0] * e1[i] + v[1] * e2[i]).collect()
                        };
                        [lift(flat[0], 1.0), lift(flat[1], 0.0), lift(flat[2], 0.0)]
                    }
                }
            }
            Geo::Spline { c, h, travelled, dims, .. } => {
                let u = spline_u(c, *h, travelled, s);
                let [d, d2, _] = poly_rates(c, u);
                let speed = norm(&d);
                let (dir, along) = (d.map(|x| x / speed), dot(&d, &d2) / speed);
                let pose = (0..*dims).map(|i| c.iter().rev().fold(0.0, |sum, cm| sum * u + cm[i])).collect();
                // The second derivative by distance: what of the second derivative by u is across the direction.
                [pose, dir[..*dims].to_vec(), (0..*dims).map(|i| (d2[i] - along * dir[i]) / (speed * speed)).collect()]
            }
            Geo::Carried { arc, from, by, length, turn } => {
                let share = arc.length() / length;
                let [mut pose, mut dir, mut curve] = arc.at(s * share);
                dir.iter_mut().for_each(|d| *d *= share);
                curve.iter_mut().for_each(|c| *c *= share * share);
                pose.extend(carried_tail(from, by, *length, *turn, s));
                dir.extend(by.iter().map(|b| b / length));
                curve.extend(by.iter().map(|_| 0.0));
                if let Some(k) = turn.filter(|k| slerps(from, by, *k)) {
                    // The orientation's rates in closed form, as `Slerp` has them.
                    let end = |i: usize| from[i] + by[i];
                    let [_, turned, bent] = crate::rigid::slerp_rates(
                        [from[k], from[k + 1], from[k + 2]],
                        [end(k), end(k + 1), end(k + 2)],
                        s / length,
                    );
                    for i in 0..3 {
                        let at = pose.len() - by.len() + k + i;
                        dir[at] = turned[i] / length;
                        curve[at] = bent[i] / (length * length);
                    }
                }
                [pose, dir, curve]
            }
        }
    }
}

/// Both orientations (rotation vectors) about one axis, on its same side: the turn goes along that axis and its rotation
/// vector along the straight line between them, with no bend. To the rounding of the turns' sizes: a turn that ends a
/// piece is the next one's start only to it (a level pose as 1e-17 rad about some axis), and the next turn bent by it.
fn one_axis(a: [f64; 3], b: [f64; 3]) -> bool {
    let size = |v: [f64; 3]| crate::rigid::dot(v, v).sqrt();
    let scale = (size(a) + size(b)).powi(2);
    size(crate::rigid::cross(a, b)) <= 1e-12 * scale
        && crate::rigid::dot(a, b) >= -1e-12 * scale
        && size(a).max(size(b)) < std::f64::consts::PI
}

/// Whether the orientation of a `Geo::Carried` (rx at `k` in `from`, going `by`) turns by a slerp that bends its rotation
/// vector (`one_axis`: it does not).
pub(super) fn slerps(from: &[f64], by: &[f64], k: usize) -> bool {
    let (a, b) =
        ([from[k], from[k + 1], from[k + 2]], [from[k] + by[k], from[k + 1] + by[k + 1], from[k + 2] + by[k + 2]]);
    !one_axis(a, b)
}

/// The other axes of a `Geo::Carried` at the distance s: evenly with it, but the orientation at `turn` by slerp.
pub(super) fn carried_tail(from: &[f64], by: &[f64], length: f64, turn: Option<usize>, s: f64) -> Vec<f64> {
    let mut tail: Vec<f64> = from.iter().zip(by).map(|(f, b)| f + b * s / length).collect();
    if let Some(k) = turn.filter(|k| slerps(from, by, *k)) {
        let end = |i: usize| from[i] + by[i];
        let turned =
            crate::rigid::slerp([from[k], from[k + 1], from[k + 2]], [end(k), end(k + 1), end(k + 2)], s / length);
        tail[k..k + 3].copy_from_slice(&turned);
    }
    tail
}

/// The u at which a spline span has run the distance s: from its table of distance travelled, then Newton's method on
/// the distance itself, which converges to rounding in two or three steps.
pub(super) fn spline_u(c: &Poly, h: f64, travelled: &[f64], s: f64) -> f64 {
    let part = travelled.partition_point(|t| *t <= s).clamp(1, SPLINE_PARTS) - 1;
    let (u0, du) = (part as f64 * h / SPLINE_PARTS as f64, h / SPLINE_PARTS as f64);
    let mut u = u0 + du * (s - travelled[part]) / (travelled[part + 1] - travelled[part]);
    for _ in 0..4 {
        let [d, ..] = poly_rates(c, u);
        u -= (travelled[part] + poly_distance(c, u0, u) - s) / norm(&d);
    }
    u
}

/// A smooth curve from `points[0]` through all of `points`: a cubic spline, one `Geo::Spline` per span.
///
/// The parameter u runs with the straight distance between the via points, and on each span the curve is a
/// cubic in u. The cubics are chosen so that the curve has no step in position, in direction or in curvature
/// at a via point (the first and second derivative by u agree there). At an end the curve takes the given
/// direction (`before` at the start, `after` at the end: that of the line or arc it joins); where there is
/// none it ends without curvature. That leaves one curve, found by solving for the derivatives at the
/// points (a system with three entries per row).
///
/// What it does not promise: the curvature at an end with a given direction is whatever the points ask for,
/// so where the spline joins a line or an arc the curvature steps, and the path passes that junction as
/// slowly as a line into an arc (`junction_speed`), unless a tolerance lets `ease` bend the spline's end to the
/// curvature of its neighbour.
///
/// `None` for a curve that nearly stops and turns on the spot somewhere (its speed by u, 1 on average, falls
/// below 0.05): via points and end directions that fight each other.
pub(super) fn spline(points: &[Vec<f64>], before: Option<Wide>, after: Option<Wide>) -> Option<Vec<Geo>> {
    let (n, dims) = (points.len() - 1, points[0].len());
    let h: Vec<f64> = points.windows(2).map(|w| distance(&w[0], &w[1])).collect();
    // A two-axis point has no third position: its chord there is zero.
    let chord = |i: usize, axis: usize| if axis < dims { (points[i + 1][axis] - points[i][axis]) / h[i] } else { 0.0 };
    // Rows (below, diagonal, above, right side) of the system for the derivatives at the points.
    let mut rows: Vec<[f64; 3]> = Vec::new();
    let mut right: Vec<Wide> = Vec::new();
    for i in 0..=n {
        let (row, side) = match (i, before, after) {
            (0, Some(dir), _) => ([0.0, 1.0, 0.0], dir),
            (0, None, _) => ([0.0, 2.0, 1.0], std::array::from_fn(|axis| 3.0 * chord(0, axis))),
            (i, _, Some(dir)) if i == n => ([0.0, 1.0, 0.0], dir),
            (i, _, None) if i == n => ([1.0, 2.0, 0.0], std::array::from_fn(|axis| 3.0 * chord(n - 1, axis))),
            _ => (
                [h[i], 2.0 * (h[i - 1] + h[i]), h[i - 1]],
                std::array::from_fn(|axis| 3.0 * (h[i] * chord(i - 1, axis) + h[i - 1] * chord(i, axis))),
            ),
        };
        rows.push(row);
        right.push(side);
    }
    // Elimination downwards, then substitution upwards.
    for i in 1..=n {
        let factor = rows[i][0] / rows[i - 1][1];
        rows[i][1] -= factor * rows[i - 1][2];
        right[i] = std::array::from_fn(|axis| right[i][axis] - factor * right[i - 1][axis]);
    }
    let mut d = vec![[0.0; WIDEST]; n + 1];
    for i in (0..=n).rev() {
        let above = if i < n { d[i + 1] } else { [0.0; WIDEST] };
        d[i] = std::array::from_fn(|axis| (right[i][axis] - rows[i][2] * above[axis]) / rows[i][1]);
    }
    (0..n)
        .map(|i| {
            let c = [
                std::array::from_fn(|axis| if axis < dims { points[i][axis] } else { 0.0 }),
                d[i],
                std::array::from_fn(|axis| (3.0 * chord(i, axis) - 2.0 * d[i][axis] - d[i + 1][axis]) / h[i]),
                std::array::from_fn(|axis| (d[i][axis] + d[i + 1][axis] - 2.0 * chord(i, axis)) / (h[i] * h[i])),
                [0.0; WIDEST],
                [0.0; WIDEST],
            ];
            span(c, h[i], dims)
        })
        .collect()
}

pub(super) fn distance(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| (a - b) * (a - b)).sum::<f64>().sqrt()
}

#[cfg(test)]
mod tests {
    use super::super::*;
    use super::*;

    /// A spline on three axes passes through its via points, leaves the line before it in that line's direction, and its
    /// plan keeps every axis within its speed, acceleration and jerk (to the 0.1 % of differencing the planned poses).
    #[test]
    fn a_spline_on_three_axes_passes_through_its_points_within_the_limits() {
        let pieces = parse(
            "line,0.0,0.0,-0.8
spline,0.1,0.1,-0.75
spline,0.2,0.0,-0.8
line,0.2,0.0,-0.9",
        )
        .unwrap();
        let geo = given(&[0.0, 0.0, -0.9], &pieces, ARC_SLACK).unwrap().0;
        let ends: Vec<Vec<f64>> = geo.iter().map(|g| g.at(g.length())[0].clone()).collect();
        assert!(distance(&ends[1], &[0.1, 0.1, -0.75]) < 1e-9 && distance(&ends[2], &[0.2, 0.0, -0.8]) < 1e-9);
        // Out of the vertical line upwards, into the last line downwards: no corner at either junction.
        assert!(
            distance(&geo[1].at(0.0)[1], &[0.0, 0.0, 1.0]) < 1e-9
                && distance(&geo[2].at(geo[2].length())[1], &[0.0, 0.0, -1.0]) < 1e-9
        );
        let (axes, cycle) = (axes3(), 1e-3);
        let points = plan(&axes, &[0.0, 0.0, -0.9], &pieces, cycle, 0.0, ARC_SLACK).unwrap();
        for w in points.windows(4) {
            for (i, axis) in axes.iter().enumerate() {
                let p = [w[0].1[i], w[1].1[i], w[2].1[i], w[3].1[i]];
                assert!(
                    ((p[1] - p[0]) / cycle).abs() <= 1.001 * axis.max_vel
                        && ((p[2] - 2.0 * p[1] + p[0]) / cycle.powi(2)).abs() <= 1.001 * axis.max_acc
                );
                assert!(((p[3] - 3.0 * p[2] + 3.0 * p[1] - p[0]) / cycle.powi(3)).abs() <= 1.001 * axis.max_jerk);
            }
        }
        assert!(distance(&points[points.len() - 1].1, &[0.2, 0.0, -0.9]) < 1e-9);
        // With a tolerance its junctions with the lines are eased as on two axes, within the tolerance.
        let eased = deviation(&axes, &[0.0, 0.0, -0.9], &pieces, 1e-3, ARC_SLACK).unwrap();
        assert!(eased > 0.0 && eased <= 1e-3, "{eased} m");
    }

    /// Splines: smooth curves through via points.
    /// (a) By hand: one spline piece between two points at rest has no direction to keep and no curvature at
    /// its ends, so it is the straight line between them, and u is the distance along it.
    /// (b) Geometry of four paths (between two lines; alone, from rest to rest; out of an arc and into an arc;
    /// a tight S of via points 20 mm apart): every via point is where one span hands over to the next, the
    /// path has no step in position or direction anywhere, none in curvature from span to span, and the curve
    /// leaves and meets its neighbours in their direction.
    /// (c) Timing by both the limits: speed, acceleration and jerk of both axes, by differences over one cycle
    /// as for arcs, stay within the axis limits (margin 0.1 %), from the start to the end of the path, and the
    /// planned poses pass every via point within half of what the tool travels in a cycle.
    #[test]
    fn a_spline_passes_through_its_via_points_within_the_axis_limits() {
        let (axes, cycle) = (axes(), 1e-3);
        let straight = plan(&axes, &[0.1, 0.1], &parse("spline,0.5,0.4").unwrap(), cycle, 0.0, ARC_SLACK).unwrap();
        // On the line through (0.1, 0.1) and (0.5, 0.4): 3 (x - 0.1) = 4 (z - 0.1).
        assert!(
            straight.iter().all(|(_, p)| (3.0 * (p[0] - 0.1) - 4.0 * (p[1] - 0.1)).abs() < 1e-12)
                && distance(&straight[straight.len() - 1].1, &[0.5, 0.4]) < 1e-12
        );
        let [Geo::Spline { travelled, .. }] =
            &given(&[0.1, 0.1], &parse("spline,0.5,0.4").unwrap(), ARC_SLACK).unwrap().0[..]
        else {
            panic!("one span")
        };
        assert!((travelled[SPLINE_PARTS] - 0.5).abs() < 1e-14 && (travelled[16] - 0.125).abs() < 1e-14);

        let paths = [
            ([0.1, 0.35], "line,0.3,0.35\nspline,0.4,0.3\nspline,0.5,0.32\nspline,0.6,0.2\nline,0.6,0.05"),
            ([0.2, 0.1], "spline,0.3,0.2\nspline,0.5,0.25\nspline,0.7,0.1"),
            (
                [0.1, 0.5],
                "line,0.3,0.5\narc,0.4,0.4,0.3,0.4,cw\nspline,0.45,0.3\nspline,0.55,0.25\narc,0.65,0.15,0.55,0.15,cw\nline,0.65,0.05",
            ),
            (
                [0.3, 0.2],
                "line,0.4,0.2\nspline,0.42,0.21\nspline,0.44,0.19\nspline,0.46,0.21\nspline,0.48,0.2\nline,0.6,0.2",
            ),
        ];
        for (start, text) in paths {
            let pieces = parse(text).unwrap();
            let geo = given(&start, &pieces, ARC_SLACK).unwrap().0;
            let via: Vec<&Vec<f64>> =
                pieces.iter().filter_map(|p| if let Piece::Spline(to) = p { Some(to) } else { None }).collect();
            let ends: Vec<Vec<f64>> =
                geo.iter().filter(|g| matches!(g, Geo::Spline { .. })).map(|g| g.at(g.length())[0].clone()).collect();
            assert_eq!(ends.len(), via.len(), "{text}");
            for (end, via) in ends.iter().zip(&via) {
                assert!(distance(end, via) < 1e-12, "{text}: span ends at {end:?}, via point {via:?}");
            }
            for pair in geo.windows(2) {
                let (before, after) = (pair[0].at(pair[0].length()), pair[1].at(0.0));
                let steps =
                    [distance(&before[0], &after[0]), distance(&before[1], &after[1]), distance(&before[2], &after[2])];
                let both = matches!(pair, [Geo::Spline { .. }, Geo::Spline { .. }]);
                assert!(steps[0] < 1e-12 && steps[1] < 1e-9 && (!both || steps[2] < 1e-6), "{text}: steps {steps:?}");
            }
            // With a tolerance of 0.1 mm the spline is eased into the lines and arcs it meets (`ease`), and an arc beside
            // it gets its transition curve towards the line at its other end (`blend`): no step in position, direction
            // or curvature at any junction, every planned pose within the reported deviation of the path as given, the
            // reported deviation within the tolerance, the axis limits kept, the via points still passed, and faster.
            let (eased, reported) = geometry(&axes, &start, &pieces, 1e-4, &axis_limits(&axes), ARC_SLACK).unwrap();
            assert!(
                reported <= 1e-4 + 1e-12 && (reported > 0.0) == (eased.len() > geo.len()),
                "{text}: {reported} m reported, {} pieces from {}",
                eased.len(),
                geo.len()
            );
            for pair in eased.windows(2) {
                let (before, after) = (pair[0].at(pair[0].length()), pair[1].at(0.0));
                let steps =
                    [distance(&before[0], &after[0]), distance(&before[1], &after[1]), distance(&before[2], &after[2])];
                assert!(steps[0] < 1e-11 && steps[1] < 1e-9 && steps[2] < 1e-6, "{text}, eased: steps {steps:?}");
            }
            let (smooth, given_plan) = (
                plan(&axes, &start, &pieces, cycle, 1e-4, ARC_SLACK).unwrap(),
                plan(&axes, &start, &pieces, cycle, 0.0, ARC_SLACK).unwrap(),
            );
            let peak = peak_rates(&smooth, cycle);
            for (i, axis) in axes.iter().enumerate() {
                assert!(
                    peak[0][i] <= 1.001 * axis.max_vel
                        && peak[1][i] <= 1.001 * axis.max_acc
                        && peak[2][i] <= 1.001 * axis.max_jerk,
                    "{text}, eased, axis {i}: {peak:?}"
                );
            }
            let line = polyline(&geo);
            let furthest = smooth.iter().map(|p| off_line(&line, &p.1)).fold(0.0, f64::max);
            assert!(furthest <= reported + 1e-7, "{text}: {furthest} m off the given path, {reported} m reported");
            for via in &via {
                let nearest = smooth.iter().map(|p| distance(&p.1, via)).fold(f64::INFINITY, f64::min);
                assert!(nearest <= 0.5 * 0.8 * cycle * 1.01, "{text}, eased: {nearest} m past the via point {via:?}");
            }
            let (eased_time, given_time) = (smooth[smooth.len() - 1].0, given_plan[given_plan.len() - 1].0);
            assert!(reported == 0.0 || eased_time < given_time, "{text}: {eased_time} s eased against {given_time} s");
            println!("eased: {eased_time} s against {given_time} s, off by {furthest} m of {reported} m reported");

            let points = plan(&axes, &start, &pieces, cycle, 0.0, ARC_SLACK).unwrap();
            let peak = peak_rates(&points, cycle);
            for (i, axis) in axes.iter().enumerate() {
                assert!(
                    peak[0][i] <= 1.001 * axis.max_vel
                        && peak[1][i] <= 1.001 * axis.max_acc
                        && peak[2][i] <= 1.001 * axis.max_jerk,
                    "{text}, axis {i}: {peak:?}"
                );
            }
            let last = points.len() - 1;
            let end = geo[geo.len() - 1].at(geo[geo.len() - 1].length())[0].clone();
            assert!(
                points[0].1 == start
                    && distance(&points[last].1, &end) < 1e-9
                    && distance(&points[last].1, &points[last - 1].1) < 1e-6,
                "{text}"
            );
            for via in &via {
                let nearest = points.iter().map(|p| distance(&p.1, via)).fold(f64::INFINITY, f64::min);
                assert!(nearest <= 0.5 * 0.8 * cycle * 1.01, "{text}: {nearest} m past the via point {via:?}");
            }
            println!("{} s, peak rates {peak:?}: {}", points[last].0, text.replace('\n', " | "));
        }

        // A via point straight back along the line before it: the curve would have to turn on the spot.
        assert_eq!(
            plan(&axes, &[0.1, 0.35], &parse("line,0.5,0.35\nspline,0.3,0.35").unwrap(), cycle, 0.0, ARC_SLACK)
                .unwrap_err()
                .key,
            "error-path"
        );
        // A via point given twice counts once, and a spline of nothing but where the path stands is no piece.
        let twice = given(&[0.2, 0.1], &parse("spline,0.3,0.2\nspline,0.3,0.2\nspline,0.5,0.25").unwrap(), ARC_SLACK)
            .unwrap()
            .0;
        assert_eq!(twice.len(), 2);
        assert_eq!(
            plan(&axes, &[0.2, 0.1], &parse("spline,0.2,0.1").unwrap(), cycle, 0.0, ARC_SLACK).unwrap_err().key,
            "error-path"
        );
    }

    /// A turn about one axis (from no turn to (0.075, 0.075, 0.1) rad, or on along that axis) does not bend its rotation
    /// vector: turns about one axis add, so it runs along the straight line, at the line's rate, with no second
    /// derivative. Its differences had a bend of rounding (2e-8 rad/m^2), and the time-optimal plan gave such a piece
    /// 0.4 of its axes' jerk; a turn that changes its axis still bends.
    #[test]
    fn a_turn_about_one_axis_does_not_bend_its_rotation_vector() {
        let to = [0.04, 0.04, 0.43, 0.075, 0.075, 0.1];
        let length = to.iter().map(|v| v * v).sum::<f64>().sqrt();
        // From no turn, from a level pose to the rounding (as a previous piece ends at it), and from along the axis.
        for from in [vec![0.0; 6], vec![0.0, 0.0, 0.0, 1e-17, -2e-17, 0.0], vec![0.0, 0.0, 0.0, 0.03, 0.03, 0.04]] {
            let piece = Geo::Slerp { from: from.clone(), to: to.to_vec(), length, at: 3 };
            for s in [0.0, 0.3 * length, length] {
                let [pose, d1, d2] = piece.at(s);
                for i in 3..6 {
                    let line = from[i] + (to[i] - from[i]) * s / length;
                    assert!((pose[i] - line).abs() < 1e-15 && d2[i] == 0.0, "{s}: {pose:?} {d2:?}");
                    assert!((d1[i] - (to[i] - from[i]) / length).abs() < 1e-15, "{d1:?}");
                }
            }
        }
        let turning = Geo::Slerp { from: vec![0.0, 0.0, 0.0, 0.3, 0.0, 0.0], to: to.to_vec(), length, at: 3 };
        assert!(turning.at(0.5 * length)[2][3..].iter().any(|v| v.abs() > 1e-3));
    }

    /// The orientation's rates on a turning slerp are the closed form's: for three pairs of rotation vectors (one of 2.8
    /// rad turns, one of 0.03 rad where the series of the closed form takes over, one of 0.7 rad), at the
    /// ends and past them, `Geo::at`'s rates agree within 1e-9 (relative to the larger of 1 and the rate) with seven-point
    /// central differences of its own pose over 2 % of the piece. The place's axes keep their even rate and no bend.
    #[test]
    fn a_slerps_orientation_rates_are_the_closed_forms() {
        let cases = [
            ([0.0, 0.0, 0.0, 2.0, 0.5, -0.4], [0.1, 0.0, 0.0, -1.0, 0.8, 1.3]),
            ([0.0, 0.0, 0.0, 0.01, 0.02, 0.0], [0.1, 0.0, 0.0, 0.0, 0.01, 0.03]),
            ([0.0, 0.0, 0.0, 0.3, -0.2, 0.1], [0.1, 0.0, 0.0, -0.2, 0.3, 0.5]),
        ];
        for (from, to) in cases {
            let length = from.iter().zip(&to).map(|(f, t)| (t - f) * (t - f)).sum::<f64>().sqrt();
            let piece = Geo::Slerp { from: from.to_vec(), to: to.to_vec(), length, at: 3 };
            let h = 0.02;
            for share in [0.0, 0.3, 1.0, -0.05, 1.04] {
                let pose = |k: f64| piece.at((share + k * h) * length).into_iter().next().unwrap();
                let p: Vec<Vec<f64>> = (-3..=3).map(|k| pose(k as f64)).collect();
                let [_, first, second] = piece.at(share * length);
                let by_1 = [-1.0 / 60.0, 3.0 / 20.0, -0.75, 0.0, 0.75, -3.0 / 20.0, 1.0 / 60.0];
                let by_2 = [1.0 / 90.0, -3.0 / 20.0, 1.5, -49.0 / 18.0, 1.5, -3.0 / 20.0, 1.0 / 90.0];
                let rate = |i: usize| (0..7).map(|k| by_1[k] * p[k][i]).sum::<f64>() / (h * length);
                let bend = |i: usize| (0..7).map(|k| by_2[k] * p[k][i]).sum::<f64>() / (h * h * length * length);
                // The vector's own size is the scale: a small component of a large rate has the vector's absolute error.
                let size = |f: &dyn Fn(usize) -> f64| (3..6).map(|i| f(i).abs()).fold(1.0, f64::max);
                let (big_rate, big_bend) = (size(&rate), size(&bend));
                for i in 3..6 {
                    assert!(
                        (first[i] - rate(i)).abs() < 1e-9 * big_rate,
                        "rate {i} at {share}: {} to {}",
                        first[i],
                        rate(i)
                    );
                    assert!(
                        (second[i] - bend(i)).abs() < 1e-9 * big_bend,
                        "bend {i} at {share}: {} to {}",
                        second[i],
                        bend(i)
                    );
                }
                for i in 0..3 {
                    assert_eq!((first[i], second[i]), ((to[i] - from[i]) / length, 0.0));
                }
            }
        }
    }

    /// The binormal jerk of a spline span: p(u) = (u, u^2, u^3) has d = (1, 0, 0), d2 = (0, 2, 0), d3 = (0, 0, 6) at u = 0, so
    /// n = d x d2 = (0, 0, 2), kappa = |n| / |d|^3 = 2, tau = n . d3 / |n|^2 = 12 / 4 = 3 and kappa tau = 6, the largest
    /// on the span (n . d3 is 12 everywhere and |d|^3 |n| only grows with u); a span on two axes has none.
    #[test]
    fn a_spline_span_knows_its_curvature_times_torsion() {
        let mut c: Poly = [[0.0; WIDEST]; 6];
        (c[1][0], c[2][1], c[3][2]) = (1.0, 1.0, 1.0);
        let Some(Geo::Spline { binormal, .. }) = span(c, 0.1, 3) else { panic!("a span") };
        assert!((binormal / (SPLINE_MARGIN * 6.0) - 1.0).abs() < 1e-9, "{binormal}, 6 by hand with the margin");
        c[3][2] = 0.0;
        let Some(Geo::Spline { binormal, .. }) = span(c, 0.1, 2) else { panic!("a span") };
        assert_eq!(binormal, 0.0);
    }
}
