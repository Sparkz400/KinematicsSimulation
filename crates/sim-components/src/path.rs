//! Paths of straight lines, circular arcs and smooth curves through via points in tool coordinates, and the
//! planning of the timing along them.
//! Both planners give poses at times, one per profile cycle, which `Command::Trajectory` runs.
//!
//! A path file has one piece per line. The path starts where the machine stands.
//!
//! ```text
//! line,0.5,0.35              straight to this point: one position per axis
//! arc,0.6,0.25,0.5,0.25,cw   on a circle to the point (0.6, 0.25) around the centre (0.5, 0.25)
//! spline,0.7,0.2             on a smooth curve through this point
//! ```
//!
//! `cw` and `ccw` are seen with the first axis to the right and the second upwards. An arc that ends on the end
//! of the piece before it is a full turn. As the first piece an arc has to end at least 1 mm from where the
//! machine stands (see `FIRST_ARC`). Spline pieces that follow one another form one curve through all their points (see
//! `spline`); it leaves the line or arc before it in that piece's direction and ends in the direction the
//! line or arc after it starts with. Lines work on any number of axes; arcs and splines on two and on three (see
//! below). Empty lines and lines starting with `#` are skipped.
//!
//! On a machine with three axes (x, y, z) a line has three positions (`line,0.1,0.0,-0.8`), and so does a spline
//! point. An arc gives its end and its centre with three positions each, `arc,x,y,z,cx,cy,cz,cw`: it lies in the
//! plane through where it starts, its end and its centre, and `cw`/`ccw` is seen from the side of that plane its
//! normal points to when the normal is taken upwards (+z); for a vertical plane, towards the viewer (-y), as the
//! scene looks at the machine; for the y-z plane, from +x. So an arc in the x-z plane is seen as on a two-axis
//! machine with x and z. What three axes do not have: a full turn (start and end the same). A half turn (start, centre
//! and end on one line) leaves the plane open: a program states it (`Piece::Arc::plane`, G17, G18, G19, the three points
//! of a MoveC), else it is laid in the first of the x-y, x-z and y-z planes that holds the line; one that no such plane
//! holds, or that the stated plane does not hold, is refused. Transition curves on three axes are laid in the plane of the arc
//! they meet (`blend3`); where two arcs in different planes meet, the path passes as given.
//!
//! Where the axes are x, y, z and an orientation as a rotation vector rx, ry, rz (an arm in tool space), a line moves
//! the place straight and turns the orientation by slerp (`Geo::Slerp`): about one fixed axis at a steady rate, not
//! along the straight line between the two rotation vectors, which is not the same turn where they are not parallel.

use crate::control::CommandError;
use crate::drive::DriveParams;
use sim_core::{AxisInfo, Machine};
use std::sync::Arc;

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Piece {
    /// Straight to this point.
    Line(Vec<f64>),
    /// On a circle around `centre` to the point `to`. `plane` is the normal of the circle's plane where the program
    /// states it (G17, G18, G19, or the three points of a MoveC): on three axes or more it tells the plane of a half turn,
    /// which start, end and centre on one line leave open. `None`: the first of the x-y, x-z and y-z planes that holds the
    /// start's radius (see `arc3`).
    Arc {
        to: Vec<f64>,
        centre: Vec<f64>,
        clockwise: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        plane: Option<[f64; 3]>,
    },
    /// On a smooth curve through this point; consecutive ones form one curve.
    Spline(Vec<f64>),
}

/// Reads a path file (format: see the top of this file). The error is the line that cannot be read.
pub fn parse(text: &str) -> Result<Vec<Piece>, String> {
    let mut pieces = Vec::new();
    for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        let fields: Vec<&str> = line.split(',').map(str::trim).collect();
        let numbers = |fields: &[&str]| {
            fields.iter().map(|v| v.parse().ok().filter(|n: &f64| n.is_finite())).collect::<Option<Vec<f64>>>()
        };
        let turn = fields[fields.len() - 1];
        let piece = match fields[0] {
            "line" if fields.len() > 1 => numbers(&fields[1..]).map(Piece::Line),
            "spline" if fields.len() > 1 => numbers(&fields[1..]).map(Piece::Spline),
            // The end and the centre: two positions each, three each, or on more axes the end's and three.
            "arc" if fields.len() >= 6 && fields.len() != 7 && (turn == "cw" || turn == "ccw") => {
                let count = fields.len() - 2;
                let split = match count {
                    4 => 2,
                    6 => 3,
                    _ => count - 3,
                };
                numbers(&fields[1..fields.len() - 1]).map(|n| Piece::Arc {
                    to: n[..split].to_vec(),
                    centre: n[split..].to_vec(),
                    clockwise: turn == "cw",
                    plane: None,
                })
            }
            _ => None,
        };
        pieces.push(piece.ok_or(line.to_string())?);
    }
    Ok(pieces)
}

/// Reads a path given as poses at times: per line the time in seconds and one position per axis. Lines that
/// do not start with a number (a header, comments) are skipped. The error is the line that cannot be read.
pub fn parse_trajectory(text: &str) -> Result<Vec<(f64, Vec<f64>)>, String> {
    let mut points = Vec::new();
    for line in text.lines() {
        let mut fields = line.split(',').map(|f| f.trim().parse::<f64>());
        let Some(Ok(time)) = fields.next() else { continue };
        let pose: Vec<f64> = fields.collect::<Result<_, _>>().map_err(|_| line.to_string())?;
        if !time.is_finite() || pose.iter().any(|v| !v.is_finite()) {
            return Err(line.to_string());
        }
        points.push((time, pose));
    }
    Ok(points)
}

/// A piece with its start and its length worked out.
#[derive(Clone)]
enum Geo {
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
const WIDEST: usize = 6;

/// A vector on up to `WIDEST` axes, zeros after the axes it has.
type Wide = [f64; WIDEST];

/// The coefficients of a spline span's polynomial in u, per power, for up to `WIDEST` axes.
type Poly = [Wide; 6];

fn norm3(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `dot3` and `norm3` on any number of axes (the sums of a three-axis vector with zeros after it are the same).
fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

fn norm(a: &[f64]) -> f64 {
    dot(a, a).sqrt()
}

/// The first three of a spline's rates, for the cross products of a span on up to three axes.
fn first3(a: &Wide) -> [f64; 3] {
    [a[0], a[1], a[2]]
}

/// A vector as a `Wide` one: zeros after its axes. `None` with more axes than `WIDEST`.
fn wide(v: &[f64]) -> Option<Wide> {
    (v.len() <= WIDEST).then(|| std::array::from_fn(|i| v.get(i).copied().unwrap_or(0.0)))
}

/// A spline span's table of distance travelled has this many parts.
const SPLINE_PARTS: usize = 64;
/// The curvature of a spline span and its rate of change are looked at at 4 * `SPLINE_PARTS` + 1 places; what
/// they reach in between is covered by raising the largest found by this factor.
const SPLINE_MARGIN: f64 = 1.05;

/// Derivatives of a spline span's polynomial by u: first, second, third.
fn poly_rates(c: &Poly, u: f64) -> [Wide; 3] {
    // The k-th derivative: sum over m of m! / (m - k)! c_m u^(m - k).
    let rate = |k: usize, i: usize| {
        (k..6).rev().fold(0.0, |sum, m| sum * u + c[m][i] * ((m - k + 1)..=m).map(|f| f as f64).product::<f64>())
    };
    [1, 2, 3].map(|k| std::array::from_fn(|i| rate(k, i)))
}

/// The same polynomial with u counted from `from`: its coefficients around that point.
fn poly_shift(c: &Poly, from: f64) -> Poly {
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
fn span(c: Poly, h: f64, dims: usize) -> Option<Geo> {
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
    fn length(&self) -> f64 {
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
    fn at(&self, s: f64) -> [Vec<f64>; 3] {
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
fn slerps(from: &[f64], by: &[f64], k: usize) -> bool {
    let (a, b) =
        ([from[k], from[k + 1], from[k + 2]], [from[k] + by[k], from[k + 1] + by[k + 1], from[k + 2] + by[k + 2]]);
    !one_axis(a, b)
}

/// The other axes of a `Geo::Carried` at the distance s: evenly with it, but the orientation at `turn` by slerp.
fn carried_tail(from: &[f64], by: &[f64], length: f64, turn: Option<usize>, s: f64) -> Vec<f64> {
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
fn spline_u(c: &Poly, h: f64, travelled: &[f64], s: f64) -> f64 {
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
fn spline(points: &[Vec<f64>], before: Option<Wide>, after: Option<Wide>) -> Option<Vec<Geo>> {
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

fn distance(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| (a - b) * (a - b)).sum::<f64>().sqrt()
}

/// The path the planners time: the pieces laid end to end from `start`, with transition curves where the
/// tolerance allows them (`blend` between lines and arcs, `ease` where a spline meets a line or an arc), and how
/// far that path is from the given one at most. `speed` is the highest speed along a piece that the planner will
/// allow, which sets how long a transition has to be. On three axes the curves between lines and arcs are laid in the
/// arcs' planes (`blend3`); paths on other numbers of axes have only lines and run as given. Corners are rounded first,
/// within the corner tolerance (`round_corners`).
fn geometry(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    speed: &dyn Fn(&Geo) -> f64,
    slack: f64,
) -> Result<(Vec<Geo>, f64), CommandError> {
    geometry_fed(axes, start, pieces, &[], tolerance, speed, slack).map(|(geo, off, _)| (geo, off))
}

/// `geometry` for pieces with a speed cap each (`feeds`, see `given_fed`): and per piece of the path its cap. Each stretch
/// of pieces at one cap is shaped on its own, with the cap as a bound on its `speed`, so that no corner is rounded and no
/// transition curve laid across a change of the cap (at the junction the path passes at the lower cap, as `timed` has it).
fn geometry_fed(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    feeds: &[f64],
    tolerance: impl Into<Tolerance>,
    speed: &dyn Fn(&Geo) -> f64,
    slack: f64,
) -> Result<(Vec<Geo>, f64, Vec<f64>), CommandError> {
    let tolerance = tolerance.into();
    let (geo, off, caps) = given_fed(start, pieces, feeds, slack)?;
    let (mut out, mut shaped, mut moved, mut at) = (Vec::new(), Vec::new(), 0.0f64, 0);
    while at < geo.len() {
        let cap = caps[at];
        // One feed, a rounding apart per block (its length over its time), is one cap; the infinite one is equal to itself.
        let end = at + caps[at..].iter().take_while(|c| **c == cap || (*c - cap).abs() <= 1e-9 * cap).count();
        let (part, deviation) = shape(axes, start.len(), geo[at..end].to_vec(), tolerance, &|g| speed(g).min(cap));
        shaped.extend(part.iter().map(|_| cap));
        out.extend(part);
        moved = moved.max(deviation);
        at = end;
    }
    Ok((out, off + moved, shaped))
}

/// The pieces as given, `geo`, shaped (see `geometry`) and how far that moves them at most.
fn shape(
    axes: &[AxisInfo],
    dims: usize,
    mut geo: Vec<Geo>,
    tolerance: Tolerance,
    speed: &dyn Fn(&Geo) -> f64,
) -> (Vec<Geo>, f64) {
    let Tolerance { path: tolerance, corner } = tolerance;
    let n = axes.len();
    let tool_space = (6..=7).contains(&n) && axes[n - 3..].iter().map(|a| a.id).eq(["rx", "ry", "rz"]);
    // An arc's tail (the axes after x, y, z) ends in rx, ry, rz: its orientation turns by slerp (`arc_on`), also where a
    // corner next to it is rounded (`trimmed` cuts the slerp).
    if tool_space {
        for g in &mut geo {
            if let Geo::Carried { turn, .. } = g {
                *turn = Some(n - 6);
            }
        }
    }
    let (mut geo, rounded) = round_corners(geo, corner);
    // An orientation as a rotation vector turns by slerp along a line (what is left of it after its corners are
    // rounded: the rounding curves pass the rotation vector as any other axis, within the corner tolerance).
    // x, y, z, rx, ry, rz, or with an axis before them (an arm on a track).
    if tool_space {
        for g in &mut geo {
            if let Geo::Line { from, dir, length } = g {
                let to = from.iter().zip(dir.iter()).map(|(f, d)| f + *length * d).collect();
                *g = Geo::Slerp { from: from.clone(), to, length: *length, at: n - 3 };
            }
        }
    }
    if tolerance <= 0.0 {
        return (geo, rounded);
    }
    // The speeds of the pieces as given, in space: `blend3` hands `blend` the pieces in a plane's coordinates.
    let speeds: Vec<f64> = geo.iter().map(speed).collect();
    let (geo, moved) = match dims {
        2 => blend(geo, &speeds, axes, tolerance),
        3 => blend3(geo, &speeds, axes, tolerance),
        _ => (geo, 0.0),
    };
    let (geo, eased) = ease(geo, axes, tolerance, speed);
    // The three change different places of the path, so the largest of them counts.
    (geo, moved.max(eased).max(rounded))
}

/// How far a planned path may leave the pieces as given: `path` for the transition curves where pieces meet in their
/// direction (`profile.path_tolerance_m`), `corner` for rounding the corners (`round_corners`,
/// `profile.corner_tolerance_m`). A tolerance alone is a path tolerance, with corners stopped at.
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tolerance {
    pub path: f64,
    pub corner: f64,
}

impl From<f64> for Tolerance {
    fn from(path: f64) -> Self {
        Self { path, corner: 0.0 }
    }
}

/// The highest speed along a piece within the axis limits, as `plan` times it.
fn axis_speed(axes: &[AxisInfo]) -> impl Fn(&Geo) -> f64 {
    let bounds = axis_bounds(axes);
    move |geo| limits(geo, &bounds)[0]
}

/// How far the path that is planned for these pieces is from the pieces as given, at most: the deviation
/// the transition curves make, plus how far an arc ends off its stated end (`given`). Zero with a tolerance of
/// zero and arcs that end on their circles. For the plan within the axis limits. A program's run with a feed per piece
/// (`plan_feeds`) is shaped per stretch of one feed, with no curve across a change of feed and shorter curves at a lower
/// feed: this reads it as without the feeds, so it may read higher than that run's own path, never lower, and never
/// more than the larger of the two tolerances plus how far an arc ends off its stated end.
pub fn deviation(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<f64, CommandError> {
    Ok(geometry(axes, start, pieces, tolerance, &axis_speed(axes), slack)?.1)
}

/// For an arc that is the first piece: how far its end may be off the circle through its start (the planners'
/// `slack`). A path starts at the setpoint of the machine at rest, which is where the motors stand: under belt
/// stretch and gear twist that far from the pose the file was written for. The controller passes
/// `Machine::setpoint_slack` (12 and 46 um on a gantry holding its Z axis against gravity, within this default of
/// 0.1 mm; more on the delta, whose gearboxes sag under the platform); this is for a path from a stated point.
pub const ARC_SLACK: f64 = 1e-4;
/// A first arc has to end at least this far from where the machine stands, and at least ten times the slack.
/// Nearer, a full turn (whose end is up to the slack from there) cannot be told from a short arc (a 130 um arc ran
/// as a full turn), so neither is guessed: the path is refused, and the file states the start with a `line` to it
/// first, after which the arc is no longer the first piece. The margin of ten over the slack keeps a first arc that
/// is run at most a tenth longer or shorter than the one the file means.
const FIRST_ARC: f64 = 1e-3;
/// For every later arc: how far the stated end may be off the circle through the stated end before it.
const ARC_TOLERANCE: f64 = 1e-5;

pub(crate) fn piece_end(piece: &Piece) -> &Vec<f64> {
    let (Piece::Line(to) | Piece::Arc { to, .. } | Piece::Spline(to)) = piece;
    to
}

/// The pieces laid end to end from `start`, and how far a piece ends off its stated end at most: an arc is
/// laid on the circle through where the path stands, which its stated end may miss by the tolerances above.
/// Pieces without length are left out.
#[cfg(test)]
fn given(start: &[f64], pieces: &[Piece], slack: f64) -> Result<(Vec<Geo>, f64), CommandError> {
    given_fed(start, pieces, &[], slack).map(|(geo, off, _)| (geo, off))
}

/// `given` and per piece it returns the speed cap along the path of the piece it came from (`feeds`: one per piece,
/// none or too few: no cap, infinite), the lowest of a run of spline pieces, which is one curve.
fn given_fed<'a>(
    start: &[f64],
    pieces: &'a [Piece],
    feeds: &[f64],
    slack: f64,
) -> Result<(Vec<Geo>, f64, Vec<f64>), CommandError> {
    let bad = Err(CommandError { key: "error-path" });
    let (mut here, mut out): (Vec<f64>, Vec<Geo>) = (start.to_vec(), Vec::new());
    let mut caps: Vec<f64> = Vec::new();
    let feed = |from: usize, to: usize| {
        (from..to).map(|i| feeds.get(i).copied().unwrap_or(f64::INFINITY)).fold(f64::INFINITY, f64::min)
    };
    // The end the file stated last; none before the first piece, where the path stands on the machine's setpoint.
    let (mut stated, mut off): (Option<&'a Vec<f64>>, f64) = (None, 0.0);
    let mut rest = pieces;
    while let Some((piece, after)) = rest.split_first() {
        rest = after;
        let index = pieces.len() - rest.len() - 1;
        let geo = match piece {
            Piece::Spline(_) if (2..=WIDEST).contains(&here.len()) => {
                // The whole run of spline pieces is one curve; a via point given twice counts once.
                let run = 1 + rest.iter().take_while(|p| matches!(p, Piece::Spline(_))).count();
                let mut points = vec![here.clone()];
                for to in std::iter::once(piece)
                    .chain(&rest[..run - 1])
                    .filter_map(|p| if let Piece::Spline(to) = p { Some(to) } else { None })
                {
                    if to.len() != here.len() {
                        return bad;
                    }
                    if distance(to, &points[points.len() - 1]) > 1e-9 {
                        points.push(to.clone());
                    }
                }
                rest = &rest[run - 1..];
                stated = Some(piece_end(&pieces[pieces.len() - rest.len() - 1]));
                if points.len() < 2 {
                    continue;
                }
                let end = &points[points.len() - 1];
                // The direction the piece before ends with, and the one the line or arc after starts with.
                let before = out.last().and_then(|g| wide(&g.at(g.length())[1]));
                let after = match rest.first() {
                    Some(Piece::Line(to)) if to.len() == end.len() && distance(to, end) > 1e-9 => {
                        wide(&to.iter().zip(end).map(|(t, e)| (t - e) / distance(to, end)).collect::<Vec<_>>())
                    }
                    Some(Piece::Arc { centre, clockwise, .. })
                        if centre.len() == 2 && end.len() == 2 && distance(end, centre) > 1e-6 =>
                    {
                        let (turn, radius) = (if *clockwise { -1.0 } else { 1.0 }, distance(end, centre));
                        wide(&[-turn * (end[1] - centre[1]) / radius, turn * (end[0] - centre[0]) / radius])
                    }
                    Some(Piece::Arc { to, centre, clockwise, plane })
                        if end.len() >= 3
                            && to.len() == end.len()
                            && (centre.len() == 3 || centre.len() == end.len()) =>
                    {
                        arc_on(end, to, centre, *clockwise, *plane).and_then(|g| wide(&g.at(0.0)[1]))
                    }
                    _ => None,
                };
                let Some(spans) = spline(&points, before, after) else { return bad };
                here = end.clone();
                caps.extend(spans.iter().map(|_| feed(index, index + run)));
                out.extend(spans);
                continue;
            }
            Piece::Line(to) if to.len() == here.len() => {
                let length = distance(to, &here);
                Geo::Line {
                    dir: to.iter().zip(&here).map(|(t, h)| (t - h) / length).collect(),
                    from: here.clone(),
                    length,
                }
            }
            Piece::Arc { to, centre, clockwise, .. } if here.len() == 2 && to.len() == 2 && centre.len() == 2 => {
                let radius = distance(&here, centre);
                // The arc starts where the path stands and takes its radius from there. What it is, a full turn
                // or by which angle it turns, is told from the points the file states: the end stated before
                // it and its own. Only a first piece has none before it and is told from where the machine
                // stands, with the slack that needs; too near to there it is not told at all (`FIRST_ARC`).
                let (from, slack) = match stated {
                    Some(p) => (&p[..], ARC_TOLERANCE),
                    None => (&here[..], slack),
                };
                if !(radius > 1e-6 && (distance(to, centre) - distance(from, centre)).abs() < slack) {
                    return bad;
                }
                if stated.is_none() && distance(to, from) < FIRST_ARC.max(10.0 * slack) {
                    return Err(CommandError { key: "error-path-first-arc" });
                }
                let angle = |p: &[f64]| (p[1] - centre[1]).atan2(p[0] - centre[0]);
                let turn = if *clockwise { -1.0 } else { 1.0 };
                let full = distance(to, from) < 1e-9;
                let sweep = if full {
                    std::f64::consts::TAU
                } else {
                    (turn * (angle(to) - angle(from))).rem_euclid(std::f64::consts::TAU)
                };
                Geo::Arc {
                    centre: [centre[0], centre[1]],
                    radius,
                    from_angle: angle(&here),
                    turn,
                    length: sweep * radius,
                }
            }
            // The centre may carry the machine's other axes too (a program's), of which the arc takes the first three.
            Piece::Arc { to, centre, clockwise, plane }
                if here.len() >= 3 && to.len() == here.len() && (centre.len() == 3 || centre.len() == here.len()) =>
            {
                let centre = &centre[..3];
                // Its end is told from the end stated before it, as on two axes. An arc in space is never a full turn,
                // so a first arc needs no distance from where the machine stands. On more than three axes the arc is
                // on the first three, and the others go along with it (`arc_on`).
                let (from, slack) = match stated {
                    Some(p) => (&p[..], ARC_TOLERANCE),
                    None => (&here[..], slack),
                };
                if (distance(&to[..3], centre) - distance(&from[..3], centre)).abs() >= slack {
                    return bad;
                }
                let Some(geo) = arc_on(&here, to, centre, *clockwise, *plane) else { return bad };
                geo
            }
            _ => return bad,
        };
        if geo.length() > 1e-9 {
            // The next piece starts where this one really ends, so the path has no jump.
            here = geo.at(geo.length())[0].clone();
            out.push(geo);
            caps.push(feed(index, index + 1));
        }
        stated = Some(piece_end(piece));
        off = off.max(distance(&here, piece_end(piece)));
    }
    // Below a nanometre it is rounding.
    if out.is_empty() { bad } else { Ok((out, if off > 1e-9 { off } else { 0.0 }, caps)) }
}

/// An arc in space from `from` around `centre` towards `to`, in the plane of the three points, turning clockwise or
/// counter-clockwise as seen from the side its normal points to: the normal taken upwards (+z), for a vertical plane
/// towards the viewer (-y), for the y-z plane along +x (see the top of the file). `None` where the three points leave
/// the plane open (on one line: a half or a full turn) or the radius is nil.
fn arc3(from: &[f64], to: &[f64], centre: &[f64], clockwise: bool, plane: Option<[f64; 3]>) -> Option<Geo> {
    let at = |p: &[f64]| [p[0] - centre[0], p[1] - centre[1], p[2] - centre[2]];
    let (a, b) = (at(from), at(to));
    let radius = norm3(a);
    let mut normal = cross3(a, b);
    let mut size = norm3(normal);
    if radius < 1e-6 {
        return None;
    }
    if size < 1e-9 * radius * norm3(b) {
        // A half turn (end opposite the start) leaves the plane open: the one the program states (`plane`, which the
        // start's radius has to lie in), else the first of the x-y, x-z and y-z planes that holds the start's radius, as
        // G17 before G18 before G19 would. A full turn has no end to tell it from.
        if dot3(a, b) >= 0.0 {
            return None;
        }
        let flat = |i: usize| a[i].abs() < 1e-9 * radius;
        normal = match plane {
            Some(n) if norm3(n) > 0.0 && dot3(a, n).abs() <= 1e-9 * radius * norm3(n) => n,
            Some(_) => return None,
            None if flat(2) => [0.0, 0.0, 1.0],
            None if flat(1) => [0.0, 1.0, 0.0],
            None if flat(0) => [1.0, 0.0, 0.0],
            None => return None,
        };
        size = norm3(normal);
    }
    normal = normal.map(|x| x / size);
    let view = if normal[2].abs() > 1e-9 {
        [0.0, 0.0, 1.0]
    } else if normal[1].abs() > 1e-9 {
        [0.0, -1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    if dot3(normal, view) < 0.0 {
        normal = normal.map(|x| -x);
    }
    // Counter-clockwise seen from the normal's side turns from u towards normal x u.
    let u = a.map(|x| x / radius);
    let w = cross3(normal, u).map(|x| if clockwise { -x } else { x });
    let angle = dot3(b, w).atan2(dot3(b, u)).rem_euclid(std::f64::consts::TAU);
    Some(Geo::Arc3 { centre: [centre[0], centre[1], centre[2]], u, w, radius, length: angle * radius })
}

/// `arc3` on three axes or more: the arc on the first three (the centre has three positions), and on a machine with more
/// axes the others carried along from where the arc starts to its end, each evenly with the distance (`Geo::Carried`):
/// a SCARA's or a delta's turn, an arm's orientation in tool space.
///
/// An arm's orientation (rx, ry, rz) goes along by the quaternion slerp between its two ends, as a line's does
/// (`shape` marks the piece, `Geo::Carried::turn`): the tool turns at an even rate about one axis, which per component
/// of the rotation vector it would not.
fn arc_on(from: &[f64], to: &[f64], centre: &[f64], clockwise: bool, plane: Option<[f64; 3]>) -> Option<Geo> {
    let arc = arc3(&from[..3], &to[..3], centre, clockwise, plane)?;
    if from.len() == 3 {
        return Some(arc);
    }
    let by: Vec<f64> = to[3..].iter().zip(&from[3..]).map(|(t, f)| t - f).collect();
    let length = (arc.length().powi(2) + by.iter().map(|b| b * b).sum::<f64>()).sqrt();
    Some(Geo::Carried { arc: Box::new(arc), from: from[3..].to_vec(), by, length, turn: None })
}

/// A planned pose with what rounding has put outside an axis's range back on its end. A path that ends on the
/// end of a stroke, or runs along it, comes out of the sines and sums a few 1e-17 m beyond it, and would be
/// refused as leaving the travel range.
fn within(axes: &[AxisInfo], mut pose: Vec<f64>) -> Vec<f64> {
    for (p, axis) in pose.iter_mut().zip(axes) {
        let inside = p.clamp(axis.min, axis.max);
        if (*p - inside).abs() < 1e-9 {
            *p = inside;
        }
    }
    pose
}

/// A corner: the direction turns by more than 1 mrad from one piece to the next. The path stops there, unless
/// `round_corners` has rounded it.
fn corner(a: &Geo, b: &Geo) -> bool {
    distance(&a.at(a.length())[1], &b.at(0.0)[1]) > 1e-3
}

/// The distance from the point `p` to the straight piece from `a` to `b`.
fn to_segment(p: &[f64], a: &[f64], b: &[f64]) -> f64 {
    let ab: Vec<f64> = b.iter().zip(a).map(|(b, a)| b - a).collect();
    let ap: Vec<f64> = p.iter().zip(a).map(|(p, a)| p - a).collect();
    let along = (dot(&ap, &ab) / dot(&ab, &ab)).clamp(0.0, 1.0);
    ap.iter().zip(&ab).map(|(p, d)| (p - along * d).powi(2)).sum::<f64>().sqrt()
}

/// The curve that rounds a corner between two lines (`round_corners`): from the point `d` before the corner `at` on the
/// line coming in (direction `ta`) to the point `d` after it on the line going out (`tb`), a polynomial in u from 0 to
/// 2 d that leaves and arrives in the lines' directions at a speed by u of 1, with no curvature at either end:
///
/// ```text
/// p(u) = at - d ta + ta u + (tb - ta) (u^3 / (4 d^2) - u^4 / (16 d^3))
/// ```
///
/// (the quintic through both ends with those first and zero second derivatives, whose fifth power drops out). So the
/// path keeps its direction and its curvature (zero) at both ends: no step in the axes' accelerations. Its middle, u = d,
/// is 3 d / 16 (tb - ta) from the corner, which is 3 d sin(theta) / 16 off each line for the turn theta, and there it
/// moves at (ta + tb) / 2 by u and turns at 3 (tb - ta) / (4 d), at right angles: a curvature of
/// 3 |tb - ta| / (d |ta + tb|^2), for a right angle 3 sqrt(2) / (2 d), a radius of sqrt(2) d / 3.
/// `None` where it nearly stops (`span`): a turn of nearly half a circle.
fn corner_curve(at: &[f64], ta: &[f64], tb: &[f64], d: f64) -> Option<Geo> {
    let (dims, change) = (at.len(), wide(&tb.iter().zip(ta).map(|(b, a)| b - a).collect::<Vec<_>>())?);
    let (ta, start) = (wide(ta)?, wide(&at.iter().zip(ta).map(|(p, t)| p - d * t).collect::<Vec<_>>())?);
    let zero = [0.0; WIDEST];
    let c = [start, ta, zero, change.map(|x| x / (4.0 * d * d)), change.map(|x| -x / (16.0 * d * d * d)), zero];
    span(c, 2.0 * d, dims)
}

/// The curve that rounds a corner next to an arc or a spline (`round_corners`): the quintic in u from 0 to `h` that leaves
/// `p0` in the unit direction `t0` with the curvature vector `k0` and arrives at `p1` in `t1` with `k1`, at a speed by u of
/// 1 at both ends (quintic Hermite interpolation, in tau = u / h with the derivatives h t and h^2 k):
///
/// ```text
/// p = p0 + h t0 tau + h^2 k0 / 2 tau^2
///   + (10 (p1 - p0) - h (6 t0 + 4 t1) - h^2 (3 k0 - k1) / 2) tau^3
///   + (15 (p0 - p1) + h (8 t0 + 7 t1) + h^2 (3 k0 / 2 - k1)) tau^4
///   + (6 (p1 - p0) - 3 h (t0 + t1) - h^2 (k0 - k1) / 2) tau^5
/// ```
///
/// So the path keeps its place, direction and curvature at both ends (G2). Between two lines (k = 0, h = 2 d, p0 and p1
/// `d` either side of the corner) it is `corner_curve`'s curve. `None` where it nearly stops (`span`).
fn hermite_curve(start: [&[f64]; 3], end: [&[f64]; 3], h: f64) -> Option<Geo> {
    let dims = start[0].len();
    let ([p0, t0, k0], [p1, t1, k1]) = (start.map(wide), end.map(wide));
    let (p0, t0, k0, p1, t1, k1) = (p0?, t0?, k0?, p1?, t1?, k1?);
    let tau: [Wide; 6] = [
        p0,
        std::array::from_fn(|i| h * t0[i]),
        std::array::from_fn(|i| h * h * k0[i] / 2.0),
        std::array::from_fn(|i| {
            10.0 * (p1[i] - p0[i]) - h * (6.0 * t0[i] + 4.0 * t1[i]) - h * h * (3.0 * k0[i] - k1[i]) / 2.0
        }),
        std::array::from_fn(|i| {
            15.0 * (p0[i] - p1[i]) + h * (8.0 * t0[i] + 7.0 * t1[i]) + h * h * (1.5 * k0[i] - k1[i])
        }),
        std::array::from_fn(|i| 6.0 * (p1[i] - p0[i]) - 3.0 * h * (t0[i] + t1[i]) - h * h * (k0[i] - k1[i]) / 2.0),
    ];
    let c: Poly = std::array::from_fn(|m| tau[m].map(|x| x / h.powi(m as i32)));
    span(c, h, dims)
}

/// The piece with `from` cut off its start and `to` off its end (both along it), for a corner rounded beside it. Lines,
/// arcs and spline spans; `None` for the others, and where nothing is left.
fn trimmed(geo: &Geo, from: f64, to: f64) -> Option<Geo> {
    let length = geo.length() - from - to;
    if length <= 1e-12 {
        return None;
    }
    Some(match geo {
        Geo::Line { from: start, dir, .. } => {
            Geo::Line { from: start.iter().zip(dir).map(|(p, d)| p + from * d).collect(), dir: dir.clone(), length }
        }
        Geo::Arc { centre, radius, from_angle, turn, .. } => Geo::Arc {
            centre: *centre,
            radius: *radius,
            from_angle: from_angle + turn * from / radius,
            turn: *turn,
            length,
        },
        Geo::Arc3 { centre, u, w, radius, .. } => {
            let (sin, cos) = (from / radius).sin_cos();
            Geo::Arc3 {
                centre: *centre,
                u: std::array::from_fn(|i| cos * u[i] + sin * w[i]),
                w: std::array::from_fn(|i| -sin * u[i] + cos * w[i]),
                radius: *radius,
                length,
            }
        }
        Geo::Carried { arc, from: start, by, length: whole, turn } => {
            let share = arc.length() / whole;
            let arc = trimmed(arc, from * share, to * share)?;
            // The orientation's slerp between the new ends is the same slerp, cut.
            let (new_from, new_by) = if turn.is_some() {
                let (a, b) = (
                    carried_tail(start, by, *whole, *turn, from),
                    carried_tail(start, by, *whole, *turn, from + length),
                );
                let by = b.iter().zip(&a).map(|(b, a)| b - a).collect();
                (a, by)
            } else {
                (
                    start.iter().zip(by).map(|(f, b)| f + b * from / whole).collect(),
                    by.iter().map(|b| b * length / whole).collect(),
                )
            };
            Geo::Carried { arc: Box::new(arc), from: new_from, by: new_by, length, turn: *turn }
        }
        Geo::Spline { c, h, travelled, dims, .. } => {
            let (u0, u1) = (spline_u(c, *h, travelled, from), spline_u(c, *h, travelled, geo.length() - to));
            span(poly_shift(c, u0), u1 - u0, *dims)?
        }
        Geo::Slerp { .. } | Geo::Clothoid { .. } => return None,
    })
}

/// How far the points of `curve` are from the path it replaces, at most: the last `back` of `a` and the first `ahead` of
/// `b`, each looked at at 65 places (as two broken lines, which lie within (d / 64)^2 / (8 r) of an arc of radius r).
fn off_corner(curve: &Geo, a: &Geo, back: f64, b: &Geo, ahead: f64) -> f64 {
    let la = a.length();
    let line: Vec<Vec<f64>> = (0..=64)
        .map(|k| a.at(la - back + back * k as f64 / 64.0)[0].clone())
        .chain((1..=64).map(|k| b.at(ahead * k as f64 / 64.0)[0].clone()))
        .collect();
    let off = |u: f64| {
        let p = &curve.at(curve.length() * u)[0];
        line.windows(2).map(|w| to_segment(p, &w[0], &w[1])).fold(f64::INFINITY, f64::min)
    };
    let (best, _) = (0..=64).map(|k| (k, off(k as f64 / 64.0))).fold((0, 0.0), |m, c| if c.1 > m.1 { c } else { m });
    // The peak can lie between samples (the cusp next to an arc): golden-section it between the neighbours of the best.
    let (mut lo, mut hi) = ((best as f64 - 1.0).max(0.0) / 64.0, (best as f64 + 1.0).min(64.0) / 64.0);
    let phi = 0.5 * (5f64.sqrt() - 1.0);
    let mut peak = off(best as f64 / 64.0);
    for _ in 0..30 {
        let (x1, x2) = (hi - phi * (hi - lo), lo + phi * (hi - lo));
        let (f1, f2) = (off(x1), off(x2));
        peak = peak.max(f1).max(f2);
        if f1 < f2 { lo = x1 } else { hi = x2 }
    }
    peak
}

/// The curve that rounds the corner between `a` and `b`, either of them an arc or a spline (`hermite_curve`), from `d`
/// before the corner on `a` to `d` after it on `b`, with `d` as large as keeps it within `tolerance` of them, at most
/// `most`; with d and its deviation. The deviation grows about as d (3 d sin(theta) / 16 for the turn theta where the
/// curvature is small against 1 / d, as between lines), so d is scaled by the tolerance over the deviation until the
/// deviation is within 2 % below the tolerance, at most 30 times.
fn round_corner(a: &Geo, b: &Geo, tolerance: f64, most: f64) -> Option<(f64, Geo, f64)> {
    let curve_at = |d: f64| {
        let ([p0, t0, k0], [p1, t1, k1]) = (a.at(a.length() - d), b.at(d));
        let curve = hermite_curve([&p0, &t0, &k0], [&p1, &t1, &k1], 2.0 * d)?;
        let off = off_corner(&curve, a, d, b, d);
        Some((d, curve, off))
    };
    let mut best: Option<(f64, Geo, f64)> = None;
    let mut d = most;
    for _ in 0..30 {
        let Some(found) = curve_at(d) else {
            d *= 0.5;
            continue;
        };
        let off = found.2;
        if off <= tolerance {
            let done = off >= 0.98 * tolerance || d >= most;
            if best.as_ref().is_none_or(|b| found.0 > b.0) {
                best = Some(found);
            }
            if done {
                break;
            }
        }
        d = (d * 0.99 * tolerance / off.max(1e-300)).min(most);
    }
    best
}

/// Rounds each corner (`corner`) by a curve as far from the corner as `tolerance` allows, as a CNC rounds a corner within
/// a tolerance (Siemens' G642) or a robot passes a point in a zone: the path no longer stops there. Between two lines the
/// curve is `corner_curve`'s: it starts and ends `d` from the corner on the lines, d such that the curve is nowhere
/// further from the two lines than the tolerance (for a right angle d = 16 tolerance / 3); the deviation is measured on
/// the curve at 65 places against the two pieces of line it replaces, and it scales with d. Where an arc or a spline
/// meets the corner the curve is `hermite_curve`'s, from `d` back along the piece before to `d` on along the one after,
/// with their directions and curvatures there (G2), d found by `round_corner`. Either way d is no more than half of either
/// piece, so that two rounded corners never overlap. A turn of nearly half a circle (where the curve would nearly stop,
/// `span`) and a corner on more than `WIDEST` axes stay corners.
fn round_corners(geo: Vec<Geo>, tolerance: f64) -> (Vec<Geo>, f64) {
    let n = geo.len();
    if tolerance <= 0.0 || n < 2 {
        return (geo, 0.0);
    }
    // Per piece how much of it its corners take at its start and its end, and the curve at each junction.
    let (mut cut, mut curves, mut off) = (vec![[0.0f64; 2]; n], vec![None; n + 1], 0f64);
    let roundable = |g: &Geo| !matches!(g, Geo::Slerp { .. } | Geo::Clothoid { .. });
    for j in 1..n {
        if !corner(&geo[j - 1], &geo[j]) || !roundable(&geo[j - 1]) || !roundable(&geo[j]) {
            continue;
        }
        let most = 0.5 * geo[j - 1].length().min(geo[j].length());
        let (d, curve, by) = match (&geo[j - 1], &geo[j]) {
            (Geo::Line { dir: ta, .. }, Geo::Line { from: at, dir: tb, .. }) => {
                // The deviation for d = 1, against the corner's two lines as far as the curve reaches.
                let Some(unit) = corner_curve(at, ta, tb, 1.0) else { continue };
                let (before, after): (Vec<f64>, Vec<f64>) =
                    (at.iter().zip(ta).map(|(p, t)| p - t).collect(), at.iter().zip(tb).map(|(p, t)| p + t).collect());
                let per_d = (0..=64)
                    .map(|k| {
                        let p = &unit.at(unit.length() * k as f64 / 64.0)[0];
                        to_segment(p, &before, at).min(to_segment(p, at, &after))
                    })
                    .fold(0.0, f64::max);
                let d = (tolerance / per_d).min(most);
                let Some(curve) = corner_curve(at, ta, tb, d) else { continue };
                (d, curve, per_d * d)
            }
            (a, b) => {
                let Some(found) = round_corner(a, b, tolerance, most) else { continue };
                found
            }
        };
        (cut[j - 1][1], cut[j][0], curves[j]) = (d, d, Some(curve));
        off = off.max(by);
    }
    let mut out = Vec::new();
    for (i, piece) in geo.into_iter().enumerate() {
        out.extend(curves[i].take());
        if cut[i] == [0.0; 2] {
            out.push(piece);
        } else {
            // Two corners that each take half of a piece leave nothing of it.
            out.extend(trimmed(&piece, cut[i][0], cut[i][1]));
        }
    }
    (out, off)
}

// ---------------------------------------------------------------------------------------------
// Transition curves.

/// What a transition curve joins: a straight line through a point, or a circle with its curvature.
#[derive(Clone, Copy)]
enum Side {
    Line { point: [f64; 2], dir: [f64; 2] },
    Circle { centre: [f64; 2], curvature: f64 },
}

/// The transition curve from `a` to `b`, which are apart by `gap` where they are nearest: a line and a
/// circle that the line misses by the gap, a circle inside a wider one, or two circles side by side that
/// turn opposite ways. A curve whose curvature goes evenly from that of `a` to that of `b` joins two such
/// with no step in position, direction or curvature for exactly one length, found here by halving.
fn transition(a: Side, b: Side, gap: f64) -> Option<Geo> {
    // The curve laid from the origin along +x: the centre of the circle that fits it at its end.
    let centre_at_end = |k0: f64, k1: f64, length: f64| {
        let [end, dir, _] = Geo::Clothoid { from: [0.0, 0.0], heading: 0.0, k0, k1, length, plane: None }.at(length);
        [end[0] - dir[1] / k1, end[1] + dir[0] / k1]
    };
    // To first order the gap is the change of curvature times length squared / 24.
    let longest = |change: f64| 2.0 * (24.0 * gap / change.abs()).sqrt();
    match (a, b) {
        (Side::Line { point, dir }, Side::Circle { centre, curvature: k }) => {
            let to_centre = [centre[0] - point[0], centre[1] - point[1]];
            // The centre is this far beside the line; the curve's own circle has to end up as far beside +x.
            let beside = (dir[0] * to_centre[1] - dir[1] * to_centre[0]).abs();
            let length =
                largest(0.0, longest(k), |length| length == 0.0 || centre_at_end(0.0, k, length)[1].abs() <= beside);
            let along = dir[0] * to_centre[0] + dir[1] * to_centre[1] - centre_at_end(0.0, k, length)[0];
            let from = [point[0] + along * dir[0], point[1] + along * dir[1]];
            (length > 0.0 && length < longest(k)).then(|| Geo::Clothoid {
                from,
                heading: dir[1].atan2(dir[0]),
                k0: 0.0,
                k1: k,
                length,
                plane: None,
            })
        }
        // The same curve run backwards: every direction and every turn is the other way round.
        (Side::Circle { centre, curvature }, Side::Line { point, dir }) => {
            let back = transition(
                Side::Line { point, dir: [-dir[0], -dir[1]] },
                Side::Circle { centre, curvature: -curvature },
                gap,
            )?;
            let [end, dir, _] = back.at(back.length());
            Some(Geo::Clothoid {
                from: [end[0], end[1]],
                heading: (-dir[1]).atan2(-dir[0]),
                k0: curvature,
                k1: 0.0,
                length: back.length(),
                plane: None,
            })
        }
        (Side::Circle { centre: ca, curvature: k0 }, Side::Circle { centre: cb, curvature: k1 }) => {
            // The two circles of the curve start out touching and move apart (or into each other) as it
            // gets longer; it fits when their centres are as far apart as the real ones.
            let apart = |length: f64| {
                if length == 0.0 {
                    (1.0 / k1 - 1.0 / k0).abs()
                } else {
                    distance(&centre_at_end(k0, k1, length), &[0.0, 1.0 / k0])
                }
            };
            let moved = (distance(&ca, &cb) - apart(0.0)).abs();
            let length = largest(0.0, longest(k1 - k0), |length| (apart(length) - apart(0.0)).abs() <= moved);
            // Turned so that the line between the curve's centres lies on the line between the real ones.
            let end = centre_at_end(k0, k1, length);
            let heading = (cb[1] - ca[1]).atan2(cb[0] - ca[0]) - (end[1] - 1.0 / k0).atan2(end[0]);
            let from = [ca[0] + heading.sin() / k0, ca[1] - heading.cos() / k0];
            (length > 0.0 && length < longest(k1 - k0)).then_some(Geo::Clothoid {
                from,
                heading,
                k0,
                k1,
                length,
                plane: None,
            })
        }
        _ => None,
    }
}

/// Puts transition curves where a line and an arc, or two arcs, meet in the same direction. There the
/// curvature steps, and with it the acceleration towards the centre, which is why `junction_speed` lets the
/// path pass such a place only at a crawl. A transition curve changes the curvature evenly over its length
/// L instead, so at the speed v the acceleration towards the centre changes at the rate v^3 dk / L (dk: the
/// step of the curvature, 1 / r for a line into an arc of radius r).
///
/// Such a curve does not fit between a line and a circle that touch: it needs the circle moved in by
///
/// ```text
/// e = L^2 / (24 r)        (first term; the code solves the exact length)
/// ```
///
/// So every blended arc keeps its centre and gets a radius smaller by its e, and the transition curves
/// replace about L / 2 of the pieces on either side of each junction. The planned path is then nowhere
/// further from the given one than the largest e, which is what is reported. Each arc gets its own L: the
/// length the faster of its junctions needs to be passed at the speed of its slower piece with 0.4 of the jerk
/// limit, L = v^3 dk / (0.4 j), but no longer than the tolerance allows on it, L = sqrt(24 e_max r). The speed v
/// is that of the plan: the axis limits for `plan`, the motors for `plan_time_optimal`. Where L is shorter than
/// needed, `limits` lowers the speed on the curve. A junction of a line and an arc so gets the curve its own speed
/// asks for, not the one the fastest junction of the path asks for.
///
/// With an arc moved in by e = L^2 / (24 r), a line beside it is apart from it by e and the curve there comes out
/// L long. Two arcs turning opposite ways are apart by the sum of their e, which fits whatever their L. Two arcs
/// turning the same way are apart by the difference of their e, which is positive for one L only: arcs that hand
/// over to one another turning the same way share one L (the longest any of them needs, the shortest any allows).
/// An arc whose one end has to stay where it is given (at a corner, at an end of the path, or where a
/// spline joins it, see `ease`) and whose other end meets a line or an arc in its direction is moved another way:
/// its circle shrinks by s and moves towards the fixed end by s, so that it still passes through that end in the
/// same direction, and is then inside its old circle by s (1 - cos phi) at its other end, phi being the angle the arc
/// turns through. That gap is made e, so s = e / (1 - cos phi), for arcs whose radius stays above half of what it
/// was; next to an arc the gap is taken as e as well, and `transition` fits the curve to where the circles really
/// are. Halfway round, phi = pi, the new circle is 2 s inside the old one; so an arc that turns more than half a
/// circle gets s no larger than half the tolerance, e = (tolerance / 2) (1 - cos phi) at its free end and a shorter
/// L. The exact distance of the two circles on the arc is reported. A whole turn has no free end to move and stays
/// as it is. An arc with both ends fixed meets nothing in its direction and needs no curve. Where a curve would not
/// fit (a wider arc moved in beside a tighter one that was not) both arcs stay as given. Two arcs of the same
/// curvature (to 1e-9 relative: one circle) get no curve between them. Pieces too short for their curves halve
/// every L of the path, up to eight times; then the path stays as given. So does a blend in which a curve would
/// take more of an arc than it can reach, or whose length differs from the given one's by more than the curves'
/// lengths and the moved arcs' shrink times their angles (a whole turn gained or lost).
fn blend(geo: Vec<Geo>, speed: &[f64], axes: &[AxisInfo], tolerance: f64) -> (Vec<Geo>, f64) {
    let n = geo.len();
    let k: Vec<f64> =
        geo.iter().map(|g| if let Geo::Arc { radius, turn, .. } = g { turn / radius } else { 0.0 }).collect();
    // Junction j is where piece j - 1 hands over to piece j; it gets a curve where both are lines or arcs that
    // meet in the same direction.
    let spline = |i: usize| matches!(geo[i], Geo::Spline { .. });
    let tangent: Vec<bool> =
        (0..=n).map(|j| j > 0 && j < n && !corner(&geo[j - 1], &geo[j]) && !spline(j - 1) && !spline(j)).collect();
    let free: Vec<bool> = (0..n).map(|i| k[i] != 0.0 && tangent[i] && tangent[i + 1]).collect();
    // The angle an arc turns through.
    let sweep = |i: usize| geo[i].length() * k[i].abs();
    // An arc fixed at one end: Some(true) at its start, Some(false) at its end. Not a whole turn, whose far end is
    // its fixed one (1 - cos phi = 0).
    let fixed: Vec<Option<bool>> = (0..n)
        .map(|i| match (k[i] != 0.0 && 1.0 - sweep(i).cos() > 1e-9, tangent[i], tangent[i + 1]) {
            (true, true, false) => Some(false),
            (true, false, true) => Some(true),
            _ => None,
        })
        .collect();
    let blended = |i: usize| free[i] || fixed[i].is_some();
    if !(0..n).any(blended) {
        return (geo, 0.0);
    }
    let jerk = axes.iter().map(|a| a.max_jerk).fold(f64::INFINITY, f64::min);
    let needed = |j: usize| speed[j - 1].min(speed[j]).powi(3) * (k[j] - k[j - 1]).abs() / (0.4 * jerk);
    // Per arc: the longest L its junctions need, and the longest the tolerance allows on it (for an arc fixed at one
    // end that turns more than half a circle, s = e / (1 - cos phi) up to half the tolerance).
    let mut want: Vec<[f64; 2]> = (0..n)
        .map(|i| {
            if !blended(i) {
                return [0.0; 2];
            }
            let room = if fixed[i].is_some() && sweep(i) > std::f64::consts::PI {
                0.5 * tolerance * (1.0 - sweep(i).cos())
            } else {
                tolerance
            };
            [
                [i, i + 1].into_iter().filter(|&j| tangent[j]).map(needed).fold(0.0, f64::max),
                (24.0 * room / k[i].abs()).sqrt(),
            ]
        })
        .collect();
    // Arcs that hand over to one another turning the same way share one L, along the whole chain of them.
    for _ in 0..n {
        for j in (1..n).filter(|&j| tangent[j] && k[j] * k[j - 1] > 0.0 && blended(j) && blended(j - 1)) {
            let shared = [want[j][0].max(want[j - 1][0]), want[j][1].min(want[j - 1][1])];
            (want[j - 1], want[j]) = (shared, shared);
        }
    }
    let mut length: Vec<f64> = want.iter().map(|[need, most]| need.min(*most)).collect();
    for _ in 0..8 {
        if let Some(blended) = blend_with(&geo, &k, &free, &fixed, &tangent, &length) {
            return blended;
        }
        length.iter_mut().for_each(|l| *l /= 2.0);
    }
    (geo, 0.0)
}

/// `blend` for one length of the transition curves per arc; `None` if a piece is too short for its curves.
fn blend_with(
    geo: &[Geo],
    k: &[f64],
    free: &[bool],
    fixed: &[Option<bool>],
    tangent: &[bool],
    length: &[f64],
) -> Option<(Vec<Geo>, f64)> {
    let n = geo.len();
    // The gap each arc leaves to a line beside it: moved in by it, or (fixed at one end) shrunk and moved.
    let mut inset: Vec<f64> = (0..n)
        .map(|i| if free[i] || fixed[i].is_some() { k[i].abs() * length[i] * length[i] / 24.0 } else { 0.0 })
        .collect();
    // The circle each arc is laid on: centre and radius. A fixed arc's circle moves towards its fixed end.
    let circle = |inset: &[f64], i: usize| match &geo[i] {
        Geo::Arc { centre, radius, from_angle, turn, length } => Some(match fixed[i] {
            None => (*centre, radius - inset[i]),
            Some(at_start) => {
                let sweep = length / radius;
                let shrink = inset[i] / (1.0 - sweep.cos());
                let (sin, cos) = if at_start { from_angle.sin_cos() } else { (from_angle + turn * sweep).sin_cos() };
                ([centre[0] + shrink * cos, centre[1] + shrink * sin], radius - shrink)
            }
        }),
        _ => None,
    };
    for i in 0..n {
        if let (Some(_), Some((_, moved)), Geo::Arc { radius, .. }) = (fixed[i], circle(&inset, i), &geo[i])
            && moved < 0.5 * radius
        {
            inset[i] = 0.0;
        }
    }
    // Curvatures this close are one (two arcs on one circle come out with radii apart by rounding), and pieces this
    // close touch: a curve between them would be built from rounding, and may take any angle of the arcs.
    let same = |j: usize| (k[j] - k[j - 1]).abs() <= 1e-9 * k[j].abs().max(k[j - 1].abs());
    // How far apart the two pieces of junction j are once the arcs are moved in.
    let gap = |inset: &[f64], j: usize| {
        let (tighter, wider) = if k[j].abs() > k[j - 1].abs() { (j, j - 1) } else { (j - 1, j) };
        let gap = if k[j] * k[j - 1] < 0.0 { inset[j] + inset[j - 1] } else { inset[tighter] - inset[wider] };
        if gap.abs() < 1e-12 { 0.0 } else { gap }
    };
    let fits = |inset: &[f64], j: usize| gap(inset, j) >= 0.0 && (gap(inset, j) == 0.0 || !same(j));
    while let Some(j) = (1..n).find(|&j| tangent[j] && !fits(&inset, j)) {
        (inset[j - 1], inset[j]) = (0.0, 0.0);
    }
    let side = |i: usize| match &geo[i] {
        Geo::Arc { turn, .. } => {
            circle(&inset, i).map(|(centre, radius)| Side::Circle { centre, curvature: turn / radius })
        }
        Geo::Line { from, dir, .. } => Some(Side::Line { point: [from[0], from[1]], dir: [dir[0], dir[1]] }),
        Geo::Clothoid { .. } | Geo::Spline { .. } | Geo::Arc3 { .. } | Geo::Slerp { .. } | Geo::Carried { .. } => None,
    };
    let mut curves: Vec<Option<Geo>> = vec![None];
    for j in 1..n {
        let gap = gap(&inset, j);
        curves.push(if tangent[j] && gap > 0.0 { Some(transition(side(j - 1)?, side(j)?, gap)?) } else { None });
        // A curve that turns half a circle is no blend, and what it takes of an arc could no longer be told
        // from a whole turn more.
        if matches!(curves[j], Some(Geo::Clothoid { k0, k1, length, .. }) if 0.5 * (k0.abs() + k1.abs()) * length >= std::f64::consts::PI)
        {
            return None;
        }
    }
    curves.push(None);
    // The most a curve can take of an arc beside it: it replaces about half its length there, so less than its length
    // times its larger curvature, as an angle.
    let reach = |c: &Option<Geo>| match c {
        Some(Geo::Clothoid { k0, k1, length, .. }) => length * k0.abs().max(k1.abs()) + 1e-9,
        _ => 0.0,
    };
    let (mut out, mut off, mut cut) = (Vec::new(), 0f64, 0f64);
    for (i, piece) in geo.iter().enumerate() {
        // Where the curves before and after the piece leave of it.
        let start = curves[i].as_ref().map(|c| c.at(c.length())[0].clone());
        let end = curves[i + 1].as_ref().map(|c| c.at(0.0)[0].clone());
        let reaches = (reach(&curves[i]), reach(&curves[i + 1]));
        cut += curves[i].as_ref().map_or(0.0, Geo::length);
        out.extend(curves[i].take());
        out.push(match piece {
            Geo::Line { from, dir, length } => {
                let from = start.unwrap_or(from.clone());
                let to = end.unwrap_or_else(|| piece.at(*length)[0].clone());
                let length = from.iter().zip(&to).zip(dir).map(|((f, t), d)| (t - f) * d).sum::<f64>();
                Geo::Line { from, dir: dir.clone(), length }
            }
            // On two axes only: a slerp is a line of six.
            Geo::Slerp { .. } => piece.clone(),
            Geo::Arc { radius, from_angle, turn, length, .. } => {
                let (centre, moved) = circle(&inset, i)?;
                if moved <= 0.0 {
                    return None;
                }
                // The ends' angles seen from the new centre are those seen from the old one: a fixed end's centre
                // moves along the line to that end, and a free end is where the circle is nearest the line, in the
                // direction the old end had from the old centre.
                let angle = |p: &[f64]| (p[1] - centre[1]).atan2(p[0] - centre[0]);
                let sweep = length / radius;
                // What each curve takes of the arc, as the angle from the arc's own end to where the curve
                // meets it. (The angle between the two curves alone does not tell curves that overlap from
                // an arc: overlapping by more than the rest of the circle, they read as a short arc again,
                // and the path went round once more than the given one.)
                let taken = |by: &Option<Vec<f64>>, arc_end: f64, sign: f64| {
                    by.as_ref().map_or(0.0, |p| (sign * turn * (angle(p) - arc_end)).rem_euclid(std::f64::consts::TAU))
                };
                let (before, after) = (taken(&start, *from_angle, 1.0), taken(&end, from_angle + turn * sweep, -1.0));
                // More than a curve can take is a wrapped angle, a whole turn off: refused.
                if before > reaches.0 || after > reaches.1 {
                    return None;
                }
                let left = sweep - before - after;
                // How far the new circle is from the old one on the arc: the gap where it meets the line, and for a
                // fixed arc r - |s u + (r - s) v|, with u and v at the angle theta apart, which grows with theta up to
                // half a turn (2 s there): at its free end, or halfway round for an arc that turns further.
                let shrink = radius - moved;
                // On its smaller circle the arc is shorter by up to the shrink times its angle.
                cut += shrink.abs() * sweep;
                let swing = if fixed[i].is_some() {
                    radius
                        - (radius * radius - 2.0 * shrink * moved * (1.0 - sweep.min(std::f64::consts::PI).cos()))
                            .sqrt()
                } else {
                    0.0
                };
                off = off.max(inset[i]).max(swing);
                // Curves that overlap leave less than nothing: a length below zero, refused below.
                Geo::Arc {
                    centre,
                    radius: moved,
                    from_angle: start.as_deref().map_or(*from_angle, angle),
                    turn: *turn,
                    length: left * moved,
                }
            }
            Geo::Spline { .. } | Geo::Arc3 { .. } | Geo::Carried { .. } => piece.clone(),
            Geo::Clothoid { .. } => return None,
        });
        if out[out.len() - 1].length() <= 0.0 {
            return None;
        }
    }
    // The last check: the blended path is as long as the given one but for what the curves and the moved arcs may
    // change. A whole turn gained or lost (2 pi r) is far more.
    let length = |path: &[Geo]| path.iter().map(Geo::length).sum::<f64>();
    if (length(&out) - length(geo)).abs() > cut + 1e-9 {
        return None;
    }
    Some((out, off))
}

/// A plane: a point on it, two directions in it at right angles, and its normal.
type Plane = [[f64; 3]; 4];

/// `blend` on three axes. A line that meets an arc in its direction lies in the arc's plane, and so does a line or an
/// arc that meets that line in its direction and lies in the plane (to 1 nm). Such a run of pieces is blended in its
/// plane, on the coordinates along the first arc's start and its direction there (`blend` as on two axes, with the
/// speeds of the pieces in space), and laid back into space: lines and arcs as such, the curves with their plane.
/// The deviation is the one in the plane, as the plane's coordinates keep distances. A line between two arcs in
/// different planes lies in both; it is cut in half, and each half goes with its arc.
///
/// Where pieces do not share a plane, the junction is rounded in space, not here: a turn of more than 1 mrad between
/// two pieces (also between two arcs in different planes) is a corner, which `round_corners` rounds before this runs
/// (`Tolerance::corner`) by the G2 quintic of `hermite_curve`. The two tangents span a plane and the curve starts and
/// ends on it; where the arcs' curvature vectors leave it the curve takes their out-of-plane part (a torsion) so
/// that curvature stays continuous, and its distance to the given pieces is added to the reported deviation as for any
/// corner. Two tangents that are parallel (a turn below 1 mrad) need no rounding: the piece off the run's plane
/// (more than 1 nm) ends the run and the path passes the junction at the speed `junction_speed` allows, a step of
/// curvature only. A helix or any piece with torsion keeps its own geometry.
fn blend3(geo: Vec<Geo>, speed: &[f64], axes: &[AxisInfo], tolerance: f64) -> (Vec<Geo>, f64) {
    let plane_of =
        |g: &Geo| if let Geo::Arc3 { centre, u, w, .. } = g { Some([*centre, *u, *w, cross3(*u, *w)]) } else { None };
    let near =
        |p: &[f64], [o, _, _, normal]: &Plane| dot3([p[0] - o[0], p[1] - o[1], p[2] - o[2]], *normal).abs() < 1e-9;
    let lies_in = |g: &Geo, plane: &Plane| match g {
        Geo::Line { .. } => near(&g.at(0.0)[0], plane) && near(&g.at(g.length())[0], plane),
        Geo::Arc3 { centre, u, w, .. } => near(centre, plane) && norm3(cross3(cross3(*u, *w), plane[3])) < 1e-9,
        _ => false,
    };
    let (mut out, mut off) = (Vec::new(), 0f64);
    // The run being gathered, with the speeds of its pieces, and its plane once an arc has set it.
    let (mut run, mut plane): (Vec<(Geo, f64)>, Option<Plane>) = (Vec::new(), None);
    let mut flush = |run: Vec<(Geo, f64)>, plane: Option<Plane>| {
        let (blended, moved) = blend_in_plane(run, plane, axes, tolerance);
        out.extend(blended);
        off = off.max(moved);
    };
    for (g, v) in geo.into_iter().zip(speed.iter().copied()) {
        let joins = run.last().is_some_and(|(last, _)| {
            matches!(last, Geo::Line { .. } | Geo::Arc3 { .. })
                && matches!(g, Geo::Line { .. } | Geo::Arc3 { .. })
                && !corner(last, &g)
        });
        let own = plane_of(&g);
        match (joins, plane, own) {
            (true, Some(p), _) if lies_in(&g, &p) => run.push((g, v)),
            // An arc in another plane: a line before it that lies in both is shared out between the two runs.
            (true, Some(_), Some(q)) => {
                let shared = match run.last() {
                    Some((line @ Geo::Line { from, dir, length }, _)) if lies_in(line, &q) => {
                        let middle: Vec<f64> = from.iter().zip(dir).map(|(f, d)| f + 0.5 * length * d).collect();
                        Some((
                            Geo::Line { from: from.clone(), dir: dir.clone(), length: 0.5 * length },
                            Geo::Line { from: middle, dir: dir.clone(), length: 0.5 * length },
                        ))
                    }
                    _ => None,
                };
                let mut next = Vec::new();
                if let Some((first, second)) = shared {
                    let (_, speed) = run.pop().unwrap();
                    run.push((first, speed));
                    next.push((second, speed));
                }
                flush(std::mem::replace(&mut run, next), plane);
                (run, plane) = ([run, vec![(g, v)]].concat(), own);
            }
            // The first arc of a run of lines sets its plane; lines before it that do not lie in it stay as given.
            (true, None, Some(q)) => {
                let keep = run.len() - run.iter().rev().take_while(|(line, _)| lies_in(line, &q)).count();
                let rest = run.split_off(keep);
                flush(std::mem::replace(&mut run, rest), None);
                run.push((g, v));
                plane = own;
            }
            (true, None, None) => run.push((g, v)),
            _ => {
                flush(std::mem::replace(&mut run, vec![(g, v)]), plane);
                plane = own;
            }
        }
    }
    flush(run, plane);
    (out, off)
}

/// A run of lines and arcs in one plane (`blend3`) blended there and laid back into space.
fn blend_in_plane(run: Vec<(Geo, f64)>, plane: Option<Plane>, axes: &[AxisInfo], tolerance: f64) -> (Vec<Geo>, f64) {
    let Some([o, e1, e2, normal]) = plane.filter(|_| run.len() > 1) else {
        return (run.into_iter().map(|(g, _)| g).collect(), 0.0);
    };
    let along = |d: &[f64]| vec![dot3([d[0], d[1], d[2]], e1), dot3([d[0], d[1], d[2]], e2)];
    let flat = |p: &[f64]| along(&[p[0] - o[0], p[1] - o[1], p[2] - o[2]]);
    let (pieces, speeds): (Vec<Geo>, Vec<f64>) = run
        .into_iter()
        .map(|(g, v)| {
            let g = match g {
                Geo::Line { from, dir, length } => Geo::Line { from: flat(&from), dir: along(&dir), length },
                Geo::Arc3 { centre, u, w, radius, length } => {
                    let c = flat(&centre);
                    Geo::Arc {
                        centre: [c[0], c[1]],
                        radius,
                        from_angle: dot3(u, e2).atan2(dot3(u, e1)),
                        turn: dot3(cross3(u, w), normal).signum(),
                        length,
                    }
                }
                other => other,
            };
            (g, v)
        })
        .unzip();
    let (blended, moved) = blend(pieces, &speeds, axes, tolerance);
    let up = |v: &[f64], point: f64| [0, 1, 2].map(|i| point * o[i] + v[0] * e1[i] + v[1] * e2[i]);
    let lifted = blended
        .into_iter()
        .map(|g| match g {
            Geo::Line { from, dir, length } => {
                Geo::Line { from: up(&from, 1.0).to_vec(), dir: up(&dir, 0.0).to_vec(), length }
            }
            Geo::Arc { centre, radius, from_angle, turn, length } => {
                let (sin, cos) = from_angle.sin_cos();
                Geo::Arc3 {
                    centre: up(&centre, 1.0),
                    u: up(&[cos, sin], 0.0),
                    w: up(&[-turn * sin, turn * cos], 0.0),
                    radius,
                    length,
                }
            }
            Geo::Clothoid { from, heading, k0, k1, length, .. } => {
                Geo::Clothoid { from, heading, k0, k1, length, plane: Some([o, e1, e2]) }
            }
            other => other,
        })
        .collect();
    (lifted, moved)
}

/// How far the easing of a spline's end (`ease`) moves it at most, per change of curvature and square of the
/// length eased: the largest value of w^2 (1 - w)^3 / 2 for w from 0 to 1, at w = 0.4.
const EASE_PEAK: f64 = 0.01728;
/// The change of curvature per distance at the eased end is this many times the change of curvature over the
/// length eased: the third derivative of w^2 (1 - w)^3 / 2 at w = 0 is -9, and nowhere else is it larger.
const EASE_RATE: f64 = 9.0;

/// Eases a spline into the line or arc it meets: where the curvature steps at such a junction, the spline's end
/// is bent so that its curvature there is that of its neighbour, and the junction is passed at speed instead of
/// at the crawl `junction_speed` allows for the step.
///
/// The spline leaves the junction in the neighbour's direction at a speed by u of 1 (`spline`), so the step of its
/// second derivative by u across the direction is the step of the curvature, dk. Over the length l of the span
/// next to the junction (u from 0 to l, counted from the junction) the polynomial gets
///
/// ```text
/// delta(u) = D l^2 w^2 (1 - w)^3 / 2,   w = u / l
/// ```
///
/// added, D the change of the second derivative that makes the curvature that of the neighbour (across the
/// direction, of size dk). It has no position, direction or second derivative at w = 1, and none but D at w = 0:
/// the junction keeps its place and direction, the rest of the spline stays as it was, and the eased piece is a
/// polynomial of the fifth degree. It moves the spline by at most `EASE_PEAK` dk l^2 (at w = 0.4), which the
/// tolerance bounds:
///
/// ```text
/// l = sqrt(e / (0.01728 dk))
/// ```
///
/// but no longer than half the span, so that a via point never moves, and no longer than needed: at the
/// junction the curvature changes by `EASE_RATE` dk / l per distance, so the speed v of the slower of the two
/// pieces asks for l = 9 dk v^3 / (0.4 j) (with the margin of `SPLINE_MARGIN`). Each junction gets its own l.
/// Only junctions where the direction does not turn (no corner) are eased. The spline's shape between its via
/// points away from the junctions, and the via points themselves, stay as they are.
fn ease(mut geo: Vec<Geo>, axes: &[AxisInfo], tolerance: f64, speed: &dyn Fn(&Geo) -> f64) -> (Vec<Geo>, f64) {
    let jerk = axes.iter().map(|a| a.max_jerk).fold(f64::INFINITY, f64::min);
    let mut moved = 0f64;
    let mut j = 1;
    while j < geo.len() {
        let spline = |g: &Geo| matches!(g, Geo::Spline { .. });
        let (into, out_of) = (spline(&geo[j]) && !spline(&geo[j - 1]), spline(&geo[j - 1]) && !spline(&geo[j]));
        if (into || out_of) && !corner(&geo[j - 1], &geo[j]) {
            let (at, other) = if into { (j, j - 1) } else { (j - 1, j) };
            let Geo::Spline { c, h, dims, .. } = &geo[at] else { unreachable!() };
            let (c, h, dims) = (**c, *h, *dims);
            // The neighbour's curvature where it meets the spline, and the spline's own there.
            let target = &geo[other].at(if into { geo[other].length() } else { 0.0 })[2];
            let [d, d2, _] = poly_rates(&c, if into { 0.0 } else { h });
            let along = dot(&d, &d2);
            let change: Wide = std::array::from_fn(|i| target.get(i).copied().unwrap_or(0.0) - (d2[i] - along * d[i]));
            let dk = norm(&change);
            let v = speed(&geo[other]).min(speed(&geo[at]));
            let needed = EASE_RATE * SPLINE_MARGIN * dk * v.powi(3) / (0.4 * jerk);
            let l = (tolerance / (EASE_PEAK * dk)).sqrt().min(needed).min(0.5 * h);
            if dk > 1e-9 && l > 0.0 {
                // The eased part and the rest, each a polynomial of its own with u from 0.
                let (mut eased, rest) = if into { (c, poly_shift(&c, l)) } else { (poly_shift(&c, h - l), c) };
                // delta expanded in powers of u: from the junction at u = 0, or towards it at u = l.
                let powers = if into {
                    [0.5, -1.5 / l, 1.5 / (l * l), -0.5 / (l * l * l)]
                } else {
                    [0.0, 0.5 / l, -1.0 / (l * l), 0.5 / (l * l * l)]
                };
                for (m, p) in powers.iter().enumerate() {
                    for i in 0..WIDEST {
                        eased[m + 2][i] += p * change[i];
                    }
                }
                if let (Some(eased), Some(rest)) = (span(eased, l, dims), span(rest, h - l, dims)) {
                    let pieces = if into { [eased, rest] } else { [rest, eased] };
                    geo.splice(at..=at, pieces);
                    moved = moved.max(EASE_PEAK * dk * l * l);
                    j += 1;
                }
            }
        }
        j += 1;
    }
    (geo, moved)
}

// ---------------------------------------------------------------------------------------------
// Timing within the axis limits.

/// A change of speed by `dv` under an acceleration and a jerk limit, with no acceleration before and after:
/// the time of each of the two jerk phases and the time at constant acceleration between them.
fn ramp(dv: f64, a: f64, j: f64) -> (f64, f64) {
    let dv = dv.abs();
    if dv * j < a * a { ((dv / j).sqrt(), 0.0) } else { (a / j, dv / a - a / j) }
}

/// The distance such a ramp covers: its time at the mean of the two speeds, because it is symmetric.
fn ramp_distance(v0: f64, v1: f64, a: f64, j: f64) -> f64 {
    let (tj, ta) = ramp(v1 - v0, a, j);
    0.5 * (v0 + v1) * (2.0 * tj + ta)
}

/// The largest value from `low`, which passes, to `high` that passes `ok`, found by halving.
fn largest(mut low: f64, mut high: f64, ok: impl Fn(f64) -> bool) -> f64 {
    if ok(high) {
        return high;
    }
    for _ in 0..60 {
        let mid = 0.5 * (low + high);
        if ok(mid) { low = mid } else { high = mid }
    }
    low
}

/// `largest` to a share of 1e-9 of `high`: for the time-optimal plan's top speeds, where each try runs a piece.
fn highest_fitting(mut low: f64, mut high: f64, ok: impl Fn(f64) -> bool) -> f64 {
    if ok(high) {
        return high;
    }
    while high - low > 1e-9 * high {
        let mid = 0.5 * (low + high);
        // From a low of 0 where nothing above fits, high halves down to the smallest number and the middle rounds to
        // low: before 15 November that looped for ever (a delta's line planned time-optimal hung the cycle).
        if mid <= low || mid >= high {
            break;
        }
        if ok(mid) { low = mid } else { high = mid }
    }
    low
}

/// `highest_fitting` where the values that pass `ok` need not be one range from `low` (which passes): the highest of
/// `TOPS_GRID` + 1 evenly spaced values that passes is found from the top down, and the halving runs between it and the
/// next one up, where the highest passing interval ends. A range narrower than a grid step (1 / `TOPS_GRID` of the
/// span) that lies between two grid values is not seen.
fn highest_fitting_scan(low: f64, high: f64, ok: impl Fn(f64) -> bool) -> f64 {
    if ok(high) {
        return high;
    }
    let at = |k: usize| low + (high - low) * k as f64 / TOPS_GRID as f64;
    let k = (1..TOPS_GRID).rev().find(|&k| ok(at(k))).unwrap_or(0);
    highest_fitting(at(k), at(k + 1), ok)
}

/// The grid steps of `highest_fitting_scan`.
const TOPS_GRID: usize = 32;

/// What bounds the tool's speed, its acceleration or its jerk: per row a direction in axis space and the most
/// the rate may be along it. An axis limit is a row along its axis; a motor's rated speed is a row along the
/// tool movement that turns the motor.
type Bounds = Vec<(Vec<f64>, f64)>;

/// The velocity, acceleration and jerk limits of the axes as bounds.
fn axis_bounds(axes: &[AxisInfo]) -> [Bounds; 3] {
    let rows = |limit: fn(&AxisInfo) -> f64| {
        axes.iter()
            .enumerate()
            .map(|(i, a)| ((0..axes.len()).map(|k| (k == i) as u8 as f64).collect(), limit(a)))
            .collect()
    };
    [rows(|a| a.max_vel), rows(|a| a.max_acc), rows(|a| a.max_jerk)]
}

/// Speed, acceleration and jerk along a piece that keep the tool within its bounds wherever on the piece.
fn limits(geo: &Geo, bounds: &[Bounds; 3]) -> [f64; 3] {
    let tightest = |per_row: &dyn Fn(&[f64]) -> f64| {
        bounds.each_ref().map(|rows| rows.iter().map(|(row, most)| most / per_row(row)).fold(f64::INFINITY, f64::min))
    };
    // The direction turns through the axes on a curve, so there a bound holds for the length of the vector.
    let any = || tightest(&|row| row.iter().map(|w| w * w).sum::<f64>().sqrt());
    match geo {
        Geo::Line { dir, .. } => tightest(&|row| row.iter().zip(dir).map(|(w, d)| w * d).sum::<f64>().abs()),
        Geo::Slerp { .. } => sampled(geo, bounds),
        Geo::Carried { from, by, turn: Some(k), .. } if slerps(from, by, *k) => sampled(geo, bounds),
        Geo::Arc { radius, .. } | Geo::Arc3 { radius, .. } => curved(*radius, *radius * *radius, 0.0, 0.0, any()),
        // A transition curve counts as an arc of its tightest radius.
        Geo::Clothoid { k0, k1, length, .. } => {
            let r = 1.0 / k0.abs().max(k1.abs());
            curved(r, r * r, (k1 - k0).abs() / length, 0.0, any())
        }
        // So does a spline span, with the fastest its curvature changes anywhere on it.
        // On three axes or more it also has the jerk v^3 kappa tau along the binormal (`binormal`).
        Geo::Spline { tightest, rate, binormal, .. } => {
            let r = 1.0 / tightest;
            curved(r, r * r, *rate, *binormal, any())
        }
        // An arc with other axes carried along is a helix: with the share of the distance that is on the arc, its
        // curvature is the arc's times share^2 and its |p'''| is share^3 / R^2 (the jerk's radius squared R^2 / share^3).
        Geo::Carried { arc, length, .. } => {
            let Geo::Arc3 { radius, length: on_arc, .. } = **arc else { unreachable!("a carried piece is an arc") };
            let share = on_arc / length;
            curved(radius / share.powi(2), radius * radius / share.powi(3), 0.0, 0.0, any())
        }
    }
}

/// `limits` on a curve of radius `r` whose curvature changes by `dk` per distance (0 on an arc), whose jerk term
/// v^3 |p'''| is v^3 / sqrt(`r_jerk2`) (r^2 unless other axes are carried along) and whose kappa tau, curvature times
/// torsion, reaches `binormal` (0 on a plane curve), from the speed, acceleration and jerk the tool may have in any
/// direction.
///
/// Along the path (t), towards the centre (n) and along the binormal (b), at the speed v:
///
/// ```text
/// acceleration = t dv/dt + n v^2 / r
/// jerk         = t (d2v/dt2 - v^3 / r^2) + n (3 v dv/dt / r + v^3 dk) + b v^3 kappa tau
/// ```
///
/// The limits are shared out 3 : 4 : 5. Acceleration: 0.6 along, 0.8 towards the centre. Jerk: 0.4 for the
/// ramps and 0.4 for v^3 / r^2, together 0.8 along, and 0.6 towards the centre: all of it for 3 v dv/dt / r
/// on an arc, and on a transition curve 0.4 for v^3 dk and 0.2 for 3 v dv/dt / r. The binormal takes the share g of the
/// jerk limit that v^3 kappa tau needs (at most `BINORMAL_SHARE`) and the other two take sqrt(1 - g^2) of their
/// shares, so the three together stay within the limit (no torsion: g = 0, as without it).
fn curved(r: f64, r_jerk2: f64, dk: f64, binormal: f64, [v, a, j]: [f64; 3]) -> [f64; 3] {
    // The highest speed with `j_tn` the jerk for the other two shares; the binormal's own cap is on the full limit.
    let top = |j_tn: f64| {
        let v = v.min((0.8 * a * r).sqrt()).min((0.4 * j_tn * r_jerk2).cbrt());
        let v = if dk > 0.0 { v.min((0.4 * j_tn / dk).cbrt()) } else { v };
        if binormal > 0.0 { v.min((BINORMAL_SHARE * j / binormal).cbrt()) } else { v }
    };
    // The share the binormal needs at the speed the full limit would allow; the lower speed with the smaller limit needs less.
    let g = (binormal * top(j).powi(3) / j).min(BINORMAL_SHARE);
    let j_tn = j * (1.0 - g * g).sqrt();
    let (v, share) = (top(j_tn), if dk > 0.0 { 0.2 / 3.0 } else { 0.2 });
    [v, (0.6 * a).min(share * j_tn * r / v), 0.4 * j_tn]
}

/// `limits` on a piece whose derivatives by distance p', p'', p''' are read along it, not given in closed form: a slerp
/// (whose rotation vector's rates are not the chord's and which bends, by up to 0.2 per rad on a quarter turn about a
/// tilted axis) and an arc whose orientation turns by slerp. A row w's rate is w . p' v, its acceleration
/// w . (p' v' + p'' v^2) and its jerk w . (p' v'' + 3 p'' v v' + p''' v^3); with P1, P2, P3 the most of |w . p'|,
/// |w . p''|, |w . p'''| over the piece, each stays within its row's limit where P1 v, P1 a + P2 v^2 and P1 j + 3 P2 v a +
/// P3 v^3 do. The speed keeps P2 v^2 within half the acceleration limit and P3 v^3 within a quarter of the jerk's, the
/// acceleration 3 P2 v a within another quarter of it; the ramps take what is left. On a piece that does not bend (P2 =
/// P3 = 0) that is v, a, j = the limits over P1.
///
/// P1 is read at `SLERP_SAMPLES` + 1 places with the best place's parabola's top (error of the order h^4 of the share h
/// = 1 / `SLERP_SAMPLES`); P2 at the same places; P3 by the third differences of the pose at 33 places, a twentieth
/// of the piece apart (on a short piece finer steps would read the rounding of the pose).
fn sampled(geo: &Geo, bounds: &[Bounds; 3]) -> [f64; 3] {
    let length = geo.length();
    let at: Vec<[Vec<f64>; 3]> =
        (0..=SLERP_SAMPLES).map(|k| geo.at(length * k as f64 / SLERP_SAMPLES as f64)).collect();
    let pose = |t: f64| geo.at(length * t)[0].clone();
    let d = 0.05;
    // A straight piece (a turn about one axis, `one_axis`) has none: its differences would be the rounding alone.
    let straight = at.iter().all(|[_, _, p2]| p2.iter().all(|x| *x == 0.0));
    let third: Vec<Vec<f64>> = (0..=32)
        .filter(|_| !straight)
        .map(|k| {
            let t = k as f64 / 32.0;
            let (a, b, c, e) = (pose(t + 2.0 * d), pose(t + d), pose(t - d), pose(t - 2.0 * d));
            (0..a.len()).map(|i| (a[i] - 2.0 * b[i] + 2.0 * c[i] - e[i]) / (2.0 * (d * length).powi(3))).collect()
        })
        .collect();
    let dot = |row: &[f64], v: &[f64]| row.iter().zip(v).map(|(w, x)| w * x).sum::<f64>();
    let most = |row: &[f64], of: &mut dyn Iterator<Item = &Vec<f64>>| of.map(|v| dot(row, v).abs()).fold(0.0, f64::max);
    let first = |row: &[f64]| {
        let along: Vec<f64> = at.iter().map(|[_, p1, _]| dot(row, p1)).collect();
        let k = (0..along.len()).fold(0, |m, k| if along[k].abs() > along[m].abs() { k } else { m });
        let mut top = along[k].abs();
        if (1..SLERP_SAMPLES).contains(&k) {
            // The parabola through the best place and its neighbours has its vertex at -b / 2a from it.
            let (a, b) = ((along[k - 1] + along[k + 1] - 2.0 * along[k]) / 2.0, (along[k + 1] - along[k - 1]) / 2.0);
            if a * along[k] < 0.0 {
                top = (along[k] - b * b / (4.0 * a)).abs();
            }
        }
        top
    };
    // Per bound and row: its limit, P1, P2, P3.
    let rows = bounds.each_ref().map(|rows| {
        rows.iter()
            .map(|(row, limit)| {
                (*limit, first(row), most(row, &mut at.iter().map(|[_, _, p2]| p2)), most(row, &mut third.iter()))
            })
            .collect::<Vec<_>>()
    });
    let fold =
        |of: &dyn Fn(&(f64, f64, f64, f64)) -> f64, k: usize| rows[k].iter().map(of).fold(f64::INFINITY, f64::min);
    let v = fold(&|&(l, p1, ..)| l / p1, 0)
        .min(fold(&|&(l, _, p2, _)| (0.5 * l / p2).sqrt(), 1))
        .min(fold(&|&(l, .., p3)| (0.25 * l / p3).cbrt(), 2));
    // A part that is 0 stays 0 at any speed (no 0 * inf).
    let times = |p: f64, x: f64| if p == 0.0 { 0.0 } else { p * x };
    let a = fold(&|&(l, p1, p2, _)| (l - times(p2, v * v)) / p1, 1)
        .min(fold(&|&(l, _, p2, _)| 0.25 * l / times(3.0 * p2, v), 2));
    let j = fold(&|&(l, p1, p2, p3)| (l - times(3.0 * p2, v * a) - times(p3, v.powi(3))) / p1, 2);
    [v, a, j]
}

/// The places along a slerp at which `limits` reads its rates, 256 intervals.
const SLERP_SAMPLES: usize = 256;

/// The most of the jerk limit that the binormal part v^3 kappa tau of a spline's jerk may use (`curved`).
const BINORMAL_SHARE: f64 = 0.3;

/// How fast the path may pass from one piece into the next. At a corner not at all. Elsewhere the direction
/// may turn a little and the curvature may jump (line into arc), which steps the axis speeds and
/// accelerations. Taken over one profile cycle, each of the two steps may use half an axis's jerk limit.
fn junction_speed(a: &Geo, b: &Geo, axes: &[AxisInfo], cycle: f64) -> f64 {
    if corner(a, b) {
        return 0.0;
    }
    let ([_, dir0, curve0], [_, dir1, curve1]) = (a.at(a.length()), b.at(0.0));
    let per_axis = |i: usize, axis: &AxisInfo| {
        let half = 0.5 * axis.max_jerk;
        (half * cycle * cycle / (dir1[i] - dir0[i]).abs()).min((half * cycle / (curve1[i] - curve0[i]).abs()).sqrt())
    };
    axes.iter().enumerate().map(|(i, axis)| per_axis(i, axis)).fold(f64::INFINITY, f64::min)
}

/// Plans the timing of a path within the velocity, acceleration and jerk limits of every axis, from rest to rest.
///
/// Each piece gets one speed, acceleration and jerk limit along the path that hold on all of it (`limits`),
/// and each junction a highest speed (`junction_speed`). Look-ahead then lowers the junction speeds until
/// every piece is long enough to change from the speed at its start to the speed at its end; a tight arc or
/// a corner far ahead so slows the pieces before it. On each piece the speed goes by a jerk-limited ramp to
/// the highest speed the piece has room for, stays there, and goes by a second ramp to the speed at its end.
///
/// With a `tolerance` above zero the path gets transition curves first (`blend`), which let it pass from a
/// line into an arc at speed, and is off the given pieces by up to the tolerance (`deviation` says by how much).
pub fn plan(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    plan_at(axes, start, pieces, cycle, tolerance, slack, f64::INFINITY)
}

/// `plan` with the speed along the path no higher than `feed` (in the axes' units per second, the length of the speed
/// vector over all axes): a program's feed (G-code F, a robot's v or $VEL.CP), which is the speed along the path, not
/// along each axis. Infinite: the axes' limits alone.
pub fn plan_at(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
    feed: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    plan_feeds(axes, start, pieces, &vec![feed; pieces.len()], cycle, tolerance, slack)
}

/// `plan_at` with a feed per piece (`feeds[i]` for `pieces[i]`; none or too few: no cap): a program's blocks at their own
/// feeds, planned as one path, no stop between them. Each piece's speed is bound by its own feed and the path passes
/// from one piece into the next at the lower of the two feeds at most, with the junction's own limit (`timed`). The
/// stretches at one feed are shaped on their own (`geometry_fed`).
pub fn plan_feeds(
    axes: &[AxisInfo],
    start: &[f64],
    pieces: &[Piece],
    feeds: &[f64],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    plan_within(axes, None, start, pieces, feeds, cycle, tolerance, slack)
}

/// `plan_feeds` with the flange's angular speed and acceleration limits `spin` (rad/s, rad/s^2; `MotionLaw::spin`, an
/// arm in tool space) kept on the pieces that turn by slerp: about one axis, so the flange turns at the angle between
/// their orientations over their length times the speed along the path, and accelerates as much times the path's
/// acceleration (no other part, the axis fixed). The axes' limits bound the rotation vector's rates only, which spin
/// the flange faster away from no turn.
#[allow(clippy::too_many_arguments)]
pub fn plan_within(
    axes: &[AxisInfo],
    spin: Option<[f64; 2]>,
    start: &[f64],
    pieces: &[Piece],
    feeds: &[f64],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    let (speed, bounds) = (axis_speed(axes), axis_bounds(axes));
    let (geo, _, caps) = geometry_fed(axes, start, pieces, feeds, tolerance, &speed, slack)?;
    let limits: Vec<[f64; 3]> = geo
        .iter()
        .zip(&caps)
        .map(|(g, cap)| {
            let [v, a, j] = limits(g, &bounds);
            let per_length = match (spin, g) {
                (Some(_), Geo::Slerp { from, to, length, at }) => {
                    use crate::rigid::{exp, log, matmul, transpose};
                    let rotation = |p: &[f64]| exp([p[*at], p[at + 1], p[at + 2]]);
                    let turn = log(&matmul(&rotation(to), &transpose(&rotation(from))));
                    norm(&turn) / length
                }
                _ => 0.0,
            };
            let [most_w, most_a] = spin.unwrap_or([f64::INFINITY; 2]);
            if per_length > 0.0 {
                [v.min(*cap).min(most_w / per_length), a.min(most_a / per_length), j]
            } else {
                [v.min(*cap), a, j]
            }
        })
        .collect();
    timed(axes, &geo, &limits, cycle)
}

/// The timing of `plan` for pieces with their speed, acceleration and jerk limits along the path; refused where it would
/// take more than `PLAN_POINTS_MOST` poses (a feed of 0.000001 mm/min).
fn timed(
    axes: &[AxisInfo],
    geo: &[Geo],
    limits: &[[f64; 3]],
    cycle: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    let n = geo.len();
    // Two cycles at steady speed on either side of a junction, so that the jerk of a ramp and the steps of
    // the junction never fall into the same three cycles.
    let hold = 2.0 * cycle;
    // The length piece i needs to change between two speeds.
    let need = |i: usize, v0: f64, v1: f64| hold * (v0 + v1) + ramp_distance(v0, v1, limits[i][1], limits[i][2]);

    // Speed at the start of each piece and at the end of the last; at rest at both ends of the path.
    let mut speed = vec![0.0; n + 1];
    for i in 1..n {
        // A piece too short for the steady cycles at both of its ends is passed slowly enough to have them.
        let short = geo[i - 1].length().min(geo[i].length()) / (2.0 * hold);
        speed[i] = junction_speed(&geo[i - 1], &geo[i], axes, cycle).min(limits[i - 1][0]).min(limits[i][0]).min(short);
    }
    // Look-ahead: no junction faster than the piece after it can brake from, or than the piece before it can reach.
    for i in (0..n).rev() {
        let after = speed[i + 1];
        speed[i] = largest(after.min(speed[i]), speed[i], |v| need(i, v, after) <= geo[i].length());
    }
    for i in 0..n {
        let before = speed[i];
        speed[i + 1] = largest(before.min(speed[i + 1]), speed[i + 1], |v| need(i, before, v) <= geo[i].length());
    }

    // Per piece the phases of constant jerk as (duration, jerk): steady, up to the top speed, cruise, down, steady.
    let mut phases = Vec::new();
    for i in 0..n {
        let ([v_max, a, j], v0, v1, length) = (limits[i], speed[i], speed[i + 1], geo[i].length());
        let covered = |top: f64| hold * (v0 + v1) + ramp_distance(v0, top, a, j) + ramp_distance(top, v1, a, j);
        let top = largest(v0.max(v1), v_max, |top| covered(top) <= length);
        let (up, down, cruise) = (ramp(top - v0, a, j), ramp(top - v1, a, j), ((length - covered(top)) / top).max(0.0));
        let steady = |v: f64| if v > 0.0 { hold } else { 0.0 };
        phases.push([
            (steady(v0), 0.0),
            (up.0, j),
            (up.1, 0.0),
            (up.0, -j),
            (cruise, 0.0),
            (down.0, -j),
            (down.1, 0.0),
            (down.0, j),
            (steady(v1), 0.0),
        ]);
    }

    let durations: Vec<f64> = phases.iter().map(|p| p.iter().map(|p| p.0).sum::<f64>()).collect();
    let total: f64 = durations.iter().sum();
    if !(total / cycle <= PLAN_POINTS_MOST) {
        return Err(CommandError { key: "error-path-long" });
    }
    let mut points = Vec::new();
    let (mut i, mut start) = (0, 0.0);
    for k in 0..=(total / cycle - 1e-9).ceil() as usize {
        let mut t = piece_at(&durations, k as f64 * cycle, &mut i, &mut start);
        let (mut s, mut v, mut a) = (0.0, speed[i], 0.0);
        for (time, jerk) in phases[i] {
            let h = t.min(time);
            s += v * h + a * h * h / 2.0 + jerk * h * h * h / 6.0;
            v += a * h + jerk * h * h / 2.0;
            a += jerk * h;
            t -= h;
        }
        points.push((k as f64 * cycle, within(axes, geo[i].at(s.min(geo[i].length()))[0].clone())));
    }
    Ok(points)
}

/// The piece the moment `at` falls into (`i`, the moments rising, so it and its `start` only move on) and the time since
/// its start. Never below 0: just past a piece's end `at - start` can be an ulp under it (0.11 - (0.042 + 0.068) =
/// -1.4e-17), which put `timed_by_motors` before a piece's first knot.
fn piece_at(durations: &[f64], at: f64, i: &mut usize, start: &mut f64) -> f64 {
    while *i + 1 < durations.len() && at - *start >= durations[*i] {
        *start += durations[*i];
        *i += 1;
        #[cfg(test)]
        tests::WALKED.with(|w| w.set(w.get() + 1));
    }
    (at - *start).max(0.0)
}

// ---------------------------------------------------------------------------------------------
// Timing as fast as the motors allow.

/// What a time-optimal plan keeps within beside each motor's torque-speed curve, its rated speed and the axes' jerk
/// limits (see `plan_time_optimal`).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlanLimits {
    /// The share of each torque limit the plan may use (`profile.torque_reserve`): of the motor's torque-speed curve, of
    /// the torque of the drive's maximum current, and of the gearbox's and the pulley's torque rating.
    pub reserve: f64,
    /// The lowest and the highest tension a belt section may have and the share of the room to them the plan may use.
    pub tension: [f64; 3],
    /// Per motor (in the order of `Machine::motors`) its gearbox: the ratio, the inertia that turns at its input (rotor
    /// and gearbox, kg m^2), the most torque at its output (N m), `ratings.gearbox_max_torque_nm` (M2max) or
    /// `pulley_max_torque_nm` where that is lower (infinite where the config rates neither), and its efficiency
    /// (`gearbox.efficiency` with effects.gearbox_efficiency, else 1). `None` (or no entry) where the machine reports no
    /// gearbox output torque, or the gearbox is neither rated nor lossy.
    pub gearbox: Vec<Option<[f64; 4]>>,
    /// The most load a guide may carry, `ratings.guide_max_load_n` (N); infinite without. The plan keeps `reserve` of it.
    pub guide: f64,
    /// Per motor (in the order of `Machine::motors`) the friction on its shaft as the motor and its gearbox have it:
    /// [Coulomb level, viscous, smoothing speed, gearbox drag at its reference speed, that speed] in N m and rad/s
    /// (`mech::ShaftFriction`, `mech::GearDrag`), all 0 with effects.motor_friction and gearbox_drag off. No entry: none.
    #[serde(default)]
    pub friction: Vec<[f64; 5]>,
    /// Per motor (in the order of `Machine::motors`) the drive's and the gearbox's ratings that bound the plan beside the
    /// motor: [the drive's maximum current `ratings.drive_max_current_a` (A, whether or not effects.drive_current_limit
    /// holds the drive to it), the gearbox's maximum input speed `ratings.gearbox_max_input_speed_rpm` (rad/s), the
    /// most power the braking resistor takes `ratings.braking_resistor_peak_w` (W, shared out evenly over the motors of
    /// a line-up that brakes through one module)], each infinite without. No entry: none.
    #[serde(default)]
    pub ratings: Vec<[f64; 3]>,
    /// `profile.time_optimal_margin`: the share of every limit the plan may use, on top of the reserves (1: all).
    #[serde(default = "one")]
    pub margin: f64,
    /// The controller interpolates the plan's points with the Hermite cubic (`profile.trajectory_spline = "hermite"`);
    /// false: with the C2 spline, as shipped. It sets what `piece_limits` keeps back for the cubics' overshoot.
    #[serde(default)]
    pub hermite: bool,
    /// The share of every speed rating the plan keeps back for the velocity loops' following (`speed_kept_of`, the
    /// largest over the motors); at least `SPEED_KEPT`.
    #[serde(default = "speed_kept")]
    pub speed_kept: f64,
    /// Per motor (in the order of `Machine::motors`) what the keep-back at a place takes from the motor's loop and drive
    /// (`LoopKeep`, `PlanLimits::kept_at`): with it the share kept back is that of the place's own pose (its drive
    /// trains, rigid inertias and jerks) and `speed_kept` is the least of them. No entry: `speed_kept` everywhere.
    #[serde(default)]
    pub loops: Vec<LoopKeep>,
    /// Per motor (in the order of `Machine::motors`) what the limits over the whole cycle leave it
    /// (`control::cycle`): [the torque beside the one that holds the tool, N m, which it may give at a standstill and
    /// which falls as sqrt(1 - v / V) to the path's top speed V (`Place::budget`); its speed, rad/s], infinite where
    /// nothing binds. No entry: none.
    #[serde(default)]
    pub cycle: Vec<[f64; 2]>,
}

/// What `speed_kept_of` takes of one motor's loop and drive: the loop's integral gain (N m per rad), the share of the
/// torque J a its precontrol gives, the drive's peak torque (N m) and the top speed (rad/s) the share is taken over.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoopKeep {
    pub ki: f64,
    pub torque_ff: f64,
    pub peak_torque: f64,
    pub max_speed: f64,
}

fn one() -> f64 {
    1.0
}

fn speed_kept() -> f64 {
    SPEED_KEPT
}

/// The share of its top speed `top` (rad/s) that a motor's velocity loop follows a ramp of acceleration `acc` (rad/s^2)
/// off by, at most, from the loop's integral gain `ki` (N m per rad), the inertia `inertia` (kg m^2) it is tuned for
/// and the share `feedforward` of the torque J a that the precontrol gives. The speed error e of the PI loop on a ramp
/// a t, with the loop's torque (1 - feedforward) J a to find, obeys J e'' + kp e' + ki e = 0 with e'(0) = (1 -
/// feedforward) a, whose peak is at most (1 - feedforward) a / w_n for the natural frequency w_n = sqrt(ki / J)
/// (the underdamped peak a/w_n exp(-z acos(z) / sqrt(1 - z^2)) is below it, as is the critical a/(e w_n)). The share is
/// that over `top`, at least `SPEED_KEPT`: a loop that follows a ramp closely keeps the least. On top of it the speed
/// `train` (rad/s) that an elastic drive train adds (`train_speed`); at most `SPEED_KEPT_MOST` in all.
pub fn speed_kept_of(ki: f64, inertia: f64, feedforward: f64, acc: f64, top: f64, train: f64) -> f64 {
    let peak = (1.0 - feedforward).max(0.0) * acc * (inertia / ki).sqrt();
    let share = peak / top;
    let share = if share.is_finite() { share.max(SPEED_KEPT) } else { SPEED_KEPT };
    let train = train / top;
    (share + if train.is_finite() { train.max(0.0) } else { 0.0 }).min(SPEED_KEPT_MOST)
}

/// How much faster than the plan's rigid motion a motor runs with an elastic drive train (`Machine::trains`) while its
/// acceleration changes at the jerk `jerk` (rad/s^3), rad/s. Two masses on a spring k, the rotor's side J_m and the
/// load's J_L (s = J_L / (J_m + J_L), w^2 = k / J_L the load's frequency against the motor held), the motor's torque the
/// rigid (J_m + J_L) a(t): the twist x = theta_m - theta_L obeys x'' + k (1/J_m + 1/J_L) x = (J_m + J_L) / J_m a, so at
/// a steady a it holds x = a / w^2, and while a changes at j it grows at x' = j / w^2 (to which the free swing
/// (j / w^2) (1 - cos) settles about its mean). The motor runs ahead of the masses' common speed by s x', so by
/// s j / w^2; the swing's peak is twice that, which the velocity loop damps. A ramp quicker than the train's swing is
/// a step of the acceleration `acc` (rad/s^2, the most the motor has): x = acc / w^2 (1 - cos W t) at the swing's own
/// frequency W = sqrt(k (1/J_m + 1/J_L)) = w / sqrt(1 - s), so x' peaks at acc W / w^2 however high the jerk limit;
/// the lower of the two.
pub fn train_speed(train: sim_core::Train, jerk: f64, acc: f64) -> f64 {
    let w = std::f64::consts::TAU * train.hz;
    let swing = w / (1.0 - train.load_share).sqrt();
    train.load_share * jerk.abs().min(acc.abs() * swing) / (w * w)
}

impl PlanLimits {
    /// The torque share and the belt only, with no gearbox or guide rating and no friction.
    pub fn new(reserve: f64, tension: [f64; 3]) -> Self {
        Self {
            reserve,
            tension,
            gearbox: Vec::new(),
            guide: f64::INFINITY,
            friction: Vec::new(),
            ratings: Vec::new(),
            margin: 1.0,
            hermite: false,
            speed_kept: SPEED_KEPT,
            loops: Vec::new(),
            cycle: Vec::new(),
        }
    }

    /// The share of every speed rating kept back at the tool pose `pose`, `speed_kept_of` of each motor with the train,
    /// the rigid inertia and the jerk it has there (the most over the motors, at least `SPEED_KEPT`); `speed_kept`
    /// where no `loops` are given.
    pub fn kept_at(&self, machine: &dyn Machine, pose: &[f64]) -> f64 {
        self.kept_at_reserve(machine, pose, self.reserve)
    }

    /// `kept_at` with the torque reserve `reserve` the motors' acceleration comes from (`reserve` of these limits, which
    /// the plan holds times the margin).
    fn kept_at_reserve(&self, machine: &dyn Machine, pose: &[f64], reserve: f64) -> f64 {
        if self.loops.is_empty() {
            return self.speed_kept;
        }
        let trains = machine.trains(pose);
        let jerks = crate::control::motor_jerks(machine, pose);
        crate::control::rigid_inertias(machine, pose)
            .iter()
            .zip(&self.loops)
            .enumerate()
            .filter(|(_, (inertia, _))| **inertia > 0.0)
            .map(|(k, (&inertia, p))| {
                let acc = reserve * p.peak_torque / inertia;
                let train = trains.get(k).copied().flatten().map_or(0.0, |t| train_speed(t, jerks[k], acc));
                speed_kept_of(p.ki, inertia, p.torque_ff, acc, p.max_speed, train)
            })
            .fold(SPEED_KEPT, f64::max)
    }

    /// The share the motors' curves are built with: where each place keeps back its own share (`kept_at`) the least
    /// there is, which each place's speed ceiling then lowers (`Place::scale`).
    fn curve_kept(&self) -> f64 {
        if self.loops.is_empty() { self.speed_kept } else { SPEED_KEPT }
    }

    /// These limits with the margin taken into the reserves: the torque share and the share of the belt's room.
    fn with_margin(&self) -> Self {
        let mut out = self.clone();
        out.reserve *= self.margin;
        out.tension[2] *= self.margin;
        out
    }

    /// Each motor's drive as the plan holds it: its maximum current no more than the drive's rating, and its maximum
    /// speed no more than the gearbox's input speed rating, times the margin, less `speed_kept`.
    fn rated(&self, drives: &[&DriveParams]) -> Vec<DriveParams> {
        self.rated_keeping(drives, self.speed_kept)
    }

    /// `rated` with the share `kept` kept back of the speed ratings.
    fn rated_keeping(&self, drives: &[&DriveParams], kept: f64) -> Vec<DriveParams> {
        drives
            .iter()
            .enumerate()
            .map(|(m, drive)| {
                let [current, speed, _] = self.ratings.get(m).copied().unwrap_or([f64::INFINITY; 3]);
                let mut drive = (*drive).clone();
                drive.drive_max_current = drive.drive_max_current.min(current);
                drive.max_speed = drive.max_speed.min(speed) * self.margin * (1.0 - kept);
                drive
            })
            .collect()
    }

    /// The most power motor `m`'s braking may feed back (W), times the margin; infinite without a rating.
    fn braking(&self, m: usize) -> f64 {
        self.ratings.get(m).map_or(f64::INFINITY, |r| r[2] * self.margin)
    }

    /// The steady friction on motor `m`'s shaft at the speed `speed` (rad/s, at least 0): c tanh(w / smoothing) + b w +
    /// T0 (w / n0)^(2/3), as `mech::ShaftFriction::torque` has it at the reference temperature, without the breakaway's
    /// Stribeck rise near a standstill.
    pub fn shaft_friction(&self, m: usize, speed: f64) -> f64 {
        let Some(&[coulomb, viscous, smoothing, ..]) = self.friction.get(m) else { return 0.0 };
        // Without a smoothing (some machines' motors have none here) 0 / 0 is no friction at rest, not no number.
        if speed == 0.0 {
            return 0.0;
        }
        coulomb * (speed / smoothing).tanh() + viscous * speed + self.gearbox_drag(m, speed)
    }

    /// The share of `shaft_friction` that is motor `m`'s gearbox's: the drag at its input.
    pub fn gearbox_drag(&self, m: usize, speed: f64) -> f64 {
        let Some(&[_, _, _, drag, at]) = self.friction.get(m) else { return 0.0 };
        if drag > 0.0 { drag * (speed / at).powf(crate::mech::DRAG_EXPONENT) } else { 0.0 }
    }
}

/// The most torque a motor gives the time-optimal plan at the speed `speed`, before the reserve: its torque-speed curve
/// at that speed or the rated speed where that is higher (level up to it) or, with effects.drive_current_limit, the torque of the drive's maximum current where that is lower.
fn motor_torque(drive: &DriveParams, speed: f64) -> f64 {
    let curve = drive.torque_curve(speed.max(drive.rated_speed)).1;
    if drive.drive_max_current.is_finite() { curve.min(drive.torque_of(drive.drive_max_current)) } else { curve }
}

/// Speeds at which a motor's torque-speed curve is read for the time-optimal plan (`MotorCurve`), evenly from zero to
/// its maximum speed.
const CURVE_SAMPLES: usize = 256;

/// What one motor gives the time-optimal plan by its speed: its torque-speed curve (`DriveParams::torque_curve`, which
/// falls above the rated speed: linearly to the no-load speed, or with effects.field_weakening as the d-q model has it),
/// or the torque of the drive's maximum current where that is lower, as it drives (`motoring`, torque in the direction
/// it turns) and as it brakes, less what the reserve keeps at a standstill ((1 - reserve) times the torque there: for
/// friction and elasticity, which do not shrink with the speed), read at `CURVE_SAMPLES` + 1 speeds `step` apart from
/// zero to its maximum speed (`DriveParams::max_speed`) and lowered so that neither rises with the speed. Up to the
/// rated speed that is `reserve` times the curve, as before; above it the room falls faster than the curve. The motor's
/// own shaft friction and its gearbox's drag at each speed (`PlanLimits::shaft_friction`) come off as it drives; as it
/// brakes they would help, which is not counted (at a standstill there is none).
#[derive(Debug)]
struct MotorCurve {
    step: f64,
    motoring: Vec<f64>,
    braking: Vec<f64>,
    /// The most power its braking may feed back to the DC link (`PlanLimits::braking`): as it brakes at the speed w its
    /// torque is held to power / |w| as well, the mechanical power, which while braking exceeds the electrical by the losses, so the bound is on the safe side.
    power: f64,
}

impl MotorCurve {
    fn new(drive: &DriveParams, reserve: f64, power: f64, friction: impl Fn(f64) -> f64) -> Self {
        let step = drive.max_speed / CURVE_SAMPLES as f64;
        let most =
            if drive.drive_max_current.is_finite() { drive.torque_of(drive.drive_max_current) } else { f64::INFINITY };
        let at = |speed: f64| {
            let (low, high) = drive.torque_curve(speed);
            [high.min(most), (-low).min(most)]
        };
        // What friction and elasticity keep of the torque at a standstill, they keep at every speed: where the curve has
        // less than that left, the rigid torque has to stay as far on the other side (below zero here).
        let kept = at(0.0).map(|t| (1.0 - reserve) * t);
        let (mut motoring, mut braking) = (Vec::new(), Vec::new());
        let (mut drives, mut brakes) = (f64::INFINITY, f64::INFINITY);
        for i in 0..=CURVE_SAMPLES {
            let [high, low] = at(i as f64 * step);
            drives = drives.min((1.0 - KEPT_BACK) * (high - kept[0] - friction(i as f64 * step)));
            brakes = brakes.min((1.0 - KEPT_BACK) * (low - kept[1]));
            motoring.push(drives);
            braking.push(brakes);
        }
        Self { step, motoring, braking, power: (1.0 - KEPT_BACK) * power }
    }

    /// The highest speed the motor may turn at.
    fn max_speed(&self) -> f64 {
        self.step * CURVE_SAMPLES as f64
    }

    /// The lowest and the highest torque at the (signed) motor speed `speed` and at every speed of its sign below it: the
    /// curve as read at the next speed up, which is no higher, as the curve does not rise. Beyond the maximum speed an
    /// empty range.
    fn range(&self, speed: f64) -> (f64, f64) {
        // The rounding of a speed at the maximum is not beyond it.
        let i = (speed.abs() / self.step * (1.0 - 1e-12)).ceil() as usize;
        let (Some(drives), Some(brakes)) = (self.motoring.get(i), self.braking.get(i)) else {
            return (f64::INFINITY, f64::NEG_INFINITY);
        };
        // The braking power's bound is the tightest at the speed itself, among the speeds of its sign up to it.
        let brakes = brakes.min(self.power / speed.abs());
        if speed >= 0.0 { (-brakes, *drives) } else { (-drives, brakes) }
    }
}

/// Plans the timing of a path as fast as the motors allow, within the jerk limits of the axes, point by point.
///
/// The path is the one `plan` times (transition curves included, their lengths for the speeds the motors allow per
/// piece, `motor_limits`), with its look-ahead over the junctions, the speed at a junction and the stop at a corner.
/// Within a piece the limits are read at places about 2 mm apart (`piece_limits`): at each the rigid model gives how
/// fast each motor turns per speed along the path, and its torque as c a + d v^2 + e for the acceleration a and the
/// speed v along the path (with the centripetal and Coriolis torque of the speed, `Machine::feedforward_torque_moving`,
/// and e the torque that holds the tool there). Each motor is judged by its own drive and motor (`drives`, in the order
/// of `Machine::motors`): it may turn up to its maximum speed (`DriveParams::max_speed`) and give `reserve` times its
/// torque-speed curve at the speed it turns (level up to the rated speed, falling above it: `MotorCurve`), or of the
/// torque of the drive's maximum current where that is lower (effects.drive_current_limit), each way as gravity pushes
/// and as it drives or brakes. The rest is for friction and elasticity, which the
/// rigid model leaves out. Each axis keeps its jerk limit: on a line the ramps use it in full, on a curve 0.4 of it,
/// and the rest is for the jerk that speed and acceleration make on the curve.
///
/// A gearbox (`PlanLimits::gearbox`) keeps `reserve` times its output torque rating: the output torque is the ratio
/// times the motor's torque less what turns the inertia at the input, again of the form c a + d v^2 + e. A guide keeps
/// its load rating (`PlanLimits::guide`): the machine gives each guide's load as a load at rest plus the size of a part
/// linear in the acceleration (`Machine::rigid_guide_loads`).
///
/// Each piece then follows the highest speed its places allow (`smoothed`: the places' top speeds, lowered where the
/// speed could not come down in time or would bend too sharply for the jerk) from below, as fast as the jerk and the
/// acceleration there allow, from its start and from its end (`follow`), and the two runs meet at a top speed at which
/// both have no acceleration (`piece_timing`): the highest that fits. The velocity and acceleration limits of the axes
/// play no part.
///
/// The belt is a limit of the plan too: `tension` is the lowest and the highest tension a belt section may have
/// (`ratings.belt_min_tension_n` and `belt_max_tension_n`, each less `profile.tension_margin_n`; -inf and inf where the
/// config has none) and the share of the room to them the plan may use (`profile.tension_reserve`). The rigid model gives
/// each section's tension at each place as c + g . acceleration (`Machine::rigid_tensions_moving`: c a + b v + d v^2 along the path, as the checks' fit),
/// so each section and place is one more bound: |g . acceleration| <= share * min(highest - c, c - lowest), the same
/// room both ways. The rest of the room is for what the rigid model leaves out: the margin for the guide friction the
/// belt pulls, the share (0.5 in the shipped configs) for the belt's vibration, which after a quick ramp of acceleration
/// overshoots by up to the rigid model's change of tension, either way.
pub fn plan_time_optimal(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    read_time_optimal(machine, drives, limits, start, pieces, cycle, tolerance, slack)?.timed(
        machine.axes(),
        &limits.cycle,
        cycle,
    )
}

/// A path as `plan_time_optimal` times it, all that asks the machine read: its geometry, and per piece its places with
/// their spacing and the ramps' jerk. The limits over the cycle are not in it, so that their search (`control::cycle`)
/// reads a path once and times it under one budget after the other.
pub(crate) struct TimeOptimalPath {
    geo: Vec<Geo>,
    read: Vec<(Vec<Place>, f64, f64)>,
}

/// Reads the path of `plan_time_optimal`; `PlanLimits::cycle` plays no part.
#[allow(clippy::too_many_arguments)]
pub(crate) fn read_time_optimal(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<TimeOptimalPath, CommandError> {
    let (rated, wide) = (limits.rated(drives), limits.rated_keeping(drives, limits.curve_kept()));
    let (limits, wide) = (&limits.with_margin(), wide.iter().collect::<Vec<&DriveParams>>());
    let drives: Vec<&DriveParams> = rated.iter().collect();
    let ((geo, _), _) = time_optimal_geometry(machine, &drives, limits, start, pieces, tolerance, slack)?;
    // The curves reach as far as the least share kept back goes; each place's speed ceiling lowers them (`Place::scale`).
    let curves: Arc<[MotorCurve]> = wide
        .iter()
        .enumerate()
        .map(|(m, drive)| MotorCurve::new(drive, limits.reserve, limits.braking(m), |w| limits.shaft_friction(m, w)))
        .collect();
    let read =
        geo.iter().map(|piece| piece_places(machine, &curves, limits, piece, cycle)).collect::<Result<Vec<_>, _>>()?;
    Ok(TimeOptimalPath { geo, read })
}

impl TimeOptimalPath {
    /// Its timing under `budgets` (`PlanLimits::cycle`; none where nothing binds).
    pub(crate) fn timed(
        &self,
        axes: &[AxisInfo],
        budgets: &[[f64; 2]],
        cycle: f64,
    ) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
        // The parabola's top (`Place::budget`), one for the path: 3 / 8 of L times the acceleration that the budgets give
        // at a standstill to the mean over the path of the inertia (what that acceleration is one over).
        let slow =
            |place: &Place| budgets.iter().zip(&place.rows).map(|([b, _], row)| row[0].abs() / b).fold(0.0, f64::max);
        let mean = |places: &[Place]| places.iter().map(slow).sum::<f64>() / places.len() as f64;
        let lengths = || self.geo.iter().map(Geo::length);
        let whole: f64 = lengths().sum();
        let inertia: f64 = self.read.iter().zip(lengths()).map(|((places, ..), l)| l * mean(places)).sum();
        let peak = whole * (0.375 / inertia).sqrt();
        let mut read: Vec<(Vec<Place>, f64, f64)> = self.read.clone();
        if !budgets.is_empty() {
            for place in read.iter_mut().flat_map(|(places, ..)| places) {
                place.budget = budgets.iter().map(|b| b[0]).collect();
                place.peak = peak;
                let caps = budgets.iter().zip(&place.turn).map(|([_, w], turn)| w / turn.abs());
                place.top = caps.fold(place.top.min(peak), f64::min);
                place.lower_top();
            }
            // Held at a top speed below the parabola's (`Place::budget`), the least loss falls to that one alike.
            let tops = read.iter().flat_map(|(places, ..)| places).map(|p| p.top).filter(|top| top.is_finite());
            let fastest = tops.fold(0.0, f64::max);
            read.iter_mut().flat_map(|(places, ..)| places).for_each(|p| p.peak = p.peak.min(fastest));
        }
        let limits = read
            .into_iter()
            .map(|(places, spacing, jerk)| piece_limits_of(places, spacing, jerk))
            .collect::<Result<Vec<_>, _>>()?;
        timed_by_motors(axes, &self.geo, &limits, cycle)
    }
}

/// The same path as `plan` times, transition curves included, their lengths for the speeds the motors allow, with
/// the deviation and the motors' limits per piece; refused where a piece has no torque left beyond holding the tool
/// or turns no motor, or where the belt holding the tool there is already beyond its tension limits.
fn time_optimal_geometry(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<((Vec<Geo>, f64), Vec<[f64; 3]>), CommandError> {
    let (plan, piece_limits) = (limits, motor_limits(machine, drives, limits, limits.tension));
    let path = geometry(machine.axes(), start, pieces, tolerance, &|piece| piece_limits(piece)[0], slack)?;
    let mut limited = Vec::new();
    let usable = |limits: &[f64; 3]| limits.iter().all(|l| l.is_finite() && *l > 0.0);
    for piece in &path.0 {
        let limits = piece_limits(piece);
        if !usable(&limits) {
            // Said by what is short: the torque, or the belt alone.
            let torque_alone =
                usable(&motor_limits(machine, drives, plan, [f64::NEG_INFINITY, f64::INFINITY, 1.0])(piece));
            return Err(CommandError { key: if torque_alone { "error-path-tension" } else { "error-path-torque" } });
        }
        limited.push(limits);
    }
    Ok((path, limited))
}

/// `deviation` for the path `plan_time_optimal` plans: its transition curves are as long as the speeds the
/// motors allow need them to be, not the speeds of the axis limits. Refused as that plan is.
pub fn deviation_time_optimal(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<f64, CommandError> {
    let (rated, limits) = (limits.rated(drives), &limits.with_margin());
    let drives: Vec<&DriveParams> = rated.iter().collect();
    Ok(time_optimal_geometry(machine, &drives, limits, start, pieces, tolerance, slack)?.0.1)
}

/// The speed, acceleration and jerk limits along a piece that `plan_time_optimal` uses: speed and acceleration
/// from the motors and the belt's tension limits, jerk from the axes.
fn motor_limits<'a>(
    machine: &'a dyn Machine,
    drives: &'a [&'a DriveParams],
    plan: &'a PlanLimits,
    [lowest, highest, share]: [f64; 3],
) -> impl Fn(&Geo) -> [f64; 3] + 'a {
    let reserve = plan.reserve;
    let axes = machine.axes();
    let [_, _, jerk] = axis_bounds(axes);
    let h = 1e-3;
    // Each motor's torque at the speed it turns at, along its whole curve (`MotorCurve`; level up to the rated speed),
    // less the shaft's friction there (at the rated speed below it).
    let torque = move |m: usize, speed: f64| {
        let speed = speed.max(drives[m].rated_speed);
        reserve * motor_torque(drives[m], speed) - plan.shaft_friction(m, speed)
    };
    move |piece| {
        let per_motor = |f: &dyn Fn(&mut [f64])| {
            let mut out = vec![0.0; machine.motors().len()];
            f(&mut out);
            out
        };
        // Per place and motor: the acceleration row with the torque that holds the tool, and how fast the motor turns
        // per unit of speed along the path (`fast` its most over the piece); `vel` and `fixed` do not depend on the speed.
        let (mut vel, mut fixed, mut rows) = (Vec::new(), Vec::new(), Vec::new());
        let mut fast = vec![0.0f64; machine.motors().len()];
        for i in 0..=8 {
            let pose = &piece.at(piece.length() * i as f64 / 8.0)[0];
            let unit = |axis: usize, size: f64| -> Vec<f64> {
                (0..axes.len()).map(|k| if k == axis { size } else { 0.0 }).collect()
            };
            let hold = per_motor(&|out| machine.feedforward_torque(pose, &unit(0, 0.0), out));
            // Per axis and motor: the torque for an acceleration of 1 m/s^2, and the angle per metre.
            let per_acc: Vec<Vec<f64>> = (0..axes.len())
                .map(|a| per_motor(&|out| machine.feedforward_torque(pose, &unit(a, 1.0), out)))
                .collect();
            let angle = |a: usize, sign: f64| {
                per_motor(&|out| {
                    machine.inverse(&pose.iter().zip(unit(a, sign * h)).map(|(p, d)| p + d).collect::<Vec<_>>(), out)
                })
            };
            let turn: Vec<Vec<f64>> = (0..axes.len())
                .map(|a| {
                    angle(a, 1.0)
                        .iter()
                        .zip(angle(a, -1.0))
                        .map(|(ahead, behind)| (ahead - behind) / (2.0 * h))
                        .collect()
                })
                .collect();
            let dir = &piece.at(piece.length() * i as f64 / 8.0)[1];
            for m in 0..hold.len() {
                vel.push((turn.iter().map(|per_axis| per_axis[m]).collect(), drives[m].max_speed));
                rows.push((
                    per_acc.iter().map(|per_axis| per_axis[m] - hold[m]).collect::<Vec<f64>>(),
                    hold[m].abs(),
                    m,
                ));
                fast[m] = fast[m].max(turn.iter().zip(dir).map(|(per_axis, d)| per_axis[m] * d).sum::<f64>().abs());
            }
            if lowest.is_finite() || highest.is_finite() {
                let tensions = |acc: &[f64]| {
                    let mut out = Vec::new();
                    machine.rigid_tensions(pose, acc, &mut out);
                    out
                };
                let still = tensions(&unit(0, 0.0));
                let per_acc: Vec<Vec<f64>> = (0..axes.len()).map(|a| tensions(&unit(a, 1.0))).collect();
                for (k, c) in still.iter().enumerate() {
                    fixed.push((
                        per_acc.iter().map(|per_axis| per_axis[k] - c).collect(),
                        share * (highest - c).min(c - lowest),
                    ));
                }
            }
        }
        // The limits for a plan that runs the piece at the speed `v`: the torque of each motor at the speed it then turns at.
        let at_speed = |v: f64| {
            let acc = rows
                .iter()
                .map(|(row, hold, m)| (row.clone(), torque(*m, fast[*m] * v) - hold))
                .chain(fixed.iter().cloned())
                .collect();
            limits(piece, &[vel.clone(), acc, jerk.clone()])
        };
        // The speed the piece is run at is the one its own limit allows at that speed (the torque falls with the speed, so
        // the limit does not rise): between 0, where the torque is the most, and that limit, the fixed point by halving.
        let top = at_speed(0.0);
        if !top[0].is_finite() || top[0] <= 0.0 || at_speed(top[0])[0] >= top[0] * (1.0 - 1e-12) {
            return top;
        }
        let (mut low, mut high) = (0.0, top[0]);
        for _ in 0..40 {
            let mid = 0.5 * (low + high);
            if at_speed(mid)[0] >= mid { low = mid } else { high = mid }
        }
        // Where the limit steps down at the fixed point (a step in a curve), the speed is held below that step.
        let mut out = at_speed(low);
        out[0] = out[0].min(high);
        out
    }
}

// ---------------------------------------------------------------------------------------------
// Timing as fast as the motors allow, point by point.

/// Whether a piece of `length` under `limits` can be timed from the speed `v0` at its start to `v1` at its end: by
/// `piece_timing` with its top at the higher of the two, or (`joins`) by `curve_join`.
fn piece_fits(limits: &PieceLimits, length: f64, [v0, v1]: [f64; 2], cycle: f64, joins: bool) -> bool {
    let (hold, step) = (2.0 * cycle, cycle / STEPS_PER_CYCLE);
    piece_timing(limits, length, [v0, v1, v0.max(v1)], hold, step, 0.0).is_some()
        || joins && curve_join(limits, length, [v0, v1], hold, step).is_some()
}

/// The quickest timing of a piece from `v0` to `v1` (`piece_fits`): `piece_timing` at the highest top that fits, or
/// (`joins`) `curve_join` where that is quicker or the only one.
fn piece_knots(
    limits: &PieceLimits,
    length: f64,
    [v0, v1]: [f64; 2],
    cycle: f64,
    joins: bool,
) -> Result<Vec<[f64; 4]>, CommandError> {
    let (hold, step) = (2.0 * cycle, cycle / STEPS_PER_CYCLE);
    let timing = |top: f64, slack: f64| piece_timing(limits, length, [v0, v1, top], hold, step, slack);

    // The top speed: the highest that fits, up to the curve's highest. The runs are the same whatever the top until
    // they brake for it, so the higher top is the quicker; it fits while the runs reach it before they meet.
    // The tops that fit need not be one range from `low` (a speed curve with two humps and a dip between them: a top
    // between the dip and the lower hump does not fit). `highest_fitting_scan` looks at every range, on a grid.
    let low = v0.max(v1);
    let peak = timing(low, 0.0).map(|_| {
        let highest = limits.curve[0].iter().fold(low * low, |a: f64, b| a.max(*b)).sqrt();
        let top = highest_fitting_scan(low, highest, |top| timing(top, 0.0).is_some());
        // The look-ahead has made every piece fit; the slack is for a difference in the last bit.
        timing(top, 1e-9 * length)
    });
    let joined = if joins { curve_join(limits, length, [v0, v1], hold, step) } else { None };
    let duration = |knots: &Option<Vec<[f64; 4]>>| knots.as_ref().map_or(f64::INFINITY, |k| k[k.len() - 1][0]);
    let peak = peak.flatten();
    let quicker = if duration(&joined) < duration(&peak) { joined } else { peak };
    quicker.ok_or(CommandError { key: "error-path" })
}

/// The speed at the start of each piece and at the end of the last, at rest at both ends of the path, as fast as each
/// junction and the pieces beside it allow: `junction_speed` (the step of the axes' rates), what the speed curve of each
/// piece allows at the junction (its first or its last place, from where it can still slow down along the curve), and
/// the look-ahead of `timed` with `piece_fits`. A run from the junction into either piece has to keep below that piece's
/// speed curve (`follow` with no top), which caps the junction before the look-ahead. The look-ahead takes each speed as
/// fitting from the lower of a junction's speed and the next one's on, which holds where both are no faster than the
/// slowest place of their pieces; where the speeds that come out leave a piece that does not fit, the two junctions of
/// that piece are lowered to what they are with `joins` off and the look-ahead runs again, piece by piece, as long as
/// pieces are left that do not fit (at most once per piece; then the whole path as with `joins` off). With `joins` off,
/// `curve_join` is left out and a junction is passed no faster than the slowest place of either piece, as before 14
/// November (also for the comparison in the tests).
fn junction_speeds(axes: &[AxisInfo], geo: &[Geo], limits: &[PieceLimits], cycle: f64, joins: bool) -> Vec<f64> {
    let n = geo.len();
    let (hold, step) = (2.0 * cycle, cycle / STEPS_PER_CYCLE);
    let fits = |i: usize, v0: f64, v1: f64| piece_fits(&limits[i], geo[i].length(), [v0, v1], cycle, joins);
    let curve_end = |l: &PieceLimits, end: bool| l.curve[0][if end { l.curve[0].len() - 1 } else { 0 }].sqrt();
    // A run from the speed `v` at piece i's start (`backward`: its end) that follows its curve all along.
    let enters = |i: usize, v: f64, backward: bool| {
        follow(&limits[i], v, f64::INFINITY, [hold * v, geo[i].length()], backward, step)
    };
    let mut speed = vec![0.0; n + 1];
    for i in 1..n {
        // A piece too short for the steady cycles at both of its ends is passed slowly enough to have them.
        let short = geo[i - 1].length().min(geo[i].length()) / (2.0 * hold);
        let (before, after) = if joins {
            (curve_end(&limits[i - 1], true), curve_end(&limits[i], false))
        } else {
            (limits[i - 1].lowest, limits[i].lowest)
        };
        speed[i] = junction_speed(&geo[i - 1], &geo[i], axes, cycle).min(before).min(after).min(short);
        let slowest = limits[i - 1].lowest.min(limits[i].lowest);
        if joins && speed[i] > slowest {
            let ok = |v: f64| enters(i, v, false).is_some() && enters(i - 1, v, true).is_some();
            speed[i] = highest_fitting(slowest.min(speed[i]), speed[i], ok);
        }
    }
    let look_ahead = |speed: &mut Vec<f64>| {
        for i in (0..n).rev() {
            let after = speed[i + 1];
            speed[i] = largest(after.min(speed[i]), speed[i], |v| fits(i, v, after));
        }
        for i in 0..n {
            let before = speed[i];
            speed[i + 1] = largest(before.min(speed[i + 1]), speed[i + 1], |v| fits(i, before, v));
        }
    };
    look_ahead(&mut speed);
    if !joins {
        return speed;
    }
    // Per piece that does not fit, its two junctions as without the joins, where that is slower.
    let mut without: Option<Vec<f64>> = None;
    for _ in 0..n {
        let misfits: Vec<usize> = (0..n).filter(|&i| !fits(i, speed[i], speed[i + 1])).collect();
        if misfits.is_empty() {
            return speed;
        }
        let without = without.get_or_insert_with(|| junction_speeds(axes, geo, limits, cycle, false));
        for i in misfits {
            (speed[i], speed[i + 1]) = (speed[i].min(without[i]), speed[i + 1].min(without[i + 1]));
        }
        look_ahead(&mut speed);
    }
    junction_speeds(axes, geo, limits, cycle, false)
}

/// The places at which the time-optimal plan reads the rigid model are about this far apart along a piece (m), and on
/// a curve no more than `PLACE_TURN` of its turning (rad), at least `PLACES_LEAST` and at most `PLACES_MOST` of them
/// per piece. Between two places the bounds are taken as straight; where the direction turns by 0.02 rad they bend
/// away from that by about 0.02^2 / 8 = 5e-5 of themselves, within what the plan keeps back (`KEPT_BACK`).
const PLACE_SPACING: f64 = 2e-3;
const PLACE_TURN: f64 = 0.02;
const PLACES_LEAST: usize = 32;
const PLACES_MOST: usize = 1000;
/// The share of each torque and tension limit that the time-optimal plan keeps back, for what falls between its
/// places and the rounding of its steps.
const KEPT_BACK: f64 = 2e-4;
/// The share of each speed rating (a motor's maximum speed, a gearbox's input speed, a screw's speed) that the
/// time-optimal plan keeps back for the following of the loops: a plan at the motors' 420 rad/s ran them up to 420.66
/// rad/s (0.157 % over) on a belt gantry's cycle. This is the least `PlanLimits::speed_kept` has; `speed_kept_of`
/// raises it for a loop that follows less closely.
const SPEED_KEPT: f64 = 0.01;
/// The most `speed_kept_of` keeps back.
const SPEED_KEPT_MOST: f64 = 0.5;
/// Steps of the time-optimal plan's ramps per profile cycle.
const STEPS_PER_CYCLE: f64 = 4.0;
/// The step of the central differences by which the plan reads the motors' speed per speed along the path (m).
const TURN_STEP: f64 = 1e-6;
/// The most a motor may turn per distance along the path (rad per m, or per rad in joint space) before it is at a
/// singularity: a gearbox of 100 on an arm of 0.1 m turns 1e3, so this is far beyond any machine that moves. It is
/// the cap of `singular_turn`, which takes the motor's own bound.
const SINGULAR_TURN: f64 = 1e6;

/// The most a motor of top speed `top` (rad/s) may turn per distance along a piece of `length`: a plan takes at most
/// `PLAN_LONGEST` over the piece, so it crawls no slower than length / `PLAN_LONGEST`, and at that speed the motor,
/// held to `top`, turns at most top / (length / `PLAN_LONGEST`) per unit of distance; more is a singularity (the plan
/// would have to crawl below that). No more than `SINGULAR_TURN`.
fn singular_turn(top: f64, length: f64) -> f64 {
    SINGULAR_TURN.min(top * PLAN_LONGEST / length)
}
/// The longest a time-optimal plan may take (s): a path that crawls this slowly passes a singularity, or a pose where
/// the motors nearly cannot move the tool, and its poses (one per profile cycle, a million at 1 ms) would be unbounded.
const PLAN_LONGEST: f64 = 1000.0;
/// The step of the second differences by which the plan reads how the motors' speed per speed along the path changes
/// along it, for the torque that turns a gearbox's input (m, or rad on a path in joint space).
const BEND_STEP: f64 = 1e-4;
/// The share of the ceilings of acceleration that the speed curve a piece follows may use (`smoothed`), and the share of
/// the ramps' jerk its own jerk may use: the rest lets a run catch up with the curve and follow its bends.
const CURVE_ACCELERATION: f64 = 0.9;
const CURVE_JERK: f64 = 0.5;
/// How far a run with no top may get above the speed curve it follows (`follow`, for `curve_join`), as a share of the
/// curve's speed: a run that comes onto the curve at its ceiling of acceleration passes it by some 1e-4 before it
/// settles on it; one that starts faster than the curve lets it slow down passes it by far more. The plans' tests allow
/// the motors 0.1 % over their rated speed for the same rounding.
const CURVE_OVERSHOOT: f64 = 1e-3;
/// The most sweeps that lower the speed curve until its acceleration and jerk hold.
const CURVE_SWEEPS: usize = 300;
/// The speeds, evenly from zero to the curve's highest, at which the ceilings of acceleration are worked out
/// (`PieceLimits::most`): a run takes the ceilings of the lowest level at or above the speed it can reach.
const LEVELS: usize = 32;
/// The most steps of a run along a piece (`follow`): one that takes longer is held back by a ceiling near zero and
/// refused. 2^18 steps are 65 s at a profile cycle of 1 ms.
const RUN_STEPS: usize = 1 << 18;
/// The most points a plan may have: ten million, 2.8 hours at a planning cycle of 1 ms (160 MB of
/// six-axis poses).
pub(crate) const PLAN_POINTS_MOST: f64 = 1e7;

/// What bounds the speed v and the acceleration a along the path at one place of a piece (p', p'', p''': the pose's
/// derivatives by the distance along the path).
#[derive(Clone)]
struct Place {
    /// low <= c a + d v^2 + e <= high, as [c, d, e, low, high]: per motor its torque (c per acceleration, d per speed
    /// squared: the centripetal and Coriolis part, e the torque that holds the tool), per belt section its change of
    /// tension (e = 0).
    rows: Vec<[f64; 5]>,
    /// Per motor behind a lossy gearbox (the first rows; empty where no motor has one): the row [c, d, e] with eta of the
    /// load's torque (the load drives the motor) beside the 1 / eta of `rows` (the motor drives the load); `Place::against`
    /// says which holds against which bound.
    low: Vec<[f64; 3]>,
    /// Per motor (the first rows), how fast it turns per speed along the path (rad/m, signed): its row's low and high
    /// are then those of its curve (`curves`) at that speed, not the row's own (which are those at a standstill).
    turn: Vec<f64>,
    curves: Arc<[MotorCurve]>,
    /// Per motor the friction of the guides it drives (`Machine::rigid_friction`, `rigid_friction_rise`); empty where the
    /// machine tells none.
    guide: Vec<Friction>,
    /// Per row (after the motors' rows; none where empty) a part b v of its value that grows with the speed v along the
    /// path alone (a screw's speed): its value is then c a + b v + d v^2 + e (`Machine::rigid_checks`).
    speed: Vec<f64>,
    /// Per axis, 3 |p''| v |a| + |p'''| v^3 <= room as [3 |p''|, |p'''|, room]: the part of the axis jerk that speed and
    /// acceleration take on a curve. The rest of the jerk limit is for the ramps.
    bends: Vec<[f64; 3]>,
    /// The share of the curves' top speed the motors may turn at here: the place's own share kept back for the loops'
    /// following (`PlanLimits::kept_at`) against the one the curves are built with.
    scale: f64,
    /// The highest speed at which the place holds every row and bend without acceleration.
    top: f64,
    /// Per motor the torque beside its holding torque that the limits over the cycle leave it at a standstill
    /// (`PlanLimits::cycle`), and the speed V along the path towards which it falls as sqrt(1 - v / V). The least copper
    /// loss for a move's time: with the loss's price l the Hamiltonian 1 + l a^2 - 2 l a a + p v = 0 (p constant, l a the
    /// other costate) gives a^2 = (1 + p v) / l, so every move starts at the same a0 = 1 / sqrt(l), whatever its length,
    /// and its acceleration falls as sqrt(1 - v / V) (linearly in time: the speed is a parabola). From rest to rest over
    /// L that parabola lasts 4 V / a0 and covers 2 / 3 V of it, so V = sqrt(3 a0 L / 8). Empty where nothing binds.
    budget: Vec<f64>,
    peak: f64,
}
/// A motor's friction against the guides it drives at the speed w along the path,
/// f(w) = c + sum level exp(-(w / speed)^2) + b w, a [level, speed] per guide (`Machine::rigid_friction`,
/// `rigid_friction_rise`), and the speeds of its interior extremes, f'(w) = b - sum 2 level w / speed^2 exp(-(w / speed)^2) = 0.
#[derive(Clone, Debug, Default)]
struct Friction {
    c: f64,
    b: f64,
    rises: Vec<[f64; 2]>,
    turns: Vec<f64>,
}

impl Friction {
    /// The stationary speeds by bisection of every change of sign of f' on a grid 2 % apart from a thousandth of the
    /// least Stribeck speed to 6 times the largest (and from 0, where f' = b). Beyond that the rises' slopes are below
    /// e^-36 of theirs: f' is b there. Between grid points f' changes its sign at most once unless two extremes lie
    /// within 2 % of a speed, where f differs between them by a part in 10^5 of the rise.
    fn new(c: f64, b: f64, rises: Vec<[f64; 2]>) -> Self {
        let rises: Vec<[f64; 2]> = rises.into_iter().filter(|[level, speed]| *level != 0.0 && *speed > 0.0).collect();
        let slope = |w: f64| {
            b - rises
                .iter()
                .map(|[level, speed]| 2.0 * level * w / (speed * speed) * (-(w / speed).powi(2)).exp())
                .sum::<f64>()
        };
        let (least, most) = rises.iter().fold((f64::INFINITY, 0.0f64), |(lo, hi), r| (lo.min(r[1]), hi.max(r[1])));
        let mut grid = vec![0.0];
        let mut w = 1e-3 * least;
        while w < 6.0 * most {
            grid.push(w);
            w *= 1.02;
        }
        grid.push(6.0 * most);
        let mut turns = Vec::new();
        for pair in grid.windows(2).filter(|_| !rises.is_empty()) {
            let (mut lo, mut hi) = (pair[0], pair[1]);
            let (at_lo, at_hi) = (slope(lo), slope(hi));
            if at_hi == 0.0 {
                turns.push(hi);
            } else if at_lo * at_hi < 0.0 {
                for _ in 0..100 {
                    let mid = 0.5 * (lo + hi);
                    if (slope(mid) > 0.0) == (at_lo > 0.0) { lo = mid } else { hi = mid }
                }
                turns.push(0.5 * (lo + hi));
            }
        }
        Self { c, b, rises, turns }
    }

    fn at(&self, w: f64) -> f64 {
        self.c + self.b * w + self.rises.iter().map(|[level, speed]| level * (-(w / speed).powi(2)).exp()).sum::<f64>()
    }

    /// The least and the most of f over the speeds from 0 to `v`, and of 0 (the torque it gives at a standstill): at the
    /// ends or at a stationary speed below v.
    fn range(&self, v: f64) -> (f64, f64) {
        let inner = self.turns.iter().copied().filter(|&w| w < v);
        [0.0, v].into_iter().chain(inner).map(|w| self.at(w)).fold((0.0, 0.0), |(lo, hi), f| (lo.min(f), hi.max(f)))
    }
}

#[cfg(test)]
mod friction_range_tests {
    use super::Friction;

    fn range([c, b, level, speed]: [f64; 4], v: f64) -> (f64, f64) {
        Friction::new(c, b, vec![[level, speed]]).range(v)
    }

    /// Without a rise [c, b] give the ends and 0: c = 1, b = -2 at v = 0.3: f runs from 1 to 0.4, with 0 below: (0, 1).
    /// With a rise 0.5 over speed 0.1 and b = 0: the friction at a standstill is 1.5 and falls to 1 + 0.5 e^-9 at 0.3.
    /// With level 1, speed 1, b = 0.5 the friction first rises (f' = b > 0 at 0) to a maximum where t e^(-t^2) = 0.25, the
    /// smaller root t = 0.2685 (found by Newton below), which beats the standstill value: f = 0 + e^(-t^2) + 0.5 t.
    #[test]
    fn the_friction_range_has_its_ends_and_its_interior_extremes() {
        assert_eq!(range([1.0, -2.0, 0.0, 1.0], 0.3), (0.0, 1.0));
        let (least, most) = range([1.0, 0.0, 0.5, 0.1], 0.3);
        assert!((most - 1.5).abs() < 1e-12 && least == 0.0, "{least} {most}");
        let mut t: f64 = 0.27;
        for _ in 0..20 {
            let (g, dg) = (t * (-t * t).exp() - 0.25, (1.0 - 2.0 * t * t) * (-t * t).exp());
            t -= g / dg;
        }
        let top = (-t * t).exp() + 0.5 * t;
        assert!(top > 1.0 && (t - 0.2685).abs() < 1e-3, "{t} {top}");
        // (At v = 2 the end, e^-4 + 1, is below that maximum; the second root, t = 1.28, is a minimum.)
        let (_, most) = range([0.0, 0.5, 1.0, 1.0], 2.0);
        assert!((most - top).abs() < 1e-9, "{most} against {top}");
        // Not reached below the speed: v = 0.1 stops before t = 0.2685.
        let (_, most) = range([0.0, 0.5, 1.0, 1.0], 0.1);
        assert!((most - (1.0_f64.max((-0.01_f64).exp() + 0.05))).abs() < 1e-12, "{most}");
    }

    /// Two guides on one motor with Stribeck speeds 10 apart and rises of opposite sign (a motor driving two axes that
    /// turn against each other): c = 0.2, b = 0.3, rises 1 over 0.01 and -0.6 over 0.1. Against the extremes of f sampled
    /// at a million speeds up to v = 0.5 (each within its sampling step's |f'| dw < 1e-9 of the true one).
    #[test]
    fn two_rises_have_the_extremes_of_their_sum() {
        let friction = Friction::new(0.2, 0.3, vec![[1.0, 0.01], [-0.6, 0.1]]);
        let v = 0.5;
        let samples = 1_000_000;
        let (mut lo, mut hi) = (0.0f64, f64::NEG_INFINITY);
        for k in 0..=samples {
            let f = friction.at(v * k as f64 / samples as f64);
            (lo, hi) = (lo.min(f), hi.max(f));
        }
        let (least, most) = friction.range(v);
        assert!((least - lo).abs() < 1e-9 && (most - hi).abs() < 1e-9, "({least}, {most}) against ({lo}, {hi})");
        // The minimum lies inside, below both ends.
        assert!(friction.turns.iter().any(|&w| friction.at(w) < friction.at(v).min(friction.at(0.0)) - 1e-3), "{lo}");
    }
}

impl Place {
    /// The low and high of row `i` at the speed `v` along the path, and at every speed below it.
    fn bounds(&self, i: usize, v: f64) -> (f64, f64) {
        match self.turn.get(i) {
            Some(turn) => {
                // Beyond the place's own ceiling no room (the curve's own end is where its table ends).
                if (turn * v).abs() > self.scale * self.curves[i].max_speed() * (1.0 - 1e-12) {
                    return (f64::INFINITY, f64::NEG_INFINITY);
                }
                let (low, high) = self.curves[i].range(turn * v);
                // The guides' friction takes its torque off the room on its side, at its most over the speeds up to v
                // (from none at a standstill).
                let (least, most) = self.guide.get(i).map_or((0.0, 0.0), |g| g.range(v));
                let (low, high) = (low - least, high - most);
                match self.budget.get(i) {
                    Some(budget) if budget.is_finite() => {
                        // The last of the ceilings' speed levels keeps what the parabola has at its start, not nothing.
                        let room = budget * (1.0 - v / self.peak).max(1.0 / LEVELS as f64).sqrt();
                        let (e, back) = (self.rows[i][2], self.low.get(i).map_or(self.rows[i][2], |l| l[2]));
                        (low.max(e.min(back) - room), high.min(e.max(back) + room))
                    }
                    _ => (low, high),
                }
            }
            None => {
                // The part b v takes its room off its side, at its most over the speeds up to v, as the friction above.
                let b = self.speed.get(i).copied().unwrap_or(0.0) * v;
                (self.rows[i][3] - b.min(0.0), self.rows[i][4] - b.max(0.0))
            }
        }
    }

    /// Row `i`'s forms [c, d, e], each with whether it holds against the high and the low bound. Behind a lossy gearbox the
    /// motor gives I alpha + (T - I alpha) / eta where the load's torque T - I alpha turns the way the motor turns (it
    /// drives the load), I alpha + eta (T - I alpha) where against it (the load drives the motor): for a motor that turns
    /// forwards along the path that is the larger of the two forms, for one that turns backwards the smaller. So the eta
    /// form holds against both bounds, and the 1 / eta form against the high bound where the motor turns forwards, the low
    /// where backwards (both where it stands), whichever sign the load's torque has, the rotor's I alpha too.
    fn against(&self, i: usize) -> [([f64; 3], bool, bool); 2] {
        let [c, d, e, ..] = self.rows[i];
        match self.low.get(i) {
            Some(&eta) => {
                let turn = self.turn.get(i).copied().unwrap_or(0.0);
                [([c, d, e], turn >= 0.0, turn <= 0.0), (eta, true, true)]
            }
            None => [([c, d, e], true, true), ([c, d, e], false, false)],
        }
    }

    /// Whether row `i` holds at the speed `v` along the path without acceleration, each of its forms against its bounds.
    fn holds(&self, i: usize, v: f64) -> bool {
        let (low, high) = self.bounds(i, v);
        self.against(i).iter().all(|([_, d, e], vs_high, vs_low)| {
            (!vs_high || d * v * v + e <= high) && (!vs_low || d * v * v + e >= low)
        })
    }

    /// Lowers the top to the highest speed at which the motors' rows and the rows with a part that grows with the speed
    /// hold (what `piece_places` works out in closed form for the others), by halving: their bounds do not widen with it.
    fn lower_top(&mut self) {
        let holds = |v: f64| {
            let growing = |i: usize| i < self.turn.len() || self.speed[i] != 0.0;
            (0..self.rows.len()).filter(|&i| growing(i)).all(|i| self.holds(i, v))
        };
        if self.top.is_finite() && !holds(self.top) {
            let (mut slow, mut fast) = (0.0, self.top);
            for _ in 0..60 {
                let v = 0.5 * (slow + fast);
                if holds(v) { slow = v } else { fast = v }
            }
            self.top = slow;
        }
    }

    /// The most acceleration (`sign` 1) or deceleration (-1) along the path that holds every row and bend here at
    /// every speed from zero to `top`. Rows are linear in v^2, so the two ends of that range are the worst, against
    /// bounds that do not widen with the speed (a motor's curve), so those at `top`; the bends get tighter with the
    /// speed, so `top` is. A row's form that grows with the acceleration meets its high bound, one that falls its low
    /// bound (`against`).
    fn most(&self, top: f64, sign: f64) -> f64 {
        self.most_each_way(top)[if sign > 0.0 { 0 } else { 1 }]
    }

    /// `most` of both signs, the acceleration first.
    fn most_each_way(&self, top: f64) -> [f64; 2] {
        let (x, mut out) = (top * top, [f64::INFINITY; 2]);
        for i in 0..self.rows.len() {
            let (low, high) = self.bounds(i, top);
            for ([c, d, e], vs_high, vs_low) in self.against(i) {
                if c == 0.0 {
                    continue;
                }
                let up = if c > 0.0 { 0 } else { 1 };
                if vs_high {
                    out[up] = out[up].min((high - e).min(high - (d * x + e)) / c.abs());
                }
                if vs_low {
                    out[1 - up] = out[1 - up].min((e - low).min(d * x + e - low) / c.abs());
                }
            }
        }
        for [p2, p3, room] in self.bends.iter().filter(|b| b[0] > 0.0 && top > 0.0) {
            let most = (room - p3 * top.powi(3)) / (p2 * top);
            out = out.map(|o| o.min(most));
        }
        out.map(|o| o.max(0.0))
    }
}

/// A piece as the time-optimal plan sees it: its places, evenly spaced by `spacing` from its start to its end, the
/// jerk along the path its ramps may use, the lowest of the places' speeds without acceleration, and for a run from
/// the start ([0]) and one from the end ([1]), each by the distance from where it starts: the speed curve it follows
/// (`smoothed`, as squared speeds at the places) and, per speed level (`level` apart, `LEVELS` of them), the most
/// acceleration and deceleration of the run at each place at speeds up to that level (`ceiling`), as
/// most[run][acceleration or deceleration][level][place].
struct PieceLimits {
    places: Vec<Place>,
    spacing: f64,
    jerk: f64,
    lowest: f64,
    curve: [Vec<f64>; 2],
    /// Per run, the lowest of the curve over 2^i places from each place on, as lowest_ahead[run][i][place].
    lowest_ahead: [Vec<Vec<f64>>; 2],
    level: f64,
    most: [[Vec<Vec<f64>>; 2]; 2],
}

impl PieceLimits {
    /// The speed level whose ceilings hold up to the speed `v`.
    fn level_of(&self, v: f64) -> usize {
        ((v / self.level).ceil() as usize).clamp(1, LEVELS) - 1
    }

    /// The lowest squared speed of a run's curve between the distances `from` and `to` (by the places around them).
    fn lowest_between(&self, backward: bool, from: f64, to: f64) -> f64 {
        let table = &self.lowest_ahead[backward as usize];
        let last = table[0].len() - 1;
        let (i, j) = (((from / self.spacing) as usize).min(last), ((to / self.spacing).ceil() as usize).min(last));
        let (i, j) = (i.min(j), i.max(j));
        let size = (usize::BITS - 1 - (j - i + 1).leading_zeros()) as usize;
        table[size][i].min(table[size][j + 1 - (1 << size)])
    }
}

/// The lowest of `values` over 2^i entries from each entry on, for i from 0 while 2^i fits: a range's lowest is then the
/// lower of two overlapping such spans.
fn lowest_ahead(values: &[f64]) -> Vec<Vec<f64>> {
    let mut table = vec![values.to_vec()];
    while 2 << (table.len() - 1) <= values.len() {
        let (half, last) = (1 << (table.len() - 1), &table[table.len() - 1]);
        let next = (0..=values.len() - 2 * half).map(|k| last[k].min(last[k + half])).collect();
        table.push(next);
    }
    table
}

/// The speed curve a piece follows from below, as squared speeds x at its places: no place's top exceeded, the
/// acceleration along it (x' / 2) within `CURVE_ACCELERATION` of the places' ceilings (`Place::most`, at speeds up to
/// the curve's), and its jerk (v times the change of that acceleration per distance, so |x''| <= 2 j / v) within
/// `CURVE_JERK` of the ramps' jerk. It starts at the places' tops (infinite ones at the highest finite) and is only ever
/// lowered, in sweeps forwards and backwards: a rise or a fall too steep lowers its upper end; a peak too sharp is
/// lowered onto the bound; at a dip too sharp the higher of its two sides is lowered, then both. So it never falls below
/// its lowest place's top, which is also why the end speeds a piece is planned with (no more than that,
/// `timed_by_motors`) are always below it.
///
/// shortcut: the sweeps stop once one changes the curve by no more than 1e-7 of its highest, or after `CURVE_SWEEPS`
/// (a sharp dip converges slowly, by about 1 % a sweep); what is left of a bend too sharp is far within the jerk the runs
/// keep beside the curve's. Solve the bends directly (a parabola in x around each dip) if a machine's dips need more.
fn smoothed(places: &[Place], spacing: f64, jerk: f64, highest: f64) -> Vec<f64> {
    let n = places.len();
    let mut x: Vec<f64> = places.iter().map(|p| p.top.min(highest).powi(2)).collect();
    let most = |k: usize, x: f64, sign: f64| CURVE_ACCELERATION * places[k].most(x.sqrt(), sign);
    let bend = 2.0 * CURVE_JERK * jerk * spacing * spacing;
    let bend_at = |x: &mut Vec<f64>, k: usize| {
        let (c, d2) = (bend / x[k].sqrt(), x[k - 1] + x[k + 1] - 2.0 * x[k]);
        if d2 < -c {
            x[k] = 0.5 * (x[k - 1] + x[k + 1] + c);
        } else if d2 > c {
            let (high, low) = if x[k - 1] > x[k + 1] { (k - 1, k + 1) } else { (k + 1, k - 1) };
            let mut excess = d2 - c;
            let first = excess.min(x[high] - x[low]);
            (x[high], excess) = (x[high] - first, excess - first);
            x[k - 1] -= 0.5 * excess;
            x[k + 1] -= 0.5 * excess;
        }
    };
    for _ in 0..CURVE_SWEEPS {
        let before = x.clone();
        for k in 0..n - 1 {
            let rise = most(k, x[k + 1], 1.0).min(most(k + 1, x[k + 1], 1.0));
            x[k + 1] = x[k + 1].min(x[k] + 2.0 * spacing * rise);
            if k > 0 {
                bend_at(&mut x, k);
            }
        }
        for k in (0..n - 1).rev() {
            let fall = most(k, x[k], -1.0).min(most(k + 1, x[k], -1.0));
            x[k] = x[k].min(x[k + 1] + 2.0 * spacing * fall);
            if k + 2 < n {
                bend_at(&mut x, k + 1);
            }
        }
        let top = x.iter().fold(0.0, |a: f64, b| a.max(*b));
        if x.iter().zip(&before).all(|(now, then)| then - now <= 1e-7 * top) {
            break;
        }
    }
    x
}

/// The most acceleration of a run or the most it slows down at each place, by the distance from where the run starts:
/// `most`, the places' own (`Place::most`) at speeds up to the run's `curve` there and up to `cap`, lowered ahead of where
/// it falls by the jerk times the least time between two places (their spacing over that speed), so that the acceleration
/// can follow it. Between places it is taken as straight (`ceiling_at`), within what the plan keeps back (`KEPT_BACK`).
fn ceiling(mut most: Vec<f64>, curve: &[f64], spacing: f64, jerk: f64, cap: f64) -> Vec<f64> {
    let speed: Vec<f64> = curve.iter().map(|x| x.sqrt().min(cap)).collect();
    for k in (0..most.len() - 1).rev() {
        most[k] = most[k].min(most[k + 1] + jerk * spacing / speed[k].max(speed[k + 1]));
    }
    most
}

/// The share of its axes' jerk a curved piece's ramps may use: what the bends 3 |p''| v a + |p'''| v^3 leave of an axis's
/// limit at the piece's own ceilings of speed and acceleration (the axes' limits along the path), at least 0.4 (as `curved`
/// shares it out), so a slight curve keeps nearly all of it. `derivatives`: the pose and its three derivatives per place.
fn ramp_share(axes: &[AxisInfo], derivatives: &[[Vec<f64>; 4]]) -> f64 {
    let ceiling = |most: fn(&AxisInfo) -> f64| {
        derivatives
            .iter()
            .flat_map(|[_, d1, ..]| axes.iter().zip(d1).map(move |(a, d)| most(a) / d.abs()))
            .fold(f64::INFINITY, f64::min)
    };
    let (v, a) = (ceiling(|a| a.max_vel), ceiling(|a| a.max_acc));
    let used = derivatives
        .iter()
        .flat_map(|[_, _, d2, d3]| {
            axes.iter()
                .enumerate()
                .map(move |(i, ax)| (3.0 * d2[i].abs() * v * a + d3[i].abs() * v.powi(3)) / ax.max_jerk)
        })
        .fold(0.0, f64::max);
    if used.is_finite() { (1.0 - used).clamp(0.4, 1.0) } else { 0.4 }
}

/// The places of a piece and what bounds the time-optimal plan at each (see `plan_time_optimal`). Refused where the
/// torque that holds the tool (at a motor or a gearbox), the belt's holding tension or a guide's load at rest leaves no
/// room, or where the piece turns no motor.
fn piece_places(
    machine: &dyn Machine,
    curves: &Arc<[MotorCurve]>,
    limits: &PlanLimits,
    geo: &Geo,
    cycle: f64,
) -> Result<(Vec<Place>, f64, f64), CommandError> {
    let (reserve, [lowest, highest, share]) = (limits.reserve, limits.tension);
    let gearbox = |m: usize| limits.gearbox.get(m).copied().flatten();
    let (axes, motors, length) = (machine.axes(), machine.motors().len(), geo.length());
    // The tightest curvature, so that on a tight curve the places are no more than `PLACE_TURN` of its turning apart.
    let tightest = match geo {
        Geo::Line { .. } | Geo::Slerp { .. } => 0.0,
        Geo::Arc { radius, .. } | Geo::Arc3 { radius, .. } => 1.0 / radius,
        Geo::Clothoid { k0, k1, .. } => k0.abs().max(k1.abs()),
        Geo::Spline { tightest, .. } => *tightest,
        Geo::Carried { arc, length, .. } => {
            let Geo::Arc3 { radius, length: on_arc, .. } = **arc else { unreachable!("a carried piece is an arc") };
            (on_arc / length).powi(2) / radius
        }
    };
    let count =
        ((length / PLACE_SPACING).max(tightest * length / PLACE_TURN).ceil() as usize).clamp(PLACES_LEAST, PLACES_MOST);
    let spacing = length / count as f64;
    // The pose and its derivatives by distance; the third from the second by central differences within the piece.
    let h = spacing / 4.0;
    let derivatives: Vec<[Vec<f64>; 4]> = (0..=count)
        .map(|k| {
            let s = if k == count { length } else { k as f64 * spacing };
            let [pose, d1, d2] = geo.at(s);
            let (behind, ahead) = ((s - h).max(0.0), (s + h).min(length));
            let d3 = geo.at(ahead)[2].iter().zip(&geo.at(behind)[2]).map(|(a, b)| (a - b) / (ahead - behind)).collect();
            [pose, d1, d2, d3]
        })
        .collect();
    // The ramps' jerk along the path: on a line all of the axes' jerk limits; on a curve what its bends leave, 0.4 at least, as `curved` shares
    // it out, and the bends get the rest. A turning slerp bends its rotation vector a little (and its differences
    // add rounding): an axis of it that bends keeps 0.6 of its jerk limit for that, or the bend would stop the piece.
    let slerp = matches!(geo, Geo::Slerp { .. });
    let bends = |i: usize| slerp && derivatives.iter().any(|[_, _, d2, _]| d2[i] != 0.0);
    let along = derivatives
        .iter()
        .flat_map(|[_, d1, ..]| {
            axes.iter().zip(d1).enumerate().map(|(i, (a, d))| if bends(i) { 0.4 } else { 1.0 } * a.max_jerk / d.abs())
        })
        .fold(f64::INFINITY, f64::min);
    // A curve's ramps get what its bends leave (`ramp_share`); the bends' rows below take the rest of each axis's limit
    // whatever the share, so the limits hold with any share.
    let ramps = if matches!(geo, Geo::Line { .. } | Geo::Slerp { .. }) { 1.0 } else { ramp_share(axes, &derivatives) };
    let jerk = ramps * along;
    // What each motor gives at a standstill, either way: the bounds of its row, and what holds the tool.
    let torque: Vec<f64> = curves.iter().map(|c| c.motoring[0].min(c.braking[0])).collect();
    let zero = vec![0.0; axes.len()];
    let checks = machine.rating_checks();
    let mut places = Vec::new();
    for [pose, d1, d2, d3] in &derivatives {
        // The share of the speed ratings kept back here, and what the speed ceiling is of the curves' (`PlanLimits::kept_at`).
        let kept = limits.kept_at_reserve(machine, pose, limits.reserve / limits.margin);
        let scale = (1.0 - kept) / (1.0 - limits.curve_kept());
        let torques = |vel: &[f64], acc: &[f64]| {
            let mut out = vec![0.0; motors];
            machine.feedforward_torque_moving(pose, vel, acc, &mut out);
            out
        };
        // At the speed v and the acceleration a along the path the tool moves at v p' and accelerates at a p' + v^2 p''.
        let (hold, per_acc, per_speed) = (torques(&zero, &zero), torques(&zero, d1), torques(d1, d2));
        // The motors' angles a distance h along the path, to second order: pose + h p' + h^2 / 2 p''.
        let angles = |h: f64| {
            let mut out = vec![0.0; motors];
            let moved: Vec<f64> =
                pose.iter().zip(d1).zip(d2).map(|((p, d1), d2)| p + h * d1 + 0.5 * h * h * d2).collect();
            machine.inverse(&moved, &mut out);
            out
        };
        let (ahead, behind) = (angles(TURN_STEP), angles(-TURN_STEP));
        // Near a singularity (or where the inverse finds no pose) a motor turns without bound per distance along the
        // path, and the plan would crawl or, with the rows not finite, run unbounded: refused.
        let bounded = |v: &[f64]| v.iter().all(|x| x.is_finite());
        if ![&hold, &per_acc, &per_speed, &ahead, &behind].iter().all(|v| bounded(v))
            || ahead
                .iter()
                .zip(&behind)
                .zip(curves.iter())
                .any(|((a, b), curve)| (a - b).abs() > 2.0 * TURN_STEP * singular_turn(curve.max_speed(), length))
        {
            return Err(CommandError { key: "error-path-singular" });
        }
        if hold.iter().zip(&torque).any(|(t, most)| t.abs() >= *most) {
            return Err(CommandError { key: "error-path-torque" });
        }
        let mut rows: Vec<[f64; 5]> = (0..motors)
            .map(|m| [per_acc[m] - hold[m], per_speed[m] - hold[m], hold[m], -torque[m], torque[m]])
            .collect();
        // The speeds 1 and 2 along the path: the tool at v p' and p'' v^2 (and the same twice over, four times the second).
        let (twice, four): (Vec<f64>, Vec<f64>) =
            (d1.iter().map(|x| 2.0 * x).collect(), d2.iter().map(|x| 4.0 * x).collect());
        // Per row after the motors' rows, the part b v of its value that grows with the speed alone (see `Place::speed`).
        let mut speed = vec![0.0; motors];
        if lowest.is_finite() || highest.is_finite() {
            // The tension at the speed too (a delta's carriages accelerate with the speed): c a + b v + d v^2 as the
            // checks below, read at rest, at the acceleration 1 and at the speeds 1 and 2 along the path.
            let tensions = |vel: &[f64], acc: &[f64]| {
                let mut out = Vec::new();
                machine.rigid_tensions_moving(pose, vel, acc, &mut out);
                out
            };
            let (still, per_acc, once, fast) =
                (tensions(&zero, &zero), tensions(&zero, d1), tensions(d1, d2), tensions(&twice, &four));
            for k in 0..still.len() {
                let room = (1.0 - KEPT_BACK) * share * (highest - still[k]).min(still[k] - lowest);
                if !(room > 0.0) {
                    return Err(CommandError { key: "error-path-tension" });
                }
                let d = 0.5 * (fast[k] - 2.0 * once[k] + still[k]);
                // The same room on both sides: the belt's vibration after a change of tension swings as far the
                // other way (see `plan_time_optimal`).
                rows.push([per_acc[k] - still[k], d, 0.0, -room, room]);
                speed.push(once[k] - still[k] - d);
            }
        }
        // Per motor its row with eta of the load's torque (`Place::low`): the same as its row but behind a lossy gearbox.
        let mut low: Vec<[f64; 3]> = rows[..motors].iter().map(|[c, d, e, ..]| [*c, *d, *e]).collect();
        if (0..motors).any(|m| gearbox(m).is_some()) {
            // The output torque ratio (T - I alpha), alpha = theta' a + theta'' v^2 the input's angular acceleration: the
            // torque the load takes, whatever the gearbox loses. What it loses the motor gives on top: the rigid model's
            // motor torque is I alpha + (T - I alpha), and with the efficiency eta the motor gives I alpha + (T - I alpha)
            // / eta while it drives the load, I alpha + (T - I alpha) eta while the load drives it (`Place::against` says
            // which form holds against which bound): a motor that brakes the load gives eta of what the load's
            // deceleration asks, not 1 / eta of it.
            let (far, here, back) = (angles(BEND_STEP), angles(0.0), angles(-BEND_STEP));
            for m in (0..motors).filter_map(|m| Some((m, gearbox(m)?))).collect::<Vec<_>>() {
                let (m, [ratio, inertia, rated, efficiency]) = m;
                let turn = (ahead[m] - behind[m]) / (2.0 * TURN_STEP);
                let bend = (far[m] - 2.0 * here[m] + back[m]) / (BEND_STEP * BEND_STEP);
                let [c, d, e, ..] = rows[m];
                let (c_load, d_load) = (c - inertia * turn, d - inertia * bend);
                (rows[m][0], rows[m][1], rows[m][2]) =
                    (inertia * turn + c_load / efficiency, inertia * bend + d_load / efficiency, e / efficiency);
                low[m] = [inertia * turn + c_load * efficiency, inertia * bend + d_load * efficiency, e * efficiency];
                // Holding while it starts to turn: the load's torque drives the motor where it turns the other way.
                if (if e * turn >= 0.0 { e / efficiency } else { e * efficiency }).abs() >= torque[m] {
                    return Err(CommandError { key: "error-path-torque" });
                }
                if rated.is_finite() {
                    let room = (1.0 - KEPT_BACK) * reserve * rated;
                    if (ratio * e).abs() >= room {
                        return Err(CommandError { key: "error-path-torque" });
                    }
                    rows.push([ratio * c_load, ratio * d_load, ratio * e, -room, room]);
                }
            }
        }
        if limits.guide.is_finite() {
            // Each guide's load is its load at rest plus the size of a part linear in the tool's acceleration, within
            // `reserve` of the rating, as the motors' torques are within `reserve` of theirs: the rest is for what the
            // rigid model leaves out (the frame's and the belt's vibration, the friction the rows do not see).
            let loads = |acc: &[f64]| {
                let mut out = Vec::new();
                machine.rigid_guide_loads(pose, acc, &mut out);
                out
            };
            let (still, per_acc, per_speed) = (loads(&zero), loads(d1), loads(d2));
            for k in 0..still.len() {
                let room = (1.0 - KEPT_BACK) * reserve * limits.guide - still[k][0];
                if !(room > 0.0) {
                    return Err(CommandError { key: "error-path-guide" });
                }
                rows.push([per_acc[k][1] - still[k][1], per_speed[k][1] - still[k][1], 0.0, -room, room]);
            }
        }
        // The machine's own parts (`Machine::rigid_checks`), each within its check's limit: a value read at rest, at the
        // acceleration 1 and at the speeds 1 and 2 along the path gives c a + b v + d v^2 + e. One that grows with the
        // acceleration keeps `reserve` of its limit, as the torques do; a speed alone, the margin's share less
        // `speed_kept`; a limit of the plan itself, the margin's share. One that bends upwards over the acceleration (a loss
        // goes with the force squared) has a row for speeding up and one for braking, each by its chord to where it meets
        // its room, and so over v^2 on a bend: between the chords it lies under them.
        speed.resize(rows.len(), 0.0);
        if !checks.is_empty() {
            let values = |vel: &[f64], acc: &[f64]| {
                let mut out = Vec::new();
                machine.rigid_checks(pose, vel, acc, &mut out);
                out
            };
            let (still, per_acc, once, fast) =
                (values(&zero, &zero), values(&zero, d1), values(d1, d2), values(&twice, &four));
            for (k, check) in checks.iter().enumerate().take(still.len()) {
                let e = still[k];
                // A life is judged over the whole cycle (`control::cycle`), not at a place.
                if check.life || !e.is_finite() {
                    continue;
                }
                let (c, d) = (per_acc[k] - e, 0.5 * (fast[k] - 2.0 * once[k] + e));
                // A limit of the plan itself (`plan.` signals: the flange's spin) is judged on the planned motion, which the
                // rigid model gives exactly: the margin's share, no reserve for what the model leaves out. Less, where it
                // grows with the acceleration, what the controller's cubics between the plan's points add above the most
                // acceleration of the motion they pass through: where a ramp of jerk J ends in a plateau, the C2 spline
                // overshoots it by up to 0.0850 J h (h the cycle), the Hermite cubic by 0.138 J h with the five-point
                // slopes and 2/3 J h with the neighbours' (which it takes next to the trajectory's ends), worked out over
                // every phase of the points against the ramp's end; at a peak of acceleration less. The
                // axes' jerk is the ramps' along p' and the bends' (each axis's limit less the ramps' share, where the
                // piece bends that axis).
                let plan = check.signal.starts_with("plan.");
                let share = if plan {
                    limits.margin
                } else if c != 0.0 {
                    reserve
                } else {
                    limits.margin * (1.0 - kept)
                };
                let cubics = if plan && c != 0.0 {
                    let bent: f64 = (0..axes.len())
                        .filter(|&i| d2[i] != 0.0 || d3[i] != 0.0)
                        .map(|i| {
                            let unit: Vec<f64> = (0..axes.len()).map(|k| if k == i { 1.0 } else { 0.0 }).collect();
                            (values(&zero, &unit)[k] - e).abs() * (axes[i].max_jerk - jerk * d1[i].abs()).max(0.0)
                        })
                        .sum();
                    let overshoot = if limits.hermite { 2.0 / 3.0 } else { 0.0851 };
                    overshoot * cycle * (c.abs() * jerk + bent)
                } else {
                    0.0
                };
                let room = (1.0 - KEPT_BACK) * share * check.limit - cubics;
                if !(e.abs() < room) {
                    return Err(CommandError { key: "error-path-rating" });
                }
                let bent = |f: &dyn Fn(f64) -> f64| (f(2.0) - 2.0 * f(1.0) + e).abs() > 1e-6 * check.limit;
                let at = |a: f64| values(&zero, &d1.iter().map(|x| a * x).collect::<Vec<_>>())[k];
                if !plan && bent(&at) {
                    // The slope of the chord: from its value at rest to its room, or flat where it never gets there.
                    let chord = |f: &dyn Fn(f64) -> f64| {
                        let (mut under, mut over) = (0.0, 1.0);
                        while f(over).abs() < room {
                            (under, over) = (over, 2.0 * over);
                            if over > 1e9 {
                                return 0.0;
                            }
                        }
                        for _ in 0..30 {
                            let middle = 0.5 * (under + over);
                            *(if f(middle).abs() < room { &mut under } else { &mut over }) = middle;
                        }
                        (room - e.abs()) / over
                    };
                    let bend = |x: f64| values(&zero, &d2.iter().map(|d| x * d).collect::<Vec<_>>())[k];
                    let d = if d2.iter().any(|x| *x != 0.0) { chord(&bend).max(d) } else { d };
                    for c in [chord(&at), -chord(&|a| at(-a))] {
                        rows.push([c, d, e.abs(), -f64::INFINITY, room]);
                        speed.push(once[k] - e - 0.5 * (fast[k] - 2.0 * once[k] + e));
                    }
                    continue;
                }
                rows.push([c, d, e, -room, room]);
                speed.push(once[k] - e - d);
            }
        }
        let bends: Vec<[f64; 3]> = axes
            .iter()
            .enumerate()
            .map(|(i, a)| [3.0 * d2[i].abs(), d3[i].abs(), a.max_jerk - jerk * d1[i].abs()])
            .collect();
        // The highest speed squared: each motor at its maximum speed, each row and bend without acceleration; the rows
        // of fixed bounds and the bends directly, then the motors' rows against their curves, which do not widen with
        // the speed, by halving.
        let turn: Vec<f64> = (0..motors).map(|m| (ahead[m] - behind[m]) / (2.0 * TURN_STEP)).collect();
        let mut x =
            (0..motors).map(|m| (scale * curves[m].max_speed() / turn[m].abs()).powi(2)).fold(f64::INFINITY, f64::min);
        for [_, d, e, low, high] in rows[motors..].iter().filter(|r| r[1] != 0.0) {
            x = x.min(if *d > 0.0 { (high - e) / d } else { (e - low) / -d });
        }
        for [_, p3, room] in bends.iter().filter(|b| b[1] > 0.0) {
            x = x.min((room / p3).max(0.0).powf(2.0 / 3.0));
        }
        let (mut plain, mut rise) = (Vec::new(), Vec::new());
        machine.rigid_friction(pose, d1, &mut plain);
        machine.rigid_friction_rise(pose, d1, &mut rise);
        // Behind a lossy gearbox the motor gives the friction's torque over the efficiency (as the load's, above). Friction
        // does help a motor that brakes, but not at a standstill, and the bounds hold at every speed up to v (`Place::bounds`).
        let guide: Vec<Friction> = plain
            .iter()
            .enumerate()
            .map(|(m, [c, b])| {
                let over = gearbox(m).map_or(1.0, |[.., efficiency]| 1.0 / efficiency);
                let rises = rise.get(m).map_or(Vec::new(), |r| r.iter().map(|[l, s]| [l * over, *s]).collect());
                Friction::new(c * over, b * over, rises)
            })
            .collect();
        let (top, curves) = (x.sqrt(), curves.clone());
        let mut place =
            Place { rows, low, turn, curves, guide, speed, bends, scale, top, budget: Vec::new(), peak: f64::INFINITY };
        // A motor that turns here and has to hold the tool against more than its curve less its friction leaves no room.
        if (0..motors).any(|m| place.turn[m] != 0.0 && !place.holds(m, 0.0)) {
            return Err(CommandError { key: "error-path-torque" });
        }
        place.lower_top();
        places.push(place);
    }
    Ok((places, spacing, jerk))
}

/// A piece's `PieceLimits` from its places, `spacing` apart, and the jerk along the path its ramps may use.
fn piece_limits_of(places: Vec<Place>, spacing: f64, jerk: f64) -> Result<PieceLimits, CommandError> {
    let lowest = places.iter().map(|p| p.top).fold(f64::INFINITY, f64::min);
    // A piece that turns no motor has no speed limit: refused as the per-piece limits refuse it.
    if !(lowest.is_finite() && lowest > 0.0 && jerk.is_finite() && jerk > 0.0) {
        return Err(CommandError { key: "error-path-torque" });
    }
    let highest = places.iter().map(|p| p.top).filter(|t| t.is_finite()).fold(lowest, f64::max);
    let forward = smoothed(&places, spacing, jerk, highest);
    let backward: Vec<f64> = forward.iter().rev().copied().collect();
    let level = forward.iter().fold(0.0, |a: f64, b| a.max(*b)).sqrt() / LEVELS as f64;
    // Per speed level each place's most acceleration and deceleration, which the runs from both ends share.
    let read: Vec<Vec<[f64; 2]>> = (1..=LEVELS)
        .map(|l| places.iter().zip(&forward).map(|(p, x)| p.most_each_way(x.sqrt().min(l as f64 * level))).collect())
        .collect();
    let tables = |curve: &[f64], way: usize, backward: bool| -> Vec<Vec<f64>> {
        let table = |(l, read): (usize, &Vec<[f64; 2]>)| {
            let most = read.iter().map(|m| m[way]);
            let most = if backward { most.rev().collect() } else { most.collect() };
            ceiling(most, curve, spacing, jerk, (l + 1) as f64 * level)
        };
        read.iter().enumerate().map(table).collect()
    };
    let most = [
        [tables(&forward, 0, false), tables(&forward, 1, false)],
        [tables(&backward, 1, true), tables(&backward, 0, true)],
    ];
    let lowest_ahead = [lowest_ahead(&forward), lowest_ahead(&backward)];
    Ok(PieceLimits { places, spacing, jerk, lowest, curve: [forward, backward], lowest_ahead, level, most })
}

/// A table of `ceiling` at the distance `s`, between its places by straight lines.
fn ceiling_at(most: &[f64], spacing: f64, s: f64) -> f64 {
    let x = (s / spacing).clamp(0.0, (most.len() - 1) as f64);
    let k = (x as usize).min(most.len() - 2);
    most[k] + (x - k as f64) * (most[k + 1] - most[k])
}

/// The speed curve of a run (`PieceLimits::curve`) at the distance `s`: its speed, its acceleration v dv/ds (straight
/// between the middles of the places' gaps) and its jerk, v times the change of that acceleration per distance.
fn along_curve(curve: &[f64], spacing: f64, s: f64) -> [f64; 3] {
    let n = curve.len();
    let x = (s / spacing).clamp(0.0, (n - 1) as f64);
    let k = (x as usize).min(n - 2);
    let speed = (curve[k] + (x - k as f64) * (curve[k + 1] - curve[k])).max(0.0).sqrt();
    let acc = |i: usize| (curve[i + 1] - curve[i]) / (2.0 * spacing);
    let m = (x - 0.5).clamp(0.0, (n - 2) as f64);
    let i = (m as usize).min(n - 3);
    let (a0, a1) = (acc(i), acc(i + 1));
    [speed, a0 + (m - i as f64) * (a1 - a0), speed * (a1 - a0) / spacing]
}

/// A jerk-limited run along a piece from the speed `from`, with no acceleration, at the distance `start` from where it
/// starts (the piece's start, or its end with `backward`, by `PieceLimits::curve` and `most` [1]), until the speed
/// reaches `top` with no acceleration, no further than `end`. Its knots (time, distance, speed, acceleration) with the
/// jerk constant between them, at steps of `step`. `None` where it does not reach top by `end`, or stops. With no top
/// (infinite) the run follows the curve as far as `end` and its knots end there; `None` where it gets above the curve
/// (by more than `CURVE_OVERSHOOT` of it): it started faster than the curve lets it slow down (`curve_join`).
///
/// Each step the acceleration rises by as much as the jerk allows, but no more than three things allow: the ceiling of
/// acceleration ahead; that it can still fall to zero at the jerk limit by the time the speed reaches top; and that it
/// can still come down onto the speed curve the run follows, at the jerk left beside the curve's own (at least
/// `1 - CURVE_JERK` of it), by the time the speed reaches the curve. The last is left out while the acceleration can
/// fall to zero at the jerk limit with the speed below the curve all the way, and the curve keeps room there for its own
/// slowing down. It falls at most to the ceiling of slowing down. So the run rises along the ceiling, comes onto the
/// speed curve and follows it, up and down, and on to top; and it is the same run, whatever the top, until it brakes
/// for it, so that a higher top that fits is the quicker.
fn follow(
    limits: &PieceLimits,
    from: f64,
    top: f64,
    [start, end]: [f64; 2],
    backward: bool,
    step: f64,
) -> Option<Vec<[f64; 4]>> {
    let (curve, [up, down]) = (&limits.curve[backward as usize], &limits.most[backward as usize]);
    let (jerk, spacing) = (limits.jerk, limits.spacing);
    let rise = jerk * step;
    let mut knots = vec![[0.0, start, from, 0.0]];
    while knots.len() < RUN_STEPS {
        let [t, s, v, a] = knots[knots.len() - 1];
        if v >= top {
            return Some(knots);
        }
        // The largest change du of the acceleration in this step after which it can still fall to zero at the jerk
        // limit by the time the speed reaches top: (a + du)^2 <= 2 jerk (top - v - a step - du step / 2).
        let b = 2.0 * a + rise;
        let disc = b * b - 4.0 * (a * a + 2.0 * jerk * (v + a * step - top));
        let brake = if disc >= 0.0 { 0.5 * (disc.sqrt() - b) } else { f64::NEG_INFINITY };
        if brake <= -a && a > 0.0 {
            // Within this step the acceleration has to reach zero: at the constant jerk -a / h that takes it there
            // over the time h in which the speed reaches top, h = 2 (top - v) / a. On the brake curve that is the
            // jerk limit; below it, less.
            let h = (2.0 * (top - v) / a).max(0.0);
            let s = s + v * h + a * h * h / 3.0;
            knots.push([t + h, s, top, 0.0]);
            return (s <= end).then_some(knots);
        }
        let ahead = s + v * step + (a / 2.0 + rise / 6.0) * step * step;
        // Onto the curve: with y the acceleration above the curve's after this step and g the gap to the curve's speed
        // then, at the jerk k beside the curve's own the gap closes as y falls to zero where y^2 <= 2 k g, and
        // g = gap - y step / 2, gap = curve - v - (a + curve's a) step / 2 at an acceleration rising evenly to it.
        let [speed, acc, own] = along_curve(curve, spacing, ahead);
        let k = (jerk - own.abs()).max((1.0 - CURVE_JERK) * jerk);
        let gap = speed - v - 0.5 * (a + acc) * step;
        let y =
            if gap >= 0.0 { 0.5 * ((k * k * step * step + 8.0 * k * gap).sqrt() - k * step) } else { 2.0 * gap / step };
        // The ceilings for the most speed the run can reach if its acceleration falls to zero from after this step.
        let high = (a + rise).max(0.0);
        let level = limits.level_of(v + (a + rise / 2.0) * step + high * high / (2.0 * jerk));
        let floor = (-ceiling_at(&down[level], spacing, ahead) - a).clamp(-rise, rise);
        let du = brake.min(ceiling_at(&up[level], spacing, ahead) - a).min(rise).max(floor);
        // Below the curve all the way if the acceleration falls to zero from after this step: the speed rises to
        // `reach` over the time a / jerk; there the curve's own slowing down has to have room (y >= 0 at no gap).
        let after = a + du;
        let reach = v + (a + du / 2.0) * step + after.max(0.0).powi(2) / (2.0 * jerk);
        let there = ahead + reach * after.max(0.0) / jerk;
        let [end_speed, end_acc, end_own] = along_curve(curve, spacing, there);
        let room = (jerk - end_own.abs()).max((1.0 - CURVE_JERK) * jerk);
        // (To the rounding of a run that ends on the curve's speed.)
        let reach = reach * (1.0 - 1e-9);
        // Below the lowest of the curve all the rest of the way, the run never has to follow its slowing down: a curve
        // that falls faster than the jerk can follow but stays above the run (a turn about z alone, whose motors' speed
        // limit falls by a fifth over the turn) held the run at rest and refused the piece as a crawl.
        let below_rest = reach * reach <= limits.lowest_between(backward, ahead, (curve.len() - 1) as f64 * spacing);
        let clear = reach * reach <= limits.lowest_between(backward, ahead, there)
            && (below_rest || end_acc.min(0.0).powi(2) <= 2.0 * room * (end_speed - reach).max(0.0));
        let du = if clear { du } else { du.min(y + acc - a).max(floor) };
        let next = [t + step, s + v * step + (a / 2.0 + du / 6.0) * step * step, v + (a + du / 2.0) * step, a + du];
        if top.is_infinite() {
            if next[1] > end {
                return Some(knots);
            }
            if next[2] > (1.0 + CURVE_OVERSHOOT) * along_curve(curve, spacing, next[1])[0] {
                return None;
            }
        }
        // Past the end, or held at rest by a ceiling of zero.
        if next[1] > end || (next[2] <= 0.0 && next[3] <= 0.0) {
            return None;
        }
        knots.push(next);
    }
    None
}

/// The timing of one piece of the length `length` from the speed `v0` at its start to `v1` at its end, with `top` the
/// highest speed on it: steady for `hold` at each end that is not at rest, a run from v0 that follows the speed curve
/// up to top, cruise at top, and a run down to v1 (planned from the end backwards the same way). As knots (time from
/// the start, distance, speed, acceleration) with the jerk constant between them. `None` where that does not fit into
/// the piece or the cruise passes a place faster than it holds; `slack` is how much more than the piece's length it
/// may take, for rounding. Where the runs would meet while the speed curve still rises or falls, `curve_join` joins them
/// on the curve instead, with no cruise.
fn piece_timing(
    limits: &PieceLimits,
    length: f64,
    [v0, v1, top]: [f64; 3],
    hold: f64,
    step: f64,
    slack: f64,
) -> Option<Vec<[f64; 4]>> {
    let (start, end) = (hold * v0, length + slack - hold * v1);
    let rise = follow(limits, v0, top, [start, end], false, step)?;
    let reached = rise[rise.len() - 1][1];
    let fall = follow(limits, v1, top, [hold * v1, length + slack - reached], true, step)?;
    let (braking, took) = ((length - fall[fall.len() - 1][1]).max(reached), fall[fall.len() - 1][0]);
    // The cruise between the climbs holds at top at every place it passes.
    let (first, last) = (
        (reached / limits.spacing).floor() as usize,
        ((braking / limits.spacing).ceil() as usize).min(limits.places.len() - 1),
    );
    // (To the rounding of the places' tops, read by differences: a top on the curve is on the places' tops.)
    if limits.places[first.min(last)..=last].iter().any(|p| p.top < top * (1.0 - 1e-8)) {
        return None;
    }
    let mut knots = vec![[0.0, 0.0, v0, 0.0]];
    if v0 > 0.0 {
        knots.push([hold, start, v0, 0.0]);
    }
    let t0 = knots[knots.len() - 1][0];
    knots.extend(rise[1..].iter().map(|[t, s, v, a]| [t0 + t, *s, *v, *a]));
    let [t, s, ..] = knots[knots.len() - 1];
    if braking > s {
        knots.push([t + (braking - s) / top, braking, top, 0.0]);
    }
    let t1 = knots[knots.len() - 1][0];
    knots.extend(fall.iter().rev().skip(1).map(|[t, s, v, a]| [t1 + took - t, length - s, *v, -a]));
    if v1 > 0.0 {
        let t = knots[knots.len() - 1][0];
        knots.push([t + hold, length, v1, 0.0]);
    }
    knots.last_mut().unwrap()[1] = length;
    Some(knots)
}

/// The state [distance, speed, acceleration] of a run (`follow`'s knots, the jerk constant between them) at the time `t`
/// from its start, on its cubic between the knots around `t`; at its last knot beyond that.
fn run_at(knots: &[[f64; 4]], t: f64) -> [f64; 3] {
    let k = knots.partition_point(|knot| knot[0] <= t).clamp(1, knots.len().max(2) - 1);
    let Some(&[t1, .., a1]) = knots.get(k) else {
        let [_, s, v, a] = knots[knots.len() - 1];
        return [s, v, a];
    };
    let [t0, s, v, a] = knots[k - 1];
    let h = t1 - t0;
    let jerk = if h > 0.0 { (a1 - a) / h } else { 0.0 };
    let tau = (t - t0).clamp(0.0, h.max(0.0));
    [s + v * tau + a * tau * tau / 2.0 + jerk * tau.powi(3) / 6.0, v + a * tau + jerk * tau * tau / 2.0, a + jerk * tau]
}

/// The two runs of a piece (`follow`, from `v0` at its start and from `v1` at its end, each after its steady cycles),
/// with no top: each follows the speed curve as far as the piece goes, and the plan takes the run from the start up to
/// where it meets the run from the end, and that one from there. Where they meet both are on the speed curve, at its
/// speed and its acceleration, so the plan switches from one to the other directly, without the cruise at no
/// acceleration that `piece_timing` joins them on: the plan when the runs meet while the curve rises or falls, and the
/// only one where the piece has to slow down below both its end speeds somewhere. Knots as `piece_timing`'s; `None`
/// where a run starts faster than the curve lets it slow down, or the runs meet off the curve (at a peak of speed,
/// where `piece_timing` joins them; with a jerk so high that a few steps' worth of it spans any step of acceleration,
/// a peak passes as on the curve, which holds as the switch keeps the place and the speed).
fn curve_join(limits: &PieceLimits, length: f64, [v0, v1]: [f64; 2], hold: f64, step: f64) -> Option<Vec<[f64; 4]>> {
    let rise = follow(limits, v0, f64::INFINITY, [hold * v0, length - hold * v1], false, step)?;
    let fall = follow(limits, v1, f64::INFINITY, [hold * v1, length - hold * v0], true, step)?;
    // A fall of its start knot alone has no span to meet the rise on: the cruise join (`piece_timing`) times the piece.
    if fall.len() < 2 {
        return None;
    }
    // The fall's state at the distance `s` from the start, on its own cubic between its knots (its time there found by
    // halving, the distance rising with it): its time, speed and acceleration forwards (its own acceleration the other
    // way round).
    let fall_at = |s: f64| {
        let back = length - s;
        let k = fall.partition_point(|knot| knot[1] <= back).clamp(1, fall.len() - 1);
        let (mut early, mut late) = (fall[k - 1][0], fall[k][0]);
        for _ in 0..60 {
            let mid = 0.5 * (early + late);
            if run_at(&fall, mid)[0] < back { early = mid } else { late = mid }
        }
        let t = 0.5 * (early + late);
        let [_, v, a] = run_at(&fall, t);
        [t, v, -a]
    };
    // The rise meets the fall where it is first as fast as the fall at the same place: within the rise's step up to its
    // first knot that is (`meet`), found by halving on the rise's own cubic. The plan switches there from the one run to
    // the other at the same place and speed; only the acceleration steps. (Switching at the knot itself, with the cubic
    // from the rise's acceleration to the fall's next knot in between, left the speed short of the fall's by the step of
    // the acceleration times half that span: 1.05e-3 m/s where a rise at 2.02 m/s^2 met a fall braking at 5.14 m/s^2 on
    // an axis behind a lossy gearbox, which the profile cycle's differences read as 0.46 % more braking torque
    // than the plan held.) Both are on the curve if their accelerations agree to the jerk of a few steps.
    let reach = length - fall[fall.len() - 1][1];
    let ahead = |t: f64| {
        let [s, v, _] = run_at(&rise, t);
        s >= reach && v >= fall_at(s)[1]
    };
    let meet = rise.iter().position(|&[_, s, v, _]| s >= reach && v >= fall_at(s)[1])?;
    let t_meet = if meet == 0 {
        rise[0][0]
    } else {
        let (mut early, mut late) = (rise[meet - 1][0], rise[meet][0]);
        for _ in 0..60 {
            let mid = 0.5 * (early + late);
            if ahead(mid) { late = mid } else { early = mid }
        }
        late
    };
    let [s_meet, v_meet, a_meet] = run_at(&rise, t_meet);
    let [took, v_fall, a_fall] = fall_at(s_meet);
    if (v_meet - v_fall).abs() > KEPT_BACK * v_meet.max(1e-9) || (a_meet - a_fall).abs() > 4.0 * limits.jerk * step {
        return None;
    }
    // The switch keeps the jerk limit over the profile cycle up to it: from the rise's acceleration a cycle before the meet
    // to the fall's at its first knot after it. (A rise still ramping at the full jerk met a fall a cycle's jerk further
    // on, 4 steps' worth, and the plan stepped its acceleration on the same way: 1.23 times the jerk over that cycle.)
    let after = fall.iter().rev().find(|knot| knot[1] < length - s_meet);
    let [t_back, _, _, a_back] = rise[meet.saturating_sub(STEPS_PER_CYCLE as usize)];
    if after.is_some_and(|&[t, _, _, a]| (a + a_back).abs() > limits.jerk * (t_meet - t_back + took - t) * (1.0 + 1e-9))
    {
        return None;
    }
    let mut knots = vec![[0.0, 0.0, v0, 0.0]];
    if v0 > 0.0 {
        knots.push([hold, hold * v0, v0, 0.0]);
    }
    let t0 = knots[knots.len() - 1][0];
    knots.extend(rise[1..meet.max(1)].iter().map(|[t, s, v, a]| [t0 + t, *s, *v, *a]));
    // The rise's state where they meet, then the fall's at the same time and place.
    if meet > 0 {
        knots.push([t0 + t_meet, s_meet, v_meet, a_meet]);
    }
    knots.push([t0 + t_meet, s_meet, v_fall, a_fall]);
    let t1 = t0 + t_meet + took;
    knots.extend(
        fall.iter().rev().filter(|knot| knot[1] < length - s_meet).map(|[t, s, v, a]| [t1 - t, length - s, *v, -a]),
    );
    if v1 > 0.0 {
        let t = knots[knots.len() - 1][0];
        knots.push([t + hold, length, v1, 0.0]);
    }
    knots.last_mut().unwrap()[1] = length;
    Some(knots)
}

/// The timing of `plan_time_optimal`: the look-ahead of `timed` over the junction speeds (`junction_speeds`), with each
/// piece timed point by point under its `PieceLimits`: by `piece_timing` at the highest top that fits, or by
/// `curve_join`, whichever is the quicker.
fn timed_by_motors(
    axes: &[AxisInfo],
    geo: &[Geo],
    limits: &[PieceLimits],
    cycle: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    let n = geo.len();
    let speed = junction_speeds(axes, geo, limits, cycle, true);
    let mut knots = Vec::new();
    for i in 0..n {
        knots.push(piece_knots(&limits[i], geo[i].length(), [speed[i], speed[i + 1]], cycle, true)?);
    }

    let durations: Vec<f64> = knots.iter().map(|k| k[k.len() - 1][0]).collect();
    let total: f64 = durations.iter().sum();
    // A crawl near a singularity, or where the motors' limits slow the path to one, would ask for a pose per cycle
    // without bound and fill the memory: refused beyond `PLAN_LONGEST`, and beyond `PLAN_POINTS_MOST` poses where a
    // cycle below 0.1 ms makes that the tighter bound.
    if !(total <= PLAN_LONGEST && total / cycle <= PLAN_POINTS_MOST) {
        return Err(CommandError { key: "error-path-singular" });
    }
    let mut points = Vec::new();
    let (mut i, mut start) = (0, 0.0);
    for k in 0..=(total / cycle - 1e-9).ceil() as usize {
        let t = piece_at(&durations, k as f64 * cycle, &mut i, &mut start);
        let piece = &knots[i];
        let next = piece.partition_point(|knot| knot[0] <= t);
        let s = if next >= piece.len() {
            piece[piece.len() - 1][1]
        } else {
            let ([t0, s, v, a], [t1, .., a1]) = (piece[next - 1], piece[next]);
            let (h, tau) = (t1 - t0, t - t0);
            let jerk = if h > 0.0 { (a1 - a) / h } else { 0.0 };
            s + v * tau + a * tau * tau / 2.0 + jerk * tau.powi(3) / 6.0
        };
        points.push((k as f64 * cycle, within(axes, geo[i].at(s.clamp(0.0, geo[i].length()))[0].clone())));
    }
    Ok(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axes() -> [AxisInfo; 2] {
        let axis = |max_vel: f64, max_acc: f64| AxisInfo {
            id: "",
            key: "",
            unit: "m",
            min: 0.0,
            max: 1.0,
            max_vel,
            max_acc,
            max_jerk: 100.0,
        };
        [axis(0.8, 8.0), axis(0.4, 6.0)]
    }

    fn axes3() -> [AxisInfo; 3] {
        let axis = |min: f64, max: f64| AxisInfo {
            id: "",
            key: "",
            unit: "m",
            min,
            max,
            max_vel: 3.0,
            max_acc: 50.0,
            max_jerk: 2500.0,
        };
        [axis(-0.6, 0.6), axis(-0.6, 0.6), axis(-1.1, -0.6)]
    }

    thread_local! {
        /// The steps `piece_at` has moved on from one piece to the next, on this thread.
        pub(super) static WALKED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }

    /// The pieces `piece_at` walks over while `f` runs.
    fn walked<T>(f: impl FnOnce() -> T) -> (T, usize) {
        let before = WALKED.with(|w| w.get());
        let out = f();
        (out, WALKED.with(|w| w.get()) - before)
    }

    /// A path of 8000 short lines is timed in time linear in its pieces: finding the piece of each sample by walking from
    /// the first took 5.6 s for 8000 pieces (0.01 s for 250). Each line is 1 mm; the last pose is the path's end and the
    /// samples are one cycle apart.
    /// Counted in work, not in wall time: the samples move from piece to piece at most once per piece, 7999 times for
    /// 8000 lines (walking from the first piece for each sample would take about samples * pieces / 2).
    #[test]
    fn a_path_of_8000_pieces_is_timed_in_linear_time() {
        let text: String = (1..=8000).map(|k| format!("line,{},0.35\n", 0.1 + 0.001 * (k % 2) as f64)).collect();
        let (points, steps) = walked(|| plan(&axes(), &[0.1, 0.35], &parse(&text).unwrap(), 1e-3, 0.0, ARC_SLACK));
        let points = points.unwrap();
        assert!(steps < 8000, "{steps} steps from piece to piece");
        assert!(points.windows(2).all(|w| (w[1].0 - w[0].0 - 1e-3).abs() < 1e-9));
        assert!((points.last().unwrap().1[0] - 0.1).abs() < 1e-9);
    }

    /// The same for the time-optimal plan (`timed_by_motors`), 500 short lines on the `Table`: under 500 steps.
    #[test]
    fn a_time_optimal_path_of_many_pieces_is_timed_in_linear_time() {
        let axis =
            |id| AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 10.0, max_acc: 1e4, max_jerk: 1e12 };
        let motor = |id| sim_core::MotorInfo { id, key: "" };
        let table = Table { axes: [axis("x"), axis("y")], motors: [motor("a"), motor("b")], train_hz: [0.0, 0.0] };
        let drive = crate::drive::tests::params();
        let text: String = (1..=500).map(|k| format!("line,{},0.35\n", 0.1 + 0.001 * (k % 2) as f64)).collect();
        let limits = PlanLimits::new(1.0, [0.0; 3]);
        let pieces = parse(&text).unwrap();
        let (points, steps) = walked(|| {
            plan_time_optimal(&table, &[&drive, &drive], &limits, &[0.1, 0.35], &pieces, 1e-3, 0.0, ARC_SLACK)
        });
        let points = points.unwrap();
        assert!(steps < 500, "{steps} steps from piece to piece");
        assert!((points.last().unwrap().1[0] - 0.1).abs() < 1e-9);
    }

    /// Just past a piece's end the time since its start was an ulp under 0: pieces of 0.042 s and 0.068 s on a cycle of
    /// 1 ms reach the third piece at the 110th sample, 0.11 - (0.042 + 0.068) = -1.4e-17 s, before its first knot at 0,
    /// where `timed_by_motors` read the knot before it (index -1, a panic) and `timed` ran its phases backwards.
    #[test]
    fn a_sample_just_past_a_piece_s_end_is_not_before_the_next_piece_s_start() {
        let durations = [0.042, 0.068, 1.0];
        let (mut i, mut start) = (0, 0.0);
        let t = piece_at(&durations, 110.0 * 1e-3, &mut i, &mut start);
        assert!(i == 2 && t == 0.0, "piece {i}, {t} s into it");
    }

    /// On three axes: a line and a spline point have three positions, an arc its end and its centre with three each.
    /// A quarter circle of 0.1 m in the x-z plane, from +x to +z around its centre, is counter-clockwise seen from the
    /// viewer (-y, x to the right and z up, as on a two-axis machine with x and z): 0.1 pi / 2 long, through
    /// (0.1 cos 45, 0, 0.1 sin 45) about the centre halfway; clockwise it goes the other way round, three quarters.
    /// In the x-y plane, seen from +z, from +x to +y is counter-clockwise too. An arc whose start, end and centre lie on
    /// one line (a half turn) leaves its plane open and is laid in the x-y, else x-z, else y-z plane; where none holds
    /// it, it is refused. A centre with the machine's other axes too (a program's, four axes) works as one with three.
    #[test]
    fn arcs_on_three_axes_lie_in_the_plane_of_their_points() {
        let pieces = parse(
            "line,0.1,0.0,-0.8
arc,0.0,0.0,-0.7,0.0,0.0,-0.8,ccw
arc,-0.1,0.0,-0.8,0.0,0.0,-0.8,ccw",
        )
        .unwrap();
        assert_eq!(
            pieces[1],
            Piece::Arc { to: vec![0.0, 0.0, -0.7], centre: vec![0.0, 0.0, -0.8], clockwise: false, plane: None }
        );
        let geo = given(&[0.1, 0.0, -0.9], &pieces, ARC_SLACK).unwrap().0;
        assert_eq!(geo.len(), 3);
        let quarter = std::f64::consts::FRAC_PI_2 * 0.1;
        assert!((geo[1].length() - quarter).abs() < 1e-12 && (geo[2].length() - quarter).abs() < 1e-12);
        let half = 0.1 * std::f64::consts::FRAC_1_SQRT_2;
        let [mid, dir, curve] = geo[1].at(0.5 * quarter);
        assert!(
            distance(&mid, &[half, 0.0, -0.8 + half]) < 1e-12
                && distance(&dir, &[-std::f64::consts::FRAC_1_SQRT_2, 0.0, std::f64::consts::FRAC_1_SQRT_2]) < 1e-12
        );
        // Its curvature points at the centre, 1 / r long.
        assert!(
            distance(&curve, &[-10.0 * std::f64::consts::FRAC_1_SQRT_2, 0.0, -10.0 * std::f64::consts::FRAC_1_SQRT_2])
                < 1e-9
        );
        let cw = given(&[0.1, 0.0, -0.8], &parse("arc,0.0,0.0,-0.7,0.0,0.0,-0.8,cw").unwrap(), ARC_SLACK).unwrap().0;
        assert!((cw[0].length() - 3.0 * quarter).abs() < 1e-12 && cw[0].at(cw[0].length() / 3.0)[0][2] < -0.8);
        let flat = given(&[0.1, 0.0, -0.8], &parse("arc,0.0,0.1,-0.8,0.0,0.0,-0.8,ccw").unwrap(), ARC_SLACK).unwrap().0;
        assert!((flat[0].length() - quarter).abs() < 1e-12 && flat[0].at(0.5 * quarter)[0][1] > 0.0);
        // A half turn is laid in the x-y plane (the first plane that holds the start's radius): ccw from +x passes +y;
        // one whose radius lies in no coordinate plane stays refused.
        let half =
            given(&[0.1, 0.0, -0.8], &parse("arc,-0.1,0.0,-0.8,0.0,0.0,-0.8,ccw").unwrap(), ARC_SLACK).unwrap().0;
        assert!(
            (half[0].length() - 2.0 * quarter).abs() < 1e-12
                && distance(&half[0].at(quarter)[0], &[0.0, 0.1, -0.8]) < 1e-12
        );
        let tilted = parse("arc,-0.1,-0.1,-0.9,0.0,0.0,-0.8,ccw").unwrap();
        assert_eq!(given(&[0.1, 0.1, -0.7], &tilted, ARC_SLACK).err().unwrap().key, "error-path");
        // Planned within the axis limits, the path ends where it was told.
        let points = plan(&axes3(), &[0.1, 0.0, -0.9], &pieces, 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(distance(&points[points.len() - 1].1, &[-0.1, 0.0, -0.8]) < 1e-9);
    }

    /// A program's arc on four axes has its centre with four positions too (the other axis at its start value): a quarter
    /// of 0.1 m radius is 0.1 pi / 2 long, and a half turn there is laid in the x-y plane, 0.1 pi long.
    #[test]
    fn arcs_on_four_axes_take_a_centre_with_four_positions() {
        let arc = |to: [f64; 4]| Piece::Arc {
            to: to.to_vec(),
            centre: vec![0.0, 0.0, -0.8, 0.0],
            clockwise: false,
            plane: None,
        };
        let start = [0.1, 0.0, -0.8, 0.0];
        let quarter = given(&start, &[arc([0.0, 0.1, -0.8, 0.0])], ARC_SLACK).unwrap().0;
        assert!((quarter[0].length() - 0.1 * std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        let half = given(&start, &[arc([-0.1, 0.0, -0.8, 0.0])], ARC_SLACK).unwrap().0;
        assert!((half[0].length() - 0.1 * std::f64::consts::PI).abs() < 1e-12);
    }

    /// A helix: an arc of radius R = 10 mm with a fourth axis carried along, the arc a share s = 0.45 of the distance. The
    /// acceleration is v^2 s^2 / R and the jerk v^3 s^3 / R^2 (not s^4), so with the limits 5 / 100 / 100 the jerk bound is
    /// v <= cbrt(0.4 * 100 * R^2 / s^3) = cbrt(0.04 * 1e-4 / 0.091125) = 0.35272 m/s, the acceleration's
    /// sqrt(0.8 * 100 * R / s^2) = 1.987 m/s.
    #[test]
    fn a_helix_keeps_its_jerk_with_the_carried_axes() {
        let (r, share) = (0.01_f64, 0.45_f64);
        let on_arc = std::f64::consts::TAU / 3.0 * r;
        let arc = Geo::Arc3 { centre: [0.0; 3], u: [1.0, 0.0, 0.0], w: [0.0, 1.0, 0.0], radius: r, length: on_arc };
        let helix =
            Geo::Carried { arc: Box::new(arc), from: vec![0.0], by: vec![0.1], length: on_arc / share, turn: None };
        let bounds: [Bounds; 3] = [
            vec![(vec![1.0, 0.0, 0.0, 0.0], 5.0)],
            vec![(vec![1.0, 0.0, 0.0, 0.0], 100.0)],
            vec![(vec![1.0, 0.0, 0.0, 0.0], 100.0)],
        ];
        let [v, ..] = limits(&helix, &bounds);
        assert!(
            (v - (0.4_f64 * 100.0 * r * r / share.powi(3)).cbrt()).abs() < 1e-9 && (v - 0.35272).abs() < 1e-4,
            "{v}"
        );
        assert!(v.powi(3) * share.powi(3) / (r * r) <= 0.4 * 100.0 * (1.0 + 1e-9));
    }

    /// The deviation of a curve from the corner it replaces is read between the samples too: a line from (0.9, 0) to
    /// (1.0, 0.2) beside the corner (0.9, 0), (1, 0), (1, 0.2) (the last 0.1 of the first piece, the first 0.2 of the
    /// second) is as far from it as the nearer leg: 0.2 u from the first and 0.1 (1 - u) from the second, equal at u = 1/3,
    /// where the peak is 1/15 = 0.066667 (the samples at 21 / 64 and 22 / 64 give 0.065625).
    #[test]
    fn the_deviation_of_a_corner_curve_is_found_between_the_samples() {
        let line =
            |from: [f64; 2], dir: [f64; 2], length: f64| Geo::Line { dir: dir.to_vec(), from: from.to_vec(), length };
        let (a, b) = (line([0.0, 0.0], [1.0, 0.0], 1.0), line([1.0, 0.0], [0.0, 1.0], 1.0));
        let size = 0.05_f64.sqrt();
        let curve = line([0.9, 0.0], [0.1 / size, 0.2 / size], size);
        let off = off_corner(&curve, &a, 0.1, &b, 0.2);
        assert!((off - 1.0 / 15.0).abs() < 1e-6, "{off}");
    }

    /// `deviation` reads a run with a feed per piece as without the feeds: a line into an arc (tangent), a line out of it
    /// (tangent) and a right-angled corner, at 10, 20, 20 and 10 mm/s, with 1 mm for the transition curves and the corner.
    /// Without the feeds the line-arc junction gets a curve, with them (a change of feed there) it does not, and the
    /// curves at the lower feed are shorter: the feeds' path deviates less, the reading is never below it, and never
    /// above the tolerance.
    #[test]
    fn the_deviation_without_the_feeds_bounds_that_of_a_run_with_them() {
        let axes = axes();
        let pieces = parse("line,0.1,0.0\narc,0.2,0.1,0.1,0.1,ccw\nline,0.2,0.2\nline,0.3,0.2").unwrap();
        let tolerance = Tolerance { path: 1e-3, corner: 1e-3 };
        let fed =
            geometry_fed(&axes, &[0.0; 2], &pieces, &[0.01, 0.02, 0.02, 0.01], tolerance, &axis_speed(&axes), 0.0)
                .unwrap()
                .1;
        let read = deviation(&axes, &[0.0; 2], &pieces, tolerance, 0.0).unwrap();
        assert!(fed <= read && read <= 1e-3 * (1.0 + 1e-9) && read > 0.0, "with the feeds {fed} m, read {read} m");
    }

    /// The ramps of a piece of radius 100 m keep nearly all of the jerk: at the start (tangent along x) with the limits
    /// 0.8 m/s, 8 m/s^2 and 100 m/s^3 on x, p'' = 0.01 and p''' = -1e-4 along the axes, the bends use (3 * 0.01 * 0.8 * 8 +
    /// 1e-4 * 0.8^3) / 100 = 1.9205e-3 of x's jerk, the ramps 0.998; at a radius of 10 mm the bends use more than all and
    /// the ramps keep the 0.4 floor.
    #[test]
    fn a_slight_curve_gives_its_ramps_nearly_all_the_jerk() {
        let axes = axes();
        let at = |r: f64| [[vec![0.0, 0.0], vec![1.0, 0.0], vec![0.0, 1.0 / r], vec![-1.0 / (r * r), 0.0]]];
        let share = ramp_share(&axes, &at(100.0));
        assert!((share - (1.0 - 1.9205e-3)).abs() < 1e-6, "{share}");
        assert_eq!(ramp_share(&axes, &at(0.01)), 0.4);
    }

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

    /// A corner between a line and an arc is rounded within the corner tolerance, no longer stopped at. The line runs
    /// along +x to (0.1, 0); the arc of radius 1 m around (-0.9, 0) leaves there along +y, counter-clockwise: a right
    /// angle. Between two lines a right angle is rounded from d = 16 tolerance / 3 before the corner to d after it, its
    /// deviation 3 d / 16 at the middle; the arc bends away from its tangent by d^2 / (2 R) = 1.4e-7 m over d, 0.1 % of
    /// the tolerance, so with 0.1 mm the curve starts 16e-4 / 3 = 0.533 mm before the corner within the 2 % the search
    /// leaves (`round_corner`), and its deviation is the tolerance within those 2 %. At its ends the curve has the
    /// pieces' curvature: none on the line, 1 / R = 1 / m on the arc (G2). Before, the corner stayed a stop.
    #[test]
    fn a_line_arc_corner_is_rounded_within_the_corner_tolerance() {
        let axes = axes();
        let pieces = parse("line,0.1,0.0\narc,0.0950041652780258,0.0998334166468282,-0.9,0.0,ccw").unwrap();
        let tolerance = Tolerance { path: 0.0, corner: 1e-4 };
        let (geo, off) = geometry(&axes, &[0.0, 0.0], &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
        assert_eq!(geo.len(), 3, "line, curve, arc");
        let d = 0.1 - geo[0].length();
        assert!((d / (16e-4 / 3.0) - 1.0).abs() < 0.025, "{d} m");
        assert!((0.97e-4..=1e-4).contains(&off), "{off} m");
        let size = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        let curve = &geo[1];
        assert!(size(&curve.at(0.0)[2]) < 1e-6 && (size(&curve.at(curve.length())[2]) - 1.0).abs() < 1e-3);
        assert!(!corner(&geo[0], &geo[1]) && !corner(&geo[1], &geo[2]));
        // The plan passes the junctions at speed and ends on the arc's end.
        let points = plan(&axes, &[0.0, 0.0], &pieces, 1e-3, tolerance, ARC_SLACK).unwrap();
        let at = |p: &(f64, Vec<f64>)| (p.1[0] - 0.1).abs() + p.1[1].abs();
        let near = points.windows(2).min_by(|a, b| at(&a[0]).total_cmp(&at(&b[0]))).unwrap();
        assert!(distance(&near[0].1, &near[1].1) > 1e-5, "stops at the corner");
        assert!(distance(&points[points.len() - 1].1, &[0.0950041652780258, 0.0998334166468282]) < 1e-9);
        // Without a corner tolerance it stays a corner.
        let (stopped, _) = geometry(&axes, &[0.0, 0.0], &pieces, 0.0, &axis_speed(&axes), ARC_SLACK).unwrap();
        assert!(stopped.len() == 2 && corner(&stopped[0], &stopped[1]));
    }

    #[test]
    fn a_path_file_is_read_line_by_line() {
        let pieces =
            parse("# a corner rounded off\nline, 0.5, 0.35\n\narc,0.6,0.25,0.5,0.25,cw\nline,0.6,0.05\n").unwrap();
        assert_eq!(pieces.len(), 3);
        assert_eq!(pieces[0], Piece::Line(vec![0.5, 0.35]));
        assert_eq!(
            pieces[1],
            Piece::Arc { to: vec![0.6, 0.25], centre: vec![0.5, 0.25], clockwise: true, plane: None }
        );
        assert_eq!(parse("spline, 0.7,0.2").unwrap(), [Piece::Spline(vec![0.7, 0.2])]);
        for bad in [
            "circle,1,2",
            "line",
            "line,a",
            "arc,0.6,0.25,0.5,0.25",
            "arc,0.6,0.25,0.5,0.25,left",
            "line,inf",
            "spline",
            "spline,0.5,nan",
        ] {
            assert_eq!(parse(&format!("line,0.5\n{bad}")), Err(bad.to_string()));
        }
        // An arc whose end is not on the circle through the start, an arc on one axis and a point with the
        // wrong number of positions cannot be laid out.
        let refused = |start: &[f64], text: &str| {
            plan(&axes()[..start.len()], start, &parse(text).unwrap(), 1e-3, 0.0, ARC_SLACK).unwrap_err().key
        };
        assert_eq!(refused(&[0.5, 0.35], "arc,0.6,0.26,0.5,0.25,cw"), "error-path");
        // A start up to 0.1 mm off the circle (the setpoint of a machine at rest) is run; one a millimetre off
        // is not.
        let geo = given(&[0.0999876, 0.3500458], &parse("arc,0.3,0.35,0.2,0.35,cw").unwrap(), ARC_SLACK).unwrap().0;
        assert!((geo[0].length() - std::f64::consts::PI * 0.1).abs() < 1e-4, "{} m", geo[0].length());
        assert_eq!(refused(&[0.101, 0.35], "arc,0.3,0.35,0.2,0.35,cw"), "error-path");
        assert_eq!(refused(&[0.5], "arc,0.6,0.25,0.5,0.25,cw"), "error-path");
        assert_eq!(refused(&[0.5, 0.35], "line,0.6"), "error-path");
        assert_eq!(refused(&[0.5, 0.35], ""), "error-path");
        // A spline needs two axes too, and a point with two positions.
        assert_eq!(refused(&[0.5], "spline,0.6"), "error-path");
        assert_eq!(refused(&[0.5, 0.35], "spline,0.6,0.3,0.1"), "error-path");
    }

    /// An arc with a chord below 0.1 mm ran as a full circle: "ends where it starts" was judged with the slack
    /// that only the machine's rest setpoint needs. Around (0.3, 0.25) with r = 0.1 m, from the top:
    /// (a) after a line, an arc of 0.8 mrad (chord 80 um) is 80 um long and the path stays above z = 0.3499
    /// (it went down to 0.15); an arc back to the line's end is still a full turn, 0.6283 m.
    /// (b) As the first piece an arc that ends within 1 mm of where the machine stands is refused, because a
    /// full turn cannot be told from a short arc there: a 130 um arc written from the start pose (0.1, 0.35)
    /// ran as a full turn from the rest setpoint 47 um off it. So are the full turn and an arc of 0.5 mrad; a
    /// first arc of 2 mm is run as that. With its start stated by a line first, each is what the file says:
    /// the arc of 130 um or 50 um, also from a setpoint 47 um off, and the full turn.
    /// (c) A later arc whose end is 90 um off its circle is refused (it ended 90 um short, unsaid); one 8 um
    /// off is run and the 8 um are reported, on their own and on top of what transition curves take. Four
    /// quarter turns around one centre, each stated 9 um further out than the one before, end 36 um off: every
    /// arc keeps the radius the path has, so the offsets add up, and the sum is what is reported.
    #[test]
    fn a_short_arc_is_not_a_full_turn_and_an_arc_off_its_end_is_reported() {
        let (axes, top) = (axes(), vec![0.3, 0.35]);
        let arc = |by: f64, r: f64| Piece::Arc {
            to: vec![0.3 + r * by.sin(), 0.25 + r * by.cos()],
            centre: vec![0.3, 0.25],
            clockwise: true,
            plane: None,
        };
        let lengths = |start: &[f64], pieces: &[Piece]| {
            given(start, pieces, ARC_SLACK).unwrap().0.iter().map(Geo::length).collect::<Vec<f64>>()
        };
        let short = [Piece::Line(top.clone()), arc(8e-4, 0.1), Piece::Line(vec![0.5, 0.35])];
        assert!((lengths(&[0.1, 0.35], &short)[1] - 8e-5).abs() < 1e-12, "{:?}", lengths(&[0.1, 0.35], &short));
        let lowest = plan(&axes, &[0.1, 0.35], &short, 1e-3, 0.0, ARC_SLACK)
            .unwrap()
            .iter()
            .map(|p| p.1[1])
            .fold(f64::INFINITY, f64::min);
        assert!(lowest > 0.3499, "the path goes down to z = {lowest}");
        assert_eq!(deviation(&axes, &[0.1, 0.35], &short, 0.0, ARC_SLACK).unwrap(), 0.0);
        assert!(
            (lengths(&[0.1, 0.35], &[Piece::Line(top.clone()), arc(0.0, 0.1)])[1] - std::f64::consts::TAU * 0.1).abs()
                < 1e-12
        );

        let (pose, rest) = (vec![0.1, 0.35], [0.0999876, 0.3500458]);
        let up = |by: f64| Piece::Arc {
            to: vec![0.2 - 0.1 * by.cos(), 0.35 + 0.1 * by.sin()],
            centre: vec![0.2, 0.35],
            clockwise: true,
            plane: None,
        };
        for (start, first) in [
            (&rest[..], up(1.3e-3)),
            (&rest[..], up(0.0)),
            (&pose[..], up(0.0)),
            (&top[..], arc(5e-4, 0.1)),
            (&top[..], arc(9.9e-3, 0.1)),
        ] {
            assert_eq!(
                deviation(&axes, start, std::slice::from_ref(&first), 0.0, ARC_SLACK).unwrap_err().key,
                "error-path-first-arc",
                "{first:?} from {start:?}"
            );
        }
        assert!((lengths(&rest, &[up(0.02)])[0] - 2e-3).abs() < 1e-4);
        for (by, length) in [(1.3e-3, 1.3e-4), (0.0, std::f64::consts::TAU * 0.1)] {
            let stated = lengths(&rest, &[Piece::Line(pose.clone()), up(by)]);
            assert!(stated.len() == 2 && (stated[1] - length).abs() < 1e-7, "{stated:?}");
        }
        assert!((lengths(&top, &[Piece::Line(top.clone()), arc(5e-4, 0.1)])[0] - 5e-5).abs() < 1e-12);
        let sagged = lengths(&[0.300012, 0.350046], &[Piece::Line(top.clone()), arc(5e-4, 0.1)]);
        assert!(sagged.len() == 2 && (sagged[1] - 5e-5).abs() < 1e-12, "{sagged:?}");

        let off_by = |by: f64| {
            [Piece::Line(top.clone()), arc(std::f64::consts::FRAC_PI_2, 0.1 + by), Piece::Line(vec![0.4, 0.05])]
        };
        assert_eq!(deviation(&axes, &[0.1, 0.35], &off_by(-9e-5), 0.0, ARC_SLACK).unwrap_err().key, "error-path");
        let reported = deviation(&axes, &[0.1, 0.35], &off_by(8e-6), 0.0, ARC_SLACK).unwrap();
        assert!((reported - 8e-6).abs() < 1e-12, "{reported} m reported");
        let spiral: Vec<Piece> = std::iter::once(Piece::Line(top.clone()))
            .chain((1..=4).map(|k| arc(k as f64 * std::f64::consts::FRAC_PI_2, 0.1 + 9e-6 * k as f64)))
            .collect();
        let added = deviation(&axes, &[0.1, 0.35], &spiral, 0.0, ARC_SLACK).unwrap();
        assert!((added - 3.6e-5).abs() < 1e-12, "{added} m reported");
        let blended = deviation(&axes, &[0.1, 0.35], &off_by(8e-6), 1e-4, ARC_SLACK).unwrap();
        assert!((blended - 1.08e-4).abs() < 1e-6, "{blended} m reported with transition curves");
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
            let (eased, reported) = geometry(&axes, &start, &pieces, 1e-4, &axis_speed(&axes), ARC_SLACK).unwrap();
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

    /// Rates of the planned poses by differences over one cycle: the largest speed, acceleration and jerk
    /// of each axis.
    fn peak_rates(points: &[(f64, Vec<f64>)], cycle: f64) -> [[f64; 2]; 3] {
        let mut peak = [[0f64; 2]; 3];
        for w in points.windows(4) {
            for i in 0..2 {
                let p = [w[0].1[i], w[1].1[i], w[2].1[i], w[3].1[i]];
                let rates = [
                    (p[1] - p[0]) / cycle,
                    (p[2] - 2.0 * p[1] + p[0]) / cycle.powi(2),
                    (p[3] - 3.0 * p[2] + 3.0 * p[1] - p[0]) / cycle.powi(3),
                ];
                for (peak, rate) in peak.iter_mut().zip(rates) {
                    peak[i] = peak[i].max(rate.abs());
                }
            }
        }
        peak
    }

    /// A path as points 0.05 mm apart along it, whose straight pieces cut a curve of 5 mm radius by 0.06 um at most.
    fn polyline(geo: &[Geo]) -> Vec<Vec<f64>> {
        let mut out = vec![geo[0].at(0.0)[0].clone()];
        for g in geo {
            let parts = (g.length() / 5e-5).ceil().max(1.0) as usize;
            out.extend((1..=parts).map(|k| g.at(g.length() * k as f64 / parts as f64)[0].clone()));
        }
        out
    }

    /// How far a point is from a path given as `polyline`: from the nearest of its straight pieces. Any number of axes.
    fn off_line(line: &[Vec<f64>], p: &[f64]) -> f64 {
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
        line.windows(2)
            .map(|w| {
                let ab: Vec<f64> = w[1].iter().zip(&w[0]).map(|(b, a)| b - a).collect();
                let ap: Vec<f64> = p.iter().zip(&w[0]).map(|(p, a)| p - a).collect();
                let t = (dot(&ab, &ap) / dot(&ab, &ab).max(1e-300)).clamp(0.0, 1.0);
                ap.iter().zip(&ab).map(|(p, b)| (p - t * b) * (p - t * b)).sum::<f64>().sqrt()
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// A line, an arc that leaves it tangentially, and a line that leaves the arc tangentially.
    /// (a) Speed, acceleration and jerk of both axes, taken from the planned poses by differences over one
    /// cycle, stay within the axis limits. Margin 0.1 %, for taking differences instead of derivatives. (b) Every planned pose lies on the path. And the
    /// hand calculations: on the arc of radius 0.1 m the speed is at most sqrt(a r) with the smaller
    /// acceleration limit, 6 m/s^2, so 0.775 m/s; the planner keeps 0.8 of that limit for the centripetal
    /// acceleration and the axis speed limit of 0.4 m/s is lower still, so the arc runs at 0.4 m/s. Into
    /// and out of the arc the acceleration towards the centre steps by v^2 / r, and that step within one
    /// cycle may use half the jerk limit: v = sqrt(0.5 * 100 * 0.001 * 0.1) = 0.0707 m/s.
    #[test]
    fn a_planned_path_stays_within_the_axis_limits_and_on_its_pieces() {
        let (axes, cycle) = (axes(), 1e-3);
        let pieces = parse("line,0.5,0.35\narc,0.6,0.25,0.5,0.25,cw\nline,0.6,0.05").unwrap();
        let points = plan(&axes, &[0.1, 0.35], &pieces, cycle, 0.0, ARC_SLACK).unwrap();
        let peak = peak_rates(&points, cycle);
        for (i, axis) in axes.iter().enumerate() {
            assert!(
                peak[0][i] <= 1.001 * axis.max_vel
                    && peak[1][i] <= 1.001 * axis.max_acc
                    && peak[2][i] <= 1.001 * axis.max_jerk,
                "axis {i}: {peak:?}"
            );
        }
        // The limits are used: full speed and acceleration on the first line, most of the jerk limit.
        assert!(peak[0][0] > 0.999 * 0.8 && peak[1][0] > 0.99 * 8.0 && peak[2][0] > 0.95 * 100.0, "{peak:?}");

        let on_arc = |p: &[f64]| p[0] > 0.5 + 1e-9 && p[1] > 0.25 + 1e-9;
        let (mut off_path, mut arc_speed, mut junction_speed) = (0f64, 0f64, f64::INFINITY);
        for w in points.windows(2) {
            let p = &w[1].1;
            let off = if on_arc(p) {
                (distance(p, &[0.5, 0.25]) - 0.1).abs()
            } else {
                (p[1] - 0.35).abs().min((p[0] - 0.6).abs())
            };
            off_path = off_path.max(off);
            let speed = distance(&w[0].1, p) / cycle;
            if on_arc(p) && on_arc(&w[0].1) {
                arc_speed = arc_speed.max(speed);
            } else if on_arc(p) != on_arc(&w[0].1) {
                junction_speed = junction_speed.min(speed);
            }
        }
        assert!(off_path < 1e-12, "{off_path} m off the path");
        assert!(arc_speed <= (6.0f64 * 0.1).sqrt() && (arc_speed - 0.4).abs() < 1e-3, "{arc_speed} m/s on the arc");
        assert!((junction_speed - 0.0707).abs() < 1e-3, "{junction_speed} m/s into the arc");
        // Rest to rest, from the start to the end of the path.
        let last = points.len() - 1;
        assert!(points[0].1 == [0.1, 0.35] && distance(&points[last].1, &[0.6, 0.05]) < 1e-12);
        assert!(distance(&points[1].1, &points[0].1) < 1e-6 && distance(&points[last].1, &points[last - 1].1) < 1e-6);
        println!(
            "duration {} s, peak rates {peak:?}, arc {arc_speed} m/s, junction {junction_speed} m/s",
            points[last].0
        );
    }

    /// Transition curves on the same line, arc, line. Without them the path crawls into and out of the arc at
    /// 0.0707 m/s (the test above). With a tolerance of 0.1 mm:
    /// (a) The curve may be L = sqrt(24 e r) = sqrt(24 * 0.0001 * 0.1) = 15.49 mm long. To enter the arc at its
    /// 0.4 m/s with 0.4 of the jerk limit it would need v^3 / (0.4 j r) = 0.064 / (0.4 * 100 * 0.1) = 16 mm, so
    /// the tolerance decides: the arc moves in by the full 0.1 mm, and the speed on the curve is
    /// (0.4 j r L)^(1/3) = (40 * 0.1 * 0.01549)^(1/3) = 0.3957 m/s, five and a half times the crawl.
    /// (b) With a tolerance of 1 mm the curve is the 16 mm it needs and no longer, and the path is off by
    /// e = L^2 / (24 r) = 0.016^2 / 2.4 = 0.1067 mm.
    /// (c) Speed, acceleration and jerk of both axes stay within the limits, by differences as above; every
    /// planned pose is within the reported deviation of the given path, and reaches it on the arc; the path
    /// still ends on its target; and it takes clearly less time.
    #[test]
    fn transition_curves_let_the_path_enter_an_arc_at_speed() {
        let (axes, cycle, start) = (axes(), 1e-3, [0.1, 0.35]);
        let pieces = parse(
            "line,0.5,0.35
arc,0.6,0.25,0.5,0.25,cw
line,0.6,0.05",
        )
        .unwrap();
        let given = plan(&axes, &start, &pieces, cycle, 0.0, ARC_SLACK).unwrap();
        assert_eq!(deviation(&axes, &start, &pieces, 0.0, ARC_SLACK).unwrap(), 0.0);
        // How far a pose is from the given path: from the first line, the arc or the second line.
        let off = |p: &[f64]| {
            if p[0] <= 0.5 {
                (p[1] - 0.35).abs()
            } else if p[1] <= 0.25 {
                (p[0] - 0.6).abs()
            } else {
                (distance(p, &[0.5, 0.25]) - 0.1).abs()
            }
        };
        let curves = |tolerance: f64| -> Vec<f64> {
            let geo = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap().0;
            geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).map(Geo::length).collect()
        };
        for (tolerance, by_hand, length, speed) in [(1e-4, 1e-4, 0.01549, 0.3957), (1e-3, 0.1067e-3, 0.016, 0.4)] {
            let reported = deviation(&axes, &start, &pieces, tolerance, ARC_SLACK).unwrap();
            assert!(
                (reported / by_hand - 1.0).abs() < 2e-3 && reported <= tolerance,
                "{reported} m reported, {by_hand} m by hand"
            );
            let lengths = curves(tolerance);
            assert!(
                lengths.len() == 2 && lengths.iter().all(|l| (l / length - 1.0).abs() < 5e-3),
                "{lengths:?} against {length}"
            );

            let points = plan(&axes, &start, &pieces, cycle, tolerance, ARC_SLACK).unwrap();
            let peak = peak_rates(&points, cycle);
            for (i, axis) in axes.iter().enumerate() {
                assert!(
                    peak[0][i] <= 1.001 * axis.max_vel
                        && peak[1][i] <= 1.001 * axis.max_acc
                        && peak[2][i] <= 1.001 * axis.max_jerk,
                    "axis {i}: {peak:?}"
                );
            }
            let furthest = points.iter().map(|p| off(&p.1)).fold(0.0, f64::max);
            assert!(
                furthest <= reported + 1e-9 && furthest > 0.999 * reported,
                "{furthest} m off the path, {reported} m reported"
            );
            // The slowest the path gets between leaving the first line and being back on the second.
            let blended = |p: &[f64]| off(p) > 1e-9;
            let slowest = points
                .windows(2)
                .filter(|w| blended(&w[0].1) && blended(&w[1].1))
                .map(|w| distance(&w[0].1, &w[1].1) / cycle)
                .fold(f64::INFINITY, f64::min);
            assert!((slowest - speed).abs() < 2e-3, "{slowest} m/s through the blend, {speed} m/s by hand");
            let (last, before) = (points.len() - 1, given[given.len() - 1].0);
            assert!(
                points[0].1 == start
                    && distance(&points[last].1, &[0.6, 0.05]) < 1e-9
                    && distance(&points[last].1, &points[last - 1].1) < 1e-6
            );
            assert!(points[last].0 < 0.9 * before, "{} s with transition curves, {before} s without", points[last].0);
            println!(
                "tolerance {tolerance} m: {} s against {before} s, off by {furthest} m, curves {lengths:?} m, slowest {slowest} m/s, peak rates {peak:?}",
                points[last].0
            );
        }
    }

    /// Two arcs: an S of a 0.1 m and a 0.05 m arc turning opposite ways, and the same two turning the same way,
    /// each between two lines. Every junction gets its curve, and the blended path has no step in position,
    /// direction or curvature anywhere; it ends on its target, stays within the axis limits and is faster.
    /// (An arc at an end of the path: `an_arc_at_an_end_or_a_corner_gets_its_transition_curve`.)
    #[test]
    fn transition_curves_join_two_arcs() {
        let (axes, cycle, start, tolerance) = (axes(), 1e-3, [0.1, 0.5], 1e-4);
        let s_curve = "line,0.3,0.5
arc,0.4,0.4,0.3,0.4,cw
arc,0.45,0.35,0.45,0.4,ccw
line,0.7,0.35";
        let same_way = "line,0.3,0.5
arc,0.4,0.4,0.3,0.4,cw
arc,0.35,0.35,0.35,0.4,cw
line,0.1,0.35";
        for (text, end) in [(s_curve, [0.7, 0.35]), (same_way, [0.1, 0.35])] {
            let pieces = parse(text).unwrap();
            let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
            assert_eq!(geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).count(), 3, "{text}");
            // The tighter arc is the one that moves in by the whole tolerance.
            assert!((reported - tolerance).abs() < 1e-12, "{reported}");
            for pair in geo.windows(2) {
                let (before, after) = (pair[0].at(pair[0].length()), pair[1].at(0.0));
                let steps =
                    [distance(&before[0], &after[0]), distance(&before[1], &after[1]), distance(&before[2], &after[2])];
                assert!(steps[0] < 1e-11 && steps[1] < 1e-9 && steps[2] < 1e-7, "{text}: steps {steps:?}");
            }
            let (points, given) = (
                plan(&axes, &start, &pieces, cycle, tolerance, ARC_SLACK).unwrap(),
                plan(&axes, &start, &pieces, cycle, 0.0, ARC_SLACK).unwrap(),
            );
            let peak = peak_rates(&points, cycle);
            for (i, axis) in axes.iter().enumerate() {
                assert!(
                    peak[0][i] <= 1.001 * axis.max_vel
                        && peak[1][i] <= 1.001 * axis.max_acc
                        && peak[2][i] <= 1.001 * axis.max_jerk,
                    "{text}, axis {i}: {peak:?}"
                );
            }
            let (last, before) = (points.len() - 1, given[given.len() - 1].0);
            assert!(
                distance(&points[last].1, &end) < 1e-9 && points[last].0 < 0.9 * before,
                "{text}: {} s against {before} s",
                points[last].0
            );
            println!("{} s against {before} s", points[last].0);
        }
    }

    /// A wide arc (0.25 m, 0.35 rad of it) that hands over to a tight one (1.72 mm, 1 rad) turning the same
    /// way, between two lines, with a tolerance of 1 mm. The curves on the tight arc turned by more than the
    /// whole circle between them; what they left of the arc was taken as the angle between
    /// them, which read as a short arc again, and the planned path went round once more than the given one
    /// (turning by 7.63 rad for 1.35 rad). Now what each curve takes is counted from the arc's own end, such
    /// curves are refused and shorter ones tried: the planned path turns as far as the given one.
    #[test]
    fn curves_too_long_for_a_tight_arc_do_not_add_a_turn() {
        let (axes, start, tolerance) = (axes(), [0.2, 0.02], 1e-3);
        let (wide, tight, a, b) = (0.25, 0.00172, 0.35, 1.0);
        // Clockwise from heading +z: after turning by t, the point is at the angle t above the centre's left.
        let on = |centre: [f64; 2], r: f64, t: f64| [centre[0] - r * t.cos(), centre[1] + r * t.sin()];
        let c1 = [0.2 + wide, 0.2];
        let p1 = on(c1, wide, a);
        let c2 = [p1[0] + (c1[0] - p1[0]) * tight / wide, p1[1] + (c1[1] - p1[1]) * tight / wide];
        let p2 = on(c2, tight, a + b);
        let end = [p2[0] + 0.02 * (a + b).sin(), p2[1] + 0.02 * (a + b).cos()];
        let arc = |to: [f64; 2], centre: [f64; 2]| Piece::Arc {
            to: to.to_vec(),
            centre: centre.to_vec(),
            clockwise: true,
            plane: None,
        };
        let pieces = [Piece::Line(vec![0.2, 0.2]), arc(p1, c1), arc(p2, c2), Piece::Line(end.to_vec())];
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
        let turned: f64 = geo
            .iter()
            .map(|g| match g {
                Geo::Arc { radius, turn, length, .. } => turn * length / radius,
                Geo::Clothoid { k0, k1, length, .. } => 0.5 * (k0 + k1) * length,
                Geo::Line { .. } | Geo::Slerp { .. } | Geo::Spline { .. } | Geo::Arc3 { .. } | Geo::Carried { .. } => {
                    0.0
                }
            })
            .sum();
        assert!((turned + a + b).abs() < 1e-9, "the planned path turns by {turned} rad, the given one by {}", -a - b);
        // It is blended all the same, with shorter curves, and the tight arc moves in by less than its radius.
        assert!(
            geo.iter().any(|g| matches!(g, Geo::Clothoid { .. })) && reported > 0.0 && reported < tight,
            "{reported} m reported"
        );
        let points = plan(&axes, &start, &pieces, 1e-3, tolerance, ARC_SLACK).unwrap();
        assert!(distance(&points[points.len() - 1].1, &end) < 1e-9);
        println!("turned {turned} rad, off by {reported} m, {} pieces", geo.len());
    }

    /// A line that ends on the end of a stroke, at z = 0: its last pose came out at z = -2.8e-17, outside the
    /// range, and the controller refused the whole path. Planned poses stay within the ranges of the axes.
    #[test]
    fn a_path_onto_the_end_of_a_stroke_stays_within_the_range() {
        let axes = axes();
        let points = plan(&axes, &[0.278, 0.231], &[Piece::Line(vec![0.525, 0.0])], 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(points.iter().all(|p| p.1[1] >= 0.0), "ends at z = {:e}", points[points.len() - 1].1[1]);
        assert_eq!(points[points.len() - 1].1, [0.525, 0.0]);
        // A path that leaves the range for good is left as it is, for the controller to refuse.
        let beyond = plan(&axes, &[0.278, 0.231], &[Piece::Line(vec![0.525, -0.001])], 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(beyond[beyond.len() - 1].1[1] < -0.000_999);
    }

    /// A corner is stopped at: the speed at the corner of two lines at right angles is zero, and each line
    /// is the S-curve of a single move, whose time the profile test calculates by hand.
    #[test]
    fn a_corner_is_stopped_at() {
        let (axes, cycle) = (axes(), 1e-3);
        let points = plan(
            &axes,
            &[0.1, 0.1],
            &[Piece::Line(vec![0.5, 0.1]), Piece::Line(vec![0.5, 0.3])],
            cycle,
            0.0,
            ARC_SLACK,
        )
        .unwrap();
        let moves = [
            crate::profile::Move::new(&[0.1, 0.1], &[0.5, 0.1], &axes),
            crate::profile::Move::new(&[0.5, 0.1], &[0.5, 0.3], &axes),
        ];
        let duration = points[points.len() - 1].0;
        assert!((duration - moves[0].duration() - moves[1].duration()).abs() <= cycle, "{duration} s");
        let corner = (moves[0].duration() / cycle).round() as usize;
        assert!(
            distance(&points[corner].1, &[0.5, 0.1]) < 1e-6
                && distance(&points[corner + 1].1, &points[corner].1) < 1e-6
        );
        let peak = peak_rates(&points, cycle);
        assert!(
            peak[1][0] <= 8.0 * 1.001 && peak[1][1] <= 6.0 * 1.001 && peak[2][0] <= 100.1 && peak[2][1] <= 100.1,
            "{peak:?}"
        );
    }

    /// An arc that touches an end of the path or a corner: a line into a quarter arc of 0.1 m that ends the path,
    /// and the same with a corner after the arc (a line at right angles). The arc's end has to stay where it is
    /// given, so its circle shrinks by s and moves towards that end by s; after a quarter turn it is then apart
    /// from the line by s (1 - cos 90 degrees) = s, which is made e = L^2 / (24 r). With 0.1 mm these are the
    /// numbers of `transition_curves_let_the_path_enter_an_arc_at_speed`: L = sqrt(24 e r) = 15.49 mm, and the
    /// path enters the arc at (0.4 j r L)^(1/3) = 0.3957 m/s instead of 0.0707 m/s. The arc still ends exactly
    /// where it is given (the end of the path, or the corner, where the path stops), every planned pose is within
    /// the reported 0.1 mm of the given path, and the axis limits hold.
    #[test]
    fn an_arc_at_an_end_or_a_corner_gets_its_transition_curve() {
        let (axes, cycle, start, tolerance) = (axes(), 1e-3, [0.1, 0.35], 1e-4);
        // How far a pose is from the given path: the first line, the arc, or the line after the corner.
        let off = |p: &[f64]| {
            if p[0] <= 0.5 {
                (p[1] - 0.35).abs()
            } else if p[0] <= 0.6 {
                (distance(p, &[0.5, 0.25]) - 0.1).abs()
            } else {
                (p[1] - 0.25).abs()
            }
        };
        for (text, end) in [
            ("line,0.5,0.35\narc,0.6,0.25,0.5,0.25,cw", [0.6, 0.25]),
            ("line,0.5,0.35\narc,0.6,0.25,0.5,0.25,cw\nline,0.7,0.25", [0.7, 0.25]),
        ] {
            let pieces = parse(text).unwrap();
            let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
            let curves: Vec<f64> = geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).map(Geo::length).collect();
            assert!(curves.len() == 1 && (curves[0] / 0.01549 - 1.0).abs() < 5e-3, "{text}: curves {curves:?}");
            assert!(
                (reported / tolerance - 1.0).abs() < 2e-3 && reported <= tolerance,
                "{text}: {reported} m reported"
            );
            let arc = geo.iter().find(|g| matches!(g, Geo::Arc { .. })).unwrap();
            assert!(
                distance(&arc.at(arc.length())[0], &[0.6, 0.25]) < 1e-12
                    && distance(&arc.at(arc.length())[1], &[0.0, -1.0]) < 1e-12,
                "{text}: the arc ends elsewhere"
            );
            for pair in geo.windows(2).filter(|pair| !corner(&pair[0], &pair[1])) {
                let (before, after) = (pair[0].at(pair[0].length()), pair[1].at(0.0));
                let steps =
                    [distance(&before[0], &after[0]), distance(&before[1], &after[1]), distance(&before[2], &after[2])];
                assert!(steps[0] < 1e-11 && steps[1] < 1e-9 && steps[2] < 1e-7, "{text}: steps {steps:?}");
            }
            for tolerance in [0.0, tolerance] {
                let points = plan(&axes, &start, &pieces, cycle, tolerance, ARC_SLACK).unwrap();
                let peak = peak_rates(&points, cycle);
                for (i, axis) in axes.iter().enumerate() {
                    assert!(
                        peak[0][i] <= 1.001 * axis.max_vel
                            && peak[1][i] <= 1.001 * axis.max_acc
                            && peak[2][i] <= 1.001 * axis.max_jerk,
                        "{text}, axis {i}: {peak:?}"
                    );
                }
                let furthest = points.iter().map(|p| off(&p.1)).fold(0.0, f64::max);
                assert!(
                    furthest <= reported + 1e-9 && (tolerance == 0.0 || furthest > 0.5 * reported),
                    "{text}: {furthest} m off the path"
                );
                // The arc's end is passed exactly (the path stops there), and the path ends on its target.
                assert!(
                    points.iter().any(|p| distance(&p.1, &[0.6, 0.25]) < 1e-6)
                        && distance(&points[points.len() - 1].1, &end) < 1e-9,
                    "{text}"
                );
                // The speed where the path leaves the first line.
                let leaves = points.iter().position(|p| off(&p.1) > 1e-9 || p.1[0] > 0.5).unwrap();
                let speed = distance(&points[leaves].1, &points[leaves - 1].1) / cycle;
                let by_hand = if tolerance > 0.0 { 0.3957 } else { 0.0707 };
                assert!(
                    (speed - by_hand).abs() < 2e-3,
                    "{text}, tolerance {tolerance}: {speed} m/s into the arc, {by_hand} by hand"
                );
                println!(
                    "{text:?}, tolerance {tolerance}: {} s, {speed} m/s into the arc, off by {furthest} m",
                    points[points.len() - 1].0
                );
            }
        }
    }

    /// A line into a spline: along x to (0.3, 0.2), then one span to (0.39, 0.23), where the path ends. By hand
    /// (`spline`): the span leaves in the line's direction, d0 = (1, 0), and ends without curvature, so
    /// d1 = (3 chord - d0) / 2 with chord = (0.09, 0.03) / h, h = sqrt(0.009) = 94.87 mm, and its curvature at the
    /// junction is 3 dz / h^2 = 3 * 0.03 / 0.009 = 10 1/m.
    /// (a) Without a tolerance the curvature steps by 10 1/m there and the path passes at
    /// sqrt(0.5 j T / 10) = sqrt(0.5 * 100 * 0.001 / 10) = 0.0707 m/s.
    /// (b) With 0.1 mm the span is eased over l = sqrt(e / (0.01728 dk)) = sqrt(1e-4 / 0.1728) = 24.06 mm (half
    /// the span is 47.4 mm; the length needed at 0.4 m/s, 9 * 1.05 * 10 * 0.4^3 / (0.4 * 100) = 151 mm, is more),
    /// which moves it by 0.01728 * 10 * l^2 = 0.1 mm. At the junction its curvature is 0 and changes per distance
    /// by 9 * 10 / l = 3740.6 1/m^2 from the easing, plus the span's own change there, d0 x 6 c3 with
    /// c3 = (d0 + d1 - 2 chord) / h^2: (0.4743 - 0.6325) / 0.009 * 6 = -105.4 1/m^2, together 3635.2 1/m^2. With
    /// the margin of 1.05 the speed on the eased part is cbrt(0.4 j / (1.05 * 3635.2)) = 0.2189 m/s, three times
    /// the crawl. The planned poses stay within the reported 0.1 mm of the spline as given and within the axis
    /// limits, and the path still ends on the via point.
    #[test]
    fn a_spline_eased_into_a_line_is_entered_at_the_hand_calculated_speed() {
        let (axes, cycle, start) = (axes(), 1e-3, [0.1, 0.2]);
        let pieces = parse("line,0.3,0.2\nspline,0.39,0.23").unwrap();
        let geo = given(&start, &pieces, ARC_SLACK).unwrap().0;
        let Geo::Spline { c, .. } = &geo[1] else { panic!("a spline span") };
        let [d, d2, _] = poly_rates(c, 0.0);
        assert!((d[0] - 1.0).abs() < 1e-12 && d[1].abs() < 1e-12 && (d2[1] - 10.0).abs() < 1e-9, "{d:?} {d2:?}");
        let (eased, reported) = geometry(&axes, &start, &pieces, 1e-4, &axis_speed(&axes), ARC_SLACK).unwrap();
        let Geo::Spline { h: l, .. } = &eased[1] else { panic!("the eased part") };
        assert!(
            eased.len() == 3 && (l - 0.024056).abs() < 1e-5 && (reported - 1e-4).abs() < 1e-12,
            "{l} m eased, {reported} m reported"
        );
        for (tolerance, by_hand) in [(0.0, 0.0707), (1e-4, 0.2189)] {
            let points = plan(&axes, &start, &pieces, cycle, tolerance, ARC_SLACK).unwrap();
            let peak = peak_rates(&points, cycle);
            for (i, axis) in axes.iter().enumerate() {
                assert!(
                    peak[0][i] <= 1.001 * axis.max_vel
                        && peak[1][i] <= 1.001 * axis.max_acc
                        && peak[2][i] <= 1.001 * axis.max_jerk,
                    "tolerance {tolerance}, axis {i}: {peak:?}"
                );
            }
            let past = points.iter().position(|p| p.1[0] > 0.3).unwrap();
            let speed = distance(&points[past].1, &points[past - 1].1) / cycle;
            assert!(
                (speed / by_hand - 1.0).abs() < 0.01,
                "tolerance {tolerance}: {speed} m/s at the junction, {by_hand} by hand"
            );
            let line = polyline(&geo);
            let furthest = points.iter().map(|p| off_line(&line, &p.1)).fold(0.0, f64::max);
            assert!(
                furthest <= reported * (tolerance > 0.0) as u8 as f64 + 1e-7
                    && (tolerance == 0.0 || furthest > 0.9 * reported),
                "tolerance {tolerance}: {furthest} m off"
            );
            assert!(distance(&points[points.len() - 1].1, &[0.39, 0.23]) < 1e-9);
            println!(
                "tolerance {tolerance}: {} s, {speed} m/s at the junction, off by {furthest} m",
                points[points.len() - 1].0
            );
        }
    }

    /// Total length and total turning of a path.
    fn length_and_turning(geo: &[Geo]) -> (f64, f64) {
        let turned = |g: &Geo| match g {
            Geo::Arc { radius, turn, length, .. } => turn * length / radius,
            Geo::Clothoid { k0, k1, length, .. } => 0.5 * (k0 + k1) * length,
            Geo::Line { .. } | Geo::Slerp { .. } | Geo::Spline { .. } | Geo::Arc3 { .. } | Geo::Carried { .. } => 0.0,
        };
        (geo.iter().map(Geo::length).sum(), geo.iter().map(turned).sum())
    }

    /// The blended path is as long as the given one, but for what the transitions change: each curve replaces about
    /// its own length of the pieces beside it, and each arc moved in by at most the reported deviation is shorter by
    /// at most that times the angle it turns. And it turns by as much (a lost or added turn shows here).
    fn assert_blend_keeps_the_path(start: &[f64], pieces: &[Piece], tolerance: f64, what: &str) {
        let axes = axes();
        let (given, _) = geometry(&axes, start, pieces, 0.0, &axis_speed(&axes), ARC_SLACK).unwrap();
        let (planned, reported) = geometry(&axes, start, pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
        let ((given_length, given_turn), (planned_length, planned_turn)) =
            (length_and_turning(&given), length_and_turning(&planned));
        let curves: f64 = planned.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).map(Geo::length).sum();
        let allowance = curves + reported * given_turn.abs().max(planned_turn.abs()) + 1e-12;
        assert!(
            (planned_length - given_length).abs() <= allowance,
            "{what}: given {given_length} m, planned {planned_length} m, allowance {allowance} m"
        );
        assert!(
            (planned_turn - given_turn).abs() < 1e-6,
            "{what}: given turns {given_turn} rad, planned {planned_turn} rad"
        );
    }

    /// Two arcs on the same circle that together turn more than a whole turn (4 rad, then pi + 0.05 rad, radius
    /// 0.05 m), between two lines: their radii differ by rounding, so a transition curve was built between them,
    /// and what it took of the arcs wrapped by a whole turn: the planned path was 0.1953 m long for 0.5096 m given.
    /// Equal curvatures get no curve, and the path keeps its length and its turning.
    #[test]
    fn two_arcs_on_one_circle_keep_their_whole_turn() {
        let (centre, r) = ([0.5, 0.5], 0.05);
        let at = |angle: f64| vec![centre[0] + r * angle.cos(), centre[1] + r * angle.sin()];
        let (a1, a2) =
            (std::f64::consts::FRAC_PI_2 - 4.0, std::f64::consts::FRAC_PI_2 - 4.0 - std::f64::consts::PI - 0.05);
        let end = at(a2);
        let arc = |to: Vec<f64>| Piece::Arc { to, centre: centre.to_vec(), clockwise: true, plane: None };
        let pieces = [
            Piece::Line(vec![0.5, 0.55]),
            arc(at(a1)),
            arc(end.clone()),
            Piece::Line(vec![end[0] + 0.1 * a2.sin(), end[1] - 0.1 * a2.cos()]),
        ];
        let axes = axes();
        let given =
            length_and_turning(&geometry(&axes, &[0.45, 0.55], &pieces, 0.0, &axis_speed(&axes), ARC_SLACK).unwrap().0)
                .0;
        assert!((given - (0.05 + 0.05 * (4.0 + std::f64::consts::PI + 0.05) + 0.1)).abs() < 1e-9, "{given} m");
        assert_blend_keeps_the_path(&[0.45, 0.55], &pieces, 1e-4, "two arcs on one circle");
    }

    /// Random paths of lines and arcs that join in the same direction (arcs of 2 mm to 0.2 m, turning 0.05 to 6 rad
    /// either way, some continuing on the circle before them), blended with tolerances of 0.01 to 1 mm: every one
    /// keeps its length within what its transitions may change, and its turning.
    #[test]
    fn blended_random_paths_keep_their_length_and_turning() {
        let mut seed = 0x2545_F491_4F6C_DD1Du64;
        let mut random = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        for case in 0..400 {
            let (mut here, start_heading) = ([0.5, 0.5], random() * std::f64::consts::TAU);
            let mut heading = start_heading;
            let mut pieces = Vec::new();
            let mut last_arc: Option<([f64; 2], bool)> = None;
            for _ in 0..2 + (random() * 6.0) as usize {
                if random() < 0.35 {
                    let length = 0.001 + 0.1 * random();
                    here = [here[0] + length * heading.cos(), here[1] + length * heading.sin()];
                    pieces.push(Piece::Line(here.to_vec()));
                    last_arc = None;
                } else {
                    // On the circle before it half the time, else a new one turning either way.
                    let (centre, clockwise) = match last_arc {
                        Some(same) if random() < 0.5 => same,
                        _ => {
                            let (r, clockwise) = (0.002 + 0.2 * random(), random() < 0.5);
                            let side = if clockwise { -1.0 } else { 1.0 };
                            ([here[0] - side * r * heading.sin(), here[1] + side * r * heading.cos()], clockwise)
                        }
                    };
                    let (r, side) = (distance(&here, &centre), if clockwise { -1.0 } else { 1.0 });
                    let sweep = 0.05 + 5.95 * random();
                    let angle = (here[1] - centre[1]).atan2(here[0] - centre[0]) + side * sweep;
                    here = [centre[0] + r * angle.cos(), centre[1] + r * angle.sin()];
                    heading += side * sweep;
                    pieces.push(Piece::Arc { to: here.to_vec(), centre: centre.to_vec(), clockwise, plane: None });
                    last_arc = Some((centre, clockwise));
                }
            }
            pieces.push(Piece::Line(vec![here[0] + 0.05 * heading.cos(), here[1] + 0.05 * heading.sin()]));
            // A lead-in line onto the first piece, in its direction.
            let lead = [0.5 - 0.01 * start_heading.cos(), 0.5 - 0.01 * start_heading.sin()];
            let pieces = [&[Piece::Line(vec![0.5, 0.5])][..], &pieces].concat();
            for tolerance in [1e-5, 1e-4, 1e-3] {
                assert_blend_keeps_the_path(
                    &lead,
                    &pieces,
                    tolerance,
                    &format!("case {case}, tolerance {tolerance}: {pieces:?}"),
                );
            }
        }
    }

    /// No step in position, direction or curvature between two pieces that meet in their direction.
    fn assert_no_steps(geo: &[Geo], what: &str) {
        for pair in geo.windows(2).filter(|pair| !corner(&pair[0], &pair[1])) {
            let (before, after) = (pair[0].at(pair[0].length()), pair[1].at(0.0));
            let steps =
                [distance(&before[0], &after[0]), distance(&before[1], &after[1]), distance(&before[2], &after[2])];
            assert!(steps[0] < 1e-11 && steps[1] < 1e-9 && steps[2] < 1e-7, "{what}: steps {steps:?}");
        }
    }

    /// Every planned pose is within the reported deviation of the given path (and a part of it gets there), the axis
    /// limits hold (by differences, as above), the path ends on `end`, and it takes less time than as given (the gain
    /// is that of the junctions only: 5 % on a path that is mostly one arc at full speed). The planned poses.
    fn assert_blend_runs_within(
        axes: &[AxisInfo],
        start: &[f64],
        pieces: &[Piece],
        tolerance: f64,
        end: &[f64],
        what: &str,
    ) -> Vec<(f64, Vec<f64>)> {
        let (cycle, given) = (1e-3, geometry(axes, start, pieces, 0.0, &axis_speed(axes), ARC_SLACK).unwrap().0);
        let reported = deviation(axes, start, pieces, tolerance, ARC_SLACK).unwrap();
        assert!(reported > 0.0 && reported <= tolerance * (1.0 + 1e-9), "{what}: {reported} m reported");
        let (points, before) = (
            plan(axes, start, pieces, cycle, tolerance, ARC_SLACK).unwrap(),
            plan(axes, start, pieces, cycle, 0.0, ARC_SLACK).unwrap(),
        );
        let line = polyline(&given);
        let furthest = points.iter().map(|p| off_line(&line, &p.1)).fold(0.0, f64::max);
        assert!(
            furthest <= reported + 1e-7 && furthest > 0.5 * reported,
            "{what}: {furthest} m off, {reported} m reported"
        );
        for w in points.windows(4) {
            for (i, axis) in axes.iter().enumerate() {
                let p = [w[0].1[i], w[1].1[i], w[2].1[i], w[3].1[i]];
                assert!(
                    ((p[1] - p[0]) / cycle).abs() <= 1.001 * axis.max_vel
                        && ((p[2] - 2.0 * p[1] + p[0]) / cycle.powi(2)).abs() <= 1.001 * axis.max_acc,
                    "{what}, axis {i}"
                );
                assert!(
                    ((p[3] - 3.0 * p[2] + 3.0 * p[1] - p[0]) / cycle.powi(3)).abs() <= 1.001 * axis.max_jerk,
                    "{what}, axis {i}"
                );
            }
        }
        let (last, slower) = (points.len() - 1, before[before.len() - 1].0);
        assert!(
            distance(&points[last].1, end) < 1e-9 && points[last].0 < slower - 0.01,
            "{what}: {} s against {slower} s",
            points[last].0
        );
        println!("{what}: {} s against {slower} s, off by {furthest} m, {reported} m reported", points[last].0);
        points
    }

    /// The pieces of a line, an arc and a line on three axes, in the plane through (0, 0, -0.85) along x and along
    /// (0, cos 30, sin 30) (tilted by 30 degrees about x, in no plane of two axes): along x onto the circle of 0.1 m
    /// around that point, a quarter of it counter-clockwise, then 0.15 m on in its direction. The start, the plane's
    /// point and its two directions.
    fn tilted_path() -> (Vec<f64>, Vec<Piece>, [[f64; 3]; 3]) {
        let (c, e1, e2, r) =
            ([0.0, 0.0, -0.85], [1.0, 0.0, 0.0], [0.0, 30f64.to_radians().cos(), 30f64.to_radians().sin()], 0.1);
        let at = |a: f64, b: f64| (0..3).map(|i| c[i] + a * e1[i] + b * e2[i]).collect::<Vec<f64>>();
        let pieces = vec![
            Piece::Line(at(0.0, -r)),
            Piece::Arc { to: at(r, 0.0), centre: c.to_vec(), clockwise: false, plane: None },
            Piece::Line(at(r, 0.15)),
        ];
        (at(-0.2, -r), pieces, [c, e1, e2])
    }

    /// Transition curves on three axes, on `tilted_path` with a tolerance of 0.1 mm (the delta's limits: 3 m/s,
    /// 50 m/s^2, 2500 m/s^3). By hand: on the arc the speed is sqrt(0.8 a r) = sqrt(0.8 * 50 * 0.1) = 2 m/s, whose
    /// entry would need a curve of v^3 dk / (0.4 j) = 8 * 10 / 1000 = 80 mm; the tolerance allows
    /// L = sqrt(24 e r) = sqrt(24 * 1e-4 * 0.1) = 15.49 mm, so the arc moves in by e = L^2 / (24 r) = 0.1 mm to a radius
    /// of 99.9 mm. Both curves are 15.49 mm, every piece and every planned pose lies in the tilted plane, there is no
    /// step in position, direction or curvature, every pose is within the reported 0.1 mm of the given path and the
    /// path is faster than as given. Then a second arc of 0.05 m in another plane (x = 0.1, through the last line)
    /// and a line out of it: the line between the arcs lies in both planes and is shared out, so all four junctions get
    /// their curve (the second arc's in its own plane), with the same checks.
    #[test]
    fn transition_curves_on_three_axes_lie_in_the_plane_of_the_arc() {
        let (axes, tolerance) = (axes3(), 1e-4);
        let (start, pieces, [c, e1, e2]) = tilted_path();
        let normal = cross3(e1, e2);
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
        assert!((reported - 1e-4).abs() < 1e-12, "{reported} m reported, 0.1 mm by hand");
        let curves: Vec<f64> = geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).map(Geo::length).collect();
        assert!(
            curves.len() == 2 && curves.iter().all(|l| (l / 0.01549 - 1.0).abs() < 5e-3),
            "curves {curves:?}, 15.49 mm by hand"
        );
        assert!(
            geo.iter().any(|g| matches!(g, Geo::Arc3 { radius, .. } if (radius - 0.0999).abs() < 1e-12)),
            "the arc moved in by 0.1 mm"
        );
        assert_no_steps(&geo, "tilted");
        let in_plane = |p: &[f64]| dot3([p[0] - c[0], p[1] - c[1], p[2] - c[2]], normal).abs();
        let points = assert_blend_runs_within(
            &axes,
            &start,
            &pieces,
            tolerance,
            &[0.1, 0.15 * e2[1], -0.85 + 0.15 * e2[2]],
            "tilted",
        );
        let off_plane = points.iter().map(|p| in_plane(&p.1)).fold(0.0, f64::max);
        assert!(off_plane < 1e-12, "{off_plane} m off the plane");

        // On out of the last line into an arc in the plane x = 0.1: its centre 0.05 m along the first plane's normal
        // (0, -sin 30, cos 30), a quarter turn towards e2, and 0.1 m on along that normal.
        let q = [0.1, 0.15 * e2[1], -0.85 + 0.15 * e2[2]];
        let centre: Vec<f64> = (0..3).map(|i| q[i] + 0.05 * normal[i]).collect();
        let end: Vec<f64> = (0..3).map(|i| centre[i] + 0.05 * e2[i] + 0.1 * normal[i]).collect();
        let more = [
            pieces,
            vec![
                Piece::Arc {
                    to: (0..3).map(|i| centre[i] + 0.05 * e2[i]).collect(),
                    centre,
                    clockwise: false,
                    plane: None,
                },
                Piece::Line(end.clone()),
            ],
        ]
        .concat();
        let (geo, _) = geometry(&axes, &start, &more, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
        assert_eq!(geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).count(), 4);
        assert_no_steps(&geo, "two planes");
        assert_blend_runs_within(&axes, &start, &more, tolerance, &end, "two planes");
    }

    /// One curve length per arc: a line, a quarter arc of 0.1 m, a line, a quarter arc of 20 mm, a line, with 1 mm.
    /// By hand (axes as above, 100 m/s^3): on the wide arc 0.4 m/s (the axis limit), its curves
    /// L = v^3 dk / (0.4 j) = 0.064 * 10 / 40 = 16 mm (the tolerance allows sqrt(24 * 1e-3 * 0.1) = 49 mm); on the
    /// tight arc the jerk decides, v = (0.4 j r^2)^(1/3) = (40 * 0.0004)^(1/3) = 0.252 m/s, and
    /// L = 0.016 * 50 / 40 = 20 mm (allowed: sqrt(24 * 1e-3 * 0.02) = 21.9 mm). One length for the whole path made
    /// both 20 mm. The tight arc moves in by e = L^2 / (24 r) = 0.0004 / 0.48 = 0.833 mm, the wide one by
    /// 0.000256 / 2.4 = 0.107 mm; the larger is reported.
    #[test]
    fn each_arc_gets_the_curve_its_own_junctions_need() {
        let (axes, start, tolerance) = (axes(), [0.1, 0.35], 1e-3);
        let pieces = parse(
            "line,0.5,0.35
arc,0.6,0.25,0.5,0.25,cw
line,0.6,0.15
arc,0.58,0.13,0.58,0.15,cw
line,0.3,0.13",
        )
        .unwrap();
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
        let curves: Vec<f64> = geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).map(Geo::length).collect();
        assert_eq!(curves.len(), 4);
        println!("curves {curves:?} m");
        assert!(curves[..2].iter().all(|l| (l / 0.016 - 1.0).abs() < 5e-3), "{curves:?}: the wide arc's 16 mm by hand");
        // Fitted exactly, 19.67 mm: e = L^2 / (24 r) is the first term, and a curve as long as the radius turns 0.5 rad.
        assert!(
            curves[2..].iter().all(|l| (l / 0.020 - 1.0).abs() < 0.02),
            "{curves:?}: the tight arc's 20 mm by hand"
        );
        assert!((reported / 0.833e-3 - 1.0).abs() < 2e-3, "{reported} m reported, 0.833 mm by hand");
        assert_no_steps(&geo, "two arcs");
        assert_blend_runs_within(&axes, &start, &pieces, tolerance, &[0.3, 0.13], "two arcs");
    }

    /// An arc fixed at one end with an arc at its other end: the path starts on a quarter arc of 0.1 m (its start, where
    /// the machine stands, stays), which hands over to a quarter arc of 50 mm turning the other way (an S), or the same
    /// way, and then to a line. The first arc shrinks by s and moves towards its start, s (1 - cos 90 degrees) = e:
    /// both junctions get their curve, the first arc still leaves the start along +x, no step anywhere, every pose
    /// within the reported deviation (at most 0.1 mm), faster than as given.
    #[test]
    fn an_arc_fixed_at_one_end_gets_its_curve_towards_an_arc() {
        let (axes, start, tolerance) = (axes(), [0.3, 0.5], 1e-4);
        for (text, end) in [
            ("arc,0.4,0.4,0.3,0.4,cw\narc,0.45,0.35,0.45,0.4,ccw\nline,0.7,0.35", [0.7, 0.35]),
            ("arc,0.4,0.4,0.3,0.4,cw\narc,0.35,0.35,0.35,0.4,cw\nline,0.1,0.35", [0.1, 0.35]),
        ] {
            let pieces = parse(text).unwrap();
            let (geo, _) = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
            assert_eq!(geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).count(), 2, "{text}");
            let [from, dir, _] = geo[0].at(0.0);
            assert!(distance(&from, &start) < 1e-12 && distance(&dir, &[1.0, 0.0]) < 1e-12, "{text}: {from:?} {dir:?}");
            assert_no_steps(&geo, text);
            assert_blend_runs_within(&axes, &start, &pieces, tolerance, &end, text);
        }
    }

    /// An arc fixed at one end that turns three quarters: a line into a 0.1 m arc that ends the path after 270 degrees.
    /// Halfway round its smaller circle is 2 s inside the old one, so s is at most half the tolerance: with 0.1 mm,
    /// s = 0.05 mm, the gap at the free end e = s (1 - cos 270 degrees) = 0.05 mm, the curve
    /// L = sqrt(24 e r) = sqrt(24 * 5e-5 * 0.1) = 10.95 mm (shorter than the 16 mm the speed asks for), and the reported
    /// deviation is 2 s = 0.1 mm. The arc still ends on (0.4, 0.25) heading +y, and the path runs as above.
    #[test]
    fn an_arc_fixed_at_one_end_that_turns_three_quarters_gets_its_curve() {
        let (axes, start, tolerance) = (axes(), [0.1, 0.35], 1e-4);
        let pieces = parse("line,0.5,0.35\narc,0.4,0.25,0.5,0.25,cw").unwrap();
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
        let curves: Vec<f64> = geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).map(Geo::length).collect();
        assert!(curves.len() == 1 && (curves[0] / 0.010954 - 1.0).abs() < 5e-3, "{curves:?}, 10.95 mm by hand");
        assert!((reported / 1e-4 - 1.0).abs() < 1e-3 && reported <= tolerance, "{reported} m reported, 0.1 mm by hand");
        let [end, dir, _] = geo[geo.len() - 1].at(geo[geo.len() - 1].length());
        assert!(distance(&end, &[0.4, 0.25]) < 1e-12 && distance(&dir, &[0.0, 1.0]) < 1e-12, "{end:?} {dir:?}");
        assert_no_steps(&geo, "three quarters");
        assert_blend_runs_within(&axes, &start, &pieces, tolerance, &[0.4, 0.25], "three quarters");
    }

    /// The halving for a piece's top speed ends where nothing above a low of 0 fits: before 15 November it halved the
    /// high down to the smallest number, whose middle with 0 rounds to 0, and looped for ever (a line of the four-arm
    /// delta hung its time-optimal cycle). It ends with the low; and finds a top that fits as before.
    #[test]
    fn the_search_for_a_top_speed_ends_where_nothing_above_zero_fits() {
        assert_eq!(highest_fitting(0.0, 1.0, |top| top == 0.0), 0.0);
        let found = highest_fitting(0.0, 1.0, |top| top <= 0.3);
        assert!((found - 0.3).abs() < 1e-9, "{found}");
    }

    /// Places with the same acceleration bound A = 10 m/s^2 both ways at any speed and a top of 1 m/s, except one of
    /// 0.5 m/s in the middle, 10 mm apart.
    fn dip(jerk: f64) -> (Vec<Place>, Vec<f64>) {
        let places: Vec<Place> = (0..41)
            .map(|k| Place {
                rows: vec![[1.0, 0.0, 0.0, -10.0, 10.0]],
                low: Vec::new(),
                turn: Vec::new(),
                curves: Arc::from([]),
                guide: Vec::new(),
                speed: Vec::new(),
                bends: Vec::new(),
                top: if k == 20 { 0.5 } else { 1.0 },
                scale: 1.0,
                budget: Vec::new(),
                peak: f64::INFINITY,
            })
            .collect();
        let x = smoothed(&places, 0.01, jerk, 1.0);
        (places, x)
    }

    /// A piece whose speed curve falls faster than the jerk could follow, but stays far above what the piece reaches:
    /// tops from 4 to 2 m/s over 0.4 m (the curve slows at (16 - 4) / (2 * 0.4) = 15 m/s^2, which 20 m/s^3 cannot
    /// follow from rest), accelerations within 50 m/s^2. Rest to rest the jerk alone bounds it: four phases of
    /// T = (d / (2 j))^(1/3) = (0.4 / 40)^(1/3) = 0.215443 s, 4.31 m/s^2 and 0.928 m/s at most, 0.861774 s in all. Before
    /// 15 November the run counted on the curve's slowing at its speed and stayed at rest: the piece was refused as a
    /// crawl (a turn about z alone on the six-axis platform on cranks, whose motors' speed limit falls over the turn).
    #[test]
    fn a_piece_under_a_steeply_falling_speed_curve_takes_the_hand_calculated_time() {
        let places: Vec<Place> = (0..41)
            .map(|k| Place {
                rows: vec![[1.0, 0.0, 0.0, -50.0, 50.0]],
                low: Vec::new(),
                turn: Vec::new(),
                curves: Arc::from([]),
                guide: Vec::new(),
                speed: Vec::new(),
                bends: Vec::new(),
                top: 4.0 - 2.0 * k as f64 / 40.0,
                scale: 1.0,
                budget: Vec::new(),
                peak: f64::INFINITY,
            })
            .collect();
        let limits = piece_limits_of(places, 0.01, 20.0).unwrap();
        let knots = piece_knots(&limits, 0.4, [0.0, 0.0], 1e-3, true).unwrap();
        let [t, s, v, _] = knots[knots.len() - 1];
        assert!((t - 0.861774).abs() < 2e-3 && s == 0.4 && v.abs() < 1e-9, "{t} s, {s} m, {v} m/s");
        let fastest = knots.iter().map(|k| k[2]).fold(0.0, f64::max);
        assert!((fastest - 0.928318).abs() < 5e-3, "{fastest} m/s");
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

    /// The angle (rad) between two orientations given as rotation vectors: 2 acos |q . q'| for their quaternions.
    fn angle_between(a: &[f64], b: &[f64]) -> f64 {
        let (qa, qb) = (crate::rigid::quaternion([a[0], a[1], a[2]]), crate::rigid::quaternion([b[0], b[1], b[2]]));
        2.0 * qa.iter().zip(qb).map(|(x, y)| x * y).sum::<f64>().abs().clamp(0.0, 1.0).acos()
    }

    /// An arc in tool space whose orientation turns from (1.2, 0, 0) to (0, 1.0, 0.8) rad, about an axis that changes
    /// per component of the rotation vector: by slerp the tool turns about one fixed axis at an even rate, so the angle
    /// between its orientations at equal distances along the arc is the same all along it (a quarter circle of radius
    /// 0.1 m, 10 steps). Evenly per component of the rotation vector it would differ between the steps (by 1e-6 of a
    /// step for small turns such as (0.3, 0, 0) to (0, 0.8, 0.5); more for these).
    #[test]
    fn a_tool_space_arc_turns_the_tool_at_an_even_rate() {
        let (from, to) = ([0.1, 0.0, 0.0, 1.2, 0.0, 0.0], [0.0, 0.1, 0.0, 0.0, 1.0, 0.8]);
        let Some(Geo::Carried { arc, from: tail, by, length, .. }) = arc_on(&from, &to, &[0.0; 3], false, None) else {
            panic!("an arc")
        };
        let arm = Geo::Carried { arc, from: tail, by, length, turn: Some(0) };
        let steps: Vec<f64> = (0..10)
            .map(|k| {
                angle_between(
                    &arm.at(length * k as f64 / 10.0)[0][3..],
                    &arm.at(length * (k + 1) as f64 / 10.0)[0][3..],
                )
            })
            .collect();
        let whole = angle_between(&from[3..], &to[3..]);
        for step in &steps {
            assert!((step - whole / 10.0).abs() < 1e-9, "{steps:?} against {}", whole / 10.0);
        }
        // Per component it is not even.
        let mut line = arm.clone();
        if let Geo::Carried { turn, .. } = &mut line {
            *turn = None;
        }
        let uneven: Vec<f64> = (0..10)
            .map(|k| {
                angle_between(
                    &line.at(length * k as f64 / 10.0)[0][3..],
                    &line.at(length * (k + 1) as f64 / 10.0)[0][3..],
                )
            })
            .collect();
        assert!(uneven.iter().any(|s| (s - whole / 10.0).abs() > 1e-4), "{uneven:?}");
    }

    /// The axis-rate rows of a slerp take its real rates: from the rotation vector (0.5, 0, 0) to (0, 0.9, 0.3), the
    /// largest rate of each component per distance along the piece is found by 20 001 central differences of the slerp
    /// (`rigid::slerp`, the quaternion formula of Shoemake), and `limits` gives the limit 1 over it for a row along that
    /// component, within 1e-4.
    #[test]
    fn a_slerps_axis_rate_rows_take_the_largest_rate_along_it() {
        let (from, to) = ([0.0, 0.0, 0.0, 0.5, 0.0, 0.0], [0.1, 0.0, 0.0, 0.0, 0.9, 0.3]);
        let length = from.iter().zip(&to).map(|(f, t)| (t - f) * (t - f)).sum::<f64>().sqrt();
        let piece = Geo::Slerp { from: from.to_vec(), to: to.to_vec(), length, at: 3 };
        for axis in 3..6 {
            let row: Vec<f64> = (0..6).map(|k| (k == axis) as u8 as f64).collect();
            // The speed row alone: the bend's own caps (`sampled`) out of the way.
            let bounds: [Bounds; 3] = [vec![(row.clone(), 1.0)], vec![(row.clone(), 1e9)], vec![(row, 1e9)]];
            let h = 1e-6;
            let rate = |t: f64| {
                let at = |t: f64| crate::rigid::slerp([0.5, 0.0, 0.0], [0.0, 0.9, 0.3], t)[axis - 3];
                (at(t + h) - at(t - h)) / (2.0 * h) / length
            };
            let most = (0..=20_000).map(|k| rate(k as f64 / 20_000.0).abs()).fold(0.0, f64::max);
            let [v, ..] = limits(&piece, &bounds);
            assert!((v * most - 1.0).abs() < 1e-4, "axis {axis}: {v} against {}", 1.0 / most);
        }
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

    /// A tool-space line from the orientation (3, 0, 0) to (0, 0, 1) rad (and 10 mm), planned within the axis limits
    /// (rotation axes 3 rad/s, 5 rad/s^2, 1e4 rad/s^3): its slerp bends its rotation vector by up to 0.375 per rad, which
    /// at 2.5 rad/s along it is 2.3 rad/s^2 beside the ramps'. Read from the plan's poses (second differences over 1 ms,
    /// independent of `limits`), no rotation axis goes beyond its 5 rad/s^2 (measured 4.68); with the bend left out (P2
    /// = P3 = 0 in `sampled`, the chord's rule) the plan reached 5.27 rad/s^2.
    #[test]
    fn a_slerp_planned_within_the_axis_limits_keeps_its_axes_accelerations() {
        let axis = |id: &'static str, rotation: bool| AxisInfo {
            id,
            key: "",
            unit: "",
            min: -10.0,
            max: 10.0,
            max_vel: if rotation { 3.0 } else { 10.0 },
            max_acc: if rotation { 5.0 } else { 1e3 },
            max_jerk: if rotation { 1e4 } else { 1e6 },
        };
        let axes = [
            axis("x", false),
            axis("y", false),
            axis("z", false),
            axis("rx", true),
            axis("ry", true),
            axis("rz", true),
        ];
        let start = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0];
        let points =
            plan(&axes, &start, &[Piece::Line(vec![0.01, 0.0, 0.0, 0.0, 0.0, 1.0])], 1e-3, 0.0, ARC_SLACK).unwrap();
        let worst = points
            .windows(3)
            .map(|w| (3..6).map(|i| (w[2].1[i] - 2.0 * w[1].1[i] + w[0].1[i]).abs() / 1e-6).fold(0.0, f64::max))
            .fold(0.0, f64::max);
        assert!(worst <= 5.0 * (1.0 + 1e-6), "{worst} rad/s^2");
    }

    /// A table of 1 kg on two linear axes, each driven by a motor through a pinion of 10 mm (100 rad per m): the motor's
    /// torque per acceleration is 0.01 N m per m/s^2.
    struct Table {
        axes: [AxisInfo; 2],
        motors: [sim_core::MotorInfo; 2],
        /// The load's frequency of the drive trains (Hz) at x < 0 and at x >= 0; 0: rigid.
        train_hz: [f64; 2],
    }

    impl Machine for Table {
        fn axes(&self) -> &[AxisInfo] {
            &self.axes
        }
        fn motors(&self) -> &[sim_core::MotorInfo] {
            &self.motors
        }
        fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
            (motors[0], motors[1]) = (tool[0] / 0.01, tool[1] / 0.01);
        }
        fn forward(&self, motors: &[f64], tool: &mut [f64]) {
            (tool[0], tool[1]) = (motors[0] * 0.01, motors[1] * 0.01);
        }
        fn state_len(&self) -> usize {
            4
        }
        fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
            *state = vec![tool[0], tool[1], 0.0, 0.0];
            torque.fill(0.0);
        }
        fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
            out.copy_from_slice(&[s[2], s[3], torque[0] / 0.01, torque[1] / 0.01]);
        }
        fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
            pos.copy_from_slice(&s[..2]);
            vel.copy_from_slice(&s[2..]);
        }
        fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
            s[2..].copy_from_slice(vel);
        }
        fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
            (pos[0], pos[1], vel[0], vel[1]) = (s[0] / 0.01, s[1] / 0.01, s[2] / 0.01, s[3] / 0.01);
        }
        fn feedforward_torque(&self, _: &[f64], acc: &[f64], out: &mut [f64]) {
            (out[0], out[1]) = (acc[0] * 0.01, acc[1] * 0.01);
        }
        fn energy(&self, s: &[f64]) -> f64 {
            0.5 * (s[2] * s[2] + s[3] * s[3])
        }
        fn trains(&self, pose: &[f64]) -> Vec<Option<sim_core::Train>> {
            let hz = self.train_hz[(pose[0] >= 0.0) as usize];
            vec![(hz > 0.0).then_some(sim_core::Train { hz, load_share: 0.5 }); 2]
        }
        fn set_payload_attached(&mut self, _: bool) {}
        fn signal_infos(&self) -> Vec<sim_core::SignalInfo> {
            Vec::new()
        }
        fn base_signals(&self, _: &[f64], _: &[f64], _: &mut Vec<f64>) {}
        fn scene(&self, _: &[f64], _: &mut sim_core::Scene) {}
    }

    /// The share kept back of the speed ratings is the one of the place's own pose (`PlanLimits::kept_at`), not the
    /// start's. On the `Table` the motors' inertia is J = 1e-4 kg m^2 (0.01 N m per m/s^2 over 100 rad per m, twice),
    /// their peak torque 3.8 N m, so a = 3.8 / 1e-4 = 38000 rad/s^2; the loops' precontrol is full (the loop's own share
    /// is the least, 0.01), the jerk limit far quicker than the trains' swing, so each adds the swing after a step of a:
    /// s a / (w sqrt(1 - s)) with s = 0.5, w = 2 pi f, over the top speed 400 rad/s. A train of 30 Hz on the left and
    /// 60 Hz on the right: 142.56 rad/s, 0.3564 and so 0.3664 kept back on the left; 71.28 rad/s, 0.1782 and 0.1882 on
    /// the right (with the start pose's share, taken at x = 0.1 on the right, the left would keep 0.1882 back).
    #[test]
    fn the_share_kept_back_is_taken_at_the_place_not_the_start() {
        let axis =
            |id| AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 10.0, max_acc: 1e4, max_jerk: 1e12 };
        let motor = |id| sim_core::MotorInfo { id, key: "" };
        let table = Table { axes: [axis("x"), axis("y")], motors: [motor("a"), motor("b")], train_hz: [30.0, 60.0] };
        let mut plan = PlanLimits::new(1.0, [0.0; 3]);
        plan.loops = vec![LoopKeep { ki: 100.0, torque_ff: 1.0, peak_torque: 3.8, max_speed: 400.0 }; 2];
        let by_hand = |hz: f64| {
            let w = std::f64::consts::TAU * hz;
            SPEED_KEPT + 0.5 * 38000.0 / (w * 0.5_f64.sqrt()) / 400.0
        };
        for (x, hz) in [(-0.1, 30.0), (0.1, 60.0)] {
            let kept = plan.kept_at(&table, &[x, 0.0]);
            assert!((kept / by_hand(hz) - 1.0).abs() < 1e-4, "x = {x}: {kept} against {} by hand", by_hand(hz));
        }
        assert!((by_hand(30.0) - 0.3664).abs() < 1e-4 && (by_hand(60.0) - 0.1882).abs() < 1e-4);
    }

    /// The transition curves are sized with the motors' torque at the speed the piece runs at (`motor_limits`). On the
    /// `Table` a half circle of r = 0.05 m from the bottom, ccw, turns each motor at up to 100 v; the arc's speed is
    /// sqrt(0.8 a r) (`curved`) with a = T(100 v) / 0.01 for the motor's torque T, 3.8 N m up to 314 rad/s and falling
    /// to 0 at 420 (the test drive). With the whole torque that is sqrt(0.8 * 0.05 * 380) = 3.899 m/s, 390 rad/s, on the
    /// falling part: there 106 v^2 = 15.2 (420 - 100 v), v = 3.3958 m/s (340 rad/s). Without the fall (no-load speed
    /// far up) it is 3.899.
    #[test]
    fn the_transition_speed_takes_the_motors_torque_at_the_speed_it_runs_at() {
        let axis =
            |id| AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 10.0, max_acc: 1e4, max_jerk: 1e12 };
        let motor = |id| sim_core::MotorInfo { id, key: "" };
        let table = Table { axes: [axis("x"), axis("y")], motors: [motor("a"), motor("b")], train_hz: [0.0, 0.0] };
        let r = 0.05;
        let arc = Geo::Arc {
            centre: [0.0, 0.0],
            radius: r,
            from_angle: -std::f64::consts::FRAC_PI_2,
            turn: 1.0,
            length: std::f64::consts::PI * r,
        };
        let plan = PlanLimits::new(1.0, [0.0; 3]);
        let speed = |drive: &DriveParams| {
            let drives = [drive, drive];
            motor_limits(&table, &drives, &plan, [f64::NEG_INFINITY, f64::INFINITY, 1.0])(&arc)[0]
        };
        let falling = crate::drive::tests::params();
        let hand = (-1520.0 + (1520.0_f64.powi(2) + 4.0 * 106.0 * 6384.0).sqrt()) / 212.0;
        assert!((speed(&falling) - hand).abs() < 1e-9, "{} against {hand} m/s", speed(&falling));
        let level = DriveParams { rated_speed: 1e4, no_load_speed: 2e4, max_speed: 1e4, ..falling.clone() };
        assert!((speed(&level) - 15.2_f64.sqrt()).abs() < 1e-9, "{} m/s", speed(&level));
    }

    /// Tops that fit in two ranges, [0, 1] and [4, 5] (a speed curve with two humps and a dip between them), are found in
    /// the higher range: 5, where the halving from 0 alone settles at 1 (its first try, 3, does not fit); with one range
    /// the result is the same as the halving's.
    #[test]
    fn the_highest_fitting_top_is_searched_in_every_range() {
        let two = |x: f64| x <= 1.0 || (4.0..=5.0).contains(&x);
        assert!((highest_fitting_scan(0.0, 6.0, two) - 5.0).abs() < 1e-8);
        assert!((highest_fitting(0.0, 6.0, two) - 1.0).abs() < 1e-8);
        let one = |x: f64| x <= 2.5;
        assert!((highest_fitting_scan(0.0, 6.0, one) - highest_fitting(0.0, 6.0, one)).abs() < 1e-8);
        assert_eq!(highest_fitting_scan(0.0, 2.0, one), 2.0);
    }

    /// The speed curve a piece follows around a slow place. With a jerk too high to matter, the squared speed may change
    /// by 2 * 0.01 m * 0.9 * 10 m/s^2 = 0.18 m^2/s^2 from place to place, so from the dip's 0.25 it rises 0.43, 0.61,
    /// 0.79, 0.97 to the tops' 1 on either side. With 50 m/s^3 the bends hold too: |x'' spacing^2| <= 2 * 0.5 * 50 *
    /// 0.01^2 / v, never above a top, never below the dip.
    #[test]
    fn the_speed_curve_comes_down_to_a_slow_place_within_its_acceleration_and_jerk() {
        let (_, x) = dip(1e9);
        for (i, want) in [0.25, 0.43, 0.61, 0.79, 0.97, 1.0, 1.0].iter().enumerate() {
            assert!((x[20 + i] - want).abs() < 1e-12 && (x[20 - i] - want).abs() < 1e-12, "{i}: {x:?}");
        }
        let (places, x) = dip(50.0);
        let lowest = x.iter().fold(f64::INFINITY, |a: f64, b| a.min(*b));
        assert!((lowest - 0.25).abs() < 1e-12 && x.iter().zip(&places).all(|(x, p)| *x <= p.top * p.top), "{x:?}");
        for k in 1..40 {
            let bend = (x[k - 1] + x[k + 1] - 2.0 * x[k]).abs() * x[k].sqrt() / (2.0 * 0.5 * 50.0 * 1e-4);
            let slope = (x[k + 1] - x[k]).abs() / (2.0 * 0.01 * 0.9 * 10.0);
            assert!(bend <= 1.0 + 1e-4 && slope <= 1.0 + 1e-9, "at {k}: bend {bend}, slope {slope}, {x:?}");
        }
        // The jerk makes the dip wider than the acceleration alone: the curve is lower beside it.
        assert!(x[21] < 0.43 - 0.01 && x[24] < 0.97, "{x:?}");
    }

    /// A right-angled corner rounded within a tolerance e of 1 mm (`round_corners`): the curve's middle is 3 d sin(90°) /
    /// 16 = 3 d / 16 off each line, so d = 16 e / 3 = 5.333 mm, and there it turns at a radius of sqrt(2) d / 3 = 16
    /// sqrt(2) e / 9 = 2.514 mm (`corner_curve`: moving at (ta + tb) / 2, |.| = 1 / sqrt(2), turning at 3 (tb - ta) /
    /// (4 d), |.| = 3 sqrt(2) / (4 d), at right angles: k = 3 sqrt(2) / (2 d)). The lines are cut back by d, the planned
    /// path keeps within the tolerance of the two lines and no longer stops at the corner.
    #[test]
    fn a_right_angled_corner_is_rounded_within_the_tolerance_at_the_hand_calculated_radius() {
        let (axes, start, e) = (axes(), [0.1, 0.1], 1e-3);
        let pieces = parse("line,0.5,0.1\nline,0.5,0.5").unwrap();
        let rounded = Tolerance { path: 0.0, corner: e };
        let (geo, reported) = geometry(&axes, &start, &pieces, rounded, &axis_speed(&axes), ARC_SLACK).unwrap();
        let (d, radius) = (16.0 * e / 3.0, 16.0 * 2f64.sqrt() * e / 9.0);
        assert!((d - 5.3333e-3).abs() < 1e-7 && (radius - 2.5142e-3).abs() < 1e-7);
        assert!((reported - e).abs() < 1e-12, "{reported} m reported");
        let [Geo::Line { length: first, .. }, curve @ Geo::Spline { .. }, Geo::Line { from, length: last, .. }] =
            &geo[..]
        else {
            panic!("a line, the corner's curve and a line");
        };
        assert!((first - (0.4 - d)).abs() < 1e-12 && (last - (0.4 - d)).abs() < 1e-12, "{first} m, {last} m");
        let ([begin, ..], [end, ..]) = (curve.at(0.0), curve.at(curve.length()));
        assert!(distance(&begin, &[0.5 - d, 0.1]) < 1e-12 && distance(&end, from) < 1e-12, "{begin:?} {end:?}");
        let [middle, _, turning] = curve.at(0.5 * curve.length());
        let off = (0.5 - middle[0]).min(middle[1] - 0.1);
        assert!((off - e).abs() < 1e-12 && (1.0 / norm(&turning) - radius).abs() < 1e-9, "{off} m, {turning:?}");
        // Planned within the axis limits: never off the two lines by more than the tolerance, and moving at every
        // cycle between its start and its end; stopped at the corner, one cycle moves the tool by a few 1e-8 m only.
        let step = |points: &[(f64, Vec<f64>)]| {
            points[5..points.len() - 5].windows(2).map(|w| distance(&w[0].1, &w[1].1)).fold(f64::INFINITY, f64::min)
        };
        let points = plan(&axes, &start, &pieces, 1e-3, rounded, ARC_SLACK).unwrap();
        let furthest = points.iter().map(|(_, p)| (0.5 - p[0]).min(p[1] - 0.1).max(0.0)).fold(0.0, f64::max);
        let stopped = plan(&axes, &start, &pieces, 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(furthest <= e * (1.0 + 1e-9) && step(&points) > 1e-6 && step(&stopped) < 1e-7, "{furthest} m off");
    }

    /// An arc on four axes: on the first three a quarter circle of 0.1 m from +x to +y (L = 0.05 pi = 0.15708 m), and the
    /// fourth (a turn) carried from 0 to 1 rad evenly with the distance along it. The piece counts the distance on all
    /// four, sqrt(L^2 + 1^2) = 1.01226, so at a share w of it the arc is at the angle w pi / 2 and the fourth axis at w:
    /// the fourth axis is linear in the arc's length. The direction has length 1, as on a line.
    #[test]
    fn a_four_axis_arc_keeps_its_fourth_axis_linear_in_the_arc_length() {
        let pieces = parse("arc,0.0,0.1,0.0,1.0,0.0,0.0,0.0,ccw").unwrap();
        assert_eq!(
            pieces[0],
            Piece::Arc { to: vec![0.0, 0.1, 0.0, 1.0], centre: vec![0.0; 3], clockwise: false, plane: None }
        );
        let (geo, off) = given(&[0.1, 0.0, 0.0, 0.0], &pieces, ARC_SLACK).unwrap();
        let length = (0.05f64 * std::f64::consts::PI).hypot(1.0);
        assert!((length - 1.01226).abs() < 1e-5 && (geo[0].length() - length).abs() < 1e-12 && off < 1e-12);
        for k in 0..=8 {
            let w = k as f64 / 8.0;
            let [pose, dir, _] = geo[0].at(w * length);
            let angle = pose[1].atan2(pose[0]);
            assert!(
                (angle - w * std::f64::consts::FRAC_PI_2).abs() < 1e-12
                    && (pose[0].hypot(pose[1]) - 0.1).abs() < 1e-12
                    && pose[2].abs() < 1e-12
                    && (pose[3] - w).abs() < 1e-12
                    && (norm(&dir) - 1.0).abs() < 1e-12,
                "at {w}: {pose:?} {dir:?}"
            );
        }
        // Planned within the limits of four axes, it ends where it was given.
        let axis =
            AxisInfo { id: "", key: "", unit: "m", min: -1.0, max: 2.0, max_vel: 1.0, max_acc: 10.0, max_jerk: 100.0 };
        let points = plan(
            &[axis.clone(), axis.clone(), axis.clone(), axis],
            &[0.1, 0.0, 0.0, 0.0],
            &pieces,
            1e-3,
            0.0,
            ARC_SLACK,
        )
        .unwrap();
        assert!(distance(&points[points.len() - 1].1, &[0.0, 0.1, 0.0, 1.0]) < 1e-12);
    }

    /// A half turn on three axes lies in the plane its piece states: from (0.1, 0, 0) to (-0.1, 0, 0) around the origin,
    /// counter-clockwise, a normal along y (seen from -y, as the path reads x-z) goes through (0, 0, 0.1) at half way
    /// (u = e_x, w = n x u = (0, -1, 0) x (1, 0, 0) = (0, 0, 1)), a normal along z through (0, 0.1, 0), which is also what
    /// the plane left out gives (the first plane holding the start's radius); a normal the start's radius is not at right
    /// angles to (z for a start at (0, 0, 0.1)) is no plane for it.
    #[test]
    fn a_half_turn_takes_the_plane_its_piece_states() {
        let half = |plane| {
            let pieces = [Piece::Arc { to: vec![-0.1, 0.0, 0.0], centre: vec![0.0; 3], clockwise: false, plane }];
            given(&[0.1, 0.0, 0.0], &pieces, ARC_SLACK).map(|(geo, _)| geo[0].at(geo[0].length() / 2.0)[0].clone())
        };
        let near = |p: Vec<f64>, q: [f64; 3]| distance(&p, &q) < 1e-12;
        assert!(near(half(Some([0.0, 1.0, 0.0])).unwrap(), [0.0, 0.0, 0.1]));
        assert!(near(half(Some([0.0, 0.0, 1.0])).unwrap(), [0.0, 0.1, 0.0]));
        assert!(near(half(None).unwrap(), [0.0, 0.1, 0.0]));
        let up = [Piece::Arc {
            to: vec![0.0, 0.0, -0.1],
            centre: vec![0.0; 3],
            clockwise: false,
            plane: Some([0.0, 0.0, 1.0]),
        }];
        assert!(given(&[0.0, 0.0, 0.1], &up, ARC_SLACK).is_err());
    }

    /// Places of a made-up piece of `count` + 1 places: an acceleration limit of 10 m/s^2 and the top speed `top` per
    /// share of the piece; with a jerk along the path of 1000 m/s^3.
    fn made_up(length: f64, count: usize, top: impl Fn(f64) -> f64) -> PieceLimits {
        let places = (0..=count)
            .map(|k| Place {
                rows: vec![[1.0, 0.0, 0.0, -10.0, 10.0]],
                low: Vec::new(),
                turn: Vec::new(),
                curves: Arc::from([]),
                guide: Vec::new(),
                speed: Vec::new(),
                bends: Vec::new(),
                top: top(k as f64 / count as f64),
                scale: 1.0,
                budget: Vec::new(),
                peak: f64::INFINITY,
            })
            .collect();
        piece_limits_of(places, length / count as f64, 1000.0).unwrap()
    }

    /// Two arcs that meet in their direction, of 0.2 m and 0.1 m radius turning the same way: at the junction the
    /// curvature steps by 1 / 0.1 - 1 / 0.2 = 5 1/m across the path (along x), and over a profile cycle of 1 ms half the
    /// x axis's jerk limit of 100 m/s^3 allows v^2 * 5 = 0.5 * 100 * 1e-3, v = 0.1 m/s (`junction_speed`). The arcs' places
    /// allow 2 m/s, but for the far end of the second arc, which allows 0.05 m/s: the junction is passed at the 0.1 m/s
    /// the junction itself allows, no longer at the 0.05 m/s of the slowest place of either piece.
    #[test]
    fn the_junction_of_two_arcs_is_passed_at_the_hand_calculated_speed() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let wide = Geo::Arc { centre: [0.0, 0.0], radius: 0.2, from_angle: -FRAC_PI_2, turn: 1.0, length: 0.1 * PI };
        let tight = Geo::Arc { centre: [0.1, 0.0], radius: 0.1, from_angle: 0.0, turn: 1.0, length: 0.05 * PI };
        assert!(distance(&wide.at(wide.length())[0], &tight.at(0.0)[0]) < 1e-12);
        let geo = [wide, tight];
        let limits = [made_up(0.1 * PI, 40, |_| 2.0), made_up(0.05 * PI, 40, |w| if w < 0.5 { 2.0 } else { 0.05 })];
        let by_hand = (0.5f64 * 100.0 * 1e-3 / 5.0).sqrt();
        assert!((junction_speed(&geo[0], &geo[1], &axes(), 1e-3) - by_hand).abs() < 1e-15);
        let speed = junction_speeds(&axes(), &geo, &limits, 1e-3, true);
        let before = junction_speeds(&axes(), &geo, &limits, 1e-3, false);
        assert!((speed[1] - 0.1).abs() < 1e-12 && (before[1] - 0.05).abs() < 1e-12, "{speed:?}, before {before:?}");
        // And the plan runs: each piece is timed from that speed to the next.
        for i in 0..2 {
            piece_knots(&limits[i], geo[i].length(), [speed[i], speed[i + 1]], 1e-3, true).unwrap();
        }
    }

    /// A line at up to 1 m/s into a second line whose places allow 1 m/s at its start, falling evenly to 0.3 m/s at its
    /// end, from rest to rest. Joined on a cruise at no acceleration (and the junction no faster than the slowest place
    /// of either piece, 0.3 m/s) the second line is crossed at 0.3 m/s; joined on the speed curve the plan slows down
    /// along the curve and is quicker.
    #[test]
    fn a_path_without_the_forced_cruise_is_quicker_than_with_it() {
        let line = |x0: f64| Geo::Line { from: vec![x0, 0.1], dir: vec![1.0, 0.0], length: 0.5 };
        let geo = [line(0.0), line(0.5)];
        let limits = [made_up(0.5, 50, |_| 1.0), made_up(0.5, 50, |w| 1.0 - 0.7 * w)];
        let duration = |joins: bool| {
            let speed = junction_speeds(&axes(), &geo, &limits, 1e-3, joins);
            let pieces = (0..2).map(|i| piece_knots(&limits[i], 0.5, [speed[i], speed[i + 1]], 1e-3, joins).unwrap());
            (speed[1], pieces.map(|k| k[k.len() - 1][0]).sum::<f64>())
        };
        let ((joined, quick), (cruised, slow)) = (duration(true), duration(false));
        assert!(
            (cruised - 0.3).abs() < 1e-9 && joined > 0.9 && quick < slow - 0.05,
            "{joined} m/s {quick} s against {cruised} m/s {slow} s"
        );
    }

    /// Where the run from the start meets the run from the end at a peak of speed, the plan switches from one to the other
    /// at the same place and speed: each span between its knots, a cubic at constant jerk, ends on the next knot's
    /// distance and speed. A line on which the motors accelerate at up to 2 m/s^2 and brake at up to 5 m/s^2, with a jerk
    /// of 1e5 m/s^3 along it (the ramps take 0.05 ms, less than a step of 0.25 ms) and a top speed it does not reach, from
    /// rest to rest, over lengths 0.30 to 0.70 m. Before 21 November the switch was the rise's knot past the meeting and
    /// a cubic from it to the fall's next knot, which ended short of that knot's speed by the step of the acceleration
    /// times half its span (up to 7 m/s^2 times 0.12 ms, 9e-4 m/s): a step in the speed the profile cycle reads as an
    /// acceleration beyond the ceiling.
    #[test]
    fn the_runs_meet_at_the_same_place_and_speed() {
        let (mut joined, mut worst) = (0, 0.0f64);
        for k in 0..=40 {
            let length = 0.3 + 0.01 * k as f64;
            let count = 100;
            let places = (0..=count)
                .map(|_| Place {
                    rows: vec![[1.0, 0.0, 0.0, -5.0, 2.0]],
                    low: Vec::new(),
                    turn: Vec::new(),
                    curves: Arc::from([]),
                    guide: Vec::new(),
                    speed: Vec::new(),
                    bends: Vec::new(),
                    top: 10.0,
                    scale: 1.0,
                    budget: Vec::new(),
                    peak: f64::INFINITY,
                })
                .collect();
            let limits = piece_limits_of(places, length / count as f64, 1e5).unwrap();
            let Some(knots) = curve_join(&limits, length, [0.0, 0.0], 2e-3, 1e-3 / STEPS_PER_CYCLE) else { continue };
            joined += 1;
            for pair in knots.windows(2) {
                let ([t0, s0, v0, a0], [t1, s1, v1, a1]) = (pair[0], pair[1]);
                let h = t1 - t0;
                let jerk = if h > 0.0 { (a1 - a0) / h } else { 0.0 };
                let (s, v) =
                    (s0 + v0 * h + a0 * h * h / 2.0 + jerk * h.powi(3) / 6.0, v0 + a0 * h + jerk * h * h / 2.0);
                // (The last knot is set onto the piece's end.)
                if t1 < knots[knots.len() - 1][0] {
                    worst = worst.max((s - s1).abs() / 1e-12).max((v - v1).abs() / 1e-9);
                }
            }
        }
        assert!(joined > 10 && worst <= 1.0, "{joined} joined, worst {worst} of the rounding");
    }

    /// The lowest of a range of values from the table of lowest values over powers of two, against looking at each.
    #[test]
    fn the_lowest_over_a_range_is_the_lowest_of_its_values() {
        let values: Vec<f64> = (0..37).map(|k| ((k * 7919) % 101) as f64).collect();
        let table = lowest_ahead(&values);
        for i in 0..values.len() {
            for j in i..values.len() {
                let size = (usize::BITS - 1 - (j - i + 1).leading_zeros()) as usize;
                let lowest = table[size][i].min(table[size][j + 1 - (1 << size)]);
                assert_eq!(lowest, values[i..=j].iter().fold(f64::INFINITY, |a, b| a.min(*b)), "{i}..={j}");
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

    /// `curved` with kappa tau = 6 on a gentle curve (r = 1000 m) at a = 1000 m/s^2 and j = 100 m/s^3: the binormal's cap is
    /// v = (0.3 j / 6)^(1/3) = 5^(1/3) = 1.709976 m/s, where it uses g = 6 v^3 / j = 0.3 of the jerk and the others
    /// sqrt(1 - 0.3^2) = 0.953939 of theirs: the ramps 0.4 j 0.953939 = 38.1576 m/s^3. Without torsion the speed is
    /// the arc's alone (the cube root of 0.4 j r^2 = 341.99 m/s, below the 10 m/s the axes give: 10) and the ramps 0.4 j.
    #[test]
    fn torsion_takes_its_share_of_the_jerk_limit_on_a_spline() {
        let [v, _, ramps] = curved(1e3, 1e6, 0.0, 6.0, [10.0, 1e3, 100.0]);
        assert!((v - 5f64.cbrt()).abs() < 1e-12 && (ramps - 38.1576).abs() < 1e-3, "{v} m/s {ramps} m/s^3");
        let [v, _, ramps] = curved(1e3, 1e6, 0.0, 0.0, [10.0, 1e3, 100.0]);
        assert!(v == 10.0 && (ramps - 40.0).abs() < 1e-12, "{v} m/s {ramps} m/s^3");
    }

    /// A motor behind a gearbox of efficiency 0.9 (the one-axis belt drive: its rotor 0.0075 N m per m/s^2, the load's 0.017 N m per
    /// m/s^2) with 0.4 N m to give either way: accelerating the load it gives 0.0075 + 0.017 / 0.9 = 0.026389 N m per
    /// m/s^2, so 0.4 / 0.026389 = 15.158 m/s^2; braking it the load drives the motor and it gives 0.0075 + 0.017 * 0.9 =
    /// 0.0228 N m per m/s^2 (negative), so 0.4 / 0.0228 = 17.544 m/s^2 (15.158 when braking took 1 / eta as well). The
    /// same with the motor turning backwards along the path (its row negative). Where the rotor's inertia outweighs the
    /// load (rotor 0.03 N m per m/s^2, the load pushing on with 0.4 N m): accelerating, the load's torque 0.017 a - 0.4 is
    /// below zero up to 23.5 m/s^2, so the load drives the motor and it gives 0.03 a + 0.9 (0.017 a - 0.4) = 0.0453 a - 0.36
    /// <= 0.4: 16.777 m/s^2. The 1 / eta form alone allowed 17.27 m/s^2, where the motor gives 0.4227 N m.
    #[test]
    fn a_motor_that_brakes_through_a_lossy_gearbox_gives_eta_and_not_one_over_eta_of_the_loads_torque() {
        let place = |sign: f64, rotor: f64, push: f64| Place {
            rows: vec![[sign * (rotor + 0.017 / 0.9), 0.0, -sign * push / 0.9, -0.4, 0.4]],
            low: vec![[sign * (rotor + 0.017 * 0.9), 0.0, -sign * push * 0.9]],
            turn: vec![sign],
            curves: Arc::from([MotorCurve { step: 1.0, motoring: vec![0.4; 2], braking: vec![0.4; 2], power: 1e9 }]),
            guide: Vec::new(),
            speed: Vec::new(),
            bends: Vec::new(),
            top: 1.0,
            scale: 1.0,
            budget: Vec::new(),
            peak: f64::INFINITY,
        };
        for sign in [1.0, -1.0] {
            let (up, down) = (place(sign, 0.0075, 0.0).most(1.0, 1.0), place(sign, 0.0075, 0.0).most(1.0, -1.0));
            assert!((up - 15.158).abs() < 1e-3 && (down - 17.544).abs() < 1e-3, "{sign}: {up} and {down} m/s^2");
        }
        let up = place(1.0, 0.03, 0.4).most(1.0, 1.0);
        assert!((up - 0.76 / 0.0453).abs() < 1e-9, "{up} m/s^2");
    }

    /// The share of the speed the plan keeps back (`speed_kept_of`): a loop with J = 0.01 kg m^2 and ki = 100 N m/rad has
    /// w_n = sqrt(ki / J) = 100 rad/s; a ramp of 1000 rad/s^2 with half of its torque from the precontrol leaves a peak
    /// error of 0.5 * 1000 / 100 = 5 rad/s, 0.025 of a top speed of 200 rad/s. With all of it from the precontrol 0 is
    /// left, so the fixed share (0.01) stays; the most is 0.5.
    #[test]
    fn the_speed_kept_back_follows_the_velocity_loop() {
        assert!((speed_kept_of(100.0, 0.01, 0.5, 1000.0, 200.0, 0.0) - 0.025).abs() < 1e-12);
        assert_eq!(speed_kept_of(100.0, 0.01, 1.0, 1000.0, 200.0, 0.0), SPEED_KEPT);
        assert_eq!(speed_kept_of(100.0, 0.01, 0.0, 1e6, 200.0, 0.0), SPEED_KEPT_MOST);
        assert_eq!(PlanLimits::new(0.8, [0.0; 3]).speed_kept, SPEED_KEPT);
        // An elastic train's 4 rad/s on top: 0.01 + 4 / 200 = 0.03.
        assert!((speed_kept_of(100.0, 0.01, 1.0, 1000.0, 200.0, 4.0) - 0.03).abs() < 1e-12);
    }

    /// The speed an elastic train adds (`train_speed`), by hand: rotor side J_m = 1e-4, load J_L = 3e-4 kg m^2 and
    /// k = 30 N m/rad give w^2 = k / J_L = 1e5 1/s^2 (50.33 Hz) and s = 0.75, so a jerk of 1e6 rad/s^3 puts the motor
    /// 0.75 * 1e6 / 1e5 = 7.5 rad/s ahead. Integrated (the motor's torque the rigid (J_m + J_L) a(t), a going 0 -> 1e5
    /// rad/s^2 at that jerk over 0.1 s, five swings, held, back to 0): the motor leads the common speed by 7.5 rad/s on
    /// average over the ramp's jerk phase, and by at most twice that in it. (Undamped, the swings of the ramp's two jerk
    /// phases add: 17.8 rad/s after the second; the velocity loop damps them.)
    #[test]
    fn an_elastic_train_puts_the_motor_ahead_by_the_hand_calculated_speed() {
        let train = sim_core::Train::of(30.0, 1e-4, 4e-4).unwrap();
        assert!(
            (train.load_share - 0.75).abs() < 1e-12 && (train.hz - 1e5f64.sqrt() / std::f64::consts::TAU).abs() < 1e-9,
            "{train:?}"
        );
        assert!((train_speed(train, 1e6, 1e5) - 7.5).abs() < 1e-9);
        let (jm, jl, k, jerk, top) = (1e-4, 3e-4, 30.0, 1e6, 1e5);
        let rise = top / jerk;
        let acc = |t: f64| {
            if t < rise {
                jerk * t
            } else if t < 3.0 * rise {
                top
            } else {
                (top - jerk * (t - 3.0 * rise)).max(0.0)
            }
        };
        let (mut th, mut w, mut thl, mut wl, dt) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 1e-6);
        let (mut lead_sum, mut most, mut samples) = (0.0, 0f64, 0.0);
        let mut t = 0.0;
        while t < 6.0 * rise {
            let twist = th - thl;
            let torque = (jm + jl) * acc(t);
            let (am, al) = ((torque - k * twist) / jm, k * twist / jl);
            (w, wl) = (w + am * dt, wl + al * dt);
            (th, thl) = (th + w * dt, thl + wl * dt);
            t += dt;
            let lead = w - (jm * w + jl * wl) / (jm + jl);
            if t < rise {
                (lead_sum, samples, most) = (lead_sum + lead, samples + 1.0, most.max(lead.abs()));
            }
        }
        let mean = lead_sum / samples;
        assert!((mean - 7.5).abs() < 0.1 * 7.5 && most <= 2.0 * 7.5 * 1.01, "mean {mean}, most {most}");
    }

    /// A jerk limit far quicker than the train's swing (`train_speed`), by hand: the train above (w^2 = 1e5 1/s^2,
    /// s = 0.75) swings at W = sqrt(30 (1e4 + 1e4 / 3)) = sqrt(4e5) = 632.5 rad/s, so a step of 1e3 rad/s^2 puts the motor
    /// at most 0.75 * 1e3 * 632.5 / 1e5 = 4.743 rad/s ahead, not the 0.75 * 1e9 / 1e5 = 7500 rad/s a jerk of 1e9 rad/s^3
    /// would say. Integrated (the step held for 20 ms, two swings): the lead peaks at that.
    #[test]
    fn an_elastic_train_after_a_step_of_acceleration_leads_by_the_swing() {
        let train = sim_core::Train::of(30.0, 1e-4, 4e-4).unwrap();
        let by_hand = 0.75 * 1e3 * 4e5f64.sqrt() / 1e5;
        assert!((by_hand - 4.743).abs() < 1e-3 && (train_speed(train, 1e9, 1e3) - by_hand).abs() < 1e-9);
        let (jm, jl, k, step) = (1e-4, 3e-4, 30.0, 1e3);
        let (mut th, mut w, mut thl, mut wl, dt) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 1e-7);
        let mut most = 0f64;
        for _ in 0..200_000 {
            let twist = th - thl;
            let (am, al) = (((jm + jl) * step - k * twist) / jm, k * twist / jl);
            (w, wl) = (w + am * dt, wl + al * dt);
            (th, thl) = (th + w * dt, thl + wl * dt);
            most = most.max(w - (jm * w + jl * wl) / (jm + jl));
        }
        assert!((most - by_hand).abs() < 1e-3 * by_hand, "{most}");
    }

    /// The bound of a motor's turn per distance (`singular_turn`): at 400 rad/s on a piece of 2 m the slowest crawl is
    /// 2 m / 1000 s = 2 mm/s, so 400 / 0.002 = 2e5 rad per m; on a piece of 1 mm the bound would be 4e8, held to the cap 1e6.
    #[test]
    fn a_motors_turn_per_distance_is_bounded_by_its_speed_over_the_slowest_crawl() {
        assert!((singular_turn(400.0, 2.0) - 2e5).abs() < 1e-6);
        assert_eq!(singular_turn(400.0, 1e-3), SINGULAR_TURN);
    }

    /// Two arcs of 0.1 m radius that meet with a tangent kink of 45 degrees, the first in the x-y plane and the second in
    /// the x-z plane (the plane of the two tangents), against the same two arcs both in the x-z plane. Both are rounded
    /// (`round_corners`) within the corner tolerance e = 0.1 mm: between lines 3 d sin(45) / 16 = e, d = 16 e / (3 sin 45)
    /// = 0.754 mm; the arcs bend d^2 / (2 R) = 2.8e-6 m away from their tangents, 3 % of e, so the deviation is e within
    /// the search's 2 % and that bend. The plans pass the junction without a stop and as fast as in one plane (the
    /// curvature of the arcs, 10 per m, is small against the curve's 3 |tb - ta| / (d |ta + tb|^2) = 400 per m).
    #[test]
    fn two_arcs_in_perpendicular_planes_with_a_kink_are_rounded_and_passed_as_in_one_plane() {
        let (axes, r, e) = (axes3(), 0.1, 1e-4);
        let (s, c) = (45f64.to_radians().sin(), 45f64.to_radians().cos());
        let at = |angle: f64| (r * angle.to_radians().cos(), r * angle.to_radians().sin());
        let arc = |to: Vec<f64>, centre: Vec<f64>| Piece::Arc { to, centre, clockwise: false, plane: None };
        let (x0, d0) = at(-120.0);
        let (x1, d1) = at(-15.0);
        // The first arc ends at (0, 0, -0.9) heading +x. The second leaves along (c, s) in the x-z plane, around the
        // centre r (-s, c) from there, 30 degrees on.
        let (xb, zb) = (-r * s, r * c);
        let second = arc(vec![xb + x1, 0.0, -0.9 + zb + d1], vec![xb, 0.0, -0.9 + zb]);
        let apart = [
            // In the x-y plane: centre (0, r, -0.9).
            (vec![x0, r + d0, -0.9], arc(vec![0.0, 0.0, -0.9], vec![0.0, r, -0.9])),
            // In the x-z plane: centre (0, 0, -0.9 + r).
            (vec![x0, 0.0, -0.9 + r + d0], arc(vec![0.0, 0.0, -0.9], vec![0.0, 0.0, -0.9 + r])),
        ];
        let tolerance = Tolerance { path: 0.0, corner: e };
        let results: Vec<_> = apart
            .iter()
            .map(|(start, first)| {
                let pieces = [first.clone(), second.clone()];
                let (geo, off) = geometry(&axes, start, &pieces, tolerance, &axis_speed(&axes), ARC_SLACK).unwrap();
                assert_eq!(geo.len(), 3, "arc, curve, arc");
                assert!((0.97e-4..=1.0e-4).contains(&off), "{off} m");
                let points = plan(&axes, start, &pieces, 1e-3, tolerance, ARC_SLACK).unwrap();
                // The slowest step within 5 mm of the junction is a speed, not a stop.
                let junction = [0.0, 0.0, -0.9];
                let slowest = points
                    .windows(2)
                    .filter(|w| distance(&w[0].1, &junction) < 5e-3)
                    .map(|w| distance(&w[0].1, &w[1].1))
                    .fold(f64::INFINITY, f64::min);
                assert!(slowest > 1e-6, "stops at the kink");
                (points.len(), slowest)
            })
            .collect();
        let ((n_a, v_a), (n_b, v_b)) = (results[0], results[1]);
        // Both curves' |p'''| is the quintic's 2.0e6 per m^2 (the curvature rising to ~950 per m over 1.43 mm). In one
        // plane it is the change of curvature, which takes 0.4 of the jerk: v^3 2e6 = 0.4 * 2500 m/s^3, v = 0.0794 m/s.
        // Across the planes the curve starts with the first arc's curvature (10 per m along y) and its jerk along z is
        // binormal there (kappa tau = 2.0e6), which takes `BINORMAL_SHARE` = 0.3: v = cbrt(0.3 * 2500 / 2e6) = 0.0721
        // m/s, cbrt(3 / 4) = 0.909 of the planar speed. Measured 0.0721 and 0.0794 (steps of 1 ms), ratio 0.9083.
        assert!((n_a as f64 / n_b as f64 - 1.0).abs() < 0.02, "{results:?}");
        assert!((v_a / v_b - 0.75f64.cbrt()).abs() < 0.005 && (v_b / 1e-3 - 0.0794).abs() < 1e-3, "{results:?}");
    }

    /// A line 50 mm long that ends where an arc starts but begins 1 um off the arc's plane: it turns into the arc by
    /// 2e-5 rad, below the 1 mrad of a corner, and lies 1 um off the run's plane (more than its 1 nm), so it gets no
    /// transition curve and the path passes the junction at `junction_speed`: the arc's curvature, 10 per m along y, is a
    /// step of acceleration that half the y axis's jerk (1250 m/s^3) may make over one cycle of 1 ms: v^2 10 = 1250 *
    /// 1e-3, v = 0.354 m/s (the z kink allows 1250 * 1e-6 / 2e-5 = 62 m/s). Not a stop. In the plane the line gets
    /// its transition curve (15.5 mm for the 0.1 mm tolerance e: L^2 / (24 R) = e) and passes faster.
    #[test]
    fn a_line_one_micrometre_off_an_arcs_plane_passes_its_junction_at_the_curvature_step_speed() {
        let (axes, r) = (axes3(), 0.1);
        let arc = Piece::Arc { to: vec![r, r, -0.9], centre: vec![0.0, r, -0.9], clockwise: false, plane: None };
        let junction = [0.0, 0.0, -0.9];
        let slowest = |off: f64| {
            let pieces = [Piece::Line(junction.to_vec()), arc.clone()];
            let start = [-0.05, 0.0, -0.9 + off];
            let points = plan(&axes, &start, &pieces[..], 1e-3, 1e-4, ARC_SLACK).unwrap();
            points
                .windows(2)
                .filter(|w| distance(&w[0].1, &junction) < 3e-3)
                .map(|w| distance(&w[0].1, &w[1].1))
                .fold(f64::INFINITY, f64::min)
        };
        let (off, on) = (slowest(1e-6), slowest(0.0));
        let hand = (1250.0 * 1e-3 / 10.0_f64).sqrt() * 1e-3;
        assert!(off >= hand * 0.98 && off <= hand * 1.02, "{off} m per step against {hand}");
        assert!(on > 1.5 * off, "{on} m per step in the plane");
    }
}

#[cfg(test)]
mod frame_tests {
    use super::*;
    use crate::frame::Frame;
    use crate::program::Run;
    use crate::rigid::{exp, log, matmul, mul, rpy};

    fn axes(ids: &[&'static str]) -> Vec<AxisInfo> {
        let unit = |id: &str| if ["x", "y", "z"].contains(&id) { "m" } else { "rad" };
        ids.iter()
            .map(|id| AxisInfo {
                id,
                key: id,
                unit: unit(id),
                min: -9.0,
                max: 9.0,
                max_vel: 1.0,
                max_acc: 1.0,
                max_jerk: 1.0,
            })
            .collect()
    }

    /// The path of placed pieces is the pieces' own path, point by point moved by hand: p' = R p + t. For a quarter, a
    /// half and three quarters of a turn, either way round, in the drawing's plane and upright to it, with the plane
    /// stated and not, in frames that turn an arc's plane over, upright and by half.
    #[test]
    fn a_placed_path_is_the_path_moved_and_turned() {
        let xyz = axes(&["x", "y", "z"]);
        let start = [0.1, 0.0, 0.0];
        let arc = |to: [f64; 3], clockwise, plane| Piece::Arc { to: to.into(), centre: vec![0.0; 3], clockwise, plane };
        let mut tried = 0;
        for turn in
            [[0.0; 3], [0.0, 0.0, 0.7], [3.0, 0.2, 0.0], [std::f64::consts::FRAC_PI_2, 0.0, 0.3], [0.0, 2.0, 1.0]]
        {
            for (to, plane) in [
                ([0.0, 0.1, 0.0], None),
                ([0.0, 0.0, 0.1], None),
                ([0.0, 0.0, 0.1], Some([0.0, 1.0, 0.0])),
                ([-0.1, 0.0, 0.0], None),
                ([-0.1, 0.0, 0.0], Some([0.0, 0.0, 1.0])),
                ([-0.1, 0.0, 0.0], Some([0.0, 1.0, 0.0])),
                ([-0.1, 0.0, 0.0], Some([0.0, -1.0, 0.0])),
            ] {
                for clockwise in [false, true] {
                    let frame = Frame { origin: [0.3, -0.2, 0.5], turn: rpy(turn) };
                    let pieces = vec![arc(to, clockwise, plane), Piece::Line(vec![0.05, 0.05, 0.05])];
                    let out = |p: &[f64]| -> Vec<f64> {
                        let v = mul(&frame.turn, [p[0], p[1], p[2]]);
                        (0..3).map(|k| v[k] + frame.origin[k]).collect()
                    };
                    let mut runs =
                        [Run { feed: None, caps: Vec::new(), pieces: pieces.clone(), corner: None, dwell_s: 0.0 }];
                    frame.place(&xyz, &start, &mut runs);
                    let (own, _) = given(&start, &pieces, 1e-6).unwrap();
                    let (placed, _) = given(&out(&start), &runs[0].pieces, 1e-6).unwrap();
                    assert_eq!(own.len(), placed.len());
                    for (a, b) in own.iter().zip(&placed) {
                        for s in [0.0, 0.3, 0.5, 1.0] {
                            let (a, b) = (out(&a.at(s * a.length())[0]), &b.at(s * b.length())[0]);
                            assert!(distance(&a, b) < 1e-9, "{turn:?} {to:?} {clockwise} {plane:?}: {a:?} {b:?}");
                        }
                    }
                    tried += 1;
                }
            }
        }
        assert_eq!(tried, 70);
    }

    /// Two axes x and z: a turn about y by 90 degrees takes the drawing's x to -z and its z to x, and an arc stays one that
    /// turns the same way. A shift along y or a turn about z leaves the machine's plane and is refused.
    #[test]
    fn two_axes_take_a_frame_in_their_plane_only() {
        let xz = axes(&["x", "z"]);
        let frame = Frame { origin: [1.0, 0.0, 0.0], turn: rpy([0.0, std::f64::consts::FRAC_PI_2, 0.0]) };
        let piece = Piece::Arc { to: vec![0.0, 0.1], centre: vec![0.0, 0.0], clockwise: false, plane: None };
        let mut runs = [Run { feed: None, caps: Vec::new(), pieces: vec![piece], corner: None, dwell_s: 0.0 }];
        frame.place(&xz, &[0.1, 0.0], &mut runs);
        let Piece::Arc { to, centre, clockwise, .. } = &runs[0].pieces[0] else { panic!() };
        assert!(distance(to, &[1.1, 0.0]) < 1e-12 && distance(centre, &[1.0, 0.0]) < 1e-12 && !clockwise);
        let back = frame.start(&xz, &[1.0, -0.1]).unwrap();
        assert!(distance(&back, &[0.1, 0.0]) < 1e-12, "{back:?}");
        for bad in [
            Frame { origin: [0.0, 0.1, 0.0], turn: rpy([0.0; 3]) },
            Frame { origin: [0.0; 3], turn: rpy([0.0, 0.0, 0.1]) },
        ] {
            assert_eq!(bad.start(&xz, &[0.0, 0.0]).unwrap_err().key, "program-error-frame");
        }
        assert!(frame.start(&axes(&["a", "b"]), &[0.0, 0.0]).is_err());
        // Pieces of another number of positions are left for the planner to refuse.
        let xyz = axes(&["x", "y", "z"]);
        for piece in [
            Piece::Arc { to: vec![0.0, 0.1], centre: vec![0.0, 0.0], clockwise: false, plane: None },
            Piece::Arc { to: vec![0.0, 0.1, 0.0], centre: vec![0.0, 0.0], clockwise: false, plane: None },
            Piece::Line(vec![0.0]),
        ] {
            let mut runs =
                [Run { feed: None, caps: Vec::new(), pieces: vec![piece.clone()], corner: None, dwell_s: 0.0 }];
            frame.place(&xyz, &[0.1, 0.0, 0.0], &mut runs);
            assert_eq!(runs[0].pieces, [piece]);
            assert!(given(&[0.1, 0.0, 0.0], &runs[0].pieces, 1e-6).is_err());
        }
    }

    /// An arm's orientation turns with the frame, R' = F R, and so does the turn of a tool with one axis about z; the time
    /// of a move stays: its cap over its length is the same in both.
    #[test]
    fn the_tool_turns_with_the_frame() {
        let arm = axes(&["x", "y", "z", "rx", "ry", "rz"]);
        let frame = Frame { origin: [0.0; 3], turn: rpy([0.4, -0.3, 1.2]) };
        let (start, to) = ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.1, 0.0, 0.0, 0.5, 0.0, 0.0]);
        let mut runs = [Run {
            feed: Some(0.2),
            caps: vec![0.2],
            pieces: vec![Piece::Line(to.to_vec())],
            corner: None,
            dwell_s: 0.0,
        }];
        frame.place(&arm, &start, &mut runs);
        let Piece::Line(placed) = &runs[0].pieces[0] else { panic!() };
        let by_hand = log(&matmul(&frame.turn, &exp([0.5, 0.0, 0.0])));
        assert!(distance(&placed[3..], &by_hand) < 1e-12);
        let first = log(&frame.turn);
        let long = (0.01 + distance(&first, &by_hand).powi(2)).sqrt();
        assert!((long / runs[0].caps[0] - distance(&start, &to) / 0.2).abs() < 1e-12);
        assert_eq!(runs[0].feed, Some(runs[0].caps[0]));

        let with_c = axes(&["x", "y", "z", "c"]);
        let flat = Frame { origin: [0.0; 3], turn: rpy([0.0, 0.0, 0.5]) };
        assert!((flat.start(&with_c, &[0.0, 0.0, 0.0, 0.7]).unwrap()[3] - 0.2).abs() < 1e-12);
    }
}
