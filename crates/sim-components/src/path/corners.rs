//! What is laid between two pieces: rounded corners, transition curves and eased ends.

use super::*;
use sim_core::AxisInfo;

/// A corner: the direction turns by more than 1 mrad from one piece to the next. The path stops there, unless
/// `round_corners` has rounded it.
pub(super) fn corner(a: &Geo, b: &Geo) -> bool {
    distance(&a.at(a.length())[1], &b.at(0.0)[1]) > 1e-3
}

/// The distance from the point `p` to the straight piece from `a` to `b`.
pub(super) fn to_segment(p: &[f64], a: &[f64], b: &[f64]) -> f64 {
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
    // (Below a nanometre it is the rounding of two corners that take half of it each.)
    let length = geo.length() - from - to;
    if length <= 1e-9 {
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
    let mut best: Option<(f64, Geo, f64)> = None;
    let mut d = most;
    for _ in 0..30 {
        let Some(found) = corner_at(a, b, d) else {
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

/// The curve of `round_corner` for one `d`, with d and its deviation.
fn corner_at(a: &Geo, b: &Geo, d: f64) -> Option<(f64, Geo, f64)> {
    let ([p0, t0, k0], [p1, t1, k1]) = (a.at(a.length() - d), b.at(d));
    let curve = hermite_curve([&p0, &t0, &k0], [&p1, &t1, &k1], 2.0 * d)?;
    let off = off_corner(&curve, a, d, b, d);
    Some((d, curve, off))
}

/// The distances from a corner to try, `d` and the powers of two below it down to a thousandth of it: fixed, so that a
/// larger d has all that a smaller one has.
fn shorter(d: f64) -> impl Iterator<Item = f64> {
    let first = d.log2().ceil() as i32 - 1;
    std::iter::once(d).chain((0..10).map(move |k| 2f64.powi(first - k)))
}

/// A curve that rounds a corner: its d, the curve, how far it is off the corner, and its `corner_time`.
pub(super) type Rounding = (f64, Geo, f64, f64);

/// Those of `curves` (each with its d and its deviation) with which the corner takes less time than with a stop.
fn quicker(curves: impl Iterator<Item = (f64, Geo, f64)>, legs: [Leg; 2], limits: &Limits) -> Vec<Rounding> {
    let stop = corner_time(legs, 0.0, 0.0, 0.0);
    let timed = |(d, curve, off): (f64, Geo, f64)| {
        let time = corner_time(legs, d, curve.length(), limits(&curve, f64::INFINITY)[0]);
        (d, curve, off, time)
    };
    curves.map(timed).filter(|found| found.3 < stop).collect()
}

/// The way beside a corner to the next one: its length, the limits up to three speeds of its piece at the corner, and
/// whether the path ends at its other end.
type Leg = (f64, [[f64; 3]; 3], bool);

/// The time from the middle of one leg to the middle of the next past a corner rounded by a curve of `length` run at `v`,
/// from `d` before the corner to `d` after it (all zero: a stop at the corner). Each leg is run under the limits
/// that are the quickest. The speed is at its highest with no acceleration at the middle of
/// a leg, as between two such corners, or goes to rest at the path's end; the ramps are jerk-limited (`ramp`).
fn corner_time(legs: [Leg; 2], d: f64, length: f64, v: f64) -> f64 {
    let room = legs.map(|(l, _, whole)| if whole { l - d } else { 0.5 * l - d }.max(0.0));
    // No faster than the path's end lets it start or stop.
    let v = (0..2).filter(|&i| legs[i].2).fold(v, |v, i| {
        let [_, a, j] = legs[i].1[2];
        largest(0.0, v, |v| ramp_distance(v, 0.0, a, j) <= room[i])
    });
    let leg = |i: usize, [most, a, j]: [f64; 3]| {
        let whole = legs[i].2;
        let (v, far) = (v.min(most), if whole { 0.0 } else { 1.0 });
        let covered = |top: f64| ramp_distance(v, top, a, j) + ramp_distance(top, far * top, a, j);
        if room[i] <= 0.0 {
            return 0.0;
        }
        let top = largest(v, most.min(1e6), |top| covered(top) <= room[i]);
        let took = |dv: f64| {
            let (rise, steady) = ramp(dv, a, j);
            2.0 * rise + steady
        };
        took(top - v) + took(top - far * top) + (room[i] - covered(top)).max(0.0) / top
    };
    // (A lower speed with no more acceleration or jerk is no quicker.)
    let gives = |i: usize, k: usize| k == 0 || legs[i].1[k][1..] != legs[i].1[k - 1][1..];
    let quickest =
        |i: usize| (0..3).filter(|&k| gives(i, k)).map(|k| leg(i, legs[i].1[k])).fold(f64::INFINITY, f64::min);
    quickest(0) + quickest(1) + if length > 0.0 { length / v } else { 0.0 }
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
///
/// The largest d is not the quickest: a rounding shorter than the way the speed needs to fall and rise lengthens a crawl
/// (a half circle of 90 lines took longer at 0.05 mm than at 0.005 mm, and a square longer rounded than with stops). So
/// each corner takes the d up to that one with the least `corner_time`, or stays a stop; `quickest_corners` times the whole. `by` is per piece how far it is
/// off the program already (`smoothed_chords`), which its corners have less of the tolerance for. `found` are the
/// `roundings` of the path at this tolerance or a larger one.
pub(super) fn round_corners(geo: Vec<Geo>, tolerance: f64, by: &[f64], found: &[Vec<Rounding>]) -> (Vec<Geo>, f64) {
    let n = geo.len();
    // Per piece how much of it its corners take at its start and its end, and the curve at each junction.
    let (mut cut, mut curves, mut off) = (vec![[0.0f64; 2]; n], vec![None; n + 1], 0f64);
    for j in 1..n {
        let before = by[j - 1].max(by[j]);
        let within = found[j].iter().filter(|(_, _, off, _)| before + off <= tolerance * (1.0 + 1e-12));
        if let Some((d, curve, by, _)) = within.min_by(|a, b| a.3.total_cmp(&b.3)) {
            (cut[j - 1][1], cut[j][0], curves[j]) = (*d, *d, Some(curve.clone()));
            off = off.max(before + by);
        }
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

/// Per junction of the path `geo` the curves within `tolerance` that round it quicker than a stop (`round_corners`).
pub(super) fn roundings(geo: &[Geo], tolerance: f64, by: &[f64], limits: &Limits) -> Vec<Vec<Rounding>> {
    let n = geo.len();
    let mut all = vec![Vec::new(); n];
    let roundable = |g: &Geo| !matches!(g, Geo::Slerp { .. } | Geo::Clothoid { .. });
    // Per piece its limits up to its top speed, up to half and up to a quarter of it, where a motor gives more torque.
    let own: Vec<[[f64; 3]; 3]> = geo
        .iter()
        .map(|g| {
            let top = limits(g, f64::INFINITY);
            [top, limits(g, 0.5 * top[0]), limits(g, 0.25 * top[0])]
        })
        .collect();
    // Per piece the way from its start to the next corner after it and from its end back to the last one before it, each
    // with whether the path ends there: past a stop the speed rises on over every piece that follows smoothly.
    let mut ways = [vec![(0.0, true); n], vec![(0.0, true); n]];
    for i in 0..n {
        for (way, k, beside) in [(0, n - 1 - i, n - i), (1, i, i.wrapping_sub(1))] {
            let own = geo[k].length();
            ways[way][k] = match geo.get(beside) {
                None => (own, true),
                Some(_) if corner(&geo[k.min(beside)], &geo[k.max(beside)]) => (own, false),
                Some(_) => (own + ways[way][beside].0, ways[way][beside].1),
            };
        }
    }
    for j in 1..n {
        let before = by[j - 1].max(by[j]);
        let tolerance = tolerance - before;
        if !corner(&geo[j - 1], &geo[j]) || !roundable(&geo[j - 1]) || !roundable(&geo[j]) || tolerance <= 0.0 {
            continue;
        }
        // Each leg with how much of it is this corner's: all of it where the path ends at its other end.
        let legs = [(1, j - 1), (0, j)].map(|(way, i)| (ways[way][i].0, own[i], ways[way][i].1));
        let most = 0.5 * geo[j - 1].length().min(geo[j].length());
        all[j] = match (&geo[j - 1], &geo[j]) {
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
                let curves = shorter(d).filter_map(|d| Some((d, corner_curve(at, ta, tb, d)?, per_d * d)));
                quicker(curves, legs, limits)
            }
            (a, b) => {
                let Some(found) = round_corner(a, b, tolerance, most) else { continue };
                let curves = shorter(found.0).skip(1).filter_map(|d| corner_at(a, b, d));
                let curves = curves.filter(|(.., off)| *off <= tolerance);
                quicker(std::iter::once(found.clone()).chain(curves), legs, limits)
            }
        };
    }
    all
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
pub(super) fn blend(geo: Vec<Geo>, speed: &[f64], axes: &[AxisInfo], tolerance: f64) -> (Vec<Geo>, f64) {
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
pub(super) fn blend3(geo: Vec<Geo>, speed: &[f64], axes: &[AxisInfo], tolerance: f64) -> (Vec<Geo>, f64) {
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
pub(super) fn ease(
    mut geo: Vec<Geo>,
    axes: &[AxisInfo],
    tolerance: f64,
    speed: &dyn Fn(&Geo) -> f64,
) -> (Vec<Geo>, f64) {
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

#[cfg(test)]
mod tests {
    use super::*;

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

    /// A feed (m/s) at which a corner's rounding is quicker than a stop at it (`corner_time`).
    const FEED: f64 = 0.02;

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
        let (geo, off, _) =
            geometry_fed(&axes, &[0.0, 0.0], &pieces, &[FEED; 2], tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
        assert_eq!(geo.len(), 3, "line, curve, arc");
        let d = 0.1 - geo[0].length();
        assert!((d / (16e-4 / 3.0) - 1.0).abs() < 0.025, "{d} m");
        assert!((0.97e-4..=1e-4).contains(&off), "{off} m");
        let size = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        let curve = &geo[1];
        assert!(size(&curve.at(0.0)[2]) < 1e-6 && (size(&curve.at(curve.length())[2]) - 1.0).abs() < 1e-3);
        assert!(!corner(&geo[0], &geo[1]) && !corner(&geo[1], &geo[2]));
        // The plan passes the junctions at speed and ends on the arc's end.
        let points = plan_at(&axes, &[0.0, 0.0], &pieces, 1e-3, tolerance, ARC_SLACK, FEED).unwrap();
        let at = |p: &(f64, Vec<f64>)| (p.1[0] - 0.1).abs() + p.1[1].abs();
        let near = points.windows(2).min_by(|a, b| at(&a[0]).total_cmp(&at(&b[0]))).unwrap();
        assert!(distance(&near[0].1, &near[1].1) > 1e-5, "stops at the corner");
        assert!(distance(&points[points.len() - 1].1, &[0.0950041652780258, 0.0998334166468282]) < 1e-9);
        // Without a corner tolerance it stays a corner.
        let (stopped, _) = geometry(&axes, &[0.0, 0.0], &pieces, 0.0, &axis_limits(&axes), ARC_SLACK).unwrap();
        assert!(stopped.len() == 2 && corner(&stopped[0], &stopped[1]));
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
            let geo = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap().0;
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
            let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
            let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let (eased, reported) = geometry(&axes, &start, &pieces, 1e-4, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let (given, _) = geometry(&axes, start, pieces, 0.0, &axis_limits(&axes), ARC_SLACK).unwrap();
        let (planned, reported) = geometry(&axes, start, pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let given = length_and_turning(
            &geometry(&axes, &[0.45, 0.55], &pieces, 0.0, &axis_limits(&axes), ARC_SLACK).unwrap().0,
        )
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
        let (cycle, given) = (1e-3, geometry(axes, start, pieces, 0.0, &axis_limits(axes), ARC_SLACK).unwrap().0);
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
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let (geo, _) = geometry(&axes, &start, &more, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
            let (geo, _) = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let (geo, reported) = geometry(&axes, &start, &pieces, tolerance, &axis_limits(&axes), ARC_SLACK).unwrap();
        let curves: Vec<f64> = geo.iter().filter(|g| matches!(g, Geo::Clothoid { .. })).map(Geo::length).collect();
        assert!(curves.len() == 1 && (curves[0] / 0.010954 - 1.0).abs() < 5e-3, "{curves:?}, 10.95 mm by hand");
        assert!((reported / 1e-4 - 1.0).abs() < 1e-3 && reported <= tolerance, "{reported} m reported, 0.1 mm by hand");
        let [end, dir, _] = geo[geo.len() - 1].at(geo[geo.len() - 1].length());
        assert!(distance(&end, &[0.4, 0.25]) < 1e-12 && distance(&dir, &[0.0, 1.0]) < 1e-12, "{end:?} {dir:?}");
        assert_no_steps(&geo, "three quarters");
        assert_blend_runs_within(&axes, &start, &pieces, tolerance, &[0.4, 0.25], "three quarters");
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
        let (geo, reported, _) =
            geometry_fed(&axes, &start, &pieces, &[FEED; 2], rounded, &axis_limits(&axes), ARC_SLACK).unwrap();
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
        let points = plan_at(&axes, &start, &pieces, 1e-3, rounded, ARC_SLACK, FEED).unwrap();
        let furthest = points.iter().map(|(_, p)| (0.5 - p[0]).min(p[1] - 0.1).max(0.0)).fold(0.0, f64::max);
        let stopped = plan(&axes, &start, &pieces, 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(furthest <= e * (1.0 + 1e-9) && step(&points) > 1e-6 && step(&stopped) < 1e-7, "{furthest} m off");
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
                let (feed, limits) = (5.0 * FEED, axis_limits(&axes));
                let (geo, off, _) =
                    geometry_fed(&axes, start, &pieces, &[feed; 2], tolerance, &limits, ARC_SLACK).unwrap();
                assert_eq!(geo.len(), 3, "arc, curve, arc");
                assert!((0.97e-4..=1.0e-4).contains(&off), "{off} m");
                let points = plan_at(&axes, start, &pieces, 1e-3, tolerance, ARC_SLACK, feed).unwrap();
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
}
