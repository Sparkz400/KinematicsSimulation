//! Pieces that are one curve cut into many: joined where they are exactly one, and a chain of short lines (a CAM's
//! polyline) laid as a smooth curve within the corner tolerance.

use super::*;
use sim_core::AxisInfo;

/// How far the places of a line or a circle may be apart from another's to be the same one (m): rounding.
const SAME: f64 = 1e-9;

/// The pieces `geo` with each run of lines on one straight line, and of arcs on one circle, that share a speed cap
/// (`caps`, one per piece) as one piece, so that the plan does not depend on how often a program cuts them. `turning`:
/// where the rotation vector of a pose in tool space starts; its lines join only where it stays the same, since a turn by
/// slerp to the first end and on to the second is another one than straight to the second.
pub(super) fn merged(geo: Vec<Geo>, caps: Vec<f64>, turning: Option<usize>) -> (Vec<Geo>, Vec<f64>) {
    let (mut out, mut kept): (Vec<Geo>, Vec<f64>) = (Vec::new(), Vec::new());
    for (piece, cap) in geo.into_iter().zip(caps) {
        let one = match (out.last(), kept.last()) {
            (Some(last), Some(own)) if same_cap(*own, cap) => joined_piece(last, &piece, turning),
            _ => None,
        };
        match (one, out.last_mut()) {
            (Some(one), Some(last)) => *last = one,
            _ => {
                out.push(piece);
                kept.push(cap);
            }
        }
    }
    (out, kept)
}

/// The first line and the one after it as one, where the path would run on straight but for its start, which is the machine's
/// setpoint and not a place the path gives: a machine at rest stands off its start pose by what its weight and friction
/// give, some 0.1 mm. Laid from there to the first stated end the path has a kink no program means, at which it brakes.
/// Joined within `slack`, as an arc is laid through that start (`given_fed`), and how far that moves the path at most.
pub(super) fn straight_from_rest(
    mut geo: Vec<Geo>,
    mut caps: Vec<f64>,
    turning: Option<usize>,
    slack: f64,
) -> (Vec<Geo>, Vec<f64>, f64) {
    let ([Geo::Line { from, dir, .. }, Geo::Line { from: middle, dir: on, length: more }, ..], [cap, own, ..]) =
        (&geo[..], &caps[..])
    else {
        return (geo, caps, 0.0);
    };
    let still = turning.is_none_or(|k| dir[k..].iter().chain(&on[k..]).all(|d| *d == 0.0));
    let back: Vec<f64> = middle.iter().zip(from).map(|(m, f)| m - f).collect();
    let along: f64 = back.iter().zip(on).map(|(b, d)| b * d).sum();
    let off = back.iter().zip(on).map(|(b, d)| (b - along * d).powi(2)).sum::<f64>().sqrt();
    // Lines that go on turning little are a curve's chords (`smoothed_chords`), and their first corner is meant.
    let chords = matches!(geo.get(2), Some(Geo::Line { dir: next, .. }) if distance(next, on) < SHARP);
    // Shorter than it is off, it is no start of that line.
    if chords || !still || !same_cap(*cap, *own) || off > slack || along <= off {
        return (geo, caps, 0.0);
    }
    let end: Vec<f64> = middle.iter().zip(on).map(|(p, d)| p + more * d).collect();
    let length = distance(from, &end);
    let dir = end.iter().zip(from).map(|(e, f)| (e - f) / length).collect();
    geo[1] = Geo::Line { from: from.clone(), dir, length };
    geo.remove(0);
    caps.remove(0);
    (geo, caps, off)
}

/// One feed, a rounding apart per block (its length over its time), is one cap; the infinite one is equal to itself.
pub(super) fn same_cap(a: f64, b: f64) -> bool {
    a == b || (a - b).abs() <= 1e-9 * a
}

/// `a` and the piece `b` after it as one, where `b` goes on along the same line or circle the same way.
fn joined_piece(a: &Geo, b: &Geo, turning: Option<usize>) -> Option<Geo> {
    match (a, b) {
        (Geo::Line { from, dir, length }, Geo::Line { from: middle, dir: on, length: more }) => {
            let still = turning.is_none_or(|k| dir[k..].iter().chain(&on[k..]).all(|d| *d == 0.0));
            let end: Vec<f64> = middle.iter().zip(on).map(|(p, d)| p + more * d).collect();
            let whole = distance(from, &end);
            let along: Vec<f64> = end.iter().zip(from).map(|(e, f)| (e - f) / whole).collect();
            let off = middle.iter().zip(from).zip(&along).map(|((m, f), d)| (m - f - length * d).powi(2)).sum::<f64>();
            (still && whole > *length && off.sqrt() <= SAME).then(|| Geo::Line {
                from: from.clone(),
                dir: along,
                length: whole,
            })
        }
        (
            Geo::Arc { centre, radius, from_angle, turn, length },
            Geo::Arc { centre: other, radius: r, turn: way, length: more, .. },
        ) => (distance(centre, other) <= SAME && (radius - r).abs() <= SAME && turn == way).then_some(Geo::Arc {
            centre: *centre,
            radius: *radius,
            from_angle: *from_angle,
            turn: *turn,
            length: length + more,
        }),
        (
            Geo::Arc3 { centre, u, w, radius, length },
            Geo::Arc3 { centre: other, u: u1, w: w1, radius: r, length: more },
        ) => {
            // The same turning axis: the two planes' normals, by the radius the places they move apart.
            let tilt = distance(&cross3(*u, *w), &cross3(*u1, *w1)) * radius;
            (distance(centre, other) <= SAME && (radius - r).abs() <= SAME && tilt <= SAME).then_some(Geo::Arc3 {
                centre: *centre,
                u: *u,
                w: *w,
                radius: *radius,
                length: length + more,
            })
        }
        _ => None,
    }
}

/// A turn sharper than this (rad) from one line to the next is a corner the program means, whatever the tolerance.
const SHARP: f64 = 0.35;
/// The share of the tolerance a curve through a chain of lines may use, for what falls between the places it is read at.
const READ_SHARE: f64 = 0.97;
/// Places per span at which a curve's distance from the lines is read.
const READ_PLACES: usize = 16;

/// Lays each chain of lines that turn little from one to the next as a C2 spline within `tolerance` of them, so that the
/// path runs along a polyline as along the curve it stands for. A chord of the length c on a curve that turns by theta
/// from one to the next is c theta / 8 inside it; the spline goes through the corners moved inwards by half of that
/// (`eased_points`), so it is off by c theta / 16 both ways. What cannot be smoothed within the tolerance (a long line
/// into a turn, a sharp corner) stays, and the spline leaves a line that stays in its direction. Of the splines through
/// every, every second, every fourth ... corner that hold the tolerance the quickest (`passing_time`) is
/// taken: corners a program rounds to a micrometre are a rough curve, of which every eighth makes a smooth one.
/// Returns the pieces and how far each is off the lines it replaces.
pub(super) fn smoothed_chords(
    geo: Vec<Geo>,
    tolerance: f64,
    axes: &[AxisInfo],
    limits: &Limits,
) -> (Vec<Geo>, Vec<f64>) {
    let line = |g: &Geo| matches!(g, Geo::Line { from, .. } if (2..=WIDEST).contains(&from.len()));
    let (mut out, mut off, mut at) = (Vec::new(), Vec::new(), 0);
    while at < geo.len() {
        // The chain of lines from here on with no corner that no curve within the tolerance can round smoothly.
        let rounds = |k: usize| {
            let turn = distance(&geo[k].at(0.0)[1], &geo[k - 1].at(0.0)[1]);
            turn < SHARP && turn * geo[k].length().min(geo[k - 1].length()) / 16.0 <= tolerance
        };
        let mut end = at + 1;
        while end < geo.len() && line(&geo[at]) && line(&geo[end]) && rounds(end) {
            end += 1;
        }
        if end - at < 3 || tolerance <= 0.0 {
            out.extend_from_slice(&geo[at..end]);
            off.resize(out.len(), 0.0);
            at = end;
            continue;
        }
        let mut points: Vec<Vec<f64>> = geo[at..end].iter().map(|g| g.at(0.0)[0].clone()).collect();
        points.push(geo[end - 1].at(geo[end - 1].length())[0].clone());
        // The direction at the chain's ends, where a curve leads into it or out of it with no corner of its own.
        let curved = |other: Option<&Geo>, own: &Geo, into: bool| {
            let other = other.filter(|g| !matches!(g, Geo::Line { .. }))?;
            let dir = &other.at(if into { other.length() } else { 0.0 })[1];
            (distance(dir, &own.at(0.0)[1]) < 0.5 * SHARP).then(|| wide(dir)).flatten()
        };
        let before = at.checked_sub(1).and_then(|k| curved(geo.get(k), &geo[at], true));
        let ends = [before, curved(geo.get(end), &geo[end - 1], false)];
        // Which lines stay lines: at first none; then, where a spline leaves the tolerance, the longest of those it does at.
        let mut stays = vec![false; end - at];
        let curves = loop {
            let laid: Vec<([usize; 2], Option<Laid>)> = sections(&stays)
                .into_iter()
                .map(|[a, b]| {
                    let dir = |k: usize| wide(&geo[at + k].at(0.0)[1]);
                    let before = if a > 0 { dir(a - 1) } else { ends[0] };
                    let after = if b < stays.len() { dir(b) } else { ends[1] };
                    ([a, b], lay(&points[a..=b], before, after, tolerance, limits))
                })
                .collect();
            let mut changed = false;
            for ([a, b], laid) in &laid {
                let bad: Vec<usize> = match laid {
                    Some(Laid::Off(bad)) => bad.iter().map(|k| a + k).collect(),
                    Some(Laid::Curve(..)) => continue,
                    None => (*a..*b).collect(),
                };
                let longest = bad.iter().map(|k| geo[at + k].length()).fold(0.0, f64::max);
                bad.iter().filter(|k| geo[at + **k].length() >= 0.5 * longest).for_each(|k| stays[*k] = true);
                changed = true;
            }
            if !changed {
                break laid;
            }
        };
        let (mut laid, mut next, mut by) = (Vec::new(), at, 0f64);
        for ([a, b], curve) in curves {
            laid.extend_from_slice(&geo[next..at + a]);
            if let Some(Laid::Curve(spans, moved)) = curve {
                laid.extend(spans);
                by = by.max(moved);
            }
            next = at + b;
        }
        laid.extend_from_slice(&geo[next..end]);
        // Where a line passes into a spline the curvature steps: eased with what is left of the tolerance.
        let (laid, eased) = ease(laid, axes, tolerance - by, &|g| limits(g, f64::INFINITY)[0]);
        off.extend(laid.iter().map(|g| if matches!(g, Geo::Spline { .. }) { by + eased } else { 0.0 }));
        out.extend(laid);
        at = end;
    }
    (out, off)
}

/// The runs of lines, first and one past the last, that do not stay; one alone between two that stay does too.
fn sections(stays: &[bool]) -> Vec<[usize; 2]> {
    let (mut out, mut a) = (Vec::new(), 0);
    while a < stays.len() {
        let b = a + stays[a..].iter().take_while(|s| **s == stays[a]).count();
        if !stays[a] && b - a > 1 {
            out.push([a, b]);
        }
        a = b;
    }
    out
}

/// What became of a chain of lines: its spline's spans and how far they are off it at most, or the lines at which every
/// spline leaves the tolerance.
enum Laid {
    Curve(Vec<Geo>, f64),
    Off(Vec<usize>),
}

/// The quickest spline along the lines through `points` within the tolerance (`smoothed_chords`). `None` where a spline
/// nearly stops (`span`).
fn lay(
    points: &[Vec<f64>],
    before: Option<Wide>,
    after: Option<Wide>,
    tolerance: f64,
    limits: &Limits,
) -> Option<Laid> {
    let lines = points.len() - 1;
    let (mut best, mut bad, mut stride): (Option<(f64, Vec<Geo>, f64)>, Vec<usize>, usize) = (None, Vec::new(), 1);
    while stride == 1 || 3 * stride <= lines {
        let mut knots: Vec<usize> = (0..lines).step_by(stride).collect();
        // The last stretch is no shorter than half a stride.
        if knots.len() > 1 && 2 * (lines - knots[knots.len() - 1]) < stride {
            knots.pop();
        }
        knots.push(lines);
        let taken: Vec<Vec<f64>> = knots.iter().map(|k| points[*k].clone()).collect();
        let last = taken.len() - 1;
        // A free end starts in the curve's direction, or with no curvature, which is nearer the lines but slower.
        let mut ends = Vec::new();
        if last >= 2 && (before.is_none() || after.is_none()) {
            let into = || end_direction(&taken[0], &taken[1], &taken[2]);
            let back = || end_direction(&taken[last], &taken[last - 1], &taken[last - 2]).map(|d| d.map(|x| -x));
            ends.push((before.or_else(into), after.or_else(back)));
        }
        ends.push((before, after));
        let eased = eased_points(&taken);
        let mut found = false;
        for (before, after) in ends {
            let Some(spans) = spline(&eased, before, after) else { continue };
            found = true;
            let off = off_lines(&spans, &knots, points);
            let most = off.iter().copied().fold(0.0, f64::max);
            if most <= READ_SHARE * tolerance {
                let time = passing_time(&spans, limits);
                // As quick to a hundredth, the one nearer the program.
                if best.as_ref().is_none_or(|b| time < 0.99 * b.0) {
                    best = Some((time, spans, most / READ_SHARE));
                }
            } else if stride == 1 {
                bad = (0..lines).filter(|k| off[*k] > READ_SHARE * tolerance).collect();
            }
        }
        if stride == 1 && !found {
            return None;
        }
        stride *= 2;
    }
    Some(best.map_or(Laid::Off(bad), |(_, spans, off)| Laid::Curve(spans, off)))
}

/// How long the curve of `spans` takes from rest to rest at each span's top speed and acceleration (`limits`), the jerk left
/// out: enough to tell a smooth curve from a rough one.
fn passing_time(spans: &[Geo], limits: &Limits) -> f64 {
    let own: Vec<[f64; 3]> = spans.iter().map(|s| limits(s, f64::INFINITY)).collect();
    // The squared speeds between the spans: no more than either allows, nor than the way from rest at either end does.
    let mut x: Vec<f64> = own.windows(2).map(|w| w[0][0].min(w[1][0]).powi(2)).collect();
    x.insert(0, 0.0);
    x.push(0.0);
    for i in 0..spans.len() {
        x[i + 1] = x[i + 1].min(x[i] + 2.0 * own[i][1] * spans[i].length());
    }
    for i in (0..spans.len()).rev() {
        x[i] = x[i].min(x[i + 1] + 2.0 * own[i][1] * spans[i].length());
    }
    let over = |i: usize| {
        let ([top, a, _], length) = (own[i], spans[i].length());
        let peak = (0.5 * (x[i] + x[i + 1]) + a * length).sqrt().min(top);
        let ramps = (2.0 * peak - x[i].sqrt() - x[i + 1].sqrt()) / a;
        ramps + (length - (2.0 * peak * peak - x[i] - x[i + 1]) / (2.0 * a)).max(0.0) / peak
    };
    (0..spans.len()).map(over).sum()
}

/// The direction at `a` of the parabola through `a`, `b` and `c` (by their distances): a spline that starts there with no
/// curvature instead bends into the curve over its first span, at a crawl.
fn end_direction(a: &[f64], b: &[f64], c: &[f64]) -> Option<Wide> {
    let (l0, l1) = (distance(a, b), distance(b, c));
    let share = l0 / (l0 + l1);
    let dir: Vec<f64> = (0..a.len()).map(|i| (1.0 + share) * (b[i] - a[i]) / l0 - share * (c[i] - b[i]) / l1).collect();
    let size = norm(&dir);
    wide(&dir.iter().map(|x| x / size).collect::<Vec<f64>>())
}

/// The corners of a chain of lines, each but the ends moved inwards by 1 / 16 of the turn there times the shorter line
/// beside it: half of how far the arc through them bulges over a chord.
fn eased_points(points: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let mut out = points.to_vec();
    for k in 1..points.len() - 1 {
        let (l0, l1) = (distance(&points[k - 1], &points[k]), distance(&points[k], &points[k + 1]));
        for (i, x) in out[k].iter_mut().enumerate() {
            let turn = (points[k + 1][i] - points[k][i]) / l1 - (points[k][i] - points[k - 1][i]) / l0;
            *x += turn * l0.min(l1) / 16.0;
        }
    }
    out
}

/// Per span, from the corner `knots[i]` of the lines through `points` to the corner `knots[i + 1]`, how far its places are
/// from the lines at most, and the corners it passes from it.
fn off_lines(spans: &[Geo], knots: &[usize], points: &[Vec<f64>]) -> Vec<f64> {
    let read = |(i, span): (usize, &Geo)| {
        let (first, last) = (knots[i].saturating_sub(1), (knots[i + 1] + 1).min(points.len() - 1));
        let on: Vec<Vec<f64>> =
            (0..=READ_PLACES).map(|k| span.at(span.length() * k as f64 / READ_PLACES as f64)[0].clone()).collect();
        let nearest = |p: &[f64], line: &[Vec<f64>]| {
            line.windows(2).map(|w| to_segment(p, &w[0], &w[1])).fold(f64::INFINITY, f64::min)
        };
        let from_lines = on.iter().map(|p| nearest(p, &points[first..=last])).fold(0.0, f64::max);
        // (A chord of the span between two of those places is nearer to it than the lines are by far.)
        let passed = points[knots[i]..=knots[i + 1]].iter().skip(1).take(knots[i + 1] - knots[i] - 1);
        passed.map(|p| nearest(p, &on)).fold(from_lines, f64::max)
    };
    spans.iter().enumerate().map(read).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A half circle of 50 mm around (0.5, 0.5) from (0.45, 0.5) clockwise, in `n` pieces: its corners.
    fn half_circle(n: usize) -> Vec<Vec<f64>> {
        let at = |k: usize| std::f64::consts::PI * k as f64 / n as f64;
        (0..=n).map(|k| vec![0.5 - 0.05 * at(k).cos(), 0.5 + 0.05 * at(k).sin()]).collect()
    }

    fn arcs(points: &[Vec<f64>]) -> Vec<Piece> {
        let arc = |to: &Vec<f64>| Piece::Arc { to: to.clone(), centre: vec![0.5; 2], clockwise: true, plane: None };
        points[1..].iter().map(arc).collect()
    }

    fn lines(points: &[Vec<f64>]) -> Vec<Piece> {
        points[1..].iter().map(|to| Piece::Line(to.clone())).collect()
    }

    fn took(points: &[(f64, Vec<f64>)]) -> f64 {
        points[points.len() - 1].0
    }

    fn assert_within(axes: &[AxisInfo], points: &[(f64, Vec<f64>)], what: &str) {
        let peak = peak_rates(points, 1e-3);
        for (i, axis) in axes.iter().enumerate() {
            let shares = [peak[0][i] / axis.max_vel, peak[1][i] / axis.max_acc, peak[2][i] / axis.max_jerk];
            assert!(shares.iter().all(|s| *s <= 1.001), "{what}: axis {i} at {shares:?} of its limits");
        }
    }

    fn time_optimal(start: &[f64], pieces: &[Piece], tolerance: f64) -> Vec<(f64, Vec<f64>)> {
        let axis =
            |id| AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 10.0, max_acc: 1e4, max_jerk: 500.0 };
        let motor = |id| sim_core::MotorInfo { id, key: "" };
        let table = Table { axes: [axis("x"), axis("y")], motors: [motor("a"), motor("b")], train_hz: [0.0; 2] };
        let drive = crate::drive::tests::params();
        let limits = PlanLimits::new(0.8, [f64::NEG_INFINITY, f64::INFINITY, 1.0]);
        let tolerance = Tolerance { path: 0.0, corner: tolerance };
        plan_time_optimal(&table, &[&drive, &drive], &limits, start, pieces, 1e-3, tolerance, ARC_SLACK).unwrap()
    }

    /// A line and an arc take the same time however often they are cut. The line of 0.8 m along x at 0.8 m/s, 8 m/s^2 and
    /// 100 m/s^3 takes L / v + v / a + a / j = 1 + 0.1 + 0.08 = 1.18 s in one piece, two and 200 (before: 2.861 s in 200),
    /// and as fast as the motors allow it the same to a cycle (before: 0.382 s in one, 1.870 s in 200). The half circle of
    /// 50 mm at a feed of 0.1 m/s takes its length over the feed, pi * 0.05 / 0.1 = 1.5708 s, and one ramp of
    /// 2 sqrt(v / (0.4 j)) = 0.1 s: 1.6708 s in one arc and in 90.
    #[test]
    fn a_line_or_an_arc_cut_into_pieces_takes_the_time_of_one() {
        let axes = axes();
        let start = [0.1, 0.1];
        let cut = |n: usize| -> Vec<Piece> {
            (1..=n).map(|k| Piece::Line(vec![0.1 + 0.8 * k as f64 / n as f64, 0.1])).collect()
        };
        let whole = took(&time_optimal(&start, &cut(1), 0.0));
        for n in [1, 2, 200] {
            let points = plan(&axes, &start, &cut(n), 1e-3, 0.0, ARC_SLACK).unwrap();
            assert!((took(&points) - 1.18).abs() < 1.5e-3, "{} s in {n} pieces", took(&points));
            assert_within(&axes, &points, "line");
            let fast = took(&time_optimal(&start, &cut(n), 0.0));
            assert!((fast - whole).abs() < 1.5e-3, "{fast} s in {n} pieces, {whole} s in one");
        }
        // From rest 0.07 mm beside its first point, which a machine's weight does: a line of 0.8 m still, not one with a kink
        // (before: 1.283 s in 2 pieces). Its first stated point is passed within the 0.07 mm. A corner of 1 mm stays one.
        let sagged = [0.1, 0.1 + 7e-5];
        for n in [1, 2, 200] {
            let pieces = cut(n);
            let points = plan(&axes, &sagged, &pieces, 1e-3, 0.0, ARC_SLACK).unwrap();
            assert!((took(&points) - 1.18).abs() < 1.5e-3, "{} s in {n} pieces from rest", took(&points));
            let off = deviation(&axes, &sagged, &pieces, 0.0, ARC_SLACK).unwrap();
            assert!(off <= 7e-5 + 1e-12 && (off > 0.0) == (n > 1), "{off} m in {n} pieces");
        }
        let corner = plan(&axes, &[0.1, 0.101], &cut(2), 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!(took(&corner) > 1.25, "{} s", took(&corner));
        for n in [1, 90] {
            let corners = half_circle(n);
            let points = plan_at(&axes, &corners[0], &arcs(&corners), 1e-3, 0.0, ARC_SLACK, 0.1).unwrap();
            assert!((took(&points) - 1.6708).abs() < 1.5e-3, "{} s in {n} arcs", took(&points));
        }
    }

    /// Pieces that are not one keep their speed and acceleration across the junctions: the line above in 100 pieces at
    /// feeds of 0.4 and 0.4004 m/s in turn takes L / v + v / a + a / j = 2 + 0.05 + 0.08 = 2.13 s at the lower one (0.4 a
    /// tenth of a percent slower than the mean), within 1 %. Before, each piece ramped from no acceleration to none.
    #[test]
    fn a_line_at_slightly_changing_feeds_keeps_its_acceleration_across_the_junctions() {
        let axes = axes();
        let pieces: Vec<Piece> = (1..=100).map(|k| Piece::Line(vec![0.1 + 0.008 * k as f64, 0.1])).collect();
        let feeds: Vec<f64> = (0..100).map(|k| if k % 2 == 0 { 0.4 } else { 0.4004 }).collect();
        let points = plan_feeds(&axes, &[0.1, 0.1], &pieces, &feeds, 1e-3, 0.0, ARC_SLACK).unwrap();
        assert!((took(&points) / 2.13 - 1.0).abs() < 0.01, "{} s", took(&points));
        assert_within(&axes, &points, "changing feeds");
    }

    /// A larger corner tolerance is never slower, a polyline near the arc it stands for, and the path within the tolerance
    /// of the polyline. The half circle of 50 mm at 0.1 m/s takes 1.6708 s as an arc (above). In 90 lines each is c =
    /// 1.745 mm and turns by 2 degrees: the curve through the corners moved inwards is c theta / 16 = 3.8 um off, so from
    /// 5 um on it runs at the feed; below, the corners are rounded one by one. In 20 lines that is 77 um. A cycle of 1 ms
    /// is the rounding of the times. Before: 2.929 s at 5 um and 2.065 s from 10 um on; and on a machine of more jerk
    /// 8.542 s at 50 um against 3.847 s at 5 um.
    #[test]
    fn a_larger_corner_tolerance_is_never_slower_and_a_polyline_runs_as_its_arc() {
        let axes = axes();
        for (n, smooth) in [(20, 1e-4), (90, 5e-6)] {
            let corners = half_circle(n);
            let given = polyline(&super::given(&corners[0], &lines(&corners), ARC_SLACK).unwrap().0);
            for (feed, fast) in [(0.1, 1.05 * 1.6708), (10.0, 0.85)] {
                let mut before = f64::INFINITY;
                for corner in [0.0, 2e-6, 5e-6, 5e-5, 1e-4, 1e-3] {
                    let tolerance = Tolerance { path: 0.0, corner };
                    let points =
                        plan_at(&axes, &corners[0], &lines(&corners), 1e-3, tolerance, ARC_SLACK, feed).unwrap();
                    let what = format!("{n} lines at {feed} m/s within {corner} m");
                    assert!(took(&points) <= before + 1.5e-3, "{what}: {} s after {before} s", took(&points));
                    assert!(corner < smooth || took(&points) < fast, "{what}: {} s", took(&points));
                    let off = points.iter().step_by(7).map(|p| off_line(&given, &p.1)).fold(0.0, f64::max);
                    assert!(off <= corner + 1e-9, "{what}: {off} m off");
                    assert_within(&axes, &points, &what);
                    before = took(&points);
                }
            }
        }
    }

    /// A corner before a polyline is weighed over the whole way behind it, not over its first line of 1.7 mm: a line that
    /// meets the half circle of 90 lines at 45 degrees. Before, it was rounded at 0.1 m/s from 50 um on, and that took
    /// longer than the stop at it.
    #[test]
    fn a_corner_before_a_polyline_is_never_slower_at_a_larger_tolerance() {
        let axes = axes();
        let corners = half_circle(90);
        let mut before = f64::INFINITY;
        for corner in [5e-6, 2e-5, 5e-5, 1e-4, 1e-3] {
            let tolerance = Tolerance { path: 0.0, corner };
            let line = Piece::Line(corners[0].clone());
            let pieces = [&[line][..], &lines(&corners)[..]].concat();
            let took = took(&plan_at(&axes, &[0.3, 0.35], &pieces, 1e-3, tolerance, ARC_SLACK, 0.1).unwrap());
            assert!(took <= before + 1.5e-3, "{took} s within {corner} m after {before} s");
            before = took;
        }
    }

    /// Lines of random lengths and turns, some of which are quicker as one smooth curve and some with their corners rounded
    /// one by one or stopped at. Chosen by estimates alone the first of them took a third longer within 2 mm than within
    /// 1 mm. (To 1 %: a smaller tolerance's own distances from the corners are not all tried within a larger one.)
    #[test]
    fn random_polylines_are_never_slower_at_a_larger_tolerance() {
        let axes = axes().map(|a| sim_core::AxisInfo { min: -9.0, max: 9.0, ..a });
        let mut noise = sim_core::testkit::Noise(5);
        let mut uniform = |low: f64, high: f64| {
            noise.next();
            low + (high - low) * (noise.0 >> 11) as f64 / (1u64 << 53) as f64
        };
        for case in 0..6 {
            let (long, turn) = ([0.2, 0.003, 0.03][case % 3], [0.1, 0.4, 1.0, 2.0][case % 4]);
            let (mut here, mut heading, mut pieces) = ([0.0f64; 2], 0.0f64, Vec::new());
            for _ in 0..8 {
                heading += uniform(-turn, turn);
                let length = long * uniform(0.2, 1.8);
                here = [here[0] + length * heading.cos(), here[1] + length * heading.sin()];
                pieces.push(Piece::Line(here.to_vec()));
            }
            let mut before = f64::INFINITY;
            for corner in [0.0, 1e-5, 1e-4, 2e-4, 5e-4, 1e-3, 2e-3] {
                let tolerance = Tolerance { path: 0.0, corner };
                let took = took(&plan_at(&axes, &[0.0; 2], &pieces, 1e-3, tolerance, ARC_SLACK, 10.0).unwrap());
                assert!(took <= 1.01 * before, "path {case}: {took} s within {corner} m after {before} s");
                before = took;
            }
        }
    }

    /// The same as fast as the motors allow, and the corners of a CAM's output rounded to a micrometre: 900 lines of
    /// 0.17 mm, whose rounding turns them by as much as the circle does (0.5 um over 0.17 mm against 3.5 mrad). Within
    /// 50 um a curve through every few corners is smooth. The arc takes 0.320 s, the 900 lines with a stop at each corner
    /// 19 s and rounded one by one 16.5 s.
    #[test]
    fn a_finely_rounded_polyline_runs_nearly_as_its_arc_as_fast_as_the_motors_allow() {
        let corners: Vec<Vec<f64>> =
            half_circle(900).iter().map(|p| p.iter().map(|x| (x * 1e6).round() * 1e-6).collect()).collect();
        let arc = took(&time_optimal(&half_circle(1)[0], &arcs(&half_circle(1)), 0.0));
        let points = time_optimal(&corners[0], &lines(&corners), 5e-5);
        assert!((arc - 0.32).abs() < 5e-3 && took(&points) < 1.25 * arc, "{} s, the arc {arc} s", took(&points));
        let off = points.iter().map(|p| off_line(&corners, &p.1)).fold(0.0, f64::max);
        assert!(off <= 5e-5, "{off} m off");
    }

    /// A long line into a turn of short ones stays a line, and the curve leaves it in its direction: 0.2 m along x, then a
    /// quarter circle of 50 mm in 45 lines, then 0.2 m along y; within 10 um. The bends are eased, so nowhere a stop.
    #[test]
    fn long_lines_beside_a_polyline_stay_lines() {
        let axes = axes();
        let turn = |k: usize| std::f64::consts::FRAC_PI_2 * k as f64 / 45.0;
        let mut corners = vec![vec![0.1, 0.2]];
        corners.extend((0..=45).map(|k| vec![0.3 + 0.05 * turn(k).sin(), 0.25 - 0.05 * turn(k).cos()]));
        corners.push(vec![0.35, 0.45]);
        let tolerance = Tolerance { path: 0.0, corner: 1e-5 };
        let limits = axis_limits(&axes);
        let (geo, off) = geometry(&axes, &corners[0], &lines(&corners), tolerance, &limits, ARC_SLACK).unwrap();
        let long: Vec<f64> =
            geo.iter().filter(|g| matches!(g, Geo::Line { .. })).map(Geo::length).filter(|l| *l > 0.1).collect();
        assert!(long.len() == 2 && long.iter().all(|l| (l - 0.2).abs() < 2e-3), "{long:?}");
        assert!(off <= 1e-5 && geo.windows(2).all(|w| !corner(&w[0], &w[1])), "{off} m off, or a corner left");
    }
}
