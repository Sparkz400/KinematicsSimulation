//! The timing within the limits of the axes.

use super::*;
use crate::control::CommandError;
use sim_core::AxisInfo;

// ---------------------------------------------------------------------------------------------
// Timing within the axis limits.

/// A change of speed by `dv` under an acceleration and a jerk limit, with no acceleration before and after:
/// the time of each of the two jerk phases and the time at constant acceleration between them.
pub(super) fn ramp(dv: f64, a: f64, j: f64) -> (f64, f64) {
    let dv = dv.abs();
    if dv * j < a * a { ((dv / j).sqrt(), 0.0) } else { (a / j, dv / a - a / j) }
}

/// The distance such a ramp covers: its time at the mean of the two speeds, because it is symmetric.
pub(super) fn ramp_distance(v0: f64, v1: f64, a: f64, j: f64) -> f64 {
    let (tj, ta) = ramp(v1 - v0, a, j);
    0.5 * (v0 + v1) * (2.0 * tj + ta)
}

/// The largest value from `low`, which passes, to `high` that passes `ok`, found by halving.
pub(super) fn largest(mut low: f64, mut high: f64, ok: impl Fn(f64) -> bool) -> f64 {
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
pub(super) fn highest_fitting(mut low: f64, mut high: f64, ok: impl Fn(f64) -> bool) -> f64 {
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
pub(super) fn highest_fitting_scan(low: f64, high: f64, ok: impl Fn(f64) -> bool) -> f64 {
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
pub(super) fn axis_bounds(axes: &[AxisInfo]) -> [Bounds; 3] {
    let rows = |limit: fn(&AxisInfo) -> f64| {
        axes.iter()
            .enumerate()
            .map(|(i, a)| ((0..axes.len()).map(|k| (k == i) as u8 as f64).collect(), limit(a)))
            .collect()
    };
    [rows(|a| a.max_vel), rows(|a| a.max_acc), rows(|a| a.max_jerk)]
}

/// Speed, acceleration and jerk along a piece that keep the tool within its bounds wherever on the piece.
pub(super) fn limits(geo: &Geo, bounds: &[Bounds; 3]) -> [f64; 3] {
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
/// on an arc, and on a transition curve at most 0.4 for v^3 dk and what that leaves, 0.2 or more, for 3 v dv/dt / r. The binormal takes the share g of the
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
    let v = top(j_tn);
    [v, (0.6 * a).min((0.6 * j_tn - v.powi(3) * dk) * r / (3.0 * v)), 0.4 * j_tn]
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
pub(super) fn junction_speed(a: &Geo, b: &Geo, axes: &[AxisInfo], cycle: f64) -> f64 {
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
    let bounds = axis_bounds(axes);
    let (geo, _, caps) = geometry_fed(axes, start, pieces, feeds, tolerance, &axis_limits(axes), slack)?;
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
    let (stretches, total) = stretches_within(axes, geo, limits, cycle)?;
    if !(total / cycle <= PLAN_POINTS_MOST) {
        return Err(CommandError { key: "error-path-long" });
    }
    Ok(poses(axes, geo, &stretches, cycle))
}

/// The stretches of `timed` and how long they take together.
fn stretches_within(
    axes: &[AxisInfo],
    geo: &[Geo],
    limits: &[[f64; 3]],
    cycle: f64,
) -> Result<(Vec<Stretch>, f64), CommandError> {
    let single = |of: std::ops::Range<usize>| Ok(one_by_one(axes, &geo[of.clone()], &limits[of], cycle));
    let stretches = stretches(axes, geo, cycle, single, |of, joints| {
        let length = geo[of.clone()].iter().map(Geo::length).sum();
        chain_timed(|share| chain_within(&geo[of.clone()], &limits[of.clone()], joints, cycle, share), length, cycle)
    })?;
    let total = stretches.iter().map(|s| s.knots[s.knots.len() - 1][0]).sum();
    Ok((stretches, total))
}

/// How long the path `geo` takes under the limits `of` its pieces, at a cycle of 1 ms.
pub(super) fn time_within(axes: &[AxisInfo], geo: &[Geo], of: &Limits) -> f64 {
    let limits: Vec<[f64; 3]> = geo.iter().map(|g| of(g, f64::INFINITY)).collect();
    stretches_within(axes, geo, &limits, 1e-3).map_or(f64::INFINITY, |(_, total)| total)
}

/// The knots of each piece of a path from rest to rest whose junctions are passed with no acceleration.
fn one_by_one(axes: &[AxisInfo], geo: &[Geo], limits: &[[f64; 3]], cycle: f64) -> Vec<Vec<[f64; 4]>> {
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

    // Per piece the phases of constant jerk as (duration, jerk): steady, up to the top speed, cruise, down, steady; as
    // knots between them.
    let mut single = Vec::new();
    for i in 0..n {
        let ([v_max, a, j], v0, v1, length) = (limits[i], speed[i], speed[i + 1], geo[i].length());
        let covered = |top: f64| hold * (v0 + v1) + ramp_distance(v0, top, a, j) + ramp_distance(top, v1, a, j);
        let top = largest(v0.max(v1), v_max, |top| covered(top) <= length);
        let (up, down, cruise) = (ramp(top - v0, a, j), ramp(top - v1, a, j), ((length - covered(top)) / top).max(0.0));
        let steady = |v: f64| if v > 0.0 { hold } else { 0.0 };
        let phases = [
            (steady(v0), 0.0),
            (up.0, j),
            (up.1, 0.0),
            (up.0, -j),
            (cruise, 0.0),
            (down.0, -j),
            (down.1, 0.0),
            (down.0, j),
            (steady(v1), 0.0),
        ];
        let mut knots = vec![[0.0, 0.0, v0, 0.0]];
        for (h, jerk) in phases {
            let [t, s, v, a] = knots[knots.len() - 1];
            knots.push([
                t + h,
                s + v * h + a * h * h / 2.0 + jerk * h * h * h / 6.0,
                v + a * h + jerk * h * h / 2.0,
                a + jerk * h,
            ]);
        }
        single.push(knots);
    }
    single
}

/// The pieces with no stop between them as one chain, each under its own limits.
fn chain_within(
    geo: &[Geo],
    limits: &[[f64; 3]],
    joints: &[[f64; 2]],
    cycle: f64,
    share: f64,
) -> Result<PieceLimits, CommandError> {
    let pieces: Vec<(usize, f64, f64)> = geo
        .iter()
        .zip(limits)
        .map(|(g, [.., jerk])| {
            let gaps = ((g.length() / PLACE_SPACING).ceil() as usize).clamp(8, PLACES_MOST);
            (gaps, g.length() / gaps as f64, *jerk)
        })
        .collect();
    let owner: Vec<usize> = pieces.iter().enumerate().flat_map(|(i, (gaps, ..))| vec![i; gaps + 1]).collect();
    let beside: Vec<f64> = limits.windows(2).map(|w| w[0][0].min(w[1][0])).collect();
    let Chain { at, of, cap, jerk } = Chain::new(&pieces, joints, &beside, cycle);
    let least = |k: usize, which: usize| limits[owner[of[k][0]]][which].min(limits[owner[of[k][1]]][which]);
    let tops = cap.iter().enumerate().map(|(k, cap)| cap.min(least(k, 0))).collect();
    limits_over(at, tops, &|k, _| [least(k, 1); 2], &jerk, 1, share)
}

/// The piece the moment `at` falls into (`i`, the moments rising, so it and its `start` only move on) and the time since
/// its start. Never below 0: just past a piece's end `at - start` can be an ulp under it (0.11 - (0.042 + 0.068) =
/// -1.4e-17), which put `timed_by_motors` before a piece's first knot.
pub(super) fn piece_at(durations: &[f64], at: f64, i: &mut usize, start: &mut f64) -> f64 {
    while *i + 1 < durations.len() && at - *start >= durations[*i] {
        *start += durations[*i];
        *i += 1;
        #[cfg(test)]
        testkit::WALKED.with(|w| w.set(w.get() + 1));
    }
    (at - *start).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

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

    /// The halving for a piece's top speed ends where nothing above a low of 0 fits: before 15 November it halved the
    /// high down to the smallest number, whose middle with 0 rounds to 0, and looped for ever (a line of the four-arm
    /// delta hung its time-optimal cycle). It ends with the low; and finds a top that fits as before.
    #[test]
    fn the_search_for_a_top_speed_ends_where_nothing_above_zero_fits() {
        assert_eq!(highest_fitting(0.0, 1.0, |top| top == 0.0), 0.0);
        let found = highest_fitting(0.0, 1.0, |top| top <= 0.3);
        assert!((found - 0.3).abs() < 1e-9, "{found}");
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
