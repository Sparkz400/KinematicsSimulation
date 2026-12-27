//! The timing as fast as the motors allow: the places along a piece, its speed curve, and the joins of the pieces.

use super::*;
use crate::control::CommandError;
use sim_core::{AxisInfo, Machine};
use std::sync::Arc;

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
/// a curve no more than `PLACE_TURN` of its turning (rad), at least `PLACES_LEAST` from one stop to the next and at most
/// `PLACES_MOST` of them per piece. Between two places the bounds are taken as straight; where the direction turns by 0.02 rad they bend
/// away from that by about 0.02^2 / 8 = 5e-5 of themselves, within what the plan keeps back (`KEPT_BACK`).
pub(super) const PLACE_SPACING: f64 = 2e-3;
const PLACE_TURN: f64 = 0.02;
pub(super) const PLACES_LEAST: usize = 32;
pub(super) const PLACES_MOST: usize = 1000;
/// The share of each torque and tension limit that the time-optimal plan keeps back, for what falls between its
/// places and the rounding of its steps.
pub(super) const KEPT_BACK: f64 = 2e-4;
/// The share of each speed rating (a motor's maximum speed, a gearbox's input speed, a screw's speed) that the
/// time-optimal plan keeps back for the following of the loops: a plan at the motors' 420 rad/s ran them up to 420.66
/// rad/s (0.157 % over) on a belt gantry's cycle. This is the least `PlanLimits::speed_kept` has; `speed_kept_of`
/// raises it for a loop that follows less closely.
pub(super) const SPEED_KEPT: f64 = 0.01;
/// The most `speed_kept_of` keeps back.
pub(super) const SPEED_KEPT_MOST: f64 = 0.5;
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
/// How far below the speed curve a run with no top aims (`follow`, for `curve_join`), as a share of the curve's speed: a
/// run that comes onto it at its ceiling of acceleration passes its aim by some 1e-4 before it settles on it, and the
/// curve lies on the places' limits; one that gets above the curve started faster than it lets the run slow down.
const CURVE_SHORT: f64 = 1e-3;
/// The most sweeps that lower the speed curve until its acceleration and jerk hold.
const CURVE_SWEEPS: usize = 300;
/// The places up to which `smoothed` sweeps at once, without a coarser curve first.
const CURVE_COARSE: usize = 64;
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
pub(super) struct Place {
    /// low <= c a + d v^2 + e <= high, as [c, d, e, low, high]: per motor its torque (c per acceleration, d per speed
    /// squared: the centripetal and Coriolis part, e the torque that holds the tool), per belt section its change of
    /// tension (e = 0).
    pub(super) rows: Vec<[f64; 5]>,
    /// Per motor behind a lossy gearbox (the first rows; empty where no motor has one): the row [c, d, e] with eta of the
    /// load's torque (the load drives the motor) beside the 1 / eta of `rows` (the motor drives the load); `Place::against`
    /// says which holds against which bound.
    pub(super) low: Vec<[f64; 3]>,
    /// Per motor (the first rows), how fast it turns per speed along the path (rad/m, signed): its row's low and high
    /// are then those of its curve (`curves`) at that speed, not the row's own (which are those at a standstill).
    pub(super) turn: Vec<f64>,
    pub(super) curves: Arc<[MotorCurve]>,
    /// Per motor the friction of the guides it drives (`Machine::rigid_friction`, `rigid_friction_rise`); empty where the
    /// machine tells none.
    pub(super) guide: Vec<Friction>,
    /// Per row (after the motors' rows; none where empty) a part b v of its value that grows with the speed v along the
    /// path alone (a screw's speed): its value is then c a + b v + d v^2 + e (`Machine::rigid_checks`).
    pub(super) speed: Vec<f64>,
    /// Per axis, 3 |p''| v |a| + |p'''| v^3 <= room as [3 |p''|, |p'''|, room]: the part of the axis jerk that speed and
    /// acceleration take on a curve. The rest of the jerk limit is for the ramps.
    pub(super) bends: Vec<[f64; 3]>,
    /// The share of the curves' top speed the motors may turn at here: the place's own share kept back for the loops'
    /// following (`PlanLimits::kept_at`) against the one the curves are built with.
    pub(super) scale: f64,
    /// The highest speed at which the place holds every row and bend without acceleration.
    pub(super) top: f64,
    /// Per motor the torque beside its holding torque that the limits over the cycle leave it at a standstill
    /// (`PlanLimits::cycle`), and the speed V along the path towards which it falls as sqrt(1 - v / V). The least copper
    /// loss for a move's time: with the loss's price l the Hamiltonian 1 + l a^2 - 2 l a a + p v = 0 (p constant, l a the
    /// other costate) gives a^2 = (1 + p v) / l, so every move starts at the same a0 = 1 / sqrt(l), whatever its length,
    /// and its acceleration falls as sqrt(1 - v / V) (linearly in time: the speed is a parabola). From rest to rest over
    /// L that parabola lasts 4 V / a0 and covers 2 / 3 V of it, so V = sqrt(3 a0 L / 8). Empty where nothing binds.
    pub(super) budget: Vec<f64>,
    pub(super) peak: f64,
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
    pub(super) fn lower_top(&mut self) {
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
    #[cfg(test)]
    pub(super) fn most(&self, top: f64, sign: f64) -> f64 {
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

/// A piece, or a chain of pieces that pass into one another without a stop (`chain_limits`), as a run along it sees it:
/// its places at the distances `at`, the highest speed at each without acceleration (`tops`, the lowest of them
/// `lowest`), and for a run from the start ([0]) and one from the end ([1]), each by the distance from where it starts:
/// the speed curve it follows (`smoothed`, as squared speeds at the places) and, per speed level (`level` apart), the most
/// acceleration and deceleration of the run at each place at speeds up to that level (`ceiling`), as
/// most[run][acceleration or deceleration][level][place].
pub(super) struct PieceLimits {
    at: [Vec<f64>; 2],
    tops: Vec<f64>,
    lowest: f64,
    curve: [Vec<f64>; 2],
    /// Per run, the lowest of the curve over 2^i places from each place on, as lowest_ahead[run][i][place].
    lowest_ahead: [Vec<Vec<f64>>; 2],
    level: f64,
    most: [[Vec<Vec<f64>>; 2]; 2],
    /// Per run and gap between two places the jerk along the path the ramps may use there, and the least they may use
    /// over the way a run needs from there to let its acceleration fall to zero.
    jerk: [Vec<[f64; 2]>; 2],
    /// The time along the whole speed curve (s): no run is much longer.
    along: f64,
}

impl PieceLimits {
    /// The speed level whose ceilings hold up to the speed `v`.
    fn level_of(&self, v: f64) -> usize {
        ((v / self.level).ceil() as usize).clamp(1, self.most[0][0].len()) - 1
    }

    /// The lowest squared speed of a run's curve between the distances `from` and `to` (by the places around them).
    fn lowest_between(&self, backward: bool, from: f64, to: f64) -> f64 {
        let (table, at) = (&self.lowest_ahead[backward as usize], &self.at[backward as usize]);
        let last = table[0].len() - 1;
        let (i, j) = (gap_of(at, from), at.partition_point(|x| *x < to).min(last));
        let (i, j) = (i.min(j), i.max(j));
        let size = (usize::BITS - 1 - (j - i + 1).leading_zeros()) as usize;
        table[size][i].min(table[size][j + 1 - (1 << size)])
    }

    /// Whether every place from the distance `from` to `to` (and the ones around them) holds at the speed `top`, to the
    /// rounding of the places' tops, read by differences: a top on the curve is on the places' tops.
    fn cruises(&self, top: f64, from: f64, to: f64) -> bool {
        let last = self.at[0].partition_point(|x| *x < to).min(self.tops.len() - 1);
        let first = (self.at[0].partition_point(|x| *x <= from).max(1) - 1).min(last);
        self.tops[first..=last].iter().all(|t| *t >= top * (1.0 - 1e-8))
    }

    /// The jerk the ramps may use at the distance `s` of a run, and the one it may count on ahead (`jerk`).
    fn jerk_at(&self, backward: bool, s: f64) -> [f64; 2] {
        self.jerk[backward as usize][gap_of(&self.at[backward as usize], s)]
    }
}

/// The gap between two of the places `at` that holds the distance `s`: the index of the place before it.
fn gap_of(at: &[f64], s: f64) -> usize {
    at.partition_point(|x| *x <= s).clamp(1, at.len() - 1) - 1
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
/// `jerk`, the share of the ramps' that is the curve's (`CURVE_JERK`). It starts at the places' tops (infinite ones at the highest finite) and is only ever
/// lowered, in sweeps forwards and backwards: a rise or a fall too steep lowers its upper end; a peak too sharp is
/// lowered onto the bound; at a dip too sharp the higher of its two sides is lowered, then both. So it never falls below
/// its lowest place's top, which is also why the end speeds a piece is planned with (no more than that,
/// `timed_by_motors`) are always below it.
///
/// A sweep carries a bend from one place to the next only, so over many places a wide one would need as many sweeps as
/// they are squared. The curve over every fourth place alone (and so on down to `CURVE_COARSE` places), which has fewer
/// bounds, is therefore smoothed first; laid between those places as high as its bends allow, it is where the sweeps
/// over all of them start.
///
/// shortcut: the sweeps stop once one changes the curve by no more than 1e-7 of its highest, or after `CURVE_SWEEPS`
/// (a sharp dip converges slowly, by about 1 % a sweep); what is left of a bend too sharp is far within the jerk the runs
/// keep beside the curve's. Solve the bends directly (a parabola in x around each dip) if a machine's dips need more.
fn smoothed(at: &[f64], tops: &[f64], most: &dyn Fn(usize, f64) -> [f64; 2], jerk: &[f64], highest: f64) -> Vec<f64> {
    let n = at.len();
    let gap: Vec<f64> = at.windows(2).map(|w| w[1] - w[0]).collect();
    let mut x: Vec<f64> = tops.iter().map(|top| top.min(highest).powi(2)).collect();
    if n > CURVE_COARSE {
        let taken: Vec<usize> = (0..n - 1).step_by(4).chain([n - 1]).collect();
        let pick = |of: &[f64]| taken.iter().map(|k| of[*k]).collect::<Vec<f64>>();
        let jerks: Vec<f64> =
            taken.windows(2).map(|w| jerk[w[0]..w[1]].iter().fold(0.0, |a: f64, j| a.max(*j))).collect();
        let coarse = smoothed(&pick(at), &pick(tops), &|k, v| most(taken[k], v), &jerks, highest);
        for (i, w) in taken.windows(2).enumerate() {
            let wide = at[w[1]] - at[w[0]];
            for k in w[0] + 1..w[1] {
                let (before, after) = (at[k] - at[w[0]], at[w[1]] - at[k]);
                let between = (coarse[i] * after + coarse[i + 1] * before) / wide;
                // A parabola that bends by x'' = 2 j / v lies x'' / 2 times the two distances above its chord.
                x[k] = x[k].min(between + jerks[i] / between.sqrt().max(1e-9) * before * after);
            }
            x[w[0]] = x[w[0]].min(coarse[i]);
        }
        x[n - 1] = x[n - 1].min(coarse[coarse.len() - 1]);
    }
    let most = |k: usize, x: f64, way: usize| CURVE_ACCELERATION * most(k, x.sqrt())[way];
    // Twice the accelerations before and after the place k may differ by twice the jerk over the time between the gaps'
    // middles.
    let bend_at = |x: &mut Vec<f64>, k: usize| {
        let (h0, h1) = (gap[k - 1], gap[k]);
        let c = jerk[k - 1].min(jerk[k]) * (h0 + h1) / x[k].sqrt();
        let d2 = (x[k + 1] - x[k]) / h1 - (x[k] - x[k - 1]) / h0;
        if d2 < -c {
            x[k] = (x[k - 1] / h0 + x[k + 1] / h1 + c) / (1.0 / h0 + 1.0 / h1);
        } else if d2 > c {
            let (high, low, h) = if x[k - 1] > x[k + 1] { (k - 1, k + 1, h0) } else { (k + 1, k - 1, h1) };
            let mut excess = d2 - c;
            let first = (excess * h).min(x[high] - x[low]);
            (x[high], excess) = (x[high] - first, excess - first / h);
            let both = excess / (1.0 / h0 + 1.0 / h1);
            x[k - 1] -= both;
            x[k + 1] -= both;
        }
    };
    // The most of the place `fast` coming from `slow` beside it, the way `way`: the acceleration of each at its own speed.
    // It falls with the speed, to nothing at a place's top on a bend, so the speed that holds is between the two.
    let reached = |x: &[f64], slow: usize, fast: usize, way: usize| {
        let wide = 2.0 * gap[slow.min(fast)];
        let from = most(slow, x[slow], way);
        let holds = |to: f64| to <= x[slow] + wide * from.min(most(fast, to, way));
        if x[fast] <= x[slow] || holds(x[fast]) {
            return x[fast];
        }
        let (mut low, mut high) = (x[slow], x[fast].min(x[slow] + wide * from));
        if holds(high) {
            return high;
        }
        while high - low > 1e-4 * high {
            let mid = 0.5 * (low + high);
            if holds(mid) { low = mid } else { high = mid }
        }
        low
    };
    for _ in 0..CURVE_SWEEPS {
        let before = x.clone();
        for k in 0..n - 1 {
            x[k + 1] = reached(&x, k, k + 1, 0);
            if k > 0 {
                bend_at(&mut x, k);
            }
        }
        for k in (0..n - 1).rev() {
            x[k] = reached(&x, k + 1, k, 1);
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
/// it falls by the jerk times the least time between two places (their gap over that speed), so that the acceleration
/// can follow it. Between places it is taken as straight (`ceiling_at`), within what the plan keeps back (`KEPT_BACK`).
fn ceiling(mut most: Vec<f64>, curve: &[f64], at: &[f64], jerk: &[[f64; 2]], cap: f64) -> Vec<f64> {
    let speed: Vec<f64> = curve.iter().map(|x| x.sqrt().min(cap)).collect();
    for k in (0..most.len() - 1).rev() {
        most[k] = most[k].min(most[k + 1] + jerk[k][1] * (at[k + 1] - at[k]) / speed[k].max(speed[k + 1]));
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
pub(super) fn piece_places(
    machine: &dyn Machine,
    curves: &Arc<[MotorCurve]>,
    limits: &PlanLimits,
    geo: &Geo,
    least: usize,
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
        ((length / PLACE_SPACING).max(tightest * length / PLACE_TURN).ceil() as usize).clamp(least, PLACES_MOST);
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
        // What turns with the shafts beside the machine (`PlanLimits::attached`): I alpha, alpha = theta' a + theta'' v^2.
        if limits.attached.iter().any(|i| *i != 0.0) {
            let (far, here, back) = (angles(BEND_STEP), angles(0.0), angles(-BEND_STEP));
            for (m, inertia) in limits.attached.iter().enumerate() {
                rows[m][0] += inertia * (ahead[m] - behind[m]) / (2.0 * TURN_STEP);
                rows[m][1] += inertia * (far[m] - 2.0 * here[m] + back[m]) / (BEND_STEP * BEND_STEP);
            }
        }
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
                let inertia = inertia + limits.attached.get(m).copied().unwrap_or(0.0);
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
                    // The margin is of what the motion adds: what holds the load is known (a crane's hoist holds its load
                    // at 57 % of its gearbox's rating, with a margin of 0.7 on a reserve of 0.8 for the load's swing).
                    let (held, most) = ((ratio * e).abs(), (1.0 - KEPT_BACK) * reserve / limits.margin * rated);
                    if held >= most {
                        return Err(CommandError { key: "error-path-torque" });
                    }
                    let room = held + limits.margin * (most - held);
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
pub(super) fn piece_limits_of(places: Vec<Place>, spacing: f64, jerk: f64) -> Result<PieceLimits, CommandError> {
    let at = (0..places.len()).map(|k| k as f64 * spacing).collect();
    let tops = places.iter().map(|p| p.top).collect();
    limits_over(at, tops, &|k, v| places[k].most_each_way(v), &vec![jerk; places.len() - 1], LEVELS, CURVE_JERK)
}

/// `PieceLimits` over places at the distances `at` (three at least) with the highest speed `tops` at each, the most
/// acceleration and deceleration `most` at a place at speeds up to one, and per gap between them the `jerk` along the path
/// the ramps may use; read at `levels` speeds (one where the accelerations do not fall with the speed); `share` of the jerk is the speed
/// curve's.
pub(super) fn limits_over(
    at: Vec<f64>,
    tops: Vec<f64>,
    most: &dyn Fn(usize, f64) -> [f64; 2],
    jerk: &[f64],
    levels: usize,
    share: f64,
) -> Result<PieceLimits, CommandError> {
    let lowest = tops.iter().copied().fold(f64::INFINITY, f64::min);
    // A piece that turns no motor has no speed limit: refused as the per-piece limits refuse it.
    if !(lowest.is_finite() && lowest > 0.0 && jerk.iter().all(|j| j.is_finite() && *j > 0.0)) {
        return Err(CommandError { key: "error-path-torque" });
    }
    let highest = tops.iter().copied().filter(|t| t.is_finite()).fold(lowest, f64::max);
    let forward = smoothed(&at, &tops, most, &jerk.iter().map(|j| share * j).collect::<Vec<f64>>(), highest);
    let level = forward.iter().fold(0.0, |a: f64, b| a.max(*b)).sqrt() / levels as f64;
    // Per speed level each place's most acceleration and deceleration, which the runs from both ends share.
    let read: Vec<Vec<[f64; 2]>> = (1..=levels)
        .map(|l| forward.iter().enumerate().map(|(k, x)| most(k, x.sqrt().min(l as f64 * level))).collect())
        .collect();
    let along = at.windows(2).zip(forward.windows(2)).map(|(s, x)| 2.0 * (s[1] - s[0]) / (x[0].sqrt() + x[1].sqrt()));
    let along = along.sum();
    let length = at[at.len() - 1];
    let least = jerk.iter().copied().fold(f64::INFINITY, f64::min);
    let turned = |values: &[f64]| values.iter().rev().copied().collect::<Vec<f64>>();
    let ats = [at.clone(), at.iter().rev().map(|s| length - s).collect()];
    let curves = [forward.clone(), turned(&forward)];
    // The least jerk of the way over which a run's acceleration falls to zero at the least jerk there is, half as much
    // again and two places. (By what is left at the curve's speed; a run with more may find too little jerk: `follow`.)
    let jerks = [0, 1].map(|run: usize| {
        let here = if run == 0 { jerk.to_vec() } else { turned(jerk) };
        let (at, curve) = (&ats[run], &curves[run]);
        let steady = here.iter().all(|j| *j == least);
        (0..here.len())
            .map(|k| {
                let place = if run == 0 { k } else { here.len() - k };
                let [up, down] = read[levels - 1][place];
                let v = curve[k].max(curve[k + 1]).sqrt();
                let end = at[k + 1] + 1.5 * v * up.max(down).min(1e300) / least;
                let ahead = (k..here.len()).take_while(|&m| !steady && (m < k + 2 || at[m] <= end));
                [here[k], ahead.map(|m| here[m]).fold(if steady { least } else { here[k] }, f64::min)]
            })
            .collect::<Vec<_>>()
    });
    let tables = |run: usize, way: usize| -> Vec<Vec<f64>> {
        let table = |(l, read): (usize, &Vec<[f64; 2]>)| {
            let most = read.iter().map(|m| m[way]);
            let most = if run == 1 { most.rev().collect() } else { most.collect() };
            ceiling(most, &curves[run], &ats[run], &jerks[run], (l + 1) as f64 * level)
        };
        read.iter().enumerate().map(table).collect()
    };
    let most = [[tables(0, 0), tables(0, 1)], [tables(1, 1), tables(1, 0)]];
    let lowest_ahead = [lowest_ahead(&curves[0]), lowest_ahead(&curves[1])];
    Ok(PieceLimits { at: ats, tops, lowest, curve: curves, lowest_ahead, level, most, jerk: jerks, along })
}

/// A table of `ceiling` at the distance `s`, between its places by straight lines.
fn ceiling_at(most: &[f64], at: &[f64], s: f64) -> f64 {
    let k = gap_of(at, s);
    most[k] + ((s - at[k]) / (at[k + 1] - at[k])).clamp(0.0, 1.0) * (most[k + 1] - most[k])
}

/// The speed curve of a run (`PieceLimits::curve`) at the distance `s`: its speed, its acceleration v dv/ds (straight
/// between the middles of the places' gaps) and its jerk, v times the change of that acceleration per distance.
fn along_curve(curve: &[f64], at: &[f64], s: f64) -> [f64; 3] {
    let n = curve.len();
    let k = gap_of(at, s);
    let share = ((s - at[k]) / (at[k + 1] - at[k])).clamp(0.0, 1.0);
    let speed = (curve[k] + share * (curve[k + 1] - curve[k])).max(0.0).sqrt();
    let acc = |i: usize| (curve[i + 1] - curve[i]) / (2.0 * (at[i + 1] - at[i]));
    // The two middles around s, or the nearest two.
    let i = if share < 0.5 { k.saturating_sub(1) } else { k }.min(n - 3);
    let (a0, a1, apart) = (acc(i), acc(i + 1), 0.5 * (at[i + 2] - at[i]));
    let share = ((s - 0.5 * (at[i] + at[i + 1])) / apart).clamp(0.0, 1.0);
    [speed, a0 + share * (a1 - a0), speed * (a1 - a0) / apart]
}

/// A jerk-limited run along a piece from the speed `from`, with no acceleration, at the distance `start` from where it
/// starts (the piece's start, or its end with `backward`, by `PieceLimits::curve` and `most` [1]), until the speed
/// reaches `top` with no acceleration, no further than `end`. Its knots (time, distance, speed, acceleration) with the
/// jerk constant between them, at steps of `step`. `None` where it does not reach top by `end`, or stops. With no top
/// (infinite) the run follows the curve as far as `end` and its knots end there; `None` where it gets above the curve
/// (it aims `CURVE_SHORT` below it): it started faster than the curve lets it slow down (`curve_join`).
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
    follow_from(limits, [0.0, start, from, 0.0], top, end, backward, step)
}

/// `follow` from a knot on its way.
fn follow_from(
    limits: &PieceLimits,
    from: [f64; 4],
    top: f64,
    end: f64,
    backward: bool,
    step: f64,
) -> Option<Vec<[f64; 4]>> {
    let (curve, [up, down]) = (&limits.curve[backward as usize], &limits.most[backward as usize]);
    let at = &limits.at[backward as usize];
    let mut knots = vec![from];
    // With no top the run comes onto the curve from both sides, so it aims a little below it.
    let aim = if top.is_infinite() { 1.0 - CURVE_SHORT } else { 1.0 };
    // (Twice the time along the curve: a run gets onto it from rest.)
    let most_steps = RUN_STEPS.max((2.0 * limits.along / step).min(2.0 * CHAIN_STEPS_MOST) as usize);
    while knots.len() < most_steps {
        let [t, s, v, a] = knots[knots.len() - 1];
        // The acceleration rises, and is planned to come back to zero, at the least jerk of the way ahead; it falls at up
        // to the jerk of the place itself.
        let [here, jerk] = limits.jerk_at(backward, s);
        let (rise, drop) = (jerk * step, here * step);
        // (A jerk that falls on the way may leave too little room to come to no acceleration: `rest`, a hundredth of a step.)
        let rest = 0.01 * drop;
        if v >= top {
            return (a <= rest).then_some(knots);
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
            if a > here * h + rest {
                return None;
            }
            let s = s + v * h + a * h * h / 3.0;
            knots.push([t + h, s, top, 0.0]);
            return (s <= end).then_some(knots);
        }
        let ahead = s + v * step + (a / 2.0 + rise / 6.0) * step * step;
        // Onto the curve: with y the acceleration above the curve's after this step and g the gap to the curve's speed
        // then, at the jerk k beside the curve's own the gap closes as y falls to zero where y^2 <= 2 k g, and
        // g = gap - y step / 2, gap = curve - v - (a + curve's a) step / 2 at an acceleration rising evenly to it.
        // (A curve that rises does so along the way, on which the run is slower than the curve.)
        let [speed, acc, own] = along_curve(curve, at, ahead);
        let acc = if acc > 0.0 { acc * (v / speed).min(1.0) } else { acc };
        let k = (jerk - own.abs()).max((1.0 - CURVE_JERK) * jerk);
        let gap = aim * speed - v - 0.5 * (a + acc) * step;
        let y =
            if gap >= 0.0 { 0.5 * ((k * k * step * step + 8.0 * k * gap).sqrt() - k * step) } else { 2.0 * gap / step };
        // The ceilings for the most speed the run can reach if its acceleration falls to zero from after this step.
        let high = (a + rise).max(0.0);
        let level = limits.level_of(v + (a + rise / 2.0) * step + high * high / (2.0 * jerk));
        let floor = (-ceiling_at(&down[level], at, ahead) - a).clamp(-drop, rise);
        let du = brake.min(ceiling_at(&up[level], at, ahead) - a).min(rise).max(floor);
        // Below the curve all the way if the acceleration falls to zero from after this step: the speed rises to
        // `reach` over the time a / jerk; there the curve's own slowing down has to have room (y >= 0 at no gap).
        let after = a + du;
        let reach = v + (a + du / 2.0) * step + after.max(0.0).powi(2) / (2.0 * jerk);
        let there = ahead + reach * after.max(0.0) / jerk;
        let [end_speed, end_acc, end_own] = along_curve(curve, at, there);
        let room = (jerk - end_own.abs()).max((1.0 - CURVE_JERK) * jerk);
        // (To the rounding of a run that ends on the curve's speed.)
        let reach = reach * (1.0 - 1e-9) / aim;
        // Below the lowest of the curve all the rest of the way, the run never has to follow its slowing down: a curve
        // that falls faster than the jerk can follow but stays above the run (a turn about z alone, whose motors' speed
        // limit falls by a fifth over the turn) held the run at rest and refused the piece as a crawl. The way ends at
        // `end`: what the curve does beyond it is the other run's.
        let below_rest = reach * reach <= limits.lowest_between(backward, ahead, end);
        let clear = reach * reach <= limits.lowest_between(backward, ahead, there.min(end))
            && (below_rest
                || there >= end && top.is_finite()
                || end_acc.min(0.0).powi(2) <= 2.0 * room * (end_speed - reach).max(0.0));
        let du = if clear { du } else { du.min(y + acc - a).max(floor) };
        let next = [t + step, s + v * step + (a / 2.0 + du / 6.0) * step * step, v + (a + du / 2.0) * step, a + du];
        if top.is_infinite() {
            if next[1] > end {
                return Some(knots);
            }
            // (The ceilings are read at speeds up to the curve's: above it they do not hold.)
            if next[2] > along_curve(curve, at, next[1])[0] {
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
    let whole = length + slack;
    let start = hold * v0;
    let last = |run: &[[f64; 4]]| run[run.len() - 1][1];
    // The second run only has to go as far as the first leaves it: either may be the first, as the speed curve may be
    // low at either end of the piece.
    let rise_first = || {
        let rise = follow(limits, v0, top, [start, whole - hold * v1], false, step)?;
        let fall = follow(limits, v1, top, [hold * v1, whole - last(&rise)], true, step)?;
        Some((rise, fall))
    };
    let fall_first = || {
        let fall = follow(limits, v1, top, [hold * v1, whole - start], true, step)?;
        let rise = follow(limits, v0, top, [start, whole - last(&fall)], false, step)?;
        Some((rise, fall))
    };
    let (rise, fall) = rise_first().or_else(fall_first)?;
    let reached = last(&rise);
    let (braking, took) = ((length - fall[fall.len() - 1][1]).max(reached), fall[fall.len() - 1][0]);
    // The cruise between the climbs holds at top at every place it passes.
    if !limits.cruises(top, reached, braking) {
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
    joined(limits, length, [v0, v1], hold, step, [&rise, &fall])
}

/// `curve_join` of the runs `rise` and `fall`.
fn joined(
    limits: &PieceLimits,
    length: f64,
    [v0, v1]: [f64; 2],
    hold: f64,
    step: f64,
    [rise, fall]: [&[[f64; 4]]; 2],
) -> Option<Vec<[f64; 4]>> {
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
            if run_at(fall, mid)[0] < back { early = mid } else { late = mid }
        }
        let t = 0.5 * (early + late);
        let [_, v, a] = run_at(fall, t);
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
        let [s, v, _] = run_at(rise, t);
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
    let [s_meet, v_meet, a_meet] = run_at(rise, t_meet);
    let [took, v_fall, a_fall] = fall_at(s_meet);
    let [jerk, _] = limits.jerk_at(false, s_meet);
    if (v_meet - v_fall).abs() > KEPT_BACK * v_meet.max(1e-9) || (a_meet - a_fall).abs() > 4.0 * jerk * step {
        return None;
    }
    // The switch keeps the jerk limit over the profile cycle up to it and over the one after it: from the rise's
    // acceleration a cycle before the meet to the fall's at its first knot after it, and from the rise's at the meet to the
    // fall's a cycle on. (A rise still ramping at the full jerk met a fall a cycle's jerk further
    // on, 4 steps' worth, and the plan stepped its acceleration on the same way: 1.23 times the jerk over that cycle.)
    let after = fall.partition_point(|knot| knot[1] < length - s_meet);
    let [t_back, _, _, a_back] = rise[meet.saturating_sub(STEPS_PER_CYCLE as usize)];
    let steps = |k: usize, from: f64, before: f64| {
        let [t, _, _, a] = fall[k];
        (a + from).abs() > jerk * (before + took - t) * (1.0 + 1e-9)
    };
    if after > 0
        && (steps(after - 1, a_back, t_meet - t_back)
            || steps(after.saturating_sub(STEPS_PER_CYCLE as usize), a_meet, 0.0))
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

/// Where two pieces of a chain meet: the highest speed there and the share of the axes' jerk that the steps of the axes'
/// rates take at it (`junction_in_chain`).
type Joint = [f64; 2];

/// The places of a chain of pieces with no stop between them, laid end to end: the distance `at` of each, which two of
/// the pieces' own places bound it (`of`, counted through the chain; the same one twice for a place of a piece), the cap
/// of its speed (a junction's), and per gap between two of them the jerk along the path the ramps may use.
pub(super) struct Chain {
    pub(super) at: Vec<f64>,
    pub(super) of: Vec<[usize; 2]>,
    pub(super) cap: Vec<f64>,
    pub(super) jerk: Vec<f64>,
}

impl Chain {
    /// From each piece's number of gaps between its places, their spacing and its jerk, and the `joints` between them, each
    /// passed no faster than the pieces `beside` it allow. Within two cycles of a joint the ramps leave the steps of the
    /// axes' rates there their share of the jerk, which falls with the speed at least as fast as the speed itself.
    pub(super) fn new(pieces: &[(usize, f64, f64)], joints: &[Joint], beside: &[f64], cycle: f64) -> Self {
        let slowed = |(&[v, share], most): (&Joint, &f64)| [v.min(*most), share * (most / v).min(1.0)];
        let joints: Vec<Joint> = joints.iter().zip(beside).map(slowed).collect();
        let mut out = Self { at: vec![0.0], of: vec![[0, 0]], cap: vec![f64::INFINITY], jerk: Vec::new() };
        let reach = |[v, share]: Joint| if share > 1e-3 { 2.0 * cycle * v } else { 0.0 };
        let (mut first, mut start) = (0, 0.0);
        for (i, &(gaps, spacing, jerk)) in pieces.iter().enumerate() {
            // A place of its own at the end of a joint's reach where that ends well inside a gap.
            let inside = |reach: f64| reach > 0.0 && reach < 0.8 * spacing;
            let before = if i > 0 { reach(joints[i - 1]) } else { 0.0 };
            let after = joints.get(i).map_or(0.0, |j| reach(*j));
            let mut push = |at: f64, of: [usize; 2]| {
                out.at.push(at);
                out.of.push(of);
                out.cap.push(f64::INFINITY);
                out.jerk.push(jerk);
            };
            for k in 0..gaps {
                let (from, both) = (k as f64 * spacing, [first + k, first + k + 1]);
                let ends = [(k == 0 && inside(before), before), (k + 1 == gaps && inside(after), spacing - after)];
                let mut ends: Vec<f64> = ends.into_iter().filter(|(is, _)| *is).map(|(_, own)| own).collect();
                ends.sort_by(f64::total_cmp);
                ends.dedup_by(|b, a| *b - *a < 1e-3 * spacing);
                ends.iter().for_each(|own| push(start + from + own, both));
                push(start + from + spacing, [first + k + 1; 2]);
            }
            (first, start) = (first + gaps + 1, start + gaps as f64 * spacing);
            if let (Some(joint), Some(cap), Some(of)) = (joints.get(i), out.cap.last_mut(), out.of.last_mut()) {
                (*cap, *of) = (joint[0], [first - 1, first]);
            }
        }
        // The joints' share of the jerk off the ramps' around them.
        let mut start = 0.0;
        for (&(gaps, spacing, _), &joint) in pieces.iter().zip(&joints) {
            start += gaps as f64 * spacing;
            let (reach, share) = (reach(joint), joint[1]);
            if reach > 0.0 {
                let from = gap_of(&out.at, start - reach * (1.0 - 1e-9));
                let to = out.at.partition_point(|s| *s < start + reach * (1.0 - 1e-9));
                out.jerk[from..to.min(out.at.len() - 1)].iter_mut().for_each(|j| *j *= 1.0 - share);
            }
        }
        out
    }
}

/// How fast a chain passes from the piece `a` into `b` (as `junction_speed`, but no ramp-free cycles around the place:
/// what the steps of an axis's speed and acceleration there take of its jerk over one cycle, together up to half, the
/// ramps leave it, `Chain::new`), and the largest share of an axis's jerk those steps take at that speed.
pub(super) fn junction_in_chain(a: &Geo, b: &Geo, axes: &[AxisInfo], cycle: f64) -> Joint {
    let ([_, dir0, curve0], [_, dir1, curve1]) = (a.at(a.length()), b.at(0.0));
    // Per axis v |step of direction| / cycle^2 + v^2 |step of curvature| / cycle.
    let steps = |i: usize| ((dir1[i] - dir0[i]).abs() / (cycle * cycle), (curve1[i] - curve0[i]).abs() / cycle);
    let speed = axes.iter().enumerate().map(|(i, axis)| {
        let ((d, c), half) = (steps(i), 0.5 * axis.max_jerk);
        2.0 * half / (d + (d * d + 4.0 * c * half).sqrt())
    });
    let speed = speed.fold(f64::INFINITY, f64::min);
    let share = |v: f64| {
        let taken = |(i, axis): (usize, &AxisInfo)| (steps(i).0 * v + steps(i).1 * v * v) / axis.max_jerk;
        axes.iter().enumerate().map(taken).fold(0.0, f64::max)
    };
    [speed, if speed.is_finite() { share(speed) } else { 0.0 }]
}

/// `chain_knots` under the limits that `of` makes of a share of the jerk for the speed curve: where no run holds on to the
/// curve, a gentler one.
pub(super) fn chain_timed(
    of: impl Fn(f64) -> Result<PieceLimits, CommandError>,
    length: f64,
    cycle: f64,
) -> Option<Vec<[f64; 4]>> {
    [1.0, 0.5, 0.2].iter().find_map(|gentler| chain_knots(&of(gentler * CURVE_JERK).ok()?, length, cycle))
}

/// The most steps along a chain's speed curve: 42 minutes without a stop at a cycle of 1 ms, 80 MB of knots per run.
///
/// shortcut: a longer stretch is timed piece by piece, each ramping from no acceleration to none. Steps that grow where
/// the speed is constant if programs run longer without a stop.
const CHAIN_STEPS_MOST: f64 = 2.5e6;

/// The quickest timing of a chain from rest to rest under its `limits`: the runs from its two ends follow the speed curve
/// through every piece and meet on it (`joined`) or, where they meet below it at a peak, each brakes for the highest speed
/// `top` at which both have room to come to no acceleration, and the chain cruises between them. Knots as
/// `piece_timing`'s; `None` where neither works.
fn chain_knots(limits: &PieceLimits, length: f64, cycle: f64) -> Option<Vec<[f64; 4]>> {
    // A long chain at a step per cycle: its ramps are resolved well enough, and its knots fit into memory.
    let step = if limits.along < 60.0 { cycle / STEPS_PER_CYCLE } else { cycle };
    if !(limits.along / step <= CHAIN_STEPS_MOST) {
        return None;
    }
    let rise = follow(limits, 0.0, f64::INFINITY, [0.0, length], false, step)?;
    let fall = follow(limits, 0.0, f64::INFINITY, [0.0, length], true, step)?;
    if let Some(knots) = joined(limits, length, [0.0; 2], 0.0, step, [&rise, &fall]) {
        return Some(knots);
    }
    // Where they meet: the rise's first knot as fast as the fall at the same place, and the fall's first beyond it.
    let fall_speed = |s: f64| {
        let k = fall.partition_point(|knot| knot[1] <= length - s).clamp(1, fall.len() - 1);
        let ([_, s0, v0, _], [_, s1, v1, _]) = (fall[k - 1], fall[k]);
        v0 + (v1 - v0) * ((length - s - s0) / (s1 - s0).max(1e-300)).clamp(0.0, 1.0)
    };
    let reach = length - fall[fall.len() - 1][1];
    let meet = rise.iter().position(|&[_, s, v, _]| s >= reach && v >= fall_speed(s))?;
    let (s_meet, v_meet) = (rise[meet][1], rise[meet][2]);
    let back = fall.partition_point(|knot| knot[1] < length - s_meet).min(fall.len() - 1);
    // A run up to `top`: itself as far as its last knot that is as fast before it comes up to the meeting (from its start
    // where none is), and from there braking for the top.
    let up_to = |run: &[[f64; 4]], meet: usize, top: f64, backward: bool| {
        let rising = run[..=meet].iter().rposition(|knot| knot[2] < top)?;
        let from = run[..rising].iter().rposition(|knot| knot[2] >= top).map_or(0, |k| k + 1);
        Some((from, follow_from(limits, run[from], top, length, backward, step)?))
    };
    let timing = |top: f64| {
        let (up, down) = (up_to(&rise, meet, top, false)?, up_to(&fall, back, top, true)?);
        let ([t, reached, ..], [took, back, ..]) = (up.1[up.1.len() - 1], down.1[down.1.len() - 1]);
        let braking = length - back;
        if braking < reached - 1e-9 * length || !limits.cruises(top, reached, braking) {
            return None;
        }
        Some((up, down, t + (braking - reached).max(0.0) / top + took))
    };
    let top = highest_fitting_scan(0.0, v_meet, |top| top > 0.0 && timing(top).is_some());
    let ((from, up), (to, down), end) = if top > 0.0 { timing(top)? } else { return None };
    let mut knots = [&rise[..from], &up[..]].concat();
    let back = down.iter().rev().chain(fall[..to].iter().rev());
    knots.extend(back.map(|[t, s, v, a]| [end - t, length - s, *v, -a]));
    Some(knots)
}

/// The path from one stop to the next: its first piece, how many, and its knots (time, distance, speed, acceleration, the
/// jerk constant between two of them) from its start.
pub(super) struct Stretch {
    pub(super) first: usize,
    pub(super) pieces: usize,
    pub(super) knots: Vec<[f64; 4]>,
}

/// The poses of the pieces `geo`, one per cycle, timed by the stretches they make up.
pub(super) fn poses(axes: &[AxisInfo], geo: &[Geo], stretches: &[Stretch], cycle: f64) -> Vec<(f64, Vec<f64>)> {
    let last = |s: &Stretch| s.knots[s.knots.len() - 1][0];
    let durations: Vec<f64> = stretches.iter().map(last).collect();
    let total: f64 = durations.iter().sum();
    let mut points = Vec::new();
    let (mut i, mut start, mut next) = (0, 0.0, 0);
    // The piece the distance falls into and where it starts, both from the stretch's start.
    let (mut piece, mut before) = (0, 0.0);
    for k in 0..=(total / cycle - 1e-9).ceil() as usize {
        let was = i;
        let t = piece_at(&durations, k as f64 * cycle, &mut i, &mut start);
        if i != was {
            (next, piece, before) = (0, 0, 0.0);
        }
        let Stretch { first, pieces, knots } = &stretches[i];
        while next < knots.len() && knots[next][0] <= t {
            next += 1;
        }
        let s = if next >= knots.len() {
            knots[knots.len() - 1][1]
        } else {
            let ([t0, s, v, a], [t1, .., a1]) = (knots[next - 1], knots[next]);
            let (h, tau) = (t1 - t0, t - t0);
            let jerk = if h > 0.0 { (a1 - a) / h } else { 0.0 };
            s + v * tau + a * tau * tau / 2.0 + jerk * tau.powi(3) / 6.0
        };
        while piece + 1 < *pieces && s - before >= geo[first + piece].length() {
            before += geo[first + piece].length();
            piece += 1;
            #[cfg(test)]
            testkit::WALKED.with(|w| w.set(w.get() + 1));
        }
        let on = &geo[first + piece];
        points.push((k as f64 * cycle, within(axes, on.at((s - before).clamp(0.0, on.length()))[0].clone())));
    }
    points
}

/// How many pieces each stretch of the path `geo` has, from one stop to the next.
pub(super) fn stretch_sizes(geo: &[Geo]) -> Vec<usize> {
    let mut sizes = Vec::new();
    let mut first = 0;
    while first < geo.len() {
        let more = geo[first..].windows(2).take_while(|w| !corner(&w[0], &w[1])).count();
        sizes.push(more + 1);
        first += more + 1;
    }
    sizes
}

/// Up to this many pieces a stretch is timed both ways (`stretches`): the speed curve a chain follows bends with half the
/// jerk (`CURVE_JERK`), and from one rounded corner to the next with a short line between the pieces one by one, which
/// ramp at all of it, are up to a fifth quicker.
///
/// shortcut: a longer stretch is a chain only, for the time the planning takes. Split chains at their slowest places if
/// long programs of rounded corners need it.
const TIMED_BOTH_WAYS: usize = 100;

/// The stretches of the path `geo`: the pieces between two stops as one by `chain` (with the joints between them), or
/// each by its knots of `single` where that is quicker (`TIMED_BOTH_WAYS`) or no chain is found.
pub(super) fn stretches(
    axes: &[AxisInfo],
    geo: &[Geo],
    cycle: f64,
    single: impl Fn(std::ops::Range<usize>) -> Result<Vec<Vec<[f64; 4]>>, CommandError>,
    chain: impl Fn(std::ops::Range<usize>, &[Joint]) -> Option<Vec<[f64; 4]>>,
) -> Result<Vec<Stretch>, CommandError> {
    let took = |knots: &Vec<[f64; 4]>| knots[knots.len() - 1][0];
    let mut out: Vec<Stretch> = Vec::new();
    let mut first = 0;
    for pieces in stretch_sizes(geo) {
        let of = first..first + pieces;
        let joints: Vec<Joint> =
            geo[of.clone()].windows(2).map(|w| junction_in_chain(&w[0], &w[1], axes, cycle)).collect();
        let whole = (pieces > 1).then(|| chain(of.clone(), &joints)).flatten();
        let alone = if whole.is_none() || pieces <= TIMED_BOTH_WAYS { Some(single(of)?) } else { None };
        match (whole, alone) {
            (Some(knots), alone) if alone.as_ref().is_none_or(|a| took(&knots) < a.iter().map(took).sum()) => {
                out.push(Stretch { first, pieces, knots });
            }
            (_, alone) => out.extend(alone.into_iter().flatten().enumerate().map(|(i, knots)| Stretch {
                first: first + i,
                pieces: 1,
                knots,
            })),
        }
        first += pieces;
    }
    Ok(out)
}

/// The timing of `plan_time_optimal`: the look-ahead of `timed` over the junction speeds (`junction_speeds`), with each
/// piece timed point by point under its `PieceLimits`: by `piece_timing` at the highest top that fits, or by
/// `curve_join`, whichever is the quicker; and pieces with no corner between them as one `chain` where that is quicker.
pub(super) fn timed_by_motors(
    axes: &[AxisInfo],
    geo: &[Geo],
    limits: impl Fn(usize) -> Result<PieceLimits, CommandError>,
    cycle: f64,
    chain: impl Fn(std::ops::Range<usize>, &[Joint]) -> Option<Vec<[f64; 4]>>,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    let single = |of: std::ops::Range<usize>| {
        let limits = of.clone().map(&limits).collect::<Result<Vec<_>, _>>()?;
        let geo = &geo[of];
        let speed = junction_speeds(axes, geo, &limits, cycle, true);
        (0..geo.len())
            .map(|i| piece_knots(&limits[i], geo[i].length(), [speed[i], speed[i + 1]], cycle, true))
            .collect()
    };
    let stretches = stretches(axes, geo, cycle, single, chain)?;
    let total: f64 = stretches.iter().map(|s| s.knots[s.knots.len() - 1][0]).sum();
    // A crawl near a singularity, or where the motors' limits slow the path to one, would ask for a pose per cycle
    // without bound and fill the memory: refused beyond `PLAN_LONGEST`, and beyond `PLAN_POINTS_MOST` poses where a
    // cycle below 0.1 ms makes that the tighter bound.
    if !(total <= PLAN_LONGEST && total / cycle <= PLAN_POINTS_MOST) {
        return Err(CommandError { key: "error-path-singular" });
    }
    Ok(poses(axes, geo, &stretches, cycle))
}

/// The limits of the pieces read (`piece_places`) as one chain.
pub(super) fn chain_limits(
    read: &[(Vec<Place>, f64, f64)],
    joints: &[Joint],
    cycle: f64,
    share: f64,
) -> Result<PieceLimits, CommandError> {
    let pieces: Vec<(usize, f64, f64)> = read.iter().map(|(p, spacing, jerk)| (p.len() - 1, *spacing, *jerk)).collect();
    let places: Vec<&Place> = read.iter().flat_map(|(p, ..)| p).collect();
    // (A last place's top and a first one's.)
    let beside: Vec<f64> = read.windows(2).map(|w| w[0].0[w[0].0.len() - 1].top.min(w[1].0[0].top)).collect();
    let Chain { at, of, cap, jerk } = Chain::new(&pieces, joints, &beside, cycle);
    let tops = of.iter().zip(&cap).map(|([a, b], cap)| places[*a].top.min(places[*b].top).min(*cap)).collect();
    let most = |k: usize, v: f64| {
        let [a, b] = of[k];
        let one = places[a].most_each_way(v);
        if a == b {
            return one;
        }
        let other = places[b].most_each_way(v);
        [one[0].min(other[0]), one[1].min(other[1])]
    };
    limits_over(at, tops, &most, &jerk, LEVELS, share)
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let (at, tops): (Vec<f64>, Vec<f64>) = places.iter().enumerate().map(|(k, p)| (0.01 * k as f64, p.top)).unzip();
        let x = smoothed(&at, &tops, &|k, v| places[k].most_each_way(v), &[CURVE_JERK * jerk; 40], 1.0);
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

    /// A short piece whose top speed rises evenly along it, 25 mm from 0.1 to 2 m/s, with 195 m/s^2 and 2500 m/s^3. The
    /// jerk alone allows 4 (d / 2 j)^(1/3) = 4 (0.025 / 5000)^(1/3) = 0.0684 s; the slow start costs some of it: at 1 mm
    /// from rest that run is at (9 j / 2)^(1/3) s^(2/3) = 0.224 m/s, where the piece allows 0.176. Before, the run from the
    /// end looked at the slow start it never gets to, and the piece took 0.263 s. The same for the piece turned round.
    #[test]
    fn a_short_piece_whose_speed_curve_rises_is_not_held_to_its_slowest_place() {
        let (length, count, jerk) = (0.025, 32, 2500.0);
        for turned in [false, true] {
            let at = (0..=count).map(|k| length * k as f64 / count as f64).collect();
            let share = |k: usize| if turned { count - k } else { k } as f64 / count as f64;
            let tops: Vec<f64> = (0..=count).map(|k| 0.1 + 1.9 * share(k)).collect();
            let limits = limits_over(at, tops, &|_, _| [195.0; 2], &vec![jerk; count], 1, CURVE_JERK).unwrap();
            let knots = piece_knots(&limits, length, [0.0; 2], 1e-3, true).unwrap();
            let took = knots[knots.len() - 1][0];
            assert!(took > 4.0 * (length / (2.0 * jerk)).cbrt() && took < 0.078, "{took} s, turned {turned}");
            for [_, s, v, _] in &knots {
                // Between two places the bound is straight in v^2.
                let place = (s / length * count as f64).min(count as f64 - 1e-9);
                let (k, on) = (place as usize, place.fract());
                let top = |k: usize| (0.1 + 1.9 * share(k)).powi(2);
                let bound = (top(k) + on * (top(k + 1) - top(k))).sqrt();
                assert!(*v <= bound * 1.001, "{v} m/s over {bound} at {s} m, turned {turned}");
            }
        }
    }

    /// The speed curve leaves a slow stretch on a bend whose acceleration goes to nothing at its top speed. Places 1 mm
    /// apart hold 0.3 m/s over the first 10 mm and 0.9 m/s after it, with a (1 - (v / top)^2) of 20 m/s^2 left at v. From
    /// 0.09 m^2/s^2 to 0.81 at up to 2 * 0.9 * 20 m/s^2 takes 20 mm and more where the room shrinks; 0.1 m on the curve is
    /// near its top. Before, the acceleration at a place's top (none) held for the rise to it and the curve stayed at 0.3.
    #[test]
    fn the_speed_curve_rises_from_a_place_run_at_its_top() {
        let at: Vec<f64> = (0..=120).map(|k| k as f64 * 1e-3).collect();
        let top = |k: usize| if k <= 10 { 0.3 } else { 0.9 };
        let tops: Vec<f64> = (0..=120).map(top).collect();
        let most = |k: usize, v: f64| [20.0 * (1.0 - (v / top(k)).powi(2)).max(0.0); 2];
        let x = smoothed(&at, &tops, &most, &[500.0; 120], 0.9);
        assert!(x[..=10].iter().all(|x| (x.sqrt() - 0.3).abs() < 1e-3) && x[110].sqrt() > 0.88, "{x:?}");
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

    /// The bound of a motor's turn per distance (`singular_turn`): at 400 rad/s on a piece of 2 m the slowest crawl is
    /// 2 m / 1000 s = 2 mm/s, so 400 / 0.002 = 2e5 rad per m; on a piece of 1 mm the bound would be 4e8, held to the cap 1e6.
    #[test]
    fn a_motors_turn_per_distance_is_bounded_by_its_speed_over_the_slowest_crawl() {
        assert!((singular_turn(400.0, 2.0) - 2e5).abs() < 1e-6);
        assert_eq!(singular_turn(400.0, 1e-3), SINGULAR_TURN);
    }
}
