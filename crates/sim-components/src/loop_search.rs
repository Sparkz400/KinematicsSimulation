//! The velocity loops' margins with few measured points (`analysis::velocity_loop_margins`). A margin is read between
//! two or three points of a loop's response, and measuring all the 60 to 1000 of them (`velocity_loop_responses`), each
//! 0.2 s or more of simulated time, was most of the cost. So one short sweep at the measurement's own amplitude
//! estimates the whole response first (`Trace`): wherever the estimate, with room for its error, could set a margin, the
//! point is measured as the full measurement does it, on the same frequencies, and the margins are read from those.
//! Where the estimate turns out worse than thought, the room grows, up to the full measurement. Below the band, where a
//! soft-geared or friction-held loop crosses over and the sweep says little, what the estimate was off by in the config
//! as it is corrects it at the other poses and bounds (`Known`). In the band it does not: a bound that moves a resonance
//! moves the error too, and the toggle press's second crossover was missed. Both ends of every gain crossover are
//! measured, whatever phase the estimate has there: the D3's was 12 degrees off at the one with the least margin.
//! Loops that answer that sweep alike (`Trace::same`) are one loop: a bound that a motor's loop does not feel, motors
//! equal by symmetry.

use crate::analysis::{LOOP_FLOOR_HZ, LoopPoint, check_cancelled, loop_point, read_margins, refinement, sweep_phase};
use crate::sim::{Sim, Snapshot};
use sim_core::ConfigError;
use std::f64::consts::TAU;

/// The estimate's record: the sweep over the band, then the loop coming to rest.
const SWEEP_S: f64 = 0.2;
const REST_S: f64 = 0.2;

/// Two loops are the same where their torques during the sweep never differ by more than this share of its amplitude.
const SAME: f64 = 1e-4;

/// The room left for the estimate's error at least: how far (dB, degrees) from setting a margin a point may lie and still
/// be measured. `ROOM_GROWS` times the error found at the points measured where that is more.
const ROOM_DB: f64 = 2.0;
const ROOM_DEG: f64 = 15.0;
const ROOM_GROWS: f64 = 1.5;
/// With more room than this the estimate is of no use. Points beyond `DEEP_DB` from |L| = 1 do not count for it.
const ROOM_MOST_DB: f64 = 6.0;
const ROOM_MOST_DEG: f64 = 40.0;
const DEEP_DB: f64 = 25.0;

/// How a motor's loop answered a sweep of its test torque at rest: per velocity cycle the injected torque, the torque
/// the loop asked for, the motor's torque and its speed, the last three from what they were at the start.
pub(crate) struct Trace {
    cycle: f64,
    amplitude: f64,
    samples: Vec<[f64; 4]>,
    /// The torque stayed within its limits, and the loop came to rest: the record says something about the linear loop.
    usable: bool,
}

impl Trace {
    pub fn record(sim: &mut Sim, motor: usize, amplitude: f64) -> Trace {
        sim.control.unrounded_encoders();
        let cycle = sim.control.drive_params().velocity_cycle;
        let (every, t0) = ((cycle / sim.dt).round() as u64, sim.time());
        let motors = sim.control.drives.len();
        let (mut pos, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
        let (mut samples, mut limited) = (Vec::new(), false);
        while sim.time() - t0 < SWEEP_S + REST_S {
            let (due, t) = (sim.step.is_multiple_of(every), sim.time() - t0);
            if due {
                sim.control.drives[motor].torque_injection =
                    if t < SWEEP_S { amplitude * sweep_phase(t, SWEEP_S, 0.25 / cycle).sin() } else { 0.0 };
            }
            sim.step();
            if due {
                sim.machine.motor_state(&sim.state, &mut pos, &mut speed);
                let (p, drive) = (sim.control.drive_params_of(motor), &sim.control.drives[motor]);
                let (low, high) = p.torque_range_at(speed[motor], drive.max_voltage(p));
                let e = drive.torque_demand + drive.torque_injection;
                limited |= !(low < e && e < high);
                samples.push([drive.torque_injection, drive.torque_demand, drive.torque, speed[motor]]);
            }
        }
        let start = samples[0];
        for s in &mut samples {
            for k in 1..4 {
                s[k] -= start[k];
            }
        }
        let tail = &samples[samples.len() * 7 / 8..];
        let mean = tail.iter().map(|s| s[1]).sum::<f64>() / tail.len() as f64;
        let rest = (tail.iter().map(|s| (s[1] - mean).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
        Trace { cycle, amplitude, samples, usable: !limited && rest < amplitude }
    }

    /// The loop answered this sweep as it did `other`'s: the same loop, whatever differs elsewhere in the machine.
    pub fn same(&self, other: &Trace) -> bool {
        self.within(other, SAME)
    }

    /// The two torques never differ by more than `share` of the sweep's amplitude.
    pub fn within(&self, other: &Trace, share: f64) -> bool {
        let near = |a: f64, b: f64| (a - b).abs() <= share * self.amplitude;
        self.usable
            && other.usable
            && self.cycle == other.cycle
            && self.samples.len() == other.samples.len()
            && self.samples.iter().zip(&other.samples).all(|(a, b)| near(a[0], b[0]) && near(a[1], b[1]))
    }

    /// The loop at `frequency` as the record has it: the ratio of the Fourier integrals over it, which for a linear loop
    /// at rest at both ends is the response itself. Over the whole record (the last quarter fading out, for a loop not
    /// quite at rest), which tells the sharpest resonances apart; or with `near` only while the sweep passes that
    /// frequency, which leaves out what friction and play do to the torque at other times.
    pub fn estimate(&self, frequency: f64, near: bool) -> LoopPoint {
        let end = self.samples.len() as f64 * self.cycle;
        // The record between these times counts, fading in and out over `edge`.
        let (from, to, edge) = if near {
            let passed = SWEEP_S * (frequency / 10.0).ln() / (0.025 / self.cycle).ln();
            (passed - 0.02 - 2.0 / frequency, passed + 0.04 + 4.0 / frequency, 0.02 + 2.0 / frequency)
        } else {
            (f64::NEG_INFINITY, end, end / 4.0)
        };
        let (sin, cos) = (TAU * frequency * self.cycle).sin_cos();
        let (mut c, mut s) = (1.0, 0.0);
        let mut sums = [[0.0; 2]; 4];
        for (n, sample) in self.samples.iter().enumerate() {
            let t = n as f64 * self.cycle;
            let inside = ((t - from).min(to - t) / edge).clamp(0.0, 1.0);
            let fade = 0.5 - 0.5 * (std::f64::consts::PI * inside).cos();
            for (sum, x) in sums.iter_mut().zip(sample) {
                (sum[0], sum[1]) = (sum[0] + fade * x * c, sum[1] - fade * x * s);
            }
            (c, s) = (c * cos - s * sin, s * cos + c * sin);
        }
        let [d, u, torque, speed] = sums;
        let e = [u[0] + d[0], u[1] + d[1]];
        let over = |a: [f64; 2], b: [f64; 2]| {
            let n = b[0] * b[0] + b[1] * b[1];
            [(a[0] * b[0] + a[1] * b[1]) / n, (a[1] * b[0] - a[0] * b[1]) / n]
        };
        let l = over(u, e);
        LoopPoint {
            frequency,
            re: -l[0],
            im: -l[1],
            sensitivity: e[0].hypot(e[1]) / d[0].hypot(d[1]),
            plant: over(speed, torque),
        }
    }

    /// The whole response by `estimate`, on the frequencies `velocity_loop_responses` would measure from `band` (in
    /// order).
    fn curve(band: &[f64], estimate: &impl Fn(f64) -> LoopPoint) -> Vec<LoopPoint> {
        let mut points: Vec<LoopPoint> = band.iter().map(|&f| estimate(f)).collect();
        loop {
            let more = splits(&points);
            if more.is_empty() {
                return points;
            }
            points.extend(more.into_iter().map(estimate));
            points.sort_by(|a, b| a.frequency.total_cmp(&b.frequency));
        }
    }
}

/// A loop measured before, much like the one to measure: its sweep, and its points measured.
pub(crate) type Known<'a> = (&'a Trace, &'a [LoopPoint]);

/// What the estimate of a `Known` loop was off by up to the band's `first` frequency: per frequency measured (in order)
/// the ratio of L as measured to L as estimated. Taken between two of them linearly over the logarithm of the frequency, and as at the last beyond them.
fn error_of(known: Option<Known>, near: bool, first: f64) -> Vec<(f64, [f64; 2])> {
    let Some((trace, points)) = known.filter(|(trace, _)| trace.usable) else { return Vec::new() };
    let mut error: Vec<(f64, [f64; 2])> = points
        .iter()
        .filter(|p| p.frequency <= first)
        .map(|p| {
            let e = trace.estimate(p.frequency, near);
            let n = e.re * e.re + e.im * e.im;
            (p.frequency, [(p.re * e.re + p.im * e.im) / n, (p.im * e.re - p.re * e.im) / n])
        })
        .filter(|(_, r)| r[0].is_finite() && r[1].is_finite())
        .collect();
    error.sort_by(|a, b| a.0.total_cmp(&b.0));
    error
}

/// The estimate `p` with `error` (`error_of`) taken off it.
fn corrected(p: LoopPoint, error: &[(f64, [f64; 2])]) -> LoopPoint {
    let k = error.partition_point(|(f, _)| *f < p.frequency);
    let ratio = match (k.checked_sub(1).map(|i| error[i]), error.get(k)) {
        (Some((fa, a)), Some(&(fb, b))) => {
            let share = (p.frequency / fa).ln() / (fb / fa).ln();
            [a[0] + share * (b[0] - a[0]), a[1] + share * (b[1] - a[1])]
        }
        (Some((_, r)), None) | (None, Some(&(_, r))) => r,
        (None, None) => return p,
    };
    let (re, im) = (p.re * ratio[0] - p.im * ratio[1], p.re * ratio[1] + p.im * ratio[0]);
    LoopPoint { re, im, sensitivity: 1.0 / (1.0 + re).hypot(im), ..p }
}

/// Where the response `points` is to be split (`refinement` of the loop gain and of the plant).
fn splits(points: &[LoopPoint]) -> Vec<f64> {
    let of = |value: fn(&LoopPoint) -> [f64; 2]| {
        refinement(&points.iter().map(|p| (p.frequency, value(p))).collect::<Vec<_>>())
    };
    let mut more = of(|p| [p.re, p.im]);
    more.extend(of(|p| p.plant));
    more.sort_by(f64::total_cmp);
    more.dedup();
    more
}

/// |L| in dB, and the angle between L and -1 in degrees.
fn place(p: &LoopPoint) -> (f64, f64) {
    (20.0 * p.re.hypot(p.im).log10(), (-p.im).atan2(-p.re).to_degrees().abs())
}

/// A loop's response as far as it is measured, in frequency order: each point with whether it was measured or estimated.
type Curve = Vec<(LoopPoint, bool)>;

/// The measurement of one motor's loop from a settled start, each frequency measured once.
pub(crate) struct Loop<'a> {
    pub sim: Sim,
    pub start: &'a Snapshot,
    pub motor: usize,
    pub amplitude: f64,
    /// The frequencies the full measurement starts from, in order, and the ratio it follows a loop below them with.
    pub band: &'a [f64],
    pub spacing: f64,
    pub measured: Vec<LoopPoint>,
}

impl Loop<'_> {
    pub fn measure(&mut self, frequency: f64) -> Result<LoopPoint, ConfigError> {
        if let Some(known) = self.measured.iter().find(|p| p.frequency == frequency) {
            return Ok(*known);
        }
        check_cancelled();
        self.sim.restore(self.start)?;
        self.measured.push(loop_point(&mut self.sim, self.motor, frequency, self.amplitude)?);
        Ok(self.measured[self.measured.len() - 1])
    }

    /// The response in frequency order, measured where it sets a margin and estimated from `trace` elsewhere:
    /// `analysis::loop_margins` of it is that of the full measurement.
    pub fn response(&mut self, trace: &Trace, known: Option<Known>) -> Result<Vec<LoopPoint>, ConfigError> {
        // With what was off for the loop measured before, where that one was followed below the band, then without.
        let first = self.band[0];
        let below = known.filter(|(_, points)| points.iter().any(|p| p.frequency < first));
        for known in below.into_iter().map(Some).chain([None]) {
            for near in [false, true].into_iter().filter(|_| trace.usable) {
                let error = error_of(known, near, first);
                let estimate = |f| {
                    let p = trace.estimate(f, near);
                    if f < first { corrected(p, &error) } else { p }
                };
                if let Some(points) = self.search(&self.band_from(known), &estimate)? {
                    return Ok(points);
                }
            }
        }
        self.full()
    }

    /// The band, and below it the frequencies `follow_down` went to for the loop `known`, where that crossed over below it.
    fn band_from(&self, known: Option<Known>) -> Vec<f64> {
        let lowest =
            known.iter().flat_map(|(_, points)| points.iter()).map(|p| p.frequency).fold(self.band[0], f64::min);
        let mut band = Vec::new();
        let mut f = self.band[0] / self.spacing;
        while f >= lowest {
            band.insert(0, f);
            f /= self.spacing;
        }
        band.extend(self.band);
        band
    }

    /// Every point, as `analysis::velocity_loop_responses` measures them.
    pub fn full(&mut self) -> Result<Vec<LoopPoint>, ConfigError> {
        let mut points = self.band.iter().map(|&f| self.measure(f)).collect::<Result<Vec<_>, _>>()?;
        self.follow_down(&mut points)?;
        loop {
            let more = splits(&points);
            if more.is_empty() || !points.iter().all(|p| p.re.is_finite()) {
                return Ok(points);
            }
            for f in more {
                points.push(self.measure(f)?);
            }
            points.sort_by(|a, b| a.frequency.total_cmp(&b.frequency));
        }
    }

    /// Measures below `points`' first one, by steps of the band's spacing, down to the gain crossover or `LOOP_FLOOR_HZ`.
    fn follow_down(&mut self, points: &mut Vec<LoopPoint>) -> Result<(), ConfigError> {
        while points[0].re.hypot(points[0].im) < 1.0 && points[0].frequency / self.spacing >= LOOP_FLOOR_HZ {
            points.insert(0, self.measure(points[0].frequency / self.spacing)?);
        }
        Ok(())
    }

    /// `response` by `estimate`; None where that proves too far off to search by (`ROOM_MOST_DB`, `ROOM_MOST_DEG`).
    fn search(
        &mut self,
        band: &[f64],
        estimate: &impl Fn(f64) -> LoopPoint,
    ) -> Result<Option<Vec<LoopPoint>>, ConfigError> {
        let mut curve: Curve = Trace::curve(band, estimate).into_iter().map(|p| (p, false)).collect();
        // Below the band the sweep says little: from its lowest point down as the full measurement.
        if place(&curve[0].0).0 < ROOM_DB {
            let mut below = vec![self.measure(curve[0].0.frequency)?];
            self.follow_down(&mut below)?;
            curve.splice(0..1, below.into_iter().map(|p| (p, true)));
        }
        let (mut room_db, mut room_deg) = (ROOM_DB, ROOM_DEG);
        loop {
            let points: Vec<LoopPoint> = curve.iter().map(|(p, _)| *p).collect();
            // What lies below the end the full measurement does not see; with no end yet it goes on down.
            let end = ends_at(&points, self.band[0]);
            if curve[end].1 && end > 0 {
                curve.drain(..end);
                continue;
            }
            let down = points[0].frequency / self.spacing;
            if curve[0].1 && place(&points[0]).0 < 0.0 && down >= LOOP_FLOOR_HZ {
                curve.insert(0, (self.measure(down)?, true));
                continue;
            }
            // A point that is no measurement: the margins are not valid, whatever the others say.
            if curve.iter().any(|(p, measured)| *measured && !p.re.is_finite()) {
                return Ok(Some(curve.into_iter().filter(|(_, measured)| *measured).map(|(p, _)| p).collect()));
            }
            if let Some(k) = wanted(&points, &curve, self.band[0], (room_db, room_deg)) {
                let ((was_db, was_deg), now) = (place(&curve[k].0), self.measure(curve[k].0.frequency)?);
                let (db, deg) = place(&now);
                curve[k] = (now, true);
                if db.abs() < DEEP_DB {
                    room_db = room_db.max(ROOM_GROWS * (db - was_db).abs());
                    room_deg = room_deg.max(ROOM_GROWS * (deg - was_deg).abs());
                }
                if room_db > ROOM_MOST_DB || room_deg > ROOM_MOST_DEG {
                    return Ok(None);
                }
                continue;
            }
            // Where a measured point left a step to its neighbour, or two measured ones are too far apart.
            let more = splits(&points);
            if more.is_empty() {
                return Ok(Some(points[end..].to_vec()));
            }
            for f in more {
                let k = curve.partition_point(|(p, _)| p.frequency < f);
                let between = curve[k - 1].1 && curve[k].1;
                curve.insert(k, if between { (self.measure(f)?, true) } else { (estimate(f), false) });
            }
        }
    }
}

/// Where the full measurement ends below the band's `first` frequency: with |L| < 1 there, at the first point down from it
/// with |L| > 1.
fn ends_at(points: &[LoopPoint], first: f64) -> usize {
    let within = points.partition_point(|p| p.frequency < first);
    let above = |k: usize| place(&points[k]).0 >= 0.0;
    if above(within) { within } else { (0..within).rev().find(|&k| above(k)).unwrap_or(0) }
}

/// The next point to measure, if one is left: an end of a gain crossover or of a segment a margin is read in, the sensitivity's peak, or a point
/// that would set a margin if it were wrong by the room given.
///
/// Below the band's `first` frequency the sweep says little: there the end (`ends_at`) and the point above it are measured
/// whichever margin the crossover between them has.
fn wanted(points: &[LoopPoint], curve: &Curve, first: f64, (room_db, room_deg): (f64, f64)) -> Option<usize> {
    let left = |k: &usize| !curve[*k].1;
    let end = ends_at(points, first);
    if points[end].frequency < first
        && let Some(k) = [end, end + 1].into_iter().find(left)
    {
        return Some(k);
    }
    let above = |k: usize| place(&points[k]).0 >= 0.0;
    if let Some(k) = (end + 1..points.len()).filter(|&k| above(k - 1) != above(k)).flat_map(|k| [k - 1, k]).find(left) {
        return Some(k);
    }
    let (m, read) = read_margins(points);
    if let Some(k) = read.into_iter().flat_map(|i| [i.saturating_sub(1), i]).find(left) {
        return Some(k);
    }
    let peak = |measured: bool| {
        (0..curve.len())
            .filter(|&k| curve[k].1 == measured)
            .max_by(|&a, &b| points[a].sensitivity.total_cmp(&points[b].sensitivity))
    };
    if let Some(k) = peak(false)
        && peak(true).is_none_or(|top| points[k].sensitivity > 1.05 * points[top].sensitivity)
    {
        return Some(k);
    }
    let (phase, gain) = (m.phase_margin_deg.abs(), m.gain_margin_db.min(40.0));
    (0..curve.len()).filter(left).find(|&k| {
        let (db, deg) = place(&points[k]);
        let crossover = db.abs() <= room_db && !(deg > phase + room_deg);
        let crossing = deg <= room_deg && db <= room_db && -db <= gain + room_db;
        crossover || crossing
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Points at 10 Hz, 20 Hz and so on: |L| in dB and the angle from -1 in degrees.
    fn response(points: &[(f64, f64)]) -> Vec<LoopPoint> {
        let point = |(k, &(db, deg)): (usize, &(f64, f64))| {
            let (gain, angle) = (10f64.powf(db / 20.0), (deg - 180.0).to_radians());
            let (re, im) = (gain * angle.cos(), gain * angle.sin());
            LoopPoint { frequency: 10.0 * (k + 1) as f64, re, im, sensitivity: 1.0, plant: [1.0, 0.0] }
        };
        points.iter().enumerate().map(point).collect()
    }

    /// The full measurement goes down from the band (here from 50 Hz) to the first point with |L| > 1, 30 Hz, whatever the
    /// estimate has below. Both ends of that crossover are measured though its margin of some 95 degrees is not the least
    /// (40 at 60 Hz): the sweep says little there, and the delta on belts' was 4.4 degrees off where they were not.
    #[test]
    fn below_the_band_the_crossover_is_measured_and_nothing_under_it_counts() {
        let points =
            response(&[(-1.0, 80.0), (2.0, 90.0), (2.0, 95.0), (-2.0, 95.0), (-1.5, 60.0), (3.0, 40.0), (-3.0, 40.0)]);
        assert_eq!(ends_at(&points, 50.0), 2);
        let curve = |measured: &[usize]| -> Curve {
            points.iter().enumerate().map(|(k, p)| (*p, k > 3 || measured.contains(&k))).collect()
        };
        assert_eq!(wanted(&points, &curve(&[]), 50.0, (0.0, 0.0)), Some(2));
        assert_eq!(wanted(&points, &curve(&[2]), 50.0, (0.0, 0.0)), Some(3));
    }

    /// A loop that crosses over at 25 Hz with 40 degrees and, by the estimate, at 45 Hz with 90: the second is measured
    /// too, however far from the least margin it seems.
    #[test]
    fn every_crossover_is_measured_whatever_its_phase_by_the_estimate() {
        let points = response(&[(8.0, 60.0), (4.0, 40.0), (-4.0, 40.0), (4.0, 90.0), (-4.0, 90.0), (-30.0, 20.0)]);
        let curve =
            |estimated: usize| -> Curve { points.iter().enumerate().map(|(k, p)| (*p, k != estimated)).collect() };
        for end in [3, 4] {
            assert_eq!(wanted(&points, &curve(end), 10.0, (ROOM_DB, ROOM_DEG)), Some(end));
        }
        assert_eq!(wanted(&points, &curve(5), 10.0, (ROOM_DB, ROOM_DEG)), None);
    }

    /// A resonance that the estimate has just below |L| = 1 sets no margin as estimated, but would set the smallest one
    /// 1 dB higher: it is measured all the same. Without room for the estimate's error the search would end there.
    #[test]
    fn a_point_that_could_set_a_margin_is_measured_though_the_estimate_says_it_does_not() {
        // The resonance is the fourth.
        let points = response(&[
            (10.0, 90.0),
            (3.0, 70.0),
            (-3.0, 60.0),
            (-1.0, 20.0),
            (-12.0, 10.0),
            (-14.0, -10.0),
            (-30.0, -80.0),
        ]);
        let curve: Curve = points.iter().enumerate().map(|(k, p)| (*p, k != 3)).collect();
        let (m, _) = read_margins(&points);
        assert!((60.0..70.0).contains(&m.phase_margin_deg) && (12.0..14.0).contains(&m.gain_margin_db), "{m:?}");
        assert_eq!(wanted(&points, &curve, 10.0, (ROOM_DB, ROOM_DEG)), Some(3));
        assert_eq!(wanted(&points, &curve, 10.0, (0.0, 0.0)), None);
    }
}
