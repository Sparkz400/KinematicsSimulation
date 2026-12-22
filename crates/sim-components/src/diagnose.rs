//! Fault diagnosis: which signal shows the faults of a config best, and where in it to look. The cycle is run twice, with the faults and
//! without them, on the same clock; what differs is the faults'. The signals a drive or a scale can give are ranked by the difference
//! over what the healthy signal does anyway, and the best one's difference is looked through for a place: a line in its spectrum over a
//! motor's angle (so many times per revolution, a frequency at the run's top speed), or a stretch of an axis's travel. Where it is
//! neither, that is said. Every figure it rests on is in the result.

use crate::analysis::check_cancelled;
use crate::disturb::Element;
use crate::sim::Sim;
use crate::{Command, CommandError};
use sim_core::i18n::Translations;
use sim_core::{Config, ConfigError, MachineEntry, SignalInfo};
use std::f64::consts::TAU;

/// The samples' distance, s: lines up to half its inverse, 2 kHz.
const SAMPLE_S: f64 = 2.5e-4;
/// The longest run of the two passes of the cycle, s.
const LONGEST_S: f64 = 60.0;
/// The most samples and the most orders a spectrum is worked out over (its cost is their product).
const MOST_SAMPLES: usize = 12_000;
const MOST_ORDERS: usize = 4_000;
/// The highest order looked for, per revolution of the motor.
const HIGHEST_ORDER: f64 = 40.0;
/// A line that has this share of the difference's variance is said to be one.
const LINE_SHARE: f64 = 0.15;
/// And it has to have this share of the whole difference, its level included: a ripple on a hundredth of a new friction is not what tells it.
const LINE_OF_WHOLE: f64 = 0.02;
/// The stretches the travel is cut into, the share of the difference one place has to hold, and how much of the travel it may be.
const BINS: usize = 50;
const PLACE_SHARE: f64 = 0.8;
const PLACE_WIDTH: f64 = 0.25;

/// Where to look in a signal.
#[derive(Debug, Clone, PartialEq)]
pub enum Place {
    /// A line `order` times per revolution of motor `motor`, `hz` at the run's top speed, its height in the signal's unit, and the share
    /// of the difference's variance it is.
    Turning { motor: usize, order: f64, hz: f64, amplitude: f64, share: f64 },
    /// The stretch of axis `axis`'s travel (its unit) that holds `share` of the difference.
    Along { axis: usize, from: f64, to: f64, share: f64 },
    /// All along, at no frequency that stands out.
    Everywhere,
}

/// One signal, healthy against faulty: the RMS of each and of their difference (in its unit), and the difference over the healthy signal's
/// range (its highest less its lowest).
#[derive(Debug, Clone)]
pub struct Finding {
    pub signal: SignalInfo,
    pub healthy: f64,
    pub faulty: f64,
    pub difference: f64,
    pub share: f64,
}

/// What a fault of the config is known to do (`disturb`): so often per revolution, or at a place.
#[derive(Debug, Clone, PartialEq)]
pub enum Expected {
    Turning { motor: usize, order: f64, hz: f64 },
    Along { axis: usize, at: f64 },
}

#[derive(Debug, Clone)]
pub struct Diagnosis {
    /// The signals that show it, the best first; empty where nothing differs.
    pub findings: Vec<Finding>,
    /// Where to look in the best one.
    pub place: Place,
    pub expected: Vec<Expected>,
    /// When the drives tripped in the faulty run, s: what is compared ends there.
    pub tripped_s: Option<f64>,
    /// How long was compared, s.
    pub compared_s: f64,
    axes: Vec<&'static str>,
    units: Vec<&'static str>,
    motors: Vec<&'static str>,
}

struct Run {
    rows: Vec<Vec<f64>>,
    tripped_s: Option<f64>,
}

/// Every signal of the drives and axes from the start over two passes of the cycle, every `SAMPLE_S`.
fn record(entry: &MachineEntry, cfg: &Config) -> Result<(Run, Sim), ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    sim.command(Command::StartCycle).map_err(|e: CommandError| ConfigError::Invalid(e.key.into()))?;
    let every = ((SAMPLE_S / sim.dt).round() as u64).max(1);
    let (mut last, mut passes, mut rows, mut sample) = (sim.control.cycle_passes(), 0, Vec::new(), Vec::new());
    while passes < 2 && sim.control.enabled() && sim.control.fault.is_none() && sim.time() < LONGEST_S {
        if sim.step.is_multiple_of(1 << 12) {
            check_cancelled();
        }
        sim.step();
        let now = sim.control.cycle_passes();
        passes += usize::from(now != last);
        last = now;
        if sim.step.is_multiple_of(every) {
            sim.sample_base(&mut sample);
            rows.push(sample.clone());
        }
    }
    let tripped_s = sim.control.fault.as_ref().map(|f| f.time);
    Ok((Run { rows, tripped_s }, sim))
}

/// `cfg` with no faults: neither its own nor the maintenance slider's.
fn healthy(cfg: &Config) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    if out.get("fault").is_ok() {
        out.set("fault", toml::Value::Array(Vec::new()))?;
    }
    for key in ["maintenance.level", "maintenance.hours"] {
        if out.get(key).is_ok() {
            out.set(key, 0.0.into())?;
        }
    }
    Ok(out)
}

fn rms(values: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = values.fold((0.0, 0usize), |(s, n), v| (s + v * v, n + 1));
    if n > 0 { (sum / n as f64).sqrt() } else { 0.0 }
}

/// The strongest line of `values` over the angle they were taken at: its order, height and share of the variance. `None` over fewer than
/// two revolutions. Each sample counts by the angle turned since the one before, so that a dwell says nothing. A ripple that turns round with the
/// motion (a drag's) has its sign taken with the speed's: the stronger of the two readings.
pub fn strongest_order(angle: &[f64], values: &[f64]) -> Option<(f64, f64, f64)> {
    let n = angle.len().min(values.len());
    let from = n.saturating_sub(MOST_SAMPLES).max(1);
    let steps: Vec<f64> = (from..n).map(|i| angle[i] - angle[i - 1]).collect();
    let turned: f64 = steps.iter().map(|d| d.abs()).sum();
    let revolutions = turned / TAU;
    if revolutions < 2.0 {
        return None;
    }
    // (Beyond this order two samples a period are not there at the top speed.)
    let fastest = steps.iter().fold(0.0f64, |m, d| m.max(d.abs()));
    let highest = HIGHEST_ORDER.min(0.8 * std::f64::consts::PI / fastest);
    // A line comes back at least two and a half times within one motion: what is slower is the motion itself.
    let (mut one_way, mut longest) = (0.0f64, 0.0f64);
    for d in &steps {
        one_way = if one_way * d < 0.0 { *d } else { one_way + d };
        longest = longest.max(one_way.abs());
    }
    let lowest = 2.5 * TAU / longest;
    if lowest >= highest {
        return None;
    }
    let pitch = (0.25 / revolutions).max((highest - lowest) / MOST_ORDERS as f64);
    let count = ((highest - lowest) / pitch) as usize;
    let mut best: Option<(f64, f64, f64)> = None;
    for signed in [false, true] {
        let read = |i: usize| values[from + i] * if signed { steps[i].signum() } else { 1.0 };
        let mean = steps.iter().enumerate().map(|(i, d)| d.abs() * read(i)).sum::<f64>() / turned;
        let variance = steps.iter().enumerate().map(|(i, d)| d.abs() * (read(i) - mean).powi(2)).sum::<f64>() / turned;
        if !(variance > 0.0) {
            continue;
        }
        let samples: Vec<(f64, f64)> =
            steps.iter().enumerate().map(|(i, d)| (angle[from + i], d.abs() * (read(i) - mean))).collect();
        // A line is a peak: the highest of a spectrum that only falls from the lowest order on is the motion's own.
        let (mut before, mut last) = (f64::INFINITY, None::<(f64, f64, f64)>);
        for order in (0..=count).map(|k| lowest + pitch * k as f64) {
            let (c, s) = samples.iter().fold((0.0, 0.0), |(c, s), (a, v)| {
                let (sin, cos) = (order * a).sin_cos();
                (c + v * cos, s + v * sin)
            });
            let height = 2.0 * f64::hypot(c, s) / turned;
            let share = 0.5 * height * height / variance;
            if let Some(peak) = last
                && peak.2 >= before
                && peak.2 > share
                && best.is_none_or(|b| peak.2 > b.2)
            {
                best = Some(peak);
            }
            before = last.map_or(f64::INFINITY, |l| l.2);
            last = Some((order, height, share));
        }
    }
    best
}

/// The narrowest stretch of the travel `x` that holds `PLACE_SHARE` of the squares of `values`, per place and not per time, while the axis
/// moves (`speed`): from, to and its share. `None` where it is wider than `PLACE_WIDTH` of the travel.
fn narrowest(x: &[f64], speed: &[f64], values: &[f64]) -> Option<(f64, f64, f64)> {
    let (low, high) = x.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
    let top = speed.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    if !(high - low > 0.0 && top > 0.0) {
        return None;
    }
    let mut bins = vec![(0.0, 0usize); BINS];
    for ((x, _), d) in x.iter().zip(speed).zip(values).filter(|((_, v), _)| v.abs() > 0.02 * top) {
        let bin = &mut bins[(((x - low) / (high - low) * BINS as f64) as usize).min(BINS - 1)];
        *bin = (bin.0 + d * d, bin.1 + 1);
    }
    let mean: Vec<f64> = bins.iter().map(|(sum, n)| if *n > 0 { sum / *n as f64 } else { 0.0 }).collect();
    let whole: f64 = mean.iter().sum();
    if !(whole > 0.0) {
        return None;
    }
    let most = (PLACE_WIDTH * BINS as f64) as usize;
    (1..=most).find_map(|width| {
        let held = |a: usize| mean[a..a + width].iter().sum::<f64>() / whole;
        let a = (0..=BINS - width).max_by(|a, b| held(*a).total_cmp(&held(*b)))?;
        let at = |i: usize| low + (high - low) * i as f64 / BINS as f64;
        (held(a) >= PLACE_SHARE).then(|| (at(a), at(a + width), held(a)))
    })
}

/// The cycle of `cfg` with its faults against the same one without them.
pub fn diagnose(entry: &MachineEntry, cfg: &Config) -> Result<Diagnosis, ConfigError> {
    let sound = healthy(cfg)?;
    if Sim::new(entry, cfg)?.injection.faults.is_empty() {
        return Err(ConfigError::Part("diagnose-none", String::new()));
    }
    let (faulty, healthy) = if std::thread::available_parallelism().is_err() {
        (record(entry, cfg), record(entry, &sound))
    } else {
        std::thread::scope(|scope| {
            let other = scope.spawn(|| record(entry, &sound));
            let faulty = record(entry, cfg);
            (faulty, other.join().expect("a run of the cycle panicked"))
        })
    };
    let ((faulty, sim), (healthy, _)) = (faulty?, healthy?);
    let signals = sim.signal_infos();
    let n = faulty.rows.len().min(healthy.rows.len());
    let column = |run: &Run, i: usize| -> Vec<f64> { run.rows[..n].iter().map(|r| r[i]).collect() };
    let at = |id: String| signals.iter().position(|s| s.id == id).expect("a base signal");
    let (axes, motors) = (sim.machine.axes(), sim.machine.motors());

    let mut wanted: Vec<usize> = Vec::new();
    for m in motors {
        wanted.extend(["torque", "current", "speed", "following_error"].map(|q| at(format!("motor.{}.{q}", m.id))));
    }
    for a in axes {
        wanted.push(at(format!("axis.{}.position", a.id)));
    }
    let mut findings: Vec<(usize, Finding)> = wanted
        .into_iter()
        .filter_map(|i| {
            let (a, b) = (column(&healthy, i), column(&faulty, i));
            let difference = rms(a.iter().zip(&b).map(|(a, b)| b - a));
            let (low, high) = a.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
            // A signal that stands still in the healthy run and moves in the faulty one shows it wholly.
            let share = if high - low > 0.0 { difference / (high - low) } else { 1.0 };
            let (healthy, faulty) = (rms(a.into_iter()), rms(b.into_iter()));
            let finding = Finding { signal: signals[i].clone(), healthy, faulty, difference, share };
            (difference > 0.0 && difference.is_finite()).then_some((i, finding))
        })
        .collect();
    findings.sort_by(|a, b| b.1.share.total_cmp(&a.1.share));
    findings.truncate(3);

    let angle = |k: usize| column(&healthy, at(format!("motor.{}.angle", motors[k].id)));
    let top_hz = |k: usize| {
        let speed = column(&healthy, at(format!("motor.{}.speed", motors[k].id)));
        speed.iter().fold(0.0f64, |m, v| m.max(v.abs())) / TAU
    };
    let mut place = Place::Everywhere;
    if let Some((i, finding)) = findings.first() {
        let differs: Vec<f64> = column(&healthy, *i).iter().zip(column(&faulty, *i)).map(|(a, b)| b - a).collect();
        let along = (0..axes.len()).filter_map(|axis| {
            let of = |q: &str| column(&healthy, at(format!("axis.{}.{q}", axes[axis].id)));
            let (from, to, share) = narrowest(&of("position"), &of("velocity"), &differs)?;
            Some((axis, from, to, share))
        });
        let narrow = |p: &(usize, f64, f64, f64)| (p.2 - p.1) / (axes[p.0].max - axes[p.0].min);
        // A stretch at an end of the motion is where every reversal shows: a line goes before it.
        let mut at_an_end = false;
        if let Some((axis, from, to, share)) = along.min_by(|a, b| narrow(a).total_cmp(&narrow(b))) {
            let x = column(&healthy, at(format!("axis.{}.position", axes[axis].id)));
            let (low, high) = x.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
            let bin = (high - low) / BINS as f64;
            at_an_end = from < low + 1.5 * bin || to > high - 1.5 * bin;
            place = Place::Along { axis, from, to, share };
        }
        if place == Place::Everywhere || at_an_end {
            // The motor whose signal it is, else any.
            let own = motors.iter().position(|m| finding.signal.id.starts_with(&format!("motor.{}.", m.id)));
            let turning = (0..motors.len()).filter(|&k| own.is_none_or(|o| o == k) && !sim.machine.motor_linear(k));
            let lines = turning.filter_map(|k| strongest_order(&angle(k), &differs).map(|l| (k, l)));
            if let Some((motor, (order, amplitude, share))) = lines.max_by(|a, b| a.1.2.total_cmp(&b.1.2))
                && share >= LINE_SHARE
                && 0.5 * amplitude * amplitude >= LINE_OF_WHOLE * finding.difference * finding.difference
            {
                place = Place::Turning { motor, order, hz: order * top_hz(motor), amplitude, share };
            }
        }
    }
    let expected = sim.injection.elements.iter().filter_map(|(_, element)| match *element {
        Element::Turn { order: 0.0, .. } => None,
        Element::Turn { motor, order, .. } => Some(Expected::Turning { motor, order, hz: order * top_hz(motor) }),
        Element::Spot { axis, at, .. } => Some(Expected::Along { axis, at }),
    });
    Ok(Diagnosis {
        findings: findings.into_iter().map(|(_, f)| f).collect(),
        place,
        expected: expected.collect(),
        tripped_s: faulty.tripped_s,
        compared_s: n as f64 * SAMPLE_S,
        axes: axes.iter().map(|a| a.id).collect(),
        units: axes.iter().map(|a| a.unit).collect(),
        motors: motors.iter().map(|m| m.id).collect(),
    })
}

impl Diagnosis {
    /// The diagnosis in words, a line each: the best signal with its figures, where to look in it, what the fault's own geometry says,
    /// the next signals, and a trip.
    pub fn lines(&self, tr: &Translations) -> Vec<String> {
        let figures = |f: &Finding| {
            let unit = &f.signal.unit;
            let values = [
                (tr.tr("diagnose-healthy"), f.healthy),
                (tr.tr("diagnose-faulty"), f.faulty),
                (tr.tr("diagnose-difference"), f.difference),
            ];
            let values: Vec<String> = values.iter().map(|(name, v)| format!("{name} {v:.4e} {unit}")).collect();
            format!("{} (RMS: {}; {:.1} %)", f.signal.id, values.join(", "), 100.0 * f.share)
        };
        let mut out = Vec::new();
        if let Some(t) = self.tripped_s {
            out.push(tr.tr_arg("diagnose-tripped", &format!("{t:.4} s")));
        }
        let Some(best) = self.findings.first() else {
            out.push(tr.tr_arg("diagnose-nothing", &format!("{:.3} s", self.compared_s)));
            return out;
        };
        out.push(tr.tr_arg("diagnose-best", &figures(best)));
        out.push(match &self.place {
            Place::Turning { motor, order, hz, amplitude, share } => tr.tr_arg(
                "diagnose-turning",
                &format!(
                    "{order:.2} × {} ({hz:.1} Hz), {amplitude:.3e} {}, {:.0} %",
                    self.motors[*motor],
                    best.signal.unit,
                    100.0 * share
                ),
            ),
            Place::Along { axis, from, to, share } => tr.tr_arg(
                "diagnose-along",
                &format!("{} {from:.4} … {to:.4} {} ({:.0} %)", self.axes[*axis], self.units[*axis], 100.0 * share),
            ),
            Place::Everywhere => tr.tr("diagnose-everywhere").to_string(),
        });
        for expected in &self.expected {
            out.push(match expected {
                Expected::Turning { motor, order, hz } => {
                    let line = format!("{order:.3} × {} ({hz:.1} Hz)", self.motors[*motor]);
                    tr.tr_arg("diagnose-expected-turning", &line)
                }
                Expected::Along { axis, at } => {
                    let line = format!("{} {at:.4} {}", self.axes[*axis], self.units[*axis]);
                    tr.tr_arg("diagnose-expected-along", &line)
                }
            });
        }
        out.extend(self.findings[1..].iter().map(|f| tr.tr_arg("diagnose-next", &figures(f))));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A shaft that speeds up and slows down again over 12 revolutions, with 0.3 sin(3.585 theta) on a signal that also grows with the
    /// speed: the line is found at 3.585, 0.3 high.
    #[test]
    fn a_line_over_the_angle_is_found_whatever_the_speed_does() {
        let n = 4000;
        let angle: Vec<f64> =
            (0..n).map(|i| 6.0 * TAU * (1.0 - (std::f64::consts::PI * i as f64 / n as f64).cos())).collect();
        let values: Vec<f64> = angle.iter().map(|a| 0.3 * (3.585 * a).sin()).collect();
        let (order, height, share) = strongest_order(&angle, &values).unwrap();
        assert!(
            (order - 3.585).abs() < 0.02 && (height - 0.3).abs() < 0.01 && share > 0.95,
            "{order} {height} {share}"
        );
        // A drag's ripple turns round with the motion: the same shaft there and back.
        let back: Vec<f64> = angle.iter().chain(angle.iter().rev()).copied().collect();
        let drag: Vec<f64> =
            back.iter().enumerate().map(|(i, a)| (1.0 + (2.0 * a).cos()) * if i < n { -0.1 } else { 0.1 }).collect();
        let (order, height, _) = strongest_order(&back, &drag).unwrap();
        assert!((order - 2.0).abs() < 0.02 && (height - 0.1).abs() < 0.01, "{order} {height}");
    }
}
