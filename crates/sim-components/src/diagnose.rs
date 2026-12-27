//! Fault diagnosis: which signal shows the faults of a config best, and where to look. The cycle is run twice, with the faults and
//! without them, on the same clock; what differs is the faults'. The signals a drive or a scale can give are ranked by the difference
//! over what the healthy signal does anyway. Where to look is read from what each motor turns against, its torque less its inertia's
//! (a loop that holds the speed hides a fault's force in no other signal), healthy against faulty: a pattern that comes back so many
//! times per revolution, or a stretch of an axis's travel that shows it each time the axis goes through (`pattern`). What goes with the
//! speeds and accelerations alone is a level. Where it is none of these, that is said: a wrong place costs more than none.

use crate::analysis::{check_cancelled, on_all_cores};
use crate::disturb::{Element, Shape};
use crate::pattern;
use crate::report::Block;
use crate::sim::Sim;
use crate::{Command, CommandError};
use sim_core::i18n::Translations;
use sim_core::{Config, ConfigError, MachineEntry, SignalInfo};
use std::f64::consts::TAU;

/// The samples' distance, s: lines up to half its inverse, 2 kHz.
const SAMPLE_S: f64 = 2.5e-4;
/// The longest run of the two passes of the cycle, s.
const LONGEST_S: f64 = 60.0;
/// The runs are compared up to where a motor stands this share of its travel elsewhere than in the healthy run: from there they are two motions.
const PARTED: f64 = 0.02;
/// The fewest samples a pattern is looked for in.
const FEWEST_SAMPLES: usize = 200;
/// A load that differs by less than a digit of a 12-bit reading of the motor's peak torque does not show in its current.
const READING: f64 = 1.0 / 4096.0;
/// The motors whose load differs by this share of the most any does are looked at: the others only feel it through the machine.
const LOUD: f64 = 0.3;
/// A pattern has to have this share of what the speeds and accelerations leave unexplained, more over a travel it comes back on a few times
/// only (this over the number of times), and `OF_WHOLE` of the whole difference: a ripple on a hundredth of a new friction is not what tells it.
const LINE_SHARE: f64 = 0.1;
const LINE_PERIODS: f64 = 3.0;
const OF_WHOLE: f64 = 0.02;
/// It is the machine's own, which any change shifts a little (its cogging, its teeth), where the healthy machine has this share of it at the
/// same order; `OWN_LINE` of it where that is a line of the healthy machine's (`OWN_SHARE` of its variance).
const OWN: f64 = 0.1;
const OWN_LINE: f64 = 0.01;
const OWN_SHARE: f64 = 0.01;
/// A stretch of travel counts where each pass shows it at least so much as the strongest, and where the acceleration keeps within this
/// share of its range: where the motion itself changes, any fault shows.
const ALIKE: f64 = 0.3;
const TURNS: f64 = 0.4;
/// Below this share of the squares of the difference left by the speeds and accelerations it is a level.
const LEVEL: f64 = 0.25;

/// Where to look.
#[derive(Debug, Clone, PartialEq)]
pub enum Place {
    /// A pattern in motor `motor`'s load that comes `order` times per revolution, `hz` at the run's top speed; the amplitude (N m) of the
    /// sine with its power, and the share it is of what the speeds and accelerations do not explain.
    Turning { motor: usize, order: f64, hz: f64, amplitude: f64, share: f64 },
    /// The stretch of axis `axis`'s travel (its unit) that holds `share` of that.
    Along { axis: usize, from: f64, to: f64, share: f64 },
    /// All along: a load that goes with the speed and the acceleration (a friction, a mass).
    Everywhere,
    /// None of these stands out.
    Unclear,
    /// The motors' loads differ by less than their currents can be read.
    TooSmall,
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
    Turning {
        motor: usize,
        order: f64,
        hz: f64,
    },
    /// The same of a fault in the motor's winding or its inverter: the order goes by the pole pairs (`motor_faults::order`).
    Winding {
        motor: usize,
        order: f64,
        hz: f64,
    },
    Along {
        axis: usize,
        at: f64,
    },
}

#[derive(Debug, Clone)]
pub struct Diagnosis {
    /// The signals that show it, the best first; empty where nothing differs.
    pub findings: Vec<Finding>,
    /// Where to look.
    pub place: Place,
    pub expected: Vec<Expected>,
    /// When the drives tripped in the faulty run, s: what is compared ends there.
    pub tripped_s: Option<f64>,
    /// How long was compared, s.
    pub compared_s: f64,
    /// When the faulty machine left the healthy one's motion, s: the place is looked for up to there.
    pub parted_s: Option<f64>,
    /// The ids of the axes and motors the places name by number, and the axes' units.
    pub axes: Vec<&'static str>,
    pub units: Vec<&'static str>,
    pub motors: Vec<&'static str>,
}

struct Run {
    rows: Vec<Vec<f64>>,
    /// Beside each row the axes' own coordinates, then their rates (`Machine::axis_state`): under a head that turns the tool's travel is not the
    /// slide's. From where the tool starts, as a fault's place is given.
    travel: Vec<Vec<f64>>,
    tripped_s: Option<f64>,
}

/// Every signal of the drives and axes from the start over two passes of the cycle, every `SAMPLE_S`.
fn record(entry: &MachineEntry, cfg: &Config) -> Result<(Run, Sim), ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    sim.command(Command::StartCycle).map_err(|e: CommandError| ConfigError::Invalid(e.key.into()))?;
    let every = ((SAMPLE_S / sim.dt).round() as u64).max(1);
    let (mut last, mut passes, mut rows, mut sample) = (sim.control.cycle_passes(), 0, Vec::new(), Vec::new());
    let mut mean: Vec<f64> = Vec::new();
    let axes = sim.machine.axes().len();
    let (mut travel, mut tool) = (Vec::new(), vec![0.0; axes]);
    let own = |sim: &Sim| {
        let mut both = vec![0.0; 2 * axes];
        let (pos, vel) = both.split_at_mut(axes);
        sim.machine.axis_state(&sim.state, pos, vel);
        both
    };
    sim.machine.tool_state(&sim.state, &mut tool, &mut vec![0.0; axes]);
    let ahead: Vec<f64> = own(&sim).iter().zip(&tool).map(|(own, tool)| own - tool).collect();
    while passes < 2 && sim.control.enabled() && sim.control.fault.is_none() && sim.time() < LONGEST_S {
        if sim.step.is_multiple_of(1 << 12) {
            check_cancelled();
        }
        sim.step();
        let now = sim.control.cycle_passes();
        passes += usize::from(now != last);
        last = now;
        // The mean over the interval: a ripple faster than the samples would show as a slow one.
        sim.sample_base(&mut sample);
        mean.resize(sample.len(), 0.0);
        mean.iter_mut().zip(&sample).for_each(|(m, s)| *m += s / every as f64);
        if sim.step.is_multiple_of(every) {
            rows.push(std::mem::take(&mut mean));
            let mut now = own(&sim);
            now.iter_mut().zip(&ahead).for_each(|(x, a)| *x -= a);
            travel.push(now);
        }
    }
    sim.check()?;
    let tripped_s = sim.control.fault.as_ref().map(|f| f.time);
    Ok((Run { rows, travel, tripped_s }, sim))
}

/// `cfg` with no faults: neither its own nor the maintenance slider's.
pub(crate) fn healthy(cfg: &Config) -> Result<Config, ConfigError> {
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

/// The rate of `values`, per s.
fn rate(values: &[f64]) -> Vec<f64> {
    let last = values.len() - 1;
    (0..=last)
        .map(|i| {
            let (a, b) = (i.saturating_sub(1), (i + 1).min(last));
            (values[b] - values[a]) / ((b - a) as f64 * SAMPLE_S)
        })
        .collect()
}

fn most(values: &[f64]) -> f64 {
    values.iter().fold(0.0, |m, v| m.max(v.abs()))
}

/// Where in the motors' loads the faulty run differs (`Place`), over the rows of the healthy one's `travel`; the closures give a signal of a run.
fn place(
    sim: &Sim,
    travel: &[Vec<f64>],
    healthy: &dyn Fn(String) -> Vec<f64>,
    faulty: &dyn Fn(String) -> Vec<f64>,
) -> Place {
    let (axes, motors, n) = (sim.machine.axes(), sim.machine.motors(), travel.len());
    if n < FEWEST_SAMPLES {
        return Place::Unclear;
    }
    let start: Vec<f64> = axes.iter().map(|a| healthy(format!("axis.{}.position", a.id))[0]).collect();
    let inertia = crate::control::rigid_inertias(sim.machine.as_ref(), &start);
    let speeds: Vec<Vec<f64>> = motors.iter().map(|m| healthy(format!("motor.{}.speed", m.id))).collect();
    let mut motion = vec![vec![1.0; n]];
    for w in &speeds {
        let still = 1e-3 * most(w);
        motion.push(w.iter().map(|v| if v.abs() > still { v.signum() } else { 0.0 }).collect());
        motion.push(rate(w));
        motion.push(w.clone());
    }
    let angles: Vec<Vec<f64>> = motors.iter().map(|m| healthy(format!("motor.{}.angle", m.id))).collect();
    let mut moved = vec![std::collections::BTreeSet::new(); axes.len()];
    for at in [0, n / 4, n / 2, 3 * n / 4] {
        let there: Vec<f64> = angles.iter().map(|a| a[at]).collect();
        let moves = crate::disturb::jacobian(sim.machine.as_ref(), &there);
        moved.iter_mut().zip(&moves).for_each(|(by, row)| by.extend(crate::disturb::drives(row)));
    }
    struct Load {
        motor: usize,
        moving: Vec<bool>,
        /// What the faults add, what of it the motion does not explain, and the same of the healthy machine's own load.
        rest: Vec<f64>,
        own: Vec<f64>,
        /// The RMS of what they add over the motor's peak torque, and the share of its squares that is left.
        size: f64,
        left: f64,
    }
    let rms_of = |v: &[f64], moving: &[bool]| rms(v.iter().zip(moving).filter(|(_, m)| **m).map(|(v, _)| *v));
    let loads: Vec<Load> = (0..motors.len())
        .map(|k| {
            let load = |run: &dyn Fn(String) -> Vec<f64>| -> Vec<f64> {
                let turning = rate(&run(format!("motor.{}.speed", motors[k].id)));
                let torque = run(format!("motor.{}.torque", motors[k].id));
                torque.iter().zip(turning).map(|(t, a)| t - inertia[k] * a).collect()
            };
            let (sound, ill) = (load(healthy), load(faulty));
            let added: Vec<f64> = sound.iter().zip(&ill).map(|(a, b)| b - a).collect();
            let top = most(&speeds[k]);
            let moving: Vec<bool> = speeds[k].iter().map(|w| top > 0.0 && w.abs() > pattern::MOVING * top).collect();
            let rest = pattern::unexplained(&added, &motion, &moving);
            let own = pattern::unexplained(&sound, &motion, &moving);
            let (whole, drive) = (rms_of(&added, &moving), sim.control.drive_params_of(k));
            let left = if whole > 0.0 { (rms_of(&rest, &moving) / whole).powi(2) } else { 0.0 };
            Load { motor: k, moving, rest, own, size: whole / drive.torque_of(drive.max_current), left }
        })
        .collect();
    let loudest = loads.iter().max_by(|a, b| a.size.total_cmp(&b.size)).expect("a machine has a motor");
    if !(loudest.size >= READING) {
        return Place::TooSmall;
    }
    // (How much of the difference it tells, over the motor's peak torque.)
    let mut best = (0.0, if loudest.left < LEVEL { Place::Everywhere } else { Place::Unclear });
    for load in loads.iter().filter(|l| l.size >= LOUD * loudest.size) {
        let (k, tells) = (load.motor, |share: f64| share * load.left * load.size);
        let turning = rate(&speeds[k]);
        // (Of the axes this motor moves: what holds another one back loads that one's motor. Axes that move together look alike.)
        let stretches = (0..axes.len()).filter(|&axis| moved[axis].contains(&k)).filter_map(|axis| {
            let of = |i: usize| -> Vec<f64> { travel.iter().map(|t| t[i]).collect() };
            pattern::stretch(&of(axis), &of(axes.len() + axis), &turning, &load.rest).map(|s| (axis, s))
        });
        for (axis, s) in stretches {
            let steady = s.passes >= 2 && s.alike >= ALIKE && !s.at_an_end && s.turns < TURNS;
            if steady && s.share * load.left >= OF_WHOLE && tells(s.share) > best.0 {
                best = (tells(s.share), Place::Along { axis, from: s.from, to: s.to, share: s.share });
            }
        }
        if sim.machine.motor_linear(k) {
            continue;
        }
        let picked =
            |v: &[f64]| -> Vec<f64> { v.iter().zip(&load.moving).filter(|(_, m)| **m).map(|(v, _)| *v).collect() };
        let angle = picked(&angles[k]);
        let rest = picked(&load.rest);
        let Some(p) = pattern::periodic(&angle, &rest, &picked(&load.own)) else { continue };
        let its_own = p.own >= OWN || (p.own >= OWN_LINE && p.own_share >= OWN_SHARE);
        if !its_own
            && p.share >= LINE_SHARE.max(LINE_PERIODS / p.periods)
            && p.share * load.left >= OF_WHOLE
            && tells(p.share) > best.0
        {
            let amplitude = (2.0 * p.share).sqrt() * rms(rest.iter().copied());
            let hz = p.order * most(&speeds[k]) / TAU;
            best = (tells(p.share), Place::Turning { motor: k, order: p.order, hz, amplitude, share: p.share });
        }
    }
    best.1
}

/// The cycle of `cfg` with its faults against the same one without them.
pub fn diagnose(entry: &MachineEntry, cfg: &Config) -> Result<Diagnosis, ConfigError> {
    let sound = healthy(cfg)?;
    if Sim::new(entry, cfg)?.injection.faults.is_empty() {
        return Err(ConfigError::Part("diagnose-none", String::new()));
    }
    // Both on threads of the job, so that a cancel ends both.
    let mut runs = on_all_cores(2, |i| record(entry, [cfg, &sound][i])).into_iter();
    let mut next = || runs.next().expect("two runs");
    let ((faulty, sim), (healthy, _)) = (next()?, next()?);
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
            let share = if high - low > 1e-3 * difference { difference / (high - low) } else { 1.0 };
            let (healthy, faulty) = (rms(a.into_iter()), rms(b.into_iter()));
            let finding = Finding { signal: signals[i].clone(), healthy, faulty, difference, share };
            (difference > 0.0 && difference.is_finite()).then_some((i, finding))
        })
        .collect();
    findings.sort_by(|a, b| b.1.share.total_cmp(&a.1.share));
    findings.truncate(3);

    let top_hz = |k: usize| most(&column(&healthy, at(format!("motor.{}.speed", motors[k].id)))) / TAU;
    // Up to where the faulty machine leaves the healthy one's motion.
    let parted = motors.iter().filter_map(|m| {
        let i = at(format!("motor.{}.angle", m.id));
        let (sound, ill) = (column(&healthy, i), column(&faulty, i));
        let (low, high) = sound.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(*v), h.max(*v)));
        (0..n).find(|&i| high > low && (ill[i] - sound[i]).abs() > PARTED * (high - low))
    });
    let parted = parted.min();
    let together = parted.unwrap_or(n);
    let of = |run: &Run, id: String| -> Vec<f64> {
        let i = at(id);
        run.rows[..together].iter().map(|r| r[i]).collect()
    };
    let place = place(&sim, &healthy.travel[..together], &|id| of(&healthy, id), &|id| of(&faulty, id));
    let expected = sim.injection.elements.iter().filter_map(|(_, element)| match *element {
        Element::Turn { order: 0.0, .. } => None,
        // (A shaft that whirls, and a belt that slips over one place, push by the speed and by the load.)
        Element::Turn { shape: Shape::Whirl, .. } => None,
        Element::Turn { motor, order, .. } => Some(Expected::Turning { motor, order, hz: order * top_hz(motor) }),
        Element::Gate { .. } | Element::Shake { .. } => None,
        // (Along the whole travel, or by the load: no place.)
        Element::Spot { shape: Shape::Reading | Shape::Bow | Shape::Play | Shape::Climb | Shape::Runout, .. } => None,
        // (A hose that pulls is a load all along.)
        Element::Stay { side: 0.0, .. } => None,
        Element::Stay { axis, at, moves, .. } => Some(Expected::Along { axis, at: at + moves }),
        Element::Spot { axis, at, .. } => Some(Expected::Along { axis, at }),
    });
    let windings = sim.injection.faults.iter().filter_map(|f| {
        let motor = motors.iter().position(|m| f.part == format!("motor.{}", m.id))?;
        let order = crate::motor_faults::order(&f.kind, sim.control.drive_params_of(motor))?;
        Some(Expected::Winding { motor, order, hz: order * top_hz(motor) })
    });
    Ok(Diagnosis {
        findings: findings.into_iter().map(|(_, f)| f).collect(),
        place,
        expected: expected.chain(windings).collect(),
        tripped_s: faulty.tripped_s,
        compared_s: n as f64 * SAMPLE_S,
        parted_s: parted.map(|i| i as f64 * SAMPLE_S),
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
        if let Some(t) = self.parted_s {
            out.push(tr.tr_arg("diagnose-parted", &format!("{t:.4} s")));
        }
        out.push(match &self.place {
            Place::Turning { motor, order, hz, amplitude, share } => tr.tr_arg(
                "diagnose-turning",
                &format!(
                    "{order:.2} × {} ({hz:.1} Hz), {amplitude:.3e} N m, {:.0} %",
                    self.motors[*motor],
                    100.0 * share
                ),
            ),
            Place::Along { axis, from, to, share } => tr.tr_arg(
                "diagnose-along",
                &format!("{} {from:.4} … {to:.4} {} ({:.0} %)", self.axes[*axis], self.units[*axis], 100.0 * share),
            ),
            Place::Everywhere => tr.tr("diagnose-everywhere").to_string(),
            Place::Unclear => tr.tr("diagnose-unclear").to_string(),
            Place::TooSmall => tr.tr("diagnose-too-small").to_string(),
        });
        for expected in &self.expected {
            out.push(match expected {
                Expected::Winding { motor, order, hz } => {
                    let line = format!("{order:.3} × {} ({hz:.1} Hz)", self.motors[*motor]);
                    tr.tr_arg("diagnose-expected-winding", &line)
                }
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

    /// The diagnosis as a part of a report (`report::study`): the signals as a table, then its `lines`.
    pub fn blocks(&self, tr: &Translations) -> Vec<Block> {
        let titles =
            ["diagnose-signal", "diagnose-healthy", "diagnose-faulty", "diagnose-difference", "diagnose-share"];
        let rows = self.findings.iter().map(|f| {
            let value = |v: f64| format!("{} {}", crate::finding::shown(v), f.signal.unit);
            let share = format!("{:.1} %", 100.0 * f.share);
            (vec![f.signal.id.clone(), value(f.healthy), value(f.faulty), value(f.difference), share], false)
        });
        let table = Block::Table(titles.map(|key| tr.tr(key).to_string()).to_vec(), rows.collect());
        std::iter::once(table).chain(self.lines(tr).into_iter().map(Block::Text)).collect()
    }
}
