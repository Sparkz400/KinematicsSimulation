//! The runs whose loads are taken: a pass of the cycle, from the temperatures it settles at, a trajectory, and two
//! configs beside each other.

use super::*;
use crate::control::{Command, CommandError};
use crate::sim::Sim;
use sim_core::{Config, ConfigError, MachineEntry, SignalInfo};

/// How far the rises a warm pass starts at may lie from those it settles at for the warm start to count as converged,
/// K: a tenth of a kelvin moves a winding's resistance by 0.04 % and a guide's viscosity by 0.5 %.
pub const WARM_START_TOLERANCE_K: f64 = 0.1;

/// The warm passes of a warm start (`analyse_cycle_with`) after which it asks why it has not converged: passes that repeat
/// every few (`period_of`) go on as spans of such a period, others end where they balance (`balance`).
pub const WARM_START_PASSES: usize = 4;
/// The most warm passes, or spans of a period, before the last is measured, converged or not.
pub const WARM_START_PASSES_MOST: usize = 12;
/// Spans that started so near each other show one place of the settled rises' course (`balance`), K.
const WARM_START_NEAR_K: f64 = 1.0;

/// The most passes a cycle's period may span for the warm start to find it (`period_of`).
pub const WARM_START_PERIOD_MOST: usize = 3;

/// A cycle analysis started warm (effects.thermal_warm_start): the measured pass ran with the windings (with
/// effects.winding_heating) and the heated parts (with effects.thermal_feedback) at the rises the pass before settled
/// at, by `passes` passes of cold → settled → warm → settled; `change` is the most a rise the measured pass started at
/// lies from the one it settles at, K (infinite where a rise does not settle, or the run stopped). `period`: the passes
/// the measured span covers, more than one where the cycle repeats only every so many passes (a pick that alternates
/// between two places loads the motors differently pass by pass): the rises then settle over the period, not per pass.
/// Where no pass settles where it starts, nor over a period (the settled rise jumps, or the cycle does not repeat),
/// `change` is what the start lacks to where the passes balance (`balance`).
/// `repeat`: there, how far apart (K) the rises settle of two passes started at the same rises, the measured one and one
/// more run after it (`None` where not measured). Beyond the tolerance the cycle's motion does not repeat itself: what
/// one pass leaves moving (a load still swinging) carries into the next and loads the motors differently, which no
/// start temperature can settle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WarmStart {
    pub passes: usize,
    pub change: f64,
    pub period: usize,
    pub repeat: Option<f64>,
}

impl WarmStart {
    pub fn converged(&self) -> bool {
        self.change <= WARM_START_TOLERANCE_K
    }
}

/// The rises that act back on the run: per winding with effects.winding_heating (its resistance), per heated part
/// with effects.thermal_feedback (friction and losses), and per shaft attachment its nodes' (stiffness and resistance).
fn fed_back_rises(sim: &Sim) -> Vec<f64> {
    let windings = if sim.control.drive_params().heating { &sim.control.drives[..] } else { &[] };
    let parts = if sim.thermal_feedback { &sim.heated[..] } else { &[] };
    let own = windings.iter().map(|d| d.temperature_rise).chain(parts.iter().map(|h| h.rise));
    own.chain(sim.coupling.rises()).collect()
}

/// The same rises where the cycle of `load`, which has ended now, settles them (`MotorLoad::winding_rise`,
/// `CycleLoad::part_rises`, `Network::settled`); it began at `started_at`.
fn settled_rises(sim: &Sim, load: &CycleLoad, started_at: &[f64]) -> Vec<f64> {
    let windings = if sim.control.drive_params().heating { &load.motors[..] } else { &[] };
    let parts = if sim.thermal_feedback { &load.part_rises[..] } else { &[] };
    let own = windings.iter().map(|m| m.winding_rise).chain(parts.iter().map(|(_, rise)| *rise));
    let attached = &started_at[windings.len() + parts.len()..];
    own.chain(sim.coupling.settled(attached, load.duration)).collect()
}

/// The housing's rise where the winding stands at `rise` and the iron loss is that of `settled`'s cycle: `settled`'s housing
/// rise moved by (1 - s) times the winding's difference to `settled`'s winding rise (s the winding's share): the housing
/// settles at (1 - s) * rise + s * (1 - s) * h (h the iron heating), the second term the same for both.
fn housing_at(settled: &MotorLoad, share: f64, rise: f64) -> f64 {
    settled.housing_rise + (1.0 - share) * (rise - settled.winding_rise)
}

/// Puts the windings and parts at `rises` (in the order of `fed_back_rises`). With effects.motor_thermal_nodes the
/// housing goes where the winding rise settles it for the iron loss of `load` (the settled span): `load`'s housing
/// rise moved by (1 - s) times the winding's difference to `load`'s winding rise (s the winding's share). 0 without.
fn set_rises(sim: &mut Sim, rises: &[f64], load: &CycleLoad) {
    let mut rises = rises.iter();
    if sim.control.drive_params().heating {
        let shares: Vec<f64> = (0..sim.control.drives.len())
            .map(|k| sim.control.drive_params_of(k).thermal_nodes.map_or(1.0, |n| n.winding_share))
            .collect();
        for (((drive, rise), share), settled) in
            sim.control.drives.iter_mut().zip(&mut rises).zip(shares).zip(&load.motors)
        {
            drive.temperature_rise = *rise;
            drive.housing_rise = housing_at(settled, share, *rise);
        }
    }
    if sim.thermal_feedback {
        for (part, rise) in sim.heated.iter_mut().zip(&mut rises) {
            part.rise = *rise;
        }
    }
    sim.warm_attachments(rises.as_slice());
    sim.feed_temperatures_back();
}

/// The warm start's next move after a measured span (one period of `period` passes) that began at `started_at` and
/// settles where `load` says: `None` to measure another span from the next rises (already set), or the result.
/// `before` is the start and settled rises of the spans so far; `history` the settled rises of every
/// span so far of one pass, from which, where the passes do not converge, `period_of` finds a period of a few passes:
/// the spans then cover it, from the mean of its passes' settled rises, up to `WARM_START_PASSES_MOST` of them.
///
/// The next start: s(r), the rise a pass settles at for the rise it starts at, falls with r where the warmth thins a
/// lubricant (a warmer guide loses less), so plain substitution r = s oscillates and converges slowly (about -0.4 on the
/// EXCT-30's guide: still 0.3 K off after four passes); `next_start` steps to the fixed point the spans' slopes show, and
/// where the spans near by lie on both sides of it, `balance` takes the place between them.
///
/// Where no span settles where it started, nor over a period, the settled rise jumps at that start, or the cycle does not
/// repeat and settles another rise pass by pass. The machine then stays where the passes balance (`balance`): the warm
/// start goes on until a span starts there, up to `WARM_START_PASSES_MOST` passes, and the change is what is left
/// there. Where `repeat` is given (a cycle that runs on from pass to pass) one more span is measured from the same
/// rises (`repeat` holds the last one's settled rises and result meanwhile): the result is the last one's, with
/// `WarmStart::repeat` how far apart the two settle, the temperatures alike, what differs being the motion. The caller
/// keeps the last span's load as the measured one.
#[allow(clippy::too_many_arguments)]
fn warm_pass(
    sim: &mut Sim,
    started_at: &[f64],
    load: &CycleLoad,
    passes: usize,
    before: &mut Vec<(Vec<f64>, Vec<f64>)>,
    period: &mut usize,
    history: &mut Vec<Vec<f64>>,
    mut repeat: Option<&mut Option<(Vec<f64>, WarmStart, Option<f64>)>>,
) -> Option<WarmStart> {
    let settled = settled_rises(sim, load, started_at);
    if let Some((first, done, between)) = repeat.as_mut().and_then(|r| r.take()) {
        // This span started where the one before did: how far apart the two settle.
        let apart = furthest(&settled, &first);
        return Some(WarmStart { repeat: Some(apart), change: between.unwrap_or(done.change), ..done });
    }
    let change = settled
        .iter()
        .zip(started_at)
        .map(|(s, r)| if s.is_finite() { (s - r).abs() } else { f64::INFINITY })
        .fold(0.0, f64::max);
    let done = WarmStart { passes, change, period: *period, repeat: None };
    // A rise that does not settle (a winding loaded beyond what its copper can shed) cannot be started at.
    if done.converged() || change.is_infinite() {
        return Some(done);
    }
    if *period == 1 {
        history.push(settled.clone());
    }
    // Whether this span started where the spans on either side of a jump balance: they, with it or without.
    let off = |spans: &[_]| balance(spans).map(|(at, off)| off + furthest(&at, started_at));
    let others = off(before);
    before.push((started_at.to_vec(), settled.clone()));
    let between = others.into_iter().chain(off(before)).reduce(f64::min).filter(|c| *c <= WARM_START_TOLERANCE_K);
    if passes == WARM_START_PASSES
        && *period == 1
        && let Some(p) = period_of(history)
    {
        // The next span covers the period, from the mean of its passes' settled rises.
        let last = &history[history.len() - p..];
        let mean = (0..settled.len()).map(|i| last.iter().map(|s| s[i]).sum::<f64>() / p as f64);
        set_rises(sim, &mean.collect::<Vec<_>>(), load);
        *period = p;
        before.clear();
        return None;
    }
    if passes >= WARM_START_PASSES_MOST || passes >= WARM_START_PASSES && between.is_some() {
        let Some(r) = repeat else {
            return Some(WarmStart { change: between.unwrap_or(change), ..done });
        };
        // One more span from the same rises tells whether the passes repeat at all.
        *r = Some((settled, done, between));
        set_rises(sim, started_at, load);
        return None;
    }
    let next = balance(before).map_or_else(|| next_start(before), |(at, _)| at);
    set_rises(sim, &next, load);
    None
}

/// The most two lists of rises lie apart, K.
fn furthest(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max)
}

/// The rises at which the spans' warming and cooling balance: r = sum l_k r_k with sum l_k (s_k - r_k) = 0 (l_k >= 0, sum 1)
/// over the spans that started within `WARM_START_NEAR_K` of the last, and what is left of that sum, K. `None` where
/// it is more than the tolerance, or fewer than two spans are so near.
///
/// The settled rise can jump: a loop near its limit rings a little longer or shorter for a start 0.05 K higher, and the
/// windings settle 0.7 K apart. Then no rise settles at itself, and no step finds one. The machine, whose rises move
/// by a thousandth of the difference in a pass, stays at the jump, some passes on this side of it and some on the other,
/// l_k of each: there its mean loss holds the rise. Where s does not jump, r is the fixed point of the line through the spans.
fn balance(spans: &[(Vec<f64>, Vec<f64>)]) -> Option<(Vec<f64>, f64)> {
    let (last, _) = spans.last()?;
    let near: Vec<_> = spans.iter().filter(|(r, _)| furthest(r, last) <= WARM_START_NEAR_K).collect();
    if near.len() < 2 {
        return None;
    }
    let gaps: Vec<Vec<f64>> = near.iter().map(|(r, s)| s.iter().zip(r).map(|(s, r)| s - r).collect()).collect();
    // The shortest of the gaps' means: shares moved between two spans at a time, each move the best for that pair.
    let mut share = vec![1.0 / near.len() as f64; near.len()];
    let mean = |of: &dyn Fn(usize) -> f64, share: &[f64]| share.iter().enumerate().map(|(k, l)| l * of(k)).sum::<f64>();
    let mut left: Vec<f64> = (0..last.len()).map(|i| mean(&|k| gaps[k][i], &share)).collect();
    for _ in 0..200 {
        for (a, b) in (0..near.len()).flat_map(|a| (0..a).map(move |b| (a, b))) {
            let way: Vec<f64> = gaps[a].iter().zip(&gaps[b]).map(|(a, b)| a - b).collect();
            let length: f64 = way.iter().map(|x| x * x).sum();
            if length > 1e-18 {
                let by = -left.iter().zip(&way).map(|(l, w)| l * w).sum::<f64>() / length;
                let by = by.clamp(-share[a], share[b]);
                (share[a], share[b]) = (share[a] + by, share[b] - by);
                left.iter_mut().zip(&way).for_each(|(l, w)| *l += by * w);
            }
        }
    }
    let off = left.iter().fold(0.0, |m: f64, l| m.max(l.abs()));
    let at = (0..last.len()).map(|i| mean(&|k| near[k].0[i], &share)).collect();
    (off <= WARM_START_TOLERANCE_K).then_some((at, off))
}

/// The rises the next span starts at: the fixed point of s(r) as the `spans` so far (start and settled rises) let it be
/// seen, s(r) taken as linear with slopes B, r + (I - B)^-1 (s - r) from the last span.
///
/// B is each rise's own slope over the last two spans (clamped to [-20, 0.5]; 0, plain substitution, after the first and
/// where the start did not move), corrected so that it explains every span before too (Broyden's update, along the part of each
/// step square to the newer ones): the rises act on one another (a warmer guide loads the winding less, its loss warms
/// the gearbox), which a slope per rise takes for its own. Where that step is longer than a slope of 0.5 lets one be, twice
/// the largest s - r, the slopes came from spans on both sides of a jump and each rise's own slope is taken instead.
fn next_start(spans: &[(Vec<f64>, Vec<f64>)]) -> Vec<f64> {
    let ((r, s), before) = spans.split_last().expect("a span was measured");
    let n = r.len();
    let less = |a: &[f64], b: &[f64]| -> Vec<f64> { a.iter().zip(b).map(|(a, b)| a - b).collect() };
    let dot = |a: &[f64], b: &[f64]| -> f64 { a.iter().zip(b).map(|(a, b)| a * b).sum() };
    // The steps from the spans before to the last, the newest first.
    let steps: Vec<_> = before.iter().rev().map(|(r0, s0)| (less(r, r0), less(s, s0))).collect();
    let own: Vec<f64> = (0..n)
        .map(|i| {
            let moved = steps.first().filter(|(dr, _)| dr[i].abs() > 1e-9);
            moved.map_or(0.0, |(dr, ds)| (ds[i] / dr[i]).clamp(-20.0, 0.5))
        })
        .collect();
    let mut slopes: Vec<f64> = (0..n * n).map(|k| if k / n == k % n { own[k / n] } else { 0.0 }).collect();
    let mut seen: Vec<Vec<f64>> = Vec::new();
    for (dr, ds) in &steps {
        let mut new = dr.clone();
        for v in &seen {
            let along = dot(&new, v) / dot(v, v);
            new.iter_mut().zip(v).for_each(|(x, v)| *x -= along * v);
        }
        // A step the newer ones hold but for a tenth tells nothing sure of its own direction.
        if dot(&new, &new) < 0.01 * dot(dr, dr) || dot(dr, dr) < 1e-18 {
            continue;
        }
        let over = dot(&new, dr);
        for i in 0..n {
            let missed = ds[i] - dot(&slopes[i * n..(i + 1) * n], dr);
            (0..n).for_each(|j| slopes[i * n + j] += missed * new[j] / over);
        }
        seen.push(new);
    }
    let step = |m: &[f64]| {
        let left: Vec<f64> = (0..n * n).map(|k| f64::from(u8::from(k / n == k % n)) - m[k]).collect();
        crate::chain::solve(&left, &less(s, r))
    };
    let alone: Vec<f64> = (0..n).map(|i| (s[i] - r[i]) / (1.0 - own[i])).collect();
    let furthest_step = 2.0 * furthest(s, r);
    let next = step(&slopes).filter(|d| d.iter().all(|d| d.abs() <= furthest_step)).unwrap_or(alone);
    r.iter().zip(next).map(|(r, d)| (r + d).max(0.0)).collect()
}

/// The period, in passes, of a warm start whose passes do not converge: from the settled rises of its passes in order
/// (the first from cold), the fewest passes p (2 to `WARM_START_PERIOD_MOST`) such that the last pass settles within a
/// quarter as far from the one p before as from the one before it, the rises it starts at being about the same. `None`
/// where none does: the passes drift or alternate as a convergence would, with no period.
fn period_of(settled: &[Vec<f64>]) -> Option<usize> {
    let apart = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
    let (k, warm) = (settled.len().checked_sub(1)?, 1);
    let next = apart(&settled[k], &settled[k.checked_sub(1)?]);
    (2..=WARM_START_PERIOD_MOST).find(|&p| k >= warm + p && apart(&settled[k], &settled[k - p]) < 0.25 * next)
}

/// Runs the configured cycle and measures its second pass, when the machine has settled into it. If a
/// drive trips before, the cycle never gets there: what is measured then is the run up to the trip.
///
/// With effects.thermal_warm_start, where windings (effects.winding_heating) or parts (effects.thermal_feedback) act
/// back on the run with their warmth: the cycle repeats from cold until a pass that starts with them at the rises it
/// settles at, within `WARM_START_TOLERANCE_K`; each pass ends with them put at the rises it settles at, and the pass
/// after it is measured. At most `WARM_START_PASSES` warm passes; the last is the measured one, converged or not
/// (`CycleLoad::warm_start`). With thermal time constants of minutes to an hour, a cycle of seconds would otherwise
/// see every part at the temperature it started with.
///
/// Where the config gives a path in place of the cycle (`[path]`, `sim::with_path`), that path is planned and measured
/// instead, as `analyse_trajectory` measures it: so the verdicts, the catalogue search and the optimiser judge the path's
/// run, repeated with the windings and parts at the rises it settles at under effects.thermal_warm_start.
pub fn analyse_cycle(sim: &mut Sim) -> Result<CycleLoad, CommandError> {
    analyse_cycle_with(sim, true)
}

/// The highest torque each motor needs to hold the machine still against gravity: over the ends (and the middles, up to
/// four axes) of the strokes, then from each motor's worst pose along one axis after the other. A pose the machine refuses
/// (`Machine::unreachable`: out of reach, or where no cable forces hold it) is left out.
pub(crate) fn torque_at_rest(machine: &dyn sim_core::Machine) -> Vec<f64> {
    let ends: Vec<[f64; 2]> = machine.axes().iter().map(|a| [a.min, a.max]).collect();
    let (n, motors) = (ends.len(), machine.motors().len());
    let rest = vec![0.0; n];
    let holds = |pose: &[f64]| {
        let mut torque = vec![0.0; motors];
        machine.feedforward_torque(pose, &rest, &mut torque);
        torque
    };
    let at = |i: usize, share: f64| ends[i][0] + share * (ends[i][1] - ends[i][0]);
    // Beyond twelve axes (movers on a track) only the middle: they do not carry each other.
    let levels: &[f64] = match n {
        0..=4 => &[0.0, 0.5, 1.0],
        5..=12 => &[0.0, 1.0],
        _ => &[0.5],
    };
    let mut worst = vec![(0.0_f64, (0..n).map(|i| at(i, 0.5)).collect::<Vec<f64>>()); motors];
    let slack = machine.setpoint_slack();
    let look = |pose: Vec<f64>, worst: &mut Vec<(f64, Vec<f64>)>| {
        if machine.unreachable(&pose, slack).is_some() {
            return;
        }
        for (w, t) in worst.iter_mut().zip(holds(&pose)) {
            if t.abs() > w.0 {
                *w = (t.abs(), pose.clone());
            }
        }
    };
    look(worst.first().map_or(Vec::new(), |w| w.1.clone()), &mut worst);
    for corner in 0..levels.len().pow(n as u32) {
        let digit = |i: usize| levels[corner / levels.len().pow(i as u32) % levels.len()];
        look((0..n).map(|i| at(i, digit(i))).collect(), &mut worst);
    }
    // A stretched arm is worst between its ends: an eighth of the stroke, then finer around the best.
    for step in [0.125, 0.03] {
        for k in 0..motors {
            for i in 0..n {
                let from = worst[k].1.clone();
                for j in -8..=8 {
                    let mut pose = from.clone();
                    pose[i] = (pose[i] + f64::from(j) * step * (ends[i][1] - ends[i][0])).clamp(ends[i][0], ends[i][1]);
                    look(pose, &mut worst);
                }
            }
        }
    }
    worst.into_iter().map(|w| w.0).collect()
}

/// `CycleLoad::held_alone`.
fn held_alone(sim: &mut Sim) -> Vec<f64> {
    if !sim.machine.set_fault("balancer", "lost", 1.0) {
        return Vec::new();
    }
    let ends: Vec<[f64; 2]> = sim.machine.axes().iter().map(|a| [a.min, a.max]).collect();
    let motors = sim.machine.motors().len();
    let (rest, mut worst) = (vec![0.0; ends.len()], vec![0.0_f64; motors]);
    for corner in 0..1usize << ends.len() {
        let pose: Vec<f64> = ends.iter().enumerate().map(|(i, e)| e[corner >> i & 1]).collect();
        let mut torque = vec![0.0; motors];
        sim.machine.feedforward_torque(&pose, &rest, &mut torque);
        // A corner out of reach has no torque (NaN), which `max` leaves out.
        worst.iter_mut().zip(&torque).for_each(|(w, t)| *w = w.max(t.abs()));
    }
    // One that a fault of the run has taken comes back only where the run puts it back: on this machine it is whole again.
    sim.machine.set_fault("balancer", "lost", 0.0);
    worst
}

/// `CycleLoad::impacts`, at the middle of the travel: the mass from the power the rigid machine takes, m a v = the sum of
/// M_k w_k, with the motors' torques M_k at the acceleration a and their speeds w_k at v.
fn impacts(sim: &Sim) -> Vec<[f64; 3]> {
    let machine = &*sim.machine;
    let pose = sim_core::testkit::mid_pose(machine);
    let (axes, motors) = (machine.axes(), machine.motors().len());
    let rates = crate::catalog::motor_rates(machine, &pose);
    let torque = |acc: &[f64]| {
        let mut out = vec![0.0; motors];
        machine.feedforward_torque(&pose, acc, &mut out);
        out
    };
    let still = torque(&vec![0.0; axes.len()]);
    let of = |axis: usize| {
        let mut acc = vec![0.0; axes.len()];
        acc[axis] = 1.0;
        let moving = torque(&acc);
        let mass: f64 = (0..motors).map(|k| (moving[k] - still[k]) * rates[axis][k]).sum();
        let push = (0..motors).map(|k| rates[axis][k].abs() * sim.control.drive_params_of(k).peak_torque).sum();
        [mass, axes[axis].max_vel, push]
    };
    (0..axes.len()).filter(|&i| axes[i].unit == "m").map(of).collect()
}

/// `analyse_cycle`, with the effect views (`MotorLoad::torque_parts`, `CycleLoad::budget`) only where `views` asks
/// for them: they cost one more evaluation of the machine per step, and no verdict needs them.
pub fn analyse_cycle_with(sim: &mut Sim, views: bool) -> Result<CycleLoad, CommandError> {
    analyse_cycle_telling(sim, views, &mut |_| {})
}

/// `analyse_cycle_with`, which gives `first` the first pass's load as soon as that has run: a rough result after a third
/// of the time or less, of a pass from the start pose and from cold, before the machine has settled into its cycle. A
/// path (`sim::with_path`), which has no passes, gives none.
pub fn analyse_cycle_telling(
    sim: &mut Sim,
    views: bool,
    first: &mut dyn FnMut(CycleLoad),
) -> Result<CycleLoad, CommandError> {
    analyse_and_record(sim, views, first, None)
}

/// Read the same second pass as record_cycle. A configured path instead
/// records the actual trajectory, including the final rest. A tripped drive
/// retains its diagnostic peaks but has no completed pass.
pub fn analyse_cycle_recorded(
    sim: &mut Sim,
    views: bool,
    first: &mut dyn FnMut(CycleLoad),
) -> Result<(CycleLoad, Vec<Vec<f64>>), CommandError> {
    let mut trace = PassRecording::new(sim);
    let load = analyse_and_record(sim, views, first, Some(&mut trace))?;
    if load.tripped {
        trace.rows.clear();
    } else if trace.interrupted {
        return Err(CommandError { key: "error-drive-tripped" });
    }
    Ok((load, trace.rows))
}

struct PassRecording {
    every: u64,
    start: u64,
    rows: Vec<Vec<f64>>,
    interrupted: bool,
}

impl PassRecording {
    fn new(sim: &Sim) -> Self {
        Self { every: ((1e-3 / sim.dt).round() as u64).max(1), start: sim.step, rows: Vec::new(), interrupted: false }
    }

    fn observe(&mut self, sim: &Sim) {
        let step = sim.step - self.start;
        if step.is_multiple_of(self.every) {
            let mut row = Vec::with_capacity(self.rows.last().map_or(0, Vec::len));
            sim.sample(&mut row);
            row[0] = step as f64 * sim.dt;
            self.rows.push(row);
        }
    }
}

fn analyse_and_record(
    sim: &mut Sim,
    views: bool,
    first: &mut dyn FnMut(CycleLoad),
    trace: Option<&mut PassRecording>,
) -> Result<CycleLoad, CommandError> {
    heavy("analyse_cycle");
    // Every sequential batch of cycles (searches, the sweeps below) goes through here: where a job is cancelled.
    check_cancelled();
    // Static corners and the impact calculation evaluate other poses.
    // Restore the starting inverse before the first controller step.
    let kept = sim.machine.memory();
    let mut held_alone = held_alone(sim);
    let mut held = torque_at_rest(&*sim.machine);
    for held in [&mut held, &mut held_alone] {
        held.iter_mut().zip(&sim.control.attached().steady).for_each(|(held, more)| *held += more);
    }
    let impacts = impacts(sim);
    sim.machine.set_memory(&kept);
    let first = &mut |load| {
        first(CycleLoad { held_alone: held_alone.clone(), held: held.clone(), impacts: impacts.clone(), ..load })
    };
    let load = cycle_load(sim, views, first, trace);
    load.map(|load| CycleLoad { held_alone, held, impacts, ..load })
}

/// How long a run waits for the cycle to repeat, simulated s: a cycle that takes longer is refused, never cut.
pub(crate) const LONGEST_RUN_S: f64 = 3600.0;

fn cycle_load(
    sim: &mut Sim,
    views: bool,
    first: &mut dyn FnMut(CycleLoad),
    mut trace: Option<&mut PassRecording>,
) -> Result<CycleLoad, CommandError> {
    if let Some(points) = sim.plan_configured_path() {
        let points = points?;
        let unslowed = sim.unslowed_path(&points).map(|end| end + TRAJECTORY_REST_S);
        return trajectory_load(sim, points, views, trace).map(|load| CycleLoad { unslowed, ..load });
    }
    sim.command(Command::StartCycle)?;
    let warm = sim.warm_start && !fed_back_rises(sim).is_empty();
    let mut tally = Tally::new(sim, views);
    let (mut passes, mut last, mut start) = (0usize, sim.control.cycle_passes(), 0.0);
    let (mut started_at, mut before) = (Vec::new(), Vec::new());
    // The warm spans measured so far, of `period` passes each, from the pass `span_from`; the settled rises per pass.
    let (mut spans, mut period, mut span_from, mut history) = (0usize, 1usize, 2usize, Vec::new());
    let (mut repeat, mut measured) = (None, None);
    loop {
        sim.step();
        // A pick refused at the grip (`Sim::pick_refused`): the rest would be the cycle without its payload.
        if let Some(key) = sim.pick_refused {
            return Err(CommandError { key });
        }
        // One cycle can take a minute: a job cancelled meanwhile does not run it to its end.
        if tally.steps.is_multiple_of(4096) {
            check_cancelled();
        }
        if let Some(record) = trace.as_mut() {
            record.interrupted |= !sim.control.enabled() || sim.control.fault.is_some();
        }
        // The controller counts the passes: a cycle of one segment never changes its segment index.
        let now = sim.control.cycle_passes();
        if now != last {
            passes += 1;
            let span_ends = passes == span_from + period;
            if warm && passes >= 3 && span_ends {
                // A measured span ended: it is the result, or the next starts at the rises it settles at.
                let load = std::mem::replace(&mut tally, Tally::new(sim, views)).finish(sim, sim.time() - start);
                let was = period;
                let next = warm_pass(
                    sim,
                    &started_at,
                    &load,
                    spans,
                    &mut before,
                    &mut period,
                    &mut history,
                    Some(&mut repeat),
                );
                if let Some(warm_start) = next {
                    let _ = sim.command(Command::Stop);
                    // After the repeat span (`warm_pass`) the span before it is the measured one.
                    let load = if warm_start.repeat.is_some() { measured.take().unwrap_or(load) } else { load };
                    let belt = sim.control.conveyor().map(|(c, _)| (c.offered_per_minute(), sim.dt));
                    return Ok(CycleLoad { warm_start: Some(warm_start), ..load }.per_pass(belt));
                }
                if repeat.is_some() {
                    measured = Some(load);
                }
                spans = if period == was { spans + 1 } else { 0 };
                span_from = passes;
            }
            if passes == 2 || warm && passes > 2 && span_from == passes {
                started_at = fed_back_rises(sim);
                // The measured pass begins: what was added up on the way here goes. The energy budget starts from
                // the state after this step, so it leaves the step out.
                let before = std::mem::replace(&mut tally, Tally::new(sim, views));
                if passes == 2 {
                    if let Some(record) = trace.as_mut() {
                        record.start = sim.step;
                    }
                    first(before.finish(sim, sim.time() - start));
                }
                start = sim.time();
                tally.budget_skip = 1;
            } else if passes == 3 {
                break;
            }
        }
        last = now;
        if sim.time() > LONGEST_RUN_S {
            return Err(CommandError { key: "error-cycle-timeout" });
        }
        if passes == 2
            && let Some(record) = trace.as_mut()
        {
            record.observe(sim);
        }
        // A conveyor cycle ends where no part can be picked any more; a drive's trip (the fault reaction) also drops the motion.
        if sim.control.fault.is_none() && !sim.control.busy() && sim.control.enabled() {
            return Err(CommandError { key: "error-conveyor-unreachable" });
        }
        tally.step(sim);
        // Drives that tripped on DC link overvoltage never finish the cycle; the verdicts say why.
        if !sim.control.enabled() {
            break;
        }
    }
    let _ = sim.command(Command::Stop);
    // Stopped in the repeat span: the span before it stays the measured one, the repeat not told.
    if let (Some((_, done, _)), Some(load)) = (repeat, measured) {
        return Ok(CycleLoad { warm_start: Some(done), ..load });
    }
    let duration = sim.time() - start;
    // Stopped before a measured pass ended (a trip, or a crash): not converged, where a warm pass had begun; before
    // that the run was measured from cold.
    let warm_start =
        (warm && passes > 2).then(|| WarmStart { passes: passes - 2, change: f64::INFINITY, period: 1, repeat: None });
    Ok(CycleLoad { warm_start, ..tally.finish(sim, duration) })
}

/// The rest after a path's end that its analysis measures too (`analyse_trajectory`), s.
pub(crate) const TRAJECTORY_REST_S: f64 = 0.3;

/// Runs a path given as poses at times (see `Command::Trajectory`) and measures it, with 0.3 s of rest
/// after its end so that the settling of the tool counts. With effects.thermal_warm_start as `analyse_cycle`: the
/// path counts as a cycle that repeats, and every pass starts from a copy of the machine's start state
/// (`Sim::snapshot`) with the rises the previous pass settled, so nothing that still rings carries over.
pub fn analyse_trajectory(sim: &mut Sim, points: Vec<(f64, Vec<f64>)>) -> Result<CycleLoad, CommandError> {
    analyse_trajectory_with(sim, points, true)
}

/// `analyse_trajectory`, with the effect views only where `views` asks for them (see `analyse_cycle_with`).
pub fn analyse_trajectory_with(
    sim: &mut Sim,
    points: Vec<(f64, Vec<f64>)>,
    views: bool,
) -> Result<CycleLoad, CommandError> {
    trajectory_load(sim, points, views, None)
}

fn trajectory_load(
    sim: &mut Sim,
    points: Vec<(f64, Vec<f64>)>,
    views: bool,
    mut trace: Option<&mut PassRecording>,
) -> Result<CycleLoad, CommandError> {
    let end = points.last().map_or(0.0, |p| p.0) + TRAJECTORY_REST_S;
    let warm = sim.warm_start && !fed_back_rises(sim).is_empty();
    // Every pass starts from the machine's start state (a copy taken here), with the rises the previous one settled.
    let start_state = sim.snapshot();
    let mut before = Vec::new();
    for passes in 0.. {
        let started_at = fed_back_rises(sim);
        sim.command(Command::Trajectory(points.clone()))?;
        let (mut tally, start) = (Tally::new(sim, views), sim.time());
        if let Some(record) = trace.as_mut() {
            record.start = sim.step;
            record.rows.clear();
        }
        while sim.time() - start < end {
            if let Some(record) = trace.as_mut() {
                record.observe(sim);
            }
            sim.step();
            if sim.step.is_multiple_of(4096) {
                check_cancelled();
            }
            if let Some(record) = trace.as_mut() {
                record.interrupted |= !sim.control.enabled() || sim.control.fault.is_some();
            }
            // (A path that hands its payload over runs on without one it was refused, but not one whose model failed.)
            let failed = sim.outside().map(|o| o.key());
            if let Some(key) = failed.or(sim.pick_refused.filter(|_| trace.is_some())) {
                return Err(CommandError { key });
            }
            tally.step(sim);
        }
        let load = tally.finish(sim, end);
        if !warm {
            return Ok(load);
        }
        if !sim.control.enabled() {
            return Ok(CycleLoad {
                warm_start: (passes > 0).then_some(WarmStart {
                    passes,
                    change: f64::INFINITY,
                    period: 1,
                    repeat: None,
                }),
                ..load
            });
        }
        // Every pass starts from the same state: the passes cannot differ but by their rises, so there is no period.
        let (mut period, mut history) = (1, Vec::new());
        if let Some(warm_start) =
            warm_pass(sim, &started_at, &load, passes, &mut before, &mut period, &mut history, None)
        {
            return Ok(CycleLoad { warm_start: Some(warm_start), ..load });
        }
        let rises = fed_back_rises(sim);
        sim.restore(&start_state).expect("a snapshot of this very simulation");
        set_rises(sim, &rises, &load);
    }
    unreachable!()
}

/// The same cycle run twice, once with an effect on and once with it off (`compare_effect`), for overlaying the two.
#[derive(Debug, Clone)]
pub struct Comparison {
    pub signals: Vec<SignalInfo>,
    /// Every signal once per millisecond over the measured pass, the time counted from its start: with the effect on,
    /// and with it off.
    pub on: Vec<Vec<f64>>,
    pub off: Vec<Vec<f64>>,
}

impl Comparison {
    /// The matching samples on the first run's clock, in the time range both runs cover.
    pub fn matches(&self) -> impl Iterator<Item = crate::trace::TimeMatch> + '_ {
        let time = |row: &Vec<f64>| row.first().copied().unwrap_or(f64::NAN);
        crate::trace::time_matches(self.on.iter().map(time), self.off.iter().map(time))
    }

    /// Peak and RMS of (on - off). Neither is defined without a shared sample.
    pub fn difference(&self, signal: usize) -> (f64, f64) {
        let value = |row: &[f64]| row.get(signal).copied().unwrap_or(f64::NAN);
        let errors = self.matches().map(|m| value(&self.on[m.row]) - m.value(|i| value(&self.off[i])));
        let (rms, peak) = crate::trace::residual_stats(errors);
        (peak, rms)
    }
}

/// Runs the configured cycle and keeps every signal once per millisecond over its second pass, as `analyse_cycle`
/// measures it, with the time counted from the start of that pass.
pub fn record_cycle(entry: &MachineEntry, cfg: &Config) -> Result<Vec<Vec<f64>>, ConfigError> {
    record_pass(Sim::new(entry, cfg)?)
}

fn record_pass(mut sim: Sim) -> Result<Vec<Vec<f64>>, ConfigError> {
    let refused = |e: CommandError| ConfigError::Invalid(e.key.into());
    let mut record = PassRecording::new(&sim);
    if let Some(points) = sim.plan_configured_path() {
        let load = trajectory_load(&mut sim, points.map_err(refused)?, false, Some(&mut record)).map_err(refused)?;
        if load.tripped || record.interrupted {
            return Err(ConfigError::Part("error-drive-tripped", String::new()));
        }
        return Ok(record.rows);
    }
    sim.command(Command::StartCycle).map_err(refused)?;
    let (mut passes, mut last) = (0, sim.control.cycle_passes());
    loop {
        sim.step();
        sim.check()?;
        if let Some(key) = sim.pick_refused {
            return Err(ConfigError::Part(key, String::new()));
        }
        if sim.step.is_multiple_of(4096) {
            check_cancelled();
        }
        // A trip may leave an empty or truncated pass. Neither can be used as a cycle.
        if !sim.control.enabled() || sim.control.fault.is_some() {
            return Err(ConfigError::Part("error-drive-tripped", String::new()));
        }
        let now = sim.control.cycle_passes();
        if now != last {
            passes += 1;
            if passes == 2 {
                record.start = sim.step;
            } else if passes == 3 {
                break;
            }
        }
        last = now;
        if sim.time() > LONGEST_RUN_S {
            return Err(refused(CommandError { key: "error-cycle-timeout" }));
        }
        if passes == 2 {
            record.observe(&sim);
        }
    }
    Ok(record.rows)
}

/// The cycle of `on` against that of `off`: both run on simulations of their own; they are expected to be of the same
/// machine, with the same signals.
pub fn compare_configs(entry: &MachineEntry, on: &Config, off: &Config) -> Result<Comparison, ConfigError> {
    let (a, b) = (Sim::new(entry, on)?, Sim::new(entry, off)?);
    let signals = a.signal_infos();
    if signals != b.signal_infos() {
        return Err(ConfigError::Part("error-comparison-signals", String::new()));
    }
    // A Sim is Send but not Sync. Each index moves out exactly one simulation.
    let pair = [a, b].map(|sim| std::sync::Mutex::new(Some(sim)));
    let mut runs = super::on_all_cores(2, |i| {
        let sim = pair[i].lock().unwrap().take().unwrap();
        record_pass(sim)
    })
    .into_iter();
    let (with, without) = (runs.next().unwrap(), runs.next().unwrap());
    Ok(Comparison { signals, on: with?, off: without? })
}

/// The cycle of `cfg` with `effects.<effect>` on and with it off, whatever the config has it at.
pub fn compare_effect(entry: &MachineEntry, cfg: &Config, effect: &str) -> Result<Comparison, ConfigError> {
    let path = format!("effects.{effect}");
    if cfg.bool(&path).is_err() {
        let all = cfg.get("effects")?.as_table().into_iter().flatten();
        let names: Vec<&str> = all.filter(|(_, v)| v.is_bool()).map(|(name, _)| name.as_str()).collect();
        return Err(ConfigError::Part("error-effect-unknown", format!("{effect} ({})", names.join(", "))));
    }
    let (mut on, mut off) = (cfg.clone(), cfg.clone());
    on.set_text(&format!("{path} = true"))?;
    off.set_text(&format!("{path} = false"))?;
    compare_configs(entry, &on, &off)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// s = 0.5 and an iron heating h = 30 K: a winding settled at 60 K has its housing at (1 - s) * 60 + s * (1 - s) * 30 =
    /// 37.5 K (not the 30 K of rise * (1 - s) the warm start used to set); at 40 K it is 20 + 7.5 = 27.5 K.
    #[test]
    fn the_warm_start_sets_the_housing_with_the_iron_loss() {
        let settled = MotorLoad { winding_rise: 60.0, housing_rise: 37.5, ..MotorLoad::default() };
        assert!((housing_at(&settled, 0.5, 60.0) - 37.5).abs() < 1e-12);
        assert!((housing_at(&settled, 0.5, 40.0) - 27.5).abs() < 1e-12);
    }

    /// A span of two passes of 5 s each, 300 J drawn and 70 J burned in the resistor: 5 s and 150 J a pass, the resistor's
    /// mean power 70 J / 10 s = 35 J / 5 s = 7 W either way, a peak as it was. A belt that offers 12 parts a minute to a
    /// pick every 5 s leaves none; per span it looked as if every second part were missed.
    #[test]
    fn a_span_of_two_passes_is_given_as_one_pass() {
        let warm = WarmStart { passes: 1, change: 0.0, period: 2, repeat: None };
        let motor = MotorLoad { energy_in: 300.0, resistor_energy: 70.0, peak_torque: 3.0, ..MotorLoad::default() };
        let conveyor = ConveyorLoad { picks_per_minute: 6.0, tracking_peak: 0.0, missed: 0, missed_per_minute: 6.0 };
        let span = CycleLoad {
            duration: 10.0,
            motors: vec![motor],
            conveyor: Some(conveyor),
            warm_start: Some(warm),
            ..CycleLoad::default()
        };
        let pass = span.per_pass(Some((12.0, 1e-4)));
        assert_eq!((pass.duration, pass.motors[0].energy_in, pass.motors[0].peak_torque), (5.0, 150.0, 3.0));
        assert_eq!(pass.motors[0].resistor_energy / pass.duration, 7.0);
        let belt = pass.conveyor.unwrap();
        assert_eq!((belt.picks_per_minute, belt.missed_per_minute), (12.0, 0.0));
    }

    /// By hand: a winding that settles at 102 K on every odd pass and 92 K on every even one (a pick alternating between
    /// two places) repeats every 2 passes; one at 100, 90, 80, 100, 90, 80 every 3; one that closes in on 95 K by halves
    /// (100, 97.5, 96.25, ...) and one that swings about it by halves (100, 92.5, 96.25, 94.375) have no period.
    #[test]
    fn the_warm_start_finds_the_period_of_a_cycle() {
        let rises = |r: &[f64]| r.iter().map(|&x| vec![x, 50.0]).collect::<Vec<_>>();
        assert_eq!(period_of(&rises(&[90.0, 102.3, 92.2, 101.9, 92.4])), Some(2));
        assert_eq!(period_of(&rises(&[60.0, 100.0, 90.0, 80.0, 100.0])), Some(3));
        assert_eq!(period_of(&rises(&[60.0, 105.0, 100.0, 97.5, 96.25])), None);
        assert_eq!(period_of(&rises(&[60.0, 110.0, 100.0, 92.5, 96.25])), None);
        // Too few warm passes to tell a period of 3 from the cold one's.
        assert_eq!(period_of(&rises(&[100.0, 90.0, 80.0, 100.0])), None);
    }

    /// A winding that settles at 30 K started up to 25 K and at 24 K above it: no rise settles at itself. The spans from
    /// 24.9 K (+5.1) and 25.1 K (-1.1) balance at shares 1.1 / 6.2 and 5.1 / 6.2: 24.9 + 0.2 x 5.1 / 6.2 = 25.0645 K. Where
    /// the settled rise falls smoothly, 14 - 0.4 r, two spans give its fixed point 10 K; two on one side of it none.
    #[test]
    fn the_warm_start_stays_at_the_jump_of_a_settled_rise() {
        let spans = |rises: &[[f64; 2]]| -> Vec<_> { rises.iter().map(|[r, s]| (vec![*r], vec![*s])).collect() };
        let (at, off) = super::balance(&spans(&[[2.0, 30.0], [24.9, 30.0], [25.1, 24.0]])).unwrap();
        assert!((at[0] - (24.9 + 0.2 * 5.1 / 6.2)).abs() < 1e-9 && off < 1e-9, "{at:?} {off}");
        let (at, off) = super::balance(&spans(&[[9.6, 10.16], [10.3, 9.88]])).unwrap();
        assert!((at[0] - 10.0).abs() < 1e-9 && off < 1e-9, "{at:?} {off}");
        assert_eq!(super::balance(&spans(&[[9.2, 10.32], [9.5, 10.2]])), None);
    }

    /// Two rises that act on each other: a guide that settles at 14 - 0.4 g and a gearbox at 20 - 0.6 g - 0.5 h, by hand
    /// g = 14 / 1.4 = 10 K and h = (20 - 6) / 1.5 = 9.3333 K. Three spans (two steps apart, as many as rises) show both
    /// slopes of each, so the next starts at the fixed point; a slope per rise takes the guide's part of the gearbox's
    /// change for the gearbox's own and is still 0.06 K off (as before 23 December 2026).
    #[test]
    fn the_warm_start_finds_the_fixed_point_of_rises_that_act_on_each_other() {
        let settle = |r: &[f64]| vec![14.0 - 0.4 * r[0], 20.0 - 0.6 * r[0] - 0.5 * r[1]];
        let mut spans: Vec<(Vec<f64>, Vec<f64>)> = Vec::new();
        let mut start = vec![4.0, 1.0];
        for _ in 0..3 {
            let settled = settle(&start);
            spans.push((start, settled));
            start = super::next_start(&spans);
        }
        assert!((start[0] - 10.0).abs() < 1e-9 && (start[1] - 28.0 / 3.0).abs() < 1e-9, "{start:?}");
    }

    /// Spans on both sides of a jump whose slopes together send the next start 25 K off (to 64.9 and 41.1 K) for a gap of
    /// 0.6 K: each rise's own slope, 0.875 and 1 clamped to 0.5, moves it by twice its gap, -2 x 0.6 and 2 x 0.4 K.
    #[test]
    fn the_warm_start_steps_no_further_than_twice_the_gap() {
        let spans = [([40.0, 30.0], [40.3, 30.3]), ([40.5, 29.6], [39.8, 30.0]), ([39.7, 29.3], [39.1, 29.7])];
        let start = super::next_start(&spans.map(|(r, s)| (r.to_vec(), s.to_vec())));
        assert!((start[0] - 38.5).abs() < 1e-9 && (start[1] - 30.1).abs() < 1e-9, "{start:?}");
    }
}
