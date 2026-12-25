//! The answer of the machine to a sweep of its motors and to a step, and its modes along an axis.

use super::*;
use crate::sim::Sim;
use sim_core::{Config, ConfigError, Machine, MachineEntry, Mode, Rk4, advance};

/// One point of the frequency response from a motor's torque to its own speed.
#[derive(Debug, Clone, Copy)]
pub struct SweepPoint {
    pub frequency: f64,
    /// Speed amplitude per torque amplitude, rad/s per N m.
    pub gain: f64,
    pub phase_deg: f64,
}

/// How many frequencies a sweep has unless told otherwise. The first default machine's lowest dip is about
/// 2 Hz wide at 22 Hz; 120 points from 5 to 500 Hz put two points into it, 60 points one.
pub const SWEEP_POINTS: usize = 120;

/// The torque amplitude of a sweep unless told otherwise: 1.5 N m, or 40 % of the drive's peak torque where
/// that is less. At 0.05 N m the stiction of the default machines holds the motors and there is no dip,
/// and up to 1 N m friction still pulls the dip of the second default machine low (70 Hz at 0.5 N m, 81 at
/// 1, 84 at 1.5); above 1.5 N m that machine shows a second, false dip (62 Hz at 2 N m) from its
/// nonlinearities.
/// The 40 % leave a small motor (0.56 N m peak) most of its torque to hold the axis with.
pub fn default_sweep_amplitude(entry: &MachineEntry, cfg: &Config) -> Result<f64, ConfigError> {
    let cfg = crate::catalog::resolve(entry, cfg)?;
    Ok((0.4 * cfg.positive("drive.peak_torque_nm")?).min(1.5))
}

/// Mechanical frequency response without control: a sine torque on one motor on top of the holding
/// torques, measured at that motor's speed once the response has settled. Belt resonances show as
/// peaks, the load swinging against the held motor as a dip. Each frequency starts from the same rest, on a machine
/// of its own, so they share the processors. Each window of measuring is steady when its two halves give the same
/// response (`STEADY_TOLERANCE`); one that is not counts as settling, and the next is measured, until two steady
/// windows in a row agree. A frequency at which the machine drifts to where its model has no answer, or that is not
/// steady in `SWEEP_WINDOWS` windows, is left out of the response (`left_out` names them); where every one is, the sweep
/// is refused.
pub fn frequency_sweep(
    entry: &MachineEntry,
    cfg: &Config,
    motor: usize,
    frequencies: &[f64],
    amplitude: f64,
) -> Result<Vec<SweepPoint>, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let (dt, substeps) = (cfg.positive("sim.dt_s")?, cfg.positive("sim.substeps")? as u32);
    // The machine at rest at its start pose under the holding torques.
    let at_rest = || -> Result<_, ConfigError> {
        let machine = (entry.build)(cfg)?;
        let motors = machine.motors().len();
        if motor >= motors {
            return Err(ConfigError::Invalid("motor".into()));
        }
        let (mut start, mut hold) = (Vec::new(), vec![0.0; motors]);
        machine.equilibrium(&crate::sim::start_pose(cfg, machine.as_ref())?, &mut start, &mut hold);
        Ok((machine, start, hold))
    };
    at_rest()?;
    check_frequencies(frequencies)?;
    check_sweep_steps(frequencies, dt, sweep_steps, 0.0)?;
    let points = on_all_cores(frequencies.len(), |i| {
        let (frequency, (machine, start, hold)) = (frequencies[i], at_rest()?);
        let motors = hold.len();
        let mut rk = Rk4::new(start.len());
        let (mut pos, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
        let omega = std::f64::consts::TAU * frequency;
        let (settle_steps, measure_steps) = sweep_steps(frequency, dt);
        // The window in two parts of whole periods (it holds at least 5), the first of an even number, and so the second
        // where the window's is even: a response that repeats every two periods (a subharmonic, as nonlinear joints
        // give) is the same in both. Halved at 7 of 14 periods, a delta's and a platform's points at 65 Hz never settled.
        let periods = (measure_steps as f64 * dt * frequency).round();
        let half = (2.0 * (periods / 4.0).floor() / frequency / dt).round() as u64;
        let (mut state, mut torque) = (start.clone(), hold.clone());
        let (mut halves, mut motion, mut last) = ([(0.0, 0.0); 2], (0.0, 0.0), None);
        for step in 0..settle_steps + SWEEP_WINDOWS * measure_steps {
            let t = (step as f64 + 0.5) * dt;
            torque[motor] = hold[motor] + amplitude * (omega * t).sin();
            advance(machine.as_ref(), &mut rk, &mut state, &torque, dt, substeps);
            // Held by constant torques alone, the machine may drift to where its model has no answer (a platform tipped
            // to a singular pose): no response at this frequency, left out rather than a gain of NaN.
            if state.iter().any(|x| !x.is_finite()) {
                return Ok(None);
            }
            let Some(k) = step.checked_sub(settle_steps).map(|k| k % measure_steps) else { continue };
            if k == 0 {
                (halves, motion) = ([(0.0, 0.0); 2], (0.0, 0.0));
            }
            machine.motor_state(&state, &mut pos, &mut speed);
            let t = (step + 1) as f64 * dt;
            let part = &mut halves[usize::from(k >= half)];
            (part.0, part.1) = (part.0 + speed[motor] * (omega * t).sin(), part.1 + speed[motor] * (omega * t).cos());
            motion = (motion.0 + speed[motor], motion.1 + speed[motor] * speed[motor]);
            if k + 1 == measure_steps {
                // A window that is not steady counts as settling, and the next one is measured. After one, it takes two
                // steady windows in a row that agree: a machine wandering from pose to pose may give one by chance.
                let window = window_response(halves, motion, half, measure_steps);
                let first = step + 1 == settle_steps + measure_steps;
                let again = |(w, swing): &((f64, f64), f64)| {
                    last.is_some_and(|(l, was): ((f64, f64), f64)| agree(l, *w, swing.max(was)))
                };
                if let Some(((a, b), _)) = window.filter(|w| first || again(w)) {
                    return Ok(Some(SweepPoint {
                        frequency,
                        gain: a.hypot(b) / amplitude,
                        phase_deg: b.atan2(a).to_degrees(),
                    }));
                }
                last = window;
            }
        }
        Ok(None)
    })
    .into_iter()
    .collect::<Result<Vec<_>, ConfigError>>()?;
    let points: Vec<SweepPoint> = points.into_iter().flatten().collect();
    if points.is_empty() && !frequencies.is_empty() {
        return Err(ConfigError::Part("error-sweep-left", left_out(frequencies, &points).unwrap_or_default()));
    }
    Ok(points)
}

/// The frequencies of `frequencies` that `points` (`frequency_sweep`'s answer to them) left out, as the front ends name
/// them ("5.20, 5.41 Hz"); `None` where none was.
pub fn left_out(frequencies: &[f64], points: &[SweepPoint]) -> Option<String> {
    let missing: Vec<String> =
        frequencies.iter().filter(|f| !points.iter().any(|p| p.frequency == **f)).map(|f| format!("{f:.2}")).collect();
    (!missing.is_empty()).then(|| format!("{} Hz", missing.join(", ")))
}

/// A response is measured over whole periods: at 0 Hz that never ends, and below it means nothing.
pub(crate) fn check_frequencies(frequencies: &[f64]) -> Result<(), ConfigError> {
    if frequencies.iter().all(|f| f.is_finite() && *f > 0.0) {
        Ok(())
    } else {
        Err(ConfigError::Invalid("frequency".into()))
    }
}

/// The most steps one sweep may simulate, all its frequencies with their settling: some 80 s on a planar delta robot. A single
/// frequency of 0.1 Hz (100 s of `frequency_sweep`, 1.6e6 steps at 62.5 us) still passes.
const SWEEP_STEPS_MOST: f64 = 1e7;

/// The steps of `seconds` (at least) in whole periods of `frequency` (at least `periods` of them) at the step `dt`.
fn whole_periods(frequency: f64, dt: f64, seconds: f64, periods: f64) -> u64 {
    let period = 1.0 / frequency;
    ((seconds / period).ceil().max(periods) * period / dt).round() as u64
}

/// How many measuring windows `frequency_sweep` tries at one frequency before it leaves it out as not steady: with the
/// settling at least 2.3 s, 4.6 times a steady frequency's one window. The cap on a sweep's steps (`check_sweep_steps`)
/// counts one window, what a steady frequency takes.
const SWEEP_WINDOWS: u64 = 10;

/// How far two responses may differ, as a part of the speed's swing (`swing`, its amplitude as a sine), to count as the
/// same (`agree`): a window's two halves for the window to be steady, and two windows in a row after one that was not.
/// A steady response, linear or not (the harmonics of friction fall out over whole periods), has the same complex gain in
/// every whole number of periods; the halves differ by the transient left over from the start and by the step's
/// rounding of the periods. Where the speed is a sine at the frequency its swing is the response's own amplitude: the
/// window's response, the mean of its halves', then lies within 5 % of each. Measured against the swing, not against the
/// response itself: at a dip the response is near nothing while a mode excited at the start still rings at its own
/// frequency (forever on a loss-free axis), and against the response a dip never counted as steady. The default sweeps
/// of the linear axes keep every gain they had. Beyond it the response has not settled (the Geneva drive at 6.8 Hz read
/// 43 in its first window and 15 settled) or never settles: a machine held by constant torques alone may wander from
/// pose to pose (the platform on six cranks between
/// 7.6 and 14.2 Hz, where a change of the frequency by 1e-6 of itself changed the gain from 83 to 69, and once in a
/// while a window came out steady by chance).
const STEADY_TOLERANCE: f64 = 0.1;

/// The response (in phase, quadrature: twice the mean of speed times sine and times cosine) of one measuring window from
/// its two halves' sums (`half` steps, then `steps - half`) and the window's sums of speed and speed squared, with the
/// speed's swing (`swing`), if the window is steady: its halves' responses `agree`.
fn window_response(halves: [(f64, f64); 2], motion: (f64, f64), half: u64, steps: u64) -> Option<((f64, f64), f64)> {
    let of = |(s, c): (f64, f64), n: u64| (2.0 * s / n as f64, 2.0 * c / n as f64);
    let swing = swing(motion, steps);
    agree(of(halves[0], half), of(halves[1], steps - half), swing)
        .then(|| (of((halves[0].0 + halves[1].0, halves[0].1 + halves[1].1), steps), swing))
}

/// The amplitude a sine of the speed's spread about its mean would have, from the sums of speed and speed squared over
/// `steps`: √2 times the standard deviation, the response's own amplitude where the speed is a sine at the frequency.
fn swing((sum, squares): (f64, f64), steps: u64) -> f64 {
    let n = steps as f64;
    (2.0 * (squares / n - (sum / n).powi(2))).max(0.0).sqrt()
}

/// Two responses (in phase, quadrature) differ by no more than `STEADY_TOLERANCE` of the speed's `swing`.
fn agree(a: (f64, f64), b: (f64, f64), swing: f64) -> bool {
    (a.0 - b.0).hypot(a.1 - b.1) <= STEADY_TOLERANCE * swing
}

/// (settle, measure) steps of one frequency of `frequency_sweep`: at least 0.3 s and 5 periods, then 0.2 s and 5.
fn sweep_steps(frequency: f64, dt: f64) -> (u64, u64) {
    (whole_periods(frequency, dt, 0.3, 5.0), whole_periods(frequency, dt, 0.2, 5.0))
}

/// (settle, measure) steps of one frequency of `closed_loop_response`: at least 0.3 s and 4 periods each.
fn closed_loop_steps(frequency: f64, dt: f64) -> (u64, u64) {
    (whole_periods(frequency, dt, 0.3, 4.0), whole_periods(frequency, dt, 0.3, 4.0))
}

/// (settle, measure) steps of one frequency of `velocity_loop_response` (`loop_point`): at least 0.1 s and 5 periods each.
pub(crate) fn loop_steps(frequency: f64, dt: f64) -> (u64, u64) {
    (whole_periods(frequency, dt, 0.1, 5.0), whole_periods(frequency, dt, 0.1, 5.0))
}

/// The seconds `settled` runs a machine before each frequency of a sweep of the closed loop.
pub(super) const SETTLE_S: f64 = 0.05;

/// Refuses a sweep that would take more than `SWEEP_STEPS_MOST` steps: per frequency the response's own (`steps`,
/// as its loop runs them) and `before` seconds of settling (a frequency of 1 uHz asks for 1e7 s).
pub(crate) fn check_sweep_steps(
    frequencies: &[f64],
    dt: f64,
    steps: fn(f64, f64) -> (u64, u64),
    before: f64,
) -> Result<(), ConfigError> {
    // In floating point: a frequency near 0 saturates the u64 counts, whose sum would overflow.
    let total: f64 = frequencies.iter().map(|&f| steps(f, dt)).map(|(a, b)| a as f64 + b as f64 + before / dt).sum();
    if total <= SWEEP_STEPS_MOST { Ok(()) } else { Err(ConfigError::Part("error-sweep-long", "frequency".into())) }
}

/// The modes the machine reports (`Machine::modes`) at `points` places spread evenly over the range of axis `axis`, both
/// ends included, the other axes where `pose` has them: the resonances over a stroke, to choose shaper frequencies by
/// (`sim-cli modes`, the app's plot of them). Each place with its modes, which may be fewer at one place than at another.
pub fn modes_along(machine: &dyn Machine, pose: &[f64], axis: usize, points: usize) -> Vec<(f64, Vec<Mode>)> {
    let info = &machine.axes()[axis];
    (0..points)
        .map(|i| {
            let mut at = pose.to_vec();
            at[axis] = info.min + (info.max - info.min) * i as f64 / (points.max(2) - 1) as f64;
            (at[axis], machine.modes(&at))
        })
        .collect()
}

/// The small-amplitude modes (`Machine::modes_small_amplitude`) at the places of `modes_along`'s `rows`, or `None` where
/// they are the large-amplitude ones everywhere (no gearbox hysteresis): the front ends' second column.
pub fn small_amplitude_along(
    machine: &dyn Machine,
    pose: &[f64],
    axis: usize,
    rows: &[(f64, Vec<Mode>)],
) -> Option<Vec<Vec<Mode>>> {
    let small: Vec<Vec<Mode>> = rows
        .iter()
        .map(|(position, _)| {
            let mut at = pose.to_vec();
            at[axis] = *position;
            machine.modes_small_amplitude(&at)
        })
        .collect();
    let same = |a: &[Mode], b: &[Mode]| a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.hz == b.hz);
    (!rows.iter().zip(&small).all(|((_, large), small)| same(large, small))).then_some(small)
}

/// Frequencies spaced evenly on a logarithmic axis, both ends included.
pub fn log_spaced(from: f64, to: f64, points: usize) -> Vec<f64> {
    (0..points).map(|i| from * (to / from).powf(i as f64 / (points.max(2) - 1) as f64)).collect()
}

// ---------------------------------------------------------------------------------------------
// Tuning: how the closed position loop answers a test signal on its setpoint.

/// The answer of one axis to a small step of its position setpoint.
#[derive(Debug, Clone)]
pub struct StepResponse {
    pub size: f64,
    /// (time since the step, tool position relative to where it was), four times per millisecond.
    pub trace: Vec<(f64, f64)>,
    /// Time from 10 % to 90 % of the step.
    pub rise_time: f64,
    /// Highest excursion beyond the step, as a fraction of it.
    pub overshoot: f64,
    /// After this time the position stays within 2 % of the step.
    pub settling_time: f64,
}

/// Tool position of one axis, after letting the machine come to rest at its start pose.
pub(crate) fn settled(entry: &MachineEntry, cfg: &Config, axis: usize) -> Result<(Sim, f64), ConfigError> {
    check_cancelled();
    let mut sim = Sim::new(entry, cfg)?;
    if axis >= sim.machine.axes().len() {
        return Err(ConfigError::Invalid("axis".into()));
    }
    sim.run(SETTLE_S, |_| {});
    let position = tool_position(&sim, axis);
    Ok((sim, position))
}

fn tool_position(sim: &Sim, axis: usize) -> f64 {
    let n = sim.machine.axes().len();
    let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos[axis]
}

/// Steps the position setpoint of one axis by `size` (without feedforward, so only the feedback
/// loops answer) and records the tool position. With friction on, a small step shows stiction too.
pub fn step_response(
    entry: &MachineEntry,
    cfg: &Config,
    axis: usize,
    size: f64,
    seconds: f64,
) -> Result<StepResponse, ConfigError> {
    let (mut sim, start) = settled(entry, cfg, axis)?;
    sim.control.setpoint_offset[axis] = size;
    let (t0, every) = (sim.time(), (0.25e-3 / sim.dt).round().max(1.0) as u64);
    let mut trace = vec![(0.0, 0.0)];
    sim.run(seconds, |s| {
        if s.step % every == 0 {
            trace.push((s.time() - t0, tool_position(s, axis) - start));
        }
    });
    let relative = |fraction: f64| trace.iter().find(|(_, y)| y / size >= fraction).map_or(f64::NAN, |(t, _)| *t);
    let overshoot = trace.iter().map(|(_, y)| y / size - 1.0).fold(0.0, f64::max);
    let settling_time = trace.iter().rev().find(|(_, y)| (y / size - 1.0).abs() > 0.02).map_or(0.0, |(t, _)| *t);
    Ok(StepResponse { size, rise_time: relative(0.9) - relative(0.1), overshoot, settling_time, trace })
}

/// Closed-loop frequency response of the position loop of one axis: a sine on the position
/// setpoint, measured at the tool. Gain is tool amplitude over setpoint amplitude. Each frequency is measured on a
/// simulation of its own, so they share the processors.
pub fn closed_loop_response(
    entry: &MachineEntry,
    cfg: &Config,
    axis: usize,
    frequencies: &[f64],
    amplitude: f64,
) -> Result<Vec<SweepPoint>, ConfigError> {
    check_frequencies(frequencies)?;
    let dt = crate::catalog::resolve(entry, cfg)?.positive("sim.dt_s")?;
    check_sweep_steps(frequencies, dt, closed_loop_steps, SETTLE_S)?;
    on_all_cores(frequencies.len(), |i| {
        let frequency = frequencies[i];
        let (mut sim, start) = settled(entry, cfg, axis)?;
        let (omega, t0) = (std::f64::consts::TAU * frequency, sim.time());
        let (settle_steps, measure_steps) = closed_loop_steps(frequency, sim.dt);
        let (mut in_phase, mut quadrature) = (0.0, 0.0);
        for step in 0..settle_steps + measure_steps {
            sim.control.setpoint_offset[axis] = amplitude * (omega * (sim.time() - t0)).sin();
            sim.step();
            if step >= settle_steps {
                let (t, y) = (sim.time() - t0, tool_position(&sim, axis) - start);
                in_phase += y * (omega * t).sin();
                quadrature += y * (omega * t).cos();
            }
        }
        let (a, b) = (2.0 * in_phase / measure_steps as f64, 2.0 * quadrature / measure_steps as f64);
        Ok(SweepPoint { frequency, gain: a.hypot(b) / amplitude, phase_deg: b.atan2(a).to_degrees() })
    })
    .into_iter()
    .collect()
}

/// The -3 dB bandwidth of a closed-loop response: where the gain first falls below 1 / sqrt(2),
/// interpolated between the measured points on the logarithmic frequency axis.
pub fn bandwidth(points: &[SweepPoint]) -> Option<f64> {
    let limit = std::f64::consts::FRAC_1_SQRT_2;
    let below = points.iter().position(|p| p.gain < limit)?;
    let (a, b) = (points.get(below.checked_sub(1)?)?, &points[below]);
    let share = (a.gain - limit) / (a.gain - b.gain);
    Some(a.frequency * (b.frequency / a.frequency).powf(share))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A window of 5 periods at 10 Hz, 100 steps a period (`half` = 2 periods): the halves' sums of speed times sine and
    /// cosine give each half's response as twice their means. A steady 3 sin + 1 cos, with a third harmonic of 0.5 (as
    /// friction gives) that whole periods cancel, gives (3, 1) in both halves: steady, (3, 1). Speed amplitude 1 in the
    /// first half and 1.05 in the second: the swing is √(2 (2 x 1/2 + 3 x 1.05²/2) / 5) = 1.030, the halves differ by
    /// 0.05 / 1.030 = 4.9 % of it, steady, and the window's response is their mean weighted by length,
    /// (2 x 1 + 3 x 1.05) / 5 = 1.03. 1 and 1.2: swing √(2 (1 + 3 x 0.72) / 5) = 1.124, 0.2 / 1.124 = 17.8 %, not steady.
    #[test]
    fn a_window_is_steady_when_its_halves_agree() {
        let (f, n, half, steps) = (10.0, 100.0, 200, 500);
        let omega = std::f64::consts::TAU * f;
        let window = |speed: &dyn Fn(f64, u64) -> f64| {
            let (mut halves, mut motion) = ([(0.0, 0.0); 2], (0.0, 0.0));
            for k in 0..steps {
                let t = (k + 1) as f64 / (f * n);
                let part = &mut halves[usize::from(k >= half)];
                (part.0, part.1) = (part.0 + speed(t, k) * (omega * t).sin(), part.1 + speed(t, k) * (omega * t).cos());
                motion = (motion.0 + speed(t, k), motion.1 + speed(t, k).powi(2));
            }
            window_response(halves, motion, half, steps).map(|(response, _)| response)
        };
        let near = |got: Option<(f64, f64)>, want: (f64, f64)| {
            got.is_some_and(|(a, b)| (a - want.0).abs() < 1e-9 && (b - want.1).abs() < 1e-9)
        };
        let steady = |t: f64, _| 3.0 * (omega * t).sin() + (omega * t).cos() + 0.5 * (3.0 * omega * t).sin();
        assert!(near(window(&steady), (3.0, 1.0)), "{:?}", window(&steady));
        let grown = |second: f64| move |t: f64, k: u64| if k < half { 1.0 } else { second } * (omega * t).sin();
        assert!(near(window(&grown(1.05)), (1.03, 0.0)), "{:?}", window(&grown(1.05)));
        assert!(window(&grown(1.2)).is_none());
    }

    /// A sweep at 1 uHz would run 10 periods of 1e6 s: refused before any step, whatever the sample time.
    #[test]
    fn a_sweep_of_endless_length_is_refused() {
        for steps in [sweep_steps, closed_loop_steps, loop_steps] {
            assert!(check_sweep_steps(&[1e-6], 62.5e-6, steps, SETTLE_S).is_err());
            assert!(check_sweep_steps(&[0.1, 1.0, 10.0, 1000.0], 62.5e-6, steps, SETTLE_S).is_ok());
        }
    }

    /// The cap counts the steps the sweeps run. a sweep from 100 to 1000 Hz with 20000 points (62.5 us):
    /// each frequency settles 0.3 s and measures 0.2 s in whole periods (5 at least, under 0.05 s at 100 Hz and up),
    /// 0.5 s = 8000 steps, 1.6e8 in all, 16 times the cap (the count of 8 periods a frequency had it at 1.0e7 and let it
    /// run, 103 s native). The closed loop: 0.6 s + 0.05 s = 10400 steps a frequency, the velocity loop 0.2 s + 0.05 s
    /// = 4000. A single 0.1 Hz: 5 + 5 periods of 10 s = 1.6e6 steps (closed loop 4 + 4 periods, 80.05 s, 1.2808e6;
    /// velocity loop 5 + 5, 1.6008e6): accepted.
    #[test]
    fn the_sweep_cap_counts_the_steps_the_sweep_runs() {
        let dt = 62.5e-6;
        let many = log_spaced(100.0, 1000.0, 20000);
        assert_eq!(sweep_steps(100.0, dt), (4800, 3200));
        assert_eq!(closed_loop_steps(100.0, dt), (4800, 4800));
        assert_eq!(loop_steps(100.0, dt), (1600, 1600));
        assert!(check_sweep_steps(&many, dt, sweep_steps, 0.0).is_err());
        assert!(check_sweep_steps(&many, dt, closed_loop_steps, SETTLE_S).is_err());
        assert!(check_sweep_steps(&many, dt, loop_steps, SETTLE_S).is_err());
        assert_eq!(sweep_steps(0.1, dt), (800_000, 800_000));
        assert_eq!(closed_loop_steps(0.1, dt), (640_000, 640_000));
        assert!(check_sweep_steps(&[0.1], dt, sweep_steps, 0.0).is_ok());
        assert!(check_sweep_steps(&[0.1], dt, closed_loop_steps, SETTLE_S).is_ok());
        assert!(check_sweep_steps(&[0.1], dt, loop_steps, SETTLE_S).is_ok());
    }
}
