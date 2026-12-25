//! The velocity loops: their response, their margins, and the hammering in the play of a gear.

use super::*;
use crate::loop_search::{Loop, Trace};
use crate::sim::Sim;
use sim_core::{Config, ConfigError, MachineEntry};

/// One point of the open-loop response of a motor's velocity loop (`velocity_loop_response`): the loop gain L
/// as a complex number (real, imaginary part) and the sensitivity |S| = |1 / (1 + L)| as measured. L is NaN where the
/// point is not a measurement of the linear loop: the torque limit was hit, or the loop moved on its own.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopPoint {
    pub frequency: f64,
    pub re: f64,
    pub im: f64,
    pub sensitivity: f64,
    /// The mechanics from the motor's air-gap torque to its speed in the same measurement, (real, imaginary part) in
    /// rad/s per N m: the plant the loop works on, without the current loop, filters and delays. NaN where L is.
    pub plant: [f64; 2],
}

/// The open-loop response of the velocity loop of one motor, measured on the closed loop as a drive's own
/// measurement function does: a sine torque d is added to what the loop asks for (u), before the limit, with the
/// machine holding its start pose. The torque that reaches the motor is e = u + d, the loop answers u = -L e, so
/// L = -U / E and S = E / D at the frequency. Everything between the two is in L: velocity filter, PI, torque
/// filter, delays, current loop, the elastic mechanics, and the position loop around it. Sampled at the velocity
/// cycle, over whole periods: at least 0.1 s to settle and 0.1 s to measure.
///
/// Measured with `effects.gearbox_efficiency` off: at standstill the efficiency's fade with the transmitted power
/// (`Gearbox::loss_factor`) would act as a large damper on the small-signal torque and hide the loop (a crane hoist read
/// no gain crossover); the small-signal loop is that of the lossless gearbox. So are, since they are on as shipped, the
/// gearbox's drag, its flanks' hysteresis and the shaft's breaking away: at rest they damp the test torque, not the moving
/// axis (the belt axis read 81.6 degrees of phase margin for 56.6). And with the motor encoders unrounded and
/// without noise (`Controller::unrounded_encoders`), their speed still the difference per cycle: above some 270 Hz the
/// test swing of a track of linear-motor movers is less than a count, and the rounding read its gain margin as 16.3 to
/// 32.9 dB, mover by mover as each stood in its count, where the loop has 16.96 to 17.29 dB (its force ripple's +-2 %).
pub fn velocity_loop_response(
    entry: &MachineEntry,
    cfg: &Config,
    motor: usize,
    frequencies: &[f64],
    amplitude: f64,
) -> Result<Vec<LoopPoint>, ConfigError> {
    check_frequencies(frequencies)?;
    check_sweep_steps(frequencies, crate::catalog::resolve(entry, cfg)?.positive("sim.dt_s")?, loop_steps, SETTLE_S)?;
    let cfg = &lossless(cfg)?;
    frequencies
        .iter()
        .map(|&frequency| loop_point(&mut settled(entry, cfg, 0)?.0, motor, frequency, amplitude))
        .collect()
}

/// The config a velocity loop is measured with (`velocity_loop_response`): what damps the loop only at rest is off.
pub(crate) fn lossless(cfg: &Config) -> Result<Config, ConfigError> {
    let mut lossless = cfg.clone();
    for effect in ["gearbox_efficiency", "gearbox_drag", "gearbox_lost_motion", "motor_stiction"] {
        if lossless.get(&format!("effects.{effect}")).is_ok() {
            lossless.set_text(&format!("effects.{effect} = false"))?;
        }
    }
    Ok(lossless)
}

/// One point of `velocity_loop_response`, measured on `sim` settled at its start pose.
pub(crate) fn loop_point(
    sim: &mut Sim,
    motor: usize,
    frequency: f64,
    amplitude: f64,
) -> Result<LoopPoint, ConfigError> {
    if motor >= sim.control.drives.len() {
        return Err(ConfigError::Invalid("motor".into()));
    }
    // The settling below starts from the rounded encoder's state and runs out its count's step.
    sim.control.unrounded_encoders();
    let every = (sim.control.drive_params().velocity_cycle / sim.dt).round() as u64;
    let (omega, t0) = (std::f64::consts::TAU * frequency, sim.time());
    let (settle_steps, measure_steps) = loop_steps(frequency, sim.dt);
    let total = settle_steps + measure_steps;
    let (mut u_ab, mut e_ab, mut samples) = ([0.0; 2], [0.0; 2], 0.0);
    let (mut torque_ab, mut speed_ab) = ([0.0; 2], [0.0; 2]);
    let (mut seen, mut limited, mut pos, mut speed) =
        (Vec::new(), false, vec![0.0; sim.control.drives.len()], vec![0.0; sim.control.drives.len()]);
    for step in 0..total {
        let due = sim.step.is_multiple_of(every);
        let (s, c) = (omega * (sim.time() - t0)).sin_cos();
        if due {
            sim.control.drives[motor].torque_injection = amplitude * s;
        }
        sim.step();
        if due {
            // What reaches the motor clipped by the torque limit is no longer the linear loop being measured.
            sim.machine.motor_state(&sim.state, &mut pos, &mut speed);
            let (p, drive) = (sim.control.drive_params_of(motor), &sim.control.drives[motor]);
            let (low, high) = p.torque_range_at(speed[motor], drive.max_voltage(p));
            let e = drive.torque_demand + drive.torque_injection;
            limited |= !(low < e && e < high);
            if step >= settle_steps {
                let u = drive.torque_demand;
                (u_ab[0], u_ab[1], e_ab[0], e_ab[1]) =
                    (u_ab[0] + u * s, u_ab[1] + u * c, e_ab[0] + e * s, e_ab[1] + e * c);
                samples += 1.0;
                seen.push((s, c, e));
                let (t, v) = (drive.torque, speed[motor]);
                (torque_ab[0], torque_ab[1], speed_ab[0], speed_ab[1]) =
                    (torque_ab[0] + t * s, torque_ab[1] + t * c, speed_ab[0] + v * s, speed_ab[1] + v * c);
            }
        }
    }
    // Phasors (sine part, cosine part) of u and e; L = -U / E.
    let (u, e) =
        ([2.0 * u_ab[0] / samples, 2.0 * u_ab[1] / samples], [2.0 * e_ab[0] / samples, 2.0 * e_ab[1] / samples]);
    // What of e is not the sine of the injection and not a constant: a loop that moves on its own (unstable, or in a
    // limit cycle) shows here. More of it than the injection itself, and the point is not a measurement of L.
    let mean = seen.iter().map(|(_, _, x)| x).sum::<f64>() / samples;
    let rest = (seen.iter().map(|(s, c, x)| (x - mean - e[0] * s - e[1] * c).powi(2)).sum::<f64>() / samples).sqrt();
    let e2 = e[0] * e[0] + e[1] * e[1];
    let (re, im) = if limited || !(rest < amplitude) {
        (f64::NAN, f64::NAN)
    } else {
        (-(u[0] * e[0] + u[1] * e[1]) / e2, -(u[1] * e[0] - u[0] * e[1]) / e2)
    };
    // Plant = speed / torque, phasors as (sine, cosine) parts; NaN with L.
    let (t, v) = (torque_ab, speed_ab);
    let t2 = (t[0] * t[0] + t[1] * t[1]) * if re.is_nan() { f64::NAN } else { 1.0 };
    let plant = [(v[0] * t[0] + v[1] * t[1]) / t2, (v[1] * t[0] - v[0] * t[1]) / t2];
    Ok(LoopPoint { frequency, re, im, sensitivity: e2.sqrt() / amplitude, plant })
}

/// What an open-loop response says about the stability of the loop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopMargins {
    /// The gain crossover (|L| = 1) with the smallest phase margin; NaN without one.
    pub crossover_hz: f64,
    /// The angle between L and -1 at that crossover (180 degrees plus the phase of L, the phase unwrapped along the
    /// frequency axis and taken between -270 and 90 degrees at the first point, by whole turns to between -180 and 180,
    /// either sign), the smallest over the crossovers; NaN without a crossover in the measured band (not measurable,
    /// not infinite: nothing is known beyond the band). Negative where L encircles -1 (`gain_margin_db` negative):
    /// the loop is unstable.
    pub phase_margin_deg: f64,
    /// By how much the gain may rise before L reaches -1, in dB, at the worst crossing of the negative real axis
    /// where the phase falls through -180 degrees and that a later rising crossing beyond -1 does not undo;
    /// infinite without one. Negative where |L| > 1 there: the loop encircles -1 and is unstable. A falling crossing
    /// beyond -1 that a rising one undoes (the integrators turn the phase past -180 degrees below the crossover and
    /// it comes back) is the conditionally stable kind: a gain that falls would be the danger there.
    pub gain_margin_db: f64,
    /// False when a point of the measurement was not valid (`LoopPoint` with NaN: the torque limit was hit or the
    /// loop moved on its own); the margins are then NaN, and a check fails.
    pub valid: bool,
    /// The highest sensitivity |S| measured, and where. 1 / |S| is the shortest distance of L from -1: |S| <= 2
    /// guarantees a gain margin of at least 6 dB and a phase margin of at least 29 degrees.
    pub peak_sensitivity: f64,
    pub peak_frequency_hz: f64,
    /// The loop hammers across its gearbox's play (`backlash_hammering`), which the response does not show; `None`
    /// from `loop_margins` alone, `velocity_loop_margins` runs the check.
    pub hammering: Option<Hammering>,
    /// With a gearbox's play in the loop: by how much the gain may rise before the loop hammers across it, in dB, the
    /// describing function's margin (`play_margin`). NaN without play acting on the loop and from `loop_margins` alone;
    /// negative: the loop crosses -1 at some amplitude of the swing across the play.
    pub play_margin_db: f64,
}

impl LoopMargins {
    /// A valid measurement, both margins positive (a phase margin that is NaN has no crossover to judge), and no
    /// hammering across a play: stable. The margin across the play (`play_margin_db`) is told, not judged: the time run
    /// is the verdict.
    pub fn stable(&self) -> bool {
        self.valid && !(self.phase_margin_deg <= 0.0) && self.gain_margin_db > 0.0 && self.hammering.is_none()
    }
}

/// Margins from an open-loop response, between neighbouring points interpolated linearly in log |L| and in the
/// unwrapped phase. Points too far apart (more than 180 degrees of phase between them) can miss a sharp resonance.
/// A point without a measurement (NaN) makes the margins not valid (and NaN).
pub fn loop_margins(points: &[LoopPoint]) -> LoopMargins {
    read_margins(points).0
}

/// `loop_margins`, and the points it was read between: the crossover's and the phase crossings' that set the margins (or
/// are left beyond -1), each as the index of the later of its two points.
pub(crate) fn read_margins(points: &[LoopPoint]) -> (LoopMargins, Vec<usize>) {
    let mut read = Vec::new();
    let measured = |p: &&LoopPoint| p.re.is_finite() && p.im.is_finite();
    let mut m = LoopMargins {
        crossover_hz: f64::NAN,
        phase_margin_deg: f64::NAN,
        gain_margin_db: f64::INFINITY,
        valid: points.iter().all(|p| measured(&p)),
        peak_sensitivity: 0.0,
        peak_frequency_hz: f64::NAN,
        hammering: None,
        play_margin_db: f64::NAN,
    };
    let points: Vec<&LoopPoint> = points.iter().filter(measured).collect();
    for p in &points {
        if p.sensitivity > m.peak_sensitivity {
            (m.peak_sensitivity, m.peak_frequency_hz) = (p.sensitivity, p.frequency);
        }
    }
    if !m.valid {
        (m.phase_margin_deg, m.gain_margin_db) = (f64::NAN, f64::NAN);
        return (m, read);
    }
    // Phase in degrees, unwrapped along the frequency axis, then shifted by whole turns (below).
    let mut phase: Vec<f64> = Vec::with_capacity(points.len());
    for p in &points {
        let raw = p.im.atan2(p.re).to_degrees();
        phase.push(phase.last().map_or(raw, |last| raw + 360.0 * ((last - raw) / 360.0).round()));
    }
    let gain: Vec<f64> = points.iter().map(|p| p.re.hypot(p.im).ln()).collect();
    // Gain crossovers: (segment, share of the way along it).
    let crossovers: Vec<(usize, f64)> = (1..points.len())
        .filter(|&i| gain[i - 1].signum() != gain[i].signum())
        .map(|i| (i, gain[i - 1] / (gain[i - 1] - gain[i])))
        .collect();
    // The turn is fixed by the phase at the first point, taken in (-270, 90] (a loop with up to three integrators, or
    // a lead, there). Not at the first crossover: one rising out of an anti-resonance has a phase lead above 0 (the
    // arm 2 of a five-bar laid flat, +8 degrees at 18 Hz) and turned every phase after it by -360 degrees.
    let shift = phase.first().map_or(0.0, |p| -360.0 * ((p - 90.0) / 360.0).ceil());
    phase.iter_mut().for_each(|p| *p += shift);
    // At each crossover the angle between L and -1, whichever way round: a resonance that lifts |L| over 1 after the
    // phase has passed -180 degrees inside the unit circle crosses it again with L away from -1 on the other side (the
    // linear motor axis's coupling at its damping's low bound: |L| 1.53 at 1482 Hz, the crossings at -233.4 and -333.7
    // degrees, 53.4 degrees from -1 at the nearer one, read as 180 - 333.7 = -153.7). Whether L encircles -1 is the
    // count below; it gives the margin its sign.
    for &(i, share) in &crossovers {
        let turned = 180.0 + phase[i - 1] + (phase[i] - phase[i - 1]) * share;
        let margin = (turned - 360.0 * ((turned - 180.0) / 360.0).ceil()).abs();
        if !(margin >= m.phase_margin_deg) {
            (m.phase_margin_deg, m.crossover_hz) =
                (margin, points[i - 1].frequency * (points[i].frequency / points[i - 1].frequency).powf(share));
            read = vec![i];
        }
    }
    // Crossings of the negative real axis (the phase through an odd multiple of -180 degrees), in frequency order,
    // from a phase of 0 at the gain of the first point: below the measured range each integrator has turned the
    // phase by -90 degrees from there (the small circle of the Nyquist contour around s = 0). Beyond -1 (|L| > 1) a
    // falling crossing is an encirclement of -1 and a later rising one beyond -1 undoes it (Nyquist: the loop is
    // stable when none is left). The gain margin is the worst falling crossing not undone: negative where |L| > 1.
    // A rising crossing beyond -1 with nothing to undo and the falling one beyond -1 that comes next, within 5 % of
    // its frequency (`PAIRED`), undo each other too: Nyquist's count is the net one (the servo loops' open loops are
    // stable), and the two are one wiggle of points that turned by half a turn from one to the next where |L| is far
    // over 1 (the arm's base turn in its gearbox's play at the upper bound rose at 14.28 Hz and fell at 14.32 Hz, at
    // |L| 65 and 35: -30.8 dB for a loop that runs quiet). Further apart, or with another crossing between them, the
    // fall counts (a rise left over is no encirclement).
    const PAIRED: f64 = 1.05;
    let (mut open, mut ahead, mut worst) = (Vec::new(), None::<f64>, (f64::INFINITY, 0));
    let samples: Vec<(f64, f64, f64)> = points
        .first()
        .map(|p| (p.frequency, 0.0, gain[0]))
        .into_iter()
        .chain(
            points
                .iter()
                .map(|p| p.frequency)
                .zip(phase.iter().copied().zip(gain.iter().copied()))
                .map(|(f, (p, g))| (f, p, g)),
        )
        .collect();
    // The window's index is that of its later point among `points` (the first starts at the phase of 0 put before them).
    for (i, w) in samples.windows(2).enumerate() {
        let ((_, pa, ga), (fb, pb, gb)) = (w[0], w[1]);
        let at = |level: f64| ga + (gb - ga) * (pa - level) / (pa - pb);
        let mut level = -180.0 + 360.0 * ((pa + 180.0) / 360.0).floor();
        while pb < level && level <= pa {
            let g = at(level);
            if g <= 0.0 {
                if -g < worst.0 {
                    worst = (-g, i);
                }
            } else if !ahead.is_some_and(|rise| fb <= rise * PAIRED) {
                open.push((g, i));
            }
            ahead = None;
            level -= 360.0;
        }
        level += 360.0;
        while pa < level && level <= pb {
            ahead = (at(level) > 0.0 && open.pop().is_none()).then_some(fb);
            level += 360.0;
        }
    }
    m.gain_margin_db = open.iter().fold(worst.0, |w, (g, _)| w.min(-g)) * 20.0 / std::f64::consts::LN_10;
    if m.gain_margin_db < 0.0 {
        m.phase_margin_deg = -m.phase_margin_deg;
    }
    read.extend(open.iter().map(|(_, i)| *i).chain((worst.0 < f64::INFINITY).then_some(worst.1)));
    (m, read)
}

/// The lowest frequency `velocity_loop_responses` follows a loop down to when its gain crossover lies below
/// `loop_frequencies` (a loop with less band than this is no servo loop to judge).
pub const LOOP_FLOOR_HZ: f64 = 1.0;

/// Frequencies of the velocity-loop measurement of `velocity_loop_margins`: 10 Hz to
/// a quarter of the velocity loop's sampling rate (2 kHz at 125 us; above it a period has fewer than four samples), 60 points.
pub fn loop_frequencies(cfg: &Config) -> Result<Vec<f64>, ConfigError> {
    Ok(log_spaced(10.0, 0.25 / cfg.positive("drive.velocity_cycle_s")?, 60))
}

/// The amplitude of the test torque: a tenth of the rated torque of the motor `id` (its own `[drive.<id>]`, not the
/// shared one).
pub fn loop_amplitude(entry: &MachineEntry, cfg: &Config, id: &str) -> Result<f64, ConfigError> {
    let own = crate::catalog::motor_config(&crate::catalog::resolve(entry, cfg)?, id)?;
    Ok(0.1 * own.positive("drive.rated_torque_nm")?)
}

/// Where neighbouring points of a response differ by more than this turn (degrees) or this change of magnitude (dB),
/// a sharp resonance may lie between them: `refinement` measures their middle too. A first-order lag turns by at
/// most 5 degrees between two of the 60 points of `loop_frequencies` (9.4 % apart), the velocity loop's delays by
/// about 17 degrees at 2 kHz; a resonance with 1 % damping turns by 180 degrees within 2 % of its frequency.
pub const REFINE_TURN_DEG: f64 = 30.0;
pub const REFINE_GAIN_DB: f64 = 3.0;
/// Points closer than this ratio of frequencies are not split again (0.1 %, a twentieth of the half-power width of a
/// mode with 1 % damping).
pub const REFINE_CLOSEST: f64 = 1.001;
/// At most this many rounds of splitting: 9.4 % halved eight times is 0.04 %.
pub const REFINE_ROUNDS: usize = 8;

/// The frequencies to measure next between neighbours of a response, `points` (frequency, complex value) in
/// frequency order: the geometric middle of each two that differ by more than `REFINE_TURN_DEG` or `REFINE_GAIN_DB`
/// and are further apart than `REFINE_CLOSEST`. Points with a value that is not a number are not split.
pub fn refinement(points: &[(f64, [f64; 2])]) -> Vec<f64> {
    points
        .windows(2)
        .filter_map(|w| {
            let ((fa, a), (fb, b)) = (w[0], w[1]);
            // The turn is the angle of b / a, the change of magnitude that of |b| / |a|.
            let turn = (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]).to_degrees().abs();
            let change = 20.0 * (b[0].hypot(b[1]) / a[0].hypot(a[1])).log10().abs();
            ((turn > REFINE_TURN_DEG || change > REFINE_GAIN_DB) && fb / fa > REFINE_CLOSEST).then(|| (fa * fb).sqrt())
        })
        .collect()
}

/// Per config of `configs` (of the same machine) per motor the open-loop response of its velocity loop
/// (`velocity_loop_response`), in frequency order: at `loop_frequencies` and the machine's resonances (`Machine::modes`
/// of the first config) at the config's own start pose, below the band down to the gain crossover where it lies there (to
/// `LOOP_FLOOR_HZ`), and where the loop gain or the plant changes fast between two points at
/// their middle (`refinement`), in up to `REFINE_ROUNDS` rounds. Every point is measured on a simulation of its own:
/// they share the processors. `progress` counts them and can stop the measurement.
pub fn velocity_loop_responses(
    entry: &MachineEntry,
    configs: &[Config],
    progress: &Progress,
) -> Result<Vec<Vec<Vec<LoopPoint>>>, ConfigError> {
    use std::sync::atomic::Ordering::Relaxed;
    let first = &crate::catalog::resolve(entry, configs.first().ok_or_else(|| ConfigError::Invalid("config".into()))?)?;
    let frequencies = loop_frequencies(first)?;
    let spacing = frequencies[1] / frequencies[0];
    let machine = (entry.build)(first)?;
    let amplitudes =
        machine.motors().iter().map(|m| loop_amplitude(entry, first, m.id)).collect::<Result<Vec<_>, _>>()?;
    let range = frequencies[0]..=frequencies[frequencies.len() - 1];
    // Each config at its own start pose (`velocity_loop_margins` measures several poses): its modes there.
    let mut own: Vec<Vec<f64>> = Vec::with_capacity(configs.len());
    for cfg in configs {
        // A run without the payload (`margin_payloads`) has the modes of the machine without it.
        let modes = if cfg.bool("effects.payload").ok() == first.bool("effects.payload").ok() {
            machine.modes(&cfg.f64s("start.pose")?)
        } else {
            (entry.build)(&crate::catalog::resolve(entry, cfg)?)?.modes(&cfg.f64s("start.pose")?)
        };
        own.push(frequencies.iter().copied().chain(modes.iter().map(|m| m.hz).filter(|f| range.contains(f))).collect());
    }
    let motors = machine.motors().len();
    // Each run settled once, each point started from a copy of it (`Sim::snapshot`): the same start, bit for bit, as
    // settling it anew, without the settling's share of the sweep's time.
    let lossless = configs.iter().map(lossless).collect::<Result<Vec<_>, _>>()?;
    let starts = on_all_cores(configs.len(), |run| settled(entry, &lossless[run], 0).map(|(sim, _)| sim.snapshot()))
        .into_iter()
        .collect::<Result<Vec<_>, _>>()?;
    // Run inside a job whose progress this is, `on_all_cores` counts the points already: not twice. (Its cancel
    // unwind then ends the call as `Cancelled` instead of the `CANCELLED` error.)
    let counted = current_job().is_some_and(|job| std::ptr::eq(&*job, progress));
    let measure = |jobs: &[(usize, usize, f64)]| -> Result<Vec<LoopPoint>, ConfigError> {
        if !counted {
            progress.total.fetch_add(jobs.len(), Relaxed);
        }
        on_all_cores(jobs.len(), |j| {
            if progress.cancel.load(Relaxed) {
                return Err(ConfigError::Invalid(CANCELLED.into()));
            }
            let (run, motor, frequency) = jobs[j];
            check_frequencies(&[frequency])?;
            let mut sim = Sim::new(entry, &lossless[run])?;
            sim.restore(&starts[run])?;
            let point = loop_point(&mut sim, motor, frequency, amplitudes[motor]);
            if !counted {
                progress.done.fetch_add(1, Relaxed);
            }
            point
        })
        .into_iter()
        .collect()
    };
    let mut curves = vec![vec![Vec::<LoopPoint>::new(); motors]; configs.len()];
    let mut jobs = Vec::new();
    for run in 0..configs.len() {
        for motor in 0..motors {
            jobs.extend(own[run].iter().map(|&f| (run, motor, f)));
        }
    }
    for round in 0..=REFINE_ROUNDS {
        for (&(run, motor, _), point) in jobs.iter().zip(measure(&jobs)?) {
            curves[run][motor].push(point);
        }
        // Below the band, once: where |L| < 1 at the lowest point the integrators put the gain crossover lower, and
        // the loop is followed down by the band's own spacing (its points stay where they were) until |L| > 1 or
        // `LOOP_FLOOR_HZ`. A loop with its crossover in the band is measured as before.
        if round == 0 {
            loop {
                jobs.clear();
                for (run, per_motor) in curves.iter().enumerate() {
                    for (motor, curve) in per_motor.iter().enumerate() {
                        let low = curve.iter().min_by(|a, b| a.frequency.total_cmp(&b.frequency)).unwrap();
                        if low.re.hypot(low.im) < 1.0 && low.frequency / spacing >= LOOP_FLOOR_HZ {
                            jobs.push((run, motor, low.frequency / spacing));
                        }
                    }
                }
                if jobs.is_empty() {
                    break;
                }
                for (&(run, motor, _), point) in jobs.iter().zip(measure(&jobs)?) {
                    curves[run][motor].push(point);
                }
            }
        }
        jobs.clear();
        for (run, per_motor) in curves.iter_mut().enumerate() {
            for (motor, curve) in per_motor.iter_mut().enumerate() {
                curve.sort_by(|a, b| a.frequency.total_cmp(&b.frequency));
                if round < REFINE_ROUNDS {
                    let of = |value: fn(&LoopPoint) -> [f64; 2]| {
                        refinement(&curve.iter().map(|p| (p.frequency, value(p))).collect::<Vec<_>>())
                    };
                    let mut more = of(|p| [p.re, p.im]);
                    more.extend(of(|p| p.plant));
                    more.sort_by(f64::total_cmp);
                    more.dedup();
                    jobs.extend(more.into_iter().map(|f| (run, motor, f)));
                }
            }
        }
        if jobs.is_empty() {
            break;
        }
    }
    Ok(curves)
}

/// The poses the loops are judged at (`velocity_loop_margins`, `backlash_hammering`): the start pose first, then each
/// other pose the cycle stops at (the targets of `cycle.segment`), once each; a pose the cycle reaches with the payload
/// on and with it off is listed once for each (`margin_payloads`). The start pose alone without a cycle.
pub fn margin_poses(cfg: &Config) -> Result<Vec<Vec<f64>>, ConfigError> {
    Ok(margin_states(cfg)?.into_iter().map(|(pose, _)| pose).collect())
}

/// Whether the payload is on at each pose of `margin_poses`: on at the start (the controller starts with it attached),
/// then as the segment that arrives there has it (`payload` is the gripper's state once the segment has arrived). All on
/// where the machine has no payload (`effects.payload` off), which changes nothing in it.
pub fn margin_payloads(cfg: &Config) -> Result<Vec<bool>, ConfigError> {
    Ok(margin_states(cfg)?.into_iter().map(|(_, payload)| payload).collect())
}

fn margin_states(cfg: &Config) -> Result<Vec<(Vec<f64>, bool)>, ConfigError> {
    let mut states = vec![(cfg.f64s("start.pose")?, true)];
    let has_payload = cfg.bool("effects.payload").unwrap_or(false);
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
    for segment in cfg.array("cycle.segment").into_iter().flatten() {
        let target: Vec<f64> =
            segment.get("target").and_then(|t| t.as_array()).into_iter().flatten().filter_map(number).collect();
        let payload = !has_payload || segment.get("payload").and_then(|p| p.as_bool()).unwrap_or(true);
        let state = (target, payload);
        if state.0.len() == states[0].0.len() && !states.contains(&state) {
            states.push(state);
        }
    }
    Ok(states)
}

/// `cfg` with the machine starting at `pose`, with the payload gone (`effects.payload` off: its mass is 0) where it is
/// not `payload`.
pub(crate) fn at_pose(cfg: &Config, pose: &[f64], payload: bool) -> Result<Config, ConfigError> {
    let mut at = cfg.clone();
    at.set_text(&format!("start.pose = {pose:?}"))?;
    if !payload {
        at.set_text("effects.payload = false")?;
    }
    Ok(at)
}

/// The margins of every motor's velocity loop for the config as it is, at each pose of `margin_poses` (the start pose
/// first) in the payload state the cycle has there (`margin_payloads`), and with each value of `bounds` at its low and at
/// its high bound, one at a time (as `verdict_bands`), at the start pose: per run its name ("" for the config as it is,
/// "start.pose=[x y ...]" at another pose, with " effects.payload=false" where the payload is off there, "path=value"
/// otherwise) and the margins per motor, read where the refined responses of `velocity_loop_responses` have them
/// (`loop_search`). A hammering's `pose` is the run's.
pub fn velocity_loop_margins(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
) -> Result<Vec<(String, Vec<LoopMargins>)>, ConfigError> {
    margins_of(entry, cfg, bounds, true)
}

/// `velocity_loop_margins` without the margin across the play (`play_margin_db` NaN), which is told and not judged and
/// takes a second response of each loop with a play, measured whole: for what judges `LoopMargins::stable` and the two
/// margins alone.
pub fn judged_loop_margins(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
) -> Result<Vec<(String, Vec<LoopMargins>)>, ConfigError> {
    margins_of(entry, cfg, bounds, false)
}

fn margins_of(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
    told: bool,
) -> Result<Vec<(String, Vec<LoopMargins>)>, ConfigError> {
    let resolved = &crate::catalog::resolve(entry, cfg)?;
    let (bounds, cfg) = (&followed(cfg, resolved, bounds), resolved);
    let mut runs = vec![(String::new(), cfg.clone())];
    let (poses, payloads) = (margin_poses(cfg)?, margin_payloads(cfg)?);
    for (pose, &payload) in poses.iter().zip(&payloads).skip(1) {
        let text: Vec<String> = pose.iter().map(|x| format!("{x}")).collect();
        let off = if payload { "" } else { " effects.payload=false" };
        runs.push((format!("start.pose=[{}]{off}", text.join(" ")), at_pose(cfg, pose, payload)?));
    }
    for (path, low, high) in bounds {
        for value in [low, high] {
            let mut changed = cfg.clone();
            set_bounded(&mut changed, path, *value)?;
            runs.push((format!("{path}={value:?}"), changed));
        }
    }
    let mut configs: Vec<Config> = runs.iter().map(|(_, c)| c.clone()).collect();
    // With the play: each run once more with the flanks held together, for the margin across the play.
    let count = configs.len();
    let play = cfg.bool("effects.gearbox_backlash").unwrap_or(false);
    let told = told && play;
    if told {
        for run in 0..count {
            let mut closed = configs[run].clone();
            closed.set_text("effects.gearbox_backlash = false")?;
            configs.push(closed);
        }
    }
    let first = &configs[0];
    let frequencies = loop_frequencies(first)?;
    let spacing = frequencies[1] / frequencies[0];
    // The modes of the config as it is at each run's pose, which `velocity_loop_responses` takes for every run.
    let machine = (entry.build)(first)?;
    let nominal = configs
        .iter()
        .map(|c| Ok(machine.modes(&c.f64s("start.pose")?).iter().map(|m| m.hz).collect()))
        .collect::<Result<Vec<Vec<f64>>, ConfigError>>()?;
    let range = frequencies[0]..=frequencies[frequencies.len() - 1];
    let configs = configs.iter().map(lossless).collect::<Result<Vec<_>, _>>()?;
    // Per config, settled at its start pose: the frequencies to begin with (`velocity_loop_responses`), and per motor
    // how its loop answers a sweep and whether it hammers.
    struct Start {
        settled: crate::sim::Snapshot,
        band: Vec<f64>,
        traces: Vec<Trace>,
        hammering: Vec<Option<Hammering>>,
        amplitudes: Vec<f64>,
    }
    let starts = on_all_cores(configs.len(), |c| -> Result<Start, ConfigError> {
        let cfg = &configs[c];
        let (mut sim, _) = settled(entry, cfg, 0)?;
        let own = sim.machine.modes(&cfg.f64s("start.pose")?);
        let modes = own.iter().map(|m| m.hz).chain(nominal[c].iter().copied()).filter(|f| range.contains(f));
        let mut band: Vec<f64> = frequencies.iter().copied().chain(modes).collect();
        band.sort_by(f64::total_cmp);
        band.dedup();
        let ids: Vec<&str> = sim.machine.motors().iter().map(|m| m.id).collect();
        let amplitudes = ids.iter().map(|id| loop_amplitude(entry, cfg, id)).collect::<Result<Vec<_>, _>>()?;
        let (settled, mut traces, mut hammering) = (sim.snapshot(), Vec::new(), Vec::new());
        for (motor, &amplitude) in amplitudes.iter().enumerate() {
            check_cancelled();
            sim.restore(&settled)?;
            traces.push(Trace::record(&mut sim, motor, amplitude));
            if play && c < count {
                sim.restore(&settled)?;
                hammering.push(hammering_from(&mut sim, entry, cfg, motor)?);
            }
        }
        Ok(Start { settled, band, traces, hammering, amplitudes })
    })
    .into_iter()
    .collect::<Result<Vec<_>, _>>()?;
    // Loops that answer alike are measured once: each (run, motor) with the first one like it.
    let motors = starts[0].traces.len();
    let same = |a: usize, b: usize| {
        let of = |j: usize, c: usize| &starts[c + j / motors].traces[j % motors];
        of(a, 0).same(of(b, 0)) && (!told || of(a, count).same(of(b, count)))
    };
    let (mut distinct, mut as_measured): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
    for j in 0..count * motors {
        as_measured.push(distinct.iter().position(|&d| same(d, j)).unwrap_or(distinct.len()));
        if as_measured[j] == distinct.len() {
            distinct.push(j);
        }
    }
    // The config as it is first: what the estimates of its loops were off by serves the other runs.
    let measure = |d: usize, known: &[Vec<LoopPoint>]| -> Result<(LoopMargins, Vec<LoopPoint>), ConfigError> {
        let (run, motor) = (distinct[d] / motors, distinct[d] % motors);
        let known =
            known.get(as_measured[motor]).map(|points| (&starts[0].traces[distinct[as_measured[motor]]], &points[..]));
        let start = &starts[run];
        let of = |c: usize| -> Result<Loop, ConfigError> {
            Ok(Loop {
                sim: Sim::new(entry, &configs[c])?,
                start: &starts[c].settled,
                motor,
                amplitude: start.amplitudes[motor],
                band: &starts[c].band,
                spacing,
                measured: Vec::new(),
            })
        };
        let mut lp = of(run)?;
        let points = lp.response(&start.traces[motor], known)?;
        let deciding = lp.measured.clone();
        let play_margin_db = if told {
            let held = &starts[count + run].traces[motor];
            across_the_play(&mut lp, &mut of(count + run)?, [&start.traces[motor], held])?
        } else {
            f64::NAN
        };
        Ok((LoopMargins { play_margin_db, ..loop_margins(&points) }, deciding))
    };
    let own = distinct.partition_point(|&j| j < motors);
    let mut measured = on_all_cores(own, |d| measure(d, &[])).into_iter().collect::<Result<Vec<_>, _>>()?;
    let known: Vec<Vec<LoopPoint>> = measured.iter().map(|(_, points)| points.clone()).collect();
    for m in on_all_cores(distinct.len() - own, |d| measure(own + d, &known)) {
        measured.push(m?);
    }
    Ok(runs
        .into_iter()
        .enumerate()
        .map(|(run, (name, _))| {
            let pose = if run < poses.len() { run } else { 0 };
            let margins = (0..motors).map(|motor| LoopMargins {
                hammering: starts[run].hammering.get(motor).copied().flatten().map(|h| Hammering { pose, ..h }),
                ..measured[as_measured[run * motors + motor]].0
            });
            (name, margins.collect())
        })
        .collect())
}

/// `play_margin` of a loop with the play (`play`, as far as its margins took it) and with the flanks held together
/// (`closed`). Both are measured whole only where a few of the points or the sweep say that the play acts on the loop.
fn across_the_play(play: &mut Loop, closed: &mut Loop, traces: [&Trace; 2]) -> Result<f64, ConfigError> {
    const FEW: usize = 6;
    let mut few = Vec::new();
    for p in play.measured.iter().step_by(play.measured.len().div_ceil(FEW)) {
        few.push(closed.measure(p.frequency)?);
    }
    if alike(&play.measured, &few) && traces[0].within(traces[1], 1e-3) {
        return Ok(f64::NAN);
    }
    let whole = play.full()?;
    Ok(least_over_the_swing(&whole[whole.len() / 2..], &closed.full()?))
}

/// The describing function's gain margin of a velocity loop across its gearbox's play, dB, from the loop measured with
/// the play (`play`: small signals, the rotor swinging inside it) and with the flanks held together (`closed`, the
/// config with `effects.gearbox_backlash` off). Two things in the loop depend on the swing's amplitude A. Across the
/// play the flanks pass their spring's and their damper's force only while in contact (`Gearbox::torque`): over a swing
/// about it the first harmonic of both is kappa(A) = 1 - (2 / pi) (asin(b / A) + (b / A) sqrt(1 - (b / A)^2)) of the
/// gear's impedance y (b the half play), 0 inside the play, 1 far beyond it. And the friction on the rotor (its seals,
/// the gearbox's drag, the mesh), which damps the small-signal measurement (Re(1/P) some 0.2 N m s/rad on the five-bar's
/// tool turn, three times its J w at 650 Hz), is a Coulomb force whose first harmonic, 4 F / (pi A w), fades as the
/// swing grows. The margin is taken with it faded: the rotor alone, J_m s (J_m the median of Im(1/P) / w over the upper
/// half of the play's band), on kappa y to the load J_L (J_m + J_L from the closed plant at its lowest frequency),
/// 1 / P(kappa) = J_m s + kappa y J_L s / (kappa y + J_L s), y at each frequency from the closed plant (which so holds
/// the friction's small-signal share, scaled with kappa), and the rest of the loop, C = L / P, from the closed
/// measurement. The least gain margin (`loop_margins`) of L(kappa) = C P(kappa) over kappa from 1e-3 to 1 (301 values,
/// log spaced), each on 3000 frequencies over the band (C's log gain and unwrapped phase and y interpolated in log f).
/// A swing that the friction still damps is quieter: the five-bar's tool turn reads -3.07 dB at 0.08 N m s/rad, so it
/// would hammer from 0.0562, where the time run (`backlash_hammering`, bisected) hammers from 0.0782 with its friction
/// and from 0.0478 with it off (the impacts' harmonics and the damper that cannot pull, which the first harmonic leaves
/// out). NaN where the play does not change the loop (none on that motor: the two measurements within 1e-3 at every
/// common frequency), where a measurement is not valid, or the inertias do not come out positive.
pub fn play_margin(play: &[LoopPoint], closed: &[LoopPoint]) -> f64 {
    if alike(play, closed) { f64::NAN } else { least_over_the_swing(&play[play.len() / 2..], closed) }
}

/// `play_margin` where the play acts, the rotor's inertia read from `upper`: the play's points in the upper half of the band.
fn least_over_the_swing(upper: &[LoopPoint], closed: &[LoopPoint]) -> f64 {
    type Cx = [f64; 2];
    let mul = |a: Cx, b: Cx| [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
    let div = |a: Cx, b: Cx| {
        let n = b[0] * b[0] + b[1] * b[1];
        [(a[0] * b[0] + a[1] * b[1]) / n, (a[1] * b[0] - a[0] * b[1]) / n]
    };
    let add = |a: Cx, b: Cx| [a[0] + b[0], a[1] + b[1]];
    let sub = |a: Cx, b: Cx| [a[0] - b[0], a[1] - b[1]];
    let valid = |p: &LoopPoint| [p.re, p.im, p.plant[0], p.plant[1]].iter().all(|x| x.is_finite());
    if upper.is_empty() || closed.len() < 2 || !upper.iter().chain(closed).all(valid) {
        return f64::NAN;
    }
    let tau = std::f64::consts::TAU;
    let s = |f: f64| [0.0, tau * f];
    // The impedance 1 / P = J s of an inertia: J = Im(1 / P) / w.
    let inertia = |p: &LoopPoint| div([1.0, 0.0], p.plant)[1] / (tau * p.frequency);
    let mut upper: Vec<f64> = upper.iter().map(inertia).collect();
    upper.sort_by(f64::total_cmp);
    let rotor = upper[upper.len() / 2];
    let load = inertia(closed.iter().min_by(|a, b| a.frequency.total_cmp(&b.frequency)).unwrap()) - rotor;
    if !(rotor > 0.0 && load > 0.0) {
        return f64::NAN;
    }
    // Per measured frequency: ln f, C's ln gain and unwrapped phase, and y.
    let mut rows: Vec<(f64, f64, f64, Cx)> = Vec::with_capacity(closed.len());
    for p in closed {
        let (sv, plant) = (s(p.frequency), p.plant);
        let c = div([p.re, p.im], plant);
        let ls = mul([load, 0.0], sv);
        let load_side = sub(div([1.0, 0.0], plant), mul([rotor, 0.0], sv));
        let y = div(mul(load_side, ls), sub(ls, load_side));
        let raw = c[1].atan2(c[0]);
        let phase = rows.last().map_or(raw, |r| raw + tau * ((r.2 - raw) / tau).round());
        rows.push((p.frequency.ln(), c[0].hypot(c[1]).ln(), phase, y));
    }
    let (low, high) = (rows[0].0, rows[rows.len() - 1].0);
    const FINE: usize = 3000;
    let fine: Vec<(f64, Cx, Cx)> = (0..FINE)
        .map(|i| {
            let x = low + (high - low) * i as f64 / (FINE - 1) as f64;
            let k = rows.partition_point(|r| r.0 <= x).clamp(1, rows.len() - 1);
            let (a, b) = (&rows[k - 1], &rows[k]);
            let t = if b.0 > a.0 { ((x - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) } else { 0.0 };
            let (gain, phase) = ((a.1 + (b.1 - a.1) * t).exp(), a.2 + (b.2 - a.2) * t);
            (x.exp(), [gain * phase.cos(), gain * phase.sin()], add(a.3, mul([t, 0.0], sub(b.3, a.3))))
        })
        .collect();
    (0..=300)
        .map(|j| {
            let kappa = 10f64.powf(-3.0 + 3.0 * j as f64 / 300.0);
            let points: Vec<LoopPoint> = fine
                .iter()
                .map(|&(f, c, y)| {
                    let (sv, ky) = (s(f), mul([kappa, 0.0], y));
                    let ls = mul([load, 0.0], sv);
                    let impedance = add(mul([rotor, 0.0], sv), div(mul(ky, ls), add(ky, ls)));
                    let plant = div([1.0, 0.0], impedance);
                    let l = mul(c, plant);
                    LoopPoint { frequency: f, re: l[0], im: l[1], sensitivity: 1.0 / (1.0 + l[0]).hypot(l[1]), plant }
                })
                .collect();
            loop_margins(&points).gain_margin_db
        })
        .fold(f64::INFINITY, f64::min)
}

/// The play does not change the loop: the two responses of `play_margin` within 1e-3 at every common frequency.
fn alike(play: &[LoopPoint], closed: &[LoopPoint]) -> bool {
    closed.iter().all(|c| {
        play.iter()
            .find(|p| p.frequency == c.frequency)
            .is_none_or(|p| (p.re - c.re).hypot(p.im - c.im) <= 1e-3 * c.re.hypot(c.im))
    })
}

/// A velocity loop that keeps oscillating on its own across a gearbox's play after a kick at rest
/// (`backlash_hammering`): the frequency, the peak of the torque the loop asks for about its mean (N m), and the pose
/// it hammers at, an index into `margin_poses` (0 the start pose).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hammering {
    pub frequency_hz: f64,
    pub torque_nm: f64,
    pub pose: usize,
}

/// How long `backlash_hammering` sweeps, and the windows it watches the loop in afterwards.
pub const HAMMER_SWEEP_S: f64 = 0.2;
pub const HAMMER_WINDOW_S: f64 = 0.1;

/// The phase at `t` of a sweep from 10 Hz to `top` Hz in `seconds`, its frequency rising logarithmically: the integral
/// of f0 e^(k t / T).
pub(crate) fn sweep_phase(t: f64, seconds: f64, top: f64) -> f64 {
    let (f0, k) = (10.0, (top / 10.0).ln());
    std::f64::consts::TAU * f0 * seconds / k * ((k * t / seconds).exp() - 1.0)
}

/// The torque one motor's loop asks for after a sweep at rest: a sine of `amplitude` (N m) added to it as the margin
/// measurement adds its own, its frequency rising logarithmically over `loop_frequencies`' band (10 Hz to a quarter of
/// the velocity loop's rate) in `HAMMER_SWEEP_S`, then taken off. Per window of `HAMMER_WINDOW_S` after it (three):
/// the RMS about the window's mean, the number of times the torque crosses that mean, and its peak about it.
fn after_a_sweep(sim: &mut Sim, motor: usize, amplitude: f64) -> [(f64, usize, f64); 3] {
    let every = (sim.control.drive_params().velocity_cycle / sim.dt).round() as u64;
    let f1 = 0.25 / sim.control.drive_params().velocity_cycle;
    let t0 = sim.time();
    let mut windows: [Vec<f64>; 3] = Default::default();
    loop {
        let t = sim.time() - t0;
        let window = ((t - HAMMER_SWEEP_S) / HAMMER_WINDOW_S).floor();
        if window >= 3.0 {
            break;
        }
        let due = sim.step.is_multiple_of(every);
        if due {
            let phase = sweep_phase(t, HAMMER_SWEEP_S, f1);
            sim.control.drives[motor].torque_injection = if t < HAMMER_SWEEP_S { amplitude * phase.sin() } else { 0.0 };
        }
        sim.step();
        if due && window >= 0.0 {
            windows[window as usize].push(sim.control.drives[motor].torque_demand);
        }
    }
    windows.map(|seen| {
        let mean = seen.iter().sum::<f64>() / seen.len() as f64;
        let rms = (seen.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / seen.len() as f64).sqrt();
        let crossings = seen.windows(2).filter(|w| (w[0] > mean) != (w[1] > mean)).count();
        (rms, crossings, seen.iter().map(|x| (x - mean).abs()).fold(0.0, f64::max))
    })
}

/// Whether the velocity loop of `motor` hammers across its gearbox's play: a time run, as the small-signal measurement
/// (`velocity_loop_response`) cannot tell. Inside the play the measurement sees the rotor alone; a loop that is stable
/// there can still be unstable with the flanks in contact, and then the rotor swings from flank to flank in a limit
/// cycle (the describing function of the play rises from 0 with the rotor inside it to the flanks' stiffness with it far
/// beyond, so the loop crosses -1 at some amplitude). The motor's rated torque, swept over the band at rest
/// (`after_a_sweep`), takes the rotor across the play at each frequency in turn. The loop hammers where, 0.1 to 0.3 s
/// after the sweep, the torque it asks for still swings by more in RMS than the margin measurement's test torque
/// (`loop_amplitude`, beyond which `loop_point` says a loop moves on its own) and has not fallen to half from the
/// one window to the next, and where the same run with `effects.gearbox_backlash` off is quiet (otherwise the play is
/// not the cause). A swing below the sweep's 10 Hz is none: a window holds less than a period of it, which tells no
/// decay (a belt conveyor without friction, its belt at its softest, rings down at 6 Hz by a sixth a period). On the
/// measurement's config (`lossless`), at each pose of `margin_poses`: where it hammers at several, the one with the
/// largest peak of the torque. `None` without the play.
pub fn backlash_hammering(entry: &MachineEntry, cfg: &Config, motor: usize) -> Result<Option<Hammering>, ConfigError> {
    let (poses, payloads) = (margin_poses(cfg)?, margin_payloads(cfg)?);
    let found = on_all_cores(poses.len(), |k| hammering_at(entry, &at_pose(cfg, &poses[k], payloads[k])?, motor));
    let mut worst: Option<Hammering> = None;
    for (pose, h) in found.into_iter().enumerate() {
        if let Some(h) = h?
            && worst.is_none_or(|w| h.torque_nm > w.torque_nm)
        {
            worst = Some(Hammering { pose, ..h });
        }
    }
    Ok(worst)
}

/// `backlash_hammering` at the config's start pose alone.
fn hammering_at(entry: &MachineEntry, cfg: &Config, motor: usize) -> Result<Option<Hammering>, ConfigError> {
    if !cfg.bool("effects.gearbox_backlash").unwrap_or(false) {
        return Ok(None);
    }
    let cfg = lossless(&crate::catalog::resolve(entry, cfg)?)?;
    hammering_from(&mut settled(entry, &cfg, 0)?.0, entry, &cfg, motor)
}

/// `hammering_at` on `sim`, settled at its start pose, of the config `cfg` (`lossless`) with the play.
fn hammering_from(
    sim: &mut Sim,
    entry: &MachineEntry,
    cfg: &Config,
    motor: usize,
) -> Result<Option<Hammering>, ConfigError> {
    let run = |sim: &mut Sim, cfg: &Config| -> Result<_, ConfigError> {
        let id = sim.machine.motors().get(motor).ok_or_else(|| ConfigError::Invalid("motor".into()))?.id;
        let rated = 10.0 * loop_amplitude(entry, cfg, id)?;
        let windows @ [_, early, late] = after_a_sweep(sim, motor, rated);
        let fast = windows.iter().map(|w| w.1).sum::<usize>() as f64 >= 2.0 * 10.0 * 3.0 * HAMMER_WINDOW_S;
        Ok((fast && early.0 > 0.1 * rated && late.0 > 0.1 * rated && late.0 > 0.5 * early.0).then_some(late))
    };
    let Some((_, crossings, peak)) = run(sim, cfg)? else { return Ok(None) };
    let mut without = cfg.clone();
    without.set_text("effects.gearbox_backlash = false")?;
    if run(&mut settled(entry, &without, 0)?.0, &without)?.is_some() {
        return Ok(None);
    }
    Ok(Some(Hammering { frequency_hz: crossings as f64 / (2.0 * HAMMER_WINDOW_S), torque_nm: peak, pose: 0 }))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The refinement finds a sharp resonance that the 60 points of the loop measurement miss. Two masses on a spring,
    /// the motor's J1 = 1e-4 kg m², the load's J2 = 3e-4 kg m², k = 300 N m/rad, a damper c = 0.003 N m s/rad between
    /// them. The motor's speed per torque: P(s) = (J2 s² + c s + k) / (s (J1 J2 s² + c (J1 + J2) s + k (J1 + J2))).
    /// Anti-resonance sqrt(k / J2) = 1000 rad/s = 159.155 Hz; resonance sqrt(k (J1 + J2) / (J1 J2)) = sqrt(4e6) =
    /// 2000 rad/s = 318.310 Hz, damping ratio c (J1 + J2) / (J1 J2) / (2 * 2000) = 40 / 4000 = 0.01. At s = j2000 the
    /// numerator is -1200 + 300 + j6 = -900 + j6, the denominator j2000 (-0.12 + j0.0024 + 0.12) = -4.8: |P| = 900.02 /
    /// 4.8 = 187.50 rad/s per N m, 150 times the rigid 1 / ((J1 + J2) 2000) = 1.25. The 60 points from 10 to 2000 Hz
    /// lie 9.4 % apart, the nearest to the resonance at 303.5 and 331.9 Hz; the higher, the larger, has |P| = 44.7 by
    /// the same formula, a quarter of the peak.
    #[test]
    fn refinement_finds_a_sharp_resonance_the_coarse_sweep_misses() {
        let (j1, j2, k, c) = (1e-4, 3e-4, 300.0, 0.003);
        let plant = |f: f64| {
            let w = std::f64::consts::TAU * f;
            let (nr, ni) = (k - j2 * w * w, c * w);
            // j w (a + j b) = -w b + j w a
            let (a, b) = (k * (j1 + j2) - j1 * j2 * w * w, c * (j1 + j2) * w);
            let (dr, di) = (-w * b, w * a);
            let d2 = dr * dr + di * di;
            (f, [(nr * dr + ni * di) / d2, (ni * dr - nr * di) / d2])
        };
        let magnitude = |p: &(f64, [f64; 2])| p.1[0].hypot(p.1[1]);
        let peak =
            |points: &[(f64, [f64; 2])]| *points.iter().max_by(|a, b| magnitude(a).total_cmp(&magnitude(b))).unwrap();
        let close = |value: f64, expected: f64, share: f64, what: &str| {
            assert!((value / expected - 1.0).abs() < share, "{what}: {value} against {expected}")
        };
        close(magnitude(&plant(2000.0 / std::f64::consts::TAU)), 187.50, 1e-3, "|P| at the resonance");
        let mut points: Vec<_> = log_spaced(10.0, 2000.0, 60).into_iter().map(plant).collect();
        assert!(magnitude(&peak(&points)) < 0.25 * 187.5, "the coarse sweep sees the peak: {:?}", peak(&points));
        for _ in 0..REFINE_ROUNDS {
            let more = refinement(&points);
            points.extend(more.into_iter().map(plant));
            points.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
        let top = peak(&points);
        close(top.0, 318.310, 2e-3, "resonance");
        close(magnitude(&top), 187.50, 0.03, "peak");
        let bottom = *points.iter().min_by(|a, b| magnitude(a).total_cmp(&magnitude(b))).unwrap();
        close(bottom.0, 159.155, 2e-3, "anti-resonance");
        // Only around the two: the rigid stretches (0.78 dB and no turn per step) are not split.
        assert!(points.len() < 60 + 80, "{} points", points.len());
        assert!(
            points.iter().filter(|p| p.0 < 100.0 || p.0 > 700.0).count()
                == log_spaced(10.0, 2000.0, 60).iter().filter(|f| **f < 100.0 || **f > 700.0).count()
        );
    }

    /// Without a gain crossover in the band the phase margin is NaN (not measurable) and `stable` judges the gain margin
    /// alone; a valid measurement with a negative margin, or one not valid, is not stable, nor one that hammers across a
    /// gearbox's play whatever its margins.
    #[test]
    fn a_loop_without_a_gain_crossover_is_judged_on_its_gain_margin() {
        let m = |phase: f64, gain: f64, valid: bool| LoopMargins {
            crossover_hz: f64::NAN,
            phase_margin_deg: phase,
            gain_margin_db: gain,
            valid,
            peak_sensitivity: 1.0,
            peak_frequency_hz: 10.0,
            hammering: None,
            play_margin_db: f64::NAN,
        };
        assert!(m(f64::NAN, 20.0, true).stable());
        let hammering = Some(Hammering { frequency_hz: 645.0, torque_nm: 0.7, pose: 0 });
        assert!(!LoopMargins { hammering, ..m(40.0, 6.0, true) }.stable());
        assert!(!m(f64::NAN, -1.0, true).stable());
        assert!(!m(f64::NAN, f64::NAN, true).stable());
        assert!(!m(-5.0, 20.0, true).stable() && m(40.0, 6.0, true).stable() && !m(40.0, 6.0, false).stable());
    }

    /// L(jw) = (wc / jw) e^(-jw tau), an integrator with a dead time, by hand: |L| = 1 at wc, where the phase is
    /// -90 degrees - wc tau, so the phase margin is 90 - 360 fc tau degrees (100 Hz, 1 ms: 54); the phase reaches
    /// -180 degrees at w = pi / (2 tau) (250 Hz), where |L| = fc / 250 Hz, a gain margin of 20 log 2.5 = 7.959 dB.
    #[test]
    fn margins_of_an_integrator_with_dead_time_are_the_hand_calculated_ones() {
        let (fc, tau) = (100.0, 1e-3);
        let points: Vec<LoopPoint> = log_spaced(10.0, 1000.0, 400)
            .into_iter()
            .map(|f| {
                let w = std::f64::consts::TAU * f;
                let (gain, phase) = (fc / f, -std::f64::consts::FRAC_PI_2 - w * tau);
                let (re, im) = (gain * phase.cos(), gain * phase.sin());
                LoopPoint { frequency: f, re, im, sensitivity: 1.0 / (1.0 + re).hypot(im), plant: [0.0; 2] }
            })
            .collect();
        let m = loop_margins(&points);
        assert!((m.crossover_hz - fc).abs() < 0.1, "crossover {} Hz", m.crossover_hz);
        assert!((m.phase_margin_deg - 54.0).abs() < 0.1, "phase margin {}", m.phase_margin_deg);
        assert!((m.gain_margin_db - 20.0 * 2.5f64.log10()).abs() < 0.01, "gain margin {}", m.gain_margin_db);
        // Without a crossover and without a crossing of the negative real axis, the gain margin is infinite and the
        // phase margin is not measurable (NaN), though the loop counts as stable.
        let m =
            loop_margins(&points[..10].iter().map(|p| LoopPoint { re: 2.0 + p.re.abs(), ..*p }).collect::<Vec<_>>());
        assert!(m.phase_margin_deg.is_nan() && m.gain_margin_db.is_infinite() && m.crossover_hz.is_nan() && m.stable());
    }

    /// The same loop, stable and unstable: phase margin 90 - 360 fc tau degrees, gain margin 20 log(1 / (4 fc tau)) dB,
    /// both negative once the loop is unstable (|L| > 1 where the phase falls through -180 degrees). By hand:
    /// 100 Hz, 0.5 ms: 72 degrees, 13.979 dB; 200 Hz, 0.5 ms: 54 degrees, 7.959 dB; 300 Hz, 1 ms: -18 degrees,
    /// -1.584 dB; 400 Hz, 1 ms: -54 degrees, -4.082 dB. Points without a measurement (NaN) make the margins invalid.
    #[test]
    fn margins_are_signed_and_say_an_unstable_loop_is_unstable() {
        let response = |fc: f64, tau: f64| -> Vec<LoopPoint> {
            log_spaced(10.0, 2000.0, 1000)
                .into_iter()
                .map(|f| {
                    let (gain, phase) = (fc / f, -std::f64::consts::FRAC_PI_2 - std::f64::consts::TAU * f * tau);
                    let (re, im) = (gain * phase.cos(), gain * phase.sin());
                    LoopPoint { frequency: f, re, im, sensitivity: 1.0 / (1.0 + re).hypot(im), plant: [0.0; 2] }
                })
                .collect()
        };
        for (fc, tau, phase, gain) in [
            (100.0, 0.5e-3, 72.0, 13.979),
            (200.0, 0.5e-3, 54.0, 7.959),
            (300.0, 1e-3, -18.0, -1.584),
            (400.0, 1e-3, -54.0, -4.082),
        ] {
            let m = loop_margins(&response(fc, tau));
            assert!(
                (m.phase_margin_deg - phase).abs() < 0.1 && (m.gain_margin_db - gain).abs() < 0.01 && m.valid,
                "{fc} Hz, {tau} s: {m:?}"
            );
        }
        let mut points = response(100.0, 0.5e-3);
        points[500].re = f64::NAN;
        let m = loop_margins(&points);
        assert!(!m.valid && !m.stable() && m.phase_margin_deg.is_nan() && m.gain_margin_db.is_nan(), "{m:?}");
    }

    /// Points of L(jw) from its gain and phase (radians) at w.
    fn loop_points(frequencies: Vec<f64>, l: impl Fn(f64) -> (f64, f64)) -> Vec<LoopPoint> {
        frequencies
            .into_iter()
            .map(|f| {
                let (gain, phase) = l(std::f64::consts::TAU * f);
                let (re, im) = (gain * phase.cos(), gain * phase.sin());
                LoopPoint { frequency: f, re, im, sensitivity: 1.0 / (1.0 + re).hypot(im), plant: [0.0; 2] }
            })
            .collect()
    }

    /// L = K (1 + s/a)^2 / (s (1 + s/b)^2 (1 + s/c)), a = 2 pi 300, b = 2 pi 30, c = 2 pi 3000: the phase falls
    /// through -180 degrees between b and a with |L| > 1 and rises back through it before the crossover, so L
    /// does not encircle -1. The closed loops are stable (largest real parts of their poles -977, -1355, -1459 1/s,
    /// found from the characteristic polynomial); phase margins 30.7, 41.6, 42.4 degrees at 589, 1002, 1710 Hz,
    /// and no crossing above the crossover: an infinite gain margin.
    #[test]
    fn a_conditionally_stable_loop_is_stable() {
        let (a, b, c) = (std::f64::consts::TAU * 300.0, std::f64::consts::TAU * 30.0, std::f64::consts::TAU * 3000.0);
        for (k, phase, hz) in [(3e5, 30.7, 589.0), (6.1e5, 41.6, 1002.0), (1.2e6, 42.4, 1710.0)] {
            let m = loop_margins(&loop_points(log_spaced(10.0, 2000.0, 60), |w| {
                let gain = k * (1.0 + (w / a).powi(2)) / (w * (1.0 + (w / b).powi(2)) * (1.0 + (w / c).powi(2)).sqrt());
                (gain, 2.0 * (w / a).atan() - std::f64::consts::FRAC_PI_2 - 2.0 * (w / b).atan() - (w / c).atan())
            }));
            assert!(
                m.stable()
                    && m.gain_margin_db.is_infinite()
                    && (m.phase_margin_deg - phase).abs() < 0.3
                    && (m.crossover_hz / hz - 1.0).abs() < 0.01,
                "K {k}: {m:?}"
            );
        }
    }

    /// A type-0 lead loop, L = 3 (1 + s/w5) / ((1 + s/w50) (1 + s/w200) (1 + s/w400)), wn = 2 pi n: the phase is
    /// positive at the first point. By hand at the crossover, 1516 Hz: 89.81 - 88.11 - 82.49 - 75.22 = -156.0
    /// degrees, a phase margin of 24.0 degrees; the phase tends to -180 degrees and never crosses it.
    #[test]
    fn a_lead_with_positive_phase_at_the_first_point_keeps_its_phase_margin() {
        let w = |n: f64| std::f64::consts::TAU * n;
        let m = loop_margins(&loop_points(log_spaced(1.0, 10000.0, 200), |x| {
            let lag = |n: f64| (1.0 + (x / w(n)).powi(2)).sqrt();
            (
                3.0 * lag(5.0) / (lag(50.0) * lag(200.0) * lag(400.0)),
                (x / w(5.0)).atan() - (x / w(50.0)).atan() - (x / w(200.0)).atan() - (x / w(400.0)).atan(),
            )
        }));
        assert!(
            m.stable()
                && m.gain_margin_db.is_infinite()
                && (m.phase_margin_deg - 24.0).abs() < 0.2
                && (m.crossover_hz / 1516.0 - 1.0).abs() < 0.01,
            "{m:?}"
        );
    }

    /// A flat five-bar's arm 2 as measured: the main crossover just below the first point, then an anti-resonance
    /// (zeros at 14 Hz) and a resonance (poles at 40 Hz), both damped 0.05, and 1 ms of dead time: L = (2 pi 9.7 / s)
    /// (1 + 0.1 s/wz + s^2/wz^2) / (1 + 0.1 s/wp + s^2/wp^2) e^(-s 1 ms). Its first crossover, rising out of the
    /// notch at 22.5 Hz, has a phase of +71.4 degrees (a margin of 251.4); the one that counts, at 94.3 Hz, -121.9
    /// (by hand from the formula on a fine grid): 58.1 degrees, not 58.1 - 360 as the phase turned at that first one.
    #[test]
    fn a_crossover_with_phase_lead_before_the_one_that_counts_does_not_turn_the_phase() {
        let m = loop_margins(&loop_points(log_spaced(10.0, 2000.0, 60), |w| {
            let pair = |wn: f64| {
                let (re, im) = (1.0 - (w / wn).powi(2), 0.1 * w / wn);
                (re.hypot(im), im.atan2(re))
            };
            let ((zg, zp), (pg, pp)) = (pair(std::f64::consts::TAU * 14.0), pair(std::f64::consts::TAU * 40.0));
            (std::f64::consts::TAU * 9.7 / w * zg / pg, -std::f64::consts::FRAC_PI_2 + zp - pp - w * 1e-3)
        }));
        assert!((m.phase_margin_deg - 58.1).abs() < 0.5 && (m.crossover_hz / 94.3 - 1.0).abs() < 0.02, "{m:?}");
    }

    /// Points of L from (frequency, |L|, phase in degrees).
    fn points_of(rows: &[(f64, f64, f64)]) -> Vec<LoopPoint> {
        rows.iter()
            .map(|&(f, gain, deg)| {
                let (re, im) = (gain * deg.to_radians().cos(), gain * deg.to_radians().sin());
                LoopPoint { frequency: f, re, im, sensitivity: 1.0 / (1.0 + re).hypot(im), plant: [0.0; 2] }
            })
            .collect()
    }

    /// A loop of |L| = 100 Hz / f, phase -135 - 90 log10(f / 100 Hz) degrees (the crossover at 100 Hz with 45 degrees,
    /// through -180 degrees at 316 Hz with |L| 0.316, 10.0 dB), and a resonance at 1500 Hz that lifts |L| to 1.67 and
    /// turns the phase by -180 degrees over it: |L| over 1 between phases -260 and -400, never through -180 or -540
    /// degrees there, so L does not encircle -1 and the loop is stable with 45 degrees, its crossovers on the resonance
    /// 80 and 140 degrees from -1. Read as 180 plus the phase it was -220 degrees, unstable (the linear motor axis's
    /// coupling at its damping's low bound read -153.7 so).
    #[test]
    fn a_resonance_beyond_the_phase_crossing_inside_the_unit_circle_keeps_the_loop_stable() {
        let rows: Vec<(f64, f64, f64)> = log_spaced(10.0, 2000.0, 400)
            .into_iter()
            .map(|f| {
                let lift = 1.0 + 24.0 * (-((f - 1500.0) / 60.0).powi(2)).exp();
                let turn = -90.0 * (((f - 1500.0) / 40.0).tanh() + 1.0);
                (f, 100.0 / f * lift, -135.0 - 90.0 * (f / 100.0).log10() + turn)
            })
            .collect();
        let m = loop_margins(&points_of(&rows));
        assert!(
            m.stable() && (m.phase_margin_deg - 45.0).abs() < 0.1 && (m.crossover_hz / 100.0 - 1.0).abs() < 1e-3,
            "{m:?}"
        );
        assert!((m.gain_margin_db - 10.0).abs() < 0.05, "{m:?}");
    }

    /// The Nyquist count is the net one: a rising crossing of the negative real axis beyond -1 that comes before the
    /// falling one it pairs with undoes it as well (no encirclement), as the base turn of the six-axis arm in its
    /// gearbox's play read it, the phase of points at |L| 30 to 65 turning by half a turn from one to the next (a rise
    /// at 14.28 Hz, a fall at 14.32 Hz). Here at |L| 30 the phase rises from 80 through 180 degrees and falls back, then
    /// comes down to the crossover at 100 Hz with 45 degrees and stays: stable, no crossing left, an infinite gain
    /// margin. Counted in their order the fall was an encirclement: -29.5 dB and unstable.
    #[test]
    fn a_rise_beyond_minus_one_before_its_fall_undoes_it() {
        let mut rows = vec![(10.0, 30.0, 80.0), (10.4, 30.0, 200.0), (10.6, 30.0, 150.0), (11.5, 30.0, 80.0)];
        rows.extend([(12.0, 30.0, 0.0), (12.5, 30.0, -90.0)]);
        rows.extend(log_spaced(13.0, 2000.0, 100).into_iter().map(|f| (f, 100.0 / f, -135.0)));
        let m = loop_margins(&points_of(&rows));
        assert!(m.stable() && m.gain_margin_db.is_infinite() && (m.phase_margin_deg - 45.0).abs() < 0.1, "{m:?}");
    }

    /// The pairing is of neighbours only: a rise beyond -1 at 10 Hz (the phase from 80 to 200 degrees at |L| 30, held
    /// there) does not undo a fall beyond -1 at 300 Hz (from 200 to 150 degrees at |L| 2, held to the crossover at
    /// 1000 Hz): that one encircles -1, the loop is unstable, -6.02 dB, the crossover 30 degrees past -1.
    #[test]
    fn a_rise_beyond_minus_one_does_not_undo_a_fall_far_above_it() {
        let mut rows = vec![(10.0, 30.0, 80.0), (10.4, 30.0, 200.0)];
        rows.extend(log_spaced(11.0, 3000.0, 200).into_iter().map(|f| {
            // |L| 2 up to 300 Hz, then falling to 1 at 1000 Hz.
            let gain = 2.0 * (300.0 / f.max(300.0)).powf(0.5f64.ln() / 0.3f64.ln());
            (f, gain, if f < 300.0 { 200.0 } else { 150.0 })
        }));
        let m = loop_margins(&points_of(&rows));
        assert!(
            !m.stable() && (m.gain_margin_db + 6.02).abs() < 0.1 && (m.phase_margin_deg + 30.0).abs() < 0.1,
            "{m:?}"
        );
    }
}
