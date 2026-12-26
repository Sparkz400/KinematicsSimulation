//! How far a machine travels after a stop (`Command::Halt`), triggered at many moments of its cycle or path (`study`):
//! where each axis is fastest, where the kinetic plus potential energy is largest, and on a grid between. Per moment the
//! distances the tool and each axis travel, the stopping time, the peak deceleration, whether an axis went beyond its
//! stroke into a hard stop, and the DC link's peak voltage and the braking resistor's energy; the worst moment judged.
//! `worst_case` looks for the longest stop within the bounds of what is uncertain: payload, friction, brakes.

use crate::analysis::Verdict;
use crate::control::{Command, StopCategory};
use crate::finding::{Finding, Findings};
use crate::mech::BRAKE_DEFLECTION_RAD;
use crate::practice;
use crate::sim::{Sim, Snapshot};
use sim_core::{Config, ConfigError, MachineEntry};

/// Why a moment was chosen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Moment {
    /// On the even grid over the pass.
    Grid,
    /// Where tool axis k is fastest.
    Fastest(usize),
    /// Where the machine's kinetic plus potential energy is largest.
    Energy,
}

/// Largest absolute gearbox output torque, in N m, and seconds since the trigger.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GearPeak {
    pub torque: f64,
    pub after: f64,
}

impl GearPeak {
    fn observe(&mut self, torque: f64, after: f64) {
        // Keep the first occurrence. An invalid sample invalidates the whole observation.
        if self.torque.is_finite() && (!torque.is_finite() || torque.abs() > self.torque) {
            self.torque = torque.abs();
            self.after = after;
        }
    }
}

/// One stop: when it was triggered (s from the start of the run) and what it came to.
#[derive(Debug, Clone, PartialEq)]
pub struct Stop {
    pub at: f64,
    pub moment: Moment,
    /// Signed tool rates at the command, in axis units per second.
    pub trigger_rates: Vec<f64>,
    /// Fraction held by the controller at the command, including a partial grip.
    pub held_share: f64,
    /// First observed brake-on state after the command (s). Zero if already on.
    pub brake_after: Option<f64>,
    /// How far the tool got from where it was at the trigger, over the axes in metres (over all axes on a machine without
    /// one), and each tool axis, in its unit: the farthest, not the path, so that ringing at the end does not add up.
    pub tool_distance: f64,
    pub axis_distance: Vec<f64>,
    /// From the trigger until every axis stands (`Standstill`), s.
    pub time: f64,
    /// The machine stood within the stop's horizon (`horizon`). A stop that did not has its distance and time cut
    /// short by the horizon: they are what it had come to by then, not where it ends.
    pub ended: bool,
    /// The tool's largest deceleration over 1 ms, m/s^2 (over the axes as `tool_distance`).
    pub peak_deceleration: f64,
    /// An axis went beyond its stroke (into its hard stop).
    pub hard_stop: bool,
    /// The highest DC link voltage of the drives, V, and the energy their braking resistors took, J.
    pub peak_dc_voltage: f64,
    pub resistor_energy: f64,
    /// A drive tripped on DC link overvoltage and the machine coasted from then on.
    pub tripped: bool,
    /// Per motor, None if the machine supplies no gearbox output torque.
    pub gear: Vec<Option<GearPeak>>,
    /// Per motor what its holding brake took by slipping, J: its torque times the angle it slipped; None without one.
    pub brake_work: Vec<Option<f64>>,
}

/// The stops of `study`, in the order of their moments, the index of the one with the longest tool distance, whether the
/// pass was seen to its end (else the drives switched off in it, and what comes after was not looked at), and the
/// verdicts on the worst: `stopping-distance` against `ratings.max_stopping_distance_m` (where the config has it) and, with the
/// DC link simulated, `stop-dc-link`, its peak voltage against the trip level, failed when a stop tripped a drive; and
/// per motor `brake-work`, the most its holding brake took in one stop, against `ratings.brake_max_work_j`. All
/// fail when a stop did not end within its horizon (`Stop::ended`), its figures being cut short, and when the pass did not.
#[derive(Debug, Clone, PartialEq)]
pub struct Study {
    pub stops: Vec<Stop>,
    pub worst: usize,
    pub whole: bool,
    pub verdicts: Vec<Verdict>,
}

/// A stop is followed at least this long, s, and at most `HORIZON_FACTOR` times the time its drives' ramps and its axes'
/// deceleration limits take from the speeds at the trigger, plus the brakes' engagement delay (`horizon`).
const SHORTEST_HORIZON_S: f64 = 3.0;
/// A ramp at its current limit, friction or a load can make a stop longer than its ramp: three times it.
const HORIZON_FACTOR: f64 = 3.0;
/// How long a machine is followed that no longer travels but still swings by more than its standstill window, s: a soft
/// tool turn with a large payload rings for several seconds.
const RINGING_HORIZON_S: f64 = 30.0;
/// How long every axis has to stay slow for the machine to count as stopped, s.
pub(crate) const STANDING_S: f64 = 0.1;

/// Whether one axis stands: slower than the low speed `slow`, an absolute one, as a share of the axis's own speed limit
/// would call a fast axis standing at a speed that still hurts. An axis that has turned round is not travelling any more
/// but swinging on its belt and brake: it stands while it stays within `window` of where it last turned, as a drive's safe
/// operating stop (SOS) watches a place and not a speed.
pub(crate) struct Standstill {
    slow: f64,
    window: f64,
    way: f64,
    turned: Option<f64>,
    /// Its speed as the last wait for standstill was over (`creeps`).
    waited: f64,
}

impl Standstill {
    pub(crate) fn new(slow: f64, window: f64) -> Self {
        Self { slow, window, way: 0.0, turned: None, waited: 0.0 }
    }

    /// The axis's place and speed after a step; whether it moves.
    pub(crate) fn moves(&mut self, x: f64, v: f64) -> bool {
        if v * self.way < 0.0 {
            self.turned = Some(x);
        }
        if v != 0.0 {
            self.way = v;
        }
        v.abs() >= self.slow && self.turned.is_none_or(|at| (x - at).abs() > self.window)
    }

    /// Asked after each `STANDING_S` of standing still: whether the slow axis has become faster since, by over a hundredth
    /// of the low speed (0.001 m/s^2 with 10 mm/s). It sinks, and will not stay slow.
    fn creeps(&mut self, x: f64, v: f64) -> bool {
        let faster = v * self.waited >= 0.0 && v.abs() - self.waited.abs() > 0.01 * self.slow;
        self.waited = v;
        faster && self.turned.is_none_or(|at| (x - at).abs() > self.window)
    }
}

/// Each axis's standstill speed (`safety.standstill_speed_m_s`, `_rad_s`) and window (`safety.standstill_window_m`,
/// `_rad`), in its unit.
pub(crate) fn standstill(cfg: &Config, axes: &[sim_core::AxisInfo]) -> Result<Vec<[f64; 2]>, ConfigError> {
    let of = |axis: &sim_core::AxisInfo| {
        let unit = if axis.unit == "m" { "m" } else { "rad" };
        let slow = practice::positive(cfg, &format!("safety.standstill_speed_{unit}_s"))?;
        Ok([slow, practice::number(cfg, &format!("safety.standstill_window_{unit}"), 0.0)?])
    };
    axes.iter().map(of).collect()
}

/// `cfg` with its parts put in, as a stop is reckoned: a holding brake takes its `brake.engage_delay_s`, whether or not
/// effects.brake_delay has the simulation count it. With it what to say of that: a translation key and its argument.
pub fn with_brake_delay(
    entry: &MachineEntry,
    cfg: &Config,
) -> Result<(Config, Option<(&'static str, String)>), ConfigError> {
    let mut cfg = crate::catalog::resolve(entry, cfg)?;
    let brake = |(path, torque): &(String, toml::Value)| {
        path.starts_with("motor.")
            && path.ends_with(".brake_torque_nm")
            && torque.as_float().is_some_and(|torque| torque > 0.0)
    };
    if !cfg.bool("effects.holding_brake").unwrap_or(false) || !cfg.leaves().iter().any(brake) {
        return Ok((cfg, None));
    }
    let key = "brake.engage_delay_s";
    let delay = if cfg.get(key).is_ok() { cfg.non_negative(key)? } else { 0.0 };
    if delay == 0.0 {
        return Ok((cfg, Some(("stop-brake-no-delay", key.into()))));
    }
    if cfg.bool("effects.brake_delay").unwrap_or(false) {
        return Ok((cfg, None));
    }
    let switch = "effects.brake_delay";
    cfg.set_within(switch, true.into(), &cfg.clone(), &[switch])?;
    // The switch asks for both; how late a brake lets go is no part of a stop.
    if cfg.get("brake.release_delay_s").is_err() {
        crate::catalog::set_or_add(&mut cfg, "brake.release_delay_s", 0.0)?;
    }
    Ok((cfg, Some(("stop-brake-delay-counted", format!("{key} = {delay}")))))
}

/// A run of the config's cycle or path, from its start.
pub(crate) fn started(entry: &MachineEntry, cfg: &Config) -> Result<Sim, ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    let command = match sim.plan_configured_path() {
        Some(points) => Command::Trajectory(points.map_err(|e| ConfigError::Invalid(e.key.into()))?),
        None => Command::StartCycle,
    };
    sim.command(command).map_err(|e| ConfigError::Invalid(e.key.into()))?;
    Ok(sim)
}

/// Whether the first pass of a `started` run goes on: until the cycle starts again or the path has run, or until the drives
/// switch off. A pass of over an hour is refused.
pub(crate) fn passing(sim: &Sim) -> Result<bool, ConfigError> {
    if sim.time() > crate::analysis::LONGEST_RUN_S {
        return Err(ConfigError::Part("error-cycle-timeout", String::new()));
    }
    let on = sim.control.enabled() && sim.control.fault.is_none();
    Ok(on && sim.control.busy() && !passed(sim))
}

/// Whether that pass came to its end.
pub(crate) fn passed(sim: &Sim) -> bool {
    let on = sim.control.enabled() && sim.control.fault.is_none();
    on && if sim.path.is_some() { !sim.control.busy() } else { sim.control.cycle_passes() >= 2 }
}

/// The config's cycle, or its `[path]` (`sim::with_path`), run once whatever its length; stops of `category` triggered at the moments where
/// each tool axis is fastest, where the energy is largest, and at `grid` moments evenly over the pass (from its start).
/// The holding brakes take their engagement delay whatever effects.brake_delay says (`with_brake_delay`).
pub fn study(entry: &MachineEntry, cfg: &Config, category: StopCategory, grid: usize) -> Result<Study, ConfigError> {
    let cfg = &with_brake_delay(entry, cfg)?.0;
    // The pass: until the cycle starts again, or the path has run.
    let mut sim = started(entry, cfg)?;
    let axes = sim.machine.axes().to_vec();
    let every = (1e-3 / sim.dt).round().max(1.0) as u64;
    let (mut pose, mut rate) = (vec![0.0; axes.len()], vec![0.0; axes.len()]);
    let mut fastest = vec![(0.0f64, 0u64); axes.len()];
    let mut energy = (f64::NEG_INFINITY, 0u64);
    while passing(&sim)? {
        sim.step();
        sim.check()?;
        if sim.step % every == 0 {
            crate::analysis::check_cancelled();
            sim.machine.tool_state(&sim.state, &mut pose, &mut rate);
            for (best, v) in fastest.iter_mut().zip(&rate) {
                if v.abs() > best.0 {
                    *best = (v.abs(), sim.step);
                }
            }
            let e = sim.machine.energy(&sim.state);
            if e > energy.0 {
                energy = (e, sim.step);
            }
        }
    }
    let (pass, whole) = (sim.step, passed(&sim));
    let mut moments: Vec<(u64, Moment)> = (0..grid).map(|i| (pass * i as u64 / grid as u64, Moment::Grid)).collect();
    moments.extend(fastest.iter().enumerate().filter(|(_, f)| f.0 > 0.0).map(|(k, f)| (f.1, Moment::Fastest(k))));
    moments.push((energy.1, Moment::Energy));
    moments.sort_by_key(|m| m.0);
    moments.dedup_by_key(|m| m.0);
    let (stops, p) = stops_at(entry, cfg, category, &moments)?;
    let worst =
        (0..stops.len()).max_by(|&a, &b| stops[a].tool_distance.total_cmp(&stops[b].tool_distance)).unwrap_or(0);
    let mut verdicts = Vec::new();
    // The tool distance is in rad on a machine without an axis in m: it has its own limit.
    let key = if axes.iter().any(|a| a.unit == "m") {
        "ratings.max_stopping_distance_m"
    } else {
        "ratings.max_stopping_angle_rad"
    };
    if let (Ok(limit), Some(w)) = (cfg.f64(key), stops.get(worst)) {
        let value = w.tool_distance;
        // A stop that ran into an end stop has its distance cut short by it, so any such stop fails, not only the worst.
        // A stop that did not end within its horizon is cut short by it too.
        let ok = value <= limit && whole && stops.iter().all(|s| !s.hard_stop && s.ended);
        verdicts.push(Verdict { check: "stopping-distance", motor: None, value, limit, ok });
    }
    if p.dc_link {
        let value = stops.iter().map(|s| s.peak_dc_voltage).fold(0.0, f64::max);
        let ok = whole && stops.iter().all(|s| !s.tripped && s.ended);
        verdicts.push(Verdict { check: "stop-dc-link", motor: None, value, limit: p.overvoltage, ok });
    }
    for (k, motor) in sim.machine.motors().iter().enumerate() {
        let limit = crate::catalog::motor_config(cfg, motor.id)?.positive("ratings.brake_max_work_j");
        let work = stops.iter().filter_map(|s| s.brake_work.get(k).copied().flatten()).reduce(f64::max);
        if let (Ok(limit), Some(value)) = (limit, work) {
            let ok = value <= limit && whole && stops.iter().all(|s| !s.hard_stop && s.ended);
            verdicts.push(Verdict { check: "brake-work", motor: Some(k), value, limit, ok });
        }
    }
    Ok(Study { stops, worst, whole, verdicts })
}

/// The stops of `category` at `moments` (steps into the run, rising), and the first drive's settings.
fn stops_at(
    entry: &MachineEntry,
    cfg: &Config,
    category: StopCategory,
    moments: &[(u64, Moment)],
) -> Result<(Vec<Stop>, crate::drive::DriveParams), ConfigError> {
    let mut sim = started(entry, cfg)?;
    let slow = standstill(cfg, sim.machine.axes())?;
    let brakes = brakes(cfg, sim.machine.motors())?;
    let mut kept: Vec<Snapshot> = Vec::new();
    // Each moment: kept on the run again, then stopped from.
    crate::analysis::plan_steps(2 * moments.len());
    for (step, _) in moments {
        while sim.step < *step {
            sim.step();
        }
        sim.check()?;
        crate::analysis::check_cancelled();
        kept.push(sim.snapshot());
        crate::analysis::step_done();
    }
    let stops: Vec<Stop> = moments
        .iter()
        .zip(&kept)
        .map(|((_, moment), at)| {
            crate::analysis::check_cancelled();
            let stopped = stop(&mut sim, at, *moment, category, &slow, &brakes);
            crate::analysis::step_done();
            stopped
        })
        .collect::<Result<_, _>>()?;
    Ok((stops, sim.control.drive_params().clone()))
}

/// Per motor the key and the value of its holding brake's torque; None without a brake (`HoldingBrake::from_config`).
fn brakes(cfg: &Config, motors: &[sim_core::MotorInfo]) -> Result<Vec<Option<(String, f64)>>, ConfigError> {
    let on = cfg.bool("effects.holding_brake").unwrap_or(false);
    let of = |motor: &sim_core::MotorInfo| {
        let torque = crate::catalog::motor_config(cfg, motor.id)?.f64("motor.brake_torque_nm").unwrap_or(0.0);
        let own = format!("motor.{}.brake_torque_nm", motor.id);
        let key = if cfg.get(&own).is_ok() { own } else { "motor.brake_torque_nm".into() };
        Ok((on && torque > 0.0).then_some((key, torque)))
    };
    motors.iter().map(of).collect()
}

/// One stop of `category` from `at`, followed until the machine stands, at most for its horizon: `HORIZON_FACTOR` times
/// the longest of the drives' OFF3 ramps from their speeds plus the brakes' delay (`Control::stop_ramp_time`) and each
/// tool axis's speed over its acceleration limit (a category 2 stop's), at least `SHORTEST_HORIZON_S`, plus the time
/// it has to stand; and up to `RINGING_HORIZON_S` while every axis that moves has turned round and only swings. A stop
/// still moving then is not `ended`.
fn stop(
    sim: &mut Sim,
    at: &Snapshot,
    moment: Moment,
    category: StopCategory,
    slow: &[[f64; 2]],
    brakes: &[Option<(String, f64)>],
) -> Result<Stop, ConfigError> {
    sim.restore(at)?;
    let axes = sim.machine.axes().to_vec();
    let metres: Vec<bool> = if axes.iter().any(|a| a.unit == "m") {
        axes.iter().map(|a| a.unit == "m").collect()
    } else {
        vec![true; axes.len()]
    };
    let slack = sim.machine.setpoint_slack();
    let shared = sim.control.drive_params().shared_dc_link;
    let start = sim.time();
    let held_share = sim.control.payload_share();
    let brake_after = sim.control.brake_engaged().then_some(0.0);
    // A stop the controller refuses (the drives already off or stopping) leaves the machine as it goes.
    let _ = sim.command(Command::Halt(category));
    let (mut pose, mut rate) = (vec![0.0; axes.len()], vec![0.0; axes.len()]);
    sim.machine.tool_state(&sim.state, &mut pose, &mut rate);
    let braking = rate.iter().zip(&axes).filter(|(_, a)| a.max_acc > 0.0).map(|(v, a)| v.abs() / a.max_acc);
    let braking = braking.fold(0.0, f64::max);
    let horizon = (HORIZON_FACTOR * sim.control.stop_ramp_time().max(braking)).max(SHORTEST_HORIZON_S) + STANDING_S;
    let signals = sim.machine.signal_infos();
    let gear: Vec<_> = sim
        .machine
        .motors()
        .iter()
        .enumerate()
        .filter_map(|(k, m)| {
            let id = format!("gearbox.{}.output_torque", m.id);
            signals.iter().position(|s| s.id == id && s.unit == "N m").map(|column| (k, column))
        })
        .collect();
    let mut peaks = vec![None; sim.machine.motors().len()];
    for &(k, _) in &gear {
        peaks[k] = Some(GearPeak::default());
    }
    let (mut torque, mut values) = (Vec::new(), Vec::new());
    let mut sample = |sim: &Sim, after: f64, peaks: &mut [Option<GearPeak>]| {
        if gear.is_empty() {
            return;
        }
        sim.machine_torque_into(&mut torque);
        values.clear();
        sim.machine.base_signals(&sim.state, &torque, &mut values);
        for &(k, column) in &gear {
            if let Some(peak) = &mut peaks[k] {
                peak.observe(values.get(column).copied().unwrap_or(f64::NAN), after);
            }
        }
    };
    sample(sim, 0.0, &mut peaks);
    let mut result = Stop {
        gear: peaks,
        brake_work: brakes.iter().map(|b| b.as_ref().map(|_| 0.0)).collect(),
        trigger_rates: rate.clone(),
        held_share,
        brake_after,
        at: start,
        moment,
        tool_distance: 0.0,
        axis_distance: vec![0.0; axes.len()],
        time: 0.0,
        ended: false,
        peak_deceleration: 0.0,
        hard_stop: false,
        peak_dc_voltage: 0.0,
        resistor_energy: 0.0,
        tripped: false,
    };
    let speed = |rate: &[f64]| rate.iter().zip(&metres).filter(|(_, m)| **m).map(|(v, _)| v * v).sum::<f64>().sqrt();
    let every = (1e-3 / sim.dt).round().max(1.0) as u64;
    let (from, mut last) = (pose.clone(), rate.clone());
    let (mut steps, mut still) = (0u64, 0.0);
    let mut stands: Vec<Standstill> = slow.iter().map(|[v, window]| Standstill::new(*v, *window)).collect();
    let mut swings = false;
    let mut away = vec![0.0; axes.len()];
    // How far each brake has given way since it holds; beyond what its torque takes it slips (`mech::HoldingBrake`).
    let mut given = vec![0.0; brakes.len()];
    let (mut angle, mut turning) = (vec![0.0; brakes.len()], vec![0.0; brakes.len()]);
    while still < STANDING_S && (steps as f64) * sim.dt < if swings { horizon.max(RINGING_HORIZON_S) } else { horizon }
    {
        sim.step();
        sim.check()?;
        steps += 1;
        sim.machine.tool_state(&sim.state, &mut pose, &mut rate);
        sample(sim, steps as f64 * sim.dt, &mut result.gear);
        if result.brake_after.is_none() && sim.control.brake_engaged() {
            result.brake_after = Some(steps as f64 * sim.dt);
        }
        if sim.plant_brake() {
            sim.machine.motor_state(&sim.state, &mut angle, &mut turning);
            for (k, brake) in brakes.iter().enumerate() {
                let (Some((key, torque)), Some(work)) = (brake, &mut result.brake_work[k]) else { continue };
                let moved = given[k] + turning[k] * sim.dt;
                given[k] = moved.clamp(-BRAKE_DEFLECTION_RAD, BRAKE_DEFLECTION_RAD);
                *work += sim.plant_value(key).unwrap_or(*torque) * (moved - given[k]).abs();
            }
        } else {
            given.fill(0.0);
        }
        for ((delta, x), x0) in away.iter_mut().zip(&pose).zip(&from) {
            *delta = x - x0;
        }
        result.tool_distance = result.tool_distance.max(speed(&away));
        for (d, a) in result.axis_distance.iter_mut().zip(&away) {
            *d = d.max(a.abs());
        }
        if steps % every == 0 {
            for ((delta, v), l) in away.iter_mut().zip(&rate).zip(&last) {
                *delta = v - l;
            }
            result.peak_deceleration = result.peak_deceleration.max(speed(&away) / (every as f64 * sim.dt));
            last.clone_from(&rate);
        }
        // Every axis is looked at, also behind one that moves: each keeps where it turned.
        let mut moving = false;
        swings = true;
        for (stand, (x, v)) in stands.iter_mut().zip(pose.iter().zip(&rate)) {
            if stand.moves(*x, *v) {
                moving = true;
                swings &= stand.turned.is_some();
            }
        }
        if moving {
            (result.time, still) = (steps as f64 * sim.dt, 0.0);
        } else {
            still += sim.dt;
            if still >= STANDING_S {
                let places = pose.iter().zip(&rate);
                let creeping = stands.iter_mut().zip(places).filter_map(|(s, (x, v))| s.creeps(*x, *v).then_some(()));
                if creeping.count() > 0 {
                    still = 0.0;
                }
            }
        }
        result.hard_stop |= pose.iter().zip(&axes).any(|(x, a)| *x < a.min - slack || *x > a.max + slack);
        let drives = &sim.control.drives;
        result.peak_dc_voltage = drives.iter().map(|d| d.dc_voltage).fold(result.peak_dc_voltage, f64::max);
        let burned: f64 = if shared {
            drives.first().map_or(0.0, |d| d.resistor_power)
        } else {
            drives.iter().map(|d| d.resistor_power).sum()
        };
        result.resistor_energy += burned * sim.dt;
        result.tripped |= drives.iter().any(|d| d.tripped);
    }
    result.ended = still >= STANDING_S;
    Ok(result)
}

/// The longest and the farthest stop found within the bounds.
#[derive(Debug, Clone, PartialEq)]
pub struct WorstCase {
    /// s, and in the unit of `Stop::tool_distance`.
    pub time: f64,
    pub distance: f64,
    /// Every stop on the way ended, none in an end stop, and so did every pass.
    pub ended: bool,
    /// What was not as configured at the longest and at the farthest stop, and its value there.
    pub time_with: Vec<(String, f64)>,
    pub distance_with: Vec<(String, f64)>,
    /// The two extrema may occur at different triggers and parameter values.
    pub longest: Stop,
    pub farthest: Stop,
}

/// What a stop depends on, with its bounds: the config's `[bounds]`, the brakes' delays among them where there is a brake
/// (`with_brake_delay`), the payload from none (a thousandth, on a machine that takes no 0) to its highest, and a holding
/// brake's torque, where it has no bounds, from `safety.brake_torque_low_share` of it.
pub fn stop_bounds(entry: &MachineEntry, cfg: &Config) -> Result<Vec<(String, f64, f64)>, ConfigError> {
    let cfg = &with_brake_delay(entry, cfg)?.0;
    let machine = (entry.build)(cfg)?;
    let on = |effect: &str| cfg.bool(&format!("effects.{effect}")).unwrap_or(false);
    let mut all = crate::analysis::bounds_and(cfg, |path| path.starts_with("brake.") && on("brake_delay"))?;
    let payload = "mass.payload_kg";
    if let Ok(mass) = cfg.f64(payload)
        && mass > 0.0
    {
        let most = all.iter().find(|b| b.0 == payload).map_or(mass, |b| b.2.max(mass));
        all.retain(|b| b.0 != payload);
        let mut empty = cfg.clone();
        crate::analysis::set_bounded(&mut empty, payload, 0.0)?;
        let least = if (entry.build)(&empty).is_ok() { 0.0 } else { 1e-3 * mass };
        all.push((payload.into(), least, most));
    }
    if on("holding_brake") {
        let share = practice::number(cfg, "safety.brake_torque_low_share", 0.0)?;
        let own = machine.motors().iter().map(|m| format!("motor.{}.brake_torque_nm", m.id));
        for path in std::iter::once("motor.brake_torque_nm".to_string()).chain(own) {
            let given = all.iter().any(|b| b.0 == path);
            if let (Ok(torque), false) = (cfg.f64(&path), given) {
                all.push((path, share.min(1.0) * torque, torque));
            }
        }
    }
    Ok(all)
}

/// The worst stop within `stop_bounds`, searched as `analysis::verdict_worst` starts: each value alone at its low and its
/// high bound, stopped at the two moments where `nominal` stops longest and farthest; then all that made it worse alone at
/// once, for the time and for the distance, stopped at every moment of a study of its own. The worst of all those runs: a
/// search, no proof.
pub fn worst_case(
    entry: &MachineEntry,
    cfg: &Config,
    category: StopCategory,
    grid: usize,
    nominal: &Study,
) -> Result<WorstCase, ConfigError> {
    let cfg = &with_brake_delay(entry, cfg)?.0;
    let sim = Sim::new(entry, cfg)?;
    let bounds = stop_bounds(entry, cfg)?;
    let figures = |stops: &[Stop]| -> Result<([Stop; 2], bool), ConfigError> {
        let most = |of: fn(&Stop) -> f64| {
            stops
                .iter()
                .max_by(|a, b| of(a).total_cmp(&of(b)))
                .cloned()
                .ok_or_else(|| ConfigError::Invalid("stop-pass-cut".into()))
        };
        Ok(([most(|s| s.time)?, most(|s| s.tool_distance)?], stops.iter().all(|s| s.ended && !s.hard_stop)))
    };
    let ([longest, farthest], ended) = figures(&nominal.stops)?;
    let ended = ended && nominal.whole;
    let (time, distance) = (longest.time, farthest.tool_distance);
    let mut worst = WorstCase {
        time,
        distance,
        ended,
        time_with: Vec::new(),
        distance_with: Vec::new(),
        longest: longest.clone(),
        farthest: farthest.clone(),
    };
    if !ended {
        return Ok(worst);
    }
    let mut moments: Vec<(u64, Moment)> =
        [longest, farthest].map(|s| ((s.at / sim.dt).round() as u64, s.moment)).to_vec();
    moments.sort_by_key(|m| m.0);
    moments.dedup_by_key(|m| m.0);
    let with = |changed: &[(String, f64)]| -> Result<Config, ConfigError> {
        let mut cfg = cfg.clone();
        changed.iter().try_for_each(|(path, v)| crate::analysis::set_bounded(&mut cfg, path, *v))?;
        Ok(cfg)
    };
    let mut take = |[longest, farthest]: [Stop; 2], ended: bool, changed: &[(String, f64)]| {
        worst.ended &= ended;
        if longest.time > worst.time {
            (worst.time, worst.time_with, worst.longest) = (longest.time, changed.to_vec(), longest);
        }
        if farthest.tool_distance > worst.distance {
            (worst.distance, worst.distance_with, worst.farthest) =
                (farthest.tool_distance, changed.to_vec(), farthest);
        }
    };
    let single = |run: usize| {
        let (path, low, high) = &bounds[run / 2];
        [(path.clone(), if run.is_multiple_of(2) { *low } else { *high })]
    };
    let alone = crate::analysis::on_all_cores(2 * bounds.len(), |run| {
        stops_at(entry, &with(&single(run))?, category, &moments).and_then(|(stops, _)| figures(&stops))
    });
    let alone = alone.into_iter().collect::<Result<Vec<_>, ConfigError>>()?;
    let mut corners: Vec<Vec<(String, f64)>> = Vec::new();
    for (figure, as_it_is) in [time, distance].into_iter().enumerate() {
        let worse = |run: &usize| if figure == 0 { alone[*run].0[0].time } else { alone[*run].0[1].tool_distance };
        let mut runs: Vec<usize> = (0..bounds.len())
            .map(|i| if worse(&(2 * i + 1)) > worse(&(2 * i)) { 2 * i + 1 } else { 2 * i })
            .filter(|run| worse(run) > as_it_is * (1.0 + 1e-9))
            .collect();
        // What matters most first, as the note names it.
        runs.sort_by(|a, b| worse(b).total_cmp(&worse(a)));
        let corner: Vec<(String, f64)> = runs.into_iter().map(|run| single(run)[0].clone()).collect();
        if !corner.is_empty() && !corners.contains(&corner) {
            corners.push(corner);
        }
    }
    for (run, (figures, ended)) in alone.into_iter().enumerate() {
        take(figures, ended, &single(run));
    }
    let studies = crate::analysis::on_all_cores(corners.len(), |k| study(entry, &with(&corners[k])?, category, grid));
    for (corner, study) in corners.iter().zip(studies) {
        let study = study?;
        let (most, ended) = figures(&study.stops)?;
        take(most, ended && study.whole, corner);
    }
    Ok(worst)
}

/// What the stops of one category come to, as rows; with `worst` also the worst case within the bounds.
pub fn findings(
    entry: &MachineEntry,
    cfg: &Config,
    category: StopCategory,
    grid: usize,
    worst: bool,
) -> Result<Findings, ConfigError> {
    findings_named(entry, cfg, cfg, category, grid, worst)
}

/// The names before resolution identify the manufacturer's emergency-stop rating.
pub(crate) fn findings_named(
    entry: &MachineEntry,
    named: &Config,
    cfg: &Config,
    category: StopCategory,
    grid: usize,
    worst: bool,
) -> Result<Findings, ConfigError> {
    let study = study(entry, cfg, category, grid)?;
    let (resolved, delay) = with_brake_delay(entry, cfg)?;
    let machine = (entry.build)(&resolved)?;
    let axes = machine.axes();
    let unit = if axes.iter().any(|a| a.unit == "m") { "m" } else { "rad" };
    let deceleration = if unit == "m" { "m/s²" } else { "rad/s²" };
    let most = |of: &dyn Fn(&Stop) -> f64| study.stops.iter().map(of).fold(0.0, f64::max);
    let ended = study.whole && study.stops.iter().all(|s| s.ended && !s.hard_stop);
    let limit = study.verdicts.iter().find(|v| v.check == "stopping-distance").map(|v| v.limit);
    let judged = |row: Finding, ended: bool| match limit {
        Some(limit) if ended => row.at_most(limit),
        Some(limit) => Finding { limit: Some(limit), ok: Some(false), ..row },
        None => row,
    };
    let mut found = Findings::new("stop-title");
    let time = if ended { most(&|s| s.time) } else { f64::NAN };
    found.rows.push(Finding::new("stopping_time", "", time, "s"));
    found.rows.push(judged(Finding::new("stopping_distance", "", most(&|s| s.tool_distance), unit), ended));
    for (k, a) in axes.iter().enumerate() {
        found.rows.push(Finding::new("axis_stopping_distance", a.id, most(&|s| s.axis_distance[k]), a.unit));
    }
    found.rows.push(Finding::new("stop_deceleration", "", most(&|s| s.peak_deceleration), deceleration));
    if let Some(link) = study.verdicts.iter().find(|v| v.check == "stop-dc-link") {
        let row = Finding::new("stop_dc_link", "", link.value, "V");
        found.rows.push(Finding { limit: Some(link.limit), ok: Some(link.ok), ..row });
        found.rows.push(Finding::new("stop_resistor_energy", "", most(&|s| s.resistor_energy), "J"));
    }
    let mut unrated = Vec::new();
    for (k, motor) in machine.motors().iter().enumerate() {
        let works = study.stops.iter().filter_map(|s| s.brake_work.get(k).copied().flatten());
        let Some(most) = works.reduce(f64::max) else { continue };
        let row = Finding::new("stop_brake_work", motor.id, most, "J");
        let judged = study.verdicts.iter().find(|v| v.check == "brake-work" && v.motor == Some(k));
        found.rows.push(match judged {
            Some(v) => Finding { limit: Some(v.limit), ok: Some(v.ok), ..row },
            None => {
                unrated.push(motor.id);
                row
            }
        });
    }
    if !unrated.is_empty() {
        found.note("stop-no-brake-work-limit", unrated.join(", "));
    }
    for motor in gear_findings(&study, named, &resolved, machine.motors())? {
        if motor.limit.is_none() {
            found.note("stop-no-gear-limit", motor.of.clone());
        }
        if let Some(k) = machine.motors().iter().position(|m| m.id == motor.of)
            && let Some((stop, peak)) = study.stops.iter().find_map(|s| {
                let peak = s.gear.get(k).copied().flatten()?;
                (peak.torque == motor.value).then_some((s, peak))
            })
        {
            found.rows.push(Finding::new("stop_gearbox_trigger", &motor.of, stop.at, "s"));
            found.rows.push(Finding::new("stop_gearbox_after", &motor.of, peak.after, "s"));
        }
        found.rows.push(motor);
    }
    let details = |found: &mut Findings, label: &str, stop: &Stop| {
        found.rows.push(Finding::new("stop_trigger", label, stop.at, "s"));
        found.rows.push(Finding::new("stop_held_share", label, stop.held_share, "1"));
        if let Some(after) = stop.brake_after {
            found.rows.push(Finding::new("stop_brake_after", label, after, "s"));
        }
        for (axis, rate) in axes.iter().zip(&stop.trigger_rates) {
            let unit = if axis.unit == "m" { "m/s" } else { "rad/s" };
            found.rows.push(Finding::new("stop_trigger_rate", format!("{label} {}", axis.id), *rate, unit));
        }
    };
    if let Some(stop) = study.stops.get(study.worst) {
        details(&mut found, "max-distance", stop);
    }
    if worst {
        let case = worst_case(entry, cfg, category, grid, &study)?;
        let time = if case.ended { case.time } else { f64::NAN };
        found.rows.push(Finding::new("stopping_time", "worst-case", time, "s"));
        found.rows.push(judged(Finding::new("stopping_distance", "worst-case", case.distance, unit), case.ended));
        details(&mut found, "worst-time", &case.longest);
        details(&mut found, "worst-distance", &case.farthest);
        note_worst(&mut found, &case);
    }
    if !ended {
        found.note(if study.whole { "safety-not-stopped" } else { "stop-pass-cut" }, "");
    }
    if let Some((key, detail)) = delay {
        found.note(key, detail);
    }
    practice::assumed(&mut found, cfg, STANDSTILL);
    Ok(found)
}

/// A single-fault stop comparison against the same machine and stop
/// settings. Refusals (e.g. no holding brake) and interrupted passes
/// remain in the output, rather than silently shrinking the test set.
pub struct Scenario {
    pub part: String,
    pub kind: String,
    pub outcome: Result<Study, ConfigError>,
}

/// Generate full-severity single faults at the start of the simulation.
/// PLC jitter alternates an overrun and normal scheduling in equal windows
/// of one slow PLC period. The separate bus jitter uses the config's own
/// delay distribution. No invented measurements or probabilities.
pub fn campaign(
    entry: &MachineEntry,
    cfg: &Config,
    category: StopCategory,
    grid: usize,
) -> Result<Vec<Scenario>, ConfigError> {
    let sim = Sim::new(entry, cfg)?;
    if cfg.get("fault").is_ok_and(|v| v.as_array().is_none_or(|a| !a.is_empty())) {
        return Err(ConfigError::Invalid("fault".into()));
    }
    let mut cases =
        vec![(String::new(), "reference"), ("fieldbus".into(), "frame_jitter"), ("fieldbus".into(), "plc_jitter")];
    for part in crate::inject::drive_parts(sim.machine.as_ref()) {
        for kind in part.kinds {
            if part.id == "brake"
                || part.id == "fieldbus"
                || part.id == "load_encoder"
                || matches!(
                    kind,
                    "encoder_freeze" | "encoder_noise" | "encoder_offset" | "current_gain" | "temperature_sensor_high"
                )
            {
                cases.push((part.id.clone(), kind));
            }
        }
    }
    let run = |part: &str, kind: &str| {
        let mut changed = cfg.clone();
        match kind {
            "reference" => {}
            "frame_jitter" => {
                cfg.positive("profile.fieldbus_jitter_cycles")?;
                changed.set("effects.fieldbus_jitter", true.into())?;
            }
            _ => {
                let mut fault = toml::Table::new();
                fault.insert("part".into(), part.into());
                fault.insert("severity".into(), 1.0.into());
                if kind == "plc_jitter" {
                    let slow = crate::inject::law(cfg, "plc_slow_cycles_at_full")?;
                    let period = 2. * slow.round() * cfg.positive("drive.position_cycle_s")?;
                    fault.insert("pattern".into(), "intermittent".into());
                    fault.insert("period_s".into(), period.into());
                    fault.insert("duty".into(), 0.5.into());
                    fault.insert("kind".into(), "plc_slow".into());
                } else {
                    fault.insert("kind".into(), kind.into());
                }
                crate::sim::set_config(entry, &mut changed, "fault", toml::Value::Array(vec![fault.into()]))?;
            }
        }
        study(entry, &changed, category, grid)
    };
    Ok(crate::analysis::on_all_cores(cases.len(), |i| {
        let (part, kind) = &cases[i];
        Scenario { part: part.clone(), kind: kind.to_string(), outcome: run(part, kind) }
    }))
}

/// Largest observed output torque of one motor. `complete` also requires
/// every motion and stop to finish without running into an end stop.
/// A missing emergency rating is never replaced with the cyclic rating.
#[derive(Debug, Clone)]
pub struct GearEnvelope {
    pub motor: String,
    pub triggers: usize,
    pub complete: bool,
    pub peak: Option<GearPeak>,
    pub trigger_s: f64,
    pub category: u8,
    pub settings: Vec<(String, f64)>,
    pub limit_at_peak: Option<f64>,
    /// Smallest limit minus torque over all triggers. Can be elsewhere
    /// than the largest torque if the gearbox ratio changes.
    pub reserve: Option<f64>,
}

impl GearEnvelope {
    pub fn passed(&self) -> Option<bool> {
        if self.reserve.is_some_and(|r| r < 0.) {
            Some(false)
        } else if !self.complete || self.peak.is_none() {
            None
        } else {
            self.reserve.map(|r| r >= 0.)
        }
    }
}

/// Search the full trigger grid and the speed and energy maxima of each
/// changed motion, in all three categories. Never reuse nominal trigger times
/// as a proxy for the peak of a different load or a delayed brake.
pub fn gear_envelope(
    entry: &MachineEntry,
    named: &Config,
    cfg: &Config,
    grid: usize,
    bounds: &[(String, f64, f64)],
    crossed: &[String],
) -> Result<Vec<GearEnvelope>, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let mut cases = crate::analysis::endpoint_cases(bounds, crossed)?;
    cases.insert(0, Vec::new());
    let machine = (entry.build)(cfg)?;
    let mut out: Vec<_> = machine
        .motors()
        .iter()
        .map(|m| GearEnvelope {
            motor: m.id.into(),
            triggers: 0,
            complete: true,
            peak: None,
            trigger_s: 0.,
            category: 0,
            settings: vec![],
            limit_at_peak: None,
            reserve: None,
        })
        .collect();
    let mut limits_known = vec![true; out.len()];
    let mut any = vec![false; out.len()];
    // Bound memory independently of the size of the parameter design.
    for batch in (0..3 * cases.len()).collect::<Vec<_>>().chunks(crate::analysis::threads()) {
        let studies = crate::analysis::on_all_cores(batch.len(), |i| {
            let job = batch[i];
            let mut changed = cfg.clone();
            for (key, value) in &cases[job / 3] {
                crate::analysis::set_bounded(&mut changed, key, *value)?;
            }
            let category = StopCategory::from_number((job % 3) as u8).unwrap();
            let found = study(entry, &changed, category, grid)?;
            Ok::<_, ConfigError>((changed, found))
        });
        for (&job, result) in batch.iter().zip(studies) {
            let (changed, found) = result?;
            for (k, row) in out.iter_mut().enumerate() {
                let own = crate::catalog::motor_config(&changed, &row.motor)?;
                let limit = own
                    .f64("gearbox.ratio")
                    .ok()
                    .and_then(|r| crate::catalog::emergency_torque(named, &row.motor, r))
                    .filter(|v| v.is_finite() && *v > 0.);
                limits_known[k] &= limit.is_some();
                row.complete &= found.whole && !found.stops.is_empty();
                for s in &found.stops {
                    row.triggers += 1;
                    row.complete &= s.ended && !s.hard_stop;
                    let Some(peak) = s.gear.get(k).copied().flatten() else {
                        row.complete = false;
                        continue;
                    };
                    any[k] = true;
                    if !peak.torque.is_finite() || !peak.after.is_finite() {
                        row.complete = false;
                        continue;
                    }
                    if let Some(max) = limit {
                        let reserve = max - peak.torque;
                        row.reserve = Some(row.reserve.map_or(reserve, |r| r.min(reserve)));
                    }
                    if row.peak.is_none_or(|p| peak.torque > p.torque) {
                        row.peak = Some(peak);
                        row.trigger_s = s.at;
                        row.category = (job % 3) as u8;
                        row.settings = cases[job / 3].clone();
                        row.limit_at_peak = limit;
                    }
                }
            }
        }
    }
    for (row, known) in out.iter_mut().zip(limits_known) {
        if !known && row.reserve.is_some_and(|r| r >= 0.) {
            row.reserve = None;
        }
    }
    Ok(out.into_iter().zip(any).filter_map(|(row, seen)| seen.then_some(row)).collect())
}

/// One row per gearbox. The governing trigger can differ from the farthest stop.
/// The limit is a manufacturer's emergency torque, not a permitted repetitive load.
pub fn gear_findings(
    study: &Study,
    named: &Config,
    resolved: &Config,
    motors: &[sim_core::MotorInfo],
) -> Result<Vec<Finding>, ConfigError> {
    let complete = study.whole && study.stops.iter().all(|s| s.ended && !s.hard_stop);
    let mut out = Vec::new();
    for (k, motor) in motors.iter().enumerate() {
        let mut values = study.stops.iter().filter_map(|s| s.gear.get(k).copied().flatten());
        let Some(first) = values.next() else { continue };
        let peak = values.fold(first, |mut best, p| {
            best.observe(p.torque, p.after);
            best
        });
        let own = crate::catalog::motor_config(resolved, motor.id)?;
        let limit = own.f64("gearbox.ratio").ok().and_then(|r| crate::catalog::emergency_torque(named, motor.id, r));
        let mut row = Finding::new("stop_gearbox_peak", motor.id, peak.torque, "N m");
        row.limit = limit;
        let every_trigger = study.stops.iter().all(|s| s.gear.get(k).is_some_and(Option::is_some));
        row.ok = limit.map(|max| complete && every_trigger && peak.torque.is_finite() && peak.torque <= max);
        out.push(row);
    }
    Ok(out)
}

const STANDSTILL: [&str; 5] = [
    "safety.standstill_speed_m_s",
    "safety.standstill_speed_rad_s",
    "safety.standstill_window_m",
    "safety.standstill_window_rad",
    "safety.brake_torque_low_share",
];

/// Says what the worst case was found with, including every changed input at round-trip precision.
pub(crate) fn note_worst(found: &mut Findings, case: &WorstCase) {
    let shown =
        |of: &[(String, f64)]| of.iter().map(|(path, v)| format!("{path} = {v}")).collect::<Vec<_>>().join(", ");
    if !case.time_with.is_empty() {
        found.note("stop-worst-time", shown(&case.time_with));
    }
    if !case.distance_with.is_empty() && case.distance_with != case.time_with {
        found.note("stop-worst-distance", shown(&case.distance_with));
    }
    if !case.ended {
        found.note("stop-worst-not-ended", "");
    }
    found.note("stop-worst-search", "");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reversal_between_millisecond_samples_counts_at_the_first_peak() {
        let mut peak = GearPeak::default();
        for (i, t) in [1., -5., 5., 2.].into_iter().enumerate() {
            peak.observe(t, i as f64 * 62.5e-6);
        }
        assert_eq!((peak.torque, peak.after), (5., 62.5e-6));
        peak.observe(f64::NAN, 0.001);
        peak.observe(10., 0.002);
        assert!(peak.torque.is_nan());
    }

    /// 10 mm/s and 1 mm. A swing of 0.3 mm at 25 Hz is 0.0003 * 2 pi * 25 = 47 mm/s fast: it stands once it has turned,
    /// its whole swing being 0.6 mm. One of 0.8 mm swings 1.6 mm and moves; with no window the small one does too.
    #[test]
    fn standing_is_a_low_speed_and_no_ringing() {
        let mut axis = Standstill::new(0.01, 1e-3);
        assert!(axis.moves(0.100, 0.04) && !axis.moves(0.101, 0.009));
        let last = |amplitude: f64, window: f64| {
            let (w, dt) = (2.0 * std::f64::consts::PI * 25.0, 1e-4);
            let mut axis = Standstill::new(0.01, window);
            let swing = |t: f64| (0.1 + amplitude * (w * t).sin(), amplitude * w * (w * t).cos());
            let moved: Vec<bool> = (0..2000).map(|i| swing(i as f64 * dt)).map(|(x, v)| axis.moves(x, v)).collect();
            moved.iter().rposition(|m| *m).unwrap() as f64 * dt
        };
        // An axis let go that sinks with 0.05 m/s^2: 5 mm/s after the first 0.1 s, and 10 after the second. One that
        // comes to rest from 5 mm/s stands, and so does one that swings within its window.
        let mut sinks = Standstill::new(0.01, 1e-3);
        assert!(!sinks.moves(0.00025, 0.005) && sinks.creeps(0.00025, 0.005) && sinks.creeps(0.001, 0.01));
        let mut rests = Standstill::new(0.01, 1e-3);
        rests.waited = 0.005;
        assert!(!rests.creeps(0.1, 0.002));
        let mut swings = Standstill::new(0.01, 1e-3);
        assert!(!swings.moves(0.1, 0.004) && !swings.moves(0.1, -0.001) && !swings.creeps(0.1001, -0.006));
        // Slower than 10 mm/s before its first turn, where cos(w t) = 0.01 / (3e-4 * 157.08) = 0.2122: at 8.64 ms.
        assert!((last(3e-4, 1e-3) - 8.64e-3).abs() < 1.5e-4, "{}", last(3e-4, 1e-3));
        assert!(last(8e-4, 1e-3) > 0.18 && last(3e-4, 0.0) > 0.18);
    }
}
