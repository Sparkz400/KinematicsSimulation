//! The two supply networks over time, on the config's own cycle or path. The mains: what a dip, an outage and all axes
//! accelerating at once do to the DC links behind the line's resistance, whether the drives run on, and how far the axes
//! travel until they stand. The 24 V network: whether the supply, its fuses and its cables suffice, whether a holding brake
//! at the end of its motor cable gets enough voltage to open in time, and what a short circuit in one branch leaves of
//! the others. And both joined: the 24 V supply holds up for some milliseconds only, then the brakes fall in, moving or not.
//! Settings: `[mains]`, `[supply_24v]` and `[wiring]` (`practice`). Means over milliseconds: no EMC, no switching spikes.

use crate::control::{Command, StopCategory};
use crate::drive::COPPER;
use crate::electrics::{self, Laid, METHODS, conductor};
use crate::finding::{Finding, Findings};
use crate::practice::{assumed, choice, keys_of, number, per_motor, positive, value};
use crate::report::Plot;
use crate::sim::{Sim, Snapshot};
use crate::stop::{STANDING_S, Standstill, passed, passing, standstill, started};
use crate::{catalog, fault};
use sim_core::{Config, ConfigError, MachineEntry};
use std::f64::consts::PI;

/// What switches a branch of the 24 V network off: an electronic module, or a miniature circuit breaker B or C.
pub const PROTECTIONS: [&str; 3] = ["electronic", "breaker-b", "breaker-c"];
/// The values an electronic module is set to, and the rated currents of breakers, A.
const SET_VALUES: [f64; 13] = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0];
const BREAKERS: [f64; 12] = [1.0, 2.0, 3.0, 4.0, 6.0, 10.0, 13.0, 16.0, 20.0, 25.0, 32.0, 40.0];
/// An electronic module holds a branch to this multiple of its set value and switches it off after some 100 ms; up to it
/// after some 5 s (Siemens SITOP PSE200U, manual 12.2014).
const LIMITED: f64 = 1.5;
const LIMITED_OFF_S: f64 = 0.1;
const OVERLOAD_OFF_S: f64 = 5.0;
/// [estimate] A breaker's magnetic trip needs that much more direct than alternating current.
const DIRECT: f64 = 1.5;
/// How long the current has to flow for a breaker's magnetic trip, s (Phoenix Contact, SFB technology), and how long a
/// supply gives its short-time current for (SITOP PSU8200: 25 ms).
const MAGNETIC_S: f64 = 0.015;
const SHORT_TIME_S: f64 = 0.025;
/// How long a branch may take to switch a short circuit off where the others keep their voltage, s: a fixed connection's.
const OFF_WITHIN_S: f64 = 5.0;
/// How long a drive's electronics run on without 24 V, s (Siemens S210, fault F30040).
const DRIVE_BRIDGES_S: f64 = 0.003;
/// How long a run goes on after the mains are back, how long one without them is followed until a drive trips, and how long
/// at most until the axes stand (and a dip may last), s.
const AFTER_DIP_S: f64 = 0.5;
const LONGEST_RIDE_S: f64 = 2.0;
const LONGEST_STOP_S: f64 = 10.0;

/// A 24 V supply, currents in A: rated, what it limits a lasting overload to, what it gives for 5 s and for 25 ms; how long
/// it holds up at the rated current without mains, and the least share of the mains voltage it runs on.
#[derive(Debug, Clone, PartialEq)]
pub struct Supply24 {
    pub name: String,
    pub rated: f64,
    pub overload: f64,
    pub boost: f64,
    pub short_time: f64,
    pub hold_up_s: f64,
    pub least_input: f64,
}

/// The catalogue's 24 V supplies for `phases`, the smallest first.
fn supplies(phases: i64) -> Vec<Supply24> {
    let mut all: Vec<Supply24> = catalog::rows(catalog::table("siemens/power_supplies_24v.csv"))
        .iter()
        .filter(|r| catalog::number(r, "phases") == Some(phases as f64))
        .filter_map(|r| {
            let of = |column| catalog::number(r, column);
            Some(Supply24 {
                name: r.get("part_number")?.to_string(),
                rated: of("rated_current_a")?,
                overload: of("overload_current_a")?,
                boost: of("boost_current_a")?,
                short_time: of("short_time_current_a")?,
                hold_up_s: of("hold_up_s")?,
                least_input: of("min_input_v")? / of("rated_input_v")?,
            })
        })
        .collect();
    all.sort_by(|a, b| a.rated.total_cmp(&b.rated));
    all
}

/// The voltage a load of constant power (`amps` at 24 V) has at the end of a loop of `ohm` from `source` V: the upper root of
/// V (source - V) / ohm = P. 0 where the cable does not carry the power at any voltage.
pub fn at_electronics(source: f64, ohm: f64, amps: f64) -> f64 {
    let root = source * source - 4.0 * ohm * 24.0 * amps;
    if root < 0.0 { 0.0 } else { 0.5 * (source + root.sqrt()) }
}

/// The same for a coil, whose resistance is 24 V over `amps`.
pub fn at_coil(source: f64, ohm: f64, amps: f64) -> f64 {
    source / (1.0 + ohm * amps / 24.0)
}

/// How many times its cold resistance (20 °C, at which makers give its current) a brake's coil has at `warm_c`.
pub fn warm_coil(warm_c: f64) -> f64 {
    1.0 + COPPER * (warm_c - 20.0)
}

/// How long a holding brake takes to open at `volts`, s, its coil as warm as `release_s` and `pulls_in` hold for. Its coil's current rises as 1 - e^(-t / tau) towards volts / R and
/// opens it once it is what `pulls_in` V would settle at; tau so that it takes the printed `release_s` at `least` V, the
/// lowest voltage its data hold for. It never opens at `pulls_in` or below.
pub fn opening_time(release_s: f64, least: f64, pulls_in: f64, volts: f64) -> f64 {
    let taus = |v: f64| if v > pulls_in { -(1.0 - pulls_in / v).ln() } else { f64::INFINITY };
    release_s * taus(volts) / taus(least)
}

/// How long a branch's protection takes to switch `amps` off, s.
pub fn off_after(protection: usize, rated: f64, amps: f64) -> f64 {
    let times = amps / rated;
    match protection {
        // To a rounding: the module itself holds the current there.
        0 if times >= LIMITED - 1e-9 => LIMITED_OFF_S,
        0 if times > 1.0 => OVERLOAD_OFF_S,
        0 => f64::INFINITY,
        _ if times >= DIRECT * [5.0, 10.0][protection - 1] => MAGNETIC_S,
        // The bimetal (IEC 60898-1, Table 7), up to 32 A.
        _ if times >= 2.55 => 60.0,
        _ if times >= 1.45 => 3600.0,
        _ => f64::INFINITY,
    }
}

/// The smallest protection that holds `steady` A for long and `peak` A for less than a second; a breaker's bimetal carries
/// `keeps` of its rated current in a warm cabinet (`electrics::breaker_derating`), a module what it is set to.
fn protect(protection: usize, steady: f64, peak: f64, keeps: f64) -> f64 {
    let steady = if protection == 0 { steady } else { steady / keeps };
    let (sizes, times): (&[f64], f64) =
        if protection == 0 { (&SET_VALUES, LIMITED) } else { (&BREAKERS, [3.0, 5.0][protection - 1]) };
    sizes.iter().copied().find(|r| *r >= steady && times * r >= peak).unwrap_or(f64::NAN)
}

/// A short circuit behind `ohm` of cable: the voltage it leaves at the supply, V, and how long it lasts, s. `others` A
/// flow into the other branches.
pub fn short_circuit(supply: &Supply24, volts: f64, ohm: f64, protection: usize, rated: f64, others: f64) -> [f64; 2] {
    let wanted = if protection == 0 { (volts / ohm).min(LIMITED * rated) } else { volts / ohm };
    let given = |most: f64| wanted.min((most - others).max(0.0));
    let left = |amps: f64| if amps < wanted { amps * ohm } else { volts };
    // The short-time current first; what it does not trip has to be tripped by what the supply gives for long.
    let first = off_after(protection, rated, given(supply.short_time));
    if first <= SHORT_TIME_S {
        return [left(given(supply.short_time)), first];
    }
    let amps = given(supply.overload);
    // An electronic module switches off at once where the voltage collapses.
    let off =
        if protection == 0 && left(amps) < 20.0 && amps > rated { 0.0 } else { off_after(protection, rated, amps) };
    [left(amps), off]
}

/// The voltage of a DC link that `open` V behind `ohm` holds under a lasting `power`, V; 0 where the line does not carry it.
pub fn under_load(open: f64, ohm: f64, power: f64) -> f64 {
    let root = open * open - 4.0 * ohm * power;
    if root < 0.0 { 0.0 } else { 0.5 * (open + root.sqrt()) }
}

/// The resistance the mains have as the DC link sees them, ohm: the cable's out and back, and the reactance in front, whose
/// voltage is lost while the current goes over from one diode to the next (3 / pi of it for three phases, 2 / pi for one).
pub fn line_ohm(cable_ohm: f64, reactance: f64, phases: i64) -> f64 {
    2.0 * cable_ohm + if phases == 1 { 2.0 } else { 3.0 } / PI * reactance
}

/// What happens to the mains in a run: the share of its voltage left, for how long, after what time the control starts the
/// guided stop, and how long the 24 V hold.
#[derive(Debug, Clone, Copy)]
struct Event {
    share: f64,
    lasts: f64,
    stop_after: Option<f64>,
    holds_24v: f64,
}

/// One run after an event, a value every millisecond.
#[derive(Debug, Clone, Default)]
struct Course {
    time: Vec<f64>,
    /// The lowest DC link, the 24 V, and the fastest motor in share of its rated speed.
    link: Vec<f64>,
    held: Vec<f64>,
    speed: Vec<f64>,
    pose: Vec<Vec<f64>>,
    /// Until the axes stood: the lowest DC link, and when a drive switched off on it.
    lowest: f64,
    tripped: Option<f64>,
    /// How far the tool and each axis got, and when all axes stood.
    way: f64,
    axes: Vec<f64>,
    stood: Option<f64>,
    /// The fastest motor with a brake as its brake fell in, in rad/s (m/s).
    brake_at: Option<f64>,
}

/// The machine on the mains.
struct Plant {
    sim: Sim,
    /// The DC link's voltage without load, and the line's resistance.
    open: f64,
    ohm: f64,
    slow: Vec<[f64; 2]>,
    /// Per motor whether it has a brake, and its rated speed.
    braked: Vec<bool>,
    rated: Vec<f64>,
    metres: Vec<bool>,
}

impl Plant {
    fn new(entry: &MachineEntry, cfg: &Config, ohm: f64, braked: &[bool]) -> Result<Self, ConfigError> {
        let sim = started(entry, cfg)?;
        let axes = sim.machine.axes();
        let any = axes.iter().any(|a| a.unit == "m");
        Ok(Self {
            open: sim.control.drive_params().bus_voltage,
            ohm,
            slow: standstill(cfg, axes)?,
            braked: braked.to_vec(),
            rated: (0..braked.len()).map(|k| sim.control.drive_params_of(k).rated_speed).collect(),
            metres: axes.iter().map(|a| !any || a.unit == "m").collect(),
            sim,
        })
    }

    /// One step with `share` of the mains' voltage there; the power drawn from them, W.
    fn step(&mut self, share: f64) -> f64 {
        self.sim.step();
        self.sim.control.charge_links(share * self.open, self.ohm)
    }

    fn link(&self) -> f64 {
        self.sim.control.drives.iter().map(|d| d.dc_voltage).fold(f64::INFINITY, f64::min)
    }

    fn speeds(&self) -> Vec<f64> {
        let (mut at, mut speed) = (vec![0.0; self.rated.len()], vec![0.0; self.rated.len()]);
        self.sim.machine.motor_state(&self.sim.state, &mut at, &mut speed);
        speed
    }

    /// The fastest motor, in share of its rated speed.
    fn fastest(&self) -> f64 {
        self.speeds().iter().zip(&self.rated).map(|(v, r)| v.abs() / r).fold(0.0, f64::max)
    }

    fn tool(&self) -> (Vec<f64>, Vec<f64>) {
        let (mut pose, mut rate) = (vec![0.0; self.metres.len()], vec![0.0; self.metres.len()]);
        self.sim.machine.tool_state(&self.sim.state, &mut pose, &mut rate);
        (pose, rate)
    }

    /// How far the tool is from one place to another, over the axes in metres (all of a machine without one).
    fn apart(&self, a: &[f64], b: &[f64]) -> f64 {
        let each = a.iter().zip(b).zip(&self.metres).filter(|(_, m)| **m);
        each.map(|((a, b), _)| (a - b).powi(2)).sum::<f64>().sqrt()
    }

    /// Runs on from `at` with `event`, for `most` s, or until the axes stand (`until_standing`), or until a drive switches off.
    fn run(&mut self, at: &Snapshot, event: Event, most: f64, until_standing: bool) -> Result<Course, ConfigError> {
        self.sim.restore(at)?;
        if event.share == 0.0 {
            self.sim.control.set_supply_fault("regen_failed", 1.0, 1.0);
        }
        let dt = self.sim.dt;
        let every = (1e-3 / dt).round().max(1.0) as u64;
        let (from, _) = self.tool();
        let mut out = Course { lowest: self.link(), axes: vec![0.0; from.len()], ..Default::default() };
        let mut stands: Vec<Standstill> = self.slow.iter().map(|[v, window]| Standstill::new(*v, *window)).collect();
        let (mut steps, mut still, mut stopping) = (0u64, 0.0, false);
        let mut brake = self.sim.control.brake_engaged();
        while (steps as f64) * dt < most {
            let t = steps as f64 * dt;
            if !stopping && event.stop_after.is_some_and(|after| t >= after) {
                stopping = true;
                // Refused where the drives are off already.
                let _ = self.sim.command(Command::Halt(StopCategory::One));
            }
            let dark = t >= event.holds_24v && t < event.lasts.max(event.holds_24v + DRIVE_BRIDGES_S + dt);
            if dark && t >= event.holds_24v + DRIVE_BRIDGES_S && self.sim.control.enabled() {
                // The brakes have been without voltage for as long as the drives bridged it.
                self.sim.control.brake_late[0] = -DRIVE_BRIDGES_S;
                let _ = self.sim.command(Command::Disable);
            }
            self.step(if t < event.lasts { event.share } else { 1.0 });
            steps += 1;
            let engaged = self.sim.control.brake_engaged();
            if engaged && !brake {
                let of_braked = self.speeds().into_iter().zip(&self.braked).filter(|(_, b)| **b);
                out.brake_at = of_braked.map(|(v, _)| v.abs()).reduce(f64::max).or(out.brake_at);
            }
            brake = engaged;
            out.lowest = out.lowest.min(self.link());
            let (pose, rate) = self.tool();
            out.way = out.way.max(self.apart(&pose, &from));
            for ((way, x), x0) in out.axes.iter_mut().zip(&pose).zip(&from) {
                *way = way.max((x - x0).abs());
            }
            if steps.is_multiple_of(every) {
                crate::analysis::check_cancelled();
                out.time.push(steps as f64 * dt);
                out.link.push(self.link());
                out.held.push(if dark { 0.0 } else { 1.0 });
                out.speed.push(self.fastest());
                out.pose.push(pose.clone());
            }
            if out.tripped.is_none() && self.sim.control.fault.is_some() {
                out.tripped = Some(steps as f64 * dt);
                if !until_standing && event.stop_after.is_none() && event.lasts >= most {
                    break;
                }
            }
            // Every axis is looked at: each keeps where it turned.
            let mut moving = false;
            for (stand, (x, v)) in stands.iter_mut().zip(pose.iter().zip(&rate)) {
                moving |= stand.moves(*x, *v);
            }
            still = if moving { 0.0 } else { still + dt };
            if until_standing && still >= STANDING_S && !self.sim.control.enabled() {
                out.stood = Some((steps as f64 * dt - still).max(0.0));
                break;
            }
        }
        self.sim.check()?;
        Ok(out)
    }
}

/// One branch of the 24 V network.
struct Branch {
    name: &'static str,
    /// A: for long, and for less than a second.
    steady: f64,
    peak: f64,
    /// Its longest cable, m, and the current of the load at its end.
    length: f64,
    at_end: f64,
    /// The least voltage its loads work on, V.
    least: f64,
    /// Coils, not electronics.
    coils: bool,
    /// The cross-section where it is given or fixed, else 0.
    mm2: f64,
}

/// `named` is the config whose `[parts]` still name the drives, `cfg` the same with its parts put in (`catalog::resolve`).
pub fn study(entry: &MachineEntry, named: &Config, cfg: &Config) -> Result<Findings, ConfigError> {
    let mut found = Findings::new("networks-title");
    let cfg = catalog::resolve(entry, cfg)?;
    let feed = electrics::study(entry, named, &cfg)?;
    let of_feed = |quantity: &str| feed.get(quantity, "").map_or(f64::NAN, |r| r.value);
    let to_amps = electrics::to_amps(&cfg)?;
    let phases = electrics::phases(&cfg)?;

    // The machine with its DC links, the voltage they switch off at, and its brakes' delays.
    let mut with = cfg.clone();
    with.set("effects.dc_link", true.into())?;
    // Without it a drive gives its torque on any voltage.
    if cfg.get("effects.voltage_limit").is_ok() {
        with.set("effects.voltage_limit", true.into())?;
    }
    let motors: Vec<&'static str> = (entry.build)(&cfg)?.motors().iter().map(|m| m.id).collect();
    let n = motors.len();
    let brakes_on = cfg.bool("effects.holding_brake").unwrap_or(false);
    let own = motors.iter().map(|id| catalog::motor_config(&cfg, id)).collect::<Result<Vec<_>, _>>()?;
    let braked: Vec<bool> =
        own.iter().map(|c| brakes_on && c.f64("motor.brake_torque_nm").unwrap_or(0.0) > 0.0).collect();
    let has_brakes = braked.contains(&true);
    let (mut with, delay) = crate::stop::with_brake_delay(entry, &with)?;
    if let Some((key, detail)) = delay {
        found.note(key, detail);
    }
    let open = Sim::new(entry, &with)?.control.drive_params().bus_voltage;
    if cfg.get("ratings.dc_link_undervoltage_v").is_err() {
        let share = positive(&cfg, "mains.undervoltage_share")?;
        catalog::set_or_add(&mut with, "ratings.dc_link_undervoltage_v", share * open)?;
    }
    let least_link = with.positive("ratings.dc_link_undervoltage_v")?;

    // The line up to the drives.
    let volts = positive(&cfg, "wiring.line_voltage_v")?;
    let to_earth = volts / (phases as f64).sqrt();
    let reactance = to_earth / (1e3 * positive(&cfg, "wiring.supply_short_circuit_ka")?);
    let (mm2, length) = (of_feed("supply_cable_section"), number(&cfg, "wiring.supply_cable_length_m", 0.0)?);
    let ohm = line_ohm(if mm2 > 0.0 { conductor(length, mm2) } else { 0.0 }, reactance, phases);
    let lost_and_other = of_feed("drive_loss") + number(&cfg, "wiring.other_power_w", 0.0)?;

    // A pass: the powers, the DC links, and the moments a failure of the mains is worst at.
    let mut plant = Plant::new(entry, &with, ohm, &braked)?;
    let axes = plant.sim.machine.axes().to_vec();
    let every = (1e-3 / plant.sim.dt).round().max(1.0) as u64;
    let shared = plant.sim.control.drive_params().shared_dc_link;
    let mut pass = Course { lowest: f64::INFINITY, ..Default::default() };
    let (mut line, mut drawn) = (Vec::new(), 0.0);
    let (mut switched, mut gripped) = (Vec::new(), false);
    let mut powers = vec![(0.0, 0.0f64); n];
    // The value that chose a moment, and the step: each axis at its fastest, the largest energy, the highest power.
    let mut moments = vec![(f64::NEG_INFINITY, 0u64); axes.len() + 2];
    while passing(&plant.sim)? {
        drawn += plant.step(1.0);
        plant.sim.check()?;
        for (power, d) in powers.iter_mut().zip(&plant.sim.control.drives) {
            power.0 += d.power;
        }
        let step = plant.sim.step;
        if !step.is_multiple_of(every) {
            continue;
        }
        crate::analysis::check_cancelled();
        let sum: f64 = powers.iter().map(|p| p.0).sum();
        for (sum, most) in &mut powers {
            *most = most.max(*sum / every as f64);
            *sum = 0.0;
        }
        let (_, rate) = plant.tool();
        let energy = plant.sim.machine.energy(&plant.sim.state);
        for (best, now) in moments.iter_mut().zip(rate.iter().map(|v| v.abs()).chain([energy, sum])) {
            if now > best.0 {
                *best = (now, step);
            }
        }
        pass.lowest = pass.lowest.min(plant.link());
        pass.time.push(plant.sim.time());
        pass.link.push(plant.link());
        pass.speed.push(plant.fastest());
        line.push(to_amps * (drawn / every as f64 + lost_and_other));
        drawn = 0.0;
        let grips = plant.sim.control.payload_attached;
        gripped |= grips;
        let valves = plant.sim.machine.valves().iter().filter(|(_, command)| *command != 0.0).count();
        switched.push(valves + usize::from(grips));
    }
    let whole = passed(&plant.sim);

    // The 24 V network: its loads.
    let at = |key: &str| number(&cfg, &format!("supply_24v.{key}"), 0.0);
    let (pull_in, hold) = (
        per_motor(&cfg, "supply_24v.brake_opening_a", n, 0.0)?,
        per_motor(&cfg, "supply_24v.brake_holding_a", n, 0.0)?,
    );
    let of_brakes = |amps: &[f64]| amps.iter().zip(&braked).filter(|(_, b)| **b).map(|(a, _)| a).sum::<f64>();
    let lengths = per_motor(&cfg, "wiring.motor_cable_length_m", n, 0.0)?;
    let valve = at("valve_a")?;
    let count = plant.sim.machine.valves().len() + usize::from(gripped);
    let control = at("controller_least_v")?;
    let brake_least = at("brake_least_v")?;
    let (source, tolerance) = (positive(&cfg, "supply_24v.voltage_v")?, at("tolerance")?);
    let lowest_source = source * (1.0 - tolerance);
    let brake_mm2 = positive(&cfg, "supply_24v.brake_core_mm2")?;
    let electronics = at("drive_a")? * n as f64;
    let mut branches = vec![
        Branch {
            name: "controller",
            steady: at("controller_a")?,
            peak: at("controller_a")?,
            length: at("controller_cable_m")?,
            at_end: at("controller_a")?,
            least: control,
            coils: false,
            mm2: at("controller_cable_mm2")?,
        },
        Branch {
            name: "drives",
            steady: electronics,
            peak: electronics,
            length: at("drives_cable_m")?,
            at_end: electronics,
            least: at("drive_least_v")?,
            coils: false,
            mm2: at("drives_cable_mm2")?,
        },
        Branch {
            name: "valves",
            steady: count as f64 * valve,
            peak: count as f64 * valve,
            length: at("valves_cable_m")?,
            at_end: count as f64 * valve,
            least: at("valve_least_v")?,
            coils: true,
            mm2: at("valves_cable_mm2")?,
        },
        Branch {
            name: "other",
            steady: at("other_a")?,
            peak: at("other_a")?,
            length: at("other_cable_m")?,
            at_end: at("other_a")?,
            least: at("other_least_v")?,
            coils: true,
            mm2: at("other_cable_mm2")?,
        },
    ];
    if has_brakes {
        // The brake whose cable takes most of the voltage.
        let far = (0..n)
            .filter(|k| braked[*k])
            .max_by(|a, b| (lengths[*a] * pull_in[*a]).total_cmp(&(lengths[*b] * pull_in[*b])));
        let far = far.unwrap_or(0);
        branches.push(Branch {
            name: "brakes",
            steady: of_brakes(&hold),
            peak: of_brakes(&pull_in),
            length: lengths[far],
            at_end: pull_in[far],
            least: brake_least,
            coils: true,
            mm2: brake_mm2,
        });
    }
    branches.retain(|b| b.peak > 0.0);
    let base: f64 = branches.iter().filter(|b| b.name != "valves").map(|b| b.steady).sum();
    let steady: f64 = branches.iter().map(|b| b.steady).sum();
    // Switching on: everything there and all brakes opened together.
    let peak = steady + of_brakes(&pull_in) - of_brakes(&hold);
    let rated = at("rated_current_a")?;
    let choice_of = supplies(phases);
    let chosen = if rated > 0.0 {
        Supply24 {
            name: String::new(),
            rated,
            overload: rated * positive(&cfg, "supply_24v.overload")?,
            boost: rated * positive(&cfg, "supply_24v.boost")?,
            short_time: rated * positive(&cfg, "supply_24v.short_time")?,
            hold_up_s: at("hold_up_s")?,
            least_input: at("least_input_share")?,
        }
    } else {
        let fits = |s: &&Supply24| s.rated >= steady && s.boost >= peak;
        let chosen = choice_of.iter().find(fits).or(choice_of.last()).cloned();
        chosen.ok_or_else(|| ConfigError::Invalid("wiring.phases".into()))?
    };
    // What its capacitors hold at the rated current lasts longer with less.
    let holds = chosen.hold_up_s * chosen.rated / steady.max(0.01 * chosen.rated) + at("buffer_s")?;
    let holds_at = |share: f64| if share < chosen.least_input { holds } else { f64::INFINITY };

    // The same moments on the run again, a failure started from each.
    let mut steps: Vec<u64> = moments.iter().filter(|m| m.0 > f64::NEG_INFINITY).map(|m| m.1).collect();
    steps.sort_unstable();
    steps.dedup();
    let mut plant = Plant::new(entry, &with, ohm, &braked)?;
    let mut kept = Vec::new();
    for step in steps {
        while plant.sim.step < step {
            plant.step(1.0);
        }
        plant.sim.check()?;
        kept.push((plant.sim.time(), plant.sim.snapshot()));
    }
    let (share, lasts) = (number(&cfg, "mains.dip_share", 0.0)?, positive(&cfg, "mains.dip_s")?);
    if share > 1.0 {
        return Err(ConfigError::Invalid("mains.dip_share".into()));
    }
    if lasts > LONGEST_STOP_S {
        return Err(ConfigError::Invalid("mains.dip_s".into()));
    }
    let detected = number(&cfg, "mains.outage_detection_s", 0.0)?;
    let guided = value(&cfg, "mains.outage_stop")?;
    let guided = guided.as_bool().ok_or_else(|| ConfigError::Invalid("mains.outage_stop".into()))?;
    let dip = Event { share, lasts, stop_after: None, holds_24v: holds_at(share) };
    let none = Event { share: 1.0, lasts: 0.0, stop_after: None, holds_24v: f64::INFINITY };
    let ride = Event { share: 0.0, lasts: f64::INFINITY, stop_after: None, holds_24v: f64::INFINITY };
    let outage = Event { stop_after: guided.then_some(detected), holds_24v: holds_at(0.0), ..ride };
    let (mut dips, mut rides, mut outages) = (Vec::new(), Vec::new(), Vec::new());
    crate::analysis::plan_steps(4 * kept.len());
    for (time, at) in &kept {
        let as_ever = plant.run(at, none, lasts + AFTER_DIP_S, false)?;
        let dipped = plant.run(at, dip, lasts + AFTER_DIP_S, false)?;
        let off = dipped.pose.iter().zip(&as_ever.pose).map(|(a, b)| plant.apart(a, b)).fold(0.0, f64::max);
        dips.push((*time, off, dipped));
        rides.push(plant.run(at, ride, LONGEST_RIDE_S, false)?);
        outages.push((*time, plant.run(at, outage, LONGEST_STOP_S, true)?));
        (0..4).for_each(|_| crate::analysis::step_done());
    }

    // The mains' rows.
    let metre = if axes.iter().any(|a| a.unit == "m") { "m" } else { "rad" };
    let mut row = |finding: Finding| found.rows.push(finding);
    let cycle = Finding::new("link_lowest", "cycle", pass.lowest, "V").at_least(least_link);
    // What comes after the drives switched off was not looked at.
    row(Finding { ok: cycle.ok.map(|ok| ok && whole), ..cycle });
    let together: f64 = powers.iter().map(|p| p.1).sum();
    let efficiency = plant.sim.control.drive_params().line_efficiency;
    let fuse = of_feed("fuse");
    let all = to_amps * (together / efficiency + lost_and_other);
    row(Finding::new("line_current", "all-axes", all, "A").at_most(electrics::TRIPS_AT_ONCE * fuse));
    row(Finding::new("link_lowest", "all-axes", under_load(open, ohm, together / efficiency), "V").at_least(least_link));
    let lowest = dips.iter().map(|d| d.2.lowest).fold(f64::INFINITY, f64::min);
    row(Finding::new("link_lowest", "dip", lowest, "V").at_least(least_link));
    let worst_dip = (0..dips.len()).max_by(|a, b| dips[*a].1.total_cmp(&dips[*b].1)).unwrap_or(0);
    row(Finding::new("dip_tool_off", "", dips[worst_dip].1, metre));
    let runs_on = dips.iter().filter(|d| d.2.tripped.is_none() && d.2.held.iter().all(|v| *v > 0.0)).count();
    row(Finding::new("dip_runs_on", "", 100.0 * runs_on as f64 / dips.len() as f64, "%").at_least(100.0));
    let rides = rides.iter().map(|r| r.tripped.unwrap_or(LONGEST_RIDE_S)).fold(f64::INFINITY, f64::min);
    row(Finding::new("ride_through", "", rides, "s").at_least(number(&cfg, "mains.interruption_s", 0.0)?));
    let worst = (0..outages.len()).max_by(|a, b| outages[*a].1.way.total_cmp(&outages[*b].1.way)).unwrap_or(0);
    let most = |of: &dyn Fn(&Course) -> f64| {
        outages
            .iter()
            .map(|(_, c)| of(c))
            .fold(f64::NEG_INFINITY, |a, b| if a.is_nan() || b.is_nan() { f64::NAN } else { a.max(b) })
    };
    let way = Finding::new("outage_way", "", most(&|c| c.way), metre);
    let limit = if metre == "m" { "ratings.max_stopping_distance_m" } else { "ratings.max_stopping_angle_rad" };
    row(match cfg.f64(limit) {
        Ok(limit) => way.at_most(limit),
        Err(_) => way,
    });
    for (k, axis) in axes.iter().enumerate() {
        row(Finding::new("outage_axis_way", axis.id, most(&|c| c.axes[k]), axis.unit));
    }
    let stood = most(&|c| c.stood.unwrap_or(f64::NAN));
    row(Finding::new("outage_time", "", stood, "s").at_most(LONGEST_STOP_S));
    if guided {
        let lowest = outages.iter().map(|(_, c)| c.lowest).fold(f64::INFINITY, f64::min);
        let led = outages.iter().all(|(_, c)| c.tripped.is_none());
        let mut finding = Finding::new("link_lowest", "outage", lowest, "V").at_least(least_link);
        // The voltage counts until the drives are off as planned: a link that empties afterwards is no fault.
        finding.ok = Some(led);
        row(finding);
    }
    row(Finding::new("hold_up_24v", "", holds, "s").at_least(stood));
    if has_brakes {
        let settings = |k: usize| fault::Settings::from_config(&own[k], plant.sim.control.drive_params_of(k));
        let standing = (0..n).filter(|k| braked[*k]).map(|k| settings(k).map(|s| s.pulse_off_speed));
        let standing = standing.collect::<Result<Vec<_>, ConfigError>>()?.into_iter().fold(f64::INFINITY, f64::min);
        let fastest = outages.iter().filter_map(|(_, c)| c.brake_at).fold(0.0, f64::max);
        row(Finding::new("brake_closes_at", "", fastest, "rad/s").at_most(standing));
    }

    // The 24 V network's rows.
    row(Finding::new("supply_24v", chosen.name.clone(), chosen.rated, "A").at_least(steady));
    row(Finding::new("supply_24v_peak", "", peak, "A").at_most(chosen.boost));
    let laid = Laid {
        method: choice(&cfg, "wiring.method", &METHODS)?,
        ambient_c: number(&cfg, "wiring.ambient_c", -50.0)?,
        together: number(&cfg, "wiring.cables_together", 1.0)?,
    };
    let protection = choice(&cfg, "supply_24v.protection", &PROTECTIONS)?;
    // The cabinet's air, with a fan or a cooler at the most it may be.
    let air =
        feed.get("cabinet_temperature", "").map_or(f64::NAN, |r| r.limit.map_or(r.value, |most| r.value.min(most)));
    let keeps = electrics::breaker_derating(&cfg, air)?;
    let bridges = at("controller_bridges_s")?;
    let loop_ohm = |length: f64, mm2: f64| 2.0 * conductor(length, mm2);
    for b in &branches {
        let rated = protect(protection, b.steady, b.peak, keeps);
        let at_end = |mm2: f64| {
            let ohm = loop_ohm(b.length, mm2);
            if b.coils { at_coil(lowest_source, ohm, b.at_end) } else { at_electronics(lowest_source, ohm, b.at_end) }
        };
        let least_mm2 = laid.choose(rated, |mm2| at_end(mm2) >= b.least);
        let mm2 = if b.mm2 > 0.0 { b.mm2 } else { least_mm2 };
        row(Finding::new("branch_fuse", b.name, rated, "A").at_most(laid.carries(mm2)));
        row(Finding::new("branch_section", b.name, mm2, "mm²").at_least(least_mm2));
        row(Finding::new("branch_voltage", b.name, at_end(mm2), "V").at_least(b.least));
        let [left, lasts] =
            short_circuit(&chosen, source, loop_ohm(b.length, mm2), protection, rated, steady - b.steady);
        row(Finding::new("short_24v_left", b.name, left, "V"));
        // Where the others keep their voltage it may last, else only as long as the controller bridges it.
        let within = if left >= control { OFF_WITHIN_S } else { bridges };
        row(Finding::new("short_24v_off", b.name, lasts, "s").at_most(within));
    }
    let mut late = 0.0f64;
    for k in (0..n).filter(|k| braked[*k]) {
        // Cold it draws the most and leaves the least voltage; warm it draws less, and that has to open it.
        let volts = |amps: f64| at_coil(lowest_source, loop_ohm(lengths[k], brake_mm2), amps);
        row(Finding::new("brake_voltage", motors[k], volts(pull_in[k]), "V").at_least(brake_least));
        let release = with.f64("brake.release_delay_s").unwrap_or(0.0);
        let (warm_a, opens_at) = (pull_in[k] / warm_coil(at("brake_coil_c")?), at("brake_pull_in_v")?);
        let amps = |volts: f64| volts / 24.0 * warm_a;
        row(Finding::new("brake_current_warm", motors[k], amps(volts(warm_a)), "A").at_least(amps(opens_at)));
        let opens = opening_time(release, brake_least, opens_at, volts(warm_a));
        row(Finding::new("brake_opens_after", motors[k], opens, "s").at_most(release));
        late = late.max(opens - release);
    }
    if late > 0.0 {
        let share = against_the_brake(entry, &with, ohm, &braked, late.min(1.0))?;
        row(Finding::new("torque_against_brake", "", 100.0 * share, "%"));
    }

    // The curves: a pass, and the worst dip and outage.
    let percent = |time: &[f64], of: &[f64], whole: f64| -> Vec<[f64; 2]> {
        time.iter().zip(of).map(|(t, v)| [*t, 100.0 * v / whole]).collect()
    };
    let plot = |title: &str, unit: &str, series| Plot {
        title: title.into(),
        x_label: "t [s]".into(),
        y_label: unit.into(),
        series,
    };
    let name = |key: &str| key.to_string();
    let amps_24: Vec<f64> = switched.iter().map(|on| base + valve * *on as f64).collect();
    let amps = |of: &[f64]| pass.time.iter().zip(of).map(|(t, a)| [*t, *a]).collect::<Vec<_>>();
    found.plots.push(plot(
        "networks-plot-currents",
        "[A]",
        vec![(name("networks-line"), amps(&line), false), (name("networks-24v"), amps(&amps_24), false)],
    ));
    let courses = [
        ("networks-plot-cycle", &pass),
        ("networks-plot-dip", &dips[worst_dip].2),
        ("networks-plot-outage", &outages[worst].1),
    ];
    for (title, c) in courses {
        let mut series = vec![
            (name("networks-link"), percent(&c.time, &c.link, open), false),
            (name("networks-speed"), percent(&c.time, &c.speed, 1.0), false),
        ];
        if !c.held.is_empty() {
            series.push((name("networks-24v-voltage"), percent(&c.time, &c.held, 1.0), false));
        }
        found.plots.push(plot(title, "[%]", series));
    }

    if !whole {
        found.note("stop-pass-cut", "");
    }
    if chosen.rated < steady || chosen.boost < peak {
        found.note("networks-no-supply", "");
    }
    if !has_brakes {
        found.note("networks-no-brakes", "");
    }
    if shared {
        found.note("networks-shared-link", "");
    }
    found.note("networks-worst-outage", format!("{:.3} s", outages[worst].0));
    // What is chosen is not assumed; a supply of the catalogue brings its own data.
    let of_own = ["overload", "boost", "short_time", "hold_up_s", "least_input_share"];
    let used = keys_of("mains").chain(keys_of("supply_24v")).filter(|key| {
        let key = key.split('.').next_back().unwrap_or("");
        !key.ends_with("_mm2") && key != "rated_current_a" && (rated > 0.0 || !of_own.contains(&key))
    });
    assumed(&mut found, &cfg, used);
    found.note("networks-limits", "");
    Ok(found)
}

/// The machine switched on and its cycle started while its brakes open `late` s after the drives expect it: the largest motor
/// torque before they were open, in share of the motor's peak torque.
fn against_the_brake(
    entry: &MachineEntry,
    cfg: &Config,
    ohm: f64,
    braked: &[bool],
    late: f64,
) -> Result<f64, ConfigError> {
    let mut plant = Plant::new(entry, cfg, ohm, braked)?;
    let refused = |e: crate::CommandError| ConfigError::Invalid(e.key.into());
    plant.sim.command(Command::Disable).map_err(refused)?;
    while !plant.sim.control.brake_engaged() && plant.sim.time() < LONGEST_RIDE_S {
        plant.step(1.0);
    }
    plant.sim.control.brake_late[1] = late;
    plant.sim.command(Command::Enable).map_err(refused)?;
    match plant.sim.plan_configured_path() {
        Some(points) => plant.sim.command(Command::Trajectory(points.map_err(refused)?)).map_err(refused)?,
        None => plant.sim.command(Command::StartCycle).map_err(refused)?,
    }
    let (from, mut most) = (plant.sim.time(), 0.0f64);
    while plant.sim.control.brake_engaged() && plant.sim.time() - from < LONGEST_RIDE_S {
        plant.step(1.0);
        for (k, d) in plant.sim.control.drives.iter().enumerate().filter(|(k, _)| braked[*k]) {
            most = most.max(d.torque.abs() / plant.sim.control.drive_params_of(k).peak_torque);
        }
    }
    plant.sim.check()?;
    Ok(most)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn supply() -> Supply24 {
        Supply24 {
            name: String::new(),
            rated: 10.0,
            overload: 12.0,
            boost: 15.0,
            short_time: 30.0,
            hold_up_s: 0.02,
            least_input: 0.8,
        }
    }

    /// By hand: 30 m of 0.75 mm^2 out and back are 2 * 0.02063 * 30 / 0.75 = 1.6504 ohm. A brake of 1.2 A is a coil of 20 ohm:
    /// from 24 V it keeps 24 * 20 / 21.6504 = 22.17 V. Electronics that take 1.2 A at 24 V, 28.8 W, keep the upper root of
    /// V (24 - V) = 28.8 * 1.6504 = 47.53: 12 + sqrt(144 - 47.53) = 21.82 V; 100 W are more than the cable carries at all.
    #[test]
    fn a_cable_leaves_a_coil_and_electronics_their_voltage() {
        let ohm = 2.0 * conductor(30.0, 0.75);
        assert!((at_coil(24.0, ohm, 1.2) - 22.170).abs() < 1e-3);
        assert!((at_electronics(24.0, ohm, 1.2) - 21.822).abs() < 1e-3);
        assert_eq!(at_electronics(24.0, ohm, 100.0 / 24.0), 0.0);
    }

    /// By hand, a brake that opens in 100 ms at 21.6 V and pulls in at 16 V: ln(1 / (1 - 16/21.6)) = 1.3499 time constants, so
    /// one is 74.08 ms. At 24 V it takes ln(3) = 1.0986 of them, 81.4 ms, at 18 V ln(9) = 2.1972, 162.8 ms, at 16 V for ever.
    #[test]
    fn a_brake_opens_late_or_never_on_a_low_voltage() {
        let opens = |volts| opening_time(0.1, 21.6, 16.0, volts);
        assert!((opens(21.6) - 0.1).abs() < 1e-12);
        assert!((opens(24.0) - 0.08138).abs() < 1e-4 && (opens(18.0) - 0.16276).abs() < 1e-4);
        assert_eq!(opens(16.0), f64::INFINITY);
    }

    /// By hand, a 10 A supply that gives 30 A for 25 ms and 12 A for long, 4 A of them to the other branches. A short behind
    /// 1 ohm asks for 24 A. An electronic module set to 2 A holds it to 3 A: the voltage stays, off after 0.1 s. A C2 needs
    /// 2 * 10 * 1.5 = 30 A for its magnet and gets 24: the bimetal takes a minute, and with the 8 A left for the fault there
    /// are 8 V. A B2 needs 15 A: off after 15 ms with the voltage there. Set to 8 A, the module would let 12 A through, but
    /// only 8 A come: nothing trips, at 8 V.
    #[test]
    fn a_short_circuit_takes_the_others_with_it_or_not() {
        let short = |protection, rated| short_circuit(&supply(), 24.0, 1.0, protection, rated, 4.0);
        assert_eq!(short(0, 2.0), [24.0, 0.1]);
        assert_eq!(short(2, 2.0), [8.0, 60.0]);
        assert_eq!(short(1, 2.0), [24.0, 0.015]);
        assert_eq!(short(0, 8.0), [8.0, f64::INFINITY]);
        // Set to 6 A it lets 9 A through and gets 8: over its set value with the voltage gone, off at once.
        assert_eq!(short(0, 6.0), [8.0, 0.0]);
    }

    /// A coil of 24 V / 1.2 A = 20 ohm at 20 °C has 20 (1 + 0.0039 * 100) = 27.8 ohm at 120 °C. Behind 1.6504 ohm of cable and 24 V it
    /// gets 24 / 29.4504 = 0.8149 A, where 16 V would open it with 0.5755 A; cold it draws 24 / 21.6504 = 1.1085 A.
    #[test]
    fn a_warm_brake_coil_draws_less() {
        let ohm = 2.0 * conductor(30.0, 0.75);
        let warm = 1.2 / warm_coil(120.0);
        assert!((at_coil(24.0, ohm, warm) / 27.8 - 0.8149).abs() < 1e-4);
        assert!((16.0 / 24.0 * warm - 0.5755).abs() < 1e-4);
        assert!((at_coil(24.0, ohm, 1.2) / 20.0 - 1.1085).abs() < 1e-4);
    }

    /// A C breaker for 1.9 A for long: 2 A at 30 °C, 1.8 A of them left in a cabinet of 46.7 °C: 3 A or more; a module stays.
    #[test]
    fn a_warm_breaker_is_chosen_larger_and_a_module_is_not() {
        assert_eq!([0, 2].map(|p| protect(p, 1.9, 1.9, 1.0)), [2.0, 2.0]);
        assert_eq!((protect(0, 1.9, 1.9, 0.9), protect(2, 1.9, 1.9, 0.9) > 2.0), (2.0, true));
    }

    /// 1.1 A for long with 3.5 A for a moment: a module set to 2.5 A (3.75 A), a B2 (6 A), a C2 (10 A).
    #[test]
    fn a_protection_holds_what_flows_as_the_brakes_open() {
        assert_eq!([0, 1, 2].map(|p| protect(p, 1.1, 3.5, 1.0)), [2.5, 2.0, 2.0]);
        assert!(protect(0, 11.0, 11.0, 1.0).is_nan());
    }

    /// By hand: 20 m of 2.5 mm^2 are 0.16504 ohm; 230.9 V over 10 kA are 23.09 mohm in front: 0.33008 + 0.95493 * 0.02309 =
    /// 0.35213 ohm for three phases. 540 V behind it under 10 kW: (540 + sqrt(291600 - 14085)) / 2 = 533.4 V.
    #[test]
    fn the_line_leaves_the_link_its_voltage() {
        let ohm = line_ohm(conductor(20.0, 2.5), 230.94 / 10e3, 3);
        assert!((ohm - 0.35213).abs() < 1e-4, "{ohm}");
        assert!((under_load(540.0, ohm, 10e3) - 533.4).abs() < 0.1);
        assert_eq!(under_load(540.0, ohm, 1e6), 0.0);
    }

    #[test]
    fn the_catalogue_has_a_supply_for_either_mains() {
        assert_eq!(supplies(3).iter().map(|s| s.rated).collect::<Vec<_>>(), [20.0, 40.0]);
        assert_eq!(supplies(1).iter().map(|s| s.rated).collect::<Vec<_>>(), [5.0, 10.0, 20.0]);
    }
}
