//! From the motor back to the cabinet: each motor's cable (its cross-section, voltage drop and loss, and what its
//! resistance leaves of the drive's voltage), the supply's current, fuse and cable with the short circuit at the cabinet and
//! how soon it is switched off, the inrush and the harmonics, and the cabinet's heat with the temperature it settles at. The
//! currents are those of the config's cycle or path; the settings `[wiring]` and `[cabinet]` (`practice`). Not covered:
//! EMC, control cables and the choice between makers' breakers.

use crate::analysis::analyse_cycle_with;
use crate::drive::{Motor, WINDING_PER_DC_LINK};
use crate::finding::{Finding, Findings};
use crate::practice::{assumed, choice, keys_of, number, per_motor, positive, switch, value};
use crate::{Command, Sim, catalog};
use sim_core::{Config, ConfigError, MachineEntry};

/// Copper's resistance at 70 degC, the PVC insulation's limit, ohm mm^2/m: 1/58 at 20 degC, times 1 + 0.00393 * 50.
const COPPER_70C: f64 = 0.020630;
/// The same at 20 degC, for the highest short-circuit current.
const COPPER_20C: f64 = 1.0 / 58.0;

/// IEC 60204-1, Table 6: the cross-section in mm^2 and the current in A that PVC-insulated copper carries at 40 degC in
/// the ways B1 (single cores in a conduit or duct), B2 (a cable in one), C (a cable on a wall) and E (a cable on an open tray).
/// B1, B2 and C as Siemens reprints them (SINAMICS S120 Booksize C/D manual 06/2019, Table 7-7), E as ABB does
/// (2CDC400027D0104, Table 4).
const AMPACITY: [(f64, [f64; 4]); 12] = [
    (0.75, [8.6, 8.5, 9.8, 10.4]),
    (1.0, [10.3, 10.1, 11.7, 12.4]),
    (1.5, [13.5, 13.1, 15.2, 16.1]),
    (2.5, [18.3, 17.4, 21.0, 22.0]),
    (4.0, [24.0, 23.0, 28.0, 30.0]),
    (6.0, [31.0, 30.0, 36.0, 37.0]),
    (10.0, [44.0, 40.0, 50.0, 52.0]),
    (16.0, [59.0, 54.0, 66.0, 70.0]),
    (25.0, [77.0, 70.0, 84.0, 88.0]),
    (35.0, [96.0, 86.0, 104.0, 110.0]),
    (50.0, [117.0, 103.0, 125.0, 133.0]),
    // Beyond the reprinted tables.
    (f64::INFINITY, [f64::NAN; 4]),
];
/// How the cabinet stands: every side open, or its back on a wall.
pub const PLACEMENTS: [&str; 2] = ["free", "wall"];
pub const METHODS: [&str; 4] = ["B1", "B2", "C", "E"];
/// The same standard's factor for the air's temperature, degC (Siemens, Table 7-8; the first row holds below 30 degC too).
const WARMTH: [[f64; 2]; 7] =
    [[30.0, 1.15], [35.0, 1.08], [40.0, 1.0], [45.0, 0.91], [50.0, 0.82], [55.0, 0.71], [60.0, 0.58]];
/// The factor for loaded cables bundled together (ABB, Table 7): the number of cables and the factor up to it.
const BUNDLED: [(f64, f64); 10] = [
    (1.0, 1.0),
    (2.0, 0.80),
    (3.0, 0.70),
    (4.0, 0.65),
    (5.0, 0.60),
    (6.0, 0.57),
    (8.0, 0.52),
    (10.0, 0.48),
    (12.0, 0.45),
    (14.0, 0.43),
];
/// The rated currents of circuit breakers, A.
const BREAKERS: [f64; 14] = [6.0, 10.0, 13.0, 16.0, 20.0, 25.0, 32.0, 40.0, 50.0, 63.0, 80.0, 100.0, 125.0, f64::NAN];
/// A breaker of characteristic C may trip at once from this multiple of its rated current (IEC 60898-1: 5 to 10).
pub(crate) const TRIPS_AT_ONCE: f64 = 5.0;
/// And it does so within 0.1 s from this one on.
const SURE_TO_TRIP: f64 = 10.0;
/// The same standard's Table 7: 1.13 times the rated current is held for an hour, 2.55 times for at least 1 s from cold
/// and at most 60 s (120 s above 32 A).
const HELD: f64 = 1.13;
/// The time constant, s, of the bimetal as one body whose warmth follows the current squared: the quickest one the table
/// allows gets from cold to the warmth of 1.13 In in 1 s at 2.55 In, 1.13^2 = 2.55^2 (1 - e^(-1 / tau)).
const BIMETAL_S: f64 = 4.574;
/// What insulated copper takes at a short circuit, A s^0.5 / mm^2 (IEC 60364-4-43, PVC).
const SHORT_CIRCUIT_COPPER: f64 = 115.0;
/// The displacement power factor of an uncontrolled bridge: what its power factor lacks beyond this is distortion.
const DISPLACEMENT: f64 = 0.98;

/// What a motor keeps of its continuous (S1) torque, not of its peak: per air temperature (up to 30, 40, 45, 50, 55 degC)
/// at each height (m). Siemens, 1FK7 operating instructions 03/2011, Table 3-4, and 1FT7 configuration manual 03/2024,
/// Table 3-3.
const MOTOR_AIR: [f64; 5] = [30.0, 40.0, 45.0, 50.0, 55.0];
const MOTOR_DERATING: [(f64, [f64; 5]); 7] = [
    (1000.0, [1.07, 1.00, 0.96, 0.92, 0.87]),
    (1500.0, [1.04, 0.97, 0.93, 0.89, 0.84]),
    (2000.0, [1.00, 0.94, 0.90, 0.86, 0.82]),
    (2500.0, [0.96, 0.90, 0.86, 0.83, 0.78]),
    (3000.0, [0.92, 0.86, 0.82, 0.79, 0.75]),
    (3500.0, [0.88, 0.82, 0.79, 0.75, 0.71]),
    (4000.0, [0.82, 0.77, 0.74, 0.71, 0.67]),
];

/// The share of its continuous torque a motor keeps in air of `ambient_c` at `altitude_m`, both rounded up to the
/// table's next step as its makers say; never above 1. `None` beyond 55 degC or 4000 m.
pub fn motor_derating(ambient_c: f64, altitude_m: f64) -> Option<f64> {
    let row = MOTOR_DERATING.iter().find(|r| altitude_m <= r.0)?;
    let column = MOTOR_AIR.iter().position(|a| ambient_c <= *a)?;
    Some(row.1[column].min(1.0))
}

/// How cables lie: the way of `METHODS`, the air's temperature and how many loaded ones together.
#[derive(Debug, Clone, Copy)]
pub struct Laid {
    pub method: usize,
    pub ambient_c: f64,
    pub together: f64,
}

impl Laid {
    /// What the current a table gives is multiplied with. 0 above 60 degC or for more than 14 cables, which the tables do
    /// not cover.
    pub fn factor(&self) -> f64 {
        let bundled = BUNDLED.iter().find(|b| self.together <= b.0).map_or(0.0, |b| b.1);
        let warmth = crate::drive::interpolate_clamped(&WARMTH, self.ambient_c).unwrap_or(0.0);
        if self.ambient_c > 60.0 { 0.0 } else { bundled * warmth }
    }

    /// The current a cross-section carries, A; that of the next smaller one of the table for one between.
    pub fn carries(&self, mm2: f64) -> f64 {
        let row = AMPACITY.iter().rev().find(|(size, _)| *size <= mm2 && size.is_finite());
        row.map_or(0.0, |(_, amps)| amps[self.method] * self.factor())
    }

    /// The smallest cross-section that carries `amps`, mm^2, and passes `also`; NaN beyond the table.
    pub fn choose(&self, amps: f64, also: impl Fn(f64) -> bool) -> f64 {
        let sizes = AMPACITY.iter().map(|(size, _)| *size).filter(|s| s.is_finite());
        sizes.into_iter().find(|s| self.carries(*s) >= amps && also(*s)).unwrap_or(f64::NAN)
    }
}

/// One conductor's resistance, warm, ohm.
pub fn conductor(length_m: f64, mm2: f64) -> f64 {
    COPPER_70C * length_m / mm2
}

/// The warmest a breaker's bimetal gets on `amps`, repeated for ever, one value every `dt` s, in A^2: as one body whose
/// warmth x follows x' = (i^2 - x) / `BIMETAL_S`. At 1.13^2 times its rated current squared a breaker may trip.
pub fn bimetal(amps: &[f64], dt: f64) -> f64 {
    let keeps = (-dt / BIMETAL_S).exp();
    let pass = |from: f64, seen: &mut f64| {
        amps.iter().fold(from, |x, i| {
            let x = i * i + (x - i * i) * keeps;
            *seen = seen.max(x);
            x
        })
    };
    // From a pass that starts cold: it ends at `cold` + `start` times what is kept over a pass.
    let cold = pass(0.0, &mut 0.0);
    let start = cold / (1.0 - keeps.powi(amps.len().max(1) as i32));
    let mut warmest = start;
    pass(start, &mut warmest);
    warmest
}

/// The smallest breaker for a current whose RMS value is `rms`, whose instant trip lies above `peak` and whose bimetal takes
/// `warmth` (`bimetal`), A; NaN above 125 A. In a warm cabinet the bimetal carries `keeps` of its rated current
/// (`breaker_derating`), the magnetic trip stays.
pub fn breaker(rms: f64, peak: f64, warmth: f64, keeps: f64) -> f64 {
    let holds = |b: &f64| keeps * b >= rms && TRIPS_AT_ONCE * b >= peak && (HELD * keeps * b).powi(2) >= warmth;
    BREAKERS.into_iter().find(holds).unwrap_or(f64::NAN)
}

/// What a breaker of characteristic B or C keeps of its rated current at `air_c` around it: its bimetal is set at 30 °C and
/// carries `cabinet.breaker_derating_1_k` less per kelvin above (ABB S 200 S, 2CDC002137D0201: about 6 % per 10 K). Below
/// 30 °C nothing is counted.
pub fn breaker_derating(cfg: &Config, air_c: f64) -> Result<f64, ConfigError> {
    Ok((1.0 - number(cfg, "cabinet.breaker_derating_1_k", 0.0)? * (air_c - 30.0).max(0.0)).max(0.0))
}

/// The current distortion (THD, a share of the fundamental) of a rectifier with this power factor: the power factor is the
/// displacement's over sqrt(1 + THD^2).
pub fn distortion(power_factor: f64) -> f64 {
    ((DISPLACEMENT / power_factor).powi(2) - 1.0).max(0.0).sqrt()
}

/// The supply up to the cabinet, for its short circuits.
#[derive(Debug, Clone, Copy)]
pub struct Feed {
    /// Line to earth, V.
    pub to_earth_v: f64,
    /// The short-circuit current where the cable begins, A.
    pub short_circuit_a: f64,
    pub length_m: f64,
    /// What the breaker lets through at most at a short circuit, A^2 s.
    pub let_through_a2s: f64,
}

impl Feed {
    /// The supply in front as a reactance, the cable's `ohm` across it: the smallest sum there is of the two is the root of the
    /// squares.
    fn current(&self, ohm: f64) -> f64 {
        self.to_earth_v / (self.to_earth_v / self.short_circuit_a).hypot(ohm)
    }

    /// The highest short-circuit current at the cabinet, A: all lines on each other, the copper cold.
    pub fn highest(&self, mm2: f64) -> f64 {
        self.current(COPPER_20C * self.length_m / mm2)
    }

    /// The lowest one, A: one line to the protective conductor, both warm. The supply's reactance is added like a resistance,
    /// which is too much and so gives a current on the safe side.
    pub fn lowest(&self, mm2: f64) -> f64 {
        let ohm = COPPER_70C * self.length_m * (1.0 / mm2 + 1.0 / protective(mm2));
        self.to_earth_v / (self.to_earth_v / self.short_circuit_a + ohm)
    }

    /// How long a breaker of `rated` A takes at most to switch the lowest one off, s: 0.1 from ten times its current on; below
    /// that by its bimetal 60 s (120 s above 32 A) from 2.55 times on, an hour from 1.45 times on, else never.
    pub fn off_after(&self, mm2: f64, rated: f64) -> f64 {
        match self.lowest(mm2) / rated {
            x if x >= SURE_TO_TRIP => 0.1,
            x if x >= 2.55 => {
                if rated > 32.0 {
                    120.0
                } else {
                    60.0
                }
            }
            x if x >= 1.45 => 3600.0,
            _ => f64::INFINITY,
        }
    }

    /// The least cross-section that survives the highest short circuit, mm^2: sqrt(I^2 t) / 115, the heat what the breaker lets
    /// through, at most the current for 0.1 s.
    pub fn least_section(&self, mm2: f64) -> f64 {
        self.let_through_a2s.min(self.highest(mm2).powi(2) * 0.1).sqrt() / SHORT_CIRCUIT_COPPER
    }
}

/// The protective conductor beside a line of `mm2`: the same up to 16 mm^2, 16 up to 35, half beyond (IEC 60204-1, Table 1).
pub fn protective(mm2: f64) -> f64 {
    if mm2 <= 16.0 { mm2 } else { (0.5 * mm2).max(16.0) }
}

/// The longest a fault may last, s (IEC 60364-4-41, Table 41.1, TN, alternating voltage to earth): up to 32 A by that
/// voltage, 5 for a fixed connection beyond.
pub fn off_within(rated: f64, to_earth_v: f64) -> f64 {
    let small = [(120.0, 0.8), (230.0, 0.4), (400.0, 0.2)];
    // 400 V between the lines of three phases are 230.9 V to earth, the table's 230 V.
    let of = |(volts, _): &&(f64, f64)| to_earth_v <= 1.01 * volts;
    if rated <= 32.0 { small.iter().find(of).map_or(0.1, |(_, s)| *s) } else { 5.0 }
}

/// The surface a cabinet gives heat off through, m^2 (IEC 60890, as the cabinet makers calculate it): width, height, depth.
pub fn surface([w, h, d]: [f64; 3], on_wall: bool) -> f64 {
    if on_wall { 1.4 * w * (h + d) + 1.8 * d * h } else { 1.8 * h * (w + d) + 1.4 * w * d }
}

/// What the motors' drives turn to heat over a cycle, W: each what its maker prints at its rated current
/// (`ratings.drive_power_loss_w`, which a catalogue drive brings; less at a smaller current, so on the safe side), else the
/// estimate `cabinet.drive_loss_idle_w` plus `cabinet.drive_loss_w_per_a` by its RMS current: by the current, not the power,
/// as an axis that holds a weight takes next to none and yet warms its drive. The mains give it on top of what goes
/// through the DC links (`analysis::supply_energy`) and the cabinet has to get rid of it (`study`).
pub fn drive_losses(cfg: &Config, motors: &[crate::analysis::MotorLoad]) -> Result<f64, ConfigError> {
    let cfg = catalog::parts_applied(cfg)?;
    let (idle, per_amp) =
        (number(&cfg, "cabinet.drive_loss_idle_w", 0.0)?, number(&cfg, "cabinet.drive_loss_w_per_a", 0.0)?);
    let of = |m: &crate::analysis::MotorLoad| Ok(printed_loss(&cfg, &m.id)?.unwrap_or(idle + per_amp * m.rms_current));
    motors.iter().map(of).sum()
}

/// `ratings.drive_power_loss_w` of motor `id`; `None` where it is left out or 0.
fn printed_loss(cfg: &Config, id: &str) -> Result<Option<f64>, ConfigError> {
    let (own, key) = (catalog::motor_config(cfg, id)?, "ratings.drive_power_loss_w");
    if own.get(key).is_err() { Ok(None) } else { Ok(Some(own.non_negative(key)?).filter(|loss| *loss > 0.0)) }
}

/// `named`: the config whose `[parts]` still name the drives, for what their makers print; `cfg` the same with its parts
/// put in (`catalog::resolve`).
pub fn study(entry: &MachineEntry, named: &Config, cfg: &Config) -> Result<Findings, ConfigError> {
    let mut found = Findings::new("electrics-title");
    let resolved = catalog::resolve(entry, cfg)?;
    let refused = |e: crate::CommandError| ConfigError::Invalid(e.key.into());
    let mut sim = Sim::new(entry, &resolved)?;
    let motors: Vec<&'static str> = sim.machine.motors().iter().map(|m| m.id).collect();
    let n = motors.len();
    let laid = Laid {
        method: choice(cfg, "wiring.method", &METHODS)?,
        ambient_c: number(cfg, "wiring.ambient_c", -50.0)?,
        together: number(cfg, "wiring.cables_together", 1.0)?,
    };
    if laid.factor() == 0.0 {
        let key = if laid.ambient_c > 60.0 { "wiring.ambient_c" } else { "wiring.cables_together" };
        return Err(ConfigError::Invalid(key.into()));
    }

    // The motors' currents without their cables, for the cross-sections; then the cycle with them.
    let lengths = per_motor(cfg, "wiring.motor_cable_length_m", n, 0.0)?;
    let given = per_motor(cfg, "wiring.motor_cable_mm2", n, 0.0)?;
    let bare = analyse_cycle_with(&mut sim, false).map_err(refused)?;
    let mut with_cables = resolved.clone();
    let mut cables = Vec::new();
    for (k, id) in motors.iter().enumerate() {
        let own = catalog::motor_config(&resolved, id)?;
        // The drive holds the motor to its rated current for long, whatever this cycle takes.
        let amps = bare.motors[k].rms_current.max(own.f64("motor.rated_current_a").unwrap_or(0.0));
        let mm2 = if given[k] > 0.0 { given[k] } else { laid.choose(amps, |_| true) };
        let core = if mm2.is_finite() { conductor(lengths[k], mm2) } else { 0.0 };
        // What the cable adds to `motor.resistance_ohm`, and the R of its loss R i^2. The servo's one winding has three
        // times a phase's resistance (`catalog`: i is the phase's RMS); an induction motor's is a phase's; so is a
        // stepper's, whose two phases have a conductor out and one back each and share i, the vector's length.
        let (added, warms) = match &sim.control.drive_params_of(k).motor {
            Motor::Servo => (3.0 * core, 3.0 * core),
            Motor::Induction(_) => (core, 3.0 * core),
            Motor::Stepper(_) => (2.0 * core, 2.0 * core),
        };
        let ohm = own.positive("motor.resistance_ohm")? + added;
        crate::practice::set_motor_value(&mut with_cables, n, id, "resistance_ohm", ohm)?;
        cables.push((amps, mm2, warms));
    }
    let mut sim = Sim::new(entry, &with_cables)?;
    let load = analyse_cycle_with(&mut sim, false).map_err(refused)?;
    let mut cable_loss = 0.0;
    let cable_limit = positive(cfg, "wiring.motor_cable_max_m")?;
    let (air, height) = (number(cfg, "wiring.motor_ambient_c", -50.0)?, number(cfg, "wiring.altitude_m", 0.0)?);
    let keeps = motor_derating(air, height).ok_or_else(|| {
        ConfigError::Invalid(if air > 55.0 { "wiring.motor_ambient_c" } else { "wiring.altitude_m" }.into())
    })?;
    let (mut unprinted, mut without_s1): (Vec<&str>, Vec<&str>) = (Vec::new(), Vec::new());
    for (k, id) in motors.iter().enumerate() {
        let (amps, mm2, warms) = cables[k];
        let m = &load.motors[k];
        let mut row = |quantity, value, unit| found.rows.push(Finding::new(quantity, *id, value, unit));
        row("motor_cable_section", mm2, "mm²");
        let loss = warms * m.rms_current * m.rms_current;
        cable_loss += loss;
        row("motor_cable_loss", loss, "W");
        let p = sim.control.drive_params_of(k);
        // A stepper's phase has the whole DC link's voltage.
        let of_link = if matches!(p.motor, Motor::Stepper(_)) { WINDING_PER_DC_LINK } else { 1.0 };
        let most = p.max_voltage / of_link;
        if most.is_finite() {
            row("motor_cable_drop", 100.0 * warms * m.peak_current / most, "%");
        }
        row("torque_use_without_cable", 100.0 * bare.motors[k].utilisation, "%");
        found.rows.push(Finding::new("torque_use_with_cable", *id, 100.0 * m.utilisation, "%").at_most(100.0));
        found.rows.push(Finding::new("motor_cable_current", *id, amps, "A").at_most(laid.carries(mm2)));
        // What the maker prints, else the estimate for all drives.
        let printed = catalog::motor_cable_limit(named, id)?;
        let longest = printed.map_or(cable_limit, |p| p.0);
        found.rows.push(Finding::new("motor_cable_length", *id, lengths[k], "m").at_most(longest));
        if printed.is_none() {
            unprinted.push(*id);
        }
        if printed.and_then(|p| p.1).is_some_and(|bare| lengths[k] > bare && lengths[k] <= longest) {
            found.note("electrics-line-filter", id.to_string());
        }
        // The table is of the torque a motor gives for ever: the effective one is held against it, not the peak.
        let own = catalog::motor_config(&with_cables, id)?;
        match crate::analysis::s1_limit(&own, m)? {
            Some(s1) => {
                let share = 100.0 * m.rms_torque / (s1.max(0.0) * keeps);
                found.rows.push(Finding::new("motor_torque_in_air", *id, share, "%").at_most(100.0));
            }
            None => without_s1.push(*id),
        }
        // The same of its warmth, which every motor has: `keeps` of the torque is its square of the copper loss, and so of
        // the rise worked out with the heat transfer of 40 degC and 1000 m.
        let allowed = keeps * keeps * own.positive("motor.rated_temperature_rise_k")?;
        found.rows.push(Finding::new("motor_rise_in_air", *id, m.winding_rise, "K").at_most(allowed));
    }
    if !without_s1.is_empty() {
        found.note("electrics-no-s1", without_s1.join(", "));
    }
    if !unprinted.is_empty() {
        found.note("electrics-cable-limit-estimated", unprinted.join(", "));
    }
    found.note("electrics-motor-derating", format!("{keeps:.2}"));

    // What the supply gives over a pass: the drives' power each millisecond, what they and the rest of the cabinet lose on top.
    let drives: Vec<Option<(String, f64)>> =
        motors.iter().map(|id| catalog::printed_drive(named, id)).collect::<Result<_, _>>()?;
    let supply = supply_powers(entry, &with_cables)?;
    let mean = supply.powers.iter().sum::<f64>() / supply.powers.len().max(1) as f64;
    let drive_loss = drive_losses(&with_cables, &load.motors)?;
    let other = number(cfg, "wiring.other_power_w", 0.0)?;
    let volts = positive(cfg, "wiring.line_voltage_v")?;
    let phases = phases(cfg)? as f64;
    let [bare_factor, choked_factor] = power_factors(cfg)?;
    let to_amps = to_amps(cfg)?;
    let amps: Vec<f64> = supply.powers.iter().map(|p| to_amps * (p.abs() + drive_loss + other)).collect();
    let rms = (amps.iter().map(|a| a * a).sum::<f64>() / amps.len().max(1) as f64).sqrt();
    let peak = amps.iter().copied().fold(0.0, f64::max);
    // Every drive with a rectifier of its own charges its capacitors through a resistor of its own, all at once.
    let rectifiers = if supply.shared { 1.0 } else { n as f64 };
    let inrush = 2f64.sqrt() * volts * rectifiers / positive(cfg, "wiring.precharge_ohm")?;
    let warmth = bimetal(&amps, supply.dt);
    // The cabinet: what turns to heat in it, and where its temperature settles.
    let resistor: f64 = {
        let shared = with_cables.bool("effects.shared_dc_link").unwrap_or(false);
        load.motors.iter().take(if shared { 1 } else { n }).map(|m| m.resistor_energy).sum::<f64>() / load.duration
    };
    let inside = if switch(cfg, "cabinet.resistor_inside")? { resistor } else { 0.0 };
    let module = crate::analysis::line_loss(&with_cables, &load) / load.duration;
    let heat = drive_loss + module + inside + number(cfg, "cabinet.other_heat_w", 0.0)?;
    let size =
        [positive(cfg, "cabinet.width_m")?, positive(cfg, "cabinet.height_m")?, positive(cfg, "cabinet.depth_m")?];
    let area = surface(size, choice(cfg, "cabinet.placement", &PLACEMENTS)? == 1);
    let through = positive(cfg, "cabinet.heat_transfer_w_m2k")? * area;
    let (outside, most) = (number(cfg, "cabinet.ambient_c", -50.0)?, number(cfg, "cabinet.max_inside_c", -50.0)?);
    let settles = outside + heat / through;
    // With a fan or a cooler the inside is held at the most it may be.
    let air = settles.min(most).max(0.0);
    let keeps_warm = breaker_derating(cfg, air)?;
    // The breaker's limits are RMS values.
    let fuse = breaker(rms, peak.max(inrush / 2f64.sqrt()), warmth, keeps_warm);
    let length = number(cfg, "wiring.supply_cable_length_m", 0.0)?;
    let most_drop = positive(cfg, "wiring.max_voltage_drop")?;
    // Out and back on one phase, sqrt(3) of a conductor's drop between two lines on three.
    let drop = |mm2: f64| (if phases == 1.0 { 2.0 } else { 3f64.sqrt() }) * conductor(length, mm2) * rms / volts;
    let feed = Feed {
        to_earth_v: volts / phases.sqrt(),
        short_circuit_a: 1e3 * positive(cfg, "wiring.supply_short_circuit_ka")?,
        length_m: length,
        let_through_a2s: positive(cfg, "wiring.breaker_let_through_a2s")?,
    };
    let safe =
        |mm2: f64| feed.off_after(mm2, fuse) <= off_within(fuse, feed.to_earth_v) && feed.least_section(mm2) <= mm2;
    let least_mm2 = laid.choose(fuse, |mm2| drop(mm2) <= most_drop && safe(mm2));
    let supply_mm2 = match number(cfg, "wiring.supply_cable_mm2", 0.0)? {
        0.0 => least_mm2,
        given => given,
    };
    found.rows.push(Finding::new("supply_power", "", mean + drive_loss + other, "W"));
    found.rows.push(Finding::new("supply_current", "", rms, "A"));
    found.rows.push(Finding::new("supply_current_peak", "", peak, "A"));
    found.rows.push(Finding::new("inrush_current", "", inrush, "A").at_most(2f64.sqrt() * TRIPS_AT_ONCE * fuse));
    found.rows.push(Finding::new("fuse", "", fuse, "A").at_most(laid.carries(supply_mm2)));
    found.rows.push(Finding::new("fuse_in_cabinet", "", keeps_warm * fuse, "A").at_least(rms));
    let warm = 100.0 * warmth / (HELD * keeps_warm * fuse).powi(2);
    found.rows.push(Finding::new("fuse_warmth", "", warm, "%").at_most(100.0));
    found.rows.push(Finding::new("supply_cable_section", "", supply_mm2, "mm²").at_least(least_mm2));
    found.rows.push(Finding::new("supply_voltage_drop", "", 100.0 * drop(supply_mm2), "%").at_most(100.0 * most_drop));
    let capacity = positive(cfg, "wiring.breaker_capacity_ka")?;
    let front = Finding::new("short_circuit_at_breaker", "", 1e-3 * feed.short_circuit_a, "kA");
    found.rows.push(front.at_most(capacity));
    found.rows.push(Finding::new("short_circuit_current", "", 1e-3 * feed.highest(supply_mm2), "kA"));
    let loop_ohm = feed.to_earth_v / feed.lowest(supply_mm2);
    let loop_row = Finding::new("loop_impedance", "", loop_ohm, "Ω");
    found.rows.push(loop_row.at_most(feed.to_earth_v / (SURE_TO_TRIP * fuse)));
    let off = Finding::new("disconnecting_time", "", feed.off_after(supply_mm2, fuse), "s");
    found.rows.push(off.at_most(off_within(fuse, feed.to_earth_v)));
    let least = Finding::new("short_circuit_section", "", feed.least_section(supply_mm2), "mm²");
    found.rows.push(least.at_most(supply_mm2));
    if supply.regenerative {
        found.note("electrics-harmonics-module", "");
    } else {
        for (of, factor) in [("without-choke", bare_factor), ("with-choke", choked_factor)] {
            found.rows.push(Finding::new("line_harmonics", of, 100.0 * distortion(factor), "%"));
        }
    }

    found.rows.push(Finding::new("drive_loss", "", drive_loss, "W"));
    found.rows.push(Finding::new("resistor_heat", "", resistor, "W"));
    found.rows.push(Finding::new("cabinet_heat", "", heat, "W"));
    found.rows.push(Finding::new("cabinet_surface", "", area, "m²"));
    found.rows.push(Finding::new("cabinet_temperature", "", settles, "°C").at_most(most));
    if settles > most {
        // V = 3.1 P / dT in m^3/h, W and K: air at 1.2 kg/m^3 and 1005 J/(kg K) gives 3600 / 1206 = 2.99, the makers' 3.1
        // leaves a little for thinner air. The heat through the walls stays as reserve.
        if most > outside {
            found.rows.push(Finding::new("fan_airflow", "", 3.1 * heat / (most - outside), "m³/h"));
        }
        found.rows.push(Finding::new("cooling_power", "", heat - through * (most - outside), "W"));
        found.note("electrics-cabinet-too-warm", "");
    }
    let mut warm = cfg.clone();
    crate::set_config(entry, &mut warm, "ratings.drive_ambient_c", toml::Value::Float(air))?;
    for (k, drive) in drives.iter().enumerate() {
        // Only Siemens' rows say how their current falls with the temperature: the others are judged as printed.
        let Some((article, rated)) = drive else { continue };
        if let Ok(factor) = catalog::drive_derating(&warm, article) {
            let row = Finding::new("drive_current_in_cabinet", motors[k], load.motors[k].rms_current, "A");
            found.rows.push(row.at_most(factor * rated));
        } else {
            found.note("electrics-no-derating", article.clone());
        }
    }
    found.rows.push(Finding::new("motor_cable_loss_total", "", cable_loss, "W"));
    let printed = motors.iter().map(|id| printed_loss(&with_cables, id)).collect::<Result<Vec<_>, _>>()?;
    if printed.contains(&None) {
        let of = |key: &str| number(cfg, key, 0.0);
        let (idle, per_amp) = (of("cabinet.drive_loss_idle_w")?, of("cabinet.drive_loss_w_per_a")?);
        found.note("electrics-loss-estimated", format!("{idle:.0} W + {per_amp:.1} W/A"));
    }
    if cables.iter().any(|c| c.1.is_nan()) || supply_mm2.is_nan() || fuse.is_nan() {
        found.note("electrics-beyond-table", "");
    }
    // A cross-section of 0 is chosen, not assumed.
    let used = keys_of("wiring").chain(keys_of("cabinet")).filter(|key| !key.ends_with("_mm2"));
    assumed(&mut found, cfg, used);
    found.note("electrics-limits", "");
    Ok(found)
}

/// `wiring.phases`: 1 or 3.
pub(crate) fn phases(cfg: &Config) -> Result<i64, ConfigError> {
    let phases = value(cfg, "wiring.phases")?.as_integer().filter(|n| [1, 3].contains(n));
    phases.ok_or_else(|| ConfigError::Invalid("wiring.phases".into()))
}

/// The supply's power factor without and with a choke.
fn power_factors(cfg: &Config) -> Result<[f64; 2], ConfigError> {
    let of = |key: &str| {
        positive(cfg, key).and_then(|v| if v > 1.0 { Err(ConfigError::Invalid(key.into())) } else { Ok(v) })
    };
    Ok([of("wiring.power_factor")?, of("wiring.power_factor_with_choke")?])
}

/// The current in a line per watt from the mains, A.
pub(crate) fn to_amps(cfg: &Config) -> Result<f64, ConfigError> {
    let factor = power_factors(cfg)?[usize::from(switch(cfg, "wiring.line_choke")?)];
    Ok(1.0 / ((phases(cfg)? as f64).sqrt() * positive(cfg, "wiring.line_voltage_v")? * factor))
}

/// What the drives take from the line over a pass.
struct Supply {
    /// W, every `dt` s: positive drawn, negative fed back.
    powers: Vec<f64>,
    dt: f64,
    regenerative: bool,
    /// One DC link for all, so one rectifier.
    shared: bool,
}

/// The power the drives take from the line, over the cycle's second pass or the configured path, as means over some 1 ms:
/// with effects.dc_link what the simulated rectifiers draw and the line module feeds back, a shared link counted once;
/// without it each drive's own electrical power where it is positive, as its rectifier gives nothing back.
fn supply_powers(entry: &MachineEntry, cfg: &Config) -> Result<Supply, ConfigError> {
    let refused = |e: crate::CommandError| ConfigError::Invalid(e.key.into());
    let mut sim = Sim::new(entry, cfg)?;
    let path = match sim.plan_configured_path() {
        Some(points) => {
            sim.command(Command::Trajectory(points.map_err(refused)?)).map_err(refused)?;
            true
        }
        None => {
            sim.command(Command::StartCycle).map_err(refused)?;
            false
        }
    };
    let every = ((1e-3 / sim.dt).round() as u64).max(1);
    let first = sim.control.cycle_passes();
    let (mut powers, mut sum, mut steps) = (Vec::new(), 0.0, 0);
    let p = sim.control.drive_params();
    let (link, shared, regenerative) = (p.dc_link, p.dc_link && p.shared_dc_link, p.regenerative);
    // As `analysis::record_cycle`: the pass after the first.
    while sim.control.enabled() {
        if sim.time() > crate::analysis::LONGEST_RUN_S {
            return Err(refused(crate::CommandError { key: "error-cycle-timeout" }));
        }
        let passes = sim.control.cycle_passes() - first;
        if if path { !sim.control.busy() } else { passes >= 3 } {
            break;
        }
        sim.step();
        sim.check()?;
        if !(path || passes == 2) {
            continue;
        }
        let of = |d: &crate::drive::Drive| if link { d.rectifier_power - d.mains_power } else { d.power.max(0.0) };
        // Every step, not every millisecond: a rectifier draws in short pulses.
        sum += sim.control.drives.iter().take(if shared { 1 } else { usize::MAX }).map(of).sum::<f64>();
        steps += 1;
        if steps == every {
            crate::analysis::check_cancelled();
            powers.push(sum / every as f64);
            (sum, steps) = (0.0, 0);
        }
    }
    Ok(Supply { powers, dt: every as f64 * sim.dt, regenerative, shared })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand: way C carries 15.2 A with 1.5 mm^2 at 40 degC; at 50 degC with three bundled 15.2 * 0.82 * 0.70 = 8.72 A,
    /// so 9 A need 2.5 mm^2 (21 * 0.574 = 12.05 A). At 42.5 degC the factor lies halfway: 0.955. Copper: 10 m of
    /// 1.5 mm^2 are 0.02063 * 10 / 1.5 = 0.1375 ohm. 200 A are beyond the table.
    #[test]
    fn a_cable_carries_what_the_table_and_its_factors_give() {
        let cool = Laid { method: 2, ambient_c: 40.0, together: 1.0 };
        let warm = Laid { method: 2, ambient_c: 50.0, together: 3.0 };
        assert_eq!(cool.carries(1.5), 15.2);
        assert!((warm.carries(1.5) - 8.7248).abs() < 1e-9);
        assert_eq!((cool.choose(9.0, |_| true), warm.choose(9.0, |_| true)), (0.75, 2.5));
        assert!((Laid { ambient_c: 42.5, ..cool }.factor() - 0.955).abs() < 1e-12);
        assert!((conductor(10.0, 1.5) - 0.13753).abs() < 1e-4);
        assert!(cool.choose(200.0, |_| true).is_nan());
        assert_eq!((Laid { ambient_c: 65.0, ..cool }.factor(), Laid { together: 15.0, ..cool }.factor()), (0.0, 0.0));
    }

    /// A 16 A breaker in a cabinet of 40 °C carries 16 (1 - 0.006 * 10) = 15.04 A (the maker's table: 15.1), at 55 °C 13.6 A: 14 A,
    /// which it holds at 30 °C, take the 20 A one there (17 A). Below 30 °C it counts as printed.
    #[test]
    fn a_breaker_carries_less_in_a_warm_cabinet() {
        let cfg = Config::parse("format_version = 1").unwrap();
        let keeps = |air| breaker_derating(&cfg, air).unwrap();
        assert!((16.0 * keeps(40.0) - 15.04).abs() < 1e-12 && (16.0 * keeps(55.0) - 13.6).abs() < 1e-12);
        assert_eq!((keeps(30.0), keeps(10.0)), (1.0, 1.0));
        assert_eq!(breaker(14.0, 14.0, 196.0, keeps(30.0)), 16.0);
        assert_eq!(breaker(14.0, 14.0, 196.0, keeps(55.0)), 20.0);
    }

    /// 11 A take a 13 A breaker; with peaks of 70 A, above 5 * 13 = 65 A, the 16 A one.
    /// A pass of 60 s with 40 A for 20 s and nothing for 40 s: RMS 40 / sqrt(3) = 23.1 A, peak below 5 * 25 A. After
    /// 20 s = 4.37 time constants the bimetal is at 1600 (1 - e^-4.37) = 1580 A^2 (what is left of the pass before, e^-13,
    /// does not count), above (1.13 * 25)^2 = 798 and (1.13 * 32)^2 = 1308 and below (1.13 * 40)^2 = 2043: 40 A.
    /// The time constant: 2.55^2 (1 - e^(-1 / 4.574)) = 6.5025 * 0.19637 = 1.2769 = 1.13^2.
    #[test]
    fn a_breaker_holds_the_current_its_peaks_and_its_warmth() {
        assert_eq!((breaker(11.0, 60.0, 121.0, 1.0), breaker(11.0, 70.0, 121.0, 1.0)), (13.0, 16.0));
        assert!(breaker(130.0, 130.0, 1.0, 1.0).is_nan());
        let pass: Vec<f64> = (0..60_000).map(|i| if i < 20_000 { 40.0 } else { 0.0 }).collect();
        let warmth = bimetal(&pass, 1e-3);
        assert!((warmth - 1580.0).abs() < 1.0, "{warmth}");
        assert_eq!((breaker(23.1, 40.0, 23.1 * 23.1, 1.0), breaker(23.1, 40.0, warmth, 1.0)), (25.0, 40.0));
        assert!((2.55f64.powi(2) * (1.0 - (-1.0 / BIMETAL_S).exp()) - HELD * HELD).abs() < 1e-4);
        // A steady current warms it to its square.
        assert!((bimetal(&[10.0; 100], 1e-3) - 100.0).abs() < 1e-9);
    }

    /// 230 V to earth, 10 kA in front: 0.023 ohm. 20 m of 2.5 mm^2: cold 20 / 58 / 2.5 = 0.13793 ohm, highest
    /// 230 / sqrt(0.023^2 + 0.13793^2) = 230 / 0.13983 = 1644.8 A. To earth warm 2 * 0.02063 * 20 / 2.5 = 0.33008 ohm, with
    /// the supply 0.35308: 651.4 A. That is 40 times 16 A: off in 0.1 s; 13 times 50 A: 0.1 s; 8.1 times 80 A: 120 s. The
    /// short circuit's heat is at most 1644.8^2 * 0.1 = 270 540 A^2 s, the breaker lets 55 000 through: sqrt / 115 = 2.039 mm^2.
    /// A protective conductor beside 10, 25 and 50 mm^2 has 10, 16 and 25.
    #[test]
    fn a_short_circuit_is_switched_off_in_time() {
        let feed = Feed { to_earth_v: 230.0, short_circuit_a: 1e4, length_m: 20.0, let_through_a2s: 55e3 };
        assert!((feed.highest(2.5) - 1644.8).abs() < 0.5, "{}", feed.highest(2.5));
        assert!((feed.lowest(2.5) - 651.4).abs() < 0.1, "{}", feed.lowest(2.5));
        assert_eq!([16.0, 50.0, 80.0].map(|rated| feed.off_after(2.5, rated)), [0.1, 0.1, 120.0]);
        assert!((feed.least_section(2.5) - 2.039).abs() < 1e-3);
        assert_eq!([10.0, 25.0, 50.0].map(protective), [10.0, 16.0, 25.0]);
        assert_eq!((off_within(32.0, 230.0), off_within(40.0, 230.0)), (0.4, 5.0));
        // 400, 480 and 690 V between three lines, 100 V on one.
        let of = |line: f64| off_within(16.0, line / 3f64.sqrt());
        assert_eq!([of(400.0), of(480.0), of(690.0), off_within(16.0, 100.0)], [0.4, 0.2, 0.2, 0.8]);
    }

    /// A power factor of 0.65 is a distortion of sqrt((0.98 / 0.65)^2 - 1) = sqrt(1.27314) = 1.1283, of 0.90
    /// sqrt(0.18568) = 0.4309: ABB's Technical Note 060 has 80 to 120 % without and 35 to 50 % with a choke. A motor in
    /// 42 degC at 1200 m is read at 45 degC and 1500 m: 0.93; in the cold it gives no more than its rating.
    #[test]
    fn the_line_s_distortion_and_the_motors_air() {
        assert!((100.0 * distortion(0.65) - 112.83).abs() < 0.1 && (100.0 * distortion(0.90) - 43.09).abs() < 0.1);
        assert_eq!(motor_derating(42.0, 1200.0), Some(0.93));
        assert_eq!(
            (motor_derating(20.0, 0.0), motor_derating(60.0, 0.0), motor_derating(20.0, 5e3)),
            (Some(1.0), None, None)
        );
    }

    /// 0.8 x 2.0 x 0.6 m. Free: 1.8 * 2 * 1.4 + 1.4 * 0.8 * 0.6 = 5.04 + 0.672 = 5.712 m^2. On a wall:
    /// 1.4 * 0.8 * 2.6 + 1.8 * 0.6 * 2 = 2.912 + 2.16 = 5.072 m^2.
    #[test]
    fn a_cabinet_has_the_standards_surface() {
        let size = [0.8, 2.0, 0.6];
        assert!((surface(size, false) - 5.712).abs() < 1e-12 && (surface(size, true) - 5.072).abs() < 1e-12);
    }
}
