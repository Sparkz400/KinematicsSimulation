//! From the motor back to the cabinet: each motor's cable (its cross-section, voltage drop and loss, and what its
//! resistance leaves of the drive's voltage), the supply's current, fuse and cable, and the cabinet's heat with the
//! temperature it settles at. The currents are those of the config's cycle or path; the settings `[wiring]` and
//! `[cabinet]` (`practice`). Not covered: short-circuit capacity, disconnection times and EMC.

use crate::analysis::{analyse_cycle_with, supply_energy};
use crate::finding::{Finding, Findings};
use crate::practice::{choice, number, per_motor, positive, switch, value};
use crate::{Command, Sim, catalog};
use sim_core::{Config, ConfigError, MachineEntry};

/// Copper's resistance at 70 degC, the PVC insulation's limit, ohm mm^2/m: 1/58 at 20 degC, times 1 + 0.00393 * 50.
const COPPER_70C: f64 = 0.020630;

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
const TRIPS_AT_ONCE: f64 = 5.0;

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

/// The smallest breaker for the current `rms` whose instant trip lies above `peak`, A; NaN above 125 A.
pub fn breaker(rms: f64, peak: f64) -> f64 {
    BREAKERS.into_iter().find(|b| *b >= rms && TRIPS_AT_ONCE * b >= peak).unwrap_or(f64::NAN)
}

/// The surface a cabinet gives heat off through, m^2 (IEC 60890, as the cabinet makers calculate it): width, height, depth.
pub fn surface([w, h, d]: [f64; 3], on_wall: bool) -> f64 {
    if on_wall { 1.4 * w * (h + d) + 1.8 * d * h } else { 1.8 * h * (w + d) + 1.4 * w * d }
}

/// `named`: the config whose `[parts]` still name the drives, for their printed losses; `cfg` the same with its parts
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
        // The model's one winding has three times a phase's resistance (`catalog`: its loss is R i^2 with the phase's RMS).
        let added = if mm2.is_finite() { 3.0 * conductor(lengths[k], mm2) } else { 0.0 };
        let ohm = own.positive("motor.resistance_ohm")? + added;
        crate::practice::set_motor_value(&mut with_cables, n, id, "resistance_ohm", ohm)?;
        cables.push((amps, mm2, added));
    }
    let mut sim = Sim::new(entry, &with_cables)?;
    let load = analyse_cycle_with(&mut sim, false).map_err(refused)?;
    let mut cable_loss = 0.0;
    for (k, id) in motors.iter().enumerate() {
        let (amps, mm2, added) = cables[k];
        let m = &load.motors[k];
        let mut row = |quantity, value, unit| found.rows.push(Finding::new(quantity, *id, value, unit));
        row("motor_cable_section", mm2, "mm²");
        let loss = added * m.rms_current * m.rms_current;
        cable_loss += loss;
        row("motor_cable_loss", loss, "W");
        let most = sim.control.drive_params_of(k).max_voltage;
        if most.is_finite() {
            row("motor_cable_drop", 100.0 * added * m.peak_current / most, "%");
        }
        row("torque_use_without_cable", 100.0 * bare.motors[k].utilisation, "%");
        found.rows.push(Finding::new("torque_use_with_cable", *id, 100.0 * m.utilisation, "%").at_most(100.0));
        found.rows.push(Finding::new("motor_cable_current", *id, amps, "A").at_most(laid.carries(mm2)));
    }

    // What the supply gives over a pass: the drives' power each millisecond, what they and the rest of the cabinet lose on top.
    let drives: Vec<Option<(String, f64, f64)>> =
        motors.iter().map(|id| catalog::drive_loss(named, id)).collect::<Result<_, _>>()?;
    let (powers, regenerative) = supply_powers(entry, &with_cables)?;
    let mean = supply_energy(&with_cables, &load) / load.duration;
    let share = number(cfg, "cabinet.drive_loss_share", 0.0)?;
    let printed: f64 = drives.iter().flatten().map(|d| d.1).sum();
    let estimated = share * mean.max(0.0) * drives.iter().filter(|d| d.is_none()).count() as f64 / n as f64;
    let drive_loss = printed + estimated;
    let other = number(cfg, "wiring.other_power_w", 0.0)?;
    let volts = positive(cfg, "wiring.line_voltage_v")?;
    let phases = match value(cfg, "wiring.phases")?.as_integer() {
        Some(1) => 1.0,
        Some(3) => 3.0_f64,
        _ => return Err(ConfigError::Invalid("wiring.phases".into())),
    };
    let power_factor = positive(cfg, "wiring.power_factor")?;
    if power_factor > 1.0 {
        return Err(ConfigError::Invalid("wiring.power_factor".into()));
    }
    let to_amps = 1.0 / (phases.sqrt() * volts * power_factor);
    let amps: Vec<f64> = powers
        .iter()
        // Without a regenerative supply the rectifier takes nothing back.
        .map(|p| to_amps * (if regenerative { p.abs() } else { p.max(0.0) } + drive_loss + other))
        .collect();
    let rms = (amps.iter().map(|a| a * a).sum::<f64>() / amps.len().max(1) as f64).sqrt();
    let peak = amps.iter().copied().fold(0.0, f64::max);
    let fuse = breaker(rms, peak);
    let length = number(cfg, "wiring.supply_cable_length_m", 0.0)?;
    let most_drop = positive(cfg, "wiring.max_voltage_drop")?;
    // Out and back on one phase, sqrt(3) of a conductor's drop between two lines on three.
    let drop = |mm2: f64| (if phases == 1.0 { 2.0 } else { 3f64.sqrt() }) * conductor(length, mm2) * rms / volts;
    let supply_mm2 = match number(cfg, "wiring.supply_cable_mm2", 0.0)? {
        0.0 => laid.choose(fuse, |mm2| drop(mm2) <= most_drop),
        given => given,
    };
    found.rows.push(Finding::new("supply_power", "", mean.max(0.0) + drive_loss + other, "W"));
    found.rows.push(Finding::new("supply_current", "", rms, "A"));
    found.rows.push(Finding::new("supply_current_peak", "", peak, "A"));
    found.rows.push(Finding::new("fuse", "", fuse, "A").at_most(laid.carries(supply_mm2)));
    found.rows.push(Finding::new("supply_cable_section", "", supply_mm2, "mm²"));
    found.rows.push(Finding::new("supply_voltage_drop", "", 100.0 * drop(supply_mm2), "%").at_most(100.0 * most_drop));

    // The cabinet: what turns to heat in it, and where its temperature settles.
    let resistor: f64 = {
        let shared = with_cables.bool("effects.shared_dc_link").unwrap_or(false);
        load.motors.iter().take(if shared { 1 } else { n }).map(|m| m.resistor_energy).sum::<f64>() / load.duration
    };
    let inside = if switch(cfg, "cabinet.resistor_inside")? { resistor } else { 0.0 };
    let module = if with_cables.bool("effects.dc_link").unwrap_or(false) {
        (1.0 - with_cables.positive("ratings.line_module_efficiency").unwrap_or(1.0)) * mean.max(0.0)
    } else {
        0.0
    };
    let heat = drive_loss + module + inside + number(cfg, "cabinet.other_heat_w", 0.0)?;
    let size =
        [positive(cfg, "cabinet.width_m")?, positive(cfg, "cabinet.height_m")?, positive(cfg, "cabinet.depth_m")?];
    let area = surface(size, choice(cfg, "cabinet.placement", &PLACEMENTS)? == 1);
    let through = positive(cfg, "cabinet.heat_transfer_w_m2k")? * area;
    let (outside, most) = (number(cfg, "cabinet.ambient_c", -50.0)?, number(cfg, "cabinet.max_inside_c", -50.0)?);
    let settles = outside + heat / through;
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
    // With a fan or a cooler the inside is held at the most it may be.
    let air = settles.min(most).max(0.0);
    let mut warm = cfg.clone();
    crate::set_config(entry, &mut warm, "ratings.drive_ambient_c", toml::Value::Float(air))?;
    for (k, drive) in drives.iter().enumerate() {
        // Only Siemens' rows say how their current falls with the temperature: the others are judged as printed.
        let Some((article, _, rated)) = drive else { continue };
        if let Ok(factor) = catalog::drive_derating(&warm, article) {
            let row = Finding::new("drive_current_in_cabinet", motors[k], load.motors[k].rms_current, "A");
            found.rows.push(row.at_most(factor * rated));
        } else {
            found.note("electrics-no-derating", article.clone());
        }
    }
    found.rows.push(Finding::new("motor_cable_loss_total", "", cable_loss, "W"));
    if drives.iter().any(Option::is_none) {
        found.note("electrics-loss-estimated", format!("{:.0} %", 100.0 * share));
    }
    if cables.iter().any(|c| c.1.is_nan()) || supply_mm2.is_nan() || fuse.is_nan() {
        found.note("electrics-beyond-table", "");
    }
    found.note("electrics-limits", "");
    Ok(found)
}

/// The sum of the drives' electrical power, W, each millisecond of the cycle's second pass or of the configured path, and
/// whether the supply feeds back.
fn supply_powers(entry: &MachineEntry, cfg: &Config) -> Result<(Vec<f64>, bool), ConfigError> {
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
    let mut out = Vec::new();
    // As `analysis::record_cycle`: the pass after the first, at most 600 s.
    while sim.time() < 600.0 && sim.control.enabled() {
        let passes = sim.control.cycle_passes() - first;
        if if path { !sim.control.busy() } else { passes >= 3 } {
            break;
        }
        sim.step();
        if (path || passes == 2) && sim.step % every == 0 {
            crate::analysis::check_cancelled();
            out.push(sim.control.drives.iter().map(|d| d.power).sum());
        }
    }
    Ok((out, sim.control.drive_params().regenerative))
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

    /// 11 A take a 13 A breaker; with peaks of 70 A, above 5 * 13 = 65 A, the 16 A one.
    #[test]
    fn a_breaker_holds_the_current_and_its_peaks() {
        assert_eq!((breaker(11.0, 60.0), breaker(11.0, 70.0)), (13.0, 16.0));
        assert!(breaker(130.0, 130.0).is_nan());
    }

    /// 0.8 x 2.0 x 0.6 m. Free: 1.8 * 2 * 1.4 + 1.4 * 0.8 * 0.6 = 5.04 + 0.672 = 5.712 m^2. On a wall:
    /// 1.4 * 0.8 * 2.6 + 1.8 * 0.6 * 2 = 2.912 + 2.16 = 5.072 m^2.
    #[test]
    fn a_cabinet_has_the_standards_surface() {
        let size = [0.8, 2.0, 0.6];
        assert!((surface(size, false) - 5.712).abs() < 1e-12 && (surface(size, true) - 5.072).abs() < 1e-12);
    }
}
