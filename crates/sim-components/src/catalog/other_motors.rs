//! The motors of the catalogue that are no servo motors: stepper motors (`stepper`) and induction motors (`induction`), as
//! `parts.motor` puts them into a config of that `motor.kind`.

use super::{Row, number, rows, set, set_curve, set_if_present, set_or_add, table, table_names, unknown};
use sim_core::{Config, ConfigError};
use std::f64::consts::{SQRT_2, TAU};

const KINDS: [(&str, &str); 2] = [("stepper", "stepper_motors"), ("induction", "induction_motors_")];

/// The motor kind of a config: "servo" where it does not say.
pub fn motor_kind(cfg: &Config) -> &str {
    cfg.get("motor.kind").ok().and_then(|v| v.as_str()).unwrap_or("servo")
}

fn all(kind: &str) -> impl Iterator<Item = (&'static str, Row)> {
    let begins = KINDS.iter().find(|(k, _)| *k == kind).map(|(_, b)| *b);
    table_names()
        .filter(move |name| begins.is_some_and(|b| name.split_once('/').is_some_and(|(_, file)| file.starts_with(b))))
        .flat_map(|name| rows(table(name)).into_iter().map(move |r| (name, r)))
}

/// The stepper or induction motors of the catalogue by part number; empty for another kind.
pub fn other_motor_articles(kind: &str) -> Vec<&'static str> {
    all(kind).map(|(_, r)| r["part_number"]).collect()
}

/// A stepper or induction motor by its part number: its kind, its row and the table it is in.
pub(super) fn find(article: &str) -> Option<(&'static str, Row, &'static str)> {
    KINDS.iter().find_map(|(kind, _)| {
        all(kind).find(|(_, r)| r["part_number"] == article).map(|(file, row)| (*kind, row, file))
    })
}

/// The weight, kg, with or without the holding brake; `None` where the row has none.
pub(super) fn mass(row: &Row, brake: bool) -> Option<f64> {
    number(row, if brake { "mass_with_brake_kg" } else { "mass_kg" })
}

/// The torque a stepper's maker prints over the speed (`stepper_torque_curves.csv`), without or with field weakening; empty
/// where there is none.
pub fn printed_curve(article: &str, weakened: bool) -> Vec<(f64, f64)> {
    let quantity = if weakened { "field_weakened_peak_torque_48v" } else { "peak_torque_48v" };
    table_names()
        .filter(|name| name.ends_with("/stepper_torque_curves.csv"))
        .flat_map(|name| rows(table(name)))
        .filter(|r| r["part_number"] == article && r["quantity"] == quantity)
        .filter_map(|r| Some((number(&r, "speed_rad_s")?, number(&r, "torque_nm")?)))
        .collect()
}

/// What such a motor leaves to an estimate (`estimate-<name>`).
pub(super) fn estimated(kind: &str, row: &Row) -> Vec<&'static str> {
    if kind == "induction" {
        // No name plate has the winding; how long it takes to warm is not printed either.
        return vec!["motor-equivalent-circuit", "motor-thermal-time"];
    }
    let mut out = Vec::new();
    if number(row, "detent_torque_nm").is_none() {
        out.push("motor-detent");
    }
    if number(row, "rated_speed_rad_s").is_none() {
        out.push("motor-rated");
    }
    if number(row, "thermal_time_constant_s").is_none() {
        out.push("motor-thermal-time");
    }
    if printed_curve(row["part_number"], false).is_empty() {
        out.push("motor-pull-out");
    }
    out
}

/// The DC link of the config and its braking and trip levels, which move with it.
fn set_bus(cfg: &mut Config, bus: f64) -> Result<(), ConfigError> {
    let scale = bus / cfg.positive("drive.bus_voltage_v")?;
    for rating in ["ratings.braking_threshold_v", "ratings.dc_link_overvoltage_v"] {
        if let Ok(voltage) = cfg.f64(rating) {
            set(cfg, rating, voltage * scale)?;
        }
    }
    set(cfg, "drive.bus_voltage_v", bus)
}

/// The winding with the current controller retuned for it: Kp = L / T for the config's own time constant T, Tn = L / R.
fn set_winding(cfg: &mut Config, resistance: f64, inductance: f64, tn: f64) -> Result<(), ConfigError> {
    let time_constant = cfg.positive("motor.inductance_h")? / cfg.positive("drive.current_kp_v_a")?;
    set(cfg, "motor.resistance_ohm", resistance)?;
    set(cfg, "motor.inductance_h", inductance)?;
    set(cfg, "drive.current_kp_v_a", inductance / time_constant)?;
    set(cfg, "drive.current_tn_s", tn)
}

pub(super) fn apply(cfg: &mut Config, kind: &str, row: &Row, brake: bool) -> Result<(), ConfigError> {
    let article = row["part_number"];
    let need = |column: &str| number(row, column).ok_or_else(|| unknown("motor", article));
    if kind == "stepper" { stepper(cfg, row, brake, &need) } else { induction(cfg, article, brake, &need) }
}

type Need<'a> = &'a dyn Fn(&str) -> Result<f64, ConfigError>;

/// A stepper motor. The drive is set to its rated current; the torque constant is its holding torque over the current it
/// is held at (the stall current, where one is printed), the back-EMF constant sqrt(2) times the printed RMS constant of
/// a phase. Its torque over speed is held to the maker's curve where there is one (`motor.pull_out_speed_rad_s`).
///
/// Behind a closed-loop drive (`drive.stepper_control = "closed_loop"`) the current follows the torque up to the motor's
/// highest: the peak torque is the maker's, and with effects.field_weakening the curve is the one printed for it.
fn stepper(cfg: &mut Config, row: &Row, brake: bool, need: Need) -> Result<(), ConfigError> {
    let get = |column: &str| number(row, column);
    let article = row["part_number"];
    let rated = need("rated_current_a")?;
    let stall = get("stall_current_a").unwrap_or(rated);
    let kt = need("holding_torque_nm")? / stall;
    let ke = SQRT_2 * need("phase_voltage_constant_v_s_rad")?;
    let bus = need("dc_link_voltage_v")?;
    let with_brake = |column: &str| need(column).map_err(|_| unknown("motor", &format!("{article} with brake")));
    let rotor = if brake { with_brake("rotor_inertia_with_brake_kgm2")? } else { need("rotor_inertia_kgm2")? };
    // The detent torque no maker's document gives: the config's own share of the holding torque.
    let closed = crate::stepper::closed_loop(cfg)?;
    let weakened = closed && cfg.bool("effects.field_weakening").unwrap_or(false);
    let curve = printed_curve(article, weakened);
    let detent = match get("detent_torque_nm") {
        Some(detent) => detent,
        None => {
            let held = cfg.positive("motor.torque_constant_nm_a")? * cfg.positive("motor.rated_current_a")?;
            cfg.non_negative("motor.detent_torque_nm")? / held * kt * stall
        }
    };
    set(cfg, "motor.detent_torque_nm", detent)?;
    set(cfg, "motor.rotor_inertia_kgm2", rotor)?;
    set(cfg, "motor.rotor_teeth", need("pole_pairs")?)?;
    set_if_present(cfg, "motor.pole_pairs", need("pole_pairs")?)?;
    set(cfg, "motor.torque_constant_nm_a", kt)?;
    if closed {
        set_if_present(cfg, "drive.stepper_current_a", rated)?;
    } else {
        set(cfg, "drive.stepper_current_a", rated)?;
    }
    set(cfg, "motor.rated_current_a", stall)?;
    set_if_present(cfg, "motor.stall_current_a", stall)?;
    let most = get("max_current_a").unwrap_or(stall);
    set(cfg, "motor.max_current_a", most)?;
    set(cfg, "motor.torque_constant_at_max_current_nm_a", get("max_torque_nm").map_or(kt, |t| (t / most).min(kt)))?;
    // Lq is the winding's inductance; where both are printed one of the seven motors has it wrong (see the table's notes).
    let inductance = get("phase_inductance_q_h").map_or_else(|| need("phase_inductance_h"), Ok)?;
    let resistance = need("phase_resistance_ohm")?;
    set_winding(cfg, resistance, inductance, inductance / resistance)?;
    set_if_present(cfg, "motor.d_inductance_h", get("phase_inductance_d_h").unwrap_or(inductance))?;
    if let Some(seconds) = get("thermal_time_constant_s") {
        set(cfg, "motor.thermal_time_constant_s", seconds)?;
    }
    if brake {
        set(cfg, "motor.brake_torque_nm", with_brake("brake_torque_nm")?)?;
        for (key, column) in [("engage", "brake_engage_delay_s"), ("release", "brake_release_delay_s")] {
            if let Some(delay) = get(column) {
                set_if_present(cfg, &format!("brake.{key}_delay_s"), delay)?;
            }
        }
    }
    let printed_top = need("max_speed_rad_s")?;
    let top = if weakened { curve.last().map_or(printed_top, |p| p.0) } else { printed_top };
    let speed = get("rated_speed_rad_s").unwrap_or(cfg.positive("drive.rated_speed_rad_s")?.min(top / 1.1));
    let peak = if closed { get("max_torque_nm").unwrap_or(kt * most).min(kt * most) } else { kt * rated };
    set(cfg, "drive.peak_torque_nm", peak)?;
    set(cfg, "drive.rated_torque_nm", get("rated_torque_nm").unwrap_or(kt * rated))?;
    set(cfg, "drive.rated_speed_rad_s", speed)?;
    set(cfg, "drive.no_load_speed_rad_s", top)?;
    set_if_present(cfg, "drive.max_speed_rad_s", top)?;
    set_if_present(cfg, "drive.back_emf_constant_v_s_rad", ke)?;
    set_curve(cfg, "motor", ["pull_out_speed_rad_s", "pull_out_torque_nm"], &curve)?;
    set_bus(cfg, bus)
}

/// The equivalent circuit of an induction motor per phase (star), ohm at the rated frequency.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Circuit {
    pub stator: f64,
    pub rotor: f64,
    /// Each of the two leakage reactances.
    pub leakage: f64,
    pub magnetizing: f64,
}

/// What a name plate says, per phase and in SI units.
#[derive(Debug, Clone, Copy)]
struct Plate {
    /// Phase voltage and current, RMS.
    voltage: f64,
    current: f64,
    power_factor: f64,
    slip: f64,
    /// Synchronous speed, rad/s.
    synchronous: f64,
    torque: f64,
    breakdown_torque: f64,
    starting_current: f64,
    /// What of the rated losses is the iron's, W: 0 books them all on the windings.
    iron: f64,
}

impl Plate {
    /// Rotor resistance and magnetizing reactance that go with a stator resistance and leakage at the rated point: the
    /// voltage behind the stator, E = |V - I (Rs + jX)|, gives the rated torque 3 E^2 a / (a^2 + X^2) / omega_s with
    /// a = Rr / s (the larger root), and the reactive power that the rotor's leakage leaves is the magnetizing branch's.
    fn circuit(&self, stator: f64, leakage: f64) -> Option<Circuit> {
        let (active, reactive) = (self.current * self.power_factor, self.current * self.power_factor.acos().sin());
        // V - (Ia - j Ir) (Rs + j X).
        let (re, im) = (self.voltage - active * stator - reactive * leakage, reactive * stator - active * leakage);
        let e2 = re * re + im * im;
        let k = 3.0 * e2 / (self.torque * self.synchronous);
        let a = 0.5 * (k + (k * k - 4.0 * leakage * leakage).max(0.0).sqrt());
        let into = re * reactive + im * active; // Im(E conj(I))
        let magnetizing = e2 / (into - e2 * leakage / (a * a + leakage * leakage));
        (magnetizing > 0.0 && k >= 2.0 * leakage && re > 0.0).then_some(Circuit {
            stator,
            rotor: a * self.slip,
            leakage,
            magnetizing,
        })
    }

    /// The leakage that gives the printed breakdown torque with this stator resistance; `None` where none does.
    fn with_breakdown(&self, stator: f64) -> Option<Circuit> {
        let above = |x: f64| self.circuit(stator, x).filter(|c| self.breakdown(c) >= self.breakdown_torque);
        let (mut low, mut high) = (0.0, self.voltage / self.current);
        let mut found = above(low)?;
        for _ in 0..60 {
            let middle = 0.5 * (low + high);
            match above(middle) {
                Some(c) => (low, found) = (middle, c),
                None => high = middle,
            }
        }
        Some(found)
    }

    /// 3 U_th^2 / (2 omega_s (R_th + sqrt(R_th^2 + (X_th + X)^2))), as `Induction::breakdown`.
    fn breakdown(&self, c: &Circuit) -> f64 {
        let whole = c.magnetizing + c.leakage;
        let n = c.stator * c.stator + whole * whole;
        let u2 = (self.voltage * c.magnetizing).powi(2) / n;
        let (r, x) = (
            c.stator * c.magnetizing * c.magnetizing / n,
            c.magnetizing * (c.stator * c.stator + c.leakage * whole) / n,
        );
        3.0 * u2 / (2.0 * self.synchronous * (r + r.hypot(x + c.leakage)))
    }

    /// The current with the rotor locked.
    fn starting(&self, c: &Circuit) -> f64 {
        // Z = Rs + jX + (jXm)(Rr + jX) / (Rr + j(X + Xm)).
        let whole = c.leakage + c.magnetizing;
        let n = c.rotor * c.rotor + whole * whole;
        let r = c.stator + c.magnetizing * c.magnetizing * c.rotor / n;
        let x = c.leakage + c.magnetizing * (c.rotor * c.rotor + c.leakage * whole) / n;
        self.voltage / r.hypot(x)
    }
}

/// The equivalent circuit an induction motor's name plate leads to [estimate]: no maker prints the resistances and
/// inductances. The rated point (torque, speed, voltage, current, power factor) and the breakdown torque fix the rotor
/// resistance, the magnetizing reactance and the leakage (taken alike in stator and rotor) for a given stator resistance. That
/// is at most what the rated losses leave beside the rotor's, (P_in - T omega_s) / (3 I^2), all of them but `Plate::iron`
/// taken as the stator winding's; it is lowered until the current with the rotor locked is no higher than the printed one.
fn circuit(plate: &Plate) -> Option<Circuit> {
    let input = 3.0 * plate.voltage * plate.current * plate.power_factor;
    let most = (input - plate.iron - plate.torque * plate.synchronous) / (3.0 * plate.current * plate.current);
    let fits = |stator: f64| plate.with_breakdown(stator).filter(|c| plate.starting(c) <= plate.starting_current);
    if let Some(c) = fits(most) {
        return Some(c);
    }
    let (mut low, mut high) = (0.0, most);
    let mut found = fits(low)?;
    for _ in 0..60 {
        let middle = 0.5 * (low + high);
        match fits(middle) {
            Some(c) => (low, found) = (middle, c),
            None => high = middle,
        }
    }
    Some(found)
}

/// The equivalent circuit of an induction motor of the catalogue; `None` for a part number that is none.
pub fn induction_circuit(article: &str) -> Option<Circuit> {
    circuit_beside(article, 0.0)
}

/// The iron loss of an induction motor of the catalogue at its rated voltage and frequency, W [estimate]: 20 % of its printed
/// losses at full load, the mean of common motors (15 to 25 %). Its efficiencies at part load do not tell it: what they leave
/// at no load beside the magnetizing current's copper loss comes out at 0 for the motors with six and eight poles.
fn induction_iron(article: &str) -> Option<f64> {
    let (_, row, _) = find(article)?;
    Some(0.2 * number(&row, "rated_power_w")? * (1.0 / number(&row, "efficiency_full_load")? - 1.0))
}

fn circuit_beside(article: &str, iron: f64) -> Option<Circuit> {
    let (kind, row, _) = find(article)?;
    if kind != "induction" {
        return None;
    }
    let get = |column: &str| number(&row, column);
    let synchronous = TAU * get("rated_frequency_hz")? / get("pole_pairs")?;
    let (speed, current) = (get("rated_speed_rad_s")?, get("rated_current_a")?);
    let torque = get("rated_power_w")? / speed;
    circuit(&Plate {
        voltage: get("line_voltage_v")? / 3f64.sqrt(),
        current,
        power_factor: get("power_factor")?,
        slip: 1.0 - speed / synchronous,
        synchronous,
        torque,
        breakdown_torque: get("breakdown_torque_ratio")? * torque,
        starting_current: get("starting_current_ratio")? * current,
        iron,
    })
}

/// An induction motor by its name plate, on a DC link of 1.35 times its line voltage. The equivalent circuit is worked out
/// from the plate (`induction_circuit`); the converter's overload, highest over rated current and torque, stays the
/// config's, within the breakdown torque.
fn induction(cfg: &mut Config, article: &str, brake: bool, need: Need) -> Result<(), ConfigError> {
    if brake {
        return Err(unknown("motor", &format!("{article} with brake")));
    }
    let mut c = induction_circuit(article).ok_or_else(|| unknown("motor", article))?;
    // With the iron loss on it is told apart from the stator winding's.
    if cfg.bool("effects.iron_loss").unwrap_or(false) {
        let beside = induction_iron(article).and_then(|iron| Some((iron, circuit_beside(article, iron)?)));
        let (iron, circuit) = beside.ok_or_else(|| unknown("motor", article))?;
        c = circuit;
        set_or_add(cfg, "motor.rated_iron_loss_w", iron)?;
    }
    let frequency = need("rated_frequency_hz")?;
    let (torque, speed, current) = (need("rated_torque_nm")?, need("rated_speed_rad_s")?, need("rated_current_a")?);
    let pairs = need("pole_pairs")?;
    let synchronous = TAU * frequency / pairs;
    let overload = |key: &str, rated: &str| Ok::<f64, ConfigError>(cfg.positive(key)? / cfg.positive(rated)?);
    let current_overload = overload("motor.max_current_a", "motor.rated_current_a")?;
    let torque_overload = overload("drive.peak_torque_nm", "drive.rated_torque_nm")?;
    let l = |reactance: f64| reactance / (TAU * frequency);
    let (lm, leak) = (l(c.magnetizing), l(c.leakage));
    let whole = lm + leak;
    // sigma L_s = L_s - L_m^2 / L_r, and seen by the stator's current the resistance R_s + (L_m / L_r)^2 R_r.
    let transient = whole - lm * lm / whole;
    let seen = c.stator + (lm / whole).powi(2) * c.rotor;
    set(cfg, "motor.pole_pairs", pairs)?;
    set(cfg, "motor.rated_voltage_v", need("line_voltage_v")?)?;
    set(cfg, "motor.rated_frequency_hz", frequency)?;
    set(cfg, "motor.rotor_resistance_ohm", c.rotor)?;
    set(cfg, "motor.magnetizing_inductance_h", lm)?;
    set(cfg, "motor.stator_leakage_inductance_h", leak)?;
    set(cfg, "motor.rotor_leakage_inductance_h", leak)?;
    set_winding(cfg, c.stator, transient, transient / seen)?;
    set(cfg, "motor.rotor_inertia_kgm2", need("rotor_inertia_kgm2")?)?;
    let kt = torque / current;
    set(cfg, "motor.torque_constant_nm_a", kt)?;
    set(cfg, "motor.torque_constant_at_max_current_nm_a", kt)?;
    set(cfg, "motor.rated_current_a", current)?;
    set_if_present(cfg, "motor.stall_current_a", current)?;
    set(cfg, "motor.max_current_a", current * current_overload)?;
    set(cfg, "drive.rated_torque_nm", torque)?;
    set(cfg, "drive.peak_torque_nm", torque * torque_overload.min(need("breakdown_torque_ratio")?))?;
    set(cfg, "drive.rated_speed_rad_s", speed)?;
    set(cfg, "drive.no_load_speed_rad_s", synchronous)?;
    set_if_present(cfg, "drive.max_speed_rad_s", synchronous)?;
    set_bus(cfg, 1.35 * need("line_voltage_v")?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    /// A circuit by hand, its name plate worked out from it, and back: Rs 1.5, Rr 1.2, X 2.4 each, Xm 60 ohm at 230.94 V,
    /// 2 pole pairs, 50 Hz, slip 0.04 (synchronous 157.08 rad/s).
    ///
    /// Rotor branch 30 + j2.4; with j60 in parallel (30 + j2.4) j60 / (30 + j62.4) = (108000 + ... ) worked out below as the
    /// test does it with complex arithmetic of its own; the breakdown torque from the circuit's peak over the slip, found
    /// by trying slips, not from the Thevenin form the code uses.
    #[test]
    fn a_name_plate_leads_back_to_the_circuit_it_was_worked_out_from() {
        type C = (f64, f64);
        let mul = |a: C, b: C| (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0);
        let div = |a: C, b: C| {
            let n = b.0 * b.0 + b.1 * b.1;
            ((a.0 * b.0 + a.1 * b.1) / n, (a.1 * b.0 - a.0 * b.1) / n)
        };
        let (v, ws) = (400.0 / 3f64.sqrt(), 50.0 * PI);
        let (rs, rr, x, xm) = (1.5, 1.2, 2.4, 60.0);
        // (current, power factor, torque) at a slip.
        let at = |s: f64| {
            let branch = (rr / s, x);
            let parallel = div(mul((0.0, xm), branch), (branch.0, branch.1 + xm));
            let i = div((v, 0.0), (rs + parallel.0, x + parallel.1));
            let e = mul(i, parallel);
            let i2 = div(e, branch);
            let size = i.0.hypot(i.1);
            (size, i.0 / size, 3.0 * (i2.0 * i2.0 + i2.1 * i2.1) * rr / s / ws)
        };
        let (current, power_factor, torque) = at(0.04);
        let breakdown = (1..10_000).map(|k| at(k as f64 * 1e-4).2).fold(0.0, f64::max);
        let plate = Plate {
            voltage: v,
            current,
            power_factor,
            slip: 0.04,
            synchronous: ws,
            torque,
            breakdown_torque: breakdown,
            starting_current: at(1.0).0 * 1.0001,
            iron: 0.0,
        };
        let c = circuit(&plate).unwrap();
        for (found, wanted, what) in
            [(c.stator, rs, "Rs"), (c.rotor, rr, "Rr"), (c.leakage, x, "X"), (c.magnetizing, xm, "Xm")]
        {
            assert!((found / wanted - 1.0).abs() < 2e-3, "{what}: {found}, {wanted}");
        }
    }

    /// 1LE1003-0EB4 by hand: 1500 W (1 / 0.853 - 1) = 258.50 W lost, a fifth of it 51.70 W in the iron. Every motor of the
    /// catalogue has a circuit beside its iron loss, whose stator winding loses that much less at most.
    #[test]
    fn a_fifth_of_the_printed_losses_is_the_iron_s() {
        assert!((induction_iron("1LE1003-0EB4").unwrap() - 51.70).abs() < 0.01);
        for article in other_motor_articles("induction") {
            let iron = induction_iron(article).unwrap();
            let (all, beside) = (induction_circuit(article).unwrap(), circuit_beside(article, iron));
            let beside = beside.unwrap_or_else(|| panic!("{article}"));
            assert!(iron > 0.0 && beside.stator > 0.0 && beside.stator <= all.stator * (1.0 + 1e-9), "{article}");
        }
    }

    /// Every induction motor of the catalogue has a circuit with its printed breakdown torque, and with the rotor locked it
    /// draws 0.8 to 1 times the printed current (saturation and the skin effect are left out).
    #[test]
    fn every_induction_motor_of_the_catalogue_has_a_circuit() {
        let articles = other_motor_articles("induction");
        assert_eq!(articles.len(), 49);
        for article in articles {
            let (_, row, _) = find(article).unwrap();
            let get = |column: &str| number(&row, column).unwrap();
            let c = induction_circuit(article).unwrap_or_else(|| panic!("{article} has no circuit"));
            let torque = get("rated_power_w") / get("rated_speed_rad_s");
            let plate = Plate {
                voltage: get("line_voltage_v") / 3f64.sqrt(),
                current: get("rated_current_a"),
                power_factor: 0.0,
                slip: 0.0,
                synchronous: 100.0 * PI / get("pole_pairs"),
                torque,
                breakdown_torque: 0.0,
                starting_current: 0.0,
                iron: 0.0,
            };
            let breakdown = plate.breakdown(&c) / torque / get("breakdown_torque_ratio");
            assert!((breakdown - 1.0).abs() < 1e-6, "{article}: breakdown torque {breakdown} of the printed one");
            let start = plate.starting(&c) / get("rated_current_a") / get("starting_current_ratio");
            assert!((0.79..=1.0 + 1e-9).contains(&start), "{article}: {start} of the printed starting current");
        }
    }
}
