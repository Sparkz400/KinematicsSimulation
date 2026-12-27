//! Where a verdict's numbers come from: the formula of its value and of its limit, with the terms put in and what each
//! of them is (`sim-cli verdicts --explain`, the app, the report, Python).
//!
//! The terms are read from the same `CycleLoad` and config the verdict was judged on, and a test works every formula out
//! again from the text shown, so that what is shown and what is calculated cannot come apart. A value that is no formula
//! but was read off the simulated cycle says so; one whose calculation has no short form has none (`None`).

use crate::analysis::{self, CycleLoad, MotorLoad, Verdict};
use crate::drive::{COPPER, DriveParams};
use crate::report::number;
use sim_core::{Config, ConfigError, Translations};

/// What a term is.
#[derive(Debug, Clone, PartialEq)]
pub enum From {
    /// A value of the config, by its key.
    Config(String),
    /// A figure of the simulated cycle or a constant, by its label's key ("term-...").
    Label(&'static str),
    /// The highest of a signal over the cycle, by its id.
    Signal(String),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Term {
    pub symbol: &'static str,
    pub value: f64,
    pub unit: &'static str,
    pub from: From,
}

/// A formula in its symbols (`+ - * / ^`, brackets, `sqrt`, `cbrt`, `abs`, `min`, `max`) and what they stand for.
#[derive(Debug, Clone, PartialEq)]
pub struct Formula {
    pub text: &'static str,
    pub terms: Vec<Term>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Explained {
    /// `None`: there is no formula for it yet.
    pub value: Option<Formula>,
    /// `None`: the limit is fixed by what the check is.
    pub limit: Option<Formula>,
    /// The section of docs/model-reference.md on it.
    pub section: &'static str,
}

/// Every label a term may have, for the texts' test.
pub const LABELS: [&str; 52] = [
    "term-run",
    "term-ask-torque",
    "term-have-torque",
    "term-torque-squared",
    "term-current-squared",
    "term-cycle-time",
    "term-heating-current",
    "term-rated-loss-current",
    "term-copper",
    "term-iron-rise",
    "term-torque-cubed",
    "term-mean-speed",
    "term-peak-speed",
    "term-heat-speed",
    "term-resistor-energy",
    "term-line-energy",
    "term-supply-energy",
    "term-peak-voltage",
    "term-returned",
    "term-reliability",
    "term-lubrication",
    "term-radial-load",
    "term-output-speed",
    "term-life-torque",
    "term-guide-load",
    "term-guide-speed",
    "term-tooth-torque",
    "term-tooth-rating",
    "term-teeth",
    "term-force-end",
    "term-vessel",
    "term-safety",
    "term-buckling-load",
    "term-yield-load",
    "term-allowed-stress",
    "term-cycles",
    "term-damage-normal",
    "term-damage-shear",
    "term-bolt-tension",
    "term-bolt-torsion",
    "term-proof-stress",
    "term-load-factor",
    "term-bolt-load",
    "term-least-preload",
    "term-bolt-shear",
    "term-friction-faces",
    "term-joint-friction",
    "term-bolt-range",
    "term-stress-area",
    "term-endurance",
    "term-asked-factor",
    "term-critical-factor",
];

fn label(symbol: &'static str, value: f64, unit: &'static str, key: &'static str) -> Term {
    Term { symbol, value, unit, from: From::Label(key) }
}

fn formula(text: &'static str, terms: Vec<Term>) -> Option<Formula> {
    Some(Formula { text, terms })
}

/// `v`, a verdict of `analysis::verdicts` on `cfg` and `load`, explained.
pub fn explain(cfg: &Config, load: &CycleLoad, v: &Verdict) -> Result<Explained, ConfigError> {
    let shared = &crate::catalog::parts_applied(cfg)?;
    let motor = v.motor.and_then(|k| load.motors.get(k));
    let own = match motor {
        Some(m) => crate::catalog::motor_config(shared, &m.id)?,
        None => shared.clone(),
    };
    let own_check = load.checks.iter().find(|(c, _)| c.check == v.check && c.motor == v.motor);
    let value = match (own_check, motor) {
        (Some((check, reached)), _) if check.life => formula(
            "a1 * L",
            vec![
                label("a1", analysis::reliability_factor(shared).unwrap_or(1.0), "1", "term-reliability"),
                Term { symbol: "L", value: *reached, unit: "h", from: From::Signal(check.signal.clone()) },
            ],
        ),
        (Some((check, reached)), _) => formula(
            "X",
            vec![Term { symbol: "X", value: *reached, unit: "", from: From::Signal(check.signal.clone()) }],
        ),
        (None, Some(m)) => of_motor(&own, shared, load, m, v)?,
        (None, None) => of_cycle(shared, load, v)?,
    };
    Ok(Explained {
        value,
        limit: of_limit(&own, load, v, own_check.map(|(c, _)| &c.limit_keys[..]))?,
        section: section(v.check),
    })
}

/// Every verdict of `load` explained, one block of lines each: the check's label with its motor, then `Explained::lines`
/// and the section to read on in.
pub fn blocks(
    machine: &dyn sim_core::Machine,
    cfg: &Config,
    load: &CycleLoad,
    verdicts: &[Verdict],
    tr: &Translations,
) -> Result<Vec<Vec<String>>, ConfigError> {
    let block = |v: &Verdict| {
        let e = explain(cfg, load, v)?;
        let linear = v.motor.is_some_and(|k| machine.motor_linear(k));
        let motor = v.motor.map_or(String::new(), |k| format!(", {}", tr.tr(machine.motors()[k].key)));
        let head = format!("{}{motor}", tr.tr(&crate::report::check_key(v.check, linear)));
        let link = format!("docs/model-reference.md#{}", e.section);
        Ok([head].into_iter().chain(e.lines(v, &crate::marks::unit(machine, v), tr)).chain([link]).collect())
    };
    verdicts.iter().map(block).collect()
}

/// A config value as a term, where the config has it.
fn key(cfg: &Config, symbol: &'static str, unit: &'static str, path: &str) -> Option<Term> {
    Some(Term { symbol, value: cfg.f64(path).ok()?, unit, from: From::Config(path.into()) })
}

/// The value as the cycle gave it.
fn read_off(v: &Verdict) -> Option<Formula> {
    formula("X", vec![label("X", v.value, "", "term-run")])
}

fn of_motor(
    own: &Config,
    shared: &Config,
    load: &CycleLoad,
    m: &MotorLoad,
    v: &Verdict,
) -> Result<Option<Formula>, ConfigError> {
    let k = |symbol, unit, path: &str| key(own, symbol, unit, path);
    let time = label("T", load.duration, "s", "term-cycle-time");
    let a1 = || label("a1", analysis::reliability_factor(own).unwrap_or(1.0), "1", "term-reliability");
    let ratio = own.f64("gearbox.ratio").unwrap_or(1.0);
    let rpm = m.mean_speed * 30.0 / std::f64::consts::PI / ratio;
    let turns = label("n", rpm, "1/min", "term-output-speed");
    Ok(match v.check {
        "motor-peak" => formula(
            "M / Mmax",
            vec![
                label("M", m.hardest[0], "N m", "term-ask-torque"),
                label("Mmax", m.hardest[1], "N m", "term-have-torque"),
            ],
        ),
        "stepper-torque-reserve" => formula(
            "1 - M / Mmax",
            vec![
                label("M", m.hardest[0], "N m", "term-ask-torque"),
                label("Mmax", m.hardest[1], "N m", "term-have-torque"),
            ],
        ),
        "motor-thermal" if v.value.is_finite() => {
            let p = DriveParams::from_config(own, 1.0, 1.0)?;
            let iron = p.iron_heating(m.iron_loss) * p.thermal_nodes.map_or(1.0, |n| 1.0 - n.winding_share);
            let stall = own.bool("effects.iron_loss").unwrap_or(false);
            let named = if stall { "motor.stall_current_a" } else { "motor.rated_current_a" };
            // An induction motor's is worked out from its rated copper loss.
            let rated = match own.f64(named) {
                Ok(i) if (i - p.stall_current).abs() <= 1e-9 * i => k("I0", "A", named),
                _ => None,
            };
            let mut terms = vec![
                label("a", COPPER, "1/K", "term-copper"),
                label("I", m.thermal_current, "A", "term-heating-current"),
                rated.unwrap_or(label("I0", p.stall_current, "A", "term-rated-loss-current")),
            ];
            terms.extend(k("R", "K", "motor.rated_temperature_rise_k"));
            if iron == 0.0 {
                formula("R / (1 + a * R) * (I / I0)^2 / (1 - a * R / (1 + a * R) * (I / I0)^2)", terms)
            } else {
                terms.push(label("F", iron, "K", "term-iron-rise"));
                formula("(R / (1 + a * R) * (I / I0)^2 + F) / (1 - a * R / (1 + a * R) * (I / I0)^2)", terms)
            }
        }
        "motor-s1" => formula(
            "sqrt(A / T)",
            vec![label("A", m.rms_torque.powi(2) * load.duration, "N^2 m^2 s", "term-torque-squared"), time],
        ),
        "drive-current" => formula(
            "sqrt(A / T)",
            vec![label("A", m.rms_current.powi(2) * load.duration, "A^2 s", "term-current-squared"), time],
        ),
        "gearbox-input-speed" => {
            formula("30 / 3.141592653589793 * w", vec![label("w", m.peak_speed, "rad/s", "term-peak-speed")])
        }
        "gearbox-thermal-speed" => {
            formula("30 / 3.141592653589793 * w", vec![label("w", m.heat_speed, "rad/s", "term-heat-speed")])
        }
        "gearbox-continuous" if m.mean_speed > 0.0 => formula(
            "cbrt(B / w)",
            vec![
                label("B", v.value.powi(3) * m.mean_speed, "N^3 m^3 rad/s", "term-torque-cubed"),
                label("w", m.mean_speed, "rad/s", "term-mean-speed"),
            ],
        ),
        "gearbox-life" => {
            let reference = "ratings.gearbox_life_reference_torque_nm";
            let rated = if own.f64(reference).is_ok() { reference } else { "ratings.gearbox_rated_torque_nm" };
            let mut terms =
                vec![a1(), turns, label("M", m.gearbox_life_torque.unwrap_or(0.0), "N m", "term-life-torque")];
            terms.extend(
                [k("n0", "1/min", "ratings.gearbox_reference_speed_rpm"), k("M0", "N m", rated)].into_iter().flatten(),
            );
            formula("a1 * 20000 * n0 / n * (M0 / M)^(10 / 3)", terms)
        }
        "gearbox-gearing-life" => None,
        "pulley-bearing-life" | "motor-bearing-life" => {
            let p = m.radial_load_equivalent.unwrap_or(0.0);
            let mut terms = vec![a1(), turns, label("P", p, "N", "term-radial-load")];
            if v.check == "motor-bearing-life" {
                terms.extend(k("C", "N", "ratings.motor_bearing_load_rating_n"));
                formula("a1 * (C / P)^3 * 1000000 / (60 * n)", terms)
            } else {
                terms.extend(k("C", "N", "ratings.pulley_bearing_load_rating_n"));
                let lubricated = analysis::pulley_bearing_a_iso(own, p, rpm).unwrap_or(1.0);
                terms.push(label("aISO", lubricated, "1", "term-lubrication"));
                formula("a1 * aISO * (C / P)^3 * 1000000 / (60 * n)", terms)
            }
        }
        "belt-tooth-load" => analysis::belt_tooth_worst(shared, m)?.and_then(|[torque, rating, teeth]| {
            let mut terms = vec![
                label("M", torque, "N m", "term-tooth-torque"),
                label("q", rating, "N/cm", "term-tooth-rating"),
                label("z", teeth, "1", "term-teeth"),
            ];
            terms.extend(
                [
                    k("r", "m", "geometry.pulley_radius_m"),
                    k("k", "1", "ratings.belt_service_factor"),
                    k("b", "mm", "ratings.belt_width_mm"),
                ]
                .into_iter()
                .flatten(),
            );
            formula("M / r * k / (q * b / 10 * min(z, 12))", terms)
        }),
        "dc-link-energy" if own.bool("effects.dc_link").unwrap_or(false) => {
            let mut terms = vec![label("U", m.peak_dc_link_voltage, "V", "term-peak-voltage")];
            terms.extend(k("C", "uF", "ratings.dc_link_capacitance_uf"));
            terms.extend(k("U0", "V", "drive.bus_voltage_v"));
            formula("0.5 * C * 0.000001 * (U^2 - U0^2)", terms)
        }
        "dc-link-energy" => formula("E", vec![label("E", v.value, "J", "term-returned")]),
        "braking-resistor-continuous" => {
            formula("E / T", vec![label("E", v.value * load.duration, "J", "term-resistor-energy"), time])
        }
        "line-module-continuous" => {
            formula("E / T", vec![label("E", m.line_module_energy, "J", "term-line-energy"), time])
        }
        _ => read_off(v),
    })
}

fn of_cycle(cfg: &Config, load: &CycleLoad, v: &Verdict) -> Result<Option<Formula>, ConfigError> {
    let time = label("T", load.duration, "s", "term-cycle-time");
    let presses = || load.pressed.iter().filter_map(|p| Some((p, p.force?)));
    let asked = |force| label("F0", force, "N", "term-run");
    Ok(match v.check {
        "supply-power" => {
            formula("E / T", vec![label("E", analysis::supply_energy(cfg, load), "J", "term-supply-energy"), time])
        }
        "braking-resistor-continuous" => {
            formula("E / T", vec![label("E", v.value * load.duration, "J", "term-resistor-energy"), time])
        }
        "guide-life" => analysis::shortest_lived_guide(cfg, load).and_then(|g| {
            let mut terms = vec![
                label("a1", analysis::reliability_factor(cfg)?, "1", "term-reliability"),
                label("F", g.equivalent, "N", "term-guide-load"),
                label("v", g.speed?, "m/s", "term-guide-speed"),
            ];
            terms.extend(key(cfg, "C", "N", "ratings.guide_dynamic_load_rating_n"));
            let rollers = analysis::guide_life_law(cfg).0 > 3.0;
            let [balls, rolls] =
                ["a1 * (C / F)^3 * 50 * 1000 / (v * 3600)", "a1 * (C / F)^(10 / 3) * 100 * 1000 / (v * 3600)"];
            formula(if rollers { rolls } else { balls }, terms)
        }),
        "press-force" => {
            presses().max_by(|(a, f), (b, g)| (a.end - f).abs().total_cmp(&(b.end - g).abs())).and_then(|(p, force)| {
                formula("abs(F - F0)", vec![label("F", p.end, "N", "term-force-end"), asked(force)])
            })
        }
        "press-overshoot" => {
            presses().max_by(|(a, f), (b, g)| (a.peak / f).total_cmp(&(b.peak / g))).and_then(|(p, force)| {
                formula("max(F / F0 - 1, 0)", vec![label("F", p.peak, "N", "term-run"), asked(force)])
            })
        }
        check => match crate::strength::worst(&load.strength).find(|j| j.check == check) {
            Some(part) => Some(part.formula.clone()),
            None => read_off(v),
        },
    })
}

/// The limit: its formula where it is worked out, or the one config value it is.
fn of_limit(
    own: &Config,
    load: &CycleLoad,
    v: &Verdict,
    own_keys: Option<&[String]>,
) -> Result<Option<Formula>, ConfigError> {
    let k = |symbol, unit, path: &str| key(own, symbol, unit, path);
    let all =
        |text, terms: Vec<Option<Term>>| terms.into_iter().collect::<Option<Vec<_>>>().and_then(|t| formula(text, t));
    if let Some(keys) = own_keys {
        return Ok(match keys {
            [one] => all("X", vec![k("X", "", one)]).filter(|f| f.terms[0].value == v.limit),
            _ => None,
        });
    }
    Ok(match v.check {
        "dc-link-energy" => all(
            "0.5 * C * 0.000001 * (Uc^2 - U0^2)",
            vec![
                k("C", "uF", "ratings.dc_link_capacitance_uf"),
                k("Uc", "V", "ratings.braking_threshold_v"),
                k("U0", "V", "drive.bus_voltage_v"),
            ],
        ),
        "gripper-hold" => all(
            "A * p / S",
            vec![
                k("A", "m^2", "gripper.cup_area_m2"),
                k("p", "Pa", "gripper.holding_pressure_pa"),
                k("S", "1", "ratings.gripper_safety_factor"),
            ],
        ),
        "product-tip" | "product-slip" => all("1 / S", vec![k("S", "1", "ratings.product_safety_factor")]),
        "liquid-spill" => crate::liquid::Liquid::from_config(own)?.and_then(|l| {
            let width = label("b", l.width(), "m", "term-vessel");
            all("min(f, 0.1 * b)", vec![k("f", "m", "payload.liquid.freeboard_m"), Some(width)])
        }),
        "motor-s1" => {
            let speed = load.motors.get(v.motor.unwrap_or(0)).map_or(0.0, |m| m.mean_speed);
            formula(
                "X",
                vec![label("X", analysis::s1_torque(own, speed)?.unwrap_or(v.limit), "N m", "term-have-torque")],
            )
        }
        check => {
            let keys = crate::marks::LIMIT_KEYS.iter().find(|(c, _)| *c == check).map_or(&[][..], |(_, keys)| keys);
            // A life's limit is the life asked for; its keys name what the life rests on.
            let keys = if check.ends_with("-life") { &["ratings.required_life_h"][..] } else { keys };
            // Of a list the one the limit is: the others lie behind the value.
            keys.iter().find_map(|path| all("X", vec![k("X", "", path)]).filter(|f| f.terms[0].value == v.limit))
        }
    })
}

/// The section of docs/model-reference.md, as its link names it.
fn section(check: &str) -> &'static str {
    match check {
        "motor-peak" | "motor-speed" => "torque-speed-curve",
        "motor-thermal" => "winding-heating",
        "motor-s1" => "torque-speed-curve",
        "drive-current" | "drive-peak-current" => "drive-current-limit",
        "drive-overload" => "drive-overload",
        "stepper-synchronism" => "stepper-motor",
        "stepper-torque-reserve" => "closed-loop-stepper",
        "cylinder-following" | "cylinder-accuracy" | "cylinder-valve" | "cylinder-stability" => "servo-pneumatics",
        "cylinder-pressure" | "cylinder-speed" | "cylinder-supply" | "cylinder-suction" | "cylinder-buckling" => {
            "hydraulic-cylinder"
        }
        "dc-link-energy" | "dc-link-overvoltage" | "braking-resistor-continuous" | "braking-resistor-peak" => {
            "dc-link-and-braking-chopper"
        }
        "belt-tooth-jump" => "belt-tooth-jump",
        "belt-span-resonance" => "sideways-vibration-of-the-belt-spans",
        "gearbox-thermal" | "guide-thermal" => "thermal-model-and-view",
        "thermal-warm-start" | "thermal-cycle-repeat" => "thermal-warm-start",
        "collision" | "self-collision" | "fits-space" => "obstacles-and-crash",
        "press-force" | "press-overshoot" | "press-travel" | "press-margin" => "pressing-and-fixed-stops",
        "liquid-spill" => "liquids",
        "tool-coupling-force" | "tool-coupling-moment" => "a-tool-changer",
        "part-slip" | "part-placed" => "the-gripper-as-a-moving-body",
        "product-tip" | "product-slip" | "gripper-hold" => "a-product-that-tips-or-slips",
        "balancer-stroke" | "balancer-rope" | "brake-holds-alone" => "weight-balancers",
        "brake-reserve" => "holding-brake-reserve",
        "attachment-wear" | "attachment-damage" => "shaft-attachments",
        "beam-deflection" | "beam-stress" | "stand-first-mode" | "stand-stress" => "stands-and-beams-of-profiles",
        check if crate::strength::CHECKS.contains(&check) => "strength",
        "pick-tracking" | "parts-missed" => "picking-from-a-conveyor",
        _ => "verdicts",
    }
}

impl Formula {
    /// The text with every symbol replaced by what `with` gives for its term.
    fn put(&self, with: impl Fn(&Term) -> String) -> String {
        let (mut out, mut word) = (String::new(), String::new());
        for c in self.text.chars().chain([' ']) {
            if c.is_alphanumeric() {
                word.push(c);
                continue;
            }
            match self.terms.iter().find(|t| t.symbol == word) {
                Some(term) => out.push_str(&with(term)),
                None => out.push_str(&word),
            }
            word.clear();
            out.push(c);
        }
        out.pop();
        out
    }

    /// With every digit of the numbers, to work it out again.
    pub fn exact(&self) -> String {
        self.put(|t| format!("({:?})", t.value))
    }

    /// With the numbers as they are shown.
    pub fn with_numbers(&self) -> String {
        self.put(|t| if t.value < 0.0 { format!("({})", number(t.value)) } else { number(t.value) })
    }

    /// "sqrt(A / T) = sqrt(0.08870 / 2.202) = 0.2007 N m", or the number alone where it is a single term; then a line
    /// per term.
    fn lines(&self, value: f64, unit: &str, tr: &Translations) -> Vec<String> {
        let value = format!("{} {unit}", number(value));
        let what = |t: &Term| match &t.from {
            From::Config(path) => path.clone(),
            From::Label(key) => tr.tr(key).to_string(),
            From::Signal(id) => tr.tr_arg("term-signal", id),
        };
        if let [one] = &self.terms[..]
            && one.symbol == self.text
        {
            return vec![format!("{} ({})", value.trim_end(), what(one))];
        }
        let head = format!("{} = {} = {}", self.text, self.with_numbers(), value.trim_end());
        let term = |t: &Term| {
            let unit = if t.unit == "1" { "" } else { t.unit };
            format!("  {} = {} ({})", t.symbol, format!("{} {unit}", number(t.value)).trim_end(), what(t))
        };
        [head].into_iter().chain(self.terms.iter().map(term)).collect()
    }
}

impl Explained {
    /// The explanation in sentences: the value, its terms, the limit, its terms. `unit` as `marks::unit` gives it.
    pub fn lines(&self, v: &Verdict, unit: &str, tr: &Translations) -> Vec<String> {
        let unit = if unit == "1" { "" } else { unit };
        let of = |key: &str, formula: &Option<Formula>, value: f64, none: &str| {
            let mut lines = match formula {
                Some(f) => f.lines(value, unit, tr),
                None => vec![format!("{} ({})", format!("{} {unit}", number(value)).trim_end(), tr.tr(none))],
            };
            lines[0] = format!("{}: {}", tr.tr(key), lines[0]);
            lines
        };
        let mut lines = of("term-the-value", &self.value, v.value, "term-no-formula");
        let none = match v.check.ends_with("-life") {
            true => "term-required",
            false => "term-no-formula-limit",
        };
        lines.extend(of("term-the-limit", &self.limit, v.limit, none));
        lines
    }
}
