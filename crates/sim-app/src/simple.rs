//! The simple mode without the window: what a machine offers it (`Offer`, from `MachineEntry::simple`), the sliders'
//! values read from a config and written to one (`Offer::dials`, `Offer::set`), what of a config the sliders do not show
//! (`Offer::hidden`), the checks' result in plain words (`Light`, `sentences`), the big figures, and the search for a
//! setting that passes (`make_it_work`). The model runs them (`model/simple.rs`), the window draws them
//! (`ui/simple.rs`). No machine is named here: a machine supplies its sliders, its faults and its card.

use crate::model::Message;
use sim_components::Sim;
use sim_components::analysis::{
    CycleLoad, OptimiseOptions, Verdict, analyse_cycle_with, any_not_finite, on_all_cores_until, optimise_cycle_with,
    supply_energy, utilisation, verdicts,
};
use sim_components::catalog::{self, Parts};
use sim_components::control::CyclePlan;
use sim_core::{Config, ConfigError, MachineEntry, Translations};
use toml::Value;

/// The groups of the machine cards, in the order shown; a card's group is `use` of its machine's offer. The texts are
/// `simple-use-<group>`.
pub const GROUPS: [&str; 5] = ["move", "pick", "heavy", "turn", "process"];

/// The kinds of slider, with the texts `simple-slider-<kind>` and `simple-slider-<kind>-hint`.
pub const KINDS: [&str; 9] = ["weight", "distance", "height", "turn", "length", "force", "tension", "time", "pause"];

/// The classes of advice (`remedy`, fitted to the sliders there are): the texts `simple-advice-<class>`.
pub const ADVICE: [&str; 14] = [
    "gentler-slower",
    "lighter-pause",
    "lighter-slower",
    "slower",
    "lighter",
    "pause",
    "shorter",
    "gentler",
    "looser",
    "sliders",
    "repair",
    "unbreak",
    "details",
    "open-details",
];

/// A slider's unit and how much of the config's unit (m, rad, kg, N, s) one of it is.
const UNITS: [(&str, f64); 8] = [
    ("m", 1.0),
    ("mm", 1e-3),
    ("kg", 1.0),
    ("g", 1e-3),
    ("s", 1.0),
    ("°", std::f64::consts::PI / 180.0),
    ("N", 1.0),
    ("kN", 1e3),
];

/// The pace a machine file, which offers no sliders of its own, can be slowed down to and sped up to.
const PACE: (f64, f64) = (0.25, 1.5);

/// What a slider sets.
#[derive(Debug, Clone, PartialEq)]
enum Sets {
    /// A config value (`key`), `per_unit` of it per unit of the slider's quantity; a list is scaled to its largest entry.
    /// The values of `with` are scaled along.
    Value { key: String, per_unit: f64, with: Vec<String> },
    /// How far the cycle goes along an axis: its targets and the start are stretched about their middle.
    Span { axis: String },
    /// The time of a cycle: every axis limit is scaled to the pace that gives it (`CyclePlan::pace_for`), from
    /// `slowest` to `fastest` times the pace of the machine's shipped config.
    Time { slowest: f64, fastest: f64 },
    /// How long the cycle stands at its stops, where it stands at all.
    Pause,
}

/// A slider as the machine supplies it.
#[derive(Debug, Clone, PartialEq)]
pub struct Slider {
    pub kind: String,
    pub unit: String,
    min: f64,
    max: f64,
    sets: Sets,
}

impl Slider {
    /// How much of the config's unit one of the slider's is.
    fn size(&self) -> f64 {
        UNITS.iter().find(|(name, _)| *name == self.unit).map_or(1.0, |(_, size)| *size)
    }
}

/// A slider as the window shows it for a config: its place in `Offer::sliders`, its value and its range.
#[derive(Debug, Clone, PartialEq)]
pub struct Dial {
    pub slider: usize,
    pub kind: String,
    pub unit: String,
    pub value: f64,
    pub min: f64,
    pub max: f64,
}

/// What a machine offers the simple mode (`MachineEntry::simple`).
#[derive(Debug, Clone, PartialEq)]
pub struct Offer {
    /// The card's group, one of `GROUPS`; "" for a machine file, which has no card.
    pub group: String,
    /// The parts one cycle handles; 0 where it handles none and only cycles are counted.
    pub parts: f64,
    /// The faults of "Break something": part and kind, as `[[fault]]` names them.
    pub faults: Vec<(String, String)>,
    pub sliders: Vec<Slider>,
    /// Config values the simple mode starts with in place of the shipped ones, by their dotted keys: where the shipped
    /// cycle fails a check, so that the first press on Start shows a machine that does its task.
    pub start: toml::Table,
}

pub fn number(v: &Value) -> Option<f64> {
    v.as_float().or_else(|| v.as_integer().map(|i| i as f64))
}

fn invalid(path: &str) -> ConfigError {
    ConfigError::Invalid(path.into())
}

/// Every number in `v`, scaled by `factor`.
fn scaled(v: &Value, factor: f64) -> Value {
    match v {
        Value::Array(list) => Value::Array(list.iter().map(|v| scaled(v, factor)).collect()),
        other => number(other).map_or_else(|| other.clone(), |x| Value::Float(x * factor)),
    }
}

/// The largest size of the numbers in `v`.
fn largest(v: &Value) -> f64 {
    match v {
        Value::Array(list) => list.iter().map(largest).fold(0.0, f64::max),
        other => number(other).map_or(0.0, f64::abs),
    }
}

impl Offer {
    /// The offer of `entry`; a machine that supplies none (a machine file) has the time of a cycle and its pauses.
    pub fn of(entry: &MachineEntry) -> Self {
        if entry.simple.is_empty() {
            let slider = |kind: &str, sets| Slider { kind: kind.into(), unit: "s".into(), min: 0.05, max: 2.0, sets };
            let time = slider("time", Sets::Time { slowest: PACE.0, fastest: PACE.1 });
            let sliders = vec![time, slider("pause", Sets::Pause)];
            return Self { group: String::new(), parts: 0.0, faults: Vec::new(), sliders, start: toml::Table::new() };
        }
        Self::parse(entry.simple).expect("the simple mode's data of a registered machine must read")
    }

    /// An offer from its text; the error names what is wrong with it.
    pub fn parse(text: &str) -> Result<Self, String> {
        let table: toml::Table = text.parse().map_err(|e: toml::de::Error| e.message().to_string())?;
        let known = ["use", "parts_per_cycle", "faults", "slider", "start"];
        if let Some(key) = table.keys().find(|k| !known.contains(&k.as_str())) {
            return Err(format!("{key}: not a key of simple.toml"));
        }
        let group = table.get("use").and_then(Value::as_str).unwrap_or_default();
        if !GROUPS.contains(&group) {
            return Err(format!("use = {group:?}: one of {GROUPS:?}"));
        }
        let texts = |v: Option<&Value>| -> Vec<String> {
            v.and_then(Value::as_array).into_iter().flatten().filter_map(Value::as_str).map(String::from).collect()
        };
        let fault = |f: &String| {
            let split = f.split_once('/').map(|(part, kind)| (part.to_string(), kind.to_string()));
            split.ok_or_else(|| format!("faults: {f:?} is not part/kind"))
        };
        let slider = |v: &Value| -> Result<Slider, String> {
            let text = |key: &str| v.get(key).and_then(Value::as_str).map(String::from);
            let at = |key: &str| v.get(key).and_then(number);
            let kind = text("kind").filter(|k| KINDS.contains(&k.as_str())).ok_or("slider: kind")?;
            let unit = text("unit").filter(|u| UNITS.iter().any(|(known, _)| known == u)).ok_or("slider: unit")?;
            let sets = match kind.as_str() {
                "time" => Sets::Time {
                    slowest: at("slowest").ok_or("time: slowest")?,
                    fastest: at("fastest").ok_or("time: fastest")?,
                },
                "pause" => Sets::Pause,
                _ => match (text("key"), text("axis")) {
                    (Some(key), None) => {
                        Sets::Value { key, per_unit: at("per_unit").unwrap_or(1.0), with: texts(v.get("with")) }
                    }
                    (None, Some(axis)) => Sets::Span { axis },
                    _ => return Err(format!("{kind}: a key or an axis")),
                },
            };
            let (min, max) = match sets {
                Sets::Time { slowest, fastest } => (slowest, fastest),
                _ => (at("min").ok_or("slider: min")?, at("max").ok_or("slider: max")?),
            };
            if !(min > 0.0 && max > min) {
                return Err(format!("{kind}: a range above 0"));
            }
            Ok(Slider { kind, unit, min, max, sets })
        };
        let sliders = table.get("slider").and_then(Value::as_array).into_iter().flatten().map(slider);
        Ok(Self {
            group: group.into(),
            parts: table.get("parts_per_cycle").and_then(number).unwrap_or(0.0),
            faults: texts(table.get("faults")).iter().map(fault).collect::<Result<_, _>>()?,
            sliders: sliders.collect::<Result<_, _>>()?,
            start: table.get("start").and_then(Value::as_table).cloned().unwrap_or_default(),
        })
    }

    /// The config the simple mode starts `entry` with: its own with the values of `start`.
    pub fn start(&self, entry: &MachineEntry) -> Result<Config, ConfigError> {
        let mut cfg = entry.config();
        self.start.iter().try_for_each(|(path, value)| cfg.set(path, value.clone()))?;
        Ok(cfg)
    }

    /// The slowest pace the slider for the time allows, against the pace of `cfg`; 1 where there is no such slider.
    fn slowest(&self, entry: &MachineEntry, cfg: &Config) -> f64 {
        let slowest = self.sliders.iter().find_map(|s| match s.sets {
            Sets::Time { slowest, .. } => Some(slowest),
            _ => None,
        });
        slowest.zip(pace(entry, cfg)).map_or(1.0, |(slowest, now)| (slowest / now).min(1.0))
    }

    /// The sliders `cfg` can be shown on, with their values there. One it has no place for (a cycle with a path of its
    /// own, a value the file has not) is left out.
    pub fn dials(&self, entry: &MachineEntry, cfg: &Config) -> Vec<Dial> {
        let machine = catalog::resolve(entry, cfg).and_then(|cfg| Ok(((entry.build)(&cfg)?, cfg)));
        let Ok((machine, resolved)) = machine else { return Vec::new() };
        let plan = CyclePlan::of(&resolved, machine.as_ref()).ok().flatten();
        let dial = |(slider, s): (usize, &Slider)| {
            let (value, min, max) = match &s.sets {
                Sets::Value { key, per_unit, .. } => (largest(cfg.get(key).ok()?) / per_unit / s.size(), s.min, s.max),
                Sets::Span { axis } => {
                    plan.as_ref()?;
                    let k = machine.axes().iter().position(|a| a.id == axis)?;
                    let (low, high) = span(cfg, k)?;
                    let travel = machine.axes()[k].max - machine.axes()[k].min;
                    ((high - low) / s.size(), s.min, s.max.min(travel / s.size()))
                }
                Sets::Time { slowest, fastest } => {
                    let (plan, now) = (plan.as_ref()?, pace(entry, cfg)?);
                    (plan.time(1.0), plan.time(fastest / now), plan.time(slowest / now))
                }
                Sets::Pause => (dwell(cfg).filter(|d| *d > 0.0)?, s.min, s.max),
            };
            // The value stands on the slider also where a file or the expert mode set it beyond.
            let (min, max) = (min.min(value), max.max(value));
            Some(Dial { slider, kind: s.kind.clone(), unit: s.unit.clone(), value, min, max })
        };
        self.sliders.iter().enumerate().filter_map(dial).collect()
    }

    /// `cfg` with slider `i` at `value` (in the slider's unit).
    pub fn set(&self, entry: &MachineEntry, cfg: &Config, i: usize, value: f64) -> Result<Config, ConfigError> {
        let value = value * self.sliders[i].size();
        let mut out = cfg.clone();
        match &self.sliders[i].sets {
            Sets::Value { key, per_unit, with } => {
                let (now, wanted) = (cfg.get(key)?.clone(), value * per_unit);
                let factor = wanted / largest(&now);
                match (&now, factor.is_finite()) {
                    (Value::Array(_), false) => return Err(invalid(key)),
                    (Value::Array(_), true) => out.set(key, scaled(&now, factor))?,
                    _ => out.set(key, Value::Float(wanted))?,
                }
                for path in with.iter().filter(|_| factor.is_finite()) {
                    out.set(path, scaled(cfg.get(path)?, factor))?;
                }
            }
            Sets::Span { axis } => {
                let machine = (entry.build)(&catalog::resolve(entry, cfg)?)?;
                let k = machine.axes().iter().position(|a| a.id == axis).ok_or_else(|| invalid("axis"))?;
                stretch(&mut out, k, value, (machine.axes()[k].min, machine.axes()[k].max))?;
            }
            Sets::Time { slowest, fastest } => {
                let resolved = catalog::resolve(entry, cfg)?;
                let machine = (entry.build)(&resolved)?;
                let plan = CyclePlan::of(&resolved, machine.as_ref())?.ok_or_else(|| invalid("cycle.segment"))?;
                let now = pace(entry, cfg).ok_or_else(|| invalid("axis"))?;
                set_pace(&mut out, plan.pace_for(value, slowest / now, fastest / now))?;
            }
            Sets::Pause => {
                let factor = value / dwell(cfg).filter(|d| *d > 0.0).ok_or_else(|| invalid("cycle.segment"))?;
                each_segment(&mut out, |s| {
                    if let Some(d) = s.get("dwell_s").and_then(number) {
                        s.insert("dwell_s".into(), Value::Float(d * factor));
                    }
                })?;
            }
        }
        Ok(out)
    }

    /// The config keys in which `cfg` differs from what the sliders and the faults offered can say: the config the
    /// simple mode starts with and every slider where `cfg` has it. Empty: the simple mode shows all there is.
    pub fn hidden(&self, entry: &MachineEntry, cfg: &Config) -> Vec<String> {
        let mut said = self.start(entry).unwrap_or_else(|_| entry.config());
        for d in self.dials(entry, cfg) {
            if d.kind == "time" {
                // The pace itself: found again from the time, one limit changed on its own would look like all three.
                let _ = pace(entry, cfg).map(|pace| set_pace(&mut said, pace));
            } else if let Ok(next) = self.set(entry, &said, d.slider, d.value) {
                said = next;
            }
        }
        let table = |c: &Config| c.to_text().ok().and_then(|t| t.parse::<toml::Table>().ok()).unwrap_or_default();
        let (said, mut shown) = (table(&said), table(cfg));
        if let Some(faults) = shown.get_mut("fault").and_then(Value::as_array_mut) {
            let whole = |f: &Value| {
                f.get("severity").and_then(number) == Some(1.0) && f.as_table().is_some_and(|t| t.len() == 3)
            };
            faults.retain(|f| !(whole(f) && self.faults.iter().any(|offered| is_fault(f, offered))));
        }
        let mut out = Vec::new();
        differences("", &Value::Table(said), &Value::Table(shown), &mut out);
        out
    }

    /// Which of the faults offered `cfg` has.
    pub fn broken(&self, cfg: &Config) -> Vec<bool> {
        let set = cfg.array("fault").cloned().unwrap_or_default();
        self.faults.iter().map(|offered| set.iter().any(|f| is_fault(f, offered))).collect()
    }
}

fn is_fault(entry: &Value, (part, kind): &(String, String)) -> bool {
    let text = |key: &str| entry.get(key).and_then(Value::as_str);
    text("part") == Some(part) && text("kind") == Some(kind)
}

/// Whether a machine with this fault does its task no more, whatever its checks say of the motion: they judge how it
/// moves, not whether it still holds its part.
pub fn undone((_, kind): &(String, String)) -> bool {
    ["cut", "shear", "drop", "parted", "break"].contains(&kind.as_str())
}

/// The text key of a fault: `simple-fault-<part without its number>-<kind>`; with "-hint" what it does.
pub fn fault_key((part, kind): &(String, String)) -> String {
    format!("simple-fault-{}-{}", part.split('.').next().unwrap_or(part), kind.replace('_', "-"))
}

/// The text key of what a fault does, a sentence: `simple-effect-<part without its number>-<kind>`.
fn effect_key(fault: &(String, String)) -> String {
    fault_key(fault).replacen("simple-fault-", "simple-effect-", 1)
}

/// The dotted keys at which `a` and `b` differ, a list as one key. Numbers a slider moved there and back are the same
/// to a millionth.
fn differences(path: &str, a: &Value, b: &Value, out: &mut Vec<String>) {
    fn same(a: &Value, b: &Value) -> bool {
        match (a, b) {
            (Value::Table(a), Value::Table(b)) => {
                a.len() == b.len() && a.iter().all(|(k, v)| b.get(k).is_some_and(|w| same(v, w)))
            }
            (Value::Array(a), Value::Array(b)) => a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a, b)),
            _ => match (number(a), number(b)) {
                (Some(a), Some(b)) => (a - b).abs() <= 1e-6 * a.abs().max(b.abs()).max(1e-3),
                _ => a == b,
            },
        }
    }
    let empty = |v: &Value| v.as_array().is_some_and(Vec::is_empty);
    match (a, b) {
        (Value::Table(a), Value::Table(b)) => {
            for key in a.keys().chain(b.keys().filter(|k| !a.contains_key(*k))) {
                let at = if path.is_empty() { key.clone() } else { format!("{path}.{key}") };
                match (a.get(key), b.get(key)) {
                    (Some(a), Some(b)) => differences(&at, a, b, out),
                    // No list and an empty one say the same.
                    (one, other) if one.or(other).is_some_and(empty) => {}
                    _ => out.push(at),
                }
            }
        }
        _ if !same(a, b) => out.push(path.into()),
        _ => {}
    }
}

/// Changes every `[[cycle.segment]]`.
fn each_segment(cfg: &mut Config, change: impl FnMut(&mut toml::Table)) -> Result<(), ConfigError> {
    let mut list = cfg.array("cycle.segment")?.clone();
    list.iter_mut().filter_map(Value::as_table_mut).for_each(change);
    cfg.set("cycle.segment", Value::Array(list))
}

/// The longest dwell of the cycle, s.
fn dwell(cfg: &Config) -> Option<f64> {
    let list = cfg.array("cycle.segment").ok()?;
    list.iter().filter_map(|s| s.get("dwell_s").and_then(number)).reduce(f64::max)
}

/// The least and the greatest target of the cycle on axis `k`; `None` where it does not move there.
fn span(cfg: &Config, k: usize) -> Option<(f64, f64)> {
    let list = cfg.array("cycle.segment").ok()?;
    let at = list.iter().filter_map(|s| s.get("target")?.as_array()?.get(k).and_then(number));
    let (low, high) = at.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| (l.min(x), h.max(x)));
    (high - low > 1e-9).then_some((low, high))
}

/// Stretches the cycle on axis `k` to go `wanted` far, about its middle, or as near to it as the travel `range` lets;
/// the start pose moves along where it lies on the cycle's way.
fn stretch(cfg: &mut Config, k: usize, wanted: f64, range: (f64, f64)) -> Result<(), ConfigError> {
    let (low, high) = span(cfg, k).ok_or_else(|| invalid("cycle.segment"))?;
    let (half, factor) = (wanted / 2.0, wanted / (high - low));
    let middle = ((low + high) / 2.0).max(range.0 + half).min(range.1 - half);
    let on_axis = |list: &mut Vec<Value>| {
        if let Some(x) = list.get(k).and_then(number) {
            list[k] = Value::Float((middle + (x - (low + high) / 2.0) * factor).clamp(range.0, range.1));
        }
    };
    let mut start = cfg.array("start.pose")?.clone();
    if start.get(k).and_then(number).is_some_and(|x| (low - 1e-9..=high + 1e-9).contains(&x)) {
        on_axis(&mut start);
        cfg.set("start.pose", Value::Array(start))?;
    }
    each_segment(cfg, |s| {
        if let Some(target) = s.get_mut("target").and_then(Value::as_array_mut) {
            on_axis(target);
        }
    })
}

/// The axis limits of `cfg` that a pace scales: their paths, values and the power of the pace each goes with.
fn limits(cfg: &Config) -> Vec<(String, f64, i32)> {
    let powers = [("max_velocity_", 1), ("max_acceleration_", 2), ("max_jerk_", 3)];
    let axes = cfg.get("axis").ok().and_then(Value::as_table).cloned().unwrap_or_default();
    let mut out = Vec::new();
    for (id, axis) in &axes {
        for (key, value) in axis.as_table().into_iter().flatten() {
            if let (Some((_, power)), Some(x)) = (powers.iter().find(|(p, _)| key.starts_with(p)), number(value)) {
                out.push((format!("axis.{id}.{key}"), x, *power));
            }
        }
    }
    out
}

/// How fast `cfg` runs its axes against the machine's own config: the ratio of its first axis's speed limits.
fn pace(entry: &MachineEntry, cfg: &Config) -> Option<f64> {
    let (path, now, _) = limits(cfg).into_iter().find(|(_, _, power)| *power == 1)?;
    let own = entry.config().f64(&path).ok()?;
    Some(now / own).filter(|p| p.is_finite() && *p > 0.0)
}

/// Every axis limit of `cfg` at `pace` times the pace: the speeds times it, the accelerations times its square, the
/// jerks times its cube, so that each move takes its time over `pace` and keeps its shape.
fn set_pace(cfg: &mut Config, pace: f64) -> Result<(), ConfigError> {
    limits(cfg).into_iter().try_for_each(|(path, x, power)| cfg.set(&path, Value::Float(x * pace.powi(power))))
}

/// The planned time of a pass of the cycle, s (`CyclePlan`).
pub(crate) fn planned(entry: &MachineEntry, cfg: &Config) -> Option<f64> {
    let resolved = catalog::resolve(entry, cfg).ok()?;
    let machine = (entry.build)(&resolved).ok()?;
    Some(CyclePlan::of(&resolved, machine.as_ref()).ok()??.time(1.0))
}

// ---------------------------------------------------------------------------------------
// The result in plain words

/// The traffic light over a cycle's checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Light {
    /// A check fails, a drive tripped, or a figure is no number.
    Red,
    /// No check fails, but some could not be judged or fail once an uncertain value lies at its bound, or a part is
    /// broken on purpose.
    Amber,
    /// Every check there is was judged, and passes.
    Green,
}

/// The light for the checks of a cycle: `gaps` is how many checks could have been judged and were not
/// (`marks::NotJudged::is_gap`), `None` where that cannot be told, which is no green either; `at_bounds` how many pass
/// only as long as no uncertain value lies at its bound (`marks::Counts`); `broken` that the config has a fault, of "Break
/// something" or the expert's, which is no green even where every check still passes.
pub fn light(verdicts: &[Verdict], tripped: bool, gaps: Option<usize>, at_bounds: usize, broken: bool) -> Light {
    if tripped || any_not_finite(verdicts) || verdicts.iter().any(|v| !v.ok) {
        Light::Red
    } else if broken || gaps != Some(0) || at_bounds > 0 || verdicts.is_empty() {
        Light::Amber
    } else {
        Light::Green
    }
}

/// Technical words the sentences use, by their text keys: `simple-word-<id>` has how the word begins in the language
/// (several, by commas), `simple-word-<id>-hint` what it is.
pub const WORDS: [&str; 9] =
    ["drive", "gearbox", "bearing", "guide", "belt", "screw", "resistor", "energy-store", "resonance"];

/// The technical words in `text`, each with its explanation, a line each.
pub fn explained(tr: &Translations, text: &str) -> Vec<String> {
    let text = text.to_lowercase();
    let used = |id: &&&str| {
        let stems = tr.tr(&format!("simple-word-{id}")).to_lowercase();
        stems.split(',').any(|stem| text.contains(stem.trim()))
    };
    WORDS.iter().filter(used).map(|id| tr.tr(&format!("simple-word-{id}-hint")).to_string()).collect()
}

/// What helps against a failing check: the advice's classes, the best first, for the sliders there are.
fn remedy(check: &str) -> &'static [&'static str] {
    match check {
        "motor-speed"
        | "cam-speed"
        | "screw-speed"
        | "screw-dn"
        | "gearbox-input-speed"
        | "gearbox-thermal-speed"
        | "speed-at-core"
        | "tool-angular-speed"
        | "cam-acceleration"
        | "tool-angular-acceleration"
        | "curve-holding"
        | "wafer-slip"
        | "cam-jerk"
        | "tracking"
        | "tracking-angle"
        // Nothing damps a load on a rope: it swings on through any pause.
        | "residual-sway"
        // Neither does the liquid's or the product's weight change when it goes.
        | "liquid-spill"
        | "product-tip"
        | "product-slip"
        | "thermal-cycle-repeat" => &["slower"],
        "settling" | "settling-angle" | "index-settling" | "station-settling" | "index-accuracy" => {
            &["lighter-pause", "pause", "slower"]
        }
        // The way is what no pace and no weight changes.
        "collision"
        | "self-collision"
        | "fits-space"
        | "singularity"
        | "crank-ball-joint"
        | "crank-dead-centre"
        | "platform-ball-joint" => &["shorter"],
        c if ["-cone-angle", "-revolute-angle", "-leg-stroke"].iter().any(|end| c.ends_with(end)) => &["shorter"],
        "press-capacity" | "frame-deflection" | "upper-link-force" | "lower-link-force" | "crank-bearing-load" => {
            &["gentler"]
        }
        "web-tension" | "tension-torque-at-full-roll" => &["looser"],
        "belt-span-resonance"
        | "belt-tooth-jump"
        | "parts-missed"
        | "pick-tracking"
        | "positioning-accuracy"
        | "positioning-repeatability"
        | "stopping-distance"
        | "stop-dc-link"
        | "thermal-warm-start"
        | "inertia-ratio"
        | "effector-direction"
        | "disc-pressure-angle"
        | "web-slack"
        | "mover-gap"
        // The force control's own values, which no slider sets.
        | "press-force"
        | "press-overshoot"
        | "press-travel"
        | "press-margin" => &[],
        c if c.ends_with("-parasitic") => &[],
        _ => &["gentler-slower", "lighter-slower", "lighter", "slower"],
    }
}

/// Whether the slider can still go the way the advice sends it: more time or pause, less of the rest.
pub fn has_room(d: &Dial) -> bool {
    let end = if ["time", "pause"].contains(&d.kind.as_str()) { d.max } else { d.min };
    (d.value - end).abs() > 1e-3 * (d.max - d.min)
}

/// Whether the sliders `kinds` can do what the advice `class` says.
fn can(class: &str, kinds: &[&str]) -> bool {
    let has = |kind: &str| kinds.contains(&kind);
    match class {
        "lighter-slower" => has("weight") && has("time"),
        // Where a tool presses, its force is the load, not the weight it moves.
        "gentler-slower" => has("force") && has("time"),
        "lighter-pause" => has("weight") && has("pause") && !has("force"),
        "lighter" => has("weight"),
        "slower" => has("time"),
        "pause" => has("pause"),
        "shorter" => ["distance", "height", "turn", "length"].into_iter().any(has),
        "gentler" => has("force"),
        "looser" => has("tension"),
        _ => false,
    }
}

/// What to try where `check` fails that the sliders `kinds` can do, as a class of `ADVICE`.
pub fn advice(check: &str, kinds: &[&str]) -> Option<&'static str> {
    remedy(check).iter().copied().find(|class| can(class, kinds))
}

/// `value` as this mode writes numbers: with the decimal mark of the language ("decimal-mark"), and a space
/// between the thousands.
pub fn decimal(tr: &Translations, value: f64, decimals: usize) -> String {
    let text = format!("{:.decimals$}", value.abs());
    let (whole, rest) = text.split_once('.').unwrap_or((&text, ""));
    let mut out = String::from(if value < 0.0 { "-" } else { "" });
    for (i, digit) in whole.chars().enumerate() {
        if i > 0 && (whole.len() - i).is_multiple_of(3) && whole.len() > 4 {
            out.push('\u{a0}');
        }
        out.push(digit);
    }
    if !rest.is_empty() {
        out.push_str(tr.tr("decimal-mark"));
        out.push_str(rest);
    }
    out
}

/// The checks that fail, the furthest over its limit first, each once.
fn failing(verdicts: &[Verdict]) -> Vec<(&'static str, f64)> {
    let mut out: Vec<(&'static str, f64)> = Vec::new();
    for v in verdicts.iter().filter(|v| !v.ok) {
        // A trip ends the run: it is said before what it left behind.
        let over = if v.check == "drive-trip" { f64::INFINITY } else { utilisation(v).abs() };
        match out.iter_mut().find(|(check, _)| *check == v.check) {
            Some((_, worst)) => *worst = worst.max(over),
            None => out.push((v.check, over)),
        }
    }
    out.sort_by(|a, b| b.1.total_cmp(&a.1));
    out
}

/// The result as at most three sentences: what is wrong, the two worst first, and what to try; or that all is well, or
/// what could not be judged. `simple-check-<check>` is a check's sentence. With a fault on (`broken`: those of "Break
/// something"; `elsewhere`: one that only the expert's panels show) what it does comes first: the checks only see what
/// follows from it.
pub fn sentences(
    tr: &Translations,
    light: Light,
    verdicts: &[Verdict],
    gaps: Option<usize>,
    kinds: &[&str],
    broken: &[(String, String)],
    elsewhere: bool,
) -> Vec<String> {
    let said = |key: &str| tr.tr(key).to_string();
    let mut effects: Vec<String> = broken.iter().map(|f| said(&effect_key(f))).collect();
    if effects.is_empty() && elsewhere {
        effects.push(said("simple-broken-elsewhere"));
    }
    effects.truncate(2);
    let unjudged = match gaps {
        Some(0) => None,
        Some(n) => Some(tr.tr_arg("simple-gaps", &n.to_string())),
        None => Some(said("simple-gaps-unknown")),
    };
    match light {
        Light::Green => return vec![said("simple-ok")],
        Light::Amber if !effects.is_empty() => {
            effects.truncate(1);
            effects.push(unjudged.unwrap_or_else(|| said("simple-broken")));
            effects.push(said(if broken.is_empty() { "simple-advice-open-details" } else { "simple-advice-unbreak" }));
            return effects;
        }
        Light::Amber => return vec![said("simple-amber"), unjudged.unwrap_or_else(|| said("simple-at-bounds"))],
        Light::Red => {}
    }
    let failing = failing(verdicts);
    if !effects.is_empty() {
        if effects.len() == 1 {
            effects.extend(failing.first().map(|(check, _)| said(&format!("simple-check-{check}"))));
        }
        effects.push(said(if broken.is_empty() { "simple-advice-open-details" } else { "simple-advice-repair" }));
        return effects;
    }
    let Some((first, _)) = failing.first().copied() else {
        return vec![said("simple-no-figures"), said("simple-advice-details")];
    };
    // Several checks of one part can have the same sentence: it is said once.
    let mut wrong: Vec<String> = Vec::new();
    for text in failing.iter().map(|(check, _)| said(&format!("simple-check-{check}"))) {
        if !wrong.contains(&text) {
            wrong.push(text);
        }
    }
    let more = wrong.len() - 1;
    if more > 1 {
        wrong[1] = tr.tr_arg("simple-more", &more.to_string());
    }
    wrong.truncate(2);
    let class = advice(first, kinds).unwrap_or("details");
    wrong.push(said(&format!("simple-advice-{class}")));
    wrong
}

/// The big figures of a cycle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Figures {
    pub cycle_s: f64,
    /// Parts an hour, or cycles where a cycle handles no part.
    pub per_hour: f64,
    pub energy_j: f64,
    /// The most the tool is off its target while it stands there: m, or rad (`true`) on a machine that only turns.
    /// `None`: not measured, as the cycle never stands.
    pub off_target: Option<(f64, bool)>,
}

impl Figures {
    pub fn of(cfg: &Config, load: &CycleLoad, verdicts: &[Verdict], parts: f64) -> Self {
        // A load on a rope still swings where the tool stands: its way beside the target is the sway's too.
        let sway = verdicts.iter().filter(|v| v.check == "residual-sway").map(|v| v.value).reduce(f64::max);
        let off_target = match load.unmeasured {
            _ if sway.is_some() => sway.map(|sway| (sway + load.dwell_error_peak, false)),
            _ if load.undwelt => None,
            [false, _] => Some((load.dwell_error_peak, false)),
            [true, false] => Some((load.dwell_angle_error_peak, true)),
            [true, true] => None,
        };
        Self {
            cycle_s: load.duration,
            per_hour: 3600.0 / load.duration * if parts > 0.0 { parts } else { 1.0 },
            energy_j: supply_energy(cfg, load),
            off_target,
        }
    }

    /// What the machine's drives cost in a year of `hours` at `price` for a kWh.
    pub fn cost_per_year(&self, hours: f64, price: f64) -> f64 {
        self.energy_j / 3.6e6 * (hours * 3600.0 / self.cycle_s) * price
    }
}

// ---------------------------------------------------------------------------------------
// "Make it work"

/// One thing `make_it_work` changed.
#[derive(Debug, Clone, PartialEq)]
pub enum Step {
    /// The faults taken out.
    Repaired(Vec<(String, String)>),
    /// Another motor (its article), with the gearbox and drive the catalogue pairs with it.
    Motor(String),
    /// The optimiser set the axes' limits one by one.
    Tuned,
    /// A cycle takes longer: from and to, s.
    Time(f64, f64),
}

/// A setting that passes every check, and what was changed for it.
#[derive(Debug, Clone, PartialEq)]
pub struct Fix {
    pub config: Config,
    pub steps: Vec<Step>,
}

/// A part of the search that can be left out is, where the search would take longer with it, s: nobody waits for it at a
/// window.
const SEARCH_S: f64 = 120.0;

/// The paces tried between the one asked for and the slowest the slider for the time allows.
const PACES: usize = 8;

/// The cycles the optimiser may run to win time back.
const TUNING_RUNS: usize = 24;

type Judged = Result<(CycleLoad, Vec<Verdict>), ConfigError>;

fn judge(entry: &MachineEntry, cfg: &Config) -> Judged {
    let mut sim = Sim::new(entry, cfg)?;
    let load = analyse_cycle_with(&mut sim, false).map_err(|e| invalid(e.key))?;
    let verdicts = verdicts(cfg, &load)?;
    Ok((load, verdicts))
}

fn passes(judged: &Judged) -> bool {
    judged.as_ref().is_ok_and(|(load, v)| !load.tripped && !any_not_finite(v) && v.iter().all(|v| v.ok))
}

/// A setting of `cfg` that passes every check: first with the faults of `offer` taken out; where only the drives fail,
/// with a stronger motor from the catalogue at the config's supply (`catalog::search`); else slower, as little as it
/// takes, and with the optimiser (`optimise_cycle_with`) to win time back. The task itself, its weight, way and pauses,
/// stays. Every setting given back was run and judged as it is. "simple-fix-none" where none was found, with the check that
/// fails furthest at the slowest pace; "simple-fix-not-possible" where even that one does not run.
///
/// The setting as it is and the slower paces run side by side, and `first` is given the quickest pace that passes as soon
/// as it is known: a setting that works, while a better one is still looked for. A stopped job (`with_progress`) stops the
/// runs where they are.
pub fn make_it_work(entry: &MachineEntry, cfg: &Config, offer: &Offer, first: &dyn Fn(Fix)) -> Result<Fix, Message> {
    let refused = |e: ConfigError| (e.key(), e.detail().to_string());
    // Each config judged, and how long that took, s; none after the first that passes.
    let run = |configs: &[Config]| -> Vec<Option<(Judged, f64)>> {
        let timed = |i: usize| {
            let started = std::time::Instant::now();
            (judge(entry, &configs[i]), started.elapsed().as_secs_f64())
        };
        on_all_cores_until(configs.len(), timed, |(judged, _)| passes(judged))
    };
    let passing = |runs: &[Option<(Judged, f64)>]| {
        runs.iter().position(|run| run.as_ref().is_some_and(|(judged, _)| passes(judged)))
    };
    let (mut config, mut steps) = (cfg.clone(), Vec::new());
    let broken = offer.faults.iter().zip(offer.broken(cfg)).filter(|(_, on)| *on).map(|(fault, _)| fault.clone());
    let broken: Vec<_> = broken.collect();
    if !broken.is_empty() {
        let mut faults = cfg.array("fault").cloned().unwrap_or_default();
        faults.retain(|f| !broken.iter().any(|b| is_fault(f, b)));
        config.set("fault", Value::Array(faults)).map_err(refused)?;
        steps.push(Step::Repaired(broken));
    }
    let started = std::time::Instant::now();
    // Without a time to set (a cam, a path) the pace is no way out.
    let wanted = planned(entry, &config);
    let slowest = offer.slowest(entry, &config);
    let paced = |pace: f64| {
        let mut slower = config.clone();
        set_pace(&mut slower, pace).map(|()| slower)
    };
    let paces: Vec<f64> = match wanted {
        Some(_) if slowest <= 0.999 => (1..=PACES).map(|i| slowest.powf(i as f64 / PACES as f64)).collect(),
        _ => Vec::new(),
    };
    let mut tried = vec![config.clone()];
    for pace in &paces {
        tried.push(paced(*pace).map_err(refused)?);
    }
    let runs = run(&tried);
    let (as_asked, one_run_s) = runs[0].as_ref().expect("nothing stops the first run");
    let found = passing(&runs);
    if found == Some(0) {
        return Ok(Fix { config, steps });
    }
    let slower = |config: &Config, more: &[Step]| -> Result<Fix, Message> {
        let mut steps = [&steps[..], more].concat();
        if let (Some(wanted), Some(taken)) = (wanted, planned(entry, config))
            && taken > 1.005 * wanted
        {
            steps.push(Step::Time(wanted, taken));
        }
        Ok(Fix { config: config.clone(), steps })
    };
    if let Some(i) = found {
        first(slower(&tried[i], &[])?);
    }

    let failed: Vec<&str> =
        as_asked.as_ref().map_or(Vec::new(), |(_, v)| v.iter().filter(|v| !v.ok).map(|v| v.check).collect());
    let of_drives = |check: &&str| {
        ["motor-", "drive-", "dc-link-", "braking-", "line-module-"].iter().any(|p| check.starts_with(p))
    };
    let supply = Parts::of(&config).map_err(refused)?.supply.to_string();
    let cores = sim_components::analysis::threads();
    let search_s = one_run_s * (catalog::motor_articles_for(&supply).len() / cores + 1) as f64;
    if !failed.is_empty() && failed.iter().all(of_drives) && search_s < SEARCH_S {
        let found = catalog::search(entry, &config, &[supply.as_str()], &|_| true, &catalog::Options::default());
        // Ranked by weight, the lightest first; named in the config, the first of them are run again as they will be.
        let named: Vec<(String, Config)> = found
            .map_err(refused)?
            .iter()
            .filter(|c| c.passes())
            .filter_map(|c| Some((c.article.to_string(), with_parts(&config, c, &supply).ok()?)))
            .take(3)
            .collect();
        let runs = run(&named.iter().map(|(_, config)| config.clone()).collect::<Vec<_>>());
        if let Some(i) = passing(&runs) {
            let (article, config) = named[i].clone();
            steps.push(Step::Motor(article));
            return Ok(Fix { config, steps });
        }
    }

    let Some(i) = found else {
        let last = runs.last().and_then(Option::as_ref).map(|(judged, _)| judged);
        return Err(
            match last.and_then(|judged| judged.as_ref().ok()).and_then(|(_, v)| failing(v).first().copied()) {
                Some((check, _)) => ("simple-fix-none", check.to_string()),
                None => ("simple-fix-not-possible", String::new()),
            },
        );
    };
    // Between the pace that passes and the next faster one that does not, in eighths.
    let (low, high) = (paces[i - 1], if i == 1 { 1.0 } else { paces[i - 2] });
    let between = (1..8).rev().map(|k| paced(low + (high - low) * f64::from(k) / 8.0));
    let between: Vec<Config> = between.collect::<Result<_, _>>().map_err(refused)?;
    let mut best = passing(&run(&between)).map_or_else(|| tried[i].clone(), |i| between[i].clone());
    let mut more = Vec::new();
    let taken = planned(entry, &best).zip(wanted);
    if let Some((taken, wanted)) = taken
        && started.elapsed().as_secs_f64() + one_run_s * TUNING_RUNS as f64 <= SEARCH_S
    {
        let options = OptimiseOptions { max_runs: TUNING_RUNS, robust: false, pareto: false, worst: false };
        // The way stays as asked for: a result with other targets is not taken.
        if let Ok(found) = optimise_cycle_with(entry, &best, &options)
            && !found.changes.iter().any(|(path, ..)| path.starts_with("cycle"))
        {
            let mut tuned = best.clone();
            let set =
                found.changes.iter().try_for_each(|(path, _, after)| tuned.set_text(&format!("{path} = {after}")));
            let quicker = set.is_ok().then(|| planned(entry, &tuned)).flatten().filter(|t| *t < 0.98 * taken);
            if let Some(quicker) = quicker {
                // Faster than asked for is no use: the pace goes back to what was asked for.
                if quicker < wanted {
                    set_pace(&mut tuned, quicker / wanted).map_err(refused)?;
                }
                if passing(&run(std::slice::from_ref(&tuned))).is_some() {
                    best = tuned;
                    more.push(Step::Tuned);
                }
            }
        }
    }
    slower(&best, &more)
}

/// `cfg` with the parts of `candidate` named in `[parts]`; what it has none of its own of stays.
fn with_parts(cfg: &Config, candidate: &catalog::Candidate, supply: &str) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    let names = [
        ("motor", candidate.article),
        ("motor_supply", if candidate.supply.is_empty() { supply } else { candidate.supply }),
        ("gearbox", candidate.gearbox.as_str()),
        ("drive", candidate.drive),
    ];
    for (key, name) in names.into_iter().filter(|(_, name)| !name.is_empty()) {
        out.set_text(&format!("parts.{key} = {name:?}"))?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_machines::{LANGUAGES, MACHINES};

    /// The belt slide, the plainest machine there is: one axis, from 0.1 to 0.9 m and back, 0.1 s at each end, at 1 m/s,
    /// 10 m/s2 and 100 m/s3 (its config). Picked by what it offers, as no machine is named outside its crate.
    fn slide() -> &'static MachineEntry {
        let plain = |m: &&&MachineEntry| {
            let cfg = m.config();
            let list = cfg.array("cycle.segment").map_or(0, Vec::len);
            list == 2 && span(&cfg, 0) == Some((0.1, 0.9)) && cfg.f64("axis.x.max_jerk_m_s3").ok() == Some(100.0)
        };
        MACHINES.iter().find(plain).expect("the belt slide")
    }

    fn dial(offer: &Offer, entry: &MachineEntry, cfg: &Config, kind: &str) -> Dial {
        offer.dials(entry, cfg).into_iter().find(|d| d.kind == kind).unwrap_or_else(|| panic!("no slider {kind}"))
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-6 * b.abs().max(1.0)
    }

    fn row(check: &'static str, value: f64, limit: f64) -> Verdict {
        Verdict { check, motor: None, value, limit, ok: value <= limit }
    }

    /// `cfg` with a fault in it.
    fn faulty(cfg: &Config, (part, kind): &(String, String), severity: f64) -> Config {
        let fault = format!("[[fault]]\npart = {part:?}\nkind = {kind:?}\nseverity = {severity:?}\n");
        Config::parse(&format!("{}\n{fault}", cfg.to_text().unwrap())).unwrap()
    }

    /// Every slider writes what it says, and the figures that follow are those worked out by hand.
    #[test]
    fn the_sliders_set_the_config_to_the_figures_worked_out_by_hand() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let own = entry.config();
        let set = |cfg: &Config, kind: &str, value: f64| {
            offer.set(entry, cfg, dial(&offer, entry, cfg, kind).slider, value).unwrap()
        };
        // The weight in kg goes in as it is.
        assert_eq!(set(&own, "weight", 12.5).f64("mass.payload_kg").unwrap(), 12.5);
        // A move of s at v, a, j that reaches both v and a takes s/v + v/a + a/j: 0.8 + 0.1 + 0.1 = 1 s; there and back
        // with 0.1 s at each end 2.2 s.
        assert!(close(dial(&offer, entry, &own, "time").value, 2.2), "{:?}", dial(&offer, entry, &own, "time"));
        // 0.4 m, about the middle of 0.1 to 0.9: from 0.3 to 0.7; 2 (0.4 + 0.2 + 0.1) = 1.4 s.
        let short = set(&own, "distance", 0.4);
        let (low, high) = span(&short, 0).unwrap();
        assert!(close(low, 0.3) && close(high, 0.7), "{low} to {high}");
        assert!(close(short.f64s("start.pose").unwrap()[0], 0.3), "it starts where the cycle does");
        assert!(close(dial(&offer, entry, &short, "time").value, 1.4));
        // The pauses at 0.5 s: 2 (1 + 0.5) = 3 s.
        let paused = set(&own, "pause", 0.5);
        assert!(close(dial(&offer, entry, &paused, "time").value, 3.0));
        // 4.2 s for the 2.2: the 2 s of moves have to take 4, so half the speed, a quarter of the acceleration, an eighth
        // of the jerk: 0.8/0.5 + 0.5/2.5 + 2.5/12.5 = 2 s a move.
        let slow = set(&own, "time", 4.2);
        for (key, wanted) in [("max_velocity_m_s", 0.5), ("max_acceleration_m_s2", 2.5), ("max_jerk_m_s3", 12.5)] {
            let found = slow.f64(&format!("axis.x.{key}")).unwrap();
            assert!(close(found, wanted), "{key}: {found}");
        }
        // And the machine's own cycle, run, takes what the slider says.
        for (cfg, seconds) in [(&own, 2.2), (&short, 1.4), (&paused, 3.0)] {
            let (load, _) = judge(entry, cfg).unwrap();
            assert!((load.duration - seconds).abs() < 0.01, "{} s for {seconds}", load.duration);
        }
    }

    /// At both ends of every slider, and with all of them at once at their hardest and at their easiest, the machine
    /// builds and takes its cycle's start, and the slider then stands where it was put.
    fn takes_every_slider(entry: &'static MachineEntry) {
        let offer = Offer::of(entry);
        let own = offer.start(entry).unwrap_or_else(|e| panic!("{}: its start: {e:?}", entry.id));
        let dials = offer.dials(entry, &own);
        assert_eq!(dials.len(), offer.sliders.len(), "{}: a slider has no place in its own config", entry.id);
        assert!((2..=5).contains(&dials.len()), "{}: {} sliders", entry.id, dials.len());
        assert!(dials.iter().any(|d| d.kind == "time"), "{}: no time", entry.id);
        let runs = |cfg: &Config, what: &str| {
            let mut sim = Sim::new(entry, cfg).unwrap_or_else(|e| panic!("{}: {what}: {e:?}", entry.id));
            let started = sim.command(sim_components::Command::StartCycle);
            started.unwrap_or_else(|e| panic!("{}: {what}: {}", entry.id, e.key));
        };
        for d in &dials {
            for value in [d.min, d.max] {
                let what = format!("{} at {value} {}", d.kind, d.unit);
                let cfg = offer.set(entry, &own, d.slider, value).unwrap();
                runs(&cfg, &what);
                let now = offer.dials(entry, &cfg).into_iter().find(|n| n.slider == d.slider).unwrap().value;
                assert!((now - value).abs() < 2e-3 * value, "{}: {what} reads {now}", entry.id);
                assert_eq!(offer.hidden(entry, &cfg), Vec::<String>::new(), "{}: {what}", entry.id);
            }
        }
        for hardest in [true, false] {
            let mut cfg = own.clone();
            for d in &dials {
                let now = offer.dials(entry, &cfg).into_iter().find(|n| n.slider == d.slider).unwrap();
                let short = ["time", "pause"].contains(&d.kind.as_str());
                cfg = offer.set(entry, &cfg, d.slider, if short == hardest { now.min } else { now.max }).unwrap();
            }
            runs(&cfg, if hardest { "all at their hardest" } else { "all at their easiest" });
        }
    }

    #[test]
    fn every_machine_takes_every_slider_at_both_ends() {
        let next = std::sync::atomic::AtomicUsize::new(0);
        std::thread::scope(|scope| {
            for _ in 0..4 {
                scope.spawn(|| {
                    while let Some(entry) = MACHINES.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                        takes_every_slider(entry);
                    }
                });
            }
        });
    }

    /// Every fault offered is one the machine takes on its own config, said in words in every language, and put in and
    /// out again leaves nothing hidden.
    #[test]
    fn every_machine_takes_every_fault_it_offers() {
        for entry in MACHINES {
            let offer = Offer::of(entry);
            assert!((3..=6).contains(&offer.faults.len()), "{}: {:?}", entry.id, offer.faults);
            for fault in &offer.faults {
                let cfg = faulty(&offer.start(entry).unwrap(), fault, 1.0);
                Sim::new(entry, &cfg).unwrap_or_else(|e| panic!("{}: {fault:?}: {e:?}", entry.id));
                assert_eq!(offer.broken(&cfg).iter().filter(|b| **b).count(), 1);
                assert_eq!(offer.hidden(entry, &cfg), Vec::<String>::new(), "{}: {fault:?}", entry.id);
                for lang in LANGUAGES {
                    for key in [fault_key(fault), format!("{}-hint", fault_key(fault)), effect_key(fault)] {
                        assert!(crate::model::texts(lang, entry).has(&key), "{lang}: {key}");
                    }
                }
            }
        }
    }

    /// Every check there is has its plain sentence in both languages, and so have the cards, the sliders, the groups,
    /// the advice and the words explained; a technical word explained is one a sentence uses.
    #[test]
    fn every_text_of_the_simple_mode_is_there_in_both_languages() {
        let app: Vec<String> = crate::model::CHECKS
            .iter()
            .map(|check| format!("simple-check-{check}"))
            .chain(ADVICE.iter().map(|class| format!("simple-advice-{class}")))
            .chain(KINDS.iter().flat_map(|k| [format!("simple-slider-{k}"), format!("simple-slider-{k}-hint")]))
            .chain(GROUPS.iter().flat_map(|g| [format!("simple-use-{g}"), format!("simple-use-{g}-hint")]))
            .chain(WORDS.iter().flat_map(|w| [format!("simple-word-{w}"), format!("simple-word-{w}-hint")]))
            .chain((1..=4).flat_map(|i| [format!("simple-hint-{i}"), format!("simple-hint-{i}-title")]))
            .chain(["time", "parts", "cycles", "energy", "cost", "accuracy"].map(|f| format!("simple-figure-{f}-hint")))
            .collect();
        for entry in MACHINES {
            let machine = (entry.build)(&catalog::resolve(entry, &entry.config()).unwrap()).unwrap();
            let checks = machine.rating_checks().into_iter().map(|c| format!("simple-check-{}", c.check));
            let card = ["", "-what", "-for"].map(|part| format!("{}-simple{part}", entry.key));
            let keys: Vec<String> = app.iter().cloned().chain(checks).chain(card).collect();
            for lang in LANGUAGES {
                let tr = crate::model::texts(lang, entry);
                let missing: Vec<&String> = keys.iter().filter(|key| !tr.has(key)).collect();
                assert!(missing.is_empty(), "{}: no \"{lang}\" text for {missing:?}", entry.id);
                // The cards of the others are read from the machine shown.
                for other in MACHINES {
                    assert!(tr.has(&format!("{}-simple", other.key)), "{lang}: the card of {}", other.id);
                }
            }
        }
        for lang in LANGUAGES {
            let tr = crate::model::texts(lang, MACHINES[0]);
            let said: Vec<String> = crate::model::CHECKS
                .iter()
                .chain(&["stop-dc-link"])
                .map(|c| tr.tr(&format!("simple-check-{c}")).into())
                .collect();
            for word in WORDS {
                let hint = tr.tr(&format!("simple-word-{word}-hint")).to_string();
                let used = said.iter().any(|s| explained(&tr, s).contains(&hint));
                assert!(used, "{lang}: no sentence uses the word {word}");
            }
        }
    }

    /// Green only where every check there is was judged and passes: one not judged, one that passes only as long as an
    /// uncertain value is what it is taken for, or no check at all is amber; a failure, a trip or a value that is none
    /// is red, whatever else is not known.
    #[test]
    fn what_was_not_judged_is_never_green() {
        let (good, bad) = (row("motor-peak", 1.0, 2.0), row("motor-thermal", 3.0, 2.0));
        assert_eq!(light(std::slice::from_ref(&good), false, Some(0), 0, false), Light::Green);
        assert_eq!(light(std::slice::from_ref(&good), false, Some(1), 0, false), Light::Amber);
        assert_eq!(light(std::slice::from_ref(&good), false, None, 0, false), Light::Amber);
        assert_eq!(light(std::slice::from_ref(&good), false, Some(0), 1, false), Light::Amber);
        assert_eq!(light(&[], false, Some(0), 0, false), Light::Amber);
        assert_eq!(light(&[good.clone(), bad], false, Some(1), 0, false), Light::Red);
        assert_eq!(light(std::slice::from_ref(&good), true, Some(0), 0, false), Light::Red);
        assert_eq!(light(&[good, row("motor-peak", f64::NAN, 2.0)], false, Some(0), 0, false), Light::Red);
        assert_eq!(
            light(&[row("motor-peak", 1.0, 2.0)], false, Some(0), 0, true),
            Light::Amber,
            "broken, and it still passes"
        );
    }

    /// Green takes every one of: all checks pass with numbers, no trip, no gap, nothing at its bound, no fault. Tried with
    /// each kind of bad row, in every place among good ones, and every mix of the rest.
    #[test]
    fn nothing_but_a_clean_result_is_green() {
        let good = || row("motor-peak", 1.0, 2.0);
        let not_ok = Verdict { ok: false, ..good() };
        let mut bad = vec![not_ok, row("motor-thermal", 3.0, 2.0)];
        for x in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            // Said to pass all the same: a comparison with NaN can fall either way.
            bad.push(Verdict { value: x, ok: true, ..good() });
            bad.push(Verdict { limit: x, ok: true, ..good() });
            if x != f64::INFINITY {
                bad.push(Verdict { check: "gearbox-life", value: x, ok: true, ..good() });
            }
        }
        for (i, row) in bad.iter().enumerate() {
            for place in 0..3 {
                let mut rows = vec![good(), good()];
                rows.insert(place, row.clone());
                assert_eq!(light(&rows, false, Some(0), 0, false), Light::Red, "bad row {i} at {place}");
            }
        }
        for mix in 1..32 {
            let on = |bit: usize| mix >> bit & 1 == 1;
            let rows = if on(0) { Vec::new() } else { vec![good()] };
            let gaps = if on(1) { None } else { Some(usize::from(on(2))) };
            assert_ne!(light(&rows, false, gaps, usize::from(on(3)), on(4)), Light::Green, "mix {mix}");
            assert_eq!(light(&rows, true, gaps, usize::from(on(3)), on(4)), Light::Red, "tripped, mix {mix}");
        }
    }

    /// The sentences: the worst first, never more than three, each once, and the advice fitted to the sliders there are.
    #[test]
    fn a_failing_cycle_is_said_in_three_sentences_with_what_to_try() {
        let tr = crate::model::texts("en", slide());
        let room: &[&str] = &["weight", "time", "pause"];
        let red = |rows: &[Verdict], room: &[&str]| sentences(&tr, Light::Red, rows, Some(0), room, &[], false);
        let hot = [row("motor-peak", 1.0, 2.0), row("motor-thermal", 1.5, 1.0)];
        assert_eq!(red(&hot, room), ["The motor gets too hot.", tr.tr("simple-advice-lighter-slower")]);
        assert_eq!(red(&hot, &["weight", "pause"])[1], tr.tr("simple-advice-lighter"));
        assert_eq!(red(&[row("motor-speed", 1.5, 1.0)], room)[1], tr.tr("simple-advice-slower"));
        assert_eq!(red(&[row("self-collision", 1.5, 1.0)], &["turn", "time"])[1], tr.tr("simple-advice-shorter"));
        let press = &["force", "weight", "time", "pause"];
        assert_eq!(red(&[row("press-capacity", 1.5, 1.0)], press)[1], tr.tr("simple-advice-gentler"));
        assert_eq!(red(&hot, press)[1], tr.tr("simple-advice-gentler-slower"));
        assert_eq!(red(&[row("settling", 1.5, 1.0)], room)[1], tr.tr("simple-advice-lighter-pause"));
        assert_eq!(red(&[row("settling", 1.5, 1.0)], press)[1], tr.tr("simple-advice-pause"));
        assert_eq!(red(&[row("press-capacity", 1.5, 1.0)], &["time"])[1], tr.tr("simple-advice-details"));
        let many = [
            row("motor-thermal", 1.5, 1.0),
            row("belt-tension", 3.0, 1.0),
            row("motor-peak", 1.2, 1.0),
            row("motor-s1", 1.4, 1.0),
        ];
        let said = red(&many, room);
        assert_eq!(said.len(), 3);
        assert_eq!(said[0], tr.tr("simple-check-belt-tension"));
        assert_eq!(said[1], tr.tr_arg("simple-more", "2"), "the motor's heat, judged twice, is one problem");
        assert_eq!(sentences(&tr, Light::Green, &[], Some(0), room, &[], false), [tr.tr("simple-ok")]);
        assert!(sentences(&tr, Light::Amber, &[], Some(3), room, &[], false)[1].contains('3'));
    }

    /// With a fault on, the first sentence is what it does, not what the checks saw of it; a machine that still passes
    /// says so, and one with a fault only the expert's panels show points there.
    #[test]
    fn a_fault_is_named_first() {
        let (tr, belt) = (crate::model::texts("en", slide()), ("belt".to_string(), "cut".to_string()));
        let slack = [row("belt-least-tension", 1.0, 0.0)];
        let (room, broken) = (&[][..], std::slice::from_ref(&belt));
        let said = sentences(&tr, Light::Red, &slack, Some(0), room, broken, true);
        let torn = tr.tr("simple-effect-belt-cut");
        assert_eq!(said, [torn, tr.tr("simple-check-belt-least-tension"), tr.tr("simple-advice-repair")]);
        let said = sentences(&tr, Light::Amber, &[], Some(0), room, broken, true);
        assert_eq!(said, [torn, tr.tr("simple-broken"), tr.tr("simple-advice-unbreak")]);
        let said = sentences(&tr, Light::Amber, &[], Some(0), room, &[], true);
        assert_eq!(said[0], tr.tr("simple-broken-elsewhere"));
    }

    /// By hand on the belt slide: its shaper of 25 Hz with a damping of 0.03 spreads a setpoint over one damped period,
    /// 1 / (25 sqrt(1 - 0.0009)) = 40.02 ms, 41 cycles of 1 ms; both dwells of the round wait for it: 82 ms more.
    #[test]
    fn the_time_of_a_round_has_the_wait_for_the_shaper() {
        let mut cfg = slide().config();
        let plain = planned(slide(), &cfg).unwrap();
        cfg.set_text("effects.input_shaping = true").unwrap();
        let more = planned(slide(), &cfg).unwrap() - plain;
        assert!((more - 0.082).abs() < 1e-9, "{more}");
    }

    /// No lighter part is advised with the lightest set, and no more time at the slowest.
    #[test]
    fn a_slider_at_its_end_is_not_advised() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let room = |kind: &str, end: fn(&Dial) -> f64| {
            let d = dial(&offer, entry, &entry.config(), kind);
            has_room(&Dial { value: end(&d), ..d })
        };
        assert!(!room("weight", |d| d.min) && room("weight", |d| d.max));
        assert!(!room("time", |d| d.max) && room("time", |d| d.min));
        assert!(!room("pause", |d| d.max) && room("pause", |d| d.min));
    }

    /// 36 kJ a cycle of 10 s: 0.01 kWh each, 360 an hour, so 3.6 kWh an hour; 1000 h at 0.25 are 900.
    #[test]
    fn the_yearly_cost_is_energy_times_cycles_times_price() {
        let figures = Figures { cycle_s: 10.0, per_hour: 360.0, energy_j: 36e3, off_target: None };
        assert!((figures.cost_per_year(1000.0, 0.25) - 900.0).abs() < 1e-9);
        let tr = crate::model::texts("de", slide());
        assert_eq!(decimal(&tr, 12345.678, 1), "12\u{a0}345,7");
        assert_eq!(decimal(&tr, -0.25, 2), "-0,25");
    }

    /// A load that still swings 30 mm where the tool stands is that much further off, not where the trolley is.
    #[test]
    fn the_accuracy_has_the_sway_of_a_load_on_a_rope() {
        let cfg = slide().config();
        let (load, mut rows) = judge(slide(), &cfg).unwrap();
        let still = Figures::of(&cfg, &load, &rows, 1.0).off_target;
        assert_eq!(still, Some((load.dwell_error_peak, false)));
        rows.push(row("residual-sway", 0.03, 0.05));
        assert_eq!(Figures::of(&cfg, &load, &rows, 1.0).off_target, Some((0.03 + load.dwell_error_peak, false)));
    }

    /// What the expert set and the sliders do not show is named; what they show is not.
    #[test]
    fn what_the_sliders_do_not_show_is_named() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let mut cfg = offer.set(entry, &entry.config(), 0, 7.0).unwrap();
        assert_eq!(offer.hidden(entry, &cfg), Vec::<String>::new());
        cfg.set("belt.damping_n_s_m", Value::Float(1.0)).unwrap();
        assert_eq!(offer.hidden(entry, &cfg), ["belt.damping_n_s_m"]);
        // One axis slower than the pace says: the sliders cannot tell.
        let mut cfg = entry.config();
        cfg.set("axis.x.max_jerk_m_s3", Value::Float(50.0)).unwrap();
        assert_eq!(offer.hidden(entry, &cfg), ["axis.x.max_jerk_m_s3"]);
        // A fault it offers is shown by its button; one that comes later, or is half as bad, is not.
        let fault = |severity: f64| faulty(&entry.config(), &offer.faults[0], severity);
        assert_eq!(offer.hidden(entry, &fault(1.0)), Vec::<String>::new());
        assert_eq!(offer.hidden(entry, &fault(0.5)), ["fault"]);
    }

    /// "Make it work": a fault is taken out and nothing else touched; a load too much for the motor gets a stronger motor
    /// or more time; what comes back passes every check when judged anew, and the task stays as it was set.
    #[test]
    fn make_it_work_gives_back_a_setting_that_passes_and_keeps_the_task() {
        let (entry, offer) = (slide(), Offer::of(slide()));
        let broken = faulty(&entry.config(), &offer.faults[0], 1.0);
        assert!(!passes(&judge(entry, &broken)), "a torn belt does not pass");
        let fix = make_it_work(entry, &broken, &offer, &|_| {}).unwrap();
        assert_eq!(fix.steps, [Step::Repaired(vec![offer.faults[0].clone()])]);
        assert_eq!(offer.hidden(entry, &fix.config), Vec::<String>::new(), "only the fault went");

        let own = entry.config();
        let weight = dial(&offer, entry, &own, "weight");
        let heavy = offer.set(entry, &own, weight.slider, weight.max).unwrap();
        let time = dial(&offer, entry, &heavy, "time");
        let heavy = offer.set(entry, &heavy, time.slider, time.min).unwrap();
        assert!(!passes(&judge(entry, &heavy)), "the heaviest part at the fastest is beyond the shipped drives");
        let firsts = std::cell::RefCell::new(Vec::new());
        let fix = make_it_work(entry, &heavy, &offer, &|fix| firsts.borrow_mut().push(fix)).unwrap();
        assert!(!fix.steps.is_empty());
        assert!(passes(&judge(entry, &fix.config)), "{:?}", fix.steps);
        assert_eq!(fix.config.f64("mass.payload_kg").unwrap(), weight.max);
        assert_eq!(span(&fix.config, 0), span(&heavy, 0));
        // A setting that works was told before the better one was found: slower, and passing as well.
        let [first] = &firsts.borrow()[..] else { panic!("{firsts:?}") };
        assert!(matches!(first.steps[..], [Step::Time(..)]), "{:?}", first.steps);
        assert!(passes(&judge(entry, &first.config)));
        assert_ne!(first.config, fix.config);
    }

    /// An offer that does not read is refused with what is wrong with it.
    #[test]
    fn an_offer_that_does_not_read_says_why() {
        for (text, why) in [
            ("use = \"fly\"", "use"),
            ("use = \"move\"\nspeed = 1", "speed"),
            ("use = \"move\"\nfaults = [\"belt\"]", "belt"),
            ("use = \"move\"\n[[slider]]\nkind = \"time\"\nunit = \"s\"", "slowest"),
            ("use = \"move\"\n[[slider]]\nkind = \"weight\"\nunit = \"kg\"\nmin = 1.0\nmax = 2.0", "key"),
            ("use = \"move\"\n[[slider]]\nkind = \"pause\"\nunit = \"s\"\nmin = 2.0\nmax = 1.0", "range"),
        ] {
            let error = Offer::parse(text).unwrap_err();
            assert!(error.contains(why), "{text:?}: {error}");
        }
    }
}
