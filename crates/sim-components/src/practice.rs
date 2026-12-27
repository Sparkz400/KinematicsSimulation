//! The settings of `tolerances`, `safety`, `stop`, `electrics`, `networks`, `performance` and `contact`: a config's own tables,
//! and `practice.toml` for what they leave out; which those were (`assumed`), and what the uncertain values do to a study
//! (`banded`).

use crate::finding::Findings;
use crate::{StopCategory, accuracy, contact, electrics, networks, performance, safety, stop};
use sim_core::{Config, ConfigError, MachineEntry};
use std::sync::LazyLock;

static DEFAULTS: LazyLock<Config> =
    LazyLock::new(|| Config::parse(include_str!("practice.toml")).expect("the settings beside this file parse"));

pub fn value(cfg: &Config, key: &str) -> Result<toml::Value, ConfigError> {
    cfg.get(key).or_else(|_| DEFAULTS.get(key)).cloned()
}

/// A number at least `least`.
pub fn number(cfg: &Config, key: &str, least: f64) -> Result<f64, ConfigError> {
    let source = if cfg.get(key).is_ok() { cfg } else { &*DEFAULTS };
    let v = source.f64(key)?;
    if v.is_finite() && v >= least { Ok(v) } else { Err(ConfigError::Invalid(key.into())) }
}

/// Notes which of `keys` the config leaves to `practice.toml`, with the values taken.
pub fn assumed(found: &mut Findings, cfg: &Config, keys: impl IntoIterator<Item = impl AsRef<str>>) {
    let left: Vec<String> = keys
        .into_iter()
        .filter(|key| cfg.get(key.as_ref()).is_err())
        .filter_map(|key| Some(format!("{} = {}", key.as_ref(), DEFAULTS.get(key.as_ref()).ok()?)))
        .collect();
    if !left.is_empty() {
        found.note("practice-assumed", left.join(", "));
    }
}

/// The studies of a machine as it is configured, as every front end asks for them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Study {
    Safety,
    /// `None`: the category of `safety.stop_category`.
    Stop(Option<StopCategory>),
    Electrics,
    Networks,
    Accuracy(accuracy::Settings),
    Performance,
    /// How fast the tool may hit a person.
    Contact,
}

/// How a study is made: the moments of the cycle to stop at, whether a stop's worst case is looked for, and over how many
/// samples of what is uncertain each row gets its lowest and highest value (0: none; `banded`), from which seed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct How {
    pub stops: usize,
    pub worst: bool,
    pub samples: usize,
    pub seed: u64,
}

impl Default for How {
    fn default() -> Self {
        Self { stops: 20, worst: true, samples: 0, seed: 1 }
    }
}

/// `safety.stop_category`.
pub fn stop_category(cfg: &Config) -> Result<StopCategory, ConfigError> {
    let key = "safety.stop_category";
    let number = value(cfg, key)?.as_integer().and_then(|c| u8::try_from(c).ok());
    number.and_then(StopCategory::from_number).ok_or_else(|| ConfigError::Invalid(key.into()))
}

/// Makes a study of the config `cfg`. `named` is the config whose `[parts]` still name its drives: `cfg` itself, or the
/// one it was made from.
pub fn study(
    entry: &MachineEntry,
    named: &Config,
    cfg: &Config,
    what: Study,
    how: How,
) -> Result<Findings, ConfigError> {
    let cfg = crate::catalog::resolve(entry, cfg)?;
    let one = |cfg: &Config, worst: bool| match what {
        Study::Safety => safety::study(entry, cfg, how.stops, worst),
        Study::Stop(category) => {
            let category = category.map_or_else(|| stop_category(cfg), Ok)?;
            stop::findings_named(entry, named, cfg, category, how.stops, worst)
        }
        Study::Electrics => electrics::study(entry, named, cfg),
        Study::Networks => networks::study(entry, named, cfg),
        Study::Accuracy(settings) => accuracy::findings(entry, cfg, settings),
        Study::Performance => performance::study(cfg),
        Study::Contact => contact::study(entry, cfg),
    };
    let mut base = one(&cfg, how.worst)?;
    if matches!(what, Study::Safety) {
        // The catalogue has the shortest a device can be set to and a relay's typical time: the distance rests on both.
        for (kind, note) in [("safety_device", "safety-device-fastest"), ("safety_relay", "safety-relay-typical")] {
            let part =
                named.get(&format!("parts.{kind}")).ok().and_then(|v| v.as_str()).filter(|name| !name.is_empty());
            part.into_iter().for_each(|name| base.note(note, name));
        }
    }
    if how.samples == 0 {
        return Ok(base);
    }
    // A stop counts the brakes' delay, so its bounds count too.
    let cfg = match what {
        Study::Safety | Study::Stop(_) => stop::with_brake_delay(entry, &cfg)?.0,
        _ => cfg,
    };
    // The worst case is searched for once; the samples only stop as they are.
    banded(base, &cfg, how.samples, how.seed, |cfg| one(cfg, false))
}

/// The keys of one table.
pub fn keys_of(table: &str) -> impl Iterator<Item = String> {
    keys().into_iter().filter(move |key| key.split('.').next() == Some(table))
}

/// The bounds of what is uncertain: the config's (`analysis::bounds`), and those of `practice.toml` for what the config
/// leaves to it.
pub fn bounds(cfg: &Config) -> Result<Vec<(String, f64, f64)>, ConfigError> {
    let mut all = crate::analysis::bounds(cfg)?;
    all.extend(crate::analysis::bounds(&DEFAULTS)?.into_iter().filter(|b| cfg.get(&b.0).is_err()));
    Ok(all)
}

/// Sets a value of `bounds`; one the config leaves to `practice.toml` is added.
pub fn set_bounded(cfg: &mut Config, path: &str, value: f64) -> Result<(), ConfigError> {
    if cfg.get(path).is_ok() {
        return crate::analysis::set_bounded(cfg, path, value);
    }
    crate::catalog::set_or_add(cfg, path, value)
}

/// `base`, a study of `cfg`, with the lowest and highest value of each row over it and `samples` runs of `study` with
/// everything uncertain somewhere between its bounds at once (`analysis::sampled`, the sampling of the verdicts' bands).
/// A row passes only if it does in every run. What `base` does not have is left out.
pub fn banded(
    base: Findings,
    cfg: &Config,
    samples: usize,
    seed: u64,
    study: impl Fn(&Config) -> Result<Findings, ConfigError> + Sync,
) -> Result<Findings, ConfigError> {
    let bounds = bounds(cfg)?;
    let changed = crate::analysis::sampled(&bounds, samples, seed);
    let runs = crate::analysis::on_all_cores(samples, |run| {
        let mut with = cfg.clone();
        for ((path, ..), value) in bounds.iter().zip(&changed[run]) {
            set_bounded(&mut with, path, *value)?;
        }
        study(&with)
    });
    let mut out = base;
    for run in runs {
        let run = run?;
        for row in &mut out.rows {
            let other = run.get(row.quantity, &row.of);
            if row.quantity == "stop_gearbox_peak" && other.and_then(|r| r.ok).is_none() {
                if row.ok == Some(true) {
                    row.ok = None;
                }
                let note = ("stop-gear-sample-missing", row.of.clone());
                if !out.notes.contains(&note) {
                    out.notes.push(note);
                }
            }
            let Some(other) = other else { continue };
            let [low, high] = row.band.unwrap_or([row.value; 2]);
            // A run without a number (a stop that did not end) has no band to give: it shows as the highest.
            let highest = if high.is_nan() || other.value.is_nan() { f64::NAN } else { high.max(other.value) };
            row.band = Some([low.min(other.value), highest]);
            if other.ok == Some(false) {
                row.ok = Some(false);
            }
        }
    }
    out.note("practice-banded", samples.to_string());
    Ok(out)
}

/// A number above 0.
pub fn positive(cfg: &Config, key: &str) -> Result<f64, ConfigError> {
    number(cfg, key, f64::MIN_POSITIVE)
}

/// One number for each of `n` motors: the key's list, or its one number for all.
pub fn per_motor(cfg: &Config, key: &str, n: usize, least: f64) -> Result<Vec<f64>, ConfigError> {
    let Some(list) = value(cfg, key)?.as_array().cloned() else { return Ok(vec![number(cfg, key, least)?; n]) };
    let numbers: Option<Vec<f64>> =
        list.iter().map(|v| v.as_float().or(v.as_integer().map(|i| i as f64)).filter(|v| *v >= least)).collect();
    numbers.filter(|l| l.len() == n).ok_or_else(|| ConfigError::Invalid(key.into()))
}

/// One of `choices`, by its place.
pub fn choice(cfg: &Config, key: &str, choices: &[&str]) -> Result<usize, ConfigError> {
    let v = value(cfg, key)?;
    v.as_str().and_then(|v| choices.iter().position(|c| *c == v)).ok_or_else(|| ConfigError::Invalid(key.into()))
}

pub fn switch(cfg: &Config, key: &str) -> Result<bool, ConfigError> {
    value(cfg, key)?.as_bool().ok_or_else(|| ConfigError::Invalid(key.into()))
}

/// Sets `motor.<key>` of one motor: the shared value on a machine with one motor, else in the motor's own table.
pub(crate) fn set_motor_value(cfg: &mut Config, motors: usize, id: &str, key: &str, v: f64) -> Result<(), ConfigError> {
    let path = if motors == 1 || id.is_empty() { format!("motor.{key}") } else { format!("motor.{id}.{key}") };
    crate::catalog::set_or_add(cfg, &path, v)
}

/// What a key that is a word may be.
pub fn choices(key: &str) -> &'static [&'static str] {
    match key {
        "tolerances.class" => &crate::tolerances::CLASSES,
        "tolerances.distribution" => &crate::tolerances::DISTRIBUTIONS,
        "safety.device" => &crate::safety::DEVICES,
        "safety.edition" => &crate::safety::EDITIONS,
        "stop_function.severity" => &["S1", "S2"],
        "stop_function.exposure" => &["F1", "F2"],
        "stop_function.avoidance" => &["P1", "P2"],
        "stop_input.category" | "stop_logic.category" | "stop_output.category" => &crate::performance::CATEGORIES,
        "wiring.method" => &crate::electrics::METHODS,
        "supply_24v.protection" => &crate::networks::PROTECTIONS,
        "body_contact.mass" => &crate::contact::MASSES,
        "cabinet.placement" => &crate::electrics::PLACEMENTS,
        _ => &[],
    }
}

/// A choice as people read it: its own text where it is a word, "B1" as it is.
pub fn choice_text(tr: &sim_core::Translations, choice: &str) -> String {
    let key = format!("practice-choice-{choice}");
    if tr.has(&key) { tr.tr(&key).to_string() } else { choice.to_string() }
}

/// What a row is of: a choice or a part of the safety function, with what follows it ("input PL d"), else as it is.
pub fn of_text(tr: &sim_core::Translations, of: &str) -> String {
    let (word, rest) = of.split_at(of.find(' ').unwrap_or(of.len()));
    choice_text(tr, word) + rest
}

/// Every key, for the forms and the key check.
pub fn keys() -> Vec<String> {
    DEFAULTS.leaves().into_iter().map(|(key, _)| key).filter(|k| k.contains('.')).collect()
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_config_may_set_every_practice_key() {
        for key in super::keys() {
            let table = key.split('.').next().unwrap();
            for wanted in [table, &key] {
                assert!(crate::analysis::RATINGS_BEYOND_DEFAULT.contains(&wanted), "{wanted}");
            }
        }
    }
}
