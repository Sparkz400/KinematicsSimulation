//! The settings of `tolerances`, `safety` and `electrics`: a config's `[tolerances]`, `[safety]`, `[wiring]` and `[cabinet]`, and `practice.toml` for
//! what it leaves out.

use sim_core::{Config, ConfigError};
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
        "wiring.method" => &crate::electrics::METHODS,
        "cabinet.placement" => &crate::electrics::PLACEMENTS,
        _ => &[],
    }
}

/// A choice as people read it: its own text where it is a word, "B1" as it is.
pub fn choice_text(tr: &sim_core::Translations, choice: &str) -> String {
    let key = format!("practice-choice-{choice}");
    if tr.has(&key) { tr.tr(&key).to_string() } else { choice.to_string() }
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
