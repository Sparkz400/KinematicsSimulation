//! A machine in another size: its dimensions changed together with what hangs on them. In the configs an arm's length,
//! mass, inertia and stiffness are values of their own, so that each can be a measured one; changing the length alone gives
//! a longer arm that weighs and bends as the short one. `resize` changes the length by the machine's own laws of size
//! (`MachineEntry::design`, a `design.toml` in its crate) and retunes the velocity loop as for a part put in.

use crate::catalog::{retuned, set};
use sim_core::{Config, ConfigError, MachineEntry};

/// A dimension of a machine a design may change.
#[derive(Debug, Clone, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Dimension {
    /// Its config value.
    pub key: String,
    /// The range a design may take it over.
    pub min: f64,
    pub max: f64,
    #[serde(default)]
    pub scales: Vec<Scale>,
}

/// A config value that hangs on a dimension: multiplied by `1 - share + share r^power`, r the dimension's new over its
/// old value, `share` the part of the value that follows it.
#[derive(Debug, Clone, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scale {
    pub key: String,
    pub power: f64,
    #[serde(default = "whole")]
    pub share: f64,
}

fn whole() -> f64 {
    1.0
}

/// A value of the machine's working range that a machine of another size has in proportion: times the sum of the
/// dimensions `with` after over before. Only a design changes it (`sized`); a machine resized for the task it has keeps
/// its range.
#[derive(Debug, Clone, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Range {
    pub key: String,
    pub with: Vec<String>,
}

/// A mass of the machine's own structure, `count` of them: what a design weighs beside its bought parts. One per metre
/// goes `times` the length it names.
#[derive(Debug, Clone, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Weight {
    pub key: String,
    pub times: Option<String>,
    pub count: f64,
}

/// A length made of others (a belt section of its free spans, `of`, each as often as it is named): worked out again where
/// one of them changed.
#[derive(Debug, Clone, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sum {
    pub key: String,
    pub of: Vec<String>,
}

/// A machine's `design.toml`.
#[derive(Debug, Clone, Default, serde::Deserialize)]
struct Laws {
    #[serde(default)]
    dimension: Vec<Dimension>,
    #[serde(default)]
    sum: Vec<Sum>,
    #[serde(default)]
    range: Vec<Range>,
    #[serde(default)]
    weight: Vec<Weight>,
}

/// The laws of size a machine file brings (its `[design]`), as the text a `design.toml` has: refused where one names no
/// number of the config or the file's own size is not between a dimension's ends.
pub fn of_file(cfg: &Config) -> Result<String, ConfigError> {
    let Ok(table) = cfg.get("design") else { return Ok(String::new()) };
    let text = toml::to_string(table).map_err(|_| ConfigError::Invalid("design".into()))?;
    let laws: Laws = toml::from_str(&text)
        .map_err(|e| ConfigError::Part("error-design-laws", e.message().lines().next().unwrap_or("").into()))?;
    for (i, d) in laws.dimension.iter().enumerate() {
        let now = cfg.positive(&d.key)?;
        if !(d.min > 0.0 && d.min <= now && now <= d.max && d.max.is_finite()) {
            return Err(ConfigError::Invalid(format!("design.dimension[{i}]")));
        }
        d.scales.iter().try_for_each(|s| cfg.f64(&s.key).map(|_| ()))?;
    }
    for (i, s) in laws.sum.iter().enumerate() {
        let of = s.of.iter().map(|key| cfg.f64(key)).sum::<Result<f64, _>>()?;
        if !((of - cfg.f64(&s.key)?).abs() < 1e-9) {
            return Err(ConfigError::Invalid(format!("design.sum[{i}]")));
        }
    }
    let ranges = laws.range.iter().flat_map(|r| r.with.iter().chain([&r.key]));
    let weights = laws.weight.iter().flat_map(|w| w.times.iter().chain([&w.key]));
    ranges.chain(weights).try_for_each(|key| cfg.f64(key).map(|_| ()))?;
    Ok(text)
}

fn laws(entry: &MachineEntry) -> Laws {
    toml::from_str(entry.design).expect("a machine's design.toml reads")
}

/// The dimensions of a machine; none where it brings no laws of size.
pub fn dimensions(entry: &MachineEntry) -> Vec<Dimension> {
    laws(entry).dimension
}

/// What the machine's own structure weighs in `cfg`, kg: the masses its laws name. `None` where it names none.
pub fn structure_mass(entry: &MachineEntry, cfg: &Config) -> Option<f64> {
    let weights = laws(entry).weight;
    let mass = |w: &Weight| {
        let length = w.times.as_ref().map_or(Some(1.0), |key| cfg.f64(key).ok())?;
        Some(cfg.f64(&w.key).ok()? * length * w.count)
    };
    (!weights.is_empty()).then(|| weights.iter().filter_map(mass).sum())
}

/// `scaled` with the working range in proportion, as a design wants it. Nothing retuned: `retuned_for` does that.
pub fn sized(entry: &MachineEntry, cfg: &Config, values: &[(String, f64)]) -> Result<Config, ConfigError> {
    let mut out = scaled(entry, cfg, values)?;
    for range in laws(entry).range {
        let sum = |c: &Config| range.with.iter().map(|key| c.f64(key)).sum::<Result<f64, _>>();
        let ratio = sum(&out)? / sum(cfg)?;
        if ratio != 1.0 {
            let value = out.f64(&range.key)? * ratio;
            set(&mut out, &range.key, value)?;
        }
    }
    Ok(out)
}

/// `cfg` (its parts put in, `catalog::resolve`) with the dimensions at `values`, everything that hangs on them by the
/// machine's laws, their `[bounds]` in proportion, the velocity gain retuned and the shaper's frequency moved with the
/// lowest resonance. The working range, the start and the cycle stay: they are the task's. Values the config already has
/// give it back unchanged.
///
/// Refused (`ConfigError::Part`): a key that is no dimension of the machine, with those it has; a value beyond the
/// dimension's range; a size in which the machine does not reach the middle of its working range.
pub fn resize(entry: &MachineEntry, cfg: &Config, values: &[(String, f64)]) -> Result<Config, ConfigError> {
    let out = scaled(entry, cfg, values)?;
    retuned_for(entry, cfg, out)
}

/// The dimensions at `values` and what hangs on them, nothing else.
fn scaled(entry: &MachineEntry, cfg: &Config, values: &[(String, f64)]) -> Result<Config, ConfigError> {
    let known = dimensions(entry);
    let mut out = cfg.clone();
    for (i, (key, value)) in values.iter().enumerate() {
        let Some(d) = known.iter().find(|d| d.key == *key) else {
            let names: Vec<&str> = known.iter().map(|d| d.key.as_str()).collect();
            return Err(ConfigError::Part("error-design-dimension", format!("{key} ({})", names.join(", "))));
        };
        if !(d.min..=d.max).contains(value) {
            return Err(ConfigError::Part("error-design-range", format!("{key} = {value} ({} … {})", d.min, d.max)));
        }
        // Of two values for one dimension the last counts: a law with a share does not undo itself step by step.
        if values[i + 1..].iter().any(|(later, _)| later == key) {
            continue;
        }
        let ratio = value / out.positive(key)?;
        set(&mut out, key, *value)?;
        for s in &d.scales {
            let scaled = out.f64(&s.key)? * (1.0 - s.share + s.share * ratio.powf(s.power));
            set(&mut out, &s.key, scaled)?;
        }
    }
    for s in laws(entry).sum {
        if s.of.iter().any(|key| out.f64(key) != cfg.f64(key)) {
            let sum = s.of.iter().map(|key| out.f64(key)).sum::<Result<f64, _>>()?;
            set(&mut out, &s.key, sum)?;
        }
    }
    Ok(out)
}

/// `out`, a machine of another size than `cfg`'s, with the velocity gain retuned and the shaper's frequency moved.
pub fn retuned_for(entry: &MachineEntry, cfg: &Config, mut out: Config) -> Result<Config, ConfigError> {
    if out == *cfg {
        return Ok(out);
    }
    let (before, after) = ((entry.build)(cfg)?, (entry.build)(&out)?);
    let pose = sim_core::testkit::mid_pose(after.as_ref());
    if let Some(why) = after.unreachable(&pose, 0.0) {
        return Err(ConfigError::Part(why, "[workspace]".into()));
    }
    retuned(entry, cfg, &mut out)?;
    if let (Some(old), Some(new)) = (before.resonance_hz(&pose), after.resonance_hz(&pose))
        && let Ok(shaper) = out.positive("profile.shaper_frequency_hz")
    {
        set(&mut out, "profile.shaper_frequency_hz", shaper * new / old)?;
    }
    Ok(out)
}
