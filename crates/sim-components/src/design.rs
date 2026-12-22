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

/// The dimensions of a machine; none where it brings no laws of size.
pub fn dimensions(entry: &MachineEntry) -> Vec<Dimension> {
    #[derive(serde::Deserialize)]
    struct File {
        #[serde(default)]
        dimension: Vec<Dimension>,
    }
    toml::from_str::<File>(entry.design).expect("a machine's design.toml reads").dimension
}

/// `cfg` (its parts put in, `catalog::resolve`) with the dimensions at `values`, everything that hangs on them by the
/// machine's laws, their `[bounds]` in proportion, the velocity gain retuned and the shaper's frequency moved with the
/// lowest resonance. The working range, the start and the cycle stay: they are the task's. Values the config already has
/// give it back unchanged.
///
/// Refused (`ConfigError::Part`): a key that is no dimension of the machine, with those it has; a value beyond the
/// dimension's range; a size in which the machine does not reach the middle of its working range.
pub fn resize(entry: &MachineEntry, cfg: &Config, values: &[(String, f64)]) -> Result<Config, ConfigError> {
    let known = dimensions(entry);
    let mut out = cfg.clone();
    for (key, value) in values {
        let Some(d) = known.iter().find(|d| d.key == *key) else {
            let names: Vec<&str> = known.iter().map(|d| d.key.as_str()).collect();
            return Err(ConfigError::Part("error-design-dimension", format!("{key} ({})", names.join(", "))));
        };
        if !(d.min..=d.max).contains(value) {
            return Err(ConfigError::Part("error-design-range", format!("{key} = {value} ({} … {})", d.min, d.max)));
        }
        let ratio = value / out.positive(key)?;
        set(&mut out, key, *value)?;
        for s in &d.scales {
            let scaled = out.f64(&s.key)? * (1.0 - s.share + s.share * ratio.powf(s.power));
            set(&mut out, &s.key, scaled)?;
        }
    }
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
