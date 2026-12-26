//! Cross-machine invariants at catalogue resolution. Component builders
//! enforce their own constitutive constraints. Published calibration ranges
//! can be narrower and must survive overrides and sensitivity runs.
use sim_core::{Config, ConfigError};

pub fn check(cfg: &Config) -> Result<(), ConfigError> {
    fn valid(key: &str, x: f64) -> bool {
        if !x.is_finite() {
            return false;
        }
        match key {
            "efficiency" | "line_module_efficiency" | "pump_efficiency" | "screw_efficiency" => x > 0. && x <= 1.,
            "drive_chip_share"
            | "drive_sink_share"
            | "entrained_air_share"
            | "forearm_elbow_share"
            | "rod_carriage_share"
            | "platform_share"
            | "gearbox_viscous_loss_share"
            | "emissivity"
            | "restitution" => (0.0..=1.0).contains(&x),
            "poisson_ratio" => x > -1. && x < 0.5,
            "friction_coefficient"
            | "floor_friction_coefficient"
            | "guide_friction_coefficient"
            | "hook_block_friction_coefficient"
            | "rolling_coefficient" => x >= 0.,
            "friction_stiction_ratio" => x >= 1.,
            _ => true,
        }
    }
    fn walk(key: &str, value: &toml::Value) -> Result<(), String> {
        use toml::Value;
        match value {
            Value::Table(t) => t.iter().try_for_each(|(k, v)| walk(k, v).map_err(|p| format!("{key}.{p}"))),
            // The editable key of a numeric vector is the entire vector (Config::f64s).
            // An array of tables needs the occurrence as well to identify the field.
            Value::Array(a) => a.iter().enumerate().try_for_each(|(i, v)| {
                walk(key, v).map_err(|p| if v.is_table() { format!("{key}[{i}]{}", &p[key.len()..]) } else { p })
            }),
            Value::Float(x) if !valid(key, *x) => Err(key.into()),
            Value::Integer(x) if !valid(key, *x as f64) => Err(key.into()),
            _ => Ok(()),
        }
    }
    for (key, value) in cfg.table() {
        if key != "bounds" {
            walk(key, value).map_err(ConfigError::Invalid)?;
        }
    }
    if let Ok(rows) = cfg.get("validity") {
        let invalid = || ConfigError::Invalid("validity".into());
        for row in rows.as_array().ok_or_else(invalid)? {
            let text =
                |k: &str| row.get(k).and_then(toml::Value::as_str).filter(|s| !s.trim().is_empty()).ok_or_else(invalid);
            let number = |k: &str| {
                row.get(k)
                    .and_then(|v| v.as_float().or_else(|| v.as_integer().map(|n| n as f64)))
                    .filter(|x| x.is_finite())
                    .ok_or_else(invalid)
            };
            let (path, min, max) = (text("path")?, number("min")?, number("max")?);
            text("source")?;
            if row.as_table().is_none_or(|t| t.len() != 4) || min > max || path.starts_with("bounds.") {
                return Err(invalid());
            }
            if !(min..=max).contains(&cfg.f64(path)?) {
                return Err(ConfigError::Invalid(path.into()));
            }
        }
    }
    Ok(())
}
