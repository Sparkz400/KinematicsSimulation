//! `[[balancer]]`: reads the counterweights, gas springs and springs of a config (`sim_core::balance`, which has the
//! model) and puts them on a machine. Off without `effects.balancer = true`.

use sim_core::balance::{Balancer, Place};
use sim_core::{Config, ConfigError, Machine};

const G: f64 = 9.80665;

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Raw {
    axis: String,
    kind: String,
    #[serde(default)]
    carried_by: Vec<String>,
    mass_kg: Option<f64>,
    ratio: Option<f64>,
    force_n: Option<f64>,
    progression: Option<f64>,
    stiffness_n_m: Option<f64>,
    stroke_m: Option<f64>,
    friction_n: Option<f64>,
    temperature_c: Option<f64>,
    released_at_m: Option<f64>,
    lever_m: Option<f64>,
    level_rad: Option<f64>,
    anchor_m: Option<f64>,
    dead_centre_rad: Option<f64>,
    released_length_m: Option<f64>,
}

/// The config has balancers and they are switched on.
pub fn given(cfg: &Config) -> bool {
    cfg.get("effects.balancer").is_ok_and(|on| on.as_bool() == Some(true))
}

fn balancer(raw: Raw, n: usize, g: f64) -> Result<Balancer, ConfigError> {
    let key = |name: &str| format!("balancer[{n}].{name}");
    let need = |value: Option<f64>, name: &str| value.ok_or_else(|| ConfigError::Missing(key(name)));
    let check = |value: f64, ok: bool, name: &str| {
        if ok && value.is_finite() { Ok(value) } else { Err(ConfigError::Invalid(key(name))) }
    };
    let positive = |value: Option<f64>, name: &str| need(value, name).and_then(|v| check(v, v > 0.0, name));
    let or = |value: Option<f64>, default: f64, name: &str| {
        let v = value.unwrap_or(default);
        check(v, v >= 0.0, name)
    };
    let ratio = raw.ratio.unwrap_or(1.0);
    check(ratio, ratio != 0.0, "ratio")?;
    let gas = match raw.kind.as_str() {
        "counterweight" => {
            let mass = positive(raw.mass_kg, "mass_kg")?;
            let place = match raw.lever_m {
                Some(length) => Place::Lever {
                    length: check(length, length != 0.0, "lever_m")?,
                    level: check(need(raw.level_rad, "level_rad")?, true, "level_rad")?,
                },
                None => Place::Straight { ratio, released: 0.0 },
            };
            let (axis, carried_by) = (raw.axis, raw.carried_by);
            return Ok(Balancer {
                axis,
                carried_by,
                place,
                mass,
                force: mass * g,
                rate: 0.0,
                friction: or(raw.friction_n, 0.0, "friction_n")?,
                stroke: None,
            });
        }
        "gas_spring" => true,
        "spring" => false,
        _ => return Err(ConfigError::Invalid(key("kind"))),
    };
    if !raw.carried_by.is_empty() {
        // A spring's mass is left out, so there is nothing to carry.
        return Err(ConfigError::Invalid(key("carried_by")));
    }
    let stroke = raw.stroke_m.map(|v| check(v, v > 0.0, "stroke_m")).transpose()?;
    let (mut force, mut rate) = if gas {
        let force = positive(raw.force_n, "force_n")?;
        let progression = need(raw.progression, "progression").and_then(|v| check(v, v >= 1.0, "progression"))?;
        (force, force * (progression - 1.0) / positive(raw.stroke_m, "stroke_m")?)
    } else {
        (or(raw.force_n, 0.0, "force_n")?, positive(raw.stiffness_n_m, "stiffness_n_m")?)
    };
    if gas {
        // The gas's pressure goes with its absolute temperature (+0.34 % per K); makers give F1 at 20 degrees.
        let t = raw.temperature_c.unwrap_or(20.0);
        let factor = (check(t, t > -273.15, "temperature_c")? + 273.15) / 293.15;
        (force, rate) = (force * factor, rate * factor);
    }
    let place = match raw.lever_m {
        Some(_) => Place::Strut {
            lever: positive(raw.lever_m, "lever_m")?,
            anchor: positive(raw.anchor_m, "anchor_m")?,
            dead_centre: check(need(raw.dead_centre_rad, "dead_centre_rad")?, true, "dead_centre_rad")?,
            released: positive(raw.released_length_m, "released_length_m")?,
            pulls: !gas,
        },
        None => Place::Straight {
            ratio,
            released: check(need(raw.released_at_m, "released_at_m")?, true, "released_at_m")?,
        },
    };
    let friction = or(raw.friction_n, 0.0, "friction_n")?;
    Ok(Balancer { axis: raw.axis, carried_by: Vec::new(), place, mass: 0.0, force, rate, friction, stroke })
}

/// Puts the config's balancers on `machine`, which refuses those on an axis it does not have.
pub fn mount(cfg: &Config, machine: &mut dyn Machine) -> Result<(), ConfigError> {
    if !given(cfg) {
        return Ok(());
    }
    let g = if cfg.get("effects.gravity").is_ok() && !cfg.bool("effects.gravity")? { 0.0 } else { G };
    let raw: Vec<Raw> = crate::stand::list(cfg, "balancer")?;
    let items: Vec<Balancer> =
        raw.into_iter().enumerate().map(|(n, raw)| balancer(raw, n, g)).collect::<Result<_, _>>()?;
    machine.set_balance(items).map_err(ConfigError::Invalid)
}
