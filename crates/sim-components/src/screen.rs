//! A cycle judged without simulating it: the machine rigid and without loss, its motors' torques and speeds along the
//! planned ways. Thousands of variants a second, to say which are worth a simulation.
//!
//! It only sorts. What it leaves out decides the borderline cases (friction, the twist of the trains, settling), so
//! nothing is refused for its torques here; only a pose that cannot be reached at all is (`Err`), which is geometry.

use crate::control::CyclePlan;
use sim_core::{Config, ConfigError, Machine};

/// How many places along a way are looked at.
const SAMPLES: usize = 16;

/// What a cycle asks of a rigid machine.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Screen {
    /// The time of a pass at the axis limits, s.
    pub time: f64,
    /// Per motor: the RMS torque over the continuous one, the highest torque over the peak one, the highest speed over
    /// the highest allowed.
    pub rms: Vec<f64>,
    pub peak: Vec<f64>,
    pub speed: Vec<f64>,
    /// The mechanical work the motors put in over a pass, braking not counted back, J.
    pub work: f64,
    /// The highest condition number along the ways, where the machine has one.
    pub condition: Option<f64>,
}

impl Screen {
    /// The highest of the motors' shares: what limits the machine first.
    pub fn strain(&self) -> f64 {
        self.rms.iter().chain(&self.peak).chain(&self.speed).fold(0.0, |a: f64, b| a.max(*b))
    }
}

/// A config's cycle as rest-to-rest ways within the axis limits: via points taken as stops, a time-optimal timing as
/// the axis limits'. For sorting; the simulation runs the config as it is.
pub fn plain(cfg: &Config) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    let mut segments = Vec::new();
    for segment in cfg.array("cycle.segment")? {
        let mut own = toml::Table::new();
        for key in ["target", "dwell_s", "payload"] {
            if let Some(value) = segment.get(key) {
                own.insert(key.into(), value.clone());
            }
        }
        // The payload stays on or off along the way as the segment before left it.
        let carried = segments
            .last()
            .or(cfg.array("cycle.segment")?.last())
            .and_then(|s: &toml::Value| s.get("payload"))
            .cloned()
            .unwrap_or(toml::Value::Boolean(false));
        for via in segment.get("via").and_then(|v| v.as_array()).into_iter().flatten() {
            let mut stop = toml::Table::new();
            stop.insert("target".into(), via.clone());
            stop.insert("dwell_s".into(), toml::Value::Float(0.0));
            stop.insert("payload".into(), carried.clone());
            segments.push(toml::Value::Table(stop));
        }
        segments.push(toml::Value::Table(own));
    }
    out.set("cycle.segment", toml::Value::Array(segments))?;
    out.set_text("profile.cycle_timing = \"axis_limits\"")?;
    Ok(out)
}

/// The cycle of `cfg` (its parts put in) on `machine`, built from it. `Err` names what cannot be reached, or
/// "error-config-invalid" where the cycle is not one of ways and rests (a cam, a belt, a path).
pub fn screen(machine: &mut dyn Machine, cfg: &Config) -> Result<Screen, &'static str> {
    let config = |e: ConfigError| e.key();
    let plan = CyclePlan::of(&plain(cfg).map_err(config)?, machine).map_err(config)?.ok_or("error-config-invalid")?;
    let ids: Vec<String> = machine.motors().iter().map(|m| m.id.to_string()).collect();
    let mut limits = Vec::new();
    for id in &ids {
        let own = crate::catalog::motor_config(cfg, id).map_err(config)?;
        let of = |key: &str| own.f64(key).ok().filter(|v| *v > 0.0).unwrap_or(f64::INFINITY);
        limits.push([of("drive.rated_torque_nm"), of("drive.peak_torque_nm"), of("drive.max_speed_rad_s")]);
    }
    let (motors, axes) = (ids.len(), machine.axes().len());
    let mut out = Screen { peak: vec![0.0; motors], speed: vec![0.0; motors], ..Screen::default() };
    let mut squares = vec![0.0; motors];
    let (mut pos, mut vel, mut acc) = (vec![0.0; axes], vec![0.0; axes], vec![0.0; axes]);
    let (mut torque, mut ahead, mut behind) = (vec![0.0; motors], vec![0.0; motors], vec![0.0; motors]);
    for leg in plan.legs() {
        let duration = leg.mv.duration();
        machine.set_payload_attached(leg.carried);
        let step = duration / SAMPLES as f64;
        for k in 0..SAMPLES {
            leg.mv.at((k as f64 + 0.5) * step, &mut pos, &mut vel, &mut acc);
            if let Some(why) = machine.unreachable(&pos, 1e-9) {
                return Err(why);
            }
            if let Some(c) = machine.condition(&pos) {
                out.condition = Some(out.condition.map_or(c, |o: f64| o.max(c)));
            }
            machine.feedforward_torque_moving(&pos, &vel, &acc, &mut torque);
            // The motors' speeds from the kinematics, over a tenth of a millisecond.
            let near = |sign: f64| pos.iter().zip(&vel).map(|(p, v)| p + sign * 5e-5 * v).collect::<Vec<f64>>();
            machine.inverse(&near(1.0), &mut ahead);
            machine.inverse(&near(-1.0), &mut behind);
            for m in 0..motors {
                let speed = (ahead[m] - behind[m]) / 1e-4;
                if !(torque[m].is_finite() && speed.is_finite()) {
                    return Err("error-pose-out-of-reach");
                }
                squares[m] += torque[m] * torque[m] * step;
                out.peak[m] = out.peak[m].max(torque[m].abs() / limits[m][1]);
                out.speed[m] = out.speed[m].max(speed.abs() / limits[m][2]);
                out.work += (torque[m] * speed).max(0.0) * step;
            }
        }
        if leg.rest > 0.0 {
            machine.set_payload_attached(leg.payload);
            machine.feedforward_torque(&leg.to, &vec![0.0; axes], &mut torque);
            for (sum, t) in squares.iter_mut().zip(&torque) {
                *sum += t * t * leg.rest;
            }
        }
    }
    out.time = plan.time(1.0);
    out.rms = squares.iter().zip(&limits).map(|(s, l)| (s / out.time).sqrt() / l[0]).collect();
    Ok(out)
}
