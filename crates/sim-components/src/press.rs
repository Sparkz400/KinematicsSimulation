//! Pressing: a workpiece the tool pushes on (`[contact]`), a fixed stop driven to at a limited torque, and a force held
//! by an outer loop on the drives' speed (`[force_control]`).
//!
//! The workpiece is a face on one axis: from `position_m` on it pushes back by its stiffness or its force-travel curve,
//! and its damping. The simulation gives that push to the machine as it does an obstacle's (`Sim::pushes`).
//!
//! A segment of the cycle ends at the stop with `until = "contact"`: the axes run to the target at a torque limited to
//! `torque_limit` (a share of the peak torque, about what holds the weight), and the segment is over once the tool lags
//! its setpoint by more than `contact_error_m` and stands (`STILL_S`).
//!
//! With `press` a segment presses after it has arrived: v = K_f (F_set - F), at most the approach speed, integrated to
//! the position setpoint, so the drives' own loops stay as they are. Against a stiffness k the force follows as a first
//! order lag, T = 1 / (K_f k), as long as the servo is far stiffer; every dead time on the way, and a servo that itself
//! gives under a force that changes quickly, bring it nearer to swinging (`margin_deg`).

use sim_core::testkit::Noise;
use sim_core::{Config, ConfigError, Machine};
use std::collections::VecDeque;

type Result<T> = std::result::Result<T, ConfigError>;

/// How long an axis has to have stood at a stop before the drive reports it, s, and the share of the segment's
/// `contact_error_m` it may still move meanwhile. [estimate] the S120's monitoring window is a parameter of the drive.
const STILL_S: f64 = 0.01;
const STILL_SHARE: f64 = 0.1;

/// The workpiece of `[contact]`.
#[derive(Debug, Clone, PartialEq)]
pub struct Workpiece {
    /// The axis it stands on, and which way the tool moves into it, 1 or -1.
    pub axis: usize,
    pub direction: f64,
    /// Where its face is on that axis, m.
    pub position: f64,
    pub stiffness: f64,
    pub damping: f64,
    /// Force over travel into it, from (0, 0); empty: `stiffness`.
    pub curve: Vec<[f64; 2]>,
}

/// A row of numbers of a config.
fn pair(v: &toml::Value) -> Option<[f64; 2]> {
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
    let row: Vec<f64> = v.as_array()?.iter().filter_map(number).collect();
    row.try_into().ok()
}

impl Workpiece {
    /// `None` without `[contact]`.
    pub fn from_config(cfg: &Config, machine: &dyn Machine) -> Result<Option<Self>> {
        if cfg.get("contact").is_err() {
            return Ok(None);
        }
        let bad = |key: &str| ConfigError::Invalid(format!("contact.{key}"));
        let name = cfg.get("contact.axis")?.as_str().ok_or_else(|| bad("axis"))?;
        let axis = machine.axes().iter().position(|a| a.id == name && a.unit == "m").ok_or_else(|| bad("axis"))?;
        let direction = cfg.f64("contact.direction")?;
        if direction.abs() != 1.0 {
            return Err(bad("direction"));
        }
        let mut curve = Vec::new();
        if cfg.get("contact.curve").is_ok() {
            curve = cfg
                .array("contact.curve")?
                .iter()
                .map(|v| pair(v).filter(|p| p.iter().all(|x| x.is_finite() && *x > 0.0)))
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| bad("curve"))?;
            // Rising in both: the force of a deeper travel is one number, and no less.
            if curve.is_empty() || curve.windows(2).any(|w| w[1][0] <= w[0][0] || w[1][1] < w[0][1]) {
                return Err(bad("curve"));
            }
        }
        // With a curve the stiffness is the curve's.
        let stiffness = if curve.is_empty() { cfg.positive("contact.stiffness_n_per_m")? } else { 0.0 };
        let damping = cfg.non_negative("contact.damping_ns_per_m")?;
        Ok(Some(Self { axis, direction, position: cfg.f64("contact.position_m")?, stiffness, damping, curve }))
    }

    /// What it pushes back with `depth` into it (above 0), without the damping, N; beyond the curve's last point along
    /// its last line.
    pub fn spring(&self, depth: f64) -> f64 {
        if self.curve.is_empty() { self.stiffness * depth } else { along(&self.curve, depth) }
    }

    /// The most the force can rise per metre, N/m.
    pub fn steepest(&self) -> f64 {
        if self.curve.is_empty() {
            return self.stiffness;
        }
        slopes(&self.curve).fold(0.0, f64::max)
    }
}

fn slopes(curve: &[[f64; 2]]) -> impl Iterator<Item = f64> + '_ {
    std::iter::once([0.0, 0.0]).chain(curve.iter().copied()).zip(curve).map(|(a, b)| (b[1] - a[1]) / (b[0] - a[0]))
}

/// The force of a force-travel curve from (0, 0) at `depth`.
pub(crate) fn along(curve: &[[f64; 2]], depth: f64) -> f64 {
    let k = curve.iter().position(|p| depth <= p[0]).unwrap_or(curve.len() - 1);
    let a = if k == 0 { [0.0, 0.0] } else { curve[k - 1] };
    a[1] + (curve[k][1] - a[1]) / (curve[k][0] - a[0]) * (depth - a[0])
}

/// Where the force control reads its force.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Source {
    /// A force sensor at the tool: `delay` seconds late, with noise of the standard deviation `noise` N.
    Sensor { delay: f64, noise: f64 },
    /// The motors' torque less what holds the weight, through the kinematics: with the friction's error.
    Current,
}

/// `[force_control]`, with the axis and the direction of the `[contact]` it presses on.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ForceControl {
    pub axis: usize,
    pub direction: f64,
    /// K_f, m/s per N.
    pub gain: f64,
    pub source: Source,
    /// How near the force has to come for the hold to begin, and to be held to, N.
    pub tolerance: f64,
    /// The stiffest the workpiece may be, N/m: the high end of its `[bounds]` where it has some.
    pub stiffest: f64,
}

impl ForceControl {
    /// `None` without `[force_control]`, which needs a `[contact]`.
    pub fn from_config(cfg: &Config, workpiece: Option<&Workpiece>) -> Result<Option<Self>> {
        if cfg.get("force_control").is_err() {
            return Ok(None);
        }
        let on = workpiece.ok_or_else(|| ConfigError::Missing("contact".into()))?;
        let source = match cfg.get("force_control.source")?.as_str() {
            Some("sensor") => Source::Sensor {
                delay: cfg.non_negative("force_control.sensor_delay_s")?,
                noise: cfg.non_negative("force_control.sensor_noise_n")?,
            },
            Some("current") => Source::Current,
            _ => return Err(ConfigError::Invalid("force_control.source".into())),
        };
        let highest = crate::analysis::bounds(cfg)?
            .into_iter()
            .filter(|(path, ..)| path == "contact.stiffness_n_per_m" && on.curve.is_empty())
            .map(|(.., high)| high)
            .fold(on.steepest(), f64::max);
        Ok(Some(Self {
            axis: on.axis,
            direction: on.direction,
            gain: cfg.positive("force_control.gain_m_per_ns")?,
            source,
            tolerance: cfg.positive("force_control.tolerance_n")?,
            stiffest: highest,
        }))
    }
}

/// The phase margin of the force loop in degrees. The loop is L = K_f e^(-j w T) / (j w C): the speed integrated to a way,
/// and the way pressed against everything that gives, one after the other, at the angular frequency w: `gives(w)`, m/N as
/// a complex number (the workpiece 1 / k, the drive trains, and the servo, which is soft under a force that changes
/// quickly). Where |L| is 1 the margin is 90 deg - w T - arg C; at 0 the force swings on for good.
pub fn margin_deg(gain: f64, dead_time: f64, gives: impl Fn(f64) -> [f64; 2]) -> f64 {
    let over = |w: f64| {
        let [re, im] = gives(w);
        gain / (w * re.hypot(im)) >= 1.0
    };
    // The highest crossover, by steps of 2 % from far above any drive's, then halved.
    let mut high = 1e5;
    while high > 1e-3 && !over(high) {
        high /= 1.02;
    }
    let mut low = high;
    high *= 1.02;
    for _ in 0..40 {
        let middle = 0.5 * (low + high);
        if over(middle) { low = middle } else { high = middle }
    }
    let [re, im] = gives(low);
    90.0 - (low * dead_time + im.atan2(re)).to_degrees()
}

/// How far the position loop, a P of `kv` on a PI of `kp` and `ki`, with the inertia `inertia` at the motor (kg m^2),
/// gives way per N m at the angular frequency `w`: 1 / ((kp + ki / jw) (kv + jw) - J w^2), rad/(N m).
pub fn servo_gives([kv, kp, ki]: [f64; 3], inertia: f64, w: f64) -> [f64; 2] {
    let (re, im) = (kp * kv + ki - inertia * w * w, kp * w - ki * kv / w);
    let size = re * re + im * im;
    [re / size, -im / size]
}

/// A segment's `press`: the force, the speed it is approached with, the most the setpoint may go on from the target,
/// and how long the force is held once it is there.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Order {
    pub force: f64,
    pub approach: f64,
    pub max_travel: f64,
    pub hold: f64,
}

/// A segment's `torque_limit`, and `contact_error_m` with `until = "contact"`.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stop {
    pub torque_limit: f64,
    pub contact_error: Option<f64>,
}

impl Order {
    /// The `press` of segment `i`; a wrong key is named with its segment.
    pub fn of(segment: &toml::Value, i: usize) -> Result<Option<Self>> {
        let Some(press) = segment.get("press") else { return Ok(None) };
        let bad = |key: &str| ConfigError::Invalid(format!("cycle.segment[{i}].press{key}"));
        let table = press.as_table().ok_or_else(|| bad(""))?;
        let keys = ["force_n", "approach_m_s", "max_travel_m", "hold_s"];
        if let Some(key) = table.keys().find(|k| !keys.contains(&k.as_str())) {
            return Err(ConfigError::Unknown(format!("cycle.segment[{i}].press.{key}")));
        }
        let number = |key: &str, least: f64| {
            table
                .get(key)
                .and_then(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)))
                .filter(|v| v.is_finite() && *v >= least)
                .ok_or_else(|| bad(&format!(".{key}")))
        };
        let least = f64::MIN_POSITIVE;
        Ok(Some(Self {
            force: number("force_n", least)?,
            approach: number("approach_m_s", least)?,
            max_travel: number("max_travel_m", least)?,
            hold: number("hold_s", 0.0)?,
        }))
    }
}

impl Stop {
    /// The torque limit and the stop of segment `i`.
    pub fn of(segment: &toml::Value, i: usize) -> Result<Option<Self>> {
        let bad = |key: &str| ConfigError::Invalid(format!("cycle.segment[{i}].{key}"));
        let number = |key: &str| match segment.get(key) {
            None => Ok(None),
            Some(v) => v
                .as_float()
                .or_else(|| v.as_integer().map(|i| i as f64))
                .filter(|v| v.is_finite() && *v > 0.0)
                .map(Some)
                .ok_or_else(|| bad(key)),
        };
        let (limit, error) = (number("torque_limit")?, number("contact_error_m")?);
        let until = match segment.get("until") {
            None => false,
            Some(v) if v.as_str() == Some("contact") => true,
            Some(_) => return Err(bad("until")),
        };
        // Either alone would do nothing, or something else than it says.
        if until && error.is_none() || !until && error.is_some() {
            return Err(bad("contact_error_m"));
        }
        if limit.is_some_and(|l| l > 1.0) || until && limit.is_none() {
            return Err(bad("torque_limit"));
        }
        Ok(limit.map(|torque_limit| Self { torque_limit, contact_error: error }))
    }
}

/// What a segment's pressing, or its drive to a stop, came to on its last pass.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pressed {
    pub segment: usize,
    /// The force asked for, N; `None` for a stop.
    pub force: Option<f64>,
    /// The force on the workpiece at the end, and the most on the way, N.
    pub end: f64,
    pub peak: f64,
    /// How far the setpoint went for it, and the most it might, m.
    pub travel: f64,
    pub max_travel: f64,
    /// Whether the force, or the stop, was found.
    pub found: bool,
}

/// What the controller keeps while it presses.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct State {
    /// The sensor's readings on their way, newest last.
    late: VecDeque<f64>,
    noise: Option<Noise>,
    /// The force on the workpiece over the last base step, N (`Sim`), and the most since the segment began to press.
    force: f64,
    peak: f64,
    /// Where the tool last moved from, and for how long it has not, s.
    stood: (Vec<f64>, f64),
}

impl State {
    /// The force on the workpiece at the end of a base step, N.
    pub fn felt(&mut self, force: f64) {
        self.force = force;
        self.peak = self.peak.max(force);
    }

    /// A segment starts to press, or to look for its stop.
    pub fn begin(&mut self) {
        (self.peak, self.stood) = (self.force, (Vec::new(), 0.0));
    }

    /// The last force and the most since `begin`, N.
    pub fn forces(&self) -> [f64; 2] {
        [self.force, self.peak]
    }

    /// What a sensor says now, a reading taken every `cycle` seconds; asked once a cycle.
    pub fn sensed(&mut self, delay: f64, noise: f64, cycle: f64) -> f64 {
        let wave = if noise > 0.0 { noise * self.noise.get_or_insert(Noise(1)).next() } else { 0.0 };
        self.late.push_back(self.force + wave);
        while self.late.len() > (delay / cycle).round() as usize + 1 {
            self.late.pop_front();
        }
        self.late[0]
    }

    /// Whether the tool, now at `at`, stands at a stop: off its setpoint by more than `error` on an axis, and not moved
    /// for `STILL_S`. Asked every `cycle` seconds.
    pub fn stands(&mut self, at: &[f64], off: &[f64], error: f64, cycle: f64) -> bool {
        let (from, time) = &mut self.stood;
        if from.len() != at.len() || from.iter().zip(at).any(|(a, b)| (a - b).abs() > STILL_SHARE * error) {
            (*from, *time) = (at.to_vec(), 0.0);
        } else {
            *time += cycle;
        }
        *time >= STILL_S && off.iter().any(|e| e.abs() > error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// K_f 2e-5 m/(N s) on 1e6 N/m crosses over at 20 rad/s; 4 ms turn 20 * 0.004 = 0.08 rad = 4.58 deg of the
    /// integrator's 90, which leaves 85.4 deg. The margin is gone at pi/2 / 20 = 78.5 ms.
    #[test]
    fn the_force_loops_margin_is_what_the_dead_time_leaves() {
        let workpiece = |_| [1e-6, 0.0];
        assert!((margin_deg(2e-5, 4e-3, workpiece) - 85.416).abs() < 1e-3);
        assert!(margin_deg(2e-5, std::f64::consts::FRAC_PI_2 / 20.0, workpiece).abs() < 1e-6);
    }

    /// (kp + ki / jw)(kv + jw) at kp 0.1, ki 8, kv 50, w 20: (0.1 - 0.4j)(50 + 20j) = 13 - 18j N m/rad, of the size
    /// 22.2: a servo with a P alone would hold with 5.4 N m/rad; this one gives 0.045 rad per N m.
    #[test]
    fn a_servo_gives_way_as_its_loops_let_it() {
        let [re, im] = servo_gives([50.0, 0.1, 8.0], 0.0, 20.0);
        assert!((re - 13.0 / 493.0).abs() < 1e-12 && (im - 18.0 / 493.0).abs() < 1e-12, "{re} {im}");
        // 0.0325 kg m^2 at 20 rad/s take 13 N m/rad off: what is left turns by a quarter.
        let [re, im] = servo_gives([50.0, 0.1, 8.0], 0.0325, 20.0);
        assert!(re.abs() < 1e-12 && (im - 1.0 / 18.0).abs() < 1e-12, "{re} {im}");
    }

    /// 1 mm to 100 N, then 2 mm to 500 N: 50 N at 0.5 mm, 300 N at 1.5 mm, 900 N at 3 mm (4e5 N/m on), steepest 4e5 N/m.
    #[test]
    fn a_curve_is_read_along_its_lines() {
        let w = Workpiece {
            axis: 0,
            direction: 1.0,
            position: 0.0,
            stiffness: 0.0,
            damping: 0.0,
            curve: vec![[1e-3, 100.0], [2e-3, 500.0]],
        };
        for (depth, force) in [(0.5e-3, 50.0), (1.5e-3, 300.0), (3e-3, 900.0)] {
            assert!((w.spring(depth) - force).abs() < 1e-9, "{depth}: {}", w.spring(depth));
        }
        assert!((w.steepest() - 4e5).abs() < 1e-6);
    }

    /// A sensor 2 cycles late says what was 2 cycles ago.
    #[test]
    fn a_sensor_is_late_by_its_delay() {
        let mut s = State::default();
        let read: Vec<f64> = (1..=5)
            .map(|k| {
                s.felt(k as f64);
                s.sensed(2e-3, 0.0, 1e-3)
            })
            .collect();
        assert_eq!(read, [1.0, 1.0, 1.0, 2.0, 3.0]);
    }
}
