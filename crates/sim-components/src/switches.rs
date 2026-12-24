//! The reference and limit switches of a machine's axes and what the injected faults do to them. With a gantry, a SCARA in joint space or
//! any other machine whose axes go linearly with its motors a switch sits on the axis; on a parallel machine, whose poses do not, on the
//! motor's own travel (a delta's arm).

use crate::disturb;
use sim_core::{Config, ConfigError, Machine};

/// The parts' names before their axis or motor (`reference_switch.x`).
pub const PARTS: [&str; 2] = ["reference_switch", "limit_switch"];

/// The faults of one place's switches: the reference switch (or the zero mark of the encoder, which it opens the search for) and the limit
/// switches at both ends of the travel.
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SwitchFaults {
    /// The reference switch sits this far further on, in the switch's unit; it is pressed all the time; it never comes.
    pub reference_moved: f64,
    pub reference_stuck: bool,
    pub reference_lost: bool,
    /// The limit switches sit this much further in.
    pub limit_moved: f64,
    pub limit_stuck: bool,
    pub limit_lost: bool,
}

/// One axis's (or motor's) switches: the motor they stop, its way per unit of the switch's, the ends of the travel, where the first of them
/// is the reference, and how far beyond them the limit switches sit (`None`: the config has none).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
struct Switch {
    name: String,
    motor: usize,
    rate: f64,
    ends: [f64; 2],
    overtravel: Option<f64>,
}

#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Switches {
    by_motor: bool,
    switches: Vec<Switch>,
    pub faults: Vec<SwitchFaults>,
}

/// Whether the switches sit on the motors: the axes do not go linearly with them.
fn by_motor(machine: &dyn Machine) -> bool {
    // (Forward only: an arm's inverse remembers the solution it gave last.)
    let at = |angle: f64| {
        let mut pose = vec![0.0; machine.axes().len()];
        machine.forward(&vec![angle; machine.motors().len()], &mut pose);
        pose
    };
    let (low, third, high) = (at(0.0), at(0.3), at(0.9));
    let off = |i: usize| (third[i] - (2.0 * low[i] + high[i]) / 3.0).abs();
    // (A pose out of reach is not a number.)
    !(0..low.len()).all(|i| off(i) <= 1e-9 + 1e-7 * (high[i] - low[i]).abs())
}

/// The names of the places that have switches, axes or motors, each with its unit.
pub fn places(machine: &dyn Machine) -> Vec<(String, &'static str)> {
    if by_motor(machine) {
        let unit = |k| if machine.motor_linear(k) { "m" } else { "rad" };
        machine.motors().iter().enumerate().map(|(k, m)| (m.id.to_string(), unit(k))).collect()
    } else {
        machine.axes().iter().map(|a| (a.id.to_string(), if a.unit == "m" { "m" } else { "rad" })).collect()
    }
}

/// What a length or angle `size` at the switch is on the place's own coordinate: a motor's angle is its gearbox's output times the ratio.
fn on_place(cfg: &Config, machine: &dyn Machine, place: usize, size: f64) -> f64 {
    let rotary = by_motor(machine) && !machine.motor_linear(place);
    let ratio = || disturb::of_motor(cfg, "gearbox", machine.motors()[place].id, "ratio");
    size * if rotary { ratio().unwrap_or(1.0) } else { 1.0 }
}

/// The place `id` of `part` (`PARTS`) and what the fault `kind` moves its switch by at severity 1, on its own coordinate (0 for the others).
pub fn full(cfg: &Config, machine: &dyn Machine, part: &str, kind: &str) -> Result<f64, ConfigError> {
    let unknown = || ConfigError::Part("error-fault-unknown-part", part.to_string());
    let (table, id) = part.split_once('.').ok_or_else(unknown)?;
    let places = places(machine);
    let place = places.iter().position(|(p, _)| p == id).ok_or_else(unknown)?;
    let unit = places[place].1;
    if table == PARTS[1] && overtravel(cfg, unit)?.is_none() {
        return Err(ConfigError::Part("error-fault-needs-value", format!("limit_switch.overtravel_{unit}")));
    }
    if kind != "moved" {
        return Ok(0.0);
    }
    Ok(on_place(cfg, machine, place, crate::inject::law(cfg, &format!("{table}_moved_at_full_{unit}"))?))
}

fn overtravel(cfg: &Config, unit: &str) -> Result<Option<f64>, ConfigError> {
    let key = format!("limit_switch.overtravel_{unit}");
    cfg.get(&key).is_ok().then(|| cfg.non_negative(&key)).transpose()
}

impl Switches {
    /// Whether `cfg` has neither limit switches nor a fault of a switch.
    pub fn unused(cfg: &Config) -> bool {
        let named = |f: &toml::Value| {
            let part = f.get("part").and_then(toml::Value::as_str).unwrap_or_default();
            PARTS.iter().any(|p| part.starts_with(p))
        };
        cfg.get("limit_switch").is_err() && !cfg.array("fault").is_ok_and(|all| all.iter().any(named))
    }

    /// The switches of `machine`, which has to be one of its own (an arm's inverse remembers what it was asked last).
    pub fn from_config(cfg: &Config, machine: &dyn Machine) -> Result<Self, ConfigError> {
        let (by_motor, places) = (by_motor(machine), places(machine));
        let mut switches = Vec::new();
        let start = crate::sim::start_pose(cfg, machine)?;
        for (i, (name, unit)) in places.iter().enumerate() {
            let (motor, rate, ends) = if by_motor {
                (i, 1.0, motor_ends(machine, i, &start))
            } else {
                let axes = machine.axes();
                let angle = |share: f64| {
                    let end =
                        |j: usize| if j == i { axes[j].min + share * (axes[j].max - axes[j].min) } else { axes[j].min };
                    let pose: Vec<f64> = (0..axes.len()).map(end).collect();
                    let mut angle = vec![0.0; machine.motors().len()];
                    machine.inverse(&pose, &mut angle);
                    angle
                };
                let (low, high, ends) = (angle(0.0), angle(1.0), [axes[i].min, axes[i].max]);
                let rate = |k: usize| (high[k] - low[k]) / (ends[1] - ends[0]);
                let most = (0..low.len()).max_by(|&a, &b| rate(a).abs().total_cmp(&rate(b).abs())).unwrap_or(0);
                (most, rate(most), ends)
            };
            let beyond = overtravel(cfg, unit)?.map(|m| on_place(cfg, machine, i, m));
            switches.push(Switch { name: name.clone(), motor, rate, ends, overtravel: beyond });
        }
        Ok(Self { by_motor, faults: vec![Default::default(); switches.len()], switches })
    }

    /// Sets the fault `part`/`kind` to `severity` of its `full` effect; a break has no half and comes at 0.5.
    pub fn set(&mut self, part: &str, kind: &str, severity: f64, full: f64) -> bool {
        let Some((table, id)) = part.split_once('.').filter(|(table, _)| PARTS.contains(table)) else { return false };
        let place = self.switches.iter().position(|s| s.name == id);
        let Some(f) = place.and_then(|i| self.faults.get_mut(i)) else { return false };
        match (table == PARTS[0], kind) {
            (true, "moved") => f.reference_moved = severity * full,
            (true, "stuck") => f.reference_stuck = severity >= 0.5,
            (true, "lost") => f.reference_lost = severity >= 0.5,
            (false, "moved") => f.limit_moved = severity * full,
            (false, "stuck") => f.limit_stuck = severity >= 0.5,
            (false, "lost") => f.limit_lost = severity >= 0.5,
            _ => return false,
        }
        true
    }

    /// Whether a reference switch never comes, so that the drives are not released.
    pub fn never_homed(&self) -> bool {
        self.faults.iter().any(|f| f.reference_lost)
    }

    /// The axes homed with the motors at `angle` and the rigid machine at `pose`: what each motor's encoder then reads too much. A switch
    /// that sits further on is taken for the reference it is not, so every place is read that much short; one pressed all the time
    /// ends the search where it began, which is then taken for the reference.
    pub fn home(&self, machine: &dyn Machine, angle: &[f64], pose: &[f64]) -> Vec<f64> {
        let shift =
            |f: &SwitchFaults, s: &Switch, at: f64| if f.reference_stuck { s.ends[0] - at } else { -f.reference_moved };
        let each = |at: &[f64]| -> Vec<f64> {
            self.faults.iter().zip(&self.switches).zip(at).map(|((f, s), at)| shift(f, s, *at)).collect()
        };
        if self.switches.is_empty() {
            return vec![0.0; angle.len()];
        }
        if self.by_motor {
            return each(angle);
        }
        let moved: Vec<f64> = pose.iter().zip(each(pose)).map(|(x, by)| x + by).collect();
        let (mut here, mut there) = (vec![0.0; angle.len()], vec![0.0; angle.len()]);
        machine.inverse(pose, &mut here);
        machine.inverse(&moved, &mut there);
        there.iter().zip(here).map(|(a, b)| a - b).collect()
    }

    /// The motor whose axis has run onto a limit switch, and further out faster than `standing` gives for each motor: the machine at
    /// `pose` (where it is, not where the drives believe it) with its motors at `angle` and `speed`.
    pub fn limit(&self, pose: &[f64], angle: &[f64], speed: &[f64], standing: impl Fn(usize) -> f64) -> Option<usize> {
        let at = if self.by_motor { angle } else { pose };
        self.switches.iter().zip(&self.faults).zip(at).find_map(|((s, f), &x)| {
            let beyond = s.overtravel? - f.limit_moved;
            let outward = speed[s.motor] * s.rate.signum();
            let pressed = [x <= s.ends[0] - beyond && outward < 0.0, x >= s.ends[1] + beyond && outward > 0.0];
            let on_it = f.limit_stuck || pressed.contains(&true);
            (on_it && !f.limit_lost && outward.abs() > standing(s.motor)).then_some(s.motor)
        })
    }

    /// Whether both have the switches of one machine, or one has none: what a snapshot has to name no other axis or motor.
    pub fn same_places(&self, other: &Self) -> bool {
        let motors = |s: &Self| s.switches.iter().map(|s| (s.name.clone(), s.motor)).collect::<Vec<_>>();
        other.switches.is_empty() || (motors(self) == motors(other) && self.faults.len() == other.faults.len())
    }

    pub fn has_limits(&self) -> bool {
        self.switches.iter().any(|s| s.overtravel.is_some())
    }
}

/// The least and the greatest angle of motor `k` over the working range: its corners, the middles of its edges and faces and its own, as far
/// as the machine reaches them, and the pose `start`.
fn motor_ends(machine: &dyn Machine, k: usize, start: &[f64]) -> [f64; 2] {
    let axes = machine.axes();
    let angle = |pose: &[f64]| {
        let mut angle = vec![f64::NAN; machine.motors().len()];
        machine.inverse(pose, &mut angle);
        angle[k]
    };
    let from = angle(start);
    (0..3usize.pow(axes.len() as u32)).fold([from; 2], |[low, high], n| {
        let share = |i: usize| 0.5 * (n / 3usize.pow(i as u32) % 3) as f64;
        let pose: Vec<f64> = axes.iter().enumerate().map(|(i, a)| a.min + share(i) * (a.max - a.min)).collect();
        // (Out of reach it is not a number, which these leave out.)
        let at = angle(&pose);
        [low.min(at), high.max(at)]
    })
}
