//! A machine and its motion for other programs, by the file's ending (`file`): the rigid model for MuJoCo (`mjcf`) and ROS 2
//! (`ros`), and the cycle or path as a robot program (`robot`). `xlsx` writes tables as a workbook, `threemf` the drawn
//! bodies as a 3MF file (`cad::file` asks it).

mod mjcf;
mod robot;
mod ros;
pub mod threemf;
pub mod xlsx;

use crate::Sim;
use crate::rigid::M3;
use sim_core::model::{AxisJoint, Model};
use sim_core::{Config, ConfigError, MachineEntry, Translations};

/// The endings `file` takes.
pub const ENDINGS: [&str; 11] =
    [".3mf", ".xml", ".urdf", ".zip", ".yaml", ".yml", ".src", ".mod", ".nc", ".ngc", ".gcode"];

/// The machine, or its cycle (the config's `[path]` in its place), as the file `path` names: `None` for an ending that is
/// none of `ENDINGS`. A machine or a cycle the format cannot hold is refused with the reason.
pub fn file(
    path: &str,
    entry: &'static MachineEntry,
    cfg: &Config,
    tr: &Translations,
) -> Option<Result<Vec<u8>, ConfigError>> {
    let ending = std::path::Path::new(path).extension()?.to_str()?.to_ascii_lowercase();
    let stem = std::path::Path::new(path).file_stem()?.to_str()?;
    let text = |written: Result<String, ConfigError>| written.map(String::into_bytes);
    Some(match ending.as_str() {
        "3mf" => {
            crate::cad::drawn(entry, cfg, None).map(|scene| threemf::write(entry.id, &crate::cad::bodies(&scene.parts)))
        }
        "xml" => text(Rigid::of(entry, cfg).and_then(|r| mjcf::write(entry.id, &r))),
        "urdf" => text(Rigid::of(entry, cfg).and_then(|r| ros::urdf(entry.id, &r))),
        "zip" => Rigid::of(entry, cfg).and_then(|r| ros::package(entry.id, &r)),
        "yaml" | "yml" => text(ros::trajectory(entry, cfg)),
        "src" => text(robot::write(robot::Language::Krl, stem, entry, cfg, tr)),
        "mod" => text(robot::write(robot::Language::Rapid, stem, entry, cfg, tr)),
        "nc" | "ngc" | "gcode" => text(robot::write(robot::Language::Gcode, stem, entry, cfg, tr)),
        _ => return None,
    })
}

fn refused(key: &'static str, detail: impl Into<String>) -> ConfigError {
    ConfigError::Part(key, detail.into())
}

/// A machine's rigid model with what its drives can do, the payload in the gripper.
struct Rigid {
    model: Model,
    /// Per body, the joint inertia with the motors' (`Model::armatures`).
    armatures: Vec<f64>,
    /// Per motor: its id, the drive's peak torque (N m, N for a linear motor) and the highest speed it may turn at.
    drives: Vec<(String, f64, f64)>,
    /// Per machine axis: its speed and acceleration limits.
    axes: Vec<[f64; 2]>,
}

impl Rigid {
    fn of(entry: &MachineEntry, cfg: &Config) -> Result<Self, ConfigError> {
        Self::in_sim(&mut Sim::new(entry, cfg)?)
    }

    fn in_sim(sim: &mut Sim) -> Result<Self, ConfigError> {
        sim.machine.set_payload_attached(true);
        sim.machine.set_payload_share(1.0);
        let model = sim.machine.rigid_model().map_err(|key| refused(key, ""))?;
        let armatures = model.armatures().ok_or_else(|| refused("error-export-coupled", ""))?;
        let drive = |(k, motor): (usize, &sim_core::MotorInfo)| {
            let p = sim.control.drive_params_of(k);
            (motor.id.to_string(), p.peak_torque, p.max_speed)
        };
        let drives = sim.machine.motors().iter().enumerate().map(drive).collect();
        let axes = sim.machine.axes().iter().map(|a| [a.max_vel, a.max_acc]).collect();
        Ok(Self { model, armatures, drives, axes })
    }

    /// The moving joints as (body, joint), in the bodies' order.
    fn joints(&self) -> impl Iterator<Item = (usize, &AxisJoint)> {
        self.model.bodies.iter().enumerate().filter_map(|(k, b)| Some((k, b.axis_joint()?)))
    }

    /// The motors that move body `k`'s joint, each with its motor units per joint unit.
    fn motors_on(&self, k: usize) -> impl Iterator<Item = (usize, f64)> {
        let per = move |m: &sim_core::model::Motor| m.per.iter().find(|(b, _)| *b == k).map(|(_, per)| *per);
        self.model.motors.iter().enumerate().filter_map(move |(i, m)| Some((i, per(m)?)))
    }

    /// What the motors can put on body `k`'s joint together, N m or N.
    fn effort(&self, k: usize) -> f64 {
        self.motors_on(k).map(|(i, per)| per.abs() * self.drives[i].1).sum()
    }

    /// How fast joint `k` may move: its axis's limit, and as fast as its motors may turn.
    fn speed(&self, k: usize, joint: &AxisJoint) -> f64 {
        let motors = self.motors_on(k).map(|(i, per)| self.drives[i].2 / per.abs()).fold(f64::INFINITY, f64::min);
        joint.machine_axis.map_or(motors, |a| motors.min(self.axes[a][0]))
    }
}

/// A number as short as twelve digits tell it, never as an exponent (which YAML 1.1 reads as text without a point).
fn num(v: f64) -> String {
    let short: f64 = format!("{v:.11e}").parse().unwrap_or(v);
    if short.abs() < 1e-12 { "0".into() } else { format!("{short}") }
}

fn nums(v: &[f64]) -> String {
    v.iter().map(|v| num(*v)).collect::<Vec<_>>().join(" ")
}

/// A text inside an XML attribute or element.
fn xml(text: &str) -> String {
    let mut out = String::new();
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            // XML 1.0 has no other control characters, not even escaped.
            c if (c as u32) < 0x20 && !matches!(c, '\t' | '\n' | '\r') => {}
            '\u{fffe}' | '\u{ffff}' => {}
            c => out.push(c),
        }
    }
    out
}

/// A body's inertia as xx, yy, zz, xy, xz, yz. A reader refuses a moving body without one, and a machine knows none where
/// it does not act (a carriage never turns): then that of 1 mm about the axis, m (1 mm)^2.
fn inertia(mass: f64, i: &M3) -> [f64; 6] {
    let least = 1e-6 * mass;
    [i[0][0].max(least), i[1][1].max(least), i[2][2].max(least), i[0][1], i[0][2], i[1][2]]
}

#[cfg(test)]
mod tests;
