//! A tool changer: `[tool_changer]` with its tools, each with a mass, a centre of mass and an inertia of its own, that the
//! cycle's segments take and put down (`tool = "name"`, `tool = ""`), as `payload` does with the part.
//!
//! What hangs on the changer is the tool and the part the tool holds. The plant and the feedforward see it as one body, put
//! together from both (Steiner's shares and all) and written into the machine's own payload values; while the changer couples
//! or the gripper acts, each body comes on or goes off evenly, in steps of a twentieth.
//!
//! What the coupling has to hold is that body's weight and inertia forces, in its own frame:
//!
//! ```text
//! F = m (a + g + alpha x r + omega x (omega x r))      M = r x F + J alpha + omega x (J omega)
//! ```
//!
//! with r its centre of mass from the coupling's middle at the tool point's axes, J about that centre.

use crate::gripper::{HeldMotion, gravity};
use crate::rigid::{V3, cross};
use sim_core::{AxisInfo, Config, ConfigError};

/// A body on the coupling: its mass, its centre of mass from the coupling's middle, and its inertia about that centre.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Body {
    pub mass: f64,
    pub centre: V3,
    pub inertia: [V3; 3],
}

impl Body {
    /// Several bodies as one.
    fn joined(bodies: &[Body]) -> Self {
        let mass: f64 = bodies.iter().map(|b| b.mass).sum();
        if mass <= 0.0 {
            return Self::default();
        }
        let centre: V3 = std::array::from_fn(|k| bodies.iter().map(|b| b.mass * b.centre[k]).sum::<f64>() / mass);
        Self { mass, centre, inertia: about(bodies, centre) }
    }

    fn share(&self, share: f64) -> Self {
        Self { mass: share * self.mass, centre: self.centre, inertia: self.inertia.map(|r| r.map(|v| share * v)) }
    }

    /// What holds it at the coupling while the tool point accelerates by `acc` against gravity's `up` g and turns by `spin`
    /// and `turn`: the force and the moment about the coupling's middle, all in its own frame.
    pub fn asks(&self, acc: V3, spin: V3, turn: V3) -> [V3; 2] {
        let (r, spun) = (self.centre, cross(spin, cross(spin, self.centre)));
        let swung = cross(turn, r);
        let force: V3 = std::array::from_fn(|k| self.mass * (acc[k] + swung[k] + spun[k]));
        let of = |v: V3| self.inertia.map(|row| (0..3).map(|k| row[k] * v[k]).sum::<f64>());
        let (lever, own, gyro) = (cross(r, force), of(turn), cross(spin, of(spin)));
        [force, std::array::from_fn(|k| lever[k] + own[k] + gyro[k])]
    }
}

/// The inertia of `bodies` together about `point`: each its own and Steiner's share.
fn about(bodies: &[Body], point: V3) -> [V3; 3] {
    let mut out = [[0.0; 3]; 3];
    for b in bodies {
        let d: V3 = std::array::from_fn(|k| b.centre[k] - point[k]);
        let square: f64 = d.iter().map(|v| v * v).sum();
        for (i, row) in out.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v += b.inertia[i][j] + b.mass * (if i == j { square } else { 0.0 } - d[i] * d[j]);
            }
        }
    }
    out
}

/// `[tool_changer]` on a machine whose config keeps its payload under the keys found.
#[derive(Debug, Clone)]
pub struct Changer {
    /// The time it takes to couple and to let go, s.
    pub couple_s: f64,
    pub names: Vec<String>,
    tools: Vec<Body>,
    /// The part as the config has it, and where each tool holds it.
    part: Body,
    part_at: Vec<V3>,
    mass_key: String,
    centre_key: Option<String>,
    /// With how many numbers it has: 1 about the tool's axis, 3 or 6.
    inertia_key: Option<(String, usize)>,
    g: f64,
}

/// What is on the coupling: the tool (0 for none), how much of it and how much of the part, in twentieths.
pub type Load = [i64; 3];

/// The names of the config's tools, for the segments; `None` without a changer.
pub fn names(cfg: &Config) -> Result<Option<Vec<String>>, ConfigError> {
    if cfg.get("tool_changer").is_err() {
        return Ok(None);
    }
    let list = cfg.array("tool_changer.tool")?.iter().enumerate();
    let names: Vec<String> = list
        .map(|(i, t)| {
            let name = t.get("name").and_then(|n| n.as_str()).filter(|n| !n.is_empty());
            name.map(String::from).ok_or(ConfigError::Invalid(format!("tool_changer.tool[{i}].name")))
        })
        .collect::<Result<_, _>>()?;
    match (0..names.len()).find(|i| names[..*i].contains(&names[*i])) {
        Some(i) => Err(ConfigError::Invalid(format!("tool_changer.tool[{i}].name"))),
        None => Ok(Some(names)),
    }
}

/// The path of the config's own `<table>.<leaf>`, whichever table the machine keeps its payload in.
pub(crate) fn payload_key(cfg: &Config, leaf: &str) -> Option<String> {
    let tables = ["mass", "arm", "platform", "tool", "tool_turn", "table"];
    tables.iter().map(|t| format!("{t}.{leaf}")).find(|key| cfg.get(key).is_ok())
}

impl Changer {
    /// `None` without `[tool_changer]`. Refused with what changes the payload, or plans with one payload, in a way of its own.
    pub fn from_config(cfg: &Config) -> Result<Option<Self>, ConfigError> {
        let Some(names) = names(cfg)? else { return Ok(None) };
        let on = |key: &str| cfg.bool(key).unwrap_or(false);
        let there = |key: &str| cfg.get(key).is_ok();
        let text = |key: &str| cfg.get(key).ok().and_then(|v| v.as_str()).unwrap_or_default();
        let clash = [
            ("effects.payload = false", !cfg.bool("effects.payload")?),
            ("effects.gripper_dynamics", on("effects.gripper_dynamics")),
            ("effects.payload_swing", on("effects.payload_swing")),
            ("payload.liquid", there("payload.liquid")),
            ("fault", cfg.array("fault").is_ok_and(|f| !f.is_empty())),
            ("conveyor", there("conveyor")),
            ("profile.cycle_timing = \"time_optimal\"", text("profile.cycle_timing") == "time_optimal"),
        ];
        if let Some((what, _)) = clash.into_iter().find(|c| c.1) {
            return Err(ConfigError::Part("tool-changer-not-with", what.into()));
        }
        let mass_key = payload_key(cfg, "payload_kg").ok_or_else(|| ConfigError::Missing("mass.payload_kg".into()))?;
        let centre_key = payload_key(cfg, "payload_offset_m");
        let inertia_key = payload_key(cfg, "payload_inertia_kgm2");
        let inertia_key = inertia_key.map(|key| {
            let count = cfg.f64s(&key).map_or(1, |v| v.len());
            (key, count)
        });
        let mut part = Body { mass: cfg.non_negative(&mass_key)?, ..Body::default() };
        if let Some(key) = &centre_key {
            part.centre = cfg.f64s(key)?.try_into().map_err(|_| ConfigError::Invalid(key.clone()))?;
        }
        if let Some((key, _)) = &inertia_key {
            part.inertia = match cfg.f64s(key).unwrap_or_default()[..] {
                [x, y, z, xy, xz, yz] => [[x, xy, xz], [xy, y, yz], [xz, yz, z]],
                [x, y, z] => [[x, 0.0, 0.0], [0.0, y, 0.0], [0.0, 0.0, z]],
                _ => [[0.0; 3], [0.0; 3], [0.0, 0.0, cfg.non_negative(key)?]],
            };
        }
        let (mut tools, mut part_at) = (Vec::new(), Vec::new());
        for (i, row) in cfg.array("tool_changer.tool")?.iter().enumerate() {
            let at = |key: &str| ConfigError::Invalid(format!("tool_changer.tool[{i}].{key}"));
            let known = ["name", "mass_kg", "centre_m", "inertia_kgm2", "part_centre_m"];
            if let Some(other) = row.as_table().and_then(|t| t.keys().find(|k| !known.contains(&k.as_str()))) {
                return Err(at(other));
            }
            let three = |key: &str| -> Option<V3> {
                let all: Option<Vec<f64>> = row.get(key)?.as_array()?.iter().map(crate::line::number).collect();
                all?.try_into().ok()
            };
            let mass = row.get("mass_kg").and_then(crate::line::number).filter(|m| *m > 0.0);
            let inertia = three("inertia_kgm2").filter(|d| d.iter().all(|v| *v >= 0.0));
            let [x, y, z] = inertia.ok_or_else(|| at("inertia_kgm2"))?;
            tools.push(Body {
                mass: mass.ok_or_else(|| at("mass_kg"))?,
                centre: three("centre_m").ok_or_else(|| at("centre_m"))?,
                inertia: [[x, 0.0, 0.0], [0.0, y, 0.0], [0.0, 0.0, z]],
            });
            part_at.push(match row.get("part_centre_m") {
                None => part.centre,
                Some(_) => three("part_centre_m").ok_or_else(|| at("part_centre_m"))?,
            });
        }
        let couple_s = cfg.non_negative("tool_changer.couple_s")?;
        Ok(Some(Self { couple_s, names, tools, part, part_at, mass_key, centre_key, inertia_key, g: gravity(cfg)? }))
    }

    fn bodies(&self, [tool, coupled, held]: Load) -> [Body; 2] {
        let tool = usize::try_from(tool).ok().and_then(|t| t.checked_sub(1)).filter(|t| *t < self.tools.len());
        let share = |n: i64| n as f64 / 20.0;
        let part = Body { centre: tool.map_or(self.part.centre, |t| self.part_at[t]), ..self.part };
        [tool.map_or(Body::default(), |t| self.tools[t].share(share(coupled))), part.share(share(held))]
    }

    /// The tool and the part as one body.
    pub fn body(&self, load: Load) -> Body {
        Body::joined(&self.bodies(load))
    }

    /// Whether the plant has a payload with `load`, and the share of it: all that hangs on the coupling, or nothing.
    pub(crate) fn carried(&self, load: Load) -> (bool, f64) {
        let any = self.body(load).mass > 0.0;
        (any, f64::from(u8::from(any)))
    }

    /// The machine's payload values for `load`: all of it is the payload. Where the machine has no value for the centre, its
    /// inertia is told about the tool's axes, Steiner's share in it.
    pub fn edits(&self, load: Load) -> Vec<(String, Vec<f64>)> {
        let (bodies, body) = (self.bodies(load), self.body(load));
        if body.mass <= 0.0 {
            return Vec::new();
        }
        let mut out = vec![(self.mass_key.clone(), vec![body.mass])];
        if let Some(key) = &self.centre_key {
            out.push((key.clone(), body.centre.to_vec()));
        }
        if let Some((key, count)) = &self.inertia_key {
            let i = if self.centre_key.is_some() { body.inertia } else { about(&bodies, [0.0; 3]) };
            let all = match count {
                6 => vec![i[0][0], i[1][1], i[2][2], i[0][1], i[0][2], i[1][2]],
                3 => vec![i[0][0], i[1][1], i[2][2]],
                _ => vec![i[2][2]],
            };
            out.push((key.clone(), all));
        }
        out
    }

    /// Every load the cycle may come to with both bodies whole, for whether the machine can be built with it.
    pub fn whole_loads(&self) -> impl Iterator<Item = Load> {
        (0..=self.tools.len() as i64).flat_map(|t| [[t, 20 * t.signum(), 0], [t, 20 * t.signum(), 20]])
    }
}

/// The most the coupling had to hold in a run: the force (N) and the moment about its middle (N m).
#[derive(Debug, Clone)]
pub struct Watch {
    motion: HeldMotion,
    pub most: Option<[f64; 2]>,
}

impl Watch {
    pub fn new(axes: &[AxisInfo]) -> Self {
        Self { motion: HeldMotion::upright(axes), most: None }
    }

    /// The tool `dt` after the last call, with `load` on the coupling; nothing is asked while it has no tool.
    pub fn sample(&mut self, changer: &Changer, load: Option<Load>, tool: &[f64], rate: &[f64], dt: f64) {
        let held = self.motion.sample(tool, rate, true, dt);
        let (Some(held), Some(load)) = (held, load.filter(|l| l[0] > 0 && l[1] > 0)) else { return };
        let acc = std::array::from_fn(|k| held.acc[k] + changer.g * held.up[k]);
        let asked =
            changer.body(load).asks(acc, held.spin, held.turn).map(|v| v.iter().map(|x| x * x).sum::<f64>().sqrt());
        let most = self.most.get_or_insert([0.0; 2]);
        *most = [most[0].max(asked[0]), most[1].max(asked[1])];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CFG: &str = "format_version = 1\n[effects]\npayload = true\ngravity = true\n[mass]\npayload_kg = 1.0\n\
        [tool]\npayload_inertia_kgm2 = 0.01\n[tool_changer]\ncouple_s = 0.5\n[[tool_changer.tool]]\nname = \"a\"\n\
        mass_kg = 3.0\ncentre_m = [0.1, 0.0, -0.05]\ninertia_kgm2 = [0.02, 0.02, 0.03]\npart_centre_m = [0.3, 0.0, -0.1]\n";

    /// 3 kg at x = 0.1 m and 1 kg at 0.3 m are 4 kg at (0.3 + 0.3) / 4 = 0.15 m, z = (-0.15 - 0.1) / 4 = -0.0625 m; about the
    /// tool's axis 0.03 + 3 * 0.01 + 0.01 + 1 * 0.09 = 0.16 kg m^2. Half coupled the tool counts half: 1.5 kg, 0.03 kg m^2.
    #[test]
    fn a_tool_and_its_part_are_one_body() {
        let changer = Changer::from_config(&Config::parse(CFG).unwrap()).unwrap().unwrap();
        let body = changer.body([1, 20, 20]);
        assert!((body.mass - 4.0).abs() < 1e-12 && (body.centre[0] - 0.15).abs() < 1e-12, "{body:?}");
        assert!((body.centre[2] + 0.0625).abs() < 1e-12, "{body:?}");
        let near = |edits: Vec<(String, Vec<f64>)>, mass: f64, inertia: f64| {
            assert_eq!((edits[0].0.as_str(), edits[1].0.as_str()), ("mass.payload_kg", "tool.payload_inertia_kgm2"));
            assert!((edits[0].1[0] - mass).abs() < 1e-12 && (edits[1].1[0] - inertia).abs() < 1e-12, "{edits:?}");
        };
        near(changer.edits([1, 20, 20]), 4.0, 0.16);
        near(changer.edits([1, 10, 0]), 1.5, 0.03);
        assert!(changer.edits([0, 0, 0]).is_empty());
    }

    /// 4 kg with the centre 0.15 m beside the axis and 0.0625 m below hang at rest with 39.2266 N and 39.2266 * 0.15 = 5.88399
    /// N m. Accelerated by 5 m/s^2 along x the force is 4 hypot(5, 9.80665) = 44.0310 N, and about y the 20 N at the lever of
    /// -0.0625 m add z f_x = -1.25 N m to -x f_z = -5.88399: 7.13399 N m. Turned at 10 rad/s^2 about z, J alpha and the
    /// tangential force's lever ask (J_z + m x^2) alpha.
    #[test]
    fn the_coupling_holds_weight_acceleration_and_turn() {
        let changer = Changer::from_config(&Config::parse(CFG).unwrap()).unwrap().unwrap();
        let body = changer.body([1, 20, 20]);
        let size = |v: V3| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        let g = 9.80665;
        let [f, m] = body.asks([0.0, 0.0, g], [0.0; 3], [0.0; 3]);
        assert!((size(f) - 39.2266).abs() < 1e-4 && (size(m) - 5.88399).abs() < 1e-5, "{f:?} {m:?}");
        let [f, m] = body.asks([5.0, 0.0, g], [0.0; 3], [0.0; 3]);
        assert!((size(f) - 44.0310).abs() < 1e-3 && (m[1] + 7.13399).abs() < 1e-5, "{f:?} {m:?}");
        let [_, m] = body.asks([0.0; 3], [0.0; 3], [0.0, 0.0, 10.0]);
        assert!((m[2] - 10.0 * 0.16).abs() < 1e-12, "{m:?}");
    }

    #[test]
    fn a_changer_is_refused_with_what_moves_the_payload_otherwise() {
        let clash = CFG.replace("payload = true", "payload = false");
        let refused = Changer::from_config(&Config::parse(&clash).unwrap()).unwrap_err();
        assert_eq!(refused.key(), "tool-changer-not-with");
        let twice = format!("{CFG}[[tool_changer.tool]]\nname = \"a\"\n");
        assert_eq!(names(&Config::parse(&twice).unwrap()).unwrap_err().detail(), "tool_changer.tool[1].name");
    }
}
