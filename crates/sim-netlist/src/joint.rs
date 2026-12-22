//! A serial arm wired joint by joint (`machine.joint`): the chain `rigid::Chain` reads from a URDF file, with every
//! length and mass a value of the config a design can change. The machine itself is the joint kit's arm, which
//! `sim_machines` gives `from_text`; this only reads the nodes, and writes them from a URDF file.

use crate::netlist::{Netlist, Node, number};
use sim_components::chain::MOTOR_IDS;
use sim_components::rigid::{Body, Chain, Inertial, M3, V3, rpy};
use sim_core::{Config, ConfigError};
use std::fmt::Write;

type Result<T> = std::result::Result<T, ConfigError>;

/// The arm of a file: its chain and each joint's gear ratio, in the file's order, from the base to the tool.
pub struct ArmNode {
    pub chain: Chain,
    pub ratios: Vec<f64>,
}

pub(crate) fn read(cfg: &Config, nodes: &[Node], others: bool) -> Result<Netlist> {
    if others {
        return Err(ConfigError::Invalid("machine.joint (an arm has joints alone)".into()));
    }
    if nodes.len() > MOTOR_IDS.len() {
        return Err(ConfigError::Invalid(format!("machine.joint (at most {})", MOTOR_IDS.len())));
    }
    let mut refs = Vec::new();
    let places: Vec<V3> =
        nodes.iter().map(|n| Ok(n.point(cfg, "at_m", &mut refs)?.unwrap_or_default())).collect::<Result<_>>()?;
    let (mut bodies, mut ratios) = (Vec::new(), Vec::new());
    let (mut tip_pos, mut tip_rot) = ([0.0; 3], rpy([0.0; 3]));
    for (k, node) in nodes.iter().enumerate() {
        let mut value = |name: &str| -> Result<Option<f64>> {
            node.get(name).map(|v| number(cfg, v, &node.at(name), &mut refs)).transpose()
        };
        let bad = |name: &str, why: &str| Err(ConfigError::Invalid(format!("{} ({why})", node.at(name))));
        let slides = node.text("moves")? == Some("slides");
        let ratio = value("ratio")?.unwrap_or_default();
        let mass = value("mass_kg")?.unwrap_or_default();
        if !(ratio > 0.0) {
            return bad("ratio", "above 0");
        }
        if !(mass >= 0.0) {
            return bad("mass_kg", "not below 0");
        }
        let ends = if slides { ["min_m", "max_m"] } else { ["min_rad", "max_rad"] };
        if let Some(other) =
            ["min_rad", "max_rad", "min_m", "max_m"].iter().find(|e| !ends.contains(e) && node.get(e).is_some())
        {
            return bad(other, "in rad where it turns, in m where it slides");
        }
        let limits = match (value(ends[0])?, value(ends[1])?) {
            (None, None) => None,
            (Some(low), Some(high)) if low < high => Some((low, high)),
            _ => return bad(ends[1], "both ends, the lower first"),
        };
        let diameter = value("diameter_m")?;
        let mut point = |name: &str| node.point(cfg, name, &mut refs);
        let along = point("along")?.unwrap_or([0.0, 0.0, 1.0]);
        let norm = along.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !(norm > 1e-9 && norm.is_finite()) {
            return bad("along", "a direction");
        }
        let last = k + 1 == nodes.len();
        let (tool, turned) = (point("tool_m")?, point("tool_turned_rad")?);
        if !last && (tool.is_some() || turned.is_some()) {
            return bad("tool_m", "on the last joint");
        }
        if last {
            (tip_pos, tip_rot) = (tool.unwrap_or_default(), rpy(turned.unwrap_or_default()));
        }
        // The link reaches from this joint to the next, the last one to the tool.
        let reach = if last { tip_pos } else { places[k + 1] };
        let com = point("offset_m")?.unwrap_or(reach.map(|v| 0.5 * v));
        let length = reach.iter().map(|v| v * v).sum::<f64>().sqrt();
        let inertia = match (point("inertias_kgm2")?, diameter) {
            (Some([xx, yy, zz]), None) => {
                let [xy, xz, yz] = point("products_kgm2")?.unwrap_or_default();
                [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
            }
            // A solid cylinder along the link: m r^2 / 2 about its line, m (3 r^2 + L^2) / 12 across it; without a length
            // a ball, 2/5 m r^2.
            (None, Some(d)) if d > 0.0 && node.get("products_kgm2").is_none() => {
                let r2 = 0.25 * d * d;
                let (line, across) = if length > 0.0 {
                    (0.5 * mass * r2, mass * (3.0 * r2 + length * length) / 12.0)
                } else {
                    (0.4 * mass * r2, 0.4 * mass * r2)
                };
                let dir = if length > 0.0 { reach.map(|v| v / length) } else { [0.0; 3] };
                std::array::from_fn(|i| {
                    std::array::from_fn(|j| if i == j { across } else { 0.0 } + (line - across) * dir[i] * dir[j])
                })
            }
            _ => return bad("inertias_kgm2", "either these or diameter_m, a solid round link's"),
        };
        // No body has a negative inertia about any line: every principal minor is none.
        let i: M3 = inertia;
        let two = |a: usize, b: usize| i[a][a] * i[b][b] - i[a][b] * i[a][b];
        let three = i[0][0] * two(1, 2) - i[0][1] * (i[0][1] * i[2][2] - i[1][2] * i[0][2])
            + i[0][2] * (i[0][1] * i[1][2] - i[1][1] * i[0][2]);
        let size = i[0][0].abs().max(i[1][1].abs()).max(i[2][2].abs());
        let none = |v: f64, power: i32| !(v >= -1e-9 * size.powi(power));
        if (0..3).any(|a| none(i[a][a], 1))
            || none(two(0, 1), 2)
            || none(two(0, 2), 2)
            || none(two(1, 2), 2)
            || none(three, 3)
        {
            return bad("inertias_kgm2", "a body's: not below 0 about any line");
        }
        bodies.push(Body {
            name: node.text("id")?.unwrap_or_default().into(),
            origin_rot: rpy(point("turned_rad")?.unwrap_or_default()),
            origin_pos: places[k],
            axis: along.map(|v| v / norm),
            prismatic: slides,
            inertial: Inertial { mass, com, inertia },
            limits,
        });
        ratios.push(ratio);
    }
    let arm = Some(ArmNode { chain: Chain { bodies, tip_rot, tip_pos }, ratios });
    Ok(Netlist { arm, refs, ..Netlist::default() })
}

/// The roll, pitch and yaw of a rotation (`rigid::rpy` back).
fn angles(r: &M3) -> V3 {
    let pitch = (-r[2][0]).atan2(r[0][0].hypot(r[1][0]));
    // Pitched straight up or down, roll and yaw turn about one line: the roll takes all of it.
    if pitch.cos() < 1e-9 {
        let roll = if pitch > 0.0 { r[0][1].atan2(r[1][1]) } else { (-r[0][1]).atan2(r[1][1]) };
        return [roll, pitch, 0.0];
    }
    [r[2][1].atan2(r[2][2]), pitch, r[1][0].atan2(r[0][0])]
}

/// The nodes of a chain as `[[machine.joint]]` tables; `ratio` gives joint k's gear ratio as TOML text (a number, or
/// the path of one).
pub fn nodes_of(chain: &Chain, ratio: impl Fn(usize) -> String) -> String {
    let mut out = String::new();
    let mut ids: Vec<String> = Vec::new();
    let three = |v: V3| format!("[{:?}, {:?}, {:?}]", v[0], v[1], v[2]);
    for (k, b) in chain.bodies.iter().enumerate() {
        let mut id: String =
            b.name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' }).collect();
        if id.is_empty() || ids.contains(&id) {
            id = format!("{id}_{}", k + 1);
        }
        ids.push(id.clone());
        let unit = if b.prismatic { "m" } else { "rad" };
        let mut line = |name: &str, value: String| {
            let _ = writeln!(out, "{name} = {value}");
        };
        line("\n[[machine.joint]]\nid", format!("{id:?}"));
        line("moves", if b.prismatic { "\"slides\"" } else { "\"turns\"" }.into());
        line("along", three(b.axis));
        line("at_m", three(b.origin_pos));
        let turned = angles(&b.origin_rot);
        if turned != [0.0; 3] {
            line("turned_rad", three(turned));
        }
        if let Some((low, high)) = b.limits {
            line(&format!("min_{unit}"), format!("{low:?}"));
            line(&format!("max_{unit}"), format!("{high:?}"));
        }
        line("ratio", ratio(k));
        let Inertial { mass, com, inertia: i } = b.inertial;
        line("mass_kg", format!("{mass:?}"));
        line("offset_m", three(com));
        line("inertias_kgm2", three([i[0][0], i[1][1], i[2][2]]));
        if [i[0][1], i[0][2], i[1][2]] != [0.0; 3] {
            line("products_kgm2", three([i[0][1], i[0][2], i[1][2]]));
        }
        if k + 1 == chain.bodies.len() {
            line("tool_m", three(chain.tip_pos));
            line("tool_turned_rad", three(angles(&chain.tip_rot)));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angles_are_rpy_back() {
        for v in [[0.3, -0.7, 2.1], [0.0; 3], [-3.0, 1.2, -0.4], [0.4, std::f64::consts::FRAC_PI_2, 0.0]] {
            let (r, back) = (rpy(v), rpy(angles(&rpy(v))));
            let off = r.iter().flatten().zip(back.iter().flatten()).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            assert!(off < 1e-12, "{v:?}: {off}");
        }
    }
}
