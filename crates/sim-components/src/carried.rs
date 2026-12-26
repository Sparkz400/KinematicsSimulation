//! The stress in the drawn rods, cables and ropes (`Part::stress`): the forces at their two ends that the machine shows as
//! arrows (`Machine::forces`), over the section the config names for them (`[[section]]`). A rod pinned at both ends has no
//! bending from them, so its stress is one value over its section, and along it but for what its own mass takes.

use serde::Deserialize;
use sim_core::draw::{dot, norm, scale, sub};
use sim_core::scene::Stress;
use sim_core::{Arrow, Config, ConfigError, Part, Shape};

use crate::stand::Section;

/// What the parts of one id in the scene carry their force over.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Named {
    part: String,
    profile: Option<String>,
    tube_mm: Option<[f64; 3]>,
    /// Outer and inner diameter, mm (0: solid).
    round_mm: Option<[f64; 2]>,
    material: Option<String>,
    /// A rope's or a cable's metal or fibres alone, mm2.
    area_mm2: Option<f64>,
}

/// Per part id its section's area, m2.
#[derive(Debug, Clone, Default)]
pub struct Sections(Vec<(String, f64)>);

/// The arrows that stand in pairs, one at either end of what carries the force.
const PAIRED: [&str; 3] = ["force-rod", "force-cable", "force-rope"];

impl Sections {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        if cfg.get("section").is_err() {
            return Ok(Self::default());
        }
        let named: Vec<Named> = crate::stand::list(cfg, "section")?;
        let area = |(i, n): (usize, Named)| {
            let whose = format!("section[{i}]");
            let shaped = n.profile.is_some() || n.tube_mm.is_some() || n.round_mm.is_some() || n.material.is_some();
            let area = match n.area_mm2 {
                Some(a) if a > 0.0 && a.is_finite() && !shaped => a * 1e-6,
                Some(_) => return Err(ConfigError::Invalid(format!("{whose}.area_mm2"))),
                None => {
                    let (profile, material) = (n.profile.as_deref(), n.material.as_deref());
                    Section::given(profile, n.tube_mm, n.round_mm, material, &whose)?.area
                }
            };
            Ok((n.part, area))
        };
        named.into_iter().enumerate().map(area).collect::<Result<_, _>>().map(Self)
    }

    /// Gives each named strip among `parts` the stress of the pair of `arrows` along whose line it lies. Rods side by side
    /// on one pair (a parallelogram's two) share its force alike; strips one after the other (a rope's) each carry it all.
    pub fn stress(&self, arrows: &[Arrow], parts: &mut [Part]) {
        let mut lines: Vec<[&Arrow; 2]> = Vec::new();
        for key in PAIRED {
            let of: Vec<&Arrow> = arrows.iter().filter(|a| a.owner_key == key).collect();
            if of.len().is_multiple_of(2) {
                lines.extend(of.as_chunks::<2>().0);
            }
        }
        for (id, area) in &self.0 {
            // Per strip its line's number and whether it runs the line's way.
            let mut on: Vec<(usize, usize, bool)> = Vec::new();
            let mut beside = vec![0_usize; lines.len()];
            for (i, part) in parts.iter().enumerate().filter(|(_, p)| p.id == id) {
                let Shape::Segment { to, .. } = part.shape else { continue };
                let off = |l: &[&Arrow; 2]| away(part.pos, l) + away(to, l);
                let Some((k, _)) = lines.iter().map(off).enumerate().min_by(|a, b| a.1.total_cmp(&b.1)) else { return };
                let way = sub(lines[k][1].pos, lines[k][0].pos);
                beside[k] += usize::from(norm(sub(to, part.pos)) > 0.5 * norm(way));
                on.push((i, k, dot(sub(to, part.pos), way) >= 0.0));
            }
            for (i, k, same_way) in on {
                let mut ends =
                    pulls(lines[k]).map(|pull| [axial(pull / beside[k].max(1) as f64, *area), 0.0, 0.0, 0.0]);
                if !same_way {
                    ends.reverse();
                }
                let side = 2.0 * (area / std::f64::consts::PI).sqrt();
                parts[i].stress = Some(Box::new(Stress { size: [side; 2], round: true, ends }));
            }
        }
    }
}

/// What a force along a rod stresses it with, Pa: the same all over its section. The checks of `strength` reckon with it too.
pub fn axial(force: f64, area: f64) -> f64 {
    force / area
}

/// What pulls the rod between two arrows apart at either end, N; negative where it is pressed. The arrows are what the rod
/// gives its neighbours, so one that points along the rod to its other end is a pull.
fn pulls([a, b]: [&Arrow; 2]) -> [f64; 2] {
    let way = sub(b.pos, a.pos);
    let along = scale(way, 1.0 / norm(way).max(1e-12));
    [dot(a.force, along), -dot(b.force, along)]
}

/// How far `p` is from the line between two arrows.
fn away(p: [f64; 3], [a, b]: &[&Arrow; 2]) -> f64 {
    let (way, to) = (sub(b.pos, a.pos), sub(p, a.pos));
    let share = (dot(to, way) / dot(way, way).max(1e-12)).clamp(0.0, 1.0);
    norm(sub(to, scale(way, share)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tube of 20 mm outside and 17 mm inside: pi / 4 (400 - 289) = 87.18 mm2. 1000 N on a pair of them are 500 N each,
    /// 500 / 87.18 = 5.735 MPa, all along; a single rod of it has twice that. A pull is positive, a push negative, and a
    /// rope's strips each carry it all: 100 N over 2 mm2 are 50 MPa.
    #[test]
    fn a_rod_has_its_force_over_its_section() {
        let text = "format_version = 1\n[[section]]\npart = \"rod\"\nround_mm = [20.0, 17.0]\n\
                    [[section]]\npart = \"rope\"\narea_mm2 = 2.0\n";
        let sections = Sections::new(&Config::parse(text).unwrap()).unwrap();
        let arrow = |x: f64, y: f64, f: f64, owner_key| Arrow { pos: [x, y, 0.0], force: [f, 0.0, 0.0], owner_key };
        let strip = |id, x: [f64; 2], y| {
            Part::new(id, Shape::Segment { to: [x[1], y, 0.0], width: 0.01 }, [x[0], y, 0.0], [0.5; 3])
        };
        // A pair pulled with 1000 N, a single rod pressed with 1000 N drawn the other way round, a rope pulled with 100 N.
        let arrows = [
            arrow(0.0, 0.0, 1000.0, "force-rod"),
            arrow(1.0, 0.0, -1000.0, "force-rod"),
            arrow(0.0, 1.0, -1000.0, "force-rod"),
            arrow(1.0, 1.0, 1000.0, "force-rod"),
            arrow(0.0, 2.0, 100.0, "force-rope"),
            arrow(1.0, 2.0, -100.0, "force-rope"),
        ];
        let mut parts = vec![
            strip("rod", [0.0, 1.0], -0.05),
            strip("rod", [0.0, 1.0], 0.05),
            strip("rod", [1.0, 0.0], 1.0),
            strip("rope", [0.0, 0.3], 2.0),
            strip("rope", [0.3, 0.6], 2.0),
            strip("rope", [0.6, 1.0], 2.0),
            strip("other", [0.0, 1.0], 0.0),
        ];
        sections.stress(&arrows, &mut parts);
        for (part, by_hand) in parts.iter().zip([5.735e6, 5.735e6, -11.470e6, 50e6, 50e6, 50e6]) {
            let ends = part.stress.as_ref().unwrap().ends;
            assert!(
                ends.iter().all(|e| (e[0] / by_hand - 1.0).abs() < 1e-3 && e[1..] == [0.0; 3]),
                "{ends:?} {by_hand}"
            );
        }
        assert!(parts[6].stress.is_none());
        assert!(Sections::new(&Config::parse("format_version = 1\n[[section]]\npart = \"rod\"\n").unwrap()).is_err());
    }
}
