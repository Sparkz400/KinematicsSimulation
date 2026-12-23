//! The room a machine takes: a box along the scene's axes around everything it draws and everything of it that can hit
//! something, at one state (`extent`) or over the ways of its cycle (`footprint`), and the room it is given
//! (`[space]`, a box in scene coordinates), which the check "fits-space" judges.

use crate::collision::Bodies;
use crate::control::CyclePlan;
use sim_core::{Aabb, Config, ConfigError, Machine, scene::Shape};

/// Least and greatest corner of a box.
pub type Extent = ([f64; 3], [f64; 3]);

/// The room of `[space]` (`centre_m`, `size_m`: three numbers each, the sizes above 0); `None` without the table.
pub fn given(cfg: &Config) -> Result<Option<Aabb>, ConfigError> {
    if cfg.get("space").is_err() {
        return Ok(None);
    }
    let three = |key: &str| -> Result<[f64; 3], ConfigError> {
        cfg.f64s(key)?.try_into().map_err(|_| ConfigError::Invalid(key.into()))
    };
    let (centre, size) = (three("space.centre_m")?, three("space.size_m")?);
    if size.iter().any(|s| *s <= 0.0) {
        return Err(ConfigError::Invalid("space.size_m".into()));
    }
    Ok(Some(Aabb { centre, size }))
}

/// The smallest box around both.
pub fn join(a: Option<Extent>, b: Extent) -> Extent {
    let Some(a) = a else { return b };
    (std::array::from_fn(|i| a.0[i].min(b.0[i])), std::array::from_fn(|i| a.1[i].max(b.1[i])))
}

/// How far a box of half sizes `half` reaches along the scene's axes, turned by `angle` about the depth axis (from +x
/// towards +z) and laid flat or not (`Part::angle`, `Part::flat`).
fn reach(half: [f64; 3], angle: f64, flat: bool) -> [f64; 3] {
    let (s, c) = (angle.sin().abs(), angle.cos().abs());
    let [x, y, z] = [c * half[0] + s * half[2], half[1], s * half[0] + c * half[2]];
    if flat { [x, z, y] } else { [x, y, z] }
}

/// The room everything of the machine takes at `state`: the parts it draws and the bodies it is checked for collisions
/// with. `None` for a machine that shows neither.
pub fn extent(machine: &dyn Machine, state: &[f64]) -> Option<Extent> {
    let mut scene = sim_core::scene::Scene::default();
    machine.scene(state, &mut scene);
    let around = |centre: [f64; 3], half: [f64; 3]| -> Extent {
        (std::array::from_fn(|i| centre[i] - half[i]), std::array::from_fn(|i| centre[i] + half[i]))
    };
    let segment = |a: [f64; 3], b: [f64; 3], r: f64| join(Some(around(a, [r; 3])), around(b, [r; 3]));
    let drawn = scene.parts.iter().map(|part| match part.shape {
        Shape::Box { size } => around(part.pos, reach(size.map(|s| s.abs() / 2.0), part.angle, part.flat)),
        // Its axis along the depth: the angle turns it in itself.
        Shape::Cylinder { radius, length } => {
            around(part.pos, reach([radius, length.abs() / 2.0, radius], 0.0, part.flat))
        }
        Shape::Segment { to, width } => segment(part.pos, to, width / 2.0),
    });
    let bodies = Bodies::of(machine, state);
    let boxes = bodies.boxes.iter().map(|b| b.extent());
    let capsules = bodies.capsules.iter().map(|c| segment(c.from, c.to, c.radius));
    drawn.chain(boxes).chain(capsules).reduce(|a, b| join(Some(a), b))
}

/// The least distance from an extent to the walls of the room around it, m: negative where it sticks out, then how far.
pub fn margin(room: &Aabb, of: &Extent) -> f64 {
    let (low, high) = room.extent();
    (0..3).map(|i| (of.0[i] - low[i]).min(high[i] - of.1[i])).fold(f64::INFINITY, f64::min)
}

/// The room a machine takes over its cycle, at rest at `samples` places along every way of it. Without a cycle the plan
/// can tell (`CyclePlan`), at its start pose alone.
pub fn footprint(machine: &dyn Machine, cfg: &Config, samples: usize) -> Result<Option<Extent>, ConfigError> {
    let mut poses = vec![cfg.f64s("start.pose")?];
    if let Some(plan) = CyclePlan::of(cfg, machine)? {
        for leg in plan.legs() {
            for k in 1..=samples.max(1) {
                let share = k as f64 / samples.max(1) as f64;
                poses.push(leg.from.iter().zip(&leg.to).map(|(a, b)| a + share * (b - a)).collect());
            }
        }
    }
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    let mut out = None;
    for pose in poses {
        machine.equilibrium(&pose, &mut state, &mut torque);
        if let Some(e) = extent(machine, &state) {
            out = Some(join(out, e));
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A plate 0.6 x 0.2 x 0.1 m turned by 30 degrees reaches (0.3 cos 30 + 0.05 sin 30, 0.1, 0.3 sin 30 + 0.05 cos 30) =
    /// (0.284808, 0.1, 0.193301) m; laid flat its depth and height change places.
    #[test]
    fn a_turned_box_reaches_as_far_as_by_hand() {
        let upright = reach([0.3, 0.1, 0.05], 30f64.to_radians(), false);
        for (got, hand) in upright.iter().zip([0.284808, 0.1, 0.193301]) {
            assert!((got - hand).abs() < 1e-6, "{upright:?}");
        }
        assert_eq!(reach([0.3, 0.1, 0.05], 30f64.to_radians(), true), [upright[0], upright[2], upright[1]]);
    }

    /// A machine from (-0.2, 0, 0) to (0.4, 0.1, 0.9) in a room of 1 m around (0, 0, 0.45): 0.05 m is left above
    /// and below, 0.1 m on its right; moved 0.25 m to the right it sticks out by 0.15 m.
    #[test]
    fn the_margin_is_the_nearest_wall() {
        let room = Aabb { centre: [0.0, 0.0, 0.45], size: [1.0; 3] };
        let of = ([-0.2, 0.0, 0.0], [0.4, 0.1, 0.9]);
        assert!((margin(&room, &of) - 0.05).abs() < 1e-12);
        let moved = ([0.05, 0.0, 0.0], [0.65, 0.1, 0.9]);
        assert!((margin(&room, &moved) + 0.15).abs() < 1e-12);
    }
}
