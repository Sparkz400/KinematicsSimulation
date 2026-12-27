//! The process force along a path (`effects.process_force`): what a cut or a bead of glue puts on the tool while it moves at a
//! feed (G1, G2, G3, a robot's move at a speed), given in the path's own directions. The constant force of the machine's own
//! axes (`process.force_<axis>_n`), which acts while the cycle dwells, acts along the feed moves too; rapids and dwells of a
//! program have neither (`Machine::set_feed_force`).

use sim_core::{AxisInfo, Config, ConfigError};

/// The forces in the path's directions, N: against the motion, to its left, and along the third axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathForce {
    pub tangential: f64,
    pub normal: f64,
    pub axial: f64,
}

pub(crate) const KEYS: [&str; 3] = ["process.force_tangential_n", "process.force_normal_n", "process.force_axial_n"];

/// The linear axes that span the path's directions: x, y and z, or those of them the machine has.
fn linear(axes: &[AxisInfo]) -> Vec<usize> {
    (0..axes.len()).filter(|i| axes[*i].unit == "m").take(3).collect()
}

impl PathForce {
    /// The config's, `None` with the effect off or on a machine without it. A force to the side needs two linear axes, one
    /// along the third axis three; a machine without a force per axis (a press, whose force is a table) takes none.
    pub fn of(cfg: &Config, axes: &[AxisInfo]) -> Result<Option<Self>, ConfigError> {
        if cfg.get("effects.process_force").is_err() || !cfg.bool("effects.process_force")? {
            return Ok(None);
        }
        let taken = axes.iter().any(|a| cfg.get(&format!("process.force_{}_n", a.id)).is_ok());
        let mut at = [0.0; 3];
        for (k, key) in KEYS.into_iter().enumerate() {
            if cfg.get(key).is_ok() {
                at[k] = cfg.f64(key)?;
                if !at[k].is_finite() || (at[k] != 0.0 && (!taken || linear(axes).len() < k + 1)) {
                    return Err(ConfigError::Invalid(key.into()));
                }
            }
        }
        Ok(Some(Self::from_values(at)))
    }

    pub(crate) fn from_values([tangential, normal, axial]: [f64; 3]) -> Self {
        Self { tangential, normal, axial }
    }

    /// The force on each axis while the tool moves at `speed`. Left of the motion is seen as the path reads an arc: with the
    /// first axis to the right and the second up; on three axes a motion along the third alone has no side.
    pub fn on(&self, axes: &[AxisInfo], speed: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; axes.len()];
        let along = linear(axes);
        let v: Vec<f64> = along.iter().map(|i| speed[*i]).collect();
        let size = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        // At rest there is no direction to push against.
        if size < 1e-9 {
            return out;
        }
        along.iter().zip(&v).for_each(|(i, v)| out[*i] -= self.tangential * v / size);
        if let [a, b, ..] = along[..] {
            let flat = v[0].hypot(v[1]);
            if flat > 1e-9 * size {
                out[a] -= self.normal * v[1] / flat;
                out[b] += self.normal * v[0] / flat;
            }
        }
        if let [_, _, c] = along[..] {
            out[c] += self.axial;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axis(id: &'static str) -> AxisInfo {
        AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 1.0, max_acc: 10.0, max_jerk: 1000.0 }
    }

    /// Moving along (3, 4) the unit tangent is (0.6, 0.8) and left of it (-0.8, 0.6): 100 N against the motion and 50 N to
    /// the left are (-60 - 40, -80 + 30) = (-100, -50) N, and 20 N along the third axis stay. On one axis only the
    /// tangential force acts, against either direction.
    #[test]
    fn the_force_follows_the_direction_of_the_path() {
        let force = PathForce { tangential: 100.0, normal: 50.0, axial: 20.0 };
        let on = force.on(&[axis("x"), axis("y"), axis("z")], &[0.3, 0.4, 0.0]);
        assert!(on.iter().zip([-100.0, -50.0, 20.0]).all(|(a, b)| (a - b).abs() < 1e-9), "{on:?}");
        assert_eq!(force.on(&[axis("x")], &[-0.2]), [100.0]);
        assert_eq!(force.on(&[axis("x"), axis("z")], &[0.0, 0.0]), [0.0, 0.0]);
    }
}
