//! A machine as rigid bodies on joints, for the files other programs read (MuJoCo, URDF): what `Machine::rigid_model`
//! gives. World frame: the machine's own, z up. SI units, joints in rad and m.

use crate::draw::M3;

/// The bodies in an order with every parent before its children, at the pose where all joints stand at zero.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Model {
    /// Along -z, m/s^2.
    pub gravity: f64,
    pub bodies: Vec<Body>,
    /// One per motor of the machine, in its order.
    pub motors: Vec<Motor>,
    /// What closes a chain of bodies into a loop: a point of one body held on a point of another.
    pub loops: Vec<Pin>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Body {
    pub name: String,
    /// `None`: the base.
    pub parent: Option<usize>,
    /// Its frame in the parent's.
    pub rot: M3,
    pub pos: [f64; 3],
    pub mass: f64,
    /// The centre of mass, and the inertia about it, in the body's frame.
    pub com: [f64; 3],
    pub inertia: M3,
    pub joint: Joint,
    /// What the gripper holds: it comes off.
    pub payload: bool,
}

/// How a body moves on its parent. Axes are unit vectors in the body's frame, at its origin.
#[derive(Debug, Clone, PartialEq)]
pub enum Joint {
    Fixed,
    /// Turns about or, `sliding`, moves along one axis.
    Axis(AxisJoint),
    /// Turns about its origin in every direction.
    Ball,
    /// Moves along x, y and z without turning.
    Free3,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AxisJoint {
    pub name: String,
    pub axis: [f64; 3],
    pub sliding: bool,
    pub range: Option<(f64, f64)>,
    /// The machine axis (`Machine::axes`) this joint is, where a tool axis is a joint.
    pub machine_axis: Option<usize>,
    /// What moves with the joint without being a body (idlers, belts), kg m^2 or kg.
    pub inertia: f64,
    pub viscous: f64,
    pub coulomb: f64,
}

/// A motor: its angle (a linear motor's travel) is the sum of the joints' positions times `per`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Motor {
    /// (body whose joint it moves, motor units per joint unit).
    pub per: Vec<(usize, f64)>,
    /// Rotor and gearbox input, kg m^2 (a linear motor's forcer, kg).
    pub inertia: f64,
    pub viscous: f64,
    pub coulomb: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Pin {
    pub body: usize,
    pub at: [f64; 3],
    pub onto: usize,
}

impl Model {
    /// The joint inertia of every body's joint with the motors' own seen through their gears; `None` where the motors
    /// couple two joints' inertias, which no file format's joint can hold.
    pub fn armatures(&self) -> Option<Vec<f64>> {
        let n = self.bodies.len();
        let mut all = vec![0.0; n * n];
        for m in &self.motors {
            for &(a, pa) in &m.per {
                for &(b, pb) in &m.per {
                    all[a * n + b] += pa * pb * m.inertia;
                }
            }
        }
        let diagonal: Vec<f64> = (0..n).map(|k| all[k * n + k]).collect();
        let most = diagonal.iter().copied().fold(0.0, f64::max);
        let coupled = (0..n).any(|a| (0..n).any(|b| a != b && all[a * n + b].abs() > 1e-9 * most));
        (!coupled).then(|| {
            diagonal.iter().zip(&self.bodies).map(|(d, b)| d + b.axis_joint().map_or(0.0, |j| j.inertia)).collect()
        })
    }
}

impl Body {
    /// What the body `parent` carries, in that body's frame.
    pub fn payload(parent: usize, mass: f64, com: [f64; 3], inertia: M3) -> Self {
        let (rot, pos) = ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0; 3]);
        let name = "carried-payload".into();
        Body { name, parent: Some(parent), rot, pos, mass, com, inertia, joint: Joint::Fixed, payload: true }
    }

    /// A body on `parent` at `pos`, unturned, its centre of mass on its origin and its inertia unknown (0): one that only
    /// slides.
    pub fn sliding(name: &str, parent: Option<usize>, mass: f64, joint: AxisJoint) -> Self {
        let payload = Body::payload(0, mass, [0.0; 3], [[0.0; 3]; 3]);
        Body {
            name: name.into(),
            parent,
            joint: Joint::Axis(AxisJoint { sliding: true, ..joint }),
            payload: false,
            ..payload
        }
    }
    pub fn axis_joint(&self) -> Option<&AxisJoint> {
        match &self.joint {
            Joint::Axis(j) => Some(j),
            _ => None,
        }
    }
}
