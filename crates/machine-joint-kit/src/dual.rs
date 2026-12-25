//! Two SCARA arms on one base (`dual-scara`): each is an `arm::Arm` of four joints (shoulder, elbow, quill, flange) from the
//! same URDF file, the first of the motors 1 to 4 at y = +`arms.spacing_m` / 2, the second of the motors 5 to 8 at the
//! other side. Both point along x at zero joints, their elbows outwards, so that the middle belongs to both.
//!
//! The tool is both flanges, (x, y, z, c, x2, y2, z2, c2); each arm's kinematics is the SCARA's closed form
//! (`tool::Scara`). On a base that stands the arms do not feel each other: M is block diagonal, h each arm's own; on one
//! that gives way (`effects.base_compliance`) they meet in its momentum. The grippers take turns: the cycle's `payload`
//! is the first arm's, and the second carries while the first does not.
//!
//! What keeps the arms apart is the plan: the check of the machine's own parts looks at every part of one arm against
//! every part of the other (`Mechanism::collision_arms`), and a move or cycle that brings them nearer than
//! `profile.min_clearance_m` is refused or fails `self-collision`.

use crate::arm::{self, Arm};
use crate::tool::Scara;
use crate::{axis, machine};
use sim_components::chain::{Mechanism, Moving, OnBase};
use sim_components::joint::RotaryJoint;
use sim_components::rigid::{IDENTITY, V3, add};
use sim_core::{Config, ConfigError, FrameMomentum, Machine, Part, RatingCheck, Scene, Shape, SignalInfo};

/// The joints of one arm.
const N: usize = 4;
const AXES: [(&str, &str, &str); 2 * N] = [
    ("x", "axis-x", "m"),
    ("y", "axis-y", "m"),
    ("z", "axis-z", "m"),
    ("c", "axis-tool-c", "rad"),
    ("x2", "axis-x2", "m"),
    ("y2", "axis-y2", "m"),
    ("z2", "axis-z2", "m"),
    ("c2", "axis-c2", "rad"),
];

#[derive(Clone)]
struct Dual {
    arms: [(Arm, Scara, V3); 2],
    max_condition: f64,
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let (dual, joints) = assemble(cfg)?;
    let (min, max) = (cfg.f64s("workspace.tool_min")?, cfg.f64s("workspace.tool_max")?);
    if min.len() != 2 * N || max.len() != 2 * N || min.iter().zip(&max).any(|(a, b)| !(a < b)) {
        return Err(ConfigError::Invalid("workspace.tool_min".into()));
    }
    let axes = AXES
        .iter()
        .enumerate()
        .map(|(k, (id, key, unit))| axis(cfg, id, key, unit, (min[k], max[k])))
        .collect::<Result<_, _>>()?;
    machine(cfg, dual, joints, axes)
}

type Joints = Vec<(RotaryJoint, Option<f64>, &'static str)>;

fn assemble(cfg: &Config) -> Result<(Dual, Joints), ConfigError> {
    // The arms' own extras are single coordinates of the machine: two of each are not wired up.
    sim_components::refuse_unmodelled(
        cfg,
        &["link_bending", "link_bending_reaction", "bar_elasticity", "bar_rocking", "payload_swing"],
    )?;
    let half = 0.5 * cfg.positive("arms.spacing_m")?;
    let chain = arm::chain(cfg)?;
    let ratios = cfg.f64s("arm.gear_ratios")?;
    let mut joints = Vec::new();
    let mut side = |first: usize, y: f64, elbow: f64| {
        let (arm, own, _) = arm::assemble(cfg, chain.clone(), ratios.clone(), first)?;
        let scara = Scara::new(&chain, elbow).filter(|_| own.len() == N);
        joints.extend(own);
        Ok((
            arm,
            scara.ok_or_else(|| ConfigError::Invalid("arm.urdf_file (a SCARA of four joints)".into()))?,
            [0.0, y, 0.0],
        ))
    };
    let arms = [side(0, half, -1.0)?, side(N, -half, 1.0)?];
    let mut dual = Dual { arms, max_condition: cfg.positive("workspace.max_condition_number")? };
    dual.set_payload_attached(true);
    Ok((dual, joints))
}

#[cfg(test)]
#[path = "dual_tests.rs"]
mod tests;

impl Dual {
    /// Each arm with its place and its own part of a list over all joints or axes.
    fn each<'a>(&'a self, of: &'a [f64]) -> impl Iterator<Item = (&'a (Arm, Scara, V3), &'a [f64])> {
        self.arms.iter().zip(of.chunks(N))
    }

    /// The arm that carries first: the check of the machine's own parts asks which of them are joined once for each number of
    /// parts (`collision_arms`), and that must not depend on which arm it is.
    fn order(&self) -> [usize; 2] {
        if self.arms[0].0.carries() { [0, 1] } else { [1, 0] }
    }

    fn draw(&self, order: &[usize], q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        for &k in order {
            let ((arm, _, at), q) = (&self.arms[k], &q[k * N..(k + 1) * N]);
            let own = |all: &'static str| if k == 0 { all } else { "axis-z2" };
            let mut one = Scene { exaggeration: out.exaggeration, ..Default::default() };
            let [r, w] = [rotors, rotor_speeds].map(|v| v.chunks(N).nth(k).unwrap_or(&[]));
            arm.scene(q, r, w, &mut one);
            // Without rotors: all that the collisions are looked for with.
            out.parts.extend(one.parts.into_iter().map(|p| p.carried(&IDENTITY, *at)));
            out.labels.extend(one.labels.into_iter().map(|mut l| {
                l.pos = add(l.pos, *at);
                if l.owner_key == "axis-z" {
                    l.owner_key = own("axis-z");
                }
                l
            }));
            out.frames.extend(one.frames.into_iter().map(|mut f| {
                f.id = format!("arm-{}-{}", k + 1, f.id);
                f.pos = add(f.pos, *at);
                f
            }));
            if k == 0 {
                out.tool = one.tool.map(|t| add(t, *at));
            }
        }
    }
}

impl Mechanism for Dual {
    fn as_it_is(&self) -> Option<Self> {
        Some(self.clone())
    }
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        mass.fill(0.0);
        for (k, ((arm, ..), q)) in self.each(q).enumerate() {
            let (mut own, at) = ([0.0; N * N], k * N);
            arm.dynamics(q, &qd[at..at + N], &mut own, &mut bias[at..at + N]);
            for r in 0..N {
                mass[(at + r) * 2 * N + at..][..N].copy_from_slice(&own[r * N..][..N]);
            }
        }
    }
    fn potential(&self, q: &[f64]) -> f64 {
        self.each(q).map(|((arm, ..), q)| arm.potential(q)).sum()
    }
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<FrameMomentum> {
        let mut whole = FrameMomentum::default();
        for (k, ((arm, _, at), q)) in self.each(q).enumerate() {
            let own = |v: &'_ [f64]| -> Vec<f64> { v[k * N..(k + 1) * N].to_vec() };
            let f = arm.frame_momentum(q, &own(qd), &own(rotor_spin))?.moved(*at);
            whole.mass += f.mass;
            whole.gravity = f.gravity;
            for i in 0..3 {
                whole.linear[i] += f.linear[i];
                whole.angular[i] += f.angular[i];
                whole.first_moment[i] += f.first_moment[i];
                (0..3).for_each(|j| whole.inertia[i][j] += f.inertia[i][j]);
            }
        }
        Some(whole)
    }
    /// Each arm about its own foot: momentum and force are the same there, the angular momentum gains d x p and the base's
    /// motion at the foot is its turn's more.
    fn on_base(
        &self,
        q: &[f64],
        qd: &[f64],
        rotor_spin: &[f64],
        nu: Option<&[f64; 6]>,
        joints: &mut [OnBase],
        rotors: &mut [OnBase],
    ) -> bool {
        self.each(q).enumerate().all(|(k, ((arm, _, at), q))| {
            let range = k * N..(k + 1) * N;
            let (mut j, mut r) = ([OnBase::default(); N], [OnBase::default(); N]);
            let there = nu.map(|nu| foot_motion(nu, *at));
            let known = arm.on_base(q, &qd[range.clone()], &rotor_spin[range.clone()], there.as_ref(), &mut j, &mut r);
            for (all, own) in [(&mut joints[range.clone()], j), (&mut rotors[range], r)] {
                all.iter_mut().zip(own).for_each(|(a, mut o)| {
                    let [x, y, z, ..] = o.momentum;
                    o.momentum[3] += at[1] * z - at[2] * y;
                    o.momentum[4] += at[2] * x - at[0] * z;
                    o.momentum[5] += at[0] * y - at[1] * x;
                    a.add(&o);
                });
            }
            known
        })
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.set_payload_share(if attached { 1.0 } else { 0.0 });
    }
    fn set_payload_share(&mut self, share: f64) {
        for ((arm, ..), share) in self.arms.iter_mut().zip([share, 1.0 - share]) {
            arm.set_payload_attached(share > 0.0);
            arm.set_payload_share(share);
        }
    }

    fn forward(&self, q: &[f64], tool: &mut [f64]) {
        for (((_, scara, at), q), tool) in self.each(q).zip(tool.chunks_mut(N)) {
            scara.forward(q, tool);
            tool.iter_mut().zip(at).for_each(|(t, a)| *t += a);
        }
    }
    fn inverse(&self, tool: &[f64], q: &mut [f64]) -> bool {
        self.each(tool).zip(q.chunks_mut(N)).all(|(((_, scara, at), tool), q)| {
            let local: [f64; N] = std::array::from_fn(|k| tool[k] - at.get(k).unwrap_or(&0.0));
            scara.inverse(&local, q)
        })
    }
    fn unreachable(&self, tool: &[f64], _slack: f64) -> Option<&'static str> {
        match self.condition(tool) {
            Some(c) if c <= self.max_condition => None,
            Some(c) if c.is_finite() => Some("error-arm-singularity"),
            _ => Some("error-arm-out-of-reach"),
        }
    }
    /// The worse of the two arms'.
    fn condition(&self, tool: &[f64]) -> Option<f64> {
        let mut q = [0.0; 2 * N];
        if !self.inverse(tool, &mut q) {
            return Some(f64::INFINITY);
        }
        Some(self.each(&q).map(|((_, scara, _), q)| scara.condition(q)).fold(0.0, f64::max))
    }
    fn tool_is_joints(&self) -> bool {
        false
    }
    fn base_shift(&self, tool: &[f64], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) -> bool {
        for (r, out) in tool.chunks(N).zip(out.chunks_mut(N)) {
            let moved = foot_motion(shift, std::array::from_fn(|k| r[k] - pivot[k]));
            let [x, y, z, _, _, c] = moved;
            out.copy_from_slice(&[x, y, z, c]);
        }
        true
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        self.arms.iter().flat_map(|(arm, ..)| arm.signal_infos()).collect()
    }
    fn signals(&self, q: &[f64], qd: &[f64], qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        for (k, ((arm, ..), q)) in self.each(q).enumerate() {
            let own = k * N..(k + 1) * N;
            arm.signals(q, &qd[own.clone()], &qdd[own.clone()], &force[own], out);
        }
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        self.arms.iter().flat_map(|(arm, ..)| arm.rating_checks()).collect()
    }

    fn collision_parts(&self) -> &'static [&'static str] {
        self.arms[0].0.collision_parts()
    }
    fn collision_links(&self) -> &'static [&'static str] {
        self.arms[0].0.collision_links()
    }
    /// Each arm's flange, and its payload while it carries one.
    fn collision_arms(&self, _boxes: usize) -> Vec<usize> {
        self.order().map(|k| 1 + usize::from(self.arms[k].0.carries())).to_vec()
    }
    fn forces(&self, moving: Moving, out: &mut Vec<sim_core::Arrow>) {
        for (k, ((arm, _, at), q)) in self.each(moving.q).enumerate() {
            let own = k * N..(k + 1) * N;
            let start = out.len();
            let push = if k == 0 { moving.push } else { [0.0; 3] };
            let [qd, qdd, force] = [moving.qd, moving.qdd, moving.force].map(|v| &v[own.clone()]);
            arm.forces(Moving { q, qd, qdd, force, push }, out);
            out[start..].iter_mut().for_each(|a| a.pos = add(a.pos, *at));
        }
    }
    fn stresses(&self, moving: Moving, parts: &mut [Part]) {
        let count = parts.iter().filter(|p| p.id == "link").count() / 2;
        let mut links = parts.iter_mut().filter(|p| p.id == "link");
        for (k, ((arm, ..), q)) in self.each(moving.q).enumerate() {
            let push = if k == 0 { moving.push } else { [0.0; 3] };
            let [qd, qdd, force] = [moving.qd, moving.qdd, moving.force].map(|v| &v[k * N..(k + 1) * N]);
            arm.link_stresses(Moving { q, qd, qdd, force, push }, &mut links.by_ref().take(count));
        }
    }
    fn solids(&self, q: &[f64], _: &[f64], _: &[f64], out: &mut Scene) {
        self.draw(&self.order(), q, &[], &[], out);
    }
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let long = 2.0 * self.arms[0].2[1] + 0.4;
        let plate = Shape::Box { size: [0.4, long, 0.04] };
        out.parts.push(Part::new("base", plate, [0.0, 0.0, -0.07], [0.62, 0.64, 0.68]));
        // What comes after an arm's flange (gripper, payload, hoses) goes from one arm to the other: last, so that every other
        // part keeps its place in the list.
        let mut hands = Vec::new();
        for k in 0..2 {
            let from = out.parts.len();
            self.draw(&[k], q, rotors, rotor_speeds, out);
            if let Some(hand) = out.parts[from..].iter().position(|p| p.id == "flange") {
                hands.extend(out.parts.split_off(from + hand + 1));
            }
        }
        out.parts.extend(hands);
    }
    /// The first arm's flange.
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some([tool[0], tool[1], tool[2]])
    }
}

/// A small motion of a frame (translation, turn) at the point `r` of it: u + theta x r, and the same turn.
fn foot_motion(nu: &[f64; 6], r: V3) -> [f64; 6] {
    let [x, y, z, a, b, c] = *nu;
    [x + b * r[2] - c * r[1], y + c * r[0] - a * r[2], z + a * r[1] - b * r[0], a, b, c]
}
