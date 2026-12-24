//! The delta with a rod or an upper arm broken (`Machine::set_fault`: `rod.<n>`/`rod_break`, `arm.<motor>`/`arm_break`, both from
//! severity 0.5).
//!
//! The model of the whole machine has no platform of its own: three arm angles place it, level. From the break on the platform is a
//! rigid body on the rods it has left (`sim_components::loose`), with 13 states after all others. They are there only where the
//! config asks for such a break, and zero until it comes. The coordinates are then the arms' angles (bending arms: the elbows'
//! angles and moves), the platform's velocity and its spin. A rod that is there and not as it was built (`loose::Loose::flawed_rod_parts`)
//! has the platform a body of its own too. What the forearms' two models put at the elbow and at the platform is
//! taken off there, each rod left being the slender rod it is.
//!
//! A broken arm keeps `fault_law.link_break_at` of its tube, without its bend; the rest falls with the arm's two rods. The platform's
//! inertia is a disc's out to its ball joints, the payload a point at its centre. Rods 2 n - 1 and 2 n are arm n's.

use super::*;
use sim_components::chain::Lu;
use sim_components::fallen::Fallen;
use sim_components::loose::{Loose, Pose, Rod, STATES, Top, followed, reduced};

/// The arms' angles (or elbows'), their moves out of plane, the platform's velocity and spin.
const N: usize = 12;

pub(super) struct Broken {
    pub(super) loose: Loose,
    /// Per arm: broken; and how much of it is left.
    pub(super) stub: [bool; 3],
    break_at: f64,
    /// An arm's own inertia about its shoulder and first moment, whole.
    arm: (f64, f64),
}

impl Broken {
    /// Where the config asks for such a break; `arm` is one arm's inertia about its shoulder and its first moment.
    pub(super) fn of(cfg: &Config, delta: &Delta, arm: (f64, f64)) -> Result<Option<Self>, ConfigError> {
        // The platform and its rods' joints, level at the origin.
        let joints = (0..3).flat_map(|i| {
            delta.legs.rods(i, 0.0, 0.0, [0.0; 3], delta.platform_radius, delta.rod_spacing).map(|(_, at)| at)
        });
        let rods: Vec<Rod> = joints.map(|on| Rod { on, length: delta.legs.lb, mass: 0.5 * delta.m_forearms }).collect();
        let platform = delta.m_platform - 3.0 * ((1.0 - delta.forearm_share) * delta.m_forearms - delta.m_rod_middle);
        let kinds = ["rod_break", "arm_break"];
        let Some(loose) = Loose::from_config(cfg, &kinds, rods, platform, delta.axes[2].min)? else { return Ok(None) };
        let break_at = sim_components::inject::law(cfg, "link_break_at")?.min(1.0);
        Ok(Some(Self { loose, stub: [false; 3], break_at, arm }))
    }
}

/// An arm's inertia and first moment at its root and at its elbow, the tube's coupling of the two, and the mass that moves with
/// the elbow out of the arm's plane; without the rods.
struct ArmLoad {
    root: (f64, f64),
    tip: (f64, f64),
    coupling: f64,
    lateral: f64,
}

impl Delta {
    /// Where the platform's own states start.
    pub fn loose_at(&self) -> Option<usize> {
        self.broken.as_ref().map(|_| self.bend_at() + if self.bending.is_some() { 12 } else { 0 })
    }

    /// The platform as a body of its own, once a rod or an arm has broken.
    pub(super) fn loose_pose(&self, s: &[f64]) -> Option<Pose> {
        self.broken.as_ref().zip(self.loose_at()).and_then(|(b, at)| Pose::of(&s[at..at + b.loose.states()]))
    }

    fn broken(&self) -> &Broken {
        self.broken.as_ref().expect("a loose platform is a broken machine's")
    }

    fn is_stub(&self, i: usize) -> bool {
        self.broken().stub[i]
    }

    fn arm_load(&self, i: usize) -> ArmLoad {
        let b = self.broken();
        if b.stub[i] {
            let at = b.break_at;
            let root = (b.arm.0 * at.powi(3), b.arm.1 * at * at);
            return ArmLoad { root, tip: (0.0, 0.0), coupling: 0.0, lateral: 0.0 };
        }
        let (la, rods) = (self.legs.la, self.forearm_share * self.m_forearms);
        ArmLoad {
            root: (self.root_inertia, self.root_moment),
            tip: (self.tip_inertia - la * la * rods, self.tip_moment - la * rods),
            coupling: self.tube_coupling,
            lateral: self.m_lateral - rods,
        }
    }

    /// The rods' joints at the elbows, two per arm.
    fn tops(&self, s: &[f64]) -> [Top<N>; 6] {
        let ((t, w), (y, _)) = (self.elbows(s), self.lateral(s));
        std::array::from_fn(|r| {
            let i = r / 2;
            let ([_, d1, d2], axis) = (self.legs.elbow(i, t[i]), self.legs.tangent(i));
            let mut jac = [[0.0; N]; 3];
            for k in 0..3 {
                jac[k][i] = d1[k];
                // Rigid arms have no moves out of their planes.
                jac[k][3 + i] = if self.bending.is_some() { axis[k] } else { 0.0 };
            }
            let ends = self.legs.rods(i, t[i], y[i], [0.0; 3], self.platform_radius, self.rod_spacing);
            Top { at: ends[r % 2].0, jac, accel: d2.map(|v| v * w[i] * w[i]) }
        })
    }

    fn speeds(&self, s: &[f64], pose: &Pose) -> [f64; N] {
        let ((_, w), (_, yv)) = (self.elbows(s), self.lateral(s));
        std::array::from_fn(|c| match c / 3 {
            0 => w[c],
            1 => yv[c - 3],
            2 => pose.velocity[c - 6],
            _ => pose.spin[c - 9],
        })
    }

    fn carried(&self) -> f64 {
        self.payload_share * self.m_payload
    }

    /// M q'' = f of all that hangs on the arms' joints (rigid arms: with the arms) or on their tubes (bending ones).
    fn loose_system(&self, s: &[f64], pose: &Pose) -> ([[f64; N]; N], [f64; N]) {
        let ((t, _), (bend, rate), (y, yv)) = (self.elbows(s), self.bend(s), self.lateral(s));
        let (mut mass, mut f) = ([[0.0; N]; N], [0.0; N]);
        for i in 0..3 {
            let load = self.arm_load(i);
            let (inertia, moment) = match self.bending {
                None => (load.root.0 + load.tip.0 + 2.0 * load.coupling, load.root.1 + load.tip.1),
                Some(_) => load.tip,
            };
            // (A coordinate that is none, a stub's elbow or a rigid arm's move: 1, alone.)
            mass[i][i] = if inertia > 0.0 { inertia } else { 1.0 };
            mass[3 + i][3 + i] = if load.lateral > 0.0 && self.bending.is_some() { load.lateral } else { 1.0 };
            f[i] = self.g * moment * t[i].cos();
            if let (Some(b), false) = (self.bending, self.is_stub(i)) {
                f[i] -= b.k * bend[i] + b.c * rate[i];
                f[3 + i] -= b.k_lateral * y[i] + b.c_lateral * yv[i];
            }
        }
        let mut force = self.tool_push;
        if let Some(drag) = &self.drag {
            let by = drag.force(pose.at, pose.velocity);
            (0..3).for_each(|k| force[k] += by[k]);
        }
        let (tops, speeds) = (self.tops(s), self.speeds(s, pose));
        self.broken().loose.assemble(pose, &tops, &speeds, self.carried(), self.g, force, &mut mass, &mut f);
        (mass, f)
    }

    /// `joint_load` with the platform loose: the rest of the machine solved for, so that the joints see it as a mass matrix and a
    /// load, M_j = ((M^-1)_jj)^-1. In the gravity the arms' own weight, the rods' pull with the velocity terms.
    pub(super) fn loose_joint_load(&self, s: &[f64], pose: &Pose) -> (M3, V3, V3) {
        let (t, _) = self.arms(s);
        let (m, f) = self.loose_system(s, pose);
        let r = reduced(&m, &f);
        let loads: [ArmLoad; 3] = std::array::from_fn(|i| self.arm_load(i));
        let Some(b) = self.bending else {
            let gravity: V3 = std::array::from_fn(|i| self.g * (loads[i].root.1 + loads[i].tip.1) * t[i].cos());
            return (r.mass, std::array::from_fn(|i| gravity[i] - r.load[i]), gravity);
        };
        let (bend, rate) = self.bend(s);
        let mass = std::array::from_fn(|i| {
            std::array::from_fn(|c| {
                let own = if i == c { loads[i].root.0 } else { 0.0 };
                own - loads[i].coupling * loads[c].coupling * r.inverse[i][c]
            })
        });
        let gravity = std::array::from_fn(|i| self.g * loads[i].root.1 * t[i].cos());
        let velocity = std::array::from_fn(|i| {
            let spring = if self.is_stub(i) { 0.0 } else { b.k * bend[i] + b.c * rate[i] };
            loads[i].coupling * r.free[i] - spring
        });
        (mass, velocity, gravity)
    }

    /// `bend_rates` with the platform loose, and the platform's own rates.
    pub(super) fn loose_rates(&self, s: &[f64], pose: &Pose, acc: V3, out: &mut [f64]) {
        let (m, mut f) = self.loose_system(s, pose);
        let q = if self.bending.is_some() {
            (0..3).for_each(|i| f[i] -= self.arm_load(i).coupling * acc[i]);
            Lu::new(&m).and_then(|lu| lu.solve(f)).unwrap_or([f64::NAN; N])
        } else {
            followed(m, f, acc)
        };
        if self.bending.is_some() {
            let ((_, rate), (_, yv), at) = (self.bend(s), self.lateral(s), self.bend_at());
            for i in 0..3 {
                let of = |rate: f64, acc: f64| if self.is_stub(i) { [0.0; 2] } else { [rate, acc] };
                [out[at + i], out[at + 3 + i]] = of(rate[i], q[i] - acc[i]);
                [out[at + 6 + i], out[at + 9 + i]] = of(yv[i], q[3 + i]);
            }
        }
        let at = self.loose_at().expect("a loose platform has its states");
        let (platform, rods) = out[at..at + self.broken().loose.states()].split_at_mut(STATES);
        pose.rates(&s[at..at + STATES], &q[6..], platform);
        self.broken().loose.rod_rates(pose, &self.tops(s), &self.speeds(s, pose), self.g, rods);
    }

    /// The kinetic and potential energy of the arms (rotors not), the platform and the rods left, the rods' elastic energy, and
    /// what the rods' dampers take, W.
    pub(super) fn loose_energy(&self, s: &[f64], pose: &Pose) -> ([f64; 3], f64) {
        let ((t, w), (e, ew), (_, yv)) = (self.arms(s), self.elbows(s), self.lateral(s));
        let (tops, speeds) = (self.tops(s), self.speeds(s, pose));
        let (mut parts, loss) = self.broken().loose.energy(pose, &tops, &speeds, self.carried(), self.g);
        for i in 0..3 {
            let load = self.arm_load(i);
            parts[0] += 0.5 * (load.root.0 * w[i] * w[i] + load.tip.0 * ew[i] * ew[i] + load.lateral * yv[i] * yv[i])
                + load.coupling * w[i] * ew[i];
            parts[1] -= self.g * (load.root.1 * t[i].sin() + load.tip.1 * e[i].sin());
        }
        (parts, loss)
    }

    /// `frame_momentum` with the platform loose. (What a bent tube's sections carry out of the arm's plane is put at the elbow.)
    pub(super) fn loose_momentum(&self, s: &[f64], pose: &Pose) -> sim_core::FrameMomentum {
        use sim_components::base::{add_point, add_spin, add_turning};
        let mut f =
            sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], external_at: pose.at, ..Default::default() };
        let ((t, w), (e, ew), (_, yv)) = (self.arms(s), self.elbows(s), self.lateral(s));
        let (tops, speeds, rotor_speed) = (self.tops(s), self.speeds(s, pose), self.rotors(s).1);
        for (m, at, v) in self.broken().loose.points(pose, &tops, &speeds, self.carried()) {
            add_point(&mut f, m, at, v);
        }
        let spin = self.broken().loose.spin_momentum(pose);
        (0..3).for_each(|k| f.angular[k] += spin[k]);
        for i in 0..3 {
            let joint = self.legs.to_base(i, [self.base_radius, 0.0, 0.0]);
            let turn = |angle: f64| {
                let (sin, cos) = angle.sin_cos();
                (self.legs.to_base(i, [cos, 0.0, -sin]), self.legs.to_base(i, [-sin, 0.0, -cos]))
            };
            let (load, tangent) = (self.arm_load(i), self.legs.tangent(i));
            let ((dir, ddir), (tip, dtip)) = (turn(t[i]), turn(e[i]));
            add_turning(&mut f, joint, dir, ddir, w[i], load.root.0, load.root.1);
            add_turning(&mut f, joint, tip, dtip, ew[i], load.tip.0, load.tip.1);
            add_spin(&mut f, cross(dir, ddir), load.coupling, w[i] + ew[i]);
            let (at, v) = (tip.map(|v| self.legs.la * v), tangent.map(|v| v * yv[i]));
            let elbow: V3 = std::array::from_fn(|k| joint[k] + at[k]);
            add_point(&mut f, load.lateral, elbow, v);
            add_point(&mut f, -load.lateral, elbow, [0.0; 3]);
            add_spin(&mut f, tangent, self.joints[i].rotor_inertia, rotor_speed[i]);
        }
        f
    }

    /// The six rods as drawn, elbow to platform, `None` for one that is gone.
    pub(super) fn rod_lines(&self, s: &[f64]) -> Vec<Option<[V3; 2]>> {
        if let Some(pose) = self.loose_pose(s) {
            return self.broken().loose.lines(&pose, &self.tops(s));
        }
        let ((t, _), (y, _)) = (self.elbows(s), self.lateral(s));
        let p = self.pose_moved(t, y).0;
        (0..3)
            .flat_map(|k| self.legs.rods(k, t[k], y[k], p, self.platform_radius, self.rod_spacing))
            .map(|(from, to)| Some([from, to]))
            .collect()
    }

    /// Upper arm k as drawn: whole, or its stub.
    pub(super) fn arm_line(&self, k: usize, t: V3, y: V3) -> (V3, V3) {
        let (from, to) = self.arm(k, t, y);
        match &self.broken {
            Some(b) if b.stub[k] => (from, std::array::from_fn(|i| from[i] + b.break_at * (to[i] - from[i]))),
            _ => (from, to),
        }
    }

    /// The loose platform as drawn (it tilts): a spoke to each arm's rods, the payload under its middle, and what has come off.
    pub(super) fn loose_parts(&self, pose: &Pose, parts: &mut Vec<Part>) {
        let b = self.broken();
        b.loose.draw(pose, "platform", ROD_WIDTH, parts);
        if self.payload_share > 0.0 && self.m_payload > 0.0 {
            let at = pose.point([0.0, 0.0, -0.06]).0;
            parts.push(Part::new("payload", Shape::Box { size: [0.1, 0.1, 0.08] }, at, [0.2, 0.7, 0.3]));
        }
        b.loose.fallen.iter().filter(|(k, _)| *k >= 6).for_each(|(_, piece)| piece.draw(ARM_WIDTH, parts));
    }

    pub(super) fn break_parts(&self) -> Vec<sim_core::FaultPart> {
        let arms = self.motors.iter().map(|m| sim_core::FaultPart {
            id: format!("arm.{}", m.id),
            kinds: vec!["arm_break", "length_error"],
            needs: None,
        });
        Loose::flawed_rod_parts(6).chain(arms).collect()
    }

    /// `set_fault` for a rod or an arm; `None` where the part is neither.
    pub(super) fn set_break(&mut self, part: &str, kind: &str, severity: f64) -> Option<bool> {
        if Loose::rod_of(6, part).is_some() {
            return Loose::set_rod_fault(self.broken.as_mut().map(|b| &mut b.loose), 6, part, kind, severity);
        }
        let k = self.motors.iter().position(|m| part.strip_prefix("arm.") == Some(m.id))?;
        if kind == "length_error" {
            self.lengths.set_arm(k, severity);
            self.legs.longer = self.lengths.arms();
            return Some(true);
        }
        if kind != "arm_break" {
            return None;
        }
        let gone = severity >= 0.5;
        let Some(b) = &mut self.broken else { return Some(!gone) };
        b.stub[k] = gone;
        b.loose.lost[2 * k..2 * k + 2].fill(gone);
        b.loose.fallen.retain(|(piece, _)| gone || *piece != 6 + k);
        // (Also puts away the pieces of rods that are back.)
        b.loose.set_broken(2 * k, b.loose.is_broken(2 * k));
        Some(true)
    }

    /// The platform comes loose where it is, level, and what broke off falls.
    pub(super) fn come_loose(&mut self, s: &mut [f64]) {
        let Some(at) = self.loose_at() else { return };
        if !self.broken().loose.any_wrong() {
            return;
        }
        if self.loose_pose(s).is_none() {
            let (p, v) = self.platform(s);
            s[at..at + STATES].copy_from_slice(&Pose::level(p, v));
        }
        let Some(pose) = self.loose_pose(s) else { return };
        let (tops, speeds, ((t, w), (y, _))) = (self.tops(s), self.speeds(s, &pose), (self.elbows(s), self.lateral(s)));
        let b = self.broken();
        let mut off = Vec::new();
        for k in (0..3).filter(|&k| b.stub[k]) {
            let ((from, to), [_, d1, _]) = (self.arm(k, t, y), self.legs.elbow(k, t[k]));
            let along = |x: f64| -> V3 { std::array::from_fn(|i| from[i] + x * (to[i] - from[i])) };
            let middle = 0.5 * (1.0 + b.break_at);
            let spin = cross(sub(to, from), d1).map(|v| v * w[k] / self.legs.la.powi(2));
            let velocity = d1.map(|v| middle * v * w[k]);
            off.push((6 + k, Fallen::new(&[[along(b.break_at), to]], along(middle), velocity, spin, b.loose.floor)));
        }
        let stub = b.stub;
        if self.bending.is_some() {
            let at = self.bend_at();
            for k in (0..3).filter(|&k| stub[k]) {
                [at, at + 3, at + 6, at + 9].iter().for_each(|i| s[i + k] = 0.0);
            }
        }
        let b = self.broken.as_mut().expect("it has the platform's states");
        let rods = at + STATES..at + b.loose.states();
        b.loose.drop_rods(&pose, &tops, &speeds, &mut s[rods]);
        for (k, piece) in off {
            if !b.loose.fallen.iter().any(|(there, _)| *there == k) {
                b.loose.fallen.push((k, piece));
            }
        }
    }

    pub(super) fn loose_step(&mut self, s: &mut [f64], dt: f64) {
        let (at, g) = (self.loose_at(), self.g);
        if let (Some(at), Some(b)) = (at, &mut self.broken) {
            let own = at..at + b.loose.states();
            b.loose.step(&mut s[own], dt, g);
        }
    }
}
