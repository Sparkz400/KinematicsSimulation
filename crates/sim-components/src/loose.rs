//! The platform of a parallel robot that has lost rods: a rigid body hung on the rods it still has.
//!
//! Whole, such a machine's platform follows from its drives (three arm angles or carriages put it somewhere, level): there is no
//! state for it, nor a rod in the equations. With a rod gone the platform turns, so from the break on it is a body of its own with
//! 13 states (`STATES`: place, velocity, orientation as a quaternion, spin), and each rod left is what a rod between two ball
//! joints is: a stiff spring with a damper along its line, k (L - L0) + c L', that pushes as well as pulls. (Penalty rather than
//! Lagrange multipliers: no redundant or lost constraint can make the equations singular, and carbon rods are springs. With 5 MN/m
//! on the machines' 0.1 to 1 kg the stiffest mode turns by w h = 0.1 rad in a step of 15.6 us, which the Runge-Kutta step
//! follows to 1e-7.)
//!
//! A rod is slender and uniform: a sixth of its mass at each end and two thirds at its middle hold its momentum and energy
//! exactly, but for its spin about its own line, which is left out. The joints it hangs from at the top are points of the machine,
//! given with their Jacobians, so that the machine's coordinates and the platform's six make one system M q'' = f
//! (`Loose::assemble`), the platform's velocity and spin its last six.
//!
//! The same platform hangs on rods that are all there and not as they were built (`ROD_KINDS`):
//!
//! - `bent`: a bow of e = severity x `rod_bow_at_full_m` in its middle, a half sine: its ends come nearer by (pi e)^2 / 4 L and it gives
//!   e^2 L / 2 E I more per N along its line (the bending energy of a strut bowed like that).
//! - `length_error`: made too long by severity x `rod_length_error_at_full_m`.
//! - `joint_seized`: its ball joint on the platform grips with a moment of severity x `joint_grip_at_full_nm` against turning, on the
//!   platform and, over the rod's length, on its two ends.
//! - `joint_worn`: that joint has a clearance of severity x `socket_play_at_full_m` all round, and lets go of a rod that pulls with
//!   more than `worn_socket_hold_at_full_n` / severity.
//! - `springs_weak`: the pair of springs that keeps its socket on the ball holds against a pull of `rod_springs_hold_at_full_n` /
//!   severity. Beyond it the socket lifts off the ball, further than `socket_depth_m` for good.
//! - `joint_released`, from severity 0.5: that joint is apart, the rod hangs on its upper one.
//!
//! In the last three the rod is a body of its own (`Ends`): a slender rod with its two ends as coordinates, 12 states, tied to the two
//! joints by springs, three in a row (joint, rod, joint) as stiff as the one rod of the others. It has them after the platform's.
//!
//! Not modelled: the angle a ball joint comes apart at, and the rods meeting each other or the arms.

use sim_core::{Config, ConfigError, FaultPart, Part};

use crate::chain::{Lu, inverse3};
use crate::fallen::Fallen;
use crate::rigid::{M3, V3, add, cross, dot, matmul, mul, transpose};

/// The platform's states: place 0..3, velocity 3..6, quaternion (w, x, y, z) 6..10, spin 10..13. All zero while the platform is
/// still held by all its rods; a quaternion that is none (zero) says so.
pub const STATES: usize = 13;
/// A free rod's states: its upper and lower end, their velocities. All zero while it is none.
const ROD_STATES: usize = 12;
/// The most rods a platform hangs on.
const RODS: usize = 6;

/// What can be wrong with a rod that is still there, with its law; the first of `FREE_KINDS` on it is a body of its own.
const FREE_KINDS: [&str; 3] = ["joint_worn", "springs_weak", "joint_released"];
const HELD_KINDS: [&str; 3] = ["bent", "length_error", "joint_seized"];

/// The rate at which a seized joint turns when its friction is three quarters of its whole, rad/s.
const GRIP_SMOOTHING: f64 = 0.05;

#[derive(Debug, Clone)]
pub struct Rod {
    /// Its ball joint on the platform, from the platform's centre, in the platform's frame.
    pub on: V3,
    pub length: f64,
    pub mass: f64,
}

/// A rod's joint on the machine: where it is, its Jacobian by the N coordinates (the platform's six columns zero) and its
/// acceleration at none of theirs.
#[derive(Debug, Clone, Copy)]
pub struct Top<const N: usize> {
    pub at: V3,
    pub jac: [[f64; N]; 3],
    pub accel: V3,
}

/// What is wrong with a rod.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Flaw {
    /// Its bow and what it is too long by, m.
    bow: f64,
    longer: f64,
    /// Of its joint on the platform: the moment it grips with, its clearance, the pull at which it lets go, the pull its springs hold.
    grip: f64,
    play: f64,
    lets_go: f64,
    hold: f64,
    apart: bool,
}

const SOUND: Flaw =
    Flaw { bow: 0.0, longer: 0.0, grip: 0.0, play: 0.0, lets_go: f64::INFINITY, hold: f64::INFINITY, apart: false };

impl Flaw {
    /// The rod is not tied to its joints as the others are.
    fn free(&self) -> bool {
        self.play > 0.0 || self.hold.is_finite() || self.apart
    }
}

/// The laws of `ROD_KINDS`.
#[derive(Debug, Clone, Copy)]
struct Laws {
    bow: f64,
    bending: f64,
    longer: f64,
    grip: f64,
    play: f64,
    lets_go: f64,
    hold: f64,
    depth: f64,
}

/// A free rod's upper and lower end and their velocities.
type Ends = [V3; 4];

#[derive(Debug, Clone)]
pub struct Loose {
    pub rods: Vec<Rod>,
    flaws: Vec<Flaw>,
    laws: Laws,
    /// The rods whose joint has come apart under load, and stays so.
    parted: Vec<bool>,
    /// The config asks for one of `FREE_KINDS`: the rods have states.
    with_ends: bool,
    /// Which of them are broken (`rod_break`), and which went with a broken arm.
    broken: Vec<bool>,
    pub lost: Vec<bool>,
    /// Along a rod, N/m and N s/m (`fault_law.rod_axial_stiffness_n_m`, `rod_axial_damping_n_s_m`).
    pub stiffness: f64,
    pub damping: f64,
    /// The platform's inertia about its own axes, without the payload (a point at its centre), kg m^2.
    inertia: V3,
    /// Its mass, without the payload and the rods.
    platform: f64,
    /// What has come off, by its rod's place (an arm: the rods' number and the arm's place), and the floor it falls to.
    pub fallen: Vec<(usize, Fallen)>,
    pub floor: f64,
    /// Half a rod's thickness, m.
    pub radius: f64,
}

/// The platform as its states have it.
#[derive(Debug, Clone, Copy)]
pub struct Pose {
    pub at: V3,
    pub velocity: V3,
    pub rot: M3,
    pub spin: V3,
    /// The rods that are bodies of their own.
    ends: [Option<Ends>; RODS],
}

impl Pose {
    /// Of the platform's 13 states, and the rods' where they have some; `None` while all its rods hold it.
    pub fn of(s: &[f64]) -> Option<Self> {
        let norm2: f64 = s[6..10].iter().map(|v| v * v).sum();
        // (An analysis shifts each state a little from there: `analysis::shapes`; a loose platform's quaternion has the norm 1.)
        if norm2 < 0.25 {
            return None;
        }
        let k = norm2.sqrt().recip();
        let [w, x, y, z] = [s[6] * k, s[7] * k, s[8] * k, s[9] * k];
        Some(Self {
            at: [s[0], s[1], s[2]],
            velocity: [s[3], s[4], s[5]],
            rot: [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
            ],
            spin: [s[10], s[11], s[12]],
            ends: std::array::from_fn(|r| {
                let own = s.get(STATES + r * ROD_STATES..STATES + (r + 1) * ROD_STATES)?;
                let ends: Ends = std::array::from_fn(|k| [own[3 * k], own[3 * k + 1], own[3 * k + 2]]);
                let line = sub(ends[1], ends[0]);
                // (As above: an analysis shifts zeros a little.)
                (dot(line, line) > 1e-4).then_some(ends)
            }),
        })
    }

    /// The states of a level platform at `at`, moving at `velocity`.
    pub fn level(at: V3, velocity: V3) -> [f64; STATES] {
        let mut s = [0.0; STATES];
        s[..3].copy_from_slice(&at);
        s[3..6].copy_from_slice(&velocity);
        s[6] = 1.0;
        s
    }

    /// The platform's rates, with its acceleration and angular acceleration `acc`.
    pub fn rates(&self, s: &[f64], acc: &[f64], out: &mut [f64]) {
        out[..3].copy_from_slice(&self.velocity);
        out[3..6].copy_from_slice(&acc[..3]);
        let ([w, x, y, z], [a, b, c]) = ([s[6], s[7], s[8], s[9]], self.spin);
        // q' = (0, spin) q / 2, the spin in the machine's frame.
        out[6] = -0.5 * (a * x + b * y + c * z);
        out[7] = 0.5 * (a * w + b * z - c * y);
        out[8] = 0.5 * (b * w + c * x - a * z);
        out[9] = 0.5 * (c * w + a * y - b * x);
        out[10..13].copy_from_slice(&acc[3..6]);
    }

    /// The point `on` of the platform (its frame) and that point's velocity.
    pub fn point(&self, on: V3) -> (V3, V3) {
        let arm = mul(&self.rot, on);
        (add(self.at, arm), add(self.velocity, cross(self.spin, arm)))
    }
}

/// A free rod's hold on a joint: the force on the joint, on the rod's end there and on its other one; what it holds, J, and takes, W.
#[derive(Debug, Clone, Copy, Default)]
struct Tie {
    on_joint: V3,
    on_end: V3,
    on_other: V3,
    energy: f64,
    loss: f64,
}

impl Tie {
    /// A ball in its socket with the clearance `play`: the joint `d` away from the rod's end and moving off at `rate`.
    fn ball(k: f64, c: f64, play: f64, d: V3, rate: V3) -> Self {
        let far = dot(d, d).sqrt();
        if play == 0.0 {
            let (spring, damper) = (d.map(|x| k * x), rate.map(|x| c * x));
            let on_end = add(spring, damper);
            let (energy, loss) = (0.5 * k * far * far, dot(damper, rate));
            return Self { on_joint: on_end.map(|x| -x), on_end, on_other: [0.0; 3], energy, loss };
        }
        if far <= play {
            return Self::default();
        }
        let n = d.map(|x| x / far);
        let (spring, speed) = (k * (far - play), dot(n, rate));
        // (It pushes back and never holds on.)
        let damper = (c * speed).max(-spring);
        let on_end = n.map(|x| (spring + damper) * x);
        Self {
            on_joint: on_end.map(|x| -x),
            on_end,
            on_other: [0.0; 3],
            energy: 0.5 * spring * spring / k,
            loss: damper * speed,
        }
    }
}

/// Keeps the quaternion of the 13 states a unit one, once a step.
pub fn normalise(s: &mut [f64]) {
    let norm = s[6..10].iter().map(|v| v * v).sum::<f64>().sqrt();
    if norm > 0.0 {
        s[6..10].iter_mut().for_each(|v| *v /= norm);
    }
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// M q'' = f solved, seen from its first three coordinates, the drives': their mass matrix with the rest free to follow,
/// ((M^-1)_dd)^-1, and the load on them, that times (M^-1 f)_d; the inverse and M^-1 f.
pub struct Reduced<const N: usize> {
    pub mass: M3,
    pub load: V3,
    pub inverse: [[f64; N]; N],
    pub free: [f64; N],
}

/// NaN where M is singular.
pub fn reduced<const N: usize>(m: &[[f64; N]; N], f: &[f64; N]) -> Reduced<N> {
    let inverse = Lu::new(m).and_then(|lu| lu.inverse()).unwrap_or([[f64::NAN; N]; N]);
    let free: [f64; N] = std::array::from_fn(|r| (0..N).map(|c| inverse[r][c] * f[c]).sum());
    let drives: M3 = std::array::from_fn(|r| std::array::from_fn(|c| inverse[r][c]));
    let mass = inverse3(&drives).unwrap_or([[f64::NAN; 3]; 3]);
    Reduced { mass, load: mul(&mass, [free[0], free[1], free[2]]), inverse, free }
}

/// q'' of M q'' = f with the first three known.
pub fn followed<const N: usize>(mut m: [[f64; N]; N], mut f: [f64; N], acc: V3) -> [f64; N] {
    for i in 0..3 {
        m[i] = std::array::from_fn(|c| if c == i { 1.0 } else { 0.0 });
        f[i] = acc[i];
    }
    Lu::new(&m).and_then(|lu| lu.solve(f)).unwrap_or([f64::NAN; N])
}

/// A point mass into M q'' = f: its Jacobian, its acceleration at none of the coordinates', its weight. (Few coordinates move a
/// point: only theirs are touched.)
fn add_point<const N: usize>(
    m: f64,
    jac: &[[f64; N]; 3],
    accel: V3,
    g: f64,
    mass: &mut [[f64; N]; N],
    f: &mut [f64; N],
) {
    let a = [accel[0], accel[1], accel[2] + g];
    let moves = |c: &usize| jac.iter().any(|row| row[*c] != 0.0);
    for r in (0..N).filter(moves) {
        for c in (0..N).filter(moves) {
            mass[r][c] += m * (0..3).map(|k| jac[k][r] * jac[k][c]).sum::<f64>();
        }
        f[r] -= m * (0..3).map(|k| jac[k][r] * a[k]).sum::<f64>();
    }
}

/// The force `force` at the point of the Jacobian `jac` onto the coordinates.
pub fn push<const N: usize>(jac: &[[f64; N]; 3], force: V3, f: &mut [f64; N]) {
    for r in 0..N {
        f[r] += (0..3).map(|k| jac[k][r] * force[k]).sum::<f64>();
    }
}

impl Loose {
    /// Of a platform of `platform` kg without its rods, where the config asks for one of the breaks `kinds` or a rod's own. Its
    /// inertia is a uniform disc's out to its ball joints (at least 20 mm). `radius` is a rod's and `floor` the floor's height.
    pub fn from_config(
        cfg: &Config,
        kinds: &[&str],
        rods: Vec<Rod>,
        platform: f64,
        [radius, floor]: [f64; 2],
    ) -> Result<Option<Self>, ConfigError> {
        use crate::inject::{asked_for, law};
        let with_ends = FREE_KINDS.iter().any(|kind| asked_for(cfg, kind));
        if !with_ends && !kinds.iter().chain(&HELD_KINDS).any(|kind| asked_for(cfg, kind)) {
            return Ok(None);
        }
        let r2 = rods.iter().map(|r| r.on[0].powi(2) + r.on[1].powi(2)).fold(4e-4, f64::max);
        Ok(Some(Self {
            broken: vec![false; rods.len()],
            lost: vec![false; rods.len()],
            flaws: vec![SOUND; rods.len()],
            parted: vec![false; rods.len()],
            with_ends,
            laws: Laws {
                bow: law(cfg, "rod_bow_at_full_m")?,
                bending: law(cfg, "rod_bending_stiffness_nm2")?,
                longer: law(cfg, "rod_length_error_at_full_m")?,
                grip: law(cfg, "joint_grip_at_full_nm")?,
                play: law(cfg, "socket_play_at_full_m")?,
                lets_go: law(cfg, "worn_socket_hold_at_full_n")?,
                hold: law(cfg, "rod_springs_hold_at_full_n")?,
                depth: law(cfg, "socket_depth_m")?,
            },
            rods,
            stiffness: law(cfg, "rod_axial_stiffness_n_m")?,
            damping: law(cfg, "rod_axial_damping_n_s_m")?,
            inertia: [0.25, 0.25, 0.5].map(|k| k * platform * r2),
            platform,
            fallen: Vec::new(),
            floor,
            radius,
        }))
    }

    /// `rod.1` to `rod.<n>` (`Machine::fault_parts`).
    pub fn rod_parts(n: usize) -> impl Iterator<Item = FaultPart> {
        (1..=n).map(|k| FaultPart { id: format!("rod.{k}"), kinds: vec!["rod_break"], needs: None })
    }

    /// The same with what a rod of a platform modelled here can have beside.
    pub fn flawed_rod_parts(n: usize) -> impl Iterator<Item = FaultPart> {
        let kinds = [&["rod_break"][..], &HELD_KINDS, &FREE_KINDS].concat();
        Self::rod_parts(n).map(move |p| FaultPart { kinds: kinds.clone(), ..p })
    }

    /// The states of the platform and its rods.
    pub fn states(&self) -> usize {
        STATES + if self.with_ends { ROD_STATES * self.rods.len() } else { 0 }
    }

    /// `set_fault` of a rod for all of `flawed_rod_parts`, `None` where it is none of them; `loose` is `None` where the config asks
    /// for none, which then is at severity 0.
    pub fn set_rod_fault(loose: Option<&mut Self>, n: usize, part: &str, kind: &str, severity: f64) -> Option<bool> {
        let rod = Self::rod_of(n, part)?;
        let known = kind == "rod_break" || HELD_KINDS.contains(&kind) || FREE_KINDS.contains(&kind);
        let Some(own) = loose else {
            return known.then_some(severity == 0.0 || (kind == "rod_break" && severity < 0.5));
        };
        if kind == "rod_break" {
            own.set_broken(rod, severity >= 0.5);
            return Some(true);
        }
        let (law, flaw) = (own.laws, &mut own.flaws[rod]);
        // (At severity 0 no limit.)
        match kind {
            "bent" => flaw.bow = severity * law.bow,
            "length_error" => flaw.longer = severity * law.longer,
            "joint_seized" => flaw.grip = severity * law.grip,
            "joint_worn" => (flaw.play, flaw.lets_go) = (severity * law.play, law.lets_go / severity),
            "springs_weak" => flaw.hold = law.hold / severity,
            "joint_released" => flaw.apart = severity >= 0.5,
            _ => return None,
        }
        if !own.flaws[rod].free() {
            own.parted[rod] = false;
        }
        Some(true)
    }

    /// Something is wrong with a rod, so the platform is a body of its own.
    pub fn any_wrong(&self) -> bool {
        self.any_gone() || self.flaws.iter().any(|f| *f != SOUND)
    }

    /// Rod r's length and stiffness as they are.
    fn line(&self, r: usize) -> (f64, f64) {
        let (l, Flaw { bow, longer, .. }) = (self.rods[r].length, self.flaws[r]);
        if bow == 0.0 {
            return (l + longer, self.stiffness);
        }
        let nearer = crate::lengths::nearer(bow, l);
        (l + longer - nearer, 1.0 / (1.0 / self.stiffness + bow * bow * l / (2.0 * self.laws.bending)))
    }

    /// `Machine::substeps_wanted` for the free rods. A slender rod's two ends moving against each other between its three springs in a row
    /// have K = 9 k on each and 6 / m of its inverse mass: omega^2 = 54 k / m, and the dampers' rate 54 c / m.
    pub fn substeps(&self, dt: f64, substeps: u32) -> u32 {
        let free = |(r, _): &(usize, &Rod)| self.flaws[*r].free();
        let lightest = self.left().filter(free).map(|(_, rod)| rod.mass).fold(f64::INFINITY, f64::min);
        let (swing, damped) = ((54.0 * self.stiffness / lightest).sqrt(), 54.0 * self.damping / lightest);
        (dt / f64::from(substeps.max(1)) * swing.max(damped) / 1.5).ceil().max(1.0) as u32
    }

    fn apart(&self, r: usize) -> bool {
        self.flaws[r].apart || self.parted[r]
    }

    /// Which of `n` rods the part `part` is.
    pub fn rod_of(n: usize, part: &str) -> Option<usize> {
        (0..n).find(|k| part == format!("rod.{}", k + 1))
    }

    pub fn set_broken(&mut self, rod: usize, gone: bool) {
        self.broken[rod] = gone;
        let still: Vec<bool> = (0..self.rods.len()).map(|i| self.gone(i)).collect();
        self.fallen.retain(|(k, _)| still.get(*k) != Some(&false));
    }

    pub fn is_broken(&self, rod: usize) -> bool {
        self.broken[rod]
    }

    pub fn gone(&self, rod: usize) -> bool {
        self.broken[rod] || self.lost[rod]
    }

    pub fn any_gone(&self) -> bool {
        (0..self.rods.len()).any(|i| self.gone(i))
    }

    /// The rods that are left.
    pub fn left(&self) -> impl Iterator<Item = (usize, &Rod)> {
        self.rods.iter().enumerate().filter(|(i, _)| !self.gone(*i))
    }

    /// Rods just gone, on their way down (`dropped`); and those just free, their ends (into the rods' states `own`) at their joints.
    pub fn drop_rods<const N: usize>(&mut self, pose: &Pose, tops: &[Top<N>], speeds: &[f64; N], own: &mut [f64]) {
        for (r, own) in own.chunks_mut(ROD_STATES).enumerate() {
            if self.gone(r) {
                own.fill(0.0);
            } else if self.flaws[r].free() && pose.ends[r].is_none() {
                let (below, top) = (pose.point(self.rods[r].on), (tops[r].at, Self::speed(&tops[r], speeds)));
                // What the rod is stretched by is shared by the three springs in its place.
                let line = sub(below.0, top.0);
                let length = dot(line, line).sqrt();
                let third = line.map(|v| v / length * (length - self.line(r).0) / 3.0);
                own.copy_from_slice(&[add(top.0, third), sub(below.0, third), top.1, below.1].concat());
            }
        }
        for i in 0..self.rods.len() {
            if self.gone(i) && !self.fallen.iter().any(|(k, _)| *k == i) {
                self.fallen.push((i, self.dropped(i, pose, &tops[i], speeds)));
            }
        }
    }

    /// After a step: the platform's quaternion a unit one again, joints apart that could not hold their rod.
    pub fn step(&mut self, states: &mut [f64]) {
        normalise(states);
        if let Some(pose) = Pose::of(states).filter(|_| self.with_ends) {
            for r in 0..self.rods.len() {
                let Some(ends) = pose.ends[r].filter(|_| !self.apart(r)) else { continue };
                let tie = self.lower_tie(r, &ends, &pose);
                let line = sub(ends[1], ends[0]);
                let along = |v: V3| dot(v, line) / dot(line, line).sqrt();
                self.parted[r] = along(tie.on_end) > self.flaws[r].lets_go
                    || (self.flaws[r].hold.is_finite()
                        && along(sub(pose.point(self.rods[r].on).0, ends[1])) > self.laws.depth);
            }
        }
    }

    /// 1 per rod whose joint has parted under load (0 else), then what has come off, as `Machine::breakage` hands it over.
    pub fn pieces(&self) -> Vec<f64> {
        if self.fallen.is_empty() && !self.parted.contains(&true) {
            return Vec::new();
        }
        let mut out: Vec<f64> = self.parted.iter().map(|p| f64::from(u8::from(*p))).collect();
        for (k, piece) in &self.fallen {
            out.push(*k as f64);
            piece.write(&mut out);
        }
        out
    }

    /// (A rod that has come off stays off, also where the config no longer has its fault but another's.)
    pub fn set_pieces(&mut self, kept: &[f64]) {
        self.fallen.clear();
        let (parted, mut kept) = kept.split_at(kept.len().min(self.rods.len()));
        for (r, was) in self.parted.iter_mut().enumerate() {
            *was = self.flaws[r].free() && parted.get(r) == Some(&1.0);
        }
        while let Some((k, rest)) = kept.split_first() {
            kept = rest;
            let Some(piece) = Fallen::read(&mut kept) else { break };
            let k = *k as usize;
            if let Some(broken) = self.broken.get_mut(k)
                && !self.lost[k]
            {
                *broken = true;
            }
            self.fallen.push((k, piece));
        }
    }

    /// A platform's point `arm` off its centre (machine's frame): its Jacobian.
    fn on_platform<const N: usize>(arm: V3) -> [[f64; N]; 3] {
        let mut jac = [[0.0; N]; 3];
        for k in 0..3 {
            jac[k][N - 6 + k] = 1.0;
            let mut e = [0.0; 3];
            e[k] = 1.0;
            // The velocity by a spin about axis k: e_k x arm.
            let v = cross(e, arm);
            (0..3).for_each(|r| jac[r][N - 3 + k] = v[r]);
        }
        jac
    }

    /// Adds to M q'' = f the platform with `payload` kg at its centre, the rods left with their weight at gravity `g`, what they
    /// pull with, and the force `force` at the platform's centre.
    #[allow(clippy::too_many_arguments)]
    pub fn assemble<const N: usize>(
        &self,
        pose: &Pose,
        tops: &[Top<N>],
        speeds: &[f64; N],
        payload: f64,
        g: f64,
        force: V3,
        mass: &mut [[f64; N]; N],
        f: &mut [f64; N],
    ) {
        add_point(self.platform + payload, &Self::on_platform([0.0; 3]), [0.0; 3], g, mass, f);
        let inertia = self.inertia_now(pose);
        let bias = cross(pose.spin, mul(&inertia, pose.spin));
        for r in 0..3 {
            for c in 0..3 {
                mass[N - 3 + r][N - 3 + c] += inertia[r][c];
            }
            f[N - 6 + r] += force[r];
            f[N - 3 + r] -= bias[r];
        }
        for (i, rod) in self.left() {
            let (top, arm) = (&tops[i], mul(&pose.rot, rod.on));
            let jac = Self::on_platform::<N>(arm);
            if let Some(ends) = &pose.ends[i] {
                push(&jac, self.lower_tie(i, ends, pose).on_joint, f);
                push(&top.jac, self.upper_tie(ends, top, speeds).on_joint, f);
                continue;
            }
            let accel = cross(pose.spin, cross(pose.spin, arm));
            add_point(rod.mass / 6.0, &top.jac, top.accel, g, mass, f);
            add_point(rod.mass / 6.0, &jac, accel, g, mass, f);
            let middle = std::array::from_fn(|r| std::array::from_fn(|c| 0.5 * (jac[r][c] + top.jac[r][c])));
            let mean = std::array::from_fn(|k| 0.5 * (accel[k] + top.accel[k]));
            add_point(rod.mass * 2.0 / 3.0, &middle, mean, g, mass, f);
            let (dir, pull, _) = self.pull(i, pose, top, speeds);
            push(&jac, dir.map(|v| -pull * v), f);
            push(&top.jac, dir.map(|v| pull * v), f);
            if self.flaws[i].grip > 0.0 {
                let (moment, couple, _) = self.grip(i, pose, top, speeds);
                (0..3).for_each(|k| f[N - 3 + k] += moment[k]);
                push(&jac, couple, f);
                push(&top.jac, couple.map(|v| -v), f);
            }
        }
    }

    /// Rod r's seized joint: its moment on the platform, the force of the couple it is held by on the rod's lower end (the upper one has
    /// the opposite), and what it takes, W. The rod turns at u x (v_b - v_a) / l and freely about its own line u; the friction M is
    /// against the rest of what the platform turns by it, and M on the rod is a couple of (M x u) / l at its ends.
    fn grip<const N: usize>(&self, r: usize, pose: &Pose, top: &Top<N>, speeds: &[f64; N]) -> (V3, V3, f64) {
        let ((at, v), from) = (pose.point(self.rods[r].on), Self::speed(top, speeds));
        let line = sub(at, top.at);
        let l = dot(line, line).sqrt();
        let u = line.map(|x| x / l);
        let turns = sub(pose.spin, cross(u, sub(v, from)).map(|x| x / l));
        let across = sub(turns, u.map(|x| x * dot(u, turns)));
        let rate = dot(across, across).sqrt();
        if rate == 0.0 {
            return ([0.0; 3], [0.0; 3], 0.0);
        }
        let held = self.flaws[r].grip * (rate / GRIP_SMOOTHING).tanh();
        let moment = across.map(|x| -held * x / rate);
        (moment, cross(moment.map(|x| -x), u).map(|x| x / l), held * rate)
    }

    /// The springs that tie a free rod to a joint and those along it: three in a row as stiff as a rod's one.
    fn tie(&self) -> (f64, f64) {
        (3.0 * self.stiffness, 3.0 * self.damping)
    }

    fn upper_tie<const N: usize>(&self, ends: &Ends, top: &Top<N>, speeds: &[f64; N]) -> Tie {
        let (k, c) = self.tie();
        Tie::ball(k, c, 0.0, sub(top.at, ends[0]), sub(Self::speed(top, speeds), ends[2]))
    }

    /// Of free rod r to the platform, by what is wrong with that joint.
    fn lower_tie(&self, r: usize, ends: &Ends, pose: &Pose) -> Tie {
        let ((k, c), (at, v), flaw) = (self.tie(), pose.point(self.rods[r].on), &self.flaws[r]);
        let (d, rate) = (sub(at, ends[1]), sub(v, ends[3]));
        if self.apart(r) {
            return Tie::default();
        }
        if !flaw.hold.is_finite() {
            return Tie::ball(k, c, flaw.play, d, rate);
        }
        // The socket on its springs: along the rod's line u the pull is held up to `hold`, across it and pushed it sits. Of the energy
        // U = U_u(d . u) + k (d^2 - (d . u)^2) / 2 the forces on both ends of the rod too, which turn u.
        let line = sub(ends[1], ends[0]);
        let l = dot(line, line).sqrt();
        let u = line.map(|x| x / l);
        let (along, open) = (dot(d, u), flaw.hold / k);
        let (pull, stored) = if along > open {
            (flaw.hold, flaw.hold * (along - 0.5 * open))
        } else {
            (k * along, 0.5 * k * along * along)
        };
        let across = sub(d, u.map(|x| x * along));
        let spring: V3 = std::array::from_fn(|i| pull * u[i] + k * across[i]);
        let damped = if along > open { sub(rate, u.map(|x| x * dot(rate, u))) } else { rate }.map(|x| c * x);
        let turning = across.map(|x| (pull - k * along) * x / l);
        let on_end = add(spring, damped);
        Tie {
            on_joint: on_end.map(|x| -x),
            on_end: sub(on_end, turning),
            on_other: turning,
            energy: stored + 0.5 * k * dot(across, across),
            loss: dot(damped, rate),
        }
    }

    /// The forces on free rod r's two ends, its weight's too, and what its springs hold and its dampers take.
    fn on_ends<const N: usize>(
        &self,
        r: usize,
        ends: &Ends,
        pose: &Pose,
        top: &Top<N>,
        speeds: &[f64; N],
        g: f64,
    ) -> ([V3; 2], f64, f64) {
        let (upper, lower) = (self.upper_tie(ends, top, speeds), self.lower_tie(r, ends, pose));
        let (length, stiffness) = self.line(r);
        let (k, c) = (3.0 * stiffness, self.tie().1);
        let line = sub(ends[1], ends[0]);
        let l = dot(line, line).sqrt();
        let u = line.map(|x| x / l);
        let rate = dot(u, sub(ends[3], ends[2]));
        let pull = k * (l - length) + c * rate;
        let half = [0.0, 0.0, -0.5 * self.rods[r].mass * g];
        let a = add(add(upper.on_end, u.map(|x| pull * x)), add(half, lower.on_other));
        let b = add(sub(lower.on_end, u.map(|x| pull * x)), half);
        let energy = upper.energy + lower.energy + 0.5 * k * (l - length).powi(2);
        ([a, b], energy, upper.loss + lower.loss + c * rate * rate)
    }

    /// The rates of the rods' states, `out` as long as they are. A slender rod's mass matrix over its two ends is m / 6 [2, 1; 1, 2], its
    /// inverse 2 / m [2, -1; -1, 2].
    pub fn rod_rates<const N: usize>(&self, pose: &Pose, tops: &[Top<N>], speeds: &[f64; N], g: f64, out: &mut [f64]) {
        for (r, out) in out.chunks_mut(ROD_STATES).enumerate() {
            let Some(ends) = &pose.ends[r] else {
                out.fill(0.0);
                continue;
            };
            let ([a, b], ..) = self.on_ends(r, ends, pose, &tops[r], speeds, g);
            let by = 2.0 / self.rods[r].mass;
            for k in 0..3 {
                (out[k], out[3 + k]) = (ends[2][k], ends[3][k]);
                (out[6 + k], out[9 + k]) = (by * (2.0 * a[k] - b[k]), by * (2.0 * b[k] - a[k]));
            }
        }
    }

    fn inertia_now(&self, pose: &Pose) -> M3 {
        let turned: M3 = std::array::from_fn(|r| std::array::from_fn(|c| pose.rot[r][c] * self.inertia[c]));
        matmul(&turned, &transpose(&pose.rot))
    }

    /// Rod `r`: its direction from the machine to the platform, what it pulls with (N, pushing negative), and the speed it
    /// stretches at.
    pub fn pull<const N: usize>(&self, r: usize, pose: &Pose, top: &Top<N>, speeds: &[f64; N]) -> (V3, f64, f64) {
        if let Some(ends) = &pose.ends[r] {
            let force = self.upper_tie(ends, top, speeds).on_joint;
            let size = dot(force, force).sqrt().max(f64::MIN_POSITIVE);
            return (force.map(|v| v / size), size, 0.0);
        }
        let ((at, v), from) = (pose.point(self.rods[r].on), Self::speed(top, speeds));
        let (rest, stiffness) = self.line(r);
        let line = sub(at, top.at);
        let length = dot(line, line).sqrt();
        let dir = line.map(|x| x / length);
        let rate = dot(dir, sub(v, from));
        (dir, stiffness * (length - rest) + self.damping * rate, rate)
    }

    fn speed<const N: usize>(top: &Top<N>, speeds: &[f64; N]) -> V3 {
        std::array::from_fn(|r| (0..N).map(|c| top.jac[r][c] * speeds[c]).sum())
    }

    /// Kinetic, potential and elastic energy of the platform and the rods left; and what their dampers take, W.
    pub fn energy<const N: usize>(
        &self,
        pose: &Pose,
        tops: &[Top<N>],
        speeds: &[f64; N],
        payload: f64,
        g: f64,
    ) -> ([f64; 3], f64) {
        let mut kinetic = 0.5 * dot(pose.spin, mul(&self.inertia_now(pose), pose.spin));
        let mut potential = 0.0;
        for (m, at, v) in self.points(pose, tops, speeds, payload) {
            kinetic += 0.5 * m * dot(v, v);
            potential += m * g * at[2];
        }
        let (mut elastic, mut loss) = (0.0, 0.0);
        for (i, _) in self.left() {
            if let Some(ends) = &pose.ends[i] {
                let (_, held, taken) = self.on_ends(i, ends, pose, &tops[i], speeds, g);
                (elastic, loss) = (elastic + held, loss + taken);
                continue;
            }
            let (_, pull, rate) = self.pull(i, pose, &tops[i], speeds);
            elastic += 0.5 * (pull - self.damping * rate).powi(2) / self.line(i).1;
            loss += self.damping * rate * rate;
            if self.flaws[i].grip > 0.0 {
                loss += self.grip(i, pose, &tops[i], speeds).2;
            }
        }
        ([kinetic, potential, elastic], loss)
    }

    /// The platform's and the rods' masses as points, each with its place and velocity (`energy`, a frame's momentum).
    pub fn points<const N: usize>(
        &self,
        pose: &Pose,
        tops: &[Top<N>],
        speeds: &[f64; N],
        payload: f64,
    ) -> Vec<(f64, V3, V3)> {
        let mut out = vec![(self.platform + payload, pose.at, pose.velocity)];
        for (i, rod) in self.left() {
            let (a, b) = match pose.ends[i] {
                Some([a, b, va, vb]) => ((a, va), (b, vb)),
                None => ((tops[i].at, Self::speed(&tops[i], speeds)), pose.point(rod.on)),
            };
            let mean = |a: V3, b: V3| add(a, b).map(|v| 0.5 * v);
            out.push((rod.mass / 6.0, a.0, a.1));
            out.push((rod.mass / 6.0, b.0, b.1));
            out.push((rod.mass * 2.0 / 3.0, mean(a.0, b.0), mean(a.1, b.1)));
        }
        out
    }

    /// The platform's spin momentum in the machine's frame.
    pub fn spin_momentum(&self, pose: &Pose) -> V3 {
        mul(&self.inertia_now(pose), pose.spin)
    }

    /// Rod `i` as it comes off: lying where it was, moving as its ends did.
    fn dropped<const N: usize>(&self, i: usize, pose: &Pose, top: &Top<N>, speeds: &[f64; N]) -> Fallen {
        match pose.ends[i] {
            Some([a, b, va, vb]) => Fallen::bar((a, va), (b, vb), [self.radius, self.floor]),
            None => {
                Fallen::bar((top.at, Self::speed(top, speeds)), pose.point(self.rods[i].on), [self.radius, self.floor])
            }
        }
    }

    /// The rods come off, as drawn.
    pub fn draw(&self, parts: &mut Vec<Part>) {
        self.fallen.iter().for_each(|(_, piece)| piece.draw(parts));
    }

    /// What obstacles and the machine's own rods can meet of a loose platform's plate, `wide` each way and `thick`: bars of its
    /// thickness along its edges and diagonals as it is tilted, where a box along the scene's axes would stand out over it.
    pub fn plate(pose: &Pose, wide: f64, thick: f64) -> Vec<sim_core::Capsule> {
        let (h, radius) = (0.5 * (wide - thick), 0.5 * thick);
        let corners = [[-h, -h, 0.0], [h, -h, 0.0], [h, h, 0.0], [-h, h, 0.0]].map(|c| pose.point(c).0);
        [(0, 1), (1, 2), (2, 3), (3, 0), (0, 2), (1, 3)]
            .map(|(a, b)| sim_core::Capsule { from: corners[a], to: corners[b], radius })
            .to_vec()
    }

    /// The rods' lines as drawn: from the machine to the platform, `None` for one that is gone.
    pub fn lines<const N: usize>(&self, pose: &Pose, tops: &[Top<N>]) -> Vec<Option<[V3; 2]>> {
        (self.rods.iter().zip(tops).enumerate())
            .map(|(i, (rod, top))| {
                (!self.gone(i)).then(|| pose.ends[i].map_or([top.at, pose.point(rod.on).0], |[a, b, ..]| [a, b]))
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: f64 = 9.80665;
    const PAYLOAD: f64 = 3.0;

    /// A delta's platform (1.2 kg) with 3 kg on it, level at (0.05, 0.02, -0.8) under three pairs of rods of 0.25 kg whose upper
    /// joints stand still 0.5 m out, 0.1 m apart; rod 1 gone.
    fn hung() -> (Loose, [Top<6>; 6], [f64; STATES]) {
        let at = [0.05, 0.02, -0.8];
        let mut tops = [Top { at: [0.0; 3], jac: [[0.0; 6]; 3], accel: [0.0; 3] }; 6];
        let rods: Vec<Rod> = (0..6)
            .map(|r| {
                let (s, c) = ((r / 2) as f64 * std::f64::consts::TAU / 3.0).sin_cos();
                let side = if r % 2 == 0 { -0.05 } else { 0.05 };
                let point = |radius: f64| [radius * c - side * s, radius * s + side * c, 0.0];
                tops[r].at = point(0.5);
                let on = point(0.05);
                let line = sub(add(at, on), tops[r].at);
                Rod { on, length: dot(line, line).sqrt(), mass: 0.25 }
            })
            .collect();
        let laws =
            Laws { bow: 0.0, bending: 1.0, longer: 0.0, grip: 0.0, play: 0.0, lets_go: 0.0, hold: 0.0, depth: 0.0 };
        let loose = Loose {
            flaws: vec![SOUND; 6],
            laws,
            parted: vec![false; 6],
            with_ends: false,
            broken: vec![true, false, false, false, false, false],
            lost: vec![false; 6],
            rods,
            stiffness: 5e6,
            damping: 200.0,
            inertia: [0.002, 0.002, 0.004],
            platform: 1.2,
            fallen: Vec::new(),
            floor: -2.0,
            radius: 0.01,
        };
        (loose, tops, Pose::level(at, [0.0; 3]))
    }

    /// The payload's box (0.1 x 0.1 x 0.08 m, its middle 0.06 m under the platform's) on a platform tipped about y: by 90
    /// degrees its middle is 0.06 m beside the platform's, at -x, and its height lies along x; by 30 degrees its middle is at
    /// -0.06 (sin 30, 0, cos 30) and it is 0.1 cos 30 + 0.08 sin 30 = 0.12660 m along x and 0.1 sin 30 + 0.08 cos 30 =
    /// 0.11928 m high.
    #[test]
    fn a_tipped_platforms_boxes_turn_with_it() {
        let at = [0.1, 0.2, -0.8];
        let payload = sim_core::Part::new(
            "payload",
            sim_core::Shape::Box { size: [0.1, 0.1, 0.08] },
            [0.0, 0.0, -0.06],
            [0.0; 3],
        );
        let tipped = |degrees: f64| {
            let mut s = Pose::level(at, [0.0; 3]);
            (s[6], s[8]) = ((0.5 * degrees.to_radians()).cos(), (0.5 * degrees.to_radians()).sin());
            let pose = Pose::of(&s).unwrap();
            sim_core::scene::scene_boxes(&[payload.clone().carried(&pose.rot, pose.at)], &["payload"])[0]
        };
        let near = |b: sim_core::Aabb, centre: V3, size: V3| {
            (0..3).all(|k| (b.centre[k] - centre[k]).abs() < 1e-5 && (b.size[k] - size[k]).abs() < 1e-5)
        };
        assert!(near(tipped(0.0), [0.1, 0.2, -0.86], [0.1, 0.1, 0.08]), "{:?}", tipped(0.0));
        assert!(near(tipped(90.0), [0.04, 0.2, -0.8], [0.08, 0.1, 0.1]), "{:?}", tipped(90.0));
        assert!(near(tipped(30.0), [0.07, 0.2, -0.85196], [0.12660, 0.1, 0.11928]), "{:?}", tipped(30.0));
    }

    /// `steps` Runge-Kutta steps of 15.625 us, the speeds times `keep` after each.
    fn run<const S: usize>(loose: &Loose, tops: &[Top<6>; 6], s: &mut [f64; S], steps: usize, keep: f64) {
        let h = 15.625e-6;
        let rates = |s: &[f64; S]| {
            let (pose, mut mass, mut f, mut out) = (Pose::of(s).unwrap(), [[0.0; 6]; 6], [0.0; 6], [0.0; S]);
            let speeds = [pose.velocity, pose.spin].concat().try_into().unwrap();
            loose.assemble(&pose, tops, &speeds, PAYLOAD, G, [0.0; 3], &mut mass, &mut f);
            pose.rates(s, &Lu::new(&mass).unwrap().solve(f).unwrap(), &mut out);
            loose.rod_rates(&pose, tops, &speeds, G, &mut out[STATES..]);
            out
        };
        for _ in 0..steps {
            let on = |k: &[f64; S], by: f64| -> [f64; S] { std::array::from_fn(|i| s[i] + by * k[i]) };
            let k1 = rates(s);
            let k2 = rates(&on(&k1, h / 2.0));
            let k3 = rates(&on(&k2, h / 2.0));
            let k4 = rates(&on(&k3, h));
            *s = std::array::from_fn(|i| s[i] + h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]));
            normalise(s);
            [3, 4, 5, 10, 11, 12].iter().for_each(|&i| s[i] *= keep);
            s[STATES..].chunks_mut(ROD_STATES).for_each(|rod| rod[6..].iter_mut().for_each(|v| *v *= keep));
        }
    }

    /// The lines of the five rods left as wrenches on the platform (towards the upper joint, moment about its centre), and the one
    /// motion (velocity, spin) they leave it: at right angles to all five.
    fn lines(loose: &Loose, tops: &[Top<6>; 6], pose: &Pose) -> ([[f64; 6]; 5], [f64; 6]) {
        let wrench = |r: usize| -> [f64; 6] {
            let arm = mul(&pose.rot, loose.rods[r].on);
            let line = sub(tops[r].at, add(pose.at, arm));
            let dir = line.map(|v| v / dot(line, line).sqrt());
            [dir, cross(arm, dir)].concat().try_into().unwrap()
        };
        let rows: [[f64; 6]; 5] = std::array::from_fn(|i| wrench(i + 1));
        // Its spin about x taken as 1.
        let m = std::array::from_fn(|i| if i < 5 { rows[i] } else { [0.0, 0.0, 0.0, 1.0, 0.0, 0.0] });
        (rows, Lu::new(&m).unwrap().solve([0.0, 0.0, 0.0, 0.0, 0.0, 1.0]).unwrap())
    }

    /// The weight on the platform: its own and the payload's at the centre, half of each rod's at its joint.
    fn weight(loose: &Loose, pose: &Pose) -> [f64; 6] {
        let mut w = [0.0, 0.0, -G * (1.2 + PAYLOAD), 0.0, 0.0, 0.0];
        for rod in &loose.rods[1..] {
            let half = [0.0, 0.0, -G * 0.125];
            w[2] += half[2];
            let moment = cross(mul(&pose.rot, rod.on), half);
            (0..3).for_each(|k| w[3 + k] += moment[k]);
        }
        w
    }

    fn times(a: &[f64; 6], b: &[f64; 6]) -> f64 {
        a.iter().zip(b).map(|(a, b)| a * b).sum()
    }

    /// By hand: five rods leave a rigid platform one motion xi. From rest it goes with a = xi . W / (xi . M xi), M the platform's,
    /// the payload's and a third of each rod's mass at its joint (a rod turning about its upper end), so after 30 ms by a t^2 / 2
    /// xi.
    #[test]
    fn a_platform_that_lost_a_rod_sets_off_along_the_motion_the_others_leave_it() {
        let (loose, tops, mut s) = hung();
        let start = Pose::of(&s).unwrap();
        let (_, xi) = lines(&loose, &tops, &start);
        let spin = [xi[3], xi[4], xi[5]];
        let mut moving = 4.2 * dot([xi[0], xi[1], xi[2]], [xi[0], xi[1], xi[2]]);
        moving += (0..3).map(|k| loose.inertia[k] * spin[k] * spin[k]).sum::<f64>();
        for rod in &loose.rods[1..] {
            let v = add([xi[0], xi[1], xi[2]], cross(spin, rod.on));
            moving += 0.25 / 3.0 * dot(v, v);
        }
        let a = times(&xi, &weight(&loose, &start)) / moving;
        run(&loose, &tops, &mut s, 1920, 1.0);
        let by_hand = 0.5 * a * 0.03 * 0.03;
        assert!(by_hand.abs() > 1e-3, "{by_hand} rad");
        for k in 0..3 {
            assert!(
                (s[k] - start.at[k] - by_hand * xi[k]).abs() < 0.02 * by_hand.abs(),
                "{k}: {s:?}, {by_hand} {xi:?}"
            );
            assert!((2.0 * s[7 + k] - by_hand * spin[k]).abs() < 0.02 * by_hand.abs(), "{k}: {s:?}, {by_hand} {xi:?}");
        }
    }

    /// By hand: at rest on five rods the weight lies in what their lines can hold (no part of it along the motion they leave), each
    /// rod's force follows from the five lines alone, and it is longer by force over stiffness.
    #[test]
    fn a_platform_comes_to_rest_where_five_rods_can_hold_it() {
        let (loose, tops, mut s) = hung();
        run(&loose, &tops, &mut s, 400_000, 0.9998);
        let pose = Pose::of(&s).unwrap();
        assert!(dot(pose.velocity, pose.velocity).sqrt() < 1e-6, "still moving: {s:?}");
        assert!(pose.rot[2][2] < 0.995, "hardly tilted: {s:?}");
        let (rows, xi) = lines(&loose, &tops, &pose);
        // T_1 r_1 + ... + T_5 r_5 + x xi = -W.
        let m = std::array::from_fn(|r| std::array::from_fn(|c| if c < 5 { rows[c][r] } else { xi[r] }));
        let held = Lu::new(&m).unwrap().solve(weight(&loose, &pose).map(|v| -v)).unwrap();
        assert!(held[5].abs() < 1e-3, "{held:?}");
        for i in 0..5 {
            let line = sub(pose.point(loose.rods[i + 1].on).0, tops[i + 1].at);
            let longer = dot(line, line).sqrt() - loose.rods[i + 1].length;
            assert!((longer * 5e6 - held[i]).abs() < 1e-3, "rod {}: {} N, by hand {}", i + 2, longer * 5e6, held[i]);
        }
    }

    /// The platform of `hung` on all six rods, at rest there.
    fn held() -> (Loose, [Top<6>; 6], [f64; STATES + 6 * ROD_STATES]) {
        let (mut loose, tops, s) = hung();
        (loose.broken[0], loose.with_ends) = (false, true);
        let mut all = [0.0; STATES + 6 * ROD_STATES];
        all[..STATES].copy_from_slice(&s);
        run(&loose, &tops, &mut all, 40_000, 0.998);
        (loose, tops, all)
    }

    /// The rods of `free` get their ends.
    fn let_free(loose: &mut Loose, tops: &[Top<6>; 6], s: &mut [f64; STATES + 6 * ROD_STATES]) {
        let pose = Pose::of(s).unwrap();
        loose.drop_rods(&pose, tops, &[0.0; 6], &mut s[STATES..]);
    }

    /// What the platform moves by (small) for each rod longer by one of `longer`, m: each rod's joint goes away from its upper one by
    /// that, -r_i . xi = longer_i with r_i the rod's line as a wrench (`lines`). And the rods' pulls under the weight.
    fn by_lengths(loose: &Loose, tops: &[Top<6>; 6], pose: &Pose, longer: [f64; 6]) -> ([f64; 6], [f64; 6]) {
        let rows: [[f64; 6]; 6] = std::array::from_fn(|r| {
            let arm = mul(&pose.rot, loose.rods[r].on);
            let line = sub(tops[r].at, add(pose.at, arm));
            let dir = line.map(|v| v / dot(line, line).sqrt());
            [dir, cross(arm, dir)].concat().try_into().unwrap()
        });
        let turned = std::array::from_fn(|r| std::array::from_fn(|c| rows[c][r]));
        let mut w = weight(loose, pose);
        let (half, first) = ([0.0, 0.0, -G * 0.125], mul(&pose.rot, loose.rods[0].on));
        let moment = cross(first, half);
        (0..3).for_each(|k| (w[k], w[3 + k]) = (w[k] + half[k], w[3 + k] + moment[k]));
        let pulls = Lu::new(&turned).unwrap().solve(w.map(|v| -v)).unwrap();
        (Lu::new(&rows).unwrap().solve(longer.map(|v| -v)).unwrap(), pulls)
    }

    fn moved(from: &[f64], to: &[f64]) -> [f64; 6] {
        std::array::from_fn(|k| if k < 3 { to[k] - from[k] } else { 2.0 * (to[4 + k] - from[4 + k]) })
    }

    fn alike(what: &str, by: [f64; 6], by_hand: [f64; 6], within: f64) {
        let size = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        println!("{what}: {by:?}, by hand {by_hand:?}");
        for part in [0..3, 3..6] {
            let off: Vec<f64> = part.clone().map(|k| by[k] - by_hand[k]).collect();
            assert!(size(&off) < within * size(&by_hand[part.clone()]), "{what}: {by:?}, by hand {by_hand:?}");
        }
    }

    /// By hand (`by_lengths`): a rod 0.5 mm too long; one with a bow of 10 mm in its L = 0.98 m, whose ends are nearer by (pi 0.01)^2 /
    /// (4 L) = 0.252 mm and give 0.01^2 L / (2 x 52.7) more per N of its pull; one whose joint has 0.2 mm of clearance, all of it on the
    /// rod's line under the pull.
    #[test]
    fn a_rod_not_as_built_shifts_and_tilts_the_platform_by_its_length() {
        let (sound, tops, start) = held();
        let pose = Pose::of(&start).unwrap();
        let (l, pulls) = (sound.rods[2].length, by_lengths(&sound, &tops, &pose, [0.0; 6]).1);
        assert!(pulls.iter().all(|p| *p > 1.0), "{pulls:?}");
        let give = 1e-4 * l / (2.0 * 52.7);
        let bowed = -(std::f64::consts::PI * 0.01).powi(2) / (4.0 * l) + give * pulls[2];
        for (what, flaw, by, within) in [
            ("longer", Flaw { longer: 5e-4, ..SOUND }, 5e-4, 0.005),
            ("bent", Flaw { bow: 0.01, ..SOUND }, bowed, 0.005),
            ("worn", Flaw { play: 2e-4, lets_go: 1e3, ..SOUND }, 2e-4, 0.03),
        ] {
            let (mut loose, mut s) = (sound.clone(), start);
            loose.laws.bending = 52.7;
            loose.flaws[2] = flaw;
            let_free(&mut loose, &tops, &mut s);
            run(&loose, &tops, &mut s, 80_000, 0.998);
            let mut longer = [0.0; 6];
            longer[2] = by;
            alike(what, moved(&start, &s), by_lengths(&sound, &tops, &pose, longer).0, within);
        }
    }

    /// By hand: with rod 1 gone the platform sets off along xi (above) with a = (xi . W - M |w|) / (xi . M xi) once rod 2's seized joint
    /// slips, M its moment and w what xi turns the platform by against that rod, across it: 40 % slower with M for that, and held (it
    /// creeps) with M twice what the weight can overcome.
    #[test]
    fn a_seized_joint_brakes_a_platform_and_holds_it() {
        let (mut loose, tops, start) = hung();
        let pose = Pose::of(&start).unwrap();
        let (_, xi) = lines(&loose, &tops, &pose);
        let (v, spin) = ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]);
        let rod = &loose.rods[1];
        let line = sub(add(pose.at, rod.on), tops[1].at);
        let u = line.map(|x| x / rod.length);
        let turns = sub(spin, cross(u, add(v, cross(spin, rod.on))).map(|x| x / rod.length));
        let across = sub(turns, u.map(|x| x * dot(u, turns)));
        let pushed = times(&xi, &weight(&loose, &pose));
        let whole = pushed.abs() / dot(across, across).sqrt();
        let speed = |loose: &Loose| {
            let mut s = start;
            run(loose, &tops, &mut s, 2560, 1.0);
            times(
                &s[10..13].iter().chain(&[0.0; 3]).copied().collect::<Vec<_>>().try_into().unwrap(),
                &[spin[0], spin[1], spin[2], 0.0, 0.0, 0.0],
            )
        };
        let free = speed(&loose);
        loose.flaws[1].grip = 0.4 * whole;
        let braked = speed(&loose);
        loose.flaws[1].grip = 2.0 * whole;
        let still = speed(&loose);
        println!("{whole} N m, {free}, braked {braked}, held {still}");
        assert!((braked / free - 0.6).abs() < 0.03 && (still / free).abs() < 0.05, "{free}, {braked}, {still}");
    }

    /// By hand: springs that hold a tenth more than the rod pulls with (`by_lengths`) keep their joint together; a tenth less and it
    /// comes apart, as a worn one does that lets go below the pull. The rod then hangs straight down from its upper joint, L long, and
    /// the platform on the other five as with that rod gone.
    #[test]
    fn a_joint_comes_apart_under_more_than_it_holds_and_its_rod_hangs_down() {
        let (sound, tops, start) = held();
        let pose = Pose::of(&start).unwrap();
        // Half the rod hangs at its lower end, above the joint: the rod's line carries it, the joint does not.
        let line = sub(pose.point(sound.rods[0].on).0, tops[0].at);
        let down = -line[2] / dot(line, line).sqrt();
        let pull = by_lengths(&sound, &tops, &pose, [0.0; 6]).1[0] - 0.125 * G * down;
        let ends = |flaw: Flaw| {
            let (mut loose, mut s) = (sound.clone(), start);
            loose.laws.depth = 0.005;
            // (Let down through its play first: the jolt of that asks more.)
            loose.flaws[0] = Flaw { lets_go: f64::INFINITY, ..flaw };
            let_free(&mut loose, &tops, &mut s);
            for step in 0..2500 {
                if step == 500 {
                    loose.flaws[0] = flaw;
                }
                run(&loose, &tops, &mut s, 64, 0.9998);
                loose.step(&mut s);
            }
            (loose.apart(0), s)
        };
        assert!(!ends(Flaw { hold: 1.1 * pull, ..SOUND }).0, "{pull} N");
        assert!(ends(Flaw { hold: 0.9 * pull, ..SOUND }).0, "{pull} N");
        assert!(!ends(Flaw { play: 1e-4, lets_go: 1.3 * pull, ..SOUND }).0, "{pull} N");
        assert!(ends(Flaw { play: 1e-4, lets_go: 0.8 * pull, ..SOUND }).0, "{pull} N");
        let (_, mut s) = ends(Flaw { apart: true, ..SOUND });
        let (mut loose, _, mut gone) = hung();
        run(&loose, &tops, &mut gone, 400_000, 0.9998);
        (loose.broken[0], loose.with_ends, loose.flaws[0].apart) = (false, true, true);
        run(&loose, &tops, &mut s, 300_000, 0.9998);
        for k in 0..3 {
            let below = tops[0].at[k] - if k == 2 { loose.rods[0].length } else { 0.0 };
            assert!((s[STATES + 3 + k] - below).abs() < 1e-4, "{k}: {} m, by hand {below}", s[STATES + 3 + k]);
            assert!((s[k] - gone[k]).abs() < 1e-6, "{k}: {} and {} m", s[k], gone[k]);
        }
    }
}
