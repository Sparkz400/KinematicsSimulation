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
//! Not modelled: the ball joints' friction and the angle they come apart at, and the rods meeting each other or the arms.

use sim_core::{Config, ConfigError, FaultPart, Part, Shape};

use crate::chain::{Lu, inverse3};
use crate::fallen::Fallen;
use crate::rigid::{M3, V3, add, cross, dot, matmul, mul, transpose};

/// The platform's states: place 0..3, velocity 3..6, quaternion (w, x, y, z) 6..10, spin 10..13. All zero while the platform is
/// still held by all its rods; a quaternion that is none (zero) says so.
pub const STATES: usize = 13;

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

#[derive(Debug, Clone)]
pub struct Loose {
    pub rods: Vec<Rod>,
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
}

/// The platform as its states have it.
#[derive(Debug, Clone, Copy)]
pub struct Pose {
    pub at: V3,
    pub velocity: V3,
    pub rot: M3,
    pub spin: V3,
}

impl Pose {
    /// Of the platform's 13 states; `None` while all its rods hold it.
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

    /// Their rates, with the platform's acceleration and angular acceleration `acc`.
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

    /// The upright box round a box that rides on the platform, given as it lies while the platform is level: its middle
    /// turned with the platform, its size along i the sum of |R_ij| times the box's own along j.
    pub fn round_box(&self, level: &sim_core::Aabb) -> sim_core::Aabb {
        sim_core::Aabb {
            centre: self.point(std::array::from_fn(|i| level.centre[i] - self.at[i])).0,
            size: std::array::from_fn(|i| (0..3).map(|j| self.rot[i][j].abs() * level.size[j]).sum()),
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
    /// Of a platform of `platform` kg without its rods, where the config asks for one of the breaks `kinds`. Its inertia is a
    /// uniform disc's out to its ball joints (at least 20 mm).
    pub fn from_config(
        cfg: &Config,
        kinds: &[&str],
        rods: Vec<Rod>,
        platform: f64,
        floor: f64,
    ) -> Result<Option<Self>, ConfigError> {
        use crate::inject::{asked_for, law};
        if !kinds.iter().any(|kind| asked_for(cfg, kind)) {
            return Ok(None);
        }
        let r2 = rods.iter().map(|r| r.on[0].powi(2) + r.on[1].powi(2)).fold(4e-4, f64::max);
        Ok(Some(Self {
            broken: vec![false; rods.len()],
            lost: vec![false; rods.len()],
            rods,
            stiffness: law(cfg, "rod_axial_stiffness_n_m")?,
            damping: law(cfg, "rod_axial_damping_n_s_m")?,
            inertia: [0.25, 0.25, 0.5].map(|k| k * platform * r2),
            platform,
            fallen: Vec::new(),
            floor,
        }))
    }

    /// `rod.1` to `rod.<n>` (`Machine::fault_parts`).
    pub fn rod_parts(n: usize) -> impl Iterator<Item = FaultPart> {
        (1..=n).map(|k| FaultPart { id: format!("rod.{k}"), kinds: vec!["rod_break"], needs: None })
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

    /// Rods just gone, on their way down (`dropped`).
    pub fn drop_rods<const N: usize>(&mut self, pose: &Pose, tops: &[Top<N>], speeds: &[f64; N]) {
        for i in 0..self.rods.len() {
            if self.gone(i) && !self.fallen.iter().any(|(k, _)| *k == i) {
                self.fallen.push((i, self.dropped(i, pose, &tops[i], speeds)));
            }
        }
    }

    /// After a step of `dt`: the platform's quaternion a unit one again, what has come off a step further down.
    pub fn step(&mut self, states: &mut [f64], dt: f64, g: f64) {
        normalise(states);
        self.fallen.iter_mut().for_each(|(_, piece)| piece.advance(dt, g));
    }

    /// What has come off, as `Machine::breakage` hands it over.
    pub fn pieces(&self) -> Vec<f64> {
        let mut out = Vec::new();
        for (k, piece) in &self.fallen {
            out.push(*k as f64);
            piece.write(&mut out);
        }
        out
    }

    /// (A rod that has come off stays off, also where the config no longer has its fault but another's.)
    pub fn set_pieces(&mut self, mut kept: &[f64]) {
        self.fallen.clear();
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
            let accel = cross(pose.spin, cross(pose.spin, arm));
            add_point(rod.mass / 6.0, &top.jac, top.accel, g, mass, f);
            add_point(rod.mass / 6.0, &jac, accel, g, mass, f);
            let middle = std::array::from_fn(|r| std::array::from_fn(|c| 0.5 * (jac[r][c] + top.jac[r][c])));
            let mean = std::array::from_fn(|k| 0.5 * (accel[k] + top.accel[k]));
            add_point(rod.mass * 2.0 / 3.0, &middle, mean, g, mass, f);
            let (dir, pull, _) = self.pull(rod, pose, top, speeds);
            push(&jac, dir.map(|v| -pull * v), f);
            push(&top.jac, dir.map(|v| pull * v), f);
        }
    }

    fn inertia_now(&self, pose: &Pose) -> M3 {
        let turned: M3 = std::array::from_fn(|r| std::array::from_fn(|c| pose.rot[r][c] * self.inertia[c]));
        matmul(&turned, &transpose(&pose.rot))
    }

    /// Rod `rod`: its direction from the machine to the platform, what it pulls with (N, pushing negative), and the speed it
    /// stretches at.
    pub fn pull<const N: usize>(&self, rod: &Rod, pose: &Pose, top: &Top<N>, speeds: &[f64; N]) -> (V3, f64, f64) {
        let ((at, v), from) = (pose.point(rod.on), Self::speed(top, speeds));
        let line = sub(at, top.at);
        let length = dot(line, line).sqrt();
        let dir = line.map(|x| x / length);
        let rate = dot(dir, sub(v, from));
        (dir, self.stiffness * (length - rod.length) + self.damping * rate, rate)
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
        for (i, rod) in self.left() {
            let (_, pull, rate) = self.pull(rod, pose, &tops[i], speeds);
            elastic += 0.5 * (pull - self.damping * rate).powi(2) / self.stiffness;
            loss += self.damping * rate * rate;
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
            let (a, b) = ((tops[i].at, Self::speed(&tops[i], speeds)), pose.point(rod.on));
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
        Fallen::bar((top.at, Self::speed(top, speeds)), pose.point(self.rods[i].on), self.floor)
    }

    /// The platform as drawn, tilted: a spoke `part` from its centre to each pair of rods; and the rods come off, `width` wide.
    pub fn draw(&self, pose: &Pose, part: &'static str, width: f64, parts: &mut Vec<Part>) {
        for pair in self.rods.chunks(2) {
            let mid = std::array::from_fn(|k| 0.5 * (pair[0].on[k] + pair[1].on[k]));
            let shape = Shape::Segment { to: pose.point(mid).0, width: 0.05 };
            parts.push(Part::new(part, shape, pose.at, [0.55, 0.55, 0.6]));
        }
        let rods = self.fallen.iter().filter(|(k, _)| *k < self.rods.len());
        rods.for_each(|(_, piece)| piece.draw(width, parts));
    }

    /// The rods' lines as drawn: from the machine to the platform, `None` for one that is gone.
    pub fn lines<const N: usize>(&self, pose: &Pose, tops: &[Top<N>]) -> Vec<Option<[V3; 2]>> {
        (self.rods.iter().zip(tops).enumerate())
            .map(|(i, (rod, top))| (!self.gone(i)).then(|| [top.at, pose.point(rod.on).0]))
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
        let loose = Loose {
            broken: vec![true, false, false, false, false, false],
            lost: vec![false; 6],
            rods,
            stiffness: 5e6,
            damping: 200.0,
            inertia: [0.002, 0.002, 0.004],
            platform: 1.2,
            fallen: Vec::new(),
            floor: -2.0,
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
        let level = sim_core::Aabb { centre: [0.1, 0.2, -0.86], size: [0.1, 0.1, 0.08] };
        let tipped = |degrees: f64| {
            let mut s = Pose::level(at, [0.0; 3]);
            (s[6], s[8]) = ((0.5 * degrees.to_radians()).cos(), (0.5 * degrees.to_radians()).sin());
            Pose::of(&s).unwrap().round_box(&level)
        };
        let near = |b: sim_core::Aabb, centre: V3, size: V3| {
            (0..3).all(|k| (b.centre[k] - centre[k]).abs() < 1e-5 && (b.size[k] - size[k]).abs() < 1e-5)
        };
        assert_eq!(tipped(0.0), level);
        assert!(near(tipped(90.0), [0.04, 0.2, -0.8], [0.08, 0.1, 0.1]), "{:?}", tipped(90.0));
        assert!(near(tipped(30.0), [0.07, 0.2, -0.85196], [0.12660, 0.1, 0.11928]), "{:?}", tipped(30.0));
    }

    /// `steps` Runge-Kutta steps of 15.625 us, the speeds times `keep` after each.
    fn run(loose: &Loose, tops: &[Top<6>; 6], s: &mut [f64; STATES], steps: usize, keep: f64) {
        let h = 15.625e-6;
        let rates = |s: &[f64; STATES]| {
            let (pose, mut mass, mut f, mut out) = (Pose::of(s).unwrap(), [[0.0; 6]; 6], [0.0; 6], [0.0; STATES]);
            let speeds = [pose.velocity, pose.spin].concat().try_into().unwrap();
            loose.assemble(&pose, tops, &speeds, PAYLOAD, G, [0.0; 3], &mut mass, &mut f);
            pose.rates(s, &Lu::new(&mass).unwrap().solve(f).unwrap(), &mut out);
            out
        };
        for _ in 0..steps {
            let on = |k: &[f64; STATES], by: f64| -> [f64; STATES] { std::array::from_fn(|i| s[i] + by * k[i]) };
            let k1 = rates(s);
            let k2 = rates(&on(&k1, h / 2.0));
            let k3 = rates(&on(&k2, h / 2.0));
            let k4 = rates(&on(&k3, h));
            *s = std::array::from_fn(|i| s[i] + h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]));
            normalise(s);
            [3, 4, 5, 10, 11, 12].iter().for_each(|&i| s[i] *= keep);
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
}
