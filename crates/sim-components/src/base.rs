//! A compliant base under any machine (effects.base_compliance): the frame or stand the whole machine stands on, a
//! rigid body on springs in up to six directions, translation along x, y, z and a small tilt about x, y, z through
//! `base.pivot_m`, in the frame of the tool pose (`FrameMomentum`). Each direction with a stiffness above zero is a
//! mass (`base.mass_kg`, or `base.inertia_<x|y|z>_kgm2` for a tilt), a spring and a damper of its own:
//!
//!   M d'' + 2 zeta sqrt(k M) d' + k d = L
//!
//! where L is what the machine puts on the base: the rate of change of the momentum of what moves on it, taken back
//! (the motors push on their stators as they push the load), the weight of what moves and an outside force on it (a
//! process force from a workpiece on the floor), less those at rest at the start pose, at which the base was set up:
//!
//!   F = -dp/dt + m g + F_ext,   T = -dL/dt + c x g + r_ext x F_ext   (about the origin; about the pivot T - P x F)
//!
//! dp/dt is the momentum's change along the machine's own state rates, by central differences over +-1 us. The tool
//! rides on the base and the workpiece stands on the floor, so the base's move at the tool (`Machine::base_shift`) is
//! the tool's too; the motors' angles are measured on the base and do not see it.
//!
//! M is everything that sways with the base, the machine on it included: the base's natural frequency is
//! sqrt(k / M) / 2 pi as configured.
//!
//! Without effects.base_reaction the coupling is one-way: the machine's own dynamics do not feel the base's
//! acceleration (its motors neither see the sway in their following error nor hold against it); exact where the servo
//! holds the axes stiffly to the base or the base is much heavier than what moves. An obstacle's push (effects.crash
//! with obstacles) needs the two-way coupling, and takes it whatever effects.base_reaction says.
//!
//! With effects.base_reaction it is two-way: base and machine are one free-floating system, solved together at each
//! evaluation. The base's deflection x is its pivot's move u and its turn by the rotation vector theta, R = exp(theta);
//! its rates in its own axes are nu = (V, W) = (R^T u', J_r(theta) theta') = B x'. The machine's momentum in these axes is
//! linear in its speeds v (the states that move a mass: `Reaction::speeds`), P = A(q) v (linear, then angular about the
//! pivot), so the kinetic energy is
//!
//!   T = 1/2 nu^T M_L(q) nu + nu^T A(q) v + 1/2 v^T M(q) v,   M_L(q) = M_B + I(q) - I(q0)
//!
//! M_B what sways at the start pose q0, as configured, with the machine's products of inertia there, and I(q) the
//! machine's mass, first moment and inertia about the pivot (`FrameMomentum::inertia`) as a 6 x 6 matrix, so that the
//! base turns with the inertia the machine has where it is. M is the Hessian of the machine's kinetic energy
//! (`Machine::energy` at the state with v set to unit speeds, by polarisation: exact, E being quadratic in v). Newton's
//! and Euler's equations in the turning axes and Lagrange's for
//! the machine, with (p, L) = M_L nu + A v and v0' the machine's own accelerations (its derivatives, which do not know
//! the base):
//!
//!   (p' + W x p, L' + W x L + V x p) = the wrench on the base,
//!   v' = v0' + M^-1 (A^T (w - nu') - c),   w = (R^T g - g, 0),
//!   c_k = nu . (dA_k / dt - d(A v) / dq_k) - 1/2 d(nu^T M_L nu) / dq_k
//!
//! c is the Coriolis and centrifugal force of the turning base on the machine's speed k, w the turn of gravity in its
//! frame; d/dt goes along the machine's motion and d/dq_k along the way a unit of speed k takes it (`Reaction::ways`),
//! both by central differences. On a base that only shifts (W = 0) c is zero, as A's upper half is the first moment's
//! slope, and is not worked out. M, A and c come from the machine at once where it has them (`Machine::speed_mass`,
//! `Machine::speed_momenta`), else from its energy and its momentum as said. Its own c is right too where a speed is no
//! coordinate's rate (a platform's turn in space), which Lagrange's form of c_k takes it for. The base's equation with v'
//! put in, on the directions that give way (B^T), is
//!
//!   B^T N B x'' = B^T (L - M_L' nu - (W x p, W x L + V x p) + A M^-1 (c - A^T w) - N B' x') - K x - C x',
//!   N = M_L - A M^-1 A^T,
//!
//! L as above, along the machine's own rates, its weight turned by R^T. The base's energy, 1/2 nu^T M_L nu + nu . P, its
//! springs' 1/2 x^T K x and the weight's work on it, -(m - m0) g . u - g . (R - 1) (S - S0) with S the first moment about
//! the pivot (the whole's centre of mass is at the pivot at the start pose, as the configured frequencies have it), are
//! in `Machine::energy` and in the signals `energy.*`; its damping C x'^2
//! is the signal `power.base`. The process force's work on the moving base, the outside force's wrench (about the pivot,
//! less its value at the start pose) times the base's rates, is taken off that row (it is energy put in, so a negative
//! loss), which closes the budget while a process force works on a swaying base.
//!
//! A gantry crate's and the machine files' own frame mode (effects.frame_compliance)
//! is the coupled one along one axis: the portal's posts swaying under its beam; the base is what the whole machine
//! stands on, in series with it.
//!
//! What is wrong with where it stands (`Standing`, a config's `[[fault]]` on `base` or `frame`) is on any machine, with
//! springs under it or none: a machine that is not level has the weight's pull along its frame, w = g x theta of a small
//! tilt theta, as an acceleration on everything that moves, v'' = v0'' + M^-1 A^T w; a frame that has grown warm carries
//! the tool away. A floor that shakes (`Machine::shake_floor`) moves the springs' feet: K u + C u' on the base.

use crate::rigid::{M3, cross, dot, exp, room, tmul};
use crate::stand::Stand;
use sim_core::{
    Arrow, AxisInfo, BASE_AXES, BeltSection, Config, ConfigError, ENERGY_PARTS, FrameMomentum, FrictionContact,
    LOSS_PREFIX, Machine, Mode, MotorInfo, RatingCheck, Scene, SignalInfo, ThermalPart,
};

/// The base's directions: translation along x, y, z, tilt about x, y, z.
pub const DOFS: [&str; 6] = ["x", "y", "z", "rx", "ry", "rz"];

/// Over all six of `DOFS`.
type V6 = [f64; 6];
type M6 = [[f64; 6]; 6];

/// The step of the central difference that takes the momentum's rate of change, s.
const H: f64 = 1e-6;

/// Room on the stack for a machine's state and its speeds (`room`); longer ones take the heap.
const STATES: usize = 64;
const SPEEDS: usize = 32;

/// What sways: its directions and, over them (row by row), its mass, stiffness and damping. The configured springs give
/// each direction its own (diagonal matrices); a frame (`stand::Stand`) couples them.
struct Springs {
    /// Which of `DOFS`.
    dofs: Vec<usize>,
    mass: Vec<f64>,
    stiffness: Vec<f64>,
    damping: Vec<f64>,
    /// Each mode with its shape over `dofs`.
    modes: Vec<(Mode, Vec<f64>)>,
    /// The mass over all six of `DOFS`, those that do not give way included: what turns and moves as the base does.
    whole: M6,
}

impl Springs {
    /// Springs of their own along each direction: (direction, mass, stiffness, damping ratio); `whole` the mass and
    /// inertia along all six.
    fn own(each: &[(usize, f64, f64, f64)], whole: [f64; 6]) -> Self {
        let n = each.len();
        let diagonal = |value: &dyn Fn(f64, f64, f64) -> f64| {
            let mut out = vec![0.0; n * n];
            each.iter().enumerate().for_each(|(k, &(_, m, s, zeta))| out[k * (n + 1)] = value(m, s, zeta));
            out
        };
        let mode = |(k, &(_, m, s, zeta)): (usize, &(usize, f64, f64, f64))| {
            let mut shape = vec![0.0; n];
            shape[k] = 1.0;
            (Mode { hz: (s / m).sqrt() / std::f64::consts::TAU, damping: zeta }, shape)
        };
        Self {
            dofs: each.iter().map(|e| e.0).collect(),
            mass: diagonal(&|m, _, _| m),
            stiffness: diagonal(&|_, s, _| s),
            damping: diagonal(&|m, s, zeta| 2.0 * zeta * (s * m).sqrt()),
            modes: each.iter().enumerate().map(mode).collect(),
            whole: std::array::from_fn(|i| std::array::from_fn(|j| if i == j { whole[i] } else { 0.0 })),
        }
    }

    /// A frame's, in all six directions.
    fn of_stand(stand: &Stand, zeta: f64) -> Self {
        let modes = crate::chain::generalized_eigen(&stand.mass, &stand.stiffness, 6).unwrap_or_default();
        let hz = |w2: f64| w2.max(0.0).sqrt() / std::f64::consts::TAU;
        Self {
            dofs: (0..6).collect(),
            mass: stand.mass.clone(),
            stiffness: stand.stiffness.clone(),
            damping: stand.damping.clone(),
            modes: modes.into_iter().map(|(w2, shape)| (Mode { hz: hz(w2), damping: zeta }, shape)).collect(),
            whole: std::array::from_fn(|i| std::array::from_fn(|j| stand.mass[6 * i + j])),
        }
    }

    fn len(&self) -> usize {
        self.dofs.len()
    }

    /// Row `k` of a matrix over the directions times `x`.
    fn row(&self, matrix: &[f64], k: usize, x: &[f64]) -> f64 {
        matrix[k * self.len()..].iter().zip(x).map(|(a, b)| a * b).sum()
    }

    /// x^T A y over the directions.
    fn form(&self, matrix: &[f64], x: &[f64]) -> f64 {
        (0..self.len()).map(|k| x[k] * self.row(matrix, k, x)).sum()
    }
}

/// A machine on a compliant base. Its state is the machine's, then the base's deflection in each compliant direction,
/// then their rates.
pub struct Based {
    inner: Box<dyn Machine>,
    springs: Springs,
    /// The structure the springs come from, where the config describes one (`[[stand.member]]`).
    stand: Option<Stand>,
    pivot: [f64; 3],
    /// The static load at the start pose (about the origin), which the base was set up under.
    reference: [f64; 6],
    /// The outside force's wrench at the start pose, about the origin (the part of `reference` that is not weight).
    external_reference: [f64; 6],
    /// How many of the machine's signals are its base signals.
    inner_base_signals: usize,
    /// effects.base_reaction.
    reaction: Option<Reaction>,
    /// An obstacle's push on the contact coordinates (`Machine::set_tool_force`), which the base's move shifts too: it
    /// acts on the base as well (`pushed`). Empty for none.
    push: Vec<f64>,
    standing: Option<Standing>,
    /// How far the floor under the springs is moved along x, y and z alike, m, and how fast, m/s.
    floor: [f64; 2],
}

/// The faults of a machine's stand (`inject::STAND_KINDS`), on a machine whose config lists one of them.
struct Standing {
    /// What the momentum and the energy of the machine tell of its speeds.
    field: Reaction,
    /// The tilt at severity 1, the same about x and about y, rad, and how the frame's top moves then, m (x, y, z).
    level_full: f64,
    grown_full: [f64; 3],
    level: f64,
    grown: f64,
}

impl Standing {
    /// The weight's pull along the machine's frame, m/s^2: g x theta with theta = (-1, 1, 0) times the tilt.
    fn pull(&self) -> [f64; 3] {
        let tilt = self.level * self.level_full;
        cross(self.field.gravity, [-tilt, tilt, 0.0])
    }
    /// The potential energy of that pull at the machine's momentum `f`, J.
    fn potential(&self, f: &FrameMomentum) -> f64 {
        -self.pull().iter().zip(&f.first_moment).map(|(w, c)| w * c).sum::<f64>()
    }
}

/// The two-way coupling (effects.base_reaction, see the module).
struct Reaction {
    /// The machine's states that are its speeds: those its momentum moves with, and whose change moves something but
    /// speeds (a state held at zero, as a frame mode switched off, is none).
    speeds: Vec<usize>,
    /// Per speed the states a unit of it moves, and how fast, of those the momentum depends on (a rotor's angle is none).
    ways: Vec<Vec<(usize, f64)>>,
    /// Per speed whether it only turns wheels about their own centres: no linear momentum, nothing a base that does not
    /// turn feels.
    wheels: Vec<bool>,
    /// Gravity in the machine's frame, and its mass matrix about the pivot at the start pose (`frame_mass`) as far as the
    /// configured whole has it: without its products of inertia, which come on top (`base.inertia_*` are the whole's about
    /// the axes, and what the machine stands on has none of its own).
    gravity: [f64; 3],
    at_rest: M6,
    /// Where `energy.<ENERGY_PARTS>` sit among the machine's effect signals.
    parts: Option<[usize; 3]>,
}

impl Reaction {
    /// Found at the machine's state at rest `state` under `torque`, its momentum there `at_rest`.
    fn new(m: &dyn Machine, state: &[f64], torque: &[f64], pivot: [f64; 3], at_rest: &FrameMomentum) -> Self {
        let (speeds, moving) = speeds_of(m, state, torque);
        let mut rates = vec![0.0; state.len()];
        m.derivatives(state, torque, &mut rates);
        let moved = |j: usize| {
            let mut s = state.to_vec();
            s[j] += 1e-3;
            s
        };
        // Somewhere off the rest, everything in motion: a state that nothing there depends on tells nothing anywhere.
        let mut somewhere: Vec<f64> =
            state.iter().enumerate().map(|(i, x)| x + 1e-3 * (1.0 + (i as f64).sin().abs())).collect();
        let felt = m.frame_momentum(&somewhere);
        let mut seen = |i: usize| {
            let at = std::mem::replace(&mut somewhere[i], state[i] - 1e-3);
            let other = m.frame_momentum(&somewhere);
            somewhere[i] = at;
            // (Not a number, out of reach there: it may.)
            !felt.zip(other).is_some_and(|(a, b)| a == b)
        };
        let places: Vec<bool> = (0..state.len()).map(|i| !moving.contains(&i) && seen(i)).collect();
        let ways = speeds
            .iter()
            .map(|&j| {
                let mut out = vec![0.0; state.len()];
                m.derivatives(&moved(j), torque, &mut out);
                let way = |i: usize| (i, (out[i] - rates[i]) / 1e-3);
                (0..state.len()).filter(|&i| places[i]).map(way).filter(|(_, r)| *r != 0.0).collect()
            })
            .collect();
        speeds.iter().for_each(|&j| somewhere[j] = 0.0);
        let wheels = speeds
            .iter()
            .map(|&j| {
                somewhere[j] = 1.0;
                let f = m.frame_momentum(&somewhere);
                somewhere[j] = 0.0;
                f.is_some_and(|f| f.linear == [0.0; 3])
            })
            .collect();
        let infos = m.signal_infos();
        let mut own = Vec::new();
        m.base_signals(state, torque, &mut own);
        let mut own_mass = frame_mass(at_rest, pivot);
        (3..6).for_each(|i| (3..6).filter(|&j| j != i).for_each(|j| own_mass[i][j] = 0.0));
        let parts =
            ENERGY_PARTS.map(|part| infos.iter().position(|s| s.id == format!("energy.{part}")).map(|i| i - own.len()));
        Self {
            speeds,
            ways,
            wheels,
            gravity: at_rest.gravity,
            at_rest: own_mass,
            parts: parts.iter().all(Option::is_some).then(|| parts.map(Option::unwrap)),
        }
    }
}

/// A machine's mass matrix over its `speeds`, written block by block (`Machine::speed_mass`).
pub struct SpeedMass<'a> {
    speeds: &'a [usize],
    out: &'a mut [f64],
}

impl<'a> SpeedMass<'a> {
    pub fn new(speeds: &'a [usize], out: &'a mut [f64]) -> Self {
        out.fill(0.0);
        Self { speeds, out }
    }
    /// Adds the block `m` (row, column) over the entries `at` of the state; one that is none of the speeds stands still.
    pub fn add(&mut self, at: &[usize], m: impl Fn(usize, usize) -> f64) {
        let n = self.speeds.len();
        room::<Option<usize>, SPEEDS, _>(at.len(), |place| {
            place.iter_mut().zip(at).for_each(|(p, at)| *p = self.speeds.iter().position(|s| s == at));
            for (r, row) in place.iter().enumerate().filter_map(|(r, p)| Some((r, (*p)?))) {
                for (c, column) in place.iter().enumerate().filter_map(|(c, p)| Some((c, (*p)?))) {
                    self.out[row * n + column] += m(r, c);
                }
            }
        });
    }
    /// Adds an inertia of its own: `m` on the entry `at`.
    pub fn add_own(&mut self, at: usize, m: f64) {
        self.add(&[at], |_, _| m);
    }
}

/// Adds `linear` to the momentum per unit of the entry `at` of the state, where it is one of `speeds`
/// (`Machine::speed_momenta`).
pub fn add_momentum(speeds: &[usize], out: &mut [[f64; 6]], at: usize, linear: [f64; 3]) {
    if let Some(k) = speeds.iter().position(|s| *s == at) {
        (0..3).for_each(|i| out[k][i] += linear[i]);
    }
}

/// The entries of the machine's state `state`, at rest under `torque`, that are its speeds (`Reaction::speeds`), and all
/// that its momentum moves with there.
pub fn speeds_of(m: &dyn Machine, state: &[f64], torque: &[f64]) -> (Vec<usize>, Vec<usize>) {
    let momentum_at = |s: &[f64]| m.frame_momentum(s).map(|f| momentum(&f, [0.0; 3]));
    let moved = |j: usize| {
        let mut s = state.to_vec();
        s[j] += 1e-3;
        s
    };
    // At rest the momentum is zero whatever the positions: only a speed moves it.
    let before = momentum_at(state);
    let moving: Vec<usize> = (0..state.len())
        .filter(|&j| {
            momentum_at(&moved(j))
                .zip(before)
                .is_some_and(|(a, b)| a.iter().zip(&b).any(|(a, b)| (a - b).is_finite() && a != b))
        })
        .collect();
    let mut rates = vec![0.0; state.len()];
    m.derivatives(state, torque, &mut rates);
    let speeds: Vec<usize> = moving
        .iter()
        .copied()
        .filter(|&j| {
            let mut out = vec![0.0; state.len()];
            m.derivatives(&moved(j), torque, &mut out);
            (0..state.len()).any(|i| !moving.contains(&i) && out[i] != rates[i])
        })
        .collect();
    (speeds, moving)
}

/// Momentum and angular momentum about `pivot`.
fn momentum(f: &FrameMomentum, pivot: [f64; 3]) -> [f64; 6] {
    let about = cross(pivot, f.linear);
    let l = f.angular;
    [f.linear[0], f.linear[1], f.linear[2], l[0] - about[0], l[1] - about[1], l[2] - about[2]]
}

/// The machine's mass matrix over the base's rates in its own axes (V of the pivot, W): (m V + W x S, S x V + J W), its
/// first moment S and inertia J about `pivot`.
fn frame_mass(f: &FrameMomentum, pivot: [f64; 3]) -> M6 {
    let (m, p) = (f.mass, pivot);
    let s: [f64; 3] = std::array::from_fn(|k| f.first_moment[k] - m * p[k]);
    // S x as a matrix.
    let hat = [[0.0, -s[2], s[1]], [s[2], 0.0, -s[0]], [-s[1], s[0], 0.0]];
    let mut out = [[0.0; 6]; 6];
    for i in 0..3 {
        out[i][i] = m;
        for j in 0..3 {
            (out[i][3 + j], out[3 + i][j]) = (-hat[i][j], hat[i][j]);
            // Steiner from the origin to the pivot: J - (2 P.S_O 1 - P S_O^T - S_O P^T) + m (P^2 1 - P P^T).
            let one = if i == j { 1.0 } else { 0.0 };
            let o = f.first_moment;
            out[3 + i][3 + j] = f.inertia[i][j] - 2.0 * dot(p, o) * one
                + p[i] * o[j]
                + o[i] * p[j]
                + m * (dot(p, p) * one - p[i] * p[j]);
        }
    }
    out
}

fn mul6(m: &M6, x: &V6) -> V6 {
    std::array::from_fn(|i| (0..6).map(|j| m[i][j] * x[j]).sum())
}

fn dot6(a: &V6, b: &V6) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// How a base turned by the rotation vector `d[3..]` moves in its own axes: R, and with `d` and its rate `x'` the rates
/// nu = B x' and B' x' (B = [R^T, 0; 0, J_r]), J_r = 1 - a [t]x + b [t]x^2 the right Jacobian of the rotation vector t, a =
/// (1 - cos |t|) / t^2, b = (|t| - sin |t|) / |t|^3 by their series (a base's tilt is small; to 1e-10 up to 0.5 rad).
struct Turned {
    r: M3,
    rate: V6,
    bias: V6,
}

impl Turned {
    fn new(d: &V6, rate: &V6) -> Self {
        let t = [d[3], d[4], d[5]];
        let r = exp(t);
        let (move_by, turn_by) = ([rate[0], rate[1], rate[2]], [rate[3], rate[4], rate[5]]);
        let v = tmul(&r, move_by);
        let w = Self::jacobian(t, turn_by);
        let ([_, b], [da, db]) = Self::series(t, turn_by);
        let (once, twice) = (cross(t, turn_by), cross(t, cross(t, turn_by)));
        let (turning, wv) = (cross(turn_by, once), cross(w, v));
        let dw: [f64; 3] = std::array::from_fn(|k| -da * once[k] + db * twice[k] + b * turning[k]);
        Self { r, rate: [v[0], v[1], v[2], w[0], w[1], w[2]], bias: [-wv[0], -wv[1], -wv[2], dw[0], dw[1], dw[2]] }
    }

    /// a and b, and their rates where t changes by `by`.
    fn series(t: [f64; 3], by: [f64; 3]) -> ([f64; 2], [f64; 2]) {
        let (x, dx) = (dot(t, t), 2.0 * dot(t, by));
        let a = 0.5 - x / 24.0 + x * x / 720.0 - x * x * x / 40320.0;
        let b = 1.0 / 6.0 - x / 120.0 + x * x / 5040.0 - x * x * x / 362_880.0;
        let da = -1.0 / 24.0 + x / 360.0 - x * x / 13440.0;
        let db = -1.0 / 120.0 + x / 2520.0 - x * x / 120_960.0;
        ([a, b], [da * dx, db * dx])
    }

    /// J_r(t) `by`.
    fn jacobian(t: [f64; 3], by: [f64; 3]) -> [f64; 3] {
        let ([a, b], _) = Self::series(t, [0.0; 3]);
        let (once, twice) = (cross(t, by), cross(t, cross(t, by)));
        std::array::from_fn(|k| by[k] - a * once[k] + b * twice[k])
    }

    /// B's column for direction `dof`.
    fn column(&self, t: [f64; 3], dof: usize) -> V6 {
        let unit: [f64; 3] = std::array::from_fn(|k| if k == dof % 3 { 1.0 } else { 0.0 });
        let moved = if dof < 3 { tmul(&self.r, unit) } else { Self::jacobian(t, unit) };
        let mut out = [0.0; 6];
        out[dof / 3 * 3..dof / 3 * 3 + 3].copy_from_slice(&moved);
        out
    }
}

/// The springs `[base]` gives and the point they tilt about.
fn configured(cfg: &Config) -> Result<(Springs, [f64; 3]), ConfigError> {
    let mass = cfg.positive("base.mass_kg")?;
    let mut dofs = Vec::new();
    for (index, id) in DOFS.iter().enumerate() {
        let axis = ["x", "y", "z"][index % 3];
        let (m, k) = if index < 3 {
            (mass, cfg.non_negative(&format!("base.stiffness_{axis}_n_m"))?)
        } else {
            (
                cfg.positive(&format!("base.inertia_{axis}_kgm2"))?,
                cfg.non_negative(&format!("base.tilt_stiffness_{axis}_nm_rad"))?,
            )
        };
        let zeta = cfg.non_negative(&format!("base.damping_ratio_{id}"))?;
        if k > 0.0 {
            dofs.push((index, m, k, zeta));
        }
    }
    let mut whole = [mass; 6];
    for (k, axis) in ["x", "y", "z"].iter().enumerate() {
        whole[3 + k] = cfg.positive(&format!("base.inertia_{axis}_kgm2"))?;
    }
    match cfg.f64s("base.pivot_m")?[..] {
        [x, y, z] => Ok((Springs::own(&dofs, whole), [x, y, z])),
        _ => Err(ConfigError::Invalid("base.pivot_m".into())),
    }
}

/// The machine on a compliant base with effects.base_compliance, as it is without. A config without the switch (one
/// written before 14 November 2026) has a rigid base.
pub fn mount(cfg: &Config, mut machine: Box<dyn Machine>) -> Result<Box<dyn Machine>, ConfigError> {
    crate::balance::mount(cfg, machine.as_mut())?;
    let compliant = cfg.get("effects.base_compliance").is_ok() && cfg.bool("effects.base_compliance")?;
    let asked = crate::inject::STAND_KINDS.iter().any(|kind| crate::inject::asked_for(cfg, kind));
    if !compliant && !asked {
        return Ok(machine);
    }
    let pose = crate::sim::start_pose(cfg, machine.as_ref())?;
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(&pose, &mut state, &mut torque);
    let at_rest = machine.frame_momentum(&state).ok_or_else(|| match compliant {
        true => ConfigError::Invalid("effects.base_compliance".into()),
        false => ConfigError::Part("error-fault-not-modelled", crate::inject::STAND_KINDS.join(", ")),
    })?;
    let stand = if compliant { Stand::of(cfg, at_rest.gravity)? } else { None };
    let (springs, pivot) = match &stand {
        _ if !compliant => (Springs::own(&[], [0.0; 6]), [0.0; 3]),
        Some(stand) => (Springs::of_stand(stand, cfg.non_negative("stand.damping_ratio")?), stand.centre),
        None => configured(cfg)?,
    };
    let mut signals = Vec::new();
    machine.base_signals(&state, &torque, &mut signals);
    // An obstacle's push moves the base, which one-way would take its work without the machine feeling it: energy from
    // nowhere. So where one can push (effects.crash) the coupling is two-way whatever the switch says.
    let on = |key: &str| Ok::<_, ConfigError>(cfg.get(key).is_ok() && cfg.bool(key)?);
    let pushed = on("effects.crash")? && !crate::collision::obstacles(cfg)?.is_empty();
    let field = || Reaction::new(machine.as_ref(), &state, &torque, pivot, &at_rest);
    let reaction = (compliant && (pushed || on("effects.base_reaction")?)).then(field);
    let law = |name: &str| crate::inject::law(cfg, name);
    let standing = if asked {
        let growth = law("frame_expansion_1_k")? * law("frame_warmed_at_full_k")?;
        let (side, up) = (growth * law("frame_half_width_m")?, growth * law("frame_height_m")?);
        let (level_full, grown_full) = (law("level_error_at_full_rad")?, [side, side, up]);
        Some(Standing { field: field(), level_full, grown_full, level: 0.0, grown: 0.0 })
    } else {
        None
    };
    let based = Based {
        reference: static_load(&at_rest),
        external_reference: external_wrench(&at_rest),
        inner_base_signals: signals.len(),
        inner: machine,
        springs,
        stand,
        pivot,
        reaction,
        push: Vec::new(),
        standing,
        floor: [0.0; 2],
    };
    // What sways is the machine and what it stands on: what is left for that body has a mass matrix of its own.
    if let Some(r) = &based.reaction {
        let whole = &based.springs.whole;
        if let Some(dof) = not_positive(&based.springs.dofs, |i, j| whole[i][j] - r.at_rest[i][j]) {
            let axis = ["x", "y", "z"][dof % 3];
            return Err(ConfigError::Invalid(match (&based.stand, dof < 3) {
                (Some(_), true) => "stand.machine_mass_kg".into(),
                (Some(_), false) => "stand.machine_inertia_kgm2".into(),
                (None, true) => "base.mass_kg".into(),
                (None, false) => format!("base.inertia_{axis}_kgm2"),
            }));
        }
    }
    Ok(Box::new(based))
}

/// The first of `dofs` along which the symmetric matrix `at` over them is not positive definite (Cholesky's pivots).
fn not_positive(dofs: &[usize], at: impl Fn(usize, usize) -> f64) -> Option<usize> {
    let mut a: Vec<Vec<f64>> = dofs.iter().map(|&i| dofs.iter().map(|&j| at(i, j)).collect()).collect();
    for k in 0..dofs.len() {
        if !(a[k][k] > 0.0) {
            return Some(dofs[k]);
        }
        for i in k + 1..dofs.len() {
            let f = a[i][k] / a[k][k];
            (k..dofs.len()).for_each(|j| a[i][j] -= f * a[k][j]);
        }
    }
    None
}

/// How fast the tool's axes speed up at `s` with the motors at `torque`: the derivative of `Machine::tool_state`'s speeds along
/// the state's own rates.
pub fn tool_rates<M: Machine + ?Sized>(machine: &M, s: &[f64], torque: &[f64]) -> Vec<f64> {
    let mut rates = vec![0.0; s.len()];
    machine.derivatives(s, torque, &mut rates);
    let speeds = |dt: f64| {
        let moved: Vec<f64> = s.iter().zip(&rates).map(|(s, r)| s + dt * r).collect();
        let n = machine.axes().len();
        let (mut pos, mut vel) = (vec![0.0; n], vec![0.0; n]);
        machine.tool_state(&moved, &mut pos, &mut vel);
        vel
    };
    // Short against the stiffest spring's period, long against what the speeds are rounded to.
    let dt = 1e-7;
    speeds(dt).iter().zip(speeds(-dt)).map(|(a, b)| (a - b) / (2.0 * dt)).collect()
}

/// The middle lines of the pairs of rods, whole or none.
pub fn rod_pairs(rods: &[Option<[[f64; 3]; 2]>]) -> Vec<[[f64; 3]; 2]> {
    use sim_core::draw::mix;
    let pair =
        |p: &[Option<[[f64; 3]; 2]>; 2]| p[0].zip(p[1]).map(|(a, b)| [mix(a[0], b[0], 0.5), mix(a[1], b[1], 0.5)]);
    rods.as_chunks::<2>().0.iter().filter_map(pair).collect()
}

/// The arrows of a parallel machine's rods: together they give the platform `force`, each along itself, `rods` going from
/// the machine to the platform. At each platform end what its rod gives, at the other end the same back. Two rods hold it
/// in their plane only.
pub fn rod_arrows(rods: &[[[f64; 3]; 2]], force: [f64; 3], out: &mut Vec<Arrow>) {
    use sim_core::draw::{apply, scale, sub, transpose, unit};
    let along: Vec<[f64; 3]> = rods.iter().map(|[from, to]| unit(sub(*to, *from))).collect();
    let rows = match along[..] {
        [a, b] => [a, b, unit(cross(a, b))],
        [a, b, c] => [a, b, c],
        _ => return,
    };
    let Some(inverse) = crate::chain::inverse3(&transpose(&rows)) else { return };
    let pushes = apply(&inverse, force);
    for ((&[from, to], along), push) in rods.iter().zip(along).zip(pushes) {
        out.push(Arrow { pos: to, force: scale(along, push), owner_key: "force-rod" });
        out.push(Arrow { pos: from, force: scale(along, -push), owner_key: "force-rod" });
    }
}

/// The three directions of a machine's frame in the scene (or its bodies' frame), where its tool axes show some of them:
/// `shown` along x, y and z, zero for one no axis shows. That is the scene's own where it is square to those shown (a
/// planar machine's y), else square to the other two (an axis on an incline along x: z stands across it).
pub fn whole_frame(shown: M3) -> M3 {
    let mut out = shown;
    let missing = |c: &[f64; 3]| c.iter().all(|v| v.abs() < 1e-9);
    let own = |i: usize| std::array::from_fn(|k| if k == i { 1.0 } else { 0.0 });
    let square = |out: &M3, i: usize| out.iter().all(|c| c[i].abs() < 1e-9);
    for k in 0..3 {
        if missing(&out[k]) && square(&out, k) {
            out[k] = own(k);
        }
    }
    for k in 0..3 {
        if missing(&out[k]) {
            let (a, b) = (out[(k + 1) % 3], out[(k + 2) % 3]);
            let free = (0..3).find(|&i| square(&out, i));
            out[k] = if missing(&a) || missing(&b) { own(free.unwrap_or(k)) } else { cross(a, b) };
        }
    }
    out
}

/// Adds a point mass `m` at `r` moving at `v` to a machine's `FrameMomentum`.
pub fn add_point(f: &mut FrameMomentum, m: f64, r: [f64; 3], v: [f64; 3]) {
    let l = cross(r, v);
    for k in 0..3 {
        f.linear[k] += m * v[k];
        f.angular[k] += m * l[k];
        f.first_moment[k] += m * r[k];
    }
    f.mass += m;
    add_inertia(f, &point_inertia(m, r));
}

/// The inertia of a point mass `m` at `r` about the origin, m (r^2 1 - r r^T).
pub fn point_inertia(m: f64, r: [f64; 3]) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m * (if i == j { dot(r, r) } else { 0.0 } - r[i] * r[j])))
}

/// Adds a body's own inertia (about its centre of mass, in the frame's axes) to `FrameMomentum::inertia`.
pub fn add_inertia(f: &mut FrameMomentum, own: &M3) {
    for (row, more) in f.inertia.iter_mut().zip(own) {
        row.iter_mut().zip(more).for_each(|(a, b)| *a += b);
    }
}

/// Adds a body that turns about a fixed joint at `joint`, at `speed`: its centre of mass lies along `dir` (a unit
/// vector turning with it, `ddir` its derivative by the angle, so that the axis is dir x ddir), `moment` (kg m) its
/// mass times that distance and `inertia` its inertia about the axis through the joint. Its mass at the joint does not
/// change the load and is left out. Its mass lies along `dir` (a slender link), which gives its inertia about the origin:
/// `inertia` (1 - dir dir^T) and `moment` (2 j.dir 1 - j dir^T - dir j^T) for the joint at j. Linear momentum moment speed ddir; angular inertia speed axis plus joint x that.
pub fn add_turning(
    f: &mut FrameMomentum,
    joint: [f64; 3],
    dir: [f64; 3],
    ddir: [f64; 3],
    speed: f64,
    inertia: f64,
    moment: f64,
) {
    let (axis, p) = (cross(dir, ddir), ddir.map(|d| moment * speed * d));
    let about = cross(joint, p);
    for k in 0..3 {
        f.linear[k] += p[k];
        f.angular[k] += inertia * speed * axis[k] + about[k];
        f.first_moment[k] += moment * dir[k];
        for j in 0..3 {
            let one = if j == k { 1.0 } else { 0.0 };
            f.inertia[k][j] += inertia * (one - dir[k] * dir[j])
                + moment * (2.0 * dot(joint, dir) * one - joint[k] * dir[j] - dir[k] * joint[j]);
        }
    }
}

/// Adds a rotor (or any wheel whose centre stays put) spinning at `speed` with `inertia` about the unit `axis`.
pub fn add_spin(f: &mut FrameMomentum, axis: [f64; 3], inertia: f64, speed: f64) {
    (0..3).for_each(|k| f.angular[k] += inertia * speed * axis[k]);
}

/// The outside force alone, as force and torque about the origin.
fn external_wrench(m: &FrameMomentum) -> [f64; 6] {
    let t = cross(m.external_at, m.external);
    [m.external[0], m.external[1], m.external[2], t[0], t[1], t[2]]
}

/// The weight and the outside force of what moves, as force and torque about the origin.
pub(crate) fn static_load(m: &FrameMomentum) -> [f64; 6] {
    let force: [f64; 3] = std::array::from_fn(|k| m.mass * m.gravity[k] + m.external[k]);
    let (weight, outside) = (cross(m.first_moment, m.gravity), cross(m.external_at, m.external));
    [force[0], force[1], force[2], weight[0] + outside[0], weight[1] + outside[1], weight[2] + outside[2]]
}

/// Where the machine's frame lies in the scene: each of its axes there, whether the map is a reflection (-1) and the
/// base's pivot.
struct ScenePlace {
    columns: [[f64; 3]; 3],
    handed: f64,
    pivot: [f64; 3],
}

impl ScenePlace {
    /// A direction of the machine's frame in the scene.
    fn along(&self, v: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| (0..3).map(|k| self.columns[k][i] * v[k]).sum())
    }
}

/// The first moment S in a `frame_mass`, from its S x.
fn first_of(mass: &M6) -> [f64; 3] {
    [mass[5][1], mass[3][2], mass[4][0]]
}

/// The machine's mass matrix and momentum at a state (`Based::coupled`).
struct Coupled {
    /// A^T, per speed.
    momenta: Vec<V6>,
    /// L of M = L L^T, row by row.
    lower: Vec<f64>,
    /// What the machine says a base that turns puts on each speed (`Based::turning_forces`), where it does.
    turning: Option<Vec<f64>>,
}

impl Coupled {
    /// L^-1 b, in place.
    fn down(&self, b: &mut [f64]) {
        let n = b.len();
        for i in 0..n {
            let row = &self.lower[i * n..];
            b[i] = (b[i] - row[..i].iter().zip(&*b).map(|(l, b)| l * b).sum::<f64>()) / row[i];
        }
    }
    /// L^-T b, in place: after `down`, M^-1 b.
    fn up(&self, b: &mut [f64]) {
        let n = b.len();
        for i in (0..n).rev() {
            let above: f64 = (i + 1..n).map(|k| self.lower[k * n + i] * b[k]).sum();
            b[i] = (b[i] - above) / self.lower[i * n + i];
        }
    }
}

/// Cholesky's L of the symmetric `m` (n x n, row by row) in its lower triangle, in place; NaN where it is not positive
/// definite.
fn cholesky(m: &mut [f64], n: usize) {
    for i in 0..n {
        let (above, row) = m.split_at_mut(i * n);
        for j in 0..=i {
            let other = if j < i { &above[j * n..j * n + n] } else { &[][..] };
            let done: f64 = if j < i {
                row[..j].iter().zip(other).map(|(a, b)| a * b).sum()
            } else {
                row[..i].iter().map(|a| a * a).sum()
            };
            row[j] = if j < i { (row[j] - done) / other[j] } else { (row[i] - done).sqrt() };
        }
    }
}

/// Midway between the machine a step back and one ahead: what of its momentum its places tell, to H^2 what it is there.
fn between(a: &FrameMomentum, b: &FrameMomentum) -> FrameMomentum {
    let mid = |a: [f64; 3], b: [f64; 3]| std::array::from_fn(|k| 0.5 * (a[k] + b[k]));
    FrameMomentum {
        linear: mid(a.linear, b.linear),
        angular: mid(a.angular, b.angular),
        mass: 0.5 * (a.mass + b.mass),
        first_moment: mid(a.first_moment, b.first_moment),
        inertia: std::array::from_fn(|i| mid(a.inertia[i], b.inertia[i])),
        gravity: a.gravity,
        external: mid(a.external, b.external),
        external_at: mid(a.external_at, b.external_at),
    }
}

impl Based {
    fn n(&self) -> usize {
        self.inner.state_len()
    }

    /// The base's deflection (or rate, `rates`) in all six directions, zero where it is rigid.
    fn full(&self, s: &[f64], rates: bool) -> [f64; 6] {
        let at = self.n() + if rates { self.springs.len() } else { 0 };
        let mut d = [0.0; 6];
        self.springs.dofs.iter().enumerate().for_each(|(k, &dof)| d[dof] = s[at + k]);
        d
    }

    /// The machine's momentum a step H back and one ahead of `s` (its own state), which changes at `rate`.
    fn around(&self, s: &[f64], rate: &[f64]) -> [FrameMomentum; 2] {
        room::<f64, STATES, _>(s.len(), |moved| {
            [-H, H].map(|h| {
                moved.iter_mut().zip(s.iter().zip(rate)).for_each(|(m, (x, r))| *m = x + h * r);
                self.inner.frame_momentum(moved).unwrap_or_default()
            })
        })
    }

    /// What the machine at state `s` (its own), whose state changes at `rate`, puts on the base: force and torque
    /// about the pivot, less what it put on it at rest at the start pose.
    pub fn load(&self, s: &[f64], rate: &[f64]) -> [f64; 6] {
        let [before, after] = self.around(s, rate);
        let rest = static_load(&between(&before, &after));
        let mut load: [f64; 6] = std::array::from_fn(|j| {
            let (a, b) =
                if j < 3 { (after.linear[j], before.linear[j]) } else { (after.angular[j - 3], before.angular[j - 3]) };
            rest[j] - self.reference[j] - (a - b) / (2.0 * H)
        });
        let about_pivot = cross(self.pivot, [load[0], load[1], load[2]]);
        (0..3).for_each(|k| load[3 + k] -= about_pivot[k]);
        load
    }

    /// Whether the machine moves the base two-way in a turn, which takes its angular momentum.
    fn turns(&self) -> bool {
        self.reaction.is_some() && self.springs.dofs.iter().any(|&d| d > 2)
    }

    /// A^T (see the module) at the machine's state `s` (its own): its momentum about the pivot per unit of each speed,
    /// the linear one alone where nothing turns the base, which else moves at `nu`: whether `turning` then has its force on
    /// each (`turning_forces`).
    fn momenta(&self, r: &Reaction, s: &[f64], nu: Option<&V6>, out: &mut [V6], turning: &mut [f64]) -> bool {
        let at_origin = nu.map(|nu| {
            let about = cross([nu[3], nu[4], nu[5]], self.pivot);
            std::array::from_fn(|k| if k < 3 { nu[k] - about[k] } else { nu[k] })
        });
        if self.inner.speed_momenta(s, &r.speeds, at_origin.as_ref(), out, turning) {
            for a in out {
                let about = cross(self.pivot, [a[0], a[1], a[2]]);
                (0..3).for_each(|k| a[3 + k] -= about[k]);
            }
            return true;
        }
        room::<f64, STATES, _>(s.len(), |at| {
            at.copy_from_slice(s);
            r.speeds.iter().for_each(|&i| at[i] = 0.0);
            for ((&i, a), wheel) in r.speeds.iter().zip(out).zip(&r.wheels) {
                if *wheel && nu.is_none() {
                    *a = [0.0; 6];
                    continue;
                }
                at[i] = 1.0;
                *a = self.inner.frame_momentum(at).map_or([f64::NAN; 6], |f| momentum(&f, self.pivot));
                at[i] = 0.0;
            }
        });
        false
    }

    /// M (see the module) at the machine's state `s` (its own), row by row.
    fn mass(&self, r: &Reaction, s: &[f64], mass: &mut [f64]) {
        if self.inner.speed_mass(s, &r.speeds, mass) {
            return;
        }
        let n = r.speeds.len();
        let mut at = s.to_vec();
        r.speeds.iter().for_each(|&i| at[i] = 0.0);
        let still = self.inner.energy(&at);
        for k in 0..n {
            at[r.speeds[k]] = 1.0;
            mass[k * n + k] = 2.0 * (self.inner.energy(&at) - still);
            for l in 0..k {
                at[r.speeds[l]] = 1.0;
                let both = self.inner.energy(&at) - still - 0.5 * (mass[k * n + k] + mass[l * n + l]);
                at[r.speeds[l]] = 0.0;
                (mass[k * n + l], mass[l * n + k]) = (both, both);
            }
            at[r.speeds[k]] = 0.0;
        }
    }

    /// M and A at the state `state`.
    fn coupled(&self, r: &Reaction, state: &[f64]) -> Coupled {
        let (n, s) = (r.speeds.len(), &state[..self.n()]);
        let nu = self.turns().then(|| Turned::new(&self.full(state, false), &self.full(state, true)).rate);
        let (mut momenta, mut lower, mut turning) = (vec![[0.0; 6]; n], vec![0.0; n * n], vec![0.0; n]);
        let said = self.momenta(r, s, nu.as_ref(), &mut momenta, &mut turning);
        self.mass(r, s, &mut lower);
        cholesky(&mut lower, n);
        Coupled { momenta, lower, turning: said.then_some(turning) }
    }

    /// M_L (see the module) with the machine's `f`.
    fn whole_mass(&self, r: &Reaction, f: &FrameMomentum) -> M6 {
        let now = frame_mass(f, self.pivot);
        let whole = &self.springs.whole;
        std::array::from_fn(|i| std::array::from_fn(|j| whole[i][j] + now[i][j] - r.at_rest[i][j]))
    }

    /// The turning base's force on each of the machine's speeds, c (see the module), at the machine's state `s`, whose
    /// change is `rate`, the base's rates in its own axes `nu`, into `out`.
    fn turning_forces(&self, r: &Reaction, s: &[f64], rate: &[f64], nu: &V6, out: &mut [f64]) {
        // nu . dA/dt.
        room::<f64, STATES, _>(s.len(), |at| {
            room::<V6, SPEEDS, _>(out.len(), |momenta| {
                for h in [H, -H] {
                    at.iter_mut().zip(s.iter().zip(rate)).for_each(|(a, (x, r))| *a = x + h * r);
                    self.momenta(r, at, Some(nu), momenta, &mut []);
                    out.iter_mut().zip(&*momenta).for_each(|(c, a)| *c += dot6(nu, a) / (2.0 * h));
                }
            });
            // nu . A v + 1/2 nu^T M_L nu, whose part that does not change drops out.
            let carried = |s: &[f64]| {
                let f = self.inner.frame_momentum(s).unwrap_or_default();
                dot6(nu, &momentum(&f, self.pivot)) + 0.5 * dot6(nu, &mul6(&frame_mass(&f, self.pivot), nu))
            };
            at.copy_from_slice(s);
            for (c, way) in out.iter_mut().zip(&r.ways).filter(|(_, way)| !way.is_empty()) {
                for h in [H, -H] {
                    way.iter().for_each(|&(p, by)| at[p] = s[p] + h * by);
                    *c -= carried(at) / (2.0 * h);
                }
                way.iter().for_each(|&(p, _)| at[p] = s[p]);
            }
        });
    }

    /// The two-way base and the machine on it (see the module): the base's accelerations into `out` behind the machine's
    /// own derivatives, which it makes those on the moving base.
    fn react(&self, r: &Reaction, coupled: &Coupled, state: &[f64], out: &mut [f64]) {
        let (n, s, m) = (self.n(), &self.springs, self.springs.len());
        let (own, (deflection, rate)) = (&state[..n], state[n..n + 2 * m].split_at(m));
        // A base that only shifts takes no more of the six directions than the first three.
        let turns = self.turns();
        let d = self.full(state, false);
        let turned = Turned::new(&d, &self.full(state, true));
        let nu = turned.rate;
        let [before, after] = self.around(own, &out[..n]);
        let now = between(&before, &after);
        let whole = self.whole_mass(r, &now);
        let [led, back] = [&after, &before].map(|f| {
            let p = momentum(f, self.pivot);
            if !turns {
                return p;
            }
            let more = mul6(&self.whole_mass(r, f), &nu);
            std::array::from_fn::<f64, 6, _>(|i| p[i] + more[i])
        });
        // The first moment about the pivot beyond the start pose's (`frame_mass` has it in its lower left block, S x).
        let hung: [f64; 3] = std::array::from_fn(|k| self.first_moment(&now)[k] - first_of(&r.at_rest)[k]);
        let g = tmul(&turned.r, r.gravity);
        let weight = cross(hung, g);
        let gravity: V6 = std::array::from_fn(|k| if k < 3 { g[k] - r.gravity[k] } else { 0.0 });
        // A's rows and the machine's forces from the base's turn, both times L^-1: A M^-1 A^T and the rest are products of these.
        let speeds = r.speeds.len();
        room::<f64, { 7 * SPEEDS }, _>(7 * speeds, |solved| {
            let (rows, forces) = solved.split_at_mut(6 * speeds);
            let used = if turns { 6 } else { 3 };
            for (j, row) in rows.chunks_mut(speeds.max(1)).take(used).enumerate() {
                row.iter_mut().zip(&coupled.momenta).for_each(|(x, a)| *x = a[j]);
                coupled.down(row);
            }
            let moving = turns && nu.iter().any(|v| *v != 0.0);
            if moving {
                match &coupled.turning {
                    Some(said) => forces.copy_from_slice(said),
                    None => self.turning_forces(r, own, &out[..n], &nu, forces),
                }
                coupled.down(forces);
            }
            let rows: [&[f64]; 6] = std::array::from_fn(|j| &rows[j * speeds..(j + 1) * speeds]);
            let along = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
            let mut taken = [[0.0; 6]; 6];
            for i in 0..used {
                for j in 0..=i {
                    taken[i][j] = along(rows[i], rows[j]);
                    taken[j][i] = taken[i][j];
                }
            }
            // The wrench in the base's axes, all but what its own acceleration does.
            let mut wrench: V6 = std::array::from_fn(|i| -(led[i] - back[i]) / (2.0 * H));
            if turns {
                let more = mul6(&whole, &nu);
                let own_momentum =
                    |i: usize| -> f64 { r.speeds.iter().zip(&coupled.momenta).map(|(&k, a)| a[i] * own[k]).sum() };
                let all: V6 = std::array::from_fn(|i| own_momentum(i) + more[i]);
                let (v, w) = ([nu[0], nu[1], nu[2]], [nu[3], nu[4], nu[5]]);
                let (p, l) = ([all[0], all[1], all[2]], [all[3], all[4], all[5]]);
                let (wp, wl, vp) = (cross(w, p), cross(w, l), cross(v, p));
                let pull = mul6(&taken, &gravity);
                for i in 0..6 {
                    let turning = if i < 3 { wp[i] } else { wl[i - 3] + vp[i - 3] - weight[i - 3] };
                    wrench[i] += along(rows[i], forces) - turning - pull[i];
                }
            }
            let net: M6 = std::array::from_fn(|i| std::array::from_fn(|j| whole[i][j] - taken[i][j]));
            let bent = mul6(&net, &turned.bias);
            // The weight picked up or put down since the start, and the outside force, act along the room's axes.
            let mut outside = external_wrench(&now);
            outside.iter_mut().zip(&self.external_reference).for_each(|(a, b)| *a -= b);
            let about = cross(self.pivot, [outside[0], outside[1], outside[2]]);
            for k in 0..3 {
                outside[k] += (now.mass - r.at_rest[0][0]) * r.gravity[k];
                outside[3 + k] -= about[k];
            }
            let mut columns = [[0.0; 6]; 6];
            columns.iter_mut().zip(&s.dofs).for_each(|(c, &i)| *c = turned.column([d[3], d[4], d[5]], i));
            let columns = &columns[..m];
            let pushed = self.moved_on(state);
            let (mut matrix, mut acc) = ([0.0; 36], [0.0; 6]);
            let along: V6 = std::array::from_fn(|i| wrench[i] - bent[i]);
            for (k, column) in columns.iter().enumerate() {
                acc[k] = dot6(column, &along) + outside[s.dofs[k]] + pushed[k]
                    - s.row(&s.stiffness, k, deflection)
                    - s.row(&s.damping, k, rate);
                let pulled = mul6(&net, column);
                columns.iter().enumerate().for_each(|(l, other)| matrix[k * m + l] = dot6(&pulled, other));
            }
            if !crate::chain::solve_in_place(&mut matrix[..m * m], &mut acc[..m]) {
                acc.fill(f64::NAN);
            }
            let mut back = gravity;
            for i in 0..6 {
                back[i] -= turned.bias[i] + columns.iter().zip(&acc).map(|(c, a)| c[i] * a).sum::<f64>();
            }
            out[n + m..n + 2 * m].copy_from_slice(&acc[..m]);
            // v' = v0' + M^-1 (A^T back - c).
            for (k, c) in forces.iter_mut().enumerate() {
                *c = (0..used).map(|j| rows[j][k] * back[j]).sum::<f64>() - *c;
            }
            coupled.up(forces);
            r.speeds.iter().zip(&*forces).for_each(|(&i, a)| out[i] += a);
        });
    }

    /// The first moment of what moves about the pivot.
    fn first_moment(&self, f: &FrameMomentum) -> [f64; 3] {
        std::array::from_fn(|k| f.first_moment[k] - f.mass * self.pivot[k])
    }

    /// How far what stands on the base is moved: the base's deflection, and what a frame that has grown warm adds.
    fn moved_by(&self, s: &[f64]) -> [f64; 6] {
        let mut d = self.full(s, false);
        if let Some(standing) = &self.standing {
            (0..3).for_each(|k| d[k] += standing.grown * standing.grown_full[k]);
        }
        d
    }

    /// The floor's push on the base in each direction, through the springs whose feet it moves: K u + C u'.
    fn floor_force(&self) -> [f64; 6] {
        let (s, [place, speed]) = (&self.springs, self.floor);
        let mut out = [0.0; 6];
        if self.floor == [0.0; 2] {
            return out;
        }
        let along = |v: f64| -> [f64; 6] {
            std::array::from_fn(|k| if s.dofs.get(k).is_some_and(|d| *d < 3) { v } else { 0.0 })
        };
        let (at, rate) = (&along(place)[..s.len()], &along(speed)[..s.len()]);
        (0..s.len()).for_each(|k| out[k] = s.row(&s.stiffness, k, at) + s.row(&s.damping, k, rate));
        out
    }

    /// What moves the base from outside, per direction: an obstacle's push on the machine (`pushed`) and the floor's.
    fn moved_on(&self, state: &[f64]) -> [f64; 6] {
        let mut force = self.pushed(state);
        force.iter_mut().zip(self.floor_force()).for_each(|(p, f)| *p += f);
        force
    }

    /// The energy of the weight's pull on a machine that is not level; `None` on one that is.
    fn standing_energy(&self, state: &[f64]) -> Option<f64> {
        let standing = self.standing.as_ref().filter(|s| s.level != 0.0)?;
        Some(standing.potential(&self.inner.frame_momentum(&state[..self.n()])?))
    }

    /// The pull of the weight on a machine that is not level, on its speeds: M^-1 A^T w.
    fn pull_aside(&self, standing: &Standing, coupled: &Coupled, out: &mut [f64]) {
        let w = standing.pull();
        room::<f64, SPEEDS, _>(coupled.momenta.len(), |x| {
            x.iter_mut().zip(&coupled.momenta).for_each(|(x, a)| *x = (0..3).map(|j| a[j] * w[j]).sum());
            coupled.down(x);
            coupled.up(x);
            standing.field.speeds.iter().zip(&*x).for_each(|(&i, x)| out[i] += x);
        });
    }

    /// The base's share of the energy at state `s` with effects.base_reaction, as [kinetic, potential, elastic]: its
    /// sway with the machine's momentum, the weight's work on its move and tilt, its springs.
    fn reaction_energy(&self, r: &Reaction, s: &[f64]) -> [f64; 3] {
        let (n, m) = (self.n(), self.springs.len());
        let f = self.inner.frame_momentum(&s[..n]).unwrap_or_default();
        let d = self.full(s, false);
        let turned = Turned::new(&d, &self.full(s, true));
        let (nu, g) = (turned.rate, tmul(&turned.r, r.gravity));
        let (now, then) = (self.first_moment(&f), first_of(&r.at_rest));
        let more = f.mass - r.at_rest[0][0];
        let weight: f64 = (0..3).map(|k| more * r.gravity[k] * d[k] + (g[k] - r.gravity[k]) * (now[k] - then[k])).sum();
        [
            0.5 * dot6(&nu, &mul6(&self.whole_mass(r, &f), &nu)) + dot6(&nu, &momentum(&f, self.pivot)),
            -weight,
            0.5 * self.springs.form(&self.springs.stiffness, &s[n..n + m]),
        ]
    }

    /// The base's row of the loss budget, W: its damping loss less the work the process force does on it as it moves.
    fn damping_power(&self, s: &[f64]) -> f64 {
        let at = self.n() + self.springs.len();
        let damping = self.springs.form(&self.springs.damping, &s[at..at + self.springs.len()]);
        let f = self.inner.frame_momentum(&s[..self.n()]).unwrap_or_default();
        let now = external_wrench(&f);
        let mut w: [f64; 6] = std::array::from_fn(|j| now[j] - self.external_reference[j]);
        let about = cross(self.pivot, [w[0], w[1], w[2]]);
        (0..3).for_each(|k| w[3 + k] -= about[k]);
        let rate = self.full(s, true);
        damping - (0..6).map(|j| rate[j] * w[j]).sum::<f64>()
    }

    /// An obstacle's push on each of the base's directions: the generalised forces `Sim` gives the base's own contact
    /// coordinates (`contact_state`, after the machine's), its virtual work per unit of each wherever the parts touch.
    /// Zero without a push.
    fn pushed(&self, _state: &[f64]) -> [f64; 6] {
        let (m, mut out) = (self.springs.len(), [0.0; 6]);
        let k = if self.push.is_empty() { 0 } else { self.inner.contact_axes() };
        if let Some(push) = self.push.get(k..k + m) {
            out[..m].copy_from_slice(push);
        }
        out
    }

    /// The base's deflection at rest under the machine at state `s` (its own).
    fn rest(&self, s: &[f64]) -> Vec<f64> {
        let load = self.load(s, &vec![0.0; s.len()]);
        let load: Vec<f64> = self.springs.dofs.iter().map(|&d| load[d]).collect();
        crate::chain::solve(&self.springs.stiffness, &load).unwrap_or_else(|| vec![f64::NAN; load.len()])
    }

    /// The tool pose's move by the base's deflection `d` at the pose `pose` the machine alone has.
    fn tool_shift(&self, pose: &[f64], d: &[f64; 6]) -> Vec<f64> {
        let mut out = vec![0.0; pose.len()];
        self.inner.base_shift(pose, self.pivot, d, &mut out);
        out
    }

    /// The base's modes.
    fn base_modes(&self) -> impl Iterator<Item = Mode> + '_ {
        self.springs.modes.iter().map(|(mode, _)| *mode)
    }

    /// Where the base's move (`scale` times) takes a point `p` of the scene: by the base's translation plus its tilt
    /// about the pivot at the point's own place, p + t + theta x (p - pivot). The scene's axes are those of the
    /// machine's frame up to the map the machine's `scene_point` makes (a permutation or a reflection): it is read
    /// off from the scene move of a unit translation along each axis, and the tilt, a pseudovector, goes through it
    /// with the sign of its determinant. The pivot in the scene lies where the tool's point lies, less its distance to
    /// the pivot in the machine's frame. (A direction the scene point does not show is taken along the scene's own axis.)
    fn scene_mover(&self, s: &[f64], scale: f64) -> Option<impl Fn([f64; 3]) -> [f64; 3]> {
        let place = self.scene_place(s)?;
        let d = self.moved_by(s);
        let t = place.along([d[0], d[1], d[2]]).map(|v| scale * v);
        let theta = place.along([d[3], d[4], d[5]]).map(|v| scale * v * place.handed);
        let pivot = place.pivot;
        Some(move |p: [f64; 3]| {
            let turned = cross(theta, std::array::from_fn(|k| p[k] - pivot[k]));
            std::array::from_fn(|k| p[k] + t[k] + turned[k])
        })
    }

    /// How the machine's frame lies in the scene (see `scene_mover`) at the machine's state `s`.
    fn scene_place(&self, s: &[f64]) -> Option<ScenePlace> {
        let n = self.inner.axes().len();
        let (mut pose, mut vel) = (vec![0.0; n], vec![0.0; n]);
        self.inner.tool_state(&s[..self.n()], &mut pose, &mut vel);
        let from = self.inner.scene_point(&pose)?;
        // A millimetre along each axis both ways, read back per metre (a polar axis' pose bends within it).
        const STEP: f64 = 1e-3;
        let mut columns = [[0.0; 3]; 3];
        for (k, column) in columns.iter_mut().enumerate() {
            let mut unit = [0.0; 6];
            unit[k] = STEP;
            let shift = self.tool_shift(&pose, &unit);
            let at = |way: f64| {
                let moved: Vec<f64> = pose.iter().zip(&shift).map(|(p, d)| p + way * d).collect();
                self.inner.scene_point(&moved)
            };
            let (to, back) = (at(1.0)?, at(-1.0)?);
            *column = std::array::from_fn(|i| (to[i] - back[i]) / (2.0 * STEP));
        }
        let columns = whole_frame(columns);
        let x = cross(columns[0], columns[1]);
        let det: f64 = (0..3).map(|i| x[i] * columns[2][i]).sum();
        let mut place = ScenePlace { columns, handed: if det < 0.0 { -1.0 } else { 1.0 }, pivot: [0.0; 3] };
        let axes = self.inner.axes();
        place.pivot = if axes.iter().any(|a| BASE_AXES[0].contains(&a.id)) {
            let at = self.inner.tool_place(&pose);
            let away = place.along(std::array::from_fn(|k| at[k] - self.pivot[k]));
            std::array::from_fn(|k| from[k] - away[k])
        } else {
            // Tool axes that are joints tell nothing of where the tool is in the frame: the scene's origin is the
            // frame's (as the axes are where the scene shows no translation).
            place.along(self.pivot)
        };
        Some(place)
    }

    /// The machine's capsules `capsules` as the base's sway moves them (`scene_mover`).
    fn moved(&self, state: &[f64], mut capsules: Vec<sim_core::Capsule>) -> Vec<sim_core::Capsule> {
        if let Some(mover) = self.scene_mover(state, 1.0) {
            for c in &mut capsules {
                (c.from, c.to) = (mover(c.from), mover(c.to));
            }
        }
        capsules
    }
}

impl Machine for Based {
    fn frame_momentum(&self, state: &[f64]) -> Option<FrameMomentum> {
        self.inner.frame_momentum(&state[..self.n()])
    }
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        self.inner.rigid_model()
    }
    fn base_shift(&self, tool_pose: &[f64], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) {
        self.inner.base_shift(tool_pose, pivot, shift, out)
    }
    fn tool_place(&self, tool_pose: &[f64]) -> [f64; 3] {
        self.inner.tool_place(tool_pose)
    }
    /// The machine's, and the highest stress in the frame's members against `ratings.stand_max_stress_pa`.
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let mut checks = self.inner.rating_checks();
        checks.extend(self.stand.as_ref().and_then(|f| f.max_stress).map(|limit| RatingCheck {
            check: "stand-stress",
            signal: "stand.stress".into(),
            motor: None,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(&["ratings.stand_max_stress_pa"]),
        }));
        checks
    }
    fn axes(&self) -> &[AxisInfo] {
        self.inner.axes()
    }
    fn motors(&self) -> &[MotorInfo] {
        self.inner.motors()
    }
    fn motor_linear(&self, motor: usize) -> bool {
        self.inner.motor_linear(motor)
    }
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        self.inner.inverse(tool, motors)
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        self.inner.forward(motors, tool)
    }
    fn state_len(&self) -> usize {
        self.n() + 2 * self.springs.len()
    }
    /// The tool, not the machine on a rigid base, at `tool`: the machine stands off by the base's deflection under it.
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let mut pose = tool.to_vec();
        for _ in 0..2 {
            self.inner.equilibrium(&pose, state, torque);
            let mut d = [0.0; 6];
            for (k, value) in self.rest(state).into_iter().enumerate() {
                d[self.springs.dofs[k]] = value;
            }
            let shift = self.tool_shift(&pose, &d);
            pose = tool.iter().zip(&shift).map(|(t, s)| t - s).collect();
        }
        self.inner.equilibrium(&pose, state, torque);
        let rest = self.rest(state);
        state.extend(rest);
        state.extend(vec![0.0; self.springs.len()]);
    }
    fn derivatives(&self, state: &[f64], torque: &[f64], out: &mut [f64]) {
        let n = self.n();
        self.inner.derivatives(&state[..n], torque, &mut out[..n]);
        let aside = self.standing.as_ref().filter(|s| s.level != 0.0);
        // (Both have the same speeds: they are found at the same state.)
        let coupled = aside.map(|s| &s.field).or(self.reaction.as_ref()).map(|r| self.coupled(r, state));
        if let Some((standing, c)) = aside.zip(coupled.as_ref()) {
            self.pull_aside(standing, c, out);
        }
        let (s, m) = (&self.springs, self.springs.len());
        if m == 0 {
            return;
        }
        let (deflection, rate) = state[n..n + 2 * m].split_at(m);
        out[n..n + m].copy_from_slice(rate);
        if let Some((r, c)) = self.reaction.as_ref().zip(coupled.as_ref()) {
            return self.react(r, c, state, out);
        }
        let (load, pushed) = (self.load(&state[..n], &out[..n]), self.moved_on(state));
        let (mut acc, mut mass) = ([0.0; 6], [0.0; 36]);
        for k in 0..m {
            acc[k] = load[s.dofs[k]] - s.row(&s.stiffness, k, deflection) - s.row(&s.damping, k, rate) + pushed[k];
        }
        mass[..m * m].copy_from_slice(&s.mass);
        if !crate::chain::solve_in_place(&mut mass[..m * m], &mut acc[..m]) {
            acc.fill(f64::NAN);
        }
        out[n + m..n + 2 * m].copy_from_slice(&acc[..m]);
    }
    fn tool_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.tool_state(&state[..self.n()], pos, vel);
        room::<f64, 12, _>(2 * pos.len(), |by| {
            let (shift, rate) = by.split_at_mut(pos.len());
            self.inner.base_shift(pos, self.pivot, &self.moved_by(state), shift);
            self.inner.base_shift(pos, self.pivot, &self.full(state, true), rate);
            pos.iter_mut().zip(shift).for_each(|(p, d)| *p += *d);
            vel.iter_mut().zip(rate).for_each(|(v, d)| *v += *d);
        });
    }
    /// The scale stands on the machine, so the base's deflection is not in it either.
    fn scale_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.scale_state(&state[..self.n()], pos, vel)
    }
    fn set_tool_velocity(&self, state: &mut [f64], vel: &[f64]) {
        let n = self.n();
        self.inner.set_tool_velocity(&mut state[..n], vel)
    }
    fn motor_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.motor_state(&state[..self.n()], pos, vel)
    }
    fn feedforward_torque(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut [f64]) {
        self.inner.feedforward_torque(tool_pos, tool_acc, out)
    }
    fn feedforward_torque_moving(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut [f64]) {
        self.inner.feedforward_torque_moving(tool_pos, tool_vel, tool_acc, out)
    }
    fn rigid_motor_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.rigid_motor_torque(angle, speed, acc, out)
    }
    fn process_motor_torque(&self, angle: &[f64], speed: &[f64], out: &mut [f64]) {
        self.inner.process_motor_torque(angle, speed, out)
    }
    fn twist(&self, torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.twist(torque, acc, out)
    }
    fn twist_at(&self, angle: &[f64], torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.twist_at(angle, torque, acc, out)
    }
    fn rigid_split_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], rotor_acc: &[f64], out: &mut [f64]) {
        self.inner.rigid_split_torque(angle, speed, acc, rotor_acc, out)
    }
    fn rigid_tensions(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        self.inner.rigid_tensions(tool_pos, tool_acc, out)
    }
    fn rigid_tensions_moving(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        self.inner.rigid_tensions_moving(tool_pos, tool_vel, tool_acc, out)
    }
    fn tension_band(&self) -> Option<[f64; 2]> {
        self.inner.tension_band()
    }
    fn rigid_guide_loads(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut Vec<[f64; 2]>) {
        self.inner.rigid_guide_loads(tool_pos, tool_acc, out)
    }
    fn steady_friction(&self, tool_pos: &[f64], tool_vel: &[f64], out: &mut [f64]) {
        self.inner.steady_friction(tool_pos, tool_vel, out)
    }
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        acc: &[f64],
        dt: f64,
        bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        self.inner.planned_friction(pos, vel, acc, dt, bristles, out)
    }
    fn rigid_friction(&self, tool_pos: &[f64], tool_dir: &[f64], out: &mut Vec<[f64; 2]>) {
        self.inner.rigid_friction(tool_pos, tool_dir, out)
    }
    fn rigid_friction_rise(&self, tool_pos: &[f64], tool_dir: &[f64], out: &mut Vec<Vec<[f64; 2]>>) {
        self.inner.rigid_friction_rise(tool_pos, tool_dir, out)
    }
    fn rigid_checks(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        self.inner.rigid_checks(tool_pos, tool_vel, tool_acc, out)
    }
    /// The machine's, plus the base's kinetic and elastic energy (its potential energy in gravity left out: one-way the
    /// machine's own energy is not conserved with it anyway). With effects.base_reaction the base's share as the module
    /// has it, which the two together conserve.
    fn energy(&self, state: &[f64]) -> f64 {
        let aside = self.standing_energy(state).unwrap_or(0.0);
        if let Some(r) = &self.reaction {
            return self.inner.energy(&state[..self.n()]) + self.reaction_energy(r, state).iter().sum::<f64>() + aside;
        }
        let (n, m, s) = (self.n(), self.springs.len(), &self.springs);
        let base = 0.5 * (s.form(&s.mass, &state[n + m..n + 2 * m]) + s.form(&s.stiffness, &state[n..n + m]));
        self.inner.energy(&state[..n]) + base + aside
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.inner.set_payload_attached(attached)
    }
    fn set_payload_share(&mut self, share: f64) {
        self.inner.set_payload_share(share)
    }
    fn valves(&self) -> Vec<(String, f64)> {
        self.inner.valves()
    }
    fn set_valve(&mut self, valve: usize, command: f64) {
        self.inner.set_valve(valve, command)
    }
    fn end_sensors(&self, valve: usize) -> [bool; 2] {
        self.inner.end_sensors(valve)
    }
    fn own_legs(&self) -> bool {
        self.inner.own_legs()
    }
    fn leg_lines(&self, tool_pose: &[f64]) -> Vec<sim_core::Leg> {
        self.inner.leg_lines(tool_pose)
    }
    fn links(&self) -> Vec<String> {
        self.inner.links()
    }
    fn set_link_change(&mut self, link: usize, factor: f64, moment: [f64; 3]) {
        self.inner.set_link_change(link, factor, moment)
    }
    fn set_dwelling(&mut self, dwelling: bool) {
        self.inner.set_dwelling(dwelling)
    }
    fn set_feed_force(&mut self, force: Option<&[f64]>) {
        self.inner.set_feed_force(force)
    }
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push.clear();
        self.push.extend_from_slice(force);
        let k = self.inner.contact_axes();
        self.inner.set_tool_force(&force[..k.min(force.len())])
    }
    /// Between parts of the machine: the base feels it only as it moves them.
    fn set_axis_force(&mut self, force: &[f64]) -> bool {
        self.inner.set_axis_force(force)
    }
    fn axis_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.axis_state(&state[..self.n()], pos, vel)
    }
    fn axis_drive(&self, tool_pose: &[f64]) -> Option<sim_core::AxisDrive> {
        self.inner.axis_drive(tool_pose)
    }
    /// The machine's contact coordinates, then the base's deflections (`dofs`): the clearance's slopes along these
    /// are those of whichever part touches, and the push's generalised forces on them act on the base directly
    /// (`pushed`). Before, the push reached the base through the tool's move by the base's deflection (`tool_shift`),
    /// which is the touching part's only where it is at the tool: a gantry whose leaning Z axis has contact
    /// coordinates of its own (`x, z, q, u`) sprang back off a slab on its compliant base.
    fn contact_axes(&self) -> usize {
        self.inner.contact_axes() + self.springs.len()
    }
    fn push_substeps(&self) -> u32 {
        self.inner.push_substeps()
    }
    /// The machine's (`contact_axes`), then the base's deflections and their rates.
    fn contact_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (n, m, k) = (self.n(), self.springs.len(), self.inner.contact_axes());
        self.inner.contact_state(&state[..n], &mut pos[..k], &mut vel[..k]);
        for j in 0..m {
            pos[k + j] = state[n + j];
            vel[k + j] = state[n + m + j];
        }
    }
    /// The machine's parts placed at `at`'s first coordinates, the base deflected by the rest, its rates as they are.
    fn contact_placed(&self, state: &[f64], at: &[f64], out: &mut Vec<f64>) {
        let (n, m, k) = (self.n(), self.springs.len(), self.inner.contact_axes());
        self.inner.contact_placed(&state[..n], &at[..k], out);
        out.truncate(n);
        out.extend_from_slice(&at[k..k + m]);
        out.extend_from_slice(&state[n + m..]);
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.inner.set_brake_engaged(engaged)
    }
    fn set_tool_setpoint(&mut self, setpoint: Option<[&[f64]; 3]>) {
        self.inner.set_tool_setpoint(setpoint)
    }
    fn own_errors(&self, out: &mut [f64]) {
        self.inner.own_errors(out)
    }
    fn base_ride(&self, state: &[f64], along: &[f64], dir: [f64; 3]) -> Option<(Vec<f64>, [f64; 3])> {
        let (n, m) = (self.n(), self.springs.len());
        let (mut pose, mut vel) = (vec![0.0; along.len()], vec![0.0; along.len()]);
        self.inner.tool_state(&state[..n], &mut pose, &mut vel);
        // `dir` is the scene's; the base moves along the machine's own.
        let place = self.scene_place(state).unwrap_or(ScenePlace {
            columns: whole_frame([[0.0; 3]; 3]),
            handed: 1.0,
            pivot: [0.0; 3],
        });
        let at = self.inner.tool_place(&pose);
        let arm = std::array::from_fn(|k| at[k] - self.pivot[k]);
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
        let mut beyond = [0.0; 3];
        let slope = |(j, &dof): (usize, &usize)| {
            let mut unit = [0.0; 6];
            unit[dof] = 1.0;
            let turned = cross([unit[3], unit[4], unit[5]], arm);
            let whole = dot(&place.along(std::array::from_fn(|k| unit[k] + turned[k])), &dir);
            // The tool axes show some of it already (`tool_state`).
            let shown = dot(&self.tool_shift(&pose, &unit), along);
            beyond[0] += (whole - shown) * state[n + j];
            beyond[1] += (whole - shown) * state[n + m + j];
            beyond[2] += (if self.reaction.is_some() { whole } else { 0.0 } - shown) * state[n + j];
            whole
        };
        let slopes = self.springs.dofs.iter().enumerate().map(slope).collect();
        Some((slopes, beyond))
    }
    fn substeps_wanted(&self, state: &[f64], torque: &[f64], dt: f64, substeps: u32) -> u32 {
        self.inner.substeps_wanted(&state[..self.n()], torque, dt, substeps)
    }
    fn motor_flux_loss(&self, state: &[f64]) -> Vec<f64> {
        self.inner.motor_flux_loss(&state[..self.n()])
    }
    fn fall(&mut self, state: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        let n = self.n();
        self.inner.fall(&state[..n], dt, around)
    }
    fn after_step(&mut self, state: &mut [f64], dt: f64) {
        let n = self.n();
        self.inner.after_step(&mut state[..n], dt)
    }
    fn fault_event(&mut self, state: &mut [f64], part: &str, kind: &str, severity: f64) {
        let n = self.n();
        self.inner.fault_event(&mut state[..n], part, kind, severity)
    }
    fn memory(&self) -> Vec<f64> {
        self.inner.memory()
    }
    fn set_memory(&mut self, memory: &[f64]) {
        self.inner.set_memory(memory)
    }
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        self.inner.set_part_temperatures(rises)
    }
    fn take_fault_energy(&mut self) -> f64 {
        self.inner.take_fault_energy()
    }
    fn loose_states(&self) -> Option<usize> {
        self.inner.loose_states()
    }
    fn breakage(&self) -> Vec<f64> {
        self.inner.breakage()
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.inner.set_breakage(breakage)
    }
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        self.inner.fault_parts()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        match (part, kind, &mut self.standing) {
            ("base", "not_level", Some(s)) => s.level = severity,
            ("frame", "warmed", Some(s)) => s.grown = severity,
            _ => return self.inner.set_fault(part, kind, severity),
        }
        true
    }
    fn shake_floor(&mut self, state: &[f64], place: f64, speed: f64) -> Option<f64> {
        if self.springs.len() == 0 {
            return None;
        }
        self.floor = [place, speed];
        let rate = &state[self.n() + self.springs.len()..];
        // (One-way the base is outside the energy budget, as `contact_state` has it.)
        let given = self.floor_force().iter().zip(rate).map(|(f, v)| f * v).sum();
        Some(if self.reaction.is_some() { given } else { 0.0 })
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        self.inner.loose()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        self.inner.loose_mut()
    }
    /// The lower of the machine's resonance and the base's lowest mode that moves the tool along its first axis.
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        let base = self.mode_shape(tool_pose).map(|(hz, _)| hz);
        match (base, self.inner.resonance_hz(tool_pose)) {
            (Some(b), Some(i)) => Some(b.min(i)),
            (b, i) => b.or(i),
        }
    }
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        let len = self.state_len();
        let inner = self.inner.mode_shape(tool_pose).map(|(hz, mut shape)| {
            shape.resize(len, 0.0);
            (hz, shape)
        });
        let base = self
            .springs
            .modes
            .iter()
            .filter_map(|(mode, sway)| {
                let mut moved = [0.0; 6];
                self.springs.dofs.iter().zip(sway).for_each(|(&d, x)| moved[d] = *x);
                let along = self.tool_shift(tool_pose, &moved)[0];
                let most = moved.iter().fold(0.0_f64, |a, x| a.max(x.abs()));
                (along.abs() > 1e-9 * most).then(|| {
                    let mut shape = vec![0.0; len];
                    sway.iter().enumerate().for_each(|(k, x)| shape[self.n() + k] = x / along);
                    (mode.hz, shape)
                })
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        match (inner, base) {
            (Some(i), Some(b)) => Some(if b.0 < i.0 { b } else { i }),
            (i, b) => i.or(b),
        }
    }
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        let mut modes = self.inner.modes(tool_pose);
        modes.extend(self.base_modes());
        modes.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        modes
    }
    /// The machine's own say nothing of the base, the base's nothing of the machine's joints on it.
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        let (n, len) = (self.n(), self.state_len());
        let mut modes = self.inner.mode_shapes(tool_pose);
        for (_, shape) in modes.iter_mut().filter(|(_, shape)| !shape.is_empty()) {
            shape.resize(len, f64::NAN);
        }
        modes.extend(self.springs.modes.iter().map(|(mode, sway)| {
            let mut shape = vec![f64::NAN; n];
            shape.extend(sway);
            shape.resize(len, 0.0);
            (*mode, shape)
        }));
        modes.sort_by(|a, b| a.0.hz.total_cmp(&b.0.hz));
        modes
    }
    /// The machine's own with the base's, as `modes`.
    fn modes_small_amplitude(&self, tool_pose: &[f64]) -> Vec<Mode> {
        let mut modes = self.inner.modes_small_amplitude(tool_pose);
        modes.extend(self.base_modes());
        modes.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        modes
    }
    /// The machine's own with the base's, as `modes`.
    fn sway_modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        let mut modes = self.inner.sway_modes(tool_pose);
        modes.extend(self.base_modes());
        modes.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        modes
    }
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        self.inner.trains(tool_pose)
    }
    fn belt_wraps(&self, tool_pose: &[f64]) -> Vec<f64> {
        self.inner.belt_wraps(tool_pose)
    }
    fn unreachable(&self, tool_pose: &[f64], slack: f64) -> Option<&'static str> {
        self.inner.unreachable(tool_pose, slack)
    }
    fn refuses_pick(&self, tool_pose: &[f64]) -> Option<&'static str> {
        self.inner.refuses_pick(tool_pose)
    }
    fn condition(&self, tool_pose: &[f64]) -> Option<f64> {
        self.inner.condition(tool_pose)
    }
    fn setpoint_slack(&self) -> f64 {
        self.inner.setpoint_slack()
    }
    fn set_balance(&mut self, items: Vec<sim_core::balance::Balancer>) -> Result<(), String> {
        self.inner.set_balance(items)
    }
    fn cam(&self) -> Option<sim_core::CamMaster> {
        self.inner.cam()
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        self.inner.cam_at(master, out)
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        self.inner.cam_curve()
    }
    fn gantry_motors(&self) -> Option<[usize; 2]> {
        self.inner.gantry_motors()
    }
    /// The machine's base signals, the base's deflections (`base.<dof>`, m or rad), then the machine's effect signals.
    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut infos = self.inner.signal_infos();
        let base = self.springs.dofs.iter().map(|&d| {
            let id = DOFS[d];
            SignalInfo::new(format!("base.{id}"), "base", &format!("quantity-base-{id}"), ["m", "rad"][d / 3])
        });
        let stress =
            self.stand.as_ref().map(|_| SignalInfo::new("stand.stress", "stand", "quantity-stand-stress", "Pa"));
        infos.splice(self.inner_base_signals..self.inner_base_signals, base.chain(stress));
        if self.reaction.is_some() {
            infos.push(SignalInfo::new(format!("{LOSS_PREFIX}base"), "base", "quantity-damping-power", "W"));
        }
        infos
    }
    fn base_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let n = self.n();
        self.inner.base_signals(&state[..n], torque, out);
        out.extend_from_slice(&state[n..n + self.springs.len()]);
        out.extend(self.stand.as_ref().map(|f| f.highest_stress(&self.full(state, false))));
    }
    fn gear_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.gear_signals(&state[..self.n()], torque, out);
    }
    /// The machine's, with effects.base_reaction the base's energy in its `energy.*` and its damping loss last.
    fn effect_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let start = out.len();
        self.inner.effect_signals(&state[..self.n()], torque, out);
        if let (Some(aside), Some(s)) = (self.standing_energy(state), &self.standing)
            && let Some([_, potential, _]) = s.field.parts
        {
            out[start + potential] += aside;
        }
        let Some(r) = &self.reaction else { return };
        if let Some(parts) = r.parts {
            let shares = self.reaction_energy(r, state);
            parts.iter().zip(shares).for_each(|(&at, share)| out[start + at] += share);
        }
        out.push(self.damping_power(state));
    }
    fn loss_powers(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.loss_powers(&state[..self.n()], torque, out);
        if self.reaction.is_some() {
            out.push(self.damping_power(state));
        }
    }
    /// The machine's scene, moved with the base times the exaggeration: every point (the parts, the ends of a belt's
    /// strips, labels, arrows) by the base's translation and its tilt at its own place (`scene_mover`).
    fn scene(&self, state: &[f64], out: &mut Scene) {
        self.inner.scene(&state[..self.n()], out);
        let Some(mover) = self.scene_mover(state, out.exaggeration) else { return };
        let own = || {
            let (mut pose, mut vel) = (vec![0.0; self.inner.axes().len()], vec![0.0; self.inner.axes().len()]);
            self.inner.tool_state(&state[..self.n()], &mut pose, &mut vel);
            self.inner.scene_point(&pose)
        };
        out.tool = out.tool.or_else(own).map(&mover);
        // The tilt of what stands on it, right-handed in the scene: how the mover turns the directions x, y and z.
        let still = mover([0.0; 3]);
        let turned = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| {
            let to = mover(e);
            std::array::from_fn::<f64, 3, _>(|i| to[i] - still[i] - e[i])
        });
        // (x, y, z) x theta read back: the y of what x turns to is theta z, and so on.
        let theta = [turned[1][2], turned[2][0], turned[0][1]];
        let angle = theta.iter().map(|t| t * t).sum::<f64>().sqrt();
        let tilt = sim_core::draw::about(sim_core::draw::unit(theta), angle);
        for part in &mut out.parts {
            part.pos = mover(part.pos);
            if let sim_core::Shape::Segment { to, .. } = &mut part.shape {
                *to = mover(*to);
            }
            part.rot = sim_core::draw::compose(&tilt, &part.rot);
        }
        for frame in &mut out.frames {
            (frame.pos, frame.rot) = (mover(frame.pos), sim_core::draw::compose(&tilt, &frame.rot));
        }
        out.labels.iter_mut().for_each(|l| l.pos = mover(l.pos));
        for arrow in &mut out.arrows {
            (arrow.pos, arrow.force) = (mover(arrow.pos), sim_core::draw::apply(&tilt, arrow.force));
        }
        // The frame's members, swayed as far, each shaded by its stress against the limit where there is one.
        let (Some(stand), Some(place)) = (&self.stand, self.scene_place(state)) else { return };
        let d = self.full(state, false);
        let stress = stand.stresses(&d);
        let at = |p: [f64; 3]| -> [f64; 3] {
            let v = place.along(std::array::from_fn(|k| p[k] - self.pivot[k]));
            std::array::from_fn(|k| place.pivot[k] + v[k])
        };
        let lines = stand.lines(&d.map(|v| v * out.exaggeration));
        for (((from, to, width, member), edges), side) in lines.into_iter().zip(stand.edges(&d)).zip(&stand.sides) {
            let used = stand.max_stress.map_or(0.0, |limit| (stress[member] / limit).min(1.0));
            let part = sim_core::Part::new(
                "stand-member",
                sim_core::Shape::Segment { to: at(to), width },
                at(from),
                [0.6, 0.62, 0.65],
            );
            // The strip's y is the member's side and its z the way down (up, where the scene mirrors the frame).
            let [along, side] = [std::array::from_fn(|k| to[k] - from[k]), *side].map(|a| place.along(a));
            let along = sim_core::draw::unit(along);
            let own = [along, side, sim_core::draw::cross(along, side)];
            let [height, wide] = stand.members[member].0.size;
            let stress = sim_core::scene::Stress {
                size: [wide, height],
                round: false,
                ends: edges.map(|[pull, up, side]| [pull, side, -up * place.handed, 0.0]),
            };
            let part = part.facing(std::array::from_fn(|r| std::array::from_fn(|c| own[c][r])));
            out.parts.push(part.highlighted(used as f32).stressed(Some(stress)));
        }
    }
    /// The machine's forces where the swayed base has them, as large as the sway is (the scene draws it larger).
    fn forces(&self, state: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let from = out.len();
        self.inner.forces(&state[..self.n()], torque, out);
        if let Some(mover) = self.scene_mover(state, 1.0) {
            out[from..].iter_mut().for_each(|a| a.pos = mover(a.pos));
        }
    }
    fn stresses(&self, state: &[f64], torque: &[f64], parts: &mut [sim_core::Part]) {
        self.inner.stresses(&state[..self.n()], torque, parts);
    }
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        self.inner.scene_point(tool_pose)
    }
    fn collision_bodies(&self, state: &[f64]) -> Vec<sim_core::Aabb> {
        let mut bodies = self.inner.collision_bodies(&state[..self.n()]);
        // (A box keeps its axes: only its centre goes with the tilt.)
        if let Some(mover) = self.scene_mover(state, 1.0) {
            bodies.iter_mut().for_each(|b| b.centre = mover(b.centre));
        }
        bodies
    }
    fn collision_turns(&self, state: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        self.inner.collision_turns(&state[..self.n()])
    }
    fn collision_capsules(&self, state: &[f64]) -> Vec<sim_core::Capsule> {
        self.moved(state, self.inner.collision_capsules(&state[..self.n()]))
    }
    fn self_collision_capsules(&self, state: &[f64]) -> Vec<sim_core::Capsule> {
        self.moved(state, self.inner.self_collision_capsules(&state[..self.n()]))
    }
    fn connected_bodies(&self, state: &[f64], boxes: usize, capsules: usize) -> Option<Vec<(usize, usize)>> {
        self.inner.connected_bodies(&state[..self.n()], boxes, capsules)
    }
    /// All of them stand on the base: where it goes and how it tilts changes nothing between them.
    fn own_parts(&self, state: &[f64]) -> sim_core::OwnParts {
        self.inner.own_parts(&state[..self.n()])
    }
    fn own_parts_apart(&self) -> Option<&'static str> {
        self.inner.own_parts_apart()
    }
    fn friction_contacts(&self) -> Vec<FrictionContact> {
        self.inner.friction_contacts()
    }
    fn friction_curve(&self, i: usize, speed: f64, load_scale: f64) -> [f64; 3] {
        self.inner.friction_curve(i, speed, load_scale)
    }
    fn friction_rotary(&self, i: usize) -> bool {
        self.inner.friction_rotary(i)
    }
    fn friction_speed_limit(&self, i: usize, motor_speed: &[f64]) -> Option<f64> {
        self.inner.friction_speed_limit(i, motor_speed)
    }
    fn belt_sections(&self) -> Vec<BeltSection> {
        self.inner.belt_sections()
    }
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        self.inner.thermal_parts()
    }
    fn thermal_values(&self, id: &str) -> Option<(f64, f64)> {
        self.inner.thermal_values(id)
    }
    fn behind_gearbox_efficiency(&self, motor: usize) -> f64 {
        self.inner.behind_gearbox_efficiency(motor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::{Rk4, advance};
    use std::f64::consts::FRAC_PI_2;

    /// A point mass on a frictionless guide along x, pushed by its motor's force (torque = force), with a process force
    /// while it dwells, and a spring of `spring` N/m that holds it at x = 0.5: the smallest machine that stands on a
    /// base.
    struct Slider {
        mass: f64,
        process: f64,
        spring: f64,
        dwelling: bool,
        resonance: Option<f64>,
        /// The scene shows x the other way (a reflection).
        flipped: bool,
        axes: [AxisInfo; 1],
        motors: [MotorInfo; 1],
    }

    fn slider() -> Slider {
        Slider {
            mass: 4.0,
            process: 50.0,
            spring: 0.0,
            dwelling: false,
            resonance: None,
            flipped: false,
            axes: [AxisInfo {
                id: "x",
                key: "",
                unit: "m",
                min: 0.0,
                max: 1.0,
                max_vel: 1.0,
                max_acc: 10.0,
                max_jerk: 100.0,
            }],
            motors: [MotorInfo { id: "a", key: "" }],
        }
    }

    impl Machine for Slider {
        fn frame_momentum(&self, s: &[f64]) -> Option<FrameMomentum> {
            Some(FrameMomentum {
                linear: [self.mass * s[1], 0.0, 0.0],
                mass: self.mass,
                first_moment: [self.mass * s[0], 0.0, 0.0],
                inertia: point_inertia(self.mass, [s[0], 0.0, 0.0]),
                external: [if self.dwelling { self.process } else { 0.0 }, 0.0, 0.0],
                external_at: [s[0], 0.0, 0.0],
                ..Default::default()
            })
        }
        fn axes(&self) -> &[AxisInfo] {
            &self.axes
        }
        fn motors(&self) -> &[MotorInfo] {
            &self.motors
        }
        fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
            motors[0] = tool[0];
        }
        fn forward(&self, motors: &[f64], tool: &mut [f64]) {
            tool[0] = motors[0];
        }
        fn state_len(&self) -> usize {
            2
        }
        fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
            *state = vec![tool[0], 0.0];
            torque[0] = if self.dwelling { -self.process } else { 0.0 };
        }
        fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
            let process = if self.dwelling { self.process } else { 0.0 };
            out[0] = s[1];
            out[1] = (torque[0] + process - self.spring * (s[0] - 0.5)) / self.mass;
        }
        fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
            (pos[0], vel[0]) = (s[0], s[1]);
        }
        fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
            s[1] = vel[0];
        }
        fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
            (pos[0], vel[0]) = (s[0], s[1]);
        }
        fn feedforward_torque(&self, _: &[f64], acc: &[f64], out: &mut [f64]) {
            out[0] = self.mass * acc[0];
        }
        fn energy(&self, s: &[f64]) -> f64 {
            0.5 * self.mass * s[1] * s[1] + 0.5 * self.spring * (s[0] - 0.5).powi(2)
        }
        fn set_payload_attached(&mut self, _: bool) {}
        fn set_dwelling(&mut self, dwelling: bool) {
            self.dwelling = dwelling;
        }
        fn resonance_hz(&self, _: &[f64]) -> Option<f64> {
            self.resonance
        }
        fn motor_linear(&self, _: usize) -> bool {
            true
        }
        fn signal_infos(&self) -> Vec<SignalInfo> {
            Vec::new()
        }
        fn base_signals(&self, _: &[f64], _: &[f64], _: &mut Vec<f64>) {}
        fn scene(&self, _: &[f64], _: &mut Scene) {}
        fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
            Some([if self.flipped { -tool[0] } else { tool[0] }, 0.0, 0.0])
        }
    }

    /// Directions no tool axis shows, by hand: a planar machine's y is the scene's; an axis up a slope of 30 degrees has z
    /// across it, (-1/2, 0, cos 30), and upright (-1, 0, 0); an x along the scene's y (a left hand) leaves z alone; none
    /// shown is the scene itself.
    #[test]
    fn a_frame_is_filled_up_square_to_the_axes_it_shows() {
        let (o, c) = ([0.0; 3], 0.75f64.sqrt());
        let own = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for (shown, want) in [
            ([own[0], o, own[2]], own),
            ([[c, 0.0, 0.5], o, o], [[c, 0.0, 0.5], own[1], [-0.5, 0.0, c]]),
            ([own[2], o, o], [own[2], own[1], [-1.0, 0.0, 0.0]]),
            ([own[1], own[0], o], [own[1], own[0], own[2]]),
            ([o; 3], own),
        ] {
            let got = whole_frame(shown);
            assert!((0..9).all(|k| (got[k / 3][k % 3] - want[k / 3][k % 3]).abs() < 1e-15), "{shown:?}: {got:?}");
        }
    }

    /// `FrameMomentum::moved` is the same masses that much further along: two points summed up there, to 1e-14.
    #[test]
    fn a_moved_momentum_is_that_of_the_moved_masses() {
        let sum = |d: [f64; 3]| {
            let mut f = FrameMomentum { external: [1.0, 2.0, 3.0], external_at: d, ..Default::default() };
            let at = |r: [f64; 3]| std::array::from_fn(|k| r[k] + d[k]);
            add_point(&mut f, 2.0, at([0.3, -0.1, 0.5]), [1.0, 0.5, -0.2]);
            add_point(&mut f, 0.7, at([-0.4, 0.2, 0.1]), [0.0, -0.3, 0.9]);
            f
        };
        let d = [0.2, -0.6, 0.7];
        let (got, want) = (sum([0.0; 3]).moved(d), sum(d));
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-14);
        assert!(near(got.angular, want.angular) && near(got.first_moment, want.first_moment), "{got:?} {want:?}");
        assert!((0..3).all(|k| near(got.inertia[k], want.inertia[k])), "{got:?} {want:?}");
        assert!(near(got.external_at, want.external_at) && got.linear == want.linear && got.mass == want.mass);
    }

    /// An arm in the x-z plane turning about the y axis at the origin, its angle a from x towards z: a point mass `mass`
    /// at `length`, a rotor of `rotor` kg m^2 on its shaft (ratio 1), gravity `g` down z. Its energy parts are signals,
    /// so that the loss budget can be checked on it.
    struct Arm {
        mass: f64,
        length: f64,
        rotor: f64,
        g: f64,
        axes: [AxisInfo; 1],
        motors: [MotorInfo; 1],
    }

    fn arm(g: f64) -> Arm {
        // Its middle hanging down, where it swings stably under a constant torque (the standard suite's checks hold it
        // so).
        let (min, max) = (-FRAC_PI_2 - 0.5, -FRAC_PI_2 + 0.5);
        let axes = [AxisInfo { id: "a", key: "", unit: "rad", min, max, max_vel: 1.0, max_acc: 10.0, max_jerk: 100.0 }];
        Arm { mass: 3.0, length: 0.4, rotor: 0.02, g, axes, motors: [MotorInfo { id: "a", key: "" }] }
    }

    impl Arm {
        fn inertia(&self) -> f64 {
            self.mass * self.length * self.length + self.rotor
        }
        fn parts(&self, s: &[f64]) -> [f64; 3] {
            [0.5 * self.inertia() * s[1] * s[1], self.mass * self.g * self.length * s[0].sin(), 0.0]
        }
    }

    impl Machine for Arm {
        fn frame_momentum(&self, s: &[f64]) -> Option<FrameMomentum> {
            let (sin, cos) = s[0].sin_cos();
            let mut f = FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
            let (dir, ddir) = ([cos, 0.0, sin], [-sin, 0.0, cos]);
            let (l, m) = (self.length, self.mass);
            f.mass += m;
            add_turning(&mut f, [0.0; 3], dir, ddir, s[1], m * l * l, m * l);
            add_spin(&mut f, [0.0, -1.0, 0.0], self.rotor, s[1]);
            Some(f)
        }
        fn axes(&self) -> &[AxisInfo] {
            &self.axes
        }
        fn motors(&self) -> &[MotorInfo] {
            &self.motors
        }
        fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
            motors[0] = tool[0];
        }
        fn forward(&self, motors: &[f64], tool: &mut [f64]) {
            tool[0] = motors[0];
        }
        fn state_len(&self) -> usize {
            2
        }
        fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
            *state = vec![tool[0], 0.0];
            torque[0] = self.mass * self.g * self.length * tool[0].cos();
        }
        fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
            out[0] = s[1];
            out[1] = (torque[0] - self.mass * self.g * self.length * s[0].cos()) / self.inertia();
        }
        fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
            (pos[0], vel[0]) = (s[0], s[1]);
        }
        fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
            s[1] = vel[0];
        }
        fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
            (pos[0], vel[0]) = (s[0], s[1]);
        }
        fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
            out[0] = self.inertia() * acc[0] + self.mass * self.g * self.length * pos[0].cos();
        }
        fn energy(&self, s: &[f64]) -> f64 {
            self.parts(s).iter().sum()
        }
        fn set_payload_attached(&mut self, _: bool) {}
        fn signal_infos(&self) -> Vec<SignalInfo> {
            ENERGY_PARTS.map(|p| SignalInfo::new(format!("energy.{p}"), "", "", "J")).to_vec()
        }
        fn base_signals(&self, _: &[f64], _: &[f64], _: &mut Vec<f64>) {}
        fn effect_signals(&self, s: &[f64], _: &[f64], out: &mut Vec<f64>) {
            out.extend(self.parts(s));
        }
        fn scene(&self, _: &[f64], _: &mut Scene) {}
    }

    /// A base config with effects.base_reaction as `reaction`: 200 kg, 10 kg m^2 about each axis, the stiffnesses of
    /// `DOFS`, damping ratio `zeta`, the start pose `pose`.
    fn base_config(reaction: bool, pose: f64, stiffness: [f64; 6], zeta: f64, pivot: [f64; 3]) -> Config {
        // `Config::set_text` only changes keys that are there, so every key is written into the text.
        let mut text = format!(
            "format_version = 1\n[effects]\nbase_compliance = true\nbase_reaction = {reaction}\n[start]\n\
             pose = [{pose:?}]\n[base]\npivot_m = {pivot:?}\nmass_kg = 200.0\n"
        );
        for (k, axis) in ["x", "y", "z"].iter().enumerate() {
            text += &format!(
                "stiffness_{axis}_n_m = {:?}\ntilt_stiffness_{axis}_nm_rad = {:?}\ninertia_{axis}_kgm2 = 10.0\n",
                stiffness[k],
                stiffness[3 + k]
            );
        }
        for id in DOFS {
            text += &format!("damping_ratio_{id} = {zeta:?}\n");
        }
        Config::parse(&text).unwrap()
    }

    /// A base along x of 200 kg on 8e5 N/m, damping ratio `zeta`, pivot at the origin.
    fn on_base(zeta: f64) -> Box<dyn Machine> {
        let stiffness = [8.0e5, 0.0, 0.0, 0.0, 0.0, 0.0];
        mount(&base_config(false, 0.5, stiffness, zeta, [0.0; 3]), Box::new(slider())).unwrap()
    }

    #[test]
    fn the_base_adds_a_deflection_and_its_rate_per_compliant_direction() {
        let m = on_base(0.0);
        assert_eq!(m.state_len(), 4);
        assert_eq!(m.signal_infos()[0].id, "base.x");
        // f = sqrt(k / M) / 2 pi = sqrt(8e5 / 200) / 2 pi = 63.25 / 2 pi = 10.07 Hz.
        let modes = m.modes(&[0.5]);
        assert!((modes[0].hz - 63.245_553 / std::f64::consts::TAU).abs() < 1e-6, "{modes:?}");
        assert_eq!(m.resonance_hz(&[0.5]), Some(modes[0].hz));
    }

    #[test]
    fn the_resonance_is_the_lower_of_the_machines_and_the_bases_and_the_motor_kind_is_forwarded() {
        // The base mode is 10.07 Hz (see above); a machine resonance of 0.35 Hz without a mode shape is the lower.
        let stiffness = [8.0e5, 0.0, 0.0, 0.0, 0.0, 0.0];
        let config = base_config(false, 0.5, stiffness, 0.0, [0.0; 3]);
        let m = mount(&config, Box::new(Slider { resonance: Some(0.35), ..slider() })).unwrap();
        assert_eq!(m.resonance_hz(&[0.5]), Some(0.35));
        assert!(m.motor_linear(0));
    }

    #[test]
    fn a_force_held_at_rest_deflects_the_base_and_the_tool_by_force_over_stiffness() {
        let mut m = on_base(0.3);
        let (mut state, mut torque) = (Vec::new(), vec![0.0]);
        m.equilibrium(&[0.5], &mut state, &mut torque);
        assert_eq!(state[2], 0.0);
        // Now the process force of 50 N pushes the slider while its motor holds it with -50 N: the motor's stator
        // takes +50 N, and the base gives way by 50 / 8e5 = 62.5 um once its sway has died down (damping ratio 0.3,
        // 10 Hz: after 2 s it is down by exp(-0.3 * 63.2 * 2), nothing).
        m.set_dwelling(true);
        let mut rk = Rk4::new(state.len());
        for _ in 0..2000 {
            advance(m.as_ref(), &mut rk, &mut state, &[-50.0], 1e-3, 4);
        }
        assert!((state[2] - 62.5e-6).abs() < 1e-9, "base {}", state[2]);
        let (mut pos, mut vel) = ([0.0], [0.0]);
        m.tool_state(&state, &mut pos, &mut vel);
        assert!((pos[0] - (0.5 + 62.5e-6)).abs() < 1e-9, "tool {}", pos[0]);
    }

    #[test]
    fn an_axis_stopping_on_a_soft_base_leaves_it_ringing_at_its_natural_frequency() {
        let m = on_base(0.0);
        let (mut state, mut torque) = (Vec::new(), vec![0.0]);
        m.equilibrium(&[0.5], &mut state, &mut torque);
        // 100 N for 50 ms, then -100 N for 50 ms: the slider (4 kg) moves and stops; the base, pushed back by -100 N
        // and then +100 N, rings on after. Undamped, its zero crossings come every half period, 1 / (2 f) =
        // pi sqrt(M / k) = pi sqrt(200 / 8e5) = 49.67 ms.
        let mut rk = Rk4::new(state.len());
        let dt = 1e-4;
        let mut crossings = Vec::new();
        let mut last = state[2];
        for step in 0..20_000 {
            let t = step as f64 * dt;
            let force = if t < 0.05 {
                100.0
            } else if t < 0.1 {
                -100.0
            } else {
                0.0
            };
            advance(m.as_ref(), &mut rk, &mut state, &[force], dt, 1);
            if t > 0.1 && last.signum() != state[2].signum() {
                // Where the line between the two samples crosses zero.
                crossings.push(t + dt * last / (last - state[2]));
            }
            last = state[2];
        }
        assert!((state[1]).abs() < 1e-12, "the slider stopped");
        let half = (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
        assert!((half - std::f64::consts::PI * (200.0f64 / 8.0e5).sqrt()).abs() < 1e-6, "half period {half}");
    }

    /// Two-way (effects.base_reaction), the drive off and the belt replaced by a spring: the slider of m = 4 kg held by
    /// k_c = 2e5 N/m to the base, the base 200 kg in all (M0 = 196 kg of its own) on k_b = 8e5 N/m along x. A two-mass
    /// system, the base x0 and the slider x1 over ground: M0 x0'' = -k_b x0 + k_c (x1 - x0), m x1'' = -k_c (x1 - x0).
    /// Its modes w^2 = (p -+ sqrt(p^2 - 4 q)) / 2 with p = (k_b + k_c) / M0 + k_c / m = 5102.04 + 50000 = 55102.04 and
    /// q = k_b k_c / (M0 m) = 2.0408e8: w^2 = 3993.07 and 51108.97, 10.057 Hz and 35.981 Hz; in each the slider moves
    /// r = k_c / (k_c - m w^2) times as far as the base, 1.0868 and -45.09. Started at rest in either shape, the base
    /// swings as A cos(w t) and the slider keeps the shape, to 1e-6 of A over 0.2 s (2 and 7 periods). One-way the base
    /// rings at sqrt(k_b / 200) = 10.066 Hz whatever the slider does.
    #[test]
    fn a_slider_on_a_spring_on_a_coupled_base_swings_in_the_two_mass_modes() {
        let (m, kb, kc): (f64, f64, f64) = (4.0, 8.0e5, 2.0e5);
        let m0 = 200.0 - m;
        let (p, q) = ((kb + kc) / m0 + kc / m, kb * kc / (m0 * m));
        let modes = [-1.0, 1.0].map(|sign: f64| (0.5 * (p + sign * (p * p - 4.0 * q).sqrt())).sqrt());
        let hz = modes.map(|w| w / std::f64::consts::TAU);
        assert!((hz[0] - 10.057).abs() < 1e-3 && (hz[1] - 35.981).abs() < 1e-3, "{hz:?}");
        let config = base_config(true, 0.5, [kb, 0.0, 0.0, 0.0, 0.0, 0.0], 0.0, [0.0; 3]);
        for w in modes {
            let machine = mount(&config, Box::new(Slider { spring: kc, ..slider() })).unwrap();
            let (r, a, dt) = (kc / (kc - m * w * w), 1e-6, 1e-5);
            let mut state = vec![0.5 + (r - 1.0) * a, 0.0, a, 0.0];
            let mut rk = Rk4::new(state.len());
            let (mut swing, mut shape) = (0f64, 0f64);
            for step in 1..=20_000 {
                advance(machine.as_ref(), &mut rk, &mut state, &[0.0], dt, 1);
                swing = swing.max((state[2] - a * (w * step as f64 * dt).cos()).abs());
                shape = shape.max((state[0] - 0.5 - (r - 1.0) * state[2]).abs() / (r - 1.0).abs());
            }
            assert!(swing < 1e-6 * a && shape < 1e-6 * a, "{w} rad/s: off by {swing} m, shape by {shape} m");
        }
    }

    /// `inner` at `pose` on a base that nothing holds (springs at zero), free along `dofs`, `whole` all that sways with it at
    /// that pose about `pivot`, base and machine together: a free-floating pair. With its state at rest.
    fn floating(
        inner: Box<dyn Machine>,
        pose: f64,
        pivot: [f64; 3],
        dofs: &[usize],
        whole: [f64; 6],
    ) -> (Based, Vec<f64>) {
        let (mut state, mut torque) = (Vec::new(), [0.0]);
        inner.equilibrium(&[pose], &mut state, &mut torque);
        let at_rest = inner.frame_momentum(&state).unwrap();
        let reaction = Reaction::new(inner.as_ref(), &state, &torque, pivot, &at_rest);
        assert_eq!((&reaction.speeds, &reaction.ways), (&vec![1], &vec![vec![(0, 1.0)]]));
        let free: Vec<(usize, f64, f64, f64)> = dofs.iter().map(|&i| (i, whole[i], 0.0, 0.0)).collect();
        let m = Based {
            inner,
            springs: Springs::own(&free, whole),
            stand: None,
            pivot,
            reference: static_load(&at_rest),
            external_reference: external_wrench(&at_rest),
            inner_base_signals: 0,
            reaction: Some(reaction),
            push: Vec::new(),
            standing: None,
            floor: [0.0; 2],
        };
        state.resize(2 + 2 * dofs.len(), 0.0);
        (m, state)
    }

    /// Two free-floating bodies: a base of 17 kg and the arm on it (3 kg at 0.4 m on its joint, a rotor of 0.02 kg m^2),
    /// 20 kg and 2, 2.5 and 3 kg m^2 about the pivot (0.1, 0.05, -0.2) in all at the start pose, nothing holding them, no
    /// gravity. The base starts turning at (0.4, -0.2, 0.6) rad/s and a torque pulse swings the arm. Checked with the two
    /// bodies' own places over ground, not with the machine's formulas: the arm's mass at u + P + R (r - P), its speed that
    /// place's change (central differences over 1 us of the motion); the base body with its centre of mass at
    /// c_b = 3 (P - r0) / 17 from the pivot (so that the two balance there at the start) and its inertia what is left of
    /// the 2, 2.5 and 3 about it; the rotor J (w_y - a') about the arm's axis. Their linear momentum and their angular momentum about the
    /// ground's origin stay at their start values to 1e-8 of the largest part for 1 s, while the base turns by 0.6 rad.
    /// (With the turning base's own terms left out, as before 23 December 2026, 1.5e-1 of it is gone.)
    #[test]
    fn a_free_base_and_the_machine_on_it_keep_their_momentum() {
        let (pivot, start, whole) = ([0.1, 0.05, -0.2], 0.3, [20.0, 20.0, 20.0, 2.0, 2.5, 3.0]);
        let (m, mut state) = floating(Box::new(arm(0.0)), start, pivot, &[0, 1, 2, 3, 4, 5], whole);
        let place = |a: f64| [0.4 * f64::cos(a) - pivot[0], -pivot[1], 0.4 * f64::sin(a) - pivot[2]];
        let (r0, own) = (place(start), 17.0);
        let cb = r0.map(|r| -3.0 * r / own);
        // The base body about its own centre: the whole about the axes less the arm's mass, the base's at c_b, and the
        // rotor about y.
        let (arm0, there) = (point_inertia(3.0, r0), point_inertia(own, cb));
        let body: M3 = std::array::from_fn(|i| {
            std::array::from_fn(|j| (if i == j { whole[3 + i] - arm0[i][i] } else { 0.0 }) - there[i][j])
        });
        let at = |s: &[f64]| {
            let r = exp([s[5], s[6], s[7]]);
            let to = |p: [f64; 3]| -> [f64; 3] {
                let turned = crate::rigid::mul(&r, p);
                std::array::from_fn(|k| s[2 + k] + pivot[k] + turned[k])
            };
            (to(place(s[0])), to(cb), r)
        };
        let momenta = |s: &[f64]| {
            let mut rate = vec![0.0; s.len()];
            m.derivatives(s, &[0.0], &mut rate);
            let led = |h: f64| at(&s.iter().zip(&rate).map(|(x, r)| x + h * r).collect::<Vec<_>>());
            let ((arm_on, base_on, r_on), (arm_back, base_back, r_back)) = (led(H), led(-H));
            let speed = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] { std::array::from_fn(|k| (a[k] - b[k]) / (2.0 * H)) };
            let (arm_at, base_at, r) = at(s);
            let (va, vb) = (speed(arm_on, arm_back), speed(base_on, base_back));
            // The base's turn over 2 us in its own axes.
            let w = crate::rigid::log(&crate::rigid::matmul(&crate::rigid::transpose(&r_back), &r_on))
                .map(|w| w / (2.0 * H));
            let mut own_turn = crate::rigid::mul(&body, w);
            own_turn[1] -= 0.02 * s[1];
            let turning = crate::rigid::mul(&r, own_turn);
            let (la, lb) = (cross(arm_at, va), cross(base_at, vb));
            let linear: [f64; 3] = std::array::from_fn(|k| 3.0 * va[k] + own * vb[k]);
            let angular: [f64; 3] = std::array::from_fn(|k| 3.0 * la[k] + own * lb[k] + turning[k]);
            (linear, angular, 3.0 * norm(va))
        };
        fn norm(v: [f64; 3]) -> f64 {
            dot(v, v).sqrt()
        }
        (state[11], state[12], state[13]) = (0.4, -0.2, 0.6);
        let (linear, angular, _) = momenta(&state);
        let mut rk = Rk4::new(state.len());
        let (mut most, mut off) = (0f64, 0f64);
        for step in 0..10_000 {
            let t = step as f64 * 1e-4;
            let pulse = if t < 0.2 { 4.0 * (std::f64::consts::PI * t / 0.2).sin().powi(2) } else { 0.0 };
            advance(&m, &mut rk, &mut state, &[pulse], 1e-4, 1);
            if step % 100 == 0 {
                let (p, l, own) = momenta(&state);
                most = most.max(own);
                (0..3).for_each(|k| off = off.max((p[k] - linear[k]).abs()).max((l[k] - angular[k]).abs()));
            }
        }
        let turned = norm([state[5], state[6], state[7]]);
        println!("the arm's momentum up to {most} N s, off by {off}, turned by {turned} rad, arm at {}", state[0]);
        assert!(most > 1.0 && turned > 0.4 && off < 1e-8 * most, "{off} of {most} N s, turned by {turned} rad");
    }

    /// The skater: the slider of 4 kg without a spring on a base free to turn about z through the origin, 10 kg m^2 with
    /// the slider at 0.5 m (9 of its own), let go at rest on a base that turns at 2 rad/s. By hand, with I(x) = 9 + 4 x^2:
    /// the angular momentum stays I(0.5) 2 = 20 kg m^2/s, so the base slows to 20 / I(x); the centrifugal force takes the
    /// slider out, 1/2 4 v^2 = 1/2 20 2 - 1/2 20^2 / I(x) by the energy. At x = 1 (I = 13): 20 / 13 = 1.538462 rad/s and
    /// v = sqrt((20 - 200 / 13) / 2) = 1.519109 m/s. Without the base's terms on it the slider stood still.
    #[test]
    fn a_slider_flung_out_slows_the_turning_base_as_a_skaters_arms_do() {
        let (m, mut state) = floating(Box::new(slider()), 0.5, [0.0; 3], &[5], [200.0, 200.0, 200.0, 10.0, 10.0, 10.0]);
        state[3] = 2.0;
        let energy = m.energy(&state);
        let mut rk = Rk4::new(state.len());
        while state[0] < 1.0 {
            advance(&m, &mut rk, &mut state, &[0.0], 1e-5, 1);
            let inertia = 9.0 + 4.0 * state[0] * state[0];
            assert!((state[3] - 20.0 / inertia).abs() < 1e-8, "{} rad/s at {}", state[3], state[0]);
            let by_hand = (0.5 * (20.0 - 200.0 / inertia)).max(0.0).sqrt();
            assert!((state[1] - by_hand).abs() < 1e-6, "{} m/s against {by_hand} at {}", state[1], state[0]);
        }
        assert!((state[3] - 1.538462).abs() < 1e-4 && (state[1] - 1.519109).abs() < 1e-4, "{state:?}");
        assert!((m.energy(&state) - energy).abs() < 1e-8, "{} J against {energy} J", m.energy(&state));
    }

    /// Two-way, losses off: the arm hanging in gravity on a base along x and z (8e5 N/m) and tilting about y through a
    /// pivot 0.3 m below the arm's joint (5e3 N m/rad, soft, so that the tilt turns gravity in the arm's frame by a
    /// measurable angle), undamped. The standard suite's energy check: the arm's energy and the base's (its sway with the
    /// arm's momentum, its springs, the arm's weight on its tilt) stay within 0.1 % of what the torque pulse put in over
    /// 10 s (without the tilt's turn of gravity on the arm 0.32 %; one-way more). With a damping ratio of 0.05 the loss
    /// budget closes with the base's damping loss `power.base` and its energy in the `energy.*` signals.
    #[test]
    fn a_coupled_base_keeps_the_energy_and_closes_the_loss_budget() {
        let stiffness = [8.0e5, 0.0, 8.0e5, 0.0, 5.0e3, 0.0];
        let config = |zeta: f64| base_config(true, -FRAC_PI_2, stiffness, zeta, [0.0, 0.0, -0.3]);
        let on = |zeta: f64| mount(&config(zeta), Box::new(arm(9.81)));
        sim_core::testkit::energy_conservation(on(0.0).unwrap().as_ref());
        let damped = on(0.05).unwrap();
        assert_eq!(damped.signal_infos().last().unwrap().id, "power.base");
        sim_core::testkit::loss_budget(damped.as_ref());
    }

    /// The arm on a stand (`stand::Stand`) of four soft posts, its coupled matrices instead of `[base]`'s springs: it rests
    /// where K d = the arm's weight less the start pose's, zero; two-way, undamped, it keeps the energy, and damped the
    /// loss budget closes. Its modes are the stand's own, and its signals the six directions and the highest stress.
    #[test]
    fn a_machine_on_a_stand_keeps_the_energy_and_closes_the_loss_budget() {
        let on = |zeta: f64| {
            let text = format!(
                r#"
format_version = 1
[stand]
carries = ["a1", "b1", "c1", "d1"]
machine_mass_kg = 60.0
machine_centre_m = [0.05, 0.0, -0.1]
machine_inertia_kgm2 = [3.0, 4.0, 3.0]
damping_ratio = {zeta}
joint_stiffness_nm_rad = 1e4
node = [
  {{ id = "a0", at_m = [-0.3, -0.2, -1.0], fixed = true }}, {{ id = "a1", at_m = [-0.3, -0.2, -0.2] }},
  {{ id = "b0", at_m = [0.3, -0.2, -1.0], fixed = true }}, {{ id = "b1", at_m = [0.3, -0.2, -0.2] }},
  {{ id = "c0", at_m = [-0.3, 0.2, -1.0], fixed = true }}, {{ id = "c1", at_m = [-0.3, 0.2, -0.2] }},
  {{ id = "d0", at_m = [0.3, 0.2, -1.0], fixed = true }}, {{ id = "d1", at_m = [0.3, 0.2, -0.2] }},
]
member = [
  {{ from = "a0", to = "a1", tube_mm = [30, 30, 2] }}, {{ from = "b0", to = "b1", tube_mm = [30, 30, 2] }},
  {{ from = "c0", to = "c1", tube_mm = [30, 30, 2] }}, {{ from = "d0", to = "d1", tube_mm = [30, 30, 2] }},
]
"#
            );
            let mut cfg = base_config(true, -FRAC_PI_2, [0.0; 6], 0.0, [0.0; 3]).to_text().unwrap();
            cfg.push_str(&text.replace("format_version = 1", ""));
            mount(&Config::parse(&cfg).unwrap(), Box::new(arm(9.81))).unwrap()
        };
        sim_core::testkit::energy_conservation(on(0.0).as_ref());
        let damped = on(0.05);
        sim_core::testkit::loss_budget(damped.as_ref());
        let ids: Vec<String> = damped.signal_infos().into_iter().map(|s| s.id).collect();
        let at = ids.iter().position(|id| id == "base.x").unwrap();
        assert_eq!(&ids[at..at + 7], ["base.x", "base.y", "base.z", "base.rx", "base.ry", "base.rz", "stand.stress"]);
        let modes = damped.sway_modes(&[-FRAC_PI_2]);
        assert!(
            modes.len() >= 6 && modes.iter().any(|m| (m.damping - 0.05).abs() < 1e-12 && m.hz > 1.0 && m.hz < 40.0)
        );
    }

    /// The process force's work on the moving base is in the base's row. The slider dwells under 50 N along x on a base
    /// of 200 kg and 8e5 N/m (damping ratio 0.05: c = 2 * 0.05 * sqrt(8e5 * 200) = 1264.911 N s/m) moving at 0.3 m/s:
    /// the row is c v^2 - F v = 113.842 - 15 = 98.842 W (the force was not on at the start pose, so none is taken off).
    #[test]
    fn the_process_force_works_on_the_moving_base_in_its_row() {
        let config = base_config(true, 0.5, [8.0e5, 0.0, 0.0, 0.0, 0.0, 0.0], 0.05, [0.0; 3]);
        let mut machine = mount(&config, Box::new(slider())).unwrap();
        machine.set_dwelling(true);
        let state = [0.5, 0.0, 1e-4, 0.3];
        let mut rows = Vec::new();
        machine.loss_powers(&state, &[0.0], &mut rows);
        assert!((rows.last().unwrap() - 98.842).abs() < 1e-3, "{rows:?}");
    }

    /// The budget closes with the process force on a moving base: the slider (dwelling under 50 N along x, its motor
    /// pushing 30 N back) on a coupled base along x (200 kg, 8e5 N/m, damping ratio 0.05), integrated by RK4 over 50 ms
    /// from rest. The motor's work and the process force's on the slider's own travel, int (tau + F) x' dt, equal the
    /// change of the energy plus the base's row, int (c d'^2 - F d') dt (trapezoid on 1 us steps).
    #[test]
    fn the_budget_closes_with_the_process_force_on_a_moving_base() {
        let config = base_config(true, 0.5, [8.0e5, 0.0, 0.0, 0.0, 0.0, 0.0], 0.05, [0.0; 3]);
        let mut machine = mount(&config, Box::new(slider())).unwrap();
        machine.set_dwelling(true);
        let (dt, tau, force) = (1e-6, [-30.0], 50.0);
        let mut s = vec![0.5, 0.0, 0.0, 0.0];
        let row = |s: &[f64]| {
            let mut rows = Vec::new();
            machine.loss_powers(s, &tau, &mut rows);
            *rows.last().unwrap()
        };
        let start = machine.energy(&s);
        let (mut work, mut lost, mut last, mut fastest) = (0.0, 0.0, ((tau[0] + force) * s[1], row(&s)), 0.0f64);
        let derivative = |s: &[f64]| {
            let mut out = vec![0.0; s.len()];
            machine.derivatives(s, &tau, &mut out);
            out
        };
        for _ in 0..50_000 {
            let k1 = derivative(&s);
            let at = |k: &[f64], h: f64| s.iter().zip(k).map(|(x, d)| x + h * d).collect::<Vec<_>>();
            let k2 = derivative(&at(&k1, 0.5 * dt));
            let k3 = derivative(&at(&k2, 0.5 * dt));
            let k4 = derivative(&at(&k3, dt));
            for i in 0..s.len() {
                s[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
            }
            let now = ((tau[0] + force) * s[1], row(&s));
            (work, lost) = (work + 0.5 * dt * (now.0 + last.0), lost + 0.5 * dt * (now.1 + last.1));
            last = now;
            fastest = fastest.max(s[3].abs());
        }
        let stored = machine.energy(&s) - start;
        assert!(fastest > 1e-3 && work > 0.01, "the base moves ({fastest} m/s), the slider is pushed ({work} J)");
        assert!((work - stored - lost).abs() < 1e-9, "work {work} J, stored {stored} J, base row {lost} J");
    }

    /// The scene tilts with the base. The base is moved 2e-4 m along x and tilted 1e-3 rad about y through the origin;
    /// a part at (0.2, 0, 0.5) and a belt strip's far end at (0.8, 0, -0.25) move by t + theta x p, theta = (0, 1e-3, 0):
    /// (2e-4 + 1e-3 * 0.5, 0, -1e-3 * 0.2) = (7e-4, 0, -2e-4) and (2e-4 - 2.5e-4, 0, -8e-4) = (-5e-5, 0, -8e-4).
    #[test]
    fn the_scene_tilts_with_the_base_at_each_points_own_place() {
        let config = base_config(false, 0.5, [8.0e5, 0.0, 0.0, 0.0, 5.0e3, 0.0], 0.0, [0.0; 3]);
        let machine = mount(&config, Box::new(slider())).unwrap();
        let mut scene = Scene::default();
        let shape = sim_core::Shape::Segment { to: [0.8, 0.0, -0.25], width: 0.01 };
        scene.parts.push(sim_core::Part::new("belt", shape, [0.2, 0.0, 0.5], [1.0; 3]));
        // The slider at 0.5, then the base's x and tilt about y, then their rates.
        let state = [0.5, 0.0, 2e-4, 1e-3, 0.0, 0.0];
        machine.scene(&state, &mut scene);
        let part = &scene.parts[0];
        let sim_core::Shape::Segment { to, .. } = &part.shape else { unreachable!() };
        let (a, b) = ([7e-4, 0.0, -2e-4], [-5e-5, 0.0, -8e-4]);
        for k in 0..3 {
            assert!((part.pos[k] - [0.2, 0.0, 0.5][k] - a[k]).abs() < 1e-12, "{:?}", part.pos);
            assert!((to[k] - [0.8, 0.0, -0.25][k] - b[k]).abs() < 1e-12, "{to:?}");
        }
    }

    /// The same base move on a scene that shows x the other way (a reflection, x -> -x): the point the scene shows at
    /// (-0.2, 0, 0.5) is the machine's (0.2, 0, 0.5), which moves by (7e-4, 0, -2e-4) as above; in the scene that is
    /// (-7e-4, 0, -2e-4). (Mapping the tilt as a plain vector, not as a pseudovector, gives +2e-4 in z.)
    #[test]
    fn the_scene_tilts_with_the_base_on_a_flipped_scene() {
        let config = base_config(false, 0.5, [8.0e5, 0.0, 0.0, 0.0, 5.0e3, 0.0], 0.0, [0.0; 3]);
        let machine = mount(&config, Box::new(Slider { flipped: true, ..slider() })).unwrap();
        let mut scene = Scene::default();
        scene.parts.push(sim_core::Part::new(
            "box",
            sim_core::Shape::Box { size: [0.1; 3] },
            [-0.2, 0.0, 0.5],
            [1.0; 3],
        ));
        machine.scene(&[0.5, 0.0, 2e-4, 1e-3, 0.0, 0.0], &mut scene);
        let moved: [f64; 3] = std::array::from_fn(|k| scene.parts[0].pos[k] - [-0.2, 0.0, 0.5][k]);
        for (m, want) in moved.iter().zip([-7e-4, 0.0, -2e-4]) {
            assert!((m - want).abs() < 1e-12, "{moved:?}");
        }
    }

    /// A base lighter than what the machine moves on it cannot be: M_B - A M^-1 A^T would not be positive.
    #[test]
    fn a_coupled_base_must_be_heavier_than_what_moves_on_it() {
        let mut config = base_config(true, 0.5, [8.0e5, 0.0, 0.0, 0.0, 0.0, 0.0], 0.0, [0.0; 3]);
        config.set_text("base.mass_kg = 3.9").unwrap();
        assert!(matches!(mount(&config, Box::new(slider())), Err(ConfigError::Invalid(k)) if k == "base.mass_kg"));
        config.set_text("base.mass_kg = 4.1").unwrap();
        assert!(mount(&config, Box::new(slider())).is_ok());
    }
}
