//! What a machine is, beside what it does: its modes with their shapes (from the machine, or from its elastic model
//! linearised at a pose) and the stiffness each mode lives in; how well it moves its tool at a place of its workspace;
//! and the envelope of traces. For the app's views and `sim-cli modes --shapes` and `workspace`. No machine is named:
//! everything comes through the `Machine` interface and the config.

use crate::ability::{Limit, limits, turns};
use sim_core::{Config, ConfigError, Machine, MachineEntry};

/// A complex number as [re, im].
pub type C = [f64; 2];

pub(crate) fn mul(a: C, b: C) -> C {
    [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]
}
pub(crate) fn sub(a: C, b: C) -> C {
    [a[0] - b[0], a[1] - b[1]]
}
pub(crate) fn div(a: C, b: C) -> C {
    let d = b[0] * b[0] + b[1] * b[1];
    [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d]
}
pub(crate) fn abs(a: C) -> f64 {
    a[0].hypot(a[1])
}

/// The machine at rest at `pose` (`Machine::equilibrium`) and its small-motion matrix there: A = d(derivatives) /
/// d(state), n x n row after row, by central differences with the motor torques held at those that hold it at rest.
/// The motors are free in it, as on a machine with its drives off: no control loop holds them.
pub fn linearised(machine: &dyn Machine, pose: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let n = machine.state_len();
    let (mut rest, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(pose, &mut rest, &mut torque);
    let (mut a, mut up, mut down, mut state) = (vec![0.0; n * n], vec![0.0; n], vec![0.0; n], rest.clone());
    for j in 0..n {
        // A step of 1e-7 of the state's size: forces of 0.05 N on a belt of 5e5 N per unit strain, far above rounding.
        let h = 1e-7 * rest[j].abs().max(1.0);
        state[j] = rest[j] + h;
        machine.derivatives(&state, &torque, &mut up);
        state[j] = rest[j] - h;
        machine.derivatives(&state, &torque, &mut down);
        state[j] = rest[j];
        (0..n).for_each(|i| a[i * n + j] = (up[i] - down[i]) / (2.0 * h));
    }
    (rest, a)
}

/// The machine at rest at `pose` with its rotors held, as `Machine::modes` has its modes (motors held by their loops):
/// `linearised`'s matrix over the states that move neither a motor's angle nor its speed (`Machine::motor_state`), and
/// those states' indices. A state that moves a motor's angle (a rotor's, or on a rigid drive the joint's own) is held
/// with the state that moves its speed. The rest, the stand at `pose`.
pub fn linearised_held(machine: &dyn Machine, pose: &[f64]) -> (Vec<f64>, Vec<f64>, Vec<usize>) {
    let (rest, a) = linearised(machine, pose);
    let (n, k) = (rest.len(), machine.motors().len());
    let motors = |s: &[f64]| {
        let (mut p, mut v) = (vec![0.0; k], vec![0.0; k]);
        machine.motor_state(s, &mut p, &mut v);
        (p, v)
    };
    let (p0, v0) = motors(&rest);
    let moved = |a: &[f64], b: &[f64]| a.iter().zip(b).any(|(a, b)| (a - b).abs() > 1e-9);
    let keep: Vec<usize> = (0..n)
        .filter(|&i| {
            let mut s = rest.clone();
            s[i] += 1e-3;
            let (p, v) = motors(&s);
            !moved(&p, &p0) && !moved(&v, &v0)
        })
        .collect();
    let m = keep.len();
    let held = (0..m * m).map(|rc| a[keep[rc / m] * n + keep[rc % m]]).collect();
    (rest, held, keep)
}

/// The eigenvalue of the n x n matrix `a` nearest `shift` and its eigenvector, by inverse iteration: (A - shift I) is
/// factorised (LU with partial pivoting) and solved fifty times, each solve multiplying the part of the nearest
/// eigenvector by 1 / |lambda - shift| more than any other; then once more from the eigenvalue found, as Rayleigh's
/// iteration does, since another eigenvalue (a free machine's rigid motion at 0) may lie nearly as near the shift and
/// fade slowly. The vector is scaled so that its largest entry is 1 (real). `None` where the matrix holds a number that
/// is not finite.
pub fn eigen_near(a: &[f64], n: usize, shift: [f64; 2]) -> Option<([f64; 2], Vec<[f64; 2]>)> {
    if n == 0 || a.iter().any(|x| !x.is_finite()) {
        return None;
    }
    // A start with a part of every eigenvector: no entry zero, and not all in phase.
    eigen_from(a, n, shift, (0..n).map(|i| [1.0, 0.37 * (i as f64 + 1.0).sin()]).collect())
}

/// `eigen_near` from the vector `start`: of eigenvectors that share the eigenvalue, the one `start` has most of.
fn eigen_from(a: &[f64], n: usize, shift: C, start: Vec<C>) -> Option<(C, Vec<C>)> {
    let (lambda, x) = inverse_iteration(a, n, shift, start, 50)?;
    inverse_iteration(a, n, lambda, x, 10)
}

/// `count` solves of (A - shift I) y = x from `x`, each scaled so that its largest entry is 1, and the eigenvalue at the
/// end: (A x)_k / x_k at that entry.
fn inverse_iteration(a: &[f64], n: usize, shift: C, mut x: Vec<C>, count: usize) -> Option<(C, Vec<C>)> {
    let mut m: Vec<C> = a.iter().map(|&x| [x, 0.0]).collect();
    (0..n).for_each(|i| m[i * n + i] = sub(m[i * n + i], shift));
    let mut order: Vec<usize> = (0..n).collect();
    for k in 0..n {
        let p = (k..n).max_by(|&i, &j| abs(m[i * n + k]).total_cmp(&abs(m[j * n + k])))?;
        if p != k {
            (0..n).for_each(|c| m.swap(k * n + c, p * n + c));
            order.swap(k, p);
        }
        // A shift that is an eigenvalue exactly: the solve then gives that eigenvector at once (1e-100: `div` squares it).
        if abs(m[k * n + k]) == 0.0 {
            m[k * n + k] = [1e-100, 0.0];
        }
        for i in k + 1..n {
            let f = div(m[i * n + k], m[k * n + k]);
            m[i * n + k] = f;
            for c in k + 1..n {
                m[i * n + c] = sub(m[i * n + c], mul(f, m[k * n + c]));
            }
        }
    }
    let solve = |b: &[C]| -> Vec<C> {
        let mut y: Vec<C> = order.iter().map(|&p| b[p]).collect();
        for i in 0..n {
            for c in 0..i {
                y[i] = sub(y[i], mul(m[i * n + c], y[c]));
            }
        }
        for i in (0..n).rev() {
            for c in i + 1..n {
                y[i] = sub(y[i], mul(m[i * n + c], y[c]));
            }
            y[i] = div(y[i], m[i * n + i]);
        }
        y
    };
    let largest = |x: &[C]| (0..n).max_by(|&i, &j| abs(x[i]).total_cmp(&abs(x[j]))).unwrap_or(0);
    for _ in 0..count {
        x = solve(&x);
        let top = x[largest(&x)];
        if !(abs(top) > 0.0 && abs(top).is_finite()) {
            return None;
        }
        x.iter_mut().for_each(|v| *v = div(*v, top));
    }
    let k = largest(&x);
    let ax = (0..n).fold([0.0, 0.0], |sum: C, c| [sum[0] + a[k * n + c] * x[c][0], sum[1] + a[k * n + c] * x[c][1]]);
    Some((div(ax, x[k]), x))
}

/// An eigenvalue as a mode: its undamped natural frequency |lambda| / 2 pi in Hz and its damping ratio -Re / |lambda|.
pub fn as_mode(lambda: [f64; 2]) -> sim_core::Mode {
    let w = abs(lambda);
    sim_core::Mode { hz: w / std::f64::consts::TAU, damping: if w > 0.0 { -lambda[0] / w } else { 0.0 } }
}

/// The eigenvalue of a mode of `hz` and `damping` with its positive imaginary part, where inverse iteration starts.
fn shift_of(hz: f64, damping: f64) -> C {
    let w = std::f64::consts::TAU * hz;
    [-damping.clamp(0.0, 0.99) * w, w * (1.0 - damping.clamp(0.0, 0.99).powi(2)).sqrt()]
}

/// The kinds of stiffness a mode can live in, each with the label key `ui-modes-stiffness-<kind>`.
pub const STIFFNESS_KINDS: [&str; 6] = ["belt", "gearbox", "guide", "frame", "base", "link"];

/// The kind of stiffness a config value is, by its path: a number whose key names a stiffness (`*stiffness*`, or a
/// Young's modulus), in a table of belts, gearboxes, guides and what runs on them (friction contacts, racks, screws,
/// slides), the frame, the base or the links. End stops and a payload's swing are left out: they hold nothing at rest.
pub fn stiffness_kind(path: &str) -> Option<&'static str> {
    let (table, key) = (path.split('.').next()?, path.rsplit('.').next()?);
    let named = key.contains("stiffness") || key.contains("youngs_modulus");
    if !named || ["stop", "swing", "_t1", "_t2", "scale", "coefficient"].iter().any(|w| key.contains(w)) {
        return None;
    }
    Some(match table {
        t if t.starts_with("belt") => "belt",
        "gearbox" => "gearbox",
        t if t.starts_with("friction") || ["guide", "rack", "screw", "slide"].contains(&t) => "guide",
        "frame" => "frame",
        "base" => "base",
        t if t.starts_with("link") || t == "arm" => "link",
        _ => return None,
    })
}

/// A shape shown swinging in the 3D view (`session::mode_scene`): the pose the machine rests at, the mode's frequency
/// and its shape as a complex direction in the state, re and im. The state swings as rest + a (re sin wt + im cos wt).
#[derive(Debug, Clone, PartialEq)]
pub struct ShownMode {
    pub pose: Vec<f64>,
    pub hz: f64,
    pub re: Vec<f64>,
    pub im: Vec<f64>,
}

/// One mode of the machine at a pose, for the mode list.
#[derive(Debug, Clone)]
pub struct ModeView {
    /// As the machine reports it (`Machine::modes`): Hz and damping ratio.
    pub hz: f64,
    pub damping: f64,
    /// The same mode in the linearised model (`mode_views`), whose shape is shown where the machine gives none to show;
    /// `None` where that model has no such mode.
    pub linear: Option<sim_core::Mode>,
    /// The shape is the machine's own (`Machine::mode_shape`, or without a mode in the linearised model that of
    /// `Machine::mode_shapes`), not the linearised model's. Neither: there is no shape (`has_shape`).
    pub from_machine: bool,
    pub shape: ShownMode,
    /// The share of the mode's strain energy in each kind of stiffness (`STIFFNESS_KINDS`), largest first: twice the
    /// change of ln f of the reported mode over that of ln k when the kind's stiffnesses in the config grow by 10 %
    /// (Rayleigh: d(w^2) / dk_i is the energy in k_i over the modal mass). The shares add up to 1 where every
    /// stiffness the mode lives in is one of the kinds.
    pub stiffness: Vec<(&'static str, f64)>,
}

impl ModeView {
    /// There is a shape to show: the machine's own or the linearised model's.
    pub fn has_shape(&self) -> bool {
        self.from_machine || self.linear.is_some()
    }
}

/// The machine `config` builds, with its parts in.
pub fn build(entry: &MachineEntry, config: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    (entry.build)(&crate::catalog::resolve(entry, config)?)
}

/// How far the frequency of a mode of the linearised model may lie from the reported one's it is, and how alike their
/// shapes are at least (`Masses::likeness`): the belt axis, whose reported mode holds the pulley, is 3.7 % off.
const SAME_HZ: f64 = 0.05;
const SAME_SHAPE: f64 = 0.9;

/// The mass matrix of a machine at rest over the states `of` (positions), row by row: of the kinetic energy v^T M v / 2
/// that `Machine::energy` has at the speeds v of those positions, M_ij = (T(e_i + e_j) - T(e_i - e_j)) / 2. A position
/// without a mass there (a link's one-way bend, which only follows) counts with 1.
struct Masses {
    of: Vec<usize>,
    m: Vec<f64>,
}

impl Masses {
    /// `a` is the small-motion matrix (`linearised`): the row of a position's rate has its speed's state alone.
    fn new(machine: &dyn Machine, rest: &[f64], a: &[f64], of: Vec<usize>) -> Self {
        let n = rest.len();
        let speeds: Vec<Option<usize>> =
            of.iter().map(|&i| (0..n).find(|&j| (a[i * n + j] - 1.0).abs() < 1e-6)).collect();
        let energy = |moves: [(usize, f64); 2]| {
            let mut s = rest.to_vec();
            moves.iter().for_each(|&(k, v)| {
                if let Some(at) = speeds[k] {
                    s[at] += v;
                }
            });
            machine.energy(&s)
        };
        let c = of.len();
        let mut m: Vec<f64> = (0..c * c)
            .map(|rc| (rc / c, rc % c))
            .map(|(i, j)| (energy([(i, 1.0), (j, 1.0)]) - energy([(i, 1.0), (j, -1.0)])) / 2.0)
            .collect();
        let heaviest = (0..c).map(|i| m[i * c + i]).fold(0.0, f64::max);
        for i in 0..c {
            if !(m[i * c + i] > 1e-12 * heaviest) {
                (0..c).for_each(|j| (m[i * c + j], m[j * c + i]) = (0.0, 0.0));
                m[i * c + i] = 1.0;
            }
        }
        Self { of, m }
    }

    /// u^T M x over the coordinates that `shape` tells of (no NaN); `u` real, `x` complex.
    fn dot(&self, shape: &[f64], u: impl Fn(usize) -> f64, x: impl Fn(usize) -> C) -> C {
        let c = self.of.len();
        let told = |k: usize| shape[self.of[k]].is_finite();
        (0..c * c).filter(|rc| told(rc / c) && told(rc % c)).fold([0.0; 2], |sum, rc| {
            let (l, r) = (u(self.of[rc / c]) * self.m[rc], x(self.of[rc % c]));
            [sum[0] + l * r[0], sum[1] + l * r[1]]
        })
    }

    /// The modal assurance criterion of a machine's shape s and an eigenvector x weighted with the masses, |s^T M x|^2 /
    /// (s^T M s x^T M x): the share of the kinetic energy of x that is of the shape, 1 for the same one in any scale and
    /// phase, over the coordinates the shape tells of. (Unweighted, a wrist that weighs next to nothing counts as much
    /// as the arm, and metres as radians.)
    fn likeness(&self, shape: &[f64], x: &[C]) -> f64 {
        let part = |k: usize| self.dot(shape, |i| x[i][k], |i| [x[i][k], 0.0])[0];
        let (sx, ss) = (self.dot(shape, |i| shape[i], |i| x[i]), self.dot(shape, |i| shape[i], |i| [shape[i], 0.0])[0]);
        let whole = ss * (part(0) + part(1));
        if whole > 0.0 { (sx[0] * sx[0] + sx[1] * sx[1]) / whole } else { 0.0 }
    }

    /// The w^2 a shape swings with in the small-motion matrix `a` (n x n): from rest at positions s the accelerations are
    /// the positions' rows of A A s; Rayleigh's quotient -s^T M (A A s) / s^T M s.
    fn swings(&self, a: &[f64], shape: &[f64]) -> f64 {
        let times = |v: &[f64]| -> Vec<f64> {
            a.chunks(shape.len()).map(|row| row.iter().zip(v).map(|(a, v)| a * v).sum()).collect()
        };
        let told: Vec<f64> = shape.iter().map(|x| if x.is_finite() { *x } else { 0.0 }).collect();
        let acc = times(&times(&told));
        let with = |v: &[f64]| self.dot(shape, |i| told[i], |i| [v[i], 0.0])[0];
        -with(&acc) / with(&told)
    }
}

/// The same mode as `told[k]` (a mode reported, with its shape) in the linearised `models` (a matrix and the states it is
/// over, the last one over all): see `mode_views`.
fn same_mode(
    told: &[crate::chain::Shaped],
    k: usize,
    masses: &Masses,
    models: &[(&[f64], Vec<usize>)],
) -> Option<(sim_core::Mode, Vec<C>)> {
    let ((mode, shape), whole_model) = (&told[k], models.last()?);
    let n = whole_model.1.len();
    let shift = shift_of(mode.hz, mode.damping);
    // An oscillation (a real eigenvalue is a friction's slope at rest or a free axis's drift) of the mode's frequency.
    let fits = |(lambda, _): &(C, Vec<C>)| {
        lambda[1].abs() > 1e-6 * abs(*lambda) && (as_mode(*lambda).hz / mode.hz - 1.0).abs() <= SAME_HZ
    };
    let whole = |states: &[usize], (lambda, x): (C, Vec<C>)| {
        let mut full = vec![[0.0; 2]; n];
        states.iter().zip(x).for_each(|(&i, v)| full[i] = v);
        (lambda, full)
    };
    if shape.is_empty() {
        // shortcut: a mode the machine gives no shape of (a web's, a crane's) is known by its frequency alone;
        // `Machine::mode_shapes` for it when two of them come to lie within `SAME_HZ`.
        let off = |(lambda, _): &(C, Vec<C>)| abs(sub(*lambda, shift));
        let near = models.iter().filter_map(|(a, of)| Some(whole(of, eigen_near(a, of.len(), shift)?))).filter(fits);
        return near.min_by(|a, b| off(a).total_cmp(&off(b))).map(|(lambda, x)| (as_mode(lambda), x));
    }
    // The shapes of the modes reported at this very frequency (a symmetric machine's pair): any mix of them is a mode.
    let same: Vec<&Vec<f64>> =
        told.iter().filter(|(m, s)| (m.hz / mode.hz - 1.0).abs() < 1e-6 && !s.is_empty()).map(|(_, s)| s).collect();
    let w2 = masses.swings(whole_model.0, shape);
    let starts = [w2.max(0.0).sqrt() / std::f64::consts::TAU, mode.hz].map(|hz| shift_of(hz, mode.damping));
    models.iter().find_map(|(a, states)| {
        let start: Vec<C> = states.iter().map(|&i| [if shape[i].is_finite() { shape[i] } else { 0.0 }, 0.0]).collect();
        if start.iter().all(|x| x[0] == 0.0) {
            return None;
        }
        let found =
            starts.iter().filter_map(|at| Some(whole(states, eigen_from(a, states.len(), *at, start.clone())?)));
        let alike = |x: &[C]| same.iter().map(|s| masses.likeness(s, x)).sum::<f64>();
        let found = found.filter(fits).map(|(lambda, x)| (alike(&x), lambda, x));
        let found = found.filter(|(alike, ..)| *alike >= SAME_SHAPE).max_by(|a, b| a.0.total_cmp(&b.0));
        found.map(|(_, lambda, x)| (as_mode(lambda), x))
    })
}

/// The modes the machine reports at `pose`, lowest first, each with a shape where there is one: the machine's own for the
/// mode it shows itself (`Machine::mode_shape`), else that of the same mode in its model linearised with the motors free
/// (`linearised`) or the rotors held (`linearised_held`, as `Machine::modes` has them), its gears in contact on their K1
/// and its friction off, as the reported modes have them. The same mode is the one of the reported shape
/// (`Machine::mode_shapes`): inverse iteration starts from that shape, at the frequency it swings with in this model
/// (`Masses::swings`) and at the reported one, and what it finds counts where it is an oscillation, its shape is alike
/// (`Masses::likeness`, `SAME_SHAPE`) and its frequency within `SAME_HZ`. Where the model has none (the turn of the H4's tool on its
/// amplifier's spring with the slide held, a mode of that part alone) the machine's own shape stands, without a
/// linearised mode beside it, or none. Scaled so that the tool moves by at most 1 m per unit (or, where it does not
/// move, the largest entry is 1).
pub fn mode_views(entry: &MachineEntry, config: &Config, pose: &[f64]) -> Result<Vec<ModeView>, ConfigError> {
    crate::analysis::heavy("mode_views");
    let machine = build(entry, config)?;
    let told = machine.mode_shapes(pose);
    let resolved = crate::catalog::resolve(entry, config)?;
    // A shaft attachment's: it moves nothing of the machine's own, so it has no shape.
    let attached = crate::attachment_modes(&resolved, machine.as_ref())?;
    if told.is_empty() && attached.is_empty() {
        return Ok(Vec::new());
    }
    let modes: Vec<sim_core::Mode> = told.iter().map(|(mode, _)| *mode).collect();
    let n = machine.state_len();
    // `Machine::modes` has the gears' springs in contact, on K1, and no friction, so the linearisation its shapes come
    // from too: at rest a gear with play passes nothing, one with lost motion next to nothing, one a weight has wound up
    // is on K2 or K3 (the URDF arm's lowest mode at 9.1 Hz for 7.1), and a stuck guide is a spring to ground. The H4's
    // amplifier keeps its play: its `modes` leave it out of the arms' modes, as the play does.
    let mut engaged = crate::linear::in_motion(&resolved)?;
    if resolved.bool("effects.gearbox_stiffness_curve").is_ok() {
        engaged.set("effects.gearbox_stiffness_curve", false.into())?;
    }
    if let Ok(on) = resolved.bool("effects.amplifier_backlash") {
        engaged.set("effects.amplifier_backlash", on.into())?;
    }
    let engaged = Some((entry.build)(&engaged)?).filter(|m| m.state_len() == n);
    let still = engaged.as_deref().unwrap_or(machine.as_ref());
    let (rest, a) = linearised(still, pose);
    let (_, held, keep) = linearised_held(still, pose);
    let own = machine.mode_shape(pose);
    let mut shares = shares(entry, config, pose, &stiffness_leaves(config), &modes).into_iter();
    // The coordinates the reported shapes are of: the held rotors and pulleys, which the model may move, are none.
    let of =
        (0..n).filter(|&i| told.iter().any(|(_, s)| s.get(i).is_some_and(|x| x.is_finite() && *x != 0.0))).collect();
    let masses = Masses::new(still, &rest, &a, of);
    // The matrix with the rotors held, as nearly every machine's modes have them, then with the motors free (a single
    // joint's two masses); the states of each.
    let models = [(held.as_slice(), keep), (a.as_slice(), (0..n).collect())];
    let views = told.iter().enumerate().map(|(k, (mode, shape))| {
        let found = same_mode(&told, k, &masses, &models);
        let own = own.as_ref().filter(|(hz, _)| (hz - mode.hz).abs() <= 1e-9 * mode.hz);
        let shown = match (own, &found) {
            (Some((_, shape)), _) => {
                ShownMode { pose: pose.to_vec(), hz: mode.hz, re: shape.clone(), im: vec![0.0; n] }
            }
            (None, Some((linear, x))) => scaled(still, pose, &rest, x, linear.hz),
            (None, None) => {
                let mut x = vec![[0.0; 2]; n];
                x.iter_mut().zip(shape).filter(|(_, s)| s.is_finite()).for_each(|(x, s)| x[0] = *s);
                scaled(still, pose, &rest, &x, mode.hz)
            }
        };
        ModeView {
            hz: mode.hz,
            damping: mode.damping,
            from_machine: own.is_some() || found.is_none() && !shape.is_empty(),
            linear: found.map(|(linear, _)| linear),
            shape: shown,
            stiffness: shares.next().unwrap_or_default(),
        }
    });
    let mut views: Vec<ModeView> = views.collect();
    views.extend(attached.iter().map(|mode| ModeView {
        hz: mode.hz,
        damping: mode.damping,
        linear: None,
        from_machine: false,
        shape: ShownMode { pose: pose.to_vec(), hz: mode.hz, re: vec![0.0; n], im: vec![0.0; n] },
        stiffness: Vec::new(),
    }));
    views.sort_by(|a, b| a.hz.total_cmp(&b.hz));
    Ok(views)
}

/// The shape `x` of the linearised model as a `ShownMode`, scaled by how far it moves the tool (see `mode_views`).
fn scaled(machine: &dyn Machine, pose: &[f64], rest: &[f64], x: &[C], hz: f64) -> ShownMode {
    let axes = machine.axes().len();
    let tool = |part: usize| -> Vec<f64> {
        let state: Vec<f64> = rest.iter().zip(x).map(|(r, v)| r + 1e-6 * v[part]).collect();
        let (mut pos, mut vel) = (vec![0.0; axes], vec![0.0; axes]);
        machine.tool_state(&state, &mut pos, &mut vel);
        pos
    };
    let (at_rest, re, im) = (
        {
            let (mut pos, mut vel) = (vec![0.0; axes], vec![0.0; axes]);
            machine.tool_state(rest, &mut pos, &mut vel);
            pos
        },
        tool(0),
        tool(1),
    );
    let moved = (0..axes).map(|i| (re[i] - at_rest[i]).hypot(im[i] - at_rest[i]) / 1e-6).fold(0.0, f64::max);
    let scale = if moved > 1e-9 { 1.0 / moved } else { 1.0 };
    ShownMode {
        pose: pose.to_vec(),
        hz,
        re: x.iter().map(|v| v[0] * scale).collect(),
        im: x.iter().map(|v| v[1] * scale).collect(),
    }
}

/// The config's stiffness values by kind (`stiffness_kind`): positive numbers only.
fn stiffness_leaves(config: &Config) -> Vec<(&'static str, Vec<(String, f64)>)> {
    let mut kinds: Vec<(&'static str, Vec<(String, f64)>)> = Vec::new();
    for (path, value) in config.leaves() {
        let (Some(kind), Some(k)) = (stiffness_kind(&path), value.as_float().filter(|k| *k > 0.0)) else { continue };
        match kinds.iter_mut().find(|(have, _)| *have == kind) {
            Some((_, leaves)) => leaves.push((path, k)),
            None => kinds.push((kind, vec![(path, k)])),
        }
    }
    kinds
}

/// Per mode the machine reports at `pose` (`reported`, lowest first) the share of its strain energy in each kind of
/// stiffness, largest first (see `ModeView`): each kind's stiffnesses grow by 10 % in a machine of its own, and the
/// mode of the same place in its list moves.
fn shares(
    entry: &MachineEntry,
    config: &Config,
    pose: &[f64],
    kinds: &[(&'static str, Vec<(String, f64)>)],
    reported: &[sim_core::Mode],
) -> Vec<Vec<(&'static str, f64)>> {
    const STEP: f64 = 1.1;
    let mut out = vec![Vec::new(); reported.len()];
    for (kind, leaves) in kinds {
        let mut stiffer = config.clone();
        if leaves.iter().any(|(path, k)| crate::analysis::set_bounded(&mut stiffer, path, k * STEP).is_err()) {
            continue;
        }
        let Ok(machine) = build(entry, &stiffer) else { continue };
        let moved = machine.modes(pose);
        for ((shares, mode), stiffer) in out.iter_mut().zip(reported).zip(&moved) {
            shares.push((*kind, 2.0 * (stiffer.hz / mode.hz).ln() / STEP.ln()));
        }
    }
    out.iter_mut().for_each(|shares| shares.sort_by(|a, b| b.1.total_cmp(&a.1)));
    out
}

/// The largest acceleration the motors can give the tool at `pose` in its worst direction, m/s^2: with T = A a + g the
/// rigid model's motor torques (`Machine::feedforward_torque`, linear in the acceleration a of the axes in metres), over
/// what the gearing passes on (`Limit`), and T_k the highest torque of motor k, it holds |g_k| + |A_k . d| a <= T_k for a
/// direction d; its worst is d along its row A_k, so a = min over k of (T_k - |g_k|) / |A_k|. 0 where a motor cannot even
/// hold the tool there.
pub fn worst_acceleration(machine: &dyn Machine, pose: &[f64], limits: &[Limit]) -> f64 {
    let (axes, motors) = (machine.axes(), machine.motors().len());
    let mut hold = vec![0.0; motors];
    machine.feedforward_torque(pose, &vec![0.0; axes.len()], &mut hold);
    let mut rows = vec![0.0; motors];
    let mut torque = vec![0.0; motors];
    for (j, _) in axes.iter().enumerate().filter(|(_, axis)| axis.unit == "m") {
        let mut acc = vec![0.0; axes.len()];
        acc[j] = 1.0;
        machine.feedforward_torque(pose, &acc, &mut torque);
        let turns = turns(machine, pose, j);
        for (k, limit) in limits.iter().enumerate() {
            rows[k] += limit.asks(torque[k] - hold[k], turns[k]).powi(2);
        }
    }
    let motor = |(k, limit): (usize, &Limit)| (limit.torque - limit.asks(hold[k], 0.0).abs()) / rows[k].sqrt();
    limits.iter().enumerate().filter(|(k, _)| rows[*k] > 0.0).map(motor).fold(f64::INFINITY, f64::min).max(0.0)
}

/// A horizontal slice through what the machine reaches, at height `z` of its third axis (`workspace_slice`).
#[derive(Debug, Clone, PartialEq)]
pub struct Slice {
    /// The span of the first two axes the grid covers, (low, high) each: their ranges and half of their width beyond
    /// each end, so that the reach shows where it goes past the travel range.
    pub x: (f64, f64),
    pub y: (f64, f64),
    /// Nodes per side: node (i, j) is at x.0 + i (x.1 - x.0) / (n - 1), and likewise in y with j.
    pub n: usize,
    /// Per node, row after row (j outer): the condition number (`Machine::condition`; `INFINITY` out of reach of the
    /// kinematics), whether the machine goes there (`Machine::unreachable` has nothing against it), and the largest
    /// acceleration in the worst direction (`worst_acceleration`, with each motor's limits; NaN out of reach).
    pub condition: Vec<f64>,
    pub goes: Vec<bool>,
    pub acceleration: Vec<f64>,
}

/// The pose a workspace slice at `z` starts from: every axis at the middle of its range, the third at `z`. `None` for a
/// machine with fewer than three axes or no condition to tell (one whose motors move the tool as its axes). The command
/// line's and the app's map both ask here.
pub fn slice_pose(machine: &dyn Machine, z: f64) -> Option<Vec<f64>> {
    let axes = machine.axes();
    axes.get(2)?;
    let mut pose: Vec<f64> = axes.iter().map(|a| (a.min + a.max) / 2.0).collect();
    pose[2] = z;
    machine.condition(&pose)?;
    Some(pose)
}

/// The slice at `z` with `n` nodes a side (see `Slice`); the axes beyond the third at the middle of their ranges
/// (`slice_pose`, which also says when there is none).
pub fn workspace_slice(machine: &dyn Machine, z: f64, n: usize, limits: &[Limit]) -> Option<Slice> {
    crate::analysis::heavy("workspace_slice");
    let mut pose = slice_pose(machine, z)?;
    let axes = machine.axes();
    let span = |a: &sim_core::AxisInfo| (a.min - (a.max - a.min) / 2.0, a.max + (a.max - a.min) / 2.0);
    let (x, y) = (span(&axes[0]), span(&axes[1]));
    let at = |(low, high): (f64, f64), i: usize| low + (high - low) * i as f64 / (n - 1) as f64;
    let mut slice = Slice { x, y, n, condition: Vec::new(), goes: Vec::new(), acceleration: Vec::new() };
    for j in 0..n {
        crate::analysis::check_cancelled();
        for i in 0..n {
            (pose[0], pose[1], pose[2]) = (at(x, i), at(y, j), z);
            let condition = machine.condition(&pose).unwrap_or(f64::INFINITY);
            slice.condition.push(condition);
            slice.goes.push(machine.unreachable(&pose, 0.0).is_none());
            slice.acceleration.push(if condition.is_finite() {
                worst_acceleration(machine, &pose, limits)
            } else {
                f64::NAN
            });
        }
    }
    Some(slice)
}

/// The workspace map of a config (`workspace`).
pub struct Workspace {
    pub slice: Slice,
    /// Where the third axis stands.
    pub z: f64,
    pub axes: Vec<sim_core::AxisInfo>,
    /// The highest condition number the config rates (`ratings.max_condition_number`), 10 where it has none.
    pub limit: f64,
}

/// The slice at `z` (the middle of the third axis's range without it) with `n` nodes a side, each motor at its
/// own limits (`ability::limits`). Refused for a machine without a map (`slice_pose`) and for a `z` outside the third axis's range.
pub fn workspace(entry: &MachineEntry, cfg: &Config, z: Option<f64>, n: usize) -> Result<Workspace, ConfigError> {
    let sim = crate::Sim::new(entry, cfg)?;
    let none = || ConfigError::Part("workspace-none", entry.id.to_string());
    let axes = sim.machine.axes().to_vec();
    let third = axes.get(2).ok_or_else(none)?;
    let z = z.unwrap_or((third.min + third.max) / 2.0);
    if !(third.min..=third.max).contains(&z) {
        return Err(ConfigError::Part("workspace-z", format!("z {z}, {} to {}", third.min, third.max)));
    }
    let slice = workspace_slice(sim.machine.as_ref(), z, n, &limits(&sim)).ok_or_else(none)?;
    Ok(Workspace { slice, z, axes, limit: cfg.f64("ratings.max_condition_number").unwrap_or(10.0) })
}

impl Workspace {
    /// Where node `k` of the slice is in the first two axes.
    pub fn place(&self, k: usize) -> [f64; 2] {
        let at = |(low, high): (f64, f64), i: usize| low + (high - low) * i as f64 / (self.slice.n - 1) as f64;
        [at(self.slice.x, k % self.slice.n), at(self.slice.y, k / self.slice.n)]
    }

    /// The map in figures, over the nodes in the travel range of the first two axes: the share the machine goes to, and
    /// where it goes the highest condition number, the lowest acceleration and how much is above the rated condition.
    pub fn findings(&self) -> crate::finding::Findings {
        use crate::finding::{Finding, Findings};
        use crate::report::Plot;
        let mut out = Findings::new("workspace-title");
        // A node on the end of the range may lie a rounding error past it.
        let within = |axis: &sim_core::AxisInfo, v: f64| {
            let slack = 1e-9 * (axis.max - axis.min);
            (axis.min - slack..=axis.max + slack).contains(&v)
        };
        let s = &self.slice;
        let travel = |k: &usize| self.place(*k).iter().zip(&self.axes).all(|(v, axis)| within(axis, *v));
        let nodes: Vec<usize> = (0..s.n * s.n).filter(travel).collect();
        let goes: Vec<usize> = nodes.iter().copied().filter(|&k| s.goes[k] && s.condition[k].is_finite()).collect();
        let slice = format!("{} = {:.4} {}", self.axes[2].id, self.z, self.axes[2].unit);
        let share = |part: usize, of: usize| 100.0 * part as f64 / of as f64;
        if !nodes.is_empty() {
            out.rows.push(Finding::new("workspace_reached", &slice, share(goes.len(), nodes.len()), "%"));
        }
        if !goes.is_empty() {
            let above = goes.iter().filter(|&&k| s.condition[k] > self.limit).count();
            let worst = goes.iter().map(|&k| s.condition[k]).fold(0.0, f64::max);
            let least = goes.iter().map(|&k| s.acceleration[k]).fold(f64::INFINITY, f64::min);
            let most = goes.iter().map(|&k| s.acceleration[k]).fold(0.0, f64::max);
            out.rows.push(Finding::new("workspace_condition", &slice, worst, "1"));
            out.rows.push(Finding::new("workspace_above", &slice, share(above, goes.len()), "%"));
            out.rows.push(Finding::new("workspace_least_acceleration", &slice, least, "m/s^2"));
            out.rows.push(Finding::new("workspace_most_acceleration", &slice, most, "m/s^2"));
        }
        out.note("workspace-limit", format!("{}", self.limit));
        // Every node the machine goes to, the travel range left or not, as the app draws the map.
        let dots = |above: bool| -> Vec<[f64; 2]> {
            let there = (0..s.n * s.n).filter(|&k| s.goes[k] && s.condition[k].is_finite());
            there.filter(|&k| (s.condition[k] > self.limit) == above).map(|k| self.place(k)).collect()
        };
        let label = |axis: &sim_core::AxisInfo| format!("{} [{}]", axis.id, axis.unit);
        let lines = [("workspace-within", dots(false)), ("workspace-over", dots(true))];
        out.plots.push(Plot {
            title: "workspace-title".into(),
            x_label: label(&self.axes[0]),
            y_label: label(&self.axes[1]),
            series: lines.into_iter().map(|(name, dots)| (name.to_string(), dots, true)).collect(),
        });
        out
    }
}

/// The lowest and the highest value at each sample over `traces`, sample by sample from their starts; where a trace is
/// shorter than another, its end counts no further.
pub fn envelope<'a>(traces: impl IntoIterator<Item = &'a [f64]>) -> (Vec<f64>, Vec<f64>) {
    let (mut low, mut high): (Vec<f64>, Vec<f64>) = (Vec::new(), Vec::new());
    for trace in traces {
        for (i, &v) in trace.iter().enumerate() {
            if i < low.len() {
                (low[i], high[i]) = (low[i].min(v), high[i].max(v));
            } else {
                low.push(v);
                high.push(v);
            }
        }
    }
    (low, high)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Four axes, the first from 1 to 1.8 (0 lies outside it), the fourth from 1 to 2; the condition tells where the first
    /// and the fourth are: 1 + x0 + x3, `None` (no map) unless x0 lies in its range.
    pub(crate) struct Probe(pub(crate) Vec<sim_core::AxisInfo>, pub(crate) Vec<sim_core::MotorInfo>);

    impl Machine for Probe {
        fn axes(&self) -> &[sim_core::AxisInfo] {
            &self.0
        }
        fn motors(&self) -> &[sim_core::MotorInfo] {
            &self.1
        }
        fn inverse(&self, _: &[f64], _: &mut [f64]) {}
        fn forward(&self, _: &[f64], _: &mut [f64]) {}
        fn state_len(&self) -> usize {
            0
        }
        fn equilibrium(&self, _: &[f64], _: &mut Vec<f64>, _: &mut [f64]) {}
        fn derivatives(&self, _: &[f64], _: &[f64], _: &mut [f64]) {}
        fn tool_state(&self, _: &[f64], _: &mut [f64], _: &mut [f64]) {}
        fn set_tool_velocity(&self, _: &mut [f64], _: &[f64]) {}
        fn motor_state(&self, _: &[f64], _: &mut [f64], _: &mut [f64]) {}
        fn feedforward_torque(&self, _: &[f64], _: &[f64], _: &mut [f64]) {}
        fn energy(&self, _: &[f64]) -> f64 {
            0.0
        }
        fn set_payload_attached(&mut self, _: bool) {}
        fn signal_infos(&self) -> Vec<sim_core::SignalInfo> {
            Vec::new()
        }
        fn base_signals(&self, _: &[f64], _: &[f64], _: &mut Vec<f64>) {}
        fn scene(&self, _: &[f64], _: &mut sim_core::Scene) {}
        fn condition(&self, pose: &[f64]) -> Option<f64> {
            (1.0 - 1e-9..=1.8 + 1e-9).contains(&pose[0]).then(|| 1.0 + pose[0] + pose[3])
        }
    }

    /// Two masses side by side, m = diag(2, 1) kg, the state [x, y, x', y']. The model swings x at 10.4 Hz and y at
    /// 10.1 Hz; the machine reports x at 10.0 and y at 10.3 Hz, so each one's nearest frequency is the other's. By their
    /// shapes x is the 10.4 Hz mode and y the 10.1 Hz one. A shape no mode of the model has, (1, 1), is none's: its
    /// likeness to x's is (s^T M x)^2 / (s^T M s x^T M x) = 2^2 / (3 x 2) = 2/3 (1/2 without the masses), and it swings
    /// with w^2 = (2 w_x^2 + w_y^2) / 3.
    #[test]
    fn a_mode_is_known_by_its_shape_not_by_the_nearest_frequency() {
        let w2 = |hz: f64| (std::f64::consts::TAU * hz).powi(2);
        let mut a = vec![0.0; 16];
        (a[2], a[7], a[8], a[13]) = (1.0, 1.0, -w2(10.4), -w2(10.1));
        let masses = Masses { of: vec![0, 1], m: vec![2.0, 0.0, 0.0, 1.0] };
        let mode = |hz: f64| sim_core::Mode { hz, damping: 0.0 };
        let told = [
            (mode(10.0), vec![1.0, 0.0, 0.0, 0.0]),
            (mode(10.3), vec![0.0, 1.0, 0.0, 0.0]),
            (mode(10.2), vec![1.0, 1.0, 0.0, 0.0]),
        ];
        let models = [(a.as_slice(), (0..4).collect())];
        let found = |k: usize| same_mode(&told, k, &masses, &models).map(|(mode, _)| mode.hz);
        assert!((found(0).unwrap() - 10.4).abs() < 1e-9 && (found(1).unwrap() - 10.1).abs() < 1e-9);
        assert_eq!(found(2), None);
        let x = [[1.0, 0.0], [0.0; 2], [0.0; 2], [0.0; 2]];
        assert!((masses.likeness(&told[2].1, &x) - 2.0 / 3.0).abs() < 1e-12);
        let by_hand = (2.0 * w2(10.4) + w2(10.1)) / 3.0;
        assert!((masses.swings(&a, &told[2].1) / by_hand - 1.0).abs() < 1e-12);
    }

    /// The map's probe and its other axes are at the middle of each axis's range, the third at the slice's z: the
    /// probe at x0 = 1.4 finds the map (at 0 it found none), and every node in x0's range has its fourth axis at 1.5.
    #[test]
    fn the_workspace_slice_starts_from_the_middle_of_every_axis_s_range() {
        let axis = |min, max| sim_core::AxisInfo {
            id: "",
            key: "",
            unit: "m",
            min,
            max,
            max_vel: 1.0,
            max_acc: 1.0,
            max_jerk: 1.0,
        };
        let machine = Probe(vec![axis(1.0, 1.8), axis(-1.0, 1.0), axis(0.0, 1.0), axis(1.0, 2.0)], Vec::new());
        assert_eq!(slice_pose(&machine, 0.25), Some(vec![1.4, 0.0, 0.25, 1.5]));
        let slice = workspace_slice(&machine, 0.25, 5, &[]).unwrap();
        // Nodes at x0 = 0.6, 1.0, 1.4, 1.8, 2.2: the middle three in its range.
        for (k, c) in slice.condition.iter().enumerate() {
            let x0 = 0.6 + 0.4 * (k % 5) as f64;
            let inside = (1..=3).contains(&(k % 5));
            assert!(if inside { (c - (2.5 + x0)).abs() < 1e-12 } else { c.is_infinite() }, "node {k}: {c}");
        }
    }

    /// Two runs by hand: [1, 3, 2] and [2, 1, 2, 5] span [1, 1, 2, 5] to [2, 3, 2, 5].
    #[test]
    fn the_envelope_is_the_lowest_and_highest_of_the_runs_at_each_sample() {
        let (a, b) = ([1.0, 3.0, 2.0], [2.0, 1.0, 2.0, 5.0]);
        assert_eq!(envelope([&a[..], &b[..]]), (vec![1.0, 1.0, 2.0, 5.0], vec![2.0, 3.0, 2.0, 5.0]));
    }

    /// x'' = -w^2 x - 2 z w x' with w = 2 pi 10 and z = 0.1, as a first-order system: lambda = w (-z + i sqrt(1 - z^2)),
    /// the shape (1, lambda).
    #[test]
    fn inverse_iteration_finds_the_damped_oscillators_eigenvalue() {
        let (w, z) = (std::f64::consts::TAU * 10.0, 0.1);
        let a = [0.0, 1.0, -w * w, -2.0 * z * w];
        let (lambda, x) = eigen_near(&a, 2, [0.0, w]).unwrap();
        let exact = [-z * w, w * (1.0 - z * z).sqrt()];
        assert!(abs(sub(lambda, exact)) < 1e-9 * w, "{lambda:?} {exact:?}");
        assert!(abs(sub(div(x[1], x[0]), exact)) < 1e-9 * w);
        let mode = as_mode(lambda);
        assert!((mode.hz - 10.0).abs() < 1e-9 && (mode.damping - z).abs() < 1e-9);
    }

    /// Two axes from 0 to 1 m and five nodes a side: nodes at -0.5, 0, 0.5, 1 and 1.5, nine of them in the travel range.
    /// By hand: one of the nine is out of reach (8/9 reached), one of the other eight has condition 12 over the rated 10
    /// (1/8), the accelerations go from 1.5 to 7. A node outside the travel range, worse in everything, does not count.
    #[test]
    fn the_workspace_figures_are_those_of_the_travel_range() {
        let axis = |id| sim_core::AxisInfo {
            id,
            key: "",
            unit: "m",
            min: 0.0,
            max: 1.0,
            max_vel: 1.0,
            max_acc: 1.0,
            max_jerk: 1.0,
        };
        let mut slice = Slice {
            x: (-0.5, 1.5),
            y: (-0.5, 1.5),
            n: 5,
            condition: vec![2.0; 25],
            goes: vec![true; 25],
            acceleration: vec![3.0; 25],
        };
        let node = |i: usize, j: usize| i + 5 * j;
        (slice.condition[node(0, 2)], slice.acceleration[node(0, 2)]) = (50.0, 0.1);
        slice.goes[node(1, 1)] = false;
        (slice.condition[node(3, 3)], slice.acceleration[node(3, 3)]) = (12.0, 1.5);
        slice.acceleration[node(2, 1)] = 7.0;
        let map = Workspace { slice, z: 0.5, axes: vec![axis("x"), axis("y"), axis("z")], limit: 10.0 };
        assert_eq!(map.place(node(3, 1)), [1.0, 0.0]);
        let found = map.findings();
        let rows: Vec<(&str, f64)> = found.rows.iter().map(|r| (r.quantity, r.value)).collect();
        let hand = [
            ("workspace_reached", 800.0 / 9.0),
            ("workspace_condition", 12.0),
            ("workspace_above", 12.5),
            ("workspace_least_acceleration", 1.5),
            ("workspace_most_acceleration", 7.0),
        ];
        assert_eq!(rows.len(), hand.len());
        for (row, hand) in rows.iter().zip(hand) {
            assert!(row.0 == hand.0 && (row.1 - hand.1).abs() < 1e-9, "{row:?}, by hand {hand:?}");
        }
        // Drawn is every node it goes to: 24, two of them over the rated condition.
        assert_eq!(found.plots[0].series.iter().map(|s| s.1.len()).collect::<Vec<_>>(), [22, 2]);
    }

    #[test]
    fn stiffness_values_are_sorted_by_kind() {
        assert_eq!(stiffness_kind("belt.stiffness_ea_n"), Some("belt"));
        assert_eq!(stiffness_kind("gearbox.4.stiffness_nm_rad"), Some("gearbox"));
        assert_eq!(stiffness_kind("friction_x.bristle_stiffness_n_m"), Some("guide"));
        assert_eq!(stiffness_kind("link_bending.youngs_modulus_pa"), Some("link"));
        assert_eq!(stiffness_kind("base.tilt_stiffness_x_nm_rad"), Some("base"));
        for none in
            ["hard_stop.stiffness_n_m", "joint.stop_stiffness_nm_rad", "gearbox.stiffness_t1_nm", "mass.carriage_kg"]
        {
            assert_eq!(stiffness_kind(none), None, "{none}");
        }
    }
}
