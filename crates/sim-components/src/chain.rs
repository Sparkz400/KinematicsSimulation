//! A machine of joints, each driven by a motor through a transmission (`joint::RotaryJoint`): the machine for every
//! mechanism that can say its dynamics in joint coordinates, M(q) q'' + h(q, q') = tau. A joint's coordinate is an angle
//! (rad) or a travel (m); its gearbox's ratio is motor radians per unit of it, so a ball screw is a gearbox of ratio
//! 2 pi / lead (times any reduction before it), a rack 1 / pinion radius, a linear motor 1 (its "rotor" the forcer, its
//! torques forces). Stiffness, backlash, friction and stops are those at the joint, in its unit.
//!
//! Rigid: the rotors turn with their joints times the ratio, their inertia counts at the joint times the ratio squared,
//! and each gearbox loses its efficiency on what passes through it (two passes, as on the delta). Elastic
//! (`effects.joint_elasticity`): the rotors are states of their own behind the gearboxes' springs.
//!
//! A mechanism (`Mechanism`) gives the load's dynamics, its kinematics from joints to the tool, its own signals and
//! rating checks and its scene. Everything else (states, losses, energy, torque breakdown, friction view, heating
//! gearboxes) is here, the same for all.

use crate::joint::RotaryJoint;
use crate::mech::ThermalFeedback;
use sim_core::balance::{Balance, Balancer};
use sim_core::{
    AxisInfo, ENERGY_PARTS, FRICTION_SIGNALS, FrameMomentum, FrictionContact, LOSS_PREFIX, Machine, MotorInfo,
    RatingCheck, Scene, SignalInfo, TORQUE_PARTS, ThermalPart,
};

/// Solves the n x n system `m` (row by row) x = b by Gaussian elimination with partial pivoting; `None` where `m` is
/// singular.
pub fn solve(m: &[f64], b: &[f64]) -> Option<Vec<f64>> {
    let (mut a, mut x) = (m.to_vec(), b.to_vec());
    solve_in_place(&mut a, &mut x).then_some(x)
}

/// `solve` without its copies: eliminates `a` in place and leaves the solution in `x`; `false` where `a` is singular or
/// the solution not finite (`a` and `x` are then of no use).
pub fn solve_in_place(a: &mut [f64], x: &mut [f64]) -> bool {
    // Let the optimiser specialise the hot small systems. Same pivots and
    // arithmetic order as the general path, including the last tied pivot.
    match x.len() {
        3 => eliminate(&mut a[..9], x, 3),
        4 => eliminate(&mut a[..16], x, 4),
        8 => eliminate(&mut a[..64], x, 8),
        n => eliminate(a, x, n),
    }
}

#[inline(always)]
fn eliminate(a: &mut [f64], x: &mut [f64], n: usize) -> bool {
    for c in 0..n {
        let Some(p) = (c..n).max_by(|&i, &j| a[i * n + c].abs().total_cmp(&a[j * n + c].abs())) else { return false };
        if !(a[p * n + c].abs() > 1e-300) {
            return false;
        }
        if p != c {
            for k in 0..n {
                a.swap(p * n + k, c * n + k);
            }
            x.swap(p, c);
        }
        let (above, below) = a.split_at_mut((c + 1) * n);
        let row = &above[c * n + c..];
        for (r, under) in below.chunks_exact_mut(n).enumerate() {
            let under = &mut under[c..];
            let f = under[0] / row[0];
            for (u, v) in under.iter_mut().zip(row) {
                *u -= f * v;
            }
            x[c + 1 + r] -= f * x[c];
        }
    }
    for c in (0..n).rev() {
        let s: f64 = a[c * n + c + 1..(c + 1) * n].iter().zip(&x[c + 1..]).map(|(a, x)| a * x).sum();
        x[c] = (x[c] - s) / a[c * n + c];
    }
    x.iter().all(|v| v.is_finite())
}

/// The inverse of an n x n matrix (row by row), column by column with `solve`; `None` where it is singular.
pub fn invert(m: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut inv = vec![0.0; n * n];
    for c in 0..n {
        let e: Vec<f64> = (0..n).map(|r| if r == c { 1.0 } else { 0.0 }).collect();
        let x = solve(m, &e)?;
        for r in 0..n {
            inv[r * n + c] = x[r];
        }
    }
    Some(inv)
}

/// The eigenvalues (in no order) and the eigenvectors (the columns of the second, row by row) of the symmetric n x n
/// matrix `a` (row by row), by cyclic Jacobi rotations until the off-diagonal part is under 1e-30 of the diagonal's.
pub fn eigen(mut a: Vec<f64>, n: usize) -> (Vec<f64>, Vec<f64>) {
    let mut v: Vec<f64> = (0..n * n).map(|rc| f64::from(u8::from(rc / n == rc % n))).collect();
    for _ in 0..100 {
        let off: f64 = (0..n * n).filter(|k| k / n != k % n).map(|k| a[k].powi(2)).sum();
        let diag: f64 = (0..n).map(|k| a[k * n + k].powi(2)).sum();
        if !(off > 1e-30 * diag) {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                if a[p * n + q] == 0.0 {
                    continue;
                }
                let theta = 0.5 * (a[q * n + q] - a[p * n + p]) / a[p * n + q];
                let t = if theta == 0.0 { 1.0 } else { theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt()) };
                let (c, s) = (1.0 / (t * t + 1.0).sqrt(), t / (t * t + 1.0).sqrt());
                for k in 0..n {
                    let (akp, akq) = (a[k * n + p], a[k * n + q]);
                    a[k * n + p] = c * akp - s * akq;
                    a[k * n + q] = s * akp + c * akq;
                    let (vkp, vkq) = (v[k * n + p], v[k * n + q]);
                    v[k * n + p] = c * vkp - s * vkq;
                    v[k * n + q] = s * vkp + c * vkq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p * n + k], a[q * n + k]);
                    a[p * n + k] = c * apk - s * aqk;
                    a[q * n + k] = s * apk + c * aqk;
                }
            }
        }
    }
    ((0..n).map(|k| a[k * n + k]).collect(), v)
}

/// The eigenvalues of the symmetric n x n matrix `a` (row by row), lowest first: made tridiagonal by Householder's
/// reflections, then by QL steps with implicit shifts. To the rounding of the largest one, as `eigen`'s, for a fifth of its
/// work: a condition number is asked for at every sample.
pub fn eigenvalues(mut a: Vec<f64>, n: usize) -> Vec<f64> {
    let (mut d, mut e, mut v, mut w) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    for k in 0..n.saturating_sub(2) {
        // The reflection 1 - beta v v^T that leaves column k one entry below the diagonal; A - v w^T - w v^T, w = beta (A v -
        // (beta v^T A v / 2) v), is A between two of it.
        let first = a[(k + 1) * n + k];
        let norm = (k + 1..n).map(|r| a[r * n + k].powi(2)).sum::<f64>().sqrt();
        if norm == 0.0 {
            continue;
        }
        let kept = -norm.copysign(first);
        (k + 1..n).for_each(|r| v[r] = a[r * n + k]);
        v[k + 1] -= kept;
        let beta = 1.0 / (norm * (norm + first.abs()));
        (k + 1..n).for_each(|r| w[r] = beta * (k + 1..n).map(|c| a[r * n + c] * v[c]).sum::<f64>());
        let half = 0.5 * beta * (k + 1..n).map(|r| v[r] * w[r]).sum::<f64>();
        (k + 1..n).for_each(|r| w[r] -= half * v[r]);
        for r in k + 1..n {
            for c in k + 1..n {
                a[r * n + c] -= v[r] * w[c] + w[r] * v[c];
            }
        }
        a[(k + 1) * n + k] = kept;
    }
    for k in 0..n {
        (d[k], e[k]) = (a[k * n + k], if k + 1 < n { a[(k + 1) * n + k] } else { 0.0 });
    }
    for l in 0..n {
        // At most 60 steps an eigenvalue (it takes two or three; a NaN never settles).
        for _ in 0..60 {
            let small = |m: &usize| e[*m].abs() <= f64::EPSILON * (d[*m].abs() + d[*m + 1].abs());
            let m = (l..n - 1).find(small).unwrap_or(n - 1);
            if m == l {
                break;
            }
            let shift = (d[l + 1] - d[l]) / (2.0 * e[l]);
            let mut g = d[m] - d[l] + e[l] / (shift + (shift * shift + 1.0).sqrt().copysign(shift));
            let (mut s, mut c, mut p) = (1.0, 1.0, 0.0);
            let mut split = false;
            for i in (l..m).rev() {
                let (f, b) = (s * e[i], c * e[i]);
                let r = (f * f + g * g).sqrt();
                e[i + 1] = r;
                if r == 0.0 {
                    d[i + 1] -= p;
                    split = true;
                    break;
                }
                (s, c) = (f / r, g / r);
                g = d[i + 1] - p;
                let t = (d[i] - g) * s + 2.0 * c * b;
                p = s * t;
                d[i + 1] = g + p;
                g = c * t - b;
            }
            if !split {
                d[l] -= p;
                e[l] = g;
            }
            e[m] = 0.0;
        }
    }
    d.sort_by(f64::total_cmp);
    d
}

/// The inverse of a 3 x 3 matrix by its adjugate; `None` where it is singular.
pub fn inverse3(m: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let det = dot3(m[0], cross3(m[1], m[2]));
    if !(det.abs() > 1e-300) || !det.is_finite() {
        return None;
    }
    // The columns of the inverse are the cross products of the rows over the determinant.
    let (c0, c1, c2) = (cross3(m[1], m[2]), cross3(m[2], m[0]), cross3(m[0], m[1]));
    Some(std::array::from_fn(|i| [c0[i] / det, c1[i] / det, c2[i] / det]))
}

/// The lower of the two points at distance `l` from all three centres `c` (a parallel delta's plate from its three
/// elbows). `None` where two centres coincide or all three lie on a line, and where the spheres do not meet; with
/// `clamp` they instead give the point in the centres' plane that is nearest (the start of a Newton iteration).
pub fn lower_of_three_spheres(c: [[f64; 3]; 3], l: f64, clamp: bool) -> Option<[f64; 3]> {
    let (ex, to3) = (sub3(c[1], c[0]), sub3(c[2], c[0]));
    let d = dot3(ex, ex).sqrt();
    let ex = ex.map(|v| v / d);
    let i = dot3(ex, to3);
    let ey = sub3(to3, ex.map(|v| v * i));
    let ey_len = dot3(ey, ey).sqrt();
    if !(d > 1e-12 && ey_len > 1e-12) {
        return None;
    }
    let ey = ey.map(|v| v / ey_len);
    let ez = cross3(ex, ey);
    let j = dot3(ey, to3);
    let x = d / 2.0;
    let y = (i * i + j * j - 2.0 * i * x) / (2.0 * j);
    let z2 = l * l - x * x - y * y;
    if !clamp && !(z2 >= 0.0) {
        return None;
    }
    let z = z2.max(0.0).sqrt();
    let base: [f64; 3] = std::array::from_fn(|k| c[0][k] + x * ex[k] + y * ey[k]);
    let (up, down): ([f64; 3], [f64; 3]) =
        (std::array::from_fn(|k| base[k] + z * ez[k]), std::array::from_fn(|k| base[k] - z * ez[k]));
    Some(if up[2] < down[2] { up } else { down })
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// The 2-norm condition number of a rows x cols matrix (row by row): sqrt of the largest over the smallest eigenvalue
/// of J^T J; infinite where it is singular or has a NaN or infinite entry.
pub fn condition_number(j: &[f64], rows: usize, cols: usize) -> f64 {
    if !j.iter().all(|x| x.is_finite()) {
        return f64::INFINITY;
    }
    let jtj: Vec<f64> =
        (0..cols * cols).map(|rc| (0..rows).map(|k| j[k * cols + rc / cols] * j[k * cols + rc % cols]).sum()).collect();
    let eig = eigenvalues(jtj, cols);
    let (Some(&least), Some(&most)) = (eig.first(), eig.last()) else { return f64::INFINITY };
    if !(least > 1e-24 * most) { f64::INFINITY } else { (most / least).sqrt() }
}

/// A list of at most `N` entries on the stack (the per-step vectors of a model, which would each cost a heap allocation,
/// such as one entry per cable, per degree of freedom or per coordinate; the model checks its counts against `N`), read
/// as a slice.
#[derive(Debug, Clone, Copy)]
pub struct Short<T, const N: usize> {
    items: [T; N],
    len: usize,
}

impl<T: Copy + Default, const N: usize> Short<T, N> {
    pub fn filled(len: usize, value: T) -> Self {
        assert!(len <= N, "a list of {len} entries on the stack of {N}");
        Self { items: [value; N], len }
    }
}

impl<T: Copy, const N: usize> Short<T, N> {
    /// One entry more (a panic past `N`, as indexing is).
    pub fn push(&mut self, item: T) {
        self.items[self.len] = item;
        self.len += 1;
    }
}

impl<const N: usize> Short<f64, N> {
    pub fn zeros(len: usize) -> Self {
        Self::filled(len, 0.0)
    }
}

impl<T: Copy + Default, const N: usize> Default for Short<T, N> {
    fn default() -> Self {
        Self::filled(0, T::default())
    }
}

impl<T: Copy + Default, const N: usize> FromIterator<T> for Short<T, N> {
    fn from_iter<I: IntoIterator<Item = T>>(iter: I) -> Self {
        let mut out = Self::default();
        for v in iter {
            assert!(out.len < N, "a list of more than {N} entries on the stack");
            out.items[out.len] = v;
            out.len += 1;
        }
        out
    }
}

impl<T, const N: usize> IntoIterator for Short<T, N> {
    type Item = T;
    type IntoIter = std::iter::Take<std::array::IntoIter<T, N>>;
    fn into_iter(self) -> Self::IntoIter {
        self.items.into_iter().take(self.len)
    }
}

impl<'a, T, const N: usize> IntoIterator for &'a Short<T, N> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

impl<T, const N: usize> std::ops::Deref for Short<T, N> {
    type Target = [T];
    fn deref(&self) -> &[T] {
        &self.items[..self.len]
    }
}

impl<T, const N: usize> AsRef<[T]> for Short<T, N> {
    fn as_ref(&self) -> &[T] {
        self
    }
}

impl<T, const N: usize> std::ops::DerefMut for Short<T, N> {
    fn deref_mut(&mut self) -> &mut [T] {
        &mut self.items[..self.len]
    }
}

/// `matrix_shapes_at` with K and C diagonal: K's diagonal given, C's entry of coordinate r at the mode's w (a gear's
/// damper bridged by a Maxwell arm damps by frequency, `damping_at`).
fn generalized_shapes(m: &[f64], k: &[f64], c: impl Fn(usize, f64) -> f64, n: usize) -> Vec<Shaped> {
    let diagonal = (0..n * n).map(|rc| if rc / n == rc % n { k[rc / n] } else { 0.0 }).collect::<Vec<_>>();
    matrix_shapes_at(m, &diagonal, |r, col, w| if r == col { c(r, w) } else { 0.0 }, n)
}

/// `matrix_shapes`' modes alone.
pub fn matrix_modes(m: &[f64], k: &[f64], c: &[f64], n: usize) -> Vec<sim_core::Mode> {
    matrix_shapes(m, k, c, n).into_iter().map(|(mode, _)| mode).collect()
}

/// `matrix_shapes_at` with a constant C (symmetric, row by row).
pub fn matrix_shapes(m: &[f64], k: &[f64], c: &[f64], n: usize) -> Vec<Shaped> {
    matrix_shapes_at(m, k, |r, col, _| c[r * n + col], n)
}

/// A mode and its shape, over the problem's coordinates or in a machine's state (`Machine::mode_shapes`).
pub type Shaped = (sim_core::Mode, Vec<f64>);

/// The eigenpairs (w^2, x) of K x = w^2 M x for the symmetric n x n matrices `m` and `k` (row by row), in no order, each x
/// scaled to x^T M x = 1: the eigenvalues of L^-1 K L^-T (M = L L^T, Cholesky) by Jacobi rotations on that matrix made
/// exactly symmetric, x = L^-T y. `None` where M is not positive definite (a negative w^2 of K is the caller's to read:
/// the sqrt of it is NaN).
pub fn generalized_eigen(m: &[f64], k: &[f64], n: usize) -> Option<Vec<(f64, Vec<f64>)>> {
    let mut l = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..=i {
            let s = m[i * n + j] - (0..j).map(|p| l[i * n + p] * l[j * n + p]).sum::<f64>();
            if i == j && !(s > 0.0) {
                return None;
            }
            l[i * n + j] = if i == j { s.sqrt() } else { s / l[j * n + j] };
        }
    }
    // w = L^-1, by forward substitution column by column.
    let mut w = vec![0.0; n * n];
    for j in 0..n {
        for i in 0..n {
            let s = f64::from(u8::from(i == j)) - (0..i).map(|p| l[i * n + p] * w[p * n + j]).sum::<f64>();
            w[i * n + j] = s / l[i * n + i];
        }
    }
    // W K, then (W K) W^T, symmetrised against K's rounding and the caller's own asymmetry.
    let wk: Vec<f64> = (0..n * n).map(|rc| (0..n).map(|p| w[rc / n * n + p] * k[p * n + rc % n]).sum()).collect();
    let a: Vec<f64> = (0..n * n)
        .map(|rc| {
            let at = |r: usize, c: usize| (0..n).map(|p| wk[r * n + p] * w[c * n + p]).sum::<f64>();
            0.5 * (at(rc / n, rc % n) + at(rc % n, rc / n))
        })
        .collect();
    let (eig, v) = eigen(a, n);
    Some(
        (0..n)
            .map(|i| (eig[i], (0..n).map(|r| (0..n).map(|p| w[p * n + r] * v[p * n + i]).sum::<f64>()).collect()))
            .collect(),
    )
}

/// The modes of M x'' + C x' + K x = 0 (`n` coordinates, M, K and C symmetric, row by row): w^2 of K x = w^2 M x, the
/// eigenvalues of L^-1 K L^-T (M = L L^T) by Jacobi rotations, C's entry (r, col) at a frequency given by `c`. `hz` is
/// that undamped w (what a shaper following the mode takes). The damping ratio is the damped problem's (`damped_ratio`):
/// -Re lambda / |lambda| of the eigenvalue of M lambda^2 + C lambda + K that belongs to the mode, C at |lambda|; where
/// that is not found (an overdamped mode, or two modes' eigenvalues not told apart) the estimate on the undamped shape,
/// x^T C(w) x / (2 w) with x^T M x = 1, which differs where C couples modes that lie close (C not proportional to M
/// and K). Each with its undamped shape x. Empty where M is not positive definite.
fn matrix_shapes_at(m: &[f64], k: &[f64], c: impl Fn(usize, usize, f64) -> f64, n: usize) -> Vec<Shaped> {
    let Some(pairs) = generalized_eigen(m, k, n) else { return Vec::new() };
    let undamped: Vec<(f64, f64)> = pairs
        .iter()
        .filter_map(|(eig, x)| {
            let omega = eig.sqrt();
            let damping =
                (0..n * n).map(|rc| x[rc / n] * c(rc / n, rc % n, omega) * x[rc % n]).sum::<f64>() / (2.0 * omega);
            (omega > 0.0 && omega.is_finite()).then_some((omega, damping))
        })
        .collect();
    let seeds: Vec<[f64; 2]> = undamped.iter().map(|&(w, z)| seed(w, z)).collect();
    // X^T M X = 1 for the shapes in the columns of X, so M^-1 = X X^T.
    let m_inv: Vec<f64> = (0..n * n).map(|rc| pairs.iter().map(|(_, x)| x[rc / n] * x[rc % n]).sum()).collect();
    let shapes = pairs.into_iter().filter(|(eig, _)| *eig > 0.0 && eig.is_finite()).map(|(_, x)| x);
    undamped
        .iter()
        .zip(shapes)
        .map(|(&(omega, estimate), x)| {
            let damping = damped_ratio(&m_inv, k, &c, n, omega, estimate, &seeds).unwrap_or(estimate);
            (sim_core::Mode { hz: omega / std::f64::consts::TAU, damping }, x)
        })
        .collect()
}

/// Where a mode of undamped frequency `w` and damping ratio `z` has its eigenvalue: -z w + i w sqrt(1 - z^2).
fn seed(w: f64, z: f64) -> [f64; 2] {
    [-z * w, w * (1.0 - z * z).max(0.0).sqrt()]
}

/// The damping ratio -Re lambda / |lambda| of the eigenvalue lambda of M lambda^2 + C(|lambda|) lambda + K (M^-1 given as
/// `m_inv`) that belongs to the mode of undamped frequency `w0` and estimated ratio `z0`: the eigenvalue of the companion
/// matrix [[0, I], [-M^-1 K, -M^-1 C]] nearest the mode's `seed` (`shapes::eigen_near`), C taken anew at |lambda| until
/// it holds. `None` for an estimate of 0 (nothing to find: lambda = i w0) or of 1 and more (overdamped), where the one
/// found is nearer another mode's seed of `seeds` than its own (two modes' eigenvalues not told apart), or where the
/// iteration does not settle.
fn damped_ratio(
    m_inv: &[f64],
    k: &[f64],
    c: &impl Fn(usize, usize, f64) -> f64,
    n: usize,
    w0: f64,
    z0: f64,
    seeds: &[[f64; 2]],
) -> Option<f64> {
    if !(z0 > 0.0 && z0 < 1.0) {
        return None;
    }
    let product = |b: &[f64]| -> Vec<f64> {
        (0..n * n).map(|rc| (0..n).map(|p| m_inv[rc / n * n + p] * b[p * n + rc % n]).sum()).collect()
    };
    let stiffness = product(k);
    let size = 2 * n;
    let own = seed(w0, z0);
    let (mut lambda, mut w) = (own, w0);
    for _ in 0..50 {
        let damper = product(&(0..n * n).map(|rc| c(rc / n, rc % n, w)).collect::<Vec<_>>());
        let mut a = vec![0.0; size * size];
        for r in 0..n {
            a[r * size + n + r] = 1.0;
            for col in 0..n {
                a[(n + r) * size + col] = -stiffness[r * n + col];
                a[(n + r) * size + n + col] = -damper[r * n + col];
            }
        }
        (lambda, _) = crate::shapes::eigen_near(&a, size, lambda)?;
        let next = lambda[0].hypot(lambda[1]);
        if (next - w).abs() <= 1e-12 * w {
            let distance = |s: &[f64; 2]| (lambda[0] - s[0]).hypot(lambda[1] - s[1]);
            let nearest = seeds.iter().map(distance).fold(f64::INFINITY, f64::min);
            return (lambda[1] > 0.0 && distance(&own) <= nearest).then(|| -lambda[0] / next);
        }
        w = next;
    }
    None
}

/// The last answer of a function of the joints alone, kept for the next question at the very same joints (to the bit):
/// a step's first stage, its samples and its checks all ask for the mechanism's place at one state. Nothing but the
/// joints tells the answer, so what was asked before does not show in it. Behind a lock as `platform::Anchors`; a copy
/// starts empty.
#[derive(Debug)]
pub struct Last<const N: usize, V>(std::sync::Mutex<Option<([u64; N], V)>>);

impl<const N: usize, V> Default for Last<N, V> {
    fn default() -> Self {
        Self(std::sync::Mutex::new(None))
    }
}

impl<const N: usize, V> Clone for Last<N, V> {
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl<const N: usize, V: Clone> Last<N, V> {
    /// `find`'s answer at the joints `q` (N of them), or the one kept from the last call where that was at the same.
    pub fn at(&self, q: &[f64], find: impl FnOnce() -> Option<V>) -> Option<V> {
        let key = std::array::from_fn(|i| q[i].to_bits());
        let lock = || self.0.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((_, v)) = lock().as_ref().filter(|(k, _)| *k == key) {
            return Some(v.clone());
        }
        let found = find()?;
        *lock() = Some((key, found.clone()));
        Some(found)
    }
}

/// The elimination of a fixed-size matrix (as `solve`, the largest entry of a column as its pivot), kept for several
/// right-hand sides, without a heap allocation.
#[derive(Debug, Clone, Copy)]
pub struct Lu<const N: usize> {
    /// The upper triangle by rows; below the diagonal by columns: `lower[c][r]`, what row r took of row c.
    upper: [[f64; N]; N],
    lower: [[f64; N]; N],
    /// 1 over the upper triangle's diagonal.
    over: [f64; N],
    pivot: [usize; N],
}

impl<const N: usize> Lu<N> {
    /// `None` where `m` is singular (as `solve`).
    pub fn new(m: &[[f64; N]; N]) -> Option<Self> {
        let (mut a, mut lower, mut over, mut pivot) = (*m, [[0.0; N]; N], [0.0; N], [0; N]);
        for c in 0..N {
            let mut p = c;
            for r in c + 1..N {
                if a[r][c].abs() > a[p][c].abs() {
                    p = r;
                }
            }
            if !(a[p][c].abs() > 1e-300) {
                return None;
            }
            a.swap(p, c);
            (pivot[c], over[c]) = (p, 1.0 / a[c][c]);
            let top = a[c];
            for r in c + 1..N {
                // The whole row, what is left of the diagonal too (nothing reads it): a fixed length runs in pairs.
                let f = a[r][c] * over[c];
                for (x, t) in a[r].iter_mut().zip(&top) {
                    *x -= f * t;
                }
                lower[c][r] = f;
            }
        }
        Some(Self { upper: a, lower, over, pivot })
    }

    /// x with m x = b; `None` where it is not finite (as `solve`).
    pub fn solve(&self, mut x: [f64; N]) -> Option<[f64; N]> {
        for c in 0..N {
            x.swap(self.pivot[c], c);
            let v = x[c];
            for r in c + 1..N {
                x[r] -= self.lower[c][r] * v;
            }
        }
        for c in (0..N).rev() {
            let mut v = x[c];
            for k in c + 1..N {
                v -= self.upper[c][k] * x[k];
            }
            x[c] = v * self.over[c];
        }
        x.iter().all(|v| v.is_finite()).then_some(x)
    }

    /// m^-1 (rows), column by column; `None` where a column is not finite.
    pub fn inverse(&self) -> Option<[[f64; N]; N]> {
        let mut inv = [[0.0; N]; N];
        for c in 0..N {
            let x = self.solve(std::array::from_fn(|r| if r == c { 1.0 } else { 0.0 }))?;
            for r in 0..N {
                inv[r][c] = x[r];
            }
        }
        Some(inv)
    }
}

/// The most joints a joint machine has, driven (`MOTOR_IDS`) and passive (a rocking rod, a payload that swings about two
/// axes): the room its working values take on the stack.
const ON_STACK: usize = 10;

/// How the joints are and move, for the forces a mechanism shows (`Mechanism::forces`): their places, speeds and accelerations,
/// what each drive gives its joint, and what an obstacle pushes the tool with.
#[derive(Clone, Copy)]
pub struct Moving<'a> {
    pub q: &'a [f64],
    pub qd: &'a [f64],
    pub qdd: &'a [f64],
    pub force: &'a [f64],
    pub push: [f64; 3],
}

impl Moving<'_> {
    /// What the drives give the load at each joint once their guides' friction is taken off, M q'' + h less what pushes on
    /// the tool, whose place `tool` tells.
    pub fn on_load(&self, load: &dyn Mechanism, tool: impl Fn(&[f64]) -> Option<[f64; 3]>) -> Vec<f64> {
        const STEP: f64 = 1e-6;
        let n = self.q.len();
        let (mut mass, mut held) = (vec![0.0; n * n], vec![0.0; n]);
        load.dynamics(self.q, self.qd, &mut mass, &mut held);
        for i in 0..n {
            held[i] += (0..n).map(|j| mass[i * n + j] * self.qdd[j]).sum::<f64>();
            if self.push != [0.0; 3] {
                let at = |by: f64| {
                    let mut q = self.q.to_vec();
                    q[i] += by;
                    tool(&q)
                };
                if let (Some(a), Some(b)) = (at(-STEP), at(STEP)) {
                    held[i] -= (0..3).map(|k| self.push[k] * (b[k] - a[k]) / (2.0 * STEP)).sum::<f64>();
                }
            }
        }
        held
    }
}

/// What a mechanism tells the joint machine.
pub trait Mechanism: Send {
    /// The load's mass matrix M (n x n, row by row, without the rotors) and h with M q'' + h = the torques (forces) at
    /// the joints: velocity terms plus gravity. With the payload as it is attached. Where the mechanism has passive
    /// joints (`passive_joints`), q and q' hold them after the driven ones, and M and h are of them all.
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]);
    /// The joints' acceleration under the forces `force` at them, M(q) q'' + h(q, q') = force, where the mechanism finds
    /// it without its joints' mass matrix (a platform in its own coordinates); `false` where it does not: then by
    /// `dynamics`. The same to rounding.
    fn accelerate(&self, _q: &[f64], _qd: &[f64], _force: &[f64], _acc: &mut [f64]) -> bool {
        false
    }
    /// The load's potential energy (passive joints included, their springs not); its gravity torques are those of h at
    /// rest.
    fn potential(&self, q: &[f64]) -> f64;
    /// Joints that no motor drives, after the driven ones (a payload swinging on the flange): each with its spring
    /// (N m/rad) and damper (N m s/rad) towards zero. None by default.
    fn passive_joints(&self) -> Vec<(f64, f64)> {
        Vec::new()
    }
    /// The passive joints' position signals, one per joint in their order (their values are the joints' positions):
    /// by default those of a payload swinging on the flange, `swing.<k>.angle`.
    fn passive_signals(&self) -> Vec<SignalInfo> {
        (1..=self.passive_joints().len())
            .map(|k| SignalInfo::new(format!("swing.{k}.angle"), "group-payload-swing", "quantity-swing-angle", "rad"))
            .collect()
    }
    /// The id (`power.<id>`) and the owner's key of the loss row of the passive joints' dampers: by default the swinging
    /// payload's. `None` (no row) only where every passive joint's damper is zero.
    fn passive_loss_row(&self) -> Option<(&'static str, &'static str)> {
        Some(("payload_swing", "group-payload-swing"))
    }
    /// The passive joints' positions at rest with the driven ones at `q` (a contact pressed in by its load): all zero by
    /// default.
    fn passive_rest(&self, _q: &[f64]) -> Vec<f64> {
        vec![0.0; self.passive_joints().len()]
    }
    /// How far the tool pose moves at joints q (the driven ones) when the passive joints stand at `passive` rather than
    /// at zero, into `out` (zeroed first): a forearm rocking on its rod. Zero by default (a swinging payload's joints
    /// do not move the flange's frame).
    fn passive_shift(&self, _q: &[f64], _passive: &[f64], out: &mut [f64]) {
        out.iter_mut().for_each(|o| *o = 0.0);
    }
    /// The damping (N m s/rad) of each passive joint's own damper that `dynamics` applies (not in `passive_joints`'
    /// pair), in their order, for the modes' damping figures; missing entries 0.
    fn passive_extra_damping(&self) -> Vec<f64> {
        Vec::new()
    }
    /// How many of the first passive joints the arm's trains and held modes take free (a rocking forearm: stiff, but a
    /// mode of its own), rather than hold. 0 by default.
    fn passive_in_modes(&self) -> usize {
        0
    }
    /// A loss row of the mechanism's own (a contact's damper, a guide's friction), booked beside the joints' and the
    /// two-way modes': its id (`power.<id>`), the owner's key and the quantity's; `None` (no row) by default.
    fn loss_row(&self) -> Option<[&'static str; 3]> {
        None
    }
    /// The power the row of `loss_row` takes out, W, at all joints' q and qd (passive ones included): 0 by default.
    fn loss_power(&self, _q: &[f64], _qd: &[f64]) -> f64 {
        0.0
    }
    /// As `Machine::substeps_wanted`, for a contact on a passive joint, at all joints' q and qd: 1 by default.
    fn substeps_wanted(&self, _q: &[f64], _qd: &[f64], _dt: f64) -> u32 {
        1
    }
    /// As `Machine::rigid_model`: the bodies, one with an axis joint per joint of the mechanism and in their order; the
    /// joint machine adds the joints' names and ranges, their friction and the motors.
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        Err("error-export-no-bodies")
    }
    fn set_payload_attached(&mut self, attached: bool);
    /// As `Machine::set_payload_share`: the share of the payload carried, told after every `set_payload_attached`.
    /// Ignored by default: the payload comes and goes as a step.
    fn set_payload_share(&mut self, _share: f64) {}
    /// Whether a motor is a linear motor (its signals in m, m/s, N): `Machine::motor_linear`. False by default.
    fn linear_motor(&self, _motor: usize) -> bool {
        false
    }
    /// As `Machine::links` and `Machine::set_link_change`: the bodies whose inertial parameters a trace can be fitted for.
    fn links(&self) -> Vec<String> {
        Vec::new()
    }
    fn set_link_change(&mut self, _link: usize, _factor: f64, _moment: [f64; 3]) {}
    /// As `Machine::own_legs` and `Machine::leg_lines`.
    fn own_legs(&self) -> bool {
        false
    }
    fn leg_lines(&self, _tool: &[f64]) -> Vec<sim_core::Leg> {
        Vec::new()
    }

    /// Joints to tool pose. The joints themselves by default.
    fn forward(&self, q: &[f64], tool: &mut [f64]) {
        tool.copy_from_slice(q);
    }
    /// Tool pose to joints; `false` where it cannot be reached.
    fn inverse(&self, tool: &[f64], q: &mut [f64]) -> bool {
        q.copy_from_slice(tool);
        true
    }
    /// `forward` with its derivative d tool / d q (axes x joints, row by row) into `jac`, from the mechanism's formulas;
    /// `false` where it has none (`JointMachine::jacobian` then takes central differences, two `forward` per joint).
    fn forward_with_jacobian(&self, _q: &[f64], _tool: &mut [f64], _jac: &mut [f64]) -> bool {
        false
    }
    /// The mechanism as it is now, for a later question about it (`JointMachine::rest_slack`: thousands of poses, which
    /// a cycle's first pick need not pay for). `None`: what is asked then is worked out ahead of the change.
    fn as_it_is(&self) -> Option<Self>
    where
        Self: Sized,
    {
        None
    }
    /// Ends a step at all joints' q and qd (passive ones included): a friction of the mechanism's own that sticks takes its anchor
    /// on (as `ShaftFriction::commit`); it belongs to `memory`. Told only where there are passive joints. Nothing by default.
    fn after_step(&mut self, _q: &[f64], _qd: &[f64]) {}
    /// What `inverse` carries from one call to the next (a numerical inverse's last solution, which the next starts
    /// from), as a fixed count of numbers, for `Machine::memory`. None by default.
    fn memory(&self) -> Vec<f64> {
        Vec::new()
    }
    /// Sets back what `memory` gave (empty: none, as before the first `inverse`), as `inverse` keeps it: behind a lock.
    fn set_memory(&self, _memory: &[f64]) {}
    /// As `Machine::fault_parts` and `Machine::set_fault`. The count of passive joints and of modes stays.
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        Vec::new()
    }
    fn set_fault(&mut self, _part: &str, _kind: &str, _severity: f64) -> bool {
        false
    }
    /// Told once at the joints `q` and speeds `qd` (passive ones after the driven ones) when `part` has failed
    /// (`Machine::fault_event`): what comes off starts to fall from there.
    fn fault_event(&mut self, _q: &[f64], _qd: &[f64], _part: &str, _severity: f64) {}
    /// Whether a part gives way under its load at the joints `q` and the modes' deflections `d`; `break_through` then
    /// breaks it.
    fn overloaded(&self, _q: &[f64], _d: &[f64]) -> bool {
        false
    }
    fn break_through(&mut self, _q: &[f64], _qd: &[f64], _d: &[f64]) {}
    /// A part bends for good under too much load (`yields`).
    fn weak(&self) -> bool {
        false
    }
    /// Whether a part has bent for good within `dt` under the torque `load` each joint's transmission passes on.
    fn yields(&mut self, _load: &[f64], _dt: f64) -> bool {
        false
    }
    /// The bending modes of links that have broken off: their states are held at 0.
    fn dead_modes(&self) -> Vec<usize> {
        Vec::new()
    }
    /// Whether something has come off, for `fall`.
    fn falling(&self) -> bool {
        false
    }
    /// What has come off falls on for `dt` seconds, among the machine's parts and the obstacles `around`.
    fn fall(&mut self, _dt: f64, _around: &crate::collision::Bodies) {}
    /// As `Machine::breakage` and `Machine::set_breakage`.
    fn breakage(&self) -> Vec<f64> {
        Vec::new()
    }
    fn set_breakage(&mut self, _breakage: &[f64]) {}
    fn unreachable(&self, _tool: &[f64], _slack: f64) -> Option<&'static str> {
        None
    }
    /// `Machine::condition` at a tool pose; `None` where the tool is the joints.
    fn condition(&self, _tool: &[f64]) -> Option<f64> {
        None
    }
    /// Whether the tool pose is the joints themselves (`forward` and `inverse` as by default): then the joint speeds and
    /// accelerations are the tool's, without going through the Jacobian.
    fn tool_is_joints(&self) -> bool {
        true
    }

    /// Whether the mechanism works on a process (a press force, a cut), which `process_torque` gives: then the machine
    /// reports the power given to it as `power.process`. None by default.
    fn has_process(&self) -> bool {
        false
    }
    /// Adds the torques (forces) the process puts on the joints at positions `q` and speeds `qd` to `out`, positive
    /// turning a joint up. Not conservative and not in `dynamics`: the torque breakdown counts it among the rest, and
    /// the feedforward leaves it out, as a drive does not know it.
    fn process_torque(&self, _q: &[f64], _qd: &[f64], _out: &mut [f64]) {}
    /// The process's power into the machine, W, at all joints' q and qd, where it acts on a passive joint too (`dynamics` then has
    /// it); `None`: that of `process_torque`.
    fn process_power(&self, _q: &[f64], _qd: &[f64]) -> Option<f64> {
        None
    }

    /// As `Machine::cam` and `Machine::cam_at`: an electronic cam the mechanism runs as its cycle, its slaves the tool
    /// axes. None by default.
    fn cam(&self) -> Option<sim_core::CamMaster> {
        None
    }
    fn cam_at(&self, _master: f64, _out: &mut [[f64; 4]]) {}
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        None
    }

    /// The mechanism's own signals, after the machine's: their infos, and their values from all joints' positions, speeds and
    /// accelerations (the passive ones after the driven ones; a plan's checks may leave them out) and the force (torque) each
    /// transmission passes to its joint.
    fn signal_infos(&self) -> Vec<SignalInfo> {
        Vec::new()
    }
    fn signals(&self, _q: &[f64], _qd: &[f64], _qdd: &[f64], _force: &[f64], _out: &mut Vec<f64>) {}
    /// Whether a signal needs the joints' jerk q''' (`signals_with_jerk`): the chain works it out only then, as it costs
    /// three more evaluations of the machine's derivatives.
    fn reads_jerk(&self) -> bool {
        false
    }
    /// `signals` with the joints' jerk as well, for a mechanism that `reads_jerk`; zeros where it does not.
    fn signals_with_jerk(&self, q: &[f64], qd: &[f64], qdd: &[f64], _qddd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        self.signals(q, qd, qdd, force, out);
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        Vec::new()
    }
    /// As `Machine::rigid_guide_loads`: the loads of the guides among `signals`, at a tool pose and acceleration.
    fn rigid_guide_loads(&self, _tool: &[f64], _acc: &[f64], _out: &mut Vec<[f64; 2]>) {}

    /// The ids of the boxes `scene` draws that move with the load and can hit an obstacle (`Machine::collision_bodies`).
    fn collision_parts(&self) -> &'static [&'static str] {
        &[]
    }
    /// The ids of the segments `scene` draws, in order from the base to the tool, as the links that the check of the
    /// machine's own parts looks at (`Machine::self_collision_capsules`): each a capsule of half its width, not an
    /// obstacle's part. Empty by default: the machine's own parts are then those of `collision_parts`.
    fn collision_links(&self) -> &'static [&'static str] {
        &[]
    }
    /// Of a mechanism of several arms, whose `scene` draws one after the other: how many of the `boxes` of
    /// `collision_parts` each of them has, their links in equal shares. Parts of two arms are always checked against
    /// each other. One arm by default.
    fn collision_arms(&self, boxes: usize) -> Vec<usize> {
        vec![boxes]
    }
    /// The bodies among the parts `scene` draws that the check of the machine's own parts looks at (`Machine::own_parts`),
    /// for a mechanism that is no arm: `None`, the default, where they are those of `collision_parts` and
    /// `collision_links`.
    fn own_bodies(&self) -> Option<sim_core::OwnBodies> {
        None
    }
    /// As `Machine::own_parts_apart`.
    fn own_parts_apart(&self) -> Option<&'static str> {
        None
    }
    /// As `Machine::base_shift`, for tool axes that are not one tool's x, y, z and turns: `false`, the default, where
    /// they are.
    fn base_shift(&self, _tool: &[f64], _pivot: [f64; 3], _shift: &[f64; 6], _out: &mut [f64]) -> bool {
        false
    }

    /// For effects.base_compliance (`Machine::frame_momentum`): the load's momentum at joints q and speeds qd (passive
    /// ones included), in the frame of the tool pose's x, y, z, each driven joint's rotor adding `rotor_spin`
    /// (`RotaryJoint::spin` times its speed: N m s, or N s for a linear motor's forcer) along its own axis. `None` by default.
    fn frame_momentum(&self, _q: &[f64], _qd: &[f64], _rotor_spin: &[f64]) -> Option<FrameMomentum> {
        None
    }
    /// Beside it, for `Machine::speed_momenta`: the momentum per unit speed of each joint and per unit of each
    /// `rotor_spin`, and on a base that turns, at `nu`, the force of the load's inertia against each joint and the torque
    /// against each rotor per unit of its inertia (`OnBase`), added to what they hold. `false`, the default, where the
    /// mechanism does not say, or not for such a base.
    fn on_base(
        &self,
        _q: &[f64],
        _qd: &[f64],
        _rotor_spin: &[f64],
        _nu: Option<&[f64; 6]>,
        _joints: &mut [OnBase],
        _rotors: &mut [OnBase],
    ) -> bool {
        false
    }
    /// Bending modes of the load's links (effects.link_bending): its motion drives them and they move the tool; the
    /// joints feel them only where `flex_coupling` gives them two-way, else not (one-way, as `base::Based`). Their count
    /// must not change. Empty by default.
    fn flex_modes(&self) -> Vec<FlexMode> {
        Vec::new()
    }
    /// The force on each of `flex_modes` at the driven joints' positions q, speeds qd and accelerations qdd, in its
    /// coordinate (N).
    fn flex_loads(&self, _q: &[f64], _qd: &[f64], _qdd: &[f64], _out: &mut [f64]) {}
    /// How far the tool pose moves at joints q when the modes deflect by `deflection`, into `out` (zeroed first).
    fn flex_shift(&self, _q: &[f64], _deflection: &[f64], _out: &mut [f64]) {}
    /// Where what the bending links carry sits in the scene and how far the modes' deflections `d` move and turn it at all
    /// joints' q (passive ones included): its point, its move (m) and its turn (rad). Zero by default.
    fn bent_tool(&self, _q: &[f64], _d: &[f64]) -> [[f64; 3]; 3] {
        [[0.0; 3]; 3]
    }
    /// How far the tool pose moves at joints q by the bending's static part that has no coordinate of its own (the
    /// weights' load on a shape without inertia, state-free), into `out` (zeroed first): zero by default.
    fn static_shift(&self, _q: &[f64], out: &mut [f64]) {
        out.iter_mut().for_each(|o| *o = 0.0);
    }
    /// effects.link_bending_reaction: the modes two-way, coordinates of their own beside the joints, at all joints' q and
    /// qd (passive ones included) and the modes' deflections d and rates dd (`FlexCoupling`). `None` where they are
    /// one-way (`flex_loads`), the default.
    fn flex_coupling(&self, _q: &[f64], _qd: &[f64], _d: &[f64], _dd: &[f64]) -> Option<FlexCoupling> {
        None
    }

    /// Draws the machine at joint positions `q` (passive ones included) with the motor shafts at `rotors` (rad) turning
    /// at `rotor_speeds`.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene);
    /// `scene` with the links bent by their modes' deflections `d` (`flex_modes`), `out.exaggeration` times as far as they are.
    fn bent_scene(&self, q: &[f64], _d: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        self.scene(q, rotors, rotor_speeds, out);
    }
    /// `scene` with at least the parts the collisions are looked for with (`collision_parts`, `collision_links`), the links
    /// straight.
    fn solids(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        self.scene(q, rotors, rotor_speeds, out);
    }
    /// The forces worth seeing (`Machine::forces`), at the joints' places, speeds and accelerations and the force (torque)
    /// `force` each transmission gives its joint, as `signals` has them.
    fn forces(&self, _moving: Moving, _out: &mut Vec<sim_core::Arrow>) {}
    /// Gives the scene's parts the stress in them (`Machine::stresses`).
    fn stresses(&self, _moving: Moving, _parts: &mut [sim_core::Part]) {}
    fn scene_point(&self, _tool: &[f64]) -> Option<[f64; 3]> {
        None
    }
}

/// A bending mode of a mechanism's load (`Mechanism::flex_modes`): its modal mass (kg), stiffness (N/m) and damping
/// (N s/m), in the coordinate of its deflection (a link's tip, m; a twist's angle, rad, and kg m^2, N m/rad), the link
/// (0 the first) it bends and how.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlexMode {
    pub link: usize,
    pub mass: f64,
    pub stiffness: f64,
    pub damping: f64,
    pub kind: FlexKind,
}

/// How a link deflects in a `FlexMode`: in the plane its joint turns it in, across that plane, or twisted about its
/// length; a bend's second shape where a link bends in two (`BendSecond`, `BendAcrossSecond`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlexKind {
    Bend,
    BendAcross,
    Twist,
    BendSecond,
    BendAcrossSecond,
}

impl FlexKind {
    /// Its signal's id after `link.<n>.`, the quantity's translation key and its unit.
    fn signal(self) -> (&'static str, &'static str, &'static str) {
        match self {
            FlexKind::Bend => ("bend", "quantity-link-bend", "m"),
            FlexKind::BendAcross => ("bend_across", "quantity-link-bend-across", "m"),
            FlexKind::Twist => ("twist", "quantity-link-twist", "rad"),
            FlexKind::BendSecond => ("bend_2", "quantity-link-bend-2", "m"),
            FlexKind::BendAcrossSecond => ("bend_across_2", "quantity-link-bend-across-2", "m"),
        }
    }
}

/// The two-way bending modes (`Mechanism::flex_coupling`) at one moment, with T = 1/2 q'^T M q' + d'^T p +
/// 1/2 d'^T M_d d' their share of the kinetic energy and V + 1/2 d^T K d, V = -d^T Q_g + V_s(q), of the potential:
///
/// ```text
/// M q'' + B^T d'' = tau - h + G         G = -d (V + 1/2 d^T K d) / dq, as the bending moves the weights and K changes
/// B q'' + M_d d'' = F - K d - C d'      F = Q_g - B' q' - 1/2 M_d' d'
/// ```
///
/// B' q' and M_d' along the motion, so that T + V + 1/2 d^T K d changes by the joints' work less C d'^2 alone. K and M_d
/// follow the joints; C stays `FlexMode::damping`.
#[derive(Debug, Clone, PartialEq)]
pub struct FlexCoupling {
    /// M_d, modes x modes, row by row.
    pub mass: Vec<f64>,
    /// K, likewise.
    pub stiffness: Vec<f64>,
    /// B, modes x joints (all, passive ones included), row by row.
    pub coupling: Vec<f64>,
    /// p = B q', per mode.
    pub momentum: Vec<f64>,
    /// F, per mode.
    pub force: Vec<f64>,
    /// G, per joint.
    pub joint: Vec<f64>,
    /// V.
    pub potential: f64,
}

/// What one joint's or rotor's speed is to the base the machine stands on (`Mechanism::on_base`).
#[derive(Debug, Clone, Copy, Default)]
pub struct OnBase {
    /// The momentum and the angular momentum about the frame's origin it gives per unit.
    pub momentum: [f64; 6],
    /// What the moving base puts against it.
    pub force: f64,
}

impl OnBase {
    pub fn times(&self, k: f64) -> Self {
        Self { momentum: self.momentum.map(|p| k * p), force: k * self.force }
    }
    pub fn add(&mut self, other: &Self) {
        self.momentum.iter_mut().zip(&other.momentum).for_each(|(a, b)| *a += b);
        self.force += other.force;
    }
}

impl FlexCoupling {
    /// The mass matrix of the joints and the modes behind them, `mass` the joints' own (`all` wide).
    fn joined(&self, mass: &[f64], all: usize) -> Vec<f64> {
        let f = self.momentum.len();
        let size = all + f;
        let mut m = vec![0.0; size * size];
        for r in 0..all {
            m[r * size..r * size + all].copy_from_slice(&mass[r * all..(r + 1) * all]);
        }
        for i in 0..f {
            for j in 0..all {
                m[(all + i) * size + j] = self.coupling[i * all + j];
                m[j * size + all + i] = self.coupling[i * all + j];
            }
            m[(all + i) * size + all..(all + i + 1) * size].copy_from_slice(&self.mass[i * f..(i + 1) * f]);
        }
        m
    }
}

/// One joint as the machine sees it: its drive, the joint's id and translation key (for friction contacts and signals),
/// and where it has a gearbox ahead of a converter (screw, rack): the joint's travel per radian of the gearbox output,
/// so that the torque at the gearbox output is the joint force times it (signal `gearbox.<motor>.output_torque`).
#[derive(Debug, Clone)]
pub struct JointSpec {
    pub drive: RotaryJoint,
    pub id: &'static str,
    pub key: &'static str,
    pub gear_lever: Option<f64>,
    /// The joint's unit: "m" for a travel, "rad" for an angle (the axes may be the tool's, in other units).
    pub unit: &'static str,
}

/// One number per joint and one per pair of joints, on the stack: the integrator asks for
/// them four times a sub-step, and the heap's allocations were a tenth of a six-joint arm's step.
type Joints = Short<f64, ON_STACK>;
type Square = Short<f64, { ON_STACK * ON_STACK }>;
/// One per joint and per bending mode, five modes a link (two shapes in either plane, and its twist).
type PerMode = Short<f64, 64>;

pub struct JointMachine<M: Mechanism> {
    pub mechanism: M,
    pub joints: Vec<JointSpec>,
    pub elastic: bool,
    pub thermal: Option<ThermalFeedback>,
    /// Per joint, the efficiency its own gearbox has at the reference temperature, which `thermal`'s law warms from:
    /// empty where every joint has the shared `[gearbox]`'s (`ThermalFeedback::efficiency`). A machine whose joints have
    /// gearboxes of their own (`[gearbox.<k>]`) sets it.
    pub gear_efficiencies: Vec<f64>,
    pub axes: Vec<AxisInfo>,
    pub motors: Vec<MotorInfo>,
    brake_engaged: bool,
    /// `Machine::setpoint_slack`, worked out when first asked for (`rest_sag`, 1.4 s on the seven-joint arm).
    rest_slack: std::sync::OnceLock<f64>,
    /// The mechanism as built, once something `rest_sag` reads has changed before it was asked for.
    built: Option<Box<M>>,
    /// Whether the payload is attached, as `set_payload_attached` last had it (attached as built).
    payload_attached: bool,
    payload_share: f64,
    /// `Mechanism::passive_joints`: their angles and speeds follow the joint machine's own states.
    passive: Vec<(f64, f64)>,
    /// `Mechanism::passive_loss_row`, where there are passive joints.
    passive_row: Option<(&'static str, &'static str)>,
    /// How many bending modes the mechanism has (`Mechanism::flex_modes`); their deflections and rates end the state,
    /// after the passive joints'.
    flex: usize,
    /// Whether the modes are two-way (`Mechanism::flex_coupling`).
    two_way: bool,
    /// An obstacle's push on the contact coordinates (`Machine::set_tool_force`): the joints, driven and passive, and the
    /// links' bending modes. Held until changed; empty for none.
    push: Vec<f64>,
    /// The forces on the joints' own coordinates (`Machine::set_axis_force`), empty for none, and whether the axes are the joints.
    axis_push: Vec<f64>,
    axes_are_joints: bool,
    /// `Machine::take_fault_energy`.
    fault_energy: f64,
    balance: Balance,
}

/// The losses of one moment: per joint its friction, its motor's friction with the brake, its gearbox; then the stops
/// and what the ripple gives off. And per joint the gearbox loss as a torque at the rotor.
struct Losses {
    /// Three per joint and at most seven more.
    powers: Short<f64, { 3 * ON_STACK + 7 }>,
    gear_at_rotor: Joints,
}

impl<M: Mechanism> JointMachine<M> {
    /// `axes` as many as joints, or fewer where the joints are redundant to the tool (a seven-joint arm whose tool has
    /// six axes: the mechanism's `inverse` resolves the redundancy); one motor per joint, in their order.
    pub fn new(
        mechanism: M,
        joints: Vec<JointSpec>,
        elastic: bool,
        thermal: Option<ThermalFeedback>,
        axes: Vec<AxisInfo>,
        motors: Vec<MotorInfo>,
    ) -> Self {
        assert!(axes.len() <= joints.len() && joints.len() == motors.len());
        let (passive, flex) = (mechanism.passive_joints(), mechanism.flex_modes().len());
        // Without a row the dampers' heat would be lost from the budget.
        let passive_row = if passive.is_empty() { None } else { mechanism.passive_loss_row() };
        assert!(passive_row.is_some() || passive.iter().all(|(_, c)| *c == 0.0));
        let rest = vec![0.0; joints.len() + passive.len()];
        let two_way = flex > 0 && mechanism.flex_coupling(&rest, &rest, &vec![0.0; flex], &vec![0.0; flex]).is_some();
        // (Somewhere in the joints' ranges, each at another place.)
        let at: Vec<f64> = (axes.iter().enumerate())
            .map(|(i, a)| a.min + (a.max - a.min) * (0.3 + 0.05 * i as f64))
            .chain(std::iter::repeat(0.0))
            .take(joints.len())
            .collect();
        let mut stands = vec![0.0; axes.len()];
        mechanism.forward(&at, &mut stands);
        let axes_are_joints = axes.len() == joints.len() && stands == at;
        let mut machine = Self {
            axis_push: Vec::new(),
            axes_are_joints,
            mechanism,
            joints,
            elastic,
            thermal,
            gear_efficiencies: Vec::new(),
            axes,
            motors,
            brake_engaged: false,
            rest_slack: std::sync::OnceLock::new(),
            built: None,
            payload_attached: true,
            payload_share: 1.0,
            passive,
            passive_row,
            flex,
            two_way,
            push: Vec::new(),
            fault_energy: 0.0,
            balance: Balance::default(),
        };
        machine.fit_switches();
        machine
    }

    /// Gives each gearbox's efficiency switch the least inertia its joint drives (`Gearbox::fit_switch`): 1 / (M^-1)_kk, all
    /// else free to give way (the other joints, the passive ones, two-way bending's modes), over a spread of poses in
    /// the axes' ranges, with the payload and without.
    fn fit_switches(&mut self) {
        // (A spread: each axis by its own irrational step, Weyl's sequence; a loss-free gear has no switch.)
        const POSES: usize = 24;
        let (n, attached) = (self.n(), self.payload_attached);
        let mut least = vec![f64::INFINITY; n];
        if self.joints.iter().all(|j| j.drive.gearbox.efficiency == 1.0) {
            return;
        }
        // The inverse from no last solution, whose memory stays as the run has it (`rest_slack`).
        let kept = self.mechanism.memory();
        for carried in [!attached, attached] {
            self.mechanism.set_payload_attached(carried);
            for pose in 0..POSES {
                let along = |i: usize| (0.5 + pose as f64 * (2.0 + i as f64).sqrt().fract()).fract();
                let tool: Vec<f64> =
                    self.axes.iter().enumerate().map(|(i, a)| a.min + (a.max - a.min) * along(i)).collect();
                let mut q = vec![0.0; n];
                self.mechanism.set_memory(&[]);
                self.mechanism.inverse(&tool, &mut q);
                if !q.iter().all(|q| q.is_finite()) {
                    continue;
                }
                q.extend(self.mechanism.passive_rest(&q));
                let inertia = self.driven_inertia(&q);
                least.iter_mut().zip(inertia).filter(|(_, j)| *j > 0.0).for_each(|(l, j)| *l = l.min(j));
            }
        }
        self.mechanism.set_memory(&kept);
        if self.payload_share != f64::from(u8::from(attached)) {
            self.mechanism.set_payload_share(self.payload_share);
        }
        for (joint, j) in self.joints.iter_mut().zip(least) {
            joint.drive.gearbox.fit_switch(j);
        }
    }

    /// 1 / (M^-1)_kk of each driven joint at all joints' q (`fit_switches`), NaN where the mass matrix is singular.
    fn driven_inertia(&self, q: &[f64]) -> Vec<f64> {
        let (all, f, still) = (q.len(), self.flex, vec![0.0; q.len()]);
        let (mut mass, _) = self.load_all(q, &still);
        if !self.elastic {
            (0..self.n()).for_each(|k| mass[k * all + k] += self.joints[k].drive.reflected_inertia());
        }
        let coupling =
            self.two_way.then(|| self.mechanism.flex_coupling(q, &still, &vec![0.0; f], &vec![0.0; f])).flatten();
        let (size, whole) = match &coupling {
            None => (all, mass.to_vec()),
            Some(c) => (all + f, c.joined(&mass, all)),
        };
        (0..self.n())
            .map(|k| {
                let unit: Vec<f64> = (0..size).map(|i| if i == k { 1.0 } else { 0.0 }).collect();
                solve(&whole, &unit).map_or(f64::NAN, |x| 1.0 / x[k])
            })
            .collect()
    }

    /// The balancers (`[[balancer]]`) in the driven joints' mass matrix (`all` wide) and load at q: their inertia, the
    /// counterweights the joint carries along, their force and, at the speeds qd, their friction.
    /// shortcut: a spring's own rate is not in the held modes (`coupled_modes`); it is some N/mm beside a drive's N/um.
    fn add_balance(&self, q: &[f64], mass: &mut [f64], bias: &mut [f64], all: usize) {
        for k in 0..if self.balance.is_empty() { 0 } else { self.n() } {
            mass[k * all + k] += self.balance.inertia(k) + self.balance.carried(k);
            bias[k] -= self.balance.force(k, q[k]);
        }
    }
    /// The balancers' friction on joint k.
    fn balance_drag(&self, k: usize, q: &[f64], qd: &[f64]) -> f64 {
        if self.balance.is_empty() { 0.0 } else { self.balance.drag(k, q[k], qd[k]) }
    }

    /// What the machine works out from the mechanism once, after a fault changed that.
    fn mechanism_changed(&mut self) {
        self.passive = self.mechanism.passive_joints();
        self.fit_switches();
    }

    /// The modes of links that have broken off stand still at 0 (`Mechanism::dead_modes`).
    fn still_dead_modes(&self, s: &mut [f64]) {
        let (at, m) = (self.flex_at(), self.flex);
        for i in self.mechanism.dead_modes() {
            (s[at + i], s[at + m + i]) = (0.0, 0.0);
        }
    }

    /// The push (`push`) on the driven joints, on the passive ones and on the bending modes: the parts of its generalised
    /// force. Empty without one.
    fn pushed(&self) -> [&[f64]; 3] {
        let (n, all) = (self.n(), self.n() + self.passive.len());
        if self.push.len() != all + self.flex || self.push.iter().all(|f| *f == 0.0) {
            return [&[]; 3];
        }
        [&self.push[..n], &self.push[n..all], &self.push[all..]]
    }

    /// `rest_sag` as it is at the build: worked out on first use, from the mechanism as it was before anything it reads
    /// changed (the payload, a link's mass; `keep_built`) and its inverse as built (no last solution), whose own memory
    /// it leaves as it was.
    fn rest_slack(&self) -> f64 {
        *self.rest_slack.get_or_init(|| {
            let mechanism = self.built.as_deref().unwrap_or(&self.mechanism);
            let kept = mechanism.memory();
            mechanism.set_memory(&[]);
            let slack = self.rest_sag(mechanism);
            mechanism.set_memory(&kept);
            slack
        })
    }

    /// Ahead of a change of the mechanism: keeps it for `rest_slack`, or works that out.
    fn keep_built(&mut self) {
        if self.elastic && self.built.is_none() && self.rest_slack.get().is_none() {
            self.built = self.mechanism.as_it_is().map(Box::new);
            if self.built.is_none() {
                self.rest_slack();
            }
        }
    }

    /// How far the motors' pose can be from the tool's at rest, as the delta works it out: each gearbox twisted by the
    /// torque it holds against gravity over its stiffness, plus half its backlash, through the forward kinematics; at
    /// the corners and the centre of the axes' box, with the payload as it is (attached at the start); plus a tenth,
    /// at least the default 0.1 mm. That alone in the rigid model, whose gearboxes do not twist. An arm's gears under
    /// its weight: some mrad.
    fn rest_sag(&self, mechanism: &M) -> f64 {
        let n = self.n();
        if !self.elastic {
            return 1e-4;
        }
        // Five places along each axis, every combination: the sag is largest where a joint's weight arm is (where the
        // links lie level), which a corner of the box need not be (the arm's second joint at its lower end with the
        // first one between its ends sags 3.71 mrad, the corners and centre gave 2.77).
        const LEVELS: usize = 5;
        let m = self.axes.len();
        let poses: Vec<Vec<f64>> = (0..LEVELS.pow(m as u32))
            .map(|c| {
                (self.axes.iter().enumerate())
                    .map(|(i, a)| {
                        a.min + (a.max - a.min) * (c / LEVELS.pow(i as u32) % LEVELS) as f64 / (LEVELS - 1) as f64
                    })
                    .collect()
            })
            .collect();
        let (mut q, mut tool, mut sagged) = (vec![0.0; n], vec![0.0; m], vec![0.0; m]);
        let mut most = 0f64;
        for pose in poses {
            if !mechanism.inverse(&pose, &mut q) {
                continue;
            }
            // The passive joints at rest at zero, as `load` has them.
            let all = n + self.passive.len();
            let at: Joints = q.iter().copied().chain(std::iter::repeat_n(0.0, all - n)).collect();
            let (mut mass, mut gravity) = (Square::zeros(all * all), Joints::zeros(all));
            mechanism.dynamics(&at, &Joints::zeros(all), &mut mass, &mut gravity);
            self.add_balance(&at, &mut mass, &mut gravity, all);
            // A process force that holds at rest (a press's force through a dwell) twists the gearbox too; the
            // mechanisms whose process acts only in motion put none here.
            let mut process = Joints::zeros(n);
            mechanism.process_torque(&q, &Joints::zeros(n), &mut process);
            let twisted: Vec<f64> = (0..n)
                .map(|k| {
                    // Without a load the joint stands anywhere in its gear's play: at a side of it, as after a move.
                    let load = Some(gravity[k] - process[k]).filter(|l| *l != 0.0).unwrap_or(f64::MIN_POSITIVE);
                    q[k] + self.joints[k].drive.gearbox.static_twist_at(q[k], load)
                })
                .collect();
            mechanism.forward(&q, &mut tool);
            mechanism.forward(&twisted, &mut sagged);
            most = most.max(tool.iter().zip(&sagged).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max));
        }
        f64::max(1e-4, 1.1 * most)
    }

    fn n(&self) -> usize {
        self.joints.len()
    }

    /// Where the bending modes' deflections start in the state, after the passive joints'; their rates follow them.
    fn flex_at(&self) -> usize {
        self.passive_at() + 2 * self.passive.len()
    }

    /// The bending modes' deflections and rates.
    fn flex_state<'a>(&self, s: &'a [f64]) -> (&'a [f64], &'a [f64]) {
        let (at, m) = (self.flex_at(), self.flex);
        (&s[at..at + m], &s[at + m..at + 2 * m])
    }

    /// The bending modes' rates into `out`, from the joints' accelerations `acc` (the driven ones first): m d'' + c d' +
    /// k d = load.
    /// Two-way, `acc` carries the modes' accelerations after the joints' (`flex_solve`).
    fn flex_rates(&self, s: &[f64], acc: &[f64], out: &mut [f64]) {
        if self.flex == 0 {
            return;
        }
        let joints = self.n() + self.passive.len();
        if acc.len() > joints {
            let ((_, rate), at, m) = (self.flex_state(s), self.flex_at(), self.flex);
            out[at..at + m].copy_from_slice(rate);
            out[at + m..at + 2 * m].copy_from_slice(&acc[joints..]);
            return;
        }
        let (q, qd) = self.arms(s);
        let mut load = vec![0.0; self.flex];
        self.mechanism.flex_loads(q, qd, &acc[..q.len()], &mut load);
        load.iter_mut().zip(self.pushed()[2]).for_each(|(l, p)| *l += p);
        let ((d, rate), at, m) = (self.flex_state(s), self.flex_at(), self.flex);
        for (k, mode) in self.mechanism.flex_modes().iter().enumerate() {
            out[at + k] = rate[k];
            out[at + m + k] = (load[k] - mode.stiffness * d[k] - mode.damping * rate[k]) / mode.mass;
        }
    }

    /// The two-way modes' coupling at state `s` (`Mechanism::flex_coupling`); `None` where they are one-way.
    fn flex_coupling(&self, s: &[f64]) -> Option<FlexCoupling> {
        if !self.two_way {
            return None;
        }
        let (q, qd) = self.all_joints(s);
        let (d, rate) = self.flex_state(s);
        self.mechanism.flex_coupling(&q, &qd, d, rate)
    }

    /// The joints' accelerations from their `mass` and `rhs` (all joints, M q'' = rhs); two-way (`coupling`, see
    /// `FlexCoupling`) solved together with the modes', which follow the joints'. NaN where singular.
    fn flex_solve(&self, c: &FlexCoupling, s: &[f64], mass: &[f64], rhs: &[f64]) -> PerMode {
        let (all, f) = (rhs.len(), self.flex);
        let size = all + f;
        let ((d, rate), modes) = (self.flex_state(s), self.mechanism.flex_modes());
        let (mut m, mut b) = (c.joined(mass, all), vec![0.0; size]);
        (0..all).for_each(|r| b[r] = rhs[r] + c.joint[r]);
        for i in 0..f {
            let held: f64 = c.stiffness[i * f..(i + 1) * f].iter().zip(d).map(|(k, d)| k * d).sum();
            b[all + i] = c.force[i] - held - modes[i].damping * rate[i];
        }
        b[all..].iter_mut().zip(self.pushed()[2]).for_each(|(b, p)| *b += p);
        if !solve_in_place(&mut m, &mut b) {
            b.fill(f64::NAN);
        }
        b.into_iter().collect()
    }

    /// The two-way modes with the motors held (`Machine::modes`): the joints on their gearboxes' springs where they are
    /// elastic (held where rigid; passive joints held), the modes on theirs, coupled through the mass, K x = w^2 M x.
    /// Without `damped` the frequencies alone (damping 0), as `resonance_hz` wants them in the control cycle.
    /// Damped, each with its shape in the state.
    fn coupled_modes(&self, q: &[f64], damped: bool) -> Vec<Shaped> {
        let (n, f) = (self.n(), self.flex);
        let all = n + self.passive.len();
        let rest = |len: usize| vec![0.0; len];
        let mut qa = q.to_vec();
        qa.resize(all, 0.0);
        let Some(c) = self.mechanism.flex_coupling(&qa, &rest(all), &rest(f), &rest(f)) else { return Vec::new() };
        let modes = self.mechanism.flex_modes();
        let free = if self.elastic { n } else { 0 };
        let size = free + f;
        let (load, _) = self.load(q, &rest(n));
        let (mut m, mut k, mut damping) = (rest(size * size), rest(size * size), rest(size));
        for r in 0..free {
            m[r * size..r * size + free].copy_from_slice(&load[r * n..r * n + free]);
            k[r * size + r] = self.joints[r].drive.gearbox.at(q[r]).stiffness;
        }
        for i in 0..f {
            for j in 0..free {
                m[(free + i) * size + j] = c.coupling[i * all + j];
                m[j * size + free + i] = c.coupling[i * all + j];
            }
            m[(free + i) * size + free..(free + i + 1) * size].copy_from_slice(&c.mass[i * f..(i + 1) * f]);
            k[(free + i) * size + free..(free + i + 1) * size].copy_from_slice(&c.stiffness[i * f..(i + 1) * f]);
            damping[free + i] = modes[i].damping;
        }
        let c = |r: usize, w: f64| match r {
            _ if !damped => 0.0,
            r if r < free => self.joints[r].drive.gearbox.at(q[r]).damping_at(w),
            r => damping[r],
        };
        let modes = matrix_shapes_at(&m, &k, |r, col, w| if r == col { c(r, w) } else { 0.0 }, size);
        if !damped {
            return modes;
        }
        let bend = self.flex_at();
        self.in_state(modes, |i| Some(if i < free { i } else { bend + i - free }))
    }

    /// The shapes over a problem's coordinates as directions in the state, coordinate i at the state `at(i)`; NaN for the
    /// passive joints and bends no coordinate stands for (`Machine::mode_shapes`).
    fn in_state(&self, modes: Vec<Shaped>, at: impl Fn(usize) -> Option<usize>) -> Vec<Shaped> {
        let mut still = vec![0.0; self.state_len()];
        still[self.passive_at()..][..self.passive.len()].fill(f64::NAN);
        still[self.flex_at()..][..self.flex].fill(f64::NAN);
        let placed = |x: Vec<f64>| {
            let mut shape = still.clone();
            x.iter().enumerate().for_each(|(i, x)| {
                if let Some(at) = at(i) {
                    shape[at] = *x;
                }
            });
            shape
        };
        modes.into_iter().map(|(mode, x)| (mode, placed(x))).collect()
    }

    /// An arm's joints on their gearboxes' springs with the motors held, at joints q (`Machine::modes`): K x = w^2 M x
    /// with M the load's mass matrix there (passive joints held, the rotors left out: a velocity loop far stiffer than
    /// the mode holds them) and K, C the gearboxes' stiffnesses and dampings. Empty for one joint (`two_mass_frequency`
    /// tells its mode) and in the rigid model. With the links' bending two-way these are among `coupled_modes`. Without
    /// `damped` the frequencies alone (damping 0), else each with its shape in the state.
    fn held_modes(&self, q: &[f64], damped: bool) -> Vec<Shaped> {
        let n = self.n();
        if n < 2 || !self.elastic {
            return Vec::new();
        }
        let gear = |k: usize| &self.joints[k].drive.gearbox;
        let free = self.mechanism.passive_in_modes();
        // The passive joints taken free (a rocking forearm) are coordinates of their own on their springs and dampers.
        let (load, size) = match self.load_with_free(q) {
            Some(whole) => {
                let (all, size) = (n + self.passive.len(), n + free);
                ((0..size * size).map(|rc| whole[rc / size * all + rc % size]).collect::<Vec<_>>(), size)
            }
            None => (self.load(q, &vec![0.0; n]).0.to_vec(), n),
        };
        let extra = self.mechanism.passive_extra_damping();
        let k: Vec<f64> =
            (0..size).map(|j| if j < n { gear(j).at(q[j]).stiffness } else { self.passive[j - n].0 }).collect();
        let c = |j: usize, w: f64| match j {
            _ if !damped => 0.0,
            j if j < n => gear(j).at(q[j]).damping_at(w),
            j => self.passive[j - n].1 + extra.get(j - n).copied().unwrap_or(0.0),
        };
        let modes = generalized_shapes(&load, &k, c, size);
        if !damped {
            return modes;
        }
        let passive = self.passive_at();
        self.in_state(modes, |i| Some(if i < n { i } else { passive + i - n }))
    }

    /// The bending modes' deflections at rest at the driven joints q (the passive ones at zero): two-way K d = Q_g with
    /// K there, one-way each on its own spring.
    fn bent_at_rest(&self, q: &[f64]) -> Vec<f64> {
        let rest = |len: usize| vec![0.0; len];
        let mut load = rest(self.flex);
        if self.two_way {
            let qa: Vec<f64> = q.iter().copied().chain(rest(self.passive.len())).collect();
            let still = self.mechanism.flex_coupling(&qa, &rest(qa.len()), &load, &load);
            return still.and_then(|c| solve(&c.stiffness, &c.force)).unwrap_or(load);
        }
        self.mechanism.flex_loads(q, &rest(q.len()), &rest(q.len()), &mut load);
        load.iter().zip(self.mechanism.flex_modes()).map(|(l, m)| l / m.stiffness).collect()
    }

    /// The tool's move by the bending modes at joints q, deflections d: `Mechanism::flex_shift`.
    fn flex_shift(&self, q: &[f64], d: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; self.axes.len()];
        if self.flex > 0 {
            self.mechanism.flex_shift(q, d, &mut out);
        }
        out
    }

    /// The tool's move by the passive joints at `passive` (`Mechanism::passive_shift`), at the driven joints q.
    fn passive_shift(&self, q: &[f64], passive: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; self.axes.len()];
        self.mechanism.passive_shift(q, passive, &mut out);
        out
    }

    /// Where the gears' Maxwell arms' states start (`Gearbox::arm`), after the bending modes' rates: one each for the
    /// elastic joints whose gear has an arm (a screw or rack with a damped gear before it).
    fn arm_at(&self) -> usize {
        self.flex_at() + 2 * self.flex
    }

    /// Joint k's arm's place in the state, if its gear has one.
    fn arm_slot(&self, k: usize) -> Option<usize> {
        let has = |i: usize| self.elastic && self.joints[i].drive.gearbox.relax_stiffness > 0.0;
        has(k).then(|| self.arm_at() + (0..k).filter(|&i| has(i)).count())
    }

    /// Joint k's arm's state, 0 where its gear has none (`Gearbox::torque_with` then leaves it out).
    fn arm(&self, s: &[f64], k: usize) -> f64 {
        self.arm_slot(k).map_or(0.0, |i| s[i])
    }

    /// Joint positions and speeds of a state.
    fn arms<'a>(&self, s: &'a [f64]) -> (&'a [f64], &'a [f64]) {
        let n = self.n();
        (&s[..n], &s[n..2 * n])
    }

    /// Rotor angles and speeds.
    fn rotors(&self, s: &[f64]) -> (Joints, Joints) {
        let (mut angle, mut speed) = (Joints::zeros(self.n()), Joints::zeros(self.n()));
        self.motor_state(s, &mut angle, &mut speed);
        (angle, speed)
    }

    fn brakes<'a>(&self, s: &'a [f64]) -> &'a [f64] {
        let n = self.n();
        let at = if self.elastic { 4 * n } else { 2 * n };
        &s[at..at + n]
    }

    /// The process's torques at the joints (`Mechanism::process_torque`).
    fn process(&self, q: &[f64], qd: &[f64]) -> Joints {
        let mut out = Joints::zeros(self.n());
        self.mechanism.process_torque(q, qd, &mut out);
        out
    }

    /// The driven joints' part of the load with the passive joints held at rest at zero: what the rigid feedforward
    /// and the poses at rest see (the payload as if fixed to the flange).
    fn load(&self, q: &[f64], qd: &[f64]) -> (Square, Joints) {
        let (n, p) = (self.n(), self.passive.len());
        if p == 0 {
            return self.load_all(q, qd);
        }
        let rest = |x: &[f64]| -> Joints { x.iter().copied().chain(std::iter::repeat_n(0.0, p)).collect() };
        let (mass, bias) = self.load_all(&rest(q), &rest(qd));
        let all = n + p;
        ((0..n * n).map(|rc| mass[rc / n * all + rc % n]).collect(), bias[..n].iter().copied().collect())
    }

    /// The friction at the motors with the tool moving: per joint, at its speed q' (`joint_motion`), the motor shaft's
    /// (with the gearbox's drag) at i q' and what `gear` gives for the joint's own friction (guides, bearings, a screw
    /// nut's preload) and its gearbox's loss from the joint's number, drive, the load M q'' + h the gearbox passes on
    /// (`rigid_motor_torque` less the rotor's own part) and speed. The brake is released and the stops are not touched in
    /// a move.
    fn friction_torques(
        &self,
        pos: &[f64],
        vel: &[f64],
        acc: &[f64],
        out: &mut [f64],
        mut gear: impl FnMut(usize, &RotaryJoint, f64, f64) -> f64,
    ) {
        let (q, qd, qdd) = self.joint_motion(pos, vel, acc);
        let n = self.n();
        let (mass, bias) = self.load(&q, &qd);
        for (k, joint) in self.joints.iter().enumerate() {
            let (j, v) = (&joint.drive, qd[k]);
            let load = (0..n).map(|c| mass[k * n + c] * qdd[c]).sum::<f64>() + bias[k];
            out[k] = j.shaft.torque(j.ratio() * v) + gear(k, j, load, v) + self.balance_drag(k, &q, &qd) / j.ratio();
        }
    }

    /// The load of all joints, passive ones included.
    fn load_all(&self, q: &[f64], qd: &[f64]) -> (Square, Joints) {
        let all = q.len();
        let (mut mass, mut bias) = (Square::zeros(all * all), Joints::zeros(all));
        self.mechanism.dynamics(q, qd, &mut mass, &mut bias);
        self.add_balance(q, &mut mass, &mut bias, all);
        (mass, bias)
    }

    /// The mass matrix of all joints at driven joints q with the passive ones at rest (`Mechanism::passive_rest`), where
    /// the mechanism has passive joints its trains and held modes take free (`passive_in_modes`); else `None`.
    fn load_with_free(&self, q: &[f64]) -> Option<Vec<f64>> {
        if self.mechanism.passive_in_modes() == 0 {
            return None;
        }
        let qa: Vec<f64> = q.iter().copied().chain(self.mechanism.passive_rest(q)).collect();
        Some(self.load_all(&qa, &vec![0.0; qa.len()]).0.to_vec())
    }

    /// Where the passive joints' angles start in the state; their speeds follow them.
    fn passive_at(&self) -> usize {
        self.n() * if self.elastic { 5 } else { 3 }
    }

    /// Calls `with` with how the joints are and move, and the obstacle's push.
    fn moving<R>(&self, s: &[f64], torque: &[f64], with: impl FnOnce(Moving) -> R) -> R {
        let ((q, qd), (acc, force)) = (self.all_joints(s), self.motion(s, torque));
        let along = |key: &str| {
            let place = self.axes.iter().position(|a| a.key == key).filter(|&i| self.axes[i].unit == "m");
            place.and_then(|i| self.push.get(i)).copied().unwrap_or(0.0)
        };
        let push = ["axis-x", "axis-y", "axis-z"].map(along);
        with(Moving { q: &q, qd: &qd, qdd: &acc, force: &force, push })
    }

    /// All joints' positions and speeds, passive ones after the driven ones.
    fn all_joints(&self, s: &[f64]) -> (Joints, Joints) {
        let (p, at) = (self.passive.len(), self.passive_at());
        let (q, qd) = self.arms(s);
        (q.iter().chain(&s[at..at + p]).copied().collect(), qd.iter().chain(&s[at + p..at + 2 * p]).copied().collect())
    }

    /// The passive joints' spring and damper torques.
    fn passive_torque(&self, qp: &[f64], qdp: &[f64]) -> Joints {
        self.passive.iter().zip(qp.iter().zip(qdp)).map(|((k, c), (q, qd))| -k * q - c * qd).collect()
    }

    /// Rigid model: the joints' accelerations (passive ones after the driven ones), and per driven joint the torque
    /// into its gearbox (after the rotor's own acceleration) and out of it, at the joint.
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> (PerMode, Joints, Joints) {
        let (n, p) = (self.n(), self.passive.len());
        let all = n + p;
        let (q, qd) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (qa, qda) = self.all_joints(s);
        let (mass, bias) = self.load_all(&qa, &qda);
        let springs = self.passive_torque(&qa[n..], &qda[n..]);
        let drive: Joints = (0..n)
            .map(|k| {
                self.joints[k].drive.rigid_drive(torque[k], rotor[k], rotor_speed[k], brakes[k], self.brake_engaged).0
            })
            .collect();
        let mut process = self.process(q, qd);
        let [push, on_passive, _] = self.pushed();
        process.iter_mut().zip(push).for_each(|(p, f)| *p += f);
        process.iter_mut().zip(&self.axis_push).for_each(|(p, f)| *p += f);
        let rest: Joints = (0..n)
            .map(|k| {
                self.joints[k].drive.output_torque(q[k], qd[k]) - bias[k] + process[k] - self.balance_drag(k, q, qd)
            })
            .chain((0..p).map(|i| springs[i] - bias[n + i] + on_passive.get(i).unwrap_or(&0.0)))
            .collect();
        let coupling = self.flex_coupling(s);
        let solve_with = |loss: &[f64]| -> PerMode {
            let mut m = mass;
            for k in 0..n {
                m[k * all + k] += loss[k] * self.joints[k].drive.reflected_inertia();
            }
            let mut x: Joints = (0..all).map(|k| if k < n { loss[k] * drive[k] } else { 0.0 } + rest[k]).collect();
            // Without two-way bending the plain solve, in place; with it the links' modes beside the joints.
            match coupling.as_ref() {
                None => {
                    if !solve_in_place(&mut m, &mut x) {
                        x.fill(f64::NAN);
                    }
                    x.into_iter().collect()
                }
                Some(c) => self.flex_solve(c, s, &m, &x),
            }
        };
        // The loss factors of the torques going in, at their fixed point (`mech::settled_loss`).
        let loss = crate::mech::settled_loss(Joints::filled(n, 1.0), |loss| {
            let acc = solve_with(loss);
            (0..n)
                .map(|k| {
                    self.joints[k]
                        .drive
                        .gearbox
                        .loss_factor(drive[k] - self.joints[k].drive.reflected_inertia() * acc[k], qd[k])
                })
                .collect()
        });
        let acc = solve_with(&loss);
        let into: Joints = (0..n).map(|k| drive[k] - self.joints[k].drive.reflected_inertia() * acc[k]).collect();
        let out = (0..n).map(|k| loss[k] * into[k]).collect();
        (acc, into, out)
    }

    /// Joint accelerations (passive ones after the driven ones) and the force (torque) each transmission passes to its
    /// joint, in either model.
    fn motion(&self, s: &[f64], torque: &[f64]) -> (PerMode, Joints) {
        let n = self.n();
        if self.elastic {
            let mut d = vec![0.0; self.state_len()];
            self.derivatives(s, torque, &mut d);
            let at = self.passive_at() + self.passive.len();
            (d[n..2 * n].iter().chain(&d[at..at + self.passive.len()]).copied().collect(), self.passed(s))
        } else {
            let (acc, _, out) = self.rigid_solve(s, torque);
            (acc, out)
        }
    }

    /// The force (torque) each transmission passes to its joint in the elastic model: the state alone gives it.
    fn passed(&self, s: &[f64]) -> Joints {
        let n = self.n();
        let gear = |k: usize| &self.joints[k].drive.gearbox;
        (0..n).map(|k| gear(k).torque_with(s[2 * n + k], s[3 * n + k], s[k], s[n + k], self.arm(s, k)).output).collect()
    }

    /// The joints' jerk (passive ones after the driven ones) at the motor torque held: the rate of `motion`'s
    /// accelerations along the state's rate, a central difference over 1 us. Exact with elastic joints, whose
    /// accelerations follow from the state alone; with rigid ones it leaves out the drive's torque rate, which the
    /// machine does not know.
    fn joint_jerk(&self, s: &[f64], torque: &[f64]) -> Vec<f64> {
        let (mut rate, h) = (vec![0.0; s.len()], 1e-6);
        self.derivatives(s, torque, &mut rate);
        let at = |sign: f64| {
            let moved: Vec<f64> = s.iter().zip(&rate).map(|(x, r)| x + sign * h * r).collect();
            self.motion(&moved, torque).0
        };
        at(1.0).iter().zip(at(-1.0)).map(|(up, down)| (up - down) / (2.0 * h)).collect()
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let (q, _) = self.all_joints(s);
        self.energy_parts_with(s, &self.load_all(&q, &vec![0.0; q.len()]).0)
    }

    /// `energy_parts` with the load's mass matrix at rest (all joints, `load_all` at no speed) known.
    fn energy_parts_with(&self, s: &[f64], mass: &[f64]) -> [f64; 3] {
        let n = self.n();
        let (q, qd) = self.all_joints(s);
        let all = q.len();
        let mut kinetic =
            0.5 * (0..all).map(|i| (0..all).map(|j| qd[i] * mass[i * all + j] * qd[j]).sum::<f64>()).sum::<f64>();
        let mut potential = self.mechanism.potential(&q) + (0..n).map(|k| self.balance.potential(k, q[k])).sum::<f64>();
        let mut elastic: f64 = (0..n).map(|k| self.joints[k].drive.stop_energy(q[k])).sum::<f64>()
            + self.passive.iter().zip(&q[n..]).map(|((k, _), q)| 0.5 * k * q * q).sum::<f64>();
        // Two-way modes (`FlexCoupling`): d'^T p + 1/2 d'^T M_d d', -d^T Q_g and their springs.
        if let Some(c) = self.flex_coupling(s) {
            let ((d, rate), f) = (self.flex_state(s), self.flex);
            for i in 0..f {
                let own: f64 = (0..f).map(|k| c.mass[i * f + k] * rate[k]).sum();
                kinetic += rate[i] * (c.momentum[i] + 0.5 * own);
                elastic += 0.5 * d[i] * (0..f).map(|k| c.stiffness[i * f + k] * d[k]).sum::<f64>();
            }
            potential += c.potential;
        }
        for k in 0..n {
            let j = &self.joints[k].drive;
            if self.elastic {
                kinetic += 0.5 * j.rotor_inertia * s[3 * n + k] * s[3 * n + k];
                elastic += j.gearbox.energy_with(s[2 * n + k], s[k], self.arm(s, k));
            } else {
                kinetic += 0.5 * j.reflected_inertia() * qd[k] * qd[k];
            }
        }
        [kinetic, potential, elastic]
    }

    fn losses(&self, s: &[f64], torque: &[f64]) -> Losses {
        let n = self.n();
        let (q, qd) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let row = usize::from(self.passive_row.is_some());
        let (mut powers, mut gear_at_rotor) = (Short::zeros(3 * n + 2 + row), Joints::zeros(n));
        if row > 0 {
            // The passive joints' dampers.
            let (_, qd) = self.all_joints(s);
            powers[3 * n + 2] = self.passive.iter().zip(&qd[n..]).map(|((_, c), w)| c * w * w).sum();
        }
        let rigid = (!self.elastic).then(|| self.rigid_solve(s, torque));
        for k in 0..n {
            let j = &self.joints[k].drive;
            let [friction, stop, shaft, drag] = j.losses(q[k], qd[k], rotor_speed[k], brakes[k], self.brake_engaged);
            let gear = match &rigid {
                Some((_, into, out)) => {
                    gear_at_rotor[k] = (into[k] - out[k]) / j.ratio();
                    (into[k] - out[k]) * qd[k]
                }
                None => {
                    let u = self.arm(s, k);
                    let g = j.gearbox.torque_with(s[2 * n + k], s[3 * n + k], s[k], s[n + k], u);
                    gear_at_rotor[k] = g.rotor - g.output / j.ratio();
                    j.gearbox.loss_power_with(s[2 * n + k], s[3 * n + k], s[k], s[n + k], u)
                }
            };
            powers[3 * k..3 * k + 3].copy_from_slice(&[friction, shaft, gear + drag]);
            powers[3 * n] += stop;
            powers[3 * n + 1] += (torque[k] - j.ripple.apply(torque[k], rotor[k])) * rotor_speed[k];
        }
        if self.mechanism.has_process() {
            let (qa, qda) = self.all_joints(s);
            let power = self.mechanism.process_power(&qa, &qda);
            powers.push(-power.unwrap_or_else(|| self.process(q, qd).iter().zip(qd).map(|(t, v)| t * v).sum::<f64>()));
        }
        if self.two_way {
            let rate = self.flex_state(s).1;
            powers.push(self.mechanism.flex_modes().iter().zip(rate).map(|(m, v)| m.damping * v * v).sum());
        }
        if self.mechanism.loss_row().is_some() {
            let (q, qd) = self.all_joints(s);
            powers.push(self.mechanism.loss_power(&q, &qd));
        }
        if self.balance.has_friction() {
            powers.push((0..n).map(|k| self.balance_drag(k, q, qd) * qd[k]).sum());
        }
        Losses { powers, gear_at_rotor }
    }

    /// The signals of `base_signals` from the motion's accelerations and transmission forces (`motion`).
    fn own_signals(&self, s: &[f64], torque: &[f64], acc: &[f64], force: &[f64], out: &mut Vec<f64>) {
        self.joint_signals(s, force, out);
        let (q, qd) = self.arms(s);
        let at = self.passive_at();
        out.extend(&s[at..at + self.passive.len()]);
        let jerk = if self.mechanism.reads_jerk() { self.joint_jerk(s, torque) } else { vec![0.0; acc.len()] };
        let (all, rates) = self.all_joints(s);
        self.mechanism.signals_with_jerk(&all, &rates, acc, &jerk, force, out);
        out.extend_from_slice(self.flex_state(s).0);
        if !self.balance.is_empty() {
            self.balance.signals(q, qd, acc, out);
        }
    }

    /// The first of them: each joint's angle, its transmission's force and its gearbox's output torque.
    fn joint_signals(&self, s: &[f64], force: &[f64], out: &mut Vec<f64>) {
        let (q, qd) = self.arms(s);
        for k in 0..self.n() {
            out.extend([q[k], force[k]]);
            match self.joints[k].gear_lever {
                // Ahead of the converter: more than the joint's force times the lever while it drives, less while the
                // load drives it back.
                Some(lever) => {
                    let e = self.joints[k].drive.extra_efficiency;
                    out.push(force[k] * lever * if force[k] * qd[k] >= 0.0 { 1.0 / e } else { e });
                }
                None if self.joints[k].unit != "m" => out.push(force[k]),
                None => {}
            }
        }
    }

    /// The torque breakdown, loss powers, energies and friction signals of the effect views, from the motion's
    /// accelerations (`motion`).
    fn view_signals(&self, s: &[f64], torque: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let n = self.n();
        let (q, qd) = self.arms(s);
        let (_, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (qa, qda) = self.all_joints(s);
        let all = qa.len();
        let (mass, bias) = self.load_all(&qa, &qda);
        let (at_rest, gravity) = self.load_all(&qa, &Joints::zeros(all));
        let losses = self.losses(s, torque);
        for k in 0..n {
            let j = &self.joints[k].drive;
            let i = j.ratio();
            let moving: f64 = (0..all).map(|c| mass[k * all + c] * acc[c]).sum();
            let held = j.brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).0;
            let parts = [
                (moving + bias[k] - gravity[k] + j.reflected_inertia() * acc[k]) / i,
                gravity[k] / i,
                j.shaft.torque(rotor_speed[k])
                    + held
                    + losses.gear_at_rotor[k]
                    + (j.friction.torque_at(q[k], qd[k]) + self.balance_drag(k, q, qd)) / i,
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(&losses.powers);
        out.extend(self.energy_parts_with(s, &at_rest));
        for k in 0..n {
            out.extend(self.joints[k].drive.friction_signals(qd[k]));
        }
    }

    /// The joint's unit and the unit of what drives it: rad and N m, or m and N.
    fn units(&self, k: usize) -> (&'static str, &'static str) {
        if self.joints[k].unit == "m" { ("m/s", "N") } else { ("rad/s", "N m") }
    }

    fn effect_infos(&self, out: &mut Vec<SignalInfo>) {
        for (k, motor) in self.motors.iter().enumerate() {
            let unit = if self.motor_linear(k) { "N" } else { "N m" };
            out.extend(TORQUE_PARTS.map(|part| {
                SignalInfo::new(
                    format!("motor.{}.torque_{part}", motor.id),
                    motor.key,
                    &format!("quantity-torque-{part}"),
                    unit,
                )
            }));
        }
        for (k, motor) in self.motors.iter().enumerate() {
            let gear = if self.joints[k].drive.coupled {
                "quantity-coupling-loss-power"
            } else {
                "quantity-gearbox-loss-power"
            };
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}joint_{}", motor.id),
                self.joints[k].key,
                "quantity-friction-power",
                "W",
            ));
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}shaft_{}", motor.id),
                motor.key,
                "quantity-shaft-friction-power",
                "W",
            ));
            out.push(SignalInfo::new(format!("{LOSS_PREFIX}gearbox_{}", motor.id), motor.key, gear, "W"));
        }
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}hard_stops"), "group-joint", "quantity-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}other"), "loss-other", "quantity-power-given-off", "W"));
        // In the order of `losses`: the passive joints' dampers, then the process.
        if let Some((id, owner)) = self.passive_row {
            out.push(SignalInfo::new(format!("{LOSS_PREFIX}{id}"), owner, "quantity-damping-power", "W"));
        }
        if self.mechanism.has_process() {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}process"),
                "group-process",
                "quantity-power-given-off",
                "W",
            ));
        }
        if self.two_way {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}link_bending"),
                "group-link_bending",
                "quantity-damping-power",
                "W",
            ));
        }
        if let Some([id, owner, quantity]) = self.mechanism.loss_row() {
            out.push(SignalInfo::new(format!("{LOSS_PREFIX}{id}"), owner, quantity, "W"));
        }
        if self.balance.has_friction() {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}balancer"),
                "group-balancer",
                "quantity-friction-power",
                "W",
            ));
        }
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        for (k, contact) in self.friction_contacts().iter().enumerate() {
            let (speed, force) = self.units(k);
            for part in FRICTION_SIGNALS {
                let unit = match part {
                    "speed" => speed,
                    "load_scale" => "",
                    _ => force,
                };
                out.push(SignalInfo::new(
                    format!("{}.friction_{part}", contact.id),
                    contact.owner_key,
                    &format!("quantity-friction-{}", part.replace('_', "-")),
                    unit,
                ));
            }
        }
    }

    /// The lowest mode of a one-joint machine with an elastic transmission: the load (M) and the rotor seen at the joint
    /// (J i^2) on the transmission's spring k, f = sqrt(k (1/M + 1/(J i^2))) / (2 pi). `None` for more joints.
    pub fn two_mass_frequency(&self, q: &[f64]) -> Option<f64> {
        if self.n() != 1 {
            return None;
        }
        let (mass, _) = self.load(q, &[0.0]);
        let j = &self.joints[0].drive;
        Some(
            (j.gearbox.at(q[0]).stiffness * (1.0 / mass[0] + 1.0 / j.reflected_inertia())).sqrt()
                / (2.0 * std::f64::consts::PI),
        )
    }

    /// One joint's modes at q: the gearbox's twist x = q - r between the rotor (r, J i^2 at the joint) and the joint,
    /// and each passive joint on its own spring, coupled through the mass, with the joint's rigid motion (no spring)
    /// taken out: M over (x, q, p) has q's row, and q'' = -(M_qx x'' + M_qp p'') / M_qq leaves the Schur complement
    /// M_ss - M_sq M_qs / M_qq over s = (x, p); K, C the gearbox's and the passive joints' (`generalized_modes`).
    /// Without passive joints this is `two_mass_frequency`, damping c / (2 sqrt(k mu)), mu = M J i^2 / (M + J i^2).
    /// A passive joint with no spring of its own (a contact the mechanism's forces hold) is held, as `load` holds it.
    /// Without `damped` the frequencies alone (damping 0). Each with its shape in the state: the joint's q = -M_qs s / M_qq
    /// of a rigid motion taken out, the rotor's angle i (q - x).
    fn single_joint_modes(&self, q: &[f64], damped: bool) -> Vec<Shaped> {
        let qa: Vec<f64> = q.iter().copied().chain(self.mechanism.passive_rest(q)).collect();
        let all = qa.len();
        let (mass, _) = self.load_all(&qa, &vec![0.0; all]);
        let drive = &self.joints[0].drive;
        let jr = drive.reflected_inertia();
        // The gear's spring at the joint's travel (a screw's stiffness follows its nut, `Gearbox::at`).
        let gear = drive.gearbox.at(q[0]);
        let sprung: Vec<usize> = (0..self.passive.len()).filter(|&p| self.passive[p].0 > 0.0).map(|p| p + 1).collect();
        if sprung.is_empty() {
            // The closed form, so that the frequency is the one `resonance_hz` always gave, to the bit; zeta = c w / 2k.
            let damping = |hz: f64| {
                let w = std::f64::consts::TAU * hz;
                gear.damping_at(w) * w / (2.0 * gear.stiffness)
            };
            return self
                .two_mass_frequency(q)
                .map(|hz| {
                    // x = 1: q = J i^2 / (M + J i^2).
                    let (joint, mut shape) = (jr / (jr + mass[0]), vec![0.0; self.state_len()]);
                    (shape[0], shape[2]) = (joint, drive.ratio() * (joint - 1.0));
                    shape[self.passive_at()..][..self.passive.len()].fill(f64::NAN);
                    shape[self.flex_at()..][..self.flex].fill(f64::NAN);
                    (sim_core::Mode { hz, damping: damping(hz) }, shape)
                })
                .into_iter()
                .collect();
        }
        let size = 1 + sprung.len();
        // The coordinates' rows of M over (x, q, p): x couples to q by -J i^2, a passive joint by M's own entries.
        let to_q: Vec<f64> = std::iter::once(-jr).chain(sprung.iter().map(|&p| mass[p * all])).collect();
        let m_qq = jr + mass[0];
        let mut m = vec![0.0; size * size];
        m[0] = jr;
        for (a, &pa) in sprung.iter().enumerate() {
            for (b, &pb) in sprung.iter().enumerate() {
                m[(a + 1) * size + b + 1] = mass[pa * all + pb];
            }
        }
        (0..size * size).for_each(|rc| m[rc] -= to_q[rc / size] * to_q[rc % size] / m_qq);
        let extra = self.mechanism.passive_extra_damping();
        let (k, c): (Vec<f64>, Vec<f64>) =
            std::iter::once((gear.stiffness, gear.damping))
                .chain(sprung.iter().map(|&p| {
                    (self.passive[p - 1].0, self.passive[p - 1].1 + extra.get(p - 1).copied().unwrap_or(0.0))
                }))
                .unzip();
        let c = |r: usize, w: f64| match r {
            _ if !damped => 0.0,
            0 => gear.damping_at(w),
            r => c[r],
        };
        let modes = generalized_shapes(&m, &k, c, size);
        let joints: Vec<f64> =
            modes.iter().map(|(_, s)| -to_q.iter().zip(s).map(|(m, s)| m * s).sum::<f64>() / m_qq).collect();
        let twists: Vec<f64> = modes.iter().map(|(_, s)| s[0]).collect();
        let passive = self.passive_at();
        let mut out = self.in_state(modes, |i| i.checked_sub(1).map(|i| passive + sprung[i] - 1));
        for ((_, shape), (joint, twist)) in out.iter_mut().zip(joints.into_iter().zip(twists)) {
            shape[0] = joint;
            if self.elastic {
                shape[2] = drive.ratio() * (joint - twist);
            }
        }
        out
    }
}

impl<M: Mechanism> JointMachine<M> {
    /// `Mechanism::on_base` over the machine's `speeds`, each one's place in them and share to `put`.
    fn on_base(&self, s: &[f64], speeds: &[usize], nu: Option<&[f64; 6]>, mut put: impl FnMut(usize, OnBase)) -> bool {
        // (A counterweight's momentum comes on top: the base asks `frame_momentum`.)
        if !self.balance.is_empty() {
            return false;
        }
        let (n, (q, qd)) = (self.n(), self.all_joints(s));
        let (all, passive) = (q.len(), self.passive_at() + self.passive.len());
        let spin: Joints = self.rotors(s).1.iter().zip(&self.joints).map(|(w, j)| j.drive.spin() * w).collect();
        crate::rigid::room::<OnBase, 24, _>(all + n, |out| {
            let (joints, rotors) = out.split_at_mut(all);
            if !self.mechanism.on_base(&q, &qd, &spin, nu, joints, rotors) {
                return false;
            }
            for (at, &state) in speeds.iter().enumerate() {
                let joint = (0..all).find(|&i| state == if i < n { n + i } else { passive + i - n });
                joint.into_iter().for_each(|i| put(at, joints[i]));
                let rotor = (0..n).find(|&k| state == if self.elastic { 3 * n + k } else { n + k });
                rotor.into_iter().for_each(|k| {
                    let drive = &self.joints[k].drive;
                    put(at, rotors[k].times(drive.spin() * if self.elastic { 1.0 } else { drive.ratio() }));
                });
            }
            true
        })
    }
}

impl<M: Mechanism> Machine for JointMachine<M> {
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        if !self.balance.is_empty() {
            return Err("error-export-coupled");
        }
        let mut model = self.mechanism.rigid_model()?;
        let mut at = Vec::new();
        for (k, body) in model.bodies.iter_mut().enumerate() {
            let sim_core::model::Joint::Axis(joint) = &mut body.joint else { continue };
            let own = at.len();
            let drive = &self.joints[own].drive;
            joint.machine_axis = self.axes_are_joints.then_some(own);
            joint.name = if self.axes_are_joints { self.axes[own].id.into() } else { format!("j{}", own + 1) };
            joint.range = Some(drive.range);
            (joint.viscous, joint.coulomb) = (drive.friction.viscous, drive.friction.coulomb);
            at.push(k);
        }
        let motor = |(k, j): (usize, &JointSpec)| sim_core::model::Motor {
            per: vec![(at[k], j.drive.ratio())],
            inertia: j.drive.rotor_inertia,
            viscous: j.drive.shaft.viscous,
            coulomb: j.drive.shaft.coulomb,
        };
        model.motors = self.joints.iter().enumerate().map(motor).collect();
        Ok(model)
    }
    fn speed_momenta(
        &self,
        s: &[f64],
        speeds: &[usize],
        nu: Option<&[f64; 6]>,
        out: &mut [[f64; 6]],
        turning: &mut [f64],
    ) -> bool {
        out.fill([0.0; 6]);
        turning.fill(0.0);
        self.on_base(s, speeds, nu, |at, share| {
            (0..6).for_each(|k| out[at][k] += share.momentum[k]);
            turning[at] += share.force;
        })
    }
    /// The mechanism's (`Mechanism::frame_momentum`, passive joints included), each rotor's spin from the state.
    fn frame_momentum(&self, s: &[f64]) -> Option<FrameMomentum> {
        let (q, qd) = self.all_joints(s);
        let spin: Vec<f64> = self.rotors(s).1.iter().zip(&self.joints).map(|(w, j)| j.drive.spin() * w).collect();
        self.mechanism.frame_momentum(&q, &qd, &spin).and_then(|f| self.balance.with_weights(f, &q, &qd))
    }
    /// The load's mass matrix (`Mechanism::dynamics`), with two-way modes theirs beside it, and the rotors.
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        let (n, (q, qd)) = (self.n(), self.all_joints(s));
        let (all, passive) = (q.len(), self.passive_at() + self.passive.len());
        let mass = self.load_all(&q, &Joints::zeros(all)).0;
        let mut whole = crate::base::SpeedMass::new(speeds, out);
        let joint = |i: usize| if i < n { n + i } else { passive + i - n };
        match self.two_way.then(|| self.mechanism.flex_coupling(&q, &qd, self.flex_state(s).0, self.flex_state(s).1)) {
            Some(Some(c)) => {
                let (size, joined, bent) = (all + self.flex, c.joined(&mass, all), self.flex_at() + self.flex);
                let at: Vec<usize> = (0..size).map(|i| if i < all { joint(i) } else { bent + i - all }).collect();
                whole.add(&at, |r, c| joined[r * size + c]);
            }
            _ => {
                let at: Short<usize, 64> = (0..all).map(joint).collect();
                whole.add(&at, |r, c| mass[r * all + c]);
            }
        }
        for (k, j) in self.joints.iter().enumerate() {
            if self.elastic {
                whole.add_own(3 * n + k, j.drive.rotor_inertia);
            } else {
                whole.add_own(n + k, j.drive.reflected_inertia());
            }
        }
        true
    }
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }
    fn motor_linear(&self, motor: usize) -> bool {
        self.mechanism.linear_motor(motor)
    }

    fn rating_checks(&self) -> Vec<RatingCheck> {
        self.mechanism.rating_checks().into_iter().chain(self.balance.checks()).collect()
    }
    fn set_balance(&mut self, items: Vec<Balancer>) -> Result<(), String> {
        let joints: Vec<(&str, &str)> = self.joints.iter().map(|j| (j.id, j.unit)).collect();
        self.balance = Balance::placed(items, &joints)?;
        Ok(())
    }
    fn cam(&self) -> Option<sim_core::CamMaster> {
        self.mechanism.cam()
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        self.mechanism.cam_at(master, out);
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        self.mechanism.cam_curve()
    }

    /// NaN where the pose cannot be reached: the controller never asks for one (see `unreachable`).
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        let mut q = vec![0.0; self.n()];
        let ok = self.mechanism.inverse(tool, &mut q);
        for k in 0..self.n() {
            motors[k] = if ok { self.joints[k].drive.ratio() * q[k] } else { f64::NAN };
        }
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let q: Vec<f64> = (0..self.n()).map(|k| motors[k] / self.joints[k].drive.ratio()).collect();
        self.mechanism.forward(&q, tool);
    }

    fn state_len(&self) -> usize {
        self.arm_at() + (0..self.n()).filter(|&k| self.arm_slot(k).is_some()).count()
    }

    /// With bending links, the tool (not the joints' pose) at `tool`: the links bent by their load at rest.
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let n = self.n();
        let (mut q, mut bent, mut pose) = (vec![0.0; n], vec![0.0; self.flex], tool.to_vec());
        let rocks = self.mechanism.passive_in_modes() > 0;
        for _ in 0..if self.flex > 0 || rocks { 3 } else { 1 } {
            if !self.mechanism.inverse(&pose, &mut q) {
                q.fill(f64::NAN);
            }
            let mut shift = vec![0.0; self.axes.len()];
            if self.flex > 0 {
                bent = self.bent_at_rest(&q);
                shift = self.flex_shift(&q, &bent);
            }
            // The rocking forearm rests sagged on its rod: the flange stands where the pose says.
            if rocks {
                let sagged = self.passive_shift(&q, &self.mechanism.passive_rest(&q));
                shift.iter_mut().zip(&sagged).for_each(|(s, d)| *s += d);
            }
            if self.two_way {
                let mut statics = vec![0.0; self.axes.len()];
                self.mechanism.static_shift(&q, &mut statics);
                shift.iter_mut().zip(&statics).for_each(|(s, d)| *s += d);
            }
            if self.flex > 0 || rocks {
                pose = tool.iter().zip(&shift).map(|(t, s)| t - s).collect();
            }
        }
        // The passive joints where they rest (a contact pressed in by its load), the driven ones' weights with them.
        let rest = self.mechanism.passive_rest(&q);
        let gravity = if rest.iter().all(|x| *x == 0.0) {
            self.load(&q, &vec![0.0; n]).1
        } else {
            let all: Vec<f64> = q.iter().chain(&rest).copied().collect();
            self.load_all(&all, &vec![0.0; all.len()]).1[..n].iter().copied().collect()
        };
        // Two-way, the bent links shift the weights: G of `FlexCoupling` at rest.
        let mut shift = vec![0.0; n];
        if self.two_way {
            let all = n + self.passive.len();
            let mut qa = q.clone();
            qa.resize(all, 0.0);
            if let Some(c) = self.mechanism.flex_coupling(&qa, &vec![0.0; all], &bent, &vec![0.0; self.flex]) {
                shift.copy_from_slice(&c.joint[..n]);
            }
        }
        state.clear();
        state.extend(&q);
        state.extend(vec![0.0; n]);
        for k in 0..n {
            let j = &self.joints[k].drive;
            // At rest the transmission holds the load against gravity and the stops.
            let out = gravity[k] - shift[k] - j.output_torque(q[k], 0.0);
            let rotor = j.ratio() * (q[k] + if self.elastic { j.gearbox.static_twist_at(q[k], out) } else { 0.0 });
            if self.elastic {
                state.push(rotor);
            }
            let held = if self.elastic { j.gearbox.held_at(q[k], out) } else { out };
            torque[k] = j.ripple.invert(held / j.ratio(), rotor);
        }
        state.resize(self.passive_at(), 0.0);
        state.extend(rest);
        state.resize(self.flex_at(), 0.0);
        state.extend(bent);
        state.resize(self.state_len(), 0.0);
        // The arms at rest carry nothing.
        for k in 0..n {
            if let Some(i) = self.arm_slot(k) {
                state[i] = self.joints[k].drive.gearbox.arm_rest(state[2 * n + k], q[k]);
            }
        }
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let n = self.n();
        let (q, qd) = self.arms(s);
        out[..n].copy_from_slice(qd);
        let (p, at) = (self.passive.len(), self.passive_at());
        out[at..at + p].copy_from_slice(&s[at + p..at + 2 * p]);
        if !self.elastic {
            let (acc, ..) = self.rigid_solve(s, torque);
            let (_, rotor_speed) = self.rotors(s);
            let brakes = self.brakes(s);
            out[n..2 * n].copy_from_slice(&acc[..n]);
            out[at + p..at + 2 * p].copy_from_slice(&acc[n..n + p]);
            for k in 0..n {
                out[2 * n + k] = self.joints[k].drive.brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).1;
            }
            return self.flex_rates(s, &acc, out);
        }
        // Per joint what its transmission passes on, and its own friction and stops.
        let (mut process, mut rhs, mut own) = (self.process(q, qd), Joints::zeros(n + p), Joints::zeros(n));
        // An obstacle's push acts on the joints beyond the gearboxes, as the process does.
        let [push, on_passive, _] = self.pushed();
        process.iter_mut().zip(push).for_each(|(p, f)| *p += f);
        process.iter_mut().zip(&self.axis_push).for_each(|(p, f)| *p += f);
        for k in 0..n {
            let j = &self.joints[k].drive;
            let slot = self.arm_slot(k);
            let u = slot.map_or(0.0, |i| s[i]);
            let (gear, arm_rate) = j.gearbox.torque_and_arm([s[2 * n + k], s[3 * n + k], q[k], qd[k]], u);
            let (rotor_acc, brake_rate) =
                j.rotor_under(torque[k], s[2 * n + k], s[3 * n + k], gear, s[4 * n + k], self.brake_engaged);
            if let Some(i) = slot {
                out[i] = arm_rate;
            }
            (rhs[k], own[k]) = (gear.output, j.output_torque(q[k], qd[k]));
            out[2 * n + k] = s[3 * n + k];
            out[3 * n + k] = rotor_acc;
            out[4 * n + k] = brake_rate;
        }
        if p == 0 && self.flex == 0 && self.balance.is_empty() {
            let force: Joints = (0..n).map(|k| rhs[k] + own[k] + process[k]).collect();
            if self.mechanism.accelerate(q, qd, &force, &mut out[n..2 * n]) {
                return;
            }
        }
        let (qa, qda) = self.all_joints(s);
        let (mut mass, bias) = self.load_all(&qa, &qda);
        let springs = self.passive_torque(&qa[n..], &qda[n..]);
        for k in 0..n {
            rhs[k] = rhs[k] - bias[k] + own[k] + process[k] - self.balance_drag(k, q, qd);
        }
        for i in 0..p {
            rhs[n + i] = springs[i] - bias[n + i] + on_passive.get(i).unwrap_or(&0.0);
        }
        // Without two-way bending the plain solve, in place; with it the links' modes beside the joints.
        let coupling = self.flex_coupling(s);
        let coupled;
        let acc: &[f64] = match coupling.as_ref() {
            None => {
                if !solve_in_place(&mut mass, &mut rhs) {
                    rhs.fill(f64::NAN);
                }
                &rhs
            }
            Some(c) => {
                coupled = self.flex_solve(c, s, &mass, &rhs);
                &coupled
            }
        };
        out[n..2 * n].copy_from_slice(&acc[..n]);
        out[at + p..at + 2 * p].copy_from_slice(&acc[n..n + p]);
        self.flex_rates(s, acc, out);
    }
    fn base_shift(&self, tool_pose: &[f64], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) {
        if !self.mechanism.base_shift(tool_pose, pivot, shift, out) {
            sim_core::shift_on_axes(&self.axes, self.tool_place(tool_pose), pivot, shift, out);
        }
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (q, qd) = self.arms(s);
        let n = self.n();
        let mut jac = Square::zeros(self.axes.len() * n);
        self.forward_with_jacobian(q, pos, &mut jac);
        for (i, v) in vel.iter_mut().enumerate().take(self.axes.len()) {
            *v = (0..n).map(|k| jac[i * n + k] * qd[k]).sum();
        }
        if self.flex > 0 {
            let (d, rate) = self.flex_state(s);
            pos.iter_mut().zip(self.flex_shift(q, d)).for_each(|(p, d)| *p += d);
            vel.iter_mut().zip(self.flex_shift(q, rate)).for_each(|(v, d)| *v += d);
        }
        if self.two_way {
            let mut shift = vec![0.0; self.axes.len()];
            self.mechanism.static_shift(q, &mut shift);
            pos.iter_mut().zip(&shift).for_each(|(x, d)| *x += d);
            // The rate of the static part and of the modes' shift along the joints' motion (their places change with q), by
            // central differences over 1e-6 rad along q'.
            let fastest = qd.iter().fold(0.0f64, |a, v| a.max(v.abs()));
            if fastest > 0.0 {
                let h = 1e-6 / fastest;
                let (d, _) = self.flex_state(s);
                let at = |sign: f64| -> Vec<f64> {
                    let moved: Vec<f64> = q.iter().zip(qd).map(|(q, v)| q + sign * h * v).collect();
                    let mut stat = vec![0.0; self.axes.len()];
                    self.mechanism.static_shift(&moved, &mut stat);
                    stat.iter().zip(self.flex_shift(&moved, d)).map(|(a, b)| a + b).collect()
                };
                let (ahead, behind) = (at(1.0), at(-1.0));
                vel.iter_mut().zip(ahead.iter().zip(&behind)).for_each(|(v, (a, b))| *v += (a - b) / (2.0 * h));
            }
        }
        if self.mechanism.passive_in_modes() > 0 {
            let (p, at) = (self.passive.len(), self.passive_at());
            pos.iter_mut().zip(self.passive_shift(q, &s[at..at + p])).for_each(|(x, d)| *x += d);
            // The rate of that move: the shift is nearly linear in the passive joints, so by a step of 1e-6 rad along them.
            let rate = &s[at + p..at + 2 * p];
            let fastest = rate.iter().fold(0.0f64, |a, r| a.max(r.abs()));
            if fastest > 0.0 {
                let h = 1e-6 / fastest;
                let (a, b) =
                    (rate.iter().map(|r| r * h).collect::<Vec<_>>(), rate.iter().map(|r| -r * h).collect::<Vec<_>>());
                let (ahead, behind) = (self.passive_shift(q, &a), self.passive_shift(q, &b));
                vel.iter_mut().zip(ahead.iter().zip(&behind)).for_each(|(v, (a, b))| *v += (a - b) / (2.0 * h));
            }
        }
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let n = self.n();
        let mut pos = vec![0.0; self.axes.len()];
        self.mechanism.forward(&s[..n], &mut pos);
        let zero = vec![0.0; pos.len()];
        let (_, qd, _) = self.joint_motion(&pos, vel, &zero);
        s[n..2 * n].copy_from_slice(&qd);
        if self.elastic {
            for k in 0..n {
                s[3 * n + k] = self.joints[k].drive.ratio() * qd[k];
            }
        }
    }
    /// With other gear ratios alone the joints stay as they are and move, with the gears' twist, the passive joints' place (a
    /// mast's lean) and the links' bend: only the rotors stand at the new ratio times their place at the joint. Else the tool's
    /// pose and speed with all of that as at rest there.
    fn adopt_state(&self, old: &dyn Machine, old_state: &[f64]) -> Vec<f64> {
        if let Some(state) = sim_core::machine::adopt_as_it_is(self, old, old_state) {
            return state;
        }
        let (n, axes) = (self.n(), self.axes.len());
        let (mut pos, mut vel) = (vec![0.0; axes], vec![0.0; axes]);
        old.tool_state(old_state, &mut pos, &mut vel);
        if old_state.len() == self.state_len() && old.motors().len() == n {
            let turned = |machine: &dyn Machine, pose: &[f64]| {
                let mut angle = vec![0.0; n];
                machine.inverse(pose, &mut angle);
                angle
            };
            let (before, after) = (turned(old, &pos), turned(self, &pos));
            // A motor at 0 shows its ratio a little way on.
            let on: Vec<f64> = pos.iter().map(|p| p + 1e-3).collect();
            let (before_on, after_on) = (turned(old, &on), turned(self, &on));
            let mut state = old_state.to_vec();
            if self.elastic {
                for k in 0..n {
                    let by = if before[k].abs() > 1e-3 {
                        after[k] / before[k]
                    } else {
                        (after_on[k] - after[k]) / (before_on[k] - before[k])
                    };
                    state[2 * n + k] *= by;
                    state[3 * n + k] *= by;
                }
            }
            let (mut there, mut speed) = (vec![0.0; axes], vec![0.0; axes]);
            self.tool_state(&state, &mut there, &mut speed);
            let same = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9);
            if state.iter().all(|x| x.is_finite()) && same(&there, &pos) && same(&speed, &vel) {
                // What the mechanism keeps between the steps is of its joints too (a conveyor belt's grip on its drum).
                let (was, own) = (old.memory(), self.mechanism.memory().len());
                if was.len() == self.memory().len() {
                    self.mechanism.set_memory(&was[..own]);
                }
                return state;
            }
        }
        let mut state = Vec::new();
        self.equilibrium(&pos, &mut state, &mut vec![0.0; n]);
        self.set_tool_velocity(&mut state, &vel);
        state
    }

    /// `rotors`, written in place (called at every stage of the integration).
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let n = self.n();
        if self.elastic {
            pos[..n].copy_from_slice(&s[2 * n..3 * n]);
            vel[..n].copy_from_slice(&s[3 * n..4 * n]);
        } else {
            for k in 0..n {
                (pos[k], vel[k]) = (s[k] * self.joints[k].drive.ratio(), s[n + k] * self.joints[k].drive.ratio());
            }
        }
    }

    /// Rigid, loss-free, at rest: (M q'' + g) at the joint over the ratio, plus the rotor's own J i q'', with q'' what
    /// the tool's acceleration asks at rest.
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        let zero = vec![0.0; pos.len()];
        let (q, qd, qdd) = self.joint_motion(pos, &zero, acc);
        let motor = |x: &[f64]| -> Vec<f64> { (0..self.n()).map(|k| x[k] * self.joints[k].drive.ratio()).collect() };
        self.rigid_motor_torque(&motor(&q), &motor(&qd), &motor(&qdd), out);
    }

    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        self.friction_torques(pos, vel, &vec![0.0; pos.len()], out, |_, j, load, v| {
            j.gearbox.friction_at_rotor(j.friction.torque(v), load, v)
        });
    }
    /// The gears' mesh friction and the joints' presliding friction stick at rest.
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        acc: &[f64],
        dt: f64,
        bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        bristles.resize(2 * self.n(), 0.0);
        self.friction_torques(pos, vel, acc, out, |k, j, load, v| {
            let [gear, slide] = &mut bristles[2 * k..2 * k + 2] else { unreachable!() };
            j.gearbox.planned_friction_at_rotor(j.friction.planned(v, slide, dt), load, v, gear, dt)
        });
    }

    fn rigid_guide_loads(&self, pos: &[f64], acc: &[f64], out: &mut Vec<[f64; 2]>) {
        self.mechanism.rigid_guide_loads(pos, acc, out);
    }

    /// The friction in each joint (`RotaryJoint::friction`, its Coulomb level and viscous part, at the joint) as torque
    /// at its motor while the tool moves along `dir`: through the ratio and what a screw or rack passes on
    /// (`extra_efficiency`), the joint's speed per speed along the path from the kinematics.
    fn rigid_friction(&self, pos: &[f64], dir: &[f64], out: &mut Vec<[f64; 2]>) {
        let (_, qd, _) = self.joint_motion(pos, dir, &vec![0.0; pos.len()]);
        for (joint, rate) in self.joints.iter().zip(qd) {
            let (f, lever) = (&joint.drive.friction, 1.0 / (joint.drive.ratio() * joint.drive.extra_efficiency));
            let sign = if rate == 0.0 { 0.0 } else { rate.signum() };
            out.push([f.coulomb * sign * lever, f.viscous_at(rate) * lever]);
        }
    }

    /// The mechanism's signals (`Mechanism::signals`) and each joint's force (`joint.<id>.force`) at the joints' motion,
    /// with the force M q'' + h that the rigid model passes to each joint (the process force left out, as the
    /// feedforward leaves it out), read for each check of `rating_checks`; NaN for a life or a signal not among them.
    /// A check on `plan.<signal>` reads <signal>: a limit of the plan alone, which the verdicts judge on the setpoint's
    /// rigid motion through this (`analysis::Tally`), not on the simulated signal.
    fn rigid_checks(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        // A diagnostic pose must not seed the next inverse of the live
        // motion. Even a converged walk retains a small path dependence.
        let kept = self.mechanism.memory();
        let n = self.n();
        let (q, qd, qdd) = self.joint_motion(pos, vel, acc);
        let (mass, bias) = self.load(&q, &qd);
        let force: Vec<f64> = (0..n).map(|k| (0..n).map(|c| mass[k * n + c] * qdd[c]).sum::<f64>() + bias[k]).collect();
        let mut values = Vec::new();
        self.mechanism.signals(&q, &qd, &qdd, &force, &mut values);
        let infos = self.mechanism.signal_infos();
        // A life's value is its damage rate, for the limits over the cycle (`control::cycle`), with the joint's friction in
        // what the screw or gear passes; a pair's the sum of the two.
        let rubbed: Vec<f64> =
            (0..n).map(|k| force[k] + self.joints[k].drive.friction_split(qd[k]).iter().sum::<f64>()).collect();
        let mut worn = Vec::new();
        self.mechanism.signals(&q, &qd, &qdd, &rubbed, &mut worn);
        for check in self.mechanism.rating_checks() {
            let signal = check.signal.strip_prefix("plan.").unwrap_or(&check.signal);
            let joint = (0..n).find(|&k| signal == format!("joint.{}.force", self.joints[k].id));
            let values = if check.life { &worn } else { &values };
            let named = |signal: &str| infos.iter().position(|s| s.id == signal).map_or(f64::NAN, |i| values[i]);
            let value = match joint {
                Some(k) => force[k],
                None => named(signal) + check.pair.as_ref().map_or(0.0, |pair| named(pair)),
            };
            out.push(value);
        }
        self.mechanism.set_memory(&kept);
    }

    /// The joints' motion (`joint_motion`), then `rigid_motor_torque` with the velocity terms: the Coriolis and
    /// centripetal torques of M(q) changing with the pose, in joint space too.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let (q, qd, qdd) = self.joint_motion(pos, vel, acc);
        let motor = |x: &[f64]| -> Vec<f64> { (0..self.n()).map(|k| x[k] * self.joints[k].drive.ratio()).collect() };
        self.rigid_motor_torque(&motor(&q), &motor(&qd), &motor(&qdd), out);
    }

    /// Exact in joint coordinates, velocity terms included (`feedforward_torque` leaves them out): M q'' + h at the
    /// joint over the ratio, plus the rotor's own J_rotor i q''.
    fn rigid_motor_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], out: &mut [f64]) {
        self.rigid_split_torque(angle, speed, acc, acc, out);
    }

    fn process_motor_torque(&self, angle: &[f64], speed: &[f64], out: &mut [f64]) {
        let ratio = |k: usize| self.joints[k].drive.ratio();
        let joint = |x: &[f64]| -> Vec<f64> { (0..self.n()).map(|k| x[k] / ratio(k)).collect() };
        for (k, torque) in self.process(&joint(angle), &joint(speed)).iter().enumerate() {
            out[k] -= torque / ratio(k);
        }
    }

    /// Elastic: the gearbox's static twist under what reaches it, (torque − J_rotor acc) i at the joint (ripple, motor
    /// friction and the gearbox's losses and damping left out), times the ratio. Zeros where the joints are rigid.
    /// Behind a screw whose stiffness follows the nut, the far end's: `twist_at` has the nut's place.
    fn twist(&self, torque: &[f64], acc: &[f64], out: &mut [f64]) {
        for (k, joint) in self.joints.iter().enumerate() {
            let j = &joint.drive;
            out[k] = if self.elastic {
                j.ratio() * j.gearbox.static_twist((torque[k] - j.rotor_inertia * acc[k]) * j.ratio())
            } else {
                0.0
            };
        }
    }

    /// `twist` with the gear's spring where the nut is, the rotor's angle over the ratio (`Gearbox::at`).
    fn twist_at(&self, angle: &[f64], torque: &[f64], acc: &[f64], out: &mut [f64]) {
        for (k, joint) in self.joints.iter().enumerate() {
            let j = &joint.drive;
            let gear = j.gearbox.at(angle[k] / j.ratio());
            out[k] = if self.elastic {
                j.ratio() * gear.static_twist((torque[k] - j.rotor_inertia * acc[k]) * j.ratio())
            } else {
                0.0
            };
        }
    }

    fn rigid_split_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], rotor_acc: &[f64], out: &mut [f64]) {
        let n = self.n();
        let joint = |x: &[f64]| -> Vec<f64> { (0..n).map(|k| x[k] / self.joints[k].drive.ratio()).collect() };
        let (q, qd, qdd) = (joint(angle), joint(speed), joint(acc));
        let (mass, bias) = self.load(&q, &qd);
        for k in 0..n {
            let j = &self.joints[k].drive;
            let at_joint: f64 = (0..n).map(|c| mass[k * n + c] * qdd[c]).sum::<f64>() + bias[k];
            out[k] = at_joint / j.ratio() + j.rotor_inertia * rotor_acc[k];
        }
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    fn set_payload_attached(&mut self, attached: bool) {
        if attached != self.payload_attached {
            self.keep_built();
        }
        (self.payload_attached, self.payload_share) = (attached, if attached { 1.0 } else { 0.0 });
        self.mechanism.set_payload_attached(attached);
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
        self.mechanism.set_payload_share(share);
    }
    fn own_legs(&self) -> bool {
        self.mechanism.own_legs()
    }
    fn leg_lines(&self, tool_pose: &[f64]) -> Vec<sim_core::Leg> {
        self.mechanism.leg_lines(tool_pose)
    }
    fn links(&self) -> Vec<String> {
        self.mechanism.links()
    }
    fn set_link_change(&mut self, link: usize, factor: f64, moment: [f64; 3]) {
        self.keep_built();
        self.mechanism.set_link_change(link, factor, moment);
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A joint's stop met within the step (`HardStop::substeps`), and what a passive joint meets.
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        let (q, qd) = self.arms(s);
        let cuts = (0..self.n()).map(|k| self.joints[k].drive.stop_substeps(q[k], qd[k], dt)).max().unwrap_or(1);
        if self.passive.is_empty() {
            return cuts;
        }
        let (all, rates) = self.all_joints(s);
        cuts.max(self.mechanism.substeps_wanted(&all, &rates, dt))
    }
    /// The joints, driven and passive, and the links' bending modes: whatever part of the machine touches moves with these
    /// alone, so the clearance's slopes along them are that part's own (a payload swinging under the flange or carried by
    /// bending links, a follower off its cam), and the push goes straight into their equations, beyond the gearboxes.
    fn contact_axes(&self) -> usize {
        self.n() + self.passive.len() + self.flex
    }
    fn contact_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let ((q, qd), (d, rate), all) = (self.all_joints(s), self.flex_state(s), self.n() + self.passive.len());
        pos[..all].copy_from_slice(&q);
        vel[..all].copy_from_slice(&qd);
        pos[all..].copy_from_slice(d);
        vel[all..].copy_from_slice(rate);
    }
    fn contact_placed(&self, s: &[f64], at: &[f64], out: &mut Vec<f64>) {
        let (n, all, passive, flex) = (self.n(), self.n() + self.passive.len(), self.passive_at(), self.flex_at());
        out.clear();
        out.extend_from_slice(s);
        out[..n].copy_from_slice(&at[..n]);
        out[passive..passive + all - n].copy_from_slice(&at[n..all]);
        out[flex..flex + self.flex].copy_from_slice(&at[all..]);
    }
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push.clear();
        self.push.extend_from_slice(force);
        true
    }
    /// On the joints, where each axis is one.
    fn set_axis_force(&mut self, force: &[f64]) -> bool {
        if self.axes_are_joints {
            self.axis_push.clear();
            self.axis_push.extend_from_slice(force);
        }
        self.axes_are_joints
    }
    fn axis_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        if !self.axes_are_joints {
            return self.tool_state(s, pos, vel);
        }
        let (q, qd) = self.arms(s);
        pos.copy_from_slice(q);
        vel.copy_from_slice(qd);
    }

    fn fall(&mut self, s: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        if self.mechanism.falling() {
            let around = crate::collision::Bodies::among(self, s, around);
            self.mechanism.fall(dt, &around);
        }
    }
    /// The gearboxes, in the order of `thermal_parts`.
    /// The gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`), and so do the joints'
    /// presliding friction states (`ShaftFriction::commit`).
    /// A part whose load is more than it holds breaks (`Mechanism::overloaded`), the energy that goes with it
    /// `take_fault_energy`'s.
    fn after_step(&mut self, s: &mut [f64], dt: f64) {
        let n = self.n();
        let d = self.flex_state(s).0;
        if self.flex > 0 && self.mechanism.overloaded(&s[..n], d) {
            let before = self.energy(s);
            let (q, qd) = self.all_joints(s);
            let d = d.to_vec();
            self.mechanism.break_through(&q, &qd, &d);
            self.mechanism_changed();
            self.still_dead_modes(s);
            self.fault_energy += self.energy(s) - before;
        }
        if self.elastic {
            for k in 0..n {
                let u = self.arm(s, k);
                self.joints[k].drive.gearbox.commit_with(s[2 * n + k], s[k], u);
            }
            if self.mechanism.weak() {
                let passed = |k: usize| {
                    let gear = &self.joints[k].drive.gearbox;
                    gear.torque_with(s[2 * n + k], s[3 * n + k], s[k], s[n + k], self.arm(s, k)).output
                };
                let (load, before) = ((0..n).map(passed).collect::<Vec<f64>>(), self.energy(s));
                if self.mechanism.yields(&load, dt) {
                    self.mechanism_changed();
                    self.fault_energy += self.energy(s) - before;
                }
            }
        }
        // The joints' positions and speeds lead the state in both models (`arms`).
        for k in 0..n {
            self.joints[k].drive.friction.commit(s[k], s[n + k]);
        }
        if !self.passive.is_empty() {
            let (q, qd) = self.all_joints(s);
            self.mechanism.after_step(&q, &qd);
        }
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        self.joints.iter().enumerate().map(|(k, j)| (k, &j.drive.gearbox.loose)).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        self.joints.iter_mut().map(|j| &mut j.drive.gearbox.loose).collect()
    }
    /// The mechanism's, then the gearboxes' hysteresis anchors, then those of the joints whose friction has a presliding
    /// state.
    fn memory(&self) -> Vec<f64> {
        let gears = crate::mech::Gearbox::anchors(self.joints.iter().map(|j| &j.drive.gearbox));
        let frictions =
            self.joints.iter().filter(|j| j.drive.friction.presliding > 0.0).flat_map(|j| j.drive.friction.anchor);
        [self.mechanism.memory(), gears, frictions.collect()].concat()
    }
    fn set_memory(&mut self, memory: &[f64]) {
        let (own, rest) = memory.split_at(self.mechanism.memory().len().min(memory.len()));
        self.mechanism.set_memory(own);
        // Two numbers per gear, three with its mesh friction's anchor (`Gearbox::anchors`).
        let geared = crate::mech::Gearbox::anchors(self.joints.iter().map(|j| &j.drive.gearbox)).len();
        let (gears, frictions) = rest.split_at(geared.min(rest.len()));
        crate::mech::Gearbox::set_anchors(self.joints.iter_mut().map(|j| &mut j.drive.gearbox), gears);
        let sliding = self.joints.iter_mut().filter(|j| j.drive.friction.presliding > 0.0);
        for (joint, anchor) in sliding.zip(frictions.as_chunks::<2>().0) {
            joint.drive.friction.anchor = *anchor;
        }
    }

    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        self.mechanism.fault_parts().into_iter().chain(self.balance.fault_parts()).collect()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        if self.balance.set_fault(part, kind, severity) {
            return true;
        }
        let taken = self.mechanism.set_fault(part, kind, severity);
        if taken {
            self.mechanism_changed();
        }
        taken
    }
    fn fault_event(&mut self, s: &mut [f64], part: &str, _kind: &str, severity: f64) {
        let (q, qd) = self.all_joints(s);
        self.mechanism.fault_event(&q, &qd, part, severity);
        self.still_dead_modes(s);
    }
    fn take_fault_energy(&mut self) -> f64 {
        std::mem::take(&mut self.fault_energy)
    }
    fn breakage(&self) -> Vec<f64> {
        self.mechanism.breakage()
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.mechanism.set_breakage(breakage);
        self.mechanism_changed();
    }

    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some(law) = &self.thermal else { return };
        let geared = self.joints.iter_mut().enumerate().filter(|(_, j)| !j.drive.coupled);
        for ((k, joint), rise) in geared.zip(rises) {
            // From the joint's own gearbox's efficiency where it has one (a track's planetary gearbox beside an arm's
            // strain wave gears), else the shared one's.
            let warmed = match self.gear_efficiencies.get(k) {
                Some(&efficiency) => ThermalFeedback { efficiency, ..law.clone() }.gearbox_efficiency(*rise),
                None => law.gearbox_efficiency(*rise),
            };
            joint.drive.gearbox.efficiency = warmed * joint.drive.extra_efficiency;
            joint.drive.shaft.set_oil(law.viscosity_factor(*rise));
        }
    }

    /// Elastic: per joint its gearbox's spring (K1, in series with a converter's own compliance behind it) between the
    /// rotor and the joint's rigid inertia M_kk with the other joints held, referred to the motor over the ratio.
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        let mut q = vec![0.0; self.n()];
        if !self.elastic || !self.mechanism.inverse(tool_pose, &mut q) {
            return Vec::new();
        }
        let (mass, _) = self.load(&q, &vec![0.0; self.n()]);
        let free = self.mechanism.passive_in_modes();
        let (all, whole) = (self.n() + self.passive.len(), self.load_with_free(&q));
        (0..self.n())
            .map(|k| {
                let j = &self.joints[k].drive;
                let load = match &whole {
                    // A rocking forearm on its spring moves with the joint's own mode: the load inertia the joint
                    // rings against is its held one less what the free joints take back at that frequency.
                    Some(m) if free > 0 => {
                        let (own, stiffness) = (m[k * all + k], j.gearbox.at(q[k]).stiffness);
                        let mut eff = own;
                        for _ in 0..3 {
                            let w2 = stiffness / eff;
                            let a: Vec<f64> = (0..free * free)
                                .map(|rc| {
                                    let (r, c) = (rc / free, rc % free);
                                    m[(self.n() + r) * all + self.n() + c]
                                        - if r == c { self.passive[r].0 / w2 } else { 0.0 }
                                })
                                .collect();
                            let b: Vec<f64> = (0..free).map(|r| m[(self.n() + r) * all + k]).collect();
                            let Some(x) = solve(&a, &b) else { break };
                            eff = own - b.iter().zip(&x).map(|(b, x)| b * x).sum::<f64>();
                        }
                        eff
                    }
                    _ => mass[k * self.n() + k],
                };
                j.train_at(q[k], load / (j.ratio() * j.ratio()) + j.rotor_inertia)
            })
            .collect()
    }

    /// One joint: the lowest of its two-mass mode and its passive joints' (`single_joint_modes`). An arm: the lowest of
    /// its joints' modes with the motors held (`held_modes`, or with the links' bending two-way `coupled_modes`): each
    /// turns the joints and so moves the tool.
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        let mut q = vec![0.0; self.n()];
        if !self.mechanism.inverse(tool_pose, &mut q) {
            return None;
        }
        let modes = if self.n() == 1 {
            self.single_joint_modes(&q, false)
        } else if self.two_way {
            self.coupled_modes(&q, false)
        } else {
            self.held_modes(&q, false)
        };
        modes.iter().map(|(m, _)| m.hz).reduce(f64::min)
    }

    /// One joint's two-mass mode and its passive joints' (`single_joint_modes`), or an arm's joints with the motors held
    /// (`held_modes`), and the links' bending modes (`Mechanism::flex_modes`), lowest first; two-way, the modes of joints
    /// and links together with the motors held (`coupled_modes`).
    fn modes(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        self.mode_shapes(tool_pose).into_iter().map(|(mode, _)| mode).collect()
    }

    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<Shaped> {
        let mut q = vec![0.0; self.n()];
        let mut out: Vec<Shaped> = if self.n() == 1 {
            if self.mechanism.inverse(tool_pose, &mut q) { self.single_joint_modes(&q, true) } else { Vec::new() }
        } else if !self.two_way && self.mechanism.inverse(tool_pose, &mut q) {
            self.held_modes(&q, true)
        } else {
            Vec::new()
        };
        if self.two_way {
            let mut q = vec![0.0; self.n()];
            if self.mechanism.inverse(tool_pose, &mut q) {
                out.extend(self.coupled_modes(&q, true));
            }
        } else {
            // One-way the bend leaves the joints and the other links where they are.
            out.extend(self.mechanism.flex_modes().iter().enumerate().map(|(i, m)| {
                let w = (m.stiffness / m.mass).sqrt();
                let mut shape = vec![0.0; self.state_len()];
                shape[self.flex_at() + i] = 1.0;
                (sim_core::Mode { hz: w / std::f64::consts::TAU, damping: m.damping / (2.0 * m.mass * w) }, shape)
            }));
        }
        out.sort_by(|a, b| a.0.hz.total_cmp(&b.0.hz));
        out
    }

    fn setpoint_slack(&self) -> f64 {
        self.rest_slack()
    }

    fn condition(&self, tool: &[f64]) -> Option<f64> {
        self.mechanism.condition(tool)
    }

    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        if let Some(why) = self.mechanism.unreachable(tool, slack) {
            return Some(why);
        }
        let mut q = vec![0.0; self.n()];
        if !self.mechanism.inverse(tool, &mut q) {
            return Some("error-target-out-of-range");
        }
        // A joint beyond its stops, by more than `slack` (taken in the joint's unit: where the tool is the joints, as on
        // the arms and slides, that is the controller's slack; an arm's gears twist under its weight beyond a stop).
        let beyond = self
            .joints
            .iter()
            .zip(&q)
            .any(|(j, q)| *q < j.drive.range.0 - slack - 1e-9 || *q > j.drive.range.1 + slack + 1e-9);
        beyond.then_some("error-joint-beyond-stop")
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for (k, motor) in self.motors.iter().enumerate() {
            let unit = self.joints[k].unit;
            out.push(SignalInfo::new(
                format!("joint.{}.position", self.joints[k].id),
                self.joints[k].key,
                "quantity-joint-position",
                unit,
            ));
            out.push(SignalInfo::new(
                format!("joint.{}.force", self.joints[k].id),
                self.joints[k].key,
                "quantity-joint-force",
                self.units(k).1,
            ));
            if self.joints[k].gear_lever.is_some() || self.joints[k].unit != "m" {
                out.push(SignalInfo::new(
                    format!("gearbox.{}.output_torque", motor.id),
                    motor.key,
                    "quantity-gearbox-torque",
                    "N m",
                ));
            }
        }
        out.extend(self.mechanism.passive_signals());
        out.extend(self.mechanism.signal_infos());
        out.extend(self.mechanism.flex_modes().iter().map(|m| {
            let (id, quantity, unit) = m.kind.signal();
            SignalInfo::new(format!("link.{}.{id}", m.link + 1), JOINT_KEYS[m.link], quantity, unit)
        }));
        out.extend(self.balance.signal_infos());
        self.effect_infos(&mut out);
        out
    }

    /// Both lists from one evaluation of the motion.
    fn signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (acc, force) = self.motion(s, torque);
        self.own_signals(s, torque, &acc, &force, out);
        self.view_signals(s, torque, &acc, out);
    }
    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (acc, force) = self.motion(s, torque);
        self.own_signals(s, torque, &acc, &force, out);
    }
    fn gear_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let force = if self.elastic { self.passed(s) } else { self.rigid_solve(s, torque).2 };
        self.joint_signals(s, &force, out);
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, &self.motion(s, torque).0, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque).powers);
    }

    /// Each joint's friction (`RotaryJoint::friction_split`: with a slide's presliding also the rise to its breakaway
    /// level), owned by the joint's axis: the friction view spans that
    /// axis's speed limit (with the joint's own key it found no axis and spanned 1 m/s or rad/s).
    fn friction_contacts(&self) -> Vec<FrictionContact> {
        self.joints
            .iter()
            .zip(&self.axes)
            .map(|(j, axis)| FrictionContact { id: j.id_signal(), owner_key: axis.key })
            .collect()
    }
    fn friction_rotary(&self, i: usize) -> bool {
        i < self.joints.len() && self.units(i).0 == "rad/s"
    }
    fn friction_curve(&self, i: usize, speed: f64, _load_scale: f64) -> [f64; 3] {
        self.joints.get(i).map_or([0.0; 3], |joint| joint.drive.friction_split(speed))
    }

    /// The gearboxes, where there are gearboxes (not on a direct drive).
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        self.joints
            .iter()
            .zip(&self.motors)
            .filter(|(j, _)| !j.drive.coupled)
            .enumerate()
            .map(|(k, (_, m))| ThermalPart {
                id: GEARBOX_IDS[MOTOR_IDS.iter().position(|id| *id == m.id).unwrap_or(0)],
                kind: "gearbox",
                owner_key: m.key,
                scene_part: "gearbox",
                scene_index: k,
            })
            .collect()
    }

    fn behind_gearbox_efficiency(&self, motor: usize) -> f64 {
        self.joints[motor].drive.extra_efficiency
    }

    fn scene(&self, s: &[f64], out: &mut Scene) {
        let (q, _) = self.all_joints(s);
        let (rotor, speed) = self.rotors(s);
        out.parts.clear();
        out.labels.clear();
        self.mechanism.bent_scene(&q, self.flex_state(s).0, &rotor, &speed, out);
    }
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        self.moving(s, torque, |moving| self.mechanism.forces(moving, out));
    }
    fn stresses(&self, s: &[f64], torque: &[f64], parts: &mut [sim_core::Part]) {
        self.moving(s, torque, |moving| self.mechanism.stresses(moving, parts));
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        self.mechanism.scene_point(tool)
    }

    /// The boxes of the scene that the mechanism names (`Mechanism::collision_parts`).
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        self.bodies_of(&self.stiff_scene(s), s)
    }

    /// The payload of an arm turns with its flange, near its links, and a platform tilts with its plate.
    fn collision_turns(&self, s: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        sim_core::scene::scene_turns(&self.stiff_scene(s).parts, self.mechanism.collision_parts())
    }

    /// The links of the mechanism (`Mechanism::collision_links`) as capsules, for the check of the machine's own parts.
    fn self_collision_capsules(&self, s: &[f64]) -> Vec<sim_core::Capsule> {
        if self.mechanism.collision_links().is_empty() {
            return self.collision_capsules(s);
        }
        self.links_of(&self.stiff_scene(s), s)
    }

    /// From one drawing: that is most of what a look costs.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        if let Some((joints, body)) = self.mechanism.own_bodies() {
            let ((q, _), (rotor, speed)) = (self.all_joints(s), self.rotors(s));
            let out = Scene::solid(|out| self.mechanism.scene(&q, &rotor, &speed, out));
            return sim_core::OwnParts::drawn(&out.parts, joints, body);
        }
        let scene = self.stiff_scene(s);
        sim_core::OwnParts {
            boxes: self.bodies_of(&scene, s),
            turns: sim_core::scene::scene_turns(&scene.parts, self.mechanism.collision_parts()),
            capsules: self.links_of(&scene, s),
            ..Default::default()
        }
    }
    fn own_parts_apart(&self) -> Option<&'static str> {
        self.mechanism.own_parts_apart()
    }

    /// The exact adjacency of the links: link i with link i + 1, across a link of no length (the frames of a spherical
    /// wrist coincide) or shorter than its neighbours are thick (a wrist's) to the next one, and with the links of no length at the end of the next one; the tool's boxes
    /// with the last two links that have a length and those after them (the flange box reaches back over the link
    /// before the last). The obstacles' capsules come first among the capsules and are not joined to anything here.
    fn connected_bodies(&self, s: &[f64], boxes: usize, capsules: usize) -> Option<Vec<(usize, usize)>> {
        if self.mechanism.collision_links().is_empty() {
            return None;
        }
        let all = self.self_collision_capsules(s);
        if all.len() != capsules {
            return None;
        }
        let own = self.collision_capsules(s).len();
        let length = |c: &sim_core::Capsule| (0..3).map(|i| (c.to[i] - c.from[i]).powi(2)).sum::<f64>().sqrt();
        let long: Vec<bool> = all.iter().map(|c| length(c) > 1e-6).collect();
        let mut pairs = Vec::new();
        let arms = self.mechanism.collision_arms(boxes);
        let links = (capsules - own) / arms.len().max(1);
        for i in own..capsules {
            let end = own + ((i - own) / links + 1) * links;
            // Up to and including the next link that has a length, and the links of no length at its end (a point at the
            // flange sits on the quill, at its length from the arm before).
            let mut reached = false;
            for j in i + 1..end {
                if reached && long[j] {
                    break;
                }
                pairs.push((boxes + i, boxes + j));
                // Two links on either side of one shorter than they are thick overlap at every pose.
                let thick = all[i].radius + all[..end].get(j + 1).map_or(0.0, |next| next.radius);
                reached |= long[j] && length(&all[j]) > thick;
            }
        }
        // The last two links with a length, and what comes after them.
        let mut before = 0;
        for (arm, count) in arms.into_iter().enumerate() {
            let (low, high) = (own + arm * links, own + (arm + 1) * links);
            let from = (low..high).rev().filter(|k| long[*k]).nth(1).unwrap_or(low);
            for b in before..before + count {
                pairs.extend((from..high).map(|k| (b, boxes + k)));
                pairs.extend((before..b).map(|a| (a, b)));
            }
            before += count;
        }
        Some(pairs)
    }
}

impl<M: Mechanism> JointMachine<M> {
    /// The boxes of the drawn `scene` that the mechanism names (`Mechanism::collision_parts`).
    fn bodies_of(&self, scene: &Scene, s: &[f64]) -> Vec<sim_core::Aabb> {
        let mut boxes = sim_core::scene::scene_boxes(&scene.parts, self.mechanism.collision_parts());
        // The links stand straight here; what they carry is where their bending has it. (A box keeps its axes: only its
        // centre goes with the turn.)
        if self.flex > 0 {
            let (q, _) = self.all_joints(s);
            let [tip, move_by, turn] = self.mechanism.bent_tool(&q, self.flex_state(s).0);
            for b in &mut boxes {
                let r: [f64; 3] = std::array::from_fn(|i| b.centre[i] - tip[i]);
                let swing =
                    [turn[1] * r[2] - turn[2] * r[1], turn[2] * r[0] - turn[0] * r[2], turn[0] * r[1] - turn[1] * r[0]];
                b.centre = std::array::from_fn(|i| b.centre[i] + move_by[i] + swing[i]);
            }
        }
        boxes
    }

    /// `collision_capsules`, then the links the mechanism names in the drawn `scene`, each a capsule.
    fn links_of(&self, scene: &Scene, s: &[f64]) -> Vec<sim_core::Capsule> {
        let mut capsules = self.collision_capsules(s);
        let links = self.mechanism.collision_links();
        capsules.extend(scene.parts.iter().filter(|part| links.contains(&part.id)).filter_map(
            |part| match part.shape {
                sim_core::Shape::Segment { to, width } => {
                    Some(sim_core::Capsule { from: part.pos, to, radius: width / 2.0 })
                }
                _ => None,
            },
        ));
        capsules
    }

    /// The scene with every link straight, a part a link: what the collisions are looked for with.
    fn stiff_scene(&self, s: &[f64]) -> Scene {
        let ((q, _), (rotor, speed)) = (self.all_joints(s), self.rotors(s));
        Scene::solid(|out| self.mechanism.solids(&q, &rotor, &speed, out))
    }

    /// The joints' positions, speeds and accelerations for the tool's pose, speed and acceleration. Where the tool is
    /// the joints, those themselves. With as many axes as joints: q' = J^-1 v and q'' = J^-1 (a - J' q'), J' q' the
    /// second difference of the forward kinematics along q'. With fewer (a redundant arm): by central differences of
    /// the mechanism's `inverse`, which resolves the redundancy, along v and along a, so that speeds and accelerations
    /// are those of the very joints it gives: q' = (q(x + h v) - q(x - h v)) / 2h, q'' = (q(x + h v) - 2 q(x) +
    /// q(x - h v)) / h^2 + (q(x + k a) - q(x - k a)) / 2k, steps of 1e-3 of the tool's units (the inverse's solution is good
    /// to about 1e-11, which a second difference over 1e-4 would multiply by 1e8).
    pub fn joint_motion(&self, pos: &[f64], vel: &[f64], acc: &[f64]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let (n, m) = (self.n(), self.axes.len());
        if self.mechanism.tool_is_joints() {
            return (pos[..n].to_vec(), vel[..n].to_vec(), acc[..n].to_vec());
        }
        let solved = |x: &[f64]| -> Vec<f64> {
            let mut q = vec![0.0; n];
            if !self.mechanism.inverse(x, &mut q) {
                q.fill(f64::NAN);
            }
            q
        };
        let q = solved(pos);
        if m < n {
            let along = |d: &[f64]| -> Option<(f64, Vec<f64>, Vec<f64>)> {
                let size = d.iter().map(|v| v * v).sum::<f64>().sqrt();
                (size > 0.0).then(|| {
                    let h = 1e-3 / size;
                    let at = |s: f64| solved(&(0..m).map(|i| pos[i] + s * d[i]).collect::<Vec<_>>());
                    (h, at(h), at(-h))
                })
            };
            let (mut qd, mut qdd) = (vec![0.0; n], vec![0.0; n]);
            if let Some((h, ahead, behind)) = along(&vel[..m]) {
                for k in 0..n {
                    qd[k] = (ahead[k] - behind[k]) / (2.0 * h);
                    qdd[k] = (ahead[k] - 2.0 * q[k] + behind[k]) / (h * h);
                }
            }
            if let Some((h, ahead, behind)) = along(&acc[..m]) {
                for k in 0..n {
                    qdd[k] += (ahead[k] - behind[k]) / (2.0 * h);
                }
            }
            return (q, qd, qdd);
        }
        let jac = self.jacobian(&q);
        let qd = solve(&jac, &vel[..n]).unwrap_or_else(|| vec![f64::NAN; n]);
        let speed = qd.iter().map(|v| v * v).sum::<f64>().sqrt();
        let mut curve = vec![0.0; n];
        if speed > 0.0 {
            // A step of 1e-4 rad (m) along q': truncation ~1e-8, rounding ~1e-16 / 1e-8 of the tool's size.
            let h = 1e-4 / speed;
            let (mut a, mut b, mut c) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
            let at = |s: f64| -> Vec<f64> { (0..n).map(|k| q[k] + s * qd[k]).collect() };
            self.mechanism.forward(&at(h), &mut a);
            self.mechanism.forward(&q, &mut b);
            self.mechanism.forward(&at(-h), &mut c);
            curve = (0..n).map(|k| (a[k] - 2.0 * b[k] + c[k]) / (h * h)).collect();
        }
        let rhs: Vec<f64> = (0..n).map(|k| acc[k] - curve[k]).collect();
        let qdd = solve(&jac, &rhs).unwrap_or_else(|| vec![f64::NAN; n]);
        (q, qd, qdd)
    }

    /// d tool / d q (axes x joints, row by row): `forward_with_jacobian`'s.
    pub fn jacobian(&self, q: &[f64]) -> Vec<f64> {
        let mut jac = Square::zeros(self.axes.len() * self.n());
        self.forward_with_jacobian(q, &mut Joints::zeros(self.axes.len()), &mut jac);
        jac.to_vec()
    }

    /// The tool at joints q and d tool / d q (axes x joints, row by row): the mechanism's own
    /// (`Mechanism::forward_with_jacobian`), else by central differences of `Mechanism::forward`; exact where the tool is
    /// the joints.
    fn forward_with_jacobian(&self, q: &[f64], tool: &mut [f64], jac: &mut [f64]) {
        let (n, rows) = (self.n(), self.axes.len());
        // Where the tool is the joints, the identity to the bit: the difference quotient of the copy is off by up to
        // 1e-10, and a model switch that rebuilt the joints changed the tool's speed by that.
        if self.mechanism.tool_is_joints() {
            self.mechanism.forward(q, tool);
            jac.iter_mut().enumerate().for_each(|(i, v)| *v = if i / n == i % n { 1.0 } else { 0.0 });
            return;
        }
        if self.mechanism.forward_with_jacobian(q, tool, jac) {
            return;
        }
        self.mechanism.forward(q, tool);
        let (mut a, mut b) = (Joints::zeros(rows), Joints::zeros(rows));
        let mut p: Joints = q.iter().copied().collect();
        for c in 0..n {
            let h = 1e-6 * q[c].abs().max(1.0);
            p[c] = q[c] + h;
            self.mechanism.forward(&p, &mut a);
            p[c] = q[c] - h;
            self.mechanism.forward(&p, &mut b);
            p[c] = q[c];
            for r in 0..rows {
                jac[r * n + c] = (a[r] - b[r]) / (2.0 * h);
            }
        }
    }
}

/// Motor ids "1" to "8" and the ids of their gearboxes' loss powers, so that `ThermalPart` gets `&'static str`s.
pub const MOTOR_IDS: [&str; 8] = ["1", "2", "3", "4", "5", "6", "7", "8"];
const GEARBOX_IDS: [&str; 8] =
    ["gearbox_1", "gearbox_2", "gearbox_3", "gearbox_4", "gearbox_5", "gearbox_6", "gearbox_7", "gearbox_8"];
/// Translation keys of motors 1 to 8 and of joints 1 to 8.
pub const MOTOR_KEYS: [&str; 8] = [
    "motor-joint-1",
    "motor-joint-2",
    "motor-joint-3",
    "motor-joint-4",
    "motor-joint-5",
    "motor-joint-6",
    "motor-joint-7",
    "motor-joint-8",
];
pub const JOINT_KEYS: [&str; 8] =
    ["joint-1", "joint-2", "joint-3", "joint-4", "joint-5", "joint-6", "joint-7", "joint-8"];
const JOINT_SIGNALS: [&str; 8] =
    ["joint.1", "joint.2", "joint.3", "joint.4", "joint.5", "joint.6", "joint.7", "joint.8"];

impl JointSpec {
    /// "joint.<id>" for the friction contact, where the id is one of `MOTOR_IDS`.
    fn id_signal(&self) -> &'static str {
        JOINT_SIGNALS[MOTOR_IDS.iter().position(|id| *id == self.id).unwrap_or(0)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The eigenvalues alone against a matrix built from them and against `eigen`'s: H D H, H = 1 - 2 h h^T / 30 with
    /// h = (1, 2, 3, 4) and D = diag(5, 1e-6, 2, 2), has D's, lowest first, a double one and one far below among them; a
    /// diagonal matrix and one of a single entry are their own.
    #[test]
    fn the_eigenvalues_alone_are_those_the_matrix_was_built_from() {
        let (h, own) = ([1.0, 2.0, 3.0, 4.0], [5.0, 1e-6, 2.0, 2.0]);
        let mirror = |r: usize, c: usize| f64::from(u8::from(r == c)) - 2.0 * h[r] * h[c] / 30.0;
        let a: Vec<f64> =
            (0..16).map(|rc| (0..4).map(|k| mirror(rc / 4, k) * own[k] * mirror(k, rc % 4)).sum()).collect();
        let got = eigenvalues(a.clone(), 4);
        let mut slow = eigen(a, 4).0;
        slow.sort_by(f64::total_cmp);
        for (k, want) in [1e-6, 2.0, 2.0, 5.0].iter().enumerate() {
            assert!((got[k] - want).abs() < 1e-14 && (slow[k] - want).abs() < 1e-14, "{got:?} {slow:?}");
        }
        assert_eq!(eigenvalues(vec![3.0, 0.0, 0.0, -1.0], 2), [-1.0, 3.0]);
        assert_eq!(eigenvalues(vec![7.0], 1), [7.0]);
    }

    /// The stack lists the derivative's vectors are made of read, iterate and compare as the `Vec`s they replace did: the
    /// entries in their order, to the bit, and only up to their length.
    #[test]
    fn a_short_list_holds_what_was_collected_in_order() {
        let values = [0.1, -0.0, f64::MIN_POSITIVE, 3.0e-310, 1.0 / 3.0];
        let list: Short<f64, 8> = values.iter().copied().collect();
        assert_eq!(list.len(), values.len());
        assert!(list.iter().zip(values).all(|(a, b)| a.to_bits() == b.to_bits()));
        assert_eq!(list.into_iter().map(f64::to_bits).collect::<Vec<_>>(), values.map(f64::to_bits));
        assert!(Short::<f64, 8>::default().is_empty());
    }

    /// A Jacobian with a NaN is not "perfectly conditioned" (0): infinite, as a singular one is; and diag(2, 1) has
    /// the singular values 2 and 1, condition 2; [[1, 2], [2, 4]] is singular.
    #[test]
    fn the_condition_number_of_a_nan_jacobian_is_infinite_and_of_a_plain_one_the_ratio_of_its_singular_values() {
        assert_eq!(condition_number(&[1.0, f64::NAN, 0.0, 1.0], 2, 2), f64::INFINITY);
        assert_eq!(condition_number(&[f64::NAN; 4], 2, 2), f64::INFINITY);
        assert!((condition_number(&[2.0, 0.0, 0.0, 1.0], 2, 2) - 2.0).abs() < 1e-12);
        assert_eq!(condition_number(&[1.0, 2.0, 2.0, 4.0], 2, 2), f64::INFINITY);
    }

    fn generalized_modes(m: &[f64], k: &[f64], c: impl Fn(usize, f64) -> f64, n: usize) -> Vec<sim_core::Mode> {
        generalized_shapes(m, k, c, n).into_iter().map(|(mode, _)| mode).collect()
    }

    /// Two joints on springs of 100 and 50 N m/rad with the mass matrix [[2, 0.5], [0.5, 1]] kg m^2: det(K - l M) =
    /// (100 - 2 l)(50 - l) - (0.5 l)^2 = 1.75 l^2 - 200 l + 5000 = 0, l = (200 -+ sqrt(5000)) / 3.5 = 36.939805 and
    /// 77.345910 (rad/s)^2, 0.967314 and 1.399712 Hz. Uncoupled (no 0.5), each joint alone: sqrt(k / J) / 2 pi, 1.125395
    /// Hz for both. A damper of 2 N m s/rad on the first joint alone damps the uncoupled first mode by c / (2 sqrt(k J))
    /// = 2 / (2 sqrt(200)) = 0.070711.
    #[test]
    fn held_joint_modes_are_the_hand_solved_eigenvalues() {
        let tau = std::f64::consts::TAU;
        let coupled = generalized_modes(&[2.0, 0.5, 0.5, 1.0], &[100.0, 50.0], |_, _| 0.0, 2);
        let mut hz: Vec<f64> = coupled.iter().map(|m| m.hz).collect();
        hz.sort_by(f64::total_cmp);
        let by_hand = [(200.0 - 5000f64.sqrt()) / 3.5, (200.0 + 5000f64.sqrt()) / 3.5].map(|l: f64| l.sqrt() / tau);
        assert!((hz[0] - 0.967314).abs() < 1e-6 && (hz[1] - 1.399712).abs() < 1e-6, "{hz:?}");
        assert!((hz[0] - by_hand[0]).abs() < 1e-12 && (hz[1] - by_hand[1]).abs() < 1e-12);
        let alone = generalized_modes(&[2.0, 0.0, 0.0, 1.0], &[100.0, 50.0], |r, _| [2.0, 0.0][r], 2);
        for m in &alone {
            assert!((m.hz - 1.125395).abs() < 1e-6, "{alone:?}");
        }
        assert!(alone.iter().any(|m| (m.damping - 0.070711).abs() < 1e-6), "{alone:?}");
    }

    /// The two joints above with a damper of 6 N m s/rad on the first and 0.5 on the second, C not proportional to M and
    /// K: each mode's damping ratio is that of its root of det(M l^2 + C l + K) = (2 l^2 + 6 l + 100)(l^2 + 0.5 l + 50) -
    /// (0.5 l^2)^2, found here by Newton's method from the undamped frequency (not through the companion matrix the code
    /// takes), -Re l / |l|; the frequencies stay the undamped ones to the bit. The two roots' -Re l add up to half the
    /// trace of M^-1 C, (1 x 6 + 2 x 0.5) / 1.75 / 2 = 2.0 (M^-1 = [[1, -0.5], [-0.5, 2]] / 1.75).
    #[test]
    fn coupled_modes_are_damped_as_the_damped_problems_roots() {
        type Cx = (f64, f64);
        let mul = |a: Cx, b: Cx| (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0);
        let add = |a: Cx, b: Cx| (a.0 + b.0, a.1 + b.1);
        let poly = |l: Cx, d: [f64; 3]| add(add(mul((d[0], 0.0), mul(l, l)), mul((d[1], 0.0), l)), (d[2], 0.0));
        let det = |l: Cx| {
            let off = mul((0.5, 0.0), mul(l, l));
            let a = mul(poly(l, [2.0, 6.0, 100.0]), poly(l, [1.0, 0.5, 50.0]));
            add(a, mul((-1.0, 0.0), mul(off, off)))
        };
        let root = |mut l: Cx| {
            for _ in 0..100 {
                let h = 1e-7 * l.0.hypot(l.1);
                let (f, g) = (det(l), add(det((l.0 + h, l.1)), mul((-1.0, 0.0), det(l))));
                let slope = (g.0 / h, g.1 / h);
                let n = slope.0 * slope.0 + slope.1 * slope.1;
                let step = ((f.0 * slope.0 + f.1 * slope.1) / n, (f.1 * slope.0 - f.0 * slope.1) / n);
                l = (l.0 - step.0, l.1 - step.1);
            }
            l
        };
        let (m, k, c) = ([2.0, 0.5, 0.5, 1.0], [100.0, 50.0], [6.0, 0.5]);
        let modes = generalized_modes(&m, &k, |r, _| c[r], 2);
        let undamped = generalized_modes(&m, &k, |_, _| 0.0, 2);
        let mut real_sum = 0.0;
        for (mode, plain) in modes.iter().zip(&undamped) {
            assert_eq!(mode.hz, plain.hz);
            let w = std::f64::consts::TAU * mode.hz;
            let l = root((-0.1 * w, w));
            assert!(det(l).0.hypot(det(l).1) < 1e-9, "{l:?}");
            let by_hand = -l.0 / l.0.hypot(l.1);
            assert!((mode.damping - by_hand).abs() < 1e-9, "{mode:?} against {by_hand}");
            real_sum -= l.0;
        }
        assert!((real_sum - 2.0).abs() < 1e-9, "{real_sum}");
    }

    /// K x = w^2 M x by hand for M = [[2, 1], [1, 2]], K = [[3, 0], [0, 3]]: det(K - l M) = (3 - 2 l)^2 - l^2 = 0 at
    /// l = 1 (K - M = [[1, -1], [-1, 1]], x = (1, 1) / sqrt 6: x^T M x = 6 / 6 = 1) and l = 3 (K - 3 M = -3 [[1, 1],
    /// [1, 1]], x = (1, -1) / sqrt 2: x^T M x = 2 / 2 = 1). A mass matrix that is not positive definite (a machine's
    /// used to give NaN) gives `None`.
    #[test]
    fn the_generalised_eigenpairs_are_the_hand_solved_ones_and_a_negative_mass_gives_none() {
        let mut pairs = generalized_eigen(&[2.0, 1.0, 1.0, 2.0], &[3.0, 0.0, 0.0, 3.0], 2).unwrap();
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (low, high) = (&pairs[0], &pairs[1]);
        assert!((low.0 - 1.0).abs() < 1e-12 && (high.0 - 3.0).abs() < 1e-12, "{pairs:?}");
        assert!(
            ((low.1[0] * 6f64.sqrt()).abs() - 1.0).abs() < 1e-12 && (low.1[0] - low.1[1]).abs() < 1e-12,
            "{pairs:?}"
        );
        assert!(
            ((high.1[0] * 2f64.sqrt()).abs() - 1.0).abs() < 1e-12 && (high.1[0] + high.1[1]).abs() < 1e-12,
            "{pairs:?}"
        );
        assert!(generalized_eigen(&[1.0, 2.0, 2.0, 1.0], &[1.0, 0.0, 0.0, 1.0], 2).is_none());
    }

    #[test]
    fn gaussian_elimination_solves_and_refuses_singular() {
        let x = solve(&[0.0, 2.0, 1.0, 1.0], &[4.0, 3.0]).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-12 && (x[1] - 2.0).abs() < 1e-12);
        assert!(solve(&[1.0, 2.0, 2.0, 4.0], &[1.0, 2.0]).is_none());
    }
}
