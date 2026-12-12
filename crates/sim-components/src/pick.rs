//! The pose a click in the 3D view means: the inverse of `Machine::scene_point` for a ray, not a point. A machine has
//! no inverse from the scene to its axes (`Machine::inverse` goes from a tool pose to its motors), and a click gives a
//! line of sight, not a place. So the pose is found by damped least squares on `scene_point` itself, which needs no
//! code per machine: a machine with two axes in a plane lands where the ray meets its plane, one with
//! three on the ray at the depth of where the tool is now, and an axis that does not move the
//! scene point (a yaw) stays where it was.

use sim_core::Machine;

/// How far the pose's scene point may be from the ray, m, for the click to count as having hit it.
const REACH: f64 = 1e-3;
/// The weight of the depth term against the two that keep the point on the ray: small, so that it decides only
/// where the ray leaves a choice.
const DEPTH: f64 = 1e-3;
const STEP: f64 = 1e-6;
const ITERATIONS: usize = 80;

/// Why a click gave no pose.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    /// The machine does not map its axes into the scene (`Machine::scene_point` is `None`).
    NoMapping,
    /// No pose within the axes' limits puts the tool on the line the click looked along.
    OutOfReach,
}

impl Refusal {
    /// The i18n key of the message.
    pub fn key(self) -> &'static str {
        match self {
            Refusal::NoMapping => "error-pick-no-mapping",
            Refusal::OutOfReach => "error-pick-out-of-reach",
        }
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let n = dot(a, a).sqrt();
    [a[0] / n, a[1] / n, a[2] / n]
}

/// Solves `a x = b` (n by n, row by row) by elimination with partial pivoting; `None` where `a` is singular.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let pivot = (col..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..n {
            let f = a[row][col] / a[col][col];
            for k in col..n {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let tail: f64 = (row + 1..n).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - tail) / a[row][row];
    }
    Some(x)
}

/// The pose, within the axes' limits, whose scene point lies on the ray from `origin` along `direction` (scene
/// coordinates), found from `seed`. Where the ray leaves a choice (a machine whose tool reaches a volume) the pose is
/// the one whose scene point is at the depth along the ray that the seed's is. `Err(OutOfReach)` where the nearest
/// pose stays further than a millimetre from the ray: no pose is made up.
pub fn pose_on_ray(
    machine: &dyn Machine,
    origin: [f64; 3],
    direction: [f64; 3],
    seed: &[f64],
) -> Result<Vec<f64>, Refusal> {
    let n = seed.len();
    let along = unit(direction);
    // Two directions across the ray.
    let helper = if along[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let across = [unit(cross(along, helper)), unit(cross(along, unit(cross(along, helper))))];
    let at = |pose: &[f64]| machine.scene_point(pose);
    let depth_of = |p: [f64; 3]| dot(sub(p, origin), along);
    let wanted = depth_of(at(seed).ok_or(Refusal::NoMapping)?);
    let residual = |pose: &[f64]| -> Option<[f64; 3]> {
        let rel = sub(at(pose)?, origin);
        Some([dot(rel, across[0]), dot(rel, across[1]), DEPTH * (dot(rel, along) - wanted)])
    };
    let axes = machine.axes();
    let clamp = |pose: &mut [f64]| {
        for (p, axis) in pose.iter_mut().zip(axes.iter()) {
            if axis.min.is_finite() && axis.max.is_finite() {
                *p = p.clamp(axis.min, axis.max);
            }
        }
    };
    let cost = |r: [f64; 3]| dot(r, r);
    let mut pose = seed.to_vec();
    clamp(&mut pose);
    let mut r = residual(&pose).ok_or(Refusal::NoMapping)?;
    let mut damping = 1e-3;
    for _ in 0..ITERATIONS {
        // The Jacobian by forward differences (one unit of an axis is a metre or a radian: STEP is both small).
        let mut jacobian = vec![[0.0; 3]; n];
        for (i, column) in jacobian.iter_mut().enumerate() {
            let mut moved = pose.clone();
            moved[i] += STEP;
            let r2 = residual(&moved).ok_or(Refusal::NoMapping)?;
            *column = [(r2[0] - r[0]) / STEP, (r2[1] - r[1]) / STEP, (r2[2] - r[2]) / STEP];
        }
        // (JᵀJ + damping I) step = -Jᵀ r; an axis that moves nothing has a zero column and stays.
        let gram: Vec<Vec<f64>> = (0..n)
            .map(|i| (0..n).map(|j| dot(jacobian[i], jacobian[j]) + if i == j { damping } else { 0.0 }).collect())
            .collect();
        let rhs: Vec<f64> = (0..n).map(|i| -dot(jacobian[i], r)).collect();
        let Some(step) = solve(gram, rhs) else { break };
        let mut tried: Vec<f64> = pose.iter().zip(&step).map(|(p, s)| p + s).collect();
        clamp(&mut tried);
        match residual(&tried) {
            Some(r2) if cost(r2) < cost(r) => {
                let done = pose.iter().zip(&tried).all(|(a, b)| (a - b).abs() < 1e-12);
                (pose, r, damping) = (tried, r2, (damping * 0.3).max(1e-12));
                if done {
                    break;
                }
            }
            _ => damping *= 10.0,
        }
        if damping > 1e12 {
            break;
        }
    }
    // The distance from the ray alone: the depth term is a preference, not a reach.
    if (r[0] * r[0] + r[1] * r[1]).sqrt() <= REACH { Ok(pose) } else { Err(Refusal::OutOfReach) }
}
