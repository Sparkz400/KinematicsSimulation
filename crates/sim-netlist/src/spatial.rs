//! Delta picker D3 (Clavel): three motor-driven arms at 120 degrees on a base, each carrying a parallelogram of two
//! forearms down to a platform that stays level. The tool is the platform's centre, x, y, z.
//!
//! Kinematics per leg i at azimuth phi_i, with e = base radius - platform radius (the platform's offset folded into the
//! base, as the platform never turns), the arm angle theta_i (0 horizontal, positive down), upper arm L_a, forearm L_b:
//!
//! ```text
//! elbow     c_i = R_z(phi_i) (e + L_a cos theta, 0, -L_a sin theta)
//! constraint |p - c_i|^2 = L_b^2
//! inverse   A cos theta + B sin theta + C = 0, A = -2 L_a (x' - e), B = 2 L_a z, C = (x' - e)^2 + y'^2 + z^2 + L_a^2 - L_b^2
//!           theta = 2 atan((-B - sqrt(A^2 + B^2 - C^2)) / (C - A))     (elbow out; (x', y', z) = R_z(-phi_i) p)
//! forward   p = the lower of the two points at L_b from all three elbows (trilateration)
//! Jacobian  J_x p' = J_q theta', J_x rows u_i = p - c_i, J_q = diag(u_i . dc_i/dtheta_i); p' = J theta', J = J_x^-1 J_q
//!           J_x p'' = J_q theta'' + w, w_i = theta_i'^2 (u_i . c_i'') - |p' - c_i' theta_i'|^2
//! ```
//!
//! Dynamics (Codourey 1998 as used by Olsson 2009): the forearms' rotational inertia is left out and each forearm pair's
//! mass m_fb split, a share r at the elbow (it turns with the arm) and 1 - r at the platform. Then the machine is three
//! arms about their joints plus a point mass at the platform, m_nt = platform + payload + 3 (1 - r) m_fb, and by virtual
//! work
//!
//! ```text
//! M(theta) theta'' = tau_gear + Q_g - m_nt J^T J_x^-1 w + tau_joint,   M = I_b 1 + m_nt J^T J
//! I_b = I_arm + L_a^2 (m_elbow + r m_fb),   Q_g,i = g m_LG cos theta_i - m_nt g J_zi,   m_LG = m_arm l_cg + L_a (m_elbow + r m_fb)
//! ```
//!
//! exact for that model: the platform's kinetic energy m_nt |J theta'|^2 / 2 is what M holds, and the velocity term is the
//! platform's m_nt J'theta' through J^T.
//!
//! With effects.forearm_inertia each forearm pair is a rigid slender rod instead (the two rods of a pair move alike, the
//! platform never turning): its kinetic energy (m/6)(|c'|^2 + c'.p' + |p'|^2) is exactly that of m/6 at each end and
//! 2m/3 at its middle, so the rod is m_fb/6 at the elbow, m_fb/6 at the platform and 2 m_fb/3 at its middle
//! (c_i + p)/2, whose Jacobian J_m,i = (J + dc_i/dtheta e_i^T)/2 adds m_mid J_m^T J_m to M, its acceleration at no
//! arm acceleration (J_x^-1 w + c_i'' theta_i'^2)/2 the velocity term and its weight to Q_g. The spin of a rod about its
//! own axis is left out.
//!
//! With effects.link_elasticity each upper arm bends (in the plane it turns in): the elbow turns by delta_i against the
//! arm's root, on a spring k_b = 3 E I / L_a (a cantilever's tip deflection as a turn about the shoulder) with a damper.
//! The arm's tube stays with the root (I_arm, m_arm l_cg), the elbow and all beyond move with the elbow angle
//! theta + delta: I_arm theta'' = tau_gear + g m_arm l_cg cos theta + k_b delta + c_b delta' + tau_joint, and the rest of
//! the machine as above at the elbow angles with the spring's -k_b delta - c_b delta' in place of the gearbox.
//! With effects.arm_tube_inertia as well the tube bends in the static shape of a cantilever under a tip load,
//! psi = (3 xi^2 - xi^3) / 2 (psi(L_a) = 1), the mode consistent with k_b (Rayleigh; `beam::STATIC_SHAPE_MASS`): the tube is as
//! much of the arm's mass as its inertia allows a uniform tube, m = min(m_arm, 3 I_arm / L_a^2), the rest a hub on the
//! shoulder's axis. Its kinetic energy, its sections at s theta' + psi(s) L_a delta', is
//! m L_a^2 (theta'^2 / 3 + 2 int(xi psi) theta' delta' + int(psi^2) delta'^2) / 2, int(xi psi) = 11/40,
//! int(psi^2) = 33/140: in theta and e = theta + delta, I_r theta'^2 / 2 + B theta' e' + 33/280 m L_a^2 e'^2 with
//! B = (11/40 - 33/140) m L_a^2 and I_r = I_arm - 33/140 m L_a^2 - 2 B; 3/8 m L_a of its first moment (int psi) moves to
//! the elbow. The joints' equation takes the elbows' solved, (I_r - B^2 (M_d^-1)_ee) theta'' = f_r - B (M_d^-1 f_d)_e
//! (`joint_load`), then M_d q'' = f_d - B theta'' on the elbows' rows (`bend_rates`). Out of its plane 33/140 of the
//! tube's mass moves with the elbow's move y, and the elbow block turns with the tube's tip slope 3/2 y / L_a.
//! Each joint is a `RotaryJoint` (gearbox with stiffness, backlash and
//! efficiency, motor with friction, ripple and brake, joint friction, stops). Elastic (effects.joint_elasticity) the
//! rotors are states of their own behind the gearboxes' springs; rigid, each rotor turns with its arm times the ratio and
//! its inertia counts at the arm times the ratio squared, the gearbox losing its efficiency on what passes through it.

use crate::linkage::{Arms, LinkageNode, Numbers};
use crate::netlist::Netlist;
use sim_components::joint::RotaryJoint;
use sim_components::lengths::Lengths;
use sim_components::mech::{GearTorque, ShaftFriction, ThermalFeedback};
use sim_core::{
    Arrow, AxisInfo, Config, ConfigError, ENERGY_PARTS, LOSS_PREFIX, Label, Machine, Mode, MotorInfo, Part, Scene,
    Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};

mod broken;

const G: f64 = 9.80665;

pub type V3 = [f64; 3];
pub type M3 = [[f64; 3]; 3];
/// Mass matrix, velocity term and gravity in N coordinates.
type Load<const N: usize> = ([[f64; N]; N], [f64; N], [f64; N]);

/// A point mass m into `load`: its Jacobian jm (3 x N), its acceleration am at no acceleration of the coordinates, its
/// weight down z at g.
fn add_point<const N: usize>(load: &mut Load<N>, m: f64, jm: &[[f64; N]; 3], am: V3, g: f64) {
    for r in 0..N {
        for c in 0..N {
            load.0[r][c] += m * (0..3).map(|k| jm[k][r] * jm[k][c]).sum::<f64>();
        }
        load.1[r] += m * (0..3).map(|k| jm[k][r] * am[k]).sum::<f64>();
        load.2[r] -= m * g * jm[2][r];
    }
}

pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

pub fn mul(m: &M3, v: V3) -> V3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

pub fn transpose(m: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

pub use sim_components::chain::inverse3 as inverse;

/// The 2-norm condition number of a 3 x 3 matrix: the square root of the largest over the smallest eigenvalue of
/// J^T J, by the closed form for a symmetric 3 x 3 (trigonometric solution of the characteristic cubic).
pub fn condition_number(j: &M3) -> f64 {
    let jt = transpose(j);
    let a: M3 = std::array::from_fn(|r| std::array::from_fn(|c| dot(jt[r], jt[c])));
    let q = (a[0][0] + a[1][1] + a[2][2]) / 3.0;
    let p1 = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
    let p2 = (0..3).map(|i| (a[i][i] - q).powi(2)).sum::<f64>() + 2.0 * p1;
    let p = (p2 / 6.0).sqrt();
    if p < 1e-15 * q.abs() {
        return 1.0;
    }
    let b: M3 = std::array::from_fn(|r| std::array::from_fn(|c| (a[r][c] - if r == c { q } else { 0.0 }) / p));
    let half_det = (dot(b[0], cross(b[1], b[2])) / 2.0).clamp(-1.0, 1.0);
    let phi = half_det.acos() / 3.0;
    let (largest, smallest) = (q + 2.0 * p * phi.cos(), q + 2.0 * p * (phi + 2.0 * std::f64::consts::PI / 3.0).cos());
    if smallest <= 0.0 { f64::INFINITY } else { (largest / smallest).sqrt() }
}

/// The leg geometry and the kinematics, apart from masses and drives.
#[derive(Debug, Clone)]
pub struct Legs {
    /// Base radius less platform radius, upper arm, forearm.
    pub e: f64,
    pub la: f64,
    pub lb: f64,
    /// cos and sin of the legs' azimuths, 0, 120 and 240 degrees.
    pub azimuth: [(f64, f64); 3],
    /// What each upper arm is too long by (`sim_components::lengths`), m.
    longer: V3,
}

impl Legs {
    pub fn new(e: f64, la: f64, lb: f64) -> Self {
        let azimuth = [0.0f64, 120.0, 240.0].map(|deg| (deg.to_radians().cos(), deg.to_radians().sin()));
        Self { e, la, lb, azimuth, longer: [0.0; 3] }
    }

    /// A vector in leg i's frame turned into the base frame (R_z(phi_i) v), and back.
    fn to_base(&self, i: usize, v: V3) -> V3 {
        let (c, s) = self.azimuth[i];
        [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]
    }
    fn to_leg(&self, i: usize, v: V3) -> V3 {
        let (c, s) = self.azimuth[i];
        [c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]]
    }

    /// The elbow of leg i at arm angle t, and its first and second derivative by t.
    pub fn elbow(&self, i: usize, t: f64) -> [V3; 3] {
        let (s, c) = t.sin_cos();
        let la = self.la + self.longer[i];
        [
            self.to_base(i, [self.e + la * c, 0.0, -la * s]),
            self.to_base(i, [-la * s, 0.0, -la * c]),
            self.to_base(i, [-la * c, 0.0, la * s]),
        ]
    }

    /// The direction of leg i's elbow axis: the rods of a pair are apart along it, and the upper arm bends out of the
    /// plane it turns in along it.
    pub fn tangent(&self, i: usize) -> V3 {
        self.to_base(i, [0.0, 1.0, 0.0])
    }

    /// The elbows at arm angles t, each moved by y_i along its tangent (the arms bent out of their planes).
    pub fn elbows_moved(&self, t: V3, y: V3) -> [V3; 3] {
        std::array::from_fn(|i| {
            let (c, tg) = (self.elbow(i, t[i])[0], self.tangent(i));
            std::array::from_fn(|k| c[k] + y[i] * tg[k])
        })
    }

    /// Arm angles for a platform position, elbows out; `None` out of reach.
    pub fn inverse(&self, p: V3) -> Option<V3> {
        self.inverse_moved(p, [0.0; 3])
    }

    /// `inverse` with the elbows moved by y along their tangents: in the leg's frame the platform is y_i nearer.
    pub fn inverse_moved(&self, p: V3, moved: V3) -> Option<V3> {
        let mut out = [0.0; 3];
        for (i, t) in out.iter_mut().enumerate() {
            let [x, y, z] = self.to_leg(i, p);
            let (y, la) = (y - moved[i], self.la + self.longer[i]);
            let (a, b, c) = (
                -2.0 * la * (x - self.e),
                2.0 * la * z,
                (x - self.e).powi(2) + y * y + z * z + la * la - self.lb * self.lb,
            );
            let d = a * a + b * b - c * c;
            if !(d >= 0.0) {
                return None;
            }
            // a cos t + b sin t + c = 0 by the half angle u = tan(t / 2): (c - a) u^2 + 2 b u + (a + c) = 0, the root
            // (-b - sqrt d) / (c - a) = (a + c) / (sqrt d - b). Below the base (b = 2 L_a z < 0) the second form stays
            // finite where c = a, at which the first divided by zero (motor 2 at 0 rad at (-0.15, -0.0866, -0.9)).
            let s = d.sqrt();
            *t = if b <= 0.0 { 2.0 * (a + c).atan2(s - b) } else { 2.0 * ((-b - s) / (c - a)).atan() };
        }
        Some(out)
    }

    /// The platform position for arm angles: the lower point at a forearm's length from all three elbows. `None` where
    /// the legs cannot be assembled.
    pub fn forward(&self, t: V3) -> Option<V3> {
        self.forward_moved(t, [0.0; 3])
    }

    /// `forward` with the elbows moved by y along their tangents.
    pub fn forward_moved(&self, t: V3, y: V3) -> Option<V3> {
        sim_components::chain::lower_of_three_spheres(self.elbows_moved(t, y), self.lb, false)
    }

    /// J_x (rows: the forearm vectors u_i = p - c_i), the diagonal of J_q (u_i . dc_i/dt) and that of the elbows'
    /// moves (u_i . tangent_i), with the elbows moved by y.
    fn constraint(&self, t: V3, y: V3, p: V3) -> (M3, V3, V3) {
        let jx = self.elbows_moved(t, y).map(|c| sub(p, c));
        (jx, [0, 1, 2].map(|i| dot(jx[i], self.elbow(i, t[i])[1])), [0, 1, 2].map(|i| dot(jx[i], self.tangent(i))))
    }

    /// The Jacobian J[i][j] = dp_i / dtheta_j at arm angles t and platform position p; `None` at a direct singularity.
    pub fn jacobian(&self, t: V3, p: V3) -> Option<M3> {
        self.jacobians(t, [0.0; 3], p).map(|(j, _)| j)
    }

    /// The platform's Jacobians by the arm angles and by the elbows' moves y along their tangents, with the elbows
    /// moved by y: J_x^-1 J_q and J_x^-1 diag(u_i . tangent_i).
    pub fn jacobians(&self, t: V3, y: V3, p: V3) -> Option<(M3, M3)> {
        let (jx, jq, jy) = self.constraint(t, y, p);
        let inv = inverse(&jx)?;
        let scaled = |d: V3| -> M3 { std::array::from_fn(|i| std::array::from_fn(|j| inv[i][j] * d[j])) };
        Some((scaled(jq), scaled(jy)))
    }

    /// J' theta' = J_x^-1 w: the platform's acceleration at arm speeds `w_t` and no arm acceleration.
    pub fn velocity_term(&self, t: V3, p: V3, wt: V3, pv: V3) -> Option<V3> {
        self.velocity_term_moved(t, [0.0; 3], p, wt, [0.0; 3], pv)
    }

    /// `velocity_term` with the elbows moved by y and moving at yv along their tangents, which stay as they are:
    /// w_i = theta_i'^2 (u_i . c_i'') - |p' - c_i'|^2 with c_i' = dc_i/dtheta theta_i' + tangent_i y_i'.
    pub fn velocity_term_moved(&self, t: V3, y: V3, p: V3, wt: V3, yv: V3, pv: V3) -> Option<V3> {
        let (jx, ..) = self.constraint(t, y, p);
        let inv = inverse(&jx)?;
        let w: V3 = std::array::from_fn(|i| {
            let ([_, d1, d2], tg) = (self.elbow(i, t[i]), self.tangent(i));
            let rel: V3 = std::array::from_fn(|k| pv[k] - d1[k] * wt[i] - tg[k] * yv[i]);
            wt[i] * wt[i] * dot(jx[i], d2) - dot(rel, rel)
        });
        Some(mul(&inv, w))
    }

    /// The two rods of leg i's forearm pair, elbow end to platform end, at elbow angle t and platform position p, as
    /// drawn: `spacing` apart along the elbow's axis, their ends at the base radius (the legs' elbow is at e, `r` the
    /// platform radius added back) and at the platform's rim; the elbow moved by y along its axis (the arm bent out of
    /// its plane).
    pub fn rods(&self, i: usize, t: f64, y: f64, p: V3, r: f64, spacing: f64) -> [(V3, V3); 2] {
        let (c, sn) = self.azimuth[i];
        let (at, tg) = (self.elbow(i, t)[0], self.tangent(i));
        let elbow: V3 = std::array::from_fn(|k| at[k] + y * tg[k]);
        let half = [-0.5 * spacing * sn, 0.5 * spacing * c, 0.0];
        let (arm_end, platform_end) =
            ([elbow[0] + r * c, elbow[1] + r * sn, elbow[2]], [p[0] + r * c, p[1] + r * sn, p[2]]);
        [-1.0, 1.0].map(|side| {
            (
                std::array::from_fn(|k| arm_end[k] + side * half[k]),
                std::array::from_fn(|k| platform_end[k] + side * half[k]),
            )
        })
    }
}

/// The spring that stands for no spring where a sheared drive train leaves an arm free, N m/rad (against the gearboxes' 1e3 to 1e5): its
/// mode is the arm's rigid-body motion (w^2 about 1e-3, 5e-3 Hz).
const FREE_ARM_STIFFNESS: f64 = 1e-3;

/// The arms' modes with the motors held (by their position loops): per arm the gearbox's spring k_g from the motor to
/// the arm's root (inertia `root`, joined to its elbow by the tube's `coupling` B; `k_gear` one per arm, each arm's own
/// gearbox), the bending spring k_b from the root to the elbow, and the rest of the machine as
/// the mass matrix `distal` in the elbow angles and, where it is 6 x 6, the elbows' moves out of the arms' planes, each
/// on its lateral spring k_l. `None` for a rigid spring (infinite stiffness: the two ends one body). The coordinates
/// are (roots, elbow angles, elbow moves), the flexibility per arm K^-1 = [[1/k_g, 1/k_g], [1/k_g, 1/k_g + 1/k_b]]
/// (root, elbow) and 1/k_l; with M = L L^T (Cholesky) the eigenvalues mu = 1/w^2 of the symmetric L^T K^-1 L, by
/// Jacobi rotations, the shape v = K^-1 L z / mu. A rigid connection has mu = 0 and is no mode. Gravity's stiffness
/// (some N m/rad against 1e4) and the stops are left out. Returns w^2 and the shape per mode, lowest first.
pub fn arm_modes(
    (root, coupling): (f64, f64),
    distal: &[Vec<f64>],
    k_gear: Option<[f64; 3]>,
    k_bend: Option<f64>,
    k_lateral: Option<f64>,
) -> Vec<(f64, Vec<f64>)> {
    let flex = |k: Option<f64>| k.map_or(0.0, |k| 1.0 / k);
    let (fb, fl) = (flex(k_bend), flex(k_lateral));
    let n = 3 + distal.len();
    let (mut m, mut f) = (vec![vec![0.0; n]; n], vec![vec![0.0; n]; n]);
    for i in 0..3 {
        m[i][i] = root;
        if n > 3 {
            (m[i][3 + i], m[3 + i][i]) = (coupling, coupling);
        }
        let fg = k_gear.map_or(0.0, |k| 1.0 / k[i]);
        (f[i][i], f[i][3 + i], f[3 + i][i], f[3 + i][3 + i]) = (fg, fg, fg, fg + fb);
        if n == 9 {
            f[6 + i][6 + i] = fl;
        }
    }
    for (r, row) in distal.iter().enumerate() {
        m[3 + r][3..].copy_from_slice(row);
    }
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let s = m[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            l[i][j] = if i == j { s.max(0.0).sqrt() } else { s / l[j][j] };
        }
    }
    let times = |a: &[Vec<f64>], b: &[Vec<f64>]| -> Vec<Vec<f64>> {
        (0..n).map(|r| (0..n).map(|c| (0..n).map(|k| a[r][k] * b[k][c]).sum()).collect()).collect()
    };
    let lt: Vec<Vec<f64>> = (0..n).map(|r| (0..n).map(|c| l[c][r]).collect()).collect();
    let fl_ = times(&f, &l);
    let (mu, z) = sim_components::chain::eigen(times(&lt, &fl_).concat(), n);
    let largest = mu.iter().fold(0f64, |a, b| a.max(*b));
    let mut out: Vec<(f64, Vec<f64>)> = (0..n)
        .filter(|&k| mu[k] > 1e-9 * largest)
        .map(|k| (1.0 / mu[k], (0..n).map(|r| (0..n).map(|c| fl_[r][c] * z[c * n + k]).sum::<f64>() / mu[k]).collect()))
        .collect();
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out
}

/// A force on the platform against its motion along the line from a fixed point to a point on the platform: the
/// sliding friction of a telescopic shaft hung from `pivot` and joined to the platform at `offset` from its centre (the
/// fourth axis of a four-axis delta built on this crate). The D3 itself has none.
#[derive(Debug, Clone)]
pub struct PlatformDrag {
    pub pivot: [f64; 3],
    pub offset: [f64; 3],
    /// Along the line, N, against the rate at which the line lengthens.
    pub friction: ShaftFriction,
}

impl PlatformDrag {
    /// The unit vector from the pivot to the platform's joint, with the platform's centre at p.
    pub fn direction(&self, p: [f64; 3]) -> [f64; 3] {
        let d: V3 = std::array::from_fn(|k| p[k] + self.offset[k] - self.pivot[k]);
        let l = norm(d);
        d.map(|v| v / l)
    }

    /// The force on the platform at p moving at v: -f(L') u, with u the line's direction and L' = u . v its rate.
    pub fn force(&self, p: [f64; 3], v: [f64; 3]) -> [f64; 3] {
        let u = self.direction(p);
        let f = self.friction.torque(dot(u, v));
        u.map(|c| -f * c)
    }
}

/// The upper arms' bending (effects.link_elasticity): in the plane an arm turns in, a turn of the elbow against the
/// root, N m/rad and N m s/rad; out of it, a move of the elbow along its axis, N/m and N s/m.
#[derive(Debug, Clone, Copy)]
struct Bending {
    k: f64,
    c: f64,
    k_lateral: f64,
    c_lateral: f64,
}

pub struct Delta {
    legs: Legs,
    lengths: Lengths<3>,
    /// `PlatformDrag`, set by a machine built on this one; `None` on the D3.
    drag: Option<PlatformDrag>,
    /// The geometry as configured, for the scene: base and platform radius, the rods' spacing.
    base_radius: f64,
    platform_radius: f64,
    rod_spacing: f64,
    elastic: bool,
    g: f64,
    /// I_b without the rotor and m_LG, each split into the arm's tube (root, about the joint) and what sits at the
    /// elbow (tip); the mass at each forearm's middle (effects.forearm_inertia, else 0); platform mass without and with
    /// payload (forearm share included).
    root_inertia: f64,
    root_moment: f64,
    tip_inertia: f64,
    tip_moment: f64,
    m_rod_middle: f64,
    /// Per leg, the forearm weight that the lumped inertia split puts at the elbow beyond the half a rod's weight has
    /// there ((share - 1/2) m_fb; 0 with the rods): the weight takes it from the elbow to the platform (`load_n`).
    weight_shift: f64,
    /// Each forearm pair's mass and the share of it the inertia puts at the elbow (a sixth with the rods), for the
    /// frame momentum (the rods' own, `frame_momentum`).
    m_forearms: f64,
    forearm_share: f64,
    /// The mass at each elbow (elbow block and the forearms' share), which moves with an arm's bend out of its plane.
    /// What moves with an arm's bend out of its plane, at the elbow: the elbow block and the forearms' share, with
    /// effects.arm_tube_inertia the tube's own share and the elbow block's twist too.
    m_lateral: f64,
    /// What sits at the elbow as a point (the elbow block and the forearms' share), and with effects.arm_tube_inertia the
    /// tube's mass and the elbow block's twist inertia (both 0 without it): the frame momentum takes them apart.
    m_elbow: f64,
    tube_mass: f64,
    twist_inertia: f64,
    /// B, the tube's inertia that joins each root to its elbow (effects.arm_tube_inertia, else 0), kg m^2.
    tube_coupling: f64,
    /// The spin inertia of a forearm pair, both rods about their own axes (effects.forearm_inertia, else 0), kg m^2.
    rod_spin: f64,
    /// effects.link_elasticity: the upper arms' bending.
    bending: Option<Bending>,
    m_platform: f64,
    m_payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    brake_engaged: bool,
    /// An obstacle's push on the platform (`Machine::set_tool_force`), along x, y and z, N; held until changed.
    tool_push: V3,
    joints: [RotaryJoint; 3],
    thermal: Option<ThermalFeedback>,
    /// The working range: radius, top, bottom sphere's centre height and radius; the condition number refused above.
    radius: f64,
    top: f64,
    sphere: (f64, f64),
    max_condition: f64,
    axes: [AxisInfo; 3],
    motors: [MotorInfo; 3],
    /// The gearbox nodes' ids, for their warmth.
    gearbox_ids: [&'static str; 3],
    /// `Machine::setpoint_slack`, worked out once (`rest_sag`).
    rest_slack: f64,
    /// A fault (`set_fault`): the drive trains that have sheared, whose gearbox passes no torque either way. Elastic model.
    sheared: [bool; 3],
    /// A broken rod's or arm's model (`broken`), where the config asks for one.
    broken: Option<broken::Broken>,
    /// An upper arm's mass, the distance of its centre from the joint and its inertia about the joint, as configured.
    upper_arm: [f64; 3],
}

// Elastic state: [theta 1..3, omega 1..3, rotor angle 1..3, rotor speed 1..3, brake 1..3].
const N_ELASTIC: usize = 15;
// Rigid state: [theta 1..3, omega 1..3, brake 1..3].
const N_RIGID: usize = 9;

/// The losses of one moment: per joint its friction, its motor's friction with the brake, its gearbox; the stops and
/// what the ripple gives off; the arms' bending damping (effects.link_elasticity); and per joint the gearbox loss as a
/// torque at the rotor.
struct Losses {
    powers: [f64; 12],
    gear_at_rotor: V3,
}

impl Delta {
    /// The machine as it stands: the base plate, per arm its motor lying along the arm's axis with the hub it swings, the arm
    /// bent from its root to its elbow, the rods between their ball joints, and the platform with what it carries. The motors'
    /// cables go up over the base, the vacuum hose along the first arm to the platform.
    fn draw(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, Motor, mix};
        let ((root, _), (t, _), (y, _)) = (self.arms(s), self.elbows(s), self.lateral(s));
        let (rotor, rotor_speed) = self.rotors(s);
        let (p, _) = self.platform(s);
        let rods = self.rod_lines(s);
        out.parts.clear();
        out.labels.clear();
        let up = [0.0, 0.0, 1.0];
        let plate = Shape::Box { size: [2.4 * self.base_radius, 2.4 * self.base_radius, 0.04] };
        out.parts.push(Part::new("base", plate, [0.0, 0.0, 0.1], [0.62, 0.64, 0.68]));
        let ball = |at: V3, tangent: V3| {
            let shape = Shape::Cylinder { radius: ROD_WIDTH, length: 1.6 * ROD_WIDTH };
            Part::new("ball-joint", shape, at, [0.7, 0.7, 0.74]).facing(draw::facing(tangent, up)).seen()
        };
        for k in 0..3 {
            let (c, sn) = self.legs.azimuth[k];
            let tangent = self.legs.tangent(k);
            let (shoulder, arm_end) = self.arm_line(k, t, y);
            let straight = self.arm_line(k, root, [0.0; 3]).1;
            let at = |r: f64, z: f64| [r * c, r * sn, z];
            // A positive arm angle lowers the arm: right-handed about its tangent.
            let color = [0.9, 0.45, 0.1];
            let motor = Motor {
                size: [0.07, 0.11, 0.07],
                gearbox: Some([0.035, 0.05]),
                rotor: rotor[k],
                reversed: false,
                color,
            };
            let plug = draw::swing_drive(&mut out.parts, shoulder, tangent, up, 1.2 * ARM_WIDTH, 0.08, motor);
            // Up through the plate and round its middle, where a fourth motor may stand, to a box on it.
            let mut way = plug.to_vec();
            way.extend(draw::led_round(at(0.75 * self.base_radius, 0.13), self.cable_box()));
            draw::motor_cable(&mut out.parts, &way);
            let bent = draw::bent_bar(shoulder, straight, arm_end, if self.bending.is_some() { 6 } else { 1 });
            draw::line(&mut out.parts, "arm", &bent, ARM_WIDTH, [0.2, 0.22, 0.26]);
            let pair = &rods[2 * k..2 * k + 2];
            // The axle at the elbow that carries the two rods of the forearm pair, apart along it (tangential to the base).
            if pair.iter().any(|r| r.is_some()) {
                let axle = Shape::Cylinder { radius: 0.6 * ROD_WIDTH, length: self.rod_spacing };
                let rot = draw::facing(tangent, up);
                out.parts.push(Part::new("elbow-axle", axle, arm_end, [0.7, 0.7, 0.74]).facing(rot).seen());
            }
            for [from, to] in pair.iter().flatten().copied() {
                out.parts.push(Part::new("forearm", Shape::Segment { to, width: ROD_WIDTH }, from, [0.15, 0.15, 0.15]));
                out.parts.extend([ball(from, tangent), ball(to, tangent)]);
            }
            out.labels.push(Label {
                pos: at(1.25 * self.base_radius, 0.2),
                owner_key: self.motors[k].key,
                value: rotor_speed[k] * 60.0 / std::f64::consts::TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        match self.loose_pose(s) {
            Some(pose) => self.loose_parts(&pose, &mut out.parts),
            None => {
                out.parts.extend(self.on_platform(p));
                if let (Some([top, foot]), true) = (rods[0], self.payload_share > 0.0 && self.m_payload > 0.0) {
                    let (c, sn) = self.legs.azimuth[0];
                    let side = |at: V3, by: f64| draw::add(at, [-by * c, -by * sn, 0.5 * by]);
                    let (shoulder, end) = self.arm_line(0, t, y);
                    let way = [
                        [0.4 * self.base_radius * c, 0.4 * self.base_radius * sn, 0.08],
                        side(mix(shoulder, end, 0.3), 0.05),
                        side(end, 0.05),
                        side(mix(top, foot, 0.5), 0.04),
                        [p[0], p[1], p[2] + 0.06],
                        [p[0], p[1], p[2] + 0.015],
                    ];
                    draw::hose(&mut out.parts, &way);
                }
            }
        }
        out.tool = Some(p);
        out.labels.push(Label {
            pos: [p[0], p[1], p[2] - 0.15],
            owner_key: self.axes[2].key,
            value: p[2],
            unit_key: "unit-m",
            decimals: 3,
        });
    }

    /// The platform at `p` and the payload under it, as `scene` draws them.
    fn on_platform(&self, p: [f64; 3]) -> Vec<Part> {
        let size = 2.4 * self.platform_radius.max(0.03);
        let mut parts = vec![Part::new("platform", Shape::Box { size: [size, size, 0.03] }, p, [0.55, 0.55, 0.6])];
        if self.payload_share > 0.0 && self.m_payload > 0.0 {
            let load = Shape::Box { size: [0.1, 0.1, 0.08] };
            let load = Part::new("payload", load, [p[0], p[1], p[2] - 0.06], [0.2, 0.7, 0.3]);
            sim_core::draw::gripper(&mut parts, [p[0], p[1], p[2] - 0.015], &load, 0.04);
            parts.push(load);
        }
        parts
    }

    /// Whether a rod or an arm has broken and the platform hangs on the others.
    pub fn is_loose(&self, s: &[f64]) -> bool {
        self.loose_pose(s).is_some()
    }

    /// The height of the floor that what breaks off falls to: under the platform and its payload at its lowest.
    fn ground(&self) -> f64 {
        sim_core::scene::lowest(&self.on_platform([0.0, 0.0, self.axes[2].min]))
    }

    /// Where the motors' cables end: on the plate, between the first two arms.
    pub fn cable_box(&self) -> V3 {
        let ((c, sn), r) = (self.legs.azimuth[0], 0.9 * self.base_radius);
        let (sin, cos) = (std::f64::consts::PI / 3.0).sin_cos();
        [r * (c * cos - sn * sin), r * (sn * cos + c * sin), 0.13]
    }

    /// Upper arm k from its shoulder to its end, as `scene` draws it: the legs' elbow is at e, the arm's end at the base
    /// radius (the platform's radius added back), moved by y out of the arm's plane.
    pub fn arm(&self, k: usize, t: V3, y: V3) -> (V3, V3) {
        let (c, sn) = self.legs.azimuth[k];
        let elbow = self.legs.elbows_moved(t, y)[k];
        (
            [self.base_radius * c, self.base_radius * sn, 0.0],
            [elbow[0] + self.platform_radius * c, elbow[1] + self.platform_radius * sn, elbow[2]],
        )
    }

    /// The spatial delta of a crate's tables: `[geometry]`, `[mass]`, `[upper_arm]`, `[workspace]`, one `[joint]` for
    /// all three arms, the axes `x`, `y` and `z`.
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        Self::build(cfg, cfg, Arms::shared(cfg, [("x", "axis-x"), ("y", "axis-y"), ("z", "axis-z")])?)
    }

    /// The spatial delta of a machine file's linkage node with three arms.
    pub fn from_node(cfg: &Config, net: &Netlist, node: &LinkageNode) -> Result<Self, ConfigError> {
        Self::build(cfg, node, Arms::of_file(cfg, net)?)
    }

    /// The machine from its numbers (`n`, by their paths in a crate's tables) and its drives; the effects from `cfg`.
    pub fn build(cfg: &Config, n: &dyn Numbers, arms: Arms<3>) -> Result<Self, ConfigError> {
        let base_radius = n.positive("geometry.base_radius_m")?;
        let platform_radius = n.non_negative("geometry.platform_radius_m")?;
        let (la, lb) = (n.positive("geometry.upper_arm_m")?, n.positive("geometry.forearm_m")?);
        if lb <= la {
            return Err(n.invalid("geometry.forearm_m"));
        }
        let share = n.non_negative("mass.forearm_elbow_share")?;
        if share > 1.0 {
            return Err(n.invalid("mass.forearm_elbow_share"));
        }
        let (m_arm, cg, i_arm) = (
            n.positive("mass.upper_arm_kg")?,
            n.non_negative("mass.upper_arm_cg_m")?,
            n.positive("mass.upper_arm_inertia_kgm2")?,
        );
        let (m_elbow, m_fb) = (n.non_negative("mass.elbow_kg")?, n.non_negative("mass.forearm_pair_kg")?);
        // A rigid rod: a sixth at each end, two thirds at its middle (see the crate's doc).
        let rods = cfg.bool("effects.forearm_inertia")?;
        let (share, middle) = if rods { (1.0 / 6.0, 2.0 / 3.0) } else { (share, 0.0) };
        let elbow = m_elbow + share * m_fb;
        let bending = Bending {
            k: n.positive("upper_arm.bending_stiffness_nm_rad")?,
            c: n.non_negative("upper_arm.bending_damping_nm_s_rad")?,
            k_lateral: n.positive("upper_arm.lateral_stiffness_n_m")?,
            c_lateral: n.non_negative("upper_arm.lateral_damping_n_s_m")?,
        };
        let spin = n.non_negative("mass.forearm_rod_spin_inertia_kgm2")?;
        let (radius, top) = (n.positive("workspace.radius_m")?, n.number("workspace.top_z_m")?);
        let (edge, centre) = (n.positive("workspace.height_edge_m")?, n.positive("workspace.height_centre_m")?);
        if centre < edge {
            return Err(n.invalid("workspace.height_centre_m"));
        }
        // The bottom: a sphere through the centre's depth and the edge's ring; flat where both heights are the same.
        let sag = centre - edge;
        let sphere = if sag > 0.0 {
            let r = (radius * radius + sag * sag) / (2.0 * sag);
            (top - centre + r, r)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };
        // effects.arm_tube_inertia (with the bending arms, see the module comment): the tube is as much of the arm's mass
        // as its inertia allows a uniform tube (m L^2 / 3), the rest a hub on the shoulder's axis; it bends in the
        // cantilever's static shape (`beam::STATIC_SHAPE_MASS`). A config without the switch reads it as off.
        let rod_spacing = n.non_negative("geometry.forearm_spacing_m")?;
        let (mut root_inertia, mut root_moment, mut tip_inertia, mut tip_moment, mut m_lateral) =
            (i_arm, m_arm * cg, la * la * elbow, la * elbow, elbow);
        let (mut tube_mass, mut twist_inertia, mut tube_coupling) = (0.0, 0.0, 0.0);
        let tube = cfg.get("effects.arm_tube_inertia").is_ok() && cfg.bool("effects.arm_tube_inertia")?;
        if tube && cfg.bool("effects.link_elasticity")? {
            use sim_components::beam::{STATIC_SHAPE_MASS, STATIC_SHAPE_PARTICIPATION, STATIC_SHAPE_TIP_SLOPE};
            // The root keeps I_arm - 33/140 m_t L^2 - 2 B >= (1/3 + 33/140 - 2 * 11/40) m_t L^2 = 0.0190 m_t L^2.
            let m_tube = m_arm.min(3.0 * i_arm / (la * la));
            let (inertia, moment) = (STATIC_SHAPE_MASS * m_tube * la * la, STATIC_SHAPE_PARTICIPATION * m_tube * la);
            tube_coupling = (TUBE_MOMENT - STATIC_SHAPE_MASS) * m_tube * la * la;
            if moment > root_moment {
                return Err(n.invalid("mass.upper_arm_inertia_kgm2"));
            }
            (root_inertia, root_moment, tip_inertia, tip_moment) = (
                root_inertia - inertia - 2.0 * tube_coupling,
                root_moment - moment,
                tip_inertia + inertia,
                tip_moment + moment,
            );
            twist_inertia =
                n.non_negative("mass.elbow_twist_inertia_kgm2")? + share * m_fb * rod_spacing * rod_spacing / 4.0;
            m_lateral += STATIC_SHAPE_MASS * m_tube + twist_inertia * (STATIC_SHAPE_TIP_SLOPE / la).powi(2);
            tube_mass = m_tube;
        }
        let mut delta = Self {
            legs: Legs::new(base_radius - platform_radius, la, lb),
            lengths: Lengths::new(cfg, lb)?,
            drag: None,
            base_radius,
            platform_radius,
            rod_spacing,
            elastic: cfg.bool("effects.joint_elasticity")?,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            root_inertia,
            root_moment,
            tip_inertia,
            tip_moment,
            m_rod_middle: middle * m_fb,
            weight_shift: if rods { 0.0 } else { (share - 0.5) * m_fb },
            m_forearms: m_fb,
            forearm_share: share,
            m_lateral,
            m_elbow: elbow,
            tube_mass,
            twist_inertia,
            tube_coupling,
            rod_spin: if rods { 2.0 * spin } else { 0.0 },
            bending: cfg.bool("effects.link_elasticity")?.then_some(bending),
            m_platform: n.positive("mass.platform_kg")? + 3.0 * (1.0 - share - middle) * m_fb,
            m_payload: if cfg.bool("effects.payload")? { n.non_negative("mass.payload_kg")? } else { 0.0 },
            payload_share: 1.0,
            brake_engaged: false,
            tool_push: [0.0; 3],
            joints: arms.joints.clone(),
            thermal: ThermalFeedback::from_config(cfg)?,
            radius,
            top,
            sphere,
            max_condition: n.positive("workspace.max_condition_number")?,
            axes: [
                arms.axis(cfg, 0, -radius, radius)?,
                arms.axis(cfg, 1, -radius, radius)?,
                arms.axis(cfg, 2, top - centre, top)?,
            ],
            motors: arms.motors,
            gearbox_ids: arms.gearboxes,
            rest_slack: 0.0,
            sheared: [false; 3],
            broken: None,
            upper_arm: [m_arm, cg, i_arm],
        };
        // A clearance in the elbows' pins or ball joints is the arm's play over its length.
        delta.joints.iter_mut().for_each(|j| j.gearbox.loose.pin_lever = Some(la));
        delta.rest_slack = delta.rest_sag();
        delta.broken = broken::Broken::of(cfg, &delta, (i_arm, m_arm * cg))?;
        Ok(delta)
    }

    /// How far the motors' pose can be from the tool's at rest anywhere in the working range, payload on or off: each
    /// gearbox twisted by the torque it holds against gravity over its stiffness, plus half its backlash either way (an
    /// arm that holds little can rest anywhere in it, so all eight combinations are tried), through the forward
    /// kinematics. Over a grid of the range: 5 radii, 24 directions, 9 heights and the bottom; plus a tenth for what the
    /// grid steps over and the joints' friction. At least the default 0.1 mm; that alone in the rigid model, whose
    /// gearboxes do not twist.
    fn rest_sag(&self) -> f64 {
        let mut most = 0f64;
        if !self.elastic && self.bending.is_none() {
            return 1e-4;
        }
        let (bottom, top) = (self.axes[2].min, self.top);
        for ring in 0..=4 {
            let rho = self.radius * ring as f64 / 4.0;
            for turn in 0..24 {
                let (sin, cos) = (turn as f64 * std::f64::consts::TAU / 24.0).sin_cos();
                let (x, y) = (rho * cos, rho * sin);
                let (centre, r) = self.sphere;
                let lowest = if centre.is_finite() { centre - (r * r - rho * rho).max(0.0).sqrt() } else { bottom };
                let heights = (0..=8).map(|k| lowest + (top - lowest) * k as f64 / 8.0);
                for p in heights.map(|z| [x, y, z]).filter(|p| self.in_envelope(p, 1e-9)) {
                    if self.legs.inverse(p).is_none() {
                        continue;
                    }
                    for m in [self.m_platform, self.m_platform + self.m_payload] {
                        // The joints' angles at rest, the arms' bend taken off the elbows'.
                        let (t, gravity, ..) = self.rest_at(p, m);
                        let twist: V3 = std::array::from_fn(|k| {
                            let held = -gravity[k] - self.joints[k].output_torque(t[k], 0.0);
                            if self.elastic { self.joints[k].gearbox.spring_twist_signed(held) } else { 0.0 }
                        });
                        for signs in 0..8 {
                            // No backlash in the rigid joint model.
                            let backlash =
                                |k: usize| if self.elastic { self.joints[k].gearbox.half_backlash } else { 0.0 };
                            let half = |k: usize| if signs >> k & 1 == 1 { 1.0 } else { -1.0 } * backlash(k);
                            if let Some(q) = self.legs.forward(std::array::from_fn(|k| t[k] + twist[k] + half(k))) {
                                most = most.max(norm(sub(q, p)));
                            }
                        }
                    }
                }
            }
        }
        (1.1 * most).max(1e-4)
    }

    pub fn legs(&self) -> &Legs {
        &self.legs
    }

    /// Puts a force on the platform against its motion (`PlatformDrag`), or takes it off. It enters the dynamics as a
    /// generalised force J^T F at the elbows (in `load_at`'s velocity term); the feedforward, the rigid loss-free model,
    /// leaves it out as it leaves out the joints' friction.
    pub fn set_platform_drag(&mut self, drag: Option<PlatformDrag>) {
        self.drag = drag;
    }

    /// The drag's generalised force J^T F at elbow angles t and speeds w; zero without a drag.
    fn drag_torque(&self, t: V3, w: V3) -> V3 {
        let Some(drag) = &self.drag else { return [0.0; 3] };
        let (p, j) = self.pose(t);
        mul(&transpose(&j), drag.force(p, mul(&j, w)))
    }

    /// Each arm's gearbox ratio.
    fn ratios(&self) -> V3 {
        std::array::from_fn(|k| self.joints[k].ratio())
    }

    /// The arms whose gearbox is one (not a coupling), in the order of `thermal_parts`.
    fn geared(&self) -> impl Iterator<Item = usize> + '_ {
        (0..3).filter(|&k| !self.joints[k].gearbox.is_coupling())
    }

    /// The point mass at the platform.
    pub fn m_nt(&self) -> f64 {
        self.m_platform + self.payload_share * self.m_payload
    }

    /// The arm's inertia about its joint, elbow share of the forearms included, rotor not (the arm turned whole: root,
    /// tip and twice the tube's coupling).
    pub fn arm_inertia(&self) -> f64 {
        self.root_inertia + self.tip_inertia + 2.0 * self.tube_coupling
    }

    /// m_LG: the arm's gravity torque is g m_LG cos(theta).
    pub fn arm_moment(&self) -> f64 {
        self.root_moment + self.tip_moment
    }

    /// The arm split for its bend (effects.link_elasticity): inertia and first moment at the root and at the elbow,
    /// and the mass that moves with the elbow out of the arm's plane, as [root_inertia, root_moment, tip_inertia,
    /// tip_moment, m_lateral], and the tube's coupling B of root and elbow.
    pub fn bend_split(&self) -> ([f64; 5], f64) {
        ([self.root_inertia, self.root_moment, self.tip_inertia, self.tip_moment, self.m_lateral], self.tube_coupling)
    }

    /// Arm angles and speeds of a state: at the joints, the gearboxes' output side.
    fn arms(&self, s: &[f64]) -> (V3, V3) {
        ([s[0], s[1], s[2]], [s[3], s[4], s[5]])
    }

    /// Where the arms' bend sits in the state, after the brakes.
    fn bend_at(&self) -> usize {
        if self.elastic { N_ELASTIC } else { N_RIGID }
    }

    /// The arms' bend (the elbow's turn against the arm's root) and its rate; zero with rigid links.
    fn bend(&self, s: &[f64]) -> (V3, V3) {
        if self.bending.is_none() {
            return ([0.0; 3], [0.0; 3]);
        }
        let at = self.bend_at();
        ([s[at], s[at + 1], s[at + 2]], [s[at + 3], s[at + 4], s[at + 5]])
    }

    /// The elbows' moves out of the arms' planes, along their axes, and their rates; zero with rigid links.
    fn lateral(&self, s: &[f64]) -> (V3, V3) {
        if self.bending.is_none() {
            return ([0.0; 3], [0.0; 3]);
        }
        let at = self.bend_at() + 6;
        ([s[at], s[at + 1], s[at + 2]], [s[at + 3], s[at + 4], s[at + 5]])
    }

    /// The elbow angles and speeds, which the kinematics take: the arms' plus their bend.
    fn elbows(&self, s: &[f64]) -> (V3, V3) {
        let ((t, w), (b, r)) = (self.arms(s), self.bend(s));
        (std::array::from_fn(|k| t[k] + b[k]), std::array::from_fn(|k| w[k] + r[k]))
    }

    /// Rotor angles and speeds of a state.
    fn rotors(&self, s: &[f64]) -> (V3, V3) {
        if self.elastic {
            ([s[6], s[7], s[8]], [s[9], s[10], s[11]])
        } else {
            let i = self.ratios();
            ([s[0] * i[0], s[1] * i[1], s[2] * i[2]], [s[3] * i[0], s[4] * i[1], s[5] * i[2]])
        }
    }

    fn brakes(&self, s: &[f64]) -> V3 {
        let at = if self.elastic { 12 } else { 6 };
        [s[at], s[at + 1], s[at + 2]]
    }

    /// Where the platform is and the Jacobian there, for arm angles; NaN where the legs cannot be assembled.
    pub fn pose(&self, t: V3) -> (V3, M3) {
        let (p, j, _) = self.pose_moved(t, [0.0; 3]);
        (p, j)
    }

    /// `pose` with the elbows moved by y out of the arms' planes, and the Jacobian by those moves.
    fn pose_moved(&self, t: V3, y: V3) -> (V3, M3, M3) {
        self.legs
            .forward_moved(t, y)
            .and_then(|p| {
                let (j, jy) = self.legs.jacobians(t, y, p)?;
                Some((p, j, jy))
            })
            .unwrap_or(([f64::NAN; 3], [[f64::NAN; 3]; 3], [[f64::NAN; 3]; 3]))
    }

    /// The platform's position and velocity at state s.
    pub fn platform(&self, s: &[f64]) -> (V3, V3) {
        if let Some(pose) = self.loose_pose(s) {
            return (pose.at, pose.velocity);
        }
        let ((t, w), (y, yv)) = (self.elbows(s), self.lateral(s));
        let (p, j, jy) = self.pose_moved(t, y);
        let (a, b) = (mul(&j, w), mul(&jy, yv));
        (p, std::array::from_fn(|k| a[k] + b[k]))
    }

    /// The load's mass matrix M, the velocity term m_nt J^T J' theta' (and the forearms' middles'), and the generalised
    /// gravity Q_g at arm angles t and speeds w, the links rigid.
    fn load(&self, t: V3, w: V3) -> (M3, V3, V3) {
        self.load_at(t, w, self.m_nt(), true)
    }

    /// `load` at elbow angles t and speeds w with the platform's mass m: of everything beyond the gearboxes (`root`), or
    /// only of what lies beyond the arms' tubes (what the bending springs carry).
    pub fn load_at(&self, t: V3, w: V3, m: f64, root: bool) -> (M3, V3, V3) {
        self.load_n::<3>(t, [0.0; 3], w, [0.0; 3], m, root)
    }

    /// `load_at` in N coordinates: the elbow angles t (speeds w) and, with N = 6, the elbows' moves y out of the arms'
    /// planes along their axes (rates yv). Each point mass (platform, the rods' middles, on the moves the elbows) counts
    /// with its Jacobian P (3 x N): m P^T P in the mass matrix, m P^T a0 in the velocity term (a0 its acceleration at
    /// no acceleration of the coordinates), -m g P_z in the gravity; the elbows' on the angles are `tip_inertia` and
    /// `tip_moment`. With the rods also their spin about their own axes (`add_spin`).
    fn load_n<const N: usize>(&self, t: V3, y: V3, w: V3, yv: V3, m: f64, root: bool) -> Load<N> {
        let (p, j, jy) = self.pose_moved(t, y);
        let jp: [[f64; N]; 3] =
            std::array::from_fn(|r| std::array::from_fn(|c| if c < 3 { j[r][c] } else { jy[r][c - 3] }));
        let qv: [f64; N] = std::array::from_fn(|c| if c < 3 { w[c] } else { yv[c - 3] });
        let pv: V3 = std::array::from_fn(|r| (0..N).map(|c| jp[r][c] * qv[c]).sum());
        let a0 = self.legs.velocity_term_moved(t, y, p, w, yv, pv).unwrap_or([f64::NAN; 3]);
        let mut load = ([[0.0; N]; N], [0.0; N], [0.0; N]);
        add_point(&mut load, m, &jp, a0, self.g);
        // The weight of the lumped forearms is half at the elbow, half at the platform whatever share the inertia has.
        for r in 0..N {
            load.2[r] -= 3.0 * self.weight_shift * self.g * jp[2][r];
        }
        let (inertia, moment) =
            if root { (self.arm_inertia(), self.arm_moment()) } else { (self.tip_inertia, self.tip_moment) };
        if let Some(drag) = &self.drag {
            let f = drag.force(p, pv);
            for r in 0..N {
                load.1[r] -= (0..3).map(|k| jp[k][r] * f[k]).sum::<f64>();
            }
        }
        let elbows = self.legs.elbows_moved(t, y);
        for i in 0..3 {
            load.0[i][i] += inertia;
            load.2[i] += self.g * (moment - self.legs.la * self.weight_shift) * t[i].cos();
            // The elbow's Jacobian: dc/dtheta on its angle, its axis on its move; c'' = d2 w^2 at no acceleration.
            let ([_, d1, d2], axis) = (self.legs.elbow(i, t[i]), self.legs.tangent(i));
            let je: [[f64; N]; 3] = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    if c == i {
                        d1[r]
                    } else if c == 3 + i {
                        axis[r]
                    } else {
                        0.0
                    }
                })
            });
            let ae = d2.map(|v| v * w[i] * w[i]);
            if N == 6 {
                // Along its axis the elbow mass has no acceleration at none of the coordinates', and no weight.
                load.0[3 + i][3 + i] += self.m_lateral;
            }
            if self.m_rod_middle > 0.0 {
                let jm = std::array::from_fn(|r| std::array::from_fn(|c| 0.5 * (jp[r][c] + je[r][c])));
                add_point(&mut load, self.m_rod_middle, &jm, std::array::from_fn(|k| 0.5 * (a0[k] + ae[k])), self.g);
            }
            if self.rod_spin > 0.0 {
                let ju = std::array::from_fn(|r| std::array::from_fn(|c| jp[r][c] - je[r][c]));
                let accel = std::array::from_fn(|k| a0[k] - ae[k]);
                self.add_spin(&mut load, axis, sub(p, elbows[i]), &ju, &qv, accel);
            }
        }
        load
    }

    /// The spin of a forearm pair's rods about their own axis into `load`, both rods alike: the parallelogram keeps the
    /// pair's plane through the elbow's axis a (fixed) and the forearm u = p - c, so a rod turns about u as that plane
    /// does. With sigma = a . u, n = a . (u' x u) and L = |u|, the spin is s = -sigma n / (L (L^2 - sigma^2)), linear in
    /// the speeds: s = g . q', g = -sigma / (L (L^2 - sigma^2)) J_u^T (u x a), J_u the forearm's Jacobian. The rod's
    /// angular momentum about its axis I s e (e = u / L) gives, by Kane's equations with the rod's angular velocity
    /// e x e' + s e, I g g^T in the mass matrix and I (s0' g + s J_u^T (u' x u) / L^3) in the velocity term, s0' the
    /// spin's rate at no acceleration of the coordinates (u'' = `accel`); its kinetic energy is I s^2 / 2.
    fn add_spin<const N: usize>(&self, load: &mut Load<N>, a: V3, u: V3, ju: &[[f64; N]; 3], qv: &[f64; N], accel: V3) {
        let l = self.legs.lb;
        let du: V3 = std::array::from_fn(|r| (0..N).map(|c| ju[r][c] * qv[c]).sum());
        let (sigma, n) = (dot(a, u), dot(a, cross(du, u)));
        let d = l * l - sigma * sigma;
        let s = -sigma * n / (l * d);
        let axis = cross(u, a);
        let g: [f64; N] = std::array::from_fn(|c| -sigma / (l * d) * (0..3).map(|k| ju[k][c] * axis[k]).sum::<f64>());
        let (dsigma, dn) = (dot(a, du), dot(a, cross(accel, u)));
        let ds = -(dsigma * n + sigma * dn) / (l * d) - 2.0 * sigma * sigma * dsigma * n / (l * d * d);
        let turn = cross(du, u).map(|v| v / l.powi(3));
        for r in 0..N {
            for c in 0..N {
                load.0[r][c] += self.rod_spin * g[r] * g[c];
            }
            load.1[r] += self.rod_spin * (ds * g[r] + s * (0..3).map(|k| ju[k][r] * turn[k]).sum::<f64>());
        }
    }

    /// The spin of leg i's rods about their own axis (see `add_spin`), rad/s, at elbow angles t and moves y, speeds w
    /// and yv.
    pub fn rod_spin(&self, i: usize, t: V3, y: V3, w: V3, yv: V3) -> f64 {
        let (p, j, jy) = self.pose_moved(t, y);
        let (a, b) = (mul(&j, w), mul(&jy, yv));
        self.rod_spin_at(i, (t, y, w, yv), p, std::array::from_fn(|k| a[k] + b[k]))
    }

    /// `rod_spin` with the platform at `p` moving at `pv`.
    fn rod_spin_at(&self, i: usize, (t, y, w, yv): (V3, V3, V3, V3), p: V3, pv: V3) -> f64 {
        let ([_, d1, _], axis) = (self.legs.elbow(i, t[i]), self.legs.tangent(i));
        let du: V3 = std::array::from_fn(|k| pv[k] - d1[k] * w[i] - axis[k] * yv[i]);
        let u = sub(p, self.legs.elbows_moved(t, y)[i]);
        let (l, sigma) = (self.legs.lb, dot(axis, u));
        -sigma * dot(axis, cross(du, u)) / (l * (l * l - sigma * sigma))
    }

    /// At rest with the platform at p and its mass m: the joints' angles, the torque gravity puts on each joint (all of
    /// it: with bending arms the tube's own and, through the spring, the rest), the arms' bend, Q_d / k_b, and the
    /// elbows' moves out of the arms' planes, Q_y / k_l (from none, until they settle).
    fn rest_at(&self, p: V3, m: f64) -> (V3, V3, V3, V3) {
        let Some(b) = self.bending else {
            let elbows = self.legs.inverse(p).unwrap_or([f64::NAN; 3]);
            return (elbows, self.load_at(elbows, [0.0; 3], m, true).2, [0.0; 3], [0.0; 3]);
        };
        let tip_at = |y: V3| {
            let elbows = self.legs.inverse_moved(p, y).unwrap_or([f64::NAN; 3]);
            (elbows, self.load_n::<6>(elbows, y, [0.0; 3], [0.0; 3], m, false).2)
        };
        // Q_y hardly changes with y: each round takes some 1e-4 of what is left.
        let mut y = [0.0; 3];
        for _ in 0..20 {
            let (_, tip) = tip_at(y);
            let next: V3 = std::array::from_fn(|i| tip[3 + i] / b.k_lateral);
            let settled = (0..3).all(|i| (next[i] - y[i]).abs() <= 1e-15);
            y = next;
            if settled {
                break;
            }
        }
        let (elbows, tip) = tip_at(y);
        let bend: V3 = std::array::from_fn(|i| tip[i] / b.k);
        let t: V3 = std::array::from_fn(|i| elbows[i] - bend[i]);
        (t, std::array::from_fn(|i| self.g * self.root_moment * t[i].cos() + tip[i]), bend, y)
    }

    /// What the joints carry at state s, as `load` has it: mass matrix, velocity term, gravity. With bending arms only
    /// the tubes are on the joints, and the springs' torque stands in for the rest: its weight Q_d in the gravity, the
    /// remainder in the velocity term (so that the torque breakdown shows the weight as gravity).
    /// An obstacle's push on the platform (`set_tool_force`) is in these equations of motion only, not in the
    /// feedforward or the state at rest (`push`): with rigid arms in the gravity, with bending ones beyond the tubes.
    fn joint_load(&self, s: &[f64]) -> (M3, V3, V3) {
        if let Some(pose) = self.loose_pose(s) {
            return self.loose_joint_load(s, &pose);
        }
        let (t, w) = self.arms(s);
        let Some(b) = self.bending else {
            let (mass, velocity, gravity) = self.load(t, w);
            let push = self.push::<3>(t, [0.0; 3]);
            return (mass, velocity, std::array::from_fn(|i| gravity[i] + push[i]));
        };
        let ((elbows, _), (bend, rate), (y, _)) = (self.elbows(s), self.bend(s), self.lateral(s));
        let (_, _, tip) = self.load_n::<6>(elbows, y, [0.0; 3], [0.0; 3], self.m_nt(), false);
        let mut mass: M3 =
            std::array::from_fn(|r| std::array::from_fn(|col| if r == col { self.root_inertia } else { 0.0 }));
        let gravity = std::array::from_fn(|i| self.g * self.root_moment * t[i].cos() + tip[i]);
        let mut velocity: V3 = std::array::from_fn(|i| tip[i] - b.k * bend[i] - b.c * rate[i]);
        if self.tube_coupling > 0.0 {
            // The elbows' equation solved for them: (I_r - B^2 (M_d^-1)_ee) theta'' = f_r - B (M_d^-1 f_d)_e.
            let (m, f) = self.distal(s, b);
            let inv = sim_components::chain::Lu::new(&m).and_then(|lu| lu.inverse()).unwrap_or([[f64::NAN; 6]; 6]);
            let bb = self.tube_coupling;
            for r in 0..3 {
                for c in 0..3 {
                    mass[r][c] -= bb * bb * inv[r][c];
                }
                velocity[r] += bb * (0..6).map(|c| inv[r][c] * f[c]).sum::<f64>();
            }
        }
        (mass, velocity, gravity)
    }

    /// Beyond the tubes (bending arms): the mass matrix M_d in the elbows' angles and moves, and what drives them,
    /// f_d = Q_d - v_d - (k_b delta + c_b delta', k_l y + c_l y').
    fn distal(&self, s: &[f64], b: Bending) -> ([[f64; 6]; 6], [f64; 6]) {
        let ((elbows, speeds), (bend, rate), (y, yv)) = (self.elbows(s), self.bend(s), self.lateral(s));
        let (mass, velocity, gravity) = self.load_n::<6>(elbows, y, speeds, yv, self.m_nt(), false);
        let push = self.push::<6>(elbows, y);
        let rhs = std::array::from_fn(|i| {
            let spring =
                if i < 3 { b.k * bend[i] + b.c * rate[i] } else { b.k_lateral * y[i - 3] + b.c_lateral * yv[i - 3] };
            gravity[i] + push[i] - velocity[i] - spring
        });
        (mass, rhs)
    }

    /// An obstacle's push F on the platform (`set_tool_force`) at elbow angles t and moves y: P^T F on the angles and,
    /// after them, on the moves (P = [J, J_y], the platform's Jacobian).
    fn push<const N: usize>(&self, t: V3, y: V3) -> [f64; N] {
        let (_, j, jy) = self.pose_moved(t, y);
        std::array::from_fn(|c| {
            (0..3).map(|k| if c < 3 { j[k][c] } else { jy[k][c - 3] } * self.tool_push[k]).sum::<f64>()
        })
    }

    /// The rates of a loose platform's states (zero while it is held) and with bending arms of theirs (`bend_rates`).
    fn other_rates(&self, s: &[f64], acc: V3, out: &mut [f64]) {
        if let Some(pose) = self.loose_pose(s) {
            return self.loose_rates(s, &pose, acc, out);
        }
        if let Some(at) = self.loose_at() {
            out[at..].fill(0.0);
        }
        self.bend_rates(s, acc, out);
    }

    /// With bending arms, the rates of the bend states into `out`, from the joints' acceleration `acc`: the elbows'
    /// accelerations, of their angles and their moves, from M_d q'' = Q_d - v_d - (k_b delta + c_b delta', k_l y + c_l y')
    /// (`load_n` beyond the tubes), less the tube's coupling B theta'' on the elbows' rows.
    fn bend_rates(&self, s: &[f64], acc: V3, out: &mut [f64]) {
        let Some(b) = self.bending else { return };
        let ((_, rate), (_, yv)) = (self.bend(s), self.lateral(s));
        let (mass, mut rhs) = self.distal(s, b);
        for i in 0..3 {
            rhs[i] -= self.tube_coupling * acc[i];
        }
        let q = sim_components::chain::solve(mass.as_flattened(), &rhs).unwrap_or_else(|| vec![f64::NAN; 6]);
        let at = self.bend_at();
        out[at..at + 3].copy_from_slice(&rate);
        for i in 0..3 {
            out[at + 3 + i] = q[i] - acc[i];
        }
        out[at + 6..at + 9].copy_from_slice(&yv);
        out[at + 9..at + 12].copy_from_slice(&q[3..]);
    }

    /// The modes at a tool pose with the motors held (`arm_modes`), lowest first: frequency in Hz, damping ratio and
    /// shape (the joints' turns, the elbows' turns, with bending arms the elbows' moves). The damping of a shape v is
    /// v'Cv / (2 w v'Mv) with C the gearboxes', the bending's and the lateral dampers (the cross terms of a damping that
    /// is not proportional left out). None with rigid gearboxes and rigid arms, or out of reach.
    fn modes_at(&self, tool: &[f64], small: bool) -> Vec<(f64, f64, Vec<f64>)> {
        // Each arm's own gearbox (`arm_modes` takes one spring per arm).
        // K1, the stiffness of the moves that excite the mode; with hysteresis a small vibration (`small`) sees K1 + sigma
        // (2 K1 as shipped, about 41 % higher, docs/model-reference.md, Resonance).
        // A sheared drive train (`set_fault`) holds its arm by nothing: a spring of `FREE_ARM_STIFFNESS`, whose mode is the arm's
        // rigid-body motion at a hundredth of a hertz, and is left out below.
        let k_gear = self.elastic.then(|| {
            std::array::from_fn(|i| {
                let g = &self.joints[i].gearbox;
                if self.sheared[i] {
                    FREE_ARM_STIFFNESS
                } else {
                    g.stiffness + if small && g.hysteresis > 0.0 { g.dahl_stiffness } else { 0.0 }
                }
            })
        });
        let elbows = if tool.len() == 3 { self.legs.inverse([tool[0], tool[1], tool[2]]) } else { None };
        let (Some(elbows), true) = (elbows, k_gear.is_some() || self.bending.is_some()) else { return Vec::new() };
        let distal: Vec<Vec<f64>> = match self.bending {
            Some(_) => {
                self.load_n::<6>(elbows, [0.0; 3], [0.0; 3], [0.0; 3], self.m_nt(), false).0.map(Vec::from).into()
            }
            None => self.load_at(elbows, [0.0; 3], self.m_nt(), false).0.map(Vec::from).into(),
        };
        let c_gear: V3 =
            std::array::from_fn(
                |i| if self.elastic && !self.sheared[i] { self.joints[i].gearbox.damping } else { 0.0 },
            );
        let b = self.bending;
        let modes =
            arm_modes((self.root_inertia, self.tube_coupling), &distal, k_gear, b.map(|b| b.k), b.map(|b| b.k_lateral));
        let any_sheared = self.sheared.contains(&true);
        modes
            .into_iter()
            // (The free arm's own turn is not a vibration.)
            .filter(|(w2, _)| !any_sheared || w2.sqrt() / std::f64::consts::TAU > 0.05)
            .map(|(w2, v)| {
                let n = v.len() - 3;
                let distal_kinetic: f64 =
                    (0..n).map(|r| v[3 + r] * (0..n).map(|c| distal[r][c] * v[3 + c]).sum::<f64>()).sum();
                let kinetic = (0..3)
                    .map(|i| self.root_inertia * v[i] * v[i] + 2.0 * self.tube_coupling * v[i] * v[3 + i])
                    .sum::<f64>()
                    + distal_kinetic;
                let damped: f64 = (0..3)
                    .map(|i| {
                        c_gear[i] * v[i] * v[i]
                            + b.map_or(0.0, |b| b.c * (v[3 + i] - v[i]).powi(2) + b.c_lateral * v[6 + i] * v[6 + i])
                    })
                    .sum();
                let w = w2.sqrt();
                (w / std::f64::consts::TAU, damped / (2.0 * w * kinetic), v)
            })
            .collect()
    }

    /// Rigid model: the arms' acceleration, and per joint the torque into its gearbox (after the rotor's own
    /// acceleration) and out of it, at the arm.
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> (V3, V3, V3) {
        let (t, w) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, velocity, gravity) = self.joint_load(s);
        let drive: V3 = std::array::from_fn(|k| {
            self.joints[k].rigid_drive(torque[k], rotor[k], rotor_speed[k], brakes[k], self.brake_engaged).0
        });
        let rest: V3 = std::array::from_fn(|k| gravity[k] - velocity[k] + self.joints[k].output_torque(t[k], w[k]));
        let solve = |loss: V3| -> V3 {
            let m: M3 = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    mass[r][c] + if r == c { loss[r] * self.joints[r].reflected_inertia() } else { 0.0 }
                })
            });
            let rhs: V3 = std::array::from_fn(|k| loss[k] * drive[k] + rest[k]);
            inverse(&m).map_or([f64::NAN; 3], |inv| mul(&inv, rhs))
        };
        // The loss factors of the torques going in, at their fixed point (`mech::settled_loss`).
        let loss = sim_components::mech::settled_loss([1.0; 3], |loss| {
            let acc = solve(*loss);
            std::array::from_fn(|k| {
                self.joints[k].gearbox.loss_factor(drive[k] - self.joints[k].reflected_inertia() * acc[k], w[k])
            })
        });
        let acc = solve(loss);
        let into: V3 = std::array::from_fn(|k| drive[k] - self.joints[k].reflected_inertia() * acc[k]);
        (acc, into, std::array::from_fn(|k| loss[k] * into[k]))
    }

    /// The arms' acceleration in either model.
    fn arm_acceleration(&self, s: &[f64], torque: &[f64]) -> V3 {
        if self.elastic {
            let mut d = vec![0.0; self.state_len()];
            self.derivatives(s, torque, &mut d);
            [d[3], d[4], d[5]]
        } else {
            self.rigid_solve(s, torque).0
        }
    }

    /// What joint k's gearbox passes between rotor and arm (elastic model): nothing once its drive train has sheared.
    fn gear_torque(&self, k: usize, s: &[f64]) -> GearTorque {
        if self.sheared[k] {
            return GearTorque { output: 0.0, rotor: 0.0 };
        }
        self.joints[k].gearbox.torque(s[6 + k], s[9 + k], s[k], s[3 + k])
    }

    /// The torque each gearbox passes to its arm.
    fn gear_output(&self, s: &[f64], torque: &[f64]) -> V3 {
        if self.elastic {
            std::array::from_fn(|k| self.gear_torque(k, s).output)
        } else {
            self.rigid_solve(s, torque).2
        }
    }

    pub fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let (t, w) = self.arms(s);
        let [mut kinetic, potential, mut elastic] = match self.loose_pose(s) {
            Some(pose) => self.loose_energy(s, &pose).0,
            None => self.held_energy(s),
        };
        elastic += (0..3).map(|k| self.joints[k].stop_energy(t[k])).sum::<f64>();
        if let Some(b) = self.bending {
            let ((bend, _), (y, _)) = (self.bend(s), self.lateral(s));
            elastic += 0.5 * b.k * dot(bend, bend) + 0.5 * b.k_lateral * dot(y, y);
        }
        if self.elastic {
            for k in 0..3 {
                kinetic += 0.5 * self.joints[k].rotor_inertia * s[9 + k] * s[9 + k];
                if !self.sheared[k] {
                    elastic += self.joints[k].gearbox.energy(s[6 + k], s[k]);
                }
            }
        } else {
            kinetic += 0.5 * (0..3).map(|k| self.joints[k].reflected_inertia() * w[k] * w[k]).sum::<f64>();
        }
        [kinetic, potential, elastic]
    }

    /// The kinetic and potential energy of the arms (rotors not), the rods and the platform they hold.
    fn held_energy(&self, s: &[f64]) -> [f64; 3] {
        let (t, w) = self.arms(s);
        let ((elbows, speeds), (y, yv)) = (self.elbows(s), self.lateral(s));
        // Beyond the tubes at the elbows' speeds and moves, the tubes at the joints' (all of it at once with rigid
        // links).
        let kinetic = if self.bending.is_some() {
            let (mass, ..) = self.load_n::<6>(elbows, y, speeds, yv, self.m_nt(), false);
            let q: [f64; 6] = std::array::from_fn(|i| if i < 3 { speeds[i] } else { yv[i - 3] });
            let moving: f64 = (0..6).map(|r| q[r] * (0..6).map(|c| mass[r][c] * q[c]).sum::<f64>()).sum();
            0.5 * moving + 0.5 * self.root_inertia * dot(w, w) + self.tube_coupling * dot(w, speeds)
        } else {
            0.5 * dot(speeds, mul(&self.load_at(elbows, speeds, self.m_nt(), true).0, speeds))
        };
        let (p, ..) = self.pose_moved(elbows, y);
        let middles: f64 = (0..3).map(|i| 0.5 * (self.legs.elbow(i, elbows[i])[0][2] + p[2])).sum();
        let sines = |a: V3| a[0].sin() + a[1].sin() + a[2].sin();
        let potential = self.g
            * ((self.m_nt() + 3.0 * self.weight_shift) * p[2] + self.m_rod_middle * middles
                - self.root_moment * sines(t)
                - (self.tip_moment - self.legs.la * self.weight_shift) * sines(elbows));
        [kinetic, potential, 0.0]
    }

    fn losses(&self, s: &[f64], torque: &[f64]) -> Losses {
        let (t, w) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let mut powers = [0.0; 12];
        let mut gear_at_rotor = [0.0; 3];
        let rigid = (!self.elastic).then(|| self.rigid_solve(s, torque));
        let mut stops = 0.0;
        let mut other = 0.0;
        for k in 0..3 {
            let joint = &self.joints[k];
            let [friction, stop, shaft, drag] = joint.losses(t[k], w[k], rotor_speed[k], brakes[k], self.brake_engaged);
            let gear = match &rigid {
                Some((_, into, out)) => {
                    gear_at_rotor[k] = (into[k] - out[k]) / joint.ratio();
                    (into[k] - out[k]) * w[k]
                }
                None => {
                    let g = self.gear_torque(k, s);
                    gear_at_rotor[k] = g.rotor - g.output / joint.ratio();
                    if self.sheared[k] { 0.0 } else { joint.gearbox.loss_power(s[6 + k], s[9 + k], s[k], s[3 + k]) }
                }
            };
            powers[3 * k..3 * k + 3].copy_from_slice(&[friction, shaft, gear + drag]);
            stops += stop;
            other += (torque[k] - joint.ripple.apply(torque[k], rotor[k])) * rotor_speed[k];
        }
        powers[9] = stops;
        // A loose platform's rods take theirs into the row of what is given off otherwise.
        powers[10] = other + self.loose_pose(s).map_or(0.0, |pose| self.loose_energy(s, &pose).1);
        if let Some(b) = self.bending {
            let ((_, rate), (_, moving)) = (self.bend(s), self.lateral(s));
            powers[11] = b.c * dot(rate, rate) + b.c_lateral * dot(moving, moving);
        }
        Losses { powers, gear_at_rotor }
    }

    /// How many of `Losses::powers` are signals: the arms' bending damping only with effects.link_elasticity.
    fn loss_count(&self) -> usize {
        if self.bending.is_some() { 12 } else { 11 }
    }

    /// Whether a pose is within the working range (cylinder, top, spherical bottom), widened by `slack`.
    fn in_envelope(&self, p: &[f64], slack: f64) -> bool {
        let (centre, r) = self.sphere;
        let below = if centre.is_finite() {
            (p[0] * p[0] + p[1] * p[1] + (p[2] - centre).powi(2)).sqrt() <= r + slack
        } else {
            p[2] >= self.axes[2].min - slack
        };
        p[0].hypot(p[1]) <= self.radius + slack && p[2] <= self.top + slack && below
    }

    /// The torque breakdown, loss powers, energies, friction signals of the effect views.
    fn view_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (_, w) = self.arms(s);
        let (_, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, velocity, gravity) = self.joint_load(s);
        let acc = self.arm_acceleration(s, torque);
        let moving = mul(&mass, acc);
        let losses = self.losses(s, torque);
        // A drag on the platform is friction: with rigid links it is in the joints' velocity term (`load_at`), and is
        // moved over to the friction here. With bending arms it reaches the joints through the springs.
        let drag = if self.bending.is_none() { self.drag_torque(self.arms(s).0, w) } else { [0.0; 3] };
        for k in 0..3 {
            let joint = &self.joints[k];
            let i = joint.ratio();
            let held = joint.brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).0;
            let parts = [
                (moving[k] + velocity[k] + drag[k] + joint.reflected_inertia() * acc[k]) / i,
                -gravity[k] / i,
                joint.shaft.torque(rotor_speed[k])
                    + held
                    + losses.gear_at_rotor[k]
                    + (joint.friction.torque(w[k]) - drag[k]) / i,
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(&losses.powers[..self.loss_count()]);
        out.extend(self.energy_parts(s));
        for k in 0..3 {
            out.extend(self.joints[k].friction_signals(w[k]));
        }
    }

    fn effect_infos(&self, out: &mut Vec<SignalInfo>) {
        for motor in &self.motors {
            out.extend(TORQUE_PARTS.map(|part| {
                SignalInfo::new(
                    format!("motor.{}.torque_{part}", motor.id),
                    motor.key,
                    &format!("quantity-torque-{part}"),
                    "N m",
                )
            }));
        }
        for (k, motor) in self.motors.iter().enumerate() {
            let arm = ["arm-1", "arm-2", "arm-3"][k];
            let gear = if self.joints[k].gearbox.is_coupling() {
                "quantity-coupling-loss-power"
            } else {
                "quantity-gearbox-loss-power"
            };
            out.push(SignalInfo::new(format!("{LOSS_PREFIX}joint_{}", motor.id), arm, "quantity-friction-power", "W"));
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
        if self.bending.is_some() {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}arm_bending"),
                "group-upper-arms",
                "quantity-damping-power",
                "W",
            ));
        }
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        for k in 0..3 {
            out.extend(RotaryJoint::friction_infos(JOINT_CONTACTS[k], ["arm-1", "arm-2", "arm-3"][k]));
        }
    }
}

/// The ids of the arms' friction contacts (`<id>.friction_<part>`), in the motors' order.
const JOINT_CONTACTS: [&str; 3] = ["joint.1", "joint.2", "joint.3"];

impl Machine for Delta {
    /// Each arm on its hinge with its rod pair as one uniform rod on ball joints, the platform kept level on three
    /// slides, and each rod's end pinned to the platform: at the pose with all three arms level.
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        use sim_core::model::{AxisJoint, Body, Joint, Model, Motor, Pin};
        let Legs { e, la, lb, .. } = self.legs;
        if self.broken.is_some() || self.drag.is_some() {
            return Err("error-export-coupled");
        }
        // Level arms put every elbow at the radius e + la; the rods have to reach from there to the centre.
        let drop = lb * lb - (e + la) * (e + la);
        if drop <= 0.0 {
            return Err("error-export-delta-pose");
        }
        let drop = drop.sqrt();
        let turn = |c: f64, s: f64| [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
        let mut model = Model { gravity: self.g, ..Default::default() };
        let [m_arm, cg, i_arm] = self.upper_arm;
        let m_elbow = self.m_elbow - self.forearm_share * self.m_forearms;
        // The arm with its elbow block, a point at its end; only the inertia about the hinge acts.
        let mass = m_arm + m_elbow;
        let com = (m_arm * cg + m_elbow * la) / mass;
        let inertia = i_arm + m_elbow * la * la - mass * com * com;
        let mut pins = Vec::new();
        for (i, (c, s)) in self.legs.azimuth.into_iter().enumerate() {
            let drive = &self.joints[i];
            let joint = AxisJoint {
                name: format!("j{}", i + 1),
                axis: [0.0, 1.0, 0.0],
                range: Some(drive.range),
                viscous: drive.friction.viscous,
                coulomb: drive.friction.coulomb,
                ..Default::default()
            };
            let arm = model.bodies.len();
            model.bodies.push(Body {
                name: format!("arm-{}", i + 1),
                parent: None,
                rot: turn(c, s),
                pos: [self.base_radius * c, self.base_radius * s, 0.0],
                mass,
                com: [com, 0.0, 0.0],
                inertia: [[0.0, 0.0, 0.0], [0.0, inertia, 0.0], [0.0, 0.0, inertia]],
                joint: Joint::Axis(joint),
                payload: false,
            });
            // The rod's x runs from the elbow inwards and down to the platform.
            let (across, down) = ((e + la) / lb, drop / lb);
            let bar = self.m_forearms * lb * lb / 12.0;
            model.bodies.push(Body {
                name: format!("rods-{}", i + 1),
                parent: Some(arm),
                rot: [[-across, 0.0, down], [0.0, 1.0, 0.0], [-down, 0.0, -across]],
                pos: [la, 0.0, 0.0],
                mass: self.m_forearms,
                com: [0.5 * lb, 0.0, 0.0],
                inertia: [[self.rod_spin, 0.0, 0.0], [0.0, bar, 0.0], [0.0, 0.0, bar]],
                joint: Joint::Ball,
                payload: false,
            });
            pins.push((arm + 1, [lb, 0.0, 0.0]));
            model.motors.push(Motor {
                per: vec![(arm, drive.ratio())],
                inertia: drive.rotor_inertia,
                viscous: drive.shaft.viscous,
                coulomb: drive.shaft.coulomb,
            });
        }
        let platform = model.bodies.len();
        let rods_on_it = 3.0 * ((1.0 - self.forearm_share) * self.m_forearms - self.m_rod_middle);
        let still = AxisJoint::default();
        model.bodies.push(Body {
            pos: [0.0, 0.0, -drop],
            joint: Joint::Free3,
            ..Body::sliding("platform", None, self.m_platform - rods_on_it, still)
        });
        let payload = self.payload_share * self.m_payload;
        if payload > 0.0 {
            model.bodies.push(Body::payload(platform, payload, [0.0; 3], [[0.0; 3]; 3]));
        }
        model.loops = pins.into_iter().map(|(body, at)| Pin { body, at, onto: platform }).collect();
        Ok(model)
    }
    fn own_legs(&self) -> bool {
        true
    }
    /// The radii and the arm's and forearms' lengths place the joints in the arm's plane at the radius they have: the arm's
    /// axis can be off along itself and in height, the elbow along it, the platform's joint across and in height, and the axis
    /// can lean about the two lines square to it.
    fn leg_lines(&self, tool: &[f64]) -> Vec<sim_core::Leg> {
        let p = [tool[0], tool[1], tool[2]];
        let Some(t) = self.legs.inverse(p) else { return Vec::new() };
        let up = [0.0, 0.0, 1.0];
        let leg = |i: usize| {
            let (across, (c, s)) = (self.legs.tangent(i), self.legs.azimuth[i]);
            sim_core::Leg {
                motor: i,
                top: self.legs.elbow(i, t[i])[0],
                foot: p,
                top_off: vec![across, up, across],
                foot_off: vec![across, up],
                pivot: [self.legs.e * c, self.legs.e * s, 0.0],
                leans: vec![[c, s, 0.0], up],
            }
        };
        (0..3).map(leg).collect()
    }
    /// The platform (with the payload and the forearms' share), each arm's tube turning with its joint and what sits at
    /// its elbow turning with the elbow (the bend added), the elbow's move out of the arm's plane, the forearms' middles,
    /// and the rotors spinning about the joints' axes. The joints are where they are, at the base radius; the platform's
    /// centre is the tool. With effects.forearm_inertia each forearm pair's spin about its own axis e = u / L (u the
    /// forearm, from the elbow to the platform joint): the angular momentum I s e of `add_spin` (`rod_spin` is s). What
    /// does not move is left out (see `FrameMomentum`).
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        if let Some(pose) = self.loose_pose(s) {
            return Some(self.loose_momentum(s, &pose));
        }
        use sim_components::base::{add_point, add_spin, add_turning};
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let ((t, w), (e, ew), (y, yv)) = (self.arms(s), self.elbows(s), self.lateral(s));
        let (p, pv) = self.platform(s);
        // The forearms as the rods they are, whatever share of their inertia the lumped dynamics put at the elbow: a
        // sixth at each end, two thirds at the middle (as with effects.forearm_inertia), so that their weight sits
        // where the potential has it. What the split puts at the elbow and at the platform beyond those sixths:
        let m_fb = self.m_forearms;
        let at_elbow = (self.forearm_share - 1.0 / 6.0) * m_fb;
        let at_platform = (5.0 / 6.0 - self.forearm_share) * m_fb - self.m_rod_middle;
        add_point(&mut f, self.m_nt() - 3.0 * at_platform, p, pv);
        let rotor_speed = self.rotors(s).1;
        for i in 0..3 {
            let joint = self.legs.to_base(i, [self.base_radius, 0.0, 0.0]);
            let turn = |angle: f64| {
                let (sin, cos) = angle.sin_cos();
                (self.legs.to_base(i, [cos, 0.0, -sin]), self.legs.to_base(i, [-sin, 0.0, -cos]))
            };
            let (dir, ddir) = turn(t[i]);
            add_turning(&mut f, joint, dir, ddir, w[i], self.root_inertia, self.root_moment);
            let (tip, dtip) = turn(e[i]);
            let (tangent, la) = (self.legs.tangent(i), self.legs.la);
            // What turns with the elbow beyond the point at it (the tube's bent share), and the point itself at its
            // moved place with its whole speed. The coupling B theta' e' adds B (theta' + e') about the arm's axis.
            let point = la * la * self.m_elbow;
            add_turning(&mut f, joint, tip, dtip, ew[i], self.tip_inertia - point, self.tip_moment - la * self.m_elbow);
            add_spin(&mut f, cross(dir, ddir), self.tube_coupling, w[i] + ew[i]);
            let elbow: [f64; 3] = std::array::from_fn(|k| joint[k] + la * tip[k] + y[i] * tangent[k]);
            let elbow_speed: [f64; 3] = std::array::from_fn(|k| la * ew[i] * dtip[k] + yv[i] * tangent[k]);
            add_point(&mut f, self.m_elbow - at_elbow, elbow, elbow_speed);
            if self.tube_mass > 0.0 {
                // Out of the plane the tube's sections move by psi(s) y: momentum int(psi) m y' = 3/8 m y' at
                // 11/15 L_a along the arm (int(xi psi) / int(psi)); the moved sections carry the in-plane momentum
                // m L_a (11/40 theta' + 33/140 delta') along the turn, y off the plane. The elbow block twists about the
                // arm's normal with the tube's tip slope.
                use sim_components::beam::{STATIC_SHAPE_MASS, STATIC_SHAPE_PARTICIPATION, STATIC_SHAPE_TIP_SLOPE};
                let m = STATIC_SHAPE_PARTICIPATION * self.tube_mass;
                let at: V3 = std::array::from_fn(|k| joint[k] + TUBE_CENTROID * la * tip[k]);
                add_point(&mut f, m, std::array::from_fn(|k| at[k] + y[i] * tangent[k]), tangent.map(|v| v * yv[i]));
                add_point(&mut f, -m, at, [0.0; 3]);
                let along = self.tube_mass * la * (TUBE_MOMENT * w[i] + STATIC_SHAPE_MASS * (ew[i] - w[i]));
                let off = cross(tangent.map(|v| v * y[i]), dtip.map(|v| v * along));
                (0..3).for_each(|k| f.angular[k] += off[k]);
                add_spin(&mut f, cross(tip, tangent), self.twist_inertia, STATIC_SHAPE_TIP_SLOPE * yv[i] / la);
            }
            let at_platform = self.legs.to_base(i, [self.platform_radius, 0.0, 0.0]);
            let middle: [f64; 3] = std::array::from_fn(|k| 0.5 * (elbow[k] + p[k] + at_platform[k]));
            add_point(&mut f, 2.0 / 3.0 * m_fb, middle, std::array::from_fn(|k| 0.5 * (elbow_speed[k] + pv[k])));
            add_spin(&mut f, tangent, self.joints[i].rotor_inertia, rotor_speed[i]);
            if self.rod_spin > 0.0 {
                let u = sub(p, self.legs.elbows_moved(e, y)[i]);
                let rod = u.map(|v| v / self.legs.lb);
                add_spin(&mut f, rod, self.rod_spin, self.rod_spin_at(i, (e, y, ew, yv), p, pv));
            }
        }
        // An obstacle's push on the platform is not in the outside force: a compliant base takes it through the tool's
        // shift (`base::Based`), and here it pushed the base a second time.
        f.external_at = p;
        Some(f)
    }
    /// Of a base that shifts, the slopes of `frame_momentum`'s linear momentum: the arm's by its speed, the elbow's by its
    /// own (the arm's and the bend's) and by its move out of the plane, the platform with the rods' share through the
    /// Jacobians.
    fn speed_momenta(
        &self,
        s: &[f64],
        speeds: &[usize],
        nu: Option<&[f64; 6]>,
        out: &mut [[f64; 6]],
        _turning: &mut [f64],
    ) -> bool {
        if nu.is_some() || self.loose_pose(s).is_some() {
            return false;
        }
        out.fill([0.0; 6]);
        let ((t, _), (e, _), (y, _)) = (self.arms(s), self.elbows(s), self.lateral(s));
        let (_, j, jy) = self.pose_moved(e, y);
        // The rods whole: a sixth of each at its elbow (`tip_moment`, `m_elbow` have the split's), the middle's two thirds
        // half with either end.
        let beyond = self.m_nt() - 3.0 * ((5.0 / 6.0 - self.forearm_share) * self.m_forearms - self.m_rod_middle);
        let (carried, middle) = (beyond + self.m_forearms, self.m_forearms / 3.0);
        let at_elbow = (self.forearm_share - 1.0 / 6.0) * self.m_forearms;
        let sideways = self.m_elbow - at_elbow
            + middle
            + if self.tube_mass > 0.0 {
                sim_components::beam::STATIC_SHAPE_PARTICIPATION * self.tube_mass
            } else {
                0.0
            };
        for i in 0..3 {
            let turn = |angle: f64| {
                let (sin, cos) = angle.sin_cos();
                self.legs.to_base(i, [-sin, 0.0, -cos])
            };
            let (root, tip, tangent) = (turn(t[i]), turn(e[i]), self.legs.tangent(i));
            let of_tip = self.tip_moment + self.legs.la * (middle - at_elbow);
            let elbow: V3 = std::array::from_fn(|k| of_tip * tip[k] + carried * j[k][i]);
            let add = sim_components::base::add_momentum;
            add(speeds, out, 3 + i, std::array::from_fn(|k| self.root_moment * root[k] + elbow[k]));
            if self.bending.is_some() {
                let at = self.bend_at();
                add(speeds, out, at + 3 + i, elbow);
                add(speeds, out, at + 9 + i, std::array::from_fn(|k| sideways * tangent[k] + carried * jy[k][i]));
            }
        }
        true
    }
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        // (A broken rod's platform moves on its own: the base asks the energy.)
        if self.loose_pose(s).is_some() {
            return false;
        }
        let mut all = sim_components::base::SpeedMass::new(speeds, out);
        let ((elbows, w), (y, _)) = (self.elbows(s), self.lateral(s));
        if self.bending.is_some() {
            // The elbows go at the arms' speeds and their bends' (`held_energy`): the arms' three, the bends', the moves'.
            let (mass, ..) = self.load_n::<6>(elbows, y, [0.0; 3], [0.0; 3], self.m_nt(), false);
            let at = self.bend_at();
            let rates: [usize; 9] = std::array::from_fn(|i| if i < 6 { [3, at][i / 3] + i } else { at + 3 + i });
            let of = |i: usize| if i < 3 { i } else { i - 3 };
            all.add(&rates, |r, c| {
                let own = match (r < 3, c < 3) {
                    _ if of(r) != of(c) || r > 5 || c > 5 => 0.0,
                    (true, true) => self.root_inertia + 2.0 * self.tube_coupling,
                    (false, false) => 0.0,
                    _ => self.tube_coupling,
                };
                mass[of(r)][of(c)] + own
            });
        } else {
            let mass = self.load_at(elbows, w, self.m_nt(), true).0;
            all.add(&[3, 4, 5], |r, c| mass[r][c]);
        }
        for (k, joint) in self.joints.iter().enumerate() {
            if self.elastic {
                all.add_own(9 + k, joint.rotor_inertia);
            } else {
                all.add_own(3 + k, joint.reflected_inertia());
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

    /// NaN where the pose is out of reach: the controller never asks for one (see `unreachable`).
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        let t = self.legs.inverse([tool[0], tool[1], tool[2]]).unwrap_or([f64::NAN; 3]);
        for k in 0..3 {
            motors[k] = self.joints[k].ratio() * t[k];
        }
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let i = self.ratios();
        let p = self.legs.forward([motors[0] / i[0], motors[1] / i[1], motors[2] / i[2]]).unwrap_or([f64::NAN; 3]);
        tool[..3].copy_from_slice(&p);
    }

    fn state_len(&self) -> usize {
        self.bend_at()
            + if self.bending.is_some() { 12 } else { 0 }
            + self.broken.as_ref().map_or(0, |b| b.loose.states())
    }
    fn loose_states(&self) -> Option<usize> {
        self.loose_at()
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        // The elbows at the pose; the joints short of them by the arms' bend under the weight.
        let (t, gravity, bend, lateral) = self.rest_at([tool[0], tool[1], tool[2]], self.m_nt());
        state.clear();
        state.extend(t);
        state.extend([0.0; 3]);
        for k in 0..3 {
            let joint = &self.joints[k];
            // At rest the gearbox holds the arm against gravity and the stops.
            let out = -gravity[k] - joint.output_torque(t[k], 0.0);
            let rotor =
                joint.ratio() * (t[k] + if self.elastic { joint.gearbox.static_twist_at(t[k], out) } else { 0.0 });
            if self.elastic {
                state.push(rotor);
            }
            torque[k] = joint.ripple.invert(out / joint.ratio(), rotor);
        }
        // Rotor speeds and brakes at rest; the bend still.
        state.resize(self.bend_at(), 0.0);
        if self.bending.is_some() {
            state.extend(bend);
            state.extend([0.0; 3]);
            state.extend(lateral);
        }
        state.resize(self.state_len(), 0.0);
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        if !self.elastic {
            let (acc, ..) = self.rigid_solve(s, torque);
            let (_, rotor_speed) = self.rotors(s);
            let brakes = self.brakes(s);
            out[..3].copy_from_slice(&s[3..6]);
            out[3..6].copy_from_slice(&acc);
            for k in 0..3 {
                out[6 + k] = self.joints[k].brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).1;
            }
            self.other_rates(s, acc, out);
            return;
        }
        let (t, w) = self.arms(s);
        let (mass, velocity, gravity) = self.joint_load(s);
        let mut rhs = [0.0; 3];
        for k in 0..3 {
            let joint = &self.joints[k];
            let gear = self.gear_torque(k, s);
            let (rotor_acc, brake_rate) =
                joint.rotor_under(torque[k], s[6 + k], s[9 + k], gear, s[12 + k], self.brake_engaged);
            rhs[k] = gear.output + gravity[k] - velocity[k] + joint.output_torque(t[k], w[k]);
            out[6 + k] = s[9 + k];
            out[9 + k] = rotor_acc;
            out[12 + k] = brake_rate;
        }
        let acc = inverse(&mass).map_or([f64::NAN; 3], |inv| mul(&inv, rhs));
        out[..3].copy_from_slice(&s[3..6]);
        out[3..6].copy_from_slice(&acc);
        self.other_rates(s, acc, out);
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (p, v) = self.platform(s);
        pos[..3].copy_from_slice(&p);
        vel[..3].copy_from_slice(&v);
    }
    /// The arms turn at the speed, their bend (in and out of their planes) standing still.
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let ((t, _), (y, _)) = (self.elbows(s), self.lateral(s));
        let (_, j, _) = self.pose_moved(t, y);
        let w = inverse(&j).map_or([f64::NAN; 3], |inv| mul(&inv, [vel[0], vel[1], vel[2]]));
        s[3..6].copy_from_slice(&w);
        if self.bending.is_some() {
            let at = self.bend_at();
            s[at + 3..at + 6].fill(0.0);
            s[at + 9..at + 12].fill(0.0);
        }
        if self.elastic {
            for k in 0..3 {
                s[9 + k] = self.joints[k].ratio() * w[k];
            }
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (rotor, speed) = self.rotors(s);
        pos[..3].copy_from_slice(&rotor);
        vel[..3].copy_from_slice(&speed);
    }

    /// Rigid, loss-free, at rest: M theta'' - Q_g at the arm over the ratio, plus the rotor's own J_rotor i theta''.
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        let t = self.legs.inverse([pos[0], pos[1], pos[2]]).unwrap_or([f64::NAN; 3]);
        let (mass, _, gravity) = self.load(t, [0.0; 3]);
        let (_, j) = self.pose(t);
        let arm_acc = inverse(&j).map_or([f64::NAN; 3], |inv| mul(&inv, [acc[0], acc[1], acc[2]]));
        let at_arm = mul(&mass, arm_acc);
        for k in 0..3 {
            let joint = &self.joints[k];
            out[k] = (at_arm[k] - gravity[k]) / joint.ratio() + joint.rotor_inertia * joint.ratio() * arm_acc[k];
        }
    }

    /// With the speed: θ̇ = J⁻¹ ṗ, θ̈ = J⁻¹ (p̈ − J_x⁻¹ w), and at the arm M θ̈ + v − Q_g (`load`: with the lumped
    /// forearms that is I_b θ̈ + m_nt Jᵀ p̈ − Q_g; with rods their middles' too), over the ratio, plus the rotor's own
    /// J_rotor i θ̈. The links rigid.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let p = [pos[0], pos[1], pos[2]];
        let t = self.legs.inverse(p).unwrap_or([f64::NAN; 3]);
        let (_, j) = self.pose(t);
        let inv = inverse(&j).unwrap_or([[f64::NAN; 3]; 3]);
        let (pv, pa) = ([vel[0], vel[1], vel[2]], [acc[0], acc[1], acc[2]]);
        let w = mul(&inv, pv);
        let bend = self.legs.velocity_term(t, p, w, pv).unwrap_or([f64::NAN; 3]);
        let arm_acc = mul(&inv, std::array::from_fn(|i| pa[i] - bend[i]));
        let (mass, velocity, gravity) = self.load(t, w);
        // The rigid model is loss-free: a platform drag is friction, which `load` puts in the velocity term for the
        // dynamics, and is taken out again here. What stays is quadratic in the speed, as the time-optimal planner reads
        // it: a sliding friction of 5 N read as d v^2 from its value at speed 1 grew ninefold at speed 3, and held the
        // tool's turn on a path to 15 rad/s where its motor allows 39.
        let drag = self.drag_torque(t, w);
        let at_arm = mul(&mass, arm_acc);
        for k in 0..3 {
            let joint = &self.joints[k];
            out[k] = (at_arm[k] + velocity[k] + drag[k] - gravity[k]) / joint.ratio()
                + joint.rotor_inertia * joint.ratio() * arm_acc[k];
        }
    }

    /// The rigid model at a steady speed, θ̇ = J⁻¹ ṗ: per arm the joint's friction f(θ̇) and the platform drag's
    /// −Jᵀ F through the gearbox as `rigid_solve` takes them, (f − drag) / (i loss), plus the motor shaft's friction (with
    /// the gearbox's drag) at i θ̇. The gearbox's loss factor is the one of what it passes at rest, the weight's −Q_g
    /// with the friction, as in `rigid_solve` (of the torque going in: `linkage::steady_loss`), and on all of it: the
    /// weight's lossless torque is the rigid feedforward's, so what the loss adds to it is part of what this returns
    /// (as the linkage's, the trait's rule: the load goes through the efficiencies where the motor drives). The same holds
    /// for the speed's own torque at the arm, M θ̈ + v at p̈ = 0 (the feedforward's, loss-free): the loss is taken of it
    /// with the rest, and what it adds is returned here. The brake is released and the stops are not touched in a move.
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let p = [pos[0], pos[1], pos[2]];
        let t = self.legs.inverse(p).unwrap_or([f64::NAN; 3]);
        let (_, j) = self.pose(t);
        let inv = inverse(&j).unwrap_or([[f64::NAN; 3]; 3]);
        let pv = [vel[0], vel[1], vel[2]];
        let w = mul(&inv, pv);
        let bend = self.legs.velocity_term(t, p, w, pv).unwrap_or([f64::NAN; 3]);
        let arm_acc = mul(&inv, bend.map(|b| -b));
        let (mass, velocity, gravity) = self.load(t, w);
        let drag = self.drag_torque(t, w);
        let at_mass = mul(&mass, arm_acc);
        for k in 0..3 {
            let joint = &self.joints[k];
            let moving = at_mass[k] + velocity[k] + drag[k];
            let at_arm = joint.friction.torque(w[k]) - drag[k];
            let passed = moving + at_arm - gravity[k];
            let loss = crate::linkage::steady_loss(&joint.gearbox, passed, w[k]);
            out[k] = joint.shaft.torque(joint.ratio() * w[k]) + (passed / loss - moving + gravity[k]) / joint.ratio();
        }
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    /// The push acts on the platform, the tool (`push`, in `joint_load` and `distal`): its generalised forces P^T F on the coordinates its place
    /// moves with, whose power F . v is the platform's speed times it.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.tool_push = [force[0], force[1], force[2]];
        true
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, substeps: u32) -> u32 {
        let (t, w) = self.arms(s);
        let rods = self.broken.as_ref().map_or(1, |b| b.loose.substeps(dt, substeps));
        (0..t.len()).map(|k| self.joints[k].stop_substeps(t[k], w[k], dt)).max().unwrap_or(1).max(rods)
    }

    fn fall(&mut self, s: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        if self.broken.as_ref().is_some_and(|b| !b.loose.fallen.is_empty()) {
            let (around, g) = (sim_components::collision::Bodies::among(self, s, around), self.g);
            let pieces = self.broken.iter_mut().flat_map(|b| &mut b.loose.fallen);
            pieces.for_each(|(_, piece)| piece.advance(dt, g, &around));
        }
    }
    /// The gearboxes, in the order of `thermal_parts`.
    /// The gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`).
    fn after_step(&mut self, s: &mut [f64], _dt: f64) {
        self.loose_step(s);
        if self.elastic {
            for k in 0..3 {
                self.joints[k].gearbox.commit(s[6 + k], s[k]);
            }
        }
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        self.joints.iter().enumerate().map(|(k, j)| (k, &j.gearbox.loose)).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        self.joints.iter_mut().map(|j| &mut j.gearbox.loose).collect()
    }
    fn memory(&self) -> Vec<f64> {
        sim_components::mech::Gearbox::anchors(self.joints.iter().map(|j| &j.gearbox))
    }
    fn set_memory(&mut self, memory: &[f64]) {
        sim_components::mech::Gearbox::set_anchors(self.joints.iter_mut().map(|j| &mut j.gearbox), memory)
    }

    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let drives = self.motors.iter().map(|m| sim_core::FaultPart {
            id: format!("drive.{}", m.id),
            kinds: vec!["shear"],
            needs: Some("joint_elasticity"),
        });
        drives.chain(self.break_parts()).collect()
    }

    /// A drive train shears from severity 0.5 up (a break has no half): its gearbox passes no torque either way, the arm
    /// is free (gravity, its joint's friction and stops) and the motor turns on its own, held by its brake if it is on.
    /// A rod or an arm breaks: `broken`.
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        if let Some(done) = self.set_break(part, kind, severity) {
            return done;
        }
        let Some(k) = self.motors.iter().position(|m| part.strip_prefix("drive.") == Some(m.id)) else {
            return false;
        };
        if kind != "shear" {
            return false;
        }
        self.sheared[k] = severity >= 0.5;
        true
    }
    fn fault_event(&mut self, state: &mut [f64], _part: &str, _kind: &str, _severity: f64) {
        self.come_loose(state);
    }
    fn breakage(&self) -> Vec<f64> {
        self.broken.as_ref().map_or(Vec::new(), |b| b.loose.pieces())
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.broken.iter_mut().for_each(|b| b.loose.set_pieces(breakage));
    }

    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some(law) = &self.thermal else { return };
        let geared: Vec<usize> = self.geared().collect();
        for (k, rise) in geared.into_iter().zip(rises) {
            self.joints[k].gearbox.efficiency = law.gearbox_efficiency(*rise);
            self.joints[k].shaft.set_oil(law.viscosity_factor(*rise));
        }
    }

    /// What the gearboxes can sag at rest anywhere in the working range (`rest_sag`): 0.73 mm with the SP+ 100 and its
    /// typical 2.25 arcmin (the simulation at rest puts the motors' pose up to 0.66 mm off the tool's at the rim's lower
    /// edge between two arms); 2.30 mm with the NRB080's 9 arcmin before 14 November 2026, and until 13 November a
    /// fixed 1.5 mm, which 9 arcmin outgrew. Its arms rest at one side of their backlash; the bound takes either.
    fn setpoint_slack(&self) -> f64 {
        self.rest_slack
    }

    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        if tool.len() != 3 {
            return Some("error-target-out-of-range");
        }
        let p = [tool[0], tool[1], tool[2]];
        if !self.in_envelope(&p, slack) {
            return Some("error-delta-outside-envelope");
        }
        let Some(t) = self.legs.inverse(p) else { return Some("error-delta-out-of-reach") };
        if (0..3).any(|k| t[k] < self.joints[k].range.0 || t[k] > self.joints[k].range.1) {
            return Some("error-delta-joint-stop");
        }
        match self.legs.jacobian(t, p) {
            Some(j) if condition_number(&j) <= self.max_condition => None,
            _ => Some("error-delta-singularity"),
        }
    }

    /// Of the arm angles, elbows out, as the signal `kinematics.condition` and the check against
    /// `workspace.max_condition_number`.
    fn condition(&self, tool: &[f64]) -> Option<f64> {
        let p = [tool[0], tool[1], tool[2]];
        let j = self.legs.inverse(p).and_then(|t| self.legs.jacobian(t, p));
        Some(j.map_or(f64::INFINITY, |j| condition_number(&j)))
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for (k, motor) in self.motors.iter().enumerate() {
            let arm = ["arm-1", "arm-2", "arm-3"][k];
            out.push(SignalInfo::new(format!("arm.{}.angle", motor.id), arm, "quantity-arm-angle", "rad"));
            out.push(SignalInfo::new(
                format!("gearbox.{}.output_torque", motor.id),
                motor.key,
                "quantity-gearbox-torque",
                "N m",
            ));
        }
        out.push(SignalInfo::new("kinematics.condition", "group-kinematics", "quantity-condition-number", ""));
        self.effect_infos(&mut out);
        out
    }

    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (t, _) = self.arms(s);
        let gear = self.gear_output(s, torque);
        for k in 0..3 {
            out.extend([t[k], gear[k]]);
        }
        // A loose platform is no longer placed by the arms.
        let placed = self.loose_pose(s).is_none().then(|| condition_number(&self.pose(self.elbows(s).0).1));
        out.push(placed.unwrap_or(f64::INFINITY));
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(&self.losses(s, torque).powers[..self.loss_count()]);
    }

    /// The three arms' bearing friction, rotary contacts (N m over rad/s at the arm).
    fn friction_contacts(&self) -> Vec<sim_core::FrictionContact> {
        (0..3)
            .map(|k| sim_core::FrictionContact { id: JOINT_CONTACTS[k], owner_key: ["arm-1", "arm-2", "arm-3"][k] })
            .collect()
    }
    fn friction_rotary(&self, _i: usize) -> bool {
        true
    }
    fn friction_curve(&self, i: usize, speed: f64, _load_scale: f64) -> [f64; 3] {
        self.joints.get(i).map_or([0.0; 3], |j| j.friction_split(speed))
    }
    /// The arm turns at its motor's highest speed over the gearbox's ratio.
    fn friction_speed_limit(&self, i: usize, motor_speed: &[f64]) -> Option<f64> {
        Some(motor_speed.get(i)? / self.joints.get(i)?.ratio())
    }

    /// The gearboxes that are not couplings, by their nodes' ids.
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        self.geared()
            .map(|k| ThermalPart {
                id: self.gearbox_ids[k],
                kind: "gearbox",
                owner_key: self.motors[k].key,
                scene_part: "gearbox",
                scene_index: k,
            })
            .collect()
    }

    /// On the platform the push of each forearm pair: together they hold it against its weight, the telescope's friction and
    /// what pushes on the tool.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<Arrow>) {
        if self.loose_pose(s).is_some() {
            return;
        }
        let ((p, v), acc) = (self.platform(s), sim_components::base::tool_rates(self, s, torque));
        let held = self.drag.as_ref().map_or([0.0; 3], |drag| drag.force(p, v));
        let up = |i| if i == 2 { self.g } else { 0.0 };
        let needed = std::array::from_fn(|i| self.m_nt() * (acc[i] + up(i)) - self.tool_push[i] - held[i]);
        sim_components::base::rod_arrows(&sim_components::base::rod_pairs(&self.rod_lines(s)), needed, out);
    }

    fn scene(&self, s: &[f64], out: &mut Scene) {
        self.draw(s, out);
        if out.exaggeration != 1.0 && self.bending.is_some() && self.loose_pose(s).is_none() {
            // The same with the arms straight, from which the bend is drawn larger.
            let (mut still, mut rest) = (s.to_vec(), Scene::default());
            still[self.bend_at()..self.bend_at() + 12].fill(0.0);
            self.draw(&still, &mut rest);
            out.enlarge(&rest);
        }
    }

    /// The platform's centre: the machine's frame is the scene's.
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        Some([tool_pose[0], tool_pose[1], tool_pose[2]])
    }

    /// The platform and the payload under it, where `scene` draws them, without drawing the rest: the live check asks
    /// for them every base step; a loose platform's as it tumbles. The rods and arms are
    /// `collision_capsules`.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        if let Some(pose) = self.loose_pose(s) {
            // The tilted plate's bars are among the capsules.
            let parts = self.on_platform([0.0; 3]).into_iter().map(|p| p.carried(&pose.rot, pose.at));
            return sim_core::scene::scene_boxes(&parts.collect::<Vec<_>>(), &["payload"]);
        }
        let p = self.platform(s).0;
        sim_core::scene::scene_boxes(&self.on_platform(p), &["platform", "payload"])
    }

    /// The six forearm rods and the three upper arms, each the capsule along the segment `scene` draws, of half its
    /// width: exact for a round rod of that width, and no wider than the drawn strip anywhere along it.
    fn collision_capsules(&self, s: &[f64]) -> Vec<sim_core::Capsule> {
        let ((t, _), (y, _)) = (self.elbows(s), self.lateral(s));
        let mut out = Vec::new();
        for [from, to] in self.rod_lines(s).into_iter().flatten() {
            out.push(sim_core::Capsule { from, to, radius: ROD_WIDTH / 2.0 });
        }
        for k in 0..3 {
            let (from, to) = self.arm_line(k, t, y);
            out.push(sim_core::Capsule { from, to, radius: ARM_WIDTH / 2.0 });
        }
        if let Some(pose) = self.loose_pose(s) {
            out.extend(sim_components::loose::Loose::plate(&pose, 2.4 * self.platform_radius.max(0.03), 0.03));
        }
        out
    }

    /// With effects.joint_elasticity: per arm its gearbox's spring (K1) between the rotor and the rest of the motor's
    /// rigid inertia at the pose, over the ratio squared. The arms' bending (effects.link_elasticity) is left out.
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        if !self.elastic {
            return Vec::new();
        }
        let whole = sim_components::control::rigid_inertias(self, tool_pose);
        self.joints.iter().zip(whole).map(|(j, whole)| j.train(whole)).collect()
    }

    /// The lowest of `modes`: the gearboxes' springs (effects.joint_elasticity) and the arms' bending in and out of
    /// their planes (effects.link_elasticity), in series where both are on. At the centre the lowest is sideways
    /// (twice).
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.modes_at(tool_pose, false).first().map(|mode| mode.0)
    }

    /// The mode of `resonance_hz`: the joints' turns in the arm angles, the bend (elbow less joint) in the bend states,
    /// the elbows' moves out of the arms' planes in theirs, rotors still; scaled so that the platform's largest travel
    /// along an axis is 1 m.
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        let (hz, _, v) = self.modes_at(tool_pose, false).into_iter().next()?;
        let p = [tool_pose[0], tool_pose[1], tool_pose[2]];
        let (j, jy) = self.legs.jacobians(self.legs.inverse(p)?, [0.0; 3], p)?;
        let (root, tip) = ([v[0], v[1], v[2]], [v[3], v[4], v[5]]);
        let moves = if v.len() == 9 { [v[6], v[7], v[8]] } else { [0.0; 3] };
        let (a, b) = (mul(&j, tip), mul(&jy, moves));
        let largest = (0..3).fold(0f64, |m, k| m.max((a[k] + b[k]).abs()));
        let mut shape = vec![0.0; self.state_len()];
        shape[..3].copy_from_slice(&root.map(|v| v / largest));
        if self.bending.is_some() {
            let at = self.bend_at();
            for k in 0..3 {
                shape[at + k] = (tip[k] - root[k]) / largest;
                shape[at + 6 + k] = moves[k] / largest;
            }
        }
        Some((hz, shape))
    }

    /// Every mode of `modes_at` with its damping ratio: 3 with the gearboxes' springs alone (one per arm), 6 with the
    /// arms' bending alone (in and out of their planes), 9 with both.
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.modes_at(tool_pose, false).into_iter().map(|(hz, damping, _)| Mode { hz, damping }).collect()
    }
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        let shape = |v: &[f64]| {
            let mut shape = vec![0.0; self.state_len()];
            shape[..3].copy_from_slice(&v[..3]);
            if self.bending.is_some() {
                for k in 0..3 {
                    shape[self.bend_at() + k] = v[3 + k] - v[k];
                    shape[self.bend_at() + 6 + k] = v[6 + k];
                }
            }
            shape
        };
        let modes = self.modes_at(tool_pose, false).into_iter();
        modes.map(|(hz, damping, v)| (Mode { hz, damping }, shape(&v))).collect()
    }

    /// `modes` with the gearboxes' hysteresis stiffness added (K1 + sigma): the frequencies of a small ringing.
    fn modes_small_amplitude(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.modes_at(tool_pose, true).into_iter().map(|(hz, damping, _)| Mode { hz, damping }).collect()
    }
}

/// The tube's mode, the static shape psi = (3 xi^2 - xi^3) / 2 along the arm (xi = s / L_a, consistent with
/// k_b = 3 E I / L_a, `beam::STATIC_SHAPE_MASS`): int(xi psi) = 11/40 over int(psi) = 3/8, 11/15, where its momentum out
/// of the plane acts; int(xi psi) itself, the tube's in-plane momentum that moves with its turn.
const TUBE_CENTROID: f64 = sim_components::beam::STATIC_SHAPE_MOMENT / sim_components::beam::STATIC_SHAPE_PARTICIPATION;
const TUBE_MOMENT: f64 = sim_components::beam::STATIC_SHAPE_MOMENT;

/// The forearm rods' width and the upper arms', as drawn and as collision capsules (twice their radius), m.
const ROD_WIDTH: f64 = 0.012;
const ARM_WIDTH: f64 = 0.04;

#[cfg(test)]
mod tests {
    use super::arm_modes;

    /// Each arm on its own gearbox: with rigid arms the root (inertia I = 0.5) and the elbow's share of the rest
    /// (D = 1 kg m^2, uncoupled between the arms) ride the gearbox's spring together, w^2 = k / (I + D) per arm. For
    /// k = 900, 1500, 2400 N m/rad: 600, 1000, 1600 1/s^2, lowest first, where one stiffness for all three would have
    /// given three equal modes.
    #[test]
    fn each_arm_has_its_own_gearbox_stiffness_in_the_modes() {
        let distal: Vec<Vec<f64>> = (0..3).map(|r| (0..3).map(|c| if r == c { 1.0 } else { 0.0 }).collect()).collect();
        let modes = arm_modes((0.5, 0.0), &distal, Some([1500.0, 900.0, 2400.0]), None, None);
        let w2: Vec<f64> = modes.iter().map(|m| m.0).collect();
        assert_eq!(w2.len(), 3, "{w2:?}");
        for (found, by_hand) in w2.iter().zip([600.0, 1000.0, 1600.0]) {
            assert!((found - by_hand).abs() < 1e-6 * by_hand, "{w2:?}");
        }
    }
    /// A sheared drive train leaves its arm on a spring of 1e-3 N m/rad: that arm's own turn is a mode at w^2 = k / (I + D) = 1e-3 / 1.5, a
    /// hundredth of a hertz, and the two others are as they were with their own gearbox: 600 and 1000.
    #[test]
    fn a_free_arm_leaves_the_other_arms_modes_as_they_were_and_turns_at_almost_no_frequency() {
        let distal: Vec<Vec<f64>> = (0..3).map(|r| (0..3).map(|c| if r == c { 1.0 } else { 0.0 }).collect()).collect();
        let modes = arm_modes((0.5, 0.0), &distal, Some([900.0, 1500.0, super::FREE_ARM_STIFFNESS]), None, None);
        let w2: Vec<f64> = modes.iter().map(|m| m.0).collect();
        assert_eq!(w2.len(), 3, "{w2:?}");
        for (found, by_hand) in w2.iter().zip([super::FREE_ARM_STIFFNESS / 1.5, 600.0, 1000.0]) {
            assert!((found - by_hand).abs() < 1e-6 * by_hand, "{w2:?}");
        }
    }

    /// The tube's coupling B of root and elbow (effects.arm_tube_inertia) in the modes: per arm the root J_r = 0.002 and
    /// the elbow's share D = 0.05 kg m^2 joined by B = 0.005, the gearbox k_g = 1000 and the bend k_b = 3000 N m/rad:
    /// K = [[k_g + k_b, -k_b], [-k_b, k_b]] against M = [[J_r, B], [B, D]], so
    /// (J_r D - B^2) w^4 - ((k_g + k_b) D + k_b J_r + 2 k_b B) w^2 + k_g k_b = 0, each root three times (three alike
    /// arms, uncoupled).
    #[test]
    fn the_tubes_coupling_joins_root_and_elbow_in_the_modes() {
        let (jr, d, b, kg, kb) = (0.002, 0.05, 0.005, 1000.0, 3000.0);
        let distal: Vec<Vec<f64>> = (0..3).map(|r| (0..3).map(|c| if r == c { d } else { 0.0 }).collect()).collect();
        let modes = arm_modes((jr, b), &distal, Some([kg; 3]), Some(kb), None);
        let (qa, qb, qc) = (jr * d - b * b, (kg + kb) * d + kb * jr + 2.0 * kb * b, kg * kb);
        let root = (qb * qb - 4.0 * qa * qc).sqrt();
        let (low, high) = ((qb - root) / (2.0 * qa), (qb + root) / (2.0 * qa));
        let w2: Vec<f64> = modes.iter().map(|m| m.0).collect();
        assert_eq!(w2.len(), 6, "{w2:?}");
        for (k, found) in w2.iter().enumerate() {
            let by_hand = if k < 3 { low } else { high };
            assert!((found - by_hand).abs() < 1e-9 * by_hand, "{w2:?} against {low}, {high}");
        }
    }
}
