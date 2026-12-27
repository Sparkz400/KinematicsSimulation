//! Four-arm delta of the Quattro / H4 type (Pierrot's H4, the Adept/Omron Quattro): four motor-driven arms on the base
//! at 90 degrees, arm k along the azimuth (k - 1) 90 degrees, each carrying a parallelogram of two forearms down to a
//! travelling plate in two parts. Arms 1 and 2 carry part A, arms 3 and 4 part B. The tool is x, y, z and its turn c
//! about +z.
//!
//! Which arms share a part: two neighbouring ones. A parallelogram keeps its plate end parallel to its elbow's axis,
//! leaving the part one turn, about that axis; two neighbouring arms' axes are at right angles, so a part on them cannot
//! turn at all. Two opposite arms' axes are parallel and would leave a part free to turn about them.
//!
//! The two parts slide against each other along the horizontal d = (1, -1, 0) / sqrt 2, each by the half slide h from
//! the tool's point the other way: part A at p - h d, part B at p + h d. A pinion between a rack on each part rolls by
//! h / r_p, its centre on a carriage that the parts guide between them stays at the tool's point p, and a gear stage of
//! ratio i_p turns the tool: c = kappa h, kappa = i_p / r_p (`Plate`). d is across the line between the parts: along it,
//! d = (1, 1, 0) / sqrt 2, the slide would move the four forearms' ends as the plate's descent does at the centre, and
//! the Jacobian would be singular there.
//!
//! Kinematics in x = (p, h), leg k at azimuth phi_k, side sigma_k (-1 on part A, +1 on part B), the plate parts' radius
//! folded into e = base radius - plate radius as on the D3, theta_k the arm angle (0 horizontal, positive down):
//!
//! ```text
//! elbow     c_k = R_z(phi_k) (e + L_a cos theta, 0, -L_a sin theta)
//! end       q_k = p + sigma_k h d
//! constraint |q_k - c_k|^2 = L_b^2
//! inverse   per leg the D3's closed form at q_k (elbow out)
//! forward   Newton on the four constraints from the D3's trilateration of legs 1 to 3 at h = 0 (the lower point)
//! Jacobian  J_x x' = J_q theta', J_x row k (u_k, sigma_k u_k . d), u_k = q_k - c_k, J_q = diag(u_k . dc_k/dtheta_k)
//!           J_x x'' = J_q theta'' + w, w_k = theta_k'^2 (u_k . c_k'') - |q_k' - c_k' theta_k'|^2
//! ```
//!
//! Dynamics, by virtual work as the D3's (Codourey 1998, Olsson 2009): each forearm pair's mass split, a share r at the
//! elbow and 1 - r at its plate part (or, with effects.forearm_inertia, a rigid rod: a sixth at each end, two thirds
//! at its middle, and its spin about its own axis), and every body a point with its Jacobian P (3 x 4) in the arm
//! angles: the parts, m_part + 2 (1 - r) m_fb each, with P = J_p -+ d J_h; the carriage and the payload at p; the tool's
//! turn, I_t c'^2 / 2 = I_t kappa^2 h'^2 / 2; the arms about their joints. Each body adds m P^T P to M, m P^T a0 to
//! the velocity term (a0 its acceleration at no arm acceleration) and -m g P_z to the gravity:
//!
//! ```text
//! M(theta) theta'' = tau_gear + Q_g - v + tau_joint
//! ```
//!
//! With effects.amplifier_compliance the tool is a body of its own, its angle phi on the amplifier's spring
//! (`Amplifier`, with effects.amplifier_backlash a dead band in it): tau_a = k (kappa h - phi) + c (kappa h' - phi'),
//! I_t phi'' = tau_a, and the arms feel -kappa J_h^T tau_a. Each joint is a `RotaryJoint` (gearbox with stiffness,
//! backlash and efficiency, motor with friction, ripple and brake, joint friction, stops), as on the D3.
//!
//! With effects.arm_bending each upper arm bends as the D3's does (effects.link_elasticity there): in the plane it turns
//! in, the elbow turns by delta_i against the arm's root on a spring k_b = 3 E I / L_a (a cantilever's tip deflection as
//! a turn about the shoulder) with a damper; out of it, the elbow moves by y_i along its axis on the tube's lateral
//! spring k_l = 3 E I / L_a^3 with a damper, E I the arm tube's (`[upper_arm]` tube_outer_diameter_m, tube_wall_m,
//! youngs_modulus_pa: I = pi (D^4 - (D - 2 s)^4) / 64). The tube (I_arm, m_arm l_cg) stays with the root, at the joint's angle
//! theta; the elbow block and the forearms' share, and all beyond, move with the elbow angle e = theta + delta and the
//! moves y: the forearm constraint is |q_k - c_k - y_k a_k|^2 = L_b^2 (a_k the elbow's axis), so
//! J_x x' = J_q e' + J_y y', J_y = diag(u_k . a_k), and w gains -|q' - c' e' - a y'|^2 (`Legs::velocity_term_on`).
//! The load beyond the tubes is 8 coordinates (e, y) with the same bodies as before on their Jacobian P (4 x 8):
//! M_d q'' = Q_d - v_d - (k_b delta + c_b delta', k_l y + c_l y') - kappa P_h^T tau_a, and the joints carry the root
//! alone: I_arm theta'' = tau_gear + g m_arm l_cg cos theta + k_b delta + c_b delta'. Energy: the root's and the
//! distal kinetic energy, the springs' (k_b delta^2 + k_l y^2) / 2, the weights; the dampers' power is the loss
//! `arm_bending`.
//!
//! With effects.arm_tube_inertia as well, the tube bends in the static shape of a cantilever under a tip load,
//! psi = (3 xi^2 - xi^3) / 2 (psi(L_a) = 1), the mode consistent with the springs' 3 E I (Rayleigh), as the D3's.
//! The tube is as much of the arm's mass as its inertia allows a uniform tube, m = min(m_arm, 3 I_arm / L_a^2), the
//! rest a hub on the shoulder's axis. 33/140 of its mass (int psi^2) moves with the elbow's bend, so 33/140 m L_a^2 of
//! its inertia and 3/8 m L_a of its first moment (int psi) go from the root to the elbow; out of its plane 33/140 of its
//! mass moves with the elbow's move y, and the elbow block turns with the tube's tip slope, 3/2 y / L_a, about the arm's
//! normal: its twist inertia (`mass.elbow_twist_inertia_kgm2`, and the forearms' share at the rods' ends, half the
//! spacing off its middle) counts J (1.5 / L_a)^2 on y. The tube's kinetic energy in the plane, its sections at
//! s theta' + psi(s) L_a delta', is m L_a^2 (theta'^2 / 3 + 2 int(xi psi) theta' delta' + int(psi^2) delta'^2) / 2,
//! int(xi psi) = 11/40: in the root's and the elbow's angles theta and e = theta + delta that is
//! I_r theta'^2 / 2 + B theta' e' + 33/280 m L_a^2 e'^2 with B = (11/40 - 33/140) m L_a^2 and
//! I_r = I_arm - 33/140 m L_a^2 - 2 B. The coupling B joins the joints' equation to the elbows':
//! (I_r - B^2 (M_d^-1)_ee) theta'' = tau + f_r - B (M_d^-1 f_d)_e (`joint_load_at`), then M_d q'' = f_d - B theta'' on
//! the elbows' rows (`bend_rates`). (Moving only the mode's share of the inertia without B, as the D3 once did (it takes
//! B the same way now, `sim-netlist`'s spatial delta), puts the root's inertia with the elbow held some 40 % low in the
//! gearboxes' modes.) Until 22 November the tube took the first exact mode's shape (int phi^2 = 1/4, int phi = 0.3915,
//! int(xi phi) = 0.2844, tip slope 1.3765) with the static stiffness: against the exact Euler-Bernoulli cantilever with
//! the elbow at its tip (`beam::cantilever_first_frequency`) the arm's mode read 0.95 % low, and its sag under its own
//! weight and the elbow's 2.3 % high; with the static shape +0.23 % and exact.

//!
//! A forearm rod broken (`Machine::set_fault`: `rod.1` to `rod.8`, `rod_break`, from severity 0.5; 2 k - 1 and 2 k hang on arm k)
//! leaves the plate where the arms put it. Its seven rods hold what can move, the place p, the slide h and the plate's three turns:
//! a whole pair k lets the plate turn only about an axis at right angles to n_k = u_k x a_k (both rods keep their length:
//! u_k . (w x a_k) = 0), and the n_k of the three whole pairs span all directions as long as the rods lean (at the centre
//! det = 2 u_v^2 u_h, u_v and u_h the forearm's upright and level part). So w = 0, and the rod left of the broken pair holds its arm's
//! constraint alone. (The 3-axis delta has two whole pairs left, and its platform tilts.) What the fault does is the rod's mass, off
//! the elbow, the plate part and between (`rod_lost`), and that rod's fall. A second rod, or an arm, would let the plate go; that is
//! refused.

use sim_components::chain::{Last, Lu};
use sim_components::fallen::Fallen;
use sim_components::joint::RotaryJoint;
use sim_components::lengths::Lengths;
use sim_components::loose::Loose;
use sim_components::mech::ThermalFeedback;
use sim_core::{
    Arrow, AxisInfo, Config, ConfigError, ENERGY_PARTS, LOSS_PREFIX, Label, Machine, MachineEntry, Mode, MotorInfo,
    Part, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "delta-h4",
    key: "machine-delta-h4",
    default_config: include_str!("../default.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: include_str!("../design.toml"),
    build,
    suite_configs,
};

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 7] = [
    "joint_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "holding_brake",
];

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(H4::new(cfg)?))
}

/// The start pose and the cycle's targets moved by `dz` in z, the tool's turn kept.
fn lowered(cfg: &mut Config, dz: f64) {
    let s = cfg.f64s("start.pose").unwrap();
    cfg.set_text(&format!("start.pose = [{:?}, {:?}, {:?}, {:?}]", s[0], s[1], s[2] + dz, s[3])).unwrap();
    let segments: Vec<String> = cfg
        .array("cycle.segment")
        .unwrap()
        .iter()
        .map(|s| {
            let t: Vec<f64> = s["target"].as_array().unwrap().iter().map(|v| v.as_float().unwrap()).collect();
            format!(
                "{{ target = [{:?}, {:?}, {:?}, {:?}], dwell_s = {:?}, payload = {} }}",
                t[0],
                t[1],
                t[2] + dz,
                t[3],
                s["dwell_s"].as_float().unwrap(),
                s["payload"].as_bool().unwrap()
            )
        })
        .collect();
    cfg.set_text(&format!("cycle.segment = [{}]", segments.join(", "))).unwrap();
}

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 5] = [
    // The rotor without its brake, as the hand calculations have it.
    "motor.rotor_inertia_kgm2 = 2.7e-4",
    "mass.upper_arm_kg = 1.4",
    "mass.upper_arm_cg_m = 0.25",
    "mass.upper_arm_inertia_kgm2 = 0.117",
    "mass.forearm_rod_spin_inertia_kgm2 = 1.8e-5",
];

/// The shipped config with `HAND_VALUES`: the gearbox's drag and lost motion and the shaft's breaking away, on here since
/// before `sim_core::testkit::by_hand` came, are in the tests' hand calculations.
pub fn hand_config() -> Config {
    let mut cfg = ENTRY.config();
    HAND_VALUES.iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    for damping in ["gearbox.damping_nm_s_rad", "joint.stop_damping_nm_s_rad", "plate.amplifier_damping_nm_s_rad"] {
        cfg.set_text(&format!("{damping} = 0.0")).unwrap();
    }
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload; the elastic ones with the amplifier's spring (and
/// its backlash) and, with the payload, part heating and the temperature feedback (no loss, so the gearboxes stay at
/// ambient).
///
/// As on the D3, their working range, start pose and cycle lie lower than the default's, here by 200 mm (top 950 mm
/// below the shoulders, the suite's middle pose 1175 mm down): held by constant motor torques, as the suite holds it
/// for 10 s after a pulse, the plate is unstable in its vertical mode in the upper part of the range, where its weight
/// pulls harder through the Jacobian the further it sinks (the potential's second derivative, by hand at the centre with
/// the lumped forearms, 9.8 kg of weight on the plate: -4.7 N m/rad at 975 mm down, +5.45 at 1175 mm; see
/// `the_vertical_mode_under_constant_torques_is_unstable_high_up`). The drives' position loops hold it.
fn suite_configs() -> Vec<Config> {
    let mut out = Vec::new();
    for (elastic, payload) in [(false, true), (false, false), (true, true), (true, false)] {
        let mut cfg = lossless_config();
        cfg.set_text("workspace.top_z_m = -0.95").unwrap();
        lowered(&mut cfg, -0.2);
        cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
        cfg.set_text(&format!("effects.amplifier_compliance = {elastic}")).unwrap();
        cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
        cfg.set_text(&format!("effects.part_heating = {}", elastic && payload)).unwrap();
        cfg.set_text(&format!("effects.thermal_feedback = {}", elastic && payload)).unwrap();
        out.push(cfg);
    }
    out
}

type V3 = [f64; 3];
type V4 = [f64; 4];
type M4 = [[f64; 4]; 4];
/// Mass matrix, velocity term and gravity in N coordinates: the arm angles (4) and with effects.arm_bending the elbows'
/// moves out of the arms' planes (8).
type LoadN<const N: usize> = ([[f64; N]; N], [f64; N], [f64; N]);
/// In the arm angles.
type Load = LoadN<4>;
/// A pose x = (p, h) of the plate, with its Jacobians by the elbow angles and by the elbows' moves out of the planes.
type Pose = (V4, M4, M4);

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

#[cfg(test)]
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

fn dot4(a: V4, b: V4) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
}

fn mul4(m: &M4, v: V4) -> V4 {
    std::array::from_fn(|r| dot4(m[r], v))
}

/// Solves m x = b by Gaussian elimination with partial pivoting; `None` where m is singular.
fn solve4(m: &M4, b: V4) -> Option<V4> {
    Lu::new(m)?.solve(b)
}

/// The inverse of a 4 x 4 matrix, column by column as `solve4` finds each, eliminated once; `None` where it is singular.
fn inverse4(m: &M4) -> Option<M4> {
    Lu::new(m)?.inverse()
}

/// A point mass m into `load`: its Jacobian jm (3 x N), its acceleration am at no acceleration of the coordinates, its
/// weight down z at g.
fn add_point<const N: usize>(load: &mut LoadN<N>, m: f64, jm: &[[f64; N]; 3], am: V3, g: f64) {
    for r in 0..N {
        for c in 0..N {
            load.0[r][c] += m * (0..3).map(|k| jm[k][r] * jm[k][c]).sum::<f64>();
        }
        load.1[r] += m * (0..3).map(|k| jm[k][r] * am[k]).sum::<f64>();
        load.2[r] -= m * g * jm[2][r];
    }
}

/// A turn with inertia `inertia` at the rate row . q' into `load`, its acceleration a0 at no acceleration of the
/// coordinates: no weight.
fn add_turn<const N: usize>(load: &mut LoadN<N>, inertia: f64, row: [f64; N], a0: f64) {
    for r in 0..N {
        for c in 0..N {
            load.0[r][c] += inertia * row[r] * row[c];
        }
        load.1[r] += inertia * row[r] * a0;
    }
}

/// The arms' modes with the motors held (by their position loops), as the D3's `arm_modes` for four arms: per arm the
/// gearbox's spring k_g from the motor to the arm's root (inertia `root`; `k_gear` one per arm), the bending spring k_b
/// from the root to the elbow, and the rest of the machine as the mass matrix `distal` (8 x 8) in the elbow angles and
/// the elbows' moves out of the arms' planes, each on its lateral spring k_l; `coupling` the tube's inertia that joins
/// each root to its elbow (`H4::tube_coupling`). `None` for a rigid spring (infinite
/// stiffness: the two ends one body). The coordinates are (roots, elbow angles, elbow moves), the flexibility per arm
/// K^-1 = [[1/k_g, 1/k_g], [1/k_g, 1/k_g + 1/k_b]] (root, elbow) and 1/k_l; with M = L L^T (Cholesky) the eigenvalues
/// mu = 1/w^2 of the symmetric L^T K^-1 L, by Jacobi rotations, the shape v = K^-1 L z / mu. A rigid connection has
/// mu = 0 and is no mode. Gravity's stiffness and the stops are left out. Returns w^2 and the shape per mode, lowest
/// first.
fn arm_modes(
    (root, coupling): (f64, f64),
    distal: &[Vec<f64>],
    k_gear: Option<V4>,
    k_bend: f64,
    k_lateral: f64,
) -> Vec<(f64, Vec<f64>)> {
    let (fb, fl) = (1.0 / k_bend, 1.0 / k_lateral);
    let n = 4 + distal.len();
    let (mut m, mut f) = (vec![vec![0.0; n]; n], vec![vec![0.0; n]; n]);
    for i in 0..4 {
        m[i][i] = root;
        (m[i][4 + i], m[4 + i][i]) = (coupling, coupling);
        let fg = k_gear.map_or(0.0, |k| 1.0 / k[i]);
        (f[i][i], f[i][4 + i], f[4 + i][i], f[4 + i][4 + i]) = (fg, fg, fg, fg + fb);
        f[8 + i][8 + i] = fl;
    }
    for (r, row) in distal.iter().enumerate() {
        m[4 + r][4..].copy_from_slice(row);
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

/// The 2-norm condition number of the 4 x 4 Jacobian in (x, y, z, h): the square root of the largest over the smallest
/// eigenvalue of J^T J. In h, the half slide, a part moves as far as the plate does in x, y or z: the tool's turn c,
/// in rad, would weigh by the amplifier's ratio instead.
pub fn condition_number(j: &M4) -> f64 {
    sim_components::chain::condition_number(j.as_flattened(), 4, 4)
}

/// An elbow at its arm's angle and its move y along its axis a (`Legs::elbows_at`): its place, its first and second
/// derivative by the angle, and a.
#[derive(Debug, Clone, Copy)]
struct Elbow {
    at: V3,
    d1: V3,
    d2: V3,
    axis: V3,
}

/// Which side of the slide each leg's plate part is on: -1 for part A (arms 1 and 2), +1 for part B (arms 3 and 4).
pub const SIDE: [f64; 4] = [-1.0, -1.0, 1.0, 1.0];

/// The leg geometry and the kinematics, apart from masses and drives.
#[derive(Debug, Clone)]
pub struct Legs {
    /// Base radius less plate radius, upper arm, forearm.
    pub e: f64,
    pub la: f64,
    pub lb: f64,
    /// cos and sin of the legs' azimuths, 0, 90, 180 and 270 degrees.
    pub azimuth: [(f64, f64); 4],
    /// The direction the parts slide along, d.
    pub slide: V3,
    /// What each upper arm and each forearm pair is too long by (`sim_components::lengths`), m.
    longer: [V4; 2],
}

impl Legs {
    pub fn new(e: f64, la: f64, lb: f64) -> Self {
        let azimuth = [0.0f64, 90.0, 180.0, 270.0].map(|deg| (deg.to_radians().cos(), deg.to_radians().sin()));
        let s = std::f64::consts::FRAC_1_SQRT_2;
        Self { e, la, lb, azimuth, slide: [s, -s, 0.0], longer: [[0.0; 4]; 2] }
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
        let la = self.la + self.longer[0][i];
        [
            self.to_base(i, [self.e + la * c, 0.0, -la * s]),
            self.to_base(i, [-la * s, 0.0, -la * c]),
            self.to_base(i, [-la * c, 0.0, la * s]),
        ]
    }

    /// The direction of leg i's elbow axis: the rods of a pair are apart along it.
    pub fn tangent(&self, i: usize) -> V3 {
        self.to_base(i, [0.0, 1.0, 0.0])
    }

    /// Where leg i's forearm pair meets its plate part at x = (p, h), the plate radius folded into e.
    pub fn end(&self, i: usize, x: V4) -> V3 {
        std::array::from_fn(|k| x[k] + SIDE[i] * x[3] * self.slide[k])
    }

    /// The elbows at arm angles t, each moved by y_i along its tangent (the arms bent out of their planes).
    pub fn elbows_moved(&self, t: V4, y: V4) -> [V3; 4] {
        self.elbows_at(t, y).map(|e| e.at)
    }

    /// `elbows_moved` with their derivatives by the arm angles, which the kinematics at t and y share.
    fn elbows_at(&self, t: V4, y: V4) -> [Elbow; 4] {
        std::array::from_fn(|i| {
            let ([c, d1, d2], axis) = (self.elbow(i, t[i]), self.tangent(i));
            Elbow { at: std::array::from_fn(|k| c[k] + y[i] * axis[k]), d1, d2, axis }
        })
    }

    /// Arm angles for x = (p, h), elbows out; `None` out of reach.
    pub fn inverse(&self, x: V4) -> Option<V4> {
        self.inverse_moved(x, [0.0; 4])
    }

    /// `inverse` with the elbows moved by y along their tangents: in the leg's frame the forearm's end is y_i nearer.
    pub fn inverse_moved(&self, x: V4, moved: V4) -> Option<V4> {
        let mut out = [0.0; 4];
        for (i, t) in out.iter_mut().enumerate() {
            let [lx, ly, lz] = self.to_leg(i, self.end(i, x));
            let ly = ly - moved[i];
            let (la, lb) = (self.la + self.longer[0][i], self.lb + self.longer[1][i]);
            let (a, b, c) = (
                -2.0 * la * (lx - self.e),
                2.0 * la * lz,
                (lx - self.e).powi(2) + ly * ly + lz * lz + la * la - lb * lb,
            );
            let d = a * a + b * b - c * c;
            if !(d >= 0.0) {
                return None;
            }
            // tan(t/2) = (-b - sqrt d) / (c - a) = (a + c) / (sqrt d - b): the second where the first's terms cancel
            // (b < 0, the plate below the arms; near a = c it lost 2e-11 rad).
            *t = 2.0 * if b < 0.0 { (a + c) / (d.sqrt() - b) } else { (-b - d.sqrt()) / (c - a) }.atan();
        }
        Some(out)
    }

    /// x = (p, h) for arm angles: Newton on the four constraints, from the lower point at a forearm's length from the
    /// first three elbows (h = 0). `None` where the legs cannot be assembled with the forearms down from the elbows.
    pub fn forward(&self, t: V4) -> Option<V4> {
        self.forward_moved(t, [0.0; 4])
    }

    /// `forward` with the elbows moved by y along their tangents.
    pub fn forward_moved(&self, t: V4, moves: V4) -> Option<V4> {
        self.forward_on(&self.elbows_at(t, moves)).map(|(x, _)| x)
    }

    /// `forward` from the elbows, and J_x there (`constraint_on`).
    fn forward_on(&self, elbows: &[Elbow; 4]) -> Option<(V4, M4)> {
        let c: [V3; 3] = std::array::from_fn(|i| elbows[i].at);
        // Short of reach at h = 0 the start is the three elbows' plane; Newton goes on from there.
        let start = sim_components::chain::lower_of_three_spheres(c, self.lb, true)?;
        self.newton(elbows, [start[0], start[1], start[2], 0.0], None)
    }

    /// `forward` by Newton from `x`: J_x dx = -(|u_k|^2 - L_b^2) / 2.
    pub fn forward_from(&self, t: V4, x: V4) -> Option<V4> {
        self.newton(&self.elbows_at(t, [0.0; 4]), x, None).map(|(x, _)| x)
    }

    /// `forward_from` from the elbows, and J_x there, by Newton. A step under 1e-8 m is the last: the next would be its
    /// square over the legs' length, under 1e-15 m. With `chord`, J_x^-1 at a place about a millimetre off (`Anchor`), that
    /// serves instead of J_x's own while each step is a hundredth of the one before, to a step under 1e-12 m.
    fn newton(&self, elbows: &[Elbow; 4], mut x: V4, mut chord: Option<&M4>) -> Option<(V4, M4)> {
        let lb2 = self.longer[1].map(|by| (self.lb + by) * (self.lb + by));
        let mut jx = self.constraint_on(elbows, x);
        let mut last = f64::INFINITY;
        for _ in 0..50 {
            let r: V4 = std::array::from_fn(|k| {
                let u = [jx[k][0], jx[k][1], jx[k][2]];
                -0.5 * (dot(u, u) - lb2[k])
            });
            let dx = match chord {
                Some(inverse) => inverse.map(|row| (0..4).map(|k| row[k] * r[k]).sum()),
                None => solve4(&jx, r)?,
            };
            for k in 0..4 {
                x[k] += dx[k];
            }
            jx = self.constraint_on(elbows, x);
            let step = dx.iter().fold(0.0f64, |s, v| s.max(v.abs()));
            if step < if chord.is_some() { 1e-12 } else { 1e-8 } {
                break;
            }
            if last.is_finite() && !(step < 1e-2 * last) {
                chord = None;
            }
            last = step;
        }
        (0..4)
            .all(|k| {
                let u = [jx[k][0], jx[k][1], jx[k][2]];
                (dot(u, u) - lb2[k]).abs() < 1e-9 * lb2[k] && u[2] < 0.0
            })
            .then_some((x, jx))
    }

    /// J_x (rows: the forearm vectors u_k = q_k - c_k - y_k a_k and sigma_k u_k . d) with the elbows moved by y along their
    /// axes a_k.
    fn constraint_on(&self, elbows: &[Elbow; 4], x: V4) -> M4 {
        std::array::from_fn(|k| {
            let u = sub(self.end(k, x), elbows[k].at);
            [u[0], u[1], u[2], SIDE[k] * dot(u, self.slide)]
        })
    }

    /// The Jacobian J[i][j] = dx_i / dtheta_j, x = (p, h), at arm angles t and x; `None` at a direct singularity.
    pub fn jacobian(&self, t: V4, x: V4) -> Option<M4> {
        self.jacobians(t, [0.0; 4], x).map(|(j, _)| j)
    }

    /// x's Jacobians by the arm angles and by the elbows' moves y along their axes, with the elbows moved by y:
    /// J_x^-1 J_q and J_x^-1 diag(u_k . a_k).
    pub fn jacobians(&self, t: V4, y: V4, x: V4) -> Option<(M4, M4)> {
        let elbows = self.elbows_at(t, y);
        Self::jacobians_on(&elbows, &self.constraint_on(&elbows, x))
    }

    /// `jacobians` from the elbows and J_x (`constraint_on`): J_q's diagonal is u_k . dc_k/dt.
    fn jacobians_on(elbows: &[Elbow; 4], jx: &M4) -> Option<(M4, M4)> {
        let inv = inverse4(jx)?;
        let scaled = |along: fn(&Elbow) -> V3| -> M4 {
            let d: V4 = std::array::from_fn(|k| dot([jx[k][0], jx[k][1], jx[k][2]], along(&elbows[k])));
            std::array::from_fn(|i| std::array::from_fn(|j| inv[i][j] * d[j]))
        };
        Some((scaled(|e| e.d1), scaled(|e| e.axis)))
    }

    /// J' theta' = J_x^-1 w: the acceleration of x at arm speeds `wt` and no arm acceleration, x moving at `xv`.
    pub fn velocity_term(&self, t: V4, x: V4, wt: V4, xv: V4) -> Option<V4> {
        self.velocity_term_on(&self.elbows_at(t, [0.0; 4]), x, wt, [0.0; 4], xv)
    }

    /// `velocity_term` with the elbows moved by y and moving at yv along their axes, which stay as they are:
    /// w_k = theta_k'^2 (u_k . c_k'') - |q_k' - c_k' theta_k' - a_k y_k'|^2.
    fn velocity_term_on(&self, elbows: &[Elbow; 4], x: V4, wt: V4, yv: V4, xv: V4) -> Option<V4> {
        let jx = self.constraint_on(elbows, x);
        let w: V4 = std::array::from_fn(|k| {
            let Elbow { d1, d2, axis: a, .. } = elbows[k];
            let rel: V3 =
                std::array::from_fn(|i| xv[i] + SIDE[k] * xv[3] * self.slide[i] - d1[i] * wt[k] - a[i] * yv[k]);
            wt[k] * wt[k] * dot([jx[k][0], jx[k][1], jx[k][2]], d2) - dot(rel, rel)
        });
        solve4(&jx, w)
    }

    /// The two rods of leg i's forearm pair, elbow end to plate end, at arm angle t and x, as drawn: `spacing` apart
    /// along the elbow's axis, their ends at the base radius (the legs' elbow is at e, `r` the plate radius added back)
    /// and at the plate part's.
    pub fn rods(&self, i: usize, t: f64, x: V4, r: f64, spacing: f64) -> [(V3, V3); 2] {
        self.rods_moved(i, t, 0.0, x, r, spacing)
    }

    /// `rods` with the elbow moved by y along its axis (the arm bent out of its plane).
    pub fn rods_moved(&self, i: usize, t: f64, y: f64, x: V4, r: f64, spacing: f64) -> [(V3, V3); 2] {
        let (c, sn) = self.azimuth[i];
        let (at, tg) = (self.elbow(i, t)[0], self.tangent(i));
        let elbow: V3 = std::array::from_fn(|k| at[k] + y * tg[k]);
        let end = self.end(i, x);
        let half = [-0.5 * spacing * sn, 0.5 * spacing * c, 0.0];
        let (arm_end, plate_end) =
            ([elbow[0] + r * c, elbow[1] + r * sn, elbow[2]], [end[0] + r * c, end[1] + r * sn, end[2]]);
        [-1.0, 1.0].map(|side| {
            (
                std::array::from_fn(|k| arm_end[k] + side * half[k]),
                std::array::from_fn(|k| plate_end[k] + side * half[k]),
            )
        })
    }
}

/// The amplifier's spring between the slide and the tool (effects.amplifier_compliance), at the tool: N m/rad, N m s/rad,
/// and half its play (effects.amplifier_backlash; 0 without), rad.
#[derive(Debug, Clone, Copy)]
pub struct Amplifier {
    pub stiffness: f64,
    pub damping: f64,
    pub half_backlash: f64,
}

impl Amplifier {
    /// The twist beyond the play, with its sign; 0 within the play.
    fn beyond(&self, twist: f64) -> f64 {
        (twist.abs() - self.half_backlash).max(0.0) * twist.signum()
    }
    fn contact(&self, twist: f64) -> bool {
        self.half_backlash == 0.0 || twist.abs() > self.half_backlash
    }
    /// The torque on the tool at a twist (kappa h - phi) and its rate.
    pub fn torque(&self, twist: f64, rate: f64) -> f64 {
        if self.contact(twist) { self.stiffness * self.beyond(twist) + self.damping * rate } else { 0.0 }
    }
    pub fn energy(&self, twist: f64) -> f64 {
        0.5 * self.stiffness * self.beyond(twist).powi(2)
    }
    pub fn loss_power(&self, twist: f64, rate: f64) -> f64 {
        if self.contact(twist) { self.damping * rate * rate } else { 0.0 }
    }
}

/// The upper arms' bending (effects.arm_bending): in the plane an arm turns in, a turn of the elbow against the root,
/// N m/rad and N m s/rad; out of it, a move of the elbow along its axis, N/m and N s/m.
#[derive(Debug, Clone, Copy)]
struct Bending {
    k: f64,
    c: f64,
    k_lateral: f64,
    c_lateral: f64,
}

pub struct H4 {
    legs: Legs,
    lengths: Lengths<4>,
    /// The last pose found (`pose_moved`), by the elbows' angles and moves.
    last: Last<8, Pose>,
    /// The last grid point's place (`anchor`).
    grid: Last<4, (V4, M4, M4, M4)>,
    /// The geometry as configured, for the scene: base and plate radius, the rods' spacing, and how far the carriage's
    /// centre hangs under the plate parts' plane.
    base_radius: f64,
    plate_radius: f64,
    rod_spacing: f64,
    carriage_drop: f64,
    elastic: bool,
    g: f64,
    /// The arm's inertia about its joint and its m_LG, the elbow's share of the forearms included, rotor not.
    arm_inertia: f64,
    arm_moment: f64,
    /// The arm split for its bend: inertia and first moment of the tube (at the root, about the joint) and of what sits
    /// at the elbow (tip: the elbow block and the forearms' share), and the mass that moves with the elbow out of the
    /// arm's plane. The two parts add up to `arm_inertia` and `arm_moment`.
    root_inertia: f64,
    root_moment: f64,
    tip_inertia: f64,
    tip_moment: f64,
    m_lateral: f64,
    /// What sits at the elbow as a point (the elbow block and the forearms' share), and with effects.arm_tube_inertia the
    /// tube's mass and the elbow block's twist inertia (both 0 without it): the frame momentum takes them apart.
    m_elbow: f64,
    tube_mass: f64,
    twist_inertia: f64,
    /// B, the tube's inertia that joins each root to its elbow (effects.arm_tube_inertia, else 0), kg m^2.
    tube_coupling: f64,
    /// effects.arm_bending: the upper arms' bending.
    bending: Option<Bending>,
    /// The mass at each forearm's middle and its rods' spin inertia (both rods; effects.forearm_inertia, else 0).
    m_rod_middle: f64,
    /// Each forearm pair's mass and the share of it the inertia puts at the elbow (a sixth with the rods), for the
    /// weight and the frame momentum, which take the rods as rods: their weight at the middles, half at each end.
    m_forearms: f64,
    forearm_share: f64,
    /// Per leg, the forearm weight the lumped split puts at the elbow beyond the half a rod's weight has there
    /// ((share - 1/2) m_fb; 0 with the rods): the weight takes it from the elbow to the plate's end.
    weight_shift: f64,
    rod_spin: f64,
    /// Each plate part with its forearms' share, the carriage, the payload.
    m_part: f64,
    m_carriage: f64,
    m_payload: f64,
    /// The tool's turn per half slide, c / h, rad/m.
    kappa: f64,
    /// The tool, and the payload's, inertia about the tool's axis.
    j_tool: f64,
    j_payload: f64,
    /// effects.amplifier_compliance.
    amplifier: Option<Amplifier>,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    brake_engaged: bool,
    /// An obstacle's push on the contact coordinates (`Machine::set_tool_force`), as many as `contact_axes`, held until
    /// changed.
    push: [f64; 9],
    joints: [RotaryJoint; 4],
    thermal: Option<ThermalFeedback>,
    /// The working range: radius, top, bottom sphere's centre height and radius; the condition number refused above.
    radius: f64,
    top: f64,
    sphere: (f64, f64),
    max_condition: f64,
    axes: [AxisInfo; 4],
    motors: [MotorInfo; 4],
    /// `Machine::setpoint_slack`, worked out once (`rest_sag`).
    rest_slack: f64,
    /// A broken forearm rod, 0 to 7, and where it has fallen to.
    rod_lost: Option<usize>,
    fallen: Option<Fallen>,
}

// Elastic state: [theta 1..4, omega 1..4, rotor angle 1..4, rotor speed 1..4, brake 1..4], then with
// effects.amplifier_compliance the tool's angle and speed, then with effects.arm_bending the arms' bend (4 turns of the
// elbows against the roots, their 4 rates, the elbows' 4 moves out of the planes, their 4 rates). Rigid: [theta 1..4,
// omega 1..4, brake 1..4], then the tool's and the bend.
const N_ELASTIC: usize = 20;
const N_RIGID: usize = 12;

/// The losses of one moment: per joint its friction, its motor's friction with the brake, its gearbox; the stops, what
/// the ripple gives off, the amplifier's damping, the arms' bending damping; and per joint the gearbox loss as a torque
/// at the rotor.
struct Losses {
    powers: [f64; 16],
    gear_at_rotor: V4,
}

impl H4 {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let base_radius = cfg.positive("geometry.base_radius_m")?;
        let plate_radius = cfg.non_negative("geometry.plate_radius_m")?;
        let (la, lb) = (cfg.positive("geometry.upper_arm_m")?, cfg.positive("geometry.forearm_m")?);
        if lb <= la {
            return Err(ConfigError::Invalid("geometry.forearm_m".into()));
        }
        let share = cfg.non_negative("mass.forearm_elbow_share")?;
        if share > 1.0 {
            return Err(ConfigError::Invalid("mass.forearm_elbow_share".into()));
        }
        let (m_arm, cg, i_arm) = (
            cfg.positive("mass.upper_arm_kg")?,
            cfg.non_negative("mass.upper_arm_cg_m")?,
            cfg.positive("mass.upper_arm_inertia_kgm2")?,
        );
        let (m_elbow, m_fb) = (cfg.non_negative("mass.elbow_kg")?, cfg.non_negative("mass.forearm_pair_kg")?);
        // A rigid rod: a sixth at each end, two thirds at its middle (see the crate's doc).
        let rods = cfg.bool("effects.forearm_inertia")?;
        let (share, middle) = if rods { (1.0 / 6.0, 2.0 / 3.0) } else { (share, 0.0) };
        let elbow = m_elbow + share * m_fb;
        let spin = cfg.non_negative("mass.forearm_rod_spin_inertia_kgm2")?;
        let kappa = cfg.positive("plate.gear_ratio")? / cfg.positive("plate.pinion_radius_m")?;
        let amplifier = Amplifier {
            stiffness: cfg.positive("plate.amplifier_stiffness_nm_rad")?,
            damping: cfg.non_negative("plate.amplifier_damping_nm_s_rad")?,
            half_backlash: 0.5 * cfg.non_negative("plate.amplifier_backlash_rad")?,
        };
        let amplifier = Amplifier {
            half_backlash: if cfg.bool("effects.amplifier_backlash")? { amplifier.half_backlash } else { 0.0 },
            ..amplifier
        };
        let (radius, top) = (cfg.positive("workspace.radius_m")?, cfg.f64("workspace.top_z_m")?);
        let (edge, centre) = (cfg.positive("workspace.height_edge_m")?, cfg.positive("workspace.height_centre_m")?);
        if centre < edge {
            return Err(ConfigError::Invalid("workspace.height_centre_m".into()));
        }
        // The bottom: a sphere through the centre's depth and the edge's ring; flat where both heights are the same.
        let sag = centre - edge;
        let sphere = if sag > 0.0 {
            let r = (radius * radius + sag * sag) / (2.0 * sag);
            (top - centre + r, r)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };
        let joint = RotaryJoint::from_config(cfg)?;
        let axis = |id: &'static str, key: &'static str, min: f64, max: f64| -> Result<AxisInfo, ConfigError> {
            Ok(AxisInfo {
                id,
                key,
                unit: "m",
                min,
                max,
                max_vel: cfg.positive(&format!("axis.{id}.max_velocity_m_s"))?,
                max_acc: cfg.positive(&format!("axis.{id}.max_acceleration_m_s2"))?,
                max_jerk: cfg.positive(&format!("axis.{id}.max_jerk_m_s3"))?,
            })
        };
        let (c_min, c_max) =
            (cfg.f64("axis.c.min_angle_deg")?.to_radians(), cfg.f64("axis.c.max_angle_deg")?.to_radians());
        if c_min >= c_max {
            return Err(ConfigError::Invalid("axis.c.max_angle_deg".into()));
        }
        // effects.arm_bending: a config without the switch reads it as off. The tube stays with the root, the elbow
        // block and the forearms' share sit at the elbow.
        let bending = if cfg.get("effects.arm_bending").is_ok() && cfg.bool("effects.arm_bending")? {
            // The tube a cantilever from the shoulder, round (E I alike both ways): its tip deflection F L^3 / (3 E I)
            // as a turn about the shoulder in the plane, as a move along the elbow's axis out of it.
            let (d, wall) = (cfg.positive("upper_arm.tube_outer_diameter_m")?, cfg.positive("upper_arm.tube_wall_m")?);
            if 2.0 * wall > d {
                return Err(ConfigError::Invalid("upper_arm.tube_wall_m".into()));
            }
            let ei = cfg.positive("upper_arm.youngs_modulus_pa")? * std::f64::consts::PI / 64.0
                * (d.powi(4) - (d - 2.0 * wall).powi(4));
            Some(Bending {
                k: 3.0 * ei / la,
                c: cfg.non_negative("upper_arm.bending_damping_nm_s_rad")?,
                k_lateral: 3.0 * ei / la.powi(3),
                c_lateral: cfg.non_negative("upper_arm.lateral_damping_n_s_m")?,
            })
        } else {
            None
        };
        // effects.arm_tube_inertia (with the bending arms, see the crate's doc); a config without the switch reads it
        // as off.
        let rod_spacing = cfg.non_negative("geometry.forearm_spacing_m")?;
        let (mut root_inertia, mut root_moment, mut tip_inertia, mut tip_moment, mut m_lateral) =
            (i_arm, m_arm * cg, la * la * elbow, la * elbow, elbow);
        let (mut tube_mass, mut twist_inertia, mut tube_coupling) = (0.0, 0.0, 0.0);
        if bending.is_some() && cfg.get("effects.arm_tube_inertia").is_ok() && cfg.bool("effects.arm_tube_inertia")? {
            use sim_components::beam::{STATIC_SHAPE_MASS, STATIC_SHAPE_PARTICIPATION, STATIC_SHAPE_TIP_SLOPE};
            // The tube: as much of the arm's mass as its inertia allows a uniform tube (m L^2 / 3), the rest a hub on
            // the shoulder's axis. The root keeps I_arm - 33/140 m_t L^2 - 2 B >= 0.0571 I_arm.
            let m_tube = m_arm.min(3.0 * i_arm / (la * la));
            let (inertia, moment) = (STATIC_SHAPE_MASS * m_tube * la * la, STATIC_SHAPE_PARTICIPATION * m_tube * la);
            tube_coupling = (TUBE_MOMENT - STATIC_SHAPE_MASS) * m_tube * la * la;
            if moment > root_moment {
                return Err(ConfigError::Invalid("mass.upper_arm_inertia_kgm2".into()));
            }
            (root_inertia, root_moment, tip_inertia, tip_moment) = (
                root_inertia - inertia - 2.0 * tube_coupling,
                root_moment - moment,
                tip_inertia + inertia,
                tip_moment + moment,
            );
            twist_inertia =
                cfg.non_negative("mass.elbow_twist_inertia_kgm2")? + share * m_fb * rod_spacing * rod_spacing / 4.0;
            m_lateral += STATIC_SHAPE_MASS * m_tube + twist_inertia * (STATIC_SHAPE_TIP_SLOPE / la).powi(2);
            tube_mass = m_tube;
        }
        let mut h4 = Self {
            last: Last::default(),
            grid: Last::default(),
            legs: Legs::new(base_radius - plate_radius, la, lb),
            lengths: Lengths::new(cfg, lb)?,
            root_inertia,
            root_moment,
            tip_inertia,
            tip_moment,
            m_lateral,
            m_elbow: elbow,
            tube_mass,
            twist_inertia,
            tube_coupling,
            bending,
            base_radius,
            plate_radius,
            rod_spacing,
            carriage_drop: cfg.non_negative("geometry.carriage_drop_m")?,
            elastic: cfg.bool("effects.joint_elasticity")?,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            arm_inertia: i_arm + la * la * elbow,
            arm_moment: m_arm * cg + la * elbow,
            m_rod_middle: middle * m_fb,
            m_forearms: m_fb,
            forearm_share: share,
            weight_shift: if rods { 0.0 } else { (share - 0.5) * m_fb },
            rod_spin: if rods { 2.0 * spin } else { 0.0 },
            m_part: cfg.non_negative("mass.plate_part_kg")? + 2.0 * (1.0 - share - middle) * m_fb,
            m_carriage: cfg.positive("mass.carriage_kg")?,
            m_payload: if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 },
            kappa,
            j_tool: cfg.positive("tool.inertia_kgm2")?,
            j_payload: if cfg.bool("effects.payload")? { cfg.non_negative("tool.payload_inertia_kgm2")? } else { 0.0 },
            amplifier: cfg.bool("effects.amplifier_compliance")?.then_some(amplifier),
            payload_share: 1.0,
            brake_engaged: false,
            push: [0.0; 9],
            joints: [joint.clone(), joint.clone(), joint.clone(), joint],
            thermal: ThermalFeedback::from_config(cfg)?,
            radius,
            top,
            sphere,
            max_condition: cfg.positive("workspace.max_condition_number")?,
            axes: [
                axis("x", "axis-x", -radius, radius)?,
                axis("y", "axis-y", -radius, radius)?,
                axis("z", "axis-z", top - centre, top)?,
                AxisInfo {
                    id: "c",
                    key: "axis-c",
                    unit: "rad",
                    min: c_min,
                    max: c_max,
                    max_vel: cfg.positive("axis.c.max_velocity_rad_s")?,
                    max_acc: cfg.positive("axis.c.max_acceleration_rad_s2")?,
                    max_jerk: cfg.positive("axis.c.max_jerk_rad_s3")?,
                },
            ],
            motors: [
                MotorInfo { id: "1", key: "motor-arm-1" },
                MotorInfo { id: "2", key: "motor-arm-2" },
                MotorInfo { id: "3", key: "motor-arm-3" },
                MotorInfo { id: "4", key: "motor-arm-4" },
            ],
            rest_slack: 0.0,
            rod_lost: None,
            fallen: None,
        };
        // A clearance in the elbows' pins or ball joints is the arm's play over its length.
        h4.joints.iter_mut().for_each(|j| j.gearbox.loose.pin_lever = Some(la));
        h4.rest_slack = h4.rest_sag();
        // One rod: a second one would let the plate go (see the crate's doc). One taken back (severity below 0.5) is whole.
        let broken: Vec<&str> = cfg.array("fault").map_or(Vec::new(), |all| {
            let breaks = all.iter().filter(|f| f.get("kind").and_then(|v| v.as_str()) == Some("rod_break"));
            let broken = breaks.filter(|f| {
                let severity = f.get("severity");
                severity.is_none_or(|v| v.as_float().or(v.as_integer().map(|i| i as f64)).is_some_and(|s| s >= 0.5))
            });
            broken.filter_map(|f| f.get("part").and_then(|v| v.as_str())).collect()
        });
        if let Some(second) = broken.iter().find(|part| **part != broken[0]) {
            return Err(ConfigError::Part("error-fault-not-modelled", format!("{second}: rod_break")));
        }
        Ok(h4)
    }

    pub fn legs(&self) -> &Legs {
        &self.legs
    }

    /// The tool's turn per half slide, c / h, rad/m.
    pub fn kappa(&self) -> f64 {
        self.kappa
    }

    fn ratio(&self) -> f64 {
        self.joints[0].ratio()
    }

    /// The mass at the tool's point: carriage and, while held, the payload.
    pub fn carried(&self) -> f64 {
        self.m_carriage + self.payload_share * self.m_payload
    }

    /// Each plate part with its forearms' share.
    pub fn part_mass(&self) -> f64 {
        self.m_part
    }

    /// What the tool's turn moves: tool and, while held, the payload.
    pub fn tool_inertia(&self) -> f64 {
        self.j_tool + self.payload_share * self.j_payload
    }

    /// The arm's inertia about its joint and its m_LG (the gravity torque is g m_LG cos theta), rotor not included.
    pub fn arm_inertia(&self) -> f64 {
        self.arm_inertia
    }
    pub fn arm_moment(&self) -> f64 {
        self.arm_moment
    }

    /// x = (p, h) of a tool pose.
    fn coordinates(&self, tool: &[f64]) -> V4 {
        [tool[0], tool[1], tool[2], tool[3] / self.kappa]
    }

    /// Arm angles and speeds of a state: at the joints, the gearboxes' output side.
    fn arms(&self, s: &[f64]) -> (V4, V4) {
        ([s[0], s[1], s[2], s[3]], [s[4], s[5], s[6], s[7]])
    }

    /// Rotor angles and speeds of a state.
    fn rotors(&self, s: &[f64]) -> (V4, V4) {
        if self.elastic {
            ([s[8], s[9], s[10], s[11]], [s[12], s[13], s[14], s[15]])
        } else {
            let i = self.ratio();
            ([s[0] * i, s[1] * i, s[2] * i, s[3] * i], [s[4] * i, s[5] * i, s[6] * i, s[7] * i])
        }
    }

    fn brakes(&self, s: &[f64]) -> V4 {
        let at = if self.elastic { 16 } else { 8 };
        [s[at], s[at + 1], s[at + 2], s[at + 3]]
    }

    /// Where the tool's angle and speed sit in the state with effects.amplifier_compliance.
    fn turn_at(&self) -> usize {
        if self.elastic { N_ELASTIC } else { N_RIGID }
    }

    /// Where the arms' bend sits in the state (effects.arm_bending), after the tool's angle and speed.
    fn bend_at(&self) -> usize {
        self.turn_at() + if self.amplifier.is_some() { 2 } else { 0 }
    }

    /// The arms' bend (the elbow's turn against the arm's root) and its rate; zero with rigid links.
    fn bend(&self, s: &[f64]) -> (V4, V4) {
        if self.bending.is_none() {
            return ([0.0; 4], [0.0; 4]);
        }
        let at = self.bend_at();
        ([s[at], s[at + 1], s[at + 2], s[at + 3]], [s[at + 4], s[at + 5], s[at + 6], s[at + 7]])
    }

    /// The elbows' moves out of the arms' planes, along their axes, and their rates; zero with rigid links.
    fn lateral(&self, s: &[f64]) -> (V4, V4) {
        if self.bending.is_none() {
            return ([0.0; 4], [0.0; 4]);
        }
        let at = self.bend_at() + 8;
        ([s[at], s[at + 1], s[at + 2], s[at + 3]], [s[at + 4], s[at + 5], s[at + 6], s[at + 7]])
    }

    /// The push on the N rates from `at` in the state: its virtual power per unit of each
    /// (`sim_core::tool_force_on_rates`); zero without a push.
    fn pushed<const N: usize>(&self, s: &[f64], at: usize) -> [f64; N] {
        sim_core::tool_force_on_rates(self, s, &self.push[..self.contact_axes()], at..at + N)
            .map_or([0.0; N], |q| std::array::from_fn(|i| q[i]))
    }

    /// The push on the arms: none with bending arms, where it acts beyond the bend (`distal`).
    fn pushed_on_arms(&self, s: &[f64]) -> V4 {
        if self.bending.is_some() { [0.0; 4] } else { self.pushed(s, 4) }
    }

    /// The elbow angles and speeds, which the kinematics take: the arms' plus their bend.
    fn elbows(&self, s: &[f64]) -> (V4, V4) {
        let ((t, w), (b, r)) = (self.arms(s), self.bend(s));
        (std::array::from_fn(|k| t[k] + b[k]), std::array::from_fn(|k| w[k] + r[k]))
    }

    /// x and the Jacobian at arm angles t; NaN where the legs cannot be assembled.
    fn pose(&self, t: V4) -> (V4, M4) {
        let (x, j, _) = self.pose_moved(t, [0.0; 4]);
        (x, j)
    }

    /// `pose` with the elbows moved by y out of the arms' planes, and the Jacobian by those moves.
    fn pose_moved(&self, t: V4, y: V4) -> Pose {
        let key = [t[0], t[1], t[2], t[3], y[0], y[1], y[2], y[3]];
        self.last
            .at(&key, || {
                let elbows = self.legs.elbows_at(t, y);
                let near = self.anchor(t).and_then(|(grid, (x, chord, jq, jy))| {
                    let start = std::array::from_fn(|i| {
                        x[i] + (0..4).map(|k| jq[i][k] * (t[k] - grid[k]) + jy[i][k] * y[k]).sum::<f64>()
                    });
                    self.legs.newton(&elbows, start, Some(&chord))
                });
                let (x, jx) = near.or_else(|| self.legs.forward_on(&elbows))?;
                let (j, jy) = Legs::jacobians_on(&elbows, &jx)?;
                Some((x, j, jy))
            })
            .unwrap_or(([f64::NAN; 4], [[f64::NAN; 4]; 4], [[f64::NAN; 4]; 4]))
    }

    /// The pose at the nearest point of a grid of 1 mrad of the elbows' angles, unmoved: that point, x there, J_x^-1 and
    /// the Jacobians by the angles and by the elbows' moves. Newton starts from it, moved along those (`pose_moved`): from
    /// the angles alone, whatever was asked before.
    fn anchor(&self, t: V4) -> Option<(V4, (V4, M4, M4, M4))> {
        let grid = t.map(|v| (v * 1e3).round() * 1e-3);
        let at = self.grid.at(&grid, || {
            let elbows = self.legs.elbows_at(grid, [0.0; 4]);
            let (x, jx) = self.legs.forward_on(&elbows)?;
            let (jq, jy) = Legs::jacobians_on(&elbows, &jx)?;
            Some((x, inverse4(&jx)?, jq, jy))
        })?;
        Some((grid, at))
    }

    /// The pose at state s: of the elbows' angles (the arms' plus their bend) and moves.
    fn pose_at(&self, s: &[f64]) -> Pose {
        self.pose_moved(self.elbows(s).0, self.lateral(s).0)
    }

    /// The slide's turn kappa h and its rate at state s, the pose (`pose_at`) known.
    fn slide_of(&self, s: &[f64], (x, j, jy): &Pose) -> (f64, f64) {
        let ((_, w), (_, yv)) = (self.elbows(s), self.lateral(s));
        (self.kappa * x[3], self.kappa * (dot4(j[3], w) + dot4(jy[3], yv)))
    }

    /// The amplifier's twist kappa h - phi and its rate; zero without effects.amplifier_compliance.
    fn twist(&self, s: &[f64]) -> (f64, f64) {
        if self.amplifier.is_none() {
            return (0.0, 0.0);
        }
        self.twist_at(s, &self.pose_at(s))
    }

    /// `twist` with the pose (`pose_at`) known.
    fn twist_at(&self, s: &[f64], pose: &Pose) -> (f64, f64) {
        let at = self.turn_at();
        let (slide, rate) = self.slide_of(s, pose);
        (slide - s[at], rate - s[at + 1])
    }

    /// The amplifier's torque on the tool, the pose (`pose_at`) known; zero without effects.amplifier_compliance.
    fn amplifier_torque_at(&self, s: &[f64], pose: &Pose) -> f64 {
        self.amplifier.map_or(0.0, |a| {
            let (twist, rate) = self.twist_at(s, pose);
            a.torque(twist, rate)
        })
    }

    /// The load's mass matrix M, velocity term and gravity Q_g at arm angles t and speeds w: the two plate parts, the
    /// mass `carried` at the tool's point, the tool's turn with the inertia `spin` (0 where the tool is a body of its
    /// own), the rods' middles and spin (effects.forearm_inertia), the arms.
    pub fn load_at(&self, t: V4, w: V4, carried: f64, spin: f64) -> Load {
        let (x, j) = self.pose(t);
        self.load_with(t, x, j, w, carried, spin)
    }

    /// `load_at` with x and the Jacobian known.
    fn load_with(&self, t: V4, x: V4, j: M4, w: V4, carried: f64, spin: f64) -> Load {
        self.load_n::<4>(t, [0.0; 4], (x, j, [[0.0; 4]; 4]), w, [0.0; 4], carried, spin, true)
    }

    /// `load_at` in N coordinates, at the pose (`pose_moved`) of the elbow angles t and moves y: the elbow angles t
    /// (speeds w) and, with N = 8, the elbows' moves y out of the arms' planes along their axes (rates yv). Each body
    /// (the plate's two parts, the carriage and payload, the rods' middles, the tool's turn, and on the moves the
    /// elbows) counts with its Jacobian P (3 x N): m P^T P in the mass matrix, m P^T a0 in the velocity term (a0 its
    /// acceleration at no acceleration of the coordinates), -m g P_z in the gravity. `root` takes the whole arm on the
    /// angles (`arm_inertia`, `arm_moment`), else only what lies beyond the tubes (`tip_inertia`, `tip_moment`: what
    /// the bending springs carry).
    fn load_n<const N: usize>(
        &self,
        t: V4,
        y: V4,
        (x, j, jy): Pose,
        w: V4,
        yv: V4,
        carried: f64,
        spin: f64,
        root: bool,
    ) -> LoadN<N> {
        // x's Jacobian by the coordinates: the elbow angles, then the moves.
        let jx: [[f64; N]; 4] =
            std::array::from_fn(|r| std::array::from_fn(|c| if c < 4 { j[r][c] } else { jy[r][c - 4] }));
        let qv: [f64; N] = std::array::from_fn(|c| if c < 4 { w[c] } else { yv[c - 4] });
        let xv: V4 = std::array::from_fn(|r| (0..N).map(|c| jx[r][c] * qv[c]).sum());
        let elbows = self.legs.elbows_at(t, y);
        let a0 = self.legs.velocity_term_on(&elbows, x, w, yv, xv).unwrap_or([f64::NAN; 4]);
        let d = self.legs.slide;
        // A point at p + side h d: its Jacobian and its acceleration at no acceleration of the coordinates.
        let point = |side: f64| -> ([[f64; N]; 3], V3) {
            (
                std::array::from_fn(|r| std::array::from_fn(|c| jx[r][c] + side * d[r] * jx[3][c])),
                std::array::from_fn(|r| a0[r] + side * d[r] * a0[3]),
            )
        };
        let mut load = ([[0.0; N]; N], [0.0; N], [0.0; N]);
        for side in [-1.0, 1.0] {
            let (jp, ap) = point(side);
            add_point(&mut load, self.m_part, &jp, ap, self.g);
        }
        let (jp, ap) = point(0.0);
        add_point(&mut load, carried, &jp, ap, self.g);
        add_turn(&mut load, spin * self.kappa * self.kappa, jx[3], a0[3]);
        let (inertia, moment) =
            if root { (self.arm_inertia, self.arm_moment) } else { (self.tip_inertia, self.tip_moment) };
        for i in 0..4 {
            load.0[i][i] += inertia;
            load.2[i] += self.g * moment * t[i].cos();
            if N == 8 {
                // Along its axis the elbow mass has no acceleration at none of the coordinates', and no weight.
                load.0[4 + i][4 + i] += self.m_lateral;
            }
            if self.weight_shift != 0.0 {
                // The lumped forearms' weight at their middles: the split's excess at the elbow weighs on the plate end.
                let shift = self.weight_shift * self.rods_left(i);
                load.2[i] -= self.g * shift * self.legs.la * t[i].cos();
                let (jq, _) = point(SIDE[i]);
                (0..N).for_each(|c| load.2[c] -= shift * self.g * jq[2][c]);
            }
            // With a rod broken its pair is half of it: the share it put at the elbow and at the plate part comes off.
            let left = self.rods_left(i);
            if left < 1.0 {
                let (la, [at_elbow, at_plate]) = (self.legs.la, self.rod_ends());
                load.0[i][i] -= la * la * at_elbow;
                load.2[i] -= self.g * la * at_elbow * t[i].cos();
                if N == 8 {
                    load.0[4 + i][4 + i] -= at_elbow;
                }
                let (jq, aq) = point(SIDE[i]);
                add_point(&mut load, -at_plate, &jq, aq, self.g);
            }
            if self.m_rod_middle == 0.0 && self.rod_spin == 0.0 {
                continue;
            }
            // The elbow's Jacobian: dc/dtheta on its own angle, its axis on its move; c'' = d2 w^2 at no acceleration.
            let Elbow { at: elbow, d1, d2, axis } = elbows[i];
            let (jq, aq) = point(SIDE[i]);
            let je: [[f64; N]; 3] = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    if c == i {
                        d1[r]
                    } else if c == 4 + i {
                        axis[r]
                    } else {
                        0.0
                    }
                })
            });
            let ae = d2.map(|v| v * w[i] * w[i]);
            if self.m_rod_middle > 0.0 {
                let jm = std::array::from_fn(|r| std::array::from_fn(|c| 0.5 * (jq[r][c] + je[r][c])));
                let mean = std::array::from_fn(|k| 0.5 * (aq[k] + ae[k]));
                add_point(&mut load, left * self.m_rod_middle, &jm, mean, self.g);
            }
            if self.rod_spin > 0.0 {
                let ju = std::array::from_fn(|r| std::array::from_fn(|c| jq[r][c] - je[r][c]));
                let accel = std::array::from_fn(|k| aq[k] - ae[k]);
                self.add_spin(&mut load, left * self.rod_spin, axis, sub(self.legs.end(i, x), elbow), &ju, &qv, accel);
            }
        }
        load
    }

    /// The spin of a forearm pair's rods about their own axis into `load`, as the D3's: the parallelogram keeps the
    /// pair's plane through the elbow's axis a and the forearm u, so a rod turns about u as that plane does. With
    /// sigma = a . u, n = a . (u' x u) and L = |u|, the spin is s = -sigma n / (L (L^2 - sigma^2)) = g . q',
    /// g = -sigma / (L (L^2 - sigma^2)) J_u^T (u x a); it adds I g g^T to the mass matrix and
    /// I (s0' g + s J_u^T (u' x u) / L^3) to the velocity term (s0' the spin's rate at no acceleration of the
    /// coordinates, u'' = `accel`).
    #[allow(clippy::too_many_arguments)]
    fn add_spin<const N: usize>(
        &self,
        load: &mut LoadN<N>,
        inertia: f64,
        a: V3,
        u: V3,
        ju: &[[f64; N]; 3],
        w: &[f64; N],
        accel: V3,
    ) {
        let l = self.legs.lb;
        let du: V3 = std::array::from_fn(|r| (0..N).map(|c| ju[r][c] * w[c]).sum());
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
                load.0[r][c] += inertia * g[r] * g[c];
            }
            load.1[r] += inertia * (ds * g[r] + s * (0..3).map(|k| ju[k][r] * turn[k]).sum::<f64>());
        }
    }

    /// How much of arm i's pair of rods is there.
    fn rods_left(&self, i: usize) -> f64 {
        if self.rod_lost.is_some_and(|r| r / 2 == i) { 0.5 } else { 1.0 }
    }

    /// What one rod puts at its elbow and at its plate part, kg.
    fn rod_ends(&self) -> [f64; 2] {
        let elbow = 0.5 * self.forearm_share * self.m_forearms;
        [elbow, 0.5 * (self.m_forearms - self.m_rod_middle) - elbow]
    }

    /// The broken rod as it was when it still hung there: its ends and their velocities.
    fn rod_at(&self, s: &[f64], r: usize) -> [(V3, V3); 2] {
        let ((e, ew), (y, yv), (x, j, jy), i) = (self.elbows(s), self.lateral(s), self.pose_at(s), r / 2);
        let xv: V4 = std::array::from_fn(|r| dot4(j[r], ew) + dot4(jy[r], yv));
        let (d1, a) = (self.legs.elbow(i, e[i])[1], self.legs.tangent(i));
        let (from, to) = self.legs.rods_moved(i, e[i], y[i], x, self.plate_radius, self.rod_spacing)[r % 2];
        [
            (from, std::array::from_fn(|k| d1[k] * ew[i] + a[k] * yv[i])),
            (to, std::array::from_fn(|k| xv[k] + SIDE[i] * xv[3] * self.legs.slide[k])),
        ]
    }

    /// The rigid model's load: the tool turning with the slide.
    fn rigid_load(&self, t: V4, w: V4) -> Load {
        self.load_at(t, w, self.carried(), self.tool_inertia())
    }

    /// What the joints carry at state s: the rigid model's load, or with effects.amplifier_compliance the load without
    /// the tool's turn and the amplifier's torque through the slide, kappa J_h^T tau_a, in the velocity term. With
    /// bending arms only the tubes are on the joints, and the springs' torque stands in for the rest: its weight Q_d in
    /// the gravity, the remainder in the velocity term (so that the torque breakdown shows the weight as gravity).
    fn joint_load(&self, s: &[f64]) -> Load {
        let (t, w) = self.arms(s);
        if self.amplifier.is_none() && self.bending.is_none() {
            return self.rigid_load(t, w);
        }
        self.joint_load_at(s, &self.pose_at(s))
    }

    /// `joint_load` with effects.amplifier_compliance or bending arms, the pose (`pose_at`) known.
    fn joint_load_at(&self, s: &[f64], pose: &Pose) -> Load {
        let (t, w) = self.arms(s);
        if let Some(b) = self.bending {
            let ((e, _), (bend, rate), (y, _)) = (self.elbows(s), self.bend(s), self.lateral(s));
            let (.., tip) = self.load_n::<8>(e, y, *pose, [0.0; 4], [0.0; 4], self.carried(), 0.0, false);
            let mut mass: M4 =
                std::array::from_fn(|r| std::array::from_fn(|c| if r == c { self.root_inertia } else { 0.0 }));
            let gravity = std::array::from_fn(|i| self.g * self.root_moment * t[i].cos() + tip[i]);
            let mut velocity: V4 = std::array::from_fn(|i| tip[i] - b.k * bend[i] - b.c * rate[i]);
            if self.tube_coupling > 0.0 {
                // The elbows' equation solved for them: (I_r - B^2 (M_d^-1)_ee) theta'' = f_r - B (M_d^-1 f_d)_e.
                let (m, f) = self.distal(s, pose, b);
                let inv = Lu::new(&m).and_then(|lu| lu.inverse()).unwrap_or([[f64::NAN; 8]; 8]);
                let bb = self.tube_coupling;
                for r in 0..4 {
                    for c in 0..4 {
                        mass[r][c] -= bb * bb * inv[r][c];
                    }
                    velocity[r] += bb * (0..8).map(|c| inv[r][c] * f[c]).sum::<f64>();
                }
            }
            return (mass, velocity, gravity);
        }
        let (x, j, _) = *pose;
        let mut load = self.load_with(t, x, j, w, self.carried(), 0.0);
        let torque = self.amplifier_torque_at(s, pose);
        for r in 0..4 {
            load.1[r] += self.kappa * j[3][r] * torque;
        }
        load
    }

    /// With bending arms, the rates of the bend states into `out`, from the joints' acceleration `acc`: the elbows'
    /// accelerations, of their angles and their moves, from M_d q'' = Q_d - v_d - (k_b delta + c_b delta', k_l y +
    /// c_l y') - kappa P_h^T tau_a (`load_n` beyond the tubes; P_h the slide's row of the Jacobians, the tool's turn
    /// with the slide where it is not on the amplifier's spring).
    fn bend_rates(&self, s: &[f64], pose: &Pose, acc: V4, out: &mut [f64]) {
        let Some(b) = self.bending else { return };
        let ((_, rate), (_, yv)) = (self.bend(s), self.lateral(s));
        let (mass, mut rhs) = self.distal(s, pose, b);
        // The tube's coupling to the root (effects.arm_tube_inertia): B theta'' on the elbows' rows.
        for i in 0..4 {
            rhs[i] -= self.tube_coupling * acc[i];
        }
        let q = Lu::new(&mass).and_then(|lu| lu.solve(rhs)).unwrap_or([f64::NAN; 8]);
        let at = self.bend_at();
        out[at..at + 4].copy_from_slice(&rate);
        for i in 0..4 {
            out[at + 4 + i] = q[i] - acc[i];
        }
        out[at + 8..at + 12].copy_from_slice(&yv);
        out[at + 12..at + 16].copy_from_slice(&q[4..]);
    }

    /// Beyond the tubes (bending arms): the mass matrix M_d in the elbows' angles and moves, and what drives them,
    /// f_d = Q_d - v_d - (k_b delta + c_b delta', k_l y + c_l y') - kappa P_h^T tau_a.
    fn distal(&self, s: &[f64], pose: &Pose, b: Bending) -> ([[f64; 8]; 8], [f64; 8]) {
        let ((e, speeds), (bend, rate), (y, yv)) = (self.elbows(s), self.bend(s), self.lateral(s));
        let spin = if self.amplifier.is_some() { 0.0 } else { self.tool_inertia() };
        let (mass, velocity, gravity) = self.load_n::<8>(e, y, *pose, speeds, yv, self.carried(), spin, false);
        let torque = self.amplifier_torque_at(s, pose);
        let (_, j, jy) = *pose;
        // The push on the elbows (its power per unit of their bend's rates, which move them) and their moves.
        let at = self.bend_at();
        let (on_elbows, on_moves): (V4, V4) = (self.pushed(s, at + 4), self.pushed(s, at + 12));
        let rhs = std::array::from_fn(|i| {
            let slide = if i < 4 { j[3][i] } else { jy[3][i - 4] };
            let spring =
                if i < 4 { b.k * bend[i] + b.c * rate[i] } else { b.k_lateral * y[i - 4] + b.c_lateral * yv[i - 4] };
            let push = if i < 4 { on_elbows[i] } else { on_moves[i - 4] };
            gravity[i] - velocity[i] - self.kappa * slide * torque - spring + push
        });
        (mass, rhs)
    }

    /// At rest with the plate at x and the mass `carried` at the tool's point (bending arms): the joints' angles, the
    /// torque gravity puts on each joint (all of it: the tube's own and, through the spring, the rest), the arms'
    /// bend, Q_d / k_b, and the elbows' moves out of the arms' planes, Q_y / k_l (from none, three rounds: Q_y hardly
    /// changes with them).
    fn rest_at(&self, b: Bending, x: V4, carried: f64) -> (V4, V4, V4, V4) {
        let tip_at = |y: V4| {
            let e = self.legs.inverse_moved(x, y).unwrap_or([f64::NAN; 4]);
            let pose = match self.legs.jacobians(e, y, x) {
                Some((j, jy)) => (x, j, jy),
                None => ([f64::NAN; 4], [[f64::NAN; 4]; 4], [[f64::NAN; 4]; 4]),
            };
            (e, self.load_n::<8>(e, y, pose, [0.0; 4], [0.0; 4], carried, 0.0, false).2)
        };
        // Q_y hardly changes with y: each round takes some 1e-4 of what is left.
        let mut y = [0.0; 4];
        for _ in 0..20 {
            let (_, tip) = tip_at(y);
            let next: V4 = std::array::from_fn(|i| tip[4 + i] / b.k_lateral);
            let settled = (0..4).all(|i| (next[i] - y[i]).abs() <= 1e-15);
            y = next;
            if settled {
                break;
            }
        }
        let (e, tip) = tip_at(y);
        let bend: V4 = std::array::from_fn(|i| tip[i] / b.k);
        let t: V4 = std::array::from_fn(|i| e[i] - bend[i]);
        (t, std::array::from_fn(|i| self.g * self.root_moment * t[i].cos() + tip[i]), bend, y)
    }

    /// Rigid model: the arms' acceleration, and per joint the torque into its gearbox (after the rotor's own
    /// acceleration) and out of it, at the arm.
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> (V4, V4, V4) {
        let (t, w) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, velocity, gravity) = self.joint_load(s);
        let drive: V4 = std::array::from_fn(|k| {
            self.joints[k].rigid_drive(torque[k], rotor[k], rotor_speed[k], brakes[k], self.brake_engaged).0
        });
        let push = self.pushed_on_arms(s);
        let rest: V4 =
            std::array::from_fn(|k| gravity[k] - velocity[k] + self.joints[k].output_torque(t[k], w[k]) + push[k]);
        let solve = |loss: V4| -> V4 {
            let m: M4 = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    mass[r][c] + if r == c { loss[r] * self.joints[r].reflected_inertia() } else { 0.0 }
                })
            });
            solve4(&m, std::array::from_fn(|k| loss[k] * drive[k] + rest[k])).unwrap_or([f64::NAN; 4])
        };
        // The loss factors of the torques going in, at their fixed point (`mech::settled_loss`).
        let loss = sim_components::mech::settled_loss([1.0; 4], |loss| {
            let acc = solve(*loss);
            std::array::from_fn(|k| {
                self.joints[k].gearbox.loss_factor(drive[k] - self.joints[k].reflected_inertia() * acc[k], w[k])
            })
        });
        let acc = solve(loss);
        let into: V4 = std::array::from_fn(|k| drive[k] - self.joints[k].reflected_inertia() * acc[k]);
        (acc, into, std::array::from_fn(|k| loss[k] * into[k]))
    }

    /// The arms' acceleration in either model.
    fn arm_acceleration(&self, s: &[f64], torque: &[f64]) -> V4 {
        if self.elastic {
            let mut d = vec![0.0; self.state_len()];
            self.derivatives(s, torque, &mut d);
            [d[4], d[5], d[6], d[7]]
        } else {
            self.rigid_solve(s, torque).0
        }
    }

    /// The torque each gearbox passes to its arm.
    fn gear_output(&self, s: &[f64], torque: &[f64]) -> V4 {
        if self.elastic {
            std::array::from_fn(|k| self.joints[k].gearbox.torque(s[8 + k], s[12 + k], s[k], s[4 + k]).output)
        } else {
            self.rigid_solve(s, torque).2
        }
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let (t, w) = self.arms(s);
        let ((e, ew), (y, yv)) = (self.elbows(s), self.lateral(s));
        let pose = self.pose_at(s);
        let x = pose.0;
        let spin = if self.amplifier.is_some() { 0.0 } else { self.tool_inertia() };
        // Beyond the tubes at the elbows' speeds and moves, the tubes at the joints' (all of it at once with rigid
        // links).
        let mut kinetic = if self.bending.is_some() {
            let (mass, ..) = self.load_n::<8>(e, y, pose, ew, yv, self.carried(), spin, false);
            let q: [f64; 8] = std::array::from_fn(|i| if i < 4 { ew[i] } else { yv[i - 4] });
            let moving: f64 = (0..8).map(|r| q[r] * (0..8).map(|c| mass[r][c] * q[c]).sum::<f64>()).sum();
            0.5 * moving + 0.5 * self.root_inertia * dot4(w, w) + self.tube_coupling * dot4(w, ew)
        } else {
            let (mass, ..) = self.load_with(t, x, pose.1, w, self.carried(), spin);
            0.5 * dot4(w, mul4(&mass, w))
        };
        let middles: f64 = (0..4).map(|i| 0.5 * (self.legs.elbow(i, e[i])[0][2] + x[2])).sum();
        let sines = |a: V4| a.iter().map(|v| v.sin()).sum::<f64>();
        // The lumped forearms' weight at their middles (`weight_shift`): the split's excess from the elbows to the plate.
        let shifted = self.g * self.weight_shift * (4.0 * x[2] + self.legs.la * sines(e));
        let potential = shifted
            + if self.bending.is_some() {
                self.g
                    * ((2.0 * self.m_part + self.carried()) * x[2] + self.m_rod_middle * middles
                        - self.root_moment * sines(t)
                        - self.tip_moment * sines(e))
            } else {
                self.g
                    * ((2.0 * self.m_part + self.carried()) * x[2] + self.m_rod_middle * middles
                        - self.arm_moment * sines(t))
            };
        // A broken rod's weight comes off where it hung, from its middle (its mass is out of the mass matrix already).
        let potential = match self.rod_lost {
            Some(r) => {
                let [(from, _), (to, _)] = self.rod_at(s, r);
                potential - self.g * 0.25 * self.m_forearms * (from[2] + to[2])
            }
            None => potential,
        };
        let mut elastic: f64 = (0..4).map(|k| self.joints[k].stop_energy(t[k])).sum();
        if let Some(b) = self.bending {
            let (bend, _) = self.bend(s);
            elastic += 0.5 * b.k * dot4(bend, bend) + 0.5 * b.k_lateral * dot4(y, y);
        }
        if self.elastic {
            for k in 0..4 {
                kinetic += 0.5 * self.joints[k].rotor_inertia * s[12 + k] * s[12 + k];
                elastic += self.joints[k].gearbox.energy(s[8 + k], s[k]);
            }
        } else {
            kinetic += 0.5 * (0..4).map(|k| self.joints[k].reflected_inertia() * w[k] * w[k]).sum::<f64>();
        }
        if let Some(a) = self.amplifier {
            let at = self.turn_at();
            kinetic += 0.5 * self.tool_inertia() * s[at + 1] * s[at + 1];
            elastic += a.energy(self.kappa * x[3] - s[at]);
        }
        [kinetic, potential, elastic]
    }

    /// The loss powers that are signals into `out`: the amplifier's damping only with effects.amplifier_compliance, the
    /// arms' bending damping only with effects.arm_bending.
    fn loss_signals(&self, losses: &Losses, out: &mut Vec<f64>) {
        out.extend(&losses.powers[..14]);
        if self.amplifier.is_some() {
            out.push(losses.powers[14]);
        }
        if self.bending.is_some() {
            out.push(losses.powers[15]);
        }
    }

    fn losses(&self, s: &[f64], torque: &[f64]) -> Losses {
        let (t, w) = self.arms(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let mut powers = [0.0; 16];
        let mut gear_at_rotor = [0.0; 4];
        let rigid = (!self.elastic).then(|| self.rigid_solve(s, torque));
        let (mut stops, mut other) = (0.0, 0.0);
        for k in 0..4 {
            let joint = &self.joints[k];
            let [friction, stop, shaft, drag] = joint.losses(t[k], w[k], rotor_speed[k], brakes[k], self.brake_engaged);
            let gear = match &rigid {
                Some((_, into, out)) => {
                    gear_at_rotor[k] = (into[k] - out[k]) / joint.ratio();
                    (into[k] - out[k]) * w[k]
                }
                None => {
                    let g = joint.gearbox.torque(s[8 + k], s[12 + k], s[k], s[4 + k]);
                    gear_at_rotor[k] = g.rotor - g.output / joint.ratio();
                    joint.gearbox.loss_power(s[8 + k], s[12 + k], s[k], s[4 + k])
                }
            };
            powers[3 * k..3 * k + 3].copy_from_slice(&[friction, shaft, gear + drag]);
            stops += stop;
            other += (torque[k] - joint.ripple.apply(torque[k], rotor[k])) * rotor_speed[k];
        }
        powers[12] = stops;
        powers[13] = other;
        if let Some(a) = self.amplifier {
            let (twist, rate) = self.twist(s);
            powers[14] = a.loss_power(twist, rate);
        }
        if let Some(b) = self.bending {
            let ((_, rate), (_, moving)) = (self.bend(s), self.lateral(s));
            powers[15] = b.c * dot4(rate, rate) + b.c_lateral * dot4(moving, moving);
        }
        Losses { powers, gear_at_rotor }
    }

    /// Whether a position is within the working range (cylinder, top, spherical bottom), widened by `slack`.
    fn in_envelope(&self, p: &[f64], slack: f64) -> bool {
        let (centre, r) = self.sphere;
        let below = if centre.is_finite() {
            (p[0] * p[0] + p[1] * p[1] + (p[2] - centre).powi(2)).sqrt() <= r + slack
        } else {
            p[2] >= self.axes[2].min - slack
        };
        p[0].hypot(p[1]) <= self.radius + slack && p[2] <= self.top + slack && below
    }

    /// How far the motors' pose can be from the tool's at rest anywhere in the working range, payload on or off, the
    /// tool's turn counted in rad as the settling check counts it: each gearbox twisted by the torque it holds against
    /// gravity over its stiffness, plus half its backlash either way (all sixteen combinations), through the forward
    /// kinematics. Over a grid of the range: 5 radii, 12 directions, 9 heights and the bottom, the turn at its ends and
    /// its middle; plus a tenth for what the grid steps over and the joints' friction. At least the default 0.1 mm;
    /// that alone in the rigid model, whose gearboxes do not twist. The amplifier's own play does not reach the motors.
    fn rest_sag(&self) -> f64 {
        if !self.elastic && self.bending.is_none() {
            return 1e-4;
        }
        let mut most = 0f64;
        let (bottom, top) = (self.axes[2].min, self.top);
        let turns = [self.axes[3].min, 0.5 * (self.axes[3].min + self.axes[3].max), self.axes[3].max];
        for ring in 0..=4 {
            let rho = self.radius * ring as f64 / 4.0;
            for turn in 0..12 {
                let (sin, cos) = (turn as f64 * std::f64::consts::TAU / 12.0).sin_cos();
                let (centre, r) = self.sphere;
                let lowest = if centre.is_finite() { centre - (r * r - rho * rho).max(0.0).sqrt() } else { bottom };
                for z in (0..=8).map(|k| lowest + (top - lowest) * k as f64 / 8.0) {
                    let p = [rho * cos, rho * sin, z];
                    if !self.in_envelope(&p, 1e-9) {
                        continue;
                    }
                    for c in turns {
                        let x = self.coordinates(&[p[0], p[1], p[2], c]);
                        let Some(t) = self.legs.inverse(x) else { continue };
                        let Some(j) = self.legs.jacobian(t, x) else { continue };
                        for m in [self.m_carriage, self.m_carriage + self.m_payload] {
                            // With bending arms the joints' angles at rest are short of the elbows' by the bend.
                            let (t, gravity) = match self.bending {
                                Some(b) => {
                                    let (t, gravity, ..) = self.rest_at(b, x, m);
                                    (t, gravity)
                                }
                                None => (t, self.load_with(t, x, j, [0.0; 4], m, 0.0).2),
                            };
                            // No twist and no backlash in the rigid joint model.
                            let twist: V4 = std::array::from_fn(|k| {
                                if !self.elastic {
                                    return 0.0;
                                }
                                (-gravity[k] - self.joints[k].output_torque(t[k], 0.0))
                                    / self.joints[k].gearbox.stiffness
                            });
                            for signs in 0..16 {
                                let half = |k: usize| {
                                    let sign = if signs >> k & 1 == 1 { 1.0 } else { -1.0 };
                                    if self.elastic { sign * self.joints[k].gearbox.half_backlash } else { 0.0 }
                                };
                                let moved = std::array::from_fn(|k| t[k] + twist[k] + half(k));
                                if let Some(q) = self.legs.forward_from(moved, x) {
                                    let off: V4 =
                                        std::array::from_fn(|k| (q[k] - x[k]) * if k == 3 { self.kappa } else { 1.0 });
                                    most = most.max(dot4(off, off).sqrt());
                                }
                            }
                        }
                    }
                }
            }
        }
        (1.1 * most).max(1e-4)
    }

    /// The arms' modes with the motors held (by their position loops): the gearboxes' springs k (all alike) against
    /// the load's mass matrix M, the rotors still, so w^2 = k / mu over M's eigenvalues mu, the shape M's eigenvector
    /// v; the damping ratio c / (2 w mu) with the gearboxes' damping c. The tool counts with the slide unless it is on
    /// the amplifier's spring (`amplifier_mode`). Gravity's stiffness and the stops are left out. Frequency in Hz,
    /// damping ratio and shape in the arm angles, lowest first; none in the rigid model or out of reach. K1 for the moves
    /// that excite the modes; with hysteresis a small vibration (`small`) sees K1 + sigma, as the 3-axis delta's.
    ///
    /// With effects.arm_bending (`arm_modes`) the coordinates are the joints' turns, the elbows' turns and their moves
    /// out of the arms' planes (12 modes with the gearboxes' springs, 8 without them: the arms' bending alone), the
    /// shape in those 12 coordinates; each arm on its own gearbox and the bending's and the lateral dampers in the
    /// damping (v'Cv / (2 w v'Mv), the cross terms of a damping that is not proportional left out).
    fn modes_at(&self, tool: &[f64], small: bool) -> Vec<(f64, f64, Vec<f64>)> {
        if (!self.elastic && self.bending.is_none()) || tool.len() != 4 {
            return Vec::new();
        }
        let x = self.coordinates(tool);
        let Some(t) = self.legs.inverse(x) else { return Vec::new() };
        let spin = if self.amplifier.is_some() { 0.0 } else { self.tool_inertia() };
        let Some(b) = self.bending else {
            let (mass, ..) = self.load_at(t, [0.0; 4], self.carried(), spin);
            let (mu, v) = sim_components::chain::eigen(mass.as_flattened().to_vec(), 4);
            let g = &self.joints[0].gearbox;
            let (k, c) = (g.stiffness + if small && g.hysteresis > 0.0 { g.dahl_stiffness } else { 0.0 }, g.damping);
            let mut out: Vec<(f64, f64, Vec<f64>)> = (0..4)
                .filter(|&i| mu[i] > 0.0)
                .map(|i| {
                    let w = (k / mu[i]).sqrt();
                    (w / std::f64::consts::TAU, c / (2.0 * w * mu[i]), (0..4).map(|r| v[r * 4 + i]).collect())
                })
                .collect();
            out.sort_by(|a, b| a.0.total_cmp(&b.0));
            return out;
        };
        let Some((j, jy)) = self.legs.jacobians(t, [0.0; 4], x) else { return Vec::new() };
        let distal: Vec<Vec<f64>> = self
            .load_n::<8>(t, [0.0; 4], (x, j, jy), [0.0; 4], [0.0; 4], self.carried(), spin, false)
            .0
            .map(Vec::from)
            .into();
        // K1, the stiffness of the moves that excite the mode; with hysteresis a small vibration sees K1 + sigma.
        let k_gear = self.elastic.then(|| {
            std::array::from_fn(|i| {
                let g = &self.joints[i].gearbox;
                g.stiffness + if small && g.hysteresis > 0.0 { g.dahl_stiffness } else { 0.0 }
            })
        });
        let c_gear: V4 = std::array::from_fn(|i| if self.elastic { self.joints[i].gearbox.damping } else { 0.0 });
        arm_modes((self.root_inertia, self.tube_coupling), &distal, k_gear, b.k, b.k_lateral)
            .into_iter()
            .map(|(w2, v)| {
                let distal_kinetic: f64 =
                    (0..8).map(|r| v[4 + r] * (0..8).map(|c| distal[r][c] * v[4 + c]).sum::<f64>()).sum();
                let kinetic = (0..4)
                    .map(|i| self.root_inertia * v[i] * v[i] + 2.0 * self.tube_coupling * v[i] * v[4 + i])
                    .sum::<f64>()
                    + distal_kinetic;
                let damped: f64 = (0..4)
                    .map(|i| {
                        c_gear[i] * v[i] * v[i] + b.c * (v[4 + i] - v[i]).powi(2) + b.c_lateral * v[8 + i] * v[8 + i]
                    })
                    .sum();
                let w = w2.sqrt();
                (w / std::f64::consts::TAU, damped / (2.0 * w * kinetic), v)
            })
            .collect()
    }

    /// The arms' four modes (`modes_at`, `small` amplitude or not) and the amplifier's, lowest first.
    fn modes_with(&self, tool_pose: &[f64], small: bool) -> Vec<Mode> {
        let mut out: Vec<Mode> =
            self.modes_at(tool_pose, small).into_iter().map(|(hz, damping, _)| Mode { hz, damping }).collect();
        out.extend(self.amplifier_mode());
        out.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        out
    }

    /// The tool's turn on the amplifier's spring with the slide held, as the D4's tool: w^2 = k / I_t, damping ratio
    /// c / (2 sqrt(k I_t)). `None` without effects.amplifier_compliance.
    pub fn amplifier_mode(&self) -> Option<Mode> {
        let a = self.amplifier?;
        let j = self.tool_inertia();
        Some(Mode {
            hz: (a.stiffness / j).sqrt() / std::f64::consts::TAU,
            damping: a.damping / (2.0 * (a.stiffness * j).sqrt()),
        })
    }

    /// The tool's bar under the carriage at p, 0.12 m long, turned by `c`: its two ends.
    fn tool_bar(&self, p: V3, c: f64) -> (V3, V3) {
        let half = [0.06 * c.cos(), 0.06 * c.sin(), 0.0];
        let under = [p[0], p[1], p[2] - self.carriage_drop - 0.04];
        (std::array::from_fn(|k| under[k] - half[k]), std::array::from_fn(|k| under[k] + half[k]))
    }

    /// The machine as it stands: the base plate, per arm its motor lying along the arm's axis with the hub it swings, the arm
    /// bent from its root to its elbow, the rods between their ball joints, the two plate parts with their racks, the
    /// carriage with the pinion the tool turns with, and the payload. The motors' cables go up over the base, the vacuum hose
    /// along the first arm to the carriage.
    fn draw(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, Motor, mix};
        let ((root, _), (t, _), (y, _)) = (self.arms(s), self.elbows(s), self.lateral(s));
        let (rotor, rotor_speed) = self.rotors(s);
        let (x, ..) = self.pose_moved(t, y);
        let (c, _) = self.turn(s);
        let p = [x[0], x[1], x[2]];
        out.parts.clear();
        out.labels.clear();
        let (up, steel) = ([0.0, 0.0, 1.0], [0.7, 0.7, 0.74]);
        let plate = Shape::Box { size: [2.4 * self.base_radius, 2.4 * self.base_radius, 0.04] };
        out.parts.push(Part::new("base", plate, [0.0, 0.0, 0.1], [0.62, 0.64, 0.68]));
        for k in 0..4 {
            let (cos, sin) = self.legs.azimuth[k];
            let tangent = self.legs.tangent(k);
            let turned = draw::facing(tangent, up);
            let (shoulder, arm_end) = self.arm(k, t, y);
            let straight = self.arm(k, root, [0.0; 4]).1;
            let at = |r: f64, z: f64| [r * cos, r * sin, z];
            // A positive arm angle lowers the arm: right-handed about its tangent.
            let motor = Motor {
                size: [0.08, 0.12, 0.08],
                gearbox: Some([0.04, 0.055]),
                rotor: rotor[k],
                reversed: false,
                color: [0.9, 0.45, 0.1],
            };
            let plug = draw::swing_drive(&mut out.parts, shoulder, tangent, up, 1.2 * ARM_WIDTH, 0.08, motor);
            draw::motor_cable(&mut out.parts, &[plug[0], plug[1], at(0.75 * self.base_radius, 0.15), [0.0, 0.0, 0.13]]);
            let bent = draw::bent_bar(shoulder, straight, arm_end, if self.bending.is_some() { 6 } else { 1 });
            draw::line(&mut out.parts, "arm", &bent, ARM_WIDTH, [0.2, 0.22, 0.26]);
            let axle = Shape::Cylinder { radius: 0.6 * ROD_WIDTH, length: self.rod_spacing };
            out.parts.push(Part::new("elbow-axle", axle, arm_end, steel).facing(turned).seen());
            // The two rods of the forearm pair, apart along the elbow's axis (tangential to the base).
            let rods = self.legs.rods_moved(k, t[k], y[k], x, self.plate_radius, self.rod_spacing);
            for (_, (from, to)) in rods.into_iter().enumerate().filter(|(i, _)| self.rod_lost != Some(2 * k + i)) {
                out.parts.push(Part::new("forearm", Shape::Segment { to, width: ROD_WIDTH }, from, [0.15, 0.15, 0.15]));
                for at in [from, to] {
                    let ball = Shape::Cylinder { radius: ROD_WIDTH, length: 1.6 * ROD_WIDTH };
                    out.parts.push(Part::new("ball-joint", ball, at, steel).facing(turned).seen());
                }
            }
            out.labels.push(Label {
                pos: at(1.25 * self.base_radius, 0.2),
                owner_key: self.motors[k].key,
                value: rotor_speed[k] * 60.0 / std::f64::consts::TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        for (from, to) in self.plate_bars(x) {
            out.parts.push(Part::new("plate-part", Shape::Segment { to, width: PLATE_WIDTH }, from, [0.55, 0.55, 0.6]));
        }
        for i in [0, 2] {
            // The axle of each pair's ball joints on the plate part.
            for k in [i, i + 1] {
                let (q, (cos, sin)) = (self.legs.end(k, x), self.legs.azimuth[k]);
                let r = self.plate_radius;
                let axle = Shape::Cylinder { radius: 0.6 * ROD_WIDTH, length: self.rod_spacing };
                let at = [q[0] + r * cos, q[1] + r * sin, q[2]];
                let turned = draw::facing(self.legs.tangent(k), up);
                out.parts.push(Part::new("plate-axle", axle, at, steel).facing(turned).seen());
            }
        }
        // The guide the two plate parts slide on against each other, the tool's shaft in its middle.
        let guide = self.plate_bars(x).map(|(a, b)| mix(a, b, 0.5));
        let rod = Shape::Segment { to: guide[1], width: 0.024 };
        out.parts.push(Part::new("plate-guide", rod, guide[0], [0.45, 0.46, 0.5]).seen());
        out.parts.extend(self.on_carriage(p, c));
        self.fallen.iter().for_each(|piece| piece.draw(&mut out.parts));
        // A bar under the carriage, turned with the tool, on the shaft of the pinion between the racks.
        let drop = [p[0], p[1], p[2] - self.carriage_drop];
        let shaft = Shape::Cylinder { radius: 0.01, length: self.carriage_drop + 0.05 };
        let middle = [p[0], p[1], p[2] - 0.5 * self.carriage_drop - 0.02];
        out.parts.push(Part::new("tool-shaft", shaft, middle, steel).facing(draw::FLAT).turned(c).seen());
        let (from, to) = self.tool_bar(p, c);
        out.parts.push(Part::new("tool", Shape::Segment { to, width: TOOL_BAR_WIDTH }, from, [0.85, 0.75, 0.2]));
        if self.payload_share > 0.0 && self.m_payload > 0.0 {
            let (cos, sin) = self.legs.azimuth[0];
            let side = |at: V3, by: f64| draw::add(at, [-by * cos, -by * sin, 0.5 * by]);
            let (shoulder, end) = self.arm(0, t, y);
            let way = [
                [0.4 * self.base_radius * cos, 0.4 * self.base_radius * sin, 0.08],
                side(mix(shoulder, end, 0.3), 0.05),
                side(end, 0.05),
                side(mix(end, p, 0.5), 0.05),
                [p[0] + 0.05 * cos, p[1] + 0.05 * sin, p[2] + 0.05],
                [drop[0] + 0.03 * cos, drop[1] + 0.03 * sin, drop[2] + 0.025],
            ];
            draw::hose(&mut out.parts, &way);
        }
        out.tool = Some(p);
        out.labels.push(Label {
            pos: [p[0], p[1], p[2] - 0.2],
            owner_key: "axis-z",
            value: p[2],
            unit_key: "unit-m",
            decimals: 3,
        });
    }

    /// The two plate parts as drawn at x: each a bar between its two forearm pairs' ends (at the plate radius from the
    /// part's centre, at least 30 mm so that a bar is drawn).
    fn plate_bars(&self, x: V4) -> [(V3, V3); 2] {
        let r = self.plate_radius.max(0.03);
        let end = |i: usize| {
            let (q, (c, s)) = (self.legs.end(i, x), self.legs.azimuth[i]);
            [q[0] + r * c, q[1] + r * s, q[2]]
        };
        [(end(0), end(1)), (end(2), end(3))]
    }

    /// The carriage under the tool's point p (`geometry.carriage_drop_m` under the plate parts' plane, which the rods'
    /// plate ends pass over as the tool turns) and the payload under it, as `scene` draws them.
    /// The payload turns with the tool, by `c`.
    fn on_carriage(&self, p: V3, c: f64) -> Vec<Part> {
        let at = [p[0], p[1], p[2] - self.carriage_drop];
        let mut parts = vec![Part::new("carriage", Shape::Box { size: [0.08, 0.08, 0.05] }, at, [0.55, 0.55, 0.6])];
        if self.payload_share > 0.0 && self.m_payload > 0.0 {
            let load = Shape::Box { size: [0.12, 0.12, 0.08] };
            let turned = sim_core::draw::about([0.0, 0.0, 1.0], c);
            let place = [p[0], p[1], at[2] - 0.1];
            let load = Part::new("payload", load, place, [0.2, 0.7, 0.3]).facing(turned);
            sim_core::draw::gripper(&mut parts, at, &load, 0.025);
            parts.push(load);
        }
        parts
    }

    /// The height of the floor that what breaks off falls to: under the carriage and its payload at their lowest.
    fn ground(&self) -> f64 {
        sim_core::scene::lowest(&self.on_carriage([0.0, 0.0, self.axes[2].min], 0.0))
    }

    /// Upper arm k from its shoulder to its end, as `scene` draws it: the legs' elbow is at e, the arm's end at the base
    /// radius (the plate's radius added back), moved by y out of the arm's plane.
    fn arm(&self, k: usize, t: V4, y: V4) -> (V3, V3) {
        let (c, sn) = self.legs.azimuth[k];
        let elbow = self.legs.elbows_moved(t, y)[k];
        (
            [self.base_radius * c, self.base_radius * sn, 0.0],
            [elbow[0] + self.plate_radius * c, elbow[1] + self.plate_radius * sn, elbow[2]],
        )
    }

    /// The tool's turn and its speed at state s.
    fn turn(&self, s: &[f64]) -> (f64, f64) {
        if self.amplifier.is_some() {
            let at = self.turn_at();
            return (s[at], s[at + 1]);
        }
        self.slide_of(s, &self.pose_at(s))
    }

    /// The torque breakdown, loss powers, energies of the effect views.
    fn view_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (_, w) = self.arms(s);
        let (_, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, velocity, gravity) = self.joint_load(s);
        let acc = self.arm_acceleration(s, torque);
        let moving = mul4(&mass, acc);
        let losses = self.losses(s, torque);
        for k in 0..4 {
            let joint = &self.joints[k];
            let i = joint.ratio();
            let held = joint.brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).0;
            let parts = [
                (moving[k] + velocity[k] + joint.reflected_inertia() * acc[k]) / i,
                -gravity[k] / i,
                joint.shaft.torque(rotor_speed[k]) + held + losses.gear_at_rotor[k] + joint.friction.torque(w[k]) / i,
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        self.loss_signals(&losses, out);
        out.extend(self.energy_parts(s));
        for k in 0..4 {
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
            let gear = if self.joints[k].gearbox.is_coupling() {
                "quantity-coupling-loss-power"
            } else {
                "quantity-gearbox-loss-power"
            };
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}joint_{}", motor.id),
                ARMS[k],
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
        if self.amplifier.is_some() {
            out.push(SignalInfo::new(format!("{LOSS_PREFIX}amplifier"), "group-plate", "quantity-damping-power", "W"));
        }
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
        for k in 0..4 {
            out.extend(sim_components::joint::RotaryJoint::friction_infos(JOINT_CONTACTS[k], ARMS[k]));
        }
    }
}

/// The arms' translation keys, in the motors' order.
const ARMS: [&str; 4] = ["arm-1", "arm-2", "arm-3", "arm-4"];
/// The ids of the joints' friction contacts (`<id>.friction_<part>`), in the motors' order.
const JOINT_CONTACTS: [&str; 4] = ["joint.1", "joint.2", "joint.3", "joint.4"];

impl Machine for H4 {
    fn own_legs(&self) -> bool {
        true
    }
    /// The radii and the arm's and forearms' lengths place the joints in the arm's plane at the radius they have: the arm's
    /// axis can be off along itself and in height, the elbow along it, the plate's joint across and in height, and the axis
    /// can lean about the two lines square to it.
    fn leg_lines(&self, tool: &[f64]) -> Vec<sim_core::Leg> {
        let x = self.coordinates(tool);
        let Some(t) = self.legs.inverse(x) else { return Vec::new() };
        let up = [0.0, 0.0, 1.0];
        let leg = |i: usize| {
            let (across, (c, s)) = (self.legs.tangent(i), self.legs.azimuth[i]);
            sim_core::Leg {
                motor: i,
                top: self.legs.elbow(i, t[i])[0],
                foot: self.legs.end(i, x),
                top_off: vec![across, up, across],
                foot_off: vec![across, up],
                pivot: [self.legs.e * c, self.legs.e * s, 0.0],
                leans: vec![[c, s, 0.0], up],
            }
        };
        (0..4).map(leg).collect()
    }
    /// In the tool's frame (z up): the plate's two parts at p -+ h d, the carriage with the payload at p, the rods'
    /// middles (effects.forearm_inertia) between elbow and plate as the dynamics has them; the arms turning about their
    /// joints at the base radius and their rotors about the elbows' axes; the tool's turn about z (its own angle with
    /// effects.amplifier_compliance). With effects.forearm_inertia each pair's rods spin about their own axis `u / L`
    /// at the rate `add_spin` of the dynamics derives, s = -sigma n / (L (L^2 - sigma^2)) (sigma = a . u,
    /// n = a . (u' x u), a the elbow's axis, u the forearm), and carry I s `u / L` of angular momentum: the plane of
    /// the pair's rods rotates rigidly with the spin, so that is its angular velocity's component along the rod.
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        use sim_components::base::{add_point, add_spin, add_turning};
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let (t, w) = self.arms(s);
        let ((e, ew), (y, yv)) = (self.elbows(s), self.lateral(s));
        let (x, j, jy) = self.pose_at(s);
        let xv: V4 = std::array::from_fn(|r| dot4(j[r], ew) + dot4(jy[r], yv));
        let d = self.legs.slide;
        // A point at p + side h d, and its speed.
        let point = |side: f64| -> (V3, V3) {
            (std::array::from_fn(|k| x[k] + side * d[k] * x[3]), std::array::from_fn(|k| xv[k] + side * d[k] * xv[3]))
        };
        for side in [-1.0, 1.0] {
            let (r, v) = point(side);
            add_point(&mut f, self.m_part, r, v);
        }
        let (r, v) = point(0.0);
        add_point(&mut f, self.carried(), r, v);
        let rotor_speed = self.rotors(s).1;
        for i in 0..4 {
            let (sin, cos) = t[i].sin_cos();
            let (dir, ddir) = (self.legs.to_base(i, [cos, 0.0, -sin]), self.legs.to_base(i, [-sin, 0.0, -cos]));
            let joint = self.legs.to_base(i, [self.base_radius, 0.0, 0.0]);
            let tangent = self.legs.tangent(i);
            if self.bending.is_some() {
                // The tube turns with its joint and its bent share with the elbow (the bend added); the elbow is a
                // point at its moved place with its whole speed. Out of the plane the tube's sections move by
                // phi(s) y: momentum int(phi) m y' = 0.3915 m y' at 0.7265 L_a along the arm (int(xi phi) / int(phi)),
                // and the moved sections carry the in-plane momentum int(phi v0) = m L_a (0.2844 theta' +
                // 0.25 delta') along the turn, at y off the plane. The elbow block twists about the arm's normal.
                let la = self.legs.la;
                add_turning(&mut f, joint, dir, ddir, w[i], self.root_inertia, self.root_moment);
                let (sin, cos) = e[i].sin_cos();
                let (tip, dtip) = (self.legs.to_base(i, [cos, 0.0, -sin]), self.legs.to_base(i, [-sin, 0.0, -cos]));
                let point = la * la * self.m_elbow;
                add_turning(
                    &mut f,
                    joint,
                    tip,
                    dtip,
                    ew[i],
                    self.tip_inertia - point,
                    self.tip_moment - la * self.m_elbow,
                );
                // The coupling B theta' e' adds B (theta' + e') about the arm's axis.
                add_spin(&mut f, cross(dir, ddir), self.tube_coupling, w[i] + ew[i]);
                let elbow: V3 = std::array::from_fn(|k| joint[k] + la * tip[k] + y[i] * tangent[k]);
                let elbow_v: V3 = std::array::from_fn(|k| la * ew[i] * dtip[k] + yv[i] * tangent[k]);
                add_point(&mut f, self.m_elbow, elbow, elbow_v);
                if self.tube_mass > 0.0 {
                    use sim_components::beam::{STATIC_SHAPE_MASS, STATIC_SHAPE_PARTICIPATION, STATIC_SHAPE_TIP_SLOPE};
                    let m = STATIC_SHAPE_PARTICIPATION * self.tube_mass;
                    let at: V3 = std::array::from_fn(|k| joint[k] + TUBE_CENTROID * la * tip[k]);
                    add_point(
                        &mut f,
                        m,
                        std::array::from_fn(|k| at[k] + y[i] * tangent[k]),
                        tangent.map(|v| v * yv[i]),
                    );
                    add_point(&mut f, -m, at, [0.0; 3]);
                    let along = self.tube_mass * la * (TUBE_MOMENT * w[i] + STATIC_SHAPE_MASS * (ew[i] - w[i]));
                    let off = cross(tangent.map(|v| v * y[i]), dtip.map(|v| v * along));
                    (0..3).for_each(|k| f.angular[k] += off[k]);
                    add_spin(&mut f, cross(tip, tangent), self.twist_inertia, STATIC_SHAPE_TIP_SLOPE * yv[i] / la);
                }
            } else {
                add_turning(&mut f, joint, dir, ddir, w[i], self.arm_inertia, self.arm_moment);
            }
            add_spin(&mut f, tangent, self.joints[i].rotor_inertia, rotor_speed[i]);
            if self.m_forearms > 0.0 || self.rod_spin > 0.0 {
                let (elbow, d1) = (self.legs.elbows_moved(e, y)[i], self.legs.elbow(i, e[i])[1]);
                let (end, end_v) = point(SIDE[i]);
                let elbow_v: V3 = std::array::from_fn(|k| d1[k] * ew[i] + tangent[k] * yv[i]);
                // The legs fold the plate radius into the elbow (e = base less plate radius): the rod's ends lie that
                // much further out along the arm's azimuth.
                let (c, sn) = self.legs.azimuth[i];
                let out = [self.plate_radius * c, self.plate_radius * sn, 0.0];
                let middle = std::array::from_fn(|k| 0.5 * (elbow[k] + end[k]) + out[k]);
                // The forearms as the rods they are, whatever share of their inertia the lumped dynamics put at the
                // elbow: a sixth at each end, two thirds at the middle, so that their weight sits where the potential
                // has it. What the split puts at the elbow and at the plate part beyond those sixths comes off there.
                let m_fb = self.m_forearms;
                let at_elbow = (self.forearm_share - 1.0 / 6.0) * m_fb;
                let at_plate = (5.0 / 6.0 - self.forearm_share) * m_fb - self.m_rod_middle;
                add_point(&mut f, -at_elbow, std::array::from_fn(|k| elbow[k] + out[k]), elbow_v);
                add_point(&mut f, -at_plate, end, end_v);
                add_point(&mut f, 2.0 / 3.0 * m_fb, middle, std::array::from_fn(|k| 0.5 * (elbow_v[k] + end_v[k])));
                if self.rods_left(i) < 1.0 {
                    let [a, b] = self.rod_at(s, self.rod_lost.expect("a pair short of one"));
                    let m = -0.5 * m_fb;
                    add_point(&mut f, m / 6.0, a.0, a.1);
                    add_point(&mut f, m / 6.0, b.0, b.1);
                    let mean = |a: V3, b: V3| std::array::from_fn(|k| 0.5 * (a[k] + b[k]));
                    add_point(&mut f, m * 2.0 / 3.0, mean(a.0, b.0), mean(a.1, b.1));
                }
                if self.rod_spin > 0.0 {
                    let (u, du) = (sub(end, elbow), std::array::from_fn(|k| end_v[k] - elbow_v[k]));
                    let (l, a) = (self.legs.lb, self.legs.tangent(i));
                    let sigma = dot(a, u);
                    let spin = -sigma * dot(a, cross(du, u)) / (l * (l * l - sigma * sigma));
                    add_spin(&mut f, u.map(|v| v / l), self.rods_left(i) * self.rod_spin, spin);
                }
            }
        }
        let turn = match self.amplifier {
            Some(_) => s[self.turn_at() + 1],
            None => self.kappa * xv[3],
        };
        add_spin(&mut f, [0.0, 0.0, 1.0], self.tool_inertia(), turn);
        Some(f)
    }
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        let mut all = sim_components::base::SpeedMass::new(speeds, out);
        let (t, w) = self.arms(s);
        let pose = self.pose_at(s);
        let spin = if self.amplifier.is_some() { 0.0 } else { self.tool_inertia() };
        if self.bending.is_some() {
            // The elbows go at the arms' speeds and their bends' (`energy_parts`): the arms' four, the bends', the moves'.
            let ((e, _), (y, _)) = (self.elbows(s), self.lateral(s));
            let (mass, ..) = self.load_n::<8>(e, y, pose, [0.0; 4], [0.0; 4], self.carried(), spin, false);
            let at = self.bend_at();
            let rates: [usize; 12] = std::array::from_fn(|i| {
                if i < 4 {
                    4 + i
                } else if i < 8 {
                    at + i
                } else {
                    at + 4 + i
                }
            });
            let of = |i: usize| if i < 4 { i } else { i - 4 };
            all.add(&rates, |r, c| {
                let own = match (r < 4, c < 4) {
                    _ if of(r) != of(c) || r > 7 || c > 7 => 0.0,
                    (true, true) => self.root_inertia + 2.0 * self.tube_coupling,
                    (false, false) => 0.0,
                    _ => self.tube_coupling,
                };
                mass[of(r)][of(c)] + own
            });
        } else {
            let (mass, ..) = self.load_with(t, pose.0, pose.1, w, self.carried(), spin);
            all.add(&[4, 5, 6, 7], |r, c| mass[r][c]);
        }
        for (k, joint) in self.joints.iter().enumerate() {
            if self.elastic {
                all.add_own(12 + k, joint.rotor_inertia);
            } else {
                all.add_own(4 + k, joint.reflected_inertia());
            }
        }
        if self.amplifier.is_some() {
            all.add_own(self.turn_at() + 1, self.tool_inertia());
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
        let t = self.legs.inverse(self.coordinates(tool)).unwrap_or([f64::NAN; 4]);
        for k in 0..4 {
            motors[k] = self.ratio() * t[k];
        }
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let i = self.ratio();
        let x = self.legs.forward(std::array::from_fn(|k| motors[k] / i)).unwrap_or([f64::NAN; 4]);
        tool[..3].copy_from_slice(&x[..3]);
        tool[3] = self.kappa * x[3];
    }

    fn state_len(&self) -> usize {
        self.bend_at() + if self.bending.is_some() { 16 } else { 0 }
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        // With bending arms the elbows are at the pose, the joints short of them by the arms' bend under the weight.
        let (t, gravity, bend, lateral) = match self.bending {
            Some(b) => self.rest_at(b, self.coordinates(tool), self.carried()),
            None => {
                let t = self.legs.inverse(self.coordinates(tool)).unwrap_or([f64::NAN; 4]);
                (t, self.rigid_load(t, [0.0; 4]).2, [0.0; 4], [0.0; 4])
            }
        };
        state.clear();
        state.extend(t);
        state.extend([0.0; 4]);
        for k in 0..4 {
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
        // Rotor speeds and brakes at rest; the tool at its turn, its spring unloaded (nothing turns it at rest).
        state.resize(self.turn_at(), 0.0);
        if self.amplifier.is_some() {
            state.extend([tool[3], 0.0]);
        }
        // The bend still, and the elbows' moves out of the planes.
        if self.bending.is_some() {
            state.extend(bend);
            state.extend([0.0; 4]);
            state.extend(lateral);
            state.extend([0.0; 4]);
        }
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        // The pose of the elbows, worked out once for the amplifier, the bend and the load (forward kinematics by
        // Newton).
        let pose = (self.amplifier.is_some() || self.bending.is_some()).then(|| self.pose_at(s));
        if let (Some(pose), true) = (&pose, self.amplifier.is_some()) {
            let at = self.turn_at();
            out[at] = s[at + 1];
            out[at + 1] = (self.amplifier_torque_at(s, pose) + self.pushed::<1>(s, at + 1)[0]) / self.tool_inertia();
        }
        if !self.elastic {
            let (acc, ..) = self.rigid_solve(s, torque);
            let (_, rotor_speed) = self.rotors(s);
            let brakes = self.brakes(s);
            out[..4].copy_from_slice(&s[4..8]);
            out[4..8].copy_from_slice(&acc);
            for k in 0..4 {
                out[8 + k] = self.joints[k].brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).1;
            }
            if let Some(pose) = &pose {
                self.bend_rates(s, pose, acc, out);
            }
            return;
        }
        let (t, w) = self.arms(s);
        let (mass, velocity, gravity) = match &pose {
            Some(pose) => self.joint_load_at(s, pose),
            None => self.joint_load(s),
        };
        let (mut rhs, push) = ([0.0; 4], self.pushed_on_arms(s));
        for k in 0..4 {
            let joint = &self.joints[k];
            let (gear, rotor_acc, brake_rate) =
                joint.rotor(torque[k], s[8 + k], s[12 + k], t[k], w[k], s[16 + k], self.brake_engaged);
            rhs[k] = gear.output + gravity[k] - velocity[k] + joint.output_torque(t[k], w[k]) + push[k];
            out[8 + k] = s[12 + k];
            out[12 + k] = rotor_acc;
            out[16 + k] = brake_rate;
        }
        let acc = solve4(&mass, rhs).unwrap_or([f64::NAN; 4]);
        out[..4].copy_from_slice(&s[4..8]);
        out[4..8].copy_from_slice(&acc);
        if let Some(pose) = &pose {
            self.bend_rates(s, pose, acc, out);
        }
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let ((_, ew), (_, yv)) = (self.elbows(s), self.lateral(s));
        let (x, j, jy) = self.pose_at(s);
        let v: V4 = std::array::from_fn(|r| dot4(j[r], ew) + dot4(jy[r], yv));
        pos[..3].copy_from_slice(&x[..3]);
        vel[..3].copy_from_slice(&v[..3]);
        (pos[3], vel[3]) = self.turn(s);
    }
    /// The arms turn at the speed, the tool on the amplifier's spring with them, the bend (in and out of the arms'
    /// planes) standing still.
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let (_, j, _) = self.pose_at(s);
        let w = solve4(&j, self.coordinates(vel)).unwrap_or([f64::NAN; 4]);
        s[4..8].copy_from_slice(&w);
        if self.bending.is_some() {
            let at = self.bend_at();
            s[at + 4..at + 8].fill(0.0);
            s[at + 12..at + 16].fill(0.0);
        }
        if self.elastic {
            for k in 0..4 {
                s[12 + k] = self.joints[k].ratio() * w[k];
            }
        }
        if self.amplifier.is_some() {
            let at = self.turn_at();
            s[at + 1] = vel[3];
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (rotor, speed) = self.rotors(s);
        pos[..4].copy_from_slice(&rotor);
        vel[..4].copy_from_slice(&speed);
    }

    /// Rigid, loss-free, at rest: M theta'' - Q_g at the arm over the ratio, plus the rotor's own J_rotor i theta'',
    /// theta'' = J^-1 (p'', c'' / kappa).
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        let x = self.coordinates(pos);
        let t = self.legs.inverse(x).unwrap_or([f64::NAN; 4]);
        let j = self.legs.jacobian(t, x).unwrap_or([[f64::NAN; 4]; 4]);
        let (mass, _, gravity) = self.load_with(t, x, j, [0.0; 4], self.carried(), self.tool_inertia());
        let arm_acc = solve4(&j, self.coordinates(acc)).unwrap_or([f64::NAN; 4]);
        let at_arm = mul4(&mass, arm_acc);
        for k in 0..4 {
            let joint = &self.joints[k];
            out[k] = (at_arm[k] - gravity[k]) / joint.ratio() + joint.rotor_inertia * joint.ratio() * arm_acc[k];
        }
    }

    /// With the speed: theta' = J^-1 x', theta'' = J^-1 (x'' - J_x^-1 w), and at the arm M theta'' + v - Q_g, over the
    /// ratio, plus the rotor's own J_rotor i theta''. The tool turns with the slide.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let x = self.coordinates(pos);
        let t = self.legs.inverse(x).unwrap_or([f64::NAN; 4]);
        let j = self.legs.jacobian(t, x).unwrap_or([[f64::NAN; 4]; 4]);
        let (xv, xa) = (self.coordinates(vel), self.coordinates(acc));
        let w = solve4(&j, xv).unwrap_or([f64::NAN; 4]);
        let bend = self.legs.velocity_term(t, x, w, xv).unwrap_or([f64::NAN; 4]);
        let arm_acc = solve4(&j, std::array::from_fn(|i| xa[i] - bend[i])).unwrap_or([f64::NAN; 4]);
        let (mass, velocity, gravity) = self.load_with(t, x, j, w, self.carried(), self.tool_inertia());
        let at_arm = mul4(&mass, arm_acc);
        for k in 0..4 {
            let joint = &self.joints[k];
            out[k] = (at_arm[k] + velocity[k] - gravity[k]) / joint.ratio()
                + joint.rotor_inertia * joint.ratio() * arm_acc[k];
        }
    }

    /// The rigid model at a steady speed, theta' = J^-1 (p', c' / kappa): per arm the joint's friction f(theta')
    /// with the gearbox's loss on it and on the weight -Q_g (`Gearbox::friction_at_rotor`), plus the motor shaft's
    /// friction (with the gearbox's drag) at i theta'; the weight itself is the rigid feedforward's. The amplifier's damping does not work at a steady speed; the brake
    /// is released and the stops are not touched in a move.
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let x = self.coordinates(pos);
        let t = self.legs.inverse(x).unwrap_or([f64::NAN; 4]);
        let j = self.legs.jacobian(t, x).unwrap_or([[f64::NAN; 4]; 4]);
        let w = solve4(&j, self.coordinates(vel)).unwrap_or([f64::NAN; 4]);
        let gravity = self.load_with(t, x, j, [0.0; 4], self.carried(), self.tool_inertia()).2;
        for k in 0..4 {
            let joint = &self.joints[k];
            let at_arm = joint.friction.torque(w[k]);
            out[k] =
                joint.shaft.torque(joint.ratio() * w[k]) + joint.gearbox.friction_at_rotor(at_arm, -gravity[k], w[k]);
        }
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    /// As `Machine::adopt_state`, the same pose and speed with the gears as at rest there; but from a model to one with
    /// the same states (`Sim::reconfigure` keeps the entry), as on the other machines with gears on their arms, each gearbox keeps the twist it
    /// had at its motor, and with effects.amplifier_compliance the tool keeps its angle and speed on the amplifier's
    /// spring, the slide where the arms had it. Rebuilt at rest, the slide was put under the tool and the spring
    /// unloaded, and the gears put back in the middle of their play: after a 1 % change of the ratio during a move the
    /// tool's turn jumped by 0.19 mrad in the first 10 ms (0.02 now).
    fn adopt_state(&self, old: &dyn Machine, old_state: &[f64]) -> Vec<f64> {
        let (mut pos, mut vel, mut before, mut after) = ([0.0; 4], [0.0; 4], [0.0; 4], [0.0; 4]);
        old.tool_state(old_state, &mut pos, &mut vel);
        old.inverse(&pos, &mut before);
        self.inverse(&pos, &mut after);
        let same = old_state.len() == self.state_len();
        if same && before == after {
            return old_state.to_vec();
        }
        // The slide's turn, from the old arms in this machine's geometry: the tool's own where it is not on a spring.
        let (mut slide, mut slide_vel) = (pos, vel);
        if same && self.amplifier.is_some() {
            (slide[3], slide_vel[3]) = self.slide_of(old_state, &self.pose_at(old_state));
            old.inverse(&slide, &mut before);
            self.inverse(&slide, &mut after);
        }
        let mut state = Vec::new();
        self.equilibrium(&slide, &mut state, &mut [0.0; 4]);
        self.set_tool_velocity(&mut state, &slide_vel);
        if same && self.amplifier.is_some() {
            let at = self.turn_at();
            (state[at], state[at + 1]) = (pos[3], vel[3]);
        }
        if same && self.elastic {
            let (mut rotor, mut speed) = ([0.0; 4], [0.0; 4]);
            old.motor_state(old_state, &mut rotor, &mut speed);
            for k in 0..4 {
                state[8 + k] = after[k] + rotor[k] - before[k];
            }
        }
        state
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        let (t, w) = self.arms(s);
        (0..t.len()).map(|k| self.joints[k].stop_substeps(t[k], w[k], dt)).max().unwrap_or(1)
    }
    /// The push acts on the plate and the tool, beyond the gearboxes, in either model: on the arms, or with bending
    /// arms on the elbows and their moves out of the arms' planes, and with the amplifier's compliance its turn on the
    /// tool's (`pushed`); its power is the budget's crash row.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        let n = self.contact_axes();
        self.push[..n].copy_from_slice(&force[..n]);
        true
    }
    /// The elbows' angles, with bending arms their moves out of the arms' planes, and with the amplifier's compliance the
    /// tool's turn: the arms, rods and plate parts that can touch go with these, not with the tool's x, y, z and c alone
    /// (the plate's slide is not the tool's turn over kappa while the amplifier is twisted).
    fn contact_axes(&self) -> usize {
        4 + if self.bending.is_some() { 4 } else { 0 } + usize::from(self.amplifier.is_some())
    }
    fn contact_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let ((e, ev), (y, yv), n) = (self.elbows(s), self.lateral(s), self.contact_axes());
        pos[..4].copy_from_slice(&e);
        vel[..4].copy_from_slice(&ev);
        if self.bending.is_some() {
            pos[4..8].copy_from_slice(&y);
            vel[4..8].copy_from_slice(&yv);
        }
        if self.amplifier.is_some() {
            (pos[n - 1], vel[n - 1]) = self.turn(s);
        }
    }
    fn contact_placed(&self, s: &[f64], at: &[f64], out: &mut Vec<f64>) {
        out.clear();
        out.extend_from_slice(s);
        let (bend, _) = self.bend(s);
        (0..4).for_each(|k| out[k] = at[k] - bend[k]);
        if self.bending.is_some() {
            let moves = self.bend_at() + 8;
            out[moves..moves + 4].copy_from_slice(&at[4..8]);
        }
        if self.amplifier.is_some() {
            out[self.turn_at()] = at[self.contact_axes() - 1];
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

    fn fall(&mut self, s: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        if self.fallen.is_some() {
            let (around, g) = (sim_components::collision::Bodies::among(self, s, around), self.g);
            self.fallen.iter_mut().for_each(|piece| piece.advance(dt, g, &around));
        }
    }
    /// The gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`).
    fn after_step(&mut self, s: &mut [f64], _dt: f64) {
        if self.elastic {
            for k in 0..4 {
                self.joints[k].gearbox.commit(s[8 + k], s[k]);
            }
        }
    }

    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let kinds = [&["rod_break"][..], &Lengths::<4>::ROD_KINDS].concat();
        let rods = Loose::rod_parts(8).map(|p| sim_core::FaultPart { kinds: kinds.clone(), ..p });
        rods.chain(Lengths::<4>::arm_parts(self.motors.iter().map(|m| m.id))).collect()
    }
    /// One rod broken (see the crate's doc), a second one is refused; and the legs' lengths (`sim_components::lengths`).
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        (self.last, self.grid) = (Last::default(), Last::default());
        let arm = self.motors.iter().position(|m| part.strip_prefix("arm.") == Some(m.id));
        if let Some(k) = arm.filter(|_| kind == "length_error") {
            self.lengths.set_arm(k, severity);
        }
        let Some(rod) = Loose::rod_of(8, part) else {
            self.legs.longer[0] = self.lengths.arms();
            return arm.is_some() && kind == "length_error";
        };
        if kind != "rod_break" {
            let known = self.lengths.set_rod(rod, kind, severity);
            self.legs.longer[1] = self.lengths.forearms();
            return known;
        }
        match (severity >= 0.5, self.rod_lost) {
            (true, Some(other)) if other != rod => return false,
            (true, _) => self.rod_lost = Some(rod),
            (false, Some(other)) if other == rod => (self.rod_lost, self.fallen) = (None, None),
            (false, _) => {}
        }
        true
    }
    fn fault_event(&mut self, state: &mut [f64], _part: &str, _kind: &str, _severity: f64) {
        if let (Some(r), None) = (self.rod_lost, &self.fallen) {
            let [a, b] = self.rod_at(state, r);
            self.fallen = Some(Fallen::bar(a, b, [0.5 * ROD_WIDTH, self.ground()]));
        }
    }
    fn breakage(&self) -> Vec<f64> {
        let mut out = Vec::new();
        self.fallen.iter().for_each(|piece| piece.write(&mut out));
        out
    }
    fn set_breakage(&mut self, mut breakage: &[f64]) {
        self.fallen = self.rod_lost.and_then(|_| Fallen::read(&mut breakage));
    }

    /// The gearboxes, in the order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some(law) = &self.thermal else { return };
        if self.joints[0].gearbox.is_coupling() {
            return;
        }
        for (joint, rise) in self.joints.iter_mut().zip(rises) {
            joint.gearbox.efficiency = law.gearbox_efficiency(*rise);
        }
    }

    /// What the gearboxes can sag at rest anywhere in the working range (`rest_sag`).
    fn setpoint_slack(&self) -> f64 {
        self.rest_slack
    }

    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        if tool.len() != 4 {
            return Some("error-target-out-of-range");
        }
        if !self.in_envelope(tool, slack) {
            return Some("error-delta-outside-envelope");
        }
        let x = self.coordinates(tool);
        let Some(t) = self.legs.inverse(x) else { return Some("error-delta-out-of-reach") };
        let (min, max) = self.joints[0].range;
        if t.iter().any(|a| *a < min || *a > max) {
            return Some("error-delta-joint-stop");
        }
        match self.legs.jacobian(t, x) {
            Some(j) if condition_number(&j) <= self.max_condition => None,
            _ => Some("error-delta-singularity"),
        }
    }

    /// Of the Jacobian in (x, y, z, h), elbows out (`condition_number`), as the signal `kinematics.condition` and the
    /// check against `workspace.max_condition_number`.
    fn condition(&self, tool: &[f64]) -> Option<f64> {
        let x = self.coordinates(tool);
        let j = self.legs.inverse(x).and_then(|t| self.legs.jacobian(t, x));
        Some(j.map_or(f64::INFINITY, |j| condition_number(&j)))
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for (k, motor) in self.motors.iter().enumerate() {
            out.push(SignalInfo::new(format!("arm.{}.angle", motor.id), ARMS[k], "quantity-arm-angle", "rad"));
            out.push(SignalInfo::new(
                format!("gearbox.{}.output_torque", motor.id),
                motor.key,
                "quantity-gearbox-torque",
                "N m",
            ));
        }
        out.push(SignalInfo::new("kinematics.condition", "group-kinematics", "quantity-condition-number", ""));
        out.push(SignalInfo::new("plate.slide", "group-plate", "quantity-plate-slide", "m"));
        if self.amplifier.is_some() {
            out.push(SignalInfo::new("plate.amplifier_twist", "group-plate", "quantity-amplifier-twist", "rad"));
        }
        self.effect_infos(&mut out);
        out
    }

    /// Per arm its angle and gearbox torque, the condition number, the parts' slide against each other (2 h) and with
    /// effects.amplifier_compliance the amplifier's twist.
    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (t, _) = self.arms(s);
        let gear = self.gear_output(s, torque);
        for k in 0..4 {
            out.extend([t[k], gear[k]]);
        }
        let (x, j, _) = self.pose_at(s);
        out.push(condition_number(&j));
        out.push(2.0 * x[3]);
        if self.amplifier.is_some() {
            out.push(self.twist(s).0);
        }
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.loss_signals(&self.losses(s, torque), out);
    }

    /// The four joints' bearing friction, rotary contacts (N m over rad/s at the arm).
    fn friction_contacts(&self) -> Vec<sim_core::FrictionContact> {
        (0..4).map(|k| sim_core::FrictionContact { id: JOINT_CONTACTS[k], owner_key: ARMS[k] }).collect()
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

    /// The four gearboxes, where there are gearboxes (not on a direct drive).
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        if self.joints[0].gearbox.is_coupling() {
            return Vec::new();
        }
        [
            ("gearbox_1", "motor-arm-1"),
            ("gearbox_2", "motor-arm-2"),
            ("gearbox_3", "motor-arm-3"),
            ("gearbox_4", "motor-arm-4"),
        ]
        .into_iter()
        .enumerate()
        .map(|(k, (id, owner_key))| ThermalPart {
            id,
            kind: "gearbox",
            owner_key,
            scene_part: "gearbox",
            scene_index: k,
        })
        .collect()
    }

    /// On the two plate parts the push of each forearm pair, which hold both parts, the carriage and what pushes on the tool:
    /// three balances of the whole plate and one of the two parts' slide against each other.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<Arrow>) {
        use sim_core::draw::{mix, scale, unit};
        if self.rod_lost.is_some() {
            return;
        }
        let ((t, _), (y, _)) = (self.elbows(s), self.lateral(s));
        let x = self.pose_moved(t, y).0;
        let acc = sim_components::base::tool_rates(self, s, torque);
        let slide = acc[3] / self.kappa;
        let m = 2.0 * self.m_part + self.carried();
        let turned = self.kappa * (self.tool_inertia() * acc[3] - self.push[3]);
        let needed = std::array::from_fn(|i| match i {
            3 => 2.0 * self.m_part * slide + turned,
            _ => m * (acc[i] + if i == 2 { self.g } else { 0.0 }) - self.push[i],
        });
        let rows = self.legs.constraint_on(&self.legs.elbows_at(t, y), x);
        let Some(push) = solve4(&std::array::from_fn(|i| std::array::from_fn(|k| rows[k][i])), needed) else { return };
        for k in 0..4 {
            let [(from, to), (other, end)] =
                self.legs.rods_moved(k, t[k], y[k], x, self.plate_radius, self.rod_spacing);
            let along = unit([rows[k][0], rows[k][1], rows[k][2]]);
            let force = scale(along, push[k] * sim_core::draw::norm([rows[k][0], rows[k][1], rows[k][2]]));
            out.push(Arrow { pos: mix(to, end, 0.5), force, owner_key: "force-rod" });
            out.push(Arrow { pos: mix(from, other, 0.5), force: scale(force, -1.0), owner_key: "force-rod" });
        }
    }

    fn scene(&self, s: &[f64], out: &mut Scene) {
        self.draw(s, out);
        if out.exaggeration != 1.0 && self.bending.is_some() {
            // The same with the arms straight, from which the bend is drawn larger.
            let (mut still, mut rest) = (s.to_vec(), Scene::default());
            still[self.bend_at()..self.bend_at() + 16].fill(0.0);
            self.draw(&still, &mut rest);
            out.enlarge(&rest);
        }
    }

    /// The tool's point, the plate parts' centre (the carriage hangs under it): the machine's frame is the scene's.
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        Some([tool_pose[0], tool_pose[1], tool_pose[2]])
    }

    /// The carriage and the payload under it as boxes, where `scene` draws them.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        let (x, ..) = self.pose_at(s);
        sim_core::scene::scene_boxes(&self.on_carriage([x[0], x[1], x[2]], self.turn(s).0), &["carriage", "payload"])
    }
    fn collision_turns(&self, s: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        let (x, ..) = self.pose_at(s);
        sim_core::scene::scene_turns(&self.on_carriage([x[0], x[1], x[2]], self.turn(s).0), &["carriage", "payload"])
    }

    /// The two plate parts, the eight forearm rods, the four upper arms and the tool's bar under the carriage, each
    /// the capsule along the segment `scene` draws, of half its width: exact for a round piece of that width, and no
    /// wider than the drawn strip anywhere along it.
    fn collision_capsules(&self, s: &[f64]) -> Vec<sim_core::Capsule> {
        let ((t, _), (y, _)) = (self.elbows(s), self.lateral(s));
        let (x, ..) = self.pose_moved(t, y);
        let capsule = |(from, to): (V3, V3), width: f64| sim_core::Capsule { from, to, radius: width / 2.0 };
        let mut out: Vec<_> = self.plate_bars(x).into_iter().map(|bar| capsule(bar, PLATE_WIDTH)).collect();
        for k in 0..4 {
            let rods = self.legs.rods_moved(k, t[k], y[k], x, self.plate_radius, self.rod_spacing);
            // Of a broken rod (`rod_lost`) its joint on the plate is left, so that the others keep their places in the list.
            out.extend((0..).zip(rods).map(|(r, (top, plate))| {
                capsule((if self.rod_lost == Some(2 * k + r) { plate } else { top }, plate), ROD_WIDTH)
            }));
            out.push(capsule(self.arm(k, t, y), ARM_WIDTH));
        }
        out.push(capsule(self.tool_bar([x[0], x[1], x[2]], self.turn(s).0), TOOL_BAR_WIDTH));
        out
    }

    /// The parts that meet at a joint, as `collision_capsules` and `collision_bodies` order them: the carriage with the
    /// plate parts whose racks it hangs from, the tool's bar it carries and the payload under it; the tool's bar with
    /// the plate parts and the payload it grips; each plate part with the rods on its ends; each pair of rods with its
    /// upper arm. Every other pair is checked, rods against rods and the carriage against the rods' ends too: the
    /// tool's turn slides the plate parts, and the rods' ends with them, over the carriage.
    fn connected_bodies(&self, _s: &[f64], boxes: usize, capsules: usize) -> Option<Vec<(usize, usize)>> {
        if capsules != 15 {
            return None;
        }
        let (plate, tool) = (|part: usize| boxes + part, boxes + 14);
        let rods = |k: usize| [boxes + 2 + 3 * k, boxes + 3 + 3 * k];
        let mut pairs = vec![(0, plate(0)), (0, plate(1)), (0, tool), (plate(0), tool), (plate(1), tool)];
        // The payload hangs from the tool, below the carriage.
        if boxes > 1 {
            pairs.extend([(1, tool), (0, 1)]);
        }
        for k in 0..4 {
            let (on, arm, [a, b]) = (plate(k / 2), boxes + 4 + 3 * k, rods(k));
            pairs.extend([(on, a), (on, b), (a, arm), (b, arm)]);
        }
        Some(pairs)
    }

    /// With effects.joint_elasticity: per arm its gearbox's spring (K1) between the rotor and the rest of the motor's
    /// rigid inertia at the pose, over the ratio squared; the arms' bending and the amplifier are left out.
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        if !self.elastic {
            return Vec::new();
        }
        let whole = sim_components::control::rigid_inertias(self, tool_pose);
        self.joints.iter().zip(whole).map(|(j, whole)| j.train(whole)).collect()
    }

    /// The lowest of the arms' modes (`modes_at`), with the gearboxes' springs (effects.joint_elasticity): what an input
    /// shaper on the path is for. The tool's turn on the amplifier is in `modes`.
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.modes_at(tool_pose, false).first().map(|mode| mode.0)
    }

    /// The mode of `resonance_hz`: the joints' turns in the arm angles, rotors and tool still; scaled so that the tool
    /// point's largest travel along an axis is 1 m.
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        let (hz, _, v) = self.modes_at(tool_pose, false).into_iter().next()?;
        let x = self.coordinates(tool_pose);
        let (j, jy) = self.legs.jacobians(self.legs.inverse(x)?, [0.0; 4], x)?;
        // The joints' turns, the elbows' turns and moves (with bending arms; else the arm angles alone).
        let block = |at: usize| -> V4 { std::array::from_fn(|k| v.get(at + k).copied().unwrap_or(0.0)) };
        let (root, tip, moves) =
            if self.bending.is_some() { (block(0), block(4), block(8)) } else { (block(0), block(0), [0.0; 4]) };
        let (a, b) = (mul4(&j, tip), mul4(&jy, moves));
        let largest = (0..3).fold(0f64, |m, k| m.max((a[k] + b[k]).abs()));
        let mut shape = vec![0.0; self.state_len()];
        for k in 0..4 {
            shape[k] = root[k] / largest;
        }
        if self.bending.is_some() {
            let at = self.bend_at();
            for k in 0..4 {
                shape[at + k] = (tip[k] - root[k]) / largest;
                shape[at + 8 + k] = moves[k] / largest;
            }
        }
        Some((hz, shape))
    }

    /// The arms' four modes (with effects.joint_elasticity) and the tool's turn on the amplifier (with
    /// effects.amplifier_compliance), lowest first.
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.modes_with(tool_pose, false)
    }

    /// The arms' modes leave the tool out where it is on the amplifier's spring (`modes_at`), whose own mode holds the
    /// slide (`amplifier_mode`).
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        let mut out: Vec<(Mode, Vec<f64>)> = Vec::new();
        for (hz, damping, v) in self.modes_at(tool_pose, false) {
            let mut shape = vec![0.0; self.state_len()];
            shape[..4].copy_from_slice(&v[..4]);
            if self.amplifier.is_some() {
                shape[self.turn_at()] = f64::NAN;
            }
            if self.bending.is_some() {
                for k in 0..4 {
                    shape[self.bend_at() + k] = v[4 + k] - v[k];
                    shape[self.bend_at() + 8 + k] = v[8 + k];
                }
            }
            out.push((Mode { hz, damping }, shape));
        }
        out.extend(self.amplifier_mode().map(|mode| {
            let mut shape = vec![0.0; self.state_len()];
            shape[self.turn_at()] = 1.0;
            (mode, shape)
        }));
        out.sort_by(|a, b| a.0.hz.total_cmp(&b.0.hz));
        out
    }

    /// `modes` with the gearboxes' hysteresis stiffness added (K1 + sigma): the frequencies of a small ringing. The
    /// amplifier's spring has no hysteresis: its mode stays.
    fn modes_small_amplitude(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.modes_with(tool_pose, true)
    }
}

/// The forearm rods', upper arms', plate parts' and tool bar's width as drawn and as collision capsules (twice their
/// radius), m.
const ROD_WIDTH: f64 = 0.014;
/// The tube's mode, the static shape psi = (3 xi^2 - xi^3) / 2 along the arm (xi = s / L_a, consistent with
/// k_b = 3 E I / L_a, `beam::STATIC_SHAPE_MASS`): int(xi psi) = 11/40 over int(psi) = 3/8, 11/15, where its momentum
/// out of the plane acts; int(xi psi) itself, the tube's in-plane momentum that moves with its turn.
const TUBE_CENTROID: f64 = sim_components::beam::STATIC_SHAPE_MOMENT / sim_components::beam::STATIC_SHAPE_PARTICIPATION;
const TUBE_MOMENT: f64 = sim_components::beam::STATIC_SHAPE_MOMENT;
const ARM_WIDTH: f64 = 0.05;
const PLATE_WIDTH: f64 = 0.03;
const TOOL_BAR_WIDTH: f64 = 0.015;

#[cfg(test)]
mod tests;
