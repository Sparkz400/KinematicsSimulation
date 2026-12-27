//! Wafer handler: the R-theta-Z arm of semiconductor and flat-panel handling. A column lifts (Z, motor 3, on a ball
//! screw) and turns (theta, motor 1) an arm of two links of equal length L in the horizontal plane. The upper arm turns
//! on the column (motor 2, riding on the column); inside it a band from a pulley fixed to the column to one on the
//! forearm turns the forearm against the upper arm at 2:1, and inside the forearm a band from a pulley fixed to the upper
//! arm to one on the end effector turns the effector against the forearm at 1:2. So the one motor 2 runs the wrist along
//! the radial line and the effector keeps pointing outwards along it. The tool pose is (r, theta, z): r the wafer
//! centre's distance from the column axis along the effector's direction, theta that direction, z the lift.
//!
//! Angle convention: phi is the upper arm's angle from the radial line (the column's direction theta), positive
//! anticlockwise; the links' absolute angles are
//!
//! ```text
//! upper arm  a1 = theta + phi
//! forearm    a2 = theta - phi + beta      (2:1 against the upper arm: a2 - a1 = -2 phi)
//! effector   a3 = theta + gamma           (1:2 against the forearm: a3 - a2 = phi)
//! wrist      W = L u(a1) + L u(a2) = 2 L cos(phi) u(theta)          (beta = gamma = 0)
//! wafer      C = W + e u(a3),  r = 2 L cos(phi) + e
//! ```
//!
//! with u(a) = (cos a, sin a) and e the effector's length from the wrist to the wafer centre. beta and gamma are the
//! bands' stretch (effects.band_elasticity), zero where they are rigid. dr/dphi = -2 L sin(phi): zero at full extension
//! (phi = 0, r = 2 L + e), the singular pose; largest at phi = 90 degrees (the wrist over the column). The working range
//! keeps phi above the angle where 1 / sin(phi) (`condition`) passes `workspace.max_condition_number`.
//!
//! Dynamics: four bodies in the plane (upper arm, forearm, effector, wafer) and the column's turn, each body's kinetic
//! energy 1/2 m |v|^2 + 1/2 I w^2 with v = J_v q' and w = a_k . q' over q = [theta, phi, beta, gamma] (Kane's method):
//!
//! ```text
//! M(q) q'' + h(q, q') = Q,   M = J_c + sum m J_v^T J_v + I a_k a_k^T,   h = sum m J_v^T (dJ_v/dt q')
//! ```
//!
//! h carries the centrifugal and Coriolis coupling of theta and phi: turning at theta' pushes the arm outwards (the
//! classic handler error, the wafer pushed out in a fast turn, held by motor 2), and extending at phi' during a turn
//! drags on motor 1. Gravity acts along -z, on the joints' bearings: it loads the Z motor alone. Each band is a loop of
//! two spans of stiffness k and pretension T0 over a distal pulley of radius r_b (the proximal one 2 r_b at the elbow
//! band, r_b / 2 at the wrist band); its stretch s1 = -r_b1 beta, s2 = r_b2 (beta / 2 - gamma), the spans' tensions
//! T0 +- k s (none once a span runs slack), and its torques on beta and gamma r_b1 dT1 - r_b2 dT2 / 2 and r_b2 dT2.
//! Motors 1 and 2 drive theta and phi through `RotaryJoint`s, elastic or rigid (effects.joint_elasticity); the Z stroke
//! is a `RotaryJoint` on a `BallScrew` (motor 3's own config) that lifts the column, the links and the wafer, elastic or
//! rigid by the same switch: elastic, the coupling's and the screw's stiffness in series is a spring between the rotor
//! and the column (`Lift`), whose mode with the rotor held is sqrt(K / m) / 2 pi.

use sim_components::catalog::motor_config;
use sim_components::chain::generalized_eigen;
use sim_components::joint::RotaryJoint;
use sim_components::mech::{GearTorque, Gearbox, ThermalFeedback};
use sim_components::transmission::BallScrew;
use sim_core::{
    AxisInfo, Config, ConfigError, ENERGY_PARTS, LOSS_PREFIX, Label, Machine, MachineEntry, Mode, MotorInfo, Part,
    RatingCheck, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};

const I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

pub static ENTRY: MachineEntry = MachineEntry {
    id: "wafer-handler",
    key: "machine-wafer-handler",
    default_config: include_str!("../default.toml"),
    i18n: I18N,
    simple: include_str!("../simple.toml"),
    design: "",
    build,
    suite_configs,
};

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
    sim_components::base::mount(cfg, Box::new(WaferHandler::new(cfg)?))
}

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 15] = [
    // The rotor without its brake, as the hand calculations have it.
    "motor.rotor_inertia_kgm2 = 9.3e-6",
    "screw.nominal_diameter_m = 0.016",
    "screw.root_diameter_m = 0.0135",
    "screw.nut_stiffness_n_m = 2.0e+08",
    "screw.preload_n = 200.0",
    "screw.dynamic_load_rating_n = 7000.0",
    "screw.static_load_rating_n = 12000.0",
    "screw.max_dn = 70000.0",
    "gearbox.stiffness_nm_rad = 25000.0",
    "gearbox.stiffness_k2_nm_rad = 25000.0",
    "gearbox.stiffness_k3_nm_rad = 25000.0",
    "gearbox.3.stiffness_nm_rad = 3000.0",
    "gearbox.3.stiffness_k2_nm_rad = 3000.0",
    "gearbox.3.stiffness_k3_nm_rad = 3000.0",
    "gearbox.3.damping_nm_s_rad = 0.2",
];

/// The shipped config with `HAND_VALUES`: the gearbox's drag and lost motion and the shaft's breaking away, on here since
/// before `sim_core::testkit::by_hand` came, are in the tests' hand calculations.
pub fn hand_config() -> Config {
    let mut cfg = ENTRY.config();
    HAND_VALUES.iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off: the effects above, the dampers of the gearboxes, the stops and
/// the bands.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    for key in [
        "gearbox.damping_nm_s_rad",
        "joint.stop_damping_nm_s_rad",
        "slide.stop_damping_n_s_m",
        "elbow_band.span_damping_n_s_m",
        "wrist_band.span_damping_n_s_m",
    ] {
        cfg.set_text(&format!("{key} = 0.0")).unwrap();
    }
    cfg
}

/// Loss-free models: rigid, elastic gearboxes, elastic bands and both, with and without the wafer; the elastic one
/// with part heating and the temperature feedback (no loss, so the gearboxes stay at ambient).
fn suite_configs() -> Vec<Config> {
    let mut out = Vec::new();
    for (gears, bands, payload) in
        [(false, false, true), (false, false, false), (true, true, true), (true, true, false), (false, true, true)]
    {
        let mut cfg = lossless_config();
        cfg.set_text(&format!("effects.joint_elasticity = {gears}")).unwrap();
        cfg.set_text(&format!("effects.band_elasticity = {bands}")).unwrap();
        cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
        cfg.set_text(&format!("effects.part_heating = {}", gears && payload)).unwrap();
        cfg.set_text(&format!("effects.thermal_feedback = {}", gears && payload)).unwrap();
        out.push(cfg);
    }
    out
}

/// A vector in the plane, (x, y).
pub type V2 = [f64; 2];
/// The arm's coordinates [theta, phi, beta, gamma], or rates of them.
pub type Q = [f64; 4];
/// A 4 x 4 matrix over them.
pub type Mat = [[f64; 4]; 4];

fn unit(a: f64) -> V2 {
    [a.cos(), a.sin()]
}

fn normal(a: f64) -> V2 {
    [-a.sin(), a.cos()]
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Solves the leading `n` x `n` system m x = b by Gaussian elimination with partial pivoting; `None` where it is
/// singular. The entries beyond `n` come out zero.
pub fn solve(m: &Mat, b: &Q, n: usize) -> Option<Q> {
    let (mut a, mut x) = (*m, *b);
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if !(a[p][c].abs() > 1e-300) {
            return None;
        }
        a.swap(c, p);
        x.swap(c, p);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            for k in c..n {
                a[r][k] -= f * a[c][k];
            }
            x[r] -= f * x[c];
        }
    }
    let mut out = [0.0; 4];
    for c in (0..n).rev() {
        let rest: f64 = (c + 1..n).map(|k| a[c][k] * out[k]).sum();
        out[c] = (x[c] - rest) / a[c][c];
    }
    out.iter().all(|v| v.is_finite()).then_some(out)
}

/// The damping ratio of the mode of K v = lambda M v at `lambda` under the damping matrix C, over the leading `n`
/// coordinates: v'Cv / (2 w v'Mv), w = sqrt(lambda), the shape v by inverse iteration on K - lambda (1 + 1e-9) M.
pub fn modal_damping(m: &Mat, k: &Mat, c: &Mat, n: usize, lambda: f64) -> f64 {
    let shift = lambda * (1.0 + 1e-9);
    let a: Mat = std::array::from_fn(|i| std::array::from_fn(|j| k[i][j] - shift * m[i][j]));
    let mut v: Q = [1.0, 0.7, 0.4, 0.2];
    for _ in 0..3 {
        let Some(next) = solve(&a, &v, n) else { break };
        let size = dot(&next, &next).sqrt();
        v = next.map(|x| x / size);
    }
    let quad = |p: &Mat| (0..n).map(|i| v[i] * (0..n).map(|j| p[i][j] * v[j]).sum::<f64>()).sum::<f64>();
    quad(c) / (2.0 * lambda.sqrt() * quad(m))
}

/// The links' absolute angles over q = [theta, phi, beta, gamma]: upper arm, forearm, effector.
pub const LINK_ANGLES: [Q; 3] = [[1.0, 1.0, 0.0, 0.0], [1.0, -1.0, 1.0, 0.0], [1.0, 0.0, 0.0, 1.0]];

/// A rigid body of the arm: its mass, its inertia about its own centre (about z), and its centre's distance from the
/// joint it turns about, along its link.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    pub mass: f64,
    pub inertia: f64,
    pub centre: f64,
}

/// The arm's geometry and masses, apart from drives and bands.
#[derive(Debug, Clone)]
pub struct Arm {
    /// Both links' length L, and the effector's from the wrist to the wafer centre.
    pub link: f64,
    pub effector: f64,
    /// What turns with the column about its axis (the column's top, motor 2, the shoulder pulley), kg m^2.
    pub column_inertia: f64,
    /// Upper arm, forearm, effector.
    pub bodies: [Body; 3],
    /// The wafer, its centre at the effector's length.
    pub wafer: Body,
}

impl Arm {
    /// The links' absolute angles at q.
    pub fn angles(q: &Q) -> [f64; 3] {
        LINK_ANGLES.map(|a| dot(&a, q))
    }

    /// r(phi) = 2 L cos(phi) + e, and its first and second derivative by phi.
    pub fn reach(&self, phi: f64) -> [f64; 3] {
        let (s, c) = phi.sin_cos();
        let two_l = 2.0 * self.link;
        [two_l * c + self.effector, -two_l * s, -two_l * c]
    }

    /// The upper arm's angle phi from the radial line for a reach r; NaN beyond 2 L + e or behind -2 L + e.
    pub fn phi(&self, r: f64) -> f64 {
        let c = (r - self.effector) / (2.0 * self.link);
        if (-1.0..=1.0).contains(&c) { c.acos() } else { f64::NAN }
    }

    /// The segments from the column axis to a point on link `k` at `d` from its joint: (length, link).
    fn segments(&self, k: usize, d: f64) -> impl Iterator<Item = (f64, usize)> {
        (0..k).map(|j| (self.link, j)).chain(std::iter::once((d, k)))
    }

    /// The point on link `k` at `d` from its joint.
    pub fn point(&self, q: &Q, k: usize, d: f64) -> V2 {
        let a = Self::angles(q);
        self.segments(k, d).fold([0.0; 2], |p, (l, j)| {
            let u = unit(a[j]);
            [p[0] + l * u[0], p[1] + l * u[1]]
        })
    }

    /// That point's Jacobian dp/dq (rows x and y) and its acceleration at q'' = 0 (the centripetal terms).
    pub fn point_motion(&self, q: &Q, qd: &Q, k: usize, d: f64) -> ([Q; 2], V2) {
        let a = Self::angles(q);
        let w = LINK_ANGLES.map(|row| dot(&row, qd));
        let (mut jac, mut bias) = ([[0.0; 4]; 2], [0.0; 2]);
        for (l, j) in self.segments(k, d) {
            let (n, u) = (normal(a[j]), unit(a[j]));
            for r in 0..2 {
                for c in 0..4 {
                    jac[r][c] += l * n[r] * LINK_ANGLES[j][c];
                }
                bias[r] -= l * w[j] * w[j] * u[r];
            }
        }
        (jac, bias)
    }

    /// The wafer centre at q.
    pub fn wafer_centre(&self, q: &Q) -> V2 {
        self.point(q, 2, self.effector)
    }

    /// The bodies with their link and centre: upper arm, forearm, effector, and the wafer while it is held.
    fn moving(&self, wafer: f64) -> impl Iterator<Item = (usize, Body)> + '_ {
        let Body { mass, inertia, .. } = self.wafer;
        let held = (2, Body { centre: self.effector, mass: wafer * mass, inertia: wafer * inertia });
        let list = [(0, self.bodies[0]), (1, self.bodies[1]), (2, self.bodies[2]), held];
        list.into_iter().take(if wafer > 0.0 { 4 } else { 3 })
    }

    /// The mass matrix M (column, links, effector, and the wafer while held) and the velocity term h = sum m J_v^T
    /// (dJ_v/dt q') at q and q', over all four coordinates.
    pub fn dynamics(&self, q: &Q, qd: &Q, wafer: f64) -> (Mat, Q) {
        let (mut m, mut h) = ([[0.0; 4]; 4], [0.0; 4]);
        m[0][0] = self.column_inertia;
        for (k, body) in self.moving(wafer) {
            let (jac, bias) = self.point_motion(q, qd, k, body.centre);
            for r in 0..4 {
                for c in 0..4 {
                    m[r][c] += body.mass * (jac[0][r] * jac[0][c] + jac[1][r] * jac[1][c])
                        + body.inertia * LINK_ANGLES[k][r] * LINK_ANGLES[k][c];
                }
                h[r] += body.mass * (jac[0][r] * bias[0] + jac[1][r] * bias[1]);
            }
        }
        (m, h)
    }

    /// The mass the arm moves in the plane (links, effector, wafer while held), kg.
    pub fn mass(&self, wafer: f64) -> f64 {
        self.moving(wafer).map(|(_, b)| b.mass).sum()
    }
}

/// A band in a link: a loop of two spans over a distal pulley of radius `radius` (the proximal pulley's radius is the
/// coupling's ratio times it), each span of `stiffness` and `damping`, tensioned to `pretension`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    pub radius: f64,
    pub stiffness: f64,
    pub damping: f64,
    pub pretension: f64,
}

impl Band {
    fn from_config(cfg: &Config, table: &str) -> Result<Self, ConfigError> {
        Ok(Self {
            radius: cfg.positive(&format!("{table}.pulley_radius_m"))?,
            stiffness: cfg.positive(&format!("{table}.span_stiffness_n_m"))?,
            damping: cfg.non_negative(&format!("{table}.span_damping_n_s_m"))?,
            pretension: cfg.positive(&format!("{table}.pretension_n"))?,
        })
    }

    /// A span's tension at an elongation `e` beyond its pretensioned length and its rate: T0 + k e + c e' while its
    /// spring holds tension, none once it runs slack.
    pub fn span_tension(&self, e: f64, rate: f64) -> f64 {
        if self.pretension + self.stiffness * e > 0.0 {
            self.pretension + self.stiffness * e + self.damping * rate
        } else {
            0.0
        }
    }

    /// The tension of the span stretched by `s` less that of the other, shortened by it.
    pub fn difference(&self, s: f64, rate: f64) -> f64 {
        self.span_tension(s, rate) - self.span_tension(-s, -rate)
    }

    /// The work stored in both spans from their pretensioned length: the integral of T0 + k x from 0 to +-s, constant
    /// once a span is slack: k s^2 while both hold tension.
    pub fn energy(&self, s: f64) -> f64 {
        let span = |e: f64| {
            let (t, k) = (self.pretension, self.stiffness);
            if t + k * e > 0.0 { t * e + 0.5 * k * e * e } else { -0.5 * t * t / k }
        };
        span(s) + span(-s)
    }

    /// The power its spans' dampers take: c s'^2 per span that holds tension.
    pub fn loss(&self, s: f64, rate: f64) -> f64 {
        let taut = |e: f64| self.pretension + self.stiffness * e > 0.0;
        (taut(s) as u8 + taut(-s) as u8) as f64 * self.damping * rate * rate
    }

    /// Its torsional stiffness at the distal pulley while both spans hold tension: 2 k r^2.
    pub fn torsional_stiffness(&self) -> f64 {
        2.0 * self.stiffness * self.radius * self.radius
    }
}

/// How the effector holds the wafer (`[wafer]`), for the verdict "wafer-slip".
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Hold {
    /// On friction pads, by its weight: it slips when |a_xy| > mu (g + a_z).
    Pads { mu: f64 },
    /// On vacuum pads: by its weight and the vacuum's force F over its mass m, |a_xy| > mu (g + a_z + F / m).
    Vacuum { mu: f64, lift: f64 },
    /// Clamped at its edge: up to an acceleration the grip takes, whatever its weight.
    Edge { acceleration: f64 },
}

impl Hold {
    fn from_config(cfg: &Config, wafer_kg: f64) -> Result<Self, ConfigError> {
        Ok(match cfg.get("wafer.hold")?.as_str() {
            Some("pads") => Self::Pads { mu: cfg.positive("wafer.friction_coefficient")? },
            Some("vacuum") => Self::Vacuum {
                mu: cfg.positive("wafer.friction_coefficient")?,
                lift: cfg.positive("wafer.vacuum_area_m2")? * cfg.positive("wafer.vacuum_pa")? / wafer_kg.max(1e-9),
            },
            Some("edge") => Self::Edge { acceleration: cfg.positive("wafer.edge_grip_acceleration_m_s2")? },
            _ => return Err(ConfigError::Invalid("wafer.hold".into())),
        })
    }

    /// The config values `at_rest` is worked out from (the wafer's mass besides).
    pub fn keys(&self) -> &'static [&'static str] {
        match self {
            Self::Pads { .. } => &["wafer.friction_coefficient"],
            Self::Vacuum { .. } => &["wafer.friction_coefficient", "wafer.vacuum_area_m2", "wafer.vacuum_pa"],
            Self::Edge { .. } => &["wafer.edge_grip_acceleration_m_s2"],
        }
    }

    /// The highest in-plane acceleration it holds at rest under gravity `g`, m/s^2: mu g, mu (g + F / m), or the grip's.
    pub fn at_rest(&self, g: f64) -> f64 {
        match *self {
            Self::Pads { mu } => mu * g,
            Self::Vacuum { mu, lift } => mu * (g + lift),
            Self::Edge { acceleration } => acceleration,
        }
    }

    /// The wafer's in-plane acceleration `a_xy` at the vertical acceleration `a_z` as the in-plane acceleration that asks
    /// the same share of the hold at rest: |a_xy| (g + F / m) / (g + a_z + F / m) on pads, |a_xy| clamped at the edge. A
    /// wafer lifted off its pads (g + a_z + F / m <= 0) asks without bound: 1e9 m/s^2.
    pub fn equivalent(&self, a_xy: f64, a_z: f64, g: f64) -> f64 {
        let lift = match *self {
            Self::Pads { .. } => 0.0,
            Self::Vacuum { lift, .. } => lift,
            Self::Edge { .. } => return a_xy.abs(),
        };
        let (rest, now) = (g + lift, g + a_z + lift);
        if a_xy == 0.0 || rest <= 0.0 {
            a_xy.abs()
        } else if now <= 0.0 {
            1e9
        } else {
            a_xy.abs() * rest / now
        }
    }
}

/// The Z stroke: the column on a ball screw (in N and m) behind its coupling. Its state is [position, speed, brake]; with
/// effects.joint_elasticity also [rotor angle, rotor speed]: the screw's and the coupling's stiffness (the joint's
/// gearbox, `Converter::apply` having put the screw's in series, K = 1 / (1 / K_coupling + 1 / K_screw) in N/m) is a
/// spring between the rotor (a body of its own, J_rotor) and the column (m): m z'' = F_gear + stops and friction + weight,
/// J_rotor w' = motor torque - gear torque, as the arm's joints have it. With the rotor held the column rings at
/// sqrt(K / m) / 2 pi (`modes`). The coupling's damper bridges its own spring, not the screw's: with it the state ends in
/// the gear's Maxwell arm's (`Gearbox::arm`).
struct Lift {
    elastic: bool,
    joint: RotaryJoint,
    /// What it lifts besides the wafer (column, motors 1 and 2, links, effector), kg; the wafer while it is held.
    load: f64,
    payload: f64,
    g: f64,
    screw: BallScrew,
    /// An obstacle's push on the tool along the stroke (`Machine::set_tool_force`), N, held until changed.
    push: f64,
    /// A force between the lift and its screw or guide (`Machine::set_axis_force`), N.
    axis_push: f64,
}

impl Lift {
    fn mass(&self, share: f64) -> f64 {
        self.load + share * self.payload
    }

    /// The weight along the stroke (negative: down).
    fn weight(&self, share: f64) -> f64 {
        -self.g * self.mass(share)
    }

    fn ratio(&self) -> f64 {
        self.joint.ratio()
    }

    /// The gear has a Maxwell arm (a damped coupling before the screw), its state x[5].
    fn relaxes(&self) -> bool {
        self.elastic && self.joint.gearbox.relax_stiffness > 0.0
    }

    fn arm(&self, x: &[f64]) -> f64 {
        if self.relaxes() { x[5] } else { 0.0 }
    }

    /// The elastic gear's torques, its arm with them.
    fn gear(&self, x: &[f64]) -> GearTorque {
        self.joint.gearbox.torque_with(x[3], x[4], x[0], x[1], self.arm(x))
    }

    /// The acceleration, and the force into the screw after the rotor's own acceleration and out of it:
    /// (m + eta i^2 J_rotor) q'' = eta drive + weight + stops and friction.
    fn solve(&self, x: &[f64], torque: f64, engaged: bool, share: f64) -> (f64, f64, f64) {
        let (j, i) = (&self.joint, self.ratio());
        if self.elastic {
            // The gearbox's spring between the rotor and the column: (acceleration, torque into it, force out of it).
            let gear = self.gear(x);
            let acc = (gear.output + j.output_torque(x[0], x[1]) + self.weight(share) + self.push + self.axis_push)
                / self.mass(share);
            return (acc, gear.rotor * i, gear.output);
        }
        let drive = j.rigid_drive(torque, x[0] * i, x[1] * i, x[2], engaged).0;
        let rest = self.weight(share) + j.output_torque(x[0], x[1]) + self.push + self.axis_push;
        let (m, r) = (self.mass(share), j.reflected_inertia());
        // The loss factor of the torque going in, at its fixed point (`mech::settled_loss`).
        let solve = |loss: f64| (loss * drive + rest) / (m + loss * r);
        let [loss] =
            sim_components::mech::settled_loss([1.0], |&[loss]| [j.gearbox.loss_factor(drive - r * solve(loss), x[1])]);
        let acc = (loss * drive + rest) / (m + loss * r);
        let into = drive - r * acc;
        (acc, into, loss * into)
    }

    /// Kinetic, potential and elastic (stops) energy.
    fn energy(&self, x: &[f64], share: f64) -> [f64; 3] {
        if self.elastic {
            let kinetic = 0.5 * self.mass(share) * x[1] * x[1] + 0.5 * self.joint.rotor_inertia * x[4] * x[4];
            let spring = self.joint.stop_energy(x[0]) + self.joint.gearbox.energy_with(x[3], x[0], self.arm(x));
            return [kinetic, -self.weight(share) * x[0], spring];
        }
        let kinetic = 0.5 * (self.mass(share) + self.joint.reflected_inertia()) * x[1] * x[1];
        [kinetic, -self.weight(share) * x[0], self.joint.stop_energy(x[0])]
    }

    /// The rotor's angle and speed.
    fn rotor(&self, x: &[f64]) -> (f64, f64) {
        if self.elastic { (x[3], x[4]) } else { (x[0] * self.ratio(), x[1] * self.ratio()) }
    }

    /// Powers lost in its guides, its motor's friction with the brake, its coupling and screw, its stops and what the
    /// ripple gives off; and the coupling's loss as a torque at the rotor.
    fn losses(&self, x: &[f64], torque: f64, engaged: bool, share: f64) -> ([f64; 5], f64) {
        let i = self.ratio();
        let (rotor, speed) = self.rotor(x);
        let [friction, stop, shaft, drag] = self.joint.losses(x[0], x[1], speed, x[2], engaged);
        let other = (torque - self.joint.ripple.apply(torque, rotor)) * speed;
        if self.elastic {
            let g = self.gear(x);
            let loss = self.joint.gearbox.loss_power_with(rotor, speed, x[0], x[1], self.arm(x));
            return ([friction, shaft, loss + drag, stop, other], g.rotor - g.output / i);
        }
        let (_, into, out) = self.solve(x, torque, engaged, share);
        ([friction, shaft, (into - out) * x[1] + drag, stop, other], (into - out) / i)
    }

    /// The motor torque's parts (`TORQUE_PARTS`).
    fn torque_parts(&self, x: &[f64], torque: f64, engaged: bool, share: f64) -> [f64; 4] {
        let (j, i) = (&self.joint, self.ratio());
        let (acc, ..) = self.solve(x, torque, engaged, share);
        let (_, gear_at_rotor) = self.losses(x, torque, engaged, share);
        let held = j.brake.torque(engaged, self.rotor(x).1, x[2]).0;
        let parts = [
            (self.mass(share) + j.reflected_inertia()) * acc / i,
            -self.weight(share) / i,
            j.shaft.torque(self.rotor(x).1) + held + gear_at_rotor + j.friction.torque(x[1]) / i,
        ];
        [parts[0], parts[1], parts[2], torque - parts.iter().sum::<f64>()]
    }

    /// Rigid, loss-free: (m q'' - weight) / i + J_rotor i q''.
    fn feedforward(&self, acc: f64, share: f64) -> f64 {
        (self.mass(share) * acc - self.weight(share)) / self.ratio() + self.joint.rotor_inertia * self.ratio() * acc
    }
}

pub struct WaferHandler {
    arm: Arm,
    /// Motor 1 turns the column (theta), motor 2 the upper arm on it (phi).
    joints: [RotaryJoint; 2],
    thermal: [Option<ThermalFeedback>; 2],
    /// The elbow's band and the wrist's.
    bands: [Band; 2],
    /// effects.joint_elasticity and effects.band_elasticity.
    elastic: bool,
    bands_elastic: bool,
    lift: Lift,
    /// What the Z stroke lifts besides the arm (column, motors 1 and 2), for the frame's momentum.
    carriage: f64,
    required_life: Option<f64>,
    g: f64,
    hold: Hold,
    slip_limit: f64,
    direction_limit: f64,
    band_limit: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    brake_engaged: bool,
    /// An obstacle's push on the arm's coordinates (`Machine::set_tool_force`), held until changed; the lift's is the
    /// lift's.
    push: Q,
    dwelling: bool,
    max_condition: f64,
    axes: Vec<AxisInfo>,
    motors: Vec<MotorInfo>,
    rest_slack: f64,
}

/// The losses of one moment: per joint its friction, its motor's friction with the brake, its gearbox; the stops, what
/// the ripple gives off, the elbow's and the wrist's band; and per joint the gearbox loss as a torque at the rotor.
struct Losses {
    powers: [f64; 10],
    gear_at_rotor: V2,
}

impl WaferHandler {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let link = cfg.positive("geometry.link_m")?;
        let effector = cfg.positive("geometry.effector_m")?;
        let body = |name: &str| -> Result<Body, ConfigError> {
            Ok(Body {
                mass: cfg.positive(&format!("mass.{name}_kg"))?,
                inertia: cfg.non_negative(&format!("mass.{name}_inertia_kgm2"))?,
                centre: cfg.non_negative(&format!("mass.{name}_centre_m"))?,
            })
        };
        let payload = cfg.bool("effects.payload")?;
        let wafer_kg = cfg.positive("mass.payload_kg")?;
        let wafer = if payload {
            Body { mass: wafer_kg, inertia: cfg.non_negative("mass.payload_inertia_kgm2")?, centre: effector }
        } else {
            Body { mass: 0.0, inertia: 0.0, centre: effector }
        };
        let arm = Arm {
            link,
            effector,
            column_inertia: cfg.positive("mass.column_inertia_kgm2")?,
            bodies: [body("upper_arm")?, body("forearm")?, body("effector")?],
            wafer,
        };
        let g = sim_components::gripper::gravity(cfg)?;
        let theta = RotaryJoint::from_config(cfg)?;
        let own = motor_config(cfg, "2")?;
        let phi = RotaryJoint::from_config(&own)?;
        if !(phi.range.0 > 0.0 && phi.range.1 < std::f64::consts::PI) {
            return Err(ConfigError::Invalid("joint.2.min_angle_deg".into()));
        }
        let (r_min, r_max) = (cfg.f64("workspace.min_reach_m")?, cfg.positive("workspace.max_reach_m")?);
        if !(r_min > 0.0 && r_min < r_max) {
            return Err(ConfigError::Invalid("workspace.min_reach_m".into()));
        }
        let span = |id: &str| -> Result<(f64, f64), ConfigError> {
            let (min, max) =
                (cfg.f64(&format!("axis.{id}.min_angle_deg"))?, cfg.f64(&format!("axis.{id}.max_angle_deg"))?);
            if min >= max {
                return Err(ConfigError::Invalid(format!("axis.{id}.max_angle_deg")));
            }
            Ok((min.to_radians(), max.to_radians()))
        };
        let mut axes = vec![
            Self::axis_info(cfg, "r", "axis-reach", "m", (r_min, r_max))?,
            Self::axis_info(cfg, "theta", "axis-turn", "rad", span("theta")?)?,
        ];
        let carriage = cfg.non_negative("z_axis.carriage_kg")?;
        let z = motor_config(cfg, "3")?;
        let mut joint = RotaryJoint::linear_from_config(&z)?;
        let screw = BallScrew::from_config(&z)?;
        if screw.length < joint.range.1 {
            return Err(ConfigError::Invalid("screw.length_m".into()));
        }
        // The column on the nut's spring, without the wafer (`Converter::apply_back`'s damper of the screw).
        screw.converter(screw.softest_position()).apply_to(&z, &mut joint, carriage + arm.mass(0.0))?;
        // The nut's preload drags like friction in the guides, as a force at the nut.
        if z.bool("effects.joint_friction")? {
            joint.friction.coulomb += screw.preload_torque() * screw.ratio();
        }
        axes.push(Self::axis_info(cfg, "z", "axis-lift", "m", joint.range)?);
        let lift = Lift {
            elastic: cfg.bool("effects.joint_elasticity")?,
            joint,
            load: carriage + arm.mass(0.0),
            payload: arm.wafer.mass,
            g,
            screw,
            push: 0.0,
            axis_push: 0.0,
        };
        let hold = Hold::from_config(cfg, wafer_kg)?;
        let factor = cfg.positive("ratings.wafer_slip_safety_factor")?;
        let mut handler = Self {
            arm,
            joints: [theta, phi],
            thermal: [ThermalFeedback::from_config(cfg)?, ThermalFeedback::from_config(&own)?],
            bands: [Band::from_config(cfg, "elbow_band")?, Band::from_config(cfg, "wrist_band")?],
            elastic: cfg.bool("effects.joint_elasticity")?,
            bands_elastic: cfg.bool("effects.band_elasticity")?,
            lift,
            carriage,
            required_life: cfg.f64("ratings.required_life_h").ok(),
            g,
            hold,
            slip_limit: hold.at_rest(g) / factor,
            direction_limit: cfg.positive("ratings.direction_tolerance_rad")?,
            band_limit: cfg.positive("ratings.band_max_pretension_share")?,
            payload_share: 1.0,
            brake_engaged: false,
            push: [0.0; 4],
            dwelling: false,
            max_condition: cfg.positive("workspace.max_condition_number")?,
            axes,
            motors: vec![
                MotorInfo { id: "1", key: "motor-turn" },
                MotorInfo { id: "2", key: "motor-reach" },
                MotorInfo { id: "3", key: "motor-lift" },
            ],
            rest_slack: 0.0,
        };
        // The reach's range within the upper arm's stops and the condition number.
        for r in [r_min, r_max] {
            if handler.unreachable(&[r, 0.0, handler.axes[2].min], 0.0).is_some() {
                return Err(ConfigError::Invalid("workspace.max_reach_m".into()));
            }
        }
        handler.rest_slack = handler.rest_sag();
        Ok(handler)
    }

    /// An axis from `[axis.<id>]`, its limits in m or rad.
    fn axis_info(
        cfg: &Config,
        id: &'static str,
        key: &'static str,
        unit: &'static str,
        (min, max): (f64, f64),
    ) -> Result<AxisInfo, ConfigError> {
        Ok(AxisInfo {
            id,
            key,
            unit,
            min,
            max,
            max_vel: cfg.positive(&format!("axis.{id}.max_velocity_{unit}_s"))?,
            max_acc: cfg.positive(&format!("axis.{id}.max_acceleration_{unit}_s2"))?,
            max_jerk: cfg.positive(&format!("axis.{id}.max_jerk_{unit}_s3"))?,
        })
    }

    /// How far the motors' pose can be from the wafer's at rest: each gearbox at either side of its backlash (nothing
    /// loads them at rest, gravity being out of the plane): the column's half play in rad on theta, the upper arm's
    /// times the most dr/dphi, 2 L, on r; plus a tenth. At least the default 0.1 mm; that alone in the rigid model. The
    /// allowance holds anywhere on the stroke: the screw's stiffness where it is softest there (`Gearbox::softest`).
    fn rest_sag(&self) -> f64 {
        if !self.elastic {
            return 1e-4;
        }
        let [theta, phi] = [&self.joints[0], &self.joints[1]].map(|j| j.gearbox.half_backlash);
        // The stroke's: half its play and what its weight compresses the screw by, m g / K, in m.
        let k = self.lift.joint.gearbox.softest(self.lift.joint.range).stiffness;
        let lift = self.lift.joint.gearbox.half_backlash + if k > 0.0 { -self.lift.weight(1.0) / k } else { 0.0 };
        (1.1 * theta.max(2.0 * self.arm.link * phi).max(lift)).max(1e-4)
    }

    pub fn arm(&self) -> &Arm {
        &self.arm
    }

    pub fn bands(&self) -> &[Band; 2] {
        &self.bands
    }

    /// The highest in-plane acceleration "wafer-slip" allows, m/s^2.
    pub fn slip_limit(&self) -> f64 {
        self.slip_limit
    }

    /// The number of the arm's coordinates in the state: theta and phi, and beta and gamma with elastic bands.
    fn nq(&self) -> usize {
        if self.bands_elastic { 4 } else { 2 }
    }

    fn planar_len(&self) -> usize {
        2 * self.nq() + if self.elastic { 6 } else { 2 }
    }

    /// The arm's coordinates and rates of a state, beta and gamma zero where the bands are rigid.
    fn coordinates(&self, s: &[f64]) -> (Q, Q) {
        let n = self.nq();
        let (mut q, mut qd) = ([0.0; 4], [0.0; 4]);
        q[..n].copy_from_slice(&s[..n]);
        qd[..n].copy_from_slice(&s[n..2 * n]);
        (q, qd)
    }

    /// Rotor angles and speeds of a state.
    fn rotors(&self, s: &[f64]) -> (V2, V2) {
        let n = self.nq();
        if self.elastic {
            ([s[2 * n], s[2 * n + 1]], [s[2 * n + 2], s[2 * n + 3]])
        } else {
            let i = [self.joints[0].ratio(), self.joints[1].ratio()];
            ([s[0] * i[0], s[1] * i[1]], [s[n] * i[0], s[n + 1] * i[1]])
        }
    }

    fn brakes(&self, s: &[f64]) -> V2 {
        let at = self.planar_len() - 2;
        [s[at], s[at + 1]]
    }

    /// `Machine::twist` and `twist_at`: the motors' angles for the lift's nut place, or none for the far end's.
    fn twist_for(&self, angle: Option<&[f64]>, torque: &[f64], acc: &[f64], out: &mut [f64]) {
        let joints = [&self.joints[0], &self.joints[1], &self.lift.joint];
        for (k, j) in joints.into_iter().enumerate() {
            out[k] = if self.elastic {
                let gear = match angle {
                    Some(a) if k == 2 => j.gearbox.at(a[k] / j.ratio()),
                    _ => std::borrow::Cow::Borrowed(&j.gearbox),
                };
                j.ratio() * gear.static_twist((torque[k] - j.rotor_inertia * acc[k]) * j.ratio())
            } else {
                0.0
            };
        }
    }

    /// The Z stroke's state: [position, speed, brake], and with elastic gearboxes [rotor angle, rotor speed] after them,
    /// and the gear's arm's where it has one (`Lift::relaxes`).
    fn lift_state<'a>(&self, s: &'a [f64]) -> &'a [f64] {
        let at = self.planar_len();
        &s[at..at + self.lift_len()]
    }

    fn lift_len(&self) -> usize {
        if self.lift.relaxes() {
            6
        } else if self.elastic {
            5
        } else {
            3
        }
    }

    /// The bands' stretches and their rates: s1 = -r1 beta, s2 = r2 (beta / 2 - gamma).
    fn stretches(&self, q: &Q, qd: &Q) -> [V2; 2] {
        let [r1, r2] = [self.bands[0].radius, self.bands[1].radius];
        [[-r1 * q[2], -r1 * qd[2]], [r2 * (0.5 * q[2] - q[3]), r2 * (0.5 * qd[2] - qd[3])]]
    }

    /// The bands' generalised forces on beta and gamma (zero on theta and phi).
    fn band_forces(&self, q: &Q, qd: &Q) -> Q {
        if !self.bands_elastic {
            return [0.0; 4];
        }
        let [[s1, v1], [s2, v2]] = self.stretches(q, qd);
        let (d1, d2) = (self.bands[0].difference(s1, v1), self.bands[1].difference(s2, v2));
        [0.0, 0.0, self.bands[0].radius * d1 - 0.5 * self.bands[1].radius * d2, self.bands[1].radius * d2]
    }

    /// The bands' tension swings over their pretension (k s / T0, signed): `from_stretch`, from their stretch (elastic
    /// bands), else from the forces the rigid model asks of them at the arm's acceleration `qdd`: dT2 = G_gamma / r2,
    /// dT1 = (G_beta + G_gamma / 2) / r1 of G = M q'' + h over all four coordinates, half of each per span.
    fn band_shares(&self, q: &Q, qd: &Q, qdd: &Q, from_stretch: bool) -> V2 {
        if from_stretch {
            let [[s1, _], [s2, _]] = self.stretches(q, qd);
            return [0, 1].map(|k| self.bands[k].stiffness * [s1, s2][k] / self.bands[k].pretension);
        }
        let (m, h) = self.arm.dynamics(q, qd, self.payload_share);
        let g: Q = std::array::from_fn(|r| dot(&m[r], qdd) + h[r]);
        let [b1, b2] = self.bands;
        let (d2, d1) = (g[3] / b2.radius, (g[2] + 0.5 * g[3]) / b1.radius);
        [0.5 * d1 / b1.pretension, 0.5 * d2 / b2.pretension]
    }

    /// The tool's (r, theta) and their rates at q and q': in the rigid-band model r(phi) and the column's angle; with
    /// elastic bands from the wafer centre C, r signed along the column's direction and theta its polar angle, so that C
    /// = r u(theta), and r' = u . C', theta' = n . C' / r.
    fn plane_tool(&self, q: &Q, qd: &Q) -> (V2, V2) {
        if !self.bands_elastic {
            let [r, dr, _] = self.arm.reach(q[1]);
            return ([r, q[0]], [dr * qd[1], qd[0]]);
        }
        let c = self.arm.wafer_centre(q);
        let (jac, _) = self.arm.point_motion(q, qd, 2, self.arm.effector);
        let v = [dot(&jac[0], qd), dot(&jac[1], qd)];
        let (s, k) = q[0].sin_cos();
        let local = [k * c[0] + s * c[1], -s * c[0] + k * c[1]];
        let sign = if local[0] >= 0.0 { 1.0 } else { -1.0 };
        let r = sign * local[0].hypot(local[1]);
        let theta = q[0] + (sign * local[1]).atan2(sign * local[0]);
        let (u, n) = (unit(theta), normal(theta));
        ([r, theta], [dot(&u, &v), dot(&n, &v) / r])
    }

    /// The effector's direction less the wafer centre's polar angle: the turn of the effector out of the radial line
    /// through its wafer, which the bands' stretch gives; zero with rigid bands.
    fn direction_error(&self, q: &Q, qd: &Q) -> f64 {
        if !self.bands_elastic {
            return 0.0;
        }
        Arm::angles(q)[2] - self.plane_tool(q, qd).0[1]
    }

    /// The arm's coordinates, rates and accelerations for a tool pose, speed and acceleration in the rigid model: theta
    /// = theta, phi = acos((r - e) / 2 L), phi' = r' / r_phi, phi'' = (r'' - r_phiphi phi'^2) / r_phi.
    fn joint_motion(&self, pos: &[f64], vel: &[f64], acc: &[f64]) -> (Q, Q, Q) {
        let phi = self.arm.phi(pos[0]);
        let [_, d1, d2] = self.arm.reach(phi);
        let w = vel[0] / d1;
        ([pos[1], phi, 0.0, 0.0], [vel[1], w, 0.0, 0.0], [acc[1], (acc[0] - d2 * w * w) / d1, 0.0, 0.0])
    }

    /// Rigid gearboxes: the arm's acceleration, and per joint the torque into its gearbox (after the rotor's own
    /// acceleration) and out of it.
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> (Q, V2, V2) {
        let n = self.nq();
        let (q, qd) = self.coordinates(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, h) = self.arm.dynamics(&q, &qd, self.payload_share);
        let bands = self.band_forces(&q, &qd);
        let drive: V2 = std::array::from_fn(|k| {
            self.joints[k].rigid_drive(torque[k], rotor[k], rotor_speed[k], brakes[k], self.brake_engaged).0
        });
        let push = self.push;
        let rest: Q = std::array::from_fn(|k| {
            bands[k] - h[k] + push[k] + if k < 2 { self.joints[k].output_torque(q[k], qd[k]) } else { 0.0 }
        });
        let at = |loss: V2| -> Q {
            let mut m = mass;
            let mut rhs = rest;
            for k in 0..2 {
                m[k][k] += loss[k] * self.joints[k].reflected_inertia();
                rhs[k] += loss[k] * drive[k];
            }
            solve(&m, &rhs, n).unwrap_or([f64::NAN; 4])
        };
        // The loss factors of the torques going in, at their fixed point (`mech::settled_loss`).
        let loss = sim_components::mech::settled_loss([1.0; 2], |loss| {
            let acc = at(*loss);
            std::array::from_fn(|k| {
                self.joints[k].gearbox.loss_factor(drive[k] - self.joints[k].reflected_inertia() * acc[k], qd[k])
            })
        });
        let acc = at(loss);
        let into: V2 = std::array::from_fn(|k| drive[k] - self.joints[k].reflected_inertia() * acc[k]);
        (acc, into, std::array::from_fn(|k| loss[k] * into[k]))
    }

    /// The arm's accelerations in either model.
    fn arm_acceleration(&self, s: &[f64], torque: &[f64]) -> Q {
        if self.elastic {
            let mut d = vec![0.0; self.state_len()];
            self.derivatives(s, torque, &mut d);
            let n = self.nq();
            std::array::from_fn(|k| if k < n { d[n + k] } else { 0.0 })
        } else {
            self.rigid_solve(s, torque).0
        }
    }

    /// The torque each gearbox passes to its link.
    fn gear_output(&self, s: &[f64], torque: &[f64]) -> V2 {
        if self.elastic {
            let n = self.nq();
            std::array::from_fn(|k| {
                self.joints[k].gearbox.torque(s[2 * n + k], s[2 * n + 2 + k], s[k], s[n + k]).output
            })
        } else {
            self.rigid_solve(s, torque).2
        }
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let n = self.nq();
        let (q, qd) = self.coordinates(s);
        let (mass, _) = self.arm.dynamics(&q, &qd, self.payload_share);
        let mut kinetic = 0.5 * (0..n).map(|r| qd[r] * dot(&mass[r][..n], &qd[..n])).sum::<f64>();
        let mut elastic: f64 = (0..2).map(|k| self.joints[k].stop_energy(q[k])).sum();
        if self.bands_elastic {
            let [[s1, _], [s2, _]] = self.stretches(&q, &qd);
            elastic += self.bands[0].energy(s1) + self.bands[1].energy(s2);
        }
        if self.elastic {
            for k in 0..2 {
                kinetic += 0.5 * self.joints[k].rotor_inertia * s[2 * n + 2 + k].powi(2);
                elastic += self.joints[k].gearbox.energy(s[2 * n + k], q[k]);
            }
        } else {
            kinetic += 0.5 * (0..2).map(|k| self.joints[k].reflected_inertia() * qd[k] * qd[k]).sum::<f64>();
        }
        // Nothing in the plane rises or falls: the potential energy is the Z stroke's alone.
        let own = self.lift.energy(self.lift_state(s), self.payload_share);
        [kinetic + own[0], own[1], elastic + own[2]]
    }

    fn losses(&self, s: &[f64], torque: &[f64]) -> Losses {
        let n = self.nq();
        let (q, qd) = self.coordinates(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let mut powers = [0.0; 10];
        let mut gear_at_rotor = [0.0; 2];
        let rigid = (!self.elastic).then(|| self.rigid_solve(s, torque));
        let (mut stops, mut other) = (0.0, 0.0);
        for k in 0..2 {
            let joint = &self.joints[k];
            let [friction, stop, shaft, drag] =
                joint.losses(q[k], qd[k], rotor_speed[k], brakes[k], self.brake_engaged);
            let gear = match &rigid {
                Some((_, into, out)) => {
                    gear_at_rotor[k] = (into[k] - out[k]) / joint.ratio();
                    (into[k] - out[k]) * qd[k]
                }
                None => {
                    let (r, w) = (s[2 * n + k], s[2 * n + 2 + k]);
                    let g = joint.gearbox.torque(r, w, q[k], qd[k]);
                    gear_at_rotor[k] = g.rotor - g.output / joint.ratio();
                    joint.gearbox.loss_power(r, w, q[k], qd[k])
                }
            };
            powers[3 * k..3 * k + 3].copy_from_slice(&[friction, shaft, gear + drag]);
            stops += stop;
            other += (torque[k] - joint.ripple.apply(torque[k], rotor[k])) * rotor_speed[k];
        }
        let ([.., stop, ripple], _) =
            self.lift.losses(self.lift_state(s), torque[2], self.brake_engaged, self.payload_share);
        powers[6] = stops + stop;
        powers[7] = other + ripple;
        if self.bands_elastic {
            let [[s1, v1], [s2, v2]] = self.stretches(&q, &qd);
            powers[8] = self.bands[0].loss(s1, v1);
            powers[9] = self.bands[1].loss(s2, v2);
        }
        Losses { powers, gear_at_rotor }
    }

    /// The wafer centre's acceleration in the plane at a state's arm accelerations `qdd`.
    fn wafer_acceleration(&self, q: &Q, qd: &Q, qdd: &Q) -> V2 {
        let (jac, bias) = self.arm.point_motion(q, qd, 2, self.arm.effector);
        [dot(&jac[0], qdd) + bias[0], dot(&jac[1], qdd) + bias[1]]
    }

    /// The torque breakdown, loss powers, energies of the effect views.
    fn view_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (q, qd) = self.coordinates(s);
        let (_, rotor_speed) = self.rotors(s);
        let brakes = self.brakes(s);
        let (mass, h) = self.arm.dynamics(&q, &qd, self.payload_share);
        let acc = self.arm_acceleration(s, torque);
        let losses = self.losses(s, torque);
        for k in 0..2 {
            let joint = &self.joints[k];
            let i = joint.ratio();
            let held = joint.brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).0;
            let parts = [
                (dot(&mass[k], &acc) + h[k] + joint.reflected_inertia() * acc[k]) / i,
                // Gravity acts out of the plane, on the joints' bearings.
                0.0,
                joint.shaft.torque(rotor_speed[k]) + held + losses.gear_at_rotor[k] + joint.friction.torque(qd[k]) / i,
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(losses.powers);
        out.extend(self.energy_parts(s));
        let (state, at) = (self.lift_state(s), (torque[2], self.brake_engaged, self.payload_share));
        out.extend(self.lift.torque_parts(state, at.0, at.1, at.2));
        out.extend(&self.lift.losses(state, at.0, at.1, at.2).0[..3]);
    }

    /// The torque parts and loss powers of motor `motor`.
    fn motor_infos(motor: &MotorInfo, joint: &str, coupled: bool) -> (Vec<SignalInfo>, Vec<SignalInfo>) {
        let parts = TORQUE_PARTS.map(|part| {
            SignalInfo::new(
                format!("motor.{}.torque_{part}", motor.id),
                motor.key,
                &format!("quantity-torque-{part}"),
                "N m",
            )
        });
        let gear = if coupled { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" };
        let losses = vec![
            SignalInfo::new(format!("{LOSS_PREFIX}joint_{}", motor.id), joint, "quantity-friction-power", "W"),
            SignalInfo::new(
                format!("{LOSS_PREFIX}shaft_{}", motor.id),
                motor.key,
                "quantity-shaft-friction-power",
                "W",
            ),
            SignalInfo::new(format!("{LOSS_PREFIX}gearbox_{}", motor.id), motor.key, gear, "W"),
        ];
        (parts.to_vec(), losses)
    }

    fn effect_infos(&self, out: &mut Vec<SignalInfo>) {
        let arms: Vec<_> = (0..2)
            .map(|k| {
                Self::motor_infos(&self.motors[k], ["column", "upper-arm"][k], self.joints[k].gearbox.is_coupling())
            })
            .collect();
        out.extend(arms.iter().flat_map(|(parts, _)| parts.clone()));
        out.extend(arms.into_iter().flat_map(|(_, losses)| losses));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}hard_stops"), "group-joint", "quantity-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}other"), "loss-other", "quantity-power-given-off", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}band_elbow"), "elbow-band", "quantity-band-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}band_wrist"), "wrist-band", "quantity-band-damping-power", "W"));
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        let (parts, losses) = Self::motor_infos(&self.motors[2], self.axes[2].key, self.lift.joint.coupled);
        out.extend(parts);
        out.extend(losses);
    }

    /// The effector as the scene draws it, from behind the wrist to under the wafer's middle, at the height `z`.
    fn effector(&self, q: &Q, z: f64) -> Part {
        let (wrist, centre) = (self.arm.point(q, 1, self.arm.link), self.arm.wafer_centre(q));
        let (dx, dy) = (centre[0] - wrist[0], centre[1] - wrist[1]);
        let at = [0.5 * (wrist[0] + centre[0]), 0.5 * (wrist[1] + centre[1]), z];
        let shape = Shape::Box { size: [dx.hypot(dy) + 0.06, 0.06, 0.006] };
        let turned = sim_core::draw::about([0.0, 0.0, 1.0], dy.atan2(dx));
        Part::new("effector", shape, at, [0.85, 0.85, 0.8]).facing(turned)
    }

    /// The parts an obstacle can hit: the wafer as the box round it, and the effector.
    fn bodies(&self, s: &[f64]) -> Vec<Part> {
        let (q, _) = self.coordinates(s);
        let z = self.lift_state(s)[0] + 0.07;
        let mut out: Vec<Part> = self.on_effector(&q, z).into_iter().filter(|part| part.id == "wafer").collect();
        out.push(self.effector(&q, z));
        out
    }

    /// The scene's parts that move with the wafer: the effector and the wafer at the arm's coordinates.
    fn on_effector(&self, q: &Q, z: f64) -> Vec<Part> {
        let wrist = self.arm.point(q, 1, self.arm.link);
        let centre = self.arm.wafer_centre(q);
        let mut parts = vec![Part::new(
            "effector",
            Shape::Segment { to: [centre[0], centre[1], z], width: 0.06 },
            [wrist[0], wrist[1], z],
            [0.85, 0.85, 0.8],
        )];
        if self.payload_share > 0.0 && self.arm.wafer.mass > 0.0 {
            parts.push(Part::new(
                "wafer",
                Shape::Box { size: [0.3, 0.3, 0.002] },
                [centre[0], centre[1], z + 0.005],
                [0.35, 0.4, 0.6],
            ));
        }
        parts
    }
}

impl Machine for WaferHandler {
    /// In the machine's frame (x, y in the plane, z up, the column's axis at the origin): each link, the effector and
    /// the wafer at their centres moving in the plane and up with the stroke, turning at their links' rates; the column
    /// and the rotors spinning about z; the rest of what the stroke lifts at the axis.
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        use sim_components::base::{add_point, add_spin};
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let (q, qd) = self.coordinates(s);
        let (z, vz) = (self.lift_state(s)[0], self.lift_state(s)[1]);
        for (k, body) in self.arm.moving(self.payload_share) {
            let p = self.arm.point(&q, k, body.centre);
            let (jac, _) = self.arm.point_motion(&q, &qd, k, body.centre);
            let v = [dot(&jac[0], &qd), dot(&jac[1], &qd)];
            add_point(&mut f, body.mass, [p[0], p[1], z], [v[0], v[1], vz]);
            add_spin(&mut f, [0.0, 0.0, 1.0], body.inertia, dot(&LINK_ANGLES[k], &qd));
        }
        add_point(&mut f, self.carriage, [0.0, 0.0, z], [0.0, 0.0, vz]);
        add_spin(&mut f, [0.0, 0.0, 1.0], self.arm.column_inertia, qd[0]);
        let rotor_speed = self.rotors(s).1;
        for k in 0..2 {
            add_spin(&mut f, [0.0, 0.0, 1.0], self.joints[k].rotor_inertia, rotor_speed[k]);
        }
        add_spin(&mut f, [0.0, 0.0, 1.0], self.lift.joint.spin(), self.lift.rotor(self.lift_state(s)).1);
        Some(f)
    }

    fn tool_place(&self, tool_pose: &[f64]) -> [f64; 3] {
        let u = unit(tool_pose[1]);
        [tool_pose[0] * u[0], tool_pose[0] * u[1], tool_pose[2]]
    }
    /// The wafer centre (`tool_place`) moves with the base by its translation and tilt (as the
    /// default moves a point), told along and across the radial line: r by the move along u(theta), theta by the move
    /// across it over r, z by the move up.
    fn base_shift(&self, tool_pose: &[f64], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) {
        let (r, theta) = (tool_pose[0], tool_pose[1]);
        let (u, n, at) = (unit(theta), normal(theta), self.tool_place(tool_pose));
        let p: [f64; 3] = std::array::from_fn(|k| at[k] - pivot[k]);
        let t = [shift[3], shift[4], shift[5]];
        let moved = [t[1] * p[2] - t[2] * p[1], t[2] * p[0] - t[0] * p[2], t[0] * p[1] - t[1] * p[0]];
        let d: [f64; 3] = std::array::from_fn(|k| shift[k] + moved[k]);
        let across = d[0] * n[0] + d[1] * n[1];
        out[0] = d[0] * u[0] + d[1] * u[1];
        out[1] = if r.abs() > 1e-9 { across / r } else { t[2] };
        out[2] = d[2];
    }

    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        let (n, (q, qd)) = (self.nq(), self.coordinates(s));
        let mass = self.arm.dynamics(&q, &qd, self.payload_share).0;
        let mut all = sim_components::base::SpeedMass::new(speeds, out);
        all.add(&[n, n + 1, n + 2, n + 3][..n], |r, c| mass[r][c]);
        for (k, joint) in self.joints.iter().enumerate() {
            if self.elastic {
                all.add_own(2 * n + 2 + k, joint.rotor_inertia);
            } else {
                all.add_own(n + k, joint.reflected_inertia());
            }
        }
        let (at, lift) = (self.planar_len(), &self.lift);
        all.add_own(at + 1, lift.mass(self.payload_share));
        if self.elastic {
            all.add_own(at + 4, lift.joint.rotor_inertia);
        } else {
            all.add_own(at + 1, lift.joint.reflected_inertia());
        }
        true
    }
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }

    /// NaN where the reach is beyond the arm's: the controller never asks for one (see `unreachable`).
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        motors[0] = self.joints[0].ratio() * tool[1];
        motors[1] = self.joints[1].ratio() * self.arm.phi(tool[0]);
        motors[2] = self.lift.ratio() * tool[2];
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        tool[0] = self.arm.reach(motors[1] / self.joints[1].ratio())[0];
        tool[1] = motors[0] / self.joints[0].ratio();
        tool[2] = motors[2] / self.lift.ratio();
    }

    fn state_len(&self) -> usize {
        self.planar_len() + self.lift_len()
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let n = self.nq();
        let q = [tool[1], self.arm.phi(tool[0])];
        state.clear();
        state.extend(q);
        state.resize(2 * n, 0.0);
        let mut rotors = Vec::new();
        for k in 0..2 {
            let joint = &self.joints[k];
            // At rest the gearbox holds the link against its stops; gravity gives it nothing to hold, nor the bands.
            let out = -joint.output_torque(q[k], 0.0);
            let rotor =
                joint.ratio() * (q[k] + if self.elastic { joint.gearbox.static_twist_at(q[k], out) } else { 0.0 });
            rotors.push(rotor);
            torque[k] = joint.ripple.invert(out / joint.ratio(), rotor);
        }
        if self.elastic {
            state.extend(rotors);
            state.extend([0.0; 2]);
        }
        state.extend([0.0; 2]);
        // The stroke holds what it lifts.
        let (z, i) = (tool[2], self.lift.ratio());
        let out = -self.lift.weight(self.payload_share) - self.lift.joint.output_torque(z, 0.0);
        let rotor = i * (z + if self.elastic { self.lift.joint.gearbox.static_twist_at(z, out) } else { 0.0 });
        let held = if self.elastic { self.lift.joint.gearbox.held_at(z, out) } else { out };
        torque[2] = self.lift.joint.ripple.invert(held / i, rotor);
        state.extend([z, 0.0, 0.0]);
        if self.elastic {
            state.extend([rotor, 0.0]);
        }
        if self.lift.relaxes() {
            state.push(self.lift.joint.gearbox.arm_rest(rotor, z));
        }
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let n = self.nq();
        let at = self.planar_len();
        let state = self.lift_state(s);
        out[at] = state[1];
        out[at + 1] = self.lift.solve(state, torque[2], self.brake_engaged, self.payload_share).0;
        out[at + 2] = self.lift.joint.brake.torque(self.brake_engaged, self.lift.rotor(state).1, state[2]).1;
        if self.elastic {
            let j = &self.lift.joint;
            let gear = self.lift.gear(state);
            let (rotor_acc, _) = j.rotor_under(torque[2], state[3], state[4], gear, state[2], self.brake_engaged);
            (out[at + 3], out[at + 4]) = (state[4], rotor_acc);
            if self.lift.relaxes() {
                out[at + 5] = j.gearbox.arm(state[3], state[0], state[5]).1;
            }
        }
        out[..n].copy_from_slice(&s[n..2 * n]);
        if !self.elastic {
            let (acc, ..) = self.rigid_solve(s, torque);
            let (_, rotor_speed) = self.rotors(s);
            let brakes = self.brakes(s);
            out[n..2 * n].copy_from_slice(&acc[..n]);
            for k in 0..2 {
                out[2 * n + k] = self.joints[k].brake.torque(self.brake_engaged, rotor_speed[k], brakes[k]).1;
            }
            return;
        }
        let (q, qd) = self.coordinates(s);
        let (mass, h) = self.arm.dynamics(&q, &qd, self.payload_share);
        let (mut rhs, push) = (self.band_forces(&q, &qd), self.push);
        for r in 0..4 {
            rhs[r] += push[r] - h[r];
        }
        for k in 0..2 {
            let joint = &self.joints[k];
            let (gear, rotor_acc, brake_rate) = joint.rotor(
                torque[k],
                s[2 * n + k],
                s[2 * n + 2 + k],
                q[k],
                qd[k],
                s[2 * n + 4 + k],
                self.brake_engaged,
            );
            rhs[k] += gear.output + joint.output_torque(q[k], qd[k]);
            out[2 * n + k] = s[2 * n + 2 + k];
            out[2 * n + 2 + k] = rotor_acc;
            out[2 * n + 4 + k] = brake_rate;
        }
        let acc = solve(&mass, &rhs, n).unwrap_or([f64::NAN; 4]);
        out[n..2 * n].copy_from_slice(&acc[..n]);
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (q, qd) = self.coordinates(s);
        let (p, v) = self.plane_tool(&q, &qd);
        pos[..2].copy_from_slice(&p);
        vel[..2].copy_from_slice(&v);
        (pos[2], vel[2]) = (self.lift_state(s)[0], self.lift_state(s)[1]);
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let n = self.nq();
        let d1 = self.arm.reach(s[1])[1];
        let w = [vel[1], vel[0] / d1];
        s[n..n + 2].copy_from_slice(&w);
        if self.elastic {
            for k in 0..2 {
                s[2 * n + 2 + k] = self.joints[k].ratio() * w[k];
            }
        }
        let at = self.planar_len();
        s[at + 1] = vel[2];
        if self.elastic {
            s[at + 4] = self.lift.ratio() * vel[2];
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (rotor, speed) = self.rotors(s);
        pos[..2].copy_from_slice(&rotor);
        vel[..2].copy_from_slice(&speed);
        (pos[2], vel[2]) = self.lift.rotor(self.lift_state(s));
    }

    /// Rigid, loss-free, at rest: M q'' at the joints over the ratio, plus the rotor's own J_rotor i q''; the stroke's
    /// (m q'' - weight) / i + J_rotor i q''.
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        self.feedforward_torque_moving(pos, &[0.0; 3], acc, out);
    }

    /// With the speed: the joints' motion (`joint_motion`), M q'' + h at the joints over the ratio, plus the rotor's own
    /// J_rotor i q''.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let (q, qd, qdd) = self.joint_motion(pos, vel, acc);
        let (mass, h) = self.arm.dynamics(&q, &qd, self.payload_share);
        for k in 0..2 {
            let joint = &self.joints[k];
            let at_joint = mass[k][0] * qdd[0] + mass[k][1] * qdd[1] + h[k];
            out[k] = at_joint / joint.ratio() + joint.rotor_inertia * joint.ratio() * qdd[k];
        }
        out[2] = self.lift.feedforward(acc[2], self.payload_share);
    }

    /// The rigid model at q'' = 0: per joint the motor shaft's friction (with the gearbox's drag) at i q' and the joint's
    /// own friction (bearings, the Z guides and the nut's preload) with the gearbox's loss on it and on the weight
    /// (`Gearbox::friction_at_rotor`).
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let (_, qd, _) = self.joint_motion(pos, vel, &[0.0; 3]);
        let weight = -self.lift.weight(self.payload_share);
        let joints = [(&self.joints[0], qd[0], 0.0), (&self.joints[1], qd[1], 0.0), (&self.lift.joint, vel[2], weight)];
        for (k, (joint, v, load)) in joints.into_iter().enumerate() {
            out[k] = joint.shaft.torque(joint.ratio() * v)
                + joint.gearbox.friction_at_rotor(joint.friction.torque(v), load, v);
        }
    }

    /// The rating checks' values in the rigid model at a tool pose, speed and acceleration (`rating_checks`' order):
    /// the screw's speed, force and d n, its life's damage rates with the friction (the two nut halves' summed);
    /// "wafer-slip" NaN: the plan's rows are linear in the acceleration and the speed squared along the path, and the size of the wafer's acceleration, a vector's length, is not (it
    /// is judged, and `sim-cli optimise` keeps it, the cycle's axis limits are sized for it); "effector-direction" NaN
    /// (the rigid model has none); the bands' tension swings (`band_shares`), linear in the acceleration.
    fn rigid_checks(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let force = self.lift.mass(self.payload_share) * (acc[2] + self.g);
        let mut screw = Vec::new();
        self.lift.screw.signals(vel[2], force, &mut screw);
        let mut worn = Vec::new();
        self.lift.screw.signals(vel[2], force + self.lift.joint.friction.torque(vel[2]), &mut worn);
        for check in self.lift.screw.rating_checks("z", 2, self.required_life) {
            out.push(match check.check {
                "screw-speed" | "screw-bearing-speed" => screw[0],
                "screw-dn" => screw[1],
                "screw-buckling" | "screw-static" => force,
                "screw-bearing-static" => screw[4],
                "screw-life" => worn[2] + worn[3],
                _ => f64::NAN,
            });
        }
        let (q, qd, qdd) = self.joint_motion(pos, vel, acc);
        let shares = self.band_shares(&q, &qd, &qdd, false);
        out.extend([f64::NAN, f64::NAN, shares[0], shares[1]]);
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
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        let ((q, qd), lift) = (self.coordinates(s), self.lift_state(s));
        (0..2)
            .map(|k| self.joints[k].stop_substeps(q[k], qd[k], dt))
            .fold(self.lift.joint.stop_substeps(lift[0], lift[1], dt), u32::max)
    }
    /// The push acts on the arm's coordinates beyond the gearboxes (`pushed`, on the bands' too where they are elastic)
    /// and on the lift's load, in either model; its power is the budget's crash row.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        let n = self.nq();
        self.push[..n].copy_from_slice(&force[..n]);
        self.lift.push = force[n];
        true
    }
    /// The arm's own coordinates and the stroke: the effector turns out of the radial line through its wafer on the bands'
    /// stretch and its middle moves at another speed than the wafer, so the tool's do not tell what a push works on.
    fn contact_axes(&self) -> usize {
        self.nq() + 1
    }
    fn contact_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let n = self.nq();
        pos[..n].copy_from_slice(&s[..n]);
        vel[..n].copy_from_slice(&s[n..2 * n]);
        (pos[n], vel[n]) = (self.lift_state(s)[0], self.lift_state(s)[1]);
    }
    fn contact_placed(&self, s: &[f64], at: &[f64], out: &mut Vec<f64>) {
        let n = self.nq();
        out.clear();
        out.extend_from_slice(s);
        out[..n].copy_from_slice(&at[..n]);
        out[self.planar_len()] = at[n];
    }
    /// The lift alone runs on a guide of its own: a force along the arm's reach or turn is refused.
    fn set_axis_force(&mut self, force: &[f64]) -> bool {
        self.lift.axis_push = force[2];
        force[..2] == [0.0; 2]
    }
    fn set_dwelling(&mut self, dwelling: bool) {
        self.dwelling = dwelling;
    }

    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        let lift = (2, &self.lift.joint.gearbox.loose);
        self.joints.iter().enumerate().map(|(k, j)| (k, &j.gearbox.loose)).chain([lift]).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        self.joints.iter_mut().chain([&mut self.lift.joint]).map(|j| &mut j.gearbox.loose).collect()
    }

    fn memory(&self) -> Vec<f64> {
        Gearbox::anchors(self.joints.iter().chain([&self.lift.joint]).map(|j| &j.gearbox))
    }
    fn set_memory(&mut self, memory: &[f64]) {
        Gearbox::set_anchors(self.joints.iter_mut().chain([&mut self.lift.joint]).map(|j| &mut j.gearbox), memory)
    }

    /// The joints' gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`).
    fn after_step(&mut self, s: &mut [f64], _dt: f64) {
        if self.elastic {
            let n = self.nq();
            for k in 0..2 {
                self.joints[k].gearbox.commit(s[2 * n + k], s[k]);
            }
            let x = self.planar_len();
            let u = self.lift.arm(&s[x..]);
            self.lift.joint.gearbox.commit_with(s[x + 3], s[x], u);
        }
    }

    /// As `Machine::adopt_state`, but where the model keeps its states (a changed ratio, not rigid against elastic) the
    /// links, the bands' stretch and the stroke stay as they were, and each elastic gearbox keeps its twist and its
    /// rotor's speed at the link (scaled by the new over the old dr/dmotor): rebuilt at rest, the bands' lag during a
    /// move (0.14 mm at the wafer) was dropped and rang anew, 0.134 mm off a run left alone after a 1 % change of the
    /// ratio.
    fn adopt_state(&self, old: &dyn Machine, old_state: &[f64]) -> Vec<f64> {
        let (m, n) = (self.axes.len(), self.motors.len());
        let (mut pos, mut vel) = (vec![0.0; m], vec![0.0; m]);
        old.tool_state(old_state, &mut pos, &mut vel);
        if old_state.len() != self.state_len() {
            let mut state = Vec::new();
            self.equilibrium(&pos, &mut state, &mut vec![0.0; n]);
            self.set_tool_velocity(&mut state, &vel);
            return state;
        }
        let mut state = old_state.to_vec();
        if self.elastic {
            let (mut rotor, mut speed) = (vec![0.0; n], vec![0.0; n]);
            old.motor_state(old_state, &mut rotor, &mut speed);
            // Motor k against the tool axis it drives (motor 1 theta, axis 1; motor 2 r, axis 0), new and old.
            let at = |machine: &dyn Machine, shift: f64, axis: usize| {
                let mut p = pos.clone();
                p[axis] += shift;
                let mut out = vec![0.0; n];
                machine.inverse(&p, &mut out);
                out
            };
            let (h, nq) = (1e-6, self.nq());
            for (k, axis) in [(0, 1), (1, 0)] {
                let (before, after) = (at(old, 0.0, axis)[k], at(self, 0.0, axis)[k]);
                let scale =
                    (at(self, h, axis)[k] - at(self, -h, axis)[k]) / (at(old, h, axis)[k] - at(old, -h, axis)[k]);
                state[2 * nq + k] = after + scale * (rotor[k] - before);
                state[2 * nq + 2 + k] = scale * speed[k];
            }
            // The stroke's rotor the same way (motor 3, axis 2), after its position and speed.
            let x = self.planar_len();
            let (before, after) = (at(old, 0.0, 2)[2], at(self, 0.0, 2)[2]);
            let scale = (at(self, h, 2)[2] - at(self, -h, 2)[2]) / (at(old, h, 2)[2] - at(old, -h, 2)[2]);
            state[x + 3] = after + scale * (rotor[2] - before);
            state[x + 4] = scale * speed[2];
            // The gear's arm keeps its stretch over the twist it had.
            if self.lift.relaxes() {
                let g = &self.lift.joint.gearbox;
                state[x + 5] += g.arm_rest(state[x + 3], state[x]) - g.arm_rest(old_state[x + 3], old_state[x]);
            }
        }
        state
    }

    /// The gearboxes, in the order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let mut rises = rises.iter();
        for k in 0..2 {
            if self.joints[k].gearbox.is_coupling() {
                continue;
            }
            if let (Some(law), Some(rise)) = (&self.thermal[k], rises.next()) {
                self.joints[k].gearbox.efficiency = law.gearbox_efficiency(*rise);
            }
        }
    }

    /// The lowest modes at a tool pose, with the motors held where they are: the bands' (beta, gamma) and, with elastic
    /// gearboxes, the column's and the upper arm's on their gearboxes' stiffness; the rigid model's joints held fast.
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        self.mode_shapes(tool_pose).into_iter().map(|(mode, _)| mode).collect()
    }
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        let shape = |moves: &[(usize, f64)]| {
            let mut shape = vec![0.0; self.state_len()];
            moves.iter().for_each(|&(at, x)| shape[at] = x);
            shape
        };
        let phi = self.arm.phi(tool_pose[0]);
        let q = [tool_pose[1], phi, 0.0, 0.0];
        let (mass, _) = self.arm.dynamics(&q, &[0.0; 4], self.payload_share);
        // K and the damping matrix C alike: the bands' 2 k r^2 and 2 c r^2, the gearboxes' stiffness and damping.
        let (mut k, mut damper) = ([[0.0; 4]; 4], [[0.0; 4]; 4]);
        if self.bands_elastic {
            let spans: [(&mut Mat, fn(&Band) -> f64); 2] = [(&mut k, |b| b.stiffness), (&mut damper, |b| b.damping)];
            for (p, per_span) in spans {
                let [t1, t2] = self.bands.map(|b| 2.0 * per_span(&b) * b.radius * b.radius);
                p[2][2] = t1 + 0.25 * t2;
                p[2][3] = -0.5 * t2;
                p[3][2] = -0.5 * t2;
                p[3][3] = t2;
            }
        }
        // The coordinates that move: theta and phi only on elastic gearboxes.
        let free: Vec<usize> = (0..4).filter(|&c| if c < 2 { self.elastic } else { self.bands_elastic }).collect();
        // The column on its screw and coupling, the rotor held: it moves along z alone, apart from the arm's modes.
        // Damping ratio c / (2 sqrt(K m)), c the gear's at the ring (`Gearbox::damping_at`).
        let gear = self.lift.joint.gearbox.at(tool_pose[2]);
        let lift = (self.elastic && gear.stiffness.is_finite()).then(|| {
            let mass = self.lift.mass(self.payload_share);
            let w = (gear.stiffness / mass).sqrt();
            let damping = gear.damping_at(w) / (2.0 * (gear.stiffness * mass).sqrt());
            (Mode { hz: w / std::f64::consts::TAU, damping }, shape(&[(self.planar_len(), 1.0)]))
        });
        if free.is_empty() {
            return lift.into_iter().collect();
        }
        for c in 0..2 {
            k[c][c] = self.joints[c].gearbox.stiffness;
            damper[c][c] = self.joints[c].gearbox.damping;
        }
        let (mut m, mut kk, mut cc) = ([[0.0; 4]; 4], [[0.0; 4]; 4], [[0.0; 4]; 4]);
        for (a, &i) in free.iter().enumerate() {
            for (b, &j) in free.iter().enumerate() {
                m[a][b] = mass[i][j];
                kk[a][b] = k[i][j];
                cc[a][b] = damper[i][j];
            }
        }
        let n = free.len();
        // The eigenvalues of K v = lambda M v over the leading n coordinates, lowest first.
        let leading = |a: &Mat| a[..n].iter().flat_map(|row| row[..n].iter().copied()).collect::<Vec<_>>();
        let mut modes: Vec<_> = generalized_eigen(&leading(&m), &leading(&kk), n).map_or(Vec::new(), |mut pairs| {
            pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
            pairs
                .into_iter()
                .filter(|(v, _)| *v > 0.0)
                .map(|(v, x)| {
                    let moves: Vec<(usize, f64)> = free.iter().copied().zip(x).collect();
                    let damping = modal_damping(&m, &kk, &cc, n, v);
                    (Mode { hz: v.sqrt() / std::f64::consts::TAU, damping }, shape(&moves))
                })
                .collect()
        });
        modes.extend(lift);
        modes.sort_by(|a, b| a.0.hz.total_cmp(&b.0.hz));
        modes
    }

    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.modes(tool_pose).first().map(|m| m.hz)
    }

    /// With effects.joint_elasticity: per motor its gearbox's spring between the rotor and the rest of the motor's rigid
    /// inertia at the pose, M_kk over the ratio squared with the other joints held and the bands rigid
    /// (`RotaryJoint::train`); the lift's with the screw's stiffness at its height (`train_at`), whose frequency is the
    /// column's mode on it (`modes`).
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        if !self.elastic {
            return Vec::new();
        }
        let q = [tool_pose[1], self.arm.phi(tool_pose[0]), 0.0, 0.0];
        let (mass, _) = self.arm.dynamics(&q, &[0.0; 4], self.payload_share);
        let whole = |j: &RotaryJoint, m: f64| m / (j.ratio() * j.ratio()) + j.rotor_inertia;
        let lift = &self.lift.joint;
        vec![
            self.joints[0].train(whole(&self.joints[0], mass[0][0])),
            self.joints[1].train(whole(&self.joints[1], mass[1][1])),
            lift.train_at(tool_pose[2], whole(lift, self.lift.mass(self.payload_share))),
        ]
    }

    /// The gearboxes' static twist under what reaches them, the rotor's own acceleration taken off (`Gearbox::
    /// static_twist`), per motor in motor radians; zeros with rigid gearboxes. The lift's takes the screw's far end.
    fn twist(&self, torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.twist_for(None, torque, acc, out)
    }

    /// `twist` with the lift's spring where its nut is, the rotor's angle over the ratio (`Gearbox::at`): what
    /// `identify::fit_joints` takes for a trace of this machine.
    fn twist_at(&self, angle: &[f64], torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.twist_for(Some(angle), torque, acc, out)
    }

    /// How far the reach's motor is from the singular full extension: 1 / sin(phi), the most dr/dphi over this one (1
    /// with the wrist over the column, without bound at full extension); infinite out of reach.
    fn condition(&self, tool_pose: &[f64]) -> Option<f64> {
        let phi = self.arm.phi(tool_pose[0]);
        Some(if phi.is_finite() { 1.0 / phi.sin().abs() } else { f64::INFINITY })
    }

    /// What the gearboxes can sag at rest (`rest_sag`).
    fn setpoint_slack(&self) -> f64 {
        self.rest_slack
    }

    fn unreachable(&self, tool: &[f64], _slack: f64) -> Option<&'static str> {
        if tool.len() != self.axes.len() {
            return Some("error-target-out-of-range");
        }
        let phi = self.arm.phi(tool[0]);
        if !phi.is_finite() {
            return Some("error-handler-out-of-reach");
        }
        let (min, max) = self.joints[1].range;
        let (tmin, tmax) = self.joints[0].range;
        if phi < min || phi > max || tool[1] < tmin || tool[1] > tmax {
            return Some("error-handler-joint-stop");
        }
        match self.condition(tool) {
            Some(c) if c <= self.max_condition => None,
            _ => Some("error-handler-singularity"),
        }
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for (k, (owner, quantity)) in
            [("column", "quantity-column-angle"), ("upper-arm", "quantity-shoulder-angle")].into_iter().enumerate()
        {
            let motor = &self.motors[k];
            out.push(SignalInfo::new(format!("arm.{}.angle", motor.id), owner, quantity, "rad"));
            out.push(SignalInfo::new(
                format!("gearbox.{}.output_torque", motor.id),
                motor.key,
                "quantity-gearbox-torque",
                "N m",
            ));
        }
        out.push(SignalInfo::new("kinematics.condition", "group-kinematics", "quantity-condition-number", ""));
        out.push(SignalInfo::new("effector.direction_error", "effector", "quantity-direction-error", "rad"));
        out.push(SignalInfo::new(
            "effector.direction_error_at_station",
            "effector",
            "quantity-direction-error-at-station",
            "rad",
        ));
        out.push(SignalInfo::new("wafer.acceleration", "wafer", "quantity-wafer-acceleration", "m/s^2"));
        out.push(SignalInfo::new("band.elbow.pretension_share", "elbow-band", "quantity-band-share", ""));
        out.push(SignalInfo::new("band.wrist.pretension_share", "wrist-band", "quantity-band-share", ""));
        let axis = &self.axes[2];
        out.push(SignalInfo::new(format!("joint.{}.force", axis.id), axis.key, "quantity-joint-force", "N"));
        out.extend(self.lift.screw.signal_infos(axis.id, axis.key));
        self.effect_infos(&mut out);
        out
    }

    /// The stroke's ball screw (speed, d n, buckling, static load, life); the wafer's hold ("wafer-slip", against the
    /// hold at rest over `ratings.wafer_slip_safety_factor`); the effector's direction at a station
    /// ("effector-direction", against `ratings.direction_tolerance_rad`); each band's tension swing against
    /// `ratings.band_max_pretension_share` of its pretension ("elbow-band-slack", "wrist-band-slack").
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let mut out = self.lift.screw.rating_checks("z", 2, self.required_life);
        let own = |check: &'static str, signal: &str, limit: f64, keys: &[&str]| RatingCheck {
            check,
            signal: signal.into(),
            motor: None,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(keys),
        };
        let slip = [self.hold.keys(), &["ratings.wafer_slip_safety_factor"]].concat();
        out.push(own("wafer-slip", "wafer.acceleration", self.slip_limit, &slip));
        let direction = ["ratings.direction_tolerance_rad"];
        out.push(own("effector-direction", "effector.direction_error_at_station", self.direction_limit, &direction));
        let band = ["ratings.band_max_pretension_share"];
        out.push(own("elbow-band-slack", "band.elbow.pretension_share", self.band_limit, &band));
        out.push(own("wrist-band-slack", "band.wrist.pretension_share", self.band_limit, &band));
        out
    }

    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (q, qd) = self.coordinates(s);
        let gear = self.gear_output(s, torque);
        for k in 0..2 {
            out.extend([q[k], gear[k]]);
        }
        out.push(self.condition(&[self.arm.reach(q[1])[0]]).unwrap_or(f64::NAN));
        let direction = self.direction_error(&q, &qd);
        out.extend([direction, if self.dwelling { direction } else { 0.0 }]);
        let qdd = self.arm_acceleration(s, torque);
        let state = self.lift_state(s);
        let (a_z, _, force) = self.lift.solve(state, torque[2], self.brake_engaged, self.payload_share);
        let a = self.wafer_acceleration(&q, &qd, &qdd);
        let held = self.payload_share > 0.0 && self.arm.wafer.mass > 0.0;
        out.push(if held { self.hold.equivalent(a[0].hypot(a[1]), a_z, self.g) } else { 0.0 });
        out.extend(self.band_shares(&q, &qd, &qdd, self.bands_elastic));
        out.push(force);
        self.lift.screw.signals(state[1], force, out);
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque).powers);
        out.extend(&self.lift.losses(self.lift_state(s), torque[2], self.brake_engaged, self.payload_share).0[..3]);
    }

    /// The two gearboxes, where there are gearboxes (not on a direct drive); the stroke's coupling warms nothing.
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        let ids = [("gearbox_1", "motor-turn"), ("gearbox_2", "motor-reach")];
        (0..2)
            .filter(|&k| !self.joints[k].gearbox.is_coupling())
            .enumerate()
            .map(|(scene_index, k)| ThermalPart {
                id: ids[k].0,
                kind: "gearbox",
                owner_key: ids[k].1,
                scene_part: "gearbox",
                scene_index,
            })
            .collect()
    }

    /// The machine with the arm's plane at the stroke's height z: on the base a mast with its rails and the Z motor's screw, on
    /// them the carriage with motor 1 and its gearbox under it, which turn the column; on the column's head motor 2 with its
    /// gearbox under the shoulder; the upper arm, the forearm, the effector and the wafer.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, Motor, about, facing};
        let (q, _) = self.coordinates(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let lift = self.lift_state(s);
        let z = lift[0];
        out.parts.clear();
        out.labels.clear();
        let (grey, steel, orange) = ([0.62, 0.64, 0.68], [0.7, 0.7, 0.74], [0.9, 0.45, 0.1]);
        let (up, down, front) = ([0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [0.0, -1.0, 0.0]);
        let upright = facing(up, front);
        let stroke = self.axes[2].max - self.axes[2].min;
        // The carriage this far under the arm, so that at the stroke's top it is still below the mast's.
        let drop = stroke + 0.12;
        let low = self.axes[2].min - drop;
        let mast_top = self.axes[2].min - 0.05;
        let foot = low - 0.3;
        let (screw_y, face) = (0.095, 0.125);
        let round = |id, radius: f64, length: f64, at: [f64; 3], color| {
            Part::new(id, Shape::Cylinder { radius, length }, at, color).facing(upright)
        };
        let block = |id, size: [f64; 3], at: [f64; 3], color| Part::new(id, Shape::Box { size }, at, color);
        out.parts.push(block("base", [0.4, 0.4, 0.05], [0.0, 0.05, foot - 0.025], grey));
        let long = mast_top + 0.03 - foot;
        out.parts.push(block("mast", [0.16, 0.1, long], [0.0, face + 0.05, foot + 0.5 * long], [0.8, 0.8, 0.82]));
        for x in [-0.06, 0.06] {
            let rail = [x, face - 0.005, 0.5 * (low - 0.08 + mast_top)];
            out.parts.push(block("rail", [0.015, 0.012, mast_top - low + 0.08], rail, steel).seen());
            for (end, towards) in [(low - 0.065, up), (mast_top - 0.005, down)] {
                draw::limit_stop(&mut out.parts, [x, face - 0.025, end], towards, [0.0, 0.025, 0.0]);
            }
        }
        // The screw between its bearings, the Z motor under it. The nut climbs as it turns clockwise seen from above.
        let screw = &self.lift.screw;
        let own = self.lift.rotor(lift);
        let (first, last) = (low - 0.1, mast_top - 0.01);
        let thread = Shape::Screw { radius: 0.5 * screw.nominal_diameter, length: last - first, lead: screw.lead };
        let at = [0.0, screw_y, 0.5 * (first + last)];
        out.parts.push(Part::new("screw", thread, at, steel).facing(upright).turned(own.0).seen());
        for end in [first, last] {
            draw::bearing_block(&mut out.parts, &upright, [0.0, screw_y, end], 0.4 * screw.nominal_diameter);
        }
        draw::coupling(&mut out.parts, &upright, [0.0, screw_y, first - 0.03], 0.016, 0.03, own.0);
        // The carriage and the column that turns in it.
        let theta = about(up, q[0]);
        out.parts.push(block("carriage", [0.16, 0.05, 0.1], [0.0, screw_y - 0.002, z - drop], [0.35, 0.37, 0.42]));
        out.parts.push(round("column-bearing", 0.078, 0.071, [0.0, 0.0, z - drop - 0.0055], [0.35, 0.37, 0.42]).seen());
        let head = z - 0.18;
        let shell = Shape::Cylinder { radius: 0.06, length: head - (z - drop - 0.04) };
        let middle = [0.0, 0.0, 0.5 * (head + z - drop - 0.04)];
        out.parts.push(Part::new("column", shell, middle, [0.8, 0.8, 0.82]).facing(upright).turned(-q[0]));
        for k in 0..4 {
            let a = q[0] + (f64::from(k) + 0.5) * std::f64::consts::FRAC_PI_2;
            let post = |z: f64| [0.056 * a.cos(), 0.056 * a.sin(), z];
            let shape = Shape::Segment { to: post(z - 0.03), width: 0.01 };
            out.parts.push(Part::new("column-post", shape, post(head), [0.8, 0.8, 0.82]).seen());
        }
        out.parts.push(round("column-head", 0.066, 0.018, [0.0, 0.0, z - 0.025], [0.8, 0.8, 0.82]).seen());
        // The links as flat housings one over the other, their joints' caps, the bands inside them.
        let points: [V2; 3] = [[0.0; 2], self.arm.point(&q, 0, self.arm.link), self.arm.point(&q, 1, self.arm.link)];
        let link = |id, k: usize, z: f64, width: f64, color| {
            let [a, b] = [points[k], points[k + 1]];
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let shape = Shape::Box { size: [dx.hypot(dy), width, 0.03] };
            let at = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), z];
            Part::new(id, shape, at, color).facing(about(up, dy.atan2(dx)))
        };
        let (dark, darker) = ([0.3, 0.32, 0.36], [0.2, 0.22, 0.26]);
        out.parts.push(link("upper-arm", 0, z, 0.07, darker));
        out.parts.push(link("forearm", 1, z + 0.04, 0.06, dark));
        for (k, level, radius, color) in
            [(0, 0.0, 0.035, darker), (1, 0.0, 0.035, darker), (1, 0.04, 0.03, dark), (2, 0.04, 0.03, dark)]
        {
            let at = [points[k][0], points[k][1], z + level];
            out.parts.push(round("arm-cap", radius, 0.03, at, color).seen());
        }
        for (k, level) in [(1, 0.02), (2, 0.06)] {
            let at = [points[k][0], points[k][1], z + level];
            out.parts.push(round("joint-pin", 0.018, 0.02, at, steel).seen());
        }
        for mut part in self.on_effector(&q, z + 0.07) {
            if part.id == "wafer" {
                part.shape = Shape::Cylinder { radius: 0.15, length: 0.002 };
                part.rot = upright;
            } else {
                part = self.effector(&q, z + 0.07);
            }
            out.parts.push(part);
        }
        let gearbox = |k: usize| (!self.joints[k].gearbox.is_coupling()).then_some([0.036, 0.04]);
        let motor =
            |gearbox, rotor, reversed| Motor { size: [0.07, 0.09, 0.07], gearbox, rotor, reversed, color: orange };
        // Motor 1 under the column and motor 2 under the shoulder point up and turn as their joints do; so does the Z motor,
        // whose nut climbs the other way round.
        let stands = facing(down, front);
        let units = [
            (motor(gearbox(0), rotor[0], false), stands, [0.0, 0.0, z - drop - 0.041], rotor_speed[0]),
            (motor(gearbox(1), rotor[1], false), draw::compose(&theta, &stands), [0.0, 0.0, z - 0.034], rotor_speed[1]),
            (motor(None, own.0, true), stands, [0.0, screw_y, first - 0.05], own.1),
        ];
        let edge = |x: f64| [[x, -0.12, foot + 0.02], [x, -0.17, foot + 0.01]];
        for (k, (motor, rot, at, speed)) in units.iter().enumerate() {
            draw::motor(&mut out.parts, *motor, rot, *at);
            let plug = motor.plug(rot, *at)[0];
            // Motor 2's cable goes down through the hollow column, the others' to the base's front edge.
            let way = match k {
                0 => {
                    let [a, b] = edge(-0.05);
                    vec![plug, [-0.03, -0.09, plug[2]], [-0.05, -0.12, 0.5 * (plug[2] + foot)], a, b]
                }
                1 => {
                    let outside = draw::apply(&theta, [0.0, -0.05, 0.0]);
                    let inside = draw::apply(&theta, [0.0, -0.03, 0.0]);
                    vec![plug, [outside[0], outside[1], head + 0.02], [inside[0], inside[1], head - 0.03]]
                }
                _ => {
                    let [a, b] = edge(0.07);
                    vec![plug, [0.07, 0.03, plug[2]], [0.08, -0.05, foot + 0.05], a, b]
                }
            };
            draw::motor_cable(&mut out.parts, &way);
            out.labels.push(Label {
                pos: [at[0] + 0.1, at[1], at[2] - 0.08],
                owner_key: self.motors[k].key,
                value: speed * 60.0 / std::f64::consts::TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        let (reach, x) = (0.025, -0.16);
        let fixed = [x, screw_y, low + 0.5 * stroke];
        let length = 0.5 * stroke + std::f64::consts::PI * reach + 0.04;
        draw::cable_chain(&mut out.parts, fixed, [x, screw_y, z - drop], down, [1.0, 0.0, 0.0], reach, length);
        let holder = [0.03, 0.03, 0.02];
        out.parts.push(block("bracket", [0.08, 0.02, 0.03], [x + 0.045, face + 0.01, fixed[2]], grey).seen());
        out.parts.push(block("bracket", holder, [x + 2.0 * reach + 0.015, screw_y, z - drop], grey).seen());
    }

    /// What the effector holds the wafer with, and what the screw's nut lifts.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let ((q, qd), lift) = (self.coordinates(s), self.lift_state(s));
        let qdd = self.arm_acceleration(s, torque);
        let (a_z, _, force) = self.lift.solve(lift, torque[2], self.brake_engaged, self.payload_share);
        let m = self.payload_share * self.arm.wafer.mass;
        if m > 0.0 {
            let (a, c) = (self.wafer_acceleration(&q, &qd, &qdd), self.arm.wafer_centre(&q));
            let force = [m * a[0], m * a[1], m * (a_z + self.g)];
            out.push(sim_core::Arrow { pos: [c[0], c[1], lift[0] + 0.075], force, owner_key: "force-grip" });
        }
        let nut = [0.0, 0.095, lift[0] - (self.axes[2].max - self.axes[2].min) - 0.12];
        out.push(sim_core::Arrow { pos: nut, force: [0.0, 0.0, force], owner_key: "force-screw" });
    }

    /// The wafer centre at the effector's height.
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        let c = unit(tool_pose[1]);
        Some([tool_pose[0] * c[0], tool_pose[0] * c[1], tool_pose[2] + 0.075])
    }

    /// From the base up: the lift, the column that turns in it, the two links and the effector with the wafer.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        let scene = Scene::solid(|out| self.scene(s, out));
        let joints = vec![(0, 1), (1, 2), (2, 3), (3, 4), (4, 5)];
        sim_core::OwnParts::drawn(&scene.parts, joints, |part, k| match part.id {
            "base" | "mast" => Some(0),
            "carriage" => Some(1),
            // Motor 1 stands under the column, motor 2 in it, the lift's on the base.
            "motor" | "gearbox" => Some([1, 2, 0][k.min(2)]),
            "column" => Some(2),
            "upper-arm" => Some(3),
            "forearm" => Some(4),
            "effector" | "wafer" => Some(5),
            _ => None,
        })
    }
    /// The wafer and the effector, where `scene` draws them.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        sim_core::scene::scene_boxes(&self.bodies(s), &["wafer", "effector"])
    }
    fn collision_turns(&self, s: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        sim_core::scene::scene_turns(&self.bodies(s), &["wafer", "effector"])
    }
}

#[cfg(test)]
mod tests;
