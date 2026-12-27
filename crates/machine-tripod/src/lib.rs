//! Tripod (3-RPS parallel mechanism): a platform on three electric cylinders of variable length, each a ball screw
//! driven by its own servo motor through a coupling, with a revolute joint at the base and a spherical joint at the
//! platform. Three degrees of freedom: the tool pose is the platform centre's height z (m) and the platform's tilts rx
//! about x and ry about y (rad), as tilting tables, tool heads and motion bases use them.
//!
//! Why 3-RPS: the legs are electric cylinders (one per motor, the motor in line with the screw), each
//! on a trunnion at the base that lets it swing in the vertical plane through the base's centre, and on a ball joint at
//! the platform. The other common form, 3-PRS (three vertical slides carrying struts of fixed length, the Sprint Z3
//! head), has the same constraints and dependent motion; the cylinders of variable length are this crate's form.
//!
//! Geometry (`[tripod]`): base joints B_i = rb (cos t_i, sin t_i, 0) at t_i = 0, 120, 240 degrees, each revolute about
//! the tangent e_i = (-sin t_i, cos t_i, 0); platform joints a_i = rp (cos t_i, sin t_i, 0) in the platform frame. Leg
//! i's length is L_i = `leg.closed_length_m` + q_i with q_i the cylinder's extension, its joint coordinate.
//!
//! ```text
//! orientation  R = Rx(rx) Ry(ry) Rz(g): the pure tilt R0 = Rx(rx) Ry(ry), then a turn g about the platform's normal
//! constraints  e_i . (p + R a_i) = 0 (each platform joint stays in its leg's plane), which for t_i = 0, 120, 240 are
//!              R12 = R21, p_x = rp (R11 - R22) / 2, p_y = -rp R21, so in closed form (the dependent coordinates):
//!              tan g = -sin rx sin ry / (cos rx + cos ry), p_x = rp (cos ry cos g + sin rx sin ry sin g - cos rx cos g) / 2,
//!              p_y = rp cos ry sin g, p_z = z
//! inverse      d_i = p + R a_i - B_i, L_i = |d_i|, q_i = L_i - L_closed                                    (closed form)
//! twist        xi = (v, w): G xi = (q', 0), G's rows (u_i, b_i x u_i) (legs) and (e_i, b_i x e_i) (constraints),
//!              b_i = R a_i, u_i = d_i / L_i; A = the first three columns of G^-1: xi = A q'
//! rates        x' = (z', rx', ry') = S xi: z' = v_z, rx' = w_x + tan ry (sin rx w_y - cos rx w_z),
//!              ry' = cos rx w_y + sin rx w_z (w = rx' e_x + ry' Rx e_y + g' R0 e_z solved); K^-1 = S A
//! forward      chord iterations x += K(home)^-1 (q - q(x)) from the centre of the box, which contract over the working
//!              range (`chord_contraction`, docs/mechanisms.md); after the first, steps with K(x1)^-1 at that iterate
//!              while each halves the legs' miss, else the chord again; until |q - q(x)| < 1e-13 m, refused (NaN)
//!              where that takes more than 100 steps.
//! dynamics     G xi' = (q'' - a0, -c0), a0_i = (|w_i|^2 - (u_i . w_i)^2) / L_i + u_i . (w x (w x b_i)),
//!              w_i = v + w x b_i, c0_i = e_i . (w x (w x b_i)), so xi' = A q'' + beta, beta = G^-1 (-a0, -c0);
//!              M_xi xi' + c + g = J^T f + C^T lambda with M_xi = [[m 1, -[s]x], [[s]x, I_p]], s = R s_b the first
//!              moment about the centre, c = (w x (w x s), w x I_p w), g = (0, 0, m g, g s_y, -g s_x, 0); A^T takes
//!              the constraint forces out (C A = 0) and A^T J^T = 1: M_q = A^T M_xi A, h = A^T (M_xi beta + c + g)
//! ```
//!
//! f_i is the force leg i pushes the platform with: what its screw passes on (`chain::JointMachine`, one
//! `joint::RotaryJoint` with a `transmission::BallScrew` per leg). The payload is a body of its own mass and inertia
//! with its centre at `mass.payload_offset_m` in the platform frame.
//!
//! Each leg is two bodies: the part on the platform joint (the rod and nut, mass `leg.platform_share` of `leg.mass_kg`,
//! its centre `leg.platform_part_centre_m` from the platform joint towards the base) and the part on the base joint
//! (cylinder and motor, the rest, its centre `leg.base_part_centre_m` from the base joint towards the platform), each
//! with its inertia about its own centre across the leg (`leg.*_part_inertia_kgm2`, 0 = a point mass). Both turn with
//! the leg's direction u = d / L (in the leg's plane). With d' = v + w x b (the platform joint's velocity) and
//! L' = u . d':
//!
//! ```text
//! u' = (d' - u L') / L,  L'' = u' . d' + u . d'',  u'' = (d'' - 2 u' L' - u L'') / L        (d'' = w x (w x b) at xi' = 0)
//! base part  X = B + c u,        X' = c u' = A_p xi,    A_p = c A_u,           A_u = (1 - u u^T) [1, -[b]x] / L
//! rod part   X = P - c u,        X' = P' - c u',        A_p = [1, -[b]x] - c A_u,  P = p + b
//! ```
//!
//! and with `a0` the acceleration at xi' = 0 (c u'' for the base part, w x (w x b) - c u'' for the rod part) each part
//! adds m A_p^T A_p + I_t A_u^T A_u to M_xi and m A_p^T (a0 + g e_z) + I_t A_u^T u'' to c + g (d'Alembert; I_t about
//! the centre across the leg, whose turn is u x u'); the constraint forces drop out as for the platform. Each part's
//! spin about the leg's axis is free between the two joints and nothing excites it.

use sim_components::chain::{
    JOINT_KEYS, JointMachine, JointSpec, Last, Lu, MOTOR_IDS, MOTOR_KEYS, Mechanism, condition_number, invert,
};
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction, ThermalFeedback};
use sim_components::platform::{Anchors, LegAt, LegPart, M6, settle, times};
use sim_components::rigid::{M3, V3, add, cross, dot, matmul, mul, transpose};
use sim_components::transmission::BallScrew;
use sim_core::draw::{self, Motor};
use sim_core::{
    AxisInfo, Config, ConfigError, Label, Machine, MachineEntry, MotorInfo, Part, RatingCheck, Scene, Shape, SignalInfo,
};
use std::f64::consts::TAU;

pub static ENTRY: MachineEntry = MachineEntry {
    id: "tripod",
    key: "machine-tripod",
    default_config: include_str!("../default.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: "",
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

const AXIS_IDS: [&str; 3] = ["z", "rx", "ry"];
const AXIS_KEYS: [&str; 3] = ["axis-z", "axis-rx", "axis-ry"];

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = ENTRY.config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    cfg.set_text("leg.stop_damping_n_s_m = 0.0").unwrap();
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload, all without gravity: held by constant leg forces
/// the platform under its weight is unstable (pushing legs of constant force, d^2/dz^2 of m g z - sum f_i L_i =
/// -sum f_i (1 - u_iz^2) / L_i < 0), a real property that the position loops hold. Gravity's part is checked on the
/// default config (static hold, loss budget) and by the hand-calculated leg forces.
fn suite_configs() -> Vec<Config> {
    [(false, true), (false, false), (true, true), (true, false)]
        .into_iter()
        .map(|(elastic, payload)| {
            let mut cfg = lossless_config();
            cfg.set_text(&format!("effects.joint_elasticity = {elastic}")).unwrap();
            cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
            cfg.set_text("effects.gravity = false").unwrap();
            cfg
        })
        .collect()
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

fn scale(a: V3, k: f64) -> V3 {
    a.map(|v| v * k)
}

/// Rotation about x, y and z.
fn rot_x(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}
fn rot_y(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}
fn rot_z(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

/// Where the platform is at a tool pose (z, rx, ry): its centre p, its rotation R and the dependent turn g about its
/// normal (the parasitic x, y are p's).
#[derive(Debug, Clone, Copy)]
pub struct Place {
    pub p: V3,
    pub r: M3,
    pub turn: f64,
}

/// The legs at a platform place: unit vectors u_i from base to platform joint, lengths L_i, and the platform joints'
/// offsets b_i = R a_i from the platform centre (base frame).
#[derive(Debug, Clone, Copy)]
pub struct Legs {
    pub u: [V3; 3],
    pub length: [f64; 3],
    pub b: [V3; 3],
}

/// A, the first three columns of G^-1: the twist per leg rate, column by column.
fn leg_columns(g: &Lu<6>) -> Option<[[f64; 6]; 3]> {
    let unit = |c: usize| g.solve(std::array::from_fn(|r| if r == c { 1.0 } else { 0.0 }));
    Some([unit(0)?, unit(1)?, unit(2)?])
}

impl Legs {
    fn leg(&self, i: usize) -> LegAt {
        LegAt { u: self.u[i], length: self.length[i], b: self.b[i] }
    }
}

/// The tripod's geometry and kinematics, apart from masses and drives.
#[derive(Debug, Clone)]
pub struct Geometry {
    /// Base joints (base frame), platform joints (platform frame), the base joints' revolute axes (tangents) and the
    /// legs' radial directions.
    pub base: [V3; 3],
    pub anchors: [V3; 3],
    pub tangents: [V3; 3],
    pub radial: [V3; 3],
    pub platform_radius: f64,
    pub closed: f64,
    pub stroke: f64,
    /// The largest swing of a leg in its plane about its base joint, from the base's normal, and the largest cone
    /// angle of a spherical joint (the leg against the platform's normal), rad.
    pub max_revolute: f64,
    pub max_cone: f64,
    pub max_condition: f64,
    /// The pose the forward kinematics starts from (the centre of the tool's box) and K^-1 there, row by row.
    pub home: [f64; 3],
    pub chord: Vec<f64>,
}

impl Geometry {
    pub fn new(base_radius: f64, platform_radius: f64) -> Self {
        let azimuth = [0.0f64, 120.0, 240.0].map(|deg| deg.to_radians().sin_cos());
        let radial = azimuth.map(|(s, c)| [c, s, 0.0]);
        Self {
            base: radial.map(|r| scale(r, base_radius)),
            anchors: radial.map(|r| scale(r, platform_radius)),
            tangents: azimuth.map(|(s, c)| [-s, c, 0.0]),
            radial,
            platform_radius,
            closed: 0.0,
            stroke: 1.0,
            max_revolute: std::f64::consts::FRAC_PI_2,
            max_cone: std::f64::consts::FRAC_PI_2,
            max_condition: f64::INFINITY,
            home: [0.0; 3],
            chord: Vec::new(),
        }
    }

    /// Sets the start of the forward kinematics and its chord matrix K(home)^-1; `false` where home is singular.
    pub fn set_home(&mut self, home: [f64; 3]) -> bool {
        self.home = home;
        let legs = self.legs(&home);
        match self.rates(&home, &legs) {
            Some(k) => {
                self.chord = k;
                true
            }
            None => false,
        }
    }

    /// The platform's place at a tool pose, in closed form.
    pub fn place(&self, tool: &[f64]) -> Place {
        let (z, a, b) = (tool[0], tool[1], tool[2]);
        let (sa, ca) = a.sin_cos();
        let (sb, cb) = b.sin_cos();
        let turn = (-sa * sb).atan2(ca + cb);
        let (sg, cg) = turn.sin_cos();
        let rp = self.platform_radius;
        let p = [rp * (cb * cg + sa * sb * sg - ca * cg) / 2.0, rp * cb * sg, z];
        Place { p, r: matmul(&matmul(&rot_x(a), &rot_y(b)), &rot_z(turn)), turn }
    }

    pub fn legs_at(&self, place: &Place) -> Legs {
        self.legs_on(place.p, &place.r)
    }

    /// The legs with the platform at `p` turned by `r`.
    fn legs_on(&self, p: V3, r: &M3) -> Legs {
        let mut legs = Legs { u: [[0.0; 3]; 3], length: [0.0; 3], b: [[0.0; 3]; 3] };
        for i in 0..3 {
            let b = mul(r, self.anchors[i]);
            let d = sub(add(p, b), self.base[i]);
            let l = norm(d);
            legs.u[i] = scale(d, 1.0 / l);
            legs.length[i] = l;
            legs.b[i] = b;
        }
        legs
    }

    pub fn legs(&self, tool: &[f64]) -> Legs {
        self.legs_at(&self.place(tool))
    }

    /// G by rows: the legs' extension rates and the constraints' rates over the platform's twist (v, w).
    pub fn constraint_matrix(&self, legs: &Legs) -> M6 {
        std::array::from_fn(|k| {
            let (i, e) = if k < 3 { (k, legs.u[k]) } else { (k - 3, self.tangents[k - 3]) };
            let m = cross(legs.b[i], e);
            [e[0], e[1], e[2], m[0], m[1], m[2]]
        })
    }

    /// The platform's place and legs for leg extensions, by Newton's method on the twist from `place`, G^-1 near by `chord`
    /// (`platform::settle`): each leg's length, and each platform joint in its leg's plane; `None` where it does not
    /// converge.
    fn solve_from(&self, q: &[f64], place: (V3, M3), chord: &M6) -> Option<(V3, M3, Legs)> {
        let miss = |p, legs: &Legs| {
            std::array::from_fn(|k| match k.checked_sub(3) {
                None => q[k] + self.closed - legs.length[k],
                Some(i) => -dot(self.tangents[i], sub(add(p, legs.b[i]), self.base[i])),
            })
        };
        settle(place, Some(chord), |p, r| self.legs_on(p, r), miss, |legs| self.constraint_matrix(legs))
    }

    /// The tool's rates (z', rx', ry') per twist: S (3 x 6, row by row), at the tool pose's tilts.
    fn selection(tool: &[f64]) -> [f64; 18] {
        let (sa, ca) = tool[1].sin_cos();
        let tb = tool[2].tan();
        let mut s = [0.0; 18];
        s[2] = 1.0;
        s[6 + 3] = 1.0;
        s[6 + 4] = tb * sa;
        s[6 + 5] = -tb * ca;
        s[12 + 4] = ca;
        s[12 + 5] = sa;
        s
    }

    /// K^-1 = S A (3 x 3, row by row): the tool's rates per leg rates, at a tool pose and its legs; `None` where G is
    /// singular.
    pub fn rates(&self, tool: &[f64], legs: &Legs) -> Option<Vec<f64>> {
        let a = leg_columns(&Lu::new(&self.constraint_matrix(legs))?)?;
        let s = Self::selection(tool);
        Some((0..9).map(|rc| (0..6).map(|k| s[rc / 3 * 6 + k] * a[rc % 3][k]).sum()).collect())
    }

    /// The Jacobian K (3 x 3, row by row) of the legs' extension rates over the tool's rates (z', rx', ry').
    pub fn jacobian(&self, tool: &[f64]) -> Option<Vec<f64>> {
        invert(&self.rates(tool, &self.legs(tool))?, 3)
    }

    /// Leg extensions for a tool pose (closed form); `false` where a leg would be of no length.
    pub fn inverse(&self, tool: &[f64], q: &mut [f64]) -> bool {
        let legs = self.legs(tool);
        for i in 0..3 {
            q[i] = legs.length[i] - self.closed;
        }
        q[..3].iter().all(|v| v.is_finite()) && legs.length.iter().all(|l| *l > 0.0)
    }

    /// The legs' miss q + L_closed - L(x) at a tool pose and its largest magnitude.
    fn miss(&self, q: &[f64], x: &[f64; 3]) -> (Vec<f64>, f64) {
        let legs = self.legs(x);
        let miss: Vec<f64> = (0..3).map(|i| q[i] + self.closed - legs.length[i]).collect();
        let worst = miss.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        (miss, worst)
    }

    /// The tool pose for leg extensions; NaN where it does not converge. Chord steps x += K(home)^-1 (q - q(x)) from
    /// `home`, which contract over the working range (`chord_contraction`); after the first of them the steps take
    /// K(x1)^-1 at that first iterate instead, which near the solution contract far faster, as long as each at least
    /// halves the legs' miss; at the first that does not, the chord steps take over for good. Until the legs miss by
    /// less than 1e-13 m, within 100 steps.
    pub fn forward(&self, q: &[f64], tool: &mut [f64]) {
        let mut x = self.home;
        let (mut miss, mut worst) = self.miss(q, &x);
        let (mut fast, mut fell_back, mut converged) = (None::<Vec<f64>>, false, false);
        for _ in 0..100 {
            if !worst.is_finite() || x[1].abs() > 1.5 || x[2].abs() > 1.5 {
                break;
            }
            if worst < 1e-13 {
                converged = true;
                break;
            }
            let k = fast.as_deref().unwrap_or(&self.chord);
            let step: [f64; 3] = std::array::from_fn(|r| (0..3).map(|c| k[r * 3 + c] * miss[c]).sum());
            let next = [x[0] + step[0], x[1] + step[1], x[2] + step[2]];
            let (next_miss, next_worst) = self.miss(q, &next);
            if fast.is_some() && !(next_worst < 0.5 * worst) {
                (fast, fell_back) = (None, true);
                continue;
            }
            (x, miss, worst) = (next, next_miss, next_worst);
            if fast.is_none() && !fell_back {
                fast = self.rates(&x, &self.legs(&x));
                fell_back = fast.is_none();
            }
        }
        if converged {
            tool[..3].copy_from_slice(&x);
        } else {
            tool.iter_mut().for_each(|v| *v = f64::NAN);
        }
    }

    /// Per leg its swing about the base joint from the base's normal (signed, outwards positive) and the spherical
    /// joint's cone angle against the platform's normal, rad.
    pub fn joint_angles(&self, tool: &[f64]) -> ([f64; 3], [f64; 3]) {
        let place = self.place(tool);
        let legs = self.legs_at(&place);
        let normal = [place.r[0][2], place.r[1][2], place.r[2][2]];
        (
            std::array::from_fn(|i| dot(legs.u[i], self.radial[i]).atan2(legs.u[i][2])),
            std::array::from_fn(|i| dot(legs.u[i], normal).clamp(-1.0, 1.0).acos()),
        )
    }

    /// The condition number of K with the tilts weighed by the platform radius (the platform joints' speed for a
    /// tilt): that of diag(1, rp, rp) K^-1, as a matrix and its inverse share it.
    pub fn condition(&self, tool: &[f64]) -> f64 {
        let Some(mut k) = self.rates(tool, &self.legs(tool)) else { return f64::INFINITY };
        for v in &mut k[3..] {
            *v *= self.platform_radius;
        }
        condition_number(&k, 3, 3)
    }

    /// The parasitic motion at a tool pose: the centre's x and y, the turn about the normal, and the pose's error
    /// against the pure tilt about (0, 0, z): the farthest any point of the joint circle (radius rp) lies from where the
    /// pure tilt puts it, sqrt(|d|^2 + c^2 + 2 c |(R0^T d)_xy|), d = (p_x, p_y, 0), c = 2 rp |sin(g / 2)|.
    pub fn parasitic(&self, tool: &[f64]) -> [f64; 4] {
        let place = self.place(tool);
        let d = [place.p[0], place.p[1], 0.0];
        let pure = matmul(&rot_x(tool[1]), &rot_y(tool[2]));
        let local = mul(&transpose(&pure), d);
        let c = 2.0 * self.platform_radius * (0.5 * place.turn).sin().abs();
        let error = (dot(d, d) + c * c + 2.0 * c * local[0].hypot(local[1])).sqrt();
        [place.p[0], place.p[1], place.turn, error]
    }

    /// The chord iteration's contraction at a tool pose: the max-row-sum norm of W (1 - K(home)^-1 K(x)) W^-1, W =
    /// diag(1, rp, rp), the factor by which one chord step shrinks the error (weighed so) near x.
    pub fn chord_contraction(&self, tool: &[f64]) -> f64 {
        let Some(k) = self.jacobian(tool) else { return f64::INFINITY };
        let w = [1.0, self.platform_radius, self.platform_radius];
        (0..3)
            .map(|r| {
                (0..3)
                    .map(|c| {
                        let prod: f64 = (0..3).map(|m| self.chord[r * 3 + m] * k[m * 3 + c]).sum();
                        (w[r] * (if r == c { 1.0 } else { 0.0 } - prod) / w[c]).abs()
                    })
                    .sum::<f64>()
            })
            .fold(0.0, f64::max)
    }
}

/// The moving body: mass, first moment about the platform centre (platform frame) and inertia about the centre
/// (platform frame).
#[derive(Debug, Clone, Copy)]
struct Body {
    mass: f64,
    moment: V3,
    inertia: M3,
}

impl Body {
    /// A body of mass m with its centre at c and its inertia `own` about its centre, about the origin.
    fn at(m: f64, c: V3, own: M3) -> Self {
        let inertia = std::array::from_fn(|i| {
            std::array::from_fn(|j| own[i][j] + m * (if i == j { dot(c, c) } else { 0.0 } - c[i] * c[j]))
        });
        Self { mass: m, moment: scale(c, m), inertia }
    }
    /// Its mass, first moment and inertia times `k`: a share of the body, all three linear in its mass.
    fn scaled(self, k: f64) -> Self {
        Self { mass: k * self.mass, moment: scale(self.moment, k), inertia: self.inertia.map(|row| row.map(|v| k * v)) }
    }
    fn plus(self, o: Self) -> Self {
        Self {
            mass: self.mass + o.mass,
            moment: add(self.moment, o.moment),
            inertia: std::array::from_fn(|i| std::array::from_fn(|j| self.inertia[i][j] + o.inertia[i][j])),
        }
    }
}

fn diagonal(cfg: &Config, key: &str) -> Result<M3, ConfigError> {
    let d = cfg.f64s(key)?;
    if d.len() != 3 || d.iter().any(|v| !(*v >= 0.0)) {
        return Err(ConfigError::Invalid(key.into()));
    }
    Ok(std::array::from_fn(|i| std::array::from_fn(|j| if i == j { d[i] } else { 0.0 })))
}

/// The grid of leg extensions Newton starts from, m (`Anchors`).
const ANCHOR_STEP: f64 = 1e-3;

#[derive(Clone)]
pub struct Tripod {
    pub geo: Geometry,
    screw: BallScrew,
    /// The platform, and with the payload too.
    empty: Body,
    /// The payload alone, about the same origin.
    payload: Body,
    /// The two bodies of each leg: the part on the base joint, the part on the platform joint.
    parts: [LegPart; 2],
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    /// The grid point's pose Newton starts from, and the last place found (`platform_at`).
    grid: Anchors,
    last: Last<3, (V3, M3, Legs)>,
    g: f64,
    required_life: Option<f64>,
    max_force: f64,
    parasitic_tolerance: Option<f64>,
}

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let (machine, _) = Tripod::from_config(cfg)?;
    sim_components::base::mount(cfg, machine)
}

impl Tripod {
    /// The machine, and its mechanism alone for the tests.
    pub fn from_config(cfg: &Config) -> Result<(Box<dyn Machine>, Tripod), ConfigError> {
        let mut geo = Geometry::new(cfg.positive("tripod.base_radius_m")?, cfg.positive("tripod.platform_radius_m")?);
        geo.closed = cfg.positive("leg.closed_length_m")?;
        geo.stroke = cfg.positive("leg.stroke_m")?;
        geo.max_revolute = cfg.positive("workspace.max_revolute_angle_deg")?.to_radians();
        geo.max_cone = cfg.positive("workspace.max_cone_angle_deg")?.to_radians();
        geo.max_condition = cfg.positive("workspace.max_condition_number")?;
        let (min, max) = (cfg.f64s("workspace.tool_min")?, cfg.f64s("workspace.tool_max")?);
        if min.len() != 3 || max.len() != 3 {
            return Err(ConfigError::Invalid("workspace.tool_min".into()));
        }
        if (0..3).any(|k| !(min[k] < max[k])) || (1..3).any(|k| !(min[k] > -1.0 && max[k] < 1.0)) {
            return Err(ConfigError::Invalid("workspace.tool_max".into()));
        }
        if !geo.set_home(std::array::from_fn(|k| 0.5 * (min[k] + max[k]))) {
            return Err(ConfigError::Invalid("workspace.tool_min".into()));
        }
        let share = cfg.non_negative("leg.platform_share")?;
        if share > 1.0 {
            return Err(ConfigError::Invalid("leg.platform_share".into()));
        }
        let leg_mass = cfg.non_negative("leg.mass_kg")?;
        let part = |key: &str, on_platform: bool, mass: f64| -> Result<LegPart, ConfigError> {
            let get = |what: &str| cfg.non_negative(&format!("leg.{key}_{what}"));
            Ok(LegPart { mass, centre: get("centre_m")?, inertia: get("inertia_kgm2")?, on_platform })
        };
        let parts =
            [part("base_part", false, (1.0 - share) * leg_mass)?, part("platform_part", true, share * leg_mass)?];
        let platform_inertia = diagonal(cfg, "mass.platform_inertia_kgm2")?;
        let empty = Body::at(cfg.positive("mass.platform_kg")?, [0.0; 3], platform_inertia);
        let offset = cfg.f64s("mass.payload_offset_m")?;
        if offset.len() != 3 || offset.iter().any(|v| !v.is_finite()) {
            return Err(ConfigError::Invalid("mass.payload_offset_m".into()));
        }
        let payload = if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 };
        let own = if payload > 0.0 { diagonal(cfg, "mass.payload_inertia_kgm2")? } else { [[0.0; 3]; 3] };
        let payload = Body::at(payload, [offset[0], offset[1], offset[2]], own);
        let screw = BallScrew::from_config(cfg)?;
        if screw.length < geo.stroke {
            return Err(ConfigError::Invalid("screw.length_m".into()));
        }
        let on = cfg.bool("effects.joint_friction")?;
        let friction = ShaftFriction {
            coulomb: if on { cfg.non_negative("leg.friction_coulomb_n")? } else { 0.0 },
            viscous: if on { cfg.non_negative("leg.friction_viscous_n_s_m")? } else { 0.0 },
            smoothing: cfg.positive("leg.friction_smoothing_m_s")?,
            ..ShaftFriction::NONE
        };
        let stops = if cfg.bool("effects.hard_stops")? {
            HardStop {
                stiffness: cfg.positive("leg.stop_stiffness_n_m")?,
                damping: cfg.non_negative("leg.stop_damping_n_s_m")?,
                ..HardStop::NONE
            }
        } else {
            HardStop::NONE
        };
        let mut joint = RotaryJoint::with(cfg, friction, stops, (0.0, geo.stroke))?;
        // The mesh friction's bristle capped by the lighter of the rotor and what the nut moves at least: the platform
        // pushed at its joint, 1 / (1 / m + r^2 / I_min) whatever the other legs hold (`Converter::apply_to`).
        let r2 = geo.anchors.iter().map(|a| dot(*a, *a)).fold(0.0, f64::max);
        let i_min = (0..3).map(|k| platform_inertia[k][k]).fold(f64::INFINITY, f64::min);
        let leg_output = 1.0 / (1.0 / cfg.positive("mass.platform_kg")? + r2 / i_min);
        screw.converter(screw.softest_position()).apply_to(cfg, &mut joint, leg_output)?;
        // The clearance of the leg's two ball joints is a play along the leg itself.
        joint.gearbox.loose.pin_lever = Some(1.0);
        // The nut's preload drags like friction in the rod's guide, as a force at the nut.
        if on {
            joint.friction.coulomb += screw.preload_torque() * screw.ratio();
        }
        let lever = 1.0 / screw.ratio();
        let mech = Tripod {
            geo,
            screw,
            empty,
            payload,
            parts,
            payload_share: 1.0,
            grid: Anchors::default(),
            last: Last::default(),
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            required_life: cfg.f64("ratings.required_life_h").ok(),
            max_force: cfg.positive("leg.max_force_n")?,
            parasitic_tolerance: cfg.f64("ratings.parasitic_tolerance_m").ok(),
        };
        let axes = (0..3)
            .map(|k| {
                let unit = if k < 1 { "m" } else { "rad" };
                let get =
                    |what: &str, rate: &str| cfg.positive(&format!("axis.{}.max_{what}_{unit}_{rate}", AXIS_IDS[k]));
                Ok(AxisInfo {
                    id: AXIS_IDS[k],
                    key: AXIS_KEYS[k],
                    unit,
                    min: min[k],
                    max: max[k],
                    max_vel: get("velocity", "s")?,
                    max_acc: get("acceleration", "s2")?,
                    max_jerk: get("jerk", "s3")?,
                })
            })
            .collect::<Result<Vec<_>, ConfigError>>()?;
        let specs = (0..3)
            .map(|k| JointSpec {
                drive: joint.clone(),
                id: MOTOR_IDS[k],
                key: JOINT_KEYS[k],
                gear_lever: Some(lever),
                unit: "m",
            })
            .collect();
        let motors = (0..3).map(|k| MotorInfo { id: MOTOR_IDS[k], key: MOTOR_KEYS[k] }).collect();
        let machine = JointMachine::new(
            mech.clone(),
            specs,
            cfg.bool("effects.joint_elasticity")?,
            ThermalFeedback::from_config(cfg)?,
            axes,
            motors,
        );
        Ok((Box::new(machine), mech))
    }

    fn body(&self) -> Body {
        self.empty.plus(self.payload.scaled(self.payload_share))
    }

    /// The platform's centre and rotation and its legs for leg extensions: Newton from the pose at the nearest point of the
    /// `ANCHOR_STEP` grid (`Anchors`), the grid point's own by the chord steps of `Geometry::forward`; from that at the
    /// extensions themselves where it does not converge. `None` where the forward kinematics fails.
    fn platform_at(&self, q: &[f64]) -> Option<(V3, M3, Legs)> {
        let from_home = |q: &[f64]| {
            let mut tool = [0.0; 3];
            self.geo.forward(q, &mut tool);
            tool.iter().all(|v| v.is_finite()).then(|| self.geo.place(&tool))
        };
        self.last.at(q, || {
            self.grid
                .start(q, ANCHOR_STEP, |grid| {
                    let place = from_home(&grid[..3])?;
                    let g = self.geo.constraint_matrix(&self.geo.legs_at(&place));
                    let inverse = Lu::new(&g)?.inverse()?;
                    Some(((place.p, place.r), inverse, inverse))
                })
                .and_then(|(start, chord)| self.geo.solve_from(q, start, &chord))
                .or_else(|| from_home(q).map(|place| (place.p, place.r, self.geo.legs_at(&place))))
        })
    }

    /// The tool pose (z, rx, ry) for leg extensions, its place and legs: R = Rx(rx) Ry(ry)
    /// Rz(g) has the normal (sin ry, -sin rx cos ry, cos rx cos ry).
    fn pose(&self, q: &[f64]) -> Option<([f64; 3], Place, Legs)> {
        let (p, r, legs) = self.platform_at(q)?;
        let tool = [p[2], (-r[1][2]).atan2(r[2][2]), r[0][2].atan2(r[1][2].hypot(r[2][2]))];
        Some((tool, self.geo.place(&tool), legs))
    }

    /// The body in the base frame at rotation R: mass, first moment s = R s_b, inertia about the centre R I_b R^T.
    fn turned(&self, r: &M3) -> (f64, V3, M3) {
        let b = self.body();
        (b.mass, mul(r, b.moment), matmul(&matmul(r, &b.inertia), &transpose(r)))
    }

    /// Where leg i's part `part` has its centre with the platform at `p`.
    fn part_position(&self, i: usize, legs: &Legs, p: V3, part: &LegPart) -> V3 {
        let u = scale(legs.u[i], part.centre);
        if part.on_platform { sub(add(p, legs.b[i]), u) } else { add(self.geo.base[i], u) }
    }

    /// The twist's mass matrix: [[m 1, -[s]x], [[s]x, I_p]].
    fn twist_mass(m: f64, s: V3, ip: &M3) -> M6 {
        let sx = [[0.0, -s[2], s[1]], [s[2], 0.0, -s[0]], [-s[1], s[0], 0.0]];
        let mut out = [[0.0; 6]; 6];
        for r in 0..3 {
            out[r][r] = m;
            for c in 0..3 {
                out[r][3 + c] = -sx[r][c];
                out[3 + r][c] = sx[r][c];
                out[3 + r][3 + c] = ip[r][c];
            }
        }
        out
    }

    /// The weight as the wrench the legs must hold: g = (0, 0, m g, g s_y, -g s_x, 0).
    fn weight(&self, m: f64, s: V3) -> [f64; 6] {
        [0.0, 0.0, m * self.g, self.g * s[1], -self.g * s[0], 0.0]
    }

    /// How the platform is held as it moves (the module's head): the legs, G, A and M_xi with M_xi beta + c + g, the wrench
    /// it takes at q'' = 0.
    fn held(&self, q: &[f64], qd: &[f64]) -> Option<(Legs, Lu<6>, [[f64; 6]; 3], M6, [f64; 6])> {
        let (_, r, legs) = self.platform_at(q)?;
        let lu = Lu::new(&self.geo.constraint_matrix(&legs))?;
        // A = the first three columns of G^-1.
        let a = leg_columns(&lu)?;
        let xi: [f64; 6] = std::array::from_fn(|r| (0..3).map(|c| a[c][r] * qd[c]).sum());
        let (v, w) = ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]);
        let mut rest = [0.0; 6];
        for i in 0..3 {
            let spin = cross(w, cross(w, legs.b[i]));
            let wi = add(v, cross(w, legs.b[i]));
            let along = dot(legs.u[i], wi);
            rest[i] = -((dot(wi, wi) - along * along) / legs.length[i] + dot(legs.u[i], spin));
            rest[3 + i] = -dot(self.geo.tangents[i], spin);
        }
        let beta = lu.solve(rest)?;
        let (m, s, ip) = self.turned(&r);
        let mut mx = Self::twist_mass(m, s, &ip);
        let (lin, gyro, weight) = (cross(w, cross(w, s)), cross(w, mul(&ip, w)), self.weight(m, s));
        let mut held: [f64; 6] = std::array::from_fn(|k| if k < 3 { lin[k] } else { gyro[k - 3] } + weight[k]);
        for i in 0..3 {
            legs.leg(i).add_parts(&self.parts, (v, w), self.g, &mut mx, &mut held);
        }
        let moved = times(&mx, &beta);
        Some((legs, lu, a, mx, std::array::from_fn(|k| moved[k] + held[k])))
    }

    /// The forces the legs push the platform with to hold it at rest at a tool pose: A^T g, N.
    pub fn static_leg_forces(&self, tool: &[f64]) -> Option<[f64; 3]> {
        let place = self.geo.place(tool);
        let legs = self.geo.legs_at(&place);
        let a = leg_columns(&Lu::new(&self.geo.constraint_matrix(&legs))?)?;
        let (m, s, _) = self.turned(&place.r);
        let mut g = self.weight(m, s);
        // The leg parts' weight: m g times the z row of their A_p.
        for i in 0..3 {
            legs.leg(i).add_parts(&self.parts, ([0.0; 3], [0.0; 3]), self.g, &mut [[0.0; 6]; 6], &mut g);
        }
        Some(std::array::from_fn(|i| (0..6).map(|k| a[i][k] * g[k]).sum()))
    }
}

impl Mechanism for Tripod {
    fn as_it_is(&self) -> Option<Self> {
        Some(self.clone())
    }
    fn own_legs(&self) -> bool {
        true
    }
    /// The joints' radii place them towards the machine's axis: they can be off square to that. A base joint's hinge that
    /// leans moves the platform sideways alone, square to its leg.
    fn leg_lines(&self, tool: &[f64]) -> Vec<sim_core::Leg> {
        let place = self.geo.place(tool);
        let legs = self.geo.legs_at(&place);
        let leg = |i: usize| sim_core::Leg {
            motor: i,
            top: self.geo.base[i],
            foot: add(place.p, legs.b[i]),
            top_off: vec![[0.0, 0.0, 1.0], self.geo.tangents[i]],
            foot_off: vec![mul(&place.r, [0.0, 0.0, 1.0]), mul(&place.r, self.geo.tangents[i])],
            pivot: self.geo.base[i],
            leans: Vec::new(),
        };
        (0..3).map(leg).collect()
    }
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let fail = |mass: &mut [f64], bias: &mut [f64]| {
            mass.fill(f64::NAN);
            bias.fill(f64::NAN);
        };
        let Some((_, _, a, mx, held)) = self.held(q, qd) else { return fail(mass, bias) };
        let ma = a.map(|column| times(&mx, &column));
        for i in 0..3 {
            bias[i] = (0..6).map(|k| a[i][k] * held[k]).sum();
            for j in 0..3 {
                mass[i * 3 + j] = (0..6).map(|k| a[i][k] * ma[j][k]).sum();
            }
        }
    }

    /// The platform (and the payload with it) at its centre p with its twist (v, w): L = m v + w x s, about the origin
    /// s x v + I_p w + p x L, its first moment m p + s; each leg's two parts as points with their velocity A_p xi and
    /// their turn I_t u x u'. Each leg's rotor spins about the leg's u_i
    /// (against it as the leg grows, `RotaryJoint::spin`).
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<sim_core::FrameMomentum> {
        let (p, r, legs) = self.platform_at(q)?;
        let xi = Lu::new(&self.geo.constraint_matrix(&legs))?.solve([qd[0], qd[1], qd[2], 0.0, 0.0, 0.0])?;
        let (v, w) = ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]);
        let (m, s, ip) = self.turned(&r);
        let linear = add(scale(v, m), cross(w, s));
        let angular = add(add(cross(s, v), mul(&ip, w)), cross(p, linear));
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        f.linear = linear;
        f.angular = angular;
        f.mass = m;
        f.first_moment = add(scale(p, m), s);
        // About the origin from the platform's centre: I_p + 2 p.s 1 - p s^T - s p^T + m (p^2 1 - p p^T).
        f.inertia = sim_components::base::point_inertia(m, p);
        for i in 0..3 {
            f.inertia[i][i] += 2.0 * dot(p, s);
            (0..3).for_each(|j| f.inertia[i][j] += ip[i][j] - p[i] * s[j] - s[i] * p[j]);
        }
        for i in 0..3 {
            for part in &self.parts {
                let moves = legs.leg(i).motion(part, (v, w));
                let at = self.part_position(i, &legs, p, part);
                sim_components::base::add_point(&mut f, part.mass, at, moves.velocity);
                if !part.on_platform {
                    // The base-joint part's mass at its joint does not move (`FrameMomentum`): only its offset counts.
                    f.mass -= part.mass;
                    (0..3).for_each(|k| f.first_moment[k] -= part.mass * self.geo.base[i][k]);
                }
                // The part's turn about its own centre across the leg: u x u'.
                let spin = cross(legs.u[i], moves.turn);
                (0..3).for_each(|k| f.angular[k] += part.inertia * spin[k]);
            }
        }
        for (u, spin) in legs.u.iter().zip(rotor_spin) {
            sim_components::base::add_spin(&mut f, *u, 1.0, *spin);
        }
        Some(f)
    }
    fn potential(&self, q: &[f64]) -> f64 {
        self.platform_at(q).map_or(f64::NAN, |(p, r, legs)| {
            let (m, s, _) = self.turned(&r);
            let parts: f64 = (0..3)
                .flat_map(|i| self.parts.iter().map(move |part| (i, part)))
                .map(|(i, part)| part.mass * self.part_position(i, &legs, p, part)[2])
                .sum();
            self.g * (m * p[2] + s[2] + parts)
        })
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }

    fn forward(&self, q: &[f64], tool: &mut [f64]) {
        match self.pose(q) {
            Some((pose, ..)) => tool[..3].copy_from_slice(&pose),
            None => tool.fill(f64::NAN),
        }
    }
    /// The tool's rates per leg rate, K^-1 = S A (`Geometry::rates`).
    fn forward_with_jacobian(&self, q: &[f64], tool: &mut [f64], jac: &mut [f64]) -> bool {
        match self.pose(q).and_then(|(pose, _, legs)| Some((pose, self.geo.rates(&pose, &legs)?))) {
            Some((pose, rates)) => {
                tool[..3].copy_from_slice(&pose);
                jac.copy_from_slice(&rates);
            }
            None => {
                tool.fill(f64::NAN);
                jac.fill(f64::NAN);
            }
        }
        true
    }
    fn inverse(&self, tool: &[f64], q: &mut [f64]) -> bool {
        self.geo.inverse(tool, q)
    }
    fn unreachable(&self, tool: &[f64], _slack: f64) -> Option<&'static str> {
        let (swing, cone) = self.geo.joint_angles(tool);
        if !swing.iter().all(|a| a.abs() <= self.geo.max_revolute) {
            return Some("error-tripod-revolute-angle");
        }
        if !cone.iter().all(|a| *a <= self.geo.max_cone) {
            return Some("error-tripod-cone-angle");
        }
        if !(self.geo.condition(tool) <= self.geo.max_condition) {
            return Some("error-tripod-singularity");
        }
        None
    }
    fn condition(&self, tool: &[f64]) -> Option<f64> {
        Some(self.geo.condition(tool))
    }
    fn tool_is_joints(&self) -> bool {
        false
    }

    /// Per leg its screw's speed, d n and wear, its stroke from the middle, its swing at the base joint and its cone
    /// angle at the platform joint; then the condition number and the parasitic motion at the pose.
    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for i in 0..3 {
            out.extend(self.screw.signal_infos(MOTOR_IDS[i], JOINT_KEYS[i]));
        }
        for i in 0..3 {
            let id = MOTOR_IDS[i];
            out.push(SignalInfo::new(format!("leg.{id}.from_middle"), JOINT_KEYS[i], "quantity-leg-from-middle", "m"));
            out.push(SignalInfo::new(format!("leg.{id}.swing"), JOINT_KEYS[i], "quantity-revolute-swing", "rad"));
            out.push(SignalInfo::new(format!("leg.{id}.cone"), JOINT_KEYS[i], "quantity-cone-angle", "rad"));
        }
        out.push(SignalInfo::new("platform.condition", "group-tripod", "quantity-condition-number", ""));
        out.push(SignalInfo::new("platform.x", "group-tripod", "quantity-parasitic-x", "m"));
        out.push(SignalInfo::new("platform.y", "group-tripod", "quantity-parasitic-y", "m"));
        out.push(SignalInfo::new("platform.turn", "group-tripod", "quantity-parasitic-turn", "rad"));
        out.push(SignalInfo::new("platform.pose_error", "group-tripod", "quantity-pose-error", "m"));
        out
    }
    fn signals(&self, q: &[f64], qd: &[f64], _qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        for i in 0..3 {
            self.screw.signals(qd[i], force[i], out);
        }
        let tool = self.pose(q).map(|(tool, ..)| tool);
        let (swing, cone) = tool.map_or(([f64::NAN; 3], [f64::NAN; 3]), |t| self.geo.joint_angles(&t));
        for i in 0..3 {
            out.extend([q[i] - 0.5 * self.geo.stroke, swing[i], cone[i]]);
        }
        out.push(tool.map_or(f64::INFINITY, |t| self.geo.condition(&t)));
        out.extend(tool.map_or([f64::NAN; 4], |t| self.geo.parasitic(&t)));
    }
    /// Each leg's screw (speed, d n, buckling and static load under the leg's force, life), the leg's force against
    /// the cylinder's, its stroke, its joints' angles; the parasitic motion where a tolerance is given.
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let mut out: Vec<RatingCheck> =
            (0..3).flat_map(|i| self.screw.rating_checks(MOTOR_IDS[i], i, self.required_life)).collect();
        for i in 0..3 {
            let id = MOTOR_IDS[i];
            let check = |check: &'static str, signal: String, limit: f64, key: &str| RatingCheck {
                check,
                signal,
                motor: Some(i),
                limit,
                life: false,
                pair: None,
                limit_keys: RatingCheck::keys(&[key]),
            };
            out.push(check("tripod-leg-force", format!("joint.{id}.force"), self.max_force, "leg.max_force_n"));
            out.push(check(
                "tripod-leg-stroke",
                format!("leg.{id}.from_middle"),
                0.5 * self.geo.stroke,
                "leg.stroke_m",
            ));
            let revolute = self.geo.max_revolute;
            out.push(check(
                "tripod-revolute-angle",
                format!("leg.{id}.swing"),
                revolute,
                "workspace.max_revolute_angle_deg",
            ));
            out.push(check(
                "tripod-cone-angle",
                format!("leg.{id}.cone"),
                self.geo.max_cone,
                "workspace.max_cone_angle_deg",
            ));
        }
        if let Some(limit) = self.parasitic_tolerance {
            out.push(RatingCheck {
                check: "tripod-parasitic",
                signal: "platform.pose_error".into(),
                motor: None,
                limit,
                life: false,
                pair: None,
                limit_keys: RatingCheck::keys(&["ratings.parasitic_tolerance_m"]),
            });
        }
        out
    }

    /// The base, the platform with what it carries, and of each leg its cylinder with the motor and its rod.
    fn own_bodies(&self) -> Option<sim_core::OwnBodies> {
        let mut joints = vec![(1, 2)];
        joints.extend((0..3).flat_map(|i| [(0, 3 + 2 * i), (3 + 2 * i, 4 + 2 * i), (1, 4 + 2 * i)]));
        Some((joints, |part, k| match part.id {
            "base" => Some(0),
            "platform" => Some(1),
            "tool" | "payload" => Some(2),
            "cylinder" | "motor" => Some(3 + 2 * k),
            "rod" => Some(4 + 2 * k),
            _ => None,
        }))
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["tool", "payload"]
    }

    /// Base and platform as triangles through their joints, each leg as its cylinder and rod, the motors below the
    /// base joints, the payload at its centre.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let Some((_, place, legs)) = self.pose(q) else { return };
        let p = place.p;
        let top: Vec<V3> = (0..3).map(|i| add(p, legs.b[i])).collect();
        for i in 0..3 {
            let next = (i + 1) % 3;
            out.parts.push(Part::new(
                "base",
                Shape::Segment { to: self.geo.base[next], width: 0.04 },
                self.geo.base[i],
                [0.55, 0.57, 0.6],
            ));
            out.parts.push(Part::new(
                "platform",
                Shape::Segment { to: top[next], width: 0.04 },
                top[i],
                [0.3, 0.45, 0.7],
            ));
        }
        for i in 0..3 {
            let b = self.geo.base[i];
            let outward = [b[0], b[1], 0.0];
            let (color, size) = ([0.9, 0.45, 0.1], [0.08, 0.13, 0.08]);
            let motor = Motor { size, gearbox: None, rotor: rotors[i], reversed: false, color };
            let plug = draw::electric_cylinder(&mut out.parts, [b, top[i]], self.geo.closed, 0.06, outward, motor);
            let foot = |f: f64, z: f64| [f * b[0], f * b[1], b[2] + z];
            draw::motor_cable(
                &mut out.parts,
                &[plug[0], plug[1], foot(1.6, 0.02), foot(1.75, -0.017), foot(2.0, -0.017)],
            );
            out.labels.push(Label {
                pos: add(b, [0.0, 0.0, -0.1]),
                owner_key: MOTOR_KEYS[i],
                value: rotor_speeds[i] * 60.0 / TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
            out.labels.push(Label {
                pos: add(b, scale(legs.u[i], 0.5 * legs.length[i])),
                owner_key: JOINT_KEYS[i],
                value: legs.length[i],
                unit_key: "unit-m",
                decimals: 3,
            });
        }
        let normal = [place.r[0][2], place.r[1][2], place.r[2][2]];
        draw::deck(&mut out.parts, &top, 0.012, [0.3, 0.45, 0.7]);
        let plate = Shape::Box { size: [0.08, 0.08, 0.04] };
        out.parts.push(Part::new("tool", plate, add(p, scale(normal, 0.02)), [0.2, 0.22, 0.26]).facing(place.r));
        let b = self.body();
        if self.payload_share > 0.0 && (b.mass - self.empty.mass) > 0.0 {
            let own = sub(b.moment, self.empty.moment);
            let centre = add(p, mul(&place.r, scale(own, 1.0 / (b.mass - self.empty.mass))));
            let load = Shape::Box { size: [0.2, 0.2, 0.12] };
            let load = Part::new("payload", load, centre, [0.2, 0.7, 0.3]).facing(place.r);
            draw::gripper(&mut out.parts, p, &load, 0.06);
            out.parts.push(load);
        }
        out.labels.push(Label {
            pos: add(p, [0.0, 0.0, 0.25]),
            owner_key: "axis-z",
            value: p[2],
            unit_key: "unit-m",
            decimals: 3,
        });
    }
    /// What each leg pushes the platform with, and the base back: along itself what its screw gives, and across, along
    /// its hinge, what keeps the platform in the legs' planes: G^T (f, lambda) = the wrench the platform takes.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let sim_components::chain::Moving { q, qd, qdd, push, .. } = moving;
        let Some((legs, lu, _, mx, mut wrench)) = self.held(q, qd) else { return };
        let Some(inverse) = lu.inverse() else { return };
        let xi: [f64; 6] = std::array::from_fn(|r| (0..3).map(|c| inverse[r][c] * qdd[c]).sum());
        wrench.iter_mut().zip(times(&mx, &xi)).for_each(|(w, more)| *w += more);
        // An obstacle pushes at the platform's centre (`scene_point`).
        (0..3).for_each(|k| wrench[k] -= push[k]);
        let gives = |k: usize| (0..6).map(|r| inverse[r][k] * wrench[r]).sum::<f64>();
        for i in 0..3 {
            let push = add(scale(legs.u[i], gives(i)), scale(self.geo.tangents[i], gives(3 + i)));
            let end = add(self.geo.base[i], scale(legs.u[i], legs.length[i]));
            out.push(sim_core::Arrow { pos: end, force: push, owner_key: "force-rod" });
            out.push(sim_core::Arrow { pos: self.geo.base[i], force: scale(push, -1.0), owner_key: "force-rod" });
        }
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some(self.geo.place(tool).p)
    }
}

#[cfg(test)]
mod tests;
