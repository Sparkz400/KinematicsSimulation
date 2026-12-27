//! Hexapod (Stewart-Gough platform): six electric cylinders between a base and a moving platform, each a ball screw
//! driven by its own servo motor through a coupling. Six degrees of freedom: the tool pose is the platform centre x, y,
//! z (m) and the platform's orientation as a rotation vector rx, ry, rz (rad, axis times angle, in the base frame).
//!
//! Geometry (generic proportions, `[hexapod]`): the base joints B_i on a circle of `base_radius_m` in pairs at
//! 120 k +- `base_half_angle_deg`, the platform joints a_i (platform frame) on a circle of `platform_radius_m` at
//! 120 k +- (60 - `platform_half_angle_deg`), so that each leg runs from a base pair to the neighbouring platform pair
//! and the six legs form the usual triangles. Leg i's length is L_i = `leg.closed_length_m` + q_i with q_i the
//! cylinder's extension, its joint coordinate (0 to `leg.stroke_m`).
//!
//! ```text
//! inverse   P_i = p + R a_i,  d_i = P_i - B_i,  L_i = |d_i|,  q_i = L_i - L_closed                   (closed form)
//! twist     xi = (v, w): q_i' = u_i . v + (b_i x u_i) . w,  u_i = d_i / L_i,  b_i = R a_i,  rows of J
//! forward   Newton on the twist: xi = J^-1 (q - q(x)), p += v, R = exp(w) R, from the home pose, one step past |q - q(x)|
//!           < 1e-11 m (`platform::settle`); refused (NaN) where it does not converge within 40 steps
//! dynamics  M_xi xi' + c + g = J^T f,  M_xi = diag(m 1, R I R^T),  c = (0, w x I_w w),  g = (0, 0, m g, 0, 0, 0)
//!           q'' = J xi' + a0,  a0_i = (|w_i|^2 - (u_i . w_i)^2) / L_i + u_i . (w x (w x b_i)),  w_i = v + w x b_i
//!           so in leg space: M_q = J^-T M_xi J^-1,  h = J^-T (c + g - M_xi J^-1 a0),  M_q q'' + h = f
//! ```
//!
//! f_i is the force leg i pushes the platform with: what its screw passes on (`chain::JointMachine`, one
//! `joint::RotaryJoint` with a `transmission::BallScrew` per leg: the screw and nut stiffness, the coupling, backlash,
//! friction in the screw and the rod's guide, the motor).
//!
//! Each leg is two bodies: the part on the platform joint (the rod and nut, mass `leg.platform_share` of `leg.mass_kg`,
//! its centre `leg.platform_part_centre_m` from the platform joint towards the base) and the part on the base joint
//! (cylinder and motor, the rest of the mass, its centre `leg.base_part_centre_m` from the base joint towards the
//! platform), each with its inertia about its own centre across the leg (`leg.*_part_inertia_kgm2`, 0 = a point mass).
//! Both turn with the leg's direction u = d / L. With d' = v + w x b (the platform joint's velocity) and L' = u . d':
//!
//! ```text
//! u' = (d' - u L') / L,  L'' = u' . d' + u . d'',  u'' = (d'' - 2 u' L' - u L'') / L        (d'' = w x (w x b) at xi' = 0)
//! base part  X = B + c u,        X' = c u' = A xi,    A = c A_u,           A_u = (1 - u u^T) [1, -[b]x] / L
//! rod part   X = P - c u,        X' = P' - c u',      A = [1, -[b]x] - c A_u,  P = p + b
//! ```
//!
//! and with `a0` the acceleration at xi' = 0 (c u'' for the base part, w x (w x b) - c u'' for the rod part) each part
//! adds m A^T A + I_t A_u^T A_u to M_xi and m A^T (a0 + g e_z) + I_t A_u^T u'' to c + g (d'Alembert; I_t about the
//! centre across the leg, whose turn is u x u'). The platform's mass and inertia are the platform's alone, the payload
//! is a point mass at the platform centre with the inertia `mass.payload_inertia_kgm2` (x, y, z, about the centre,
//! in the platform frame) that turns with the platform. The legs' rotors spin along their legs and turn with them
//! (`effects.rotor_gyroscopic`): the moment h u' (h = J i q') reaches the platform as a couple across the leg,
//! F = h (u x u') / L at its joint and b x F, which does no work (`rotor_gyroscopic`); each part's
//! spin about the leg's axis is free between the two joints and nothing excites it.

use sim_components::chain::{
    JOINT_KEYS, JointMachine, JointSpec, Last, Lu, MOTOR_IDS, MOTOR_KEYS, Mechanism, OnBase, condition_number, solve,
};
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction, ThermalFeedback};
use sim_components::platform::{Anchors, LegAt, LegPart, M6, settle, solve_mass, times};
use sim_components::rigid::{M3, V3, add, cross, dot, exp, left_jacobian_inverse, log, matmul, mul, transpose};
use sim_components::transmission::BallScrew;
use sim_core::draw::{self, Motor};
use sim_core::{
    AxisInfo, Config, ConfigError, Label, Machine, MachineEntry, MotorInfo, Part, RatingCheck, Scene, Shape, SignalInfo,
};
use std::f64::consts::{PI, TAU};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "hexapod",
    key: "machine-hexapod",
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

const AXIS_IDS: [&str; 6] = ["x", "y", "z", "rx", "ry", "rz"];
const AXIS_KEYS: [&str; 6] = ["axis-x", "axis-y", "axis-z", "axis-rx", "axis-ry", "axis-rz"];

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 6] = [
    "screw.root_diameter_m = 0.0212",
    "screw.nut_stiffness_n_m = 4.0e+08",
    "screw.preload_n = 600.0",
    "screw.dynamic_load_rating_n = 13000.0",
    "screw.static_load_rating_n = 26000.0",
    "screw.max_dn = 70000.0",
];

/// The shipped config with `HAND_VALUES`, without what `by_hand` leaves out.
pub fn hand_config() -> Config {
    let mut cfg = sim_core::testkit::by_hand(ENTRY.config());
    HAND_VALUES.iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    cfg.set_text("leg.stop_damping_n_s_m = 0.0").unwrap();
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload, all without gravity: held by constant leg forces,
/// as the suite holds it after its pulse, the platform under its weight is unstable (pushing legs of constant force:
/// d^2/dz^2 of m g z - sum f_i L_i = -sum f_i (1 - u_iz^2) / L_i < 0), and it runs away from the pose, a real property
/// that the position loops hold and not a numerical one. Gravity's part is checked on the default config (static
/// hold, loss budget) and by the hand-calculated leg forces.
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

/// The legs at a platform pose: unit vectors u_i from base to platform joint, lengths L_i, and the platform joints'
/// offsets b_i = R a_i from the platform centre (base frame).
#[derive(Debug, Clone, Copy)]
pub struct Legs {
    pub u: [V3; 6],
    pub length: [f64; 6],
    pub b: [V3; 6],
}

/// The hexapod's geometry and kinematics, apart from masses and drives.
#[derive(Debug, Clone)]
pub struct Geometry {
    /// Base joints (base frame) and platform joints (platform frame).
    pub base: [V3; 6],
    pub anchors: [V3; 6],
    pub platform_radius: f64,
    pub closed: f64,
    pub stroke: f64,
    /// The steepest angle a leg may make with the base's normal at its base joint and with the platform's normal at
    /// its platform joint, rad.
    pub max_joint_angle: f64,
    pub max_condition: f64,
    /// The pose Newton's forward kinematics starts from: the centre of the tool's box.
    pub home: [f64; 6],
}

impl Legs {
    fn leg(&self, i: usize) -> LegAt {
        LegAt { u: self.u[i], length: self.length[i], b: self.b[i] }
    }
}

impl Geometry {
    /// Joints at the azimuths 120 k -+ the base half angle and 120 k -+ (60 - the platform half angle), degrees.
    pub fn new(base_radius: f64, base_half: f64, platform_radius: f64, platform_half: f64) -> Self {
        let at = |radius: f64, deg: f64| [radius * deg.to_radians().cos(), radius * deg.to_radians().sin(), 0.0];
        let base = std::array::from_fn(|i| {
            let side = if i % 2 == 0 { -1.0 } else { 1.0 };
            at(base_radius, 120.0 * (i / 2) as f64 + side * base_half)
        });
        let anchors = std::array::from_fn(|i| {
            let side = if i % 2 == 0 { -1.0 } else { 1.0 };
            at(platform_radius, 120.0 * (i / 2) as f64 + side * (60.0 - platform_half))
        });
        Self {
            base,
            anchors,
            platform_radius,
            closed: 0.0,
            stroke: 1.0,
            max_joint_angle: PI / 2.0,
            max_condition: f64::INFINITY,
            home: [0.0; 6],
        }
    }

    fn rotation(tool: &[f64]) -> M3 {
        exp([tool[3], tool[4], tool[5]])
    }

    /// The legs with the platform at `p` turned by `r`.
    pub fn legs_at(&self, p: V3, r: &M3) -> Legs {
        let mut legs = Legs { u: [[0.0; 3]; 6], length: [0.0; 6], b: [[0.0; 3]; 6] };
        for i in 0..6 {
            let b = mul(r, self.anchors[i]);
            let d = sub(add(p, b), self.base[i]);
            let l = norm(d);
            legs.u[i] = d.map(|v| v / l);
            legs.length[i] = l;
            legs.b[i] = b;
        }
        legs
    }

    pub fn legs(&self, tool: &[f64]) -> Legs {
        self.legs_at([tool[0], tool[1], tool[2]], &Self::rotation(tool))
    }

    /// The Jacobian J (6 x 6, row by row) of the legs' extension rates over the platform's twist (v, w).
    pub fn jacobian(legs: &Legs) -> Vec<f64> {
        Self::jacobian_rows(legs).concat()
    }

    /// `jacobian` by rows.
    fn jacobian_rows(legs: &Legs) -> [[f64; 6]; 6] {
        std::array::from_fn(|i| {
            let m = cross(legs.b[i], legs.u[i]);
            [legs.u[i][0], legs.u[i][1], legs.u[i][2], m[0], m[1], m[2]]
        })
    }

    /// Leg extensions for a tool pose (closed form); `false` where a leg would be of no length.
    pub fn inverse(&self, tool: &[f64], q: &mut [f64]) -> bool {
        let legs = self.legs(tool);
        for i in 0..6 {
            q[i] = legs.length[i] - self.closed;
        }
        q.iter().all(|v| v.is_finite())
    }

    /// The tool pose for leg extensions, by Newton's method from `home`; NaN where it does not converge.
    pub fn forward(&self, q: &[f64], tool: &mut [f64]) {
        match self.solve_from(q, self.start(), None) {
            Some((p, r, _)) => tool[..6].copy_from_slice(&Self::tool(p, &r)),
            None => tool.iter_mut().for_each(|v| *v = f64::NAN),
        }
    }

    /// The platform's place at `home`.
    fn start(&self) -> (V3, M3) {
        ([self.home[0], self.home[1], self.home[2]], Self::rotation(&self.home))
    }

    /// The tool pose of the platform at `p` turned by `r`.
    fn tool(p: V3, r: &M3) -> [f64; 6] {
        let rv = log(r);
        [p[0], p[1], p[2], rv[0], rv[1], rv[2]]
    }

    /// The platform's centre, rotation and its legs for the extensions `q`, by Newton's method from the platform at
    /// `place`, J^-1 near by `chord` (`platform::settle`); `None` where it does not converge.
    fn solve_from(&self, q: &[f64], place: (V3, M3), chord: Option<&M6>) -> Option<(V3, M3, Legs)> {
        let miss = |_, legs: &Legs| std::array::from_fn(|i| q[i] + self.closed - legs.length[i]);
        settle(place, chord, |p, r| self.legs_at(p, r), miss, Self::jacobian_rows)
    }

    /// The steepest leg angle at the joints, rad: against the base's normal and against the platform's.
    pub fn joint_angle(&self, tool: &[f64]) -> f64 {
        let legs = self.legs(tool);
        let normal = mul(&Self::rotation(tool), [0.0, 0.0, 1.0]);
        (0..6)
            .map(|i| legs.u[i][2].clamp(-1.0, 1.0).acos().max(dot(legs.u[i], normal).clamp(-1.0, 1.0).acos()))
            .fold(0.0, f64::max)
    }

    /// The condition number of J with the turns weighed by the platform radius (the platform joints' speed for w).
    pub fn condition(&self, tool: &[f64]) -> f64 {
        let mut j = Self::jacobian(&self.legs(tool));
        for i in 0..6 {
            for c in 3..6 {
                j[i * 6 + c] /= self.platform_radius;
            }
        }
        condition_number(&j, 6, 6)
    }
}

/// The grid of leg extensions the dynamics' Newton starts from, m: from the nearest point, so the pose is a function
/// of the extensions alone, whatever was called before (a run, its replay and a perturbed run give the same numbers).
const ANCHOR_STEP: f64 = 1e-3;

/// The platform's place at the legs' extensions: its centre and rotation, its legs, J by rows and factored.
#[derive(Debug, Clone, Copy)]
struct Place {
    p: V3,
    r: M3,
    legs: Legs,
    j: M6,
    lu: Lu<6>,
}

/// The platform's motion at the legs' extensions and rates: its place, the legs' acceleration a0 at none of the twist's
/// (the twist is xi = J^-1 q'), and over the twist the mass matrix and what the platform and the legs' parts take of the
/// wrench at xi' = 0.
struct Motion {
    at: Place,
    a0: [f64; 6],
    mass: M6,
    held: [f64; 6],
}

#[derive(Clone)]
pub struct Hexapod {
    pub geo: Geometry,
    screw: BallScrew,
    /// Platform with the legs' platform shares; payload; inertia about the centre in the platform frame.
    mass: f64,
    payload: f64,
    payload_inertia: M3,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    inertia: M3,
    /// The two bodies of each leg: the part on the base joint, the part on the platform joint.
    parts: [LegPart; 2],
    g: f64,
    required_life: Option<f64>,
    /// The grid point's pose Newton starts from, and the last place found (`place`).
    anchors: Anchors,
    last: Last<6, Place>,
    /// Each leg's rotor's angular momentum per m/s of its leg, J i (`RotaryJoint::spin`, negative, times the screw's ratio), N m s
    /// per m/s, for `rotor_gyroscopic` (0 with `effects.rotor_gyroscopic` off). The rotor's speed taken as i q', the
    /// elastic model's own rotor speed differing by the screw's stretch rate.
    rotor_spin: f64,
}

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let (machine, _) = Hexapod::from_config(cfg)?;
    sim_components::base::mount(cfg, machine)
}

impl Hexapod {
    /// The machine, and its mechanism alone for the tests.
    pub fn from_config(cfg: &Config) -> Result<(Box<dyn Machine>, Hexapod), ConfigError> {
        let mut geo = Geometry::new(
            cfg.positive("hexapod.base_radius_m")?,
            cfg.non_negative("hexapod.base_half_angle_deg")?,
            cfg.positive("hexapod.platform_radius_m")?,
            cfg.non_negative("hexapod.platform_half_angle_deg")?,
        );
        geo.closed = cfg.positive("leg.closed_length_m")?;
        geo.stroke = cfg.positive("leg.stroke_m")?;
        geo.max_joint_angle = cfg.positive("workspace.max_joint_angle_deg")?.to_radians();
        geo.max_condition = cfg.positive("workspace.max_condition_number")?;
        let (min, max) = (cfg.f64s("workspace.tool_min")?, cfg.f64s("workspace.tool_max")?);
        if min.len() != 6 || max.len() != 6 {
            return Err(ConfigError::Invalid("workspace.tool_min".into()));
        }
        if (0..6).any(|k| !(min[k] < max[k])) {
            return Err(ConfigError::Invalid("workspace.tool_max".into()));
        }
        geo.home = std::array::from_fn(|k| 0.5 * (min[k] + max[k]));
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
        let diag = cfg.f64s("mass.platform_inertia_kgm2")?;
        if diag.len() != 3 || diag.iter().any(|v| !(*v > 0.0)) {
            return Err(ConfigError::Invalid("mass.platform_inertia_kgm2".into()));
        }
        let inertia: M3 = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { diag[i] } else { 0.0 }));
        let d = cfg.f64s("mass.payload_inertia_kgm2")?;
        if d.len() != 3 || d.iter().any(|v| !(*v >= 0.0)) {
            return Err(ConfigError::Invalid("mass.payload_inertia_kgm2".into()));
        }
        let on = cfg.bool("effects.payload")?;
        let payload_inertia: M3 =
            std::array::from_fn(|i| std::array::from_fn(|j| if i == j && on { d[i] } else { 0.0 }));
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
        let i_min = diag.iter().copied().fold(f64::INFINITY, f64::min);
        let leg_output = 1.0 / (1.0 / cfg.positive("mass.platform_kg")? + r2 / i_min);
        screw.converter(screw.softest_position()).apply_to(cfg, &mut joint, leg_output)?;
        // The clearance of the leg's two ball joints is a play along the leg itself.
        joint.gearbox.loose.pin_lever = Some(1.0);
        // The nut's preload drags like friction in the rod's guide, as a force at the nut.
        if on {
            joint.friction.coulomb += screw.preload_torque() * screw.ratio();
        }
        let lever = 1.0 / screw.ratio();
        let mech = Hexapod {
            geo,
            screw,
            mass: cfg.positive("mass.platform_kg")?,
            payload: if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 },
            payload_inertia,
            payload_share: 1.0,
            inertia,
            parts,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            required_life: cfg.f64("ratings.required_life_h").ok(),
            anchors: Anchors::default(),
            last: Last::default(),
            rotor_spin: if cfg.get("effects.rotor_gyroscopic").is_ok() && cfg.bool("effects.rotor_gyroscopic")? {
                joint.spin() * joint.ratio()
            } else {
                0.0
            },
        };
        let axes = (0..6)
            .map(|k| {
                let unit = if k < 3 { "m" } else { "rad" };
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
        let specs = (0..6)
            .map(|k| JointSpec {
                drive: joint.clone(),
                id: MOTOR_IDS[k],
                key: JOINT_KEYS[k],
                gear_lever: Some(lever),
                unit: "m",
            })
            .collect();
        let motors = (0..6).map(|k| MotorInfo { id: MOTOR_IDS[k], key: MOTOR_KEYS[k] }).collect();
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

    fn moving(&self) -> f64 {
        self.mass + self.payload_share * self.payload
    }

    /// The platform's place for leg extensions: Newton from the pose at the nearest point of the `ANCHOR_STEP` grid
    /// (`Anchors`; the grid point's own from home) with J^-1 there, which takes two cheap steps instead of about five
    /// from home (`Geometry::forward`); from home where that does not converge. `None` where the forward kinematics fails
    /// or J is singular.
    fn place(&self, q: &[f64]) -> Option<Place> {
        let home = |q: &[f64]| self.geo.solve_from(q, self.geo.start(), None);
        self.last.at(q, || {
            let (p, r, legs) = self
                .anchors
                .start(q, ANCHOR_STEP, |grid| {
                    let (p, r, legs) = home(grid)?;
                    let inverse = Lu::new(&Geometry::jacobian_rows(&legs))?.inverse()?;
                    Some(((p, r), inverse, inverse))
                })
                .and_then(|(start, chord)| self.geo.solve_from(q, start, Some(&chord)))
                .or_else(|| home(q))?;
            let j = Geometry::jacobian_rows(&legs);
            Some(Place { p, r, legs, j, lu: Lu::new(&j)? })
        })
    }

    /// The tool pose for leg extensions and its legs (`place`).
    fn pose(&self, q: &[f64]) -> Option<([f64; 6], Place)> {
        self.place(q).map(|at| (Geometry::tool(at.p, &at.r), at))
    }

    /// The platform's motion; `None` where the forward kinematics fails or J is singular.
    fn motion(&self, q: &[f64], qd: &[f64]) -> Option<Motion> {
        let at = self.place(q)?;
        let legs = &at.legs;
        let xi = at.lu.solve(std::array::from_fn(|i| qd[i]))?;
        let twist @ (v, w) = ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]);
        let a0 = std::array::from_fn(|i| {
            let wi = add(v, cross(w, legs.b[i]));
            let along = dot(legs.u[i], wi);
            (dot(wi, wi) - along * along) / legs.length[i] + dot(legs.u[i], cross(w, cross(w, legs.b[i])))
        });
        let (mut mass, iw) = self.twist_mass(&at.r);
        let gyro = cross(w, mul(&iw, w));
        let mut held = [0.0, 0.0, self.moving() * self.g, gyro[0], gyro[1], gyro[2]];
        for i in 0..6 {
            legs.leg(i).add_parts(&self.parts, twist, self.g, &mut mass, &mut held);
        }
        let rotors = self.rotor_gyroscopic(legs, &xi, qd);
        (0..6).for_each(|k| held[k] -= rotors[k]);
        Some(Motion { at, a0, mass, held })
    }

    /// The platform's inertia about its centre in the platform frame, with the payload's as it is attached.
    fn platform_inertia(&self) -> M3 {
        let extra = self.payload_inertia.map(|row| row.map(|v| self.payload_share * v));
        std::array::from_fn(|i| std::array::from_fn(|j| self.inertia[i][j] + extra[i][j]))
    }

    /// Where leg i's part `part` has its centre with the platform at `p`.
    fn part_position(&self, i: usize, legs: &Legs, p: V3, part: &LegPart) -> V3 {
        let u = legs.u[i].map(|x| x * part.centre);
        if part.on_platform { sub(add(p, legs.b[i]), u) } else { add(self.geo.base[i], u) }
    }

    /// The wrench on the platform (force, its moment about the centre) from the legs' rotors turning with their legs: a
    /// rotor's angular momentum h = J i q' along its leg's u turns as u does, so the leg must give it the moment
    /// h u' (u' = (d' - u L') / L, d' the platform joint's velocity), which its two joints pass on as a couple across
    /// it: on the platform at the joint F = h (u x u') / L, with its moment b x F. Gyroscopic: it does no work
    /// (u x u' . d' = 0). Zero while the legs do not turn or the rotors stand.
    fn rotor_gyroscopic(&self, legs: &Legs, xi: &[f64; 6], qd: &[f64]) -> [f64; 6] {
        let (v, w) = ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]);
        let mut out = [0.0; 6];
        for i in 0..6 {
            let d = add(v, cross(w, legs.b[i]));
            let along = dot(legs.u[i], d);
            let turn: V3 = std::array::from_fn(|k| (d[k] - legs.u[i][k] * along) / legs.length[i]);
            let force = cross(legs.u[i], turn).map(|f| f * self.rotor_spin * qd[i] / legs.length[i]);
            let moment = cross(legs.b[i], force);
            (0..3).for_each(|k| (out[k], out[3 + k]) = (out[k] + force[k], out[3 + k] + moment[k]));
        }
        out
    }

    /// The platform's mass matrix over its twist, and its inertia in the base's directions.
    fn twist_mass(&self, r: &M3) -> (M6, M3) {
        let iw = matmul(&matmul(r, &self.platform_inertia()), &transpose(r));
        let mut m = [[0.0; 6]; 6];
        for k in 0..3 {
            m[k][k] = self.moving();
            for c in 0..3 {
                m[3 + k][3 + c] = iw[k][c];
            }
        }
        (m, iw)
    }

    /// The forces the legs push the platform with to hold it at rest at a tool pose: J^-T (0, 0, m g, 0, 0, 0), N.
    pub fn static_leg_forces(&self, tool: &[f64]) -> Option<[f64; 6]> {
        let legs = self.geo.legs(tool);
        let j = Geometry::jacobian(&legs);
        let jt: Vec<f64> = (0..36).map(|k| j[(k % 6) * 6 + k / 6]).collect();
        // The weight is c + g at rest: the platform's and the payload's, and the leg parts' (m g times the z row of A).
        let mut weight = [0.0, 0.0, self.moving() * self.g, 0.0, 0.0, 0.0];
        for i in 0..6 {
            legs.leg(i).add_parts(&self.parts, ([0.0; 3], [0.0; 3]), self.g, &mut [[0.0; 6]; 6], &mut weight);
        }
        let f = solve(&jt, &weight)?;
        Some(std::array::from_fn(|i| f[i]))
    }
}

impl Mechanism for Hexapod {
    fn as_it_is(&self) -> Option<Self> {
        Some(self.clone())
    }
    fn own_legs(&self) -> bool {
        true
    }
    /// The joints' radii and half angles place them in their planes: they can be off square to those.
    fn leg_lines(&self, tool: &[f64]) -> Vec<sim_core::Leg> {
        let (r, legs) = (Geometry::rotation(tool), self.geo.legs(tool));
        let leg = |i: usize| sim_core::Leg {
            motor: i,
            top: self.geo.base[i],
            foot: add([tool[0], tool[1], tool[2]], legs.b[i]),
            top_off: vec![[0.0, 0.0, 1.0]],
            foot_off: vec![mul(&r, [0.0, 0.0, 1.0])],
            pivot: self.geo.base[i],
            leans: Vec::new(),
        };
        (0..6).map(leg).collect()
    }
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let Some((m, jinv)) = self.motion(q, qd).and_then(|m| m.at.lu.inverse().map(|inv| (m, inv))) else {
            mass.fill(f64::NAN);
            bias.fill(f64::NAN);
            return;
        };
        let at_a0 = times(&m.mass, &times(&jinv, &m.a0));
        // M_xi J^-1, once for every column of M_q.
        let mx_jinv: M6 =
            std::array::from_fn(|k| std::array::from_fn(|j| (0..6).map(|l| m.mass[k][l] * jinv[l][j]).sum::<f64>()));
        for i in 0..6 {
            bias[i] = (0..6).map(|k| jinv[k][i] * (m.held[k] - at_a0[k])).sum();
            for j in 0..6 {
                mass[i * 6 + j] = (0..6).map(|k| jinv[k][i] * mx_jinv[k][j]).sum();
            }
        }
    }
    /// In the twist, without J^-1: M_xi xi' = J^T f - c - g, q'' = J xi' + a0.
    fn accelerate(&self, q: &[f64], qd: &[f64], force: &[f64], acc: &mut [f64]) -> bool {
        let found = self.motion(q, qd).and_then(|m| {
            let wrench = std::array::from_fn(|k| (0..6).map(|i| m.at.j[i][k] * force[i]).sum::<f64>() - m.held[k]);
            Some((times(&m.at.j, &solve_mass(&m.mass, wrench)?), m.a0))
        });
        match found {
            Some((along, a0)) => (0..6).for_each(|i| acc[i] = along[i] + a0[i]),
            None => acc.fill(f64::NAN),
        }
        true
    }
    /// The platform with the payload at its centre p with its twist (v, w): m v, p x m v + R I R^T w, its first moment
    /// m p; each leg's two parts as points with their velocity A xi and their turn I_t u x u'. Each leg's rotor spins
    /// about the leg's u_i, against it as the leg grows (`RotaryJoint::spin`).
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<sim_core::FrameMomentum> {
        let Place { p, r, legs, lu, .. } = self.place(q)?;
        let xi = lu.solve(std::array::from_fn(|i| qd[i]))?;
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        sim_components::base::add_point(&mut f, self.moving(), p, [xi[0], xi[1], xi[2]]);
        let iw = matmul(&matmul(&r, &self.platform_inertia()), &transpose(&r));
        let turning = mul(&iw, [xi[3], xi[4], xi[5]]);
        (0..3).for_each(|k| f.angular[k] += turning[k]);
        sim_components::base::add_inertia(&mut f, &iw);
        for i in 0..6 {
            for part in &self.parts {
                let moves = legs.leg(i).motion(part, ([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]));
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
    /// Of a base that shifts, the linear momentum by the platform's twist, over J^-1 of the legs' speeds: a leg's parts go
    /// with its platform joint's velocity d' = v + w x b (`LegAt::motion`), (c / L) P d' on the base joint and d' - (c / L)
    /// P d' on the platform's, P = 1 - u u^T.
    fn on_base(
        &self,
        q: &[f64],
        _qd: &[f64],
        _rotor_spin: &[f64],
        nu: Option<&[f64; 6]>,
        joints: &mut [OnBase],
        _rotors: &mut [OnBase],
    ) -> bool {
        if nu.is_some() {
            return false;
        }
        let Some((Place { legs, .. }, inverse)) = self.place(q).and_then(|at| Some((at, at.lu.inverse()?))) else {
            joints.fill(OnBase { momentum: [f64::NAN; 6], force: 0.0 });
            return true;
        };
        let unit = |k: usize| -> V3 { std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 }) };
        let whole = self.moving() + 6.0 * self.parts.iter().filter(|p| p.on_platform).map(|p| p.mass).sum::<f64>();
        let mut twist: [V3; 6] = std::array::from_fn(|k| if k < 3 { unit(k).map(|x| whole * x) } else { [0.0; 3] });
        for (u, (b, length)) in legs.u.iter().zip(legs.b.iter().zip(&legs.length)) {
            // m c / L of the parts, the platform's against the base's; the platform's whole mass in their turn about it.
            let across: f64 =
                self.parts.iter().map(|p| if p.on_platform { -p.mass } else { p.mass } * p.centre / length).sum();
            let riding: f64 = self.parts.iter().filter(|p| p.on_platform).map(|p| p.mass).sum();
            for (k, twist) in twist.iter_mut().enumerate() {
                let joint = if k < 3 { unit(k) } else { cross(unit(k - 3), *b) };
                let along = dot(*u, joint);
                let rides = if k < 3 { 0.0 } else { riding };
                (0..3).for_each(|a| twist[a] += rides * joint[a] + across * (joint[a] - u[a] * along));
            }
        }
        for (i, joint) in joints.iter_mut().enumerate() {
            (0..3).for_each(|a| joint.momentum[a] = (0..6).map(|k| twist[k][a] * inverse[k][i]).sum());
        }
        true
    }
    fn potential(&self, q: &[f64]) -> f64 {
        self.place(q).map_or(f64::NAN, |Place { p, legs, .. }| {
            let parts: f64 = (0..6)
                .flat_map(|i| self.parts.iter().map(move |part| (i, part)))
                .map(|(i, part)| part.mass * self.part_position(i, &legs, p, part)[2])
                .sum();
            self.g * (self.moving() * p[2] + parts)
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
            Some((pose, ..)) => tool[..6].copy_from_slice(&pose),
            None => tool.fill(f64::NAN),
        }
    }
    /// The twist per leg J^-1, its turns as the rotation vector's rates (`left_jacobian_inverse`).
    fn forward_with_jacobian(&self, q: &[f64], tool: &mut [f64], jac: &mut [f64]) -> bool {
        match self.pose(q).and_then(|(pose, at)| Some((pose, at.lu.inverse()?))) {
            Some((pose, jinv)) => {
                tool[..6].copy_from_slice(&pose);
                let turns = left_jacobian_inverse([pose[3], pose[4], pose[5]]);
                for c in 0..6 {
                    let turn = mul(&turns, [jinv[3][c], jinv[4][c], jinv[5][c]]);
                    (0..3).for_each(|r| (jac[r * 6 + c], jac[(3 + r) * 6 + c]) = (jinv[r][c], turn[r]));
                }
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
        if !(self.geo.joint_angle(tool) <= self.geo.max_joint_angle) {
            return Some("error-hexapod-joint-angle");
        }
        if !(self.geo.condition(tool) <= self.geo.max_condition) {
            return Some("error-hexapod-singularity");
        }
        None
    }
    fn condition(&self, tool: &[f64]) -> Option<f64> {
        Some(self.geo.condition(tool))
    }
    fn tool_is_joints(&self) -> bool {
        false
    }

    /// Per leg its screw's speed, d n and wear; then the condition number at the pose.
    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out: Vec<SignalInfo> =
            (0..6).flat_map(|i| self.screw.signal_infos(MOTOR_IDS[i], JOINT_KEYS[i])).collect();
        out.push(SignalInfo::new("platform.condition", "group-hexapod", "quantity-condition-number", ""));
        out
    }
    fn signals(&self, q: &[f64], qd: &[f64], _qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        for i in 0..6 {
            self.screw.signals(qd[i], force[i], out);
        }
        out.push(self.pose(q).map_or(f64::INFINITY, |(tool, ..)| self.geo.condition(&tool)));
    }
    /// Each leg's screw: speed, d n, buckling and static load under the leg's force, life.
    fn rating_checks(&self) -> Vec<RatingCheck> {
        (0..6).flat_map(|i| self.screw.rating_checks(MOTOR_IDS[i], i, self.required_life)).collect()
    }

    /// The base, the platform with what it carries, and of each leg its cylinder with the motor and its rod.
    fn own_bodies(&self) -> Option<sim_core::OwnBodies> {
        let mut joints = vec![(1, 2)];
        joints.extend((0..6).flat_map(|i| [(0, 3 + 2 * i), (3 + 2 * i, 4 + 2 * i), (1, 4 + 2 * i)]));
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

    /// Base and platform as hexagons through their joints, each leg as its cylinder and rod, the motors below the
    /// base joints.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let Some((tool, Place { legs, r, .. })) = self.pose(q) else { return };
        let p = [tool[0], tool[1], tool[2]];
        let top: Vec<V3> = (0..6).map(|i| add(p, legs.b[i])).collect();
        for i in 0..6 {
            let next = (i + 1) % 6;
            out.parts.push(Part::new(
                "base",
                Shape::Segment { to: self.geo.base[next], width: 0.03 },
                self.geo.base[i],
                [0.55, 0.57, 0.6],
            ));
            out.parts.push(Part::new(
                "platform",
                Shape::Segment { to: top[next], width: 0.03 },
                top[i],
                [0.3, 0.45, 0.7],
            ));
        }
        for i in 0..6 {
            let b = self.geo.base[i];
            let outward = [b[0], b[1], 0.0];
            let (color, size) = ([0.9, 0.45, 0.1], [0.07, 0.11, 0.07]);
            let motor = Motor { size, gearbox: None, rotor: rotors[i], reversed: false, color };
            let plug = draw::electric_cylinder(&mut out.parts, [b, top[i]], self.geo.closed, 0.05, outward, motor);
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
                pos: add(b, legs.u[i].map(|v| v * 0.5 * legs.length[i])),
                owner_key: JOINT_KEYS[i],
                value: legs.length[i],
                unit_key: "unit-m",
                decimals: 3,
            });
        }
        draw::deck(&mut out.parts, &top, 0.012, [0.3, 0.45, 0.7]);
        let on = |z: f64| add(p, draw::apply(&r, [0.0, 0.0, z]));
        let plate = Shape::Box { size: [0.06, 0.06, 0.03] };
        out.parts.push(Part::new("tool", plate, on(0.015), [0.2, 0.22, 0.26]).facing(r));
        if self.payload_share > 0.0 && self.payload > 0.0 {
            let load = Shape::Box { size: [0.12, 0.12, 0.08] };
            out.parts.push(Part::new("payload", load, on(0.07), [0.2, 0.7, 0.3]).facing(r));
        }
        out.labels.push(Label {
            pos: add(p, [0.0, 0.0, 0.2]),
            owner_key: "axis-z",
            value: p[2],
            unit_key: "unit-m",
            decimals: 3,
        });
    }
    /// What each leg pushes the platform with, along itself, and the base back.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let q = moving.q;
        let force = moving.on_load(self, |q| self.pose(q).map(|(tool, ..)| [tool[0], tool[1], tool[2]]));
        use sim_core::draw::scale;
        let Some((_, Place { legs, .. })) = self.pose(q) else { return };
        for i in 0..6 {
            let push = scale(legs.u[i], force[i]);
            let end = add(self.geo.base[i], scale(legs.u[i], legs.length[i]));
            out.push(sim_core::Arrow { pos: end, force: push, owner_key: "force-rod" });
            out.push(sim_core::Arrow { pos: self.geo.base[i], force: scale(push, -1.0), owner_key: "force-rod" });
        }
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some([tool[0], tool[1], tool[2]])
    }
}

#[cfg(test)]
mod tests;
