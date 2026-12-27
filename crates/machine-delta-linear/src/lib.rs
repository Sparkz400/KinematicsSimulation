//! Linear delta: three toothed-belt axes on the columns of a frame at 120 degrees, each carriage carrying a
//! parallelogram of two rods down to a plate that stays level (Festo EXPT, the Kossel printers). The columns
//! stand upright or lean by an angle alpha (`geometry.column_incline_deg`, positive with their tops towards the
//! machine's axis). The tool is the plate's centre, x, y, z.
//!
//! Kinematics per leg i at azimuth phi_i, with e = column radius - plate radius (the plate's offset folded into the
//! columns, as the plate never turns; both measured at z = 0), the carriage's travel h_i along its column from z = 0
//! and the rod length L:
//!
//! ```text
//! column     d_i = (-sin alpha cos phi_i, -sin alpha sin phi_i, cos alpha)
//! joint      c_i = (e cos phi_i, e sin phi_i, 0) + h_i d_i
//! constraint |p - c_i|^2 = L^2
//! inverse    h_i = q_i . d_i + sqrt(L^2 - rho_i^2),  q_i = p - c_i(0), rho_i = |q_i - (q_i . d_i) d_i|
//!            (rho_i the plate's distance from the joint line; the carriage above the plate)
//! forward    p = the lower of the two points at L from all three joints (trilateration)
//! Jacobian   J_x p' = J_q h', J_x rows u_i = p - c_i, J_q = diag(u_i . d_i); p' = J h', J = J_x^-1 J_q
//!            J_x p'' = J_q h'' + w, w_i = -|p' - d_i h_i'|^2
//! ```
//!
//! Upright (alpha 0) d_i = e_z, h_i is the joint's height and these are the vertical delta's formulas, to the bit.
//!
//! Dynamics at the D3's level (Codourey 1998, Olsson 2009): the rods' rotational inertia is left out and each rod pair's
//! mass m_rod split, a share r at its carriage and 1 - r at the plate. The machine is three carriages plus a point mass
//! at the plate, m_nt = plate + payload + 3 (1 - r) m_rod, and by virtual work
//!
//! ```text
//! M(h) h'' = F_belt + Q_g - m_nt J^T J_x^-1 w - F_guide + F_stop,   M = m_c 1 + m_nt J^T J,
//! Q_g,i = -g m_c cos alpha - m_nt g J_zi,   m_c = carriage + r m_rod
//! ```
//!
//! With effects.rod_inertia (on as shipped) each pair is the slender rod it is, of the kinetic energy
//! m_rod (v_c^2 + v_c . v_p + v_p^2) / 6: a third of its mass at each end and the ends' coupling (`load_at`). Its weight is at its
//! middle, half at each end, either way.
//!
//! The carriage's weight acts on its belt with m_c g cos alpha; the rest, m_c g sin alpha, and what the rods' pull has
//! across the column, the guide takes (`guide_loads_at`).
//!
//! Each column is a belt axis as on the one-axis machine, turned upright with its motor at the top: the motor pulley
//! at the top and an idler at the bottom cut the belt into section 1, from the motor pulley straight down to the carriage
//! (length span + stroke - x), and section 2, from the motor pulley down round the idler and up to the carriage
//! (3 span + stroke + x), x = h - h_min the carriage's place in its stroke. The belt pulls the carriage up with T1 - T2
//! and the pulley with r (T2 - T1). Elastic (effects.belt_stretch) the sections are springs and pulley and rotor states of
//! their own behind the coupling or gearbox; rigid, carriage, pulley and rotor turn together, x = r a, rotor = i a.
//! The guides are LuGre contacts (`Lugre`), loaded across the rail by the rods' pull.

use sim_components::mech::{
    Belt, Gearbox, HardStop, HoldingBrake, Lugre, Ripple, SectionForce, ShaftFriction, ThermalFeedback,
};
use sim_core::draw::Motor;
use sim_core::{
    Arrow, AxisInfo, BeltSection, Config, ConfigError, ENERGY_PARTS, FRICTION_SIGNALS, FrictionContact, LOSS_PREFIX,
    Label, Machine, MachineEntry, MotorInfo, Part, RatingCheck, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "delta-linear",
    key: "machine-delta-linear",
    default_config: include_str!("../default.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: include_str!("../design.toml"),
    build,
    suite_configs,
};

mod broken;

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 10] = [
    "belt_damping",
    "guide_friction",
    "load_dependent_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "temperature",
    "holding_brake",
];

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(LinearDelta::new(cfg)?))
}

/// The shipped config with the pulley the tests' hand calculations and `reference/` are written for; the shipped one is a
/// catalogue tooth count's since 26 December 2026.
pub fn hand_config() -> Config {
    let mut cfg = ENTRY.config();
    cfg.set_text("pulley.inertia_kgm2 = 2.0e-5").unwrap();
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    cfg.set_text("hard_stop.damping_n_s_m = 0.0").unwrap();
    cfg
}

/// Loss-free rigid and elastic models, with and without the payload; the elastic ones with the belt's tooth stiffness
/// once with and once without.
fn suite_configs() -> Vec<Config> {
    let mut out = Vec::new();
    for (elastic, payload) in [(false, true), (false, false), (true, true), (true, false)] {
        let mut cfg = lossless_config();
        cfg.set_text(&format!("effects.belt_stretch = {elastic}")).unwrap();
        cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
        cfg.set_text(&format!("effects.belt_tooth_stiffness = {}", elastic && payload)).unwrap();
        out.push(cfg);
    }
    out
}

use sim_components::chain::inverse3 as inverse;

type V3 = [f64; 3];
type M3 = [[f64; 3]; 3];

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

fn mul(m: &M3, v: V3) -> V3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

fn transpose(m: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

/// The 2-norm condition number of a 3 x 3 matrix: the square root of the largest over the smallest eigenvalue of J^T J.
pub fn condition_number(j: &M3) -> f64 {
    sim_components::chain::condition_number(j.as_flattened(), 3, 3)
}

/// The leg geometry and the kinematics, apart from masses and drives.
#[derive(Debug, Clone)]
pub struct Legs {
    /// Column radius less plate radius (at z = 0), rod length.
    pub e: f64,
    pub l: f64,
    /// cos and sin of the columns' azimuths, 0, 120 and 240 degrees.
    pub azimuth: [(f64, f64); 3],
    /// Each column's unit direction d_i, up along it: e_z upright, its top towards the axis for a positive incline.
    pub dir: [V3; 3],
}

impl Legs {
    /// `incline`: the columns' lean from the vertical, rad, positive with their tops towards the axis.
    pub fn new(e: f64, l: f64, incline: f64) -> Self {
        let azimuth = [0.0f64, 120.0, 240.0].map(|deg| (deg.to_radians().cos(), deg.to_radians().sin()));
        let (sin, cos) = incline.sin_cos();
        let dir = azimuth.map(|(c, s)| [-sin * c, -sin * s, cos]);
        Self { e, l, azimuth, dir }
    }

    /// Where column i's joint line passes z = 0, x and y.
    fn column(&self, i: usize) -> [f64; 2] {
        let (c, s) = self.azimuth[i];
        [self.e * c, self.e * s]
    }

    /// The plate position's offset from column i's joint line at right angles to it (upright: horizontal, its z exactly
    /// 0), and the travel along the column to its foot, q . d.
    fn across(&self, i: usize, p: V3) -> (V3, f64) {
        let ([cx, cy], d) = (self.column(i), self.dir[i]);
        let q = [p[0] - cx, p[1] - cy, p[2]];
        let along = dot(q, d);
        ([q[0] - along * d[0], q[1] - along * d[1], q[2] - along * d[2]], along)
    }

    /// The distance of a plate position from column i's joint line (upright: horizontal).
    pub fn reach(&self, i: usize, p: V3) -> f64 {
        let (q, _) = self.across(i, p);
        q[0].hypot(q[1]).hypot(q[2])
    }

    fn joint(&self, i: usize, h: f64) -> V3 {
        let ([cx, cy], d) = (self.column(i), self.dir[i]);
        [cx + h * d[0], cy + h * d[1], h * d[2]]
    }

    /// The carriages' travel along their columns for a plate position; `None` out of the rods' reach.
    pub fn inverse(&self, p: V3) -> Option<V3> {
        let mut out = [0.0; 3];
        for (i, h) in out.iter_mut().enumerate() {
            let d = self.l * self.l - self.reach(i, p).powi(2);
            if !(d >= 0.0) {
                return None;
            }
            *h = self.across(i, p).1 + d.sqrt();
        }
        Some(out)
    }

    /// The plate position for the carriages' travel: the lower point at a rod's length from all three joints. `None`
    /// where the legs cannot be assembled.
    pub fn forward(&self, h: V3) -> Option<V3> {
        sim_components::chain::lower_of_three_spheres([0, 1, 2].map(|i| self.joint(i, h[i])), self.l, false)
    }

    /// J_x (rows: the rod vectors u_i = p - c_i) and the diagonal of J_q (u_i . d_i).
    fn constraint(&self, h: V3, p: V3) -> (M3, V3) {
        let jx = [0, 1, 2].map(|i| sub(p, self.joint(i, h[i])));
        (jx, [0, 1, 2].map(|i| dot(jx[i], self.dir[i])))
    }

    /// The Jacobian J[i][j] = dp_i / dh_j at carriage heights h and plate position p; `None` at a direct singularity.
    pub fn jacobian(&self, h: V3, p: V3) -> Option<M3> {
        let (jx, jq) = self.constraint(h, p);
        let inv = inverse(&jx)?;
        Some(std::array::from_fn(|i| std::array::from_fn(|j| inv[i][j] * jq[j])))
    }

    /// J' h' = J_x^-1 w: the plate's acceleration at carriage speeds `hv` and no carriage acceleration.
    pub fn velocity_term(&self, h: V3, p: V3, hv: V3, pv: V3) -> Option<V3> {
        let (jx, _) = self.constraint(h, p);
        let inv = inverse(&jx)?;
        let w: V3 = std::array::from_fn(|i| {
            let d = self.dir[i];
            let rel = [pv[0] - hv[i] * d[0], pv[1] - hv[i] * d[1], pv[2] - hv[i] * d[2]];
            -dot(rel, rel)
        });
        Some(mul(&inv, w))
    }

    /// The pull of each rod pair on its carriage that holds a plate of `m` kg against gravity `g` while it accelerates
    /// at `acc`, as the multiplier lambda_i of the rod vector u_i (force on carriage i: lambda_i u_i): the plate's
    /// m acc = -m g e_z - J_x^T lambda.
    pub fn rod_pull(&self, h: V3, p: V3, m: f64, g: f64, acc: V3) -> Option<V3> {
        self.rod_force(h, p, [-m * acc[0], -m * acc[1], -m * (acc[2] + g)])
    }

    /// The rods' pull that takes the force `force` on the plate: `rod_pull` for any force, such as the plate's weight
    /// and what accelerating it takes, m (g - a).
    pub fn rod_force(&self, h: V3, p: V3, force: V3) -> Option<V3> {
        let (jx, _) = self.constraint(h, p);
        Some(mul(&transpose(&inverse(&jx)?), force))
    }
}

/// The elastic model's carriage balance (`LinearDelta::elastic_balance`): M^-1, the forces but the guides' friction, and
/// the belts' sections.
type Balance = (M3, V3, [[SectionForce; 2]; 3]);

#[derive(Clone)]
pub struct LinearDelta {
    legs: Legs,
    /// The geometry as configured, for the scene: column and plate radius, the rods' spacing.
    column_radius: f64,
    plate_radius: f64,
    rod_spacing: f64,
    /// The carriage joints' upper stop height and the stroke below it.
    top_stop: f64,
    stroke: f64,
    /// How far in the carriages' upper stops stand at severity 1 of `stop.<n>/moved`, m, and now.
    stop_moved_at_full: f64,
    stop_moved: [f64; 3],
    /// The belt sections that have torn (`belt.<n>/cut`), two per column.
    cut: [bool; 6],
    elastic: bool,
    g: f64,
    /// Carriage with the rods' inertia at it; plate with theirs; payload.
    m_c: f64,
    m_plate: f64,
    /// A rod pair, the shares of it the inertia puts at the carriage and at the plate, and the mass that couples the two
    /// (effects.rod_inertia: a sixth of the pair's; 0 lumped).
    m_rods: f64,
    rod_shares: [f64; 2],
    m_coupled: f64,
    m_payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    brake_engaged: bool,
    /// An obstacle's push on the tool (`Machine::set_tool_force`), held until changed.
    push: V3,
    /// The belt axis on each column, all alike.
    r: f64,
    /// Unstretched belt fed per radian of pulley (the radius holds at pretension, as on the one-axis machine).
    r_mat: f64,
    span_min: f64,
    belt: Belt,
    /// Each column's belt as a thermal part: its resistance to the air, K/W, and its time constant, s (`thermal_values`).
    belt_thermal: (f64, f64),
    /// Unstretched belt per section at x = 0 with the pulley at angle 0.
    mat0: [f64; 2],
    /// Each belt's two ends in their clamps on its carriage, in the order of `SECTIONS`.
    clamps: [sim_core::Loose; 6],
    /// Each carriage's guide; alike but for their temperatures (effects.thermal_feedback).
    friction: [Lugre; 3],
    shaft: ShaftFriction,
    ripple: Ripple,
    /// The coupling or gearbox as configured (ratio, stiffness, backlash), and each column's own, whose efficiency
    /// follows its temperature.
    gearbox: Gearbox,
    gears: [Gearbox; 3],
    /// With effects.thermal_feedback: the law, and the guides' viscous coefficient at the reference temperature.
    thermal: Option<(ThermalFeedback, f64)>,
    /// ratings.guide_max_load_n, guide_dynamic_load_rating_n and required_life_h, where the config has them.
    guide_max_load: Option<f64>,
    guide_rating: Option<f64>,
    /// geometry.rod_joint_*_m: where the rod pairs' joints stand from the guide's centre, along the column, outward
    /// (away from the axis, in the vertical plane through it) and tangentially. All zero: the force passes the centre.
    joint_offset: V3,
    /// ratings.guide_moment_x_nm, _y_, _z_: the guide's moment ratings about the column, the tangential and the outward
    /// axis (Festo's Mx, My, Mz); an absent one leaves that moment out of the equivalent load.
    guide_moment_max: [Option<f64>; 3],
    required_life: Option<f64>,
    stops: HardStop,
    brake: HoldingBrake,
    /// Rotor with the gearbox's input; pulley with the belt's mass.
    j_rotor: f64,
    j_pulley: f64,
    /// The working range: a cylinder of `radius` from `bottom` to `top`; the rods' tilt and the condition number refused
    /// above.
    radius: f64,
    top: f64,
    max_tilt: f64,
    max_condition: f64,
    axes: [AxisInfo; 3],
    motors: [MotorInfo; 3],
    /// `Machine::setpoint_slack`, worked out once (`rest_sag`) when first asked for: its 600 equilibria take 8 ms, 50
    /// times what the rest of a build takes, and a run that plans no path (a loop measurement, a sweep) never asks.
    rest_slack: std::sync::OnceLock<f64>,
    /// The plate on the rods it has left once one has broken (`broken`), where the config asks for that.
    loose: Option<sim_components::loose::Loose>,
}

// Elastic state: [h 1..3, pulley angle 1..3, rotor angle 1..3, h' 1..3, pulley speed 1..3, rotor speed 1..3,
// friction 1..3, brake 1..3, slack]; slack: seconds a belt section has spent without tension, as on the other belt machines.
const N_ELASTIC: usize = 25;
// Rigid state: [h 1..3, h' 1..3, friction 1..3, brake 1..3].
const N_RIGID: usize = 12;
/// Loss powers per column: guide, motor shaft and brake, gearbox, belt; then the stops, and what the ripple gives off.
const N_LOSSES: usize = 14;

const SECTIONS: [&str; 6] = ["belt.1", "belt.2", "belt.3", "belt.4", "belt.5", "belt.6"];
const SECTION_KEYS: [&str; 6] = [
    "belt-section-1-1",
    "belt-section-1-2",
    "belt-section-2-1",
    "belt-section-2-2",
    "belt-section-3-1",
    "belt-section-3-2",
];
const CARRIAGES: [&str; 3] = ["carriage-1", "carriage-2", "carriage-3"];
const CONTACTS: [&str; 3] = ["carriage.1", "carriage.2", "carriage.3"];

/// What one moment of the rigid model gives per column: carriage acceleration, the torque into the gearbox (after the
/// rotor's own acceleration) and out of it at the pulley.
struct Rigid {
    acc: V3,
    into: V3,
    out: V3,
}

impl LinearDelta {
    /// The rigid model at a steady speed, h' = J^-1 p': per column its guide at the steady level under the load at rest
    /// (`load_scales`: at a steady speed the plate does not accelerate) with the gearbox's loss on it and on the weight
    /// -Q_g (`Gearbox::friction_at_rotor`), plus the motor shaft's friction (with the gearbox's drag) at i h' / r; the
    /// weight itself is the rigid feedforward's. The brake is released and the stops are not touched in a move.
    /// `guide` gives a guide's force from its number, contact, speed and load scale: `steady_friction`'s or, with the
    /// bristles' state, `planned_friction`'s.
    fn friction_torques(
        &self,
        pos: &[f64],
        vel: &[f64],
        mut guide: impl FnMut(usize, &Lugre, f64, f64) -> f64,
        out: &mut [f64],
    ) {
        let h = self.legs.inverse([pos[0], pos[1], pos[2]]).unwrap_or([f64::NAN; 3]);
        let (_, j) = self.pose(h);
        let v = inverse(&j).map_or([f64::NAN; 3], |inv| mul(&inv, [vel[0], vel[1], vel[2]]));
        let (r, ratio, scales, gravity) = (self.r, self.gearbox.ratio, self.load_scales(h), self.load(h, [0.0; 3]).2);
        for k in 0..3 {
            let force = guide(k, &self.friction[k], v[k], scales[k]);
            out[k] = self.shaft.torque(ratio * v[k] / r)
                + self.gears[k].friction_at_rotor(force * r, -gravity[k] * r, v[k] / r);
        }
    }

    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let column_radius = cfg.positive("geometry.column_radius_m")?;
        let plate_radius = cfg.non_negative("geometry.plate_radius_m")?;
        if plate_radius >= column_radius {
            return Err(ConfigError::Invalid("geometry.plate_radius_m".into()));
        }
        let l = cfg.positive("geometry.rod_m")?;
        let share = cfg.non_negative("mass.rod_carriage_share")?;
        if share > 1.0 {
            return Err(ConfigError::Invalid("mass.rod_carriage_share".into()));
        }
        let m_rod = cfg.non_negative("mass.rod_pair_kg")?;
        // Off where a config written before 24 December 2026 does not name it.
        let rods = cfg.get("effects.rod_inertia").is_ok() && cfg.bool("effects.rod_inertia")?;
        let (shares, m_coupled) = if rods { ([1.0 / 3.0; 2], m_rod / 6.0) } else { ([share, 1.0 - share], 0.0) };
        let (radius, top, bottom) =
            (cfg.positive("workspace.radius_m")?, cfg.f64("workspace.top_z_m")?, cfg.f64("workspace.bottom_z_m")?);
        if bottom >= top {
            return Err(ConfigError::Invalid("workspace.bottom_z_m".into()));
        }
        let max_tilt = cfg.positive("workspace.max_rod_angle_deg")?.to_radians();
        let r = cfg.positive("geometry.pulley_radius_m")?;
        let belt = Belt::from_config(cfg)?;
        let j_rotor = cfg.positive("motor.rotor_inertia_kgm2")? + cfg.non_negative("gearbox.inertia_at_input_kgm2")?;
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
        let incline = cfg.f64("geometry.column_incline_deg")?;
        if !(incline.abs() < 60.0) {
            return Err(ConfigError::Invalid("geometry.column_incline_deg".into()));
        }
        let incline = incline.to_radians();
        let rating = |key: &str| cfg.positive(&format!("ratings.{key}")).ok();
        let mut m = Self {
            legs: Legs::new(column_radius - plate_radius, l, incline),
            column_radius,
            plate_radius,
            rod_spacing: cfg.non_negative("geometry.rod_spacing_m")?,
            top_stop: cfg.f64("geometry.carriage_top_m")?,
            stroke: cfg.positive("geometry.stroke_m")?,
            stop_moved_at_full: sim_components::inject::law(cfg, "stop_moved_at_full_m")?,
            stop_moved: [0.0; 3],
            cut: [false; 6],
            elastic: cfg.bool("effects.belt_stretch")?,
            g: if cfg.bool("effects.gravity")? { G } else { 0.0 },
            m_c: cfg.positive("mass.carriage_kg")? + shares[0] * m_rod,
            m_plate: cfg.positive("mass.plate_kg")? + 3.0 * shares[1] * m_rod,
            m_rods: m_rod,
            rod_shares: shares,
            m_coupled,
            m_payload: if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 },
            payload_share: 1.0,
            brake_engaged: false,
            push: [0.0; 3],
            r,
            r_mat: belt.rest_length(r),
            span_min: cfg.positive("geometry.span_min_m")?,
            mat0: [0.0; 2],
            clamps: [sim_core::Loose { end: sim_core::LooseEnd::Clamp, ..Default::default() }; 6],
            belt_thermal: (0.0, 0.0),
            friction: [
                Lugre::from_config(cfg, "friction")?,
                Lugre::from_config(cfg, "friction")?,
                Lugre::from_config(cfg, "friction")?,
            ],
            shaft: ShaftFriction::from_config(cfg)?,
            ripple: Ripple::from_config(cfg)?,
            gearbox: Gearbox::from_config(cfg)?,
            gears: [Gearbox::from_config(cfg)?, Gearbox::from_config(cfg)?, Gearbox::from_config(cfg)?],
            thermal: match ThermalFeedback::from_config(cfg)? {
                Some(law) => Some((law, cfg.non_negative("friction.viscous_n_s_m")?)),
                None => None,
            },
            guide_max_load: rating("guide_max_load_n"),
            guide_rating: rating("guide_dynamic_load_rating_n"),
            joint_offset: [
                cfg.f64("geometry.rod_joint_along_m")?,
                cfg.f64("geometry.rod_joint_outward_m")?,
                cfg.f64("geometry.rod_joint_tangent_m")?,
            ],
            guide_moment_max: ["x", "y", "z"].map(|k| rating(&format!("guide_moment_{k}_nm"))),
            required_life: rating("required_life_h"),
            stops: HardStop::from_config(cfg)?,
            brake: HoldingBrake::from_config(cfg, j_rotor)?,
            j_rotor,
            j_pulley: cfg.positive("pulley.inertia_kgm2")?,
            belt,
            radius,
            top,
            max_tilt,
            max_condition: cfg.positive("workspace.max_condition_number")?,
            axes: [
                axis("x", "axis-x", -radius, radius)?,
                axis("y", "axis-y", -radius, radius)?,
                axis("z", "axis-z", bottom, top)?,
            ],
            motors: [
                MotorInfo { id: "1", key: "motor-column-1" },
                MotorInfo { id: "2", key: "motor-column-2" },
                MotorInfo { id: "3", key: "motor-column-3" },
            ],
            rest_slack: std::sync::OnceLock::new(),
            loose: None,
        };
        m.loose = m.breakable(cfg)?;
        let geo = m.geo(0.0);
        m.mat0 = geo.map(|g| m.belt.rest_length(g));
        m.gears.iter_mut().for_each(|g| g.loose.end = sim_core::LooseEnd::Pulley);
        // The whole belt runs at carriage speed, so all of its mass sits on the pulley.
        m.j_pulley += m.belt.mass_per_m * (geo[0] + geo[1] - 2.0 * m.belt.tooth_length) * r * r;
        // Each belt as a thermal part: a loop of length L (the sections' geometric length, as the mass above), width w,
        // heated by its damping loss. Resistance to the air R = 1 / (h A) over both sides, A = 2 w L, h = belt.convection_w_m2_k;
        // capacity C = (mass per metre) L cp, cp = belt.specific_heat_j_kg_k; time constant C R. A thin belt (3 mm,
        // polyurethane 0.2 W/(m K)) is at one temperature through its thickness: Biot h t / 2 k = 0.1.
        let length = geo[0] + geo[1] - 2.0 * m.belt.tooth_length;
        let width = cfg.positive("ratings.belt_width_mm")? * 1e-3;
        let mut conductance = cfg.positive("belt.convection_w_m2_k")? * 2.0 * width * length;
        // effects.belt_pulley_conduction: the belt also gives heat to its two pulleys through the half wrap (pi r) it lies
        // on each, from its middle through half its thickness, G = 2 pi r w k / (t / 2), in parallel with the air. The
        // pulleys sit in the axis's end housings and stay at the air's temperature; the contact's own resistance is left
        // out (a PU belt pressed on aluminium, some kW/(m^2 K) against k / (t / 2) = 133 W/(m^2 K)).
        if cfg.get("effects.belt_pulley_conduction").is_ok() && cfg.bool("effects.belt_pulley_conduction")? {
            let (thickness, k) = (cfg.positive("belt.thickness_m")?, cfg.positive("belt.thermal_conductivity_w_m_k")?);
            conductance += std::f64::consts::TAU * r * width * k / (0.5 * thickness);
        }
        let resistance = 1.0 / conductance;
        let capacity = cfg.positive("belt.mass_kg_m")? * length * cfg.positive("belt.specific_heat_j_kg_k")?;
        m.belt_thermal = (resistance, capacity * resistance);
        // (With the joints in the centre only a seized guide's friction gets there, which holds the carriage anyway.)
        if m.joint_offset != [0.0; 3] && m.friction_gain() >= 1.0 {
            let far = (0..3).fold(0, |a, i| if m.joint_offset[i].abs() > m.joint_offset[a].abs() { i } else { a });
            let key = ["along", "outward", "tangent"][far];
            return Err(ConfigError::Invalid(format!("geometry.rod_joint_{key}_m")));
        }
        Ok(m)
    }

    /// The most a guide's friction brings back of itself: friction brakes the carriages, that changes the rods' pull, the
    /// pull's force and moments load the guides (`guide_loads_of`), and the load gives friction (`scales_at`'s G', its
    /// spectral radius over the carriages' eight ways to go, at the breakaway level). From 1 on a carriage jams on its guide like a drawer pulled at its corner,
    /// and the friction has no value. Over the working range's centre and rim at its top and bottom, payload on.
    fn friction_gain(&self) -> f64 {
        // Small beside the weight, so that no rod's pull turns round.
        let (mut most, h_f) = (0f64, 1e-6);
        for (z, turn) in [self.axes[2].min, self.top].iter().flat_map(|z| (0..=12).map(move |turn| (*z, turn))) {
            let (sin, cos) = (turn as f64 * std::f64::consts::TAU / 12.0).sin_cos();
            let rho = if turn == 12 { 0.0 } else { self.radius };
            let p = [rho * cos, rho * sin, z];
            let Some(h) = self.legs.inverse(p).filter(|_| self.unreachable(&p, 0.0).is_none()) else { continue };
            let plate = self.plate_motion(h, [0.0; 3]);
            let mut mass = self.load_at(&plate).0;
            if !self.elastic {
                let rotor = self.gearbox.ratio.powi(2) * self.j_rotor;
                (0..3).for_each(|k| mass[k][k] += (rotor + self.j_pulley) / (self.r * self.r));
            }
            let Some(inv) = inverse(&mass) else { continue };
            let loads = self.guide_loads_of(h, plate.0);
            let scales = |force: V3| -> V3 {
                let carriages = mul(&inv, force);
                let loads = loads(mul(&plate.1, carriages), carriages);
                std::array::from_fn(|k| self.friction[k].load_scale(loads[k], 0.0))
            };
            let rest = scales([0.0; 3]);
            let ahead: M3 = std::array::from_fn(|c| {
                let level = if self.friction[c].on { self.friction[c].stiction } else { 0.0 };
                scales(std::array::from_fn(|k| if k == c { -h_f * level } else { 0.0 }))
            });
            for ways in 0..8 {
                let way = |c: usize| if ways >> c & 1 == 1 { -1.0 } else { 1.0 };
                // The spectral radius, |G'^64|^(1/64).
                let mut g: M3 =
                    std::array::from_fn(|k| std::array::from_fn(|c| way(c) * (ahead[c][k] - rest[k]) / h_f));
                for _ in 0..6 {
                    g = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|l| g[i][l] * g[l][j]).sum()));
                }
                most = most.max(g.iter().flatten().fold(0.0, |a: f64, x| a.max(x.abs())).powf(1.0 / 64.0));
            }
        }
        most
    }

    /// How far the tool can be from where the motors' angles put it at rest anywhere in the working range, payload on or
    /// off: the belt stretched by the weight it holds and the coupling or gearbox twisted (with half its backlash), as
    /// `equilibrium` sets them up, through the forward kinematics; over 5 radii, 12 directions and 5 heights. Plus a
    /// tenth for what the grid steps over; at least the default 0.1 mm.
    fn rest_sag(&mut self) -> f64 {
        let mut most = 0f64;
        let (bottom, top) = (self.axes[2].min, self.top);
        for attached in [true, false] {
            self.payload_share = if attached { 1.0 } else { 0.0 };
            for ring in 0..=4 {
                let rho = self.radius * ring as f64 / 4.0;
                for turn in 0..12 {
                    let (sin, cos) = (turn as f64 * std::f64::consts::TAU / 12.0).sin_cos();
                    for k in 0..=4 {
                        let p = [rho * cos, rho * sin, bottom + (top - bottom) * k as f64 / 4.0];
                        if self.unreachable(&p, 0.0).is_some() {
                            continue;
                        }
                        let (mut state, mut torque, mut motors, mut speed, mut tool) =
                            (Vec::new(), [0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]);
                        self.equilibrium(&p, &mut state, &mut torque);
                        self.motor_state(&state, &mut motors, &mut speed);
                        self.forward(&motors, &mut tool);
                        most = most.max(norm(sub(tool, p)));
                    }
                }
            }
        }
        self.payload_share = 1.0;
        (1.1 * most).max(1e-4)
    }

    pub fn legs(&self) -> &Legs {
        &self.legs
    }

    /// The point mass at the plate.
    pub fn m_nt(&self) -> f64 {
        self.m_plate + self.payload_share * self.m_payload
    }

    /// A carriage with its share of the rods.
    pub fn m_carriage(&self) -> f64 {
        self.m_c
    }

    /// What weighs on a carriage and on the plate: half of each rod pair at each, whatever share their inertia is split by.
    pub fn weights(&self) -> [f64; 2] {
        let beyond = self.rod_shares.map(|share| (0.5 - share) * self.m_rods);
        [self.m_c + beyond[0], self.m_nt() + 3.0 * beyond[1]]
    }

    /// The force the rods hold the plate with while it accelerates at `acc` and the carriages at `carriages` along their
    /// columns, the rods' inertia at the plate included.
    fn plate_force(&self, acc: V3, carriages: V3) -> V3 {
        let (m, weight) = (self.m_nt(), self.weights()[1] * self.g);
        std::array::from_fn(|i| {
            let coupled: f64 = (0..3).map(|k| self.legs.dir[k][i] * carriages[k]).sum();
            m * acc[i] + self.m_coupled * coupled + if i == 2 { weight } else { 0.0 }
        })
    }

    fn h_min(&self) -> f64 {
        self.top_stop - self.stroke
    }

    /// Geometric length of a column's two belt sections at x. Each ends at the motor pulley once, where the teeth in mesh
    /// count as more belt (`Belt::tooth_length`).
    fn geo(&self, x: f64) -> [f64; 2] {
        let (s, teeth) = (self.span_min, self.belt.tooth_length);
        [s + self.stroke - x + teeth, 3.0 * s + self.stroke + x + teeth]
    }

    /// Column k's two sections in the elastic state `s`.
    fn sections(&self, s: &[f64], k: usize) -> [SectionForce; 2] {
        let (geo, fed) = (self.geo(s[k] - self.h_min()), self.r_mat * s[3 + k]);
        let rate = self.r_mat * s[12 + k];
        let (held, sign) = (self.held(k), [-1.0, 1.0]);
        // A torn section pulls on nothing.
        std::array::from_fn(|i| {
            if self.cut[2 * k + i] {
                return SectionForce::default();
            }
            let (mat, limit) = (held[i] + sign[i] * fed, self.clamps[2 * k + i].limit);
            self.belt.section_held(geo[i], mat, sign[i] * s[9 + k], sign[i] * rate, limit)
        })
    }

    /// `mat0` of column `k` with the belt that has slid out of the clamps into each section.
    fn held(&self, k: usize) -> [f64; 2] {
        std::array::from_fn(|i| self.mat0[i] + self.clamps[2 * k + i].slipped)
    }

    fn heights(&self, s: &[f64]) -> (V3, V3) {
        let at = if self.elastic { 9 } else { 3 };
        ([s[0], s[1], s[2]], [s[at], s[at + 1], s[at + 2]])
    }

    fn frictions(&self, s: &[f64]) -> V3 {
        let at = if self.elastic { 18 } else { 6 };
        [s[at], s[at + 1], s[at + 2]]
    }

    fn brakes(&self, s: &[f64]) -> V3 {
        let at = if self.elastic { 21 } else { 9 };
        [s[at], s[at + 1], s[at + 2]]
    }

    /// Rotor angles and speeds of a state.
    fn rotors(&self, s: &[f64]) -> (V3, V3) {
        if self.elastic {
            ([s[6], s[7], s[8]], [s[15], s[16], s[17]])
        } else {
            let k = self.gearbox.ratio / self.r;
            (std::array::from_fn(|i| k * (s[i] - self.h_min())), std::array::from_fn(|i| k * s[3 + i]))
        }
    }

    /// Where the plate is and the Jacobian there, for carriage heights; NaN where the legs cannot be assembled.
    fn pose(&self, h: V3) -> (V3, M3) {
        self.legs
            .forward(h)
            .and_then(|p| Some((p, self.legs.jacobian(h, p)?)))
            .unwrap_or(([f64::NAN; 3], [[f64::NAN; 3]; 3]))
    }

    /// The plate's place, the Jacobian J and the plate's acceleration with none of the carriages', J_x^-1 w, at carriage
    /// heights h and speeds v; NaN where the legs cannot be assembled.
    fn plate_motion(&self, h: V3, v: V3) -> (V3, M3, V3) {
        let (p, j) = self.pose(h);
        (p, j, self.legs.velocity_term(h, p, v, mul(&j, v)).unwrap_or([f64::NAN; 3]))
    }

    /// The load's mass matrix M (carriages and plate), the velocity term m_nt J^T J_x^-1 w and the generalised gravity
    /// Q_g at carriage heights h and speeds v.
    fn load(&self, h: V3, v: V3) -> (M3, V3, V3) {
        self.load_at(&self.plate_motion(h, v))
    }

    /// `load` with the plate known (`plate_motion`). The rods' coupling m_c v_c . v_p adds m_c (D^T J + J^T D) to M and
    /// m_c D^T J_x^-1 w to the velocity term, D's columns the columns' directions.
    fn load_at(&self, (_, j, bend): &(V3, M3, V3)) -> (M3, V3, V3) {
        let jt = transpose(j);
        let (m, mc, d) = (self.m_nt(), self.m_coupled, &self.legs.dir);
        let mass: M3 = std::array::from_fn(|r| {
            std::array::from_fn(|c| {
                m * dot(jt[r], jt[c]) + mc * (dot(d[r], jt[c]) + dot(jt[r], d[c])) + if r == c { self.m_c } else { 0.0 }
            })
        });
        let velocity = std::array::from_fn(|r| m * dot(jt[r], *bend) + mc * dot(d[r], *bend));
        let [at_carriage, at_plate] = self.weights();
        // The carriage's weight along its column (cos alpha); the guide takes the rest.
        let gravity: V3 = std::array::from_fn(|k| -self.g * at_carriage * d[k][2] - at_plate * self.g * j[2][k]);
        (mass, velocity, gravity)
    }

    /// Each guide's equivalent load (`guide_loads_at`) and its moments Mx, My, Mz in N m, with the plate at p (the pose of
    /// h), or loose.
    fn guide_loads_now(&self, s: &[f64], p: V3, acc: V3, carriages: V3) -> [(f64, V3); 3] {
        match self.loose_pose(s) {
            Some(pose) => self.loose_guide_loads(s, &pose),
            None => self.guide_loads_at(self.heights(s).0, p, acc, carriages),
        }
    }

    /// Each guide's equivalent load while the plate accelerates at `acc` and the carriages at `carriages`: what the rods' pull
    /// (`Legs::rod_force`), less what the coupling of the rods' inertia takes of it, m_c acc, and the carriage's weight have at
    /// right angles to the column, F, plus the moments of the pull about the guide's centre.
    /// The carriage moves along its column only, so its own acceleration loads the belt, not the guide; the plate's
    /// reaches the guide through the rods.
    /// The joints stand at `joint_offset` = (a, b, c) along the column d, outward e_r and tangentially e_t from the
    /// centre, so the pull f gives M = o x f, with Mx = M.d, My = M.e_t, Mz = M.e_r (Festo's axes). The
    /// catalogue's rows state the combination F / F_max + Mx / Mx_max + My / My_max + Mz / Mz_max <= 1 (F_max
    /// `ratings.guide_max_load_n`), so the equivalent load is P = F + F_max sum |M_i| / M_i,max over the moments with a
    /// rating, which is also the friction's load. The weight acts at the centre and gives no moment.
    /// With the moments, the plate at p (the pose of h).
    fn guide_loads_at(&self, h: V3, p: V3, acc: V3, carriages: V3) -> [(f64, V3); 3] {
        let needed = self.plate_force(acc, carriages).map(|f| -f);
        let pull = self.legs.rod_force(h, p, needed).unwrap_or([f64::NAN; 3]);
        let weight = self.weights()[0] * self.g;
        std::array::from_fn(|k| {
            let (u, d) = (sub(p, self.legs.joint(k, h[k])), self.legs.dir[k]);
            let rod: V3 = std::array::from_fn(|i| pull[k] * u[i] - self.m_coupled * acc[i]);
            let f = [rod[0], rod[1], rod[2] - weight];
            let along = dot(f, d);
            let across = norm([f[0] - along * d[0], f[1] - along * d[1], f[2] - along * d[2]]);
            let (extra, moments) = self.joint_moments(k, rod);
            (across + extra, moments)
        })
    }

    /// `guide_loads_at` without the moments at one place of the plate, for many accelerations of it and the carriages: there the
    /// rods' pull is pull = -J_x^-T `plate_force`, and guide k's load |pull_k a_k - m_c acc_across + b| and what the pull adds by its
    /// moments (`joint_moments`), with a_k the rod vector across the column and b the carriage's weight across it.
    fn guide_loads_of(&self, h: V3, p: V3) -> impl Fn(V3, V3) -> V3 + '_ {
        let (rods, _) = self.legs.constraint(h, p);
        let inv = inverse(&rods).unwrap_or([[f64::NAN; 3]; 3]);
        let across = |x: V3, d: V3| -> V3 {
            let along = dot(x, d);
            std::array::from_fn(|i| x[i] - along * d[i])
        };
        let guide = std::array::from_fn::<_, 3, _>(|k| {
            let d = self.legs.dir[k];
            (across(rods[k], d), across([0.0, 0.0, -self.weights()[0] * self.g], d))
        });
        move |acc, carriages| {
            let force = self.plate_force(acc, carriages);
            std::array::from_fn(|k| {
                let ((a, b), mc) = (guide[k], self.m_coupled);
                let pull = -(inv[0][k] * force[0] + inv[1][k] * force[1] + inv[2][k] * force[2]);
                let coupled = if mc > 0.0 { across(acc, self.legs.dir[k]).map(|x| mc * x) } else { [0.0; 3] };
                let extra = self.joint_moments(k, std::array::from_fn(|i| pull * rods[k][i] - mc * acc[i])).0;
                norm(std::array::from_fn(|i| pull * a[i] - coupled[i] + b[i])) + extra
            })
        }
    }

    /// The moments Mx, My, Mz of the pull of column k's rod pair on its joint about the guide's centre, and the load they add to
    /// the equivalent load (`guide_loads_at`).
    fn joint_moments(&self, k: usize, pull: V3) -> (f64, V3) {
        if self.joint_offset == [0.0; 3] {
            return (0.0, [0.0; 3]);
        }
        let d = self.legs.dir[k];
        let (c, s) = self.legs.azimuth[k];
        let e_t = [-s, c, 0.0];
        let e_r = cross(e_t, d);
        let [a, b, t] = self.joint_offset;
        let o = std::array::from_fn(|i| a * d[i] + b * e_r[i] + t * e_t[i]);
        let m = cross(o, pull);
        let moments = [dot(m, d), dot(m, e_t), dot(m, e_r)];
        let reference = self.guide_max_load.unwrap_or(0.0);
        let extra: f64 = (0..3).filter_map(|i| self.guide_moment_max[i].map(|r| moments[i].abs() / r)).sum();
        (reference * extra, moments)
    }

    /// The plate's acceleration p'' = J h'' + J_x^-1 w for the carriages' acceleration.
    fn plate_acceleration(&self, s: &[f64], carriage_acc: V3) -> V3 {
        if let Some(pose) = self.loose_pose(s) {
            let (mass, f) = self.loose_system(s, &pose);
            let q = sim_components::loose::followed(mass, f, carriage_acc);
            return [q[3], q[4], q[5]];
        }
        let (h, v) = self.heights(s);
        let (_, j, bend) = self.plate_motion(h, v);
        let along = mul(&j, carriage_acc);
        std::array::from_fn(|i| along[i] + bend[i])
    }

    /// The friction levels' factor per guide at rest: they are given for a guide under its preload alone.
    fn load_scales(&self, h: V3) -> V3 {
        let loads = self.guide_loads_of(h, self.pose(h).0)([0.0; 3], [0.0; 3]);
        std::array::from_fn(|k| self.friction[k].load_scale(loads[k], 0.0))
    }

    /// The friction's load factors under the load the guides carry while moving. That load holds the plate's
    /// acceleration, which the friction itself changes, so the factors x are taken at their fixed point x = G(x)
    /// (`mech::settled_loss`): G takes the factors to the friction (`guide_friction`), the acceleration, the guides' load
    /// of that acceleration and the factors of that load, from the factors at rest. The friction is linear in the factor
    /// with its bristles' force, so G' is that force over the preload and the load's share of it: 0.012 to 0.015 at
    /// 0.2 m/s (`the_frictions_load_factor_is_the_fixed_point_with_the_acceleration`), and the rounds settle in about
    /// eight. Elastic, only the friction in the carriages' balance changes from round to round (`elastic_balance`);
    /// rigid, the gearboxes' losses with it, so each round solves the rigid model anew. Without load-dependent friction
    /// (or friction) the factors at rest.
    fn scales_at(&self, s: &[f64], torque: &[f64]) -> V3 {
        self.settled(s, torque).0
    }

    /// `scales_at`, and the elastic model's balance where it was worked out for them (`elastic_balance`), which the
    /// derivatives go on with.
    fn settled(&self, s: &[f64], torque: &[f64]) -> (V3, Option<Balance>) {
        let (h, v) = self.heights(s);
        if let Some(pose) = self.loose_pose(s) {
            // The rods' pull is known from where the plate is, not from what it does next.
            let loads = self.loose_guide_loads(s, &pose);
            return (std::array::from_fn(|k| self.friction[k].load_scale(loads[k].0, 0.0)), None);
        }
        let plate = self.plate_motion(h, v);
        let balance = self.elastic.then(|| self.elastic_balance(s, self.load_at(&plate)));
        let ((p, j, bend), frictions) = (&plate, self.frictions(s));
        let loads = self.guide_loads_of(h, *p);
        let scales_of = |acc: V3, carriages: V3| {
            let loads = loads(acc, carriages);
            std::array::from_fn(|k| self.friction[k].load_scale(loads[k], 0.0))
        };
        // The levels are given for a guide under its preload alone: at rest it carries its share of the weight too.
        let rest = scales_of([0.0; 3], [0.0; 3]);
        if self.friction.iter().all(|f| !(f.on && f.load_dependent)) {
            return (rest, balance);
        }
        // The friction is linear in the factor: at 0 its viscous part, and the bristles' for each unit.
        let friction: [[f64; 2]; 3] = std::array::from_fn(|k| {
            let at = |scale| self.guide_friction(k, v[k], frictions[k], scale).0;
            let viscous = at(0.0);
            [viscous, at(1.0) - viscous]
        });
        let scales = sim_components::mech::settled_loss(rest, |scales| {
            let acc = match &balance {
                Some((inv, base, _)) => {
                    mul(inv, std::array::from_fn(|k| base[k] - (friction[k][0] + scales[k] * friction[k][1])))
                }
                None => self.rigid_solve_with(s, torque, *scales).acc,
            };
            let along = mul(j, acc);
            scales_of(std::array::from_fn(|i| along[i] + bend[i]), acc)
        });
        (scales, balance)
    }

    /// Guide k's friction force (opposing a positive speed) and its bristles' rate at speed v, bristle deflection s and
    /// load factor `scale`: LuGre with the load scaling the bristles' stiffness and damping together with the levels,
    /// F = scale (sigma_0 s + sigma_1 s') + b v, s' = v - sigma_0 |v| s / g(v) of the levels without load (`Lugre::eval`
    /// at factor 1). Steady it slides at scale g(v) + b v, as with the load in the levels alone; but the deflection no
    /// longer grows with the load, so a load that changes faster than the bristles settle does not reach the force
    /// through sigma_1 s'. With the load in the levels alone a change of the factor gave sigma_1 |v| s' at once,
    /// 1500 N s/m x 0.65 m/s = 975 N per unit of factor against the 15.7 N level, and the factor's fixed point with the
    /// acceleration (`scales_at`) had a loop gain of +0.95 on the default cycle (pulley torque 8.4 N m of 5).
    fn guide_friction(&self, k: usize, v: f64, s: f64, scale: f64) -> (f64, f64) {
        let f = &self.friction[k];
        if !f.on {
            return (0.0, 0.0);
        }
        let (force, rate) = f.eval(v, s, 1.0);
        (scale * (force - f.viscous * v) + f.viscous * v, rate)
    }

    /// The elastic model's carriage balance but for the guides' friction: the inverse of the mass matrix and per carriage
    /// what acts on it besides the friction (the belt's two sections, gravity, the speed term, the stops), M h'' = base
    /// - friction, with the load's M, velocity term and gravity (`load_now`); and the sections.
    fn elastic_balance(&self, s: &[f64], (mass, velocity, gravity): (M3, V3, V3)) -> Balance {
        let (h, v) = self.heights(s);
        let sections: [[SectionForce; 2]; 3] = std::array::from_fn(|k| self.sections(s, k));
        let push = self.pushed(s);
        let base = std::array::from_fn(|k| {
            sections[k][0].tension - sections[k][1].tension + gravity[k] - velocity[k]
                + self.stop_force(k, h[k], v[k])
                + push[k]
        });
        (inverse(&mass).unwrap_or([[f64::NAN; 3]; 3]), base, sections)
    }

    /// The push at the tool on each carriage: its virtual power per unit of each carriage's speed, through the
    /// platform's Jacobian (`sim_core::tool_force_on_rates`); zero without a push.
    fn pushed(&self, s: &[f64]) -> V3 {
        if self.loose_pose(s).is_some() {
            // On the plate itself (`loose_system`).
            return [0.0; 3];
        }
        let rates = if self.elastic { 9..12 } else { 3..6 };
        sim_core::tool_force_on_rates(self, s, &self.push, rates).map_or([0.0; 3], |q| [q[0], q[1], q[2]])
    }

    /// Force of the stops on carriage k.
    fn stop_force(&self, k: usize, h: f64, v: f64) -> f64 {
        self.stops.force(h - self.h_min(), v, self.stroke - self.stop_moved[k])
    }

    /// The rigid model's moment. The gearbox loses torque only on what it transmits (the motor's less what accelerates
    /// the rotor itself); the second pass takes the acceleration of the first for that, as on the one-axis machine.
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> Rigid {
        self.rigid_solve_with(s, torque, self.scales_at(s, torque))
    }

    /// `rigid_solve` with the friction's load factors given (`scales_at` solves them with it).
    fn rigid_solve_with(&self, s: &[f64], torque: &[f64], scales: V3) -> Rigid {
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let (h, v) = self.heights(s);
        let (rotor, speed) = self.rotors(s);
        let (brakes, frictions) = (self.brakes(s), self.frictions(s));
        let (mass, velocity, gravity) = self.load_now(s);
        // Belt force the motor would give with a loss-free gearbox and a massless rotor; a brake holds the rotor.
        let drive: V3 = std::array::from_fn(|k| {
            ratio
                * (self.ripple.apply(torque[k], rotor[k])
                    - self.shaft.torque(speed[k])
                    - self.brake.torque(self.brake_engaged, speed[k], brakes[k]).0)
                / r
        });
        let push = self.pushed(s);
        let rest: V3 = std::array::from_fn(|k| {
            gravity[k] - velocity[k] - self.guide_friction(k, v[k], frictions[k], scales[k]).0
                + self.stop_force(k, h[k], v[k])
                + push[k]
        });
        let rotor_mass = ratio * ratio * self.j_rotor / (r * r);
        let solve = |loss: V3| -> V3 {
            let m: M3 = std::array::from_fn(|i| {
                std::array::from_fn(|c| {
                    mass[i][c] + if i == c { self.j_pulley / (r * r) + loss[i] * rotor_mass } else { 0.0 }
                })
            });
            inverse(&m).map_or([f64::NAN; 3], |inv| mul(&inv, std::array::from_fn(|k| loss[k] * drive[k] + rest[k])))
        };
        // The loss factors of the torques going in, at their fixed point (`mech::settled_loss`).
        let loss = sim_components::mech::settled_loss([1.0; 3], |loss| {
            let acc = solve(*loss);
            std::array::from_fn(|k| self.gears[k].loss_factor((drive[k] - rotor_mass * acc[k]) * r, v[k] / r))
        });
        let acc = solve(loss);
        let into: V3 = std::array::from_fn(|k| (drive[k] - rotor_mass * acc[k]) * r);
        Rigid { acc, into, out: std::array::from_fn(|k| loss[k] * into[k]) }
    }

    /// The carriages' acceleration in either model.
    fn carriage_acceleration(&self, s: &[f64], torque: &[f64]) -> V3 {
        self.carriage_acceleration_with(s, torque, self.scales_at(s, torque))
    }

    /// `derivatives` with the friction's load factors given (`settled`).
    fn derivatives_with(&self, s: &[f64], torque: &[f64], (scales, balance): (V3, Option<Balance>), out: &mut [f64]) {
        let v = self.heights(s).1;
        let (_, speed) = self.rotors(s);
        let (brakes, frictions) = (self.brakes(s), self.frictions(s));
        if !self.elastic {
            let acc = self.rigid_solve_with(s, torque, scales).acc;
            out[..3].copy_from_slice(&v);
            out[3..6].copy_from_slice(&acc);
            for k in 0..3 {
                out[6 + k] = self.guide_friction(k, v[k], frictions[k], scales[k]).1;
                out[9 + k] = self.brake.torque(self.brake_engaged, speed[k], brakes[k]).1;
            }
            return;
        }
        let (inv, base, sections) = balance.unwrap_or_else(|| self.elastic_balance(s, self.load_now(s)));
        let mut rhs = [0.0; 3];
        out[24] = 0.0;
        for (k, sec) in sections.iter().enumerate() {
            if sec.iter().any(|f| f.tension <= 0.0) {
                out[24] = 1.0;
            }
            let (ff, ds) = self.guide_friction(k, v[k], frictions[k], scales[k]);
            rhs[k] = base[k] - ff;
            let gear = self.gears[k].torque(s[6 + k], s[15 + k], s[3 + k], s[12 + k]);
            let (brake, brake_rate) = self.brake.torque(self.brake_engaged, s[15 + k], brakes[k]);
            out[3 + k] = s[12 + k];
            out[6 + k] = s[15 + k];
            out[12 + k] = (gear.output + self.r_mat * (sec[1].material - sec[0].material)) / self.j_pulley;
            out[15 + k] = (self.ripple.apply(torque[k], s[6 + k]) - gear.rotor - self.shaft.torque(s[15 + k]) - brake)
                / self.j_rotor;
            out[18 + k] = ds;
            out[21 + k] = brake_rate;
        }
        out[..3].copy_from_slice(&v);
        out[9..12].copy_from_slice(&mul(&inv, rhs));
    }

    /// The carriages' acceleration at the given friction load factors.
    fn carriage_acceleration_with(&self, s: &[f64], torque: &[f64], scales: V3) -> V3 {
        if self.elastic {
            let mut d = [0.0; N_ELASTIC];
            self.derivatives_with(s, torque, (scales, None), &mut d);
            [d[9], d[10], d[11]]
        } else {
            self.rigid_solve_with(s, torque, scales).acc
        }
    }

    /// The torque each coupling or gearbox passes to its pulley.
    fn gear_output(&self, s: &[f64], torque: &[f64]) -> V3 {
        if self.elastic {
            std::array::from_fn(|k| self.gears[k].torque(s[6 + k], s[15 + k], s[3 + k], s[12 + k]).output)
        } else {
            self.rigid_solve(s, torque).out
        }
    }

    /// Each section's tension; in the rigid model the pretension.
    fn tensions(&self, s: &[f64]) -> [f64; 6] {
        std::array::from_fn(
            |i| if self.elastic { self.sections(s, i / 2)[i % 2].tension } else { self.belt.pretension },
        )
    }

    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        let (h, v) = self.heights(s);
        let [mut kinetic, potential, mut elastic] = match self.loose_pose(s) {
            Some(pose) => self.loose_energy(s, &pose).0,
            None => {
                let (mass, ..) = self.load(h, v);
                let (p, _) = self.pose(h);
                // The joints stand at h cos alpha.
                let [at_carriage, at_plate] = self.weights();
                let height = at_plate * p[2] + at_carriage * dot(h, self.legs.dir.map(|d| d[2]));
                [0.5 * dot(v, mul(&mass, v)), self.g * height, 0.0]
            }
        };
        elastic +=
            (0..3).map(|k| self.stops.energy(h[k] - self.h_min(), self.stroke - self.stop_moved[k])).sum::<f64>();
        if self.elastic {
            for k in 0..3 {
                kinetic += 0.5 * (self.j_pulley * s[12 + k] * s[12 + k] + self.j_rotor * s[15 + k] * s[15 + k]);
                let (geo, fed) = (self.geo(h[k] - self.h_min()), self.r_mat * s[3 + k]);
                let held = [self.held(k)[0] - fed, self.held(k)[1] + fed];
                let belt = |i: usize| if self.cut[2 * k + i] { 0.0 } else { self.belt.energy(geo[i], held[i]) };
                elastic += belt(0) + belt(1) + self.gears[k].energy(s[6 + k], s[3 + k]);
            }
        } else {
            let (r, ratio) = (self.r, self.gearbox.ratio);
            kinetic += 0.5 * (self.j_pulley + ratio * ratio * self.j_rotor) / (r * r) * dot(v, v);
        }
        [kinetic, potential, elastic]
    }

    /// The loss powers in the order of `effect_infos`, and per column the gearbox loss as a torque at the rotor and the
    /// brake torque.
    fn losses(&self, s: &[f64], torque: &[f64]) -> ([f64; N_LOSSES], V3, V3) {
        let (h, v) = self.heights(s);
        let (rotor, speed) = self.rotors(s);
        let (brakes, frictions, scales) = (self.brakes(s), self.frictions(s), self.scales_at(s, torque));
        let rigid = (!self.elastic).then(|| self.rigid_solve(s, torque));
        let (mut powers, mut gear_at_rotor, mut held) = ([0.0; N_LOSSES], [0.0; 3], [0.0; 3]);
        let ratio = self.gearbox.ratio;
        for k in 0..3 {
            held[k] = self.brake.torque(self.brake_engaged, speed[k], brakes[k]).0;
            let guide = self.guide_friction(k, v[k], frictions[k], scales[k]).0 * v[k];
            let (gear, belt) = match &rigid {
                Some(m) => {
                    gear_at_rotor[k] = (m.into[k] - m.out[k]) / ratio;
                    (gear_at_rotor[k] * speed[k], 0.0)
                }
                None => {
                    let g = self.gears[k].torque(s[6 + k], s[15 + k], s[3 + k], s[12 + k]);
                    gear_at_rotor[k] = g.rotor - g.output / ratio;
                    let (geo, fed, rate) =
                        (self.geo(h[k] - self.h_min()), self.r_mat * s[3 + k], self.r_mat * s[12 + k]);
                    let (held, sign) = (self.held(k), [-1.0, 1.0]);
                    let loss = |i: usize| {
                        let (mat, limit) = (held[i] + sign[i] * fed, self.clamps[2 * k + i].limit);
                        self.belt.loss_power_held(geo[i], mat, sign[i] * v[k], sign[i] * rate, limit)
                    };
                    let belt = (0..2).filter(|&i| !self.cut[2 * k + i]).map(loss).sum();
                    (self.gears[k].loss_power(s[6 + k], s[15 + k], s[3 + k], s[12 + k]), belt)
                }
            };
            powers[4 * k..4 * k + 4].copy_from_slice(&[
                guide,
                // The gearbox's drag acts on the rotor but is the gearbox's loss.
                (self.shaft.torque(speed[k]) + held[k]) * speed[k] - self.shaft.drag_power(speed[k]),
                gear + self.shaft.drag_power(speed[k]),
                belt,
            ]);
            powers[12] += self.stops.loss_power(h[k] - self.h_min(), v[k], self.stroke - self.stop_moved[k]);
            powers[13] += (torque[k] - self.ripple.apply(torque[k], rotor[k])) * speed[k];
        }
        // A loose plate's rods take theirs into the row of what is given off otherwise.
        powers[13] += self.loose_pose(s).map_or(0.0, |pose| self.loose_energy(s, &pose).1);
        (powers, gear_at_rotor, held)
    }

    /// Whether a pose is within the working range (cylinder from bottom to top), widened by `slack`.
    fn in_envelope(&self, p: &[f64], slack: f64) -> bool {
        p[0].hypot(p[1]) <= self.radius + slack && p[2] <= self.top + slack && p[2] >= self.axes[2].min - slack
    }

    /// The torque breakdown, loss powers, energies, friction signals and belt stretch of the effect views.
    fn view_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let (h, v) = self.heights(s);
        let (_, speed) = self.rotors(s);
        let (mass, velocity, gravity) = self.load_now(s);
        let acc = self.carriage_acceleration(s, torque);
        let moving = mul(&mass, acc);
        let (powers, gear_at_rotor, held) = self.losses(s, torque);
        let (frictions, scales) = (self.frictions(s), self.scales_at(s, torque));
        // The transpose r / i takes a force at the carriage to the motor; pulley and rotor counted as a rigid machine
        // would turn them.
        let inertia = (self.j_pulley + ratio * ratio * self.j_rotor) / (r * r);
        for k in 0..3 {
            let parts = [
                r / ratio * (moving[k] + velocity[k] + inertia * acc[k]),
                -r / ratio * gravity[k],
                self.shaft.torque(speed[k])
                    + held[k]
                    + gear_at_rotor[k]
                    + r / ratio * self.guide_friction(k, v[k], frictions[k], scales[k]).0,
            ];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(powers);
        out.extend(self.energy_parts(s));
        for k in 0..3 {
            out.push(v[k]);
            // `guide_friction`'s parts: the bristles' at no load times the factor, the viscous as it is.
            let [coulomb, viscous, stiction] = self.friction[k].split(v[k], frictions[k], 1.0);
            out.extend([scales[k] * coulomb, viscous, scales[k] * stiction]);
            out.push(scales[k]);
        }
        // Stretch per section: its length less its unstretched belt; in the rigid model that of pretension.
        for i in 0..6 {
            let (k, side) = (i / 2, i % 2);
            let geo = self.geo(h[k] - self.h_min())[side];
            let mat = if self.elastic {
                self.held(k)[side] + if side == 0 { -1.0 } else { 1.0 } * self.r_mat * s[3 + k]
            } else {
                self.belt.rest_length(geo)
            };
            out.push(geo - mat);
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
            let gear =
                if self.gearbox.is_coupling() { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" };
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}guide_{}", motor.id),
                CARRIAGES[k],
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
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}belt_{}", motor.id),
                CARRIAGES[k],
                "quantity-damping-power",
                "W",
            ));
        }
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}hard_stops"), "group-hard_stop", "quantity-damping-power", "W"));
        out.push(SignalInfo::new(format!("{LOSS_PREFIX}other"), "loss-other", "quantity-power-given-off", "W"));
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        for (k, contact) in CONTACTS.iter().enumerate() {
            for part in FRICTION_SIGNALS {
                let unit = match part {
                    "speed" => "m/s",
                    "load_scale" => "",
                    _ => "N",
                };
                out.push(SignalInfo::new(
                    format!("{contact}.friction_{part}"),
                    CARRIAGES[k],
                    &format!("quantity-friction-{}", part.replace('_', "-")),
                    unit,
                ));
            }
        }
        out.extend(
            SECTIONS
                .iter()
                .zip(SECTION_KEYS)
                .map(|(id, key)| SignalInfo::new(format!("{id}.stretch"), key, "quantity-section-stretch", "m")),
        );
    }

    /// Column k as drawn: the foot of its joints' line and its frame, x inwards, y against the tangent, z up along it.
    fn column_frame(&self, k: usize) -> (V3, M3) {
        let ((c, sin), z) = (self.legs.azimuth[k], self.legs.dir[k]);
        let y = [sin, -c, 0.0];
        ([self.column_radius * c, self.column_radius * sin, 0.0], transpose(&[cross(y, z), y, z]))
    }

    /// The plate at `p` and the payload under it, as `scene` draws them.
    fn on_plate(&self, p: V3) -> Vec<Part> {
        let size = 2.4 * self.plate_radius.max(0.03);
        let mut parts = vec![Part::new("plate", Shape::Box { size: [size, size, 0.03] }, p, [0.55, 0.55, 0.6])];
        if self.payload_share > 0.0 && self.m_payload > 0.0 {
            let load = Shape::Box { size: [0.1, 0.1, 0.08] };
            let load = Part::new("payload", load, [p[0], p[1], p[2] - 0.06], [0.2, 0.7, 0.3]);
            sim_core::draw::gripper(&mut parts, [p[0], p[1], p[2] - 0.015], &load, 0.04);
            parts.push(load);
        }
        parts
    }
}

/// How thick a rod is drawn, m.
const ROD_WIDTH: f64 = 0.012;
/// The pieces a column's belt is drawn with: three straight runs and the arcs round its two pulleys.
const BELT_PIECES: usize = 2 * sim_core::draw::ARC + 3;

/// The share of a guide's life used per hour at the carriage's speed `v` (m/s) under `load` (N): the catalogue's L10 =
/// (C / P)^3 50 km of travel, C the dynamic load rating `rating`.
fn guide_damage_rate(v: f64, load: f64, rating: f64) -> f64 {
    3600.0 * v.abs() * (load / rating).powi(3) / 50e3
}

impl Machine for LinearDelta {
    fn own_legs(&self) -> bool {
        true
    }
    /// The column's and the plate's radius and the columns' incline place the joints in the plane of column and axis: the
    /// carriage's joint can be off across it, the plate's across it and in height, and the column lean out of it.
    fn leg_lines(&self, tool: &[f64]) -> Vec<sim_core::Leg> {
        let p = [tool[0], tool[1], tool[2]];
        let Some(h) = self.legs.inverse(p) else { return Vec::new() };
        let leg = |i: usize| {
            let (d, (c, s)) = (self.legs.dir[i], self.legs.azimuth[i]);
            let across = [-s, c, 0.0];
            let square =
                std::array::from_fn(|k| across[(k + 1) % 3] * d[(k + 2) % 3] - across[(k + 2) % 3] * d[(k + 1) % 3]);
            sim_core::Leg {
                motor: i,
                top: self.legs.joint(i, h[i]),
                foot: p,
                top_off: vec![across],
                foot_off: vec![across, [0.0, 0.0, 1.0]],
                pivot: self.legs.joint(i, 0.0),
                leans: vec![square],
            }
        };
        (0..3).map(leg).collect()
    }
    /// The plate (with the payload) at the tool, the carriages on their columns, moving along them, the rods as the rods they are,
    /// whatever share of their inertia the dynamics lump (a sixth of each at each end, two thirds at its middle: a slender rod's
    /// momentum, first moment and angular momentum), and each column's pulley and rotor at its top spinning about the horizontal across the column,
    /// positive as the carriage rises. What does not move is left out (see `FrameMomentum`).
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        use sim_components::base::{add_point, add_spin};
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let (h, v) = self.heights(s);
        let carriage = match self.loose_pose(s) {
            Some(pose) => self.loose_momentum(s, &pose, &mut f),
            None => {
                let (p, j) = self.pose(h);
                let pv = mul(&j, v);
                // What the inertia puts at the carriage and at the plate beyond a rod's sixth at each end.
                let [at_carriage, at_plate] = self.rod_shares.map(|share| (share - 1.0 / 6.0) * self.m_rods);
                add_point(&mut f, self.m_nt() - 3.0 * at_plate, p, pv);
                for i in 0..3 {
                    let (top, d) = (self.legs.joint(i, h[i]), self.legs.dir[i]);
                    // The joints as they stand, the plate's radius out.
                    let (c, sin) = self.legs.azimuth[i];
                    let out = [self.plate_radius * c, self.plate_radius * sin, 0.0];
                    let middle = std::array::from_fn(|k| 0.5 * (top[k] + p[k]) + out[k]);
                    let speed = std::array::from_fn(|k| 0.5 * (d[k] * v[i] + pv[k]));
                    add_point(&mut f, 2.0 / 3.0 * self.m_rods, middle, speed);
                }
                self.m_c - at_carriage
            }
        };
        let rotor_speed = self.rotors(s).1;
        for i in 0..3 {
            let (c, sin) = self.legs.azimuth[i];
            add_point(&mut f, carriage, self.legs.joint(i, h[i]), self.legs.dir[i].map(|x| x * v[i]));
            let pulley = if self.elastic { s[12 + i] } else { v[i] / self.r };
            let across = [-sin, c, 0.0];
            add_spin(&mut f, across, self.j_pulley, pulley);
            add_spin(&mut f, across, self.j_rotor, rotor_speed[i]);
        }
        Some(f)
    }
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        // (A broken rod's plate moves on its own: the base asks the energy.)
        if self.loose_pose(s).is_some() {
            return false;
        }
        let (h, v) = self.heights(s);
        let mass = self.load(h, v).0;
        let mut all = sim_components::base::SpeedMass::new(speeds, out);
        let at = if self.elastic { 9 } else { 3 };
        all.add(&[at, at + 1, at + 2], |r, c| mass[r][c]);
        for k in 0..3 {
            if self.elastic {
                all.add_own(12 + k, self.j_pulley);
                all.add_own(15 + k, self.j_rotor);
            } else {
                let ratio = self.gearbox.ratio;
                all.add_own(3 + k, (self.j_pulley + ratio * ratio * self.j_rotor) / (self.r * self.r));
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
        let h = self.legs.inverse([tool[0], tool[1], tool[2]]).unwrap_or([f64::NAN; 3]);
        for k in 0..3 {
            motors[k] = self.gearbox.ratio * (h[k] - self.h_min()) / self.r;
        }
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let h = std::array::from_fn(|k| self.h_min() + motors[k] * self.r / self.gearbox.ratio);
        tool[..3].copy_from_slice(&self.legs.forward(h).unwrap_or([f64::NAN; 3]));
    }

    fn state_len(&self) -> usize {
        self.whole_len() + self.loose.as_ref().map_or(0, sim_components::loose::Loose::states)
    }
    fn loose_states(&self) -> Option<usize> {
        self.loose.as_ref().map(|_| self.whole_len())
    }

    /// Each carriage held by its belt against its weight and the rods' share of the plate's, Q_g; elastic, each column's
    /// sections share their belt so that T1 - T2 is that force, as on the one-axis machine.
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let h = self.legs.inverse([tool[0], tool[1], tool[2]]).unwrap_or([f64::NAN; 3]);
        let (_, _, gravity) = self.load(h, [0.0; 3]);
        let (r, ratio) = (self.r, self.gearbox.ratio);
        state.clear();
        state.extend(h);
        if !self.elastic {
            state.resize(self.state_len(), 0.0);
            for k in 0..3 {
                let angle = ratio * (h[k] - self.h_min()) / r;
                torque[k] = self.ripple.invert(-(gravity[k] + self.stop_force(k, h[k], 0.0)) * r / ratio, angle);
            }
            return;
        }
        let (mut pulleys, mut rotors) = ([0.0; 3], [0.0; 3]);
        for k in 0..3 {
            let force = -(gravity[k] + self.stop_force(k, h[k], 0.0));
            let geo = self.geo(h[k] - self.h_min());
            let mat = self.belt.static_material(&geo, &[force, 0.0], self.held(k).iter().sum());
            pulleys[k] = (self.held(k)[0] - mat[0]) / self.r_mat;
            let m: [f64; 2] = std::array::from_fn(|i| self.belt.section(geo[i], mat[i], 0.0, 0.0).material);
            // The pulley at rest: what the coupling passes on balances the belt, r (m2 - m1).
            let gear = -self.r_mat * (m[1] - m[0]);
            rotors[k] = ratio * (pulleys[k] + self.gears[k].static_twist_at(pulleys[k], gear));
            torque[k] = self.ripple.invert(gear / ratio, rotors[k]);
        }
        state.extend(pulleys);
        state.extend(rotors);
        state.resize(self.state_len(), 0.0);
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        self.derivatives_with(s, torque, self.settled(s, torque), out);
        self.loose_rates(s, out);
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        if let Some(pose) = self.loose_pose(s) {
            pos[..3].copy_from_slice(&pose.at);
            vel[..3].copy_from_slice(&pose.velocity);
            return;
        }
        let (h, v) = self.heights(s);
        let (p, j) = self.pose(h);
        pos[..3].copy_from_slice(&p);
        vel[..3].copy_from_slice(&mul(&j, v));
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let (h, _) = self.heights(s);
        let (_, j) = self.pose(h);
        let v = inverse(&j).map_or([f64::NAN; 3], |inv| mul(&inv, [vel[0], vel[1], vel[2]]));
        if self.elastic {
            for k in 0..3 {
                (s[9 + k], s[12 + k], s[15 + k]) = (v[k], v[k] / self.r, self.gearbox.ratio * v[k] / self.r);
            }
        } else {
            s[3..6].copy_from_slice(&v);
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let (rotor, speed) = self.rotors(s);
        pos[..3].copy_from_slice(&rotor);
        vel[..3].copy_from_slice(&speed);
    }

    /// Rigid, loss-free, at rest: (M h'' - Q_g + J_pulley / r^2 h'') r / i at the motor, plus the rotor's own
    /// J_rotor i h'' / r.
    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        self.feedforward_torque_moving(pos, &[0.0; 3], acc, out);
    }

    /// With the speed: h' = J^-1 p', h'' = J^-1 (p'' - J_x^-1 w), and at the carriage M h'' and the velocity
    /// term (`load_at`) - Q_g, plus pulley and rotor.
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let p = [pos[0], pos[1], pos[2]];
        let h = self.legs.inverse(p).unwrap_or([f64::NAN; 3]);
        let (_, j) = self.pose(h);
        let inv = inverse(&j).unwrap_or([[f64::NAN; 3]; 3]);
        let (pv, pa) = ([vel[0], vel[1], vel[2]], [acc[0], acc[1], acc[2]]);
        let v = mul(&inv, pv);
        let bend = self.legs.velocity_term(h, p, v, pv).unwrap_or([f64::NAN; 3]);
        let carriage_acc = mul(&inv, std::array::from_fn(|i| pa[i] - bend[i]));
        let (mass, velocity, gravity) = self.load(h, v);
        let force = mul(&mass, carriage_acc);
        let (r, ratio) = (self.r, self.gearbox.ratio);
        for k in 0..3 {
            let at_carriage = self.j_pulley / (r * r) * carriage_acc[k] + force[k] + velocity[k] - gravity[k];
            out[k] = at_carriage * r / ratio + self.j_rotor * ratio * carriage_acc[k] / r;
        }
    }

    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        self.friction_torques(pos, vel, |_, guide, v, scale| guide.steady(v, scale).iter().sum(), out);
    }
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        _acc: &[f64],
        dt: f64,
        bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        bristles.resize(3, 0.0);
        self.friction_torques(pos, vel, |i, guide, v, scale| guide.planned(v, &mut bristles[i], scale, dt), out);
    }

    /// Per column, F = (M h'')_k + the velocity term - Q_g,k on the carriage (without pulley and rotor), T1 - T2 = F, and the
    /// belt keeps its length: (T1 - P) L1 + (T2 - P) L2 = 0. So T1 = P + F L2 / (L1 + L2), T2 = P - F L1 / (L1 + L2).
    fn rigid_tensions(&self, pos: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        self.rigid_tensions_moving(pos, &[0.0; 3], acc, out);
    }

    /// With the speed: the carriage's acceleration is h'' = J^-1 (p'' - J_x^-1 w), as in `feedforward_torque_moving`.
    fn rigid_tensions_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let p = [pos[0], pos[1], pos[2]];
        let h = self.legs.inverse(p).unwrap_or([f64::NAN; 3]);
        let (_, j) = self.pose(h);
        let inv = inverse(&j).unwrap_or([[f64::NAN; 3]; 3]);
        let (pv, pa) = ([vel[0], vel[1], vel[2]], [acc[0], acc[1], acc[2]]);
        let v = mul(&inv, pv);
        let bend = self.legs.velocity_term(h, p, v, pv).unwrap_or([f64::NAN; 3]);
        let carriage_acc = mul(&inv, std::array::from_fn(|i| pa[i] - bend[i]));
        let (mass, velocity, gravity) = self.load(h, v);
        let force = mul(&mass, carriage_acc);
        let pre = self.belt.pretension;
        for k in 0..3 {
            let f = force[k] + velocity[k] - gravity[k];
            let [l1, l2] = self.geo(h[k] - self.h_min());
            out.extend([pre + f * l2 / (l1 + l2), pre - f * l1 / (l1 + l2)]);
        }
    }

    /// Each carriage guide's load across its rail (`guide_loads_at`) at a tool pose and acceleration: the rods' pull and the
    /// carriage's weight at right angles to the column, at rest under the plate's weight and moving with what accelerating the plate (and payload) takes on
    /// top, m a, through the same rods (the carriages' acceleration J^-1 a, without the speed's part, for the rods'
    /// coupling); the size of the sum is at most the rest's plus the moving part's.
    fn rigid_guide_loads(&self, pos: &[f64], acc: &[f64], out: &mut Vec<[f64; 2]>) {
        let p = [pos[0], pos[1], pos[2]];
        let h = self.legs.inverse(p).unwrap_or([f64::NAN; 3]);
        let acc = [acc[0], acc[1], acc[2]];
        let carriages = inverse(&self.pose(h).1).map_or([f64::NAN; 3], |inv| mul(&inv, acc));
        let pull = |a: V3, carriages: V3| {
            let force = self.plate_force(a, carriages).map(|f| -f);
            self.legs.rod_force(h, p, force).unwrap_or([f64::NAN; 3])
        };
        let (rest, moving) = (pull([0.0; 3], [0.0; 3]), pull(acc, carriages));
        let weight = self.weights()[0] * self.g;
        for k in 0..3 {
            // As `guide_loads`: the part of the rod pull and the carriage's weight at right angles to the column.
            let (u, d) = (sub(p, self.legs.joint(k, h[k])), self.legs.dir[k]);
            let across = |f: V3| {
                let along = dot(f, d);
                std::array::from_fn::<f64, 3, _>(|i| f[i] - along * d[i])
            };
            let at_rest = across([rest[k] * u[0], rest[k] * u[1], rest[k] * u[2] - weight]);
            let more: V3 = std::array::from_fn(|i| (moving[k] - rest[k]) * u[i] - self.m_coupled * acc[i]);
            let extra = across(more);
            // The moments of the pull are linear in it, as are the force's parts: they add to both in the same way.
            let (moment_rest, moment_extra) =
                (self.joint_moments(k, u.map(|x| rest[k] * x)).0, self.joint_moments(k, more).0);
            let size = norm(extra) + moment_extra;
            out.push([norm(at_rest) + moment_rest, if dot(extra, at_rest) < 0.0 { -size } else { size }]);
        }
    }

    /// The guides' damage rates (`guide_damage_rate`) at the loads of `rigid_guide_loads`, for the limits over a whole
    /// cycle; those loads themselves (NaN here) the plan keeps by them.
    fn rigid_checks(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let mut loads = Vec::new();
        self.rigid_guide_loads(pos, acc, &mut loads);
        let p = [pos[0], pos[1], pos[2]];
        let (_, j) = self.pose(self.legs.inverse(p).unwrap_or([f64::NAN; 3]));
        let v = mul(&inverse(&j).unwrap_or([[f64::NAN; 3]; 3]), [vel[0], vel[1], vel[2]]);
        for check in self.rating_checks() {
            let rate = |(k, rating): (usize, f64)| guide_damage_rate(v[k], loads[k][0] + loads[k][1].abs(), rating);
            out.push(check.motor.zip(self.guide_rating).filter(|_| check.life).map_or(f64::NAN, rate));
        }
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    /// As `Machine::adopt_state`, the same tool pose and speed, but what the belts, couplings, guides and brakes were
    /// doing is kept: rebuilt at rest, the belts dropped what they carried beyond the weight (the guides' friction and
    /// the plate's pull, 34 N of tension at 3 m/s) and the guides' bristles their deflection. Each column's section 1
    /// keeps its stretch (section 2 then its own, as the belt keeps its length) and its coupling the torque it passed.
    fn adopt_state(&self, old: &dyn Machine, old_state: &[f64]) -> Vec<f64> {
        if let Some(state) = sim_core::machine::adopt_as_it_is(self, old, old_state) {
            return state;
        }
        let (mut pos, mut vel) = ([0.0; 3], [0.0; 3]);
        old.tool_state(old_state, &mut pos, &mut vel);
        let mut state = Vec::new();
        self.equilibrium(&pos, &mut state, &mut [0.0; 3]);
        self.set_tool_velocity(&mut state, &vel);
        // The old machine is a linear delta too (`Sim::reconfigure` keeps the entry), elastic or rigid: its friction and
        // brake states.
        let was_elastic = old.loose_states().unwrap_or(old_state.len()) == N_ELASTIC;
        let (from, to) = (if was_elastic { 18 } else { 6 }, if self.elastic { 18 } else { 6 });
        state[to..to + 6].copy_from_slice(&old_state[from..from + 6]);
        if self.elastic && was_elastic {
            state[24] = old_state[24];
            let (infos, mut row) = (old.signal_infos(), Vec::new());
            old.signals(old_state, &[0.0; 3], &mut row);
            let signal = |id: String| row[infos.iter().position(|s| s.id == id).unwrap()];
            for k in 0..3 {
                let geo = self.geo(state[k] - self.h_min())[0];
                state[3 + k] = (self.held(k)[0] - geo + signal(format!("{}.stretch", SECTIONS[2 * k]))) / self.r_mat;
                let passed = signal(format!("gearbox.{}.output_torque", k + 1));
                state[6 + k] =
                    self.gearbox.ratio * (state[3 + k] + self.gears[k].static_twist_at(state[3 + k], passed));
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
    fn fall(&mut self, s: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        if self.loose.as_ref().is_some_and(|l| !l.fallen.is_empty()) {
            let (around, g) = (sim_components::collision::Bodies::among(self, s, around), self.g);
            self.loose.iter_mut().flat_map(|l| &mut l.fallen).for_each(|(_, piece)| piece.advance(dt, g, &around));
        }
    }
    /// The gearboxes' hysteresis states move on to where the step ended (`Gearbox::commit`).
    fn after_step(&mut self, s: &mut [f64], _dt: f64) {
        let at = self.whole_len();
        if let Some(loose) = &mut self.loose {
            loose.step(&mut s[at..]);
        }
        if self.elastic {
            for k in 0..3 {
                self.gears[k].commit(s[6 + k], s[3 + k]);
                let (geo, mat) = (self.geo(s[k] - self.h_min()), self.held(k));
                let fed = self.r_mat * s[3 + k];
                self.belt.pay_out(geo[0], mat[0] - fed, &mut self.clamps[2 * k]);
                self.belt.pay_out(geo[1], mat[1] + fed, &mut self.clamps[2 * k + 1]);
            }
        }
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        self.gears.iter().map(|g| &g.loose).enumerate().chain(self.clamps.iter().enumerate()).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        self.gears.iter_mut().map(|g| &mut g.loose).chain(self.clamps.iter_mut()).collect()
    }
    /// `rod.1` to `rod.6`, 2 n - 1 and 2 n on column n (`broken`).
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let stop = |n| sim_core::FaultPart { id: format!("stop.{n}"), kinds: vec!["moved"], needs: Some("hard_stops") };
        let belt = |n| sim_core::FaultPart { id: format!("belt.{n}"), kinds: vec!["cut"], needs: Some("belt_stretch") };
        let rods = sim_components::loose::Loose::flawed_rod_parts(6);
        rods.chain((1..=3).map(stop)).chain((1..=6).map(belt)).collect()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        if kind == "moved" {
            let stop = part.strip_prefix("stop.").and_then(|n| n.parse::<usize>().ok()).filter(|n| (1..=3).contains(n));
            stop.iter().for_each(|n| self.stop_moved[n - 1] = severity * self.stop_moved_at_full);
            return stop.is_some();
        }
        if kind == "cut" {
            let belt = part.strip_prefix("belt.").and_then(|n| n.parse::<usize>().ok()).filter(|n| (1..=6).contains(n));
            belt.iter().for_each(|n| self.cut[n - 1] = severity >= 0.5);
            return belt.is_some();
        }
        sim_components::loose::Loose::set_rod_fault(self.loose.as_mut(), 6, part, kind, severity).unwrap_or(false)
    }
    fn fault_event(&mut self, state: &mut [f64], _part: &str, _kind: &str, _severity: f64) {
        self.come_loose(state);
    }
    fn breakage(&self) -> Vec<f64> {
        self.loose.as_ref().map_or(Vec::new(), |l| l.pieces())
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.loose.iter_mut().for_each(|l| l.set_pieces(breakage));
    }
    fn memory(&self) -> Vec<f64> {
        Gearbox::anchors(self.gears.iter())
    }
    fn set_memory(&mut self, memory: &[f64]) {
        Gearbox::set_anchors(self.gears.iter_mut(), memory)
    }

    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A carriage meeting its stop within the step (`HardStop::substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, substeps: u32) -> u32 {
        let (h, v) = self.heights(s);
        let stops =
            (0..3).map(|k| self.stops.substeps(h[k] - self.h_min(), v[k], self.stroke - self.stop_moved[k], dt));
        stops.chain(self.loose.as_ref().map(|l| l.substeps(dt, substeps))).max().unwrap_or(1)
    }
    /// The push acts on the platform, beyond the belts, in either model (`pushed`); its power is the budget's crash row.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push = [force[0], force[1], force[2]];
        true
    }

    /// What the belts stretch and the couplings twist at rest anywhere in the working range (`rest_sag`).
    fn setpoint_slack(&self) -> f64 {
        // On a copy: `rest_sag` switches the payload, and nothing else it reads changes after `new`.
        *self.rest_slack.get_or_init(|| self.clone().rest_sag())
    }

    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        if tool.len() != 3 {
            return Some("error-target-out-of-range");
        }
        let p = [tool[0], tool[1], tool[2]];
        if !self.in_envelope(&p, slack) {
            return Some("error-delta-outside-envelope");
        }
        let Some(h) = self.legs.inverse(p) else { return Some("error-delta-out-of-reach") };
        if (0..3).any(|k| self.legs.reach(k, p) > self.legs.l * self.max_tilt.sin()) {
            return Some("error-delta-linear-rod-angle");
        }
        if h.iter().any(|h| *h < self.h_min() || *h > self.top_stop) {
            return Some("error-delta-linear-carriage-stop");
        }
        match self.legs.jacobian(h, p) {
            Some(j) if condition_number(&j) <= self.max_condition => None,
            _ => Some("error-delta-singularity"),
        }
    }

    /// The condition number of the legs' Jacobian at the plate position, for the workspace map; infinite out of the
    /// rods' reach or at a direct singularity.
    fn condition(&self, tool: &[f64]) -> Option<f64> {
        let p = [tool[0], tool[1], tool[2]];
        Some(
            self.legs.inverse(p).and_then(|h| self.legs.jacobian(h, p)).map_or(f64::INFINITY, |j| condition_number(&j)),
        )
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for (k, motor) in self.motors.iter().enumerate() {
            out.push(SignalInfo::new(
                format!("carriage.{}.height", motor.id),
                CARRIAGES[k],
                "quantity-carriage-height",
                "m",
            ));
            out.push(SignalInfo::new(
                format!("{}.tension", SECTIONS[2 * k]),
                SECTION_KEYS[2 * k],
                "quantity-tension",
                "N",
            ));
            out.push(SignalInfo::new(
                format!("{}.tension", SECTIONS[2 * k + 1]),
                SECTION_KEYS[2 * k + 1],
                "quantity-tension",
                "N",
            ));
            out.push(SignalInfo::new(
                format!("pulley.{}.radial_load", motor.id),
                motor.key,
                "quantity-radial-load",
                "N",
            ));
            out.push(SignalInfo::new(
                format!("carriage.{}.guide_load", motor.id),
                CARRIAGES[k],
                "quantity-guide-load",
                "N",
            ));
            out.push(SignalInfo::new(
                format!("gearbox.{}.output_torque", motor.id),
                motor.key,
                "quantity-gearbox-torque",
                "N m",
            ));
        }
        out.push(SignalInfo::new("kinematics.condition", "group-kinematics", "quantity-condition-number", ""));
        out.push(SignalInfo::new("belt.slack_time", "group-belt", "quantity-slack-time", "s"));
        if self.guide_rating.is_some() {
            for (k, motor) in self.motors.iter().enumerate() {
                out.push(SignalInfo::new(
                    format!("carriage.{}.guide_damage_rate", motor.id),
                    CARRIAGES[k],
                    "quantity-damage-rate",
                    "1/h",
                ));
            }
        }
        if self.joint_offset != [0.0; 3] {
            for (k, motor) in self.motors.iter().enumerate() {
                for axis in ["x", "y", "z"] {
                    out.push(SignalInfo::new(
                        format!("carriage.{}.guide_moment_{axis}", motor.id),
                        CARRIAGES[k],
                        "quantity-guide-moment",
                        "N m",
                    ));
                }
            }
        }
        self.effect_infos(&mut out);
        out
    }

    /// Each guide's highest load against ratings.guide_max_load_n and its life against ratings.required_life_h, from
    /// its damage rate: the catalogue's L10 = (C / P)^3 50 km of travel (C ratings.guide_dynamic_load_rating_n), used up
    /// at the carriage's speed |h'|, 3600 |h'| (P / C)^3 / 50 km per hour. The generic guide checks follow a tool axis
    /// (`axis.<id>.guide_load`), which a carriage is not.
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let mut out = Vec::new();
        for (k, motor) in self.motors.iter().enumerate() {
            if let Some(limit) = self.guide_max_load {
                let signal = format!("carriage.{}.guide_load", motor.id);
                let limit_keys = RatingCheck::keys(&["ratings.guide_max_load_n"]);
                out.push(RatingCheck {
                    check: "guide-load",
                    signal,
                    motor: Some(k),
                    limit,
                    life: false,
                    pair: None,
                    limit_keys,
                });
            }
            if let (Some(_), Some(limit)) = (self.guide_rating, self.required_life) {
                let signal = format!("carriage.{}.guide_damage_rate", motor.id);
                let limit_keys = RatingCheck::keys(&["ratings.guide_dynamic_load_rating_n"]);
                out.push(RatingCheck {
                    check: "guide-life",
                    signal,
                    motor: Some(k),
                    limit,
                    life: true,
                    pair: None,
                    limit_keys,
                });
            }
        }
        out
    }

    /// The motor pulley takes half a turn of belt: both sections pull its shaft the same way, so the radial load is
    /// the sum of their tensions.
    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (h, v) = self.heights(s);
        let carriages = self.carriage_acceleration(s, torque);
        let plate = self.plate_acceleration(s, carriages);
        let loose = self.loose_pose(s).is_some();
        // (A loose plate's guides do not ask where the carriages would put it.)
        let parts = self.guide_loads_now(s, if loose { [0.0; 3] } else { self.pose(h).0 }, plate, carriages);
        let (tensions, gear, guides) = (self.tensions(s), self.gear_output(s, torque), parts.map(|(load, _)| load));
        for k in 0..3 {
            out.extend([
                h[k],
                tensions[2 * k],
                tensions[2 * k + 1],
                tensions[2 * k] + tensions[2 * k + 1],
                guides[k],
                gear[k],
            ]);
        }
        out.push(if loose { f64::INFINITY } else { condition_number(&self.pose(h).1) });
        out.push(if self.elastic { s[24] } else { 0.0 });
        if let Some(c) = self.guide_rating {
            out.extend((0..3).map(|k| guide_damage_rate(v[k], guides[k], c)));
        }
        if self.joint_offset != [0.0; 3] {
            out.extend(parts.iter().flat_map(|(_, moments)| *moments));
        }
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque).0);
    }

    fn friction_contacts(&self) -> Vec<FrictionContact> {
        (0..3).map(|k| FrictionContact { id: CONTACTS[k], owner_key: CARRIAGES[k] }).collect()
    }
    fn friction_curve(&self, i: usize, speed: f64, load_scale: f64) -> [f64; 3] {
        if i < 3 { self.friction[i].steady(speed, load_scale) } else { [0.0; 3] }
    }
    /// A carriage runs at most at its motor's highest speed through the gearbox and the pulley (on no axis of its own).
    fn friction_speed_limit(&self, i: usize, motor_speed: &[f64]) -> Option<f64> {
        (i < 3).then(|| Some(motor_speed.get(i)? * self.r / self.gearbox.ratio)).flatten()
    }

    /// Two sections per column, in the order of the signals `belt.<i>.tension`: column 1's to the carriage from above and
    /// round the idler, then column 2's and 3's.
    fn belt_sections(&self) -> Vec<BeltSection> {
        SECTIONS
            .iter()
            .zip(SECTION_KEYS)
            .map(|(id, owner_key)| BeltSection { id, owner_key, pretension: self.belt.pretension })
            .collect()
    }

    /// The gearboxes (not the shipped couplings, which lose nothing), the three guides and the three belts, each warming
    /// with its loss (power.gearbox_<k>, power.guide_<k>, power.belt_<k>, the belt's damping); shown on the gearbox and the
    /// carriage of its column, the belt on the first segment drawn of its loop (`BELT_PIECES` to a column, never of zero length).
    /// A belt's resistance and time constant follow from its size (`thermal_values`), its rated rise is `thermal.belt_max_rise_k`.
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        let part =
            |id, kind, owner_key, scene_part, scene_index| ThermalPart { id, kind, owner_key, scene_part, scene_index };
        let mut out = Vec::new();
        if !self.gearbox.is_coupling() {
            out.extend([
                part("gearbox_1", "gearbox", self.motors[0].key, "gearbox", 0),
                part("gearbox_2", "gearbox", self.motors[1].key, "gearbox", 1),
                part("gearbox_3", "gearbox", self.motors[2].key, "gearbox", 2),
            ]);
        }
        out.extend([
            part("guide_1", "guide", CARRIAGES[0], "carriage", 0),
            part("guide_2", "guide", CARRIAGES[1], "carriage", 1),
            part("guide_3", "guide", CARRIAGES[2], "carriage", 2),
            part("belt_1", "belt", CARRIAGES[0], "belt", 0),
            part("belt_2", "belt", CARRIAGES[1], "belt", BELT_PIECES),
            part("belt_3", "belt", CARRIAGES[2], "belt", 2 * BELT_PIECES),
        ]);
        out
    }

    fn thermal_values(&self, id: &str) -> Option<(f64, f64)> {
        id.starts_with("belt_").then_some(self.belt_thermal)
    }

    /// With effects.thermal_feedback, in the order of `thermal_parts`: each gearbox's efficiency and each guide's viscous
    /// friction follow its temperature.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some((law, viscous)) = &self.thermal else { return };
        let gearboxes = if self.gearbox.is_coupling() { 0 } else { 3 };
        for k in 0..gearboxes {
            self.gears[k].efficiency = law.gearbox_efficiency(rises[k]);
        }
        for k in 0..3 {
            self.friction[k].viscous = viscous * law.viscosity_factor(rises[gearboxes + k]);
        }
    }

    /// Each column in its own frame: x inwards, y the way its motor lies (against the tangent, about which its pulley lifts the
    /// carriage), z up along the column, from the foot of the joints' line. On x, from the joints outwards: the carriage, the
    /// belt's run it is clamped to, the pulleys, the column with its two rails. The hose goes to the first carriage in a cable
    /// chain, then along a rod to the plate.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, add, apply, mix, round_pulleys};
        use sim_core::scene::{belt_along, drive_unit, idler};
        let (h, _) = self.heights(s);
        let (rotor, rotor_speed) = self.rotors(s);
        let (p, rods) = (self.plate(s), self.rod_lines(s));
        let r = self.r;
        let tensions = self.tensions(s);
        out.parts.clear();
        out.labels.clear();
        let (grey, steel) = ([0.62, 0.64, 0.68], [0.7, 0.7, 0.74]);
        let (top, bottom) = (self.top_stop + self.span_min, self.h_min() - self.span_min);
        // The guide's centre from the joints'.
        let [a, b, t] = self.joint_offset;
        let car = [if b < 0.0 { b } else { -0.04 }, t, -a];
        let axis = car[0] - 0.01 - r;
        let face = axis - 0.045;
        let ceiling = {
            let (foot, rot) = self.column_frame(0);
            add(apply(&rot, [face, 0.0, top + 0.1]), foot)
        };
        let half = ceiling[0].hypot(ceiling[1]) + 0.12;
        let plate = Shape::Box { size: [2.0 * half, 2.0 * half, 0.04] };
        out.parts.push(Part::new("frame", plate, [0.0, 0.0, ceiling[2] + 0.02], grey));
        for k in 0..3 {
            let (foot, rot) = self.column_frame(k);
            let marks = out.marks();
            let parts = &mut out.parts;
            let column = Shape::Box { size: [0.08, 0.08, top - bottom + 0.2] };
            let at = |x: f64, y: f64, z: f64| [x, y + t, z];
            parts.push(Part::new("column", column, at(face - 0.04, 0.0, 0.5 * (top + bottom)), grey));
            for y in [-0.03, 0.03] {
                let rail = Shape::Box { size: [0.012, 0.015, self.stroke + 0.2] };
                let middle = self.top_stop - 0.5 * self.stroke - a;
                parts.push(Part::new("rail", rail, at(face + 0.006, y, middle), steel).seen());
                let shoe = Shape::Box { size: [car[0] - 0.02 - face - 0.004, 0.024, 0.08] };
                let place = at(0.5 * (car[0] - 0.02 + face + 0.004), y, h[k] - a);
                parts.push(Part::new("shoe", shoe, place, [0.35, 0.37, 0.42]).seen());
                for (end, towards) in [(self.top_stop + 0.05, -1.0), (self.h_min() - 0.05, 1.0)] {
                    draw::limit_stop(parts, at(face + 0.025, y, end - a), [0.0, 0.0, towards], [-0.025, 0.0, 0.0]);
                }
            }
            let pulley = if self.elastic { s[3 + k] } else { rotor[k] / self.gearbox.ratio };
            let shade = [0, 1].map(|i| {
                ((tensions[2 * k + i] - self.belt.pretension) / self.belt.pretension.max(1.0)).clamp(-1.0, 1.0) as f32
            });
            let motor = Motor::geared(rotor[k], false, [0.9, 0.45, 0.1]);
            drive_unit(parts, [axis, top], t, r, pulley, motor);
            idler(parts, [axis, bottom], t, r, pulley);
            let bracket = Shape::Box { size: [0.09, 0.008, 0.09] };
            for z in [top, bottom] {
                parts.push(Part::new("bracket", bracket.clone(), at(axis - 0.003, 0.021, z), grey).seen());
            }
            // From the clamp on the carriage up over the motor's pulley and down round the idler.
            let clamp = ([axis + r, h[k] - a], 0.0);
            let (path, along) = round_pulleys(&[clamp, ([axis, top], r), ([axis, bottom], r), clamp], false);
            belt_along(parts, &path, &along, t, 0.025, 0.024, |i| shade[usize::from(i > draw::ARC / 2)]);
            let body = Shape::Box { size: [0.04, 0.12, 0.1] };
            parts.push(Part::new("carriage", body, add([0.0, 0.0, h[k]], car), [0.2, 0.22, 0.26]));
            let fork = Shape::Segment { to: [0.0, 0.0, h[k]], width: 0.03 };
            parts.push(Part::new("joint-fork", fork, add([0.0, 0.0, h[k]], car), [0.2, 0.22, 0.26]).seen());
            let axle = Shape::Cylinder { radius: 0.007, length: self.rod_spacing };
            parts.push(Part::new("joint-axle", axle.clone(), [0.0, 0.0, h[k]], steel).seen());
            if k == 0 {
                let (x, reach) = (face - 0.04, 0.03);
                let fixed = at(x, -0.065, self.top_stop - 0.5 * self.stroke);
                let length = 0.5 * self.stroke + std::f64::consts::PI * reach + 0.04;
                let moving = at(x, -0.065, h[k]);
                draw::cable_chain(parts, fixed, moving, [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], reach, length);
            }
            out.labels.push(Label {
                pos: [axis, 0.0, top + 0.25],
                owner_key: self.motors[k].key,
                value: rotor_speed[k] * 60.0 / std::f64::consts::TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
            out.carry_since(marks, &rot, foot);
            let plug = motor.plug(&rot, add(apply(&rot, [axis, t + 0.015, top]), foot));
            let over = ceiling[2] + 0.07;
            let [x, y, _] = plug[1];
            let way = [
                plug[0],
                plug[1],
                [0.9 * x, 0.9 * y, over],
                [0.5 * x, 0.5 * y, over],
                [0.15 * x, 0.15 * y, over - 0.02],
            ];
            draw::motor_cable(&mut out.parts, &way);
            let pair = &rods[2 * k..2 * k + 2];
            for [from, to] in pair.iter().flatten().copied() {
                out.parts.push(Part::new("rod", Shape::Segment { to, width: ROD_WIDTH }, from, [0.15, 0.15, 0.15]));
                for at in [from, to] {
                    let ball = Shape::Cylinder { radius: 0.012, length: 0.018 };
                    out.parts.push(Part::new("ball-joint", ball, at, steel).facing(rot).seen());
                }
            }
            let Some([[_, one], [_, other]]) = pair[0].zip(pair[1]).map(|(a, b)| [a, b]) else { continue };
            if self.loose_pose(s).is_none() {
                out.parts.push(Part::new("plate-axle", axle, mix(one, other, 0.5), steel).facing(rot).seen());
            }
            if let ([Some([from, to]), _], true) = (pair, k == 0 && self.payload_share > 0.0 && self.m_payload > 0.0) {
                let place = |v: V3| add(apply(&rot, v), foot);
                let beside = |f: f64| add(mix(*from, *to, f), apply(&rot, [0.0, -0.02, 0.02]));
                let above = |z: f64| [p[0], p[1], p[2] + z];
                let chain = place([face + 0.02, t - 0.065, h[k]]);
                let edge = place([car[0], car[1] - 0.075, h[k] + 0.03]);
                let way = [chain, edge, beside(0.05), beside(0.5), beside(0.95), above(0.05), above(0.015)];
                draw::hose(&mut out.parts, &way);
            }
        }
        match self.loose_pose(s) {
            Some(pose) => self.loose_parts(&pose, &mut out.parts),
            None => out.parts.extend(self.on_plate(p)),
        }
        out.labels.push(Label {
            pos: [p[0], p[1], p[2] - 0.15],
            owner_key: "axis-z",
            value: p[2],
            unit_key: "unit-m",
            decimals: 3,
        });
    }

    /// On the plate each rod pair's pull; on each carriage the belt's two sections and the rods' pull back.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<Arrow>) {
        use sim_core::draw::{add, apply, scale};
        if self.loose_pose(s).is_some() {
            return;
        }
        let h = self.heights(s).0;
        let carriages = self.carriage_acceleration(s, torque);
        let needed = sub(self.plate_force(self.plate_acceleration(s, carriages), carriages), self.push);
        let (tensions, rods) = (self.tensions(s), self.rod_lines(s));
        let pairs = sim_components::base::rod_pairs(&rods);
        sim_components::base::rod_arrows(&pairs, needed, out);
        for k in 0..3 {
            let (foot, rot) = self.column_frame(k);
            for (end, tension) in [(0.05, tensions[2 * k]), (-0.05, -tensions[2 * k + 1])] {
                let pos = add(apply(&rot, [-0.05, 0.0, h[k] + end]), foot);
                out.push(Arrow { pos, force: scale(self.legs.dir[k], tension), owner_key: "force-belt" });
            }
        }
    }

    /// The plate's centre: the machine's frame is the scene's.
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        Some([tool_pose[0], tool_pose[1], tool_pose[2]])
    }

    /// The frame with the drives, per axis its carriage and two rods, the plate and the payload.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        let scene = Scene::solid(|out| self.scene(s, out));
        let mut joints = vec![(1, 2)];
        joints.extend((0..3).flat_map(|i| {
            let (carriage, rods) = (3 + 3 * i, [4 + 3 * i, 5 + 3 * i]);
            [(0, carriage), (carriage, rods[0]), (carriage, rods[1]), (1, rods[0]), (1, rods[1])]
        }));
        sim_core::OwnParts::drawn(&scene.parts, joints, |part, k| match part.id {
            "frame" | "column" | "motor" | "gearbox" => Some(0),
            "plate" => Some(1),
            "payload" => Some(2),
            "carriage" => Some(3 + 3 * k),
            "rod" => Some(4 + 3 * (k / 2) + k % 2),
            _ => None,
        })
    }
    /// The plate and the payload under it, where `scene` draws them (a loose plate's as it tumbles); the rods are left out.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        if let Some(pose) = self.loose_pose(s) {
            // The tilted plate's bars are among the capsules.
            let parts = self.on_plate([0.0; 3]).into_iter().map(|p| p.carried(&pose.rot, pose.at));
            return sim_core::scene::scene_boxes(&parts.collect::<Vec<_>>(), &["payload"]);
        }
        sim_core::scene::scene_boxes(&self.on_plate(self.plate(s)), &["plate", "payload"])
    }
}

#[cfg(test)]
mod tests;
