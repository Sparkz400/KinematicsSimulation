//! A serial arm whose bodies, joints, masses and inertias come from a URDF file (`rigid::Chain`), its dynamics by the
//! recursive Newton-Euler algorithm. The tool pose is the joint positions themselves (rad, m for a prismatic joint):
//! the cycle is given in joints, and the sizing judges motors, gears and screws along it. With
//! `kinematics.tool_space = true` it is the flange's pose instead (`tool`): x, y, z and c on the SCARA (closed form),
//! or those of x, y, z, rx, ry, rz that `kinematics.tool_axes` names on any other chain of 4 to 7 joints (numerical,
//! one joint to spare on a redundant arm), each axis's limits in `[axis.x]`, ..., its range from `workspace.tool_min`
//! and `tool_max`; poses near a singularity (`workspace.max_condition_number`) are refused.
//!
//! Config `[arm]`: `urdf_file` (a path, or "builtin:six-axis" / "builtin:scara" / "builtin:five-axis" /
//! "builtin:seven-axis" / "builtin:palletiser" / "builtin:arm-on-track" for the files in `urdf/`), `gear_ratios` (one per motor, before any
//! screw), `payload_kg`, `payload_offset_m` (its centre from the URDF's tip frame) and `payload_inertia_kgm2` (about its
//! centre in the tip frame: xx, yy, zz, xy, xz, yz), `joint_coupling` (the URDF's joints as sums of the motors' joints,
//! one row per URDF joint: a parallelogram that keeps a palletiser's flange level; `[]` for one motor per joint).
//! Each motor joint's limits are `[axis.j1]`, `[axis.j2]`, ...: `max_velocity_rad_s` and so on (`_m_` for a prismatic
//! joint). Each joint has its own `[motor.<k>]`, `[drive.<k>]`, `[gearbox.<k>]`, `[ratings.<k>]` and `[parts.<k>]` over
//! the shared tables, `[strain_wave.<k>]` and `[joint.<k>]` too (`catalog::motor_config`, k = 1, 2, ...); its ratio
//! is `arm.gear_ratios`'. A revolute joint has the `[joint]` friction and stops (its stops from the URDF's limits where
//! it gives them). A prismatic joint is a `[screw]` coupled to its motor (ratio 1; the `[gearbox]`'s stiffness and
//! damping stand for the coupling, its efficiency and inertia do not count) with the `[slide]` friction and stops; where
//! the config has a `[rack]`, a pinion on a rack behind the joint's own gearbox instead (ratio `arm.gear_ratios`'), its
//! feed force and the pinion's radial load on the gearbox shaft (`ratings.shaft_max_radial_load_n` of its motor) judged.
//! With `[track]` the first joint is a carriage on four guide blocks (`track.block_spacing_m` along, `rail_spacing_m`
//! across), their load from the chain's reaction at that joint (`Arm::guide_load`, judged by the guide verdicts). With
//! a `[strain_wave]` table, each revolute joint's gear is judged by its life.
//!
//! With `effects.payload_swing` the payload hangs from the flange on a pivot about two axes across the line to its
//! centre (`arm.payload_offset_m`, its length), held by `arm.payload_swing_stiffness_nm_rad` and damped by
//! `arm.payload_swing_damping_nm_s_rad`: two joints no motor drives (`chain::Mechanism::passive_joints`), a sack or a
//! carton stack in a soft gripper that swings after each move.

use crate::tool::{FIRST_JOINT, POSE_AXES, Pose, Scara, Tool, turn_length};
use crate::{axis, gravity, machine, payload, required_life};
use sim_components::beam::tube_second_moment;
use sim_components::catalog::{GUIDE_CARRIAGES, motor_config};
use sim_components::chain::{
    FlexCoupling, FlexKind, FlexMode, JOINT_KEYS, MOTOR_IDS, MOTOR_KEYS, Mechanism, OnBase, invert,
};
use sim_components::joint::RotaryJoint;
use sim_components::rigid::{
    Body, BodyMotion, BodyState, Carried, Chain, IDENTITY, Inertial, M3, V3, about, add, cross, dot, exp, matmul, mul,
    room, transpose,
};
use sim_components::transmission::{BallScrew, RackPinion, StrainWave};
use sim_core::{AxisInfo, Config, ConfigError, Frame, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo};
use std::borrow::Cow;
use std::cell::RefCell;
use std::f64::consts::TAU;

mod failures;
mod scene;
#[cfg(test)]
mod tests;
use failures::Failures;

const BUILTIN: [(&str, &str); 8] = [
    ("builtin:six-axis", include_str!("../urdf/six-axis.urdf")),
    ("builtin:scara", include_str!("../urdf/scara.urdf")),
    ("builtin:five-axis", include_str!("../urdf/five-axis.urdf")),
    ("builtin:seven-axis", include_str!("../urdf/seven-axis.urdf")),
    ("builtin:palletiser", include_str!("../urdf/palletiser.urdf")),
    ("builtin:arm-on-track", include_str!("../urdf/arm-on-track.urdf")),
    ("builtin:franka-fr3", include_str!("../urdf/franka-fr3.urdf")),
    ("builtin:kuka-iiwa14", include_str!("../urdf/kuka-iiwa14.urdf")),
];

const AXIS_IDS: [&str; 8] = ["j1", "j2", "j3", "j4", "j5", "j6", "j7", "j8"];
/// The SCARA's tool axes in closed form.
const SCARA_AXES: [(&str, &str); 4] = [("x", "axis-x"), ("y", "axis-y"), ("z", "axis-z"), ("c", "axis-tool-c")];

#[derive(Clone)]
pub struct Arm {
    /// The URDF's chain: the kinematics.
    chain: Chain,
    /// The chain the dynamics are of: the URDF's, with the swinging payload's two bodies after it.
    moving: Chain,
    /// Each body's inertial as built, which `set_link_change` changes from.
    built: Vec<Inertial>,
    /// The number of its first motor among the machine's: 0 but for the second of two arms (`dual`).
    first: usize,
    g: f64,
    /// The payload in the last body's frame (fixed to it), or on the swing's last body.
    payload: Inertial,
    /// `effects.payload_swing`: the swing's spring and damper per axis.
    swing: Option<(f64, f64)>,
    attached: bool,
    /// The share of the payload carried while a gripper takes it over or gives it back (`Machine::set_payload_share`);
    /// the swing comes and goes with `attached`, as a step.
    payload_share: f64,
    /// The URDF's joints from the motors' (`arm.joint_coupling`), rows by URDF joint; `None` one to one.
    coupling: Option<Vec<Vec<f64>>>,
    /// Per motor joint: motor radians per joint unit.
    ratios: Vec<f64>,
    /// Per motor joint: its rotors' angular momentum along `rotor_axis` per motor radian per second (kg m^2): the motor's
    /// rotor and what turns with it (`RotaryJoint::spin`), negative behind a strain wave gear, whose output turns against
    /// its input (circular spline fixed, flexspline output). `guide_load`'s gyroscopic moment and `frame_momentum`.
    spinning: Vec<f64>,
    /// Per motor joint: whether it is a prismatic one.
    prismatic: Vec<bool>,
    screw: Option<BallScrew>,
    /// Per motor joint, its rack and pinion where it is a prismatic one and the config has a `[rack]`: the rack, the
    /// efficiency in effect on its teeth, and its motor's `ratings.shaft_max_radial_load_n`.
    racks: Vec<Option<(RackPinion, f64, Option<f64>)>>,
    /// `[track]`: the first joint is a carriage on four guide blocks, `block_spacing_m` apart along its travel and
    /// `rail_spacing_m` across it, and the rack's side (+1 or -1 along the carriage's y) and its lever (the rack's line's
    /// distance from the carriage's centre line, m): `rack_side`, `rack_lever_m` (`guide_load`).
    track: Option<(f64, f64, f64, f64)>,
    /// Per motor joint, its strain wave gear where the config has one.
    strain_waves: Vec<Option<StrainWave>>,
    required_life: Option<f64>,
    tool: Tool,
    /// `workspace.max_condition_number`: tool poses beyond it are refused.
    max_condition: f64,
    /// effects.link_bending: the links' modes, per link in the order of `link_bending.directions`.
    bending: Vec<BentLink>,
    /// `link_bending.outer_diameter_m`, per link after its joint, as it is drawn and checked for collisions; empty without.
    tubes: Vec<f64>,
    /// The tubes' walls (`link_bending.wall_m`).
    walls: Vec<f64>,
    /// effects.link_bending_reaction: the modes two-way (`Mechanism::flex_coupling`).
    reaction: bool,
    /// The bars that are bodies of their own (`bars`), after the chain's bodies in `with_bars`.
    bars: Vec<Bar>,
    /// effects.bar_rocking: the forearm rocking on its rod's spring, a passive joint after the motors' (`Rocking`).
    rocking: Option<Rocking>,
    /// With rx, ry or rz among the tool axes: the smallest of their velocity and of their acceleration limits, which the
    /// planned flange's angular speed and acceleration are held to (`tool.angular_speed`, `tool.angular_acceleration`:
    /// shown as measured; kept by both planners and judged on the plan's rigid motion, see `rating_checks`).
    angular_limits: Option<[f64; 2]>,
    /// The config's limits behind `angular_limits`: the turn axes' `max_velocity_rad_s` and `max_acceleration_rad_s2`.
    angular_keys: [Vec<String>; 2],
    /// What of it has failed (`failures`); set at the end of the build.
    failures: Option<Box<Failures>>,
}

/// A link's mode (effects.link_bending) as a cantilever from its joint: from the joint's origin to the next joint (the
/// flange after the last) along `dir`. A bend (Euler-Bernoulli) deflects across the link by d w(xi), xi = x / L, its tip
/// moving along `across` by w(1) d and turning about `turn = dir x across` by w'(1) d / L: in the plane its joint turns
/// it in (`across = axis x dir`), or across that plane (`across = dir x (axis x dir)`). Each bend has two shapes
/// (`second`), w = a xi^2 + b xi^3 (`shape`), which span the cantilever's static shapes under a tip force and under a tip
/// moment, so that a static tip load or the link's own weight bend it as the exact beam. One-way they are the pair's
/// Ritz modes (`Arm::ritz`), the lowest frequency the exact beam's with what it carries within 0.48 % (the bare link's).
/// Two-way (effects.link_bending_reaction) only the first is a coordinate, the second follows it (`Arm::lean`): beside a
/// joint two free shapes let the joint turn without moving what the link carries, on which the gearbox's efficiency acts
/// as a damper far too stiff for the integrator's step. A twist turns its tip about `turn = dir` by d (`across` none),
/// one mode. All in its body's frame. Its own mass is the URDF link's, taken as spread evenly along it; what the chain
/// carries beyond it sits on its tip.
// A link along its joint's axis (the base column) has no bend. Every mode, the one-way bend in its joint's plane too,
// takes the bodies beyond whole (`field`): their mass and their turning inertia, but for those a parallelogram holds
// (`held_from`).
#[derive(Debug, Clone, Copy)]
struct BentLink {
    body: usize,
    /// The first body whose orientation a parallelogram's bar holds against this mode (`parallelograms`): a bar pinned
    /// on a body before this link that turns with one beyond it drives that body's turn from before the link, so a bend
    /// in the joints' plane moves it and all beyond with the link's tip but does not turn them. `usize::MAX`: none.
    held_from: usize,
    /// Whether the mode bends in the plane the link's joint turns in (its turn about the joint's axis): the plane the
    /// parallelograms' pins turn in.
    in_plane: bool,
    length: f64,
    dir: V3,
    across: V3,
    turn: V3,
    /// A bend's shape: a, b of w = a xi^2 + b xi^3; a twist's none.
    shape: [f64; 2],
    /// A bend's E I / L^3 (N/m).
    bend: f64,
    /// The pair's second shape of a bend (one-way a mode, `FlexKind::BendSecond`, `BendAcrossSecond`).
    second: bool,
    /// E I / L^3 int w''^2 (N/m) for a bend, G I_p / L (N m/rad) for a twist.
    stiffness: f64,
    /// The surface's stress, Pa, for w'' = 1 in units of the tip's deflection over the length squared: E D / (2 L^2); a
    /// twist's shear per radian of its tip, G D / (2 L).
    edge: f64,
    damping_ratio: f64,
    kind: FlexKind,
}

/// The shape of a cantilever's deflection under a tip force, (3 xi^2 - xi^3) / 2, its tip's 1 (`BentLink::shape`).
const TIP_FORCE: [f64; 2] = [1.5, -0.5];
/// The rest of its span with the shape under a tip moment, xi^2: that less `TIP_FORCE`, the shape under a tip moment with
/// the tip held in place. No deflection at the tip, a slope of 1 / (2 L), and int w'' v'' = 0 with `TIP_FORCE`: the two
/// store their energies apart.
const TIP_HELD: [f64; 2] = [-0.5, 0.5];

/// The two-way bending at one pose (`Arm::lean`): n shapes, f coordinates.
struct Lean {
    /// D, n x f: every shape's amplitude per unit of each coordinate.
    follow: Vec<f64>,
    /// D^T M D and D^T K D, f x f.
    mass: Vec<f64>,
    stiffness: Vec<f64>,
    /// D^T p and D^T Q, per coordinate.
    momentum: Vec<f64>,
    load: Vec<f64>,
    /// The weights' static part beside the coordinates, per shape: r = K^-1 Q - D (D^T K D)^-1 D^T Q.
    still: Vec<f64>,
    /// Its potential, -r . Q / 2.
    sunk: f64,
    /// (D^T K D)^-1 D^T Q: the coordinates at rest.
    taken: Vec<f64>,
    steps: Steps,
}

/// How D came about (`Arm::steps`), with the blocks of M and K over the f coordinates (1) and the m second shapes (2):
/// W_0 = M_11^-1 K_1, S_1 = K_2^-1 M_21 W_0, then W_1 = (D^T M D)^-1 D^T K D with S_1 for D's second rows,
/// N = M_21 + M_22 S_1 and S = K_2^-1 N W_1.
struct Steps {
    across: Vec<f64>,
    seconds: Vec<f64>,
    first_give: Vec<f64>,
    first_square: Vec<f64>,
    first: Vec<f64>,
    moved: Vec<f64>,
    square_give: Vec<f64>,
    square: Vec<f64>,
    last: Vec<f64>,
}

/// Each row of `a` (`cols` columns) over its stiffness.
fn held_by(stiffness: &[f64], mut a: Vec<f64>, cols: usize) -> Vec<f64> {
    a.chunks_mut(cols.max(1)).zip(stiffness).for_each(|(row, k)| row.iter_mut().for_each(|v| *v /= k));
    a
}

/// a b of the r x n matrix `a` and the n x c matrix `b` (row by row).
fn times(a: &[f64], b: &[f64], n: usize) -> Vec<f64> {
    let c = b.len() / n.max(1);
    let mut out = vec![0.0; a.len() / n.max(1) * c];
    for (out, row) in out.chunks_mut(c.max(1)).zip(a.chunks(n.max(1))) {
        for (x, b) in row.iter().zip(b.chunks(c.max(1))) {
            out.iter_mut().zip(b).for_each(|(o, b)| *o += x * b);
        }
    }
    out
}

/// The transpose of the matrix `a` of `cols` columns.
fn turned(a: &[f64], cols: usize) -> Vec<f64> {
    (0..cols).flat_map(|c| a.iter().skip(c).step_by(cols)).copied().collect()
}

impl BentLink {
    /// A bend's tip deflection per unit of its coordinate, w(1) = a + b; a twist's none.
    fn tip(&self) -> f64 {
        self.shape[0] + self.shape[1]
    }
    /// Its tip's turn per unit of its coordinate (rad): a bend's slope w'(1) / L = (2 a + 3 b) / L, a twist's 1.
    fn tip_turn(&self) -> f64 {
        match self.kind {
            FlexKind::Twist => 1.0,
            _ => (2.0 * self.shape[0] + 3.0 * self.shape[1]) / self.length,
        }
    }
    fn has_static(&self) -> bool {
        !self.second && self.kind != FlexKind::Twist
    }
    /// A bend's w at xi along the link.
    fn shape_at(&self, xi: f64) -> f64 {
        xi * xi * (self.shape[0] + self.shape[1] * xi)
    }
    /// The stress at xi at the surface the link bends towards (`across`), Pa per unit of a bend's coordinate: that side is
    /// pressed where the curvature w'' = 2 a + 6 b xi is positive.
    fn stress_at(&self, xi: f64) -> f64 {
        -self.edge * (2.0 * self.shape[0] + 6.0 * self.shape[1] * xi)
    }
    /// int w: what an evenly spread load drives a bend with.
    fn share(&self) -> f64 {
        self.shape[0] / 3.0 + self.shape[1] / 4.0
    }
    /// How far the own body turns per unit of a bend's coordinate, 12 / L int (xi - 1/2) w = (a + 0.9 b) / L: its turning
    /// inertia times this is the momentum about its centre of the bend's motion spread along a uniform bar.
    fn share_turn(&self) -> f64 {
        (self.shape[0] + 0.9 * self.shape[1]) / self.length
    }
    /// int w v of two bends' shapes on the same link.
    fn overlap(&self, other: &BentLink) -> f64 {
        let ([a, b], [c, d]) = (self.shape, other.shape);
        a * c / 5.0 + (a * d + b * c) / 6.0 + b * d / 7.0
    }
    /// E I / L^3 int w'' v'' of two bends' shapes on the same link.
    fn stiffness_with(&self, other: &BentLink) -> f64 {
        let ([a, b], [c, d]) = (self.shape, other.shape);
        self.bend * (4.0 * a * c + 6.0 * (a * d + b * c) + 12.0 * b * d)
    }
}

/// The modes of effects.link_bending: per joint from `link_bending.outer_diameter_m` and `wall_m` (a tube; a diameter
/// of 0 keeps that link rigid), `youngs_modulus_pa` (and `shear_modulus_pa` for a twist), in each of
/// `link_bending.directions` ("in_plane", "out_of_plane", "torsion"), all with `damping_ratio`; and whether they act
/// back (effects.link_bending_reaction).
fn bent_links(cfg: &Config, chain: &Chain) -> Result<(Vec<BentLink>, bool), ConfigError> {
    if !cfg.bool("effects.link_bending")? {
        return Ok((Vec::new(), false));
    }
    let reaction = cfg.bool("effects.link_bending_reaction")?;
    let bad = || ConfigError::Invalid("link_bending.directions".into());
    let names = cfg.get("link_bending.directions")?.as_array().ok_or_else(bad)?.clone();
    let kinds: Vec<FlexKind> = names
        .iter()
        .map(|v| match v.as_str() {
            Some("in_plane") => Ok(FlexKind::Bend),
            Some("out_of_plane") => Ok(FlexKind::BendAcross),
            Some("torsion") => Ok(FlexKind::Twist),
            _ => Err(bad()),
        })
        .collect::<Result<_, _>>()?;
    if kinds.is_empty() || (0..kinds.len()).any(|i| kinds[..i].contains(&kinds[i])) {
        return Err(bad());
    }
    let shear = if kinds.contains(&FlexKind::Twist) { cfg.positive("link_bending.shear_modulus_pa")? } else { 0.0 };
    let n = chain.len();
    let per_link = |key: &str| -> Result<Vec<f64>, ConfigError> {
        let v = cfg.f64s(&format!("link_bending.{key}"))?;
        if v.len() != n || v.iter().any(|x| !(*x >= 0.0)) {
            return Err(ConfigError::Invalid(format!("link_bending.{key}")));
        }
        Ok(v)
    };
    let (outer, wall) = (per_link("outer_diameter_m")?, per_link("wall_m")?);
    let (e, damping_ratio) =
        (cfg.positive("link_bending.youngs_modulus_pa")?, cfg.non_negative("link_bending.damping_ratio")?);
    let mut links = Vec::new();
    for (body, b) in chain.bodies.iter().enumerate() {
        let to = chain.bodies.get(body + 1).map_or(chain.tip_pos, |next| next.origin_pos);
        let length = dot(to, to).sqrt();
        if outer[body] == 0.0 || length < 1e-3 || b.prismatic {
            continue;
        }
        let dir = to.map(|v| v / length);
        let side = cross(b.axis, dir);
        let size = dot(side, side).sqrt();
        let second_moment = tube_second_moment(outer[body], wall[body]);
        for kind in &kinds {
            let across = match kind {
                FlexKind::Twist => [0.0; 3],
                _ if size < 0.1 => continue,
                FlexKind::Bend => side.map(|v| v / size),
                _ => cross(dir, side.map(|v| v / size)),
            };
            let link = BentLink {
                body,
                held_from: usize::MAX,
                in_plane: matches!(kind, FlexKind::Bend),
                length,
                dir,
                across,
                turn: if *kind == FlexKind::Twist { dir } else { cross(dir, across) },
                shape: [0.0; 2],
                bend: e * second_moment / length.powi(3),
                second: false,
                // G I_p / L, I_p = 2 I of the tube.
                stiffness: shear * 2.0 * second_moment / length,
                edge: match kind {
                    FlexKind::Twist => shear * outer[body] / (2.0 * length),
                    _ => e * outer[body] / (2.0 * length * length),
                },
                damping_ratio,
                kind: *kind,
            };
            if *kind == FlexKind::Twist {
                links.push(link);
                continue;
            }
            // One-way turned into the pair's modes once the bodies are known (`Arm::ritz`).
            for (shape, second) in [(TIP_FORCE, false), (TIP_HELD, true)] {
                let link = BentLink { shape, second, ..link };
                links.push(BentLink { stiffness: link.stiffness_with(&link), ..link });
            }
        }
    }
    Ok((links, reaction))
}

fn dot_all(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] - b[i])
}

/// Mode `link`'s field on body `k` (its own or one beyond it) of `states`: how far the body's centre moves and how far
/// it turns per unit of the mode's coordinate (base frame). Beyond the link the body rides on its tip: u + r x (c -
/// tip), turning by r. Its own body takes a share of the mode: a bend moves its centre by int w (`BentLink::share`) and
/// turns it by the line through w that a uniform bar's turning momentum has (`BentLink::share_turn`), a twist (growing
/// evenly along the link) with half of the body's moment about the link's line.
fn field(link: &BentLink, states: &[BodyState], k: usize) -> (V3, V3) {
    let b = &states[link.body];
    let across = mul(&b.rot, link.across);
    let (u, r) = (across.map(|v| v * link.tip()), mul(&b.rot, link.turn).map(|v| v * link.tip_turn()));
    if k == link.body {
        return match link.kind {
            FlexKind::Twist => (cross(r, sub(b.com, b.origin)).map(|v| 0.5 * v), r.map(|v| 0.5 * v)),
            _ => (across.map(|v| link.share() * v), mul(&b.rot, link.turn).map(|v| v * link.share_turn())),
        };
    }
    if k >= link.held_from {
        return (u, [0.0; 3]);
    }
    let tip = add(b.origin, mul(&b.rot, link.dir.map(|v| v * link.length)));
    (add(u, cross(r, sub(states[k].com, tip))), r)
}

/// Mode `link`'s field on bar `bar` (its state `state` among `states`, the chain's bodies first): its pin, on its body,
/// moves as that body's points do (`field` there; on the bent link itself at the mode's shape where it sits along it,
/// `BentLink::shape_at`, none behind the joint), and it turns as the body it turns with (`field`'s turn). A bar that
/// turns with the bent link itself while pinned beyond it is a parallelogram's side across from the link, its other end
/// before it: it turns with the link's chord, (a + b) d / L about the mode's turn axis, in the joints' plane; pinned
/// before the link it does not turn.
fn bar_field(link: &BentLink, states: &[BodyState], bar: &Bar, state: &BodyState) -> (V3, V3) {
    let b = &states[link.body];
    let shape = |at: V3| -> f64 {
        let along = dot(sub(at, b.origin), mul(&b.rot, link.dir)) / link.length;
        if along <= 0.0 { 0.0 } else { link.shape_at(along.min(1.0)) }
    };
    let moved = |on: usize, pin: V3| -> V3 {
        match on.cmp(&link.body) {
            std::cmp::Ordering::Less => [0.0; 3],
            std::cmp::Ordering::Equal => match link.kind {
                FlexKind::Twist => {
                    let r = mul(&b.rot, link.turn);
                    let along = (dot(sub(pin, b.origin), mul(&b.rot, link.dir)) / link.length).clamp(0.0, 1.0);
                    cross(r.map(|v| v * along), sub(pin, b.origin))
                }
                _ => mul(&b.rot, link.across).map(|v| v * shape(pin)),
            },
            std::cmp::Ordering::Greater => {
                let (t, r) = field(link, states, on);
                add(t, cross(r, sub(pin, states[on].com)))
            }
        }
    };
    // A four-bar's bar: its two pins move with the mode as the points of their bodies (on the bent link at the mode's
    // shape), the loop's point and the bars' turns follow from the loop's Jacobian at them (`Closure::rates`, the
    // ground's turn taken as none: the absolute turns do not depend on it).
    if let Some(c) = &bar.closure {
        let Some(geometry) = c.geometry(|k| (states[k].rot, states[k].origin), bar.on, bar.pin) else {
            return ([f64::NAN; 3], [f64::NAN; 3]);
        };
        let [_, crank, pivot, n] = geometry;
        let (cv, fv) = (moved(c.crank, crank), moved(bar.on, pivot));
        let (lambda, mu) = c.rates(geometry, cv, fv, [0.0; 3]);
        let (start, speed, rate) = if c.is_coupler { (crank, cv, mu) } else { (pivot, fv, lambda) };
        let turn = n.map(|v| v * rate);
        return (add(speed, cross(turn, sub(state.com, start))), turn);
    }
    let pin = state.origin;
    let at_pin = moved(bar.on, pin);
    let turn = match bar.turns.cmp(&link.body) {
        std::cmp::Ordering::Less => [0.0; 3],
        std::cmp::Ordering::Equal if link.in_plane && bar.on > link.body => {
            mul(&b.rot, link.turn).map(|v| v * link.tip() / link.length)
        }
        std::cmp::Ordering::Equal => [0.0; 3],
        std::cmp::Ordering::Greater => field(link, states, bar.turns).1,
    };
    (add(at_pin, cross(turn, sub(state.com, pin))), turn)
}

/// The rate of `field`'s move on the centre of body `k` at the bodies' speeds `states`: d/dt (u + r x (c - tip)) =
/// w x u + (w x r) x (c - tip) + r x (v_c - v_tip), w the link's spin.
fn field_rate(link: &BentLink, states: &[BodyState], k: usize) -> V3 {
    let b = &states[link.body];
    let w = b.spin;
    let (t, r) = field(link, states, k);
    if k == link.body || k >= link.held_from {
        return cross(w, t);
    }
    let u = mul(&b.rot, link.across).map(|v| v * link.tip());
    let tip = add(b.origin, mul(&b.rot, link.dir.map(|v| v * link.length)));
    let tip_speed = add(b.velocity, cross(w, sub(tip, b.com)));
    add(add(cross(w, u), cross(cross(w, r), sub(states[k].com, tip))), cross(r, sub(states[k].velocity, tip_speed)))
}

/// What the link's own body adds to the modal mass of two of its modes of one kind (`link` and `other`, the same for
/// the diagonal) beyond the product of their shares in `field`: of a bend pair's m int w v the shares give
/// m int w int v and, of a uniform bar's turning inertia m L^2 / 12, its part (what the URDF's inertia has over it turns
/// with the share); of a twist's J / 3 (J about the link's line) J / 4. Adding the rest keeps the modal masses positive
/// definite with the joints'.
fn own_extra(link: &BentLink, other: &BentLink, states: &[BodyState]) -> f64 {
    let b = &states[link.body];
    match link.kind {
        FlexKind::Twist => {
            let axis = mul(&b.rot, link.dir);
            let turned = matmul(&matmul(&b.rot, &b.inertial.inertia), &transpose(&b.rot));
            let off = cross(axis, sub(b.com, b.origin));
            (dot(axis, mul(&turned, axis)) + b.inertial.mass * dot(off, off)) / 12.0
        }
        _ => {
            let turned = link.length * link.length / 12.0 * link.share_turn() * other.share_turn();
            b.inertial.mass * (link.overlap(other) - link.share() * other.share() - turned)
        }
    }
}

/// The chain of `arm.urdf_file`.
pub fn chain(cfg: &Config) -> Result<Chain, ConfigError> {
    let name =
        cfg.get("arm.urdf_file")?.as_str().ok_or_else(|| ConfigError::Invalid("arm.urdf_file".into()))?.to_string();
    let text = match BUILTIN.iter().find(|(n, _)| *n == name) {
        Some((_, text)) => text.to_string(),
        None => sim_core::files::read_to_string(&name)
            .map_err(|e| ConfigError::Invalid(format!("arm.urdf_file: {name}: {e}")))?,
    };
    Chain::from_urdf(&text)
}

/// A bar of a parallelogram the URDF leaves out, which does not move as any one of its links does: pinned at `pin` of
/// body `on` (in its frame), it stays parallel to body `turns` and so turns with it; its centre `inertial.com` from the
/// pin and its inertia about its centre in the frame of `turns`. Its points move at v_pin + w_turns x (r - pin)
/// (`Arm::with_bars`): the rod that keeps a palletiser's forearm level is pinned on the forearm's rear lever and stays
/// parallel to the upper arm; the crank that drives it is pinned on the turret and turns with the forearm.
#[derive(Debug, Clone, Copy)]
struct Bar {
    on: usize,
    turns: usize,
    pin: V3,
    inertial: Inertial,
    /// A four-bar's coupler or follower (`four_bar`): its place and turn from the loop's closure, not from `turns`.
    closure: Option<Closure>,
}

/// A planar four-bar the URDF leaves out (`arm.four_bar_*`): a crank point C on body `crank` (at `crank_pin` of its
/// frame) drives a coupler of length l_c to the point T, which a follower of length l_f holds at l_f from its pivot F on
/// body `ground` (`Bar::on`, at `Bar::pin`), all in the plane square to `normal` (in the ground's frame). T from the
/// loop's closure: with d the in-plane part of C - F, D = |d|, e = d / D, cos a = (l_f^2 + D^2 - l_c^2) / (2 l_f D),
/// T = F + l_f (cos a e + branch sin a n x e). Its rates from the loop's Jacobian: in the ground's frame (turning at w_g)
/// C moves at c' = C' - F' - w_g x (C - F); the follower turns at lambda n with lambda = (T - C) . c' / ((T - C) . (n x
/// (T - F))) (the coupler keeps its length), the coupler at mu n with mu = (T'_rel - c') . (n x (T - C)) / l_c^2. Each
/// bar a uniform slender rod from its pin along its x (its mass at its middle, m l^2 / 12 across it).
#[derive(Debug, Clone, Copy)]
struct Closure {
    crank: usize,
    crank_pin: V3,
    normal: V3,
    coupler: f64,
    follower: f64,
    branch: f64,
    /// This bar is the coupler (from C to T); else the follower (from F to T).
    is_coupler: bool,
}

impl Closure {
    /// The loop's point T and the follower's and the coupler's turn rates about n relative to the ground (`Closure`),
    /// with C, F and n; `None` where it does not close.
    fn solve(&self, states: &[BodyState], ground: usize, pin: V3) -> Option<[V3; 7]> {
        let (g, c) = (&states[ground], &states[self.crank]);
        let [tip, crank, pivot, n] = self.geometry(|k| (states[k].rot, states[k].origin), ground, pin)?;
        let speed = |b: &BodyState, at: V3| add(b.velocity, cross(b.spin, sub(at, b.com)));
        let (cv, fv) = (speed(c, crank), speed(g, pivot));
        let (lambda, mu) = self.rates([tip, crank, pivot, n], cv, fv, g.spin);
        Some([tip, crank, pivot, n, [lambda, mu, 0.0], cv, fv])
    }

    /// The loop's point T, the crank point C, the pivot F and the plane's normal n (`Closure`) with body k's frame at
    /// `place(k)`; `None` where it does not close.
    fn geometry(&self, place: impl Fn(usize) -> (M3, V3), ground: usize, pin: V3) -> Option<[V3; 4]> {
        let ((g_rot, g), (c_rot, c)) = (place(ground), place(self.crank));
        let n = mul(&g_rot, self.normal);
        let crank = add(c, mul(&c_rot, self.crank_pin));
        let pivot = add(g, mul(&g_rot, pin));
        let raw = sub(crank, pivot);
        let d = sub(raw, n.map(|v| v * dot(n, raw)));
        let length = dot(d, d).sqrt();
        let e = d.map(|v| v / length);
        let cos = (self.follower.powi(2) + length * length - self.coupler.powi(2)) / (2.0 * self.follower * length);
        if !(cos.abs() <= 1.0) {
            return None;
        }
        let sin = self.branch * (1.0 - cos * cos).sqrt();
        let tip = add(pivot, add(e.map(|v| v * self.follower * cos), cross(n, e).map(|v| v * self.follower * sin)));
        Some([tip, crank, pivot, n])
    }

    /// The loop's Jacobian: with C moving at `cv`, F at `fv` and the ground turning at `wg` (speeds, or a mode's
    /// displacements per unit of its coordinate), the follower's and the coupler's turns about n relative to the ground,
    /// lambda and mu (`Closure`). The bars' absolute turns, wg + (lambda, mu) n, do not depend on the wg taken.
    fn rates(&self, [tip, crank, pivot, n]: [V3; 4], cv: V3, fv: V3, wg: V3) -> (f64, f64) {
        let rel = sub(sub(cv, fv), cross(wg, sub(crank, pivot)));
        let (from_crank, from_pivot) = (sub(tip, crank), sub(tip, pivot));
        let lambda = dot(from_crank, rel) / dot(from_crank, cross(n, from_pivot));
        let tip_rel = cross(n, from_pivot).map(|v| v * lambda);
        let mu = dot(sub(tip_rel, rel), cross(n, from_crank)) / self.coupler.powi(2);
        (lambda, mu)
    }

    /// `rates` and what they change by while no joint accelerates: its two quotients differentiated, the points moving as
    /// their bodies do (`motions`), the normal turning with the ground and T with the follower.
    fn rates_moving(&self, points: [V3; 4], motions: &[BodyMotion], ground: usize) -> ([f64; 2], [f64; 2]) {
        let [tip, crank, pivot, n] = points;
        let ((cv, ca), (fv, fa)) = (motions[self.crank].at(crank), motions[ground].at(pivot));
        let (wg, dwg) = (motions[ground].spin, motions[ground].turning);
        let (lambda, mu) = self.rates(points, cv, fv, wg);
        let (from_crank, from_pivot, dn) = (sub(tip, crank), sub(tip, pivot), cross(wg, n));
        let follower = cross(add(wg, n.map(|v| v * lambda)), from_pivot);
        let (d_from_crank, d_from_pivot) = (sub(add(fv, follower), cv), follower);
        let rel = sub(sub(cv, fv), cross(wg, sub(crank, pivot)));
        let d_rel = sub(sub(ca, fa), add(cross(dwg, sub(crank, pivot)), cross(wg, sub(cv, fv))));
        let (across, d_across) = (cross(n, from_pivot), add(cross(dn, from_pivot), cross(n, d_from_pivot)));
        let d_lambda = (dot(d_from_crank, rel) + dot(from_crank, d_rel)
            - lambda * (dot(d_from_crank, across) + dot(from_crank, d_across)))
            / dot(from_crank, across);
        let apart = sub(across.map(|v| v * lambda), rel);
        let d_apart = sub(add(across.map(|v| v * d_lambda), d_across.map(|v| v * lambda)), d_rel);
        let d_square = add(cross(dn, from_crank), cross(n, d_from_crank));
        let d_mu = (dot(d_apart, cross(n, from_crank)) + dot(apart, d_square)) / self.coupler.powi(2);
        ([lambda, mu], [d_lambda, d_mu])
    }
}

/// The parallelogram's bars (or any rigid piece the URDF leaves out) as bodies of their own: bar i is pinned on the link
/// of the URDF joint `arm.bars_on[i]` (1-based) at `bars_pin_m[3i..3i+3]` of its frame (the array may be empty: the
/// link's origin) and turns with the link of `bars_turns_with[i]` (empty: with the link it is pinned on), its mass
/// `bars_mass_kg[i]`, its centre `bars_com_m[3i..3i+3]` from the pin and its inertia about its centre
/// `bars_inertia_kgm2[6i..6i+6]` (xx, yy, zz, xy, xz, yz; empty: 0), both in the frame of the link it turns with. A bar
/// that turns with the link it is pinned on is a rigid piece of it, merged into it by the parallel axis theorem
/// (`Inertial::merged`); the others are `Bar`s. Empty arrays (the default): no bars.
fn bars(cfg: &Config, chain: &mut Chain) -> Result<Vec<Bar>, ConfigError> {
    let Ok(on) = cfg.f64s("arm.bars_on") else { return four_bar(cfg, chain.len()) };
    let bad = |key: &str| ConfigError::Invalid(format!("arm.{key}"));
    let optional = |key: &str| if cfg.get(key).is_ok() { cfg.f64s(key) } else { Ok(Vec::new()) };
    let (mass, com, inertia) =
        (cfg.f64s("arm.bars_mass_kg")?, cfg.f64s("arm.bars_com_m")?, cfg.f64s("arm.bars_inertia_kgm2")?);
    let (turns, pin) = (optional("arm.bars_turns_with")?, optional("arm.bars_pin_m")?);
    let n = on.len();
    if mass.len() != n || com.len() != 3 * n {
        return Err(bad("bars_mass_kg or arm.bars_com_m"));
    }
    if !inertia.is_empty() && inertia.len() != 6 * n || inertia.iter().any(|v| !v.is_finite()) {
        return Err(bad("bars_inertia_kgm2"));
    }
    if !turns.is_empty() && turns.len() != n {
        return Err(bad("bars_turns_with"));
    }
    if !pin.is_empty() && pin.len() != 3 * n || pin.iter().any(|v| !v.is_finite()) {
        return Err(bad("bars_pin_m"));
    }
    let links = chain.len() as f64;
    let link = |v: f64, key: &str| {
        if v.fract() == 0.0 && v >= 1.0 && v <= links { Ok(v as usize - 1) } else { Err(bad(key)) }
    };
    let mut out = Vec::new();
    for i in 0..n {
        let on = link(on[i], "bars_on")?;
        let turns = if turns.is_empty() { on } else { link(turns[i], "bars_turns_with")? };
        if !(mass[i] >= 0.0 && mass[i].is_finite()) || com[3 * i..3 * i + 3].iter().any(|v| !v.is_finite()) {
            return Err(bad("bars_mass_kg"));
        }
        let j = if inertia.is_empty() { [0.0; 6] } else { std::array::from_fn(|k| inertia[6 * i + k]) };
        let pin = if pin.is_empty() { [0.0; 3] } else { [pin[3 * i], pin[3 * i + 1], pin[3 * i + 2]] };
        let own = Inertial {
            mass: mass[i],
            com: [com[3 * i], com[3 * i + 1], com[3 * i + 2]],
            inertia: [[j[0], j[3], j[4]], [j[3], j[1], j[5]], [j[4], j[5], j[2]]],
        };
        if turns == on {
            let body = &mut chain.bodies[on];
            body.inertial = body.inertial.merged(&own, &[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], pin);
        } else {
            out.push(Bar { on, turns, pin, inertial: own, closure: None });
        }
    }
    out.extend(four_bar(cfg, chain.len())?);
    Ok(out)
}

/// The four-bar of `arm.four_bar_*` (`Closure`), two `Bar`s: its coupler and its follower; none where
/// `arm.four_bar_ground_on` is left out. Keys: `four_bar_ground_on` and `four_bar_crank_on` (URDF joints, 1-based),
/// `four_bar_ground_pin_m` (F) and `four_bar_crank_pin_m` (C) in their links' frames, `four_bar_normal` (the loop's
/// plane's normal in the ground's frame), `four_bar_lengths_m` [l_c, l_f], `four_bar_masses_kg` [m_c, m_f],
/// `four_bar_branch` (+1 or -1: T on the side n x e of the line F to C, or the other); `four_bar_ground_on` 0: none.
fn four_bar(cfg: &Config, links: usize) -> Result<Vec<Bar>, ConfigError> {
    if cfg.get("arm.four_bar_ground_on").is_err() || cfg.f64("arm.four_bar_ground_on")? == 0.0 {
        return Ok(Vec::new());
    }
    let bad = |key: &str| ConfigError::Invalid(format!("arm.four_bar_{key}"));
    let link = |key: &str| -> Result<usize, ConfigError> {
        let v = cfg.f64(&format!("arm.four_bar_{key}"))?;
        if v.fract() == 0.0 && v >= 1.0 && v <= links as f64 { Ok(v as usize - 1) } else { Err(bad(key)) }
    };
    let point = |key: &str| -> Result<V3, ConfigError> {
        match cfg.f64s(&format!("arm.four_bar_{key}"))?[..] {
            [x, y, z] if [x, y, z].iter().all(|v| v.is_finite()) => Ok([x, y, z]),
            _ => Err(bad(key)),
        }
    };
    let (ground, crank, pin, crank_pin, normal) =
        (link("ground_on")?, link("crank_on")?, point("ground_pin_m")?, point("crank_pin_m")?, point("normal")?);
    let size = dot(normal, normal).sqrt();
    let (lengths, masses, branch) =
        (cfg.f64s("arm.four_bar_lengths_m")?, cfg.f64s("arm.four_bar_masses_kg")?, cfg.f64("arm.four_bar_branch")?);
    if !(size > 0.0) || branch.abs() != 1.0 {
        return Err(bad("normal or arm.four_bar_branch"));
    }
    let (&[coupler, follower], &[m_c, m_f]) = (&lengths[..], &masses[..]) else { return Err(bad("lengths_m")) };
    if !(coupler > 0.0 && follower > 0.0 && m_c >= 0.0 && m_f >= 0.0) {
        return Err(bad("lengths_m or arm.four_bar_masses_kg"));
    }
    let rod = |m: f64, l: f64| Inertial {
        mass: m,
        com: [0.5 * l, 0.0, 0.0],
        inertia: [[0.0; 3], [0.0, m * l * l / 12.0, 0.0], [0.0, 0.0, m * l * l / 12.0]],
    };
    let closure =
        Closure { crank, crank_pin, normal: normal.map(|v| v / size), coupler, follower, branch, is_coupler: true };
    Ok(vec![
        Bar { on: ground, turns: ground, pin, inertial: rod(m_c, coupler), closure: Some(closure) },
        Bar {
            on: ground,
            turns: ground,
            pin,
            inertial: rod(m_f, follower),
            closure: Some(Closure { is_coupler: false, ..closure }),
        },
    ])
}

/// effects.bar_elasticity: a parallelogram's rod stretches under the torque it passes. Bar i with an axial stiffness
/// `arm.bars_axial_stiffness_n_m[i]` k (0: rigid) carries the turn of motor joint `arm.bars_carries[i]` (1-based) on a
/// lever of c = |`bars_pin_m`| (its pin's distance from its link's joint), so its k c^2 (N m/rad at that joint) lies in
/// series with that joint's gearbox: K = 1 / (1 / k_g + 1 / (k c^2)), which the dynamics, the held modes and the
/// planner's trains then take. The rod's own mass stays on its bar; the gearbox's damper stays as it was (in parallel
/// with K, not in series with the rod), and so do a stiffness curve's upper segments. A config without the switch has
/// it off.
fn bar_springs(cfg: &Config, joints: &mut [(RotaryJoint, Option<f64>, &str)]) -> Result<(), ConfigError> {
    // With the rocking the rod's spring is the rocking's (`Rocking`), not in series with the gearbox.
    if !switch(cfg, "effects.bar_elasticity")? || switch(cfg, "effects.bar_rocking")? {
        return Ok(());
    }
    let bad = |key: &str| ConfigError::Invalid(format!("arm.{key}"));
    let (stiffness, carries, pins) =
        (cfg.f64s("arm.bars_axial_stiffness_n_m")?, cfg.f64s("arm.bars_carries")?, cfg.f64s("arm.bars_pin_m")?);
    if stiffness.is_empty() {
        return Ok(());
    }
    if carries.len() != stiffness.len() || pins.len() != 3 * stiffness.len() {
        return Err(bad("bars_carries"));
    }
    for (i, (k, motor)) in stiffness.iter().zip(&carries).enumerate() {
        if *k == 0.0 {
            continue;
        }
        let at = *motor as usize;
        if !(*k > 0.0) || motor.fract() != 0.0 || at == 0 || at > joints.len() {
            return Err(bad("bars_axial_stiffness_n_m or arm.bars_carries"));
        }
        let lever = pins[3 * i..3 * i + 3].iter().map(|v| v * v).sum::<f64>();
        if !(lever > 0.0) {
            return Err(bad("bars_pin_m"));
        }
        let gearbox = &mut joints[at - 1].0.gearbox;
        gearbox.stiffness = 1.0 / (1.0 / gearbox.stiffness + 1.0 / (k * lever));
    }
    Ok(())
}

/// A switch a config may leave out (off then).
fn switch(cfg: &Config, key: &str) -> Result<bool, ConfigError> {
    Ok(cfg.get(key).is_ok() && cfg.bool(key)?)
}

/// effects.bar_rocking: the forearm a parallelogram's rod turns rocks on the rod's axial spring as a joint of its own, r,
/// passive, after the motors' joints (before a swinging payload's). The rod is the one bar of `bar_springs` with an
/// axial stiffness k, carrying motor joint `arm.bars_carries` on the lever c = |`bars_pin_m`|: it holds r with k c^2 and
/// damps it with c_a c^2 (`arm.bars_axial_damping_n_s_m`, c_a), where with `effects.bar_elasticity` alone its k c^2 lies
/// in series with the gearbox. r turns the URDF joints as the carried motor joint does (its column of
/// `arm.joint_coupling`: the forearm, and the wrist back, the flange's own levelling being rigid) but not the crank: a
/// bar pinned before the first body r moves turns with the motor joint alone (`Arm::bodies`). The crank's inertia is
/// what tells the motor joint from r (without it their columns of the mass matrix would be equal), so it is required.
#[derive(Debug, Clone)]
struct Rocking {
    /// The URDF joints' turn per radian of r.
    column: Vec<f64>,
    /// The first URDF body r moves.
    first: usize,
    /// k c^2 (N m/rad) and c_a c^2 (N m s/rad).
    stiffness: f64,
    damping: f64,
    /// How far it turns either way before the rod holds it, rad: the clearance of the rod's two worn pins over c (`bar.<n>/joint_loose`),
    /// now and at severity 1.
    play: f64,
    play_at_full: f64,
}

impl Rocking {
    /// The part of the turn `r` that lies in the pins' play, which strains nothing.
    fn idle(&self, r: f64) -> f64 {
        r.clamp(-self.play, self.play)
    }
}

fn rocking(
    cfg: &Config,
    coupling: &Option<Vec<Vec<f64>>>,
    urdf_joints: usize,
    motors: usize,
    bars: &[Bar],
) -> Result<Option<Rocking>, ConfigError> {
    if !switch(cfg, "effects.bar_rocking")? {
        return Ok(None);
    }
    let bad = |key: &str| ConfigError::Invalid(format!("arm.{key} (effects.bar_rocking)"));
    let (stiffness, damping, carries, pins) = (
        cfg.f64s("arm.bars_axial_stiffness_n_m")?,
        cfg.f64s("arm.bars_axial_damping_n_s_m")?,
        cfg.f64s("arm.bars_carries")?,
        cfg.f64s("arm.bars_pin_m")?,
    );
    let sprung: Vec<usize> = (0..stiffness.len()).filter(|&i| stiffness[i] != 0.0).collect();
    // Without a rod there is nothing to rock on, as `bar_springs` has nothing to put in series.
    if sprung.is_empty() {
        return Ok(None);
    }
    let (&[i], true) = (&sprung[..], carries.len() == stiffness.len() && damping.len() == stiffness.len()) else {
        return Err(bad("bars_axial_stiffness_n_m: one rod, and as many bars_carries and bars_axial_damping_n_s_m"));
    };
    let (k, c, motor) = (stiffness[i], damping[i], carries[i]);
    let lever: f64 = pins.get(3 * i..3 * i + 3).map_or(0.0, |p| p.iter().map(|v| v * v).sum());
    if !(k > 0.0 && c >= 0.0 && lever > 0.0) || motor.fract() != 0.0 || motor < 1.0 || motor > motors as f64 {
        return Err(bad("bars_axial_stiffness_n_m, bars_axial_damping_n_s_m, bars_carries or bars_pin_m"));
    }
    let m = motor as usize - 1;
    let column: Vec<f64> = match coupling {
        None => (0..urdf_joints).map(|r| f64::from(u8::from(r == m))).collect(),
        Some(rows) => rows.iter().map(|r| r[m]).collect(),
    };
    let first = column.iter().position(|v| *v != 0.0).ok_or_else(|| bad("bars_carries"))?;
    if !bars.iter().any(|b| b.on < first && b.turns >= first && b.closure.is_none() && b.inertial.mass > 0.0) {
        return Err(bad("bars_on (a crank pinned before the forearm, turning with it)"));
    }
    let play_at_full = sim_components::inject::law(cfg, "pin_clearance_at_full_m")? / lever.sqrt();
    Ok(Some(Rocking { column, first, stiffness: k * lever, damping: c * lever, play: 0.0, play_at_full }))
}

/// The momentum of `bodies` about the base's origin: sum m v and sum c x m v + I w.
fn momentum_of(bodies: &[BodyState]) -> (V3, V3) {
    let (mut linear, mut angular) = ([0.0; 3], [0.0; 3]);
    for b in bodies {
        let p = b.velocity.map(|v| v * b.inertial.mass);
        let turned = matmul(&matmul(&b.rot, &b.inertial.inertia), &transpose(&b.rot));
        linear = add(linear, p);
        angular = add(angular, add(cross(b.com, p), mul(&turned, b.spin)));
    }
    (linear, angular)
}

/// `arm.joint_coupling`: `None` for `[]`; else one row per URDF joint of one factor per motor joint, each motor joint in
/// at least one row.
fn coupling(cfg: &Config, urdf_joints: usize) -> Result<Option<Vec<Vec<f64>>>, ConfigError> {
    let bad = || ConfigError::Invalid("arm.joint_coupling".into());
    let rows = cfg.get("arm.joint_coupling")?.as_array().ok_or_else(bad)?.clone();
    if rows.is_empty() {
        return Ok(None);
    }
    let rows: Vec<Vec<f64>> = rows
        .iter()
        .map(|r| r.as_array().ok_or_else(bad)?.iter().map(|v| v.as_float().ok_or_else(bad)).collect())
        .collect::<Result<_, _>>()?;
    let motors = rows[0].len();
    let used = |k: usize| rows.iter().any(|r| r[k] != 0.0);
    if rows.len() != urdf_joints || motors == 0 || rows.iter().any(|r| r.len() != motors) || !(0..motors).all(used) {
        return Err(bad());
    }
    Ok(Some(rows))
}

/// The two bodies of a payload that swings on the flange: a pivot about the first axis across the line from the flange
/// to the payload's centre, then the payload about the second, its centre `length` along the line. `rot` and `pos` put
/// the frame whose z is that line onto the last body's frame.
fn swing_bodies(rot: M3, pos: V3, payload: &Inertial, length: f64) -> [Body; 2] {
    let body = |name: &str, origin_rot: M3, origin_pos: V3, axis: V3, inertial: Inertial| Body {
        name: name.into(),
        origin_rot,
        origin_pos,
        axis,
        prismatic: false,
        inertial,
        limits: None,
    };
    let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let along = Inertial {
        mass: payload.mass,
        com: [0.0, 0.0, length],
        inertia: matmul(&matmul(&transpose(&rot), &payload.inertia), &rot),
    };
    [
        body("swing-1", rot, pos, [1.0, 0.0, 0.0], Inertial::default()),
        body("swing-2", identity, [0.0; 3], [0.0, 1.0, 0.0], along),
    ]
}

/// A rotation whose third column is the unit vector `z`.
fn frame_along(z: V3) -> M3 {
    let helper = if z[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let x = cross(helper, z);
    let x = x.map(|v| v / dot(x, x).sqrt());
    let y = cross(z, x);
    std::array::from_fn(|r| [x[r], y[r], z[r]])
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    build_chain(cfg, chain(cfg)?, cfg.f64s("arm.gear_ratios")?)
}

/// The arm of `chain`, its joints' gear ratios `ratios`: `build`'s from the URDF file, a machine file's from its joints.
pub fn build_chain(cfg: &Config, chain: Chain, ratios: Vec<f64>) -> Result<Box<dyn Machine>, ConfigError> {
    let (arm, joints, axes) = assemble(cfg, chain, ratios, 0)?;
    machine(cfg, arm, joints, axes)
}

/// The arm, its motors' joints (each with its gear's lever and its unit) and its tool axes.
pub type Assembled = (Arm, Vec<(RotaryJoint, Option<f64>, &'static str)>, Vec<AxisInfo>);

/// `first` the number of the arm's first motor among the machine's.
pub fn assemble(cfg: &Config, mut chain: Chain, ratios: Vec<f64>, first: usize) -> Result<Assembled, ConfigError> {
    let bars = bars(cfg, &mut chain)?;
    let u = chain.len();
    let coupling = coupling(cfg, u)?;
    let n = coupling.as_ref().map_or(u, |c| c[0].len());
    if n == 0 || first + n > MOTOR_IDS.len() {
        return Err(ConfigError::Invalid("arm.urdf_file".into()));
    }
    // The URDF joint that a motor joint is alone in, with its factor: its limits and its kind are the motor joint's.
    let alone = |k: usize| -> Option<(usize, f64)> {
        match &coupling {
            None => Some((k, 1.0)),
            Some(rows) => rows
                .iter()
                .position(|r| r.iter().enumerate().all(|(c, v)| (c == k) == (*v != 0.0)))
                .map(|i| (i, rows[i][k])),
        }
    };
    let prismatic: Vec<bool> = (0..n).map(|k| alone(k).is_some_and(|(i, _)| chain.bodies[i].prismatic)).collect();
    if let Some(rows) = &coupling {
        // A prismatic joint has to be a motor's own.
        let shared = |i: usize| {
            rows[i].iter().filter(|v| **v != 0.0).count() > 1 || rows[i].iter().any(|v| *v != 0.0 && v.abs() != 1.0)
        };
        if (0..u).any(|i| chain.bodies[i].prismatic && shared(i)) {
            return Err(ConfigError::Invalid("arm.joint_coupling".into()));
        }
    }
    if ratios.len() != n || ratios.iter().any(|x| !(*x > 0.0)) {
        return Err(ConfigError::Invalid("arm.gear_ratios".into()));
    }
    let owns: Vec<Config> = (0..n).map(|k| motor_config(cfg, MOTOR_IDS[first + k])).collect::<Result<_, _>>()?;
    let rack = if cfg.get("rack").is_ok() { Some(RackPinion::from_config(cfg)?) } else { None };
    let screw = if rack.is_none() && prismatic.iter().any(|p| *p) { Some(BallScrew::from_config(cfg)?) } else { None };
    // The gearbox lives take a motor's speed through its own `gearbox.ratio` (`analysis::output_rpm`, the motor's table
    // over the shared one), the arm its joint's `arm.gear_ratios`: where a joint with a gearbox (not a screw's coupling)
    // has another, a config that rates those lives is refused, as they would be worked out at another output speed.
    let rates_life = |own: &Config| {
        ["ratings.gearbox_reference_speed_rpm", "ratings.gearbox_gearing_wohler_exponent"]
            .iter()
            .any(|k| own.get(k).is_ok())
    };
    if (0..n).any(|k| {
        !(prismatic[k] && screw.is_some())
            && rates_life(&owns[k])
            && owns[k].f64("gearbox.ratio").ok() != Some(ratios[k])
    }) {
        return Err(ConfigError::Invalid("arm.gear_ratios (each joint's gearbox.<id>.ratio)".into()));
    }
    let mut racks = vec![None; n];
    let track = if cfg.get("track").is_ok() {
        // The guide loads take the first joint's frame as the carriage's: x along the rails, its origin between the
        // four blocks.
        if !prismatic[0] || coupling.is_some() || chain.bodies[0].axis != [1.0, 0.0, 0.0] {
            return Err(ConfigError::Invalid("track (the first joint slides along its frame's x)".into()));
        }
        // A config from before the rack's side (16 November 2026) has it on +y with its line through the centre.
        let side = if cfg.get("track.rack_side").is_ok() { cfg.f64("track.rack_side")? } else { 1.0 };
        if side.abs() != 1.0 {
            return Err(ConfigError::Invalid("track.rack_side".into()));
        }
        let lever = if cfg.get("track.rack_lever_m").is_ok() { cfg.non_negative("track.rack_lever_m")? } else { 0.0 };
        Some((cfg.positive("track.block_spacing_m")?, cfg.positive("track.rail_spacing_m")?, side, lever))
    } else {
        None
    };
    let strain_waves = (0..n)
        .map(|k| {
            if !prismatic[k] && owns[k].get("strain_wave").is_ok() {
                StrainWave::from_config(&owns[k]).map(Some)
            } else {
                Ok(None)
            }
        })
        .collect::<Result<Vec<_>, _>>()?;
    let (mut joints, mut axes) = (Vec::new(), Vec::new());
    for k in 0..n {
        let own = &owns[k];
        // What a prismatic joint moves at least: the bodies beyond it, without the payload (the damper of its screw's or
        // rack's spring, `Converter::apply_back`).
        let beyond: f64 = alone(k).map_or(0.0, |(i, _)| chain.bodies[i..].iter().map(|b| b.inertial.mass).sum());
        let (mut joint, lever) = match (&screw, &rack, prismatic[k]) {
            (_, Some(rack), true) => {
                // The pinion on the gearbox's output, as on the rack axis (`slide`), the ratio arm.gear_ratios'.
                let mut joint = RotaryJoint::linear_from_config(own)?;
                joint.gearbox.ratio = ratios[k];
                joint.coupled = ratios[k] == 1.0;
                rack.converter().apply_to(own, &mut joint, beyond)?;
                joint.gearbox.loose.end = sim_core::LooseEnd::Pinion;
                racks[k] =
                    Some((rack.clone(), joint.extra_efficiency, own.f64("ratings.shaft_max_radial_load_n").ok()));
                (joint, Some(rack.radius()))
            }
            (Some(screw), _, true) => {
                // The screw sits on the motor's shaft through a coupling: no gear, no gear losses or inertia.
                if ratios[k] != 1.0 {
                    return Err(ConfigError::Invalid("arm.gear_ratios".into()));
                }
                let mut joint = RotaryJoint::linear_from_config(own)?;
                joint.gearbox.ratio = 1.0;
                joint.gearbox.efficiency = 1.0;
                joint.coupled = true;
                joint.rotor_inertia = own.positive("motor.rotor_inertia_kgm2")?;
                screw.converter(screw.softest_position()).apply_to(own, &mut joint, beyond)?;
                if own.bool("effects.joint_friction")? {
                    joint.friction.coulomb += screw.preload_torque() * screw.ratio();
                    if joint.friction.presliding > 0.0 {
                        joint.friction.stiction += screw.preload_torque() * screw.ratio();
                    }
                }
                (joint, Some(1.0 / screw.ratio()))
            }
            _ => {
                let mut joint = RotaryJoint::from_config(own)?;
                joint.gearbox.ratio = ratios[k];
                joint.coupled = ratios[k] == 1.0;
                (joint, None)
            }
        };
        if let Some((i, factor)) = alone(k)
            && let Some((low, high)) = chain.bodies[i].limits
        {
            joint.range = if factor > 0.0 { (low / factor, high / factor) } else { (high / factor, low / factor) };
        }
        let unit = if prismatic[k] { "m" } else { "rad" };
        axes.push(axis(cfg, AXIS_IDS[first + k], JOINT_KEYS[first + k], unit, joint.range)?);
        joints.push((joint, lever, unit));
    }
    bar_springs(cfg, &mut joints)?;

    let offset = cfg.f64s("arm.payload_offset_m")?;
    let &[x, y, z] = &offset[..] else { return Err(ConfigError::Invalid("arm.payload_offset_m".into())) };
    let inertia = cfg.f64s("arm.payload_inertia_kgm2")?;
    let &[ixx, iyy, izz, ixy, ixz, iyz] = &inertia[..] else {
        return Err(ConfigError::Invalid("arm.payload_inertia_kgm2".into()));
    };
    let on = cfg.bool("effects.payload")?;
    let tensor = [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]].map(|r| r.map(|v| if on { v } else { 0.0 }));
    // In the tip frame, then turned into the last body's.
    let in_tip = Inertial { mass: payload(cfg, "arm.payload_kg")?, com: [x, y, z], inertia: tensor };
    let payload = Inertial {
        mass: in_tip.mass,
        com: add(chain.tip_pos, mul(&chain.tip_rot, in_tip.com)),
        inertia: matmul(&matmul(&chain.tip_rot, &in_tip.inertia), &transpose(&chain.tip_rot)),
    };
    let mut moving = chain.clone();
    let swing = if cfg.bool("effects.payload_swing")? {
        let length = dot(offset_v(&offset), offset_v(&offset)).sqrt();
        if !(length > 0.0) {
            return Err(ConfigError::Invalid("arm.payload_offset_m (the swing's length)".into()));
        }
        let rot = matmul(&chain.tip_rot, &frame_along(offset_v(&offset).map(|v| v / length)));
        moving.bodies.extend(swing_bodies(rot, chain.tip_pos, &payload_about(&in_tip, &chain.tip_rot), length));
        Some((
            cfg.non_negative("arm.payload_swing_stiffness_nm_rad")?,
            cfg.non_negative("arm.payload_swing_damping_nm_s_rad")?,
        ))
    } else {
        None
    };

    let max_condition = cfg.positive("workspace.max_condition_number")?;
    let (mut bending, reaction) = bent_links(cfg, &chain)?;
    // The parallelograms: a bar pinned on a body before a bent link that turns with a body beyond it drives that body's
    // turn from before the link, so the link's bend in the joints' plane moves the body and all beyond it with the
    // link's tip without turning them (`BentLink::held_from`, `field`); the bars' own fields `bar_field`.
    for link in bending.iter_mut().filter(|l| l.in_plane) {
        link.held_from = bars
            .iter()
            .filter(|b| b.on < link.body && link.body < b.turns)
            .map(|b| b.turns)
            .min()
            .unwrap_or(usize::MAX);
    }
    let rocking = rocking(cfg, &coupling, u, n, &bars)?;
    let mut arm = Arm {
        chain,
        moving,
        payload,
        swing,
        first,
        g: gravity(cfg)?,
        attached: true,
        payload_share: 1.0,
        coupling,
        ratios: joints.iter().map(|(j, ..)| j.ratio()).collect(),
        spinning: joints
            .iter()
            .enumerate()
            .map(|(k, (j, ..))| if strain_waves[k].is_some() { -j.spin() } else { j.spin() })
            .collect(),
        prismatic,
        screw,
        racks,
        track,
        strain_waves,
        required_life: required_life(cfg),
        built: Vec::new(),
        max_condition,
        tool: Tool::Joints,
        bending,
        tubes: cfg.f64s("link_bending.outer_diameter_m").unwrap_or_default(),
        walls: cfg.f64s("link_bending.wall_m").unwrap_or_default(),
        reaction,
        bars,
        rocking,
        angular_limits: None,
        angular_keys: [Vec::new(), Vec::new()],
        failures: None,
    };
    arm.built = arm.chain.bodies.iter().map(|b| b.inertial).collect();
    // The bending modes' masses are taken at zero joints (`flex_modes`), where a four-bar on them must be regular: a
    // loop at a dead point there (open, or its Jacobian singular) has no field.
    if !arm.bending.is_empty() && arm.flex_modes().iter().any(|m| !m.mass.is_finite()) {
        return Err(ConfigError::Invalid(
            "arm.four_bar_* (at a dead point at zero joints, with effects.link_bending)".into(),
        ));
    }
    if !arm.reaction {
        arm.ritz();
    }
    arm.failures = Some(Box::new(Failures::of(cfg, &arm)?));
    if cfg.bool("kinematics.tool_space")? {
        let refuse = || ConfigError::Invalid("kinematics.tool_space".into());
        let names = cfg.get("kinematics.tool_axes")?.as_array().ok_or_else(refuse)?.clone();
        let picked: Vec<usize> = names
            .iter()
            .map(|v| match v.as_str() {
                Some("j1") => Some(FIRST_JOINT),
                s => s.and_then(|s| POSE_AXES.iter().position(|(id, ..)| *id == s)),
            })
            .collect::<Option<_>>()
            .ok_or_else(|| ConfigError::Invalid("kinematics.tool_axes".into()))?;
        let scara = (picked == [0, 1, 2, 5] && arm.coupling.is_none())
            .then(|| -> Result<Option<Scara>, ConfigError> {
                let elbow = match cfg.get("kinematics.elbow")?.as_str() {
                    Some("right") => 1.0,
                    Some("left") => -1.0,
                    _ => return Err(ConfigError::Invalid("kinematics.elbow".into())),
                };
                Ok(Scara::new(&arm.chain, elbow))
            })
            .transpose()?
            .flatten();
        let ids: Vec<(&'static str, &'static str, &'static str)> = match scara {
            Some(s) => {
                arm.tool = Tool::Scara(s);
                SCARA_AXES
                    .iter()
                    .enumerate()
                    .map(|(k, (id, key))| (*id, *key, if k < 3 { "m" } else { "rad" }))
                    .collect()
            }
            None => {
                let home = cfg.f64s("kinematics.home_joints")?;
                if home.len() != n {
                    return Err(ConfigError::Invalid("kinematics.home_joints".into()));
                }
                let fk = |q: &[f64]| arm.tip(q);
                let full = arm.full(&home);
                let length = turn_length(arm.chain.tip(&full).1, arm.chain.frames(&full)[1.min(u - 1)].1);
                let mut pose = Pose::new(&fk, home, picked.clone(), length, max_condition).ok_or_else(refuse)?;
                // Absent in a config written before 27 December 2026.
                match cfg.get("kinematics.orientation_from").map(|v| v.as_str()) {
                    Ok(Some("home")) => pose = pose.turned_from_home(&fk),
                    Ok(Some("zero")) | Err(_) => {}
                    Ok(_) => return Err(ConfigError::Invalid("kinematics.orientation_from".into())),
                }
                match cfg.get("kinematics.redundancy")?.as_str() {
                    Some("home") => {}
                    Some("joint_limits") => {
                        pose = pose.away_from_limits(&joints.iter().map(|j| j.0.range).collect::<Vec<_>>());
                    }
                    _ => return Err(ConfigError::Invalid("kinematics.redundancy".into())),
                }
                arm.tool = Tool::Pose(pose);
                // The per-axis limits bound the rotation vector's rates; the spin they allow is bounded by these.
                let least = |key: &str| -> Result<Option<f64>, ConfigError> {
                    let turns = picked.iter().filter(|a| (3..6).contains(*a));
                    turns
                        .map(|&a| cfg.f64(&format!("axis.{}.{key}", POSE_AXES[a].0)))
                        .try_fold(None, |m: Option<f64>, v| v.map(|v| Some(m.map_or(v, |m| m.min(v)))))
                };
                if let (Some(v), Some(a)) = (least("max_velocity_rad_s")?, least("max_acceleration_rad_s2")?) {
                    arm.angular_limits = Some([v, a]);
                    let turns: Vec<&str> =
                        picked.iter().filter(|a| (3..6).contains(*a)).map(|&a| POSE_AXES[a].0).collect();
                    arm.angular_keys = ["max_velocity_rad_s", "max_acceleration_rad_s2"]
                        .map(|key| turns.iter().map(|id| format!("axis.{id}.{key}")).collect());
                }
                let first = (AXIS_IDS[0], JOINT_KEYS[0], if arm.prismatic[0] { "m" } else { "rad" });
                picked.iter().map(|&a| if a == FIRST_JOINT { first } else { POSE_AXES[a] }).collect()
            }
        };
        let m = ids.len();
        let (min, max) = (cfg.f64s("workspace.tool_min")?, cfg.f64s("workspace.tool_max")?);
        if min.len() != m || max.len() != m || min.iter().zip(&max).any(|(a, b)| !(a < b)) {
            return Err(ConfigError::Invalid("workspace.tool_min".into()));
        }
        axes = ids
            .iter()
            .enumerate()
            .map(|(k, (id, key, unit))| axis(cfg, id, key, unit, (min[k], max[k])))
            .collect::<Result<_, _>>()?;
    }
    Ok((arm, joints, axes))
}

fn offset_v(offset: &[f64]) -> V3 {
    [offset[0], offset[1], offset[2]]
}

/// The payload's inertia about its centre turned from the tip frame into the last body's (its centre is the swing's).
fn payload_about(in_tip: &Inertial, tip_rot: &M3) -> Inertial {
    Inertial { inertia: matmul(&matmul(tip_rot, &in_tip.inertia), &transpose(tip_rot)), ..*in_tip }
}

/// Joints whose working values the dynamics keep on the stack (`room`); a longer chain takes the heap.
const ROOM: usize = 10;

impl Arm {
    /// Whether a payload hangs on its flange.
    pub fn carries(&self) -> bool {
        self.attached && self.payload.mass > 0.0
    }
    /// The dynamics of the chain `moving` and the bars, M_c and h_c over the chain's joints, taken to the mechanism's
    /// joints q (qm = T q): M = T^T M_c T, h = T^T h_c. A bar pinned before the rocking's first body (the crank) turns with
    /// the motor joint alone: it goes by the joints without the rocking, and by T without its column (`Rocking`).
    fn dynamics_through(&self, moving: &Chain, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let (all, l, n) = (q.len(), moving.len(), self.ratios.len());
        mass[..all * all].fill(0.0);
        bias[..all].fill(0.0);
        let apart = |bar: &&Bar| self.rocking.as_ref().is_some_and(|r| all > n && bar.on < r.first);
        room::<f64, { 3 * ROOM + 3 * ROOM * ROOM }, _>(3 * l + l * l + 2 * l * all, |numbers| {
            let (qm, rest) = numbers.split_at_mut(l);
            let (qdm, rest) = rest.split_at_mut(l);
            let (hc, rest) = rest.split_at_mut(l);
            let (mc, rest) = rest.split_at_mut(l * l);
            let (t, mt) = rest.split_at_mut(l * all);
            for (rc, t) in t.iter_mut().enumerate() {
                *t = self.joint_share(rc / all, rc % all);
            }
            let chain_joints = |t: &[f64], v: &[f64], out: &mut [f64]| {
                for (out, row) in out.iter_mut().zip(t.chunks(all)) {
                    *out = row.iter().zip(v).map(|(t, v)| t * v).sum();
                }
            };
            let mut add_share = |t: &[f64], mc: &[f64], hc: &[f64]| {
                for (mt, row) in mt.chunks_mut(all).zip(mc.chunks(l)) {
                    for (j, mt) in mt.iter_mut().enumerate() {
                        *mt = row.iter().enumerate().map(|(c, m)| m * t[c * all + j]).sum();
                    }
                }
                for i in 0..all {
                    bias[i] += (0..l).map(|r| t[r * all + i] * hc[r]).sum::<f64>();
                    for j in 0..all {
                        mass[i * all + j] += (0..l).map(|r| t[r * all + i] * mt[r * all + j]).sum::<f64>();
                    }
                }
            };
            room::<BodyMotion, ROOM, _>(l, |motions| {
                chain_joints(t, q, qm);
                chain_joints(t, qd, qdm);
                let seen = if self.bars.is_empty() { &mut [][..] } else { &mut motions[..] };
                moving.dynamics_with(qm, qdm, self.g, self.extra(), mc, hc, seen);
                self.bars.iter().filter(|b| !apart(b)).for_each(|bar| self.bar_dynamics(bar, motions, mc, hc));
                add_share(t, mc, hc);
                if self.bars.iter().any(|b| apart(&b)) {
                    t.iter_mut().skip(n).step_by(all).for_each(|t| *t = 0.0);
                    chain_joints(t, q, qm);
                    chain_joints(t, qd, qdm);
                    moving.motions(qm, qdm, motions);
                    mc.fill(0.0);
                    hc.fill(0.0);
                    self.bars.iter().filter(apart).for_each(|bar| self.bar_dynamics(bar, motions, mc, hc));
                    add_share(t, mc, hc);
                }
            });
        });
    }

    /// T: how far the moving chain's joint `r` turns per unit of the mechanism's joint `c`, the motors' through the
    /// coupling, the rocking's through its column, the swing's one to one.
    fn joint_share(&self, r: usize, c: usize) -> f64 {
        let (n, rocks, u) = (self.ratios.len(), self.rocks(), self.chain.len());
        match (&self.coupling, &self.rocking) {
            (Some(rows), _) if r < u && c < n => rows[r][c],
            (None, _) if r < u && c < n => f64::from(u8::from(r == c)),
            (_, Some(rock)) if r < u && c == n => rock.column[r],
            _ if r >= u && c >= n + rocks => f64::from(u8::from(r - u == c - n - rocks)),
            _ => 0.0,
        }
    }

    /// The URDF's joints at the motors' joints `q`, with the rocking where `q` has it (`Rocking`; a swinging payload's
    /// joints after it are left out).
    fn full<'q>(&self, q: &'q [f64]) -> Cow<'q, [f64]> {
        let n = self.ratios.len();
        if self.coupling.is_none() && self.rocking.is_none() {
            return Cow::Borrowed(&q[..self.chain.len()]);
        }
        let mut out: Vec<f64> = match &self.coupling {
            None => q[..self.chain.len()].to_vec(),
            Some(rows) => rows.iter().map(|r| r.iter().zip(&q[..n]).map(|(c, v)| c * v).sum()).collect(),
        };
        if let (Some(r), Some(rocked)) = (&self.rocking, q.get(n)) {
            out.iter_mut().zip(&r.column).for_each(|(o, c)| *o += c * rocked);
        }
        Cow::Owned(out)
    }

    /// How many passive joints come before a swinging payload's: the rocking's.
    fn rocks(&self) -> usize {
        usize::from(self.rocking.is_some())
    }

    /// The flange's orientation and position at the motors' joints.
    fn tip(&self, q: &[f64]) -> (M3, V3) {
        self.tip_by(q, |chain, full| chain.tip(full))
    }

    /// `tip` by `tip`, which gives a chain's at its joints.
    fn tip_by(&self, q: &[f64], tip: impl FnOnce(&Chain, &[f64]) -> (M3, V3)) -> (M3, V3) {
        let at = tip(&self.chain, &self.full(q));
        if self.tips() { self.tipped(q, at) } else { at }
    }

    /// The payload fixed to the last body, the share of it carried; on the swing it is the swing's body instead.
    fn extra(&self) -> Option<Inertial> {
        if self.cut().is_some() {
            return None;
        }
        let Inertial { mass, com, inertia } = self.payload;
        let share = self.payload_share;
        (share > 0.0 && mass > 0.0 && self.swing.is_none()).then(|| Inertial {
            mass: share * mass,
            com,
            inertia: inertia.map(|row| row.map(|v| share * v)),
        })
    }

    /// The moving chain's joints at all of the mechanism's joints (the motors', the rocking's, then the swing's).
    fn moving_joints(&self, q: &[f64]) -> Vec<f64> {
        let mut out = self.full(q).into_owned();
        out.extend(&q[(self.ratios.len() + self.rocks()).min(q.len())..]);
        out
    }

    /// The chain the dynamics are of (with the swing's bodies while they carry the payload; `extra` is the payload
    /// otherwise) and its joints at the mechanism's joints `q`, the swing's at rest where `q` has the motors' only.
    fn loaded(&self, q: &[f64]) -> (&Chain, Vec<f64>) {
        let chain = self.dynamic_chain();
        let mut joints = self.moving_joints(q);
        joints.resize(chain.len(), 0.0);
        (chain, joints)
    }

    /// The bodies of the chain the dynamics are of at the mechanism's joints `q` and speeds `qd` (`loaded`).
    fn states(&self, q: &[f64], qd: &[f64]) -> Vec<BodyState> {
        let ((chain, q), (_, qd)) = (self.loaded(q), self.loaded(qd));
        chain.body_states(&q, &qd, self.extra())
    }

    /// The bodies at the mechanism's joints `q` and speeds `qd` (`states`) and after them each bar of its own
    /// (`with_bars`). With the rocking a bar pinned before the first body it moves (the crank) takes the bodies as they
    /// are without it: it turns with the motor joint alone (`Rocking`).
    fn bodies(&self, q: &[f64], qd: &[f64]) -> Vec<BodyState> {
        let n = self.ratios.len();
        let still = match &self.rocking {
            Some(_) if q.len() > n && (q[n] != 0.0 || qd[n] != 0.0) => {
                let held = |v: &[f64]| -> Vec<f64> {
                    v.iter().enumerate().map(|(i, x)| if i == n { 0.0 } else { *x }).collect()
                };
                Some(self.states(&held(q), &held(qd)))
            }
            _ => None,
        };
        self.with_bars(self.states(q, qd), still.as_deref())
    }

    /// `states` (the chain's bodies) and after them each bar of its own (`Bar`): its pin on its body moving at
    /// v_pin = v_c + w x (pin - c) of that body, the bar turning with w' of the body it stays parallel to, its centre at
    /// pin + R' c_bar moving at v_pin + w' x (centre - pin). A bar pinned before the rocking's first body from `still`
    /// where given (`bodies`).
    fn with_bars(&self, mut states: Vec<BodyState>, still: Option<&[BodyState]>) -> Vec<BodyState> {
        for bar in &self.bars {
            let state = match (still, &self.rocking) {
                (Some(still), Some(r)) if bar.on < r.first => Self::bar_state(bar, still),
                _ => Self::bar_state(bar, &states),
            };
            states.push(state);
        }
        states
    }

    /// One bar's state (`with_bars`) from the chain's bodies `states`.
    fn bar_state(bar: &Bar, states: &[BodyState]) -> BodyState {
        if let Some(c) = &bar.closure {
            return match c.solve(states, bar.on, bar.pin) {
                Some([tip, crank, pivot, n, [lambda, mu, _], cv, fv]) => {
                    let (start, speed, rate, length) =
                        if c.is_coupler { (crank, cv, mu, c.coupler) } else { (pivot, fv, lambda, c.follower) };
                    let x = sub(tip, start).map(|v| v / length);
                    let y = cross(n, x);
                    let rot = [[x[0], y[0], n[0]], [x[1], y[1], n[1]], [x[2], y[2], n[2]]];
                    let spin = add(states[bar.on].spin, n.map(|v| v * rate));
                    let com = add(start, x.map(|v| v * 0.5 * length));
                    let velocity = add(speed, cross(spin, sub(com, start)));
                    BodyState { inertial: bar.inertial, rot, origin: start, axis: [0.0; 3], com, velocity, spin }
                }
                None => BodyState {
                    inertial: bar.inertial,
                    rot: [[f64::NAN; 3]; 3],
                    origin: [f64::NAN; 3],
                    axis: [0.0; 3],
                    com: [f64::NAN; 3],
                    velocity: [f64::NAN; 3],
                    spin: [f64::NAN; 3],
                },
            };
        }
        let (a, b) = (&states[bar.on], &states[bar.turns]);
        let pin = add(a.origin, mul(&a.rot, bar.pin));
        let at_pin = add(a.velocity, cross(a.spin, sub(pin, a.com)));
        let com = add(pin, mul(&b.rot, bar.inertial.com));
        let velocity = add(at_pin, cross(b.spin, sub(com, pin)));
        BodyState { inertial: bar.inertial, rot: b.rot, origin: pin, axis: [0.0; 3], com, velocity, spin: b.spin }
    }

    /// Whether `bar` goes by the joints without the rocking (`dynamics_through`), of `all` joints.
    fn goes_apart(&self, bar: &Bar, all: usize) -> bool {
        self.rocking.as_ref().is_some_and(|r| all > self.ratios.len() && bar.on < r.first)
    }

    /// `joint_share`, without the rocking's where `held`.
    fn share_in(&self, held: bool, r: usize, c: usize) -> f64 {
        if held && c == self.ratios.len() { 0.0 } else { self.joint_share(r, c) }
    }

    /// How the bodies of the chain the dynamics are of move at the mechanism's joints `q` and speeds `qd`, to `f`: with
    /// the rocking (`held` false), and where a bar goes by the joints without it, those too (`goes_apart`).
    fn each_pass(&self, q: &[f64], qd: &[f64], mut f: impl FnMut(bool, &[BodyMotion])) {
        let (chain, all) = (self.dynamic_chain(), q.len());
        let l = chain.len();
        for held in [false, true] {
            if held && !self.bars.iter().any(|b| self.goes_apart(b, all)) {
                break;
            }
            room::<BodyMotion, ROOM, _>(l, |motions| {
                room::<f64, { 2 * ROOM }, _>(2 * l, |at| {
                    let (qm, qdm) = at.split_at_mut(l);
                    for r in 0..l {
                        let of = |v: &[f64]| (0..all).map(|c| self.share_in(held, r, c) * v[c]).sum::<f64>();
                        (qm[r], qdm[r]) = (of(q), of(qd));
                    }
                    chain.motions(qm, qdm, motions);
                });
                f(held, motions);
            });
        }
    }

    /// The chain the dynamics are of: with the swing's bodies while they carry the payload.
    fn dynamic_chain(&self) -> &Chain {
        let detached_swing = self.swing.is_some() && !(self.attached && self.payload.mass > 0.0);
        if detached_swing { &self.chain } else { &self.moving }
    }

    /// Body `k` of that chain, the payload with the last where it is fixed there, moving by `motions`.
    fn link_carried(&self, motions: &[BodyMotion], k: usize) -> Carried {
        let (on, own) = (&motions[k], self.dynamic_chain().inertial(k, self.extra()));
        let com = add(on.origin, mul(&on.rot, own.com));
        let inertia = matmul(&matmul(&on.rot, &own.inertia), &transpose(&on.rot));
        Carried { mass: own.mass, inertia, com, velocity: on.at(com).0, spin: on.spin }
    }

    /// A bar's share of the chain's mass matrix and bias (l x l and l, over the URDF's joints), by Kane's equations: with
    /// v = sum J_v,j q_j' its centre's velocity and w = sum J_w,j q_j' its turn, M_ij += m J_v,i . J_v,j + J_w,i . I J_w,j
    /// and h_i += J_v,i . m (a0 + g z) + J_w,i . (I a0_w + w x I w), a0 and a0_w its accelerations at q'' = 0 and I its
    /// inertia in the base frame (`bar_motion`).
    fn bar_dynamics(&self, bar: &Bar, motions: &[BodyMotion], mass: &mut [f64], bias: &mut [f64]) {
        let l = motions.len();
        room::<(V3, V3), ROOM, _>(l, |columns| {
            let Some((body, a0, turning)) = Self::bar_motion(bar, motions, columns) else {
                mass.fill(f64::NAN);
                bias.fill(f64::NAN);
                return;
            };
            let (m, inertia, spin) = (body.mass, body.inertia, body.spin);
            let force = [m * a0[0], m * a0[1], m * (a0[2] + self.g)];
            let moment = add(mul(&inertia, turning), cross(spin, mul(&inertia, spin)));
            // (A joint beyond the bar does not move it.)
            let still = |c: &(V3, V3)| *c == ([0.0; 3], [0.0; 3]);
            for (i, (vi, wi)) in columns.iter().enumerate().filter(|(_, c)| !still(c)) {
                bias[i] += dot(*vi, force) + dot(*wi, moment);
                let turned = mul(&inertia, *wi);
                for (j, (vj, wj)) in columns.iter().enumerate().filter(|(_, c)| !still(c)) {
                    mass[i * l + j] += m * dot(*vi, *vj) + dot(turned, *wj);
                }
            }
        });
    }

    /// A bar where the chain's bodies move by `motions`, the accelerations a0 and a0_w at q'' = 0 of its centre and its
    /// turn, and per joint what a unit of its speed gives both (J_v, J_w) into `columns`. A joint moves the bar's pin as
    /// it moves the body it is on and turns the bar as it turns the body it stays parallel to; a four-bar's bars turn as
    /// the loop has them (`Closure::rates`, `rates_moving`), `None` where it does not close.
    fn bar_motion(bar: &Bar, motions: &[BodyMotion], columns: &mut [(V3, V3)]) -> Option<(Carried, V3, V3)> {
        let on = &motions[bar.on];
        let still = ([0.0; 3], [0.0; 3]);
        let column = |j: usize, body: usize, p: V3| if j <= body { motions[j].column(p) } else { still };
        let (rot, spin, turning, a0, com, velocity);
        if let Some(c) = &bar.closure {
            let points = c.geometry(|k| (motions[k].rot, motions[k].origin), bar.on, bar.pin)?;
            let [tip, crank, pivot, n] = points;
            let (rates, d_rates) = c.rates_moving(points, motions, bar.on);
            let (k, start, body, length) =
                if c.is_coupler { (1, crank, c.crank, c.coupler) } else { (0, pivot, bar.on, c.follower) };
            let x = sub(tip, start).map(|v| v / length);
            let y = cross(n, x);
            let half = x.map(|v| 0.5 * length * v);
            rot = [[x[0], y[0], n[0]], [x[1], y[1], n[1]], [x[2], y[2], n[2]]];
            let turned = |ground: V3, rate: f64| add(ground, n.map(|v| v * rate));
            spin = turned(on.spin, rates[k]);
            turning = add(turned(on.turning, d_rates[k]), cross(on.spin, n).map(|v| v * rates[k]));
            let (from, start_a0) = motions[body].at(start);
            let (follower, _) = on.at(pivot);
            let tip_speed = add(follower, cross(turned(on.spin, rates[0]), sub(tip, pivot)));
            a0 = add(start_a0, add(cross(turning, half), cross(spin, sub(tip_speed, from).map(|v| 0.5 * v))));
            (com, velocity) = (add(start, half), add(from, cross(spin, half)));
            for (j, out) in columns.iter_mut().enumerate() {
                let ((cv, _), (fv, wg)) = (column(j, c.crank, crank), column(j, bar.on, pivot));
                let (lambda, mu) = c.rates(points, cv, fv, wg);
                let turn = turned(wg, if c.is_coupler { mu } else { lambda });
                *out = (add(if c.is_coupler { cv } else { fv }, cross(turn, half)), turn);
            }
        } else {
            let with = &motions[bar.turns];
            let pin = add(on.origin, mul(&on.rot, bar.pin));
            let arm = mul(&with.rot, bar.inertial.com);
            let (pin_speed, pin_a0) = on.at(pin);
            (rot, spin, turning) = (with.rot, with.spin, with.turning);
            a0 = add(pin_a0, add(cross(turning, arm), cross(spin, cross(spin, arm))));
            (com, velocity) = (add(pin, arm), add(pin_speed, cross(spin, arm)));
            for (j, out) in columns.iter_mut().enumerate() {
                let turn = column(j, bar.turns, pin).1;
                *out = (add(column(j, bar.on, pin).0, cross(turn, arm)), turn);
            }
        }
        let inertia = matmul(&matmul(&rot, &bar.inertial.inertia), &transpose(&rot));
        Some((Carried { mass: bar.inertial.mass, inertia, com, velocity, spin }, a0, turning))
    }

    /// Over the bodies of `states`, each with its fields (`field`): per mode its momentum p = sum m t . v + r . I w,
    /// its load by gravity Q_g = sum m t . g, and the modal masses M_d = sum m t_i . t_j + r_i . I r_j (modes x modes,
    /// row by row, `own_extra` on the diagonal).
    fn modal(&self, states: &[BodyState]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        self.modal_in(states, &self.fields(states))
    }

    /// Every mode's `field` on every body of `states` (none before its link), the bars' (`bar_field`) after them: `states`
    /// as `with_bars` gives them.
    fn fields(&self, states: &[BodyState]) -> Vec<Vec<(V3, V3)>> {
        self.bending.iter().map(|l| self.fields_of(l, states)).collect()
    }

    /// One mode's `field` on every body of `states` and bar after them (`fields`).
    fn fields_of(&self, l: &BentLink, states: &[BodyState]) -> Vec<(V3, V3)> {
        if self.dead(l) {
            return vec![([0.0; 3], [0.0; 3]); states.len()];
        }
        let bodies = states.len() - self.bars.len();
        (0..states.len())
            .map(|k| match k {
                _ if k >= bodies => bar_field(l, &states[..bodies], &self.bars[k - bodies], &states[k]),
                _ if k < l.body => ([0.0; 3], [0.0; 3]),
                _ => field(l, states, k),
            })
            .collect()
    }

    /// The bending two-way at the bodies `states` with their `fields` (effects.link_bending_reaction). With M the masses
    /// of all shapes there, K their stiffnesses (each its own, `TIP_HELD`) and Q the weights' load on them (`modal`), the
    /// coordinates are the amplitudes of each bend's first shape and of the twists; the second shapes follow them, x = D d,
    /// as the lowest modes of K x = w^2 M x have them. D from the masses beside the coordinates, K_2 x_2 = w^2 (M x)_2 with
    /// w^2 = (D^T M D)^-1 D^T K D, taken twice from D with no second shape (an improved reduction: O'Callahan, "A procedure
    /// for an improved reduced system (IRS) model", 1989). The links' lowest frequency is then the exact beams' within
    /// 0.5 % whatever they carry, with as many coordinates as one shape a bend has.
    ///
    /// What the weights bend the shapes beside D's span has no inertia: r, with which all of the links' static deflection
    /// is that under their loads, K^-1 Q = D d + r at rest, and the potential of both
    /// V = -d . D^T Q + d . D^T K D d / 2 - r . Q / 2.
    fn lean(&self, states: &[BodyState], fields: &[Vec<(V3, V3)>]) -> Lean {
        let (momentum, load, mass) = self.modal_in(states, fields);
        let n = self.bending.len();
        let (kept, second): (Vec<usize>, Vec<usize>) = (0..n).partition(|&i| !self.bending[i].second);
        let steps = self.steps(&mass, &kept, &second);
        let f = kept.len();
        let mut follow = vec![0.0; n * f];
        kept.iter().enumerate().for_each(|(a, &i)| follow[i * f + a] = 1.0);
        for (row, &i) in steps.last.chunks(f).zip(&second) {
            follow[i * f..(i + 1) * f].copy_from_slice(row);
        }
        let within = |m: &[f64]| times(&turned(&follow, f), m, n);
        let stiffness = within(&self.stiff(&follow, f));
        let on = within(&load);
        let taken = invert(&stiffness, f).map_or_else(|| vec![f64::NAN; f], |give| times(&give, &on, f));
        let rest = times(&follow, &taken, f);
        let still: Vec<f64> = (0..n).map(|i| load[i] / self.bending[i].stiffness - rest[i]).collect();
        Lean {
            mass: within(&times(&mass, &follow, n)),
            stiffness,
            momentum: within(&momentum),
            sunk: -0.5 * dot_all(&still, &load),
            load: on,
            taken,
            still,
            follow,
            steps,
        }
    }

    /// K x: each shape's stiffness times its row of the n x f `x`.
    fn stiff(&self, x: &[f64], f: usize) -> Vec<f64> {
        x.iter().enumerate().map(|(at, x)| self.bending[at / f].stiffness * x).collect()
    }

    /// The two steps of `lean` from the masses `mass` of all shapes, `kept` and `second` their indices.
    fn steps(&self, mass: &[f64], kept: &[usize], second: &[usize]) -> Steps {
        let (n, f) = (self.bending.len(), kept.len());
        let block = |rows: &[usize], cols: &[usize]| -> Vec<f64> {
            rows.iter().flat_map(|r| cols.iter().map(move |c| mass[r * n + c])).collect()
        };
        let own = |at: &[usize]| -> Vec<f64> { at.iter().map(|&i| self.bending[i].stiffness).collect() };
        let (across, seconds, hold) = (block(second, kept), block(second, second), own(second));
        let give = |m: &[f64]| invert(m, f).unwrap_or_else(|| vec![f64::NAN; f * f]);
        let first_give = give(&block(kept, kept));
        let mut stiff = vec![0.0; f * f];
        own(kept).iter().enumerate().for_each(|(a, k)| stiff[a * (f + 1)] = *k);
        let first_square = times(&first_give, &stiff, f);
        let first = held_by(&hold, times(&across, &first_square, f), f);
        // N = M_21 + M_22 S, D^T M D = M_11 + M_12 S + S^T N, D^T K D = K_1 + S^T K_2 S.
        let mut moved = times(&seconds, &first, second.len());
        moved.iter_mut().zip(&across).for_each(|(m, a)| *m += a);
        let back = turned(&first, f);
        let mut whole = block(kept, kept);
        for part in [times(&turned(&across, f), &first, second.len()), times(&back, &moved, second.len())] {
            whole.iter_mut().zip(part).for_each(|(w, p)| *w += p);
        }
        let pulled: Vec<f64> = first.iter().enumerate().map(|(at, s)| hold[at / f] * s).collect();
        stiff.iter_mut().zip(times(&back, &pulled, second.len())).for_each(|(k, p)| *k += p);
        let square_give = give(&whole);
        let square = times(&square_give, &stiff, f);
        let last = held_by(&hold, times(&moved, &square, f), f);
        Steps { across, seconds, first_give, first_square, first, moved, square_give, square, last }
    }

    /// How the bending's potential at the coordinates `d` hangs on the masses: P, n x n, with dV = -y . dQ + P : dM for the
    /// amplitudes y = D d + r. By the steps of `lean` backwards: with e = d - (D^T K D)^-1 D^T Q (at rest 0), D^T K r = 0
    /// makes dV = -y . dQ + dS : (K_2 S e d^T - K_2 r_2 e^T), S the second shapes' rows of D.
    fn pull_on_masses(&self, lean: &Lean, d: &[f64]) -> Vec<f64> {
        let (n, f) = (self.bending.len(), d.len());
        let (kept, second): (Vec<usize>, Vec<usize>) = (0..n).partition(|&i| !self.bending[i].second);
        let m = second.len();
        if m == 0 {
            return vec![0.0; n * n];
        }
        let Steps { across, seconds, first_give, first_square, first, moved, square_give, square, last } = &lean.steps;
        let e: Vec<f64> = d.iter().zip(&lean.taken).map(|(d, t)| d - t).collect();
        // K_2^-1 of the weight on dS.
        let lifted = times(last, &e, f);
        let p: Vec<f64> =
            (0..m * f).map(|at| lifted[at / f] * d[at % f] - lean.still[second[at / f]] * e[at % f]).collect();
        let both = |a: &[f64]| -> Vec<f64> { a.iter().zip(turned(a, f)).map(|(a, b)| a + b).collect() };
        let (square_back, first_back) = (turned(square, f), turned(first, f));
        let by_square = times(&p, &square_back, f);
        let z = times(square_give, &times(&turned(moved, f), &p, m), f);
        let x = times(&z, &square_back, f);
        // The weight on dS of the first step, over K_2.
        let mut q = times(seconds, &by_square, m);
        q.iter_mut().zip(times(moved, &both(&x), f)).for_each(|(q, v)| *q -= v);
        let hold: Vec<f64> = second.iter().map(|&i| self.bending[i].stiffness).collect();
        let mut q = held_by(&hold, q, f);
        q.iter_mut().zip(times(first, &both(&z), f)).for_each(|(q, v)| *q += v);
        let by_first = times(&q, &turned(first_square, f), f);
        let on_first = times(first_give, &times(&turned(across, f), &by_first, m), f);
        let (left, seconds_on) = (times(first, &x, f), times(&by_square, &first_back, f));
        let right = times(&x, &first_back, f);
        let corner = times(&left, &first_back, f);
        let mut out = vec![0.0; n * n];
        for (a, &i) in kept.iter().enumerate() {
            kept.iter().enumerate().for_each(|(b, &j)| out[i * n + j] = -on_first[a * f + b] - x[a * f + b]);
            second.iter().enumerate().for_each(|(b, &j)| out[i * n + j] = -right[a * m + b]);
        }
        for (a, &i) in second.iter().enumerate() {
            for (b, &j) in kept.iter().enumerate() {
                out[i * n + j] = by_square[a * f + b] + by_first[a * f + b] - left[a * f + b];
            }
            second.iter().enumerate().for_each(|(b, &j)| out[i * n + j] = seconds_on[a * m + b] - corner[a * m + b]);
        }
        out
    }

    /// `lean` at the mechanism's joints `q` and speeds `qd`.
    fn lean_at(&self, q: &[f64], qd: &[f64]) -> Lean {
        let states = self.bodies(q, qd);
        self.lean(&states, &self.fields(&states))
    }

    /// Every shape's amplitude at joints q, the modes' coordinates `d`: two-way what follows them and the weights' static
    /// part (`lean`); one-way the shapes are the modes.
    fn amplitudes(&self, q: &[f64], d: &[f64]) -> Vec<f64> {
        if !self.reaction {
            return d.to_vec();
        }
        let lean = self.lean_at(q, &vec![0.0; q.len()]);
        times(&lean.follow, d, d.len()).iter().zip(&lean.still).map(|(x, r)| x + r).collect()
    }

    /// The flange at joints q and its move and turn by the bending shapes' amplitudes `amps`: each moves the flange with its
    /// tip and turns it with its slope.
    fn bent_flange(&self, q: &[f64], amps: &[f64]) -> ((M3, V3), V3, V3) {
        let full = self.full(q);
        let frames = self.chain.frames(&full);
        let (flange_rot, flange) = self.chain.tip(&full);
        let (mut moved, mut turned) = ([0.0; 3], [0.0; 3]);
        for (link, d) in self.bending.iter().zip(amps) {
            let (tip_by, turn_by) = (link.tip(), link.tip_turn());
            let (rot, origin) = frames[link.body];
            let tip = add(origin, mul(&rot, link.dir.map(|v| v * link.length)));
            // A flange a parallelogram holds against the mode moves with the tip and does not turn (`held_from`).
            let held = frames.len() > link.held_from;
            let turn = mul(&rot, link.turn).map(|v| if held { 0.0 } else { v * turn_by * d });
            let swing = cross(turn, sub(flange, tip));
            moved = add(moved, add(mul(&rot, link.across).map(|v| v * tip_by * d), swing));
            turned = add(turned, turn);
        }
        ((flange_rot, flange), moved, turned)
    }

    /// The tool's move by the bending shapes' amplitudes `amps` at joints q (`bent_flange`, `Mechanism::flex_shift`).
    fn bend_shift(&self, q: &[f64], amps: &[f64], out: &mut [f64]) {
        out.iter_mut().for_each(|o| *o = 0.0);
        if matches!(self.tool, Tool::Joints) {
            return;
        }
        let ((flange_rot, flange), moved, turned) = self.bent_flange(q, amps);
        match &self.tool {
            Tool::Scara(_) => {
                out[..3].copy_from_slice(&moved);
                out[3] = turned[2];
            }
            // The tool's axes of the bent flange less those of the straight one, whichever of the six they are.
            Tool::Pose(p) => {
                let (mut bent, mut straight) = (vec![0.0; out.len()], vec![0.0; out.len()]);
                p.forward(&|_: &[f64]| (matmul(&exp(turned), &flange_rot), add(flange, moved)), q, &mut bent);
                p.forward(&|_: &[f64]| (flange_rot, flange), q, &mut straight);
                out.iter_mut().zip(bent.iter().zip(&straight)).for_each(|(o, (b, s))| *o = b - s);
            }
            Tool::Joints => {}
        }
    }

    /// `modal` with the fields worked out already (the bodies where they were, at other speeds).
    fn modal_in(&self, states: &[BodyState], fields: &[Vec<(V3, V3)>]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let (p, gravity) = self.driven(states, fields);
        (p, gravity, self.masses(states, fields))
    }

    /// `modal`'s p and Q_g alone.
    fn driven(&self, states: &[BodyState], fields: &[Vec<(V3, V3)>]) -> (Vec<f64>, Vec<f64>) {
        let (mut p, mut gravity) = (vec![0.0; fields.len()], vec![0.0; fields.len()]);
        for (k, b) in states.iter().enumerate() {
            let m = b.inertial.mass;
            // I w = R (I_body (R^T w)).
            let spin = mul(&b.rot, mul(&b.inertial.inertia, mul(&transpose(&b.rot), b.spin)));
            for (i, field) in fields.iter().enumerate() {
                let (t, r) = field[k];
                p[i] += m * dot(t, b.velocity) + dot(r, spin);
                gravity[i] -= m * self.g * t[2];
            }
        }
        (p, gravity)
    }

    /// `modal`'s M_d alone.
    fn masses(&self, states: &[BodyState], fields: &[Vec<(V3, V3)>]) -> Vec<f64> {
        let f = self.bending.len();
        let mut mass = vec![0.0; f * f];
        for (k, b) in states.iter().enumerate() {
            let back = transpose(&b.rot);
            for i in 0..f {
                let (t, r) = fields[i][k];
                let (push, turn) =
                    (t.map(|v| v * b.inertial.mass), mul(&b.rot, mul(&b.inertial.inertia, mul(&back, r))));
                for j in 0..=i {
                    let (u, s) = fields[j][k];
                    mass[i * f + j] += dot(push, u) + dot(turn, s);
                }
            }
        }
        for i in 0..f {
            for j in 0..i {
                mass[j * f + i] = mass[i * f + j];
            }
        }
        for (i, link) in self.bending.iter().enumerate() {
            if self.dead(link) {
                mass[i * f + i] = self.dead_mass(i);
                continue;
            }
            for (j, other) in self.bending.iter().enumerate() {
                if (link.body, link.kind) == (other.body, other.kind) {
                    mass[i * f + j] += own_extra(link, other, states);
                }
            }
        }
        mass
    }

    /// Each bend's two shapes (`bent_links`) turned into the pair's Ritz modes at zero joints, where `flex_modes` takes
    /// the masses: with M and K the pair's 2 x 2 of `modal` and `BentLink::stiffness_with`, det(K - l M) = 0 and
    /// (K - l M) x = 0, the new shapes x_1 w_1 + x_2 w_2 uncoupled there in mass and stiffness (so that the one-way
    /// modes, each on its own, are the pair's). The lower scaled to a tip deflection of 1, the higher to int w^2 =
    /// 33/140, the static shape's.
    fn ritz(&mut self) {
        let zero = vec![0.0; self.ratios.len()];
        let mass = self.modal(&self.bodies(&zero, &zero)).2;
        let f = self.bending.len();
        for i in 0..f.saturating_sub(1) {
            let (a, b, j) = (self.bending[i], self.bending[i + 1], i + 1);
            if a.second || !b.second {
                continue;
            }
            let (sa, sb) = (a.shape, b.shape);
            let m = [mass[i * f + i], mass[i * f + j], mass[j * f + j]];
            let k = [a.stiffness_with(&a), a.stiffness_with(&b), b.stiffness_with(&b)];
            let (qa, qb, qc) =
                (m[0] * m[2] - m[1] * m[1], k[0] * m[2] + k[2] * m[0] - 2.0 * k[1] * m[1], k[0] * k[2] - k[1] * k[1]);
            let root = (qb * qb - 4.0 * qa * qc).max(0.0).sqrt();
            for (slot, l) in [(i, 2.0 * qc / (qb + root)), (j, (qb + root) / (2.0 * qa))] {
                let rows = [[k[0] - l * m[0], k[1] - l * m[1]], [k[1] - l * m[1], k[2] - l * m[2]]];
                let row = if rows[0][0].hypot(rows[0][1]) >= rows[1][0].hypot(rows[1][1]) { rows[0] } else { rows[1] };
                let shape: [f64; 2] = std::array::from_fn(|c| row[1] * sa[c] - row[0] * sb[c]);
                let link = BentLink { shape, second: slot == j, ..a };
                let scale = if slot == i { 1.0 / link.tip() } else { (33.0 / 140.0 / link.overlap(&link)).sqrt() };
                let link = BentLink { shape: shape.map(|v| v * scale), ..link };
                self.bending[slot] = BentLink { stiffness: link.stiffness_with(&link), ..link };
            }
        }
    }

    /// Two-way, the bends' first shapes, each with a static part of its own beside its coordinate (`lean`).
    fn statics(&self) -> impl Iterator<Item = &BentLink> {
        self.bending.iter().filter(|l| self.reaction && l.has_static())
    }

    /// The unit axis motor joint `k`'s rotor spins about in the base frame, for the bodies `bodies`, positive where the
    /// joint moves forward: its joint's axis; a rack's motor standing upright on the carriage, its pinion turning about
    /// the vertical against the rack on the side s of the rails (`track.rack_side`): the pinion's teeth on that side
    /// stand still against the rack, v + w z x (s r y) = 0, so w = s v / r about z.
    fn rotor_axis(&self, bodies: &[BodyState], k: usize) -> V3 {
        let body = &bodies[self.motor_body(k)];
        self.rotor_axis_on(&body.rot, body.axis, k)
    }

    /// `rotor_axis` for the body turned by `rot`, its joint's axis `axis`.
    fn rotor_axis_on(&self, rot: &M3, axis: V3, k: usize) -> V3 {
        let side = self.track.map_or(1.0, |t| t.2);
        if self.racks[k].is_some() { mul(rot, [0.0, 0.0, side]) } else { axis }
    }

    /// Which way joint `k`'s rotor turns about `rotor_axis` as the joint moves forward: against it ahead of a strain wave.
    fn rotor_sense(&self, k: usize) -> f64 {
        if self.strain_waves[k].is_some() { -1.0 } else { 1.0 }
    }
    /// The URDF joint (body) whose axis motor joint `k`'s motor turns about: the first it moves.
    fn motor_body(&self, k: usize) -> usize {
        match &self.coupling {
            None => k,
            Some(rows) => rows.iter().position(|r| r[k] != 0.0).unwrap_or(0),
        }
    }

    /// `[track]`: the load of the carriage's guides from the chain's reaction at its first joint, for the guide verdicts.
    /// What the base passes to the chain (carriage and all it carries, the payload with it) is the rate of the chain's
    /// momentum less gravity's pull: F = dP/dt + sum m g z, M_O = dH_O/dt + sum c x m g z about the base's origin (P and
    /// H by central differences of +-1 us along q' and q'', as `flex_loads`), taken to the carriage's origin between the
    /// blocks, M = M_O - o x F, and into its frame. Its x along the rails is the drive's; the rest the four blocks at
    /// (+-l/2, +-w/2) share as rigid supports: each carries F_z / 4 + M_x / (2 w) s_y - M_y / (2 l) s_x on its rail and
    /// F_y / 4 + M_z / (2 l) s_x across it (s the block's signs), its load the sum of both magnitudes (the catalogue's
    /// equivalent load with equal ratings both ways). Reported as the most loaded block's times the four blocks, so that
    /// the guide verdicts, which share the load equally among the set (`GUIDE_CARRIAGES`) and rate the set as one
    /// (`catalog` `parts.axis`), judge that block.
    /// The rack on the side s (`track.rack_side`, +1 or -1 along the carriage's y) at the lever l (`track.rack_lever_m`)
    /// takes part of what the base passes: the base's force F_y is the blocks' plus the rack's, and the rack's is the
    /// helical pinion's separating force F tan(alpha) / cos(beta) pushing the carriage off the rack, -s of it, so the
    /// blocks' F_y is the chain's plus s of it; the rack's push F_x, at y = s l, turns the carriage by -s l F_x about z,
    /// which the blocks carry as M_z + s l F_x (F_x the chain's reaction along the rails, the drive's).
    /// The motors' rotors are part of what the carriage carries: each spins at its ratio times its joint's speed about
    /// its axis (`rotor_axis`), its angular momentum J r q' along that axis (J the rotors' `spinning`) is in H_O, so that the rate of H_O has the
    /// gyroscopic moment (the axis turning with its body) and the reaction of the rotor's own acceleration. The load is
    /// on the four blocks `[track]` describes (`GUIDE_CARRIAGES`), the first joint's carriage being the only guided one.
    fn guide_load(&self, q: &[f64], qd: &[f64], qdd: &[f64]) -> f64 {
        let Some((along, across, side, lever)) = self.track else { return 0.0 };
        let h = 1e-6;
        let momentum = |s: f64| {
            let q: Vec<f64> = q.iter().zip(qd).map(|(q, v)| q + s * v).collect();
            let qd: Vec<f64> = qd.iter().zip(qdd).map(|(v, a)| v + s * a).collect();
            let bodies = self.bodies(&q, &qd);
            let (p, mut h) = momentum_of(&bodies);
            for k in 0..self.ratios.len() {
                h = add(h, self.rotor_axis(&bodies, k).map(|a| a * self.spinning[k] * self.ratios[k] * qd[k]));
            }
            (p, h)
        };
        let ((p0, h0), (p1, h1)) = (momentum(-h), momentum(h));
        let rate = |a: V3, b: V3| -> V3 { std::array::from_fn(|i| (b[i] - a[i]) / (2.0 * h)) };
        let (mut force, mut moment) = (rate(p0, p1), rate(h0, h1));
        let states = self.bodies(q, qd);
        for b in &states {
            let lift = [0.0, 0.0, b.inertial.mass * self.g];
            force = add(force, lift);
            moment = add(moment, cross(b.com, lift));
        }
        let carriage = &states[0];
        let back = transpose(&carriage.rot);
        let (mut f, mut m) = (mul(&back, force), mul(&back, sub(moment, cross(carriage.origin, force))));
        m[2] += side * lever * f[0];
        // The helical pinion also pushes the carriage off the rack, across the rails (as `rack.<id>.radial_load` counts it).
        if let Some((r, efficiency, _)) = &self.racks[0] {
            let teeth = RackPinion::feed_force(f[0], qd[0], *efficiency);
            f[1] += side * (r.radial_load(teeth).powi(2) - teeth * teeth).max(0.0).sqrt();
        }
        let block = |sx: f64, sy: f64| {
            (f[2] / 4.0 + sy * m[0] / (2.0 * across) - sx * m[1] / (2.0 * along)).abs()
                + (f[1] / 4.0 + sx * m[2] / (2.0 * along)).abs()
        };
        let most =
            [block(1.0, 1.0), block(1.0, -1.0), block(-1.0, 1.0), block(-1.0, -1.0)].into_iter().fold(0.0, f64::max);
        GUIDE_CARRIAGES * most
    }

    /// The joints at a tool pose and their Jacobian's condition number there (`tool::Scara::condition`,
    /// `tool::Pose::condition`); `None` out of reach.
    fn solved(&self, tool: &[f64]) -> Option<(Vec<f64>, f64)> {
        let mut q = vec![0.0; self.ratios.len()];
        let fk = |q: &[f64]| self.whole_tip(q);
        match &self.tool {
            Tool::Joints => None,
            Tool::Scara(s) => Mechanism::inverse(self, tool, &mut q).then(|| (q.clone(), s.condition(&q))),
            Tool::Pose(p) => p.inverse(&fk, tool, &mut q).then(|| (q.clone(), p.condition(&fk, &q))),
        }
    }
}

impl Mechanism for Arm {
    /// The URDF's chain with the payload on its last body. The links stay stiff, as in the rigid model.
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        use sim_core::model::{AxisJoint, Body, Joint, Model};
        if self.coupling.is_some() || !self.bars.is_empty() || self.swing.is_some() || self.cut().is_some() {
            return Err("error-export-coupled");
        }
        let body = |(k, b): (usize, &sim_components::rigid::Body)| Body {
            name: b.name.clone(),
            parent: k.checked_sub(1),
            rot: b.origin_rot,
            pos: b.origin_pos,
            mass: b.inertial.mass,
            com: b.inertial.com,
            inertia: b.inertial.inertia,
            joint: Joint::Axis(AxisJoint { axis: b.axis, sliding: b.prismatic, ..Default::default() }),
            payload: false,
        };
        let mut bodies: Vec<Body> = self.moving.bodies.iter().enumerate().map(body).collect();
        if let Some(Inertial { mass, com, inertia }) = self.extra() {
            bodies.push(Body::payload(bodies.len() - 1, mass, com, inertia));
        }
        Ok(Model { gravity: self.g, bodies, ..Default::default() })
    }
    fn as_it_is(&self) -> Option<Self> {
        Some(self.clone())
    }
    /// The bodies' (`Chain::momentum` of the chain the dynamics are of, the payload with the last or on the swing) and
    /// each motor's rotor spinning about the axis of the joint it turns (`motor_body`, `rotor_axis`), its momentum the
    /// rotors' `spinning` at the motor's speed.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<sim_core::FrameMomentum> {
        let mut f = sim_core::FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let add_body = |f: &mut sim_core::FrameMomentum, body: &Carried| {
            sim_components::base::add_point(f, body.mass, body.com, body.velocity);
            sim_components::base::add_inertia(f, &body.inertia);
            f.angular = add(f.angular, mul(&body.inertia, body.spin));
        };
        self.each_pass(q, qd, |held, motions| {
            for k in (0..motions.len()).filter(|_| !held) {
                add_body(&mut f, &self.link_carried(motions, k));
            }
            for bar in self.bars.iter().filter(|b| self.goes_apart(b, q.len()) == held) {
                match Self::bar_motion(bar, motions, &mut []) {
                    Some((body, ..)) => add_body(&mut f, &body),
                    None => f.linear = [f64::NAN; 3],
                }
            }
            for (k, spin) in rotor_spin.iter().enumerate().filter(|_| !held) {
                let body = &motions[self.motor_body(k)];
                let axis = self.rotor_axis_on(&body.rot, body.axis, k);
                f.angular = add(f.angular, axis.map(|a| self.rotor_sense(k) * a * spin));
            }
        });
        Some(f)
    }

    /// Each body and bar by its Jacobian (as `Chain::mass_matrix` and `bar_dynamics` have it), over the chain's joints and
    /// from there to the mechanism's (`joint_share`); a rotor on the joint it turns about, whose momentum the bodies'
    /// turns swing round.
    fn on_base(
        &self,
        q: &[f64],
        qd: &[f64],
        rotor_spin: &[f64],
        nu: Option<&[f64; 6]>,
        joints: &mut [OnBase],
        rotors: &mut [OnBase],
    ) -> bool {
        let add_body = |body: &Carried, columns: &[(V3, V3)], shares: &mut [OnBase]| {
            let (force, moment) = nu.map_or(([0.0; 3], [0.0; 3]), |nu| body.turning(nu));
            for (share, column) in shares.iter_mut().zip(columns) {
                share.add(&OnBase {
                    momentum: body.momentum(*column),
                    force: dot(column.0, force) + dot(column.1, moment),
                });
            }
        };
        self.each_pass(q, qd, |held, motions| {
            let l = motions.len();
            room::<OnBase, ROOM, _>(l, |shares| {
                room::<(V3, V3), ROOM, _>(l, |columns| {
                    for k in (0..l).filter(|_| !held) {
                        let body = self.link_carried(motions, k);
                        columns.iter_mut().zip(&motions[..=k]).for_each(|(c, joint)| *c = joint.column(body.com));
                        add_body(&body, &columns[..=k], shares);
                    }
                    for bar in self.bars.iter().filter(|b| self.goes_apart(b, q.len()) == held) {
                        match Self::bar_motion(bar, motions, columns) {
                            Some((body, ..)) => add_body(&body, columns, shares),
                            None => shares.fill(OnBase { momentum: [f64::NAN; 6], force: f64::NAN }),
                        }
                    }
                });
                for (k, rotor) in rotors.iter_mut().enumerate().filter(|_| !held) {
                    let body = self.motor_body(k);
                    let axis = self.rotor_axis_on(&motions[body].rot, motions[body].axis, k);
                    let axis = axis.map(|a| self.rotor_sense(k) * a);
                    let w = nu.map_or([0.0; 3], |nu| [nu[3], nu[4], nu[5]]);
                    // W . (w x a) against the rotor; against the joints the couple that turns its momentum with W.
                    rotor.momentum = [0.0, 0.0, 0.0, axis[0], axis[1], axis[2]];
                    rotor.force = dot(w, cross(motions[body].spin, axis));
                    let couple = cross(w, axis.map(|a| a * rotor_spin[k]));
                    for (share, joint) in shares.iter_mut().zip(&motions[..=body]).filter(|(_, j)| !j.prismatic) {
                        share.force += dot(joint.axis, couple);
                    }
                }
                for (r, from) in shares.iter().enumerate() {
                    joints
                        .iter_mut()
                        .enumerate()
                        .for_each(|(c, joint)| joint.add(&from.times(self.share_in(held, r, c))));
                }
            });
        });
        true
    }

    /// Per mode the diagonal of `modal`'s M_d at zero joints: the link's own mass spread along it (m int w^2) and
    /// everything the chain carries beyond it at its tip, with its turning inertia (a swinging payload too); a bend's
    /// pair is uncoupled there (`ritz`). Two-way that of the coordinates (`lean`), their stiffnesses there likewise. The
    /// damping 2 zeta sqrt(m k).
    fn flex_modes(&self) -> Vec<FlexMode> {
        let zero = vec![0.0; self.ratios.len()];
        let states = self.bodies(&zero, &zero);
        let two_way = self.reaction.then(|| self.lean(&states, &self.fields(&states)));
        let whole = two_way.as_ref().map_or_else(|| self.modal(&states).2, |l| l.mass.clone());
        let modes: Vec<&BentLink> = self.bending.iter().filter(|l| !(self.reaction && l.second)).collect();
        let f = modes.len();
        modes
            .into_iter()
            .enumerate()
            .map(|(i, l)| {
                let mass = whole[i * f + i];
                let stiffness = two_way.as_ref().map_or(l.stiffness, |t| t.stiffness[i * f + i]);
                let damping = 2.0 * l.damping_ratio * (mass * stiffness).sqrt();
                let kind = match (l.kind, l.second) {
                    (FlexKind::Bend, true) => FlexKind::BendSecond,
                    (FlexKind::BendAcross, true) => FlexKind::BendAcrossSecond,
                    (kind, _) => kind,
                };
                FlexMode { link: l.body, mass, stiffness, damping, kind }
            })
            .collect()
    }

    /// Across each bending link the load on its mode: Q_g - dp/dt of `modal` (gravity's load less the rate of the mode's
    /// momentum, the bodies beyond it whole and its own body's share of the mode), p's rate by central differences over
    /// +-1 us along q' and q'' (`FlexCoupling`'s F with B q'' in it). A swinging payload as if fixed where it hangs.
    fn flex_loads(&self, q: &[f64], qd: &[f64], qdd: &[f64], out: &mut [f64]) {
        let h = 1e-6;
        let at = |s: f64| {
            let q: Vec<f64> = q.iter().zip(qd).map(|(q, v)| q + s * v).collect();
            let qd: Vec<f64> = qd.iter().zip(qdd).map(|(v, a)| v + s * a).collect();
            self.modal(&self.bodies(&q, &qd))
        };
        let ((_, gravity, _), (behind, ..), (ahead, ..)) = (at(0.0), at(-h), at(h));
        for (i, load) in out.iter_mut().enumerate() {
            *load = gravity[i] - (ahead[i] - behind[i]) / (2.0 * h);
        }
    }

    /// effects.link_bending_reaction: `FlexCoupling` from `lean`. B's column j is p at unit speed of joint j; B' q' and
    /// M_d' by central differences over +-1 us along q'; G_j = -dV/dq_j, V the bending's potential with the coordinates held
    /// (`lean`), from the fields' rates at unit speed of joint j (`field_rate`).
    fn flex_coupling(&self, q: &[f64], qd: &[f64], d: &[f64], dd: &[f64]) -> Option<FlexCoupling> {
        if !self.reaction {
            return None;
        }
        let (h, all) = (1e-6, q.len());
        let (n, f) = (self.bending.len(), d.len());
        let now = self.bodies(q, qd);
        let fields = self.fields(&now);
        let lean = self.lean(&now, &fields);
        let along = |s: f64| self.lean_at(&q.iter().zip(qd).map(|(q, v)| q + s * v).collect::<Vec<_>>(), qd);
        let (behind, ahead) = (along(-h), along(h));
        let force = (0..f)
            .map(|i| {
                let changing: f64 = (0..f).map(|k| (ahead.mass[i * f + k] - behind.mass[i * f + k]) * dd[k]).sum();
                lean.load[i] - (ahead.momentum[i] - behind.momentum[i] + 0.5 * changing) / (2.0 * h)
            })
            .collect();
        let (mut coupling, mut joint) = (vec![0.0; f * all], vec![0.0; all]);
        // V's change with the joints, -y . dQ + P : dM (`pull_on_masses`), gathered per shape b and body k as the weights
        // on how the body's t and r of that shape change: m (y_b g z + 2 sum_a P_ab t_a) and 2 I sum_a P_ab r_a, and per
        // body the torque that its inertia's turning takes.
        let pull = self.pull_on_masses(&lean, d);
        let bent: Vec<f64> = times(&lean.follow, d, f).iter().zip(&lean.still).map(|(x, r)| x + r).collect();
        let bodies = now.len() - self.bars.len();
        let mut weights = vec![([0.0; 3], [0.0; 3]); n * now.len()];
        let mut torques = vec![[0.0; 3]; now.len()];
        for (k, b) in now.iter().enumerate() {
            let (back, m) = (transpose(&b.rot), b.inertial.mass);
            let inertia = |v: V3| mul(&b.rot, mul(&b.inertial.inertia, mul(&back, v)));
            for (i, own) in fields.iter().enumerate() {
                let (mut t, mut r) = ([0.0; 3], [0.0; 3]);
                for (a, other) in fields.iter().enumerate() {
                    let by = 0.5 * (pull[a * n + i] + pull[i * n + a]);
                    (t, r) = (add(t, other[k].0.map(|v| v * by)), add(r, other[k].1.map(|v| v * by)));
                }
                let turned = inertia(r);
                torques[k] = add(torques[k], sub(cross(inertia(own[k].1), r), cross(own[k].1, turned)));
                let force = add(t.map(|v| 2.0 * m * v), [0.0, 0.0, m * self.g * bent[i]]);
                weights[k * n + i] = (force, turned.map(|v| 2.0 * v));
            }
        }
        for j in 0..all {
            let unit: Vec<f64> = (0..all).map(|c| f64::from(u8::from(c == j))).collect();
            let states = self.bodies(q, &unit);
            let column = times(&turned(&lean.follow, f), &self.driven(&states, &fields).0, n);
            (0..f).for_each(|i| coupling[i * all + j] = column[i]);
            let mut change: f64 = torques.iter().zip(&states).map(|(t, b)| dot(*t, b.spin)).sum();
            for (i, link) in self.bending.iter().enumerate().filter(|(_, l)| !self.dead(l)) {
                for k in link.body..bodies {
                    let (force, torque) = weights[k * n + i];
                    let turning = cross(states[link.body].spin, fields[i][k].1);
                    change += dot(force, field_rate(link, &states, k)) + dot(torque, turning);
                }
            }
            // The bars' fields' rates along joint j by central differences over +-1 us at its unit speed.
            if !self.bars.is_empty() {
                let at = |s: f64| {
                    self.fields(&self.bodies(&q.iter().zip(&unit).map(|(q, u)| q + s * u).collect::<Vec<_>>(), &unit))
                };
                let (behind, ahead) = (at(-h), at(h));
                for k in bodies..states.len() {
                    for i in 0..n {
                        let ((force, torque), (a, b)) = (weights[k * n + i], (ahead[i][k], behind[i][k]));
                        change += (dot(force, sub(a.0, b.0)) + dot(torque, sub(a.1, b.1))) / (2.0 * h);
                    }
                }
            }
            joint[j] = -change;
        }
        let potential = lean.sunk - dot_all(d, &lean.load);
        let Lean { mass, stiffness, momentum, .. } = lean;
        Some(FlexCoupling { mass, stiffness, coupling, momentum, force, joint, potential })
    }

    /// The flange moves with each bending link's tip and turns with its slope, by w(1) d across it and by w'(1) d / L
    /// about dir x across, about the tip (a twist: about the link's line by d), two-way with the shapes that follow the
    /// coordinates (`lean`). In joint space the tool is the joints, which the bending does not move.
    fn flex_shift(&self, q: &[f64], d: &[f64], out: &mut [f64]) {
        if self.reaction && !matches!(self.tool, Tool::Joints) {
            let follow = self.lean_at(q, &vec![0.0; q.len()]).follow;
            return self.bend_shift(q, &times(&follow, d, d.len()), out);
        }
        self.bend_shift(q, d, out);
    }

    fn bent_tool(&self, q: &[f64], d: &[f64]) -> [V3; 3] {
        let ((_, flange), moved, turned) = self.bent_flange(q, &self.amplitudes(q, d));
        [flange, moved, turned]
    }

    /// The tool's move by the weights' static part of the bending beside the coordinates (`lean`) at joints q.
    fn static_shift(&self, q: &[f64], out: &mut [f64]) {
        if !self.reaction || self.g == 0.0 || matches!(self.tool, Tool::Joints) {
            out.iter_mut().for_each(|o| *o = 0.0);
            return;
        }
        self.bend_shift(q, &self.lean_at(q, &vec![0.0; q.len()]).still, out);
    }

    /// The moving chain's, taken to the motors' joints where the URDF's are coupled to them: with q_urdf = C q,
    /// M = C^T M_urdf C and h = C^T h_urdf (C constant, so no term of its own; the coupling's forces do no work). The
    /// parallelogram's bars where the config has them (`arm.bars_*`, `bars`): a rigid piece of a link merged into it,
    /// a bar of its own with its share (`bar_dynamics`).
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let all = q.len();
        let detached_swing = self.swing.is_some() && !(self.attached && self.payload.mass > 0.0);
        let moving = if detached_swing { &self.chain } else { &self.moving };
        let (n, rocks) = (self.ratios.len(), self.rocks());
        if self.coupling.is_none() && self.rocking.is_none() && self.bars.is_empty() && all == moving.len() {
            // The moving chain's joints are the mechanism's own.
            moving.dynamics(q, qd, self.g, self.extra(), mass, bias);
        } else {
            self.dynamics_through(moving, q, qd, mass, bias);
        }
        if detached_swing {
            // shortcut: without the payload the swing's joints carry nothing: a unit inertia of their own, apart from the
            // arm, so that they stay solvable; drop them when the payload goes and back when it comes.
            for i in n + rocks..all {
                mass[i * all + i] = 1.0;
            }
        }
        // Beyond a break each joint turns what it turned, by itself (`failures`).
        if let Some(f) = self.failures.as_ref().filter(|f| f.cut.is_some()) {
            f.phantom.iter().take(all).enumerate().for_each(|(i, j)| mass[i * all + i] += j);
        }
        // The rod's damper on the rocking (its row of the losses, `loss_power`).
        if let (Some(rock), Some(rate)) = (&self.rocking, qd.get(n)) {
            bias[n] += rock.damping * rate;
            // (The spring of `passive_joints` pulls on the whole of r.)
            if rock.play > 0.0 {
                bias[n] -= rock.stiffness * rock.idle(q[n]);
            }
        }
    }
    fn potential(&self, q: &[f64]) -> f64 {
        let qm = self.moving_joints(q);
        let bars = if self.bars.is_empty() {
            0.0
        } else {
            let states = self.bodies(q, &vec![0.0; q.len()]);
            states[states.len() - self.bars.len()..].iter().map(|b| b.inertial.mass * self.g * b.com[2]).sum()
        };
        let loose = match (&self.rocking, q.get(self.ratios.len())) {
            (Some(rock), Some(&r)) if rock.play > 0.0 => {
                0.5 * rock.stiffness * ((r - rock.idle(r)).powi(2) - r.powi(2))
            }
            _ => 0.0,
        };
        loose
            + bars
            + match self.swing.is_some() && self.attached {
                true => self.moving.potential(&qm, self.g, None),
                false => self.chain.potential(&qm[..self.chain.len()], self.g, self.extra()),
            }
    }
    /// The rocking on the rod's spring (`Rocking`; its damper in `dynamics`, its loss in its own row, `loss_row`),
    /// then the swing's two.
    fn passive_joints(&self) -> Vec<(f64, f64)> {
        let rocking = self.rocking.iter().map(|r| (r.stiffness, 0.0));
        rocking.chain(self.swing.map_or_else(Vec::new, |s| vec![s; 2])).collect()
    }
    /// The rod's damper, which `dynamics` applies to the rocking, for the modes' damping figures.
    fn passive_extra_damping(&self) -> Vec<f64> {
        self.rocking.iter().map(|r| r.damping).collect()
    }
    fn passive_in_modes(&self) -> usize {
        self.rocks()
    }
    /// The flange where the rocking r puts it: the tool pose at the motors' joints with r, less that without (`full`
    /// turns the URDF joints by r's column). In joint space the tool is the joints, which r does not move.
    fn passive_shift(&self, q: &[f64], passive: &[f64], out: &mut [f64]) {
        out.iter_mut().for_each(|o| *o = 0.0);
        if self.rocking.is_none() || matches!(self.tool, Tool::Joints) || passive.is_empty() {
            return;
        }
        let n = self.ratios.len();
        let rocked: Vec<f64> = q[..n].iter().copied().chain([passive[0]]).collect();
        let mut straight = vec![0.0; out.len()];
        Mechanism::forward(self, &rocked, out);
        Mechanism::forward(self, &q[..n], &mut straight);
        out.iter_mut().zip(&straight).for_each(|(o, s)| *o -= s);
    }
    fn passive_signals(&self) -> Vec<SignalInfo> {
        let rocking = self
            .rocking
            .iter()
            .map(|_| SignalInfo::new("bar.rocking", "group-bar-rocking", "quantity-rocking-angle", "rad"));
        let swing = (1..=if self.swing.is_some() { 2 } else { 0 })
            .map(|k| SignalInfo::new(format!("swing.{k}.angle"), "group-payload-swing", "quantity-swing-angle", "rad"));
        rocking.chain(swing).collect()
    }
    /// The swing's dampers; the rocking's is `loss_row`'s.
    fn passive_loss_row(&self) -> Option<(&'static str, &'static str)> {
        self.swing.map(|_| ("payload_swing", "group-payload-swing"))
    }
    fn loss_row(&self) -> Option<[&'static str; 3]> {
        self.rocking.as_ref().map(|_| ["bar_rocking", "group-bar-rocking", "quantity-damping-power"])
    }
    fn loss_power(&self, _q: &[f64], qd: &[f64]) -> f64 {
        let n = self.ratios.len();
        self.rocking.as_ref().map_or(0.0, |r| r.damping * qd[n] * qd[n])
    }
    /// The forearm's sag on the rod's spring under the weights it carries: k r = -h_r at rest (`dynamics`' h at no
    /// speed, its turn of the weights at r), by fixed point (k r is some 1e-5 rad, the third step exact to rounding);
    /// the swing hangs straight.
    fn passive_rest(&self, q: &[f64]) -> Vec<f64> {
        let mut rest = vec![0.0; self.passive_joints().len()];
        // (Without its rod the forearm rests nowhere.)
        let Some(rock) = self.rocking.as_ref().filter(|r| r.stiffness > 0.0) else { return rest };
        let n = self.ratios.len();
        let mut all: Vec<f64> = q[..n].iter().chain(&rest).copied().collect();
        let size = all.len();
        let (mut mass, mut bias) = (vec![0.0; size * size], vec![0.0; size]);
        for _ in 0..3 {
            self.dynamics(&all, &vec![0.0; size], &mut mass, &mut bias);
            all[n] = -bias[n] / rock.stiffness;
        }
        rest[0] = all[n];
        rest
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.attached = attached;
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn links(&self) -> Vec<String> {
        self.chain.bodies.iter().map(|b| b.name.clone()).collect()
    }
    fn set_link_change(&mut self, link: usize, factor: f64, moment: [f64; 3]) {
        self.change_link(link, self.built[link].changed(factor, moment));
    }
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        self.failure_parts()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        self.fail(part, kind, severity)
    }
    fn fault_event(&mut self, q: &[f64], qd: &[f64], _part: &str, _severity: f64) {
        self.drop_pieces(q, qd);
    }
    fn overloaded(&self, q: &[f64], d: &[f64]) -> bool {
        self.giving_way(q, d).is_some()
    }
    fn break_through(&mut self, q: &[f64], qd: &[f64], d: &[f64]) {
        if let Some(k) = self.giving_way(&q[..self.ratios.len()], d) {
            self.run_through(k, q, qd);
        }
    }
    fn weak(&self) -> bool {
        self.failures.as_ref().is_some_and(|f| f.weak())
    }
    fn yields(&mut self, load: &[f64], dt: f64) -> bool {
        self.give(load, dt)
    }
    fn dead_modes(&self) -> Vec<usize> {
        // Two-way only the first shapes are states (`lean`).
        let states = self.bending.iter().filter(|l| !(self.reaction && l.second));
        states.enumerate().filter(|(_, l)| self.dead(l)).map(|(i, _)| i).collect()
    }
    fn falling(&self) -> bool {
        self.failures.as_ref().is_some_and(|f| !f.fallen.is_empty())
    }
    fn fall(&mut self, dt: f64, around: &sim_components::collision::Bodies) {
        let g = self.g;
        self.failures.iter_mut().flat_map(|f| &mut f.fallen).for_each(|(_, piece)| piece.advance(dt, g, around));
    }
    fn breakage(&self) -> Vec<f64> {
        self.failures_kept()
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.keep_failures(breakage);
    }

    fn forward(&self, q: &[f64], tool: &mut [f64]) {
        match &self.tool {
            Tool::Joints => tool.copy_from_slice(&q[..tool.len()]),
            Tool::Scara(s) => {
                s.forward(q, tool);
                if let Some(by) = self.off_built(q, false) {
                    tool.iter_mut().zip(by).for_each(|(t, b)| *t += b);
                }
            }
            Tool::Pose(p) => p.forward(&|q: &[f64]| self.tip(q), q, tool),
        }
    }
    fn inverse(&self, tool: &[f64], q: &mut [f64]) -> bool {
        match &self.tool {
            Tool::Joints => {
                q.copy_from_slice(tool);
                true
            }
            Tool::Scara(s) => {
                // With a bent link by fixed point: each round leaves the kink's angle of the last one's error.
                let mut found = s.inverse(tool, q);
                for _ in 0..8 {
                    let Some(by) = self.off_built(q, true).filter(|_| found) else { break };
                    found = s.inverse(&std::array::from_fn::<f64, 4, _>(|i| tool[i] - by[i]), q);
                }
                found
            }
            Tool::Pose(p) => {
                let links = RefCell::new(Vec::new());
                let tip = |chain: &Chain, full: &[f64]| chain.tip_keeping(full, &mut links.borrow_mut());
                p.inverse(&|q: &[f64]| self.whole_tip_by(q, tip), tool, q)
            }
        }
    }
    fn memory(&self) -> Vec<f64> {
        if let Tool::Pose(p) = &self.tool { p.memory() } else { Vec::new() }
    }
    fn set_memory(&self, memory: &[f64]) {
        if let Tool::Pose(p) = &self.tool {
            p.set_memory(memory)
        }
    }
    /// In tool space: out of reach, a turn of the flange near half a turn from its orientation at zero joints (where
    /// its rotation vector jumps), or too near a singularity; the joints' stops are the joint machine's to check.
    fn unreachable(&self, tool: &[f64], _slack: f64) -> Option<&'static str> {
        match &self.tool {
            Tool::Joints => return None,
            Tool::Pose(p) if p.near_half_turn(tool) => return Some("error-arm-orientation-half-turn"),
            _ => {}
        }
        match self.solved(tool) {
            None => Some("error-arm-out-of-reach"),
            Some((_, c)) if !(c <= self.max_condition) => Some("error-arm-singularity"),
            Some(_) => None,
        }
    }
    fn condition(&self, tool: &[f64]) -> Option<f64> {
        match self.tool {
            Tool::Joints => None,
            _ => Some(self.solved(tool).map_or(f64::INFINITY, |(_, c)| c)),
        }
    }
    fn tool_is_joints(&self) -> bool {
        matches!(self.tool, Tool::Joints)
    }

    /// A rack's force on its teeth and the pinion's radial load on the gearbox shaft (`RackPinion::radial_load`), and a
    /// track's guide load (`guide_load`, as `axis.j1.guide_load`: the guide verdicts take the speed of the axis it names).
    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for k in 0..self.ratios.len() {
            let (id, key) = (MOTOR_IDS[self.first + k], JOINT_KEYS[self.first + k]);
            match (self.prismatic[k], &self.screw, &self.strain_waves[k], &self.racks[k]) {
                (_, _, _, Some((r, ..))) => out.extend([
                    r.signal_info(id, key),
                    SignalInfo::new(format!("rack.{id}.radial_load"), key, "quantity-radial-load", "N"),
                ]),
                (true, Some(s), ..) => out.extend(s.signal_infos(id, key)),
                (false, _, Some(g), _) => out.push(g.signal_info(id, key)),
                _ => {}
            }
        }
        if self.track.is_some() {
            out.push(SignalInfo::new("axis.j1.guide_load", JOINT_KEYS[0], "quantity-guide-load", "N"));
        }
        for l in self.statics() {
            // One per bend, named as its coordinate's (`link.<n>.bend`, `link.<n>.bend_across`).
            let (id, key) = if l.kind == FlexKind::BendAcross {
                ("bend_across_static", "quantity-link-bend-across-static")
            } else {
                ("bend_static", "quantity-link-bend-static")
            };
            out.push(SignalInfo::new(format!("link.{}.{id}", l.body + 1), JOINT_KEYS[l.body], key, "m"));
        }
        if self.angular_limits.is_some() {
            out.extend([
                SignalInfo::new("tool.angular_speed", "tool-orientation", "quantity-angular-speed", "rad/s"),
                SignalInfo::new(
                    "tool.angular_acceleration",
                    "tool-orientation",
                    "quantity-angular-acceleration",
                    "rad/s^2",
                ),
            ]);
        }
        out
    }
    fn signals(&self, q: &[f64], qd: &[f64], qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        for k in 0..self.ratios.len() {
            match (self.prismatic[k], &self.screw, &self.strain_waves[k], &self.racks[k]) {
                (_, _, _, Some((r, efficiency, _))) => {
                    let teeth = RackPinion::feed_force(force[k], qd[k], *efficiency);
                    out.extend([teeth, r.radial_load(teeth)]);
                }
                (true, Some(s), ..) => s.signals(qd[k], force[k], out),
                (false, _, Some(g), _) => out.push(g.signal(force[k], qd[k] * self.ratios[k])),
                _ => {}
            }
        }
        if self.track.is_some() {
            out.push(self.guide_load(q, qd, qdd));
        }
        if self.statics().next().is_some() {
            // The tip's static deflection beside the coordinate's (`link.<n>.bend`): the second shapes leave the tip.
            let still = self.lean_at(q, &vec![0.0; q.len()]).still;
            out.extend(self.bending.iter().zip(still).filter(|(l, _)| l.has_static()).map(|(l, r)| r * l.tip()));
        }
        if let (Some(_), Tool::Pose(p)) = (self.angular_limits, &self.tool) {
            // The motors' joints: the passive ones' rates do not move the planned flange.
            let n = self.ratios.len();
            let [q, qd, qdd] = [q, qd, qdd].map(|v| self.full(&v[..n]));
            let (w, a) = p.angular_motion(&self.chain, &q, &qd, &qdd);
            out.extend([w, a]);
        }
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let mut out = Vec::new();
        for k in 0..self.ratios.len() {
            let at = self.first + k;
            let id = MOTOR_IDS[at];
            if let Some((r, _, radial)) = &self.racks[k] {
                out.extend(r.rating_checks(id, at));
                out.extend(radial.map(|limit| RatingCheck {
                    check: "gearbox-radial-load",
                    signal: format!("rack.{id}.radial_load"),
                    motor: Some(at),
                    limit,
                    life: false,
                    pair: None,
                    limit_keys: RatingCheck::keys(&["ratings.shaft_max_radial_load_n"]),
                }));
                continue;
            }
            match (self.prismatic[k], &self.screw, &self.strain_waves[k], self.required_life) {
                (true, Some(s), ..) => out.extend(s.rating_checks(id, at, self.required_life)),
                (false, _, Some(g), Some(life)) => out.push(g.rating_check(id, at, life)),
                _ => {}
            }
        }
        // Limits of the plan, as the rx, ry and rz limits they stand for: the time-optimal planner keeps them
        // (`rigid_checks` reads `plan.<signal>` as the rigid model's <signal>), a move timed by the axis limits too
        // (`MotionLaw::spin`), and the verdicts judge them on the setpoint's rigid motion (`analysis::Tally`). Judged on
        // the simulated pass they would count the gears' ringing: 22 rad/s2 on the arm's tool cycle, whose plan holds the
        // orientation (0 rad/s2), 6.4 with the joints rigid (the servo's steps).
        if let Some([speed, acceleration]) = self.angular_limits {
            let check = |check, signal: &str, limit, limit_keys: &Vec<String>| RatingCheck {
                check,
                signal: signal.into(),
                motor: None,
                limit,
                life: false,
                pair: None,
                limit_keys: limit_keys.clone(),
            };
            let [speeds, accelerations] = &self.angular_keys;
            out.extend([
                check("tool-angular-speed", "plan.tool.angular_speed", speed, speeds),
                check("tool-angular-acceleration", "plan.tool.angular_acceleration", acceleration, accelerations),
            ]);
        }
        out
    }

    fn collision_parts(&self) -> &'static [&'static str] {
        &["flange", "payload"]
    }

    /// The bars `scene` draws from the base to the flange.
    fn collision_links(&self) -> &'static [&'static str] {
        &["link"]
    }

    /// At each joint what the link before it gives the rest of the arm: it holds that against its weight, moves it and stands
    /// against what pushes on the tool; and at the payload what holds it. Where bars close a loop with the links, only the first
    /// joint carries all that follows.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let sim_components::chain::Moving { q, qd, qdd, push, .. } = moving;
        const STEP: f64 = 1e-5;
        let at = |t: f64| {
            let place = |k: usize| q[k] + t * qd[k] + 0.5 * t * t * qdd[k];
            let speed = |k: usize| qd[k] + t * qdd[k];
            let joints = 0..q.len();
            self.bodies(&joints.clone().map(place).collect::<Vec<_>>(), &joints.map(speed).collect::<Vec<_>>())
        };
        let (before, now, after) = (at(-STEP), at(0.0), at(STEP));
        let needs = |mass: f64, a: V3, b: V3| -> V3 {
            std::array::from_fn(|i| mass * ((b[i] - a[i]) / (2.0 * STEP) + if i == 2 { self.g } else { 0.0 }))
        };
        let on: Vec<V3> =
            (0..now.len()).map(|i| needs(now[i].inertial.mass, before[i].velocity, after[i].velocity)).collect();
        let joints = if self.bars.is_empty() { self.cut().unwrap_or(usize::MAX).min(self.chain.len()) } else { 1 };
        for k in 0..joints {
            let whole = on[k..].iter().fold([0.0; 3], |sum, f| add(sum, *f));
            let force = std::array::from_fn(|i| whole[i] - push[i]);
            out.push(sim_core::Arrow { pos: now[k].origin, force, owner_key: "force-joint" });
        }
        let last = self.chain.len() - 1;
        let held = match (self.extra(), &self.swing) {
            (Some(load), _) => {
                let place = |b: &BodyState| add(b.origin, mul(&b.rot, load.com));
                let speed = |b: &BodyState| add(b.velocity, cross(b.spin, sub(place(b), b.com)));
                Some((place(&now[last]), needs(load.mass, speed(&before[last]), speed(&after[last]))))
            }
            (None, Some(_)) if self.cut().is_none() && now.len() > last + 2 => Some((now[last + 2].com, on[last + 2])),
            _ => None,
        };
        if let Some((pos, force)) = held {
            out.push(sim_core::Arrow { pos, force, owner_key: "force-grip" });
        }
    }
    fn stresses(&self, moving: sim_components::chain::Moving, parts: &mut [Part]) {
        self.link_stresses(moving, &mut parts.iter_mut().filter(|p| p.id == "link"));
    }
    fn solids(&self, q: &[f64], _: &[f64], _: &[f64], out: &mut Scene) {
        self.draw(q, &[], &[], &[], out);
    }
    /// The arm as it stands (`scene.rs`), its links straight.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        self.draw(q, &[], rotors, rotor_speeds, out);
    }
    fn bent_scene(&self, q: &[f64], d: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        self.draw(q, d, rotors, rotor_speeds, out);
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        match &self.tool {
            Tool::Joints => Some(self.tip(tool).1),
            // After the first joint's own axis where it leads.
            Tool::Pose(p) if p.axes.first() == Some(&FIRST_JOINT) => Some([tool[1], tool[2], tool[3]]),
            _ => Some([tool[0], tool[1], tool[2]]),
        }
    }
}
