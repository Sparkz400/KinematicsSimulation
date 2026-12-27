//! A storage and retrieval machine (`stacker-crane`): a chassis that travels on a floor rail (x), a mast on it whose top
//! runs along a guide rail, a lift carriage on the mast (z) and on it a telescopic fork that reaches into the racks on
//! either side (y, 0 in the middle). Travel by a wheel's adhesion, hoist by a drum and its belts, fork by a pinion under the middle
//! table: the top table moves twice as far as the middle one, so the lever is twice the pinion's radius.
//!
//! The mast bends in the aisle's direction as a cantilever from the chassis (`effects.mast_flex`), one coordinate u, its
//! top's deflection, in the shape a force at its top gives it, w = phi(s) u with phi = (3 s^2 - s^3) / 2, s = h / H:
//! k = 3 E I / H^3. A body on it at the height h goes with x + phi u, so with m_l the lift carriage and all on it, m_t the
//! mast's top and mu its mass per metre
//!
//! ```text
//! T = m_c x'^2 / 2 + mu / 2 int (x' + phi u')^2 dh + m_t (x' + u')^2 / 2 + m_l (x' + d/dt (phi u))^2 / 2 + m_l z'^2 / 2 + T_y
//! V = m_l g z + k u^2 / 2 - u^2 g / (2 H) (m_t G(1) + mu H int G ds + m_l G(s_l)),   G(s) = int_0^s phi'^2 ds
//! ```
//!
//! with int phi = 3/8, int phi^2 = 33/140 and int G = 3/8. The last term is the weights' sinking as the mast leans (an
//! upright strut's softening). The lift carriage's place in phi gives the mast a frequency that falls as the load goes
//! up, which `effects.shaper_follows_pose` shapes the travel for. T_y = (m_1 / 4 + m_2) y'^2 / 2, the middle table m_1 at
//! half the top one's (m_2, with the payload) speed.
//!
//! Signals of its own: the deflection of the mast's top and at the lift carriage, that one while the fork is out of the
//! carriage (what the fork misses its bay by), the bending stress at the mast's foot, 3 E u e / H^2 with e half its depth, and
//! the share of its load a driven wheel passes on, F over its load: its share of the weight less what the bodies'
//! acceleration at their heights lifts off it over the wheelbase.
//!
//! Not modelled: the mast's bending across the aisle and its second shape, the drum belts' pull on the mast's top, the
//! top guide's play.

use crate::{axis, gravity, machine, payload};
use sim_components::base::add_point;
use sim_components::catalog::motor_config;
use sim_components::chain::{Mechanism, Moving};
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction};
use sim_components::rigid::V3;
use sim_components::transmission::Converter;
use sim_core::draw::{self, Motor, add};
use sim_core::scene::Stress;
use sim_core::{Config, ConfigError, FrameMomentum, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo};
use std::f64::consts::{PI, TAU};

/// The mast's shape phi(s) with its first two derivatives.
fn shape(s: f64) -> [f64; 3] {
    [(3.0 - s) * s * s / 2.0, 3.0 * s - 1.5 * s * s, 3.0 - 3.0 * s]
}

/// G(s), the integral of phi'^2 from the mast's foot.
fn sinking(s: f64) -> f64 {
    s * s * s * (3.0 - 2.25 * s + 0.45 * s * s)
}

/// The integrals over the mast of phi, phi^2, s phi and G.
const PHI: f64 = 3.0 / 8.0;
const PHI2: f64 = 33.0 / 140.0;
const S_PHI: f64 = 11.0 / 40.0;
const SINK: f64 = 3.0 / 8.0;

pub struct Crane {
    chassis: f64,
    top: f64,
    /// The mast's mass and length, its bending stiffness at its top and that spring's damper; `flex` whether it bends.
    mast: f64,
    height: f64,
    stiffness: f64,
    damping: f64,
    flex: bool,
    /// The height of the lift carriage on the mast at z = 0.
    foot: f64,
    lift: f64,
    /// The fork's middle and top table.
    tables: [f64; 2],
    payload: f64,
    payload_share: f64,
    g: f64,
    wheelbase: f64,
    /// The share of the crane's weight on the driven wheel, standing.
    driven: f64,
    adhesion: f64,
    /// The stress at the mast's foot per metre of its top's deflection, and its limit.
    stress: f64,
    permissible: f64,
    max_sway: f64,
    strokes: [f64; 3],
    levers: [f64; 3],
    ratios: [f64; 3],
    depth: f64,
    /// Where the cycle sets the load down or takes it up: how far along the aisle, how high and on which side.
    places: Vec<V3>,
}

/// The cycle's targets with the fork out, the lower of two at the same bay: there the load lies on its shelf.
fn places(cfg: &Config) -> Vec<V3> {
    let mut found: Vec<V3> = Vec::new();
    for segment in cfg.array("cycle.segment").into_iter().flatten() {
        let target = segment.get("target").and_then(|t| t.as_array()).into_iter().flatten();
        let target: Vec<f64> = target.filter_map(|v| v.as_float().or(v.as_integer().map(|i| i as f64))).collect();
        let [x, z, y] = target[..] else { continue };
        if y == 0.0 {
            continue;
        }
        match found.iter_mut().find(|p| (p[0] - x).abs() < 0.01 && p[2] * y > 0.0 && (p[1] - z).abs() < 0.2) {
            Some(p) => p[1] = p[1].min(z),
            None => found.push([x, z, y.signum()]),
        }
    }
    found
}

/// A share above 0 and at most 1.
fn share(cfg: &Config, key: &str) -> Result<f64, ConfigError> {
    let v = cfg.positive(key)?;
    if v <= 1.0 { Ok(v) } else { Err(ConfigError::Invalid(key.into())) }
}

/// One of the three drives: friction, stops and stroke from its `[<table>]`, motor and gearbox its own (`[motor.<k>]`).
fn drive(cfg: &Config, k: usize, table: &str, lever: f64, low: bool, mass: f64) -> Result<RotaryJoint, ConfigError> {
    let own = motor_config(cfg, sim_components::chain::MOTOR_IDS[k])?;
    let key = |name: &str| format!("{table}.{name}");
    let on = |effect: &str, key: String| if cfg.bool(effect)? { cfg.non_negative(&key) } else { Ok(0.0) };
    let friction = ShaftFriction {
        coulomb: on("effects.joint_friction", key("friction_coulomb_n"))?,
        viscous: on("effects.joint_friction", key("friction_viscous_n_s_m"))?,
        smoothing: cfg.positive(&key("friction_smoothing_m_s"))?,
        ..ShaftFriction::NONE
    };
    let stops = HardStop {
        stiffness: on("effects.hard_stops", key("stop_stiffness_n_m"))?,
        damping: on("effects.hard_stops", key("stop_damping_n_s_m"))?,
        ..HardStop::NONE
    };
    let stroke = cfg.positive(&key("stroke_m"))?;
    let mut joint = RotaryJoint::with(&own, friction, stops, (if low { -stroke } else { 0.0 }, stroke))?;
    Converter {
        lever,
        stiffness: cfg.positive(&key("stiffness_n_m"))?,
        backlash: 0.0,
        efficiency: share(cfg, &key("efficiency"))?,
        inertia: 0.0,
        damping_ratio: cfg.non_negative(&key("damping_ratio"))?,
    }
    .apply_to(&own, &mut joint, mass)?;
    Ok(joint)
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let (crane, joints) = assemble(cfg)?;
    let levers = crane.levers;
    let axes = [("x", "axis-x"), ("z", "axis-z"), ("y", "axis-y")]
        .iter()
        .zip(&joints)
        .map(|((id, key), j)| axis(cfg, id, key, "m", j.range))
        .collect::<Result<_, _>>()?;
    machine(cfg, crane, joints.into_iter().zip(levers).map(|(j, l)| (j, Some(l), "m")).collect(), axes)
}

fn assemble(cfg: &Config) -> Result<(Crane, Vec<RotaryJoint>), ConfigError> {
    // Its mast's bending is a coordinate of its own (`effects.mast_flex`).
    sim_components::refuse_unmodelled(cfg, &["link_bending", "link_bending_reaction"])?;
    let mass = |key: &str| cfg.positive(&format!("mass.{key}"));
    let (chassis, top, lift) = (mass("chassis_kg")?, mass("mast_top_kg")?, mass("lift_carriage_kg")?);
    let tables = [mass("fork_middle_kg")?, mass("fork_top_kg")?];
    let height = cfg.positive("mast.height_m")?;
    let mast = cfg.positive("mast.mass_per_m_kg_m")? * height;
    let youngs = cfg.positive("mast.youngs_modulus_pa")?;
    let depth = cfg.positive("mast.depth_m")?;
    let stiffness = 3.0 * youngs * cfg.positive("mast.second_moment_m4")? / height.powi(3);
    let foot = cfg.positive("mast.lift_foot_m")?;
    let levers = [
        cfg.positive("travel.wheel_radius_m")?,
        cfg.positive("hoist.drum_radius_m")?,
        2.0 * cfg.positive("fork.pinion_radius_m")?,
    ];
    let hung = lift + tables[0] + tables[1];
    let moved = [chassis + mast + top + hung, hung, tables[0] / 4.0 + tables[1]];
    let joints = ["travel", "hoist", "fork"]
        .iter()
        .enumerate()
        .map(|(k, table)| drive(cfg, k, table, levers[k], k == 2, moved[k]))
        .collect::<Result<Vec<_>, _>>()?;
    let strokes = [joints[0].range.1, joints[1].range.1, joints[2].range.1];
    if foot + strokes[1] > height {
        return Err(ConfigError::Invalid("hoist.stroke_m (beyond the mast's top)".into()));
    }
    // The damper gives the ratio with the lift carriage in the middle of its stroke.
    let [phi, ..] = shape((foot + 0.5 * strokes[1]) / height);
    let modal = PHI2 * mast + top + phi * phi * hung;
    let crane = Crane {
        chassis,
        top,
        mast,
        height,
        stiffness,
        damping: 2.0 * cfg.non_negative("mast.damping_ratio")? * (stiffness * modal).sqrt(),
        flex: cfg.bool("effects.mast_flex")?,
        foot,
        lift,
        tables,
        payload: payload(cfg, "mass.payload_kg")?,
        payload_share: 1.0,
        g: gravity(cfg)?,
        wheelbase: cfg.positive("travel.wheelbase_m")?,
        driven: share(cfg, "travel.driven_wheel_share")?,
        adhesion: cfg.positive("travel.adhesion_coefficient")?,
        stress: 1.5 * youngs * depth / (height * height),
        permissible: cfg.positive("mast.permissible_stress_pa")?,
        max_sway: cfg.positive("fork.max_sway_m")?,
        strokes,
        levers,
        ratios: std::array::from_fn(|k| joints[k].ratio() * levers[k]),
        depth,
        places: places(cfg),
    };
    if crane.stiffness <= crane.softening(foot + strokes[1])[0] {
        return Err(ConfigError::Invalid("mast.second_moment_m4 (the mast buckles under its load)".into()));
    }
    Ok((crane, joints))
}

#[cfg(test)]
#[path = "crane_tests.rs"]
mod tests;

impl Crane {
    fn on_top(&self) -> f64 {
        self.tables[1] + self.payload_share * self.payload
    }
    /// The lift carriage and all that goes up with it.
    fn hung(&self) -> f64 {
        self.lift + self.tables[0] + self.on_top()
    }
    /// How far the weights take the mast's spring back with the lift carriage at the height `h`, N/m, and its slope there.
    fn softening(&self, h: f64) -> [f64; 2] {
        let (s, per) = (h / self.height, self.g / self.height);
        let [_, dphi, _] = shape(s);
        let whole = self.top * sinking(1.0) + self.mast * SINK + self.hung() * sinking(s);
        [per * whole, per * self.hung() * dphi * dphi / self.height]
    }
    fn deflection(&self, q: &[f64]) -> f64 {
        q.get(3).copied().unwrap_or(0.0)
    }
    /// The moving bodies, each with the height, the place and the speed in x: the chassis at the rail, the mast's top and the
    /// lift carriage (the mast itself apart).
    fn bent(&self, q: &[f64], qd: &[f64]) -> ([f64; 2], [f64; 2]) {
        let (u, ud) = (self.deflection(q), self.deflection(qd));
        let [phi, dphi, _] = shape((q[1] + self.foot) / self.height);
        ([q[0] + u, qd[0] + ud], [q[0] + phi * u, qd[0] + phi * ud + dphi * qd[1] / self.height * u])
    }
}

impl Mechanism for Crane {
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let n = q.len();
        let (hung, h) = (self.hung(), q[1] + self.foot);
        let [phi, dphi, ddphi] = shape(h / self.height);
        let (u, ud) = (self.deflection(q), self.deflection(qd));
        // The lift carriage's speed along the aisle per speed of x, z, y and u, and what is left of its acceleration.
        let j = [1.0, dphi * u / self.height, 0.0, phi];
        let zd = qd[1] / self.height;
        let left = 2.0 * dphi * zd * ud + ddphi * zd * zd * u;
        for r in 0..n {
            for c in 0..n {
                mass[r * n + c] = hung * j[r] * j[c];
            }
            bias[r] = hung * j[r] * left;
        }
        mass[0] += self.chassis + self.mast + self.top;
        mass[n + 1] += hung;
        mass[2 * n + 2] += self.tables[0] / 4.0 + self.on_top();
        bias[1] += hung * self.g;
        if n > 3 {
            let across = self.mast * PHI + self.top;
            mass[3] += across;
            mass[3 * n] += across;
            mass[3 * n + 3] += self.mast * PHI2 + self.top;
            let [soft, slope] = self.softening(h);
            bias[1] -= 0.5 * slope * u * u;
            bias[3] -= soft * u;
        }
    }
    fn potential(&self, q: &[f64]) -> f64 {
        let u = self.deflection(q);
        self.hung() * self.g * q[1] - 0.5 * self.softening(q[1] + self.foot)[0] * u * u
    }
    fn passive_joints(&self) -> Vec<(f64, f64)> {
        if self.flex { vec![(self.stiffness, self.damping)] } else { Vec::new() }
    }
    fn passive_signals(&self) -> Vec<SignalInfo> {
        let top = SignalInfo::new("mast.deflection", "group-mast", "quantity-mast-deflection", "m");
        if self.flex { vec![top] } else { Vec::new() }
    }
    fn passive_loss_row(&self) -> Option<(&'static str, &'static str)> {
        Some(("mast", "group-mast"))
    }
    /// The mast is what the travel's drive and the shaper have to reckon with.
    fn passive_in_modes(&self) -> usize {
        usize::from(self.flex)
    }
    fn passive_shift(&self, q: &[f64], passive: &[f64], out: &mut [f64]) {
        out.fill(0.0);
        if let Some(u) = passive.first() {
            out[0] = shape((q[1] + self.foot) / self.height)[0] * u;
        }
    }
    /// In the tool's frame, whose origin is at the lift carriage's lowest place; the travel's wheels and the drum turn
    /// about y, the fork's pinion about x.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<FrameMomentum> {
        let mut f = FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let (top, lift) = self.bent(q, qd);
        let (u, ud, h) = (self.deflection(q), self.deflection(qd), q[1] + self.foot);
        add_point(&mut f, self.chassis, [q[0], 0.0, 0.0], [qd[0], 0.0, 0.0]);
        add_point(&mut f, self.top, [top[0], 0.0, self.height], [top[1], 0.0, 0.0]);
        for (m, share) in [(self.lift, 0.0), (self.tables[0], 0.5), (self.on_top(), 1.0)] {
            add_point(&mut f, m, [lift[0], share * q[2], h], [lift[1], share * qd[2], qd[1]]);
        }
        // The mast, spread along its height.
        let (m, l) = (self.mast, self.height);
        f.mass += m;
        f.linear[0] += m * (qd[0] + PHI * ud);
        f.angular[1] += m * l * (0.5 * qd[0] + S_PHI * ud);
        f.first_moment[0] += m * (q[0] + PHI * u);
        f.first_moment[2] += 0.5 * m * l;
        let (along, up) = (m * (q[0] * q[0] + 2.0 * PHI * q[0] * u + PHI2 * u * u), m * l * l / 3.0);
        let both = m * l * (0.5 * q[0] + S_PHI * u);
        f.inertia[0][0] += up;
        f.inertia[1][1] += along + up;
        f.inertia[2][2] += along;
        f.inertia[0][2] -= both;
        f.inertia[2][0] -= both;
        f.angular[1] += rotor_spin[0] + rotor_spin[1];
        f.angular[0] += rotor_spin[2];
        Some(f.moved([0.0, 0.0, -self.foot]))
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    /// The axes are the drives', in the order x, z, y.
    fn scene_point(&self, tool: &[f64]) -> Option<V3> {
        Some([tool[0], tool[2], tool[1]])
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mast = |id: &str, key, unit| SignalInfo::new(format!("mast.{id}"), "group-mast", key, unit);
        vec![
            mast("sway", "quantity-mast-sway", "m"),
            mast("sway_at_fork", "quantity-mast-sway-at-fork", "m"),
            mast("stress", "quantity-bending-stress", "Pa"),
            SignalInfo::new("travel.adhesion", "group-travel", "quantity-adhesion", "1"),
        ]
    }
    fn signals(&self, q: &[f64], qd: &[f64], qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        let (u, h) = (self.deflection(q), q[1] + self.foot);
        let sway = shape(h / self.height)[0] * u;
        // Out of the carriage once the fork is further out than it is accurate.
        let reaching = q[2].abs() > 0.002 || qd[2].abs() > 0.002;
        // What lifts the driven wheel: the moment of the bodies' inertia about the rail over the wheelbase.
        let (a, au) = (qdd[0], self.deflection(qdd));
        let [phi, ..] = shape(h / self.height);
        let moment = self.top * self.height * (a + au)
            + self.mast * self.height * (0.5 * a + S_PHI * au)
            + self.hung() * h * (a + phi * au);
        let weight = (self.chassis + self.mast + self.top + self.hung()) * self.g + self.hung() * qdd[1];
        let load = (self.driven * weight - moment.abs() / self.wheelbase).max(1e-3 * weight).max(1e-9);
        out.extend([sway, if reaching { sway } else { 0.0 }, self.stress * u, force[0] / load]);
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let check = |check, signal: &str, motor, limit, key: &str| RatingCheck {
            check,
            signal: signal.into(),
            motor,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(&[key]),
        };
        vec![
            check("fork-sway", "mast.sway_at_fork", None, self.max_sway, "fork.max_sway_m"),
            check("mast-stress", "mast.stress", None, self.permissible, "mast.permissible_stress_pa"),
            check("wheel-adhesion", "travel.adhesion", Some(0), self.adhesion, "travel.adhesion_coefficient"),
        ]
    }

    /// The mast's bending along it as at its foot (`mast.stress`) times phi'' / 3: over its depth, the side it leans to pressed.
    fn stresses(&self, moving: Moving, parts: &mut [Part]) {
        let foot = self.stress * self.deflection(moving.q);
        let pieces = parts.iter().filter(|p| p.id == "mast").count() as f64;
        for (i, part) in parts.iter_mut().filter(|p| p.id == "mast").enumerate() {
            // The strip's own z points back along the aisle.
            let ends = [i, i + 1].map(|k| [0.0, 0.0, foot * shape(k as f64 / pieces)[2] / 3.0, 0.0]);
            part.stress = Some(Box::new(Stress { size: [self.depth; 2], round: false, ends }));
        }
    }
    /// What the driven wheel pushes the crane with, the rail carries it with, the belts hold the lift carriage and the pinion
    /// pushes the fork's upper table with.
    fn forces(&self, moving: Moving, out: &mut Vec<sim_core::Arrow>) {
        let Moving { q, qdd, force, .. } = moving;
        let at = q[0] + shape((q[1] + self.foot) / self.height)[0] * self.deflection(q) + 0.5 * self.depth;
        let weight = (self.chassis + self.mast + self.top + self.hung()) * self.g + self.hung() * qdd[1];
        let rail = -self.foot - 0.1;
        for (pos, force, owner_key) in [
            ([q[0] - 0.5 * self.wheelbase, 0.0, rail], [force[0], 0.0, 0.0], "force-drive"),
            ([q[0], 0.0, rail], [0.0, 0.0, weight], "force-guide"),
            ([at + 0.05, 0.0, q[1] + 0.75], [0.0, 0.0, force[1]], "force-belt"),
            ([at + 0.41, q[2], q[1] - 0.035], [0.0, force[2], 0.0], "force-drive"),
        ] {
            out.push(sim_core::Arrow { pos, force, owner_key });
        }
    }

    /// The chassis with the drives, the mast, the lift carriage, the fork's two stages and the load.
    fn own_bodies(&self) -> Option<sim_core::OwnBodies> {
        // The fork's stages and the load slide past the carriage and each other, one a fixed height over the next.
        let joints = vec![(0, 1), (1, 2), (2, 3), (2, 4), (2, 5), (3, 4), (3, 5), (4, 5)];
        Some((joints, |part, k| match part.id {
            "chassis" | "cabinet" | "drum" | "drum-bearing" => Some(0),
            "motor" | "gearbox" => Some(if k < 2 { 0 } else { 2 }),
            "mast" => Some(1),
            "mast-top" | "sheave" => Some(0),
            "lift-frame" | "lift-carriage" => Some(2),
            "fork-middle" => Some(3),
            "fork" => Some(4),
            "payload" => Some(5),
            _ => None,
        }))
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["lift-carriage", "fork", "payload"]
    }

    /// The lift carriage with its fork alone: the live check of the obstacles looks at them every step.
    fn solids(&self, q: &[f64], _: &[f64], _: &[f64], out: &mut Scene) {
        let phi = shape((q[1] + self.foot) / self.height)[0];
        self.carried(q, q[0] + phi * self.deflection(q) + 0.5 * self.depth, &mut out.parts);
    }
    /// The rail with its buffers, the chassis with wheels, drives and cabinet, the mast bent as it is (`out.exaggeration` times),
    /// its top on the guide rail, the lift carriage on the mast's rails with its cable chain, the fork's tables and what lies on
    /// them, and the racks on both sides.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let (steel, dark, blue) = ([0.75, 0.75, 0.78], [0.3, 0.32, 0.36], [0.16, 0.3, 0.55]);
        let (x, y) = (q[0], q[2]);
        let floor = -self.foot;
        let u = self.deflection(q) * out.exaggeration;
        let bent = |h: f64| x + shape(h / self.height)[0] * u;
        let parts = &mut out.parts;
        let (long, middle) = (self.strokes[0] + self.wheelbase + 1.0, 0.5 * self.strokes[0]);
        let bar = |size: V3| Shape::Box { size };
        parts.push(Part::new("rail", bar([long, 0.07, 0.12]), [middle, 0.0, floor - 0.16], steel));
        parts.push(Part::new("rail", bar([long, 0.05, 0.05]), [middle, 0.0, floor + self.height + 0.1], steel));
        for (at, way) in [(0.0, 1.0), (self.strokes[0], -1.0)] {
            let at = [at - way * (0.5 * self.wheelbase + 0.35), 0.0, floor + 0.05];
            draw::limit_stop(parts, at, [way, 0.0, 0.0], [0.0, 0.0, -0.2]);
        }
        self.racks(parts);
        // The rail lies on the floor in clips; beside it the conductor bar the crane takes its power from.
        let ground = floor - 0.22;
        for i in 0..=long.floor() as usize {
            let x = middle + (i as f64 - 0.5 * long.floor()) * 0.97;
            parts.push(Part::new("clip", bar([0.1, 0.17, 0.014]), [x, 0.0, ground + 0.007], dark).seen());
            if i % 3 == 0 {
                let holder = bar([0.03, 0.03, 0.08]);
                parts.push(Part::new("busbar-holder", holder, [x, -0.2, ground + 0.04], dark).seen());
            }
        }
        parts.push(
            Part::new("busbar", bar([long, 0.05, 0.06]), [middle, -0.2, ground + 0.11], [0.12, 0.13, 0.14]).seen(),
        );
        let collector = bar([0.16, 0.12, 0.05]);
        parts.push(Part::new("collector", collector, [x + 0.4, -0.115, ground + 0.15], dark).seen());
        // The chassis between its two wheels on the rail, the driven one behind, and the cheeks that hold them.
        let radius = self.levers[0];
        let chassis = bar([self.wheelbase - 2.0 * radius - 0.04, 0.16, 0.24]);
        parts.push(Part::new("chassis", chassis, [x, 0.0, floor + 0.06], blue));
        for y in [-0.045, 0.045] {
            let cheek = bar([self.wheelbase + 0.2, 0.02, 0.12]);
            parts.push(Part::new("chassis", cheek, [x, y, floor - 0.04 + radius], blue));
        }
        let turn = rotors[0] / self.ratios[0];
        for side in [-0.5, 0.5] {
            let at = [x + side * self.wheelbase, 0.0, floor - 0.1 + radius];
            parts.push(Part::new("wheel", Shape::Cylinder { radius, length: 0.07 }, at, dark).turned(-turn));
        }
        // The cabinet with the drives rides along, its door towards the front.
        let box_at = |y: f64, z: f64| [x - 0.98, y, floor + 0.18 + z];
        let (tall, door) = ([0.62, 0.3, 1.0], [0.82, 0.83, 0.82]);
        parts.push(Part::new("cabinet", bar(tall), box_at(0.0, 0.5), door));
        parts.push(Part::new("cabinet", bar([0.57, 0.012, 0.95]), box_at(-0.156, 0.5), door).seen());
        parts.push(Part::new("handle", bar([0.02, 0.02, 0.14]), [x - 0.76, -0.17, floor + 0.7], [0.1; 3]).seen());
        const PIECES: usize = 10;
        let up = |i: usize| self.height * i as f64 / PIECES as f64;
        for i in 0..PIECES {
            let [a, b] = [up(i), up(i + 1)];
            let shape = Shape::Segment { to: [bent(b), 0.0, floor + b], width: self.depth };
            parts.push(Part::new("mast", shape, [bent(a), 0.0, floor + a], blue));
            // The rails the lift carriage's rollers run on.
            let front = 0.5 * self.depth + 0.01;
            for y in [-0.1, 0.1] {
                let shape = Shape::Segment { to: [bent(b) + front, y, floor + b], width: 0.02 };
                parts.push(Part::new("mast-rail", shape, [bent(a) + front, y, floor + a], steel).seen());
            }
        }
        let head = [bent(self.height), 0.0, floor + self.height + 0.03];
        parts.push(Part::new("mast-top", bar([self.depth + 0.08, 0.2, 0.09]), head, dark));
        let (at, z) = (bent(q[1] + self.foot) + 0.5 * self.depth, q[1]);
        self.carried(q, at, parts);
        // Its rollers on the mast's rails, and the braces that carry the platform: short, since the load slides past them at 0.21.
        for (y, up) in [(-0.1, -0.1), (0.1, -0.1), (-0.1, 0.7), (0.1, 0.7)] {
            let roller = Shape::Cylinder { radius: 0.03, length: 0.042 };
            parts.push(Part::new("guide-roller", roller, [at + 0.05, 1.7 * y, z + up], steel).seen());
        }
        for y in [-0.2, 0.2] {
            let brace = Shape::Segment { to: [at + 0.19, y, z - 0.09], width: 0.03 };
            parts.push(Part::new("brace", brace, [at + 0.08, 0.7 * y, z + 0.15], dark).seen());
        }
        // The lift carriage's cables: along a chain beside the mast from its middle, bent as it is, and from there down to the
        // cabinet.
        let (beside, radius) = (0.5 * self.depth + 0.045, 0.06);
        let fixed = [x - radius, beside, 0.5 * self.strokes[1] + 0.3];
        let (from, reach) = (parts.len(), 0.5 * self.strokes[1] + PI * radius + 0.1);
        let end =
            draw::cable_chain(parts, fixed, [x, beside, z + 0.3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], radius, reach);
        for part in &mut parts[from..] {
            part.pos[0] += bent(part.pos[2] - floor) - x;
        }
        let lift = at + 0.05;
        let arm = bar([lift - end[0] + 0.04, 0.012, 0.05]);
        parts.push(Part::new("chain-arm", arm, [0.5 * (lift + end[0]), beside + 0.026, end[2]], dark).seen());
        parts.push(
            Part::new("chain-arm", bar([0.05, beside - 0.12, 0.05]), [lift, 0.5 * (beside + 0.15), end[2]], dark)
                .seen(),
        );
        let seat = bent(fixed[2] - floor) - radius;
        parts.push(Part::new("bracket", bar([0.05, 0.05, 0.06]), [seat, beside - 0.022, fixed[2] - 0.02], dark).seen());
        let on_mast = |h: f64| [bent(h - floor) - radius, 0.5 * self.depth + 0.008, h];
        let low = floor + 1.35;
        let way = [
            fixed,
            on_mast(fixed[2] - 0.2),
            on_mast(0.5 * (fixed[2] + low)),
            on_mast(low),
            [x - 0.5, 0.1, low - 0.05],
            box_at(0.05, 1.0),
        ];
        draw::motor_cable(parts, &way);
        // The hoist's belts from the drum behind the mast up, over two sheaves on its top and down to the lift carriage.
        let (reel, sheave, out_of) = (self.levers[1], 0.05, 0.5 * self.depth);
        let drum = [x - out_of - 0.05 - reel, 0.0, floor + 0.32];
        let roll = Shape::Cylinder { radius: reel, length: 0.2 };
        parts.push(Part::new("drum", roll, drum, steel).turned(-rotors[1] / self.ratios[1]));
        for y in [-0.09, 0.09] {
            let bearing = bar([2.0 * reel + 0.02, 0.02, 0.2]);
            parts.push(Part::new("drum-bearing", bearing, [drum[0], y, floor + 0.27], dark));
        }
        let over = head[2] + 0.045 + sheave;
        for y in [-0.07, 0.07] {
            for side in [-1.0, 1.0] {
                let wheel = Shape::Cylinder { radius: sheave, length: 0.03 };
                let turn = rotors[1] / self.ratios[1] * reel / sheave;
                parts.push(Part::new("sheave", wheel, [head[0] + side * out_of, y, over], steel).turned(turn));
            }
            let (rear, front) = (head[0] - out_of - sheave, head[0] + out_of + sheave);
            let top = over + sheave;
            let run = [
                [drum[0] + reel, y, drum[2]],
                [rear, y, over],
                [head[0] - out_of, y, top],
                [head[0] + out_of, y, top],
                [front, y, over],
                [at + 0.05, y, z + 0.75],
            ];
            for (i, pair) in run.windows(2).enumerate() {
                // The quarter turns on the sheaves, in chords.
                let middle = [head[0] + if i == 1 { -out_of } else { out_of }, y, over];
                let start = if i == 1 { PI } else { 0.5 * PI };
                let pieces = if i == 1 || i == 3 { 6 } else { 1 };
                let on = |k: usize| {
                    if pieces == 1 {
                        return pair[k];
                    }
                    let (sin, cos) = (start - 0.5 * PI * k as f64 / pieces as f64).sin_cos();
                    [middle[0] + sheave * cos, y, middle[2] + sheave * sin]
                };
                for k in 0..pieces {
                    let shape = Shape::Segment { to: on(k + 1), width: 0.03 };
                    parts.push(Part::new("hoist-belt", shape, on(k), [0.1; 3]));
                }
            }
        }
        let color = [0.9, 0.45, 0.1];
        let places: [(V3, V3, f64); 3] = [
            ([x - 0.5 * self.wheelbase, 0.055, floor - 0.1 + radius], [0.0, 1.0, 0.0], 0.14),
            ([drum[0], 0.1, drum[2]], [0.0, 1.0, 0.0], 0.14),
            ([at + 0.41, -0.16, z - 0.16], [0.0, 0.0, -1.0], 0.07),
        ];
        for (k, (place, away, size)) in places.into_iter().enumerate() {
            let unit = Motor {
                size: [size, 1.4 * size, size],
                gearbox: Some([0.45 * size, 0.6 * size]),
                rotor: rotors[k],
                reversed: k < 2,
                color,
            };
            let rot = draw::facing(away, [1.0, 0.0, 0.0]);
            draw::motor(parts, unit, &rot, place);
            let [plug, out_of] = unit.plug(&rot, place);
            // The two drives below go to the cabinet's side, the fork's to the chain.
            let way = match k {
                0 => vec![plug, out_of, box_at(0.3, 0.3), box_at(0.15, 0.3)],
                1 => vec![plug, out_of, box_at(0.32, 0.5), box_at(0.15, 0.5)],
                _ => vec![
                    plug,
                    out_of,
                    [lift + 0.1, beside + 0.03, z - 0.1],
                    add([lift, 0.03, 0.0], [0.0, beside, end[2]]),
                ],
            };
            draw::motor_cable(parts, &way);
            out.labels.push(Label {
                pos: [place[0], place[1], place[2] + 0.25],
                owner_key: crate::MOTOR_KEYS[k],
                value: rotor_speeds[k] * 60.0 / TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        out.tool = Some([at + 0.41, y, z]);
        for (k, key) in [(0, "axis-x"), (1, "axis-z"), (2, "axis-y")] {
            let pos = [at + 0.41, 0.0, z + 0.5 + 0.12 * k as f64];
            out.labels.push(Label { pos, owner_key: key, value: q[k], unit_key: "unit-m", decimals: 3 });
        }
    }
}

/// How high a tote stands over the racks' beams, m: the fork passes between with its tables, 6.5 cm thick.
const UNDER: f64 = 0.085;

impl Crane {
    /// The lift carriage beside the mast at `at` along the aisle, on the side the fork is, the fork's tables and what lies on them.
    fn carried(&self, q: &[f64], at: f64, parts: &mut Vec<Part>) {
        let (y, z) = (q[2], q[1]);
        let (steel, dark) = ([0.75, 0.75, 0.78], [0.3, 0.32, 0.36]);
        let bar = |size: V3| Shape::Box { size };
        parts.push(Part::new("lift-frame", bar([0.06, 0.3, 0.9]), [at + 0.05, 0.0, z + 0.3], dark));
        parts.push(Part::new("lift-carriage", bar([0.66, 0.5, 0.08]), [at + 0.41, 0.0, z - 0.12], [0.85, 0.55, 0.1]));
        // Narrower than the load: it stands on an angle on either side of the fork in the rack.
        let table = |thick: f64| bar([0.3, 0.48, thick]);
        parts.push(Part::new("fork-middle", table(0.045), [at + 0.41, 0.5 * y, z - 0.0575], dark).seen());
        parts.push(Part::new("fork", table(0.02), [at + 0.41, y, z - 0.025], steel));
        if self.payload_share > 0.0 && self.payload > 0.0 {
            parts.push(Part::new("payload", bar([0.4, 0.6, 0.32]), [at + 0.41, y, z + 0.145], [0.2, 0.55, 0.75]));
        }
    }

    /// How high what stands in the racks has its underside: at each place of the cycle, and between and above those about 0.75 m apart.
    fn shelves(&self) -> Vec<f64> {
        const APART: f64 = 0.75;
        // What lies there reaches 1.5 cm below the fork's table.
        let mut at: Vec<f64> = self.places.iter().map(|p| p[1] - 0.015).collect();
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() < 0.05);
        let mut all = vec![at.first().copied().unwrap_or(0.085)];
        for next in at.into_iter().skip(1) {
            let from = all[all.len() - 1];
            let n = ((next - from) / APART).round().max(1.0) as usize;
            all.extend((1..=n).map(|i| from + (next - from) * i as f64 / n as f64));
        }
        let top = all[all.len() - 1];
        all.extend((1..).map(|i| top + APART * i as f64).take_while(|z| *z <= self.strokes[1]));
        all
    }

    /// The racks on both sides of the aisle, clear of the machine: uprights and beams front and back, tied to each other over
    /// the aisle where they hold the guide rail, and totes on some of the places, fewer in front so that the machine is seen
    /// between them, and none where the cycle takes one or sets it down.
    fn racks(&self, parts: &mut Vec<Part>) {
        if draw::only_solid() {
            return;
        }
        let (zinc, orange) = ([0.6, 0.62, 0.64], [0.8, 0.36, 0.1]);
        let (long, top) = (self.strokes[0], self.strokes[1] + 1.0);
        let start = 0.5 * self.depth + 0.01;
        let bays = (long / 2.7).ceil().max(1.0) as usize;
        let bay = long / bays as f64;
        let ground = -self.foot - 0.22;
        let shelves = self.shelves();
        let put = |parts: &mut Vec<Part>, id, size: V3, at: V3, color| {
            parts.push(Part::new(id, Shape::Box { size }, at, color).seen());
        };
        let front = self.strokes[2] - 0.3;
        for side in [-1.0, 1.0] {
            let deep = |d: f64| side * (front + d);
            for i in 0..=bays {
                let x = start + bay * i as f64;
                for d in [0.035, 0.565] {
                    put(parts, "rack-post", [0.07, 0.07, top - ground], [x, deep(d), 0.5 * (top + ground)], zinc);
                    put(parts, "rack-foot", [0.14, 0.12, 0.012], [x, deep(d), ground + 0.006], zinc);
                }
                // The frame's lacing, front to back.
                let pieces = ((top - ground - 0.4) / 1.5).round().max(1.0) as usize;
                let height = |k: usize| ground + 0.2 + (top - ground - 0.4) * k as f64 / pieces as f64;
                for k in 0..pieces {
                    let (a, b) = if k % 2 == 0 { (0.035, 0.565) } else { (0.565, 0.035) };
                    let lace = Shape::Segment { to: [x, deep(b), height(k + 1)], width: 0.03 };
                    parts.push(Part::new("rack-lace", lace, [x, deep(a), height(k)], zinc).seen());
                }
            }
            for (level, shelf) in shelves.iter().enumerate() {
                for d in [0.05, 0.55] {
                    put(
                        parts,
                        "rack-beam",
                        [long, 0.045, 0.07],
                        [start + 0.5 * long, deep(d), shelf - UNDER - 0.035],
                        orange,
                    );
                }
                let each = bay / (bay / 0.6).floor().max(1.0);
                for i in 0..(long / each).round() as usize {
                    let x = start + (i as f64 + 0.5) * each;
                    let taken = self.places.iter().any(|p| {
                        p[2] == side && (p[1] - shelf).abs() < 0.4 && (p[0] + 0.5 * self.depth + 0.41 - x).abs() < 0.45
                    });
                    // Which places are full: a pattern that looks like none.
                    let mixed =
                        (i * i * 31 + i * 17 + level * level * 13 + level * 29 + usize::from(side > 0.0) * 41) % 97;
                    if !taken && mixed % 9 < if side < 0.0 { 2 } else { 4 } {
                        // Drawn with the two angles it stands on.
                        let color = if mixed % 4 == 0 { [0.15, 0.27, 0.48] } else { [0.47, 0.5, 0.54] };
                        let at = [x, side * self.strokes[2], shelf + 0.16 - 0.5 * UNDER];
                        put(parts, "tote", [0.4, 0.6, 0.32 + UNDER], at, color);
                    }
                }
            }
        }
        // The angles at the cycle's own places, on which the fork sets the load down between them.
        for [x, z, side] in &self.places {
            for by in [-0.18, 0.18] {
                let at = [x + 0.5 * self.depth + 0.41 + by, side * self.strokes[2], z - 0.015 - 0.5 * UNDER];
                put(parts, "rack-angle", [0.03, 0.6, UNDER], at, zinc);
            }
        }
        // Over the aisle: the ties between the racks, and what the guide rail hangs on.
        let rail = -self.foot + self.height + 0.125;
        for i in 0..=bays {
            let x = start + bay * i as f64;
            put(parts, "rack-tie", [0.06, 2.0 * front + 0.14, 0.08], [x, 0.0, rail + 0.15], zinc);
            put(parts, "rack-hanger", [0.06, 0.03, 0.12], [x, 0.0, rail + 0.055], zinc);
        }
    }
}
