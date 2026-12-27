//! A planar motor (`planar-motor`): one mover with Halbach magnet arrays that floats above a floor of coil tiles, moved
//! in x and y over the whole floor and by a little in z, rx, ry and rz. Nothing touches it, so there is no friction and no transmission: each of
//! its six coordinates is a joint with a direct drive of its own, a linear motor along x, y and z and a torque about each
//! axis, all at the point p in the middle of the magnets' underside.
//!
//! The coils. Four square arrays stand in a pinwheel, each a / 4 (d) off the mover's middle both ways; an array gives a
//! force upwards and one along the floor, two of them along x and two along y. The currents that make a wrench with the
//! least copper loss share it out evenly:
//!
//! ```text
//! sum F_i^2 = F_z^2 / 4 + (F_x^2 + F_y^2) / 2 + (M_x^2 + M_y^2 + M_z^2) / (4 d^2)
//! ```
//!
//! without cross terms, so that the copper losses of six motors of one resistance R and of the force constants k_z,
//! k_x = k_y = k_z / sqrt 2 and k_z d for the turns add up to the coils' loss (`motor.<k>.torque_constant_nm_a`). The
//! magnets' field falls off as e^(-2 pi z / lambda) over the gap: the motors' constants hold at `coils.reference_gap_m`, and
//! the signal `coils.power` is their loss times e^(4 pi (z - z_ref) / lambda), what the coils take at the height the mover is at.
//!
//! The body: the magnets are the drives' rotors, the rest of the mover and the payload, its mass centre `load.height_m` above p,
//! the load. For small tilts, T has the constant matrix of the mass centre's speed p' + h (ry', -rx', 0), and
//! V = g (m z - m h (rx^2 + ry^2) / 2): the load stands above its hold, and the drives keep it up.
//!
//! Checks: the coils' power, and the least gap under the mover's corners, z - a / 2 (|sin rx| + |sin ry|), against the one it
//! needs; a pose that leaves less is refused.
//!
//! Not modelled: the force ripple over a tile's seams, several movers, the coil currents one by one.

use crate::{axis, gravity, machine, payload};
use sim_components::base::{add_inertia, add_point};
use sim_components::catalog::motor_config;
use sim_components::chain::{MOTOR_IDS, Mechanism, Moving};
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction};
use sim_components::rigid::{V3, add};
use sim_core::draw;
use sim_core::{
    AxisInfo, Config, ConfigError, FrameMomentum, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo,
};
use std::f64::consts::PI;

const N: usize = 6;
const AXES: [(&str, &str); N] =
    [("x", "axis-x"), ("y", "axis-y"), ("z", "axis-z"), ("rx", "axis-rx"), ("ry", "axis-ry"), ("rz", "axis-rz")];

/// A box: its mass, its mass centre above p and its moments of inertia about it.
#[derive(Clone, Copy)]
struct Body {
    mass: f64,
    height: f64,
    inertia: V3,
}

impl Body {
    fn new(mass: f64, height: f64, size: V3) -> Self {
        let [a, b, c] = size.map(|s| s * s * mass / 12.0);
        Self { mass, height, inertia: [b + c, a + c, a + b] }
    }
}

struct Planar {
    /// The mover without its magnets, and the payload.
    body: Body,
    load: Body,
    magnets: f64,
    /// What the drives' forces speed up besides the joints' loads: the magnets, per joint (kg, kg m^2).
    rotors: [f64; N],
    payload_share: f64,
    g: f64,
    side: f64,
    thick: f64,
    load_size: V3,
    /// Copper loss per force (torque) squared of each drive at the reference gap, W/N^2; that gap and the field's wavelength.
    loss: [f64; N],
    reference: f64,
    wavelength: f64,
    max_power: f64,
    min_gap: f64,
    tile: f64,
    tiles: [usize; 2],
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let (planar, joints, axes) = assemble(cfg)?;
    machine(cfg, planar, joints, axes)
}

type Assembled = (Planar, Vec<(RotaryJoint, Option<f64>, &'static str)>, Vec<AxisInfo>);

fn assemble(cfg: &Config) -> Result<Assembled, ConfigError> {
    sim_components::refuse_unmodelled(cfg, &["link_bending", "link_bending_reaction"])?;
    let side = cfg.positive("mover.side_m")?;
    let thick = cfg.positive("mover.thickness_m")?;
    let size3 = |key: &str| -> Result<V3, ConfigError> {
        let size = cfg.f64s(key)?;
        match size[..] {
            [a, b, c] if size.iter().all(|s| *s > 0.0) => Ok([a, b, c]),
            _ => Err(ConfigError::Invalid(key.into())),
        }
    };
    let load_size = size3("load.size_m")?;
    let drag = if cfg.bool("effects.joint_friction")? { cfg.non_negative("mover.drag_n_s_m")? } else { 0.0 };
    let travel = [cfg.positive("floor.x_m")?, cfg.positive("floor.y_m")?];
    let (highest, turns) = (
        cfg.positive("mover.max_gap_m")?,
        [cfg.positive("mover.max_tilt_rad")?, cfg.positive("mover.max_tilt_rad")?, cfg.positive("mover.max_turn_rad")?],
    );
    let min_gap = cfg.positive("mover.min_gap_m")?;
    // Where the mover runs into the floor's rim, the floor itself, or, turned, has nothing to hold it any more.
    // Tilted, its edge lands on the tiles: at 2 z / a, taken at the highest gap.
    // shortcut: the same angle at every height, a contact of the four corners if a mover's landing is to be simulated.
    let lands = 2.0 * highest / side;
    if turns[0] >= lands {
        return Err(ConfigError::Invalid("mover.max_tilt_rad (its edge lands on the tiles first)".into()));
    }
    let stops = [
        (0.0, travel[0]),
        (0.0, travel[1]),
        (0.0, 4.0 * highest),
        (-lands, lands),
        (-lands, lands),
        (-2.0 * turns[2], 2.0 * turns[2]),
    ];
    let mut joints = Vec::new();
    let mut loss = [0.0; N];
    for (k, id) in MOTOR_IDS.iter().take(N).enumerate() {
        let own = motor_config(cfg, id)?;
        let kt = own.positive("motor.torque_constant_nm_a")?;
        loss[k] = own.positive("motor.resistance_ohm")? / (kt * kt);
        let lever = if k < 3 { 1.0 } else { 0.25 * side * side };
        let viscous = if k < 2 { drag } else { 0.0 };
        let (friction, stop) = (
            ShaftFriction { viscous, smoothing: 1.0, ..ShaftFriction::NONE },
            if cfg.bool("effects.hard_stops")? && k < 5 {
                HardStop {
                    stiffness: lever * cfg.positive("mover.stop_stiffness_n_m")?,
                    damping: lever * cfg.non_negative("mover.stop_damping_n_s_m")?,
                    ..HardStop::NONE
                }
            } else {
                HardStop::NONE
            },
        );
        joints.push((RotaryJoint::with(&own, friction, stop, stops[k])?, None, if k < 3 { "m" } else { "rad" }));
    }
    let magnets = joints[0].0.rotor_inertia;
    if joints[1..3].iter().any(|j| j.0.rotor_inertia != magnets) {
        return Err(ConfigError::Invalid(
            "motor.rotor_inertia_kgm2 (the magnets' mass, the same for x, y and z)".into(),
        ));
    }
    let half = 0.5 * side;
    let limits = [
        (half, travel[0] - half),
        (half, travel[1] - half),
        (min_gap, highest),
        (-turns[0], turns[0]),
        (-turns[1], turns[1]),
        (-turns[2], turns[2]),
    ];
    let axes = AXES
        .iter()
        .zip(limits)
        .enumerate()
        .map(|(k, ((id, key), range))| axis(cfg, id, key, if k < 3 { "m" } else { "rad" }, range))
        .collect::<Result<_, _>>()?;
    let tile = cfg.positive("floor.tile_m")?;
    let planar = Planar {
        body: Body::new(cfg.positive("mass.body_kg")?, 0.5 * thick, [side, side, thick]),
        load: Body::new(payload(cfg, "mass.payload_kg")?, thick + 0.5 * load_size[2], load_size),
        magnets,
        rotors: std::array::from_fn(|k| joints[k].0.rotor_inertia),
        payload_share: 1.0,
        g: gravity(cfg)?,
        side,
        thick,
        load_size,
        loss,
        reference: cfg.positive("coils.reference_gap_m")?,
        wavelength: cfg.positive("coils.wavelength_m")?,
        max_power: cfg.positive("coils.max_power_w")?,
        min_gap,
        tile,
        tiles: travel.map(|t| ((t / tile).round() as usize).clamp(1, 40)),
    };
    Ok((planar, joints, axes))
}

#[cfg(test)]
#[path = "planar_tests.rs"]
mod tests;

impl Planar {
    /// What the coils push and turn the mover with: the joints' forces, and what speeds the magnets up.
    fn push(&self, qdd: &[f64], force: &[f64]) -> [f64; N] {
        std::array::from_fn(|k| force[k] + self.rotors[k] * qdd[k])
    }
    /// The mover's body and the payload it carries.
    fn bodies(&self) -> [Body; 2] {
        let share = self.payload_share;
        [self.body, Body { mass: share * self.load.mass, inertia: self.load.inertia.map(|i| share * i), ..self.load }]
    }
    /// The whole moving weight and its moment about p: the magnets lie at p.
    fn weight(&self) -> [f64; 2] {
        let sum = |f: fn(&Body) -> f64| self.bodies().iter().map(f).sum::<f64>();
        [sum(|b| b.mass), sum(|b| b.mass * b.height)]
    }
    /// The least gap under the mover's corners.
    fn gap(&self, q: &[f64]) -> f64 {
        q[2] - 0.5 * self.side * (q[3].sin().abs() + q[4].sin().abs())
    }
    fn turned(q: &[f64]) -> draw::M3 {
        let about = |axis: V3, angle: f64| draw::about(axis, angle);
        let tilt = draw::compose(&about([0.0, 1.0, 0.0], q[4]), &about([1.0, 0.0, 0.0], q[3]));
        draw::compose(&about([0.0, 0.0, 1.0], q[5]), &tilt)
    }
}

impl Mechanism for Planar {
    fn linear_motor(&self, motor: usize) -> bool {
        motor < 3
    }
    fn dynamics(&self, q: &[f64], _qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        mass.fill(0.0);
        bias.fill(0.0);
        for Body { mass: m, height: h, inertia } in self.bodies() {
            for k in 0..3 {
                mass[k * N + k] += m;
                mass[(3 + k) * N + 3 + k] += inertia[k] + if k < 2 { m * h * h } else { 0.0 };
            }
            for (r, c, v) in [(0, 4, m * h), (1, 3, -m * h)] {
                mass[r * N + c] += v;
                mass[c * N + r] += v;
            }
        }
        // The magnets are the rotors, whose weight the machine does not know of.
        let [m, mh] = self.weight();
        bias[2] = (m + self.magnets) * self.g;
        bias[3] = -mh * self.g * q[3];
        bias[4] = -mh * self.g * q[4];
    }
    fn potential(&self, q: &[f64]) -> f64 {
        let [m, mh] = self.weight();
        self.g * ((m + self.magnets) * q[2] - 0.5 * mh * (q[3] * q[3] + q[4] * q[4]))
    }
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<FrameMomentum> {
        let mut f = FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let p = [q[0], q[1], q[2]];
        for Body { mass, height: h, inertia } in self.bodies() {
            let at = add(p, [h * q[4], -h * q[3], h]);
            add_point(&mut f, mass, at, [qd[0] + h * qd[4], qd[1] - h * qd[3], qd[2]]);
            add_inertia(&mut f, &[[inertia[0], 0.0, 0.0], [0.0, inertia[1], 0.0], [0.0, 0.0, inertia[2]]]);
            (0..3).for_each(|k| f.angular[k] += inertia[k] * qd[3 + k]);
        }
        // The magnets: their mass at p, their speed the rotors'.
        add_point(&mut f, self.magnets, p, [0.0; 3]);
        let along = [rotor_spin[0], rotor_spin[1], rotor_spin[2]];
        let about = draw::cross(p, along);
        for k in 0..3 {
            f.linear[k] += along[k];
            f.angular[k] += about[k] + rotor_spin[3 + k];
        }
        Some(f)
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn unreachable(&self, tool: &[f64], slack: f64) -> Option<&'static str> {
        (self.gap(tool) < self.min_gap - slack.max(1e-9)).then_some("error-mover-gap")
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        vec![
            SignalInfo::new("coils.power", "group-coils", "quantity-coil-power", "W"),
            SignalInfo::new("mover.gap", "group-mover", "quantity-mover-gap", "m"),
            SignalInfo::new("mover.gap_ratio", "group-mover", "quantity-mover-gap-ratio", "1"),
        ]
    }
    fn signals(&self, q: &[f64], _qd: &[f64], qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        let over = (4.0 * PI * (q[2] - self.reference) / self.wavelength).exp();
        let power = over * self.push(qdd, force).iter().zip(self.loss).map(|(f, r)| r * f * f).sum::<f64>();
        let gap = self.gap(q);
        out.extend([power, gap, self.min_gap / gap.max(1e-3 * self.min_gap)]);
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let check = |check, signal: &str, limit, key: &str| RatingCheck {
            check,
            signal: signal.into(),
            motor: None,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(&[key]),
        };
        vec![
            check("coil-power", "coils.power", self.max_power, "coils.max_power_w"),
            check("mover-gap", "mover.gap_ratio", 1.0, "mover.min_gap_m"),
        ]
    }

    /// What the coils push the mover with.
    fn forces(&self, moving: Moving, out: &mut Vec<sim_core::Arrow>) {
        let Moving { q, qdd, force, .. } = moving;
        let push = self.push(qdd, force);
        let (pos, force) = ([q[0], q[1], q[2]], [push[0], push[1], push[2]]);
        out.push(sim_core::Arrow { pos, force, owner_key: "force-drive" });
    }
    /// One mover over a flat floor.
    fn own_parts_apart(&self) -> Option<&'static str> {
        Some("own-parts-one-mover")
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["mover", "payload"]
    }
    fn solids(&self, q: &[f64], _: &[f64], _: &[f64], out: &mut Scene) {
        self.mover(q, &mut out.parts);
    }
    /// The floor of tiles on its table with their supply, and the mover above it with what it carries.
    fn scene(&self, q: &[f64], _: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let (grey, tile) = ([0.62, 0.64, 0.68], self.tile);
        let [nx, ny] = self.tiles;
        let [lx, ly] = self.tiles.map(|n| n as f64 * tile);
        for i in 0..nx {
            for j in 0..ny {
                let at = [(i as f64 + 0.5) * tile, (j as f64 + 0.5) * tile, -0.02];
                let shape = Shape::Box { size: [tile - 0.002, tile - 0.002, 0.04] };
                out.parts.push(Part::new("stator", shape, at, [0.5, 0.52, 0.55]));
                // The smooth sheet over the coils, a hair of the housing left round it.
                let face = Shape::Box { size: [tile - 0.008, tile - 0.008, 0.003] };
                out.parts.push(Part::new("tile", face, [at[0], at[1], -0.0015], [0.1, 0.11, 0.13]).seen());
            }
        }
        // The coils at work under the mover, a strip for each drive's winding: x, y, z and the turns about them.
        for k in 0..N {
            let wide = self.side / N as f64;
            let shape = Shape::Box { size: [1.6 * self.side, 0.8 * wide, 0.002] };
            let at = [q[0], q[1] + (k as f64 - 2.5) * wide, -0.0008];
            out.parts.push(Part::new("motor", shape, at, [0.72, 0.45, 0.2]).seen());
        }
        let bed = Shape::Box { size: [lx + 0.04, ly + 0.04, 0.06] };
        out.parts.push(Part::new("base", bed, [0.5 * lx, 0.5 * ly, -0.07], grey));
        for (x, y) in [(0.05, 0.05), (lx - 0.05, 0.05), (0.05, ly - 0.05), (lx - 0.05, ly - 0.05)] {
            let leg = Shape::Box { size: [0.05, 0.05, 0.3 - draw::FOOT] };
            out.parts.push(Part::new("base", leg, [x, y, -0.25 + 0.5 * draw::FOOT], grey));
            draw::levelling_foot(&mut out.parts, [x, y, -0.4]);
        }
        // Below the tiles the box their supply and their bus come into, its cable down behind a leg.
        let supply = Shape::Box { size: [0.16, 0.1, 0.06] };
        let (x, y) = (lx - 0.2, ly - 0.09);
        out.parts.push(Part::new("cabinet", supply, [x, y, -0.13], [0.25, 0.26, 0.28]).seen());
        let way = [
            [x + 0.08, y, -0.13],
            [x + 0.12, y + 0.01, -0.14],
            [lx - 0.05, ly - 0.005, -0.2],
            [lx - 0.05, ly - 0.005, -0.33],
            [lx - 0.05, ly + 0.05, -0.39],
            [lx - 0.05, ly + 0.2, -0.39],
        ];
        draw::motor_cable(&mut out.parts, &way);
        self.mover(q, &mut out.parts);
        out.tool = Some([q[0], q[1], q[2]]);
        let up = q[2] + self.thick + self.load_size[2] + 0.04;
        for (k, (_, key)) in AXES.iter().enumerate() {
            let pos = [q[0], q[1], up + 0.03 * (N - k) as f64];
            let (unit_key, decimals) = if k < 3 { ("unit-m", 4) } else { ("unit-rad", 3) };
            out.labels.push(Label { pos, owner_key: key, value: q[k], unit_key, decimals });
        }
        let speed = rotor_speeds.iter().take(2).map(|v| v * v).sum::<f64>().sqrt();
        let pos = [q[0] + 0.12, q[1], up];
        let owner_key = "group-mover";
        out.labels.push(Label { pos, owner_key, value: speed, unit_key: "unit-m-per-s", decimals: 2 });
    }
}

impl Planar {
    fn mover(&self, q: &[f64], parts: &mut Vec<Part>) {
        let (rot, at) = (Self::turned(q), [q[0], q[1], q[2]]);
        let mut put = |id, size: V3, middle: f64, color| {
            parts.push(Part::new(id, Shape::Box { size }, [0.0, 0.0, middle], color).carried(&rot, at));
        };
        put("mover", [self.side, self.side, self.thick], 0.5 * self.thick, [0.78, 0.8, 0.83]);
        // The magnets under the plate, and the bumper round it.
        let edge = self.side + 0.003;
        put("magnets", [self.side - 0.004, self.side - 0.004, 0.002], -0.0005, [0.12, 0.12, 0.13]);
        put("bumper", [edge, edge, 0.3 * self.thick], 0.4 * self.thick, [0.08, 0.08, 0.09]);
        if self.payload_share > 0.0 && self.load.mass > 0.0 {
            put("payload", self.load_size, self.load.height, [0.2, 0.55, 0.75]);
        }
    }
}
