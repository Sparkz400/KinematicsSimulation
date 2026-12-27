//! A flying saw (or flying shear): a carriage that carries the saw along the material, driven by a pinion on a rack
//! behind a gearbox. The joint is the carriage's travel x (m) along the material, from its end stop. The cam's master is
//! the material, in metres, at `material.speed_m_s`; one cut length L of material per cut.
//!
//! The cam over one cut length, from the carriage waiting at `saw.home_m`:
//! 1. synchronise: the carriage's speed rises from 0 to the material's while the material runs v^2 / a
//!    (`saw.sync_acceleration_m_s2` = a, the mean acceleration). The speed blends as 3 u^2 - 2 u^3 (no jump in
//!    acceleration, peak 1.5 a), so the carriage covers half of that, v^2 / (2 a): the synchronisation distance.
//! 2. cut: the carriage runs with the material over the cut window W (`saw.cut_window_m`), for W / v seconds.
//! 3. leave the material: the mirror of 1, again v^2 / (2 a) of carriage travel.
//! 4. return: back by the whole stroke W + v^2 / a to home, by `saw.return_law` (VDI 2143), over the rest of the cut
//!    length, L - 2 v^2 / a - W of material.
//!
//! The cut (effects.process_force) pushes on the carriage along the material with a table over the way into the window
//! (`cut.position_m`, `cut.force_n`, positive along the material) while the carriage moves forwards.

use crate::{Table, axis, forwards, gravity, machine, master, payload};
use sim_components::cam::{Cam, Law, Segment};
use sim_components::chain::Mechanism;
use sim_components::joint::RotaryJoint;
use sim_components::transmission::RackPinion;
use sim_core::{CamMaster, Config, ConfigError, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo};
use std::f64::consts::TAU;

pub struct FlyingSaw {
    pub mass: f64,
    pub payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    pub payload_share: f64,
    pub home: f64,
    /// The carriage's travel from home to the start of the window, v^2 / (2 a).
    pub sync_distance: f64,
    pub window: f64,
    pub stroke: f64,
    pub(crate) cut: Option<Table>,
    pub cam: Cam,
    pub master: Option<CamMaster>,
    rack: RackPinion,
    efficiency: f64,
    /// Gravity, for the carriage's weight on a compliant base (`frame_momentum`).
    g: f64,
}

/// The carriage's height in the scene (`scene`) alone, m.
const CARRIAGE_Z: f64 = 0.35;

/// The flying saw's cam (the module's): material at `speed`, mean synchronising acceleration `acc`, cut window `window`,
/// cut length `length`, `law` for the return. `None` where the cut length leaves no room for the return.
pub fn saw_cam(speed: f64, acc: f64, window: f64, length: f64, law: Law) -> Option<Cam> {
    let sync = speed * speed / acc;
    let rest = length - 2.0 * sync - window;
    if !(rest > 0.0) {
        return None;
    }
    Cam::from_segments(&[
        Segment { master: sync, slave: sync / 2.0, law: Law::Poly345 },
        Segment { master: window, slave: window, law: Law::Linear },
        Segment { master: sync, slave: sync / 2.0, law: Law::Poly345 },
        Segment { master: rest, slave: -(window + sync), law },
    ])
    .ok()
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let mut joint = RotaryJoint::linear_from_config(cfg)?;
    let rack = RackPinion::from_config(cfg)?;
    // The mesh friction's bristle capped by the lighter of the rotor and the carriage (`Converter::apply_to`).
    let carriage = cfg.positive("mass.carriage_kg")?;
    rack.converter().apply_to(cfg, &mut joint, carriage)?;
    joint.gearbox.loose.end = sim_core::LooseEnd::Pinion;
    let lever = rack.radius();
    let (speed, acc) = (cfg.positive("material.speed_m_s")?, cfg.positive("saw.sync_acceleration_m_s2")?);
    let window = cfg.positive("saw.cut_window_m")?;
    let law = cfg
        .get("saw.return_law")?
        .as_str()
        .and_then(Law::from_name)
        .filter(|l| !matches!(l, Law::Dwell | Law::Linear))
        .ok_or_else(|| ConfigError::Invalid("saw.return_law".into()))?;
    let cam = saw_cam(speed, acc, window, cfg.positive("saw.cut_length_m")?, law)
        .ok_or_else(|| ConfigError::Invalid("saw.cut_length_m".into()))?;
    let home = cfg.non_negative("saw.home_m")?;
    let stroke = window + speed * speed / acc;
    if home + stroke > joint.range.1 {
        return Err(ConfigError::Invalid("saw.home_m".into()));
    }
    let saw = FlyingSaw {
        mass: carriage,
        payload: payload(cfg)?,
        payload_share: 1.0,
        home,
        sync_distance: speed * speed / (2.0 * acc),
        window,
        stroke,
        cut: if cfg.bool("effects.process_force")? {
            Some(Table::from_config(cfg, "cut.position_m", "cut.force_n")?)
        } else {
            None
        },
        master: master(cfg, speed, cam.period)?,
        cam,
        rack,
        efficiency: joint.extra_efficiency,
        g: gravity(cfg)?,
    };
    let x = axis(cfg, "x", "axis-x", "m", joint.range)?;
    machine(cfg, saw, (joint, Some(lever), "m"), x, false)
}

impl FlyingSaw {
    fn moving(&self) -> f64 {
        self.mass + self.payload_share * self.payload
    }
    /// The cut's force on the carriage at its travel and speed, N, along the material.
    pub fn cut_force(&self, x: f64, speed: f64) -> f64 {
        let Some(table) = &self.cut else { return 0.0 };
        table.at(x - self.home - self.sync_distance) * forwards(speed, 1e-3)
    }
}

impl Mechanism for FlyingSaw {
    /// In the tool pose's frame, which has the carriage at its x and at the height 0 (there is no z axis; a base's
    /// `pivot_m` counts from there): the carriage with the saw (and the blade, the payload), the pinion's rotor about y; the cut pushing the carriage along the material.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<sim_core::FrameMomentum> {
        let at = [q[0], 0.0, 0.0];
        let mut f = sim_core::FrameMomentum {
            gravity: [0.0, 0.0, -self.g],
            external: [self.cut_force(q[0], qd[0]), 0.0, 0.0],
            external_at: at,
            ..Default::default()
        };
        sim_components::base::add_point(&mut f, self.moving(), at, [qd[0], 0.0, 0.0]);
        f.angular[1] += rotor_spin[0];
        Some(f)
    }
    fn dynamics(&self, _q: &[f64], _qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        mass[0] = self.moving();
        bias[0] = 0.0;
    }
    fn potential(&self, _q: &[f64]) -> f64 {
        0.0
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn has_process(&self) -> bool {
        self.cut.is_some()
    }
    fn process_torque(&self, q: &[f64], qd: &[f64], out: &mut [f64]) {
        out[0] += self.cut_force(q[0], qd[0]);
    }
    fn cam(&self) -> Option<CamMaster> {
        self.master
    }
    /// The cam from home.
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        out[0] = self.cam.at(master);
        out[0][0] += self.home;
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        let (cam, home) = (self.cam.clone(), self.home);
        Some(std::sync::Arc::new(move |master, out: &mut [[f64; 4]]| {
            out[0] = cam.at(master);
            out[0][0] += home;
        }))
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        vec![
            self.rack.signal_info("1", "joint-1"),
            SignalInfo::new("saw.cut_force", "group-process", "quantity-process-force", "N"),
        ]
    }
    fn signals(&self, q: &[f64], qd: &[f64], _qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        out.push(RackPinion::feed_force(force[0], qd[0], self.efficiency));
        out.push(self.cut_force(q[0], qd[0]));
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        self.rack.rating_checks("1", 0)
    }

    /// The carriage runs on its rails; nothing else moves.
    fn own_parts_apart(&self) -> Option<&'static str> {
        Some("own-parts-one-guide")
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["carriage", "payload"]
    }

    /// From the front: the material on its table, the frame above it with the rails and the rack, the carriage hanging the
    /// saw into the material while it runs forwards through the window it cuts in, which is marked on the frame.
    /// On the carriage: the rack's push on the pinion, the cut's on the blade, and what the guides carry.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let sim_components::chain::Moving { q, qd, qdd, force, .. } = moving;
        let (x, m) = (q[0], self.moving());
        let cut = self.cut_force(x, qd[0]);
        let mut put = |pos, force, owner_key| out.push(sim_core::Arrow { pos, force, owner_key });
        put([x, 0.1625, 0.31], [force[0], 0.0, 0.0], "force-drive");
        put([x, 0.0, 0.0], [cut, 0.0, 0.0], "force-process");
        put([x, 0.0, CARRIAGE_Z - 0.04], [m * qdd[0] - force[0] - cut, 0.0, m * self.g], "force-guide");
    }
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        use crate::draw::*;
        let end = self.home + self.stroke + 0.3;
        let x = q[0];
        for y in [-0.1, 0.1] {
            out.parts.push(block("frame", [-0.3, y - 0.03, 0.2], [end, y + 0.03, 0.29], GREY));
            out.parts
                .push(block("rail", [-0.25, y - 0.01, 0.29], [end - 0.05, y + 0.01, CARRIAGE_Z - 0.04], STEEL).seen());
            for (post, foot) in [(-0.3, 0.06), (end - 0.06, 0.06)] {
                let y = 2.0 * y;
                out.parts.push(block("post", [post, y - 0.03, -0.1], [post + foot, y + 0.03, 0.25], GREY));
            }
        }
        for post in [-0.3, end - 0.06] {
            out.parts.push(block("frame", [post, -0.17, 0.2], [post + 0.06, 0.17, 0.25], GREY));
            // Under the table the material lies on.
            out.parts.push(block("frame", [post, -0.17, -0.09], [post + 0.06, 0.17, -0.05], GREY));
        }
        let material = [[-0.5, -0.1, -0.02], [end + 0.5, 0.1, 0.02]];
        out.parts.push(block("material", material[0], material[1], [0.7, 0.7, 0.75]));
        out.parts.push(block("material-table", [-0.45, -0.13, -0.05], [end + 0.45, 0.13, -0.02], [0.4, 0.42, 0.45]));
        let start = self.home + self.sync_distance;
        out.parts.push(block("window", [start, -0.14, 0.24], [start + self.window, -0.13, 0.25], [0.85, 0.3, 0.2]));
        let carriage = Shape::Box { size: [0.25, 0.25, 0.08] };
        out.parts.push(Part::new("carriage", carriage, [x, 0.0, CARRIAGE_Z], DARK));
        if self.payload_share > 0.0 && self.payload > 0.0 {
            // The saw's own stroke is no axis of the model: it is drawn down where the cut's force acts, on the way through
            // the window, a tenth of it to come in and to go out.
            let edge = 0.1 * self.window;
            let inside = ((x - start).min(start + self.window - x) / edge).clamp(0.0, 1.0);
            let down = 0.055 * inside * forwards(rotor_speeds[0] * self.rack.radius(), 1e-3);
            let z = 0.15 - down;
            let blade = Shape::Cylinder { radius: 0.12, length: 0.004 };
            let across = sim_core::draw::facing([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
            out.parts.push(Part::new("payload", blade, [x, 0.0, z], [0.85, 0.85, 0.9]).facing(across));
            let spindle = Shape::Cylinder { radius: 0.03, length: 0.1 };
            out.parts.push(Part::new("saw-spindle", spindle, [x + 0.05, 0.0, z], DISC).facing(across).seen());
            out.parts.push(block("saw-arm", [x + 0.06, -0.02, z], [x + 0.1, 0.02, CARRIAGE_Z - 0.04], DISC).seen());
        }
        // The rack behind the frame, the pinion on top of it, the motor behind the pinion on the carriage's bracket.
        let (y, radius) = (0.15, self.rack.radius());
        out.parts.push(block("rack", [-0.3, y, 0.29], [end, y + 0.025, 0.31], [0.4, 0.4, 0.42]));
        let pinion = Shape::Cylinder { radius, length: 0.025 };
        let place = [x, y + 0.0125, 0.31 + radius];
        out.parts.push(
            Part::new("pinion-gear", pinion, place, [0.55, 0.55, 0.6]).pinion(self.rack.teeth).turned(-x / radius),
        );
        let at = [x, y + 0.026, 0.31 + radius];
        let gearbox = [0.045, 0.06];
        // From the gearbox's top up, whatever the pinion's radius.
        let under = at[2] + gearbox[0];
        out.parts.push(block("bracket", [x - 0.06, 0.1, under], [x + 0.06, 0.2, CARRIAGE_Z + 0.05], DISC).seen());
        let m = sim_core::draw::Motor {
            size: [0.09, 0.13, 0.09],
            gearbox: Some(gearbox),
            rotor: rotors[0],
            reversed: true,
            color: [0.9, 0.45, 0.1],
        };
        sim_core::draw::motor(&mut out.parts, m, &sim_core::draw::UPRIGHT, at);
        let plug = m.plug(&sim_core::draw::UPRIGHT, at);
        // Over a cable chain that lies along the frame's back.
        let (middle, way) = (0.5 * end, [1.0, 0.0, 0.0]);
        let (fixed, moving) = ([middle, 0.42, 0.2], [x, 0.42, 0.0]);
        let length = 0.5 * end + 0.35;
        let last = sim_core::draw::cable_chain(&mut out.parts, fixed, moving, way, [0.0, 0.0, 1.0], 0.06, length);
        sim_core::draw::motor_cable(&mut out.parts, &[plug[0], plug[1], last]);
        sim_core::draw::motor_cable(
            &mut out.parts,
            &[
                fixed,
                [middle - 0.1, 0.44, 0.19],
                [middle - 0.12, 0.48, 0.1],
                [middle - 0.12, 0.48, -0.05],
                [middle - 0.12, 0.52, -0.09],
                [middle - 0.12, 0.68, -0.09],
            ],
        );
        out.parts.push(block("chain-tray", [-0.2, 0.39, 0.17], [end, 0.45, 0.18], GREY).seen());
        for (at, way) in [(-0.14, 1.0), (end - 0.14, -1.0)] {
            let foot = [0.0, 0.0, 0.29 - CARRIAGE_Z];
            sim_core::draw::limit_stop(&mut out.parts, [at, -0.1, CARRIAGE_Z], [way, 0.0, 0.0], foot);
        }
        out.labels.push(Label {
            pos: [x, 0.2, 0.55],
            owner_key: "motor-joint-1",
            value: rotor_speeds[0] * 60.0 / TAU,
            unit_key: "unit-rpm",
            decimals: 0,
        });
        out.labels.push(Label {
            pos: [x, 0.0, 0.5],
            owner_key: "axis-x",
            value: q[0],
            unit_key: "unit-m",
            decimals: 3,
        });
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some([tool[0], 0.0, 0.35])
    }
}
