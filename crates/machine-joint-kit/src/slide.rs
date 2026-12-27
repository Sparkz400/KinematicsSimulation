//! A carriage that slides along one axis, x (m), driven by a ball screw, a rack and pinion, or a linear motor. The
//! axis may be inclined (`slide.incline_deg`, 90 for a vertical axis moving up): gravity pulls along it by the sine.
//!
//! M = m (carriage plus payload), h = m g sin(incline). Screw and rack are `transmission::Converter`s behind the
//! joint's gearbox; the linear motor drives the carriage directly, its `[motor]` values read in N and m (force
//! constant in N/A, the forcer's mass as the rotor's inertia, not in `mass.carriage_kg`), and the attraction between
//! forcer and magnets presses on the guides (signal `axis.x.guide_load`, with the weights of carriage, payload and
//! forcer; judged by the guide checks) and adds its friction. The rack's feed force is the force on its teeth.

use crate::{axis, gravity, machine, payload, required_life};
use sim_components::chain::Mechanism;
use sim_components::joint::RotaryJoint;
use sim_components::transmission::{BallScrew, LinearMotor, RackPinion};
use sim_core::draw::{self, Motor, add};
use sim_core::{Config, ConfigError, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy)]
pub enum Kind {
    Screw,
    Rack,
    LinearMotor,
}

enum Drive {
    Screw(BallScrew),
    /// The rack and the efficiency in effect on its teeth.
    Rack(RackPinion, f64),
    /// The motor and the forcer's mass, which the guides carry beside the carriage.
    Linear(LinearMotor, f64),
}

pub struct Slide {
    drive: Drive,
    mass: f64,
    payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    g: f64,
    incline: f64,
    stroke: f64,
    required_life: Option<f64>,
    /// A gearbox before screw or rack (drawn, and it warms).
    geared: bool,
    /// Turns of the motor per turn of the screw or pinion.
    ratio: f64,
}

pub fn build(cfg: &Config, kind: Kind) -> Result<Box<dyn Machine>, ConfigError> {
    // A slide has no links to bend.
    sim_components::refuse_unmodelled(cfg, &["link_bending", "link_bending_reaction"])?;
    let mut joint = RotaryJoint::linear_from_config(cfg)?;
    let incline = cfg.f64("slide.incline_deg")?;
    if !(-90.0..=90.0).contains(&incline) {
        return Err(ConfigError::Invalid("slide.incline_deg".into()));
    }
    // The mesh friction's bristle is capped by the lighter of the rotor and the carriage (without the payload, which
    // may be off), as a winch's by its drum (`Converter::apply_to`).
    let carriage = cfg.positive("mass.carriage_kg")?;
    let (drive, lever) = match kind {
        Kind::Screw => {
            let screw = BallScrew::from_config(cfg)?;
            if screw.length < joint.range.1 {
                return Err(ConfigError::Invalid("screw.length_m".into()));
            }
            screw.converter(screw.softest_position()).apply_to(cfg, &mut joint, carriage)?;
            // The nut's preload drags like friction in the guides, as a force at the nut.
            if cfg.bool("effects.joint_friction")? {
                joint.friction.coulomb += screw.preload_torque() * screw.ratio();
                // With a presliding state the guides' breakaway level is above it by the same drag.
                if joint.friction.presliding > 0.0 {
                    joint.friction.stiction += screw.preload_torque() * screw.ratio();
                }
            }
            let lever = 1.0 / screw.ratio();
            (Drive::Screw(screw), Some(lever))
        }
        Kind::Rack => {
            let rack = RackPinion::from_config(cfg)?;
            rack.converter().apply_to(cfg, &mut joint, carriage)?;
            joint.gearbox.loose.end = sim_core::LooseEnd::Pinion;
            let lever = rack.radius();
            let efficiency = joint.extra_efficiency;
            (Drive::Rack(rack, efficiency), Some(lever))
        }
        Kind::LinearMotor => {
            let motor = LinearMotor::from_config(cfg)?;
            joint.ripple.cogging_order = motor.cogging_order();
            if cfg.bool("effects.joint_friction")? {
                let pressed = cfg.non_negative("linear_motor.guide_friction_coefficient")? * motor.attraction;
                joint.friction.coulomb += pressed;
                if joint.friction.presliding > 0.0 {
                    joint.friction.stiction += pressed;
                }
            }
            // The forcer moves with the carriage as a rotor turns with its shaft: its mass is `rotor_inertia_kgm2`.
            let forcer = joint.rotor_inertia;
            (Drive::Linear(motor, forcer), None)
        }
    };
    let slide = Slide {
        drive,
        mass: carriage,
        payload: payload(cfg, "mass.payload_kg")?,
        payload_share: 1.0,
        g: gravity(cfg)?,
        incline: incline.to_radians(),
        stroke: joint.range.1,
        required_life: required_life(cfg),
        geared: !joint.coupled,
        ratio: joint.gearbox.ratio,
    };
    let x = axis(cfg, "x", "axis-x", "m", joint.range)?;
    machine(cfg, slide, vec![(joint, lever, "m")], vec![x])
}

impl Slide {
    /// Where the carriage is drawn along the axis: at `q`, and `exaggeration` times as far off what the motor's shaft gives.
    fn carriage_at(&self, q: &[f64], rotors: &[f64], exaggeration: f64) -> f64 {
        let give = |per_turn: f64| draw::give(rotors[0] / self.ratio * per_turn, q[0], exaggeration);
        match &self.drive {
            Drive::Screw(s) => give(s.lead / TAU),
            Drive::Rack(r, _) => give(r.radius()),
            Drive::Linear(..) => q[0],
        }
    }

    /// The carriage at `x` and what it carries, the axis level.
    fn carriage(&self, x: f64) -> Vec<Part> {
        let carriage = Shape::Box { size: [0.15, 0.12, 0.06] };
        let mut parts = vec![Part::new("carriage", carriage, [x, 0.0, 0.03], [0.2, 0.22, 0.26])];
        if self.payload_share > 0.0 && self.payload > 0.0 {
            let load = Shape::Box { size: [0.1, 0.1, 0.08] };
            parts.push(Part::new("payload", load, [x, 0.0, 0.1], [0.2, 0.7, 0.3]));
        }
        parts
    }

    fn moving(&self) -> f64 {
        self.mass + self.payload_share * self.payload
    }
}

impl Mechanism for Slide {
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        use sim_core::model::{AxisJoint, Body, Model};
        let axis = [self.incline.cos(), 0.0, self.incline.sin()];
        let mut bodies = vec![Body::sliding("carriage", None, self.mass, AxisJoint { axis, ..Default::default() })];
        let payload = self.payload_share * self.payload;
        if payload > 0.0 {
            bodies.push(Body::payload(0, payload, [0.0; 3], [[0.0; 3]; 3]));
        }
        Ok(Model { gravity: self.g, bodies, ..Default::default() })
    }
    fn linear_motor(&self, _: usize) -> bool {
        matches!(self.drive, Drive::Linear(..))
    }
    /// Along the axis, x, with z across it: the carriage and payload, and the drive's rotor, a screw's about x, a
    /// pinion's about y; a linear motor's forcer moves with the carriage.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<sim_core::FrameMomentum> {
        let (sin, cos) = self.incline.sin_cos();
        let mut f = sim_core::FrameMomentum { gravity: [-self.g * sin, 0.0, -self.g * cos], ..Default::default() };
        sim_components::base::add_point(&mut f, self.moving(), [q[0], 0.0, 0.0], [qd[0], 0.0, 0.0]);
        match self.drive {
            Drive::Screw(_) => f.angular[0] += rotor_spin[0],
            Drive::Rack(..) => f.angular[1] += rotor_spin[0],
            Drive::Linear(_, forcer) => {
                // (Its own speed is the rotor's.)
                sim_components::base::add_point(&mut f, forcer, [q[0], 0.0, 0.0], [0.0; 3]);
                f.linear[0] += rotor_spin[0];
            }
        }
        Some(f)
    }
    fn dynamics(&self, _q: &[f64], _qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        mass[0] = self.moving();
        bias[0] = self.moving() * self.g * self.incline.sin();
    }
    fn potential(&self, q: &[f64]) -> f64 {
        self.moving() * self.g * self.incline.sin() * q[0]
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        match &self.drive {
            Drive::Screw(s) => s.signal_infos("1", "joint-1"),
            Drive::Rack(r, _) => vec![r.signal_info("1", "joint-1")],
            Drive::Linear(..) => vec![SignalInfo::new("axis.x.guide_load", "axis-x", "quantity-guide-load", "N")],
        }
    }
    fn signals(&self, _q: &[f64], qd: &[f64], _qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        match &self.drive {
            Drive::Screw(s) => s.signals(qd[0], force[0], out),
            Drive::Rack(_, efficiency) => out.push(RackPinion::feed_force(force[0], qd[0], *efficiency)),
            Drive::Linear(m, forcer) => out.push(m.attraction + (self.moving() + forcer) * self.g * self.incline.cos()),
        }
    }
    /// The linear motor's guides carry the attraction and the weight across the rail, whatever the acceleration along it.
    fn rigid_guide_loads(&self, _tool: &[f64], _acc: &[f64], out: &mut Vec<[f64; 2]>) {
        if let Drive::Linear(m, forcer) = &self.drive {
            out.push([m.attraction + (self.moving() + forcer) * self.g * self.incline.cos(), 0.0]);
        }
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        match &self.drive {
            Drive::Screw(s) => s.rating_checks("1", 0, self.required_life),
            Drive::Rack(r, _) => r.rating_checks("1", 0),
            Drive::Linear(..) => Vec::new(),
        }
    }

    /// The carriage runs on its rails; nothing else moves.
    fn own_parts_apart(&self) -> Option<&'static str> {
        Some("own-parts-one-guide")
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["carriage", "payload"]
    }

    /// On the carriage: what the drive pushes it with, and what the rails carry it with, its friction in it.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let sim_components::chain::Moving { q, qdd, force, .. } = moving;
        let tilt = draw::inclined(self.incline);
        let (sin, cos) = self.incline.sin_cos();
        let (m, z) = (self.moving(), if matches!(self.drive, Drive::Rack(..)) { -0.04 } else { -0.03 });
        let rails = [m * (qdd[0] + self.g * sin) - force[0], 0.0, m * self.g * cos];
        let key = if matches!(self.drive, Drive::Screw(_)) { "force-screw" } else { "force-drive" };
        for (up, force, owner_key) in [(z, [force[0], 0.0, 0.0], key), (0.0, rails, "force-guide")] {
            let [pos, force] = [[q[0], 0.0, up], force].map(|v| draw::apply(&tilt, v));
            out.push(sim_core::Arrow { pos, force, owner_key });
        }
    }

    /// Drawn level and then inclined as a whole: the frame with its rails, the screw with its bearings, coupling and motor
    /// at the start of the stroke, or the rack with the motor and pinion riding on the carriage, or the magnets; the
    /// carriage and the payload. Where the drive gives, the carriage is drawn `out.exaggeration` times as far off it.
    /// The carriage and its payload alone: the live check of the obstacles looks at them every step.
    fn solids(&self, q: &[f64], rotors: &[f64], _: &[f64], out: &mut Scene) {
        let (tilt, x) = (draw::inclined(self.incline), self.carriage_at(q, rotors, out.exaggeration));
        out.parts.extend(self.carriage(x).into_iter().map(|p| p.carried(&tilt, [0.0; 3])));
    }
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let (grey, steel, stroke) = ([0.62, 0.64, 0.68], [0.75, 0.75, 0.78], self.stroke);
        let (mut parts, half) = (Vec::new(), 0.5 * stroke);
        let x = self.carriage_at(q, rotors, out.exaggeration);
        let bed = |size: [f64; 3], y: f64, z: f64| (Shape::Box { size }, [half, y, z]);
        let (shape, at) = bed([stroke + 0.3, 0.16, 0.05], 0.0, -0.085);
        parts.push(Part::new("frame", shape, at, grey));
        for y in [-0.05, 0.05] {
            let (shape, at) = bed([stroke + 0.26, 0.016, 0.04], y, -0.04);
            parts.push(Part::new("rail", shape, at, steel).seen());
        }
        for (at, way) in [(-0.095, 1.0), (stroke + 0.095, -1.0)] {
            draw::limit_stop(&mut parts, [at, 0.05, 0.03], [way, 0.0, 0.0], [0.0, 0.0, -0.05]);
        }
        let color = [0.9, 0.45, 0.1];
        let geared = self.geared.then_some([0.036, 0.06]);
        // The motor turns the screw against x and the pinion with y as the carriage goes forwards.
        let unit = Motor { size: [0.07, 0.12, 0.07], gearbox: geared, rotor: rotors[0], reversed: true, color };
        let (label, unit_key, value, decimals, plug) = match &self.drive {
            Drive::Screw(s) => {
                let (radius, turn, z) = (0.5 * s.nominal_diameter, rotors[0] / self.ratio, -0.03);
                let screw = Shape::Screw { radius, length: stroke + 0.2, lead: s.lead };
                let along = draw::facing([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
                parts.push(Part::new("screw", screw, [half, 0.0, z], steel).facing(along).turned(turn));
                for at in [-0.09, stroke + 0.09] {
                    draw::bearing_block(&mut parts, &along, [at, 0.0, z], radius.max(0.015));
                }
                let nut = Shape::Cylinder { radius: 1.6 * radius, length: 0.05 };
                parts.push(Part::new("nut", nut, [x, 0.0, z], [0.5, 0.52, 0.55]).facing(along).seen());
                let held = Shape::Box { size: [0.04, 0.04, 0.02] };
                parts.push(Part::new("nut-bracket", held, [x, 0.0, -0.009], [0.35, 0.36, 0.4]).seen());
                draw::coupling(&mut parts, &along, [-0.125, 0.0, z], 1.3 * radius, 0.04, turn);
                let (at, rot) = ([-0.15, 0.0, z], draw::facing([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]));
                draw::motor(&mut parts, unit, &rot, at);
                ([-0.22, 0.0, 0.08], "unit-rpm", rotor_speeds[0] * 60.0 / TAU, 0, unit.plug(&rot, at))
            }
            Drive::Rack(r, _) => {
                let (radius, turn) = (r.radius(), rotors[0] / self.ratio);
                // Its pitch line on the top of the rack, beside the frame.
                let (y, z) = (0.095, -0.04);
                let (shape, at) = bed([stroke + 0.3, 0.025, 0.03], y, z - 0.015);
                parts.push(Part::new("rack", shape, at, [0.4, 0.4, 0.42]));
                let wheel = Shape::Cylinder { radius, length: 0.025 };
                let centre = [x, y, z + radius];
                parts.push(Part::new("pinion-gear", wheel, centre, [0.55, 0.55, 0.6]).pinion(r.teeth).turned(-turn));
                let at = [x, y + 0.013, z + radius];
                draw::motor(&mut parts, unit, &draw::UPRIGHT, at);
                let plug = unit.plug(&draw::UPRIGHT, at);
                (add(plug[1], [0.0, 0.0, 0.04]), "unit-rpm", rotor_speeds[0] * 60.0 / TAU, 0, plug)
            }
            Drive::Linear(..) => {
                let (shape, at) = bed([stroke + 0.2, 0.07, 0.02], 0.0, -0.05);
                parts.push(Part::new("magnet-track", shape, at, [0.25, 0.3, 0.5]));
                let forcer = Shape::Box { size: [0.12, 0.07, 0.03] };
                parts.push(Part::new(sim_core::scene::MOTOR_PART, forcer, [x, 0.0, -0.02], color));
                let plug = [[x - 0.05, 0.035, -0.02], [x - 0.05, 0.1, -0.02]];
                ([x, 0.0, 0.2], "unit-m-per-s", rotor_speeds[0], 2, plug)
            }
        };
        for (along, y) in [(-0.05, -0.05), (0.05, -0.05), (-0.05, 0.05), (0.05, 0.05)] {
            let block = Shape::Box { size: [0.045, 0.034, 0.03] };
            parts.push(Part::new("guide-block", block, [x + along, y, -0.015], [0.35, 0.36, 0.4]).seen());
        }
        parts.extend(self.carriage(x));
        match self.drive {
            // The motor stands: its cable down to the floor beside it.
            Drive::Screw(_) => draw::motor_cable(
                &mut parts,
                &[plug[0], plug[1], [-0.32, 0.1, 0.0], [-0.34, 0.13, -0.09], [-0.34, 0.2, -0.1]],
            ),
            // It rides: over a cable chain beside the frame, as long as the travel asks for.
            _ => {
                let (radius, y) = (0.0525, plug[1][1].max(0.0) + 0.06);
                // Its lower run lies on the floor the bed stands on.
                let fixed = [half, y, -0.094];
                let length = half + std::f64::consts::PI * radius + 0.08;
                let end = draw::cable_chain(
                    &mut parts,
                    fixed,
                    [plug[1][0], y, 0.0],
                    [1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    radius,
                    length,
                );
                draw::motor_cable(&mut parts, &[plug[0], plug[1], end]);
                draw::motor_cable(&mut parts, &[fixed, [half - 0.08, y + 0.02, -0.1], [half - 0.12, y + 0.08, -0.1]]);
            }
        }
        let tilt = draw::inclined(self.incline);
        out.parts.extend(parts.into_iter().map(|p| p.carried(&tilt, [0.0; 3])));
        out.tool = Some(draw::apply(&tilt, [x, 0.0, 0.0]));
        out.labels.push(Label {
            pos: draw::apply(&tilt, label),
            owner_key: "motor-joint-1",
            value,
            unit_key,
            decimals,
        });
        out.labels.push(Label {
            pos: draw::apply(&tilt, [half, 0.0, -0.15]),
            owner_key: "axis-x",
            value: q[0],
            unit_key: "unit-m",
            decimals: 3,
        });
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        let (s, c) = self.incline.sin_cos();
        Some([tool[0] * c, 0.0, tool[0] * s])
    }
}
