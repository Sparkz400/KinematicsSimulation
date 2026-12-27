//! A belt conveyor for piece goods (`belt-conveyor`): an endless belt on carrying rollers between a drive drum at its end
//! and a tail drum, pretensioned by a screw take-up, with goods on it and, with `effects.accumulation`, a queue of
//! goods that a stop holds in place while the belt runs on beneath it. (The moving belt a robot picks from, `[conveyor]`, is
//! a target without a drive; this is the machine that moves one.)
//!
//! The joint is the drive drum's surface travel s; the belt's slip on the drum b and the goods' slip on the belt l are
//! passive joints without a spring (`effects.belt_slip`, `effects.load_slip`), so that the belt runs at s' + b' and the
//! goods at s' + b' + l':
//!
//! ```text
//! T = m_d s'^2 / 2 + m_b (s' + b')^2 / 2 + m_l (s' + b' + l')^2 / 2,   V = m_l g sin(delta) (s + b + l)
//! ```
//!
//! m_d the drive drum's inertia at its surface, m_b the belt's mass with the tail drum's and the rollers' (thin shells: their
//! mass is what they add at the surface).
//!
//! - Main resistance (DIN 22101): C f g (m_R + (m_belt + m_l) cos(delta)) against the belt's motion, f the artificial
//!   coefficient of friction, C the factor for the secondary resistances. The held goods add mu_h m_h g cos(delta).
//! - Drum: the strands pull with T1 + T2 = 2 T0, as the belt's length is fixed; the drum passes on at most
//!   F_max = 2 T0 (e^(mu a) - 1) / (e^(mu a) + 1) (Euler and Eytelwein, T1 / T2 = e^(mu a)) and, below it, the belt
//!   creeps on it elastically by F / EA of its speed, F = F_max tanh(EA dv / (v F_max)), v the drum's speed. That is where the
//!   pull settles, over a turn by the arc of contact: the belt on the arc is a spring K = EA / (R a) that the drum's turning lets
//!   go of, F' = K (dv - |v| (F_max / EA) atanh(F / F_max)) (LuGre's bristles). A drum that stands lets go of nothing: it holds
//!   the belt.
//! - Goods: the belt takes them along with at most mu m_l g cos(delta), smoothed over `load.friction_smoothing_m_s`, and below that
//!   they stick: a presliding friction (`ShaftFriction::presliding_force`, Dahl) of `load.presliding_stiffness_n_m`.
//!
//! Checks: the grip the drum uses of F_max, the tight strand's tension against the belt's permissible one, the sag
//! between two rollers, q g a / (8 T) of their distance a, under the goods with the slack strand's tension, and the grip
//! the goods use of theirs.
//!
//! Not modelled: the belt's elongation along its length as waves (a short belt), its flexing round the drums (in C), its tracking.

use crate::{axis, gravity, machine, payload};
use sim_components::base::add_point;
use sim_components::cam::{Cam, Law, Segment};
use sim_components::chain::{Mechanism, Moving};
use sim_components::joint::RotaryJoint;
use sim_components::mech::{HardStop, ShaftFriction};
use sim_components::rigid::V3;
use sim_components::transmission::Converter;
use sim_core::draw::{self, Motor, add};
use sim_core::{
    CamMaster, Config, ConfigError, FrameMomentum, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo,
};
use std::f64::consts::{PI, TAU};

/// The most of a slip's time constant a sub-step may take: well within what the integrator (RK4, 2.78) stands.
const STEP: f64 = 1.5;
/// The most of F_max the drum passes on. shortcut: a step takes the creep of its start, which runs away beyond; an implicit step if a
/// thousandth of the grip ever matters.
const FULL_GRIP: f64 = 0.999;

struct Conveyor {
    /// Drive drum's inertia and the belt's with all it turns, at the belt.
    drum: f64,
    belt: f64,
    /// The belt's own mass and the rollers', which the main resistance is reckoned with.
    belt_mass: f64,
    rollers: f64,
    /// The belt's mass per metre and the rollers' distance on the carrying side.
    per_metre: f64,
    pitch: f64,
    payload: f64,
    payload_share: f64,
    load_length: f64,
    /// The held goods' mass and their friction force.
    held: f64,
    held_drag: f64,
    /// C f, 0 without friction.
    resistance: f64,
    smoothing: f64,
    /// The pretension of each strand, F_max, EA, and the stiffness and damping of the belt on the arc of contact.
    pretension: f64,
    grip: f64,
    stiffness: f64,
    arc: f64,
    arc_damping: f64,
    load_friction: f64,
    load_smoothing: f64,
    load_stiffness: f64,
    stuck: std::cell::Cell<Stuck>,
    slips: [bool; 2],
    g: f64,
    incline: f64,
    limits: Limits,
    length: f64,
    width: f64,
    radius: f64,
    run: f64,
    cycle: Option<(Cam, CamMaster, f64)>,
}

/// Where the last step left the slips that stick: the belt's slip on the drum, the drum's travel and the force between them; the
/// goods' slip on the belt and its force. NaN before the first step: they then hold what weighs on them.
#[derive(Clone, Copy)]
struct Stuck {
    belt: [f64; 3],
    goods: [f64; 2],
}

struct Limits {
    grip: f64,
    tension: f64,
    sag: f64,
    load_grip: f64,
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let (conveyor, joint) = assemble(cfg)?;
    let (radius, x) = (conveyor.radius, axis(cfg, "x", "axis-x", "m", joint.range)?);
    machine(cfg, conveyor, vec![(joint, Some(radius), "m")], vec![x])
}

fn assemble(cfg: &Config) -> Result<(Conveyor, RotaryJoint), ConfigError> {
    sim_components::refuse_unmodelled(cfg, &["link_bending", "link_bending_reaction"])?;
    let (length, width) = (cfg.positive("belt.length_m")?, cfg.positive("belt.width_m")?);
    let radius = cfg.positive("drum.radius_m")?;
    let per_metre = cfg.positive("belt.mass_per_m2_kg_m2")? * width;
    let belt_mass = per_metre * (2.0 * length + TAU * radius);
    let (pitch, back) = (cfg.positive("rollers.pitch_m")?, cfg.positive("rollers.return_pitch_m")?);
    let rollers = cfg.positive("rollers.mass_kg")? * length * (1.0 / pitch + 1.0 / back);
    let drum = cfg.positive("drum.inertia_kgm2")? / (radius * radius);
    let incline = cfg.f64("belt.incline_deg")?;
    if !(-30.0..=30.0).contains(&incline) {
        return Err(ConfigError::Invalid("belt.incline_deg".into()));
    }
    let (g, cos) = (gravity(cfg)?, incline.to_radians().cos());
    let friction = cfg.bool("effects.joint_friction")?;
    let on = |value: f64| if friction { value } else { 0.0 };
    let resistance = cfg.positive("rollers.friction_coefficient")? * cfg.positive("rollers.secondary_factor")?;
    let held = if cfg.bool("effects.accumulation")? { cfg.non_negative("accumulation.held_kg")? } else { 0.0 };
    let pretension = cfg.positive("belt.pretension_n")?;
    let wrap = (cfg.positive("drum.friction_coefficient")? * cfg.positive("drum.wrap_deg")?.to_radians()).exp();
    let run = cfg.positive("belt.run_m")?;
    let mut joint =
        RotaryJoint::with(cfg, ShaftFriction { smoothing: 1.0, ..ShaftFriction::NONE }, HardStop::NONE, (0.0, run))?;
    Converter {
        lever: radius,
        stiffness: cfg.positive("drum.coupling_stiffness_nm_rad")? / (radius * radius),
        backlash: 0.0,
        efficiency: 1.0,
        inertia: 0.0,
        damping_ratio: cfg.non_negative("drum.coupling_damping_ratio")?,
    }
    .apply_to(cfg, &mut joint, drum)?;
    let belt = belt_mass + rollers + cfg.positive("drum.tail_inertia_kgm2")? / (radius * radius);
    let stiffness = cfg.positive("belt.stiffness_n")?;
    let arc = stiffness / (radius * cfg.positive("drum.wrap_deg")?.to_radians());
    let conveyor = Conveyor {
        drum,
        belt,
        belt_mass,
        rollers,
        per_metre,
        pitch,
        payload: payload(cfg, "mass.payload_kg")?,
        payload_share: 1.0,
        load_length: cfg.positive("load.length_m")?,
        held,
        held_drag: on(cfg.non_negative("accumulation.friction_coefficient")? * held * g * cos),
        resistance: on(resistance),
        smoothing: cfg.positive("rollers.friction_smoothing_m_s")?,
        pretension,
        grip: 2.0 * pretension * (wrap - 1.0) / (wrap + 1.0),
        stiffness,
        arc,
        arc_damping: 2.0 * cfg.positive("drum.grip_damping_ratio")? * (arc / (1.0 / drum + 1.0 / belt)).sqrt(),
        load_friction: cfg.positive("load.friction_coefficient")?,
        load_smoothing: cfg.positive("load.friction_smoothing_m_s")?,
        load_stiffness: cfg.positive("load.presliding_stiffness_n_m")?,
        stuck: std::cell::Cell::new(Stuck { belt: [f64::NAN; 3], goods: [f64::NAN; 2] }),
        slips: [cfg.bool("effects.belt_slip")?, cfg.bool("effects.load_slip")?],
        g,
        incline: incline.to_radians(),
        limits: Limits {
            grip: cfg.positive("drum.max_grip_share")?,
            tension: cfg.positive("belt.permissible_tension_n_m")? * width,
            sag: cfg.positive("belt.max_sag")?,
            load_grip: cfg.positive("load.max_grip_share")?,
        },
        length,
        width,
        radius,
        run,
        cycle: cycle(cfg)?,
    };
    Ok((conveyor, joint))
}

#[cfg(test)]
#[path = "conveyor_tests.rs"]
mod tests;

/// The electronic cam of the clocked belt (`cam.run`): one pitch on by the law in a share of the period, then it stands.
fn cycle(cfg: &Config) -> Result<Option<(Cam, CamMaster, f64)>, ConfigError> {
    let (pitch, share) = (cfg.positive("cam.pitch_m")?, cfg.positive("cam.motion_share")?);
    let (period, ramp_s) = (cfg.positive("cam.period_s")?, cfg.positive("cam.ramp_s")?);
    let name = cfg.get("cam.law")?.as_str().unwrap_or_default();
    let law = Law::from_name(name).ok_or_else(|| ConfigError::Invalid("cam.law".into()))?;
    if share >= 1.0 {
        return Err(ConfigError::Invalid("cam.motion_share".into()));
    }
    let stands = Segment { master: 1.0 - share, slave: 0.0, law: Law::Dwell };
    let cam = Cam::from_segments(&[Segment { master: share, slave: pitch, law }, stands])
        .map_err(|_| ConfigError::Invalid("cam.motion_share".into()))?;
    let start = cfg.f64s("start.pose")?.first().copied().unwrap_or(0.0);
    Ok(cfg.bool("cam.run")?.then_some((cam, CamMaster { speed: 1.0 / period, period: 1.0, ramp_s }, start)))
}

impl Conveyor {
    fn load(&self) -> f64 {
        self.payload_share * self.payload
    }
    /// The slips of the belt on the drum and of the goods on the belt (or their rates), 0 where they are off.
    fn slip(&self, q: &[f64]) -> [f64; 2] {
        let [b, _] = self.slips;
        let at = |on: bool, i: usize| if on { q.get(i).copied().unwrap_or(0.0) } else { 0.0 };
        [at(b, 1), at(self.slips[1], 1 + usize::from(b))]
    }
    /// The main resistance and the held goods', against the belt's motion.
    fn drag(&self, belt_speed: f64) -> f64 {
        let weight = self.g * (self.rollers + (self.belt_mass + self.load()) * self.incline.cos());
        self.resistance * weight * (belt_speed / self.smoothing).tanh()
            + self.held_drag * (belt_speed / self.load_smoothing).tanh()
    }
    /// What the goods weigh down the slope.
    fn pull(&self) -> f64 {
        self.load() * self.g * self.incline.sin()
    }
    /// The force of the belt on the arc of contact, without its damping: from where the last step ended on by the slip `b` less what
    /// the drum's travel `s` lets go of; and the slip per travel it lets go of.
    fn grip_at(&self, b: f64, s: f64) -> (f64, f64) {
        let ([b0, s0, f0], most) = (self.stuck.get().belt, FULL_GRIP * self.grip);
        let f0 = (if f0.is_nan() { -self.pull() } else { f0 }).clamp(-most, most);
        let creep = self.grip / self.stiffness * (f0 / self.grip).atanh();
        let on = if b0.is_nan() { 0.0 } else { self.arc * (b - b0 - (s - s0).abs() * creep) };
        ((f0 + on).clamp(-most, most), creep)
    }
    /// What the drum pulls the belt back with where that runs ahead of it, at all joints' `q` and `qd`.
    fn hold(&self, q: &[f64], qd: &[f64]) -> f64 {
        let ((force, creep), most) = (self.grip_at(self.slip(q)[0], q[0]), FULL_GRIP * self.grip);
        (force + self.arc_damping * (self.slip(qd)[0] - qd[0].abs() * creep)).clamp(-most, most)
    }
    fn load_grip(&self) -> f64 {
        self.load_friction * self.load() * self.g * self.incline.cos()
    }
    /// The goods' friction at the slip `l`, without its damping.
    fn stick_at(&self, l: f64, rate: f64) -> f64 {
        let ([l0, z0], level) = (self.stuck.get().goods, self.load_grip());
        if l0.is_nan() {
            return (-self.pull()).clamp(-level, level);
        }
        let friction = ShaftFriction {
            coulomb: level,
            stiction: level,
            presliding: self.load_stiffness,
            anchor: [l0, z0],
            ..ShaftFriction::NONE
        };
        friction.presliding_force(l, rate).clamp(-level, level)
    }
    fn hold_load(&self, l: f64, rate: f64) -> f64 {
        let level = self.load_grip();
        (self.stick_at(l, rate) + level * (rate / self.load_smoothing).tanh()).clamp(-level, level)
    }
    /// What the drum passes on to the belt, from the force the gearbox gives the drum.
    fn passed_on(&self, qdd: &[f64], force: &[f64]) -> f64 {
        force[0] - self.drum * qdd[0]
    }
}

/// The mass the slip of goods that are not there has, kg, and its damper, N s/m: it comes to rest and moves nothing else.
const GONE: [f64; 2] = [1.0, 10.0];

impl Mechanism for Conveyor {
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let n = q.len();
        let ([drum_slip, load_slip], load) = (self.slip(qd), self.load());
        // Which coordinates move the belt and the goods.
        let goods = self.slips[1].then_some(n - 1);
        let moves_belt = |i: usize| Some(i) != goods;
        let pull = self.pull();
        let drag = self.drag(qd[0] + drum_slip);
        for r in 0..n {
            for c in 0..n {
                mass[r * n + c] = load + if moves_belt(r) && moves_belt(c) { self.belt } else { 0.0 };
            }
            bias[r] = pull + if moves_belt(r) { drag } else { 0.0 };
        }
        mass[0] += self.drum;
        if self.slips[0] {
            bias[1] += self.hold(q, qd);
        }
        if let Some(l) = goods {
            bias[l] += self.hold_load(q[l], load_slip);
            if load == 0.0 {
                mass[l * n + l] = GONE[0];
                bias[l] = GONE[1] * load_slip;
            }
        }
    }
    fn potential(&self, q: &[f64]) -> f64 {
        let [b, l] = self.slip(q);
        self.load() * self.g * self.incline.sin() * (q[0] + b + l)
    }
    fn passive_joints(&self) -> Vec<(f64, f64)> {
        vec![(0.0, 0.0); self.slips.iter().filter(|on| **on).count()]
    }
    fn passive_signals(&self) -> Vec<SignalInfo> {
        let of =
            [("belt.slip", "group-belt", "quantity-belt-slip"), ("load.slip", "group-goods", "quantity-load-slip")];
        let there = of.into_iter().zip(self.slips).filter(|(_, on)| *on);
        there.map(|((id, owner, key), _)| SignalInfo::new(id, owner, key, "m")).collect()
    }
    /// (The slips' friction and the resistances are `loss_row`'s.)
    fn passive_loss_row(&self) -> Option<(&'static str, &'static str)> {
        None
    }
    fn loss_row(&self) -> Option<[&'static str; 3]> {
        Some(["belt", "group-belt", "quantity-friction-power"])
    }
    fn loss_power(&self, q: &[f64], qd: &[f64]) -> f64 {
        let [b, l] = self.slip(qd);
        let gone = if self.load() == 0.0 { GONE[1] * l * l } else { self.hold_load(self.slip(q)[1], l) * l };
        let creep = if self.slips[0] { self.hold(q, qd) * b } else { 0.0 };
        self.drag(qd[0] + b) * (qd[0] + b) + creep + gone
    }
    /// The arc of contact holds belt and drum together stiffly and well damped.
    fn substeps_wanted(&self, _q: &[f64], _qd: &[f64], dt: f64) -> u32 {
        if !self.slips[0] {
            return 1;
        }
        let light = 1.0 / self.drum + 1.0 / self.belt;
        let rate = (self.arc_damping * light).max((self.arc * light).sqrt());
        (rate * dt / STEP).ceil().clamp(1.0, 64.0) as u32
    }
    fn after_step(&mut self, q: &[f64], qd: &[f64]) {
        let ([b, l], rate) = (self.slip(q), self.slip(qd)[1]);
        let belt = [b, q[0], self.grip_at(b, q[0]).0];
        // The next goods stick where they are put.
        let goods = if self.load() > 0.0 { [l, self.stick_at(l, rate)] } else { [f64::NAN; 2] };
        self.stuck.set(Stuck { belt, goods });
    }
    fn memory(&self) -> Vec<f64> {
        let Stuck { belt, goods } = self.stuck.get();
        [&belt[..], &goods[..]].concat()
    }
    fn set_memory(&self, memory: &[f64]) {
        let [b, s, f, l, z] = memory.try_into().unwrap_or([f64::NAN; 5]);
        self.stuck.set(Stuck { belt: [b, s, f], goods: [l, z] });
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    /// Along the belt, x, the carrying strand at z = 0 and the other a drum's diameter below: the strands' momenta cancel and
    /// turn about y with the drums, the goods' stays.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<FrameMomentum> {
        let (sin, cos) = self.incline.sin_cos();
        let mut f = FrameMomentum { gravity: [-self.g * sin, 0.0, -self.g * cos], ..Default::default() };
        let ([b, l], [bd, ld]) = (self.slip(q), self.slip(qd));
        add_point(&mut f, self.load(), [q[0] + b + l, 0.0, 0.0], [qd[0] + bd + ld, 0.0, 0.0]);
        f.angular[1] += self.radius * (self.drum * qd[0] + self.belt * (qd[0] + bd)) + rotor_spin[0];
        Some(f)
    }

    fn cam(&self) -> Option<CamMaster> {
        self.cycle.as_ref().map(|c| c.1)
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        if let Some((cam, _, start)) = &self.cycle {
            out[0] = cam.at(master);
            out[0][0] += start;
        }
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        let (cam, _, start) = self.cycle.clone()?;
        Some(std::sync::Arc::new(move |master, out: &mut [[f64; 4]]| {
            out[0] = cam.at(master);
            out[0][0] += start;
        }))
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let belt = |id: &str, key, unit| SignalInfo::new(format!("belt.{id}"), "group-belt", key, unit);
        vec![
            belt("speed", "quantity-belt-speed", "m/s"),
            belt("pull", "quantity-belt-pull", "N"),
            belt("tension_tight", "quantity-tension-tight", "N"),
            belt("tension_slack", "quantity-tension-slack", "N"),
            belt("grip_share", "quantity-grip-share", "1"),
            belt("sag", "quantity-belt-sag", "1"),
            SignalInfo::new("load.speed", "group-goods", "quantity-load-speed", "m/s"),
            SignalInfo::new("load.grip_share", "group-goods", "quantity-grip-share", "1"),
        ]
    }
    fn signals(&self, _q: &[f64], qd: &[f64], qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        let ([b, l], [bdd, ldd]) = (self.slip(qd), self.slip(qdd));
        let (pull, load) = (self.passed_on(qdd, force), self.load());
        let half = 0.5 * pull.abs();
        let slack = self.pretension - half;
        // Per metre under the goods, and as much of the pitch as the parabola between two rollers hangs down.
        let weight = (self.per_metre + load / self.load_length) * self.g * self.incline.cos();
        let sag = weight * self.pitch / (8.0 * slack.max(1e-3 * self.pretension));
        let on_load = load * (qdd[0] + bdd + ldd + self.g * self.incline.sin());
        let used = if load > 0.0 && self.g > 0.0 { on_load.abs() / self.load_grip() } else { 0.0 };
        let grip = pull.abs() / self.grip;
        out.extend([qd[0] + b, pull, self.pretension + half, slack, grip, sag, qd[0] + b + l, used]);
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let check = |check, signal: &str, motor, limit, keys: &[&str]| RatingCheck {
            check,
            signal: signal.into(),
            motor,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(keys),
        };
        let l = &self.limits;
        vec![
            check("drum-grip", "belt.grip_share", Some(0), l.grip, &["drum.max_grip_share"]),
            check(
                "conveyor-tension",
                "belt.tension_tight",
                None,
                l.tension,
                &["belt.permissible_tension_n_m", "belt.width_m"],
            ),
            check("belt-sag", "belt.sag", None, l.sag, &["belt.max_sag"]),
            check("load-grip", "load.grip_share", None, l.load_grip, &["load.max_grip_share"]),
        ]
    }

    /// The goods, each its own body, and before them the held ones at their stop.
    fn own_bodies(&self) -> Option<sim_core::OwnBodies> {
        let joints = vec![(0, 1)];
        Some((joints, |part, k| match part.id {
            "stop" => Some(0),
            "held-goods" => Some(1),
            "payload" => Some(2 + k),
            _ => None,
        }))
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["payload"]
    }
    /// The drum's pull on the belt, and the stop's push on the goods it holds while the belt drags on them.
    fn forces(&self, moving: Moving, out: &mut Vec<sim_core::Arrow>) {
        let tilt = draw::inclined(self.incline);
        let head = self.length - self.before();
        let belt = moving.qd[0] + self.slip(moving.qd)[0];
        let stop = self.held_drag * (belt / self.load_smoothing).tanh();
        for (at, force, owner_key) in
            [([head, 0.0, 0.0], moving.force[0], "force-belt"), ([head - 0.15, 0.0, 0.1], -stop, "force-stop")]
        {
            let [pos, force] = [at, [force, 0.0, 0.0]].map(|v| draw::apply(&tilt, v));
            out.push(sim_core::Arrow { pos, force, owner_key });
        }
    }
    fn solids(&self, q: &[f64], _: &[f64], _: &[f64], out: &mut Scene) {
        let mut parts = Vec::new();
        self.goods(q, &mut parts);
        self.tilt(parts, out);
    }
    /// The frame on its legs, the two drums in their bearings and the rollers, the belt round them with marks that run with it,
    /// the guides beside the goods, the goods, the held ones at their stop, and the geared motor beside the drive drum with its
    /// cable down the last leg.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        let (grey, steel, rubber) = ([0.62, 0.64, 0.68], [0.75, 0.75, 0.78], [0.13, 0.15, 0.17]);
        let (l, w, r) = (self.length, self.width, self.radius);
        // The goods' middle at the start of the run is `BEFORE` behind the tail drum's axis.
        let (tail, head) = (-self.before(), self.length - self.before());
        let belt_at = q[0] + self.slip(q)[0];
        let mut parts = Vec::new();
        let flat = |size: V3| Shape::Box { size };
        let (dark, floor) = ([0.3, 0.32, 0.36], -r - 0.66);
        let legs: [f64; 4] = std::array::from_fn(|i| tail + 0.3 + (l - 0.6) * i as f64 / 3.0);
        for side in [-1.0, 1.0] {
            let y = side * (0.5 * w + 0.05);
            parts.push(Part::new("frame", flat([l + 0.1, 0.03, 0.12]), [tail + 0.5 * l, y, -r], grey));
            for x in legs {
                let tall = 0.6 - draw::FOOT;
                parts.push(Part::new("frame", flat([0.06, 0.04, tall]), [x, y, -r - 0.06 - 0.5 * tall], grey));
                draw::levelling_foot(&mut parts, [x, y, floor]);
            }
            // The guides that keep the goods on the belt, a hand's breadth over it, held from the frame every metre.
            let guide = side * (0.35 * w + 0.036);
            parts.push(Part::new("guide", flat([l - 0.5, 0.012, 0.05]), [tail + 0.5 * l, guide, 0.1], steel).seen());
            let holders = (l - 0.8).ceil().max(1.0) as usize;
            for i in 0..=holders {
                let x = tail + 0.4 + (l - 0.8) * i as f64 / holders as f64;
                let post = side * (0.5 * w + 0.071);
                let up = flat([0.03, 0.012, 0.2 + r]);
                parts.push(Part::new("guide-holder", up, [x, post, 0.5 * (0.12 - r) - 0.02], dark).seen());
                let arm = Shape::Segment { to: [x, post, 0.1], width: 0.012 };
                parts.push(Part::new("guide-arm", arm, [x, guide, 0.1], steel).seen());
            }
        }
        for x in legs {
            let across = flat([0.04, w + 0.06, 0.04]);
            parts.push(Part::new("frame", across, [x, 0.0, floor + 0.2], grey));
        }
        for (x, turned) in [(tail, belt_at), (head, q[0])] {
            let drum = Shape::Cylinder { radius: r - 0.003, length: w + 0.07 };
            parts.push(Part::new("drum", drum, [x, 0.0, -r - 0.003], steel).turned(-turned / r));
            // Its shaft's flange bearings outside the frame; at the tail in a plate whose screw tensions the belt.
            for side in [-1.0, 1.0] {
                let at = |out: f64| [x, side * (0.5 * w + 0.065 + out), -r - 0.003];
                if x == tail {
                    let plate = flat([0.16, 0.008, 0.09]);
                    parts.push(Part::new("tension-plate", plate, at(0.004), dark).seen());
                    let lug = flat([0.012, 0.032, 0.034]);
                    parts.push(Part::new("tension-lug", lug, add(at(0.02), [0.07, 0.0, 0.0]), dark).seen());
                    let screw = Shape::Segment { to: add(at(0.02), [0.08, 0.0, 0.0]), width: 0.012 };
                    parts.push(Part::new("tension-rod", screw, add(at(0.02), [0.03, 0.0, 0.0]), steel).seen());
                }
                let bearing = Shape::Cylinder { radius: 0.042, length: 0.024 };
                parts.push(Part::new("bearing", bearing, at(0.012), dark).seen());
            }
        }
        let roller = |z: f64, x: f64, way: f64| {
            let shape = Shape::Cylinder { radius: ROLLER, length: w + 0.07 };
            Part::new("roller", shape, [x, 0.0, z], steel).turned(way * belt_at / ROLLER).seen()
        };
        let carrying = ((l / self.pitch) as usize).clamp(2, 60);
        for i in 1..carrying {
            parts.push(roller(-0.006 - ROLLER, tail + l * i as f64 / carrying as f64, -1.0));
        }
        let back = ((l / 1.5) as usize).clamp(2, 20);
        for i in 1..back {
            parts.push(roller(-2.0 * r - 0.003 - ROLLER, tail + l * i as f64 / back as f64, -1.0));
        }
        for z in [-0.003, -2.0 * r - 0.0] {
            parts.push(Part::new("belt", flat([l, w, 0.004]), [tail + 0.5 * l, 0.0, z], rubber));
        }
        for (x, way) in [(tail, -1.0), (head, 1.0)] {
            const PIECES: usize = 10;
            let round = |i: usize| {
                let (sin, cos) = (PI * i as f64 / PIECES as f64).sin_cos();
                [x + way * r * sin, 0.0, -r + r * cos - 0.002]
            };
            for i in 0..PIECES {
                let shape = Shape::Segment { to: round(i + 1), width: w };
                parts.push(Part::new("belt", shape, round(i), rubber));
            }
        }
        // The belt's joints, a metre apart: they show it running.
        let marks = l.floor() as usize;
        for i in 0..marks {
            let x = (belt_at + i as f64).rem_euclid(marks as f64);
            let mark = flat([0.02, w - 0.02, 0.002]);
            parts.push(Part::new("belt-mark", mark, [tail + x, 0.0, 0.0], [0.45, 0.47, 0.5]).seen());
        }
        self.goods(q, &mut parts);
        if self.held > 0.0 {
            // At the end of the belt, before the plate that holds them.
            let end = head - STOP;
            parts.push(Part::new("stop", flat([0.02, w, 0.18]), [end + 0.01, 0.0, 0.1], [0.8, 0.25, 0.15]));
            for i in 0..2 {
                let at = [end - 0.5 * HELD - HELD_STEP * i as f64, 0.0, 0.1015];
                parts.push(Part::new("held-goods", flat([HELD, 0.3, 0.2]), at, [0.75, 0.6, 0.35]));
            }
        }
        let geared = Some([0.05, 0.1]);
        let color = [0.9, 0.45, 0.1];
        let unit = Motor { size: [0.09, 0.16, 0.09], gearbox: geared, rotor: rotors[0], reversed: true, color };
        let at = [head, 0.5 * w + 0.065, -r - 0.003];
        draw::motor(&mut parts, unit, &draw::UPRIGHT, at);
        // Its cable goes back along the frame and down the last leg to the floor.
        let ([plug, out_of], leg, beside) = (unit.plug(&draw::UPRIGHT, at), legs[3], 0.5 * w + 0.085);
        let way = [
            plug,
            out_of,
            [leg + 0.02, beside + 0.03, -r - 0.09],
            [leg, beside, -r - 0.2],
            [leg, beside, floor + 0.1],
            [leg - 0.06, beside + 0.02, floor + 0.01],
            [leg - 0.2, beside + 0.04, floor + 0.01],
        ];
        draw::motor_cable(&mut parts, &way);
        self.tilt(parts, out);
        let tilt = draw::inclined(self.incline);
        out.tool = Some(draw::apply(&tilt, [self.goods_at(q), 0.0, 0.0]));
        out.labels.push(Label {
            pos: draw::apply(&tilt, [head, 0.5 * w + 0.2, 0.15]),
            owner_key: crate::MOTOR_KEYS[0],
            value: rotor_speeds[0] * 60.0 / TAU,
            unit_key: "unit-rpm",
            decimals: 0,
        });
        out.labels.push(Label {
            pos: draw::apply(&tilt, [self.goods_at(q), 0.0, 0.4]),
            owner_key: "axis-x",
            value: q[0],
            unit_key: "unit-m",
            decimals: 3,
        });
    }
    fn scene_point(&self, tool: &[f64]) -> Option<V3> {
        Some(draw::apply(&draw::inclined(self.incline), [tool[0], 0.0, 0.0]))
    }
}

/// From the head drum's axis back to the stop, the length of a held box and from one of the two to the next, m, as drawn.
const STOP: f64 = 0.15;
const HELD: f64 = 0.4;
const HELD_STEP: f64 = 0.41;
/// A roller's radius, as drawn.
const ROLLER: f64 = 0.03;

impl Conveyor {
    /// From the tail drum's axis to the goods' middle at the start of the run.
    fn before(&self) -> f64 {
        0.5 * self.load_length + 0.2
    }
    /// The length of the goods held at the belt's end (`HELD`), from the stop back.
    fn held_length(&self) -> f64 {
        if self.held > 0.0 { STOP + HELD_STEP + HELD } else { 0.0 }
    }
    /// Where the goods are drawn: on a clocked belt, which runs on, they leave at the last stroke's end that is clear of
    /// the held ones, and the next ones come.
    fn goods_at(&self, q: &[f64]) -> f64 {
        let [b, l] = self.slip(q);
        let x = q[0] + b + l;
        let Some((cam, ..)) = &self.cycle else { return x };
        let pitch = cam.at(1.0)[0];
        let room = (self.length - self.before() - self.held_length() - 0.5 * self.load_length).min(self.run);
        x.rem_euclid(pitch * (room / pitch).floor().max(1.0))
    }
    /// The goods as a row of boxes over their length.
    fn goods(&self, q: &[f64], parts: &mut Vec<Part>) {
        if self.load() > 0.0 {
            let (n, x) = ((self.load_length / 0.6).round().max(1.0), self.goods_at(q));
            let each = self.load_length / n;
            for i in 0..n as usize {
                let at = [x + each * (i as f64 + 0.5) - 0.5 * self.load_length, 0.0, 0.1415];
                let shape = Shape::Box { size: [0.75 * each, 0.7 * self.width, 0.28] };
                parts.push(Part::new("payload", shape, at, [0.2, 0.55, 0.75]));
            }
        }
    }
    fn tilt(&self, parts: Vec<Part>, out: &mut Scene) {
        let tilt = draw::inclined(self.incline);
        out.parts.extend(parts.into_iter().map(|p| p.carried(&tilt, [0.0; 3])));
    }
}
