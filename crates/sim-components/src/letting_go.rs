//! What a gripper no longer holds, or no longer lets go of (faults of the parts `gripper` and `payload`):
//!
//! - `gripper/cup_leaks`: a torn lip or a rough part lets air in. The generator's flow falls in a straight line from Q to nothing at its
//!   end vacuum p_v, the leak grows with the vacuum to Q_l at p_v: V dp/dt = Q (p_v - p) / p_v - Q_l p / p_v, so the cup goes to
//!   p_v / (1 + Q_l / Q) with the time constant V p_v / (Q + Q_l) (V / Q in `[gripper]`'s units, `gripper`).
//! - `gripper/supply_low`: the generator's end vacuum p_v is lower.
//! - `gripper/jaws_worn` and `gripper/spring_weak`: jaws (`gripper.grip_force_n` N on each of two, `gripper.friction_coefficient` mu) hold
//!   2 mu N across the tool's x, along which they close, and N along it: less friction, less force.
//! - `payload/slips`: a part that stands on the tool (`payload.product`, or a wafer on its pads, `[wafer]`) has less friction under it.
//! - `payload/stuck`: what was gripped is not let go.
//!
//! With effects.gripper_dynamics the first four act in that model (`grasp::Grasp::weaken`), which says what slips and what is lost.
//!
//! A part that asks more than the cup or the jaws hold (`gripper::Handling`) is lost until the next grip. One that stands slides: it
//! follows the tool with the friction's acceleration a_f = mu (g + a_z + its vacuum's) at the most. While it slides the machine's own model
//! carries no part; the tool feels its weight and its friction, F = -m (a_f, g + a_z), instead. The work of F is the payload's row of the
//! budget, what the part has of energy where it starts and stops sliding the fault's. Beyond `part_lost_at_m` it is off the tool.

use crate::gripper::{Handling, HeldMotion, gravity, payload_mass};
use crate::inject::{Injection, law};
use crate::rigid::{V3, dot};
use sim_core::{Config, ConfigError, Machine};

pub const GRIPPER_KINDS: [(&str, Option<&str>); 4] = [
    ("cup_leaks", Some("cup_leak_at_full")),
    ("supply_low", Some("vacuum_left_at_full")),
    ("jaws_worn", Some("jaw_friction_left_at_full")),
    ("spring_weak", Some("gripper_force_left_at_full")),
];

/// What the config has no value of for a fault of `GRIPPER_KINDS`, or for `payload/slips`.
pub fn lacks(cfg: &Config, kind: &str) -> Option<String> {
    let text = |key: &str| cfg.get(key).ok().and_then(|v| v.as_str().map(str::to_owned));
    let missing = |keys: &[&str]| keys.iter().find(|key| cfg.positive(key).is_err()).map(|key| key.to_string());
    match kind {
        "cup_leaks" | "supply_low" if text("gripper.kind").as_deref() != Some("vacuum") => {
            Some("gripper.kind = \"vacuum\"".into())
        }
        "cup_leaks" | "supply_low" => missing(&CUP),
        "jaws_worn" | "spring_weak" if text("gripper.kind").as_deref() != Some("mechanical") => {
            Some("gripper.kind = \"mechanical\"".into())
        }
        "jaws_worn" | "spring_weak" => missing(&JAWS),
        // (A part in a gripper that is simulated hangs in its grip.)
        "slips" if crate::grasp::on(cfg).unwrap_or(false) => Some("effects.gripper_dynamics = false".into()),
        "slips" if Support::from_config(cfg).is_none() => {
            Some("payload.product.support = \"stands\", payload.product.friction_coefficient".into())
        }
        _ => None,
    }
}

const CUP: [&str; 6] = [
    "gripper.cup_area_m2",
    "gripper.holding_pressure_pa",
    "gripper.friction_coefficient",
    "gripper.vacuum_pa",
    "gripper.cup_volume_m3",
    "gripper.generator_flow_m3_s",
];
const JAWS: [&str; 2] = ["gripper.grip_force_n", "gripper.friction_coefficient"];

/// What a part stands on: the friction coefficient, and the force of its vacuum on it, N.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Support {
    mu: f64,
    drawn: f64,
}

impl Support {
    fn from_config(cfg: &Config) -> Option<Self> {
        let is = |key: &str, what: &str| cfg.get(key).is_ok_and(|v| v.as_str() == Some(what));
        if is("payload.product.support", "stands") {
            return Some(Self { mu: cfg.positive("payload.product.friction_coefficient").ok()?, drawn: 0.0 });
        }
        let drawn = match (is("wafer.hold", "pads"), is("wafer.hold", "vacuum")) {
            (true, _) => 0.0,
            (_, true) => cfg.positive("wafer.vacuum_area_m2").ok()? * cfg.positive("wafer.vacuum_pa").ok()?,
            _ => return None,
        };
        Some(Self { mu: cfg.positive("wafer.friction_coefficient").ok()?, drawn })
    }
}

/// Where the part is, kept by a snapshot.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct State {
    /// The vacuum in the cup, Pa.
    vacuum: f64,
    /// Gone, until the next grip.
    pub lost: bool,
    /// The share of a part that is not let go.
    pub stuck: f64,
    /// How far the part has slid on the tool, in the room, m, and how fast.
    slid: V3,
    speed: V3,
    /// The tool's speed after the last step.
    last: Option<V3>,
    /// The tool's acceleration upwards, over `RISE_S`.
    rise: f64,
    /// While the part slides, what the friction gives it, m/s^2.
    rubs: Option<V3>,
    motion: HeldMotion,
}

/// The time the tool's acceleration upwards is smoothed over, s: long over a step, so that the weight of a sliding part does not chase the
/// tool it presses on, short over a move.
const RISE_S: f64 = 2e-3;

#[derive(Debug, Clone)]
pub struct LettingGo {
    handling: Handling,
    /// End vacuum (Pa), time constant (s) and area (m^2) of a sound cup.
    cup: Option<[f64; 3]>,
    /// Force (N) and friction coefficient of sound jaws.
    jaws: Option<[f64; 2]>,
    support: Option<Support>,
    mass: f64,
    g: f64,
    lost_at: f64,
    pub now: State,
}

/// The tool's place in the room, m, where the machine knows it, else by its axes x, y and z.
fn place(machine: &dyn Machine, tool: &[f64]) -> V3 {
    let axis = |id: &str| machine.axes().iter().position(|a| a.id == id && a.unit == "m").map_or(0.0, |i| tool[i]);
    machine.scene_point(tool).unwrap_or_else(|| ["x", "y", "z"].map(axis))
}

/// How the tool's place goes with each of its axes, m per m or rad: a row per axis.
fn slopes(machine: &dyn Machine, tool: &[f64]) -> Vec<V3> {
    const STEP: f64 = 1e-6;
    let at = |i: usize, by: f64| {
        let mut moved = tool.to_vec();
        moved[i] += by;
        place(machine, &moved)
    };
    let along = |i: usize| {
        let (up, down) = (at(i, STEP), at(i, -STEP));
        std::array::from_fn(|k| (up[k] - down[k]) / (2.0 * STEP))
    };
    (0..tool.len()).map(along).collect()
}

/// The severity of a fault under way and its law's value.
fn at(faults: &Injection, part: &str, kind: &str) -> Option<(f64, f64)> {
    let of = |(f, s): (&crate::inject::Fault, &f64)| (f.part == part && f.kind == kind).then_some((*s, f.full));
    faults.faults.iter().zip(&faults.applied).filter_map(of).find(|(s, _)| *s > 0.0)
}

/// The share of a sound value left at a fault's severity, its law giving that at 1.
fn left(faults: &Injection, part: &str, kind: &str) -> f64 {
    at(faults, part, kind).map_or(1.0, |(s, full)| 1.0 + s * (full - 1.0))
}

/// The gripper's faults for `grasp::Grasp::weaken`.
pub fn weakened(faults: &Injection) -> [f64; 4] {
    let leak = at(faults, "gripper", "cup_leaks").map_or(0.0, |(s, full)| s * full);
    [
        leak,
        left(faults, "gripper", "supply_low"),
        left(faults, "gripper", "jaws_worn"),
        left(faults, "gripper", "spring_weak"),
    ]
}

fn length(v: V3) -> f64 {
    dot(v, v).sqrt()
}

impl LettingGo {
    /// Where the config has a fault of these kinds.
    pub fn from_config(cfg: &Config, machine: &dyn Machine, faults: &Injection) -> Result<Option<Self>, ConfigError> {
        let ours = |f: &crate::inject::Fault| {
            f.part == "gripper" || (f.part == "payload" && ["slips", "stuck"].contains(&f.kind.as_str()))
        };
        if !faults.faults.iter().any(ours) {
            return Ok(None);
        }
        let get = |key: &str| cfg.positive(key);
        let grasped = crate::grasp::on(cfg)?;
        let cup = match lacks(cfg, "cup_leaks") {
            None if !grasped => Some([
                get("gripper.vacuum_pa")?,
                get("gripper.cup_volume_m3")? / get("gripper.generator_flow_m3_s")?,
                get("gripper.cup_area_m2")?,
            ]),
            _ => None,
        };
        let jaws = match lacks(cfg, "jaws_worn") {
            None if !grasped => Some([get(JAWS[0])?, get(JAWS[1])?]),
            _ => None,
        };
        let state =
            State { vacuum: cup.map_or(0.0, |c| c[0]), motion: HeldMotion::new(machine.axes()), ..State::default() };
        let support = Support::from_config(cfg);
        // (A part that only sticks needs no mass here: a crane's load has its own key.)
        let mass = if jaws.is_some() || support.is_some() { payload_mass(cfg)? } else { 0.0 };
        Ok(Some(Self {
            handling: Handling::from_config(cfg)?,
            cup,
            jaws,
            support,
            mass,
            g: gravity(cfg)?,
            lost_at: law(cfg, "part_lost_at_m")?,
            now: state,
        }))
    }

    /// The part over the step that has just ended, `dt` long, the machine at `state`, the control holding the share `share` of it.
    pub fn step(&mut self, machine: &dyn Machine, state: &[f64], faults: &Injection, share: f64, dt: f64) {
        let (at, left) =
            (|part: &str, kind: &str| at(faults, part, kind), |part: &str, kind: &str| left(faults, part, kind));
        let n = machine.axes().len();
        let (mut tool, mut rate) = (vec![0.0; n], vec![0.0; n]);
        machine.tool_state(state, &mut tool, &mut rate);
        let speed: V3 = {
            let rows = slopes(machine, &tool);
            std::array::from_fn(|k| rows.iter().zip(&rate).map(|(row, v)| row[k] * v).sum())
        };
        let held = self.now.motion.sample(&tool, &rate, share > 0.0, dt);
        let acc: V3 = self.now.last.map_or([0.0; 3], |was| std::array::from_fn(|k| (speed[k] - was[k]) / dt));
        self.now.last = Some(speed);
        self.now.rise += (acc[2] - self.now.rise) * dt / RISE_S;
        self.now.stuck = match at("payload", "stuck") {
            Some((s, _)) if s >= 0.5 => self.now.stuck.max(share),
            _ => 0.0,
        };
        if share == 0.0 {
            (self.now.lost, self.now.vacuum, self.now.slid, self.now.speed) = (false, 0.0, [0.0; 3], [0.0; 3]);
            self.now.rubs = None;
            return;
        }
        if let Some([end, lag, area]) = self.cup {
            let leak = at("gripper", "cup_leaks").map_or(0.0, |(s, full)| s * full);
            let to = end * left("gripper", "supply_low") / (1.0 + leak);
            self.now.vacuum += (to - self.now.vacuum) * (1.0 - (-dt * (1.0 + leak) / lag).exp());
            let faulty = leak > 0.0 || at("gripper", "supply_low").is_some();
            let asked = held.as_ref().and_then(|h| self.handling.asks(h)[0]);
            // (While it is being gripped it still stands where it is taken from.)
            self.now.lost |= faulty && share >= 1.0 && asked.is_some_and(|f| f > area * self.now.vacuum);
        }
        if let (Some([force, mu]), Some(h)) = (self.jaws, &held) {
            let (force, mu) = (force * left("gripper", "spring_weak"), mu * left("gripper", "jaws_worn"));
            let faulty = at("gripper", "spring_weak").or(at("gripper", "jaws_worn")).is_some();
            let f: V3 = std::array::from_fn(|k| self.mass * (h.acc[k] + self.g * h.up[k]));
            self.now.lost |= faulty && share >= 1.0 && (f[1].hypot(f[2]) > 2.0 * mu * force || f[0].abs() > force);
        }
        if let (Some(support), Some(_), false) = (self.support, at("payload", "slips"), self.now.lost) {
            let pressed = self.g + self.now.rise + support.drawn / self.mass;
            self.slide([acc[0], acc[1], 0.0], support.mu * left("payload", "slips") * pressed.max(0.0), dt);
            self.now.lost |= length(self.now.slid) > self.lost_at;
        } else {
            (self.now.speed, self.now.rubs) = ([0.0; 3], None);
        }
    }

    /// What a part that slides on the tool puts on each of its axes over the coming step, `share` of it there.
    pub fn push(&self, machine: &dyn Machine, tool: &[f64], share: f64) -> Option<Vec<f64>> {
        let rubs = self.now.rubs.filter(|_| !self.now.lost)?;
        let on = [-rubs[0], -rubs[1], -(self.g + self.now.rise)].map(|a| share * self.mass * a);
        Some(slopes(machine, tool).into_iter().map(|row| dot(row, on)).collect())
    }
    /// How far the part has slid on the tool, m.
    pub fn slid(&self) -> f64 {
        length(self.now.slid)
    }
    /// Whether a part here can slide.
    pub fn slides(&self) -> bool {
        self.support.is_some()
    }

    /// The part as the tool has it (attached, share) where the control has `attached` and `share` of it.
    pub fn there(&self, attached: bool, share: f64) -> (bool, f64) {
        match (self.now.lost, self.now.stuck) {
            (true, _) => (false, 0.0),
            (_, stuck) if stuck > share => (true, stuck),
            _ => (attached, share),
        }
    }
    /// The same as the machine's own model carries it: not one that slides.
    pub fn carried(&self, attached: bool, share: f64) -> (bool, f64) {
        if self.now.rubs.is_some() { (false, 0.0) } else { self.there(attached, share) }
    }

    /// The part over `dt` seconds on a tool that goes with the acceleration `a`, under a friction that gives it `most` at the most.
    fn slide(&mut self, a: V3, most: f64, dt: f64) {
        let was = self.now.speed;
        let (sliding, wanted) = (length(was), length(a));
        // Against its sliding, or with the tool that starts to leave it.
        let own = match (sliding > 0.0, wanted > most) {
            (true, _) => was.map(|v| -most * v / sliding),
            (_, true) => a.map(|v| most * v / wanted),
            _ => a,
        };
        let to: V3 = std::array::from_fn(|k| was[k] + (own[k] - a[k]) * dt);
        // It comes to rest on the tool where the friction would turn it round.
        self.now.speed = if sliding > 0.0 && dot(was, to) <= 0.0 { [0.0; 3] } else { to };
        self.now.slid = std::array::from_fn(|k| self.now.slid[k] + 0.5 * (was[k] + self.now.speed[k]) * dt);
        self.now.rubs = (length(self.now.speed) > 0.0).then_some(own);
    }
}
