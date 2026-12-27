//! The gripper of a pick-and-place cycle (effects.gripper_time, `[gripper]`): how long it takes to grip and to let go,
//! and for a vacuum gripper what it holds (the verdict "gripper-hold").
//!
//! - `kind = "mechanical"`: jaws that close in `close_s` and open in `open_s`.
//! - `kind = "vacuum"`: a cup of volume V evacuated by a generator of suction flow Q builds up its vacuum as a first-order
//!   lag towards the generator's `vacuum_pa`, dp(t) = p_v (1 - exp(-t Q / V)): the grip is made when the vacuum switch
//!   sees `holding_pressure_pa`, after t = V / Q ln(p_v / (p_v - p_hold)). Vented with the flow `vent_flow_m3_s`, the
//!   vacuum falls as p_v exp(-t Q_vent / V) and lets go at `release_pressure_pa`, after V / Q_vent ln(p_v / p_release).
//!   The cup of area A then holds A p_hold along its axis, the least the switch lets the move start with.
//!
//! The cup sits above the part, its axis vertical (z up). The part of mass m at the tool's acceleration a pulls off the
//! cup with m (a_z + g) and pushes sideways with m |a_xy|, which the cup holds by the friction coefficient mu on what the
//! pull leaves of its force: it slips when m |a_xy| > mu (A p_hold - m (a_z + g)), that is when the force the part asks,
//! m (a_z + g) + m |a_xy| / mu, exceeds A p_hold (`demand`). The verdict judges the most the part asked over the cycle
//! against A p_hold / `ratings.gripper_safety_factor`.
//!
//! `[payload.product]` says what the part is: its base b (by depth, or a round one's diameter), its centre of mass h above
//! the base, and whether it `stands` on the tool (a tray, a table, a mover) or hangs under a cup (`suction`). The part turns
//! with the tool (rx, ry, rz, or c), upright as it was gripped, and its centre of mass, h away from the tool's point, takes
//! the turn's own acceleration alpha x r + w x (w x r) with it. With F the force the part's mass asks for in its own frame:
//! - standing it tips over an edge when |F_x| h > F_z b_x / 2 (or with y; round: |F_xy| h > F_z d / 2), and it slips when
//!   |F_xy| > mu F_z. "product-tip" and "product-slip" judge the share of that limit used, times
//!   `ratings.product_safety_factor` (1 where left out).
//! - under a cup the moment |F_xy| h peels the cup's edge off at the lever r (`gripper.lever_m`, or the radius of a cup of the
//!   area): what the pull leaves of the hold has to carry the larger of |F_xy| / mu and |F_xy| h / r.
//!
//! The part is taken as a mass at its centre: its own moment of inertia is left out.
// shortcut: no moment of inertia of the part, add it when tall parts are turned fast.

use crate::rigid::{V3, cross, dot, exp, log, matmul, transpose};
use sim_core::{AxisInfo, Config, ConfigError};

/// Standard gravity, m/s^2.
const G: f64 = 9.80665;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gripper {
    /// Time to grip and to let go, s.
    pub close_s: f64,
    pub open_s: f64,
    /// A vacuum gripper's hold: (A p_hold in N, the cup's friction coefficient on the part). `None` for jaws.
    pub hold: Option<(f64, f64)>,
}

impl Gripper {
    /// With effects.gripper_time (off where the config has no switch), from `[gripper]`.
    pub fn from_config(cfg: &Config) -> Result<Option<Self>, ConfigError> {
        if !(cfg.get("effects.gripper_time").is_ok() && cfg.bool("effects.gripper_time")?) {
            return Ok(None);
        }
        let get = |leaf: &str| cfg.positive(&format!("gripper.{leaf}"));
        // effects.gripper_dynamics: the times are those of the gripper as it moves (`grasp`).
        if crate::grasp::on(cfg)? {
            let [close_s, open_s] = crate::grasp::times(cfg)?;
            let hold = vacuum(cfg)
                .then(|| Ok((get("cup_area_m2")? * get("holding_pressure_pa")?, get("friction_coefficient")?)));
            return Ok(Some(Self { close_s, open_s, hold: hold.transpose()? }));
        }
        match cfg.get("gripper.kind")?.as_str() {
            Some("mechanical") => Ok(Some(Self { close_s: get("close_s")?, open_s: get("open_s")?, hold: None })),
            Some("vacuum") => {
                let (volume, vacuum, hold) = (get("cup_volume_m3")?, get("vacuum_pa")?, get("holding_pressure_pa")?);
                let release = get("release_pressure_pa")?;
                if hold >= vacuum {
                    return Err(ConfigError::Invalid("gripper.holding_pressure_pa".into()));
                }
                if release >= vacuum {
                    return Err(ConfigError::Invalid("gripper.release_pressure_pa".into()));
                }
                Ok(Some(Self {
                    close_s: volume / get("generator_flow_m3_s")? * (vacuum / (vacuum - hold)).ln(),
                    open_s: volume / get("vent_flow_m3_s")? * (vacuum / release).ln(),
                    hold: Some((get("cup_area_m2")? * hold, get("friction_coefficient")?)),
                }))
            }
            _ => Err(ConfigError::Invalid("gripper.kind".into())),
        }
    }
}

/// The keys of a vacuum gripper's hold: the cup's area, the pressure it holds with, its friction coefficient on the part.
const HOLD: [&str; 3] = ["gripper.cup_area_m2", "gripper.holding_pressure_pa", "gripper.friction_coefficient"];

/// Whether the config has a vacuum gripper, its time simulated (effects.gripper_time) or not.
fn vacuum(cfg: &Config) -> bool {
    cfg.get("gripper.kind").is_ok_and(|kind| kind.as_str() == Some("vacuum"))
}

/// What the check "gripper-hold" lacks where the config asks for it, with a vacuum gripper or a product that hangs under a cup
/// (`payload.product.support = "suction"`): the keys that are not there. Empty where it lacks nothing or is not asked for.
pub fn hold_lacks(cfg: &Config) -> Result<Vec<&'static str>, ConfigError> {
    let product = Product::from_config(cfg)?;
    let hangs = product.is_some_and(|p| p.stands.is_none());
    if !hangs && (product.is_some() || !vacuum(cfg)) {
        return Ok(Vec::new());
    }
    let kind = (!vacuum(cfg)).then_some("gripper.kind = \"vacuum\"");
    let keys = HOLD.into_iter().chain(["ratings.gripper_safety_factor"]).filter(|key| cfg.get(key).is_err());
    Ok(kind.into_iter().chain(keys).collect())
}

/// The checks of the held part that `cfg` asks for, where its cycle or conveyor picks one: they are judged only in a run that
/// held it.
pub fn asked_of_the_held(cfg: &Config) -> Result<&'static [&'static str], ConfigError> {
    let takes = |s: &toml::Value| s.get("payload").and_then(toml::Value::as_bool) == Some(true);
    let picks = cfg.array("cycle.segment").is_ok_and(|all| all.iter().any(takes)) || cfg.get("conveyor").is_ok();
    let handling = Handling::from_config(cfg)?;
    let stands = handling.product.is_some_and(|p| p.stands.is_some());
    Ok(match () {
        () if !picks => &[],
        () if stands => &["product-tip", "product-slip"],
        () if handling.cup.is_some() && cfg.get("ratings.gripper_safety_factor").is_ok() => &["gripper-hold"],
        () => &[],
    })
}

/// Gravity for the hold: g with effects.gravity, else 0.
pub fn gravity(cfg: &Config) -> Result<f64, ConfigError> {
    Ok(if cfg.bool("effects.gravity")? { G } else { 0.0 })
}

/// The force a part of `mass` at the acceleration `acc` ([x, y, z], m/s^2) asks of a cup above it, N:
/// m (a_z + g) + m |a_xy| `per_side`, where `per_side` is 1 / mu, or h / r where the moment asks more (see the module).
pub fn demand(mass: f64, acc: [f64; 3], g: f64, per_side: f64) -> f64 {
    mass * (acc[2] + g) + mass * acc[0].hypot(acc[1]) * per_side
}

/// How the held part moves at one moment, in its own frame (x, y, z of the room as it was gripped).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Held {
    /// The tool point's acceleration, m/s^2, and which way is up.
    pub acc: V3,
    pub up: V3,
    /// The tool's angular speed (rad/s) and acceleration (rad/s^2).
    pub spin: V3,
    pub turn: V3,
}

/// Follows the tool while the gripper holds a part, from its speed and orientation at equal distances in time.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct HeldMotion {
    /// The tool axes x, y, z in m and rx, ry, rz (or c) in rad, by index.
    place: [Option<usize>; 3],
    turn: [Option<usize>; 3],
    /// The orientation the part was gripped in, and the speed, orientation and angular speed of the last sample.
    gripped: Option<[V3; 3]>,
    last: Option<(V3, [V3; 3], Option<V3>)>,
}

impl HeldMotion {
    /// A force (N) and a moment about the tool's point (N m) in the room as what they are on each of the tool's axes at `tool`: by
    /// the way and the turn a small step of the axis gives.
    pub fn on_axes(&self, tool: &[f64], force: V3, moment: V3) -> Vec<f64> {
        const STEP: f64 = 1e-6;
        let mut out = vec![0.0; tool.len()];
        self.place.iter().zip(force).filter_map(|(i, f)| Some(((*i)?, f))).for_each(|(i, f)| out[i] += f);
        let turns = self.turn.map(|i| i.map_or(0.0, |i| tool[i]));
        for (k, i) in self.turn.iter().enumerate().filter_map(|(k, i)| Some((k, (*i)?))) {
            let mut on = turns;
            on[k] += STEP;
            let turned = log(&matmul(&exp(on), &transpose(&exp(turns))));
            out[i] += dot(moment, turned) / STEP;
        }
        out
    }

    /// A vector in the held part's own frame, in the room.
    pub fn outward(&self, v: V3) -> V3 {
        let (Some((_, turned, _)), Some(gripped)) = (&self.last, &self.gripped) else { return v };
        matmul(turned, &transpose(gripped)).map(|row| dot(row, v))
    }

    pub fn new(axes: &[AxisInfo]) -> Self {
        let at = |id: &str, unit: &str| axes.iter().position(|a| a.id == id && a.unit == unit);
        Self {
            place: ["x", "y", "z"].map(|id| at(id, "m")),
            turn: [at("rx", "rad"), at("ry", "rad"), at("rz", "rad").or_else(|| at("c", "rad"))],
            ..Self::default()
        }
    }

    /// `new` for what is fixed to the tool from the start: its frame is the tool's, along the room's axes where no axis is turned.
    pub fn upright(axes: &[AxisInfo]) -> Self {
        Self { gripped: Some(exp([0.0; 3])), ..Self::new(axes) }
    }

    /// The part's motion now, `dt` after the last call. `None` where it is not `held`, right after the grip, and on a
    /// machine without tool axes x, y or z in m.
    pub fn sample(&mut self, tool: &[f64], rate: &[f64], held: bool, dt: f64) -> Option<Held> {
        if self.place.iter().all(Option::is_none) {
            return None;
        }
        let speed = self.place.map(|i| i.map_or(0.0, |i| rate[i]));
        let turned = exp(self.turn.map(|i| i.map_or(0.0, |i| tool[i])));
        let last = self.last.take();
        let step = |from: &[V3; 3]| log(&matmul(&turned, &transpose(from))).map(|v| v / dt);
        let spin = last.as_ref().map(|(_, from, _)| step(from));
        self.last = Some((speed, turned, spin));
        if !held {
            self.gripped = None;
            return None;
        }
        let gripped = *self.gripped.get_or_insert(turned);
        let (before, _, spun) = last?;
        // From the room into the part's frame, which was the room's when it was gripped.
        let own = matmul(&gripped, &transpose(&turned));
        let into = |v: V3| own.map(|row| dot(row, v));
        let spin = spin.unwrap_or_default();
        Some(Held {
            acc: into(std::array::from_fn(|k| (speed[k] - before[k]) / dt)),
            up: into([0.0, 0.0, 1.0]),
            spin: into(spin),
            turn: into(spun.map_or([0.0; 3], |s| std::array::from_fn(|k| (spin[k] - s[k]) / dt))),
        })
    }
}

/// A part's base.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Base {
    /// Its size along x and y, m.
    Box([f64; 2]),
    /// Its diameter, m.
    Round(f64),
}

/// `[payload.product]` (see the module).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Product {
    pub base: Base,
    /// The centre of mass over the base, or under the cup, m.
    pub height: f64,
    /// Standing: the friction coefficient on what it stands on.
    pub stands: Option<f64>,
}

impl Product {
    pub fn from_config(cfg: &Config) -> Result<Option<Self>, ConfigError> {
        if cfg.get("payload.product").is_err() {
            return Ok(None);
        }
        let base = match cfg.f64("payload.product.base_m") {
            Ok(_) => Base::Round(cfg.positive("payload.product.base_m")?),
            Err(_) => match cfg.f64s("payload.product.base_m")?.as_slice() {
                &[x, y] if x > 0.0 && y > 0.0 => Base::Box([x, y]),
                _ => return Err(ConfigError::Invalid("payload.product.base_m".into())),
            },
        };
        let stands = match cfg.get("payload.product.support")?.as_str() {
            Some("stands") => Some(cfg.positive("payload.product.friction_coefficient")?),
            Some("suction") => None,
            _ => return Err(ConfigError::Invalid("payload.product.support".into())),
        };
        Ok(Some(Self { base, height: cfg.positive("payload.product.centre_height_m")?, stands }))
    }
}

/// What the held part is judged by: its mass, gravity, the cup and the product.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Handling {
    pub mass: f64,
    pub g: f64,
    /// The cup's hold (N), its friction coefficient and its lever (m).
    pub cup: Option<(f64, f64, f64)>,
    pub product: Option<Product>,
}

/// What a sample asks: of the cup (N), of the base against tipping and of the friction against slipping (shares of their
/// limits); `None` where nothing is judged.
pub type Asked = [Option<f64>; 3];

/// The most a share of a standing part's limits says: a part whose support falls away from under it (no force left on the
/// base) counts as this, not as endless.
pub const LIFTED: f64 = 1000.0;

impl Handling {
    pub fn from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let product = Product::from_config(cfg)?;
        // A gripper whose time is simulated is read whole; the cup holds also where it is not (effects.gripper_time off).
        Gripper::from_config(cfg)?;
        let cup = match vacuum(cfg) && HOLD.iter().all(|key| cfg.get(key).is_ok()) {
            true => {
                let (hold, mu) = (cfg.positive(HOLD[0])? * cfg.positive(HOLD[1])?, cfg.positive(HOLD[2])?);
                let radius = (cfg.f64("gripper.cup_area_m2")? / std::f64::consts::PI).sqrt();
                let set = cfg.get("gripper.lever_m").is_ok();
                Some((hold, mu, if set { cfg.positive("gripper.lever_m")? } else { radius }))
            }
            false => None,
        };
        let mass = if cup.is_some() { payload_mass(cfg)? } else { 0.0 };
        let g = if cup.is_some() || product.is_some() { gravity(cfg)? } else { 0.0 };
        Ok(Self { mass, g, cup, product })
    }

    pub fn judges(&self) -> bool {
        self.cup.is_some() || self.product.is_some_and(|p| p.stands.is_some())
    }

    pub fn asks(&self, held: &Held) -> Asked {
        // The centre of mass from the tool's point, and what holds it there per kg.
        let r = self.product.map_or([0.0; 3], |p| [0.0, 0.0, if p.stands.is_some() { p.height } else { -p.height }]);
        let (euler, outward) = (cross(held.turn, r), cross(held.spin, cross(held.spin, r)));
        let f: V3 = std::array::from_fn(|k| held.acc[k] + euler[k] + outward[k] + self.g * held.up[k]);
        let side = f[0].hypot(f[1]);
        let hangs = self.product.filter(|p| p.stands.is_none());
        let of_cup = self.cup.filter(|_| self.product.is_none_or(|p| p.stands.is_none())).map(|(_, mu, lever)| {
            let per_side = hangs.map_or(1.0 / mu, |p| (1.0 / mu).max(p.height / lever));
            demand(self.mass, f, 0.0, per_side)
        });
        let Some((product, mu)) = self.product.and_then(|p| Some((p, p.stands?))) else { return [of_cup, None, None] };
        let share = |asked: f64, held: f64| if held > 0.0 { (asked / held).min(LIFTED) } else { LIFTED };
        let tip = match product.base {
            Base::Round(d) => share(side * product.height, f[2] * d / 2.0),
            Base::Box(b) => (0..2).map(|k| share(f[k].abs() * product.height, f[2] * b[k] / 2.0)).fold(0.0, f64::max),
        };
        [of_cup, Some(tip), Some(share(side, mu * f[2]))]
    }
}

/// The payload's mass, from the table the machine keeps it in (`mass`, `arm` or `platform`); 0 with effects.payload off.
pub fn payload_mass(cfg: &Config) -> Result<f64, ConfigError> {
    if !cfg.bool("effects.payload")? {
        return Ok(0.0);
    }
    ["mass", "arm", "platform"]
        .iter()
        .find_map(|table| cfg.f64(&format!("{table}.payload_kg")).ok())
        .ok_or_else(|| ConfigError::Missing("mass.payload_kg".into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(text: &str) -> Config {
        Config::parse(&format!("format_version = 1\n[effects]\ngripper_time = true\n[gripper]\n{text}")).unwrap()
    }

    /// Vacuum by hand: V = 20 cm^3, Q = 10 l/min = 1.6667e-4 m^3/s, tau = 0.12 s; to 60 of the generator's 80 kPa:
    /// 0.12 ln(80 / 20) = 0.166355 s. Vented at 40 l/min (tau 0.03 s) to 10 kPa: 0.03 ln 8 = 0.062383 s. A cup of
    /// 30 mm (7.0686e-4 m^2) at 60 kPa holds 42.4116 N. Jaws: as configured.
    #[test]
    fn the_vacuum_gripper_takes_the_hand_calculated_times_and_holds_area_times_pressure() {
        let v = Gripper::from_config(&cfg(
            "kind = \"vacuum\"\ncup_volume_m3 = 2.0e-5\ngenerator_flow_m3_s = 1.6666666666666666e-4\nvacuum_pa = 80000.0\n\
             holding_pressure_pa = 60000.0\nvent_flow_m3_s = 6.666666666666667e-4\nrelease_pressure_pa = 10000.0\n\
             cup_area_m2 = 7.0686e-4\nfriction_coefficient = 0.5\n",
        ))
        .unwrap()
        .unwrap();
        assert!((v.close_s - 0.12 * 4f64.ln()).abs() < 1e-12 && (v.open_s - 0.03 * 8f64.ln()).abs() < 1e-12);
        assert!((v.close_s - 0.166355).abs() < 1e-6 && (v.open_s - 0.062383).abs() < 1e-6);
        assert_eq!(v.hold, Some((7.0686e-4 * 60000.0, 0.5)));
        let jaws = Gripper::from_config(&cfg("kind = \"mechanical\"\nclose_s = 0.05\nopen_s = 0.04\n")).unwrap();
        assert_eq!(jaws, Some(Gripper { close_s: 0.05, open_s: 0.04, hold: None }));
        assert!(Gripper::from_config(&cfg("kind = \"magnetic\"\n")).is_err());
    }

    /// A 2 kg part under a cup holding 42.4116 N with mu 0.5, accelerated sideways: it slips beyond
    /// a = mu (A dp - m g) / m = 0.5 (42.4116 - 19.6133) / 2 = 5.69958 m/s^2, where it asks exactly A dp.
    #[test]
    fn the_part_asks_the_hold_exactly_at_the_hand_calculated_slip_acceleration() {
        let (hold, m, mu) = (7.0686e-4 * 60000.0, 2.0, 0.5);
        let slip = mu * (hold - m * G) / m;
        assert!((slip - 5.69958).abs() < 1e-5);
        assert!((demand(m, [slip, 0.0, 0.0], G, 1.0 / mu) - hold).abs() < 1e-9);
        assert!(demand(m, [0.0, slip * 0.999, 0.0], G, 1.0 / mu) < hold);
        assert!(demand(m, [slip * 1.001, 0.0, 0.0], G, 1.0 / mu) > hold);
    }

    const UPRIGHT: Held = Held { acc: [0.0; 3], up: [0.0, 0.0, 1.0], spin: [0.0; 3], turn: [0.0; 3] };

    fn standing(base: Base, height: f64) -> Handling {
        Handling { mass: 0.0, g: G, cup: None, product: Some(Product { base, height, stands: Some(0.3) }) }
    }

    /// A carton 60 mm deep, its centre of mass 150 mm up, on mu 0.3: tips from g 30 / 150 = 1.96133 m/s^2, slips from
    /// 0.3 g = 2.94200. Speeding up at 2 m/s^2 as well it takes (g + 2) / 5 = 2.36133. The other way, 400 mm deep, it
    /// stands. A round one of the same 60 mm tips the same any way.
    #[test]
    fn a_carton_tips_and_slips_at_the_hand_calculated_accelerations() {
        let carton = standing(Base::Box([0.06, 0.4]), 0.15);
        let at = |acc: V3| carton.asks(&Held { acc, ..UPRIGHT });
        let [cup, tip, slip] = at([1.96133, 0.0, 0.0]);
        assert!(cup.is_none() && (tip.unwrap() - 1.0).abs() < 1e-9 && (slip.unwrap() - 2.0 / 3.0).abs() < 1e-9);
        assert!((at([-2.941995, 0.0, 0.0])[2].unwrap() - 1.0).abs() < 1e-9);
        assert!((at([2.36133, 0.0, 2.0])[1].unwrap() - 1.0).abs() < 1e-9);
        assert!((at([0.0, 1.96133, 0.0])[1].unwrap() - 0.06 / 0.4).abs() < 1e-9);
        let round = standing(Base::Round(0.06), 0.15);
        let slant = 1.96133 / 2f64.sqrt();
        assert!((round.asks(&Held { acc: [slant, slant, 0.0], ..UPRIGHT })[1].unwrap() - 1.0).abs() < 1e-9);
        // The tray falling away under it.
        assert_eq!(at([0.0, 0.0, -10.0]), [None, Some(LIFTED), Some(LIFTED)]);
    }

    /// Tilted by the angle whose tangent is 30 / 150 the carton at rest is about to tip; turned about the upright axis its
    /// deep side takes the push.
    #[test]
    fn the_part_turns_with_the_tool() {
        let axis = |id: &'static str, unit: &'static str| AxisInfo {
            id,
            key: "",
            unit,
            min: -10.0,
            max: 10.0,
            max_vel: 1.0,
            max_acc: 1.0,
            max_jerk: 1.0,
        };
        let axes =
            [axis("x", "m"), axis("y", "m"), axis("z", "m"), axis("rx", "rad"), axis("ry", "rad"), axis("rz", "rad")];
        let carton = standing(Base::Box([0.06, 0.4]), 0.15);
        let dt = 1e-3;
        let seen = |turned: [f64; 3], speed: f64| {
            let mut motion = HeldMotion::new(&axes);
            let tool = |t: [f64; 3]| [0.0, 0.0, 0.0, t[0], t[1], t[2]];
            assert!(motion.sample(&tool([0.0; 3]), &[0.0; 6], true, dt).is_none());
            for _ in 0..3 {
                motion.sample(&tool(turned), &[0.0; 6], true, dt);
            }
            motion.sample(&tool(turned), &[speed, 0.0, 0.0, 0.0, 0.0, 0.0], true, dt).unwrap()
        };
        let tilted = carton.asks(&seen([0.0, 0.2f64.atan(), 0.0], 0.0));
        assert!((tilted[1].unwrap() - 1.0).abs() < 1e-9 && (tilted[2].unwrap() - 0.2 / 0.3).abs() < 1e-9, "{tilted:?}");
        let across = carton.asks(&seen([0.0, 0.0, std::f64::consts::FRAC_PI_2], 1.96133 * dt));
        assert!((across[1].unwrap() - 0.15).abs() < 1e-9, "{across:?}");
    }

    /// Turning about y at 2 rad/s and 10 rad/s^2 the centre of mass 150 mm up takes 1.5 m/s^2 sideways and 0.6 down:
    /// 1.5 x 0.15 against (g - 0.6) x 0.03.
    #[test]
    fn the_turns_own_acceleration_acts_on_the_centre_of_mass() {
        let held = Held { spin: [0.0, 2.0, 0.0], turn: [0.0, 10.0, 0.0], ..UPRIGHT };
        let tip = standing(Base::Round(0.06), 0.15).asks(&held)[1].unwrap();
        assert!((tip - 1.5 * 0.15 / ((G - 0.6) * 0.03)).abs() < 1e-9, "{tip}");
    }

    /// The cup of 15 mm radius with mu 0.5 under which a 2 kg part hangs 60 mm deep: the edge peels at h / r = 4 per N
    /// sideways, before it slips at 2. At 1 m/s^2 it asks 2 g + 2 x 4 = 27.6133 N.
    #[test]
    fn a_deep_part_peels_the_cup_before_it_slips() {
        let product = Product { base: Base::Round(0.1), height: 0.06, stands: None };
        let cup = Handling { mass: 2.0, g: G, cup: Some((42.0, 0.5, 0.015)), product: Some(product) };
        let asked = cup.asks(&Held { acc: [1.0, 0.0, 0.0], ..UPRIGHT });
        assert!((asked[0].unwrap() - 27.6133).abs() < 1e-9 && asked[1].is_none(), "{asked:?}");
    }

    /// A product under a cup is judged by the cup of `[gripper]` also where its time is not simulated: 1e-3 m^2 at 60 kPa hold
    /// 60 N. Without a vacuum gripper what is missing is said, and with jaws and a standing product nothing is asked.
    #[test]
    fn a_product_under_a_cup_is_judged_or_what_is_missing_is_said() {
        let read = |support: &str, rest: &str| {
            Config::parse(&format!(
                "format_version = 1\n[effects]\npayload = true\ngravity = true\ngripper_time = false\n[mass]\npayload_kg = 2.0\n\
                 [payload.product]\nbase_m = 0.1\ncentre_height_m = 0.06\nsupport = \"{support}\"\nfriction_coefficient = 0.3\n{rest}"
            ))
            .unwrap()
        };
        let cup = "[gripper]\nkind = \"vacuum\"\ncup_area_m2 = 1e-3\nholding_pressure_pa = 60000.0\nfriction_coefficient = 0.5\n";
        let judged = Handling::from_config(&read("suction", cup)).unwrap();
        let (hold, mu, lever) = judged.cup.unwrap();
        assert!((hold - 60.0).abs() < 1e-9 && mu == 0.5 && (lever - 0.017841).abs() < 1e-6 && judged.mass == 2.0);
        assert_eq!(hold_lacks(&read("suction", cup)).unwrap(), ["ratings.gripper_safety_factor"]);
        let factor = "[ratings]\ngripper_safety_factor = 2.0\n";
        assert!(hold_lacks(&read("suction", &format!("{cup}{factor}"))).unwrap().is_empty());
        let none = hold_lacks(&read("suction", factor)).unwrap();
        assert_eq!(none, ["gripper.kind = \"vacuum\"", HOLD[0], HOLD[1], HOLD[2]]);
        let jaws = "[gripper]\nkind = \"mechanical\"\nclose_s = 0.05\nopen_s = 0.05\n";
        assert!(hold_lacks(&read("stands", jaws)).unwrap().is_empty());
        assert!(Handling::from_config(&read("suction", jaws)).unwrap().cup.is_none());
    }

    #[test]
    fn the_product_is_read_and_a_wrong_one_refused() {
        let read = |text: &str| {
            Product::from_config(&Config::parse(&format!("format_version = 1\n[payload.product]\n{text}")).unwrap())
        };
        let stands = "centre_height_m = 0.15\nsupport = \"stands\"\nfriction_coefficient = 0.3\n";
        assert_eq!(
            read(&format!("base_m = [0.06, 0.4]\n{stands}")).unwrap(),
            Some(Product { base: Base::Box([0.06, 0.4]), height: 0.15, stands: Some(0.3) })
        );
        assert_eq!(read(&format!("base_m = 0.06\n{stands}")).unwrap().unwrap().base, Base::Round(0.06));
        assert!(read(&format!("base_m = [0.06]\n{stands}")).is_err());
        assert!(read("base_m = 0.06\ncentre_height_m = 0.1\nsupport = \"glued\"\n").is_err());
    }
}
