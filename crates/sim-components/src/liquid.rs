//! An open vessel of liquid as the payload (`[payload.liquid]`): how high the liquid climbs at the rim while the tool
//! carries it (the check "liquid-spill").
//!
//! The liquid is the usual equivalent of linear theory: a mass that moves with the vessel and, for the first sideways
//! mode in each direction, a pendulum of the length l whose angle is the slope of that mode's wave. With g the gravity
//! the vessel feels along its own axis (its acceleration upwards included), h the fill and R or a the size:
//! (F. T. Dodge, "The New 'Dynamic Behavior of Liquids in Moving Containers'", Southwest Research Institute 2000, the
//! revision of NASA SP-106, tables 3.1 and 3.2.)
//! - round: l = R / (xi tanh(xi h / R)), xi = 1.8412; the mode moves the share 2 tanh(xi h / R) / ((xi h / R)(xi^2 - 1)) of
//!   the mass, and is 2 / (xi^2 - 1) = 83.7 % of the slope a steady acceleration gives.
//! - rectangular, for the side a: l = a / (pi tanh(pi h / a)); share 8 tanh(pi h / a) / (pi^3 h / a); 8 / pi^2 = 81.1 %.
//!
//! Its angular frequency is sqrt(g / l). The modes above follow at once. The wave at the wall is then half the width times
//! (c theta + (1 - c) a / g), with theta the pendulum's angle, a the sideways acceleration and c the first mode's part; a
//! round vessel's two directions add as a vector, a rectangular one's in its corner. The pendulum runs along the
//! simulated motion of the tool and does not push back on it.
//!
//! Linear theory holds for small waves. Beyond a tenth of the vessel's width the liquid splashes and starts to turn round
//! (Dodge, section 5.1), so no freeboard counts for more than that.
// shortcut: no reaction on the machine, add it when the liquid is most of what an axis moves.

use crate::gripper::{Held, HeldMotion, LIFTED};
use crate::rigid::{V3, cross};
use sim_core::{AxisInfo, Config, ConfigError};

/// Standard gravity, m/s^2: the liquid needs it also where effects.gravity is off for the machine.
const G: f64 = 9.80665;
/// The first zero of J1'.
const XI: f64 = 1.841_183_781_340_66;
/// The wave to which linear theory is taken to hold, as a share of the vessel's width.
pub const THEORY: f64 = 0.1;

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Vessel {
    /// Its radius, m.
    Round(f64),
    /// Its sides along x and y, m.
    Box([f64; 2]),
}

/// `[payload.liquid]` (see the module).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Liquid {
    pub vessel: Vessel,
    /// How deep it is filled and how far the rim is above that, m.
    pub fill: f64,
    pub freeboard: f64,
    pub density: f64,
    /// The first mode's damping ratio.
    pub damping: f64,
    /// The input shaper takes the first mode's frequency too.
    pub shape_moves: bool,
}

/// One direction's first mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mode {
    /// The pendulum's length, m.
    pub length: f64,
    /// The share of the liquid's mass that moves with it.
    pub share: f64,
    /// Half the vessel's width, m, and the mode's part of a steady slope.
    half: f64,
    part: f64,
}

impl Mode {
    pub fn frequency_hz(&self) -> f64 {
        (G / self.length).sqrt() / std::f64::consts::TAU
    }
}

impl Liquid {
    pub fn from_config(cfg: &Config) -> Result<Option<Self>, ConfigError> {
        if cfg.get("payload.liquid").is_err() {
            return Ok(None);
        }
        let get = |key: &str| cfg.positive(&format!("payload.liquid.{key}"));
        let vessel = match cfg.get("payload.liquid.shape")?.as_str() {
            Some("cylinder") => Vessel::Round(get("radius_m")?),
            Some("box") => match cfg.f64s("payload.liquid.size_m")?.as_slice() {
                &[x, y] if x > 0.0 && y > 0.0 => Vessel::Box([x, y]),
                _ => return Err(ConfigError::Invalid("payload.liquid.size_m".into())),
            },
            _ => return Err(ConfigError::Invalid("payload.liquid.shape".into())),
        };
        let damping = cfg.non_negative("payload.liquid.damping")?;
        if damping >= 1.0 {
            return Err(ConfigError::Invalid("payload.liquid.damping".into()));
        }
        let shape_moves = cfg.get("payload.liquid.shape_moves").is_ok() && cfg.bool("payload.liquid.shape_moves")?;
        let liquid = Self {
            vessel,
            fill: get("fill_m")?,
            freeboard: get("freeboard_m")?,
            density: get("density_kg_m3")?,
            damping,
            shape_moves,
        };
        // The motors are judged with the payload's mass, which the liquid is part of.
        let payload = crate::gripper::payload_mass(cfg)?;
        if payload > 0.0 && liquid.mass() > payload * (1.0 + 1e-9) {
            let detail = format!("{:.3} kg > {payload:.3} kg", liquid.mass());
            return Err(ConfigError::Part("error-liquid-heavier", detail));
        }
        Ok(Some(liquid))
    }

    /// The liquid's mass, kg.
    pub fn mass(&self) -> f64 {
        let area = match self.vessel {
            Vessel::Round(r) => std::f64::consts::PI * r * r,
            Vessel::Box([x, y]) => x * y,
        };
        self.density * area * self.fill
    }

    /// The first mode along x and along y.
    pub fn modes(&self) -> [Mode; 2] {
        use std::f64::consts::PI;
        match self.vessel {
            Vessel::Round(r) => {
                let (depth, part) = (XI * self.fill / r, 2.0 / (XI * XI - 1.0));
                let length = r / (XI * depth.tanh());
                [Mode { length, share: part * depth.tanh() / depth, half: r, part }; 2]
            }
            Vessel::Box(sides) => sides.map(|a| {
                let (depth, part) = (PI * self.fill / a, 8.0 / (PI * PI));
                Mode { length: a / (PI * depth.tanh()), share: part * depth.tanh() / depth, half: a / 2.0, part }
            }),
        }
    }

    /// The highest wave that may be judged as staying in, m: the freeboard, and no more than linear theory holds for.
    pub fn limit(&self) -> f64 {
        self.freeboard.min(THEORY * self.width())
    }

    /// The vessel's width across its shorter side, m.
    pub fn width(&self) -> f64 {
        match self.vessel {
            Vessel::Round(r) => 2.0 * r,
            Vessel::Box([x, y]) => x.min(y),
        }
    }

    /// The force per kg the liquid's surface feels in the vessel's own frame, m/s^2.
    fn felt(&self, held: &Held) -> V3 {
        let r = [0.0, 0.0, self.fill];
        let (euler, outward) = (cross(held.turn, r), cross(held.spin, cross(held.spin, r)));
        std::array::from_fn(|k| held.acc[k] + euler[k] + outward[k] + G * held.up[k])
    }
}

/// The pendulums' angles and angular speeds, and the highest wave so far (m).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Swing {
    at: [[f64; 2]; 2],
    highest: f64,
}

impl Swing {
    /// On by `dt` with the force per kg `f` constant over it: exactly, a damped oscillator about its slope at rest.
    fn step(&mut self, liquid: &Liquid, modes: &[Mode; 2], f: V3, dt: f64) {
        if f[2] <= 0.0 {
            // Nothing holds it down in the vessel.
            self.highest = LIFTED;
            return;
        }
        let mut wave = [0.0; 2];
        for (k, mode) in modes.iter().enumerate() {
            let rest = -f[k] / f[2];
            let w = (f[2] / mode.length).sqrt();
            let (decay, damped) = (liquid.damping * w, w * (1.0 - liquid.damping * liquid.damping).sqrt());
            let [angle, speed] = self.at[k];
            let (from, (sin, cos), left) = (angle - rest, (damped * dt).sin_cos(), (-decay * dt).exp());
            let side = (speed + decay * from) / damped;
            self.at[k] = [
                rest + left * (from * cos + side * sin),
                left * (speed * cos - (decay * speed + w * w * from) / damped * sin),
            ];
            wave[k] = mode.half * (mode.part * self.at[k][0] + (1.0 - mode.part) * rest).abs();
        }
        let wave = match liquid.vessel {
            Vessel::Round(_) => wave[0].hypot(wave[1]),
            Vessel::Box(_) => wave[0] + wave[1],
        };
        self.highest = self.highest.max(wave);
    }
}

/// Follows the vessel over a run: what its liquid felt, once per sample, `None` while the tool does not hold it.
#[derive(Debug, Clone)]
pub struct Watch {
    liquid: Liquid,
    motion: HeldMotion,
    // shortcut: 32 bytes a millisecond, thin them when paths of hours carry liquid.
    felt: Vec<Option<V3>>,
}

impl Watch {
    /// `None` on a machine without tool axes in m.
    pub fn new(liquid: Liquid, axes: &[AxisInfo]) -> Self {
        Self { liquid, motion: HeldMotion::new(axes), felt: Vec::new() }
    }

    pub fn sample(&mut self, tool: &[f64], rate: &[f64], held: bool, dt: f64) {
        self.felt.push(self.motion.sample(tool, rate, held, dt).map(|h| self.liquid.felt(&h)));
    }

    /// The highest wave at the rim over the pass, m, from samples `dt` apart; `None` where it never held the vessel. The
    /// pass is run through twice, the second time judged: a vessel that is held on from pass to pass still swings.
    pub fn highest(&self, dt: f64) -> Option<f64> {
        let modes = self.liquid.modes();
        let mut swing = Swing::default();
        for _ in 0..2 {
            swing.highest = 0.0;
            for felt in &self.felt {
                match felt {
                    Some(f) => swing.step(&self.liquid, &modes, *f, dt),
                    None => swing.at = [[0.0; 2]; 2],
                }
            }
        }
        self.felt.iter().any(Option::is_some).then_some(swing.highest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CUP: Liquid = Liquid {
        vessel: Vessel::Round(0.05),
        fill: 0.1,
        freeboard: 0.015,
        density: 1000.0,
        damping: 0.0,
        shape_moves: false,
    };

    /// A cup of 100 mm, 100 mm deep in water: 0.785 kg, 3.02 Hz, 22.7 % of it on a pendulum of 27.2 mm. A tray 200 mm long
    /// and 100 mm deep: 1.89 Hz, 47.3 %.
    #[test]
    fn the_first_modes_are_the_hand_calculated_ones() {
        let [cup, _] = CUP.modes();
        assert!((CUP.mass() - 0.785).abs() < 5e-4 && (cup.frequency_hz() - 3.02).abs() < 5e-3, "{cup:?}");
        assert!((cup.share - 0.227).abs() < 5e-4 && (cup.length - 0.0272).abs() < 5e-5, "{cup:?}");
        let tray = Liquid { vessel: Vessel::Box([0.2, 0.3]), ..CUP };
        let [long, _] = tray.modes();
        assert!((long.frequency_hz() - 1.89).abs() < 5e-3 && (long.share - 0.473).abs() < 5e-4, "{long:?}");
        // A freeboard beyond a tenth of the width counts for no more than that.
        assert!((CUP.limit() - 0.01).abs() < 1e-12 && tray.limit() == 0.015);
    }

    /// 2 m/s^2 for good tilts the water in the cup by R a / g = 10.2 mm; put on at once, its first mode (83.7 %) swings to
    /// twice its part: 10.2 (1 + 0.837) = 18.7 mm after half a period of 0.1655 s, undamped. In a rectangular vessel the
    /// two directions meet in the corner. Falling with 1 g it leaves the cup.
    #[test]
    fn a_steady_acceleration_tilts_the_water_and_a_sudden_one_swings_it() {
        let run = |liquid: Liquid, f: V3, seconds: f64| {
            let mut swing = Swing::default();
            for _ in 0..(seconds / 1e-3) as usize {
                swing.step(&liquid, &liquid.modes(), f, 1e-3);
            }
            swing
        };
        let steady = 0.05 * 2.0 / G;
        assert!((steady - 0.0102).abs() < 5e-5);
        let still = run(Liquid { damping: 0.7, ..CUP }, [2.0, 0.0, G], 3.0);
        assert!((still.at[0][0].abs() - 2.0 / G).abs() < 1e-9 && still.at[1][0] == 0.0, "{still:?}");
        let sudden = run(CUP, [2.0, 0.0, G], 0.3).highest;
        assert!((sudden / steady - 1.8367).abs() < 1e-3, "{sudden}");
        assert!((run(CUP, [1.2, 1.6, G], 0.3).highest - sudden).abs() < 1e-12);
        let tray = Liquid { vessel: Vessel::Box([0.1, 0.1]), ..CUP };
        let one = run(tray, [2.0, 0.0, G], 0.3).highest;
        assert!((run(tray, [2.0, 2.0, G], 0.3).highest - 2.0 * one).abs() < 1e-12);
        assert_eq!(run(CUP, [0.0, 0.0, -0.1], 0.01).highest, LIFTED);
    }

    #[test]
    fn a_vessel_is_read_and_one_heavier_than_the_payload_refused() {
        let read = |text: &str, payload: f64| {
            Liquid::from_config(
                &Config::parse(&format!(
                    "format_version = 1\n[effects]\npayload = true\n[mass]\npayload_kg = {payload:?}\n[payload.liquid]\n{text}\n\
                     fill_m = 0.1\nfreeboard_m = 0.015\ndensity_kg_m3 = 1000.0\ndamping = 0.0\n"
                ))
                .unwrap(),
            )
        };
        assert_eq!(read("shape = \"cylinder\"\nradius_m = 0.05", 1.0).unwrap(), Some(CUP));
        assert!(matches!(
            read("shape = \"cylinder\"\nradius_m = 0.05", 0.5),
            Err(ConfigError::Part("error-liquid-heavier", _))
        ));
        assert!(read("shape = \"box\"\nsize_m = [0.1]", 9.0).is_err() && read("shape = \"jug\"", 9.0).is_err());
    }
}
