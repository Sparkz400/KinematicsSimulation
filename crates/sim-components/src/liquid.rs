//! An open vessel of liquid as the payload (`[payload.liquid]`): how high the liquid climbs at the rim while the tool
//! carries it (the check "liquid-spill"), and what it does to the machine (`Slosh`).
//!
//! The liquid is the usual equivalent of linear theory: a mass that moves with the vessel and, for each sideways mode in
//! each direction, a pendulum of the length l whose angle is the slope of that mode's wave. With g the gravity
//! the vessel feels along its own axis (its acceleration upwards included), h the fill and R or a the size, the nth mode is:
//! (F. T. Dodge, "The New 'Dynamic Behavior of Liquids in Moving Containers'", Southwest Research Institute 2000, the
//! revision of NASA SP-106, tables 3.1 and 3.2.)
//! - round, with xi the nth zero of J1' (1.8412, 5.3314, 8.5363, ...): l = R / (xi tanh(xi h / R)); the mode moves the share
//!   2 tanh(xi h / R) / ((xi h / R)(xi^2 - 1)) of the mass, and is the part 2 / (xi^2 - 1) of the slope a steady
//!   acceleration gives: 83.7 %, 7.3 %, 2.8 %, ...
//! - rectangular, for the side a, with k = (2n - 1) pi: l = a / (k tanh(k h / a)); share 8 tanh(k h / a) / (k^3 h / a); part
//!   8 / k^2: 81.1 %, 9.0 %, 3.2 %, ...
//!
//! Its angular frequency is sqrt(g / l). The wave at the wall is half the width times the sum of the modes' parts of their
//! pendulums' angles; a round vessel's two directions add as a vector, a rectangular one's in its corner. The first
//! `MODES` swing on their own, all with the damping given for the first. Those above are together the part 2 / (pi^2 MODES),
//! 0.5 %, of the slope; put on at once a slope swings a mode to at most twice its part, so they count as twice theirs of the
//! steepest slope so far: a steady wave is then 0.5 % too high, one from a hard step at most that.
//!
//! On the machine the vessel's payload is a mass that does not swing. What the swinging adds to that is per mode the share
//! m_n of the mass times f_z (theta_n - theta_rest), with f the force per kg in the vessel and theta_rest = -f_x / f_z the
//! slope at rest: the pendulum's pull less that of its mass held still. It acts at the pendulum's pivot, at the height
//! h + (2 - cosh k h) / (k sinh k h) over the vessel's bottom, k = xi / R or (2n - 1) pi / a (from the pressure on wall and
//! bottom, as in Dodge's tables), and tilts the tool where that turns. The bottom's middle is the tool's point.
//!
//! Linear theory holds for small waves. Beyond a tenth of the vessel's width the liquid splashes and starts to turn round
//! (Dodge, section 5.1), so no freeboard counts for more than that.

use crate::gripper::{Held, HeldMotion, LIFTED};
use crate::rigid::{V3, cross};
use sim_core::{AxisInfo, Config, ConfigError};

/// Standard gravity, m/s^2: the liquid needs it also where effects.gravity is off for the machine.
const G: f64 = 9.80665;
/// The first zero of J1'.
const XI: f64 = 1.841_183_781_340_66;
/// How many modes swing on their own in the wave, and how many of them push the machine: a mode's share of the mass falls with
/// its third power, those above the fifth are together below 0.2 % of the liquid.
const MODES: usize = 40;
const PUSHING: usize = 5;

/// The nth zero of J1', n from 1: beyond the first by McMahon's series (Abramowitz and Stegun, 9.5.13), good to 5e-5 at the
/// second and better above.
fn zero(n: usize) -> f64 {
    if n == 1 {
        return XI;
    }
    let b = (n as f64 - 0.25) * std::f64::consts::PI;
    let e = 1.0 / (8.0 * b);
    b - 7.0 * e - 4.0 * 431.0 / 3.0 * e.powi(3) - 32.0 * 29_893.0 / 15.0 * e.powi(5)
}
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

/// One of a direction's modes.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mode {
    /// The pendulum's length, m.
    pub length: f64,
    /// The share of the liquid's mass that moves with it.
    pub share: f64,
    /// Half the vessel's width, m, and the mode's part of a steady slope.
    half: f64,
    part: f64,
    /// How high over the vessel's bottom the pendulum hangs, m.
    pivot: f64,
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
        // The motors carry the payload's mass, which the liquid is part of: also a payload of 0 kg is one it does not fit
        // into. With effects.payload off nothing of it loads them, and the wave alone is judged.
        let payload = crate::gripper::payload_mass(cfg)?;
        if cfg.bool("effects.payload")? && liquid.mass() > payload * (1.0 + 1e-9) {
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
        self.nth(1)
    }

    /// The nth mode along x and along y, n from 1.
    pub fn nth(&self, n: usize) -> [Mode; 2] {
        // `k` its wave number, 1/m.
        let mode = |k: f64, part: f64, half: f64| {
            let depth = k * self.fill;
            // The hyperbolic functions of a deep vessel's high modes are beyond any number, their quotient is -1.
            let lift = if depth > 30.0 { -1.0 } else { (2.0 - depth.cosh()) / depth.sinh() };
            Mode {
                length: 1.0 / (k * depth.tanh()),
                share: part * depth.tanh() / depth,
                half,
                part,
                pivot: self.fill + lift / k,
            }
        };
        match self.vessel {
            Vessel::Round(r) => {
                let xi = zero(n);
                [mode(xi / r, 2.0 / (xi * xi - 1.0), r); 2]
            }
            Vessel::Box(sides) => sides.map(|a| {
                let k = (2 * n - 1) as f64 * std::f64::consts::PI;
                mode(k / a, 8.0 / (k * k), a / 2.0)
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

/// Per mode the pendulums' angles and angular speeds along x and y.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
struct Swing(Vec<[[f64; 2]; 2]>);

impl Swing {
    fn still(modes: usize) -> Self {
        Self(vec![[[0.0; 2]; 2]; modes])
    }

    /// On by `dt` with the force per kg `f` constant over it (f_z above 0): exactly, damped oscillators about their slope at rest.
    fn step(&mut self, damping: f64, modes: &[[Mode; 2]], f: V3, dt: f64) {
        for (at, mode) in self.0.iter_mut().zip(modes) {
            for k in 0..2 {
                let rest = -f[k] / f[2];
                let w = (f[2] / mode[k].length).sqrt();
                let (decay, damped) = (damping * w, w * (1.0 - damping * damping).sqrt());
                let [angle, speed] = at[k];
                let (from, (sin, cos), left) = (angle - rest, (damped * dt).sin_cos(), (-decay * dt).exp());
                let side = (speed + decay * from) / damped;
                at[k] = [
                    rest + left * (from * cos + side * sin),
                    left * (speed * cos - (decay * speed + w * w * from) / damped * sin),
                ];
            }
        }
    }
}

/// The wave at the rim: the modes that swing, the steepest slope at rest so far and the highest wave so far, m.
#[derive(Debug, Clone)]
struct Wave {
    modes: Vec<[Mode; 2]>,
    /// The part of the slope that is in the modes above.
    above: f64,
    swing: Swing,
    steepest: V3,
    highest: f64,
}

impl Wave {
    fn new(liquid: &Liquid) -> Self {
        let modes: Vec<[Mode; 2]> = (1..=MODES).map(|n| liquid.nth(n)).collect();
        let above = 1.0 - modes.iter().map(|m| m[0].part).sum::<f64>();
        Self { modes, above, swing: Swing::still(MODES), steepest: [0.0; 3], highest: 0.0 }
    }

    fn step(&mut self, liquid: &Liquid, f: V3, dt: f64) {
        if f[2] <= 0.0 {
            // Nothing holds it down in the vessel.
            self.highest = LIFTED;
            return;
        }
        self.swing.step(liquid.damping, &self.modes, f, dt);
        // Along x, along y, and the two together.
        let slope = [f[0].abs() / f[2], f[1].abs() / f[2], f[0].hypot(f[1]) / f[2]];
        self.steepest = std::array::from_fn(|k| self.steepest[k].max(slope[k]));
        let half = self.modes[0].map(|m| m.half);
        let height = |k: usize| {
            half[k] * self.swing.0.iter().zip(&self.modes).map(|(at, m)| m[k].part * at[k][0]).sum::<f64>().abs()
        };
        let (x, y, above) = (height(0), height(1), 2.0 * self.above);
        let wave = match liquid.vessel {
            Vessel::Round(r) => x.hypot(y) + above * r * self.steepest[2],
            Vessel::Box(_) => x + y + above * (half[0] * self.steepest[0] + half[1] * self.steepest[1]),
        };
        self.highest = self.highest.max(wave);
    }
}

/// The liquid in the simulated machine's hand: it swings along the tool's motion and pushes the machine by what that adds to
/// the payload's mass at rest in it (see the module).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Slosh {
    liquid: Liquid,
    modes: Vec<[Mode; 2]>,
    swing: Swing,
    motion: HeldMotion,
}

impl Slosh {
    pub fn new(liquid: Liquid, axes: &[AxisInfo]) -> Self {
        let modes = (1..=PUSHING).map(|n| liquid.nth(n)).collect();
        Self { liquid, modes, swing: Swing::still(PUSHING), motion: HeldMotion::new(axes) }
    }

    /// Goes on as `old` swung, where it is the same vessel.
    pub fn carry_on(&mut self, old: Self) {
        if self.liquid == old.liquid {
            *self = old;
        }
    }

    /// `dt` after the last call: what it adds to the payload's own force on each of the tool's axes, N or N m; `None` while
    /// the tool does not hold it.
    pub fn push(&mut self, tool: &[f64], rate: &[f64], held: bool, dt: f64) -> Option<Vec<f64>> {
        let [force, moment] = self.pull(tool, rate, held, dt)?;
        Some(self.motion.on_axes(tool, force, moment))
    }

    /// `push` as a force (N) and a moment about the tool's point (N m) along the room's x, y and z. A liquid that nothing
    /// holds down leaves its last swing as it is and pushes nothing.
    fn pull(&mut self, tool: &[f64], rate: &[f64], held: bool, dt: f64) -> Option<[V3; 2]> {
        let Some(vessel) = self.motion.sample(tool, rate, held, dt) else {
            if !held {
                self.swing = Swing::still(PUSHING);
            }
            return None;
        };
        let f = self.liquid.felt(&vessel);
        if f[2] <= 0.0 {
            return None;
        }
        self.swing.step(self.liquid.damping, &self.modes, f, dt);
        let (mut force, mut moment) = ([0.0; 3], [0.0; 3]);
        for (at, mode) in self.swing.0.iter().zip(&self.modes) {
            for k in 0..2 {
                let (pull, m) = (self.liquid.mass() * mode[k].share * f[2], &mode[k]);
                let (theta, rest) = (at[k][0], -f[k] / f[2]);
                force[k] += pull * (theta - rest);
                // The mass at rest sits the pendulum's length below its pivot.
                let turn = pull * (theta * m.pivot - rest * (m.pivot - m.length));
                // z x: a pull along x turns about +y, one along y about -x.
                moment[1 - k] += if k == 0 { turn } else { -turn };
            }
        }
        Some([self.motion.outward(force), self.motion.outward(moment)])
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
        let mut wave = Wave::new(&self.liquid);
        for _ in 0..2 {
            wave.highest = 0.0;
            for felt in &self.felt {
                match felt {
                    Some(f) => wave.step(&self.liquid, *f, dt),
                    None => wave.swing = Swing::still(MODES),
                }
            }
        }
        self.felt.iter().any(Option::is_some).then_some(wave.highest)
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

    /// The zeros of J1' as Abramowitz and Stegun have them (table 9.5), and the modes' parts sum up to the whole slope, less
    /// 2 / (pi^2 N) above the Nth: a steady wave is R a / g. The box's likewise.
    #[test]
    fn the_modes_are_the_whole_wave() {
        for (n, xi) in [1.84118, 5.33144, 8.53632, 11.70600, 14.86359].into_iter().enumerate() {
            assert!((zero(n + 1) / xi - 1.0).abs() < 6e-5, "{} against {xi}", zero(n + 1));
        }
        for liquid in [CUP, Liquid { vessel: Vessel::Box([0.1, 0.1]), ..CUP }] {
            let above = Wave::new(&liquid).above;
            assert!((above * std::f64::consts::PI.powi(2) * MODES as f64 / 2.0 - 1.0).abs() < 0.01, "{above}");
        }
        // By hand for the cup, k = xi / R = 36.82 1/m and k h = 3.6824: cosh 19.88, sinh 19.85, so the first pendulum hangs
        // 0.1 - 17.88 / (36.82 x 19.85) = 75.5 mm over the bottom.
        assert!((CUP.modes()[0].pivot - 0.0755).abs() < 5e-5, "{:?}", CUP.modes());
    }

    /// 2 m/s^2 for good tilts the water in the cup by R a / g = 10.2 mm. Put on at once, undamped, each mode swings as
    /// 1 - cos(w_n t), so the wave is the sum of their parts c_n (1 - cos(w_n t)): summed here over 2000 modes of a box,
    /// whose parts and frequencies are in closed form, w_n^2 = g k tanh(k h) with k = (2n - 1) pi / a, and for the cup, over
    /// the five zeros above, with twice the rest's part 1 - sum(c_n) = 3.5 % as its bound. The first mode alone, the
    /// others at once, gave 1.837 and 1.811. In a rectangular vessel the two directions meet in the corner. Falling with 1 g it leaves the cup.
    #[test]
    fn a_steady_acceleration_tilts_the_water_and_a_sudden_one_swings_it() {
        let run = |liquid: Liquid, f: V3, seconds: f64| {
            let mut wave = Wave::new(&liquid);
            for _ in 0..(seconds / 1e-3) as usize {
                wave.step(&liquid, f, 1e-3);
            }
            wave
        };
        let steady = 0.05 * 2.0 / G;
        assert!((steady - 0.0102).abs() < 5e-5);
        let still = run(Liquid { damping: 0.7, ..CUP }, [2.0, 0.0, G], 3.0);
        assert!((still.swing.0[0][0][0].abs() - 2.0 / G).abs() < 1e-9 && still.swing.0[0][1][0] == 0.0);
        // Over 2 s, most of the ways the modes can meet.
        let most = |modes: &[(f64, f64)]| {
            let at = |t: f64| modes.iter().map(|(part, w)| part * (1.0 - (w * t).cos())).sum::<f64>();
            (1..2000).map(|i| at(i as f64 * 1e-3)).fold(0.0, f64::max)
        };
        let side = |n: usize| (2 * n - 1) as f64 * std::f64::consts::PI;
        let boxed: Vec<(f64, f64)> =
            (1..=2000).map(|n| (8.0 / side(n).powi(2), (G * side(n) / 0.1 * side(n).tanh()).sqrt())).collect();
        let tray = Liquid { vessel: Vessel::Box([0.1, 0.1]), ..CUP };
        let (sudden, by_hand) = (run(tray, [2.0, 0.0, G], 2.0).highest / steady, most(&boxed));
        println!("box {sudden}, by hand {by_hand}");
        assert!(by_hand > 1.9 && (sudden / by_hand - 1.0).abs() < 0.01, "{sudden} against {by_hand}");
        let round: Vec<(f64, f64)> = [1.84118, 5.33144, 8.53632, 11.70600, 14.86359]
            .map(|xi: f64| (2.0 / (xi * xi - 1.0), (G * xi / 0.05 * (2.0 * xi).tanh()).sqrt()))
            .to_vec();
        let rest = 1.0 - round.iter().map(|m| m.0).sum::<f64>();
        let sudden = run(CUP, [2.0, 0.0, G], 2.0).highest / steady;
        println!("cup {sudden}, by hand {} to {}", most(&round), most(&round) + 2.0 * rest);
        assert!(sudden > most(&round) && sudden < (most(&round) + 2.0 * rest).min(2.0) + 1e-9 && sudden > 1.9);
        let sudden = run(CUP, [2.0, 0.0, G], 0.3).highest;
        assert!((run(CUP, [1.2, 1.6, G], 0.3).highest - sudden).abs() < 1e-12);
        let tray = Liquid { vessel: Vessel::Box([0.1, 0.1]), ..CUP };
        let one = run(tray, [2.0, 0.0, G], 0.3).highest;
        assert!((run(tray, [2.0, 2.0, G], 0.3).highest - 2.0 * one).abs() < 1e-12);
        assert_eq!(run(CUP, [0.0, 0.0, -0.1], 0.01).highest, LIFTED);
    }

    /// A cart of 2 kg without a drive or friction carries the cup, its water in the cart's mass. Let go with the first
    /// pendulum at 0.05 rad they swing against each other: with M the cart's mass without the share m1 = 0.227 x 0.785 =
    /// 0.178 kg, w^2 = g / l (1 + m1 / M), 3.02 Hz x sqrt(1 + 0.178 / 1.822) = 3.167 Hz; the centre of mass stays, so the cart moves by
    /// m1 l theta / (M + m1) = 0.12 mm either way. The moment about the bottom is the pull at the pivot's height.
    #[test]
    fn the_water_swings_against_the_cart_that_carries_it() {
        let axis =
            AxisInfo { id: "x", key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 1.0, max_acc: 1.0, max_jerk: 1.0 };
        let mut slosh = Slosh::new(CUP, &[axis]);
        let ([first, _], dt) = (CUP.modes(), 1e-4);
        let (mut x, mut v, mut least, mut most) = (0.0, 0.0, 0.0f64, 0.0f64);
        slosh.pull(&[x], &[v], true, dt);
        slosh.swing.0[0][0][0] = 0.05;
        let (m1, mut crossings, mut before) = (CUP.mass() * first.share, Vec::new(), 0.0);
        for i in 0..100_000 {
            let [force, moment] = slosh.pull(&[x], &[v], true, dt).unwrap();
            if i == 0 {
                assert!((force[0] - m1 * G * 0.05).abs() < 0.01 * force[0], "{force:?}");
                assert!((moment[1] / force[0] - first.pivot).abs() < 1e-3, "{moment:?}");
            }
            v += force[0] / 2.0 * dt;
            x += v * dt;
            // Over the first swing: the first push, held a whole step, leaves the cart half a step's speed to creep with
            // (0.044 m/s^2 x 0.05 ms, 0.02 mm in the 10 s).
            if i as f64 * dt < 0.4 {
                (least, most) = (least.min(x), most.max(x));
            }
            if before < 0.0 && v >= 0.0 {
                crossings.push(i as f64 * dt);
            }
            before = v;
        }
        let hz = (crossings.len() - 1) as f64 / (crossings[crossings.len() - 1] - crossings[0]);
        let by_hand = first.frequency_hz() * (1.0 + m1 / (2.0 - m1)).sqrt();
        println!("{hz} Hz, by hand {by_hand}; {} mm", 1e3 * (most - least));
        assert!((by_hand - 3.167).abs() < 2e-3 && (hz / by_hand - 1.0).abs() < 2e-3, "{hz} against {by_hand}");
        let way = 2.0 * m1 * first.length * 0.05 / 2.0;
        assert!(((most - least) / way - 1.0).abs() < 0.02, "{} against {way}", most - least);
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
        // A payload of 0 kg carries no water.
        assert!(read("shape = \"cylinder\"\nradius_m = 0.05", 0.0).is_err());
        assert!(read("shape = \"box\"\nsize_m = [0.1]", 9.0).is_err() && read("shape = \"jug\"", 9.0).is_err());
    }
}
