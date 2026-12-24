//! Strength of the parts that carry the machine's forces (`[strength]`): buckling of struts, fatigue of welded and other
//! details, bolted joints, and the stand's members, judged on the forces of the simulated cycle.
//!
//! Every part names the signals that load it, so any force a machine reports can be put on any part. The signals are read
//! once a millisecond, as every rating check is: a swing far faster than that is not in the spectrum.
//!
//! - **Struts** (rods, posts, cylinder rods, screws): the buckling resistance of a bar that is not quite straight, chi A Re
//!   with chi = 1 / (phi + sqrt(phi^2 - l^2)) <= 1, phi = (1 + alpha (l - l0) + l^2) / 2 over the relative slenderness l =
//!   sqrt(A Re / Ncr), Ncr = pi^2 E I / (K L)^2: steel by EN 1993-1-1:2005, 6.3.1.2, aluminium by EN 1999-1-1:2007, 6.3.1.2.
//! - **Fatigue** by nominal stresses: the stress over the cycle is cut into closed ranges (rainflow for a repeating
//!   history, ASTM E1049-85, 5.4.5), each used up by the design line of its detail category (the range endured 2 million
//!   times): EN 1993-1-9:2005, 7.1, m = 3 to 5 million cycles, 5 to 100 million, none beyond, for shear m = 5 to 100
//!   million. Aluminium by EN 1999-1-3:2007, 6.2: a category comes with its own slopes, m1 to 5 million cycles, m2 to 100
//!   million, none beyond. The shares add up (Palmgren and Miner), those of normal and shear stress together (8(3)). An IIW FAT class is
//!   the same figure; `curve = "iiw"` goes on with the first slope without a knee, which is on the safe side of the IIW
//!   recommendations' own line beyond theirs (10 million cycles for normal, 100 million for shear stress).
//! - **Bolts** in the manner of VDI 2230 part 1: assembly preload for 90 % of the proof stress with the thread's torsion,
//!   its scatter by the tightening factor, the load factor's share of the working load in the bolt, the clamp force left,
//!   slipping, and the alternating stress against 0.85 (150 / d + 45) N/mm2 (rolled before heat treatment). The load factor
//!   is given, not worked out; bending of the bolt, the head's bearing pressure and the thread's engagement are not judged.
//! - **The stand** (`stand`): the least factor on its members' highest compressions at which the frame buckles as a whole,
//!   swaying or not, lateral buckling of each member (Mcr = pi / L sqrt(E I_side G I_t), ends held from twisting), and
//!   fatigue of its members' corners.

use crate::explain::{Formula, From, Term};
use crate::finding::{Finding, Findings};
use crate::stand::{Section, Stand};
use serde::Deserialize;
use sim_core::{Config, ConfigError, MachineEntry, SignalInfo};
use std::f64::consts::PI;

/// The checks this module judges, each a share of what the part bears: at most 1.
pub const CHECKS: [&str; 11] = [
    "strut-buckling",
    "strut-tension",
    "weld-static",
    "weld-fatigue",
    "bolt-stress",
    "bolt-opening",
    "bolt-slip",
    "bolt-fatigue",
    "stand-buckling",
    "stand-lateral-buckling",
    "stand-fatigue",
];

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Sign {
    Positive,
    Negative,
    /// Either sign may be the bad one: both are judged as if it were.
    Either,
}

impl Sign {
    /// The part of `x` in this direction, as a size.
    fn part(self, x: f64) -> f64 {
        match self {
            Self::Positive => worse(x, 0.0),
            Self::Negative => worse(-x, 0.0),
            Self::Either => x.abs(),
        }
    }
}

fn either() -> Sign {
    Sign::Either
}

fn one() -> f64 {
    1.0
}

/// A bar under a force along it.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Strut {
    id: String,
    force: String,
    /// The force's sign that presses the bar.
    #[serde(default = "either")]
    compression: Sign,
    length_m: f64,
    /// 1: hinged at both ends; 0.5 clamped at both, 0.7 at one, 2 one end free.
    #[serde(default = "one")]
    effective_length_factor: f64,
    /// Outer and inner diameter, or a rectangular tube, or a catalogue profile (as `[[stand.member]]`).
    round_mm: Option<[f64; 2]>,
    tube_mm: Option<[f64; 3]>,
    material: Option<String>,
    profile: Option<String>,
    /// In place of the material's.
    young_modulus_pa: Option<f64>,
    yield_strength_pa: f64,
    safety_factor: f64,
    /// One of `CURVES`; left out: "c" for steel, "class-a" for a catalogue profile, "class-b" for other aluminium.
    buckling_curve: Option<String>,
}

/// Buckling curves: alpha and the end of the plateau l0. EN 1993-1-1:2005, table 6.1 ("a" for hollow sections finished hot, "c"
/// for those formed cold and for solid ones, table 6.2); EN 1999-1-1:2007, table 6.6 ("class-b": 6000 alloys in temper T4 and
/// 5000 alloys, "class-a": 6000 alloys aged artificially).
const CURVES: [(&str, f64, f64); 7] = [
    ("a0", 0.13, 0.2),
    ("a", 0.21, 0.2),
    ("b", 0.34, 0.2),
    ("c", 0.49, 0.2),
    ("d", 0.76, 0.2),
    ("class-a", 0.20, 0.1),
    ("class-b", 0.32, 0.0),
];

impl Strut {
    /// alpha and l0 of its curve; `None` for a name that is none, or one of the other material.
    fn curve(&self, steel: bool) -> Option<(f64, f64)> {
        let left_out = if steel {
            "c"
        } else if self.profile.is_some() {
            "class-a"
        } else {
            "class-b"
        };
        let name = self.buckling_curve.as_deref().unwrap_or(left_out);
        let (name, alpha, plateau) = *CURVES.iter().find(|(n, ..)| *n == name)?;
        (name.starts_with("class") != steel).then_some((alpha, plateau))
    }
}

/// A detail that is judged for fatigue by its nominal stress: a weld, a hole, a notch.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Weld {
    id: String,
    /// Stress = force / area + moment / modulus + a signal that is a stress itself; and the same less moment / modulus on
    /// the bent section's other side. The worse one is judged.
    force: Option<String>,
    area_m2: Option<f64>,
    moment: Option<String>,
    modulus_m3: Option<f64>,
    stress: Option<String>,
    shear: Option<String>,
    shear_area_m2: Option<f64>,
    /// The stress range endured 2 million times (EN 1993-1-9, tables 8.1 to 8.10; IIW: FAT).
    detail_category_pa: Option<f64>,
    shear_category_pa: Option<f64>,
    #[serde(default)]
    curve: Curve,
    /// The signals are sizes whose direction may turn round: every range counts to the other side as well.
    #[serde(default)]
    reversing: bool,
    /// Allowed sqrt(stress^2 + 3 shear^2).
    max_stress_pa: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Curve {
    #[default]
    En,
    Iiw,
    /// EN 1999-1-3: the slopes [m1, m2] that stand with the detail category (63-4,3: m1 = 4.3).
    Aluminium([f64; 2]),
}

/// The bolts of a joint, all alike; the highest loaded one is judged.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Bolt {
    id: String,
    /// "M8": coarse thread.
    size: String,
    /// "8.8", "10.9" or "12.9".
    grade: String,
    count: f64,
    /// The joint's force that pulls it apart, shared alike, and
    axial: Option<String>,
    #[serde(default = "either")]
    tension: Sign,
    /// a moment that tilts it, over the arm that gives the outermost bolt's force: moment / arm.
    moment: Option<String>,
    moment_arm_m: Option<f64>,
    /// The joint's force across the bolts, carried by friction.
    transverse: Option<String>,
    joint_friction: Option<f64>,
    #[serde(default = "one")]
    friction_faces: f64,
    slip_safety_factor: Option<f64>,
    thread_friction: f64,
    /// Highest over lowest preload of the tightening method.
    tightening_factor: f64,
    /// The share of the working load the bolt takes.
    load_factor: f64,
    /// Preload lost as the faces bed in.
    settling_loss_n: f64,
    /// The highest preload it is tightened to, where that is below 90 % of the proof stress.
    max_preload_n: Option<f64>,
}

/// Coarse pitch over nominal diameter, mm (ISO 261).
const PITCHES: [(f64, f64); 14] = [
    (3.0, 0.5),
    (4.0, 0.7),
    (5.0, 0.8),
    (6.0, 1.0),
    (8.0, 1.25),
    (10.0, 1.5),
    (12.0, 1.75),
    (14.0, 2.0),
    (16.0, 2.0),
    (18.0, 2.5),
    (20.0, 2.5),
    (22.0, 2.5),
    (24.0, 3.0),
    (30.0, 3.5),
];

/// A coarse thread of a strength class.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thread {
    /// Nominal, flank and stress diameter, pitch, m.
    d: f64,
    d2: f64,
    ds: f64,
    pitch: f64,
    /// The least 0.2 % proof stress (ISO 898-1), Pa.
    pub proof: f64,
}

impl Thread {
    pub fn of(size: &str, grade: &str) -> Option<Self> {
        let nominal: f64 = size.strip_prefix('M')?.parse().ok()?;
        let pitch = PITCHES.iter().find(|(d, _)| *d == nominal)?.1;
        let proof = match grade {
            "8.8" if nominal <= 16.0 => 640e6,
            "8.8" => 660e6,
            "10.9" => 940e6,
            "12.9" => 1100e6,
            _ => return None,
        };
        // ISO 724: d2 = d - 0.64952 P, d3 = d - 1.22687 P; the stress area is taken at their mean.
        let (d, pitch) = (nominal * 1e-3, pitch * 1e-3);
        let (d2, d3) = (d - 0.64952 * pitch, d - 1.22687 * pitch);
        Some(Self { d, d2, ds: (d2 + d3) / 2.0, pitch, proof })
    }

    pub fn area(&self) -> f64 {
        PI / 4.0 * self.ds * self.ds
    }

    /// Torsion over tension while it is tightened: tau / sigma = 3/2 d2 / dS (P / (pi d2) + 1.155 mu).
    fn torsion(&self, friction: f64) -> f64 {
        1.5 * self.d2 / self.ds * (self.pitch / (PI * self.d2) + 1.155 * friction)
    }

    /// The preload at which tension and torsion together reach 90 % of the proof stress.
    pub fn preload(&self, friction: f64) -> f64 {
        0.9 * self.proof * self.area() / (1.0 + 3.0 * self.torsion(friction).powi(2)).sqrt()
    }

    /// The amplitude it endures for good, Pa.
    pub fn endurance(&self) -> f64 {
        0.85 * (150.0 / (self.d * 1e3) + 45.0) * 1e6
    }
}

/// The share chi of its yield load a bar of relative slenderness `l` bears without buckling (see the module).
pub fn buckling_reduction(l: f64, (alpha, plateau): (f64, f64)) -> f64 {
    let phi = 0.5 * (1.0 + alpha * (l - plateau) + l * l);
    if l <= plateau { 1.0 } else { 1.0 / (phi + (phi * phi - l * l).sqrt()) }
}

/// The turning points of a history, kept as it comes.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Turns(Vec<f64>);

impl Turns {
    pub fn push(&mut self, x: f64) {
        match self.0[..] {
            [.., a, b] if (b - a) * (x - b) >= 0.0 => *self.0.last_mut().expect("two at least") = x,
            [.., b] if b == x => {}
            _ => self.0.push(x),
        }
    }

    /// The closed ranges of the history repeated for ever: turned to begin at its highest point, every range that lies
    /// within the one before it closes (ASTM E1049-85, 5.4.5).
    pub fn ranges(&self) -> Vec<f64> {
        let Some(top) = (0..self.0.len()).max_by(|&a, &b| self.0[a].total_cmp(&self.0[b])) else { return Vec::new() };
        let mut round = Turns::default();
        self.0[top..].iter().chain(&self.0[..=top]).for_each(|x| round.push(*x));
        let (mut open, mut out): (Vec<f64>, Vec<f64>) = (Vec::new(), Vec::new());
        for x in round.0 {
            open.push(x);
            while let [.., a, b, c] = open[..] {
                if (c - b).abs() < (b - a).abs() {
                    break;
                }
                out.push((b - a).abs());
                open.truncate(open.len() - 3);
                open.push(c);
            }
        }
        out
    }

    /// Of a size whose direction may turn round between two peaks: every peak p swings from p to -p.
    fn swings(&self) -> Vec<f64> {
        let at = |i: usize| self.0.get(i).copied().unwrap_or(f64::NEG_INFINITY);
        let peaks = (0..self.0.len()).filter(|&i| at(i) >= at(i.wrapping_sub(1)) && at(i) >= at(i + 1));
        let broken = self.0.iter().copied().filter(|x| x.is_nan());
        peaks.map(|i| 2.0 * at(i).abs()).chain(broken).collect()
    }

    fn span(&self) -> (f64, f64) {
        self.0.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), x| (-worse(-low, -x), worse(high, *x)))
    }
}

/// How often a stress range is endured: `category` the range endured 2 million times, already over the partial factor.
pub fn endured(range: f64, category: f64, shear: bool, curve: Curve) -> f64 {
    let line = |at: f64, cycles: f64, m: f64| cycles * (at / range).powf(m);
    let (first, second) = if let Curve::Aluminium([first, second]) = curve { (first, second) } else { (3.0, 5.0) };
    let knee = category * (2.0_f64 / 5.0).powf(1.0 / first);
    match (curve, shear) {
        // Of a run gone unstable: no life to pass with.
        _ if range.is_nan() => f64::NAN,
        (Curve::Iiw, _) => line(category, 2e6, if shear { 5.0 } else { 3.0 }),
        (Curve::En, true) if range >= category * (2.0_f64 / 100.0).powf(0.2) => line(category, 2e6, 5.0),
        (Curve::En, true) => f64::INFINITY,
        _ if range >= knee => line(category, 2e6, first),
        _ if range >= knee * (5.0_f64 / 100.0).powf(1.0 / second) => line(knee, 5e6, second),
        _ => f64::INFINITY,
    }
}

/// The share of its life a detail uses up when a history of these closed ranges is repeated `times`.
pub fn damage(ranges: &[f64], times: f64, category: f64, shear: bool, curve: Curve) -> f64 {
    ranges.iter().map(|r| times / endured(*r, category, shear, curve)).sum()
}

/// The strength section of a config with everything its checks need.
#[derive(Debug, Clone)]
pub struct Strength {
    /// With its section, Young's modulus and buckling curve.
    struts: Vec<(Strut, Section, f64, (f64, f64))>,
    welds: Vec<Weld>,
    bolts: Vec<(Bolt, Thread)>,
    stand: Option<Frame>,
    /// `strength.fatigue_safety_factor` (gamma_Mf of EN 1993-1-9, table 3.1).
    fatigue_factor: Option<f64>,
    life_h: Option<f64>,
}

#[derive(Debug, Clone)]
struct Frame {
    stand: Stand,
    cfg: Config,
    /// `ratings.stand_min_buckling_factor`.
    least: Option<f64>,
    /// `strength.stand_detail_category_pa` for steel members, `strength.stand_aluminium_category_pa` and `_slopes` for the
    /// others.
    steel: Option<f64>,
    aluminium: Option<(f64, Curve)>,
}

impl Frame {
    /// The detail category of a member of this material, with its design line.
    fn category(&self, section: &Section) -> Option<(f64, Curve)> {
        if section.steel { self.steel.map(|c| (c, Curve::En)) } else { self.aluminium }
    }
}

/// Slopes a design line can have.
fn slopes(m: [f64; 2]) -> bool {
    m.iter().all(|m| *m >= 1.0 && m.is_finite())
}

fn invalid(what: String) -> ConfigError {
    ConfigError::Invalid(what)
}

impl Strength {
    /// `None` where the config judges no strength.
    pub fn new(cfg: &Config, gravity: [f64; 3]) -> Result<Option<Self>, ConfigError> {
        let given = |path: &str| match cfg.get(path) {
            Ok(_) => cfg.positive(path).map(Some),
            Err(_) => Ok(None),
        };
        let least = given("ratings.stand_min_buckling_factor")?;
        if cfg.get("strength").is_err() && least.is_none() {
            return Ok(None);
        }
        fn read<T: serde::de::DeserializeOwned>(cfg: &Config, path: &str) -> Result<Vec<T>, ConfigError> {
            if cfg.get(path).is_ok() { crate::stand::list(cfg, path) } else { Ok(Vec::new()) }
        }
        let positive = |whose: &str, values: &[(&str, Option<f64>)]| {
            values.iter().try_for_each(|(name, v)| match v {
                Some(v) if !(*v > 0.0 && v.is_finite()) => Err(invalid(format!("{whose}.{name}"))),
                _ => Ok(()),
            })
        };
        let missing = |whose: &str, name: &str| ConfigError::Missing(format!("{whose}.{name}"));

        let mut struts = Vec::new();
        for (i, s) in read::<Strut>(cfg, "strength.strut")?.into_iter().enumerate() {
            let whose = format!("strength.strut[{i}]");
            positive(
                &whose,
                &[
                    ("length_m", Some(s.length_m)),
                    ("effective_length_factor", Some(s.effective_length_factor)),
                    ("young_modulus_pa", s.young_modulus_pa),
                    ("yield_strength_pa", Some(s.yield_strength_pa)),
                    ("safety_factor", Some(s.safety_factor)),
                ],
            )?;
            let section = Section::given(s.profile.as_deref(), s.tube_mm, s.round_mm, s.material.as_deref(), &whose)?;
            let e = s.young_modulus_pa.unwrap_or(section.e);
            let curve = s.curve(section.steel).ok_or_else(|| invalid(format!("{whose}.buckling_curve")))?;
            struts.push((s, section, e, curve));
        }
        let welds: Vec<Weld> = read(cfg, "strength.weld")?;
        for (i, w) in welds.iter().enumerate() {
            let whose = format!("strength.weld[{i}]");
            positive(
                &whose,
                &[
                    ("area_m2", w.area_m2),
                    ("modulus_m3", w.modulus_m3),
                    ("shear_area_m2", w.shear_area_m2),
                    ("detail_category_pa", w.detail_category_pa),
                    ("shear_category_pa", w.shear_category_pa),
                    ("max_stress_pa", w.max_stress_pa),
                ],
            )?;
            for (signal, with, name) in [
                (&w.force, w.area_m2, "area_m2"),
                (&w.moment, w.modulus_m3, "modulus_m3"),
                (&w.shear, w.shear_area_m2, "shear_area_m2"),
            ] {
                if signal.is_some() && with.is_none() {
                    return Err(missing(&whose, name));
                }
            }
            if w.force.is_none() && w.moment.is_none() && w.stress.is_none() && w.shear.is_none() {
                return Err(missing(&whose, "force"));
            }
            // Judged by nothing, a detail would look as if it held; judged for fatigue by one of its two stresses, too.
            if w.max_stress_pa.is_none() || w.detail_category_pa.is_some() || w.shear_category_pa.is_some() {
                let normal = w.force.is_some() || w.moment.is_some() || w.stress.is_some();
                if normal && w.detail_category_pa.is_none() {
                    return Err(missing(&whose, "detail_category_pa"));
                }
                if w.shear.is_some() && w.shear_category_pa.is_none() {
                    return Err(missing(&whose, "shear_category_pa"));
                }
            }
        }
        let mut bolts = Vec::new();
        for (i, b) in read::<Bolt>(cfg, "strength.bolt")?.into_iter().enumerate() {
            let whose = format!("strength.bolt[{i}]");
            let thread = Thread::of(&b.size, &b.grade)
                .ok_or_else(|| invalid(format!("{whose} (size \"{}\", grade \"{}\")", b.size, b.grade)))?;
            positive(
                &whose,
                &[
                    ("count", Some(b.count)),
                    ("moment_arm_m", b.moment_arm_m),
                    ("joint_friction", b.joint_friction),
                    ("friction_faces", Some(b.friction_faces)),
                    ("slip_safety_factor", b.slip_safety_factor),
                    ("thread_friction", Some(b.thread_friction)),
                    ("tightening_factor", Some(b.tightening_factor)),
                    ("max_preload_n", b.max_preload_n),
                ],
            )?;
            if !(0.0..=1.0).contains(&b.load_factor) || !(b.settling_loss_n >= 0.0) || b.tightening_factor < 1.0 {
                return Err(invalid(format!("{whose} (load_factor, settling_loss_n, tightening_factor)")));
            }
            if b.moment.is_some() && b.moment_arm_m.is_none() {
                return Err(missing(&whose, "moment_arm_m"));
            }
            if b.transverse.is_some() && (b.joint_friction.is_none() || b.slip_safety_factor.is_none()) {
                return Err(missing(&whose, "joint_friction, slip_safety_factor"));
            }
            if b.axial.is_none() && b.moment.is_none() && b.transverse.is_none() {
                return Err(missing(&whose, "axial"));
            }
            bolts.push((b, thread));
        }

        for (i, w) in welds.iter().enumerate() {
            // The category for shear has slopes of its own, which nothing here gives.
            if matches!(w.curve, Curve::Aluminium(m) if w.shear.is_some() || !slopes(m)) {
                return Err(invalid(format!("strength.weld[{i}].curve")));
            }
        }
        let category = given("strength.stand_detail_category_pa")?;
        let aluminium = match given("strength.stand_aluminium_category_pa")? {
            Some(c) => match cfg.f64s("strength.stand_aluminium_slopes")?[..] {
                [first, second] if slopes([first, second]) => Some((c, Curve::Aluminium([first, second]))),
                _ => return Err(invalid("strength.stand_aluminium_slopes".into())),
            },
            None => None,
        };
        let judged = category.is_some() || aluminium.is_some();
        let based = crate::stand::given(cfg) && cfg.bool("effects.base_compliance").unwrap_or(false);
        if !based && (least.is_some() || judged) {
            return Err(ConfigError::Missing("stand.member, effects.base_compliance".into()));
        }
        let stand = if based {
            Stand::of(cfg, gravity)?.map(|stand| Frame { stand, cfg: cfg.clone(), least, steel: category, aluminium })
        } else {
            None
        };
        // With a category for one of its materials, a stand's members of the other would pass unjudged.
        if let Some(frame) = stand.as_ref().filter(|_| judged) {
            let lacking = frame.stand.members.iter().find(|(s, _)| frame.category(s).is_none());
            if let Some((section, _)) = lacking {
                let kind = if section.steel { "detail" } else { "aluminium" };
                return Err(ConfigError::Missing(format!("strength.stand_{kind}_category_pa")));
            }
        }
        let fatigue = judged || welds.iter().any(|w| w.detail_category_pa.is_some() || w.shear_category_pa.is_some());
        let (fatigue_factor, life_h) = (given("strength.fatigue_safety_factor")?, given("ratings.required_life_h")?);
        if fatigue && (fatigue_factor.is_none() || life_h.is_none()) {
            let key = if life_h.is_none() { "ratings.required_life_h" } else { "strength.fatigue_safety_factor" };
            return Err(ConfigError::Missing(key.into()));
        }
        Ok(Some(Self { struts, welds, bolts, stand, fatigue_factor, life_h }))
    }

    /// Every signal the parts name.
    fn signals(&self) -> impl Iterator<Item = &String> {
        let struts = self.struts.iter().map(|(s, ..)| Some(&s.force));
        let welds = self.welds.iter().flat_map(|w| [&w.force, &w.moment, &w.stress, &w.shear].map(Option::as_ref));
        let bolts = self.bolts.iter().flat_map(|(b, _)| [&b.axial, &b.moment, &b.transverse].map(Option::as_ref));
        struts.chain(welds).chain(bolts).flatten()
    }

    /// Refuses a signal the machine does not have.
    pub fn check_signals(&self, infos: &[SignalInfo]) -> Result<(), ConfigError> {
        match self.signals().find(|id| !infos.iter().any(|s| s.id == **id)) {
            Some(id) => Err(invalid(format!("strength (no signal \"{id}\")"))),
            None => Ok(()),
        }
    }
}

/// One figure of a part: its check, which part, the share used and how it is worked out.
#[derive(Debug, Clone, PartialEq)]
pub struct Judged {
    pub check: &'static str,
    pub of: String,
    pub value: f64,
    pub formula: Formula,
}

/// The parts' loads over a pass.
#[derive(Clone)]
pub struct Watch {
    strength: Strength,
    /// Where each signal of `Strength::signals` stands in the sample, by its id.
    places: Vec<(String, usize)>,
    /// Per strut the highest force pressing and pulling.
    struts: Vec<(f64, f64)>,
    /// Per weld its stress on either side of the moment, its shear stress, and the highest of both together.
    welds: Vec<([Turns; 2], Turns, f64)>,
    /// Per bolt the working load of the bolt on either side of the moment, and the transverse force's peak.
    bolts: Vec<([Turns; 2], f64)>,
    base: [Option<usize>; 6],
    /// Per element of the stand its highest compression; per member its highest bending on edge; per corner its stress.
    pressed: Vec<f64>,
    bent: Vec<f64>,
    corners: Vec<Turns>,
}

impl Watch {
    pub fn new(strength: &Strength, infos: &[SignalInfo]) -> Self {
        let place = |id: &str| infos.iter().position(|s| s.id == id);
        Self {
            places: strength.signals().filter_map(|id| Some((id.clone(), place(id)?))).collect(),
            struts: vec![(0.0, 0.0); strength.struts.len()],
            welds: vec![Default::default(); strength.welds.len()],
            bolts: vec![Default::default(); strength.bolts.len()],
            base: ["x", "y", "z", "rx", "ry", "rz"].map(|k| place(&format!("base.{k}"))),
            pressed: Vec::new(),
            bent: Vec::new(),
            corners: Vec::new(),
            strength: strength.clone(),
        }
    }

    /// The highest place of a signal looked at.
    pub fn places(&self) -> impl Iterator<Item = usize> {
        self.places.iter().map(|p| p.1).chain(self.base.into_iter().flatten())
    }

    pub fn sample(&mut self, sample: &[f64]) {
        let places = &self.places;
        let read = |id: &Option<String>| -> f64 {
            let Some(id) = id else { return 0.0 };
            places.iter().find(|p| p.0 == *id).map_or(f64::NAN, |p| sample[p.1])
        };
        for ((s, ..), (press, pull)) in self.strength.struts.iter().zip(&mut self.struts) {
            let f = read(&Some(s.force.clone()));
            let other = if s.compression == Sign::Either { f.abs() } else { s.compression.part(-f) };
            (*press, *pull) = (worse(*press, s.compression.part(f)), worse(*pull, other));
        }
        for (w, (sides, shear, both)) in self.strength.welds.iter().zip(&mut self.welds) {
            let over = |x: f64, by: Option<f64>| by.map_or(0.0, |by| x / by);
            let (even, bent) = (over(read(&w.force), w.area_m2) + read(&w.stress), over(read(&w.moment), w.modulus_m3));
            let across = over(read(&w.shear), w.shear_area_m2);
            shear.push(across);
            for (side, stress) in sides.iter_mut().zip([even + bent, even - bent]) {
                side.push(stress);
                *both = worse(*both, (stress * stress + 3.0 * across * across).sqrt());
            }
        }
        for ((b, _), (sides, across)) in self.strength.bolts.iter().zip(&mut self.bolts) {
            let turned = if b.tension == Sign::Negative { -1.0 } else { 1.0 };
            let pull = turned * read(&b.axial) / b.count;
            let tilt = b.moment_arm_m.map_or(0.0, |arm| read(&b.moment) / arm);
            sides[0].push(pull + tilt);
            sides[1].push(pull - tilt);
            *across = worse(*across, read(&b.transverse).abs() / b.count);
        }
        if let Some(frame) = &self.strength.stand {
            let d = self.base.map(|i| i.map_or(0.0, |i| sample[i]));
            let ends = frame.stand.ends(&d);
            self.pressed.resize(ends.len(), 0.0);
            self.bent.resize(frame.stand.members.len(), 0.0);
            for (p, (_, n, _)) in self.pressed.iter_mut().zip(&ends) {
                *p = worse(*p, -n);
            }
            for (member, _, [up, _]) in &ends {
                self.bent[*member] = worse(self.bent[*member], up.abs());
            }
            if frame.steel.is_some() || frame.aluminium.is_some() {
                self.corners.resize(4 * ends.len(), Turns::default());
                for (at, (member, n, [up, side])) in ends.iter().enumerate() {
                    let s = &frame.stand.members[*member].0;
                    for corner in 0..4 {
                        let (a, b) = ([1.0, -1.0][corner & 1], [1.0, -1.0][corner >> 1]);
                        self.corners[4 * at + corner]
                            .push(n / s.area + a * up / s.modulus[0] + b * side / s.modulus[1]);
                    }
                }
            }
        }
    }

    /// The parts judged, for a cycle of `duration` seconds that repeats over the required life.
    pub fn finish(self, duration: f64) -> Vec<Judged> {
        let mut out = Vec::new();
        let s = &self.strength;
        let mut put = |check: &'static str, of: &str, value: f64, text: &'static str, terms: Vec<Term>| {
            out.push(Judged { check, of: of.into(), value, formula: Formula { text, terms } });
        };
        let term = |symbol, value, unit, key| Term { symbol, value, unit, from: From::Label(key) };
        for ((strut, section, e, curve), (press, pull)) in s.struts.iter().zip(&self.struts) {
            let i = section.second_moment[0].min(section.second_moment[1]);
            let length = strut.effective_length_factor * strut.length_m;
            let yields = section.area * strut.yield_strength_pa;
            let slenderness = (yields / (PI * PI * e * i)).sqrt() * length;
            let bears = buckling_reduction(slenderness, *curve) * yields;
            let safety = term("S", strut.safety_factor, "1", "term-safety");
            let terms =
                vec![term("F", *press, "N", "term-run"), safety.clone(), term("Fk", bears, "N", "term-buckling-load")];
            put("strut-buckling", &strut.id, press * strut.safety_factor / bears, "F * S / Fk", terms);
            let terms = vec![term("F", *pull, "N", "term-run"), safety, term("Fy", yields, "N", "term-yield-load")];
            let used = crate::carried::axial(*pull, section.area) * strut.safety_factor / strut.yield_strength_pa;
            put("strut-tension", &strut.id, used, "F * S / Fy", terms);
        }
        let times = s.life_h.map_or(f64::NAN, |h| h * 3600.0 / duration);
        let factor = s.fatigue_factor.unwrap_or(f64::NAN);
        for (weld, (sides, shear, both)) in s.welds.iter().zip(&self.welds) {
            if let Some(most) = weld.max_stress_pa {
                let terms = vec![term("s", *both, "Pa", "term-run"), term("sa", most, "Pa", "term-allowed-stress")];
                put("weld-static", &weld.id, both / most, "s / sa", terms);
            }
            let used = |turns: &Turns, category: Option<f64>, across: bool| {
                let ranges = if weld.reversing { turns.swings() } else { turns.ranges() };
                category.map_or(0.0, |c| damage(&ranges, times, c / factor, across, weld.curve))
            };
            if weld.detail_category_pa.is_some() || weld.shear_category_pa.is_some() {
                let normal = sides.each_ref().map(|side| used(side, weld.detail_category_pa, false));
                let (d, t) = (worse(normal[0], normal[1]), used(shear, weld.shear_category_pa, true));
                let terms = vec![
                    term("n", times, "1", "term-cycles"),
                    term("ds", d / times, "1", "term-damage-normal"),
                    term("dt", t / times, "1", "term-damage-shear"),
                ];
                put("weld-fatigue", &weld.id, d + t, "n * (ds + dt)", terms);
            }
        }
        for ((bolt, thread), (sides, across)) in s.bolts.iter().zip(&self.bolts) {
            let preload = bolt.max_preload_n.unwrap_or(f64::INFINITY).min(thread.preload(bolt.thread_friction));
            let least = preload / bolt.tightening_factor - bolt.settling_loss_n;
            let spans = sides.each_ref().map(Turns::span);
            let highest = |(low, high): (f64, f64)| if bolt.tension == Sign::Either { worse(high, -low) } else { high };
            let pull = worse(worse(highest(spans[0]), highest(spans[1])), 0.0);
            let phi = bolt.load_factor;
            // Half of the tightening torsion is left in service (k_tau = 0.5).
            let (tension, torsion) = (
                (preload + phi * pull) / thread.area(),
                0.5 * thread.torsion(bolt.thread_friction) * preload / thread.area(),
            );
            let terms = vec![
                term("sz", tension, "Pa", "term-bolt-tension"),
                term("tv", torsion, "Pa", "term-bolt-torsion"),
                term("Rp", thread.proof, "Pa", "term-proof-stress"),
            ];
            let stress = (tension * tension + 3.0 * torsion * torsion).sqrt();
            put("bolt-stress", &bolt.id, stress / thread.proof, "sqrt(sz^2 + 3 * tv^2) / Rp", terms);
            let (share, load) = (term("p", phi, "1", "term-load-factor"), term("Fa", pull, "N", "term-bolt-load"));
            let preloaded = term("Fv", least, "N", "term-least-preload");
            let opened = if least > 0.0 { (1.0 - phi) * pull / least } else { f64::INFINITY };
            let terms = vec![share.clone(), load.clone(), preloaded.clone()];
            put("bolt-opening", &bolt.id, opened, "(1 - p) * Fa / Fv", terms);
            if let (Some(mu), Some(safety), true) =
                (bolt.joint_friction, bolt.slip_safety_factor, bolt.transverse.is_some())
            {
                let clamp = least - (1.0 - phi) * pull;
                let holds = bolt.friction_faces * mu * clamp;
                let value = if holds > 0.0 { across * safety / holds } else { f64::INFINITY };
                let terms = vec![
                    term("Fq", *across, "N", "term-bolt-shear"),
                    term("S", safety, "1", "term-safety"),
                    term("q", bolt.friction_faces, "1", "term-friction-faces"),
                    term("u", mu, "1", "term-joint-friction"),
                    preloaded,
                    share.clone(),
                    load,
                ];
                put("bolt-slip", &bolt.id, value, "Fq * S / (q * u * (Fv - (1 - p) * Fa))", terms);
            }
            let range = spans.map(|(low, high)| high - low);
            let range = worse(range[0], range[1]);
            let terms = vec![
                share,
                term("dF", range, "N", "term-bolt-range"),
                term("As", thread.area(), "m^2", "term-stress-area"),
                term("sA", thread.endurance(), "Pa", "term-endurance"),
            ];
            let value = phi * range / (2.0 * thread.area()) / thread.endurance();
            put("bolt-fatigue", &bolt.id, value, "p * dF / (2 * As) / sA", terms);
        }
        if let Some(frame) = &s.stand {
            self.frame(frame, times, factor, &mut put);
        }
        out
    }

    fn frame(
        &self,
        frame: &Frame,
        times: f64,
        factor: f64,
        put: &mut impl FnMut(&'static str, &str, f64, &'static str, Vec<Term>),
    ) {
        let term = |symbol, value, unit, key| Term { symbol, value, unit, from: From::Label(key) };
        // Two rows an element: the axial force is the same at both of its ends.
        let pressed: Vec<f64> = self.pressed.chunks(2).map(|ends| worse(ends[0], ends[1])).collect();
        let least = frame.least.unwrap_or(1.0);
        let asked =
            |a: f64| vec![term("a0", least, "1", "term-asked-factor"), term("a", a, "1", "term-critical-factor")];
        // The config was read when the stand was built.
        let buckles = crate::stand::critical_factor(&frame.cfg, &pressed).unwrap_or(f64::NAN);
        put("stand-buckling", "", least / buckles, "a0 / a", asked(buckles));
        for (i, ((s, length), moment)) in frame.stand.members.iter().zip(&self.bent).enumerate() {
            // Only a member bent about its stiffer axis gives way sideways.
            if s.second_moment[0] > 1.001 * s.second_moment[1] {
                let bears = PI / length * (s.e * s.second_moment[1] * s.g * s.torsion).sqrt();
                let a = bears / moment;
                put("stand-lateral-buckling", &frame.stand.names[i], least / a, "a0 / a", asked(a));
            }
        }
        if frame.steel.is_some() || frame.aluminium.is_some() {
            let mut worst = vec![0.0; frame.stand.members.len()];
            // Four elements' ends a member with four corners each.
            for (member, turns) in self.corners.iter().enumerate().map(|(at, turns)| (at / 16, turns)) {
                // Every member's material has its category (`Strength::new`).
                let (category, curve) = frame.category(&frame.stand.members[member].0).unwrap_or((f64::NAN, Curve::En));
                let used = damage(&turns.ranges(), times, category / factor, false, curve);
                worst[member] = worse(worst[member], used);
            }
            for (name, d) in frame.stand.names.iter().zip(worst) {
                let each = vec![term("n", times, "1", "term-cycles"), term("ds", d / times, "1", "term-damage-normal")];
                put("stand-fatigue", name, d, "n * ds", each);
            }
        }
    }
}

/// The larger, and no number where either is none: a run gone unstable must not pass.
pub(crate) fn worse(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() { f64::NAN } else { a.max(b) }
}

/// The worst part of each check, as `analysis::verdicts` judges it.
pub fn worst(judged: &[Judged]) -> impl Iterator<Item = &Judged> {
    CHECKS.iter().filter_map(|check| {
        let rank = |j: &Judged| if j.value.is_nan() { f64::INFINITY } else { j.value };
        judged.iter().filter(|j| j.check == *check).max_by(|a, b| rank(a).total_cmp(&rank(b)))
    })
}

/// Every part's figures over the machine's cycle.
pub fn study(entry: &MachineEntry, cfg: &Config) -> Result<Findings, ConfigError> {
    let mut sim = crate::Sim::new(entry, cfg)?;
    let mut out = Findings::new("strength-title");
    if sim.strength.is_none() {
        return Err(ConfigError::Missing("strength".into()));
    }
    let load = crate::analysis::analyse_cycle_with(&mut sim, false).map_err(|e| invalid(e.key.into()))?;
    for j in &load.strength {
        out.rows.push(Finding { check: true, ..Finding::new(j.check, &j.of, j.value, "").at_most(1.0) });
    }
    let strength = sim.strength.as_ref().expect("checked above");
    if strength.stand.as_ref().is_some_and(|f| f.least.is_none()) {
        out.note("strength-note-factor", "");
    }
    if let Some(h) = strength.life_h {
        out.note("strength-note-life", format!("{h}"));
    }
    out.note("strength-note-scope", "");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turns(history: &[f64]) -> Turns {
        let mut out = Turns::default();
        history.iter().for_each(|x| out.push(*x));
        out
    }

    /// The history of ASTM E1049-85, 5.4.5 (figure 7), repeated: A -2, B 1, C -3, D 5, E -1, F 3, G -4, H 4, I -2. From D
    /// on: E-F closes 4, I-B 3, H-C 7, D-G 9. Points on the way up or down are no turning points.
    #[test]
    fn a_repeating_history_closes_the_ranges_of_the_standards_example() {
        let mut found = turns(&[-2.0, 0.0, 1.0, -3.0, 5.0, 2.0, -1.0, 3.0, 3.0, -4.0, 4.0, -2.0]).ranges();
        found.sort_by(f64::total_cmp);
        assert_eq!(found, [3.0, 4.0, 7.0, 9.0]);
        // Two peaks of a size, 3 and 5: swings of 6 and 10.
        assert_eq!(turns(&[0.0, 3.0, 1.0, 5.0, 0.0]).swings(), [6.0, 10.0]);
        assert!(turns(&[2.0, 2.0, 2.0]).ranges().is_empty());
    }

    /// IDEA StatiCa's published example of EN 1993-1-9 (support centre, "Fatigue analysis according to EN 1993-1-9"):
    /// category 90, shear 100, gamma_Mf 1.15: 60 MPa 1.5 million times, 50 MPa 3 million, 20 MPa 10 million; shear 60, 40
    /// and 10 MPa. N = 4 438 235 (m = 3), 10 200 230 (m = 5), endless; 12 787 467, 97 104 831, endless; the damage 0.632
    /// and 0.148.
    #[test]
    fn the_design_lines_give_the_published_example() {
        let near = |a: f64, b: f64| assert!((a / b - 1.0).abs() < 1e-3, "{a} {b}");
        let (c, t) = (90e6 / 1.15, 100e6 / 1.15);
        near(endured(60e6, c, false, Curve::En), 4_438_235.0);
        near(endured(50e6, c, false, Curve::En), 10_200_230.0);
        assert_eq!(endured(20e6, c, false, Curve::En), f64::INFINITY);
        near(endured(60e6, t, true, Curve::En), 12_787_467.0);
        near(endured(40e6, t, true, Curve::En), 97_104_831.0);
        assert_eq!(endured(10e6, t, true, Curve::En), f64::INFINITY);
        let blocks = |ranges: [f64; 3], category, shear| -> f64 {
            let times = [1.5e6, 3e6, 1e7];
            ranges.iter().zip(times).map(|(r, n)| damage(&[r * 1e6], n, category, shear, Curve::En)).sum()
        };
        assert!((blocks([60.0, 50.0, 20.0], c, false) - 0.632).abs() < 1e-3);
        assert!((blocks([60.0, 40.0, 10.0], t, true) - 0.148).abs() < 1e-3);
        // Without a knee: 2e6 (78.26 / 20)^3 = 1.198e8, where the other line has ended.
        near(endured(20e6, c, false, Curve::Iiw), 2e6 * (c / 20e6).powi(3));
    }

    /// By hand at a relative slenderness of 1. Curve c (alpha 0.49): phi = (1 + 0.49 * 0.8 + 1) / 2 = 1.196, chi = 1 / (1.196 +
    /// sqrt(1.196^2 - 1)) = 0.540; class B (alpha 0.32, no plateau): phi = 1.16, chi = 0.5721. Class A at 0.580: 0.880, as in the
    /// European Aluminium Association's "Design of aluminium structures: Introduction to Eurocode 9 with worked examples". On
    /// the plateau the whole yield load, and never more than Euler's 1 / l^2.
    #[test]
    fn a_bar_buckles_by_the_eurocodes_curves() {
        let chi = |name: &str, l: f64| {
            let (_, alpha, plateau) = *CURVES.iter().find(|(n, ..)| *n == name).unwrap();
            buckling_reduction(l, (alpha, plateau))
        };
        assert!((chi("c", 1.0) - 0.540).abs() < 5e-4 && (chi("class-b", 1.0) - 0.5721).abs() < 1e-4);
        assert!((chi("class-a", 0.580) - 0.880).abs() < 5e-4, "{}", chi("class-a", 0.58));
        for (name, ..) in CURVES {
            assert_eq!(chi(name, 0.0), 1.0);
            assert!([0.3, 1.0, 3.0, 10.0].iter().all(|l| chi(name, *l) < 1.0_f64.min(1.0 / (l * l))), "{name}");
        }
    }

    /// EN 1999-1-3's detail 63-4,3 (a butt weld) by hand: at 40 MPa 2e6 (63 / 40)^4.3 = 1.4094e7 would lie beyond the knee,
    /// 63 (2 / 5)^(1 / 4.3) = 50.909 MPa: 5e6 (50.909 / 40)^6.3 = 2.2846e7; at 60 MPa 2e6 (63 / 60)^4.3 = 2.4669e6; below
    /// 50.909 (5 / 100)^(1 / 6.3) = 31.643 MPa for ever. The steel line's first slope gives 7.8e6 at 40 MPa.
    #[test]
    fn aluminium_has_its_own_design_line() {
        let line = Curve::Aluminium([4.3, 6.3]);
        let near = |a: f64, b: f64| assert!((a / b - 1.0).abs() < 1e-3, "{a} {b}");
        near(endured(60e6, 63e6, false, line), 2.4669e6);
        near(endured(40e6, 63e6, false, line), 2.2846e7);
        assert_eq!(endured(31.6e6, 63e6, false, line), f64::INFINITY);
        assert!(endured(31.7e6, 63e6, false, line) < 1e8);
    }

    /// M12 8.8 by hand: P = 1.75, d2 = 10.863, d3 = 9.853, dS = 10.358 mm, AS = 84.27 mm2 (ISO 898-1: 84.3); at a thread
    /// friction of 0.14 tau / sigma = 1.5 * 1.04877 (0.05128 + 0.1617) = 0.33506, the preload 0.9 * 640 * 84.27 /
    /// sqrt(1 + 3 * 0.33506^2) = 41.98 kN: the 41.9 kN of VDI 2230's table (as Bossard prints it). It endures
    /// 0.85 (150 / 12 + 45) = 48.9 MPa.
    #[test]
    fn a_bolt_takes_the_preload_of_the_guidelines_table() {
        let t = Thread::of("M12", "8.8").unwrap();
        assert!((t.area() - 84.27e-6).abs() < 1e-8 && (t.preload(0.14) - 41_980.0).abs() < 20.0, "{}", t.preload(0.14));
        assert!((t.endurance() - 48.875e6).abs() < 1.0);
        assert!(Thread::of("M20", "8.8").unwrap().proof == 660e6 && Thread::of("M7", "8.8").is_none());
    }

    /// Two samples of a cycle put on one part of each kind, worked out by hand below.
    #[test]
    fn the_parts_are_judged_as_by_hand() {
        let text = r#"
format_version = 1
[ratings]
required_life_h = 1000.0
[strength]
fatigue_safety_factor = 1.0
strut = [{ id = "rod", force = "f", compression = "negative", length_m = 1.0, round_mm = [20.0, 0.0], young_modulus_pa = 73.1e9, yield_strength_pa = 324e6, safety_factor = 2.0 }]
weld = [{ id = "seam", force = "f", area_m2 = 1e-5, detail_category_pa = 80e6, max_stress_pa = 200e6 }]
bolt = [{ id = "flange", size = "M12", grade = "8.8", count = 2.0, axial = "f", tension = "positive", moment = "m", moment_arm_m = 0.1, transverse = "f", joint_friction = 0.1, slip_safety_factor = 1.2, thread_friction = 0.14, tightening_factor = 1.6, load_factor = 0.2, settling_loss_n = 1000.0 }]
"#;
        let cfg = Config::parse(text).unwrap();
        let s = Strength::new(&cfg, [0.0; 3]).unwrap().unwrap();
        let infos = [SignalInfo::new("f", "k", "q", "N"), SignalInfo::new("m", "k", "q", "N m")];
        assert!(s.check_signals(&infos).is_ok() && s.check_signals(&infos[..1]).is_err());
        let mut w = Watch::new(&s, &infos);
        [[1000.0, 0.0], [-500.0, 50.0]].iter().for_each(|x| w.sample(x));
        let judged = w.finish(3.6);
        let of = |check: &str| judged.iter().find(|j| j.check == check).unwrap().value;
        let near =
            |check: &str, by_hand: f64| assert!((of(check) / by_hand - 1.0).abs() < 2e-3, "{check} {}", of(check));
        // The rod of 20 mm: A = 314.16 mm2, r = 5 mm, 1 m long a relative slenderness of 200 / (pi sqrt(73.1 GPa / 324 MPa)) =
        // 4.2383; solid, so curve c: phi = 10.471, chi = 0.049885, 5077.7 N (Euler's load is 5666.4 N). 500 N * 2 / 5077.7 N,
        // and 1000 * 2 / (314.16 mm2 * 324 MPa).
        near("strut-buckling", 0.19694);
        near("strut-tension", 0.019649);
        // 100 MPa to -50 MPa: 150 MPa, 1000 h of 3.6 s are 1e6 cycles, 2e6 (80/150)^3 = 303407 endured.
        near("weld-static", 0.5);
        near("weld-fatigue", 3.29590);
        // Per bolt 500 N, and -250 +- 500 N: the pull is 500 N, the widest range -750 to 500. The preload 41.98 kN, its
        // least 41.98 / 1.6 - 1 = 25.24 kN. sigma = (41980 + 100) / 84.27 = 499.3, tau = 0.5 * 0.33506 * 498.2 = 83.46 MPa.
        near("bolt-stress", 520.0 / 640.0);
        near("bolt-opening", 0.8 * 500.0 / 25_240.0);
        near("bolt-slip", 500.0 * 1.2 / (0.1 * (25_240.0 - 400.0)));
        near("bolt-fatigue", 0.2 * 1250.0 / (2.0 * 84.27) / 48.875);
        // A share that is no number fails.
        let mut w = Watch::new(&s, &infos);
        [[1.0, 0.0], [f64::NAN, 0.0], [2.0, 0.0]].iter().for_each(|x| w.sample(x));
        let broken = w.finish(1.0);
        assert!(broken.len() == 8 && broken.iter().all(|j| !(j.value <= 1.0)), "{broken:?}");
        assert!(turns(&[1.0, f64::NAN, 2.0]).swings().iter().any(|x| x.is_nan()));
    }

    /// A weld under 1000 N on 1e-5 m2 (100 MPa) and bent by -10, then 5 N m over 1e-7 m3 (-100, 50 MPa): one side sees 0
    /// and 150 MPa, the other 200 and 50: 200 MPa at most and the same range of 150 MPa. With the force falling to 0
    /// as the moment turns, the sides see 0 and 50, 200 and -50 MPa: a range of 250 MPa, 1e6 (250 / 80)^3 / 2e6 = 15.259.
    /// A detail with a shear stress and a category for the other one alone is refused, whatever its highest stress may be.
    #[test]
    fn a_weld_is_judged_on_both_sides_and_by_both_its_stresses() {
        let read = |weld: &str| {
            let text = format!(
                "format_version = 1\n[ratings]\nrequired_life_h = 1000.0\n[strength]\nfatigue_safety_factor = 1.0\n\
                 weld = [{{ id = \"seam\", force = \"f\", area_m2 = 1e-5, max_stress_pa = 200e6, {weld} }}]\n"
            );
            Strength::new(&Config::parse(&text).unwrap(), [0.0; 3]).map(Option::unwrap)
        };
        let s = read("moment = \"m\", modulus_m3 = 1e-7, detail_category_pa = 80e6").unwrap();
        let infos = [SignalInfo::new("f", "k", "q", "N"), SignalInfo::new("m", "k", "q", "N m")];
        let shares = |samples: [[f64; 2]; 2]| {
            let mut w = Watch::new(&s, &infos);
            samples.iter().for_each(|x| w.sample(x));
            w.finish(3.6).iter().map(|j| j.value).collect::<Vec<f64>>()
        };
        assert!((shares([[1000.0, -10.0], [1000.0, 5.0]])[0] - 1.0).abs() < 1e-12);
        let swung = shares([[1000.0, -10.0], [0.0, 5.0]]);
        assert!((swung[1] / 15.2588 - 1.0).abs() < 1e-4, "{swung:?}");
        let shear = "shear = \"m\", shear_area_m2 = 1e-5";
        for (one, lacks) in [("detail", "shear"), ("shear", "detail")] {
            let said = read(&format!("{shear}, {one}_category_pa = 80e6")).unwrap_err();
            assert_eq!(said.detail(), format!("strength.weld[0].{lacks}_category_pa"));
        }
        assert!(
            read(shear).is_ok()
                && read(&format!("{shear}, detail_category_pa = 80e6, shear_category_pa = 80e6")).is_ok()
        );
    }

    /// A lying steel tube 60 x 40 x 4 of 1.2 m on edge, clamped, 20 kg at its end. At rest M = 20 g 1.2 + 56.659 N/m * 1.2^2 /
    /// 2 = 276.15 N m at the clamp; Mcr = pi / 1.2 sqrt(210 GPa * 17.8005 cm4 * 81 GPa * 35.3414 cm4) = 85640 N m, half of
    /// it allowed: 0.0064491. Moved down by 1 mm and back, its end free to turn: F = 0.001 / (L^3 / (3 EI) + L / (G A h / (b +
    /// h))) = 125.27 N, a range of F L / 11.5015 cm3 = 13.070 MPa. Category 20: knee 14.736 MPa, below it 5e6 (14.736 /
    /// 13.070)^5 = 9.1103e6 cycles; 1e6 of them 0.10977. Nothing presses it along its length: no buckling.
    #[test]
    fn a_stands_member_is_judged_as_by_hand() {
        let text = r#"
format_version = 1
[effects]
base_compliance = true
[ratings]
required_life_h = 1000.0
stand_min_buckling_factor = 2.0
[strength]
fatigue_safety_factor = 1.0
stand_detail_category_pa = 20e6
[stand]
carries = ["top"]
machine_mass_kg = 20.0
machine_centre_m = [1.2, 0.0, 0.0]
machine_inertia_kgm2 = [1e-6, 1e-6, 1e-6]
damping_ratio = 0.02
node = [{ id = "floor", at_m = [0.0, 0.0, 0.0], fixed = true }, { id = "top", at_m = [1.2, 0.0, 0.0] }]
member = [{ from = "floor", to = "top", tube_mm = [60.0, 40.0, 4.0] }]
"#;
        let s = Strength::new(&Config::parse(text).unwrap(), [0.0, 0.0, -9.80665]).unwrap().unwrap();
        let ids = ["x", "y", "z", "rx", "ry", "rz"].map(|k| SignalInfo::new(format!("base.{k}"), "k", "q", "m"));
        let share = |moves: &[[f64; 6]]| {
            let mut w = Watch::new(&s, &ids);
            moves.iter().for_each(|x| w.sample(x));
            let judged = w.finish(3.6);
            move |check: &str| judged.iter().find(|j| j.check == check).unwrap().value
        };
        let still = share(&[[0.0; 6]]);
        assert!(
            (still("stand-lateral-buckling") / 0.0064491 - 1.0).abs() < 1e-3,
            "{}",
            still("stand-lateral-buckling")
        );
        assert_eq!((still("stand-fatigue"), still("stand-buckling")), (0.0, 0.0));
        let moved = share(&[[0.0; 6], [0.0, 0.0, -1e-3, 0.0, 1.2447468e-3, 0.0]]);
        assert!((moved("stand-fatigue") / 0.10977 - 1.0).abs() < 1e-3, "{}", moved("stand-fatigue"));
        // The same tube of aluminium (E 70, G 26.3 GPa) on the line of a detail 6.3-4,3: F = 41.752 N, a range of 4.3561 MPa between
        // the knee at 5.0909 and the cut-off at 3.1643 MPa, 5e6 (5.0909 / 4.3561)^6.3 = 1.3349e+07 cycles, 1e6 of them 0.07491.
        // With a category for steel alone it is refused.
        let text = text.replace("4.0] }", "4.0], material = \"aluminium\" }");
        let lacks = Strength::new(&Config::parse(&text).unwrap(), [0.0; 3]).unwrap_err();
        assert_eq!(lacks.detail(), "strength.stand_aluminium_category_pa");
        let text = text.replace(
            "stand_detail_category_pa = 20e6",
            "stand_aluminium_category_pa = 6.3e6\nstand_aluminium_slopes = [4.3, 6.3]",
        );
        let s = Strength::new(&Config::parse(&text).unwrap(), [0.0, 0.0, -9.80665]).unwrap().unwrap();
        let mut w = Watch::new(&s, &ids);
        [[0.0; 6], [0.0, 0.0, -1e-3, 0.0, 1.2446076e-03, 0.0]].iter().for_each(|x| w.sample(x));
        let used = w.finish(3.6).into_iter().find(|j| j.check == "stand-fatigue").unwrap().value;
        assert!((used / 0.07491 - 1.0).abs() < 1e-3, "{used}");
        let broken = share(&[[0.0; 6], [f64::NAN; 6]]);
        assert!(["stand-fatigue", "stand-buckling", "stand-lateral-buckling"].iter().all(|c| !(broken(c) <= 1.0)));
    }
}
