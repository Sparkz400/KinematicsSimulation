//! Additional loads on the motor ports. All coordinates here are SI.
//! The drive does work on the network at every RK stage. It sees the
//! opposite force, including in coast-down. Only the accepted state is
//! committed. The network boundary is the shaft, so a separate work integral
//! closes the plant ledger even for an externally powered attachment.
//! Each attachment has a ledger of its own too: the shaft's work and what a
//! cylinder or an outside force gives is stored, lost or handed on. A step too
//! coarse for a stiff part shows there first, as energy from nowhere.
//! Stiff parts stay stable in two ways. The states that only relax (bristles,
//! current, grip) are integrated by their exponential (`relaxing`), and the
//! step is cut to what the fastest of the rest needs (`cuts`).
use serde::Deserialize;
use sim_core::{Config, ConfigError, MOST_CUTS, Machine, Relaxing, SignalInfo};
use std::f64::consts::{PI, TAU};

mod small;
pub(crate) use small::{Attached, Small};
pub use small::{all_modes, attachment_modes, join_modes};

// One independent switch per element. A missing element is disconnected.
// Each connected element must supply all parameters, even the zero ones.
// What follows a semicolon may be left out.
macro_rules! element {
    ($name:ident { $($field:ident : $kind:ident),+ $(; $($extra:ident : $ty:ty),+)? }) => {
        #[derive(Debug,Clone,PartialEq,Deserialize)]
        #[serde(deny_unknown_fields)]
        struct $name { enabled: bool, $($field: f64),+ $(, $(#[serde(default)] $extra: $ty),+)? }
        impl $name {
            fn validate(&self) -> Result<(),ConfigError> {
                $(if !self.$field.is_finite() || !$kind(self.$field) {
                    return Err(ConfigError::Invalid(format!("coupling.{}.{}",stringify!($name),stringify!($field))));
                })+
                Ok(())
            }
        }
    };
}

fn pos(x: f64) -> bool {
    x > 0.
}
fn nonneg(x: f64) -> bool {
    x >= 0.
}
fn signed(_: f64) -> bool {
    true
}
fn fraction(x: f64) -> bool {
    (0.0..1.0).contains(&x)
}
/// Specific sliding of a pair of flanks: 0 at the pitch point, some 1 to 3 at the root of a usual gear. Beyond 10 it is
/// a speed or a per cent put in by mistake.
fn sliding(x: f64) -> bool {
    (0.0..=10.0).contains(&x)
}

element!(Friction { static_n: pos, sliding_n: pos, transition_m_s: pos, bristle_n_m: pos, viscous_ns_m: nonneg });
element!(Mesh {
    backlash_m: nonneg,
    ripple: fraction,
    pitch_m: pos,
    phase_rad: signed,
    hysteresis_n: nonneg,
    reversal_m: pos
});
element!(Belt {
    length_m: pos,
    pretension_n: pos,
    stiffness_n_m: pos,
    modal_mass_kg: pos,
    damping_ns_m: nonneg,
    bow_m: signed
});
element!(Mode {
    mass_kg: pos,
    bending_n_m: nonneg,
    torsion_nm_rad: nonneg,
    lever_m: pos,
    damping_ns_m: nonneg,
    participation: signed
});
element!(Gyro { polar_kgm2: pos, spin_rad_s: signed, cross_motor: nonneg });
element!(Thermal {
    ambient_k: pos,
    initial_k: pos,
    contact_j_k: pos,
    support_j_k: pos,
    link_w_k: pos,
    convection_w_k: nonneg,
    reference_k: pos,
    stiffness_per_k: signed,
    resistance_per_k: signed,
    min_k: pos,
    max_k: pos
});
element!(Bearing { normal_n: nonneg, load_factor: nonneg, rolling: nonneg, viscous_ns_m: nonneg, transition_m_s: pos });
element!(Generator {
    constant_vs_m: pos,
    inductance_h: pos,
    resistance_ohm: pos,
    load_ohm: nonneg,
    brush_v: nonneg,
    transition_a: pos,
    eddy_ns_m: nonneg
});
element!(Cylinder {
    area_m2: pos,
    volume_m3: pos,
    initial_pa: pos,
    return_pa: pos,
    feed_pa: pos,
    conductance_m3_s_pa: nonneg,
    bulk_pa: nonneg,
    polytropic: nonneg
});
element!(Grip {
    mass_kg: pos,
    normal_n: pos,
    friction: pos,
    stiffness_n_m: pos,
    close_s: nonneg,
    release_s: pos,
    ramp_s: pos,
    external_n: signed;
    carry_over: bool
});
element!(Stops { lower_m: signed, upper_m: signed, hertz_n_m15: pos, damping_s_m: nonneg });
element!(Alignment { offset_m: signed, angle_rad: signed, eccentricity_m: nonneg, pitch_m: pos });
element!(Damage {
    hardness_pa: pos,
    area_m2: pos,
    archard: nonneg,
    reference_n: pos,
    exponent: pos,
    cycles: pos,
    pitch_m: pos,
    specific_sliding: sliding;
    max_wear_m: Option<f64>,
    max_damage: Option<f64>
});

#[derive(Debug, Clone, PartialEq, Default, Deserialize)]
#[serde(deny_unknown_fields, default)]
struct Effects {
    friction: Option<Friction>,
    mesh: Option<Mesh>,
    belt: Option<Belt>,
    modes: Vec<Mode>,
    gyro: Option<Gyro>,
    thermal: Option<Thermal>,
    bearing: Option<Bearing>,
    generator: Option<Generator>,
    cylinder: Option<Cylinder>,
    grip: Option<Grip>,
    stops: Option<Stops>,
    alignment: Option<Alignment>,
    damage: Option<Damage>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct Port {
    source: String,
    motor: usize,
    /// Metres per radian. A direct linear drive instead supplies 1.
    radius_m: f64,
    mass_kg: f64,
    stiffness_n_m: f64,
    damping_ns_m: f64,
    #[serde(default)]
    effects: Effects,
}

const X: usize = 0;
const V: usize = 1;
const BRISTLE: usize = 2;
const HYST: usize = 3;
const BOW: usize = 4;
const BOW_RATE: usize = 5;
const CONTACT: usize = 6;
const SUPPORT: usize = 7;
const CURRENT: usize = 8;
const PRESSURE: usize = 9;
const OBJECT: usize = 10;
const OBJECT_RATE: usize = 11;
const GRASP: usize = 12;
const WEAR: usize = 13;
const DAMAGE: usize = 14;
const WORK: usize = 15;
const FRICTION: usize = 16;
const COPPER: usize = 17;
const BRUSH: usize = 18;
const EDDY: usize = 19;
const OUTPUT: usize = 20;
const BEARING: usize = 21;
const DAMPING: usize = 22;
const SLIP: usize = 23;
const IMPACT: usize = 24;
const GIVEN: usize = 25;
const MODES: usize = 26;

/// What an attachment turns into heat. `OUTPUT` leaves it as electrical power.
const HEAT: [usize; 8] = [FRICTION, COPPER, BRUSH, EDDY, BEARING, DAMPING, SLIP, IMPACT];
/// The fastest rate times the sub-step (`cuts`): the accuracy asked of the step, not the stability bound of 2.8.
const RATE_STEP: f64 = 0.5;
/// How much more energy than it was given an attachment may show, as a share of what went through it, before the run
/// counts as diverged. Closed to 1e-4 where the step resolves it (`the_attachments_ledger_closes`).
const LEDGER: f64 = 0.05;
/// The energy below which that share means nothing, J.
const LEDGER_FLOOR_J: f64 = 1e-2;

const CHANNELS: [(&str, &str); MODES] = [
    ("position", "m"),
    ("velocity", "m/s"),
    ("bristle", "m"),
    ("hysteresis", ""),
    ("bow", "m"),
    ("bow_rate", "m/s"),
    ("contact", "K"),
    ("support", "K"),
    ("current", "A"),
    ("pressure", "Pa"),
    ("object", "m"),
    ("object_rate", "m/s"),
    ("grasp", "m"),
    ("wear", "m"),
    ("damage", ""),
    ("work", "J"),
    ("friction", "J"),
    ("copper", "J"),
    ("brush", "J"),
    ("eddy", "J"),
    ("output", "J"),
    ("bearing", "J"),
    ("damping", "J"),
    ("slip_loss", "J"),
    ("impact", "J"),
    ("given", "J"),
];

fn bad(name: &str) -> ConfigError {
    ConfigError::Invalid(format!("coupling.{name}"))
}

/// What left its range, and which: the run it happened in has no result (`Sim::check`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, Deserialize)]
pub enum What {
    /// A state that is no number.
    Number,
    /// More energy than was put in.
    Energy,
    /// A step that would have to be cut finer than `MOST_CUTS`.
    Step,
    Temperature,
    Pressure,
    Volume,
    Damage,
    /// A pass that ended before the grip's `close_s`.
    Grip,
}

/// The value that left a range, and the range (`None`: open, or no number).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, Deserialize)]
pub struct Outside {
    pub what: What,
    /// The attachment; `None` for the machine itself.
    pub port: Option<usize>,
    pub value: Option<f64>,
    pub range: [Option<f64>; 2],
}

impl Outside {
    pub(crate) fn new(what: What, port: Option<usize>, value: f64, range: [f64; 2]) -> Self {
        let told = |x: f64| Some(x).filter(|x| x.is_finite());
        Self { what, port, value: told(value), range: range.map(told) }
    }

    /// The key of the message on it.
    pub fn key(&self) -> &'static str {
        match (self.what, self.port) {
            (What::Number | What::Energy, None) => "error-run-diverged",
            (What::Number | What::Energy, Some(_)) => "error-coupled-diverged",
            (What::Step, _) => "error-coupled-step",
            (What::Temperature, _) => "error-coupled-temperature",
            (What::Pressure, _) => "error-coupled-pressure",
            (What::Volume, _) => "error-coupled-volume",
            (What::Damage, _) => "error-coupled-damage",
            (What::Grip, _) => "error-coupled-grip",
        }
    }

    /// Where it happened, the value and its range, in signs that need no translation.
    pub fn detail(&self) -> String {
        let unit = match self.what {
            What::Number | What::Step | What::Damage => "",
            What::Energy => " J",
            What::Temperature => " K",
            What::Pressure => " Pa",
            What::Volume => " m³",
            What::Grip => " s",
        };
        let mut out = self.port.map_or(String::new(), |p| format!("coupling.{p}"));
        if let Some(v) = self.value {
            let [low, high] = self.range.map(|x| x.map_or(String::new(), |x| format!("{x:.6}")));
            out += &format!("{}{v:.6}{unit} ({low} .. {high})", if out.is_empty() { "" } else { " " });
        }
        out
    }

    pub(crate) fn error(&self) -> ConfigError {
        ConfigError::Part(self.key(), self.detail())
    }
}

/// Where a grip stands in time (`Grip`): when the gripper closes and is open again, on the run's clock, for the pass it
/// closed in, and for the pass now where that is another; and whether it has the part.
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, Deserialize)]
struct Hold {
    now: Option<[f64; 2]>,
    next: Option<[f64; 2]>,
    has: bool,
}

impl Hold {
    /// The share of its normal force the gripper has at `time`.
    fn share(&self, ramp: f64, time: f64) -> f64 {
        self.now.map_or(0., |[close, open]| ((time - close).min(open - time) / ramp).clamp(0., 1.))
    }
}

impl Port {
    fn size(&self) -> usize {
        MODES + 2 * self.effects.modes.len()
    }

    /// Those of `cfg`, checked; none without `[[coupling]]`.
    fn read(cfg: &Config, machine: &dyn Machine) -> Result<Vec<Self>, ConfigError> {
        let Ok(raw) = cfg.get("coupling") else { return Ok(vec![]) };
        let mut ports: Vec<Self> =
            raw.clone().try_into().map_err(|e: toml::de::Error| ConfigError::Invalid(format!("coupling: {e}")))?;
        if ports.is_empty() || ports.len() > 64 {
            return Err(bad("ports"));
        }
        for p in &mut ports {
            p.prepare(machine)?;
        }
        Ok(ports)
    }

    fn prepare(&mut self, machine: &dyn Machine) -> Result<(), ConfigError> {
        if ![self.radius_m, self.mass_kg, self.stiffness_n_m, self.damping_ns_m].iter().all(|v| v.is_finite())
            || self.motor >= machine.motors().len()
            || self.source.trim().is_empty()
            || !pos(self.radius_m)
            || (machine.motor_linear(self.motor) && self.radius_m != 1.)
            || !pos(self.mass_kg)
            || !pos(self.stiffness_n_m)
            || !nonneg(self.damping_ns_m)
        {
            return Err(bad("port"));
        }
        let e = &mut self.effects;
        macro_rules! select {
            ($($field:ident),+) => {$(
                if let Some(p)=&e.$field {
                    p.validate()?;
                    if !p.enabled { e.$field=None; }
                }
            )+};
        }
        select!(friction, mesh, belt, gyro, thermal, bearing, generator, cylinder, grip, stops, alignment, damage);
        if e.friction.as_ref().is_some_and(|p| p.static_n < p.sliding_n) {
            return Err(bad("friction"));
        }
        if e.modes.len() > 64 {
            return Err(bad("modes"));
        }
        for mode in &e.modes {
            mode.validate()?;
        }
        e.modes.retain(|p| p.enabled);
        if e.modes.iter().any(|m| m.stiffness() <= 0.) {
            return Err(bad("modes"));
        }
        if let Some(p) = &e.damage {
            if e.mesh.is_none() {
                return Err(bad("damage.mesh"));
            }
            if [p.max_wear_m, p.max_damage].iter().flatten().any(|x| !(x.is_finite() && *x > 0.)) {
                return Err(bad("damage.max_wear_m, max_damage"));
            }
        }
        if let Some(p) = &e.gyro
            && (p.cross_motor.fract() != 0.
                || p.cross_motor as usize >= machine.motors().len()
                || p.cross_motor as usize == self.motor
                || machine.motor_linear(self.motor)
                || machine.motor_linear(p.cross_motor as usize))
        {
            return Err(bad("gyro"));
        }
        if let Some(p) = &e.thermal
            && (!(p.min_k..=p.max_k).contains(&p.initial_k)
                || !(p.min_k..=p.max_k).contains(&p.ambient_k)
                || [p.min_k, p.max_k]
                    .iter()
                    .any(|&t| p.scale(t, p.stiffness_per_k) <= 0. || p.scale(t, p.resistance_per_k) <= 0.))
        {
            return Err(bad("thermal"));
        }
        if e.cylinder.as_ref().is_some_and(|p| (p.bulk_pa == 0.) == (p.polytropic == 0.)) {
            return Err(bad("cylinder"));
        }
        // It closes and opens fully in the pass it closes in, which also has it open after it closes.
        if e.grip.as_ref().is_some_and(|p| p.release_s - p.close_s < 2. * p.ramp_s) {
            return Err(bad("grip.release_s"));
        }
        if e.stops.as_ref().is_some_and(|p| p.lower_m >= p.upper_m) {
            return Err(bad("stops"));
        }
        Ok(())
    }

    /// At rest with the shaft at its origin: the mass where the forces on it balance, so that a misaligned shaft or a
    /// charged cylinder starts as it stands and not as a spring let go. What the friction would hold is not loaded, the
    /// bow of a belt span starts as given, and the cylinder at its given pressure.
    fn initial(&self, s: &mut [f64], motors: usize) -> Result<(), ConfigError> {
        let e = &self.effects;
        if let Some(p) = &e.belt {
            s[BOW] = p.bow_m
        }
        if let Some(p) = &e.thermal {
            s[CONTACT] = p.initial_k;
            s[SUPPORT] = p.initial_k
        }
        if let Some(p) = &e.cylinder {
            s[PRESSURE] = p.initial_pa
        }
        let still = vec![0.; motors];
        let (mut rates, mut torque) = (vec![0.; s.len()], vec![0.; motors]);
        let mut push = |s: &mut [f64], x: f64| {
            s[X] = x;
            s[OBJECT] = x;
            for (i, m) in e.modes.iter().enumerate() {
                s[MODES + 2 * i] = m.participation * x;
            }
            rates.fill(0.);
            self.stage(
                s,
                &mut rates,
                Drive { angle: &still, speed: &still, origin: 0., time: 0., hold: Hold::default() },
                &mut torque,
            );
            rates[V]
        };
        // The push falls with the travel: a bracket around the shaft's place, then halved.
        let at = e.alignment.as_ref().map_or(0., |p| p.offset_m);
        let first = push(s, at);
        if first == 0. {
            return Ok(());
        }
        let mut way = 1e-9 * first.signum();
        while push(s, at + way) * first > 0. {
            way *= 2.;
            if !(way.abs() < 1e6) {
                return Err(bad("equilibrium"));
            }
        }
        let (mut near, mut far) = (0., way);
        for _ in 0..200 {
            let middle = 0.5 * (near + far);
            if push(s, at + middle) * first > 0. { near = middle } else { far = middle }
        }
        push(s, at + near);
        Ok(())
    }
}

impl Mode {
    fn stiffness(&self) -> f64 {
        self.bending_n_m + self.torsion_nm_rad / self.lever_m.powi(2)
    }
}

impl Thermal {
    fn scale(&self, t: f64, slope: f64) -> f64 {
        1. + (t - self.reference_k) * slope
    }
    /// What is left of the nodes' rises after `time` without a loss: exp(A t) of C r' = -G r, by its two rates (both real:
    /// a pair of heat capacities does not swing), exp(A t) = e^(m t) (cosh(q t) I + sinh(q t) / q (A - m I)).
    fn cooling(&self, time: f64) -> [[f64; 2]; 2] {
        let [a, b] = [-self.link_w_k / self.contact_j_k, self.link_w_k / self.contact_j_k];
        let [c, d] = [self.link_w_k / self.support_j_k, -(self.link_w_k + self.convection_w_k) / self.support_j_k];
        let (m, q) = (0.5 * (a + d), (0.25 * (a - d).powi(2) + b * c).sqrt());
        // Written with the two decays, so that a long time does not overflow.
        let (slow, fast) = (((m + q) * time).exp(), ((m - q) * time).exp());
        let (cosh, sinh) = (0.5 * (slow + fast), 0.5 * (slow - fast) / q);
        [[cosh + sinh * (a - m), sinh * b], [sinh * c, cosh + sinh * (d - m)]]
    }
}

// A continuous presliding displacement. At fixed velocity the steady
// bristle force is the Stribeck force. Loss excludes stored spring energy.
impl Friction {
    /// The Stribeck force at `v`, N.
    fn limit(&self, v: f64) -> f64 {
        self.sliding_n + (self.static_n - self.sliding_n) * (-(v / self.transition_m_s).powi(2)).exp()
    }
    fn slide(&self, z: f64, v: f64) -> (f64, f64, f64) {
        let elastic = self.bristle_n_m * z;
        let slip = v.abs() * elastic / self.limit(v);
        (elastic + self.viscous_ns_m * v, v - slip, elastic * slip + self.viscous_ns_m * v * v)
    }
}

impl Stops {
    fn force(&self, x: f64, v: f64) -> f64 {
        let side = |depth: f64, approach: f64| {
            self.hertz_n_m15 * depth.max(0.).powf(1.5) * (1. + self.damping_s_m * approach).max(0.)
        };
        side(self.lower_m - x, -v) - side(x - self.upper_m, v)
    }
    /// How deep the mass is in the stop it is in; below 0 before it.
    fn depth(&self, x: f64) -> f64 {
        (self.lower_m - x).max(x - self.upper_m)
    }
}

impl Cylinder {
    fn rates(&self, p: f64, x: f64, v: f64) -> (f64, f64) {
        let volume = self.volume_m3 + self.area_m2 * x;
        // An invalid chamber is flagged on acceptance. Never divide by zero.
        if volume <= 0. || p <= 0. {
            return (0., 0.);
        }
        let q = self.conductance_m3_s_pa * (self.feed_pa - p) - self.area_m2 * v;
        ((p - self.return_pa) * self.area_m2, (self.bulk_pa + self.polytropic * p) * q / volume)
    }
}

/// The connection to the shaft as it stands: how the shaft moves its input, how far and fast it is stretched and, where
/// it touches, its spring.
struct Flank {
    jac: f64,
    relative: f64,
    rate: f64,
    delta: f64,
    stiffness: f64,
    /// Force on the input from the stiffness that changes with it, N.
    gradient: f64,
    /// There is a gap, so a flank pushes only.
    gap: bool,
    /// The winding's resistance over that at the reference temperature.
    resistance: f64,
}

impl Port {
    fn flank(&self, s: &[f64], drive: &Drive<'_>) -> Flank {
        let e = &self.effects;
        let u = self.radius_m * (drive.angle[self.motor] - drive.origin);
        let (mut jac, mut input) = (self.radius_m, u);
        if let Some(p) = &e.alignment {
            let wave = TAU / p.pitch_m;
            let (sin, cos) = (wave * u).sin_cos();
            input = u * p.angle_rad.cos() + p.offset_m + p.eccentricity_m * sin;
            jac *= p.angle_rad.cos() + wave * p.eccentricity_m * cos;
        }
        let relative = input - s[X];
        let (mut stiffness, mut resistance) = (self.stiffness_n_m, 1.);
        if let Some(p) = &e.thermal {
            let t = s[CONTACT].clamp(p.min_k, p.max_k);
            stiffness *= p.scale(t, p.stiffness_per_k);
            resistance = p.scale(t, p.resistance_per_k);
        }
        let (mut delta, mut gradient, mut gap) = (relative, 0., false);
        if let Some(p) = &e.mesh {
            let half_gap = p.backlash_m / 2. + s[WEAR].max(0.);
            gap = half_gap > 0.;
            delta = relative - relative.clamp(-half_gap, half_gap);
            let wave = TAU / p.pitch_m;
            let (sin, cos) = (wave * input + p.phase_rad).sin_cos();
            // Derivative of k(input) delta²/2 at fixed extension.
            gradient = -0.5 * delta * delta * stiffness * p.ripple * wave * sin;
            stiffness *= 1. + p.ripple * cos;
        }
        let rate = jac * drive.speed[self.motor] - s[V];
        Flank { jac, relative, rate, delta, stiffness, gradient, gap, resistance }
    }

    /// The tensions of a belt's two spans, N: the driving one, which bows, and the returning one. Slack pulls nothing.
    fn spans(p: &Belt, relative: f64, bow: f64) -> [f64; 2] {
        // Sine first mode. Extra arc length is integral (dy/dx)^2/2.
        let slope = PI.powi(2) / (4. * p.length_m);
        [relative + slope * bow * bow, -relative].map(|way| (p.pretension_n + p.stiffness_n_m * way).max(0.))
    }

    /// The energy the attachment holds, J.
    fn stored(&self, s: &[f64], drive: &Drive<'_>) -> f64 {
        let (e, f) = (&self.effects, self.flank(s, drive));
        let half = |k: f64, x: f64| 0.5 * k * x * x;
        let mut sum = half(self.mass_kg, s[V]) + half(f.stiffness, f.delta);
        if let Some(p) = &e.mesh {
            sum += half(p.hysteresis_n * p.reversal_m, s[HYST]);
        }
        if let Some(p) = &e.belt {
            let spans = Self::spans(p, f.relative, s[BOW]);
            sum +=
                half(p.modal_mass_kg, s[BOW_RATE]) + spans.map(|t| half(1. / p.stiffness_n_m, t)).iter().sum::<f64>();
        }
        for (p, m) in e.modes.iter().zip(s[MODES..].as_chunks::<2>().0) {
            sum += half(p.mass_kg, m[1]) + half(p.stiffness(), p.participation * s[X] - m[0]);
        }
        if let Some(p) = &e.friction {
            sum += half(p.bristle_n_m, s[BRISTLE]);
        }
        if let Some(p) = &e.generator {
            sum += half(p.inductance_h, s[CURRENT]);
        }
        if let Some(p) = &e.grip {
            sum += half(p.mass_kg, s[OBJECT_RATE]) + half(p.stiffness_n_m, s[GRASP]);
        }
        if let Some(p) = &e.stops {
            sum += 0.4 * p.hertz_n_m15 * p.depth(s[X]).max(0.).powf(2.5);
        }
        sum
    }

    /// What came in less what was lost, handed on or is still there, J: constant over any run.
    fn balance(&self, s: &[f64], drive: &Drive<'_>) -> f64 {
        s[WORK] + s[GIVEN] - s[OUTPUT] - HEAT.iter().map(|&i| s[i]).sum::<f64>() - self.stored(s, drive)
    }

    /// The states that only relax towards where they settle, with their rates at `s` (`Rk4::step_relaxing`). A rate that
    /// grows over the coming `dt` is taken at its highest: too high a one stays stable, one too low does not.
    fn relaxing(&self, s: &[f64], drive: &Drive<'_>, dt: f64, mut add: impl FnMut(usize, f64)) {
        let e = &self.effects;
        if let Some(p) = &e.friction {
            add(BRISTLE, s[V].abs() * p.bristle_n_m / p.limit(s[V]));
        }
        if let Some(p) = &e.generator {
            let r = p.resistance_ohm * self.flank(s, drive).resistance;
            add(CURRENT, (r + p.load_ohm) / p.inductance_h);
        }
        if let Some(p) = &e.grip {
            let [from, to] = [0., dt].map(|after| drive.hold.share(p.ramp_s, drive.time + after));
            let slip = (s[V] - s[OBJECT_RATE]).abs() * p.stiffness_n_m / (p.normal_n * p.friction);
            add(GRASP, from.max(to) * slip + (1. - from.min(to)) / p.ramp_s);
        }
    }

    /// A bound on how fast anything but `relaxing` moves at `s`, 1/s, over the coming `dt`. `mobility`: each motor's
    /// acceleration per torque, 1/(kg m²). Every spring k between masses pulls on its own at a rate squared of
    /// k (g_1² / m_1 + g_2² / m_2), g its lever on each, and the sum over the springs is at least the fastest mode's
    /// (the largest eigenvalue of a sum is at most the sum of the largest). The dampers likewise, and
    /// lambda² + C lambda + K = 0 has no root beyond (C + sqrt(C² + 4 K)) / 2.
    fn fastest(&self, s: &[f64], drive: &Drive<'_>, dt: f64, mobility: &[f64]) -> f64 {
        let (e, f, k) = (&self.effects, self.flank(s, drive), self.motor);
        let (own, shaft) = (1. / self.mass_kg, f.jac * f.jac * mobility[k]);
        let both = own + shaft;
        let mut rates = vec![0.; s.len()];
        let [force, _] = self.stage(s, &mut rates, *drive, &mut vec![0.; drive.angle.len()]);
        // How much the speed can change until the rates are taken anew.
        let faster = rates[V].abs() * dt;
        let mut springs = f.stiffness * both;
        let mut dampers = self.damping_ns_m * both;
        if let Some(p) = &e.mesh {
            let (wave, whole) = (TAU / p.pitch_m, f.stiffness / (1. - p.ripple));
            let deep = wave * f.delta.abs();
            springs += (whole - f.stiffness + p.hysteresis_n / p.reversal_m) * both;
            springs += whole * p.ripple * deep * (2. + 0.5 * deep) * shaft;
            dampers += (f.rate.abs() + faster) / p.reversal_m;
        }
        if let Some(p) = &e.alignment {
            springs += (TAU / p.pitch_m).powi(2) * p.eccentricity_m * self.radius_m.powi(2) * force.abs() * mobility[k];
        }
        if let Some(p) = &e.belt {
            let slope = PI.powi(2) / (2. * p.length_m);
            let [tension, _] = Self::spans(p, f.relative, s[BOW]);
            springs += 2. * p.stiffness_n_m * both;
            springs += (p.stiffness_n_m * (slope * s[BOW]).powi(2) + slope * tension) / p.modal_mass_kg;
            dampers += p.damping_ns_m / p.modal_mass_kg;
        }
        for m in &e.modes {
            let each = m.participation.powi(2) * own + 1. / m.mass_kg;
            springs += m.stiffness() * each;
            dampers += m.damping_ns_m * each;
        }
        if let Some(p) = &e.gyro {
            // Swings two shafts against each other: a rate of its own, as fast as a damper's.
            let across = (mobility[k] * mobility[p.cross_motor as usize]).sqrt();
            dampers += (p.polar_kgm2 * p.spin_rad_s).abs() * across;
        }
        if let Some(p) = &e.friction {
            // Against the way it is bent the bristle takes the slip as well as the speed: twice its stiffness.
            springs += 2. * p.bristle_n_m * own;
            dampers += (p.viscous_ns_m + (p.static_n - p.sliding_n) / p.transition_m_s) * own;
            dampers += faster * p.bristle_n_m / p.sliding_n;
        }
        if let Some(p) = &e.bearing {
            let normal = p.normal_n + p.load_factor * force.abs();
            dampers += (p.rolling * normal / p.transition_m_s + p.viscous_ns_m) * own;
        }
        if let Some(p) = &e.generator {
            springs += p.constant_vs_m.powi(2) / p.inductance_h * own;
            dampers += p.eddy_ns_m * own + p.brush_v / p.transition_a / p.inductance_h;
        }
        if let Some(p) = &e.cylinder {
            let give =
                (p.bulk_pa + p.polytropic * s[PRESSURE]) / (p.volume_m3 + p.area_m2 * s[X]).max(f64::MIN_POSITIVE);
            springs += p.area_m2.powi(2) * give * own;
            dampers += p.conductance_m3_s_pa * give;
        }
        if let Some(p) = &e.grip
            && drive.hold.now.is_some()
        {
            springs += 2. * p.stiffness_n_m * (own + 1. / p.mass_kg);
            dampers += faster * p.stiffness_n_m / (p.normal_n * p.friction);
        }
        if let Some(p) = &e.stops {
            let deep = (p.depth(s[X]) + (s[V].abs() + faster) * dt).max(0.);
            let into = p.damping_s_m * (s[V].abs() + faster);
            springs += 1.5 * p.hertz_n_m15 * deep.sqrt() * (1. + into) * own;
            dampers += p.hertz_n_m15 * deep.powf(1.5) * p.damping_s_m * own;
        }
        let warms = e
            .thermal
            .as_ref()
            .map_or(0., |p| p.link_w_k / p.contact_j_k + (p.link_w_k + p.convection_w_k) / p.support_j_k);
        (0.5 * (dampers + (dampers * dampers + 4. * springs).sqrt())).max(warms)
    }

    /// Returns the force across the mesh and tension in the first span.
    fn stage(&self, s: &[f64], d: &mut [f64], drive: Drive<'_>, torque: &mut [f64]) -> [f64; 2] {
        let e = &self.effects;
        let k = self.motor;
        let v = s[V];
        d[X] = v;
        let f = self.flank(s, &drive);
        let (rate, resistance) = (f.rate, f.resistance);
        let spring = f.stiffness * f.delta;
        let mut force = spring + self.damping_ns_m * rate;
        // The two flanks: which one touches, 0 for none.
        let mut touches = 1.;
        if let Some(p) = &e.mesh {
            force += p.hysteresis_n * s[HYST];
            // No tension on a separated tooth flank. One about to part keeps its memory.
            if f.gap && force * f.delta <= 0. {
                (force, touches) = (0., 0.);
            } else {
                d[HYST] = (rate - rate.abs() * s[HYST]) / p.reversal_m;
            }
        }
        if let Some(p) = &e.damage {
            // Archard: depth by pressure times slid way. The flanks slide by their specific sliding of the way they
            // roll, and by what the mesh gives (fretting).
            let slides = p.specific_sliding * (f.jac * drive.speed[k]).abs() + rate.abs();
            d[WEAR] = p.archard * force.abs() * slides / (p.hardness_pa * p.area_m2);
            // Linear damage for one repeated contact per pitch, with the
            // instantaneous load held over that fraction.
            d[DAMAGE] = (force.abs() / p.reference_n).powf(p.exponent) * f.jac.abs() * drive.speed[k].abs()
                / (p.pitch_m * p.cycles);
        }
        // What the connection takes and neither its spring nor its memory keeps. A worn flank gives way under its load.
        let worn = if f.gap { d[WEAR] * f.delta.signum() * touches } else { 0. };
        d[DAMPING] = (force - spring) * rate + spring * worn;
        if let Some(p) = &e.mesh {
            d[DAMPING] -= p.hysteresis_n * p.reversal_m * s[HYST] * d[HYST];
        }
        let mut tension = 0.;
        if let Some(p) = &e.belt {
            let slope = PI.powi(2) / (4. * p.length_m);
            let (y, w) = (s[BOW], s[BOW_RATE]);
            let returning;
            [tension, returning] = Self::spans(p, f.relative, y);
            force += tension - returning;
            d[BOW] = w;
            d[BOW_RATE] = (-2. * slope * y * tension - p.damping_ns_m * w) / p.modal_mass_kg;
            d[DAMPING] += p.damping_ns_m * w * w;
        }
        let reaction = -f.jac * (force + f.gradient);
        torque[k] += reaction;
        d[WORK] = -reaction * drive.speed[k];
        let mut net = force;
        for (i, p) in e.modes.iter().enumerate() {
            let j = MODES + 2 * i;
            let gives = p.participation * v - s[j + 1];
            let pull = p.stiffness() * (p.participation * s[X] - s[j]) + p.damping_ns_m * gives;
            d[j] = s[j + 1];
            d[j + 1] = pull / p.mass_kg;
            net -= p.participation * pull;
            d[DAMPING] += p.damping_ns_m * gives * gives;
        }
        if let Some(p) = &e.gyro {
            let other = p.cross_motor as usize;
            let h = p.polar_kgm2 * p.spin_rad_s;
            // Small-angle precession about orthogonal motor axes.
            torque[k] -= h * drive.speed[other];
            torque[other] += h * drive.speed[k];
        }
        if let Some(p) = &e.friction {
            let (drag, rate, loss) = p.slide(s[BRISTLE], v);
            net -= drag;
            d[BRISTLE] = rate;
            d[FRICTION] = loss;
        }
        if let Some(p) = &e.bearing {
            let normal = p.normal_n + p.load_factor * force.abs();
            let drag = p.rolling * normal * (v / p.transition_m_s).tanh() + p.viscous_ns_m * v;
            net -= drag;
            d[BEARING] = drag * v;
        }
        if let Some(p) = &e.generator {
            let i = s[CURRENT];
            let r = p.resistance_ohm * resistance;
            let brush = p.brush_v * (i / p.transition_a).tanh();
            d[CURRENT] = (p.constant_vs_m * v - (r + p.load_ohm) * i - brush) / p.inductance_h;
            net -= p.constant_vs_m * i + p.eddy_ns_m * v;
            d[COPPER] = r * i * i;
            d[OUTPUT] = p.load_ohm * i * i;
            d[BRUSH] = brush * i;
            d[EDDY] = p.eddy_ns_m * v * v;
        }
        if let Some(p) = &e.cylinder {
            let (f, dp) = p.rates(s[PRESSURE], s[X], v);
            net += f;
            d[PRESSURE] = dp;
            d[GIVEN] += f * v;
        }
        if let Some(p) = &e.grip {
            let share = drive.hold.share(p.ramp_s, drive.time);
            let speed = v - s[OBJECT_RATE];
            let limit = p.normal_n * p.friction;
            let spring = p.stiffness_n_m * s[GRASP];
            let opens = (1. - share) * s[GRASP] / p.ramp_s;
            d[GRASP] = share * (speed - speed.abs() * spring / limit) - opens;
            d[SLIP] = share * speed.abs() * spring * spring / limit + spring * opens;
            net -= share * spring;
            // What the gripper does not have lies on its support, which carries it and holds it still.
            if share > 0. {
                let outside = share * p.external_n;
                d[OBJECT] = s[OBJECT_RATE];
                d[OBJECT_RATE] = (share * spring + outside) / p.mass_kg;
                d[GIVEN] += outside * s[OBJECT_RATE];
            }
        }
        if let Some(p) = &e.stops {
            let push = p.force(s[X], v);
            net += push;
            d[IMPACT] = (p.force(s[X], 0.) - push) * v;
        }
        if let Some(p) = &e.thermal {
            // shortcut: the elastic energy that a stiffness changing with temperature takes or gives is left out, some
            // 1e-5 J/K against a heat capacity of J/K; book it for a contact as light as that.
            let conducted = p.link_w_k * (s[CONTACT] - s[SUPPORT]);
            let heat: f64 = HEAT.iter().map(|&i| d[i]).sum();
            d[CONTACT] = (heat - conducted) / p.contact_j_k;
            d[SUPPORT] = (conducted - p.convection_w_k * (s[SUPPORT] - p.ambient_k)) / p.support_j_k;
        }
        d[V] = net / self.mass_kg;
        [force, tension]
    }

    /// The first of its states outside the range the model holds in.
    fn outside(&self, port: usize, s: &[f64]) -> Option<Outside> {
        let e = &self.effects;
        let of = |what, value: f64, low: f64, high: f64| {
            (!(low..=high).contains(&value)).then(|| Outside::new(what, Some(port), value, [low, high]))
        };
        if let Some(x) = s.iter().find(|x| !x.is_finite()) {
            return Some(Outside::new(What::Number, Some(port), *x, [f64::NAN; 2]));
        }
        let warm = |p: &Thermal| [CONTACT, SUPPORT].iter().find_map(|&i| of(What::Temperature, s[i], p.min_k, p.max_k));
        let chamber = |p: &Cylinder| {
            of(What::Pressure, s[PRESSURE], f64::MIN_POSITIVE, f64::INFINITY)
                .or_else(|| of(What::Volume, p.volume_m3 + p.area_m2 * s[X], f64::MIN_POSITIVE, f64::INFINITY))
        };
        (e.thermal.as_ref().and_then(warm))
            .or_else(|| e.cylinder.as_ref().and_then(chamber))
            .or_else(|| e.damage.as_ref().and_then(|_| of(What::Damage, s[DAMAGE], 0., 1.)))
    }
}

#[derive(Clone, Copy)]
struct Drive<'a> {
    angle: &'a [f64],
    speed: &'a [f64],
    origin: f64,
    time: f64,
    hold: Hold,
}

#[derive(Clone, Default, serde::Serialize, Deserialize)]
pub(crate) struct Memory {
    values: Vec<f64>,
    origins: Vec<f64>,
    /// Per attachment (`Hold`, only a grip's is used) and what its ledger came to where it started (`Port::balance`).
    #[serde(default)]
    holds: Vec<Hold>,
    #[serde(default)]
    balances: Vec<f64>,
    /// When the pass under way began, s; `None` where none is.
    #[serde(default)]
    pass: Option<f64>,
    /// A command stops it before its end.
    #[serde(default)]
    stopped: bool,
    #[serde(default)]
    outside: Option<Outside>,
}

#[derive(Default)]
pub(crate) struct Network {
    ports: Vec<Port>,
    pub memory: Memory,
}

/// Per attachment of `cfg` with `damage`, as `Network::worn` lists them: its place in `[[coupling]]`, its motor and the
/// limits of its wear depth, m, and of its damage index; `None`: none given.
pub(crate) fn wear_limits(
    cfg: &Config,
    machine: &dyn Machine,
) -> Result<Vec<(usize, usize, [Option<f64>; 2])>, ConfigError> {
    let ports = Port::read(cfg, machine)?;
    let limits = |p: &Port| p.effects.damage.as_ref().map(|d| (p.motor, [d.max_wear_m, d.max_damage]));
    Ok(ports.iter().enumerate().filter_map(|(i, p)| limits(p).map(|(motor, l)| (i, motor, l))).collect())
}

/// A motor, the wear depth (m) and the damage index of an attachment on it (or their rates), and the limits of both.
pub type Worn = (usize, [f64; 2], [Option<f64>; 2]);

impl Network {
    /// `None` where the config has none. `h`: the longest sub-step it would be integrated with.
    pub fn new(
        cfg: &Config,
        machine: &dyn Machine,
        state: &[f64],
        torque: &[f64],
        h: f64,
    ) -> Result<Self, ConfigError> {
        let ports = Port::read(cfg, machine)?;
        if ports.is_empty() {
            return Ok(Self::default());
        }
        let motors = machine.motors().len();
        let (mut origins, mut still) = (vec![0.; motors], vec![0.; motors]);
        machine.motor_state(state, &mut origins, &mut still);
        still.fill(0.);
        let mut memory = Memory {
            holds: vec![Hold::default(); ports.len()],
            balances: vec![0.; ports.len()],
            origins,
            ..Memory::default()
        };
        for p in &ports {
            let start = memory.values.len();
            memory.values.resize(start + p.size(), 0.);
            p.initial(&mut memory.values[start..], motors)?;
        }
        let mut out = Self { ports, memory };
        let at = out.memory.origins.clone();
        out.rebase(&at, &still);
        // What no step would resolve is refused before the run; a rate that grows in the run is caught there.
        out.cuts(&at, &still, 0., h, &mobility(machine, state, torque)).map_err(|o| o.error())?;
        Ok(out)
    }

    /// The motor of each attachment with `damage`, its wear depth, m, and damage index so far, and their limits.
    pub(crate) fn worn(&self) -> Vec<Worn> {
        let mut out = Vec::new();
        let mut start = 0;
        for p in &self.ports {
            let s = &self.memory.values[start..];
            if let Some(d) = &p.effects.damage {
                out.push((p.motor, [s[WEAR], s[DAMAGE]], [d.max_wear_m, d.max_damage]));
            }
            start += p.size();
        }
        out
    }

    pub fn compatible(&self, other: &Self) -> bool {
        self.ports == other.ports
    }
    pub fn empty(&self) -> bool {
        self.ports.is_empty()
    }
    pub fn len(&self) -> usize {
        self.memory.values.len()
    }
    pub fn append(&self, joint: &mut Vec<f64>) {
        joint.extend_from_slice(&self.memory.values)
    }
    pub fn outside(&self) -> Option<Outside> {
        self.memory.outside
    }
    pub fn accepts(&self, m: &Memory) -> bool {
        m.values.len() == self.len()
            && m.origins.len() == self.memory.origins.len()
            && m.holds.len() == self.ports.len()
            && m.balances.len() == self.ports.len()
            && (m.outside.is_some()
                || m.origins.iter().chain(&m.balances).all(|x| x.is_finite()) && self.check(&m.values).is_none())
    }
    fn slices<'a>(&'a self, mut values: &'a [f64]) -> impl Iterator<Item = (&'a Port, &'a [f64])> {
        self.ports.iter().map(move |p| {
            let (s, rest) = values.split_at(p.size());
            values = rest;
            (p, s)
        })
    }
    /// The shaft of attachment `i` as the motors have it.
    fn drive<'a>(&self, i: usize, angle: &'a [f64], speed: &'a [f64], time: f64) -> Drive<'a> {
        Drive { angle, speed, origin: self.memory.origins[self.ports[i].motor], time, hold: self.memory.holds[i] }
    }
    pub fn work(&self) -> f64 {
        self.slices(&self.memory.values).map(|(_, s)| s[WORK]).sum()
    }
    fn check(&self, values: &[f64]) -> Option<Outside> {
        self.slices(values).enumerate().find_map(|(i, (p, s))| p.outside(i, s))
    }
    // Also check intermediate RK evaluations. A temporarily collapsed
    // chamber, for example, must not look valid after a pressure rebound.
    pub fn observe(&mut self, values: &[f64]) {
        if self.memory.outside.is_none() {
            self.memory.outside = self.check(values);
        }
    }
    /// Takes the step's end, `time` with the motors at `angle` and `speed`, and closes each ledger on it.
    pub fn accept(&mut self, values: &[f64], angle: &[f64], speed: &[f64], time: f64) {
        self.observe(values);
        let n = self.len();
        self.memory.values.copy_from_slice(&values[..n]);
        if self.memory.outside.is_none() {
            let over = |(i, (p, s)): (usize, (&Port, &[f64]))| {
                let drive = self.drive(i, angle, speed, time);
                // Only energy from nowhere: what a coarse step swallows of a ringing part is a loss, not a run away.
                let made = self.memory.balances[i] - p.balance(s, &drive);
                let through = [WORK, GIVEN, OUTPUT].iter().chain(&HEAT).map(|&k| s[k].abs()).sum::<f64>();
                let most = LEDGER * (through + p.stored(s, &drive)) + LEDGER_FLOOR_J;
                (!(made <= most)).then(|| Outside::new(What::Energy, Some(i), made, [f64::NAN, most]))
            };
            let found = self.slices(&self.memory.values).enumerate().find_map(over);
            self.memory.outside = found;
        }
    }
    /// Starts each ledger anew where the states are now.
    fn rebase(&mut self, angle: &[f64], speed: &[f64]) {
        let balance = |(i, (p, s)): (usize, (&Port, &[f64]))| p.balance(s, &self.drive(i, angle, speed, 0.));
        self.memory.balances = self.slices(&self.memory.values).enumerate().map(balance).collect();
    }

    /// The attachments with a heat balance, each with the place of its states.
    fn warmed(&self) -> impl Iterator<Item = (&Thermal, usize)> {
        let mut at = 0;
        self.ports.iter().filter_map(move |p| {
            let start = at;
            at += p.size();
            Some((p.effects.thermal.as_ref()?, start))
        })
    }

    /// The contact's and the support's rise above the ambient temperature, K, of every attachment with a heat balance.
    pub fn rises(&self) -> Vec<f64> {
        self.warmed().flat_map(|(p, at)| [CONTACT, SUPPORT].map(|k| self.memory.values[at + k] - p.ambient_k)).collect()
    }

    /// The rises that a pass of `duration`, which began at `start` and ended at those now, would end at if it began
    /// there: it ends at Phi start + g, Phi the nodes' own cooling over the pass and g what the losses gave, so the pass
    /// that repeats is at (I - Phi)^-1 g. Infinite where nothing carries the heat away.
    pub fn settled(&self, start: &[f64], duration: f64) -> Vec<f64> {
        let now = self.rises();
        let pass = |((p, _), (from, to)): ((&Thermal, usize), (&[f64], &[f64]))| {
            let [[a, b], [c, d]] = p.cooling(duration);
            let g = [to[0] - a * from[0] - b * from[1], to[1] - c * from[0] - d * from[1]];
            let whole = (1. - a) * (1. - d) - b * c;
            if p.convection_w_k == 0. {
                return [f64::INFINITY; 2];
            }
            [((1. - d) * g[0] + b * g[1]) / whole, (c * g[0] + (1. - a) * g[1]) / whole]
        };
        self.warmed().zip(start.chunks(2).zip(now.chunks(2))).flat_map(pass).collect()
    }

    /// Puts them at `rises` with the shafts at `angle` and `speed`.
    pub fn warm(&mut self, rises: &[f64], angle: &[f64], speed: &[f64]) {
        let places: Vec<(f64, usize)> = self.warmed().map(|(p, at)| (p.ambient_k, at)).collect();
        for ((ambient, at), rise) in places.into_iter().zip(rises.chunks(2)) {
            self.memory.values[at + CONTACT] = ambient + rise[0];
            self.memory.values[at + SUPPORT] = ambient + rise[1];
        }
        // What the springs hold changes with their stiffness: the ledgers start anew.
        self.rebase(angle, speed);
    }

    /// Into how many parts a sub-step of `h` has to be cut for the coming base step.
    fn cuts(&self, angle: &[f64], speed: &[f64], time: f64, h: f64, mobility: &[f64]) -> Result<u32, Outside> {
        let mut most = 1.;
        for (i, (p, s)) in self.slices(&self.memory.values).enumerate() {
            let parts = p.fastest(s, &self.drive(i, angle, speed, time), h, mobility) * h / RATE_STEP;
            if !(parts <= f64::from(MOST_CUTS)) {
                return Err(Outside::new(What::Step, Some(i), parts.ceil(), [1., f64::from(MOST_CUTS)]));
            }
            most = parts.max(most);
        }
        Ok(most.ceil() as u32)
    }

    /// Before a base step from `time` with the machine at `state`: the grips that open or close in it, the parts each
    /// sub-step of `h` is cut into, and the states that relax, by their place in the attachments' (`Rk4::step_relaxing`).
    pub fn begin(
        &mut self,
        machine: &dyn Machine,
        state: &[f64],
        torque: &[f64],
        [time, dt, h]: [f64; 3],
        relaxing: &mut Vec<Relaxing>,
    ) -> u32 {
        relaxing.clear();
        self.grips(time, dt);
        let (mut angle, mut speed) = (vec![0.; torque.len()], vec![0.; torque.len()]);
        machine.motor_state(state, &mut angle, &mut speed);
        let mut at = 0;
        for (i, (p, s)) in self.slices(&self.memory.values).enumerate() {
            p.relaxing(s, &self.drive(i, &angle, &speed, time), dt, |entry, rate| {
                if rate > 0. && rate.is_finite() {
                    relaxing.push(Relaxing { entry: at + entry, rate });
                }
            });
            at += p.size();
        }
        match self.cuts(&angle, &speed, time, h, &mobility(machine, state, torque)) {
            Ok(parts) => parts,
            Err(why) => {
                self.memory.outside.get_or_insert(why);
                1
            }
        }
    }

    pub fn rates(
        &self,
        values: &[f64],
        rates: &mut [f64],
        angle: &[f64],
        speed: &[f64],
        time: f64,
        torque: &mut [f64],
    ) {
        let mut at = 0;
        for (i, (p, s)) in self.slices(values).enumerate() {
            let next = at + p.size();
            let d = &mut rates[at..next];
            d.fill(0.);
            p.stage(s, d, self.drive(i, angle, speed, time), torque);
            at = next;
        }
    }
    pub fn react(&self, angle: &[f64], speed: &[f64], time: f64, torque: &mut [f64]) {
        let mut rates = vec![0.; self.len()];
        self.rates(&self.memory.values, &mut rates, angle, speed, time, torque);
    }

    /// A pass of the cycle or a path begins at `time`: every grip's times count from here. `on`: the cycle runs on from
    /// the pass before, which a grip still to close there has missed.
    pub fn pass_begins(&mut self, time: f64, on: bool) {
        for (i, (p, hold)) in self.ports.iter().zip(&mut self.memory.holds).enumerate() {
            let Some(g) = &p.effects.grip else { continue };
            if on
                && let (Some([close, _]), Some(begun)) = (hold.now, self.memory.pass)
                && close > time
                && begun < time
            {
                let missed = Outside::new(What::Grip, Some(i), g.close_s, [0., time - begun]);
                self.memory.outside.get_or_insert(missed);
            }
            let next = Some([time + g.close_s, time + g.release_s]);
            match &mut hold.now {
                Some([close, open]) if *close <= time && time < *open => {
                    if !g.carry_over {
                        *open = open.min(time + g.ramp_s);
                    }
                    hold.next = next;
                }
                now => (*now, hold.next) = (next, None),
            }
        }
        (self.memory.pass, self.memory.stopped) = (Some(time), false);
    }

    /// A stop is commanded: the pass does not come to its end.
    pub fn pass_stops(&mut self) {
        self.memory.stopped = true;
    }

    /// The path or the cycle has run to its end at `time`: a grip opens, or holds on as its config says. One that was
    /// stopped before (`pass_stops`, or a drive that `tripped`) keeps what it has.
    pub fn pass_ends(&mut self, time: f64, tripped: bool) {
        let Some(begun) = self.memory.pass.take() else { return };
        let halted = tripped || self.memory.stopped;
        for (i, (p, hold)) in self.ports.iter().zip(&mut self.memory.holds).enumerate() {
            let Some(g) = &p.effects.grip else { continue };
            hold.next = None;
            let Some([close, open]) = &mut hold.now else { continue };
            if *close > time {
                if !halted {
                    let missed = Outside::new(What::Grip, Some(i), g.close_s, [0., time - begun]);
                    self.memory.outside.get_or_insert(missed);
                }
                hold.now = None;
            } else if !halted && !g.carry_over {
                *open = open.min(time + g.ramp_s);
            }
        }
    }

    /// The grips over the base step from `time`. Between passes a gripper's clock stands still, but one that is opening
    /// opens. A part comes into the gripper at rest where that is, and goes out of the ledger with the speed it has.
    fn grips(&mut self, time: f64, dt: f64) {
        let mut at = 0;
        for (p, hold) in self.ports.iter().zip(&mut self.memory.holds) {
            let s = &mut self.memory.values[at..at + p.size()];
            at += p.size();
            let Some(g) = &p.effects.grip else { continue };
            if hold.now.is_some_and(|[_, open]| open <= time) {
                s[GIVEN] -= 0.5 * (g.mass_kg * s[OBJECT_RATE].powi(2) + g.stiffness_n_m * s[GRASP].powi(2));
                (s[OBJECT_RATE], s[GRASP], hold.has) = (0., 0., false);
                // Closed for the next as soon as it is open, where there is time left to.
                hold.now = hold.next.take().map(|[close, open]| [close.max(time), open]);
                hold.now = hold.now.filter(|[close, open]| open - close >= 2. * g.ramp_s);
            }
            if self.memory.pass.is_none()
                && let Some(now) = hold.now.as_mut().filter(|[_, open]| time < open - g.ramp_s)
            {
                *now = now.map(|t| t + dt);
            }
            if !hold.has && hold.now.is_some_and(|[close, _]| close < time + dt) {
                (s[OBJECT], s[OBJECT_RATE], s[GRASP], hold.has) = (s[X], 0., 0., true);
            }
        }
    }

    // A single traversal defines both the signal schema and sample order.
    pub fn channels(&self, instant: Option<(&[f64], &[f64], f64)>, mut emit: impl FnMut(usize, &str, &str, &str, f64)) {
        let motors = self.memory.origins.len();
        for (i, (p, s)) in self.slices(&self.memory.values).enumerate() {
            let e = &p.effects;
            for (j, (name, unit)) in CHANNELS.iter().enumerate() {
                let present = match j {
                    BRISTLE | FRICTION => e.friction.is_some(),
                    HYST => e.mesh.is_some(),
                    BOW | BOW_RATE => e.belt.is_some(),
                    CONTACT | SUPPORT => e.thermal.is_some(),
                    CURRENT | COPPER | BRUSH | EDDY | OUTPUT => e.generator.is_some(),
                    PRESSURE => e.cylinder.is_some(),
                    OBJECT | OBJECT_RATE | GRASP | SLIP => e.grip.is_some(),
                    IMPACT => e.stops.is_some(),
                    GIVEN => e.cylinder.is_some() || e.grip.is_some(),
                    WEAR | DAMAGE => e.damage.is_some(),
                    BEARING => e.bearing.is_some(),
                    _ => true,
                };
                if present {
                    emit(i, name, name, unit, s[j])
                }
            }
            let ([force, tension], stored) = instant.map_or(([0.; 2], 0.), |(angle, speed, time)| {
                let drive = self.drive(i, angle, speed, time);
                let forces = p.stage(s, &mut vec![0.; s.len()], drive, &mut vec![0.; motors]);
                (forces, p.stored(s, &drive))
            });
            emit(i, "force", "force", "N", force);
            emit(i, "stored", "stored", "J", stored);
            if e.belt.is_some() {
                emit(i, "tension", "tension", "N", tension)
            }
            if e.grip.is_some() {
                emit(i, "slip", "slip", "m", s[X] - s[OBJECT] - s[GRASP])
            }
            for (m, mode) in s[MODES..].as_chunks::<2>().0.iter().enumerate() {
                emit(i, &format!("mode_{m}"), "mode", "m", mode[0]);
                emit(i, &format!("rate_{m}"), "rate", "m/s", mode[1]);
            }
            emit(i, "valid", "valid", "", f64::from(u8::from(self.outside().is_none())));
        }
    }
    pub fn signals(&self, out: &mut Vec<SignalInfo>) {
        self.channels(None, |i, id, name, unit, _| {
            out.push(SignalInfo::new(
                format!("coupling.{i}.{id}"),
                "group-coupling",
                &format!("coupled-{}", name.replace('_', "-")),
                unit,
            ))
        });
    }
}

/// Each motor's acceleration per torque on it with the machine at `state`, 1/(kg m²) or 1/kg: what an attachment's spring
/// swings the shaft with.
fn mobility(machine: &dyn Machine, state: &[f64], torque: &[f64]) -> Vec<f64> {
    const PUSH: f64 = 1.0;
    let motors = torque.len();
    let (mut angle, mut speed, mut faster) = (vec![0.; motors], vec![0.; motors], vec![0.; motors]);
    let (mut still, mut pushed) = (vec![0.; state.len()], vec![0.; state.len()]);
    machine.motor_state(state, &mut angle, &mut speed);
    machine.derivatives(state, torque, &mut still);
    let mut torque = torque.to_vec();
    (0..motors)
        .map(|k| {
            torque[k] += PUSH;
            machine.derivatives(state, &torque, &mut pushed);
            torque[k] -= PUSH;
            let moved: Vec<f64> = state.iter().zip(pushed.iter().zip(&still)).map(|(s, (p, r))| s + (p - r)).collect();
            machine.motor_state(&moved, &mut angle, &mut faster);
            ((faster[k] - speed[k]) / PUSH).abs()
        })
        .collect()
}

#[cfg(test)]
mod tests;
