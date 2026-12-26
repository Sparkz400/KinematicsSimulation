//! Additional loads on the motor ports. All coordinates here are SI.
//! The drive does work on the network at every RK stage. It sees the
//! opposite force, including in coast-down. Only the accepted state is
//! committed. The network boundary is the shaft, so a separate work integral
//! closes the plant ledger even for an externally powered attachment.
use serde::Deserialize;
use sim_core::{Config, ConfigError, Machine, SignalInfo};
use std::f64::consts::{PI, TAU};

// One independent switch per element. A missing element is disconnected.
// Each connected element must supply all parameters, even the zero ones.
macro_rules! element {
    ($name:ident { $($field:ident : $kind:ident),+ }) => {
        #[derive(Debug,Clone,PartialEq,Deserialize)]
        #[serde(deny_unknown_fields)]
        struct $name { enabled: bool, $($field: f64),+ }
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
    external_n: signed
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
    pitch_m: pos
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
const MODES: usize = 22;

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
];

fn bad(name: &str) -> ConfigError {
    ConfigError::Invalid(format!("coupling.{name}"))
}

impl Port {
    fn size(&self) -> usize {
        MODES + 2 * self.effects.modes.len()
    }

    fn prepare(&mut self, machine: &dyn Machine, h: f64) -> Result<(), ConfigError> {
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
        if e.damage.is_some() && e.mesh.is_none() {
            return Err(bad("damage.mesh"));
        }
        let mut fastest = (self.stiffness_n_m / self.mass_kg).sqrt().max(self.damping_ns_m / self.mass_kg);
        if let Some(p) = &e.friction {
            fastest = fastest.max((p.bristle_n_m / self.mass_kg).sqrt()).max(p.viscous_ns_m / self.mass_kg);
        }
        if let Some(p) = &e.belt {
            let curvature = PI.powi(2) / (2. * p.length_m);
            let tangent = curvature * (p.pretension_n + 1.5 * curvature * p.stiffness_n_m * p.bow_m.powi(2));
            fastest = fastest
                .max((tangent / p.modal_mass_kg).sqrt())
                .max(p.damping_ns_m / p.modal_mass_kg)
                .max(((self.stiffness_n_m + 2. * p.stiffness_n_m) / self.mass_kg).sqrt());
        }
        for m in &e.modes {
            let k = m.stiffness();
            if k <= 0. {
                return Err(bad("modes"));
            }
            fastest = fastest
                .max((k * (1. / m.mass_kg + m.participation.powi(2) / self.mass_kg)).sqrt())
                .max(m.damping_ns_m / m.mass_kg);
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
        if let Some(p) = &e.thermal {
            if !(p.min_k..=p.max_k).contains(&p.initial_k)
                || !(p.min_k..=p.max_k).contains(&p.ambient_k)
                || [p.min_k, p.max_k]
                    .iter()
                    .any(|&t| p.scale(t, p.stiffness_per_k) <= 0. || p.scale(t, p.resistance_per_k) <= 0.)
            {
                return Err(bad("thermal"));
            }
            fastest = fastest.max(p.link_w_k / p.contact_j_k + (p.link_w_k + p.convection_w_k) / p.support_j_k);
        }
        if let Some(p) = &e.generator {
            fastest = fastest.max((p.resistance_ohm + p.load_ohm + p.brush_v / p.transition_a) / p.inductance_h);
        }
        if let Some(p) = &e.cylinder {
            if (p.bulk_pa == 0.) == (p.polytropic == 0.) {
                return Err(bad("cylinder"));
            }
            let b = p.bulk_pa + p.polytropic * p.initial_pa;
            fastest = fastest
                .max(b * p.conductance_m3_s_pa / p.volume_m3)
                .max(p.area_m2 * (b / p.volume_m3 / self.mass_kg).sqrt());
        }
        if let Some(p) = &e.grip {
            if p.release_s - p.close_s < 2. * p.ramp_s {
                return Err(bad("grip"));
            }
            fastest = fastest.max((p.stiffness_n_m * (1. / self.mass_kg + 1. / p.mass_kg)).sqrt()).max(1. / p.ramp_s);
        }
        if e.stops.as_ref().is_some_and(|p| p.lower_m >= p.upper_m) {
            return Err(bad("stops"));
        }
        // Conservative accuracy screen, not a proof of nonlinear stability.
        if fastest * h > 0.5 {
            return Err(ConfigError::Invalid("sim.substeps".into()));
        }
        Ok(())
    }

    fn initial(&self, s: &mut [f64]) {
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
}

// A continuous presliding displacement. At fixed velocity the steady
// bristle force is the Stribeck force. Loss excludes stored spring energy.
impl Friction {
    fn slide(&self, z: f64, v: f64) -> (f64, f64, f64) {
        let limit = self.sliding_n + (self.static_n - self.sliding_n) * (-(v / self.transition_m_s).powi(2)).exp();
        let elastic = self.bristle_n_m * z;
        let slip = v.abs() * elastic / limit;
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

impl Port {
    /// Returns the force across the mesh and tension in the first span.
    fn stage(&self, s: &[f64], d: &mut [f64], drive: Drive<'_>, torque: &mut [f64]) -> [f64; 2] {
        let e = &self.effects;
        let k = self.motor;
        let u = self.radius_m * (drive.angle[k] - drive.origin);
        let mut jac = self.radius_m;
        let mut input = u;
        if let Some(p) = &e.alignment {
            let wave = TAU / p.pitch_m;
            let (sin, cos) = (wave * u).sin_cos();
            input = u * p.angle_rad.cos() + p.offset_m + p.eccentricity_m * sin;
            jac *= p.angle_rad.cos() + wave * p.eccentricity_m * cos;
        }
        let (x, v) = (s[X], s[V]);
        d[X] = v;
        let rate = jac * drive.speed[k] - v;
        let relative = input - x;
        let mut delta = relative;
        let mut stiffness = self.stiffness_n_m;
        let mut resistance = 1.;
        if let Some(p) = &e.thermal {
            let t = s[CONTACT].clamp(p.min_k, p.max_k);
            stiffness *= p.scale(t, p.stiffness_per_k);
            resistance = p.scale(t, p.resistance_per_k);
        }
        let mut gradient = 0.;
        let mut hysteresis = 0.;
        let mut backlash = false;
        if let Some(p) = &e.mesh {
            let half_gap = p.backlash_m / 2. + s[WEAR].max(0.);
            backlash = half_gap > 0.;
            delta = relative - relative.clamp(-half_gap, half_gap);
            let wave = TAU / p.pitch_m;
            let (sin, cos) = (wave * input + p.phase_rad).sin_cos();
            // Derivative of k(input) delta²/2 at fixed extension.
            gradient = -0.5 * delta * delta * stiffness * p.ripple * wave * sin;
            stiffness *= 1. + p.ripple * cos;
            if !backlash || delta != 0. {
                d[HYST] = (rate - rate.abs() * s[HYST]) / p.reversal_m;
                hysteresis = p.hysteresis_n * s[HYST];
            }
        }
        let mut force = stiffness * delta + self.damping_ns_m * rate + hysteresis;
        if backlash {
            // No tension on a separated tooth flank.
            force = if delta > 0. {
                force.max(0.)
            } else if delta < 0. {
                force.min(0.)
            } else {
                0.
            };
        }
        let mut tension = 0.;
        if let Some(p) = &e.belt {
            // Sine first mode. Extra arc length is integral (dy/dx)^2/2.
            let slope = PI.powi(2) / (4. * p.length_m);
            let (y, w) = (s[BOW], s[BOW_RATE]);
            tension = (p.pretension_n + p.stiffness_n_m * (relative + slope * y * y)).max(0.);
            let returning = (p.pretension_n - p.stiffness_n_m * relative).max(0.);
            force += tension - returning;
            d[BOW] = w;
            d[BOW_RATE] = (-2. * slope * y * tension - p.damping_ns_m * w) / p.modal_mass_kg;
        }
        let reaction = -jac * (force + gradient);
        torque[k] += reaction;
        d[WORK] = -reaction * drive.speed[k];
        let mut net = force;
        for (i, p) in e.modes.iter().enumerate() {
            let j = MODES + 2 * i;
            let spring =
                p.stiffness() * (p.participation * x - s[j]) + p.damping_ns_m * (p.participation * v - s[j + 1]);
            d[j] = s[j + 1];
            d[j + 1] = spring / p.mass_kg;
            net -= p.participation * spring;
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
        if let Some(p) = &e.thermal {
            let conducted = p.link_w_k * (s[CONTACT] - s[SUPPORT]);
            let heat = d[FRICTION] + d[BEARING] + d[COPPER] + d[BRUSH] + d[EDDY];
            d[CONTACT] = (heat - conducted) / p.contact_j_k;
            d[SUPPORT] = (conducted - p.convection_w_k * (s[SUPPORT] - p.ambient_k)) / p.support_j_k;
        }
        if let Some(p) = &e.cylinder {
            let (f, dp) = p.rates(s[PRESSURE], x, v);
            net += f;
            d[PRESSURE] = dp;
        }
        if let Some(p) = &e.grip {
            let share = ((drive.time - p.close_s).min(p.release_s - drive.time) / p.ramp_s).clamp(0., 1.);
            let speed = v - s[OBJECT_RATE];
            let limit = p.normal_n * p.friction;
            let spring = p.stiffness_n_m * s[GRASP];
            d[GRASP] = share * (speed - speed.abs() * spring / limit) - (1. - share) * s[GRASP] / p.ramp_s;
            let held = share * spring;
            net -= held;
            d[OBJECT] = s[OBJECT_RATE];
            d[OBJECT_RATE] = (held + p.external_n) / p.mass_kg;
        }
        if let Some(p) = &e.stops {
            net += p.force(x, v)
        }
        if let Some(p) = &e.damage {
            // Archard depth and linear damage for one repeated contact
            // per pitch, with the instantaneous load held over that fraction.
            let sliding = rate.abs();
            d[WEAR] = p.archard * force.abs() * sliding / (p.hardness_pa * p.area_m2);
            d[DAMAGE] = (force.abs() / p.reference_n).powf(p.exponent) * jac.abs() * drive.speed[k].abs()
                / (p.pitch_m * p.cycles);
        }
        d[V] = net / self.mass_kg;
        [force, tension]
    }

    fn valid(&self, s: &[f64]) -> bool {
        let e = &self.effects;
        s.iter().all(|x| x.is_finite())
            && e.thermal
                .as_ref()
                .is_none_or(|p| [s[CONTACT], s[SUPPORT]].iter().all(|x| (p.min_k..=p.max_k).contains(x)))
            && e.cylinder.as_ref().is_none_or(|p| s[PRESSURE] > 0. && p.volume_m3 + p.area_m2 * s[X] > 0.)
            && e.damage.as_ref().is_none_or(|_| s[DAMAGE] < 1. && s[WEAR] >= 0.)
    }
}

struct Drive<'a> {
    angle: &'a [f64],
    speed: &'a [f64],
    origin: f64,
    time: f64,
}

#[derive(Clone, Default, serde::Serialize, Deserialize)]
pub(crate) struct Memory {
    values: Vec<f64>,
    origins: Vec<f64>,
    invalid: bool,
}

#[derive(Default)]
pub(crate) struct Network {
    ports: Vec<Port>,
    pub memory: Memory,
}

impl Network {
    pub fn new(cfg: &Config, machine: &dyn Machine, state: &[f64], h: f64) -> Result<Self, ConfigError> {
        let Ok(raw) = cfg.get("coupling") else { return Ok(Self::default()) };
        let mut ports: Vec<Port> =
            raw.clone().try_into().map_err(|e: toml::de::Error| ConfigError::Invalid(format!("coupling: {e}")))?;
        if ports.is_empty() || ports.len() > 64 {
            return Err(bad("ports"));
        }
        let mut memory = Memory::default();
        let mut speed = vec![0.; machine.motors().len()];
        memory.origins.resize(speed.len(), 0.);
        machine.motor_state(state, &mut memory.origins, &mut speed);
        for p in &mut ports {
            p.prepare(machine, h)?;
            let start = memory.values.len();
            memory.values.resize(start + p.size(), 0.);
            p.initial(&mut memory.values[start..]);
        }
        Ok(Self { ports, memory })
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
    pub fn valid(&self) -> bool {
        !self.memory.invalid
    }
    pub fn accepts(&self, m: &Memory) -> bool {
        m.values.len() == self.len()
            && m.origins.len() == self.memory.origins.len()
            && m.origins.iter().chain(&m.values).all(|x| x.is_finite())
            && (m.invalid || self.slices(&m.values).all(|(p, s)| p.valid(s)))
    }
    fn slices<'a>(&'a self, mut values: &'a [f64]) -> impl Iterator<Item = (&'a Port, &'a [f64])> {
        self.ports.iter().map(move |p| {
            let (s, rest) = values.split_at(p.size());
            values = rest;
            (p, s)
        })
    }
    pub fn work(&self) -> f64 {
        self.slices(&self.memory.values).map(|(_, s)| s[WORK]).sum()
    }
    // Also check intermediate RK evaluations. A temporarily collapsed
    // chamber, for example, must not look valid after a pressure rebound.
    pub fn observe(&mut self, values: &[f64]) {
        let invalid = !self.slices(values).all(|(p, s)| p.valid(s));
        self.memory.invalid |= invalid;
    }
    pub fn accept(&mut self, values: &[f64]) {
        self.observe(values);
        let n = self.len();
        self.memory.values.copy_from_slice(&values[..n]);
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
        for (p, s) in self.slices(values) {
            let next = at + p.size();
            let d = &mut rates[at..next];
            d.fill(0.);
            p.stage(s, d, Drive { angle, speed, origin: self.memory.origins[p.motor], time }, torque);
            at = next;
        }
    }
    pub fn react(&self, angle: &[f64], speed: &[f64], time: f64, torque: &mut [f64]) {
        let mut rates = vec![0.; self.len()];
        self.rates(&self.memory.values, &mut rates, angle, speed, time, torque);
    }
    // A single traversal defines both the signal schema and sample order.
    pub fn channels(&self, instant: Option<(&[f64], &[f64], f64)>, mut emit: impl FnMut(usize, &str, &str, &str, f64)) {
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
                    OBJECT | OBJECT_RATE | GRASP => e.grip.is_some(),
                    WEAR | DAMAGE => e.damage.is_some(),
                    BEARING => e.bearing.is_some(),
                    _ => true,
                };
                if present {
                    emit(i, name, name, unit, s[j])
                }
            }
            let [force, tension] = instant.map_or([0.; 2], |(angle, speed, time)| {
                p.stage(
                    s,
                    &mut vec![0.; s.len()],
                    Drive { angle, speed, origin: self.memory.origins[p.motor], time },
                    &mut vec![0.; angle.len()],
                )
            });
            emit(i, "force", "force", "N", force);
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
            emit(i, "valid", "valid", "", f64::from(u8::from(self.valid())));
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

#[cfg(test)]
mod tests;
