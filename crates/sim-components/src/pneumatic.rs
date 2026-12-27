//! Pneumatic cylinders beside the servo axes: a double-acting cylinder moved by a directional valve, not by a drive.
//! `attach` puts the cylinders of a config on any machine; each brings states of its own after the machine's, its
//! signals (`cylinder.<id>.*`) and its checks (`cushion-energy`, `load-factor`). The cycle commands it by its valve
//! (a segment's `valves`) and waits for its end-position sensors (a segment's `wait`), see `control`.
//!
//! The model (docs/model-reference.md, "Pneumatic cylinder"):
//!
//! - Two chambers, cap side (1, area A1 = pi D^2 / 4) and rod side (2, A2 = A1 - pi d^2 / 4), each a control volume of
//!   an ideal gas (R = 287.058 J/(kg K), kappa = 1.4) with its mass m and internal energy U as states:
//!   V1 = V01 + A1 x, V2 = V02 + A2 (s - x), p = (kappa - 1) U / V, T = p V / (m R),
//!   dm/dt = mdot, dU/dt = h_in mdot + Q - p dV/dt, h = cp T of the gas that flows (the port's going in, the chamber's
//!   going out), Q = alpha A (T_wall - T) (`heat_transfer_w_k`). alpha A = 0 is adiabatic; alpha A large against
//!   m cv / (the process's time) is isothermal: the two limits.
//! - Every flow path an ISO 6358 element of sonic conductance C and critical pressure ratio b: mdot = C p_up rho0
//!   sqrt(T0 / T_up) psi, psi = 1 at p_down / p_up <= b (choked), sqrt(1 - ((r - b) / (1 - b))^2) above; rho0 =
//!   1.185 kg/m3 and T0 = 293.15 K (ANR, ISO 8778). Elements in series (valve, tube, throttle) combine to
//!   C = (sum C_i^-3)^(-1/3) and 1 - b = C^2 sum (1 - b_i) / C_i^2: the second keeps the sum of the pressure drops at
//!   small drops, where the elliptic law is dp ~ mdot^2 (1 - b) / C^2 (`Flow::series`).
//! - A 5/2 valve (or a 5/3 with a closed centre) that switches `valve_switch_time_s` after its command; inflow through
//!   valve and tube (the throttles' and the cushions' check valves open), outflow also through the meter-out throttle
//!   of that chamber, or within the cushion length of its end through the cushion's bleed screw behind that throttle.
//! - The piston: (m + payload) dv/dt = p1 A1 - p2 A2 - p_atm (A1 - A2) - F_load - m g sin(incline) - F_seal + F_stop,
//!   the seal's friction a Stribeck curve whose Coulomb level rises with the chambers' mean gauge pressure, the end
//!   stops `mech::HardStop` (elastic bumpers).
//!
//! shortcut: the flow law's last 0.5 % before the pressures meet is a straight line through zero (`LINEAR`), not
//! the root: the root's slope is infinite there, which no fixed step integrates. ISO 6358-3 has a laminar region of
//! its own there; take it in if a test against measured data ever needs the last 0.5 % of a pressure.
//! The cylinder extends in the x-z plane at `incline_deg` above x, direction (cos, 0, sin), its moved mass in the masses of
//! the machine's body that carries it. At right angles to the linear axes that carry it that is all of it; along one, or on a
//! compliant base, the piston's momentum acts back on them and their acceleration on the piston (`servo::Ride`). On a
//! rotary axis it is refused (`along_carrying_axis`): it would turn the cylinder, whose incline is fixed.
//! `servo` has the proportional valve and the position loop that makes a cylinder a tool axis, `oil` the same cylinder with oil
//! in place of the air (`medium = "oil"`): hydraulics.

use crate::mech::HardStop;
use sim_core::{AxisInfo, BeltSection, FrictionContact, MotorInfo, ThermalPart};
use sim_core::{Config, ConfigError, Machine, RatingCheck, Scene, SignalInfo};

pub mod oil;
pub mod servo;
use oil::Oil;
use servo::{KEPT, Kept, RIDDEN, Ride, Servo, Spool};

/// Gas constant of air, J/(kg K), and its ratio of specific heats.
pub const R: f64 = 287.058;
pub const KAPPA: f64 = 1.4;
pub const CV: f64 = R / (KAPPA - 1.0);
pub const CP: f64 = KAPPA * CV;
/// ANR reference (ISO 8778, the reference of ISO 6358): density and temperature.
pub const RHO0: f64 = 1.185;
pub const T0: f64 = 293.15;
/// A catalogue's dm^3/(s bar) in m^3/(s Pa).
pub const DM3_S_BAR: f64 = 1e-3 / 1e5;
/// The flow law is a straight line over the last `LINEAR` of the pressure ratio before 1 (see the module's shortcut).
const LINEAR: f64 = 0.005;
/// The most an eigenvalue (rate, or angular frequency) times the integrator's sub-step may be: RK4 is stable to 2.78 on
/// the real axis and 2.83 on the imaginary one; 2 leaves room for what the estimates leave out.
const STABLE: f64 = 2.0;
const G: f64 = 9.80665;
/// States per cylinder: position, speed, mass and internal energy of the cap and the rod chamber, then running totals
/// for the balances: air drawn from the supply (kg), enthalpy from the supply and to the exhaust (J), heat from the
/// wall (J), work lost to seal friction and the stops' dampers (J); at last a proportional valve's spool and its speed.
pub const STATES: usize = 13;
const X: usize = 0;
const V: usize = 1;
const M1: usize = 2;
const U1: usize = 3;
const M2: usize = 4;
const U2: usize = 5;
pub const AIR: usize = 6;
pub const H_IN: usize = 7;
pub const H_OUT: usize = 8;
pub const HEAT: usize = 9;
pub const LOSS: usize = 10;
const SPOOL: usize = 11;
const SPOOL_SPEED: usize = 12;

/// The keys of a cylinder's table (`values` of a `[[machine.cylinder]]`), with placeholder values: what a machine
/// file's schema adds for each cylinder. docs/config-reference.md tells them.
pub const TABLE: &str = r#"
piston_diameter_m = 0.032
rod_diameter_m = 0.012
stroke_m = 0.1
moved_mass_kg = 0.5
payload_kg = 0.0
incline_deg = 0.0
dead_volume_cap_m3 = 5.0e-6
dead_volume_rod_m3 = 5.0e-6
supply_pressure_bar = 6.0
ambient_pressure_pa = 101325.0
ambient_temperature_k = 293.15
heat_transfer_w_k = 0.05
seal_leak_c_dm3_s_bar = 0.0
valve = "5/2"
valve_c_dm3_s_bar = 1.0
valve_b = 0.3
valve_switch_time_s = 0.015
tube_c_dm3_s_bar = 2.0
tube_b = 0.4
throttle_extend_c_dm3_s_bar = 0.3
throttle_retract_c_dm3_s_bar = 0.3
throttle_b = 0.3
cushion_length_m = 0.017
cushion_bleed_c_dm3_s_bar = 0.05
cushion_bleed_b = 0.3
stop_stiffness_n_m = 1.0e6
stop_damping_n_s_m = 500.0
friction_coulomb_n = 10.0
friction_coulomb_n_bar = 2.0
friction_stiction_ratio = 1.5
friction_stribeck_m_s = 0.01
friction_viscous_n_s_m = 20.0
friction_smoothing_m_s = 0.002
load_force_n = 0.0
sensor_band_m = 0.002
sensor_delay_s = 0.005
start = "retracted"
rated_cushion_energy_j = 0.4
load_factor_limit = 0.7
compressor_energy_kwh_m3 = 0.12
"#;

/// The effect switches a file with cylinders has beside the shared ones.
pub const EFFECTS: [&str; 3] = ["cylinder_friction", "cylinder_cushion", "cylinder_reaction"];

/// One ISO 6358 flow element: sonic conductance C, m^3/(s Pa) (ANR), and critical pressure ratio b.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flow {
    pub c: f64,
    pub b: f64,
}

/// The ISO 6358 flow function at the pressure ratio r = p_down / p_up (at most 1).
pub fn psi(r: f64, b: f64) -> f64 {
    let ellipse = |r: f64| (1.0 - ((r - b) / (1.0 - b)).powi(2)).max(0.0).sqrt();
    if r <= b {
        1.0
    } else if r < 1.0 - LINEAR {
        ellipse(r)
    } else {
        ellipse(1.0 - LINEAR) * (1.0 - r).max(0.0) / LINEAR
    }
}

impl Flow {
    pub fn new(c_dm3_s_bar: f64, b: f64) -> Self {
        Self { c: c_dm3_s_bar * DM3_S_BAR, b }
    }

    /// Elements one after the other (see the module's text).
    pub fn series(parts: &[Flow]) -> Flow {
        let c = parts.iter().map(|f| f.c.powi(-3)).sum::<f64>().powf(-1.0 / 3.0);
        let b = 1.0 - c * c * parts.iter().map(|f| (1.0 - f.b) / (f.c * f.c)).sum::<f64>();
        Flow { c, b: b.max(0.0) }
    }

    /// Mass flow from `p_up` at `t_up` down to `p_down`, kg/s; zero where `p_down` is not lower.
    pub fn mass_flow(&self, p_up: f64, t_up: f64, p_down: f64) -> f64 {
        if p_up <= p_down {
            return 0.0;
        }
        self.c * p_up * RHO0 * (T0 / t_up).sqrt() * psi(p_down / p_up, self.b)
    }

    /// The slope of the flow law's straight end, d psi / d r, for the stability estimate.
    fn end_slope(&self) -> f64 {
        psi(1.0 - LINEAR, self.b) / LINEAR
    }
}

/// The seal's friction: a Stribeck curve, smoothed through zero speed, whose levels rise with the pressure.
#[derive(Debug, Clone, Copy)]
struct Seal {
    coulomb: f64,
    per_pa: f64,
    stiction_ratio: f64,
    stribeck: f64,
    viscous: f64,
    smoothing: f64,
}

impl Seal {
    /// The force against the speed `v` with the chambers' mean gauge pressure `gauge`, N.
    fn force(&self, v: f64, gauge: f64) -> f64 {
        let level = self.coulomb + self.per_pa * gauge.max(0.0);
        let breakaway = level * (1.0 + (self.stiction_ratio - 1.0) * (-(v / self.stribeck).powi(2)).exp());
        breakaway * (v / self.smoothing).tanh() + self.viscous * v
    }
}

/// What the flows are at a state: into chamber 1 and 2 (kg/s), and the supply's and the exhaust's share.
#[derive(Debug, Clone, Copy, Default)]
pub struct Flows {
    pub into: [f64; 2],
    /// What they carry into each chamber, W.
    enthalpy: [f64; 2],
    pub supply: f64,
    pub supply_enthalpy: f64,
    pub exhaust: f64,
    pub exhaust_enthalpy: f64,
}

/// What a cylinder keeps from step to step outside the state: the valve, the sensors and what it measured on its
/// strokes. Numbers only, so that it is the machine's memory as it is (`to_vec`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Track {
    command: f64,
    spool: f64,
    /// The command the valve switches to and the time left until it does; below 0: none pending.
    pending: f64,
    pending_left: f64,
    sensor_time: [f64; 2],
    /// Since the spool last switched, s.
    since_switch: f64,
    arrived: f64,
    cushioned: f64,
    contact_time: f64,
    stroke_time: [f64; 2],
    impact_speed: f64,
    impact_energy: f64,
    end_speed: f64,
    bounce: f64,
    settling: f64,
    air_mark: f64,
    air_cycle: f64,
}

const TRACK: usize = 19;

impl Track {
    fn to_vec(self) -> [f64; TRACK] {
        let t = self;
        [
            t.command,
            t.spool,
            t.pending,
            t.pending_left,
            t.sensor_time[0],
            t.sensor_time[1],
            t.since_switch,
            t.arrived,
            t.cushioned,
            t.contact_time,
            t.stroke_time[0],
            t.stroke_time[1],
            t.impact_speed,
            t.impact_energy,
            t.end_speed,
            t.bounce,
            t.settling,
            t.air_mark,
            t.air_cycle,
        ]
    }
    fn from_slice(m: &[f64]) -> Self {
        Self {
            command: m[0],
            spool: m[1],
            pending: m[2],
            pending_left: m[3],
            sensor_time: [m[4], m[5]],
            since_switch: m[6],
            arrived: m[7],
            cushioned: m[8],
            contact_time: m[9],
            stroke_time: [m[10], m[11]],
            impact_speed: m[12],
            impact_energy: m[13],
            end_speed: m[14],
            bounce: m[15],
            settling: m[16],
            air_mark: m[17],
            air_cycle: m[18],
        }
    }
}

/// A double-acting cylinder with its valve, throttles and cushions (see the module's text).
#[derive(Debug, Clone)]
pub struct Cylinder {
    pub id: String,
    pub key: String,
    pub a1: f64,
    pub a2: f64,
    pub stroke: f64,
    pub mass: f64,
    pub payload: f64,
    payload_share: f64,
    /// Gravity's component against +x per kg, m/s^2 (g sin incline, 0 with effects.gravity off).
    pub gravity: f64,
    incline: f64,
    pub dead: [f64; 2],
    /// Supply and ambient pressure (absolute), Pa; ambient (and supply, and wall) temperature, K.
    pub supply: f64,
    pub ambient: f64,
    pub temperature: f64,
    pub heat_transfer: f64,
    /// The piston seal's leak from the chamber of higher pressure to the other, kg/(s Pa): a laminar path, `seal_leak_c_dm3_s_bar`
    /// as a conductance at ANR density. 0 for a tight seal.
    leak: f64,
    pub closed_centre: bool,
    pub switch_time: f64,
    /// Into a chamber: valve and tube. Out of chamber 1 and 2: valve, tube and that chamber's throttle; and within
    /// the cushion: valve, tube and the bleed.
    pub inflow: Flow,
    pub outflow: [Flow; 2],
    pub bleed: [Flow; 2],
    /// Cushion length, m; 0 with effects.cylinder_cushion off.
    pub cushion: f64,
    stops: HardStop,
    seal: Option<Seal>,
    pub load: f64,
    sensor_band: f64,
    sensor_delay: f64,
    start_extended: bool,
    rated_cushion_energy: f64,
    load_factor_limit: f64,
    /// Its config table (for the keys behind its checks' limits).
    path: String,
    compressor_j_per_kg: f64,
    /// A proportional valve in place of the one that switches, and the position loop on it.
    spool: Option<Spool>,
    servo: Option<Servo>,
    /// Oil in the chambers in place of air, and its power unit.
    oil: Option<Oil>,
    ride: Ride,
    track: Track,
    /// The valve's spool sticks (`valve.<id>/stuck`).
    stuck: bool,
}

/// The cylinder's signals, after `cylinder.<id>.`, with their quantity keys (`quantity-cylinder-<name>`) and units.
pub const SIGNALS: [(&str, &str); 21] = [
    ("position", "m"),
    ("velocity", "m/s"),
    ("pressure_cap", "Pa"),
    ("pressure_rod", "Pa"),
    ("temperature_cap", "K"),
    ("temperature_rod", "K"),
    ("spool", ""),
    ("sensor_retracted", ""),
    ("sensor_extended", ""),
    ("supply_flow", "l/min"),
    ("air", "l"),
    ("air_cycle", "l"),
    ("compressor_energy", "J"),
    ("stroke_time_extend", "s"),
    ("stroke_time_retract", "s"),
    ("impact_speed", "m/s"),
    ("impact_energy", "J"),
    ("end_speed", "m/s"),
    ("bounce", "m"),
    ("settling_time", "s"),
    ("load_factor", ""),
];

fn text<'a>(cfg: &'a Config, path: &str) -> Result<&'a str, ConfigError> {
    cfg.get(path)?.as_str().ok_or_else(|| ConfigError::Type(path.into()))
}

impl Cylinder {
    /// The cylinder `id` from its table at `path`, integrated in sub-steps of `h` seconds: refused where that step
    /// would not be stable (`error-cylinder-unstable`).
    pub fn from_config(cfg: &Config, id: &str, key: &str, path: &str, h: f64) -> Result<Self, ConfigError> {
        let at = |k: &str| format!("{path}.{k}");
        let pos = |k: &str| cfg.positive(&at(k));
        let nonneg = |k: &str| cfg.non_negative(&at(k));
        let hydraulic = match cfg.get(&at("medium")) {
            Err(_) => false,
            Ok(_) => match text(cfg, &at("medium"))? {
                "air" => false,
                "oil" => true,
                _ => return Err(ConfigError::Invalid(at("medium"))),
            },
        };
        // What an oil cylinder's table does not have: its flows are `oil`'s.
        let of_air = |k: &str| if hydraulic { Ok(0.0) } else { nonneg(k) };
        let ratio = |k: &str| -> Result<f64, ConfigError> {
            let b = cfg.non_negative(&at(k))?;
            if b < 0.95 { Ok(b) } else { Err(ConfigError::Invalid(at(k))) }
        };
        const OPEN: Flow = Flow { c: 1.0, b: 0.0 };
        let flow = |c: &str, b: &str| -> Result<Flow, ConfigError> {
            if hydraulic { Ok(OPEN) } else { Ok(Flow::new(pos(c)?, ratio(b)?)) }
        };
        let (d, rod) = (pos("piston_diameter_m")?, pos("rod_diameter_m")?);
        if rod >= d {
            return Err(ConfigError::Invalid(at("rod_diameter_m")));
        }
        let a1 = std::f64::consts::PI * d * d / 4.0;
        let a2 = a1 - std::f64::consts::PI * rod * rod / 4.0;
        let stroke = pos("stroke_m")?;
        let ambient = pos("ambient_pressure_pa")?;
        let supply = ambient + nonneg("supply_pressure_bar")? * 1e5;
        let incline = cfg.f64(&at("incline_deg"))?.to_radians();
        let gravity = if cfg.bool("effects.gravity")? { G * incline.sin() } else { 0.0 };
        let payload = if cfg.bool("effects.payload")? { nonneg("payload_kg")? } else { 0.0 };
        let closed_centre = match text(cfg, &at("valve"))? {
            "5/2" => false,
            "5/3" | "proportional" => true,
            _ => return Err(ConfigError::Invalid(at("valve"))),
        };
        let start_extended = match text(cfg, &at("start"))? {
            "retracted" => false,
            "extended" => true,
            _ => return Err(ConfigError::Invalid(at("start"))),
        };
        let (valve, tube) = (flow("valve_c_dm3_s_bar", "valve_b")?, flow("tube_c_dm3_s_bar", "tube_b")?);
        // During the extend stroke the rod chamber exhausts: its throttle is the one that sets the extend speed.
        let throttles =
            [flow("throttle_retract_c_dm3_s_bar", "throttle_b")?, flow("throttle_extend_c_dm3_s_bar", "throttle_b")?];
        let bleed = flow("cushion_bleed_c_dm3_s_bar", "cushion_bleed_b")?;
        let cushion =
            if !hydraulic && cfg.bool("effects.cylinder_cushion")? { nonneg("cushion_length_m")? } else { 0.0 };
        if cushion > 0.5 * stroke {
            return Err(ConfigError::Invalid(at("cushion_length_m")));
        }
        let stiction_ratio = cfg.f64(&at("friction_stiction_ratio"))?;
        if stiction_ratio < 1.0 {
            return Err(ConfigError::Invalid(at("friction_stiction_ratio")));
        }
        let seal = Seal {
            coulomb: nonneg("friction_coulomb_n")?,
            per_pa: nonneg("friction_coulomb_n_bar")? / 1e5,
            stiction_ratio,
            stribeck: pos("friction_stribeck_m_s")?,
            viscous: nonneg("friction_viscous_n_s_m")?,
            smoothing: pos("friction_smoothing_m_s")?,
        };
        let seal = cfg.bool("effects.cylinder_friction")?.then_some(seal);
        let temperature = pos("ambient_temperature_k")?;
        let proportional = text(cfg, &at("valve"))? == "proportional";
        if hydraulic && !proportional {
            return Err(ConfigError::Invalid(at("valve")));
        }
        let oil = hydraulic.then(|| Oil::from_config(cfg, path, ambient, supply)).transpose()?;
        let spool = proportional.then(|| Spool::from_config(cfg, path, [valve, tube, bleed], throttles)).transpose()?;
        let cylinder = Self {
            id: id.to_string(),
            key: key.to_string(),
            a1,
            a2,
            stroke,
            mass: pos("moved_mass_kg")?,
            payload,
            payload_share: 1.0,
            gravity,
            incline,
            dead: [pos("dead_volume_cap_m3")?, pos("dead_volume_rod_m3")?],
            supply,
            ambient,
            temperature,
            heat_transfer: of_air("heat_transfer_w_k")?,
            leak: of_air("seal_leak_c_dm3_s_bar")? * DM3_S_BAR * RHO0,
            closed_centre,
            // The spool of a proportional valve takes its own time.
            switch_time: if proportional { 0.0 } else { nonneg("valve_switch_time_s")? },
            inflow: Flow::series(&[valve, tube]),
            outflow: throttles.map(|t| Flow::series(&[valve, tube, t])),
            // The cushion's bleed screw sits behind the port's meter-out throttle, so that is in series too.
            bleed: throttles.map(|t| Flow::series(&[valve, tube, bleed, t])),
            cushion,
            stops: HardStop {
                stiffness: pos("stop_stiffness_n_m")?,
                damping: nonneg("stop_damping_n_s_m")?,
                ..HardStop::NONE
            },
            seal,
            load: cfg.f64(&at("load_force_n"))?,
            sensor_band: pos("sensor_band_m")?,
            sensor_delay: nonneg("sensor_delay_s")?,
            start_extended,
            rated_cushion_energy: if hydraulic { f64::INFINITY } else { pos("rated_cushion_energy_j")? },
            load_factor_limit: pos("load_factor_limit")?,
            path: path.to_string(),
            compressor_j_per_kg: of_air("compressor_energy_kwh_m3")? * 3.6e6 / RHO0,
            spool,
            servo: None,
            oil,
            ride: Ride::default(),
            track: Track::default(),
            stuck: false,
        };
        if let Some((what, rate)) = cylinder.stiffest().into_iter().find(|(_, rate)| rate * h > STABLE) {
            return Err(ConfigError::Part(
                "error-cylinder-unstable",
                format!("{path}: {what} {rate:.0} 1/s, sim.dt_s / sim.substeps at most {:.3e} s", STABLE / rate),
            ));
        }
        let mut cylinder = cylinder;
        let spool = cylinder.start_command();
        // At rest in the end it starts at: arrived there, nothing to measure until the valve switches.
        cylinder.track = Track {
            command: spool,
            spool,
            pending: spool,
            pending_left: -1.0,
            arrived: 1.0,
            cushioned: 1.0,
            ..Track::default()
        };
        Ok(cylinder)
    }

    fn start_command(&self) -> f64 {
        if self.start_extended { 1.0 } else { -1.0 }
    }

    /// The stroke's direction in the frame of the tool, a unit vector in the x-z plane.
    fn direction(&self) -> [f64; 3] {
        [self.incline.cos(), 0.0, self.incline.sin()]
    }

    fn moved(&self) -> f64 {
        self.mass + self.payload_share * self.payload
    }

    /// The stiffest rates of the model at its worst (smallest chamber, highest pressure), 1/s: the flow into the
    /// smallest dead volume where the law is a straight line, the air spring of it, the stops, the seal's smoothing
    /// and the heat transfer. What each is, for the message.
    fn stiffest(&self) -> Vec<(&'static str, f64)> {
        let small = self.dead[0].min(self.dead[1]);
        let widest = self.inflow.c.max(self.outflow[0].c).max(self.outflow[1].c);
        let slope = [self.inflow, self.outflow[0], self.outflow[1]].iter().map(Flow::end_slope).fold(0.0, f64::max);
        let m = self.mass;
        let gas = || {
            vec![
                ("flow", KAPPA * R * self.temperature * RHO0 * widest * slope / small),
                (
                    "air spring",
                    (KAPPA * self.supply * (self.a1 * self.a1 / self.dead[0]).max(self.a2 * self.a2 / self.dead[1])
                        / m)
                        .sqrt(),
                ),
                ("heat transfer", self.heat_transfer * (KAPPA - 1.0) * self.temperature / (self.ambient * small)),
                ("seal leak", KAPPA * R * self.temperature * self.leak / small),
            ]
        };
        let mut out = self.oil.as_ref().map_or_else(gas, |oil| self.oil_stiffest(oil));
        out.push(("end stop", (self.stops.stiffness / m).sqrt().max(self.stops.damping / m)));
        if let Some(s) = &self.spool {
            out.push(("valve spool", s.omega()));
        }
        if let Some(s) = self.seal {
            let level = (s.coulomb + s.per_pa * (self.supply - self.ambient)) * s.stiction_ratio;
            out.push(("seal friction", (level / s.smoothing + s.viscous) / m));
        }
        out
    }

    pub fn volumes(&self, x: f64) -> [f64; 2] {
        [self.dead[0] + self.a1 * x, self.dead[1] + self.a2 * (self.stroke - x)]
    }

    /// Pressure and temperature of both chambers at state `s` (this cylinder's).
    pub fn gas(&self, s: &[f64]) -> [[f64; 2]; 2] {
        if self.oil.is_some() {
            return [[s[oil::P1], s[oil::P2]], [self.temperature; 2]];
        }
        let v = self.volumes(s[X]);
        let p = [(KAPPA - 1.0) * s[U1] / v[0], (KAPPA - 1.0) * s[U2] / v[1]];
        [p, [p[0] * v[0] / (s[M1] * R), p[1] * v[1] / (s[M2] * R)]]
    }

    /// The net force on the piston but the seal's and the stops', N, towards +x (extending).
    fn pressure_force(&self, p: [f64; 2]) -> f64 {
        p[0] * self.a1 - p[1] * self.a2 - self.ambient * (self.a1 - self.a2) - self.load - self.moved() * self.gravity
    }

    fn seal_force(&self, v: f64, p: [f64; 2]) -> f64 {
        self.seal.map_or(0.0, |s| s.force(v, 0.5 * (p[0] + p[1]) - self.ambient))
    }

    /// The flows at state `s` with the valve at `spool`: +1, -1, 0; a proportional valve's place between.
    pub fn flows(&self, s: &[f64], spool: f64) -> Flows {
        let [p, t] = self.gas(s);
        let mut f = Flows::default();
        for i in 0..2 {
            // Chamber 1 is on the supply while extending, chamber 2 while retracting.
            let toward = if i == 0 { spool } else { -spool };
            let open = match &self.spool {
                Some(valve) => [valve.opening(toward), valve.opening(-toward)],
                None => [toward > 0.5, toward < -0.5].map(|on| on as u8 as f64),
            };
            for (on_supply, open) in [(true, open[0]), (false, open[1])] {
                if open > 0.0 {
                    self.pass(&mut f, i, [p[i], t[i]], s[X], on_supply, open);
                }
            }
        }
        f
    }

    /// Adds the flow between chamber `i` (at the pressure and temperature `gas`) and the supply or the exhaust, the valve's edge
    /// between them open by the share `open`.
    fn pass(&self, f: &mut Flows, i: usize, gas: [f64; 2], x: f64, on_supply: bool, open: f64) {
        let [p, t] = gas;
        let (port, port_t) = if on_supply { (self.supply, self.temperature) } else { (self.ambient, self.temperature) };
        let mdot = if port > p {
            let path = self.spool.and_then(|v| v.inflow(open)).unwrap_or(self.inflow);
            path.mass_flow(port, port_t, p)
        } else {
            // Within the cushion length of this chamber's end the spear closes the main bore: the bleed alone, blended
            // in over the first millimetre so that the rates stay continuous.
            let to_end = if i == 0 { x } else { self.stroke - x };
            let ramp = (0.001f64).min(self.cushion);
            let w = if self.cushion > 0.0 { ((self.cushion - to_end) / ramp).clamp(0.0, 1.0) } else { 0.0 };
            let [main, bleed] = self.spool.and_then(|v| v.outflow(open, i)).unwrap_or([self.outflow[i], self.bleed[i]]);
            let out = (1.0 - w) * main.mass_flow(p, t, port) + w * bleed.mass_flow(p, t, port);
            -out
        };
        let enthalpy = CP * mdot * if mdot > 0.0 { port_t } else { t };
        f.into[i] += mdot;
        f.enthalpy[i] += enthalpy;
        if on_supply {
            f.supply += mdot;
            f.supply_enthalpy += enthalpy;
        } else {
            f.exhaust -= mdot;
            f.exhaust_enthalpy -= enthalpy;
        }
    }

    /// The rates of this cylinder's states at `s` (`STATES` of each).
    pub fn derivatives(&self, s: &[f64], out: &mut [f64]) {
        self.derivatives_with(s, self.command_now(), out)
    }

    /// What the valve is told: the position loop's command, or the cycle's.
    fn command_now(&self) -> f64 {
        self.servo.as_ref().map_or(self.track.spool, |s| s.kept.command)
    }

    /// Where the valve's spool stands at the state `s`.
    fn valve_at(&self, s: &[f64]) -> f64 {
        if self.spool.is_some() { s[SPOOL] } else { self.track.spool }
    }

    /// The same with the valve told `command`: one that switches stands there, a proportional one's spool goes there.
    pub fn derivatives_with(&self, s: &[f64], command: f64, out: &mut [f64]) {
        let [p, t] = self.gas(s);
        let (x, v) = (s[X], s[V]);
        let seal = self.seal_force(v, p);
        let stop = self.stops.force(x, v, self.stroke);
        out[X] = v;
        out[V] = (self.pressure_force(p) - seal + stop) / self.moved() - self.ride.felt();
        out[LOSS] = seal * v + self.stops.loss_power(x, v, self.stroke);
        [out[SPOOL], out[SPOOL_SPEED]] = match &self.spool {
            // (A spool that sticks stays where it is, and what speed it had is gone.)
            Some(v) if self.stuck => [0.0, -v.omega() * s[SPOOL_SPEED]],
            Some(v) => v.rates(s[SPOOL], s[SPOOL_SPEED], command),
            None => [0.0; 2],
        };
        if let Some(oil) = &self.oil {
            return self.oil_rates(oil, s, out);
        }
        let f = self.flows(s, if self.spool.is_some() { s[SPOOL] } else { command });
        let dv = [self.a1 * v, -self.a2 * v];
        let heat = [0, 1].map(|i| self.heat_transfer * (self.temperature - t[i]));
        let enthalpy = f.enthalpy;
        // Past the piston seal: air from the chamber of higher pressure to the other, at the temperature it leaves with.
        let past = self.leak * (p[0] - p[1]);
        let carried = CP * past * if past > 0.0 { t[0] } else { t[1] };
        out[M1] = f.into[0] - past;
        out[U1] = enthalpy[0] - carried + heat[0] - p[0] * dv[0];
        out[M2] = f.into[1] + past;
        out[U2] = enthalpy[1] + carried + heat[1] - p[1] * dv[1];
        out[AIR] = f.supply;
        out[H_IN] = f.supply_enthalpy;
        out[H_OUT] = f.exhaust_enthalpy;
        out[HEAT] = heat[0] + heat[1];
    }

    /// At rest in the end the valve holds it at: the driven chamber at the supply pressure, the other at ambient, the
    /// piston pressed into its stop as far as the net force deflects it, the gas at ambient temperature. Appended to
    /// `state`.
    pub fn rest(&self, spool: f64, state: &mut Vec<f64>) {
        let extended = spool > 0.0;
        let p = if extended { [self.supply, self.ambient] } else { [self.ambient, self.supply] };
        let force = self.pressure_force(p);
        let x = if extended {
            self.stroke + force.max(0.0) / self.stops.stiffness
        } else {
            force.min(0.0) / self.stops.stiffness
        };
        self.still(x, p, state);
        let at = state.len() - STATES;
        state[at + SPOOL] = if self.spool.is_some() { spool } else { 0.0 };
    }

    /// At rest at `x` with the chambers at the pressures `p` and at ambient temperature, the valve at its centre. Appended to
    /// `state`.
    fn still(&self, x: f64, p: [f64; 2], state: &mut Vec<f64>) {
        let v = self.volumes(x);
        let mut s = [0.0; STATES];
        s[X] = x;
        if let Some(oil) = &self.oil {
            self.oil_rest(oil, p, &mut s);
            state.extend(s);
            return;
        }
        s[M1] = p[0] * v[0] / (R * self.temperature);
        s[U1] = p[0] * v[0] / (KAPPA - 1.0);
        s[M2] = p[1] * v[1] / (R * self.temperature);
        s[U2] = p[1] * v[1] / (KAPPA - 1.0);
        state.extend(s);
    }

    /// Mechanical energy (kinetic, gravity, the load's and the atmosphere's work on the rod, the stops' springs), J.
    pub fn mechanical_energy(&self, s: &[f64]) -> f64 {
        let (x, v) = (s[X], s[V]);
        0.5 * self.moved() * v * v
            + (self.moved() * self.gravity + self.load + self.ambient * (self.a1 - self.a2)) * x
            + self.stops.energy(x, self.stroke)
    }

    /// The gas's internal energy in both chambers, J.
    pub fn gas_energy(&self, s: &[f64]) -> f64 {
        s[U1] + s[U2]
    }

    /// The load over the theoretical force at the supply's gauge pressure, the worse of the two strokes: what the
    /// cylinder has to push against gravity and the load, over p_g A1 extending and p_g A2 retracting.
    pub fn load_factor(&self) -> f64 {
        let gauge = self.supply - self.ambient;
        let against = self.load + (self.mass + self.payload) * self.gravity;
        (against.max(0.0) / (gauge * self.a1)).max((-against).max(0.0) / (gauge * self.a2))
    }

    /// The command of the valve, from the cycle: switches after `switch_time` where it differs from where the valve
    /// goes. A 5/2 valve has no centre: 0 keeps it where it is.
    pub fn command(&mut self, command: f64) {
        let command = if !self.closed_centre && command.abs() < 0.5 { self.track.command } else { command.signum() };
        let going = if self.track.pending_left < 0.0 { self.track.spool } else { self.track.pending };
        self.track.command = command;
        if command != going {
            (self.track.pending, self.track.pending_left) = (command, self.switch_time);
        }
    }

    /// The step of `dt` done: the valve's delay, the sensors' delay, and what the stroke measured.
    fn stepped(&mut self, s: &[f64], dt: f64) {
        if self.servo.is_some() {
            self.servo_stepped(s, dt);
            self.sense(s, dt);
            return;
        }
        let t = &mut self.track;
        t.since_switch += dt;
        if t.pending_left >= 0.0 && !self.stuck {
            t.pending_left -= dt;
            if t.pending_left <= 1e-12 {
                t.spool = t.pending;
                t.pending_left = -1.0;
                (t.since_switch, t.arrived, t.cushioned, t.contact_time) = (0.0, 0.0, 0.0, -1.0);
                (t.bounce, t.settling) = (0.0, 0.0);
                if t.spool > 0.5 {
                    t.air_cycle = s[AIR] / RHO0 * 1e3 - t.air_mark;
                    t.air_mark = s[AIR] / RHO0 * 1e3;
                }
            }
        }
        self.sense(s, dt);
        let (x, v, t) = (s[X], s[V], &mut self.track);
        // Measured on the stroke under way: toward the end the spool drives to.
        let extending = t.spool > 0.5;
        if t.spool.abs() < 0.5 {
            return;
        }
        let to_end = if extending { self.stroke - x } else { x };
        let moved = self.mass + self.payload_share * self.payload;
        if t.cushioned == 0.0 && self.cushion > 0.0 && to_end <= self.cushion {
            t.cushioned = 1.0;
            // The kinetic energy alone, the vendor's rule for the cylinder's own cushioning (Festo DSBC data sheet: v = sqrt(2 E /
            // (m1 + m2))); the weight's work over the cushion length belongs to the rule for external shock absorbers.
            (t.impact_speed, t.impact_energy) = (v.abs(), 0.5 * moved * v * v);
        }
        if t.arrived == 0.0 && to_end <= self.sensor_band {
            t.arrived = 1.0;
            t.stroke_time[extending as usize] = t.since_switch;
        }
        if t.contact_time < 0.0 && to_end <= 0.0 {
            t.contact_time = t.since_switch;
            t.end_speed = v.abs();
            if self.cushion == 0.0 {
                (t.impact_speed, t.impact_energy) = (v.abs(), 0.5 * moved * v * v);
            }
        }
        if t.contact_time >= 0.0 {
            t.bounce = t.bounce.max(to_end);
            if to_end > self.sensor_band {
                t.settling = t.since_switch - t.contact_time;
            }
        }
    }

    fn sense(&mut self, s: &[f64], dt: f64) {
        let ends = [s[X] <= self.sensor_band, s[X] >= self.stroke - self.sensor_band];
        for (time, at_end) in self.track.sensor_time.iter_mut().zip(ends) {
            *time = if at_end { *time + dt } else { 0.0 };
        }
    }

    fn sensors(&self) -> [bool; 2] {
        self.track.sensor_time.map(|time| time > 0.0 && time >= self.sensor_delay - 1e-12)
    }

    fn signals(&self, s: &[f64], out: &mut Vec<f64>) {
        match &self.oil {
            Some(oil) => self.oil_signals(oil, s, out),
            None => self.air_signals(s, out),
        }
        self.servo_signals(s, out);
        if !self.ride.along.is_empty() {
            out.push(self.ride.force());
        }
    }

    fn air_signals(&self, s: &[f64], out: &mut Vec<f64>) {
        let [p, t] = self.gas(s);
        let f = self.flows(s, self.valve_at(s));
        let tr = &self.track;
        let sensors = self.sensors();
        let air = s[AIR] / RHO0 * 1e3;
        out.extend([
            s[X],
            s[V],
            p[0],
            p[1],
            t[0],
            t[1],
            self.valve_at(s),
            sensors[0] as u8 as f64,
            sensors[1] as u8 as f64,
            f.supply / RHO0 * 6e4,
            air,
            tr.air_cycle,
            s[AIR] * self.compressor_j_per_kg,
            tr.stroke_time[1],
            tr.stroke_time[0],
            tr.impact_speed,
            tr.impact_energy,
            tr.end_speed,
            tr.bounce,
            tr.settling,
            self.load_factor(),
        ]);
    }

    /// Its signals' names and units.
    fn signal_names(&self) -> impl Iterator<Item = (&'static str, &'static str)> {
        let servo = if self.servo.is_some() { &servo::SERVO_SIGNALS[..] } else { &[] };
        let reaction = (!self.ride.along.is_empty()).then_some(("reaction", "N"));
        let own = if self.oil.is_some() { &oil::SIGNALS[..] } else { &SIGNALS[..] };
        own.iter().copied().chain(servo.iter().copied()).chain(reaction)
    }

    /// Its checks: name, signal, the key of its limit and the limit.
    fn checks(&self) -> Vec<(&'static str, &'static str, &'static str, f64)> {
        let mut out = vec![("load-factor", "load_factor", "load_factor_limit", self.load_factor_limit)];
        match &self.servo {
            // The position loop slows it before its ends.
            Some(s) => {
                let own = Self::SERVO_CHECKS.iter().zip(s.limits);
                out.extend(own.map(|(&(check, signal, key), limit)| (check, signal, key, limit)));
            }
            None if self.oil.is_some() => {}
            None => {
                out.insert(0, ("cushion-energy", "impact_energy", "rated_cushion_energy_j", self.rated_cushion_energy))
            }
        }
        if let Some(oil) = &self.oil {
            out.extend(self.oil_checks(oil));
        }
        out
    }
}

/// A machine with pneumatic cylinders beside its axes. Its state is the machine's, then `STATES` per cylinder.
pub struct Pneumatic {
    inner: Box<dyn Machine>,
    pub cylinders: Vec<Cylinder>,
    inner_base_signals: usize,
    /// The machine's tool axes, then a cylinder's each that is one (`driven`, by its place in `cylinders`).
    axes: Vec<AxisInfo>,
    driven: Vec<usize>,
    /// An obstacle's push on the machine's contact coordinates (`Machine::set_tool_force`), beside the cylinders' own.
    push: Vec<f64>,
    /// The cylinders' own there, as the last step's end left them (`load`).
    carried: Vec<f64>,
    /// Where the hydraulic power unit is drawn, and how long its hoses are, m.
    unit: Option<([f64; 3], f64)>,
}

/// The signal of the power the cylinders' pistons take out of what carries them.
const CARRIED: &str = "power.cylinder_reaction";

/// The cylinder nodes of a machine file: id, translation key and the path of its table.
pub struct CylinderNode {
    pub id: String,
    pub key: String,
    pub values: String,
    /// The tool axis it is, on a proportional valve under a position loop; its range is the stroke.
    pub axis: Option<AxisInfo>,
}

/// The machine with the cylinders `nodes` attached, as it is without any. `carrying`: the axes that carry the tool,
/// where the cylinders sit, each with its direction (a unit vector) or None for a rotary axis, in the order of the machine's axes.
pub fn attach(
    cfg: &Config,
    nodes: &[CylinderNode],
    carrying: &[(String, Option<[f64; 3]>)],
    mut machine: Box<dyn Machine>,
) -> Result<Box<dyn Machine>, ConfigError> {
    if nodes.is_empty() {
        return Ok(machine);
    }
    let h = cfg.positive("sim.dt_s")? / cfg.positive("sim.substeps")?;
    let mut cylinders =
        nodes.iter().map(|n| Cylinder::from_config(cfg, &n.id, &n.key, &n.values, h)).collect::<Result<Vec<_>, _>>()?;
    let own = machine.axes().len();
    let push = vec![0.0; machine.contact_axes()];
    let takes = machine.set_tool_force(&push);
    // More contact coordinates than tool axes: a base's, which every cylinder pushes on.
    let on_a_base = push.len() > own;
    // A file written before the switch was there rides as it always has at right angles; along an axis it was refused.
    let reacts = cfg.get("effects.cylinder_reaction").is_err() || cfg.bool("effects.cylinder_reaction")?;
    let (mut axes, mut driven) = (machine.axes().to_vec(), Vec::new());
    for (k, (c, n)) in cylinders.iter_mut().zip(nodes).enumerate() {
        let along = along_carrying_axis(c.incline, carrying);
        if along.is_some_and(|id| !takes || carrying.iter().any(|(a, d)| a == id && d.is_none())) {
            let axis = along.unwrap_or_default();
            return Err(ConfigError::Part("error-cylinder-turned", format!("{}.incline_deg: {axis}", n.values)));
        }
        if reacts && (along.is_some() || (on_a_base && takes)) {
            let [x, _, z] = c.direction();
            c.ride.along = carrying.iter().map(|(_, d)| d.map_or(0.0, |d| x * d[0] + z * d[2])).collect();
        }
        if let Some(axis) = &n.axis {
            if c.spool.is_none() {
                return Err(ConfigError::Part("error-cylinder-valve", format!("{}.valve", n.values)));
            }
            if c.supply <= c.ambient {
                return Err(ConfigError::Invalid(format!("{}.supply_pressure_bar", n.values)));
            }
            let axis = AxisInfo { min: 0.0, max: c.stroke, ..axis.clone() };
            c.servo = Some(Servo::from_config(cfg, &n.values)?);
            axes.push(axis);
            driven.push(k);
        }
    }
    let pose = cfg.f64s("start.pose")?;
    if pose.len() != axes.len() {
        return Err(ConfigError::Invalid("start.pose".into()));
    }
    let (mut state, mut torque, mut signals) = (Vec::new(), vec![0.0; machine.motors().len()], Vec::new());
    machine.equilibrium(&pose[..own], &mut state, &mut torque);
    machine.base_signals(&state, &torque, &mut signals);
    for (&k, x) in driven.iter().zip(&pose[own..]) {
        cylinders[k].servo_at(*x);
    }
    let (inner_base_signals, carried) = (signals.len(), vec![0.0; push.len()]);
    let unit = cylinders.iter().find(|c| c.oil.is_some()).and_then(|c| unit_place(machine.as_mut(), c));
    Ok(Box::new(Pneumatic { inner_base_signals, inner: machine, cylinders, axes, driven, push, carried, unit }))
}

/// Where the power unit of the hydraulic cylinder `c` stands: behind the machine, in the middle of where its first axis takes
/// the cylinder, its feet a little lower than anything goes, so that it stands on the floor; and hoses that reach it from
/// everywhere there. None where the machine says no place for its tool.
fn unit_place(machine: &mut dyn Machine, c: &Cylinder) -> Option<([f64; 3], f64)> {
    let mut torque = vec![0.0; machine.motors().len()];
    let axes: Vec<[f64; 2]> = machine.axes().iter().map(|a| [a.min, a.max]).collect();
    let (mut tools, mut low, mut behind) = (Vec::new(), f64::INFINITY, f64::NEG_INFINITY);
    for end in [0, 1] {
        let pose: Vec<f64> = axes.iter().enumerate().map(|(k, a)| a[if k == 0 { end } else { 0 }]).collect();
        let (mut state, mut scene) = (Vec::new(), Scene::default());
        machine.equilibrium(&pose, &mut state, &mut torque);
        machine.scene(&state, &mut scene);
        let tool = scene.tool.or_else(|| machine.scene_point(&pose))?;
        for part in &scene.parts {
            let half = part.half_extent();
            (low, behind) = (low.min(part.pos[2] - half[2]), behind.max(part.pos[1] + half[1]));
        }
        low = low.min(tool[2] + (c.stroke + 0.05) * c.direction()[2]);
        tools.push(tool);
    }
    let middle = sim_core::draw::mix(tools[0], tools[1], 0.5);
    let at = [middle[0], behind + 0.45, low - 0.01];
    let far = tools.iter().map(|t| sim_core::draw::norm(sim_core::draw::sub(*t, at))).fold(0.0, f64::max);
    Some((at, far + 0.2))
}

/// The id of a carrying axis that a cylinder extending at `incline` (rad, above x in the x-z plane) pushes on: a rotary one
/// first (it would turn the cylinder, whose incline is fixed, and the push has a moment about it), or a linear one whose
/// direction has more than rounding (1e-9) of the cylinder's. None where it pushes on none.
fn along_carrying_axis(incline: f64, carrying: &[(String, Option<[f64; 3]>)]) -> Option<&str> {
    let (sin, cos) = incline.sin_cos();
    let along = |d: &Option<[f64; 3]>| d.is_some_and(|d| (cos * d[0] + sin * d[2]).abs() > 1e-9);
    let turning = carrying.iter().find(|(_, d)| d.is_none());
    turning.or_else(|| carrying.iter().find(|(_, d)| along(d))).map(|(id, _)| id.as_str())
}

impl Pneumatic {
    fn n(&self) -> usize {
        self.inner.state_len()
    }
    /// The machine's own part of a list over the tool axes.
    fn own<'a>(&self, tool: &'a [f64]) -> &'a [f64] {
        &tool[..self.inner.axes().len()]
    }
    fn own_mut<'a>(&self, tool: &'a mut [f64]) -> &'a mut [f64] {
        &mut tool[..self.inner.axes().len()]
    }
    /// The place and speed of the cylinders that are axes, behind the machine's own.
    fn rods(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let own = self.inner.axes().len();
        for (j, &k) in self.driven.iter().enumerate() {
            let s = self.of(state, k);
            (pos[own + j], vel[own + j]) = (s[X], s[V]);
        }
    }
    /// The tool's place and speed as the machine alone has them.
    fn carrier(&self, state: &[f64]) -> [Vec<f64>; 2] {
        let mut out = [vec![0.0; self.inner.axes().len()], vec![0.0; self.inner.axes().len()]];
        let [pos, vel] = &mut out;
        self.inner.tool_state(&state[..self.n()], pos, vel);
        out
    }
    /// The cylinders' forces on what carries them, on the machine's contact coordinates, and the push from outside.
    fn load(&mut self, state: &[f64]) {
        let mut force = vec![0.0; self.inner.axes().len()];
        let riding = || self.cylinders.iter().filter(|c| !c.ride.along.is_empty());
        for c in riding() {
            force.iter_mut().zip(&c.ride.along).for_each(|(f, a)| *f += a * c.ride.force());
        }
        if self.push.len() > force.len() {
            let state = &state[..self.inner.state_len()];
            force = crate::sim::on_contacts(self.inner.as_ref(), state, &force);
            // On a base it acts along the whole stroke, whichever of that the tool's axes show.
            for (nth, c) in riding().enumerate() {
                let Some((by, _)) = self.inner.base_ride(state, &c.ride.along, c.direction()) else { break };
                let base = force.len() - by.len();
                for (f, by) in force[base..].iter_mut().zip(by) {
                    *f = if nth == 0 { 0.0 } else { *f } + by * c.ride.force();
                }
            }
        }
        self.carried = force;
        self.hand_load();
    }
    fn hand_load(&mut self) {
        let force: Vec<f64> = self.carried.iter().zip(&self.push).map(|(c, p)| c + p).collect();
        self.inner.set_tool_force(&force);
    }
    /// What the cylinders' forces took out of the machine over the last step, W: a row of its energy budget (`CARRIED`).
    fn carried_power(&self, out: &mut Vec<f64>) {
        if self.rides() {
            out.push(-self.cylinders.iter().map(|c| c.ride.power()).sum::<f64>());
        }
    }
    fn rides(&self) -> bool {
        self.cylinders.iter().any(|c| !c.ride.along.is_empty())
    }
    /// What a hydraulic cylinder has on it: its tie rods, the manifold with the proportional valve, and steel pipes to both
    /// ends; and the power unit with its two hoses, which hang from over the carriage to before its tank and lie on the floor where they are too long.
    fn hydraulics(
        &self,
        k: usize,
        oil: &Oil,
        [bore, long, wide]: [f64; 3],
        rot: sim_core::draw::M3,
        tool: [f64; 3],
        out: &mut Vec<sim_core::Part>,
    ) {
        use sim_core::draw::{add, apply, hanging, laid};
        use sim_core::scene::{Part, Shape};
        let at = |across: f64, along: f64, up: f64| add(tool, apply(&rot, [across, along, up]));
        for (x, z) in [(-0.4, -0.4), (0.4, -0.4), (-0.4, 0.4), (0.4, 0.4)] {
            let rod = Shape::Segment { to: at(x * wide, -long, z * wide), width: 0.2 * bore.max(0.02) };
            out.push(Part::new("cylinder-shaft", rod, at(x * wide, 0.0, z * wide), [0.7; 3]).seen());
        }
        let half = 0.5 * wide;
        // The manifold, the valve on it, its solenoid and its electronics.
        let on = -0.5 * long;
        let blocks = [
            ("manifold", [0.05, 0.09, 0.035], on, half + 0.0175, [0.6, 0.62, 0.65]),
            ("valve", [0.045, 0.075, 0.045], on, half + 0.0575, [0.16, 0.24, 0.4]),
            ("solenoid", [0.04, 0.06, 0.04], on - 0.0675, half + 0.0575, [0.1; 3]),
            ("electronics", [0.045, 0.1, 0.03], on - 0.02, half + 0.095, [0.12; 3]),
        ];
        for (id, size, along, up, color) in blocks {
            out.push(Part::new(id, Shape::Box { size }, at(0.0, along, up), color).facing(rot).seen());
        }
        for end in [-0.5, 0.5] {
            let port = on + end * (long - 0.018);
            let out_at = half + 0.0175;
            let way = [at(0.0, on + 0.09 * end, out_at), at(0.0, port, out_at), at(0.0, port, half)];
            oil::pipework(out, &laid(&way, 0.02, 5), 0.01);
        }
        let Some((unit, length)) = self.unit.filter(|_| self.cylinders.iter().position(|o| o.oil.is_some()) == Some(k))
        else {
            return;
        };
        let from = oil.draw_unit(unit, out);
        for ([from, over_lid, before], side) in from.into_iter().zip([-1.0, 1.0]) {
            let start = at(side * 0.025, on + 0.02 * side, half + 0.0175);
            // Over the carriage to behind the machine; from there free.
            let over = add(tool, [0.12 + 0.02 * side, 0.12, 0.42]);
            let edge = [tool[0] + 0.05 * side, unit[1] - 0.4, tool[2] + 0.38];
            let mut way = vec![start, at(side * 0.09, on + 0.02 * side, half + 0.03), over];
            let mut free = hanging(edge, before, length, 9);
            free.iter_mut().for_each(|p| p[2] = p[2].max(unit[2] + 0.012));
            way.extend(free);
            way.extend([over_lid, from]);
            oil::rubber(out, &laid(&way, 0.1, 4), 0.02);
        }
    }
    fn of<'a>(&self, state: &'a [f64], k: usize) -> &'a [f64] {
        let at = self.n() + STATES * k;
        &state[at..at + STATES]
    }
}

impl Machine for Pneumatic {
    fn own_legs(&self) -> bool {
        self.inner.own_legs()
    }
    fn leg_lines(&self, tool_pose: &[f64]) -> Vec<sim_core::Leg> {
        self.inner.leg_lines(tool_pose)
    }
    fn frame_momentum(&self, state: &[f64]) -> Option<sim_core::FrameMomentum> {
        let mut f = self.inner.frame_momentum(&state[..self.n()])?;
        let [pos, vel] = self.carrier(state);
        let place = |t: f64| self.inner.tool_place(&pos.iter().zip(&vel).map(|(x, v)| x + t * v).collect::<Vec<_>>());
        let (tool, before, after) = (place(0.0), place(-1e-6), place(1e-6));
        let speed: [f64; 3] = std::array::from_fn(|i| (after[i] - before[i]) / 2e-6);
        // The moved masses are in the machine's at the tool, riding with it: each goes from there to its stroke's end.
        for (k, c) in self.cylinders.iter().enumerate() {
            let (dir, s) = (c.direction(), self.of(state, k));
            crate::base::add_point(&mut f, -c.moved(), tool, speed);
            let at = std::array::from_fn(|i| tool[i] + dir[i] * s[X]);
            crate::base::add_point(&mut f, c.moved(), at, std::array::from_fn(|i| speed[i] + dir[i] * s[V]));
            // An outside force acts at the tool, which a cylinder that is a tool axis carries.
            if self.driven.contains(&k) {
                (0..3).for_each(|i| f.external_at[i] += dir[i] * s[X]);
            }
        }
        Some(f)
    }
    /// With the cylinders that are tool axes out by their strokes.
    fn tool_place(&self, tool_pose: &[f64]) -> [f64; 3] {
        let mut at = self.inner.tool_place(self.own(tool_pose));
        for (x, &k) in tool_pose[self.inner.axes().len()..].iter().zip(&self.driven) {
            let dir = self.cylinders[k].direction();
            (0..3).for_each(|i| at[i] += dir[i] * x);
        }
        at
    }
    fn base_shift(&self, tool_pose: &[f64], pivot: [f64; 3], shift: &[f64; 6], out: &mut [f64]) {
        out.fill(0.0);
        // The tool is a stroke further than the machine's own axes have it: as if the pivot were that much nearer.
        let (at, carried) = (self.tool_place(tool_pose), self.inner.tool_place(self.own(tool_pose)));
        let nearer = std::array::from_fn(|i| pivot[i] - (at[i] - carried[i]));
        self.inner.base_shift(self.own(tool_pose), nearer, shift, self.own_mut(out));
        // A cylinder that is a tool axis shows the move along its stroke.
        let (r, t) = (std::array::from_fn(|i| at[i] - pivot[i]), [shift[3], shift[4], shift[5]]);
        let turned = sim_core::draw::cross(t, r);
        for (x, &k) in out[self.inner.axes().len()..].iter_mut().zip(&self.driven) {
            let dir = self.cylinders[k].direction();
            *x = (0..3).map(|i| dir[i] * (shift[i] + turned[i])).sum();
        }
    }
    fn twist(&self, torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.twist(torque, acc, out)
    }
    fn twist_at(&self, angle: &[f64], torque: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.twist_at(angle, torque, acc, out)
    }
    fn rigid_split_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], rotor_acc: &[f64], out: &mut [f64]) {
        self.inner.rigid_split_torque(angle, speed, acc, rotor_acc, out)
    }
    fn links(&self) -> Vec<String> {
        self.inner.links()
    }
    fn set_link_change(&mut self, link: usize, factor: f64, moment: [f64; 3]) {
        self.inner.set_link_change(link, factor, moment)
    }
    fn set_balance(&mut self, items: Vec<sim_core::balance::Balancer>) -> Result<(), String> {
        self.inner.set_balance(items)
    }
    fn cam(&self) -> Option<sim_core::CamMaster> {
        self.inner.cam()
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        out.fill([0.0; 4]);
        self.inner.cam_at(master, &mut out[..self.inner.axes().len()])
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        self.inner.cam_curve()
    }
    fn gantry_motors(&self) -> Option<[usize; 2]> {
        self.inner.gantry_motors()
    }
    fn collision_turns(&self, state: &[f64]) -> Vec<([f64; 3], sim_core::draw::M3)> {
        self.inner.collision_turns(&state[..self.n()])
    }
    fn collision_capsules(&self, state: &[f64]) -> Vec<sim_core::Capsule> {
        self.inner.collision_capsules(&state[..self.n()])
    }
    fn self_collision_capsules(&self, state: &[f64]) -> Vec<sim_core::Capsule> {
        self.inner.self_collision_capsules(&state[..self.n()])
    }
    fn connected_bodies(&self, state: &[f64], boxes: usize, capsules: usize) -> Option<Vec<(usize, usize)>> {
        self.inner.connected_bodies(&state[..self.n()], boxes, capsules)
    }
    /// The machine's: the cylinders sit on what carries the tool, and their rods run in them.
    fn own_parts(&self, state: &[f64]) -> sim_core::OwnParts {
        self.inner.own_parts(&state[..self.n()])
    }
    fn own_parts_apart(&self) -> Option<&'static str> {
        self.inner.own_parts_apart()
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let mut checks = self.inner.rating_checks();
        for c in &self.cylinders {
            checks.extend(c.checks().into_iter().map(|(check, signal, key, limit)| RatingCheck {
                check,
                signal: format!("cylinder.{}.{signal}", c.id),
                motor: None,
                limit,
                life: false,
                pair: None,
                limit_keys: vec![format!("{}.{key}", c.path)],
            }));
        }
        checks
    }
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        self.inner.motors()
    }
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        self.inner.inverse(self.own(tool), motors)
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        self.inner.forward(motors, self.own_mut(tool));
        // No motor says where a cylinder is: where it was measured last.
        let own = self.inner.axes().len();
        for (x, &k) in tool[own..].iter_mut().zip(&self.driven) {
            *x = self.cylinders[k].servo.as_ref().map_or(0.0, |s| s.kept.place());
        }
    }
    fn state_len(&self) -> usize {
        self.n() + STATES * self.cylinders.len()
    }
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        self.inner.equilibrium(self.own(tool), state, torque);
        let own = self.inner.axes().len();
        for (k, c) in self.cylinders.iter().enumerate() {
            match self.driven.iter().position(|&d| d == k) {
                Some(j) => c.still(tool[own + j], c.level(), state),
                None => c.rest(c.track.spool, state),
            }
        }
    }
    fn derivatives(&self, state: &[f64], torque: &[f64], out: &mut [f64]) {
        let n = self.n();
        self.inner.derivatives(&state[..n], torque, &mut out[..n]);
        for (k, c) in self.cylinders.iter().enumerate() {
            let at = n + STATES * k;
            c.derivatives(&state[at..at + STATES], &mut out[at..at + STATES]);
        }
    }
    fn tool_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.tool_state(&state[..self.n()], self.own_mut(pos), self.own_mut(vel));
        self.rods(state, pos, vel);
        // On a compliant base the tool moves along the stroke with it, as along the machine's own axes.
        let own = self.inner.axes().len();
        for (j, &k) in self.driven.iter().enumerate() {
            let ride = self.inner.base_ride(&state[..self.n()], &vec![0.0; own], self.cylinders[k].direction());
            let [place, speed, _] = ride.map_or([0.0; 3], |(_, moved)| moved);
            (pos[own + j], vel[own + j]) = (pos[own + j] + place, vel[own + j] + speed);
        }
    }
    fn set_tool_velocity(&self, state: &mut [f64], vel: &[f64]) {
        let n = self.n();
        self.inner.set_tool_velocity(&mut state[..n], self.own(vel));
        for (j, &k) in self.driven.iter().enumerate() {
            state[n + STATES * k + V] = vel[self.inner.axes().len() + j];
        }
    }
    fn motor_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.motor_state(&state[..self.n()], pos, vel)
    }
    fn feedforward_torque(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut [f64]) {
        self.inner.feedforward_torque(self.own(tool_pos), self.own(tool_acc), out)
    }
    fn feedforward_torque_moving(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut [f64]) {
        self.inner.feedforward_torque_moving(self.own(tool_pos), self.own(tool_vel), self.own(tool_acc), out)
    }
    fn rigid_motor_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], out: &mut [f64]) {
        self.inner.rigid_motor_torque(angle, speed, acc, out)
    }
    fn process_motor_torque(&self, angle: &[f64], speed: &[f64], out: &mut [f64]) {
        self.inner.process_motor_torque(angle, speed, out)
    }
    fn rigid_tensions(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        self.inner.rigid_tensions(self.own(tool_pos), self.own(tool_acc), out)
    }
    fn rigid_tensions_moving(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        self.inner.rigid_tensions_moving(self.own(tool_pos), self.own(tool_vel), self.own(tool_acc), out)
    }
    fn tension_band(&self) -> Option<[f64; 2]> {
        self.inner.tension_band()
    }
    fn rigid_guide_loads(&self, tool_pos: &[f64], tool_acc: &[f64], out: &mut Vec<[f64; 2]>) {
        self.inner.rigid_guide_loads(self.own(tool_pos), self.own(tool_acc), out)
    }
    fn steady_friction(&self, tool_pos: &[f64], tool_vel: &[f64], out: &mut [f64]) {
        self.inner.steady_friction(self.own(tool_pos), self.own(tool_vel), out)
    }
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        acc: &[f64],
        dt: f64,
        bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        self.inner.planned_friction(self.own(pos), self.own(vel), self.own(acc), dt, bristles, out)
    }
    fn rigid_friction(&self, tool_pos: &[f64], tool_dir: &[f64], out: &mut Vec<[f64; 2]>) {
        self.inner.rigid_friction(self.own(tool_pos), self.own(tool_dir), out)
    }
    fn rigid_friction_rise(&self, tool_pos: &[f64], tool_dir: &[f64], out: &mut Vec<Vec<[f64; 2]>>) {
        self.inner.rigid_friction_rise(self.own(tool_pos), self.own(tool_dir), out)
    }
    /// The machine's alone: a cylinder is an open system, fed by the supply, and keeps its own balance (the signals
    /// `cylinder.<id>.*` and `Cylinder::mechanical_energy`, `gas_energy`).
    fn energy(&self, state: &[f64]) -> f64 {
        self.inner.energy(&state[..self.n()])
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.inner.set_payload_attached(attached);
        self.cylinders.iter_mut().for_each(|c| c.payload_share = if attached { 1.0 } else { 0.0 });
    }
    fn set_payload_share(&mut self, share: f64) {
        self.inner.set_payload_share(share);
        self.cylinders.iter_mut().for_each(|c| c.payload_share = share);
    }
    fn set_dwelling(&mut self, dwelling: bool) {
        self.inner.set_dwelling(dwelling)
    }
    fn set_feed_force(&mut self, force: Option<&[f64]>) {
        self.inner.set_feed_force(force)
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.inner.set_brake_engaged(engaged)
    }
    /// The machine's own, and a cylinder at the face of its stop within the step (`HardStop::substeps_at_the_face`).
    fn substeps_wanted(&self, state: &[f64], torque: &[f64], dt: f64, substeps: u32) -> u32 {
        let n = self.n();
        let cylinders = self.cylinders.iter().enumerate().map(|(k, c)| {
            let at = n + STATES * k;
            c.stops.substeps_at_the_face(state[at + X], state[at + V], c.stroke, dt)
        });
        cylinders.fold(self.inner.substeps_wanted(&state[..n], torque, dt, substeps), u32::max)
    }
    fn valves(&self) -> Vec<(String, f64)> {
        self.cylinders.iter().map(|c| (c.id.clone(), c.track.command)).collect()
    }
    fn set_valve(&mut self, valve: usize, command: f64) {
        if let Some(c) = self.cylinders.get_mut(valve) {
            c.command(command);
        }
    }
    fn shake_floor(&mut self, state: &[f64], place: f64, speed: f64) -> Option<f64> {
        self.inner.shake_floor(&state[..self.n()], place, speed)
    }
    fn set_tool_setpoint(&mut self, setpoint: Option<[&[f64]; 3]>) {
        self.inner.set_tool_setpoint(setpoint.map(|s| s.map(|of| self.own(of))));
        let own = self.inner.axes().len();
        for (j, &k) in self.driven.iter().enumerate() {
            self.cylinders[k].servo_set(setpoint.map(|s| s.map(|of| of[own + j])));
        }
    }
    fn own_errors(&self, out: &mut [f64]) {
        let own = self.inner.axes().len();
        self.inner.own_errors(&mut out[..own]);
        for (e, &k) in out[own..].iter_mut().zip(&self.driven) {
            *e = self.cylinders[k].servo.as_ref().map_or(0.0, |s| s.kept.error());
        }
    }
    fn base_ride(&self, state: &[f64], along: &[f64], dir: [f64; 3]) -> Option<(Vec<f64>, [f64; 3])> {
        self.inner.base_ride(&state[..self.n()], self.own(along), dir)
    }
    fn end_sensors(&self, valve: usize) -> [bool; 2] {
        self.cylinders.get(valve).map_or([false; 2], Cylinder::sensors)
    }
    fn fall(&mut self, state: &[f64], dt: f64, around: &[sim_core::Aabb]) {
        let n = self.n();
        self.inner.fall(&state[..n], dt, around)
    }
    fn after_step(&mut self, state: &mut [f64], dt: f64) {
        let n = self.n();
        self.inner.after_step(&mut state[..n], dt);
        for (k, c) in self.cylinders.iter_mut().enumerate() {
            let at = n + STATES * k;
            c.stepped(&state[at..at + STATES], dt);
        }
        if self.rides() {
            let [pos, vel] = self.carrier(state);
            for (k, c) in self.cylinders.iter_mut().enumerate().filter(|(_, c)| !c.ride.along.is_empty()) {
                let on = |of: &[f64]| of.iter().zip(&c.ride.along).map(|(v, a)| v * a).sum::<f64>();
                let (place, speed) = (on(&pos), on(&vel));
                let base = self.inner.base_ride(&state[..n], &c.ride.along, c.direction());
                let [_, faster, booked] = base.map_or([0.0; 3], |(_, beyond)| beyond);
                c.ride.stepped(c.moved(), state[n + STATES * k + V], speed + faster, place + booked, dt);
            }
            self.load(state);
        }
    }
    fn memory(&self) -> Vec<f64> {
        let mut m = self.inner.memory();
        for c in &self.cylinders {
            m.extend(c.track.to_vec());
            m.extend(c.servo.as_ref().map_or([0.0; KEPT], |s| s.kept.to_vec()));
            m.extend(c.ride.kept);
        }
        m.extend(&self.carried);
        m
    }
    fn set_memory(&mut self, memory: &[f64]) {
        const EACH: usize = TRACK + KEPT + RIDDEN;
        let (memory, carried) = memory.split_at(memory.len() - self.carried.len());
        let own = EACH * self.cylinders.len();
        let (inner, own) = memory.split_at(memory.len() - own);
        self.inner.set_memory(inner);
        self.carried.copy_from_slice(carried);
        for (c, m) in self.cylinders.iter_mut().zip(own.chunks(EACH)) {
            c.track = Track::from_slice(m);
            if let Some(s) = &mut c.servo {
                s.kept = Kept::from_slice(&m[TRACK..]);
            }
            c.ride.kept.copy_from_slice(&m[TRACK + KEPT..]);
        }
        if self.rides() {
            self.hand_load();
        }
    }
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        self.inner.set_part_temperatures(rises)
    }
    fn take_fault_energy(&mut self) -> f64 {
        self.inner.take_fault_energy()
    }
    fn loose_states(&self) -> Option<usize> {
        self.inner.loose_states()
    }
    fn breakage(&self) -> Vec<f64> {
        self.inner.breakage()
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        self.inner.set_breakage(breakage)
    }
    /// The machine's, and each cylinder's valve (`valve.<id>`), whose spool sticks where it stands from severity 0.5 up.
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let valve =
            |c: &Cylinder| sim_core::FaultPart { id: format!("valve.{}", c.id), kinds: vec!["stuck"], needs: None };
        self.inner.fault_parts().into_iter().chain(self.cylinders.iter().map(valve)).collect()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        let of = part.strip_prefix("valve.").filter(|_| kind == "stuck");
        match self.cylinders.iter_mut().find(|c| of == Some(c.id.as_str())) {
            Some(c) => c.stuck = severity >= 0.5,
            None => return self.inner.set_fault(part, kind, severity),
        }
        true
    }
    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        self.inner.loose()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        self.inner.loose_mut()
    }
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.inner.resonance_hz(self.own(tool_pose))
    }
    fn mode_shape(&self, tool_pose: &[f64]) -> Option<(f64, Vec<f64>)> {
        let len = self.state_len();
        self.inner.mode_shape(self.own(tool_pose)).map(|(hz, mut shape)| {
            shape.resize(len, 0.0);
            (hz, shape)
        })
    }
    fn modes(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        self.inner.modes(self.own(tool_pose))
    }
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(sim_core::Mode, Vec<f64>)> {
        let mut modes = self.inner.mode_shapes(self.own(tool_pose));
        for (_, shape) in modes.iter_mut().filter(|(_, shape)| !shape.is_empty()) {
            shape.resize(self.state_len(), f64::NAN);
        }
        modes
    }
    fn sway_modes(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        self.inner.sway_modes(self.own(tool_pose))
    }
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        self.inner.trains(self.own(tool_pose))
    }
    fn belt_wraps(&self, tool_pose: &[f64]) -> Vec<f64> {
        self.inner.belt_wraps(self.own(tool_pose))
    }
    fn unreachable(&self, tool_pose: &[f64], slack: f64) -> Option<&'static str> {
        self.inner.unreachable(self.own(tool_pose), slack)
    }
    fn refuses_pick(&self, tool_pose: &[f64]) -> Option<&'static str> {
        self.inner.refuses_pick(self.own(tool_pose))
    }
    fn condition(&self, tool_pose: &[f64]) -> Option<f64> {
        self.inner.condition(self.own(tool_pose))
    }
    fn setpoint_slack(&self) -> f64 {
        self.inner.setpoint_slack()
    }
    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut infos = self.inner.signal_infos();
        let own = self.cylinders.iter().flat_map(|c| {
            c.signal_names().map(move |(name, unit)| {
                SignalInfo::new(
                    format!("cylinder.{}.{name}", c.id),
                    &c.key,
                    &format!("quantity-cylinder-{}", name.replace('_', "-")),
                    unit,
                )
            })
        });
        infos.splice(self.inner_base_signals..self.inner_base_signals, own.collect::<Vec<_>>());
        if self.rides() {
            infos.push(SignalInfo::new(CARRIED, &self.cylinders[0].key, "quantity-loss-power", "W"));
        }
        infos
    }
    fn base_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.base_signals(&state[..self.n()], torque, out);
        for (k, c) in self.cylinders.iter().enumerate() {
            c.signals(self.of(state, k), out);
        }
    }
    fn gear_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.gear_signals(&state[..self.n()], torque, out);
    }
    fn effect_signals(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.effect_signals(&state[..self.n()], torque, out);
        self.carried_power(out);
    }
    fn loss_powers(&self, state: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.inner.loss_powers(&state[..self.n()], torque, out);
        self.carried_power(out);
    }
    /// The machine's scene, and each cylinder at the tool, its front face there: its barrel with the end caps and the valve on
    /// it, the hoses from the valve to both chambers, and its rod, out by the piston's position, with the plate it pushes with.
    fn scene(&self, state: &[f64], out: &mut Scene) {
        use sim_core::draw::{add, apply, facing, hose};
        use sim_core::scene::{Part, Shape};
        let n = self.n();
        self.inner.scene(&state[..n], out);
        let [pose, _] = self.carrier(state);
        let Some(tool) = out.tool.or_else(|| self.inner.scene_point(&pose)) else { return };
        for (k, c) in self.cylinders.iter().enumerate() {
            let x = self.of(state, k)[X];
            let rot = facing(c.direction(), [-c.incline.sin(), 0.0, c.incline.cos()]);
            let at = |along: f64, up: f64| add(tool, apply(&rot, [0.0, along, up]));
            let bore = (c.a1 / std::f64::consts::PI).sqrt();
            let rod = ((c.a1 - c.a2).max(0.04 * c.a1) / std::f64::consts::PI).sqrt();
            let (long, wide) = (c.stroke + 0.05, 2.0 * bore + 0.02);
            let round = |radius: f64, length: f64| Shape::Cylinder { radius, length };
            let mut put = |id, shape: Shape, along: f64, up: f64, color, seen: bool| {
                let part = Part::new(id, shape, at(along, up), color).facing(rot);
                out.parts.push(if seen { part.seen() } else { part });
            };
            put("cylinder-body", round(bore + 0.005, long), -0.5 * long, 0.0, [0.6, 0.65, 0.7], false);
            for along in [-0.009, 0.009 - long] {
                put("cylinder-cap", Shape::Box { size: [wide, 0.018, wide] }, along, 0.0, [0.35, 0.37, 0.42], true);
            }
            put("cylinder-rod", round(rod, long), x + 0.02 - 0.5 * long, 0.0, [0.85; 3], false);
            put("cylinder-plate", round(1.8 * rod, 0.008), x + 0.024, 0.0, [0.3, 0.32, 0.36], true);
            if let Some(oil) = &c.oil {
                self.hydraulics(k, oil, [bore, long, wide], rot, tool, &mut out.parts);
                continue;
            }
            let valve = 0.5 * wide + 0.012;
            put("valve", Shape::Box { size: [0.03, 0.05, 0.024] }, -0.5 * long, valve, [0.15, 0.35, 0.75], true);
            for end in [-0.5, 0.5] {
                let port = -0.5 * long + end * (long - 0.018);
                let way = [
                    at(-0.5 * long + 0.05 * end, valve),
                    at(0.5 * (port - 0.5 * long), valve + 0.02),
                    at(port, 0.5 * wide),
                ];
                hose(&mut out.parts, &way);
            }
        }
    }
    /// The machine's, and what the air pushes each piston out with.
    fn forces(&self, state: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let n = self.n();
        self.inner.forces(&state[..n], torque, out);
        let [pose, _] = self.carrier(state);
        let Some(tool) = self.inner.scene_point(&pose) else { return };
        for (k, c) in self.cylinders.iter().enumerate() {
            let s = self.of(state, k);
            let dir = c.direction();
            let [cap, rod] = c.gas(s)[0];
            let force = (cap - c.ambient) * c.a1 - (rod - c.ambient) * c.a2;
            let pos = std::array::from_fn(|i| tool[i] + (s[X] + 0.02) * dir[i]);
            out.push(sim_core::Arrow { pos, force: dir.map(|d| force * d), owner_key: "force-cylinder" });
        }
    }
    fn stresses(&self, state: &[f64], torque: &[f64], parts: &mut [sim_core::Part]) {
        self.inner.stresses(&state[..self.n()], torque, parts);
    }
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        self.inner.scene_point(self.own(tool_pose))
    }
    fn collision_bodies(&self, state: &[f64]) -> Vec<sim_core::Aabb> {
        self.inner.collision_bodies(&state[..self.n()])
    }
    fn friction_contacts(&self) -> Vec<FrictionContact> {
        self.inner.friction_contacts()
    }
    fn friction_curve(&self, i: usize, speed: f64, load_scale: f64) -> [f64; 3] {
        self.inner.friction_curve(i, speed, load_scale)
    }
    fn friction_rotary(&self, i: usize) -> bool {
        self.inner.friction_rotary(i)
    }
    fn friction_speed_limit(&self, i: usize, motor_speed: &[f64]) -> Option<f64> {
        self.inner.friction_speed_limit(i, motor_speed)
    }
    fn belt_sections(&self) -> Vec<BeltSection> {
        self.inner.belt_sections()
    }
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        self.inner.thermal_parts()
    }
    fn thermal_values(&self, id: &str) -> Option<(f64, f64)> {
        self.inner.thermal_values(id)
    }
    fn behind_gearbox_efficiency(&self, motor: usize) -> f64 {
        self.inner.behind_gearbox_efficiency(motor)
    }
    fn motor_linear(&self, motor: usize) -> bool {
        self.inner.motor_linear(motor)
    }
    fn motor_flux_loss(&self, state: &[f64]) -> Vec<f64> {
        self.inner.motor_flux_loss(&state[..self.n()])
    }
    fn scale_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.scale_state(&state[..self.n()], self.own_mut(pos), self.own_mut(vel));
        self.rods(state, pos, vel);
    }
    fn rigid_checks(&self, tool_pos: &[f64], tool_vel: &[f64], tool_acc: &[f64], out: &mut Vec<f64>) {
        let at = out.len();
        self.inner.rigid_checks(self.own(tool_pos), self.own(tool_vel), self.own(tool_acc), out);
        // The cylinders' checks (`rating_checks`): not the plan's.
        if out.len() > at {
            out.extend(self.cylinders.iter().flat_map(|c| c.checks()).map(|_| f64::NAN));
        }
    }
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        if !self.rides() {
            return self.inner.set_tool_force(force);
        }
        // Beside the cylinders' own (`load`), held as the last step left them. On more coordinates than the tool's axes
        // those take the state to place, so there the push waits for the step's end, 62.5 us.
        self.push = force.to_vec();
        if force.len() == self.inner.axes().len() {
            self.load(&[]);
        }
        true
    }
    fn set_axis_force(&mut self, force: &[f64]) -> bool {
        self.inner.set_axis_force(&force[..self.inner.axes().len()])
    }
    fn axis_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.tool_state(state, pos, vel);
        self.inner.axis_state(&state[..self.n()], self.own_mut(pos), self.own_mut(vel))
    }
    fn axis_drive(&self, tool_pose: &[f64]) -> Option<sim_core::AxisDrive> {
        let mut drive = self.inner.axis_drive(self.own(tool_pose))?;
        // No motor moves a cylinder's axis; its give is its loop's, not a transmission's.
        for _ in &self.driven {
            drive.moves.push(vec![0.0; self.motors().len()]);
            drive.compliance.iter_mut().for_each(|row| row.push(0.0));
            drive.compliance.push(vec![0.0; drive.compliance.len() + 1]);
        }
        Some(drive)
    }
    fn contact_axes(&self) -> usize {
        self.inner.contact_axes()
    }
    fn contact_state(&self, state: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        self.inner.contact_state(&state[..self.n()], pos, vel)
    }
    fn contact_placed(&self, state: &[f64], at: &[f64], out: &mut Vec<f64>) {
        let n = self.n();
        self.inner.contact_placed(&state[..n], at, out);
        out.extend_from_slice(&state[n..]);
    }
    fn push_substeps(&self) -> u32 {
        self.inner.push_substeps()
    }
    fn fault_event(&mut self, state: &mut [f64], part: &str, kind: &str, severity: f64) {
        let n = self.n();
        self.inner.fault_event(&mut state[..n], part, kind, severity)
    }
    fn modes_small_amplitude(&self, tool_pose: &[f64]) -> Vec<sim_core::Mode> {
        self.inner.modes_small_amplitude(self.own(tool_pose))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Rk4;

    /// A cylinder hanging down (-90 degrees) from a carriage on a horizontal x pushes at right angles to it (cos =
    /// 6e-17), and to a horizontal y: carried. At 0 degrees it pushes along x, at 45 degrees partly along it; -90 pushes
    /// along a vertical z, and along an x inclined by 30 degrees (sin 30 of it); a rotary axis is named first.
    #[test]
    fn a_cylinder_along_a_carrying_axis_is_found() {
        let axis = |id: &str, d: Option<[f64; 3]>| (id.to_string(), d);
        let (x, y, z) =
            (axis("x", Some([1.0, 0.0, 0.0])), axis("y", Some([0.0, 1.0, 0.0])), axis("z", Some([0.0, 0.0, 1.0])));
        let down = -std::f64::consts::FRAC_PI_2;
        assert_eq!(along_carrying_axis(down, &[x.clone(), y.clone()]), None);
        assert_eq!(along_carrying_axis(0.0, &[y.clone(), x.clone()]), Some("x"));
        assert_eq!(along_carrying_axis(0.25 * std::f64::consts::PI, std::slice::from_ref(&x)), Some("x"));
        assert_eq!(along_carrying_axis(down, &[x, y.clone(), z]), Some("z"));
        let tilted = axis("x", Some([30f64.to_radians().cos(), 0.0, 30f64.to_radians().sin()]));
        assert_eq!(along_carrying_axis(down, &[tilted]), Some("x"));
        assert_eq!(along_carrying_axis(0.0, &[axis("x", Some([1.0, 0.0, 0.0])), axis("c", None)]), Some("c"));
    }

    /// A DSBC-32-like cylinder from `TABLE` (32 mm bore, 12 mm rod: A1 = 8.0425e-4 m2, A2 = 6.9115e-4 m2, 100 mm
    /// stroke, 0.5 kg, dead volumes 5 cm3, 6 bar gauge), horizontal, without friction and cushions unless `changes` say.
    fn cylinder(changes: &[&str], h: f64) -> Cylinder {
        Cylinder::from_config(&config(false, changes), "z", "cylinder", "c", h).unwrap()
    }

    /// The config of `cylinder`, with seal friction and cushions on or off.
    fn config(on: bool, changes: &[&str]) -> Config {
        let mut cfg = Config::parse(&format!(
            "format_version = 1\n[effects]\ngravity = true\npayload = true\ncylinder_friction = {on}\ncylinder_cushion = {on}\ncylinder_reaction = {on}\n[c]\n{TABLE}{}{}",
            servo::VALVE_TABLE,
            servo::LOOP_TABLE
        ))
        .unwrap();
        for change in changes {
            cfg.set_text(change).unwrap();
        }
        cfg
    }

    /// Integrates the cylinder alone with the spool at `spool` for `seconds` in steps of `h`, calling `each` after every
    /// step with the time and the state.
    fn run(c: &Cylinder, s: &mut [f64], spool: f64, h: f64, seconds: f64, mut each: impl FnMut(f64, &[f64])) {
        let mut rk = Rk4::new(STATES);
        for k in 0..(seconds / h).round() as usize {
            rk.step(|y, dy| c.derivatives_with(y, spool, dy), s, h);
            each((k + 1) as f64 * h, s);
        }
    }

    fn rest(c: &Cylinder, spool: f64) -> Vec<f64> {
        let mut s = Vec::new();
        c.rest(spool, &mut s);
        s
    }

    fn near(a: f64, b: f64, tol: f64, what: &str) {
        assert!((a - b).abs() <= tol * b.abs(), "{what}: {a} against {b} (tolerance {tol})");
    }

    /// The MPYE-5-1/8-LF of the servo axis (C 1.65, b 0.12, 95 Hz, damping 0.7) on a tube of C 3.0 by hand. 1 - 2 * 0.49 =
    /// 0.02, so w = 2 pi 95 / sqrt(0.02 + sqrt(1.0004)) = 596.903 / 1.010050 = 590.96 1/s, and a step of 1 % is 70.7 % (-3 dB)
    /// of its height at 95 Hz. At 0.55 of the travel, 0.1 overlapped, an edge is half open: C 0.825 behind it the tube's 3,
    /// (0.825^-3 + 3^-3)^(-1/3) = 0.819359, b = 1 - 0.88 C^2 (1 / 0.825^2 + 1 / 3^2) = 0.0663502. Into a chamber at the atmosphere
    /// (r = 101325 / 701325 = 0.144477, psi 0.996493) it lets 0.819359e-8 * 701325 * 1.185 * 0.996493 = 6.78556e-3 kg/s, as
    /// much as the like edge of the other side lets out of a chamber at the supply's level. Within the overlap nothing flows; with an underlap of 0.05 all four edges are open by 0.05 / 1.05 at
    /// the centre and air runs straight through.
    #[test]
    fn a_proportional_valve_meters_by_its_spool_s_place() {
        let valve = [
            "c.valve = \"proportional\"",
            "c.valve_c_dm3_s_bar = 1.65",
            "c.valve_b = 0.12",
            "c.valve_bandwidth_hz = 95.0",
            "c.valve_overlap = 0.1",
            "c.tube_c_dm3_s_bar = 3.0",
            "c.tube_b = 0.12",
            "c.throttle_extend_c_dm3_s_bar = 1e4",
            "c.throttle_retract_c_dm3_s_bar = 1e4",
        ];
        let c = cylinder(&valve, 1e-5);
        let spool = c.spool.unwrap();
        near(spool.omega(), 590.96, 1e-5, "the spool's frequency");
        // Chamber 1 at the atmosphere, chamber 2 at the supply, at rest: what a full stroke back has left.
        let s = rest(&c, -1.0);
        let f = c.flows(&s, 0.55);
        near(f.into[0], 6.78556e-3, 1e-5, "into chamber 1");
        near(-f.into[1], 6.78556e-3, 1e-5, "out of chamber 2");
        assert!(c.flows(&s, 0.1).into == [0.0; 2] && c.flows(&s, -0.09).into == [0.0; 2]);
        for (overlap, o) in [(0.1, 0.5), (0.1, -0.02), (-0.05, 0.03), (-0.05, -0.6), (0.0, 0.2)] {
            let mut one = spool;
            one.overlap = overlap;
            let y = one.place(o);
            assert!((one.opening(y) - one.opening(-y) - o).abs() < 1e-12, "{overlap}: {o} at {y}");
        }
        let mut under = spool;
        under.overlap = -0.05;
        assert!((under.opening(0.0) - 0.05 / 1.05).abs() < 1e-12);

        // Its spool driven at 95 Hz by 1 %: the height it settles at. The piston, of 1e9 kg, stays.
        let c = cylinder(&[&valve[..], &["c.moved_mass_kg = 1e9"]].concat(), 1e-5);
        let (mut s, mut rk, mut highest) = (rest(&c, 0.0), Rk4::new(STATES), 0f64);
        for k in 0..20_000 {
            let t = (k as f64 + 0.5) * 1e-5;
            rk.step(|y, dy| c.derivatives_with(y, 0.01 * (std::f64::consts::TAU * 95.0 * t).sin(), dy), &mut s, 1e-5);
            highest = highest.max(if t > 0.1 { s[SPOOL] } else { 0.0 });
        }
        near(highest, 0.01 / 2f64.sqrt(), 2e-3, "the height at the limit frequency");
    }

    /// The level of the chambers behind a closed centre and the piston's frequency on it, by hand: with b = 0.3 the
    /// edges let as much in as out where sqrt(1 - ((r - 0.3) / 0.7)^2) = r (the exhaust choked), r = p / ps: r^2 (1 + 0.49)
    /// = 0.6 r + 0.4, r = 0.757216, 531054 Pa. At right angles to its weight the forces balance at p1 = (2 p A2 + pa Ar) /
    /// (A1 + A2) with the rod's Ar = 1.13097e-4 m^2: 498554 Pa, p2 = 563555 Pa. In mid-stroke V1 = 45.212e-6 and V2 = 39.558e-6 m^3:
    /// w0^2 = 1.4 (p1 A1^2 / V1 + p2 A2^2 / V2) / 0.5 kg = 39025.7 1/s^2, 31.44 Hz. Left to ring there on closed ports without
    /// friction and without heat to the walls, the piston keeps that time.
    #[test]
    fn the_piston_rings_at_the_frequency_the_loop_reckons_with() {
        let c = cylinder(&["c.valve = \"proportional\"", "c.valve_b = 0.3", "c.heat_transfer_w_k = 0.0"], 1e-5);
        let p = c.level();
        near(0.5 * (p[0] + p[1]), 531054.0, 1e-5, "mean level");
        near(p[0], 498554.0, 1e-5, "cap side");
        near(c.spring(0.05, p), 39025.7, 1e-4, "w0^2");
        let mut s = Vec::new();
        c.still(0.05, p, &mut s);
        s[V] = 1e-3;
        let (mut crossings, mut last) = (Vec::new(), 0.0);
        run(&c, &mut s, 0.0, 1e-5, 0.4, |t, s| {
            if last < 0.05 && s[X] >= 0.05 {
                crossings.push(t);
            }
            last = s[X];
        });
        let turns = (crossings.len() - 1) as f64;
        near(turns / (crossings.last().unwrap() - crossings[0]), 31.44, 2e-3, "the ringing");
    }

    /// A leak past the piston seal, by hand: with chamber 1 at the supply (7.01325 bar) and chamber 2 at the atmosphere (1.01325
    /// bar), both at 293.15 K, a closed valve and a piston at rest, C = 0.1 dm3/(s bar) = 1e-9 m3/(s Pa) passes
    /// m = C rho0 (p1 - p2) = 1e-9 * 1.185 * 6e5 = 7.11e-4 kg/s from 1 to 2 and carries c_p T m = 1004.7 * 293.15 * m = 209.4 W
    /// of enthalpy with it. Without the leak nothing moves; with it the chambers' mass and energy change by equal and opposite
    /// amounts (no heat, no work, no flow in).
    #[test]
    fn a_leak_passes_air_between_the_chambers_by_the_hand_calculated_rate_and_loses_no_energy() {
        let rates = |leak: f64| {
            let c = cylinder(&[&format!("c.seal_leak_c_dm3_s_bar = {leak}"), "c.heat_transfer_w_k = 0.0"], 1e-5);
            let s = rest(&c, 1.0);
            let mut out = vec![0.0; STATES];
            c.derivatives_with(&s, 0.0, &mut out);
            out
        };
        let none = rates(0.0);
        assert!(none[M1] == 0.0 && none[M2] == 0.0 && none[U1] == 0.0 && none[U2] == 0.0, "{none:?}");
        let out = rates(0.1);
        let m = 1.0e-9 * RHO0 * 6.0e5;
        near(-out[M1], m, 1e-9, "mass out of chamber 1");
        near(out[M2], m, 1e-9, "mass into chamber 2");
        near(-out[U1], CP * T0 * m, 1e-9, "enthalpy out of chamber 1");
        assert!((out[U1] + out[U2]).abs() < 1e-9 * out[U2].abs() && (out[M1] + out[M2]).abs() < 1e-12 * out[M2].abs());
    }

    /// The same leak left to itself in closed chambers (no heat transfer, a piston of 1e12 kg that stays where it is: no work): the pressures meet, and the air
    /// and the energy in the two chambers together are what they were.
    #[test]
    fn a_leak_equalises_the_chambers_and_keeps_their_air_and_energy() {
        let c =
            cylinder(&["c.seal_leak_c_dm3_s_bar = 2.0", "c.heat_transfer_w_k = 0.0", "c.moved_mass_kg = 1e12"], 1e-4);
        let mut s = rest(&c, 1.0);
        let (mass, energy, gap) = (s[M1] + s[M2], s[U1] + s[U2], c.gas(&s)[0][0] - c.gas(&s)[0][1]);
        let mut rk = Rk4::new(STATES);
        for _ in 0..300_000 {
            rk.step(|y, dy| c.derivatives_with(y, 0.0, dy), &mut s, 1e-4);
        }
        let p = c.gas(&s)[0];
        assert!((p[0] - p[1]).abs() < 1e-3 * gap, "{p:?}");
        near(s[M1] + s[M2], mass, 1e-10, "air");
        near(s[U1] + s[U2], energy, 1e-6, "energy");
    }

    /// The theoretical force p A at 6 bar gauge: extending 6e5 Pa * pi 0.016^2 = 482.5 N, retracting 6e5 Pa *
    /// (8.0425e-4 - 1.1310e-4) m2 = 414.7 N; Festo prints 483 N and 415 N for the DSBC-32 (catalog/festo/cylinders_dsbc.csv).
    #[test]
    fn the_theoretical_force_is_p_a_on_both_sides() {
        let c = cylinder(&[], 1e-5);
        let (ps, pa) = (c.supply, c.ambient);
        near(c.pressure_force([ps, pa]), 482.549, 1e-5, "extending");
        near(-c.pressure_force([pa, ps]), 414.690, 1e-5, "retracting");
        near(c.a1, 8.04248e-4, 1e-5, "A1");
        near(c.a2, 6.91150e-4, 1e-5, "A2");
    }

    /// ISO 6358 by hand: C = 1 dm3/(s bar) = 1e-8 m3/(s Pa) from 7.01325 bar into the atmosphere (ratio 0.144 < b = 0.3,
    /// choked): 1e-8 * 7.01325e5 * 1.185 = 8.3107e-3 kg/s at 293.15 K; at a ratio of 0.65, psi = sqrt(1 - (0.35 /
    /// 0.7)^2) = 0.86603 of it; at 0.9975 (the straight end) psi(0.995) / 2.
    #[test]
    fn the_flow_through_a_conductance_is_choked_below_b_and_elliptic_above() {
        let f = Flow::new(1.0, 0.3);
        near(f.mass_flow(7.01325e5, T0, 1.01325e5), 8.31070e-3, 1e-5, "choked");
        near(f.mass_flow(1e6, T0, 6.5e5) / f.mass_flow(1e6, T0, 1e5), 0.866025, 1e-6, "subsonic");
        near(psi(0.9975, 0.3), 0.5 * psi(0.995, 0.3), 1e-12, "straight end");
        assert_eq!(f.mass_flow(1e5, T0, 2e5), 0.0);
        // Series: two equal elements C = (2 C^-3)^(-1/3) = 0.7937 C, b = 1 - 0.63 * (0.7 + 0.7) = 0.1181.
        let s = Flow::series(&[f, f]);
        near(s.c / f.c, 0.793701, 1e-6, "series C");
        near(s.b, 1.0 - 0.793701f64.powi(2) * 1.4, 1e-5, "series b");
    }

    /// The meter-out throttled steady speed by hand: with the rod side's throttle choked, the mass that leaves it,
    /// C p2 rho0 sqrt(T0 / T2), is the mass the shrinking chamber pushes out, p2 A2 v / (R T2), so
    /// v = C rho0 R sqrt(T0 T2) / A2, whatever p2: at T2 = T0, 1e-9 * 1.185 * 287.058 * 293.15 / 6.9115e-4 = 0.14428
    /// m/s for C = 0.1 dm3/(s bar). Here the throttle is in series with a valve and a tube of 5 (C 0.1 times
    /// (1 + 2 0.1^3 / 5^3)^(-1/3), 5e-6 less) and works against 50 N: p2 = (p1 A1 - p_atm (A1 - A2) - 50) / A2 = 7.27 bar, the
    /// ratio 0.14 to the atmosphere, choked. The heat transfer (20 W/K) holds the rod side near T0. Measured over the
    /// middle of a 300 mm stroke, within 1 %.
    #[test]
    fn a_meter_out_throttled_cylinder_runs_at_the_choked_flow_s_speed() {
        let h = 1e-5;
        let c = cylinder(
            &[
                "c.stroke_m = 0.3",
                "c.valve_c_dm3_s_bar = 5.0",
                "c.tube_c_dm3_s_bar = 5.0",
                "c.throttle_extend_c_dm3_s_bar = 0.1",
                "c.load_force_n = 50.0",
                "c.heat_transfer_w_k = 20.0",
            ],
            h,
        );
        let mut s = rest(&c, -1.0);
        let (mut at, mut speeds) = (Vec::new(), Vec::new());
        run(&c, &mut s, 1.0, h, 3.0, |_, s| {
            if (0.1..0.2).contains(&s[X]) {
                at.push(s[X]);
                speeds.push(s[V]);
            }
        });
        assert!(!speeds.is_empty(), "the piston never got to the middle");
        let mean = speeds.iter().sum::<f64>() / speeds.len() as f64;
        let expected = c.outflow[1].c * RHO0 * R * T0 / c.a2;
        near(expected, 0.144279, 1e-4, "hand speed");
        near(mean, expected, 0.01, "steady speed");
    }

    /// The piston on its two air springs, both chambers closed (a 5/3 valve's centre) at mid-stroke: the stiffness
    /// n (p1 A1^2 / V1 + p2 A2^2 / V2), with p2 = 5 bar and p1 = (p2 A2 + p_atm (A1 - A2)) / A1 = 4.4394 bar balancing it,
    /// V1 = 5e-6 + A1 0.05 = 4.5212e-5 m3, V2 = 3.9558e-5 m3: 12389 N/m times n. Adiabatic (no heat transfer) n = 1.4,
    /// sqrt(1.4 * 12389 / 0.5) / 2 pi = 29.64 Hz; with a heat transfer quick against the period (500 W/K: a time
    /// constant of 0.34 ms) isothermal, n = 1, 25.05 Hz. Measured from the zero crossings of the speed over 1 s.
    #[test]
    fn the_air_springs_ring_at_the_hand_frequency_adiabatic_and_isothermal() {
        let h = 1e-5;
        for (heat, n, hz) in [(0.0, KAPPA, 29.64), (500.0, 1.0, 25.05)] {
            let c = cylinder(&["c.valve = \"5/3\"", &format!("c.heat_transfer_w_k = {heat}")], h);
            let x = 0.5 * c.stroke;
            let v = c.volumes(x);
            let p2 = 5e5;
            let p1 = (p2 * c.a2 + c.ambient * (c.a1 - c.a2)) / c.a1;
            let stiffness = n * (p1 * c.a1 * c.a1 / v[0] + p2 * c.a2 * c.a2 / v[1]);
            let expected = (stiffness / c.mass).sqrt() / std::f64::consts::TAU;
            near(expected, hz, 2e-3, "hand frequency");
            let mut s = vec![0.0; STATES];
            (s[X], s[V]) = (x, 1e-3);
            (s[M1], s[U1]) = (p1 * v[0] / (R * T0), p1 * v[0] / (KAPPA - 1.0));
            (s[M2], s[U2]) = (p2 * v[1] / (R * T0), p2 * v[1] / (KAPPA - 1.0));
            let (mut crossings, mut last, mut before) = (Vec::new(), s[V], 0.0);
            run(&c, &mut s, 0.0, h, 1.0, |t, s| {
                if last > 0.0 && s[V] <= 0.0 {
                    crossings.push(before + h * last / (last - s[V]));
                }
                (last, before) = (s[V], t);
            });
            let measured = (crossings.len() - 1) as f64 / (crossings[crossings.len() - 1] - crossings[0]);
            near(measured, expected, 0.02, &format!("frequency with {heat} W/K"));
        }
    }

    /// Air for a double stroke by hand: each chamber goes from the atmosphere at its dead volume to the supply at its
    /// full volume, m = (p_s (V0 + A s) - p_atm V0) / (R T): cap side (7.01325e5 * 8.5425e-5 - 1.01325e5 * 5e-6) /
    /// (287.058 * 293.15) = 7.0591e-4 kg, rod side (7.01325e5 * 7.4115e-5 - 0.5066) / 84152 = 6.1166e-4 kg; 1.31757e-3 kg,
    /// 1.1119 l (ANR, 1.185 kg/m3). The air settles back to the wall's temperature in the dwells; stiff stops keep
    /// their give out of the volumes.
    #[test]
    fn a_double_stroke_draws_the_hand_air_consumption() {
        let h = 1e-5;
        let c = cylinder(
            &["c.heat_transfer_w_k = 2.0", "c.stop_stiffness_n_m = 1.0e8", "c.stop_damping_n_s_m = 2000.0"],
            h,
        );
        let mut s = rest(&c, -1.0);
        run(&c, &mut s, 1.0, h, 2.0, |_, _| {});
        assert!(s[X] > c.stroke - 1e-4, "not extended: {}", s[X]);
        run(&c, &mut s, -1.0, h, 2.0, |_, _| {});
        assert!(s[X] < 1e-4, "not retracted: {}", s[X]);
        let full = |a: f64, dead: f64| (c.supply * (dead + a * c.stroke) - c.ambient * dead) / (R * T0);
        let expected = full(c.a1, c.dead[0]) + full(c.a2, c.dead[1]);
        near(expected, 1.31757e-3, 1e-4, "hand mass");
        near(s[AIR], expected, 0.005, "air drawn");
        near(s[AIR] / RHO0 * 1e3, 1.1119, 0.006, "normal litres");
    }

    /// A closed volume filled through a conductance, adiabatic: while choked (p <= b p_s) the flow is the constant
    /// C p_s rho0 and dp/dt = kappa R T_s mdot / V, so it takes t = (b p_s - p_atm) V / (kappa R T_s mdot). The piston
    /// is held in its stop by a load of 1e5 N, far beyond the force: the stop (1e8 N/m) gives 1 mm under it, so the cap
    /// side's volume is the dead volume, 50 cm3, less A1 * 1 mm: 4.920e-5 m3 (the pressure moves it by 0.01 % more).
    /// The path is valve and tube (C 1 and 2, b 0.3 and 0.4: C = 0.9615 dm3/(s bar), b = 1 - 0.9245 (0.7 + 0.6 / 4) =
    /// 0.2142): (0.2142 * 7.01325e5 - 1.01325e5) * 4.920e-5 / (1.4 * 287.058 * 293.15 * 7.9906e-3 kg/s) = 2.555 ms.
    #[test]
    fn filling_a_closed_volume_takes_the_closed_form_time_while_choked() {
        let h = 2e-6;
        let c = cylinder(
            &[
                "c.dead_volume_cap_m3 = 5.0e-5",
                "c.load_force_n = 1.0e5",
                "c.stop_stiffness_n_m = 1.0e8",
                "c.heat_transfer_w_k = 0.0",
            ],
            h,
        );
        let mut s = rest(&c, -1.0);
        let volume = c.volumes(s[X])[0];
        let mdot = c.inflow.mass_flow(c.supply, T0, c.ambient);
        let expected = (c.inflow.b * c.supply - c.ambient) * volume / (KAPPA * R * T0 * mdot);
        near(expected, 2.555e-3, 2e-3, "hand time");
        let (mut found, mut before) = (None, (0.0, c.gas(&s)[0][0]));
        run(&c, &mut s, 1.0, h, 0.01, |t, s| {
            let p = c.gas(s)[0][0];
            let target = c.inflow.b * c.supply;
            if found.is_none() && p >= target {
                found = Some(before.0 + h * (target - before.1) / (p - before.1));
            }
            before = (t, p);
        });
        near(found.unwrap(), expected, 0.005, "time to b p_s");
    }

    /// Energy conservation with the chambers closed (a 5/3 valve's centre), adiabatic and without friction: the gas's
    /// internal energy and the mechanical energy (kinetic, gravity, the atmosphere's work on the rod, the stops)
    /// together stay within 1e-9 of the gas's energy over 1 s of the piston bouncing on its air springs, vertical. The
    /// stops' dampers are off: they take energy whenever the piston touches a stop.
    #[test]
    fn a_closed_cylinder_keeps_its_energy() {
        let h = 1e-5;
        let changes =
            ["c.valve = \"5/3\"", "c.heat_transfer_w_k = 0.0", "c.incline_deg = 90.0", "c.stop_damping_n_s_m = 0.0"];
        let c = cylinder(&changes, h);
        // Mid-stroke at 3 and 4 bar, at 0.5 m/s: it swings on its air springs, into the stops and out.
        let mut s = vec![0.0; STATES];
        let v = c.volumes(0.5 * c.stroke);
        (s[X], s[V]) = (0.5 * c.stroke, 0.5);
        (s[M1], s[U1]) = (3e5 * v[0] / (R * T0), 3e5 * v[0] / (KAPPA - 1.0));
        (s[M2], s[U2]) = (4e5 * v[1] / (R * T0), 4e5 * v[1] / (KAPPA - 1.0));
        let total = |s: &[f64]| c.mechanical_energy(s) + c.gas_energy(s);
        let start = total(&s);
        let (mut worst, mut lowest) = (0f64, c.stroke);
        run(&c, &mut s, 0.0, h, 1.0, |_, s| {
            worst = worst.max((total(s) - start).abs());
            lowest = lowest.min(s[X]);
        });
        assert!(worst < 1e-9 * c.gas_energy(&s), "drifted by {worst} J");
        assert!(lowest < c.stroke - 1e-3, "the piston never left the stop");
    }

    /// The open system's balance in place of energy conservation (the suite's check is for a closed one): over an extend
    /// and a retract stroke with friction, cushions and heat transfer, the change of the gas's and the mechanical
    /// energy equals the enthalpy from the supply less that to the exhaust, plus the heat from the wall, less what the
    /// seals and the stops' dampers took, within 1e-6 of the enthalpy drawn.
    #[test]
    fn the_enthalpy_flows_balance_the_energy_of_an_open_cylinder() {
        let h = 1e-5;
        let cfg = config(true, &["c.incline_deg = -90.0", "c.load_force_n = 30.0", "c.heat_transfer_w_k = 0.3"]);
        let c = Cylinder::from_config(&cfg, "z", "cylinder", "c", h).unwrap();
        assert!(c.seal.is_some() && c.cushion > 0.0);
        let mut s = rest(&c, -1.0);
        let stored = |s: &[f64]| c.mechanical_energy(s) + c.gas_energy(s);
        let start = stored(&s);
        for spool in [1.0, -1.0] {
            run(&c, &mut s, spool, h, 1.5, |_, _| {});
        }
        let flows = s[H_IN] - s[H_OUT] + s[HEAT] - s[LOSS];
        let off = stored(&s) - start - flows;
        assert!(s[LOSS] > 0.0 && s[H_IN] > 0.0);
        assert!(off.abs() < 1e-6 * s[H_IN], "off by {off} J of {} J drawn", s[H_IN]);
    }

    /// Halving the step changes the stroke time by less than 1 % (and much less): a full extend stroke with cushions and
    /// friction at the simulation's sub-step (62.5 us / 4) and at half of it.
    #[test]
    fn the_stroke_time_converges_with_the_step() {
        let time = |h: f64| {
            let c = Cylinder::from_config(&config(true, &["c.incline_deg = -90.0"]), "z", "cylinder", "c", h).unwrap();
            let mut s = rest(&c, -1.0);
            let mut arrived = None;
            run(&c, &mut s, 1.0, h, 2.0, |t, s| {
                if arrived.is_none() && s[X] >= c.stroke - c.sensor_band {
                    arrived = Some(t);
                }
            });
            arrived.expect("never arrived")
        };
        let (coarse, fine) = (time(62.5e-6 / 4.0), time(62.5e-6 / 8.0));
        assert!((coarse - fine).abs() < 0.01 * fine, "{coarse} s against {fine} s");
    }

    /// A dead volume so small that the flow law's straight end is stiffer than the step can integrate is refused by
    /// name, not run into NaN: 1e-9 m3 with the default flows needs a sub-step below about 0.1 us.
    #[test]
    fn a_cylinder_too_stiff_for_the_step_is_refused() {
        let cfg = config(true, &["c.dead_volume_rod_m3 = 1.0e-9"]);
        let error = Cylinder::from_config(&cfg, "z", "cylinder", "c", 62.5e-6 / 4.0).unwrap_err();
        assert_eq!(error.key(), "error-cylinder-unstable");
        assert!(error.detail().contains("flow"), "{}", error.detail());
    }

    /// The energy judged against the cushion's rating at 0.2 m/s into the 17 mm cushion with m = moved mass is the
    /// kinetic m v^2 / 2 alone (the vendor's rule), whichever way the weight acts: hanging 1 kg gives 0.02 J (m g L =
    /// 0.1667 J of weight work is not added), extending upwards and retracting down likewise.
    #[test]
    fn the_cushion_energy_is_the_kinetic_energy_whichever_way_the_weight_acts() {
        let entering = |incline: &str, spool: f64, x: f64| {
            let mut c = cylinder(&[incline], 1e-5);
            c.cushion = 0.017;
            c.track.spool = spool;
            c.track.cushioned = 0.0;
            let mut s = rest(&c, spool);
            (s[X], s[V]) = (x, 0.2 * spool);
            c.stepped(&s, 1e-5);
            (c.track.impact_energy, c.mass + c.payload)
        };
        let (down, m) = entering("c.incline_deg = -90.0", 1.0, 0.1 - 0.0169);
        near(down, 0.5 * m * 0.04, 1e-9, "extending down");
        let (up, m) = entering("c.incline_deg = 90.0", 1.0, 0.1 - 0.0169);
        near(up, 0.5 * m * 0.04, 1e-9, "extending up");
        let (retract, m) = entering("c.incline_deg = 90.0", -1.0, 0.0169);
        near(retract, 0.5 * m * 0.04, 1e-9, "retracting down");
    }
}
