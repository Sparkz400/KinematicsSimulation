//! A winder and unwinder with a dancer, as in film, paper and foil converting: a web runs from an unwind roll down
//! over a dancer roller and up to a rewind roll, at a line speed, under a tension. Both rolls are centre-driven, each by
//! a servo motor through a gearbox of ratio i; the dancer is a roller on a vertical slide, pushed down by a pneumatic
//! cylinder (its force the tension setpoint, `dancer`), and its position is the measured value of the tension loop.
//!
//! The tool axis is the line position L (m): the web wound onto the rewind roll since it was empty, which is the web
//! paid out by the unwind roll since it was full when the dancer stands in the middle. So L = 0 has the unwind full and
//! the rewind on its core, L = the roll's capacity the other way round, and every pose is a pair of radii. The axis runs
//! over a stretch of the roll (`roll.run_from_m`, `roll.run_m`): a run takes metres of a roll of hundreds.
//!
//! Rolls: a roll of web of thickness h on a core of radius r_c gains h per turn, so its radius is linear in its angle
//! (an Archimedean spiral), r = r_c + h phi / (2 pi) for the rewind and r = r_f - h phi / (2 pi) for the unwind, and
//! r^2 = r_c^2 + h s / pi with s the web on it: s(phi) = phi (r_c + r) / 2. Its inertia is the web's, a thick-walled
//! cylinder, 1/2 rho w pi (r^4 - r_c^4), plus core and shaft, plus the motor's rotor and the gearbox's input through
//! the ratio, i^2 J_m: the reflected inertia changes over a run by r^4, the torque for a tension by r.
//!
//! A roll that gains or loses web at its surface, where the web moves with the roll's surface, gets no torque from the
//! web's mass flow: J dw/dt = sum of the torques (not d(J w)/dt). Unwind: J_u w_u' = i (tau_u - friction) + T1 r_u;
//! rewind: J_r w_r' = i (tau_r - friction) - T2 r_r. Kinetic energy is carried from one roll to the other with the
//! web (1/2 lambda v^3 per second each way, lambda = rho w h), booked with the web's transport (`power.web_transport`).
//!
//! The web (effects.web_stretch): two spans, unwind to dancer and dancer to rewind, of length L_k0 + y (y the dancer's
//! travel down from the middle; each span is vertical, so both lengthen by y), each holding M_k of web unstretched.
//! Its tension T = EA (L / M - 1) while L > M, plus the material damping EA tau dE/dt, and 0 while slack. The web
//! carries its strain from span to span: what leaves a span leaves at its strain, so
//!   dM1/dt = v_u / (1 + eps_0) - v_d / (1 + eps_1),   dM2/dt = v_d / (1 + eps_1) - v_r / (1 + eps_2),
//! eps_0 the strain the unwind roll was wound at (`roll.wound_tension_n`), v_d the dancer roller's surface speed, and
//! upwind in the other direction (backwards the rewind gives off web at the tension setpoint's strain). To first order
//! in the strains this is the span equation L dT2/dt = EA (v2 - v1) + v1 T1 - v2 T2 plus EA dL/dt; the form here keeps
//! the web's length exactly: what leaves the unwind arrives at the rewind plus what the spans store. The span's
//! length change with the rolls' radii (the web leaves each roll over a fixed idler, whose inertia and drag are left out) is left out, and the
//! web's own mass in the spans.
//!
//! The dancer roller turns with the web (no slip) with its own inertia and bearing drag: J_d w_d' = R (T2 - T1) -
//! drag; the dancer's slide carries it with its mass, its friction and its stops (effects.hard_stops):
//! m y'' = F_cyl - k_air y + m g - T1 - T2 - friction. The cylinder's force is set so that it holds the tension
//! setpoint, F_cyl = 2 T_set - m g (the dancer's own weight taken off, as dancer controls do), with the taper
//! T_set(r) = T0 (1 - k (1 - r_c / r)) over the rewind's radius (effects.tension_taper).
//!
//! The rigid model (effects.web_stretch off): the web does not stretch, so the dancer stands at half of what the unwind
//! paid out more than the rewind took up, y = (s_u - s_r) / 2, and the roller turns at (v_u + v_r) / (2 R); the two
//! tensions follow from the dancer's and the roller's balance (`Winder::eval`).
//!
//! Control, as such drives are run, with the controller's own loops: both motors follow the line position by
//! electronic gearing (the inverse kinematics: the angles of the line position at the radii computed from the wound
//! length, so the speed setpoint is i v / r), with the tension's torque and the roll's inertia fed forward
//! (T r / i and J(r) w' / i plus the rotor's, `feedforward_torque_moving`). The dancer's position loop (`dancer.position
//! _loop`), a PI as a winder's technology controller runs it, trims the unwind: its speed trim, integrated, is web the
//! unwind pays out beyond the line position, which `inverse` adds to the unwind's wound length, so the unwind runs on
//! the line speed over its radius plus the trim, its radius following the web it gave, and its position loop holds the
//! integral of that. Of a state the line position is the mean of the two rolls' (`tool_state`), the unwind's less the
//! trim: in the rigid model the web's travel at the dancer roller.
//!
//! Gearboxes: rigid, with their efficiency (effects.gearbox_efficiency), no-load drag (effects.gearbox_drag) and, with
//! effects.thermal_feedback, both at their temperature; each motor has a holding brake (effects.holding_brake) that keeps
//! the roll, and with it the tension, while the drives are off.

use sim_components::mech::{GearDrag, Gearbox, HoldingBrake, ThermalFeedback};
use sim_core::{
    AxisInfo, Config, ConfigError, ENERGY_PARTS, FrameMomentum, LOSS_PREFIX, Label, Machine, MachineEntry, Mode,
    MotorInfo, Part, RatingCheck, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};
use std::f64::consts::{PI, TAU};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "winder",
    key: "machine-winder",
    default_config: include_str!("../default.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: "",
    build,
    suite_configs,
};

const G: f64 = 9.80665;
/// Below this power a gearbox's efficiency fades out, so a gearbox at rest has no torque step (as `mech::Gearbox`).
const EFFICIENCY_FADE_W: f64 = 0.5;

/// Effects that take energy out or put it in; the standard suite runs with them off. The taper changes the cylinder's
/// force with the rewind's radius, which puts energy in or takes it out.
pub const LOSSY_EFFECTS: [&str; 6] =
    ["motor_friction", "gearbox_efficiency", "gearbox_drag", "dancer_friction", "web_damping", "tension_taper"];

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(Winder::new(cfg)?))
}

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a named part's since 26 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 7] = [
    // The rotor without its brake, as the hand calculations have it.
    "motor.rotor_inertia_kgm2 = 7.8e-4",
    "gearbox.efficiency_torque_nm = 60.0",
    "gearbox.inertia_at_input_kgm2 = 1.0e-4",
    "gearbox.stiffness_nm_rad = 35752.6",
    "gearbox.stiffness_k2_nm_rad = 35752.6",
    "gearbox.stiffness_k3_nm_rad = 35752.6",
    "motor.brake_torque_nm = 10.0",
];

/// The shipped config with `HAND_VALUES`.
pub fn hand_config() -> Config {
    let mut cfg = ENTRY.config();
    HAND_VALUES.iter().for_each(|v| cfg.set_text(v).unwrap());
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("dancer.stop_damping_n_s_m = 0.0").unwrap();
    cfg
}

/// Loss-free rigid and elastic models, with and without the weight on the dancer (payload), run in the middle of the roll
/// (`on_the_roll`). There the two radii are equal: under the constant holding torques of the suite's runs the tension
/// stays where the unwind was wound, and the web carries no energy in or out (`power.web_transport`). At the roll's start
/// the radii grow apart over the run, the tension the torques hold drifts off the wound tension, and the strain the web
/// carries in and out is the energy the elastic runs lose there (0.36 % of what the pulse puts in over the 10 s, as
/// `power.web_transport` books it, which the loss budget of the default config closes).
fn suite_configs() -> Vec<Config> {
    [(false, true), (false, false), (true, true), (true, false)]
        .into_iter()
        .map(|(elastic, payload)| {
            let mut cfg = lossless_config();
            cfg.set_text(&format!("effects.web_stretch = {elastic}")).unwrap();
            cfg.set_text(&format!("effects.payload = {payload}")).unwrap();
            on_the_roll(&mut cfg, 633.0);
            cfg
        })
        .collect()
}

/// `cfg` with its axis over the 20 m of the roll from `from` on, its start 7 m in and its cycle 3 m forward and back as
/// shipped.
pub fn on_the_roll(cfg: &mut Config, from: f64) {
    let (start, end) = (from + 7.0, from + 10.0);
    cfg.set_text(&format!("roll.run_from_m = {from:?}")).unwrap();
    cfg.set_text("roll.run_m = 20.0").unwrap();
    cfg.set_text(&format!("start.pose = [{start:?}]")).unwrap();
    cfg.set_text(&format!(
        "cycle.segment = [{{ target = [{end:?}], dwell_s = 0.3, payload = false }}, \
         {{ target = [{start:?}], dwell_s = 0.3, payload = true }}]"
    ))
    .unwrap();
}

/// A roll of web: core, full radius, the web's thickness, density times width and the inertia of core and shaft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Roll {
    pub core: f64,
    pub full: f64,
    pub thickness: f64,
    /// rho w, kg/m^2 (per metre of radius and of length: the web's mass per area of its cross-section is rho).
    pub density_width: f64,
    pub core_inertia: f64,
}

impl Roll {
    /// The radius with `wound` metres of web on the core: r^2 = r_c^2 + h s / pi.
    pub fn radius(&self, wound: f64) -> f64 {
        (self.core * self.core + self.thickness * wound / PI).max(0.0).sqrt()
    }
    /// The web a full roll holds, m: pi (r_f^2 - r_c^2) / h.
    pub fn capacity(&self) -> f64 {
        PI * (self.full * self.full - self.core * self.core) / self.thickness
    }
    /// The web's mass on the roll at radius `r`, kg: rho w pi (r^2 - r_c^2).
    pub fn web_mass(&self, r: f64) -> f64 {
        let r = r.max(self.core);
        self.density_width * PI * (r * r - self.core * self.core)
    }
    /// The roll's inertia about its axis at radius `r`: the web, 1/2 rho w pi (r^4 - r_c^4), plus core and shaft.
    pub fn inertia(&self, r: f64) -> f64 {
        let r = r.max(self.core);
        0.5 * self.density_width * PI * (r.powi(4) - self.core.powi(4)) + self.core_inertia
    }
    /// dJ/dr = 2 pi rho w r^3 (0 inside the core).
    fn inertia_slope(&self, r: f64) -> f64 {
        if r > self.core { TAU * self.density_width * r.powi(3) } else { 0.0 }
    }
}

/// Coulomb (smoothed by tanh), viscous: [level, viscous, smoothing speed]; all zero with its effect off.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Friction([f64; 3]);

impl Friction {
    fn from_config(cfg: &Config, on: bool, keys: [&str; 3]) -> Result<Self, ConfigError> {
        let smoothing = cfg.positive(keys[2])?;
        if !on {
            return Ok(Self([0.0, 0.0, smoothing]));
        }
        Ok(Self([cfg.non_negative(keys[0])?, cfg.non_negative(keys[1])?, smoothing]))
    }
    /// The force or torque opposing a positive speed.
    fn at(&self, speed: f64) -> f64 {
        let [c, b, s] = self.0;
        c * (speed / s).tanh() + b * speed
    }
}

/// What `Winder::eval` works out of a state: kinematics, the web's tensions, the rates and the forces.
#[derive(Debug, Clone, Copy, Default)]
pub struct Eval {
    /// Radii, roll speeds (rad/s), surface speeds and inertias at the rolls (web, core, rotor through the ratio),
    /// unwind first.
    pub r: [f64; 2],
    pub w: [f64; 2],
    /// The speeds of the rolls' shafts (`w`, but for a core that slips), and the energy in the cores.
    pub shaft_w: [f64; 2],
    pub core: f64,
    pub v: [f64; 2],
    pub j: [f64; 2],
    /// The dancer's travel down from the middle, its speed, and its roller's speed (rad/s).
    pub y: f64,
    pub vy: f64,
    pub wd: f64,
    /// The spans' tensions (unwind to dancer, dancer to rewind), the spring's share of them, their strains, their
    /// lengths, the web they hold and its rate (the elastic model; the rigid one has the tensions alone).
    pub t: [f64; 2],
    pub spring: [f64; 2],
    pub strain: [f64; 2],
    pub length: [f64; 2],
    pub material: [f64; 2],
    pub material_rate: [f64; 2],
    /// The web crossing into span 1 from the unwind, from span 1 to span 2 over the roller, and out of span 2 onto the
    /// rewind, m/s unstretched (the elastic model).
    pub flow: [f64; 3],
    /// What a web that slides over the roller adds to each span's web beside `flow`, m/s unstretched (`Winder::slide_flow`);
    /// not in `material_rate`: the state gets it at the step's end (`Winder::slide_web`).
    pub slides: [f64; 2],
    /// The rolls' angular accelerations, the dancer's and its roller's.
    pub acc: [f64; 2],
    /// A shaft's own where its core is loose.
    pub shaft_acc: [Option<f64>; 2],
    pub ydd: f64,
    pub wdd: f64,
    /// Shaft friction, holding brake and the gearbox's drag at each motor (N m, opposing its speed), the drag alone, the
    /// rate of each brake's deflection, the dancer slide's friction (N) and its roller's (N m).
    pub shaft: [f64; 2],
    pub drag: [f64; 2],
    pub brake_rate: [f64; 2],
    /// Each gearbox's factor on what it passes (`Winder::loss_factor`) and the torque at its input, N m.
    pub factor: [f64; 2],
    pub gear_input: [f64; 2],
    pub slide: f64,
    pub roller: f64,
    /// The stops' force on the dancer (N, along y), their stored energy and their loss.
    pub stop: [f64; 3],
    /// The cylinder's force setpoint and its force at the dancer's travel (less the air spring's k y).
    pub cylinder: f64,
    pub load: f64,
}

/// The cores on their shafts (`roll.<id>/core_slip`), where the config asks for it: each roll's shaft then has an angle and a speed of
/// its own against the roll, behind the elastic state's others, held at 0 until it comes. Core and shaft are a torsion spring that
/// lets go at a torque; what the friction takes as it slides is booked as the fault's.
struct Cores {
    /// Stiffness, N m/rad, and damping, N m s/rad.
    spring: [f64; 2],
    /// The torque it holds at severity 1, and a sound one's.
    full: f64,
    sound: f64,
    /// Per roll once the fault has come: the torque it holds now, and the shaft's angle at which it hangs without torque (NaN until
    /// `fault_event` has put it where the core carries what the web pulls).
    loose: [Option<(f64, f64)>; 2],
    heat: f64,
}

impl Cores {
    fn from_config(cfg: &Config, elastic: bool, tension: f64, shaft: f64) -> Result<Option<Self>, ConfigError> {
        use sim_components::inject::{asked_for, law};
        if !(elastic && asked_for(cfg, "core_slip")) {
            return Ok(None);
        }
        let k = law(cfg, "core_stiffness_nm_rad")?;
        Ok(Some(Self {
            // (A tenth of critical damping with the shaft.)
            spring: [k, 0.2 * (k * shaft).sqrt()],
            full: tension * law(cfg, "core_grip_share_at_full")?,
            sound: tension * law(cfg, "core_grip_share_sound")?,
            loose: [None; 2],
            heat: 0.0,
        }))
    }

    /// What core `k` gives the roll, N m, with its shaft ahead of it by `angle` and `rate`; the energy in it, J; the damper's power, W.
    fn torque(&self, k: usize, angle: f64, rate: f64) -> [f64; 3] {
        let Some((most, rest)) = self.loose[k].filter(|(_, rest)| !rest.is_nan()) else { return [0.0; 3] };
        let [stiffness, damping] = self.spring;
        let pull = stiffness * (angle - rest);
        let held = pull.clamp(-most, most);
        // (A step that slid ends exactly at the limit: going further out from there is sliding on, which no damper holds.)
        let sliding = held != pull || (pull.abs() >= most * (1.0 - 1e-9) && pull * rate > 0.0);
        let damped = if sliding { 0.0 } else { damping * rate };
        [held + damped, 0.5 * held * held / stiffness, damped * rate]
    }

    /// Ends a step: what has slid stays slid.
    fn slide(&mut self, shaft: &[f64], dt: f64) {
        for k in 0..2 {
            let (angle, rate) = (shaft[k], shaft[2 + k]);
            self.heat += self.torque(k, angle, rate)[2] * dt;
            if let Some((most, rest)) = &mut self.loose[k] {
                let slid = (angle - *rest).abs() - *most / self.spring[0];
                if slid > 0.0 {
                    *rest += slid.copysign(angle - *rest);
                    self.heat += *most * slid;
                }
            }
        }
    }
}

pub struct Winder {
    pub roll: Roll,
    pub ratio: f64,
    /// Each gearbox's efficiency now (1 with effects.gearbox_efficiency off; with effects.thermal_feedback at its
    /// temperature), its no-load running torque (effects.gearbox_drag) and its lubricant's viscosity over the reference.
    pub efficiency: [f64; 2],
    drag: GearDrag,
    oil: [f64; 2],
    thermal: Option<ThermalFeedback>,
    /// Motor rotor and gearbox input, kg m^2 at the motor.
    pub j_rotor: f64,
    pub ea: f64,
    /// The web's width, m (drawn).
    pub width: f64,
    /// The web's material damping time constant (0 with effects.web_damping off), s.
    pub damping_time: f64,
    /// The tension setpoint at the rewind's core, N, and the taper k (0 with effects.tension_taper off).
    pub tension: f64,
    pub taper: f64,
    /// The strain the unwind roll was wound at.
    pub wound_strain: f64,
    pub spans: [f64; 2],
    pub dancer_mass: f64,
    pub payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    pub payload_share: f64,
    pub roller_radius: f64,
    pub roller_inertia: f64,
    pub air_spring: f64,
    pub stroke: f64,
    slide_friction: Friction,
    roller_friction: Friction,
    motor_friction: Friction,
    /// The motors' holding brakes, engaged while the drives are off (`set_brake_engaged`).
    brake: HoldingBrake,
    /// Stops at +-stroke (effects.hard_stops): stiffness and damping; stiffness 0 without.
    stop: [f64; 2],
    pub g: f64,
    pub elastic: bool,
    /// The dancer's position loop: on, Kp (1/s), Tn (s), the most it trims (m/s), and its state: the web it has had the
    /// unwind pay out beyond the line position (m), the integrator (m/s), the trim of the last step (m/s).
    position_loop: bool,
    trim_gains: [f64; 3],
    pub trim_length: f64,
    trim_integral: f64,
    pub trim_speed: f64,
    drives_off: bool,
    /// An obstacle's push on the dancer, down along its travel y (`Machine::set_tool_force`), N, held until changed.
    obstacle: f64,
    /// Its push on the rolls as they grow or shrink: a torque about each one's shaft, N m; in the rigid model a pull on
    /// the web wound up, N (the second).
    obstacle_on_rolls: [f64; 2],
    /// The web on the dancer's roller, which it turns by friction (`grip`).
    web: sim_core::Loose,
    /// How far each roll's core sits off its shaft's axis now, and at severity 1 (`fault_law.roll_eccentricity_at_full_m`), m.
    off_centre: [f64; 2],
    off_centre_at_full: f64,
    /// What the dancer's sensor reads too much now, and at severity 1 (`fault_law.dancer_sensor_offset_at_full_m`), m.
    sensor_off: f64,
    sensor_off_at_full: f64,
    cores: Option<Cores>,
    /// The brakes that no longer hold (`brake.<id>/stuck_open`).
    brake_open: [bool; 2],
    /// The share of the dancer's air that is left, now and at severity 1 (`dancer/pressure_lost`).
    air: f64,
    air_at_full: f64,
    /// Limits of the own verdicts: web's highest and lowest tension, dancer travel, inertia ratio, the motor's peak
    /// torque, its rated torque and its highest speed.
    limits: [f64; 7],
    /// The config value each of `limits` is.
    limit_keys: [&'static str; 7],
    axes: [AxisInfo; 1],
    motors: [MotorInfo; 2],
}

// Elastic state: [phi_u, phi_r, y, w_u, w_r, v_y, w_d, M1, M2, slack, brake_u, brake_r]: roll angles (rad, unwind in
// its paying-out sense), the dancer's travel, the speeds, the dancer roller's speed, the web in each span (m
// unstretched), the seconds a span has spent slack, and the holding brakes' deflections.
const N_ELASTIC: usize = 12;
// Rigid state: [phi_u, phi_r, w_u, w_r, brake_u, brake_r].
const N_RIGID: usize = 6;
/// The rolls by motor, for signal ids.
const ROLLS: [&str; 2] = ["unwind", "rewind"];

impl Winder {
    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let on = |effect: &str| cfg.bool(&format!("effects.{effect}"));
        let (thickness, width) = (cfg.positive("web.thickness_m")?, cfg.positive("web.width_m")?);
        let roll = Roll {
            core: cfg.positive("roll.core_radius_m")?,
            full: cfg.positive("roll.full_radius_m")?,
            thickness,
            density_width: cfg.positive("web.density_kg_m3")? * width,
            core_inertia: cfg.non_negative("roll.core_inertia_kgm2")?,
        };
        if roll.full <= roll.core {
            return Err(ConfigError::Invalid("roll.full_radius_m".into()));
        }
        let ea = cfg.positive("web.modulus_pa")? * thickness * width;
        let taper = cfg.non_negative("web.taper")?;
        if taper >= 1.0 {
            return Err(ConfigError::Invalid("web.taper".into()));
        }
        let stroke = cfg.positive("dancer.stroke_m")?;
        let (kp, tn) = (cfg.non_negative("dancer.trim_kp_1_s")?, cfg.positive("dancer.trim_tn_s")?);
        let thermal = ThermalFeedback::from_config(cfg)?;
        // What a catalogue gearbox writes beside its ratio: checked, not used (the gearboxes are rigid here).
        cfg.positive("gearbox.stiffness_nm_rad")?;
        cfg.non_negative("gearbox.backlash_rad")?;
        // The stretch of the roll the axis runs over: from where on the roll, how long.
        let (from, run) = (cfg.non_negative("roll.run_from_m")?, cfg.positive("roll.run_m")?);
        if from + run > roll.capacity() {
            return Err(ConfigError::Invalid("roll.run_m".into()));
        }
        let get = |what: &str, rate: &str| cfg.positive(&format!("axis.web.max_{what}_m_{rate}"));
        let rating = |key: &str| cfg.f64(key).unwrap_or(f64::INFINITY);
        let speed_key = if cfg.get("drive.max_speed_rad_s").is_ok() {
            "drive.max_speed_rad_s"
        } else {
            "drive.no_load_speed_rad_s"
        };
        Ok(Self {
            roll,
            ratio: cfg.positive("gearbox.ratio")?,
            // The teeth's efficiency (the catalogue's less what the drag takes, `Gearbox::configured_efficiency`); with
            // the temperature feedback that at ambient.
            efficiency: [thermal.as_ref().map_or(Gearbox::configured_efficiency(cfg)?, |t| t.gearbox_efficiency(0.0));
                2],
            drag: GearDrag::from_config(cfg)?,
            oil: [thermal.as_ref().map_or(1.0, |t| t.viscosity_factor(0.0)); 2],
            thermal,
            j_rotor: cfg.positive("motor.rotor_inertia_kgm2")? + cfg.non_negative("gearbox.inertia_at_input_kgm2")?,
            ea,
            width,
            damping_time: if on("web_damping")? { cfg.non_negative("web.damping_time_s")? } else { 0.0 },
            tension: cfg.positive("web.tension_n")?,
            taper: if on("tension_taper")? { taper } else { 0.0 },
            wound_strain: cfg.non_negative("roll.wound_tension_n")? / ea,
            spans: [cfg.positive("span.unwind_m")?, cfg.positive("span.rewind_m")?],
            dancer_mass: cfg.positive("mass.dancer_kg")?,
            payload: if on("payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 },
            payload_share: 1.0,
            roller_radius: cfg.positive("dancer.roller_radius_m")?,
            roller_inertia: cfg.positive("dancer.roller_inertia_kgm2")?,
            air_spring: cfg.non_negative("dancer.air_spring_n_m")?,
            stroke,
            slide_friction: Friction::from_config(
                cfg,
                on("dancer_friction")?,
                ["dancer.friction_coulomb_n", "dancer.friction_viscous_n_s_m", "dancer.friction_smoothing_m_s"],
            )?,
            roller_friction: Friction::from_config(
                cfg,
                on("dancer_friction")?,
                [
                    "dancer.roller_friction_coulomb_nm",
                    "dancer.roller_friction_viscous_nm_s_rad",
                    "dancer.roller_friction_smoothing_rad_s",
                ],
            )?,
            motor_friction: Friction::from_config(
                cfg,
                on("motor_friction")?,
                ["motor.friction_coulomb_nm", "motor.friction_viscous_nm_s_rad", "motor.friction_smoothing_rad_s"],
            )?,
            brake: HoldingBrake::from_config(
                cfg,
                cfg.positive("motor.rotor_inertia_kgm2")? + cfg.non_negative("gearbox.inertia_at_input_kgm2")?,
            )?,
            stop: if on("hard_stops")? {
                [cfg.positive("dancer.stop_stiffness_n_m")?, cfg.non_negative("dancer.stop_damping_n_s_m")?]
            } else {
                [0.0, 0.0]
            },
            g: if on("gravity")? { G } else { 0.0 },
            elastic: on("web_stretch")?,
            position_loop: cfg.bool("dancer.position_loop")?,
            trim_gains: [kp, tn, cfg.non_negative("dancer.trim_max_m_s")?],
            trim_length: 0.0,
            trim_integral: 0.0,
            trim_speed: 0.0,
            drives_off: false,
            obstacle: 0.0,
            obstacle_on_rolls: [0.0; 2],
            web: sim_core::Loose { end: sim_core::LooseEnd::Web, ..Default::default() },
            off_centre: [0.0; 2],
            off_centre_at_full: sim_components::inject::law(cfg, "roll_eccentricity_at_full_m")?,
            sensor_off: 0.0,
            sensor_off_at_full: sim_components::inject::law(cfg, "dancer_sensor_offset_at_full_m")?,
            cores: Cores::from_config(
                cfg,
                on("web_stretch")?,
                cfg.positive("web.tension_n")? * roll.full,
                cfg.positive("gearbox.ratio")?.powi(2)
                    * (cfg.positive("motor.rotor_inertia_kgm2")?
                        + cfg.non_negative("gearbox.inertia_at_input_kgm2")?),
            )?,
            brake_open: [false; 2],
            air: 1.0,
            air_at_full: sim_components::inject::law(cfg, "dancer_pressure_left_at_full")?,
            limits: [
                rating("ratings.web_max_tension_n"),
                rating("ratings.web_min_tension_n"),
                rating("ratings.dancer_max_travel_m"),
                rating("ratings.max_inertia_ratio"),
                cfg.positive("drive.peak_torque_nm")?,
                cfg.positive("drive.rated_torque_nm")?,
                cfg.positive(speed_key)?,
            ],
            limit_keys: [
                "ratings.web_max_tension_n",
                "ratings.web_min_tension_n",
                "ratings.dancer_max_travel_m",
                "ratings.max_inertia_ratio",
                "drive.peak_torque_nm",
                "drive.rated_torque_nm",
                speed_key,
            ],
            axes: [AxisInfo {
                id: "web",
                key: "axis-web",
                unit: "m",
                min: from,
                max: from + run,
                max_vel: get("velocity", "s")?,
                max_acc: get("acceleration", "s2")?,
                max_jerk: get("jerk", "s3")?,
            }],
            motors: [MotorInfo { id: "unwind", key: "motor-unwind" }, MotorInfo { id: "rewind", key: "motor-rewind" }],
        })
    }

    /// The dancer with what it carries.
    pub fn dancer_total_mass(&self) -> f64 {
        self.dancer_mass + self.payload_share * self.payload
    }

    /// Radii at the line position `l`: the unwind with the capacity less `l` on its core, the rewind with `l`.
    pub fn radii_at(&self, l: f64) -> [f64; 2] {
        let c = &self.roll;
        let h = c.thickness * l / PI;
        [(c.full * c.full - h).max(c.core * c.core).sqrt(), (c.core * c.core + h).max(0.0).sqrt()]
    }
    /// How far the web's line stands off each roll's shaft (m) at the angles `phi`: the radius, and what a core that sits `e` off the
    /// shaft's axis adds, e cos phi (`roll.unwind`/`eccentric`). The web's surface speed and its lever are both this.
    fn levers(&self, r: [f64; 2], phi: [f64; 2]) -> [f64; 2] {
        if self.off_centre == [0.0; 2] {
            return r;
        }
        std::array::from_fn(|k| r[k] + self.off_centre[k] * phi[k].cos())
    }

    /// The roll angles at the line position `l` with the dancer in the middle: s = phi (r0 + r) / 2 solved for phi.
    pub fn angles_at(&self, l: f64) -> [f64; 2] {
        let [ru, rr] = self.radii_at(l);
        [2.0 * l / (self.roll.full + ru), 2.0 * l / (self.roll.core + rr)]
    }
    /// The unwind's radius at its angle (paid out from full) and the rewind's at its angle (wound from the core).
    pub fn unwind_radius(&self, phi: f64) -> f64 {
        (self.roll.full - self.roll.thickness * phi / TAU).max(self.roll.core)
    }
    pub fn rewind_radius(&self, phi: f64) -> f64 {
        (self.roll.core + self.roll.thickness * phi / TAU).max(self.roll.core)
    }
    /// The web the unwind has paid out at its angle, and the rewind wound up at its, m: phi (r0 + r) / 2.
    pub fn paid_out(&self, phi: f64) -> f64 {
        0.5 * phi * (self.roll.full + self.unwind_radius(phi))
    }
    pub fn wound_up(&self, phi: f64) -> f64 {
        0.5 * phi * (self.roll.core + self.rewind_radius(phi))
    }
    /// A roll's inertia at radius `r` as its motor turns it, at the roll: roll plus i^2 J_rotor.
    pub fn roll_inertia(&self, r: f64) -> f64 {
        self.roll.inertia(r) + self.ratio * self.ratio * self.j_rotor
    }

    /// The tension setpoint at the rewind's radius: T0 (1 - k (1 - r_c / r)).
    pub fn tension_setpoint(&self, r_rewind: f64) -> f64 {
        self.tension * (1.0 - self.taper * (1.0 - self.roll.core / r_rewind.max(self.roll.core)))
    }
    /// The cylinder's force setpoint for that tension: 2 T - m g, the dancer's weight taken off.
    pub fn cylinder_force(&self, r_rewind: f64) -> f64 {
        2.0 * self.tension_setpoint(r_rewind) - self.dancer_total_mass() * self.g
    }

    /// How fast each roll's shaft turns, in the roll's sense: with the roll, and on its own where the core slips.
    fn shafts(&self, s: &[f64], w: [f64; 2]) -> [f64; 2] {
        match &self.cores {
            Some(_) => [w[0] + s[N_ELASTIC + 2], w[1] + s[N_ELASTIC + 3]],
            None => w,
        }
    }

    /// The stops' force on the dancer along y, their stored energy and their loss power.
    fn stop(&self, y: f64, vy: f64) -> [f64; 3] {
        let [k, c] = self.stop;
        let depth = y.abs() - self.stroke;
        if k == 0.0 || depth <= 0.0 {
            return [0.0; 3];
        }
        let (side, rate) = (y.signum(), y.signum() * vy);
        let push = (k * depth + c * rate).max(0.0);
        [-side * push, 0.5 * k * depth * depth, (push - k * depth) * rate]
    }

    /// The motor torque that turns roll `k` (0 unwind, 1 rewind) at radius `r` so that its surface runs at `v` and
    /// speeds up by `a`, against the web's tension `tension`: tau = (J(r) w' -+ T r) / i, w' = (a -+ h w^2 / (2 pi)) / r
    /// (the radius shrinks on the unwind, grows on the rewind, so at a steady line speed the unwind speeds up).
    pub fn roll_torque(&self, k: usize, r: f64, v: f64, a: f64, tension: f64) -> f64 {
        let w = v / r;
        let (sign, growth) = if k == 0 { (-1.0, -1.0) } else { (1.0, 1.0) };
        let acc = (a - growth * self.roll.thickness * w * w / TAU) / r;
        (self.roll_inertia(r) * acc + sign * tension * r) / self.ratio
    }

    /// The two spans' tensions of the rigid model at rest for the line's acceleration `a`: the roller's inertia takes
    /// J_d a / R^2 between them, the dancer at rest their sum 2 T_set: T_set -+ J_d a / (2 R^2).
    pub fn rigid_span_tensions(&self, l: f64, a: f64) -> [f64; 2] {
        let t = self.tension_setpoint(self.radii_at(l)[1]);
        let d = self.roller_inertia * a / (2.0 * self.roller_radius * self.roller_radius);
        [t - d, t + d]
    }

    /// What the web gives the dancer's roller at its rim, T2 - T1: as much as its friction holds, by Euler's T_high =
    /// T_low exp(mu beta) (`Loose::limit` is mu beta, infinite for a sound web).
    fn grip(&self, t: [f64; 2]) -> f64 {
        let pull = t[1] - t[0];
        if self.web.limit.is_infinite() {
            return pull;
        }
        let most = t[0].min(t[1]) * self.web.limit.exp_m1();
        pull.clamp(-most, most)
    }

    /// The web that slides over the dancer's roller, from the unwind's span into the rewind's (against the line where
    /// negative), until spans of these lengths and unstretched webs pull as far apart as its friction holds; 0 where they
    /// are not further apart. With it the two tensions there.
    fn slid_web(&self, length: [f64; 2], material: [f64; 2]) -> (f64, [f64; 2]) {
        let tension = |k: usize, material: f64| self.ea * (length[k] / material - 1.0).max(0.0);
        let sound = [tension(0, material[0]), tension(1, material[1])];
        let ratio = self.web.limit.exp();
        let (loose, tight) = if sound[1] > sound[0] { (0, 1) } else { (1, 0) };
        if ratio.is_infinite() || sound[tight] <= ratio * sound[loose] {
            return (0.0, sound);
        }
        let at = |slid: f64| [tension(loose, material[loose] - slid), tension(tight, material[tight] + slid)];
        let (mut lo, mut hi) = (0.0, length[tight] - material[tight]);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let [low, high] = at(mid);
            if high > ratio * low { lo = mid } else { hi = mid }
        }
        let [low, high] = at(hi);
        if tight == 1 { (hi, [low, high]) } else { (-hi, [high, low]) }
    }

    /// How fast (unstretched m/s, from the unwind's span into the rewind's) the web slides over the dancer's roller while its
    /// friction is at its limit T_tight = k T_loose: at the rate that keeps the spans there, EA eps_tight' = k EA eps_loose',
    /// with eps' = (y' - (1 + eps) M') / M and M' the sliding web's too. Then the damping, in proportion to eps', keeps the
    /// ratio as well. 0 where the web sticks, and where it would have to slide back.
    fn slide_flow(&self, e: &Eval) -> f64 {
        let taut = e.strain.map(|x| x.max(0.0));
        let (loose, tight, way) = if taut[1] > taut[0] { (0, 1, 1.0) } else { (1, 0, -1.0) };
        let ratio = self.web.limit.exp();
        if ratio.is_infinite() || taut[loose] <= 0.0 || taut[tight] < ratio * taut[loose] * (1.0 - 1e-9) {
            return 0.0;
        }
        let sticks = |k: usize| (e.vy - (1.0 + e.strain[k]) * e.material_rate[k]) / e.material[k];
        let per_flow = |k: usize| (1.0 + e.strain[k]) / e.material[k];
        way * ((sticks(tight) - ratio * sticks(loose)) / (per_flow(tight) + ratio * per_flow(loose))).max(0.0)
    }

    /// Ends a step for a web that slips on the dancer's roller: what has slid over it is in the other span (`slid_web`), and
    /// its friction has taken the pull times the way (and the strain it carries).
    fn slide_web(&mut self, s: &mut [f64]) {
        let (slid, t) = self.slid_web([self.spans[0] + s[2], self.spans[1] + s[2]], [s[7], s[8]]);
        let carried = |t: f64| t * (1.0 + 0.5 * t / self.ea);
        s[7] -= slid;
        s[8] += slid;
        self.web.slipped += slid;
        self.web.heat += (carried(t[1]) - carried(t[0])) * slid;
    }

    /// Of `Eval` the bodies' places, speeds and inertias, with the web's levers on the rolls.
    fn motion(&self, s: &[f64]) -> (Eval, [f64; 2]) {
        let mut e = Eval::default();
        let (phi, w) = if self.elastic { ([s[0], s[1]], [s[3], s[4]]) } else { ([s[0], s[1]], [s[2], s[3]]) };
        e.r = [self.unwind_radius(phi[0]), self.rewind_radius(phi[1])];
        e.w = w;
        e.shaft_w = self.shafts(s, w);
        let lever = self.levers(e.r, phi);
        e.v = [lever[0] * w[0], lever[1] * w[1]];
        e.j = e.r.map(|r| self.roll_inertia(r));
        if self.elastic {
            (e.y, e.vy, e.wd) = (s[2], s[5], s[6]);
        } else {
            e.y = 0.5 * (self.paid_out(phi[0]) - self.wound_up(phi[1]));
            e.vy = 0.5 * (e.v[0] - e.v[1]);
            e.wd = 0.5 * (e.v[0] + e.v[1]) / self.roller_radius;
        }
        (e, lever)
    }

    /// Everything of a state (see `Eval`).
    pub fn eval(&self, s: &[f64], torque: &[f64]) -> Eval {
        let (h, i, rd) = (self.roll.thickness, self.ratio, self.roller_radius);
        let (mut e, lever) = self.motion(s);
        let w = e.w;
        // The shaft's friction and, while the drives are off, its holding brake on its deflection.
        let first_brake = if self.elastic { N_ELASTIC - 2 } else { N_RIGID - 2 };
        for k in 0..2 {
            let (turns, holds) = (i * e.shaft_w[k], self.drives_off && !self.brake_open[k]);
            let (brake, rate) = self.brake.torque(holds, turns, s[first_brake + k]);
            e.drag[k] = self.drag.torque(turns, self.oil[k]);
            (e.shaft[k], e.brake_rate[k]) = (self.motor_friction.at(turns) + brake + e.drag[k], rate);
        }
        let drive: [f64; 2] = std::array::from_fn(|k| i * (torque[k] - e.shaft[k]));
        e.slide = self.slide_friction.at(e.vy);
        e.roller = self.roller_friction.at(e.wd);
        e.stop = self.stop(e.y, e.vy);
        // (The air spring is the cylinder's air: with its pressure both go.)
        e.cylinder = self.air * self.cylinder_force(e.r[1]);
        e.load = e.cylinder - self.air * self.air_spring * e.y;
        let m = self.dancer_total_mass();
        // What pushes the dancer down but the web: an obstacle's push on it among the rest.
        let push = e.load + m * self.g - e.slide + e.stop[0] + self.obstacle;
        if self.elastic {
            let vd = rd * e.wd;
            for k in 0..2 {
                e.length[k] = self.spans[k] + e.y;
                e.material[k] = s[7 + k];
            }
            // Within a step a web that slips has slid already: the spans never pull further apart than its friction holds.
            let slid = self.slid_web(e.length, e.material).0;
            e.material = [e.material[0] - slid, e.material[1] + slid];
            for k in 0..2 {
                e.strain[k] = e.length[k] / e.material[k] - 1.0;
            }
            let taut = e.strain.map(|x| x.max(0.0));
            // The web crossing each boundary at the strain of the side it comes from.
            let back = self.tension_setpoint(e.r[1]) / self.ea;
            let flow = |v: f64, ahead: f64, behind: f64| v / (1.0 + if v >= 0.0 { ahead } else { behind });
            let q = [flow(e.v[0], self.wound_strain, taut[0]), flow(vd, taut[0], taut[1]), flow(e.v[1], taut[1], back)];
            e.material_rate = [q[0] - q[1], q[1] - q[2]];
            e.flow = q;
            // The web that slides over the roller strains the spans less than one that sticks to it.
            let slides = self.slide_flow(&e);
            e.slides = [-slides, slides];
            for k in 0..2 {
                let rate = (e.vy - (1.0 + e.strain[k]) * (e.material_rate[k] + e.slides[k])) / e.material[k];
                if e.strain[k] > 0.0 {
                    e.spring[k] = self.ea * e.strain[k];
                    e.t[k] = (e.spring[k] + self.ea * self.damping_time * rate).max(0.0);
                }
            }
            let on = self.obstacle_on_rolls;
            let web = [e.t[0] * lever[0] + on[0], -e.t[1] * lever[1] + on[1]];
            // The gearbox's loss factor of the torque going in, which depends on the roll's acceleration it gives, at its
            // fixed point (`mech::settled_loss`), then the roll with it.
            for k in 0..2 {
                let acc = |factor: f64| (factor * drive[k] + web[k]) / self.geared_inertia(e.r[k], factor);
                [e.factor[k]] = sim_components::mech::settled_loss([1.0], |&[factor]| {
                    [self.loss_factor(k, torque[k] - e.shaft[k] - self.j_rotor * i * acc(factor), w[k])]
                });
                e.acc[k] = acc(e.factor[k]);
            }
            if let Some(cores) = &self.cores {
                for k in (0..2).filter(|&k| cores.loose[k].is_some()) {
                    // The roll on its core, and its shaft with the gearbox and the rotor by itself.
                    let [passed, energy, _] = cores.torque(k, s[N_ELASTIC + k], s[N_ELASTIC + 2 + k]);
                    let rotor = i * i * self.j_rotor;
                    let acc = |factor: f64| (drive[k] - passed / factor) / rotor;
                    [e.factor[k]] = sim_components::mech::settled_loss([1.0], |&[factor]| {
                        [self.loss_factor(k, torque[k] - e.shaft[k] - self.j_rotor * i * acc(factor), e.shaft_w[k])]
                    });
                    e.shaft_acc[k] = Some(acc(e.factor[k]));
                    e.acc[k] = (passed + web[k]) / self.roll.inertia(e.r[k]);
                    e.core += energy;
                }
            }
            e.ydd = (push - e.t[0] - e.t[1]) / m;
            e.wdd = (rd * self.grip(e.t) - e.roller) / self.roller_inertia;
        } else {
            // a_u = b_u + k_u T1, a_r = b_r - k_r T2 (the surfaces' accelerations), y'' = (a_u - a_r) / 2 and
            // R w_d' = (a_u + a_r) / 2 into the dancer's and the roller's balance: two equations in T1 and T2. Solved
            // with the gearboxes' loss factors at the torques the solution passes (to the fixed point, from loss-free).
            let rate = [-h * w[0] * w[0] / TAU, h * w[1] * w[1] / TAU];
            let (md, jd, on) = (0.5 * m, self.roller_inertia / (2.0 * rd * rd), self.obstacle_on_rolls[1] * e.r[1]);
            let solve = |factor: [f64; 2]| {
                let j: [f64; 2] = std::array::from_fn(|k| self.geared_inertia(e.r[k], factor[k]));
                let kk = [e.r[0] * e.r[0] / j[0], e.r[1] * e.r[1] / j[1]];
                let driven = [factor[0] * drive[0], factor[1] * drive[1] + on];
                let b = [e.r[0] * driven[0] / j[0] + rate[0], e.r[1] * driven[1] / j[1] + rate[1]];
                let (a11, a12, b1) = (1.0 + md * kk[0], 1.0 + md * kk[1], push - md * (b[0] - b[1]));
                let (a21, a22, b2) = (1.0 + jd * kk[0], -(1.0 + jd * kk[1]), -e.roller / rd - jd * (b[0] + b[1]));
                let det = a11 * a22 - a12 * a21;
                let t = [(b1 * a22 - a12 * b2) / det, (a11 * b2 - a21 * b1) / det];
                let acc = [(driven[0] + t[0] * e.r[0]) / j[0], (driven[1] - t[1] * e.r[1]) / j[1]];
                let surface = [b[0] + kk[0] * t[0], b[1] - kk[1] * t[1]];
                (t, acc, surface)
            };
            // The loss factors at their fixed point, as above.
            e.factor = sim_components::mech::settled_loss([1.0; 2], |factor| {
                let (_, acc, _) = solve(*factor);
                std::array::from_fn(|k| self.loss_factor(k, torque[k] - e.shaft[k] - self.j_rotor * i * acc[k], w[k]))
            });
            let (t, acc, surface) = solve(e.factor);
            (e.t, e.spring, e.acc) = (t, t, acc);
            e.ydd = 0.5 * (surface[0] - surface[1]);
            e.wdd = 0.5 * (surface[0] + surface[1]) / rd;
        }
        e.gear_input =
            std::array::from_fn(|k| torque[k] - e.shaft[k] - self.j_rotor * i * e.shaft_acc[k].unwrap_or(e.acc[k]));
        e
    }

    /// Gearbox `k`'s factor on the torque `input` at its input while the roll turns at `w`: its efficiency while the
    /// motor drives, 1 / efficiency while the roll drives the motor back, faded smoothly through zero power
    /// (eta^tanh(P / 0.5 W)), as the other machines' gearboxes (`mech::Gearbox::loss_factor`).
    fn loss_factor(&self, k: usize, input: f64, w: f64) -> f64 {
        if self.efficiency[k] == 1.0 {
            return 1.0;
        }
        self.efficiency[k].powf((input * self.ratio * w / EFFICIENCY_FADE_W).tanh())
    }
    /// What the roll's angular acceleration meets with the gearbox's loss factor `factor`: J_roll + factor i^2 J_m, the
    /// rotor's own inertia seen through the gearbox as its torque is.
    fn geared_inertia(&self, r: f64, factor: f64) -> f64 {
        self.roll.inertia(r) + factor * self.ratio * self.ratio * self.j_rotor
    }

    /// The line's speed and acceleration: the rewind's surface, d(r w)/dt = r w' + (h w / 2 pi) w.
    fn line(&self, e: &Eval) -> (f64, f64) {
        let w = e.w[1];
        (e.v[1], e.r[1] * e.acc[1] + self.roll.thickness * w * w / TAU)
    }

    /// Kinetic, potential and elastic energy (see `ENERGY_PARTS`): rolls with rotors, dancer and roller; the dancer's
    /// weight and the cylinder (its force setpoint as it is now, and the air spring); the web's spans and the stops.
    fn energy_parts(&self, e: &Eval) -> [f64; 3] {
        let m = self.dancer_total_mass();
        let kinetic = 0.5 * (e.j[0] * e.w[0] * e.w[0] + e.j[1] * e.w[1] * e.w[1])
            + 0.5 * m * e.vy * e.vy
            + 0.5 * self.roller_inertia * e.wd * e.wd;
        let own = |k: usize| 0.5 * self.ratio * self.ratio * self.j_rotor * (e.shaft_w[k].powi(2) - e.w[k].powi(2));
        let kinetic = if self.cores.is_some() { kinetic + own(0) + own(1) } else { kinetic };
        let potential = -(m * self.g + e.cylinder) * e.y + 0.5 * self.air * self.air_spring * e.y * e.y;
        let web: f64 = (0..2)
            .filter(|&k| self.elastic && e.length[k] > e.material[k])
            .map(|k| self.ea * (e.length[k] - e.material[k]).powi(2) / (2.0 * e.material[k]))
            .sum();
        [kinetic, potential, web + e.stop[1] + e.core]
    }

    /// The loss powers in the order of `effect_infos`: each motor's shaft, the dancer's slide and roller, the web's
    /// damping, the stops, what the web carries in and out of the machine's energy, the cylinder's taper.
    ///
    /// The web's transport is the balance of what the tensions do on the bodies, what the spans store and what the
    /// damping takes: P = -(1/2 J_u' w_u^2 + 1/2 J_r' w_r^2) - P_bodies - dU/dt - P_damping, which is the kinetic energy
    /// the web carries from roll to roll (1/2 lambda (v_u^3 - v_r^3)) and the strain energy it brings into the spans and
    /// takes out of them (T v (eps_in - eps) to first order, nothing where the strains are equal). The cylinder's power
    /// is dF/dt y: the setpoint changes with the rewind's radius, and the potential with it.
    fn losses(&self, e: &Eval) -> [f64; 9] {
        let (i, rd, h) = (self.ratio, self.roller_radius, self.roll.thickness);
        // The gearbox's drag acts on the rotor with the shaft's friction, but its loss is the gearbox's.
        let shaft = [0, 1].map(|k| (e.shaft[k] - e.drag[k]) * i * e.shaft_w[k]);
        // What goes into a gearbox less what comes out: (1 - factor) times the input's power, either way positive.
        let gearbox = [0, 1].map(|k| ((1.0 - e.factor[k]) * e.gear_input[k] + e.drag[k]) * i * e.shaft_w[k]);
        let dancer = e.slide * e.vy + e.roller * e.wd;
        let growth = [-h * e.w[0] / TAU, h * e.w[1] / TAU];
        let mass_flow: f64 = (0..2).map(|k| 0.5 * self.roll.inertia_slope(e.r[k]) * growth[k] * e.w[k] * e.w[k]).sum();
        let bodies = e.t[0] * e.v[0] - e.t[1] * e.v[1] + rd * e.wd * self.grip(e.t) - (e.t[0] + e.t[1]) * e.vy;
        let (mut stored, mut damping) = (0.0, 0.0);
        if self.elastic {
            for k in 0..2 {
                stored += e.spring[k] * (e.vy - (1.0 + 0.5 * e.strain[k]) * e.material_rate[k]);
                damping += (e.t[k] - e.spring[k]) * (e.vy - (1.0 + e.strain[k]) * (e.material_rate[k] + e.slides[k]));
            }
        }
        let r = e.r[1].max(self.roll.core);
        let slope = -2.0 * self.tension * self.taper * self.roll.core / (r * r);
        let cylinder = if e.r[1] > self.roll.core { self.air * slope * growth[1] * e.y } else { 0.0 };
        [
            shaft[0],
            shaft[1],
            gearbox[0],
            gearbox[1],
            dancer,
            damping,
            e.stop[2],
            -mass_flow - bodies - stored - damping,
            cylinder,
        ]
    }

    /// The radii a roll has at its two ends: [full, core].
    fn ends(&self) -> [f64; 2] {
        [self.roll.full, self.roll.core]
    }

    /// The inertia ratio at roll radius `r`: what the motor sees of roll, core and shaft over rotor and gearbox input.
    pub fn inertia_ratio(&self, r: f64) -> f64 {
        self.roll.inertia(r) / (self.ratio * self.ratio * self.j_rotor)
    }

    /// The figures the own verdicts judge, from the line's speed `v`, its acceleration `a` and the spans' tensions `t`
    /// at the rewind's radius `r_rewind`: per motor its torque at the full roll and at the core (`roll_torque`), its
    /// speed at the core i v / r_c, the tension's torque at the full roll T r_f / i, and the inertia ratio at the full
    /// roll. The tension at a roll's end is the setpoint there (with the taper: the rewind at its core while the unwind is
    /// full, and full while the unwind is on its core) plus what the span's tension is off its setpoint now.
    pub fn end_figures(&self, v: f64, a: f64, t: [f64; 2], r_rewind: f64) -> [[f64; 5]; 2] {
        let now = self.tension_setpoint(r_rewind);
        let [full, core] = self.ends();
        std::array::from_fn(|k| {
            // The rewind's radius when roll k is full and when it is on its core.
            let rewind = if k == 0 { [core, full] } else { [full, core] };
            let tension = rewind.map(|r| self.tension_setpoint(r) + t[k] - now);
            [
                self.roll_torque(k, full, v, a, tension[0]),
                self.roll_torque(k, core, v, a, tension[1]),
                self.ratio * v / core,
                tension[0] * full / self.ratio,
                self.inertia_ratio(full),
            ]
        })
    }

    /// The lowest tension's shortfall: the web's minimum tension over the lower span's (above 1: below the minimum; a
    /// slack span counts as 1e9).
    fn slack_ratio(&self, t: [f64; 2]) -> f64 {
        let low = t[0].min(t[1]);
        if low > 0.0 { (self.limits[1] / low).min(1e9) } else { 1e9 }
    }

    /// Every own check, whether or not the config rates it (`rating_checks` leaves out those it does not): the web's
    /// highest tension, its lowest (as the minimum over it, at most 1), the dancer's travel, and per motor the inertia
    /// ratio at the full roll, its torque at the full roll and at the core against its peak torque, its speed at the core
    /// against its highest speed, and the tension's torque at the full roll against its rated torque.
    fn all_checks(&self) -> Vec<RatingCheck> {
        let check = |check: &'static str, signal: String, motor: Option<usize>, limit: f64, key: &str| RatingCheck {
            check,
            signal,
            motor,
            limit,
            life: false,
            pair: None,
            limit_keys: RatingCheck::keys(&[key]),
        };
        let [tension, minimum, travel, ratio, peak, rated, speed] = self.limits;
        let [tension_key, minimum_key, travel_key, ratio_key, peak_key, rated_key, speed_key] = self.limit_keys;
        // The slack ratio is the least tension's rating over the lowest tension: a share of 1 of it.
        let slack = if minimum.is_finite() { 1.0 } else { minimum };
        let mut out = vec![
            check("web-tension", "web.tension_peak".into(), None, tension, tension_key),
            check("web-slack", "web.slack_ratio".into(), None, slack, minimum_key),
            check("dancer-travel", "dancer.position".into(), None, travel, travel_key),
        ];
        for (k, roll) in ROLLS.iter().enumerate() {
            out.extend([
                check("inertia-ratio", format!("{roll}.inertia_ratio_at_full"), Some(k), ratio, ratio_key),
                check("torque-at-full-roll", format!("{roll}.torque_at_full"), Some(k), peak, peak_key),
                check("torque-at-core", format!("{roll}.torque_at_core"), Some(k), peak, peak_key),
                check("speed-at-core", format!("{roll}.speed_at_core"), Some(k), speed, speed_key),
                check(
                    "tension-torque-at-full-roll",
                    format!("{roll}.tension_torque_at_full"),
                    Some(k),
                    rated,
                    rated_key,
                ),
            ]);
        }
        out
    }

    /// Where the rolls' shafts stand, -x the unwind and +x the rewind, m (the drawing's; no force depends on it).
    fn roll_x(&self) -> f64 {
        3.0 * self.roller_radius + self.roll.full + 0.05
    }

    /// As drawn: where the web leaves the two fixed idlers straight down to the dancer, their centres' height, and the
    /// dancer's roller's with the dancer in the middle. The idlers, as large as the dancer's roller, stand so that the web comes
    /// level from a roll half full.
    fn web_heights(&self) -> ([f64; 2], f64) {
        let first = 0.5 * (self.roll.core + self.roll.full) - self.roller_radius;
        let middle = first - self.spans[0];
        ([first, middle + self.spans[1]], middle)
    }

    /// The dancer at its travel `y`, as `scene` draws it: its roller, its slide, the weight on it while it carries one, and
    /// the rod of its cylinder, which stands below.
    fn dancer_parts(&self, y: f64) -> Vec<Part> {
        let (width, rd) = (self.width, self.roller_radius);
        let middle = self.web_heights().1;
        let (z, behind) = (middle - y, 0.5 * width + 0.04);
        let mut parts = Vec::with_capacity(5);
        if self.payload_share > 0.0 && self.payload > 0.0 {
            parts.push(Part::new(
                "payload",
                Shape::Box { size: [0.08, 0.05, 0.05] },
                [0.0, behind, z + 0.09],
                [0.2, 0.7, 0.3],
            ));
        }
        let (foot, reach) = (middle - 0.07 - self.stroke, self.stroke + 0.08);
        let cylinder = Shape::Segment { to: [0.0, behind, foot - 2.0 * reach], width: 0.05 };
        let rod = Shape::Segment { to: [0.0, behind, z - 0.06 - reach - self.stroke], width: 0.02 };
        parts.extend([
            Part::new(
                "dancer-roller",
                Shape::Cylinder { radius: rd, length: width + 0.02 },
                [0.0, 0.0, z],
                [0.62, 0.64, 0.68],
            ),
            Part::new("dancer-slide", Shape::Box { size: [0.06, 0.04, 0.12] }, [0.0, behind, z], [0.2, 0.22, 0.26]),
            Part::new("dancer-cylinder", cylinder, [0.0, behind, foot], [0.3, 0.45, 0.7]),
            Part::new("cylinder-rod", rod, [0.0, behind, z - 0.06], [0.8, 0.81, 0.84]),
        ]);
        parts
    }

    /// The signal list of `effect_signals`.
    fn effect_infos(&self, out: &mut Vec<SignalInfo>) {
        for motor in &self.motors {
            out.extend(TORQUE_PARTS.map(|part| {
                SignalInfo::new(
                    format!("motor.{}.torque_{part}", motor.id),
                    motor.key,
                    &format!("quantity-torque-{part}"),
                    "N m",
                )
            }));
        }
        let gearbox = if self.ratio == 1.0 { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" };
        let powers = [
            ("shaft_unwind", "motor-unwind", "quantity-shaft-friction-power"),
            ("shaft_rewind", "motor-rewind", "quantity-shaft-friction-power"),
            ("gearbox_unwind", "motor-unwind", gearbox),
            ("gearbox_rewind", "motor-rewind", gearbox),
            ("dancer", "group-dancer", "quantity-friction-power"),
            ("web_damping", "group-web", "quantity-damping-power"),
            ("dancer_stops", "group-dancer", "quantity-damping-power"),
            ("web_transport", "group-web", "quantity-web-transport-power"),
            ("cylinder", "group-dancer", "quantity-cylinder-power"),
        ];
        out.extend(
            powers.map(|(id, owner, quantity)| SignalInfo::new(format!("{LOSS_PREFIX}{id}"), owner, quantity, "W")),
        );
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
    }
}

impl Machine for Winder {
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        // (Rigid, the web ties the bodies to each other, and on soft cores the rotors turn apart: the base asks the energy.)
        if !self.elastic || self.cores.is_some() {
            return false;
        }
        let j = self.motion(s).0.j;
        let mut mass = sim_components::base::SpeedMass::new(speeds, out);
        mass.add_own(3, j[0]);
        mass.add_own(4, j[1]);
        mass.add_own(5, self.dancer_total_mass());
        mass.add_own(6, self.roller_inertia);
        true
    }
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }

    /// The line position's roll angles through the ratio, each at the radius of its wound length: the rewind's the line
    /// position, the unwind's the line position plus the web the dancer's trim has had it pay out more.
    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        motors[0] = self.ratio * self.angles_at(tool[0] + self.trim_length)[0];
        motors[1] = self.ratio * self.angles_at(tool[0])[1];
    }
    /// The line position from the motors' angles, as `tool_state` takes it from the rolls'.
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        let (u, r) = (motors[0] / self.ratio, motors[1] / self.ratio);
        tool[0] = 0.5 * (self.paid_out(u) - self.trim_length + self.wound_up(r));
    }

    fn state_len(&self) -> usize {
        if self.elastic { N_ELASTIC + if self.cores.is_some() { 4 } else { 0 } } else { N_RIGID }
    }

    /// At rest at the line position, the dancer in the middle and each span at the tension setpoint: M = L / (1 + T / EA);
    /// the motors hold the tension's torque, -T r_u / i on the unwind and T r_r / i on the rewind.
    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let l = tool[0];
        let ([u, r], [ru, rr]) = (self.angles_at(l), self.radii_at(l));
        let t = self.tension_setpoint(rr);
        *state = if self.elastic {
            let m = self.spans.map(|span| span / (1.0 + t / self.ea));
            let mut rest = vec![u, r, 0.0, 0.0, 0.0, 0.0, 0.0, m[0], m[1], 0.0, 0.0, 0.0];
            rest.resize(self.state_len(), 0.0);
            rest
        } else {
            vec![u, r, 0.0, 0.0, 0.0, 0.0]
        };
        torque[0] = -t * ru / self.ratio;
        torque[1] = t * rr / self.ratio;
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let e = self.eval(s, torque);
        if self.elastic {
            let slack = if e.t.iter().any(|t| *t <= 0.0) { 1.0 } else { 0.0 };
            out[..N_ELASTIC].copy_from_slice(&[
                e.w[0],
                e.w[1],
                e.vy,
                e.acc[0],
                e.acc[1],
                e.ydd,
                e.wdd,
                e.material_rate[0],
                e.material_rate[1],
                slack,
                e.brake_rate[0],
                e.brake_rate[1],
            ]);
            if self.cores.is_some() {
                let own = |k: usize| e.shaft_acc[k].map_or(0.0, |a| a - e.acc[k]);
                out[N_ELASTIC..].copy_from_slice(&[s[N_ELASTIC + 2], s[N_ELASTIC + 3], own(0), own(1)]);
            }
        } else {
            out.copy_from_slice(&[e.w[0], e.w[1], e.acc[0], e.acc[1], e.brake_rate[0], e.brake_rate[1]]);
        }
    }

    /// The line position the rolls stand at: the mean of the web the unwind has paid out, less what the dancer's trim had
    /// it pay out more, and the web the rewind has wound up; with the dancer in the middle both. In the rigid model the
    /// web's travel at the dancer roller, (s_u + s_r) / 2.
    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let w = if self.elastic { [s[3], s[4]] } else { [s[2], s[3]] };
        pos[0] = 0.5 * (self.paid_out(s[0]) - self.trim_length + self.wound_up(s[1]));
        vel[0] = 0.5 * (self.unwind_radius(s[0]) * w[0] - self.trim_speed + self.rewind_radius(s[1]) * w[1]);
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        let (phi, v) = ([s[0], s[1]], vel[0]);
        let w = [v / self.unwind_radius(phi[0]), v / self.rewind_radius(phi[1])];
        if self.elastic {
            (s[3], s[4], s[5], s[6]) = (w[0], w[1], 0.0, v / self.roller_radius);
        } else {
            (s[2], s[3]) = (w[0], w[1]);
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        let w = self.shafts(s, if self.elastic { [s[3], s[4]] } else { [s[2], s[3]] });
        for k in 0..2 {
            pos[k] = self.ratio * if self.cores.is_some() { s[k] + s[N_ELASTIC + k] } else { s[k] };
            vel[k] = self.ratio * w[k];
        }
    }

    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        self.feedforward_torque_moving(pos, &[0.0], acc, out);
    }
    /// The tension's torque and the inertia compensation at the radii of the line position (`roll_torque`), the
    /// spans' tensions those of the rigid model at rest (`rigid_span_tensions`).
    fn feedforward_torque_moving(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut [f64]) {
        let (r, t) = (self.radii_at(pos[0]), self.rigid_span_tensions(pos[0], acc[0]));
        for k in 0..2 {
            out[k] = self.roll_torque(k, r[k], vel[0], acc[0], t[k]);
        }
    }
    /// The rigid model's inverse dynamics at motor angles, speeds and accelerations of their own: the dancer then moves
    /// at half the surfaces' difference, and the two tensions follow from its balance and the roller's.
    fn rigid_motor_torque(&self, angle: &[f64], speed: &[f64], acc: &[f64], out: &mut [f64]) {
        let (i, h, rd) = (self.ratio, self.roll.thickness, self.roller_radius);
        let phi = [angle[0] / i, angle[1] / i];
        let (w, wdot) = ([speed[0] / i, speed[1] / i], [acc[0] / i, acc[1] / i]);
        let r = [self.unwind_radius(phi[0]), self.rewind_radius(phi[1])];
        let v = [r[0] * w[0], r[1] * w[1]];
        let a = [r[0] * wdot[0] - h * w[0] * w[0] / TAU, r[1] * wdot[1] + h * w[1] * w[1] / TAU];
        let y = 0.5 * (self.paid_out(phi[0]) - self.wound_up(phi[1]));
        let vy = 0.5 * (v[0] - v[1]);
        let m = self.dancer_total_mass();
        let push = self.cylinder_force(r[1]) - self.air_spring * y + m * self.g + self.stop(y, vy)[0];
        let sum = push - m * 0.5 * (a[0] - a[1]);
        let diff = self.roller_inertia * 0.5 * (a[0] + a[1]) / (rd * rd);
        let t = [0.5 * (sum - diff), 0.5 * (sum + diff)];
        out[0] = (self.roll_inertia(r[0]) * wdot[0] - t[0] * r[0]) / i;
        out[1] = (self.roll_inertia(r[1]) * wdot[1] + t[1] * r[1]) / i;
    }

    /// The motors' shaft friction and the gearboxes' drag at their speeds, and the dancer roller's drag through the web:
    /// it takes R (T2 - T1),
    /// so T1 = T - drag / (2 R) and T2 = T + drag / (2 R), r / i of each at the motors.
    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        let (r, v, rd) = (self.radii_at(pos[0]), vel[0], self.roller_radius);
        let drag = self.roller_friction.at(v / rd);
        for k in 0..2 {
            let speed = self.ratio * v / r[k];
            out[k] = self.motor_friction.at(speed)
                + self.drag.torque(speed, self.oil[k])
                + drag * r[k] / (2.0 * rd * self.ratio);
        }
    }
    /// The roller's drag of `steady_friction` as Coulomb and viscous parts; the motors' shafts are their own.
    fn rigid_friction(&self, pos: &[f64], dir: &[f64], out: &mut Vec<[f64; 2]>) {
        let (r, rd) = (self.radii_at(pos[0]), self.roller_radius);
        let [c, b, _] = self.roller_friction.0;
        for rk in r {
            let share = rk / (2.0 * rd * self.ratio);
            out.push([c * dir[0].signum() * share, b * dir[0] / rd * share]);
        }
    }
    /// The own checks in the rigid model (`rating_checks`): the spans' tensions of `rigid_span_tensions`, the figures
    /// at the rolls' ends, and no dancer travel (the rigid model holds it in the middle): NaN.
    fn rigid_checks(&self, pos: &[f64], vel: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let t = self.rigid_span_tensions(pos[0], acc[0]);
        let mut all = vec![t[0].max(t[1]), self.slack_ratio(t), f64::NAN];
        for f in self.end_figures(vel[0], acc[0], t, self.radii_at(pos[0])[1]) {
            all.extend([f[4], f[0], f[1], f[2], f[3]]);
        }
        // In the order of `rating_checks`, which leaves out a check whose rating the config has none of.
        out.extend(self.all_checks().iter().zip(all).filter(|(c, _)| c.limit.is_finite()).map(|(_, v)| v));
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(&self.eval(s, &[0.0, 0.0])).iter().sum()
    }

    /// The two rolls at their radii, the idlers between them and the dancer with its weight.
    fn own_parts(&self, s: &[f64]) -> sim_core::OwnParts {
        let scene = Scene::solid(|out| self.scene(s, out));
        let joints = vec![(0, 1), (0, 2), (0, 3), (0, 4)];
        sim_core::OwnParts::drawn(&scene.parts, joints, |part, k| match part.id {
            "frame" | "motor" | "gearbox" => Some(0),
            "roll" | "core" => Some(1 + k),
            "dancer-roller" | "dancer-slide" | "payload" => Some(3),
            "idler" => Some(4),
            _ => None,
        })
    }
    /// What moves and can hit an obstacle: the dancer's slide and the weight on it, as `scene` draws them; the rolls are
    /// `collision_capsules`.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        let y = self.eval(s, &[0.0, 0.0]).y;
        sim_core::scene::scene_boxes(&self.dancer_parts(y), &["dancer-slide", "payload"])
    }
    /// The rolls, which turn in place but grow and shrink: each a cylinder at its radius, its round ends within its width.
    fn collision_capsules(&self, s: &[f64]) -> Vec<sim_core::Capsule> {
        let radii = [self.unwind_radius(s[0]), self.rewind_radius(s[1])];
        let at = self.roll_x();
        std::iter::zip([-at, at], radii)
            .map(|(x, radius)| {
                let end = (0.5 * self.width - radius).max(0.0);
                sim_core::Capsule { from: [x, -end, 0.0], to: [x, end, 0.0], radius }
            })
            .collect()
    }
    /// None: the rolls' shafts stand still, and the dancer's stops keep it under them.
    fn self_collision_capsules(&self, _s: &[f64]) -> Vec<sim_core::Capsule> {
        Vec::new()
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.drives_off = engaged;
    }
    /// What can touch is the dancer, which the web holds and no motor moves, and a roll, whose surface moves out or in by
    /// the web's thickness a turn (`collision_bodies`, `collision_capsules`). The push acts on the dancer's travel y, in its
    /// balance, and on the two rolls' angles, or in the rigid model on the web wound up, r w of the rewind's angle: beside y
    /// its other coordinate. An obstacle does not rub: no friction on the roll's surface.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.obstacle = force[0];
        self.obstacle_on_rolls = if self.elastic { [force[1], force[2]] } else { [0.0, force[1]] };
        true
    }
    fn contact_axes(&self) -> usize {
        if self.elastic { 3 } else { 2 }
    }
    /// The dancer's travel y (down) and the rolls' angles, in the rigid model y and the web wound up; and their rates.
    fn contact_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        if self.elastic {
            pos[..3].copy_from_slice(&[s[2], s[0], s[1]]);
            vel[..3].copy_from_slice(&[s[5], s[3], s[4]]);
        } else {
            let (wound, v) = (self.wound_up(s[1]), [self.unwind_radius(s[0]) * s[2], self.rewind_radius(s[1]) * s[3]]);
            pos[..2].copy_from_slice(&[0.5 * (self.paid_out(s[0]) - wound), wound]);
            vel[..2].copy_from_slice(&[0.5 * (v[0] - v[1]), v[1]]);
        }
    }
    /// In the rigid model the rolls turned on (to the first order in the move) to where the dancer and the web stand so.
    fn contact_placed(&self, s: &[f64], at: &[f64], out: &mut Vec<f64>) {
        out.clear();
        out.extend_from_slice(s);
        if self.elastic {
            (out[2], out[0], out[1]) = (at[0], at[1], at[2]);
        } else {
            let (paid, wound) = (self.paid_out(s[0]), self.wound_up(s[1]));
            out[0] += (2.0 * at[0] + at[1] - paid) / self.unwind_radius(s[0]);
            out[1] += (at[1] - wound) / self.rewind_radius(s[1]);
        }
    }

    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let part = |id: String, kinds: &[&'static str], needs| sim_core::FaultPart { id, kinds: kinds.to_vec(), needs };
        let roll = |roll| part(format!("roll.{roll}"), &["eccentric", "core_slip"], Some("web_stretch"));
        let brake = |roll| part(format!("brake.{roll}"), &["stuck_open"], Some("holding_brake"));
        let dancer = [
            part("dancer".into(), &["sensor_drift"], Some("dancer.position_loop")),
            part("dancer".into(), &["pressure_lost"], None),
        ];
        ROLLS.map(roll).into_iter().chain(ROLLS.map(brake)).chain(dancer).collect()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        if (part, kind) == ("dancer", "sensor_drift") {
            self.sensor_off = severity * self.sensor_off_at_full;
            return true;
        }
        if (part, kind) == ("dancer", "pressure_lost") {
            self.air = 1.0 + severity * (self.air_at_full - 1.0);
            return true;
        }
        let Some((of, k)) = part.split_once('.').and_then(|(of, id)| Some((of, ROLLS.iter().position(|r| *r == id)?)))
        else {
            return false;
        };
        match (of, kind) {
            ("roll", "eccentric") => self.off_centre[k] = severity * self.off_centre_at_full,
            ("brake", "stuck_open") => self.brake_open[k] = severity >= 0.5,
            ("roll", "core_slip") => {
                if let Some(cores) = &mut self.cores
                    && (severity > 0.0 || cores.loose[k].is_some())
                {
                    let holds = if severity > 0.0 { (cores.full / severity).min(cores.sound) } else { cores.sound };
                    cores.loose[k] = Some((holds, cores.loose[k].map_or(f64::NAN, |(_, rest)| rest)));
                }
            }
            _ => return false,
        }
        true
    }

    fn fault_event(&mut self, state: &mut [f64], part: &str, kind: &str, _severity: f64) {
        let Some(k) = ROLLS.iter().position(|r| part == format!("roll.{r}")).filter(|_| kind == "core_slip") else {
            return;
        };
        let e = self.eval(state, &[0.0, 0.0]);
        let web = [e.t[0] * e.r[0], -e.t[1] * e.r[1]][k];
        if let Some(cores) = &mut self.cores
            && let Some((most, rest)) = &mut cores.loose[k]
            && rest.is_nan()
        {
            *rest = state[N_ELASTIC + k] + web.clamp(-*most, *most) / cores.spring[0];
        }
    }
    /// Per roll whether its core has come loose and where it hangs.
    fn breakage(&self) -> Vec<f64> {
        let core = |c: &Option<(f64, f64)>| c.map_or([0.0, 0.0], |(_, rest)| [1.0, rest]);
        self.cores.as_ref().map_or(Vec::new(), |c| c.loose.iter().flat_map(core).collect())
    }
    fn set_breakage(&mut self, breakage: &[f64]) {
        let Some(cores) = &mut self.cores else { return };
        for (core, was) in cores.loose.iter_mut().zip(breakage.chunks(2)) {
            if was[0] == 1.0 {
                *core = Some((core.map_or(cores.sound, |(holds, _)| holds), was[1]));
            }
        }
    }
    fn take_fault_energy(&mut self) -> f64 {
        self.cores.as_mut().map_or(0.0, |c| -std::mem::take(&mut c.heat))
    }

    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if self.elastic { vec![(0, &self.web)] } else { Vec::new() }
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if self.elastic { vec![&mut self.web] } else { Vec::new() }
    }

    /// The dancer's position loop, every base step while the drives are on: the trim v = -(Kp e + integral), e the
    /// dancer's travel from the middle (down: too much web between the rolls, so the unwind slows), held to the most it
    /// may trim, the integrator Kp / Tn e (held while the trim is at its limit); the unwind's setpoint moves on by
    /// i v / r_u. While the drives are off the trim tracks what the rolls stand at: the web the unwind paid out more than
    /// the rewind took up (the dancer's travel, two spans of it), so that enabled again both motors' setpoints are where
    /// they stand. Before 15 November 2026 a re-enable after a coast set both rolls to the mean of the two, yanked them
    /// by the dancer's travel and tripped a weak DC link again.
    fn after_step(&mut self, s: &mut [f64], dt: f64) {
        if self.elastic && self.web.limit.is_finite() {
            self.slide_web(s);
        }
        if let Some(cores) = &mut self.cores {
            cores.slide(&s[N_ELASTIC..], dt);
        }
        if self.drives_off {
            (self.trim_speed, self.trim_integral) = (0.0, 0.0);
            self.trim_length = self.paid_out(s[0]) - self.wound_up(s[1]);
            return;
        }
        if !self.position_loop {
            self.trim_speed = 0.0;
            return;
        }
        let e = self.eval(s, &[0.0, 0.0]);
        let [kp, tn, most] = self.trim_gains;
        // (What the loop has of the dancer's place is the sensor's reading.)
        let read = e.y + self.sensor_off;
        let wanted = -(kp * read + self.trim_integral);
        self.trim_speed = wanted.clamp(-most, most);
        if self.trim_speed == wanted {
            self.trim_integral += kp / tn * read * dt;
        }
        self.trim_length += self.trim_speed * dt;
    }
    fn memory(&self) -> Vec<f64> {
        vec![self.trim_length, self.trim_integral, self.trim_speed]
    }
    fn set_memory(&mut self, memory: &[f64]) {
        (self.trim_length, self.trim_integral, self.trim_speed) = (memory[0], memory[1], memory[2]);
    }

    /// The dancer on the web with the rolls held: the two spans and the air spring, k = EA / L1 + EA / L2 + k_air, on the
    /// dancer and what it carries, f = sqrt(k / m) / (2 pi), damped by the web's material damping (EA tau / L each) and
    /// the slide's viscous friction; and the roller turning on the spans, one stretching as the other gives,
    /// k = R^2 (EA / L1 + EA / L2) on J_d. The dancer in the middle; none in the rigid model.
    fn modes(&self, _tool_pose: &[f64]) -> Vec<Mode> {
        if !self.elastic {
            return Vec::new();
        }
        let web = self.ea / self.spans[0] + self.ea / self.spans[1];
        let m = self.dancer_total_mass();
        let (k, c) = (web + self.air_spring, web * self.damping_time + self.slide_friction.0[1]);
        let w = (k / m).sqrt();
        let rd = self.roller_radius;
        let (kr, cr) = (rd * rd * web, rd * rd * web * self.damping_time + self.roller_friction.0[1]);
        let wr = (kr / self.roller_inertia).sqrt();
        let mut modes = vec![
            Mode { hz: w / TAU, damping: c / (2.0 * m * w) },
            Mode { hz: wr / TAU, damping: cr / (2.0 * self.roller_inertia * wr) },
        ];
        modes.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        modes
    }
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.modes(tool_pose).first().map(|m| m.hz)
    }

    /// In the frame of the scene, the rolls' axes along y at z = 0: the dancer and what it carries moving along z (down
    /// as y grows), the rolls with their rotors and the roller spinning about y. The web's weight moving from one roll
    /// to the other over the run is left out (minutes, not a vibration).
    fn frame_momentum(&self, s: &[f64]) -> Option<FrameMomentum> {
        use sim_components::base::{add_point, add_spin};
        let e = self.motion(s).0;
        let mut f = FrameMomentum { gravity: [0.0, 0.0, -self.g], ..Default::default() };
        let depth = 0.5 * (self.spans[0] + self.spans[1]);
        add_point(&mut f, self.dancer_total_mass(), [0.0, 0.0, -depth - e.y], [0.0, 0.0, -e.vy]);
        let rotor = self.ratio * self.ratio * self.j_rotor;
        // Both rolls turn clockwise seen from the front (about -y) as the line runs forward; the roller the other way.
        for k in 0..2 {
            add_spin(&mut f, [0.0, -1.0, 0.0], e.j[k] - rotor + self.ratio * self.j_rotor, e.w[k]);
        }
        add_spin(&mut f, [0.0, 1.0, 0.0], self.roller_inertia, e.wd);
        Some(f)
    }

    fn rating_checks(&self) -> Vec<RatingCheck> {
        self.all_checks().into_iter().filter(|c| c.limit.is_finite()).collect()
    }

    /// With effects.thermal_feedback: each gearbox's efficiency and its lubricant's viscosity (its drag) at its rise, in the
    /// order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some(law) = &self.thermal else { return };
        for (k, rise) in rises.iter().enumerate().take(2) {
            (self.efficiency[k], self.oil[k]) = (law.gearbox_efficiency(*rise), law.viscosity_factor(*rise));
        }
    }

    /// The two gearboxes, which warm with their losses (`power.gearbox_<motor>`) with effects.part_heating or
    /// effects.thermal_feedback; none where the ratio is 1 (a coupling).
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        if self.ratio == 1.0 {
            return Vec::new();
        }
        [("gearbox_unwind", "motor-unwind", 0), ("gearbox_rewind", "motor-rewind", 1)]
            .map(|(id, owner_key, scene_index)| ThermalPart {
                id,
                kind: "gearbox",
                owner_key,
                scene_part: "gearbox",
                scene_index,
            })
            .into()
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out: Vec<SignalInfo> = [
            ("web.span.1.tension", "web-span-1", "quantity-tension", "N"),
            ("web.span.2.tension", "web-span-2", "quantity-tension", "N"),
            ("web.tension_peak", "group-web", "quantity-tension-peak", "N"),
            ("web.slack_ratio", "group-web", "quantity-slack-ratio", ""),
            ("web.tension_setpoint", "group-web", "quantity-tension-setpoint", "N"),
            ("web.slack_time", "group-web", "quantity-web-slack-time", "s"),
            ("dancer.position", "group-dancer", "quantity-position", "m"),
            ("dancer.speed", "group-dancer", "quantity-speed", "m/s"),
            ("dancer.load_force", "group-dancer", "quantity-cylinder-force", "N"),
            ("dancer.trim_speed", "group-dancer", "quantity-trim-speed", "m/s"),
            ("rewind.radius_from_speeds", "motor-rewind", "quantity-radius-from-speeds", "m"),
            ("gearbox.unwind.output_torque", "motor-unwind", "quantity-gearbox-torque", "N m"),
            ("gearbox.rewind.output_torque", "motor-rewind", "quantity-gearbox-torque", "N m"),
        ]
        .into_iter()
        .map(|(id, owner, quantity, unit)| SignalInfo::new(id, owner, quantity, unit))
        .collect();
        for (roll, motor) in ROLLS.iter().zip(&self.motors) {
            for (what, quantity, unit) in [
                ("radius", "quantity-radius", "m"),
                ("inertia_ratio", "quantity-inertia-ratio", ""),
                ("inertia_ratio_at_full", "quantity-inertia-ratio-at-full", ""),
                ("torque_at_full", "quantity-torque-at-full", "N m"),
                ("torque_at_core", "quantity-torque-at-core", "N m"),
                ("speed_at_core", "quantity-speed-at-core", "rad/s"),
                ("tension_torque_at_full", "quantity-tension-torque-at-full", "N m"),
            ] {
                out.push(SignalInfo::new(format!("{roll}.{what}"), motor.key, quantity, unit));
            }
        }
        self.effect_infos(&mut out);
        out
    }

    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let e = self.eval(s, torque);
        let (v, a) = self.line(&e);
        // The rewind's radius as a drive works it out from the speeds: the unwind's radius times its speed over the
        // rewind's (equal surface speeds), where the rewind turns.
        let from_speeds = if e.w[1].abs() > 1e-9 { e.r[0] * e.w[0] / e.w[1] } else { e.r[1] };
        out.extend([
            e.t[0],
            e.t[1],
            e.t[0].max(e.t[1]),
            self.slack_ratio(e.t),
            self.tension_setpoint(e.r[1]),
            if self.elastic { s[9] } else { 0.0 },
            e.y,
            e.vy,
            e.load,
            self.trim_speed,
            from_speeds,
        ]);
        // What each gearbox passes on to its roll: its factor times the ratio times the torque at its input.
        out.extend((0..2).map(|k| e.factor[k] * self.ratio * e.gear_input[k]));
        let figures = self.end_figures(v, a, e.t, e.r[1]);
        for k in 0..2 {
            let [full, core, speed, tension, ratio] = figures[k];
            out.extend([e.r[k], self.inertia_ratio(e.r[k]), ratio, full, core, speed, tension]);
        }
    }

    /// Per motor: inertia J w' / i (roll, core and rotor), no gravity (the dancer's weight is taken off by its cylinder),
    /// its shaft friction and its gearbox's loss at the rotor ((1 - factor) times its input torque), and the rest (the
    /// web's tension); the losses; the energy parts.
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let e = self.eval(s, torque);
        for k in 0..2 {
            let gearbox = (1.0 - e.factor[k]) * e.gear_input[k];
            let parts = [e.j[k] * e.acc[k] / self.ratio, 0.0, e.shaft[k] + gearbox];
            out.extend(parts);
            out.push(torque[k] - parts.iter().sum::<f64>());
        }
        out.extend(self.losses(&e));
        out.extend(self.energy_parts(&e));
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(&self.eval(s, torque)));
    }

    /// Seen from the front: the unwind roll on the left, the rewind on the right, both turning clockwise with their motors
    /// behind them, the dancer's roller below in the middle on its slide with the cylinder under it. The web leaves the top of
    /// the unwind, goes over a fixed idler straight down, round the dancer's roller, straight up and over the other idler onto
    /// the rewind; it is shaded by its tension against the setpoint.
    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{self, ARC, Motor, UPRIGHT};
        let e = self.eval(s, &[0.0, 0.0]);
        let (width, rd) = (self.width, self.roller_radius);
        let (idlers, middle) = self.web_heights();
        let x = self.roll_x();
        let phi = [s[0], s[1]];
        out.labels.clear();
        out.parts.clear();
        let (grey, dark) = ([0.62, 0.64, 0.68], [0.22, 0.24, 0.28]);
        let (mut angle, mut speed) = ([0.0; 2], [0.0; 2]);
        self.motor_state(s, &mut angle, &mut speed);
        // The frame wall the rolls hang on, behind the drives: dark, so that rolls, web and dancer stand out against it,
        // from above the full rolls down past the dancer's cylinder.
        let wall = 0.5 * width + 0.36;
        let (top, bottom) = (self.roll.full.max(idlers[0].max(idlers[1])) + 0.05, middle - 3.0 * self.stroke - 0.3);
        let size = [2.0 * (x + self.roll.full) + 0.1, 0.02, top - bottom];
        out.parts.push(Part::new("frame", Shape::Box { size }, [0.0, wall, 0.5 * (top + bottom)], dark));
        let (far, faces) = (0.5 * size[0] - 0.08, [wall - 0.01, wall + 0.01]);
        draw::wall_feet(&mut out.parts, [-far, far], faces, bottom, [0.4, 0.25]);
        let seen = |id, size: [f64; 3], at: [f64; 3], color| Part::new(id, Shape::Box { size }, at, color).seen();
        for (k, centre) in [-x, x].into_iter().enumerate() {
            let turn = -phi[k];
            let front = |depth: f64| [centre, -0.5 * width - depth, 0.0];
            let round = |radius: f64, length: f64| Shape::Cylinder { radius, length };
            out.parts.extend([
                Part::new("roll", round(e.r[k], width), [centre, 0.0, 0.0], [0.85, 0.82, 0.7]).turned(turn),
                Part::new("core", round(self.roll.core, width + 0.04), [centre, 0.0, 0.0], [0.55, 0.4, 0.25])
                    .turned(turn),
                // A stripe across the roll's front face, turning with it: the roll's size and its turn at a glance.
                Part::new(
                    "roll-mark",
                    Shape::Box { size: [1.9 * e.r[k], 0.004, 0.012] },
                    front(0.003),
                    [0.45, 0.35, 0.2],
                )
                .turned(turn),
                Part::new(
                    "roll-spoke",
                    Shape::Box { size: [1.8 * self.roll.core, 0.004, 0.2 * self.roll.core] },
                    front(0.022),
                    [0.1, 0.1, 0.1],
                )
                .turned(turn),
                Part::new("shaft", round(0.02, 0.06), [centre, 0.5 * width + 0.03, 0.0], [0.7, 0.7, 0.74])
                    .turned(turn)
                    .seen(),
            ]);
            // Seen from the front, where its shaft points, the rotor turns clockwise with its roll.
            let motor = Motor {
                size: [0.1, 0.16, 0.1],
                gearbox: Some([0.045, 0.09]),
                rotor: angle[k],
                reversed: true,
                color: [0.9, 0.45, 0.1],
            };
            let output = [centre, 0.5 * width + 0.055, 0.0];
            draw::motor(&mut out.parts, motor, &UPRIGHT, output);
            let plug = motor.plug(&UPRIGHT, output);
            // Its cable goes into a connector in the wall and from there down behind it to the floor.
            let (through, height) = (centre + 0.11, plug[1][2] + 0.03);
            let at = |y: f64, z: f64| [through, wall + y, z];
            draw::motor_cable(&mut out.parts, &[plug[0], plug[1], at(-0.09, height), at(-0.035, height)]);
            let behind = [at(0.01, height), at(0.045, height), at(0.045, height - 0.1), at(0.03, bottom + 0.15)];
            let floor = [at(0.05, bottom + 0.01), at(0.25, bottom + 0.01)];
            draw::motor_cable(&mut out.parts, &[&behind[..], &floor[..]].concat());
            out.parts.push(seen("bracket", [0.12, 0.29, 0.02], [centre, wall - 0.155, -0.062], grey));
        }
        out.parts.extend(self.dancer_parts(e.y));
        // The web that went over the rollers: what left the unwind, and at the dancer less what its travel took up.
        let gone = [self.paid_out(phi[0]), self.wound_up(phi[1])];
        let bar = |length: f64| Shape::Box { size: [1.7 * rd, length, 0.25 * rd] };
        for ((side, z), gone) in [-1.0, 1.0].into_iter().zip(idlers).zip(gone) {
            let (at, turn) = ([side * 2.0 * rd, 0.0, z], -gone / rd);
            let roller = Shape::Cylinder { radius: rd, length: width + 0.02 };
            out.parts.push(Part::new("idler", roller, at, [0.5, 0.5, 0.55]).turned(turn));
            out.parts.push(Part::new("idler-bar", bar(width + 0.026), at, [0.9; 3]).turned(turn).seen());
            let axle = Shape::Cylinder { radius: 0.3 * rd, length: 0.35 };
            out.parts.push(Part::new("axle", axle, [at[0], wall - 0.185, z], [0.7, 0.7, 0.74]).seen());
        }
        let rolled = (gone[0] - e.y) / rd;
        out.parts.iter_mut().filter(|p| p.id == "dancer-roller").for_each(|p| p.angle = rolled);
        out.parts
            .push(Part::new("idler-bar", bar(width + 0.026), [0.0, 0.0, middle - e.y], [0.9; 3]).turned(rolled).seen());
        // The slide's guide, off the wall.
        let (long, behind) = (2.0 * self.stroke + 0.2, 0.5 * width + 0.07);
        out.parts.push(seen("rail", [0.03, 0.02, long], [0.0, behind, middle], [0.7, 0.7, 0.74]));
        for z in [-0.5 * long + 0.02, 0.5 * long - 0.02] {
            out.parts.push(seen("bracket", [0.05, 0.28, 0.03], [0.0, wall - 0.15, middle + z], grey));
        }
        let foot = middle - 0.07 - self.stroke - 0.06;
        out.parts.push(seen("bracket", [0.07, 0.3, 0.03], [0.0, wall - 0.16, foot], grey));
        let hose = [
            [0.025, 0.5 * width + 0.04, foot - 0.04],
            [0.08, 0.5 * width + 0.12, foot - 0.05],
            [0.1, wall - 0.01, foot - 0.02],
        ];
        draw::hose(&mut out.parts, &hose);
        let set = self.tension_setpoint(e.r[1]).max(1.0);
        let shade = e.t.map(|t| ((t - set) / set).clamp(-1.0, 1.0) as f32);
        let round = [
            ([-x, 0.0], -e.r[0]),
            ([-2.0 * rd, idlers[0]], -rd),
            ([0.0, middle - e.y], rd),
            ([2.0 * rd, idlers[1]], -rd),
            ([x, 0.0], -e.r[1]),
        ];
        let (way, _) = draw::round_pulleys(&round, false);
        // Of the same paper as the rolls.
        for (i, p) in way.windows(2).enumerate().filter(|(_, p)| p[0] != p[1]) {
            let strip = Shape::Segment { to: [p[1][0], 0.0, p[1][1]], width };
            let half = 2 * (ARC + 1) + ARC / 2;
            let part = Part::new("web", strip, [p[0][0], 0.0, p[0][1]], [0.85, 0.82, 0.7]);
            out.parts.push(part.highlighted(shade[usize::from(i >= half)]));
        }
        for (k, centre) in [-x, x].into_iter().enumerate() {
            out.labels.push(Label {
                pos: [centre, 0.0, self.roll.full + 0.08],
                owner_key: self.motors[k].key,
                value: speed[k] * 60.0 / TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            });
        }
        let depth = middle - e.y;
        out.labels.extend([
            Label { pos: [0.15, 0.0, depth], owner_key: "group-dancer", value: e.y, unit_key: "unit-m", decimals: 4 },
            // On the unwind's span, halfway down: clear of the motors' labels over the rolls and the dancer's.
            Label {
                pos: [-rd, 0.0, 0.5 * (idlers[0] + depth)],
                owner_key: "group-web",
                value: e.t[0].max(e.t[1]),
                unit_key: "unit-n",
                decimals: 1,
            },
        ]);
    }

    /// On the dancer the two spans' pull, what its cylinder presses it down with, its slide's friction and its stops; on the
    /// rolls the web's pull.
    fn forces(&self, s: &[f64], torque: &[f64], out: &mut Vec<sim_core::Arrow>) {
        let e = self.eval(s, torque);
        let (rd, (idlers, middle)) = (self.roller_radius, self.web_heights());
        let z = middle - e.y;
        let mut on = |pos: [f64; 3], force: [f64; 3], owner_key| out.push(sim_core::Arrow { pos, force, owner_key });
        on([-rd, 0.0, z], [0.0, 0.0, e.t[0]], "force-web");
        on([rd, 0.0, z], [0.0, 0.0, e.t[1]], "force-web");
        let behind = 0.5 * self.width + 0.04;
        on([0.0, behind, z - 0.06], [0.0, 0.0, -e.load], "force-cylinder");
        on([0.02, behind, z], [0.0, 0.0, e.slide], "force-guide");
        on([-0.02, behind, z], [0.0, 0.0, -e.stop[0]], "force-stop");
        on([0.0, behind, z + 0.06], [0.0, 0.0, -self.obstacle], "force-contact");
        let x = 3.0 * rd + self.roll.full + 0.05;
        for (side, k) in [(-1.0, 0), (1.0, 1)] {
            // Along the tangent of roll and idler.
            let round = [([side * x, 0.0], side * e.r[k]), ([side * 2.0 * rd, idlers[k]], side * rd)];
            let (way, _) = sim_core::draw::round_pulleys(&round, false);
            let [from, to] = [way[0], way[sim_core::draw::ARC + 1]];
            let long = (to[0] - from[0]).hypot(to[1] - from[1]);
            let force = [e.t[k] * (to[0] - from[0]) / long, 0.0, e.t[k] * (to[1] - from[1]) / long];
            on([from[0], 0.0, from[1]], force, "force-web");
        }
    }
}

#[cfg(test)]
mod tests;
