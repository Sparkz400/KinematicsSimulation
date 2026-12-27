//! Single-axis test machine: a motor at the left end drives a carriage through a belt loop around an
//! idler at the right end. x = r * pulley angle. Component checks run here once and then hold for
//! every machine that uses the component.
//!
//! The motor pulley cuts the belt into two sections of uniform tension:
//! section 1 runs from the pulley straight to the carriage (length const + x, belt fed in by + r a),
//! section 2 from the pulley around the idler to the carriage (length const - x, fed by - r a).
//! Belt force on the carriage: T2 - T1. Belt torque on the pulley: r (T1 - T2).

use sim_components::mech::{
    Belt, CableChain, Gearbox, HardStop, HoldingBrake, JUMP_STATES, Lugre, Ripple, SectionForce, ShaftFriction,
    ThermalFeedback, ToothJump, ToothMesh, drive_excitations, span_detuning, span_frequency, wrap_angle,
};
use sim_core::balance::{Balance, Balancer};
use sim_core::draw::{M3, apply, inclined};
use sim_core::{
    Arrow, AxisInfo, BeltSection, Config, ConfigError, ENERGY_PARTS, FRICTION_SIGNALS, FrictionContact, LOSS_PREFIX,
    Label, Machine, MachineEntry, Mode, MotorInfo, Part, Scene, Shape, SignalInfo, TORQUE_PARTS, ThermalPart,
};

pub static ENTRY: MachineEntry = MachineEntry {
    id: "single-axis",
    key: "machine-single-axis",
    default_config: include_str!("../default.toml"),
    i18n: &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))],
    simple: include_str!("../simple.toml"),
    design: include_str!("../design.toml"),
    build,
    suite_configs,
};

const G: f64 = 9.80665;

/// Effects that take energy out or put it in; the standard suite runs with them off.
pub const LOSSY_EFFECTS: [&str; 12] = [
    "belt_damping",
    "guide_friction",
    "load_dependent_friction",
    "motor_friction",
    "gearbox_drag",
    "gearbox_lost_motion",
    "gearbox_efficiency",
    "torque_ripple",
    "tooth_meshing",
    "temperature",
    "process_force",
    "holding_brake",
];

fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    sim_components::base::mount(cfg, Box::new(SingleAxis::new(cfg)?))
}

/// The values the tests' hand calculations and the files in `reference/` are written for, where the shipped config has
/// had a catalogue part's since 24 December 2026: they prove the equations, not the shipped values.
pub const HAND_VALUES: [&str; 6] = [
    "geometry.pulley_radius_m = 0.02",
    "belt.stiffness_ea_n = 500000.0",
    "belt.mass_kg_m = 0.1",
    "ratings.belt_max_tension_n = 1500.0",
    "ratings.guide_max_load_n = 2000.0",
    "ratings.guide_dynamic_load_rating_n = 5000.0",
];

/// The shipped config with `HAND_VALUES`, without what `by_hand` leaves out.
pub fn hand_config() -> Config {
    let mut cfg = sim_core::testkit::by_hand(ENTRY.config());
    HAND_VALUES.iter().chain(&sim_core::testkit::HAND_DRIVE_TRAIN).for_each(|v| cfg.set_text(v).unwrap());
    cfg.set_text("drive.velocity_kp_nm_s_rad = 0.025").unwrap();
    cfg.set_text("drive.friction_feedforward_torque_nm = [0.084, 0.192]").unwrap();
    cfg
}

/// The default config with every loss switched off.
pub fn lossless_config() -> Config {
    let mut cfg = hand_config();
    for effect in LOSSY_EFFECTS {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    cfg.set_text("gearbox.damping_nm_s_rad = 0.0").unwrap();
    cfg.set_text("hard_stop.damping_n_s_m = 0.0").unwrap();
    cfg.set_text("cable_chain.drag_n = 0.0").unwrap();
    cfg
}

/// Loss-free rigid and full models, level and inclined (so that gravity takes part).
fn suite_configs() -> Vec<Config> {
    let mut out = Vec::new();
    for (elastic, incline) in [(false, 0.0), (false, 30.0), (true, 0.0), (true, 30.0)] {
        let mut cfg = lossless_config();
        // The inclined runs have the tooth stiffness and the cable chain in, so the energy check covers the
        // belt with and without, and the chain where its weight counts.
        cfg.set_text(&format!("effects.belt_tooth_stiffness = {}", incline > 0.0)).unwrap();
        cfg.set_text(&format!("effects.cable_chain = {}", incline > 0.0)).unwrap();
        cfg.set_text(&format!("effects.part_heating = {}", incline > 0.0)).unwrap();
        // The effects of 13 November in the level elastic run: no loss is on, so the parts stay at ambient, and no tooth
        // jumps; the slip states and the span signals are there all the same. Not in the inclined one: nothing damps it,
        // its gearbox knocks through the backlash, and a tooth climbing out and falling back sends it another way.
        for effect in ["thermal_feedback", "belt_tooth_jump", "belt_span_vibration", "belt_wrap"] {
            cfg.set_text(&format!("effects.{effect} = {}", elastic && incline == 0.0)).unwrap();
        }
        cfg.set_text(&format!("effects.belt_stretch = {elastic}")).unwrap();
        cfg.set_text(&format!("geometry.incline_deg = {incline:.1}")).unwrap();
        out.push(cfg);
    }
    out
}

pub struct SingleAxis {
    elastic: bool,
    r: f64,
    /// Unstretched belt fed per radian of pulley. The pulley radius holds at pretension, where the
    /// belt is already stretched, so that the kinematics are exact for an evenly tensioned belt.
    r_mat: f64,
    span_min: f64,
    m_carriage: f64,
    m_payload: f64,
    j_rotor: f64,
    /// Pulley inertia including the belt mass.
    j_pulley: f64,
    /// Gravity along the axis (pulling towards -x) and into the guide.
    g_along: f64,
    g_normal: f64,
    belt: Belt,
    /// Unstretched belt per section at x = 0 with the pulley at angle 0.
    mat0: [f64; 2],
    /// The belt's two ends in their clamps on the carriage, section 1's and 2's.
    clamps: [sim_core::Loose; 2],
    friction: Lugre,
    shaft: ShaftFriction,
    ripple: Ripple,
    mesh: ToothMesh,
    gearbox: Gearbox,
    stops: HardStop,
    chain: CableChain,
    /// Force on the carriage towards +x while the cycle dwells.
    process: f64,
    /// The belt's width, for the scene, m.
    belt_width: f64,
    dwelling: bool,
    /// What the process adds to `process` along a path's feed move (`Machine::set_feed_force`), N.
    feed_force: Option<f64>,
    /// An obstacle's push on the carriage towards +x (`Machine::set_tool_force`), held until changed.
    push: f64,
    /// A force between the carriage and its rail or belt (`Machine::set_axis_force`).
    axis_push: f64,
    brake: HoldingBrake,
    brake_engaged: bool,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    payload_share: f64,
    /// With effects.thermal_feedback: the law, and the guide's viscous coefficient at the reference temperature.
    thermal: Option<(ThermalFeedback, f64)>,
    /// With effects.belt_tooth_jump (elastic model only): the law, and the energy the last step's jump took, J/s.
    jump: Option<ToothJump>,
    jump_loss: f64,
    /// A tooth skip asked for (`belt`/`tooth_skip`, from severity 0.5) and whether it has been made: one skip per onset. The flag of
    /// having made it is in the memory, so that a restore does not skip a second time.
    skip: (bool, bool),
    /// The rotor angle a gear skips by (`gearbox.tooth_skip_rad`, one tooth of the input pinion), where the config has it, and the same
    /// asked for and made (`gearbox`/`tooth_skip`), as `skip`. The rotor has turned on by `gear_offset` against the gear's flanks
    /// since: what the gearbox's springs see is the rotor angle less it (`rotor`), and it is in the memory.
    gear_skip: Option<f64>,
    gear_skip_state: (bool, bool),
    gear_offset: f64,
    /// With effects.belt_span_vibration: the belt's mass per metre, for the spans' string frequencies.
    span_mass: Option<f64>,
    /// effects.belt_wrap: the teeth in mesh at the motor pulley from the belt's wrap there (`belt_wraps`).
    wrap: bool,
    axes: [AxisInfo; 1],
    motors: [MotorInfo; 1],
    balance: Balance,
    /// The axis's angle above the horizontal, rad: a counterweight hangs plumb beside it.
    incline: f64,
}

// Elastic state: [x, a, p, vx, va, wp, s, slack, brake]. a: pulley angle, p: motor shaft angle, s: friction
// state, slack: seconds a belt section has spent without tension, brake: deflection of the holding brake.
const N_ELASTIC: usize = 9;
// Rigid state: [x, v, s, brake].
const N_RIGID: usize = 4;
// With effects.belt_tooth_jump the elastic state goes on with the motor pulley's slip states (`JUMP_STATES`).
const JUMP: usize = N_ELASTIC;

impl SingleAxis {
    /// The rigid model at a = 0: shaft friction (with the gearbox's drag) at the rotor's speed i v / r, and the guide's
    /// steady sliding force and the cable chain's drag at v, through the pulley and the gearbox as `rigid_solve` takes
    /// them: r / (i loss) (F + W) - r W / i, F the guide and chain force and W the weight along the guide (the rigid
    /// feedforward carries r W / i itself). The loss factor is the one of the whole torque the gearbox passes, as in
    /// `rigid_solve`, so the weight's own loss is in it too.
    /// `guide` gives a guide's force from its number, contact, speed and load scale: `steady_friction`'s or, with the
    /// bristles' state, `planned_friction`'s.
    fn friction_torques(
        &self,
        pos: &[f64],
        vel: &[f64],
        mut guide: impl FnMut(usize, &Lugre, f64, f64) -> f64,
        out: &mut [f64],
    ) {
        let (r, ratio, v) = (self.r, self.gearbox.ratio, vel[0]);
        let force = guide(0, &self.friction, v, self.load_scale())
            + self.chain.drag(v, self.friction.stribeck_v)
            + self.balance.drag(0, pos[0], v);
        let weight = self.weight(pos[0]);
        let loss = self.gearbox.loss_factor((force + weight) * r, v / r);
        out[0] = self.shaft.torque(ratio * v / r) + r / ratio * ((force + weight) / loss - weight);
    }

    /// The carriage at `x`, the belt's clamp on it and the payload, as `scene` draws them.
    fn on_carriage(&self, x: f64) -> Vec<Part> {
        let (cx, part) = (self.span_min + x, Part::new);
        let mut parts = vec![
            // The tool: drawn where `scene_point` says.
            part("carriage", Shape::Box { size: [0.16, 0.05, 0.03] }, [cx, -0.03, 0.06], [0.2, 0.22, 0.26]),
            part("clamp", Shape::Box { size: [0.06, 0.035, 0.03] }, [cx, -0.05, self.r + 0.017], [0.85, 0.3, 0.2]),
        ];
        if self.payload_share > 0.0 && self.m_payload > 0.0 {
            parts.push(part("payload", Shape::Box { size: [0.1, 0.1, 0.1] }, [cx, -0.03, 0.125], [0.2, 0.7, 0.3]));
        }
        let rise = self.rise();
        parts.iter_mut().for_each(|p| p.carry(&rise, [0.0; 3]));
        parts
    }

    /// The axis as it stands: drawn level, then inclined about the motor pulley.
    fn rise(&self) -> M3 {
        inclined(self.incline)
    }

    pub fn new(cfg: &Config) -> Result<Self, ConfigError> {
        let g = if cfg.bool("effects.gravity")? { G } else { 0.0 };
        let incline = cfg.f64("geometry.incline_deg")?.to_radians();
        let r = cfg.positive("geometry.pulley_radius_m")?;
        let belt = Belt::from_config(cfg)?;
        // The gearbox's own inertia turns with the rotor.
        let j_rotor = cfg.positive("motor.rotor_inertia_kgm2")? + cfg.non_negative("gearbox.inertia_at_input_kgm2")?;
        let process = cfg.f64("process.force_x_n")?;
        let mut m = Self {
            belt_width: cfg.f64("ratings.belt_width_mm").map_or(0.025, |mm| mm * 1e-3),
            elastic: cfg.bool("effects.belt_stretch")?,
            r,
            r_mat: belt.rest_length(r),
            span_min: cfg.positive("geometry.span_min_m")?,
            m_carriage: cfg.positive("mass.carriage_kg")?,
            m_payload: if cfg.bool("effects.payload")? { cfg.non_negative("mass.payload_kg")? } else { 0.0 },
            j_rotor,
            j_pulley: cfg.positive("pulley.inertia_kgm2")?,
            g_along: g * incline.sin(),
            g_normal: g * incline.cos(),
            belt,
            mat0: [0.0; 2],
            clamps: [sim_core::Loose { end: sim_core::LooseEnd::Clamp, ..Default::default() }; 2],
            friction: Lugre::from_config(cfg, "friction_x")?,
            shaft: ShaftFriction::from_config(cfg)?,
            ripple: Ripple::from_config(cfg)?,
            mesh: ToothMesh::from_config(cfg)?,
            gearbox: Gearbox::from_config(cfg)?,
            stops: HardStop::from_config(cfg)?,
            chain: CableChain::from_config(cfg)?,
            process: if cfg.bool("effects.process_force")? { process } else { 0.0 },
            dwelling: false,
            feed_force: None,
            push: 0.0,
            axis_push: 0.0,
            brake: HoldingBrake::from_config(cfg, j_rotor)?,
            brake_engaged: false,
            payload_share: 1.0,
            thermal: match ThermalFeedback::from_config(cfg)? {
                Some(law) => Some((law, cfg.non_negative("friction_x.viscous_n_s_m")?)),
                None => None,
            },
            jump: None,
            jump_loss: 0.0,
            skip: (false, false),
            gear_skip: if cfg.get("gearbox.tooth_skip_rad").is_ok() {
                Some(cfg.positive("gearbox.tooth_skip_rad")?)
            } else {
                None
            },
            gear_skip_state: (false, false),
            gear_offset: 0.0,
            span_mass: if cfg.bool("effects.belt_span_vibration")? {
                Some(cfg.positive("belt.mass_kg_m")?)
            } else {
                None
            },
            wrap: cfg.bool("effects.belt_wrap")?,
            axes: [AxisInfo {
                id: "x",
                key: "axis-x",
                unit: "m",
                min: 0.0,
                max: cfg.positive("geometry.stroke_m")?,
                max_vel: cfg.positive("axis.x.max_velocity_m_s")?,
                max_acc: cfg.positive("axis.x.max_acceleration_m_s2")?,
                max_jerk: cfg.positive("axis.x.max_jerk_m_s3")?,
            }],
            motors: [MotorInfo { id: "m", key: "motor-m" }],
            balance: Balance::default(),
            incline,
        };
        let geo = m.geo(0.0);
        m.mat0 = geo.map(|g| m.belt.rest_length(g));
        m.gearbox.loose.end = sim_core::LooseEnd::Pulley;
        if m.elastic {
            // The whole belt's mass is lumped on the motor pulley (below).
            m.jump = ToothJump::from_config(cfg, r, m.belt.mass_per_m * (geo[0] + geo[1] - 2.0 * m.belt.tooth_length))?;
        }
        // The whole belt runs at carriage speed, so all of its mass sits on the pulley.
        m.j_pulley += m.belt.mass_per_m * (geo[0] + geo[1] - 2.0 * m.belt.tooth_length) * r * r;
        Ok(m)
    }

    fn m(&self) -> f64 {
        self.m_carriage + self.payload_share * self.m_payload
    }
    /// What the carriage moves at x: itself, its payload, the chain's moving run and a counterweight.
    fn moved(&self, x: f64) -> f64 {
        self.m() + self.chain.mass(x).0 + self.balance.inertia(0)
    }
    /// The weight along the axis at x that the belt holds up, less what a balancer takes of it.
    fn weight(&self, x: f64) -> f64 {
        (self.m() + self.chain.mass(x).0) * self.g_along - self.balance.force(0, x)
    }
    /// Inertia at the pulley: pulley plus rotor seen through the gearbox.
    fn j(&self) -> f64 {
        self.j_pulley + self.gearbox.ratio * self.gearbox.ratio * self.j_rotor
    }
    fn m_total(&self) -> f64 {
        self.m() + self.j() / (self.r * self.r)
    }

    /// Geometric length of the two belt sections. Each ends at the motor pulley once, where the teeth
    /// in mesh count as more belt (see `Belt::tooth_length`).
    fn geo(&self, x: f64) -> [f64; 2] {
        let (stroke, s, teeth) = (self.axes[0].max, self.span_min, self.belt.tooth_length);
        [s + x + teeth, 3.0 * s + 2.0 * stroke - x + teeth]
    }
    /// Unstretched belt per section at rest at x: the carriage's balance T2 - T1 = its weight along the axis less what
    /// pushes it at rest (the process force while dwelling); the belt total fixes the level.
    fn rest_material(&self, x: f64) -> Vec<f64> {
        let weight = self.weight(x) - self.extra_force(x, 0.0);
        self.belt.static_material(&self.geo(x), &[0.0, weight], self.held().iter().sum())
    }
    /// `mat0` with the belt that has slid out of the clamps into each section.
    fn held(&self) -> [f64; 2] {
        std::array::from_fn(|i| self.mat0[i] + self.clamps[i].slipped)
    }
    /// Unstretched belt per section of the elastic state `s`: the pulley at angle s[1] has fed in r_mat a, and with
    /// effects.belt_tooth_jump the belt has slipped over it by u, which is r_mat / r u of material.
    fn mat(&self, s: &[f64]) -> [f64; 2] {
        let fed = self.r_mat * (s[1] + self.slip(s).0 / self.r);
        let mat0 = self.held();
        [mat0[0] + fed, mat0[1] - fed]
    }
    /// The belt's slip over the motor pulley and its rate (m, m/s); 0 without effects.belt_tooth_jump.
    fn slip(&self, s: &[f64]) -> (f64, f64) {
        if self.jump.is_some() { (s[JUMP], s[JUMP + 1]) } else { (0.0, 0.0) }
    }
    fn sections(&self, s: &[f64]) -> [SectionForce; 2] {
        let (geo, mat, r) = (self.geo(s[0]), self.mat(s), self.r_mat);
        let fed = r * (s[4] + self.slip(s).1 / self.r);
        let hold = self.clamps.map(|c| c.limit);
        [
            self.belt.section_held(geo[0], mat[0], s[3], fed, hold[0]),
            self.belt.section_held(geo[1], mat[1], -s[3], -fed, hold[1]),
        ]
    }

    /// The guide carries the weight; the friction levels are given for the carriage without payload.
    fn load_scale(&self) -> f64 {
        self.friction.load_scale(self.m() * self.g_normal, self.m_carriage * self.g_normal)
    }

    /// The process force on the carriage: while the cycle dwells, and along a path's feed moves.
    fn process_force(&self) -> f64 {
        match self.feed_force {
            Some(more) => self.process + more,
            None if self.dwelling => self.process,
            None => 0.0,
        }
    }

    /// Force of the end stops on the carriage.
    fn stop_force(&self, x: f64, v: f64) -> f64 {
        self.stops.force(x, v, self.axes[0].max)
    }

    /// What the cable chain and the process put on the carriage at x and v, beside the chain's inertia and
    /// weight: the chain's drag (it fades out at rest like the guide friction's Stribeck speed), what picking
    /// up chain costs (see `CableChain::mass`), and the process force.
    fn extra_force(&self, x: f64, v: f64) -> f64 {
        self.process_force()
            - self.chain.drag(v, self.friction.stribeck_v)
            - self.balance.drag(0, x, v)
            - 0.5 * self.chain.mass(x).1 * v * v
    }

    /// The rotor angle the gearbox's flanks see: the rotor's less what it has skipped (`gear_offset`).
    fn rotor(&self, s: &[f64]) -> f64 {
        s[2] - self.gear_offset
    }

    fn elastic_derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        let r = self.r;
        let sec = self.sections(s);
        let (ff, ds) = self.friction.eval(s[3], s[6], self.load_scale());
        let gear = self.gearbox.torque(self.rotor(s), s[5], s[1], s[4]);
        out[..3].copy_from_slice(&s[3..6]);
        // The chain's moving run has inertia and, on an incline, weight like the carriage; it does not load the guide.
        out[3] = (sec[1].tension - sec[0].tension - ff
            + self.stop_force(s[0], s[3])
            + self.extra_force(s[0], s[3])
            + self.push
            + self.axis_push
            - self.weight(s[0]))
            / self.moved(s[0]);
        let belt_torque = self.r_mat * (sec[0].material - sec[1].material);
        // While its teeth are out of mesh the pulley feels only the ridge it holds the sliding belt back with.
        let on_pulley = self.jump.as_ref().map_or(belt_torque, |j| j.pulley_torque(&s[JUMP..], belt_torque, r));
        let j_pulley = self.jump.as_ref().map_or(self.j_pulley, |j| j.pulley_inertia(&s[JUMP..], self.j_pulley, r));
        out[4] = (gear.output + on_pulley + r * self.mesh.force(r * s[1])) / j_pulley;
        if let Some(jump) = &self.jump {
            jump.rates(&s[JUMP..], belt_torque / r, r * out[4], &mut out[JUMP..]);
        }
        let (brake, brake_rate) = self.brake.torque(self.brake_engaged, s[5], s[8]);
        out[5] = (self.ripple.apply(torque[0], s[2]) - gear.rotor - self.shaft.torque(s[5]) - brake) / self.j_rotor;
        out[8] = brake_rate;
        out[6] = ds;
        out[7] = if sec.iter().any(|f| f.tension <= 0.0) { 1.0 } else { 0.0 };
    }

    /// Rigid model: acceleration, guide friction force, friction state rate, the torque at the gearbox output and
    /// the torque that goes into it before its loss.
    ///
    /// The gearbox loses torque only on what it transmits, which is the motor torque minus what
    /// accelerates the rotor itself; the second pass uses the acceleration from the first for that.
    fn rigid_solve(&self, s: &[f64], torque: &[f64]) -> (f64, f64, f64, f64, f64) {
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let (angle, speed) = (ratio * s[0] / r, ratio * s[1] / r);
        // Belt force the motor would give with a loss-free gearbox and a massless rotor; a brake holds the rotor.
        let brake = self.brake.torque(self.brake_engaged, speed, s[3]).0;
        let drive = ratio * (self.ripple.apply(torque[0], angle) - self.shaft.torque(speed) - brake) / r;
        let (ff, ds) = self.friction.eval(s[1], s[2], self.load_scale());
        let m = self.moved(s[0]);
        let load = self.mesh.force(s[0]) - ff - self.weight(s[0])
            + self.stop_force(s[0], s[1])
            + self.extra_force(s[0], s[1])
            + self.push
            + self.axis_push;
        let rotor = ratio * ratio * self.j_rotor / (r * r);
        let solve = |loss: f64| (loss * drive + load) / (m + self.j_pulley / (r * r) + loss * rotor);
        // The loss factor of the force through the gearbox, at its fixed point (`mech::settled_loss`).
        let [loss] = sim_components::mech::settled_loss([1.0], |&[loss]| {
            [self.gearbox.loss_factor((drive - rotor * solve(loss)) * r, s[1] / r)]
        });
        let a = solve(loss);
        // The gearbox output carries what the rotor's own acceleration and the losses leave of the motor's torque.
        (a, ff, ds, loss * (drive - rotor * a) * r, (drive - rotor * a) * r)
    }

    /// Kinetic, potential and elastic energy (see `ENERGY_PARTS`).
    fn energy_parts(&self, s: &[f64]) -> [f64; 3] {
        // The chain's moving run weighs mass_per_m (length0 + x / 2): lifted from 0 to x, that integrates to this.
        let chain_height = self.chain.mass_per_m * (self.chain.length0 * s[0] + 0.25 * s[0] * s[0]);
        let potential = (self.m() * s[0] + chain_height) * self.g_along + self.balance.potential(0, s[0]);
        let (chain, stops) =
            (self.chain.mass(s[0]).0 + self.balance.inertia(0), self.stops.energy(s[0], self.axes[0].max));
        if !self.elastic {
            return [0.5 * (self.m_total() + chain) * s[1] * s[1], potential, stops];
        }
        let (geo, mat) = (self.geo(s[0]), self.mat(s));
        let slip = self.jump.as_ref().map_or(0.0, |j| j.slip_energy(&s[JUMP..], self.r * s[4]));
        let kinetic = 0.5 * (self.m() + chain) * s[3] * s[3]
            + 0.5 * self.j_pulley * s[4] * s[4]
            + 0.5 * self.j_rotor * s[5] * s[5]
            + slip;
        [
            kinetic,
            potential,
            stops
                + self.belt.energy(geo[0], mat[0])
                + self.belt.energy(geo[1], mat[1])
                + self.gearbox.energy(self.rotor(s), s[1]),
        ]
    }

    /// The loss powers in the order of `effect_infos`, the gearbox loss as a torque at the rotor and the brake torque,
    /// which the torque breakdown takes too. No derivatives: cheap enough for every step.
    fn losses(&self, s: &[f64], torque: &[f64]) -> ([f64; 7], f64, f64) {
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let (x, v, state) = if self.elastic { (s[0], s[3], s[6]) } else { (s[0], s[1], s[2]) };
        let ff = self.friction.eval(v, state, self.load_scale()).0;
        let drag = self.chain.drag(v, self.friction.stribeck_v);
        let (mut angle, mut speed) = ([0.0], [0.0]);
        self.motor_state(s, &mut angle, &mut speed);
        let (angle, speed) = (angle[0], speed[0]);
        // Gearbox loss at the rotor and as power, brake, power of the tooth meshing put in, belt damping.
        let (gear_loss, gear_power, brake, mesh_in, belt) = if self.elastic {
            let gear = self.gearbox.torque(self.rotor(s), s[5], s[1], s[4]);
            let (geo, mat, fed) = (self.geo(x), self.mat(s), self.r_mat * (s[4] + self.slip(s).1 / r));
            let hold = self.clamps.map(|c| c.limit);
            let belt = self.belt.loss_power_held(geo[0], mat[0], v, fed, hold[0])
                + self.belt.loss_power_held(geo[1], mat[1], -v, -fed, hold[1]);
            let brake = self.brake.torque(self.brake_engaged, s[5], s[8]).0;
            (
                gear.rotor - gear.output / ratio,
                self.gearbox.loss_power(self.rotor(s), s[5], s[1], s[4]),
                brake,
                r * self.mesh.force(r * s[1]) * s[4],
                belt,
            )
        } else {
            let (_, _, _, out, into) = self.rigid_solve(s, torque);
            let loss = (into - out) / ratio;
            (loss, loss * speed, self.brake.torque(self.brake_engaged, speed, s[3]).0, self.mesh.force(x) * v, 0.0)
        };
        let process_in = self.process_force() * v;
        let other = (torque[0] - self.ripple.apply(torque[0], angle)) * speed - mesh_in - process_in;
        let stops = self.stops.loss_power(x, v, self.axes[0].max);
        // The gearbox's drag acts on the rotor but is the gearbox's loss.
        let gear_drag = self.shaft.drag_power(speed);
        (
            [
                ff * v,
                drag * v,
                (self.shaft.torque(speed) + brake) * speed - gear_drag,
                gear_power + gear_drag,
                belt,
                stops,
                other,
            ],
            gear_loss,
            brake,
        )
    }

    /// What the balancer's friction takes, where it has some.
    fn balance_loss(&self, s: &[f64]) -> Option<f64> {
        let v = if self.elastic { s[3] } else { s[1] };
        self.balance.has_friction().then(|| self.balance.drag(0, s[0], v) * v)
    }

    /// The signals of the effect views, in the order of `effect_infos`, with the transpose r / i:
    /// inertia = r / i ((m + J / r^2) a + m' v^2 / 2), a the carriage's acceleration and J pulley and rotor seen at the
    /// pulley, as a rigid machine would turn them; gravity = r / i * m g sin(incline); friction = shaft friction +
    /// brake + gearbox loss at the rotor + r / i (guide friction + chain drag); rest = motor torque less these.
    fn view_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        let (r, ratio) = (self.r, self.gearbox.ratio);
        let (x, v, state) = if self.elastic { (s[0], s[3], s[6]) } else { (s[0], s[1], s[2]) };
        let scale = self.load_scale();
        let ff = self.friction.eval(v, state, scale).0;
        let drag = self.chain.drag(v, self.friction.stribeck_v);
        let chain_growth = self.chain.mass(x).1;
        let (mut angle, mut speed) = ([0.0], [0.0]);
        self.motor_state(s, &mut angle, &mut speed);
        let speed = speed[0];
        let (powers, gear_loss, brake) = self.losses(s, torque);
        // Carriage acceleration.
        let acc = if self.elastic {
            let mut d = [0.0; N_ELASTIC + JUMP_STATES];
            self.elastic_derivatives(s, torque, &mut d[..self.state_len()]);
            d[3]
        } else {
            self.rigid_solve(s, torque).0
        };
        let m = self.moved(x);
        let parts = [
            r / ratio * ((m + self.j() / (r * r)) * acc + 0.5 * chain_growth * v * v),
            r / ratio * self.weight(x),
            self.shaft.torque(speed) + brake + gear_loss + r / ratio * (ff + drag + self.balance.drag(0, x, v)),
        ];
        out.extend(parts);
        out.push(torque[0] - parts.iter().sum::<f64>());
        out.extend(powers);
        if self.jump.is_some() {
            out.push(self.jump_loss);
        }
        out.extend(self.balance_loss(s));
        out.extend(self.energy_parts(s));
        out.push(v);
        out.extend(self.friction.split(v, state, scale));
        out.push(scale);
        // Stretch per belt section: its length less its unstretched belt; in the rigid model that of pretension.
        let geo = self.geo(x);
        let mat = if self.elastic { self.mat(s) } else { geo.map(|g| self.belt.rest_length(g)) };
        out.extend([geo[0] - mat[0], geo[1] - mat[1]]);
    }

    /// The first-mode frequency of each free belt span (`span_frequency`) and how far the nearest of them is from what
    /// the drive excites (`span_detuning`). Spans: 1 motor pulley to carriage (section 1), 2 motor pulley to idler and
    /// 3 idler to carriage (section 2); their lengths are those of `geo` without the teeth in mesh.
    fn span_signals(&self, s: &[f64], mass: f64, out: &mut Vec<f64>) {
        let (x, stroke, span) = (s[0], self.axes[0].max, self.span_min);
        let tension = if self.elastic { self.sections(s).map(|f| f.tension) } else { [self.belt.pretension; 2] };
        let spans = [(span + x, tension[0]), (2.0 * span + stroke, tension[1]), (span + stroke - x, tension[1])];
        let (mut angle, mut speed) = ([0.0], [0.0]);
        self.motor_state(s, &mut angle, &mut speed);
        let pulley = if self.elastic { s[4] } else { speed[0] / self.gearbox.ratio };
        let mut excitations = Vec::with_capacity(3);
        drive_excitations(self.mesh.pitch, self.r * pulley, &self.ripple, speed[0], &mut excitations);
        let frequencies = spans.map(|(length, t)| span_frequency(length, t, mass));
        out.extend(frequencies);
        out.push(frequencies.iter().map(|f| span_detuning(*f, &excitations)).fold(1.0, f64::min));
    }

    /// The signal list of `effect_signals`.
    fn effect_infos(&self, out: &mut Vec<SignalInfo>) {
        let (motor, axis) = (&self.motors[0], self.axes[0].key);
        out.extend(TORQUE_PARTS.map(|part| {
            SignalInfo::new(
                format!("motor.{}.torque_{part}", motor.id),
                motor.key,
                &format!("quantity-torque-{part}"),
                "N m",
            )
        }));
        let powers = [
            ("guide_x", axis, "quantity-friction-power"),
            ("cable_chain", "group-cable_chain", "quantity-friction-power"),
            ("shaft_m", motor.key, "quantity-shaft-friction-power"),
            (
                "gearbox_m",
                motor.key,
                if self.gearbox.is_coupling() { "quantity-coupling-loss-power" } else { "quantity-gearbox-loss-power" },
            ),
            ("belt", "group-belt", "quantity-damping-power"),
            ("hard_stops", "group-hard_stop", "quantity-damping-power"),
            ("other", "loss-other", "quantity-power-given-off"),
        ];
        out.extend(
            powers.map(|(id, owner, quantity)| SignalInfo::new(format!("{LOSS_PREFIX}{id}"), owner, quantity, "W")),
        );
        if self.jump.is_some() {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}tooth_jump"),
                "group-belt",
                "quantity-tooth-jump-power",
                "W",
            ));
        }
        if self.balance.has_friction() {
            out.push(SignalInfo::new(
                format!("{LOSS_PREFIX}balancer"),
                "group-balancer",
                "quantity-friction-power",
                "W",
            ));
        }
        out.extend(ENERGY_PARTS.map(|part| {
            SignalInfo::new(format!("energy.{part}"), "group-energy", &format!("quantity-energy-{part}"), "J")
        }));
        for part in FRICTION_SIGNALS {
            let unit = match part {
                "speed" => "m/s",
                "load_scale" => "",
                _ => "N",
            };
            out.push(SignalInfo::new(
                format!("axis.x.friction_{part}"),
                axis,
                &format!("quantity-friction-{}", part.replace('_', "-")),
                unit,
            ));
        }
        out.extend(
            self.belt_sections()
                .iter()
                .map(|b| SignalInfo::new(format!("{}.stretch", b.id), b.owner_key, "quantity-section-stretch", "m")),
        );
    }
}

impl Machine for SingleAxis {
    /// Carriage and payload on the inclined rail; the pulleys with the belt lumped on them move with the carriage.
    fn rigid_model(&self) -> Result<sim_core::model::Model, &'static str> {
        use sim_core::model::{AxisJoint, Body, Model, Motor};
        if !self.balance.is_empty() {
            return Err("error-export-coupled");
        }
        let joint = AxisJoint {
            name: self.axes[0].id.into(),
            axis: [self.incline.cos(), 0.0, self.incline.sin()],
            range: Some((self.axes[0].min, self.axes[0].max)),
            machine_axis: Some(0),
            inertia: self.j_pulley / (self.r * self.r),
            viscous: if self.friction.on { self.friction.viscous } else { 0.0 },
            coulomb: if self.friction.on { self.friction.coulomb } else { 0.0 },
            ..Default::default()
        };
        let mut bodies = vec![Body::sliding("carriage", None, self.m_carriage, joint)];
        let payload = self.payload_share * self.m_payload;
        if payload > 0.0 {
            bodies.push(Body::payload(0, payload, [0.0; 3], [[0.0; 3]; 3]));
        }
        let motor = Motor {
            per: vec![(0, self.gearbox.ratio / self.r)],
            inertia: self.j_rotor,
            viscous: self.shaft.viscous,
            coulomb: self.shaft.coulomb,
        };
        Ok(Model { gravity: self.g_along.hypot(self.g_normal), bodies, motors: vec![motor], ..Default::default() })
    }
    /// In the axis's frame: x along it, z across it (gravity has g sin(incline) along -x and g cos(incline) along -z).
    /// The carriage, its payload and the chain's moving run along x, the pulley and the rotor turning about y,
    /// positive as x grows.
    fn frame_momentum(&self, s: &[f64]) -> Option<sim_core::FrameMomentum> {
        let (x, v, pulley, rotor) = if self.elastic {
            (s[0], s[3], s[4], s[5])
        } else {
            (s[0], s[1], s[1] / self.r, s[1] * self.gearbox.ratio / self.r)
        };
        let chain = self.chain.mass(x).0;
        let chain_moment = self.chain.mass_per_m * (self.chain.length0 * x + 0.25 * x * x);
        let f = sim_core::FrameMomentum {
            linear: [(self.m() + chain) * v, 0.0, 0.0],
            angular: [0.0, self.j_pulley * pulley + self.j_rotor * rotor, 0.0],
            mass: self.m() + chain,
            first_moment: [self.m() * x + chain_moment, 0.0, 0.0],
            inertia: sim_components::base::point_inertia(self.m() + chain, [x, 0.0, 0.0]),
            gravity: [-self.g_along, 0.0, -self.g_normal],
            // An obstacle's push is not in it: a compliant base takes it through the tool's shift (`base::Based`).
            external: [self.process_force(), 0.0, 0.0],
            external_at: [x, 0.0, 0.0],
        };
        // The counterweight hangs plumb; without gravity to say so, the incline does.
        let level = f.gravity;
        let plumb = sim_core::FrameMomentum { gravity: [-self.incline.sin(), 0.0, -self.incline.cos()], ..f };
        self.balance.with_weights(plumb, &[x], &[v]).map(|f| sim_core::FrameMomentum { gravity: level, ..f })
    }
    fn speed_mass(&self, s: &[f64], speeds: &[usize], out: &mut [f64]) -> bool {
        let chain = self.chain.mass(s[0]).0 + self.balance.inertia(0);
        let mut mass = sim_components::base::SpeedMass::new(speeds, out);
        if self.elastic {
            mass.add_own(3, self.m() + chain);
            mass.add_own(4, self.j_pulley);
            mass.add_own(5, self.j_rotor);
        } else {
            mass.add_own(1, self.m_total() + chain);
        }
        true
    }
    fn axes(&self) -> &[AxisInfo] {
        &self.axes
    }
    fn motors(&self) -> &[MotorInfo] {
        &self.motors
    }

    fn inverse(&self, tool: &[f64], motors: &mut [f64]) {
        motors[0] = self.gearbox.ratio * tool[0] / self.r;
    }
    fn forward(&self, motors: &[f64], tool: &mut [f64]) {
        tool[0] = motors[0] * self.r / self.gearbox.ratio;
    }

    fn state_len(&self) -> usize {
        if !self.elastic {
            N_RIGID
        } else if self.jump.is_some() {
            N_ELASTIC + JUMP_STATES
        } else {
            N_ELASTIC
        }
    }

    fn equilibrium(&self, tool: &[f64], state: &mut Vec<f64>, torque: &mut [f64]) {
        let (x, r, ratio) = (tool[0], self.r, self.gearbox.ratio);
        // The weight along the axis less what pushes the carriage at rest (the process force while dwelling).
        let weight = self.weight(x) - self.extra_force(x, 0.0);
        if !self.elastic {
            *state = vec![x, 0.0, 0.0, 0.0];
            let shaft = (weight - self.mesh.force(x)) * r / ratio;
            torque[0] = self.ripple.invert(shaft, ratio * x / r);
            return;
        }
        let (geo, mat) = (self.geo(x), self.rest_material(x));
        let a = (mat[0] - self.held()[0]) / self.r_mat;
        let m: [f64; 2] = std::array::from_fn(|i| self.belt.section(geo[i], mat[i], 0.0, 0.0).material);
        let gear = -self.r_mat * (m[0] - m[1]) - r * self.mesh.force(r * a);
        let p = ratio * (a + self.gearbox.static_twist_at(a, gear)) + self.gear_offset;
        *state = vec![x, a, p, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        state.resize(self.state_len(), 0.0);
        torque[0] = self.ripple.invert(gear / ratio, p);
    }

    fn derivatives(&self, s: &[f64], torque: &[f64], out: &mut [f64]) {
        if self.elastic {
            return self.elastic_derivatives(s, torque, out);
        }
        let (a, _, ds, ..) = self.rigid_solve(s, torque);
        let brake_rate = self.brake.torque(self.brake_engaged, self.gearbox.ratio * s[1] / self.r, s[3]).1;
        out.copy_from_slice(&[s[1], a, ds, brake_rate]);
    }

    fn tool_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        pos[0] = s[0];
        vel[0] = if self.elastic { s[3] } else { s[1] };
    }
    fn set_tool_velocity(&self, s: &mut [f64], vel: &[f64]) {
        if self.elastic {
            (s[3], s[4], s[5]) = (vel[0], vel[0] / self.r, self.gearbox.ratio * vel[0] / self.r);
        } else {
            s[1] = vel[0];
        }
    }
    fn motor_state(&self, s: &[f64], pos: &mut [f64], vel: &mut [f64]) {
        if self.elastic {
            pos[0] = s[2];
            vel[0] = s[5];
        } else {
            self.inverse(&s[0..1], pos);
            self.inverse(&s[1..2], vel);
        }
    }

    fn feedforward_torque(&self, pos: &[f64], acc: &[f64], out: &mut [f64]) {
        let mass = self.moved(pos[0]) + self.j() / (self.r * self.r);
        let fed = self.feed_force.map_or(0.0, |_| self.process_force());
        out[0] = (mass * acc[0] + self.weight(pos[0]) - fed) * self.r / self.gearbox.ratio;
    }

    /// T2 - T1 = F, the force on the carriage and what it carries (without pulley and rotor), and the belt keeps its
    /// length: (T1 - P) L1 + (T2 - P) L2 = 0. So T1 = P - F L2 / (L1 + L2), T2 = P + F L1 / (L1 + L2).
    fn rigid_tensions(&self, pos: &[f64], acc: &[f64], out: &mut Vec<f64>) {
        let force = self.moved(pos[0]) * acc[0] + self.weight(pos[0]);
        let [l1, l2] = self.geo(pos[0]);
        let p = self.belt.pretension;
        out.extend([p - force * l2 / (l1 + l2), p + force * l1 / (l1 + l2)]);
    }

    /// The guide carries the weight of the carriage and what it carries (as `axis.x.guide_load`), whatever the
    /// acceleration.
    fn rigid_guide_loads(&self, _pos: &[f64], _acc: &[f64], out: &mut Vec<[f64; 2]>) {
        out.push([self.m() * self.g_normal, 0.0]);
    }

    fn steady_friction(&self, pos: &[f64], vel: &[f64], out: &mut [f64]) {
        self.friction_torques(pos, vel, |_, guide, v, scale| guide.steady(v, scale).iter().sum(), out);
    }
    fn planned_friction(
        &self,
        pos: &[f64],
        vel: &[f64],
        _acc: &[f64],
        dt: f64,
        bristles: &mut Vec<f64>,
        out: &mut [f64],
    ) {
        bristles.resize(1, 0.0);
        self.friction_torques(pos, vel, |i, guide, v, scale| guide.planned(v, &mut bristles[i], scale, dt), out);
    }

    fn energy(&self, s: &[f64]) -> f64 {
        self.energy_parts(s).iter().sum()
    }

    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    fn set_dwelling(&mut self, dwelling: bool) {
        self.dwelling = dwelling;
    }
    fn set_feed_force(&mut self, force: Option<&[f64]>) {
        self.feed_force = force.map(|f| f[0]);
    }
    /// The push acts on the carriage, the tool, in either model; its power is the budget's crash row, not the
    /// process's.
    fn set_tool_force(&mut self, force: &[f64]) -> bool {
        self.push = force[0];
        true
    }
    fn set_axis_force(&mut self, force: &[f64]) -> bool {
        self.axis_push = force[0];
        true
    }
    fn set_brake_engaged(&mut self, engaged: bool) {
        self.brake_engaged = engaged;
    }
    /// A stop met within the step (`HardStop::substeps`, `RotaryJoint::stop_substeps`).
    fn substeps_wanted(&self, s: &[f64], _torque: &[f64], dt: f64, _substeps: u32) -> u32 {
        let v = if self.elastic { s[3] } else { s[1] };
        self.stops.substeps(s[0], v, self.axes[0].max, dt)
    }

    /// The carriage on the belt with the pulley held, as the gantry's `modes` takes it: the carriage, its payload and
    /// the cable chain's share (m) on the two sections, k = EA / l1 + EA / l2 (dT/dL of `Belt::section`, l the
    /// section's unstretched belt at rest there, `rest_material`), f = sqrt(k / m) / (2 pi). Its damping
    /// ratio c / (2 m w), c the two sections' damping (`belt.damping_n_s_m` each, or `belt.damping_time_s` k). The
    /// gearbox's twist and the motor's inertia behind it are left out: the drive's velocity loop holds the pulley far
    /// below this frequency, and stiffer than the belt above it. `None` in the rigid model.
    fn resonance_hz(&self, tool_pose: &[f64]) -> Option<f64> {
        self.modes(tool_pose).first().map(|mode| mode.hz)
    }
    /// Elastic: the gearbox's spring in series with the two sections, r r_mat (EA / l1 + EA / l2) at the pulley as in
    /// `modes`; the rotor (and gearbox input) on the motor's side, the pulley with the load. Over the ratio squared.
    fn trains(&self, tool_pose: &[f64]) -> Vec<Option<sim_core::Train>> {
        if !self.elastic {
            return Vec::new();
        }
        let mat = self.rest_material(tool_pose[0]);
        let belt = self.r * self.r_mat * (self.belt.ea / mat[0] + self.belt.ea / mat[1]);
        let spring = 1.0 / (1.0 / self.gearbox.stiffness + self.gearbox.band_compliance + 1.0 / belt);
        let whole = sim_components::control::rigid_inertias(self, tool_pose);
        vec![sim_core::Train::of(spring / (self.gearbox.ratio * self.gearbox.ratio), self.j_rotor, whole[0])]
    }
    fn modes(&self, tool_pose: &[f64]) -> Vec<Mode> {
        if !self.elastic {
            return Vec::new();
        }
        let mat = self.rest_material(tool_pose[0]);
        let (k, m) = (self.belt.ea / mat[0] + self.belt.ea / mat[1], self.m() + self.chain.mass(tool_pose[0]).0);
        let (w, c) = ((k / m).sqrt(), 2.0 * self.belt.damping + self.belt.damping_time * k);
        vec![Mode { hz: w / std::f64::consts::TAU, damping: c / (2.0 * m * w) }]
    }
    /// The carriage alone, on the belt round the held pulley.
    fn mode_shapes(&self, tool_pose: &[f64]) -> Vec<(Mode, Vec<f64>)> {
        let shape: Vec<f64> = (0..self.state_len()).map(|i| f64::from(i == 0)).collect();
        self.modes(tool_pose).into_iter().map(|mode| (mode, shape.clone())).collect()
    }

    /// With effects.belt_wrap: the wrap at the motor pulley. The section to the carriage leaves its top for the clamp,
    /// which holds the belt at the pulley's height r (`scene`), the other its bottom for the idler at the far end, as
    /// large as the pulley: both spans leave level at every pose, half a turn (`mech::wrap_angle`).
    fn belt_wraps(&self, tool_pose: &[f64]) -> Vec<f64> {
        if !self.wrap {
            return Vec::new();
        }
        let (r, end) = (self.r, 2.0 * self.span_min + self.axes[0].max);
        vec![wrap_angle(r, [self.span_min + tool_pose[0], r, 0.0], [end, 0.0, -r])]
    }

    fn loose(&self) -> Vec<(usize, &sim_core::Loose)> {
        if !self.elastic {
            return Vec::new();
        }
        let clamps = self.clamps.iter().enumerate();
        std::iter::once((0, &self.gearbox.loose)).chain(clamps).collect()
    }
    fn loose_mut(&mut self) -> Vec<&mut sim_core::Loose> {
        if !self.elastic {
            return Vec::new();
        }
        std::iter::once(&mut self.gearbox.loose).chain(self.clamps.iter_mut()).collect()
    }

    fn memory(&self) -> Vec<f64> {
        let mut memory = Gearbox::anchors([&self.gearbox]);
        memory.push(f64::from(u8::from(self.skip.1)));
        memory.push(f64::from(u8::from(self.gear_skip_state.1)));
        memory.push(self.gear_offset);
        memory
    }
    fn set_memory(&mut self, memory: &[f64]) {
        Gearbox::set_anchors([&mut self.gearbox], memory);
        let at = Gearbox::anchors([&self.gearbox]).len();
        self.skip.1 = memory.get(at) == Some(&1.0);
        self.gear_skip_state.1 = memory.get(at + 1) == Some(&1.0);
        self.gear_offset = memory.get(at + 2).copied().unwrap_or(0.0);
    }

    /// The belt's teeth can be made to skip a pitch (`belt`/`tooth_skip`): once as the severity passes 0.5, as often as it is taken
    /// away and given again.
    fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
        let mut parts =
            vec![sim_core::FaultPart { id: "belt".into(), kinds: vec!["tooth_skip"], needs: Some("belt_tooth_jump") }];
        if self.gear_skip.is_some() {
            parts.push(sim_core::FaultPart {
                id: "gearbox".into(),
                kinds: vec!["tooth_skip"],
                needs: Some("belt_stretch"),
            });
        }
        parts.extend(self.balance.fault_parts());
        parts
    }
    fn set_balance(&mut self, items: Vec<Balancer>) -> Result<(), String> {
        self.balance = Balance::placed(items, &[("x", "m")])?;
        Ok(())
    }
    fn rating_checks(&self) -> Vec<sim_core::RatingCheck> {
        self.balance.checks()
    }
    fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        match (part, kind) {
            ("belt", "tooth_skip") => {
                self.skip.0 = severity >= 0.5;
                self.skip.1 &= self.skip.0;
            }
            ("gearbox", "tooth_skip") if self.gear_skip.is_some() => {
                self.gear_skip_state.0 = severity >= 0.5;
                self.gear_skip_state.1 &= self.gear_skip_state.0;
            }
            _ => return self.balance.set_fault(part, kind, severity),
        }
        true
    }
    fn fault_event(&mut self, s: &mut [f64], part: &str, kind: &str, severity: f64) {
        if (part, kind) == ("gearbox", "tooth_skip") && severity >= 0.5 && !self.gear_skip_state.1 && self.elastic {
            // The input pinion jumps a tooth ahead of the flanks, the way the torque drives it: the rotor has turned on by that angle
            // and the springs see no more twist than before (the energy is the same; the carriage ends that much off in the end).
            let Some(tooth) = self.gear_skip else { return };
            let drives = self.gearbox.torque(self.rotor(s), s[5], s[1], s[4]).output;
            let by = tooth.copysign(if drives == 0.0 { 1.0 } else { drives });
            s[2] += by;
            self.gear_offset += by;
            self.gear_skip_state.1 = true;
            return;
        }
        if part != "belt" || kind != "tooth_skip" || severity < 0.5 || self.skip.1 {
            return;
        }
        let Some(jump) = &self.jump else { return };
        let sec = self.sections(s);
        // The teeth jump as the pull says; the energy that takes is booked by the engine, as the fault's.
        self.skip.1 = jump.skip(&mut s[JUMP..JUMP + JUMP_STATES], sec[0].tension, sec[1].tension);
    }

    /// Belt tooth jump at the motor pulley (`ToothJump`); section 1 is the one a positive slip feeds.
    fn after_step(&mut self, s: &mut [f64], dt: f64) {
        self.jump_loss = 0.0;
        // The gearbox's hysteresis state moves on to where the step ended (`Gearbox::commit`).
        if self.elastic {
            self.gearbox.commit(self.rotor(s), s[1]);
            let (geo, mat) = (self.geo(s[0]), self.mat(s));
            for (i, clamp) in self.clamps.iter_mut().enumerate() {
                self.belt.pay_out(geo[i], mat[i], clamp);
            }
        }
        let Some(mut jump) = self.jump.clone() else { return };
        if let Some(&wrap) = self.belt_wraps(&s[..1]).first() {
            jump.set_wrap(wrap);
        }
        let (before, sec) = (self.energy(s), self.sections(s));
        let (rest, mut v) = ((self.j_pulley / (self.r * self.r)) - jump.mass, self.r * s[4]);
        if jump.update(&mut s[JUMP..JUMP + JUMP_STATES], sec[0].tension, sec[1].tension, rest, &mut v) {
            s[4] = v / self.r;
            self.jump_loss = (before - self.energy(s)) / dt;
        }
    }

    /// The gearbox (where there is one) and the guide, in the order of `thermal_parts`.
    fn set_part_temperatures(&mut self, rises: &[f64]) {
        let Some((law, viscous)) = &self.thermal else { return };
        let (gearbox, guide) = if self.gearbox.is_coupling() { (None, rises[0]) } else { (Some(rises[0]), rises[1]) };
        if let Some(rise) = gearbox {
            self.gearbox.efficiency = law.gearbox_efficiency(rise);
            self.shaft.set_oil(law.viscosity_factor(rise));
        }
        self.friction.viscous = viscous * law.viscosity_factor(guide);
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let key = self.axes[0].key;
        let mut out = vec![
            SignalInfo::new("belt.1.tension", "belt-section-1", "quantity-tension", "N"),
            SignalInfo::new("belt.2.tension", "belt-section-2", "quantity-tension", "N"),
            SignalInfo::new("axis.x.belt_stretch", key, "quantity-belt-stretch", "m"),
            SignalInfo::new("axis.x.friction", key, "quantity-friction-force", "N"),
            SignalInfo::new("belt.slack_time", "group-belt", "quantity-slack-time", "s"),
            SignalInfo::new("pulley.m.radial_load", self.motors[0].key, "quantity-radial-load", "N"),
            SignalInfo::new("axis.x.guide_load", key, "quantity-guide-load", "N"),
            SignalInfo::new("gearbox.m.output_torque", self.motors[0].key, "quantity-gearbox-torque", "N m"),
        ];
        if self.jump.is_some() {
            out.push(SignalInfo::new("pulley.m.tooth_jumps", self.motors[0].key, "quantity-tooth-jumps", ""));
            out.push(SignalInfo::new("pulley.m.tooth_slip", self.motors[0].key, "quantity-tooth-slip", "m"));
        }
        if self.span_mass.is_some() {
            out.extend((1..=3).map(|i| {
                SignalInfo::new(
                    format!("belt.span.{i}.frequency"),
                    &format!("belt-span-{i}"),
                    "quantity-span-frequency",
                    "Hz",
                )
            }));
            out.push(SignalInfo::new("belt.span_detuning", "group-belt", "quantity-span-detuning", ""));
        }
        out.extend(self.balance.signal_infos());
        self.effect_infos(&mut out);
        out
    }

    fn friction_contacts(&self) -> Vec<FrictionContact> {
        vec![FrictionContact { id: "axis.x", owner_key: self.axes[0].key }]
    }
    fn friction_curve(&self, i: usize, speed: f64, load_scale: f64) -> [f64; 3] {
        if i == 0 { self.friction.steady(speed, load_scale) } else { [0.0; 3] }
    }

    /// The two belt sections, in the order of the signals `belt.<i>.tension`.
    fn belt_sections(&self) -> Vec<BeltSection> {
        let pretension = self.belt.pretension;
        vec![
            BeltSection { id: "belt.1", owner_key: "belt-section-1", pretension },
            BeltSection { id: "belt.2", owner_key: "belt-section-2", pretension },
        ]
    }

    /// The gearbox, where there is one (not on a direct drive, see `Gearbox::is_coupling`), and the guide, shown by
    /// the carriage.
    fn thermal_parts(&self) -> Vec<ThermalPart> {
        let gearbox = ThermalPart {
            id: "gearbox_m",
            kind: "gearbox",
            owner_key: self.motors[0].key,
            scene_part: "gearbox",
            scene_index: 0,
        };
        let guide = ThermalPart {
            id: "guide_x",
            kind: "guide",
            owner_key: self.axes[0].key,
            scene_part: "carriage",
            scene_index: 0,
        };
        if self.gearbox.is_coupling() { vec![guide] } else { vec![gearbox, guide] }
    }

    /// The rigid model has no belt stretch: it reports pretension and zero stretch. The belt wraps the motor
    /// pulley by half a turn, so both sections pull its shaft the same way: the radial load is the sum of
    /// their tensions. The guide carries the weight of what it moves. The gearbox torque is the one at its
    /// output, positive where it drives the carriage towards +x: in the elastic model what the gear's spring
    /// passes on to the pulley, in the rigid one what its solver works out.
    fn base_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        if self.elastic {
            let sec = self.sections(s);
            let (ff, _) = self.friction.eval(s[3], s[6], self.load_scale());
            out.extend([
                sec[0].tension,
                sec[1].tension,
                s[0] - self.r * s[1],
                ff,
                s[7],
                sec[0].tension + sec[1].tension,
            ]);
        } else {
            let (ff, _) = self.friction.eval(s[1], s[2], self.load_scale());
            out.extend([self.belt.pretension, self.belt.pretension, 0.0, ff, 0.0, 2.0 * self.belt.pretension]);
        }
        out.push(self.m() * self.g_normal);
        out.push(if self.elastic {
            self.gearbox.torque(self.rotor(s), s[5], s[1], s[4]).output
        } else {
            self.rigid_solve(s, torque).3
        });
        if self.jump.is_some() {
            out.extend([s[JUMP + 4], s[JUMP]]);
        }
        if let Some(mass) = self.span_mass {
            self.span_signals(s, mass, out);
        }
        if !self.balance.is_empty() {
            let mut rate = vec![0.0; self.state_len()];
            self.derivatives(s, torque, &mut rate);
            let v = if self.elastic { 3 } else { 1 };
            self.balance.signals(&s[..1], &s[v..=v], &rate[v..=v], out);
        }
    }
    fn effect_signals(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        self.view_signals(s, torque, out);
    }
    fn loss_powers(&self, s: &[f64], torque: &[f64], out: &mut Vec<f64>) {
        out.extend(self.losses(s, torque).0);
        if self.jump.is_some() {
            out.push(self.jump_loss);
        }
        out.extend(self.balance_loss(s));
    }

    fn scene(&self, s: &[f64], out: &mut Scene) {
        use sim_core::draw::{ARC, Motor, limit_stop, motor_cable, round_pulleys};
        use sim_core::scene::{belt_along, drive_unit, idler};
        use std::f64::consts::TAU;
        let (x, r, ratio, span) = (s[0], self.r, self.gearbox.ratio, self.span_min);
        let (mut rotor, mut rotor_speed) = ([0.0], [0.0]);
        self.motor_state(s, &mut rotor, &mut rotor_speed);
        let pulley = if self.elastic { s[1] } else { rotor[0] / ratio };
        let tension = if self.elastic { self.sections(s).map(|f| f.tension) } else { [self.belt.pretension; 2] };
        let shade =
            tension.map(|t| ((t - self.belt.pretension) / self.belt.pretension.max(1.0)).clamp(-1.0, 1.0) as f32);

        // The belt loop runs in one plane in front of the beam, the motor sits behind it at the left end.
        let y = -0.05;
        let (stroke, end, cx) = (self.axes[0].max, 2.0 * span + self.axes[0].max, span + x);
        let (rise, grey) = (self.rise(), [0.45, 0.47, 0.5]);
        let part = Part::new;
        out.labels.clear();
        out.parts.clear();
        out.parts.push(part(
            "beam",
            Shape::Box { size: [end - 0.14, 0.07, 0.09] },
            [end / 2.0, 0.045, 0.0],
            [0.62, 0.64, 0.68],
        ));
        // A positive pulley angle moves the carriage to the right: the top of the pulley moves
        // right, which is clockwise seen from the front.
        let motor = Motor::geared(rotor[0], true, [0.9, 0.45, 0.1]);
        drive_unit(&mut out.parts, [0.0, 0.0], y, r, -pulley, motor);
        idler(&mut out.parts, [end, 0.0], y, r, -x / r);

        // The belt loop, starting and ending at the clamp on the carriage. Strips up to the middle of the motor pulley
        // belong to the section straight to the carriage.
        let round = [([cx, r], 0.0), ([0.0, 0.0], r), ([end, 0.0], r), ([cx, r], 0.0)];
        let (path, along) = round_pulleys(&round, false);
        let shade = |i: usize| shade[usize::from(i > ARC / 2)];
        belt_along(&mut out.parts, &path, &along, y, self.belt_width, 0.04, shade);

        // The buffers the carriage meets where its stroke ends.
        for (at, towards) in [(span - 0.08, 1.0), (span + stroke + 0.08, -1.0)] {
            limit_stop(&mut out.parts, [at, 0.02, 0.066], [towards, 0.0, 0.0], [0.0, 0.0, -0.015]);
        }
        // At both ends a plate on the beam's front holds the motor or the idler, another on its top the buffer.
        for (x, buffer) in [(0.02, span - 0.06), (end - 0.03, span + stroke + 0.06)] {
            let holder = Shape::Box { size: [0.12, 0.012, 0.09] };
            out.parts.push(part("bracket", holder, [x, 0.008, 0.0], grey).seen());
            let strip = Shape::Box { size: [0.12, 0.03, 0.006] };
            let x = buffer.clamp(0.1, end - 0.1) + (buffer - 0.5 * end).signum() * 0.02;
            out.parts.push(part("bracket", strip, [x, 0.02, 0.048], grey).seen());
        }
        out.parts.iter_mut().for_each(|p| p.carry(&rise, [0.0; 3]));

        // The posts stand upright under the beam's ends however it is inclined, behind it where it is steep.
        let foot = [0.13, end - 0.13].map(|along| apply(&rise, [along, 0.045 + 0.075 * self.incline.sin().abs(), 0.0]));
        let floor = -0.4 + foot[0][2].min(foot[1][2]).min(0.0);
        let under = 0.045 * self.incline.cos().abs();
        for f in foot {
            let (top, size) = (f[2] - under, |h: f64| Shape::Box { size: [0.06, 0.06, h] });
            out.parts.push(part("post", size(top - floor), [f[0], f[1], (top + floor) / 2.0], grey));
        }
        let plug = motor.plug(&sim_core::draw::UPRIGHT, [0.0, y + 0.015, 0.0]).map(|p| apply(&rise, p));
        let (behind, down) = (foot[0][1] + 0.05, foot[0][0]);
        motor_cable(
            &mut out.parts,
            &[
                plug[0],
                plug[1],
                [down - 0.02, behind + 0.03, foot[0][2] + 0.02],
                [down, behind, foot[0][2] - 0.12],
                [down, behind, floor + 0.08],
                [down, behind + 0.1, floor + 0.01],
                [down, behind + 0.3, floor + 0.01],
            ],
        );
        out.parts.extend(self.on_carriage(x));

        let at = |along: f64, up: f64| apply(&rise, [along, y, up]);
        out.labels.extend([
            Label {
                pos: at(0.0, 0.11),
                owner_key: self.motors[0].key,
                value: rotor_speed[0] * 60.0 / TAU,
                unit_key: "unit-rpm",
                decimals: 0,
            },
            Label { pos: at(cx, 0.22), owner_key: self.axes[0].key, value: x, unit_key: "unit-m", decimals: 3 },
        ]);
    }

    /// On the carriage: the belt's two sections, each its way, the guide (its weight's share square to the beam, less the
    /// friction along it), the buffers and what works on it.
    fn forces(&self, s: &[f64], _torque: &[f64], out: &mut Vec<Arrow>) {
        let (x, v, bristle) = if self.elastic { (s[0], s[3], s[6]) } else { (s[0], s[1], s[2]) };
        let tension = if self.elastic { self.sections(s).map(|f| f.tension) } else { [self.belt.pretension; 2] };
        let (cx, rise) = (self.span_min + x, self.rise());
        let friction = self.friction.eval(v, bristle, self.load_scale()).0;
        let mut on = |along: f64, up: f64, force: [f64; 3], owner_key| {
            let (pos, force) = (apply(&rise, [along, -0.05, up]), apply(&rise, force));
            out.push(Arrow { pos, force, owner_key });
        };
        on(cx - 0.03, self.r, [-tension[0], 0.0, 0.0], "force-belt");
        on(cx + 0.03, self.r, [tension[1], 0.0, 0.0], "force-belt");
        on(cx, 0.045, [-friction, 0.0, self.m() * self.g_normal], "force-guide");
        on(cx, 0.06, [self.stop_force(x, v), 0.0, 0.0], "force-stop");
        on(cx, 0.075, [self.process_force(), 0.0, 0.0], "force-process");
        on(cx, 0.09, [self.push + self.axis_push, 0.0, 0.0], "force-contact");
    }

    /// The carriage on the beam.
    fn scene_point(&self, tool_pose: &[f64]) -> Option<[f64; 3]> {
        Some(apply(&self.rise(), [self.span_min + tool_pose[0], -0.03, 0.06]))
    }

    /// The carriage runs on its beam; nothing else moves.
    fn own_parts_apart(&self) -> Option<&'static str> {
        Some("own-parts-one-guide")
    }
    /// The carriage and the payload on it, where `scene` draws them, without drawing the rest: the live check asks for
    /// them every base step.
    fn collision_bodies(&self, s: &[f64]) -> Vec<sim_core::Aabb> {
        sim_core::scene::scene_boxes(&self.on_carriage(s[0]), &["carriage", "payload"])
    }
}

#[cfg(test)]
mod tests;
