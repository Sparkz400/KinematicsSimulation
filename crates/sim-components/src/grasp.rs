//! The gripper and the part it holds as moving bodies (effects.gripper_dynamics, `[gripper]`): how its force builds up
//! and falls, how the part swings on the give of cups or fingers, where it slips, and what that does to the machine.
//!
//! **The grip's force** N(t). Vacuum cups of area A and air volume V, evacuated by an ejector whose suction flow falls
//! in a straight line from Q to nothing at its end vacuum p_v, against a leak past the lip that is Q_l at p_v:
//!
//!   V dp/dt = Q (p_v - p) - Q_l p,   vented: V dp/dt = -Q_vent p,   N = A p
//!
//! so p goes to p_v Q / (Q + Q_l) with the time constant V / (Q + Q_l). Jaws (`jaw_drive`), each of `jaw_mass_kg`, run from
//! their open end stop over `jaw_travel_m` onto the part, whose and the fingers' give `finger_stiffness_n_m` makes the
//! force, N = k s + c s' beyond the touch and never a pull; the open end stop gives alike. They are driven by
//! - "pneumatic": two chambers, each `chamber_dead_volume_m3` and the way times `piston_area_m2` per jaw (what a jaw gets of a
//!   pascal, the gripper's lever or wedge in it), filled and vented at the ambient temperature through the valve's C and b
//!   (ISO 6358, `pneumatic::psi`): p' = (R T m' - p V') / V;
//! - "electric": a drive that runs them at `drive_speed_m_s` with at most `drive_force_n`, the force in proportion over the
//!   last tenth of the speed: it stands against the part with its whole force.
//!
//! `jaw_friction_n` holds against both. The grip is made when the vacuum is at `holding_pressure_pa` or the jaws' force at
//! `grip_force_n`, and let go when the vacuum is down at `release_pressure_pa` or the jaws are `jaw_clearance_m` off the part:
//! the cycle's gripping times (`close_s`, `open_s`) come from a run of this same model.
//!
//! **The part** of mass m and inertia I about its centre of mass, which lies c below the grip (`part_centre_m`), hangs on a
//! spring in every direction: along the tool's x and y (`stiffness_lateral_n_m`), z (`stiffness_axial_n_m`), tilting about x
//! and y (`stiffness_tilt_nm_rad`) and turning about z (`stiffness_twist_nm_rad`), each damped by
//! `compliance_damping_ratio` of its own. With u the grip's shift along x, phi the tilt (about +y; for y about -x), z0 = -c,
//! f the force per kg the part asks where it hangs still (acceleration, turning and weight) and al the tool's turn:
//!
//!   m (u'' + z0 phi'') = -m f_x - S,   I phi'' = -I al - k_t phi - c_t phi' + z0 S + m f_z z0 phi,   S = k (u - u0) + c u'
//!
//! u0 is where the grip sticks. It slips along where the force across it passes the friction: for cups, across z,
//! mu (N - pull) with the pull along z; for jaws, which close along the tool's x, 2 mu N across x, and along x the fingers give
//! way beyond N. About z cups turn on beyond 2/3 mu N `lever_m`. S is then the limit and u0 follows: Coulomb's friction.
//! A part that pulls more than the cups hold, or has slipped `lose_slip_m`, is lost: the machine goes on without it.
//!
//! **The machine** carries the payload as a mass that is fast to it. To that the grip adds S + m f_x along x (and likewise in the
//! other directions), worked out ahead for the middle of the coming step and held over it, its work the payload's. A machine
//! that has the payload as a mass at its tool point keeps it there: the grip adds what the give changes, not the offset c.
//! While the grip is being made or let go what the part stands on carries the rest of it, and holds it against slipping.
//!
//! Left out: the part's give in itself, the shift of its weight across the grip in the tool's moment (m g u), jaws that
//! close unevenly, and that jaws run on into the gap a lost part leaves.

use crate::gripper::{Held, HeldMotion, LIFTED, gravity, payload_mass};
use crate::pneumatic::{DM3_S_BAR, R, RHO0, T0, psi};
use crate::rigid::{V3, cross};
use sim_core::{AxisInfo, Config, ConfigError};

/// The most a sub-step may be of the time a spring takes for a radian: the semi-implicit steps are then good to 1e-3.
const FINE: f64 = 0.05;
/// The slope of the flow's law at its steepest, over the last of the pressure ratio before 1.
const STEEP: f64 = 30.0;
/// How long a grip may take before the config is refused, s.
const LONGEST: f64 = 10.0;
/// How long jaws have to keep their force, or their distance, to count as closed or open, s.
const KEPT: f64 = 0.05;
/// How long one that starts closed has had to come to its whole force, s.
const SETTLED: f64 = 1.0;
const AMBIENT_PA: f64 = 101_325.0;

/// What moves the jaws.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
enum Drive {
    /// Piston area per jaw (m^2), a chamber's dead volume (m^3), the supply (Pa absolute), the valve's C (m^3/(s Pa)) and b.
    Air { area: f64, dead: f64, supply: f64, c: f64, b: f64 },
    /// Speed (m/s) and most force on a jaw (N).
    Electric { speed: f64, force: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
struct Jaws {
    drive: Drive,
    mass: f64,
    travel: f64,
    clearance: f64,
    friction: f64,
    stiffness: f64,
    damping: f64,
    /// The force at which the grip counts as made, N.
    made: f64,
    /// The share of their drive's force there is (`gripper/spring_weak`).
    left: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
struct Cups {
    area: f64,
    /// The end vacuum with the leak (Pa), and the time constants of evacuating and venting (s).
    vacuum: f64,
    fill: f64,
    vent: f64,
    /// The vacuum at which the grip is made and at which it is let go, Pa.
    made: f64,
    released: f64,
    /// The generator's suction flow as a share of its and the leak's.
    own: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
enum Kind {
    Cups(Cups),
    Jaws(Jaws),
}

/// The grip's own state: the cups' vacuum (Pa), or a jaw's place and speed and its chambers' pressures (closing, opening).
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, serde::Deserialize)]
struct Now {
    vacuum: f64,
    place: f64,
    speed: f64,
    pressure: [f64; 2],
}

impl Jaws {
    /// The force on the part or, negative, on the open end stop.
    fn touch(&self, now: &Now) -> f64 {
        let part = self.stiffness * (now.place - self.travel) + self.damping * now.speed;
        let stop = self.stiffness * now.place + self.damping * now.speed;
        if now.place > self.travel {
            part.max(0.0)
        } else if now.place < 0.0 {
            stop.min(0.0)
        } else {
            0.0
        }
    }

    fn step(&self, now: &mut Now, close: bool, dt: f64) {
        // A chamber's pressure settles at most this fast, on the straight end of the flow's law (`pneumatic::psi`).
        let filling = match self.drive {
            Drive::Air { dead, c, .. } => c * RHO0 * R * T0 / dead * STEEP,
            Drive::Electric { speed, force } => force / (0.1 * speed * self.mass),
        };
        let n = (dt * filling.max((self.stiffness / self.mass).sqrt() / FINE)).ceil().max(1.0);
        let h = dt / n;
        for _ in 0..n as usize {
            let push = match self.drive {
                Drive::Electric { speed, force } => {
                    let to = if close { speed } else { -speed };
                    force * ((to - now.speed) / (0.1 * speed)).clamp(-1.0, 1.0)
                }
                Drive::Air { area, dead, supply, c, b } => {
                    for (i, p) in now.pressure.iter_mut().enumerate() {
                        let (way, rate) =
                            if i == 0 { (now.place, now.speed) } else { (self.travel - now.place, -now.speed) };
                        let port = if (i == 0) == close { supply } else { AMBIENT_PA };
                        let (high, low) = (port.max(*p), port.min(*p));
                        let flow = c * high * RHO0 * psi(low / high, b) * if port > *p { 1.0 } else { -1.0 };
                        // The volume a jaw leaves never falls below the dead one.
                        let volume = dead + 2.0 * area * way.max(0.0);
                        *p += h * (R * T0 * flow - *p * 2.0 * area * rate) / volume;
                    }
                    area * (now.pressure[0] - now.pressure[1])
                }
            };
            let free = self.left * push - self.touch(now);
            // Dry friction: it stops the jaw and holds it up to its level.
            let speed = now.speed + h * free / self.mass;
            let drag = h * self.friction / self.mass;
            now.speed = if speed.abs() <= drag { 0.0 } else { speed - drag * speed.signum() };
            now.place += h * now.speed;
        }
    }
}

impl Kind {
    fn open(&self) -> Now {
        match self {
            Kind::Cups(_) => Now::default(),
            Kind::Jaws(j) => Now {
                pressure: match j.drive {
                    Drive::Air { supply, .. } => [AMBIENT_PA, supply],
                    Drive::Electric { .. } => [0.0; 2],
                },
                ..Now::default()
            },
        }
    }

    /// As it holds, its force settled.
    fn closed(&self, dt: f64) -> Now {
        let mut now = self.open();
        match self {
            Kind::Cups(c) => now.vacuum = c.vacuum,
            Kind::Jaws(_) => (0..(SETTLED / dt) as usize).for_each(|_| self.step(&mut now, true, dt)),
        }
        now
    }

    fn step(&self, now: &mut Now, close: bool, dt: f64) {
        match self {
            Kind::Cups(c) if close => now.vacuum += (c.vacuum - now.vacuum) * (1.0 - (-dt / c.fill).exp()),
            Kind::Cups(c) => now.vacuum *= (-dt / c.vent).exp(),
            Kind::Jaws(j) => j.step(now, close, dt),
        }
    }

    /// The force that holds the part: what the cups pull with, or what one jaw presses with, N.
    fn force(&self, now: &Now) -> f64 {
        match self {
            Kind::Cups(c) => c.area * now.vacuum,
            Kind::Jaws(j) => j.touch(now).max(0.0),
        }
    }

    /// How long the grip takes to be made from open, and to be let go from where it settles, s, in steps of `dt`.
    fn times(&self, dt: f64) -> Result<[f64; 2], ConfigError> {
        if let Kind::Cups(c) = self {
            if c.made >= c.vacuum {
                return Err(ConfigError::Invalid("gripper.holding_pressure_pa".into()));
            }
            return Ok([
                c.fill * (c.vacuum / (c.vacuum - c.made)).ln(),
                c.vent * (c.vacuum / c.released).ln().max(0.0),
            ]);
        }
        let Kind::Jaws(j) = self else { return Ok([0.0; 2]) };
        // The last time it was not yet so, once it has been so for `KEPT`: a jaw may bounce off the part.
        let until = |mut now: Now, close: bool, key: &str, done: &dyn Fn(&Now) -> bool| {
            let mut not_yet = 0.0;
            for k in 1..=(LONGEST / dt) as usize {
                self.step(&mut now, close, dt);
                let t = k as f64 * dt;
                if !done(&now) {
                    not_yet = t;
                } else if t - not_yet >= KEPT {
                    return Ok(not_yet + dt);
                }
            }
            Err(ConfigError::Invalid(key.into()))
        };
        let close = until(self.open(), true, "gripper.grip_force_n", &|n| j.touch(n) >= j.made)?;
        let open = until(self.closed(dt), false, "gripper.jaw_clearance_m", &|n| n.place <= j.travel - j.clearance)?;
        Ok([close, open])
    }

    fn from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let get = |leaf: &str| cfg.positive(&format!("gripper.{leaf}"));
        let share = |leaf: &str| cfg.non_negative(&format!("gripper.{leaf}"));
        match cfg.get("gripper.kind")?.as_str() {
            Some("vacuum") => {
                let (volume, flow, end) = (get("cup_volume_m3")?, get("generator_flow_m3_s")?, get("vacuum_pa")?);
                let all = flow + share("leak_flow_m3_s")?;
                Ok(Self::Cups(Cups {
                    area: get("cup_area_m2")?,
                    vacuum: end * flow / all,
                    fill: volume / all,
                    vent: volume / get("vent_flow_m3_s")?,
                    made: get("holding_pressure_pa")?,
                    released: get("release_pressure_pa")?,
                    own: flow / all,
                }))
            }
            Some("mechanical") => {
                let drive = match cfg.get("gripper.jaw_drive")?.as_str() {
                    Some("pneumatic") => Drive::Air {
                        area: get("piston_area_m2")?,
                        dead: get("chamber_dead_volume_m3")?,
                        supply: AMBIENT_PA + 1e5 * get("supply_pressure_bar")?,
                        c: DM3_S_BAR * get("valve_c_dm3_s_bar")?,
                        b: share("valve_b")?,
                    },
                    Some("electric") => {
                        Drive::Electric { speed: get("drive_speed_m_s")?, force: get("drive_force_n")? }
                    }
                    _ => return Err(ConfigError::Invalid("gripper.jaw_drive".into())),
                };
                let (mass, stiffness) = (get("jaw_mass_kg")?, get("finger_stiffness_n_m")?);
                let (travel, clearance) = (get("jaw_travel_m")?, get("jaw_clearance_m")?);
                if clearance >= travel {
                    return Err(ConfigError::Invalid("gripper.jaw_clearance_m".into()));
                }
                Ok(Self::Jaws(Jaws {
                    drive,
                    mass,
                    travel,
                    clearance,
                    friction: share("jaw_friction_n")?,
                    stiffness,
                    damping: 2.0 * share("finger_damping_ratio")? * (stiffness * mass).sqrt(),
                    made: get("grip_force_n")?,
                    left: 1.0,
                }))
            }
            _ => Err(ConfigError::Invalid("gripper.kind".into())),
        }
    }
}

/// Whether the config simulates the gripper (effects.gripper_dynamics; off where it has no switch).
pub fn on(cfg: &Config) -> Result<bool, ConfigError> {
    Ok(cfg.get("effects.gripper_dynamics").is_ok() && cfg.bool("effects.gripper_dynamics")?)
}

/// The cycle's times to grip and to let go, s.
pub fn times(cfg: &Config) -> Result<[f64; 2], ConfigError> {
    Kind::from_config(cfg)?.times(cfg.positive("sim.dt_s")?)
}

/// The part's shifts against the grip (x, y, z in m, the tilts for x and y and the turn about z in rad), their rates, and where
/// the grip sticks (x, y, z, turn).
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, serde::Deserialize)]
struct Swing {
    at: [f64; 6],
    rate: [f64; 6],
    stuck: [f64; 4],
    /// How far it has slipped, m along the grip.
    slipped: f64,
    lost: bool,
    let_go: bool,
}

/// The gripper in the simulated machine's hand with the part it holds (see the module).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Grasp {
    kind: Kind,
    /// The gripper and its friction as built, without a fault.
    sound: (Kind, f64),
    mass: f64,
    inertia: V3,
    centre: f64,
    g: f64,
    friction: f64,
    lever: f64,
    lose: f64,
    /// Lateral, axial, tilt, twist: stiffness and damping.
    springs: [[f64; 2]; 4],
    now: Now,
    swing: Swing,
    motion: HeldMotion,
    /// Told to close at the last call.
    closed: bool,
    /// The last call's force per kg and turn.
    before: Option<(V3, V3)>,
    /// How far the part's centre stood off its place in the grip as it was last let go, m.
    placed: f64,
}

/// The signals the gripper adds (`Sim::signal_infos`): id, quantity key, unit.
pub const SIGNALS: [(&str, &str, &str); 6] = [
    ("gripper.force", "quantity-grip-force", "N"),
    ("gripper.vacuum", "quantity-grip-vacuum", "Pa"),
    ("gripper.jaw", "quantity-grip-jaw", "m"),
    ("gripper.part_shift", "quantity-grip-shift", "m"),
    ("gripper.part_sag", "quantity-grip-sag", "m"),
    ("gripper.part_slip", "quantity-grip-slip", "m"),
];

impl Grasp {
    /// `None` without effects.gripper_dynamics, and with effects.payload off, where nothing of the part loads the machine.
    pub fn from_config(cfg: &Config, axes: &[AxisInfo], closed: bool) -> Result<Option<Self>, ConfigError> {
        if !on(cfg)? {
            return Ok(None);
        }
        // The gripper's time is part of its dynamics.
        if crate::gripper::Gripper::from_config(cfg)?.is_none() {
            return Err(ConfigError::Invalid("effects.gripper_time".into()));
        }
        let get = |leaf: &str| cfg.positive(&format!("gripper.{leaf}"));
        let inertia: V3 = match cfg.f64s("gripper.part_inertia_kgm2")?.as_slice() {
            &[x, y, z] if x > 0.0 && y > 0.0 && z > 0.0 => [x, y, z],
            _ => return Err(ConfigError::Invalid("gripper.part_inertia_kgm2".into())),
        };
        let (mass, centre) = (payload_mass(cfg)?, cfg.non_negative("gripper.part_centre_m")?);
        let zeta = cfg.non_negative("gripper.compliance_damping_ratio")?;
        let tilting = inertia[0].max(inertia[1]) + mass * centre * centre;
        let spring = |leaf: &str, m: f64| get(leaf).map(|k| [k, 2.0 * zeta * (k * m).sqrt()]);
        let springs = [
            spring("stiffness_lateral_n_m", mass)?,
            spring("stiffness_axial_n_m", mass)?,
            spring("stiffness_tilt_nm_rad", tilting)?,
            spring("stiffness_twist_nm_rad", inertia[2])?,
        ];
        let kind = Kind::from_config(cfg)?;
        let grasp = Self {
            now: if closed { kind.closed(cfg.positive("sim.dt_s")?) } else { kind.open() },
            closed,
            kind,
            sound: (kind, get("friction_coefficient")?),
            mass,
            inertia,
            centre,
            g: gravity(cfg)?,
            friction: get("friction_coefficient")?,
            lever: get("lever_m")?,
            lose: get("lose_slip_m")?,
            springs,
            before: None,
            swing: Swing::default(),
            motion: HeldMotion::new(axes),
            placed: 0.0,
        };
        Ok((mass > 0.0).then_some(grasp))
    }

    /// Goes on as `old` was, where it is the same kind of gripper.
    pub fn carry_on(&mut self, old: Self) {
        if std::mem::discriminant(&self.kind) == std::mem::discriminant(&old.kind) {
            (self.now, self.swing, self.motion) = (old.now, old.swing, old.motion);
            (self.closed, self.placed) = (old.closed, old.placed);
        }
    }

    /// With the gripper's faults (`letting_go`): a leak as a share of the generator's flow, and what is left of the generator's end
    /// vacuum, of the jaws' friction and of their drive's force.
    pub fn weaken(&mut self, [leak, vacuum, friction, force]: [f64; 4]) {
        let (kind, mu) = self.sound;
        self.kind = match kind {
            Kind::Cups(c) => {
                let all = 1.0 + leak * c.own;
                Kind::Cups(Cups { vacuum: vacuum * c.vacuum / all, fill: c.fill / all, ..c })
            }
            Kind::Jaws(j) => Kind::Jaws(Jaws { left: force, ..j }),
        };
        self.friction = friction * mu;
    }

    /// The step's sub-steps, by the stiffest of the part's springs.
    fn substeps(&self, dt: f64) -> f64 {
        let [lateral, axial, tilt, twist] = self.springs.map(|s| s[0]);
        let small = self.inertia[0].min(self.inertia[1]);
        let fastest = (lateral / self.mass + (lateral * self.centre * self.centre + tilt) / small)
            .max(axial / self.mass)
            .max(twist / self.inertia[2]);
        (dt * fastest.sqrt() / FINE).ceil().max(1.0)
    }

    /// The force (or moment) of a spring at `at` moving at `rate` that sticks at `stuck`.
    fn spring(&self, k: usize, at: f64, rate: f64, stuck: f64) -> f64 {
        self.springs[k][0] * (at - stuck) + self.springs[k][1] * rate
    }

    /// The forces along x, y, z of the grip on the part's shifts, and the moment about z; where it slips, the grip's hold moves on
    /// over the coming `h`.
    fn forces(&mut self, hold: f64, made: bool, h: f64) -> [f64; 4] {
        let s = self.swing;
        let mut f = [
            self.spring(0, s.at[0], s.rate[0], s.stuck[0]),
            self.spring(0, s.at[1], s.rate[1], s.stuck[1]),
            self.spring(1, s.at[2], s.rate[2], s.stuck[2]),
            self.spring(3, s.at[5], s.rate[5], s.stuck[3]),
        ];
        if !made {
            return f;
        }
        let mut hold_to = |axes: &[usize], limit: f64| {
            let size = axes.iter().map(|&k| f[k] * f[k]).sum::<f64>().sqrt();
            if size <= limit {
                return 0.0;
            }
            let mut way = 0.0;
            for &k in axes {
                f[k] *= limit / size;
                let (spring, at) = [(0, 0), (0, 1), (1, 2), (3, 5)][k];
                let [stiffness, damping] = self.springs[spring];
                // The spring and its damper under the force the friction leaves settle to that force's stretch; what
                // the part moves beyond is slip.
                let (give, to) = (s.at[at] - s.stuck[k], f[k] / stiffness);
                let given = to + (give - to) * (-h * stiffness / damping).exp();
                let slip = h * s.rate[at] + give - given;
                way += slip * slip;
                self.swing.stuck[k] += slip;
            }
            way.sqrt()
        };
        let slipped = match self.kind {
            Kind::Cups(_) => {
                // The part hangs on the cups: what it pulls them off with.
                let pressed = (hold + s_pull(self.springs[1], &s)).max(0.0);
                hold_to(&[3], 2.0 / 3.0 * self.friction * pressed * self.lever);
                if pressed == 0.0 {
                    self.swing.lost = true;
                }
                hold_to(&[0, 1], self.friction * pressed)
            }
            Kind::Jaws(_) => {
                hold_to(&[3], 2.0 / 3.0 * self.friction * 2.0 * hold * self.lever);
                hold_to(&[0], hold) + hold_to(&[1, 2], 2.0 * self.friction * hold)
            }
        };
        self.swing.slipped += slipped;
        self.swing.lost |= self.swing.slipped >= self.lose;
        f
    }

    /// `dt` after the last call, the gripper told to `close`, the machine carrying the `share` of the part: what the grip adds to
    /// the payload's own force on each of the tool's axes, N or N m; `None` while it holds nothing.
    pub fn push(&mut self, tool: &[f64], rate: &[f64], close: bool, share: f64, dt: f64) -> Option<Vec<f64>> {
        self.kind.step(&mut self.now, close, dt);
        if close && !self.closed {
            (self.swing, self.before) = (Swing::default(), None);
        }
        self.closed = close;
        let held = self.motion.sample(tool, rate, share > 0.0 && !self.swing.lost, dt);
        if share == 0.0 {
            (self.swing.at, self.swing.rate) = ([0.0; 6], [0.0; 6]);
            return None;
        }
        if !close && !self.swing.let_go {
            // What it is put down on holds it from here.
            (self.swing.let_go, self.placed) = (true, self.shift());
        }
        let [force, moment] = self.swung(&held?, close, share, dt);
        Some(self.motion.on_axes(tool, self.motion.outward(force), self.motion.outward(moment)))
    }

    /// The part moved on by `dt` under `f` per kg and the turn `turn`: the means of the forces along x, y, z and the moment
    /// about z, and of the moments of the tilts.
    fn advance(&mut self, f: V3, turn: V3, made: bool, dt: f64) -> ([f64; 4], [f64; 2]) {
        let z0 = -self.centre;
        let ([tilting, inertia], hold, m) = (self.tilting(turn), self.kind.force(&self.now), self.mass);
        let n = self.substeps(dt);
        let h = dt / n;
        let (mut on, mut tilts) = ([0.0; 4], [0.0; 2]);
        for _ in 0..n as usize {
            let s = self.forces(hold, made, h);
            let mut acc = [0.0; 6];
            for k in 0..2 {
                let tilt = self.spring(2, self.swing.at[3 + k], self.swing.rate[3 + k], 0.0);
                let weight = m * f[2] * z0 * self.swing.at[3 + k];
                acc[3 + k] = -tilting[k] + (z0 * s[k] - tilt + weight) / inertia[k];
                acc[k] = -f[k] - s[k] / m - z0 * acc[3 + k];
                tilts[k] += tilt / n;
            }
            acc[2] = -f[2] - s[2] / m;
            acc[5] = -turn[2] - s[3] / self.inertia[2];
            for (k, a) in acc.iter().enumerate() {
                self.swing.rate[k] += h * a;
                self.swing.at[k] += h * self.swing.rate[k];
            }
            on.iter_mut().zip(s).for_each(|(on, s)| *on += s / n);
        }
        (on, tilts)
    }

    /// The turn about +y for the tilt along x and about -x for that along y, and the part's moments of inertia for them.
    fn tilting(&self, turn: V3) -> [[f64; 2]; 2] {
        [[turn[1], -turn[0]], [self.inertia[1], self.inertia[0]]]
    }

    /// The force and the moment about the grip that it adds in the part's own frame over the coming step, the part moved on by
    /// the last `dt`.
    fn swung(&mut self, held: &Held, close: bool, share: f64, dt: f64) -> [V3; 2] {
        let z0 = -self.centre;
        let r = [0.0, 0.0, z0];
        let (euler, outward) = (cross(held.turn, r), cross(held.spin, cross(held.spin, r)));
        // While the grip is made or let go, the rest of the part stands on something.
        let f: V3 = std::array::from_fn(|k| share * (held.acc[k] + euler[k] + outward[k] + self.g * held.up[k]));
        if self.swing.at == [0.0; 6] {
            // Its weight comes on it as it is taken over: it hangs where that much of it stretches the grip.
            self.swing.at[2] = -self.mass * f[2] / self.springs[1][0];
        }
        let turn = held.turn.map(|a| share * a);
        let made = close && share >= 1.0;
        self.advance(f, turn, made, dt);
        // The coming step's: the tool's acceleration as it changes, the part one step on under it. As the last step had it
        // the force would come a step late, which takes damping from a stiff grip and gives the machine energy.
        let (before, turned) = self.before.replace((f, turn)).unwrap_or((f, turn));
        let next = |now: V3, before: V3| -> V3 { std::array::from_fn(|k| 2.0 * now[k] - before[k]) };
        let (f, turn) = (next(f, before), next(turn, turned));
        let there = self.swing;
        let (on, tilt) = self.advance(f, turn, made, dt);
        self.swing = there;
        // The grip's pull on the tool less that of the part fast to it; the moments about y and x likewise.
        let force = std::array::from_fn(|k| on[k] + self.mass * f[k]);
        let [tilting, inertia] = self.tilting(turn);
        let about = |k: usize| tilt[k] + inertia[k] * tilting[k] - self.mass * self.centre * f[k];
        [force, [-about(1), about(0), on[3] + self.inertia[2] * turn[2]]]
    }

    /// How far the part's centre stands off its place in the grip across the tool's axis, m.
    fn shift(&self) -> f64 {
        let at = &self.swing.at;
        (at[0] - self.centre * at[3]).hypot(at[1] - self.centre * at[4])
    }

    /// The part has come off, since the last call.
    pub fn lost(&self) -> bool {
        self.swing.lost
    }

    /// How far it has slipped in this grip, m: `LIFTED` where it was lost.
    pub fn slipped(&self) -> f64 {
        if self.swing.lost { LIFTED } else { self.swing.slipped }
    }

    pub fn placed(&self) -> f64 {
        self.placed
    }

    /// In the order of `SIGNALS`.
    pub fn signals(&self) -> [f64; SIGNALS.len()] {
        let s = &self.swing;
        [self.kind.force(&self.now), self.now.vacuum, self.now.place, self.shift(), s.at[2], s.slipped]
    }
}

/// The part's force on the cups along their axis (against pulling off: negative while it hangs), N.
fn s_pull([stiffness, damping]: [f64; 2], s: &Swing) -> f64 {
    stiffness * (s.at[2] - s.stuck[2]) + damping * s.rate[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 62.5e-6;

    /// A gripper of `kind` holding 1 kg, stiff in every direction, undamped, in the changes of `edits`.
    fn config(kind: &str, edits: &[&str]) -> Config {
        let text = format!(
            "format_version = 1\n[sim]\ndt_s = {DT}\n[effects]\npayload = true\ngravity = true\ngripper_time = true\n\
             gripper_dynamics = true\n[mass]\npayload_kg = 1.0\n[gripper]\nkind = \"{kind}\"\njaw_drive = \"electric\"\n\
             jaw_mass_kg = 0.08\njaw_travel_m = 0.005\njaw_friction_n = 0.0\njaw_clearance_m = 0.002\n\
             finger_stiffness_n_m = 1e5\nfinger_damping_ratio = 0.3\ngrip_force_n = 40.0\npiston_area_m2 = 1e-4\n\
             chamber_dead_volume_m3 = 3e-6\nsupply_pressure_bar = 6.0\nvalve_c_dm3_s_bar = 0.3\nvalve_b = 0.3\n\
             drive_speed_m_s = 0.05\ndrive_force_n = 60.0\ncup_area_m2 = 1e-3\ncup_volume_m3 = 2e-5\n\
             generator_flow_m3_s = 1.6e-4\nleak_flow_m3_s = 0.4e-4\nvacuum_pa = 8e4\nvent_flow_m3_s = 8e-4\n\
             holding_pressure_pa = 6e4\nrelease_pressure_pa = 1e4\nfriction_coefficient = 0.5\nlever_m = 0.01\n\
             part_inertia_kgm2 = [1e-3, 1e-3, 1e-3]\npart_centre_m = 0.0\nstiffness_lateral_n_m = 1e4\n\
             stiffness_axial_n_m = 1e5\nstiffness_tilt_nm_rad = 1000.0\nstiffness_twist_nm_rad = 1000.0\n\
             compliance_damping_ratio = 0.0\nlose_slip_m = 0.01\n"
        );
        let mut cfg = Config::parse(&text).unwrap();
        edits.iter().for_each(|e| cfg.set_text(e).unwrap());
        cfg
    }

    fn near(a: f64, b: f64, share: f64, what: &str) {
        assert!((a / b - 1.0).abs() < share, "{what}: {a}, by hand {b}");
    }

    /// The part held from the start, the tool speeding up along x with `acc` for `time`: what the grip adds along x at each
    /// step, with the grasp after it.
    fn sped_up(cfg: &Config, acc: f64, time: f64) -> (Vec<f64>, Vec<Swing>, Grasp) {
        let axes = ["x", "y", "z"].map(|id| AxisInfo {
            id,
            key: "",
            unit: "m",
            min: -1.0,
            max: 1.0,
            max_vel: 1.0,
            max_acc: 1.0,
            max_jerk: 1.0,
        });
        let mut grasp = Grasp::from_config(cfg, &axes, true).unwrap().unwrap();
        let (mut on, mut swings) = (Vec::new(), Vec::new());
        for k in 0..(time / DT) as usize {
            let force = grasp.push(&[0.0; 3], &[acc * k as f64 * DT, 0.0, 0.0], true, 1.0, DT);
            on.push(force.map_or(0.0, |f| f[0]));
            swings.push(grasp.swing);
        }
        (on, swings, grasp)
    }

    /// Cups of 1e-3 m^2 on 2e-5 m^3, 1.6e-4 m^3/s towards 80 kPa against a leak of 0.4e-4 m^3/s: the vacuum ends at 80 * 1.6 /
    /// 2.0 = 64 kPa with the time constant 2e-5 / 2e-4 = 0.1 s. After 0.1 s they pull with 64 (1 - 1 / e) = 40.4557 N; the switch
    /// sees 60 kPa after 0.1 ln(64 / 4) = 0.277259 s; vented with 8e-4 m^3/s they let go at 10 kPa after 0.025 ln 6.4 =
    /// 0.0464075 s.
    #[test]
    fn cups_build_up_their_force_through_the_ejector_s_flow() {
        let kind = Kind::from_config(&config("vacuum", &[])).unwrap();
        let mut now = kind.open();
        (0..1600).for_each(|_| kind.step(&mut now, true, DT));
        near(kind.force(&now), 40.4557, 1e-5, "after 0.1 s");
        let [close, open] = kind.times(DT).unwrap();
        near(close, 0.277259, 1e-5, "grip");
        near(open, 0.0464075, 1e-5, "release");
        let weak = config("vacuum", &["gripper.leak_flow_m3_s = 1e-4"]);
        assert!(Kind::from_config(&weak).unwrap().times(DT).is_err(), "49 kPa never reach the switch's 60");
    }

    /// Electric jaws, 5 mm at 0.05 m/s and then onto fingers of 1e5 N/m with at most 60 N, which the drive gives in proportion
    /// over the last tenth of its speed: N grows as 600 (1 - exp(-t 0.1 * 1e5 * 0.05 / 60)), so 40 N come 8.279 ms after the
    /// touch, 108.28 ms after the start (and some 0.1 ms for the jaw's own 0.08 kg). They end at the drive's 60 N.
    #[test]
    fn electric_jaws_run_onto_the_part_and_press_with_the_drive_s_force() {
        let kind = Kind::from_config(&config("mechanical", &["gripper.finger_damping_ratio = 0.0"])).unwrap();
        near(kind.times(DT).unwrap()[0], 0.10828, 4e-3, "grip");
        let damped = Kind::from_config(&config("mechanical", &[])).unwrap();
        near(damped.force(&damped.closed(DT)), 60.0, 1e-4, "held");
    }

    /// A piston of 1e-4 m^2 per jaw at 6 bar presses with 60 N; friction of 3 N, which holds against its last rise, leaves 57 N.
    /// The closing chamber of jaws too heavy to move fills choked from 101325 Pa to 0.3 * 701325 = 210398 Pa at R T0 C rho0 ps
    /// / V = 84151 * 3e-9 * 1.185 * 701325 / 3e-6 = 6.9935e7 Pa/s: in 1.5596 ms.
    #[test]
    fn pneumatic_jaws_press_with_the_piston_s_force_less_their_friction() {
        let air = "gripper.jaw_drive = \"pneumatic\"";
        let held = |edits: &[&str]| {
            let kind = Kind::from_config(&config("mechanical", edits)).unwrap();
            kind.force(&kind.closed(DT))
        };
        near(held(&[air]), 60.0, 1e-3, "without friction");
        near(held(&[air, "gripper.jaw_friction_n = 3.0"]), 57.0, 5e-3, "with friction");
        let heavy = Kind::from_config(&config("mechanical", &[air, "gripper.jaw_mass_kg = 1e6"])).unwrap();
        let (mut now, mut t) = (heavy.open(), 0.0);
        while now.pressure[0] < 0.3 * 701_325.0 {
            heavy.step(&mut now, true, 1e-6);
            t += 1e-6;
        }
        near(t, 1.5596e-3, 2e-3, "the choked filling");
    }

    /// 1 kg on 1e4 N/m along x, the tool at 5 m/s^2 from rest: the part stays behind by m a / k = 0.5 mm on average, swings
    /// between 0 and 1 mm with sqrt(k / m) = 100 1/s, and is furthest back after pi / 100 = 31.42 ms. The machine, which has
    /// the part as a mass fast to it, first gets its 5 N back and then feels up to 5 N more: +5 cos(100 t) N.
    #[test]
    fn a_held_part_swings_on_the_give_of_its_grip() {
        let (on, swings, _) = sped_up(&config("mechanical", &[]), 5.0, 0.0628);
        let back = swings.iter().map(|s| -s.at[0]).fold(0.0, f64::max);
        near(back, 1e-3, 1e-3, "furthest back");
        let when = swings.iter().position(|s| -s.at[0] == back).unwrap() as f64 * DT;
        near(when, 0.031416, 5e-3, "when");
        for (k, force) in on.iter().enumerate().skip(2) {
            let by_hand = 5.0 * (100.0 * (k as f64 + 0.5) * DT).cos();
            assert!((force - by_hand).abs() < 0.02, "step {k}: {force} N, by hand {by_hand} N");
        }
        // It hangs in the grip by m g / k = 98.07 um from the start.
        assert!(swings.iter().skip(1).all(|s| (s.at[2] + 9.80665e-5).abs() < 1e-9));
    }

    /// Its centre 50 mm below the grip on 20 N m/rad, 5 m/s^2, at rest: the tilt phi has (20 + m g 0.05) phi = m a 0.05,
    /// phi = 0.25 / 20.49033 = 0.0122009 rad; the centre stands off by 0.5 mm of shift and 0.05 phi = 0.610 mm of tilt.
    #[test]
    fn a_part_that_hangs_low_tilts_back() {
        let edits = [
            "gripper.part_centre_m = 0.05",
            "gripper.stiffness_tilt_nm_rad = 20.0",
            "gripper.compliance_damping_ratio = 0.5",
        ];
        let (.., grasp) = sped_up(&config("mechanical", &edits), 5.0, 1.0);
        near(grasp.swing.at[3].abs(), 0.0122009, 1e-4, "tilt");
        near(grasp.shift(), 1.110045e-3, 1e-4, "shift");
    }

    /// Cups that pull with 19.6133 N, twice the part's weight, hold 0.5 (19.6133 - 9.80665) = 4.90333 N sideways. At 4 m/s^2 the
    /// part stays (a well damped grip does not overshoot). At 6 it slips with 6 - 4.90333 = 1.09667 m/s^2 against the
    /// cups: 0.5 * 1.09667 * 0.1^2 = 5.48 mm in 0.1 s, and 1 % more for the 0.3 ms in which the stiff grip loads up; past 10 mm it is lost. Cups
    /// that pull with 8 N lose it at once.
    #[test]
    fn a_part_slips_where_the_friction_does_not_hold_it() {
        let edits = [
            "gripper.leak_flow_m3_s = 0.0",
            "gripper.cup_area_m2 = 2.4516625e-4",
            "gripper.stiffness_lateral_n_m = 1e7",
            "gripper.compliance_damping_ratio = 1.0",
        ];
        let cfg = config("vacuum", &edits);
        assert_eq!(sped_up(&cfg, 4.0, 0.2).2.slipped(), 0.0);
        let slipping = sped_up(&cfg, 6.0, 0.1).2;
        near(slipping.slipped(), 5.4833e-3, 0.02, "slip");
        assert!(!slipping.lost());
        let lost = sped_up(&cfg, 6.0, 0.2).2;
        assert!(lost.lost() && lost.slipped() == LIFTED);
        let mut weak = cfg.clone();
        weak.set_text("gripper.cup_area_m2 = 1e-4").unwrap();
        assert!(sped_up(&weak, 0.0, 0.01).2.lost(), "8 N do not carry 9.8 N");
    }

    /// Jaws at 60 N, which close along x, hold 2 * 0.5 * 60 = 60 N along y and z; a friction of 0.05 holds 6 N: less than
    /// the part's 9.8 N, and it falls through them with 9.80665 - 6 = 3.80665 m/s^2: 4.76 mm in 50 ms.
    #[test]
    fn a_part_too_heavy_for_the_jaws_falls_through_them() {
        let edits = ["gripper.friction_coefficient = 0.05", "gripper.compliance_damping_ratio = 1.0"];
        let slow = sped_up(&config("mechanical", &edits), 0.0, 0.05).2;
        near(slow.slipped(), 0.5 * 3.80665 * 0.05 * 0.05, 0.03, "slip");
        assert_eq!(sped_up(&config("mechanical", &edits[1..]), 0.0, 0.05).2.slipped(), 0.0);
    }

    /// The same with sound jaws of friction 0.5 worn to a tenth of it (`gripper/jaws_worn`).
    #[test]
    fn a_part_falls_through_worn_jaws() {
        let cfg = config("mechanical", &["gripper.compliance_damping_ratio = 1.0"]);
        let slip = |left: f64| {
            let mut grasp = sped_up(&cfg, 0.0, 0.01).2;
            grasp.weaken([0.0, 1.0, left, 1.0]);
            (0..(0.05 / DT) as usize).for_each(|_| {
                grasp.push(&[0.0; 3], &[0.0; 3], true, 1.0, DT);
            });
            grasp.slipped()
        };
        near(slip(0.1), 0.5 * 3.80665 * 0.05 * 0.05, 0.03, "slip");
        assert_eq!(slip(1.0), 0.0);
    }

    /// Without its switch, or with effects.payload off, there is none; without effects.gripper_time it is refused.
    #[test]
    fn the_switch_and_what_it_needs() {
        let of = |edit: &str| Grasp::from_config(&config("vacuum", &[edit]), &[], false);
        assert!(of("effects.gripper_dynamics = false").unwrap().is_none());
        assert!(of("effects.payload = false").unwrap().is_none());
        assert!(of("effects.gripper_time = false").is_err());
        assert!(of("gripper.kind = \"magnetic\"").is_err());
    }
}
