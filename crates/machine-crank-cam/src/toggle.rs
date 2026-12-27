//! A toggle press (knuckle-joint press): two links in line between the frame's top pivot O and the ram, the upper one of
//! length a, the lower one of length b, their joint the knee K; a crank of radius r, turned by the motor through its
//! gearbox, pushes the knee across through a connecting rod of length c. Where the links stand stretched (the dead
//! centre) the ram is at its bottom, and near there it moves very little for the knee's travel: the force at the ram is
//! the crank's torque over a ratio dx/dq that falls to zero at the dead centre, the force amplification the machine is
//! built for.
//!
//! Two forms of what pushes the knee (`Knee`). The crank-driven one, `toggle-press`, is the classic form and keeps the
//! crate's turning drive, cam and axis in rad; its ratio near the dead centre falls with both the links' and the
//! four-bar's geometry, which `crank.angle_at_dead_centre_deg` sets (90: the crank across the rod there, the ratio falls
//! linearly; towards 180 the crank comes into line with the rod and the dwell grows flat). The screw-driven one,
//! `toggle-press-screw`, has the same links and the knee on the nut of a ball screw (below).
//!
//! Frame (scene's x across, z up), O at the origin, the ram on a vertical guide through O. The knee K = (a sin(phi),
//! -a cos(phi)), phi the upper link's angle from straight down; the ram x = a cos(phi) + sqrt(b^2 - a^2 sin^2(phi)) below
//! O (the slider-crank's formula, `crank::slider_motion`, the upper link its crank), x = a + b at the dead centre phi = 0.
//! The joint q is the crank angle from the dead centre: the crank pin P = C + r (cos(t), sin(t)), t = t0 + q,
//! t0 = `crank.angle_at_dead_centre_deg`; the crank's centre C lies where, at q = 0, the rod lies level from P to the
//! stretched knee (0, -a): C = (c, -a) - r (cos(t0), sin(t0)). The knee closes the four-bar O-K-P-C: K on the circle of
//! radius a about O and the one of radius c about P, the branch below the line O-P:
//!
//!   phi = atan2(P_z, P_x) - acos((a^2 + |P|^2 - c^2) / (2 a |P|)) + pi / 2,
//!   phi' = (D . P_q) / (D . K_phi),   D = K - P,
//!   phi'' = -(E . E + D . (K_phiphi phi'^2 - P_qq)) / (D . K_phi),   E = K_phi phi' - P_q,
//!   x' = x_phi phi',   x'' = x_phiphi phi'^2 + x_phi phi''.
//!
//! x' (m/rad) is the transmission ratio, zero at the dead centre; the ram force a crank torque tau gives is tau / x'.
//! The joint works through the dead centre (the ram then rises again) where its stops let it: `joint.max_angle_deg`
//! above 0; on one side of it where they end there. The inverse from the ram's distance to the dead centre has two
//! branches, before (phi > 0) and after it (`TogglePress::crank_angle`).
//!
//! The screw-driven form: motor, coupling and screw sit in a housing that swings on a trunnion T = (e, -a) of the frame,
//! level with the stretched knee and e from it (`toggle.trunnion_distance_m`), and the nut is on the knee's pin. The
//! joint q is the nut's travel along the screw in m from its end stop, `toggle.travel_at_dead_centre_m` = q_d where the
//! links stand stretched, so the nut is l = e - q_d + q from T and K closes the triangle O-K-T by the formula above with
//! P = T and c = l. With D = K - T:
//!
//!   phi' = l / (D . K_phi),   phi'' = -(phi'^2 K_phi . K_phi + D . K_phiphi phi'^2 - 1) / (D . K_phi),
//!
//! at the dead centre phi' = -1 / a and x'' = -(1 / a + 1 / b): the ratio x' (m/m) is (1 / a + 1 / b) times the nut's
//! distance from it, and the ram force the screw's thrust over it. The housing with motor and screw swings by the angle
//! alpha of D from the scene's x: alpha' = (D x K_q) / l^2, alpha'' = (D x K_qq) / l^2 - 2 alpha' / l. Its mass, centre and
//! inertia about the trunnion (`toggle.screw_swing_*`) come into J(q) with alpha'^2 as the crank's with 1, the nut's
//! mass (`toggle.nut_mass_kg`) goes to the knee. The screw is `transmission::BallScrew` behind the joint's coupling, as on
//! the other screw machines: its inertia turns with the rotor, its shaft, nut and bearings are the spring between rotor
//! and nut, its thrust is the force of the joint, judged for speed, d n, buckling, static load and life. Frame, process
//! force, signals and checks are the crank-driven form's; the rod's force and its check are the screw's.
//!
//! Masses: the crank and the rod's crank end (`rod.crank_end_share`) at the pin; the upper link a uniform bar about O
//! (J = m a^2 / 3, its centre at a / 2); at the knee the rod's other end and the lower link's share
//! (`toggle.lower_link_knee_share`); at the ram the ram, the die (payload) and the rest of the lower link. So
//! J(q) = J_crank + m_pin r^2 + (m_up a^2 / 3 + m_knee a^2) phi'^2 + m_x x'^2, its speed term
//! ((m_up a^2 / 3 + m_knee a^2) phi' phi'' + m_x x' x'') q'^2, and V = g (m_pin z_P - (m_knee a + m_up a / 2) cos(phi)
//! - m_x x).
//!
//! The process force (effects.process_force) is a table over the ram's distance from the bottom dead centre
//! (`process.distance_m`, `process.force_n`), pushing the ram up while it moves down or stands, and fading out over
//! `process.smoothing_m_s` as it rises (the part springs back at once): a forming force that holds through a dwell at
//! the dead centre. The frame stretches under it as a spring in series (effects.frame_stretch,
//! `frame.stretch_stiffness_n_m` = k): the ram stands F / k short of where the links put it, so the force is the root
//! of F = table(d + F / k), d the links' distance from the dead centre; on a segment of the table from (d_i, F_i) of
//! slope s_i, F = (F_i + s_i (d - d_i)) / (1 - s_i / k). Its torque at the crank is -F x'.
//!
//! Signals: the ram's height above the bottom dead centre (with the frame's stretch), its speed and acceleration, the
//! ratio x', the press force, the force capacity at the pose and its use, the frame's stretch, the forces of the upper
//! and lower link (compression positive; the links and their pins are two-force members, so the pins carry them) and
//! of the rod, and the inertia J(q) at the crank. Verdicts: "press-capacity" (the press force within the capacity,
//! min(`ratings.rated_press_force_n`, tau_max / |x'|), tau_max the drive's peak torque through the gearbox's ratio and
//! efficiency, at most `ratings.gearbox_max_torque_nm`), "upper-link-force", "lower-link-force"
//! (`ratings.link_max_force_n`), "rod-force" (`ratings.rod_max_force_n`), "frame-deflection"
//! (`ratings.frame_max_deflection_m`).

use crate::crank::slider_motion;
use crate::pin::{self, Pin, gap};
use crate::{Table, axis, gravity, machine, master, payload};
use sim_components::cam::Cam;
use sim_components::chain::Mechanism;
use sim_components::joint::RotaryJoint;
use sim_components::transmission::BallScrew;
use sim_core::{CamMaster, Config, ConfigError, Label, Machine, Part, RatingCheck, Scene, Shape, SignalInfo};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// What pushes the knee.
pub enum Knee {
    /// A crank of radius r, at the angle t0 (from the scene's x towards z) at the dead centre, through a rod of length c.
    /// `branch`: the crank's assembly for the inverse, the sign of the angle from C-K to C-P.
    Crank { r: f64, c: f64, t0: f64, branch: f64 },
    /// The nut of a ball screw, `reach` from the trunnion at the dead centre, where its travel is `dead_centre`, m.
    Screw { screw: Box<BallScrew>, reach: f64, dead_centre: f64, required_life: Option<f64> },
}

pub struct TogglePress {
    /// Upper and lower link, m.
    pub a: f64,
    pub b: f64,
    pub knee_drive: Knee,
    /// The crank's centre or the screw's trunnion (x, z), m, the top pivot at the origin.
    pub centre: [f64; 2],
    /// What turns about `centre`: the crank with the rod's crank end at the pin, or the housing with motor and screw.
    /// Its mass off that axis, how far off, and its inertia about it.
    pub m_swing: f64,
    pub swing_lever: f64,
    pub j_swing: f64,
    /// The upper link, a uniform bar.
    pub m_upper: f64,
    /// At the knee: the rod's other end and the lower link's share.
    pub m_knee: f64,
    /// The ram and the lower link's rest, the die (payload) apart.
    pub m_ram: f64,
    pub payload: f64,
    /// The share of the payload carried (`Machine::set_payload_share`), 0 to 1.
    pub payload_share: f64,
    pub g: f64,
    pub(crate) process: Option<Table>,
    /// The process force fades out over this ram speed upwards, m/s.
    pub smoothing: f64,
    /// The frame's stiffness under the press force, N/m; `None` with effects.frame_stretch off (a rigid frame).
    pub frame: Option<f64>,
    /// What the drive can put on the crank (N m) or the nut (N): its peak torque through the gearbox, and the screw.
    pub drive_force: f64,
    /// What the frame and the links are rated for, N.
    pub rated_force: f64,
    pub cam: Option<(Cam, CamMaster)>,
    /// `toggle/pin_worn`, where the config asks for it.
    pin: Option<Pin>,
    /// Limits of the link, rod and frame checks (infinite: no check).
    limits: [f64; 3],
}

/// The linkage at a crank angle or a nut's travel: the far end of what pushes the knee (the crank's pin, the trunnion) and
/// the knee (x, z), the upper link's angle and its two rates over q, the ram x, x', x'', and the angle of what turns
/// about `TogglePress::centre` (the crank's t, the screw's alpha) with its rates.
#[derive(Debug, Clone, Copy)]
pub struct Pose {
    pub pin: [f64; 2],
    pub knee: [f64; 2],
    pub phi: [f64; 3],
    pub x: [f64; 3],
    pub swing: [f64; 3],
}

pub fn build(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let joint = RotaryJoint::from_config(cfg)?;
    let press = TogglePress::from_config(cfg)?;
    // The four-bar must close over the whole of the joint's range, and keep away from its own dead points (rod and upper
    // link in line), where phi' would have no bound.
    for k in 0..=400 {
        let q = joint.range.0 + (joint.range.1 - joint.range.0) * k as f64 / 400.0;
        let p = press.pose(q);
        if !(p.phi[1].is_finite() && p.x[0].is_finite() && p.phi[1].abs() < 50.0) {
            return Err(ConfigError::Invalid("crank.radius_m".into()));
        }
    }
    let q = axis(cfg, "crank", "axis-crank", "rad", joint.range)?;
    machine(cfg, press, (joint, None, "rad"), q, false)
}

/// The screw-driven form.
pub fn build_screw(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let mut joint = RotaryJoint::linear_from_config(cfg)?;
    let press = TogglePress::screw_from_config(cfg)?;
    let Knee::Screw { screw, reach, dead_centre, .. } = &press.knee_drive else { unreachable!() };
    let invalid = |key: &str| Err(ConfigError::Invalid(key.into()));
    if *dead_centre > joint.range.1 {
        return invalid("toggle.travel_at_dead_centre_m");
    }
    // The nut stays on the shaft and beyond the trunnion.
    if reach - dead_centre <= 0.0 {
        return invalid("toggle.trunnion_distance_m");
    }
    if screw.length < reach - dead_centre + joint.range.1 {
        return invalid("screw.length_m");
    }
    // The links must reach the knee over the whole stroke, away from where the screw lies in line with the upper link.
    let mut lightest = f64::INFINITY;
    for k in 0..=400 {
        let q = joint.range.1 * k as f64 / 400.0;
        let p = press.pose(q);
        if !(p.phi[1].is_finite() && p.x[0].is_finite() && p.phi[1].abs() * press.a < 10.0) {
            return invalid("toggle.trunnion_distance_m");
        }
        lightest = lightest.min(press.inertia(q));
    }
    screw.converter(screw.softest_position()).apply_to(cfg, &mut joint, lightest)?;
    if cfg.bool("effects.joint_friction")? {
        // The nut's preload drags like friction, as a force at the nut (as on the screw axis).
        let drag = screw.preload_torque() * screw.ratio();
        joint.friction.coulomb += drag;
        if joint.friction.presliding > 0.0 {
            joint.friction.stiction += drag;
        }
    }
    let lever = 1.0 / screw.ratio();
    let q = axis(cfg, "nut", "axis-nut", "m", joint.range)?;
    machine(cfg, press, (joint, Some(lever), "m"), q, false)
}

/// The angle between C-K and C-P where a rod of length c reaches K from the circle of the crank r.
fn crank_delta(r: f64, c: f64, to_knee: [f64; 2]) -> f64 {
    let e = to_knee[0].hypot(to_knee[1]);
    ((r * r + e * e - c * c) / (2.0 * r * e)).acos()
}

fn dot(u: [f64; 2], v: [f64; 2]) -> f64 {
    u[0] * v[0] + u[1] * v[1]
}

/// A share of a mass, 0 to 1.
fn share(cfg: &Config, key: &str) -> Result<f64, ConfigError> {
    let s = cfg.non_negative(key)?;
    if s > 1.0 { Err(ConfigError::Invalid(key.into())) } else { Ok(s) }
}

/// What the drive gives behind its gearbox, N m: the peak torque through it, at most what the gearbox takes.
fn output_torque(cfg: &Config) -> Result<f64, ConfigError> {
    let torque =
        cfg.positive("drive.peak_torque_nm")? * cfg.positive("gearbox.ratio")? * cfg.positive("gearbox.efficiency")?;
    Ok(match cfg.get("ratings.gearbox_max_torque_nm") {
        Ok(_) => torque.min(cfg.positive("ratings.gearbox_max_torque_nm")?),
        Err(_) => torque,
    })
}

impl TogglePress {
    pub fn from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let a = cfg.positive("toggle.upper_link_m")?;
        let (r, c) = (cfg.positive("crank.radius_m")?, cfg.positive("rod.length_m")?);
        let rod_share = share(cfg, "rod.crank_end_share")?;
        let rod = cfg.non_negative("rod.mass_kg")?;
        let t0 = cfg.f64("crank.angle_at_dead_centre_deg")?.to_radians();
        if !(0.0..PI).contains(&t0) || t0 == 0.0 {
            return Err(ConfigError::Invalid("crank.angle_at_dead_centre_deg".into()));
        }
        let centre = [c - r * t0.cos(), -a - r * t0.sin()];
        // The crank's assembly: the side of C-K that puts the crank at t0 with the links stretched.
        let to_knee = [-centre[0], -a - centre[1]];
        let (gamma, delta) = (to_knee[1].atan2(to_knee[0]), crank_delta(r, c, to_knee));
        let wrap = |x: f64| (x + PI).rem_euclid(TAU) - PI;
        let branch = if wrap(gamma + delta - t0).abs() < wrap(gamma - delta - t0).abs() { 1.0 } else { -1.0 };
        let m_pin = rod_share * rod;
        let mut press = Self::links(
            cfg,
            Knee::Crank { r, c, t0, branch },
            centre,
            [m_pin, r, cfg.positive("crank.inertia_kgm2")? + m_pin * r * r],
            (1.0 - rod_share) * rod,
            cfg.positive("crank.strokes_per_min")?,
        )?;
        press.drive_force = output_torque(cfg)?;
        Ok(press)
    }

    pub fn screw_from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let a = cfg.positive("toggle.upper_link_m")?;
        let (reach, screw) = (cfg.positive("toggle.trunnion_distance_m")?, BallScrew::from_config(cfg)?);
        let swing = [
            cfg.non_negative("toggle.screw_swing_mass_kg")?,
            cfg.f64("toggle.screw_swing_centre_m")?,
            cfg.non_negative("toggle.screw_swing_inertia_kgm2")?,
        ];
        // No body has less inertia about an axis than its mass at its centre.
        if swing[2] < swing[0] * swing[1] * swing[1] {
            return Err(ConfigError::Invalid("toggle.screw_swing_inertia_kgm2".into()));
        }
        let drive_force = (output_torque(cfg)? * screw.ratio() * screw.efficiency)
            .min(screw.allowed_static_force())
            .min(screw.allowed_buckling_force());
        let knee = Knee::Screw {
            screw: Box::new(screw),
            reach,
            dead_centre: cfg.positive("toggle.travel_at_dead_centre_m")?,
            required_life: cfg.positive("ratings.required_life_h").ok(),
        };
        let nut = cfg.non_negative("toggle.nut_mass_kg")?;
        let mut press = Self::links(cfg, knee, [reach, -a], swing, nut, cfg.positive("toggle.strokes_per_min")?)?;
        press.drive_force = drive_force;
        Ok(press)
    }

    /// The links, the ram, the frame and the process of either form: `swing` the mass, its lever and the inertia about
    /// `centre`, `at_knee` the drive's mass at the knee.
    fn links(
        cfg: &Config,
        knee_drive: Knee,
        centre: [f64; 2],
        [m_swing, swing_lever, j_swing]: [f64; 3],
        at_knee: f64,
        strokes_per_min: f64,
    ) -> Result<Self, ConfigError> {
        let (a, b) = (cfg.positive("toggle.upper_link_m")?, cfg.positive("toggle.lower_link_m")?);
        if b < a {
            return Err(ConfigError::Invalid("toggle.lower_link_m".into()));
        }
        let (knee_share, lower) =
            (share(cfg, "toggle.lower_link_knee_share")?, cfg.non_negative("toggle.lower_link_mass_kg")?);
        let cam = Cam::from_config(cfg, "cam")?;
        let master = master(cfg, cam.period * strokes_per_min / 60.0, cam.period)?;
        Ok(TogglePress {
            a,
            b,
            knee_drive,
            centre,
            m_swing,
            swing_lever,
            j_swing,
            m_upper: cfg.non_negative("toggle.upper_link_mass_kg")?,
            m_knee: at_knee + knee_share * lower,
            m_ram: cfg.positive("ram.mass_kg")? + (1.0 - knee_share) * lower,
            payload: payload(cfg)?,
            payload_share: 1.0,
            g: gravity(cfg)?,
            process: if cfg.bool("effects.process_force")? {
                Some(Table::from_config(cfg, "process.distance_m", "process.force_n")?)
            } else {
                None
            },
            smoothing: cfg.positive("process.smoothing_m_s")?,
            frame: if cfg.bool("effects.frame_stretch")? {
                Some(cfg.positive("frame.stretch_stiffness_n_m")?)
            } else {
                None
            },
            drive_force: 0.0,
            rated_force: cfg.positive("ratings.rated_press_force_n")?,
            cam: master.map(|m| (cam, m)),
            pin: Pin::from_config(cfg, "pin_worn")?,
            limits: ["link_max_force_n", "rod_max_force_n", "frame_max_deflection_m"]
                .map(|k| cfg.f64(&format!("ratings.{k}")).unwrap_or(f64::INFINITY)),
        })
    }

    /// The linkage at the crank angle or the nut's travel q (the module's formulas); NaN where it does not close.
    pub fn pose(&self, q: f64) -> Pose {
        let a = self.a;
        // The end that pushes the knee with its rates, its distance from the knee and that one's rate.
        let (pin, pq, pqq, c, cq) = match self.knee_drive {
            Knee::Crank { r, c, t0, .. } => {
                let (s, co) = (t0 + q).sin_cos();
                let pin = [self.centre[0] + r * co, self.centre[1] + r * s];
                (pin, [-r * s, r * co], [-r * co, -r * s], c, 0.0)
            }
            Knee::Screw { reach, dead_centre, .. } => (self.centre, [0.0; 2], [0.0; 2], reach - dead_centre + q, 1.0),
        };
        let d = pin[0].hypot(pin[1]);
        let phi = pin[1].atan2(pin[0]) - ((a * a + d * d - c * c) / (2.0 * a * d)).acos() + FRAC_PI_2;
        let (sp, cp) = phi.sin_cos();
        let knee = [a * sp, -a * cp];
        let (kp, kpp) = ([a * cp, a * sp], [-a * sp, a * cp]);
        let dk = [knee[0] - pin[0], knee[1] - pin[1]];
        let den = dot(dk, kp);
        let phi1 = (dot(dk, pq) + c * cq) / den;
        let e = [kp[0] * phi1 - pq[0], kp[1] * phi1 - pq[1]];
        let phi2 =
            -(dot(e, e) + dot(dk, [kpp[0] * phi1 * phi1 - pqq[0], kpp[1] * phi1 * phi1 - pqq[1]]) - cq * cq) / den;
        let [x, xp, xpp] = slider_motion(a, self.b, phi);
        let swing = match self.knee_drive {
            Knee::Crank { t0, .. } => [t0 + q, 1.0, 0.0],
            Knee::Screw { .. } => {
                let cross = |v: [f64; 2]| dk[0] * v[1] - dk[1] * v[0];
                let kq = kp.map(|k| k * phi1);
                let kqq = [kpp[0] * phi1 * phi1 + kp[0] * phi2, kpp[1] * phi1 * phi1 + kp[1] * phi2];
                let rate = cross(kq) / (c * c);
                [dk[1].atan2(dk[0]), rate, cross(kqq) / (c * c) - 2.0 * rate / c]
            }
        };
        Pose { pin, knee, phi: [phi, phi1, phi2], x: [x, xp * phi1, xpp * phi1 * phi1 + xp * phi2], swing }
    }

    /// The inverse: the crank angle or the nut's travel that puts the ram (the links, without the frame's stretch) `distance` above the
    /// bottom dead centre, before the dead centre (`before`, phi > 0) or after it; `None` beyond the links' reach or the
    /// crank's.
    pub fn joint_at(&self, distance: f64, before: bool) -> Option<f64> {
        let (a, b) = (self.a, self.b);
        let x = a + b - distance;
        let cos = (a * a + x * x - b * b) / (2.0 * a * x);
        if !(distance >= 0.0 && x > b - a && cos.abs() <= 1.0 + 1e-12) {
            return None;
        }
        let cos = cos.clamp(-1.0, 1.0);
        let phi = if before { cos.acos() } else { -cos.acos() };
        let knee = [a * phi.sin(), -a * phi.cos()];
        let to_knee = [knee[0] - self.centre[0], knee[1] - self.centre[1]];
        match self.knee_drive {
            Knee::Crank { r, c, t0, branch } => {
                let delta = crank_delta(r, c, to_knee);
                let t = to_knee[1].atan2(to_knee[0]) + branch * delta;
                delta.is_finite().then(|| (t - t0 + PI).rem_euclid(TAU) - PI)
            }
            Knee::Screw { reach, dead_centre, .. } => Some(to_knee[0].hypot(to_knee[1]) - reach + dead_centre),
        }
    }

    fn m_x(&self) -> f64 {
        self.m_ram + self.payload_share * self.payload
    }

    /// What the knee and the upper link put in J: m_up a^2 / 3 + m_knee a^2.
    fn j_knee(&self) -> f64 {
        (self.m_upper / 3.0 + self.m_knee) * self.a * self.a
    }

    /// J(q): what the crank or the nut feels of crank and pin (motor and screw swinging), links, knee and ram.
    pub fn inertia(&self, q: f64) -> f64 {
        let p = self.pose(q);
        self.j_swing * p.swing[1] * p.swing[1] + self.j_knee() * p.phi[1] * p.phi[1] + self.m_x() * p.x[1] * p.x[1]
    }

    /// The torque the crank (the thrust the nut) needs to hold the ram force `force` at q against nothing else: F x'.
    pub fn holding_torque(&self, q: f64, force: f64) -> f64 {
        force * self.pose(q).x[1]
    }

    /// The force the press can give at q: the rated force, or less where the drive's torque through the ratio gives less.
    pub fn capacity(&self, q: f64) -> f64 {
        let ratio = self.pose(q).x[1].abs();
        if ratio * self.rated_force <= self.drive_force { self.rated_force } else { self.drive_force / ratio }
    }

    /// The press force at the links' distance `d` from the bottom dead centre, before the motion's share: the root of
    /// F = table(d + F / k), segment by segment of the table (linear there: F = (v_i + s_i (d - d_i)) / (1 - s_i / k)).
    pub fn press_force_at(&self, d: f64) -> f64 {
        let Some(table) = &self.process else { return 0.0 };
        let Some(k) = self.frame else { return table.at(d) };
        if table.at.len() < 2 {
            return table.at(d + table.value[0] / k).min(table.value[0]);
        }
        for i in 0..table.at.len() - 1 {
            let (a0, a1, v0, v1) = (table.at[i], table.at[i + 1], table.value[i], table.value[i + 1]);
            let slope = (v1 - v0) / (a1 - a0);
            let f = (v0 + slope * (d - a0)) / (1.0 - slope / k);
            let u = d + f / k;
            if f >= 0.0 && u >= a0 && u <= a1 {
                return f;
            }
        }
        0.0
    }

    /// The press force on the ram (pushing it up) and the frame's stretch at q and the crank's speed: the table's force
    /// while the ram moves down or stands, fading out as it rises.
    pub fn press_force(&self, q: f64, speed: f64) -> (f64, f64) {
        if self.process.is_none() {
            return (0.0, 0.0);
        }
        let p = self.pose(q);
        self.press_at(p.x[0], p.x[1] * speed)
    }
    /// The same with the ram at x and its speed.
    fn press_at(&self, x: f64, speed: f64) -> (f64, f64) {
        if self.process.is_none() {
            return (0.0, 0.0);
        }
        let share = (1.0 + speed / self.smoothing).clamp(0.0, 1.0);
        let force = self.press_force_at(self.a + self.b - x) * share;
        (force, self.frame.map_or(0.0, |k| force / k))
    }

    /// The pin at the ram, once it is worn.
    fn worn(&self) -> Option<&Pin> {
        self.pin.as_ref().filter(|p| p.free)
    }

    /// The forces of the upper link, the lower link and the rod or the screw (compression positive), N, at the joint's
    /// position, speed and acceleration. The ram along z: C_b w / b = m_x x'' + F - m_x g (w = x - a cos(phi)). The upper link about O:
    /// across the link at the knee it pushes T = (-m_up g a sin(phi) / 2 - J_up phi'') / a; the knee:
    /// m_knee K'' = C_a u_a + T n_a - C_b u_b + C_rod u_rod + m_knee g, solved for C_a and C_rod. The screw's housing is
    /// carried by the nut beside the trunnion: the knee pushes it across the screw with
    /// S = (J_s alpha'' + m_s g l_s cos(alpha)) / l, and feels -S n.
    pub fn link_forces(&self, q: f64, speed: f64, acc: f64) -> [f64; 3] {
        let p = self.pose(q);
        let (force, _) = self.press_force(q, speed);
        let ram_acc = p.x[2] * speed * speed + p.x[1] * acc;
        self.link_forces_under(self.m_x() * (ram_acc - self.g) + force, q, speed, acc)
    }
    /// The same from the joints, with what a worn pin gives the ram.
    fn links_now(&self, q: &[f64], qd: &[f64], qdd: &[f64]) -> [f64; 3] {
        let ([g, gd, _], [at, speed, acc]) = (gap(q, qd, &[]), [q[0], qd[0], qdd[0]]);
        match self.worn() {
            Some(pin) => self.link_forces_under(pin.hold(self.m_x(), g, gd)[0], at, speed, acc),
            None => self.link_forces(at, speed, acc),
        }
    }
    /// The same with the lower link's push on the ram along the guide, C_b w / b.
    fn link_forces_under(&self, push: f64, q: f64, speed: f64, acc: f64) -> [f64; 3] {
        let (a, b) = (self.a, self.b);
        let p = self.pose(q);
        let (sp, cp) = p.phi[0].sin_cos();
        let w = p.x[0] - a * cp;
        let lower = push * b / w;
        let (phi_v, phi_a) = (p.phi[1] * speed, p.phi[2] * speed * speed + p.phi[1] * acc);
        let across = (-self.m_upper * self.g * a * sp / 2.0 - self.m_upper * a * a / 3.0 * phi_a) / a;
        let knee_acc = [a * cp * phi_a - a * sp * phi_v * phi_v, a * sp * phi_a + a * cp * phi_v * phi_v];
        let (ua, na) = ([sp, -cp], [cp, sp]);
        let ub = [-a * sp / b, -w / b];
        let (length, swung) = match self.knee_drive {
            Knee::Crank { c, .. } => (c, 0.0),
            Knee::Screw { .. } => {
                let l = (p.knee[0] - p.pin[0]).hypot(p.knee[1] - p.pin[1]);
                let turn = p.swing[2] * speed * speed + p.swing[1] * acc;
                let weight = self.m_swing * self.g * self.swing_lever * p.swing[0].cos();
                (l, (self.j_swing * turn + weight) / l)
            }
        };
        let ur = [(p.knee[0] - p.pin[0]) / length, (p.knee[1] - p.pin[1]) / length];
        let nr = [-ur[1], ur[0]];
        let rhs: Vec<f64> = (0..2)
            .map(|k| {
                self.m_knee * (knee_acc[k] + if k == 1 { self.g } else { 0.0 }) - across * na[k]
                    + lower * ub[k]
                    + swung * nr[k]
            })
            .collect();
        let det = ua[0] * ur[1] - ua[1] * ur[0];
        let upper = (rhs[0] * ur[1] - rhs[1] * ur[0]) / det;
        let rod = (ua[0] * rhs[1] - ua[1] * rhs[0]) / det;
        [upper, lower, rod]
    }

    /// The rod, the crank with its motor and gearbox, and the motor's speed; the bed is at the height `bottom`.
    fn crank_scene(&self, p: &Pose, r: f64, bottom: f64, (rotor, speed): (f64, f64), out: &mut Scene) {
        use crate::draw::*;
        let at = |v: [f64; 2], y: f64| [v[0], y, v[1]];
        let (centre, turn) = (at(self.centre, 0.0), p.swing[0]);
        out.parts.push(Part::new(
            "rod",
            Shape::Segment { to: at(p.knee, -0.026), width: 0.022 },
            at(p.pin, -0.026),
            [0.6, 0.6, 0.64],
        ));
        for (v, span) in [(p.pin, [-0.042, 0.02]), (p.knee, [-0.042, -0.03])] {
            out.parts.push(shaft("pin", v, span, if v == p.pin { 0.009 } else { 0.011 }, 0.0).seen());
        }
        let disc = Shape::Cylinder { radius: 1.25 * r, length: 0.02 };
        out.parts.push(Part::new("crank", disc, at(self.centre, 0.01), DISC).turned(turn));
        let middle = [(centre[0] + p.pin[0]) / 2.0, -0.002, (centre[2] + p.pin[1]) / 2.0];
        let arm = Shape::Box { size: [r, 0.004, 0.2 * r] };
        out.parts.push(Part::new("crank-arm", arm, middle, BLACK).turned(turn));
        out.parts.push(shaft("crank-shaft", self.centre, [0.02, 0.1], 0.016, turn));
        let edge = [[0.2, 0.28, bottom + 0.1], [0.2, 0.3, bottom + 0.002]];
        motor_behind(&mut out.parts, [centre[0], 0.1, centre[2]], rotor, &edge);
        out.labels.push(Label {
            pos: [centre[0], 0.0, centre[2] + 1.25 * r + 0.08],
            owner_key: "motor-joint-1",
            value: speed * 60.0 / TAU,
            unit_key: "unit-rpm",
            decimals: 0,
        });
    }

    /// The screw from its housing through the nut at the knee, in front of the links, the motor behind the housing, which
    /// swings on the trunnion, and the motor's speed; the bed is at the height `bottom`.
    fn screw_scene(&self, p: &Pose, screw: &BallScrew, bottom: f64, (rotor, speed): (f64, f64), out: &mut Scene) {
        use crate::draw::*;
        use sim_core::draw::{self, Motor, add, apply, facing};
        const FRONT: f64 = -0.045;
        let (s, c) = p.swing[0].sin_cos();
        let up = [0.0, 0.0, 1.0];
        let (along, back) = (facing([c, 0.0, s], up), facing([-c, 0.0, -s], up));
        // A point `way` along the screw from the trunnion, `over` above its axis.
        let at = |way: f64, over: f64| add([self.centre[0], FRONT, self.centre[1]], apply(&along, [0.0, way, over]));
        let (radius, length) = (0.5 * screw.nominal_diameter, screw.length);
        let nut_at = (p.knee[0] - self.centre[0]).hypot(p.knee[1] - self.centre[1]);
        let turn = TAU * nut_at / screw.lead;
        let shape = Shape::Screw { radius, length, lead: screw.lead };
        out.parts.push(Part::new("screw", shape, at(0.5 * length, 0.0), STEEL).facing(along).turned(turn));
        let nut = Shape::Cylinder { radius: 1.6 * radius, length: 0.05 };
        out.parts.push(Part::new("nut", nut, at(nut_at, 0.0), [0.5, 0.52, 0.55]).facing(along));
        let housing = Shape::Box { size: [0.08, 0.07, 0.08] };
        out.parts.push(Part::new("trunnion", housing, at(0.0, 0.0), DISC).facing(along));
        out.parts.push(shaft("trunnion-shaft", self.centre, [FRONT - 0.055, 0.09], 0.014, 0.0).seen());
        draw::coupling(&mut out.parts, &along, at(-0.06, 0.0), 1.3 * radius, 0.04, turn);
        for over in [-0.036, 0.036] {
            let strut = Shape::Box { size: [0.07, 0.05, 0.008] };
            out.parts.push(Part::new("motor-bracket", strut, at(-0.06, over), DISC).facing(along).seen());
        }
        // Seen from the nut it turns the screw clockwise as the nut goes out.
        let motor = Motor { size: [0.09, 0.14, 0.09], gearbox: None, rotor, reversed: true, color: [0.9, 0.45, 0.1] };
        draw::motor(&mut out.parts, motor, &back, at(-0.085, 0.0));
        let x = self.centre[0] + 0.24;
        let edge = [[x, 0.15, self.centre[1]], [x, 0.2, bottom + 0.1], [x, 0.22, bottom + 0.002]];
        draw::motor_cable(&mut out.parts, &[&motor.plug(&back, at(-0.085, 0.0))[..], &edge].concat());
        out.labels.push(Label {
            pos: at(-0.12, 0.13),
            owner_key: "motor-joint-1",
            value: speed * 60.0 / TAU,
            unit_key: "unit-rpm",
            decimals: 0,
        });
    }
}

impl Mechanism for TogglePress {
    /// In the scene's frame: the crank turning about -y with the rod's crank end at the pin, the upper link a bar turning
    /// about the top pivot (about -y as phi grows), the knee's and the ram's masses, the rotor about the crank's axis; the
    /// press force pushing the ram up. Or the screw's housing swinging about its trunnion, motor and screw turning along it.
    fn frame_momentum(&self, q: &[f64], qd: &[f64], rotor_spin: &[f64]) -> Option<sim_core::FrameMomentum> {
        use sim_components::base::{add_point, add_spin};
        let (p, w) = (self.pose(q[0]), qd[0]);
        let at = |v: [f64; 2]| [v[0], 0.0, v[1]];
        let [g, gd, _] = gap(q, qd, &[]);
        let (ram, ram_v) = (-(p.x[0] + g), -(p.x[1] * w + gd));
        let (force, _) = self.press_at(-ram, -ram_v);
        let mut f = sim_core::FrameMomentum {
            gravity: [0.0, 0.0, -self.g],
            external: [0.0, 0.0, force],
            external_at: [0.0, 0.0, ram],
            ..Default::default()
        };
        let ((s, c), l, turn) = (p.swing[0].sin_cos(), self.swing_lever, p.swing[1] * w);
        let off_axis = [self.centre[0] + l * c, self.centre[1] + l * s];
        add_point(&mut f, self.m_swing, at(off_axis), [-l * s * turn, 0.0, l * c * turn]);
        let phi_v = p.phi[1] * w;
        let knee_v = [self.a * p.phi[0].cos() * phi_v, 0.0, self.a * p.phi[0].sin() * phi_v];
        add_point(&mut f, self.m_knee, at(p.knee), knee_v);
        add_point(&mut f, self.m_upper, at([p.knee[0] / 2.0, p.knee[1] / 2.0]), knee_v.map(|v| v / 2.0));
        add_spin(&mut f, [0.0, -1.0, 0.0], self.m_upper * self.a * self.a / 12.0, phi_v);
        add_point(&mut f, self.m_x(), [0.0, 0.0, ram], [0.0, 0.0, ram_v]);
        add_spin(&mut f, [0.0, -1.0, 0.0], self.j_swing - self.m_swing * l * l, turn);
        match self.knee_drive {
            Knee::Crank { .. } => f.angular[1] -= rotor_spin[0],
            Knee::Screw { .. } => {
                f.angular[0] += rotor_spin[0] * c;
                f.angular[2] += rotor_spin[0] * s;
            }
        }
        Some(f)
    }
    fn dynamics(&self, q: &[f64], qd: &[f64], mass: &mut [f64], bias: &mut [f64]) {
        let p = self.pose(q[0]);
        mass[0] = self.inertia(q[0]);
        let gravity = self.g
            * (-self.m_x() * p.x[1]
                + (self.m_knee + self.m_upper / 2.0) * self.a * p.phi[0].sin() * p.phi[1]
                + self.m_swing * self.swing_lever * p.swing[0].cos() * p.swing[1]);
        let rise =
            self.j_knee() * p.phi[1] * p.phi[2] + self.m_x() * p.x[1] * p.x[2] + self.j_swing * p.swing[1] * p.swing[2];
        bias[0] = rise * qd[0] * qd[0] + gravity;
        if self.pin.is_some() {
            let ([g, gd, _], m, [x, x1, x2]) = (gap(q, qd, &[]), self.m_x(), p.x);
            let own = self.worn().map(|pin| {
                let process = self.press_at(x + g, x1 * qd[0] + gd).0;
                [process - m * self.g, process, pin.hold(m, g, gd)[0]]
            });
            pin::on_its_own(mass, bias, [m, x1, x2], qd[0], own);
        }
    }
    crate::pin::pin_joint!("toggle", "pin_worn", "group-toggle");
    fn potential(&self, q: &[f64]) -> f64 {
        let p = self.pose(q[0]);
        let pin = self.worn().map_or(0.0, |pin| pin.hold(self.m_x(), q[1], 0.0)[1]);
        self.g
            * (self.m_swing * (self.centre[1] + self.swing_lever * p.swing[0].sin())
                - (self.m_knee + self.m_upper / 2.0) * self.a * p.phi[0].cos()
                - self.m_x() * (p.x[0] + q.get(1).copied().unwrap_or(0.0)))
            + pin
    }
    fn set_payload_attached(&mut self, attached: bool) {
        self.payload_share = if attached { 1.0 } else { 0.0 };
    }
    fn set_payload_share(&mut self, share: f64) {
        self.payload_share = share;
    }
    /// The speed term of J(q) needs the feedforward's speed terms.
    fn tool_is_joints(&self) -> bool {
        false
    }
    fn has_process(&self) -> bool {
        self.process.is_some()
    }
    fn process_torque(&self, q: &[f64], qd: &[f64], out: &mut [f64]) {
        // (With a worn pin it acts on the ram's own joint, in `dynamics`.)
        if self.worn().is_none() {
            out[0] -= self.press_force(q[0], qd[0]).0 * self.pose(q[0]).x[1];
        }
    }
    fn process_power(&self, q: &[f64], qd: &[f64]) -> Option<f64> {
        let ([x, x1, _], [g, gd, _]) = (self.pose(q[0]).x, gap(q, qd, &[]));
        let v = x1 * qd[0] + gd;
        self.worn().map(|_| -self.press_at(x + g, v).0 * v)
    }
    fn cam(&self) -> Option<CamMaster> {
        self.cam.as_ref().map(|(_, m)| *m)
    }
    fn cam_at(&self, master: f64, out: &mut [[f64; 4]]) {
        if let Some((cam, _)) = &self.cam {
            out[0] = cam.at(master);
        }
    }
    fn cam_curve(&self) -> Option<sim_core::CamCurve> {
        let cam = self.cam.as_ref()?.0.clone();
        Some(std::sync::Arc::new(move |master, out: &mut [[f64; 4]]| out[0] = cam.at(master)))
    }

    fn signal_infos(&self) -> Vec<SignalInfo> {
        let (ratio, inertia) = match self.knee_drive {
            Knee::Crank { .. } => ("m/rad", ("crank.inertia", "group-crank", "quantity-reflected-inertia", "kg m²")),
            Knee::Screw { .. } => ("m/m", ("nut.mass", "group-axis-nut", "quantity-reflected-mass", "kg")),
        };
        let rod = match self.knee_drive {
            Knee::Crank { .. } => ("rod.force", "group-rod", "quantity-rod-force", "N"),
            Knee::Screw { .. } => ("screw.1.thrust", "group-screw", "quantity-screw-thrust", "N"),
        };
        let mut out: Vec<SignalInfo> = [
            ("ram.height", "group-ram", "quantity-height-above-bdc", "m"),
            ("ram.speed", "group-ram", "quantity-speed", "m/s"),
            ("ram.acceleration", "group-ram", "quantity-acceleration", "m/s²"),
            ("toggle.ratio", "group-toggle", "quantity-transmission-ratio", ratio),
            ("press.force", "group-process", "quantity-process-force", "N"),
            ("press.capacity", "group-process", "quantity-force-capacity", "N"),
            ("press.capacity_use", "group-process", "quantity-capacity-use", ""),
            ("frame.deflection", "group-frame", "quantity-frame-deflection", "m"),
            ("toggle.upper_link_force", "group-upper-link", "quantity-link-force", "N"),
            ("toggle.lower_link_force", "group-lower-link", "quantity-link-force", "N"),
            rod,
            inertia,
        ]
        .into_iter()
        .map(|(id, owner, quantity, unit)| SignalInfo::new(id, owner, quantity, unit))
        .collect();
        if let Knee::Screw { screw, .. } = &self.knee_drive {
            out.extend(screw.signal_infos("1", "group-screw"));
        }
        out
    }
    /// The signals along a crank motion without jerk.
    fn signals(&self, q: &[f64], qd: &[f64], qdd: &[f64], force: &[f64], out: &mut Vec<f64>) {
        self.signals_with_jerk(q, qd, qdd, &[0.0], force, out);
    }
    /// Where the press force fades as the ram rises, the frame's stretch follows the crank's speed, so the ram's
    /// acceleration follows the crank's jerk.
    fn reads_jerk(&self) -> bool {
        self.process.is_some() && self.frame.is_some()
    }
    fn signals_with_jerk(&self, q: &[f64], qd: &[f64], qdd: &[f64], qddd: &[f64], drive: &[f64], out: &mut Vec<f64>) {
        let p = self.pose(q[0]);
        let (mut force, mut stretch) = self.press_force(q[0], qd[0]);
        let capacity = self.capacity(q[0]);
        let [upper, lower, rod] = self.links_now(q, qd, qdd);
        // The frame's stretch changes with the angle and (where the force fades as the ram rises) with the speed.
        // (With a worn pin by the ram's own place and speed; what the ram's jerk adds where the force fades is left out then.)
        let own = self.worn().is_some();
        let at = |q: f64, w: f64| if own { self.press_at(q, w).1 } else { self.press_force(q, w).1 };
        let (h, crank, mut jerk) = (1e-7, q[0], qddd[0]);
        let ([g, gd, gdd], (mut q, mut w, mut a)) = (gap(q, qd, qdd), (q[0], qd[0], qdd[0]));
        let mut ram = [p.x[0], p.x[1] * w, p.x[2] * w * w + p.x[1] * a];
        if own {
            ram = [ram[0] + g, ram[1] + gd, ram[2] + gdd];
            (force, stretch) = self.press_at(ram[0], ram[1]);
            ([q, w, a], jerk) = (ram, 0.0);
        }
        let stretch_rate =
            (at(q + h, w) - at(q - h, w)) / (2.0 * h) * w + (at(q, w + h) - at(q, w - h)) / (2.0 * h) * a;
        // Its second derivative s_qq w^2 + 2 s_qw w a + s_ww a^2 + s_q a + s_w j (a wider step for the second
        // derivatives: these divide by its square); s_w is not zero where the force fades as the ram rises.
        let (k, s) = (1e-5, at(q, w));
        let stretch_acc = (at(q + k, w) - 2.0 * s + at(q - k, w)) / (k * k) * w * w
            + (at(q + k, w + k) - at(q + k, w - k) - at(q - k, w + k) + at(q - k, w - k)) / (2.0 * k * k) * w * a
            + (at(q, w + k) - 2.0 * s + at(q, w - k)) / (k * k) * a * a
            + (at(q + h, w) - at(q - h, w)) / (2.0 * h) * a
            + (at(q, w + h) - at(q, w - h)) / (2.0 * h) * jerk;
        out.extend([
            self.a + self.b - ram[0] + stretch,
            // The height is a + b - x + stretch, so its derivatives carry the minus sign of x (x is positive down).
            -ram[1] + stretch_rate,
            -ram[2] + stretch_acc,
            p.x[1],
            force,
            capacity,
            force / capacity,
            stretch,
            upper,
            lower,
            rod,
            self.inertia(crank),
        ]);
        if let Knee::Screw { screw, .. } = &self.knee_drive {
            screw.signals(w, drive[0], out);
        }
    }
    fn rating_checks(&self) -> Vec<RatingCheck> {
        let [link, rod, frame] = self.limits;
        let mut out = match &self.knee_drive {
            Knee::Crank { .. } => Vec::new(),
            Knee::Screw { screw, required_life, .. } => screw.rating_checks("1", 0, *required_life),
        };
        let rod = if out.is_empty() { rod } else { f64::INFINITY };
        // The press's capacity rests on its rated force: a share of 1 of it.
        let own = [
            ("press-capacity", "press.capacity_use", 1.0, Some("ratings.rated_press_force_n")),
            ("upper-link-force", "toggle.upper_link_force", link, Some("ratings.link_max_force_n")),
            ("lower-link-force", "toggle.lower_link_force", link, Some("ratings.link_max_force_n")),
            ("rod-force", "rod.force", rod, Some("ratings.rod_max_force_n")),
            ("frame-deflection", "frame.deflection", frame, Some("ratings.frame_max_deflection_m")),
        ]
        .into_iter()
        .filter(|(_, _, limit, _)| limit.is_finite())
        .map(|(check, signal, limit, key)| RatingCheck {
            check,
            signal: signal.into(),
            motor: None,
            limit,
            life: false,
            pair: None,
            limit_keys: key.into_iter().map(String::from).collect(),
        });
        out.extend(own);
        out
    }

    /// The frame, the links down to the ram in its guides, the die under it, and what pushes the knee.
    fn own_bodies(&self) -> Option<sim_core::OwnBodies> {
        // The knee joins both links and the rod or the screw's nut.
        let joints = vec![(0, 1), (1, 2), (2, 3), (3, 0), (3, 4), (0, 5), (5, 6), (6, 1), (6, 2), (0, 7), (7, 6)];
        Some((joints, |part, _| match part.id {
            "crown" | "bed" | "column" | "frame" | "gearbox" => Some(0),
            "upper-link" => Some(1),
            "lower-link" => Some(2),
            "ram" => Some(3),
            "payload" => Some(4),
            "crank" | "crank-arm" | "crank-shaft" => Some(5),
            "rod" | "nut" => Some(6),
            "screw" | "trunnion" => Some(7),
            _ => None,
        }))
    }
    fn collision_parts(&self) -> &'static [&'static str] {
        &["ram", "payload"]
    }

    /// What each link and the rod, or the screw along itself, pushes at both its ends, the guides on the ram, and the press force on it.
    fn forces(&self, moving: sim_components::chain::Moving, out: &mut Vec<sim_core::Arrow>) {
        let sim_components::chain::Moving { q, qd, qdd, .. } = moving;
        let p = self.pose(q[0]);
        let [g, gd, _] = gap(q, qd, &[]);
        let ([upper, lower, rod], x) = (self.links_now(q, qd, qdd), p.x[0] + g);
        let ((press, _), ram) = (self.press_at(x, p.x[1] * qd[0] + gd), [0.0, -x]);
        let mut put = |at: [f64; 2], force: [f64; 2], owner_key| {
            out.push(sim_core::Arrow { pos: [at[0], 0.0, at[1]], force: [force[0], 0.0, force[1]], owner_key });
        };
        let mut across = 0.0;
        for (from, to, push) in [([0.0; 2], p.knee, upper), (p.knee, ram, lower), (p.pin, p.knee, rod)] {
            let way = [to[0] - from[0], to[1] - from[1]];
            let force = way.map(|v| push * v / way[0].hypot(way[1]));
            put(to, force, "force-rod");
            put(from, force.map(|f| -f), "force-rod");
            if to == ram {
                across = force[0];
            }
        }
        put([0.0, ram[1] - 0.03], [-across, 0.0], "force-guide");
        put([0.0, ram[1] - 0.1], [0.0, press], "force-process");
    }
    /// Seen from the front: the crown with the top pivot, the two links to the ram between its guides, what pushes the knee
    /// (`crank_scene`, `screw_scene`); the bed below the ram's bottom dead centre. The frame's stretch lets the ram stand
    /// higher, as many times as the scene asks for.
    fn scene(&self, q: &[f64], rotors: &[f64], rotor_speeds: &[f64], out: &mut Scene) {
        use crate::draw::*;
        let (a, b) = (self.a, self.b);
        let p = self.pose(q[0]);
        let x = p.x[0] + q.get(1).copied().unwrap_or(0.0);
        let (_, stretch) = self.press_at(x, 0.0);
        let at = |v: [f64; 2], y: f64| [v[0], y, v[1]];
        let ram = -(x - out.exaggeration * stretch);
        out.tool = Some([0.0, 0.0, ram]);
        // The bed's top 5 mm below the die at the dead centre: the part's thickness.
        let bottom = -(a + b) - 0.13;
        out.parts.push(Part::new("crown", Shape::Box { size: [0.36, 0.2, 0.05] }, [0.0, 0.0, 0.05], GREY));
        out.parts.push(Part::new("bed", Shape::Box { size: [0.36, 0.2, 0.05] }, [0.0, 0.0, bottom], GREY));
        for (x, y) in [(-0.16, -0.08), (-0.16, 0.08), (0.16, -0.08), (0.16, 0.08)] {
            let column = Shape::Segment { to: [x, y, bottom], width: 0.03 };
            out.parts.push(Part::new("column", column, [x, y, 0.05], GREY));
        }
        // The ram's guides, held by the columns.
        let slides = [-(a + b) - 0.06, -(a + b) + 0.14];
        for x in [-0.075, 0.061] {
            out.parts.push(block("guide", [x, -0.03, slides[0]], [x + 0.014, 0.03, slides[1]], STEEL).seen());
        }
        for z in slides {
            for x in [-0.145, 0.075] {
                out.parts.push(block("guide-bracket", [x, 0.02, z - 0.01], [x + 0.07, 0.09, z + 0.01], GREY).seen());
            }
        }
        // The upper link in one plane, the lower one forked around it, the rod between: drawn one behind the other.
        out.parts.push(block("pivot-block", [-0.03, -0.045, -0.02], [0.03, 0.045, 0.026], GREY).seen());
        let upper = Shape::Segment { to: at(p.knee, 0.0), width: 0.03 };
        out.parts.push(Part::new("upper-link", upper, [0.0; 3], STEEL));
        let lower = Shape::Segment { to: [0.0, 0.0, ram], width: 0.028 };
        out.parts.push(Part::new("lower-link", lower, at(p.knee, 0.0), STEEL));
        for (v, span, radius) in
            [([0.0, 0.0], [-0.05, 0.05], 0.011), (p.knee, [-0.03, 0.022], 0.011), ([0.0, ram], [-0.055, 0.05], 0.011)]
        {
            out.parts.push(shaft("pin", v, span, radius, 0.0).seen());
        }
        // What pushes the knee turns on an arm of the frame.
        let [x, z] = self.centre;
        out.parts.push(block("frame", [0.14, 0.05, z - 0.05], [(x + 0.05).max(0.2), 0.09, z + 0.05], GREY));
        out.parts.push(Part::new("ram", Shape::Box { size: [0.12, 0.1, 0.06] }, [0.0, 0.0, ram - 0.03], DARK));
        if self.payload_share > 0.0 && self.payload > 0.0 {
            let die = Shape::Box { size: [0.08, 0.08, 0.04] };
            out.parts.push(Part::new("payload", die, [0.0, 0.0, ram - 0.08], LOAD));
        }
        match &self.knee_drive {
            Knee::Crank { r, .. } => self.crank_scene(&p, *r, bottom, (rotors[0], rotor_speeds[0]), out),
            Knee::Screw { screw, .. } => self.screw_scene(&p, screw, bottom, (rotors[0], rotor_speeds[0]), out),
        }
        out.labels.push(Label {
            pos: [0.15, 0.0, ram],
            owner_key: "group-ram",
            value: a + b - p.x[0] + stretch,
            unit_key: "unit-m",
            decimals: 5,
        });
    }
    fn scene_point(&self, tool: &[f64]) -> Option<[f64; 3]> {
        Some([0.0, 0.0, -self.pose(tool[0]).x[0]])
    }
}
