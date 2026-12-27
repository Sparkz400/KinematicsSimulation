//! Mechanical components: belt, guide friction, shaft friction, gearbox, torque ripple, tooth meshing, hard stops,
//! cable chain, holding brake.
//! Each reads its own parameters and its own switch from the config and knows no machine.

use sim_core::{Config, ConfigError};

type Result<T> = std::result::Result<T, ConfigError>;

/// The hand-set factor of effects.temperature. With effects.thermal_feedback it is not used: the temperatures then
/// come from `ThermalFeedback`.
fn temperature_scale(cfg: &Config, leaf: &str) -> Result<f64> {
    Ok(if cfg.bool("effects.temperature")? && !cfg.bool("effects.thermal_feedback")? {
        cfg.positive(&format!("temperature.{leaf}"))?
    } else {
        1.0
    })
}

// ---------------------------------------------------------------------------------------------
// Temperature feedback

pub(crate) const KELVIN: f64 = 273.15;

/// With effects.thermal_feedback: what the temperatures of the parts do to friction, gearbox losses and belt
/// stiffness. The config's values hold at `reference` (gearbox makers quote their no-load torque at 20 °C); the
/// machine stands in air at `ambient`, and a part is at ambient plus its rise (effects.part_heating; without it the
/// rises stay 0).
///
/// - Lubricant viscosity (Arrhenius/Andrade): nu(T) / nu_ref = exp(B (1/T - 1/T_ref)), T in K. A mineral oil of
///   viscosity index about 100 has B = 3470 K (ISO VG 32: 32 and 5.4 mm²/s at 40 and 100 °C) to 4730 K (VG 220:
///   220 and 19.4 mm²/s); VG 68 (68 and 8.7) gives 4000 K.
/// - Guide: its viscous coefficient follows the viscosity; Coulomb and stiction levels (rolling contact, seals)
///   stay as they are.
/// - Gearbox: a share s of its loss (1 - eta_ref) is churning and bearing drag, which follows the viscosity; the
///   rest, tooth friction, does not: 1 - eta = (1 - eta_ref) (1 - s + s nu / nu_ref).
/// - Gearbox with effects.gearbox_drag: its churning and bearing drag is the no-load running torque (`GearDrag`),
///   which follows the viscosity by its own law; the efficiency then is the teeth's alone, and s is taken as 0.
/// - Shaft seals: the motor shaft's Coulomb and breakaway levels (`ShaftFriction`) follow (nu / nu_ref)^m, m
///   `seal_viscosity_exponent`: a lip seal runs on a lubricant film whose shear grows with the viscosity, less than in
///   proportion.
/// - Belt: polyurethane loses modulus as it warms, but the steel cords carry EA: EA (1 - alpha (T - T_ref)), alpha a
///   few 1e-4 per K (steel's own modulus falls by about 2.5e-4 per K). The belt is taken at ambient: it has no loss
///   of its own in the model, and a stiffness that changed while running would change its stored energy.
#[derive(Debug, Clone)]
pub struct ThermalFeedback {
    /// K.
    pub ambient: f64,
    pub reference: f64,
    /// B of the viscosity law, K.
    pub viscosity_slope: f64,
    pub gearbox_viscous_share: f64,
    /// alpha, 1/K.
    pub belt_coefficient: f64,
    /// The gearbox's efficiency at the reference temperature (1 with effects.gearbox_efficiency off).
    pub efficiency: f64,
    /// m of the seals' law.
    pub seal_exponent: f64,
}

impl ThermalFeedback {
    /// `None` with the effect off.
    pub fn from_config(cfg: &Config) -> Result<Option<Self>> {
        if !cfg.bool("effects.thermal_feedback")? {
            return Ok(None);
        }
        let celsius = |leaf: &str| -> Result<f64> {
            let t = cfg.f64(&format!("thermal_feedback.{leaf}"))? + KELVIN;
            if t > 0.0 { Ok(t) } else { Err(ConfigError::Invalid(format!("thermal_feedback.{leaf}"))) }
        };
        let share = cfg.non_negative("thermal_feedback.gearbox_viscous_loss_share")?;
        if share > 1.0 {
            return Err(ConfigError::Invalid("thermal_feedback.gearbox_viscous_loss_share".into()));
        }
        Ok(Some(Self {
            ambient: celsius("ambient_c")?,
            reference: celsius("reference_c")?,
            viscosity_slope: cfg.non_negative("thermal_feedback.viscosity_slope_k")?,
            gearbox_viscous_share: if cfg.bool("effects.gearbox_drag")? { 0.0 } else { share },
            belt_coefficient: cfg.f64("thermal_feedback.belt_stiffness_coefficient_1_k")?,
            efficiency: Gearbox::configured_efficiency(cfg)?,
            seal_exponent: cfg.non_negative("thermal_feedback.seal_viscosity_exponent")?,
        }))
    }

    /// nu / nu_ref of a lubricant `rise` above ambient.
    pub fn viscosity_factor(&self, rise: f64) -> f64 {
        (self.viscosity_slope * (1.0 / (self.ambient + rise) - 1.0 / self.reference)).exp()
    }

    /// The gearbox's efficiency `rise` above ambient. Not below 0.01: a gearbox far below its reference temperature
    /// would otherwise lose more than it transmits.
    pub fn gearbox_efficiency(&self, rise: f64) -> f64 {
        let s = self.gearbox_viscous_share;
        (1.0 - (1.0 - self.efficiency) * (1.0 - s + s * self.viscosity_factor(rise))).max(0.01)
    }

    /// Factor on the belt's EA at ambient.
    pub fn belt_stiffness_factor(&self) -> f64 {
        1.0 - self.belt_coefficient * (self.ambient - self.reference)
    }
}

// ---------------------------------------------------------------------------------------------
// Belt tooth jump

/// States per driven pulley with effects.belt_tooth_jump: the slip of the belt over the pulley u (m of belt, a
/// whole number of pitches while the teeth are in mesh), its rate, the direction of a jump under way (+1, -1;
/// 0 while in mesh), u where the jump began, the jumps counted, and the ridge force of the jump under way.
pub const JUMP_STATES: usize = 6;

/// With effects.belt_tooth_jump: the belt's teeth jump over a driven pulley.
///
/// The teeth climb out when the effective pull at the pulley, |T_a - T_b|, exceeds `climb` times the slack-side
/// tension min(T_a, T_b): each tooth in mesh is held in its groove by the tension's radial pull, T p / r over one
/// pitch, and pushed out by its share of the pull times the tangent of an effective flank angle (flank, friction
/// and the tooth's give together). Summed over the z_m teeth in mesh: climb = k z_m p / r, k = 1 / tan(effective
/// angle) an estimate (`belt.tooth_jump_factor`). The pull a pulley can take before the teeth jump is then
/// proportional to the tension the belt is set up with: the torque at which timing belts jump is reported to rise
/// with their installation tension. No maker's chart was read for the factor.
///
/// Once out, the teeth ride over the pulley's: the belt, with its mass, moves on its own, and the pulley holds it
/// back with a ridge force F_s sin(2 pi d / p), d how far it has slid, F_s the pull it climbed out at (climb times
/// the slack side's tension then), held over the jump so that the ridge is a spring with the energy
/// F_s p / (2 pi) (1 - cos(2 pi d / p)). That force is what the pulley passes on meanwhile. Where the belt crosses the
/// next groove (d = p) the teeth fall in: a jump, counted; where it slides back over the groove it left (d < 0),
/// they fall back in, uncounted. Either way belt and pulley run on together, at the speed that keeps their momentum
/// (a plastic impact): what that takes is what a jump dissipates. Where the pull settles below the ridge the belt
/// stays half out, held by it.
///
/// The belt's mass is the share the machine lumps on that pulley (effects.belt_mass, which the effect needs): while
/// the teeth are out it moves with the belt and not with the pulley.
#[derive(Debug, Clone)]
pub struct ToothJump {
    pub pitch: f64,
    pub climb: f64,
    /// `belt.tooth_jump_factor`, k: with the wrap angle known (`set_wrap`) climb = k z_m p / r = k wrap.
    pub factor: f64,
    /// The belt's mass lumped on the pulley, kg.
    pub mass: f64,
}

impl ToothJump {
    /// `None` with the effect off. `radius` is the driven pulley's, `mass` the belt's mass the machine lumps on it;
    /// none (effects.belt_mass off) is refused.
    pub fn from_config(cfg: &Config, radius: f64, mass: f64) -> Result<Option<Self>> {
        if !cfg.bool("effects.belt_tooth_jump")? {
            return Ok(None);
        }
        if mass <= 0.0 {
            return Err(ConfigError::Invalid("effects.belt_tooth_jump".into()));
        }
        let (pitch, factor) = (cfg.positive("belt.tooth_pitch_m")?, cfg.positive("belt.tooth_jump_factor")?);
        let climb = factor * cfg.positive("ratings.belt_teeth_in_mesh")? * pitch / radius;
        Ok(Some(Self { pitch, climb, factor, mass }))
    }

    /// The teeth in mesh from the angle `wrap` (rad) by which the belt wraps the pulley (effects.belt_wrap), in place of
    /// `ratings.belt_teeth_in_mesh`: a pulley of radius r has 2 pi r / p teeth, wrap / (2 pi) of them in mesh, so
    /// z_m = wrap r / p and climb = k z_m p / r = k wrap, whatever the pitch and radius.
    pub fn set_wrap(&mut self, wrap: f64) {
        self.climb = self.factor * wrap;
    }

    /// The pulley's inertia: `lumped` (with the belt's share) while the teeth are in mesh, without it while they are out.
    pub fn pulley_inertia(&self, slip: &[f64], lumped: f64, radius: f64) -> f64 {
        if slip[2] == 0.0 { lumped } else { lumped - self.mass * radius * radius }
    }

    /// Whether the teeth climb out at these tensions of the two sections that meet at the pulley.
    pub fn climbs(&self, a: f64, b: f64) -> bool {
        (a - b).abs() > self.climb * a.min(b).max(0.0)
    }

    /// The force between belt and pulley along the belt, towards +u on the pulley: the sections' pull `force` while
    /// the teeth are in mesh, the ridge force while they are out.
    pub fn pulley_force(&self, slip: &[f64], force: f64) -> f64 {
        if slip[2] == 0.0 { force } else { slip[5] * (std::f64::consts::TAU * (slip[0] - slip[3]) / self.pitch).sin() }
    }

    /// `pulley_force` as a torque on a pulley of `radius`: the belt's torque as it is while in mesh, so that an effect
    /// that never climbs out changes no bit.
    pub fn pulley_torque(&self, slip: &[f64], belt_torque: f64, radius: f64) -> f64 {
        if slip[2] == 0.0 { belt_torque } else { radius * self.pulley_force(slip, 0.0) }
    }

    /// The rates of a pulley's slip states: none while in mesh. While the teeth are out, the belt moves on its own at
    /// r da/dt + du/dt (a the pulley's angle) under `force`, the sections' pull towards +u, less the ridge force:
    /// d2u/dt2 = (force - ridge) / mass - `surface_acc`, the pulley's surface acceleration r d2a/dt2.
    pub fn rates(&self, slip: &[f64], force: f64, surface_acc: f64, out: &mut [f64]) {
        out[..JUMP_STATES].fill(0.0);
        if slip[2] != 0.0 {
            (out[0], out[1]) = (slip[1], (force - self.pulley_force(slip, force)) / self.mass - surface_acc);
        }
    }

    /// What a sliding belt adds to the energy of a machine that counts its mass with the pulley, whose surface moves at
    /// v: 1/2 m (v + du/dt)^2 - 1/2 m v^2, and the ridge's energy; 0 while the teeth are in mesh.
    pub fn slip_energy(&self, slip: &[f64], surface_speed: f64) -> f64 {
        if slip[2] == 0.0 {
            return 0.0;
        }
        let ridge = slip[5] * self.pitch / std::f64::consts::TAU
            * (1.0 - (std::f64::consts::TAU * (slip[0] - slip[3]) / self.pitch).cos());
        0.5 * self.mass * slip[1] * (2.0 * surface_speed + slip[1]) + ridge
    }

    /// A jump forced one pitch on in the direction of the pull `a - b` (+u where they are level), the teeth in mesh: the belt
    /// that rides over a tooth for a shock or a foreign body, where `update` would let one end. `false` with the teeth already out.
    pub fn skip(&self, slip: &mut [f64], a: f64, b: f64) -> bool {
        if slip[2] != 0.0 {
            return false;
        }
        slip[0] += if a < b { -self.pitch } else { self.pitch };
        slip[4] += 1.0;
        true
    }

    /// After a step: starts a jump where the teeth climb out at the tensions `a`, `b` (the section that +u feeds
    /// and the other one), or ends one where the belt has crossed the next groove (a jump) or the one it left: belt
    /// and pulley then share their momentum, `surface_speed` the pulley's and `rest_mass` its inertia without the belt
    /// over r^2. Returns whether it changed anything: the machine's energy then changes at once.
    pub fn update(&self, slip: &mut [f64], a: f64, b: f64, rest_mass: f64, surface_speed: &mut f64) -> bool {
        let dir = slip[2];
        if dir == 0.0 {
            if !self.climbs(a, b) {
                return false;
            }
            (slip[1], slip[2], slip[3], slip[5]) = (0.0, (a - b).signum(), slip[0], self.climb * a.min(b).max(0.0));
            return true;
        }
        let travel = (slip[0] - slip[3]) * dir;
        if (0.0..self.pitch).contains(&travel) {
            return false;
        }
        let jumped = travel >= self.pitch;
        *surface_speed += self.mass * slip[1] / (rest_mass + self.mass);
        slip[0] = slip[3] + if jumped { dir * self.pitch } else { 0.0 };
        (slip[1], slip[2], slip[5]) = (0.0, 0.0, 0.0);
        if jumped {
            slip[4] += 1.0;
        }
        true
    }
}

// ---------------------------------------------------------------------------------------------
// Sideways vibration of the free belt spans

/// The angle (rad) by which a belt wraps a pulley of radius `r` (effects.belt_wrap), the pulley's centre at the origin and
/// its two spans leaving towards +x, one over the top, one under the bottom. Each span runs to the next wheel, given as
/// (d, h, r2): its centre d along +x and h out on the span's own side (up for the upper span, down for the lower), and
/// its radius r2, positive where pulley and wheel lie on either side of the belt (an inner tangent), negative where on
/// the same side (an outer tangent), 0 for a clamp. A span leans away from the pulley by atan2(h, d) - asin((r + r2) / D),
/// D the distance of the centres (0 for a span that leaves level), and takes as much off the half turn:
/// wrap = pi - lean_upper - lean_lower.
pub fn wrap_angle(r: f64, upper: [f64; 3], lower: [f64; 3]) -> f64 {
    let lean = |[d, h, r2]: [f64; 3]| h.atan2(d) - ((r + r2) / d.hypot(h)).asin();
    std::f64::consts::PI - lean(upper) - lean(lower)
}

/// First transverse mode of a free belt span as a string: f1 = sqrt(T / mu) / (2 L). The belt's own speed lowers it
/// by the factor 1 - v² / c² (c = sqrt(T / mu)), below 0.2 % at the speeds and tensions here, left out. 0 for a slack
/// span.
pub fn span_frequency(length: f64, tension: f64, mass_per_m: f64) -> f64 {
    if tension > 0.0 && length > 0.0 { (tension / mass_per_m).sqrt() / (2.0 * length) } else { 0.0 }
}

/// How far a span's first mode is from the nearest excitation, as a share of the mode: min |f1 - f_e| / f1. 1 for
/// a slack span or none.
pub fn span_detuning(f1: f64, excitations: &[f64]) -> f64 {
    if f1 <= 0.0 {
        return 1.0;
    }
    excitations.iter().filter(|f| **f > 0.0).map(|f| (f1 - f).abs() / f1).fold(1.0, f64::min)
}

/// The frequencies one drive excites the belt with, Hz: the tooth mesh |v| / p at the pulley (v its belt speed), and
/// with effects.torque_ripple the motor's ripple and cogging orders times its turns per second.
pub fn drive_excitations(pitch: f64, belt_speed: f64, ripple: &Ripple, motor_speed: f64, out: &mut Vec<f64>) {
    let turns = motor_speed.abs() / std::f64::consts::TAU;
    out.push(belt_speed.abs() / pitch);
    if ripple.ripple != 0.0 {
        out.push(ripple.ripple_order.abs() * turns);
    }
    if ripple.cogging != 0.0 {
        out.push(ripple.cogging_order.abs() * turns);
    }
}

// ---------------------------------------------------------------------------------------------
// Belt

/// A toothed belt. A *section* is the belt between two points that hold it (a driven pulley or a
/// clamp); idlers in between are free, so the tension is the same along the whole section.
///
/// A section has a geometric length `geo` (set by the pose) and holds `mat` of unstretched belt
/// (changed by the pulleys feeding belt in or out). Stretch e = geo - mat, stiffness k = EA / mat,
/// tension T = max(0, k e + c de/dt).
#[derive(Debug, Clone)]
pub struct Belt {
    pub ea: f64,
    pub damping: f64,
    /// Material loss: a section damps with its stiffness times this time, so a short section damps more.
    pub damping_time: f64,
    pub pretension: f64,
    pub slack: bool,
    pub mass_per_m: f64,
    /// The teeth in mesh on a driven pulley give way like this much more belt: EA / tooth-mesh stiffness.
    /// A machine adds it to the geometric length of a section once per driven pulley the section ends at.
    /// `mat` then holds it too, and k = EA / mat is the belt and the teeth in series.
    pub tooth_length: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SectionForce {
    /// Pulls on whatever the section's ends are attached to.
    pub tension: f64,
    /// Force on the belt material fed into the section, -dV/d(mat) plus damping. It exceeds the
    /// tension by the factor (1 + strain/2), because stretched belt carries its strain energy along.
    /// Using it at the pulleys makes the model conserve energy exactly.
    pub material: f64,
}

impl Belt {
    pub fn from_config(cfg: &Config) -> Result<Self> {
        let feedback = ThermalFeedback::from_config(cfg)?.map_or(1.0, |t| t.belt_stiffness_factor());
        let ea = cfg.positive("belt.stiffness_ea_n")? * temperature_scale(cfg, "belt_stiffness_scale")? * feedback;
        if ea <= 0.0 {
            return Err(ConfigError::Invalid("thermal_feedback.belt_stiffness_coefficient_1_k".into()));
        }
        let damping = cfg.bool("effects.belt_damping")?;
        let material = cfg.bool("effects.belt_material_damping")? && damping;
        let teeth = cfg.bool("effects.belt_tooth_stiffness")?;
        Ok(Self {
            ea,
            damping: if damping && !material { cfg.non_negative("belt.damping_n_s_m")? } else { 0.0 },
            damping_time: if material { cfg.non_negative("belt.damping_time_s")? } else { 0.0 },
            tooth_length: if teeth { ea / cfg.positive("belt.tooth_mesh_stiffness_n_m")? } else { 0.0 },
            // Not negative: at minus EA the belt would have no length at rest, and a belt cannot push.
            pretension: cfg.non_negative("belt.pretension_n")?,
            slack: cfg.bool("effects.belt_slack")?,
            mass_per_m: if cfg.bool("effects.belt_mass")? { cfg.non_negative("belt.mass_kg_m")? } else { 0.0 },
        })
    }

    /// Unstretched belt in a section of length `geo` at pretension.
    pub fn rest_length(&self, geo: f64) -> f64 {
        geo / (1.0 + self.pretension / self.ea)
    }

    pub fn section(&self, geo: f64, mat: f64, geo_rate: f64, mat_rate: f64) -> SectionForce {
        self.section_held(geo, mat, geo_rate, mat_rate, f64::INFINITY)
    }

    /// `section` with an end in a clamp that holds no more than `hold` (N): beyond it the belt slides out (`pay_out`).
    pub fn section_held(&self, geo: f64, mat: f64, geo_rate: f64, mat_rate: f64, hold: f64) -> SectionForce {
        let e = geo - mat;
        let elastic = self.ea * e / mat;
        let total = elastic + (self.damping + self.damping_time * self.ea / mat) * (geo_rate - mat_rate);
        let total = total.min(hold);
        if self.slack && e < 0.0 {
            return SectionForce { tension: total.max(0.0), material: total.max(0.0) };
        }
        let tension = if self.slack { total.max(0.0) } else { total };
        SectionForce { tension, material: tension + elastic * e / (2.0 * mat) }
    }

    pub fn energy(&self, geo: f64, mat: f64) -> f64 {
        let e = geo - mat;
        if self.slack && e < 0.0 { 0.0 } else { 0.5 * self.ea * e * e / mat }
    }

    /// Power the damping of a section takes, W: what goes into it (the tension on the length, less the material
    /// force on the belt fed in) less what its stored energy gains. c (rate)^2 while it is taut.
    pub fn loss_power(&self, geo: f64, mat: f64, geo_rate: f64, mat_rate: f64) -> f64 {
        self.loss_power_held(geo, mat, geo_rate, mat_rate, f64::INFINITY)
    }

    /// Ends a step for a section with an end in `clamp`: where the belt pulls more than the clamp holds, belt slides through
    /// it into the section until it holds again, T(mat + d) = T_c, and stays there (it does not push back). The friction
    /// takes what the section's energy falls by at T_c, T_c (1 + strain / 2) d.
    pub fn pay_out(&self, geo: f64, mat: f64, clamp: &mut sim_core::Loose) {
        let fell_from = std::mem::take(&mut clamp.fell_from);
        if self.ea * (geo - mat) / mat > clamp.limit {
            let holds = |limit: f64| geo / (1.0 + limit / self.ea);
            let end = holds(clamp.limit);
            // A limit that fell: the belt that held up to the old one goes with the section's energy (`Loose::fell_from`).
            let from = if fell_from > clamp.limit { holds(fell_from).max(mat) } else { end };
            clamp.slipped += end - mat;
            clamp.heat += clamp.limit * (1.0 + 0.5 * clamp.limit / self.ea) * (from - mat) + self.energy(geo, from)
                - self.energy(geo, end);
        }
    }

    /// `loss_power` with an end in a clamp that holds `hold` (`section_held`); the clamp's own loss is `pay_out`'s.
    pub fn loss_power_held(&self, geo: f64, mat: f64, geo_rate: f64, mat_rate: f64, hold: f64) -> f64 {
        let (f, e) = (self.section_held(geo, mat, geo_rate, mat_rate, hold), geo - mat);
        let stored = if self.slack && e < 0.0 {
            0.0
        } else {
            self.ea * e / mat * (geo_rate - mat_rate) - 0.5 * self.ea * e * e / (mat * mat) * mat_rate
        };
        f.tension * geo_rate - f.material * mat_rate - stored
    }

    /// Material per section at rest, when section i carries `base + offsets[i]` and the sections
    /// share `total` of belt. The base tension follows from the total; found by bisection.
    pub fn static_material(&self, geo: &[f64], offsets: &[f64], total: f64) -> Vec<f64> {
        let material = |base: f64| -> Vec<f64> {
            let tension = |o: f64| if self.slack { (base + o).max(0.0) } else { base + o };
            geo.iter().zip(offsets).map(|(g, o)| g / (1.0 + tension(*o) / self.ea)).collect()
        };
        let (mut lo, mut hi) = (-0.5 * self.ea, self.ea);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if material(mid).iter().sum::<f64>() > total { lo = mid } else { hi = mid }
        }
        material(0.5 * (lo + hi))
    }
}

// ---------------------------------------------------------------------------------------------
// Hard stops

/// How many base steps ahead, at the speed of a step's start, a stop counts as met within the step
/// (`HardStop::met_within`): the step may speed the axis up on its way.
const STOP_REACH: f64 = 2.0;

/// The parts a sub-step is cut into where a stop is met within the base step (`HardStop::met_within`). The stop's
/// damper takes hold at once as the axis touches, a step in the force that a sub-step across it integrates with an
/// error in steps at each contact, falling with about the third power of the sub-step: an arm's upper link, swinging
/// into its joint's stop with a bending link and parallelogram bars, kept its energy to 1.3e-5 J of 2.8 mJ over 10 s
/// at the 15.6 us sub-steps, 3.2e-7 J cut by 4 and 5.3e-9 J by 16 (1.8e-8 J with the stops off); three carriages
/// pulsed into their stops, on springs alone, 7.7e-9 J, 2.6e-11 J cut by 16. An axis resting in a stop is cut all the
/// while, a cylinder only at the face (`HardStop::substeps_at_the_face`).
pub const STOP_SUBSTEPS: u32 = 16;

/// A shock absorber ahead of a stop, over its own stroke (m): the return spring (N/m) and an orifice taken as a linear
/// damper (N s/m). shortcut: a self-compensating absorber's force stays nearer to constant than a linear damper's, whose
/// peak is up to twice as high for the same energy; take the maker's force over stroke once one prints it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Buffer {
    pub stroke: f64,
    pub stiffness: f64,
    pub damping: f64,
}

impl Buffer {
    /// The damping that stops `energy` (J) within `stroke` for every mass up to `mass` (kg): on a linear damper c alone a
    /// mass m that comes at v goes m v / c far, and m v = sqrt(2 E m).
    pub fn damping_for(energy: f64, mass: f64, stroke: f64) -> f64 {
        (2.0 * energy * mass).sqrt() / stroke
    }

    /// The optional keys `hard_stop.buffer_*`, which a catalogue shock absorber (`parts.buffer`) brings; none without a
    /// stroke.
    fn from_config(cfg: &Config) -> Result<Option<Self>> {
        if cfg.get("hard_stop.buffer_stroke_m").is_err() {
            return Ok(None);
        }
        Ok(Some(Self {
            stroke: cfg.positive("hard_stop.buffer_stroke_m")?,
            stiffness: cfg.non_negative("hard_stop.buffer_stiffness_n_m")?,
            damping: cfg.non_negative("hard_stop.buffer_damping_n_s_m")?,
        }))
    }
}

/// End stops of an axis whose stroke runs from 0 to `stroke`: a spring and a damper at both ends that act
/// only beyond it; with a `Buffer` that first, and the stop itself beyond the buffer's stroke.
#[derive(Debug, Clone)]
pub struct HardStop {
    pub stiffness: f64,
    pub damping: f64,
    pub buffer: Option<Buffer>,
}

impl HardStop {
    /// No stops.
    pub const NONE: Self = Self { stiffness: 0.0, damping: 0.0, buffer: None };

    pub fn from_config(cfg: &Config) -> Result<Self> {
        let (stiffness, damping) =
            (cfg.positive("hard_stop.stiffness_n_m")?, cfg.non_negative("hard_stop.damping_n_s_m")?);
        let buffer = Buffer::from_config(cfg)?;
        Ok(if cfg.bool("effects.hard_stops")? { Self { stiffness, damping, buffer } } else { Self::NONE })
    }

    /// The springs' force on an axis `beyond` the stroke, and the damping that acts there.
    fn spring_and_damping(&self, beyond: f64) -> (f64, f64) {
        match self.buffer {
            None => (-self.stiffness * beyond, self.damping),
            Some(b) => {
                let past = beyond - beyond.clamp(-b.stroke, b.stroke);
                let solid = if past == 0.0 { 0.0 } else { self.damping };
                (-b.stiffness * beyond - self.stiffness * past, b.damping + solid)
            }
        }
    }

    /// How far a position is beyond the stroke: negative below 0, positive above the stroke.
    fn beyond(pos: f64, stroke: f64) -> f64 {
        pos - pos.clamp(0.0, stroke)
    }

    /// Force of the stops on the axis. They push back, they never hold on.
    pub fn force(&self, pos: f64, vel: f64, stroke: f64) -> f64 {
        let beyond = Self::beyond(pos, stroke);
        let (spring, damping) = self.spring_and_damping(beyond);
        let force = spring - damping * vel;
        if force * beyond < 0.0 { force } else { 0.0 }
    }

    pub fn energy(&self, pos: f64, stroke: f64) -> f64 {
        let beyond = Self::beyond(pos, stroke).abs();
        let (ahead, stiffness) = self.buffer.map_or((0.0, 0.0), |b| (b.stroke, b.stiffness));
        0.5 * stiffness * beyond.powi(2) + 0.5 * self.stiffness * (beyond - ahead).max(0.0).powi(2)
    }

    /// Whether an axis at `pos` moving at `vel` meets a stop within a base step `dt` (s): in one already, or nearer to
    /// the one it moves towards than `STOP_REACH` steps at its speed (`STOP_SUBSTEPS`). Never without stops.
    pub fn met_within(&self, pos: f64, vel: f64, stroke: f64, dt: f64) -> bool {
        let gap = if vel > 0.0 { stroke - pos } else { pos };
        self.stiffness > 0.0 && (Self::beyond(pos, stroke) != 0.0 || gap < STOP_REACH * vel.abs() * dt)
    }

    /// The parts a sub-step is cut into for these stops (`met_within`): `STOP_SUBSTEPS`, else 1.
    pub fn substeps(&self, pos: f64, vel: f64, stroke: f64, dt: f64) -> u32 {
        if self.met_within(pos, vel, stroke, dt) { STOP_SUBSTEPS } else { 1 }
    }

    /// `substeps` of an axis whose stops the plain step holds stable (`Cylinder::stiffest` sees to that), and which
    /// rests in them most of the time: only where a stop takes hold or lets go within the step. It lets go where its
    /// damper takes all of the spring's force; from half of it on the step is cut.
    pub fn substeps_at_the_face(&self, pos: f64, vel: f64, stroke: f64, dt: f64) -> u32 {
        let beyond = Self::beyond(pos, stroke).abs();
        let rests = beyond > STOP_REACH * vel.abs() * dt && self.stiffness * beyond > 2.0 * self.damping * vel.abs();
        if rests { 1 } else { self.substeps(pos, vel, stroke, dt) }
    }

    /// Power the stops take, W: what the axis loses to them less what their springs store.
    pub fn loss_power(&self, pos: f64, vel: f64, stroke: f64) -> f64 {
        -(self.force(pos, vel, stroke) - self.spring_and_damping(Self::beyond(pos, stroke)).0) * vel
    }
}

// ---------------------------------------------------------------------------------------------
// Cable chain

/// A cable chain along an axis, fixed at the x = 0 end: half of every metre the carriage travels joins the
/// run that moves with it. It drags with a constant force. All zero with the effect off.
#[derive(Debug, Clone)]
pub struct CableChain {
    pub mass_per_m: f64,
    /// Chain that moves with the carriage at x = 0.
    pub length0: f64,
    pub drag: f64,
}

impl CableChain {
    pub fn from_config(cfg: &Config) -> Result<Self> {
        let on = cfg.bool("effects.cable_chain")?;
        let value = |leaf: &str| cfg.non_negative(&format!("cable_chain.{leaf}"));
        let (mass_per_m, length0, drag) = (value("mass_kg_m")?, value("length_at_zero_m")?, value("drag_n")?);
        Ok(Self { mass_per_m: if on { mass_per_m } else { 0.0 }, length0, drag: if on { drag } else { 0.0 } })
    }

    /// (mass that moves with the carriage at x, its growth per metre). A mass m(x) moving at v takes
    /// m dv/dt + m' v^2 / 2 of force: the second part is what picking up chain costs.
    pub fn mass(&self, x: f64) -> (f64, f64) {
        (self.mass_per_m * (self.length0 + 0.5 * x), 0.5 * self.mass_per_m)
    }

    /// Drag opposing v; it fades out at rest, below `fade_v`.
    pub fn drag(&self, v: f64, fade_v: f64) -> f64 {
        self.drag * (v / fade_v).tanh()
    }
}

// ---------------------------------------------------------------------------------------------
// Holding brake

/// A brake at its full torque has given way by this angle.
pub(crate) const BRAKE_DEFLECTION_RAD: f64 = 1e-3;
/// A released brake forgets its deflection this fast.
const BRAKE_RELEASE_S: f64 = 1e-3;
/// A slipping brake forgets this fast what it is deflected beyond its full torque. Well above the integration
/// step (a quarter of 62.5 us by default), so that a brake that engages at any speed is stable.
const BRAKE_SLIP_S: f64 = 5e-5;

/// Holding brake on a motor shaft, engaged while the drives are disabled. A machine keeps one state per
/// brake, its deflection s.
#[derive(Debug, Clone)]
pub struct HoldingBrake {
    /// (its torque, the damping of the shaft held in it); `None` with the effect off.
    held: Option<(f64, f64)>,
}

impl HoldingBrake {
    /// `j_rotor` is the inertia the brake holds directly: rotor and gearbox input.
    pub fn from_config(cfg: &Config, j_rotor: f64) -> Result<Self> {
        if !cfg.bool("effects.holding_brake")? {
            return Ok(Self { held: None });
        }
        let torque = cfg.positive("motor.brake_torque_nm")?;
        // Critical damping of the rotor on the brake's stiffness, so that it stops without ringing.
        Ok(Self { held: Some((torque, 2.0 * (torque / BRAKE_DEFLECTION_RAD * j_rotor).sqrt())) })
    }

    /// (torque opposing the speed, rate of the deflection s).
    ///
    /// Held, the shaft sits on a damped spring that reaches the brake torque at `BRAKE_DEFLECTION_RAD`. The
    /// torque never exceeds the brake torque: beyond it the brake slips, and s stops following the shaft.
    /// A friction contact with bristle damping (LuGre) gave many times the brake torque when it engaged at
    /// speed, and its state was too stiff for the step above 178 rad/s.
    pub fn torque(&self, engaged: bool, speed: f64, s: f64) -> (f64, f64) {
        match self.held {
            Some((torque, damping)) if engaged => {
                let rate = speed - (s - s.clamp(-BRAKE_DEFLECTION_RAD, BRAKE_DEFLECTION_RAD)) / BRAKE_SLIP_S;
                ((torque / BRAKE_DEFLECTION_RAD * s + damping * rate).clamp(-torque, torque), rate)
            }
            _ => (0.0, -s / BRAKE_RELEASE_S),
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Guide friction

/// The force a contact holds after a `travel` that ran one way, from `held` before it: Dahl's law, the force settling to
/// the sliding level along the motion over a presliding travel of level / stiffness. No travel leaves it as it is.
fn presliding_on(held: f64, travel: f64, level: f64, stiffness: f64) -> f64 {
    if travel == 0.0 || level <= 0.0 {
        return if level <= 0.0 { 0.0 } else { held };
    }
    let slides = level.copysign(travel);
    slides + (held - slides) * (-stiffness * travel.abs() / level).exp()
}

/// exp(-x^2), the fall of a Stribeck curve. Far out (the usual case of a moving axis) it is 0 without the library's
/// exponential: beyond x^2 = 746 to the bit, as the smallest number is exp(-745.13).
fn bell(x: f64) -> f64 {
    let square = x.powi(2);
    if square > 746.0 { 0.0 } else { (-square).exp() }
}

/// tanh, for the smoothed signs that are mostly far out: +-1 to the bit from 20 on, where 1 - tanh = 2 exp(-40) = 8.5e-18
/// is less than half the last place below 1 (5.6e-17).
pub fn smooth_sign(x: f64) -> f64 {
    if x.abs() >= 20.0 { 1f64.copysign(x) } else { x.tanh() }
}

/// LuGre friction contact: Coulomb, viscous, stiction and the Stribeck drop between them,
/// with one internal state s (the bristle deflection).
#[derive(Debug, Clone)]
pub struct Lugre {
    pub on: bool,
    pub sigma0: f64,
    pub sigma1: f64,
    /// effects.bristle_damping_fade (off where a config has no switch): sigma1 fades with the speed (`damping`).
    pub damping_fade: bool,
    pub viscous: f64,
    pub coulomb: f64,
    pub stiction: f64,
    pub stribeck_v: f64,
    /// Guide preload; with `load_dependent` the Coulomb and stiction levels scale with preload + load.
    pub preload: f64,
    pub load_dependent: bool,
}

impl Lugre {
    pub fn from_config(cfg: &Config, table: &str) -> Result<Self> {
        let scale = temperature_scale(cfg, "friction_scale")?;
        let get = |leaf: &str| cfg.non_negative(&format!("{table}.{leaf}"));
        let coulomb = cfg.positive(&format!("{table}.coulomb_n"))? * scale;
        Ok(Self {
            on: cfg.bool("effects.guide_friction")?,
            sigma0: cfg.positive(&format!("{table}.bristle_stiffness_n_m"))?,
            sigma1: get("bristle_damping_n_s_m")?,
            damping_fade: cfg.get("effects.bristle_damping_fade").is_ok()
                && cfg.bool("effects.bristle_damping_fade")?,
            // With the feedback, at ambient; the machine follows the guide's temperature (`ThermalFeedback`).
            viscous: get("viscous_n_s_m")?
                * scale
                * ThermalFeedback::from_config(cfg)?.map_or(1.0, |t| t.viscosity_factor(0.0)),
            coulomb,
            // Breaking away takes at least what sliding takes. A value below the Coulomb level counts as that
            // level: uncertainty bounds of the two that overlap would otherwise give runs that slide harder
            // than they break away.
            stiction: (cfg.positive(&format!("{table}.stiction_n"))? * scale).max(coulomb),
            stribeck_v: cfg.positive(&format!("{table}.stribeck_m_s"))?,
            preload: cfg.positive(&format!("{table}.preload_n"))?,
            load_dependent: cfg.bool("effects.load_dependent_friction")?,
        })
    }

    /// Factor on the friction levels for a guide load, relative to the load the levels were given for.
    pub fn load_scale(&self, load: f64, nominal_load: f64) -> f64 {
        if self.load_dependent { (self.preload + load.abs()) / (self.preload + nominal_load.abs()) } else { 1.0 }
    }

    /// Sliding level g(v) = Fc + (Fs - Fc) exp(-(v/vs)^2), times the load scale.
    pub fn level(&self, v: f64, load_scale: f64) -> f64 {
        load_scale * (self.coulomb + (self.stiction - self.coulomb) * bell(v / self.stribeck_v))
    }

    /// The bristles' damping at a speed: sigma1, and with effects.bristle_damping_fade sigma1 exp(-(v / v_d)^2) with v_d a
    /// tenth of the Stribeck speed (Olsson,
    /// "Control Systems with Friction", Lund 1996, Eq. (3.8), v_d as in his section 3.6). It damps the bristles where
    /// they hold (presliding) and fades out where they slide: a constant sigma1 makes the contact give energy back when
    /// it breaks away with its bristles bent to the stiction level, whenever sigma1 > b F_c / (F_s - F_c) (Barabanov and
    /// Ortega 2000, as Koopman, Jeltsema and Verhaegen restate it, CDC 2008, Eq. (21)): 60 N s/m on the belt axis of one
    /// motor against its 1500.
    pub fn damping(&self, v: f64) -> f64 {
        if !self.damping_fade {
            return self.sigma1;
        }
        self.sigma1 * bell(v / (BRISTLE_DAMPING_SPEED * self.stribeck_v))
    }

    /// Returns (friction force opposing positive v, ds/dt).
    pub fn eval(&self, v: f64, s: f64, load_scale: f64) -> (f64, f64) {
        if !self.on {
            return (0.0, 0.0);
        }
        let level = self.level(v, load_scale);
        let rate = self.sigma0 * v.abs() / level;
        if rate <= BRISTLE_RATE_MAX {
            let s_dot = v - self.sigma0 * v.abs() * s / level;
            return (self.sigma0 * s + self.damping(v) * s_dot + self.viscous * v, s_dot);
        }
        // shortcut: bristles that would settle faster than `BRISTLE_RATE_MAX` settle at that rate, with their
        // force scaled so that sliding still takes the level; step the friction state implicitly if what
        // bristles do within 10 us ever matters.
        let s_dot = v - BRISTLE_RATE_MAX * s;
        (self.sigma0 * s * BRISTLE_RATE_MAX / rate + self.damping(v) * s_dot + self.viscous * v, s_dot)
    }

    /// Steady sliding at v, g(v) sign(v) + b v, split into [Coulomb, viscous, stiction]: the Coulomb level, b v,
    /// and what the Stribeck curve adds to the Coulomb level, (Fs - Fc) exp(-(v/vs)^2), each times the load scale.
    /// Zero with the effect off.
    pub fn steady(&self, v: f64, load_scale: f64) -> [f64; 3] {
        if !self.on {
            return [0.0; 3];
        }
        let (sign, coulomb) = (if v == 0.0 { 0.0 } else { v.signum() }, load_scale * self.coulomb);
        [coulomb * sign, self.viscous * v, (self.level(v, load_scale) - coulomb) * sign]
    }

    /// The force along a plan (`Machine::planned_friction`): the bristles' force `held` taken on by `dt` seconds at the
    /// planned speed v (`presliding_on`, `eval`'s law at a constant speed), with the bristles' damping and b v. At a steady
    /// speed it is `steady`'s sum. At the plan's stop the bristles stay bent and hold the force the guide slid with, as the
    /// guide's own do.
    pub fn planned(&self, v: f64, held: &mut f64, load_scale: f64, dt: f64) -> f64 {
        if !self.on {
            return 0.0;
        }
        let before = *held;
        *held = presliding_on(before, v * dt, self.level(v, load_scale), self.sigma0);
        *held + self.damping(v) * (*held - before) / (self.sigma0 * dt) + self.viscous * v
    }

    /// The force of `eval` split into [Coulomb, viscous, stiction]: b v, and the bristle force (all the rest) shared
    /// in the proportion of the Coulomb level to what the Stribeck curve adds to it at this speed. In steady
    /// sliding these are the parts of `steady`; at rest the bristles hold with the shares of the stiction level.
    pub fn split(&self, v: f64, s: f64, load_scale: f64) -> [f64; 3] {
        if !self.on {
            return [0.0; 3];
        }
        let (viscous, level) = (self.viscous * v, self.level(v, load_scale));
        // No level (a load scale of 0): nothing for the bristles to hold, and no share to split by.
        if level == 0.0 {
            return [0.0, viscous, 0.0];
        }
        let coulomb = load_scale * self.coulomb / level;
        let bristles = self.eval(v, s, load_scale).0 - viscous;
        [bristles * coulomb, viscous, bristles * (1.0 - coulomb)]
    }
}

/// The speed at which the bristles' damping has fallen to 1/e, as a share of the Stribeck speed (`Lugre::damping`).
const BRISTLE_DAMPING_SPEED: f64 = 0.1;

/// The fastest the bristles of a friction contact settle, 1/s. The bristle state settles at the rate
/// sigma0 |v| / level, which a stiff bristle on a light contact at speed takes beyond what the integrator can
/// follow (1e6 N/m, 12 N and 2.5 m/s: 2.1e5 1/s, against a limit of 2.8 over the 15.6 us step = 1.8e5 1/s for
/// RK4): the friction force then grew without bound. No config shipped reaches the cap with its own values.
pub const BRISTLE_RATE_MAX: f64 = 1.0e5;

// ---------------------------------------------------------------------------------------------
// Motor shaft

/// The exponent of the no-load running torque on viscosity times speed: Palmgren's law for the drag of rolling bearings
/// running in oil, M0 ~ (nu n)^(2/3) (SKF's rolling bearing catalogue, the drag term f0 (nu n)^(2/3) dm^3), which the
/// planet bearings and the churning of a gearbox follow.
pub const DRAG_EXPONENT: f64 = 2.0 / 3.0;

/// A gearbox's no-load running torque at its input (gearbox makers' T0 or T012): what it takes to turn the gearbox
/// with nothing on its output, from the churning of its lubricant, its bearings and its seals. Makers quote it at a
/// reference input speed and 20 °C (Neugart: average idle torque; B&R's 8G planetary gearboxes: "at 20 °C and
/// 3000 rpm"). It scales with speed and the lubricant's viscosity by Palmgren's law:
/// T0(n, nu) = T0_ref (nu / nu_ref * |n| / n_ref)^(2/3). Zero with effects.gearbox_drag off and on a coupling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GearDrag {
    /// T0_ref, N m at the input.
    pub torque: f64,
    /// n_ref, rad/s at the input.
    pub speed: f64,
}

impl GearDrag {
    pub const NONE: Self = Self { torque: 0.0, speed: 1.0 };

    pub fn from_config(cfg: &Config) -> Result<Self> {
        let (torque, rpm) =
            (cfg.non_negative("gearbox.no_load_torque_nm")?, cfg.positive("gearbox.no_load_speed_rpm")?);
        let on = cfg.bool("effects.gearbox_drag")? && cfg.positive("gearbox.ratio")? != 1.0;
        Ok(if on { Self { torque, speed: rpm * std::f64::consts::TAU / 60.0 } } else { Self::NONE })
    }

    /// The drag opposing a positive input `speed` (rad/s) with the lubricant at `oil` = nu / nu_ref.
    pub fn torque(&self, speed: f64, oil: f64) -> f64 {
        if self.torque == 0.0 {
            return 0.0;
        }
        (self.torque * (oil * speed.abs() / self.speed).powf(DRAG_EXPONENT)).copysign(speed)
    }

    /// The efficiency of a gearbox of `ratio` whose teeth pass `tooth` of the power, with this drag at the input: the
    /// share of the input power that reaches the output, T2 / (i T1) with T1 = T2 / (i tooth) + T0(n, nu). It falls at
    /// part load, at speed and in the cold, as makers' efficiency charts do. 0 with no output torque.
    pub fn efficiency(&self, tooth: f64, ratio: f64, output_torque: f64, input_speed: f64, oil: f64) -> f64 {
        let t2 = output_torque.abs();
        if t2 == 0.0 {
            return 0.0;
        }
        t2 / (ratio * (t2 / (ratio * tooth) + self.torque(input_speed.abs(), oil)))
    }

    /// The teeth's efficiency of a gearbox whose catalogue efficiency `full` holds at the output torque `at` with this
    /// drag at its reference speed: the inverse of `efficiency`, 1 / (1 / full - i T0_ref / at), at most 1 (a drag that
    /// takes all the loss leaves the teeth without one).
    pub fn tooth_efficiency(&self, full: f64, ratio: f64, at: f64) -> f64 {
        // Without a drag the efficiency as given, to the bit (1 / (1 / full) may differ from it in the last place).
        if self.torque == 0.0 {
            return full;
        }
        let inverse = 1.0 / full - ratio * self.torque / at;
        if inverse <= 1.0 { 1.0 } else { 1.0 / inverse }
    }
}

/// Motor and bearing friction on the shaft, with what the gearbox's input adds to it: a Coulomb level that breaks away
/// from a higher stiction level along a Stribeck curve (effects.motor_stiction), viscous friction, and the gearbox's
/// no-load running torque (`GearDrag`). The Coulomb step is smoothed with tanh so a shaft at rest sees no chattering
/// torque.
///
/// The Coulomb and stiction levels are those of the seals and bearings: on a geared motor the shaft's seal is the
/// gearbox's input seal and runs in its lubricant, so with effects.thermal_feedback both follow the gearbox's
/// lubricant (`oil`, nu / nu_ref) to the power `seal_exponent`, as the drag follows it by its own law.
#[derive(Debug, Clone)]
pub struct ShaftFriction {
    pub coulomb: f64,
    pub viscous: f64,
    /// Above 0 (a slide's effects.film_friction): the speed at which `viscous` holds, the drag of rolling contacts in oil
    /// or grease following Palmgren's law around it (`viscous_at`). 0: in proportion to the speed.
    pub film: f64,
    pub smoothing: f64,
    /// The breakaway level at rest; one below `coulomb` counts as `coulomb` (so with effects.motor_stiction off).
    pub stiction: f64,
    /// The speed over which the level falls from stiction to Coulomb, rad/s.
    pub stribeck: f64,
    pub drag: GearDrag,
    /// nu / nu_ref of the gearbox's lubricant (1 at the reference temperature; `ThermalFeedback` sets it).
    pub oil: f64,
    /// The exponent of the seals' levels on `oil` (0 without effects.thermal_feedback).
    pub seal_exponent: f64,
    /// `oil` to the power `seal_exponent`, the seals' factor on both levels, worked out where `oil` is set (`set_oil`):
    /// the integrator asks for the level at every stage.
    pub seals: f64,
    /// With a stiffness above 0 (a slide's effects.slide_presliding), the level is a presliding state of its own in
    /// place of the tanh: Dahl's law, the force over the travel since the last step's end (`presliding_force`). 0: none.
    pub presliding: f64,
    /// Where the last step ended, travel and friction force (`commit`); NaN before the first: then no force.
    pub anchor: [f64; 2],
}

impl ShaftFriction {
    /// No friction: a bearing friction of a joint or slide (`coulomb`, `viscous`, `smoothing`) has none of the rest.
    pub const NONE: Self = Self {
        coulomb: 0.0,
        viscous: 0.0,
        film: 0.0,
        smoothing: 1.0,
        stiction: 0.0,
        stribeck: 1.0,
        drag: GearDrag::NONE,
        oil: 1.0,
        seal_exponent: 0.0,
        seals: 1.0,
        presliding: 0.0,
        anchor: [f64::NAN, 0.0],
    };

    pub fn from_config(cfg: &Config) -> Result<Self> {
        let on = cfg.bool("effects.motor_friction")?;
        let coulomb = if on { cfg.non_negative("motor.friction_coulomb_nm")? } else { 0.0 };
        let breakaway = cfg.non_negative("motor.friction_breakaway_nm")?;
        let feedback = ThermalFeedback::from_config(cfg)?;
        // With the feedback, at ambient; the machine follows the gearbox's temperature (`set_oil`).
        let oil = feedback.as_ref().map_or(1.0, |t| t.viscosity_factor(0.0));
        let seal_exponent = feedback.map_or(0.0, |t| t.seal_exponent);
        Ok(Self {
            coulomb,
            viscous: if on { cfg.non_negative("motor.friction_viscous_nm_s_rad")? } else { 0.0 },
            smoothing: cfg.positive("motor.friction_smoothing_rad_s")?,
            // A breakaway level below the Coulomb level counts as that level, as for the guides (`Lugre`).
            stiction: if on && cfg.bool("effects.motor_stiction")? { breakaway.max(coulomb) } else { coulomb },
            stribeck: cfg.positive("motor.friction_stribeck_rad_s")?,
            drag: GearDrag::from_config(cfg)?,
            oil,
            seal_exponent,
            seals: oil.powf(seal_exponent),
            ..Self::NONE
        })
    }

    /// With effects.thermal_feedback: the gearbox's lubricant at nu / nu_ref = `oil` (`ThermalFeedback::viscosity_factor`
    /// of the gearbox's rise).
    pub fn set_oil(&mut self, oil: f64) {
        (self.oil, self.seals) = (oil, oil.powf(self.seal_exponent));
    }

    /// The sliding level at `speed`: Fc + (Fs - Fc) exp(-(w / ws)^2), times the seals' temperature factor.
    pub fn level(&self, speed: f64) -> f64 {
        let stribeck = (self.stiction.max(self.coulomb) - self.coulomb) * bell(speed / self.stribeck);
        self.seals * (self.coulomb + stribeck)
    }

    /// The part of the friction that grows with the speed: c v, or with `film` c v_f (|v| / v_f)^(2/3) (`DRAG_EXPONENT`),
    /// which is c v at v_f, more below it and less above.
    pub fn viscous_at(&self, speed: f64) -> f64 {
        if self.film == 0.0 {
            return self.viscous * speed;
        }
        (self.viscous * self.film * (speed.abs() / self.film).powf(DRAG_EXPONENT)).copysign(speed)
    }

    /// Torque opposing a positive speed.
    /// The gearbox's drag acts on the rotor with the seals' friction (every machine has this one call on its rotor), but
    /// its loss is the gearbox's: the machines book `drag_power` in the gearbox's loss, which warms the gearbox.
    pub fn torque(&self, speed: f64) -> f64 {
        self.torque_by(speed, self.drag_torque(speed))
    }

    /// `torque` with its `drag_torque` given.
    pub fn torque_by(&self, speed: f64, drag: f64) -> f64 {
        self.level(speed) * smooth_sign(speed / self.smoothing) + self.viscous_at(speed) + drag
    }

    /// The gearbox's drag (effects.gearbox_drag) at a rotor speed.
    pub fn drag_torque(&self, speed: f64) -> f64 {
        self.drag.torque(speed, self.oil)
    }

    /// The power the gearbox's drag (effects.gearbox_drag) takes at a rotor speed, W: the gearbox's loss, not the motor's.
    pub fn drag_power(&self, speed: f64) -> f64 {
        self.drag_torque(speed) * speed
    }

    /// With `presliding`: the friction force at travel `x` and speed `speed`, Dahl's law solved from the anchor
    /// [x0, z0] along a travel that ran one way, z = s g - (s g - z0) exp(-sigma |x - x0| / g), g the level at the speed
    /// (`level`: Coulomb, or stiction falling to it along the Stribeck curve), s the sign of x - x0 (of the speed at the
    /// anchor itself). It holds any force within ±g at rest without creeping (the travel, not the time, moves it), turns
    /// over a presliding travel of about g / sigma at a reversal, and slides at ±g. 0 before the first step and
    /// without a level.
    pub fn presliding_force(&self, x: f64, speed: f64) -> f64 {
        let ([x0, z0], g) = (self.anchor, self.level(speed));
        if x0.is_nan() || g <= 0.0 {
            return 0.0;
        }
        let s = if x > x0 || (x == x0 && speed >= 0.0) { 1.0 } else { -1.0 };
        s * g - (s * g - z0) * (-self.presliding * (x - x0).abs() / g).exp()
    }

    /// The torque (force) opposing a positive speed at travel `x`: `torque`, with `presliding` the Dahl force in place of
    /// the smoothed level.
    pub fn torque_at(&self, x: f64, speed: f64) -> f64 {
        if self.presliding == 0.0 {
            return self.torque(speed);
        }
        self.presliding_force(x, speed) + self.viscous_at(speed) + self.drag.torque(speed, self.oil)
    }

    /// `torque` along a plan (`Machine::planned_friction`): with `presliding`, the force `held` taken on by `dt` seconds at
    /// the planned speed in place of the smoothed level.
    pub fn planned(&self, speed: f64, held: &mut f64, dt: f64) -> f64 {
        if self.presliding == 0.0 {
            return self.torque(speed);
        }
        *held = presliding_on(*held, speed * dt, self.level(speed), self.presliding);
        *held + self.viscous_at(speed) + self.drag.torque(speed, self.oil)
    }

    /// Ends a step: with `presliding`, the anchor moves to where the step ended (`Machine::after_step`).
    pub fn commit(&mut self, x: f64, speed: f64) {
        if self.presliding > 0.0 {
            self.anchor = [x, self.presliding_force(x, speed)];
        }
    }
}

/// Position-dependent motor torque: ripple proportional to the torque, cogging independent of it.
#[derive(Debug, Clone)]
pub struct Ripple {
    pub ripple: f64,
    pub ripple_order: f64,
    pub cogging: f64,
    pub cogging_order: f64,
}

impl Ripple {
    pub fn from_config(cfg: &Config) -> Result<Self> {
        let on = cfg.bool("effects.torque_ripple")?;
        // Below one: at one the torque would vanish at an angle, and `invert` divide by zero there.
        let ripple = cfg.non_negative("motor.ripple_fraction")?;
        if ripple >= 1.0 {
            return Err(ConfigError::Invalid("motor.ripple_fraction".into()));
        }
        Ok(Self {
            ripple: if on { ripple } else { 0.0 },
            ripple_order: cfg.f64("motor.ripple_order")?,
            cogging: if on { cfg.f64("motor.cogging_nm")? } else { 0.0 },
            cogging_order: cfg.f64("motor.cogging_order")?,
        })
    }

    /// Torque at the shaft for a torque produced by the current.
    pub fn apply(&self, torque: f64, angle: f64) -> f64 {
        if self.ripple == 0.0 && self.cogging == 0.0 {
            return torque;
        }
        torque * (1.0 + self.ripple * (self.ripple_order * angle).sin())
            + self.cogging * (self.cogging_order * angle).sin()
    }

    /// The current torque that gives `shaft` at the shaft: the inverse of `apply`.
    pub fn invert(&self, shaft: f64, angle: f64) -> f64 {
        (shaft - self.cogging * (self.cogging_order * angle).sin())
            / (1.0 + self.ripple * (self.ripple_order * angle).sin())
    }
}

/// Tooth meshing: a small periodic force at the tooth-pass frequency.
#[derive(Debug, Clone)]
pub struct ToothMesh {
    pub force: f64,
    pub pitch: f64,
}

impl ToothMesh {
    pub fn from_config(cfg: &Config) -> Result<Self> {
        Ok(Self {
            force: if cfg.bool("effects.tooth_meshing")? { cfg.f64("belt.tooth_force_n")? } else { 0.0 },
            pitch: cfg.positive("belt.tooth_pitch_m")?,
        })
    }

    /// Force along the belt for a belt travel at the pulley.
    pub fn force(&self, travel: f64) -> f64 {
        self.force * (std::f64::consts::TAU * travel / self.pitch).sin()
    }
}

// ---------------------------------------------------------------------------------------------
// Gearbox

/// Gearbox between motor shaft and pulley: ratio, torsional stiffness, backlash as a dead zone,
/// efficiency. Stiffness, damping and backlash are given at the output side.
///
/// The torsional characteristic, as makers measure it with the input locked (e the twist beyond half the backlash):
///
/// - Lost motion (effects.gearbox_lost_motion): the flanks do not take the load at once. Over a band b beyond the
///   backlash the stiffness rises from 0 to K1, T = K1 e^2 / (2 b); beyond it T = K1 (e - b/2). And a hysteresis: the
///   twist under load lags the torque by a friction torque T_h in the flanks and bearings, so that loading and unloading
///   run on two curves apart by 2 T_h / K1 in angle (Harmonic Drive: "hysteresis loss", the loop's width at zero
///   torque). The friction is a state, Dahl's model on the contact twist x (the twist beyond the backlash, signed):
///   dz/dx = sigma (1 - sgn(dx) z / T_h), in parallel with the spring. It holds its torque at rest, and at small
///   amplitudes it is a spring of sigma (the gear is stiffer, K1 + sigma, not locked); over a twist of a few T_h / sigma
///   it reaches +-T_h. Both 0 with the effect off.
/// - Three-segment stiffness (effects.gearbox_stiffness_curve): K1 up to T1, K2 from T1 to T2, K3 beyond, as
///   Harmonic Drive gives it for its strain wave gears; the twist at T is T / K1 below T1, T1 / K1 + (T - T1) / K2
///   below T2, T1 / K1 + (T2 - T1) / K2 + (T - T2) / K3 above. Off: K1 throughout.
#[derive(Debug, Clone)]
pub struct Gearbox {
    pub ratio: f64,
    /// K1, N m/rad.
    pub stiffness: f64,
    pub damping: f64,
    pub half_backlash: f64,
    pub efficiency: f64,
    /// b, rad.
    pub band: f64,
    /// c, rad / (N m): a spring in series with the gear's flanks that K1 (and K2, K3) already hold, 0 for a gear alone.
    /// Behind a converter it is the converter's own compliance (`Converter::apply_to`): over the band the flanks stiffen
    /// and the converter's spring does not, so the band's curve is the flanks' plus c T (`spring`).
    pub band_compliance: f64,
    /// T_h, N m.
    pub hysteresis: f64,
    /// Dahl's sigma, the hysteresis's stiffness at a reversal, N m/rad: `gearbox.hysteresis_stiffness_factor` times K1,
    /// K1 itself where the key is absent (no maker publishes the loop's shape at a reversal).
    pub dahl_stiffness: f64,
    /// The efficiency driven back over the efficiency driving, 1 for a gear that loses alike both ways (`loss_factor`).
    /// A screw sets it from its lead angle (`Converter::apply_back`).
    pub back_ratio: f64,
    /// The hysteresis's state where the last step ended: the contact twist x and its torque z there (`commit`; behind a
    /// screw whose stiffness follows the nut, on the reference's twist y = r x, `at`). Within a
    /// step z follows Dahl's law exactly from it for a twist that runs one way (`hysteresis_torque`). A NaN twist: not
    /// stepped yet, z is 0 at the twist of the first step's end.
    pub anchor: [f64; 2],
    /// r of `at`, the gear's own twist y = r x over the contact twist x: 1 on the gear itself, where `anchor` is in x. On
    /// `at`'s gear the anchor's twist stays the reference's y0, so that the branch at the anchor compares x r with it,
    /// the same product `commit` stored, not x with y0 / r, which rounding puts an ulp to either side.
    pub twist_scale: f64,
    /// [T1, T2], N m; infinite with the curve off.
    pub knees: [f64; 2],
    /// [K2, K3], N m/rad.
    pub upper: [f64; 2],
    /// With effects.gearbox_mesh_friction: the stiffness of the mesh friction's bristle against the housing (presliding),
    /// N m/rad at the output (N/m behind a screw, rack or drum: `Converter::apply`), `MESH_STIFFNESS` times K1; 0 with
    /// the effect off (`mesh_friction`).
    pub mesh_stiffness: f64,
    /// The output angle at which the mesh friction's bristle is relaxed, where the last step ended (`commit`); NaN before
    /// the first step (no friction yet).
    pub mesh_anchor: f64,
    /// The sub-step the machine is integrated with, s, and how wide over the power the efficiency's switch then is per
    /// square of the torque passed, W / (N m)^2 (`fit_switch`): 0, the 0.5 W alone, until the machine tells the inertia.
    pub sub_step: f64,
    pub switch_width: f64,
    /// Behind a converter with a damper (`Converter::apply_back`): the damper bridges the gear's spring and not the
    /// converter's in series with it, a three-element (Zener) solid. It stands here in its Maxwell form, the series
    /// spring as above in parallel with an arm of a spring K_m (`relax_stiffness`, N/m) and a damper of time constant
    /// tau (`relax_time`, s) in series, whose end u is a state of the machine (`arm`). 0 for none: the damping then
    /// bridges the whole spring (`damping`), as it does in the slow limit of an arm faster than the integrator follows.
    pub relax_stiffness: f64,
    pub relax_time: f64,
    /// Behind a ball screw with effects.screw_stiffness_with_position: the shaft's compliance follows the nut
    /// (`TravelCompliance`); the fields above hold it at the reference position. None: one stiffness for the stroke.
    pub travel: Option<TravelCompliance>,
    /// With effects.transmission_error: where the output stands off the rotor's angle over the ratio without any load.
    pub error: TransmissionError,
    /// What has come loose in the train between the motor and the output, in series with the springs above: a friction
    /// contact that passes at most `limit` ratio, by Coulomb's law with the train's springs as its stick (they wind up to
    /// the limit, then the contact slides by what is beyond, `commit`), and a play beside the backlash.
    pub loose: sim_core::Loose,
}

/// A gear's transmission error (effects.transmission_error): pitch errors, eccentric gears and tooth meshing put the
/// unloaded output at s + e(s), s = phi / i the rotor's angle over the ratio, instead of at s. It repeats with the
/// gear's own turns: e(s) = sum A_k sin(n_k s + p_k), n_k the order per output turn (`gearbox.transmission_error_orders`),
/// A_k its amplitude at the output (`.._amplitudes_rad`) and p_k its phase (`.._phases_deg`).
///
/// It is a kinematic relation, so it does no work: the twist is s + e(s) - out, its rate s' (1 + e'(s)) - out', and the
/// rotor feels the flanks' torque times (1 + e'(s)) / i. Measured on a robot's gearboxes it is the same at 0.09 and at
/// 0.73 rad/s (doi:10.18419/darus-5760); its change with the load is the twist's, not in here.
#[derive(Debug, Clone, Default)]
pub struct TransmissionError(std::sync::Arc<[[f64; 3]]>);

impl TransmissionError {
    /// Nothing with the switch off or absent (a config written before 26 December 2026).
    pub fn from_config(cfg: &Config) -> Result<Self> {
        if cfg.get("effects.transmission_error").is_err() || !cfg.bool("effects.transmission_error")? {
            return Ok(Self::default());
        }
        let [orders, amplitudes, phases] = ["orders", "amplitudes_rad", "phases_deg"]
            .map(|leaf| cfg.f64s(&format!("gearbox.transmission_error_{leaf}")));
        let (orders, amplitudes, phases) = (orders?, amplitudes?, phases?);
        for (leaf, wrong) in [
            ("orders", orders.iter().any(|n| !(*n > 0.0))),
            ("amplitudes_rad", amplitudes.len() != orders.len() || amplitudes.iter().any(|a| !(*a >= 0.0))),
            ("phases_deg", phases.len() != orders.len()),
            // The output would turn back while the rotor runs on.
            ("amplitudes_rad", orders.iter().zip(&amplitudes).map(|(n, a)| n * a).sum::<f64>() >= 1.0),
        ] {
            if wrong {
                return Err(ConfigError::Invalid(format!("gearbox.transmission_error_{leaf}")));
            }
        }
        Ok(Self((0..orders.len()).map(|k| [orders[k], amplitudes[k], phases[k].to_radians()]).collect()))
    }

    /// The error of the given [order per output turn, amplitude, phase in rad].
    pub fn of(orders: &[[f64; 3]]) -> Self {
        Self(orders.into())
    }

    /// e(s) and e'(s).
    pub fn at(&self, s: f64) -> (f64, f64) {
        self.0.iter().fold((0.0, 0.0), |(e, slope), [n, a, p]| {
            let (sin, cos) = (n * s + p).sin_cos();
            (e + a * sin, slope + n * a * cos)
        })
    }

    /// The same error behind a screw, rack or drum of `lever` m/rad: at the joint s is a travel.
    pub fn behind(&self, lever: f64) -> Self {
        Self(self.0.iter().map(|[n, a, p]| [n / lever, a * lever, *p]).collect())
    }
}

/// A ball screw shaft's axial compliance as the nut travels (effects.screw_stiffness_with_position): the shaft between
/// the fixed bearing and the nut, a / (E A) with the nut `a` from it, or a (L - a) / (E A L) where both ends hold it
/// axially (fixed-fixed); a = |q - fixed_bearing_at| for the joint's travel q. The gear's springs were put in series with
/// the screw at `reference` (m/N, the shaft's compliance there); at q they are in series with the difference too
/// (`Gearbox::at`). The nut's distance is clamped as `transmission::BallScrew::stiffness` clamps it.
///
/// The screw's damper keeps its damping ratio along the stroke: c_c = 2 zeta sqrt(K_c m) at the screw's stiffness K_c
/// where the nut is (a loss factor eta = 2 zeta gives the same, eta K_c / omega at the screw's own omega =
/// sqrt(K_c / m)), so c_c(q) = c_c sqrt(K_c(q) / K_c) of the reference's; with the gear's damper the two in series are
/// laid out anew there (`series_dampers`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TravelCompliance {
    /// E A of the root section, N.
    pub ae: f64,
    pub length: f64,
    pub both_ends: bool,
    /// The joint's travel at which the fixed bearing stands, m.
    pub fixed_bearing_at: f64,
    pub reference: f64,
    /// The gear's own spring and damper at the joint, K_g (N/m) and c_g (N s/m), as `Converter::apply_back` puts them
    /// in series with the screw (`BackDriven::apply_to`).
    pub gear: [f64; 2],
    /// The screw's K_c (N/m) and its damper c_c (N s/m) at the reference; K_c 0: the dampers keep the reference's.
    pub converter: [f64; 2],
}

/// Two damped springs in series with a massless node between them (`transmission::Converter::apply_back`): the gear's
/// K_g with c_g across it alone, the converter's K_c with c_c across it alone. Beside their series spring they are a
/// damper b = c_g c_c / C and a Maxwell arm K_m = (K_g c_c - K_c c_g)^2 / (S C^2) of time constant tau = C / S, with
/// S = K_g + K_c and C = c_g + c_c: (b, K_m, tau). All 0 where neither has a damper.
pub fn series_dampers(k_g: f64, c_g: f64, k_c: f64, c_c: f64) -> (f64, f64, f64) {
    let (sum, dampers) = (k_c + k_g, c_g + c_c);
    if dampers <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    (c_g * c_c / dampers, (k_g * c_c - k_c * c_g).powi(2) / (sum * dampers * dampers), dampers / sum)
}

impl TravelCompliance {
    /// The series dampers (`series_dampers`) with the screw's compliance dc from the reference's: K_c = 1 / (1 / K_c0 +
    /// dc), c_c = c_c0 sqrt(K_c / K_c0). [b, K_m, tau, dK_m / d(dc)]; None where `converter` is not set.
    pub fn dampers(&self, dc: f64) -> Option<[f64; 4]> {
        let ([k_g, c_g], [k0, c0]) = (self.gear, self.converter);
        if k0 <= 0.0 {
            return None;
        }
        let k_c = 1.0 / (1.0 / k0 + dc);
        let c_c = c0 * (k_c / k0).sqrt();
        let (b, arm, tau) = series_dampers(k_g, c_g, k_c, c_c);
        let (sum, dampers) = (k_c + k_g, c_g + c_c);
        // dK_m / dK_c with c_c' = c_c / (2 K_c): 2 N N' / (S C^2) - K_m / S - 2 K_m c_c' / C, N = K_g c_c - K_c c_g.
        let slope = if dampers > 0.0 {
            let rate = c_c / (2.0 * k_c);
            let n = k_g * c_c - k_c * c_g;
            2.0 * n * (k_g * rate - c_g) / (sum * dampers * dampers) - arm / sum - 2.0 * arm * rate / dampers
        } else {
            0.0
        };
        // dK_c / d(dc) = -K_c^2.
        Some([b, arm, tau, -slope * k_c * k_c])
    }

    /// The shaft's compliance with the nut `a` from the fixed bearing, and its slope in a.
    pub fn shaft(&self, a: f64) -> (f64, f64) {
        let (l, lo) = (self.length, 1e-3 * self.length);
        let inside = a > lo && a < l;
        let x = a.clamp(lo, l);
        if self.both_ends {
            let rest = (l - x).max(lo);
            (x * rest / (self.ae * l), if inside && l - x > lo { (l - 2.0 * x) / (self.ae * l) } else { 0.0 })
        } else {
            (x / self.ae, if inside { 1.0 / self.ae } else { 0.0 })
        }
    }

    /// The compliance at travel q less the reference's, and its slope in q.
    pub fn delta(&self, q: f64) -> (f64, f64) {
        let d = q - self.fixed_bearing_at;
        let (c, slope) = self.shaft(d.abs());
        (c - self.reference, slope * d.signum())
    }
}

/// The mesh friction's bristle stiffness over K1 where `gearbox.mesh_stiffness_factor` is absent: K1 itself, as the
/// hysteresis's Dahl stiffness (`gearbox.hysteresis_stiffness_factor`). Presliding then takes mu
/// of the gear's twist under the same torque (20 % at an efficiency of 0.8), and the friction a reversal of 2 mu of an
/// amplitude to turn round, which lowers the damping of a small ring below the friction law's (see the tests). The
/// energy budget does not choose it: with the friction booked as its whole power the belt axes, whose light pulleys
/// stick to the housing first, close their passes at K1, 3 K1 and 10 K1 alike (the one-axis belt drive under 1e-6 unaccounted,
/// gearbox loss 3.04659 J at all three; the T-shaped belt gantry 4e-6, 8.70004, 8.70027 and 8.70029 J; with the friction off 3.04944
/// and 8.82445 J). (The 1.4 and 2.0 % they missed at 10 K1 were the earlier bookkeeping's, of the store's rate.)
pub const MESH_STIFFNESS: f64 = 1.0;

#[derive(Debug, Clone, Copy, Default)]
pub struct GearTorque {
    /// Torque driving the output shaft.
    pub output: f64,
    /// Reaction that the motor shaft has to overcome.
    pub rotor: f64,
}

/// Below this power the efficiency fades out, so a gearbox at rest has no torque step.
const EFFICIENCY_FADE_W: f64 = 0.5;

/// The sub-step (s) a config integrates with, sim.dt_s / sim.substeps; the shipped one where it names none.
fn sub_step(cfg: &Config) -> Result<f64> {
    if cfg.get("sim.dt_s").is_err() || cfg.get("sim.substeps").is_err() {
        return Ok(62.5e-6 / 4.0);
    }
    Ok(cfg.positive("sim.dt_s")? / cfg.positive("sim.substeps")?)
}

/// A rigid solve's loss factors (`Gearbox::loss_factor`) at their fixed point: each is taken of the torque going into its
/// gearbox, which depends on the acceleration the factors give, so `next` gives the factors at the acceleration solved
/// with `loss`, from `start` (all 1, loss-free) until they settle to rounding. The efficiency's fade over the power is
/// weak (each round takes some 0.1 of what is left, on the linkage at 0.01 m/s), so a few rounds do; a loss-free one
/// settles in one.
pub fn settled_loss<T: AsRef<[f64]>>(start: T, mut next: impl FnMut(&T) -> T) -> T {
    let mut loss = start;
    for _ in 0..12 {
        let new = next(&loss);
        let settled = new.as_ref().iter().zip(loss.as_ref()).all(|(a, b)| (a - b).abs() <= 1e-14);
        loss = new;
        if settled {
            break;
        }
    }
    loss
}

/// A gearbox at one place of the nut on its screw (`Gearbox::here`): its springs there (`Gearbox::at`), the shaft's
/// compliance beyond the reference's and its slope along the travel, and `TravelCompliance::dampers` there.
struct Here<'a> {
    gear: std::borrow::Cow<'a, Gearbox>,
    dc: f64,
    slope: f64,
    dampers: Option<[f64; 4]>,
}

impl Gearbox {
    pub fn from_config(cfg: &Config) -> Result<Self> {
        // A negative backlash would turn the dead zone inside out (and `clamp` panics on that).
        let backlash = cfg.non_negative("gearbox.backlash_rad")?;
        let stiffness = cfg.positive("gearbox.stiffness_nm_rad")?;
        let lost = cfg.bool("effects.gearbox_lost_motion")?;
        let (band, width) =
            (cfg.non_negative("gearbox.lost_motion_band_rad")?, cfg.non_negative("gearbox.hysteresis_rad")?);
        let knees = [cfg.positive("gearbox.stiffness_t1_nm")?, cfg.positive("gearbox.stiffness_t2_nm")?];
        let upper = [cfg.positive("gearbox.stiffness_k2_nm_rad")?, cfg.positive("gearbox.stiffness_k3_nm_rad")?];
        if knees[1] < knees[0] {
            return Err(ConfigError::Invalid("gearbox.stiffness_t2_nm".into()));
        }
        let ratio = cfg.positive("gearbox.ratio")?;
        Ok(Self {
            ratio,
            stiffness,
            damping: cfg.non_negative("gearbox.damping_nm_s_rad")?,
            half_backlash: if cfg.bool("effects.gearbox_backlash")? { 0.5 * backlash } else { 0.0 },
            // With the feedback, at ambient; the machine follows the gearbox's temperature (`ThermalFeedback`).
            efficiency: match ThermalFeedback::from_config(cfg)? {
                Some(t) => t.gearbox_efficiency(0.0),
                None => Self::configured_efficiency(cfg)?,
            },
            band: if lost { band } else { 0.0 },
            band_compliance: 0.0,
            hysteresis: if lost { 0.5 * stiffness * width } else { 0.0 },
            dahl_stiffness: stiffness * Self::optional_factor(cfg, "gearbox.hysteresis_stiffness_factor")?,
            back_ratio: 1.0,
            anchor: [f64::NAN, 0.0],
            twist_scale: 1.0,
            knees: if cfg.bool("effects.gearbox_stiffness_curve")? { knees } else { [f64::INFINITY; 2] },
            upper,
            // A config without the switch (one written before 15 November 2026) has the faded efficiency.
            mesh_stiffness: if cfg.get("effects.gearbox_mesh_friction").is_ok()
                && cfg.bool("effects.gearbox_mesh_friction")?
            {
                stiffness * Self::optional_factor(cfg, "gearbox.mesh_stiffness_factor")?
            } else {
                0.0
            },
            mesh_anchor: f64::NAN,
            sub_step: sub_step(cfg)?,
            switch_width: 0.0,
            relax_stiffness: 0.0,
            relax_time: 0.0,
            travel: None,
            error: TransmissionError::from_config(cfg)?,
            loose: sim_core::Loose { geared: ratio != 1.0, ..Default::default() },
        })
    }

    /// The gear with the nut at `travel` along the screw: behind a screw whose stiffness follows the nut (`travel`), its
    /// springs K1, K2, K3 each in series with the shaft's compliance there less the reference's, dc, and the band's
    /// series spring c + dc (the flanks' own k_f stays: 1 / k_f = 1 / K1 - c). The screw's damper keeps its damping
    /// ratio, and it and the gear's damper in series are laid out at the screw's stiffness there, the damper and the
    /// Maxwell arm (`TravelCompliance::dampers`; an arm the build folded into the damper, faster than the integrator
    /// follows, stays folded). Itself otherwise. The nut sits on the shaft's point the rotor has turned to it, the rotor's
    /// angle over the ratio (`nut`); at a pose the joint's travel, which is that less the twist.
    ///
    /// The hysteresis is a friction across the gear's own flanks, so it acts on the gear's own twist, which the spring's
    /// force tells (F / K_g), not on the twist through the gear and the screw, which grows with the shaft at a force: its
    /// state lives on y = r x, x the contact twist and r = K1(here) / K1 (the reference's K1 x and K1(here) x are the
    /// same force), with the reference's T_h and sigma. Seen in x that is T_h r, sigma r^2 and the anchor (y0 / r, r z0),
    /// its twist kept as y0 with r beside it (`twist_scale`):
    /// the friction at the joint, K1 lever T_h / K_g, follows K1 as `Converter::apply_back` has it at the reference, the
    /// loop keeps its width 2 T_h / K1 in the twist, and a load carried along the stroke leaves the state where it was.
    /// Its store z^2 / (2 sigma) is the reference's in y; what the nut's place adds to y, x r'(s), is work on it the rotor
    /// does (`hysteresis_place`). The mesh friction's bristle, a stiffness of the gear's own flanks as the hysteresis's
    /// Dahl stiffness is, follows K1 as well: sigma_m r (its bound follows the spring's force there).
    pub fn at(&self, travel: f64) -> std::borrow::Cow<'_, Self> {
        self.here(travel).gear
    }

    /// `at` with the shaft's compliance and dampers it was worked out from, for the forces of one moment that all need
    /// them: worked out once a call, as the integrator asks at every stage.
    fn here(&self, travel: f64) -> Here<'_> {
        let Some(t) = self.travel else {
            return Here { gear: std::borrow::Cow::Borrowed(self), dc: 0.0, slope: 0.0, dampers: None };
        };
        let (dc, slope) = t.delta(travel);
        let series = |k: f64| 1.0 / (1.0 / k + dc);
        let r = series(self.stiffness) / self.stiffness;
        let mut here = Self {
            stiffness: series(self.stiffness),
            upper: self.upper.map(series),
            band_compliance: self.band_compliance + dc,
            hysteresis: self.hysteresis * r,
            dahl_stiffness: self.dahl_stiffness * r * r,
            mesh_stiffness: self.mesh_stiffness * r,
            anchor: [self.anchor[0], self.anchor[1] * r],
            twist_scale: r,
            travel: None,
            ..self.clone()
        };
        // At the reference itself the build's dampers, to the bit.
        let dampers = t.dampers(dc);
        if let Some([b, arm, tau, _]) = dampers.filter(|_| dc != 0.0) {
            if self.relax_stiffness > 0.0 {
                (here.damping, here.relax_stiffness, here.relax_time) = (b, arm, tau);
            } else {
                here.damping = b + arm * tau;
            }
        }
        Here { gear: std::borrow::Cow::Owned(here), dc, slope, dampers }
    }

    /// `here` where the rotor has turned the nut to (`nut`).
    fn here_at(&self, rotor_angle: f64) -> Here<'_> {
        self.here(self.nut(rotor_angle))
    }

    /// The gear where the screw behind it is softest over the joint's travel `lo..=hi` (`at`): the shaft's compliance
    /// grows with the nut's distance from the fixed bearing, so an end of the travel, or with both ends held the
    /// shaft's middle where the travel reaches it. Itself without a screw that follows the nut.
    pub fn softest(&self, (lo, hi): (f64, f64)) -> std::borrow::Cow<'_, Self> {
        let Some(t) = self.travel else { return std::borrow::Cow::Borrowed(self) };
        let middle = [-0.5, 0.5].map(|s| (t.fixed_bearing_at + s * t.length).clamp(lo, hi));
        let at = [lo, hi, middle[0], middle[1]].into_iter().max_by(|a, b| t.delta(*a).0.total_cmp(&t.delta(*b).0));
        self.at(at.unwrap_or(lo))
    }

    /// F^2 K_m'(s) / (2 K_m^2): what the Maxwell arm's store K_m (x - u)^2 / 2 gains per unit of the nut's place s at a
    /// fixed x and u, F = K_m (x - u) the arm's force (`at`: K_m follows the screw's stiffness). As with the spring's
    /// `travel_force`, the rotor feels it. 0 without an arm or with the dampers not laid out along the stroke.
    fn arm_place(&self, here: &Here, force: f64) -> f64 {
        if self.relax_stiffness == 0.0 || force == 0.0 {
            return 0.0;
        }
        let Some([_, arm, _, rate]) = here.dampers else { return 0.0 };
        0.5 * force * force * rate * here.slope / (arm * arm)
    }

    /// z x r'(s) / r: the work per unit of the nut's place s on the hysteresis's state, whose twist y = r x (`at`) the place
    /// moves at a fixed x by x r'(s) against its torque z / r (z the torque in x at the place). As with the spring's
    /// `travel_force`, the rotor feels it. r'(s) / r = -K1(s) c'(s), c the shaft's compliance. 0 without hysteresis or
    /// `travel`.
    fn hysteresis_place(&self, here: &Here, rotor_angle: f64, out_angle: f64, rate: f64) -> f64 {
        if self.travel.is_none() || !(self.hysteresis > 0.0) {
            return 0.0;
        }
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        let x = Self::contact(twist, e);
        if x == 0.0 {
            return 0.0;
        }
        let z = here.gear.hysteresis_torque(x, rate).0;
        -z * x * here.slope / (1.0 / self.stiffness + here.dc)
    }

    /// The nut's place along the screw in the dynamics: the shaft's point the rotor has turned to it, s = phi / i.
    fn nut(&self, rotor_angle: f64) -> f64 {
        rotor_angle / self.ratio - self.loose.slipped
    }

    /// T^2 c'(s) / 2, what the spring's energy falls by per unit of the nut's place s at a fixed twist, T the spring's
    /// force (`spring`): its complementary energy holds c T^2 / 2 of the compliance c(s) in series, so at a fixed twist
    /// dV / dc = -T^2 / 2. With s = phi / i the rotor feels it, not the nut: the shaft between the bearing and the nut
    /// grows by the material the rotor turns into it, and the nut passes the shaft's force T alone. 0 without `travel`.
    fn travel_force(&self, here: &Here, rotor_angle: f64, out_angle: f64) -> f64 {
        if self.travel.is_none() {
            return 0.0;
        }
        let (_, e) = self.beyond(rotor_angle, out_angle);
        if e == 0.0 {
            return 0.0;
        }
        let spring = here.gear.spring(e).0;
        0.5 * spring * spring * here.slope
    }

    /// An optional positive factor on K1 (1 where the key is absent, as the shipped files have it).
    fn optional_factor(cfg: &Config, key: &str) -> Result<f64> {
        if cfg.get(key).is_ok() { cfg.positive(key) } else { Ok(MESH_STIFFNESS) }
    }

    /// The efficiency as configured: 1 with effects.gearbox_efficiency off. With effects.gearbox_drag the teeth's
    /// alone (`GearDrag::tooth_efficiency`): `gearbox.efficiency` holds at `gearbox.efficiency_torque_nm` with the drag.
    pub fn configured_efficiency(cfg: &Config) -> Result<f64> {
        let efficiency = cfg.positive("gearbox.efficiency")?;
        if efficiency > 1.0 {
            return Err(ConfigError::Invalid("gearbox.efficiency".into()));
        }
        let at = cfg.positive("gearbox.efficiency_torque_nm")?;
        if !cfg.bool("effects.gearbox_efficiency")? {
            return Ok(1.0);
        }
        Ok(GearDrag::from_config(cfg)?.tooth_efficiency(efficiency, cfg.positive("gearbox.ratio")?, at))
    }

    /// A ratio of 1 is a direct drive: the table describes the coupling between motor and pulley, there is no
    /// gearbox, and what `loss_power` gives is the coupling's damping.
    pub fn is_coupling(&self) -> bool {
        self.ratio == 1.0
    }

    /// The flanks can separate: a backlash, a lost-motion band or a play of something loose.
    fn has_play(&self) -> bool {
        self.half_backlash + self.loose.half_play > 0.0 || self.band > 0.0
    }

    /// The most the train passes at the output before something in it slips (`loose`), infinite where nothing is.
    fn slip_limit(&self) -> f64 {
        let limit = if self.loose.rides() { self.loose.ride * self.loose.limit } else { self.loose.limit };
        limit * self.ratio.abs()
    }

    /// The flanks' own K1, k_f = K1 / (1 - c K1) (K1 itself without a series spring), and the torque T_b = k_f b / 2 at
    /// which they leave the band.
    fn flanks(&self) -> (f64, f64) {
        let kf = self.stiffness / (1.0 - self.band_compliance * self.stiffness);
        (kf, 0.5 * kf * self.band)
    }

    /// The spring's (torque, energy) at a twist `e` >= 0 beyond the dead zone: the lost-motion band, then the three
    /// segments in x = e - b/2.
    ///
    /// In the band the flanks twist e_f = sqrt(2 b T / k_f) and the series spring c T, so e = e_f + c T, a quadratic in
    /// sqrt(T), with the energy T e_f / 3 + c T^2 / 2; the band ends at e = b + c T_b. Beyond it the line K1 x reaches
    /// T_b at x = b/2 + c T_b (1 / K1 = 1 / k_f + c), and the energy there is k_f b^2 / 24 + K1 x^2 / 2. Without the
    /// series spring T = K1 e^2 / (2 b).
    pub fn spring(&self, e: f64) -> (f64, f64) {
        let (k1, b, c) = (self.stiffness, self.band, self.band_compliance);
        let (kf, tb) = self.flanks();
        if e < b && c == 0.0 {
            return (k1 * e * e / (2.0 * b), k1 * e * e * e / (6.0 * b));
        }
        if e < b + c * tb {
            let a = (2.0 * b / kf).sqrt();
            let s = 2.0 * e / (a + (a * a + 4.0 * c * e).sqrt());
            let t = s * s;
            return (t, t * (a * s / 3.0 + 0.5 * c * t));
        }
        let (x, base) = (e - 0.5 * b, kf * b * b / 24.0);
        let ([t1, t2], [k2, k3]) = (self.knees, self.upper);
        let x1 = t1 / k1;
        if x <= x1 {
            return (k1 * x, base + 0.5 * k1 * x * x);
        }
        let (x2, e1) = (x1 + (t2 - t1) / k2, base + 0.5 * t1 * x1);
        if x <= x2 {
            let t = t1 + k2 * (x - x1);
            return (t, e1 + 0.5 * (t1 + t) * (x - x1));
        }
        let t = t2 + k3 * (x - x2);
        (t, e1 + 0.5 * (t1 + t2) * (x2 - x1) + 0.5 * (t2 + t) * (x - x2))
    }

    /// The twist beyond the dead zone that the spring needs for `torque` >= 0: the inverse of `spring`.
    pub fn spring_twist(&self, torque: f64) -> f64 {
        let (k1, b) = (self.stiffness, self.band);
        let (kf, tb) = self.flanks();
        if torque < tb {
            return (2.0 * b * torque / kf).sqrt() + self.band_compliance * torque;
        }
        let ([t1, t2], [k2, k3]) = (self.knees, self.upper);
        let x = if torque <= t1 {
            torque / k1
        } else if torque <= t2 {
            t1 / k1 + (torque - t1) / k2
        } else {
            t1 / k1 + (t2 - t1) / k2 + (torque - t2) / k3
        };
        x + 0.5 * b
    }

    /// The twist at the output, rotor over ratio less output and what has slipped, and how far it is beyond the dead zone
    /// (>= 0).
    fn beyond(&self, rotor_angle: f64, out_angle: f64) -> (f64, f64) {
        let s = rotor_angle / self.ratio;
        let twist = s + self.error.at(s).0 - out_angle - self.loose.slipped;
        (twist, (twist.abs() - (self.half_backlash + self.loose.half_play)).max(0.0))
    }

    /// What a transmission error makes of the rotor's speed over the ratio, and of the flanks' torque over it at the rotor:
    /// 1 + e'(s). Without one exactly 1, so that `speed / ratio * passes` is the figure it was, to the last bit.
    fn passes(&self, rotor_angle: f64) -> f64 {
        1.0 + self.error.at(rotor_angle / self.ratio).1
    }

    /// Ends a step for a loose connection: where springs, hysteresis and arm hold more than it passes, it has slid by the
    /// twist beyond the one that holds its limit M, and its friction has taken M times that. The bisection (`holds`) is on
    /// the contact twist x, along which what they hold only grows from the anchor on.
    fn slide(&mut self, rotor_angle: f64, out_angle: f64, u: f64) {
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        let (x, limit) = (Self::contact(twist, e), self.slip_limit());
        let fell_from = std::mem::take(&mut self.loose.fell_from) * self.ratio.abs();
        // A limit that fell: what stood up to the old one goes with the springs' energy (`Loose::fell_from`).
        let here = self.at(self.nut(rotor_angle));
        let mut end = self.holds(&here, x, u, limit);
        let mut from = if fell_from > limit { self.holds(&here, x, u, fell_from) } else { end };
        let (pitch, was) = (self.loose.tooth, self.loose.slipped);
        let (mut slipped, mut left_mesh) = (was, false);
        if self.loose.ride > 0.0 && pitch > 0.0 && x != end {
            // A gear that ratchets: its teeth part at the limit and catch again at the next ones, a whole tooth on.
            let (rides, teeth) = (self.loose.rides(), was / pitch);
            let next = if x > end { (teeth + 1e-9).floor() + 1.0 } else { (teeth - 1e-9).ceil() - 1.0 } * pitch;
            if (was + x - end - next) * (x - end) >= 0.0 {
                end = x - (next - was);
                from = if from.abs() < end.abs() { end } else { from };
                // (Exactly there, so that they are in mesh.)
                slipped = next - (x - end);
            } else {
                left_mesh = !rides;
            }
        }
        let friction = |x: f64| here.hysteresis_torque(x, 0.0).0;
        let store = |x: f64, z: f64| {
            let friction = if z == 0.0 { 0.0 } else { z * z / (2.0 * here.dahl_stiffness) };
            here.spring(x.abs()).1 + friction + 0.5 * here.relax_stiffness * (x - u).powi(2)
        };
        // Where the hysteresis alone would hold more than the limit (stripped teeth), it holds the limit.
        let mut z = friction(end);
        let held = here.spring(end.abs()).0.copysign(end) + z + here.relax_stiffness * (end - u);
        let over = end != x && held.abs() > limit;
        if over {
            z = z.clamp(-limit, limit);
        }
        let heat = limit * (x - from).abs() + store(from, friction(from)) - store(end, z);
        let anchor = [end * here.twist_scale, z / here.twist_scale];
        if over {
            self.anchor = anchor;
        }
        self.loose.heat += heat;
        self.loose.slipped = slipped + (x - end);
        if left_mesh {
            self.loose.fell_from = self.loose.limit;
        }
    }

    /// The contact twist at which springs, hysteresis and the Maxwell arm at its state `u` hold `limit` where they stand beyond
    /// it at `x`, else `x`.
    fn holds(&self, here: &Self, x: f64, u: f64, limit: f64) -> f64 {
        if limit == f64::INFINITY || (x == 0.0 && (self.has_play() || self.hysteresis == 0.0)) {
            return x;
        }
        let held = |at: f64| {
            here.spring(at.abs()).0.copysign(at) + here.hysteresis_torque(at, 0.0).0 + here.relax_stiffness * (at - u)
        };
        let side = held(x).signum();
        // Flanks with play stay in touch, 1e-9 rad (or m) above the twist where they part and pass nothing, so that rounding
        // does not decide it; without play an arm wound the other way is slack at u.
        let (mut lo, mut hi) = (if self.has_play() { 1e-9 } else { (side * u).min(0.0) }, side * x);
        if held(x).abs() <= limit || hi <= lo {
            return x;
        }
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if held(side * mid) * side > limit { hi = mid } else { lo = mid }
        }
        side * lo
    }

    /// Factor on a torque at the output: efficiency when driving, 1 / (back efficiency) when driven back, the back
    /// efficiency being the efficiency times `back_ratio` (the same, 1 / efficiency, for a gear that loses alike).
    pub fn loss_factor(&self, output_torque: f64, output_speed: f64) -> f64 {
        let width = EFFICIENCY_FADE_W.max(self.switch_width * output_torque * output_torque);
        let t = smooth_sign(output_torque * output_speed / width);
        let back = || (self.efficiency * self.back_ratio).min(1.0);
        // Beyond the fade, where a moving axis mostly is, without the library's power.
        match t {
            1.0 => self.efficiency,
            -1.0 => 1.0 / back(),
            t if t >= 0.0 => self.efficiency.powf(t),
            t => back().powf(t),
        }
    }

    /// The stick decision of the efficiency's switch, on the least inertia `j` its output drives (kg m^2, or kg on a
    /// travel). The teeth's loss is a dry friction of up to T |ln eta| on the output, which stops it within a sub-step h
    /// from any speed below T |ln eta| h / J: there the step can only say that it sticks. So the switch goes over from
    /// driving to driven back within that speed (the power T^2 |ln eta| h / J) where that is more than the 0.5 W, and is a
    /// damper of c = J / h at the most, which RK4 follows (c h / J = 1 of its 2.78) with no step cut.
    pub fn fit_switch(&mut self, j: f64) {
        let back = (self.efficiency * self.back_ratio).min(1.0);
        let width = self.efficiency.ln().abs().max(back.ln().abs()) * self.sub_step / j;
        self.switch_width = if width.is_finite() && width > 0.0 { width } else { 0.0 };
    }

    /// The torque at the rotor against `friction` at the output (along a positive speed) that a lossless gearbox carrying
    /// `load` there does not have: the friction and the teeth's loss on all the gearbox passes, ((f + load) / loss - load)
    /// / i. For a feedforward beside a rigid model's loss-free one, which carries load / i itself.
    pub fn friction_at_rotor(&self, friction: f64, load: f64, output_speed: f64) -> f64 {
        let passed = friction + load;
        // As the gear itself (`torque_arm`): the mesh friction once its anchor is committed, else the faded efficiency.
        if self.mesh_stiffness > 0.0 && !self.mesh_anchor.is_nan() {
            let [lo, hi] = self.mesh_bounds(passed);
            let mesh = if output_speed == 0.0 {
                0.0
            } else if output_speed > 0.0 {
                hi
            } else {
                lo
            };
            return (friction + mesh) / self.ratio;
        }
        let loss = settled_loss([1.0], |&[loss]| [self.loss_factor(passed / loss, output_speed)])[0];
        (passed / loss - load) / self.ratio
    }

    /// `friction_at_rotor` along a plan (`Machine::planned_friction`): with effects.gearbox_mesh_friction the bristle of the
    /// mesh, whose friction `held` is taken on by `dt` at the output's speed within its bounds, stays bent when the plan
    /// stops. The faded efficiency, without it or in a rigid model, which does not commit its gears, holds nothing.
    pub fn planned_friction_at_rotor(&self, friction: f64, load: f64, speed: f64, held: &mut f64, dt: f64) -> f64 {
        if self.mesh_stiffness == 0.0 || self.mesh_anchor.is_nan() {
            return self.friction_at_rotor(friction, load, speed);
        }
        let [lo, hi] = self.mesh_bounds(friction + load);
        *held = (*held + self.mesh_stiffness * speed * dt).clamp(lo, hi);
        (friction + *held) / self.ratio
    }

    /// `mesh_friction`'s bounds by the torque T the gear gives the output, not the T + f that goes in: f = T (1 / eta - 1)
    /// driving it, f = -T b / (1 + b) driven back with the back bound's share b.
    fn mesh_bounds(&self, output: f64) -> [f64; 2] {
        let back = self.back_share();
        let (driving, back) = (output * (1.0 / self.efficiency - 1.0), -output * back / (1.0 + back));
        [driving.min(back), driving.max(back)]
    }

    /// The mesh friction's bound driven back, as a share of the torque going in (`mesh_friction`).
    fn back_share(&self) -> f64 {
        if self.back_ratio == 1.0 {
            1.0 - self.efficiency
        } else {
            (1.0 / (self.efficiency * self.back_ratio) - 1.0).max(0.0)
        }
    }

    /// The contact twist x: the twist beyond the dead zone with its sign, 0 inside it.
    fn contact(twist: f64, e: f64) -> f64 {
        if e == 0.0 { 0.0 } else { e.copysign(twist) }
    }

    /// The hysteresis torque z at the contact twist `x` and its slope dz/dx: Dahl's law solved from the anchor for a twist
    /// that ran one way to `x`, z = s T_h - (s T_h - z0) exp(-sigma |x - x0| / T_h), s the sign of x - x0, or of the
    /// twist's `rate` at the anchor itself (where a step has just ended). Behind a screw whose stiffness follows the nut
    /// the anchor's twist is y0 and x - x0 is (x r - y0) / r (`twist_scale`), and at the anchor `rate` is the gear's own
    /// twist's, y' / r (`loss_arm`).
    pub fn hysteresis_torque(&self, x: f64, rate: f64) -> (f64, f64) {
        let (th, [y0, z0], r) = (self.hysteresis, self.anchor, self.twist_scale);
        if th == 0.0 || y0.is_nan() {
            return (0.0, 0.0);
        }
        let y = x * r;
        let s = if y > y0 || (y == y0 && rate >= 0.0) { 1.0 } else { -1.0 };
        let z = s * th - (s * th - z0) * (-self.dahl_stiffness * (y - y0).abs() / r / th).exp();
        (z, self.dahl_stiffness * (1.0 - s * z / th))
    }

    /// The hysteresis anchors of `gears`, two numbers each, and the mesh friction's where it has one: what `commit`
    /// carries between steps (`Machine::memory`).
    pub fn anchors<'a>(gears: impl IntoIterator<Item = &'a Gearbox>) -> Vec<f64> {
        gears
            .into_iter()
            .flat_map(|g| g.anchor.into_iter().chain((g.mesh_stiffness > 0.0).then_some(g.mesh_anchor)))
            .collect()
    }

    /// Sets back what `anchors` gave (`Machine::set_memory`).
    pub fn set_anchors<'a>(gears: impl IntoIterator<Item = &'a mut Gearbox>, memory: &[f64]) {
        let mut memory = memory.iter().copied();
        for g in gears {
            if let (Some(x), Some(z)) = (memory.next(), memory.next()) {
                g.anchor = [x, z];
            }
            if g.mesh_stiffness > 0.0
                && let Some(a) = memory.next()
            {
                g.mesh_anchor = a;
            }
        }
    }

    /// Ends a step: the hysteresis's state moves on to the twist the step ended at (`Machine::after_step`).
    pub fn commit(&mut self, rotor_angle: f64, out_angle: f64) {
        debug_assert!(self.relax_stiffness == 0.0, "a gear with a Maxwell arm takes its state: `commit_with`");
        self.commit_with(rotor_angle, out_angle, 0.0);
    }

    /// `commit` with the Maxwell arm at its state `u` (`arm`): a loose connection carries it with the springs.
    pub fn commit_with(&mut self, rotor_angle: f64, out_angle: f64, u: f64) {
        if self.loose.limit.is_finite() {
            self.slide(rotor_angle, out_angle, u);
        }
        // The mesh friction first, with the hysteresis's torque from its anchor as the step had it, and its bristle
        // where the nut is (`at`).
        if self.mesh_stiffness > 0.0 {
            let here = self.at(self.nut(rotor_angle));
            let f = here.mesh_friction(self.held_torque(rotor_angle, out_angle), out_angle);
            self.mesh_anchor = out_angle - f / here.mesh_stiffness;
        }
        if self.hysteresis == 0.0 {
            return;
        }
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        let x = Self::contact(twist, e);
        // Behind a screw whose stiffness follows the nut, kept on the reference's twist y = r x (`at`).
        let here = self.at(self.nut(rotor_angle));
        let r = here.twist_scale;
        self.anchor = [x * r, here.hysteresis_torque(x, 0.0).0 / r];
    }

    /// The torques without the Maxwell arm (`arm`): a gear's whole torque where it has none.
    pub fn torque(&self, rotor_angle: f64, rotor_speed: f64, out_angle: f64, out_speed: f64) -> GearTorque {
        debug_assert!(self.relax_stiffness == 0.0, "a gear with a Maxwell arm takes its state: `torque_with`");
        self.torque_arm(&self.here_at(rotor_angle), [rotor_angle, rotor_speed, out_angle, out_speed], 0.0)
    }

    /// `torque` with the Maxwell arm at its state `u` (`arm`).
    pub fn torque_with(
        &self,
        rotor_angle: f64,
        rotor_speed: f64,
        out_angle: f64,
        out_speed: f64,
        u: f64,
    ) -> GearTorque {
        self.torque_and_arm([rotor_angle, rotor_speed, out_angle, out_speed], u).0
    }

    /// `torque_with` at the motion [rotor angle, rotor speed, output angle, output speed], and the rate of the arm's state
    /// (`arm`'s second), which the integrator wants with it.
    pub fn torque_and_arm(&self, motion: [f64; 4], u: f64) -> (GearTorque, f64) {
        let here = self.here_at(motion[0]);
        let (arm, rate) = self.arm_at(&here, motion[0], motion[2], u);
        (self.torque_arm(&here, motion, arm), rate)
    }

    /// `torque` with the arm's force `arm` beside the damping: the flanks pass it as they do the damping's, nothing
    /// within the dead zone.
    fn torque_arm(&self, here: &Here, motion: [f64; 4], arm: f64) -> GearTorque {
        let [rotor_angle, rotor_speed, out_angle, out_speed] = motion;
        if self.travel.is_some() {
            // The springs at the nut's place, and where the flanks pass a torque the rotor feels the place's own force:
            // its reaction is dV / dphi = (T - T^2 c' / 2 + F^2 K_m' / (2 K_m^2)) / i, the arm's store's too, and the
            // work the place does on the hysteresis's state (`hysteresis_place`).
            let mut t = here.gear.torque_here(motion, arm);
            if t.rotor != 0.0 {
                let rate = rotor_speed / self.ratio * self.passes(rotor_angle) - out_speed;
                let place = self.arm_place(here, arm) + self.hysteresis_place(here, rotor_angle, out_angle, rate);
                t.rotor -= (self.travel_force(here, rotor_angle, out_angle) - place) / self.ratio;
            }
            return t;
        }
        self.torque_here(motion, arm)
    }

    /// `torque_arm` of a gear whose springs are those of the nut's place already (`at`), without the place's own force.
    fn torque_here(&self, [rotor_angle, rotor_speed, out_angle, out_speed]: [f64; 4], arm: f64) -> GearTorque {
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        // In the backlash the flanks are apart; without play they touch at zero twist too, where the damper
        // and the hysteresis act.
        if e == 0.0 && self.has_play() {
            return GearTorque { output: 0.0, rotor: 0.0 };
        }
        let passes = self.passes(rotor_angle);
        let rate = rotor_speed / self.ratio * passes - out_speed;
        let held = self.spring(e).0.copysign(twist) + self.hysteresis_torque(Self::contact(twist, e), rate).0;
        // Within a step the springs stand beyond a loose connection's limit by what it slides (`slide`).
        let limit = self.slip_limit();
        let torque = (held + self.damping * rate + arm).clamp(-limit, limit);
        let held = held.clamp(-limit, limit);
        // Tooth flanks can push but not pull: while they separate fast, the damping must not reverse the torque.
        if self.has_play() && torque * twist < 0.0 {
            return GearTorque { output: 0.0, rotor: 0.0 };
        }
        // Before the first step's commit (and in a machine that does not commit its gears) the faded efficiency.
        if self.mesh_stiffness > 0.0 && !self.mesh_anchor.is_nan() {
            return GearTorque {
                output: torque - self.mesh_friction(held, out_angle),
                rotor: torque / self.ratio * passes,
            };
        }
        GearTorque { output: torque * self.loss_factor(torque, out_speed), rotor: torque / self.ratio * passes }
    }

    /// With effects.gearbox_mesh_friction: the friction in the mesh at the output, against the housing, when the gear
    /// passes `held` (its spring's and hysteresis's torque) at the output angle `out_angle`. It opposes the output's
    /// motion, bounded by mu |held| with mu = 1 - eta (eta the teeth's efficiency), so that driving the output gets
    /// eta held and driven back it takes (1 + mu) held: the back-driving efficiency is 1 / (1 + mu) = 1 / (2 - eta).
    /// A gear with its own back efficiency (`back_ratio` r not 1: a screw's or a worm's lead angle) is driven back at
    /// exactly eta r, as `loss_factor` has it: the bound there is 1 / (eta r) - 1 (a worm of 0.763 driving and 0.693
    /// back would get 0.734 back from r / (2 - eta)). At
    /// rest it sticks: an elastic-plastic bristle of `mesh_stiffness` from the anchor where the last step left it, the
    /// friction sigma (out - anchor) up to the bound. 0 before the first step's commit (the gear then has the faded
    /// efficiency) and with the effect off.
    pub fn mesh_friction(&self, held: f64, out_angle: f64) -> f64 {
        if self.mesh_stiffness == 0.0 || self.mesh_anchor.is_nan() {
            return 0.0;
        }
        // The friction's sign against the held torque's: with it the output is driven (eta held), against it driven back.
        let driving = (1.0 - self.efficiency) * held.abs();
        let back = self.back_share() * held.abs();
        let (lo, hi) = if held >= 0.0 { (-back, driving) } else { (-driving, back) };
        (self.mesh_stiffness * (out_angle - self.mesh_anchor)).clamp(lo, hi)
    }

    /// The torque the spring and hysteresis pass at the rotor and output angles at rest, the damping left out (the
    /// friction's bound is on it).
    fn held_torque(&self, rotor_angle: f64, out_angle: f64) -> f64 {
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        if e == 0.0 && (self.has_play() || self.hysteresis == 0.0) {
            return 0.0;
        }
        let here = self.at(self.nut(rotor_angle));
        here.spring(e).0.copysign(twist) + here.hysteresis_torque(Self::contact(twist, e), 0.0).0
    }

    /// The Maxwell arm's force and the rate of its state `u` (`relax_stiffness`): with x the contact twist (0 in the dead
    /// zone), F = K_m (x - u) and du/dt = (x - u) / tau. At rest u = x and the arm carries nothing, so the static
    /// stiffness is the series spring's. (0, 0) without an arm.
    ///
    /// For a gear of K1 at the joint, K_g, damping c across it and a converter of K_c in series (node between them
    /// massless), the series pair is K_c (K_g + c s) / (K_c + K_g + c s); the arm's K_m = K_c^2 / (K_c + K_g) and
    /// tau = c / (K_c + K_g) give the same beside K_s = K_c K_g / (K_c + K_g): K_s + K_m tau s / (1 + tau s). The arm
    /// is the K1 line's: over the lost-motion band and the stiffness curve's upper segments the gear is softer, and
    /// there the arm stays the K1 line's. In the dead zone its force does not reach the flanks (`torque_with`) and it
    /// relaxes towards x = 0 by the same law.
    pub fn arm(&self, rotor_angle: f64, out_angle: f64, u: f64) -> (f64, f64) {
        self.arm_at(&self.here_at(rotor_angle), rotor_angle, out_angle, u)
    }

    /// `arm` with the gear's springs at the nut's place known.
    fn arm_at(&self, here: &Here, rotor_angle: f64, out_angle: f64, u: f64) -> (f64, f64) {
        if self.relax_stiffness == 0.0 {
            return (0.0, 0.0);
        }
        let here = &here.gear;
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        // The arm winds with the springs: on a loose connection that slides within the step, no further than they hold.
        let d = self.holds(here, Self::contact(twist, e), u, self.slip_limit()) - u;
        (here.relax_stiffness * d, d / here.relax_time)
    }

    /// The arm's state at rest: the contact twist, where it carries nothing.
    pub fn arm_rest(&self, rotor_angle: f64, out_angle: f64) -> f64 {
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        Self::contact(twist, e)
    }

    /// `energy` with the arm's spring at its state `u`, K_m (x - u)^2 / 2 (K_m at the nut's place, `at`).
    pub fn energy_with(&self, rotor_angle: f64, out_angle: f64, u: f64) -> f64 {
        let f = self.arm(rotor_angle, out_angle, u).0;
        let store = || 0.5 * f * f / self.at(self.nut(rotor_angle)).relax_stiffness;
        self.energy(rotor_angle, out_angle) + if f == 0.0 { 0.0 } else { store() }
    }

    /// The viscous damping the gear puts on a ring of `omega` rad/s for the modes: `damping`, and the arm's
    /// K_m tau / (1 + (omega tau)^2) (the imaginary part of its K_m i omega tau / (1 + i omega tau) over omega).
    pub fn damping_at(&self, omega: f64) -> f64 {
        if self.relax_stiffness == 0.0 {
            return self.damping;
        }
        let wt = omega * self.relax_time;
        self.damping + self.relax_stiffness * self.relax_time / (1.0 + wt * wt)
    }

    /// The twist beyond the backlash that transmits `output_torque` at rest, with its sign: the spring's alone.
    pub fn spring_twist_signed(&self, output_torque: f64) -> f64 {
        if output_torque == 0.0 { 0.0 } else { self.spring_twist(output_torque.abs()).copysign(output_torque) }
    }

    /// Twist at rest that transmits `output_torque`, on the matching side of the backlash.
    pub fn static_twist(&self, output_torque: f64) -> f64 {
        let twist = if output_torque == 0.0 {
            0.0
        } else {
            (self.spring_twist(output_torque.abs()) + (self.half_backlash + self.loose.half_play))
                .copysign(output_torque)
        };
        twist + self.loose.slipped
    }

    /// The rotor's angle over the ratio less the output's place `travel` at rest: `static_twist` less the transmission
    /// error there, the nut on the shaft's point `travel` plus the twist (`at`), which
    /// one step from the twist at `travel` finds to (c' x)^2 of it.
    pub fn static_twist_at(&self, travel: f64, output_torque: f64) -> f64 {
        let mut twist = self.at(travel).static_twist(output_torque);
        if self.travel.is_some() {
            twist = self.at(travel + twist - self.loose.slipped).static_twist(output_torque);
        }
        // The rotor stands where s + e(s) is the output's place plus the twist: |e'| < 1 makes this contract, and a
        // measured e' of some 1e-3 settles in a few rounds.
        let mut ahead = twist;
        for _ in 0..if self.error.0.is_empty() { 0 } else { 50 } {
            ahead = twist - self.error.at(travel + ahead).0;
        }
        ahead
    }

    /// What the rotor holds at rest, times the ratio, against a torque F at the output with the nut at `travel`: the
    /// spring passes F, and behind a screw whose stiffness follows the nut the rotor feels F - F^2 c' / 2
    /// (`travel_force`). F itself otherwise.
    pub fn held_at(&self, travel: f64, output_torque: f64) -> f64 {
        let slope = self.travel.map_or(0.0, |t| t.delta(travel).1);
        output_torque - 0.5 * output_torque * output_torque * slope
    }

    /// The energy in the spring and in the hysteresis's state, z^2 / (2 sigma). Not the mesh friction's bristle: see
    /// `loss_power`.
    pub fn energy(&self, rotor_angle: f64, out_angle: f64) -> f64 {
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        let here = self.at(self.nut(rotor_angle));
        let z = here.hysteresis_torque(Self::contact(twist, e), 0.0).0;
        here.spring(e).1 + if z == 0.0 { 0.0 } else { z * z / (2.0 * here.dahl_stiffness) }
    }

    /// Power the gearbox takes, W: what the rotor puts in less what the output gives the pulley and what spring and
    /// hysteresis store. The efficiency loss, the damping and the hysteresis's friction, s x' z^2 / T_h.
    ///
    /// The mesh friction counts as F w, all of its power: its bristle's store F^2 / (2 sigma) is neither in `energy`
    /// nor taken off here. Its rate, F dF/dt / sigma, depends on whether the bristle sticks or slides, which at a
    /// step's end (where `commit` leaves it exactly at its bound) says nothing about the step itself: there the anchor
    /// stands, the output runs many bristle lengths (0.1 m/s over 62.5 us is 6e-6 m against mu |held| / sigma = 1e-7 m on
    /// a carriage hung in four cables) and the friction slides at the bound throughout, also where the bound grew faster than
    /// sigma w at the ends. Booked that way it missed 1.80 J of 38.17 J on that carriage's cycle, at any step
    /// (dt / 4 the same), and 10.8 J at 3 sigma. Left out, what is not booked is the store itself, at most
    /// (mu |held|)^2 / (2 sigma) per gear: 4e-7 J there.
    pub fn loss_power(&self, rotor_angle: f64, rotor_speed: f64, out_angle: f64, out_speed: f64) -> f64 {
        self.loss_arm(&self.here_at(rotor_angle), [rotor_angle, rotor_speed, out_angle, out_speed], (0.0, 0.0))
    }

    /// `loss_power` with the arm at its state `u`: the arm's store (`energy_with`) is taken off too, so that its damper's
    /// power, K_m (x - u)^2 / tau, is in the loss.
    pub fn loss_power_with(&self, rotor_angle: f64, rotor_speed: f64, out_angle: f64, out_speed: f64, u: f64) -> f64 {
        let here = self.here_at(rotor_angle);
        let arm = self.arm_at(&here, rotor_angle, out_angle, u);
        self.loss_arm(&here, [rotor_angle, rotor_speed, out_angle, out_speed], arm)
    }

    fn loss_arm(&self, at: &Here, motion: [f64; 4], (arm, arm_rate): (f64, f64)) -> f64 {
        let ([rotor_angle, rotor_speed, out_angle, out_speed], here) = (motion, &at.gear);
        let t = self.torque_arm(at, motion, arm);
        let (twist, e) = self.beyond(rotor_angle, out_angle);
        // The arm's store's change with the nut's place (`arm_place`) is stored, not lost.
        let place = self.arm_place(at, arm) * rotor_speed / self.ratio;
        if e == 0.0 && self.has_play() {
            // The contact twist stands at 0: the arm's store changes by -F du/dt and with its place alone.
            return t.rotor * rotor_speed - t.output * out_speed + arm * arm_rate - place;
        }
        let rate = rotor_speed / self.ratio * self.passes(rotor_angle) - out_speed;
        let x = Self::contact(twist, e);
        // The hysteresis's twist y = r x moves with the nut's place too (`hysteresis_place`): its store follows y, and at
        // the anchor its branch goes by y' / r = x' + moved s', which a nut travelling at a standing twist turns alone.
        let z = here.hysteresis_torque(x, rate).0;
        let moved = if z == 0.0 { 0.0 } else { self.hysteresis_place(at, rotor_angle, out_angle, rate) / z };
        let (z, slope) = here.hysteresis_torque(x, rate + moved * rotor_speed / self.ratio);
        let stored = if z == 0.0 { 0.0 } else { z * slope / here.dahl_stiffness };
        // While a loose connection slides, springs and hysteresis stand still and its friction takes the rest (`slide` books
        // it): what is left is what the arm's damper takes as it relaxes.
        let held = here.spring(e).0.copysign(twist) + z + arm;
        if held * rate > 0.0 && held.abs() >= self.slip_limit() * (1.0 - 1e-9) {
            return t.rotor * rotor_speed - t.output * out_speed - held * rate + arm * arm_rate - place
                + self.travel_force(at, rotor_angle, out_angle) * rotor_speed / self.ratio
                - stored * moved * rotor_speed / self.ratio;
        }
        // The store's change with the nut's place, -T^2 c' s' / 2 (`travel_force`), is not lost.
        t.rotor * rotor_speed
            - t.output * out_speed
            - (here.spring(e).0.copysign(twist) + stored) * rate
            - stored * moved * rotor_speed / self.ratio
            - arm * (rate - arm_rate)
            - place
            + self.travel_force(at, rotor_angle, out_angle) * rotor_speed / self.ratio
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn belt() -> Belt {
        Belt {
            ea: 5e5,
            damping: 0.0,
            damping_time: 0.0,
            pretension: 300.0,
            slack: true,
            mass_per_m: 0.0,
            tooth_length: 0.0,
        }
    }

    /// The shortcuts far out are the library's own answers to the bit: exp(-x^2) beyond x^2 = 746 (the smallest number is
    /// exp(-745.13)), tanh from 20 on (1 - tanh = 2 exp(-40) = 8.5e-18, under half the last place below 1), and the
    /// loss factor beyond its fade: eta driving, 1 / (eta b) driven back, here 0.9 and 1 / (0.9 x 0.8) = 1.3889 at 100 W
    /// against the fade's 0.5 W.
    #[test]
    fn the_shortcuts_far_out_change_nothing() {
        for k in 0..4000 {
            let x = 0.01 * f64::from(k) - 5.0;
            assert_eq!(bell(x), (-x.powi(2)).exp(), "bell at {x}");
            assert_eq!(smooth_sign(x), x.tanh(), "tanh at {x}");
            assert_eq!(smooth_sign(-x), (-x).tanh(), "tanh at -{x}");
        }
        let gear = Gearbox { efficiency: 0.9, back_ratio: 0.8, ..gearbox() };
        assert_eq!(gear.loss_factor(100.0, 1.0), 0.9);
        assert!((gear.loss_factor(100.0, -1.0) * 0.72 - 1.0).abs() < 1e-15);
        // In the fade: eta^tanh(P / 0.5 W), at 0.25 W 0.9^0.46212 = 0.95247.
        assert!((gear.loss_factor(0.25, 1.0) - 0.9f64.powf(0.5f64.tanh())).abs() < 1e-15);
    }

    /// By hand: a clamp that holds 200 N of a section at 300 N lets out L / (1 + 200 / EA) - L / (1 + 300 / EA) of belt, and
    /// its friction takes 200 (1 + 200 / (2 EA)) N times that; under its limit it does nothing.
    #[test]
    fn a_loose_clamp_pays_belt_out_until_it_holds() {
        let (b, mut clamp) = (belt(), sim_core::Loose { limit: 200.0, ..Default::default() });
        let mat = b.rest_length(1.2);
        b.pay_out(1.2, mat, &mut clamp);
        let paid = 1.2 / (1.0 + 200.0 / 5e5) - 1.2 / (1.0 + 300.0 / 5e5);
        assert!((clamp.slipped - paid).abs() < 1e-15 && (clamp.heat - 200.0 * 1.0002 * paid).abs() < 1e-12);
        assert!((b.section(1.2, mat + paid, 0.0, 0.0).tension - 200.0).abs() < 1e-6);
        // A limit that has just fallen lets go of what stands beyond it: the section's energy falls from 300 N to 200 N.
        let mut fell = sim_core::Loose { limit: 200.0, fell_from: f64::INFINITY, ..Default::default() };
        b.pay_out(1.2, mat, &mut fell);
        assert!((fell.heat / (0.5 * (300.0 + 200.0) * paid) - 1.0).abs() < 1e-3 && fell.fell_from == 0.0, "{fell:?}");
        // From 250 N: what stood beyond that has slid at 200 N, the rest goes with the energy from 250 N to 200 N.
        let mut fell = sim_core::Loose { limit: 200.0, fell_from: 250.0, ..Default::default() };
        b.pay_out(1.2, mat, &mut fell);
        assert!((fell.heat / (0.5 * paid * (200.0 + 225.0)) - 1.0).abs() < 1e-3, "{fell:?}");
        assert_eq!(b.section_held(1.2, mat, 0.0, 0.0, 200.0).tension, 200.0);
        let once = clamp;
        b.pay_out(1.19, mat + paid, &mut clamp);
        assert_eq!(clamp, once);
    }

    #[test]
    fn belt_tension_is_ea_strain_and_pretension_at_rest() {
        let b = belt();
        let mat = b.rest_length(1.2);
        assert!((b.section(1.2, mat, 0.0, 0.0).tension - 300.0).abs() < 1e-9);
        // k = EA / L: 1 mm more on about 1.2 m of belt.
        let more = b.section(1.201, mat, 0.0, 0.0).tension - 300.0;
        assert!((more - 5e5 * 0.001 / mat).abs() < 1e-6);
    }

    #[test]
    fn belt_tension_cannot_go_below_zero_unless_slack_is_off() {
        let mut b = belt();
        assert_eq!(b.section(0.99, 1.0, 0.0, 0.0).tension, 0.0);
        assert_eq!(b.energy(0.99, 1.0), 0.0);
        b.slack = false;
        assert!(b.section(0.99, 1.0, 0.0, 0.0).tension < 0.0);
    }

    #[test]
    fn belt_damping_acts_on_the_stretch_rate() {
        let mut b = belt();
        b.damping = 100.0;
        let mat = b.rest_length(1.0);
        let still = b.section(1.0, mat, 0.0, 0.0).tension;
        assert!((b.section(1.0, mat, 0.5, 0.2).tension - still - 100.0 * 0.3).abs() < 1e-9);
    }

    /// Material damping c = k tau with k = EA / L: 0.5 m of belt is four times as stiff as 2 m and damps
    /// four times as hard.
    #[test]
    fn material_damping_scales_with_the_section_stiffness() {
        let mut b = belt();
        b.damping_time = 2e-4;
        // Stretching at 0.3 m/s. Short: k = 5e5 / 0.5 = 1e6 N/m, c = 200 N s/m, 60 N.
        // Long: k = 5e5 / 2 = 2.5e5 N/m, c = 50 N s/m, 15 N.
        for (mat, force) in [(0.5, 60.0), (2.0, 15.0)] {
            let still = b.section(mat + 0.001, mat, 0.0, 0.0).tension;
            let moving = b.section(mat + 0.001, mat, 0.5, 0.2).tension;
            assert!((moving - still - force).abs() < 1e-9, "{mat} m: {} N", moving - still);
        }
    }

    /// Tooth stiffness in series: a 1 m section that ends at one driven pulley with 2e6 N/m of tooth
    /// stiffness has 1 / (1 / 5e5 + 1 / 2e6) = 4e5 N/m, the same as 1.25 m of belt.
    #[test]
    fn teeth_in_mesh_are_a_spring_in_series_with_the_section() {
        let mut b = belt();
        b.tooth_length = b.ea / 2e6;
        let geo = 1.0 + b.tooth_length;
        let mat = b.rest_length(geo);
        assert!((b.section(geo, mat, 0.0, 0.0).tension - 300.0).abs() < 1e-9);
        let more = b.section(geo + 1e-4, mat, 0.0, 0.0).tension - 300.0;
        // The belt is already stretched by the pretension, hence the 0.1 % tolerance.
        assert!((more - 4e5 * 1e-4).abs() < 1e-3 * 40.0, "{more} N");
    }

    #[test]
    fn belt_forces_are_the_gradient_of_its_energy() {
        let b = belt();
        let (geo, mat, h) = (1.003, 1.0, 1e-7);
        let f = b.section(geo, mat, 0.0, 0.0);
        let d_geo = (b.energy(geo + h, mat) - b.energy(geo - h, mat)) / (2.0 * h);
        let d_mat = (b.energy(geo, mat + h) - b.energy(geo, mat - h)) / (2.0 * h);
        assert!((f.tension - d_geo).abs() < 1e-3, "{} vs {d_geo}", f.tension);
        assert!((f.material + d_mat).abs() < 1e-3, "{} vs {d_mat}", f.material);
    }

    #[test]
    fn static_material_meets_the_tension_offsets() {
        let b = belt();
        let geo = [1.0, 2.0, 1.5];
        let total: f64 = geo.iter().map(|g| b.rest_length(*g)).sum();
        let mat = b.static_material(&geo, &[0.0, 40.0, 0.0], total);
        assert!((mat.iter().sum::<f64>() - total).abs() < 1e-12);
        let t: Vec<f64> = geo.iter().zip(&mat).map(|(g, m)| b.section(*g, *m, 0.0, 0.0).tension).collect();
        assert!((t[1] - t[0] - 40.0).abs() < 1e-6 && (t[2] - t[0]).abs() < 1e-6, "{t:?}");
    }

    fn lugre() -> Lugre {
        Lugre {
            on: true,
            sigma0: 5e5,
            sigma1: 1500.0,
            damping_fade: true,
            viscous: 20.0,
            coulomb: 15.0,
            stiction: 20.0,
            stribeck_v: 0.01,
            preload: 200.0,
            load_dependent: true,
        }
    }

    /// effects.bristle_damping_fade: the bristles' damping fades with the speed: 1500 N s/m at rest, 1500 / e = 551.82 N s/m at v_d = 0.1 * 0.01 m/s,
    /// 1500 exp(-100) at the Stribeck speed. A breakaway with the bristles bent to the stiction level (s = 0.999 F_s /
    /// sigma0), the contact pulled from rest to 1 m/s at 1e4 m/s^2: the power the contact takes less what its bristles
    /// store, F v - sigma0 s ds/dt, never falls below 0 (passive); with a constant sigma1 it does, by up to
    /// v^2 (b - sigma1 (F_s / F_c - 1)) = 1 * (20 - 1500 / 3) = -480 W at 1 m/s, and gives back 5.7 mJ (Euler, 1 ns).
    #[test]
    fn the_bristle_damping_fades_so_that_a_breakaway_gives_no_energy_back() {
        let f = lugre();
        assert_eq!(f.damping(0.0), 1500.0);
        assert_eq!(Lugre { damping_fade: false, ..lugre() }.damping(0.01), 1500.0);
        assert!((f.damping(-1e-3) - 551.819).abs() < 1e-3 && f.damping(0.01) < 1e-40);
        let given_back = |constant: bool| {
            let f = Lugre { damping_fade: !constant, ..f.clone() };
            let (mut s, mut given, dt) = (0.999 * 20.0 / 5e5, 0.0, 1e-9);
            for step in 0..300_000 {
                let v = (1e4 * step as f64 * dt).min(1.0);
                let (force, s_dot) = f.eval(v, s, 1.0);
                given += (force * v - 5e5 * s * s_dot).min(0.0) * -dt;
                s += s_dot * dt;
            }
            given
        };
        assert!(given_back(false) < 1e-12, "{} J", given_back(false));
        assert!((given_back(true) - 5.7e-3).abs() < 0.3e-3, "{} J", given_back(true));
    }

    #[test]
    fn lugre_steady_sliding_is_coulomb_plus_viscous() {
        let f = lugre();
        // Steady state: ds/dt = 0, so s = g(v) sign(v) / sigma0.
        for v in [0.5, -0.5] {
            let s = f.level(v, 1.0) * v.signum() / f.sigma0;
            let (force, s_dot) = f.eval(v, s, 1.0);
            assert!(s_dot.abs() < 1e-12);
            assert!((force - v.signum() * (15.0 + 20.0 * 0.5)).abs() < 1e-9, "{force}");
        }
    }

    /// The planned force by hand: slid far at 0.5 m/s it is the steady 15 + 20 x 0.5 = 25 N. The plan stops: the bristles
    /// stay bent and hold 15 N (a function of the speed alone gives 0 there, which left the axis 35 um short of its
    /// target until the integrator had wound up). Turning back at -0.03 m/s for 1 ms, 30 um: g = 15 + 5 exp(-9) =
    /// 15.000617 N, sigma_0 30 um / g = 0.999959, so -g + (15 + g) exp(-0.999959) = -3.963553 N, less 20 x 0.03 = 0.6 N.
    #[test]
    fn the_planned_friction_holds_at_the_stop_what_the_guide_slid_with() {
        let (f, mut held) = (lugre(), 0.0);
        assert!(
            (0..1000).map(|_| f.planned(0.5, &mut held, 1.0, 1e-3)).last().is_some_and(|x| (x - 25.0).abs() < 1e-9)
        );
        assert!((f.planned(0.0, &mut held, 1.0, 1e-3) - 15.0).abs() < 1e-9);
        let back = f.planned(-0.03, &mut held, 1.0, 1e-3);
        assert!((back + 3.963553 + 0.6).abs() < 1e-5, "{back} N");
        // A slide's presliding state does the same; without one its smoothed level lets go.
        let slide = ShaftFriction { coulomb: 15.0, smoothing: 1e-3, presliding: 5e5, ..ShaftFriction::NONE };
        let mut held = 0.0;
        slide.planned(0.5, &mut held, 1.0);
        assert!((slide.planned(0.0, &mut held, 1e-3) - 15.0).abs() < 1e-9);
        assert_eq!(ShaftFriction { presliding: 0.0, ..slide }.planned(0.0, &mut held, 1e-3), 0.0);
    }

    /// Stiff bristles on a light contact at speed. By hand: 1e6 N/m, a level of 12 N and 2.5 m/s make the
    /// bristle state settle at 1e6 * 2.5 / 12 = 2.1e5 1/s. RK4 with the simulator's 15.625 us is stable up to
    /// 2.785 / 15.625 us = 1.78e5 1/s: beyond it the friction force grew without bound (seen with these two
    /// values at their bounds together in a real-machine config). Capped at 1e5 1/s the state settles, and
    /// sliding takes the level plus the viscous part as before: 12 N + 20 N s/m * 2.5 m/s = 62 N.
    #[test]
    fn lugre_with_stiff_bristles_at_speed_stays_stable_and_slides_at_its_level() {
        let l = Lugre { sigma0: 1e6, coulomb: 12.0, stiction: 20.0, damping_fade: false, ..lugre() };
        let (v, h, mut s) = (2.5, 15.625e-6, 0.0);
        for _ in 0..2000 {
            let rate = |s: f64| l.eval(v, s, 1.0).1;
            let (k1, k2) = (rate(s), rate(s + 0.5 * h * rate(s)));
            let k3 = rate(s + 0.5 * h * k2);
            s += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + rate(s + h * k3));
        }
        let (force, s_dot) = l.eval(v, s, 1.0);
        assert!((force - 62.0).abs() < 1e-6 && s_dot.abs() < 1e-9, "{force} N, bristles moving at {s_dot} m/s");
        // Below the cap nothing has changed: the force is sigma0 s + sigma1 ds/dt + viscous v with ds/dt = v - rate s.
        let (slow, s) = (0.1, 1e-5);
        let s_dot = slow - 1e6 * slow * s / l.level(slow, 1.0);
        assert_eq!(l.eval(slow, s, 1.0), (1e6 * s + 1500.0 * s_dot + 20.0 * slow, s_dot));
    }

    /// The friction view's curve, by hand for the test contact (Fc 15 N, Fs 20 N, b 20 N s/m, vs 0.01 m/s), as
    /// [Coulomb, viscous, stiction]: at 0.5 m/s 15, 10 and 5 exp(-2500) = 0 N; at 0.01 m/s 15, 0.2 and 5 / e =
    /// 1.83940 N; at -0.005 m/s -15, -0.1 and -5 exp(-0.25) = -3.89400 N. With the load scale 2 both levels double:
    /// 30, 0.2 and 3.67879 N at 0.01 m/s. In steady sliding the live split is the curve; held at rest by a bristle
    /// deflection of 1e-5 m (5 N) it is 5 * 15 / 20 = 3.75 N Coulomb and 1.25 N stiction.
    #[test]
    fn lugre_steady_curve_and_live_split_follow_the_formula() {
        let f = lugre();
        let close = |a: [f64; 3], b: [f64; 3]| a.iter().zip(&b).all(|(a, b)| (a - b).abs() < 1e-5);
        for (v, scale, expected) in [
            (0.5, 1.0, [15.0, 10.0, 0.0]),
            (0.01, 1.0, [15.0, 0.2, 1.83940]),
            (-0.005, 1.0, [-15.0, -0.1, -3.89400]),
            (0.01, 2.0, [30.0, 0.2, 3.67879]),
        ] {
            let steady = f.steady(v, scale);
            assert!(close(steady, expected), "{v} m/s: {steady:?}");
            let s = f.level(v, scale) * v.signum() / f.sigma0;
            assert!(close(f.split(v, s, scale), steady), "{v} m/s: {:?}", f.split(v, s, scale));
            assert!((f.split(v, s, scale).iter().sum::<f64>() - f.eval(v, s, scale).0).abs() < 1e-9);
        }
        assert!(close(f.split(0.0, 1e-5, 1.0), [3.75, 0.0, 1.25]), "{:?}", f.split(0.0, 1e-5, 1.0));
        assert_eq!(Lugre { on: false, ..lugre() }.steady(0.5, 1.0), [0.0; 3]);
    }

    /// A load scale of 0 leaves no friction level: the split is the viscous part alone, not NaN from 0 / 0.
    #[test]
    fn the_split_without_a_friction_level_is_the_viscous_part() {
        let f = lugre();
        assert_eq!(f.split(0.0, 0.0, 0.0), [0.0; 3]);
        assert_eq!(f.split(0.5, 1e-5, 0.0), [0.0, 10.0, 0.0]);
    }

    /// Loss powers by hand. Belt damping 100 N s/m stretched at 0.3 m/s: 100 * 0.3^2 = 9 W, whatever the stretch.
    /// Gearbox 5:1 at 90 % passing 2 N m at 50 rad/s out: 2 * 50 * 0.1 = 10 W; driven back, 2 / 0.9 * 50 - 2 * 50
    /// = 11.11 W; loss-free with 5 N m s/rad damping and the rotor 1 rad/s ahead at the output: 5 W. End stop with
    /// 200 N s/m, 1 mm beyond and moving on out at 0.1 m/s: 200 * 0.01 = 2 W.
    #[test]
    fn loss_powers_are_the_hand_calculated_ones() {
        let mut b = belt();
        b.damping = 100.0;
        let mat = b.rest_length(1.0);
        assert!(
            (b.loss_power(1.0, mat, 0.5, 0.2) - 9.0).abs() < 1e-9
                && (b.loss_power(1.003, mat, -0.1, 0.2) - 9.0).abs() < 1e-9
        );
        let mut g = gearbox();
        g.efficiency = 0.9;
        let twist = 5.0 * g.static_twist(2.0);
        assert!(
            (g.loss_power(twist, 250.0, 0.0, 50.0) - 10.0).abs() < 1e-9,
            "{}",
            g.loss_power(twist, 250.0, 0.0, 50.0)
        );
        assert!((g.loss_power(twist, -250.0, 0.0, -50.0) - (2.0 / 0.9 - 2.0) * 50.0).abs() < 1e-9);
        let g = Gearbox { damping: 5.0, half_backlash: 0.0, ..gearbox() };
        assert!((g.loss_power(5.0 * 1e-4, 5.0, 0.0, 0.0) - 5.0).abs() < 1e-9);
        let stop = HardStop { stiffness: 1e6, damping: 200.0, ..HardStop::NONE };
        assert!((stop.loss_power(1.001, 0.1, 1.0) - 2.0).abs() < 1e-9 && stop.loss_power(0.5, 0.1, 1.0) == 0.0);
    }

    /// A shock absorber (ACE MC3325EUM-1: 23.2 mm, 155 J, up to 40 kg) by hand. c = sqrt(2 155 40) / 0.0232 = 4799.8 N s/m.
    /// Without its spring a mass m that comes at v stops after m v / c: 40 kg with 155 J (2.7839 m/s) after 23.2 mm, its
    /// whole stroke, 10 kg with 155 J (5.5678 m/s) after half of it, 11.6 mm; the solid stop behind it is not met. Past the
    /// stroke, at 24.2 mm, it is: 1 mm of its 1e6 N/m and the spring's 3879.3 N/m of 24.2 mm push with 1093.88 N.
    #[test]
    fn a_shock_absorber_stops_its_energy_within_its_stroke_by_hand() {
        let damping = Buffer::damping_for(155.0, 40.0, 0.0232);
        assert!((damping - 4799.8).abs() < 0.1, "{damping}");
        let absorber = Buffer { stroke: 0.0232, stiffness: 0.0, damping };
        let stop = HardStop { stiffness: 1e6, damping: 200.0, buffer: Some(absorber) };
        for (mass, way) in [(40.0_f64, 0.0232), (10.0, 0.0116)] {
            let (mut x, mut v, dt, mut taken) = (1.0, (2.0 * 155.0 / mass).sqrt(), 1e-6, 0.0);
            for _ in 0..200_000 {
                taken += stop.loss_power(x, v, 1.0) * dt;
                let mid = v + stop.force(x, v, 1.0) / mass * dt / 2.0;
                (x, v) = (x + mid * dt, v + stop.force(x + mid * dt / 2.0, mid, 1.0) / mass * dt);
            }
            assert!((x - 1.0 - way).abs() < 1e-5 && (taken - 155.0).abs() < 0.5, "{mass} kg: {x}, {taken} J");
        }
        let sprung = HardStop { buffer: Some(Buffer { stiffness: 3879.3, ..absorber }), ..stop };
        assert!((sprung.force(1.0242, 0.0, 1.0) + 1093.88).abs() < 0.01, "{}", sprung.force(1.0242, 0.0, 1.0));
        let stored = 0.5 * 3879.3 * 0.0242f64.powi(2) + 0.5 * 1e6 * 1e-6;
        assert!((sprung.energy(1.0242, 1.0) - stored).abs() < 1e-9);
    }

    #[test]
    fn lugre_level_falls_from_stiction_to_coulomb() {
        let f = lugre();
        assert!((f.level(0.0, 1.0) - 20.0).abs() < 1e-12);
        assert!((f.level(1.0, 1.0) - 15.0).abs() < 1e-9);
        assert!(f.level(0.005, 1.0) < 20.0 && f.level(0.005, 1.0) > 15.0);
    }

    /// A stiction level given below the Coulomb level counts as the Coulomb level: the contact never slides
    /// harder than it breaks away. A stiction level above it is taken as given.
    #[test]
    fn lugre_stiction_is_never_below_coulomb() {
        let level = |stiction: f64| {
            let text = format!(
                "format_version = 1
[effects]
guide_friction = true
temperature = false
thermal_feedback = false
load_dependent_friction = false
[guide]
bristle_stiffness_n_m = 1e5
bristle_damping_n_s_m = 300.0
viscous_n_s_m = 20.0
coulomb_n = 26.0
stiction_n = {stiction:?}
stribeck_m_s = 0.01
preload_n = 200.0
"
            );
            let f = Lugre::from_config(&Config::parse(&text).unwrap(), "guide").unwrap();
            (f.level(0.0, 1.0), f.level(1.0, 1.0))
        };
        assert_eq!(level(20.0), (26.0, 26.0));
        assert_eq!(level(30.0), (30.0, 26.0));
    }

    /// 100 N s/m holding at 0.5 m/s is 50 N there; at an eighth of the speed (1/8)^(2/3) = 1/4 of it, 12.5 N (the line has
    /// 6.25 N), backwards at eight times the speed 4 times, 200 N (the line 400 N).
    #[test]
    fn the_film_drag_goes_with_the_speed_to_the_power_two_thirds() {
        let line = ShaftFriction { viscous: 100.0, ..ShaftFriction::NONE };
        let film = ShaftFriction { film: 0.5, ..line.clone() };
        for (speed, on, off) in [(0.5, 50.0, 50.0), (0.0625, 12.5, 6.25), (-4.0, -200.0, -400.0), (0.0, 0.0, 0.0)] {
            assert!((film.torque(speed) - on).abs() < 1e-12, "{speed}: {}", film.torque(speed));
            assert!((line.torque(speed) - off).abs() < 1e-12);
        }
    }

    #[test]
    fn lugre_levels_scale_with_guide_load_and_switch_off() {
        let mut f = lugre();
        assert!((f.load_scale(300.0, 100.0) - 500.0 / 300.0).abs() < 1e-12);
        assert!((f.level(0.0, 2.0) - 40.0).abs() < 1e-12);
        f.load_dependent = false;
        assert_eq!(f.load_scale(300.0, 100.0), 1.0);
        f.on = false;
        assert_eq!(f.eval(0.3, 1e-5, 1.0), (0.0, 0.0));
    }

    #[test]
    fn shaft_friction_is_coulomb_plus_viscous_away_from_rest() {
        let f = ShaftFriction { coulomb: 0.02, viscous: 1e-4, smoothing: 0.5, ..ShaftFriction::NONE };
        assert!((f.torque(100.0) - (0.02 + 0.01)).abs() < 1e-12);
        assert!((f.torque(-100.0) + (0.02 + 0.01)).abs() < 1e-12);
        assert_eq!(f.torque(0.0), 0.0);
    }

    #[test]
    fn ripple_and_cogging_are_periodic_and_invertible() {
        let r = Ripple { ripple: 0.02, ripple_order: 24.0, cogging: 0.01, cogging_order: 24.0 };
        let quarter = std::f64::consts::TAU / 24.0 / 4.0;
        assert!((r.apply(1.0, quarter) - (1.02 + 0.01)).abs() < 1e-12);
        assert!((r.apply(1.0, 0.3) - r.apply(1.0, 0.3 + std::f64::consts::TAU / 24.0)).abs() < 1e-12);
        assert!((r.apply(r.invert(0.7, 0.3), 0.3) - 0.7).abs() < 1e-12);
    }

    #[test]
    fn tooth_mesh_repeats_once_per_tooth() {
        let t = ToothMesh { force: 2.0, pitch: 0.005 };
        assert!((t.force(0.00125) - 2.0).abs() < 1e-12);
        assert!((t.force(0.001) - t.force(0.006)).abs() < 1e-9);
    }

    fn gearbox() -> Gearbox {
        Gearbox {
            ratio: 5.0,
            stiffness: 1e4,
            damping: 0.0,
            half_backlash: 4e-4,
            efficiency: 1.0,
            band: 0.0,
            band_compliance: 0.0,
            hysteresis: 0.0,
            dahl_stiffness: 1e4,
            back_ratio: 1.0,
            anchor: [f64::NAN, 0.0],
            twist_scale: 1.0,
            knees: [f64::INFINITY; 2],
            upper: [1e4; 2],
            mesh_stiffness: 0.0,
            mesh_anchor: f64::NAN,
            sub_step: 15.625e-6,
            switch_width: 0.0,
            relax_stiffness: 0.0,
            relax_time: 0.0,
            travel: None,
            error: Default::default(),
            loose: Default::default(),
        }
    }

    /// By hand, i = 5, e(s) = 1e-4 sin(20 s + 90 deg): at s = 0, e = 1e-4 rad and e' = 0; with the output at 0 and no
    /// play K1 = 1e4 N m/rad passes 1 N m, 0.2 N m at the rotor. At s = pi / 40 (20 s = 90 deg) e = 0 and
    /// e' = -20 * 1e-4 = -2e-3: an output 1e-4 rad behind s takes 1 N m and gives the rotor 0.998 / 5 = 0.1996 N m. The
    /// error does no work: with springs alone the rotor's power is the output's plus what the spring's energy rises by.
    #[test]
    fn a_transmission_error_moves_the_output_and_does_no_work() {
        let error = TransmissionError([[20.0, 1e-4, std::f64::consts::FRAC_PI_2]].into());
        let g = Gearbox { half_backlash: 0.0, error, ..gearbox() };
        let t = g.torque(0.0, 0.0, 0.0, 0.0);
        assert!((t.output - 1.0).abs() < 1e-9 && (t.rotor - 0.2).abs() < 1e-9, "{t:?}");
        let s = std::f64::consts::PI / 40.0;
        let t = g.torque(5.0 * s, 0.0, s - 1e-4, 0.0);
        assert!((t.output - 1.0).abs() < 1e-9 && (t.rotor - 0.1996).abs() < 1e-9, "{t:?}");
        let (phi, w, out, v, h) = (0.31, 40.0, 0.0615, 8.1, 1e-7);
        let t = g.torque(phi, w, out, v);
        let stored = (g.energy(phi + w * h, out + v * h) - g.energy(phi - w * h, out - v * h)) / (2.0 * h);
        let lost = t.rotor * w - t.output * v - stored;
        assert!(lost.abs() < 1e-5 * stored.abs(), "{lost} W of {stored} W");
        // At rest: the rotor stands where the flanks pass the output's load, 3 N m.
        let ahead = g.static_twist_at(0.7, 3.0);
        assert!((g.torque(5.0 * (0.7 + ahead), 0.0, 0.7, 0.0).output - 3.0).abs() < 1e-9);
        // Behind a rack of 40 mm/rad: the same error along the travel, 4e-6 m every 2 pi / 20 rad * 40 mm.
        let (e, slope) = g.error.behind(0.04).at(0.04 * s);
        assert!(e.abs() < 1e-18 && (slope + 2e-3).abs() < 1e-12, "{e} {slope}");
    }

    #[test]
    fn gearbox_transmits_nothing_inside_the_backlash() {
        let g = gearbox();
        // Output-side twist of +-4e-4 rad is free: that is 8e-4 rad of lost motion in total.
        assert_eq!(g.torque(5.0 * 3.9e-4, 0.0, 0.0, 0.0).output, 0.0);
        assert_eq!(g.torque(-5.0 * 3.9e-4, 0.0, 0.0, 0.0).output, 0.0);
        let t = g.torque(5.0 * 5e-4, 0.0, 0.0, 0.0);
        assert!((t.output - 1e4 * 1e-4).abs() < 1e-9 && (t.rotor - t.output / 5.0).abs() < 1e-12);
        assert!((g.static_twist(1.0) - (1e-4 + 4e-4)).abs() < 1e-15);
        assert!((g.torque(5.0 * g.static_twist(-2.0), 0.0, 0.0, 0.0).output + 2.0).abs() < 1e-9);
    }

    /// A gear without play passes its damper's torque at zero twist too: by hand c (w_r / i - w_o) = 0.2 (5 / 5 - 0.4) =
    /// 0.12 N m at the output, 0.024 at the rotor. Until 25 December 2026 it was 0 at exactly that twist, where a gear
    /// without load stands, and the linear model there had no damping from it. With play the flanks are apart.
    #[test]
    fn a_gear_without_play_damps_at_zero_twist() {
        let g = Gearbox { damping: 0.2, half_backlash: 0.0, ..gearbox() };
        let t = g.torque(0.0, 5.0, 0.0, 0.4);
        assert!((t.output - 0.12).abs() < 1e-15 && (t.rotor - 0.024).abs() < 1e-15, "{} {}", t.output, t.rotor);
        assert_eq!(Gearbox { half_backlash: 4e-4, ..g }.torque(0.0, 5.0, 0.0, 0.4).output, 0.0);
    }

    /// By hand: a strain wave gear that lets go at 0.4 N m at the motor, M = 2 N m at its output, turned on against a held output. Its spring
    /// winds up to M, 2e-4 rad, falls to 0.2 M while the teeth ride and catches again a whole tooth on, t = 2e-3 rad, whatever the
    /// step: after 6.1e-3 rad of twist it has jumped three. A jump takes the spring's fall, (M^2 - (0.2 M)^2) / (2 K1) =
    /// 1.92e-4 J, and the rest of the tooth at 0.2 M, 0.4 (2e-3 - 1.6e-4) = 7.36e-4 J. Sound (no limit) nothing of it is there.
    #[test]
    fn a_strain_wave_gear_ratchets_by_whole_teeth() {
        let run = |limit: f64| {
            let mut g = Gearbox { half_backlash: 0.0, ..gearbox() };
            (g.loose.limit, g.loose.tooth, g.loose.ride) = (limit, 2e-3, 0.2);
            for step in 0..=30_500 {
                g.commit(step as f64 * 2e-7 * g.ratio, 0.0);
            }
            g.loose
        };
        let loose = run(0.4);
        assert!((loose.slipped - 6e-3).abs() < 1e-12 && !loose.rides(), "{} rad", loose.slipped);
        assert!((loose.heat / (3.0 * 9.28e-4) - 1.0).abs() < 3e-3, "{} J", loose.heat);
        assert_eq!((run(f64::INFINITY).slipped, run(f64::INFINITY).heat), (0.0, 0.0));
    }

    /// By hand: a hub that holds 0.4 N m at the motor holds 0.4 i at the output. Turned one way against a held output the
    /// springs (backlash b/2, K1, hysteresis) wind up to that, the hub slides by the rest and its friction takes the limit
    /// times the way; turned back it follows the springs first. The work at the rotor is the springs' store, the losses and
    /// the friction's heat, and with an infinite limit nothing of it is there.
    #[test]
    fn a_loose_hub_slides_at_its_limit_and_its_friction_takes_the_rest() {
        let run = |limit: f64| {
            let mut g = Gearbox { hysteresis: 0.3, damping: 0.05, ..gearbox() };
            g.dahl_stiffness = g.stiffness;
            g.loose.limit = limit;
            let (dt, speed, mut phi) = (1e-5, 0.5 * g.ratio, 0.0);
            g.commit(0.0, 0.0);
            let (mut work, mut lost, mut most) = (0.0, 0.0, 0.0f64);
            for step in 0..4000 {
                let w = if step < 3000 { speed } else { -speed };
                // Trapezoids of the powers over the step, as the budget sums them.
                let powers =
                    |g: &Gearbox, phi: f64| (g.torque(phi, w, 0.0, 0.0).rotor * w, g.loss_power(phi, w, 0.0, 0.0));
                let before = powers(&g, phi);
                phi += w * dt;
                g.commit(phi, 0.0);
                let after = powers(&g, phi);
                work += 0.5 * dt * (before.0 + after.0);
                lost += 0.5 * dt * (before.1 + after.1);
                most = most.max(g.torque(phi, w, 0.0, 0.0).output.abs());
            }
            (g.clone(), work, lost, most, g.energy(phi, 0.0))
        };
        let (g, work, lost, most, stored) = run(0.4);
        let held = 0.4 * g.ratio;
        assert!((most / held - 1.0).abs() < 1e-9, "{most} N m, by hand {held}");
        // 0.015 rad on, less the twist at the limit (the hysteresis saturated: K1 e = held - T_h), and 0.005 rad back, less
        // that twist unwound and wound the other way.
        let wound = g.half_backlash + (held - 0.3) / g.stiffness;
        let (on, back) = (0.015 - wound, 0.005 - 2.0 * wound);
        assert!((g.loose.slipped / (on - back) - 1.0).abs() < 1e-3, "{} rad, by hand {}", g.loose.slipped, on - back);
        assert!((g.loose.heat / (held * (on + back)) - 1.0).abs() < 1e-3, "{} J", g.loose.heat);
        let open = work - lost - stored - g.loose.heat;
        assert!(open.abs() < 2e-3 * work, "{open} J of {work} J: {lost} lost, {stored} stored, {} slid", g.loose.heat);
        assert_eq!((run(f64::INFINITY).0.loose.slipped, run(f64::INFINITY).0.loose.heat), (0.0, 0.0));
    }

    /// The rotor of a loose gear turned at 0.5 rad/s of the output against a held output, 1e-4 s a step, with the limit at
    /// the output `limit(step)`: the work at the rotor, the losses, the friction's heat and what is stored at the end.
    fn turned(g: &mut Gearbox, steps: usize, limit: impl Fn(usize) -> f64) -> [f64; 4] {
        let (dt, w, mut u, mut phi) = (1e-4, 0.5 * g.ratio, 0.0, 0.0);
        let (mut work, mut lost) = (0.0, 0.0);
        g.loose.limit = limit(0) / g.ratio;
        g.commit_with(0.0, 0.0, u);
        for step in 0..steps {
            let now = limit(step) / g.ratio;
            if now < g.loose.limit {
                g.loose.fell_from = g.loose.limit;
            }
            g.loose.limit = now;
            let powers = |g: &Gearbox, phi: f64, u: f64| {
                (g.torque_with(phi, w, 0.0, 0.0, u).rotor * w, g.loss_power_with(phi, w, 0.0, 0.0, u))
            };
            let before = powers(g, phi, u);
            phi += w * dt;
            u += dt * g.arm(phi, 0.0, u).1;
            g.commit_with(phi, 0.0, u);
            let after = powers(g, phi, u);
            work += 0.5 * dt * (before.0 + after.0);
            lost += 0.5 * dt * (before.1 + after.1);
        }
        [work, lost, g.loose.heat, g.energy_with(phi, 0.0, u)]
    }

    /// By hand: a hub that slides at 0.5 rad/s for 0.1 s while its limit falls from 2 to 1 N m takes the mean limit times the
    /// way, 1.5 x 0.05 J, and what the spring of 1e4 N m/rad lets go of, (2^2 - 1^2) / 2e4 J. (The energy the springs would
    /// have wound up to within each step, taken for heat, made it 1/8 too much here.)
    #[test]
    fn a_hub_that_slides_while_its_limit_falls_takes_the_limit_times_the_way() {
        let mut g = Gearbox { half_backlash: 0.0, ..gearbox() };
        // Wound up to 2 N m first, 4 steps, and as long again.
        let [work, lost, heat, stored] = turned(&mut g, 1010, |k| 2.0 - (k.saturating_sub(10) as f64) * 1e-3);
        let (by_hand, first) = (1.5 * 0.05 + 3.0 / 2e4, 2.0 * 6.0 * 5e-5);
        assert!((heat / (by_hand + first) - 1.0).abs() < 2e-3, "{heat} J, by hand {}", by_hand + first);
        assert!(
            (work - lost - heat - stored).abs() < 1e-3 * work,
            "{work} J: {lost} lost, {heat} slid, {stored} stored"
        );
    }

    /// By hand: a hub that passes 2 N m of a spring of 1e4 N m/rad with a Maxwell arm of as much beside it (too slow to
    /// relax) slides once both together pull 2 N m, at 1e-4 rad, with 2^2 / (2 x 2e4) = 1e-4 J stored, and takes 2 N m times
    /// the rest of the way. (Wound on until the spring alone pulled it, they stored 4e-4 J, more than was put in to there.)
    #[test]
    fn a_hub_slides_by_what_springs_and_arm_pull_together() {
        let mut g = Gearbox { half_backlash: 0.0, relax_stiffness: 1e4, relax_time: 1e6, ..gearbox() };
        let [work, lost, heat, stored] = turned(&mut g, 20, |_| 2.0);
        assert!((stored / 1e-4 - 1.0).abs() < 1e-6, "{stored} J stored, by hand 1e-4");
        assert!((heat / (2.0 * 9e-4) - 1.0).abs() < 1e-6 && lost.abs() < 1e-9, "{heat} J slid, {lost} J lost");
        assert!((work - heat - stored).abs() < 1e-6 * work, "{work} J: {heat} slid, {stored} stored");
    }

    /// By hand: teeth that pass 1 N m where the gear's hysteresis alone holds 3: the hysteresis holds the 1 N m, stores
    /// 1 / (2 sigma) = 5e-5 J, and the teeth take 1 N m times the way.
    #[test]
    fn teeth_that_hold_less_than_the_hysteresis_take_all_that_goes_in() {
        let mut g = Gearbox { hysteresis: 3.0, ..gearbox() };
        g.anchor = [0.0, 3.0];
        let [work, lost, heat, stored] = turned(&mut g, 1000, |_| 1.0);
        let way = 0.05 - g.half_backlash;
        assert!((work / way - 1.0).abs() < 2e-3 && (stored / 5e-5 - 1.0).abs() < 1e-3, "{work} J in, {stored} stored");
        // The 3 N m it stood at, 9 / (2 sigma), were let go of.
        assert!((heat - work - 4e-4).abs() < 1e-3 * work && lost.abs() < 1e-3 * work, "{heat} J slid, {lost} lost");
    }

    #[test]
    fn gearbox_flanks_in_contact_never_pull() {
        let mut g = gearbox();
        g.damping = 5.0;
        // Engaged on the positive side by 1e-4 rad (1 N m of spring torque), output running away at 1 rad/s.
        let t = g.torque(5.0 * 5e-4, 0.0, 0.0, 1.0);
        assert_eq!((t.output, t.rotor), (0.0, 0.0));
        // Closing instead, the damping adds to the spring.
        assert!((g.torque(5.0 * 5e-4, 0.0, 0.0, -1.0).output - 6.0).abs() < 1e-9);
        // Without backlash the gearbox is a plain spring and damper, in both directions.
        g.half_backlash = 0.0;
        assert!((g.torque(5.0 * 1e-4, 0.0, 0.0, 1.0).output + 4.0).abs() < 1e-9);
    }

    fn feedback() -> ThermalFeedback {
        ThermalFeedback {
            ambient: 293.15,
            reference: 293.15,
            viscosity_slope: 4000.0,
            gearbox_viscous_share: 0.5,
            belt_coefficient: 3e-4,
            efficiency: 0.95,
            seal_exponent: 0.33,
        }
    }

    /// The temperature laws at fixed temperatures, by hand. B 4000 K, ambient and reference 20 °C. 30 K above:
    /// nu / nu_ref = exp(4000 (1 / 323.15 - 1 / 293.15)) = exp(-1.26672) = 0.281749; the gearbox of 95 % with half its
    /// loss viscous then has 1 - 0.05 (0.5 + 0.5 * 0.281749) = 0.967956. At -10 °C ambient the oil is 4.73776 times
    /// as thick and the gearbox has 1 - 0.05 (0.5 + 2.36888) = 0.856556. At ambient = reference nothing changes; at
    /// 40 °C ambient the belt has 1 - 3e-4 * 20 = 0.994 of its EA.
    #[test]
    fn the_temperature_laws_follow_their_formulas() {
        let t = feedback();
        let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-6, "{a} against {b}");
        close(t.viscosity_factor(0.0), 1.0);
        close(t.gearbox_efficiency(0.0), 0.95);
        close(t.belt_stiffness_factor(), 1.0);
        close(t.viscosity_factor(30.0), 0.281749);
        close(t.gearbox_efficiency(30.0), 0.967956);
        let cold = ThermalFeedback { ambient: 263.15, ..feedback() };
        close(cold.viscosity_factor(0.0), 4.737759);
        close(cold.gearbox_efficiency(0.0), 0.856556);
        close(ThermalFeedback { ambient: 313.15, ..feedback() }.belt_stiffness_factor(), 0.994);
        // A gearbox without losses keeps none, warm or cold.
        close(ThermalFeedback { efficiency: 1.0, ..cold }.gearbox_efficiency(0.0), 1.0);
    }

    /// The teeth climb out above climb times the slack side's tension: with climb 6, 100 N and 700 N climb, 100 N and
    /// 600 N do not, and a slack side climbs at any pull. A jump runs towards the tight side against the ridge, 600 N
    /// (6 * 100 N) times sin(2 pi d / p): at d = p / 4 the full 600 N, its energy 600 N * 5 mm / pi = 0.954930 J at
    /// the top; it ends where the belt crosses the next groove (counted) or the one it left (not counted).
    /// Level spans on both sides (to a clamp at the pulley's top, r2 = 0, and under an idler as large as the pulley,
    /// r2 = -r) wrap half a turn. A span that leaves straight up to a clamp at (0, 0.5 m) over a pulley of r = 0.02 m
    /// touches it on its left at 90 degrees plus asin(r / D) less: lean = pi / 2 - asin(0.04), so with a level lower span
    /// wrap = pi / 2 + asin(0.04) = 1.610807 rad. With climb = k wrap the tooth jump threshold follows: k = 2.4 gives
    /// 2.4 pi = 7.539822 for the half turn.
    #[test]
    fn the_wrap_angle_is_half_a_turn_less_the_lean_of_both_spans() {
        let close = |a: f64, b: f64| assert!((a - b).abs() < 1e-6, "{a} against {b} by hand");
        close(wrap_angle(0.02, [0.4, 0.02, 0.0], [1.2, 0.0, -0.02]), std::f64::consts::PI);
        close(wrap_angle(0.02, [0.0, 0.5, 0.0], [1.2, 0.0, -0.02]), 1.610807);
        let mut jump = ToothJump { pitch: 0.005, climb: 6.0, factor: 2.4, mass: 0.26 };
        jump.set_wrap(std::f64::consts::PI);
        close(jump.climb, 7.539822);
    }

    #[test]
    fn a_tooth_jump_starts_at_the_climb_limit_and_ends_one_pitch_on() {
        let jump = ToothJump { pitch: 0.005, climb: 6.0, factor: 2.4, mass: 0.26 };
        assert!(
            jump.climbs(100.0, 700.1)
                && jump.climbs(700.1, 100.0)
                && !jump.climbs(100.0, 600.0)
                && jump.climbs(0.0, 1.0)
        );
        let mut slip = [0.0; JUMP_STATES];
        let mut v = 1.0;
        assert!(!jump.update(&mut slip, 100.0, 600.0, 1.0, &mut v) && slip == [0.0; JUMP_STATES]);
        assert_eq!(jump.pulley_force(&slip, -500.0), -500.0);
        // Section b is the tight one: the belt slides towards it, -u.
        assert!(
            jump.update(&mut slip, 100.0, 701.0, 1.0, &mut v) && slip == [0.0, 0.0, -1.0, 0.0, 0.0, 600.0] && v == 1.0
        );
        assert_eq!(
            (jump.pulley_inertia(&slip, 1e-3, 0.02), jump.pulley_inertia(&[0.0; JUMP_STATES], 1e-3, 0.02)),
            (1e-3 - 0.26 * 4e-4, 1e-3)
        );
        slip[0] = -0.00125;
        assert!((jump.pulley_force(&slip, -601.0) + 600.0).abs() < 1e-9);
        let mut rates = [0.0; JUMP_STATES];
        jump.rates(&slip, -601.0, 2.0, &mut rates);
        assert!((rates[1] - (-1.0 / 0.26 - 2.0)).abs() < 1e-9 && rates[0] == 0.0, "{rates:?}");
        slip[0] = -0.0025;
        slip[1] = -1.0;
        // 1/2 0.26 ((1 - 1)^2 - 1^2) = -0.13 J, and the ridge's top.
        assert!((jump.slip_energy(&slip, 1.0) - (-0.13 + 0.954930)).abs() < 1e-6, "{}", jump.slip_energy(&slip, 1.0));
        assert_eq!(jump.slip_energy(&[0.0; JUMP_STATES], 1.0), 0.0);
        (slip[0], slip[1]) = (-0.0049, -1.0);
        assert!(!jump.update(&mut slip, 100.0, 701.0, 1.0, &mut v));
        // Landed one pitch on: a pulley of 1 kg at its surface at 1 m/s and the belt of 0.26 kg at 0 m/s run on at
        // 1 / 1.26 = 0.793651 m/s.
        slip[0] = -0.0051;
        assert!(
            jump.update(&mut slip, 100.0, 701.0, 1.0, &mut v) && slip == [-0.005, 0.0, 0.0, 0.0, 1.0, 0.0],
            "{slip:?}"
        );
        assert!((v - 0.793651).abs() < 1e-6, "{v}");
        // Back over the groove it left: in again where it was, not counted.
        let mut back = [0.0101, -0.1, 1.0, 0.01, 2.0, 50.0];
        let mut v = 0.0;
        assert!(!jump.update(&mut back, 0.0, 0.0, 1.0, &mut v));
        back[0] = 0.0099;
        assert!(jump.update(&mut back, 0.0, 0.0, 1.0, &mut v) && back == [0.01, 0.0, 0.0, 0.01, 2.0, 0.0], "{back:?}");
    }

    /// A span of 0.25 m at 300 N with 0.1 kg/m: f1 = sqrt(3000) / 0.5 = 109.545 Hz. Excited at 100 Hz it is 8.71 %
    /// off; with nothing exciting, or slack, it counts as 1. The drive at 1 m/s of belt with a 5 mm pitch meshes at
    /// 200 Hz, and a motor at 250 rad/s with ripple and cogging of order 24 adds 954.930 Hz.
    #[test]
    fn a_span_vibrates_as_a_string_and_is_judged_against_the_excitations() {
        let f = span_frequency(0.25, 300.0, 0.1);
        assert!((f - 109.544512).abs() < 1e-6, "{f}");
        assert!((span_detuning(f, &[0.0, 100.0, 300.0]) - 0.087129).abs() < 1e-6);
        assert_eq!(
            (span_detuning(f, &[0.0]), span_detuning(0.0, &[100.0]), span_frequency(0.25, 0.0, 0.1)),
            (1.0, 1.0, 0.0)
        );
        let ripple = Ripple { ripple: 0.02, ripple_order: 24.0, cogging: 0.01, cogging_order: 24.0 };
        let mut out = Vec::new();
        drive_excitations(0.005, -1.0, &ripple, -250.0, &mut out);
        assert!(
            out.len() == 3 && (out[0] - 200.0).abs() < 1e-9 && (out[1] - 954.929659).abs() < 1e-6 && out[1] == out[2],
            "{out:?}"
        );
        out.clear();
        drive_excitations(0.005, 1.0, &Ripple { ripple: 0.0, cogging: 0.0, ..ripple }, 250.0, &mut out);
        assert_eq!(out.len(), 1);
    }

    /// The SP+ 100's no-load running torque, 0.93 N m at 3000 r/min and 20 degC, by Palmgren's law
    /// T0 = T0_ref (nu / nu_ref * n / n_ref)^(2/3) with the configs' oil (B = 4000 K, reference 20 degC), by hand:
    /// 1500 r/min warm: 0.93 * 0.5^(2/3) = 0.585863 N m. 40 degC: nu / nu_ref = exp(4000 (1/313.15 - 1/293.15)) =
    /// 0.418340, so 0.93 * 0.418340^(2/3) = 0.520199 N m at 3000 r/min. 0 degC: 2.715774, so 1.810278 N m at 3000 and
    /// 0.93 * (2.715774 * 0.5)^(2/3) = 1.140404 N m at 1500 r/min. It opposes the speed, and is 0 at rest.
    #[test]
    fn the_no_load_torque_follows_speed_and_temperature_by_palmgrens_law() {
        let drag = GearDrag { torque: 0.93, speed: 3000.0 * std::f64::consts::TAU / 60.0 };
        let oil = ThermalFeedback { efficiency: 0.94, ..feedback() };
        let (warm, cold) =
            (oil.viscosity_factor(20.0), ThermalFeedback { ambient: 273.15, ..oil }.viscosity_factor(0.0));
        let rpm = |n: f64| n * std::f64::consts::TAU / 60.0;
        for (speed, oil, expected) in [
            (rpm(3000.0), 1.0, 0.93),
            (rpm(1500.0), 1.0, 0.585863),
            (rpm(3000.0), warm, 0.520199),
            (rpm(3000.0), cold, 1.810278),
            (rpm(1500.0), cold, 1.140404),
            (-rpm(1500.0), 1.0, -0.585863),
        ] {
            let t = drag.torque(speed, oil);
            assert!((t - expected).abs() < 1e-6, "{speed} rad/s, oil {oil}: {t} N m against {expected}");
        }
        assert_eq!(drag.torque(0.0, 1.0), 0.0);
        assert_eq!(GearDrag::NONE.torque(100.0, 1.0), 0.0);
    }

    /// The efficiency map of a planetary gearbox of ratio 5 (the NRB060: 95 % at its rated 40 N m, 0.125 N m no-load
    /// torque at 3000 r/min), by hand. The teeth: 1 / (1 / 0.95 - 5 * 0.125 / 40) = 0.964314. Then
    /// eta = T2 / (5 (T2 / (5 * 0.964314) + T0)): 0.95 at 40 N m and 3000 r/min (the catalogue's point); at part load
    /// 10 N m 0.909499; slower, 1500 r/min (T0 0.078745), 0.929041; at 40 N m cold (0 degC, T0 0.243317) 0.936837 and
    /// warm (40 degC) 0.956255. The SP+ 100's drag takes all its loss: its teeth come out at 1 (1 / 0.94 - 20 * 0.93 /
    /// 259 = 0.992 is below 1), and at T2N cold from the start it passes 259 / (259 + 20 * 0.93) = 0.932997.
    #[test]
    fn the_efficiency_map_falls_at_part_load_slow_speed_and_in_the_cold_as_calculated() {
        let rpm = |n: f64| n * std::f64::consts::TAU / 60.0;
        let drag = GearDrag { torque: 0.125, speed: rpm(3000.0) };
        let tooth = drag.tooth_efficiency(0.95, 5.0, 40.0);
        assert!((tooth - 0.964314).abs() < 1e-6, "{tooth}");
        let (warm, cold) = (
            feedback().viscosity_factor(20.0),
            ThermalFeedback { ambient: 273.15, ..feedback() }.viscosity_factor(0.0),
        );
        for (torque, speed, oil, expected) in [
            (40.0, 3000.0, 1.0, 0.95),
            (10.0, 3000.0, 1.0, 0.909499),
            (10.0, 1500.0, 1.0, 0.929041),
            (40.0, 3000.0, cold, 0.936837),
            (40.0, 3000.0, warm, 0.956255),
        ] {
            let eta = drag.efficiency(tooth, 5.0, torque, rpm(speed), oil);
            assert!((eta - expected).abs() < 1e-6, "{torque} N m, {speed} r/min, oil {oil}: {eta}");
        }
        let sp = GearDrag { torque: 0.93, speed: rpm(3000.0) };
        assert_eq!(sp.tooth_efficiency(0.94, 20.0, 259.0), 1.0);
        assert!((sp.efficiency(1.0, 20.0, 259.0, rpm(3000.0), 1.0) - 0.932997).abs() < 1e-6);
        assert_eq!(GearDrag::NONE.tooth_efficiency(0.94, 20.0, 259.0), 0.94);
    }

    /// The shaft's breakaway, by hand: Coulomb 0.05 N m, breakaway 0.075 N m, Stribeck speed 2 rad/s, smoothing
    /// 0.5 rad/s. At rest the level is the breakaway, 0.075 N m; at 0.5 rad/s (0.05 + 0.025 exp(-0.0625)) tanh(1) =
    /// 0.055966 N m; at 20 rad/s the Coulomb level, 0.05 N m. The seals at 0 degC with m = 0.33: 2.715774^0.33 =
    /// 1.390544 times as much. A breakaway given below the Coulomb level counts as that level, and so does any with
    /// effects.motor_stiction off.
    #[test]
    fn the_shaft_breaks_away_at_its_stiction_level_and_slides_at_its_coulomb_level() {
        let f = ShaftFriction { coulomb: 0.05, smoothing: 0.5, stiction: 0.075, stribeck: 2.0, ..ShaftFriction::NONE };
        assert!((f.level(0.0) - 0.075).abs() < 1e-12);
        assert!((f.torque(0.5) - 0.055966).abs() < 1e-6, "{}", f.torque(0.5));
        assert!((f.torque(-20.0) + 0.05).abs() < 1e-12);
        let mut cold = f.clone();
        cold.seal_exponent = 0.33;
        cold.set_oil(2.715774);
        assert!((cold.level(0.0) / f.level(0.0) - 1.390544).abs() < 1e-6);
        let text = |stiction: bool, breakaway: f64| {
            format!(
                "format_version = 1\n[effects]\nmotor_friction = true\nmotor_stiction = {stiction}\ngearbox_drag = false\nthermal_feedback = false\n\
                 [motor]\nfriction_coulomb_nm = 0.05\nfriction_viscous_nm_s_rad = 0.0\nfriction_smoothing_rad_s = 0.5\nfriction_breakaway_nm = {breakaway:?}\nfriction_stribeck_rad_s = 2.0\n\
                 [gearbox]\nratio = 20.0\nno_load_torque_nm = 0.93\nno_load_speed_rpm = 3000.0\n"
            )
        };
        let level = |stiction, breakaway| {
            ShaftFriction::from_config(&Config::parse(&text(stiction, breakaway)).unwrap()).unwrap().level(0.0)
        };
        for (stiction, breakaway, expected) in [(true, 0.075, 0.075), (true, 0.03, 0.05), (false, 0.075, 0.05)] {
            assert!((level(stiction, breakaway) - expected).abs() < 1e-15, "{stiction} {breakaway}");
        }
    }

    /// The presliding state, by hand: Coulomb 100 N, breakaway 150 N, Stribeck speed 1 mm/s, sigma 1e6 N/m, viscous
    /// 10 N s/m. From the anchor [0, 0] at rest the level is 150 N; 1.5e-4 m on (sigma x / g = 1) the force is
    /// 150 (1 - exp(-1)) = 94.8181 N, and it stays there at rest however long (it moves with the travel, not the time).
    /// Turned back by 1.5e-4 m at rest: -150 + (150 + 94.8181) exp(-1) = -59.9364 N. Sliding at 1 mm/s far from the
    /// anchor: the level 100 + 50 exp(-1) = 118.394 N, plus 10 * 0.001 viscous. Without a presliding stiffness the
    /// smoothed step as before, to the bit.
    #[test]
    fn a_presliding_friction_holds_at_rest_and_turns_over_its_travel() {
        let mut f = ShaftFriction {
            coulomb: 100.0,
            viscous: 10.0,
            stiction: 150.0,
            stribeck: 1e-3,
            smoothing: 1e-3,
            presliding: 1e6,
            ..ShaftFriction::NONE
        };
        assert_eq!(f.presliding_force(1e-4, 0.0), 0.0);
        f.commit(0.0, 0.0);
        assert_eq!(f.anchor, [0.0, 0.0]);
        assert!((f.presliding_force(1.5e-4, 0.0) - 94.8181).abs() < 1e-4);
        f.commit(1.5e-4, 0.0);
        for _ in 0..1000 {
            f.commit(1.5e-4, 0.0);
        }
        assert!((f.torque_at(1.5e-4, 0.0) - 94.8181).abs() < 1e-4, "{}", f.torque_at(1.5e-4, 0.0));
        assert!((f.presliding_force(0.0, 0.0) + 59.9364).abs() < 1e-4);
        assert!((f.torque_at(0.1, 1e-3) - 118.3940 - 0.01).abs() < 1e-3, "{}", f.torque_at(0.1, 1e-3));
        let smoothed = ShaftFriction { presliding: 0.0, ..f.clone() };
        assert_eq!(smoothed.torque_at(1.5e-4, 0.3).to_bits(), smoothed.torque(0.3).to_bits());
    }

    /// Harmonic Drive's size 32 strain wave gear, ratio 80 and up (Table 43): K1 6.7e4 N m/rad to T1 29 N m, K2 1.1e5 to
    /// T2 108 N m, K3 1.2e5 beyond. The twist by hand: 29 / 6.7e4 = 4.328358e-4 rad at T1 (the table's 4.4e-4), that
    /// plus 79 / 1.1e5 = 1.151018e-3 rad at T2 (11.6e-4), that plus 29 / 1.2e5 = 1.392684e-3 rad at its rated 137 N m.
    /// The spring gives the torque back, and its energy rises by the torque times the twist.
    #[test]
    fn the_three_segment_stiffness_twists_as_harmonic_drive_calculates() {
        let g = Gearbox {
            ratio: 120.0,
            stiffness: 6.7e4,
            half_backlash: 0.0,
            knees: [29.0, 108.0],
            upper: [1.1e5, 1.2e5],
            ..gearbox()
        };
        for (torque, twist) in [(29.0, 4.328358e-4), (108.0, 1.151018e-3), (137.0, 1.392684e-3)] {
            assert!((g.static_twist(torque) - twist).abs() < 1e-9, "{torque} N m: {}", g.static_twist(torque));
            assert!((g.static_twist(-torque) + twist).abs() < 1e-9);
            assert!((g.spring(twist).0 - torque).abs() < 1e-3, "{}", g.spring(twist).0);
            let h = 1e-8;
            let slope = (g.spring(twist + h).1 - g.spring(twist - h).1) / (2.0 * h);
            assert!((slope - torque).abs() < 1e-3, "{slope}");
        }
        // Off, the knees are at infinity: K1 throughout.
        assert!(
            (Gearbox { stiffness: 6.7e4, half_backlash: 0.0, ..gearbox() }.static_twist(137.0) - 137.0 / 6.7e4).abs()
                < 1e-15
        );
    }

    /// A gear behind a screw whose compliance follows the nut (`TravelCompliance`): E A = 1e4, fixed-free over 1, the
    /// fixed bearing at -0.2 of the travel and the gear built at the far end (reference 1e-4, all of the band's series
    /// spring). With the nut 0.3 along the travel it is 0.5 from the bearing: dc = -5e-5, K1 = 1 / (2e-4 - 5e-5) =
    /// 6666.67, and so for K2 and K3. The nut sits where the rotor has turned it, s = phi / 5. The output's force is the
    /// spring's T, the energy's slope along the output at a fixed rotor angle; the rotor's reaction is the energy's slope
    /// along its angle, (T - T^2 c' / 2) / 5 (c' = 1e-4), through the band and the three segments; without the place's
    /// own term it misses by up to 1.2e-4. At the far end the gear is the reference's. Loss-free, the loss power is 0 on
    /// the move.
    #[test]
    fn a_gear_behind_a_screw_takes_the_nuts_travel_force_from_its_energy() {
        let g = Gearbox {
            stiffness: 5e3,
            half_backlash: 0.0,
            band: 2e-4,
            band_compliance: 1e-4,
            knees: [1.5, 3.0],
            upper: [4e3, 3e3],
            travel: Some(TravelCompliance {
                ae: 1e4,
                length: 1.0,
                both_ends: false,
                fixed_bearing_at: -0.2,
                reference: 1e-4,
                gear: [0.0; 2],
                converter: [0.0; 2],
            }),
            ..gearbox()
        };
        assert!((g.at(0.3).stiffness - 1.0 / 1.5e-4).abs() < 1e-8 && (g.at(0.3).upper[0] - 1.0 / 2.0e-4).abs() < 1e-8);
        assert!((g.at(0.8).stiffness - 5e3).abs() < 1e-9 && g.at(0.8).band_compliance == 1e-4);
        let (q, h) = (0.3, 1e-8);
        for twist in [1e-4, 4e-4, 6e-4, 8e-4, 1.2e-3] {
            let rotor = 5.0 * (twist + q);
            let t = g.torque(rotor, 0.0, q, 0.0);
            let along = -(g.energy(rotor, q + h) - g.energy(rotor, q - h)) / (2.0 * h);
            let turning = (g.energy(rotor + 5.0 * h, q) - g.energy(rotor - 5.0 * h, q)) / (10.0 * h);
            let spring = g.at(twist + q).spring(twist).0;
            assert!((t.output - along).abs() < 1e-7, "{twist}: {} against {along}", t.output);
            assert!((t.rotor - turning).abs() < 2e-8, "{twist}: {} against {turning}", t.rotor);
            assert!((t.output - spring).abs() < 1e-12, "{twist}");
            assert!((5.0 * t.rotor - spring + 0.5 * spring * spring * 1e-4).abs() < 1e-12, "{twist}");
            assert!(g.loss_power(rotor, 2.0, q, 0.3).abs() < 1e-12);
        }
    }

    /// The dampers follow the nut with the screw's stiffness (`TravelCompliance::dampers`): a gear of K_g = 2e4 with
    /// c_g = 10 in series with a screw that is all shaft, K_c = 1e4 with c_c = 20 at the far end (E A = 1e4, fixed-free
    /// over 1, the bearing at -0.2, built at 0.8). There b = 200 / 30 = 6.6667, K_m = (4e5 - 1e5)^2 / (3e4 * 900) =
    /// 3333.33, tau = 30 / 3e4 = 1e-3. At q = 0.3 the shaft is 0.5: K_c = 2e4, c_c = 20 sqrt(2) = 28.284 (the damping
    /// ratio kept), so b = 282.84 / 38.284 = 7.3880, K_m = (2e4 (28.284 - 10))^2 / (4e4 * 38.284^2) = 2280.9 and
    /// tau = 38.284 / 4e4 = 9.5711e-4; dK_m / d(dc) against a difference quotient. With the arm at a state u its store
    /// K_m (x - u)^2 / 2 follows the nut as the spring's does: the rotor's reaction is the energy's slope along its angle
    /// at fixed u and the output's force the slope along the output, and on a move the loss is the dampers' alone,
    /// b x'^2 + K_m (x - u)^2 / tau, at the nut's place.
    #[test]
    fn the_dampers_behind_a_screw_follow_the_nut() {
        let (k_g, c_g, k_c, c_c) = (2e4, 10.0, 1e4, 20.0);
        let (b, arm, tau) = series_dampers(k_g, c_g, k_c, c_c);
        let g = Gearbox {
            stiffness: 1.0 / (1.0 / k_g + 1.0 / k_c),
            upper: [1.0 / (1.0 / k_g + 1.0 / k_c); 2],
            half_backlash: 0.0,
            band_compliance: 1e-4,
            damping: b,
            relax_stiffness: arm,
            relax_time: tau,
            travel: Some(TravelCompliance {
                ae: 1e4,
                length: 1.0,
                both_ends: false,
                fixed_bearing_at: -0.2,
                reference: 1e-4,
                gear: [k_g, c_g],
                converter: [k_c, c_c],
            }),
            ..gearbox()
        };
        let rel = |a: f64, b: f64, tol: f64| (a / b - 1.0).abs() < tol;
        assert!(rel(b, 6.666667, 1e-6) && rel(arm, 3333.333, 1e-6) && rel(tau, 1e-3, 1e-12));
        let far = g.at(0.8);
        assert!(far.damping == b && far.relax_stiffness == arm && far.relax_time == tau);
        let here = g.at(0.3);
        assert!(rel(here.damping, 7.387961, 1e-6) && rel(here.relax_time, 9.571068e-4, 1e-6), "{here:?}");
        assert!(rel(here.relax_stiffness, 2280.944, 1e-6), "{}", here.relax_stiffness);
        let t = g.travel.unwrap();
        let h = 1e-9;
        let quotient = (t.dampers(-5e-5 + h).unwrap()[1] - t.dampers(-5e-5 - h).unwrap()[1]) / (2.0 * h);
        assert!(rel(t.dampers(-5e-5).unwrap()[3], quotient, 1e-6), "{quotient}");
        let (q, h) = (0.3, 1e-8);
        for (twist, u) in [(1e-4, 0.0), (4e-4, 1e-4), (8e-4, 9e-4)] {
            let rotor = 5.0 * (twist + q);
            let t = g.torque_with(rotor, 0.0, q, 0.0, u);
            let along = -(g.energy_with(rotor, q + h, u) - g.energy_with(rotor, q - h, u)) / (2.0 * h);
            let turning = (g.energy_with(rotor + 5.0 * h, q, u) - g.energy_with(rotor - 5.0 * h, q, u)) / (10.0 * h);
            assert!((t.output - along).abs() < 1e-6, "{twist}: {} against {along}", t.output);
            assert!((t.rotor - turning).abs() < 2e-7, "{twist}: {} against {turning}", t.rotor);
            let (rate, s) = (2.0 / 5.0 - 0.3, g.nut(rotor));
            let at = g.at(s);
            let (force, arm_rate) = g.arm(rotor, q, u);
            let dissipated = at.damping * rate * rate + force * arm_rate;
            assert!((g.loss_power_with(rotor, 2.0, q, 0.3, u) - dissipated).abs() < 1e-12, "{twist}");
        }
    }

    /// The mesh friction's bristle behind a screw whose compliance follows the nut follows K1 as the gear's own stiffness
    /// (`at`): the screw below (K1 5e3 at the far end, 6666.67 with the nut at 0.3, r = 4/3), sigma_m 1e5 at the far end,
    /// 1.3333e5 there; teeth of 0.8 (mu 0.2). The nut at 0.3 at a twist of 3e-4 (2 N), the output pushed on by 1e-5 m:
    /// the twist 2.9e-4 holds 1.93333 N, the bristle slides at its bound mu |held| = 0.386667 N, and `commit` leaves the
    /// anchor 0.386667 / 1.3333e5 = 2.9e-6 m behind the output; pulled back by 1.5e-6 m the bristle holds
    /// 1.3333e5 x 1.4e-6 = 0.186667 N (its bound there 0.388667). With the anchor left at the far end's bristle
    /// (0.386667 / 1e5 = 3.86667e-6 m behind) it read 0.315556 N.
    #[test]
    fn the_mesh_bristle_behind_a_screw_follows_the_nut() {
        let mut g = Gearbox {
            stiffness: 5e3,
            upper: [5e3; 2],
            half_backlash: 0.0,
            efficiency: 0.8,
            mesh_stiffness: 1e5,
            travel: Some(TravelCompliance {
                ae: 1e4,
                length: 1.0,
                both_ends: false,
                fixed_bearing_at: -0.2,
                reference: 1e-4,
                gear: [0.0; 2],
                converter: [0.0; 2],
            }),
            ..gearbox()
        };
        let rel = |a: f64, b: f64| (a / b - 1.0).abs() < 1e-9;
        assert!(rel(g.at(0.3).mesh_stiffness, 1e5 * 4.0 / 3.0));
        // The nut at 0.3: the rotor at 5 x 0.3, the output at 0.3 less the twist (and less how far it is pushed).
        let (rotor, twist) = (1.5, 3e-4);
        assert!(rel(g.at(0.3).spring(twist).0, 2.0));
        let friction = |g: &Gearbox, push: f64| {
            let out = 0.3 - twist + push;
            g.at(0.3).mesh_friction(g.held_torque(rotor, out), out)
        };
        g.commit(rotor, 0.3 - twist);
        g.commit(rotor, 0.3 - twist + 1e-5);
        assert!(rel(friction(&g, 1e-5), 0.2 * 6666.666666666667 * 2.9e-4), "{}", friction(&g, 1e-5));
        let back = friction(&g, 1e-5 - 1.5e-6);
        assert!(rel(back, 4.0 / 3.0 * 1e5 * 1.4e-6), "{back}");
    }

    /// The hysteresis behind a screw whose compliance follows the nut acts on the gear's own twist (`at`): the screw of
    /// `a_gear_behind_a_screw_takes_the_nuts_travel_force_from_its_energy` (K1 5e3 at the far end, 6666.67 with the nut
    /// at 0.3: r = 4/3), T_h = 1 and sigma = 5e3 there. At 0.3 the friction is 4/3, sigma 5e3 (4/3)^2 = 8888.89, and the
    /// loop as wide as at the far end, 2 T_h / K1 = 4e-4. Loaded at the far end from rest to the spring's 2 N m (x =
    /// 4e-4) the state is 1 - exp(-2) = 0.864665; carried at that force to 0.3 (x = 3e-4, the same y = r x) it stays
    /// there, 4/3 of it = 1.152887 in x. Before, on the twist through gear and screw, it slid back to
    /// -1 + 1.864665 exp(-0.5) = 0.130985. On a move the loss is the power in less the store's rate along the move
    /// (a difference quotient of `energy` at the anchor) and not below 0: the place's work on the state is stored.
    #[test]
    fn the_hysteresis_behind_a_screw_acts_on_the_gears_own_twist() {
        let mut g = Gearbox {
            stiffness: 5e3,
            upper: [5e3; 2],
            half_backlash: 0.0,
            hysteresis: 1.0,
            dahl_stiffness: 5e3,
            travel: Some(TravelCompliance {
                ae: 1e4,
                length: 1.0,
                both_ends: false,
                fixed_bearing_at: -0.2,
                reference: 1e-4,
                gear: [0.0; 2],
                converter: [0.0; 2],
            }),
            ..gearbox()
        };
        let rel = |a: f64, b: f64| (a / b - 1.0).abs() < 1e-9;
        let here = g.at(0.3);
        assert!(rel(here.hysteresis, 4.0 / 3.0) && rel(here.dahl_stiffness, 5e3 * 16.0 / 9.0), "{here:?}");
        assert!(rel(2.0 * here.hysteresis / here.stiffness, 4e-4));
        // The nut at q: the rotor at 5 q, the output at q less the twist.
        let at = |q: f64, x: f64| (5.0 * q, q - x);
        let (rotor, out) = at(0.8, 0.0);
        g.commit(rotor, out);
        let (rotor, out) = at(0.8, 4e-4);
        g.commit(rotor, out);
        let (rotor, out) = at(0.3, 3e-4);
        let spring = g.at(0.3).spring(3e-4).0;
        assert!(rel(spring, 2.0));
        let z = g.torque(rotor, 0.0, out, 0.0).output - spring;
        assert!(rel(z, 4.0 / 3.0 * (1.0 - (-2.0f64).exp())), "{z}");
        assert!((z - 1.152887).abs() < 1e-6);
        // Moving on: the rotor at 2 rad/s (the nut at 0.4 m/s), the output at 0.3 m/s.
        // Forward differences: the state turns at the anchor, so its slope there is the move's side's. By hand the
        // loss is z (z / T_h) y' / r: 1.152887 x 0.864665 x (0.4 - 0.3 - 6666.67 x 1e-4 x 3e-4 x 0.4) = 0.0996063.
        let (w, v, h) = (2.0, 0.3, 1e-9);
        let t = g.torque(rotor, w, out, v);
        let rate = (g.energy(rotor + w * h, out + v * h) - g.energy(rotor, out)) / h;
        let loss = g.loss_power(rotor, w, out, v);
        let balance = t.rotor * w - t.output * v - rate;
        assert!((loss - balance).abs() < 1e-6, "{loss} against {balance}");
        assert!((loss - 0.0996063).abs() < 1e-6, "{loss}");
    }

    /// The screw of `the_hysteresis_behind_a_screw_acts_on_the_gears_own_twist`, its hysteresis along the stroke or not.
    fn hysteresis_screw(along: bool) -> Gearbox {
        let travel = TravelCompliance {
            ae: 1e4,
            length: 1.0,
            both_ends: false,
            fixed_bearing_at: -0.2,
            reference: 1e-4,
            gear: [0.0; 2],
            converter: [0.0; 2],
        };
        Gearbox {
            stiffness: 5e3,
            upper: [5e3; 2],
            half_backlash: 0.0,
            hysteresis: 1.0,
            dahl_stiffness: 5e3,
            travel: along.then_some(travel),
            ..gearbox()
        }
    }

    /// Right after a step's end (where `Sim::step` takes the loss powers) the hysteresis's branch is the move's, not
    /// rounding's: committed at a twist x with z > 0, the loss is z^2 |y'| / (r T_h) by hand, y' / r = x' - K c' x s'
    /// the gear's own twist's rate (`hysteresis_place`, K and T_h at the nut, c' the shaft's compliance's slope, s' the
    /// nut's speed), for the twist running on, turning back, and standing while the nut travels either way. 200 anchors
    /// along the stroke. With the anchor's x rebuilt as (x r) / r, 87 of 400 were off by more than 0.1 % (worst 200 %,
    /// the sign flipped) behind the screw, none without it.
    #[test]
    fn the_hysteresis_loss_at_the_anchor_goes_by_the_move() {
        for along in [false, true] {
            for k in 0..200 {
                let mut g = hysteresis_screw(along);
                let q = 0.3 + 1e-3 * k as f64;
                let x = 2e-4 + 1e-7 * k as f64;
                g.commit(5.0 * (q + 1e-4), q);
                let (rotor, out) = (5.0 * (q + x), q);
                g.commit(rotor, out);
                let s = g.nut(rotor);
                let here = g.at(s);
                let z = here.hysteresis_torque(x, 0.0).0;
                assert!(z > 0.0);
                let shift = g.travel.map_or(0.0, |t| -here.stiffness * t.delta(s).1 * x);
                // (rotor, output) speeds: the twist on and back with the output still, and the nut travelling at a
                // standing twist.
                for (w, v) in [(5e-3, 0.0), (-5e-3, 0.0), (5.0, 1.0), (-5.0, -1.0)] {
                    let own = w / 5.0 - v + shift * w / 5.0;
                    let hand = z * z * own.abs() / here.hysteresis;
                    let loss = g.loss_power(rotor, w, out, v);
                    if hand == 0.0 {
                        assert!(loss.abs() < 1e-12, "{along} {k} {w}: {loss} W");
                    } else {
                        assert!((loss / hand - 1.0).abs() < 1e-6, "{along} {k} {w}: {loss} against {hand} W by hand");
                    }
                }
            }
        }
    }

    /// The load 2 + 0.8 sin(2 pi 7 t) N m for a second, the nut held at 0.3 m or running from 0.8 to 0 m, the anchor
    /// committed after each step at the state the next step starts from: the work put in less the store's change less
    /// the loss integrated (trapezoids) closes to rounding, with the screw's compliance along the stroke and without.
    /// With the branch at the anchor from rounding 9.1e-5 J of 7.4e-4 J lost stayed open with the nut held, at any step.
    #[test]
    fn the_hysteresis_behind_a_screw_closes_its_budget_over_load_cycles() {
        for along in [false, true] {
            for (q0, q1) in [(0.3, 0.3), (0.8, 0.0)] {
                let mut g = hysteresis_screw(along);
                let n = 100_000;
                let dt = 1.0 / n as f64;
                let state = |g: &Gearbox, t: f64| {
                    let (q, f) = (q0 + (q1 - q0) * t, 2.0 + 0.8 * (std::f64::consts::TAU * 7.0 * t).sin());
                    (5.0 * (q + f / g.at(q).stiffness), q)
                };
                let power = |g: &Gearbox, t: f64| {
                    let h = 1e-7;
                    let ((r, o), (a, b)) = (state(g, t), (state(g, t + h), state(g, t - h)));
                    let (w, v) = ((a.0 - b.0) / (2.0 * h), (a.1 - b.1) / (2.0 * h));
                    let tq = g.torque(r, w, o, v);
                    (tq.rotor * w - tq.output * v, g.loss_power(r, w, o, v))
                };
                let (r, o) = state(&g, 0.0);
                g.commit(r, o);
                let e0 = g.energy(r, o);
                let (mut work, mut lost) = (0.0, 0.0);
                for i in 0..n {
                    let (t0, t1) = (i as f64 * dt, (i + 1) as f64 * dt);
                    let ((p0, l0), (p1, l1)) = (power(&g, t0), power(&g, t1));
                    work += 0.5 * (p0 + p1) * dt;
                    lost += 0.5 * (l0 + l1) * dt;
                    let (r, o) = state(&g, t1);
                    g.commit(r, o);
                }
                let (r, o) = state(&g, 1.0);
                let open = work - (g.energy(r, o) - e0) - lost;
                assert!(lost > 7e-4 && open.abs() < 1e-9, "{along} {q0}: {open} J open of {lost} J lost");
            }
        }
    }

    /// The lost-motion band, by hand. K1 1e4 N m/rad, half backlash 4e-4 rad, a band of 2e-4 rad: 1e-4 rad into the band
    /// 1e4 * 1e-8 / 4e-4 = 0.25 N m, at its end 1 N m (= K1 b / 2), 1e-4 rad beyond 2 N m; the twist for 2 N m is
    /// 4e-4 + 2e-4 / 2 + 2e-4 = 7e-4 rad.
    #[test]
    fn the_lost_motion_band_is_the_calculated_one() {
        let g = Gearbox { band: 2e-4, ..gearbox() };
        let out = |twist: f64| g.torque(5.0 * twist, 0.0, 0.0, 0.0).output;
        assert!((out(5e-4) - 0.25).abs() < 1e-9 && (out(6e-4) - 1.0).abs() < 1e-9 && (out(7e-4) - 2.0).abs() < 1e-9);
        assert!((g.static_twist(2.0) - 7e-4).abs() < 1e-15 && (g.static_twist(0.25) - 5e-4).abs() < 1e-15);
        let h = 1e-9;
        for twist in [5e-4, 6e-4, 7e-4] {
            let slope = (g.energy(5.0 * (twist + h), 0.0) - g.energy(5.0 * (twist - h), 0.0)) / (2.0 * h);
            assert!((slope - out(twist)).abs() < 1e-5, "{twist}: {slope}");
        }
    }

    /// The band with a spring of 1e4 N m/rad in series with the flanks of the test above (c = 1e-4 rad/N m, K1 = 5e3 in
    /// series): the flanks twist sqrt(2 b T / 1e4) in the band, the spring c T. 0.25 N m: 1e-4 + 2.5e-5 = 1.25e-4 rad
    /// beyond the backlash; the band ends at T_b = 1 N m at 2e-4 + 1e-4 = 3e-4 rad; 2 N m: 2 / 5e3 + 1e-4 = 5e-4 rad
    /// (the flanks' 3e-4 and the spring's 2e-4). The energy's slope is the torque, also across the band's end.
    #[test]
    fn a_spring_in_series_with_the_band_adds_its_own_twist_to_the_flanks() {
        let g = Gearbox { stiffness: 5e3, band: 2e-4, band_compliance: 1e-4, ..gearbox() };
        let out = |twist: f64| g.torque(5.0 * twist, 0.0, 0.0, 0.0).output;
        for (beyond, torque) in [(1.25e-4, 0.25), (3e-4, 1.0), (5e-4, 2.0)] {
            assert!((out(4e-4 + beyond) - torque).abs() < 1e-9, "{beyond}: {}", out(4e-4 + beyond));
            assert!((g.static_twist(torque) - 4e-4 - beyond).abs() < 1e-15, "{torque}: {}", g.static_twist(torque));
        }
        let h = 1e-9;
        for twist in [5.25e-4, 7e-4 - 2.0 * h, 7e-4 + 2.0 * h, 9e-4] {
            let slope = (g.energy(5.0 * (twist + h), 0.0) - g.energy(5.0 * (twist - h), 0.0)) / (2.0 * h);
            assert!((slope - out(twist)).abs() < 1e-5, "{twist}: {slope}");
        }
    }

    /// A strain wave gear's hysteresis of 2.909e-4 rad (1 arcmin) on K1 1e4 N m/rad: a flanks' friction T_h of
    /// 1.4545 N m, sigma = K1. Loaded to 0.01 rad (sigma x / T_h = 68.75: z is T_h to the bit) and unloaded, the torque
    /// is K1 x - T_h + 2 T_h exp(-sigma (0.01 - x) / T_h), zero at x = +1.4545e-4 rad; loaded back from -0.01 rad, zero at
    /// -1.4545e-4 rad: the loop is 2.909e-4 rad wide. Back at x = 0 the gear holds -1.4545 N m. From z = 0 at x = 0 (the
    /// first step's end), at x = T_h / sigma = 1.4545e-4 rad z = T_h (1 - 1/e) = 0.919419 N m, and twisting on at
    /// 0.5 rad/s the hysteresis takes s x' z^2 / T_h = 0.290592 W, the rate of energy lost as the twist runs on, and as
    /// much when a step ends there and the twist turns back.
    #[test]
    fn the_hysteresis_loop_is_as_wide_as_given_and_holds_its_torque_at_rest() {
        let th = 0.5 * 1e4 * 2.909e-4;
        let mut g = Gearbox { half_backlash: 0.0, hysteresis: th, ..gearbox() };
        let torque = |g: &Gearbox, x: f64| g.torque(5.0 * x, 0.0, 0.0, 0.0).output;
        g.commit(0.0, 0.0);
        assert_eq!(g.anchor, [0.0, 0.0]);
        let x = th / 1e4;
        assert!((torque(&g, x) - (1e4 * x + 0.919419)).abs() < 1e-6, "{}", torque(&g, x));
        assert!((g.loss_power(5.0 * x, 5.0 * 0.5, 0.0, 0.0) - 0.290592).abs() < 1e-6);
        // The loss is what the work put in leaves after spring and state: over 1e-9 rad of twist at 0.5 rad/s.
        let (h, rate) = (1e-9, 0.5);
        let work = torque(&g, x) * h;
        let stored = g.energy(5.0 * (x + h), 0.0) - g.energy(5.0 * x, 0.0);
        assert!((work - stored - g.loss_power(5.0 * x, 5.0 * rate, 0.0, 0.0) * h / rate).abs() < 1e-12);
        // A step ends there and the twist turns back: the friction still takes s x' z^2 / T_h = (-1)(-0.5) z^2 / T_h, the
        // same 0.290592 W (the direction comes from the rate at the anchor, not from x - x0 = 0).
        g.commit(5.0 * x, 0.0);
        assert!((g.loss_power(5.0 * x, -5.0 * 0.5, 0.0, 0.0) - 0.290592).abs() < 1e-6);

        g.commit(5.0 * 0.01, 0.0);
        assert!((g.anchor[1] - th).abs() < 1e-12);
        assert!(torque(&g, 1.4545e-4).abs() < 1e-9, "unloading: {} N m", torque(&g, 1.4545e-4));
        g.commit(0.0, 0.0);
        assert!((torque(&g, 0.0) + 1.4545).abs() < 1e-9, "at rest: {} N m", torque(&g, 0.0));
        g.commit(-5.0 * 0.01, 0.0);
        assert!(torque(&g, -1.4545e-4).abs() < 1e-9, "loading: {} N m", torque(&g, -1.4545e-4));
    }

    /// At small amplitudes the hysteresis is a spring of sigma beside K1, not a lock: a twist of 1e-7 rad at 100 Hz,
    /// stepped at 10 us as `Sim` steps (`commit` at each step's end), gives a first harmonic of torque in phase of
    /// (K1 + sigma) 1e-7 = 2e-3 N m and almost none in quadrature (sigma x / T_h = 7e-4: the loop is a sliver). The old
    /// friction on the twist's rate, T_h tanh(x' / 1e-3 rad/s), gave 0.09 N m in quadrature, 45 times the spring's.
    #[test]
    fn a_gear_with_hysteresis_answers_small_signals_as_its_stiffness() {
        let th = 0.5 * 1e4 * 2.909e-4;
        let mut g = Gearbox { half_backlash: 0.0, hysteresis: th, ..gearbox() };
        let (amp, w, dt) = (1e-7, std::f64::consts::TAU * 100.0, 1e-5);
        let (mut inphase, mut quad) = (0.0, 0.0);
        for k in 0..20_000 {
            let t = k as f64 * dt;
            let (x, rate) = (amp * (w * t).sin(), amp * w * (w * t).cos());
            let torque = g.torque(5.0 * x, 5.0 * rate, 0.0, 0.0).output;
            g.commit(5.0 * x, 0.0);
            // The last ten periods.
            if k >= 10_000 {
                inphase += torque * (w * t).sin() * 2.0 / 10_000.0;
                quad += torque * (w * t).cos() * 2.0 / 10_000.0;
            }
        }
        assert!((inphase / amp - 2e4).abs() < 0.01 * 2e4 && (quad / amp).abs() < 0.01 * 2e4, "{inphase} {quad}");
    }

    #[test]
    fn gearbox_efficiency_loses_torque_in_the_direction_of_power_flow() {
        let mut g = gearbox();
        g.efficiency = 0.9;
        let twist = 5.0 * g.static_twist(2.0);
        let driving = g.torque(twist, 0.0, 0.0, 50.0);
        let driven = g.torque(twist, 0.0, 0.0, -50.0);
        assert!((driving.output - 2.0 * 0.9).abs() < 1e-9, "{}", driving.output);
        assert!((driven.output - 2.0 / 0.9).abs() < 1e-9, "{}", driven.output);
        assert!((g.torque(twist, 0.0, 0.0, 0.0).output - 2.0).abs() < 1e-12);
    }

    /// A gear of ratio 10, K1 1e4 N m/rad, teeth of efficiency 0.8 (mu = 0.2), with its mesh friction; its bristle 100 K1
    /// (1e6 N m/rad), stiff enough that the friction law shows alone (the shipped K1:
    /// `the_shipped_bristle_rings_down_by_its_hand_calculated_ratio`).
    fn meshing() -> Gearbox {
        Gearbox { ratio: 10.0, half_backlash: 0.0, efficiency: 0.8, mesh_stiffness: 1e6, mesh_anchor: 0.0, ..gearbox() }
    }

    /// Passing 100 N m (a twist of 0.01 rad at the output), sliding forward the output gets (1 - 0.2) 100 = 80 N m and the
    /// rotor puts in 100 / 10 = 10 N m at 10 times the speed: 80 / 100 = 0.8. Driven back the output takes (1 + 0.2) 100 =
    /// 120 N m for the rotor's 10 N m: 100 / 120 = 0.833333 = 1 / (2 - 0.8), where the faded efficiency had 0.8 either
    /// way. Sticking, the friction is the bristle's 1e6 N m/rad times how far the output is from its anchor: 5 N m at
    /// 5e-6 rad, within the bound of 20 N m.
    #[test]
    fn the_mesh_friction_passes_the_teeth_efficiency_each_way() {
        let g = meshing();
        let rotor = |out: f64| 10.0 * (out + 0.01);
        let driving = g.torque(rotor(1.0), 0.0, 1.0, 0.0);
        assert!((driving.output - 80.0).abs() < 1e-9 && (driving.rotor - 10.0).abs() < 1e-12, "{driving:?}");
        let driven = g.torque(rotor(-1.0), 0.0, -1.0, 0.0);
        assert!((driven.output - 120.0).abs() < 1e-9, "{driven:?}");
        assert!((driven.rotor * 10.0 / driven.output - 1.0 / 1.2).abs() < 1e-12);
        let stuck = g.torque(rotor(5e-6), 0.0, 5e-6, 0.0);
        assert!((stuck.output - 95.0).abs() < 1e-9, "{stuck:?}");
        // Off, as before: the faded efficiency.
        let faded = Gearbox { mesh_stiffness: 0.0, ..g.clone() };
        assert!((faded.torque(rotor(1.0), 0.0, 1.0, 1.0).output - 100.0 * faded.loss_factor(100.0, 1.0)).abs() < 1e-9);
    }

    /// The feedforward against the mesh friction, by hand, for a load of 100 N m and a joint friction of 20 N m at the
    /// output of the gear of ratio 10 and efficiency 0.8. Forward the output takes 120 N m, so 120 / 0.8 = 150 go in, 50
    /// more than the load's own 100: 5 N m at the rotor. Backward it takes 100 - 20 = 80, of which 80 / 1.2 = 66.667 go
    /// in, 33.333 less than the load's: -3.3333 N m. At the plan's stop the mesh sticks: the output takes the load's 100,
    /// and the friction holds what it can of its 30 N m, 100 / 0.8 - 100 = 25: 2.5 N m, where a function of the speed
    /// gives 0. 10 urad back its bristle of 1e6 N m/rad has let 10 of the 25 go: 1.5 N m.
    #[test]
    fn the_planned_friction_holds_the_mesh_s_share_of_the_load_at_the_stop() {
        let (g, mut held) = (meshing(), 0.0);
        assert!((g.friction_at_rotor(20.0, 100.0, 1.0) - 5.0).abs() < 1e-12);
        assert!((g.friction_at_rotor(-20.0, 100.0, -1.0) + 10.0 / 3.0).abs() < 1e-12);
        assert_eq!(g.friction_at_rotor(0.0, 100.0, 0.0), 0.0);
        assert!((g.planned_friction_at_rotor(20.0, 100.0, 1.0, &mut held, 1e-3) - 5.0).abs() < 1e-12);
        assert!((g.planned_friction_at_rotor(0.0, 100.0, 0.0, &mut held, 1e-3) - 2.5).abs() < 1e-12);
        assert!((g.planned_friction_at_rotor(0.0, 100.0, -0.01, &mut held, 1e-3) - 1.5).abs() < 1e-9);
        // The faded efficiency, without the mesh friction, lets go at rest as the gear itself does.
        let faded = Gearbox { mesh_stiffness: 0.0, ..g };
        assert!((faded.planned_friction_at_rotor(20.0, 100.0, 1.0, &mut held, 1e-3) - 5.0).abs() < 1e-9);
        assert_eq!(faded.planned_friction_at_rotor(0.0, 100.0, 0.0, &mut held, 1e-3), 0.0);
    }

    /// The switch's width over the speed is what the teeth's friction stops within a sub-step (`Gearbox::fit_switch`), by
    /// hand: at 100 N m and an efficiency of 0.8 on 1e-3 kg m^2 with h = 15.625 us, 100 |ln 0.8| h / J = 0.348662 rad/s,
    /// so the power 34.8662 W in place of 0.5 W, and the torque's slope at rest 100 |ln 0.8| / 0.348662 = J / h = 64 N m
    /// s/rad (with 0.5 W 4462.87 N m s/rad, 70 times what RK4 follows on that inertia: 70 cuts of the step). A small
    /// torque keeps the 0.5 W: at 5 N m the friction's own width is 0.087 W. Then a spring's 100 N m on the inertia, an
    /// opposing 100 N m on it: pushed off by 1 rad/s it comes to rest at the sub-step as it is, uncut.
    #[test]
    fn the_efficiencys_switch_is_as_wide_as_its_friction_stops_in_a_sub_step() {
        let (h, j) = (15.625e-6, 1e-3);
        let mut g = Gearbox { mesh_stiffness: 0.0, ..meshing() };
        let slope = |g: &Gearbox| 100.0 * (g.loss_factor(100.0, -1e-7) - g.loss_factor(100.0, 1e-7)) / 2e-7;
        assert!((slope(&g) - 4462.87).abs() < 0.01, "{}", slope(&g));
        g.fit_switch(j);
        assert!((g.switch_width * 1e4 - 34.8662).abs() < 1e-4, "{}", g.switch_width);
        assert!((slope(&g) - 64.0).abs() < 1e-4, "{}", slope(&g));
        assert!((g.loss_factor(5.0, 0.05) - 0.8f64.powf(0.5f64.tanh())).abs() < 1e-15);
        let settled = |g: &Gearbox| {
            let mut w = [1.0];
            let mut rk = sim_core::Rk4::new(1);
            for _ in 0..4000 {
                rk.step(|w, dw| dw[0] = 100.0 * (g.loss_factor(100.0, w[0]) - 1.0) / j, &mut w, h);
            }
            w[0]
        };
        assert!(settled(&g).abs() < 1e-9, "{} rad/s left", settled(&g));
        // As it was, the 0.5 W alone, uncut, it rings on in its own switch.
        g.switch_width = 0.0;
        assert!(settled(&g).abs() > 1e-3, "{} rad/s left", settled(&g));
    }

    /// With the no-load running torque (`GearDrag`) at the input: a catalogue efficiency of 0.9 at 50 N m out with
    /// T0 = 0.1 N m at the reference speed leaves the teeth 1 / (1 / 0.9 - 10 0.1 / 50) = 0.916497. At that point, driving
    /// at the reference speed: T1 = 50 / (10 0.916497) + 0.1 = 5.555556 N m, 50 / (10 T1) = 0.9; at a tenth of the torque
    /// T1 = 5 / 9.16497 + 0.1 = 0.645556 N m, 5 / 6.45556 = 0.774527: the efficiency falls at part load.
    #[test]
    fn mesh_friction_and_drag_give_the_catalogue_efficiency_and_less_at_part_load() {
        let drag = GearDrag { torque: 0.1, speed: 300.0 };
        let tooth = drag.tooth_efficiency(0.9, 10.0, 50.0);
        assert!((tooth - 0.916497).abs() < 1e-6, "{tooth}");
        let g = Gearbox { efficiency: tooth, ..meshing() };
        for (out, want) in [(50.0, 0.9), (5.0, 0.774527)] {
            // The twist that passes out / tooth, the output sliding forward at 30 rad/s (the input at 300).
            let held = out / tooth;
            let t = g.torque(10.0 * (1.0 + held / 1e4), 300.0, 1.0, 30.0);
            let input = t.rotor + drag.torque(300.0, 1.0);
            let efficiency = t.output * 30.0 / (input * 300.0);
            assert!((t.output - out).abs() < 1e-9 && (efficiency - want).abs() < 1e-6, "{efficiency} at {out} N m");
        }
    }

    /// The output (1 kg m^2) on the gear, its rotor set by `rotor(t)`, against a constant load torque `load` (a weight
    /// that the gear holds up), from at rest at `start`: RK4 at 1e-5 s with the anchor committed after each step. The
    /// output angle and speed at each step, and the energy the gear's loss power took.
    fn run_output(
        g: &mut Gearbox,
        rotor: impl Fn(f64) -> f64,
        load: f64,
        start: f64,
        seconds: f64,
    ) -> (Vec<(f64, f64, f64)>, f64) {
        let (dt, mut state, mut lost) = (1e-5, [start, 0.0], 0.0);
        let mut trace = Vec::new();
        let steps = (seconds / dt).round() as usize;
        let rotor_speed = |t: f64| (rotor(t + 1e-7) - rotor(t - 1e-7)) / 2e-7;
        for k in 0..steps {
            let t = k as f64 * dt;
            let f = |s: [f64; 2], t: f64| [s[1], g.torque(rotor(t), rotor_speed(t), s[0], s[1]).output - load];
            let k1 = f(state, t);
            let k2 = f([state[0] + 0.5 * dt * k1[0], state[1] + 0.5 * dt * k1[1]], t + 0.5 * dt);
            let k3 = f([state[0] + 0.5 * dt * k2[0], state[1] + 0.5 * dt * k2[1]], t + 0.5 * dt);
            let k4 = f([state[0] + dt * k3[0], state[1] + dt * k3[1]], t + dt);
            let power = |s: [f64; 2], t: f64| g.loss_power(rotor(t), rotor_speed(t), s[0], s[1]);
            let p0 = power(state, t);
            state = [
                state[0] + dt / 6.0 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]),
                state[1] + dt / 6.0 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]),
            ];
            lost += 0.5 * dt * (p0 + power(state, t + dt));
            g.commit(rotor(t + dt), state[0]);
            trace.push((t + dt, state[0], state[1]));
        }
        (trace, lost)
    }

    /// A weight of 100 N m held by the gear (a twist of 0.01 rad, anchored there). The motor winds the gear on slowly
    /// (1 N m of spring torque per second at a blocked output): the output stands, but for the bristle's give of at most
    /// 25 / 1e6 = 2.5e-5 rad, until the gear passes 100 / 0.8 = 125 N m, the torque that lifts the weight; then it lifts.
    /// Wound back the other way it stands until 100 / 1.2 = 83.33 N m and then lowers: it holds anything in between.
    #[test]
    fn a_held_gear_stands_inside_its_friction_band_and_breaks_away_at_its_ends() {
        for (direction, edge) in [(1.0, 125.0), (-1.0, 100.0 / 1.2)] {
            let mut g = Gearbox { damping: 20.0, ..meshing() };
            // At rest the twist 0.01 rad holds the weight with no friction.
            let rotor = move |t: f64| 10.0 * (0.01 + direction * t / 1e4);
            let (trace, _) = run_output(&mut g, rotor, 100.0, 0.0, 50.0);
            let away = trace.iter().find(|(_, angle, _)| angle.abs() > 3e-5).expect("it never broke away");
            // The spring's torque then, at the output standing within the bristle's give: 1e4 (rotor / 10 - angle).
            let held = 1e4 * (rotor(away.0) / 10.0 - away.1);
            assert!((held - edge).abs() < 3.0, "direction {direction}: broke away at {held} N m, by hand {edge}");
            let before = trace.iter().take_while(|(t, ..)| 1e4 * (rotor(*t) / 10.0) < edge - 3.0);
            assert!(before.clone().all(|(_, angle, _)| angle.abs() <= 2.5e-5 + 1e-9));
        }
    }

    /// Around zero load, the motor held: the output (1 kg m^2 on 1e4 N m/rad, 15.9 Hz) let go 0.01 rad off. The friction
    /// mu 1e4 |x| against the motion takes, from one turning point A1 to the next A2, mu 1e4 (A1^2 + A2^2) / 2 of the
    /// spring's 1e4 (A1^2 - A2^2) / 2: A2 / A1 = sqrt((1 - mu) / (1 + mu)), a cycle (1 - mu) / (1 + mu) = 0.666667, a
    /// damping of ln(1.5) / (2 pi) = 0.0645 (the faded efficiency gives the same ring some 1 %). The bristle's give at
    /// each reversal, 2 mu / 100 of the amplitude, leaves a little less: within 5 %. And the loss power integrates to the
    /// energy the ring lost (spring, bristle and output) within 1 %: the power jumps where the friction sticks or slides
    /// on inside a step, which the trapezoid takes at the step's ends, by up to F w dt = 9 W 1e-5 s each time, four times
    /// a cycle (seen: 0.4 %).
    #[test]
    fn a_ring_around_zero_load_decays_by_the_hand_calculated_damping() {
        let mut g = meshing();
        g.mesh_anchor = f64::NAN;
        let (trace, lost) = run_output(&mut g, |_| 0.0, 0.0, 0.01, 0.4);
        let peaks: Vec<f64> =
            trace.windows(3).filter(|w| w[1].1 > w[0].1 && w[1].1 >= w[2].1 && w[1].1 > 0.0).map(|w| w[1].1).collect();
        let ratio = peaks[1] / peaks[0];
        assert!((ratio / (0.8 / 1.2) - 1.0).abs() < 0.05, "a cycle {ratio}, by hand 0.666667, peaks {peaks:?}");
        let &(_, angle, speed) = trace.last().unwrap();
        let energy = |angle: f64, speed: f64| g.energy(0.0, angle) + 0.5 * speed * speed;
        let gone = energy(0.01, 0.0) - energy(angle, speed);
        assert!((lost - gone).abs() < 1e-2 * gone, "lost {lost} J, gone {gone} J");
    }

    /// The same ring with the shipped bristle, sigma = K1 (`MESH_STIFFNESS`). At a turning point A the friction stands at
    /// its bound mu K A, its anchor at A - mu K A / sigma = A (1 - mu). Turning back the output sticks on the spring and the
    /// bristle (2 K) until the friction reaches the other bound, K (x - A (1 - mu)) = -mu K x at x1 = A (1 - mu) / (1 + mu),
    /// with v1^2 = K (1 + mu^2) (A^2 - x1^2) (1 kg m^2); then it slides, on K (1 - mu) down to x = 0 and on K (1 + mu)
    /// beyond, to the next turning point A2: A2^2 / A^2 = ((1 + mu^2)(1 - r^2) + (1 - mu) r^2) / (1 + mu), r = 2 / 3, = 7 / 9
    /// per half cycle. A cycle keeps 7 / 9 = 0.777778 of its amplitude, a damping of ln(9 / 7) / (2 pi) = 0.0400 against the
    /// friction law's 0.0645: the bristle's give at each reversal.
    #[test]
    fn the_shipped_bristle_rings_down_by_its_hand_calculated_ratio() {
        let mut g = Gearbox { mesh_stiffness: MESH_STIFFNESS * 1e4, mesh_anchor: f64::NAN, ..meshing() };
        let (trace, _) = run_output(&mut g, |_| 0.0, 0.0, 0.01, 0.4);
        let peaks: Vec<f64> =
            trace.windows(3).filter(|w| w[1].1 > w[0].1 && w[1].1 >= w[2].1 && w[1].1 > 0.0).map(|w| w[1].1).collect();
        for w in peaks.windows(2).take(4) {
            assert!((w[1] / w[0] - 7.0 / 9.0).abs() < 1e-4, "a cycle {}, by hand 0.777778 ({peaks:?})", w[1] / w[0]);
        }
    }

    /// The mesh friction's bound by the direction: with the gear at an efficiency of 0.8 it takes 0.2 of the held torque
    /// from the output it drives; driven back 0.2 of it too at a back ratio of 1 (as before), and at r = 0.5 the back
    /// efficiency 0.8 x 0.5 = 0.4 exactly: the output must bring 100 / 0.4 = 250 N m, a friction of 150 N m. Held 100 N m,
    /// the bristle far from its anchor either way.
    #[test]
    fn the_mesh_friction_is_bounded_by_the_back_efficiency_when_driven_back() {
        for (ratio, back) in [(1.0, 20.0), (0.5, 150.0)] {
            let g = Gearbox { back_ratio: ratio, ..meshing() };
            assert!((g.mesh_friction(100.0, 1.0) - 20.0).abs() < 1e-12);
            assert!((g.mesh_friction(100.0, -1.0) + back).abs() < 1e-9, "{ratio}: {}", g.mesh_friction(100.0, -1.0));
            assert!((g.mesh_friction(-100.0, -1.0) + 20.0).abs() < 1e-12);
            assert!((g.mesh_friction(-100.0, 1.0) - back).abs() < 1e-9);
        }
    }

    /// The step is cut where a stop is met within it and while an axis rests in it (the stiff contact's frequency is
    /// what the base step cannot hold: stroke 1 m, dt = 1 ms, the reach 2 steps at the speed, 2 mm at 1 m/s): 1 mm
    /// short of the face going in, and 1 mm or 5 cm inside it at rest, is cut by `STOP_SUBSTEPS`; mid-stroke, or with no
    /// stops, it is not.
    #[test]
    fn the_step_is_cut_at_a_stop_and_while_resting_in_it() {
        let stop = HardStop { stiffness: 1e6, damping: 200.0, ..HardStop::NONE };
        let (stroke, dt) = (1.0, 1e-3);
        let cut = |pos: f64, vel: f64| stop.substeps(pos, vel, stroke, dt);
        assert_eq!(cut(0.999, 1.0), STOP_SUBSTEPS);
        assert_eq!(cut(0.5, 1.0), 1);
        assert_eq!(cut(1.001, 0.0), STOP_SUBSTEPS);
        assert_eq!(cut(1.05, 0.0), STOP_SUBSTEPS);
        assert_eq!(HardStop::NONE.substeps(0.999, 1.0, stroke, dt), 1);
        // A cylinder's at the face alone: 1 mm inside at 0.4 m/s it could be out in two steps and a half; at 0.6 m/s in
        // less than two; at 2.6 m/s the damper takes 520 of the spring's 1000 N 1 mm inside, whatever the step.
        let face = |pos: f64, vel: f64, dt: f64| stop.substeps_at_the_face(pos, vel, stroke, dt);
        assert_eq!([face(1.001, 0.0, dt), face(1.001, -0.4, dt), face(0.5, 1.0, dt)], [1; 3]);
        assert_eq!([face(0.999, 1.0, dt), face(1.001, -0.6, dt), face(1.001, 2.6, 1e-5)], [STOP_SUBSTEPS; 3]);
    }
}
