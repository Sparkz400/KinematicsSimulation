//! What the motors of a machine leave a path timed by them: their torque curves and friction, and the share kept back for the
//! control loops.

use super::*;
use crate::control::CommandError;
use crate::drive::DriveParams;
use sim_core::{AxisInfo, Machine};
use std::sync::Arc;

// ---------------------------------------------------------------------------------------------
// Timing as fast as the motors allow.

/// What a time-optimal plan keeps within beside each motor's torque-speed curve, its rated speed and the axes' jerk
/// limits (see `plan_time_optimal`).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlanLimits {
    /// The share of each torque limit the plan may use (`profile.torque_reserve`): of the motor's torque-speed curve, of
    /// the torque of the drive's maximum current, and of the gearbox's and the pulley's torque rating.
    pub reserve: f64,
    /// The lowest and the highest tension a belt section may have and the share of the room to them the plan may use.
    pub tension: [f64; 3],
    /// Per motor (in the order of `Machine::motors`) its gearbox: the ratio, the inertia that turns at its input (rotor
    /// and gearbox, kg m^2), the most torque at its output (N m), `ratings.gearbox_max_torque_nm` (M2max) or
    /// `pulley_max_torque_nm` where that is lower (infinite where the config rates neither), and its efficiency
    /// (`gearbox.efficiency` with effects.gearbox_efficiency, else 1). `None` (or no entry) where the machine reports no
    /// gearbox output torque, or the gearbox is neither rated nor lossy.
    pub gearbox: Vec<Option<[f64; 4]>>,
    /// The most load a guide may carry, `ratings.guide_max_load_n` (N); infinite without. The plan keeps `reserve` of it.
    pub guide: f64,
    /// Per motor (in the order of `Machine::motors`) the friction on its shaft as the motor and its gearbox have it:
    /// [Coulomb level, viscous, smoothing speed, gearbox drag at its reference speed, that speed] in N m and rad/s
    /// (`mech::ShaftFriction`, `mech::GearDrag`), all 0 with effects.motor_friction and gearbox_drag off. No entry: none.
    #[serde(default)]
    pub friction: Vec<[f64; 5]>,
    /// Per motor (in the order of `Machine::motors`) the drive's and the gearbox's ratings that bound the plan beside the
    /// motor: [the drive's maximum current `ratings.drive_max_current_a` (A, whether or not effects.drive_current_limit
    /// holds the drive to it), the gearbox's maximum input speed `ratings.gearbox_max_input_speed_rpm` (rad/s), the
    /// most power the braking resistor takes `ratings.braking_resistor_peak_w` (W, shared out evenly over the motors of
    /// a line-up that brakes through one module)], each infinite without. No entry: none.
    #[serde(default)]
    pub ratings: Vec<[f64; 3]>,
    /// `profile.time_optimal_margin`: the share of every limit the plan may use, on top of the reserves (1: all).
    #[serde(default = "one")]
    pub margin: f64,
    /// The controller interpolates the plan's points with the Hermite cubic (`profile.trajectory_spline = "hermite"`);
    /// false: with the C2 spline, as shipped. It sets what `piece_limits` keeps back for the cubics' overshoot.
    #[serde(default)]
    pub hermite: bool,
    /// The share of every speed rating the plan keeps back for the velocity loops' following (`speed_kept_of`, the
    /// largest over the motors); at least `SPEED_KEPT`.
    #[serde(default = "speed_kept")]
    pub speed_kept: f64,
    /// Per motor (in the order of `Machine::motors`) what the keep-back at a place takes from the motor's loop and drive
    /// (`LoopKeep`, `PlanLimits::kept_at`): with it the share kept back is that of the place's own pose (its drive
    /// trains, rigid inertias and jerks) and `speed_kept` is the least of them. No entry: `speed_kept` everywhere.
    #[serde(default)]
    pub loops: Vec<LoopKeep>,
    /// Per motor (in the order of `Machine::motors`) what the limits over the whole cycle leave it
    /// (`control::cycle`): [the torque beside the one that holds the tool, N m, which it may give at a standstill and
    /// which falls as sqrt(1 - v / V) to the path's top speed V (`Place::budget`); its speed, rad/s], infinite where
    /// nothing binds. No entry: none.
    #[serde(default)]
    pub cycle: Vec<[f64; 2]>,
    /// Per motor the inertia its shaft attachments (`[[coupling]]`) add to the rigid model's, kg m^2; no entry: none.
    #[serde(default)]
    pub attached: Vec<f64>,
}

/// What `speed_kept_of` takes of one motor's loop and drive: the loop's integral gain (N m per rad), the share of the
/// torque J a its precontrol gives, the drive's peak torque (N m) and the top speed (rad/s) the share is taken over.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoopKeep {
    pub ki: f64,
    pub torque_ff: f64,
    pub peak_torque: f64,
    pub max_speed: f64,
}

fn one() -> f64 {
    1.0
}

fn speed_kept() -> f64 {
    SPEED_KEPT
}

/// The share of its top speed `top` (rad/s) that a motor's velocity loop follows a ramp of acceleration `acc` (rad/s^2)
/// off by, at most, from the loop's integral gain `ki` (N m per rad), the inertia `inertia` (kg m^2) it is tuned for
/// and the share `feedforward` of the torque J a that the precontrol gives. The speed error e of the PI loop on a ramp
/// a t, with the loop's torque (1 - feedforward) J a to find, obeys J e'' + kp e' + ki e = 0 with e'(0) = (1 -
/// feedforward) a, whose peak is at most (1 - feedforward) a / w_n for the natural frequency w_n = sqrt(ki / J)
/// (the underdamped peak a/w_n exp(-z acos(z) / sqrt(1 - z^2)) is below it, as is the critical a/(e w_n)). The share is
/// that over `top`, at least `SPEED_KEPT`: a loop that follows a ramp closely keeps the least. On top of it the speed
/// `train` (rad/s) that an elastic drive train adds (`train_speed`); at most `SPEED_KEPT_MOST` in all.
pub fn speed_kept_of(ki: f64, inertia: f64, feedforward: f64, acc: f64, top: f64, train: f64) -> f64 {
    let peak = (1.0 - feedforward).max(0.0) * acc * (inertia / ki).sqrt();
    let share = peak / top;
    let share = if share.is_finite() { share.max(SPEED_KEPT) } else { SPEED_KEPT };
    let train = train / top;
    (share + if train.is_finite() { train.max(0.0) } else { 0.0 }).min(SPEED_KEPT_MOST)
}

/// How much faster than the plan's rigid motion a motor runs with an elastic drive train (`Machine::trains`) while its
/// acceleration changes at the jerk `jerk` (rad/s^3), rad/s. Two masses on a spring k, the rotor's side J_m and the
/// load's J_L (s = J_L / (J_m + J_L), w^2 = k / J_L the load's frequency against the motor held), the motor's torque the
/// rigid (J_m + J_L) a(t): the twist x = theta_m - theta_L obeys x'' + k (1/J_m + 1/J_L) x = (J_m + J_L) / J_m a, so at
/// a steady a it holds x = a / w^2, and while a changes at j it grows at x' = j / w^2 (to which the free swing
/// (j / w^2) (1 - cos) settles about its mean). The motor runs ahead of the masses' common speed by s x', so by
/// s j / w^2; the swing's peak is twice that, which the velocity loop damps. A ramp quicker than the train's swing is
/// a step of the acceleration `acc` (rad/s^2, the most the motor has): x = acc / w^2 (1 - cos W t) at the swing's own
/// frequency W = sqrt(k (1/J_m + 1/J_L)) = w / sqrt(1 - s), so x' peaks at acc W / w^2 however high the jerk limit;
/// the lower of the two.
pub fn train_speed(train: sim_core::Train, jerk: f64, acc: f64) -> f64 {
    let w = std::f64::consts::TAU * train.hz;
    let swing = w / (1.0 - train.load_share).sqrt();
    train.load_share * jerk.abs().min(acc.abs() * swing) / (w * w)
}

impl PlanLimits {
    /// The torque share and the belt only, with no gearbox or guide rating and no friction.
    pub fn new(reserve: f64, tension: [f64; 3]) -> Self {
        Self {
            reserve,
            tension,
            gearbox: Vec::new(),
            guide: f64::INFINITY,
            friction: Vec::new(),
            ratings: Vec::new(),
            margin: 1.0,
            hermite: false,
            speed_kept: SPEED_KEPT,
            loops: Vec::new(),
            cycle: Vec::new(),
            attached: Vec::new(),
        }
    }

    /// The share of every speed rating kept back at the tool pose `pose`, `speed_kept_of` of each motor with the train,
    /// the rigid inertia and the jerk it has there (the most over the motors, at least `SPEED_KEPT`); `speed_kept`
    /// where no `loops` are given.
    pub fn kept_at(&self, machine: &dyn Machine, pose: &[f64]) -> f64 {
        self.kept_at_reserve(machine, pose, self.reserve)
    }

    /// `kept_at` with the torque reserve `reserve` the motors' acceleration comes from (`reserve` of these limits, which
    /// the plan holds times the margin).
    pub(super) fn kept_at_reserve(&self, machine: &dyn Machine, pose: &[f64], reserve: f64) -> f64 {
        if self.loops.is_empty() {
            return self.speed_kept;
        }
        let trains = machine.trains(pose);
        let jerks = crate::control::motor_jerks(machine, pose);
        crate::control::inertias_with(machine, pose, &self.attached)
            .iter()
            .zip(&self.loops)
            .enumerate()
            .filter(|(_, (inertia, _))| **inertia > 0.0)
            .map(|(k, (&inertia, p))| {
                let acc = reserve * p.peak_torque / inertia;
                let train = trains.get(k).copied().flatten().map_or(0.0, |t| train_speed(t, jerks[k], acc));
                speed_kept_of(p.ki, inertia, p.torque_ff, acc, p.max_speed, train)
            })
            .fold(SPEED_KEPT, f64::max)
    }

    /// The share the motors' curves are built with: where each place keeps back its own share (`kept_at`) the least
    /// there is, which each place's speed ceiling then lowers (`Place::scale`).
    pub(super) fn curve_kept(&self) -> f64 {
        if self.loops.is_empty() { self.speed_kept } else { SPEED_KEPT }
    }

    /// These limits with the margin taken into the reserves: the torque share and the share of the belt's room.
    fn with_margin(&self) -> Self {
        let mut out = self.clone();
        out.reserve *= self.margin;
        out.tension[2] *= self.margin;
        out
    }

    /// Each motor's drive as the plan holds it: its maximum current no more than the drive's rating, and its maximum
    /// speed no more than the gearbox's input speed rating, times the margin, less `speed_kept`.
    fn rated(&self, drives: &[&DriveParams]) -> Vec<DriveParams> {
        self.rated_keeping(drives, self.speed_kept)
    }

    /// `rated` with the share `kept` kept back of the speed ratings.
    fn rated_keeping(&self, drives: &[&DriveParams], kept: f64) -> Vec<DriveParams> {
        drives
            .iter()
            .enumerate()
            .map(|(m, drive)| {
                let [current, speed, _] = self.ratings.get(m).copied().unwrap_or([f64::INFINITY; 3]);
                let mut drive = (*drive).clone();
                drive.drive_max_current = drive.drive_max_current.min(current);
                drive.max_speed = drive.max_speed.min(speed) * self.margin * (1.0 - kept);
                drive
            })
            .collect()
    }

    /// The most power motor `m`'s braking may feed back (W), times the margin; infinite without a rating.
    fn braking(&self, m: usize) -> f64 {
        self.ratings.get(m).map_or(f64::INFINITY, |r| r[2] * self.margin)
    }

    /// The steady friction on motor `m`'s shaft at the speed `speed` (rad/s, at least 0): c tanh(w / smoothing) + b w +
    /// T0 (w / n0)^(2/3), as `mech::ShaftFriction::torque` has it at the reference temperature, without the breakaway's
    /// Stribeck rise near a standstill.
    pub fn shaft_friction(&self, m: usize, speed: f64) -> f64 {
        let Some(&[coulomb, viscous, smoothing, ..]) = self.friction.get(m) else { return 0.0 };
        // Without a smoothing (some machines' motors have none here) 0 / 0 is no friction at rest, not no number.
        if speed == 0.0 {
            return 0.0;
        }
        coulomb * (speed / smoothing).tanh() + viscous * speed + self.gearbox_drag(m, speed)
    }

    /// The share of `shaft_friction` that is motor `m`'s gearbox's: the drag at its input.
    pub fn gearbox_drag(&self, m: usize, speed: f64) -> f64 {
        let Some(&[_, _, _, drag, at]) = self.friction.get(m) else { return 0.0 };
        if drag > 0.0 { drag * (speed / at).powf(crate::mech::DRAG_EXPONENT) } else { 0.0 }
    }
}

/// The most torque a motor gives the time-optimal plan at the speed `speed`, before the reserve: its torque-speed curve
/// at that speed or the rated speed where that is higher (level up to it) or, with effects.drive_current_limit, the torque of the drive's maximum current where that is lower.
fn motor_torque(drive: &DriveParams, speed: f64) -> f64 {
    let curve = drive.torque_curve(speed.max(drive.rated_speed)).1;
    if drive.drive_max_current.is_finite() { curve.min(drive.torque_of(drive.drive_max_current)) } else { curve }
}

/// Speeds at which a motor's torque-speed curve is read for the time-optimal plan (`MotorCurve`), evenly from zero to
/// its maximum speed.
const CURVE_SAMPLES: usize = 256;

/// What one motor gives the time-optimal plan by its speed: its torque-speed curve (`DriveParams::torque_curve`, which
/// falls above the rated speed: linearly to the no-load speed, or with effects.field_weakening as the d-q model has it),
/// or the torque of the drive's maximum current where that is lower, as it drives (`motoring`, torque in the direction
/// it turns) and as it brakes, less what the reserve keeps at a standstill ((1 - reserve) times the torque there: for
/// friction and elasticity, which do not shrink with the speed), read at `CURVE_SAMPLES` + 1 speeds `step` apart from
/// zero to its maximum speed (`DriveParams::max_speed`) and lowered so that neither rises with the speed. Up to the
/// rated speed that is `reserve` times the curve, as before; above it the room falls faster than the curve. The motor's
/// own shaft friction and its gearbox's drag at each speed (`PlanLimits::shaft_friction`) come off as it drives; as it
/// brakes they would help, which is not counted (at a standstill there is none).
#[derive(Debug)]
pub(super) struct MotorCurve {
    step: f64,
    pub(super) motoring: Vec<f64>,
    pub(super) braking: Vec<f64>,
    /// The most power its braking may feed back to the DC link (`PlanLimits::braking`): as it brakes at the speed w its
    /// torque is held to power / |w| as well, the mechanical power, which while braking exceeds the electrical by the losses, so the bound is on the safe side.
    power: f64,
}

impl MotorCurve {
    fn new(drive: &DriveParams, reserve: f64, power: f64, friction: impl Fn(f64) -> f64) -> Self {
        let step = drive.max_speed / CURVE_SAMPLES as f64;
        let most =
            if drive.drive_max_current.is_finite() { drive.torque_of(drive.drive_max_current) } else { f64::INFINITY };
        let at = |speed: f64| {
            let (low, high) = drive.torque_curve(speed);
            [high.min(most), (-low).min(most)]
        };
        // What friction and elasticity keep of the torque at a standstill, they keep at every speed: where the curve has
        // less than that left, the rigid torque has to stay as far on the other side (below zero here).
        let kept = at(0.0).map(|t| (1.0 - reserve) * t);
        let (mut motoring, mut braking) = (Vec::new(), Vec::new());
        let (mut drives, mut brakes) = (f64::INFINITY, f64::INFINITY);
        for i in 0..=CURVE_SAMPLES {
            let [high, low] = at(i as f64 * step);
            drives = drives.min((1.0 - KEPT_BACK) * (high - kept[0] - friction(i as f64 * step)));
            brakes = brakes.min((1.0 - KEPT_BACK) * (low - kept[1]));
            motoring.push(drives);
            braking.push(brakes);
        }
        Self { step, motoring, braking, power: (1.0 - KEPT_BACK) * power }
    }

    /// The highest speed the motor may turn at.
    pub(super) fn max_speed(&self) -> f64 {
        self.step * CURVE_SAMPLES as f64
    }

    /// The lowest and the highest torque at the (signed) motor speed `speed` and at every speed of its sign below it: the
    /// curve as read at the next speed up, which is no higher, as the curve does not rise. Beyond the maximum speed an
    /// empty range.
    pub(super) fn range(&self, speed: f64) -> (f64, f64) {
        // The rounding of a speed at the maximum is not beyond it.
        let i = (speed.abs() / self.step * (1.0 - 1e-12)).ceil() as usize;
        let (Some(drives), Some(brakes)) = (self.motoring.get(i), self.braking.get(i)) else {
            return (f64::INFINITY, f64::NEG_INFINITY);
        };
        // The braking power's bound is the tightest at the speed itself, among the speeds of its sign up to it.
        let brakes = brakes.min(self.power / speed.abs());
        if speed >= 0.0 { (-brakes, *drives) } else { (-drives, brakes) }
    }
}

/// Plans the timing of a path as fast as the motors allow, within the jerk limits of the axes, point by point.
///
/// The path is the one `plan` times (transition curves included, their lengths for the speeds the motors allow per
/// piece, `motor_limits`), with its look-ahead over the junctions, the speed at a junction and the stop at a corner.
/// Within a piece the limits are read at places about 2 mm apart (`piece_limits`): at each the rigid model gives how
/// fast each motor turns per speed along the path, and its torque as c a + d v^2 + e for the acceleration a and the
/// speed v along the path (with the centripetal and Coriolis torque of the speed, `Machine::feedforward_torque_moving`,
/// and e the torque that holds the tool there). Each motor is judged by its own drive and motor (`drives`, in the order
/// of `Machine::motors`): it may turn up to its maximum speed (`DriveParams::max_speed`) and give `reserve` times its
/// torque-speed curve at the speed it turns (level up to the rated speed, falling above it: `MotorCurve`), or of the
/// torque of the drive's maximum current where that is lower (effects.drive_current_limit), each way as gravity pushes
/// and as it drives or brakes. The rest is for friction and elasticity, which the
/// rigid model leaves out. Each axis keeps its jerk limit: on a line the ramps use it in full, on a curve 0.4 of it,
/// and the rest is for the jerk that speed and acceleration make on the curve.
///
/// A gearbox (`PlanLimits::gearbox`) keeps `reserve` times its output torque rating: the output torque is the ratio
/// times the motor's torque less what turns the inertia at the input, again of the form c a + d v^2 + e. A guide keeps
/// its load rating (`PlanLimits::guide`): the machine gives each guide's load as a load at rest plus the size of a part
/// linear in the acceleration (`Machine::rigid_guide_loads`).
///
/// Each piece then follows the highest speed its places allow (`smoothed`: the places' top speeds, lowered where the
/// speed could not come down in time or would bend too sharply for the jerk) from below, as fast as the jerk and the
/// acceleration there allow, from its start and from its end (`follow`), and the two runs meet at a top speed at which
/// both have no acceleration (`piece_timing`): the highest that fits. The velocity and acceleration limits of the axes
/// play no part.
///
/// The belt is a limit of the plan too: `tension` is the lowest and the highest tension a belt section may have
/// (`ratings.belt_min_tension_n` and `belt_max_tension_n`, each less `profile.tension_margin_n`; -inf and inf where the
/// config has none) and the share of the room to them the plan may use (`profile.tension_reserve`). The rigid model gives
/// each section's tension at each place as c + g . acceleration (`Machine::rigid_tensions_moving`: c a + b v + d v^2 along the path, as the checks' fit),
/// so each section and place is one more bound: |g . acceleration| <= share * min(highest - c, c - lowest), the same
/// room both ways. The rest of the room is for what the rigid model leaves out: the margin for the guide friction the
/// belt pulls, the share (0.5 in the shipped configs) for the belt's vibration, which after a quick ramp of acceleration
/// overshoots by up to the rigid model's change of tension, either way.
pub fn plan_time_optimal(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
    read_time_optimal(machine, drives, limits, start, pieces, cycle, tolerance, slack)?.timed(
        machine.axes(),
        &limits.cycle,
        cycle,
    )
}

/// A path as `plan_time_optimal` times it, all that asks the machine read: its geometry, and per piece its places with
/// their spacing and the ramps' jerk. The limits over the cycle are not in it, so that their search (`control::cycle`)
/// reads a path once and times it under one budget after the other.
pub(crate) struct TimeOptimalPath {
    geo: Vec<Geo>,
    read: Vec<(Vec<Place>, f64, f64)>,
}

/// Reads the path of `plan_time_optimal`; `PlanLimits::cycle` plays no part.
#[allow(clippy::too_many_arguments)]
pub(crate) fn read_time_optimal(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    cycle: f64,
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<TimeOptimalPath, CommandError> {
    let (rated, wide) = (limits.rated(drives), limits.rated_keeping(drives, limits.curve_kept()));
    let (limits, wide) = (&limits.with_margin(), wide.iter().collect::<Vec<&DriveParams>>());
    let drives: Vec<&DriveParams> = rated.iter().collect();
    let ((geo, _), _) = time_optimal_geometry(machine, &drives, limits, start, pieces, tolerance, slack)?;
    // The curves reach as far as the least share kept back goes; each place's speed ceiling lowers them (`Place::scale`).
    let curves: Arc<[MotorCurve]> = wide
        .iter()
        .enumerate()
        .map(|(m, drive)| MotorCurve::new(drive, limits.reserve, limits.braking(m), |w| limits.shaft_friction(m, w)))
        .collect();
    // A short piece among many that pass into one another needs few places of its own.
    let least = stretch_sizes(&geo).into_iter().flat_map(|n| vec![PLACES_LEAST.div_ceil(n).max(4); n]);
    let read = geo
        .iter()
        .zip(least)
        .map(|(piece, least)| piece_places(machine, &curves, limits, piece, least, cycle))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(TimeOptimalPath { geo, read })
}

impl TimeOptimalPath {
    /// Its timing under `budgets` (`PlanLimits::cycle`; none where nothing binds).
    pub(crate) fn timed(
        &self,
        axes: &[AxisInfo],
        budgets: &[[f64; 2]],
        cycle: f64,
    ) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
        // The parabola's top (`Place::budget`), one for the path: 3 / 8 of L times the acceleration that the budgets give
        // at a standstill to the mean over the path of the inertia (what that acceleration is one over).
        let slow =
            |place: &Place| budgets.iter().zip(&place.rows).map(|([b, _], row)| row[0].abs() / b).fold(0.0, f64::max);
        let mean = |places: &[Place]| places.iter().map(slow).sum::<f64>() / places.len() as f64;
        let lengths = || self.geo.iter().map(Geo::length);
        let whole: f64 = lengths().sum();
        let inertia: f64 = self.read.iter().zip(lengths()).map(|((places, ..), l)| l * mean(places)).sum();
        let peak = whole * (0.375 / inertia).sqrt();
        let mut read: Vec<(Vec<Place>, f64, f64)> = self.read.clone();
        if !budgets.is_empty() {
            for place in read.iter_mut().flat_map(|(places, ..)| places) {
                place.budget = budgets.iter().map(|b| b[0]).collect();
                place.peak = peak;
                let caps = budgets.iter().zip(&place.turn).map(|([_, w], turn)| w / turn.abs());
                place.top = caps.fold(place.top.min(peak), f64::min);
                place.lower_top();
            }
            // Held at a top speed below the parabola's (`Place::budget`), the least loss falls to that one alike.
            let tops = read.iter().flat_map(|(places, ..)| places).map(|p| p.top).filter(|top| top.is_finite());
            let fastest = tops.fold(0.0, f64::max);
            read.iter_mut().flat_map(|(places, ..)| places).for_each(|p| p.peak = p.peak.min(fastest));
        }
        let limits = |i: usize| {
            let (places, spacing, jerk) = &read[i];
            piece_limits_of(places.clone(), *spacing, *jerk)
        };
        timed_by_motors(axes, &self.geo, limits, cycle, |of, joints| {
            let length = self.geo[of.clone()].iter().map(Geo::length).sum();
            chain_timed(|share| chain_limits(&read[of.clone()], joints, cycle, share), length, cycle)
        })
    }
}

/// The same path as `plan` times, transition curves included, their lengths for the speeds the motors allow, with
/// the deviation and the motors' limits per piece; refused where a piece has no torque left beyond holding the tool
/// or turns no motor, or where the belt holding the tool there is already beyond its tension limits.
fn time_optimal_geometry(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<((Vec<Geo>, f64), Vec<[f64; 3]>), CommandError> {
    let (plan, piece_limits) = (limits, motor_limits(machine, drives, limits, limits.tension));
    // A rounded corner is run by its places, quicker than at its tightest one with the axes' limits shared out (`curved`):
    // sqrt(1 / 0.8) on the acceleration, cbrt(0.6 / 0.4) on the jerk.
    let shaping = |piece: &Geo, cap: f64| {
        let [v, a, j] = piece_limits(piece, cap);
        [if matches!(piece, Geo::Spline { .. }) { 1.12 * v } else { v }, a, j]
    };
    let path = geometry(machine.axes(), start, pieces, tolerance, &shaping, slack)?;
    let mut limited = Vec::new();
    let usable = |limits: &[f64; 3]| limits.iter().all(|l| l.is_finite() && *l > 0.0);
    for piece in &path.0 {
        let limits = piece_limits(piece, f64::INFINITY);
        if !usable(&limits) {
            // Said by what is short: the torque, or the belt alone.
            let torque_alone = usable(&motor_limits(machine, drives, plan, [f64::NEG_INFINITY, f64::INFINITY, 1.0])(
                piece,
                f64::INFINITY,
            ));
            return Err(CommandError { key: if torque_alone { "error-path-tension" } else { "error-path-torque" } });
        }
        limited.push(limits);
    }
    Ok((path, limited))
}

/// `deviation` for the path `plan_time_optimal` plans: its transition curves are as long as the speeds the
/// motors allow need them to be, not the speeds of the axis limits. Refused as that plan is.
pub fn deviation_time_optimal(
    machine: &dyn Machine,
    drives: &[&DriveParams],
    limits: &PlanLimits,
    start: &[f64],
    pieces: &[Piece],
    tolerance: impl Into<Tolerance>,
    slack: f64,
) -> Result<f64, CommandError> {
    let (rated, limits) = (limits.rated(drives), &limits.with_margin());
    let drives: Vec<&DriveParams> = rated.iter().collect();
    Ok(time_optimal_geometry(machine, &drives, limits, start, pieces, tolerance, slack)?.0.1)
}

/// The speed, acceleration and jerk limits along a piece that `plan_time_optimal` uses: speed and acceleration
/// from the motors and the belt's tension limits, jerk from the axes; at speeds up to a cap, at which the motors give more
/// torque than at a higher one.
fn motor_limits<'a>(
    machine: &'a dyn Machine,
    drives: &'a [&'a DriveParams],
    plan: &'a PlanLimits,
    [lowest, highest, share]: [f64; 3],
) -> impl Fn(&Geo, f64) -> [f64; 3] + 'a {
    let reserve = plan.reserve;
    let axes = machine.axes();
    let [_, _, jerk] = axis_bounds(axes);
    let h = 1e-3;
    // Each motor's torque at the speed it turns at, along its whole curve (`MotorCurve`; level up to the rated speed),
    // less the shaft's friction there (at the rated speed below it).
    let torque = move |m: usize, speed: f64| {
        let speed = speed.max(drives[m].rated_speed);
        reserve * motor_torque(drives[m], speed) - plan.shaft_friction(m, speed)
    };
    move |piece, cap| {
        let per_motor = |f: &dyn Fn(&mut [f64])| {
            let mut out = vec![0.0; machine.motors().len()];
            f(&mut out);
            out
        };
        // Per place and motor: the acceleration row with the torque that holds the tool, and how fast the motor turns
        // per unit of speed along the path (`fast` its most over the piece); `vel` and `fixed` do not depend on the speed.
        let (mut vel, mut fixed, mut rows) = (Vec::new(), Vec::new(), Vec::new());
        let mut fast = vec![0.0f64; machine.motors().len()];
        for i in 0..=8 {
            let pose = &piece.at(piece.length() * i as f64 / 8.0)[0];
            let unit = |axis: usize, size: f64| -> Vec<f64> {
                (0..axes.len()).map(|k| if k == axis { size } else { 0.0 }).collect()
            };
            let hold = per_motor(&|out| machine.feedforward_torque(pose, &unit(0, 0.0), out));
            // Per axis and motor: the torque for an acceleration of 1 m/s^2, and the angle per metre.
            let per_acc: Vec<Vec<f64>> = (0..axes.len())
                .map(|a| per_motor(&|out| machine.feedforward_torque(pose, &unit(a, 1.0), out)))
                .collect();
            let angle = |a: usize, sign: f64| {
                per_motor(&|out| {
                    machine.inverse(&pose.iter().zip(unit(a, sign * h)).map(|(p, d)| p + d).collect::<Vec<_>>(), out)
                })
            };
            let turn: Vec<Vec<f64>> = (0..axes.len())
                .map(|a| {
                    angle(a, 1.0)
                        .iter()
                        .zip(angle(a, -1.0))
                        .map(|(ahead, behind)| (ahead - behind) / (2.0 * h))
                        .collect()
                })
                .collect();
            let dir = &piece.at(piece.length() * i as f64 / 8.0)[1];
            for m in 0..hold.len() {
                vel.push((turn.iter().map(|per_axis| per_axis[m]).collect(), drives[m].max_speed));
                let more = plan.attached.get(m).copied().unwrap_or(0.0);
                rows.push((
                    per_acc
                        .iter()
                        .zip(&turn)
                        .map(|(per_axis, turn)| per_axis[m] - hold[m] + more * turn[m])
                        .collect::<Vec<f64>>(),
                    hold[m].abs(),
                    m,
                ));
                fast[m] = fast[m].max(turn.iter().zip(dir).map(|(per_axis, d)| per_axis[m] * d).sum::<f64>().abs());
            }
            if lowest.is_finite() || highest.is_finite() {
                let tensions = |acc: &[f64]| {
                    let mut out = Vec::new();
                    machine.rigid_tensions(pose, acc, &mut out);
                    out
                };
                let still = tensions(&unit(0, 0.0));
                let per_acc: Vec<Vec<f64>> = (0..axes.len()).map(|a| tensions(&unit(a, 1.0))).collect();
                for (k, c) in still.iter().enumerate() {
                    fixed.push((
                        per_acc.iter().map(|per_axis| per_axis[k] - c).collect(),
                        share * (highest - c).min(c - lowest),
                    ));
                }
            }
        }
        // The limits for a plan that runs the piece at the speed `v`: the torque of each motor at the speed it then turns at.
        let at_speed = |v: f64| {
            let acc = rows
                .iter()
                .map(|(row, hold, m)| (row.clone(), torque(*m, fast[*m] * v) - hold))
                .chain(fixed.iter().cloned())
                .collect();
            limits(piece, &[vel.clone(), acc, jerk.clone()])
        };
        // The speed the piece is run at is the one its own limit allows at that speed (the torque falls with the speed, so
        // the limit does not rise): between 0, where the torque is the most, and that limit, the fixed point by halving.
        let top = at_speed(0.0);
        let most = top[0].min(cap);
        if !most.is_finite() || most <= 0.0 || at_speed(most)[0] >= most * (1.0 - 1e-12) {
            let [_, a, j] = if cap < top[0] { at_speed(cap) } else { top };
            return [most, a, j];
        }
        let (mut low, mut high) = (0.0, most);
        for _ in 0..40 {
            let mid = 0.5 * (low + high);
            if at_speed(mid)[0] >= mid { low = mid } else { high = mid }
        }
        // Where the limit steps down at the fixed point (a step in a curve), the speed is held below that step.
        let mut out = at_speed(low);
        out[0] = out[0].min(high);
        out
    }
}
/// A motor's friction against the guides it drives at the speed w along the path,
/// f(w) = c + sum level exp(-(w / speed)^2) + b w, a [level, speed] per guide (`Machine::rigid_friction`,
/// `rigid_friction_rise`), and the speeds of its interior extremes, f'(w) = b - sum 2 level w / speed^2 exp(-(w / speed)^2) = 0.
#[derive(Clone, Debug, Default)]
pub(super) struct Friction {
    c: f64,
    b: f64,
    rises: Vec<[f64; 2]>,
    turns: Vec<f64>,
}

impl Friction {
    /// The stationary speeds by bisection of every change of sign of f' on a grid 2 % apart from a thousandth of the
    /// least Stribeck speed to 6 times the largest (and from 0, where f' = b). Beyond that the rises' slopes are below
    /// e^-36 of theirs: f' is b there. Between grid points f' changes its sign at most once unless two extremes lie
    /// within 2 % of a speed, where f differs between them by a part in 10^5 of the rise.
    pub(super) fn new(c: f64, b: f64, rises: Vec<[f64; 2]>) -> Self {
        let rises: Vec<[f64; 2]> = rises.into_iter().filter(|[level, speed]| *level != 0.0 && *speed > 0.0).collect();
        let slope = |w: f64| {
            b - rises
                .iter()
                .map(|[level, speed]| 2.0 * level * w / (speed * speed) * (-(w / speed).powi(2)).exp())
                .sum::<f64>()
        };
        let (least, most) = rises.iter().fold((f64::INFINITY, 0.0f64), |(lo, hi), r| (lo.min(r[1]), hi.max(r[1])));
        let mut grid = vec![0.0];
        let mut w = 1e-3 * least;
        while w < 6.0 * most {
            grid.push(w);
            w *= 1.02;
        }
        grid.push(6.0 * most);
        let mut turns = Vec::new();
        for pair in grid.windows(2).filter(|_| !rises.is_empty()) {
            let (mut lo, mut hi) = (pair[0], pair[1]);
            let (at_lo, at_hi) = (slope(lo), slope(hi));
            if at_hi == 0.0 {
                turns.push(hi);
            } else if at_lo * at_hi < 0.0 {
                for _ in 0..100 {
                    let mid = 0.5 * (lo + hi);
                    if (slope(mid) > 0.0) == (at_lo > 0.0) { lo = mid } else { hi = mid }
                }
                turns.push(0.5 * (lo + hi));
            }
        }
        Self { c, b, rises, turns }
    }

    fn at(&self, w: f64) -> f64 {
        self.c + self.b * w + self.rises.iter().map(|[level, speed]| level * (-(w / speed).powi(2)).exp()).sum::<f64>()
    }

    /// The least and the most of f over the speeds from 0 to `v`, and of 0 (the torque it gives at a standstill): at the
    /// ends or at a stationary speed below v.
    pub(super) fn range(&self, v: f64) -> (f64, f64) {
        let inner = self.turns.iter().copied().filter(|&w| w < v);
        [0.0, v].into_iter().chain(inner).map(|w| self.at(w)).fold((0.0, 0.0), |(lo, hi), f| (lo.min(f), hi.max(f)))
    }
}

#[cfg(test)]
mod friction_range_tests {
    use super::Friction;

    fn range([c, b, level, speed]: [f64; 4], v: f64) -> (f64, f64) {
        Friction::new(c, b, vec![[level, speed]]).range(v)
    }

    /// Without a rise [c, b] give the ends and 0: c = 1, b = -2 at v = 0.3: f runs from 1 to 0.4, with 0 below: (0, 1).
    /// With a rise 0.5 over speed 0.1 and b = 0: the friction at a standstill is 1.5 and falls to 1 + 0.5 e^-9 at 0.3.
    /// With level 1, speed 1, b = 0.5 the friction first rises (f' = b > 0 at 0) to a maximum where t e^(-t^2) = 0.25, the
    /// smaller root t = 0.2685 (found by Newton below), which beats the standstill value: f = 0 + e^(-t^2) + 0.5 t.
    #[test]
    fn the_friction_range_has_its_ends_and_its_interior_extremes() {
        assert_eq!(range([1.0, -2.0, 0.0, 1.0], 0.3), (0.0, 1.0));
        let (least, most) = range([1.0, 0.0, 0.5, 0.1], 0.3);
        assert!((most - 1.5).abs() < 1e-12 && least == 0.0, "{least} {most}");
        let mut t: f64 = 0.27;
        for _ in 0..20 {
            let (g, dg) = (t * (-t * t).exp() - 0.25, (1.0 - 2.0 * t * t) * (-t * t).exp());
            t -= g / dg;
        }
        let top = (-t * t).exp() + 0.5 * t;
        assert!(top > 1.0 && (t - 0.2685).abs() < 1e-3, "{t} {top}");
        // (At v = 2 the end, e^-4 + 1, is below that maximum; the second root, t = 1.28, is a minimum.)
        let (_, most) = range([0.0, 0.5, 1.0, 1.0], 2.0);
        assert!((most - top).abs() < 1e-9, "{most} against {top}");
        // Not reached below the speed: v = 0.1 stops before t = 0.2685.
        let (_, most) = range([0.0, 0.5, 1.0, 1.0], 0.1);
        assert!((most - (1.0_f64.max((-0.01_f64).exp() + 0.05))).abs() < 1e-12, "{most}");
    }

    /// Two guides on one motor with Stribeck speeds 10 apart and rises of opposite sign (a motor driving two axes that
    /// turn against each other): c = 0.2, b = 0.3, rises 1 over 0.01 and -0.6 over 0.1. Against the extremes of f sampled
    /// at a million speeds up to v = 0.5 (each within its sampling step's |f'| dw < 1e-9 of the true one).
    #[test]
    fn two_rises_have_the_extremes_of_their_sum() {
        let friction = Friction::new(0.2, 0.3, vec![[1.0, 0.01], [-0.6, 0.1]]);
        let v = 0.5;
        let samples = 1_000_000;
        let (mut lo, mut hi) = (0.0f64, f64::NEG_INFINITY);
        for k in 0..=samples {
            let f = friction.at(v * k as f64 / samples as f64);
            (lo, hi) = (lo.min(f), hi.max(f));
        }
        let (least, most) = friction.range(v);
        assert!((least - lo).abs() < 1e-9 && (most - hi).abs() < 1e-9, "({least}, {most}) against ({lo}, {hi})");
        // The minimum lies inside, below both ends.
        assert!(friction.turns.iter().any(|&w| friction.at(w) < friction.at(v).min(friction.at(0.0)) - 1e-3), "{lo}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The share kept back of the speed ratings is the one of the place's own pose (`PlanLimits::kept_at`), not the
    /// start's. On the `Table` the motors' inertia is J = 1e-4 kg m^2 (0.01 N m per m/s^2 over 100 rad per m, twice),
    /// their peak torque 3.8 N m, so a = 3.8 / 1e-4 = 38000 rad/s^2; the loops' precontrol is full (the loop's own share
    /// is the least, 0.01), the jerk limit far quicker than the trains' swing, so each adds the swing after a step of a:
    /// s a / (w sqrt(1 - s)) with s = 0.5, w = 2 pi f, over the top speed 400 rad/s. A train of 30 Hz on the left and
    /// 60 Hz on the right: 142.56 rad/s, 0.3564 and so 0.3664 kept back on the left; 71.28 rad/s, 0.1782 and 0.1882 on
    /// the right (with the start pose's share, taken at x = 0.1 on the right, the left would keep 0.1882 back).
    #[test]
    fn the_share_kept_back_is_taken_at_the_place_not_the_start() {
        let axis =
            |id| AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 10.0, max_acc: 1e4, max_jerk: 1e12 };
        let motor = |id| sim_core::MotorInfo { id, key: "" };
        let table = Table { axes: [axis("x"), axis("y")], motors: [motor("a"), motor("b")], train_hz: [30.0, 60.0] };
        let mut plan = PlanLimits::new(1.0, [0.0; 3]);
        plan.loops = vec![LoopKeep { ki: 100.0, torque_ff: 1.0, peak_torque: 3.8, max_speed: 400.0 }; 2];
        let by_hand = |hz: f64| {
            let w = std::f64::consts::TAU * hz;
            SPEED_KEPT + 0.5 * 38000.0 / (w * 0.5_f64.sqrt()) / 400.0
        };
        for (x, hz) in [(-0.1, 30.0), (0.1, 60.0)] {
            let kept = plan.kept_at(&table, &[x, 0.0]);
            assert!((kept / by_hand(hz) - 1.0).abs() < 1e-4, "x = {x}: {kept} against {} by hand", by_hand(hz));
        }
        assert!((by_hand(30.0) - 0.3664).abs() < 1e-4 && (by_hand(60.0) - 0.1882).abs() < 1e-4);
    }

    /// The transition curves are sized with the motors' torque at the speed the piece runs at (`motor_limits`). On the
    /// `Table` a half circle of r = 0.05 m from the bottom, ccw, turns each motor at up to 100 v; the arc's speed is
    /// sqrt(0.8 a r) (`curved`) with a = T(100 v) / 0.01 for the motor's torque T, 3.8 N m up to 314 rad/s and falling
    /// to 0 at 420 (the test drive). With the whole torque that is sqrt(0.8 * 0.05 * 380) = 3.899 m/s, 390 rad/s, on the
    /// falling part: there 106 v^2 = 15.2 (420 - 100 v), v = 3.3958 m/s (340 rad/s). Without the fall (no-load speed
    /// far up) it is 3.899.
    #[test]
    fn the_transition_speed_takes_the_motors_torque_at_the_speed_it_runs_at() {
        let axis =
            |id| AxisInfo { id, key: "", unit: "m", min: -1.0, max: 1.0, max_vel: 10.0, max_acc: 1e4, max_jerk: 1e12 };
        let motor = |id| sim_core::MotorInfo { id, key: "" };
        let table = Table { axes: [axis("x"), axis("y")], motors: [motor("a"), motor("b")], train_hz: [0.0, 0.0] };
        let r = 0.05;
        let arc = Geo::Arc {
            centre: [0.0, 0.0],
            radius: r,
            from_angle: -std::f64::consts::FRAC_PI_2,
            turn: 1.0,
            length: std::f64::consts::PI * r,
        };
        let plan = PlanLimits::new(1.0, [0.0; 3]);
        let speed = |drive: &DriveParams| {
            let drives = [drive, drive];
            motor_limits(&table, &drives, &plan, [f64::NEG_INFINITY, f64::INFINITY, 1.0])(&arc, f64::INFINITY)[0]
        };
        let falling = crate::drive::tests::params();
        let hand = (-1520.0 + (1520.0_f64.powi(2) + 4.0 * 106.0 * 6384.0).sqrt()) / 212.0;
        assert!((speed(&falling) - hand).abs() < 1e-9, "{} against {hand} m/s", speed(&falling));
        let level = DriveParams { rated_speed: 1e4, no_load_speed: 2e4, max_speed: 1e4, ..falling.clone() };
        assert!((speed(&level) - 15.2_f64.sqrt()).abs() < 1e-9, "{} m/s", speed(&level));
    }

    /// A motor behind a gearbox of efficiency 0.9 (the one-axis belt drive: its rotor 0.0075 N m per m/s^2, the load's 0.017 N m per
    /// m/s^2) with 0.4 N m to give either way: accelerating the load it gives 0.0075 + 0.017 / 0.9 = 0.026389 N m per
    /// m/s^2, so 0.4 / 0.026389 = 15.158 m/s^2; braking it the load drives the motor and it gives 0.0075 + 0.017 * 0.9 =
    /// 0.0228 N m per m/s^2 (negative), so 0.4 / 0.0228 = 17.544 m/s^2 (15.158 when braking took 1 / eta as well). The
    /// same with the motor turning backwards along the path (its row negative). Where the rotor's inertia outweighs the
    /// load (rotor 0.03 N m per m/s^2, the load pushing on with 0.4 N m): accelerating, the load's torque 0.017 a - 0.4 is
    /// below zero up to 23.5 m/s^2, so the load drives the motor and it gives 0.03 a + 0.9 (0.017 a - 0.4) = 0.0453 a - 0.36
    /// <= 0.4: 16.777 m/s^2. The 1 / eta form alone allowed 17.27 m/s^2, where the motor gives 0.4227 N m.
    #[test]
    fn a_motor_that_brakes_through_a_lossy_gearbox_gives_eta_and_not_one_over_eta_of_the_loads_torque() {
        let place = |sign: f64, rotor: f64, push: f64| Place {
            rows: vec![[sign * (rotor + 0.017 / 0.9), 0.0, -sign * push / 0.9, -0.4, 0.4]],
            low: vec![[sign * (rotor + 0.017 * 0.9), 0.0, -sign * push * 0.9]],
            turn: vec![sign],
            curves: Arc::from([MotorCurve { step: 1.0, motoring: vec![0.4; 2], braking: vec![0.4; 2], power: 1e9 }]),
            guide: Vec::new(),
            speed: Vec::new(),
            bends: Vec::new(),
            top: 1.0,
            scale: 1.0,
            budget: Vec::new(),
            peak: f64::INFINITY,
        };
        for sign in [1.0, -1.0] {
            let (up, down) = (place(sign, 0.0075, 0.0).most(1.0, 1.0), place(sign, 0.0075, 0.0).most(1.0, -1.0));
            assert!((up - 15.158).abs() < 1e-3 && (down - 17.544).abs() < 1e-3, "{sign}: {up} and {down} m/s^2");
        }
        let up = place(1.0, 0.03, 0.4).most(1.0, 1.0);
        assert!((up - 0.76 / 0.0453).abs() < 1e-9, "{up} m/s^2");
    }

    /// The share of the speed the plan keeps back (`speed_kept_of`): a loop with J = 0.01 kg m^2 and ki = 100 N m/rad has
    /// w_n = sqrt(ki / J) = 100 rad/s; a ramp of 1000 rad/s^2 with half of its torque from the precontrol leaves a peak
    /// error of 0.5 * 1000 / 100 = 5 rad/s, 0.025 of a top speed of 200 rad/s. With all of it from the precontrol 0 is
    /// left, so the fixed share (0.01) stays; the most is 0.5.
    #[test]
    fn the_speed_kept_back_follows_the_velocity_loop() {
        assert!((speed_kept_of(100.0, 0.01, 0.5, 1000.0, 200.0, 0.0) - 0.025).abs() < 1e-12);
        assert_eq!(speed_kept_of(100.0, 0.01, 1.0, 1000.0, 200.0, 0.0), SPEED_KEPT);
        assert_eq!(speed_kept_of(100.0, 0.01, 0.0, 1e6, 200.0, 0.0), SPEED_KEPT_MOST);
        assert_eq!(PlanLimits::new(0.8, [0.0; 3]).speed_kept, SPEED_KEPT);
        // An elastic train's 4 rad/s on top: 0.01 + 4 / 200 = 0.03.
        assert!((speed_kept_of(100.0, 0.01, 1.0, 1000.0, 200.0, 4.0) - 0.03).abs() < 1e-12);
    }

    /// The speed an elastic train adds (`train_speed`), by hand: rotor side J_m = 1e-4, load J_L = 3e-4 kg m^2 and
    /// k = 30 N m/rad give w^2 = k / J_L = 1e5 1/s^2 (50.33 Hz) and s = 0.75, so a jerk of 1e6 rad/s^3 puts the motor
    /// 0.75 * 1e6 / 1e5 = 7.5 rad/s ahead. Integrated (the motor's torque the rigid (J_m + J_L) a(t), a going 0 -> 1e5
    /// rad/s^2 at that jerk over 0.1 s, five swings, held, back to 0): the motor leads the common speed by 7.5 rad/s on
    /// average over the ramp's jerk phase, and by at most twice that in it. (Undamped, the swings of the ramp's two jerk
    /// phases add: 17.8 rad/s after the second; the velocity loop damps them.)
    #[test]
    fn an_elastic_train_puts_the_motor_ahead_by_the_hand_calculated_speed() {
        let train = sim_core::Train::of(30.0, 1e-4, 4e-4).unwrap();
        assert!(
            (train.load_share - 0.75).abs() < 1e-12 && (train.hz - 1e5f64.sqrt() / std::f64::consts::TAU).abs() < 1e-9,
            "{train:?}"
        );
        assert!((train_speed(train, 1e6, 1e5) - 7.5).abs() < 1e-9);
        let (jm, jl, k, jerk, top) = (1e-4, 3e-4, 30.0, 1e6, 1e5);
        let rise = top / jerk;
        let acc = |t: f64| {
            if t < rise {
                jerk * t
            } else if t < 3.0 * rise {
                top
            } else {
                (top - jerk * (t - 3.0 * rise)).max(0.0)
            }
        };
        let (mut th, mut w, mut thl, mut wl, dt) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 1e-6);
        let (mut lead_sum, mut most, mut samples) = (0.0, 0f64, 0.0);
        let mut t = 0.0;
        while t < 6.0 * rise {
            let twist = th - thl;
            let torque = (jm + jl) * acc(t);
            let (am, al) = ((torque - k * twist) / jm, k * twist / jl);
            (w, wl) = (w + am * dt, wl + al * dt);
            (th, thl) = (th + w * dt, thl + wl * dt);
            t += dt;
            let lead = w - (jm * w + jl * wl) / (jm + jl);
            if t < rise {
                (lead_sum, samples, most) = (lead_sum + lead, samples + 1.0, most.max(lead.abs()));
            }
        }
        let mean = lead_sum / samples;
        assert!((mean - 7.5).abs() < 0.1 * 7.5 && most <= 2.0 * 7.5 * 1.01, "mean {mean}, most {most}");
    }

    /// A jerk limit far quicker than the train's swing (`train_speed`), by hand: the train above (w^2 = 1e5 1/s^2,
    /// s = 0.75) swings at W = sqrt(30 (1e4 + 1e4 / 3)) = sqrt(4e5) = 632.5 rad/s, so a step of 1e3 rad/s^2 puts the motor
    /// at most 0.75 * 1e3 * 632.5 / 1e5 = 4.743 rad/s ahead, not the 0.75 * 1e9 / 1e5 = 7500 rad/s a jerk of 1e9 rad/s^3
    /// would say. Integrated (the step held for 20 ms, two swings): the lead peaks at that.
    #[test]
    fn an_elastic_train_after_a_step_of_acceleration_leads_by_the_swing() {
        let train = sim_core::Train::of(30.0, 1e-4, 4e-4).unwrap();
        let by_hand = 0.75 * 1e3 * 4e5f64.sqrt() / 1e5;
        assert!((by_hand - 4.743).abs() < 1e-3 && (train_speed(train, 1e9, 1e3) - by_hand).abs() < 1e-9);
        let (jm, jl, k, step) = (1e-4, 3e-4, 30.0, 1e3);
        let (mut th, mut w, mut thl, mut wl, dt) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 1e-7);
        let mut most = 0f64;
        for _ in 0..200_000 {
            let twist = th - thl;
            let (am, al) = (((jm + jl) * step - k * twist) / jm, k * twist / jl);
            (w, wl) = (w + am * dt, wl + al * dt);
            (th, thl) = (th + w * dt, thl + wl * dt);
            most = most.max(w - (jm * w + jl * wl) / (jm + jl));
        }
        assert!((most - by_hand).abs() < 1e-3 * by_hand, "{most}");
    }
}
