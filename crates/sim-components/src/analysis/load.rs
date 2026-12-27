//! What one pass of a cycle loads the machine with: per motor, guide and belt, and its energy budget.

use super::*;
use sim_core::{RatingCheck, ThermalPart};

/// The load on one motor over one pass of the cycle.
#[derive(Debug, Clone, Default)]
pub struct MotorLoad {
    /// The motor's id, whose own values (`catalog::motor_config`) its verdicts are judged with; "" for the shared ones.
    pub id: String,
    pub peak_torque: f64,
    pub rms_torque: f64,
    /// The torque gearbox makers size a gearbox's continuous rating with: the cube root of the mean of the
    /// torque cubed, weighted with the speed, so that a turn under load counts and standing still does not.
    pub cubic_mean_torque: f64,
    pub peak_speed: f64,
    /// Highest ratio of the torque the velocity loop asks for to the torque the drive has available at
    /// that speed. Above 1 the cycle asks for more than the torque-speed curve gives.
    pub utilisation: f64,
    /// The moment of that ratio: the torque asked for and the torque there was, N m.
    pub hardest: [f64; 2],
    /// RMS torque over the torque the motor can give continuously. Above 1 the motor overheats on this cycle.
    pub thermal_utilisation: f64,
    pub rms_current: f64,
    /// Highest |current| over the pass, A: against the drive's maximum output current. With the drive's limit
    /// simulated (effects.drive_current_limit) the current the velocity loop's torque asks for (`Drive::torque_demand`)
    /// where that is higher: a drive held at its limit delivers no more, and the check would never see the cycle beyond
    /// it ("motor-peak" judges the demand for the same reason).
    pub peak_current: f64,
    /// Temperature rise the winding settles at when the cycle repeats for long.
    pub winding_rise: f64,
    /// RMS of the current that heats the winding (Drive::thermal_current): the phase current's, an induction motor's
    /// with its rotor's copper loss.
    pub thermal_current: f64,
    /// An open-loop stepper's highest |load angle| over the pass, electrical rad (drive::Phases::load_angle): beyond pi / 2 it
    /// is past its pull-out angle, beyond pi it has lost steps. None for the other motors.
    pub load_angle: Option<f64>,
    /// With effects.iron_loss: the stator's mean iron loss over the pass, W (`DriveParams::iron_loss_at`; with two
    /// thermal nodes 1 / (1 - s) of the one node's, as `DriveParams::iron_loss_rated`); 0 without.
    pub iron_loss: f64,
    /// With effects.motor_thermal_nodes: the rise the stator and housing settle at, K, the winding's times the housing's
    /// share of the thermal resistance (`drive::ThermalNodes`); 0 without.
    pub housing_rise: f64,
    /// With effects.drive_overload: the highest the drive's thermal image reaches when the cycle repeats for long
    /// (`drive::Overload`, 1 at the rated current held), judged against its trip level ("drive-overload"); 0 without.
    pub drive_overload: f64,
    /// Electrical energy over the cycle: drawn from the DC link, and fed back into it while braking.
    pub energy_in: f64,
    pub energy_regenerated: f64,
    /// Highest power fed back, and the most energy fed back in one go: what the DC link capacitors or a
    /// braking resistor have to take.
    pub peak_regenerated_power: f64,
    pub largest_regeneration: f64,
    /// The cycle's electrical energy in stretches of one sign, J, in their order: positive for a braking event (one run of
    /// negative power) fed back, negative for the energy drawn between two, which empties the DC link's capacitors first.
    /// What the resistor takes above the link's room (`resistor_excess`), where the link is not simulated. For a load
    /// built by hand: a run keeps its account online instead (`dc_link_account`) and leaves this empty.
    pub regeneration_events: Vec<f64>,
    /// A run's running account of these stretches for the motor's DC link room (`LinkAccount`), where its config gives
    /// the capacitance and the braking threshold; judged instead of `regeneration_events` where the room is the same.
    pub dc_link_account: Option<LinkAccount>,
    /// With the DC link simulated: the energy the braking resistor burned (over the cycle's duration its
    /// mean power), the most power it took and the highest DC link voltage. For a drive that tripped on
    /// overvoltage, the voltage it tripped at.
    pub resistor_energy: f64,
    pub peak_resistor_power: f64,
    pub peak_dc_link_voltage: f64,
    /// With the regenerative supply (effects.regenerative_supply): the energy fed back into the mains (what arrives
    /// there), and the line module's load: the energy through it either way (drawn into the DC link, and fed back as
    /// the DC link gives it) and its highest power either way.
    pub mains_energy: f64,
    pub line_module_energy: f64,
    pub peak_line_module_power: f64,
    /// With the DC link simulated: what the drive's bleeder took out of the DC link while disabled (`Drive::disabled_step`;
    /// each drive its own share of a shared link), J.
    pub discharge_energy: f64,
    /// The torque at the gearbox output, where the machine reports it (signal `gearbox.<motor>.output_torque`): its
    /// peak, and its cubic mean weighted with the speed. Not the motor torque times the ratio: the rotor's
    /// own acceleration does not pass through the gearbox, and its losses come off or on top.
    pub gearbox_torque: Option<(f64, f64)>,
    /// Mean of the motor's |speed| over the pass, rad/s: for the lives in hours.
    pub mean_speed: f64,
    /// The heat-equivalent speed of the motor over the pass, rad/s: (mean of |speed|^(5/3))^(3/5), the steady speed at
    /// which a gear's drag, M0 ∝ n^(2/3) (Palmgren, docs/model-reference.md), makes the same heat. At least
    /// `mean_speed`. For `gearbox-thermal-speed`.
    pub heat_speed: f64,
    /// Where the machine reports the gearbox output torque: its mean with the exponent 10/3, weighted with the
    /// speed, the equivalent torque of Siemens' life formula for the planet bearings (`gearbox_life_h`).
    pub gearbox_life_torque: Option<f64>,
    /// Where the machine reports the gearbox output torque: its peak in each band of `SPEED_BAND` rad/s of the motor's
    /// |speed| (band i from i to i + 1 times it), every step. For the belt's tooth load, whose rating falls with speed.
    pub gearbox_torque_by_speed: Vec<f64>,
    /// Where the machine reports the gearbox output torque: the gearing's load spectrum, the motor's |speed| in rad/s
    /// while the output torque was in each band (band i from `torque_band_floor(i)` to `torque_band_floor(i + 1)`),
    /// summed every step over the steps: what each band adds to `mean_speed`. For `gearbox_gearing_life_h`.
    pub gearbox_torque_spectrum: Vec<f64>,
    /// Where the machine reports the radial load on this motor's pulley shaft (`pulley.<motor>.radial_load`): its cubic
    /// mean weighted with the speed, the equivalent load P of the bearings' rating life (ISO 281), once per millisecond.
    pub radial_load_equivalent: Option<f64>,
    /// Where the machine reports that radial load: its highest over the pass, N, sampled as `CycleLoad::radial_load_peak`
    /// is. Judged per motor against that motor's `ratings.shaft_max_radial_load_n` ("gearbox-radial-load").
    pub radial_load_peak: Option<f64>,
    /// With effects.belt_wrap, where the machine gives its belt geometry (`Machine::belt_wraps`): the smallest angle by
    /// which the belt wrapped this motor's pulley over the pass, rad, once per millisecond. For the teeth in mesh.
    pub belt_wrap: Option<f64>,
    /// Peak and RMS of each part of the motor torque, in the order of `TORQUE_PARTS`, where the machine reports
    /// them (signals `motor.<id>.torque_<part>`). Looked at every step. The parts add up to the torque at every
    /// moment; their peaks and RMS values do not add up, as they come at different times.
    pub torque_parts: Option<[(f64, f64); 4]>,
    /// (speed, torque) once per millisecond, for plotting over the torque-speed curve.
    pub points: Vec<(f64, f64)>,
}

/// One line of an energy budget.
#[derive(Debug, Clone, PartialEq)]
pub struct BudgetRow {
    /// `copper.<motor>`, `emf.<motor>` (only with a back-EMF constant other than the torque constant), `resistor`, `mains`, `line_module`, a machine's loss signal (`power.<place>`), `windings`,
    /// `capacitors`, a machine's energy signal (`energy.<part>`) or `payload`.
    pub id: String,
    /// The label, as two translation keys like a signal's.
    pub owner_key: String,
    pub quantity_key: String,
    /// Energy over the measured pass, J: lost, or for a store what it holds more at the end than at the start.
    pub energy: f64,
}

/// Where the energy drawn from the supply over the measured pass went (see `analyse_cycle`).
#[derive(Debug, Clone, PartialEq)]
pub struct EnergyBudget {
    /// Impulses over precisely the interval used for energy accounting.
    pub impulse: Option<super::Impulse>,
    /// Energy from the supply. Without the DC link simulated, what the drives drew less what they fed back; with it,
    /// what the rectifier (or the line module) drew from the line into the DC link.
    pub supply: f64,
    pub rows: Vec<BudgetRow>,
    /// The work the motor torques did on the mechanics, integrated with the windings: where the electrical side hands
    /// over to the machine. Not a row: the machine's rows say where it went.
    pub shaft_work: f64,
}

impl EnergyBudget {
    /// Signed residuals against the same relative tolerances as the
    /// machine suite. A vanishing reference has no relative judgement.
    pub fn closure(&self) -> [(&'static str, f64, Option<f64>); 2] {
        let scale = self.supply.abs();
        let limit = |tol: f64| (scale > 0. && scale.is_finite()).then_some(scale * tol);
        [
            ("total", self.unaccounted(), limit(BUDGET_TOLERANCE)),
            ("electrical", self.electrical_unaccounted(), limit(ELECTRICAL_TOLERANCE)),
        ]
    }

    /// What the rows leave of the supply. Below `BUDGET_TOLERANCE` of the supply on every shipped machine and
    /// config (`the_energy_budget_closes_on_every_machine_and_config`).
    pub fn unaccounted(&self) -> f64 {
        self.supply - self.rows.iter().map(|r| r.energy).sum::<f64>()
    }

    /// The electrical side on its own: the supply less copper loss, braking resistor, bleeder discharge, mains and line module, the
    /// windings' and the capacitors' stored energy and the shaft work. Below `ELECTRICAL_TOLERANCE` of the supply on
    /// every machine and config with the back-EMF on, loss-free ones included; the rest of `unaccounted` is the
    /// machine's own balance.
    pub fn electrical_unaccounted(&self) -> f64 {
        let electrical = |id: &str| {
            id.starts_with("copper.")
                || id.starts_with("emf.")
                || matches!(id, "resistor" | "discharge" | "mains" | "line_module" | "windings" | "capacitors")
        };
        self.supply - self.shaft_work - self.rows.iter().filter(|r| electrical(&r.id)).map(|r| r.energy).sum::<f64>()
    }
}

/// How far an energy budget may be off, as a share of the supply. The electrical side closes to
/// `ELECTRICAL_TOLERANCE`, so what is left is the machine's own balance: its losses are taken at the end of each
/// step and summed times the step, the trapezoid rule but for the ends (see `testkit::loss_budget`); those that take hold at
/// once (`TAKES_HOLD`) at the end of each sub-step where the step was cut finer (`Sim::step_losses`).
pub const BUDGET_TOLERANCE: f64 = 1e-3;

/// The loss powers of a damper that takes hold at once, at a stop, where a lifted roller lands or a worn pin knocks: at the step's end they are
/// missed by up to a step of their height. The others are smooth, or are settled at the step's end alone, as the wind-up of
/// a slipping coupling is, and are taken there.
pub(super) const TAKES_HOLD: [&str; 3] = ["power.hard_stops", "power.follower_contact", "power.pin"];

/// How far the electrical side of an energy budget may be off (`EnergyBudget::electrical_unaccounted`), as a share
/// of the supply: the error of the fourth-order integration of the winding's energy over a base step.
pub const ELECTRICAL_TOLERANCE: f64 = 1e-6;

/// One guide's load over the cycle (`CycleLoad::guides`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GuideLoad {
    /// Its highest load, N.
    pub peak: f64,
    /// Its equivalent load: the cubic mean over the distance, N.
    pub equivalent: f64,
    /// The mean |speed| of its axis, m/s; `None` where the axis is not known.
    pub speed: Option<f64>,
}

#[derive(Debug, Clone, Default)]
pub struct CycleLoad {
    /// The time of a pass, s. Of a cycle that repeats only every few passes (`WarmStart::period`) the mean of them, and
    /// so is everything else that adds up over a pass (`CycleLoad::per_pass`).
    pub duration: f64,
    /// Lowest and highest tension of any belt section during the cycle, for machines that report
    /// belt tensions. A lowest tension of zero means a section went slack.
    pub belt_tension: Option<(f64, f64)>,
    /// Seconds any belt section spent without tension, where the machine counts them.
    pub belt_slack_time: Option<f64>,
    /// With effects.belt_tooth_jump: how often the belt's teeth jumped over a driven pulley during the cycle.
    pub belt_tooth_jumps: Option<f64>,
    /// With effects.belt_span_vibration: how close any free belt span's first sideways mode came to an excitation of
    /// the drive while the axes ran at a steady speed (the signal `belt.span_detuning`, sampled once per millisecond);
    /// 1 where they never did.
    pub belt_span_detuning: Option<f64>,
    /// The highest radial load a belt put on a pulley shaft, where the machine reports it.
    pub radial_load_peak: Option<f64>,
    /// The highest condition number of the kinematics' Jacobian during the cycle, where the machine reports it (the
    /// signal `kinematics.condition`, sampled once per millisecond): how near the tool came to a singularity.
    pub condition_peak: Option<f64>,
    /// Of the guide with the highest load, where the machine reports guide loads: its highest load and
    /// its cubic mean over the cycle, the equivalent load of the guide makers' life formula.
    pub guide_load: Option<(f64, f64)>,
    /// The mean |speed| of the axis of that guide over the cycle, m/s: the distance it runs per hour.
    pub guide_speed: Option<f64>,
    /// Every guide the machine reports, each with its own figures: `guide_life_km` and `guide_life_h` take the lowest
    /// life over them. `guide_load` and `guide_speed` above are those of the one that wears out first. A guide whose
    /// load stays 0 over the pass (the model puts none across it: an axis along the weight, no overhang, no motor
    /// pressing) is listed, but its load and life are not worked out: `guide_load` and the lives leave it out.
    pub guides: Vec<GuideLoad>,
    /// How far the tool was from the path its setpoint drew: the most and the RMS. And the most it was
    /// from where the setpoint was at the same moment, which also counts lagging behind along the path. Of the
    /// axes in m alone (its place); the axes in rad (its turn, an arm's orientation, a turning table) have their own
    /// figures below, in rad, so that metres and radians are never added.
    pub path_error_peak: f64,
    pub path_error_rms: f64,
    pub tracking_error_peak: f64,
    /// The most the tool was from its target in the second half of a dwell: by then it should have settled,
    /// because that is when the gripper acts. Of the axes in m.
    pub dwell_error_peak: f64,
    /// The same four of the axes in rad, rad: 0 on a machine without one.
    /// The torque each motor holds without the balancers (`effects.balancer`), N m, the highest over the corners of the
    /// strokes: what its brake has to hold when one fails. Empty without them.
    pub held_alone: Vec<f64>,
    /// The torque gravity asks of each motor at rest, N m, at the worst pose found (`torque_at_rest`), with the payload: what
    /// its holding brake has to hold.
    pub held: Vec<f64>,
    /// Per shaft attachment with `damage` its motor, how fast it wears (m/h) and its damage index grows (1/h) over the
    /// measured pass, and the limits of the wear (m) and the index over the required life.
    pub worn: Vec<crate::coupling::Worn>,
    /// Per tool axis in metres what may run into an end stop: the mass it moves (kg, the motors' rotors with it), its
    /// highest speed (m/s) and the most its drives push it with (N).
    pub impacts: Vec<[f64; 3]>,
    pub path_angle_error_peak: f64,
    pub path_angle_error_rms: f64,
    pub tracking_angle_error_peak: f64,
    pub dwell_angle_error_peak: f64,
    /// The machine has no axis in m (`[0]`), in rad (`[1]`): the four errors of that kind were not measured, and
    /// "settling" and "tracking" (or their "-angle" twins) are not judged (`marks::not_judged` lists them).
    pub unmeasured: [bool; 2],
    /// No sample of the pass fell in the second half of a dwell (a cycle without dwells, or one on a conveyor, whose
    /// grips follow the belt): the dwell errors are 0 without being measured, and "settling" is not judged.
    pub undwelt: bool,
    /// Where `profile.time_optimal_cycle_limits` slowed a time-optimal cycle: how long it takes as fast as the motors
    /// allow at each point of its path, s (`Controller::unslowed`, a config's path: `Sim::unslowed_path`); `None` for a
    /// cycle that is not slowed.
    pub unslowed: Option<f64>,
    /// The setpoint stood still the whole pass: the tracking errors are those of a tool at rest, and "tracking" is not
    /// judged.
    pub unmoved: bool,
    /// The tool's distance to the path every millisecond of the measured pass, of which `path_error_peak` is the most:
    /// [time from the pass's start in s, place in m, turn in rad], for the error views (`charts::tool_error`).
    pub path_error_series: Vec<[f64; 3]>,
    /// A drive tripped on DC link overvoltage, or a drive's monitoring tripped (effects.drive_monitoring), and took all
    /// drives off: the run ended there, and the figures are those up to the trip and the stop.
    pub tripped: bool,
    /// The injected faults and what the drives' monitoring made of them (`Sim::fault_report`); empty without faults.
    pub faults: Vec<crate::inject::FaultLine>,
    pub motors: Vec<MotorLoad>,
    /// Where the energy drawn from the supply went, for a machine that reports its losses. `None` also where the
    /// effect views were not asked for (`analyse_cycle_with`).
    pub budget: Option<EnergyBudget>,
    /// With effects.part_heating, each part that warms with its loss (`Sim::heated`) and the rise it settles at when
    /// the cycle repeats for long: its thermal resistance times its mean loss over the measured pass. Empty without.
    pub part_rises: Vec<(ThermalPart, f64)>,
    /// The machine's own rating checks (`Machine::rating_checks`) and what the pass reached in each: the highest
    /// |signal|, or for a life check the life in hours, 1 / the mean damage rate (infinite where nothing wore), of a
    /// check with a `pair` the two halves' lives combined (`paired_life`).
    pub checks: Vec<(RatingCheck, f64)>,
    /// What the parts of `[strength]` were judged by, each on its own (`strength::Watch`).
    pub strength: Vec<crate::strength::Judged>,
    /// Where the config has obstacles: the least clearance to them over the whole run, the way to the cycle and its
    /// first pass included (`Sim::least_clearance`), m; and the run's first contact with one.
    pub clearance: Option<f64>,
    pub contact: Option<crate::Contact>,
    /// With `[space]`: the least distance from the machine to the walls of the room it is given over the cycle
    /// (`space::margin`, every 10 ms), m; negative where it sticks out.
    pub space_margin: Option<f64>,
    /// What each segment that presses or drives to a stop came to on the measured pass (`press`), and the phase margin
    /// of the force control, degrees.
    pub pressed: Vec<crate::press::Pressed>,
    pub press_margin: Option<f64>,
    /// Where the machine has two parts not joined at its start pose: the least clearance between such parts over the
    /// whole run, as `clearance` (`Sim::own_parts`), m.
    pub own_clearance: Option<f64>,
    /// The highest braking power of all drives at once, W: with the DC link simulated, what the braking resistors
    /// took (a shared one counted once); without, the power the drives fed back. For an S120 line-up, which brakes
    /// through one Braking Module (`verdicts`).
    pub braking_power_peak: f64,
    /// With effects.thermal_warm_start, and windings or parts whose warmth acts back on the run: how the measured pass
    /// was started warm. `None`: from cold.
    pub warm_start: Option<WarmStart>,
    /// With `[conveyor]`: what the measured pass, one pick, did on the belt.
    pub conveyor: Option<ConveyorLoad>,
    /// While the gripper held the payload (and was not closing or opening): how it moved, once per millisecond from the
    /// tool's speed a millisecond apart, for the verdicts "gripper-hold", "product-tip" and "product-slip"
    /// (`gripper::Handling`). Empty on a machine without tool axes x, y or z in m.
    pub held_accelerations: Vec<crate::gripper::Held>,
    /// With `[payload.liquid]`: the highest wave at the vessel's rim while the tool held it, m ("liquid-spill",
    /// `liquid::Watch`). `None` where it never did.
    pub liquid_wave: Option<f64>,
    /// With effects.gripper_dynamics: how far the part slipped in the grip and how far off its place it was put down, at
    /// most, m ("part-slip", "part-placed"; `gripper::LIFTED` where it was lost). `None` where the gripper never held it.
    pub grip: Option<[f64; 2]>,
    /// With `[tool_changer]`: the most its coupling had to hold with a tool on it, N and N m ("tool-coupling-force",
    /// "tool-coupling-moment").
    pub tool_coupling: Option<[f64; 2]>,
}

impl CycleLoad {
    /// How many passes were measured: the period of the cycle.
    pub(super) fn passes(&self) -> f64 {
        self.warm_start.map_or(1.0, |w| w.period as f64)
    }

    /// What added up over a measured span of several passes (`WarmStart::period`), as the mean of them: the time, the
    /// energies, the belt's slack time and tooth jumps. Peaks, means and lives are the span's. What was braked stays as
    /// it came (`MotorLoad::regeneration_events`, `dc_link_account`), over the whole span. `belt`: with a conveyor the parts
    /// it offers a minute, and the step in s.
    pub(super) fn per_pass(mut self, belt: Option<(f64, f64)>) -> Self {
        let n = self.passes();
        if n == 1.0 {
            return self;
        }
        self.duration /= n;
        for sum in [&mut self.belt_slack_time, &mut self.belt_tooth_jumps].into_iter().flatten() {
            *sum /= n;
        }
        for m in &mut self.motors {
            for energy in [
                &mut m.energy_in,
                &mut m.energy_regenerated,
                &mut m.resistor_energy,
                &mut m.mains_energy,
                &mut m.line_module_energy,
                &mut m.discharge_energy,
            ] {
                *energy /= n;
            }
        }
        if let Some(budget) = &mut self.budget {
            budget.supply /= n;
            budget.shaft_work /= n;
            budget.rows.iter_mut().for_each(|r| r.energy /= n);
        }
        if let (Some(c), Some((offered, dt))) = (&mut self.conveyor, belt) {
            // One part per pass; the parts missed are those of the whole span.
            let span = self.duration * n;
            c.picks_per_minute = 60.0 / self.duration;
            c.missed_per_minute = missed_per_minute(0, offered, self.duration, dt).max(c.missed as f64 * 60.0 / span);
        }
        self
    }
}

/// With an electronic cam (`Machine::cam`): per slave axis what its cam asks at the master's steady speed against the
/// axis limits, as rating checks "cam-speed", "cam-acceleration" and "cam-jerk" (signal: the axis's id); the motor is
/// the axis's, where there are as many motors as axes. A cam that asks more than its slave may do fails them.
pub(crate) fn cam_checks(machine: &dyn sim_core::Machine) -> Vec<(RatingCheck, f64)> {
    let (axes, motors) = (machine.axes(), machine.motors().len());
    let checks = ["cam-speed", "cam-acceleration", "cam-jerk"];
    crate::control::cam_peaks(machine)
        .into_iter()
        .zip(axes)
        .enumerate()
        .flat_map(|(i, (peak, axis))| {
            let limits = [axis.max_vel, axis.max_acc, axis.max_jerk];
            let unit = if axis.unit == "rad" { "rad" } else { "m" };
            let keys = [
                format!("axis.{}.max_velocity_{unit}_s", axis.id),
                format!("axis.{}.max_acceleration_{unit}_s2", axis.id),
                format!("axis.{}.max_jerk_{unit}_s3", axis.id),
            ];
            (0..3).map(move |k| {
                let motor = (axes.len() == motors).then_some(i);
                (
                    RatingCheck {
                        check: checks[k],
                        signal: axis.id.to_string(),
                        motor,
                        limit: limits[k],
                        life: false,
                        pair: None,
                        limit_keys: vec![keys[k].clone()],
                    },
                    peak[k],
                )
            })
        })
        .collect()
}

/// One pick from the conveyor (`[conveyor]`), the measured pass of the cycle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConveyorLoad {
    /// 60 / the pass's duration: one part per pass.
    pub picks_per_minute: f64,
    /// The most the tool was from the part along the belt while the gripper closed, m (the verdict `pick-tracking`).
    pub tracking_peak: f64,
    /// The parts that left the window unpicked from the measured pick's plan to the next's.
    pub missed: u64,
    /// Parts a minute that pass the window unpicked (the verdict `parts-missed`): those the belt brings beyond the picks a
    /// minute, which one pass cannot see when the misses come in bursts, or those missed in the pass, whichever is more.
    pub missed_per_minute: f64,
}

/// Parts a minute that pass the window unpicked (`ConveyorLoad::missed_per_minute`): the `missed` of a pass of
/// `duration` s, or the belt's `offered` parts a minute beyond the pass's one, whichever is more. The pass lasts a
/// whole number of steps of `step` s, so a belt that brings its parts at the pass's own rate differs from it by
/// rounding alone (1.8e-15 a minute for 80000 steps of 62.5 us from step 64): a surplus counts where it is more than
/// one step of the pass moves its rate, 60 step / duration^2 a minute (1.5e-4 for a pass of 5 s), and then as it is.
pub fn missed_per_minute(missed: u64, offered: f64, duration: f64, step: f64) -> f64 {
    let surplus = offered - 60.0 / duration;
    let surplus = if surplus > 60.0 * step / (duration * duration) { surplus } else { 0.0 };
    (missed as f64 * 60.0 / duration).max(surplus)
}

#[cfg(test)]
mod tests {
    /// A belt that brings a part every 5 s to a pass of 5 s misses none: the pass measured as the time of step 80064
    /// less that of step 64, at 62.5 us a step, is 5.000000000000001 s, and 12 - 60 / that = 1.8e-15 parts a minute
    /// was a FAIL of `parts-missed` against its limit 0. A belt of 13 parts a minute leaves 13 - 60 / 5 = 1 a minute,
    /// and two parts missed in the pass 2 * 60 / 5 = 24 a minute.
    #[test]
    fn a_belt_at_the_pass_s_own_rate_misses_no_part_and_a_faster_one_its_surplus() {
        use super::missed_per_minute;
        let step = 62.5e-6;
        let duration = 80064.0 * step - 64.0 * step;
        assert!(duration > 5.0, "the rounding this test is about");
        assert_eq!(missed_per_minute(0, 12.0, duration, step), 0.0);
        assert!((missed_per_minute(0, 13.0, duration, step) - 1.0).abs() < 1e-9);
        assert!((missed_per_minute(2, 12.0, duration, step) - 24.0).abs() < 1e-9);
    }
}
