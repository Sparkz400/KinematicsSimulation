//! What the injected faults inside a motor and its drive do (`DriveFaults`, set by `Controller::set_drive_fault`): shorted turns,
//! crossed phases, a broken rotor bar, a dead transistor, Hall sensors, the current's own measurement, the heat of the drive's sink.
//!
//! The servo is one current on the q axis (`DriveParams::winding_rates`), in the lumped form whose voltage is 3 times and whose current is
//! once a phase's RMS value; its phase a carries that current times -sqrt 2 sin e at the rotor's electrical angle e = p theta. What a fault
//! does to one phase is written on that phase and brought back to the q axis. The stepper has its two phases, the induction motor its
//! space vectors with phase a along alpha.

use crate::drive::{Drive, DriveParams, Motor, WINDING_PER_DC_LINK};
use sim_core::{Config, ConfigError};
use std::f64::consts::{FRAC_PI_3, FRAC_PI_6};

/// The sizes of these faults that are no factor at severity 1 but data of the drive (`fault_law.*`, `faults.toml`).
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Laws {
    /// The heat sink with its fan: its temperature at the rated current as a share of the one the drive starts to derate at, the band above
    /// that within which it takes the current to nothing, and its time constant, s.
    pub sink_share: f64,
    pub sink_band: f64,
    pub sink_time: f64,
    /// The mains' angular frequency, rad/s.
    pub mains: f64,
}

impl Laws {
    pub fn from_config(cfg: &Config) -> Result<Self, ConfigError> {
        let law = |name: &str| crate::inject::law(cfg, name);
        Ok(Self {
            sink_share: law("drive_sink_share")?,
            sink_band: law("drive_sink_derating_band")?,
            sink_time: law("drive_sink_time_constant_s")?,
            mains: std::f64::consts::TAU * law("mains_frequency_hz")?,
        })
    }
}

/// The share of its torque a drive that commutates by three Hall sensors gives at the electrical angle `e`: it holds its current vector at
/// the middle of the sixth of a turn it is in, up to 30 degrees off. With one sensor `stuck` high two of the six sectors read as their
/// neighbour on the other side (60 degrees off) and one as a code that does not exist, for which the drive switches everything off.
fn hall_share(e: f64, stuck: bool) -> f64 {
    let sixth = (e / FRAC_PI_3).rem_euclid(6.0);
    let off = (sixth.fract() - 0.5) * 2.0 * FRAC_PI_6;
    match (stuck, sixth as usize) {
        (true, 3) => (off + FRAC_PI_3).cos(),
        (true, 4) => 0.0,
        (true, 5) => (off - FRAC_PI_3).cos(),
        _ => off.cos(),
    }
}

/// How often per revolution of the shaft the torque of a servo or a stepper under control swings with a fault `kind` of its winding, inverter or sensors, for the
/// diagnosis; `None` for one that has no pattern of the shaft's.
pub fn order(kind: &str, p: &DriveParams) -> Option<f64> {
    let per_electrical_turn = match kind {
        "transistor_open" | "hall_stuck" | "current_offset" => 1.0,
        "phase_lost" | "turn_short" | "phases_swapped" | "current_gain" => 2.0,
        "hall_steps" => 6.0,
        _ => return None,
    };
    // (A stepper under control is the same with its teeth for pole pairs.)
    let on_the_rotor = match &p.motor {
        Motor::Servo => true,
        Motor::Stepper(s) => s.closed,
        Motor::Induction(_) => false,
    };
    (on_the_rotor && p.pole_pairs > 0.0).then_some(per_electrical_turn * p.pole_pairs)
}

impl Drive {
    /// Whether a fault takes a share of a servo's torque that goes by the rotor's angle (`phase_share`).
    pub fn weakened(&self) -> bool {
        let f = &self.faults;
        f.phase_lost != 0.0
            || f.commutation != 0.0
            || f.transistor_open != 0.0
            || f.turns_shorted != 0.0
            || f.swapped
            || f.hall_steps
            || f.hall_stuck
    }

    /// The share of its torque a servo's faults leave it with the motor at `pos` (rad), and of its back-EMF with it:
    /// - cos of the commutation's error;
    /// - 1 - s sin^2 e with a phase lost: the other two carry one current, which gives cos^2 e of the torque. A transistor that does not
    ///   switch on does that to the half waves of one sign alone, those its phase's current -i sin e is positive in;
    /// - 1 - 2/3 m sin^2 e with the share m of one phase's turns shorted (they link the flux no more; the phase makes 2/3 sin^2 e of it all);
    /// - -cos 2 e with two phases crossed: the drive's vector turns backwards, at -(e + 90 degrees), and what is left of the torque is the
    ///   sine of its angle from the rotor: the rotor settles where that is 0 and shakes there;
    /// - with Hall sensors in place of the encoder's angle, `hall_share`.
    pub fn phase_share(&self, p: &DriveParams, pos: f64) -> f64 {
        let (f, e) = (&self.faults, p.pole_pairs * pos);
        let sin2 = e.sin().powi(2);
        let mut share = f.commutation.cos() * (1.0 - f.phase_lost * sin2);
        if f.transistor_open != 0.0 && self.torque_command * e.sin() < 0.0 {
            share *= 1.0 - f.transistor_open * sin2;
        }
        if f.turns_shorted != 0.0 {
            share *= 1.0 - 2.0 / 3.0 * f.turns_shorted * sin2;
        }
        if f.swapped {
            share *= -(2.0 * e).cos();
        }
        if f.hall_steps || f.hall_stuck {
            share *= hall_share(e, f.hall_stuck);
        }
        share
    }

    /// Two phases of the winding are crossed behind a stepper or an induction motor: it is the same motor seen in a mirror, turning the
    /// other way round. (A servo's: `phase_share`.)
    fn mirrored(&self, p: &DriveParams) -> bool {
        self.faults.swapped && !matches!(p.motor, Motor::Servo)
    }

    /// Whether a fault of the winding itself is there (`seen`, `with_faults`).
    pub(crate) fn winding_faulty(&self) -> bool {
        self.faults.swapped || self.faults.turns_shorted != 0.0
    }

    /// The rotor's angle and speed as the winding sees them.
    pub(crate) fn seen(&self, p: &DriveParams, angle: f64, speed: f64) -> (f64, f64) {
        // (About the angle the windings count from, so that a rotor on it stays.)
        if self.mirrored(p) { (2.0 * self.phases.origin - angle, -speed) } else { (angle, speed) }
    }

    /// The rates `rates` of the winding and the motor's torque `torque` (`DriveParams::motor_rates` at `angle` and `speed`, both `seen`)
    /// with what the faults add, at the shaft.
    ///
    /// The share m of a phase's turns, shorted, is a winding of m times its EMF, resistance and (its own field) m^2 times its inductance:
    /// its current takes m E^2 / (R (1 + (w m L / R)^2)) of the rotor and turns it into heat. (With the EMF of the moment, so twice per
    /// electrical turn; the lag of that ripple behind it, atan(w m L / R), is left out.) An induction motor's loop is fed by the stator's flux,
    /// which the converter keeps up: it draws that heat from the supply.
    pub(crate) fn with_faults(
        &self,
        p: &DriveParams,
        w: &[f64],
        torque: f64,
        angle: f64,
        speed: f64,
        rates: &mut [f64],
    ) -> f64 {
        if self.faults.turns_shorted != 0.0 {
            let drag = self.shorted_drag(p, w, angle, speed);
            if matches!(p.motor, Motor::Induction(_)) {
                rates[1] += drag;
                rates[2] += drag;
            } else {
                rates[2] += drag * speed * speed;
                rates[3] -= drag * speed * speed;
                return self.turned_back(p, torque - drag * speed);
            }
        }
        self.turned_back(p, torque)
    }

    /// The torque of a mirrored motor at its real shaft.
    fn turned_back(&self, p: &DriveParams, torque: f64) -> f64 {
        if self.mirrored(p) { -torque } else { torque }
    }

    /// The shorted turns' drag, N m per rad/s (an induction motor's: their heat, W).
    fn shorted_drag(&self, p: &DriveParams, w: &[f64], angle: f64, speed: f64) -> f64 {
        let (m, r) = (self.faults.turns_shorted, self.winding_resistance(p));
        let lagging = |r: f64, reactance: f64| m / (r * (1.0 + (m * reactance / r).powi(2)));
        match &p.motor {
            Motor::Servo => {
                // A phase's peak EMF is sqrt 2 / 3 of the lumped one and its resistance a third.
                let sin = (p.pole_pairs * angle).sin();
                2.0 / 3.0 * (self.magnets(p) * p.ke * sin).powi(2) * lagging(r, p.pole_pairs * speed * p.inductance)
            }
            Motor::Stepper(s) => {
                let sin = (s.teeth * (angle - self.phases.origin)).sin();
                (p.ke * sin).powi(2) * lagging(r, s.teeth * speed * p.inductance)
            }
            Motor::Induction(m) => {
                let w_k = self.phases.frame_speed;
                0.5 * (w_k * w[0].hypot(w[4])).powi(2) * lagging(r, w_k * m.sigma_ls())
            }
        }
    }

    /// After the step's torque is known (`winding_stepped`): the torque the shaft had of it.
    pub(crate) fn torque_with_faults(&mut self, p: &DriveParams) {
        if self.faults.turns_shorted != 0.0 && !matches!(p.motor, Motor::Induction(_)) {
            let (angle, speed) = self.seen(p, self.phases.angle, self.phases.speed);
            self.torque -= self.shorted_drag(p, &self.phases.x, angle, speed) * speed;
        }
        self.torque = self.turned_back(p, self.torque);
    }

    /// What the current loop's gains are times those set (`current_gain_low`, `current_gain_high`).
    pub(crate) fn current_gain(&self) -> f64 {
        (1.0 - self.faults.current_gain_loss) * (1.0 + self.faults.current_gain_up)
    }

    /// What the velocity loop's gains are times those set.
    pub(crate) fn velocity_gain(&self) -> f64 {
        (1.0 - self.faults.gain_loss) * (1.0 + self.faults.gain_up)
    }

    /// What phase a's current sensor adds to the current vector the drive works out from three of them, along phase a, for a current `a` in
    /// it: 2/3 of its error. (`current_offset` is an RMS value: `peak` times it in the unit of `a`.)
    pub(crate) fn sensor_error(&self, a: f64, peak: f64) -> f64 {
        2.0 / 3.0 * (peak * self.faults.current_offset + self.faults.current_gain * a)
    }

    /// The same on a servo's q axis, whose current is `current`: phase a is -sin e of it there. (In the lumped current, a phase's RMS value.)
    pub(crate) fn q_sensor_error(&self, p: &DriveParams, current: f64) -> f64 {
        if self.faults.current_offset == 0.0 && self.faults.current_gain == 0.0 {
            return 0.0;
        }
        let along = -(p.pole_pairs * self.phases.angle).sin();
        along * self.sensor_error(along * current, 1.0)
    }

    /// The step's voltage with a gate that fires by itself (`gate_glitch`): for `DriveFaults::glitch` seconds the bridge puts the whole DC
    /// link on the winding (on a servo's and an induction motor's q axis, where it does most).
    pub(crate) fn misfire(&mut self, p: &DriveParams) {
        if self.faults.glitch == 0.0 {
            return;
        }
        let share = (self.faults.glitch / p.current_cycle).min(1.0);
        self.faults.glitch -= share * p.current_cycle;
        let link = if p.dc_link { self.dc_voltage } else { p.bus_voltage };
        let fired = |u: f64, full: f64| u + share * (full - u);
        match p.motor {
            Motor::Servo => self.voltage = fired(self.voltage, WINDING_PER_DC_LINK * link),
            Motor::Stepper(_) => self.phases.u[0] = fired(self.phases.u[0], link),
            Motor::Induction(_) => self.phases.u[1] = fired(self.phases.u[1], link / 3f64.sqrt()),
        }
    }

    /// The factor on the current limits: what the drive derates by, and what its heat sink has it take back.
    pub(crate) fn limit_scale(&self, p: &DriveParams) -> f64 {
        let hot = || (1.0 - (self.faults.sink - 1.0) / p.laws.sink_band).clamp(0.0, 1.0);
        self.faults.limit_scale * if self.faults.fan > 0.0 { hot() } else { 1.0 }
    }

    /// The heat sink without its fan (`drive_fan_stopped`) over a step: in units of the temperature the drive derates from it goes towards
    /// the share it has at the rated current, times the current's square and the thermal resistance `1 + fan` of what the fan leaves; its
    /// time constant grows with that resistance, its heat capacity being the same. From cold when the fan stops.
    pub(crate) fn warm_sink(&mut self, p: &DriveParams) {
        if self.faults.fan == 0.0 {
            self.faults.sink = 0.0;
            return;
        }
        let resistance = 1.0 + self.faults.fan;
        let load = (self.phase_current() / self.phase_current_of(p)).powi(2);
        let target = p.laws.sink_share * resistance * load;
        let kept = (-p.current_cycle / (p.laws.sink_time * resistance)).exp();
        self.faults.sink = target + (self.faults.sink - target) * kept;
    }

    /// The motor's rated current as `phase_current` counts it: an open-loop stepper drive's is the vector it holds.
    fn phase_current_of(&self, p: &DriveParams) -> f64 {
        match &p.motor {
            Motor::Stepper(s) if !s.closed => s.current,
            _ => p.rated_current,
        }
    }

    /// The winding's temperature rise as its sensor has it, K.
    pub fn sensed_rise(&self) -> f64 {
        self.temperature_rise + self.faults.temperature_high - self.faults.temperature_low
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::tests::params;
    use std::f64::consts::PI;

    /// By hand: a Hall drive's torque is between cos 30 = 0.866 and 1, on average 3 / pi = 0.9549. With a sensor stuck, over the fourth sector
    /// it is on average (3 / pi) (sin 90 - sin 30) = 0.4775, nothing over the fifth and 0.4775 again over the last: over a turn
    /// (3 x 0.9549 + 2 x 0.4775) / 6 = 0.6366.
    #[test]
    fn hall_sensors_give_the_torque_of_their_sectors() {
        let turn = |stuck| (0..6000).map(move |n| hall_share((n as f64 + 0.5) * PI / 3000.0, stuck));
        let mean = |stuck| turn(stuck).sum::<f64>() / 6000.0;
        assert!((mean(false) - 3.0 / PI).abs() < 1e-6 && (mean(true) - 2.0 / PI).abs() < 1e-6, "{}", mean(true));
        let least = turn(false).fold(1.0, f64::min);
        assert!((least - FRAC_PI_6.cos()).abs() < 1e-3, "{least}");
    }

    /// By hand, a servo of kE = 0.45 V s/rad (lumped) and 4 Ohm with 3 pole pairs and a twentieth of a phase shorted, at 100 rad/s: the EMF is 45 V,
    /// 15 V RMS a phase, the loop's 0.75 V on 4 / 3 / 20 = 0.0667 Ohm: 8.4375 W on average, less by 1 + (300 x 0.05 x 0.01 / 4)^2 = 1.0014.
    /// That is a drag of 0.0843 N m; and what the shaft loses, the winding's heat gains.
    #[test]
    fn shorted_turns_drag_with_their_own_heat() {
        let p = DriveParams { pole_pairs: 3.0, heating: false, ..params() };
        let mut d = Drive::default();
        d.faults.turns_shorted = 0.05;
        let n = 1000;
        let mean = |f: &dyn Fn(f64) -> f64| (0..n).map(|k| f(k as f64 * PI / 3.0 / n as f64)).sum::<f64>() / n as f64;
        let heat = mean(&|angle| {
            let mut rates = [0.0; 7];
            let torque = p.motor_rates(&d, d.held(&p), &[0.0; 7], angle, 100.0, &mut rates);
            assert!((rates[2] + rates[3]).abs() < 1e-12 && (torque * 100.0 - rates[3]).abs() < 1e-12);
            rates[2]
        });
        assert!((heat / (8.4375 / 1.0014) - 1.0).abs() < 1e-3, "{heat} W");
    }

    /// By hand, a drive whose sink stands at 0.6 of its limit at the rated current with its fan and has three times the resistance without: from
    /// 1.8 it would go to after 900 s, it is at 1 after 900 ln(1.8 / 0.8) = 729.8 s, and derates from there.
    #[test]
    fn a_drive_without_its_fan_derates_when_its_sink_is_hot() {
        let laws = Laws { sink_share: 0.6, sink_band: 0.2, sink_time: 300.0, mains: 0.0 };
        let p = DriveParams { laws, current_cycle: 0.1, rated_current: 2.0, ..params() };
        let mut d = Drive::default();
        d.current = 2.0;
        assert_eq!(d.limit_scale(&p), 1.0);
        d.faults.fan = 2.0;
        let hot = (1..20_000).find(|_| {
            d.warm_sink(&p);
            d.limit_scale(&p) < 1.0
        });
        assert!((hot.unwrap() as f64 * 0.1 - 729.8).abs() < 0.2, "{hot:?} tenths of a second");
        (0..100_000).for_each(|_| d.warm_sink(&p));
        assert_eq!(d.limit_scale(&p), 0.0);
    }
}
