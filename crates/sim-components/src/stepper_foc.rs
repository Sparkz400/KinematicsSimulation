//! Stepper motor with an encoder on a field-oriented drive (`drive.stepper_control = "closed_loop"`): the motor of
//! `stepper`, its two phases and its detent torque as they are, under the drive's position and speed loops.
//!
//! The drive sees the phase currents in the rotor's frame at the electrical angle e = N (encoder - origin):
//!   i_d = i_a cos e + i_b sin e,   i_q = i_b cos e - i_a sin e,   torque = kt i_q - T_d sin 4e,
//!   L di_d/dt = u_d - R i_d + N w L i_q,   L di_q/dt = u_q - R i_q - N w L i_d - kE w
//! (Bodson, Chiasson, Novotnak, Rekowski, "High-performance nonlinear feedback control of a permanent magnet stepper
//! motor", IEEE Transactions on Control Systems Technology 1 (1993), which weakens the field against the voltage limit
//! too; Festo prints the EMMT-ST's peak torque without and with it). One inductance for both axes, as `stepper` has it: no
//! reluctance torque.
//!
//! The speed loop's torque setpoint asks for i_q = torque / kt within the current the torque-speed curve has
//! (`Stepper::most_current`); i_d is 0, or with effects.field_weakening the least negative one that brings the steady
//! voltage within the supply. A PI controller per axis (`drive.current_kp_v_a`, `drive.current_tn_s`) gives the current each
//! axis is to have at the step's end; the voltages held over the step in the windings' own frame are the ones that take the
//! phase currents there while the rotor turns on, worked out exactly as the open-loop chopper's are. The two axes are so
//! decoupled at any speed: a turn of a fifty-tooth rotor is fifty electrical ones, 0.3 rad in a step at 1000 rpm. Tuned with
//! Kp = L / T and Tn = L / R the current follows its setpoint with T. The voltage vector is held within the supply, the
//! d axis first.
//!
//! A drive that reads its rotor wrong commutates wrong: an encoder that slipped on the shaft or stands still, or a wrong
//! commutation angle (`DriveFaults`), turns the current vector against the field, by N times the angle at the shaft.

use crate::drive::{Drive, DriveParams, FieldWeakening, WINDING_PER_DC_LINK, delayed};
use crate::induction::rotate;
use crate::stepper::{Stepper, most_in_phase};
use sim_core::{Config, ConfigError};

/// `drive.stepper_control`: "closed_loop", or "open_loop", which a config without the key has.
pub(crate) fn closed_loop(cfg: &Config) -> Result<bool, ConfigError> {
    match cfg.get("drive.stepper_control").ok().map(|v| v.as_str()) {
        None | Some(Some("open_loop")) => Ok(false),
        Some(Some("closed_loop")) => Ok(true),
        _ => Err(ConfigError::Invalid("drive.stepper_control".into())),
    }
}

impl Stepper {
    /// The d-q model's data for the drive's current calculations (`DriveParams::d_current_for`): the rotor teeth are the
    /// pole pairs, and both axes have the winding's inductance.
    pub(crate) fn weakening(&self, inductance: f64) -> FieldWeakening {
        FieldWeakening { pole_pairs: self.teeth, d_inductance: inductance }
    }

    /// The drive enabled at `pos` holding `torque`, its electrical zero at `origin`: the q current for it is there, and
    /// `hold_voltage` (`Drive::hold_current`) puts the voltage to it.
    pub(crate) fn holding(&self, d: &mut Drive, p: &DriveParams, pos: f64, origin: f64, torque: f64) {
        let e = self.teeth * (pos - origin);
        let q = torque / p.kt;
        let ([a, b], ph) = (rotate([0.0, q], e), &mut d.phases);
        (ph.angle, ph.command, ph.origin, ph.offset, ph.electrical, ph.load_angle) = (pos, pos, origin, 0.0, e, 0.0);
        ph.x = [a, b, 0.0, 0.0];
        d.current = q.abs();
    }

    /// The current loop holding the currents there are at rest: R i in its integrators, its output and its delay.
    pub(crate) fn hold_voltage(&self, d: &mut Drive, p: &DriveParams) {
        let r = d.winding_resistance(p);
        let ph = &mut d.phases;
        ph.u = [r * ph.x[0], r * ph.x[1]];
        ph.integral = rotate(ph.u, -ph.electrical);
        ph.queue = std::iter::repeat_n(ph.u, p.current_delay).collect();
    }

    /// The highest q current, motoring or braking, at a speed of at least 0 with `supply` volts for a phase: within the
    /// current limits of motor and drive, and steady within the voltage. Without field weakening i_d = 0
    /// (`DriveParams::voltage_limited_current`); with it any current vector within the two circles (`most_in_phase`, the
    /// pull-out curve's).
    fn most_current(&self, p: &DriveParams, speed: f64, supply: f64, motoring: bool) -> f64 {
        let limit = p.max_current.min(p.drive_max_current);
        if !supply.is_finite() {
            limit
        } else if p.field_weakening.is_some() {
            most_in_phase(p, self.teeth, limit, speed, supply, if motoring { 1.0 } else { -1.0 })
        } else {
            p.voltage_limited_current(speed, supply, motoring).min(limit)
        }
    }

    /// The most torque (motoring, braking) at a speed of at least 0: `most_current`'s, within the peak torque.
    pub(crate) fn closed_loop_torque(&self, p: &DriveParams, speed: f64, supply: f64) -> (f64, f64) {
        let most = |motoring| (p.kt * self.most_current(p, speed, supply, motoring)).min(p.peak_torque);
        (most(true), most(false))
    }

    /// The current vector's amplitude with which the drive holds `torque` at `speed`, the winding at `resistance`.
    pub(crate) fn steady_current(&self, p: &DriveParams, torque: f64, speed: f64, resistance: f64) -> f64 {
        let (q, most) = (torque / p.kt, p.max_current.min(p.drive_max_current));
        q.hypot(p.d_current_for(q, speed, p.max_voltage / WINDING_PER_DC_LINK, most, resistance, 1.0))
    }

    /// One base step of the current loop, for the torque the speed loop asks for (`Drive::torque_command`).
    pub(crate) fn control_closed(&self, d: &mut Drive, p: &DriveParams, speed: f64) {
        let dt = p.current_cycle;
        // The current loop reads the encoder itself, each cycle. A wrong home shifts the axis's zero, not the commutation's.
        d.read_encoder(p, d.phases.angle);
        let seen =
            self.teeth * (d.encoder() - d.faults.homed - d.faults.reference - d.phases.origin) + d.faults.commutation;
        let (r, supply) = (d.winding_resistance(p), d.max_voltage(p) / WINDING_PER_DC_LINK);
        let mut measured = [d.phases.x[0], d.phases.x[1]];
        if p.current_noise > 0.0 {
            measured = measured.map(|i| i + p.current_noise * d.noise());
        }
        // Each phase has its own sensor; a fault's is phase a's.
        measured[0] += d.faults.current_offset + d.faults.current_gain * d.phases.x[0];
        d.current_error = measured[0].hypot(measured[1]) - d.phases.x[0].hypot(d.phases.x[1]);
        let gain = d.current_gain();
        let i = rotate(measured, -seen);

        let wanted = d.torque_command / p.kt;
        let most = self.most_current(p, speed.abs(), supply, wanted * speed >= 0.0);
        let q = wanted.clamp(-most, most);
        let set = [p.d_current_for(q, speed, supply, p.max_current.min(p.drive_max_current), r, 1.0), q];

        // The PI's voltage for each axis, beside what the rotation and the back-EMF take, and the current it leads to.
        let decay = (-r * dt / p.inductance).exp();
        let error = [set[0] - i[0], set[1] - i[1]];
        let next: [f64; 2] = std::array::from_fn(|k| {
            let v = gain * p.current_kp * error[k] + d.phases.integral[k];
            i[k] * decay + v * (1.0 - decay) / r
        });
        // The rotor's angle when these voltages come (after the computation delay), in the middle of their step and at its end.
        let turn = self.teeth * speed * dt;
        let begin = seen + p.current_delay as f64 * turn;
        let middle = begin + 0.5 * turn;
        let (from, mut to) = (rotate(i, begin), rotate(next, begin + turn));
        if d.faults.phase_open {
            to[0] = 0.0;
        }
        let emf = rotate([0.0, p.ke * speed], middle);
        let free = std::array::from_fn(|k| emf[k] + r * (to[k] - decay * from[k]) / (1.0 - decay));
        let [free_d, free_q] = rotate(free, -middle);
        let u_d = free_d.clamp(-supply, supply);
        let room = (supply * supply - u_d * u_d).max(0.0).sqrt();
        let u_q = free_q.clamp(-room, room);
        // Anti-windup: an axis's integrator stops while its voltage is used up. (The d axis's goes on while the q axis is short:
        // the d current is what gives that one room.)
        for (k, limited) in [u_d != free_d, u_q != free_q].into_iter().enumerate() {
            if !limited {
                d.phases.integral[k] += gain * p.current_ki * error[k] * dt;
            }
        }
        d.phases.electrical = seen;
        d.phases.u = delayed(&mut d.phases.queue, rotate([u_d, u_q], middle), p.current_delay);
        d.voltage = d.phases.u[0].hypot(d.phases.u[1]);
        d.iron_loss = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use crate::drive::{Drive, DriveFaults, DriveParams, FieldWeakening, Motor, WINDING_PER_DC_LINK, WINDING_STATES};
    use crate::stepper::Stepper;
    use sim_core::Rk4;
    use std::f64::consts::{FRAC_PI_3, TAU};

    /// The open-loop tests' motor of round numbers (N = 50, kt = kE = 0.5 N m/A, R = 1 Ohm, L = 2.5 mH) on 24 V with an
    /// encoder: at most 2 A, so 1 N m; the current loop at T = 0.25 ms, Kp = L / T = 10 V/A, Tn = L / R = 2.5 ms.
    fn params(weakening: bool) -> DriveParams {
        DriveParams {
            kt: 0.5,
            ke: 0.5,
            resistance: 1.0,
            inductance: 2.5e-3,
            max_current: 2.0,
            peak_torque: 1.0,
            limit: true,
            heating: false,
            dc_link: false,
            bus_voltage: 24.0,
            max_voltage: WINDING_PER_DC_LINK * 24.0,
            current_cycle: 62.5e-6,
            velocity_cycle: 125e-6,
            current_kp: 10.0,
            current_ki: 10.0 / 2.5e-3,
            encoder_step: 0.0,
            saturation: 0.0,
            pole_pairs: 50.0,
            field_weakening: weakening.then_some(FieldWeakening { pole_pairs: 50.0, d_inductance: 2.5e-3 }),
            motor: Motor::Stepper(Stepper {
                teeth: 50.0,
                detent: 0.0,
                microstep: 0.0,
                current: 0.0,
                printed: Vec::new(),
                closed: true,
                standstill: None,
            }),
            ..crate::drive::tests::params()
        }
    }

    /// The motor held at a constant speed, its drive asked for `torque` from t = 0 on: per base step the torque, and the
    /// electrical energy less copper loss, work and what the windings store.
    fn at_speed(p: &DriveParams, speed: f64, torque: f64, seconds: f64, faults: DriveFaults) -> (Vec<f64>, f64) {
        let mut d = Drive::at_rest(p, 0.0, 0.0, 0.0);
        d.faults = faults;
        let (dt, mut angle, mut rk) = (p.current_cycle, 0.0, Rk4::new(WINDING_STATES));
        let (mut out, mut lost) = (Vec::new(), 0.0);
        for _ in 0..(seconds / dt).round() as usize {
            d.torque_command = torque;
            d.current_control(p, speed);
            let mut y = d.winding_states(p).to_vec();
            let from = angle;
            // (The angle within the step: the stages of the integrator at a constant speed.)
            let mut stage = 0;
            rk.step(
                |y, dy| {
                    let at = from + speed * dt * [0.0, 0.5, 0.5, 1.0][stage];
                    stage += 1;
                    p.motor_rates(&d, d.held(p), y, at, speed, dy);
                },
                &mut y,
                dt,
            );
            angle += speed * dt;
            (d.phases.x, d.phases.angle, d.phases.speed) = ([y[0], y[4], y[5], y[6]], angle, speed);
            d.winding_stepped(p, y[0], [y[1], y[2], y[3]]);
            lost += y[1] - y[2] - y[3];
            out.push(d.torque);
        }
        (out, lost - d.winding_energy(p))
    }

    /// The current loop by hand: tuned with Kp = L / T and Tn = L / R the torque goes to its setpoint as 1 - exp(-t / T),
    /// 0.6321 of it after T = 0.25 ms (four base steps). In whole steps the loop's pole is 1 - (dt / T) (1 - e^(-dt R / L))
    /// / (dt R / L) = 0.7531 per step instead of e^(-1/4) = 0.7788, so 1 - 0.7531^4 = 0.6783 there. At 20 rad/s, a thousand
    /// electrical radians a second, the same: the axes are decoupled (against 0.5 N m the voltage has room there).
    /// Energy: what the supply gives is copper loss, work and the magnetic energy (1e-6 of the 0.2 J).
    #[test]
    fn the_torque_follows_its_setpoint_with_the_current_loops_time_constant() {
        let p = params(false);
        for speed in [0.0, 20.0] {
            let (torque, lost) = at_speed(&p, speed, 0.5, 0.02, DriveFaults::default());
            assert!((torque[3] / 0.5 - 0.6783).abs() < 5e-3, "{} at {speed} rad/s", torque[3] / 0.5);
            assert!((torque[319] / 0.5 - 1.0).abs() < 2e-3, "{} at {speed} rad/s", torque[319]);
            assert!(lost.abs() < 2e-7, "{lost} J");
        }
    }

    /// The torque over speed by hand, U = 24 V, at most 2 A. At 40 rad/s x = N w L = 5 Ohm, E = 20 V: with i_d = 0
    /// (i + 20)^2 + (5 i)^2 = 24^2, 26 i^2 + 40 i - 176 = 0, i = 1.9439 A, 0.9719 N m. At 60 rad/s x = 7.5 Ohm, E = 30 V
    /// is above the supply: none. With field weakening both circles meet, i_q^2 + i_d^2 = 4 and
    /// (i_q + 30 + 7.5 i_d)^2 + (i_d - 7.5 i_q)^2 = 57.25 * 4 + 900 + 60 i_q + 450 i_d = 576: i_q = 1.4113 A at
    /// i_d = -1.4171 A, 0.7057 N m. The running drive reaches it: 0.70 N m asked for at 60 rad/s, delivered within 1 %;
    /// without weakening it cannot drive there at all.
    #[test]
    fn field_weakening_gives_the_hand_calculated_torque_above_the_voltage_limit() {
        let (plain, weak) = (params(false), params(true));
        assert!((plain.torque_curve(40.0).1 - 0.97194).abs() < 1e-4, "{:?}", plain.torque_curve(40.0));
        assert_eq!(plain.torque_curve(60.0).1, 0.0);
        assert!((weak.torque_curve(60.0).1 - 0.70568).abs() < 1e-4, "{:?}", weak.torque_curve(60.0));
        assert!((weak.torque_curve(10.0).1 - 1.0).abs() < 1e-12);
        let settled = |p: &DriveParams| {
            let (torque, _) = at_speed(p, 60.0, 0.70, 0.2, DriveFaults::default());
            torque[torque.len() - 160..].iter().sum::<f64>() / 160.0
        };
        let (with, without) = (settled(&weak), settled(&plain));
        assert!((with - 0.70).abs() < 7e-3, "{with}");
        assert!(without < 0.0, "{without}");
    }

    /// A load above the peak torque pushes the axis off and lets it come back: 1.3 N m for 10 ms against the drive's 1 N m
    /// on J = 1e-4 kg m^2 leave 0.3 N m, by hand at least 0.5 * 3000 rad/s^2 * 0.01^2 = 0.15 rad and 30 rad/s, which 1 N m
    /// stops in 30^2 / (2 * 10000) = 0.045 rad more: 0.195 rad (more, as the speed loop asks for it only at 20 rad/s). That
    /// is past the open loop's slip of 2 pi / 50 = 0.1257 rad, where such a load leaves it for good
    /// (`stepper::tests::a_load_above_the_holding_torque_slips_by_whole_multiples_of_four_full_steps`); here the position
    /// loop takes the rotor back to where it was, as a servo's does.
    #[test]
    fn an_overloaded_closed_loop_stepper_comes_back_to_its_setpoint() {
        // Kv 20 1/s, the speed loop at 500 rad/s: Kp = 500 J, Tn = 10 ms.
        let p = DriveParams { kv: 20.0, kp: 0.05, ki: 5.0, velocity_filter: 1.0, torque_filter: 1.0, ..params(false) };
        let mut d = Drive::at_rest(&p, 0.0, 0.0, 0.0);
        let (dt, mut rk, mut y) = (p.current_cycle, Rk4::new(2 + WINDING_STATES), vec![0.0; 2]);
        let mut furthest = 0f64;
        for n in 0..(1.5 / dt) as usize {
            let load = if n as f64 * dt < 0.01 { 1.3 } else { 0.0 };
            if n % 2 == 0 {
                d.read_encoder(&p, y[0]);
                d.position_loop(&p, d.encoder(), p.velocity_cycle);
                d.velocity_loop(&p, y[1]);
            }
            d.current_control(&p, d.measured_speed());
            y.truncate(2);
            y.extend(d.winding_states(&p));
            rk.step(
                |y, dy| {
                    let torque = p.motor_rates(&d, d.held(&p), &y[2..], y[0], y[1], &mut dy[2..]);
                    (dy[0], dy[1]) = (y[1], (torque - load) / 1e-4);
                },
                &mut y,
                dt,
            );
            (d.phases.x, d.phases.angle, d.phases.speed) = ([y[2], y[6], y[7], y[8]], y[0], y[1]);
            d.winding_stepped(&p, y[2], [y[3], y[4], y[5]]);
            furthest = furthest.max(y[0].abs());
        }
        assert!(furthest > 0.195, "{furthest}");
        assert!(y[0].abs() < 1e-4, "{}", y[0]);
    }

    /// A commutation 60 degrees off leaves cos 60 = half of the torque. An encoder slipped on the shaft by a full step,
    /// 2 pi / 200 rad, is a quarter of an electrical turn for the field: no torque at all.
    #[test]
    fn a_wrong_rotor_angle_costs_the_cosine_of_its_electrical_angle() {
        let p = params(false);
        let settled = |faults| *at_speed(&p, 0.0, 0.8, 0.03, faults).0.last().unwrap();
        let off = settled(DriveFaults { commutation: FRAC_PI_3, ..Default::default() });
        assert!((off - 0.4).abs() < 1e-3, "{off}");
        let slipped = settled(DriveFaults { encoder_offset: TAU / 200.0, ..Default::default() });
        assert!(slipped.abs() < 1e-3, "{slipped}");
        // A wrong home moves the axis's zero alone.
        let homed = settled(DriveFaults { homed: TAU / 200.0, ..Default::default() });
        assert!((homed - 0.8).abs() < 1e-3, "{homed}");
        let reference = settled(DriveFaults { reference: TAU / 200.0, ..Default::default() });
        assert!((reference - 0.8).abs() < 1e-3, "{reference}");
    }

    /// Phase a's sensor reads 1.1 of its current, or 0.1 A too much, and the drive makes the reading its setpoint of 1.6 A on the q axis.
    /// Phase a, -sin e of that, is then 1 / 1.1 of it: the torque is 0.8 N m (cos^2 e + sin^2 e / 1.1), down to 0.7273 twice per
    /// electrical turn. With the offset it is 0.8 N m + 0.5 N m/A 0.1 A sin e, 0.05 N m to either side. Two phases crossed turn the
    /// current vector the other way round: -cos 2e of the torque.
    #[test]
    fn a_wrong_current_sensor_or_crossed_phases_swing_the_torque_with_the_electrical_angle() {
        let p = params(false);
        // 0.4 rad/s: an electrical turn takes 0.314 s, the loop's 0.25 ms are nothing to it.
        let turn = TAU / 50.0 / 0.4;
        let swing = |faults| {
            let torque = at_speed(&p, 0.4, 0.8, 0.03 + turn, faults).0;
            let settled = &torque[(0.03 / p.current_cycle) as usize..];
            settled.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), t| (l.min(*t), h.max(*t)))
        };
        let close = |(low, high): (f64, f64), by_hand: [f64; 2]| {
            assert!(
                (low - by_hand[0]).abs() < 2e-3 && (high - by_hand[1]).abs() < 2e-3,
                "{low} to {high}, {by_hand:?}"
            );
        };
        close(swing(DriveFaults { current_gain: 0.1, ..Default::default() }), [0.8 / 1.1, 0.8]);
        close(swing(DriveFaults { current_offset: 0.1, ..Default::default() }), [0.75, 0.85]);
        close(swing(DriveFaults { swapped: true, ..Default::default() }), [-0.8, 0.8]);
    }
}
