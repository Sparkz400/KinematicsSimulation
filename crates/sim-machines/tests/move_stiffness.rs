//! The belt's stiffness from an ordinary move's trace, no sweep (`identify::fit_move_stiffness`).

mod hand;

use sim_components::Command;
use sim_components::identify::{BELT_STIFFNESS_KEY, MOVE_RINGING_RATIO, MOVE_STIFFNESS_LIMIT, fit_move_stiffness};
use sim_components::sim::Sim;
use sim_components::trace::Trace;
use sim_core::testkit::Noise;
use sim_core::{Config, MachineEntry};

/// Point-to-point moves to `targets`, `rows` milliseconds each, recorded every millisecond, with the noise the single
/// axis's fit test puts on torque, speed and angle.
fn move_trace(entry: &MachineEntry, cfg: &Config, targets: &[f64], rows: usize, noise: &mut Noise) -> Trace {
    let mut sim = Sim::new(entry, cfg).unwrap();
    let mut trace = Trace::default();
    for &target in targets {
        sim.command(Command::MoveTo(vec![target])).unwrap();
        for _ in 0..rows {
            trace.record(&sim);
            sim.run(1e-3, |_| {});
        }
    }
    let m = &mut trace.motors[0];
    for row in 0..m.torque.len() {
        m.torque[row] += 0.005 * noise.next();
        m.speed[row] += 0.1 * noise.next();
        m.angle[row] += 1e-5 * noise.next();
    }
    trace
}

/// On a trace made by the config itself the fit gives the config's stiffness, within about two of its own standard
/// errors: the single axis's default cycle, 6 s without payload at 1 ms, 0.003 N m of noise on the torque (as the
/// synthetic belt dataset was recorded). Its standard error is the scatter's: over 20 noise seeds (17 November 2026) the
/// factors averaged 0.9974 with a standard deviation of 0.0061 between them, against the 0.0057 to 0.0062 each stated;
/// seed 1 gives 0.9959 ± 0.0062. (The dataset as committed on 13 November, recorded by an older model, gave
/// 1.027 ± 0.006; regenerated, 1.005 ± 0.006.)
#[test]
fn a_trace_of_the_config_itself_fits_to_its_own_stiffness() {
    let entry = sim_machines::find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    cfg.set_text("effects.payload = false").unwrap();
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let mut trace = Trace::default();
    for _ in 0..=6000 {
        trace.record(&sim);
        sim.run(1e-3, |_| {});
    }
    let mut noise = Noise(1);
    trace.motors[0].torque.iter_mut().for_each(|t| *t += 0.003 * noise.next());
    let fit = fit_move_stiffness(entry, &cfg, &trace, BELT_STIFFNESS_KEY).unwrap();
    assert!((fit.factor - 1.0).abs() < 2.0 * fit.error && fit.error < 0.01, "{fit:?}");
}

/// The single axis with its belt 0.7 times as stiff as the config's (EA 350 kN for 500 kN), two moves of 0.8 m at the
/// config's limits (1 m/s, 10 m/s², 100 m/s³), noise on torque, speed and angle as in the stage-1 test. The fit scales
/// the belt's own key, so it has to find 0.7 itself (a sweep's dip gives 0.72, the gearbox being in series with the
/// belt). Found (13 November): 0.708 ± 0.015; the ringing 7.8 mN m RMS, of which the replay leaves 4.9 mN m, which is
/// the noise: 0.005 N m less the window's mean, sqrt(20 / 21) of it, 4.88 mN m.
///
/// What rings the belt in a move is the jerk at the ramps and, at speed, the motor's ripple sweeping through the mode
/// (24 per turn of the motor, 5 turns per turn of the pulley of 20 mm: 70 Hz at 0.073 m/s). A move of 2 mm at 1 m/s³
/// and 0.2 m/s² rings neither: refused. Its standard error, 0.045 to 0.053 of 0.83 (Windows, CI), passes a tenth of the factor;
/// what refuses it is that it rings at the noise: 4.87 mN m RMS, of which the replay leaves 4.82 mN m, a ringing power of
/// 1.02 times the residual's against `MOVE_RINGING_RATIO` 1.25 (the two 0.8 m moves: (7.6 / 4.9)² = 2.4).
#[test]
fn the_belt_stiffness_is_fitted_to_a_moves_trace_and_a_tiny_move_is_refused() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = machine_single_axis::hand_config();
    let mut truth = cfg.clone();
    truth.set_text("belt.stiffness_ea_n = 3.5e5").unwrap();
    let trace = move_trace(entry, &truth, &[0.9, 0.1], 1300, &mut Noise(1));
    let fit = fit_move_stiffness(entry, &cfg, &trace, BELT_STIFFNESS_KEY).unwrap();
    assert!((fit.factor - 0.7).abs() < 3.0 * fit.error && fit.error < 0.03, "{fit:?}");
    // What the fitted replay leaves is the noise: 0.005 N m times sqrt(20 / 21).
    let noise = 0.005 * (20.0f64 / 21.0).sqrt();
    assert!(fit.residual < 1.05 * noise && fit.ringing > 1.4 * noise, "{fit:?}");
    assert!(fit.ringing.powi(2) > 1.5 * MOVE_RINGING_RATIO * fit.residual.powi(2), "{fit:?}");
    assert_eq!(fit.advice().0, "fit-move-stiffness");

    // The start is at 0.1 m (`start.pose`); 2 mm out and back at 1 m/s³ and 0.2 m/s², config and machine alike.
    let gentle = |cfg: &Config| {
        let mut cfg = cfg.clone();
        cfg.set_text("axis.x.max_jerk_m_s3 = 1.0").unwrap();
        cfg.set_text("axis.x.max_acceleration_m_s2 = 0.2").unwrap();
        cfg
    };
    let tiny = move_trace(entry, &gentle(&truth), &[0.102, 0.1], 1300, &mut Noise(2));
    let refused = fit_move_stiffness(entry, &gentle(&cfg), &tiny, BELT_STIFFNESS_KEY).unwrap_err();
    assert_eq!(refused.key, "fit-move-not-excited", "{refused:?}");
    assert_eq!((MOVE_STIFFNESS_LIMIT, MOVE_RINGING_RATIO), (0.1, 1.25));
    // A config without the key is refused before anything is replayed.
    assert_eq!(fit_move_stiffness(entry, &cfg, &trace, "belt.no_such_key").unwrap_err().key, "fit-move-no-key");
}
