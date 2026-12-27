//! The frequency sweep as the app and `sim-cli sweep` run it unless told otherwise.

use sim_components::analysis::{SWEEP_POINTS, default_sweep_amplitude, frequency_sweep, log_spaced};
use sim_components::identify::resonance;
use sim_core::Config;

/// The default sweep (5 to 500 Hz, `SWEEP_POINTS` frequencies, `default_sweep_amplitude`) finds the load's
/// lowest dip on every motor of every machine's default config and of the EXCT-30. With 0.05 N m and 60
/// frequencies, the default before, stiction held the motors of both default machines and nothing was found.
/// Measured: T-gantry 20.5 Hz on both motors (21.5 before 27 December 2026: the other motor, held by its own loop, has
/// the rotor with its brake and the gearbox's inertia at its input since then), EXCT-30 20.9 Hz, single axis 84.4 Hz. That one was 89.2 Hz with the belt of
/// EA 500 kN; the catalogue's of 451.25 kN (24 December 2026) makes it 89.2 sqrt(0.9025) = 84.7 Hz by hand. The gears' lost
/// motion and drag and the shafts' breaking away, on since that day, hide nothing: they lower it by 0.6 Hz (85.05 Hz without
/// them); the play by 3 Hz. With the rotor's brake, the gearbox's inertia at its input and its stiffness as catalogued
/// (27 December 2026) 84.3 Hz without the play and 78.5 Hz with it. The T-gantry also has dips near 62 and 107 Hz (the one at 62 Hz about as deep), which are not the one reported.
#[test]
fn the_default_sweep_finds_the_lowest_dip_on_every_config() {
    let gantry = sim_machines::find("t-gantry").unwrap();
    let configs = [
        (gantry, gantry.config(), 20.5),
        (gantry, Config::parse(machine_t_gantry::EXCT_30_CONFIG).unwrap(), 20.8),
        (sim_machines::find("single-axis").unwrap(), sim_machines::find("single-axis").unwrap().config(), 78.5),
    ];
    let frequencies = log_spaced(5.0, 500.0, SWEEP_POINTS);
    for (entry, cfg, expected) in configs {
        let amplitude = default_sweep_amplitude(entry, &cfg).unwrap();
        // Within 40 % of the drive's peak torque.
        let resolved = sim_components::catalog::resolve(entry, &cfg).unwrap();
        let peak = resolved.f64("drive.peak_torque_nm").unwrap();
        assert!(amplitude <= 0.4 * peak, "{}: {amplitude} N m of {peak}", entry.id);
        let motors = (entry.build)(&resolved).unwrap().motors().len();
        for motor in 0..motors {
            let found = resonance(&frequency_sweep(entry, &cfg, motor, &frequencies, amplitude).unwrap());
            let found = found.unwrap_or_else(|| panic!("{} motor {motor}: no dip at {amplitude} N m", entry.id));
            assert!(
                (found.frequency / expected - 1.0).abs() < 0.03 && found.damping > 0.0,
                "{} motor {motor}: {found:?}",
                entry.id
            );
        }
    }
}

/// Over the default sweep the measured lowest dip (21.5 Hz on the T-gantry, 20.9 Hz on the EXCT-30) is a mode the belt
/// hardly moves; the fit sets a measured dip against the config's dip of the same mode, not the lowest against the belt
/// mode (before: × 0.103 and × 0.400 for a config swept against itself). "Measured" on the config itself and with the
/// belt 1.5 times as stiff, the factor read is 1 and 1.5 within the standard error the fit states.
#[test]
fn the_sweep_fit_compares_like_modes_over_the_default_sweep() {
    let gantry = sim_machines::find("t-gantry").unwrap();
    let frequencies = log_spaced(5.0, 500.0, SWEEP_POINTS);
    for (cfg, factors) in
        [(gantry.config(), &[1.0, 1.5][..]), (Config::parse(machine_t_gantry::EXCT_30_CONFIG).unwrap(), &[1.0][..])]
    {
        let amplitude = default_sweep_amplitude(gantry, &cfg).unwrap();
        let base = cfg.f64("belt.stiffness_ea_n").unwrap();
        for &factor in factors {
            let mut measured = cfg.clone();
            measured.set_text(&format!("belt.stiffness_ea_n = {:?}", base * factor)).unwrap();
            let measured = frequency_sweep(gantry, &measured, 0, &frequencies, amplitude).unwrap();
            let fit = sim_components::identify::fit_sweep(gantry, &cfg, 0, &measured, amplitude).unwrap().unwrap();
            let (read, error) = fit.stiffness();
            assert!(fit.config.frequency > 30.0, "x {factor}: {fit:?}");
            assert!((read - factor).abs() <= error && error < 0.1 * factor, "x {factor}: {read} +- {error}, {fit:?}");
        }
    }
}

/// A mode whose dip lies outside the measured range cannot be fitted, and no other mode's dip is taken for it: with the belt
/// 2.5 times as stiff the T-gantry's dip is at 123 Hz, where a sweep up to 130 Hz misses its upper flank, and the fit read
/// × 0.839 ± 0.021 off a dip at 73.5 Hz. Twice as stiff (112 Hz) it is inside and read.
#[test]
fn a_dip_at_the_edge_of_the_range_is_not_taken_for_another() {
    let entry = sim_machines::find("t-gantry").unwrap();
    let cfg = entry.config();
    let fit = |factor: f64| {
        let mut stiffer = cfg.clone();
        let ea = factor * cfg.f64("belt.stiffness_ea_n").unwrap();
        stiffer.set_text(&format!("belt.stiffness_ea_n = {ea:?}")).unwrap();
        let measured = frequency_sweep(entry, &stiffer, 0, &log_spaced(50.0, 130.0, 40), 1.5).unwrap();
        sim_components::identify::fit_sweep(entry, &cfg, 0, &measured, 1.5).unwrap()
    };
    assert!(fit(2.5).is_none());
    let (read, error) = fit(2.0).unwrap().stiffness();
    assert!((read - 2.0).abs() <= error, "{read} +- {error}");
}

/// The sweep fit tells the measured mode by how the config's dips move with the belt's stiffness
/// (`identify::fit_sweep`): on the T-gantry swept from 20 to 200 Hz, "measured" on the config with its belt 0.5, 1.8 and
/// 2.5 times as stiff, it sets a belt mode of the config against the measured dip of the same mode, never the measured
/// 60 Hz mode moved to 84 Hz (at 2.5) against the config's 102 Hz dip, which the nearest dip took before (factor 0.68).
/// The factor is the one at which the config's dip is the measured one, found by sweeping the config at it: the mode
/// moves as k^0.45 to k^0.47 here (k^0.37 to k^0.45 before the guides' bristle damping faded with the speed, when
/// the pure belt law (f_measured / f_config)^2 read 0.539, 1.58 and 1.98). Each true factor is recovered within the
/// standard error the fit states. (The config's own dip at 51.84 Hz since the rotors have their brakes and the
/// gearboxes their inertia at the input, 57 Hz with the ones before; 59.24 Hz on 24 December 2026, 61.84 Hz until then with
/// a belt of EA 500 kN: with the catalogue's 451.25 kN and the exponent 0.424 read here 61.84 x 0.9025^0.424 = 59.20 Hz by hand.)
#[test]
fn the_sweep_fit_tells_the_belt_mode_by_how_it_moves() {
    let entry = sim_machines::find("t-gantry").unwrap();
    let cfg = entry.config();
    let frequencies = log_spaced(20.0, 200.0, 61);
    let base = cfg.f64("belt.stiffness_ea_n").unwrap();
    let fit = |factor: f64| {
        let mut measured = cfg.clone();
        measured.set_text(&format!("belt.stiffness_ea_n = {:?}", base * factor)).unwrap();
        let measured = frequency_sweep(entry, &measured, 0, &frequencies, 1.5).unwrap();
        sim_components::identify::fit_sweep(entry, &cfg, 0, &measured, 1.5).unwrap().unwrap()
    };
    let own = fit(1.0);
    assert!((own.config.frequency - 51.84).abs() < 0.6 && own.stiffness().0 == 1.0, "{own:?}");
    for factor in [0.5, 1.8, 2.5] {
        let found = fit(factor);
        let (read, error) = found.stiffness();
        eprintln!("belt x {factor}: {:?} -> x {read} +- {error}, exponent {}", found.fitted.frequency, found.exponent);
        // A belt mode of the config, the 60 Hz one or the 102 Hz one set against the measured dip of the same mode:
        // both read the same factor (at 0.5 the 59 Hz one against 43.5 Hz, the second dip too faint to be read: before, the 99 Hz one, × 0.204).
        assert!(found.config.frequency > 45.0, "x {factor}: {found:?}");
        assert!((read - factor).abs() < error && error < 0.1 * factor, "x {factor}: {read} +- {error}");
        assert!(found.exponent > 0.3 && found.exponent < 0.55, "x {factor}: {}", found.exponent);
    }
}

/// A dip that jumps while the backlash opens and closes says nothing about the belt: at 3 N m the single axis read × 0.954 ± 0.019
/// for a belt at 0.776, as if its dip rose with k^1.87, where no mode rises faster than k^(1/2). At 1 N m it is read.
#[test]
fn a_dip_that_jumps_with_the_backlash_is_not_read_as_a_stiffness() {
    let entry = sim_machines::find("single-axis").unwrap();
    let cfg = entry.config();
    let mut softer = cfg.clone();
    softer.set_text("belt.stiffness_ea_n = 3.5e5").unwrap();
    let fit = |amplitude: f64| {
        let measured = frequency_sweep(entry, &softer, 0, &log_spaced(20.0, 130.0, 30), amplitude).unwrap();
        sim_components::identify::fit_sweep(entry, &cfg, 0, &measured, amplitude).unwrap()
    };
    assert!(fit(3.0).is_none());
    let (read, error) = fit(1.0).unwrap().stiffness();
    assert!((read - 3.5e5 / 451250.0).abs() < error && error < 0.1, "{read} +- {error}");
}
