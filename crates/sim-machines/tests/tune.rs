//! `tune::velocity_loops`: the gains found are checked by an independent `velocity_loop_margins` call on the config
//! returned, never by the tuning's own figures. The single axis (one motor, the quickest machine to measure) carries
//! most of them; the notch needs a loop whose gain margin a resonance limits, the flying saw's (its hand-tuned notch
//! switched off).

use sim_components::analysis::{Cancelled, Progress, velocity_loop_margins, with_progress};
use sim_components::tune::{Targets, velocity_loops};
use sim_core::{Config, MachineEntry};
use sim_machines::MACHINES;
use std::sync::Arc;
use std::sync::atomic::Ordering::Relaxed;

const KP: &str = "drive.velocity_kp_nm_s_rad";

fn entry(id: &str) -> &'static MachineEntry {
    MACHINES.iter().copied().find(|e| e.id == id).unwrap()
}

fn with(cfg: &Config, edits: &[String]) -> Config {
    let mut cfg = cfg.clone();
    for e in edits {
        cfg.set_text(e).unwrap();
    }
    cfg
}

/// The least phase margin and gain margin of motor 0 over all poses, and whether it is stable at each: what `tune`
/// promises, measured by the same call `sim-cli margins` makes.
fn least(entry: &MachineEntry, cfg: &Config) -> (f64, f64, bool) {
    let runs = velocity_loop_margins(entry, cfg, &[]).unwrap();
    let phase = runs.iter().map(|(_, m)| m[0].phase_margin_deg).filter(|x| !x.is_nan()).fold(f64::INFINITY, f64::min);
    let gain = runs.iter().map(|(_, m)| m[0].gain_margin_db).fold(f64::INFINITY, f64::min);
    (phase, gain, runs.iter().all(|(_, m)| m[0].stable()))
}

/// From a quarter of the shipped gain the search raises it: the result meets 35 degrees and 6 dB at every pose in a
/// measurement of its own, is higher than the start, and lies within a factor of the shipped gain, which was held to the
/// same margins over the `[bounds]` as well (so the poses alone allow somewhat more): expected between 0.8 and 4 times it.
/// Fails if the search stops at the start, takes a gain that misses a target, or the returned config is not the one that
/// was verified.
#[test]
fn a_gain_divided_by_four_is_raised_to_one_that_meets_the_targets() {
    let entry = entry("single-axis");
    let shipped = entry.config().f64(KP).unwrap();
    let start = with(&entry.config(), &[format!("{KP} = {:?}", shipped / 4.0)]);
    let tuned = velocity_loops(entry, &start, &Targets::default()).unwrap();
    let after = tuned.motors[0].after.kp;
    assert!(tuned.met && tuned.motors[0].met, "{tuned:?}");
    assert!(after > shipped / 4.0 * 1.5, "{after} from {}", shipped / 4.0);
    assert!((0.8..=4.0).contains(&(after / shipped)), "{after} against the shipped {shipped}");
    assert_eq!(tuned.config.f64(KP).unwrap(), after);
    let (phase, gain, stable) = least(entry, &tuned.config);
    assert!(stable && phase >= 35.0 && gain >= 6.0, "{phase} degrees, {gain} dB");
    // The findings the app and a report show: the gain before and after, the margins against the targets.
    let found = tuned.findings(&Targets::default());
    let row = |quantity: &str| found.rows.iter().find(|r| r.quantity == quantity).unwrap();
    assert_eq!((row("tune_kp").before, row("tune_kp").value), (Some(shipped / 4.0), after));
    assert_eq!(row("tune_phase_margin").value, tuned.motors[0].after_least.phase_deg);
    assert!(found.passed(), "{:?}", found.rows);
    assert!(!tuned.findings(&Targets { gain_margin_db: 80.0, ..Targets::default() }).passed());
    // The words that make the config say the same.
    assert!(tuned.settings().iter().any(|s| s.starts_with(&format!("{KP}="))), "{:?}", tuned.settings());
}

/// From a gain that is unstable the search comes down: the start misses (checked here), the result is stable and meets
/// the targets, and is lower than the start.
#[test]
fn an_unstable_gain_is_lowered_to_one_that_meets_the_targets() {
    let entry = entry("single-axis");
    let shipped = entry.config().f64(KP).unwrap();
    let start = with(&entry.config(), &[format!("{KP} = {:?}", shipped * 16.0)]);
    let (phase, gain, stable) = least(entry, &start);
    assert!(!(stable && phase >= 35.0 && gain >= 6.0), "the start must miss: {phase} degrees, {gain} dB");
    let tuned = velocity_loops(entry, &start, &Targets::default()).unwrap();
    assert!(tuned.met, "{tuned:?}");
    assert!(tuned.motors[0].after.kp < shipped * 16.0 / 2.0, "{}", tuned.motors[0].after.kp);
    // A lowered gain lowers the position gain with it (the cascade's margin stays).
    assert!(tuned.motors[0].after.kv < tuned.motors[0].before.kv, "{:?}", tuned.motors[0]);
    let (phase, gain, stable) = least(entry, &tuned.config);
    assert!(stable && phase >= 35.0 && gain >= 6.0, "{phase} degrees, {gain} dB");
}

/// Where the gain margin stops the gain at a resonance (the flying saw without its hand-tuned notch: at the cycle's
/// poses Kp 0.25 keeps 7.4 dB and 0.3 5.7 dB, the sensitivity peaking at 475 Hz above its gearbox's mode at
/// 350.94 Hz, `sim-cli modes`), the notch is put on that mode, not on the peak (there it left 2.8 dB at 0.3), and the
/// gain is higher than without a notch (`notch: false`) by at least `NOTCH_MIN_GAIN` (measured 0.478 against 0.260);
/// the result with it meets the targets in a measurement of its own. From 0.32, above the gain without a notch and
/// below the one with it: the search without lowers Kv with the gain, the one with it raises the gain above the start
/// again, and Kv is the config's own (it stayed lowered before 25 November 2026). The mode by hand, the rotor free against
/// the carriage: pitch radius r = 27 x 2 mm / cos 19.5283 deg / 2 = 28.648 mm; rotor and gearbox (1.7e-4 + 4.23e-5) x 5^2 =
/// 5.3075e-3 kg m2 and the pinion 1.89e-4 make 6.697 kg at the rack, against 65 kg 6.0714 kg; the gearbox's 34377.5 / r^2 =
/// 4.1887e7 N/m behind the rack's 1e8 2.9522e7 N/m: 350.95 Hz. (367.3 Hz with 30 teeth, until 24 December 2026. The rotor without the
/// holding brake the file has since: with it, 2.6e-4 kg m2, the gain margin no longer stops at this mode.)
#[test]
fn a_resonance_that_holds_the_gain_back_gets_a_notch_and_a_higher_gain() {
    let entry = entry("flying-saw");
    let start = with(
        &entry.config(),
        &["effects.notch_filter = false".into(), "motor.rotor_inertia_kgm2 = 1.7e-4".into(), format!("{KP} = 0.32")],
    );
    let without = velocity_loops(entry, &start, &Targets { notch: false, ..Targets::default() }).unwrap();
    assert!(
        without.notches.is_empty() && without.motors[0].after.kp < 0.32,
        "{:?} {:?}",
        without.notches,
        without.motors
    );
    let with_notch = velocity_loops(entry, &start, &Targets::default()).unwrap();
    let notch = with_notch.notches.first().copied().expect("a notch at the resonance");
    let mode = sim_components::analysis::modes_along(
        (entry.build)(&start).unwrap().as_ref(),
        &start.f64s("start.pose").unwrap(),
        0,
        2,
    )[0]
    .1[0]
        .hz;
    assert!((notch.frequency_hz / mode - 1.0).abs() < 1e-9 && (mode - 350.95).abs() < 0.1, "{notch:?} at {mode} Hz");
    let (tuned, before) = (&with_notch.motors[0], &without.motors[0].before);
    assert!(tuned.after.kp >= 1.15 * without.motors[0].after.kp, "{with_notch:?} {without:?}");
    assert!(tuned.after.kp > 0.32 && tuned.after.kv == before.kv, "{tuned:?}");
    assert!(with_notch.met && with_notch.config.bool("effects.notch_filter").unwrap());
    let (phase, gain, stable) = least(entry, &with_notch.config);
    assert!(stable && phase >= 35.0 && gain >= 6.0, "{phase} degrees, {gain} dB");
}

/// Targets no gain can meet: the flag is not set, and the gains are the best found, not an error. (At the start pose
/// alone, the poses are not what is shown here.)
#[test]
fn targets_no_gain_meets_are_reported_not_met() {
    let entry = entry("single-axis");
    let cfg = with(&entry.config(), &["cycle.segment = []".into()]);
    let targets = Targets { phase_margin_deg: 89.0, gain_margin_db: 80.0, notch: true };
    let tuned = velocity_loops(entry, &cfg, &targets).unwrap();
    assert!(!tuned.met && !tuned.motors[0].met, "{tuned:?}");
}

/// A job cancelled before it starts ends with `Cancelled`, as the other analyses do.
#[test]
fn tuning_in_a_cancelled_job_ends_with_cancelled() {
    let entry = entry("single-axis");
    let cfg = entry.config();
    let cancelled = Arc::new(Progress::default());
    cancelled.cancel.store(true, Relaxed);
    let out = with_progress(&cancelled, || velocity_loops(entry, &cfg, &Targets::default()).map(|_| ()));
    assert_eq!(out.err(), Some(Cancelled));
}

/// A job cancelled from another thread once three steps of its progress are done (each measurement's step and the
/// runs it counts itself) ends with `Cancelled` before the job is through, and leaves nothing behind: the margins measured after it, on this thread and on another, are those measured before, to the bit
/// (as `analysis_threads::an_analysis_after_a_cancelled_one_gives_what_it_gave_before`).
#[test]
fn tuning_cancelled_mid_run_ends_with_cancelled_and_leaves_nothing_behind() {
    let entry = entry("single-axis");
    let cfg = entry.config();
    let before = format!("{:?}", velocity_loop_margins(entry, &cfg, &[]).unwrap());
    let job = Arc::new(Progress::default());
    let watcher = {
        let job = job.clone();
        std::thread::spawn(move || {
            while job.done.load(Relaxed) < 3 {
                std::thread::yield_now();
            }
            job.cancel.store(true, Relaxed);
        })
    };
    let out = with_progress(&job, || velocity_loops(entry, &cfg, &Targets::default()).map(|_| ()));
    watcher.join().unwrap();
    assert_eq!(out.err(), Some(Cancelled));
    assert!(job.done.load(Relaxed) < job.total.load(Relaxed));
    assert_eq!(format!("{:?}", velocity_loop_margins(entry, &cfg, &[]).unwrap()), before);
    let elsewhere =
        std::thread::scope(|s| s.spawn(|| format!("{:?}", velocity_loop_margins(entry, &cfg, &[]).unwrap())).join());
    assert_eq!(elsewhere.unwrap(), before);
}

/// A motor's notch at 0 Hz is none, so that the machine-wide switch can be on for one motor alone (what `tune` writes
/// on a machine of several motors): on the T-gantry with the notch on (60 Hz, 20 Hz wide, inside its loops' band),
/// both motors at 0 Hz have the margins of the notch off, to the bit, at every pose; with motor a alone at 0 Hz, motor
/// b's phase margin moves by more than 0.1 degrees and a's by less than b's (a's only through the belt that couples
/// them: measured 0.05 degrees at the start pose). The words `--set drive.a.notch_frequency_hz=0.0` are taken though
/// the config has no `[drive.a]` (`sim_components::set_config_text`).
#[test]
fn a_notch_at_zero_hertz_is_none_for_that_motor_alone() {
    let entry = entry("t-gantry");
    let off = entry.config();
    let ids: Vec<String> = (entry.build)(&off).unwrap().motors().iter().map(|m| m.id.to_string()).collect();
    let at_zero = |ids: &[String]| {
        let mut on = with(&off, &["effects.notch_filter = true".into()]);
        for id in ids {
            sim_components::set_config_text(entry, &mut on, &format!("drive.{id}.notch_frequency_hz=0.0")).unwrap();
        }
        velocity_loop_margins(entry, &on, &[]).unwrap()
    };
    let without = velocity_loop_margins(entry, &off, &[]).unwrap();
    assert_eq!(format!("{without:?}"), format!("{:?}", at_zero(&ids)));
    for ((pose, a), (_, b)) in without.iter().zip(&at_zero(&ids[..1])) {
        let moved = |k: usize| (a[k].phase_margin_deg - b[k].phase_margin_deg).abs();
        assert!(moved(1) > 0.1 && moved(0) < moved(1), "{pose}: {:?} against {:?}", a, b);
    }
}

/// The gains found hold the margins also with the friction off, as the shipped gains are judged
/// (`control::loops_keep_their_margins`): the T-gantry's friction-off pass is what stops its gain (0.04 left 33.0 degrees
/// at the left with Z down, 22 November 2026), where with friction as configured alone `tune` found some 0.049 (the
/// user guide's figure for it). Started at the shipped 0.029, the tuned config's margins measured by an independent
/// call with motor and guide friction off are at least 35 degrees and 6 dB for every motor, and no motor's gain is
/// above 0.11 (0.095 since the rotors have their brakes and the gearboxes their inertia, 0.045 before); with the friction-off pass taken out of `tune` they are not (about 33 degrees).
#[test]
fn the_gains_found_hold_their_margins_with_the_friction_off_too() {
    let entry = entry("t-gantry");
    let tuned = velocity_loops(entry, &entry.config(), &Targets { notch: false, ..Targets::default() }).unwrap();
    assert!(tuned.met, "{tuned:?}");
    let off = with(&tuned.config, &["effects.motor_friction = false".into(), "effects.guide_friction = false".into()]);
    for (pose, margins) in velocity_loop_margins(entry, &off, &[]).unwrap() {
        for (k, m) in margins.iter().enumerate() {
            assert!(
                m.stable() && m.phase_margin_deg >= 35.0 && m.gain_margin_db >= 6.0,
                "friction off, run '{pose}', motor {k}: {m:?}"
            );
        }
    }
    assert!(tuned.motors.iter().all(|m| m.after.kp < 0.11), "{:?}", tuned.motors);
}

/// A margin no loop can have, or one that lets a loop swing up, is refused before anything is measured.
#[test]
fn a_target_that_makes_no_sense_is_refused() {
    let entry = sim_machines::MACHINES[0];
    for (phase_margin_deg, gain_margin_db) in
        [(-5.0, 6.0), (90.0, 6.0), (f64::NAN, 6.0), (35.0, -1.0), (35.0, f64::INFINITY)]
    {
        let targets = Targets { phase_margin_deg, gain_margin_db, notch: false };
        let refused = velocity_loops(entry, &entry.config(), &targets).unwrap_err();
        assert_eq!(refused.key(), "error-config-invalid", "{targets:?}");
    }
}
