//! Learning control on whole machines (`sim_components::learn`).

use sim_components::analysis::{analyse_cycle_with, verdicts};
use sim_components::learn::{Settings, Source, analysed, learn};
use sim_core::Config;
use sim_machines::find;

fn axis() -> (&'static sim_core::MachineEntry, Config) {
    let entry = find("single-axis").unwrap();
    (entry, entry.config())
}

/// The belt axis, ten passes. Learnt from the motor's encoder, that error falls to a tenth and less, and the tool keeps what
/// the belt gives; learnt at the tool, the tool's falls below that. The analysed cycle with the correction is as long as
/// before and its checks are judged.
#[test]
fn the_belt_axis_learns_what_its_source_sees() {
    let (entry, cfg) = axis();
    let run = |source| learn(entry, &cfg, Settings { source, ..Settings::default() }).unwrap();
    let (encoder, tool) = (run(Source::Encoder), run(Source::Tool));
    let (first, best) = (encoder.passes[0], encoder.passes[encoder.best]);
    assert!(best.rms[0] < 0.1 * first.rms[0]);
    assert!(best.rms[2] > 3.0 * best.rms[0], "the belt's stretch is left at the tool");
    assert!(tool.passes[tool.best].rms[2] < 0.5 * best.rms[2]);
    assert!(encoder.factor.iter().all(|f| f.1 <= 0.9));
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    let (before, after) = (analyse_cycle_with(&mut sim, false).unwrap(), analysed(entry, &cfg, &tool).unwrap());
    assert!((after.duration - before.duration).abs() < 1e-9);
    assert!(after.path_error_rms < 0.5 * before.path_error_rms);
    assert_eq!(verdicts(&cfg, &after).unwrap().len(), verdicts(&cfg, &before).unwrap().len());
}

/// A gain that makes the error grow at every corner is refused before a pass is run with it, and so is a cycle that does not
/// repeat.
#[test]
fn too_much_gain_and_a_cycle_that_changes_are_refused() {
    let (entry, cfg) = axis();
    let refused = |cfg: &Config, gain| learn(entry, cfg, Settings { gain, ..Settings::default() }).unwrap_err().key();
    assert_eq!(refused(&cfg, 2.5), "error-learn-unstable");
    // None, one that adds to the error, or one without end.
    for gain in [0.0, -0.7, f64::INFINITY] {
        let settings = Settings { gain, ..Settings::default() };
        assert_eq!(learn(entry, &cfg, settings).unwrap_err(), sim_core::ConfigError::Invalid("gain".into()), "{gain}");
    }
    let high = Settings { cutoff_hz: 1e9, ..Settings::default() };
    assert_eq!(learn(entry, &cfg, high).unwrap_err(), sim_core::ConfigError::Invalid("cutoff_hz".into()));
    let mut jitter = cfg.clone();
    jitter.set("effects.fieldbus_jitter", true.into()).unwrap();
    assert_eq!(refused(&jitter, 0.7), "error-learn-changing");
}

/// An arm whose first two joints and whose wrist turn: learning goes by all of them. Judged by the lift alone it swung the
/// joints up to 0.04 rad while the figure fell; now the correction stays at the size of the error, what the encoders
/// say of the tool's point shrinks, and the checks still pass.
#[test]
fn an_arm_is_judged_by_its_turning_joints_too() {
    let entry = find("scara").unwrap();
    let cfg = entry.config();
    let settings = Settings { passes: 5, ..Settings::default() };
    let l = learn(entry, &cfg, settings).unwrap();
    assert!(!l.angle);
    let (first, best) = (l.passes[0].rms[0], l.passes[l.best].rms[0]);
    assert!(best < 0.8 * first, "{first:e} {best:e}");
    let most = l.table.axes.iter().flatten().fold(0.0, |m: f64, x| m.max(x.abs()));
    assert!(most < 2e-3, "{most}");
    let load = analysed(entry, &cfg, &l).unwrap();
    let failed: Vec<_> = verdicts(&cfg, &load).unwrap().into_iter().filter(|v| !v.ok).collect();
    assert!(failed.is_empty(), "{failed:?}");
}
