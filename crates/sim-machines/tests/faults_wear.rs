//! Wear (`sim_components::wear`, `wear.toml`): kinds that scale config values of any machine, and the maintenance slider that
//! sets them all at once. By hand where a value has a physical reading (friction, belt tension); for every machine and every
//! rule, that the plant the fault makes is the plant of the config with the values scaled by hand.

use sim_components::{Sim, wear};
use sim_core::{Config, ConfigError, Machine, MachineEntry};
use sim_machines::{MACHINES, find};

fn with(entry: &MachineEntry, base: &Config, texts: &[String]) -> Config {
    let mut cfg = base.clone();
    for t in texts {
        sim_components::set_config_text(entry, &mut cfg, t).unwrap();
    }
    cfg
}

fn fault(part: &str, kind: &str, severity: f64) -> String {
    format!(r#"fault = [{{ part = "{part}", kind = "{kind}", severity = {severity:?} }}]"#)
}

fn signal(sim: &Sim, id: &str) -> f64 {
    let infos = sim.machine.signal_infos();
    let at = infos.iter().position(|s| s.id == id).unwrap_or_else(|| panic!("no signal {id}"));
    let mut out = Vec::new();
    sim.machine.signals(&sim.state, &sim.torque, &mut out);
    out[at]
}

/// The friction force at 0.5 m/s of the single axis's guide, with the shipped law 3 at severity 1: at severity 0.5 it is
/// 1 + 0.5 (3 - 1) = 2 times the healthy guide's (Coulomb, stiction and viscous alike), and the motor's own friction by the same
/// factor (its Coulomb torque is a key the rule finds too).
#[test]
fn lost_lubrication_doubles_the_friction_at_half_severity() {
    let entry = find("single-axis").unwrap();
    let base = entry.config();
    let healthy = Sim::new(entry, &base).unwrap();
    let mut worn = Sim::new(entry, &with(entry, &base, &[fault("friction", "lubrication_loss", 0.5)])).unwrap();
    worn.step();
    for speed in [0.01, 0.5, 1.0] {
        let (w, h) = (worn.machine.friction_curve(0, speed, 1.0), healthy.machine.friction_curve(0, speed, 1.0));
        for k in 0..3 {
            assert!((w[k] - 2.0 * h[k]).abs() <= 1e-12 * h[k].abs().max(1.0), "{speed} {k}: {w:?} {h:?}");
        }
    }
}

/// A belt that lost 60 % of its pretension at severity 1 has 1 + 0.5 (0.4 - 1) = 0.7 of it at severity 0.5: the section's
/// tension at rest on the level axis is its pretension, 300 N, and 210 N worn. (The tension a heavier load adds is not in this.)
#[test]
fn a_belt_that_lost_pretension_is_tense_by_what_is_left_of_it() {
    let entry = find("single-axis").unwrap();
    let base = with(entry, &entry.config(), &["geometry.incline_deg = 0.0".into()]);
    let rest = |extra: &[String]| {
        let mut sim = Sim::new(entry, &with(entry, &base, extra)).unwrap();
        sim.run(0.5, |_| {});
        signal(&sim, "belt.1.tension")
    };
    let (healthy, worn) = (rest(&[]), rest(&[fault("belt", "pretension_loss", 0.5)]));
    assert!((healthy - 300.0).abs() < 1.0, "{healthy} N");
    assert!((worn / healthy - 0.7).abs() < 2e-3, "{worn} N against {healthy} N");
}

/// The machine a wear fault makes is the machine of the config with the values scaled by hand, on every machine the rule
/// applies to: the same derivatives and energy, bit for bit, at a state shaken from the rest state, and not those of the healthy one
/// somewhere (a rule that changes nothing anywhere is a dead one). Severity 1, so the factor is the law's own.
#[test]
fn every_wear_rule_makes_the_plant_of_the_config_with_its_values_scaled() {
    let mut changed = std::collections::BTreeSet::new();
    // The machines of the crates and the machine files of `machines/` (a rack and a screw portal are among those).
    let files = std::fs::read_dir(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines")).unwrap();
    let files: Vec<&'static MachineEntry> = files
        .map(|f| f.unwrap().path())
        .filter(|p| p.extension().is_some_and(|e| e == "toml"))
        .map(|p| sim_machines::load_file(&p).unwrap_or_else(|e| panic!("{p:?}: {e}")))
        .collect();
    for entry in MACHINES.iter().copied().chain(files) {
        for rule in wear::rules() {
            // With the effects the rule needs on, where the machine has them (a few are off as shipped).
            let mut base = entry.config();
            for effect in &rule.needs_any {
                if base.bool(&format!("effects.{effect}")).is_ok() {
                    base.set_text(&format!("effects.{effect} = true")).unwrap();
                }
            }
            let keys = rule.keys_in(&base);
            if keys.is_empty() || !rule.effect_on(&base) {
                continue;
            }
            let factor = sim_components::inject::law(&base, &rule.law).unwrap();
            let mut by_hand = base.clone();
            for key in &keys {
                let scaled: Vec<f64> = base.f64s(key).or_else(|_| base.f64(key).map(|v| vec![v])).unwrap();
                let list = base.get(key).unwrap().is_array();
                let values: Vec<toml::Value> = scaled.iter().map(|v| toml::Value::Float(v * factor)).collect();
                by_hand.set(key, if list { toml::Value::Array(values) } else { values[0].clone() }).unwrap();
            }
            let Ok(mut expected) = Sim::new(entry, &by_hand) else { continue };
            let cfg = with(entry, &base, &[fault(&rule.part, &rule.kind, 1.0)]);
            let Ok(mut sim) = Sim::new(entry, &cfg) else {
                panic!("{}: {}/{} refused", entry.id, rule.part, rule.kind)
            };
            sim.step();
            // (What a machine keeps between steps outside its state, which the rebuilt plant is given, is the same.)
            expected.machine.set_memory(&sim.machine.memory());
            let state: Vec<f64> =
                sim.state.iter().enumerate().map(|(i, x)| x + 1e-3 * ((i % 5) as f64 + 1.0)).collect();
            let torque: Vec<f64> = (0..sim.torque.len()).map(|i| 0.1 * (i as f64 + 1.0)).collect();
            let fingerprint = |m: &dyn Machine| {
                let mut out = vec![0.0; m.state_len()];
                m.derivatives(&state, &torque, &mut out);
                out.push(m.energy(&state));
                out
            };
            let (got, want) = (fingerprint(sim.machine.as_ref()), fingerprint(expected.machine.as_ref()));
            assert_eq!(got.len(), want.len(), "{}: {}/{}", entry.id, rule.part, rule.kind);
            for (i, (g, w)) in got.iter().zip(&want).enumerate() {
                assert!(
                    (g - w).abs() <= 1e-9 * w.abs().max(1.0),
                    "{}: {}/{} [{i}] {g} against {w}",
                    entry.id,
                    rule.part,
                    rule.kind
                );
            }
            let healthy = fingerprint(Sim::new(entry, &base).unwrap().machine.as_ref());
            if healthy.iter().zip(&want).any(|(h, w)| (h - w).abs() > 1e-9 * w.abs().max(1.0)) {
                changed.insert((rule.part.clone(), rule.kind.clone()));
            }
        }
    }
    for rule in wear::rules() {
        // A rack's backlash is a dead band the shaken state sits inside: its derivatives do not see its width.
        if (rule.part.as_str(), rule.kind.as_str()) == ("rack", "backlash_growth") {
            continue;
        }
        assert!(
            changed.contains(&(rule.part.clone(), rule.kind.clone())),
            "{}/{} changes no machine",
            rule.part,
            rule.kind
        );
    }
}

/// Where the model does not read the values (its effect is off) or the config has none, the fault is refused with the switch or
/// the keys named, not left without effect.
#[test]
fn wear_is_refused_where_nothing_would_change() {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    sim_components::set_config_text(entry, &mut cfg, &fault("friction", "lubrication_loss", 1.0)).unwrap();
    let error = Sim::new(entry, &cfg).err().expect("refused");
    assert!(matches!(error, ConfigError::Part("error-fault-needs-effect", _)), "{error:?}");
    let mut cfg = entry.config();
    sim_components::set_config_text(entry, &mut cfg, &fault("screw", "preload_loss", 1.0)).unwrap();
    let error = Sim::new(entry, &cfg).err().expect("refused");
    assert!(matches!(error, ConfigError::Part("error-fault-needs-value", _)), "{error:?}");
}

/// The slider at 0.5 sets every kind of wear the machine has values for to severity 0.5: the plant is the one of the same
/// faults listed one by one, and the machine without wear (level 0) is the healthy one.
#[test]
fn the_maintenance_slider_sets_every_kind_of_wear_at_once() {
    let entry = find("single-axis").unwrap();
    let base = entry.config();
    let slider = Sim::new(entry, &with(entry, &base, &["maintenance.level = 0.5".into()])).unwrap();
    let kinds: Vec<(String, String)> =
        slider.injection.faults.iter().map(|f| (f.part.clone(), f.kind.clone())).collect();
    for want in [("friction", "lubrication_loss"), ("belt", "pretension_loss"), ("gearbox", "backlash_growth")] {
        assert!(kinds.contains(&(want.0.to_string(), want.1.to_string())), "{kinds:?}");
    }
    assert!(slider.injection.faults.iter().all(|f| f.severity == 0.5));
    let listed: Vec<String> =
        kinds.iter().map(|(p, k)| format!(r#"{{ part = "{p}", kind = "{k}", severity = 0.5 }}"#)).collect();
    let one_by_one = with(entry, &base, &[format!("fault = [{}]", listed.join(", "))]);
    let (mut a, mut b) = (slider, Sim::new(entry, &one_by_one).unwrap());
    a.step();
    b.step();
    for speed in [0.2, 0.9] {
        assert_eq!(a.machine.friction_curve(0, speed, 1.0), b.machine.friction_curve(0, speed, 1.0));
    }
    assert_eq!(
        a.state.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
        b.state.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
    );
    let none = Sim::new(entry, &with(entry, &base, &["maintenance.level = 0.0".into()])).unwrap();
    assert!(none.injection.is_empty());
}

/// A neglected machine (the slider at 1) builds and runs on every machine and machine file, with the state finite after a
/// quarter second: wear that makes a machine unbuildable or unstable is a bug of the rule, not of the machine.
#[test]
fn a_fully_neglected_machine_builds_and_runs_everywhere() {
    let files = std::fs::read_dir(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines")).unwrap();
    let files: Vec<&'static MachineEntry> = files
        .map(|f| f.unwrap().path())
        .filter(|p| p.extension().is_some_and(|e| e == "toml"))
        .map(|p| sim_machines::load_file(&p).unwrap())
        .collect();
    for entry in MACHINES.iter().copied().chain(files) {
        let cfg = with(entry, &entry.config(), &["maintenance.level = 1.0".into()]);
        let mut sim = Sim::new(entry, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
        sim.run(0.25, |_| {});
        assert!(sim.state.iter().all(|x| x.is_finite()), "{}", entry.id);
    }
}

/// Neglect costs energy: a cycle of the single axis at the slider's 0.5 draws more from the supply than the well kept one
/// (friction doubles, the belt loses 30 % of its pretension, the gearbox loses 5 % efficiency).
#[test]
fn a_neglected_cycle_draws_more_from_the_supply() {
    let entry = find("single-axis").unwrap();
    let supply = |level: f64| {
        let cfg = with(entry, &entry.config(), &[format!("maintenance.level = {level:?}")]);
        let mut sim = Sim::new(entry, &cfg).unwrap();
        sim_components::analysis::analyse_cycle(&mut sim).unwrap().budget.unwrap().supply
    };
    let (kept, worn) = (supply(0.0), supply(0.5));
    assert!(worn > 1.05 * kept, "{worn} J against {kept} J");
}

fn warming(entry: &MachineEntry, extra: &[String]) -> Sim {
    let mut texts = vec!["effects.part_heating = true".to_string()];
    texts.extend_from_slice(extra);
    Sim::new(entry, &with(entry, &entry.config(), &texts)).unwrap()
}

/// Fouled cooling at severity 0.5 with the shipped law 1.5 makes every part's thermal resistance 1 + 0.5 (1.5 - 1) = 1.25 times
/// the config's (the single axis's gearbox: 1.5 K/W to 1.875 K/W) and its time constant with it (1200 s to 1500 s: the heat
/// capacity R tau stays). The first step's rise is (1 - exp(-dt / tau)) R P of the loss P that step ended with.
#[test]
fn fouled_cooling_raises_the_thermal_resistance_and_slows_the_warming_by_the_same_factor() {
    let entry = find("single-axis").unwrap();
    let mut healthy = warming(entry, &[]);
    let mut fouled = warming(entry, &[fault("cooling", "fouling", 0.5)]);
    healthy.step();
    fouled.step();
    for (h, f) in healthy.heated.iter().zip(&fouled.heated) {
        assert!((f.resistance - 1.25 * h.resistance).abs() < 1e-12, "{} {}", f.resistance, h.resistance);
        assert!((f.time_constant - 1.25 * h.time_constant).abs() < 1e-9);
        // The plant is the same, so the loss is: only the way it warms the part differs.
        assert_eq!(f.loss_power, h.loss_power);
        let want = (1.0 - (-fouled.dt / f.time_constant).exp()) * f.resistance * f.loss_power;
        assert!((f.rise - want).abs() <= 1e-12 * want.abs().max(1e-9), "{} against {want}", f.rise);
    }
    assert!(fouled.heated.iter().any(|f| f.loss_power > 0.0));
    // Far on, the settled rise is R P: 1.25 times the healthy one for the same loss.
    let (mut a, mut b) = (warming(entry, &[]), warming(entry, &[fault("cooling", "fouling", 1.0)]));
    for _ in 0..200 {
        a.step();
        b.step();
    }
    for (h, f) in a.heated.iter().zip(&b.heated) {
        assert!((f.resistance - 1.5 * h.resistance).abs() < 1e-12);
        assert!(f.rise > 0.0 && f.rise < f.resistance * f.loss_power * 1.0001);
    }
}

#[test]
fn fouled_cooling_is_refused_where_no_part_warms_and_it_ends_with_the_ramp_reversed() {
    let entry = find("single-axis").unwrap();
    let off = with(entry, &entry.config(), &[fault("cooling", "fouling", 0.5)]);
    assert!(matches!(Sim::new(entry, &off), Err(ConfigError::Part(key, _)) if key == "error-fault-needs-effect"));
    // A fault that ends (a pulse of 0.1 s, on for the first half of each) gives the resistance back, the factor undone by its inverse.
    let mut sim = warming(
        entry,
        &[r#"fault = [{ part = "cooling", kind = "fouling", severity = 1.0, pattern = "intermittent", period_s = 0.1, duty = 0.5 }]"#.into()],
    );
    let r0 = warming(entry, &[]).heated[0].resistance;
    let mut seen = Vec::new();
    for at in [0.03, 0.07, 0.13, 0.17] {
        while sim.time() < at {
            sim.step();
        }
        seen.push(sim.heated[0].resistance / r0);
    }
    for (got, want) in seen.iter().zip([1.5, 1.0, 1.5, 1.0]) {
        assert!((got - want).abs() < 1e-9, "{seen:?}");
    }
}

/// The age of the machine instead of a level: severity = (hours / life)^shape, the life 20 000 h and the shape 1 shipped. 10 000 h
/// is 0.5; with the shape 2 it is 0.25; more than the life is 1; the two ways of saying it together are refused.
#[test]
fn the_slider_takes_operating_hours_for_a_level() {
    let entry = find("single-axis").unwrap();
    let level = |texts: &[&str]| -> Result<f64, ConfigError> {
        let texts: Vec<String> = texts.iter().map(|s| s.to_string()).collect();
        let cfg = with(entry, &entry.config(), &texts);
        Ok(Sim::new(entry, &cfg)?.injection.faults[0].severity)
    };
    assert_eq!(level(&["maintenance.hours = 10000.0"]).unwrap(), 0.5);
    assert_eq!(level(&["maintenance.hours = 10000.0", "maintenance.wear_exponent = 2.0"]).unwrap(), 0.25);
    assert_eq!(level(&["maintenance.hours = 10000.0", "maintenance.life_hours = 40000.0"]).unwrap(), 0.25);
    assert_eq!(level(&["maintenance.hours = 90000.0"]).unwrap(), 1.0);
    assert!(
        Sim::new(entry, &with(entry, &entry.config(), &["maintenance.hours = 0.0".into()]))
            .unwrap()
            .injection
            .is_empty()
    );
    for bad in [
        &["maintenance.hours = 1.0", "maintenance.level = 0.5"][..],
        &["maintenance.hours = -1.0"][..],
        &["maintenance.hours = 1.0", "maintenance.life_hours = 0.0"][..],
        &["maintenance.hours = 1.0", "maintenance.wear_exponent = 0.0"][..],
    ] {
        assert!(level(bad).is_err(), "{bad:?}");
    }
    // With the parts warming, the cooling is among what ages.
    let aged = warming(entry, &["maintenance.hours = 10000.0".into()]);
    assert!(aged.injection.faults.iter().any(|f| f.part == "cooling" && f.severity == 0.5));
}

/// A snapshot taken while the cooling is fouled, restored into a simulation that is not: the parts keep the resistance they had,
/// and the next step does not apply the factor a second time.
#[test]
fn a_restored_simulation_keeps_the_fouling_it_was_taken_with() {
    let entry = find("single-axis").unwrap();
    let mut a = warming(entry, &[fault("cooling", "fouling", 0.5)]);
    a.run(0.05, |_| {});
    let want: Vec<f64> = a.heated.iter().map(|h| h.resistance).collect();
    let snapshot = a.snapshot();
    let mut b = warming(entry, &[fault("cooling", "fouling", 0.5)]);
    b.restore(&snapshot).unwrap();
    b.step();
    let got: Vec<f64> = b.heated.iter().map(|h| h.resistance).collect();
    assert_eq!(got, want);
}
