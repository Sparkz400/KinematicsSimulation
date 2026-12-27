//! Wear (`sim_components::wear`, `wear.toml`): kinds that scale config values of any machine, and the maintenance slider that
//! sets them all at once. By hand where a value has a physical reading (friction, belt tension); for every machine and every
//! rule, that the plant the fault makes is the plant of the config with the values scaled by hand.

mod hand;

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

/// Faults of one part and kind from a config list and the slider layer, whatever their order: each scales the friction by its own
/// law 1 + 2 s (law 3 at severity 1), and two in force multiply. By hand at 0.5 m/s, against the healthy guide (or the slider alone):
/// 0.9 on top of the slider's 0.3 is 2.8 times the slider alone; a list `[0.9 from 0.3 s, 0.4 from 0]` is 1.8 times healthy at
/// 0.2 s and 2.8 x 1.8 = 5.04 at 0.4 s; a steady 0.6 with an intermittent 1.0 from 0.2 s (period 0.1 s, duty 0.5) is 2.2 x 3 = 6.6
/// in a burst (0.22 s) and the steady 2.2 between bursts (0.27 s), not healthy.
#[test]
fn faults_of_one_part_and_kind_in_a_config_layer_whatever_their_order() {
    let entry = find("single-axis").unwrap();
    let base = entry.config();
    let healthy = Sim::new(entry, &base).unwrap().machine.friction_curve(0, 0.5, 1.0)[0];
    let ratio = |texts: &[String], t: f64, reference: f64| {
        let mut sim = Sim::new(entry, &with(entry, &base, texts)).unwrap();
        sim.run(t, |_| {});
        sim.machine.friction_curve(0, 0.5, 1.0)[0] / reference
    };
    let slider = "maintenance.level = 0.3".to_string();
    let slider_alone = {
        let mut sim = Sim::new(entry, &with(entry, &base, std::slice::from_ref(&slider))).unwrap();
        sim.step();
        sim.machine.friction_curve(0, 0.5, 1.0)[0]
    };
    let on_slider = ratio(&[fault("friction", "lubrication_loss", 0.9), slider], 0.01, slider_alone);
    assert!((on_slider - 2.8).abs() < 1e-9, "{on_slider}, by hand 2.8");
    let list = r#"fault = [{ part = "friction", kind = "lubrication_loss", severity = 0.9, start_s = 0.3 },
        { part = "friction", kind = "lubrication_loss", severity = 0.4 }]"#;
    for (t, want) in [(0.2, 1.8), (0.4, 5.04)] {
        let got = ratio(&[list.into()], t, healthy);
        assert!((got - want).abs() < 1e-9, "list at {t} s: {got}, by hand {want}");
    }
    // The guide's own friction fault (law 5 at severity 1, 1 + 4 s): 2.6 at 0.2 s, 2.6 x 4.6 = 11.96 at 0.4 s.
    let guide = list.replace(r#"part = "friction", kind = "lubrication_loss""#, r#"part = "guide", kind = "friction""#);
    for (t, want) in [(0.2, 2.6), (0.4, 11.96)] {
        let got = ratio(std::slice::from_ref(&guide), t, healthy);
        assert!((got - want).abs() < 1e-9, "guide at {t} s: {got}, by hand {want}");
    }
    let bursts = r#"fault = [{ part = "friction", kind = "lubrication_loss", severity = 0.6 },
        { part = "friction", kind = "lubrication_loss", severity = 1.0, start_s = 0.2, pattern = "intermittent",
          period_s = 0.1, duty = 0.5 }]"#;
    for (t, want) in [(0.22, 6.6), (0.27, 2.2)] {
        let got = ratio(&[bursts.into()], t, healthy);
        assert!((got - want).abs() < 1e-9, "bursts at {t} s: {got}, by hand {want}");
    }
    // Two injected (`Sim::inject` marks them so) do not layer: the one with the latest start up to t is in force, whatever
    // the list's order: the 0.4 from 0 s alone at 0.2 s (1.8), the 0.9 from 0.3 s alone at 0.4 s (2.8, as on the slider).
    let injected =
        list.replace("start_s = 0.3", "start_s = 0.3, injected = true").replace("0.4 }", "0.4, injected = true }");
    for (t, want) in [(0.2, 1.8), (0.4, 2.8)] {
        let got = ratio(std::slice::from_ref(&injected), t, healthy);
        assert!((got - want).abs() < 1e-9, "injected at {t} s: {got}, by hand {want}");
    }
    let bad = with(entry, &base, &[injected.replace("injected = true }", "injected = 1 }")]);
    assert!(matches!(Sim::new(entry, &bad), Err(ConfigError::Type(key)) if key == "fault[0].injected"));
}

/// A belt that lost 60 % of its pretension at severity 1 has 1 + 0.5 (0.4 - 1) = 0.7 of it at severity 0.5: the section's
/// tension at rest on the level axis is its pretension, 250 N, and 175 N worn. (The tension a heavier load adds is not in this.)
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
    assert!((healthy - 250.0).abs() < 1.0, "{healthy} N");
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
            // Its named parts' values in and the names out, or they would write over the values scaled by hand.
            let mut base = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
            for part in ["motor", "gearbox", "drive", "belt", "axis"] {
                if base.get(&format!("parts.{part}")).is_ok() {
                    base.set_text(&format!("parts.{part} = \"\"")).unwrap();
                }
            }
            // With the effects the rule needs on, where the machine has them (a few are off as shipped).
            for effect in &rule.needs_any {
                if base.bool(&format!("effects.{effect}")).is_ok() {
                    base.set_text(&format!("effects.{effect} = true")).unwrap();
                }
            }
            let keys = rule.keys_in(&base);
            if keys.is_empty() || !rule.active(&base, None) {
                continue;
            }
            let mut by_hand = base.clone();
            for group in rule.groups() {
                let law = sim_components::inject::law(&base, &group.law).unwrap();
                for key in group.keys_in(&base, None) {
                    let was: Vec<f64> = base.f64s(&key).or_else(|_| base.f64(&key).map(|v| vec![v])).unwrap();
                    let list = base.get(&key).unwrap().is_array();
                    // (A ratio of 1 is a coupling, no gearbox that could be a wrong one: it stays.)
                    let coupling = |v: f64| rule.kind == "wrong_ratio" && v == 1.0;
                    let now: Vec<toml::Value> = was
                        .iter()
                        .map(|v| {
                            toml::Value::Float(if coupling(*v) {
                                *v
                            } else if group.mode == wear::Mode::Add {
                                v + law
                            } else {
                                v * law
                            })
                        })
                        .collect();
                    by_hand.set(&key, if list { toml::Value::Array(now) } else { now[0].clone() }).unwrap();
                }
            }
            // (Couplings alone: refused, nothing would change.)
            if rule.kind == "wrong_ratio" && keys.iter().all(|k| by_hand.get(k) == base.get(k)) {
                continue;
            }
            let Ok(mut expected) = Sim::new(entry, &by_hand) else { continue };
            let cfg = with(entry, &base, &[fault(&rule.part, &rule.kind, 1.0)]);
            let Ok(mut sim) = Sim::new(entry, &cfg) else {
                panic!("{}: {}/{} refused", entry.id, rule.part, rule.kind)
            };
            sim.step();
            // (What a machine keeps between steps outside its state, which the rebuilt plant is given, is the same.)
            expected.machine.set_memory(&sim.machine.memory());
            let torque: Vec<f64> = (0..sim.torque.len()).map(|i| 0.1 * (i as f64 + 1.0)).collect();
            let healthy = Sim::new(entry, &base).unwrap();
            // A small shake and a large one: a dead band (the play of a rack or of a locking) shows only when the shake is wider
            // than the band. And one the other way: a cylinder pushed out of its end sucks air in, pushed into it lets it out
            // through the cushion's bleed (by little: its chamber holds 9 mg of air).
            for amplitude in [1e-3, -1e-6, 0.05] {
                let state: Vec<f64> =
                    sim.state.iter().enumerate().map(|(i, x)| x + amplitude * ((i % 5) as f64 + 1.0)).collect();
                let fingerprint = |m: &dyn Machine| {
                    let mut out = vec![0.0; m.state_len()];
                    m.derivatives(&state, &torque, &mut out);
                    out.push(m.energy(&state));
                    m.signals(&state, &torque, &mut out);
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
                let was = fingerprint(healthy.machine.as_ref());
                if was.iter().zip(&want).any(|(h, w)| (h - w).abs() > 1e-9 * w.abs().max(1.0)) {
                    changed.insert((rule.part.clone(), rule.kind.clone()));
                }
            }
        }
    }
    for rule in wear::rules() {
        // The teeth's threshold is read where a jump is looked for after a step, not in the derivatives: `worn_teeth_jump_...`.
        if [("belt", "tooth_wear"), ("belt", "tooth_shear")].contains(&(rule.part.as_str(), rule.kind.as_str())) {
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

/// A refusal that names a switch names one the machine has: whoever follows it must not be told the switch does not exist (the
/// belt faults of a screw axis asked for `effects.belt_stretch`, which that machine's config refuses).
#[test]
fn a_refusal_names_only_switches_the_machine_has() {
    let mut wrong = Vec::new();
    for id in ["screw-axis", "overhead-crane", "disc-cam"] {
        let entry = find(id).unwrap();
        let cfg = entry.config();
        let mut switches: Vec<String> = sim_components::inject::fault_table(entry, &cfg)
            .unwrap()
            .into_iter()
            .filter_map(|row| row.refused.filter(|(key, _)| *key == "error-fault-needs-effect"))
            .flat_map(|(_, named)| named.split(" / ").map(str::to_owned).collect::<Vec<_>>())
            .collect();
        switches.sort();
        switches.dedup();
        for switch in switches {
            let set = sim_components::set_config_text(entry, &mut cfg.clone(), &format!("{switch} = true"));
            if let Err(e) = set {
                wrong.push(format!("{}: {switch}: {e:?}", entry.id));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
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
    let hand = machine_single_axis::HAND_VALUES.map(String::from);
    let warming = |extra: &[String]| warming(entry, &[&hand[..], extra].concat());
    let mut healthy = warming(&[]);
    let mut fouled = warming(&[fault("cooling", "fouling", 0.5)]);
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
    let (mut a, mut b) = (warming(&[]), warming(&[fault("cooling", "fouling", 1.0)]));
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

/// A worn guide, by hand: with the shipped law (5 times the friction at severity 1) severity 0.5 is 1 + 0.5 (5 - 1) = 3 times the
/// Coulomb, stiction and viscous friction of the guide as built, on the axis the part names (`guide.x`) only; `guide.z` at severity 1
/// is 5 times on the other; and a part the machine has no values for (`guide.q`) is refused.
#[test]
fn a_worn_guide_has_the_friction_of_the_law_on_its_own_axis_only() {
    let entry = find("t-gantry").unwrap();
    let base = entry.config();
    let healthy = Sim::new(entry, &base).unwrap();
    let curve = |sim: &Sim, axis: usize| sim.machine.friction_curve(axis, 0.3, 1.0);
    let part = |name: &str, severity: f64| {
        let text = format!(r#"fault = [{{ part = "{name}", kind = "friction", severity = {severity:?} }}]"#);
        let mut sim = Sim::new(entry, &with(entry, &base, &[text])).unwrap();
        sim.step();
        sim
    };
    let x = part("guide.x", 0.5);
    for k in 0..3 {
        assert!((curve(&x, 0)[k] - 3.0 * curve(&healthy, 0)[k]).abs() < 1e-12 * curve(&healthy, 0)[k].abs().max(1.0));
        assert_eq!(curve(&x, 1), curve(&healthy, 1), "the other guide is as built");
    }
    let z = part("guide.z", 1.0);
    for k in 0..3 {
        assert!((curve(&z, 1)[k] - 5.0 * curve(&healthy, 1)[k]).abs() < 1e-12 * curve(&healthy, 1)[k].abs().max(1.0));
    }
    assert_eq!(curve(&z, 0), curve(&healthy, 0));
    let q = r#"fault = [{ part = "guide.q", kind = "friction", severity = 1.0 }]"#.to_string();
    assert!(
        matches!(Sim::new(entry, &with(entry, &base, &[q])), Err(ConfigError::Part(key, _)) if key == "error-fault-needs-value")
    );
}

/// A move of the single axis (0.3 m, from where it stands) with the faults in `fault`: the sim after it, the load it measured and
/// the start pose.
fn move_with(fault: &str, extra: &[&str]) -> (Sim, sim_components::analysis::CycleLoad, f64) {
    let entry = find("single-axis").unwrap();
    let mut texts: Vec<String> = extra.iter().map(|s| s.to_string()).collect();
    texts.push(format!("fault = [{fault}]"));
    let mut sim = Sim::new(entry, &with(entry, &entry.config(), &texts)).unwrap();
    let start = sim.control.set_pos[0];
    let points = sim.plan_path(&[sim_components::path::Piece::Line(vec![start + 0.3])], false).unwrap();
    let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
    (sim, load, start)
}

fn carriage(sim: &Sim) -> f64 {
    let (mut pos, mut vel) = (vec![0.0; 1], vec![0.0; 1]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    pos[0]
}

/// A belt that parted mid-move (`belt`/`cut`: stiffness and damping 1e-4 of theirs, pretension 1e-6): it carries no tension, the
/// carriage is not driven and stays far behind its setpoint while the motor runs on as planned, and the energy the belt held is the
/// row `fault`.
#[test]
fn a_parted_belt_carries_no_tension_and_the_carriage_stays_behind() {
    let (healthy, ..) = move_with("", &[]);
    let (sim, load, start) = move_with(r#"{ part = "belt", kind = "cut", severity = 1.0, start_s = 0.15 }"#, &[]);
    let (done, behind) = (carriage(&healthy) - start, carriage(&sim) - start);
    assert!(done > 0.29 && behind < 0.6 * done, "{behind} m of {done} m");
    // It coasted to a stop on its friction, carried by what speed it had at the tear: it is at rest now.
    let (mut pos, mut vel) = (vec![0.0; 1], vec![0.0; 1]);
    sim.machine.tool_state(&sim.state, &mut pos, &mut vel);
    assert!(vel[0].abs() < 0.01, "{} m/s", vel[0]);
    let tension = signal(&sim, "belt.1.tension").abs().max(signal(&sim, "belt.2.tension").abs());
    // (What stiffness is left, 1e-4, still carries the stretch the motor winds on: some newtons against the 300 N it was tensioned to.)
    assert!(tension < 0.02 * 300.0, "{tension} N");
    let row = load.budget.unwrap().rows.iter().find(|r| r.id == "fault").map(|r| r.energy).unwrap();
    assert!(row > 0.0, "{row} J");
}

/// A seized guide (`guide`/`seized`, the Coulomb and stiction friction 1000 times): a drive that gives 15 N more than the guide's 15 N
/// Coulomb friction cannot move a carriage held by 15 kN: it travels a hundredth of its way, the drives trip on the following error.
#[test]
fn a_seized_guide_holds_the_carriage_and_the_drive_trips() {
    let (sim, _, start) = move_with(
        r#"{ part = "guide", kind = "seized", severity = 1.0, start_s = 0.0 }"#,
        &["effects.drive_monitoring = true"],
    );
    assert!(carriage(&sim) - start < 0.03, "{} m of 0.3", carriage(&sim) - start);
    assert!(sim.control.fault.is_some(), "the following error trips the drive");
}

/// Over-tightened by half at severity 1 (law 1.5), a belt at severity 0.5 is 1 + 0.5 (1.5 - 1) = 1.25 times as tense: 312.5 N of the
/// 250 N on the level axis at rest.
#[test]
fn an_over_tightened_belt_is_tense_by_the_law() {
    let entry = find("single-axis").unwrap();
    let base = with(entry, &entry.config(), &["geometry.incline_deg = 0.0".into()]);
    let mut sim = Sim::new(entry, &with(entry, &base, &[fault("belt", "over_tension", 0.5)])).unwrap();
    sim.run(0.5, |_| {});
    assert!((signal(&sim, "belt.1.tension") - 312.5).abs() < 1.0, "{} N", signal(&sim, "belt.1.tension"));
}

/// Every failure with no half (a parted belt, a seized joint, a sheared coupling) at severity 1 from the start, on every machine and
/// machine file whose config has the values and the effect it needs: the machine builds and runs 0.05 s on with a finite state,
/// not with a NaN from a stiffness made nearly zero.
#[test]
fn every_failure_builds_and_runs_where_the_machine_has_the_values() {
    let files = std::fs::read_dir(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines")).unwrap();
    let files: Vec<&'static MachineEntry> = files
        .map(|f| f.unwrap().path())
        .filter(|p| p.extension().is_some_and(|e| e == "toml"))
        .map(|p| sim_machines::load_file(&p).unwrap())
        .collect();
    let mut ran = std::collections::BTreeSet::new();
    for entry in MACHINES.iter().copied().chain(files) {
        for rule in wear::rules().iter().filter(|r| r.discrete) {
            let mut base = entry.config();
            for effect in &rule.needs_any {
                if base.bool(&format!("effects.{effect}")).is_ok() {
                    base.set_text(&format!("effects.{effect} = true")).unwrap();
                }
            }
            if !rule.active(&base, None) {
                continue;
            }
            let cfg = with(entry, &base, &[fault(&rule.part, &rule.kind, 1.0)]);
            let mut sim = match Sim::new(entry, &cfg) {
                Ok(sim) => sim,
                // The wrong gearbox under a stepper, whose field would tear it out of step: refused on purpose.
                Err(ConfigError::Part("error-fault-not-this-motor", _)) if rule.kind == "wrong_ratio" => continue,
                // Nor where every motor drives through a coupling, ratio 1.
                Err(ConfigError::Part("error-fault-needs-value", _)) if rule.kind == "wrong_ratio" => continue,
                Err(e) => panic!("{}: {}/{}: {e:?}", entry.id, rule.part, rule.kind),
            };
            sim.run(0.05, |_| {});
            assert!(sim.state.iter().all(|x| x.is_finite()), "{}: {}/{}", entry.id, rule.part, rule.kind);
            ran.insert((rule.part.clone(), rule.kind.clone()));
        }
    }
    for rule in wear::rules().iter().filter(|r| r.discrete) {
        assert!(ran.contains(&(rule.part.clone(), rule.kind.clone())), "{}/{} ran on no machine", rule.part, rule.kind);
    }
}

/// A failure has no half: seized at severity 0.4 leaves the guide as it was, at 0.5 it has the law's whole 1000 times the Coulomb and
/// stiction friction (1 + 1 (1000 - 1)), and a ramp from 0 to 1 over a second passes the middle at 0.5 s.
#[test]
fn a_failure_with_no_half_comes_whole_at_half_severity() {
    let entry = find("single-axis").unwrap();
    let healthy = Sim::new(entry, &entry.config()).unwrap();
    let curve = |severity: f64| {
        let mut sim = Sim::new(entry, &with(entry, &entry.config(), &[fault("guide", "seized", severity)])).unwrap();
        sim.step();
        sim.machine.friction_curve(0, 0.5, 1.0)
    };
    let h = healthy.machine.friction_curve(0, 0.5, 1.0);
    assert_eq!(curve(0.4), h);
    let whole = curve(0.5);
    assert!((whole[0] / h[0] - 1000.0).abs() < 1e-9 * 1000.0, "{whole:?} {h:?}");
    assert_eq!(whole[2], h[2], "the viscous friction is not what seizes");
    let ramp =
        r#"fault = [{ part = "guide", kind = "seized", severity = 1.0, start_s = 0.0, ramp_s = 1.0 }]"#.to_string();
    let mut sim = Sim::new(entry, &with(entry, &entry.config(), &[ramp])).unwrap();
    sim.run(0.45, |_| {});
    assert_eq!(sim.machine.friction_curve(0, 0.5, 1.0), h);
    sim.run(0.1, |_| {});
    assert!(sim.machine.friction_curve(0, 0.5, 1.0)[0] > 500.0 * h[0]);
}

/// The slider leaves out what would count a value twice or say the opposite: the guide's own friction law beside the lubrication loss,
/// a belt that hardens beside one that softens, one over-tightened beside one that lost pretension, and the failures with no half.
#[test]
fn the_slider_leaves_out_the_rules_that_contradict_or_double_another() {
    let entry = find("single-axis").unwrap();
    let sim = Sim::new(entry, &with(entry, &entry.config(), &["maintenance.level = 1.0".into()])).unwrap();
    let kinds: Vec<(&str, &str)> = sim.injection.faults.iter().map(|f| (f.part.as_str(), f.kind.as_str())).collect();
    for left_out in
        [("guide", "friction"), ("belt", "hardening"), ("belt", "over_tension"), ("belt", "cut"), ("guide", "seized")]
    {
        assert!(!kinds.contains(&left_out), "{left_out:?} in {kinds:?}");
    }
    assert!(kinds.contains(&("friction", "lubrication_loss")) && kinds.contains(&("belt", "softening")));
}

/// The single axis standing upright holding at 0.1 m (`belt_and_heat.rs`): the teeth climb out at W = c P / (1 + c L2 / (L1 + L2)) with
/// c = jump factor x teeth in mesh x pitch / radius = 6 for the shipped factor 2.4, P = 300 N, L2 / (L1 + L2) = 2.35 / 2.6. Worn teeth
/// (law 0.6 at severity 1): c = 3.6, W = 253.88 N, 25.889 kg; sheared (factor 0.15, teeth in mesh 0.5): c = 0.45, W = 95.97 N,
/// 9.786 kg. 2 % under, nothing jumps in a second of holding; 2 % over, the first jump ends one pitch on, -5 mm.
#[test]
fn worn_teeth_jump_at_the_pull_the_law_leaves_them() {
    let entry = find("single-axis").unwrap();
    let hold = |kind: &str, mass: f64, share: f64| {
        let texts = [
            "effects.belt_tooth_jump = true".to_string(),
            "effects.tooth_meshing = false".to_string(),
            "effects.torque_ripple = false".to_string(),
            "geometry.incline_deg = 90.0".to_string(),
            format!("mass.payload_kg = {}", share * mass - 4.0),
            fault("belt", kind, 1.0),
        ];
        let mut sim = Sim::new(entry, &with(entry, &hand::config(entry), &texts)).unwrap();
        let mut first = None;
        for _ in 0..16000 {
            sim.step();
            if first.is_none() && signal(&sim, "pulley.m.tooth_jumps") >= 1.0 {
                first = Some(signal(&sim, "pulley.m.tooth_slip"));
            }
        }
        first
    };
    // (The healthy teeth hold the 25.889 kg that worn ones let go: `belt_and_heat.rs`, 28.5765 kg.)
    assert_eq!(hold("tooth_wear", 25.889, 0.98), None);
    assert_eq!(hold("tooth_wear", 25.889, 1.02), Some(-0.005));
    assert_eq!(hold("tooth_shear", 9.786, 0.98), None);
    assert_eq!(hold("tooth_shear", 9.786, 1.02), Some(-0.005));
}

/// A worn piston seal adds the law's 0.02 l/(s bar) (oil: 0.01 l/(min bar)) to the cylinder's leak (add mode): the run with the fault is,
/// bit for bit, the run of the config with that leak, and not the tight cylinder's; a machine with no cylinder refuses it.
#[test]
fn a_worn_piston_seal_leaks_by_the_law() {
    seal_leaks("pneumatic-axis.toml", "seal_leak", "cylinder_z.seal_leak_c_dm3_s_bar = 0.02");
    seal_leaks("hydraulic-axis.toml", "oil_seal_leak", "cylinder_z.seal_leak_l_min_bar = 0.01");
}

fn seal_leaks(file: &str, kind: &str, key: &str) {
    let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(file);
    let entry = sim_machines::load_file(&file).unwrap();
    let run = |texts: &[String]| {
        let mut sim = Sim::new(entry, &with(entry, &entry.config(), texts)).unwrap();
        sim.run(0.3, |_| {});
        sim.state.clone()
    };
    let (tight, by_hand) = (run(&[]), run(&[key.to_string()]));
    let worn = run(&[fault("cylinder", kind, 1.0)]);
    assert!(tight != by_hand);
    assert_eq!(worn, by_hand);
    let single = find("single-axis").unwrap();
    let mut cfg = single.config();
    sim_components::set_config_text(single, &mut cfg, &fault("cylinder", kind, 1.0)).unwrap();
    assert!(matches!(Sim::new(single, &cfg), Err(ConfigError::Part(..))));
}

/// A forced tooth skip (`belt`/`tooth_skip`) on the single axis at rest: the first step after the fault begins counts one jump and the
/// belt has slipped one pitch (5 mm) over the pulley; the strain that puts into the belt is the fault's, not the machine's: by hand the
/// two sections of 0.25 m and 2.35 m at x = 0.1 m (span 0.15 m, stroke 1 m) with EA = 5e5 N take 1/2 EA p^2 (1/0.25 + 1/2.35) = 27.7 J
/// (a few per cent less: the slip feeds the belt by the pulley's rest length over its radius). The healthy axis never jumps.
#[test]
fn a_forced_tooth_skip_slips_the_belt_one_pitch_and_books_the_strain_it_puts_in() {
    let entry = find("single-axis").unwrap();
    let texts = |extra: &str| {
        let mut texts: Vec<String> =
            ["effects.belt_tooth_jump = true", "effects.tooth_meshing = false", "effects.torque_ripple = false"]
                .iter()
                .map(|t| t.to_string())
                .collect();
        texts.push(extra.to_string());
        texts
    };
    let mut healthy = Sim::new(entry, &with(entry, &machine_single_axis::hand_config(), &texts("fault = []"))).unwrap();
    healthy.run(0.2, |_| {});
    assert_eq!(signal(&healthy, "pulley.m.tooth_jumps"), 0.0);
    let skip = r#"fault = [{ part = "belt", kind = "tooth_skip", severity = 1.0, start_s = 0.01 }]"#;
    let mut sim = Sim::new(entry, &with(entry, &machine_single_axis::hand_config(), &texts(skip))).unwrap();
    sim.run(0.0099, |_| {});
    assert_eq!((signal(&sim, "pulley.m.tooth_jumps"), sim.fault_energy), (0.0, 0.0));
    while signal(&sim, "pulley.m.tooth_jumps") == 0.0 {
        sim.step();
    }
    assert_eq!(signal(&sim, "pulley.m.tooth_jumps"), 1.0);
    assert_eq!(signal(&sim, "pulley.m.tooth_slip").abs(), 0.005);
    let by_hand = 0.5 * 5e5 * 0.005f64.powi(2) * (1.0 / 0.25 + 1.0 / 2.35);
    assert!(
        sim.fault_energy > 0.93 * by_hand && sim.fault_energy < 1.01 * by_hand,
        "{} J, by hand {by_hand} J",
        sim.fault_energy
    );
    // Once: the energy it put in stays that, whatever the belt does after it.
    let booked = sim.fault_energy;
    sim.run(0.1, |_| {});
    assert_eq!(sim.fault_energy, booked);
}

/// The skip comes once as the severity passes 0.5, also for a fault that ramps, and a snapshot taken after it restores to a run that does
/// not skip a second time (the memory carries that it has): the restored run goes on bit for bit as the first did.
#[test]
fn a_restored_simulation_does_not_skip_a_second_time() {
    let entry = find("single-axis").unwrap();
    let texts = [
        "effects.belt_tooth_jump = true".to_string(),
        "effects.tooth_meshing = false".to_string(),
        "effects.torque_ripple = false".to_string(),
        r#"fault = [{ part = "belt", kind = "tooth_skip", severity = 1.0, start_s = 0.01, ramp_s = 0.05 }]"#
            .to_string(),
    ];
    let cfg = with(entry, &entry.config(), &texts);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    // Past the middle of the ramp (0.035 s): the skip is made; the ramp goes on to 0.06 s.
    sim.run(0.04, |_| {});
    let snapshot = sim.snapshot();
    let mut other = Sim::new(entry, &cfg).unwrap();
    other.restore(&snapshot).unwrap();
    sim.run(0.05, |_| {});
    other.run(0.05, |_| {});
    let bits = |s: &Sim| s.state.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&sim), bits(&other));
    assert_eq!(sim.fault_energy, other.fault_energy);
}

/// A cable that snaps (`cable.1`/`snap`, the planar cable robot with its stretch on and massless cables) holds no tension from then on and
/// takes its strain energy out of the machine: by hand 1/2 T^2 l / EA for the tension T it held and its length l, EA = 1e5 N; the platform,
/// no longer held by it, leaves its place.
#[test]
fn a_snapped_cable_holds_nothing_and_its_strain_is_the_fault_row() {
    let entry = find("cable-planar").unwrap();
    let texts = [
        "effects.cable_stretch = true".to_string(),
        "cable.mass_per_m_kg = 0.0".to_string(),
        r#"fault = [{ part = "cable.1", kind = "snap", severity = 1.0, start_s = 0.05 }]"#.to_string(),
    ];
    let mut sim = Sim::new(entry, &with(entry, &entry.config(), &texts)).unwrap();
    let before = |sim: &Sim| (signal(sim, "cable.1.tension"), signal(sim, "cable.1.length"));
    sim.run(0.0499, |_| {});
    let (tension, length) = before(&sim);
    assert!(tension > 10.0 && sim.fault_energy == 0.0, "{tension} N, {} J", sim.fault_energy);
    sim.run(0.0003, |_| {});
    assert_eq!(signal(&sim, "cable.1.tension"), 0.0);
    let by_hand = 0.5 * tension * tension * length / 1e5;
    assert!(
        (sim.fault_energy + by_hand).abs() < 0.02 * by_hand,
        "{} J booked, by hand {by_hand} J (T {tension} N, l {length} m)",
        sim.fault_energy
    );
    let healthy = {
        let mut sim = Sim::new(entry, &with(entry, &entry.config(), &texts[..2])).unwrap();
        sim.run(0.3, |_| {});
        sim.state.clone()
    };
    sim.run(0.3, |_| {});
    let away = sim.state.iter().zip(&healthy).take(2).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!(away > 0.01, "the platform moved {away} m from where the whole machine holds it");
}

/// A shaft, a joint and a guide that seize while the machine runs come to rest, and what the drives go on supplying is all
/// accounted for. By hand for the crank's joint: 1000 N m over 0.01 rad/s on 0.024 kg m^2 is a rate of 4.2e6 1/s at rest, 66
/// in a sub-step of 15.6 us, where the integrator (RK4) holds 2.78: before the step was cut finer for it, the joint
/// trembled and booked 0.4 of the supply as losses nobody had supplied.
#[test]
fn a_seized_part_comes_to_rest_and_loses_only_what_it_is_given() {
    for (id, part) in [("single-axis", "gearbox"), ("slider-crank", "joint"), ("screw-axis", "guide")] {
        let entry = find(id).unwrap();
        let from = format!(r#"fault = [{{ part = "{part}", kind = "seized", severity = 1.0, start_s = 0.2 }}]"#);
        let mut sim = Sim::new(entry, &with(entry, &entry.config(), &[from])).unwrap();
        let budget = sim_components::analysis::analyse_cycle(&mut sim).unwrap().budget.unwrap();
        let off = budget.unaccounted() / budget.supply;
        assert!(off.abs() < sim_components::analysis::BUDGET_TOLERANCE, "{id}: {off:e} of {} J", budget.supply);
    }
}
