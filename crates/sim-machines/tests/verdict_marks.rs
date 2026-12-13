//! What the shipped machines' verdicts say beside their figures (`sim_components::marks`): where each limit comes from,
//! and what the config asks for that was not judged.

use sim_components::analysis::Verdict;
use sim_components::marks::{Origins, Source};
use sim_core::{Config, MachineEntry};
use sim_machines::MACHINES;

fn entry(id: &str) -> &'static MachineEntry {
    MACHINES.iter().copied().find(|e| e.id == id).unwrap()
}

/// The origins of the machine's shipped config, as `sim-cli verdicts` reads them.
fn origins(entry: &MachineEntry) -> (Origins, Config) {
    let named = entry.config();
    let resolved = sim_components::catalog::resolve(entry, &named).unwrap();
    (Origins::new(entry, entry.default_config, &named, &resolved).unwrap(), resolved)
}

fn source(entry: &MachineEntry, check: &'static str, motor: Option<usize>, limit: f64) -> Source {
    let (origins, resolved) = origins(entry);
    let machine = (entry.build)(&resolved).unwrap();
    let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
    origins.verdict(&Verdict { check, motor, value: 0.0, limit, ok: true }, &ids)
}

/// A machine's own check named no key, so its source was found by matching its limit against every rating's value: the
/// winder's torque at the full roll, whose limit is `drive.peak_torque_nm` ("[catalogue] 1FK2206-2AF at 400 V: 18 N m
/// maximum"), read "not stated", no rating being 18. Each check now names the values its limit comes from; a limit fixed
/// by what the check is (no slack at all) names none.
#[test]
fn a_machines_own_check_takes_the_source_of_the_values_its_limit_comes_from() {
    let winder = entry("winder");
    assert_eq!(source(winder, "torque-at-full-roll", Some(0), 18.0), Source::Catalogue);
    // The least web tension that keeps it flat: "[estimate] what the film may carry ... and the least tension".
    assert_eq!(source(winder, "web-slack", None, 1.0), Source::Estimate);
    assert_eq!(source(entry("overhead-crane"), "rope-min-tension", Some(2), 0.0), Source::Fixed);
}

/// Every key a machine's own check names is a value of its config (or of its motor's, or a number written in its
/// `[machine]`), and only a check whose limit is a fixed share or zero names none.
#[test]
fn every_own_check_names_values_of_its_config() {
    for entry in MACHINES {
        let resolved = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
        let machine = (entry.build)(&resolved).unwrap();
        for check in machine.rating_checks() {
            let seen = match check.motor {
                Some(k) => sim_components::catalog::motor_config(&resolved, machine.motors()[k].id).unwrap(),
                None => resolved.clone(),
            };
            for key in &check.limit_keys {
                assert!(
                    seen.get(key).is_ok() || key.starts_with("machine."),
                    "{}: {} names {key}",
                    entry.id,
                    check.check
                );
            }
            assert!(
                !check.limit_keys.is_empty() || check.limit == 0.0 || check.limit == 1.0,
                "{}: {} has the limit {} and names no value",
                entry.id,
                check.check,
                check.limit
            );
        }
    }
}

/// A catalogue gearbox whose row prints no thermal input speed n1N (Siemens' NRK) leaves the config's, the old
/// gearbox's ("[catalogue] WITTENSTEIN SP+ 100 MF ... 3100 r/min" on the delta picker), to judge the new one
/// (`gearbox-ratings-kept`). The maximum input speed and the radial load read "estimate" then; n1N read "catalogue".
#[test]
fn a_thermal_input_speed_kept_from_the_old_gearbox_is_an_estimate() {
    let entry = entry("delta-d3");
    let mut named = entry.config();
    named.set_text("parts.gearbox = \"NRK070-04-5\"").unwrap();
    let resolved = sim_components::catalog::resolve(entry, &named).unwrap();
    let origins = Origins::new(entry, entry.default_config, &named, &resolved).unwrap();
    assert_eq!(resolved.f64("ratings.gearbox_rated_input_speed_rpm").unwrap(), 3100.0);
    assert_eq!(origins.source("ratings.gearbox_rated_input_speed_rpm"), Source::Estimate);
    assert_eq!(origins.source("ratings.gearbox_max_input_speed_rpm"), Source::Estimate);
}

/// The single axis's motor is made up and its torques carry no tag ("Placeholder values" heads the file, not its
/// tables): "motor-peak" rests on values no tag names. `on_estimates`, which names the checks a run of the bands would
/// test (the `--bands` hint, the report, MCP's `on_estimates`), took only estimates and placeholders, and left it out.
#[test]
fn a_check_on_values_no_tag_names_is_among_those_the_bands_would_test() {
    let entry = entry("single-axis");
    let (origins, resolved) = origins(entry);
    let machine = (entry.build)(&resolved).unwrap();
    let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
    let peak = Verdict { check: "motor-peak", motor: Some(0), value: 0.5, limit: 1.0, ok: true };
    assert_eq!(origins.verdict(&peak, &ids), Source::NotStated);
    assert_eq!(sim_components::marks::on_estimates(&origins, &ids, [&peak]), ["motor-peak"]);
}
