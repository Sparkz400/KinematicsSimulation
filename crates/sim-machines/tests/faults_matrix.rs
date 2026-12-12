//! The matrix of faults (docs/development/fault-implementation-plan.md, Phase 7): every machine, every part and kind it lists
//! (`Machine::fault_parts` and the drive-side `inject::drive_parts`). At severity 0 the run is the healthy one to rounding; at
//! severity 1 the machine either refuses with a message of its own (never an unknown key) or builds and runs on with a finite state.
//! One test per machine, by its place in `MACHINES`; the slow ones are left out of the default profile (CONTRIBUTING).

use sim_components::{Sim, inject};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::MACHINES;

const RUN_S: f64 = 0.02;

fn with(entry: &MachineEntry, base: &Config, text: &str) -> Config {
    let mut cfg = base.clone();
    sim_components::set_config_text(entry, &mut cfg, text).unwrap();
    cfg
}

fn run(entry: &MachineEntry, cfg: &Config) -> Result<Vec<f64>, ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    sim.run(RUN_S, |_| {});
    Ok(sim.state.clone())
}

fn every_fault_of(entry: &'static MachineEntry) {
    // Every effect a part needs is switched on, so that the matrix tries it rather than the refusal for the switch.
    let mut base = entry.config();
    let probe = Sim::new(entry, &base).unwrap();
    let mut parts = probe.machine.fault_parts();
    parts.extend(inject::drive_parts(probe.machine.as_ref()));
    for part in &parts {
        if let Some(effect) = part.needs {
            let mut on = base.clone();
            // An effect the machine's values do not support (a brake with no torque) stays off: the part is refused for it below.
            if on.bool(&format!("effects.{effect}")).is_ok()
                && on.set_text(&format!("effects.{effect} = true")).is_ok()
                && Sim::new(entry, &on).is_ok()
            {
                base = on;
            }
        }
    }
    let healthy = run(entry, &base).unwrap();
    for part in &parts {
        for kind in &part.kinds {
            let name = format!("{}: {}/{kind}", entry.id, part.id);
            let spec = |severity: f64| {
                format!(r#"fault = [{{ part = "{}", kind = "{kind}", severity = {severity:?} }}]"#, part.id)
            };
            // Severity 0 changes nothing (a refusal may still say that a value is lacking). With a fault listed the controller plans
            // with a second copy of the machine; on the palletiser with its load-side scale that copy reads the state differently in
            // the last digits (2e-8 of a state of 6e-14 after 19 steps, noted in PROGRESS.md), so the bound is rounding, not a fault.
            if let Ok(zero) = run(entry, &with(entry, &base, &spec(0.0))) {
                let worst =
                    zero.iter().zip(&healthy).map(|(a, b)| (a - b).abs() / b.abs().max(1.0)).fold(0.0, f64::max);
                assert!(worst < 1e-9, "{name}: severity 0 differs by {worst}");
            }
            match run(entry, &with(entry, &base, &spec(1.0))) {
                Ok(state) => assert!(state.iter().all(|x| x.is_finite()), "{name}: not finite"),
                Err(ConfigError::Part(key, _)) => assert!(key.starts_with("error-fault-"), "{name}: {key}"),
                Err(e) => panic!("{name}: {e:?}"),
            }
        }
    }
}

macro_rules! per_machine {
    ($($test:ident $index:literal),*) => {
        $(#[test]
        fn $test() {
            every_fault_of(MACHINES[$index]);
        })*
        const PER_MACHINE_TESTS: usize = [$($index),*].len();
    };
}

per_machine!(machine_00 0, machine_01 1, machine_02 2, machine_03 3, machine_04 4, machine_05 5, machine_06 6,
    machine_07 7, machine_08 8, machine_09 9, machine_10 10, machine_11 11, machine_12 12, machine_13 13, machine_14 14,
    machine_15 15, machine_16 16, machine_17 17, machine_18 18, machine_19 19, machine_20 20, machine_21 21,
    machine_22 22, machine_23 23, machine_24 24, machine_25 25, machine_26 26, machine_27 27, machine_28 28,
    machine_29 29, machine_30 30, machine_31 31);

#[test]
fn every_machine_has_its_test() {
    assert_eq!(MACHINES.len(), PER_MACHINE_TESTS, "add or take out a `machine_NN` in `per_machine!`");
}
