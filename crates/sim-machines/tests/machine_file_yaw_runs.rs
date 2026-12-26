//! The belt's runs following a yawing gantry (`machine.span` yaw_lever_m, crates/sim-netlist): with the levers in the
//! H-bot's and the CoreXY's files the energy still closes, the kinetic energy of the runs' yaw (their Lagrange terms
//! in `runs_speed`, the lever's change with the head's place included) against the pulse of the standard suite.

use sim_core::Config;
use sim_machines::load_file;
use sim_netlist::Netlist;
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A file's config without losses (as `the_gantry_and_rotary_files_pass_the_standard_suite`), the yaw on.
fn lossless(name: &str, elastic: bool) -> Config {
    let shipped = load_file(&root().join("machines").join(name)).unwrap_or_else(|e| panic!("{e}"));
    // The gearboxes' drag and lost motion and the shafts' stiction lose energy as well.
    let mut cfg = sim_core::testkit::by_hand(shipped.config());
    for effect in [
        "belt_damping",
        "guide_friction",
        "load_dependent_friction",
        "motor_friction",
        "gearbox_efficiency",
        "torque_ripple",
        "tooth_meshing",
        "temperature",
        "holding_brake",
        "gearbox_backlash",
    ] {
        cfg.set_text(&format!("effects.{effect} = false")).unwrap();
    }
    for edit in [
        "gearbox.damping_nm_s_rad = 0.0",
        "hard_stop.damping_n_s_m = 0.0",
        "effects.gantry_yaw = true",
        "gantry.damping_nm_s_rad = 0.0",
        &format!("effects.belt_stretch = {elastic}"),
    ] {
        cfg.set_text(edit).unwrap();
    }
    cfg
}

/// The H-bot's and the CoreXY's runs along the bridge ride the yaw (their spans name a lever), and the energy keeps
/// within the suite's 0.1 % of what its pulse puts in, rigid and elastic. The lever's own terms are what closes it: a
/// run whose speed has the yaw but whose force terms lack the lever's change would drift.
#[test]
fn the_energy_closes_with_the_belts_runs_on_the_yaw() {
    for name in ["h-bot.toml", "corexy.toml"] {
        let cfg = lossless(name, true);
        let levers = Netlist::parse(&cfg).unwrap().spans.iter().filter(|s| s.yaw_lever.is_some()).count();
        assert_eq!(levers, 4, "{name}: spans with a lever");
        for elastic in [true, false] {
            let cfg = lossless(name, elastic);
            let machine = sim_netlist::build(&cfg).unwrap();
            let (drift, injected) = sim_core::testkit::energy_drift(machine.as_ref());
            println!("{name} elastic {elastic}: {drift} J of {injected} J");
            assert!(injected > 0.0 && drift < 1e-3 * injected, "{name}: {drift} J of {injected} J");
        }
    }
}
