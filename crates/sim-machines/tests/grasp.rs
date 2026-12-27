//! The gripper as a moving body (`sim_components::grasp`, effects.gripper_dynamics) on whole machines.

use sim_components::Sim;
use sim_components::analysis::{BUDGET_TOLERANCE, analyse_cycle, verdicts};
use sim_components::control::Command;
use sim_core::{Config, MachineEntry};
use std::path::Path;

fn file(name: &str) -> &'static MachineEntry {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(name);
    sim_machines::load_file(&path).unwrap_or_else(|e| panic!("{e}"))
}

fn portal(edits: &[&str]) -> (&'static MachineEntry, Config) {
    let entry = file("gripper-portal.toml");
    let mut cfg = entry.config();
    edits.iter().for_each(|e| cfg.set_text(e).unwrap());
    (entry, cfg)
}

/// The portal with its pneumatic jaws, and with cups on an ejector in their place: every check passes, the part neither
/// slips nor is put down off its place, and the energy budget closes with what the swinging part gives and takes.
#[test]
fn the_portal_with_a_gripper_passes_its_checks_with_jaws_and_with_cups() {
    // The cups of rubber give ten times as much as the fingers.
    let cups =
        ["gripper.kind = \"vacuum\"", "gripper.stiffness_lateral_n_m = 1e4", "gripper.stiffness_axial_n_m = 1e4"];
    for edits in [&[][..], &cups] {
        let (entry, cfg) = portal(edits);
        let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        let all = verdicts(&cfg, &load).unwrap();
        let of = |check: &str| all.iter().find(|v| v.check == check).unwrap().value;
        println!("slip {} m, placed {} m off", of("part-slip"), of("part-placed"));
        assert!(all.iter().all(|v| v.ok), "{:?}", all.iter().filter(|v| !v.ok).collect::<Vec<_>>());
        assert!(of("part-slip") == 0.0 && of("part-placed") > 0.0);
        assert_eq!(all.iter().any(|v| v.check == "gripper-hold"), !edits.is_empty());
        let budget = load.budget.unwrap();
        let open = budget.unaccounted().abs() / budget.supply;
        println!("{open} of {} J open", budget.supply);
        assert!(open < BUDGET_TOLERANCE, "{open}");
    }
}

/// A free carriage with a part on the give of its gripper, two masses on a spring: the belt axis, rigid (effects.belt_stretch
/// off) and without friction, its drive off. The carriage's 4 kg, 0.26 kg of belt and (0.3e-4 * 25 + 1e-4) / 0.02^2 = 2.125 kg
/// of rotor and pulley are 6.385 kg, the part 2 kg on 1e5 N/m: sqrt(1e5 (1 / 6.385 + 1 / 2)) = 256.25 1/s, a period of 24.520 ms.
/// It is the reaction on the carriage that shortens it: on a held one the part swings in 28.10 ms. Undamped it keeps on
/// swinging as wide over 0.4 s.
#[test]
fn a_free_carriage_and_its_part_swing_against_each_other() {
    let (gripper, _) = portal(&[]);
    let table = gripper.config();
    let entry = file("single-axis.toml");
    let mut text =
        entry.default_config.replacen("[effects]\n", "[effects]\ngripper_time = true\ngripper_dynamics = true\n", 1);
    text += "\n[gripper]\n";
    for (key, value) in table.get("gripper").unwrap().as_table().unwrap() {
        text += &format!("{key} = {value}\n");
    }
    let mut cfg = Config::parse(&text).unwrap();
    // The masses at the rotor the period is calculated with by hand.
    sim_core::testkit::HAND_DRIVE_TRAIN.iter().for_each(|v| cfg.set_text(v).unwrap());
    for change in [
        "gripper.part_centre_m = 0.0",
        "gripper.compliance_damping_ratio = 0.0",
        "gripper.friction_coefficient = 0.6",
        "gripper.piston_area_m2 = 1e-3",
        "mass.payload_kg = 2.0",
        "effects.belt_stretch = false",
        "effects.guide_friction = false",
        "effects.motor_friction = false",
        "effects.gearbox_efficiency = false",
        "effects.gearbox_drag = false",
        "effects.gearbox_lost_motion = false",
        "effects.torque_ripple = false",
        "effects.holding_brake = false",
        "effects.iron_loss = false",
    ] {
        cfg.set_text(change).unwrap();
    }
    let mut sim = Sim::new(entry, &cfg).unwrap();
    sim.command(Command::MoveTo(vec![0.9])).unwrap();
    sim.run(0.1, |_| {});
    sim.command(Command::Disable).unwrap();
    let speed = sim.signal_index("axis.x.velocity").unwrap();
    let (mut now, mut seen) = (Vec::new(), Vec::new());
    sim.run(0.4, |s| {
        s.sample(&mut now);
        seen.push((s.time(), now[speed]));
    });
    let seen = &seen[80..];
    let mean = seen.iter().map(|s| s.1).sum::<f64>() / seen.len() as f64;
    let up: Vec<f64> = seen.windows(2).filter(|w| w[0].1 < mean && w[1].1 >= mean).map(|w| w[1].0).collect();
    let period = (up[up.len() - 1] - up[0]) / (up.len() - 1) as f64;
    let wide = |part: &[(f64, f64)]| part.iter().map(|s| (s.1 - mean).abs()).fold(0.0, f64::max);
    let (first, last) = (wide(&seen[..800]), wide(&seen[seen.len() - 800..]));
    println!("{:.3} ms, {first:.4e} then {last:.4e} m/s", period * 1e3);
    assert!((period / 0.024520 - 1.0).abs() < 5e-3, "{period}");
    assert!(first > 1e-3 && (last / first - 1.0).abs() < 0.02, "{first} {last}");
}

/// Pads as slippery as 0.05 hold 2 * 0.05 * 57 N = 5.7 N, less than the part's 9.8 N: it falls out of the jaws, the
/// portal goes on without it, and "part-slip" says so.
#[test]
fn a_part_the_jaws_do_not_hold_is_lost() {
    let (entry, cfg) = portal(&["gripper.friction_coefficient = 0.05"]);
    let mut sim = Sim::new(entry, &cfg).unwrap();
    let share = sim.signal_index("payload").unwrap();
    sim.run(0.2, |_| {});
    let mut now = Vec::new();
    sim.sample(&mut now);
    assert!(sim.grasp.as_ref().unwrap().lost() && now[share] == 0.0);
    let load = analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    let slip = verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "part-slip").unwrap();
    assert!(!slip.ok && slip.value == sim_components::gripper::LIFTED, "{slip:?}");
}

/// Its signals, checks, switches and keys have a name in every language.
#[test]
fn the_gripper_s_names_are_there_in_every_language() {
    let (entry, cfg) = portal(&[]);
    let sim = Sim::new(entry, &cfg).unwrap();
    let mut keys: Vec<String> = sim
        .signal_infos()
        .into_iter()
        .filter(|s| s.id.starts_with("gripper."))
        .flat_map(|s| [s.owner_key, s.quantity_key])
        .collect();
    assert_eq!(keys.len(), 12);
    keys.extend(
        ["check-part-slip", "check-part-placed", "effect-gripper_time", "effect-gripper_dynamics"].map(String::from),
    );
    let table = cfg.get("gripper").unwrap().as_table().unwrap().clone();
    keys.extend(table.keys().filter(|k| *k != "kind").map(|k| format!("param-{k}")));
    for lang in sim_machines::LANGUAGES {
        let tr = sim_machines::translations(lang, entry);
        keys.iter().for_each(|key| assert!(tr.has(key), "no '{lang}' entry for '{key}'"));
    }
}
