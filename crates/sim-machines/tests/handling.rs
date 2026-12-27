//! What the machine carries and whom it meets: contact with a person, a changed tool, several robots in one space
//! (`sim_components::{contact, tool_changer, cell}`), against hand calculations on the single axis.

use sim_components::analysis::{analyse_cycle, verdicts};
use sim_components::cell::Cell;
use sim_components::contact::{effective_mass, moving_places, study};
use sim_components::control::Command;
use sim_components::finding::{Finding, Findings};
use sim_components::{Sim, load_config, set_config_text};
use sim_core::{Config, MachineEntry};
use sim_machines::{find, line_parts};

fn axis() -> &'static MachineEntry {
    find("single-axis").unwrap()
}

/// The single axis' own config with `set` and `more` tables, `cycle` in place of its own.
fn axis_with(cycle: Option<&str>, more: &str, set: &[&str]) -> Config {
    let mut text = axis().default_config.replace("\r\n", "\n");
    if let Some(cycle) = cycle {
        // (A comment names the table too, so from the start of a line.)
        let from = text.find("\n[[cycle.segment]]").unwrap() + 1;
        let last = text.rfind("\n[[cycle.segment]]").unwrap() + 1;
        let to = text[last..].find("\n\n").map_or(text.len(), |end| last + end);
        text.replace_range(from..to, cycle);
    }
    let mut cfg = load_config(axis(), &format!("{text}\n{more}")).unwrap();
    // The drive train the hand calculations are written for.
    sim_core::testkit::HAND_DRIVE_TRAIN.iter().for_each(|v| cfg.set_text(v).unwrap());
    set.iter().for_each(|s| set_config_text(axis(), &mut cfg, s).unwrap());
    cfg
}

fn row<'a>(found: &'a Findings, quantity: &str, of: &str) -> &'a Finding {
    let row = found.rows.iter().find(|r| r.quantity == quantity && r.of == of);
    row.unwrap_or_else(|| panic!("{quantity} {of}: {:?}", found.rows))
}

/// Rotor 0.3e-4 kg m^2 behind 5:1 and the pulley 1e-4 kg m^2 on r = 0.0198944 m weigh (25 * 0.3e-4 + 1e-4) / r^2 =
/// 2.1476 kg along the belt, and the belt itself 0.08 kg/m * 2 * (1 + 2 * 0.15) m = 0.208 kg.
const DRIVE_KG: f64 = 8.5e-4 / (0.0198944 * 0.0198944) + 0.208;

/// The carriage's 4 kg, the payload's 2 kg and the drive's 2.356 kg hit together: 8.356 kg.
#[test]
fn what_hits_a_person_has_the_drives_inertia_in_it() {
    let cfg = axis_with(None, "", &[]);
    let machine = (axis().build)(&cfg).unwrap();
    let mass = effective_mass(machine.as_ref(), &[0.5], &[0.3]).unwrap();
    assert!((mass - 6.0 - DRIVE_KG).abs() < 1e-6, "{mass} {DRIVE_KG}");
}

/// Half of 4 kg moving and the load: 2 kg empty and 4 kg with the 2 kg part. A region of 4 kg, 10 kN/m and 10 N permits
/// 10 / sqrt(1e4 * 4/3) = 0.08660 m/s on the empty way and 10 / sqrt(1e4 * 2) = 0.07071 m/s on the loaded one, so that
/// the 0.8 m there and back take 9.238 + 11.314 s and the two dwells 0.2 s: 20.75 s. The axis runs at 1 m/s.
#[test]
fn a_cycle_held_to_the_permitted_speed_takes_that_long() {
    let region = "[[body_contact.region]]\nname = \"skin\"\nforce_n = 10.0\nstiffness_n_m = 1.0e4\nmass_kg = 4.0\n";
    let set = ["body_contact.mass=\"half\"", "body_contact.moving_mass_kg=4.0"];
    let found = study(axis(), &axis_with(None, region, &set)).unwrap();
    let speed = row(&found, "contact_speed", "skin");
    assert_eq!(speed.ok, Some(false));
    assert!((speed.value - 1.0).abs() < 0.05, "{speed:?}");
    let least = row(&found, "contact_least_speed", "skin").value;
    assert!((least - 0.070711).abs() < 1e-5, "{least}");
    let held = row(&found, "contact_held_time", "skin").value;
    assert!((held - 20.75).abs() < 0.2, "{held}");
    // A region that takes a hundred times the force is never exceeded, and the time is the cycle's own.
    let free = study(axis(), &axis_with(None, &region.replace("10.0", "1000.0"), &set)).unwrap();
    assert_eq!(row(&free, "contact_speed", "skin").ok, Some(true));
    let (held, own) = (row(&free, "contact_held_time", "skin").value, row(&free, "contact_cycle_time", "").value);
    assert!((held - own).abs() < 2e-3 && row(&free, "contact_time_over", "skin").value == 0.0, "{held} {own}");
}

/// The carriage's box goes as fast as the tool and weighs the same 8.356 kg, wherever it is hit.
#[test]
fn a_part_that_only_slides_hits_as_the_tool_does() {
    let machine = (axis().build)(&axis_with(None, "", &[])).unwrap();
    let parts = moving_places(machine.as_ref(), &[0.5], &[-0.3]);
    assert!(!parts.is_empty());
    for p in parts {
        assert!((p.speed - 0.3).abs() < 1e-6 && (p.mass - 6.0 - DRIVE_KG).abs() < 1e-4, "{p:?}");
    }
}

/// The SCARA (0.325 and 0.275 m) turning in its first joint alone at 2 rad/s: the elbow goes 0.65 m/s. Stretched out, the
/// tool goes 1.2 m/s on a circle of 0.6 m. An arm posed by its joints was refused before, though its tool point is known.
/// Bent back at 2.4 rad the elbow is further out than the tool, sqrt(0.325^2 + 0.275^2 + 2 * 0.325 * 0.275 cos 2.4) =
/// 0.22235 m from the axis, and goes faster.
#[test]
fn an_elbow_can_hit_faster_than_the_tool() {
    let arm = find("scara").unwrap();
    let machine = (arm.build)(&arm.config()).unwrap();
    let fastest = |pose: &[f64]| {
        let at = |p: &sim_components::contact::Moving| (p.at[0].hypot(p.at[1]), p.speed);
        moving_places(machine.as_ref(), pose, &[2.0, 0.0, 0.0, 0.0]).iter().map(at).collect::<Vec<_>>()
    };
    for (pose, reach) in [([0.0, 0.0, 0.05, 0.0], 0.6), ([0.0, 2.4, 0.05, 0.0], 0.325)] {
        let places = fastest(&pose);
        // Every place goes its distance from the axis times 2 rad/s.
        assert!(places.iter().all(|(r, v)| (v - 2.0 * r).abs() < 1e-6), "{places:?}");
        assert!(places.iter().any(|(r, _)| (r - 0.325).abs() < 1e-3), "{places:?}");
        assert!(places.iter().any(|(r, _)| (r - reach).abs() < 1e-3), "{places:?}");
        let tool = machine.scene_point(&pose).unwrap();
        let tool = tool[0].hypot(tool[1]);
        assert!((tool - if pose[1] == 0.0 { 0.6 } else { 0.22235 }).abs() < 1e-4, "{tool}");
    }
    let found = study(arm, &arm.config()).unwrap();
    let (tool, part) = (row(&found, "contact_speed", "neck"), row(&found, "contact_part_speed", "neck"));
    assert!(tool.value > 0.5 && part.value > tool.value, "{tool:?} {part:?}");
}

const TOOLED: &str = "[[cycle.segment]]\ntarget = [0.1]\ndwell_s = 0.0\npayload = false\ntool = \"gripper\"\n\
    [[cycle.segment]]\ntarget = [0.5]\ndwell_s = 0.05\npayload = true\n\
    [[cycle.segment]]\ntarget = [0.9]\ndwell_s = 0.05\npayload = false\n\
    [[cycle.segment]]\ntarget = [0.2]\ndwell_s = 0.0\npayload = false\ntool = \"\"";
const CHANGER: &str = "[tool_changer]\ncouple_s = 0.3\nmax_force_n = 60.0\nmax_moment_nm = 20.0\n[[tool_changer.tool]]\n\
    name = \"gripper\"\nmass_kg = 3.0\ncentre_m = [0.0, 0.0, -0.1]\ninertia_kgm2 = [0.0, 0.0, 0.0]\n\
    part_centre_m = [0.0, 0.0, -0.1]\n";

/// The axis carries nothing, then the tool's 3 kg, then the tool and the part's 2 kg: 4, 7 and 9 kg with the carriage, and
/// the drive's share. Coupling takes 0.3 s, and so does letting go: the cycle is 0.6 s longer than with none.
/// The most the coupling holds is at the loaded way's peak of 10 m/s^2: 5 kg * sqrt(9.80665^2 + 10^2) = 70.0 N, and 5 kg
/// * 10 m/s^2 * 0.1 m = 5 N m about its middle, which the force limit of 60 N does not allow and the 20 N m do.
#[test]
fn a_tool_taken_in_the_cycle_weighs_and_costs_time() {
    let cfg = axis_with(Some(TOOLED), CHANGER, &["start.pose=[0.2]", "effects.belt_stretch=false"]);
    let mut sim = Sim::new(axis(), &cfg).unwrap();
    sim.command(Command::StartCycle).unwrap();
    let mut seen: Vec<i64> = Vec::new();
    // (The count is 1 while the first pass runs.)
    while sim.control.cycle_passes() < 2 {
        sim.step();
        assert!(sim.time() < 20.0);
        let weight = effective_mass(sim.machine.as_ref(), &[0.5], &[1.0]).unwrap() - DRIVE_KG;
        // In grams, whole loads alone: between them the parts come on in steps of a twentieth.
        let weight = (weight * 1e3).round() as i64;
        if [4000, 7000, 9000].contains(&weight) && seen.last() != Some(&weight) {
            seen.push(weight);
        }
    }
    assert_eq!(seen, [4000, 7000, 9000, 7000, 4000]);
    let load = analyse_cycle(&mut Sim::new(axis(), &cfg).unwrap()).unwrap();
    let [force, moment] = load.tool_coupling.unwrap();
    assert!((force / 70.03 - 1.0).abs() < 0.05 && (moment / 5.0 - 1.0).abs() < 0.05, "{force} {moment}");
    let verdicts = verdicts(&cfg, &load).unwrap();
    let ok = |id: &str| verdicts.iter().find(|v| v.check == id).unwrap_or_else(|| panic!("{id}")).ok;
    assert!(!ok("tool-coupling-force") && ok("tool-coupling-moment"));
    let mut quick = cfg.clone();
    set_config_text(axis(), &mut quick, "tool_changer.couple_s=0.0").unwrap();
    let quick = analyse_cycle(&mut Sim::new(axis(), &quick).unwrap()).unwrap();
    assert!((load.duration - quick.duration - 0.6).abs() < 0.01, "{} {}", load.duration, quick.duration);
}

/// Two axes in line facing each other, the second turned by 180 degrees at `apart`; `more` is the file's rest.
fn facing(apart: f64, start: f64, more: &str) -> Findings {
    // Turned, the carriage would stand at y = +0.03 m; moved by -0.06 m it meets the other at y = -0.03 m.
    let robot = |name: &str, x: f64, y: f64, turn: f64, start: f64| {
        format!(
            "[[robot]]\nname = \"{name}\"\nmachine = \"single-axis\"\nset = [\"effects.belt_stretch=false\"]\n\
             base_m = [{x:?}, {y:?}, 0.0]\nturn_deg = {turn:?}\nstart_s = {start:?}\n"
        )
    };
    let text = format!(
        "time_s = 12.0\nmin_clearance_m = 0.1\n{}{}{more}",
        robot("left", 0.0, 0.0, 0.0, 0.0),
        robot("right", apart, -0.06, 180.0, start)
    );
    let folder = std::path::Path::new(".");
    Cell::parse(&text, &|m, c, s| line_parts(folder, m, c, s)).unwrap().study().unwrap()
}

/// The carriages (0.16 m long) stand at 0.15 m + x from their own zero. With the zeros 2.3 m apart they come within 2.3 -
/// 2 * 0.15 - 2 * 0.9 - 0.16 = 0.04 m where both are at 0.9 m; half a cycle apart one goes as the other comes, x1 + x2 =
/// 1.0 m, and they keep 2.3 - 0.3 - 1.0 - 0.16 = 0.84 m.
#[test]
fn the_clearance_of_two_robots_is_that_of_their_timing() {
    let together = facing(2.3, 0.0, "");
    let near = row(&together, "cell_clearance", "left / right");
    assert!((near.value - 0.04).abs() < 0.003 && near.ok == Some(false), "{near:?}");
    let period = row(&together, "cell_cycle_alone", "left").value;
    let at = row(&together, "cell_clearance_time", "left / right").value % period;
    // The first way of 0.8 m takes the time the cycle has beside its two dwells of 0.1 s, halved.
    let way = (period - 0.2) / 2.0;
    assert!(at > way - 0.05 && at < way + 0.11, "{at} {way}");
    assert!(
        together.notes.iter().any(|(key, arg)| *key == "cell-nearest-box" && arg == "left, 1"),
        "{:?}",
        together.notes
    );
    let apart = facing(2.3, period / 2.0, "");
    let far = row(&apart, "cell_clearance", "left / right");
    assert!((far.value - 0.84).abs() < 0.03 && far.ok == Some(true), "{far:?}");
}

/// 2.0 m apart the two would run 0.26 m into each other in the middle. A zone 0.5 m wide there lets one in at a time: they keep clear
/// of each other, and a cycle is as much longer as it waits.
#[test]
fn a_zone_keeps_two_robots_apart_and_costs_the_wait() {
    let zone = "[[zone]]\nname = \"middle\"\ncentre_m = [1.0, 0.0, 0.0]\nsize_m = [0.5, 1.0, 1.0]\n\
        robots = [\"left\", \"right\"]\n";
    assert!(row(&facing(2.0, 0.0, ""), "cell_clearance", "left / right").value < 0.0);
    let kept = facing(2.0, 0.0, zone);
    assert!(row(&kept, "cell_clearance", "left / right").value > 0.0);
    let waited = ["left", "right"].map(|name| {
        let (alone, with) = (row(&kept, "cell_cycle_alone", name).value, row(&kept, "cell_cycle", name).value);
        let waited = row(&kept, "cell_wait", &format!("{name}: middle")).value;
        assert!((with - alone - waited).abs() < 1e-6, "{name}: {with} {alone} {waited}");
        waited
    });
    assert!(waited[0] + waited[1] > 0.1, "{waited:?}");
}

/// The example cell: both robots work, wait for the zone between them, and keep their clearance.
#[test]
fn the_example_cell_runs() {
    let path = format!("{}/../../examples/cell.toml", env!("CARGO_MANIFEST_DIR"));
    let mut cell = sim_machines::load_cell(path.as_ref()).unwrap();
    let kept = cell.study().unwrap();
    assert!(kept.passed() && row(&kept, "cell_clearance", "left / right").value >= 0.02, "{:?}", kept.rows);
    assert!(row(&kept, "cell_wait", "right: tray").value > 0.0);
    // Without the zone they collide, as the README says.
    cell.zones.clear();
    assert!(!cell.study().unwrap().passed());
}

/// The two example files appended to the axis' config, as they say.
#[test]
fn the_examples_for_contact_and_tool_changer_run() {
    let example = |name: &str| {
        let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
        axis_with(None, &std::fs::read_to_string(path).unwrap(), &[])
    };
    let found = study(axis(), &example("contact.toml")).unwrap();
    // 2e6 Pa on 4e-4 m^2 are 800 N: the force of 200 N is the hand's limit. The leg has no pressure to judge.
    assert_eq!(found.rows.iter().filter(|r| r.quantity == "contact_speed").count(), 2);
    let open: Vec<&str> =
        found.notes.iter().filter(|n| n.0 == "contact-pressure-not-judged").map(|n| n.1.as_str()).collect();
    assert_eq!(open, ["leg"]);
    let load = analyse_cycle(&mut Sim::new(axis(), &example("tool-changer.toml")).unwrap()).unwrap();
    // At least the wide tool and the part at rest: 3.2 kg * 9.80665 m/s^2.
    assert!(load.tool_coupling.unwrap()[0] > 31.38, "{:?}", load.tool_coupling);
}

/// The turning task: 15 to 90 degrees is a turn of 75, 15 to 0 one of 15. A delta with a turning axis takes it, one without
/// says why not.
#[test]
fn the_example_of_a_turning_task_runs() {
    let path = format!("{}/../../examples/turning-task.toml", env!("CARGO_MANIFEST_DIR"));
    let task = sim_components::task::Task::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
    let on = |id: &str| sim_components::task::task_config(find(id).unwrap(), &find(id).unwrap().config(), &task);
    let turned = on("delta-d4").unwrap();
    let angles: Vec<f64> = turned
        .array("cycle.segment")
        .unwrap()
        .iter()
        .map(|s| s["target"].as_array().unwrap().last().and_then(|v| v.as_float()).unwrap().to_degrees())
        .collect();
    for asked in [15.0, 90.0, 0.0] {
        assert!(angles.iter().any(|a| (a - asked).abs() < 1e-9), "{asked}: {angles:?}");
    }
    assert_eq!(on("delta-d3").unwrap_err().key, "task-turn-missing");
}
