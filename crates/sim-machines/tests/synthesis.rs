//! The search from a task to a machine (`sim_components::synthesis`), against optima known by hand or by trying all.

mod hand;

use sim_components::catalog;
use sim_components::design::{retuned_for, sized};
use sim_components::synthesis::{Design, Effort, Parts, design};
use sim_components::task::{Task, task_config};
use sim_components::why::standing;
use sim_core::{Config, MachineEntry};
use sim_machines::find;

fn found(task: &Task, entry: &'static MachineEntry, cfg: &Config, motors: &[&str], effort: Effort) -> Design {
    let parts = Parts {
        supplies: &|_: &Config| vec!["400v"],
        wanted: &|article: &str| motors.contains(&article),
        gearboxes: None,
        prices: None,
    };
    design(task, &[(entry, cfg.clone())], &parts, effort, &|_| {}).unwrap()
}

/// The best pulley of a belt axis: for a move that takes its time, the motor's torque is a (r m + J / r) with the
/// rotor's inertia J and the mass m, least at r = sqrt(J / m), and with it the copper loss, the only one here (nothing
/// rubs, and what the mass is given it gives back). So the most economical pulley is that one, whatever the motor.
#[test]
fn the_most_economical_pulley_of_a_belt_axis_is_the_root_of_inertia_over_mass() {
    let entry = find("single-axis").unwrap();
    let mut cfg = hand::config(entry);
    let keep =
        ["effects.torque_limit", "effects.payload", "effects.torque_feedforward", "effects.velocity_feedforward"];
    for (path, value) in cfg.clone().leaves() {
        if path.starts_with("effects.") && value.as_bool() == Some(true) && !keep.contains(&path.as_str()) {
            cfg.set_text(&format!("{path} = false")).unwrap();
        }
    }
    let mass = 0.05;
    for set in [
        "gearbox.ratio = 1.0",
        "gearbox.inertia_at_input_kgm2 = 0.0",
        "pulley.inertia_kgm2 = 1e-9",
        "mass.carriage_kg = 0.05",
        "mass.payload_kg = 0.0",
    ] {
        cfg.set_text(set).unwrap();
    }
    // The copper loss alone: the drives' own (25 W and 10 W/A) would flatten the optimum below what the search resolves.
    for set in ["cabinet.drive_loss_idle_w = 0.0", "cabinet.drive_loss_w_per_a = 0.0"] {
        sim_components::set_config_text(entry, &mut cfg, set).unwrap();
    }
    let motor = "1FK2104-5AF";
    let parts = catalog::Parts { motor, supply: "400v", ..Default::default() };
    let inertia = catalog::with_named(entry, &cfg, &parts).unwrap().f64("motor.rotor_inertia_kgm2").unwrap();
    let task = Task::parse("pick = [0.0, 0.0, 0.0]\nplace = [0.3, 0.0, 0.0]\n[origin]\nsingle-axis = [0.3]\n").unwrap();
    let effort = Effort { sets: 60, best: 6, random: 1, steps: 24, bands: false, ..Effort::default() };
    let result = found(&task, entry, &cfg, &[motor], effort);
    let best = &result.all[result.proposals.expect("a pulley that passes")[2]];
    let hand = (inertia / mass).sqrt();
    assert!((best.sizes[0].1 / hand - 1.0).abs() < 0.03, "{:?} against {hand}", best.sizes);
    // And the search moved there: the shipped pulley is 20 mm.
    assert!(hand > 0.03 && best.standing.energy < 0.9 * result.all[0].standing.energy);
}

const JOB: &str =
    "pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\nlift_m = 0.025\ndwell_s = 0.035\npayload_kg = 1.0\n";

/// Two dimensions of the three-arm delta free, the others fixed: the most economical one found is at most 1 % worse than the best of all
/// 9 x 9 sizes tried one by one, with a fifth of the runs.
#[test]
fn two_dimensions_are_found_as_well_as_by_trying_all() {
    let entry = find("delta-d3").unwrap();
    let fixed = "[sizes]\n\"geometry.platform_radius_m\" = 0.05\n\"geometry.base_radius_m\" = 0.2\n\"geometry.upper_arm_m\" = [0.25, 0.65]\n\"geometry.forearm_m\" = [0.6, 1.4]\n";
    let task = Task::parse(&format!("{JOB}{fixed}")).unwrap();
    let cfg = catalog::resolve(entry, &entry.config()).unwrap();
    let motor = "1FK2105-4AF";
    // The drive the search puts to the motor: its printed loss is in the energy.
    let drive = catalog::paired_drive(motor, "400v");
    let tried: Vec<(f64, f64)> = (0..81).map(|k| (0.25 + 0.05 * (k % 9) as f64, 0.6 + 0.1 * (k / 9) as f64)).collect();
    let runs = std::thread::scope(|scope| {
        let jobs: Vec<_> = tried
            .chunks(11)
            .map(|sizes| {
                let (cfg, task) = (&cfg, &task);
                scope.spawn(move || {
                    let one = |(upper, fore): (f64, f64)| {
                        let sizes =
                            [("geometry.upper_arm_m".to_string(), upper), ("geometry.forearm_m".to_string(), fore)];
                        let sized = retuned_for(entry, cfg, sized(entry, cfg, &sizes).ok()?).ok()?;
                        let mut with = task_config(entry, &sized, task).ok()?;
                        for part in [
                            format!("motor = {motor:?}"),
                            "motor_supply = \"400v\"".into(),
                            format!("drive = {drive:?}"),
                        ] {
                            with.set_text(&format!("parts.{part}")).ok()?;
                        }
                        standing(entry, &with).ok().filter(|s| s.passes())
                    };
                    sizes.iter().filter_map(|s| one(*s)).map(|s| s.energy).collect::<Vec<f64>>()
                })
            })
            .collect();
        jobs.into_iter().flat_map(|j| j.join().unwrap()).collect::<Vec<f64>>()
    });
    let all = runs.iter().copied().fold(f64::INFINITY, f64::min);
    let effort = Effort { sets: 200, best: 5, random: 2, steps: 8, bands: false, ..Effort::default() };
    let result = found(&task, entry, &cfg, &[motor], effort);
    let saving = result.all[result.proposals.unwrap()[2]].standing.energy;
    // At the pace the sizes were tried at: driven faster, the drives' losses run for a shorter time.
    let at_pace = result.all.iter().filter(|p| p.pace == 1.0 && p.standing.passes());
    let best = at_pace.min_by(|a, b| a.standing.energy.total_cmp(&b.standing.energy)).unwrap();
    let energy = best.standing.energy;
    println!("{} runs pass, best {all}; found {energy} at {:?} of {}", runs.len(), best.sizes, result.all.len());
    assert!(runs.len() > 20 && energy < 1.01 * all && saving <= energy, "{saving}, {energy} against {all}");
}

/// A task the shipped machine does: what the search proposes does it too and is no worse at any of the three goals.
/// The same call gives the same answer.
#[test]
fn a_design_is_never_worse_than_the_machine_that_does_the_task_already() {
    let entry = find("delta-d3").unwrap();
    let task = Task::parse(&format!("{JOB}cycle_time_s = 0.75\n")).unwrap();
    let cfg = entry.config();
    let motor = "1FK2105-4AF";
    let mut shipped = task_config(entry, &cfg, &task).unwrap();
    // With the drive the search puts to the motor: its printed loss is in the energy.
    let drive = catalog::paired_drive(motor, "400v");
    for part in [format!("motor = {motor:?}"), "motor_supply = \"400v\"".into(), format!("drive = {drive:?}")] {
        shipped.set_text(&format!("parts.{part}")).unwrap();
    }
    let own = standing(entry, &shipped).unwrap();
    assert!(own.passes() && own.duration < 0.75, "{own:?}");
    let effort = Effort { sets: 60, best: 3, random: 1, steps: 3, bands: false, ..Effort::default() };
    let run = || found(&task, entry, &cfg, &[motor, "1FK2104-6AF"], effort);
    let result = run();
    let [light, fast, saving] = result.proposals.unwrap().map(|i| &result.all[i]);
    let same = result.all.iter().find(|p| p.motor == motor).unwrap();
    assert!(light.weight <= same.weight && fast.standing.duration <= own.duration);
    assert!(saving.standing.energy <= own.energy + 1e-9, "{:?} {own:?}", saving.standing);
    for p in [light, fast, saving] {
        assert!(p.meets(&task), "{:?}", p.standing);
        // Opened as a machine it does what was said of it.
        assert_eq!(standing(entry, &p.config).unwrap(), p.standing);
    }
    let again = run();
    assert_eq!(again.proposals, result.proposals);
    assert_eq!(again.all.len(), result.all.len());
}

/// A cycle no machine keeps, and a task beyond every reach: no proposal, but the nearest ones with what they miss, or why
/// every size was ruled out.
#[test]
fn a_task_no_machine_can_do_says_what_fails() {
    let entry = find("delta-d3").unwrap();
    let effort = Effort { sets: 40, best: 2, random: 0, steps: 1, bands: false, ..Effort::default() };
    let task = Task::parse(&format!("{JOB}cycle_time_s = 0.2\n")).unwrap();
    let hasty = found(&task, entry, &entry.config(), &["1FK2104-5AF"], effort);
    assert!(hasty.proposals.is_none() && hasty.front.is_empty());
    let near: Vec<_> = hasty.near.iter().map(|i| &hasty.all[*i].standing).collect();
    println!("{near:?}");
    assert!(!near.is_empty() && near.iter().all(|s| !s.passes() || s.duration > 0.2), "{near:?}");
    // One of everything tried runs, and says how long it takes.
    assert!(hasty.all.iter().any(|p| p.standing.passes()));
    let far = Task::parse("pick = [-3.0, 0.0, 0.0]\nplace = [3.0, 0.0, 0.0]\n").unwrap();
    let out = found(&far, entry, &entry.config(), &["1FK2104-5AF"], effort);
    assert!(out.all.is_empty() && out.proposals.is_none());
    assert_eq!(out.ruled_out.iter().map(|(_, n)| n).sum::<usize>(), 40, "{:?}", out.ruled_out);
}

/// A room too low for the machine as shipped: a smaller one is found that fits it, or none is proposed.
#[test]
fn a_proposal_fits_the_room() {
    let entry = find("delta-d3").unwrap();
    let room = "mount = \"free\"\n[space]\ncentre_m = [0.0, 0.0, 0.45]\nsize_m = [1.5, 1.5, 1.1]\n";
    let task = Task::parse(&format!("{JOB}{room}")).unwrap();
    let effort = Effort { sets: 1000, best: 2, random: 0, steps: 0, bands: false, ..Effort::default() };
    let result = found(&task, entry, &entry.config(), &["1FK2105-4AF"], effort);
    let light = &result.all[result.proposals.unwrap_or_else(|| {
        panic!("{:?} {:?}", result.ruled_out, result.all.iter().map(|p| (&p.sizes, &p.standing)).collect::<Vec<_>>())
    })[0]];
    assert!(light.config.f64s("space.size_m").is_ok() && light.standing.passes());
    println!("{:?} {:?}", light.sizes, result.ruled_out);
    assert!(light.sizes[0].1 < 0.4 || light.sizes[1].1 < 0.95, "{:?}", light.sizes);
    assert!(result.ruled_out.iter().any(|(key, _)| key == "check-fits-space"), "{:?}", result.ruled_out);
}
