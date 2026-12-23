//! A task on a machine: the room it is given, its jobs' order and its place in the working range (`task`, `space`,
//! `screen`, `order`).

use sim_components::order::{Goal, Grid, best_order, best_place};
use sim_components::screen::screen;
use sim_components::task::{Mount, Task, task_config};
use sim_components::why::standing;
use sim_components::{Sim, analysis, set_config_text, space};
use sim_core::Config;
use sim_machines::find;

const TASK: &str =
    "pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\nlift_m = 0.025\ndwell_s = 0.035\npayload_kg = 1.0\n";

fn on_delta(task: &Task) -> Config {
    let entry = find("delta-d3").unwrap();
    task_config(entry, &entry.config(), task).unwrap()
}

#[test]
fn a_task_file_names_the_key_that_is_wrong() {
    let refused = |more: &str| Task::parse(&format!("{TASK}{more}")).unwrap_err();
    assert_eq!(refused("[space]\ncentre_m = [0, 0, 0]"), "space.size_m: missing");
    assert_eq!(refused("[space]\ncentre_m = [0, 0, 0]\nsize_m = [1, 0, 1]"), "space.size_m: above 0");
    assert_eq!(refused("[[forbidden]]\nname = \"post\"\nwidth = 1"), "forbidden.width: not a key of a task");
    assert_eq!(refused("mount = \"loose\""), "mount: \"free\" or a table with at_m");
    assert_eq!(refused("[mount]\nat_m = [0, 0, 1]\nturn_deg = 30"), "mount.turn_deg: a multiple of 90");
    assert_eq!(refused("[[job]]\npick = [0, 0, 0]\nplace = [0, 0, 0]"), "job, pick: one of them");
    // Two jobs at 60 parts a minute are a cycle of 2 s.
    let two = "rate_per_min = 60\n[[job]]\npick = [0, 0, 0]\nplace = [1, 0, 0]\n[[job]]\npick = [0, 1, 0]\nplace = [1, 1, 0]\n";
    let task = Task::parse(two).unwrap();
    assert_eq!((task.jobs().len(), task.cycle_time_s), (2, Some(2.0)));
}

/// The machine stands 0.9 m above and 0.1 m beside the task's zero, turned by a quarter turn: the task's point (0.2, 0,
/// 0) is then at Rz(-90) ((0.2, 0, 0) - (0, 0.1, 0.9)) = Rz(-90) (0.2, -0.1, -0.9) = (-0.1, -0.2, -0.9) for its tool, and
/// a post of 0.1 x 0.3 m beside it lies across.
#[test]
fn a_mounted_and_turned_machine_sees_the_task_turned_the_other_way() {
    let mut task = Task::parse(TASK).unwrap();
    (task.pick, task.place) = ([0.2, 0.0, 0.0], [-0.1, 0.0, 0.0]);
    task.mount = Mount::At([0.0, 0.1, 0.9], std::f64::consts::FRAC_PI_2);
    task.forbidden = vec![("post".into(), sim_core::Aabb { centre: [0.5, 0.1, 0.0], size: [0.1, 0.3, 1.0] })];
    let cfg = on_delta(&task);
    let target = cfg.array("cycle.segment").unwrap()[0]["target"].as_array().unwrap().clone();
    let target: Vec<f64> = target.iter().map(|v| v.as_float().unwrap()).collect();
    for (got, hand) in target.iter().zip([-0.1, -0.2, -0.9]) {
        assert!((got - hand).abs() < 1e-12, "{target:?}");
    }
    let post = &sim_components::collision::obstacles(&cfg).unwrap()[0];
    for (got, hand) in post.aabb.centre.iter().zip([0.0, -0.5, -0.9]) {
        assert!((got - hand).abs() < 1e-12, "{post:?}");
    }
    assert_eq!(post.aabb.size, [0.3, 0.1, 1.0]);
}

/// The room of the delta over its cycle, 10 mm larger on every side, passes "fits-space" with those 10 mm left (its
/// joints give way by less than a millimetre on the way); 20 mm narrower it fails by the 10 mm it sticks out.
#[test]
fn the_room_a_machine_needs_is_what_it_takes_over_its_cycle() {
    let entry = find("delta-d3").unwrap();
    let mut cfg = on_delta(&Task::parse(TASK).unwrap());
    let machine = (entry.build)(&cfg).unwrap();
    let (low, high) = space::footprint(machine.as_ref(), &cfg, 40).unwrap().unwrap();
    // The forearms reach down to the platform at the pick; the arms swing out beyond the base's 0.2 m.
    assert!(high[0] - low[0] > 0.8 && high[2] - low[2] > 0.8, "{low:?} {high:?}");
    let centre: [f64; 3] = std::array::from_fn(|i| (low[i] + high[i]) / 2.0);
    for (spare, ok) in [(0.01, true), (-0.01, false)] {
        let size: [f64; 3] = std::array::from_fn(|i| high[i] - low[i] + 2.0 * spare);
        for (key, value) in [("centre_m", centre), ("size_m", size)] {
            set_config_text(entry, &mut cfg, &format!("space.{key} = {value:?}")).unwrap();
        }
        let load = analysis::analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
        let verdict = analysis::verdicts(&cfg, &load).unwrap().into_iter().find(|v| v.check == "fits-space").unwrap();
        assert!((verdict.value - spare).abs() < 2e-3 && verdict.ok == ok, "{verdict:?}");
    }
}

/// The rigid model's time is the cycle's, its RMS torque comes within a tenth of the simulated one: near enough to
/// sort by, which is all it is for.
#[test]
fn the_rigid_screen_comes_near_the_simulated_cycle() {
    let entry = find("delta-d3").unwrap();
    let cfg = on_delta(&Task::parse(TASK).unwrap());
    let screened = screen((entry.build)(&cfg).unwrap().as_mut(), &cfg).unwrap();
    let load = analysis::analyse_cycle(&mut Sim::new(entry, &cfg).unwrap()).unwrap();
    assert!((screened.time - load.duration).abs() < 0.02, "{} {}", screened.time, load.duration);
    let rated = cfg.f64("drive.rated_torque_nm").unwrap();
    for (rigid, motor) in screened.rms.iter().zip(&load.motors) {
        assert!(
            (rigid * rated - motor.rms_torque).abs() < 0.1 * motor.rms_torque,
            "{rigid} {}",
            motor.rms_torque / rated
        );
    }
}

/// Six parts from a row of picks to a row of places, given in an order that goes back and forth: the order found is
/// faster, by as much as the ways between the jobs got shorter, and every part still goes from its pick to its place.
#[test]
fn jobs_in_a_bad_order_are_put_in_a_good_one() {
    let entry = find("delta-d3").unwrap();
    let mut task = Task::parse(TASK).unwrap();
    let job = |k: usize| ([-0.05, 0.06 * k as f64 - 0.15, 0.0], [0.05, 0.06 * ((k * 5) % 6) as f64 - 0.15, 0.0]);
    (task.pick, task.place) = job(0);
    task.more = [3, 1, 5, 2, 4].map(job).to_vec();
    let cfg = on_delta(&task);
    let found = best_order(entry, &cfg).unwrap();
    assert!(found.proven && found.after < found.before - 1e-3, "{} {}", found.before, found.after);
    let (before, after) = (standing(entry, &cfg).unwrap(), standing(entry, &found.config).unwrap());
    let saved = before.duration - after.duration;
    assert!((saved - (found.before - found.after)).abs() < 0.02, "{saved} {} {}", found.before, found.after);
    let pairs = |cfg: &Config| {
        let targets: Vec<(String, bool)> = (cfg.array("cycle.segment").unwrap().iter())
            .map(|s| (s["target"].to_string(), s["payload"].as_bool().unwrap()))
            .collect();
        let n = targets.len();
        let mut out: Vec<(String, String)> = (0..n)
            .filter(|i| targets[*i].1 && !targets[(i + n - 1) % n].1)
            .map(|i| {
                let place = (1..n).map(|k| &targets[(i + k) % n]).find(|t| !t.1).unwrap();
                (targets[i].0.clone(), place.0.clone())
            })
            .collect();
        out.sort();
        out
    };
    assert_eq!(pairs(&cfg), pairs(&found.config));
    // In the best order already: as it is.
    let again = best_order(entry, &found.config).unwrap();
    assert!(again.after >= found.after - 1e-9);
}

/// A task that looks the same from each of the three arms (three ways from a rim inwards, a third of a turn apart),
/// 0.2 m aside on the three-arm delta: by symmetry the place where its motors work least lies on the machine's axis. The
/// search finds it within its last step, though the energy is flat there: 0.6 % less than 0.2 m aside.
#[test]
fn a_symmetric_task_lands_in_the_middle_of_the_delta() {
    let entry = find("delta-d3").unwrap();
    let mut task = Task::parse(TASK).unwrap();
    let job = |k: usize| {
        let (s, c) = (k as f64 * std::f64::consts::TAU / 3.0).sin_cos();
        let at = |r: f64| [0.1 + r * c, 0.2 + r * s, 0.0];
        (at(0.2), at(0.05))
    };
    ((task.pick, task.place), task.more) = (job(0), vec![job(1), job(2)]);
    let cfg = on_delta(&task);
    let grid = Grid { across: 5, up: 1, turns: 1, simulated: 4 };
    let found = best_place(entry, &cfg, Goal::Energy, grid).unwrap();
    let best = &found.places[found.best];
    assert!((best.shift[0] + 0.1).hypot(best.shift[1] + 0.2) < 0.03, "{:?}", best.shift);
    let (before, after) = (found.places[0].run.as_ref().unwrap(), best.run.as_ref().unwrap());
    assert!(after.energy < before.energy, "{before:?} {after:?}");
    assert_eq!(&standing(entry, &found.config).unwrap(), after);
}
