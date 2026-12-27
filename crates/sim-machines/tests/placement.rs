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

/// A part turned from 0 to 180 degrees between two places 20 mm apart, on a delta with a turning axis of 30 rad/s,
/// 600 rad/s^2 and 30000 rad/s^3: the S-curve reaches its speed (30 (30 / 600 + 600 / 30000) = 2.1 rad < pi) and takes
/// pi / 30 + 30 / 600 + 600 / 30000 = 0.174720 s, longer than the 20 mm do: the turn sets the time of the way across, and
/// of the way back. The cycle is longer by both differences. The part's 0.02 kg m2 in place of 0.005 ask the turning motor
/// for 0.015 * 600 / 8 = 1.125 N m more behind its gearbox of 8.
#[test]
fn a_part_turned_on_its_way_takes_the_turns_time_and_torque() {
    let entry = find("delta-d4").unwrap();
    let near = "pick = [0.0, 0.0, 0.0]\nplace = [0.02, 0.0, 0.0]\nlift_m = 0.02\n";
    let on = |more: &str| task_config(entry, &entry.config(), &Task::parse(&format!("{near}{more}")).unwrap()).unwrap();
    let times = |cfg: &Config| {
        let machine = (entry.build)(cfg).unwrap();
        sim_components::control::CyclePlan::of(cfg, machine.as_ref()).unwrap().unwrap()
    };
    let (straight, turned) = (on(""), on("place_deg = 180\npayload_inertia_kgm2 = 0.02\n"));
    let across = |cfg: &Config| times(cfg).legs()[2].mv.duration();
    let hand = std::f64::consts::PI / 30.0 + 30.0 / 600.0 + 600.0 / 30000.0;
    assert!((hand - 0.174720).abs() < 1e-6 && (across(&turned) - hand).abs() < 1e-6, "{} {hand}", across(&turned));
    assert!(across(&straight) < 0.9 * hand, "{}", across(&straight));
    let saved = times(&turned).time(1.0) - times(&straight).time(1.0);
    assert!(saved > 1.5 * (hand - across(&straight)), "{saved}");
    let torque = |cfg: &Config| {
        let machine = (entry.build)(cfg).unwrap();
        let mut out = vec![0.0; machine.motors().len()];
        machine.feedforward_torque(&sim_core::testkit::mid_pose(machine.as_ref()), &[0.0, 0.0, 0.0, 600.0], &mut out);
        out[3]
    };
    assert!((torque(&turned) - torque(&straight) - 1.125).abs() < 1e-9, "{}", torque(&turned) - torque(&straight));
    // The whole simulated cycle turns the part and is longer by as much as the plan says.
    let run = |cfg: &Config| analysis::analyse_cycle(&mut Sim::new(entry, cfg).unwrap()).unwrap().duration;
    assert!((run(&turned) - run(&straight) - saved).abs() < 0.02);
}

/// A machine turned by a quarter turn sees a part at 30 degrees at 30 - 90 = -60. One without an axis for it refuses a turn
/// and says so; a gripper bolted on at 90 degrees for pick and place alike needs none.
#[test]
fn a_machine_without_a_turning_axis_refuses_to_turn_the_part() {
    let task = |more: &str| Task::parse(&format!("{TASK}{more}")).unwrap();
    let delta = find("delta-d3").unwrap();
    let refused = task_config(delta, &delta.config(), &task("place_deg = 90\n")).unwrap_err();
    assert_eq!((refused.key, refused.detail.as_str()), ("task-turn-missing", "delta-d3"));
    assert!(task_config(delta, &delta.config(), &task("pick_deg = 90\nplace_deg = 450\n")).is_ok());
    let entry = find("delta-d4").unwrap();
    let mut turned = task("pick_deg = 30\nplace_deg = 0\n");
    turned.mount = Mount::At([0.0, 0.0, 0.9], std::f64::consts::FRAC_PI_2);
    let cfg = task_config(entry, &entry.config(), &turned).unwrap();
    let at = |i: usize| cfg.array("cycle.segment").unwrap()[i]["target"][3].as_float().unwrap().to_degrees();
    assert!((at(0) + 60.0).abs() < 1e-9 && (at(3) + 90.0).abs() < 1e-9, "{} {}", at(0), at(3));
}
