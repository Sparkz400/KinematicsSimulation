//! Every registered machine passes the same standard suite, unchanged.

use sim_machines::MACHINES;

#[test]
fn every_machine_passes_the_standard_suite() {
    // A machine to a thread, named for the machine (a failure says "thread 'scara' panicked"): the arm's suite alone
    // takes half a minute.
    std::thread::scope(|scope| {
        for entry in MACHINES {
            std::thread::Builder::new()
                .name(entry.id.into())
                .spawn_scoped(scope, move || sim_core::testkit::run_standard_suite(entry))
                .unwrap();
        }
    });
}

#[test]
fn every_machine_describes_a_scene() {
    for entry in MACHINES {
        let machine = (entry.build)(&entry.config()).unwrap();
        let (mut state, mut scene) = (Vec::new(), sim_core::Scene::default());
        machine.equilibrium(
            &sim_core::testkit::mid_pose(machine.as_ref()),
            &mut state,
            &mut vec![0.0; machine.motors().len()],
        );
        machine.scene(&state, &mut scene);
        assert!(scene.parts.len() >= 3, "{}", entry.id);
    }
}

/// Each signal id names one signal (a CSV column, an FMU variable, a plot): every machine's, as the simulation lists
/// them, on its default config, its suite configs and the default with every effect on that builds (and links bending
/// in all their directions where they can). Nothing checked it before, and the default configs alone do not show it:
/// the six-axis arm's two-way bends in and across their joints' planes each named their static part
/// `link.<n>.bend_static`.
#[test]
fn every_machines_signal_ids_are_unique() {
    // A machine to a thread: building each effect in turn takes half a minute over all of them.
    let twice: Vec<String> = std::thread::scope(|scope| {
        let workers: Vec<_> = MACHINES.iter().map(|entry| scope.spawn(move || twice_in(entry))).collect();
        workers.into_iter().flat_map(|w| w.join().unwrap()).collect()
    });
    assert!(twice.is_empty(), "{twice:#?}");
}

/// The signal ids `every_machines_signal_ids_are_unique` finds twice on one machine's configs.
fn twice_in(entry: &sim_core::MachineEntry) -> Vec<String> {
    use sim_components::Sim;
    let mut twice = Vec::new();
    let mut configs = vec![entry.config()];
    configs.extend((entry.suite_configs)());
    // Effects on one by one, each kept where the machine still builds with it (some exclude others, some ask for
    // values the default leaves out).
    let mut all = entry.config();
    if all.get("link_bending.directions").is_ok() {
        all.set_text(r#"link_bending.directions = ["in_plane", "out_of_plane", "torsion"]"#).unwrap();
    }
    let builds =
        |cfg: &sim_core::Config| sim_components::catalog::resolve(entry, cfg).and_then(|r| (entry.build)(&r)).is_ok();
    let effects: Vec<String> = all
        .get("effects")
        .ok()
        .and_then(|e| e.as_table())
        .into_iter()
        .flatten()
        .filter(|(_, v)| v.is_bool())
        .map(|(k, _)| k.clone())
        .collect();
    for key in effects {
        let mut more = all.clone();
        more.set_text(&format!("effects.{key} = true")).unwrap();
        if builds(&more) {
            all = more;
        }
    }
    configs.push(all);
    for (k, cfg) in configs.iter().enumerate() {
        let Ok(sim) = Sim::new(entry, cfg) else { continue };
        let mut ids: Vec<String> = sim.signal_infos().into_iter().map(|s| s.id).collect();
        ids.sort_unstable();
        twice.extend(ids.windows(2).filter(|w| w[0] == w[1]).map(|w| format!("{} config {k}: {}", entry.id, w[0])));
    }
    twice
}

#[test]
fn ids_are_unique_and_findable() {
    for entry in MACHINES {
        assert_eq!(MACHINES.iter().filter(|m| m.id == entry.id).count(), 1);
        assert!(sim_machines::find(entry.id).is_some());
    }
    assert!(sim_machines::find("no-such-machine").is_none());
}

/// The scene shows the motion: when the machine moves, pulley spokes and the motor shaft bars
/// turn, belt teeth travel, and the speed labels show the motor speeds in revolutions per minute. A machine without
/// belts (it reports no belt sections) has no pulleys and teeth to show; its motor shaft bars and labels are checked
/// where it has motors that turn.
#[test]
fn the_scene_shows_pulleys_turning_teeth_travelling_and_motor_speeds() {
    use sim_components::{Command, Sim};
    for entry in MACHINES {
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        let (mut before, mut after) = (sim_core::Scene::default(), sim_core::Scene::default());
        sim.scene(&mut before);
        assert!(before.labels.iter().filter(|l| l.unit_key == "unit-rpm").all(|l| l.value.abs() < 1.0), "{}", entry.id);
        sim.command(Command::StartCycle).unwrap();
        sim.run(0.4, |_| {});
        // On to where an axis moves at a third of its speed limit, so that the motors' labels have speeds to show.
        while !sim.control.set_vel.iter().zip(sim.machine.axes()).any(|(v, a)| v.abs() > a.max_vel / 3.0) {
            sim.step();
        }
        sim.scene(&mut after);
        let belted = !sim.machine.belt_sections().is_empty();
        let angles = |scene: &sim_core::Scene, id: &str| {
            scene.parts.iter().filter(|p| p.id == id).map(|p| p.angle).collect::<Vec<_>>()
        };
        // A linear motor has no shaft to turn: its speed label is in m/s, not rpm.
        let rotary = before.labels.iter().any(|l| l.unit_key == "unit-rpm");
        for id in if belted {
            &["pulley-spoke", "rotor-bar", "idler-bar"][..]
        } else if rotary {
            &["rotor-bar"][..]
        } else {
            &[][..]
        } {
            let (a, b) = (angles(&before, id), angles(&after, id));
            assert!(!a.is_empty() && a.len() == b.len(), "{}: no {id}", entry.id);
            assert!(a.iter().zip(&b).any(|(a, b)| (a - b).abs() > 0.5), "{}: {id} did not turn", entry.id);
        }
        if belted {
            // The motor shaft turns faster than the pulley by the gear ratio.
            let ratio = entry.config().f64("gearbox.ratio").unwrap();
            let turned = |id: &str| angles(&after, id)[0] - angles(&before, id)[0];
            assert!((turned("rotor-bar") / turned("pulley-spoke") - ratio).abs() < 0.05 * ratio, "{}", entry.id);
            let teeth = |scene: &sim_core::Scene| {
                scene.parts.iter().filter(|p| p.id == "belt-tooth").map(|p| p.pos).collect::<Vec<_>>()
            };
            let (a, b) = (teeth(&before), teeth(&after));
            assert!(
                a.len() > 40 && a.len().abs_diff(b.len()) <= 1,
                "{}: {} teeth before, {} after",
                entry.id,
                a.len(),
                b.len()
            );
            assert!(
                a.iter().zip(&b).filter(|(a, b)| (a[0] - b[0]).abs() + (a[2] - b[2]).abs() > 0.01).count() > 20,
                "{}: the teeth did not travel",
                entry.id
            );
        }
        // The labels show what the signals say, in rpm, and the motors turn. Not every one: the four-arm delta's arms
        // share a move along x, and one of them turned at 9.6 rpm there; the palletiser's flange stands still.
        let mut sample = Vec::new();
        sim.sample(&mut sample);
        let mut fastest = 0f64;
        for (motor, label) in sim.machine.motors().iter().zip(after.labels.iter().filter(|l| l.unit_key == "unit-rpm"))
        {
            let speed = sample[sim.signal_index(&format!("motor.{}.speed", motor.id)).unwrap()];
            assert!(
                (label.value - speed * 60.0 / std::f64::consts::TAU).abs() < 1e-9,
                "{}: {} rpm",
                entry.id,
                label.value
            );
            assert_eq!(label.owner_key, motor.key);
            fastest = fastest.max(label.value.abs());
        }
        assert!(!rotary || fastest > 10.0, "{}: {fastest} rpm at most", entry.id);
    }
}

/// What a machine's gears give way at rest is that of the machine as built, whenever it is first asked for: before the
/// payload has changed or after (`JointMachine::rest_slack` works it out late, from the mechanism it kept).
#[test]
fn the_setpoint_slack_is_that_of_the_machine_as_built_whenever_it_is_asked_for() {
    for id in ["hexapod", "hexapod-rotary", "tripod", "scara", "delta-d3"] {
        let entry = sim_machines::find(id).unwrap();
        let cfg = entry.config();
        let (at_once, mut later) = ((entry.build)(&cfg).unwrap(), (entry.build)(&cfg).unwrap());
        later.set_payload_attached(false);
        assert_eq!(later.setpoint_slack(), at_once.setpoint_slack(), "{id}");
    }
}
