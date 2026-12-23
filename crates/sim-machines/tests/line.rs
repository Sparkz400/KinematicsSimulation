//! Lines of several machines against hand calculations, and the quick way against the full simulation.

use sim_components::line::{Line, Running};
use sim_machines::line_parts;
use std::path::Path;

fn resolve(
    machine: &str,
    file: Option<&str>,
    set: &[String],
) -> Result<(&'static sim_core::MachineEntry, sim_core::Config), String> {
    line_parts(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."), machine, file, set)
}

fn line(text: &str) -> Line {
    Line::parse(text, &resolve).unwrap_or_else(|e| panic!("{e}"))
}

/// The delta's own conveyor (0.3 m/s, window 0.3 to 0.8 m after its grip point's start at -0.5 m), `machines` of them
/// 1 m apart, at `per_min` parts.
fn deltas(machines: usize, rule: &str, arrival: &str, per_min: f64, set: &str) -> String {
    let mut text = format!(
        "rule = \"{rule}\"\nseed = 5\n[[belt]]\nname = \"in\"\nlength_m = {}\nspeed_m_s = 0.3\nparts_per_min = {per_min}\narrival = \"{arrival}\"\n",
        1.0 + machines as f64
    );
    for i in 0..machines {
        text += &format!(
            "[[machine]]\nname = \"d{i}\"\nmachine = \"delta-d3\"\nconfig = \"crates/machine-delta-d3/conveyor.toml\"\nset = [{set}]\nbelt = \"in\"\nat_m = {}\n",
            0.5 + i as f64
        );
    }
    text
}

/// One machine that can only grip at one spot of the belt (its window as long as the belt runs during the grip, 0.3 m/s
/// x 0.035 s) has no part waiting: a part that comes while it is at the one before is lost. With parts at random and the
/// machine busy for S per part, the load rho = S / mean gap, Erlang's loss for one server without a queue is
/// rho / (1 + rho), however S is spread. At rho = 0.8: 44.4 %.
#[test]
fn parts_at_random_past_one_machine_without_a_waiting_place_are_lost_by_erlangs_formula() {
    let narrow = "\"conveyor.window_m = [0.5, 0.5105]\"";
    let alone = line(&deltas(1, "first", "even", 20.0, narrow)).quick(1, 60.0).unwrap();
    let pass = alone.machines[0].pass;
    assert_eq!(alone.belts[0].1, 0, "{alone:?}");
    let mut busy = line(&deltas(1, "first", "random", 60.0 * 0.8 / pass, narrow));
    (busy.repeats, busy.time) = (8, 3600.0);
    let start = std::time::Instant::now();
    let found = busy.repeated().unwrap();
    println!("a pass of {pass} s, loss {:?}, {:.1} s for 8 h", found.loss, start.elapsed().as_secs_f64());
    assert!((found.loss[0] - 0.8 / 1.8).abs() < 0.01 && found.loss[1] < 0.01, "{:?}", found.loss);
    // While it is not lost it works: busy rho (1 - loss) = 0.444 of the time.
    assert!((found.runs[0].machines[0].busy - 0.8 / 1.8).abs() < 0.01, "{:?}", found.runs[0].machines);
}

/// Parts evenly further apart than a pass are all taken; nearer, the machine takes what it has time for. Two machines
/// take a stream of twice as many, by every rule; `share` gives each half.
#[test]
fn even_parts_are_taken_as_long_as_there_is_time_for_them() {
    let pass = line(&deltas(1, "first", "even", 20.0, "")).quick(1, 60.0).unwrap().machines[0].pass;
    let fits = 60.0 / (1.1 * pass);
    let one = line(&deltas(1, "first", "even", fits, "")).quick(1, 600.0).unwrap();
    assert_eq!(one.belts[0].1, 0, "{one:?}");
    let too_many = line(&deltas(1, "first", "even", 2.0 * fits, "")).quick(1, 600.0).unwrap();
    assert!(too_many.loss() > 0.3, "{too_many:?}");
    for rule in ["first", "share", "nearest"] {
        let two = line(&deltas(2, rule, "even", 2.0 * fits, "")).quick(1, 600.0).unwrap();
        assert!(two.loss() < 0.01, "{rule}: {two:?}");
        let parts = two.belts[0].0 as f64;
        assert!((two.machines.iter().map(|m| m.picked).sum::<u64>() as f64 - parts).abs() < 12.0, "{rule}: {two:?}");
        if rule == "share" {
            assert!((two.machines[0].picked as f64 / parts - 0.5).abs() < 0.02, "{two:?}");
        }
    }
}

/// The same seed gives the same run, another another; and the quick way is the full simulation's: the same parts taken by
/// the same machines, the passes as long within 2 % (the controllers start theirs at their next profile cycle).
#[test]
fn the_quick_line_is_the_full_one() {
    for rule in ["first", "share"] {
        let line = line(&deltas(2, rule, "random", 150.0, ""));
        let quick = line.quick(3, 8.0).unwrap();
        assert_eq!(quick, line.quick(3, 8.0).unwrap());
        assert_ne!(quick, line.quick(4, 8.0).unwrap());
        let mut full = Running::new(&line, 3).unwrap();
        while full.time() < 8.0 {
            full.step();
        }
        let full = full.outcome();
        println!("{rule}: {quick:?}\n{full:?}");
        for (a, b) in quick.machines.iter().zip(&full.machines) {
            assert!((a.pass - b.pass).abs() < 0.02 * a.pass, "{rule}: {a:?} {b:?}");
            assert!(a.picked.abs_diff(b.picked) <= 1, "{rule}: {a:?} {b:?}");
        }
        assert!((quick.loss() - full.loss()).abs() < 0.08, "{rule}: {} {}", quick.loss(), full.loss());
    }
}

/// Two deltas across the belt from each other, 0.84 m apart, their windows over the same stretch: without a zone they run into each
/// other, with one around the belt only one is there at a time, they keep clear, and both work.
#[test]
fn a_shared_zone_keeps_two_machines_apart() {
    let far = "\"conveyor.origin = [-0.5, 0.42, -0.8]\", \"conveyor.window_m = [0.3, 0.7]\"";
    let base = deltas(1, "nearest", "random", 150.0, far);
    let other = base[base.find("[[machine]]").unwrap()..].replace("\"d0\"", "\"across\"") + "turned = true\n";
    let zone = "[[zone]]\nname = \"belt\"\ncentre_m = [0.5, 0.0, 0.0]\nsize_m = [3.0, 0.4, 0.3]\nmachines = [\"d0\", \"across\"]\n";
    let run = |text: &str| {
        let line = line(text);
        let mut full = Running::new(&line, 2).unwrap();
        while full.time() < 12.0 {
            full.step();
        }
        let nearest = full.nearest.clone().unwrap().clearance;
        (nearest, full.outcome(), full.scene())
    };
    let (apart, outcome, scene) = run(&format!("{base}{other}{zone}"));
    println!("{apart} m, {outcome:?}");
    assert!(apart > 0.02, "{apart} m");
    assert!(outcome.machines.iter().all(|m| m.picked > 3), "{outcome:?}");
    // Both machines, one belt and its parts are in the picture, the parts at the belt's height.
    let count = |id: &str| scene.parts.iter().filter(|p| p.id == id).count();
    assert!(count("conveyor-belt") == 1 && count("conveyor-part") > 0 && scene.obstacles.len() == 1);
    let (together, outcome, _) = run(&format!("{base}{other}"));
    println!("{together} m, {outcome:?}");
    assert!(together < 0.0, "{together} m");
}

/// One machine is too slow for the stream, two are enough: the sizing finds two and writes a line that does it.
#[test]
fn the_sizing_finds_how_many_machines_a_stream_needs() {
    let pass = line(&deltas(1, "first", "even", 20.0, "")).quick(1, 60.0).unwrap().machines[0].pass;
    let text = deltas(1, "first", "random", 1.2 * 60.0 / pass, "")
        + "[size]\nmachines = [1, 3]\nspacing_m = [0.8, 1.2]\nspeed_m_s = [0.2, 0.4]\nmax_loss = 0.05\n";
    let (tried, best) = line(&text).size(&resolve).unwrap();
    assert_eq!(tried.len(), 2 + 4 + 4);
    println!("{tried:?}");
    let best = line(&best.unwrap());
    assert_eq!(best.machines.len(), 2);
    assert!(best.quick(9, 1800.0).unwrap().loss() < 0.06);
}

/// Different kinds go to different places, each only to a machine that takes it; what no machine takes is lost. What is
/// wrong in a file is said by its key.
#[test]
fn kinds_go_where_they_are_taken_and_a_wrong_file_says_what() {
    let text =
        deltas(2, "first", "random", 40.0, "").replacen("arrival", "kinds = { a = 1, b = 1, c = 2 }\narrival", 1);
    let text = text.replacen("name = \"d0\"", "name = \"d0\"\nplaces = { a = [0.1, -0.3, -0.8] }", 1);
    let text = text.replacen("name = \"d1\"", "name = \"d1\"\nplaces = { b = [0.0, -0.3, -0.8] }", 1);
    let out = line(&text).quick(1, 1800.0).unwrap();
    let share = |n: u64| n as f64 / out.belts[0].0 as f64;
    assert!((out.loss() - 0.5).abs() < 0.05, "{out:?}");
    assert!(out.machines.iter().all(|m| (share(m.picked) - 0.25).abs() < 0.04), "{out:?}");
    let wrong = |from: &str, to: &str| Line::parse(&text.replacen(from, to, 1), &resolve).err().unwrap();
    assert!(wrong("rule = \"first\"", "rule = \"last\"").starts_with("rule:"));
    assert!(wrong("speed_m_s = 0.3", "speed = 0.3").contains("speed: no such key"));
    assert!(wrong("belt = \"in\"", "belt = \"out\"").contains("belt: no such belt"));
    let sizes =
        format!("{text}[size]\nmachines = [1, 50]\nspacing_m = {0:?}\nspeed_m_s = {0:?}\nmax_loss = 0.1\n", [1.0; 5]);
    assert!(Line::parse(&sizes, &resolve).err().unwrap().contains("more than 1000"));
    assert!(wrong("parts_per_min = 40", "parts_per_min = 4e9").contains("parts_per_min"));
    let off = line(&text.replacen("at_m = 0.5", "at_m = -0.5", 1)).quick(1, 1.0).unwrap_err();
    assert!(off.starts_with("d0: its window"), "{off}");
    let blocked = text
        + "[[zone]]\nname = \"z\"\ncentre_m = [1.0, -0.5, 0.0]\nsize_m = [4.0, 0.5, 1.0]\nmachines = [\"d0\", \"d1\"]\n";
    assert!(line(&blocked).quick(1, 1.0).unwrap_err().contains("waits inside the zone z"));
}

/// `[conveyor.source]` with the pattern and nothing spread is the conveyor without it, bit for bit; a part that lies
/// beside the grip pose is gripped there, and what the camera is off by is what the tool misses it by.
#[test]
fn a_source_of_its_own_moves_the_parts_and_a_plain_one_changes_nothing() {
    let source = |arrival: &str, spread: &str, camera: &str| {
        format!(
            "\n[conveyor.source]\narrival = \"{arrival}\"\nmin_gap_s = 0.2\nseed = 4\nspread = {spread}\ncamera_error = {camera}\nkinds = []\n"
        )
    };
    let set_up = |source: &str| {
        let (entry, cfg) = resolve("delta-d3", Some("crates/machine-delta-d3/conveyor.toml"), &[]).unwrap();
        sim_components::Sim::new(entry, &sim_core::Config::parse(&(cfg.to_text().unwrap() + source)).unwrap())
    };
    let run = |source: &str| {
        let mut sim = set_up(source).unwrap();
        sim.command(sim_components::Command::StartCycle).unwrap();
        let (mut off, mut beside) = (0.0f64, 0.0f64);
        sim.run(4.0, |s| {
            let Some((conveyor, Some(pass))) = s.control.conveyor() else { return };
            if let Some(part) = conveyor.gripping(pass, s.time()) {
                beside = beside.max((part[1] - 0.25).abs());
                off = off.max((s.control.set_pos[1] - part[1]).abs());
            }
        });
        (sim.state.clone(), off, beside)
    };
    let zero = "[0.0, 0.0, 0.0]";
    assert_eq!(run("").0, run(&source("pattern", zero, zero)).0);
    let (_, off, beside) = run(&source("random", "[0.0, 0.05, 0.0]", zero));
    assert!(beside > 0.01 && beside <= 0.05 && off < 1e-9, "{off} {beside}");
    let (_, off, beside) = run(&source("random", zero, "[0.0, 0.002, 0.0]"));
    assert!(beside < 1e-12 && off > 2e-4 && off <= 0.002 + 1e-9, "{off} {beside}");
    let short = set_up(&source("random", "[0.0, 0.05]", zero)).err();
    assert_eq!(short, Some(sim_core::ConfigError::Invalid("conveyor.source.spread".into())));
}
