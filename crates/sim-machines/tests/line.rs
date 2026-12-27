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

fn words() -> sim_core::Translations {
    sim_core::Translations::parse(sim_components::I18N[0].1)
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
    let [mean, low, high] = found.loss.columns();
    assert!((mean - 0.8 / 1.8).abs() < 0.01 && high - low < 0.02 && low < mean && mean < high, "{:?}", found.loss);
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

/// A run that ends within a pass counts what is done by then: on its way to the part the machine is busy and has picked
/// none, with the part in the gripper it has picked one and made none, then one of each.
#[test]
fn a_pass_beyond_the_end_counts_as_far_as_it_came() {
    let line = line(&deltas(1, "first", "even", 20.0, ""));
    let (mut seen, mut worked) = (Vec::new(), Vec::new());
    for k in 1..90 {
        let o = line.quick(1, 0.05 * f64::from(k)).unwrap();
        worked.push(o.machines[0].busy * o.time);
        let now = (o.machines[0].busy > 0.0, o.machines[0].picked, o.made);
        if !seen.contains(&now) {
            seen.push(now);
        }
    }
    assert_eq!(seen[..5], [(false, 0, 0), (true, 0, 0), (true, 1, 0), (true, 1, 1), (true, 2, 1)], "{seen:?}");
    // While it waits for the next part it has worked for a pass, no less.
    let pass = line.quick(1, 60.0).unwrap().machines[0].pass;
    assert!(worked.windows(2).all(|w| w[1] >= w[0] - 1e-9), "{worked:?}");
    assert!(worked.iter().any(|w| (w - pass).abs() < 1e-9), "{pass}: {worked:?}");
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

/// Runs that lose nothing bound the loss, they do not prove it 0. Two machines and parts at random 10 a minute, 4 runs of
/// 600 s: a clump is what lies on the belt at once, 10 / 60 1/s x 3 m / 0.3 m/s = 1.667 parts, and by the rule of three
/// the loss is at most -ln(0.05) = 2.996 clumps over the parts that came, some 400: 1.2 %. One run gives no interval, and
/// a line without chance needs none.
#[test]
fn runs_without_a_loss_bound_it_and_one_run_has_no_interval() {
    let tr = words();
    let mut slow = line(&deltas(2, "first", "random", 10.0, ""));
    (slow.repeats, slow.time) = (4, 600.0);
    let found = slow.repeated().unwrap();
    let parts = found.runs.iter().map(|r| r.belts[0].0).sum::<u64>() as f64;
    let bound = -(0.05f64.ln()) * (10.0 / 60.0 * 3.0 / 0.3) / parts;
    let [mean, low, high] = found.loss.columns();
    println!("{parts} parts: {:?}, by hand {bound}", found.loss);
    assert!(mean == 0.0 && low == 0.0 && (high / bound - 1.0).abs() < 1e-9 && (0.010..0.015).contains(&high));
    let said = found.sentences(&slow, &tr);
    assert!(said[0].contains(&format!("{:.2} %", 100.0 * high)) && !said.concat().contains("line-"), "{said:?}");
    slow.repeats = 1;
    let once = slow.repeated().unwrap();
    assert!(once.loss.interval.is_none() && once.picks_per_min.interval.is_none());
    assert!(once.sentences(&slow, &tr).contains(&tr.tr("line-once").to_string()));
    let mut even = line(&deltas(1, "first", "even", 10.0, ""));
    (even.repeats, even.time) = (1, 600.0);
    let even_found = even.repeated().unwrap();
    assert_eq!(even_found.loss.interval, Some([0.0; 2]));
    assert!(even_found.sentences(&even, &tr).contains(&tr.tr("line-exact").to_string()));
}

/// The sizing goes by the interval and not by the mean of a few runs. The line of Erlang's formula above loses 44.4 %:
/// allowed 50 % it fits, allowed 40 % it does not. A line allowed just what it loses on the mean of 48 runs stays undecided,
/// which is said.
#[test]
fn the_sizing_decides_by_the_interval_or_says_that_it_cannot() {
    let tr = words();
    let narrow = "\"conveyor.window_m = [0.5, 0.5105]\"";
    let pass = line(&deltas(1, "first", "even", 20.0, narrow)).quick(1, 60.0).unwrap().machines[0].pass;
    let text = deltas(1, "first", "random", 60.0 * 0.8 / pass, narrow);
    let size = |text: &str, most: f64| {
        let with =
            format!("{text}[size]\nmachines = [1, 1]\nspacing_m = [1.0]\nspeed_m_s = [0.3]\nmax_loss = {most}\n");
        let (tried, best) = line(&with).size(&resolve).unwrap();
        println!("at most {most}: {tried:?}");
        (tried, best.is_some())
    };
    let (fits, found) = size(&text, 0.5);
    assert!(found && fits[0].fits == Some(true) && fits[0].loss.unwrap().interval.unwrap()[1] <= 0.5, "{fits:?}");
    let (not, found) = size(&text, 0.4);
    assert!(!found && not[0].fits == Some(false), "{not:?}");
    let busy = deltas(1, "first", "random", 60.0, "");
    let mut same = line(&busy);
    (same.repeats, same.time) = (48, 600.0);
    let (open, found) = size(&busy, same.repeated().unwrap().loss.mean);
    assert!(!found && open[0].fits.is_none() && open[0].runs == 48, "{open:?}");
    let said = sim_components::line::sized(&open, &tr);
    assert!(said.len() == 2 && said[1].contains("1 (1 m, 0.3 m/s)"), "{said:?}");
}

/// A delta that takes from a buffer, with what stands in its table besides.
fn from_buffer(name: &str, from: &str, more: &str) -> String {
    format!(
        "[[machine]]\nname = \"{name}\"\nmachine = \"delta-d3\"\nconfig = \"crates/machine-delta-d3/conveyor.toml\"\nfrom = \"{from}\"\n{more}\n"
    )
}

/// More parts than it can take in the time of the test.
const STORE: &str = "[[buffer]]\nname = \"store\"\ncapacity = 200000\nstart_parts = 200000\nat_m = [0.0, 0.0, 0.0]\n";

/// One machine that always has parts breaks down every 20 s of running on average and is repaired in 5 s: it is there
/// 20 / 25 = 80 % of the time, works then, and picks 0.8 of what it picks without breakdowns. Over 8 runs of 12,000 s, some
/// 3800 breakdowns, chance moves that by 0.8 x 0.2 x sqrt(2 / 3800) = 0.4 % of the time.
#[test]
fn a_machine_that_breaks_down_is_available_for_mtbf_over_mtbf_and_mttr() {
    let run = |more: &str| {
        let mut line = line(&(STORE.to_string() + &from_buffer("a", "store", more)));
        (line.repeats, line.time) = (8, 12000.0);
        line.repeated().unwrap()
    };
    let (whole, breaks) = (run(""), run("mtbf_s = 20\nmttr_s = 5"));
    let mean = |f: &dyn Fn(&sim_components::line::StationResult) -> f64| {
        breaks.runs.iter().map(|r| f(&r.machines[0])).sum::<f64>() / breaks.runs.len() as f64
    };
    let (available, busy, oee) = (mean(&|m| m.availability()), mean(&|m| m.busy), mean(&|m| m.oee));
    let picks = breaks.picks_per_min.mean / whole.picks_per_min.mean;
    println!(
        "available {available}, busy {busy}, OEE {oee}, picks {picks}, {} a minute whole",
        whole.picks_per_min.mean
    );
    for share in [available, busy, oee, picks] {
        assert!((share - 0.8).abs() < 0.012, "{share}");
    }
    assert!((whole.runs[0].machines[0].busy - 1.0).abs() < 1e-3 && mean(&|m| m.starved()) < 1e-3);
}

/// Two like machines with a buffer between, each breaking down after 1 / l = 20 s of running and repaired in 1 / m = 5 s;
/// the first never lacks parts, the second never room. Worked out by hand as a Markov chain over (time in the buffer x,
/// first up or down, second up or down), the parts as a stream (a pass is short against a repair), N = what the buffer
/// holds in seconds of work, r = l / m = 0.25:
///   between empty and full: f10 = f01 = g, f11 = g / r, f00 = r g (balance of the breakdowns and repairs);
///   full or empty: the state "both up" has g / l, "one down and the other stopped by it" 2 g / m, at each end;
///   all sum to 1: g (N (1 + r)^2 / r + (2 / l) (1 + 2 r)) = 1;
///   the second works for E = (N m (1 + r) + 2) / (N m (1 + r)^2 + 2 (1 + 2 r)) of the time.
/// Without a buffer that is Buzacott's 1 / (1 + 2 r) = 66.7 %, with an endless one 1 / (1 + r) = 80 %. With N m = 2: E =
/// 4.5 / 6.125 = 73.5 %, the first blocked and the second starved 2 g / m = 1 / 12.25 = 8.2 % each, down r E = 18.4 %.
/// The buffer is half full on average. A part more or less in it is 0.3 % of E.
#[test]
fn a_buffer_between_two_machines_carries_them_over_breakdowns_as_the_markov_chain_says() {
    let breaks = "mtbf_s = 20\nmttr_s = 5\n";
    let pass = line(&(STORE.to_string() + &from_buffer("a", "store", ""))).quick(1, 60.0).unwrap().machines[0].pass;
    let room = (10.0 / pass).round();
    let between = format!("[[buffer]]\nname = \"between\"\ncapacity = {room}\nat_m = [2.0, 0.0, 0.0]\n");
    let first = from_buffer("a", "store", &format!("{breaks}into = \"between\""));
    let mut two = line(&(STORE.to_string() + &between + &first + &from_buffer("b", "between", breaks)));
    (two.repeats, two.time) = (16, 12000.0);
    let found = two.repeated().unwrap();
    let mean = |f: &dyn Fn(&sim_components::line::Outcome) -> f64| {
        found.runs.iter().map(f).sum::<f64>() / found.runs.len() as f64
    };
    let of = |m: usize, f: &dyn Fn(&sim_components::line::StationResult) -> f64| mean(&|r| f(&r.machines[m]));
    let (busy, level) = ([of(0, &|m| m.busy), of(1, &|m| m.busy)], mean(&|r| r.buffers[1]) / room);
    let (blocked, starved) = (of(0, &|m| m.blocked), of(1, &|m| m.starved()));
    println!("busy {busy:?}, blocked {blocked}, starved {starved}, down {}, level {level}", of(0, &|m| m.down));
    let by_hand = 4.5 / 6.125;
    assert!(busy.iter().all(|b| (b - by_hand).abs() < 0.01), "{busy:?} against {by_hand}");
    assert!((blocked - 1.0 / 12.25).abs() < 0.01 && (starved - 1.0 / 12.25).abs() < 0.01, "{blocked} {starved}");
    assert!((of(0, &|m| m.down) - 0.25 * by_hand).abs() < 0.01 && (level - 0.5).abs() < 0.05, "{level}");
    // What is made is what the second placed.
    assert!(
        // (The last part may still be in its gripper at the end.)
        found
            .runs
            .iter()
            .all(|r| r.machines[1].picked - r.made <= 1 && r.machines[0].blocked + r.machines[0].busy < 1.0)
    );
}

/// A line with a buffer and breakdowns runs in full as it does the quick way; more parts than fit are never in the
/// buffer; and what is wrong with buffers in a file is said.
#[test]
fn the_quick_line_with_a_buffer_and_breakdowns_is_the_full_one() {
    let first = deltas(1, "first", "random", 90.0, "") + "into = \"rack\"\nmtbf_s = 5\nmttr_s = 1.5\n";
    let rack = "[[buffer]]\nname = \"rack\"\ncapacity = 2\nstart_parts = 2\nat_m = [3.0, 0.0, 0.0]\n";
    let text = first + rack + &from_buffer("b", "rack", "mtbf_s = 2\nmttr_s = 6");
    let whole = line(&text);
    let quick = whole.quick(3, 15.0).unwrap();
    let mut full = Running::new(&whole, 3).unwrap();
    while full.time() < 15.0 {
        full.step();
    }
    assert!(full.scene().labels.iter().any(|l| l.owner_key == "line-held" && l.value <= 2.0));
    let full = full.outcome();
    println!("{quick:?}\n{full:?}");
    assert!(quick.machines.iter().any(|m| m.breakdowns > 0) && quick.machines[0].blocked > 0.0);
    for (a, b) in quick.machines.iter().zip(&full.machines) {
        assert!(a.picked.abs_diff(b.picked) <= 1 && a.breakdowns.abs_diff(b.breakdowns) <= 1, "{a:?} {b:?}");
        assert!((a.down - b.down).abs() < 0.05 && (a.blocked - b.blocked).abs() < 0.07, "{a:?} {b:?}");
    }
    let empty = text.replacen("start_parts = 2\n", "", 1);
    let wrong = |from: &str, to: &str| Line::parse(&empty.replacen(from, to, 1), &resolve).err().unwrap();
    assert!(wrong("into = \"rack\"", "into = \"shelf\"").contains("into: no such buffer"));
    assert!(wrong("into = \"rack\"", "").contains("buffer rack"));
    assert!(wrong("mttr_s = 1.5", "").contains("mttr_s"));
    // A breakdown every nanosecond would fill the memory within a pass; one in 1e300 s asks for a run without an end.
    for (key, value) in
        [("mtbf_s = 5", "1e-9"), ("mtbf_s = 5", "1e300"), ("mttr_s = 1.5", "1e-9"), ("mttr_s = 1.5", "1e300")]
    {
        let name = key.split(' ').next().unwrap();
        let said = wrong(key, &format!("{name} = {value}"));
        assert!(said.contains(&format!("{name}: a number, 1 to ")), "{said}");
    }
    assert!(wrong("capacity = 2", "capacity = 0").contains("capacity"));
    let size = format!("{text}\n[size]\nmachines = [1, 2]\nspacing_m = [1.0]\nspeed_m_s = [0.3]\nmax_loss = 0.1\n");
    assert!(Line::parse(&size, &resolve).err().unwrap().contains("not for a line with buffers"));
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

/// An assignment in a cell or line file may not name a file on another computer, also where the config is one given by the
/// caller, whose own files stay.
#[test]
fn an_assignment_reaches_for_no_other_computer() {
    let entry = sim_machines::find("disc-cam").unwrap();
    let mut cfg = entry.config();
    cfg.set("disc.table_file", "C:/own/cam.csv".into()).unwrap();
    let set = |cfg: &mut sim_core::Config, text: &str| {
        sim_machines::set_beside(Path::new("."), entry, cfg, &[text.to_string()])
    };
    let refused = set(&mut cfg.clone(), "disc.table_file = '//elsewhere/share/cam.csv'").unwrap_err();
    assert!(refused.contains("must be a path relative"), "{refused}");
}
