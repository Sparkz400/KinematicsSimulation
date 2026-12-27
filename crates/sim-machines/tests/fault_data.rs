//! The labelled recordings of faults (`sim_components::fault_data`), on the single axis with every loss off.

use sim_components::fault_data::{How, Plan, Recorded, UNSEEN};
use sim_core::{Config, MachineEntry};
use sim_machines::find;

fn config(edits: &[&str]) -> (&'static MachineEntry, Config) {
    let entry = find("single-axis").unwrap();
    let mut cfg = machine_single_axis::lossless_config();
    // The shipped bounds lie around the shipped parts, not around the hand calculations' (a supply of 155 V, not 540 V).
    cfg.set("bounds", toml::Value::Table(toml::Table::new())).unwrap();
    for e in edits {
        sim_components::set_config_text(entry, &mut cfg, e).unwrap();
    }
    (entry, cfg)
}

fn column(plan: &Plan, recorded: &Recorded, id: &str) -> Vec<f64> {
    let at = plan.columns.iter().position(|(c, _)| c == id).unwrap();
    recorded.rows.iter().map(|r| r[at]).collect()
}

fn rms(values: &[f64]) -> f64 {
    (values.iter().map(|v| v * v).sum::<f64>() / values.len() as f64).sqrt()
}

/// The magnets lose 40 % of their flux at severity 1 (`magnet_loss_at_full`), so 20 % at a half: the same motion takes the same torque
/// and 1 / 0.8 of the current.
#[test]
fn a_recording_shows_the_current_weaker_magnets_take() {
    let (entry, cfg) = config(&[r#"fault = [{ part = "motor.m", kind = "magnet_loss" }]"#]);
    let how = How { draws: 1, severities: vec![0.5], ..How::default() };
    let plan = Plan::new(entry, &cfg, how).unwrap();
    let runs = plan.draw(0);
    let [healthy, weak] = &runs[..] else { panic!("{} runs", runs.len()) };
    assert_eq!((healthy.kind.as_str(), weak.kind.as_str(), weak.severity), ("healthy", "magnet_loss", 0.5));
    let current =
        |r: &sim_components::fault_data::Run| rms(&column(&plan, r.recorded.as_ref().unwrap(), "motor.m.current"));
    let ratio = current(weak) / current(healthy);
    assert!((ratio * 0.8 - 1.0).abs() < 0.01, "{ratio}");
}

/// What is recorded is the sensors' reading: with one phase's sensor reading wrong the loop keeps the reading where it was, and the
/// encoder's error is in the angle the drive has.
#[test]
fn a_recording_is_of_the_readings_and_not_of_the_truth() {
    let (entry, cfg) = config(&[
        "effects.sensor_noise = true",
        "drive.current_noise_a = 0.05",
        r#"fault = [{ part = "motor.m", kind = "encoder_noise" }]"#,
    ]);
    let plan = Plan::new(entry, &cfg, How { draws: 1, time_s: Some(2.0), ..How::default() }).unwrap();
    let runs = plan.draw(0);
    let rough = |run: usize, id: &str| {
        let v = column(&plan, runs[run].recorded.as_ref().unwrap(), id);
        let second: Vec<f64> = v.windows(3).map(|w| w[0] - 2.0 * w[1] + w[2]).collect();
        // (White noise of deviation s has second differences of s sqrt 6.)
        rms(&second) / 6f64.sqrt()
    };
    // At severity 1 the encoder's noise is 1 mrad (`encoder_noise_at_full_rad`).
    assert!((rough(1, "motor.m.angle") / 1e-3 - 1.0).abs() < 0.15, "{}", rough(1, "motor.m.angle"));
    assert!(rough(0, "motor.m.angle") < 5e-4, "{}", rough(0, "motor.m.angle"));
    // The current's: 0.05 A on the healthy machine, on top of what the loop makes of it.
    assert!(rough(0, "motor.m.current") > 0.045, "{}", rough(0, "motor.m.current"));
}

/// Up to its beginning a run is its healthy twin to the bit, and its label is 0; from there the label is the severity.
#[test]
fn a_run_is_its_healthy_twin_until_the_fault_begins() {
    let (entry, cfg) = config(&[
        "effects.sensor_noise = true",
        r#"fault = [{ part = "motor.m", kind = "magnet_loss" }, { part = "motor.m", kind = "loop_gain_low" }]"#,
    ]);
    let how = How { draws: 2, severities: vec![0.4, 1.0], onset: true, ..How::default() };
    let plan = Plan::new(entry, &cfg, how).unwrap();
    assert_eq!(plan.runs_per_draw(), 5);
    let mut starts = Vec::new();
    for draw in 0..2 {
        let runs = plan.draw(draw);
        let healthy = runs[0].recorded.as_ref().unwrap();
        assert!(column(&plan, healthy, "fault.severity").iter().all(|s| *s == 0.0));
        for run in &runs[1..] {
            let recorded = run.recorded.as_ref().unwrap();
            assert!(run.start_s > 0.19 * plan.time_s && run.start_s < 0.61 * plan.time_s, "{}", run.start_s);
            starts.push(run.start_s);
            for (row, twin) in recorded.rows.iter().zip(&healthy.rows) {
                if row[0] < run.start_s {
                    assert_eq!(row, twin, "{} at {}", run.kind, row[0]);
                } else if row[0] > run.start_s + plan.sample_s {
                    assert_eq!(*row.last().unwrap(), run.severity);
                }
            }
            assert!(recorded.difference.unwrap().1 > UNSEEN, "{}: {:?}", run.kind, recorded.difference);
        }
    }
    starts.sort_by(f64::total_cmp);
    assert!(starts.windows(2).all(|w| w[0] < w[1]), "{starts:?}");
}

/// The same seed gives the same recordings, another one another machine; each draw is another machine within the bounds.
#[test]
fn a_seed_gives_its_machines_again() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    let edit = r#"fault = [{ part = "motor.m", kind = "magnet_loss" }]"#;
    sim_components::set_config_text(entry, &mut cfg, edit).unwrap();
    let made = |seed| {
        let plan = Plan::new(entry, &cfg, How { draws: 3, seed, time_s: Some(0.2), ..How::default() }).unwrap();
        let rows = plan.draw(2)[1].recorded.as_ref().unwrap().rows.clone();
        let at = plan.bounds.iter().position(|(path, ..)| path == "friction_x.coulomb_n").unwrap();
        let (_, low, high) = plan.bounds[at];
        let places: Vec<f64> = plan.values.iter().map(|v| (v[at] - low) / (high - low)).collect();
        (places, rows)
    };
    let (one, other) = (made(7), made(8));
    assert!(one == made(7) && one.0 != other.0 && one.1 != other.1);
    // A Latin hypercube: one draw in each third of the range.
    for third in 0..3 {
        let within = |place: &&f64| (**place * 3.0).floor() as i64 == third;
        assert_eq!(one.0.iter().filter(within).count(), 1, "{:?}", one.0);
    }
}

/// The folder: a line per recording that names its file, the faults the config does not take with the reason, and a fault that no
/// reading shows (a brake that no longer closes, in a cycle that never closes it) counted as one. A folder with something in it is refused.
#[test]
fn a_dataset_says_what_is_in_it() {
    let (entry, mut cfg) = config(&[]);
    let how = || How { draws: 1, time_s: Some(0.3), ..How::default() };
    let all = Plan::new(entry, &cfg, how()).unwrap();
    assert!(all.faults.len() > 20 && !all.left_out.is_empty() && all.left_out.iter().all(|r| r.refused.is_some()));
    // What the config takes, the drawn machine takes; one that does not find its reference does not start.
    for run in all.draw(0).iter().filter(|r| r.part != "reference_switch.x") {
        assert!(run.recorded.is_ok(), "{} {}: {:?}", run.part, run.kind, run.recorded.as_ref().err());
    }

    sim_components::set_config_text(entry, &mut cfg, "effects.holding_brake = true").unwrap();
    let edit = r#"fault = [{ part = "brake", kind = "stuck_open" }, { part = "motor.m", kind = "magnet_loss" }]"#;
    sim_components::set_config_text(entry, &mut cfg, edit).unwrap();
    let plan = Plan::new(entry, &cfg, how()).unwrap();
    let folder = std::env::temp_dir().join(format!("fault-data-{}", std::process::id()));
    let done = plan.write(&folder, toml::Table::new(), |_| ()).unwrap();
    let again = plan.write(&folder, toml::Table::new(), |_| ()).unwrap_err();
    let read = |name: &str| std::fs::read_to_string(folder.join(name)).unwrap();
    let (runs, about) = (read("runs.csv"), read("dataset.toml").parse::<toml::Table>().unwrap());
    let last = read("runs/00002.csv");
    std::fs::remove_dir_all(&folder).unwrap();

    assert_eq!((done.runs, done.refused, done.unseen), (3, 0, 1), "{runs}");
    assert_eq!(again.key(), "error-dataset-folder");
    let lines: Vec<Vec<&str>> = runs.lines().map(|l| l.split(',').collect()).collect();
    assert!(lines.len() == 4 && lines.iter().all(|l| l.len() == lines[0].len()), "{runs}");
    assert_eq!(lines[3][1..6], ["runs/00002.csv", "0", "motor.m", "magnet_loss", "1"]);
    assert_eq!(last.lines().count(), 1 + 301);
    assert_eq!(last.lines().next().unwrap().split(',').count(), plan.columns.len());
    assert_eq!(about["fault"].as_array().unwrap().len(), 2);
}
