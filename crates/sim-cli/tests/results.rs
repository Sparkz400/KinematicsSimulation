//! `datasets/RESULTS.md`: one row per dataset, made from its `sim-cli fit --dataset --report` report. The test fails
//! when the committed table is not what the reports give now; `UPDATE_RESULTS=1` writes it anew.

use std::path::{Path, PathBuf};
use std::process::Command;

use sim_components::gear_bench;

fn datasets() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../datasets")
}

/// Three significant digits, as the table shows them.
fn sig(v: f64) -> String {
    let decimals = (2 - v.abs().log10().floor() as i32).max(0) as usize;
    format!("{v:.decimals$}")
}

fn share(v: f64) -> String {
    if v < 10.0 { format!("{v:.1} %") } else { format!("{v:.0} %") }
}

/// Rows of a report's CSV, header dropped, split at commas.
fn rows(path: &Path) -> Vec<Vec<String>> {
    let text = std::fs::read_to_string(path).unwrap_or_default();
    text.lines().skip(1).map(|l| l.split(',').map(String::from).collect()).collect()
}

/// One cell per recording of `role` in `summary.csv`: its motor with the largest RMS share, RMS and worst sample.
fn torque_cells(summary: &[Vec<String>], role: &str) -> String {
    let mut cells: Vec<(String, f64, f64, f64)> = Vec::new();
    for r in summary.iter().filter(|r| r[1] == role) {
        let number = |i: usize| r[i].parse::<f64>().unwrap();
        let (peak, rms, worst) = (number(4), number(5), number(6));
        match cells.iter_mut().find(|c| c.0 == r[0]) {
            Some(c) if c.1 / c.3 >= rms / peak => {}
            Some(c) => *c = (r[0].clone(), rms, worst, peak),
            None => cells.push((r[0].clone(), rms, worst, peak)),
        }
    }
    let cell = |(file, rms, worst, peak): &(String, f64, f64, f64)| {
        let name = file.trim_end_matches(".csv");
        format!(
            "{name}: {} N m ({}) / {} N m ({})",
            sig(*rms),
            share(100.0 * rms / peak),
            sig(*worst),
            share(100.0 * worst / peak)
        )
    };
    if cells.is_empty() { "-".into() } else { cells.iter().map(cell).collect::<Vec<_>>().join("<br>") }
}

fn table() -> String {
    let mut out = String::from(
        "# Results per dataset\n\n\
         Generated from each dataset's report, `sim-cli fit --dataset datasets/<id> --report <dir>`, by the test \
         `crates/sim-cli/tests/results.rs`; do not edit by hand. To write it anew after a model change:\n\n\
         ```text\nUPDATE_RESULTS=1 cargo test --release -p sim-cli --test results\n```\n\n\
         Torque: the measured motor torque against the simulated one when the recording's position setpoints are \
         replayed, as RMS difference and worst single sample, in N m and as a share of the recording's peak measured \
         torque (on several motors, the motor with the largest RMS share). The fit recording is the dataset's first \
         trace, the one the free values are fitted on; the checks are the others, from which nothing was set. First \
         mode: the resonance of the two-mass model fitted to each measured frequency response against the model's \
         first mode. Load against motor, where a scale at the load was recorded: how far the load stands ahead of its \
         motor (play, twist and transmission error), RMS difference as a share of its measured span, the largest over the \
         recordings. What each figure means: [docs/validation.md](../docs/validation.md#against-measured-data); how to \
         add a dataset: [docs/measurement-procedure.md](../docs/measurement-procedure.md).\n\n\
         | Dataset | Machine | Data | Licence | Fit recording: RMS / worst | Checks: RMS / worst | First mode, measured → model | Load against motor |\n\
         | --- | --- | --- | --- | --- | --- | --- | --- |\n",
    );
    let mut benches = String::new();
    let mut measured_machines = std::collections::BTreeSet::new();
    let mut dirs: Vec<PathBuf> = std::fs::read_dir(datasets())
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_dir() && p.file_name().unwrap() != "template")
        .collect();
    dirs.sort();
    for dir in dirs {
        let data = sim_components::dataset::contents(&dir).unwrap();
        let link = format!("[{0}]({0}/)", data.id);
        let kind = if data.synthetic { "synthetic" } else { "measured" };
        let bench = gear_bench::TESTS.contains(&data.recordings[0].test.as_str());
        if data.simulator.is_empty() && !bench {
            out +=
                &format!("| {link} | - | {kind} | {} | not replayed: no `machine.simulator` | | | |\n", data.license);
            continue;
        }
        let report = Path::new(env!("CARGO_TARGET_TMPDIR")).join("results").join(&data.id);
        let run = Command::new(env!("CARGO_BIN_EXE_sim-cli"))
            .args(["fit", "--dataset", dir.to_str().unwrap(), "--report", report.to_str().unwrap()])
            .output()
            .unwrap();
        assert!(run.status.success(), "{}: {}", data.id, String::from_utf8_lossy(&run.stderr));
        if bench {
            benches += &bench_rows(&link, &rows(&report.join("gearbox.csv")), &data.recordings[0].test);
            continue;
        }
        if !data.synthetic {
            measured_machines.insert(data.simulator.clone());
        }
        let summary = rows(&report.join("summary.csv"));
        let load = rows(&report.join("loads.csv"))
            .iter()
            .map(|r| 100.0 * r[4].parse::<f64>().unwrap() / r[3].parse::<f64>().unwrap())
            .fold(None, |most: Option<f64>, v| Some(most.map_or(v, |m| m.max(v))));
        let modes: Vec<String> = rows(&report.join("modes.csv"))
            .iter()
            .map(|r| {
                let number = |i: usize| r[i].parse::<f64>().unwrap();
                let measured =
                    if number(1).is_nan() { "-".into() } else { format!("{:.0} ± {:.0}", number(1), number(2)) };
                format!("{measured} → {:.0} Hz", number(3))
            })
            .collect();
        out += &format!(
            "| {link} | `{}` | {kind} | {} | {} | {} | {} | {} |\n",
            data.simulator,
            data.license,
            torque_cells(&summary, "fit"),
            torque_cells(&summary, "check"),
            if modes.is_empty() { "-".into() } else { modes.join("<br>") },
            load.map_or("-".into(), share)
        );
    }
    out += "\n## Gearboxes on a bench of their own\n\nThe simulator's laws for a gearbox, their values fitted on the fit \
            recording, against the others: the friction torque without a load, the lubricant's temperature from the speed \
            and the ambient alone, the transmission error without its mean. RMS differences, as a share of the measured \
            mean torque, in K, and as a share of the measured curve's RMS; for the checks the best and the worst \
            recording.\n\n| Dataset | What | Fit recording | Checks, best to worst |\n| --- | --- | --- | --- |\n";
    out += &benches;
    let without: Vec<String> = sim_machines::MACHINES
        .iter()
        .filter(|m| !measured_machines.contains(m.id))
        .map(|m| format!("`{}`", m.id))
        .collect();
    out += &format!(
        "\n## Machines without measured data\n\n{} of the {} machines have never been compared with a measurement: their \
         equations are checked (docs/validation.md), their figures are the makers' and estimates. A recording of one is \
         the most useful contribution there is: [docs/measurement-procedure.md](../docs/measurement-procedure.md).\n\n{}.\n",
        without.len(),
        sim_machines::MACHINES.len(),
        without.join(", ")
    );
    out
}

/// The rows of a gearbox's bench from its `gearbox.csv`: per figure the fit recording's and the checks' smallest and
/// largest.
fn bench_rows(link: &str, table: &[Vec<String>], test: &str) -> String {
    let number = |r: &[String], i: usize| r[i].parse::<f64>().unwrap();
    let row = |what: &str, of: &dyn Fn(&[String]) -> f64, shown: &dyn Fn(f64) -> String| {
        // A recording that never turns steadily has no friction torque to compare.
        let checks: Vec<f64> = table[1..].iter().map(|r| of(r)).filter(|v| v.is_finite()).collect();
        let (low, high) = checks.iter().fold((f64::INFINITY, 0.0_f64), |(a, b), v| (a.min(*v), b.max(*v)));
        format!("| {link} | {what} | {} | {} to {} |\n", shown(of(&table[0])), shown(low), shown(high))
    };
    if test == gear_bench::TESTS[0] {
        row("friction torque", &|r| 100.0 * number(r, 3) / number(r, 2), &share)
            + &row("lubricant's temperature", &|r| number(r, 6), &|v| format!("{v:.1} K"))
    } else {
        row("transmission error", &|r| 100.0 * number(r, 3) / number(r, 2), &share)
    }
}

#[test]
fn the_results_table_is_what_the_reports_give() {
    let made = table();
    let path = datasets().join("RESULTS.md");
    if std::env::var_os("UPDATE_RESULTS").is_some() {
        std::fs::write(&path, &made).unwrap();
        return;
    }
    let committed = std::fs::read_to_string(&path).unwrap_or_default().replace("\r\n", "\n");
    assert_eq!(
        committed, made,
        "datasets/RESULTS.md is out of date: UPDATE_RESULTS=1 cargo test -p sim-cli --test results"
    );
}

/// The ISW ball screw's report gives the figures docs/validation.md "Against measured data" states for machine.toml as
/// committed: S-profile 0.368 N m RMS and 2.20 N m worst, the whole sine 0.709 and 24.5, constant speed 0.896 and 3.65;
/// the fit's viscous 773 ± 24 N s/m, Coulomb 324 ± 7 N, moved mass 496 ± 3 kg; the sweeps' resonances 134, 123, 126 Hz
/// against the model's 137 Hz. Each within one unit of the last digit the document gives.
#[test]
fn the_ball_screw_report_gives_the_documented_figures() {
    let report = Path::new(env!("CARGO_TARGET_TMPDIR")).join("isw-report");
    let dir = datasets().join("isw-ball-screw-axis");
    let run = Command::new(env!("CARGO_BIN_EXE_sim-cli"))
        .args(["fit", "--dataset", dir.to_str().unwrap(), "--report", report.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(run.status.success(), "{}", String::from_utf8_lossy(&run.stderr));
    let close = |got: f64, want: f64, digits: f64| (got - want).abs() <= digits;
    let summary = rows(&report.join("summary.csv"));
    for (file, rms, worst) in [
        ("s-profile-v300.csv", 0.368, 2.20),
        ("sine-a100-v100.csv", 0.709, 24.5),
        ("constant-speed-v100.csv", 0.896, 3.65),
    ] {
        let r = summary.iter().find(|r| r[0] == file).unwrap();
        let (got_rms, got_worst) = (r[5].parse::<f64>().unwrap(), r[6].parse::<f64>().unwrap());
        assert!(close(got_rms, rms, 0.001), "{file}: RMS {got_rms}");
        assert!(close(got_worst, worst, if worst >= 10.0 { 0.1 } else { 0.01 }), "{file}: worst {got_worst}");
    }
    let fit = rows(&report.join("fit.csv"));
    let fitted = |q: &str| {
        let r = fit.iter().find(|r| r[0] == q).unwrap();
        (r[3].parse::<f64>().unwrap(), r[4].parse::<f64>().unwrap())
    };
    let (viscous, coulomb, mass) =
        (fitted("viscous_friction_n_s_m"), fitted("coulomb_friction_n"), fitted("moved_mass_kg"));
    assert!(close(viscous.0, 773.0, 1.0) && close(viscous.1, 24.0, 1.0), "{viscous:?}");
    assert!(close(coulomb.0, 324.0, 1.0) && close(coulomb.1, 7.0, 1.0), "{coulomb:?}");
    assert!(close(mass.0, 496.0, 1.0) && close(mass.1, 3.0, 1.0), "{mass:?}");
    let modes = rows(&report.join("modes.csv"));
    for (r, hz) in modes.iter().zip([134.0, 123.0, 126.0]) {
        assert!(close(r[1].parse().unwrap(), hz, 1.0), "{r:?}");
        assert!(close(r[3].parse().unwrap(), 137.0, 1.0), "{r:?}");
    }
    let md = std::fs::read_to_string(report.join("report.md")).unwrap();
    assert!(md.contains("| s-profile-v300.csv | fit | 1 |") && md.contains("![s-profile-v300.csv, motor 1]"), "{md}");
    // The "Fitted on" table has a row per row of fit.csv (it read five cells of its six and stayed empty), the moved
    // mass's with its distance by hand from the CSV's own figures: |fitted - config| / error, to one decimal.
    let row = fit.iter().find(|r| r[0] == "moved_mass_kg").unwrap();
    let [config, fitted, error] = [2, 3, 4].map(|c| row[c].parse::<f64>().unwrap());
    let apart = (fitted - config).abs() / error;
    let shown = format!("| moved_mass_kg | {} | {config:.4} | {fitted:.4} | {error:.3} | {apart:.1} |", row[1]);
    assert!(md.contains(&shown), "{shown} not in\n{md}");
    let table = md.split("| Quantity | Of | Config | Fitted | Standard error | Apart |").nth(1).unwrap();
    assert_eq!(table.lines().skip(2).take_while(|l| l.starts_with('|')).count(), fit.len(), "{table}");
    assert!(report.join("s-profile-v300-torque-1.svg").exists() && report.join("bounds.csv").exists());
}
