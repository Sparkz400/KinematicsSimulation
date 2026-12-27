//! The command line runs every registered machine and writes traces to CSV.

use sim_machines::MACHINES;
use std::process::{Command, Output};

fn cli(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_sim-cli")).args(args).output().unwrap()
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// A command that judges exits 1 exactly where its table on standard output has a failing row (a field `FAIL`), else 0;
/// 2 is a usage or config error. Some shipped configs fail a check on purpose (a crane without its shaper leaves the
/// load swinging), so the code is checked against the rows, not taken as 0.
#[track_caller]
fn assert_judged(out: &Output) {
    let failed = text(&out.stdout).lines().any(|l| l.split(',').any(|f| f == "FAIL"));
    assert_eq!(out.status.code(), Some(i32::from(failed)), "{}", text(&out.stderr));
}

/// `check` on every machine, each on a thread of its own named after the machine (a failure says "thread 'scara'
/// panicked"): the tests that ran the command line on one machine after the other took half a minute alone.
fn on_every_machine(check: impl Fn(&'static sim_core::MachineEntry) + Sync) {
    let check = &check;
    std::thread::scope(|scope| {
        for entry in MACHINES.iter().copied() {
            std::thread::Builder::new().name(entry.id.into()).spawn_scoped(scope, move || check(entry)).unwrap();
        }
    });
}

/// One test per machine of `MACHINES`, `$name::machine_00` and on by its place in the list (machine names stay in their
/// crates; each failure names the machine's id): `cargo nextest` spreads them over the cores, where a loop over the
/// machines in one test ran past 20 minutes on a CI runner. `every_machine_has_its_test` keeps the list complete.
macro_rules! per_machine {
    ($name:ident, $check:ident) => {
        mod $name {
            per_machine!(@at $check, machine_00 0, machine_01 1, machine_02 2, machine_03 3, machine_04 4, machine_05 5,
                machine_06 6, machine_07 7, machine_08 8, machine_09 9, machine_10 10, machine_11 11, machine_12 12,
                machine_13 13, machine_14 14, machine_15 15, machine_16 16, machine_17 17, machine_18 18, machine_19 19,
                machine_20 20, machine_21 21,
    machine_22 22,
    machine_23 23,
    machine_24 24,
    machine_25 25,
    machine_26 26,
    machine_27 27,
    machine_28 28,
    machine_29 29,
    machine_30 30,
    machine_31 31,
    machine_32 32, machine_33 33, machine_34 34, machine_35 35, machine_36 36);
        }
    };
    (@at $check:ident, $($test:ident $index:literal),*) => {
        $(#[test]
        fn $test() {
            super::$check(super::MACHINES[$index]);
        })*
    };
}

const PER_MACHINE_TESTS: usize = 37;

#[test]
fn every_machine_has_its_test() {
    assert_eq!(MACHINES.len(), PER_MACHINE_TESTS, "add or take out a `machine_NN` line in `per_machine!`");
}

/// The config's payload value: `mass.payload_kg` where the machine has a [mass] table, else the arms' payload, the
/// rotary table's payload inertia or the payload of a platform hung on cables (the slides have one; the arms, the table
/// and the platforms have none).
fn payload_key(cfg: &sim_core::Config) -> &'static str {
    ["mass.payload_kg", "arm.payload_kg", "table.payload_inertia_kgm2", "platform.payload_kg", "crane.payload_kg"]
        .into_iter()
        .find(|k| cfg.get(k).is_ok())
        .unwrap()
}

/// Whether the config rates a gearbox, so that `verdicts` judges `gearbox-peak` (a screw's or a linear motor's coupling
/// of ratio 1 is not rated).
fn has_gearbox_ratings(cfg: &sim_core::Config) -> bool {
    cfg.get("ratings.gearbox_max_torque_nm").is_ok()
}

/// The machine whose bands and worst-corner search take the least: of the machines with one motor, the one with the
/// fewest bounded values. The platforms on cables have fewer (17 against 19), but their cycle takes ten times as long, and
/// the search on the planar one ran past the 15 minutes a test may take.
fn fewest_bounds() -> &'static sim_core::MachineEntry {
    MACHINES
        .iter()
        .copied()
        .filter(|e| (e.build)(&e.config()).unwrap().motors().len() == 1)
        .min_by_key(|e| sim_components::analysis::bounds(&e.config()).unwrap().len())
        .unwrap()
}

/// A command that judges exits 0 when every row passes, 1 when a row says FAIL (the table is printed in full either way)
/// and 2 for a usage or config error. With a position gain of 20000 1/s the loop diverges: the rows are not finite, and
/// the error stream says what that means and where to measure the loops; with the default config it says nothing.
#[test]
fn a_failing_verdict_exits_with_1_and_a_diverged_result_is_named() {
    let entry = MACHINES[1];
    let key = "drive.kv_1_s";
    assert!(entry.config().get(key).is_ok(), "the list's second machine has a position gain");
    let fine = cli(&["verdicts", entry.id]);
    assert_eq!(fine.status.code(), Some(0), "{}", text(&fine.stderr));
    assert!(!text(&fine.stderr).contains("not finite"), "{}", text(&fine.stderr));
    let diverged = cli(&["verdicts", entry.id, "--set", &format!("{key}=20000")]);
    assert_eq!(diverged.status.code(), Some(1), "{}", text(&diverged.stderr));
    assert!(text(&diverged.stdout).contains(",FAIL"), "the table is printed in full");
    assert!(text(&diverged.stderr).contains("not finite") && text(&diverged.stderr).contains("margins"));
    let german = cli(&["verdicts", entry.id, "--set", &format!("{key}=20000"), "--lang", "de"]);
    assert!(text(&german.stderr).contains("nicht endlich"), "{}", text(&german.stderr));
    assert_eq!(cli(&["verdicts", entry.id, "--no-such-option"]).status.code(), Some(2));
}

/// `analyze` of a run that ends in a trip says so and exits with 1: its figures are those up to the trip. A braking
/// resistor of 5 W takes next to nothing of the braking energy, and the link trips 0.1 V above the resistor's threshold.
#[test]
fn analyze_says_that_the_drives_tripped() {
    let keys = ["ratings.dc_link_overvoltage_v", "ratings.braking_threshold_v", "ratings.braking_resistor_peak_w"];
    let entry = MACHINES[0];
    assert!(keys.iter().all(|key| entry.config().get(key).is_ok()), "the list's first machine rates its DC link");
    let fine = cli(&["analyze", entry.id]);
    assert_eq!(fine.status.code(), Some(0), "{}", text(&fine.stderr));
    let sets: Vec<String> =
        keys.iter().zip(["540.2", "540.1", "5"]).map(|(key, value)| format!("{key}={value}")).collect();
    let mut args = vec!["analyze", entry.id];
    sets.iter().for_each(|set| args.extend(["--set", set]));
    let tripped = cli(&args);
    assert_eq!(tripped.status.code(), Some(1), "{}", text(&tripped.stderr));
    assert!(text(&tripped.stderr).contains("switched off after"), "{}", text(&tripped.stderr));
}

/// The full campaign keeps unavailable sensor faults and reports the
/// individual brake and clock faults. No scenario issues a safety release.
#[test]
fn fault_campaign_preserves_refusals_and_baseline() {
    let run = cli(&["faults", one_belt_axis().id, "--campaign", "--category", "1"]);
    assert!(run.status.success(), "{}", text(&run.stderr));
    let out = text(&run.stdout);
    for marker in [
        ",reference,",
        "brake,stuck_open,",
        "brake,engages_late,",
        "fieldbus,plc_jitter,",
        "fieldbus,frame_jitter,",
        "encoder_freeze,",
        "error-fault-needs-",
    ] {
        assert!(out.contains(marker), "{marker} in {out}");
    }
    assert!(out.lines().all(|l| !l.ends_with(",ok")));
}

#[test]
fn evidence_keeps_a_failed_check_its_units_and_its_numerical_error_together() {
    let entry = fewest_bounds();
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("verdict-evidence.toml");
    let file = path.to_str().unwrap();
    // The settling error of this moving axis is nonzero. A 1 pm
    // tolerance has to fail, even if other checks have missing ratings.
    let run = cli(&["verdicts", entry.id, "--evidence", file, "--set", "ratings.settling_tolerance_m=1e-12"]);
    assert_eq!(run.status.code(), Some(1), "{}", text(&run.stderr));
    let report: toml::Table = std::fs::read_to_string(&path).unwrap().parse().unwrap();
    assert_eq!(report["status"].as_str(), Some("failed"));
    assert!(report["date"].is_str());
    assert_eq!(report["empirical_validation"].as_str(), Some("not_evaluated"));
    assert_eq!(report["scope"].as_str(), Some("nominal"));
    for row in report["figure"].as_array().unwrap().iter().chain(report["verdict"].as_array().unwrap()) {
        assert!(row["numerical_method"].is_str());
        assert_eq!(row["empirical_validation"].as_str(), Some("not_evaluated"));
        assert_eq!(row["run_has_uncertain_inputs"].as_bool(), Some(true));
    }
    assert!(report["not_judged"].is_array() && report["unbounded"].is_array());
    assert_eq!(report["config_sha256"].as_str().unwrap().len(), 64);
    let rows = report["verdict"].as_array().unwrap();
    assert_eq!(rows.len(), text(&run.stdout).lines().count() - 1);
    let v = rows.iter().find(|row| row["check"].as_str() == Some("settling")).unwrap();
    assert_eq!(v["result"].as_str(), Some("FAIL"));
    assert_eq!(v["limit"].as_float(), Some(1e-12));
    assert!(v["value"].as_float().unwrap() > 1e-12);
    assert!(v["numerical_error"].as_float().unwrap() >= v["sampling_error"].as_float().unwrap());
    assert!(v["unit"].is_str() && v["limit_source"].is_str());
    for more in [&["--out", file][..], &["--bands", "--worst"]] {
        let mut args = vec!["verdicts", entry.id, "--evidence", file];
        args.extend(more);
        assert_eq!(cli(&args).status.code(), Some(2));
    }
}

#[test]
fn bundled_evidence_dates_the_manifest_and_compares_the_verdicts() {
    let dir = own_folder("evidence");
    let path = dir.join("run");
    let out = path.to_str().unwrap();
    let made = cli(&["bundle", out, "verdicts", fewest_bounds().id, "--evidence", "record.toml"]);
    assert!(matches!(made.status.code(), Some(0 | 1)), "{}", text(&made.stderr));
    let read = |file: &str| std::fs::read_to_string(path.join(file)).unwrap().parse::<toml::Table>().unwrap();
    assert!(read("bundle.toml")["date"].is_str());
    let file = "results/record.toml";
    let mut record = read(file);
    assert!(!record.contains_key("date"));
    let again = cli(&["rerun", out]);
    assert!(again.status.success() && text(&again.stdout).contains("record.toml,same,0,"), "{}", text(&again.stdout));
    record.insert("status".into(), "edited".into());
    std::fs::write(path.join(file), record.to_string()).unwrap();
    let tampered = cli(&["rerun", out]);
    assert_eq!(tampered.status.code(), Some(1));
    assert!(text(&tampered.stdout).contains("record.toml,different,"));
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn balance_file_reports_both_residuals_and_the_momentum_origin() {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("balance.csv");
    let run = cli(&["analyze", one_belt_axis().id, "--balance", path.to_str().unwrap()]);
    assert!(run.status.success(), "{}", text(&run.stderr));
    let out = std::fs::read_to_string(path).unwrap();
    for id in ["total,,J,", "electrical,,J,", "momentum_change,x,N s,", "external_impulse,rz,N m s,"] {
        assert!(out.contains(id), "{out}");
    }
}

/// Ambiguous scope must not silently discard a category or corner.
#[test]
fn gear_envelope_refuses_conflicting_requests() {
    let id = fewest_bounds().id;
    for args in [
        vec!["stop", id, "--gear-envelope", "--category", "0"],
        vec!["stop", id, "--corners", "x,y"],
        vec!["margins", id, "--corners", "x,y"],
    ] {
        assert_eq!(cli(&args).status.code(), Some(2));
    }
}

/// The first-order study gives a signed effect for each input and refuses
/// integer or unknown inputs, or a correlation outside [-1,1].
#[test]
fn uncertainty_requires_explicit_continuous_inputs() {
    let entry = fewest_bounds();
    let run = cli(&[
        "uncertainty",
        entry.id,
        "--sigma",
        "drive.velocity_kp_nm_s_rad=0.00001",
        "--sigma",
        "drive.kv_1_s=0.01",
        "--correlation",
        "drive.velocity_kp_nm_s_rad,drive.kv_1_s=-0.5",
    ]);
    assert!(run.status.success(), "{}", text(&run.stderr));
    let out = text(&run.stdout);
    assert!(out.contains("cycle_s,s,") && out.contains(",linearised") && out.contains("margin:"), "{out}");
    for input in ["sim.substeps=1", "unknown=1", "drive.kv_1_s=-1"] {
        assert_eq!(cli(&["uncertainty", entry.id, "--sigma", input]).status.code(), Some(2));
    }
    assert_eq!(
        cli(&[
            "uncertainty",
            entry.id,
            "--sigma",
            "drive.kv_1_s=1",
            "--sigma",
            "drive.velocity_kp_nm_s_rad=0.01",
            "--correlation",
            "drive.velocity_kp_nm_s_rad,drive.kv_1_s=1.1"
        ])
        .status
        .code(),
        Some(2)
    );
}

/// The requested number of substeps overrides the tagged file. Inventory lists individual
/// coordinates, including a zero, with no silent collapse into the first.
#[test]
fn inventory_is_of_the_resolved_inputs() {
    let entry = fewest_bounds();
    let run = cli(&["inventory", entry.id, "--set", "sim.substeps=7"]);
    assert!(run.status.success(), "{}", text(&run.stderr));
    let out = text(&run.stdout);
    assert!(out.contains("sim.substeps,7,set,") && out.contains("start.pose[0],"), "{out}");
}

/// The finest fixed mesh must be one of 4, 8, 16, 32 times the specified
/// two substeps. No unresolved check can pass. Near-zero relative tolerance
/// is intentionally much finer than the encoder floor.
#[test]
fn refinement_target_is_checked_and_reported_for_every_row() {
    let entry = fewest_bounds();
    for invalid in ["0", "-1", "1", "NaN"] {
        assert_eq!(cli(&["numerics", entry.id, "--converge", invalid]).status.code(), Some(2));
    }
    let run = cli(&["numerics", entry.id, "--set", "sim.substeps=2", "--converge", "1e-10"]);
    let out = text(&run.stdout);
    assert_eq!(run.status.code(), Some(1), "{out} {}", text(&run.stderr));
    let rows = out.lines().skip(1).map(|l| l.split(',').collect::<Vec<_>>()).collect::<Vec<_>>();
    assert!(!rows.is_empty() && rows.iter().all(|r| r.len() == 12 && r[9] == "64"), "{out}");
    assert!(rows.iter().any(|r| r[11] == "unresolved"));
    assert!(rows.iter().all(|r| r[11] == "within" || r[4] != "ok"));
}

/// `verdicts --numerics` gives every check its numerical error, `numerics` every figure's too, and a pass by less than
/// that (half a thousandth, where an encoder's count alone may be worth one) is "undecided": exit code 1. Without it the
/// error stream says that nobody looked.
#[test]
fn a_pass_by_less_than_its_numerical_error_is_undecided_and_exits_with_1() {
    let entry = fewest_bounds();
    let unchecked = cli(&["verdicts", entry.id]);
    assert!(text(&unchecked.stderr).contains("Numerical error: not checked"), "{}", text(&unchecked.stderr));
    let checked = cli(&["verdicts", entry.id, "--numerics"]);
    assert_eq!(checked.status.code(), Some(0), "{}", text(&checked.stderr));
    assert!(!text(&checked.stderr).contains("not checked"), "{}", text(&checked.stderr));
    let out = text(&checked.stdout);
    let head = "check,motor,value,limit,result,numerical_error,numerical_order,unit,source,note";
    assert_eq!(out.lines().next().unwrap(), head);
    let rows: Vec<Vec<&str>> = out.lines().skip(1).map(|l| l.split(',').collect()).collect();
    assert!(rows.iter().all(|r| r.len() == 10 && r[4] == "ok" && r[5].parse::<f64>().unwrap() >= 0.0), "{out}");
    let settling: f64 = rows.iter().find(|r| r[0] == "settling").unwrap()[2].parse().unwrap();
    let close = format!("ratings.settling_tolerance_m={}", 1.0005 * settling);
    let plain = cli(&["verdicts", entry.id, "--set", &close]);
    assert_eq!(plain.status.code(), Some(0), "without the study it passes");
    for command in
        [&["verdicts", entry.id, "--numerics", "--set", &close][..], &["numerics", entry.id, "--set", &close]]
    {
        let run = cli(command);
        assert_eq!(run.status.code(), Some(1), "{command:?}: {}", text(&run.stderr));
        let out = text(&run.stdout);
        let row = out.lines().find(|l| l.starts_with("settling,")).unwrap();
        assert!(row.contains(",undecided,") && !out.contains(",FAIL"), "{out}");
        // The figures come before the checks: a motor's RMS torque, a linear one's force.
        let unit = out.lines().find(|l| l.starts_with("rms_torque_nm,")).map(|l| l.rsplit(',').next().unwrap());
        assert_eq!(unit.is_some_and(|u| ["N m", "N"].contains(&u)), command[0] == "numerics", "{out}");
    }
    assert_eq!(cli(&["verdicts", entry.id, "--worst", "--bands", "--numerics"]).status.code(), Some(2));
}

/// A cycle that fails as configured (motors held to 0.5 m/s): the optimiser's refusal names the failing check by its
/// label, once though every motor fails it, in the unit of a linear motor; in German too.
#[test]
fn the_optimisers_refusal_names_the_failing_checks_by_their_labels() {
    let linear = MACHINES
        .iter()
        .find(|m| (m.build)(&m.config()).is_ok_and(|b| b.motor_linear(0)))
        .expect("a machine of linear motors");
    let slow = |lang| cli(&["optimise", linear.id, "--set", "drive.max_speed_rad_s=0.5", "--nominal", "--lang", lang]);
    let english = slow("en");
    assert_eq!(english.status.code(), Some(2));
    assert_eq!(text(&english.stderr).trim(), "The cycle as configured already fails: Motor speed, peak [m/s]");
    let german = text(&slow("de").stderr);
    assert!(german.contains("[m/s]") && !german.contains("motor-speed") && !german.contains("rad/s"), "{german}");
}

/// A misspelt `--set` path names the nearest path of the config, and a value out of range is shown with its path: the
/// message of the error stays as it was, with the help after it (the helper itself is tested in sim-core).
#[test]
fn config_errors_say_what_was_meant() {
    let entry = MACHINES[1];
    let key = payload_key(&entry.config());
    let typo = key.replacen('a', "", 1);
    let out = cli(&["verdicts", entry.id, "--set", &format!("{typo}=3")]);
    assert_eq!(out.status.code(), Some(2));
    assert_eq!(
        text(&out.stderr).trim(),
        format!("Configuration has a value this machine does not know: {typo} (did you mean {key}?)"),
        "{}",
        text(&out.stderr)
    );
    let low = cli(&["verdicts", entry.id, "--set", &format!("{key}=-5.5")]);
    assert_eq!(low.status.code(), Some(2));
    // The payload is read by `non_negative`; a mass by `positive`; the substeps count is checked by the simulator itself
    // (a whole number of at most 1000), which keeps the plain value: what each reader refused is said, no more.
    assert_eq!(
        text(&low.stderr).trim(),
        format!("Configuration value is out of range: {key} = -5.5 (must not be negative)")
    );
    let (mass, substeps) = ("mass.carriage_kg", "sim.substeps");
    assert!(entry.config().get(mass).is_ok() && entry.config().get(substeps).is_ok());
    let light = cli(&["verdicts", entry.id, "--set", &format!("{mass}=-5.5")]);
    assert_eq!(
        text(&light.stderr).trim(),
        format!("Configuration value is out of range: {mass} = -5.5 (must be above 0)")
    );
    // A rating the drive model reads, not the machine: its limit is said all the same.
    let rating = "ratings.drive_max_current_a";
    assert!(entry.config().get(rating).is_ok());
    let unrated = cli(&["verdicts", entry.id, "--set", &format!("{rating}=-1.5")]);
    assert_eq!(
        text(&unrated.stderr).trim(),
        format!("Configuration value is out of range: {rating} = -1.5 (must be above 0)")
    );
    let many = cli(&["verdicts", entry.id, "--set", &format!("{substeps}=5000")]);
    assert_eq!(text(&many.stderr).trim(), format!("Configuration value is out of range: {substeps} = 5000"));
    let german_low = cli(&["verdicts", entry.id, "--set", &format!("{mass}=-5.5"), "--lang", "de"]);
    assert!(text(&german_low.stderr).contains("(muss größer als 0 sein)"), "{}", text(&german_low.stderr));
    let german = cli(&["verdicts", entry.id, "--set", &format!("{typo}=3"), "--lang", "de"]);
    assert!(text(&german.stderr).contains(&format!("(meinten Sie {key}?)")), "{}", text(&german.stderr));
}

/// `--set` adds a key the config has not got where a config file may have it (`Config::set_within`): a motor's own gain
/// on the machine of two motors whose default gives neither a `[drive.<id>]` (measured with `margins`: that motor's
/// crossover at the start pose moves by more than 10 %, the other's, coupled through the mechanics only, by less than
/// 1 %; measured 22 % and 0.2 %), and a drive's installation condition, which derates the drive as it does in a file:
/// the S210 6SL3210-5HE11-5UF0 at 3000 m and 45 degC has 90 % of its 5 A (`catalog_parts`), the limit of
/// `drive-current`. A misspelt key of either kind is still refused, with the one it was meant for.
#[test]
fn set_adds_the_keys_a_config_file_may_have() {
    let two = |e: &&sim_core::MachineEntry| {
        let cfg = e.config();
        let motors = (e.build)(&cfg).unwrap().motors().to_vec();
        motors.len() == 2 && motors.iter().all(|m| cfg.get(&format!("drive.{}", m.id)).is_err())
    };
    let entry = MACHINES.iter().copied().find(two).unwrap();
    let ids: Vec<String> = (entry.build)(&entry.config()).unwrap().motors().iter().map(|m| m.id.to_string()).collect();
    let crossovers = |set: &[&str]| -> Vec<f64> {
        let out = cli(&[&["margins", entry.id][..], set].concat());
        assert!(out.status.success(), "{}", text(&out.stderr));
        // The start pose's rows come first, one per motor in order: the crossover is the third column.
        text(&out.stdout).lines().skip(1).take(2).map(|l| l.split(',').nth(2).unwrap().parse().unwrap()).collect()
    };
    let shared = entry.config().f64("drive.velocity_kp_nm_s_rad").unwrap();
    let own = format!("drive.{}.velocity_kp_nm_s_rad={:?}", ids[0], 1.35 * shared);
    let (before, after) = (crossovers(&[]), crossovers(&["--set", &own]));
    assert!(after[0] / before[0] > 1.1 && (after[1] / before[1] - 1.0).abs() < 0.01, "{before:?} -> {after:?}");

    let one = one_belt_axis();
    let derated = |set: &[&str]| {
        let args = [&["verdicts", one.id, "--motor", "1FK2205-4AF", "--drive", "6SL3210-5HE11-5UF0"][..], set];
        let out = cli(&args.concat());
        let row = text(&out.stdout).lines().find(|l| l.starts_with("drive-current,")).map(String::from);
        row.unwrap_or_else(|| panic!("{}", text(&out.stderr))).split(',').nth(3).unwrap().parse::<f64>().unwrap()
    };
    assert_eq!(derated(&[]), 5.0);
    let conditions = ["--set", "ratings.drive_altitude_m=3000", "--set", "ratings.drive_ambient_c=45"];
    assert!((derated(&conditions) - 4.5).abs() < 1e-9, "{}", derated(&conditions));

    for (typo, meant) in [
        (format!("drive.{}.velocty_kp_nm_s_rad", ids[0]), format!("drive.{}.velocity_kp_nm_s_rad", ids[0])),
        ("ratings.drive_altitud_m".to_string(), "ratings.drive_altitude_m".to_string()),
    ] {
        let out = cli(&["margins", entry.id, "--set", &format!("{typo}=1")]);
        assert_eq!(out.status.code(), Some(2));
        assert_eq!(
            text(&out.stderr).trim(),
            format!("Configuration has a value this machine does not know: {typo} (did you mean {meant}?)")
        );
    }
}

/// `--version` and `-V` print the program's name and version and succeed (they were refused as unknown options).
#[test]
fn version_prints_the_name_and_the_version() {
    for flag in ["--version", "-V"] {
        let out = cli(&[flag]);
        assert_eq!(out.status.code(), Some(0), "{flag}");
        // The version, and of a build in the repository its commit.
        let (said, version) = (text(&out.stdout), concat!("sim-cli ", env!("CARGO_PKG_VERSION"), " ("));
        assert!(
            said.starts_with(version) && (said.contains("commit ") || said.contains("without git")),
            "{flag}: {said}"
        );
    }
}

/// The machine of one axis on a belt, found by its config: the tests name no machine.
fn one_belt_axis() -> &'static sim_core::MachineEntry {
    MACHINES
        .iter()
        .copied()
        .find(|e| e.config().f64s("start.pose").unwrap().len() == 1 && e.config().get("belt.stiffness_ea_n").is_ok())
        .unwrap()
}

#[test]
fn list_names_every_machine_in_both_languages() {
    let (en, de) = (cli(&["list"]), cli(&["list", "--lang", "de"]));
    assert!(en.status.success() && de.status.success());
    let (en, de) = (text(&en.stdout), text(&de.stdout));
    assert_eq!(en.lines().count(), MACHINES.len());
    for (entry, line) in MACHINES.iter().zip(en.lines()) {
        assert!(line.starts_with(entry.id));
    }
    assert_ne!(en, de, "German and English names are the same");
}

#[test]
fn run_writes_every_signal_as_csv_for_every_machine() {
    for entry in MACHINES {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        // The middle of each axis; three quarters of the first where it starts in the middle (the SCARA's j1 at 0 rad).
        let home = entry.config().f64s("start.pose").unwrap();
        let target: Vec<String> = sim
            .machine
            .axes()
            .iter()
            .enumerate()
            .map(|(i, a)| {
                let middle = 0.5 * (a.min + a.max);
                format!(
                    "{}",
                    if i == 0 && (middle - home[0]).abs() < 0.02 { a.min + 0.75 * (a.max - a.min) } else { middle }
                )
            })
            .collect();
        let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{}.csv", entry.id));
        let out =
            cli(&["run", entry.id, "--move", &target.join(","), "--time", "0.5", "--out", path.to_str().unwrap()]);
        assert!(out.status.success(), "{}", text(&out.stderr));
        let csv = std::fs::read_to_string(&path).unwrap();
        let mut lines = csv.lines();
        let header: Vec<&str> = lines.next().unwrap().split(',').collect();
        assert_eq!(header.len(), sim.signal_infos().len());
        assert_eq!(header[0], "time[s]");
        let rows: Vec<Vec<f64>> = lines.map(|l| l.split(',').map(|v| v.parse().unwrap()).collect()).collect();
        // One row per millisecond, start and end included.
        assert_eq!(rows.len(), 501);
        assert!(rows.iter().all(|r| r.len() == header.len() && r.iter().all(|v| v.is_finite())));
        assert!((rows[500][0] - 0.5).abs() < 1e-12);
        // The first axis moved towards its target.
        let position = sim.signal_index(&format!("axis.{}.position", sim.machine.axes()[0].id)).unwrap();
        assert!(
            (rows[500][position] - rows[0][position]).abs() > 0.01,
            "{}: {} to {}",
            entry.id,
            rows[0][position],
            rows[500][position]
        );
    }
}

#[test]
fn set_overrides_a_parameter_and_cycle_runs() {
    let id = MACHINES[0].id;
    let run = |extra: &[&str]| {
        let mut args = vec!["run", id, "--cycle", "--time", "0.3"];
        args.extend(extra);
        let out = cli(&args);
        assert!(out.status.success(), "{}", text(&out.stderr));
        text(&out.stdout)
    };
    assert_ne!(run(&[]), run(&["--set", "mass.payload_kg=5.0"]));
}

#[test]
fn mistakes_are_reported_in_the_chosen_language() {
    let en = cli(&["run", "no-such-machine"]);
    let de = cli(&["run", "no-such-machine", "--lang", "de"]);
    assert_eq!(en.status.code(), Some(2));
    assert!(text(&en.stderr).contains("no-such-machine") && text(&de.stderr).contains("no-such-machine"));
    assert_ne!(text(&en.stderr), text(&de.stderr));
    assert_eq!(cli(&[]).status.code(), Some(2));
    let bad = cli(&["run", MACHINES[0].id, "--set", "mass.no_such_value=1"]);
    assert_eq!(bad.status.code(), Some(2));
    assert!(text(&bad.stderr).contains("mass.no_such_value"));
}

/// `--catalog DIR` reads the catalogue from a directory: the repository's own copy runs a search as the built-in one
/// does, and a directory without a catalogue is refused in the chosen language.
#[test]
fn a_catalogue_directory_is_read_and_a_missing_one_refused() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog");
    let args = ["run", MACHINES[0].id, "--motor", "1FK2205-4AF", "--time", "0.01"];
    let (built_in, from_dir) = (cli(&args), cli(&[&args[..], &["--catalog", dir]].concat()));
    assert_eq!(from_dir.status.code(), Some(0), "{}", text(&from_dir.stderr));
    assert_eq!(built_in.stdout, from_dir.stdout);
    let (en, de) = (
        cli(&[&args[..], &["--catalog", "no-such-dir"]].concat()),
        cli(&[&args[..], &["--catalog", "no-such-dir", "--lang", "de"]].concat()),
    );
    assert_eq!(en.status.code(), Some(2));
    assert!(
        text(&en.stderr).contains("catalogue could not be read")
            && text(&de.stderr).contains("Katalog konnte nicht gelesen"),
        "{}",
        text(&en.stderr)
    );
}

#[test]
fn analyze_and_sweep_write_csv_for_every_machine() {
    on_every_machine(|entry| {
        let motors = sim_components::Sim::new(entry, &entry.config()).unwrap().machine.motors().len();
        let points = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{}-points.csv", entry.id));
        let out = cli(&["analyze", entry.id, "--points", points.to_str().unwrap()]);
        assert!(out.status.success(), "{}", text(&out.stderr));
        let table = text(&out.stdout);
        assert_eq!(
            table.lines().next().unwrap(),
            "motor,cycle_s,peak_torque_nm,rms_torque_nm,peak_speed_rad_s,utilisation,thermal_utilisation,belt_tension_min_n,belt_tension_max_n,rms_current_a,winding_rise_k,energy_in_j,energy_regenerated_j,peak_regenerated_power_w,largest_regeneration_j,path_error_peak_m,path_error_rms_m,tracking_error_peak_m,dwell_error_peak_m,path_angle_error_peak_rad,path_angle_error_rms_rad,tracking_angle_error_peak_rad,dwell_angle_error_peak_rad,cubic_mean_torque_nm,braking_resistor_energy_j,braking_resistor_mean_power_w,dc_link_peak_voltage_v,belt_slack_time_s,radial_load_peak_n,guide_load_peak_n,guide_life_km,mains_energy_j,guide_life_h,pulley_bearing_life_h,gearbox_life_h,belt_tooth_utilisation,gearbox_gearing_life_h,motor_bearing_life_h,housing_rise_k,drive_overload,torque_unit,speed_unit"
        );
        let rows: Vec<Vec<&str>> = table.lines().skip(1).map(|l| l.split(',').collect()).collect();
        assert_eq!(rows.len(), motors);
        for row in &rows {
            let (peak, rms, use_): (f64, f64, f64) =
                (row[2].parse().unwrap(), row[3].parse().unwrap(), row[5].parse().unwrap());
            assert!(peak > rms && rms > 0.0 && use_ > 0.0 && use_ < 1.0, "{row:?}");
        }
        // One operating point per millisecond of the cycle (0.72 s on the delta).
        assert!(std::fs::read_to_string(&points).unwrap().lines().count() > 700 * motors);
        // The operating points are those of `analyse_cycle`, which the app shows too.
        let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let load = sim_components::analysis::analyse_cycle(&mut sim).unwrap();
        let mut expected = String::from(
            "motor,speed_rad_s,torque_nm,speed_unit,torque_unit
",
        );
        for (k, (motor, m)) in sim.machine.motors().iter().zip(&load.motors).enumerate() {
            let (speed_unit, torque_unit) = if sim.machine.motor_linear(k) { ("m/s", "N") } else { ("rad/s", "N m") };
            m.points.iter().for_each(|(speed, torque)| {
                expected += &format!(
                    "{},{speed:.6e},{torque:.6e},{speed_unit},{torque_unit}
",
                    motor.id
                )
            });
        }
        assert!(
            std::fs::read_to_string(&points).unwrap() == expected,
            "{}: the operating points differ from analyse_cycle's",
            entry.id
        );
        // The lives and the tooth load, as the library gives them for the same cycle.
        let cfg = entry.config();
        for (row, m) in rows.iter().zip(&load.motors) {
            let lives = [
                sim_components::analysis::guide_life_h(&cfg, &load),
                sim_components::analysis::pulley_bearing_life_h(&cfg, m),
                sim_components::analysis::gearbox_life_h(&cfg, m),
                sim_components::analysis::belt_tooth_utilisation(&cfg, m).unwrap(),
                sim_components::analysis::gearbox_gearing_life_h(&cfg, m),
                sim_components::analysis::motor_bearing_life_h(&cfg, m),
            ];
            // Empty where the machine has no such part (the delta: no guide, pulley or belt). From `guide_life_h` on,
            // found by name: the angle errors' four columns moved it from 28 to 32.
            let first = table.lines().next().unwrap().split(',').position(|c| c == "guide_life_h").unwrap();
            for (cell, life) in row[first..].iter().zip(lives) {
                assert_eq!(*cell, life.map_or(String::new(), |l| format!("{l:.4e}")), "{}: {row:?}", entry.id);
            }
        }

        // A mover that floats falls over without its loops, its weight above its magnets: below 50 Hz its swing never
        // settles, and those frequencies are left out. It is swept above.
        let floats = entry.config().get("mover.min_gap_m").is_ok();
        let (from, to) = if floats { (60.0, 600.0) } else { (10.0, 100.0) };
        let range = [from, to].map(|f| f.to_string());
        let out = cli(&["sweep", entry.id, "--from", &range[0], "--to", &range[1], "--count", "4"]);
        assert!(out.status.success(), "{}", text(&out.stderr));
        let table = text(&out.stdout);
        assert!(table.lines().skip(1).all(|l| l.split(',').all(|v| v.parse::<f64>().is_ok_and(f64::is_finite))));
        // The numbers of `frequency_sweep` at the shared default amplitude, which the app shows too.
        let swept = sim_components::analysis::frequency_sweep(
            entry,
            &entry.config(),
            0,
            &sim_components::analysis::log_spaced(from, to, 4),
            sim_components::analysis::default_sweep_amplitude(entry, &entry.config()).unwrap(),
        )
        .unwrap();
        let rows: Vec<String> =
            swept.iter().map(|p| format!("{:.4},{:.6e},{:.3}", p.frequency, p.gain, p.phase_deg)).collect();
        // A frequency the machine does not settle at is left out of both (named on the error stream).
        assert_eq!(table.lines().skip(1).collect::<Vec<_>>(), rows, "{}", entry.id);
        assert!(rows.len() >= 3, "{}: {rows:?}", entry.id);
    });
}

/// `--axis-index` takes a whole number naming an axis: -1, 1.7 and one past the last axis are refused in words that
/// name the option, on `step` and `bode`, in English and German (-1 ran as 0 and 1.7 as 1, and past the end the
/// error named "axis").
#[test]
fn a_bad_axis_index_is_refused() {
    for entry in MACHINES {
        let axes = sim_components::Sim::new(entry, &entry.config()).unwrap().machine.axes().len();
        for command in ["step", "bode"] {
            for bad in ["-1".to_string(), "1.7".to_string(), axes.to_string()] {
                for (lang, words) in [("en", "whole number from 0 to"), ("de", "ganze Zahl von 0 bis")] {
                    let out = cli(&[command, entry.id, "--axis-index", &bad, "--lang", lang]);
                    let error = text(&out.stderr);
                    assert!(
                        !out.status.success()
                            && error.contains("--axis-index")
                            && error.contains(&format!("{words} {}", axes - 1)),
                        "{} {command} {bad} {lang}: {error}",
                        entry.id
                    );
                }
            }
        }
    }
}

per_machine!(step_bode_and_tuning_write_csv_for_every_machine, step_bode_and_tuning);

fn step_bode_and_tuning(entry: &'static sim_core::MachineEntry) {
    let gear_held = {
        let machine = sim_components::Sim::new(entry, &entry.config()).unwrap().machine;
        let axes = machine.axes().len();
        let first_mode = entry.config().f64s("start.pose").ok().and_then(|p| machine.modes(&p).first().map(|m| m.hz));
        let table = |args: &[&str]| {
            let out = cli(args);
            assert!(out.status.success(), "{}", text(&out.stderr));
            text(&out.stdout)
        };
        let step = table(&["step", entry.id, "--time", "0.2"]);
        assert_eq!(step.lines().next().unwrap(), "time_s,setpoint,response");
        assert_eq!(step.lines().count(), 2 + 800);
        let bode = table(&["bode", entry.id, "--from", "2", "--to", "50", "--count", "4"]);
        assert_eq!(bode.lines().next().unwrap(), "frequency_hz,gain,gain_db,phase_deg");
        assert_eq!(bode.lines().count(), 5);
        // The last axis by `--axis-index`; `--axis` names a catalogue axis on every command (it was taken for both,
        // so `step --axis 1` was refused as "The catalogue has no such part: axis 1").
        let last = (axes - 1).to_string();
        let other = table(&["step", entry.id, "--axis-index", &last, "--time", "0.2"]);
        assert_eq!(other.lines().count(), 2 + 800);
        assert!(axes == 1 || other != step, "{}: the last axis steps as the first", entry.id);
        assert_eq!(
            table(&["bode", entry.id, "--axis-index", &last, "--from", "2", "--to", "50", "--count", "4"])
                .lines()
                .count(),
            5
        );
        let tuning = table(&["tuning", entry.id]);
        assert_eq!(tuning.lines().count(), 1 + axes);
        // An arm's joints carry their links on elastic gears, six joints of different inertia with one set of drive gains:
        // the band is not Kv's alone (the six-axis arm's j2 has 3.97 Hz, its j1 17 Hz with 27 % overshoot, at velocity
        // loops of some 80 Hz). There half the lower bound is asked.
        // A config tuned to a lower Kv is asked for the band that Kv gives, Kv / 2π (the position loop closed on a fast
        // velocity loop), less a fifth for a velocity loop not far above it: a drive whose motor turns a load many times
        // its own through a soft gear has a velocity loop of a few hertz and a Kv of 10 1/s to stay inside it (1.6 to
        // 1.9 Hz measured on such travels).
        let kv = entry.config().f64("drive.kv_1_s").unwrap_or(f64::INFINITY);
        let lowest = (if entry.config().get("arm.urdf_file").is_ok() { 2.0f64 } else { 4.0 })
            .min(0.8 * kv / std::f64::consts::TAU);
        // An axis that holds a weight through a lossy gearbox stops short of a small step at the tool, whatever its loops:
        // the palletiser's z holds 3.04 N m on motor 3, 486 N m at the gear (ratio 160); to lift it the gear must pass
        // 486 / 0.8 = 608 N m, and the motor first winds it by (608 - 486) / 2e5 N m/rad = 0.61 mrad, 0.71 mm of the 1 mm
        // step at its 1.17 m (0.856 mrad of output a millimetre). Then the efficiency, faded in below 0.5 W, acts as a
        // damper of T^2 ln(1 / 0.8) / 0.5 W = 7e4 N m s/rad on that spring: the tool creeps (0.42 mm at 0.2 s) after
        // motors that arrived within 0.15 s, which the motor encoders do not see. There the loops' band is the one
        // without the gear's losses (12.6 Hz), and an axis without a band is one the gear holds back. With the gears' mesh
        // friction (effects.gearbox_mesh_friction) an arm's joint that holds a weight rises but then sticks within the
        // stuck mesh's band, (1 - eta) of the torque it holds, short of the step, and never settles to it: the six-axis
        // arm's joints 2 and 3 (3.97 and 6.02 Hz with the mesh friction off; 8.62 and 7.15 Hz without the gear's losses,
        // which take the mesh's band with them).
        let lossless = std::cell::OnceCell::new();
        for (i, row) in tuning.lines().enumerate().skip(1) {
            let cells: Vec<&str> = row.split(',').collect();
            let held = cells[4].is_empty();
            let without =
                || lossless.get_or_init(|| table(&["tuning", entry.id, "--set", "effects.gearbox_efficiency=false"]));
            let band: f64 =
                (if held { without().lines().nth(i).unwrap().split(',').nth(4).unwrap() } else { cells[4] })
                    .parse()
                    .unwrap();
            // Kv = 50 1/s puts the position loop's bandwidth near 8 Hz. A config with a higher Kv may reach 1.4 times
            // Kv / 2π: the linear motor axis's Kv 100 1/s (15.9 Hz) on its slower velocity loop of 6500 N s/m peaks a
            // little and reads 20.58 Hz with 1.2 % overshoot (19.66 Hz at 8000 N s/m, 28 November 2026).
            let highest = (1.4 * kv / std::f64::consts::TAU).clamp(20.0, 40.0);
            // The tool on its gear's spring lifts the gain again before the gear's own resonance f1 (the motors held):
            // |G| = 1 / (sqrt(1 + (f / fk)^2) (1 - (f / f1)^2)), fk = Kv / 2π. Where that never falls below -3 dB on the
            // way up, the band ends above f1: with fk = 7.96 Hz and f1 = 22.3 Hz (the dual SCARA's second arm) the gain is
            // 0.77 at its least, at 11 Hz, and passes 0.707 at 1.19 f1 = 26.5 Hz. (Measured 23.2 Hz.)
            let (fk, f1) = (kv / std::f64::consts::TAU, first_mode.unwrap_or(f64::INFINITY));
            let lifted = f1.is_finite()
                && (1..100)
                    .map(|i| f64::from(i) / 100.0)
                    .all(|r| (1.0 + (r * f1 / fk).powi(2)).sqrt() * (1.0 - r * r) < std::f64::consts::SQRT_2);
            let highest = if lifted { highest.max(1.2 * f1) } else { highest };
            // A belt conveyor on its bed: the 0.5 mm sine at Kv 50 1/s asks 25 mm/s, 6.25 rad/s of its motor (0.08 m, i =
            // 20), for which 0.15 N m s/rad give 0.94 N m; its bed and the goods held on the running belt take 1.2 N m. Only
            // the integrator breaks it away, in what is left of the period: 1.8 Hz, and 8.8 Hz without the friction, which
            // tells the loops' band there.
            let friction = "effects.joint_friction=false";
            let band = if band <= lowest && entry.config().bool("effects.joint_friction") == Ok(true) {
                let free = table(&["tuning", entry.id, "--set", friction]);
                free.lines().nth(i).unwrap().split(',').nth(4).unwrap().parse().unwrap()
            } else {
                band
            };
            assert!(band > lowest && band < highest, "{}: {row}", entry.id);
        }
        // The margins of the config as it is: one row per motor and pose the cycle stops at (`margin_poses`), each loop
        // stable with at least 35 degrees and 6 dB at each (the
        // judgement of the shipped loops with friction; sim-machines' control tests judge them without, and over the bounds).
        let margins = table(&["margins", entry.id]);
        assert_eq!(
            margins.lines().next().unwrap(),
            "run,motor,crossover_hz,phase_margin_deg,gain_margin_db,peak_sensitivity,peak_frequency_hz,play_margin_db,result"
        );
        let rows: Vec<Vec<&str>> = margins.lines().skip(1).map(|l| l.split(',').collect()).collect();
        // A loop without a gain crossover in the band (below) has no phase margin to measure: crossover and phase
        // margin empty, judged on the gain margin alone.
        for row in &rows {
            let gain: f64 = row[4].parse().unwrap();
            let phase_ok = if row[2].is_empty() { row[3].is_empty() } else { row[3].parse::<f64>().unwrap() > 35.0 };
            assert!(phase_ok && gain > 6.0 && row[8] == "ok", "{}: {row:?}", entry.id);
        }
        let poses = sim_components::analysis::margin_poses(&entry.config()).unwrap().len();
        assert_eq!(rows.len(), (entry.build)(&entry.config()).unwrap().motors().len() * poses);
        // They are the figures of `velocity_loop_margins`, which the command line prints alike for every machine: checked on
        // the one with a belt axis.
        if entry.id == one_belt_axis().id {
            let found = sim_components::analysis::velocity_loop_margins(entry, &entry.config(), &[]).unwrap();
            for (row, m) in rows.iter().zip(&found[0].1) {
                assert!(
                    row[3] == format!("{:.1}", m.phase_margin_deg)
                        && m.valid
                        && m.phase_margin_deg > 35.0
                        && m.gain_margin_db > 6.0,
                    "{}: {row:?}",
                    entry.id
                );
            }
        }
        // A loop without a gain crossover in the band is one its gear holds at rest, as the tuning's axis without a band
        // above: a crane's hoist, its 92 % gearbox under the 265 kg, whose efficiency faded in below 0.5 W
        // is a damper of 2601^2 ln(1 / 0.92) / 0.5 W = 1.1e6 N s/m at the rope, 4.5 N m s/rad at the motor, which the
        // test torque (0.32 N m) does not break away from: |L| some 0.045, the loop not seen.
        rows.iter().map(|row| row[2].is_empty()).collect::<Vec<bool>>()
    };
    // An unstable loop says so: every machine with a velocity gain of 0.3 N m s/rad (7.5 to 12 times the shipped one).
    // (12 times the shipped one where 0.3 would be less than 7.5 times it: the delta's 0.25 and the screw's, rack's, arms' and table's;
    // at 10 times the screw's loop is still stable, by 6 degrees.)
    // Each motor's own drive too (`[drive.<id>]`, the arms' smaller joints): the shared gain alone left them stable. A
    // gain of 0.04 takes 12 times too: at 0.3, 7.5 times it, the SCARA's joint 3 is stable with 42 degrees.
    {
        let cfg = entry.config();
        let mut sets: Vec<String> = cfg
            .leaves()
            .iter()
            .filter(|(p, _)| p.starts_with("drive.") && p.ends_with("velocity_kp_nm_s_rad"))
            .map(|(p, _)| {
                let shipped = cfg.f64(p).unwrap();
                // (The crane's hoist is stable by 6 degrees at 12 times its gain.)
                let times = if cfg.get("crane.hook_block_friction_coefficient").is_ok() { 16.0 } else { 12.0 };
                format!("{p}={}", if 7.5 * shipped < 0.3 { 0.3 } else { times * shipped })
            })
            .collect();
        // With the gearboxes elastic, as every machine with the switch ships it but one: that one's gains are set for its
        // gears' mode, which they cross on the rotor alone (some 40 times its own inertia on the travel), and its rigid
        // drives stay stable far beyond 12 times them (at 1.8 N m s/rad: 53.7 Hz, 76.8 degrees on the travel).
        if cfg.get("effects.joint_elasticity").is_ok() {
            sets.push("effects.joint_elasticity=true".into());
        }
        // The screws at the far end's stiffness, as the gains were set for: following the nut, a five-bar's screw
        // stroke measured at its start (the nut 0.175 m from the bearing, 501 against 448 Hz) stays stable at 12 times
        // its gain (7.8 dB).
        if cfg.get("effects.screw_stiffness_with_position").is_ok() {
            sets.push("effects.screw_stiffness_with_position=false".into());
        }
        // The unstable gains at the start pose alone (no cycle, `margin_poses`): every pose would take four times as
        // long (the slowest machine past the test's limit).
        if cfg.get("cycle.segment").is_ok() {
            sets.push("cycle.segment=[]".into());
        }
        let margins = |sets: &[String]| {
            let out = cli(&[
                &["margins", entry.id][..],
                &sets.iter().flat_map(|s| ["--set", s.as_str()]).collect::<Vec<_>>(),
            ]
            .concat());
            // Unstable gains on purpose: the rows say FAIL and the exit code is 1.
            assert_eq!(out.status.code(), Some(1), "{}: {}", entry.id, text(&out.stderr));
            let unstable = text(&out.stdout);
            assert!(unstable.lines().count() > 1, "{}: {unstable}", entry.id);
            unstable
        };
        let unstable = margins(&sets);
        // A loop its gear holds at rest at the shipped gains (no crossover there) and that is still "ok" here is
        // judged again without the gears' losses, as the tuning's band is; every other loop as configured.
        let lossless = std::cell::OnceCell::new();
        for (k, row) in unstable.lines().skip(1).enumerate() {
            let row = if row.ends_with(",ok") && gear_held[k] {
                let without = [sets.clone(), vec!["effects.gearbox_efficiency=false".into()]].concat();
                lossless.get_or_init(|| margins(&without)).lines().nth(1 + k).unwrap().to_string()
            } else {
                row.to_string()
            };
            assert!(row.ends_with(",FAIL"), "{}: {row} of {unstable}", entry.id);
        }
    }
}

/// A path file is run and analysed on every machine, timed within the axis limits and as fast as the motors
/// allow: the run ends at the end of the path, and the faster plan takes less time and more torque, or where the belts
/// bind before the motors keeps them tauter than the axis limits do, or where a gearbox's rating binds is quicker or
/// gentler, or keeps a limit over the whole path that the axis limits' plan fails or nearly fails.
///
/// The machines each on a thread of their own (`on_every_machine`): one after the other, with the ten machines of 14
/// November (arms and platforms that take seconds per analysis), the test ran past its 15 minutes.
#[test]
fn a_path_file_is_planned_run_and_analysed_for_every_machine() {
    on_every_machine(|entry| {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let file = |name: &str| {
            std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
                .join(format!("{}-{name}", entry.id))
                .to_str()
                .unwrap()
                .to_string()
        };
        // A line to the middle of the travel and one on to three quarters of it: no corner on one axis, none on two.
        let point = |share: f64| {
            sim.machine
                .axes()
                .iter()
                .map(|a| format!("{}", a.min + share * (a.max - a.min)))
                .collect::<Vec<_>>()
                .join(",")
        };
        let (path, out) = (file("path.csv"), file("path-run.csv"));
        std::fs::write(&path, format!("# two lines\nline,{}\nline,{}\n", point(0.5), point(0.75))).unwrap();
        // 3 s, or as long as the path takes and half a second where that is longer (the arm on a track's 2.5 m).
        let at =
            |share: f64| -> Vec<f64> { sim.machine.axes().iter().map(|a| a.min + share * (a.max - a.min)).collect() };
        let pieces = [sim_components::path::Piece::Line(at(0.5)), sim_components::path::Piece::Line(at(0.75))];
        let planned = sim.plan_path(&pieces, false).unwrap().last().unwrap().0;
        let time = format!("{}", f64::max(3.0, planned + 0.5));
        let run = cli(&["run", entry.id, "--path", &path, "--time", &time, "--out", &out]);
        assert!(run.status.success(), "{}", text(&run.stderr));
        let csv = std::fs::read_to_string(&out).unwrap();
        let last: Vec<f64> = csv.lines().last().unwrap().split(',').map(|v| v.parse().unwrap()).collect();
        let axis = &sim.machine.axes()[0];
        let position = last[sim.signal_index(&format!("axis.{}.position", axis.id)).unwrap()];
        assert!(
            (position - (axis.min + 0.75 * (axis.max - axis.min))).abs() < 1e-3,
            "{}: ends at {position}",
            entry.id
        );

        // Cycle time, peak torque and lowest belt tension (none without belts) of motor 1.
        let analysed = |extra: &[&str]| -> (f64, f64, f64) {
            let out = cli(&[&["analyze", entry.id, "--path", &path], extra].concat());
            assert!(out.status.success(), "{}", text(&out.stderr));
            let table = text(&out.stdout);
            let row: Vec<&str> = table.lines().nth(1).unwrap().split(',').collect();
            (row[1].parse().unwrap(), row[2].parse().unwrap(), row[7].parse().unwrap_or(f64::INFINITY))
        };
        let ((slow, gentle, slackest), (fast, hard, kept)) = (analysed(&[]), analysed(&["--time-optimal"]));
        // Where the axis limits take a belt section below what the faster plan keeps for the guides' friction
        // (`profile.tension_margin_n` above `ratings.belt_min_tension_n`), the belts bind before the motors, and that plan
        // keeps them above it, more slowly. The linear delta's sections hold 300 +- 14 N at rest, so it may change one by
        // `profile.tension_reserve` 0.5 * (286 - 75) = 105 N; the axis limits' 50 m/s2 take one to 28 N on this path.
        let cfg = entry.config();
        let floor = cfg.f64("ratings.belt_min_tension_n").unwrap_or(f64::NEG_INFINITY)
            + cfg.f64("profile.tension_margin_n").unwrap_or(0.0);
        // Where the axis limits take a gearbox's or pulley's output torque above the share of its rating the faster plan
        // keeps (`profile.torque_reserve`; a limit of that plan since 14 November), it holds the gearbox there: it is
        // quicker, or slower and gentler. The planar delta's lines within the axis limits take its gearbox 1 to 248 N m of
        // its 192 N m, the faster plan keeps 0.8 * 192 = 153.6 N m in its rigid model: 0.588 s against 0.581 s, motor 1
        // at 10.85 N m against 12.87 N m (the deltas' and the arm's other lines are quicker as before).
        let judged = |cfg: &sim_core::Config, time_optimal: bool| {
            let mut sim = sim_components::Sim::new(entry, cfg).unwrap();
            let pieces = sim_components::path::parse(&std::fs::read_to_string(&path).unwrap()).unwrap();
            let points = sim.plan_path(&pieces, time_optimal).unwrap();
            let load = sim_components::analysis::analyse_trajectory(&mut sim, points).unwrap();
            sim_components::analysis::verdicts(cfg, &load).unwrap()
        };
        let within = judged(&cfg, false);
        let reserve = cfg.f64("profile.torque_reserve").unwrap();
        let gears_bind =
            within.iter().any(|v| matches!(v.check, "gearbox-peak" | "pulley-torque") && v.value > reserve * v.limit);
        // Where the path run over and over within the axis limits fails, or nearly, a limit judged over the whole of it, the faster
        // plan keeps that limit (`profile.time_optimal_cycle_limits`, since 22 December 2026) and may be the slower one:
        // the planar delta's motor 1 rises by 140 K of its 100 K in 0.581 s, by 92 K in 0.592 s.
        let over_the_cycle = |v: &&sim_components::analysis::Verdict| {
            matches!(
                v.check,
                "motor-thermal"
                    | "motor-s1"
                    | "drive-current"
                    | "gearbox-continuous"
                    | "gearbox-life"
                    | "gearbox-gearing-life"
                    | "gearbox-thermal-speed"
                    | "strain-wave-life"
                    | "braking-resistor-continuous"
            )
        };
        // It keeps up to 12 % back for what its prediction misses, so a limit met that closely slows it as well: the arm
        // on a track's gearbox 3 carries 203.5 of its 216 N m within the axis limits.
        let slowed = within
            .iter()
            .filter(over_the_cycle)
            .any(|v| !v.ok || (!v.check.ends_with("life") && v.value > v.limit / 1.12))
            // Or where the plan without them fails one: the miniload's travel gearing lasts 363 h at 10.94 s, and as the
            // search lowers its whole torque, not its peaks alone, the plan that lasts takes 12.46 s against 11.78 s.
            || {
                let mut free = cfg.clone();
                free.set_text("profile.time_optimal_cycle_limits = false").unwrap();
                judged(&free, true).iter().filter(over_the_cycle).any(|v| !v.ok)
            };
        if slackest < floor {
            assert!(
                kept > floor,
                "{}: the faster plan takes a belt to {kept} N, the axis limits to {slackest} N",
                entry.id
            );
        } else if slowed {
            let kept = judged(&cfg, true);
            let failed: Vec<_> = kept.iter().filter(over_the_cycle).filter(|v| !v.ok).collect();
            assert!(failed.is_empty(), "{}: the faster plan fails {failed:?}", entry.id);
        } else if within.iter().any(|v| v.check == "belt-sag" && v.value > reserve * v.limit) {
            // A belt conveyor's sag likewise: 0.89 % of the 1 % allowed within the axis limits, the faster plan keeps 0.8 % in
            // its rigid model (5.99 s against 5.15 s; 3.30 s with 1.25 % allowed).
            assert!(judged(&cfg, true).iter().all(|v| v.check != "belt-sag" || v.ok), "{}: the belt sags", entry.id);
        } else if gears_bind {
            assert!(
                fast < slow || hard < gentle,
                "{}: {fast} s and {hard} N m against {slow} s and {gentle} N m",
                entry.id
            );
        } else {
            // (Mostly by more torque; the Geneva drive's pin is as quick with 0.4 % less.)
            assert!(
                fast < slow && hard > 0.99 * gentle,
                "{}: {fast} s and {hard} N m against {slow} s and {gentle} N m",
                entry.id
            );
        }

        // A line the file format does not know is named, in the chosen language.
        std::fs::write(&path, "line,0.5\ncircle,1,2\n").unwrap();
        let (en, de) =
            (cli(&["run", entry.id, "--path", &path]), cli(&["run", entry.id, "--path", &path, "--lang", "de"]));
        assert_eq!(en.status.code(), Some(2));
        assert!(
            text(&en.stderr).contains("circle,1,2")
                && text(&de.stderr).contains("circle,1,2")
                && text(&en.stderr) != text(&de.stderr)
        );
    });
}

per_machine!(sensitivity_writes_one_ranked_row_per_parameter, sensitivity);

/// The sensitivity run varies the parameters of the named config tables for every machine and prints
/// one row of relative changes per parameter, strongest first.
fn sensitivity(entry: &'static sim_core::MachineEntry) {
    {
        // The table that holds the payload: [mass], the rotary table's [table] or a platform's [platform]. An arm's
        // [arm] has one number beside its lists and its URDF (the palletiser's two more of its payload's swing, an effect
        // that is off), and the crank and cam machines' [mass] the payload alone: there the joints' [joint] comes along,
        // or the screw press's [ram], whose joint is the nut, or the belt conveyor's [belt].
        let cfg = entry.config();
        let group = payload_key(&cfg).split('.').next().unwrap();
        let numbers = cfg.leaves().iter().filter(|(p, v)| p.starts_with(&format!("{group}.")) && v.is_float()).count();
        let has = |table: &str| cfg.leaves().iter().any(|(p, _)| p.starts_with(table));
        let other = if has("joint.") {
            "joint"
        } else if has("ram.") {
            "ram"
        } else {
            "belt"
        };
        let groups: &[&str] = if group == "arm" || numbers < 2 { &[group, other] } else { &[group] };
        // From cold: the ranking and the bounds are judged here, nothing thermal, and the warm start runs every cycle once more.
        let cold = ["--set", "effects.thermal_warm_start=false"];
        let run = cli(&[
            &["sensitivity", entry.id, "--delta", "0.1"][..],
            &cold,
            &groups.iter().flat_map(|g| ["--group", g]).collect::<Vec<_>>(),
        ]
        .concat());
        assert!(run.status.success(), "{}", text(&run.stderr));
        let out = text(&run.stdout);
        let mut lines = out.lines();
        assert!(
            lines.next().unwrap().starts_with("parameter,value,low,high,peak_torque_low,peak_torque_high"),
            "{out}"
        );
        let rows: Vec<Vec<&str>> = lines.map(|l| l.split(',').collect()).collect();
        assert!(
            rows.len() >= 2 && rows.iter().all(|r| groups.contains(&r[0].split('.').next().unwrap()) && r.len() == 12),
            "{}: {out}",
            entry.id
        );
        let strength = |r: &Vec<&str>| r[4..10].iter().map(|v| v.parse::<f64>().unwrap().abs()).fold(0.0, f64::max);
        assert!(rows.windows(2).all(|w| strength(&w[0]) >= strength(&w[1]) - 1e-4), "{}: not ranked: {out}", entry.id);
        // Without bounds in the config the low and high values are the value less and plus 10 %; with bounds, the bounds
        // (the delta bounds its estimated masses).
        let number = |cell: &str| cell.parse::<f64>().unwrap();
        let expected = |r: &Vec<&str>| {
            cfg.f64s(&format!("bounds.{}", r[0])).map_or((0.9 * number(r[1]), 1.1 * number(r[1])), |b| (b[0], b[1]))
        };
        // (An arm's joint angle limits are below zero.)
        assert!(
            rows.iter().all(|r| (number(r[2]) - expected(r).0).abs() < 1e-9 * number(r[1]).abs()
                && (number(r[3]) - expected(r).1).abs() < 1e-9 * number(r[1]).abs()),
            "{out}"
        );
        // With bounds, they are the bounds: 10 N to 20 N for the Coulomb friction of both belt machines' guides.
        if cfg.get("friction_x").is_err() {
            return;
        }
        let run = cli(&[&["sensitivity", entry.id, "--group", "friction_x", "--delta", "0.1"][..], &cold].concat());
        let out = text(&run.stdout);
        let coulomb: Vec<&str> = out
            .lines()
            .find(|l| l.starts_with("friction_x.coulomb_n,"))
            .unwrap_or_else(|| panic!("{out}"))
            .split(',')
            .collect();
        assert_eq!((number(coulomb[2]), number(coulomb[3])), (10.0, 20.0), "{out}");
    }
}

/// Every machine's default cycle passes every check its config has ratings for.
#[test]
fn verdicts_judge_the_default_cycle_of_every_machine() {
    let fewest = fewest_bounds();
    on_every_machine(|entry| {
        let run = cli(&["verdicts", entry.id]);
        assert_judged(&run);
        let out = text(&run.stdout);
        let mut lines = out.lines();
        assert_eq!(lines.next().unwrap(), "check,motor,value,limit,result,unit,source,note");
        let rows: Vec<Vec<&str>> = lines.map(|l| l.split(',').collect()).collect();
        // The belt's tension where the machine has belts.
        let belted = !sim_components::Sim::new(entry, &entry.config()).unwrap().machine.belt_sections().is_empty();
        // And the gearbox's peak where the config rates a gearbox.
        let geared = has_gearbox_ratings(&entry.config());
        for check in ["motor-peak", "motor-thermal", "gearbox-peak", "dc-link-energy", "belt-tension"]
            .into_iter()
            .filter(|c| (belted || *c != "belt-tension") && (geared || *c != "gearbox-peak"))
        {
            assert!(rows.iter().any(|r| r[0] == check), "{}: no {check} in {out}", entry.id);
        }
        // As the library judges the cycle (every shipped config passes since 14 November 2026; before, the D3's
        // economy gearboxes failed `settling` and its first arm the gearing life).
        let cfg = entry.config();
        let load =
            sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap()).unwrap();
        let judged = sim_components::analysis::verdicts(&cfg, &load).unwrap();
        assert_eq!(rows.len(), judged.len(), "{}: {out}", entry.id);
        assert!(
            rows.iter()
                .zip(&judged)
                .all(|(r, v)| r.len() == 8 && r[0] == v.check && r[4] == if v.ok { "ok" } else { "FAIL" }),
            "{}: {out}",
            entry.id
        );
        // Four significant digits for every value: some tens of micrometres off the target do not print as 0.0000.
        // The place's (axes in m) where the machine has such axes, else the turn's (axes in rad): a machine whose axes
        // are all angles (an arm in joints, a table) is off by none in m.
        let placed = sim_components::Sim::new(entry, &cfg).unwrap().machine.axes().iter().any(|a| a.unit == "m");
        let (check, key) = if placed {
            ("settling", "ratings.settling_tolerance_m")
        } else {
            ("settling-angle", "ratings.settling_tolerance_rad")
        };
        let settling =
            rows.iter().find(|r| r[0] == check).unwrap_or_else(|| panic!("{}: no {check} in {out}", entry.id));
        let (value, limit) = (settling[2].parse::<f64>().unwrap(), settling[3].parse::<f64>().unwrap());
        // Off its target at all: a web line's rolls, geared to the line position on 22-bit encoders, dwell within
        // 0.3 um of web (2.765e-7 m), below the micrometre this asked before 15 November 2026.
        assert!(
            value > 1e-8
                && (value < limit) == (settling[4] == "ok")
                && limit == entry.config().f64(key).unwrap()
                && settling[2].trim_start_matches("0.0").len() >= 4,
            "{}: {settling:?}",
            entry.id
        );
        // The bands as the command line prints them, on the machine with the fewest bounded values (`fewest_bounds`):
        // it prints them alike for every machine, and every machine's bands are computed in the app's test of them
        // (`the_checks_get_error_bands_in_the_app`, with the width of the peak torque's band and its worst case).
        if entry.id != fewest.id {
            return;
        }

        // With bands: the same checks and values, each with the lowest and highest value over the config's
        // bounds around it. More friction needs more torque, so the bands have a width. From cold, here and with the
        // samples: the warm start would run each of their cycles once more, and what is judged is how the bands are
        // printed, nothing thermal. So their checks and values are those of the cycle from cold.
        let cold = ["--set", "effects.thermal_warm_start=false"];
        let run = cli(&[&["verdicts", entry.id][..], &cold].concat());
        assert_judged(&run);
        let out = text(&run.stdout);
        let rows: Vec<Vec<&str>> = out.lines().skip(1).map(|l| l.split(',').collect()).collect();
        let run = cli(&[&["verdicts", entry.id, "--bands"][..], &cold].concat());
        assert_judged(&run);
        let out = text(&run.stdout);
        assert_eq!(
            out.lines().next().unwrap(),
            "check,motor,value,limit,result,low,high,worst_case,limit_low,limit_high,unit,source,note"
        );
        let banded: Vec<Vec<&str>> = out.lines().skip(1).map(|l| l.split(',').collect()).collect();
        assert!(
            banded.len() >= rows.len() && banded.iter().zip(&rows).all(|(b, r)| b[..5] == r[..5]),
            "{}: {out}",
            entry.id
        );
        let number = |cell: &str| cell.parse::<f64>().unwrap();
        assert!(
            banded.iter().all(|b| b.len() == 13 && number(b[5]) <= number(b[2]) && number(b[2]) <= number(b[6])),
            "{}: {out}",
            entry.id
        );
        // The gearbox's peak torque, or the motor's where no gearbox is rated.
        let peak = banded.iter().find(|b| b[0] == if geared { "gearbox-peak" } else { "motor-peak" }).unwrap();
        assert!(number(peak[6]) > 1.02 * number(peak[5]) && peak[7] == "ok", "{}: {peak:?}", entry.id);

        // With samples: all bounded values between their bounds at once, and the share of the runs that pass.
        let sampled = |seed: &str| {
            let run = cli(&[&["verdicts", entry.id, "--bands", "--samples", "6", "--seed", seed][..], &cold].concat());
            assert_judged(&run);
            text(&run.stdout)
        };
        let out = sampled("1");
        assert_eq!(
            out.lines().next().unwrap(),
            "check,motor,value,limit,result,low,high,worst_case,pass_share,limit_low,limit_high,unit,source,note"
        );
        let samples: Vec<Vec<&str>> = out.lines().skip(1).map(|l| l.split(',').collect()).collect();
        // The rows of the checks the config's own cycle has come first and are its own. A check that only some runs have
        // (the SCARA's motor 3 brakes into its resistor only in some) follows, with the value of the first run that has it.
        assert!(
            samples.len() >= rows.len() && samples.iter().zip(&rows).all(|(s, r)| s[..5] == r[..5]),
            "{}: {out}",
            entry.id
        );
        assert!(samples.iter().all(|s| s.len() == 14 && (0.0..=1.0).contains(&number(s[8]))), "{}: {out}", entry.id);
        assert!(out == sampled("1") && out != sampled("2"), "{}", entry.id);
        // Samples without bands, no samples at all, half a sample and a seed without samples are refused.
        for bad in [
            &["--samples", "6"][..],
            &["--bands", "--samples", "0"],
            &["--bands", "--samples", "2.5"],
            &["--bands", "--seed", "3"],
            &["--bands", "--samples"],
        ] {
            let run = cli(&[&["verdicts", entry.id], bad].concat());
            assert!(
                run.status.code() == Some(2) && run.stdout.is_empty() && !run.stderr.is_empty(),
                "{}: {bad:?}",
                entry.id
            );
        }
    });
}

/// `verdicts --bands --worst` prints per check what `verdict_worst` finds: the worst value, its limit, the result and
/// the bounded values at their high and at their low bound, each named once; the number of cycles goes to the error
/// stream, in German with `--lang de`. Without `--bands`, or with `--samples` or `--seed`, it is refused. On the
/// machine of one motor with the fewest bounded values (`fewest_bounds`, some 300 cycles).
#[test]
fn verdicts_search_the_worst_corner_of_the_bounds() {
    use sim_components::analysis::{bounds, verdict_worst};
    // The machine with the fewest bounded values of those with one motor, so that the search stays short.
    let entry = fewest_bounds();
    // From cold, here and below: what the search prints is judged, nothing thermal, and the warm start runs each of its
    // cycles once more.
    let cold = ["--set", "effects.thermal_warm_start=false"];
    let run = cli(&[&["verdicts", entry.id, "--bands", "--worst"][..], &cold].concat());
    assert_judged(&run);
    let (out, mut cfg) = (text(&run.stdout), entry.config());
    cfg.set_text("effects.thermal_warm_start = false").unwrap();
    let bounded = bounds(&cfg).unwrap();
    let (worst, runs) = verdict_worst(entry, &cfg, &bounded).unwrap();
    // The first line; a note on the self-collision check may follow (`verdicts_say_where_the_machines_own_parts_...`).
    assert_eq!(
        text(&run.stderr).lines().next(),
        Some(format!("Cycles simulated in the search for the worst corners: {runs}").as_str())
    );
    let mut lines = out.lines();
    assert_eq!(lines.next().unwrap(), "check,motor,worst,limit,worst_case,at_high_bound,at_low_bound,unit,source,note");
    let rows: Vec<Vec<&str>> = lines.map(|l| l.split(',').collect()).collect();
    assert_eq!(rows.len(), worst.len(), "{out}");
    for (row, w) in rows.iter().zip(&worst) {
        let number = |cell: &str| cell.parse::<f64>().unwrap();
        assert!(
            row.len() == 10 && row[0] == w.verdict.check && (number(row[2]) / w.verdict.value - 1.0).abs() < 1e-3,
            "{row:?} against {w:?}"
        );
        assert_eq!(row[4], if w.verdict.ok { "ok" } else { "FAIL" });
        for (bound, high) in bounded.iter().zip(&w.high) {
            let named = |cell: &str| cell.split(';').any(|path| path == bound.0);
            assert!(
                named(row[5]) == (*high == Some(true)) && named(row[6]) == (*high == Some(false)),
                "{}: {row:?}",
                bound.0
            );
        }
    }
    let german = cli(&[&["verdicts", entry.id, "--bands", "--worst", "--lang", "de"][..], &cold].concat());
    assert!(
        text(&german.stderr).starts_with("Für die Suche nach den ungünstigsten Ecken simulierte Zyklen: ")
            && text(&german.stdout) == out
    );
    for bad in [&["--worst"][..], &["--bands", "--worst", "--samples", "6"], &["--bands", "--worst", "--seed", "2"]] {
        let run = cli(&[&["verdicts", entry.id], bad].concat());
        assert!(
            run.status.code() == Some(2) && run.stdout.is_empty() && text(&run.stderr).contains("--worst"),
            "{bad:?}: {}",
            text(&run.stderr)
        );
    }
}

/// A trace written by `run` replays onto itself: simulated torque and following error stay within 0.5 % (RMS)
/// and 5 % (peak) of the largest measured value. Fitted against the config that made it, the fit finds the
/// config's own masses and friction, and in a sweep of the config its own resonance. And a file that is no
/// trace is refused in the chosen language. Since 13 November also the machines whose motors do not turn in
/// proportion to their axes or whose inertia changes with the pose (the delta, the SCARA, the arm), which are
/// fitted in their motors' coordinates (`identify::fit_joints`).
#[test]
fn a_trace_from_run_replays_onto_itself_and_fits_its_own_config() {
    on_every_machine(|entry| {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        // Of the config the trace is fitted with, without the payload: the disc cam's inertia varies by 6.2 % over its
        // range with it, by 4.1 % without (`trace::PER_AXIS_SPREAD`).
        let mut empty = entry.config();
        empty.set_text("effects.payload = false").unwrap();
        let per_axis = sim_components::trace::per_axis_fit((entry.build)(&empty).unwrap().as_ref());
        let file = |name: &str| {
            std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
                .join(format!("{}-{name}.csv", entry.id))
                .to_str()
                .unwrap()
                .to_string()
        };
        let (trace, overlay) = (file("trace"), file("overlay"));
        let table = |args: &[&str]| -> Vec<Vec<String>> {
            let out = cli(args);
            assert!(out.status.success(), "{}", text(&out.stderr));
            text(&out.stdout).lines().skip(1).map(|l| l.split(',').map(String::from).collect()).collect()
        };
        // One pass of the cycle moves every axis in both directions. The gripper stays empty, because
        // a trace does not say when a payload comes and goes. And the encoders count without steps: their quantisation noise
        // is not replayed sample by sample (the linear motor's 1 um scale under its stiff velocity loop makes some 10 N of it).
        let no_payload = ["--set", "effects.payload=false", "--set", "effects.encoder_resolution=false"];
        // 6.2 s, or one pass where that is longer: the fit needs every axis in both directions (a belt conveyor's way back).
        let mut pass = sim_components::Sim::new(entry, &empty).unwrap();
        pass.command(sim_components::Command::StartCycle).unwrap();
        while pass.control.cycle_passes() < 2 && pass.time() < 60.0 {
            pass.step();
        }
        let time = f64::max(6.2, (pass.time() * 1e3).ceil() / 1e3);
        let seconds = format!("{time:.3}");
        table(&[&["run", entry.id, "--cycle", "--time", &seconds, "--out", &trace], &no_payload[..]].concat());

        let summary = table(&[&["replay", entry.id, "--trace", &trace, "--out", &overlay], &no_payload[..]].concat());
        // The overlay file is `overlay_csv`, which the app exports too.
        let mut cfg = entry.config();
        cfg.set_text("effects.payload = false").unwrap();
        cfg.set_text("effects.encoder_resolution = false").unwrap();
        let measured =
            sim_components::trace::Trace::parse(&std::fs::read_to_string(&trace).unwrap(), sim.machine.motors())
                .unwrap();
        let simulated = sim_components::trace::replay(entry, &cfg, &measured).unwrap();
        let ids: Vec<&str> = sim.machine.motors().iter().map(|m| m.id).collect();
        assert!(
            std::fs::read_to_string(&overlay).unwrap()
                == sim_components::trace::overlay_csv(&ids, &measured, &simulated),
            "{}: overlay",
            entry.id
        );
        let rows: Vec<Vec<f64>> = std::fs::read_to_string(&overlay)
            .unwrap()
            .lines()
            .skip(1)
            .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
            .collect();
        assert_eq!((summary.len(), rows.len()), (sim.machine.motors().len(), (time * 1e3).round() as usize + 1));
        for (k, motor) in summary.iter().enumerate() {
            // Per motor the overlay has measured and simulated torque, speed and following error.
            let largest = |column: usize| rows.iter().map(|r| r[1 + 6 * k + column].abs()).fold(0.0, f64::max);
            // Mixed machines have two sets of four columns. Only the matching units may have a value.
            let offset = if motor.len() == 9 {
                let linear = sim.machine.motor_linear(k);
                let unused = if linear { 1..5 } else { 5..9 };
                assert!(motor[unused].iter().all(String::is_empty));
                if linear { 4 } else { 0 }
            } else {
                assert_eq!(motor.len(), 5);
                0
            };
            let value = |column: usize| motor[column + offset].parse::<f64>().unwrap();
            for (rms, peak, measured) in [(value(1), value(2), largest(0)), (value(3), value(4), largest(4))] {
                assert!(
                    rms < 0.005 * measured && peak < 0.05 * measured,
                    "{} {motor:?}: RMS {rms}, peak {peak}, largest value {measured}",
                    entry.id
                );
            }
        }

        let fit = table(&[&["fit", entry.id, "--trace", &trace], &no_payload[..]].concat());
        // Per axis four values; in the motors' coordinates four per motor, and no payload's factor without a payload; on
        // the SCARA and the arm then the links' values the trace tells apart.
        let (count, checked) = if per_axis {
            // An axis whose every move one way is over within the fit's window of twice 40 ms, or that stands, has none
            // (a planar motor's lift of 1.5 mm in 73 ms, its idle tilt).
            let fitted = sim.machine.axes().iter().zip(&measured.tool_rates).filter(|(axis, rates)| {
                let slow = 0.05 * axis.max_vel;
                let way = |sign: f64| rates[0].windows(80).any(|w| w.iter().all(|v| sign * v > slow));
                way(1.0) && way(-1.0) || fit.iter().any(|r| r[1] == axis.id)
            });
            (fitted.count(), ["moved_mass_kg", "coulomb_friction_n"])
        } else {
            // Every machine's cycle fits: the four-arm delta's 60 ms lifts too, since the fit smooths over its lowest
            // mode's period (23 ms) instead of 40 ms (`identify::smoothing_span`).
            (sim.machine.motors().len(), ["coulomb_friction_nm"; 2])
        };
        // After an axis's four values, the friction beyond its sliding level where the trace tells it
        // (`identify::friction_details`): each at most once per axis, with a finite value and error, the presliding
        // stiffness only with an error below its value. None in the motors' coordinates.
        let details = sim_components::identify::FRICTION_DETAILS;
        let detail_rows: Vec<&Vec<String>> = fit.iter().filter(|r| details.contains(&r[0].as_str())).collect();
        for row in &detail_rows {
            let [fitted, error] = [3, 4].map(|c| row[c].parse::<f64>().unwrap());
            assert!(per_axis && fitted.is_finite() && error.is_finite(), "{}: {row:?}", entry.id);
            assert!(row[0] != "presliding_stiffness_n_m" || error < fitted.abs(), "{}: {row:?}", entry.id);
            assert_eq!(detail_rows.iter().filter(|r| r[0] == row[0] && r[1] == row[1]).count(), 1, "{}", entry.id);
        }
        let core = fit.iter().filter(|r| !r[0].starts_with("link_") && !details.contains(&r[0].as_str())).count();
        assert_eq!(core, 4 * count, "{}: {fit:?}", entry.id);
        for row in fit.iter().filter(|r| checked.contains(&r[0].as_str())) {
            let [config, fitted, error] = [2, 3, 4].map(|c| row[c].parse::<f64>().unwrap());
            // Within three standard errors, which hold the noise and what else the trace has that the replay has not
            // (`identify::difference_share`, `row_errors`) and are never 0. Measured (17 November 2026) over all 430
            // values of every machine: (fitted − config) / error 0.16 RMS, at most 0.89 (the planar cable-driven platform); before
            // the errors took the difference row by row 0.22 RMS without the cable-driven platforms, the SCARA at 2.07, the cable-driven
            // platforms at 4.0 and 5.8, which a 1 % allowance hid.
            // (A mover that floats has no Coulomb friction to be found, on its axes or in its motors.)
            let contacts = 0..sim.machine.friction_contacts().len();
            let floats = row[0].starts_with("coulomb")
                && cfg.f64("motor.friction_coulomb_nm").is_ok_and(|c| c == 0.0)
                && contacts.into_iter().all(|i| sim.machine.friction_curve(i, 1.0, 1.0)[0] == 0.0);
            assert!(
                (config > 0.0 || floats) && error > 0.0 && (fitted - config).abs() < 3.0 * error,
                "{}: {row:?}",
                entry.id
            );
        }

        // A file that is no trace is refused, in the chosen language.
        let (en, de) = (
            cli(&["replay", entry.id, "--trace", &overlay]),
            cli(&["replay", entry.id, "--trace", &overlay, "--lang", "de"]),
        );
        assert_eq!(en.status.code(), Some(2));
        assert!(
            text(&en.stderr).contains("angle_setpoint")
                && text(&de.stderr).contains("angle_setpoint")
                && text(&en.stderr) != text(&de.stderr)
        );

        // Stage 2 on a sweep of the config itself: the dip is where the config has it. Where the first motor has no dip in
        // this range (a belt's is there; the screw's, the table's gear's and a linear motor without transmission are not),
        // stage 2 has nothing to fit. Without the gearboxes' lost motion, as without the payload above: its flanks' band and
        // hysteresis make the stiffness depend on the amplitude, which the fitted resonance does not describe (with it,
        // switched on for the planar delta's SP100 on 14 November, the dip lay 2 % below the config's resonance).
        let mut cfg = entry.config();
        let linear: &[&str] = if cfg.bool("effects.gearbox_lost_motion").is_ok() {
            cfg.set_text("effects.gearbox_lost_motion = false").unwrap();
            &["--set", "effects.gearbox_lost_motion=false"]
        } else {
            &[]
        };
        let dip = |from: f64, count: usize| {
            let frequencies = sim_components::analysis::log_spaced(from, 130.0, count);
            sim_components::identify::resonance(
                &sim_components::analysis::frequency_sweep(entry, &cfg, 0, &frequencies, 1.5).unwrap(),
            )
        };
        if dip(50.0, 30).is_none() {
            return;
        }
        // From 15 Hz where the machine's own resonance is lower (the four-arm delta's 27.4 Hz, since its arms are tube and
        // hub and its gearboxes have one stiffness curve): the dip above 50 Hz is a nick of 1.4 times, no resonance.
        let (from, count) = if dip(15.0, 50).is_some_and(|r| r.frequency < 50.0) { (15.0, 50) } else { (50.0, 30) };
        let (first, points) = (from.to_string(), count.to_string());
        let sweep = file("sweep");
        let large = [&["--amplitude", "1.5"][..], linear].concat();
        table(
            &[&["sweep", entry.id, "--from", &first, "--to", "130", "--count", &points, "--out", &sweep], &large[..]]
                .concat(),
        );
        let fit = table(&[&["fit", entry.id, "--sweep", &sweep], &large[..]].concat());
        assert_eq!(
            (fit.len(), fit[0][0].as_str(), fit[1][0].as_str()),
            (2, "resonance_hz", "resonance_damping"),
            "{}: {fit:?}",
            entry.id
        );
        let (config, fitted): (f64, f64) = (fit[0][2].parse().unwrap(), fit[0][3].parse().unwrap());
        assert!(config > from && config < 130.0 && (fitted / config - 1.0).abs() < 1e-3, "{}: {fit:?}", entry.id);
        // The numbers of `fit_sweep`, which the app shows too.
        let measured = sim_components::identify::parse_sweep(&std::fs::read_to_string(&sweep).unwrap()).unwrap();
        let shared = sim_components::identify::fit_sweep(entry, &cfg, 0, &measured, 1.5).unwrap().unwrap();
        assert_eq!(
            fit[0][2..],
            [
                format!("{:.6e}", shared.config.frequency),
                format!("{:.6e}", shared.fitted.frequency),
                format!("{:.3e}", shared.fitted.frequency_error),
                "Hz".to_string()
            ]
        );
        assert_eq!(
            fit[1][2..],
            [
                format!("{:.6e}", shared.config.damping),
                format!("{:.6e}", shared.fitted.damping),
                String::new(),
                String::new()
            ]
        );
        // The same file with its rows from high to low frequency gives the same fit. It gave a negative damping.
        let written = std::fs::read_to_string(&sweep).unwrap();
        let mut lines: Vec<&str> = written.lines().collect();
        lines[1..].reverse();
        let falling = file("sweep-falling");
        std::fs::write(&falling, lines.join("\n")).unwrap();
        assert_eq!(table(&[&["fit", entry.id, "--sweep", &falling], &large[..]].concat()), fit, "{}", entry.id);
    });
}

/// `--motor` and `--gearbox` name parts for every command; a part the catalogue does not have is refused in
/// the chosen language. Judged by what the named part itself brings: the gearbox's peak torque and the motor's use of its
/// curve, each on its own. (Until 25 December 2026 by the ratio of the two values, which falls together with the own parts'
/// where both change alike: the SCARA's gearbox peak twice, 41.4 and 83.5 N m, and its motor's use 1.84 times, 0.0710 and
/// 0.1308, 582.5 against 638.6.) One pass of the cycle, without the passes to the warm state: a machine the named parts cannot
/// carry falls onto its stops, and is then slow to simulate (the platform on cranks 95 s a pass, over 10 min with them).
fn named_parts_change_the_verdicts(entry: &sim_core::MachineEntry) {
    // A machine without a rated gearbox (a screw's or a linear motor's coupling of ratio 1) has no gearbox to exchange
    // and no `gearbox-peak`: there the motor alone is named, and the use of its curve changes.
    let geared = has_gearbox_ratings(&entry.config());
    let used = |extra: &[&str]| -> [f64; 2] {
        let warm = entry.config().get("effects.thermal_warm_start").is_ok();
        let cold: &[&str] = if warm { &["--set", "effects.thermal_warm_start=false"] } else { &[] };
        let out = cli(&[&["verdicts", entry.id], extra, cold].concat());
        assert_judged(&out);
        let table = text(&out.stdout);
        // Of the first motor the named parts reach: one with parts of its own (`[parts.<id>]`, the arm on a
        // track's motor 1) keeps them.
        let first = {
            let cfg = entry.config();
            let ids: Vec<&str> = (entry.build)(&cfg).unwrap().motors().iter().map(|m| m.id).collect();
            let own = ids.iter().position(|id| cfg.get(&format!("parts.{id}")).is_err());
            ids[own.unwrap_or(0)]
        };
        let value = |check: &str, column: usize| {
            let row = table.lines().find(|l| l.starts_with(&format!("{check},{first},")));
            let row = row.or_else(|| table.lines().find(|l| l.starts_with(check))).unwrap();
            row.split(',').nth(column).unwrap().parse::<f64>().unwrap()
        };
        [value("motor-peak", 2), if geared { value("gearbox-peak", 3) } else { 0.0 }]
    };
    // A linear motor machine (`[linear_motor]`, a track's movers) takes a linear motor, here Beckhoff's at its supply:
    // the AL8042-0E, 460 N peak, on a mover twice as heavy with its 1.5 kg coil (2.55 against 1.25 kg), uses 0.199 of
    // its peak where the own coil set uses 0.445 of 104.5 N (by hand 46.5 N x 2.04 / 460 N = 0.206). The AL8021-0E's
    // 120 N are used 0.480, too close to the own 0.445 to tell the part from the noise.
    let linear = sim_components::catalog::is_linear_motor(&entry.config());
    let parts: &[&str] = if linear {
        &["--motor", "AL8042-0E", "--supply", "beckhoff-400v"]
    } else if geared {
        &["--motor", "1FK2104-5AK", "--gearbox", "NRK070-04-7"]
    } else {
        &["--motor", "1FK2104-5AK"]
    };
    let (own, named) = (used(&[]), used(parts));
    let changed = |k: usize| named[k] > 0.0 && (named[k] / own[k] - 1.0).abs() > 0.1;
    assert!(changed(0) && (!geared || changed(1)), "{}: {own:?} and {named:?}", entry.id);
    let (en, de) = (
        cli(&["run", entry.id, "--motor", "1FK9999-0AA"]),
        cli(&["run", entry.id, "--motor", "1FK9999-0AA", "--lang", "de"]),
    );
    assert_eq!(en.status.code(), Some(2));
    assert!(
        text(&en.stderr).contains("1FK9999-0AA")
            && text(&de.stderr).contains("1FK9999-0AA")
            && text(&en.stderr) != text(&de.stderr)
    );
}

per_machine!(parts_are_named_on_the_command_line, named_parts_change_the_verdicts);

/// `run --disable-at` switches the drives off on the way: from then on no motor has current (a coasting rotor keeps its iron drag) and the axes do
/// not go where the same run with the drives on takes them. A machine with holding brakes stands still when
/// disabled at rest, and disabled on the way it stops elsewhere than without them (where an axis coasts or falls).
#[test]
fn a_run_can_disable_the_drives_on_the_way() {
    let mut not_driven = 0;
    for entry in MACHINES {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let rows = |args: &[&str]| -> Vec<Vec<f64>> {
            let out = cli(&[&["run", entry.id, "--time", "1.0"], args].concat());
            assert!(out.status.success(), "{}", text(&out.stderr));
            text(&out.stdout).lines().skip(1).map(|l| l.split(',').map(|v| v.parse().unwrap()).collect()).collect()
        };
        let torques: Vec<usize> =
            sim.machine.motors().iter().map(|m| sim.signal_index(&format!("motor.{}.torque", m.id)).unwrap()).collect();
        let positions: Vec<usize> =
            sim.machine.axes().iter().map(|a| sim.signal_index(&format!("axis.{}.position", a.id)).unwrap()).collect();
        let on = rows(&["--cycle"]);
        // One row per millisecond. At 0.3 s, or at 0.1 s where every axis stands in a dwell then (the dual-arm SCARA's quills are
        // down: without brakes they only sank, 3.4 mm in 0.7 s).
        let speeds: Vec<usize> =
            sim.machine.axes().iter().map(|a| sim.signal_index(&format!("axis.{}.velocity", a.id)).unwrap()).collect();
        let at = if speeds.iter().all(|&i| on[300][i].abs() < 1e-2) { 100 } else { 300 };
        let disabled = format!("{}", at as f64 * 1e-3);
        let off = rows(&["--cycle", "--disable-at", &disabled]);
        // The same up to then, and no torque after.
        assert_eq!(on[..=at], off[..=at], "{}", entry.id);
        assert!(off[..=at].iter().any(|row| torques.iter().any(|&i| row[i] != 0.0)), "{}", entry.id);
        // No current: what torque is left is the coasting rotor's iron drag (effects.iron_loss, `Drive::disabled_step`).
        let currents: Vec<usize> = sim
            .machine
            .motors()
            .iter()
            .map(|m| sim.signal_index(&format!("motor.{}.current", m.id)).unwrap())
            .collect();
        assert!(
            off[at + 1..].iter().all(|row| currents.iter().all(|&i| row[i] == 0.0)),
            "{}: current after disabling",
            entry.id
        );
        assert!(
            positions.iter().any(|&i| (on[1000][i] - off[1000][i]).abs() > 0.01),
            "{}: disabling changed nothing",
            entry.id
        );

        // Where the brakes are on: a machine without any (a track's movers, holding_brake off) coasts as it is free.
        if entry.config().bool("effects.holding_brake").unwrap_or(false) {
            // How far the axes are after a second from where another run (or this one at its start) has them.
            let apart = |a: &[f64], b: &[f64]| positions.iter().map(|&i| (a[i] - b[i]).abs()).fold(0.0, f64::max);
            let (at_rest, free) = (
                rows(&["--disable-at", "0.1"]),
                rows(&["--cycle", "--disable-at", &disabled, "--set", "effects.holding_brake=false"]),
            );
            let (held, released) = (apart(&at_rest[1000], &at_rest[0]), apart(&off[1000], &free[1000]));
            // The screw press stands at its dead centre then: nothing drives it on, brakes or none (0.2 mm in 0.7 s).
            let driven = apart(&free[1000], &free[at + 30]) > 1e-3;
            not_driven += u32::from(!driven);
            assert!(
                held < 1e-4 && (released > 0.01 || !driven),
                "{}: moved {held} m with brakes, {released} m from there without",
                entry.id
            );
        }
    }
    assert!(not_driven <= 1, "{not_driven} machines that nothing drives on");
}

/// `run --stop-at` stops the machine in the category of `--stop-category`: in category 0 the torque is off from then on,
/// in category 2 it holds with torque on, at rest; a category beyond 2 is refused. `stop` writes one row per stop and
/// the worst again, the worst having the longest tool distance, and says the verdicts on it.
#[test]
fn a_run_can_stop_the_machine_and_stop_finds_the_worst_moment() {
    // The list's second machine: one motor `m` on one axis `x`.
    let entry = MACHINES[1];
    let rows = |args: &[&str]| -> Vec<Vec<f64>> {
        let out = cli(&[&["run", entry.id, "--cycle", "--time", "1.0"], args].concat());
        assert!(out.status.success(), "{}", text(&out.stderr));
        text(&out.stdout).lines().skip(1).map(|l| l.split(',').map(|v| v.parse().unwrap()).collect()).collect()
    };
    let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    let (torque, x) = (sim.signal_index("motor.m.torque").unwrap(), sim.signal_index("axis.x.position").unwrap());
    let off = rows(&["--stop-at", "0.3", "--stop-category", "0"]);
    assert!(off[301..].iter().all(|row| row[torque] == 0.0));
    let held = rows(&["--stop-at", "0.3", "--stop-category", "2"]);
    assert!(held[320][torque] != 0.0 && (held[1000][x] - held[600][x]).abs() < 1e-5, "{:?}", held[1000]);
    let refused = cli(&["run", entry.id, "--cycle", "--stop-at", "0.3", "--stop-category", "3"]);
    assert!(!refused.status.success() && text(&refused.stderr).contains("--stop-category 3"));

    // A rating no default config has: added in a config file.
    let file = std::env::temp_dir().join(format!("sim-cli-stop-{}.toml", std::process::id()));
    let rated = entry.default_config.replacen("[ratings]\n", "[ratings]\nmax_stopping_distance_m = 0.01\n", 1);
    std::fs::write(&file, rated).unwrap();
    let out = cli(&["stop", entry.id, "--category", "1", "--points", "4", "--config", file.to_str().unwrap()]);
    std::fs::remove_file(&file).unwrap();
    // The stopping distance fails its rating (said below): the table is whole and the exit code is 1.
    assert_eq!(out.status.code(), Some(1), "{}", text(&out.stderr));
    let lines: Vec<Vec<String>> =
        text(&out.stdout).lines().skip(1).map(|l| l.split(',').map(String::from).collect()).collect();
    let (worst, all) = lines.split_last().unwrap();
    assert_eq!(worst[0], "worst");
    let longest = all.iter().map(|r| r[2].parse::<f64>().unwrap()).fold(0.0, f64::max);
    assert!(worst[2].parse::<f64>().unwrap() == longest && longest > 0.01, "{worst:?}");
    let said = text(&out.stderr);
    assert!(said.contains("stopping-distance") && said.contains("FAIL") && said.contains("stop-dc-link"), "{said}");
    // The brake's work is the last column and unjudged, its delay counted with the switch off; both are said.
    assert!(text(&out.stdout).lines().next().unwrap().ends_with(",m_brake_work[J]"), "{}", text(&out.stdout));
    assert!(said.contains("ratings.brake_max_work_j") && said.contains("brake.engage_delay_s = 0.03"), "{said}");
    let set = ["--points", "0", "--set", "effects.brake_delay=true", "--set", "ratings.brake_max_work_j=0.001"];
    let judged = cli(&[&["stop", entry.id][..], &set].concat());
    let said = text(&judged.stderr);
    assert_eq!(judged.status.code(), Some(1), "{said}");
    assert!(said.contains("brake-work (m): ") && !said.contains("brake.engage_delay_s"), "{said}");
}

/// Runs the command line and gives up after a minute: for mistakes that used to make it run for ever.
fn cli_returns(args: &[&str]) -> Output {
    use std::process::Stdio;
    let mut child = Command::new(env!("CARGO_BIN_EXE_sim-cli"))
        .args(args)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let start = std::time::Instant::now();
    while child.try_wait().unwrap().is_none() {
        if start.elapsed() > std::time::Duration::from_secs(60) {
            child.kill().unwrap();
            panic!("{args:?} does not return");
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    child.wait_with_output().unwrap()
}

/// Refused with exit code 2 and a message that names `word`, in both languages, and nothing written.
fn refused(args: &[&str], word: &str) {
    let (en, de) = (cli_returns(args), cli_returns(&[args, &["--lang", "de"]].concat()));
    assert_eq!((en.status.code(), de.status.code()), (Some(2), Some(2)), "{args:?}: {}", text(&en.stderr));
    assert!(
        text(&en.stderr).contains(word) && text(&de.stderr).contains(word),
        "{args:?}: {} / {}",
        text(&en.stderr),
        text(&de.stderr)
    );
    assert!(text(&en.stderr) != text(&de.stderr) && en.stdout.is_empty(), "{args:?}: {}", text(&en.stderr));
}

/// What first use gets wrong is refused with exit code 2 and with what to write instead. A word too many was ignored
/// (`verdicts A B` judged A and exited 0), a report under any other ending was HTML, and the rest named no way on.
#[test]
fn first_mistakes_are_refused_with_what_was_meant() {
    let id = one_belt_axis().id;
    let axis = one_belt_axis().config();
    let axis = (one_belt_axis().build)(&axis).unwrap().axes()[0].id;
    refused(&["verdicts", id, MACHINES[0].id], MACHINES[0].id);
    refused(&["run", id, "cycle"], "--cycle?");
    refused(&["list", "foo"], "sim-cli help list");
    refused(&["verdicts", "--machine-file", "machines/x.toml", id], id);
    // The machine by its name: in capitals, one letter off, or shipped as a file.
    let file = "hydraulic-axis";
    refused(&["run", &id.to_uppercase()], &format!("{id}?"));
    refused(&["run", &id[1..]], &format!("{id}?"));
    refused(&["run", file], &format!("--machine-file machines/{file}.toml"));
    refused(&["run"], "--machine-file");
    // How many values, and which number is which axis.
    refused(&["run", id, "--move", "0.1,0.2"], &format!("(2 ≠ 1: {axis})"));
    refused(&["step", id, "--axis", "foo"], &format!("--axis-index 0 = {axis}"));
    refused(&["run", id, "--set", "mass.payload_kg"], "--set mass.payload_kg=3");
    refused(&["search", id, "--rank-by", "foo"], "foo");
    // An effect and a fault it has not got: the ones it has.
    refused(&["compare", id, "--effect", "foo"], "guide_friction");
    refused(&["faults", id, "--fault", "foo"], "guide:friction");
    refused(&["report", id], "--out");
    for (command, option, file) in [
        ("report", "--out", "x.docx"),
        ("report", "--out", "x"),
        ("workspace", "--report", "x.txt"),
        ("verdicts", "--out", "x.pdf"),
        ("run", "--out", "x.ods"),
    ] {
        refused(&[command, id, option, file], &format!("{option} {file} (."));
        assert!(!std::path::Path::new(file).exists(), "{file}");
    }
    // `--size` takes a value for every command but `line`.
    let step = |args: &[&str]| cli(&[&["step"], args].concat()).stdout;
    let answer = step(&[id, "--size=0.01"]);
    assert!(!answer.is_empty() && answer == step(&["--size", "0.01", id]));
}

/// `export` by the file's ending: a workbook with the tables of four commands, one command's own table as a workbook, and
/// the options and endings it does not take.
#[test]
fn export_writes_what_the_ending_says() {
    let id = one_belt_axis().id;
    let path = |name: &str| format!("{}/{name}", env!("CARGO_TARGET_TMPDIR"));
    let sheets = |path: &str| {
        let files = sim_core::zip::unzip(&std::fs::read(path).unwrap()).unwrap();
        let book = &files.iter().find(|(n, _)| n == "xl/workbook.xml").unwrap().1;
        let book = String::from_utf8(book.clone()).unwrap();
        book.split("<sheet name=\"").skip(1).map(|s| s.split('"').next().unwrap().to_string()).collect::<Vec<_>>()
    };
    let (all, one, model) = (path("export-all.xlsx"), path("export-one.xlsx"), path("export.xml"));
    assert!(cli(&["export", id, "--out", &all, "--time", "0.05"]).status.success());
    assert_eq!(sheets(&all), ["analyze", "verdicts", "parts", "run"]);
    assert!(cli(&["analyze", id, "--out", &one]).status.success());
    assert_eq!(sheets(&one), ["analyze"]);
    assert!(cli(&["export", id, "--out", &model]).status.success());
    assert!(std::fs::read_to_string(&model).unwrap().contains("<mujoco"));
    refused(&["export", id], "--out");
    refused(&["export", id, "--out", "x.dwg"], ".xlsx, .3mf, .xml");
    refused(&["export", id, "--out", &model, "--time", "1"], "--time");
}

/// The errors of a config or trajectory file name the file and, where there is one, the line; a machine file given as a
/// config is said to be one; a table as Excel writes it in German (`;` and a decimal comma) is read as the other.
#[test]
fn errors_in_files_name_the_file_and_the_line() {
    let entry = one_belt_axis();
    let file = |name: &str, content: &str| {
        let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
        std::fs::write(&path, content).unwrap();
        path.to_str().unwrap().to_string()
    };
    let config = |name: &str, content: &str, word: &str| {
        let path = file(name, content);
        refused(&["run", entry.id, "--config", &path], &path);
        refused(&["run", entry.id, "--config", &path], word);
    };
    config("empty.toml", "", "format_version = 1");
    config("unclosed.toml", "format_version = 1\n[mass\n", "line 2");
    let whole = entry.default_config;
    let line = whole.lines().position(|l| l.starts_with("carriage_kg")).unwrap() + 1;
    let misspelt = whole.replace("\ncarriage_kg", "\ncariage_kg");
    config("misspelt.toml", &misspelt, &format!("misspelt.toml:{line}: mass.cariage_kg ("));
    let long = file("long.toml", &format!("format_version = 1\na = \"{}\n", "x".repeat(5000)));
    assert!(cli(&["run", entry.id, "--config", &long]).stderr.len() < 1000);
    let machine = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/single-axis.toml");
    refused(&["run", entry.id, "--config", machine], "--machine-file");

    let run = |path: &str| cli(&["run", entry.id, "--trajectory", path, "--time", "0.2"]);
    let english = run(&file("comma.csv", "t,x\n0,0.1\n0.5,0.15\n1,0.15\n"));
    let german = run(&file("semicolon.csv", "\u{feff}t;x\r\n0;0,1\r\n0,5;0,15\r\n1;0,15\r\n"));
    assert!(english.status.success() && !english.stdout.is_empty(), "{}", text(&english.stderr));
    assert_eq!(text(&english.stdout), text(&german.stdout), "{}", text(&german.stderr));
    refused(
        &["run", entry.id, "--trajectory", &file("blanks.csv", "t x\n0.0 0.1\n0.5 0.2\n")],
        "blanks.csv:2: 0.0 0.1",
    );
    refused(&["run", entry.id, "--trajectory", &file("two.csv", "0,0.1,0.1\n1,0.2,0.2\n")], "(2 ≠ 1");
    refused(&["run", entry.id, "--trajectory", &file("none.csv", "t,x\n")], "none.csv");
}

/// A misspelt option was ignored (`run MACHINE --cylce` simulated a standing machine and exited 0), of two
/// motions one was dropped, and an option without its value fell back on the default. Each is refused.
#[test]
fn misspelt_conflicting_and_incomplete_options_are_refused() {
    let id = MACHINES[0].id;
    refused(&["run", id, "--cylce"], "--cylce");
    // An option of another command is as unknown as a misspelt one.
    refused(&["verdicts", id, "--cycle"], "--cycle");
    refused(&["list", "--bands"], "--bands");
    refused(&["run", id, "--cycle", "--move", "0.5,0.2"], "--cycle --move");
    refused(&["analyze", id, "--trajectory", "a.csv", "--path", "b.csv"], "--trajectory --path");
    refused(&["run", id, "--cycle", "--time"], "--time");
    refused(&["run", id, "--time", "--cycle"], "--time");
    refused(&["run", id, "--set"], "--set");
    // "inf" parses as a number, and a run for an infinite time never returned.
    refused(&["run", id, "--time", "inf"], "--time inf");
    assert_eq!(cli(&["list", "--lang", "fr"]).status.code(), Some(2));
    // What is spelt right still runs.
    assert!(cli(&["run", id, "--cycle", "--time", "0.01", "--every", "16", "--disable-at", "0.005"]).status.success());
}

/// `sweep --from 0` and `bode --from 0` never returned (a period without end), and a negative frequency
/// gave numbers that mean nothing. A frequency has to be finite and above zero, also in a file for `fit`.
#[test]
fn frequencies_that_are_not_above_zero_are_refused() {
    let id = MACHINES[0].id;
    for command in ["sweep", "bode"] {
        refused(&[command, id, "--from", "0", "--count", "3"], "frequency");
        refused(&[command, id, "--from", "-5", "--to", "-50", "--count", "3"], "frequency");
        refused(&[command, id, "--to", "nan", "--count", "3"], "--to nan");
    }
    let sweep = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("sweep-from-zero.csv");
    std::fs::write(&sweep, "frequency_hz,gain_rad_s_per_nm\n0,1.0\n10,0.1\n").unwrap();
    let fit = cli_returns(&["fit", id, "--sweep", sweep.to_str().unwrap()]);
    assert!(fit.status.code() == Some(2) && text(&fit.stderr).contains("frequency"), "{}", text(&fit.stderr));
}

/// `fit` on a sweep without a resonance dip said so and exited 0. It fails like any other failure, with
/// exit code 2 and the message in the chosen language, after writing what it has.
#[test]
fn fit_without_a_resonance_dip_fails() {
    let id = MACHINES[0].id;
    let sweep = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("sweep-without-dip.csv");
    // A pure inertia: the gain falls with 1 / f and has no dip.
    let rows: Vec<String> = (5..=13).map(|n| format!("{},{}", 10 * n, 1.0 / n as f64)).collect();
    std::fs::write(&sweep, format!("frequency_hz,gain_rad_s_per_nm\n{}\n", rows.join("\n"))).unwrap();
    let (en, de) = (
        cli(&["fit", id, "--sweep", sweep.to_str().unwrap()]),
        cli(&["fit", id, "--sweep", sweep.to_str().unwrap(), "--lang", "de"]),
    );
    assert_eq!((en.status.code(), de.status.code()), (Some(2), Some(2)));
    assert!(
        text(&en.stderr).contains("No stiffness fitted") && text(&de.stderr).contains("Keine Steifigkeit"),
        "{} / {}",
        text(&en.stderr),
        text(&de.stderr)
    );
    assert_eq!(text(&en.stdout).trim(), "quantity,of,config,fitted,standard_error,units");
}

/// `fit --stiffness`: the belt's stiffness from a move's own trace, as `identify::fit_move_stiffness` gives it, a row with
/// the factor and two with the ringing; a trace whose moves do not ring the belt fails with exit code 2 and says so
/// in the chosen language, after the rest of the table; a config without the key named by `--stiffness-key` too. The
/// accuracy is `the_belt_stiffness_is_fitted_to_a_moves_trace_and_a_tiny_move_is_refused` (sim-machines).
#[test]
fn the_belt_stiffness_is_fitted_to_a_moves_trace_on_the_command_line() {
    let entry = one_belt_axis();
    let file = |name: &str| {
        std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("stiffness-{name}.csv"))
            .to_str()
            .unwrap()
            .to_string()
    };
    let (moved, gentle) = (file("move"), file("gentle"));
    // A belt of 0.71 times the config's over one move at 20 m/s² and 1000 m/s³ (0.704 +- 0.009, 27 December 2026; the
    // config's own gentler ramps leave it to when the gearbox's play is taken up, and most of them are refused); and 2 mm at 1 m/s³ and 0.2 m/s², with the
    // sensors' noise: it rings at that noise (2.02 mN m RMS, of which the replay leaves 1.98: a power ratio of 1.04
    // against `MOVE_RINGING_RATIO` 1.25). Without noise its 0.41 mN m ring above the 0.09 the replay leaves, and the
    // refusal hung on the curvature of the sum of squares alone, which CI's Linux runner found (left Some(0)).
    let steep = ["--set", "axis.x.max_jerk_m_s3=1000", "--set", "axis.x.max_acceleration_m_s2=20"];
    let slow = ["--set", "axis.x.max_jerk_m_s3=1", "--set", "axis.x.max_acceleration_m_s2=0.2"];
    assert!(
        cli(&[
            &["run", entry.id, "--move", "0.9", "--time", "1.3", "--out", &moved, "--set", "belt.stiffness_ea_n=3.2e5"]
                [..],
            &steep[..]
        ]
        .concat())
        .status
        .success()
    );
    assert!(
        cli(&[
            &[
                "run",
                entry.id,
                "--move",
                "0.102",
                "--time",
                "1.3",
                "--out",
                &gentle,
                "--set",
                "belt.stiffness_ea_n=3.5e5",
                "--set",
                "effects.sensor_noise=true"
            ][..],
            &slow[..]
        ]
        .concat())
        .status
        .success()
    );

    let out = cli(&[&["fit", entry.id, "--trace", &moved, "--stiffness"][..], &steep[..]].concat());
    assert!(out.status.success(), "{}", text(&out.stderr));
    let measured = sim_components::trace::Trace::parse(
        &std::fs::read_to_string(&moved).unwrap(),
        (entry.build)(&entry.config()).unwrap().motors(),
    )
    .unwrap();
    let mut config = entry.config();
    steep.iter().filter(|s| s.contains('=')).for_each(|s| config.set_text(s).unwrap());
    let shared =
        sim_components::identify::fit_move_stiffness(entry, &config, &measured, "belt.stiffness_ea_n").unwrap();
    let truth = 3.2e5 / config.f64("belt.stiffness_ea_n").unwrap();
    assert!((shared.factor - truth).abs() < 3.0 * shared.error, "{shared:?} against {truth}");
    let rows: Vec<String> =
        text(&out.stdout).lines().filter(|l| l.contains("belt.stiffness_ea_n")).map(String::from).collect();
    assert_eq!(
        rows,
        [
            format!("stiffness_factor,belt.stiffness_ea_n,1.000000e0,{:.6e},{:.3e},", shared.factor, shared.error),
            format!("ringing_rms_nm,belt.stiffness_ea_n,,{:.6e},,", shared.ringing),
            format!("ringing_left_rms_nm,belt.stiffness_ea_n,,{:.6e},,", shared.residual),
        ]
    );
    assert!(
        text(&out.stderr).contains(&format!("× {:.3} ± {:.3}", shared.factor, shared.error)),
        "{}",
        text(&out.stderr)
    );

    for (lang, start) in [("en", "No stiffness from this trace"), ("de", "Keine Steifigkeit aus dieser Aufzeichnung")] {
        let refused =
            cli(&[&["fit", entry.id, "--trace", &gentle, "--stiffness", "--lang", lang][..], &slow[..]].concat());
        assert_eq!(refused.status.code(), Some(2), "{lang}");
        assert!(text(&refused.stderr).lines().last().unwrap().starts_with(start), "{lang}: {}", text(&refused.stderr));
        assert!(text(&refused.stdout).starts_with("quantity,of,config,fitted,standard_error"), "{lang}");
        let keyless = cli(&[
            "fit",
            entry.id,
            "--trace",
            &moved,
            "--stiffness",
            "--stiffness-key",
            "belt.no_such_key",
            "--lang",
            lang,
        ]);
        assert!(
            keyless.status.code() == Some(2) && text(&keyless.stderr).contains("belt.no_such_key"),
            "{lang}: {}",
            text(&keyless.stderr)
        );
    }
}

/// A file in the tests' scratch directory, named after the machine and the test.
fn scratch(entry: &sim_core::MachineEntry, name: &str) -> String {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{}-{name}", entry.id));
    path.to_str().unwrap().to_string()
}

/// `replay --tolerance` judges a twin: the table is one row per motor and limit, `FAIL` and exit code 1 where the
/// replay is farther from the trace than the limit says. A trace recorded from the config itself replays within a limit
/// of half the difference that a trace from a config with a 3 kg heavier carriage leaves (so the limit is hand-made from
/// the machine's own numbers: the self-replay is some thousandth of it), the heavier machine's trace fails the same
/// limit in both rows. Without the option the table is the old one.
#[test]
fn replay_judges_a_twin_against_stated_tolerances() {
    let entry = one_belt_axis();
    let (same, heavy) = (scratch(entry, "twin-same.csv"), scratch(entry, "twin-heavy.csv"));
    let flags = ["--set", "effects.payload=false", "--set", "effects.encoder_resolution=false"];
    for (path, extra) in [(&same, &[][..]), (&heavy, &["--set", "mass.carriage_kg=9"][..])] {
        let run = cli(&[&["run", entry.id, "--cycle", "--time", "2.5", "--out", path][..], &flags[..], extra].concat());
        assert!(run.status.success(), "{}", text(&run.stderr));
    }
    let mut cfg = entry.config();
    cfg.set_text("effects.payload = false").unwrap();
    cfg.set_text("effects.encoder_resolution = false").unwrap();
    let motors = (entry.build)(&cfg).unwrap().motors().to_vec();
    let difference = |path: &str| {
        let trace = sim_components::trace::Trace::parse(&std::fs::read_to_string(path).unwrap(), &motors).unwrap();
        let replayed = sim_components::trace::replay(entry, &cfg, &trace).unwrap();
        sim_components::trace::differences(&trace, &replayed)[0]
    };
    let (own, far) = (difference(&same), difference(&heavy));
    let limits = [0.5 * far[0], 0.5 * far[1]];
    assert!(own[0] < limits[0] && own[1] < limits[1], "self-replay {own:?}, heavier carriage {far:?}");
    let tolerance = format!("torque_rms_nm={:e},torque_peak_nm={:e}", limits[0], limits[1]);
    let judge =
        |path: &str| cli(&[&["replay", entry.id, "--trace", path, "--tolerance", &tolerance][..], &flags[..]].concat());
    let (good, bad) = (judge(&same), judge(&heavy));
    assert_judged(&good);
    assert_judged(&bad);
    let rows = |out: &Output| text(&out.stdout).lines().map(String::from).collect::<Vec<_>>();
    let motor = motors[0].id;
    assert_eq!(
        rows(&good),
        [
            "motor,quantity,value,limit,result".to_string(),
            format!("{motor},torque_rms_nm,{:.6e},{:.6e},ok", own[0], limits[0]),
            format!("{motor},torque_peak_nm,{:.6e},{:.6e},ok", own[1], limits[1]),
        ]
    );
    assert_eq!(
        rows(&bad)[1..],
        [
            format!("{motor},torque_rms_nm,{:.6e},{:.6e},FAIL", far[0], limits[0]),
            format!("{motor},torque_peak_nm,{:.6e},{:.6e},FAIL", far[1], limits[1]),
        ]
    );
    assert_eq!((good.status.code(), bad.status.code()), (Some(0), Some(1)));
    // Without the option: the table of today, exit code 0 whatever the difference.
    let plain = cli(&[&["replay", entry.id, "--trace", &heavy][..], &flags[..]].concat());
    assert!(plain.status.success() && text(&plain.stdout).starts_with("motor,torque_rms_nm,torque_peak_nm,"));
    // A limit that is no name=number of the table's columns is refused.
    for bad in ["torque_rms=1", "torque_rms_nm=-1", "torque_rms_nm", "torque_rms_nm=x", ""] {
        let run = cli(&["replay", entry.id, "--trace", &same, "--tolerance", bad]);
        assert!(run.status.code() == Some(2) && run.stdout.is_empty(), "{bad:?}: {}", text(&run.stderr));
    }
}

/// `fit --within N` judges the fit: each row gets `apart` (|fitted - config| / error, as the dataset report's "Apart") and
/// a result. The config's own trace passes at 3 standard errors (the fit is within 0.9 of them over every machine, see
/// `a_trace_from_run_replays_onto_itself_and_fits_its_own_config`), a trace from a carriage 1.5 kg heavier fails by
/// some hundred (its mass is fitted to 0.01 kg) and the exit code is 1. Rows with no standard error or no config value
/// are `not judged`. Without the option the table has its six columns.
#[test]
fn fit_within_judges_how_far_the_fit_is_from_the_config() {
    let entry = one_belt_axis();
    let (same, heavy) = (scratch(entry, "within-same.csv"), scratch(entry, "within-heavy.csv"));
    let flags = ["--set", "effects.payload=false", "--set", "effects.encoder_resolution=false"];
    for (path, extra) in [(&same, &[][..]), (&heavy, &["--set", "mass.carriage_kg=7.5"][..])] {
        let run = cli(&[&["run", entry.id, "--cycle", "--time", "3", "--out", path][..], &flags[..], extra].concat());
        assert!(run.status.success(), "{}", text(&run.stderr));
    }
    let fit = |path: &str, within: &str| {
        cli(&[&["fit", entry.id, "--trace", path, "--within", within][..], &flags[..]].concat())
    };
    let table = |out: &Output| -> Vec<Vec<String>> {
        text(&out.stdout).lines().map(|l| l.split(',').map(String::from).collect()).collect()
    };

    let good = fit(&same, "3");
    assert_judged(&good);
    assert_eq!(good.status.code(), Some(0), "{}", text(&good.stderr));
    let rows = table(&good);
    assert_eq!(rows[0].join(","), "quantity,of,config,fitted,standard_error,units,apart,result");
    assert!(rows[1..].iter().all(|r| r.len() == 8 && ["ok", "not judged"].contains(&r[7].as_str())), "{rows:?}");
    assert!(rows.iter().any(|r| r[0] == "moved_mass_kg" && r[7] == "ok"), "{rows:?}");

    let bad = fit(&heavy, "3");
    assert_judged(&bad);
    assert_eq!(bad.status.code(), Some(1), "{}", text(&bad.stderr));
    let rows = table(&bad);
    let mass = rows.iter().find(|r| r[0] == "moved_mass_kg").unwrap();
    let [config, fitted, error, apart] = [2, 3, 4, 6].map(|c| mass[c].parse::<f64>().unwrap());
    // By hand from the row's own figures: 1.5 kg of 0.01 or less is 150 standard errors or more.
    let by_hand = (fitted - config).abs() / error;
    assert!(by_hand > 100.0 && (apart / by_hand - 1.0).abs() < 0.01 && mass[7] == "FAIL", "{mass:?}");
    // The same table at a limit above every row's distance passes, and says how far each row was.
    let loose = fit(&heavy, "1e15");
    assert_eq!(loose.status.code(), Some(0), "{}", text(&loose.stderr));

    // Without the option nothing changes; a limit of 0 or less is refused.
    let plain = cli(&[&["fit", entry.id, "--trace", &same][..], &flags[..]].concat());
    assert!(text(&plain.stdout).starts_with("quantity,of,config,fitted,standard_error,units\n"));
    assert!(table(&plain).iter().all(|r| r.len() == 6));
    for within in ["0", "-1", "x"] {
        let run = fit(&same, within);
        assert!(run.status.code() == Some(2) && run.stdout.is_empty(), "{within}: {}", text(&run.stderr));
    }
}

/// `fit --write FILE` writes the one fitted value that is a single key of the config, the factor on the belt's stiffness
/// (`--stiffness`), with `[bounds]` of `--sigmas` standard errors (2 by default) either side. The rows that several keys
/// make up (the moved mass, the frictions) are named on the error stream and nothing else of the config changes. The file
/// loads again, `verdicts --bands` reads its bounds, a bound that would cross a limit (a stiffness at 0) is pulled in, a
/// failed fit writes nothing and a fit with nothing writable says so.
#[test]
fn fit_write_puts_the_fitted_stiffness_and_its_band_in_a_config_file() {
    use sim_components::{analysis::bounds, load_config};
    let entry = one_belt_axis();
    let key = "belt.stiffness_ea_n";
    let (cycle, written) = (scratch(entry, "write-cycle.csv"), scratch(entry, "write.toml"));
    let flags = ["--set", "effects.payload=false"];
    let run = cli(&[
        // Steep moves: the config's own ramps leave the ring to when the gearbox's play is taken up.
        &["run", entry.id, "--cycle", "--time", "3", "--out", &cycle, "--set", "belt.stiffness_ea_n=3.2e5"][..],
        &["--set", "axis.x.max_jerk_m_s3=1000", "--set", "axis.x.max_acceleration_m_s2=20"],
        &flags[..],
    ]
    .concat());
    assert!(run.status.success(), "{}", text(&run.stderr));
    let _ = std::fs::remove_file(&written);
    let fit =
        |extra: &[&str]| cli(&[&["fit", entry.id, "--trace", &cycle, "--stiffness"][..], &flags[..], extra].concat());

    let out = fit(&["--write", &written]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let stdout = text(&out.stdout);
    let rows: Vec<Vec<&str>> = stdout.lines().skip(1).map(|l| l.split(',').collect()).collect();
    let row = rows.iter().find(|r| r[0] == "stiffness_factor").unwrap();
    let [factor, error] = [3, 4].map(|c| row[c].parse::<f64>().unwrap());
    let base = entry.config().f64(key).unwrap();
    let loaded = load_config(entry, &std::fs::read_to_string(&written).unwrap()).unwrap();
    // The key holds the fitted value, to the figures of the table (7 digits), and its bound 2 standard errors either side
    // (the error has 4 digits: 0.05 % of the half width of 2 * base * error).
    let value = loaded.f64(key).unwrap();
    assert!((value / (base * factor) - 1.0).abs() < 1e-6, "{value} against {base} x {factor}");
    let band = bounds(&loaded).unwrap();
    let (_, low, high) = band.iter().find(|b| b.0 == key).unwrap();
    let tolerance = 2e-3 * base * error + 1e-6 * value;
    assert!((low - base * (factor - 2.0 * error)).abs() < tolerance, "low {low}");
    assert!((high - base * (factor + 2.0 * error)).abs() < tolerance, "high {high}");
    // The factor is far from 1 (the trace is from a belt of 0.7 times the config's): the written value is the soft belt.
    assert!((0.6..0.8).contains(&(value / base)), "{value}");

    // The rest of the config is the config as the command line gave it, so that what several keys make up was not touched.
    let mut expected = entry.config();
    expected.set_text("effects.payload = false").unwrap();
    sim_components::analysis::set_bounded(&mut expected, key, value).unwrap();
    expected.set_text(&format!("bounds.{key} = [{low:?}, {high:?}]")).unwrap();
    assert_eq!(loaded, expected);
    // The values several keys make up are named, with the reason, and every one with a standard error.
    assert!(rows.iter().any(|r| r[0] == "moved_mass_kg"), "{stdout}");
    let stderr = text(&out.stderr);
    for r in rows.iter().filter(|r| r[0] != "stiffness_factor" && !r[2].is_empty() && !r[4].is_empty()) {
        assert!(stderr.contains(&format!("Not written: {} {}", r[0], r[1])), "{} {}: {stderr}", r[0], r[1]);
    }
    assert!(stderr.contains(&format!("Config written: {written}")), "{stderr}");

    // The written bounds are read by `verdicts --bands` (two runs with every bounded value sampled between its bounds).
    let verdicts = cli(&[
        "verdicts",
        entry.id,
        "--config",
        &written,
        "--bands",
        "--samples",
        "2",
        "--set",
        "effects.thermal_warm_start=false",
    ]);
    assert_judged(&verdicts);
    assert!(text(&verdicts.stdout).starts_with("check,motor,value,limit,result,low,high,worst_case,pass_share"));

    // Three standard errors: the band is half again as wide.
    let wider = scratch(entry, "write-3.toml");
    let out = fit(&["--write", &wider, "--sigmas", "3"]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let again = load_config(entry, &std::fs::read_to_string(&wider).unwrap()).unwrap();
    let (_, low3, high3) = bounds(&again).unwrap().into_iter().find(|b| b.0 == key).unwrap();
    assert!(((high3 - low3) / (high - low) - 1.5).abs() < 1e-3, "{low3} {high3} against {low} {high}");

    // A band that would reach below 0 is pulled in to a stiffness the machine takes.
    let wide = scratch(entry, "write-1000.toml");
    assert!(fit(&["--write", &wide, "--sigmas", "1000"]).status.success());
    let (_, low, high) = bounds(&load_config(entry, &std::fs::read_to_string(&wide).unwrap()).unwrap())
        .unwrap()
        .into_iter()
        .find(|b| b.0 == key)
        .unwrap();
    assert!(low > 0.0 && low < 0.01 * value && high > value, "{low} {high}");

    // A fit that failed writes nothing; a fit with nothing writable (no stiffness) says so and writes nothing; a file
    // that was there stays as it was; `--sigmas` belongs to `--write`.
    let nothing = scratch(entry, "write-nothing.toml");
    let _ = std::fs::remove_file(&nothing);
    let failed = fit(&["--stiffness-key", "belt.no_such_key", "--write", &nothing]);
    assert!(failed.status.code() == Some(2) && !std::path::Path::new(&nothing).exists());
    let rigid = cli(&[&["fit", entry.id, "--trace", &cycle, "--write", &nothing][..], &flags[..]].concat());
    assert!(rigid.status.code() == Some(2) && !std::path::Path::new(&nothing).exists(), "{}", text(&rigid.stderr));
    std::fs::write(&nothing, "keep me\n").unwrap();
    assert_eq!(fit(&["--stiffness-key", "belt.no_such_key", "--write", &nothing]).status.code(), Some(2));
    assert_eq!(std::fs::read_to_string(&nothing).unwrap(), "keep me\n");
    assert!(text(&rigid.stderr).contains("Not written: moved_mass_kg"), "{}", text(&rigid.stderr));
    assert_eq!(fit(&["--sigmas", "3"]).status.code(), Some(2));
}

/// A config file is checked against the machine's default config: a misspelt key was ignored and the
/// default's value used in its place. It is refused by name; the default config as a file passes.
#[test]
fn a_config_file_with_a_key_the_machine_does_not_know_is_refused() {
    for entry in MACHINES {
        let file = |name: &str, text: &str| {
            let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{}-{name}.toml", entry.id));
            std::fs::write(&path, text).unwrap();
            path.to_str().unwrap().to_string()
        };
        let good = file("config", entry.default_config);
        assert!(cli(&["run", entry.id, "--config", &good, "--time", "0.01"]).status.success());
        // The payload's key misspelt, in whichever table the machine has it.
        let key = payload_key(&entry.config());
        let leaf = key.rsplit('.').next().unwrap();
        let misspelt =
            file("misspelt", &entry.default_config.replacen(&format!("{leaf} = "), &format!("{leaf}x = "), 1));
        refused(&["run", entry.id, "--config", &misspelt, "--time", "0.01"], &format!("{key}x"));
    }
}

/// Transition curves on the command line, where the machine has the two axes an arc needs: a line, a quarter
/// turn of 50 mm radius and a line, towards the middle of the workspace. With `profile.path_tolerance_m` set
/// to 0.1 mm the path takes less time, and the error stream says in the chosen language that the planned path
/// is off the given one by up to 0.1 mm; without the tolerance nothing is said and the path is as given.
#[test]
fn a_path_tolerance_shortens_a_rounded_path_and_the_deviation_is_reported() {
    for entry in MACHINES {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let (axes, home) = (sim.machine.axes(), entry.config().f64s("start.pose").unwrap());
        // Transition curves are worked out in the plane: on two axes only.
        if axes.len() != 2 {
            continue;
        }
        let towards = |i: usize| (0.5 * (axes[i].min + axes[i].max) - home[i]).signum();
        let (dx, dz) = (towards(0), towards(1));
        let (corner, end) = ([home[0] + 0.15 * dx, home[1]], [home[0] + 0.2 * dx, home[1] + 0.05 * dz]);
        let turn = if dx * dz > 0.0 { "ccw" } else { "cw" };
        let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("{}-rounded.csv", entry.id))
            .to_str()
            .unwrap()
            .to_string();
        // First onto the start pose, so that the line after it is the arc's tangent. The plan starts at the setpoint at
        // rest, which the planar delta's arms hold 0.26 mm above its start pose (they sag that far under the load): a line
        // from there to the corner would meet the arc 0.26 / 150 = 1.75 mrad off its tangent, a corner (above 1 mrad),
        // where the path stops with transition curves or without. The stop at the start pose costs both runs alike.
        let pieces = format!(
            "line,{},{}\nline,{},{}\narc,{},{},{},{},{turn}\nline,{},{}\n",
            home[0],
            home[1],
            corner[0],
            corner[1],
            end[0],
            end[1],
            corner[0],
            end[1],
            end[0],
            end[1] + 0.1 * dz
        );
        std::fs::write(&path, pieces).unwrap();
        // `analyze` ends its error stream with how the run was started (effects.thermal_warm_start, since 13 November) and
        // what the result leaves out: what it says before those lines.
        let said_before_start = |out: &Output| {
            let all = text(&out.stderr);
            let start = ["Thermal start: ", "Thermischer Start: "].iter().find_map(|s| all.find(s));
            let start = start.unwrap_or_else(|| panic!("{}: {all:?}", entry.id));
            assert!(start == 0 || all[..start].ends_with('\n'), "{all:?}");
            all[..start].trim_end().to_string()
        };
        let analysed = |extra: &[&str]| -> (f64, String) {
            let out = cli(&[&["analyze", entry.id, "--path", &path], extra].concat());
            assert!(out.status.success(), "{}", text(&out.stderr));
            (
                text(&out.stdout).lines().nth(1).unwrap().split(',').nth(1).unwrap().parse().unwrap(),
                said_before_start(&out),
            )
        };
        let tolerance = ["--set", "profile.path_tolerance_m=0.0001"];
        let ((given, silent), (blended, said)) = (analysed(&[]), analysed(&tolerance));
        let (_, gesagt) = analysed(&[&tolerance[..], &["--lang", "de"]].concat());
        assert!(blended < 0.95 * given, "{}: {blended} s with transition curves, {given} s without", entry.id);
        assert!(
            silent.is_empty() && said.contains("0.1000 mm") && gesagt.contains("0.1000 mm") && said != gesagt,
            "{}: {silent:?}, {said:?}, {gesagt:?}",
            entry.id
        );
        // An arc of 30 degrees whose end is rounded to 0.1 um lies some 10 nm off its circle. That is below what
        // the message can show ("0.0000 mm", which it said), so nothing is said.
        let rounded = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("{}-rounded-end.csv", entry.id))
            .to_str()
            .unwrap()
            .to_string();
        let on_circle = [corner[0] + 0.025 * dx, end[1] - 0.0433013 * dz];
        std::fs::write(
            &rounded,
            format!(
                "line,{},{}\narc,{:.7},{:.7},{},{},{turn}\n",
                corner[0], corner[1], on_circle[0], on_circle[1], corner[0], end[1]
            ),
        )
        .unwrap();
        let off = sim
            .path_deviation(&sim_components::path::parse(&std::fs::read_to_string(&rounded).unwrap()).unwrap(), false)
            .unwrap();
        let out = cli(&["analyze", entry.id, "--path", &rounded]);
        assert!(
            off > 1e-9 && off < 5e-8 && out.status.success() && said_before_start(&out).is_empty(),
            "{}: off by {off} m, said {:?}",
            entry.id,
            text(&out.stderr)
        );
        // A tolerance below zero is no tolerance.
        let refused = cli(&["analyze", entry.id, "--path", &path, "--set", "profile.path_tolerance_m=-0.001"]);
        assert!(
            refused.status.code() == Some(2) && text(&refused.stderr).contains("profile.path_tolerance_m"),
            "{}",
            text(&refused.stderr)
        );
    }
}

/// `analyze --breakdown` and `--budget` write what `analyse_cycle` computes, for every machine: per motor the peak
/// and RMS of each torque part and of the torque, and the energy budget from the supply to what is not accounted
/// for, each with its share of the supply. The budget closes within `BUDGET_TOLERANCE`.
#[test]
fn analyze_writes_the_torque_breakdown_and_the_energy_budget() {
    use sim_components::analysis::{BUDGET_TOLERANCE, analyse_cycle};
    on_every_machine(|entry| {
        let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
        let (breakdown, budget) =
            (dir.join(format!("{}-breakdown.csv", entry.id)), dir.join(format!("{}-budget.csv", entry.id)));
        let out = cli(&[
            "analyze",
            entry.id,
            "--breakdown",
            breakdown.to_str().unwrap(),
            "--budget",
            budget.to_str().unwrap(),
        ]);
        assert!(out.status.success(), "{}: {}", entry.id, text(&out.stderr));
        let mut sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let load = analyse_cycle(&mut sim).unwrap();
        let mut expected = String::from("motor,part,peak_torque_nm,rms_torque_nm,torque_unit\n");
        for (k, (motor, m)) in sim.machine.motors().iter().zip(&load.motors).enumerate() {
            let unit = if sim.machine.motor_linear(k) { "N" } else { "N m" };
            for (part, (peak, rms)) in sim_core::TORQUE_PARTS.iter().zip(m.torque_parts.unwrap()) {
                expected += &format!("{},{part},{peak:.6e},{rms:.6e},{unit}\n", motor.id);
            }
            expected += &format!("{},torque,{:.6e},{:.6e},{unit}\n", motor.id, m.peak_torque, m.rms_torque);
        }
        assert_eq!(std::fs::read_to_string(&breakdown).unwrap(), expected, "{}", entry.id);
        let b = load.budget.unwrap();
        let written = std::fs::read_to_string(&budget).unwrap();
        let lines: Vec<&str> = written.lines().collect();
        assert_eq!(lines.len(), 3 + b.rows.len());
        assert_eq!((lines[0], lines[1]), ("item,energy_j,share", format!("supply,{:.6e},1.000000", b.supply).as_str()));
        for (line, r) in lines[2..].iter().zip(&b.rows) {
            assert_eq!(*line, format!("{},{:.6e},{:.6}", r.id, r.energy, r.energy / b.supply));
        }
        let unaccounted: f64 =
            lines.last().unwrap().strip_prefix("unaccounted,").unwrap().split(',').next().unwrap().parse().unwrap();
        assert!(unaccounted.abs() < BUDGET_TOLERANCE * b.supply, "{}: {unaccounted} J", entry.id);
        let copper = lines.iter().filter(|l| l.starts_with("copper.")).count();
        let guide = sim.machine.friction_contacts().iter().any(|c| c.id == "axis.x");
        assert!(
            copper == sim.machine.motors().len() && (!guide || lines.iter().any(|l| l.starts_with("power.guide_x,"))),
            "{}: {written}",
            entry.id
        );
        assert!(!lines.iter().any(|l| l.starts_with("mains,")), "{}: {written}", entry.id);

        // With the regenerative supply, the column `mains_energy_j` of `analyze` is each motor's energy fed back into the mains,
        // and the budget has the rows `mains` and `line_module`.
        let out = cli(&[
            "analyze",
            entry.id,
            "--set",
            "effects.regenerative_supply=true",
            "--budget",
            budget.to_str().unwrap(),
        ]);
        assert!(out.status.success(), "{}: {}", entry.id, text(&out.stderr));
        let mut cfg = entry.config();
        cfg.set_text("effects.regenerative_supply = true").unwrap();
        let load = analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap()).unwrap();
        // By name: the column was taken by its place, 27, which four columns of angle errors moved to 31.
        let stdout = text(&out.stdout);
        let column = stdout.lines().next().unwrap().split(',').position(|c| c == "mains_energy_j").unwrap();
        for (line, m) in stdout.lines().skip(1).zip(&load.motors) {
            assert!(
                m.mains_energy > 0.0 && line.split(',').nth(column) == Some(format!("{:.3}", m.mains_energy).as_str()),
                "{}: {line}",
                entry.id
            );
        }
        let written = std::fs::read_to_string(&budget).unwrap();
        let b = load.budget.unwrap();
        for id in ["mains", "line_module"] {
            let energy = b.rows.iter().find(|r| r.id == id).unwrap().energy;
            assert!(
                written.lines().any(|l| l == format!("{id},{energy:.6e},{:.6}", energy / b.supply)),
                "{}: {written}",
                entry.id
            );
        }
    });
}

per_machine!(compare_writes_the_cycle_with_an_effect_on_and_off, compare);

/// `compare` writes the cycle with an effect on and off side by side, and the differences as `Comparison` has them.
fn compare(entry: &'static sim_core::MachineEntry) {
    use sim_components::analysis::compare_effect;
    {
        let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
        let (traces, differences) =
            (dir.join(format!("{}-compare.csv", entry.id)), dir.join(format!("{}-differences.csv", entry.id)));
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let motor = sim.machine.motors()[0].id;
        let torque = format!("motor.{motor}.torque");
        // The first axis's position: not every machine has an axis x (the rotary table's c, the arms' j1), nor metres.
        let position = format!("axis.{}.position", sim.machine.axes()[0].id);
        let unit_of = |id: &str| sim.signal_infos().iter().find(|s| s.id == id).unwrap().unit.clone();
        // N m on a rotary motor, N on a linear one (the linear-motor axis, a track's movers).
        let (unit, torque_unit) = (unit_of(&position), unit_of(&torque));
        // The friction the machine has: of its guides, of its arms' joints, of the winches that pull a platform, or of the
        // dancer a web runs over.
        let effect = ["guide_friction", "joint_friction", "winch_friction", "dancer_friction"]
            .into_iter()
            .find(|e| entry.config().bool(&format!("effects.{e}")).is_ok())
            .unwrap();
        let out = cli(&[
            "compare",
            entry.id,
            "--effect",
            effect,
            "--signal",
            &torque,
            "--signal",
            &position,
            "--out",
            traces.to_str().unwrap(),
            "--differences",
            differences.to_str().unwrap(),
        ]);
        assert!(out.status.success(), "{}: {}", entry.id, text(&out.stderr));
        let found = compare_effect(entry, &entry.config(), effect).unwrap();
        let place = |id: &str| found.signals.iter().position(|s| s.id == id).unwrap();
        let written = std::fs::read_to_string(&traces).unwrap();
        let lines: Vec<&str> = written.lines().collect();
        assert_eq!(
            lines[0],
            format!(
                "time[s],{torque}.on[{torque_unit}],{torque}.off[{torque_unit}],{position}.on[{unit}],{position}.off[{unit}]"
            )
        );
        assert_eq!(lines.len(), 1 + found.on.len().min(found.off.len()));
        let (on, off) = (&found.on[100], &found.off[100]);
        let (t, p) = (place(&torque), place(&position));
        assert_eq!(lines[101], format!("{},{:.9e},{:.9e},{:.9e},{:.9e}", on[0], on[t], off[t], on[p], off[p]));
        let (peak, rms) = found.difference(t);
        let written = std::fs::read_to_string(&differences).unwrap();
        assert_eq!(written.lines().nth(1).unwrap(), format!("{torque},{torque_unit},{peak:.6e},{rms:.6e}"));
        // An effect the config does not have is refused by name, with those it has.
        let out = cli(&["compare", entry.id, "--effect", "no_such_effect"]);
        assert!(!out.status.success() && text(&out.stderr).contains("no_such_effect ("), "{}", text(&out.stderr));
    }
}

/// The XML elements of a text, checked for balance: (name, attributes) of every opening and empty one.
fn xml_elements(xml: &str) -> Vec<(String, String)> {
    let (mut open, mut out) = (Vec::new(), Vec::new());
    for tag in xml.split('<').skip(1).map(|t| t.split_once('>').expect("every tag closes").0) {
        if tag.starts_with('?') {
            continue;
        }
        if let Some(name) = tag.strip_prefix('/') {
            assert_eq!(open.pop().as_deref(), Some(name), "unbalanced </{name}>");
            continue;
        }
        let (name, attributes) = tag.trim_end_matches('/').split_once(' ').unwrap_or((tag.trim_end_matches('/'), ""));
        out.push((name.to_string(), attributes.to_string()));
        if !tag.ends_with('/') {
            open.push(name.to_string());
        }
    }
    assert!(open.is_empty(), "not closed: {open:?}");
    out
}

fn attribute<'a>(attributes: &'a str, name: &str) -> Option<&'a str> {
    attributes
        .split_once(&format!(" {name}=\""))
        .or_else(|| attributes.strip_prefix(&format!("{name}=\"")).map(|rest| ("", rest)))
        .map(|(_, rest)| rest.split('"').next().unwrap())
}

/// The files of a zip archive of stored entries, read through its local headers and checked against its central directory.
fn unzip(bytes: &[u8]) -> Vec<(String, Vec<u8>)> {
    let u16_at = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]) as usize;
    let u32_at = |i: usize| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap());
    let (mut files, mut at) = (Vec::new(), 0);
    while u32_at(at) == 0x0403_4b50 {
        assert_eq!(u16_at(at + 8), 0, "stored, not compressed");
        let (crc, size, name_len, extra) =
            (u32_at(at + 14), u32_at(at + 18) as usize, u16_at(at + 26), u16_at(at + 28));
        let name = String::from_utf8(bytes[at + 30..at + 30 + name_len].to_vec()).unwrap();
        let data = bytes[at + 30 + name_len + extra..at + 30 + name_len + extra + size].to_vec();
        assert_eq!(sim_fmi::crc32(&data), crc, "{name}");
        files.push((name, data));
        at += 30 + name_len + extra + size;
    }
    let end = bytes.len() - 22;
    assert_eq!(u32_at(end), 0x0605_4b50, "end of central directory");
    assert_eq!((u16_at(end + 10), u32_at(end + 16) as usize), (files.len(), at), "central directory");
    let mut central = at;
    for (name, _) in &files {
        assert_eq!(u32_at(central), 0x0201_4b50);
        let name_len = u16_at(central + 28);
        assert_eq!(&bytes[central + 46..central + 46 + name_len], name.as_bytes());
        central += 46 + name_len;
    }
    assert_eq!(central, end);
    files
}

/// `fmu` writes a zip with the FMI layout, and its model description lists every signal with a unique value reference
/// and its unit, the setpoint inputs and the parameters.
#[test]
fn fmu_writes_an_archive_with_the_fmi_layout_and_every_signal() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    let (dll, so) = (dir.join("sim_fmi.dll"), dir.join("libsim_fmi.so"));
    std::fs::write(&dll, b"windows binary").unwrap();
    std::fs::write(&so, b"linux binary").unwrap();
    for entry in MACHINES {
        let path = dir.join(format!("{}.fmu", entry.id));
        let key = payload_key(&entry.config());
        let out = cli(&[
            "fmu",
            entry.id,
            "--set",
            &format!("{key}=2.5"),
            "--binary",
            dll.to_str().unwrap(),
            "--binary",
            so.to_str().unwrap(),
            "--out",
            path.to_str().unwrap(),
        ]);
        assert!(out.status.success(), "{}: {}", entry.id, text(&out.stderr));
        let files = unzip(&std::fs::read(&path).unwrap());
        let names: Vec<&str> = files.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(
            names,
            [
                "modelDescription.xml",
                "resources/model.txt",
                "resources/config.toml",
                "binaries/win64/sim_fmi.dll",
                "binaries/linux64/sim_fmi.so"
            ]
        );
        assert_eq!(files[3].1, b"windows binary");
        assert_eq!(files[2].1, sim_core::Config::parse(&text(&files[2].1)).unwrap().to_text().unwrap().into_bytes());
        assert!(
            text(&files[2].1).contains(&format!("{} = 2.5", key.rsplit('.').next().unwrap())),
            "the config as set on the command line"
        );

        let xml = text(&files[0].1);
        let elements = xml_elements(&xml);
        let root = &elements[0];
        assert_eq!((root.0.as_str(), attribute(&root.1, "fmiVersion")), ("fmiModelDescription", Some("2.0")));
        let model = sim_fmi::Model::new(entry, &text(&files[2].1), "en").unwrap();
        assert_eq!(attribute(&root.1, "guid"), Some(model.guid.as_str()));
        let units: Vec<&str> =
            elements.iter().filter(|(n, _)| n == "Unit").filter_map(|(_, a)| attribute(a, "name")).collect();
        // (name, value reference, causality) of each variable, and the unit of its type element.
        let mut variables = Vec::new();
        for (i, (name, attributes)) in elements.iter().enumerate().filter(|(_, (n, _))| n == "ScalarVariable") {
            let vr: usize = attribute(attributes, "valueReference").unwrap().parse().unwrap();
            let unit = attribute(&elements[i + 1].1, "unit").unwrap_or("");
            assert!(unit.is_empty() || units.contains(&unit), "{name}: unit {unit} not defined");
            variables.push((
                attribute(attributes, "name").unwrap().to_string(),
                vr,
                attribute(attributes, "causality").unwrap().to_string(),
                unit.to_string(),
            ));
        }
        let mut refs: Vec<usize> = variables.iter().map(|v| v.1).collect();
        refs.sort();
        refs.dedup();
        assert_eq!(refs.len(), variables.len(), "value references are unique");
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        // The first signal, time, is FMI 2.0's implicit independent variable: declared, it needs no start attribute by
        // the standard but one by FMIL, OpenModelica's FMI library, which reported it as an error.
        assert!(variables.iter().all(|v| v.0 != "time" && v.2 != "independent"), "{}: time declared", entry.id);
        for signal in sim.signal_infos().iter().skip(1) {
            let v = variables
                .iter()
                .find(|v| v.0 == signal.id)
                .unwrap_or_else(|| panic!("{}: no variable {}", entry.id, signal.id));
            assert_eq!((v.2.as_str(), v.3.as_str()), ("output", signal.unit.as_str()), "{}", signal.id);
        }
        for axis in sim.machine.axes() {
            assert!(variables.iter().any(|v| v.0 == format!("command.setpoint.{}", axis.id) && v.2 == "input"));
        }
        assert!(variables.iter().any(|v| v.0 == "config_file" && v.2 == "parameter"));
        // Outputs name exactly the output variables, by their place counted from one.
        let structure = xml.split("<Outputs>").nth(1).unwrap().split("</Outputs>").next().unwrap();
        let outputs: Vec<usize> =
            xml_elements(structure).iter().map(|(_, a)| attribute(a, "index").unwrap().parse().unwrap()).collect();
        assert_eq!(outputs.len(), sim.signal_infos().len() - 1);
        assert!(outputs.iter().all(|i| variables[i - 1].2 == "output"));
    }
    // Without --binary, the library built with the program, or a message that says how to build it.
    let path = dir.join("default.fmu");
    let out = cli(&["fmu", MACHINES[0].id, "--out", path.to_str().unwrap()]);
    let beside = std::path::Path::new(env!("CARGO_BIN_EXE_sim-cli")).with_file_name(format!(
        "{}sim_fmi{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_SUFFIX
    ));
    assert!(out.status.success() || !beside.exists(), "{}", text(&out.stderr));
    assert!(out.status.success() || text(&out.stderr).contains("-p sim-fmi"));
    // A binary of no known platform, and no output file.
    refused(&["fmu", MACHINES[0].id, "--binary", "sim_fmi.txt", "--out", path.to_str().unwrap()], "sim_fmi.txt");
    refused(&["fmu", MACHINES[0].id], "--out");
    // Two binaries for one platform, which went into the archive as two entries of one name.
    let other = dir.join("other").join("sim_fmi.dll");
    std::fs::create_dir_all(other.parent().unwrap()).unwrap();
    std::fs::write(&other, b"another windows binary").unwrap();
    let twice = dir.join("twice.fmu");
    let _ = std::fs::remove_file(&twice);
    refused(
        &[
            "fmu",
            MACHINES[0].id,
            "--binary",
            dll.to_str().unwrap(),
            "--binary",
            other.to_str().unwrap(),
            "--out",
            twice.to_str().unwrap(),
        ],
        "--binary",
    );
    assert!(!twice.exists());
}

/// `fmu --fmi 3` writes an FMI 3.0 FMU: its model description with the instantiation token, and each binary in the
/// folder of its architecture, read from its header; a binary without a known header and another version are refused.
#[test]
fn fmu_writes_an_fmi3_archive_with_a_folder_per_architecture() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("fmi3");
    std::fs::create_dir_all(&dir).unwrap();
    let mut pe = vec![0u8; 0x48];
    pe[..2].copy_from_slice(b"MZ");
    pe[0x3c] = 0x40;
    pe[0x40..0x44].copy_from_slice(b"PE\0\0");
    pe[0x44..0x46].copy_from_slice(&0x8664u16.to_le_bytes());
    let mut elf = b"\x7fELF".to_vec();
    elf.resize(20, 0);
    elf[18] = 62;
    let macho = [[0xcf, 0xfa, 0xed, 0xfe], 0x0100_000cu32.to_le_bytes()].concat();
    let (dll, so, dylib) = (dir.join("sim_fmi.dll"), dir.join("libsim_fmi.so"), dir.join("libsim_fmi.dylib"));
    std::fs::write(&dll, &pe).unwrap();
    std::fs::write(&so, &elf).unwrap();
    std::fs::write(&dylib, &macho).unwrap();
    let path = dir.join("fmi3.fmu");
    let binaries =
        ["--binary", dll.to_str().unwrap(), "--binary", so.to_str().unwrap(), "--binary", dylib.to_str().unwrap()];
    let out = cli(&[&["fmu", MACHINES[0].id, "--fmi", "3", "--out", path.to_str().unwrap()][..], &binaries].concat());
    assert!(out.status.success(), "{}", text(&out.stderr));
    let files = unzip(&std::fs::read(&path).unwrap());
    let names: Vec<&str> = files.iter().map(|(n, _)| n.as_str()).collect();
    assert_eq!(
        names[3..],
        [
            "binaries/x86_64-windows/sim_fmi.dll",
            "binaries/x86_64-linux/sim_fmi.so",
            "binaries/aarch64-darwin/sim_fmi.dylib"
        ]
    );
    let xml = text(&files[0].1);
    let root = &xml_elements(&xml)[0];
    assert_eq!(attribute(&root.1, "fmiVersion"), Some("3.0"));
    let model = sim_fmi::Model::with_fmi(MACHINES[0], &text(&files[2].1), "en", 3).unwrap();
    assert_eq!(attribute(&root.1, "instantiationToken"), Some(model.guid.as_str()));
    // Signed with the second it was written and the program's commit, which the GUID does not count: the binary in the
    // FMU knows neither, and works the GUID out again.
    let (before, dated) = xml.split_once("generationDateAndTime=\"").unwrap();
    let plain = match sim_build::COMMIT {
        Some(commit) if sim_build::MODIFIED => dated.replacen(&format!(" ({commit}, modified)"), "", 1),
        Some(commit) => dated.replacen(&format!(" ({commit})"), "", 1),
        None => dated.to_string(),
    };
    assert_eq!(plain.len() < dated.len(), sim_build::COMMIT.is_some());
    assert_eq!(format!("{before}{}", plain.split_once("\" ").unwrap().1), model.xml);
    // A file that is no binary of a known architecture; a version that does not exist.
    let fake = dir.join("fake").join("sim_fmi.dll");
    std::fs::create_dir_all(fake.parent().unwrap()).unwrap();
    std::fs::write(&fake, b"windows binary").unwrap();
    refused(
        &["fmu", MACHINES[0].id, "--fmi", "3", "--binary", fake.to_str().unwrap(), "--out", path.to_str().unwrap()],
        "sim_fmi.dll",
    );
    refused(
        &["fmu", MACHINES[0].id, "--fmi", "4", "--binary", dll.to_str().unwrap(), "--out", path.to_str().unwrap()],
        "--fmi 4",
    );
}

/// `--machine-file` takes the place of the machine's id: the H-bot of docs/machine-files.md is run and judged, and a
/// broken file is refused with its file, line and key. That machine files give their crates' results is checked in
/// sim-machines (tests/machine_files.rs).
#[test]
fn a_machine_file_is_run_judged_and_checked() {
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/h-bot.toml");
    let verdicts = cli(&["verdicts", "--machine-file", file]);
    assert_eq!(verdicts.status.code(), Some(0), "{}", text(&verdicts.stderr));
    let rows: Vec<String> = text(&verdicts.stdout).lines().map(str::to_string).collect();
    assert!(rows.len() > 20 && rows.iter().skip(1).all(|r| r.split(',').nth(4) == Some("ok")), "{rows:?}");
    let run = cli(&["run", "--machine-file", file, "--move", "0.5,0.2", "--time", "0.01"]);
    assert_eq!(run.status.code(), Some(0), "{}", text(&run.stderr));
    assert!(text(&run.stdout).starts_with("time[s]") && text(&run.stdout).contains("belt.3.tension"));

    let dir = std::env::temp_dir().join(format!("sim-cli-machine-file-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let broken = dir.join("broken.toml");
    let original = std::fs::read_to_string(file).unwrap();
    std::fs::write(&broken, original.replacen("friction = \"friction_z\"", "fricton = \"friction_z\"", 1)).unwrap();
    let line = original.lines().position(|l| l == "friction = \"friction_z\"").unwrap() + 1;
    let refused = cli(&["verdicts", "--machine-file", broken.to_str().unwrap()]);
    assert_eq!(refused.status.code(), Some(2));
    assert!(
        text(&refused.stderr).contains(&format!("broken.toml:{line}: machine.guide[guide_y].fricton")),
        "{}",
        text(&refused.stderr)
    );
    // An FMU of it carries the file among its resources, and the model description names its machine.
    let (fmu, dll) = (dir.join("x.fmu"), dir.join("sim_fmi.dll"));
    std::fs::write(&dll, b"windows binary").unwrap();
    let out = cli(&["fmu", "--machine-file", file, "--binary", dll.to_str().unwrap(), "--out", fmu.to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
    let files = unzip(&std::fs::read(&fmu).unwrap());
    let carried = files.iter().find(|(name, _)| name == "resources/machine.toml").map(|(_, bytes)| text(bytes));
    assert_eq!(carried.as_deref(), Some(original.as_str()));
    assert!(text(&files[0].1).contains(r#"modelName="h-bot""#));
    std::fs::remove_dir_all(dir).ok();
}

per_machine!(report_lists_every_verdict_and_the_source_of_each_input, report_lists_every_verdict);

/// `report` writes the sizing report as HTML or PDF: the verdicts are those `verdicts` prints, and each input says where
/// it comes from.
fn report_lists_every_verdict(entry: &'static sim_core::MachineEntry) {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    let html = dir.join(format!("{}-report.html", entry.id));
    let out = cli(&["report", entry.id, "--out", html.to_str().unwrap()]);
    let html = std::fs::read_to_string(html).unwrap();
    let verdicts = cli(&["verdicts", entry.id]);
    // The report passes or fails as the verdicts do: the same exit code.
    assert_eq!(out.status.code(), verdicts.status.code(), "{}: {}", entry.id, text(&out.stderr));
    assert_judged(&verdicts);
    let rows: Vec<Vec<String>> =
        text(&verdicts.stdout).lines().skip(1).map(|l| l.split(',').map(String::from).collect()).collect();
    assert!(!rows.is_empty());
    for row in &rows {
        // Value, limit and result as `verdicts` has them, in that order, in the row of the report; a life above
        // `marks::LIFE_CAP_H` as such, not as a figure.
        let cap = sim_components::marks::LIFE_CAP_H;
        let capped = row[0].ends_with("-life") && row[2].parse::<f64>().unwrap() > cap;
        let value = if capped { format!("&gt; {cap:e}") } else { row[2].clone() };
        let cells = format!("<td>{value}</td><td>{}</td><td>", row[3]);
        assert!(html.contains(&cells), "{}: {cells} missing", entry.id);
    }
    let failed = rows.iter().filter(|r| r[4] == "FAIL").count();
    assert_eq!(html.matches("<tr class=\"fail\">").count(), failed, "{}", entry.id);
    // The plots as the library draws them: torque and speed over the cycle, and since 14 November per motor its
    // operating points over its torque-speed chart, its torque split and its utilisation, and the tool's error with
    // its histogram where the machine has one (three plots before).
    let cfg = entry.config();
    let tr = sim_machines::translations("en", entry);
    let made = sim_components::report::make(entry, entry.default_config, "", &cfg, &cfg, [false; 2], &tr).unwrap();
    let plots = made.blocks.iter().filter(|b| matches!(b, sim_components::report::Block::Plot(_))).count();
    let motors = sim_components::Sim::new(entry, &cfg).unwrap().machine.motors().len();
    assert!(plots >= 2 + motors && html.matches("<svg").count() == plots, "{}: {plots} plots", entry.id);
    assert!(!html.contains("<td>check-"), "{}: a check without its label", entry.id);
}

#[test]
fn a_report_as_a_pdf_in_german() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    // A PDF, in German, with a value set on top.
    let (id, pdf) = (MACHINES[0].id, dir.join("report.pdf"));
    let out = cli(&["report", id, "--set", "mass.payload_kg=2.5", "--lang", "de", "--out", pdf.to_str().unwrap()]);
    assert_eq!(out.status.code(), cli(&["verdicts", id, "--set", "mass.payload_kg=2.5"]).status.code());
    let pdf = std::fs::read(pdf).unwrap();
    assert!(pdf.starts_with(b"%PDF-1.4") && pdf.ends_with(b"%%EOF\n"));
    assert!(pdf.windows(b"(Freigabe)".len()).any(|w| w == b"(Freigabe)"), "German headings in the PDF");
    assert!(pdf.windows(b"(set for this run)".len()).all(|w| w != b"(set for this run)"));
    let unknown = cli(&["report", id]);
    assert!(!unknown.status.success(), "a report needs --out");
}

/// The report said "every check passes" while checks it asks for were not judged (a gearbox's life without its
/// reference speed). It says no check fails and how many were not judged; the exit code stays 0 for them.
#[test]
fn report_says_no_check_fails_and_how_many_were_not_judged() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    let (html, gap) = (dir.join("not-judged-report.html"), dir.join("not-judged-axis.toml"));
    // The belt axis's file without its gearbox's reference speed: its gearbox life is a gap. As shipped, its
    // self-collision is answered by its construction (one carriage on one guide) and is no gap: the report signs off every
    // check.
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/single-axis.toml");
    let original = std::fs::read_to_string(file).unwrap();
    let without: Vec<&str> = original.lines().filter(|l| !l.starts_with("gearbox_reference_speed_rpm")).collect();
    assert_eq!(without.len() + 1, original.lines().count());
    std::fs::write(&gap, without.join("\n")).unwrap();
    for (machine, lang, said) in [
        (gap.to_str().unwrap(), "en", "no check fails, 1 not judged"),
        (gap.to_str().unwrap(), "de", "keine Prüfung durchgefallen, 1 nicht bewertet"),
        (file, "en", "every check passes"),
    ] {
        let out = cli(&["report", "--machine-file", machine, "--lang", lang, "--out", html.to_str().unwrap()]);
        assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
        let err = text(&out.stderr);
        assert!(err.contains(said), "{machine} {lang}: {err}");
    }
}

/// The vertical induction lift's guide carries nothing across it in the model: `analyze` printed a highest guide load of
/// "0.0000e0" and both guide lives "inf". The three columns stay empty and the error stream says why.
#[test]
fn analyze_leaves_a_guide_with_no_load_across_it_empty_and_says_why() {
    let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/induction-lift.toml");
    let out = cli(&["analyze", "--machine-file", file.to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
    let table = text(&out.stdout);
    let head: Vec<&str> = table.lines().next().unwrap().split(',').collect();
    let row: Vec<&str> = table.lines().nth(1).unwrap().split(',').collect();
    for column in ["guide_load_peak_n", "guide_life_km", "guide_life_h"] {
        assert_eq!(row[head.iter().position(|c| *c == column).unwrap()], "", "{column}: {table}");
    }
    assert!(text(&out.stderr).contains("the model puts no load across the guide"), "{}", text(&out.stderr));
}

/// `modes` writes the reported modes over an axis's stroke for every machine (a header alone after "position" where the
/// machine reports none). The single belt axis's carriage, m = 6 kg on k = EA / l1 + EA / l2 with EA = 451250 N, l the
/// unstretched belt of each section under the 250 N pretension, l = L / (1 + 250 / 451250) (as the machine's own
/// `the_carriage_mode_is_the_hand_calculated_one_at_two_places`): at x = 0, L = 0.15 m and 2.45 m, k = 3.194286e6 N/m,
/// sqrt(k / m) / (2 pi) = 116.1265 Hz; at x = 0.5 m, k = 9.261538e5 N/m, 62.5297 Hz; at x = 1 m, L = 1.15 m and 1.45 m,
/// k = 7.039880e5 N/m, 54.5164 Hz. Damping ratio 200 N s/m / (2 m w): 0.022842, 0.042421, 0.048657. (EA / L of the
/// stretched length gives 116.0943, 62.5123 and 54.5013 Hz.)
#[test]
fn modes_write_the_resonances_over_the_stroke() {
    for entry in MACHINES {
        let out = cli(&["modes", entry.id, "--points", "4"]);
        assert!(out.status.success(), "{}: {}", entry.id, text(&out.stderr));
        let table = text(&out.stdout);
        assert!(table.starts_with("position") && table.lines().count() == 5, "{}: {table}", entry.id);
    }
    let out = cli(&["modes", one_belt_axis().id, "--points", "3"]);
    let rows: Vec<Vec<f64>> =
        text(&out.stdout).lines().skip(1).map(|l| l.split(',').map(|v| v.parse().unwrap()).collect()).collect();
    for (row, by_hand) in
        rows.iter().zip([[0.0, 116.1265, 0.022842], [0.5, 62.5297, 0.042421], [1.0, 54.5164, 0.048657]])
    {
        // To the table's rounding: 4 decimals in Hz, 5 in the damping ratio.
        assert!(
            row.iter().zip(by_hand).zip([1e-6, 1e-4, 1e-5]).all(|((a, b), tol)| (a - b).abs() <= tol),
            "{row:?} against {by_hand:?} by hand"
        );
    }
    assert!(!cli(&["modes", one_belt_axis().id, "--points", "1"]).status.success());
}

/// `search` takes the config's own supply when no `--supply` is given: a config on S120 (`parts.motor_supply = "s120"`)
/// finds the 1FK7040-2AK7, which only the S120 offers, and says how many it could not simulate (none). Before, the
/// search fell back to 400 V and found nothing.
#[test]
fn search_takes_the_configs_own_supply() {
    let out = cli(&["search", MACHINES[1].id, "--series", "1FK7040-2AK7", "--set", "parts.motor_supply=\"s120\""]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let table = text(&out.stdout);
    assert_eq!(table.lines().count(), 2, "{table}");
    assert!(table.lines().nth(1).unwrap().starts_with(",1FK7040-2AK7,,6SL3120-1TE13-0AD0,"), "{table}");
    assert!(text(&out.stderr).contains("0 / 1"), "{}", text(&out.stderr));
}

/// The user's price list on the second machine of the list, by hand: the 1FK2104-5AK at 700 and its paired drive at 120
/// (one motor, so one of each) cost 820, printed in a `price` column beside `cost_kg`; a list without the drive leaves
/// the cell empty and names the drive's part number on the error stream; without `--prices` the table is the same
/// but for that column (header and row). `--rank-by price` without a list is refused with exit 2, before any search.
#[test]
fn search_prices_a_candidate_from_the_users_list_and_says_what_it_lacks() {
    let drive = sim_components::catalog::paired_drive("1FK2104-5AK", "400v");
    let dir = std::env::temp_dir().join(format!("sim-cli-prices-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let write = |name: &str, body: &str| {
        let path = dir.join(name);
        std::fs::write(&path, body).unwrap();
        path.to_string_lossy().into_owned()
    };
    let search = |extra: &[&str]| {
        let mut args = vec!["search", MACHINES[1].id, "--series", "1FK2104-5AK"];
        args.extend_from_slice(extra);
        cli(&args)
    };
    let plain = search(&[]);
    assert!(plain.status.success(), "{}", text(&plain.stderr));
    let plain = text(&plain.stdout);
    assert!(!plain.lines().next().unwrap().contains("price"), "{plain}");

    let full = write("full.csv", &format!("# my supplier, EUR\npart_number,price\n\n1FK2104-5AK,700\n{drive},120\n"));
    let priced = search(&["--prices", full.as_str()]);
    assert!(priced.status.success(), "{}", text(&priced.stderr));
    let priced = text(&priced.stdout);
    let cut = |table: &str, with_price: bool| -> Vec<Vec<String>> {
        table
            .lines()
            .map(|l| l.split(',').map(String::from).collect::<Vec<_>>())
            .map(|mut f| {
                if with_price {
                    f.remove(8);
                }
                f
            })
            .collect()
    };
    // The same table with the price column taken out; the column sits right after cost_kg.
    assert_eq!(cut(&priced, true), cut(&plain, false), "{priced}");
    let head: Vec<&str> = priced.lines().next().unwrap().split(',').collect();
    assert_eq!((head[7], head[8]), ("cost_kg", "price"), "{priced}");
    let row = priced.lines().nth(1).unwrap().split(',').collect::<Vec<_>>();
    assert_eq!(row[1], "1FK2104-5AK", "{priced}");
    assert_eq!(row[8], "820.00", "{priced}");

    let lacking = write("lacking.csv", "part_number,price\n1FK2104-5AK,700\n");
    let partial = search(&["--prices", lacking.as_str()]);
    assert!(partial.status.success(), "{}", text(&partial.stderr));
    let row = text(&partial.stdout).lines().nth(1).unwrap().split(',').map(String::from).collect::<Vec<_>>();
    assert_eq!(row[8], "", "{row:?}");
    assert!(text(&partial.stderr).contains(drive), "{}", text(&partial.stderr));

    let wanted = search(&["--rank-by", "price"]);
    assert_eq!(wanted.status.code(), Some(2));
    assert!(text(&wanted.stdout).is_empty() && text(&wanted.stderr).contains("--prices"), "{}", text(&wanted.stderr));
    std::fs::remove_dir_all(&dir).ok();
}

/// A drive's installation condition derates only a drive named from the catalogue: with the S210 6SL3210-5HE11-5UF0
/// (5 A rated) at the rated 1000 m `drive-current` is judged against 5 A; with no drive part named the drive is the
/// config's own by hand, which the condition cannot derate: refused with exit 2, naming the key.
#[test]
fn a_drive_condition_on_a_hand_entered_drive_is_refused() {
    let entry = MACHINES[1];
    let file = std::env::temp_dir().join(format!("sim-cli-derate-{}.toml", std::process::id()));
    let text_of = entry.default_config.replacen("[ratings]\n", "[ratings]\ndrive_altitude_m = 1000.0\n", 1);
    std::fs::write(&file, text_of).unwrap();
    let config = file.to_str().unwrap();
    let named =
        cli(&["verdicts", entry.id, "--config", config, "--motor", "1FK2104-5AK", "--drive", "6SL3210-5HE11-5UF0"]);
    let table = text(&named.stdout);
    let row =
        table.lines().find(|l| l.starts_with("drive-current,")).unwrap_or_else(|| panic!("{}", text(&named.stderr)));
    assert_eq!(row.split(',').nth(3), Some("5.000"));
    let hand = cli(&["verdicts", entry.id, "--config", config]);
    std::fs::remove_file(&file).unwrap();
    assert_eq!(hand.status.code(), Some(2), "{}", text(&hand.stderr));
    assert!(text(&hand.stderr).contains("ratings.drive_altitude_m"), "{}", text(&hand.stderr));
}

/// A price list with a duplicate, a negative and a non-numeric price is refused with exit 2, naming the file and the
/// line of the fault (the notes and blank lines count as lines); so is one without the header.
#[test]
fn a_faulty_price_list_is_refused_with_file_and_line() {
    let dir = std::env::temp_dir().join(format!("sim-cli-prices-faulty-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let cases = [
        ("duplicate.csv", "part_number,price\n# note\nA,1\n\nB,2\nA,3\n", ":6:", "A"),
        ("negative.csv", "part_number,price\nA,1\nB,-2\n", ":3:", "B"),
        ("text.csv", "part_number,price\nA,cheap\n", ":2:", "cheap"),
        ("header.csv", "# a note\nA,1\n", ":2:", "A,1"),
    ];
    for (name, body, line, said) in cases {
        let path = dir.join(name);
        std::fs::write(&path, body).unwrap();
        let file = path.to_string_lossy().into_owned();
        let out = cli(&["search", MACHINES[1].id, "--series", "1FK2104-5AK", "--prices", file.as_str()]);
        assert_eq!(out.status.code(), Some(2), "{name}");
        let said_err = text(&out.stderr);
        assert!(said_err.contains(&format!("{file}{line}")) && said_err.contains(said), "{name}: {said_err}");
        assert!(text(&out.stdout).is_empty(), "{name}");
    }
    std::fs::remove_dir_all(&dir).ok();
}

/// `modes --shapes` writes the app's mode list (`shapes::mode_views` at the start pose), and `workspace` its workspace
/// map (`shapes::workspace_slice` at the middle of the third axis's range, with each motor's peak torque), on the first
/// machine that has each; a machine whose motors move its tool as its axes has no map.
#[test]
fn the_mode_shapes_and_the_workspace_map_are_written_as_csv() {
    use sim_components::shapes::{mode_views, workspace_slice};
    let built = |e: &sim_core::MachineEntry| sim_components::Sim::new(e, &e.config()).unwrap();
    let start = |e: &sim_core::MachineEntry| e.config().f64s("start.pose").unwrap();
    let entry = MACHINES.iter().copied().find(|e| !built(e).machine.modes(&start(e)).is_empty()).unwrap();
    let out = cli(&["modes", entry.id, "--shapes"]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let views = mode_views(entry, &entry.config(), &start(entry)).unwrap();
    let lines: Vec<String> = text(&out.stdout).lines().map(String::from).collect();
    assert!(
        lines[0].starts_with("mode,hz,damping,linear_hz,linear_damping,shape,stiffness,s0_re,s0_im"),
        "{}",
        lines[0]
    );
    assert_eq!(lines.len(), 1 + views.len());
    let first: Vec<&str> = lines[1].split(',').collect();
    assert_eq!(first[1], format!("{:.4}", views[0].hz));
    assert_eq!(first.len(), 7 + 2 * views[0].shape.re.len());

    let middle = |sim: &sim_components::Sim| {
        let axes = sim.machine.axes();
        (axes.len() >= 3).then(|| (axes[2].min + axes[2].max) / 2.0)
    };
    let (entry, sim) = MACHINES
        .iter()
        .copied()
        .map(|e| (e, built(e)))
        .find(|(_, sim)| middle(sim).is_some_and(|z| sim.machine.condition(&[0.0, 0.0, z]).is_some()))
        .unwrap();
    let out = cli(&["workspace", entry.id, "--points", "5"]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let limits = sim_components::ability::limits(&sim);
    let slice = workspace_slice(sim.machine.as_ref(), middle(&sim).unwrap(), 5, &limits).unwrap();
    let lines: Vec<String> = text(&out.stdout).lines().map(String::from).collect();
    assert_eq!((lines[0].as_str(), lines.len()), ("x,y,condition,goes,acceleration_m_s2", 26));
    let centre: Vec<&str> = lines[1 + 12].split(',').collect();
    assert_eq!(centre[2], format!("{:.6}", slice.condition[12]));
    assert_eq!(centre[4], format!("{:.4}", slice.acceleration[12]));
    let flat = MACHINES.iter().copied().find(|e| built(e).machine.condition(&start(e)).is_none()).unwrap();
    assert_eq!(cli(&["workspace", flat.id]).status.code(), Some(2));
}

/// The workspace map's columns are named after the machine's first two axes (with the unit where it is not m), and the
/// error stream names the third axis the slice is at with its value and unit: on a machine whose third axis is a tilt
/// the columns read "x" and "y" over its height and a tilt, and `--z` read as a height.
#[test]
fn the_workspace_map_names_the_machines_own_axes() {
    let (entry, axes) = MACHINES
        .iter()
        .copied()
        .find_map(|e| {
            let sim = sim_components::Sim::new(e, &e.config()).ok()?;
            let axes = sim.machine.axes().to_vec();
            let third = axes.get(2)?;
            let middle = (third.min + third.max) / 2.0;
            (third.id != "z" && sim_components::shapes::slice_pose(sim.machine.as_ref(), middle).is_some())
                .then_some((e, axes))
        })
        .expect("a machine with a workspace map whose third axis is not z");
    let out = cli(&["workspace", entry.id, "--points", "2"]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let stdout = text(&out.stdout);
    let header: Vec<&str> = stdout.lines().next().unwrap().split(',').collect();
    for (column, axis) in header.iter().zip(&axes[..2]) {
        let named = if axis.unit == "m" { axis.id.to_string() } else { format!("{}_{}", axis.id, axis.unit) };
        assert_eq!(*column, named, "{header:?}");
    }
    assert_ne!(header[..2], ["x", "y"]);
    let third = &axes[2];
    let slice = format!("{} = {:.4} {}", third.id, (third.min + third.max) / 2.0, third.unit);
    assert!(text(&out.stderr).contains(&slice), "{slice}: {}", text(&out.stderr));
}

/// The workspace map of every registered machine as `workspace` makes it (the middle of the third axis, each motor's
/// limits): machines with more than three axes
/// panicked when the map was probed with a pose of three. Out of reach the acceleration is NaN and only there.
#[test]
fn every_machine_with_a_workspace_map_draws_it_whatever_its_number_of_axes() {
    let mut drawn = Vec::new();
    for entry in MACHINES {
        let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
        let axes = sim.machine.axes();
        let Some(third) = axes.get(2) else { continue };
        let limits = sim_components::ability::limits(&sim);
        let z = (third.min + third.max) / 2.0;
        let Some(slice) = sim_components::shapes::workspace_slice(sim.machine.as_ref(), z, 3, &limits) else {
            continue;
        };
        for (condition, acceleration) in slice.condition.iter().zip(&slice.acceleration) {
            assert!(!condition.is_nan() && condition.is_finite() != acceleration.is_nan(), "{}", entry.id);
        }
        drawn.push((entry.id, axes.len()));
    }
    // The probe was a pose of three values, which a machine of four axes or more read past (a panic): five of the ten
    // machines with a map have four axes or more.
    assert!(drawn.len() >= 10 && drawn.iter().filter(|(_, n)| *n >= 4).count() >= 5, "{drawn:?}");
}

/// `--help`, `-h` and `help` print the overview on the output stream and succeed: one command to a line, none of the
/// lines wider than 100 columns (the usage was one line of 4.3 kB). `help COMMAND` and `COMMAND --help` print the part
/// of that command alone; a usage error names that help in a line or two instead of printing everything.
#[test]
fn help_prints_the_commands_one_to_a_line_and_the_options_of_one() {
    let overview = text(&cli(&["help"]).stdout);
    assert!(overview.lines().count() > 25 && overview.lines().all(|l| l.chars().count() <= 100), "{overview}");
    assert!(overview.lines().any(|l| l.trim_start().starts_with("verdicts ")), "{overview}");
    for flag in ["--help", "-h"] {
        let out = cli(&[flag]);
        assert_eq!(out.status.code(), Some(0), "{flag}");
        assert_eq!(text(&out.stdout), overview, "{flag}");
    }
    let run = cli(&["help", "run"]);
    assert_eq!(run.status.code(), Some(0));
    let run = text(&run.stdout);
    assert!(run.starts_with("sim-cli run MACHINE") && run.contains("--stop-category") && !run.contains("--bands"));
    assert_eq!(text(&cli(&["run", "--help"]).stdout), run);
    assert!(text(&cli(&["help", "verdicts", "--lang", "de"]).stdout).contains("Beurteilt"));
    for topic in ["options", "paths", "units"] {
        assert_eq!(cli(&["help", topic]).status.code(), Some(0), "{topic}");
    }
    // The errors: one line naming the command's help, or for an unknown word the way to the commands.
    let wrong = cli(&["run"]);
    assert_eq!(wrong.status.code(), Some(2));
    let said = text(&wrong.stderr);
    assert!(said.lines().count() == 1 && said.contains("sim-cli help run"), "{said}");
    let unknown = cli(&["nonsense"]);
    assert_eq!(unknown.status.code(), Some(2));
    assert!(text(&unknown.stderr).contains("nonsense") && text(&unknown.stderr).lines().count() == 1);
    assert_eq!(cli(&["help", "nonsense"]).status.code(), Some(2));
    assert_eq!(cli(&[]).status.code(), Some(2));
}

/// `tune` with targets no gain meets (at the start pose alone, to keep the run short): the rows say FAIL, the exit code
/// is 1 (judged), and the error stream has the `--set` words and says the targets are not met. Its help says how it
/// differs from `tuning`, in both languages.
#[test]
fn tune_exits_1_where_its_targets_are_not_met() {
    let id = one_belt_axis().id;
    let out = cli(&["tune", id, "--set", "cycle.segment=[]", "--phase-margin", "89", "--gain-margin", "80"]);
    assert_eq!(out.status.code(), Some(1), "{}", text(&out.stderr));
    let rows = text(&out.stdout);
    assert!(rows.starts_with("motor,key,before,after,") && rows.contains("drive.velocity_kp_nm_s_rad"), "{rows}");
    assert!(rows.lines().skip(1).all(|l| l.ends_with(",FAIL")), "{rows}");
    assert!(text(&out.stderr).contains("--set drive.velocity_kp_nm_s_rad="), "{}", text(&out.stderr));
    for lang in ["en", "de"] {
        let help = text(&cli(&["help", "tune", "--lang", lang]).stdout);
        assert!(help.contains("tuning") && help.contains("--no-notch"), "{lang}: {help}");
    }
}

/// The web unwind machine (MACHINES[26]) judged: each row ends with its unit, where its limit comes from and its notes;
/// a gearbox life it cannot judge (its file without the reference speed: a rated torque and a required life, no n2B) is
/// named on the error stream, not left out in silence, with the checks whose limits are estimates; the exit code stays
/// 0. As shipped it rates n2B (since 14 December 2026) and judges the life. The full DC link reads "link-full", not a
/// figure at its limit. Before 13 December 2026 the table had five columns and the error stream said nothing of the
/// gearbox life. And the six-axis arm, which has no axis in m, has no "settling" row (it read 0 against 5 mm, ok) but
/// names it as not judged.
#[test]
fn verdicts_name_the_source_unit_and_notes_and_what_was_not_judged() {
    let shipped = cli(&["verdicts", MACHINES[26].id]);
    assert_eq!(shipped.status.code(), Some(0), "{}", text(&shipped.stderr));
    let judged = text(&shipped.stdout).contains("gearbox-life,unwind,")
        && text(&shipped.stdout).contains("gearbox-life,rewind,");
    assert!(judged && !text(&shipped.stderr).contains("not judged: needs"), "{}", text(&shipped.stderr));
    let original = MACHINES[26].default_config;
    // The rating (a catalogue value without bounds).
    let without: Vec<&str> = original.lines().filter(|l| !l.contains("gearbox_reference_speed_rpm =")).collect();
    assert_eq!(without.len() + 1, original.lines().count());
    let gap = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("unwind-without-n2b.toml");
    std::fs::write(&gap, without.join("\n")).unwrap();
    let run = cli(&["verdicts", MACHINES[26].id, "--config", gap.to_str().unwrap()]);
    assert_eq!(run.status.code(), Some(0), "{}", text(&run.stderr));
    let (out, err) = (text(&run.stdout), text(&run.stderr));
    let row = |check: &str| -> Vec<String> {
        let line = out.lines().find(|l| l.starts_with(&format!("{check},unwind,"))).unwrap_or_else(|| panic!("{out}"));
        line.split(',').map(str::to_string).collect()
    };
    // The config's own words: "[catalogue]" with the gearbox's name, "[catalogue] Motor Module ... 5 A rated".
    assert_eq!(row("gearbox-continuous")[5..], ["N m", "catalogue", ""]);
    assert_eq!(row("drive-current")[5..], ["A", "catalogue", ""]);
    assert_eq!(row("gearbox-input-speed")[5], "rpm");
    assert_eq!(row("dc-link-energy")[5..], ["J", "catalogue", "link-full"]);
    assert!(err.contains("gearbox-life (unwind): not judged: needs ratings.gearbox_reference_speed_rpm"), "{err}");
    assert!(!out.contains("gearbox-life,"), "{out}");
    // Every limit here is a catalogue value; the arm's DC link is an estimate, and named.
    assert!(!err.contains("--bands"), "{err}");

    let arm = cli(&["verdicts", "urdf-arm"]);
    assert_judged(&arm);
    let said = text(&arm.stderr);
    let estimates = said.lines().find(|l| l.contains("--bands")).unwrap_or_else(|| panic!("{said}"));
    assert!(estimates.contains("dc-link-energy") && !estimates.contains("drive-current"), "{estimates}");
    assert!(!text(&arm.stdout).contains("\nsettling,"), "{}", text(&arm.stdout));
    assert!(text(&arm.stderr).contains("settling: not judged: the machine has no axis in m"), "{}", text(&arm.stderr));

    // A config that rates the stop asks for checks only `sim-cli stop` judges: named as such, no row, exit code kept.
    let entry = MACHINES[0];
    let file = std::env::temp_dir().join(format!("sim-cli-stop-rated-{}.toml", std::process::id()));
    let rated = entry.default_config.replacen(
        "[ratings]\n",
        "[ratings]\nmax_stopping_distance_m = 0.01\nbrake_max_work_j = 1.0\n",
        1,
    );
    std::fs::write(&file, rated).unwrap();
    let stop = cli(&["verdicts", entry.id, "--config", file.to_str().unwrap()]);
    std::fs::remove_file(&file).unwrap();
    assert_judged(&stop);
    let (out, err) = (text(&stop.stdout), text(&stop.stderr));
    assert!(!out.contains("stopping-distance,") && !out.contains("stop-dc-link,"), "{out}");
    for check in ["stopping-distance", "stop-dc-link", "brake-work (a)"] {
        assert!(err.contains(&format!("{check}: not judged here: only sim-cli stop judges it")), "{err}");
    }
}

/// `verdicts` says where the machine's own parts can never meet, and why: the screw axis (one carriage on one guide) has no
/// row "self-collision" and says so on the error stream; the six-axis arm, with links to compare, has the row and tells
/// the planned cycle's least clearance between its parts instead.
#[test]
fn verdicts_say_where_the_machines_own_parts_cannot_meet() {
    for (id, checked) in [("screw-axis", false), ("urdf-arm", true)] {
        let out = cli(&["verdicts", id]);
        assert_judged(&out);
        let row = text(&out.stdout).lines().any(|l| l.starts_with("self-collision,"));
        let said = text(&out.stderr).contains("self-collision: cannot happen: one carriage on one straight guide");
        let figure = text(&out.stderr).contains("least clearance between the machine's own parts");
        assert_eq!((row, said, figure), (checked, !checked, checked), "{id}: {}", text(&out.stderr));
    }
}

/// `parameters` prints the header and, for the first machine with two motors with an S210 converter by name (`--drive`),
/// the speed controller's gain as the p1460 row of each motor with the config's number unchanged, says on the error
/// stream that it is an aid to be checked against the firmware, and exits 0; without a drive part it exits 2 with nothing
/// on standard output, and `--family` makes the list (an S120's Kv parameter p2538 comes up; a family that is none is
/// refused).
#[test]
fn parameters_lists_the_drive_parameters_and_refuses_a_machine_without_a_catalogue_drive() {
    let two = |e: &&sim_core::MachineEntry| (e.build)(&e.config()).unwrap().motors().len() == 2;
    let machine = MACHINES.iter().copied().find(two).unwrap().id;
    let s210 = ["--drive", "6SL3210-5HE11-5UF0"];
    let out = cli(&[&["parameters", machine][..], &s210].concat());
    assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
    let stdout = text(&out.stdout);
    let mut lines = stdout.lines();
    assert_eq!(lines.next(), Some("motor,key,value,unit,parameter,name,parameter_value,parameter_unit,basis"));
    let kp: Vec<Vec<&str>> =
        stdout.lines().filter(|l| l.contains(",velocity_kp_nm_s_rad,")).map(|l| l.split(',').collect()).collect();
    assert_eq!(kp.len(), 2, "one per motor: {stdout}");
    for f in &kp {
        assert_eq!(
            (f.len(), f[3], f[4], f[5], f[7], f[8]),
            (9, "N m s/rad", "p1460", "Speed controller P gain", "Nms/rad", "printed")
        );
        assert_eq!(f[2], f[6], "Kp is kept");
    }
    assert!(stdout.lines().any(|l| l.contains(",current_kp_v_a,") && l.ends_with(",,,,none")), "{stdout}");
    assert!(text(&out.stderr).contains("commissioning") && text(&out.stderr).contains("firmware"));
    let german = text(&cli(&[&["parameters", machine, "--lang", "de"][..], &s210].concat()).stderr);
    assert!(german.contains("Inbetriebnahme"), "{german}");
    // `--out` holds what standard output shows (the file is moved into place by the command's last flush).
    let file = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("parameters.csv");
    let _ = std::fs::remove_file(&file);
    let _ = std::fs::remove_file(format!("{}.source.toml", file.display()));
    let written = cli(&[&["parameters", machine, "--out", file.to_str().unwrap()][..], &s210].concat());
    assert_eq!(written.status.code(), Some(0), "{}", text(&written.stderr));
    assert_eq!(std::fs::read_to_string(&file).unwrap(), stdout);

    let none = cli(&["parameters", machine]);
    assert_eq!((none.status.code(), none.stdout.is_empty()), (Some(2), true));
    assert!(text(&none.stderr).contains("--family"), "{}", text(&none.stderr));
    let s120 = cli(&["parameters", machine, "--family", "s120"]);
    assert_eq!(s120.status.code(), Some(0), "{}", text(&s120.stderr));
    assert!(text(&s120.stdout).contains(",p2538,"));
    assert_eq!(cli(&["parameters", machine, "--family", "g120"]).status.code(), Some(2));
    assert!(text(&cli(&["help", "parameters"]).stdout).contains("--family"));
}

/// A count is a whole number in its range, and a range of values needs a start above 0 and an end it can reach: each
/// of these was cut to fit (`as usize` of -3 is 0, of 2.5 is 2, a count of 0 gave no rows) or run on nothing. All
/// are refused with exit code 2 before anything runs, the error naming the option; `workspace --z` outside the third
/// axis's range is refused, not moved to its end.
#[test]
fn counts_and_ranges_that_make_no_sense_are_refused() {
    let id = MACHINES[0].id;
    let refused: &[&[&str]] = &[
        &["sweep", id, "--count", "0"],
        &["sweep", id, "--count", "-3"],
        &["sweep", id, "--count", "2.5"],
        &["sweep", id, "--count", "1", "--to", "100"],
        &["sweep", id, "--from", "10", "--to", "10"],
        &["sweep", id, "--motor", "-1"],
        // A frequency at or below 0 is refused naming the frequency: frequencies_that_are_not_above_zero_are_refused.
        &["bode", id, "--count", "0"],
        &["optimise", id, "--runs", "0"],
        &["optimise", id, "--runs", "-1"],
        &["optimise", id, "--runs", "2.5"],
        &["modes", id, "--points", "1"],
        &["transmission", id, "--count", "2.5"],
        &["transmission", id, "--from", "5", "--to", "2", "--count", "3"],
        &["run", id, "--time", "0.01", "--every", "0"],
        &["run", id, "--time", "0.01", "--every", "2.5"],
    ];
    for args in refused {
        let out = cli(args);
        let err = text(&out.stderr);
        assert_eq!(out.status.code(), Some(2), "{args:?}: {err}");
        assert!(err.contains("--"), "{args:?} names no option: {err}");
    }
    // One value at the start is a range of one; a descending sweep stays allowed.
    assert!(cli(&["bode", id, "--from", "5", "--to", "5", "--count", "1"]).status.success());
    assert!(cli(&["sweep", id, "--from", "100", "--to", "10", "--count", "2"]).status.success());

    let third = MACHINES
        .iter()
        .copied()
        .find(|e| {
            let sim = sim_components::Sim::new(e, &e.config()).unwrap();
            sim.machine.axes().len() >= 3 && sim.machine.condition(&e.config().f64s("start.pose").unwrap()).is_some()
        })
        .unwrap();
    let sim = sim_components::Sim::new(third, &third.config()).unwrap();
    let top = sim.machine.axes()[2].max;
    let (inside, outside) = (top.to_string(), (top + 1.0).to_string());
    assert!(cli(&["workspace", third.id, "--points", "3", "--z", &inside]).status.success());
    let out = cli(&["workspace", third.id, "--points", "3", "--z", &outside]);
    assert_eq!(out.status.code(), Some(2), "{}", text(&out.stderr));
    assert!(text(&out.stderr).contains("--z"), "{}", text(&out.stderr));
}

/// `fmu` refuses a config that names a file the FMU would not find (it reads it from where its importer runs):
/// `arm.urdf_file` of a file on disk (the built-in arm's URDF, which the command line reads), where the machine's own
/// config names "builtin:six-axis".
#[test]
fn an_fmu_refuses_a_file_it_cannot_carry() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    let crates = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let shipped = std::fs::read_dir(crates)
        .unwrap()
        .map(|c| c.unwrap().path().join("urdf").join("six-axis.urdf"))
        .find(|p| p.exists())
        .unwrap();
    let urdf = dir.join("my-arm.urdf");
    std::fs::copy(shipped, &urdf).unwrap();
    let set = format!("arm.urdf_file={:?}", urdf.to_str().unwrap().replace('\\', "/"));
    let _ = std::fs::remove_file(dir.join("never.fmu"));
    let out = cli(&["fmu", "urdf-arm", "--set", &set, "--out", dir.join("never.fmu").to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(2), "{}", text(&out.stderr));
    assert!(text(&out.stderr).contains("arm.urdf_file"), "{}", text(&out.stderr));
    assert!(!dir.join("never.fmu").exists());
}

/// `--fault PART:KIND[:SEVERITY[:START_S]]` is `--set fault=[...]` in short: the first fault a machine lists (one that
/// needs no effect) at 0.3 s shows in the signals (one fault, severity 1 from 0.3 s on), and a word that does not read, or
/// a part the machine does not have, is refused with exit code 2.
#[test]
fn a_fault_on_the_command_line_is_injected_and_a_bad_one_is_refused() {
    let (entry, part) = MACHINES
        .iter()
        .find_map(|entry| {
            let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
            let mut parts = sim.machine.fault_parts();
            parts.extend(sim_components::inject::drive_parts(sim.machine.as_ref()));
            let part = parts.into_iter().find(|p| p.needs.is_none())?;
            Some((*entry, part))
        })
        .expect("a machine lists a fault");
    let word = format!("{}:{}:1:0.3", part.id, part.kinds[0]);
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("fault.csv");
    let _ = std::fs::remove_file(&path);
    let out = cli(&["run", entry.id, "--cycle", "--time", "0.6", "--fault", &word, "--out", path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    // The fault report on the error stream: the fault, and (monitoring is off in the shipped configs) that nothing caught it.
    let (report, again) = (text(&out.stderr), cli(&["run", entry.id, "--cycle", "--time", "0.1", "--fault", &word]));
    assert!(report.contains("Fault: configured") && report.contains("no drive monitor tripped"), "{report}");
    assert!(text(&again.stderr).contains("the run ended before it began"), "{}", text(&again.stderr));
    // In German all of the line is German: "ab 0.3000 s", not "from".
    let german = text(&cli(&["run", entry.id, "--cycle", "--time", "0.1", "--fault", &word, "--lang", "de"]).stderr);
    assert!(german.contains(" ab 0.3000 s") && !german.contains(" from "), "{german}");
    // One a running simulation was given (a saved config keeps `injected = true`) is told apart from the config's own.
    let injected = format!("fault=[{{ part = \"{}\", kind = \"{}\", injected = true }}]", part.id, part.kinds[0]);
    let given = cli(&["run", entry.id, "--cycle", "--time", "0.1", "--set", &injected]);
    assert!(text(&given.stderr).contains("Fault: injected at run time"), "{}", text(&given.stderr));
    let csv = std::fs::read_to_string(&path).unwrap();
    let mut lines = csv.lines();
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    let column = |name: &str| header.iter().position(|h| h.starts_with(name)).unwrap();
    let rows: Vec<Vec<f64>> = lines.map(|l| l.split(',').map(|v| v.parse().unwrap()).collect()).collect();
    let (count, severity) = (column("fault.active_count"), column("fault.severity_max"));
    assert_eq!((rows[200][count], rows[200][severity]), (0.0, 0.0), "{word}: before its start");
    let last = rows.last().unwrap();
    assert!(last[count] == 1.0 && last[severity] == 1.0, "{word}: {last:?}");
    for bad in [part.id.clone(), format!("{}:{}:x", part.id, part.kinds[0]), format!("{word}:9"), "no.such:part".into()]
    {
        let out = cli(&["run", entry.id, "--cycle", "--time", "0.1", "--fault", &bad]);
        assert_eq!(out.status.code(), Some(2), "{bad}: {}", text(&out.stderr));
    }
}

/// `faults MACHINE` lists every part and kind with what `--fault` does with it on the config: a drive's magnet loss is taken, a cooling
/// fouling is refused with the switch named where no part warms and taken once it is on.
#[test]
fn the_faults_command_lists_what_a_machine_takes_and_why_not() {
    let (entry, motor) = MACHINES
        .iter()
        .find_map(|entry| {
            let cfg = entry.config();
            let sim = sim_components::Sim::new(entry, &cfg).ok()?;
            (cfg.bool("effects.part_heating") == Ok(false)
                && cfg.get("motor.kind").map_or(true, |k| k.as_str() == Some("servo")))
            .then(|| (*entry, sim.machine.motors()[0].id.to_string()))
        })
        .expect("a machine with a servo and the part heating off");
    let out = cli(&["faults", entry.id]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let table = text(&out.stdout);
    let result = |table: &str, part: &str, kind: &str| {
        table
            .lines()
            .find_map(|l| {
                let c: Vec<&str> = l.split('\t').collect();
                (c.len() == 3 && c[0] == part && c[1] == kind).then(|| c[2].to_string())
            })
            .unwrap_or_else(|| panic!("{part}/{kind} not listed in {table}"))
    };
    assert_eq!(result(&table, &format!("motor.{motor}"), "magnet_loss"), "ok");
    let cooling = result(&table, "cooling", "fouling");
    assert!(cooling.starts_with("error-fault-needs-effect"), "{cooling}");
    assert!(table.lines().next().unwrap().starts_with("part\tkind\tresult"));
    let on = text(&cli(&["faults", entry.id, "--set", "effects.part_heating=true"]).stdout);
    assert_eq!(result(&on, "cooling", "fouling"), "ok");
}

/// `run` refuses a negative time, a negative moment to switch off or stop at, and a time of more base steps than a run
/// may take (`sim_core::MOST_RUN_STEPS`: the python module's cap), rather than writing one row, running from step 0
/// or never returning.
#[test]
fn run_refuses_times_out_of_range() {
    let id = MACHINES[0].id;
    for bad in [["--time", "-1"], ["--disable-at", "-5"], ["--stop-at", "-0.5"], ["--time", "1e12"]] {
        let out = cli_returns(&["run", id, "--cycle", bad[0], bad[1], "--out", "NUL"]);
        assert_eq!(out.status.code(), Some(2), "{bad:?}: {}", text(&out.stderr));
        assert!(text(&out.stderr).contains(bad[0]), "{bad:?}: {}", text(&out.stderr));
    }
}

/// `parts` on the second machine of the list (one motor) with the 1FK2104-5AK and a drive named: a line each, the motor's
/// 3.7 kg with the brake the config has from its row; priced at 700 and 120 the total 820 is on the error stream; a list without the drive leaves its
/// price empty and names it in place of a total. A config that names no part has no line and says so.
#[test]
fn parts_lists_what_the_config_names_with_the_users_prices() {
    let (id, drive) = (MACHINES[1].id, sim_components::catalog::paired_drive("1FK2104-5AK", "400v"));
    let dir = std::env::temp_dir().join(format!("sim-cli-parts-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let list = |prices: &str| {
        let path = dir.join("prices.csv");
        std::fs::write(&path, format!("part_number,price\n{prices}")).unwrap();
        let out = cli(&["parts", id, "--motor", "1FK2104-5AK", "--drive", drive, "--prices", &path.to_string_lossy()]);
        assert!(out.status.success(), "{}", text(&out.stderr));
        (text(&out.stdout).lines().map(String::from).collect::<Vec<_>>(), text(&out.stderr))
    };
    let (lines, said) = list(&format!("1FK2104-5AK,700\n{drive},120\n"));
    assert_eq!(lines[0], "part,part_number,count,maker,mass_kg,table,estimated,price");
    // What is estimated for each, as the search names it.
    let motor = sim_components::catalog::estimated_data("1FK2104-5AK", "400v", "").join(";");
    let of_drive = sim_components::catalog::estimated_data("", "400v", drive).join(";");
    assert_eq!(lines[1], format!("motor,1FK2104-5AK,1,siemens,3.70,siemens/motors_s210.csv,{motor},700.00"));
    assert_eq!(lines[2], format!("drive,{drive},1,siemens,,siemens/converters_s210.csv,{of_drive},120.00"));
    assert!(lines.len() == 3 && said.contains("820.00"), "{lines:?} {said}");
    let (lines, said) = list("1FK2104-5AK,700\n");
    assert!(lines[2].ends_with(',') && said.contains(drive) && !said.contains("700"), "{lines:?} {said}");
    std::fs::remove_dir_all(&dir).ok();
    let none = cli(&["parts", id]);
    assert_eq!(text(&none.stdout).lines().count(), 1);
    assert!(text(&none.stderr).contains("[parts]"), "{}", text(&none.stderr));
}

/// `--report` writes the diagnosis, the parts list and the workspace map to a file, with their own title and figures, beside
/// the table; a PDF begins as one does.
#[test]
fn the_diagnosis_the_parts_and_the_workspace_write_a_report() {
    let dir = std::env::temp_dir().join(format!("sim-cli-reports-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mapped = MACHINES
        .iter()
        .find(|e| {
            let sim = sim_components::Sim::new(e, &e.config()).unwrap();
            let axes = sim.machine.axes();
            axes.len() >= 3
                && sim_components::shapes::slice_pose(sim.machine.as_ref(), (axes[2].min + axes[2].max) / 2.0).is_some()
        })
        .unwrap();
    for (name, args, title, figure) in [
        (
            "diagnose",
            ["diagnose", MACHINES[1].id, "--fault", "friction:lubrication_loss"],
            "diagnose-title",
            "following_error".to_string(),
        ),
        ("parts", ["parts", MACHINES[1].id, "--motor", "1FK2104-5AK"], "report-parts", "1FK2104-5AK".to_string()),
        ("workspace", ["workspace", mapped.id, "--points", "5"], "workspace-title", "%".to_string()),
    ] {
        for ending in ["html", "pdf"] {
            let file = dir.join(format!("{name}.{ending}"));
            let out = cli(&[&args[..], &["--report", &file.to_string_lossy()]].concat());
            assert!(out.status.success(), "{name}: {}", text(&out.stderr));
            assert!(!out.stdout.is_empty(), "{name}: the table as well");
            let written = std::fs::read(&file).unwrap();
            if ending == "pdf" {
                assert!(written.starts_with(b"%PDF"), "{name}");
                continue;
            }
            let page = String::from_utf8(written).unwrap();
            let title = sim_machines::translations("en", MACHINES[1]).tr(title).to_string();
            assert!(page.contains(&title) && page.contains(&figure), "{name}: no {title} or {figure}");
            assert!(page.contains("<table"), "{name}: no table");
        }
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// `--coupling` and the like name a part as `--set parts.coupling` does; `search --part` tries every one of a kind, the
/// passing ones first, and refuses an option of the motor search, a kind there is none of and a part with no place.
#[test]
fn other_parts_are_named_listed_and_searched() {
    use sim_components::catalog::{element_names, has_place};
    let screw = MACHINES.iter().find(|m| has_place(&m.config(), "coupling")).unwrap().id;
    let name = "ROBA-ES-24-98ShA";
    let parts = |named: &[&str]| text(&cli(&[&["parts", screw], named].concat()).stdout);
    assert!(parts(&["--coupling", name]).contains(&format!("coupling,{name},")), "{}", parts(&["--coupling", name]));
    assert_eq!(parts(&["--coupling", name]), parts(&["--set", &format!("parts.coupling=\"{name}\"")]));
    let out = cli(&["search", screw, "--part", "coupling"]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let found = text(&out.stdout);
    let rows: Vec<&str> = found.lines().skip(1).collect();
    assert_eq!(rows.len(), element_names("coupling").len());
    let ok = rows.iter().take_while(|r| r.split(',').nth(4) == Some("ok")).count();
    assert!(ok > 0 && rows[ok..].iter().all(|r| r.split(',').nth(4) == Some("FAIL")), "{found}");
    assert!(rows.iter().all(|r| r.split(',').count() == 9), "{found}");
    refused(&["search", screw, "--part", "wheel"], "wheel");
    refused(&["search", screw, "--part", "coupling", "--axes"], "--axes");
    refused(&["verdicts", screw, "--pinion", "PK1-2-22H-090"], "PK1-2-22H-090");
}

/// `--resize` takes what hangs on a dimension along; a command for several machines, and a value that does not read, are
/// refused. (The laws themselves: `sim-machines/tests/design.rs`.)
#[test]
fn resize_changes_a_dimension_with_what_hangs_on_it() {
    // The first dimension a mass hangs on: what the motors then feel.
    let heavier = |e: &'static sim_core::MachineEntry| {
        let all = sim_components::design::dimensions(e);
        all.into_iter().find(|d| d.scales.iter().any(|s| s.key.starts_with("mass."))).map(|d| (e, d))
    };
    let designed = MACHINES.iter().copied().filter(|e| !e.design.is_empty());
    let (entry, dimension) = designed.filter_map(heavier).next().unwrap();
    let value = entry.config().f64(&dimension.key).unwrap() * 1.1;
    let peak = |option: &str| {
        let out = cli(&["verdicts", entry.id, option, &format!("{}={value}", dimension.key)]);
        assert_judged(&out);
        text(&out.stdout).lines().find(|l| l.starts_with("motor-peak,")).unwrap().to_string()
    };
    assert_ne!(peak("--resize"), peak("--set"), "the masses do not follow");
    for args in [["verdicts", entry.id, "--resize", "nonsense"], ["verdicts", entry.id, "--resize", "a=b"]] {
        assert_eq!(cli(&args).status.code(), Some(2), "{args:?}");
    }
}

/// `stand --table` writes a config on a table whose members, weights and frequencies it lists; `--choose` finds the lightest
/// profile that keeps a limit, and picks none without one; `--set parts.beam` and `--beam` put the same profile in.
#[test]
fn a_stand_is_built_weighed_and_its_profile_chosen() {
    let entry = MACHINES[0];
    let path = scratch(entry, "stand.toml");
    let out = cli(&["stand", entry.id, "--table", "1.2x0.8x0.9", "--profile", "8 80x80", "--write", &path]);
    assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
    assert_eq!(text(&out.stdout).lines().count(), 17, "{}", text(&out.stdout));
    let choose = |set: &[&str]| cli(&[&["stand", entry.id, "--config", &path, "--choose", "stand"], set].concat());
    let limit = "ratings.stand_min_frequency_hz";
    assert!(text(&choose(&[]).stderr).contains(limit));
    let found = text(&choose(&["--set", &format!("{limit} = 15.0")]).stdout);
    let first = found.lines().find(|l| l.ends_with(",ok")).unwrap();
    assert!(first.split(',').nth(2).unwrap().parse::<f64>().unwrap() >= 15.0, "{first}");
    let judged = cli(&["verdicts", entry.id, "--config", &path, "--set", &format!("{limit} = 500.0")]);
    assert!(text(&judged.stdout).lines().any(|l| l.contains("stand-first-mode") && l.contains("FAIL")));
    refused(&["stand", entry.id, "--choose", "chair"], "chair");
    let parts = |named: &[&str]| text(&cli(&[&["parts", entry.id], named].concat()).stdout);
    assert!(parts(&["--beam", "8 80x40"]).contains("beam,8 80x40,1.3,item"));
    assert_eq!(parts(&["--beam", "8 80x40"]), parts(&["--set", "parts.beam=\"8 80x40\""]));
}

/// `why` splits the cycle's time without a rest, and its levers are runs of their own; `place --write` writes a config
/// the machine takes; `order` says that a cycle of one job has nothing to order; `design` writes three configs that keep
/// the task, and exits 1 with the reasons where nothing does it.
#[test]
fn the_design_commands_answer_and_write_configs() {
    let entry = one_belt_axis();
    let id = entry.id;
    let rows = |out: &Output| -> Vec<Vec<String>> {
        text(&out.stdout).lines().skip(1).map(|l| l.split(',').map(String::from).collect()).collect()
    };
    let out = cli(&["why", id]);
    assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
    let found = rows(&out);
    let shares: f64 = found.iter().filter(|r| r[0] == "share").map(|r| r[6].parse::<f64>().unwrap()).sum();
    let base: f64 = found.iter().find(|r| r[0] == "base").unwrap()[7].parse().unwrap();
    assert!((shares - base).abs() < 2e-3 * base, "{shares} s of {base} s");
    assert!(found.iter().filter(|r| r[0] == "lever").count() >= 3);
    refused(&["order", id], "1");

    let placed = scratch(entry, "placed.toml");
    let out = cli(&["place", id, "--goal", "energy", "--write", &placed]);
    assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
    assert_eq!(rows(&out).iter().filter(|r| r.last().unwrap() == "true").count(), 1);
    assert_judged(&cli(&["verdicts", id, "--config", &placed]));
    refused(&["place", id, "--goal", "beauty"], "beauty");

    let task = |rate: f64| {
        let path = scratch(entry, &format!("task-{rate}.toml"));
        let text = format!(
            "pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\ndwell_s = 0.05\npayload_kg = 5.0\n\
             rate_per_min = {rate:?}\nmount = \"free\"\n"
        );
        std::fs::write(&path, text).unwrap();
        path
    };
    let prefix = scratch(entry, "designed");
    let of = |task: &str| {
        cli(&["design", task, "--machines", id, "--quick", "--sets", "60", "--series", "1FK2104", "--write", &prefix])
    };
    let out = of(&task(40.0));
    assert_eq!(out.status.code(), Some(0), "{}", text(&out.stderr));
    for name in ["cheapest", "fastest", "economical"] {
        let judged = cli(&["verdicts", id, "--config", &format!("{prefix}-{name}.toml")]);
        assert_eq!(judged.status.code(), Some(0), "{name}: {}", text(&judged.stdout));
    }
    // 60 cm there and back in 0.1 s.
    let out = of(&task(600.0));
    assert_eq!(out.status.code(), Some(1), "{}", text(&out.stderr));
    assert!(!text(&out.stderr).is_empty());
}

/// What the tool can do is told as a table and in words, in both languages, and a pose with too few values is refused.
#[test]
fn capability_is_a_table_and_words() {
    let id = MACHINES[0].id;
    let out = cli(&["capability", id, "--lang", "de"]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let table = text(&out.stdout);
    let rows: Vec<Vec<&str>> = table.lines().map(|l| l.split(',').collect()).collect();
    assert_eq!(rows[0].join(","), "quantity,unit,x,y,z,least,most");
    assert_eq!(rows[1..].iter().map(|r| r[0]).collect::<Vec<_>>(), ["velocity", "acceleration", "force", "stiffness"]);
    assert!(rows.iter().all(|r| r.len() == 7));
    // 98.96 over 80.55 m/s^2 is 1.23, in German with a comma.
    assert!(text(&out.stderr).contains("1,2-mal"), "{}", text(&out.stderr));
    assert_eq!(cli(&["capability", id, "--pose", "0.1"]).status.code(), Some(2));
}

/// An arm of a URDF file as a machine file that the simulator runs.
#[test]
fn a_urdf_file_becomes_a_machine_file() {
    let at = |end: &str| std::env::temp_dir().join(format!("sim-cli-arm-{}.{end}", std::process::id()));
    let (urdf, file) = (at("urdf"), at("toml"));
    let arm = r#"<robot name="one"><link name="base"/><link name="tool"><inertial><origin xyz="0.2 0 0"/>
        <mass value="3"/><inertia ixx="0.01" iyy="0.04" izz="0.04" ixy="0" ixz="0" iyz="0"/></inertial></link>
        <joint name="turn" type="revolute"><parent link="base"/><child link="tool"/><axis xyz="0 0 1"/>
        <limit lower="-2" upper="2" effort="50" velocity="3"/></joint></robot>"#;
    std::fs::write(&urdf, arm).unwrap();
    let made = cli(&["urdf", urdf.to_str().unwrap(), "--out", file.to_str().unwrap()]);
    assert!(made.status.success(), "{}", text(&made.stderr));
    let run = cli(&["modes", "--machine-file", file.to_str().unwrap(), "--points", "2"]);
    [&file, &urdf].iter().for_each(|f| std::fs::remove_file(f).unwrap());
    assert!(run.status.success(), "{}", text(&run.stderr));
    assert_eq!(cli(&["urdf"]).status.code(), Some(2));
}

/// The example line: worked out quickly and in full, its rows and its sentences; the sizing's line opens again.
#[test]
fn a_line_is_worked_out_and_sized() {
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/line.toml");
    let out = cli(&["line", file, "--time", "120", "--repeats", "2", "--full", "0.5", "--lang", "de"]);
    let (rows, said) = (String::from_utf8(out.stdout).unwrap(), String::from_utf8(out.stderr).unwrap());
    assert!(out.status.success(), "{said}");
    assert!(
        rows.starts_with("way,kind,name,parts,lost,picked,picks_per_min,busy,pass_s,down,blocked,starved,oee\n"),
        "{rows}"
    );
    assert_eq!(rows.lines().filter(|l| l.starts_with("quick,machine,")).count(), 2, "{rows}");
    assert_eq!(rows.lines().filter(|l| l.starts_with("full,")).count(), 3, "{rows}");
    assert!(said.contains("wurde kein Teil verpasst") && said.contains("Kleinster Abstand"), "{said}");
    assert_eq!(cli(&["line", file, "--time", "0"]).status.code(), Some(2));
    assert_eq!(cli(&["line", "nowhere.toml"]).status.code(), Some(2));
}

/// A drawing runs where `--frame` puts it, and what the reader leaves out is said: contours, a frame a program only names.
#[test]
fn a_drawing_runs_in_its_frame() {
    let upright =
        |e: &&&sim_core::MachineEntry| (e.build)(&e.config()).unwrap().axes().iter().map(|a| a.id).eq(["x", "y", "z"]);
    let id = MACHINES.iter().find(upright).unwrap().id;
    let plate = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/plate.dxf");
    let run = |extra: &[&str]| cli(&[&["analyze", id, "--path", plate], extra].concat());
    let placed = run(&["--frame", "0,0,-0.85", "--set", "program.dxf_speed_m_s=0.2"]);
    let said = String::from_utf8_lossy(&placed.stderr).into_owned();
    assert!(placed.status.success() && said.contains("Contours in the drawing: 2"), "{said}");
    assert!(!run(&["--frame", "9,0,-0.85"]).status.success());
    let bad = run(&["--frame", "0,0"]);
    assert!(!bad.status.success() && String::from_utf8_lossy(&bad.stderr).contains("--frame 0,0"));
    let program = std::env::temp_dir().join(format!("sim-cli-workpiece-{}.nc", std::process::id()));
    std::fs::write(&program, "G54\nG90 G1 X10 F600\n").unwrap();
    let named = cli(&["analyze", id, "--path", program.to_str().unwrap()]);
    let said = String::from_utf8_lossy(&named.stderr).into_owned();
    std::fs::remove_file(&program).unwrap();
    assert!(named.status.success() && said.contains("G54 (1)"), "{said}");
}

/// `project`: a folder made, two variants put in, one chosen, checked (exit code 1 where none meets it all) and its offer
/// written; a value on top of a part's own is refused.
#[test]
fn a_project_goes_from_the_folder_to_the_offer() {
    let dir = std::env::temp_dir().join(format!("sim-cli-project-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let (folder, id) = (dir.to_string_lossy().into_owned(), MACHINES[1].id);
    let fine = |args: &[&str]| {
        let out = cli(args);
        assert!(out.status.success(), "{args:?}: {}", text(&out.stderr));
        text(&out.stdout)
    };
    fine(&["project", "new", &folder, "--name", "Cell"]);
    fine(&["project", "add", &folder, id, "--name", "Light, small"]);
    fine(&["project", "add", &folder, id, "--name", "B", "--motor", "1FK2104-5AK", "--set", "mass.payload_kg=3.5"]);
    let part = ["--motor", "1FK2104-5AK", "--set", "motor.rotor_inertia_kgm2=0.1"];
    let refused = cli(&[&["project", "add", &folder, id, "--name", "C"][..], &part].concat());
    assert!(refused.status.code() == Some(2) && text(&refused.stderr).contains("rotor_inertia"));
    let file = dir.join("project.toml");
    let asked = "\n[[requirement]]\nname = \"Load\"\nof = \"mass.payload_kg\"\nmin = 3.4\n";
    std::fs::write(&file, std::fs::read_to_string(&file).unwrap() + asked).unwrap();
    let out = cli(&["project", "check", &folder]);
    let table = text(&out.stdout);
    let lines: Vec<&str> = table.lines().collect();
    assert_eq!(lines[0], "variant,status,machine,result,failing_checks,Load,Load ok");
    assert!(lines[1].starts_with("\"Light, small\",proposed,") && lines[1].ends_with(",FAIL"), "{table}");
    assert!(lines[2].starts_with("B,proposed,") && lines[2].ends_with(",3.500,ok"), "{table}");
    assert_eq!(out.status.success(), lines[2].contains(",ok,"), "{table}");
    let none = cli(&["project", "offer", &folder, "--out", &dir.join("o.html").to_string_lossy()]);
    assert_eq!(none.status.code(), Some(2), "no variant is chosen");
    fine(&["project", "status", &folder, "B", "chosen"]);
    let history = fine(&["project", "history", &folder]);
    assert!(history.contains(r#"input,"Light, small",B,"#) && history.contains(",3.5,,"), "{history}");
    assert_eq!(history.lines().filter(|l| l.starts_with("change,")).count(), 3);
    let reversed = fine(&["project", "history", &folder, "B"]);
    assert!(reversed.contains(",mass.payload_kg,3.5,"));
    assert_eq!(cli(&["project", "history", &folder, "unknown"]).status.code(), Some(2));
    cli(&["project", "offer", &folder, "--out", &dir.join("o.html").to_string_lossy(), "--lang", "de"]);
    let offer = std::fs::read_to_string(dir.join("o.html")).unwrap();
    assert!(offer.contains("Angebot") && offer.contains("1FK2104-5AK") && offer.contains("unvollständig"));
    std::fs::remove_dir_all(&dir).ok();
}

/// `cad` writes the machine's bodies at the pose asked for: the belt axis's carriage, drawn at x + 0.15 m, moves with it.
#[test]
fn cad_writes_the_bodies_where_the_pose_has_them() {
    let id = MACHINES[1].id;
    let file = std::env::temp_dir().join(format!("sim-cli-cad-{}.step", std::process::id()));
    let path = file.to_string_lossy().into_owned();
    let at = |pose: &str| {
        let out = cli(&["cad", id, "--out", &path, "--pose", pose]);
        assert!(out.status.success(), "{}", text(&out.stderr));
        std::fs::read_to_string(&file).unwrap()
    };
    let (here, there) = (at("0.1"), at("0.2"));
    let _ = std::fs::remove_file(&file);
    let _ = std::fs::remove_file(format!("{}.source.toml", file.display()));
    assert!(here.starts_with("ISO-10303-21;") && here.contains("not a manufacturing drawing"));
    let place = |s: &str, x: &str| s.lines().any(|l| l.contains(&format!("CARTESIAN_POINT('',({x},")));
    assert!(place(&here, "250.") && !place(&here, "350.") && place(&there, "350."));
    assert_eq!(cli(&["cad", id, "--out", "a.dwg"]).status.code(), Some(2));
    assert_eq!(cli(&["cad", id, "--out", &path, "--pose", "0.1,0.2"]).status.code(), Some(2));
}

/// `linearise` writes a MATLAB script or a Python module by the ending, says which friction it holds, and refuses a pose the
/// machine cannot stand at.
#[test]
fn linearise_writes_the_mechanics_for_matlab_and_python() {
    let id = MACHINES[1].id;
    let file = std::env::temp_dir().join(format!("sim-cli-linear-{}.py", std::process::id()));
    let printed = cli(&["linearise", id, "--pose", "0.3"]);
    assert!(printed.status.success(), "{}", text(&printed.stderr));
    let script = text(&printed.stdout);
    assert!(script.contains("[0.3]") && script.contains("Friction: none") && script.contains("sys = ss(A, B, C, D"));
    let path = file.to_string_lossy().into_owned();
    let out = cli(&["linearise", id, "--friction", "stuck", "--out", &path]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let module = std::fs::read_to_string(&file).unwrap();
    let _ = std::fs::remove_file(&file);
    let _ = std::fs::remove_file(format!("{}.source.toml", file.display()));
    assert!(module.contains("Friction: stuck") && module.contains("A = np.array(["));
    for wrong in [["--pose", "7"], ["--friction", "wet"], ["--out", "model.xls"]] {
        assert_eq!(cli(&["linearise", id, wrong[0], wrong[1]]).status.code(), Some(2), "{wrong:?}");
    }
}

/// `aas` writes a package with the shell and the FMU: the nameplate the user's words, the parts the config's, the FMU
/// signed with the licence of the file. `tools/aas/check_shell.py` holds the same file to the IDTA's own templates.
#[test]
fn aas_writes_a_shell_with_the_users_words_and_the_fmu() {
    let dir = std::env::temp_dir().join(format!("sim-cli-aas-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (dll, path) = (dir.join("sim_fmi.dll"), dir.join("m.aasx"));
    std::fs::write(&dll, b"MZ").unwrap();
    let shell = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/shell.toml");
    let (id, path_text) = (MACHINES[1].id, path.to_str().unwrap());
    let args =
        ["aas", id, "--motor", "1FK2104-5AK", "--shell", shell, "--binary", dll.to_str().unwrap(), "--out", path_text];
    let out = cli(&args);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let files = unzip(&std::fs::read(&path).unwrap());
    let file = |name: &str| &files.iter().find(|(n, _)| n == name).unwrap_or_else(|| panic!("{name}")).1;
    assert!(text(file("aasx/_rels/aasx-origin.rels")).contains("Target=\"/aasx/machine.aas.json\""));
    let json = text(file("aasx/machine.aas.json"));
    for said in
        ["Example Machines Ltd", "1FK2104-5AK", "https://example.com/machines/feeding-axis/asset", "\"OneDown\""]
    {
        assert!(json.contains(said), "{said}");
    }
    let fmu = unzip(file("aasx/files/machine.fmu"));
    let model = text(&fmu.iter().find(|(n, _)| n == "modelDescription.xml").unwrap().1);
    assert!(model.contains(r#" author="Simulation group" version="1.0" license="For the buyer of the machine only""#));
    assert!(model.contains(r#"generationDateAndTime="20"#));
    // Without a part named there is no list of parts.
    let out = cli(&["aas", id, "--shell", shell, "--binary", dll.to_str().unwrap(), "--out", path_text]);
    assert!(out.status.success(), "{}", text(&out.stderr));
    let files = unzip(&std::fs::read(&path).unwrap());
    let json = text(&files.iter().find(|(n, _)| n == "aasx/machine.aas.json").unwrap().1);
    assert!(json.contains("TechnicalData") && !json.contains("HierarchicalStructures"));
    let bad = dir.join("bad.toml");
    std::fs::write(&bad, "[shell]\nid = \"x\"\n").unwrap();
    let out =
        cli(&["aas", id, "--shell", bad.to_str().unwrap(), "--binary", dll.to_str().unwrap(), "--out", path_text]);
    assert!(!out.status.success() && text(&out.stderr).contains("shell.manufacturer"));
    let _ = std::fs::remove_dir_all(&dir);
}

/// What is asked for on the way to the built machine: a distance from the stopping time, the cabinet, tables to measure
/// with, a match of a machine heavier than its config, and a machine from a CAD file that the command line then runs.
#[test]
fn the_commissioning_commands_do_their_work() {
    let folder = std::env::temp_dir().join(format!("sim-cli-practice-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let file = |name: &str| folder.join(name).display().to_string();
    // One motor and a carriage to weigh.
    let first = MACHINES
        .iter()
        .find(|m| {
            let cfg = m.config();
            cfg.f64("mass.carriage_kg").is_ok() && cfg.f64s("start.pose").is_ok_and(|p| p.len() == 1)
        })
        .unwrap()
        .id;
    let safety =
        cli(&["safety", first, "--points", "2", "--set", "safety.distance_m=0.001", "--report", &file("s.pdf")]);
    // Mounted a millimetre away: too near, so the check fails.
    assert_judged(&safety);
    assert!(text(&safety.stdout).contains("FAIL"), "{}", text(&safety.stdout));
    assert!(std::fs::read(file("s.pdf")).unwrap().starts_with(b"%PDF"));
    let exact = ["--set", "tolerances.zero_m=0.0003", "--poses", "2", "--samples", "200", "--lang", "de"];
    let built = cli(&[&["tolerances", first], &exact[..], &["--report", &file("t.pdf")]].concat());
    assert_judged(&built);
    let rows = text(&built.stdout);
    assert!(rows.lines().any(|l| l.starts_with("tolerance_95,workspace,")), "{rows}");
    assert!(std::fs::read(file("t.pdf")).unwrap().starts_with(b"%PDF"));
    assert_eq!(cli(&["tolerances", first, "--samples", "5"]).status.code(), Some(2));
    let electrics = cli(&["electrics", first]);
    assert_judged(&electrics);
    assert!(text(&electrics.stdout).lines().any(|l| l.starts_with("fuse,")), "{}", text(&electrics.stdout));
    let networks = cli(&["networks", first]);
    assert_judged(&networks);
    assert!(text(&networks.stdout).lines().any(|l| l.starts_with("link_lowest,dip,")), "{}", text(&networks.stdout));
    // The bands: the last two columns, around the value.
    let few = ["--bands", "--samples", "2"];
    for command in [&["electrics", first][..], &["accuracy", first, "--points", "2", "--repeats", "2"]] {
        let banded = cli(&[command, &few].concat());
        assert_judged(&banded);
        let out = text(&banded.stdout);
        assert!(out.starts_with("quantity,of,value,standard_error,unit,limit,result,low,high"), "{out}");
        let row: Vec<&str> = out.lines().nth(1).unwrap().split(',').collect();
        let number = |i: usize| row[i].parse::<f64>().unwrap();
        assert!(number(7) <= number(2) && number(2) <= number(8), "{out}");
    }
    assert_eq!(cli(&["electrics", first, "--samples", "2"]).status.code(), Some(2));
    let stop = cli(&["stop", first, "--category", "1", "--points", "2", "--worst"]);
    assert_judged(&stop);
    assert!(text(&stop.stdout).contains("stopping_time,worst-case,"), "{}", text(&stop.stdout));
    // The default chain reaches PL d: enough for S2 F2 P1, not for P2 (PL e).
    assert_eq!(cli(&["performance", first]).status.code(), Some(0));
    let short = cli(&["performance", first, "--set", "stop_function.avoidance=\"P2\""]);
    assert_eq!(short.status.code(), Some(1), "{}", text(&short.stdout));
    let poses = cli(&["calibrate", first, "--plan", "7"]);
    assert_eq!(text(&poses.stdout).lines().count(), 8, "{}", text(&poses.stderr));

    let plan = cli(&["measure", first, "--plan", &file("runs")]);
    assert!(plan.status.success(), "{}", text(&plan.stderr));
    // A copy of the shorter run cannot serve as its own check.
    let (way, trace, new) = (file("runs/check-tool.csv"), file("check.csv"), file("new.toml"));
    // Driven empty, as the instructions say.
    let heavier = ["--set", "mass.carriage_kg=5", "--set", "effects.payload=false"];
    let ran = cli(&[&["run", first], &heavier[..], &["--trajectory", &way, "--out", &trace]].concat());
    assert!(ran.status.success(), "{}", text(&ran.stderr));
    let reused = cli(&["measure", first, "--trace", &trace, "--check", &trace, "--write", &new]);
    assert_eq!(reused.status.code(), Some(2));
    assert!(!std::path::Path::new(&new).exists());
    let fit = file("training.csv");
    let training = file("runs/fit-tool.csv");
    let ran = cli(&[&["run", first], &heavier[..], &["--trajectory", &training, "--out", &fit]].concat());
    assert!(ran.status.success(), "{}", text(&ran.stderr));
    let matched = cli(&["measure", first, "--trace", &fit, "--check", &trace, "--write", &new]);
    assert_judged(&matched);
    let config = sim_core::Config::parse(&std::fs::read_to_string(&new).unwrap()).unwrap();
    assert!((config.f64("mass.carriage_kg").unwrap() - 5.0).abs() < 0.05, "{}", text(&matched.stdout));

    let step = concat!(env!("CARGO_MANIFEST_DIR"), "/../sim-components/tests/step/block.step");
    let faces = cli(&["from-cad", step, "--faces"]);
    let faces = text(&faces.stdout);
    let bore: Vec<&str> = faces.lines().find(|l| l.contains(",turns,")).unwrap().rsplitn(7, ',').collect();
    let (axis, origin) = ([bore[2], bore[1], bore[0]].join(", "), [bore[5], bore[4], bore[3]].join(", "));
    let name = faces.lines().nth(1).unwrap().split('"').nth(1).unwrap();
    let selection = format!(
        "up = \"z\"\n[[joint]]\nname = \"arm\"\nmoves = \"turns\"\norigin_m = [{origin}]\naxis = [{axis}]\nmin_rad = -1.0\n\
         max_rad = 1.0\n[[part]]\nsolid = 0\nname = \"{name}\"\nlink = 1\ndensity_kgm3 = 7850.0\n"
    );
    std::fs::write(file("plan.toml"), selection).unwrap();
    let made = cli(&["from-cad", step, "--plan", &file("plan.toml"), "--out", &file("mine.toml")]);
    assert!(made.status.success(), "{}", text(&made.stderr));
    let ran = cli(&["run", "--machine-file", &file("mine.toml"), "--time", "0.1"]);
    assert!(ran.status.success(), "{}", text(&ran.stderr));
    std::fs::remove_dir_all(folder).unwrap();
}

/// A machine of one motor and a carriage.
fn one_motor() -> &'static sim_core::MachineEntry {
    let one = |m: &&&sim_core::MachineEntry| {
        let cfg = m.config();
        cfg.f64("mass.carriage_kg").is_ok() && cfg.f64s("start.pose").is_ok_and(|p| p.len() == 1)
    };
    MACHINES.iter().find(one).unwrap()
}

#[test]
fn bundle_project_and_report_all_missing_inputs() {
    let dir = own_folder("project-replay");
    let file = |s: &str| dir.join(s).display().to_string();
    std::fs::write(file("partial.toml"), "format_version = 1\n").unwrap();
    let result = cli(&["inventory", one_motor().id, "--config", &file("partial.toml"), "--missing"]);
    assert_eq!(result.status.code(), Some(1), "{}", text(&result.stderr));
    for name in ["sim.dt_s", "sim.substeps", "start.pose"] {
        assert!(text(&result.stdout).contains(name));
    }
    let project = file("project");
    std::fs::create_dir(&project).unwrap();
    // Portable projects keep their inputs inside the supplied directory.
    std::fs::write(file("project/axis.toml"), one_motor().default_config).unwrap();
    std::fs::write(
        file("project/project.toml"),
        format!("[project]\nname='test'\n[[variant]]\nname='A'\nmachine='{}'\nconfig='axis.toml'\n", one_motor().id),
    )
    .unwrap();
    let made = cli(&["bundle", &file("archive"), "project", "history", &project]);
    assert!(made.status.success(), "{}", text(&made.stderr));
    let again = cli(&["rerun", &file("archive")]);
    assert!(again.status.success(), "{}{}", text(&again.stderr), text(&again.stdout));
    std::fs::write(file("archive/files/extra.csv"), "changed").unwrap();
    assert_eq!(cli(&["rerun", &file("archive")]).status.code(), Some(2));
    std::fs::remove_dir_all(dir).unwrap();
}

fn own_folder(name: &str) -> std::path::PathBuf {
    let folder = std::env::temp_dir().join(format!("sim-cli-{name}-{}", std::process::id()));
    std::fs::remove_dir_all(&folder).ok();
    std::fs::create_dir_all(&folder).unwrap();
    folder
}

/// A result says what it was made with; a bundle of it, as a zip and as a folder, gives the same figures again; one
/// figure changed in it is found; and a bundle that reaches out of itself is refused.
#[test]
fn trace_errors_follow_the_command_and_every_emitted_channel() {
    let path = own_folder("trace-error").join("errors.csv");
    let dest = path.to_str().unwrap();
    let args = ["run", one_motor().id, "--cycle", "--time", "0.012", "--every", "2", "--disable-at", "0.007"];
    let result = cli(&[&args[..], &["--errors", dest]].concat());
    assert!(result.status.success(), "{}", text(&result.stderr));
    assert_eq!(cli(&args).stdout, result.stdout);
    let csv = std::fs::read_to_string(path).unwrap();
    let output = text(&result.stdout);
    let mut rows = csv.lines().skip(1);
    for line in output.lines().skip(1) {
        let t = line.split(',').next().unwrap().parse::<f64>().unwrap();
        for (i, column) in line.split(',').enumerate() {
            let row = rows.next().unwrap();
            let fields: Vec<_> = row.split(',').collect();
            let val = fields[3].parse::<f64>().unwrap();
            // The trace prints nine decimals in scientific notation.
            assert!((fields[0].parse::<f64>().unwrap() - t).abs() <= 1e-9);
            assert!((val - column.parse::<f64>().unwrap()).abs() <= 1e-9 * val.abs());
            assert!(fields[4].parse::<f64>().unwrap() >= 0.);
            assert_eq!(fields[6], "not_evaluated");
            // The base clock is identical, so time has exactly zero dispersion.
            if i == 0 {
                assert_eq!(fields[1], "time");
                assert_eq!(fields[4], "0");
                assert_eq!(fields[5], "unchanged");
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn bundle_does_not_overwrite_explicit_results_with_stdout() {
    let path = own_folder("bundle-overlap").join("case");
    let dest = path.to_str().unwrap();
    let made = cli(&["bundle", dest, "run", one_motor().id, "--time", "0.001", "--out", "output.csv"]);
    assert!(made.status.success(), "{}", text(&made.stderr));
    assert!(std::fs::read_to_string(path.join("results/2-output.csv")).unwrap().contains("time[s]"));
    assert!(cli(&["rerun", dest]).status.success());
}

#[test]
fn a_bundle_runs_again_and_a_changed_figure_is_found() {
    let folder = own_folder("bundle");
    let file = |name: &str| folder.join(name).display().to_string();
    let entry = one_motor();
    std::fs::write(file("mine.toml"), entry.default_config).unwrap();
    let load = "mass.payload_kg=1.5";
    let own = file("mine.toml");
    let told = ["parameters", entry.id, "--family", "s120", "--config", &own, "--set", load, "--out", &file("v.csv")];
    assert_eq!(cli(&told).status.code(), Some(0));
    let side: toml::Table = std::fs::read_to_string(file("v.csv.source.toml")).unwrap().parse().unwrap();
    assert_eq!(side["version"].as_str(), Some(env!("CARGO_PKG_VERSION")));
    assert_eq!(side["config_sha256"].as_str().map(str::len), Some(64));
    assert!(!side["assumed"].as_array().unwrap().is_empty());

    for out in ["b.zip", "b"] {
        let made = cli(&[&["bundle", &file(out)], &told[..]].concat());
        assert_eq!(made.status.code(), Some(0), "{}", text(&made.stderr));
        let again = cli(&["rerun", &file(out)]);
        assert_eq!(again.status.code(), Some(0), "{}{}", text(&again.stdout), text(&again.stderr));
        assert!(text(&again.stdout).contains("v.csv,same,0,"), "{}", text(&again.stdout));
    }
    let kept: toml::Table = std::fs::read_to_string(folder.join("b/bundle.toml")).unwrap().parse().unwrap();
    assert_eq!(kept["config_sha256"], side["config_sha256"]);
    assert!(folder.join("b/config.toml").is_file() && folder.join("b/files/mine.toml").is_file());

    let result = folder.join("b/results/v.csv");
    let was = std::fs::read_to_string(&result).unwrap();
    let place = was.find(",0.").unwrap() + 3;
    let other = if was.as_bytes()[place] == b'9' { "8" } else { "9" };
    std::fs::write(&result, format!("{}{other}{}", &was[..place], &was[place + 1..])).unwrap();
    let again = cli(&["rerun", &file("b")]);
    assert_eq!(again.status.code(), Some(1));
    assert!(text(&again.stdout).contains("v.csv,different,1,"), "{}", text(&again.stdout));

    let mut table = kept.clone();
    let words = table["command"].as_array_mut().unwrap();
    *words.last_mut().unwrap() = "../../out.csv".into();
    std::fs::write(folder.join("b/bundle.toml"), table.to_string()).unwrap();
    assert_eq!(cli(&["rerun", &file("b")]).status.code(), Some(2));
    // A folder with something in it is not written over.
    assert_eq!(cli(&[&["bundle", &file("b")], &told[..]].concat()).status.code(), Some(2));
    std::fs::remove_dir_all(folder).unwrap();
}

/// The machine whose links come from a URDF file, and its config with that file named.
fn with_file(name: &str) -> (&'static sim_core::MachineEntry, String) {
    let entry = MACHINES.iter().find(|m| m.config().get("arm.urdf_file").is_ok()).unwrap();
    let named = |l: &str| if l.starts_with("urdf_file = ") { format!("urdf_file = {name}") } else { l.into() };
    (entry, entry.default_config.lines().map(named).collect::<Vec<String>>().join("\n"))
}

/// A six-axis arm's URDF, found without naming the machine it belongs to.
fn a_urdf() -> std::path::PathBuf {
    let crates = std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/..")).unwrap();
    crates.map(|c| c.unwrap().path().join("urdf/six-axis.urdf")).find(|f| f.is_file()).unwrap()
}

/// Held to a folder, the program opens nothing outside it, whatever word, quoting, file or extension the name comes in
/// by; a file inside is read. `host.invalid` is no computer (RFC 2606), and the name alone is refused.
#[test]
fn a_confined_run_opens_nothing_outside_its_folder() {
    let folder = own_folder("confined");
    let inside = folder.join("place/files");
    std::fs::create_dir_all(&inside).unwrap();
    let (entry, own) = with_file("'own.urdf'");
    for file in [folder.join("secret.urdf"), inside.join("own.urdf")] {
        std::fs::copy(a_urdf(), file).unwrap();
    }
    std::fs::write(inside.join("own.toml"), own).unwrap();
    std::fs::write(inside.join("other.cfg"), with_file("'../../secret.urdf'").1).unwrap();
    let run = |words: &[&str]| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_sim-cli"));
        command.args(words).current_dir(&inside).env("KINEMATICS_SIM_CONFINED", folder.join("place"));
        let done = command.output().unwrap();
        (done.status.code(), text(&done.stderr))
    };
    let (code, said) =
        run(&["parameters", entry.id, "--family", "s120", "--config", "own.toml", "--out", "../results.csv"]);
    assert_eq!(code, Some(0), "{said}");
    let full = folder.join("secret.urdf").display().to_string().replace('\\', "/");
    let set = |value: String| ["parameters", entry.id, "--family", "s120", "--set", &value].map(String::from);
    let mut ways: Vec<Vec<String>> = ["'../../secret.urdf'", "'//host.invalid/share/x'", r"'\\host.invalid\share\x'"]
        .iter()
        .flat_map(|name| [format!("arm.urdf_file={name}"), format!("arm.urdf_file\t=\t{name}")])
        .chain([format!("arm.urdf_file='{full}'"), format!("arm.urdf_file='''\n{full}'''")])
        .map(|value| set(value).to_vec())
        .collect();
    ways.extend(
        [
            &["parameters", entry.id, "--family", "s120", "--config", "other.cfg"][..],
            &["parameters", entry.id, "--family", "s120", "--config", "../../secret.toml"],
            &["parameters", entry.id, "--family", "s120", "--config", "own.toml", "--out", "../../out.csv"],
            &[
                "parameters",
                entry.id,
                "--family",
                "s120",
                "--config",
                "own.toml",
                "--catalog-extra",
                "//host.invalid/share",
            ],
            &["urdf", &full],
            &["verdicts", "--machine-file", "../../secret.urdf"],
            &["check-dataset", "../.."],
        ]
        .map(|words| words.iter().map(|w| w.to_string()).collect()),
    );
    for words in &ways {
        let (code, said) = run(&words.iter().map(String::as_str).collect::<Vec<_>>());
        // The dataset's check says of every file it cannot open that it is missing.
        let refused = said.contains("leads out of the folder") || words[0] == "check-dataset";
        assert!(code != Some(0) && refused, "{words:?}: {code:?} {said}");
    }
    assert!(!folder.join("out.csv").exists());
    std::fs::remove_dir_all(folder).unwrap();
}

/// A bundle with a file named in its config is made, says which files it took and gives the same again. One made by
/// someone else that names, in whatever way, a file outside itself is refused, and so is one whose files cannot be read.
#[test]
fn a_bundle_from_someone_else_stays_in_itself() {
    let folder = own_folder("foreign");
    let (entry, own) = with_file("'own.urdf'");
    std::fs::copy(a_urdf(), folder.join("own.urdf")).unwrap();
    std::fs::write(folder.join("own.toml"), own).unwrap();
    let path = |name: &str| folder.join(name).display().to_string();
    let made =
        cli(&["bundle", &path("good"), "parameters", entry.id, "--family", "s120", "--config", &path("own.toml")]);
    assert_eq!(made.status.code(), Some(0), "{}", text(&made.stderr));
    assert!(text(&made.stderr).lines().any(|l| l.contains("own.urdf")), "{}", text(&made.stderr));
    let again = cli(&["rerun", &path("good")]);
    assert_eq!(again.status.code(), Some(0), "{}{}", text(&again.stdout), text(&again.stderr));
    assert!(text(&again.stdout).contains("output.csv,same,0,"), "{}", text(&again.stdout));

    let mut n = 0;
    let mut refused = |command: &[&str], file: &str, content: &str| {
        n += 1;
        let bundle = folder.join(format!("bad{n}"));
        std::fs::create_dir_all(bundle.join("files")).unwrap();
        std::fs::write(bundle.join("files").join(file), content).unwrap();
        std::fs::write(bundle.join("bundle.toml"), format!("command = {command:?}\nexit_code = 0\n")).unwrap();
        let done = cli(&["rerun", &bundle.display().to_string()]);
        assert_eq!(done.status.code(), Some(2), "{command:?} {file}: {}", text(&done.stdout));
        text(&done.stderr)
    };
    let set = |value| ["parameters", entry.id, "--family", "s120", "--set", value];
    for value in [
        "arm.urdf_file='C:/x'",
        "arm.urdf_file='../../x'",
        "arm={urdf_file='../../x'}",
        "arm.urdf_file\t=\t'../../x'",
        "arm.urdf_file='''\n../../x'''",
        r"arm.urdf_file='\\host.invalid\share\x'",
    ] {
        refused(&set(value), "a.csv", "");
    }
    let plain = ["parameters", entry.id, "--family", "s120"];
    assert!(refused(&plain, "a.json", "{ \"urdf_file\": \"../x\"").contains("files/a.json"));
    assert!(refused(&plain, "a.toml", "urdf_file = '../x").contains("files/a.toml"));
    let nested = r#"set = ["arm.urdf_file='../../x'"]"#;
    assert!(refused(&["design", "task.toml"], "task.toml", nested).contains("files/task.toml: ../../x"));
    let hidden = with_file("'../../x'").1;
    assert!(
        refused(&["parameters", entry.id, "--family", "s120", "--config", "a.cfg"], "a.cfg", &hidden)
            .contains("leads out")
    );
    std::fs::remove_dir_all(folder).unwrap();
}

/// An older config runs and its changes are said; `upgrade` writes it with its comments; a newer one is refused.
#[test]
fn an_older_file_runs_and_is_upgraded_and_a_newer_one_is_refused() {
    let folder = own_folder("upgrade");
    let file = |name: &str| folder.join(name).display().to_string();
    let entry = one_motor();
    let old = entry.default_config.replace("format_version = 1", "format_version = 0 # mine");
    std::fs::write(file("old.toml"), &old).unwrap();
    let ran = cli(&["verdicts", entry.id, "--config", &file("old.toml")]);
    assert_judged(&ran);
    assert!(text(&ran.stderr).contains("0 -> 1"), "{}", text(&ran.stderr));
    assert_eq!(ran.stdout, cli(&["verdicts", entry.id]).stdout);

    let upgraded = cli(&["upgrade", &file("old.toml"), "--out", &file("new.toml")]);
    assert_eq!(upgraded.status.code(), Some(0), "{}", text(&upgraded.stderr));
    let new = std::fs::read_to_string(file("new.toml")).unwrap();
    assert!(
        new.contains("format_version = 1") && new.matches('#').count() >= entry.default_config.matches('#').count()
    );
    assert_eq!(std::fs::read_to_string(file("old.toml")).unwrap(), old);
    let quiet = cli(&["verdicts", entry.id, "--config", &file("new.toml")]);
    assert!(!text(&quiet.stderr).contains("->"), "{}", text(&quiet.stderr));

    std::fs::write(file("next.toml"), entry.default_config.replace("format_version = 1", "format_version = 99"))
        .unwrap();
    for command in [&["verdicts", entry.id, "--config"][..], &["upgrade"]] {
        let refused = cli(&[command, &[&file("next.toml")]].concat());
        assert_eq!(refused.status.code(), Some(2));
        assert!(text(&refused.stderr).contains("99"), "{}", text(&refused.stderr));
    }
    std::fs::remove_dir_all(folder).unwrap();
}

/// All loops together, the buckling of a slender rod under the machine's force, and full physics. The rod by hand, on
/// buckling curve c (alpha 0.49, plateau 0.2) as a solid round is: relative slenderness l = 400 per metre (length over the
/// radius of gyration, 2.5 mm) x sqrt(355 / 210000) / pi = 5.2349 at 1 m and 10.470 at 2 m; phi = (1 + 0.49 (l - 0.2) + l^2) / 2
/// and chi = 1 / (phi + sqrt(phi^2 - l^2)) = 0.033381 and 0.0087187: 3.829 times the share at twice the length (4 by Euler,
/// without the curve's crookedness).
#[test]
fn loops_strength_and_full_physics_are_judged() {
    let entry = one_motor();
    let loops = cli(&["coupled-margins", entry.id]);
    assert_judged(&loops);
    assert!(text(&loops.stdout).lines().any(|l| l.starts_with("mimo_disk_margin,")), "{}", text(&loops.stdout));

    let sim = sim_components::Sim::new(entry, &entry.config()).unwrap();
    let force = sim.signal_infos().iter().find(|s| s.unit == "N").unwrap().id.clone();
    let rod = |length: f64| {
        format!(
            "strength.strut=[{{id=\"rod\",force=\"{force}\",length_m={length:?},round_mm=[10.0,0.0],\
             material=\"steel\",yield_strength_pa=355e6,safety_factor=1.0}}]"
        )
    };
    let judged = |length| {
        let out = cli(&["strength", entry.id, "--set", &rod(length)]);
        assert_judged(&out);
        let table = text(&out.stdout);
        let row = table.lines().find(|l| l.starts_with("strut-buckling,rod,")).unwrap();
        row.split(',').nth(2).unwrap().parse::<f64>().unwrap()
    };
    let times = judged(2.0) / judged(1.0);
    assert!((times / 3.829 - 1.0).abs() < 1e-3, "{times}");
    assert_eq!(cli(&["strength", entry.id]).status.code(), Some(2));

    let full = cli(&["full-physics", entry.id]);
    assert_judged(&full);
    let table = text(&full.stdout);
    assert!(table.starts_with("quantity,") && table.lines().next().unwrap().contains(",before,note"), "{table}");
    assert!(table.lines().any(|l| l.starts_with("full_effect_share,")), "{table}");
}

/// The report takes the same on request, and says what it was made with. `--full-physics` was once read as an option
/// with a value, so that the command refused it.
#[test]
fn a_report_holds_full_physics_and_what_it_was_made_with() {
    let folder = own_folder("report");
    let file = folder.join("r.html").display().to_string();
    let done = cli(&["report", one_motor().id, "--full-physics", "--out", &file]);
    assert!(done.status.code().unwrap() < 2, "{}", text(&done.stderr));
    let page = std::fs::read_to_string(&file).unwrap();
    for part in ["Full physics against the config as it is", env!("CARGO_PKG_VERSION"), "SHA-256"] {
        assert!(page.contains(part), "{part}");
    }
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn channel_contract_checks_every_column_before_opening_output() {
    let dir = std::env::temp_dir().join(format!("sim-channels-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let map = dir.join("signals.toml");
    let file = map.to_string_lossy();
    let id = MACHINES[1].id;
    let run = |flag: &str, every: &str| cli(&["run", id, "--time", "0.003", "--every", every, flag, &file]);
    let first = run("--channels", "16");
    assert!(first.status.success(), "{}", text(&first.stderr));
    let mut contract = std::fs::read_to_string(&map).unwrap().parse::<toml::Table>().unwrap();
    assert_eq!(contract["period_s"].as_float().unwrap(), contract["step_s"].as_float().unwrap() * 16.);
    let header = contract["signal"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .map(|(i, row)| {
            assert_eq!(row["column"].as_integer().unwrap(), i as i64);
            format!("{}[{}]", row["id"].as_str().unwrap(), row["unit"].as_str().unwrap())
        })
        .collect::<Vec<_>>()
        .join(",");
    assert_eq!(text(&first.stdout).lines().next().unwrap(), header);
    let same = run("--expect-channels", "16");
    assert!(same.status.success() && first.stdout == same.stdout);
    assert_eq!(run("--expect-channels", "8").status.code(), Some(2));
    contract.get_mut("signal").unwrap().as_array_mut().unwrap()[1]["unit"] = toml::Value::String("invalid".into());
    std::fs::write(&map, toml::to_string(&contract).unwrap()).unwrap();
    let bad = run("--expect-channels", "16");
    assert!(bad.stdout.is_empty() && bad.status.code() == Some(2) && text(&bad.stderr).contains("signal[1]"));
    std::fs::remove_file(map).unwrap();
    std::fs::remove_dir(dir).unwrap();
}

/// A milling study may come from someone else: the tip's file it names is read beside the study, and a full path, a drive or
/// a share is refused before anything opens it, also where such a file exists.
#[test]
fn a_milling_study_names_no_file_outside_its_folder() {
    let examples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/milling");
    let dir = std::env::temp_dir().join(format!("ks-milling-names-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for name in ["tip-feed.csv", "tip-cross-feed.csv"] {
        std::fs::copy(examples.join(name), dir.join(name)).unwrap();
    }
    let mut study: toml::Table = std::fs::read_to_string(examples.join("slot-7075.toml")).unwrap().parse().unwrap();
    let file = dir.join("study.toml");
    let mut run = |x: &str, y: &str| {
        let tip = study["tip"].as_table_mut().unwrap();
        tip.insert("x".into(), x.into());
        tip.insert("y".into(), y.into());
        std::fs::write(&file, study.to_string()).unwrap();
        cli(&["milling", "--study", file.to_str().unwrap()])
    };
    assert_judged(&run("tip-feed.csv", "tip-cross-feed.csv"));
    let there = dir.join("tip-feed.csv");
    for name in [there.to_str().unwrap(), "/tip-feed.csv", r"\\localhost\none\tip.csv", "//localhost/none/tip.csv"] {
        for out in [run(name, "tip-cross-feed.csv"), run("tip-feed.csv", name)] {
            assert_eq!(out.status.code(), Some(2), "{name}");
            assert!(text(&out.stderr).contains("must be a path relative"), "{name}: {}", text(&out.stderr));
        }
    }
    std::fs::remove_dir_all(dir).unwrap();
}
