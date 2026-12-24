//! Geometric calibration (`sim_components::calibrate`): where the measuring device may stand, what a fit that does not hold
//! leaves alone, and the poses to measure, against hand values. Written for what the mutation run of 24 December 2026 found
//! that no test noticed; more of it in `practice.rs`.

use sim_components::calibrate::{Pose, fit, parse, plan};
use sim_components::rigid::{exp, mul};
use sim_core::{Config, MachineEntry};
use sim_machines::find;

/// The planned poses with what `real` measures of the `k`th at its planned place.
fn measured(entry: &MachineEntry, cfg: &Config, n: usize, real: impl Fn(usize, &[f64]) -> Vec<f64>) -> Vec<Pose> {
    let mut poses = Vec::new();
    let machine = (entry.build)(cfg).unwrap();
    for (k, line) in plan(entry, cfg, n).unwrap().lines().skip(1).enumerate() {
        let given: Vec<f64> = line.split(',').take(machine.axes().len()).map(|c| c.parse().unwrap()).collect();
        let mut motors = vec![0.0; machine.motors().len()];
        machine.inverse(&given, &mut motors);
        poses.push(Pose { motors, measured: real(k, &given).into_iter().map(Some).collect() });
    }
    poses
}

/// The device may stand anywhere and lie on any side. The machine is right, so what it sees is the told place turned by R and
/// shifted by t, and the fit gives back that turn, as a rotation vector, and that shift. Of 40 poses every fifth is a check.
#[test]
fn a_measuring_device_is_found_wherever_it_stands() {
    let entry = find("delta-linear").unwrap();
    let cfg = entry.config();
    let shift = [2.0, -1.0, 0.5];
    // 1.5 to 2.9 rad about axes on every side.
    for turn in [[2.0, 1.5, -1.2], [-1.0, 1.8, 1.4], [-0.9, -2.0, 0.6], [0.3, 0.4, -1.4], [1.7, -0.4, 2.3]] {
        let seen = |_, p: &[f64]| {
            let at = mul(&exp(turn), [p[0], p[1], p[2]]);
            (0..3).map(|k| at[k] + shift[k]).collect()
        };
        let found = fit(entry, &cfg, &measured(entry, &cfg, 40, seen), false).unwrap().findings;
        for (k, axis) in ["x", "y", "z"].into_iter().enumerate() {
            let of = |quantity: &str| found.get(quantity, axis).unwrap_or_else(|| panic!("{}", found.csv())).value;
            let (turned, shifted) = (of("frame_turn"), of("frame_shift"));
            assert!((turned - turn[k]).abs() < 1e-6 && (shifted - shift[k]).abs() < 1e-6, "{turn:?}:\n{}", found.csv());
        }
        let count = |quantity: &str| found.get(quantity, "").unwrap().value;
        assert_eq!((count("poses_fitted"), count("poses_checked")), (32.0, 8.0));
    }
}

/// The poses that are fitted lie 1 mm higher than those kept out: whatever explains the ones is wrong by some 1 mm on the
/// others, which the config as it is meets exactly. Such a fit is told as rejected and the config keeps its dimensions.
#[test]
fn a_fit_the_checks_do_not_bear_out_changes_nothing() {
    let entry = find("delta-linear").unwrap();
    let cfg = entry.config();
    let real = |k: usize, p: &[f64]| vec![p[0], p[1], p[2] + if k % 5 == 4 { 0.0 } else { 1e-3 }];
    let done = fit(entry, &cfg, &measured(entry, &cfg, 40, real), true).unwrap();
    let after = done.findings.get("pose_error_after", "check").unwrap();
    assert!((after.value - 1e-3).abs() < 1e-4 && after.ok == Some(false), "{}", done.findings.csv());
    assert!(done.findings.notes.iter().any(|n| n.0 == "calibrate-rejected"));
    assert_eq!(done.config.get("geometry.rod_m"), cfg.get("geometry.rod_m"));
}

/// Halton's sequence to the base 2 is 1/2, 1/4, 3/4; on the stroke of 1 m, 5 % off its ends, 0.05 + 0.9 of that: 0.5, 0.275
/// and 0.725 m. The motor turns 5 / 0.02 rad for a metre: 125, 68.75 and 181.25 rad.
#[test]
fn the_planned_poses_are_haltons() {
    let entry = find("single-axis").unwrap();
    let text = plan(entry, &entry.config(), 3).unwrap();
    let cells: Vec<Vec<&str>> = text.lines().map(|l| l.split(',').collect()).collect();
    assert_eq!(cells[0], ["command.x[m]", "motor.m[rad]", "measured.x[m]"]);
    for (row, [x, q]) in cells[1..].iter().zip([[0.5, 125.0], [0.275, 68.75], [0.725, 181.25]]) {
        let of = |k: usize| row[k].parse::<f64>().unwrap();
        assert!((of(0) - x).abs() < 1e-9 && (of(1) - q).abs() < 1e-6 && row[2].is_empty(), "{row:?}");
    }
    // Filled in, a motor's own reading goes before the told pose.
    let filled = "command.x[m],motor.m[rad],measured.x[m]\n0.5,130.0,0.52\n";
    let poses = parse(entry, &entry.config(), filled).unwrap();
    assert_eq!(poses, [Pose { motors: vec![130.0], measured: vec![Some(0.52)] }]);
}
