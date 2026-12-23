//! The studies around a real machine: geometric calibration, the protective device's distance, the wiring and the cabinet
//! (`sim_components::{calibrate, safety, electrics}`), against hand calculations.

use sim_components::calibrate::{Pose, fit, parse, plan};
use sim_components::rigid::{exp, mul};
use sim_components::trace::Trace;
use sim_components::{electrics, safety, set_config_text};
use sim_core::{Config, MachineEntry};
use sim_machines::find;

/// The planned poses of a machine with what `real` measures at each planned command.
fn measured(entry: &MachineEntry, cfg: &Config, n: usize, real: impl Fn(&[f64]) -> Vec<f64>) -> Vec<Pose> {
    let text = plan(entry, cfg, n).unwrap();
    let axes = (entry.build)(cfg).unwrap().axes().len();
    let mut lines = text.lines();
    let mut filled = lines.next().unwrap().to_string() + "\n";
    for line in lines {
        let cells: Vec<&str> = line.split(',').collect();
        let given: Vec<f64> = cells[..cells.len() - axes].iter().map(|c| c.parse().unwrap()).collect();
        let seen: Vec<String> = real(&given).iter().map(|v| format!("{v:.12}")).collect();
        filled += &format!("{},{}\n", cells[..cells.len() - axes].join(","), seen.join(","));
    }
    let poses = parse(entry, cfg, &filled).unwrap();
    assert_eq!(poses.len(), n);
    poses
}

/// The linear delta, whose real machine is worked out by hand here: carriage k stands at
/// h_k = z + sqrt(L_k^2 - d_k^2), d_k the plate's horizontal distance from its column, e = 0.52 - 0.07 = 0.45 m out at 0,
/// 120 and 240 degrees. Rod 2 is 0.8 mm longer than the config's 1.1 m and motor 3's zero is 3 mrad off. The place the real
/// plate has for the motors' readings is the one where all three h_k agree, found by Newton's method on these formulas.
#[test]
fn a_linear_delta_s_longer_rod_and_wrong_zero_are_found() {
    let entry = find("delta-linear").unwrap();
    let cfg = entry.config();
    let (e, rods) = (0.45, [1.1, 1.1008, 1.1]);
    let ratio = cfg.f64("gearbox.ratio").unwrap() / cfg.f64("geometry.pulley_radius_m").unwrap();
    let heights = |p: [f64; 3], rods: [f64; 3]| -> [f64; 3] {
        std::array::from_fn(|k| {
            let (s, c) = (120.0 * k as f64).to_radians().sin_cos();
            p[2] + (rods[k] * rods[k] - (p[0] - e * c).powi(2) - (p[1] - e * s).powi(2)).sqrt()
        })
    };
    let real = |given: &[f64]| -> Vec<f64> {
        let told = [given[0], given[1], given[2]];
        let mut wanted = heights(told, [1.1; 3]);
        // The true angle is the reading plus the zero offset.
        wanted[2] += 0.003 / ratio;
        let mut p = told;
        for _ in 0..50 {
            let at = heights(p, rods);
            let slopes: Vec<f64> = (0..3)
                .map(|j| {
                    let mut q = p;
                    q[j] += 1e-7;
                    heights(q, rods).map(|h| h)
                })
                .enumerate()
                .flat_map(|(j, moved)| (0..3).map(move |k| (k, j, (moved[k] - at[k]) / 1e-7)))
                .fold(vec![0.0; 9], |mut m, (k, j, v)| {
                    m[3 * k + j] = v;
                    m
                });
            let miss: Vec<f64> = (0..3).map(|k| wanted[k] - at[k]).collect();
            let change = sim_components::chain::solve(&slopes, &miss).unwrap();
            (0..3).for_each(|j| p[j] += change[j]);
        }
        p.to_vec()
    };
    let poses = measured(entry, &cfg, 40, real);
    let found = fit(entry, &cfg, &poses, true).unwrap().findings;
    let of = |quantity: &str, of: &str| found.get(quantity, of).unwrap_or_else(|| panic!("{quantity} {of}: {found:?}"));
    let motors: Vec<&str> = (entry.build)(&cfg).unwrap().motors().iter().map(|m| m.id).collect();
    for (k, rod) in rods.iter().enumerate() {
        let row = of("dimension", &format!("geometry.rod_m {}", motors[k]));
        assert!((row.value - rod).abs() < 1e-6, "{row:?}");
    }
    assert!((of("zero_offset", motors[2]).value - 0.003).abs() < 1e-5, "{:?}", of("zero_offset", motors[2]));
    assert!(of("zero_offset", motors[0]).value.abs() < 1e-5);
    assert!(of("pose_error_before", "check").value > 1e-4 && of("pose_error_after", "check").value < 1e-7);

    // The same seen by a tracker that stands somewhere else, turned by half a radian: the error after is as small.
    let turn = exp([0.1, -0.2, 0.5]);
    let seen = |given: &[f64]| {
        let p = real(given);
        let at = mul(&turn, [p[0], p[1], p[2]]);
        vec![at[0] + 2.0, at[1] - 1.0, at[2] + 0.5]
    };
    let poses = measured(entry, &cfg, 40, seen);
    let found = fit(entry, &cfg, &poses, false).unwrap().findings;
    let (before, after) = (found.get("pose_error_before", "check").unwrap(), found.get("pose_error_after", "check"));
    assert!(before.value > 1e-5 && before.value < 5e-3 && after.unwrap().value < 1e-6, "{found:?}");
}

/// A hexapod whose third leg reads 0.5 mm wrong and a SCARA whose zero of the second joint is 2 mrad off: both real
/// machines are the config's own kinematics at the true angles, so the zero offset is the whole error.
#[test]
fn a_wrong_zero_is_found_on_a_hexapod_and_a_scara() {
    for (id, motor, at) in [("hexapod", 2, 5e-4), ("scara", 1, 2e-3)] {
        let entry = find(id).unwrap();
        // A tracker sees the tool, not the joints: the arm is measured in tool coordinates by itself.
        let cfg = entry.config();
        let mut seen = cfg.clone();
        if seen.bool("kinematics.tool_space").is_ok() {
            seen.set("kinematics.tool_space", true.into()).unwrap();
        }
        let machine = (entry.build)(&seen).unwrap();
        let real = |given: &[f64]| {
            let mut q = given[machine.axes().len()..].to_vec();
            q[motor] += at;
            let mut tool = vec![0.0; machine.axes().len()];
            machine.forward(&q, &mut tool);
            tool
        };
        let poses = measured(entry, &cfg, 40, real);
        let found = fit(entry, &cfg, &poses, true).unwrap().findings;
        let zero = found.get("zero_offset", machine.motors()[motor].id).unwrap();
        assert!((zero.value - at).abs() < 0.01 * at, "{id}: {zero:?}\n{}", found.csv());
        assert!(found.get("pose_error_after", "check").unwrap().value < 1e-7, "{id}: {}", found.csv());
    }
}

/// The device stands turned by 3 rad about the vertical (0.4 rad in a gantry's plane), and gives angles between -pi and
/// pi; the machine itself is right, up to 30 um of alternating reading error. The turn is the frame's and no motor's: every
/// zero found is 0 within four of its standard errors, none of them above 20 mrad before the gearbox, and the frame's
/// turn is right within 1 mrad.
#[test]
fn a_turned_measuring_device_is_no_wrong_zero() {
    use std::f64::consts::{PI, TAU};
    for (id, turn) in [("delta-d4", [0.0, 0.0, 3.0]), ("t-gantry", [0.0, 0.4, 0.0]), ("delta-d2", [0.0, 0.4, 0.0])] {
        let entry = find(id).unwrap();
        let cfg = entry.config();
        let axes = (entry.build)(&cfg).unwrap().axes().to_vec();
        let at = |id: &str| axes.iter().position(|a| a.id == id);
        let (n, count) = (axes.len(), std::cell::Cell::new(0u32));
        let real = |given: &[f64]| {
            let mut out = given[..n].to_vec();
            let turned = mul(&exp(turn), ["x", "y", "z"].map(|id| at(id).map_or(0.0, |i| given[i])));
            for (k, id) in ["x", "y", "z"].iter().enumerate() {
                if let Some(i) = at(id) {
                    count.set(count.get().wrapping_mul(1_103_515_245).wrapping_add(12_345));
                    out[i] = turned[k] + if count.get() >> 16 & 1 == 0 { 3e-5 } else { -3e-5 };
                }
            }
            if let Some(i) = at("c") {
                out[i] = (given[i] + turn[2] + PI).rem_euclid(TAU) - PI;
            }
            out
        };
        let poses = measured(entry, &cfg, 40, real);
        let found = fit(entry, &cfg, &poses, false).unwrap().findings;
        let axis = if turn[2] > 0.0 { ("z", 3.0) } else { ("y", 0.4) };
        let of = |q: &str, of: &str| found.get(q, of).map(|f| f.value);
        assert!((of("frame_turn", axis.0).unwrap() - axis.1).abs() < 1e-3, "{id}:\n{}", found.csv());
        for r in found.rows.iter().filter(|r| r.quantity == "zero_offset") {
            let error = r.error.unwrap();
            assert!(r.value.abs() < 4.0 * error && error < 0.02, "{id}:\n{}", found.csv());
        }
    }
}

/// Too few poses, a pose out of place in the file and a file without measured columns are refused by name.
#[test]
fn a_calibration_file_is_refused_by_name() {
    let entry = find("delta-d3").unwrap();
    let cfg = entry.config();
    let head = "command.x[m],command.y[m],command.z[m],measured.x[m],measured.y[m],measured.z[m]\n";
    let key = |text: &str| parse(entry, &cfg, text).err().map(|e| e.key());
    assert_eq!(key("time,x\n0,1\n"), Some("error-calibrate-file"));
    assert_eq!(key(&format!("{head}0,0,-0.8,a,0,-0.8\n")), Some("error-calibrate-file"));
    assert_eq!(key(&format!("{head}9,0,-0.8,0,0,-0.8\n")), Some("error-calibrate-file"));
    let poses = parse(entry, &cfg, &format!("{head}0,0,-0.8,0,0,-0.8\n0,0,-0.8,,,\n")).unwrap();
    assert_eq!(poses.len(), 1);
    assert_eq!(fit(entry, &cfg, &poses, true).err().map(|e| e.key()), Some("error-calibrate-few"));
}

/// The distance is the formula's for the stop study's longest stop: at 14 mm and below 500 mm, S = 2 m/s (0.055 s + t).
/// A device mounted nearer fails, and a config's wrong value is refused by its key.
#[test]
fn the_safety_distance_takes_the_longest_stop() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    let found = safety::study(entry, &cfg, 5).unwrap();
    let stops = sim_components::stop::study(entry, &cfg, sim_components::StopCategory::One, 5).unwrap();
    let t = stops.stops.iter().map(|s| s.time).fold(0.0, f64::max);
    let value = |q: &str| found.get(q, "").unwrap().value;
    assert_eq!(value("stopping_time"), t);
    assert!((value("total_stopping_time") - (0.055 + t)).abs() < 1e-12);
    let s = found.get("safety_distance", "light-curtain").unwrap().value;
    let near = 2.0 * (0.055 + t);
    let hand = if near > 0.5 { (1.6 * (0.055 + t)).max(0.5) } else { near.max(0.1) };
    assert!((s - hand).abs() < 1e-12, "{s} {hand}");
    set_config_text(entry, &mut cfg, &format!("safety.distance_m = {}", s - 0.01)).unwrap();
    assert!(!safety::study(entry, &cfg, 0).unwrap().passed());
    set_config_text(entry, &mut cfg, "safety.device = \"rope\"").unwrap();
    assert_eq!(safety::study(entry, &cfg, 0).unwrap_err().detail(), "safety.device");
}

/// The single axis with a cable of 50 m and 1.5 mm^2: 3 * 0.02063 * 50 / 1.5 = 2.063 ohm on the model's winding, whose loss
/// is that times the RMS current squared; the voltage it leaves lowers the torque there is. The cabinet at 100 W of other
/// heat and no drive in the catalogue: P = 5 % of the mean power + 100 W, settling at 30 + P / (5.5 A), A of
/// 0.8 x 1.0 x 0.3 m on a wall = 1.4 * 0.8 * 1.3 + 1.8 * 0.3 * 1 = 1.996 m^2.
#[test]
fn the_cable_and_the_cabinet_follow_from_the_cycle() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    for text in ["wiring.motor_cable_length_m = 50.0", "wiring.motor_cable_mm2 = 1.5", "cabinet.other_heat_w = 100.0"] {
        set_config_text(entry, &mut cfg, text).unwrap();
    }
    let found = electrics::study(entry, &cfg, &sim_components::catalog::resolve(entry, &cfg).unwrap()).unwrap();
    let value = |q: &str| found.rows.iter().find(|r| r.quantity == q).unwrap_or_else(|| panic!("{q}")).value;
    assert_eq!(value("motor_cable_section"), 1.5);
    assert!(value("torque_use_with_cable") > value("torque_use_without_cable"), "{}", found.csv());
    let loss = value("motor_cable_loss");
    let mut with = cfg.clone();
    let ohm = with.f64("motor.resistance_ohm").unwrap() + 2.063;
    with.set("motor.resistance_ohm", ohm.into()).unwrap();
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &with).unwrap()).unwrap();
    let rms = load.motors[0].rms_current;
    assert!((loss - 2.063 * rms * rms).abs() < 1e-3 * loss, "{loss} {rms}");
    let mean = sim_components::analysis::supply_energy(&with, &load) / load.duration;
    let heat = 0.05 * mean + 100.0;
    assert!((value("cabinet_heat") - heat).abs() < 0.01 * heat, "{} {heat}\n{}", value("cabinet_heat"), found.csv());
    assert!((value("cabinet_surface") - 1.996).abs() < 1e-9);
    assert!((value("cabinet_temperature") - (30.0 + value("cabinet_heat") / (5.5 * 1.996))).abs() < 1e-9);
}

/// Wiring and cabinet come out as numbers with one motor, with several alike, with motors of their own and with a motor
/// that is linear. (All machines were run once by hand, 23 December 2026: some 50 s.)
#[test]
fn machines_of_every_kind_have_their_electrics() {
    std::thread::scope(|scope| {
        for id in ["delta-d3", "scara", "mover-track", "rotary-table"] {
            let entry = find(id).unwrap();
            scope.spawn(move || {
                let cfg = entry.config();
                let found = electrics::study(entry, &cfg, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
                assert!(found.rows.iter().all(|r| r.value.is_finite()), "{}: {}", entry.id, found.csv());
            });
        }
    });
}

/// A winder turns on past the study's horizon: such a stop gives no distance, not the least one of the formula, and a
/// device mounted at 0.15 m does not pass.
#[test]
fn a_stop_that_does_not_end_gives_no_distance() {
    let entry = find("winder").unwrap();
    let mut cfg = entry.config();
    set_config_text(entry, &mut cfg, "safety.distance_m = 0.15").unwrap();
    let found = safety::study(entry, &cfg, 3).unwrap();
    assert_eq!(found.get("stop_ends", "").unwrap().ok, Some(false));
    assert!(found.get("safety_distance", "light-curtain").unwrap().value.is_nan());
    assert_eq!(found.get("mounted_distance", "").unwrap().ok, Some(false));
}

/// The measuring runs planned for `cfg`, driven by the machine `real` with one motor: a row a millisecond.
fn recorded(entry: &MachineEntry, cfg: &Config, real: &Config) -> [Trace; 2] {
    let runs = sim_components::measure::plan(entry, cfg).unwrap();
    [0, 1].map(|i| {
        let run = &runs[i];
        let mut sim = sim_components::Sim::new(entry, real).unwrap();
        let end = run.points.last().unwrap().0;
        sim.command(sim_components::Command::Trajectory(run.points.clone())).unwrap();
        let mut trace = Trace { motors: vec![Default::default()], ..Default::default() };
        let every = (1e-3 / sim.dt).round() as u64;
        while sim.time() < end {
            if sim.step.is_multiple_of(every) {
                trace.record(&sim);
            }
            sim.step();
        }
        trace
    })
}

/// A cable that pulls all the time with 30 % of the highest torque shifts the drive's torque by just that: a recording with
/// c added to every row. Alone it is found to 1 % and leaves next to no error; the model before is off by c, 30 % of the
/// recording's peak without the pull. Beside it 5 % too much dry friction, some thousandths of the peak, is found too, to a
/// tenth of the change, and stays hidden without the constant.
#[test]
fn a_constant_pull_is_found_and_hides_no_friction_error() {
    use sim_components::measure::evaluate;
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    cfg.set_text("effects.payload = false").unwrap();
    let had = cfg.f64("motor.friction_coulomb_nm").unwrap();
    for more in [0.0, 0.05 * had] {
        let mut real = cfg.clone();
        for key in ["motor.friction_coulomb_nm", "motor.friction_breakaway_nm"] {
            real.set(key, (cfg.f64(key).unwrap() + more).into()).unwrap();
        }
        let mut runs = recorded(entry, &cfg, &real);
        let peak = runs[0].motors[0].torque.iter().fold(0.0f64, |a, t| a.max(t.abs()));
        let pull = 0.3 * peak;
        runs.iter_mut().for_each(|r| r.motors[0].torque.iter_mut().for_each(|t| *t += pull));
        let [fit, check] = runs;
        let matched = evaluate(entry, &cfg, &fit, &[("check".into(), check)]).unwrap();
        let of = |q: &str, of: &str| {
            matched.findings.get(q, of).unwrap_or_else(|| panic!("{q}: {}", matched.findings.csv()))
        };
        let constant = of("constant_left", "m");
        assert!((constant.value / pull - 1.0).abs() < 0.01 && constant.error.is_some(), "{pull} {constant:?}");
        // c of a peak that has it on top: 0.3 / 1.3.
        let before = of("torque_off_before", "fit m").value;
        assert!((before - 100.0 * 0.3 / 1.3).abs() < 0.5, "{before}");
        assert!(of("torque_off_after", "check m").value < 0.3, "{}", matched.findings.csv());
        let change = of("matched_coulomb_change", "").value;
        assert!((change - more).abs() < 0.1 * 0.05 * had, "{more} {change}\n{}", matched.findings.csv());
        assert!(matched.findings.passed(), "{}", matched.findings.csv());
        assert!(matched.findings.notes.iter().any(|(key, of)| *key == "measure-constant" && of == "m"));
    }
}

/// The planned runs driven on a machine whose carriage is 1.5 kg heavier and whose shaft has twice the Coulomb friction:
/// matched on the first, the model's torque on the second is off by less than a twentieth of what it was, and the carriage
/// and the friction come out as the machine has them, to 1 %.
#[test]
fn the_measured_runs_bring_the_model_to_the_machine() {
    use sim_components::measure::evaluate;
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    // The machine is driven empty, as the instructions say; the config carries its payload.
    cfg.set_text("effects.payload = true").unwrap();
    let mut real = cfg.clone();
    real.set_text("effects.payload = false").unwrap();
    let of = |cfg: &Config, key: &str| cfg.f64(key).unwrap();
    real.set("mass.carriage_kg", (of(&cfg, "mass.carriage_kg") + 1.5).into()).unwrap();
    for key in ["motor.friction_coulomb_nm", "motor.friction_breakaway_nm"] {
        real.set(key, (of(&cfg, key) + of(&cfg, "motor.friction_coulomb_nm")).into()).unwrap();
    }
    let [fit, check] = recorded(entry, &cfg, &real);
    let matched = evaluate(entry, &cfg, &fit, &[("check".into(), check.clone())]).unwrap();
    let value = |q: &str, of: &str| matched.findings.get(q, of).unwrap().value;
    let (before, after) = (value("torque_off_before", "check m"), value("torque_off_after", "check m"));
    assert!(before > 1.0 && after < 0.05 * before, "{before} {after}\n{}", matched.findings.csv());
    for key in ["mass.carriage_kg", "motor.friction_coulomb_nm"] {
        let (is, was) = (of(&matched.config, key), of(&real, key));
        assert!((is - was).abs() < 0.01 * was, "{key}: {is} {was}\n{}", matched.findings.csv());
    }
    assert!(matched.findings.passed(), "{}", matched.findings.csv());
    assert_eq!(matched.config.get("mass.payload_kg"), cfg.get("mass.payload_kg"));
    assert_eq!(matched.config.bool("effects.payload"), Ok(true));
    // A check with the wrong sign is another machine's: nothing is taken over.
    let mut wrong = check;
    wrong.motors[0].torque.iter_mut().for_each(|t| *t = -*t);
    let refused = evaluate(entry, &cfg, &fit, &[("check".into(), wrong)]).unwrap();
    assert!(!refused.findings.passed() && refused.config.get("mass.carriage_kg") == cfg.get("mass.carriage_kg"));
    // The config it gives reads back as a file.
    sim_components::load_config(entry, &matched.config.to_text().unwrap()).unwrap();
}

/// Every machine with a cycle has runs its axes can drive, within their limits.
#[test]
fn every_machine_has_measuring_runs() {
    for entry in sim_machines::MACHINES {
        let runs = sim_components::measure::plan(entry, &entry.config());
        let runs = runs.unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
        let machine = (entry.build)(&entry.config()).unwrap();
        for run in &runs {
            assert!(run.points.windows(2).all(|p| p[1].0 > p[0].0), "{}", entry.id);
            for (_, pose) in run.points.iter().step_by(50) {
                assert!(machine.unreachable(pose, 1e-9).is_none(), "{}: {pose:?}", entry.id);
            }
        }
    }
}
