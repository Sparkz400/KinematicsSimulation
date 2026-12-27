//! The studies around a real machine: geometric calibration, the protective device's distance, the wiring and the cabinet
//! (`sim_components::{calibrate, safety, electrics, practice}`), against hand calculations.

use sim_components::calibrate::{Pose, fit, parse, plan};
use sim_components::finding::Findings;
use sim_components::practice::{How, Study, study};
use sim_components::rigid::{exp, mul};
use sim_components::trace::Trace;
use sim_components::{electrics, networks, safety, set_config_text};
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

/// What the note says to do with the zeros is done here, by its own words, on a SCARA whose second encoder reads 2 mrad too
/// little: the true angle is the reading plus 2 mrad, so with +2 mrad added in the drive the tool stands where it was told
/// to; with the sign turned round it would be off by twice the zero, 4 mrad times the forearm.
#[test]
fn the_zeros_used_as_the_note_says_leave_no_error() {
    let entry = find("scara").unwrap();
    let mut cfg = entry.config();
    cfg.set("kinematics.tool_space", true.into()).unwrap();
    let machine = (entry.build)(&cfg).unwrap();
    let axes = machine.axes().len();
    let off = 2e-3;
    let real = |readings: &[f64]| {
        let mut q = readings.to_vec();
        q[1] += off;
        let mut tool = vec![0.0; axes];
        machine.forward(&q, &mut tool);
        tool
    };
    let poses = measured(entry, &cfg, 40, |given| real(&given[axes..]));
    let found = fit(entry, &cfg, &poses, true).unwrap().findings;
    let zeros: Vec<f64> =
        machine.motors().iter().map(|m| found.get("zero_offset", m.id).map_or(0.0, |f| f.value)).collect();
    for (lang, add) in [("en", "add them to the encoder's angle"), ("de", "zum Geberwinkel addieren")] {
        let text = sim_machines::translations(lang, entry).tr("calibrate-zero-use").to_string();
        let sign = if text.contains(add) { 1.0 } else { -1.0 };
        for pose in &poses {
            // The drive holds the true angle the kinematics ask for; its encoder reads what the zero leaves of it.
            let mut told = vec![0.0; axes];
            machine.forward(&pose.motors, &mut told);
            let readings: Vec<f64> = pose.motors.iter().zip(&zeros).map(|(q, z)| q - sign * z).collect();
            let miss = real(&readings).iter().zip(&told).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            assert!(miss < 1e-7, "{lang}: {miss} {zeros:?}");
        }
    }
}

/// The other way round: a SCARA's tool angle measured to 0.1 urad beside places to 50 um. The angle shows only the sum of
/// the joints' zeros, the places each of them, however little they weigh beside it: joint 1 stands 0.2 degrees further than
/// its motor says (ratio 100: 0.34907 rad at the motor), joint 2 0.3 degrees back (ratio 80: -0.41888 rad). 50 um over some
/// 0.3 m and 48 poses are some 2e-5 rad at a joint, 2 mrad at its motor.
#[test]
fn a_good_angle_does_not_hide_what_the_places_show() {
    let entry = find("scara").unwrap();
    let mut cfg = entry.config();
    cfg.set("kinematics.tool_space", true.into()).unwrap();
    let machine = (entry.build)(&cfg).unwrap();
    let axes = machine.axes().to_vec();
    let noise = std::cell::RefCell::new(sim_core::testkit::Noise(7));
    let real = |given: &[f64]| {
        let mut q = given[axes.len()..].to_vec();
        (q[0], q[1]) = (q[0] + 0.34907, q[1] - 0.41888);
        let mut tool = vec![0.0; axes.len()];
        machine.forward(&q, &mut tool);
        let mut noise = noise.borrow_mut();
        let of = tool.iter().zip(&axes);
        of.map(|(v, a)| v + (2.0 * noise.uniform() - 1.0) * if a.unit == "rad" { 1e-7 } else { 5e-5 }).collect()
    };
    let poses = measured(entry, &cfg, 60, real);
    let found = fit(entry, &cfg, &poses, true).unwrap().findings;
    for (motor, zero) in [(0, 0.34907), (1, -0.41888)] {
        let row = found.get("zero_offset", machine.motors()[motor].id).unwrap_or_else(|| panic!("{}", found.csv()));
        assert!((row.value - zero).abs() < 0.01, "{row:?}");
    }
}

/// A delta with a turning tool, measured to 10 um and, by a poor instrument, to 5 mrad: the tool's turn says nothing about the
/// arms, so the angles beside the places leave the arms' zeros as certain as the places alone do (to a tenth for the
/// estimated scatter). Counted alike, 5 mrad would weigh as 5 mm and make each some hundred times less certain.
#[test]
fn a_poor_angle_does_not_spoil_a_good_place() {
    let entry = find("delta-d4").unwrap();
    let cfg = entry.config();
    let machine = (entry.build)(&cfg).unwrap();
    let (axes, arms) = (machine.axes().to_vec(), machine.motors()[..3].iter().map(|m| m.id).collect::<Vec<_>>());
    let errors = |with_angles: bool| -> Vec<f64> {
        let noise = std::cell::RefCell::new(sim_core::testkit::Noise(7));
        let real = |given: &[f64]| -> Vec<f64> {
            let mut noise = noise.borrow_mut();
            let of = given.iter().zip(&axes);
            of.map(|(v, a)| v + (2.0 * noise.uniform() - 1.0) * if a.unit == "rad" { 5e-3 } else { 1e-5 }).collect()
        };
        let mut poses = measured(entry, &cfg, 60, real);
        if !with_angles {
            for pose in &mut poses {
                pose.measured.iter_mut().zip(&axes).filter(|(_, a)| a.unit == "rad").for_each(|(m, _)| *m = None);
            }
        }
        let found = fit(entry, &cfg, &poses, true).unwrap().findings;
        arms.iter().map(|id| found.get("zero_offset", id).unwrap().error.unwrap()).collect()
    };
    let (both, places) = (errors(true), errors(false));
    for (b, p) in both.iter().zip(&places) {
        assert!((b / p - 1.0).abs() < 0.1, "{both:?}\n{places:?}");
    }
}

/// The single dimension of a linear delta's rods, right in the config and measured with 50 um of noise: what the fit changes
/// lies within its own error more often than not, and each such one is named in the note.
#[test]
fn a_change_below_its_own_error_is_named() {
    let entry = find("delta-linear").unwrap();
    let cfg = entry.config();
    let noise = std::cell::RefCell::new(sim_core::testkit::Noise(3));
    let real = |given: &[f64]| given[..3].iter().map(|v| v + 1e-4 * (noise.borrow_mut().uniform() - 0.5)).collect();
    let done = fit(entry, &cfg, &measured(entry, &cfg, 60, real), true).unwrap();
    let named = done.findings.notes.iter().find(|n| n.0 == "calibrate-within-error").map_or("", |n| &n.1).to_string();
    let written = !done.findings.notes.iter().any(|n| n.0 == "calibrate-rejected");
    let changed = |row: &&sim_components::finding::Finding| row.quantity == "dimension_change";
    let mut keys: Vec<&str> =
        done.findings.rows.iter().filter(changed).map(|r| r.of.split(' ').next().unwrap()).collect();
    keys.dedup();
    assert!(!keys.is_empty() && written, "{}", done.findings.csv());
    for key in keys {
        let of = |r: &&sim_components::finding::Finding| changed(r) && r.of.split(' ').next() == Some(key);
        let rows: Vec<_> = done.findings.rows.iter().filter(of).collect();
        let n = rows.len() as f64;
        let mean = rows.iter().map(|r| r.value).sum::<f64>() / n;
        let error = rows.iter().map(|r| r.error.unwrap().powi(2)).sum::<f64>().sqrt() / n;
        assert_eq!(named.split(", ").any(|k| k == key), mean.abs() < error, "{key} {mean} {error}: {named}");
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

/// The distance is the formula's for the longest stop within the bounds, which is no shorter than the config's own: at 14 mm
/// and below 500 mm, S = 2 m/s (0.055 s + t). A device mounted nearer fails, and a config's wrong value is refused by its
/// key. What was not given is named, what was is not.
#[test]
fn the_safety_distance_takes_the_longest_stop() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    let found = safety::study(entry, &cfg, 5, true).unwrap();
    let one = sim_components::StopCategory::One;
    let stops = sim_components::stop::study(entry, &cfg, one, 5).unwrap();
    let t = sim_components::stop::worst_case(entry, &cfg, one, 5, &stops).unwrap().time;
    let value = |q: &str| found.get(q, "").unwrap().value;
    assert_eq!(value("stopping_time"), stops.stops.iter().map(|s| s.time).fold(0.0, f64::max));
    assert!(t > value("stopping_time") && found.get("stopping_time", "worst-case").unwrap().value == t);
    assert!((value("total_stopping_time") - (0.055 + t)).abs() < 1e-12);
    let s = found.get("safety_distance", "light-curtain").unwrap().value;
    let near = 2.0 * (0.055 + t);
    let hand = if near > 0.5 { (1.6 * (0.055 + t)).max(0.5) } else { near.max(0.1) };
    assert!((s - hand).abs() < 1e-12, "{s} {hand}");
    set_config_text(entry, &mut cfg, &format!("safety.distance_m = {}", s - 0.01)).unwrap();
    let near = safety::study(entry, &cfg, 5, true).unwrap();
    assert!(!near.passed());
    let missing = |f: &Findings| f.notes.iter().find(|n| n.0 == "practice-assumed").unwrap().1.to_string();
    assert!(missing(&found).contains("safety.device = \"light-curtain\""), "{}", missing(&found));
    set_config_text(entry, &mut cfg, "safety.device = \"light-curtain\"").unwrap();
    assert!(!missing(&safety::study(entry, &cfg, 0, false).unwrap()).contains("safety.device ="));
    set_config_text(entry, &mut cfg, "safety.device = \"rope\"").unwrap();
    assert_eq!(safety::study(entry, &cfg, 0, false).unwrap_err().detail(), "safety.device");
}

/// The single axis with a cable of 50 m and 1.5 mm^2: 3 * 0.02063 * 50 / 1.5 = 2.063 ohm on the model's winding, whose loss
/// is that times the RMS current squared; the voltage it leaves lowers the torque there is. The cabinet at 100 W of other
/// heat and no drive in the catalogue: P = 25 W + 10 W/A * RMS current + 100 W and the line module's 2 % of the mean power
/// (0.98 of efficiency), settling at 30 + P / (5.5 A), A of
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
    let drives = 25.0 + 10.0 * rms;
    let mean = value("supply_power") - drives - 200.0;
    let heat = drives + 100.0 + 0.02 * mean;
    assert!((value("cabinet_heat") - heat).abs() < 1e-3 * heat, "{} {heat}\n{}", value("cabinet_heat"), found.csv());
    assert!((value("cabinet_surface") - 1.996).abs() < 1e-9);
    assert!((value("cabinet_temperature") - (30.0 + value("cabinet_heat") / (5.5 * 1.996))).abs() < 1e-9);
}

/// 100 m of 1.5 mm^2 are 0.02063 * 100 / 1.5 = 1.3753 ohm a conductor. A stepper has two to each of its two phases: 2.7507 ohm
/// times the square of its current vector's 3.5 A is their loss, 100 * 2.7507 * 3.5 / 48 = 20.06 % of its 48 V their drop. An
/// induction motor has three, 4.126 ohm times its phase current squared. What the cable warms with the line gives, no more;
/// some of it on the lift comes from the falling load, which the braking resistor had.
#[test]
fn a_cable_has_the_conductors_its_motor_needs() {
    for (file, ohm) in [("stepper-axis", 2.7507), ("induction-lift", 4.126)] {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../machines/{file}.toml"));
        let entry = sim_machines::load_file(&path).unwrap();
        let study = |metres: f64| {
            let mut cfg = entry.config();
            for text in [&*format!("wiring.motor_cable_length_m = {metres:.1}"), "wiring.motor_cable_mm2 = 1.5"] {
                set_config_text(entry, &mut cfg, text).unwrap();
            }
            electrics::study(entry, &cfg, &sim_components::catalog::resolve(entry, &cfg).unwrap()).unwrap()
        };
        let (none, long) = (study(0.0), study(100.0));
        let value =
            |f: &sim_components::finding::Findings, q: &str| f.rows.iter().find(|r| r.quantity == q).unwrap().value;
        let loss = value(&long, "motor_cable_loss");
        // The drive's own loss in the table is 25 W + 10 W/A.
        let rms = (value(&long, "drive_loss") - 25.0) / 10.0;
        assert!((loss / (ohm * rms * rms) - 1.0).abs() < 1e-3, "{file}: {loss} {rms}");
        let drawn = value(&long, "supply_power") - value(&none, "supply_power");
        assert!((0.6..1.05).contains(&(drawn / loss)), "{file}: {drawn} {loss}");
        if file == "stepper-axis" {
            assert!((value(&long, "motor_cable_drop") - 20.06).abs() < 0.1, "{}", long.csv());
        }
    }
}

/// The machine's config with one more line in its `[bounds]`.
fn bounded(entry: &MachineEntry, line: &str) -> Config {
    let text = entry.default_config.replacen("\n[bounds]", &format!("\n[bounds]\n{line}\n"), 1);
    assert!(text.contains(line));
    sim_components::load_config(entry, &text).unwrap()
}

/// The single axis of the hand values with every loss off, so that its holding brake alone stops it.
fn braked_alone(mut cfg: Config) -> Config {
    machine_single_axis::HAND_VALUES.iter().for_each(|v| cfg.set_text(v).unwrap());
    let effects: Vec<String> = cfg.get("effects").unwrap().as_table().unwrap().keys().cloned().collect();
    for effect in effects {
        let on = ["payload", "gravity", "holding_brake", "velocity_feedforward", "torque_feedforward"];
        cfg.set(&format!("effects.{effect}"), on.contains(&effect.as_str()).into()).unwrap();
    }
    cfg
}

/// The mass that axis moves with this payload, rotor and pulleys with it: the force it takes to accelerate at 1 m/s^2.
fn moved_mass(cfg: &Config, payload: f64) -> f64 {
    let mut cfg = cfg.clone();
    cfg.set("mass.payload_kg", payload.into()).unwrap();
    let machine = (find("single-axis").unwrap().build)(&cfg).unwrap();
    let (mut still, mut moving) = ([0.0], [0.0]);
    machine.feedforward_torque(&[0.5], &[0.0], &mut still);
    machine.feedforward_torque(&[0.5], &[1.0], &mut moving);
    (moving[0] - still[0]) * 250.0
}

/// What the holding brake takes by slipping is all the energy there is to take: lying, m v^2 / 2 of what moves (about 11 kg at
/// 1 m/s, 6 J); upright what the 4 + 2 kg give on the way down as well, 6 * 9.80665 * d for the d the stop travels, and
/// less it on the way up. It is judged against ratings.brake_max_work_j where the config has it, else said to be unjudged.
#[test]
fn a_brake_s_work_is_the_energy_it_stops() {
    let entry = find("single-axis").unwrap();
    let zero = sim_components::StopCategory::Zero;
    for incline in [0.0f64, 90.0] {
        let mut cfg = braked_alone(entry.config());
        cfg.set("geometry.incline_deg", incline.into()).unwrap();
        let mass = moved_mass(&cfg, 2.0);
        let study = sim_components::stop::study(entry, &cfg, zero, 0).unwrap();
        for stop in &study.stops {
            let (v, d) = (stop.trigger_rates[0], stop.tool_distance);
            let hand = 0.5 * mass * v * v - 6.0 * 9.80665 * incline.to_radians().sin() * d * v.signum();
            let work = stop.brake_work[0].unwrap();
            assert!(
                v.abs() > 0.7 && (work - hand).abs() < 0.01 * hand,
                "{incline}: {work} J, by hand {hand}: {stop:?}"
            );
        }
        let most = study.stops.iter().map(|s| s.brake_work[0].unwrap()).fold(0.0, f64::max);
        assert!(study.verdicts.iter().all(|v| v.check != "brake-work"));
        let found = |cfg: &Config| sim_components::stop::findings(entry, cfg, zero, 0, false).unwrap();
        let bare = found(&cfg);
        let row = bare.rows.iter().find(|r| r.quantity == "stop_brake_work").unwrap();
        assert_eq!((row.value, row.limit, row.ok), (most, None, None));
        let note = |f: &Findings, key: &str| f.notes.iter().find(|n| n.0 == key).map(|n| n.1.clone());
        assert_eq!(note(&bare, "stop-no-brake-work-limit").as_deref(), Some("m"), "{}", bare.csv());
        assert_eq!(note(&bare, "stop-brake-delay-counted").as_deref(), Some("brake.engage_delay_s = 0.03"));
        for (share, ok) in [(1.01, true), (0.99, false)] {
            set_config_text(entry, &mut cfg, &format!("ratings.brake_max_work_j = {}", share * most)).unwrap();
            let judged = found(&cfg);
            let row = judged.rows.iter().find(|r| r.quantity == "stop_brake_work").unwrap();
            assert_eq!((row.value, row.ok), (most, Some(ok)), "{}", judged.csv());
            assert_eq!(note(&judged, "stop-no-brake-work-limit"), None);
        }
    }
}

/// A brake without a delay is counted as holding at once, and the study says that it lacks one; an axis without a brake has
/// neither to say. The switch on is the config's own word: nothing to say either.
#[test]
fn a_stop_says_what_it_takes_for_the_brake_s_delay() {
    let entry = find("single-axis").unwrap();
    let said = |texts: &[&str]| {
        let mut cfg = braked_alone(entry.config());
        texts.iter().for_each(|text| set_config_text(entry, &mut cfg, text).unwrap());
        sim_components::stop::with_brake_delay(entry, &cfg).unwrap().1
    };
    assert_eq!(
        said(&["brake.engage_delay_s = 0.0"]),
        Some(("stop-brake-no-delay", "brake.engage_delay_s".to_string()))
    );
    assert_eq!(said(&["effects.holding_brake = false"]), None);
    assert_eq!(said(&["effects.brake_delay = true"]), None);
}

/// The single axis stopped by its holding brake alone (category 0, every loss off): M = 3.3 N m on the motor is 3.3 * 5 / 0.02 =
/// 825 N on the carriage. Moved: 4 kg + 2 kg + ((8.53e-5 + the belt's and pulleys' share) kg m^2) * (5 / 0.02)^2, taken here
/// from the model's own inertia for the config's and for the heaviest payload. The worst within the bounds is the heaviest
/// payload, 4 kg, and carriage, 6 kg (as heavy as 6 kg of payload on the carriage of 4), with the brake at 0.8 of its torque and the longest delay, 60 ms in place of 30: t = delay + (v - 0.01) m / F.
/// The switch effects.brake_delay is off, as shipped: a stop takes the delay all the same, and says so.
#[test]
fn the_worst_stop_is_the_heaviest_with_the_weakest_and_slowest_brake() {
    let entry = find("single-axis").unwrap();
    let cfg = braked_alone(bounded(entry, "mass.payload_kg = [1.0, 4.0]"));
    let zero = sim_components::StopCategory::Zero;
    let nominal = sim_components::stop::study(entry, &cfg, zero, 0).unwrap();
    let case = sim_components::stop::worst_case(entry, &cfg, zero, 0, &nominal).unwrap();
    assert_eq!(case.longest.time, case.time);
    assert_eq!(case.farthest.tool_distance, case.distance);
    assert!((case.longest.trigger_rates[0].abs() - 1.).abs() < 0.01);
    assert_eq!(case.longest.held_share, 1.);
    assert!((case.longest.brake_after.unwrap() - 0.06).abs() < 0.0001);
    let mass = |payload: f64| moved_mass(&cfg, payload);
    assert!(mass(2.0) > 11.331 && mass(2.0) < 11.5 && (mass(4.0) - mass(2.0) - 2.0).abs() < 1e-9, "{}", mass(2.0));
    let hand = |payload: f64, brake: f64, delay: f64| delay + 0.99 * mass(payload) / (250.0 * brake);
    let as_it_is = nominal.stops.iter().map(|s| s.time).fold(0.0, f64::max);
    assert!((as_it_is - hand(2.0, 3.3, 0.03)).abs() < 0.02 * as_it_is, "{as_it_is} {}", hand(2.0, 3.3, 0.03));
    assert!((case.time - hand(6.0, 2.64, 0.06)).abs() < 0.02 * case.time, "{case:?} {}", hand(6.0, 2.64, 0.06));
    for (path, value) in [
        ("mass.payload_kg", 4.0),
        ("mass.carriage_kg", 6.0),
        ("motor.brake_torque_nm", 2.64),
        ("brake.engage_delay_s", 0.06),
    ] {
        assert!(case.time_with.contains(&(path.to_string(), value)), "{case:?}");
    }
}

/// The spatial cable robot turned further than its cables can hold: such poses are refused, and no brake is asked for them.
/// By hand: its band ends at 10000 N / 10 = 1000 N, on the 30 mm drum behind 5:1 that is 1000 * 0.03 / 5 = 6.0 N m.
#[test]
fn a_refused_pose_asks_nothing_of_the_brakes() {
    let entry = find("cable-spatial").unwrap();
    let mut cfg = entry.config();
    for (key, turn) in [("workspace.tool_min", -0.15), ("workspace.tool_max", 0.15)] {
        let mut ends = cfg.f64s(key).unwrap();
        ends[3..].fill(turn);
        set_config_text(entry, &mut cfg, &format!("{key} = {ends:?}")).unwrap();
    }
    let mut sim = sim_components::Sim::new(entry, &cfg).unwrap();
    let held = sim_components::analysis::analyse_cycle(&mut sim).unwrap().held;
    let most = held.iter().fold(0.0, |a: f64, t| a.max(*t));
    assert!(most > 1.5 && most <= 6.0, "{held:?}");
}

/// The single axis standing upright: gravity asks (4 + 20) kg * 9.80665 * 0.0198944 m / 5 = 0.936 N m of the brake at the motor
/// (the pulley's 25 teeth of 5 mm over 2 pi), with a payload of 20 kg, and 0.234 N m with the config's 2 kg. Its brake of 1 N m is worn to 0.8 and has to hold 1.3 times the
/// load: it may carry 0.8 / 1.3 = 0.615 N m. With bounds of its own, [0.3, 1.0], 0.3 / 1.3 = 0.231 N m. Lying, nothing pulls.
/// The crane's hoist has a brake of its own, 12 N m: 0.8 * 12 / 1.3 = 7.385 N m, whatever bounds the shared one has.
#[test]
fn a_holding_brake_has_a_reserve_over_gravity() {
    let of = |entry: &MachineEntry, cfg: &Config| {
        let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, cfg).unwrap()).unwrap();
        let verdicts = sim_components::analysis::verdicts(cfg, &load).unwrap();
        verdicts.into_iter().find(|v| v.check == "brake-reserve")
    };
    let crane = find("overhead-crane").unwrap();
    assert!(crane.config().f64s("bounds.motor.brake_torque_nm").is_ok());
    let hoist = of(crane, &crane.config()).unwrap();
    assert!((hoist.limit - 0.8 * 12.0 / 1.3).abs() < 1e-9 && hoist.ok, "{hoist:?}");
    let entry = find("single-axis").unwrap();
    let judged = |mut cfg: Config, changes: &[&str]| {
        changes.iter().for_each(|text| set_config_text(entry, &mut cfg, text).unwrap());
        of(entry, &cfg)
    };
    assert_eq!(judged(entry.config(), &[]), None);
    let (up, at_motor) = ("geometry.incline_deg = 90.0", 9.80665 * 0.0198944 / 5.0);
    let light = judged(entry.config(), &[up]).unwrap();
    assert!((light.value - 6.0 * at_motor).abs() < 1e-3 && (light.limit - 0.8 / 1.3).abs() < 1e-9 && light.ok);
    let heavy = judged(entry.config(), &[up, "mass.payload_kg = 20.0"]).unwrap();
    assert!((heavy.value - 24.0 * at_motor).abs() < 2e-3 && !heavy.ok, "{heavy:?}");
    let weak = judged(bounded(entry, "motor.brake_torque_nm = [0.3, 1.0]"), &[up]).unwrap();
    assert!((weak.limit - 0.3 / 1.3).abs() < 1e-9 && !weak.ok, "{weak:?}");
}

/// Two drives with a rectifier each: what one gives back while it brakes the other cannot use. Simulated without the DC
/// link, the mean the line gives is that of each motor's own positive power, not of the two's sum; the check samples both
/// itself over the study's pass. The T-gantry's two motors turn against each other in y alone;
/// without its gearboxes' drag, which takes up most of what the braking one gives back.
#[test]
fn a_rectifier_of_its_own_takes_nothing_back() {
    let entry = find("t-gantry").unwrap();
    let mut cfg = entry.config();
    // Without the runs that settle its warmth.
    for effect in ["effects.dc_link", "effects.thermal_warm_start", "effects.gearbox_drag"] {
        cfg.set(effect, false.into()).unwrap();
    }
    let found = electrics::study(entry, &cfg, &sim_components::catalog::resolve(entry, &cfg).unwrap()).unwrap();
    let value = |q: &str| found.rows.iter().find(|r| r.quantity == q).unwrap_or_else(|| panic!("{q}")).value;
    let resistances = found.rows.iter().filter(|r| r.quantity == "motor_cable_section");
    let mut with = cfg.clone();
    // The study's own cables, 10 m each: three conductors' resistance on the model's one winding.
    let section = resistances.map(|r| r.value).fold(0.0, f64::max);
    let ohm = with.f64("motor.resistance_ohm").unwrap() + 3.0 * 0.02063 * 10.0 / section;
    with.set("motor.resistance_ohm", ohm.into()).unwrap();
    let (mut each, mut sum, mut steps) = (0.0, 0.0, 0);
    let mut sim = sim_components::Sim::new(entry, &with).unwrap();
    sim.command(sim_components::Command::StartCycle).unwrap();
    let first = sim.control.cycle_passes();
    while sim.control.cycle_passes() - first < 3 {
        let judged = sim.control.cycle_passes() - first == 2;
        sim.step();
        if judged {
            let powers = sim.control.drives.iter().map(|d| d.power);
            each += powers.clone().map(|p| p.max(0.0)).sum::<f64>();
            sum += powers.sum::<f64>().max(0.0);
            steps += 1;
        }
    }
    let line = value("supply_power") - value("drive_loss") - 200.0;
    let (each, sum) = (each / f64::from(steps), sum / f64::from(steps));
    assert!(each > 1.03 * sum, "{each} {sum}");
    assert!((line - each).abs() < 0.01 * each, "{line} {each} {sum}");
}

/// The rows of a study with bands: what the config has lies between the lowest and the highest, a time the config gives is
/// not varied while one left to the defaults lies within their bounds (10 to 30 ms), and the same seed gives the same band.
#[test]
fn an_unrated_stop_in_a_sample_cannot_confirm_the_nominal_rating() {
    use sim_components::{finding::Finding, practice::banded};
    let cfg = bounded(find("single-axis").unwrap(), "mass.payload_kg = [1.0, 3.0]");
    let trial = |value: f64, known: bool| {
        let mut findings = Findings::new("stop-title");
        let row = Finding::new("stop_gearbox_peak", "m", value, "N m");
        findings.rows.push(if known { row.at_most(22.5) } else { row });
        findings
    };
    for (value, wanted) in [(21., None), (23., Some(false))] {
        let out = banded(trial(value, true), &cfg, 2, 1, |_| Ok(trial(20., false))).unwrap();
        assert_eq!(out.rows[0].ok, wanted);
    }
}

#[test]
fn bands_hold_what_the_config_gives() {
    let entry = find("single-axis").unwrap();
    let mut cfg = bounded(entry, "mass.payload_kg = [1.0, 3.0]");
    // Without the runs that settle its warmth.
    cfg.set("effects.thermal_warm_start", false.into()).unwrap();
    let how = How { stops: 0, worst: false, samples: 4, seed: 3 };
    for what in [Study::Safety, Study::Stop(None), Study::Electrics, Study::Networks] {
        let found = study(entry, &cfg, &cfg, what, how).unwrap();
        let wide = found.rows.iter().filter(|r| r.band.is_some_and(|b| b[1] > b[0])).count();
        assert!(wide > 2, "{what:?}: {}", found.csv());
        for r in &found.rows {
            let [low, high] = r.band.unwrap_or_else(|| panic!("{r:?}"));
            assert!(low <= r.value && r.value <= high, "{r:?}");
        }
        assert!(found.notes.iter().any(|n| n.0 == "practice-banded" && n.1 == "4"));
    }
    set_config_text(entry, &mut cfg, "safety.controller_response_s = 0.02").unwrap();
    let safety = study(entry, &cfg, &cfg, Study::Safety, how).unwrap();
    assert_eq!(safety, study(entry, &cfg, &cfg, Study::Safety, how).unwrap());
    let band = |quantity: &str| safety.get(quantity, "").unwrap().band.unwrap();
    let [low, high] = band("device_response");
    assert!((0.01..0.015).contains(&low) && high > 0.015 && high <= 0.03, "{low} {high}");
    assert_eq!(band("controller_response"), [0.02, 0.02]);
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
                let found = networks::study(entry, &cfg, &cfg).unwrap_or_else(|e| panic!("{}: {e:?}", entry.id));
                assert!(found.get("link_lowest", "cycle").unwrap().value > 0.0, "{}: {}", entry.id, found.csv());
            });
        }
    });
}

/// The supply networks of the single axis. By hand, with a 10 A supply that holds up for 15 ms: controller 2 A, a drive
/// 1.2 A, a brake held open 0.35 A, the gripper's valve 0.1 A and the rest 1 A are 4.65 A, so it holds for 15 ms * 10 / 4.65 =
/// 32.26 ms, and a buffer of 1 s is added to it. As the brake opens it takes 1.2 A in place of 0.35: 5.5 A. The guided
/// stop takes longer than 32 ms: without the buffer the brake falls in on the way.
#[test]
fn networks_hold_the_24_v_for_what_the_supply_stores() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    set_config_text(entry, &mut cfg, "supply_24v.rated_current_a = 10.0").unwrap();
    let bare = networks::study(entry, &cfg, &cfg).unwrap();
    let of = |found: &Findings, quantity: &str| found.get(quantity, "").unwrap_or_else(|| panic!("{quantity}")).clone();
    assert!((of(&bare, "hold_up_24v").value - 0.15 / 4.65).abs() < 1e-9, "{}", bare.csv());
    assert!((of(&bare, "supply_24v_peak").value - 5.5).abs() < 1e-9);
    assert_eq!(of(&bare, "hold_up_24v").ok, Some(false), "{}", bare.csv());
    assert_eq!(of(&bare, "brake_closes_at").ok, Some(false), "{}", bare.csv());
    set_config_text(entry, &mut cfg, "supply_24v.buffer_s = 1.0").unwrap();
    let buffered = networks::study(entry, &cfg, &cfg).unwrap();
    assert!((of(&buffered, "hold_up_24v").value - 1.0 - 0.15 / 4.65).abs() < 1e-9);
    assert_eq!(of(&buffered, "hold_up_24v").ok, Some(true), "{}", buffered.csv());
    assert_eq!(of(&buffered, "brake_closes_at").ok, Some(true), "{}", buffered.csv());
}

/// The dip of IEC 60204-1 leaves the single axis running; without mains for a second every drive switches off, at the
/// voltage the config gives.
#[test]
fn networks_carry_a_machine_through_a_dip_or_switch_it_off() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    let short = networks::study(entry, &cfg, &cfg).unwrap();
    assert_eq!(short.get("dip_runs_on", "").unwrap().value, 100.0, "{}", short.csv());
    // Without voltage no torque, also where the config leaves the limit out.
    let gone = ["mains.dip_share = 0.0", "mains.dip_s = 1.0", "effects.voltage_limit = false"];
    for text in gone.into_iter().chain(["ratings.dc_link_undervoltage_v = 120.0", "supply_24v.buffer_s = 5.0"]) {
        set_config_text(entry, &mut cfg, text).unwrap();
    }
    let long = networks::study(entry, &cfg, &cfg).unwrap();
    let lowest = long.get("link_lowest", "dip").unwrap();
    assert!(lowest.limit == Some(120.0) && lowest.ok == Some(false), "{}", long.csv());
    assert!(long.get("dip_runs_on", "").unwrap().value < 100.0, "{}", long.csv());
    assert!(long.get("ride_through", "").unwrap().value < 1.0, "{}", long.csv());
    assert!(long.get("dip_tool_off", "").unwrap().value > 0.0, "{}", long.csv());
    // A dip without end would run without end.
    set_config_text(entry, &mut cfg, "mains.dip_s = 1e9").unwrap();
    assert!(networks::study(entry, &cfg, &cfg).is_err());
}

/// By hand: 30 m of 0.5 mm^2 are 2.476 ohm out and back, a brake of 1.2 A is a coil of 20 ohm: of 24 V less 3 % it gets 23.28 *
/// 20 / 22.476 = 20.72 V. Below the 21.6 V its data hold for it opens late, and the axis starts against it.
#[test]
fn networks_show_the_brake_that_a_long_cable_opens_late() {
    let entry = find("single-axis").unwrap();
    let mut cfg = entry.config();
    set_config_text(entry, &mut cfg, "wiring.motor_cable_length_m = 30.0").unwrap();
    set_config_text(entry, &mut cfg, "supply_24v.brake_core_mm2 = 0.5").unwrap();
    let found = networks::study(entry, &cfg, &cfg).unwrap();
    let motor = (entry.build)(&cfg).unwrap().motors()[0].id;
    let volts = found.get("brake_voltage", motor).unwrap();
    assert!((volts.value - 20.715).abs() < 0.01 && volts.ok == Some(false), "{}", found.csv());
    assert_eq!(found.get("brake_opens_after", motor).unwrap().ok, Some(false));
    assert!(found.get("torque_against_brake", "").unwrap().value > 0.0, "{}", found.csv());
}

/// A winder turns on past the study's horizon: such a stop gives no distance, not the least one of the formula, and a
/// device mounted at 0.15 m does not pass.
#[test]
fn a_stop_that_does_not_end_gives_no_distance() {
    let entry = find("winder").unwrap();
    let mut cfg = entry.config();
    set_config_text(entry, &mut cfg, "safety.distance_m = 0.15").unwrap();
    let found = safety::study(entry, &cfg, 3, true).unwrap();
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
    let mut renamed = fit.clone();
    renamed.time.iter_mut().for_each(|t| *t += 1.);
    assert!(
        matches!(evaluate(entry, &cfg, &fit, &[("renamed".into(), renamed)]),Err(e) if e.key=="error-measure-duplicate")
    );
    let mut short = check.clone();
    short.motors[0].torque.pop();
    assert!(matches!(evaluate(entry, &cfg, &fit, &[("short".into(), short)]),Err(e) if e.key=="error-trace-shape"));
    let matched = evaluate(entry, &cfg, &fit, &[("check".into(), check.clone())]).unwrap();
    let value = |q: &str, of: &str| matched.findings.get(q, of).unwrap().value;
    let (before, after) = (value("torque_off_before", "check m"), value("torque_off_after", "check m"));
    // A fixed transmission reflects carriage mass and rotor inertia into
    // proportional acceleration torques. No single run can separate them.
    let pair = matched.findings.rows.iter().find(|r| {
        r.quantity == "sensitivity_cosine" && r.of.contains("rotor_inertia") && r.of.contains("mass.carriage_kg")
    });
    assert!(pair.is_some_and(|r| (r.value - 1.).abs() < 1e-8), "{}", matched.findings.csv());
    let rms = value("torque_rms_residual", "check m");
    assert!((rms / value("torque_peak", "check m") * 100. - after).abs() < 1e-10);
    assert!(rms <= value("torque_peak_residual", "check m") && value("torque_bias", "check m").abs() <= rms);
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

/// Every value the worst stop is searched with builds its machine, no payload among them, and it is none or next to none.
#[test]
fn every_machine_builds_at_the_bounds_of_its_worst_stop() {
    for entry in sim_machines::MACHINES {
        let cfg = entry.config();
        for (path, low, high) in sim_components::stop::stop_bounds(entry, &cfg).unwrap() {
            for value in [low, high] {
                let mut cfg = cfg.clone();
                sim_components::analysis::set_bounded(&mut cfg, &path, value).unwrap();
                let built = (entry.build)(&cfg);
                assert!(built.is_ok(), "{}: {path} = {value}: {:?}", entry.id, built.err());
            }
            assert!(path != "mass.payload_kg" || low <= 1e-3 * cfg.f64(&path).unwrap(), "{}: {low}", entry.id);
        }
    }
}

/// A switch that is no yes or no is refused on a closed-loop stepper as on every other motor; it was read as off.
#[test]
fn a_closed_steppers_switch_must_be_one() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/stepper-servo-axis.toml");
    let entry = sim_machines::load_file(&path).unwrap();
    let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    assert!(sim_components::Sim::new(entry, &cfg).is_ok());
    let text = cfg.to_text().unwrap();
    let wrong = text.replace("field_weakening = false", "field_weakening = \"yes\"");
    assert_ne!(text, wrong);
    assert!(sim_components::Sim::new(entry, &Config::parse(&wrong).unwrap()).is_err());
}
