//! The cycle with every physical effect on (`sim_components::full_physics`), and the stability of all loops together
//! (`sim_components::mimo`) on whole machines.

mod hand;

use sim_components::analysis::{Progress, analyse_cycle, velocity_loop_margins, velocity_loop_responses, verdicts};
use sim_components::full_physics::{Kind, Off, Size, full, kind, left_out, left_out_lines, study};
use sim_components::{Sim, mimo};
use sim_core::Config;
use sim_machines::{MACHINES, find};
use std::path::{Path, PathBuf};

fn configs(dir: &Path, out: &mut Vec<PathBuf>) {
    for path in std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()) {
        if path.is_dir() {
            configs(&path, out);
        } else if path.extension().is_some_and(|e| e == "toml") {
            out.push(path);
        }
    }
}

/// A switch that a new effect brings has to be put into `effects.toml`: left out it would never be tried and nobody told.
#[test]
fn every_switch_of_every_config_is_physics_or_a_choice() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut files = Vec::new();
    for dir in ["crates", "machines", "datasets"] {
        configs(&root.join(dir), &mut files);
    }
    let mut seen = 0;
    for file in files {
        let Ok(table) = std::fs::read_to_string(&file).unwrap().parse::<toml::Table>() else { continue };
        // A fault or a wear table names switches it sets; a config has a format version.
        if !table.contains_key("format_version") {
            continue;
        }
        for switch in table.get("effects").and_then(|e| e.as_table()).into_iter().flat_map(|t| t.keys()) {
            assert!(kind(switch).is_some(), "{switch} in {}", file.display());
            seen += 1;
        }
    }
    assert!(seen > 1000, "{seen}");
}

/// What the T-gantry's results leave out, by hand, with its carriage in the middle of the beam: the sag 110.148 N * (1.3 m)^3 /
/// (48 * 93842 N m2) = 53.72 um (`the_beam_sags_under_a_central_carriage_by_f_l3_over_48_ei` with the shipped belt of 0.08 kg/m, 0.232
/// kg of it hanging on the carriage, and the shipped profile), 54 % of the settling tolerance
/// of 100 um; the drag 0.275 N m of 1.27 N m; the stiction 0.045 - 0.03 N m; the lost motion (1.454e-4 + 1.454e-4) / 2 rad at
/// each of the two pulleys of 19.8944 mm, which move the tool by r / sqrt(2) a rad each: 4.09 um. Switched on, an effect is no
/// longer named; one that is a choice never is.
#[test]
fn what_a_result_leaves_out_is_named_with_its_size() {
    let entry = find("t-gantry").unwrap();
    let mut cfg = entry.config();
    let middle = toml::toml! { segment = [{ target = [0.5, 0.25], dwell_s = 0.1, payload = true }] };
    cfg.set("cycle.segment", middle["segment"].clone()).unwrap();
    for off in ["beam_sag", "gearbox_drag", "motor_stiction", "gearbox_lost_motion"] {
        cfg.set_text(&format!("effects.{off} = false")).unwrap();
    }
    let found = left_out(entry, &cfg).unwrap();
    let size = |name: &str| found.iter().find(|l| l.effect == name).and_then(|l| l.size);
    let near = |a: f64, b: f64| assert!((a / b - 1.0).abs() < 1e-3, "{a} {b}");
    let Some(Size::Tool(sag, Some(share))) = size("beam_sag") else { panic!("{found:?}") };
    near(sag, 53.724e-6);
    near(share, 0.53724);
    let Some(Size::Tool(lost, _)) = size("gearbox_lost_motion") else { panic!("{found:?}") };
    near(lost, 2.0 * 1.454e-4 * 0.0198944 / 2f64.sqrt());
    for (name, torque) in [("gearbox_drag", 0.275), ("motor_stiction", 0.015)] {
        let Some(Size::Torque(t, false, share)) = size(name) else { panic!("{found:?}") };
        near(t, torque);
        near(share, torque / 1.27);
    }
    assert!(found.iter().all(|l| kind(l.effect) == Some(Kind::Physics)));
    let tr = sim_machines::translations("en", entry);
    assert!(left_out_lines(&found, &tr)[0].contains("53.72 µm at the tool at rest (54 % of the settling tolerance)"));
    cfg.set_text("effects.beam_sag = true").unwrap();
    assert!(left_out(entry, &cfg).unwrap().iter().all(|l| l.effect != "beam_sag"));
}

/// A cylinder's axis stands where its valve holds it, not where the motors put the tool: the lost motion of the hydraulic axis's
/// one gearbox, (1.454e-4 + 1.454e-4) / 2 rad on the pinion of 0.002 * 27 / (2 cos 19.5283 deg) = 28.6479 mm, moves the tool
/// by 4.16541 um. (With the cylinder's 0.14 m of stroke counted as play it said 140000 um.)
#[test]
fn a_cylinders_stroke_is_no_lost_motion() {
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/hydraulic-axis.toml");
    let entry = sim_machines::load_file(&file).unwrap_or_else(|e| panic!("{e}"));
    let mut cfg = entry.config();
    cfg.set_text("effects.gearbox_lost_motion = false").unwrap();
    let found = left_out(entry, &cfg).unwrap();
    let size = found.iter().find(|l| l.effect == "gearbox_lost_motion").and_then(|l| l.size);
    let Some(Size::Tool(lost, _)) = size else { panic!("{found:?}") };
    assert!((lost / 4.16541e-6 - 1.0).abs() < 1e-3, "{lost} m");
}

/// One motor on one belt: S is one number, so its peak and the margins of its one eigenvalue are the single loop's own,
/// measured there with another set of frequencies.
#[test]
fn one_loop_together_is_the_loop_alone() {
    let entry = find("single-axis").unwrap();
    let mut cfg = sim_core::testkit::by_hand(hand::config(entry));
    cfg.set_text("effects.gearbox_backlash = false").unwrap();
    let together = mimo::margins(entry, &cfg).unwrap();
    let alone = velocity_loop_margins(entry, &cfg, &[]).unwrap();
    assert_eq!(together.len(), alone.len());
    for ((_, _, all), (_, one)) in together.iter().zip(&alone) {
        let (locus, one) = (&all.loci[0], &one[0]);
        assert!(all.stable() && one.stable() && all.loci.len() == 1);
        assert!((all.sensitivity.0 / one.peak_sensitivity - 1.0).abs() < 0.01, "{all:?} {one:?}");
        assert!((locus.phase_margin_deg - one.phase_margin_deg).abs() < 0.5, "{locus:?} {one:?}");
        assert!((locus.gain_margin_db - one.gain_margin_db).abs() < 0.2, "{locus:?} {one:?}");
        // The disk of a change to both sides lies inside each of the two alone.
        assert!(all.gain_db() <= one.gain_margin_db + 0.1 && all.phase_deg() <= one.phase_margin_deg + 0.3);
    }
}

/// Every shipped machine: each effect that could not be switched on has a reason that is true. Without the one it excludes
/// it goes on, and a refused one is refused with the rest on.
#[test]
fn what_stays_off_stays_off_for_the_reason_told() {
    let builds = |entry, cfg: &Config| Sim::new(entry, cfg).is_ok();
    let mut excluded = 0;
    for entry in MACHINES.iter().copied() {
        let cfg = entry.config();
        let all = full(entry, &cfg).unwrap();
        assert!(builds(entry, &all.config), "{}", entry.id);
        assert!(all.on.iter().all(|e| all.config.bool(&format!("effects.{e}")) == Ok(true)), "{}", entry.id);
        for (name, why) in &all.off {
            let mut trial = all.config.clone();
            trial.set(&format!("effects.{name}"), true.into()).unwrap();
            assert!(!builds(entry, &trial), "{}: {name}", entry.id);
            if let Off::Excluded(other) = why {
                trial.set(&format!("effects.{other}"), false.into()).unwrap();
                assert!(builds(entry, &trial), "{}: {name} / {other}", entry.id);
                excluded += 1;
            }
        }
    }
    assert!(excluded > 0);
}

/// The study's two columns are the verdicts of the config and of the full one, run here on their own; the effects come
/// ranked; a value that is missing is named, and what is a choice stays as it was. A verdict that turned is marked, one that
/// did not is not.
#[test]
fn the_study_sets_the_cycle_against_the_full_one() {
    let entry = find("single-axis").unwrap();
    let cfg = entry.config();
    let found = study(entry, &cfg, &["belt.damping_time_s"]).unwrap();
    let all = full(entry, &cfg).unwrap();
    let judged = |cfg: &Config| {
        let mut sim = Sim::new(entry, cfg).unwrap();
        let load = analyse_cycle(&mut sim).unwrap();
        (verdicts(cfg, &load).unwrap(), [load.duration, load.path_error_rms, load.motors[0].rms_torque])
    };
    let ((before, was), (after, now)) = (judged(&cfg), judged(&all.config));
    let motor = (entry.build)(&cfg).unwrap().motors()[0].id;
    let figures = [("full_cycle_time", ""), ("full_path_error_rms", ""), ("full_rms_torque", motor)];
    for (((quantity, of), was), now) in figures.into_iter().zip(was).zip(now) {
        let row = found.get(quantity, of).unwrap();
        assert_eq!((row.before, row.value), (Some(was), now), "{quantity}");
    }
    assert!(before.iter().zip(&after).any(|(a, b)| a.value != b.value));
    for v in &after {
        let row = found.rows.iter().find(|r| r.check && r.quantity == v.check).unwrap();
        assert!(row.value == v.value && row.ok == Some(v.ok), "{}", v.check);
        let was = before.iter().find(|b| b.check == v.check);
        assert_eq!(row.before, was.map(|b| b.value), "{}", v.check);
        let turned = match was.map(|b| b.ok) {
            None => "full-new",
            Some(was) if was == v.ok => "",
            Some(true) => "full-fails-now",
            Some(false) => "full-passes-now",
        };
        assert_eq!(row.note, turned, "{}", v.check);
    }
    let shares: Vec<f64> = found.rows.iter().filter(|r| r.quantity == "full_effect_share").map(|r| r.value).collect();
    assert_eq!(shares.len(), all.on.len());
    assert!(shares.windows(2).all(|w| w[0].abs() >= w[1].abs()) && shares[0] != 0.0, "{shares:?}");
    for (path, value) in cfg.leaves().iter().filter(|(p, _)| p.starts_with("effects.")) {
        if kind(&path["effects.".len()..]) == Some(Kind::Choice) {
            assert_eq!(all.config.get(path), Ok(value), "{path}");
        }
    }
    let told = |key: &str, part: &str| found.notes.iter().any(|(k, detail)| *k == key && detail.contains(part));
    let on = all.on.contains(&"belt_material_damping");
    assert_eq!(told("full-note-estimates", "belt.damping_time_s"), on, "{:?}", found.notes);
}

/// Coupled motors: a change in one loop alone is one of the changes the disk margin covers, so it is never larger than
/// 1 / max |S_jj - 1/2| of any loop alone.
#[test]
fn coupled_loops_have_no_more_margin_than_each_alone() {
    let entry = find("t-gantry").unwrap();
    let cfg = entry.config();
    let alone = velocity_loop_responses(entry, std::slice::from_ref(&cfg), &Progress::default()).unwrap();
    let least = alone.iter().flatten().flatten().filter(|p| p.sensitivity.is_finite()).map(|p| {
        // S - 1/2 = (1 - L) / (2 (1 + L)).
        let size = |re: f64, im: f64| re.hypot(im);
        2.0 * size(1.0 + p.re, p.im) / size(1.0 - p.re, p.im)
    });
    let least = least.fold(f64::INFINITY, f64::min);
    let together = mimo::margins(entry, &cfg).unwrap();
    assert!(together.iter().all(|(_, _, t)| t.stable() && t.loci.len() == 2));
    let disk = together.iter().map(|(_, _, t)| t.disk.0).fold(f64::INFINITY, f64::min);
    assert!(disk > 0.0 && disk <= least * 1.02, "{disk} {least}");
}

/// A cutting force set while its switch is off does nothing to the cycle: said first, and gone once the switch is on.
#[test]
fn a_cutting_force_without_its_switch_is_named() {
    let entry = sim_machines::find("t-gantry").unwrap();
    let named = |edits: &[&str]| {
        let mut cfg = entry.config();
        edits.iter().for_each(|e| sim_components::set_config_text(entry, &mut cfg, e).unwrap());
        let all = left_out(entry, &cfg).unwrap();
        all.iter().position(|l| l.effect == "process_force")
    };
    let force = "process.force_tangential_n = 100.0";
    assert_eq!(named(&[]), None);
    assert_eq!(named(&[force]), Some(0));
    assert_eq!(named(&[force, "effects.process_force = true"]), None);
}
