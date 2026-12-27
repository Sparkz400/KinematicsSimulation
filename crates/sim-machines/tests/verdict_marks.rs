//! What the shipped machines' verdicts say beside their figures (`sim_components::marks`): where each limit comes from,
//! and what the config asks for that was not judged.

use sim_components::analysis::Verdict;
use sim_components::marks::{Origins, Source};
use sim_core::{Config, MachineEntry};
use sim_machines::MACHINES;

fn entry(id: &str) -> &'static MachineEntry {
    MACHINES.iter().copied().find(|e| e.id == id).unwrap()
}

/// The origins of the machine's shipped config, as `sim-cli verdicts` reads them.
fn origins(entry: &MachineEntry) -> (Origins, Config) {
    let named = entry.config();
    let resolved = sim_components::catalog::resolve(entry, &named).unwrap();
    (Origins::new(entry, entry.default_config, &named, &resolved).unwrap(), resolved)
}

fn source(entry: &MachineEntry, check: &'static str, motor: Option<usize>, limit: f64) -> Source {
    let (origins, resolved) = origins(entry);
    let machine = (entry.build)(&resolved).unwrap();
    let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
    origins.verdict(&Verdict { check, motor, value: 0.0, limit, ok: true }, &ids)
}

/// A machine's own check named no key, so its source was found by matching its limit against every rating's value: the
/// winder's torque at the full roll, whose limit is `drive.peak_torque_nm` ("[catalogue] 1FK2206-2AF at 400 V: 18 N m
/// maximum"), read "not stated", no rating being 18. Each check now names the values its limit comes from; a limit fixed
/// by what the check is (no slack at all) names none.
#[test]
fn a_machines_own_check_takes_the_source_of_the_values_its_limit_comes_from() {
    let winder = entry("winder");
    assert_eq!(source(winder, "torque-at-full-roll", Some(0), 18.0), Source::Catalogue);
    // The least web tension that keeps it flat: "[chosen] what the film may carry ... and the least tension".
    assert_eq!(source(winder, "web-slack", None, 1.0), Source::Chosen);
    assert_eq!(source(entry("overhead-crane"), "rope-min-tension", Some(2), 0.0), Source::Fixed);
}

/// Every key a machine's own check names is a value of its config (or of its motor's, or a number written in its
/// `[machine]`), and only a check whose limit is a fixed share or zero names none.
#[test]
fn every_own_check_names_values_of_its_config() {
    for entry in MACHINES {
        let resolved = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
        let machine = (entry.build)(&resolved).unwrap();
        for check in machine.rating_checks() {
            let seen = match check.motor {
                Some(k) => sim_components::catalog::motor_config(&resolved, machine.motors()[k].id).unwrap(),
                None => resolved.clone(),
            };
            for key in &check.limit_keys {
                assert!(
                    seen.get(key).is_ok() || key.starts_with("machine."),
                    "{}: {} names {key}",
                    entry.id,
                    check.check
                );
            }
            assert!(
                !check.limit_keys.is_empty() || check.limit == 0.0 || check.limit == 1.0,
                "{}: {} has the limit {} and names no value",
                entry.id,
                check.check,
                check.limit
            );
        }
    }
}

/// A machine file gives its screws and racks tables of its own names (`[screw_z]`, `[rack_x]`), and its checks named
/// `screw.` and `rack.`: until 27 December 2026 24 limits of the shipped files read "not stated" beside their tag.
#[test]
fn the_checks_of_a_machine_file_find_the_source_of_their_limits() {
    let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let mut seen = 0;
    for file in std::fs::read_dir(folder).unwrap().map(|f| f.unwrap().path()) {
        if file.extension().is_none_or(|e| e != "toml") {
            continue;
        }
        let entry = sim_machines::load_file(&file).unwrap();
        let (origins, resolved) = origins(entry);
        let machine = (entry.build)(&resolved).unwrap();
        let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
        for check in machine.rating_checks().iter().filter(|c| !c.limit_keys.is_empty()) {
            let v = Verdict { check: check.check, motor: check.motor, value: 0.0, limit: check.limit, ok: true };
            assert_ne!(origins.verdict(&v, &ids), Source::NotStated, "{}: {:?}", entry.id, check.limit_keys);
            seen += 1;
        }
    }
    assert!(seen > 24, "{seen}");
}

/// A catalogue gearbox whose row prints no thermal input speed n1N (Siemens' NRK) leaves the config's, the old
/// gearbox's ("[catalogue] WITTENSTEIN SP+ 100 MF ... 3100 r/min" on the delta picker), to judge the new one
/// (`gearbox-ratings-kept`). The maximum input speed and the radial load read "estimate" then; n1N read "catalogue".
#[test]
fn a_thermal_input_speed_kept_from_the_old_gearbox_is_an_estimate() {
    let entry = entry("delta-d3");
    let mut named = entry.config();
    named.set_text("parts.gearbox = \"NRK070-04-5\"").unwrap();
    let resolved = sim_components::catalog::resolve(entry, &named).unwrap();
    let origins = Origins::new(entry, entry.default_config, &named, &resolved).unwrap();
    assert_eq!(resolved.f64("ratings.gearbox_rated_input_speed_rpm").unwrap(), 3100.0);
    assert_eq!(origins.source("ratings.gearbox_rated_input_speed_rpm"), Source::Estimate);
    assert_eq!(origins.source("ratings.gearbox_max_input_speed_rpm"), Source::Estimate);
}

/// The single axis's config without its comments, as a user's own file may be: "motor-peak" rests on values no tag
/// names (in the shipped file on what follows from its 1FK2104-4AF). `on_estimates`, which names the checks a run of the bands would
/// test (the `--bands` hint, the report, MCP's `on_estimates`), took only estimates and placeholders, and left it out.
#[test]
fn a_check_on_values_no_tag_names_is_among_those_the_bands_would_test() {
    let entry = entry("single-axis");
    let (shipped, resolved) = origins(entry);
    let bare: Vec<&str> = entry.default_config.lines().map(|l| l.split('#').next().unwrap()).collect();
    let origins = Origins::new(entry, &bare.join("\n"), &entry.config(), &resolved).unwrap();
    let machine = (entry.build)(&resolved).unwrap();
    let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
    let peak = Verdict { check: "motor-peak", motor: Some(0), value: 0.5, limit: 1.0, ok: true };
    assert_eq!(shipped.verdict(&peak, &ids), Source::Derived);
    assert_eq!(origins.verdict(&peak, &ids), Source::NotStated);
    assert_eq!(sim_components::marks::on_estimates(&origins, &ids, [&peak]), ["motor-peak"]);
}

/// The rotary table's gear is a strain wave gear, whose life "strain-wave-life" judges; the error stream also said
/// "gearbox-life: not judged: needs ratings.gearbox_reference_speed_rpm", the planetary's check it has no use for.
#[test]
fn a_strain_wave_gears_life_is_not_listed_as_a_gearbox_life_not_judged() {
    let entry = entry("rotary-table");
    let (_, resolved) = origins(entry);
    let machine = (entry.build)(&resolved).unwrap();
    let motors: Vec<Option<usize>> =
        machine.rating_checks().iter().filter(|c| c.check == "strain-wave-life").map(|c| c.motor).collect();
    assert!(!motors.is_empty());
    let unjudged = sim_components::marks::not_judged(entry, &resolved, []).unwrap();
    assert!(!unjudged.iter().any(|n| n.check == "gearbox-life" && motors.contains(&n.motor)), "{unjudged:?}");
}

/// `not_judged` lists a check only where the config has a value of its limit ("a check none of whose ratings the config
/// has is not listed"); it listed "self-collision" whatever the config. A config without `profile.min_clearance_m` (one
/// `not_judged` is given without being run, as from Python) does not ask for it.
#[test]
fn self_collision_is_not_listed_where_the_config_has_no_clearance() {
    let entry = entry("screw-axis");
    let (_, resolved) = origins(entry);
    let listed = |cfg: &Config| {
        sim_components::marks::not_judged(entry, cfg, []).unwrap().iter().any(|n| n.check == "self-collision")
    };
    assert!(listed(&resolved), "the screw axis has no two parts to compare");
    let text: String =
        entry.default_config.lines().filter(|l| !l.starts_with("min_clearance_m")).collect::<Vec<_>>().join("\n");
    let without = sim_components::catalog::resolve(entry, &Config::parse(&text).unwrap()).unwrap();
    assert!(without.get("profile.min_clearance_m").is_err());
    assert!(!listed(&without));
}

/// A comment's tag carries over to the keys below it, up to a blank line or the next comment: the required life read
/// "estimate" under the line module's "[catalogue] ...; its efficiency [estimate]", or "not stated" (the single axis),
/// the 820 V trip level the braking resistor's "[estimate]", and the stall current, the rated current where the motor is
/// an estimate, "[catalogue]". In every shipped config the required life is now marked a requirement, the trip level
/// catalogue, and a stall current that is the rated current in place of a named motor's an estimate.
#[test]
fn every_shipped_config_gives_its_requirement_trip_level_and_stall_current_their_own_tag() {
    fn tomls(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
        for e in std::fs::read_dir(dir).unwrap().map(Result::unwrap) {
            let path = e.path();
            let name = e.file_name().to_string_lossy().to_string();
            if path.is_dir() && !["target", "tests", "src", "reference", "urdf"].contains(&name.as_str()) {
                tomls(&path, out);
            } else if name.ends_with(".toml") && !["Cargo.toml", "dataset.toml", "map.toml"].contains(&name.as_str()) {
                out.push(path);
            }
        }
    }
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut files = Vec::new();
    for dir in ["crates", "machines", "datasets"] {
        tomls(&root.join(dir), &mut files);
    }
    let mut seen = 0;
    for file in files {
        let text = std::fs::read_to_string(&file).unwrap();
        let has = |line: &str| text.lines().any(|l| l.starts_with(line));
        let tags = sim_components::report::sources(&text);
        let source = |key: &str| tags.get(key).map_or(Source::NotStated, |t| Source::of_tag(t));
        if has("required_life_h") {
            seen += 1;
            assert_eq!(source("ratings.required_life_h"), Source::Fixed, "{}", file.display());
            assert_eq!(source("ratings.bearing_reliability_percent"), Source::Fixed, "{}", file.display());
        }
        // The S210's and S120's trip level; the induction lift's drive is no maker's, its level an estimate.
        if has("dc_link_overvoltage_v = 820.0") {
            let taken = file.ends_with("induction-lift.toml");
            let expected = if taken { Source::Estimate } else { Source::Catalogue };
            assert_eq!(source("ratings.dc_link_overvoltage_v"), expected, "{}", file.display());
        }
        // The rated current standing in for the stall current of a motor named in [parts] (the hexapod's own motor
        // states its stall current from the catalogue, which equals its rated current).
        if text.contains("a motor named in [parts] brings its") {
            let value = |key: &str| {
                let line = text.lines().find_map(|l| l.strip_prefix(key));
                line.map(|l| l.split('#').next().unwrap_or(l).trim())
            };
            assert_eq!(value("stall_current_a ="), value("rated_current_a ="), "{}", file.display());
            assert_eq!(source("motor.stall_current_a"), Source::Estimate, "{}", file.display());
        }
    }
    assert_eq!(seen, 82, "configs with a required life");
}

/// The vertical induction lift's guide carries no load in the model: its axis runs along the weight and there is no
/// overhang, so the guide load stayed 0 over the pass and `analyze` printed "0.000" and both guide lives "inf", and the
/// verdicts passed both. The load and the lives are not worked out: no figure, no row, and the checks are listed as
/// not judged with that reason. Laid flat (incline 0), the same guide carries the weight and is judged.
#[test]
fn a_guide_the_model_puts_no_load_across_is_not_worked_out() {
    let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/induction-lift.toml");
    let entry = sim_machines::load_file(&file).unwrap_or_else(|e| panic!("{e}"));
    let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
    let judge = |cfg: &Config| {
        let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, cfg).unwrap()).unwrap();
        let rows = sim_components::analysis::verdicts(cfg, &load).unwrap();
        let unjudged = sim_components::marks::not_judged(entry, cfg, rows.iter().map(|v| (v.check, v.motor))).unwrap();
        (load, rows, unjudged)
    };
    let (load, rows, unjudged) = judge(&cfg);
    assert!(!load.guides.is_empty() && load.guides.iter().all(|g| g.peak == 0.0), "{:?}", load.guides);
    assert_eq!(load.guide_load, None);
    assert_eq!(sim_components::analysis::guide_life_km(&cfg, &load), None);
    assert_eq!(sim_components::analysis::guide_life_h(&cfg, &load), None);
    assert!(!rows.iter().any(|v| v.check.starts_with("guide-")), "{rows:?}");
    for check in ["guide-load", "guide-life"] {
        assert!(unjudged.iter().any(|n| n.check == check && n.reason == "not-judged-no-guide-load"), "{unjudged:?}");
    }

    let mut flat = cfg.clone();
    flat.set_text("geometry.incline_deg = 0.0").unwrap();
    let (load, rows, unjudged) = judge(&flat);
    let peak = load.guide_load.map(|(peak, _)| peak).unwrap();
    assert!(peak > 100.0, "{peak} N");
    assert!(rows.iter().any(|v| v.check == "guide-load") && rows.iter().any(|v| v.check == "guide-life"));
    assert!(!unjudged.iter().any(|n| n.check.starts_with("guide-")), "{unjudged:?}");
    // A guide-load row means a guide is loaded: a guide life missing beside it is not for want of load.
    let unjudged = sim_components::marks::not_judged(entry, &cfg, [("guide-load", None)]).unwrap();
    assert!(!unjudged.iter().any(|n| n.reason == "not-judged-no-guide-load"), "{unjudged:?}");
}

/// Rods that pull 30 mm beside their guide's centre put moments on it: rated (as shipped) they are in the guide's load, and
/// without a rating the list says which are missing. Through the centre nothing is missing.
#[test]
fn guide_moments_without_a_rating_are_named() {
    let entry = sim_machines::find("delta-linear").unwrap();
    let named = |offset: &str, rated: bool| {
        let mut cfg = entry.config();
        cfg.set_text(&format!("geometry.rod_joint_outward_m = {offset}")).unwrap();
        if !rated {
            let text = cfg.to_text().unwrap();
            let kept: Vec<&str> = text.lines().filter(|l| !l.starts_with("guide_moment_")).collect();
            cfg = sim_core::Config::parse(&kept.join("\n")).unwrap();
        }
        let list =
            sim_components::marks::not_judged(entry, &cfg, [("guide-load", None), ("guide-life", None)]).unwrap();
        list.into_iter().find(|n| n.check == "guide-load").map(|n| n.detail)
    };
    let missing = "ratings.guide_moment_x_nm, ratings.guide_moment_y_nm, ratings.guide_moment_z_nm";
    assert_eq!(named("0.03", false).as_deref(), Some(missing));
    assert_eq!((named("0.03", true), named("0.0", false)), (None, None));
}

/// A rated gearbox is judged: every motor whose gearbox has a highest torque reports what its gearbox gives
/// (`gearbox.<id>.output_torque`), or the check "gearbox-peak" would be left out without a word (the crane's and the
/// cable robots' were until 27 December 2026). At rest the crane's hoist gives the load's weight on its drum.
#[test]
fn every_rated_gearbox_reports_its_torque() {
    let mut left = Vec::new();
    for entry in sim_machines::MACHINES {
        let cfg = entry.config();
        let machine = (entry.build)(&cfg).unwrap();
        let signals = machine.signal_infos();
        for motor in machine.motors() {
            let own = sim_components::catalog::motor_config(&cfg, motor.id).unwrap();
            let id = format!("gearbox.{}.output_torque", motor.id);
            // (A ratio of 1 is a coupling, which takes the shared rating with it but is no gearbox.)
            if own.f64("gearbox.ratio").is_ok_and(|ratio| ratio != 1.0)
                && own.f64("ratings.gearbox_max_torque_nm").is_ok()
                && !signals.iter().any(|s| s.id == id)
            {
                left.push(format!("{}: {}", entry.id, motor.id));
            }
        }
    }
    assert!(left.is_empty(), "{left:?}");
}

/// Each bound alone is a machine that can be built: one that is not (a planar motor's torque constant at its highest
/// current above the one at rest, `set_bounded`) took the whole study of the bounds down with it.
#[test]
fn every_bound_of_every_machine_can_be_built() {
    let mut refused = Vec::new();
    for entry in MACHINES {
        let cfg = entry.config();
        for (path, low, high) in sim_components::analysis::bounds(&cfg).unwrap() {
            for value in [low, high] {
                let mut at = cfg.clone();
                sim_components::analysis::set_bounded(&mut at, &path, value).unwrap();
                if let Err(e) = sim_components::Sim::new(entry, &at) {
                    refused.push(format!("{}: {path} = {value}: {e:?}", entry.id));
                }
            }
        }
    }
    assert!(refused.is_empty(), "{refused:#?}");
}
