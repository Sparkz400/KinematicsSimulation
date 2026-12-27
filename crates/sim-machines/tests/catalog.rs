//! The component catalogue in `catalog/` as the simulator uses it: parts by name, the searches, and configs built from
//! it. The data itself (physics and agreement between documents) is checked by the catalogue's validator, `catalog/tools/catalog.py validate`.

mod hand;

use std::fs;
use std::path::{Path, PathBuf};

fn catalog() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../catalog")
}

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs()
}

/// The rows of a catalogue CSV as (column name -> text) lookups; lines starting with '#' are notes.
fn csv(path: &str) -> Vec<std::collections::HashMap<String, String>> {
    let text = fs::read_to_string(catalog().join(path)).unwrap();
    let mut lines = text.lines().filter(|l| !l.starts_with('#'));
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    lines
        .map(|line| {
            let fields: Vec<&str> = line.split(',').collect();
            assert_eq!(fields.len(), header.len(), "{path}: {line}");
            header.iter().zip(fields).map(|(h, f)| (h.to_string(), f.to_string())).collect()
        })
        .collect()
}

/// The real-machine config runs its cycle inside every limit the simulator judges so far.
#[test]
fn exct_30_cycle_stays_within_motor_and_belt_limits() {
    let cfg = sim_core::Config::parse(machine_t_gantry::EXCT_30_CONFIG).unwrap();
    let mut sim = sim_components::Sim::new(&machine_t_gantry::ENTRY, &cfg).unwrap();
    assert!(sim.limit_violations.is_empty(), "{:?}", sim.limit_violations);
    let load = sim_components::analysis::analyse_cycle(&mut sim).unwrap();
    for motor in &load.motors {
        assert!(
            motor.utilisation < 0.8 && motor.thermal_utilisation < 0.8,
            "{} of the peak curve, {} thermal",
            motor.utilisation,
            motor.thermal_utilisation
        );
    }
    let (slackest, tightest) = load.belt_tension.unwrap();
    assert!(slackest > 0.0, "a belt section goes slack");
    assert!(tightest < 12.5 / 0.01591, "{tightest} N is more than the gantry's torque limit puts on the belt");
}

/// The motor the EXCT-30 config names gives it the values the config has by hand.
#[test]
fn a_motor_by_name_gives_the_values_of_the_hand_written_config() {
    let by_hand = sim_core::Config::parse(machine_t_gantry::EXCT_30_CONFIG).unwrap();
    let mut cfg = by_hand.clone();
    for wrong in [
        "motor.torque_constant_nm_a = 0.2",
        "motor.rated_current_a = 1.0",
        "drive.peak_torque_nm = 1.0",
        "drive.rated_torque_nm = 0.1",
        "drive.rated_speed_rad_s = 10.0",
        "motor.thermal_time_constant_s = 5.0",
    ] {
        cfg.set_text(wrong).unwrap();
    }
    // The config names its motor in [parts]; that brings the catalogue values back.
    assert_eq!(cfg.get("parts.motor").unwrap().as_str(), Some("1FK2205-4AF"));
    let mut cfg = sim_components::catalog::resolve(&machine_t_gantry::ENTRY, &cfg).unwrap();
    for path in [
        "motor.rotor_inertia_kgm2",
        "motor.torque_constant_nm_a",
        "motor.max_current_a",
        "motor.rated_current_a",
        "motor.torque_constant_at_max_current_nm_a",
        "motor.thermal_time_constant_s",
        "motor.stall_current_a",
        "drive.peak_torque_nm",
        "drive.rated_torque_nm",
        "drive.rated_speed_rad_s",
        "drive.no_load_speed_rad_s",
        "drive.bus_voltage_v",
        "ratings.braking_threshold_v",
        "ratings.dc_link_overvoltage_v",
    ] {
        assert!(
            close(cfg.f64(path).unwrap(), by_hand.f64(path).unwrap(), 2e-3),
            "{path}: {} against {} by hand",
            cfg.f64(path).unwrap(),
            by_hand.f64(path).unwrap()
        );
    }
    // The numbers of the file are the motor's own, so there is nothing to retune the velocity gain for.
    assert!(close(cfg.f64("drive.velocity_kp_nm_s_rad").unwrap(), 0.45, 1e-9));
    // The rated current is the catalogue's own, not rated torque over the static torque constant: for the
    // 1FK2204-5AK at 400 V 1.95 A, where 1.5 N m / (2.4 N m / 4.4 A) would be 2.75 A * 0.6 = 1.65 A. The one
    // row whose rated current is a misprint (3.75 A at a stall current of 2.8 A) stops 5 % above the stall current.
    for (article, supply, rated) in [("1FK2204-5AK", "400v", 1.95), ("1FT2206-2AC", "230v", 1.05 * 2.8)] {
        sim_components::catalog::apply_motor(&mut cfg, article, supply).unwrap();
        assert!(
            close(cfg.f64("motor.rated_current_a").unwrap(), rated, 1e-12),
            "{article}: {} A",
            cfg.f64("motor.rated_current_a").unwrap()
        );
    }
    // Not offered at 230 V single-phase data, and an unknown article, are refused.
    assert!(sim_components::catalog::apply_motor(&mut cfg, "1FK2205-4AF", "110v").is_err());
    assert!(sim_components::catalog::apply_motor(&mut cfg, "1FK9999-0AA", "400v").is_err());
}

/// Every shipped config whose motor is written out by hand for a catalogue motor (the one its comment names) has that
/// motor's values: naming it puts back the same stall current, torque constant, currents, thermal time constant, rotor
/// (with the holding brake where the config says so), winding (for the 1FK2 and 1FT2 the derived one) with the current
/// loop tuned for it, and the drive's torques and speeds. The linear motor's thermal time constant is not printed. The
/// peak torque is the motor's, not capped at a pulley's rating (`pulley-torque` judges that). The EXCT-30, which names
/// its motor, is `a_motor_by_name_gives_the_values_of_the_hand_written_config`'s.
#[test]
fn shipped_motor_blocks_have_their_catalogue_motors_values() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let k = "1FK2105-4AF";
    let mut blocks: Vec<(String, &str, &str, bool)> = Vec::new();
    for name in [
        "cam-indexer",
        "cam-indexer-cam",
        "disc-cam",
        "disc-cam-cam",
        "flying-saw",
        "flying-saw-cam",
        "geneva-drive",
        "geneva-drive-cam",
        "rotary-knife",
        "rotary-knife-cam",
        "slider-crank",
        "slider-crank-cam",
        "toggle-press",
        "toggle-press-cam",
        "toggle-press-screw",
        "toggle-press-screw-cam",
    ] {
        blocks.push((format!("crates/machine-crank-cam/config/{name}.toml"), "", k, true));
    }
    for name in [
        "arm",
        "arm-tool",
        "arm-on-track",
        "arm-on-track-tool",
        "arm5-tool",
        "arm7-tool",
        "belt-conveyor",
        "dual-scara",
        "palletiser",
        "rack",
        "scara",
        "scara-tool",
        "screw",
        "table",
    ] {
        blocks.push((format!("crates/machine-joint-kit/config/{name}.toml"), "", k, true));
    }
    for file in [
        "crates/machine-cable-robot/config/planar.toml",
        "crates/machine-cable-robot/config/spatial.toml",
        "crates/machine-delta-d2/default.toml",
        "crates/machine-delta-d2/conveyor.toml",
        "crates/machine-delta-d3/default.toml",
        "crates/machine-delta-d3/conveyor.toml",
        "crates/machine-delta-d4/default.toml",
        "crates/machine-delta-d4/conveyor.toml",
        "crates/machine-hexapod/default.toml",
        "crates/machine-parallel-scara/default.toml",
        "machines/delta-d3.toml",
        "machines/planar-delta.toml",
        "machines/scissor-lift.toml",
        "machines/scara.toml",
    ] {
        blocks.push((file.to_string(), "", k, true));
    }
    for (file, own, article, brake) in [
        ("crates/machine-delta-d4/default.toml", "4", "1FK2104-4AF", true),
        ("crates/machine-delta-d4/conveyor.toml", "4", "1FK2104-4AF", true),
        ("crates/machine-parallel-scara/default.toml", "3", "1FK2103-2AH", true),
        ("crates/machine-parallel-scara/default.toml", "4", "1FK2103-2AH", true),
        ("crates/machine-delta-h4/default.toml", "", "1FK2105-6AF", true),
        ("crates/machine-delta-linear/default.toml", "", "1FK2205-2AF", true),
        ("crates/machine-delta-linear/conveyor.toml", "", "1FK2205-2AF", true),
        ("crates/machine-hexapod-rotary/default.toml", "", "1FT2104-5AF", true),
        ("crates/machine-overhead-crane/config/crane.toml", "", "1FK2104-6AF", true),
        ("crates/machine-overhead-crane/config/crane.toml", "hoist", "1FK2106-4AF", true),
        ("crates/machine-joint-kit/config/stacker-crane.toml", "", "1FK2208-5AC", true),
        ("crates/machine-tripod/default.toml", "", "1FK2104-4AF", true),
        ("crates/machine-wafer-handler/default.toml", "", "1FK2103-2AH", true),
        ("crates/machine-winder/default.toml", "", "1FK2206-2AF", true),
    ] {
        blocks.push((file.to_string(), own, article, brake));
    }
    for file in [
        "crates/machine-single-axis/default.toml",
        "crates/machine-t-gantry/default.toml",
        "crates/machine-t-gantry/conveyor.toml",
        "machines/corexy.toml",
        "machines/five-axis-table.toml",
        "machines/five-axis.toml",
        "machines/gripper-portal.toml",
        "machines/h-bot.toml",
        "machines/pneumatic-axis.toml",
        "machines/portal-c.toml",
        "machines/rack-gantry.toml",
        "machines/screw-portal.toml",
        "machines/servo-pneumatic-axis.toml",
        "machines/single-axis.toml",
        "machines/t-gantry.toml",
        "machines/xyz-portal.toml",
    ] {
        blocks.push((file.to_string(), "", "1FK2104-4AF", true));
        if fs::read_to_string(root.join(file)).unwrap().contains("[motor.mz]") {
            blocks.push((file.to_string(), "mz", "1FK2103-2AH", true));
        }
    }
    blocks.push(("machines/dual-gantry.toml".into(), "", "1FK2103-4AH", true));
    blocks.push(("crates/machine-joint-kit/config/linear-motor.toml".into(), "", "AL8043-0G", false));
    let mut wrong = Vec::new();
    for (file, own, article, brake) in &blocks {
        let text = fs::read_to_string(root.join(file)).unwrap();
        let table: toml::Table = text.parse().unwrap();
        // The shared table's numbers with the motor's own table over them, for the motor and its drive.
        let merged = |name: &str| {
            let shared = table[name].as_table().unwrap();
            let mut out: toml::Table =
                shared.iter().filter(|(_, v)| !v.is_table()).map(|(k, v)| (k.clone(), v.clone())).collect();
            if let Some(mine) = shared.get(*own).and_then(|v| v.as_table()) {
                out.extend(mine.clone());
            }
            toml::Value::Table(out)
        };
        let mut cfg = toml::Table::new();
        cfg.insert("format_version".into(), toml::Value::Integer(1));
        cfg.insert("motor".into(), merged("motor"));
        cfg.insert("drive".into(), merged("drive"));
        let parts = toml::Table::from_iter([("motor_brake".to_string(), toml::Value::Boolean(*brake))]);
        cfg.insert("parts".into(), toml::Value::Table(parts));
        let by_hand = sim_core::Config::parse(&toml::to_string(&cfg).unwrap()).unwrap();
        let mut named = by_hand.clone();
        let supply = if article.starts_with("AL") { "beckhoff-400v" } else { "400v" };
        sim_components::catalog::apply_motor(&mut named, article, supply).unwrap();
        for path in [
            "motor.stall_current_a",
            "motor.torque_constant_nm_a",
            "motor.rated_current_a",
            "motor.max_current_a",
            "motor.torque_constant_at_max_current_nm_a",
            "motor.thermal_time_constant_s",
            "motor.rotor_inertia_kgm2",
            "drive.peak_torque_nm",
            "drive.rated_torque_nm",
            "drive.rated_speed_rad_s",
            "drive.no_load_speed_rad_s",
            "drive.back_emf_constant_v_s_rad",
            "motor.resistance_ohm",
            "motor.inductance_h",
            "motor.d_inductance_h",
            "motor.pole_pairs",
            "drive.current_kp_v_a",
            "drive.current_tn_s",
        ] {
            let (hand, catalogue) = (by_hand.f64(path).unwrap(), named.f64(path).unwrap());
            if !close(hand, catalogue, 1e-3) {
                wrong.push(format!("{file} [{own}] {article}: {path} {hand} against {catalogue}"));
            }
        }
        // The highest speed: the catalogue's, or the no-load speed where that is lower (the curve ends there).
        let top = named.f64("drive.max_speed_rad_s").unwrap().min(named.f64("drive.no_load_speed_rad_s").unwrap());
        if !close(by_hand.f64("drive.max_speed_rad_s").unwrap(), top, 1e-3) {
            wrong.push(format!(
                "{file} [{own}] {article}: max speed {} against {top}",
                by_hand.f64("drive.max_speed_rad_s").unwrap()
            ));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The planet bearings' life takes n2B and the torque it is stated at from one sheet: the D3 rates its WITTENSTEIN
/// gearbox's life with Siemens' pair for the SP100-05-20 (59 r/min at 347 N m, Tables 6-74 and 6-61), so naming that
/// gearbox, which brings the pair and Siemens' 347 N m as the rated torque, leaves the life as it was; so does naming
/// WITTENSTEIN's SP+100MF-19-20, whose sheet has no n2B (the config's pair stays). Until 14 December 2026 the config
/// rescaled n2B to WITTENSTEIN's 259 N m (156.4 r/min) and naming the SP100 put 347 N m beside it: 2.65 times the life.
/// A gearbox without n2B keeps the config's pair, and a motor's own n2B its own torque, whatever is named.
#[test]
fn a_named_gearbox_keeps_the_gearbox_life_of_the_pair_it_is_rated_with() {
    use sim_components::analysis::{MotorLoad, gearbox_life_h};
    let cfg = machine_delta_d3::ENTRY.config();
    let load = MotorLoad { mean_speed: 100.0, gearbox_life_torque: Some(80.0), ..MotorLoad::default() };
    let life = gearbox_life_h(&cfg, &load).unwrap();
    for name in ["SP100-05-20", "SP+100MF-19-20"] {
        let mut named = cfg.clone();
        sim_components::catalog::apply_gearbox(&mut named, name).unwrap();
        assert_eq!(named.f64("gearbox.ratio").unwrap(), 20.0);
        let own = gearbox_life_h(&named, &load).unwrap();
        assert!(close(own, life, 1e-12), "{name}: {own} h against the config's {life} h");
    }
    // A row without n2B on a config that states n2B at its rated torque (the T-gantry's NRB080, 353 r/min at 110 N m):
    // the pair stays, its torque made explicit before the NRK070's replaces the rated torque.
    let mut gantry = machine_t_gantry::ENTRY.config();
    let rated = gantry.f64("ratings.gearbox_rated_torque_nm").unwrap();
    assert!(gantry.get("ratings.gearbox_life_reference_torque_nm").is_err());
    sim_components::catalog::apply_gearbox(&mut gantry, "NRK070-04-10").unwrap();
    assert_eq!(gantry.f64("ratings.gearbox_life_reference_torque_nm").unwrap(), rated);
    assert_ne!(gantry.f64("ratings.gearbox_rated_torque_nm").unwrap(), rated);
    // A motor's own n2B (the tool motor's NRB060-03-8: 821 r/min at its own 18 N m) keeps its own torque, not the
    // shared table's 347 N m (parallel SCARA) or none (D4), when a gearbox is named for that motor alone: the
    // NRB060-03-5 brings 40 N m rated and no n2B.
    for entry in [&machine_parallel_scara::ENTRY, &machine_delta_d4::ENTRY] {
        let text = format!("{}\n[parts.4]\ngearbox = \"NRB060-03-5\"\n", entry.default_config);
        let own = sim_components::catalog::motor_config(&sim_core::Config::parse(&text).unwrap(), "4").unwrap();
        assert_eq!(own.f64("ratings.gearbox_rated_torque_nm").unwrap(), 40.0, "{}", entry.id);
        assert_eq!(own.f64("ratings.gearbox_reference_speed_rpm").unwrap(), 821.0, "{}", entry.id);
        assert_eq!(own.f64("ratings.gearbox_life_reference_torque_nm").unwrap(), 18.0, "{}", entry.id);
    }
    // By hand: 20000 h * 59 / (100 rad/s * 30 / pi / 20 = 47.746 r/min) * (347 / 80)^(10/3) * a1 (1 at 90 %).
    assert!(close(
        life,
        20000.0 * 59.0 / (3000.0 / std::f64::consts::PI / 20.0) * (347.0f64 / 80.0).powf(10.0 / 3.0),
        1e-9
    ));
}

/// A gearbox named by size, motor frame and ratio sets the gearbox of the config from the catalogue row.
#[test]
fn a_gearbox_by_name_sets_ratio_stiffness_backlash_and_ratings() {
    let mut cfg = machine_t_gantry::ENTRY.config();
    let rotor = cfg.f64("motor.rotor_inertia_kgm2").unwrap();
    // The shipped NRB080-04-5's.
    assert_eq!(cfg.f64("gearbox.inertia_at_input_kgm2").unwrap(), 4.23e-5);
    sim_components::catalog::apply_gearbox(&mut cfg, "NRK070-04-10").unwrap();
    let row = csv("siemens/gearbox_nrk.csv")
        .into_iter()
        .find(|r| r["size"] == "NRK070" && r["motor_frame"] == "04" && r["ratio"] == "10")
        .unwrap();
    let number = |column: &str| -> f64 { row[column].parse().unwrap() };
    assert_eq!(cfg.f64("gearbox.ratio").unwrap(), 10.0);
    assert!(close(cfg.f64("gearbox.stiffness_nm_rad").unwrap(), number("torsional_stiffness_nm_rad"), 1e-9));
    assert!(close(cfg.f64("gearbox.backlash_rad").unwrap(), number("backlash_rad"), 1e-9));
    assert_eq!(cfg.f64("gearbox.efficiency").unwrap(), number("efficiency_full_load"));
    // The gearbox's inertia has a key of its own and leaves the rotor's alone.
    assert!(
        close(cfg.f64("gearbox.inertia_at_input_kgm2").unwrap(), number("inertia_at_input_kgm2"), 1e-9)
            && cfg.f64("motor.rotor_inertia_kgm2").unwrap() == rotor
    );
    assert_eq!(cfg.f64("ratings.gearbox_max_torque_nm").unwrap(), number("max_output_torque_nm"));
    assert!(sim_components::catalog::apply_gearbox(&mut cfg, "NRK070-04-11").is_err());
}

/// The search on the EXCT-30: the smallest motors cannot run the cycle, the motor the config was written
/// for can, and among the passing ones the lightest comes first. The 1FK2203-4AK (1.27 N m at standstill) runs it at
/// its limit (about 1.2 N m RMS at a low mean speed: 99 % of its S1 curve, 95 K of 100 K): it used to be ruled out by
/// the axis limits without a simulation, and its winding was judged against the rated current of 6000 r/min.
#[test]
fn the_motor_search_ranks_passing_motors_by_weight_and_fails_the_small_ones() {
    let cfg = sim_core::Config::parse(machine_t_gantry::EXCT_30_CONFIG).unwrap();
    let wanted = |article: &str| {
        ["1FK2102-1AG", "1FK2203-2AK", "1FK2203-4AK", "1FK2205-2AF", "1FK2205-4AF", "1FK2206-2AF"].contains(&article)
    };
    let found = sim_components::catalog::search_motors(&machine_t_gantry::ENTRY, &cfg, "400v", &wanted, None);
    let place = |article: &str| found.iter().position(|c| c.article == article);
    let by_hand = &found[place("1FK2205-4AF").unwrap()];
    assert!(by_hand.passes(), "{:?}", by_hand.tightest());
    // The 1FK2102 is offered at 230 V only, so it is not among the 400 V candidates at all.
    assert!(place("1FK2102-1AG").is_none());
    let small = &found[place("1FK2203-2AK").unwrap()];
    assert!(!small.passes(), "a 0.64 N m motor passes: {:?}", small.tightest());
    let passing: Vec<&sim_components::catalog::Candidate> = found.iter().take_while(|c| c.passes()).collect();
    assert!(!passing.is_empty() && passing.windows(2).all(|w| w[0].mass <= w[1].mass));
    assert!(found.iter().skip(passing.len()).all(|c| !c.passes()));
}

/// A motor and a gearbox named in `[parts]` give exactly the machine that the same config gives with the
/// numbers put in by `apply_gearbox` and `apply_motor` and the velocity gain retuned for them, when a
/// simulation starts and when a running one is given the config. An unknown article is refused, with a
/// message in every language.
#[test]
fn parts_named_in_a_config_behave_like_their_numbers() {
    use sim_components::catalog::{apply_gearbox, apply_motor, resolve};
    use sim_components::{Command, Sim};
    for entry in sim_machines::MACHINES {
        let mut named = entry.config();
        named.set_text("parts.motor = \"1FK2104-4AK\"").unwrap();
        named.set_text("parts.gearbox = \"NRK070-04-5\"").unwrap();
        let mut numbers = entry.config();
        apply_gearbox(&mut numbers, "NRK070-04-5").unwrap();
        // At the supply the config names (the winder's S120: no S210 S1 curve), 400 V where it names none.
        let supply = sim_components::catalog::Parts::of(&named).unwrap().supply;
        apply_motor(&mut numbers, "1FK2104-4AK", supply).unwrap();
        let resolved = resolve(entry, &named).unwrap();
        let (gain, own) =
            (resolved.f64("drive.velocity_kp_nm_s_rad").unwrap(), numbers.f64("drive.velocity_kp_nm_s_rad").unwrap());
        // Where the named gearbox has the config's ratio (5); another ratio changes the load the motor sees, and the
        // gain with it (a screw on a coupling: far less). The gain follows the rotor and gearbox inertia: a little
        // heavier than the gantry's and the single axis's own, more gain; far lighter than the 1.7e-4 kg m2 rotor of
        // the flying saw and the cable robots, less. Where the machine reports a resonance at most in proportion to
        // the rotor's and gearbox's inertia (`retuned`).
        if entry.config().f64("gearbox.ratio").unwrap() == 5.0 {
            let turned = |c: &sim_core::Config| {
                c.f64("motor.rotor_inertia_kgm2").unwrap() + c.f64("gearbox.inertia_at_input_kgm2").unwrap()
            };
            let heavier = turned(&numbers) > turned(&entry.config());
            assert!(if heavier { gain >= own && gain < 2.0 * own } else { gain < own }, "{}: gain {gain}", entry.id);
        }
        numbers.set_text(&format!("drive.velocity_kp_nm_s_rad = {gain:?}")).unwrap();
        // The position gain where the retune lowered it for the cascade's margin (`catalog::CASCADE_MARGIN`).
        let kv = resolved.f64("drive.kv_1_s").unwrap();
        assert!(kv <= numbers.f64("drive.kv_1_s").unwrap(), "{}: kv {kv}", entry.id);
        numbers.set_text(&format!("drive.kv_1_s = {kv:?}")).unwrap();
        assert_eq!(resolved, numbers, "{}", entry.id);
        // Resolved once, a config names no part any more: doing it again changes nothing.
        assert_eq!(resolve(entry, &resolved).unwrap(), resolved, "{}", entry.id);
        assert_eq!(numbers.f64("gearbox.efficiency").unwrap(), 0.97);
        let cycle = |mut sim: Sim| {
            sim.command(Command::StartCycle).unwrap();
            sim.run(0.3, |_| {});
            sim.state.clone()
        };
        let started = cycle(Sim::new(entry, &numbers).unwrap());
        assert_eq!(cycle(Sim::new(entry, &named).unwrap()), started, "{}", entry.id);
        assert_ne!(cycle(Sim::new(entry, &entry.config()).unwrap()), started, "{}: the parts change nothing", entry.id);
        let reconfigured = |cfg: &sim_core::Config| {
            let mut running = Sim::new(entry, &entry.config()).unwrap();
            running.reconfigure(entry, cfg).unwrap();
            cycle(running)
        };
        assert_eq!(reconfigured(&named), reconfigured(&numbers), "{}", entry.id);

        named.set_text("parts.motor = \"1FK9999-0AA\"").unwrap();
        let refused = Sim::new(entry, &named).err().unwrap();
        assert_eq!((refused.key(), refused.detail()), ("error-config-part-motor", "1FK9999-0AA"));
        for lang in sim_machines::LANGUAGES {
            assert!(sim_machines::translations(lang, entry).has(refused.key()), "{lang}");
        }
    }
}

/// Every bound in a shipped config names a value of that config and has it between its low and its high: the
/// registered machines' defaults, every other config file of a machine crate (`crates/*/*.toml`,
/// `crates/*/config/*.toml`) and every machine file in machines/. All that are out are named at once.
#[test]
fn the_bounds_of_every_config_bracket_their_values() {
    let root = catalog().join("..");
    let mut configs: Vec<(String, sim_core::Config)> =
        sim_machines::MACHINES.iter().map(|entry| (entry.id.to_string(), entry.config())).collect();
    for entry in &configs {
        let bounds = sim_components::analysis::bounds(&entry.1).unwrap();
        assert!(bounds.len() >= 14, "{}: {} bounds", entry.0, bounds.len());
    }
    let mut files: Vec<PathBuf> = Vec::new();
    for dir in fs::read_dir(root.join("crates")).unwrap().flatten().map(|d| d.path()) {
        for sub in [dir.clone(), dir.join("config")] {
            let Ok(list) = fs::read_dir(&sub) else { continue };
            files.extend(
                list.flatten()
                    .map(|f| f.path())
                    .filter(|p| p.extension().is_some_and(|e| e == "toml") && !p.ends_with("Cargo.toml")),
            );
        }
    }
    // A file without format_version is a fragment (common.toml and the machine's part), checked as the registered
    // default it is joined into, or no config at all (faults.toml, pyproject.toml).
    let texts: Vec<_> = files
        .into_iter()
        .map(|p| (p.display().to_string(), fs::read_to_string(&p).unwrap()))
        .filter(|(_, text)| text.lines().any(|l| l.starts_with("format_version")))
        .collect();
    assert!(texts.len() > 30, "{} configs", texts.len());
    for (name, text) in texts {
        let cfg = sim_core::Config::parse(&text).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        configs.push((name, cfg));
    }
    for path in fs::read_dir(root.join("machines")).unwrap().flatten().map(|f| f.path()) {
        if path.extension().is_some_and(|e| e == "toml") {
            let entry = sim_machines::load_file(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            configs.push((path.display().to_string(), entry.config()));
        }
    }
    // Every entry of [bounds], also those `analysis::bounds` leaves out because their effect is off.
    fn walk(path: &str, value: &toml::Value, out: &mut Vec<String>) {
        match value.as_table() {
            Some(table) => table.iter().for_each(|(k, v)| walk(&format!("{path}{k}."), v, out)),
            None => out.push(path.trim_end_matches('.').to_string()),
        }
    }
    let mut out = Vec::new();
    for (name, cfg) in &configs {
        sim_components::analysis::bounds(cfg).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let mut paths = Vec::new();
        if let Ok(table) = cfg.get("bounds") {
            walk("", table, &mut paths);
        }
        for path in paths {
            let [low, high] = cfg.f64s(&format!("bounds.{path}")).unwrap()[..] else { panic!("{name}: {path}") };
            let value = cfg.f64(&path).unwrap();
            if !(low < high && low <= value && value <= high) {
                out.push(format!("{name}: {path} = {value} is not within {low} to {high}"));
            }
        }
    }
    assert!(out.is_empty(), "{} configs, out of their bounds:\n{}", configs.len(), out.join("\n"));
}

/// Retuning: the 1FK2204-6AF has 0.28 of the rotor inertia of the EXCT-30 config's motor (1.7e-4 of 6.0e-4 kg m2, both
/// with their holding brakes). With the gain scaled
/// by the geometric mean of the ratio of the inertia the motors turn and the ratio of the rotor inertias, held to the
/// config's crossover over the rotor's inertia (`retuned`: here the rotor's ratio, which is the smaller), it runs
/// the cycle with about the torque of the config's own motor. The 1FK2104-5AF has a ninth of the rotor inertia:
/// with the config's own gain (0.45 N m s/rad) its loop oscillates and the winding overheats, scaled with the
/// inertia the motors turn alone (the rule before) it still oscillates, with the mean (0.049) and the position gain
/// lowered from 50 to 24.1 1/s for the cascade (`catalog::CASCADE_MARGIN`; at 50 it oscillated, 5.1 N m RMS) it runs
/// calmly, 1.21 N m. (The config
/// had 0.6 until its velocity loop was tuned for margin; with that the 1FK2204-6AF oscillated as well, with 0.45 it
/// runs as calmly as retuned.)
#[test]
fn the_search_retunes_the_velocity_loop_for_a_lighter_rotor() {
    use sim_components::catalog::{search_motors, with_parts};
    let entry = &machine_t_gantry::ENTRY;
    let cfg = sim_core::Config::parse(machine_t_gantry::EXCT_30_CONFIG).unwrap();
    let cycle = |cfg: &sim_core::Config| {
        sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, cfg).unwrap()).unwrap().motors[0]
            .clone()
    };
    let own = cycle(&cfg);
    // The motor's numbers in the config and the gain left as it is: what naming the motor used to give.
    let mut same_gain = cfg.clone();
    sim_components::catalog::apply_motor(&mut same_gain, "1FK2104-5AF", "400v").unwrap();
    same_gain.set_text("parts.motor = \"\"").unwrap();
    let retuned = with_parts(entry, &cfg, "1FK2204-6AF", "400v", "").unwrap();
    // Naming the motor in the config retunes like the search does, so it runs as calmly.
    let mut named = cfg.clone();
    named.set_text("parts.motor = \"1FK2204-6AF\"").unwrap();
    assert_eq!(sim_components::catalog::resolve(entry, &named).unwrap(), retuned);
    assert!(cycle(&named).winding_rise < 50.0, "{} K with the motor named", cycle(&named).winding_rise);
    // The gain by hand. Per unit of acceleration of X or Z each motor needs (J_rotor + J_pulley) / r for
    // itself and m r / 2 for the load, with 14.86 kg moving in X and 7.7 kg in Z (payload attached). Summed
    // over two axes and two motors: 4 (J_rotor + 2e-5) / r + 22.56 r, with r = 15.91 mm. The belt's own mass
    // adds a little to both sums.
    let seen = |rotor: f64| 4.0 * (rotor + 2.0e-5) / 0.01591 + 22.56 * 0.01591;
    let own_gain = cfg.f64("drive.velocity_kp_nm_s_rad").unwrap();
    let (gain, by_hand) = (
        retuned.f64("drive.velocity_kp_nm_s_rad").unwrap(),
        own_gain * (seen(1.7e-4) / seen(6.0e-4) * 1.7 / 6.0).sqrt().min(1.7 / 6.0),
    );
    assert!(close(gain, by_hand, 0.02), "gain {gain}, by hand {by_hand}");
    let (oscillating, calm) = (cycle(&same_gain), cycle(&retuned));
    assert!(
        oscillating.rms_torque > 2.0 * own.rms_torque && oscillating.winding_rise > 100.0,
        "{} N m, {} K",
        oscillating.rms_torque,
        oscillating.winding_rise
    );
    // The lighter rotor needs a little less torque than the config's own motor (1.74 N m RMS).
    assert!(
        calm.rms_torque > 0.7 * own.rms_torque && calm.rms_torque < 1.05 * own.rms_torque,
        "{} N m against {} N m",
        calm.rms_torque,
        own.rms_torque
    );
    assert!(calm.winding_rise < 50.0, "{} K", calm.winding_rise);
    // The lightest rotor that has the torque for this cycle. The rule before gave it the config's gain times 0.77.
    let lightest = with_parts(entry, &cfg, "1FK2104-5AF", "400v", "").unwrap();
    let mut total_only = lightest.clone();
    total_only.set_text(&format!("drive.velocity_kp_nm_s_rad = {:?}", own_gain * seen(5.6e-5) / seen(5.1e-4))).unwrap();
    let (oscillating, calm) = (cycle(&total_only), cycle(&lightest));
    assert!(
        oscillating.rms_torque > 2.0 * own.rms_torque && oscillating.winding_rise > 100.0,
        "{} N m, {} K",
        oscillating.rms_torque,
        oscillating.winding_rise
    );
    assert!(
        calm.rms_torque > 0.7 * own.rms_torque && calm.rms_torque < 1.05 * own.rms_torque,
        "{} N m against {} N m",
        calm.rms_torque,
        own.rms_torque
    );
    assert!(calm.winding_rise < 50.0, "{} K", calm.winding_rise);
    // The search does the same. This machine has no gearbox (ratio 1): the motor is tried as it is, and with the
    // gearboxes around its optimum ratio, which the search offers on a direct drive.
    let found = search_motors(entry, &cfg, "400v", &|article| article == "1FK2204-6AF", Some("NRK"));
    let direct = found.iter().find(|c| c.gearbox.is_empty()).unwrap();
    assert!(direct.passes() && found.len() > 1, "{:?}", direct.tightest());
}

/// The retune's position gain. A P position loop (Kv) on a PI velocity loop (Kp, Tn) on an inertia J is stable while
/// (Kp / J) (Tn + 1/Kv) > 1 (Routh on s³ + ω s² + ω (1/Tn + Kv) s + ω Kv / Tn, ω = Kp / J). The EXCT-30 naming its own
/// motor keeps every gain of the file. With the 1FK2104-5AF the gain held to the rotor's crossover leaves that figure
/// at 0.71 with the file's Kv 50 (J the X axis's at the motor, the larger): Kv goes to 1 / (1.25 / ω - Tn), Tn stays.
#[test]
fn the_retune_keeps_the_position_cascade_off_its_edge_and_leaves_the_own_motor_alone() {
    use sim_components::catalog::{CASCADE_MARGIN, inertia_ratios, resolve, with_parts};
    let entry = &machine_t_gantry::ENTRY;
    let cfg = sim_core::Config::parse(machine_t_gantry::EXCT_30_CONFIG).unwrap();
    let keys = ["drive.velocity_kp_nm_s_rad", "drive.velocity_tn_s", "drive.kv_1_s"];
    let own = resolve(entry, &cfg).unwrap();
    for key in keys {
        assert_eq!(own.f64(key).unwrap(), cfg.f64(key).unwrap(), "{key}");
    }
    let light = with_parts(entry, &cfg, "1FK2104-5AF", "400v", "").unwrap();
    let omega = |c: &sim_core::Config| {
        let ratio = inertia_ratios(entry, c).unwrap().into_iter().fold(0.0, f64::max);
        c.f64(keys[0]).unwrap() / (c.f64("motor.rotor_inertia_kgm2").unwrap() * (1.0 + ratio))
    };
    let (w, tn) = (omega(&light), cfg.f64(keys[1]).unwrap());
    let before = w * (tn + 1.0 / cfg.f64(keys[2]).unwrap());
    assert!(close(before, 0.7123, 1e-3), "{before}");
    assert_eq!(light.f64(keys[1]).unwrap(), tn);
    let kv = light.f64(keys[2]).unwrap();
    assert!(close(kv, 1.0 / (CASCADE_MARGIN / w - tn), 1e-9) && close(kv, 23.45, 1e-3), "{kv}");
}

/// The gearbox search on the single axis (ratio 5, 1 m/s over a 20 mm pulley radius: 50 rad/s at the pulley).
/// Two motors with the NRK070 gearboxes for their frame, ratios 3 to 10. The 1FK2104-4AF is rated for
/// 3000 r/min = 314 rad/s, so ratios 7 and above (350 rad/s and more) take it beyond its rated speed. Before, the
/// search ruled those out by the rated speed without a simulation; the rated speed is no limit (above it the curve
/// falls until the back-EMF uses up the DC link), its maximum speed is: 7200 r/min = 754 rad/s. Now every candidate is
/// simulated, and the 1FK2104-4AF behind the fast ratios turns above its rated speed, within its maximum, and passes.
#[test]
fn the_gearbox_search_rules_out_by_catalogue_numbers_only_what_would_fail() {
    use sim_components::catalog::search_motors;
    let entry = &machine_single_axis::ENTRY;
    let cfg = entry.config();
    let found = search_motors(
        entry,
        &cfg,
        "400v",
        &|article| ["1FK2104-4AF", "1FK2104-5AK"].contains(&article),
        Some("NRK070"),
    );
    let ratios = ["3", "4", "5", "7", "8", "9", "10"];
    assert_eq!(found.len(), 2 * ratios.len());
    for c in &found {
        let ratio = c.gearbox.strip_prefix("NRK070-04-").unwrap_or_else(|| panic!("{}", c.gearbox));
        let fast = ratios.iter().position(|r| *r == ratio).unwrap() >= 3;
        let Some((load, verdicts)) = &c.result else {
            panic!("{} {} was not simulated: {}", c.article, c.gearbox, c.refused)
        };
        if c.article == "1FK2104-4AF" && fast {
            let speed = verdicts.iter().find(|v| v.check == "motor-speed").unwrap();
            assert!(close(speed.limit, 7200.0 * std::f64::consts::PI / 30.0, 1e-9), "{speed:?}");
            assert!(load.motors[0].peak_speed > 314.16 && speed.ok, "{} {}: {speed:?}", c.article, c.gearbox);
            assert!(c.passes(), "{} {}", c.article, c.gearbox);
        }
    }
    // Passing ones first, lightest motor first (the gearbox files have no mass), then the rest.
    let passing = found.iter().take_while(|c| c.passes()).count();
    assert!(passing >= 2 && found[..passing].windows(2).all(|w| w[0].mass <= w[1].mass));
    assert!(found[passing..].iter().all(|c| !c.passes()));
}

/// A motor is applied with the DC link of its supply, so the search on a default config (written for a DC
/// link of 155 V, 190 V at the winding) judges the catalogue's 400 V motors on 540 V. Before, most of them
/// met their own back-EMF, never reached their targets and failed "settling" five hundred to two thousand times over. Now no candidate
/// fails settling, and what fails does so for what the motor is: too slow for the axis, or too much rotor
/// to brake for the config's braking resistor.
#[test]
fn the_search_on_a_default_config_fails_motors_for_physical_reasons() {
    use sim_components::catalog::{apply_motor, search_motors};
    let physical = [
        "motor-peak",
        "motor-thermal",
        "gearbox-peak",
        "gearbox-continuous",
        "braking-resistor-continuous",
        "braking-resistor-peak",
    ];
    for entry in sim_machines::MACHINES {
        let mut cfg = entry.config();
        // A config written for a catalogue motor's own DC link (540 V) has no placeholder drive to correct.
        if cfg.f64("drive.bus_voltage_v").unwrap() != 155.13 {
            continue;
        }
        // The braking threshold and the trip level keep their distance to the bus: 224.65 V and 257.6 V at 155.13 V.
        for (supply, bus) in [("230v", 325.0), ("400v", 540.0)] {
            apply_motor(&mut cfg, "1FK2104-5AK", supply).unwrap();
            assert_eq!(cfg.f64("drive.bus_voltage_v").unwrap(), bus, "{supply}");
            assert!(close(cfg.f64("ratings.braking_threshold_v").unwrap(), bus * 224.65 / 155.13, 1e-12), "{supply}");
            assert!(close(cfg.f64("ratings.dc_link_overvoltage_v").unwrap(), bus * 257.6 / 155.13, 1e-12), "{supply}");
        }
        // So the verdicts of a default config with a catalogue motor have a DC link with room in it, and
        // the simulated DC link takes the config. (The 250 V threshold of the 190 V placeholder drive was
        // below the motor's 540 V and gave a negative limit that passed.)
        let mut named = entry.config();
        named.set_text("parts.motor = \"1FK2104-5AK\"").unwrap();
        named.set_text("effects.dc_link = true").unwrap();
        let load =
            sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &named).unwrap()).unwrap();
        let link = sim_components::analysis::verdicts(&named, &load)
            .unwrap()
            .into_iter()
            .find(|v| v.check == "dc-link-energy")
            .unwrap();
        assert!(link.limit > 0.0 && link.value <= link.limit && link.ok, "{}: {link:?}", entry.id);
        // A threshold below the bus is refused, simulated or not.
        named.set_text("effects.dc_link = false").unwrap();
        named.set_text("parts.motor = \"\"").unwrap();
        named.set_text("drive.bus_voltage_v = 300.0").unwrap();
        assert_eq!(
            sim_components::analysis::verdicts(&named, &load).unwrap_err().detail(),
            "ratings.braking_threshold_v",
            "{}",
            entry.id
        );
        let wanted = |article: &str| ["1FK2104-5AF", "1FK2205-4AF", "1FK2206-4AF", "1FK2208-3AC"].contains(&article);
        // The motors' own settling: without the beam's sag, which no motor changes (19 um of the t-gantry's 70 to 73).
        let mut stiff = entry.config();
        if stiff.bool("effects.beam_sag") == Ok(true) {
            stiff.set_text("effects.beam_sag = false").unwrap();
        }
        let found = search_motors(entry, &stiff, "400v", &wanted, None);
        assert_eq!(found.len(), 4, "{}", entry.id);
        for c in &found {
            // Every candidate is simulated. The 1FK2208-3AC, rated for 2000 r/min, was ruled out by its rated speed before
            // (too slow behind the 5:1 gearbox); it turns 200 and 250 rad/s there, within its maximum of 429 rad/s.
            assert!(c.refused.is_empty(), "{} {}: {}", entry.id, c.article, c.refused);
            if c.article == "1FK2208-3AC" {
                assert!(c.passes(), "{} {}", entry.id, c.article);
            }
            let Some((load, verdicts)) = &c.result else { continue };
            let settling = verdicts.iter().find(|v| v.check == "settling").unwrap();
            assert!(
                settling.ok && settling.value < 0.6 * settling.limit,
                "{} {}: {} m from the target",
                entry.id,
                c.article,
                settling.value
            );
            for v in verdicts.iter().filter(|v| !v.ok) {
                assert!(physical.contains(&v.check), "{} {} fails {}", entry.id, c.article, v.check);
            }
            // The current loop is calm on the higher bus with the gains the config has.
            assert!(load.motors.iter().all(|m| m.winding_rise < 50.0), "{} {}", entry.id, c.article);
        }
        // The rotor of the lightest of them was 1500 times the settling tolerance away before.
        assert!(found.iter().find(|c| c.article == "1FK2104-5AF").unwrap().passes(), "{}", entry.id);
    }
}

/// Every motor of the S210 catalogue reaches its rated speed at its rated torque inside the voltage limit
/// that `apply_motor` gives it. The back-EMF there is the winding's constant (`winding_derived.csv`, else the
/// static torque constant) times the rated speed. The winding gets sqrt(3/2) times the DC link voltage; with
/// the DC link voltage itself as the limit, seven rows (motors of 1500 and 2000 r/min at 400 V, back-EMF 559 V to
/// 601 V against 540 V) could not.
#[test]
fn every_catalogue_motor_reaches_its_rated_point_inside_the_voltage_limit() {
    use sim_components::drive::DriveParams;
    let (mut rows, mut beyond_the_dc_link, mut dragged, mut short) = (0, 0, 0, 0.0f64);
    let mut weakened = Vec::new();
    for m in csv("siemens/motors_s210.csv") {
        for (supply, bus) in [("230v", 325.0), ("400v", 540.0)] {
            if m[&format!("rated_speed_{supply}_rad_s")].is_empty() {
                continue;
            }
            let mut cfg = hand::config(&machine_single_axis::ENTRY);
            sim_components::catalog::apply_motor(&mut cfg, &m["part_number"], supply).unwrap();
            let p = DriveParams::from_config(&cfg, 62.5e-6, 125e-6).unwrap();
            assert_eq!(p.bus_voltage, bus);
            let back_emf = p.back_emf(0.0, p.rated_speed);
            assert!(
                back_emf < p.max_voltage,
                "{} at {supply}: {back_emf} V of back-EMF, {} V at the winding",
                m["part_number"],
                p.max_voltage
            );
            // Without field weakening (i_d = 0) the rated current, or the current for the rated torque plus the iron's
            // drag and the friction where that is more, meets the back-EMF, R i and the winding's reactance p w L i (L from
            // Siemens' short-circuit braking table, `apply_motor`; the config's 10 mH where it has no row) and R i inside the
            // circle, R and the back-EMF constant of the same derivation (`winding_derived.csv`). The 1FK2210-4AC at 400 V:
            // |(0.67 * 11.8 + 2.870 * 209.44, 0.0804 * 209.44 * 11.8)| = 640.7 V of 661.4 V (0.969). One winding, sold as
            // 1FK2210-3AB and 1FT2210-3AB, needs a weaker field for its rated point at 400 V:
            // |(1.7 * 8.3 + 3.826 * 157.08, 0.1934 * 157.08 * 8.3)| = 664.5 V (1.005), within the 2.4 % the derived back-EMF
            // is known to; the torque curve below, field weakening in it, has to reach the point for it as for all.
            let plain = DriveParams { field_weakening: None, ..p.clone() };
            // effects.iron_loss: at the rated current and speed the shaft gives the printed rated torque once the iron's
            // drag and the motor's own friction are off the air-gap torque (`DriveParams::iron_drag_rated`); where the
            // printed point leaves no drag (k_t I_N with saturation at or below M_N plus friction) it gives less, by the
            // friction and the saturation curve's misfit at I_N (`short`, the air gap's alone: 2.91 % at most, the
            // 1FT2108-5SB at 230 V; 97 rows have a drag; the friction is the single axis's estimate, not the catalogue
            // motor's: 0.051 N m, a third of the 1FK2102-0AG's 0.16 N m).
            let friction = cfg.f64("motor.friction_coulomb_nm").unwrap()
                * (p.rated_speed / cfg.f64("motor.friction_smoothing_rad_s").unwrap()).tanh()
                + cfg.f64("motor.friction_viscous_nm_s_rad").unwrap() * p.rated_speed;
            let shaft = p.torque_of(p.rated_current) - p.iron_drag(p.rated_speed) - friction;
            if p.iron_drag_rated > 0.0 {
                assert!((shaft - p.rated_torque).abs() < 1e-9 * p.rated_torque, "{} at {supply}", m["part_number"]);
                dragged += 1;
            } else {
                short = short.max(1.0 - p.torque_of(p.rated_current) / p.rated_torque);
            }
            let current = p.current_for(p.rated_torque + p.iron_drag(p.rated_speed) + friction).max(p.rated_current);
            if plain.voltage_limited_current(p.rated_speed, p.max_voltage, true) < current {
                weakened.push(format!("{} {supply}", m["part_number"]));
            }
            // The torque-speed curve agrees: at least the rated torque at the rated speed, and none where the voltage is
            // used up. (With the config's field weakening the d-q curve falls below the peak torque before the rated
            // speed for most rows, the linear fade does not.) The motor's own curve: the single axis's 10.9 A drive
            // (`ratings.drive_max_current_a`, effects.drive_current_limit) is not the motor's, and holds the 1FK2106-6AF
            // to k_t 10.9 A (1 - s (10.9 / 49)^2) = 1.1189 * 10.9 * 0.99159 = 12.09 N m of its 13.8.
            let own = DriveParams { drive_max_current: f64::INFINITY, ..p.clone() };
            assert!(
                own.torque_curve(p.rated_speed).1 >= p.rated_torque && p.no_load_speed >= 1.1 * p.rated_speed,
                "{} at {supply}: {} N m at the rated speed",
                m["part_number"],
                own.torque_curve(p.rated_speed).1
            );
            rows += 1;
            beyond_the_dc_link += (back_emf > bus) as usize;
        }
    }
    assert_eq!(weakened, ["1FK2210-3AB 400v", "1FT2210-3AB 400v"], "beyond the voltage circle at the rated speed");
    assert!(rows > 120 && beyond_the_dc_link == 7, "{rows} rows, {beyond_the_dc_link} beyond the DC link voltage");
    assert!(
        dragged == 97 && short < 0.0292,
        "{dragged} rows with an iron drag, the others' air gap {short} short of M_N"
    );
}

/// A gearbox named for the whole search and the same gearbox found by the search give the same candidate.
/// The first route puts the gearbox into the config before the search puts each motor in; the gearbox's
/// inertia used to be added to the rotor's, where the motor then overwrote it (0.5581 N m of peak torque
/// against 0.5873 N m for the 1FK2104-5AF behind an NRK070-04-5 on the single axis).
#[test]
fn a_gearbox_named_before_the_search_keeps_its_inertia() {
    use sim_components::catalog::{resolve, with_parts};
    let entry = &machine_single_axis::ENTRY;
    let mut named = hand::config(entry);
    named.set_text("parts.gearbox = \"NRK070-04-5\"").unwrap();
    // As the command line does: the config's parts first, then the search's motor.
    let before = with_parts(entry, &resolve(entry, &named).unwrap(), "1FK2104-5AF", "400v", "").unwrap();
    let by_search = with_parts(entry, &hand::config(entry), "1FK2104-5AF", "400v", "NRK070-04-5").unwrap();
    let inertia = |cfg: &sim_core::Config| {
        cfg.f64("motor.rotor_inertia_kgm2").unwrap() + cfg.f64("gearbox.inertia_at_input_kgm2").unwrap()
    };
    // Rotor 0.65 kg cm2 with its brake and gearbox 0.135 kg cm2 (catalog/siemens/gearbox_nrk.csv).
    let row = csv("siemens/gearbox_nrk.csv")
        .into_iter()
        .find(|r| r["size"] == "NRK070" && r["motor_frame"] == "04" && r["ratio"] == "5")
        .unwrap();
    let by_hand = 0.65e-4 + row["inertia_at_input_kgm2"].parse::<f64>().unwrap();
    assert!(
        close(inertia(&before), by_hand, 1e-12) && close(inertia(&by_search), by_hand, 1e-12),
        "{} and {} kg m2",
        inertia(&before),
        inertia(&by_search)
    );
    for ((path, a), (_, b)) in before.leaves().into_iter().zip(by_search.leaves()) {
        let same = match (a.as_float(), b.as_float()) {
            (Some(a), Some(b)) => close(a, b, 1e-12) || a == b,
            _ => a == b,
        };
        assert!(same, "{path}: {a} with the gearbox named before, {b} with the search's");
    }
    let peak = |cfg: &sim_core::Config| {
        sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, cfg).unwrap()).unwrap().motors[0]
            .peak_torque
    };
    assert!(close(peak(&before), peak(&by_search), 1e-6), "{} and {} N m", peak(&before), peak(&by_search));
}

/// The search's "tightest check" leaves out a DC link that is full by design. With a braking resistor the
/// simulated DC link fills to the chopper's threshold in every cycle that brakes hard enough, so its energy
/// stood at 1.0000 for every passing motor (and its voltage at threshold over trip level, 0.939 on the
/// EXCT-30) and hid the check that is really the closest.
#[test]
fn the_tightest_check_leaves_out_a_dc_link_that_a_resistor_backs() {
    use sim_components::analysis::{CycleLoad, Verdict};
    use sim_components::catalog::Candidate;
    let verdict =
        |check: &'static str, value: f64, limit: f64, ok: bool| Verdict { check, motor: Some(0), value, limit, ok };
    let load = CycleLoad {
        strength: Vec::new(),
        duration: 1.0,
        unmeasured: [false; 2],
        undwelt: false,
        unslowed: None,
        unmoved: false,
        belt_tension: None,
        belt_slack_time: None,
        belt_tooth_jumps: None,
        belt_span_detuning: None,
        held_alone: Vec::new(),
        worn: Vec::new(),
        impacts: Vec::new(),
        held: Vec::new(),
        radial_load_peak: None,
        condition_peak: None,
        space_margin: None,
        pressed: Vec::new(),
        press_margin: None,
        liquid_wave: None,
        grip: None,
        tool_coupling: None,
        guide_load: None,
        guide_speed: None,
        guides: Vec::new(),
        path_error_peak: 0.0,
        path_error_rms: 0.0,
        tracking_error_peak: 0.0,
        dwell_error_peak: 0.0,
        path_angle_error_peak: 0.0,
        path_angle_error_rms: 0.0,
        tracking_angle_error_peak: 0.0,
        dwell_angle_error_peak: 0.0,
        path_error_series: Vec::new(),
        tripped: false,
        faults: Vec::new(),
        motors: Vec::new(),
        budget: None,
        part_rises: Vec::new(),
        checks: Vec::new(),
        clearance: None,
        contact: None,
        own_clearance: None,
        braking_power_peak: 0.0,
        warm_start: None,
        conveyor: None,
        held_accelerations: Vec::new(),
    };
    let candidate = |verdicts: Vec<Verdict>| Candidate {
        article: "",
        gearbox: String::new(),
        drive: "",
        supply: "",
        axis: String::new(),
        motor: String::new(),
        mass: 1.0,
        cost: 1.0,
        result: Some((load.clone(), verdicts)),
        refused: "",
        ..Candidate::default()
    };
    let full = verdict("dc-link-energy", 6.2, 6.2, true);
    let with_resistor = candidate(vec![
        verdict("motor-peak", 0.7, 1.0, true),
        full.clone(),
        verdict("braking-resistor-continuous", 6.0, 20.0, true),
        verdict("dc-link-overvoltage", 770.0, 820.0, true),
    ]);
    assert_eq!(with_resistor.tightest(), Some(("motor-peak", 0.7)));
    // An S120 line-up's one Braking Module is judged once, without a motor: it backs every axis's DC link.
    let module = Verdict { motor: None, ..verdict("braking-resistor-continuous", 600.0, 1500.0, true) };
    assert_eq!(
        candidate(vec![verdict("motor-peak", 0.7, 1.0, true), full.clone(), module]).tightest(),
        Some(("motor-peak", 0.7))
    );
    // Without a resistor a full DC link is the limit, and one that fails is the reason. The voltage, which
    // starts at the bus level, says nothing while it passes.
    assert_eq!(
        candidate(vec![
            verdict("motor-peak", 0.7, 1.0, true),
            verdict("dc-link-energy", 5.0, 6.2, true),
            verdict("dc-link-overvoltage", 760.0, 820.0, true)
        ])
        .tightest()
        .unwrap()
        .0,
        "dc-link-energy"
    );
    assert_eq!(
        candidate(vec![verdict("motor-peak", 0.7, 1.0, true), verdict("dc-link-overvoltage", 830.0, 820.0, false)])
            .tightest()
            .unwrap()
            .0,
        "dc-link-overvoltage"
    );
    assert_eq!(
        candidate(vec![
            verdict("motor-peak", 0.7, 1.0, true),
            verdict("dc-link-energy", 9.3, 6.2, false),
            verdict("braking-resistor-peak", 1.0, 2.0, true)
        ])
        .tightest(),
        Some(("dc-link-energy", 1.5))
    );
    // A contact with no clearance asked for (`profile.min_clearance_m` 0, as on the single axis) fails and is the
    // tightest; the same check passing at a clearance has no share.
    let contact = Verdict { motor: None, ..verdict("collision", -0.03, 0.0, false) };
    assert_eq!(
        candidate(vec![verdict("gearbox-radial-load", 0.42, 1.0, true), contact]).tightest(),
        Some(("collision", f64::INFINITY))
    );
    let clear = Verdict { motor: None, ..verdict("collision", 0.1, 0.0, true) };
    assert_eq!(
        candidate(vec![verdict("gearbox-radial-load", 0.42, 1.0, true), clear]).tightest(),
        Some(("gearbox-radial-load", 0.42))
    );
    // The belt's slack counts once it fails (a section at -12 N against 0.5 N: infinitely far over), so a candidate
    // that fails it ranks behind every near miss; while it passes it says nothing of a limit and is left out. Before, it
    // was left out either way, and the failing candidate ranked by its motor-peak of 0.7.
    let pushed = Verdict { motor: None, ..verdict("belt-least-tension", -12.0, 0.5, false) };
    assert_eq!(
        candidate(vec![verdict("motor-peak", 0.7, 1.0, true), pushed]).tightest(),
        Some(("belt-least-tension", f64::INFINITY))
    );
    let taut = Verdict { motor: None, ..verdict("belt-least-tension", 200.0, 0.5, true) };
    assert_eq!(candidate(vec![verdict("motor-peak", 0.7, 1.0, true), taut]).tightest(), Some(("motor-peak", 0.7)));
}

/// With --motor-id the search judges one motor: its tightest check is among its own checks (and those of the whole
/// machine where they fail), not another motor's. Two motors, "mx" at index 0 with a gearbox radial load of 0.41 judged
/// for the machine and a motor-peak of 0.9, "mz" at index 1 with a motor-peak of 0.3: for "mz" the tightest is its own
/// 0.3. Before, every Z candidate of the XYZ portal showed the machine's gearbox-radial-load 0.4127.
#[test]
fn the_tightest_check_of_a_one_motor_search_is_that_motors() {
    use sim_components::analysis::{CycleLoad, MotorLoad, Verdict};
    use sim_components::catalog::Candidate;
    let load = CycleLoad {
        strength: Vec::new(),
        duration: 1.0,
        unmeasured: [false; 2],
        undwelt: false,
        unslowed: None,
        unmoved: false,
        belt_tension: None,
        belt_slack_time: None,
        belt_tooth_jumps: None,
        belt_span_detuning: None,
        held_alone: Vec::new(),
        worn: Vec::new(),
        impacts: Vec::new(),
        held: Vec::new(),
        radial_load_peak: None,
        condition_peak: None,
        space_margin: None,
        pressed: Vec::new(),
        press_margin: None,
        liquid_wave: None,
        grip: None,
        tool_coupling: None,
        guide_load: None,
        guide_speed: None,
        guides: Vec::new(),
        path_error_peak: 0.0,
        path_error_rms: 0.0,
        tracking_error_peak: 0.0,
        dwell_error_peak: 0.0,
        path_angle_error_peak: 0.0,
        path_angle_error_rms: 0.0,
        tracking_angle_error_peak: 0.0,
        dwell_angle_error_peak: 0.0,
        path_error_series: Vec::new(),
        tripped: false,
        faults: Vec::new(),
        motors: vec![
            MotorLoad { id: "mx".into(), ..MotorLoad::default() },
            MotorLoad { id: "mz".into(), ..MotorLoad::default() },
        ],
        budget: None,
        part_rises: Vec::new(),
        checks: Vec::new(),
        clearance: None,
        contact: None,
        own_clearance: None,
        braking_power_peak: 0.0,
        warm_start: None,
        conveyor: None,
        held_accelerations: Vec::new(),
    };
    let verdicts = vec![
        Verdict { check: "motor-peak", motor: Some(0), value: 0.9, limit: 1.0, ok: true },
        Verdict { check: "motor-peak", motor: Some(1), value: 0.3, limit: 1.0, ok: true },
        Verdict { check: "gearbox-radial-load", motor: None, value: 0.41, limit: 1.0, ok: true },
    ];
    let candidate = |motor: &str, verdicts: Vec<Verdict>| Candidate {
        article: "",
        gearbox: String::new(),
        drive: "",
        supply: "",
        axis: String::new(),
        motor: motor.into(),
        mass: 1.0,
        cost: 1.0,
        result: Some((load.clone(), verdicts)),
        refused: "",
        ..Candidate::default()
    };
    assert_eq!(candidate("mz", verdicts.clone()).tightest(), Some(("motor-peak", 0.3)));
    assert_eq!(candidate("", verdicts.clone()).tightest(), Some(("motor-peak", 0.9)));
    // A check of the whole machine that fails is the one motor's business too.
    let mut failing = verdicts;
    failing[2] = Verdict { value: 1.2, ok: false, ..failing[2].clone() };
    assert_eq!(candidate("mz", failing).tightest(), Some(("gearbox-radial-load", 1.2)));
}

/// `search --gearboxes` keeps a motor that no gearbox of the series fits, tried with the config's own gearbox (gearbox
/// ""). The 1FK7 04x on S120 have no NRK gearbox for their frame: before, the single axis's search gave 0 candidates
/// of 9; now all 9 are simulated.
#[test]
fn the_gearbox_search_keeps_motors_that_no_gearbox_fits() {
    use sim_components::catalog::search_motors;
    let entry = &machine_single_axis::ENTRY;
    let found = search_motors(entry, &entry.config(), "s120", &|a: &str| a.starts_with("1FK704"), Some("NRK"));
    assert_eq!(found.len(), 9);
    assert!(found.iter().all(|c| c.gearbox.is_empty() && c.result.is_some()), "{found:?}");
}

/// The cost of a search counts the motors that take the candidate: on the XYZ portal X and Y share the motor, Z has its
/// own ([motor.mz]), so a 1FK2103-2AH (1.18 kg) costs 2 * 1.18 = 2.36 kg there, not 3 * 1.18. And a one-motor search's
/// mass is that motor's with its own gearbox (Z has none by name: 1.18 kg).
#[test]
fn the_search_cost_counts_the_motors_that_take_the_candidate() {
    use sim_components::catalog::{search_motor, search_motors};
    let entry = sim_machines::load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/xyz-portal.toml"))
        .unwrap_or_else(|e| panic!("{e}"));
    let article = "1FK2103-2AH";
    let found = search_motors(entry, &entry.config(), "400v", &|a: &str| a == article, None);
    assert!(close(found[0].cost, 2.0 * 1.55, 1e-12), "{}", found[0].cost);
    let one = search_motor(entry, &entry.config(), "400v", &|a: &str| a == article, None, "mz").unwrap();
    assert!(close(one[0].cost, 1.55, 1e-12) && close(one[0].mass, 1.55, 1e-12), "{:?}", (one[0].cost, one[0].mass));
}

/// The EXCT-30 config passes every check with margin: in the worst case of both band modes. One at a time,
/// each of its 67 bounded values at its low and at its high bound (135 cycles); and all of them between their
/// bounds at once, 60 times. Its belt pretension, X jerk limit, input shaper and corner blending were chosen for
/// this (see the comments in the file): the slackest belt section keeps more than 100 N, the pulley shafts
/// carry less than the 1500 N of the lowest shaft rating the file allows for, and the tool is within 0.07 mm
/// in the second half of every dwell, against a tolerance of 0.1 mm.
///
/// The pulley shaft bearings ("pulley-bearing-life") pass too since the life modification factor a_ISO of ISO 281 is in
/// their life: 325800 h as written (31800 h without it), above 73000 h with each value at a bound alone and above
/// 51000 h in the 60 samples. At the worst corner of the bounds they do not (see the test below): that is a finding
/// about the estimates (Festo publishes neither the bearings nor their lubrication), held here so that it shows when
/// they change.
///
/// The bands one at a time are those the worst-corner search below starts with, and judged there.
#[test]
fn the_exct_30_config_passes_every_check_in_the_worst_case_of_both_band_modes() {
    use sim_components::analysis::{analyse_cycle, bounds, verdict_bands_sampled};
    let cfg = sim_components::load_config(&machine_t_gantry::ENTRY, machine_t_gantry::EXCT_30_CONFIG).unwrap();
    let bounded = bounds(&cfg).unwrap();
    assert!(bounded.len() >= 60 && bounded.contains(&("belt.pretension_n".to_string(), 350.0, 550.0)));
    exct_30_passes_with_margin(
        "sampled",
        &verdict_bands_sampled(&machine_t_gantry::ENTRY, &cfg, &bounded, 60, 1).unwrap(),
    );
    let cycle = analyse_cycle(&mut sim_components::Sim::new(&machine_t_gantry::ENTRY, &cfg).unwrap()).unwrap().duration;
    assert!((cycle - 2.048).abs() < 0.01, "cycle {cycle} s");
}

/// The EXCT-30's checks pass with margin in the worst case of the bands of `mode` (the test above).
fn exct_30_passes_with_margin(mode: &str, bands: &[sim_components::analysis::Band]) {
    let band = |check: &str| bands.iter().find(|b| b.verdict.check == check).unwrap().clone();
    let failed: Vec<_> = bands.iter().filter(|b| !b.ok || b.share < 1.0).collect();
    assert!(failed.is_empty(), "{mode}: {failed:?}");
    let bearing = band("pulley-bearing-life");
    assert!(bearing.ok && bearing.low > 40000.0, "{mode}: {bearing:?}");
    let (slack, settling, radial) = (band("belt-least-tension"), band("settling"), band("gearbox-radial-load"));
    assert!(
        slack.low > 100.0 && settling.high < 0.7e-4 && radial.high < 1500.0,
        "{mode}: slackest {} N, settling {} m, radial {} N",
        slack.low,
        settling.high,
        radial.high
    );
    // The highest belt tension is judged too, against the estimate of 2140 N (a 5 mm pitch belt as stiff as Festo's), and passes in the worst case.
    let tension = band("belt-tension");
    assert!(tension.verdict.limit == 2140.0 && tension.ok && tension.share == 1.0, "{mode}: {tension:?}");
    println!(
        "{mode}: slackest {:.1} N, settling {:.2e} m, radial load {:.0} N, tightest {:.0} N",
        slack.low, settling.high, radial.high, tension.high
    );
}

/// The EXCT-30 passes `settling` at the worst corner of its bounds that `verdict_worst` finds, with the second input
/// shaper at 17.5 Hz (with the 25 Hz shaper alone it was 0.115 mm against 0.1 mm), and so does every other check but
/// the pulley shaft bearings' life: about 10000 h there, with the pretension, the bearings' load rating and fatigue load
/// limit, the lubricant's viscosity and the cleanliness at their bad bounds (see the test above). About 2400 cycles,
/// each with the warm start's passes (it judges the thermal checks too): 85 s on all 16 threads of this machine.
#[test]
fn the_exct_30_config_passes_settling_at_the_worst_corner_of_its_bounds() {
    use sim_components::analysis::{bounds, verdict_worst_and_bands};
    let cfg = sim_components::load_config(&machine_t_gantry::ENTRY, machine_t_gantry::EXCT_30_CONFIG).unwrap();
    // The bands from the runs the search starts with, which are those of `verdict_bands`: 2 n + 1 cycles fewer, here and
    // in the test above, whose judgement of them is made here.
    let (worst, bands, runs) = verdict_worst_and_bands(&machine_t_gantry::ENTRY, &cfg, &bounds(&cfg).unwrap()).unwrap();
    exct_30_passes_with_margin("one at a time", &bands);
    let failed: Vec<_> = worst
        .iter()
        .filter(|w| !w.verdict.ok && w.verdict.check != "pulley-bearing-life")
        .map(|w| &w.verdict)
        .collect();
    assert!(failed.is_empty(), "{failed:?}");
    let settling = worst.iter().find(|w| w.verdict.check == "settling").unwrap();
    assert!(settling.verdict.value < 0.1e-3, "{:?}", settling.verdict);
    println!("{runs} cycles; settling at worst {:.4e} m", settling.verdict.value);
    // The worst is never better than the bands of one value at a time: "dc-link-energy" was reported at 4.47 J (its
    // margin is 0 at every corner where the resistor takes over, and the corner with the least room came out) against
    // bands up to 33 J.
    for band in bands {
        let id = (band.verdict.check, band.verdict.motor);
        let w = &worst.iter().find(|w| (w.verdict.check, w.verdict.motor) == id).unwrap().verdict;
        let below = sim_components::analysis::AT_LEAST.contains(&id.0);
        assert!(
            if below { w.value <= band.low } else { w.value >= band.high } && (band.ok || !w.ok),
            "{id:?}: worst {w:?}, bands {band:?}"
        );
    }
}

/// `drive.back_emf_constant_v_s_rad` sets the servo winding's back-EMF per speed apart from the torque constant
/// (0.45 N m/A in the single axis): 0.5 V s/rad where the key is given, the torque constant without it or with 0, and 0
/// with effects.back_emf off.
#[test]
fn the_back_emf_constant_key_sets_the_servo_winding_apart_from_the_torque_constant() {
    use sim_components::drive::DriveParams;
    let ke = |edit: &[&str]| {
        let mut cfg = machine_single_axis::hand_config();
        for e in edit {
            cfg.set_text(e).unwrap();
        }
        DriveParams::from_config(&cfg, 62.5e-6, 125e-6).unwrap().ke
    };
    assert_eq!(ke(&[]), 0.45);
    assert_eq!(ke(&["drive.back_emf_constant_v_s_rad = 0.5"]), 0.5);
    assert_eq!(ke(&["drive.back_emf_constant_v_s_rad = 0.0"]), 0.45);
    assert_eq!(ke(&["drive.back_emf_constant_v_s_rad = 0.5", "effects.back_emf = false"]), 0.0);
}

/// A linear motor's coil moves with the mover, joined by nothing elastic: the retuned gain keeps the config's crossover
/// over the whole moving mass. On the track the AL8021-0E's 0.6 kg coil makes the mover 1.651 kg against 1.251 kg (coil
/// 0.2 kg times one plus the inertia ratio 5.255, against 0.6 kg times 2.752), so 800 becomes 800 x 1.651 / 1.251 = 1056.
/// The geometric mean with the coil's ratio gave 1592, at which the loop rang at 2.6 times the motor's peak force.
#[test]
fn a_linear_motor_is_retuned_for_the_whole_moving_mass() {
    use sim_components::catalog::{inertia_ratios, with_parts};
    let entry = &machine_mover_track::ENTRY;
    let cfg = entry.config();
    let named = with_parts(entry, &cfg, "AL8021-0E", "beckhoff-400v", "").unwrap();
    let mass = |c: &sim_core::Config| {
        c.f64("motor.rotor_inertia_kgm2").unwrap() * (1.0 + inertia_ratios(entry, c).unwrap()[0])
    };
    assert!(close(mass(&cfg), 1.251, 1e-3) && close(mass(&named), 1.651, 1e-3), "{} {}", mass(&cfg), mass(&named));
    let gain = named.f64("drive.velocity_kp_nm_s_rad").unwrap();
    assert!(close(gain, 800.0 * 1.651 / 1.251, 1e-3), "{gain}");
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &named).unwrap()).unwrap();
    let failed: Vec<_> = sim_components::analysis::verdicts(&named, &load)
        .unwrap()
        .into_iter()
        .filter(|v| !v.ok && v.check == "motor-peak")
        .map(|v| v.value)
        .collect();
    assert!(failed.is_empty(), "{failed:?}");
}

/// The retuned velocity gain on the single axis (gain 0.025, rotor and gearbox 3.0e-5 kg m2, first resonance 65.8 Hz).
/// The inertia the motor turns comes from the machine: pulley radius x2 takes it from 1.3416e-4 to 4.3464e-4 kg m2,
/// a scaled gain of sqrt(3.24) = 1.800 times the config's, which the bound holds at the config's: the rotor is the same,
/// so is the crossover over it (`retuned`; 0.045 rings, phase margin 32 degrees). Gear ratio x2 shrinks it, unbounded:
/// 0.6463. The Bahr ELZ-125 (pulley radius 48 mm, resonance 160 Hz) scaled to 0.0573 ran at 2.05 times the motor's
/// peak; bounded it keeps 0.025 and passes. The 1FK2204-5AF (rotor 1.2e-4 kg m2, 4 times the config's) takes the scaled
/// gain, below 4 times the config's; the 1FK2103-4AH (1.4e-5 kg m2) the config's times its rotor's ratio, 0.467, below
/// the scaled one.
#[test]
fn the_retuned_gain_follows_the_inertia_the_machine_turns_and_stays_below_the_resonance() {
    use sim_components::catalog::{Parts, inertia_ratios, with_named, with_value};
    let entry = &machine_single_axis::ENTRY;
    let cfg = machine_single_axis::hand_config();
    let kp = |c: &sim_core::Config| c.f64("drive.velocity_kp_nm_s_rad").unwrap();
    let turned = |c: &sim_core::Config| {
        let rotor = c.f64("motor.rotor_inertia_kgm2").unwrap() + c.f64("gearbox.inertia_at_input_kgm2").unwrap();
        rotor * (1.0 + inertia_ratios(entry, c).unwrap()[0])
    };
    let wide = with_value(entry, &cfg, "geometry.pulley_radius_m", 0.04).unwrap();
    assert!(close(turned(&cfg), 1.3416e-4, 1e-4) && close(turned(&wide), 4.3464e-4, 1e-4), "{}", turned(&wide));
    assert!(close((turned(&wide) / turned(&cfg)).sqrt(), 1.800, 1e-3));
    assert_eq!(kp(&wide), kp(&cfg));
    let geared = with_value(entry, &cfg, "gearbox.ratio", 10.0).unwrap();
    assert!(close(kp(&geared) / kp(&cfg), 0.6463, 1e-4), "{}", kp(&geared) / kp(&cfg));
    let elz = with_named(entry, &cfg, &Parts { axis: "ELZ-125", ..Parts::of(&cfg).unwrap() }).unwrap();
    assert_eq!(kp(&elz), kp(&cfg));
    let load = sim_components::analysis::analyse_cycle(&mut sim_components::Sim::new(entry, &elz).unwrap()).unwrap();
    let verdicts = sim_components::analysis::verdicts(&elz, &load).unwrap();
    let failed: Vec<_> = verdicts.iter().filter(|v| !v.ok).map(|v| (v.check, v.value, v.limit)).collect();
    assert!(failed.is_empty(), "{failed:?}");
    eprintln!("ELZ-125: tracking error {:e} m, settling {:e} m", load.tracking_error_peak, load.dwell_error_peak);
    let motor = |article: &str| with_named(entry, &cfg, &Parts { motor: article, ..Parts::of(&cfg).unwrap() }).unwrap();
    let rotor = |c: &sim_core::Config| c.f64("motor.rotor_inertia_kgm2").unwrap();
    let heavy = motor("1FK2204-5AF");
    let scaled = kp(&cfg) * (turned(&heavy) / turned(&cfg) * rotor(&heavy) / rotor(&cfg)).sqrt();
    assert!(close(kp(&heavy), scaled, 1e-6) && scaled < 4.0 * kp(&cfg) && scaled > 2.0 * kp(&cfg), "{}", kp(&heavy));
    let light = motor("1FK2103-4AH");
    assert!(close(kp(&light), kp(&cfg) * rotor(&light) / rotor(&cfg), 1e-6), "{}", kp(&light));
}

/// A named S210 motor brings its S1 curve (`s1_curves_s210.csv`) on the supply the curve is read for, its 400 V one where
/// it has a rated point at 400 V; on the other supply, and for a motor without a curve, the config has none, also where
/// it had one of the motor before.
#[test]
fn a_named_motor_brings_its_s1_curve_on_its_supply_and_no_other_motors() {
    use sim_components::catalog::{Parts, with_named};
    let entry = &machine_single_axis::ENTRY;
    let rows: Vec<(f64, f64)> = csv("siemens/s1_curves_s210.csv")
        .into_iter()
        .filter(|r| r["article"] == "1FK2104-5AF")
        .map(|r| (r["speed_rad_s"].parse().unwrap(), r["torque_nm"].parse().unwrap()))
        .collect();
    assert!(rows.len() >= 5);
    let named = |cfg: &sim_core::Config, motor: &'static str, supply: &'static str| {
        with_named(entry, cfg, &Parts { motor, supply, ..Parts::of(cfg).unwrap() }).unwrap()
    };
    let curve = |c: &sim_core::Config| {
        let (w, t) = (c.f64s("motor.s1_curve_speed_rad_s"), c.f64s("motor.s1_curve_torque_nm"));
        w.ok().zip(t.ok()).map(|(w, t)| w.into_iter().zip(t).collect::<Vec<_>>())
    };
    let with = named(&entry.config(), "1FK2104-5AF", "400v");
    assert_eq!(curve(&with), Some(rows));
    assert_eq!(curve(&named(&entry.config(), "1FK2104-5AF", "230v")), None);
    // The curve of the motor before goes with it: the 1FK2106-6AF has none in the file.
    assert_eq!(curve(&named(&with, "1FK2106-6AF", "400v")), None);
    assert!(csv("siemens/s1_curves_s210.csv").iter().all(|r| r["article"] != "1FK2106-6AF"));
}

/// A motor named in `[parts.<id>]` has its velocity gain retuned as the shared one is for a motor named in `[parts]`
/// (`with_named`): on a machine file with one motor the two give the same gain, the per-motor one in
/// `drive.<id>.velocity_kp_nm_s_rad`, the shared gain staying the config's. A gain the config gives that motor stays.
#[test]
fn a_motor_named_per_motor_is_retuned_as_the_shared_one() {
    let entry = sim_machines::load_file(&catalog().join("../machines/single-axis.toml")).unwrap();
    let cfg = entry.config();
    let kp = |c: &sim_core::Config, key: &str| c.f64(key).unwrap();
    let mut shared = cfg.clone();
    shared.set_text("parts.motor = \"1FK2204-5AF\"").unwrap();
    let shared = sim_components::catalog::resolve(entry, &shared).unwrap();
    let own = |extra: &str| {
        let text = format!("{}\n[parts.m]\nmotor = \"1FK2204-5AF\"\n{extra}", cfg.to_text().unwrap());
        sim_components::catalog::resolve(entry, &sim_core::Config::parse(&text).unwrap()).unwrap()
    };
    let per_motor = own("");
    let gain = kp(&per_motor, "drive.m.velocity_kp_nm_s_rad");
    assert!(close(gain, kp(&shared, "drive.velocity_kp_nm_s_rad"), 1e-12), "{gain}");
    assert!(gain > 1.5 * kp(&cfg, "drive.velocity_kp_nm_s_rad"), "{gain}");
    assert_eq!(kp(&per_motor, "drive.velocity_kp_nm_s_rad"), kp(&cfg, "drive.velocity_kp_nm_s_rad"));
    assert_eq!(kp(&own("[drive.m]\nvelocity_kp_nm_s_rad = 0.0123\n"), "drive.m.velocity_kp_nm_s_rad"), 0.0123);
}

/// A guide set's carriage count that is not a whole number of at least 1 is refused where the config is resolved,
/// not taken as the four of a config without it.
#[test]
fn a_carriage_count_that_is_no_whole_number_is_refused() {
    let entry = &machine_single_axis::ENTRY;
    for (count, ok) in [("2.0", true), ("2.5", false), ("0.0", false)] {
        let text = format!("{}\n", entry.config().to_text().unwrap()).replacen(
            "[ratings]\n",
            &format!("[ratings]\nguide_carriages = {count}\n"),
            1,
        );
        let cfg = sim_core::Config::parse(&text).unwrap();
        let resolved = sim_components::catalog::resolve(entry, &cfg);
        assert_eq!(resolved.is_ok(), ok, "{count}: {:?}", resolved.err());
        if !ok {
            assert_eq!(resolved.err(), Some(sim_core::ConfigError::Invalid("ratings.guide_carriages".into())));
        }
    }
}

/// Every registered config and every machine file in `machines/` loads and resolves, and each of its motors judges its
/// S1 line by the curve of `s1_curves_s210.csv` where it names an S210 motor that has one at its supply's voltage (the
/// shared `[parts]` or its own `[parts.<id>]`), by the straight line otherwise: the per-motor configs of the arms, whose
/// default tables have no key of the curve, included.
#[test]
fn every_shipped_config_loads_and_judges_a_named_motor_by_its_s1_curve() {
    let motors: std::collections::HashMap<String, bool> = csv("siemens/motors_s210.csv")
        .into_iter()
        .map(|r| (r["part_number"].clone(), !r["rated_speed_400v_rad_s"].is_empty()))
        .collect();
    let curves = csv("siemens/s1_curves_s210.csv");
    let mut entries: Vec<&'static sim_core::MachineEntry> = sim_machines::MACHINES.to_vec();
    let mut files: Vec<_> = fs::read_dir(catalog().join("../machines")).unwrap().map(|e| e.unwrap().path()).collect();
    files.sort();
    for path in files.iter().filter(|p| p.extension().is_some_and(|e| e == "toml")) {
        entries.push(sim_machines::load_file(path).unwrap_or_else(|e| panic!("{}: {e}", path.display())));
    }
    let (mut with_curve, mut refused) = (0, Vec::new());
    for entry in entries {
        let cfg = entry.config();
        let loaded = sim_components::load_config(entry, &cfg.to_text().unwrap())
            .and_then(|_| sim_components::catalog::resolve(entry, &cfg));
        let resolved = match loaded {
            Ok(resolved) => resolved,
            Err(e) => {
                refused.push(format!("{}: {e:?}", entry.id));
                continue;
            }
        };
        let machine = (entry.build)(&resolved).unwrap();
        for m in machine.motors() {
            let name = |key: &str| {
                let at = |path: String| cfg.get(&path).ok().and_then(|v| v.as_str().map(String::from));
                at(format!("parts.{}.{key}", m.id)).or_else(|| at(format!("parts.{key}"))).unwrap_or_default()
            };
            let (article, mut supply) = (name("motor"), name("motor_supply"));
            if supply.is_empty() {
                supply = "400v".into(); // as `Parts::of` takes it
            }
            let voltage = supply.trim_start_matches("s210new-");
            let expected: Vec<[f64; 2]> = match motors.get(&article) {
                Some(&at_400) if voltage == if at_400 { "400v" } else { "230v" } => curves
                    .iter()
                    .filter(|r| r["article"] == article)
                    .map(|r| [r["speed_rad_s"].parse().unwrap(), r["torque_nm"].parse().unwrap()])
                    .collect(),
                _ => Vec::new(),
            };
            let own = sim_components::catalog::motor_config(&resolved, m.id).unwrap();
            let read = sim_components::drive::s1_curve_of(&own).unwrap();
            assert_eq!(read, expected, "{} motor {} ({article} at {supply})", entry.id, m.id);
            with_curve += usize::from(!read.is_empty());
        }
    }
    assert!(refused.is_empty(), "{refused:?}");
    // The arms' wrists, the SCARA, the palletiser and the arm on a track name the 1FK2104-5AF and others.
    assert!(with_curve >= 15, "{with_curve} motors with a curve");
}

/// A motor search inside a job (`with_progress`) is counted in it and stopped by its cancel, as the analyses' batches
/// are: the app's Cancel and a Python `Job` stop it. Two motors on the single axis: two candidates, both counted; the
/// same search in a job cancelled before its start simulates none and ends `Cancelled`.
#[test]
fn a_motor_search_counts_into_its_job_and_stops_when_cancelled() {
    use sim_components::analysis::{Cancelled, Progress, with_progress};
    use std::sync::{Arc, atomic::Ordering::Relaxed};
    let entry = &machine_single_axis::ENTRY;
    let cfg = entry.config();
    let wanted = |article: &str| ["1FK2104-4AF", "1FK2104-5AK"].contains(&article);
    let search = || sim_components::catalog::search_motors(entry, &cfg, "400v", &wanted, None);
    let job = Arc::new(Progress::default());
    let found = with_progress(&job, search).unwrap();
    assert_eq!((found.len(), job.total.load(Relaxed), job.done.load(Relaxed)), (2, 2, 2));
    let cancelled = Arc::new(Progress::default());
    cancelled.cancel.store(true, Relaxed);
    assert_eq!(with_progress(&cancelled, search).err(), Some(Cancelled));
    assert_eq!(cancelled.done.load(Relaxed), 0);
}

/// effects.iron_loss with effects.motor_thermal_nodes: Siemens' rated point (I_N at n_N) brings the winding to the rated
/// rise in the two-node model too. The 1FK2103-4AH at 400 V: I_0 = 1.87 A, I_N = 1.56 A. With two nodes the iron heats
/// the housing, whose rise the winding sees, (1 - s) R of R: the copper alone at I_0 and the copper at I_N plus that share
/// of the iron loss give the same rise, so P_fe = R_warm (I_0^2 - I_N^2) / (1 - s). Calibrated as for one node
/// (R_warm (I_0^2 - I_N^2)) the rated point settled at 88.7 K (s = 0.3) and 81.1 K (s = 0.5) of the 100 K.
#[test]
fn the_rated_point_settles_at_the_rated_rise_with_one_and_two_thermal_nodes() {
    use sim_components::drive::DriveParams;
    for nodes in [None, Some(0.3), Some(0.5)] {
        let mut cfg = machine_single_axis::ENTRY.config();
        sim_components::catalog::apply_motor(&mut cfg, "1FK2103-4AH", "400v").unwrap();
        cfg.set("effects.iron_loss", toml::Value::Boolean(true)).unwrap();
        cfg.set("effects.motor_thermal_nodes", toml::Value::Boolean(nodes.is_some())).unwrap();
        if let Some(s) = nodes {
            cfg.set("motor.winding_resistance_share", toml::Value::Float(s)).unwrap();
        }
        let p = DriveParams::from_config(&cfg, 62.5e-6, 125e-6).unwrap();
        let (i0, i_n) = (1.87, 1.56);
        assert!((p.stall_current - i0).abs() < 1e-9 && (p.rated_current - i_n).abs() < 1e-9);
        let rated = p.settled_rise(i_n, p.iron_loss_at(p.rated_speed));
        assert!((rated - p.rated_rise).abs() < 1e-6, "{nodes:?}: {rated} K against {} K", p.rated_rise);
        let by_hand = p.resistance_at(p.rated_rise) * (i0 * i0 - i_n * i_n) / (1.0 - nodes.unwrap_or(0.0));
        assert!((p.iron_loss_rated - by_hand).abs() < 1e-9 * by_hand, "{} W against {by_hand} W", p.iron_loss_rated);
        assert!((p.settled_rise(i0, 0.0) - p.rated_rise).abs() < 1e-6);
    }
}

/// An axis by name moves the guide's share of the drive's friction characteristic (`drive.friction_feedforward_*`,
/// "characteristic") to its own friction and pulley. The single axis's was worked out for 15 N + 20 N s/m through
/// r / i = 0.02 / 5 m and the gearbox's 0.95: (F_c + c_v w r / i) r / (i eta) = 0.064 N m at 2.5 rad/s and 0.147368 N m
/// at 250 rad/s of its 0.084 and 0.192. The Festo EGC-TB-KF-70 feeds 78 mm a turn (r = 0.078 / 2 pi = 12.4141 mm) with
/// 0.18 N m no-load torque, F_c = 0.18 / 0.0124141 = 14.4997 N through r / i = 0.00248282 m: 0.038219 and 0.070339 N m,
/// so the characteristic is 0.084 - 0.064 + 0.038219 = 0.058219 and 0.192 - 0.147368 + 0.070339 = 0.114970 N m. With the
/// machine's own friction in the feedforward it is left alone.
#[test]
fn a_catalogue_axis_moves_the_guide_share_of_the_friction_characteristic() {
    let mut cfg = machine_single_axis::hand_config();
    cfg.set_text("drive.friction_feedforward_model = \"characteristic\"").unwrap();
    sim_components::catalog::apply_axis(&mut cfg, "EGC-TB-KF-70", Some(&machine_single_axis::ENTRY)).unwrap();
    let torques = cfg.f64s("drive.friction_feedforward_torque_nm").unwrap();
    assert!((torques[0] - 0.058_219_2).abs() < 1e-6 && (torques[1] - 0.114_970_4).abs() < 1e-6, "{torques:?} N m");
    let mut machine = machine_single_axis::hand_config();
    machine.set_text("drive.friction_feedforward_model = \"machine\"").unwrap();
    sim_components::catalog::apply_axis(&mut machine, "EGC-TB-KF-70", Some(&machine_single_axis::ENTRY)).unwrap();
    assert_eq!(machine.f64s("drive.friction_feedforward_torque_nm").unwrap(), [0.084, 0.192]);
}

/// A gearbox by name moves the guide share of the friction characteristic to its own ratio and efficiency, alone or
/// after an axis, whichever `[parts]` puts in first. The Neugart PLE040-9-10 is i = 10, eta = 0.98. With the
/// EGC-TB-KF-70 (r = 12.4141 mm, F_c = 14.4997 N, c_v the config's 20 N s/m; see above) through r / i = 1.24141 mm:
/// (F_c + c_v w r / i) r / (i eta) = 0.018446 N m at 2.5 rad/s and 0.026230 N m at 250 rad/s, so the characteristic is
/// 0.084 - 0.064 + 0.018446 = 0.038446 and 0.192 - 0.147368 + 0.026230 = 0.070862 N m (until 14 December 2026 the
/// axis's share stayed at i = 5, eta = 0.95: 0.058219 and 0.114970). The gearbox alone on the config's guide (15 N,
/// r = 0.02 m, r / i = 2 mm): 15.1 * 0.002 / 0.98 = 0.030816 and 25 * 0.002 / 0.98 = 0.051020 N m, so 0.050816 and
/// 0.095652 N m (it stayed 0.084 and 0.192).
#[test]
fn a_catalogue_gearbox_moves_the_guide_share_of_the_friction_characteristic_to_its_ratio() {
    let entry = &machine_single_axis::ENTRY;
    let characteristic = |parts: &[&str]| {
        let mut cfg = machine_single_axis::hand_config();
        cfg.set_text("drive.friction_feedforward_model = \"characteristic\"").unwrap();
        parts.iter().for_each(|part| cfg.set_text(part).unwrap());
        let resolved = sim_components::catalog::resolve(entry, &cfg).unwrap();
        resolved.f64s("drive.friction_feedforward_torque_nm").unwrap()
    };
    let both = characteristic(&["parts.axis = \"EGC-TB-KF-70\"", "parts.gearbox = \"PLE040-9-10\""]);
    assert!((both[0] - 0.038_446_0).abs() < 1e-6 && (both[1] - 0.070_861_7).abs() < 1e-6, "{both:?} N m");
    let alone = characteristic(&["parts.gearbox = \"PLE040-9-10\""]);
    assert!((alone[0] - 0.050_816_3).abs() < 1e-6 && (alone[1] - 0.095_652_0).abs() < 1e-6, "{alone:?} N m");
}

/// A guide set by name (a mechanical axis) moves the guide share of the friction characteristic too: four HIWIN HGH15CA
/// carriages drag 4 x 4.7 N in their seals, 18.8 N more on the guide's 15 N, through r / (i eta) = 0.02 / (5 * 0.95) m
/// 0.079158 N m more at every speed: 0.163158 and 0.271158 N m (until 14 December 2026 it stayed 0.084 and 0.192).
#[test]
fn a_catalogue_guide_set_moves_the_guide_share_of_the_friction_characteristic() {
    let mut cfg = machine_single_axis::hand_config();
    cfg.set_text("drive.friction_feedforward_model = \"characteristic\"").unwrap();
    sim_components::catalog::apply_axis(&mut cfg, "HGH15CAx4", Some(&machine_single_axis::ENTRY)).unwrap();
    let torques = cfg.f64s("drive.friction_feedforward_torque_nm").unwrap();
    assert!((torques[0] - 0.163_157_9).abs() < 1e-6 && (torques[1] - 0.271_157_9).abs() < 1e-6, "{torques:?} N m");
}

/// A gearbox by name brings its thermal input speed n1N as `ratings.gearbox_rated_input_speed_rpm`, though the config
/// had none: the Neugart PLE040 3:1 prints 5000 r/min (523.599 rad/s in the file).
#[test]
fn a_catalogue_gearbox_brings_its_thermal_input_speed() {
    let mut cfg = machine_single_axis::ENTRY.config();
    assert!(cfg.f64("ratings.gearbox_rated_input_speed_rpm").is_err());
    sim_components::catalog::apply_gearbox(&mut cfg, "PLE040-9-3").unwrap();
    let rated = cfg.f64("ratings.gearbox_rated_input_speed_rpm").unwrap();
    assert!((rated - 5000.0).abs() < 1e-6, "{rated} r/min");
}
