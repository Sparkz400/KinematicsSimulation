//! What every value of every shipped config has to hold: the registered machines' defaults, the other config files of
//! the machine crates (`crates/machine-*/*.toml`, `config/*.toml`) and the machine files in `machines/`. All that are
//! out are named at once.

use sim_core::Config;
use std::path::Path;

/// (name, text) of every shipped config: a fragment without `format_version` stands in the registered default it is
/// joined into.
fn shipped() -> Vec<(String, String)> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut out: Vec<(String, String)> =
        sim_machines::MACHINES.iter().map(|e| (e.id.to_string(), e.default_config.to_string())).collect();
    let crates = std::fs::read_dir(root.join("crates")).unwrap().flatten().map(|d| d.path());
    let machines = crates.filter(|d| d.file_name().unwrap().to_string_lossy().starts_with("machine-"));
    let mut folders: Vec<_> = machines.flat_map(|d| [d.join("config"), d]).collect();
    folders.push(root.join("machines"));
    for file in folders.iter().filter_map(|f| std::fs::read_dir(f).ok()).flatten().flatten().map(|f| f.path()) {
        let config = file.extension().is_some_and(|e| e == "toml") && !file.ends_with("Cargo.toml");
        if config
            && let Ok(text) = std::fs::read_to_string(&file)
            && text.lines().any(|l| l.starts_with("format_version"))
        {
            out.push((file.strip_prefix(&root).unwrap().display().to_string(), text));
        }
    }
    assert!(out.len() > 70, "{} configs", out.len());
    out
}

/// The tables `[name]` and `[name.<id>]` of a config, each with the shared table's values under its own; the bool says
/// whether the table has a value of its own for `key`.
fn tables(cfg: &Config, name: &str) -> Vec<(String, toml::Table)> {
    let Some(shared) = cfg.get(name).ok().and_then(|t| t.as_table().cloned()) else { return Vec::new() };
    let (own, base): (Vec<_>, Vec<_>) = shared.into_iter().partition(|(_, v)| v.is_table());
    let base = toml::Table::from_iter(base);
    let mut out = vec![(name.to_string(), base.clone())];
    for (id, table) in own {
        let mut merged = base.clone();
        merged.extend(table.as_table().unwrap().clone());
        out.push((format!("{name}.{id}"), merged));
    }
    out
}

fn number(table: &toml::Table, key: &str) -> Option<f64> {
    table.get(key).and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64)))
}

/// The stiffness curve of each gearbox (`stiffness_nm_rad` to T1, K2 to T2, K3 beyond) is one gearbox's: a gear
/// stiffens with its load, so K1 <= K2 <= K3 and T1 <= T2, and a motor's own `[gearbox.<id>]` with a stiffness of its
/// own has its own K2 and K3, not the shared table's. Until 24 December 2026 the scissor lift's NRB080 (35753 N m/rad)
/// fell to the 10000 N m/rad of the portals' belt gearbox above 40 N m, and seventeen motors' own gearboxes took the
/// shared one's curve.
#[test]
fn every_gearbox_stiffness_curve_is_one_gearboxs() {
    let mut wrong = Vec::new();
    for (name, text) in shipped() {
        let cfg = Config::parse(&text).unwrap();
        for (table, g) in tables(&cfg, "gearbox") {
            let value = |key: &str| number(&g, key);
            let Some(k2) = value("stiffness_k2_nm_rad") else { continue };
            let k = [value("stiffness_nm_rad").unwrap(), k2, value("stiffness_k3_nm_rad").unwrap()];
            let t = [value("stiffness_t1_nm").unwrap(), value("stiffness_t2_nm").unwrap()];
            if !(k[0] <= k[1] && k[1] <= k[2] && t[0] <= t[1]) {
                wrong.push(format!("{name} [{table}]: K1, K2, K3 {k:?} N m/rad, T1, T2 {t:?} N m"));
            }
            let own = |key: &str| cfg.get(&format!("{table}.{key}")).is_ok();
            if own("stiffness_nm_rad") && !(own("stiffness_k2_nm_rad") && own("stiffness_k3_nm_rad")) {
                wrong.push(format!("{name} [{table}]: a stiffness of its own with another gearbox's K2 and K3"));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The deltas' upper arms are one part each: the carbon tube its stiffness is of and the hub it is clamped by. By hand,
/// with a tube of outer diameter d, wall w and length L at 1550 kg/m^3 and an aluminium disc D x b at 2700 kg/m^3:
///
/// ```text
/// m_t = 1550 pi (d - w) w L, m_h = 2700 pi D^2 / 4 b
/// mass m_t + m_h, centre m_t L / 2 / (m_t + m_h), inertia about the shoulder m_t L^2 / 3 + m_h D^2 / 8
/// 50 x 2 mm, 0.4 m, 90 x 20 mm:     0.187 + 0.344 kg, 0.0705 m, 0.01032 kg m^2, 3 E I / L = 65250 N m/rad (E 100 GPa)
/// 60 x 2.5 mm, 0.4 m, 110 x 25 mm:  0.280 + 0.641 kg, 0.0608 m, 0.01590 kg m^2
/// 60 x 2.5 mm, 0.5 m, 110 x 25 mm:  0.350 + 0.641 kg, 0.0883 m, 0.03014 kg m^2
/// ```
///
/// Until 24 December 2026 the arms weighed 0.9, 1.2 and 1.4 kg as uniform tubes, four times their sections.
#[test]
fn the_deltas_upper_arms_weigh_what_their_tubes_and_hubs_do() {
    let pi = std::f64::consts::PI;
    let mut seen = 0;
    for (name, text) in shipped() {
        let cfg = Config::parse(&text).unwrap();
        let (Ok(length), Ok(mass)) = (cfg.f64("geometry.upper_arm_m"), cfg.f64("mass.upper_arm_kg")) else { continue };
        // The wafer handler's upper arm is a housing whose inertia is about its own centre.
        let Ok(centre) = cfg.f64("mass.upper_arm_cg_m") else { continue };
        let thin = cfg.f64("upper_arm.bending_stiffness_nm_rad");
        let ([d, w], [disc, b]) =
            if thin.is_ok() { ([0.05, 0.002], [0.09, 0.02]) } else { ([0.06, 0.0025], [0.11, 0.025]) };
        let (tube, hub) = (1550.0 * pi * (d - w) * w * length, 2700.0 * pi / 4.0 * disc * disc * b);
        let near = |key: &str, got: f64, by_hand: f64| {
            assert!((got - by_hand).abs() <= 0.02 * by_hand, "{name}: {key} {got} against {by_hand}");
        };
        near("mass", mass, tube + hub);
        near("centre", centre, tube * length / 2.0 / (tube + hub));
        let inertia = tube * length * length / 3.0 + hub * disc * disc / 8.0;
        near("inertia", cfg.f64("mass.upper_arm_inertia_kgm2").unwrap(), inertia);
        if let Ok(k) = thin {
            let i = pi / 64.0 * (d.powi(4) - (d - 2.0 * w).powi(4));
            near("stiffness", k, 3.0 * 1e11 * i / length);
        }
        if let Ok(own) = cfg.f64("upper_arm.tube_outer_diameter_m") {
            assert_eq!([own, cfg.f64("upper_arm.tube_wall_m").unwrap()], [d, w], "{name}");
        }
        seen += 1;
    }
    assert!(seen >= 10, "{seen} arms");
}

/// A toothed pulley has whole teeth: 2 pi r is a whole number of the belt's pitch, 5 mm for the shipped AT5 and HTD 5
/// belts (the AT10's 10 mm is two of them). Until 24 December 2026 the belt axes turned 20 mm pulleys, 2 pi 20 / 5 =
/// 25.13 teeth of an AT5.
#[test]
fn every_toothed_pulley_has_whole_teeth() {
    let (mut wrong, mut seen) = (Vec::new(), 0);
    for (name, text) in shipped() {
        let cfg = Config::parse(&text).unwrap();
        let Ok(radius) = cfg.f64("geometry.pulley_radius_m") else { continue };
        let teeth = std::f64::consts::TAU * radius / 0.005;
        seen += 1;
        if (teeth - teeth.round()).abs() > 0.01 {
            wrong.push(format!("{name}: {teeth} teeth"));
        }
    }
    assert!(seen > 15, "{seen} pulleys");
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The shipped ball screws are HIWIN's nuts at the preload the config chooses, so naming the same screw changes
/// nothing. By hand for the 15-10K3-FDC-3 of `portal-c`: C = 9120.18 N and K = 333.4 N/um at 10 % of C (912 N); at 4 %
/// of C, 365 N, M38 gives 0.8 x 333.4 x 0.4^(1/3) = 196.5 N/um. At 10 % it is the printed 333.4.
#[test]
fn a_screw_by_name_keeps_the_configs_preload_class_and_takes_the_stiffness_at_it() {
    let text = shipped().into_iter().find(|(n, _)| n.ends_with("portal-c.toml")).unwrap().1;
    let shipped = Config::parse(&text).unwrap();
    let named = |share: Option<f64>| {
        let mut cfg = shipped.clone();
        if let Some(share) = share {
            cfg.set("screw_z.preload_n", toml::Value::Float(share * 9120.18)).unwrap();
        }
        sim_components::catalog::apply_axis(&mut cfg, "15-10K3-FDC-3", None).unwrap();
        (cfg.f64("screw_z.nut_stiffness_n_m").unwrap(), cfg.f64("screw_z.preload_n").unwrap())
    };
    let (k, p) = named(None);
    assert!((k / 196.5e6 - 1.0).abs() < 1e-3 && (p / 365.0 - 1.0).abs() < 1e-3, "{k} at {p}");
    for key in ["nut_stiffness_n_m", "preload_n", "dynamic_load_rating_n", "root_diameter_m", "max_dn"] {
        let key = format!("screw_z.{key}");
        let mut cfg = shipped.clone();
        sim_components::catalog::apply_axis(&mut cfg, "15-10K3-FDC-3", None).unwrap();
        let (is, was) = (cfg.f64(&key).unwrap(), shipped.f64(&key).unwrap());
        assert!((is / was - 1.0).abs() < 1e-3, "{key}: {is} against the shipped {was}");
    }
    let (k, p) = named(Some(0.1));
    assert!((k / 333.4e6 - 1.0).abs() < 1e-3 && (p / 912.0 - 1.0).abs() < 1e-3, "{k} at {p}");
}

/// Every number of a shipped config, of its `[bounds]` and of the example lines says where it comes from: `[catalogue]`,
/// `[cad]`, `[derived]`, `[requirement]`, `[chosen]`, `[estimate]` or "placeholder" in the comment on its line, above its
/// block or above its table's header (`report::sources`). Until 24 December 2026 every second one had none.
#[test]
fn every_number_says_where_it_comes_from() {
    use sim_components::{provenance, report};
    let mut files = shipped();
    for name in ["line.toml", "line-buffer.toml"] {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name);
        // A line file has no version, which `Config` asks for.
        let text = std::fs::read_to_string(path).unwrap();
        files.push((name.to_string(), format!("format_version = 1\n{text}")));
    }
    let (mut without, mut seen) = (Vec::new(), 0);
    for (name, text) in &files {
        let marks = report::sources(text);
        for (path, value) in provenance::canonical(&Config::parse(text).unwrap()) {
            if path == "format_version" || !(value.is_float() || value.is_integer()) {
                continue;
            }
            seen += 1;
            if report::mark(&marks, &provenance::marked_path(&path)).is_none() {
                without.push(format!("{name}: {path} = {value}"));
            }
        }
    }
    assert!(seen > 20_000, "{seen} numbers");
    assert!(
        without.is_empty(),
        "{} of {seen} without a mark, e.g.\n{}",
        without.len(),
        without[..without.len().min(40)].join("\n")
    );
}

/// A motor whose table in the default config names a few of its values takes every other value the motors share too, as its own.
#[test]
fn a_motor_with_a_table_of_its_own_takes_any_value_of_the_shared_one() {
    let mut tried = 0;
    for entry in sim_machines::MACHINES {
        let default = entry.config();
        for table in sim_components::catalog::PER_MOTOR_TABLES {
            let Some(shared) = default.get(table).ok().and_then(|v| v.as_table()) else { continue };
            for (id, own) in shared.iter().filter_map(|(id, v)| Some((id, v.as_table()?))) {
                let Some((key, value)) = shared.iter().find(|(k, v)| v.is_float() && !own.contains_key(*k)) else {
                    continue;
                };
                let mut cfg = default.clone();
                let edit = format!("{table}.{id}.{key} = {value}");
                sim_components::set_config_text(entry, &mut cfg, &edit)
                    .unwrap_or_else(|e| panic!("{} {edit}: {e:?}", entry.id));
                assert_eq!(cfg.get(&format!("{table}.{id}.{key}")).unwrap(), value, "{} {edit}", entry.id);
                tried += 1;
            }
        }
    }
    assert!(tried > 5, "{tried}");
}

/// CONTRIBUTING, "Evidence first": an estimate has low and high bounds. So every `[estimate]` (or "placeholder") of a
/// shipped config has a `[bounds]` entry; a list cannot have one, so no list is an estimate. Bounds lie around their
/// value, also of a catalogue value and with the values of the parts the config names put in. Until 26 December 2026
/// 5,902 of 8,806 estimates had none.
#[test]
fn every_estimate_has_bounds_around_it() {
    use sim_components::{catalog, provenance};
    let (mut out, mut seen) = (Vec::new(), 0);
    // A crate's common.toml is judged joined with each of its machines, whose text holds the bounds.
    for (name, text) in shipped().into_iter().filter(|(name, _)| !name.ends_with("common.toml")) {
        let cfg = Config::parse(&text).unwrap();
        for input in provenance::inventory(&text, cfg.table(), None) {
            seen += usize::from(input.source.uncertain());
            match input.coverage() {
                "inside" | "unspecified" | "switch" | "bound" => {}
                state => out.push(format!("{name}: {} = {} is {state}", input.path, input.value)),
            }
        }
    }
    for entry in sim_machines::MACHINES {
        let resolved = catalog::resolve(entry, &entry.config()).unwrap();
        for input in provenance::inventory("", resolved.table(), None).iter().filter(|i| i.bounds.is_some()) {
            if input.coverage() != "inside" {
                out.push(format!(
                    "{} with its parts: {} = {} is {}",
                    entry.id,
                    input.path,
                    input.value,
                    input.coverage()
                ));
            }
        }
    }
    assert!(seen > 3000, "{seen} estimates");
    assert!(out.is_empty(), "{} values, e.g.\n{}", out.len(), out[..out.len().min(40)].join("\n"));
}

/// A motor with a holding brake turns the brake's armature too: its rotor is the catalogue's row with brake. Until 27 December
/// 2026 the 1FK2105-4AF's of 45 configs had 1.7e-4 kg m2 beside a brake of 8 N m, where D 32 gives 2.6e-4.
#[test]
fn a_motor_with_a_brake_has_the_rotor_with_the_brake() {
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../catalog/siemens/motors_s210.csv");
    let table = std::fs::read_to_string(file).unwrap();
    let mut lines = table.lines().filter(|l| !l.starts_with('#')).map(|l| l.split(',').collect::<Vec<_>>());
    let header = lines.next().unwrap();
    let column = |name: &str| header.iter().position(|h| *h == name).unwrap();
    let (bare, braked) = (column("rotor_inertia_kgm2"), column("rotor_inertia_with_brake_kgm2"));
    let rows: Vec<(String, f64, f64)> =
        lines.filter_map(|r| Some((r[0].to_string(), r[bare].parse().ok()?, r[braked].parse().ok()?))).collect();
    let (mut seen, mut out) = (0, Vec::new());
    for (name, text) in shipped() {
        let cfg = Config::parse(&text).unwrap();
        for (path, motor) in tables(&cfg, "motor") {
            let (Some(rotor), Some(brake)) = (number(&motor, "rotor_inertia_kgm2"), number(&motor, "brake_torque_nm"))
            else {
                continue;
            };
            let near = |a: f64| (rotor / a - 1.0).abs() < 1e-3;
            for (part, bare, braked) in rows.iter().filter(|r| brake > 0.0 && text.contains(&r.0)) {
                seen += usize::from(near(*braked));
                if near(*bare) {
                    out.push(format!("{name}: {path} {part} {rotor}, with brake {braked}"));
                }
            }
        }
    }
    assert!(seen > 40 && out.is_empty(), "{seen} with brake; without:\n{}", out.join("\n"));
}
