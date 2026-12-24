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
