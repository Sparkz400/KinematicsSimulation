//! `design::resize`: a machine in another size with everything that hangs on its dimensions, against its laws worked out
//! by hand, and every machine's laws for completeness.

use sim_components::Sim;
use sim_components::analysis::analyse_cycle;
use sim_components::design::{dimensions, resize};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::{MACHINES, find, load_file};
use std::path::Path;

fn delta() -> (&'static MachineEntry, Config) {
    let entry = find("delta-d3").unwrap();
    (entry, sim_components::catalog::resolve(entry, &entry.config()).unwrap())
}

fn sized(values: &[(&str, f64)]) -> Result<Config, ConfigError> {
    let (entry, cfg) = delta();
    resize(entry, &cfg, &values.iter().map(|(k, v)| (k.to_string(), *v)).collect::<Vec<_>>())
}

/// The delta's upper arm from 0.4 to 0.5 m (r = 1.25), its forearm from 0.95 to 1.14 m (r = 1.2) and its platform from 0.05
/// to 0.06 m (r = 1.2), by hand from the shipped values:
///
/// ```text
/// arm      0.531 (0.648 + 0.352 r) = 0.577728 kg (the hub 0.344 stays, the tube 0.187 r), centre 0.0704 r^1.65 =
///          0.101738 m, inertia 0.0103 (0.034 + 0.966 r^3) = 0.0197834 kg m^2
///          65000 / r = 52000 N m/rad, 400000 / r^3 = 204800 N/m
///          5 r^0.5 = 5.590170 N m s/rad, 15 r^-1.5 = 10.733126 N s/m
/// forearm  0.5 (0.49 + 0.51 r) = 0.551 kg the pair, spin 1.1e-5 r = 1.32e-5 kg m^2
/// platform 1.2 (0.82 + 0.18 r^2) = 1.29504 kg
/// ```
#[test]
fn a_resized_delta_weighs_and_bends_by_the_hand_laws() {
    let cfg =
        sized(&[("geometry.upper_arm_m", 0.5), ("geometry.forearm_m", 1.14), ("geometry.platform_radius_m", 0.06)])
            .unwrap();
    for (key, by_hand) in [
        ("geometry.upper_arm_m", 0.5),
        ("mass.upper_arm_kg", 0.577728),
        ("mass.upper_arm_cg_m", 0.0704 * 1.25_f64.powf(1.65)),
        ("mass.upper_arm_inertia_kgm2", 0.0197834),
        ("upper_arm.bending_stiffness_nm_rad", 52000.0),
        ("upper_arm.lateral_stiffness_n_m", 204800.0),
        ("upper_arm.bending_damping_nm_s_rad", 5.590170),
        ("upper_arm.lateral_damping_n_s_m", 10.733126),
        ("mass.forearm_pair_kg", 0.551),
        ("mass.forearm_rod_spin_inertia_kgm2", 1.32e-5),
        ("mass.platform_kg", 1.29504),
        // What hangs on no dimension stays.
        ("mass.elbow_kg", 0.3),
        ("mass.payload_kg", 3.0),
        ("workspace.radius_m", 0.6),
    ] {
        let got = cfg.f64(key).unwrap();
        sim_core::testkit::record_check(key, by_hand, got, 1e-6 * by_hand);
        assert!((got - by_hand).abs() <= 1e-6 * by_hand, "{key}: {got} against {by_hand}");
    }
    // The estimate's bounds go along: the arm's mass from [0.4, 0.7] kg to 1.088 times that.
    let bounds = cfg.f64s("bounds.mass.upper_arm_kg").unwrap();
    assert!((bounds[0] - 0.4352).abs() < 1e-12 && (bounds[1] - 0.7616).abs() < 1e-12, "{bounds:?}");
}

/// A size the machine already has changes nothing, to the bit; two steps come to the same as one.
#[test]
fn the_same_size_is_the_same_config() {
    let (_, cfg) = delta();
    assert!(sized(&[]).unwrap() == cfg);
    assert!(sized(&[("geometry.upper_arm_m", 0.4), ("geometry.forearm_m", 0.95)]).unwrap() == cfg);
    let there = sized(&[("geometry.upper_arm_m", 0.5), ("geometry.upper_arm_m", 0.4)]).unwrap();
    for key in ["mass.upper_arm_inertia_kgm2", "upper_arm.lateral_stiffness_n_m"] {
        let (a, b) = (there.f64(key).unwrap(), cfg.f64(key).unwrap());
        assert!((a - b).abs() < 1e-12 * b, "{key}: {a} against {b}");
    }
}

/// What cannot be resized is refused with its reason: a value that is no dimension, one beyond its range, arms too short
/// for the working range.
#[test]
fn sizes_the_machine_cannot_have_are_refused() {
    let refused = |values: &[(&str, f64)]| match sized(values) {
        Err(ConfigError::Part(key, detail)) => (key, detail),
        other => panic!("{other:?}"),
    };
    let (key, detail) = refused(&[("mass.payload_kg", 4.0)]);
    assert!(key == "error-design-dimension" && detail.contains("geometry.upper_arm_m"), "{key} {detail}");
    for value in [0.9, 0.1, f64::NAN, -0.4] {
        assert_eq!(refused(&[("geometry.upper_arm_m", value)]).0, "error-design-range", "{value}");
    }
    let (_, detail) = refused(&[("geometry.upper_arm_m", 0.2), ("geometry.forearm_m", 0.475)]);
    assert_eq!(detail, "[workspace]");
}

/// Every machine's laws name values its config has, and none is forgotten: each number in a table a law touches either
/// follows a dimension, is one, or is listed in the file's `stays`.
#[test]
fn every_value_beside_a_scaled_one_has_a_law_or_is_said_to_stay() {
    let mut with_laws = 0;
    for entry in MACHINES.iter().copied().chain(files()).filter(|e| !e.design.is_empty()) {
        with_laws += 1;
        let cfg = entry.config();
        let file: toml::Table = entry.design.parse().unwrap();
        let mut named: Vec<String> = Vec::new();
        for d in dimensions(entry) {
            let now = cfg.f64(&d.key).unwrap();
            assert!(d.min < now && now < d.max, "{}: {} = {now}", entry.id, d.key);
            named.push(d.key);
            named.extend(d.scales.into_iter().map(|s| s.key));
        }
        let sums = file.get("sum").and_then(|s| s.as_array()).into_iter().flatten();
        named.extend(sums.map(|s| s["key"].as_str().unwrap().to_string()));
        let table = |key: &str| key.split('.').next().unwrap().to_string();
        let tables: Vec<String> = named.iter().map(|k| table(k)).collect();
        named.extend(file["stays"].as_array().unwrap().iter().map(|v| v.as_str().unwrap().to_string()));
        for key in &named {
            assert!(cfg.f64(key).is_ok(), "{}: {key} is no number of the config", entry.id);
        }
        for key in cfg.number_keys().iter().filter(|k| tables.contains(&table(k))) {
            assert!(named.contains(key), "{}: {key} has no law and is not in `stays`", entry.id);
        }
    }
    assert_eq!(with_laws, 6 + files().len(), "every machine file has laws of size");
}

/// Every machine file of `machines/`.
fn files() -> Vec<&'static sim_core::MachineEntry> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
    let mut paths: Vec<_> = std::fs::read_dir(dir).unwrap().map(|f| f.unwrap().path()).collect();
    paths.sort();
    paths.iter().filter(|p| p.extension().is_some_and(|e| e == "toml")).map(|p| load_file(p).unwrap()).collect()
}

/// Every machine file at both ends of every dimension: the machine builds, and where all of a belt section's free spans
/// are listed they still add up to it, at zero and in what they gain per metre of each axis (the belt stays closed).
#[test]
fn every_machine_file_keeps_its_belts_closed_in_another_size() {
    let mut closed = 0;
    for entry in files() {
        let cfg = entry.config();
        let own = |d: &sim_components::design::Dimension, value| (d.key.clone(), value);
        // Each at its ends, and all together a quarter of the way to their largest.
        let mut sizes: Vec<_> =
            dimensions(entry).iter().flat_map(|d| [d.min, d.max].map(|value| vec![own(d, value)])).collect();
        let larger = |d: &sim_components::design::Dimension| 0.75 * cfg.f64(&d.key).unwrap() + 0.25 * d.max;
        sizes.push(dimensions(entry).iter().map(|d| own(d, larger(d))).collect());
        for size in sizes {
            let cfg = sim_components::design::sized(entry, &cfg, &size).unwrap();
            let what = format!("{} {size:?}", entry.id);
            (entry.build)(&cfg).unwrap_or_else(|e| panic!("{what}: {e:?}"));
            let number = |v: &toml::Value| match v {
                toml::Value::String(path) => cfg.f64(path).unwrap(),
                v => v.as_float().or(v.as_integer().map(|i| i as f64)).unwrap(),
            };
            let nodes =
                |list: &str| cfg.get(&format!("machine.{list}")).map_or(vec![], |v| v.as_array().unwrap().clone());
            let spans = nodes("span");
            for section in nodes("section") {
                let of = spans.iter().filter(|s| s["section"] == section["id"]);
                let lengths: Vec<f64> = of.map(|s| number(&s["length_m"])).collect();
                assert!(lengths.iter().all(|l| *l > 0.0), "{what}: {lengths:?}");
                if !lengths.is_empty() {
                    closed += 1;
                    let (sum, whole) = (lengths.iter().sum::<f64>(), number(&section["length_m"]));
                    assert!((sum - whole).abs() < 1e-9, "{what}: {} is {whole}, its spans {sum}", section["id"]);
                }
            }
        }
    }
    assert!(closed > 100, "{closed}");
}

/// The gantry with twice the X stroke and a Z of 0.75 m (r = 1.5): the beam still spans the stroke and 0.15 m beyond each
/// end, 2 + 0.3 m, and sags by m g L^3 / (48 E I) as 2.3^3 / 1.3^3 = 5.54 times as much; the tool hangs 0.2 m + the stroke
/// below the carriage, its centre half the stroke's growth lower; the Z axis weighs 3.25 + 3.5 x 0.5 x 1.5 = 5.875 kg.
/// The structure: 4 + 5.875 + 3.5 x 2.3 = 17.925 kg.
#[test]
fn a_resized_gantry_keeps_its_beam_on_its_posts() {
    let entry = find("t-gantry").unwrap();
    let cfg = sim_components::catalog::resolve(entry, &machine_t_gantry::hand_config()).unwrap();
    let values = [("geometry.stroke_x_m".to_string(), 2.0), ("geometry.stroke_z_m".to_string(), 0.75)];
    let cfg = resize(entry, &cfg, &values).unwrap();
    for (key, by_hand) in [
        ("beam.span_m", 2.3),
        ("geometry.z_tool_drop_m", 0.95),
        ("geometry.z_com_drop_m", 0.425),
        ("mass.z_axis_kg", 5.875),
        ("mass.carriage_kg", 4.0),
    ] {
        let got = cfg.f64(key).unwrap();
        assert!((got - by_hand).abs() < 1e-9, "{key}: {got} against {by_hand}");
    }
    let mass = sim_components::design::structure_mass(entry, &cfg).unwrap();
    assert!((mass - 17.925).abs() < 1e-9, "{mass}");
}

/// A machine file brings its own laws (`[design]`): the portal's X stroke from 1 to 1.6 m takes the belt over its far idler
/// from 2.3 to 3.5 m and the idler from 1.1 to 1.7 m, and the machine runs its cycle. A law that names no number, and a
/// dimension that does not hold the file's own size, are refused by their key.
#[test]
fn a_machine_file_brings_its_own_laws() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/xyz-portal.toml");
    let portal = load_file(&path).unwrap();
    let cfg = sim_components::catalog::resolve(portal, &portal.config()).unwrap();
    let cfg = resize(portal, &cfg, &[("geometry.stroke_x_m".to_string(), 1.6)]).unwrap();
    for (key, by_hand) in [("geometry.belt_x_m", 3.5), ("geometry.span_x_back_m", 1.7), ("geometry.idler_x_m", 1.7)] {
        let got = cfg.f64(key).unwrap();
        assert!((got - by_hand).abs() < 1e-9, "{key}: {got} against {by_hand}");
    }
    let load = analyse_cycle(&mut Sim::new(portal, &cfg).unwrap()).unwrap();
    assert!(!load.tripped);
    let text = std::fs::read_to_string(&path).unwrap();
    for (from, to, key) in [
        ("key = \"geometry.belt_x_m\"", "key = \"geometry.no_such_m\"", "geometry.no_such_m"),
        ("min = 0.4", "min = 1.4", "design.dimension[0]"),
        ("power = 4.0", "powr = 4.0", "powr"),
    ] {
        let error = sim_machines::load_text(&text.replace(from, to), "broken").err().unwrap();
        assert!(format!("{error:?}").contains(key), "{error:?} without {key}");
    }
}
