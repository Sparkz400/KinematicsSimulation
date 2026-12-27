//! Arms wired joint by joint in a machine file (`machine.joint`): the SCARA of machines/scara.toml against the joint kit's,
//! whose chain comes from a URDF file; every URDF file of the project written as a machine file; what is refused.

use sim_components::Sim;
use sim_components::analysis::analyse_cycle;
use sim_components::rigid::Chain;
use sim_core::{Config, ConfigError};
use sim_machines::{find, load_file, load_text, urdf_as_machine_file};
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn scara_text() -> String {
    let text = std::fs::read_to_string(root().join("machines/scara.toml")).unwrap();
    // The tables' headers without the comments behind them, for the replacements below.
    let bare = |l: &str| if l.starts_with('[') { l.split(" #").next().unwrap().to_string() } else { l.to_string() };
    text.lines().map(|l| bare(l) + "\n").collect()
}

/// The same loads, joint by joint, over the cycle, and the same tool, to 1e-9 of each value.
#[test]
fn the_scara_of_joints_is_the_one_from_its_urdf() {
    let from_urdf = find("scara").unwrap();
    let from_file = load_file(&root().join("machines/scara.toml")).unwrap();
    let load = |entry: &sim_core::MachineEntry| {
        analyse_cycle(&mut Sim::new(entry, &sim_core::testkit::by_hand(entry.config())).unwrap()).unwrap()
    };
    let (a, b) = (load(from_urdf), load(from_file));
    let close = |x: f64, y: f64| (x - y).abs() <= 1e-9 * x.abs().max(1e-9);
    assert!(close(a.duration, b.duration));
    for (x, y) in a.motors.iter().zip(&b.motors) {
        assert!(close(x.peak_torque, y.peak_torque), "{} {}", x.peak_torque, y.peak_torque);
        assert!(close(x.rms_torque, y.rms_torque), "{} {}", x.rms_torque, y.rms_torque);
    }
}

/// In tool space the closed form knows the arms as from the URDF file: they reach their lengths' sum.
#[test]
fn a_longer_arm_reaches_further() {
    let entry = load_text(&scara_text(), "x").unwrap();
    let longer = sim_components::design::resize(entry, &entry.config(), &[("geometry.arm1_m".into(), 0.4)]).unwrap();
    let arm = sim_netlist::Netlist::parse(&longer).unwrap().arm.unwrap();
    let (_, tip) = arm.chain.tip(&[0.0; 4]);
    assert!((tip[0] - 0.675).abs() < 1e-12, "{tip:?}");
    // 8 kg on 325 mm: 9.846 kg on 400 mm, its inertia across (400/325)^3 = 1.864 times.
    let arm1 = arm.chain.bodies[0].inertial;
    assert!((arm1.mass - 8.0 * 0.4 / 0.325).abs() < 1e-9);
    assert!((arm1.inertia[2][2] - 0.1 * (0.4f64 / 0.325).powi(3)).abs() < 1e-9);
    Sim::new(entry, &longer).unwrap();
}

/// A round bar of 2 kg, 0.6 m long and 40 mm thick, by hand: m r^2 / 2 = 4e-4 along it, m (3 r^2 + L^2) / 12 = 0.0602
/// across; its centre in its middle.
#[test]
fn a_links_inertia_from_its_diameter() {
    let text = scara_text();
    let given = "offset_m = [\"geometry.arm1_com_m\", 0.0, 0.0]\ninertias_kgm2 = [\"mass.arm1_inertia_along_kgm2\", \"mass.arm1_inertia_across_kgm2\", \"mass.arm1_inertia_across_kgm2\"]\n";
    assert!(text.contains(given));
    let text = text.replace(given, "diameter_m = 0.04\n").replace("mass_kg = \"mass.arm1_kg\"", "mass_kg = 2.0");
    let text = text.replace("at_m = [\"geometry.arm1_m\", 0.0, 0.0]", "at_m = [0.6, 0.0, 0.0]");
    let arm = sim_netlist::Netlist::parse(&Config::parse(&text).unwrap()).unwrap().arm.unwrap();
    let bar = arm.chain.bodies[0].inertial;
    assert_eq!(bar.com, [0.3, 0.0, 0.0]);
    for (i, by_hand) in [4e-4, 0.0602, 0.0602].into_iter().enumerate() {
        assert!((bar.inertia[i][i] - by_hand).abs() < 1e-12, "{:?}", bar.inertia);
    }
}

/// Each of the project's URDF files as a machine file: loaded, running, and its chain the same to 1e-12.
#[test]
fn every_urdf_file_becomes_a_machine_file() {
    let folder = root().join("crates/machine-joint-kit/urdf");
    let mut seen = 0;
    for file in std::fs::read_dir(folder).unwrap() {
        let path = file.unwrap().path();
        if path.extension().is_none_or(|e| e != "urdf") {
            continue;
        }
        let urdf = std::fs::read_to_string(&path).unwrap();
        let chain = Chain::from_urdf(&urdf).unwrap();
        let entry = load_file(&path).unwrap_or_else(|e| panic!("{e}"));
        let back = sim_netlist::Netlist::parse(&entry.config()).unwrap().arm.unwrap().chain;
        for pose in [0.0, 0.3] {
            let q = vec![pose; chain.bodies.len()];
            let ((ra, a), (rb, b)) = (chain.tip(&q), back.tip(&q));
            let all = a.iter().zip(&b).chain(ra.iter().flatten().zip(rb.iter().flatten()));
            assert!(all.into_iter().all(|(x, y)| (x - y).abs() < 1e-12), "{path:?}: {a:?} {b:?}");
        }
        let mut sim = Sim::new(entry, &entry.config()).unwrap();
        for _ in 0..200 {
            sim.step();
        }
        seen += 1;
    }
    assert_eq!(seen, 8);
    assert!(urdf_as_machine_file("<robot/>", "x").is_err());
}

#[test]
fn what_is_no_arm_is_refused_at_its_node() {
    let text = scara_text();
    for (from, to, named) in [
        ("min_rad = -2.6", "min_m = -2.6", "machine.joint[arm1].min_m"),
        ("max_m = 0.2", "max_m = -0.2", "machine.joint[quill].max_m"),
        ("along = [0.0, 0.0, -1.0]", "along = [0.0, 0.0, 0.0]", "machine.joint[quill].along"),
        ("[0.002, 0.002, 0.003]", "[0.002, -0.002, 0.003]", "machine.joint[flange].inertias_kgm2"),
        ("mass_kg = \"mass.quill_kg\"", "mass_kg = -1.0", "machine.joint[quill].mass_kg"),
        ("inertias_kgm2 = [0.002, 0.002, 0.003]\n", "", "machine.joint[flange].inertias_kgm2"),
        (
            "offset_m = [0.0, 0.0, -0.1]",
            "offset_m = [0.0, 0.0, -0.1]\ntool_m = [0.1, 0.0, 0.0]",
            "machine.joint[quill].tool_m",
        ),
        ("[arm]\n", "[arm]\ngear_ratios = [1.0, 1.0, 1.0, 1.0]\n", "arm.gear_ratios"),
        (
            "\n[[machine.joint]]\nid = \"arm1\"",
            "\n[[machine.axis]]\nid = \"x\"\nstroke_m = 1.0\n\n[[machine.joint]]\nid = \"arm1\"",
            "machine.joint",
        ),
    ] {
        assert!(text.contains(from), "{from}");
        let error = load_text(&text.replacen(from, to, 1), "x").err().unwrap_or_else(|| panic!("{to} was taken"));
        assert!(error.detail().starts_with(named), "{to}: {error:?}");
        assert!(!matches!(error, ConfigError::Parse(_)));
    }
}
