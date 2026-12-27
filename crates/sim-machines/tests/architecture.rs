//! The rules that keep the workspace maintainable, checked on every test run:
//! dependencies point downwards, versions are pinned, no machine name outside its crate.

use std::fs;
use std::path::{Path, PathBuf};
use toml::{Table, Value};

fn crates_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf()
}

fn crate_names() -> Vec<String> {
    let mut names: Vec<String> =
        fs::read_dir(crates_dir()).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).collect();
    names.sort();
    names
}

fn manifest(name: &str) -> Table {
    fs::read_to_string(crates_dir().join(name).join("Cargo.toml")).unwrap().parse().unwrap()
}

fn deps(manifest: &Table) -> Vec<(String, Value)> {
    ["dependencies", "dev-dependencies", "build-dependencies"]
        .iter()
        .filter_map(|section| manifest.get(*section)?.as_table())
        .flat_map(|t| t.iter().map(|(k, v)| (k.clone(), v.clone())))
        .collect()
}

/// core 0, components 1, machines 2, registration list 3, front ends 4 and 5. The FMI export is the one front end
/// another may use: the command line writes the FMU from the same code as the FMU's binary. The machine that machine
/// files build (`sim-netlist`) is a machine like the others, but names none.
fn layer(name: &str) -> u32 {
    match name {
        "sim-core" | "sim-build" => 0,
        "sim-components" => 1,
        n if n.starts_with("machine-") || n == "sim-netlist" => 2,
        "sim-machines" => 3,
        "sim-fmi" => 4,
        _ => 5,
    }
}

/// The one machine built on another, (machine, base): the four-axis delta is the three-arm delta with a fourth axis
/// behind it and takes the base's arms, kinematics and dynamics as they are, so that a fix to the arms reaches both.
/// The base names nothing of the machine built on it; every other machine stays apart from every other. The two deltas
/// of crates and the parallel SCARA (laid flat) are the linkages of machine files (`sim-netlist`'s planar and spatial linkage) read from their own tables,
/// so that crate and file are one implementation.
const BUILT_ON: &[(&str, &str)] = &[
    ("machine-delta-d4", "machine-delta-d3"),
    ("machine-delta-d2", "sim-netlist"),
    ("machine-delta-d3", "sim-netlist"),
    ("machine-parallel-scara", "sim-netlist"),
];

#[test]
fn dependencies_point_downwards() {
    let names = crate_names();
    for name in &names {
        for (dep, _) in deps(&manifest(name)) {
            if names.contains(&dep) {
                let built_on = BUILT_ON.contains(&(name.as_str(), dep.as_str()));
                assert!(layer(&dep) < layer(name) || built_on, "{name} must not depend on {dep}");
            } else if layer(name) < 3 {
                // Core, components and machines are plain Rust: no graphics, interface or network libraries. serde
                // derives the running simulation's snapshot (sim-fmi's FMU state, sim-py's snapshots);
                // serde_json reads the catalogue's schemas, which a company's own parts are held to; proptest is a
                // dev-dependency of the property tests.
                // toml_edit in the core alone: it brings older files up to date with their comments kept (`upgrade`);
                // sha2 in the components alone: the hashes of what a result was made with (`provenance`).
                assert!(
                    ["toml", "serde", "serde_json", "proptest"].contains(&dep.as_str())
                        || (name == "sim-core" && dep == "toml_edit")
                        || (name == "sim-components" && dep == "sha2"),
                    "{name} must not depend on {dep}"
                );
            }
        }
    }
}

#[test]
fn every_external_version_is_pinned() {
    let root: Table = fs::read_to_string(crates_dir().parent().unwrap().join("Cargo.toml")).unwrap().parse().unwrap();
    let pinned = |v: &Value| {
        let version = v.as_str().or_else(|| v.get("version")?.as_str());
        v.get("path").is_some() || version.is_some_and(|s| s.starts_with('='))
    };
    for (name, value) in root["workspace"]["dependencies"].as_table().unwrap() {
        assert!(pinned(value), "workspace dependency {name} is not pinned with '='");
    }
    for name in crate_names() {
        for (dep, value) in deps(&manifest(&name)) {
            let from_workspace = value.get("workspace").and_then(Value::as_bool) == Some(true);
            assert!(from_workspace || pinned(&value), "{name}: dependency {dep} is not pinned");
        }
    }
}

fn text_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            text_files(&path, out);
        } else if matches!(path.extension().and_then(|e| e.to_str()), Some("rs" | "toml" | "ftl" | "py" | "md" | "txt"))
        {
            out.push(path);
        }
    }
}

#[test]
fn no_machine_name_outside_its_crate() {
    let names = crate_names();
    let mut files = vec![crates_dir().parent().unwrap().join("Cargo.toml")];
    for name in names.iter().filter(|n| layer(n) != 2 && layer(n) != 3) {
        text_files(&crates_dir().join(name), &mut files);
    }
    // A machine file of machines/ may have a machine's name: `single-axis.toml` names the file, not the crate.
    let machine_files: Vec<String> = fs::read_dir(crates_dir().parent().unwrap().join("machines"))
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap().to_lowercase())
        .filter(|name| name.ends_with(".toml"))
        .collect();
    let variants = |crate_name: &str| {
        let name = crate_name.trim_start_matches("machine-");
        [name.to_string(), name.replace('-', "_"), name.replace('-', " "), name.replace('-', "")]
    };
    let mut found = Vec::new();
    // `sim-netlist` is no machine of its own to be named, but is scanned like the machines for the others' names.
    for machine in names.iter().filter(|n| n.starts_with("machine-")) {
        // A machine may not name another machine either, but the one it is built on.
        let mut scanned: Vec<(PathBuf, Option<&String>)> = files.iter().map(|f| (f.clone(), None)).collect();
        let built_on = |other: &String| BUILT_ON.contains(&(other.as_str(), machine.as_str()));
        for other in names.iter().filter(|n| layer(n) == 2 && *n != machine && !built_on(n)) {
            let mut own = Vec::new();
            text_files(&crates_dir().join(other), &mut own);
            scanned.extend(own.into_iter().map(|f| (f, Some(other))));
        }
        for (file, owner) in &scanned {
            let mut text = fs::read_to_string(file).unwrap().to_lowercase();
            for name in &machine_files {
                text = text.replace(name.as_str(), "");
            }
            // A crate's own name is not another machine's, though it contain one ("hexapod-rotary" holds "hexapod").
            if let Some(owner) = owner.filter(|o| o.starts_with("machine-")) {
                for own in variants(owner) {
                    text = text.replace(own.as_str(), "");
                }
            }
            for variant in &variants(machine) {
                // As a word: "t gantry" is not in "struct gantry" nor "struct gantrysync".
                let named = text
                    .match_indices(variant.as_str())
                    .any(|(at, _)| !text[..at].ends_with(|c: char| c.is_ascii_alphanumeric()));
                if named {
                    found.push(format!("{} names the machine '{variant}'", file.display()));
                }
            }
        }
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}

/// What a machine that wraps another may leave to the trait's default, with the reason: the default is built from
/// methods the wrapper does forward, or asks both machines. The mass matrix and the momenta are asked by the base alone, of
/// the machine it carries; the cylinders are on the base. The tool under a contact stands aside with the base and with the rods, which `tool_state` puts in. A rigid model of the machine alone would be without its cylinders,
/// so the default refuses it.
const NOT_FORWARDED: &[(&str, &str)] = &[
    ("*", "signals"),
    ("*", "adopt_state"),
    ("MoverTrack", "modes_small_amplitude"),
    ("MoverTrack", "sway_modes"),
    ("Based", "contact_tool"),
    ("Based", "speed_mass"),
    ("Based", "speed_momenta"),
    ("Pneumatic", "contact_tool"),
    ("Pneumatic", "speed_mass"),
    ("Pneumatic", "speed_momenta"),
    ("Pneumatic", "rigid_model"),
];

/// The names of the methods in the block that opens at `from`, up to the brace that closes it at the line's start.
fn methods(source: &str, from: usize) -> Vec<&str> {
    let block = &source[from..from + source[from..].find("\n}").unwrap()];
    block.lines().filter_map(|line| line.strip_prefix("    fn ")?.split(['(', '<']).next()).collect()
}

/// A machine that wraps another (its methods call `self.inner`) forwards every method of `Machine`: one it leaves out answers with the
/// trait's default, so a fault, a push or a rating of the wrapped machine is lost without a word.
#[test]
fn a_machine_that_wraps_another_forwards_every_method() {
    let trait_file = fs::read_to_string(crates_dir().join("sim-core/src/machine.rs")).unwrap().replace("\r\n", "\n");
    let all = methods(&trait_file, trait_file.find("pub trait Machine").unwrap());
    assert!(all.len() > 80, "the trait's methods are read: {}", all.len());
    let mut wrappers = Vec::new();
    for name in crate_names() {
        let mut files = Vec::new();
        text_files(&crates_dir().join(&name), &mut files);
        for file in files.iter().filter(|f| f.components().any(|c| c.as_os_str() == "src")) {
            let source = fs::read_to_string(file).unwrap().replace("\r\n", "\n");
            for (at, header) in source.match_indices("\nimpl Machine for ") {
                let body = &source[at + 1..at + 1 + source[at + 1..].find("\n}").unwrap()];
                if !body.contains("self.inner.") {
                    continue;
                }
                let of = body[header.len() - 1..].split_whitespace().next().unwrap().to_string();
                let has = methods(&source, at + 1);
                let may = |m: &str| NOT_FORWARDED.iter().any(|(w, n)| (*w == "*" || *w == of) && *n == m);
                let lost: Vec<_> = all.iter().filter(|m| !has.contains(m) && !may(m)).collect();
                let stale: Vec<_> = NOT_FORWARDED.iter().filter(|(w, n)| *w == of && has.contains(n)).collect();
                assert!(lost.is_empty(), "{of} does not forward {lost:?}");
                assert!(stale.is_empty(), "{of} forwards {stale:?}: take them out of NOT_FORWARDED");
                wrappers.push(of);
            }
        }
    }
    wrappers.sort();
    assert_eq!(wrappers, ["Based", "MoverTrack", "Pneumatic"]);
}
