//! The registration list: the one place outside a machine crate that names a machine.
//! App, CLI and PLC link pick every machine up from here.

use sim_core::upgrade::{self, Kind};
use sim_core::{Config, ConfigError, Machine, MachineEntry, Translations, files};
use std::path::Path;

pub use sim_netlist::FileError;

pub mod cad_machine;
pub mod project;
mod urdf;
pub use urdf::machine_file as urdf_as_machine_file;

pub static MACHINES: &[&MachineEntry] = &[
    &machine_t_gantry::ENTRY,
    &machine_single_axis::ENTRY,
    &machine_delta_d3::ENTRY,
    &machine_delta_d2::ENTRY,
    &machine_parallel_scara::ENTRY,
    &machine_delta_linear::ENTRY,
    &machine_delta_d4::ENTRY,
    &machine_delta_h4::ENTRY,
    &machine_joint_kit::SCREW,
    &machine_joint_kit::RACK,
    &machine_joint_kit::LINEAR_MOTOR,
    &machine_joint_kit::ROTARY_TABLE,
    &machine_joint_kit::URDF_ARM,
    &machine_joint_kit::SCARA,
    &machine_crank_cam::SLIDER_CRANK,
    &machine_crank_cam::ROTARY_KNIFE,
    &machine_crank_cam::FLYING_SAW,
    &machine_joint_kit::PALLETISER,
    &machine_hexapod::ENTRY,
    &machine_cable_robot::PLANAR,
    &machine_cable_robot::SPATIAL,
    &machine_crank_cam::DISC_CAM,
    &machine_tripod::ENTRY,
    &machine_wafer_handler::ENTRY,
    &machine_crank_cam::TOGGLE_PRESS,
    &machine_joint_kit::ARM_ON_TRACK,
    &machine_winder::ENTRY,
    &machine_hexapod_rotary::ENTRY,
    &machine_crank_cam::GENEVA_DRIVE,
    &machine_crank_cam::CAM_INDEXER,
    &machine_mover_track::ENTRY,
    &machine_overhead_crane::ENTRY,
    &machine_crank_cam::TOGGLE_PRESS_SCREW,
    &machine_joint_kit::DUAL_SCARA,
    &machine_joint_kit::STACKER_CRANE,
    &machine_joint_kit::BELT_CONVEYOR,
    &machine_joint_kit::PLANAR_MOTOR,
];

pub const LANGUAGES: &[&str] = &["en", "de"];

pub fn find(id: &str) -> Option<&'static MachineEntry> {
    MACHINES.iter().copied().find(|m| m.id == id)
}

/// Everything core, components and `machine` name, in one language, and every registered machine's own name and its
/// card in the app's simple mode (for lists of machines). Front ends add their own labels. A registered machine's labels come from its own crate first, then from
/// the shared components, never from another machine's (where several machine crates had the same key, the last
/// registered one's wording won on every machine without its own). A machine file's tables are the registered machines',
/// so it borrows their labels, beneath the shared ones; its own are its motors' names (`sim_netlist`: "Motor X"), which
/// only fill the keys nothing borrowed names.
pub fn translations(lang: &str, machine: &MachineEntry) -> Translations {
    let mut out = Translations::default();
    let texts = |sources: &'static [(&'static str, &'static str)]| {
        sources.iter().filter(move |(l, _)| *l == lang).map(|(_, text)| *text)
    };
    let file = !MACHINES.iter().any(|m| m.id == machine.id && std::ptr::eq(m.i18n, machine.i18n));
    if file {
        MACHINES.iter().flat_map(|m| texts(m.i18n)).for_each(|t| out.add(t));
    }
    texts(sim_core::i18n::I18N).chain(texts(sim_components::I18N)).for_each(|t| out.add(t));
    for m in MACHINES {
        let card = format!("{}-simple", m.key);
        let listed = |k: &str| k == m.key || k.starts_with(&card);
        let lines = texts(m.i18n).flat_map(str::lines);
        lines.filter(|l| l.split_once('=').is_some_and(|(k, _)| listed(k.trim()))).for_each(|line| out.add(line));
    }
    if file {
        let unnamed = |l: &&str| l.split_once('=').is_some_and(|(k, _)| !out.has(k.trim()));
        let own: Vec<&str> = texts(machine.i18n).flat_map(str::lines).filter(unnamed).collect();
        own.into_iter().for_each(|l| out.add(l));
    } else {
        texts(machine.i18n).for_each(|t| out.add(t));
    }
    out
}

/// A machine from a machine file (TOML, or JSON by its extension), checked in full against the tables the registered
/// machines have; see docs/machine-files.md. A URDF file (by its extension) is read as the machine file of its arm
/// (`urdf_as_machine_file`). Front ends take it like an entry of `MACHINES`. An error names the line
/// in a TOML file; in a JSON file the key alone.
pub fn load_file(path: &Path) -> Result<&'static MachineEntry, FileError> {
    let text = files::read_to_string(path).map_err(|e| FileError {
        file: path.into(),
        line: None,
        error: ConfigError::Parse(e.to_string()),
    })?;
    load_as(path, text)
}

/// `load_file` for a text at hand: `path` is the name an error gives, and its extension says how the text is read.
pub fn load_as(path: &Path, text: String) -> Result<&'static MachineEntry, FileError> {
    let fail = |error, line| FileError { file: path.into(), line, error };
    let json = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("json"));
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("machine");
    let urdf = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("urdf"));
    let toml_text = match (json, urdf) {
        (true, _) => json_to_toml(&text).map_err(|e| fail(e, None))?,
        (_, true) => urdf_as_machine_file(&text, stem).map_err(|e| fail(e, None))?,
        _ => text,
    };
    // `from_text` upgrades an older file itself; here it is noted with its name.
    upgrade::read(Kind::Config, toml_text.clone(), &path.display().to_string());
    let known = known_configs();
    sim_netlist::from_text(&toml_text, !json && !urdf, stem, known, build_arm)
        .map_err(|(error, line)| fail(error, line))
}

/// The file a line or project file names: beside it, or reached from there (`../machines/a.toml`). A full path, a drive or a
/// share is refused, since such a file may come from someone else: opening it must not reach for another computer or read
/// what lies anywhere here.
pub fn beside(folder: &Path, name: &str) -> Result<std::path::PathBuf, String> {
    use std::path::Component;
    let path = Path::new(name);
    let near = !name.starts_with(['/', '\\'])
        && path.components().all(|c| matches!(c, Component::Normal(_) | Component::CurDir | Component::ParentDir));
    if near { Ok(folder.join(path)) } else { Err(format!("{name}: must be a path relative to the file that names it")) }
}

/// One machine of a line file (`sim_components::line::Resolve`): `machine` an id or a machine file, `config` a file in place
/// of its default, `set` assignments; files are looked for from `folder`.
pub fn line_parts(
    folder: &Path,
    machine: &str,
    config: Option<&str>,
    set: &[String],
) -> Result<(&'static MachineEntry, Config), String> {
    let refused = |e: ConfigError| format!("{}: {}", e.key(), e.detail());
    // A file one of these names (a cam's table, an arm's URDF) is held to the same rule, before anything opens it: read
    // off what the parsed config holds, so that no other reading of the text can miss one.
    let near = |files: Vec<(String, String)>| files.iter().try_for_each(|(_, name)| beside(folder, name).map(|_| ()));
    let entry = match find(machine) {
        Some(entry) => entry,
        None if machine.contains('.') => {
            let path = beside(folder, machine)?;
            // A URDF is no table and names no config's files; any other file has to parse before it is opened as one.
            if !path.extension().is_some_and(|e| e.eq_ignore_ascii_case("urdf")) {
                let text = files::read_to_string(&path).map_err(|e| format!("{machine}: {e}"))?;
                let json = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("json"));
                let text = if json { json_to_toml(&text).map_err(refused)? } else { text };
                let table: toml::Table = text.parse().map_err(|e: toml::de::Error| format!("{machine}: {e}"))?;
                near(sim_core::config::named_files(&table, true))?;
            }
            load_file(&path).map_err(|e| e.to_string())?
        }
        None => return Err(format!("no machine {machine}")),
    };
    let mut cfg = match config {
        Some(file) => {
            let text = files::read_to_string(beside(folder, file)?).map_err(|e| format!("{file}: {e}"))?;
            Config::parse(&upgrade::read(Kind::Config, text, file))
                .map_err(|e| format!("{file}: {}: {}", e.key(), e.detail()))?
        }
        None => entry.config(),
    };
    near(cfg.named_files())?;
    set_beside(folder, entry, &mut cfg, set)?;
    Ok((entry, cfg))
}

/// The assignments of a line or cell file on `cfg`: a file that one of them names has to be `beside` it, as the files the
/// text itself names; those `cfg` came with are the caller's own.
pub fn set_beside(folder: &Path, entry: &MachineEntry, cfg: &mut Config, set: &[String]) -> Result<(), String> {
    let own = cfg.named_files();
    for assignment in set {
        sim_components::set_config_text(entry, cfg, assignment).map_err(|e| format!("{}: {}", e.key(), e.detail()))?;
        // Each before the next, which may build the machine and so open the file.
        for file in cfg.named_files().iter().filter(|f| !own.contains(f)) {
            beside(folder, &file.1)?;
        }
    }
    Ok(())
}

/// A line file (`sim_components::line::Line::parse`), the files it names beside it.
pub fn load_line(path: &Path) -> Result<sim_components::line::Line, String> {
    let text = files::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let text = upgrade::read(Kind::Line, text, &path.display().to_string());
    let folder = path.parent().unwrap_or(Path::new("."));
    sim_components::line::Line::parse(&text, &|m, c, s| line_parts(folder, m, c, s))
        .map_err(|e| format!("{}: {e}", path.display()))
}

/// A cell file (`sim_components::cell::Cell::parse`), the files it names beside it.
pub fn load_cell(path: &Path) -> Result<sim_components::cell::Cell, String> {
    let text = files::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let folder = path.parent().unwrap_or(Path::new("."));
    sim_components::cell::Cell::parse(&text, &|m, c, s| line_parts(folder, m, c, s))
        .map_err(|e| format!("{}: {e}", path.display()))
}

/// A project file's text (`sim_components::project::Project::parse`), the files it names in `folder`.
pub fn project_file(text: &str, folder: &Path) -> Result<sim_components::project::Project, String> {
    let file = |name: &str| files::read(beside(folder, name)?).map_err(|e| format!("{name}: {e}"));
    sim_components::project::Project::parse(text, &|m, c, s| project::variant(folder, m, c, s), &file)
}

/// The arm a machine file wires joint by joint (`sim_netlist::joint`): the joint kit's, its chain the file's.
pub fn build_arm(cfg: &Config) -> Result<Box<dyn Machine>, ConfigError> {
    let arm = sim_netlist::Netlist::parse(cfg)?.arm.ok_or_else(|| ConfigError::Missing("machine.joint".into()))?;
    machine_joint_kit::build_chain(cfg, arm.chain, arm.ratios)
}

/// The default configs of the registered machines, parsed once: the keys a machine file may have.
fn known_configs() -> &'static [Config] {
    static KNOWN: std::sync::OnceLock<Vec<Config>> = std::sync::OnceLock::new();
    KNOWN.get_or_init(|| MACHINES.iter().map(|m| m.config()).collect())
}

/// A machine file's TOML text, checked as `load_file` checks a file, with `id` where `machine.id` names none: for an
/// FMU, which carries the file among its resources. The same text and id give the same entry, as `load_file` does.
pub fn load_text(toml_text: &str, id: &str) -> Result<&'static MachineEntry, ConfigError> {
    sim_netlist::from_text(toml_text, false, id, known_configs(), build_arm).map_err(|(error, _)| error)
}

/// A JSON machine file as the TOML text of the same config.
pub fn json_to_toml(text: &str) -> Result<String, ConfigError> {
    let mut value: serde_json::Value =
        serde_json::from_str(text).map_err(|e| ConfigError::Parse(format!("line {}: {e}", e.line())))?;
    // JSON has one kind of number: a version written 1.0 is the version 1 the JSON Schema accepts.
    for version in ["/format_version", "/machine/version"] {
        if let Some(v) =
            value.pointer_mut(version).filter(|v| v.as_f64().is_some_and(|f| f.fract() == 0.0 && f.abs() < 1e9))
        {
            *v = serde_json::Value::from(v.as_f64().unwrap_or_default() as i64);
        }
    }
    let toml::Value::Table(table) = toml::Value::try_from(value).map_err(|e| ConfigError::Parse(e.to_string()))? else {
        return Err(ConfigError::Parse("a machine file is a JSON object".into()));
    };
    toml::to_string(&table).map_err(|e| ConfigError::Parse(e.to_string()))
}

/// The JSON Schema of a machine file (`sim_netlist::json_schema`) as text: what schema/machine-file.schema.json holds.
pub fn json_schema() -> String {
    serde_json::to_string_pretty(&sim_netlist::json_schema()).expect("a TOML value is written as JSON")
        + "
"
}
