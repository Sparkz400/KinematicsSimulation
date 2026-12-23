//! Project folders (`sim_components::project`): `project.toml` with the variants' configs, the logo and the price list
//! beside it.

use crate::{line_parts, project_file};
use sim_components::project::{Project, new_file, with_status, with_variant};
use sim_core::upgrade::{self, Kind};
use sim_core::{Config, MachineEntry};
use std::path::{Path, PathBuf};

/// `project.toml` of a folder, or the file itself.
fn file(path: &Path) -> PathBuf {
    let folder = sim_core::files::place(path).is_ok_and(|p| p.is_dir());
    if folder { path.join("project.toml") } else { path.into() }
}

fn read(path: &Path) -> Result<String, String> {
    sim_core::files::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn write(path: &Path, text: &str) -> Result<(), String> {
    sim_core::files::write_atomic(path, text).map_err(|e| format!("{}: {e}", path.display()))
}

/// Reads a project: a folder, or its file.
pub fn load(path: &Path) -> Result<Project, String> {
    let path = file(path);
    let folder = path.parent().unwrap_or(Path::new("."));
    let text = upgrade::read(Kind::Project, read(&path)?, &path.display().to_string());
    project_file(&text, folder).map_err(|e| format!("{}: {e}", path.display()))
}

/// Makes the folder with an empty project in it; a project that is there stays and is an error.
pub fn new(folder: &Path, name: &str) -> Result<PathBuf, String> {
    let path = folder.join("project.toml");
    if path.exists() {
        return Err(format!("{}: exists", path.display()));
    }
    sim_core::files::create_dir_all(folder).map_err(|e| format!("{}: {e}", folder.display()))?;
    write(&path, &new_file(name))?;
    Ok(path)
}

/// Puts a config into the project as a variant: `text`, the file it was read from, in a file of its own beside the
/// project's, with its comments (they say where the values come from), and what `cfg` has otherwise as the variant's
/// `set`. A config with a `[machine]` table is a machine file and stands for its machine too. `change` is the line for
/// the list of changes. The config's file.
pub fn add(
    path: &Path,
    name: &str,
    entry: &'static MachineEntry,
    text: &str,
    cfg: &Config,
    change: &str,
) -> Result<PathBuf, String> {
    let path = file(path);
    let old = load(&path)?;
    if name.trim().is_empty() || old.variants.iter().any(|v| v.name == name) {
        return Err(format!("variant.name: {}", if name.trim().is_empty() { "empty" } else { "twice" }));
    }
    let plain = |c: char| if c.is_ascii_alphanumeric() { c.to_ascii_lowercase() } else { '-' };
    let stem: String = name.chars().map(plain).collect();
    let stem = Some(stem.trim_matches('-')).filter(|s| !s.is_empty()).unwrap_or("variant").to_string();
    let folder = path.parent().unwrap_or(Path::new("."));
    let mut names = std::iter::once(format!("{stem}.toml")).chain((2..).map(|n| format!("{stem}-{n}.toml")));
    let config = names.find(|n| !folder.join(n).exists() && n != "project.toml").unwrap_or_default();
    let whole = Config::parse(text).is_ok_and(|c| c.get("machine").is_ok_and(|m| m.is_table()));
    let (machine, named) = if whole { (config.as_str(), None) } else { (entry.id, Some(config.as_str())) };
    let base = sim_components::load_config(entry, text).map_err(|e| format!("{}: {}", e.key(), e.detail()))?;
    let differs = |(path, value): &(String, toml::Value)| {
        !base.get(path).is_ok_and(|old| sim_core::config::same_numbers(old, value))
    };
    let set: Vec<String> = cfg.leaves().into_iter().filter(differs).map(|(p, v)| format!("{p} = {v}")).collect();
    let (old_text, file) = (read(&path)?, folder.join(&config));
    let attempt = |text: &str, set: &[String]| {
        write(&file, text)?;
        let found = variant(folder, machine, named, set)?.1;
        if !found.same_as(cfg) {
            return Err(format!("{config}: another config than the one given"));
        }
        let changed = with_variant(&old_text, name, machine, named, set, change);
        project_file(&changed, folder).and_then(|_| write(&path, &changed))
    };
    // What cannot be set value by value is written plainly, without the comments.
    let plain = || cfg.to_text().map_err(|e| e.detail().to_string()).and_then(|text| attempt(&text, &[]));
    if let Err(e) = attempt(text, &set).or_else(|_| plain()) {
        std::fs::remove_file(&file).ok();
        return Err(e);
    }
    Ok(file)
}

/// Changes the status of the variant called `name`.
pub fn set_status(path: &Path, name: &str, status: &str, change: &str) -> Result<(), String> {
    let path = file(path);
    let old = load(&path)?;
    let index = old.variants.iter().position(|v| v.name == name).ok_or("variant: no such name")?;
    let changed = with_status(&read(&path)?, index, status, change).ok_or("variant: not a [[variant]] table")?;
    project_file(&changed, path.parent().unwrap_or(Path::new(".")))?;
    write(&path, &changed)
}

/// The machine, config and config text of a variant, its files looked for from `folder`.
pub fn variant(
    folder: &Path,
    machine: &str,
    config: Option<&str>,
    set: &[String],
) -> Result<(&'static MachineEntry, Config, String), String> {
    let (entry, cfg) = line_parts(folder, machine, config, set)?;
    let own = (crate::find(machine).is_none() && !machine.to_ascii_lowercase().ends_with(".urdf")).then_some(machine);
    let text = match config.or(own) {
        Some(file) => upgrade::read(Kind::Config, read(&crate::beside(folder, file)?)?, file),
        None => entry.default_config.to_string(),
    };
    Ok((entry, cfg, text))
}
