//! Older files brought to the version this build reads: the steps of `upgrades.toml` in their order, on the TOML
//! document, so that comments and layout stay. One way for every kind of file (`Kind`). A file newer than this build is
//! refused (`ConfigError::Newer`), never guessed at.

use crate::config::{ConfigError, toml_error};
use std::sync::{LazyLock, Mutex, PoisonError};
use toml::Value;
use toml_edit::{DocumentMut, Item, Key, Table};

/// The kinds of files that carry a version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A machine's config and a machine file, which is a config with a `[machine]`.
    Config,
    Task,
    Project,
    Line,
    /// What the app remembers between starts.
    Settings,
}

impl Kind {
    pub const ALL: [Kind; 5] = [Kind::Config, Kind::Task, Kind::Project, Kind::Line, Kind::Settings];

    pub fn id(self) -> &'static str {
        match self {
            Kind::Config => "config",
            Kind::Task => "task",
            Kind::Project => "project",
            Kind::Line => "line",
            Kind::Settings => "settings",
        }
    }

    /// The key at the top of the file with its version.
    pub fn version_key(self) -> &'static str {
        if self == Kind::Settings { "version" } else { "format_version" }
    }

    /// The version this build reads and writes.
    pub fn current(self) -> i64 {
        STEPS.iter().filter(|s| s.file == self.id()).map(|s| s.to).fold(1, i64::max)
    }

    /// What a table is, by the keys only one kind has: for a front end that is given any file.
    pub fn of(table: &toml::Table) -> Kind {
        let has = |key: &str| table.contains_key(key);
        if has("variant") || has("requirement") || has("customer") {
            Kind::Project
        } else if has("pick") || has("job") {
            Kind::Task
        } else if ["machine", "belt"].iter().any(|key| table.get(*key).is_some_and(Value::is_array)) {
            // A config has one machine and one drive belt, as tables.
            Kind::Line
        } else if has("version") && !has("format_version") {
            Kind::Settings
        } else {
            Kind::Config
        }
    }
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Step {
    file: String,
    to: i64,
    #[serde(default)]
    unnumbered: bool,
    #[serde(default)]
    rename: Vec<[String; 2]>,
    #[serde(default)]
    drop: Vec<[String; 2]>,
    #[serde(default)]
    add: Vec<Add>,
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Add {
    with: Vec<String>,
    values: toml::Table,
}

impl Add {
    fn due(&self, table: &toml::Table) -> bool {
        self.with.iter().all(|key| get(table, key).is_some()) && self.values.keys().all(|key| get(table, key).is_none())
    }
}

#[derive(serde::Deserialize)]
struct Steps {
    step: Vec<Step>,
}

static STEPS: LazyLock<Vec<Step>> = LazyLock::new(|| {
    let mut steps = toml::from_str::<Steps>(include_str!("../upgrades.toml")).expect("upgrades.toml reads").step;
    steps.sort_by_key(|s| s.to);
    steps
});

/// One thing an upgrade changed, for the message.
#[derive(Debug, Clone, PartialEq)]
pub enum Change {
    Version {
        from: i64,
        to: i64,
    },
    Renamed {
        old: String,
        new: String,
    },
    /// Read no more, with the value it had and what to look at in its place.
    Dropped {
        key: String,
        value: String,
        see: String,
    },
    /// Set to what the simulation did before the value was asked for.
    Added {
        key: String,
        value: String,
    },
}

impl Change {
    /// The translation key of its sentence, and the argument.
    pub fn message(&self) -> (&'static str, String) {
        match self {
            Change::Version { from, to } => ("upgrade-version", format!("{from} -> {to}")),
            Change::Renamed { old, new } => ("upgrade-renamed", format!("{old} -> {new}")),
            Change::Dropped { key, value, see } => ("upgrade-dropped", format!("{key} = {value} ({see})")),
            Change::Added { key, value } => ("upgrade-added", format!("{key} = {value}")),
        }
    }
}

fn get<'a>(table: &'a toml::Table, path: &str) -> Option<&'a Value> {
    let (first, rest) = path.split_once('.').map_or((path, None), |(a, b)| (a, Some(b)));
    let value = table.get(first)?;
    rest.map_or(Some(value), |rest| get(value.as_table()?, rest))
}

/// The paths a change at `path` concerns: the value's and its bounds'.
fn places(path: &str) -> [String; 2] {
    [path.to_string(), format!("bounds.{path}")]
}

/// The version of a parsed file: a config has to say it; the other kinds came without one, which is version 1.
fn version(kind: Kind, table: &toml::Table) -> Result<i64, ConfigError> {
    match table.get(kind.version_key()) {
        // A file of one of the later kinds need not say it.
        None if !matches!(kind, Kind::Config | Kind::Settings) => Ok(1),
        other => match other.and_then(Value::as_integer) {
            Some(v) if v > kind.current() => Err(ConfigError::Newer(format!("{v} > {}", kind.current()))),
            Some(v) if v >= 0 => Ok(v),
            _ => Err(match other {
                Some(v) => ConfigError::Version(v.to_string()),
                None => ConfigError::Missing(kind.version_key().into()),
            }),
        },
    }
}

/// The steps a file of `kind` and this content has to go through; empty for one that is up to date.
fn due(kind: Kind, table: &toml::Table, from: i64) -> Vec<&'static Step> {
    let old = |s: &Step| {
        s.add.iter().any(|a| a.due(table))
            || s.rename.iter().chain(&s.drop).flat_map(|[old, _]| places(old)).any(|path| get(table, &path).is_some())
    };
    let steps = STEPS.iter().filter(|s| s.file == kind.id());
    steps.filter(|s| s.to > from || (s.unnumbered && s.to == from && old(s))).collect()
}

/// Takes the item at `path` out of the table, with its key (whose decoration is the comment above it), and the tables
/// that are empty without it.
fn take(table: &mut Table, path: &str) -> Option<(Key, Item)> {
    let Some((first, rest)) = path.split_once('.') else { return table.remove_entry(path) };
    let inner = table.get_mut(first)?;
    if let Some(inline) = inner.as_inline_table().cloned() {
        *inner = Item::Table(inline.into_table());
    }
    let inner = inner.as_table_mut()?;
    let found = take(inner, rest);
    if found.is_some() && inner.is_empty() {
        table.remove(first);
    }
    found
}

/// Puts `item` at `path`; a table goes into one that is there key by key. The path that is taken already, if one is.
fn put(table: &mut Table, path: &str, key: &Key, item: Item, dotted: bool) -> Result<(), String> {
    if let Some((first, rest)) = path.split_once('.') {
        let inner = table.entry(first).or_insert_with(|| {
            let mut made = Table::new();
            made.set_implicit(true);
            made.set_dotted(dotted);
            Item::Table(made)
        });
        if let Some(inline) = inner.as_inline_table().cloned() {
            *inner = Item::Table(inline.into_table());
        }
        let inner = inner.as_table_mut().ok_or_else(|| first.to_string())?;
        return put(inner, rest, key, item, dotted).map_err(|at| format!("{first}.{at}"));
    }
    match (table.get_mut(path), item) {
        (None, item) => {
            let named = Key::new(path).with_leaf_decor(key.leaf_decor().clone());
            table.insert_formatted(&named, item);
            Ok(())
        }
        (Some(Item::Table(there)), Item::Table(more)) => {
            let keys: Vec<String> = more.iter().map(|(k, _)| k.to_string()).collect();
            let mut more = more;
            for k in keys {
                let (key, item) = more.remove_entry(&k).expect("one of its own keys");
                put(there, &k, &key, item, dotted).map_err(|at| format!("{path}.{at}"))?;
            }
            Ok(())
        }
        _ => Err(path.to_string()),
    }
}

/// `text` as this build reads it, and what was changed for it; `None` where the file is up to date. A file that has a
/// value under its old and its new name is refused by the new one: which of them counts only its writer knows.
pub fn upgrade(kind: Kind, text: &str) -> Result<Option<(String, Vec<Change>)>, ConfigError> {
    let table: toml::Table = text.parse().map_err(|e: toml::de::Error| ConfigError::Parse(toml_error(&e)))?;
    upgrade_parsed(kind, text, &table)
}

/// What was changed in the files read since `noted` was asked, with each file's name.
static NOTED: Mutex<Vec<(String, Change)>> = Mutex::new(Vec::new());

/// The text of `file` as this build reads it, what was changed noted for the front end to say (`noted`). A text that
/// cannot be upgraded comes back as it is: the reader it goes to refuses it.
pub fn read(kind: Kind, text: String, file: &str) -> String {
    let Ok(Some((upgraded, changes))) = upgrade(kind, &text) else { return text };
    let mut noted = NOTED.lock().unwrap_or_else(PoisonError::into_inner);
    for change in changes {
        let note = (file.to_string(), change);
        if !noted.contains(&note) {
            noted.push(note);
        }
    }
    upgraded
}

/// The sentences of the files upgraded while reading since the last call, as translation keys with their argument.
pub fn noted() -> Vec<(&'static str, String)> {
    let noted = std::mem::take(&mut *NOTED.lock().unwrap_or_else(PoisonError::into_inner));
    noted
        .into_iter()
        .map(|(file, change)| {
            let (key, detail) = change.message();
            (key, format!("{file}: {detail}"))
        })
        .collect()
}

/// The table of a `kind` of file as this build reads it, without its version: for the readers of tasks, lines and
/// projects, whose errors are texts.
pub fn table(kind: Kind, text: &str) -> Result<toml::Table, String> {
    let mut table: toml::Table = text.parse().map_err(|e: toml::de::Error| e.message().to_string())?;
    let upgraded = upgrade_parsed(kind, text, &table).map_err(|e| match e {
        ConfigError::Newer(v) => {
            format!("{}: {v}, written by a newer version of this program: update the program", kind.version_key())
        }
        e => format!("{}: {}", kind.version_key(), e.detail()),
    })?;
    if let Some((text, _)) = upgraded {
        table = text.parse().map_err(|e: toml::de::Error| e.message().to_string())?;
    }
    table.remove(kind.version_key());
    Ok(table)
}

/// `upgrade` of a text that is parsed already.
pub(crate) fn upgrade_parsed(
    kind: Kind,
    text: &str,
    table: &toml::Table,
) -> Result<Option<(String, Vec<Change>)>, ConfigError> {
    let from = version(kind, table)?;
    let steps = due(kind, table, from);
    if steps.is_empty() && from == kind.current() {
        return Ok(None);
    }
    let mut doc: DocumentMut = text.parse().map_err(|e: toml_edit::TomlError| ConfigError::Parse(e.to_string()))?;
    let mut changes = Vec::new();
    for step in steps {
        for [old, new] in &step.rename {
            for (at, (old, new)) in places(old).into_iter().zip(places(new)).enumerate() {
                let Some((key, item)) = take(doc.as_table_mut(), &old) else { continue };
                put(doc.as_table_mut(), &new, &key, item, at == 1).map_err(ConfigError::Invalid)?;
                changes.push(Change::Renamed { old, new });
            }
        }
        for [old, see] in &step.drop {
            for path in places(old) {
                let Some((_, item)) = take(doc.as_table_mut(), &path) else { continue };
                changes.push(Change::Dropped { key: path, value: item.to_string().trim().into(), see: see.clone() });
            }
        }
        for (key, value) in step.add.iter().filter(|a| a.due(table)).flat_map(|a| &a.values) {
            let item: DocumentMut = format!("x = {value}\n").parse().expect("a value of upgrades.toml");
            let name = key.rsplit('.').next().unwrap_or(key);
            put(doc.as_table_mut(), key, &Key::new(name), item["x"].clone(), false).map_err(ConfigError::Invalid)?;
            changes.push(Change::Added { key: key.clone(), value: value.to_string() });
        }
    }
    let to = kind.current();
    if from != to {
        doc[kind.version_key()] = toml_edit::value(to);
        changes.insert(0, Change::Version { from, to });
    }
    Ok(Some((doc.to_string(), changes)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Config;

    /// The tables and keys of a file of 13 November 2026 under their names since, by hand: the whole table with its header
    /// and comments where it stood, a value in a table that is made for it, the bounds with them.
    #[test]
    fn an_older_config_gets_its_new_names_and_keeps_its_comments() {
        let old = "format_version = 0 # the first\n[gearbox]\nratio = 5.0\n\n# The tool's gearbox.\n[tool_gearbox]\n\
                   ratio = 8.0 # planetary\n\n[ratings]\n# 29 N m maximum.\ntool_gearbox_max_torque_nm = 29.0\n\n\
                   [bounds]\ngearbox.ratio = [4.0, 6.0]\ntool_gearbox.ratio = [7.0, 9.0]\n";
        let (new, changes) = upgrade(Kind::Config, old).unwrap().unwrap();
        for kept in ["# The tool's gearbox.\n[gearbox.4]\nratio = 8.0 # planetary", "# 29 N m maximum.\ngearbox_max"] {
            assert!(new.contains(kept), "{kept} in\n{new}");
        }
        let cfg = Config::parse(&new).unwrap();
        assert_eq!((cfg.f64("gearbox.ratio"), cfg.f64("gearbox.4.ratio")), (Ok(5.0), Ok(8.0)));
        assert_eq!(cfg.f64("ratings.4.gearbox_max_torque_nm"), Ok(29.0));
        assert_eq!(cfg.f64s("bounds.gearbox.4.ratio"), Ok(vec![7.0, 9.0]));
        assert!(cfg.get("tool_gearbox").is_err() && cfg.get("bounds.tool_gearbox").is_err());
        let said: Vec<String> = changes.iter().map(|c| c.message().1).collect();
        assert_eq!(
            said,
            [
                "0 -> 1",
                "tool_gearbox -> gearbox.4",
                "bounds.tool_gearbox -> bounds.gearbox.4",
                "ratings.tool_gearbox_max_torque_nm -> ratings.4.gearbox_max_torque_nm",
            ]
        );
        // `parse` reads the old file as the upgraded one, and an upgraded one is left alone.
        assert_eq!(Config::parse(old), Ok(cfg));
        assert_eq!(upgrade(Kind::Config, &new), Ok(None));
        // A file read by a front end is noted once with its name, however often it is read, until it is said.
        assert_eq!(read(Kind::Config, old.into(), "a.toml"), new);
        read(Kind::Config, old.into(), "a.toml");
        let mine: Vec<_> = noted().into_iter().filter(|(_, d)| d.starts_with("a.toml")).collect();
        assert_eq!((mine.len(), &mine[0]), (4, &("upgrade-version", "a.toml: 0 -> 1".to_string())));
    }

    /// The names changed while the number stayed at 1: such a file says 1 and is upgraded all the same. A dropped value is
    /// said with what it was.
    #[test]
    fn a_file_of_the_same_number_with_old_names_is_upgraded_too() {
        let (new, changes) = upgrade(Kind::Config, "format_version = 1\n[winch]\ndrop_m = 0.3\n").unwrap().unwrap();
        assert_eq!(new.trim(), "format_version = 1");
        assert_eq!(changes[0].message(), ("upgrade-dropped", "winch.drop_m = 0.3 (frame.run_lengths_m)".into()));
    }

    /// A machine on belts has a table `[belt]`, a line the list `[[belt]]`: what `upgrade` takes a file for.
    #[test]
    fn a_config_with_a_drive_belt_is_no_line() {
        let kind = |text: &str| Kind::of(&text.parse().unwrap());
        assert_eq!(kind("format_version = 0\n[belt]\nstiffness_ea_n = 1.0\n"), Kind::Config);
        assert_eq!(kind("[machine]\nname = \"a\"\n"), Kind::Config);
        assert_eq!(kind("[[belt]]\nname = \"in\"\n"), Kind::Line);
        assert_eq!(kind("[[machine]]\nname = \"a\"\n"), Kind::Line);
    }

    /// A leg of point masses says so since its parts can swing; one that has the values keeps them, and one that has only
    /// some of them is a mistake for its reader to name.
    #[test]
    fn a_value_a_machine_came_to_need_is_set_to_what_was_before() {
        let old = "format_version = 1\n[leg]\nplatform_share = 0.3\n";
        let (new, changes) = upgrade(Kind::Config, old).unwrap().unwrap();
        let cfg = Config::parse(&new).unwrap();
        assert_eq!((cfg.f64("leg.base_part_centre_m"), cfg.f64("leg.platform_share")), (Ok(0.0), Ok(0.3)));
        assert_eq!((changes.len(), changes[0].message().0), (4, "upgrade-added"));
        assert_eq!(upgrade(Kind::Config, &new), Ok(None));
        assert_eq!(upgrade(Kind::Config, &format!("{old}base_part_centre_m = 0.1\n")), Ok(None));
    }

    #[test]
    fn a_newer_file_is_refused_and_so_is_a_value_under_both_names() {
        for kind in Kind::ALL {
            let text = format!("{} = {}\n", kind.version_key(), kind.current() + 1);
            assert!(matches!(upgrade(kind, &text), Err(ConfigError::Newer(_))), "{kind:?}");
            assert_eq!(upgrade(kind, &format!("{} = {}\n", kind.version_key(), kind.current())), Ok(None));
        }
        let both = "format_version = 1\n[tool_gearbox]\nratio = 8.0\n[gearbox.4]\nratio = 5.0\n";
        assert_eq!(upgrade(Kind::Config, both), Err(ConfigError::Invalid("gearbox.4.ratio".into())));
        assert_eq!(upgrade(Kind::Task, "pick = [0, 0, 0]\n"), Ok(None));
        assert_eq!(table(Kind::Task, "format_version = 1\npick = [0, 0, 0]\n").unwrap().len(), 1);
        assert!(table(Kind::Line, "format_version = 9\n").unwrap_err().contains("update the program"));
        assert_eq!(upgrade(Kind::Config, "x = 1\n"), Err(ConfigError::Missing("format_version".into())));
    }
}
