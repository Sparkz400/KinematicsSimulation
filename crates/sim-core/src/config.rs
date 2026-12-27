//! Machine configuration: one TOML file per machine, with a format version and units in the field names.

use toml::{Table, Value};

pub const FORMAT_VERSION: i64 = 1;

/// The limit that the shared readers (`Config::positive`, `non_negative`, `f64`) refused a value for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bound {
    /// Above zero (`positive`).
    Positive,
    /// Zero or above (`non_negative`).
    NonNegative,
    /// Not a finite number of at most 1e15 in size (`number`).
    Number,
}

/// Carries a translation key and a detail (usually the config path), never display text.
#[derive(Debug, Clone)]
pub enum ConfigError {
    Parse(String),
    Version(String),
    /// A file of a later version than this build reads.
    Newer(String),
    Missing(String),
    Type(String),
    Invalid(String),
    /// `Invalid` at a path, with the limit it broke where a shared reader knows it: the same key and detail as
    /// `Invalid` (and equal to it), so that a front end that does not look at the limit shows what it always did.
    Bounded(Bound, String),
    /// A key that the machine's default config does not have.
    Unknown(String),
    /// A value refused for a reason with a message of its own: the translation key, and the value's name (a part name
    /// that the catalogue does not have, under the key for its kind; a pose the machine cannot reach, at its path).
    Part(&'static str, String),
}

impl ConfigError {
    pub fn key(&self) -> &'static str {
        match self {
            Self::Parse(_) => "error-config-parse",
            Self::Version(_) => "error-config-version",
            Self::Newer(_) => "error-config-newer",
            Self::Missing(_) => "error-config-missing",
            Self::Type(_) => "error-config-type",
            Self::Invalid(_) | Self::Bounded(..) => "error-config-invalid",
            Self::Unknown(_) => "error-config-unknown",
            Self::Part(key, _) => key,
        }
    }
    pub fn detail(&self) -> &str {
        match self {
            Self::Parse(d)
            | Self::Version(d)
            | Self::Newer(d)
            | Self::Missing(d)
            | Self::Type(d)
            | Self::Invalid(d)
            | Self::Bounded(_, d)
            | Self::Unknown(d)
            | Self::Part(_, d) => d,
        }
    }
}

/// Errors are equal when key and detail are: what every test and front end goes by, so `Bounded` equals `Invalid`.
impl PartialEq for ConfigError {
    fn eq(&self, other: &Self) -> bool {
        (self.key(), self.detail()) == (other.key(), other.detail())
    }
}

/// What `Config::hint` finds to say beside an error.
#[derive(Debug, Clone, PartialEq)]
pub enum ConfigHint {
    /// The path of the config nearest to the misspelt one.
    Nearest(String),
    /// The value (in TOML syntax) at the path that was refused.
    Value(String),
    /// The value that was refused, and the limit it broke.
    Bounded(String, Bound),
}

/// The name of `names` that `word` is most likely a misspelling of: the same but for the case, or a third of its length
/// in edits away.
pub fn nearest<'a>(word: &str, names: impl IntoIterator<Item = &'a str>) -> Option<&'a str> {
    let word = word.to_lowercase();
    let far = |name: &&str| edit_distance(&word, &name.to_lowercase());
    names.into_iter().min_by_key(far).filter(|name| far(name) <= word.chars().count().div_ceil(3))
}

/// What a TOML error says, without the source line it quotes where that is too long to be read (a file on one line).
pub(crate) fn toml_error(e: &impl std::fmt::Display) -> String {
    let text = e.to_string();
    if text.lines().all(|line| line.chars().count() <= 200) {
        return text;
    }
    let quoted = |line: &str| line.trim_start_matches(|c: char| c.is_ascii_digit() || c == ' ').starts_with('|');
    text.lines().filter(|line| !quoted(line)).collect::<Vec<_>>().join("\n")
}

/// The Levenshtein distance of two strings, in characters.
fn edit_distance(a: &str, b: &str) -> usize {
    let b: Vec<char> = b.chars().collect();
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, ca) in a.chars().enumerate() {
        let mut diagonal = std::mem::replace(&mut row[0], i + 1);
        for (j, cb) in b.iter().enumerate() {
            let above = row[j + 1];
            row[j + 1] = (diagonal + usize::from(ca != *cb)).min(above + 1).min(row[j] + 1);
            diagonal = above;
        }
    }
    row[b.len()]
}

type Result<T> = std::result::Result<T, ConfigError>;

#[derive(Debug, Clone, PartialEq)]
pub struct Config(Table);

impl Config {
    pub fn parse(text: &str) -> Result<Self> {
        let table: Table = text.parse().map_err(|e: toml::de::Error| ConfigError::Parse(toml_error(&e)))?;
        // An older file is read as `upgrade` brings it up to date; a front end that reads one says what changed.
        match crate::upgrade::upgrade_parsed(crate::upgrade::Kind::Config, text, &table)? {
            None => Ok(Self(table)),
            Some((text, _)) => text.parse().map(Self).map_err(|e: toml::de::Error| ConfigError::Parse(e.to_string())),
        }
    }

    pub fn get(&self, path: &str) -> Result<&Value> {
        let mut parts = path.split('.');
        let mut value = self.0.get(parts.next().unwrap_or(""));
        for part in parts {
            value = value.and_then(|v| v.get(part));
        }
        value.ok_or_else(|| ConfigError::Missing(path.into()))
    }

    /// A number. NaN and infinity are valid TOML and a value of no quantity, so they never pass; nor does a number beyond
    /// 1e15 or, but for zero, below 1e-15 in size (`number`).
    pub fn f64(&self, path: &str) -> Result<f64> {
        number(as_f64(self.get(path)?).ok_or_else(|| ConfigError::Type(path.into()))?, path)
    }

    /// A value that may be zero but not negative (dampings, frictions, a payload).
    pub fn non_negative(&self, path: &str) -> Result<f64> {
        let v = self.f64(path)?;
        if v >= 0.0 { Ok(v) } else { Err(ConfigError::Bounded(Bound::NonNegative, path.into())) }
    }

    /// A value that must be strictly positive (masses, radii, stiffnesses, cycle times).
    pub fn positive(&self, path: &str) -> Result<f64> {
        let v = self.f64(path)?;
        if v > 0.0 && v.is_finite() { Ok(v) } else { Err(ConfigError::Bounded(Bound::Positive, path.into())) }
    }

    pub fn bool(&self, path: &str) -> Result<bool> {
        self.get(path)?.as_bool().ok_or_else(|| ConfigError::Type(path.into()))
    }

    pub fn f64s(&self, path: &str) -> Result<Vec<f64>> {
        let err = || ConfigError::Type(path.into());
        self.get(path)?.as_array().ok_or_else(err)?.iter().map(|v| number(as_f64(v).ok_or_else(err)?, path)).collect()
    }

    /// Refuses a key that neither `schema` (a machine's default config) nor `optional` has, so that a
    /// misspelt key in a config file cannot pass silently. `[bounds]` is left out: it has its own check, and
    /// so are the entries of arrays, which the code that reads them checks.
    pub fn check_keys(&self, schema: &Config, optional: &[&str]) -> Result<()> {
        fn walk(prefix: &str, table: &Table, schema: &Config, optional: &[&str]) -> Result<()> {
            for (key, value) in table {
                let path = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
                if path == "bounds" {
                    continue;
                }
                if schema.get(&path).is_err() && !optional.contains(&path.as_str()) {
                    return Err(ConfigError::Unknown(path));
                }
                if let Value::Table(t) = value {
                    walk(&path, t, schema, optional)?;
                }
            }
            Ok(())
        }
        walk("", &self.0, schema, optional)
    }

    pub fn array(&self, path: &str) -> Result<&Vec<Value>> {
        self.get(path)?.as_array().ok_or_else(|| ConfigError::Type(path.into()))
    }

    /// Overwrites an existing value. New keys and type changes are rejected, so a typo cannot pass silently; nor can a
    /// key inside a table that is set as a whole (`Unknown`, as `check_keys` refuses a file's).
    pub fn set(&mut self, path: &str, value: Value) -> Result<()> {
        self.put(path, value, &Config(Table::new()), &[])
    }

    fn put(&mut self, path: &str, value: Value, schema: &Config, optional: &[&str]) -> Result<()> {
        // A version `parse` would refuse is refused here too: a config set to it could be written but not read again
        // (found by the property test of `set_text`, 15 November 2026).
        if path == "format_version" && value.as_integer() != Some(FORMAT_VERSION) {
            return Err(ConfigError::Version(format!("{:?}", value.as_integer())));
        }
        let value = match self.get(path) {
            Ok(old) => of_type(old, value, path)?,
            Err(_) => match schema.get(path) {
                Ok(Value::Table(_)) => return Err(ConfigError::Type(path.into())),
                Ok(old) => of_type(old, value, path)?,
                Err(_) if optional.contains(&path) && !value.is_table() => value,
                // Nothing is missing: the assignment names what there is not.
                Err(_) => return Err(ConfigError::Unknown(path.into())),
            },
        };
        self.check_table(path, &value, schema, optional)?;
        self.insert(path, value)
    }

    /// The keys of a table that is set as a whole must be ones the config, the schema or `optional` has (`[bounds]` has
    /// its own check), as `check_keys` takes a file's.
    fn check_table(&self, path: &str, value: &Value, schema: &Config, optional: &[&str]) -> Result<()> {
        let Value::Table(table) = value else { return Ok(()) };
        for (key, inner) in table {
            let at = format!("{path}.{key}");
            if at == "bounds" || at.starts_with("bounds.") {
                continue;
            }
            if self.get(&at).is_err() && schema.get(&at).is_err() && !optional.contains(&at.as_str()) {
                return Err(ConfigError::Unknown(at));
            }
            self.check_table(&at, inner, schema, optional)?;
        }
        Ok(())
    }

    /// Writes every integer as a float where `schema` (the machine's built-in config) has a float at that path: a float
    /// key is not a count because its value was typed without a point (`carriage_kg = 4`). Counts (pole pairs, teeth,
    /// substeps) are integers in the schema and stay so; a key the schema does not have is left as written.
    pub fn floats_as_in(&mut self, schema: &Config) {
        fn walk(prefix: &str, table: &mut Table, schema: &Config) {
            for (key, value) in table.iter_mut() {
                let path = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
                match value {
                    Value::Table(t) => walk(&path, t, schema),
                    Value::Integer(i) => {
                        let n = *i as f64;
                        if matches!(schema.get(&path), Ok(Value::Float(_))) {
                            *value = Value::Float(n);
                        }
                    }
                    _ => {}
                }
            }
        }
        walk("", &mut self.0, schema);
    }

    pub fn table(&self) -> &Table {
        &self.0
    }

    /// To add or take out keys as a whole, which `set` does not: checked by whoever reads them, as in a file.
    pub fn table_mut(&mut self) -> &mut Table {
        &mut self.0
    }

    /// Whether the two configs hold the same numbers, an integer and a float of the same value counting as one: what a
    /// config is to the file it was read from after `floats_as_in` (`carriage_kg = 4` in the file, 4.0 in the config).
    pub fn same_as(&self, other: &Config) -> bool {
        same_numbers(&Value::Table(self.0.clone()), &Value::Table(other.0.clone()))
    }

    /// `set`, and where the config has not got `path`, adds it where a file may have it (`check_keys` with the same
    /// `schema` and `optional` takes it): in the type `schema` has there, or as given for a key of `optional`. A path of
    /// neither is refused as by `set` (`Unknown`), so a misspelt key still cannot pass silently.
    pub fn set_within(&mut self, path: &str, value: Value, schema: &Config, optional: &[&str]) -> Result<()> {
        self.put(path, value, schema, optional)
    }

    /// `value` at `path`, with the tables on the way made where they are missing.
    fn insert(&mut self, path: &str, value: Value) -> Result<()> {
        let (parents, leaf) = path.rsplit_once('.').unwrap_or(("", path));
        let mut table = &mut self.0;
        for part in parents.split('.').filter(|p| !p.is_empty()) {
            table = table
                .entry(part)
                .or_insert_with(|| Value::Table(Table::new()))
                .as_table_mut()
                .ok_or_else(|| ConfigError::Type(path.into()))?;
        }
        table.insert(leaf.into(), value);
        Ok(())
    }

    /// Applies one `path=value` assignment, with the value in TOML syntax.
    pub fn set_text(&mut self, assignment: &str) -> Result<()> {
        let (path, value) = assignment_of(assignment)?;
        self.set(path, value)
    }

    /// `set_text` as `set_within` adds a key.
    pub fn set_text_within(&mut self, assignment: &str, schema: &Config, optional: &[&str]) -> Result<()> {
        let (path, value) = assignment_of(assignment)?;
        self.set_within(path, value, schema, optional)
    }

    /// The config as TOML text, which `parse` reads back to the same config. Comments are not kept.
    pub fn to_text(&self) -> Result<String> {
        toml::to_string(&self.0).map_err(|e| ConfigError::Parse(e.to_string()))
    }

    /// Extra help for an error of this config, for a front end to append to its message (the error itself, its key and
    /// its detail stay as they are): for a path that is missing or unknown the nearest path the config has, where one
    /// is close (at most 2 edits, or a third of the path's length); for a value out of range or of the wrong type the
    /// value the path has.
    pub fn hint(&self, error: &ConfigError) -> Option<ConfigHint> {
        self.hint_within(error, &Config(Table::new()), &[])
    }

    /// `hint`, with the paths `set_within` may add (`schema`'s and `optional`) among those a misspelt one is near.
    pub fn hint_within(&self, error: &ConfigError, schema: &Config, optional: &[&str]) -> Option<ConfigHint> {
        // A float as Rust writes it: 1e300, where TOML's text spells out all 301 digits.
        let shown = |value: &Value| match value {
            Value::Float(f) if f.is_finite() => format!("{f:?}"),
            other => other.to_string(),
        };
        match error {
            ConfigError::Missing(path) | ConfigError::Unknown(path) => {
                // Every value's path, arrays too (`start.pose`), which `leaves` leaves out.
                fn walk(prefix: &str, table: &Table, out: &mut Vec<String>) {
                    for (key, value) in table {
                        let path = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
                        match value {
                            Value::Table(t) => walk(&path, t, out),
                            _ => out.push(path),
                        }
                    }
                }
                let near = path.chars().count().div_ceil(3).max(2);
                let mut paths = Vec::new();
                walk("", &self.0, &mut paths);
                walk("", &schema.0, &mut paths);
                let paths = paths.into_iter().chain(optional.iter().map(|p| p.to_string()));
                let (distance, nearest) = paths.map(|p| (edit_distance(path, &p), p)).min_by_key(|(d, _)| *d)?;
                (distance > 0 && distance <= near).then_some(ConfigHint::Nearest(nearest))
            }
            ConfigError::Bounded(bound, path) => {
                self.get(path).ok().map(|value| ConfigHint::Bounded(shown(value), *bound))
            }
            ConfigError::Invalid(path) | ConfigError::Type(path) => {
                self.get(path).ok().map(|value| ConfigHint::Value(shown(value)))
            }
            _ => None,
        }
    }

    /// The dotted path of every number and every list of numbers (not the lists of tables): what a rule that scales values by
    /// name looks over (`sim_components::wear`).
    pub fn number_keys(&self) -> Vec<String> {
        fn walk(prefix: &str, table: &Table, out: &mut Vec<String>) {
            for (key, value) in table {
                let path = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
                match value {
                    Value::Table(t) => walk(&path, t, out),
                    Value::Array(a) if a.iter().all(|v| matches!(v, Value::Float(_) | Value::Integer(_))) => {
                        out.push(path)
                    }
                    Value::Float(_) | Value::Integer(_) => out.push(path),
                    _ => {}
                }
            }
        }
        let mut out = Vec::new();
        walk("", &self.0, &mut out);
        out
    }

    /// The config without the tables and values of these names at its top.
    pub fn without(&self, names: &[&str]) -> Config {
        Config(
            self.0.iter().filter(|(k, _)| !names.contains(&k.as_str())).map(|(k, v)| (k.clone(), v.clone())).collect(),
        )
    }

    /// The files the config names (`arm.urdf_file`, `cam.table_file`), key and name; not an empty name or one built in.
    pub fn named_files(&self) -> Vec<(String, String)> {
        named_files(&self.0, false)
    }

    /// Every scalar value with its dotted path, for the parameter panel and the translation check.
    pub fn leaves(&self) -> Vec<(String, Value)> {
        fn walk(prefix: &str, table: &Table, out: &mut Vec<(String, Value)>) {
            for (key, value) in table {
                let path = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
                match value {
                    Value::Table(t) => walk(&path, t, out),
                    Value::Array(_) => {}
                    v => out.push((path, v.clone())),
                }
            }
        }
        let mut out = Vec::new();
        walk("", &self.0, &mut out);
        out
    }
}

/// `Config::named_files` of a table, in arrays of any depth too; with `assigned` also what the assignments among its
/// texts name (`set = ["arm.urdf_file = 'a.urdf'"]` of a task, line or project file), read as `set_text` reads them.
pub fn named_files(table: &Table, assigned: bool) -> Vec<(String, String)> {
    fn walk(prefix: &str, value: &Value, assigned: bool, out: &mut Vec<(String, String)>) {
        match value {
            Value::Table(t) => t.iter().for_each(|(key, v)| walk(&format!("{prefix}.{key}"), v, assigned, out)),
            Value::Array(a) => a.iter().for_each(|v| walk(prefix, v, assigned, out)),
            Value::String(name) if prefix.ends_with("_file") && !name.is_empty() && !name.starts_with("builtin:") => {
                out.push((prefix.trim_start_matches('.').to_string(), name.clone()));
            }
            Value::String(text) if assigned => {
                // No key has quotes: a reader that took `"a"."b_file"` for `a.b_file` would find a file here all the same.
                if let Ok((path, value)) = assignment_of(text) {
                    walk(&path.replace(['"', '\''], ""), &value, assigned, out);
                }
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    table.iter().for_each(|(key, v)| walk(key, v, assigned, &mut out));
    out
}

/// `named_files` of one assignment (`--set`); none of a text that is no assignment.
pub fn assigned_files(assignment: &str) -> Vec<(String, String)> {
    named_files(&Table::from_iter([("set".to_string(), Value::String(assignment.into()))]), true)
}

/// The largest and the smallest non-zero size of a number a config may hold, in its SI unit. The shipped configs and the
/// catalogue lie between 1e-6 (an encoder step, m) and 2.1e11 (steel's Young's modulus, Pa); a value beyond is a slip
/// of the exponent, and 1e30 or 1e-30 in a stiffness, damping, inductance or ratio overflowed the integration to NaN.
const LARGEST: f64 = 1e15;
const SMALLEST: f64 = 1e-15;

/// `value` as a config's number at `path`, for a reader that takes it from TOML itself: refused out of range.
pub fn number(value: f64, path: &str) -> Result<f64> {
    if value.abs() < SMALLEST {
        // What is left of a sum in floating point (a pose of 5e-17 m) is zero, not a slip of the exponent; as zero, a
        // key that must be positive still refuses it.
        Ok(0.0)
    } else if value.abs() <= LARGEST {
        Ok(value)
    } else {
        Err(ConfigError::Bounded(Bound::Number, path.into()))
    }
}

/// The path and the value (TOML syntax) of one `path=value` assignment.
fn assignment_of(assignment: &str) -> Result<(&str, Value)> {
    let bad = || ConfigError::Parse(assignment.into());
    let (path, value) = assignment.split_once('=').ok_or_else(bad)?;
    let mut parsed: Table = format!("v = {value}").parse().map_err(|_| bad())?;
    // One assignment: a second line ("a = 1\nb = 2") parsed beside `v` and was dropped without a word.
    if parsed.len() != 1 {
        return Err(bad());
    }
    Ok((path.trim(), parsed.remove("v").ok_or_else(bad)?))
}

/// `new` in the type of `old`: an integer where a float was is the float, any other change of type is refused. A table
/// set as a whole has its integers made floats where `old` has floats (`mass={carriage_kg=4}`), as `floats_as_in` does.
fn of_type(old: &Value, new: Value, path: &str) -> Result<Value> {
    fn floats_like(old: &Value, new: &mut Value) {
        match (old, new) {
            (Value::Float(_), new @ Value::Integer(_)) => *new = Value::Float(new.as_integer().unwrap_or(0) as f64),
            (Value::Table(old), Value::Table(new)) => {
                for (key, inner) in new.iter_mut() {
                    if let Some(old) = old.get(key) {
                        floats_like(old, inner);
                    }
                }
            }
            _ => {}
        }
    }
    match (old, new) {
        (Value::Float(_), Value::Integer(i)) => Ok(Value::Float(i as f64)),
        (old, mut new) if old.same_type(&new) => {
            floats_like(old, &mut new);
            Ok(new)
        }
        _ => Err(ConfigError::Type(path.into())),
    }
}

/// `a` and `b` as `Config::same_as` takes them.
pub fn same_numbers(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Table(a), Value::Table(b)) => {
            a.len() == b.len() && a.iter().all(|(k, v)| b.get(k).is_some_and(|w| same_numbers(v, w)))
        }
        (Value::Integer(i), Value::Float(f)) | (Value::Float(f), Value::Integer(i)) => *i as f64 == *f,
        (a, b) => a == b,
    }
}

fn as_f64(value: &Value) -> Option<f64> {
    match value {
        Value::Float(f) => Some(*f),
        Value::Integer(i) => Some(*i as f64),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TEXT: &str = "format_version = 1\n[a]\nmass_kg = 2.0\non = true\n[a.b]\nlist = [1, 2.5]\n";

    /// A file's name is found in lists of any depth, and with `assigned` in the assignments a list holds, however they
    /// are quoted; the plain walk takes those for texts.
    #[test]
    fn the_files_a_table_names_are_found_wherever_they_stand() {
        let text = "set = [\"a.b_file = 'x'\", 'a = { b_file = \"y\" }', 'c = 1', 'words']\n\
                    d_file = ['z', ['zz']]\n[[e]]\nf_file = 'g'\nh_file = 'builtin:i'\nj_file = ''\n";
        let table: Table = text.parse().unwrap();
        let names = |assigned| -> Vec<String> { named_files(&table, assigned).into_iter().map(|(_, n)| n).collect() };
        assert_eq!(names(false), ["z", "zz", "g"]);
        assert_eq!(names(true), ["z", "zz", "g", "x", "y"]);
        assert_eq!(assigned_files("a.b_file=[\n'x']"), [("a.b_file".to_string(), "x".to_string())]);
    }

    /// A typo of one letter finds the path it was meant for (also one missing from the config altogether, `Unknown`), a
    /// name far off finds none, a path of the config itself is no typo of itself, and a refused value is shown.
    #[test]
    fn hints_name_the_nearest_path_and_the_value() {
        let c = Config::parse(TEXT).unwrap();
        let near = |p: &str| c.hint(&ConfigError::Missing(p.into()));
        assert_eq!(near("a.mas_kg"), Some(ConfigHint::Nearest("a.mass_kg".into())));
        assert_eq!(c.hint(&ConfigError::Unknown("a.onn".into())), Some(ConfigHint::Nearest("a.on".into())));
        // An array is a value a typo may be meant for too (`--set "start={pos=[0.1]}"` for `start.pose`).
        assert_eq!(c.hint(&ConfigError::Unknown("a.b.lst".into())), Some(ConfigHint::Nearest("a.b.list".into())));
        assert_eq!(near("something.entirely_else"), None);
        assert_eq!(near("a.mass_kg"), None);
        assert_eq!(c.hint(&ConfigError::Invalid("a.mass_kg".into())), Some(ConfigHint::Value("2.0".into())));
        assert_eq!(c.hint(&ConfigError::Invalid("a.nowhere".into())), None);
        assert_eq!(c.hint(&ConfigError::Parse("x".into())), None);
        assert_eq!(edit_distance("kitten", "sitting"), 3);
    }

    /// A value refused by a shared reader is shown with the limit it broke (`positive`: above zero, `non_negative`: not
    /// below zero, `f64`: size), under the same key and detail as any `Invalid`; a site that checks for itself
    /// (`Invalid`) is shown with its value only.
    #[test]
    fn hints_name_the_limit_a_shared_reader_refused() {
        let c = Config::parse("format_version = 1\nzero = 0.0\nneg = -5.5\nbig = 1e20\n").unwrap();
        let hint = |e: Result<f64>| c.hint(&e.unwrap_err());
        assert_eq!(hint(c.positive("neg")), Some(ConfigHint::Bounded("-5.5".into(), Bound::Positive)));
        assert_eq!(hint(c.positive("zero")), Some(ConfigHint::Bounded("0.0".into(), Bound::Positive)));
        assert_eq!(hint(c.non_negative("neg")), Some(ConfigHint::Bounded("-5.5".into(), Bound::NonNegative)));
        assert_eq!(hint(c.f64("big")), Some(ConfigHint::Bounded("1e20".into(), Bound::Number)));
        let refused = c.positive("neg").unwrap_err();
        assert_eq!((refused.key(), refused.detail()), ("error-config-invalid", "neg"));
        assert_eq!(refused, ConfigError::Invalid("neg".into()));
        assert_eq!(c.hint(&ConfigError::Invalid("neg".into())), Some(ConfigHint::Value("-5.5".into())));
    }

    #[test]
    fn reads_values_by_path() {
        let c = Config::parse(TEXT).unwrap();
        assert_eq!(c.f64("a.mass_kg").unwrap(), 2.0);
        assert!(c.bool("a.on").unwrap());
        assert_eq!(c.f64s("a.b.list").unwrap(), vec![1.0, 2.5]);
        assert_eq!(c.f64("a.nope"), Err(ConfigError::Missing("a.nope".into())));
        assert_eq!(c.f64("a.on"), Err(ConfigError::Type("a.on".into())));
    }

    #[test]
    fn rejects_wrong_format_version() {
        assert!(matches!(Config::parse("format_version = 2"), Err(ConfigError::Newer(_))));
        assert_eq!(Config::parse("x = 1"), Err(ConfigError::Missing("format_version".into())));
        let mut cfg = Config::parse("format_version = 1").unwrap();
        assert!(matches!(cfg.set_text("format_version = 2"), Err(ConfigError::Version(_))));
        assert!(cfg.set_text("format_version = 1").is_ok() && Config::parse(&cfg.to_text().unwrap()).is_ok());
    }

    #[test]
    fn set_keeps_types_and_rejects_new_keys() {
        let mut c = Config::parse(TEXT).unwrap();
        c.set_text("a.mass_kg = 3").unwrap();
        assert_eq!(c.f64("a.mass_kg").unwrap(), 3.0);
        c.set_text("a.on=false").unwrap();
        assert!(!c.bool("a.on").unwrap());
        assert!(c.set_text("a.typo = 1").is_err());
        assert!(c.set_text("a.on = 1").is_err());
        assert_eq!(c.leaves().len(), 3);
    }

    /// A table set as a whole keeps the types of the table it replaces: `mass_kg = 4` in it is the float 4.0, as
    /// `a.mass_kg = 4` alone is, so it is no count; an integer of a key that was an integer stays one.
    #[test]
    fn a_table_set_as_a_whole_keeps_float_keys_floats() {
        let mut c = Config::parse("format_version = 1\n[a]\nmass_kg = 2.0\nteeth = 20\n").unwrap();
        c.set_text("a = {mass_kg = 4, teeth = 30}").unwrap();
        assert_eq!(c.get("a.mass_kg"), Ok(&Value::Float(4.0)));
        assert_eq!(c.get("a.teeth"), Ok(&Value::Integer(30)));
        c.set_text("a.mass_kg = 4.5").unwrap();
        assert_eq!(c.f64("a.mass_kg"), Ok(4.5));
    }

    /// A key the config has not got is added where the schema has it (in the schema's type: an integer for a float is the
    /// float, a bool for it refused) or the optional list names it, with its tables; a misspelt one is still refused, and
    /// the hint finds the key it was meant for among those it could have added.
    #[test]
    fn set_within_adds_the_keys_a_file_may_have() {
        let schema = Config::parse("format_version = 1\n[a]\nmass_kg = 2.0\n[d.x]\nkp = 0.5\n").unwrap();
        let optional = ["r.altitude_m"];
        let mut c = Config::parse("format_version = 1\n[a]\nmass_kg = 2.0\n").unwrap();
        c.set_text_within("d.x.kp = 1", &schema, &optional).unwrap();
        assert_eq!(c.get("d.x.kp"), Ok(&Value::Float(1.0)));
        c.set_text_within("r.altitude_m = 2000", &schema, &optional).unwrap();
        assert_eq!(c.f64("r.altitude_m"), Ok(2000.0));
        assert_eq!(c.set_text_within("a.mass_kg = 3", &schema, &optional), Ok(()));
        assert_eq!(c.set_text_within("d.x.kp = true", &schema, &optional), Err(ConfigError::Type("d.x.kp".into())));
        assert_eq!(c.set_text_within("d.x = 1", &schema, &optional), Err(ConfigError::Type("d.x".into())));
        let misspelt = c.set_text_within("r.altitud_m = 2000", &schema, &optional).unwrap_err();
        assert_eq!(misspelt, ConfigError::Unknown("r.altitud_m".into()));
        let fresh = Config::parse("format_version = 1\n").unwrap();
        assert_eq!(fresh.hint_within(&misspelt, &schema, &optional), Some(ConfigHint::Nearest("r.altitude_m".into())));
        assert_eq!(fresh.hint(&misspelt), None);
        assert_eq!(Config::parse(&c.to_text().unwrap()), Ok(c));
    }

    /// NaN and infinity are numbers to TOML and to no component: no read lets them through.
    #[test]
    fn numbers_that_are_not_finite_or_negative_are_refused_with_their_key() {
        let c = Config::parse("format_version = 1\na = nan\nb = -inf\nc = [1.0, nan]\nd = -1.0\ne = 0.0\n").unwrap();
        for path in ["a", "b"] {
            assert_eq!(c.f64(path), Err(ConfigError::Invalid(path.into())));
            assert_eq!(c.positive(path), Err(ConfigError::Invalid(path.into())));
            assert_eq!(c.non_negative(path), Err(ConfigError::Invalid(path.into())));
        }
        assert_eq!(c.f64s("c"), Err(ConfigError::Invalid("c".into())));
        assert_eq!((c.f64("d"), c.non_negative("d")), (Ok(-1.0), Err(ConfigError::Invalid("d".into()))));
        assert_eq!(c.non_negative("e"), Ok(0.0));
    }

    /// The default config is the schema: a key it does not have is refused by name, except under `[bounds]`
    /// and where it is named as optional.
    #[test]
    fn a_key_the_schema_does_not_have_is_refused() {
        let schema = Config::parse(TEXT).unwrap();
        let file = |text: &str| {
            Config::parse(&format!("format_version = 1\n{text}")).unwrap().check_keys(&schema, &["a.more_kg"])
        };
        assert_eq!(file("[a]\nmass_kg = 3.0\nmore_kg = 1.0\n[bounds]\nanything = [1, 2]\n"), Ok(()));
        assert_eq!(file("[a]\nmas_kg = 3.0\n"), Err(ConfigError::Unknown("a.mas_kg".into())));
        assert_eq!(file("[a.b]\nlist = [1]\nmore = 1\n"), Err(ConfigError::Unknown("a.b.more".into())));
        assert_eq!(file("[typo]\nx = 1\n"), Err(ConfigError::Unknown("typo".into())));
    }
}
