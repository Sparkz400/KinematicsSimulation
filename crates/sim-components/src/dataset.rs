//! Published measured datasets (`datasets/<id>/`): a `dataset.toml` with the metadata, a README, and per
//! recording a trace file with its mapping. `check` says what keeps a folder from being published; the
//! format is described in datasets/README.md.

use crate::gear_bench;
use crate::identify::parse_sweep;
use crate::import::{Mapping, decode, import};
use sim_core::files;
use std::path::Path;
use toml::{Table, Value};

pub const LICENSES: [&str; 5] = ["CC0-1.0", "CC-BY-4.0", "CC-BY-SA-4.0", "ODbL-1.0", "PDDL-1.0"];
/// The test moves of docs/measurement-procedure.md.
pub const TESTS: [&str; 9] = [
    "inertia-sines",
    "friction-map",
    "slow-reversal",
    "torque-step",
    "noise-excitation",
    "frequency-response",
    "cycle",
    // A gearbox on a bench of its own: no machine, no map, fixed columns (`gear_bench`).
    gear_bench::TESTS[0],
    gear_bench::TESTS[1],
];

/// (table, key, required, kind): `s` text, `n` number, `b` true/false, `a` a list of texts.
const SCHEMA: &[(&str, &str, bool, char)] = &[
    ("dataset", "id", true, 's'),
    ("dataset", "title", true, 's'),
    ("dataset", "description", true, 's'),
    ("dataset", "license", true, 's'),
    ("dataset", "contributor", true, 's'),
    ("dataset", "recorded", true, 's'),
    ("dataset", "synthetic", true, 'b'),
    ("dataset", "validation", false, 's'),
    ("machine", "kind", true, 's'),
    ("machine", "transmission", true, 's'),
    ("machine", "mounting", true, 's'),
    ("machine", "travel_per_motor_rev_m", false, 'n'),
    ("machine", "payload_kg", false, 'n'),
    ("machine", "config", false, 's'),
    ("machine", "simulator", false, 's'),
    ("machine", "set", false, 'a'),
    ("drive", "vendor", true, 's'),
    ("drive", "family", true, 's'),
    ("drive", "current_cycle_s", false, 'n'),
    ("drive", "speed_cycle_s", false, 'n'),
    ("drive", "position_cycle_s", false, 'n'),
    ("motor", "family", true, 's'),
    ("motor", "rated_torque_nm", true, 'n'),
    ("motor", "rotor_inertia_kg_m2", false, 'n'),
    ("motor", "encoder_counts_per_rev", false, 'n'),
    ("recording", "file", true, 's'),
    ("recording", "map", false, 's'),
    ("recording", "test", true, 's'),
    ("recording", "sample_time_s", false, 'n'),
    ("recording", "notes", false, 's'),
];

fn kind_ok(value: &Value, kind: char) -> bool {
    match kind {
        's' => value.is_str(),
        'b' => value.is_bool(),
        'a' => value.as_array().is_some_and(|a| a.iter().all(Value::is_str)),
        _ => value.as_float().or(value.as_integer().map(|i| i as f64)).is_some_and(|v| v.is_finite() && v >= 0.0),
    }
}

/// Checks a table against the schema of `name`: required keys there, every key known, values of their kind.
fn check_table(name: &str, table: &Table, problems: &mut Vec<String>) {
    let schema: Vec<_> = SCHEMA.iter().filter(|s| s.0 == name).collect();
    for (_, key, required, kind) in &schema {
        match table.get(*key) {
            None if *required => problems.push(format!("{name}.{key} is missing")),
            Some(v) if !kind_ok(v, *kind) => problems.push(format!("{name}.{key} has the wrong kind of value")),
            _ => {}
        }
    }
    for key in table.keys().filter(|k| !schema.iter().any(|s| s.1 == k.as_str())) {
        problems.push(format!("{name}.{key} is not a known key"));
    }
}

/// What in a text gives away a person, a network or a machine: e-mail addresses, IP addresses and TwinCAT
/// AMS Net IDs, absolute paths of a user's or a project's folders, serial numbers. One line per finding.
pub fn personal_data(file: &str, text: &str) -> Vec<String> {
    let mut found = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let at = |what: &str| format!("{file}, line {}: {what}", n + 1);
        let lower = line.to_lowercase();
        if line
            .split(|c: char| c.is_whitespace() || ",;\t\"'<>()".contains(c))
            .any(|w| w.contains('@') && w.split('@').nth(1).is_some_and(|d| d.contains('.')))
        {
            found.push(at("an e-mail address"));
        }
        let dotted = line.split(|c: char| !(c.is_ascii_digit() || c == '.')).any(|w| {
            // A sentence's full stop is not part of the address.
            let parts: Vec<&str> = w.trim_matches('.').split('.').collect();
            (parts.len() == 4 || parts.len() == 6)
                && parts.iter().all(|p| !p.is_empty() && p.len() <= 3 && p.parse::<u16>().is_ok_and(|v| v < 256))
        });
        // IPv6: hex groups with a "::" or all eight of them (a time 12:30:00 has neither).
        let ipv6 = line.split(|c: char| c.is_whitespace() || ",;\"'()[]<>".contains(c)).any(|w| {
            let groups = w.split(':').filter(|g| !g.is_empty()).count();
            w.chars().all(|c| c.is_ascii_hexdigit() || c == ':')
                && groups >= 2
                && (w.contains("::") || w.matches(':').count() == 7)
        });
        if dotted || ipv6 {
            found.push(at("an IP address or AMS Net ID"));
        }
        // A drive letter with either slash (not the scheme of a URL), a UNC share, or a user's home.
        let bytes = line.as_bytes();
        let drive_path = (0..bytes.len().saturating_sub(2)).any(|i| {
            bytes[i].is_ascii_alphabetic()
                && bytes[i + 1] == b':'
                && (bytes[i + 2] == b'\\' || bytes[i + 2] == b'/')
                && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric())
        });
        if drive_path
            || line.contains("\\\\")
            || lower.contains("/home/")
            || lower.contains("/users/")
            || lower.contains("\\users\\")
        {
            found.push(at("an absolute path"));
        }
        if ["serial", "serien", "s/n", "s/no"].iter().any(|w| lower.contains(w)) {
            found.push(at("a serial number"));
        }
    }
    found
}

/// One `[[recording]]`: its file, its mapping ("" for a frequency response) and its test move.
pub struct Recording {
    pub file: String,
    pub map: String,
    pub test: String,
}

/// What `sim-cli fit --dataset` reads of a folder: the metadata it reports and the recordings in their order.
pub struct Contents {
    pub id: String,
    pub title: String,
    pub license: String,
    pub synthetic: bool,
    /// `machine.simulator`, the simulator's machine the dataset is replayed on; "" if not named.
    pub simulator: String,
    /// `machine.config`, a file in the folder; "" for the machine's default config.
    pub config: String,
    /// `machine.set`, values set on top of the config as `--set` does (`"effects.payload = false"`).
    pub set: Vec<String>,
    pub recordings: Vec<Recording>,
}

/// The folder's `dataset.toml` as `Contents`; its problems are `check`'s business, here only what cannot be read and a
/// file, map or config that is not a plain name in the folder.
pub fn contents(dir: &Path) -> Result<Contents, String> {
    let text = files::read(dir.join("dataset.toml")).map_err(|e| format!("dataset.toml: {e}"))?;
    let table: Table = decode(&text).parse().map_err(|e| format!("dataset.toml: {e}"))?;
    let get = |t: &Table, k: &str| t.get(k).and_then(Value::as_str).unwrap_or("").to_string();
    let empty = Table::new();
    let part = |name: &str| table.get(name).and_then(Value::as_table).unwrap_or(&empty);
    let (dataset, machine) = (part("dataset"), part("machine"));
    let recordings = table.get("recording").and_then(Value::as_array).map_or(&[][..], Vec::as_slice);
    // Only plain names of files in the folder: the report reads them and names its own files after them.
    let names = recordings.iter().filter_map(Value::as_table).flat_map(|r| [get(r, "file"), get(r, "map")]);
    if let Some(bad) =
        names.chain([get(machine, "config")]).find(|f| f.contains(['/', '\\', ':']) || f.starts_with('.'))
    {
        return Err(format!("{bad}: has to be the plain name of a file in the folder"));
    }
    Ok(Contents {
        id: get(dataset, "id"),
        title: get(dataset, "title"),
        license: get(dataset, "license"),
        synthetic: dataset.get("synthetic").and_then(Value::as_bool).unwrap_or(false),
        simulator: get(machine, "simulator"),
        config: get(machine, "config"),
        set: machine
            .get("set")
            .and_then(Value::as_array)
            .map_or(Vec::new(), |a| a.iter().filter_map(Value::as_str).map(String::from).collect()),
        recordings: recordings
            .iter()
            .filter_map(Value::as_table)
            .map(|r| Recording { file: get(r, "file"), map: get(r, "map"), test: get(r, "test") })
            .collect(),
    })
}

/// The optional replay protocol must cover exactly the mapped recordings.
/// Never open a path from the protocol. The folder check already validates
/// the recording paths and scans the protocol for personal data.
fn check_protocol(text: &str, recordings: &[Value]) -> Result<(), String> {
    let protocol = text.parse::<Table>().map_err(|e| e.to_string())?;
    if protocol.get("version").and_then(Value::as_integer) != Some(1) {
        return Err("unsupported protocol version".into());
    }
    let mut mapped = std::collections::BTreeSet::new();
    for row in recordings.iter().filter(|row| row.get("map").is_some()) {
        let file = row.get("file").and_then(Value::as_str).ok_or("missing recording file")?;
        if !mapped.insert(file) {
            return Err(format!("duplicate recording {file}"));
        }
    }
    let cases = protocol.get("case").and_then(Value::as_array).ok_or("missing [[case]]")?;
    for case in cases {
        let file = case.get("file").and_then(Value::as_str).ok_or("missing case file")?;
        if !mapped.remove(file) {
            return Err(format!("unknown or repeated recording {file}"));
        }
        if !matches!(case.get("role").and_then(Value::as_str), Some("fit" | "selection" | "check")) {
            return Err(format!("unknown recording role for {file}"));
        }
    }
    if cases.is_empty() || !mapped.is_empty() {
        return Err("each mapped recording needs one explicit role".into());
    }
    Ok(())
}

/// Everything that keeps the folder `dir` from being published; empty when it is fine.
pub fn check(dir: &Path) -> Vec<String> {
    let mut problems = Vec::new();
    let read = |name: &str| files::read(dir.join(name)).map(|b| decode(&b));
    let Ok(text) = read("dataset.toml") else { return vec!["dataset.toml is missing".into()] };
    // `.` or `..` has no name of its own: the folder's is that of its full path.
    let full = dir.canonicalize().unwrap_or_else(|_| dir.to_path_buf());
    let folder = full.file_name().and_then(|n| n.to_str()).unwrap_or("").to_string();
    if read("README.md").is_err() {
        problems.push("README.md is missing".into());
    }
    let table: Table = match text.parse() {
        Ok(t) => t,
        Err(e) => return vec![format!("dataset.toml: {e}")],
    };
    for key in table.keys().filter(|k| !["dataset", "machine", "drive", "motor", "recording"].contains(&k.as_str())) {
        problems.push(format!("{key} is not a known table"));
    }
    let recordings = table.get("recording").and_then(Value::as_array).cloned().unwrap_or_default();
    let test_of = |r: &Value| r.get("test").and_then(Value::as_str).is_some_and(|t| gear_bench::TESTS.contains(&t));
    let bench = !recordings.is_empty() && recordings.iter().all(test_of);
    if !bench && recordings.iter().any(test_of) {
        problems.push(format!("{} do not go together with other tests", gear_bench::TESTS.join(" and ")));
    }
    for name in ["dataset", "machine", "drive", "motor"] {
        match table.get(name).and_then(Value::as_table) {
            Some(t) => check_table(name, t, &mut problems),
            // A gearbox's bench need not know its motor and drive.
            None if bench && matches!(name, "drive" | "motor") => {}
            None => problems.push(format!("[{name}] is missing")),
        }
    }
    let get = |t: &str, k: &str| table.get(t).and_then(|v| v.get(k)).and_then(Value::as_str).unwrap_or("");
    if table.get("dataset").is_some() {
        if get("dataset", "id") != folder {
            problems.push(format!("dataset.id has to be the folder's name, {folder}"));
        }
        if !LICENSES.contains(&get("dataset", "license")) {
            problems.push(format!("dataset.license has to be one of {}", LICENSES.join(", ")));
        }
        let recorded = get("dataset", "recorded");
        let month = recorded.len() == 7
            && recorded.as_bytes()[4] == b'-'
            && recorded[..4].parse::<u16>().is_ok()
            && recorded[5..].parse::<u8>().is_ok_and(|m| (1..=12).contains(&m));
        if !month {
            problems.push("dataset.recorded has to be year and month only, YYYY-MM".into());
        }
    }
    if recordings.is_empty() {
        problems.push("[[recording]] is missing".into());
    }
    let mut listed = vec!["dataset.toml".to_string(), "README.md".to_string()];
    if let Some(name) = table.get("dataset").and_then(|d| d.get("validation")).and_then(Value::as_str) {
        if name == "validation.toml" {
            listed.push(name.to_string());
            if let Err(why) = read(name).map_err(|e| e.to_string()).and_then(|text| check_protocol(&text, &recordings))
            {
                problems.push(format!("{name}: {why}"));
            }
        } else {
            problems.push("dataset.validation must name validation.toml".into());
        }
    }
    // The measured machine as a config of one of the simulator's machines, a TOML file in the folder.
    let config = get("machine", "config");
    if !config.is_empty() {
        listed.push(config.to_string());
        if config.contains(['/', '\\', ':']) || config.starts_with('.') {
            problems.push("machine.config has to be the plain name of a file in the folder".into());
        } else {
            match read(config).map(|text| text.parse::<Table>()) {
                Ok(Ok(_)) => {}
                Ok(Err(e)) => problems.push(format!("machine.config: {e}")),
                Err(_) => problems.push(format!("machine.config: {config} is missing")),
            }
        }
    }
    for (i, r) in recordings.iter().enumerate() {
        let Some(r) = r.as_table() else { continue };
        let before = problems.len();
        check_table("recording", r, &mut problems);
        if problems.len() > before {
            continue;
        }
        if !bench && r.get("sample_time_s").is_none() {
            problems.push("recording.sample_time_s is missing".into());
            continue;
        }
        let field = |k: &str| r.get(k).and_then(Value::as_str).unwrap_or("").to_string();
        let (file, map, test) = (field("file"), field("map"), field("test"));
        let name = format!("recording {} ({file})", i + 1);
        if !TESTS.contains(&test.as_str()) {
            problems.push(format!("{name}: test has to be one of {}", TESTS.join(", ")));
        }
        // Only files in the folder itself.
        let inside = |f: &str| !f.is_empty() && !f.contains(['/', '\\', ':']) && !f.starts_with('.');
        if !inside(&file) || (!map.is_empty() && !inside(&map)) {
            problems.push(format!("{name}: file and map have to be plain names of files in the folder"));
            continue;
        }
        listed.push(file.clone());
        listed.push(map.clone());
        let Ok(trace) = read(&file) else {
            problems.push(format!("{name}: the file is missing"));
            continue;
        };
        if test == "frequency-response" {
            match parse_sweep(&trace) {
                Ok(points) if points.len() >= 10 => {}
                Ok(_) => problems.push(format!("{name}: fewer than 10 points")),
                Err(e) => problems.push(format!("{name}: {} {}", e.key, e.detail)),
            }
            continue;
        }
        if gear_bench::TESTS.contains(&test.as_str()) {
            if !map.is_empty() || !get("machine", "simulator").is_empty() {
                problems.push(format!("{name}: a gearbox's bench takes no map and no machine.simulator"));
            }
            let read = if test == gear_bench::TESTS[0] {
                gear_bench::parse_warm_up(&trace).map(|_| ())
            } else {
                gear_bench::parse_error_curve(&trace).map(|_| ())
            };
            if let Err(e) = read {
                problems.push(format!("{name}: {} {}", e.key, e.detail));
            }
            continue;
        }
        if map.is_empty() {
            problems.push(format!("{name}: a trace needs a map"));
            continue;
        }
        let mapping = match read(&map)
            .map_err(|e| e.to_string())
            .and_then(|m| Mapping::parse(&m).map_err(|e| format!("{} {}", e.key, e.detail)))
        {
            Ok(m) => m,
            Err(e) => {
                problems.push(format!("{name}: map: {e}"));
                continue;
            }
        };
        match import(&trace, &mapping) {
            Ok(imported) => {
                let t = &imported.trace.time;
                let step = (t[t.len() - 1] - t[0]) / (t.len() - 1) as f64;
                let stated = r
                    .get("sample_time_s")
                    .and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64)))
                    .unwrap_or(0.0);
                if (step - stated).abs() > 0.01 * stated {
                    problems.push(format!("{name}: sample_time_s is {stated}, the trace has {step:e} s"));
                }
                if t.len() < 100 {
                    problems.push(format!("{name}: fewer than 100 rows"));
                }
            }
            Err(e) => problems.push(format!("{name}: {} {}", e.key, e.detail)),
        }
    }
    // Every file is listed (nothing published by accident) and none gives anyone away.
    for entry in files::entries(dir).unwrap_or_default() {
        let name = entry.file_name().unwrap_or_default().to_string_lossy().into_owned();
        if !listed.contains(&name) {
            problems.push(format!("{name} is not part of any recording; remove it or list it"));
            continue;
        }
        if let Ok(bytes) = files::read(&entry) {
            problems.extend(personal_data(&name, &decode(&bytes)));
        }
    }
    problems
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validation_assigns_each_trace_exactly_once() {
        let data: Table = "recording = [{file='a', map='m'}, {file='b', map='m'}, {file='sweep'}]".parse().unwrap();
        let rows = data["recording"].as_array().unwrap();
        let plan = "version=1\ncase=[{file='a',role='fit'},{file='b',role='check'}]";
        check_protocol(plan, rows).unwrap();
        for bad in [
            plan.replace("'b'", "'a'"),
            plan.replace("'b'", "'../b'"),
            plan.replace("check", "other"),
            plan.replace("version=1", "version=2"),
            plan.replace(",{file='b',role='check'}", ""),
        ] {
            assert!(check_protocol(&bad, rows).is_err(), "{bad}");
        }
    }

    #[test]
    fn personal_data_is_found() {
        let found = |t: &str| personal_data("f", t).len();
        assert_eq!(found("contact: jane.doe@example.com"), 1);
        assert_eq!(found("NetID\t192.168.178.20.1.1"), 1);
        assert_eq!(found("host 10.0.0.12"), 1);
        assert_eq!(found("at 10.1.2.3."), 1);
        assert_eq!(found("C:\\Projekte\\Machine.project"), 1);
        assert_eq!(found("/home/jane/trace.csv"), 1);
        assert_eq!(found("SerialNumber;ST12345"), 1);
        assert_eq!(found("D:/Kunden/Acme/Maschine.project"), 1);
        assert_eq!(found("\\\\fileserver\\projekte\\trace.csv"), 1);
        assert_eq!(found("Seriennummer;ST12345"), 1);
        assert_eq!(found("S/N: 21345"), 1);
        assert_eq!(found("gateway fe80::1c2:3ff:fe4d:5"), 1);
        // A time, a URL and numbers with decimal points are none of these.
        assert_eq!(found("15:56:24.376 12:30:00 https://example.org/data"), 0);
        assert_eq!(found("0.001,1.25,3.5,4.75\n1.2.3"), 0);
        assert_eq!(found("time [s],speed [1/min]"), 0);
    }

    #[test]
    fn contents_refuses_a_file_outside_the_folder() {
        let dir = std::env::temp_dir().join("dataset-contents-escape");
        std::fs::create_dir_all(&dir).unwrap();
        let toml = |file: &str| {
            format!(
                "[machine]
config = \"machine.toml\"
[[recording]]
file = \"{file}\"
map = \"map.toml\"
"
            )
        };
        std::fs::write(dir.join("dataset.toml"), toml("../../escape.csv")).unwrap();
        assert!(contents(&dir).is_err_and(|e| e.contains("escape.csv")));
        std::fs::write(dir.join("dataset.toml"), toml("cycle.csv")).unwrap();
        assert_eq!(contents(&dir).unwrap().recordings[0].file, "cycle.csv");
    }

    /// A gearbox's bench needs no drive, motor, map or sample time, but no machine to be replayed on and no recording of
    /// another test beside it; a column that is missing is named.
    #[test]
    fn a_gearboxs_bench_is_checked_by_its_own_rules() {
        let dir = std::env::temp_dir().join("dataset-gear-bench");
        std::fs::create_dir_all(&dir).unwrap();
        let curve =
            |head: &str| (0..200).fold(format!("{head}\n"), |s, i| s + &format!("{},{}\n", 0.01 * i as f64, 1e-5));
        let toml = |machine: &str, more: &str| {
            format!(
                "[dataset]\nid='dataset-gear-bench'\ntitle='t'\ndescription='d'\nlicense='CC0-1.0'\n\
                 contributor='anonymous'\nrecorded='2026-12'\nsynthetic=true\n\
                 [machine]\nkind='k'\ntransmission='t'\nmounting='m'\n{machine}\
                 [[recording]]\nfile='a.csv'\ntest='transmission-error'\n{more}"
            )
        };
        let problems = |toml: String, head: &str| {
            std::fs::write(dir.join("README.md"), "x").unwrap();
            std::fs::write(dir.join("dataset.toml"), toml).unwrap();
            std::fs::write(dir.join("a.csv"), curve(head)).unwrap();
            check(&dir)
        };
        let head = "output angle,transmission error";
        assert_eq!(problems(toml("", ""), head), Vec::<String>::new());
        assert!(problems(toml("", ""), "angle,transmission error")[0].contains("output angle"));
        assert!(problems(toml("simulator='rack-axis'\n", ""), head)[0].contains("machine.simulator"));
        let mixed = problems(toml("", "[[recording]]\nfile='a.csv'\nmap='m'\ntest='cycle'\nsample_time_s=1.0\n"), head);
        assert!(mixed.iter().any(|p| p.contains("do not go together")), "{mixed:?}");
        assert!(mixed.iter().any(|p| p == "[motor] is missing"), "{mixed:?}");
    }

    /// A `machine.config` that is a path is refused by name, whether or not the file is there: the folder's own
    /// `dataset.toml` names an absolute path to a file that exists outside it (and is no TOML).
    #[test]
    fn check_refuses_a_machine_config_path() {
        let dir = std::env::temp_dir().join("dataset-config-path");
        std::fs::create_dir_all(&dir).unwrap();
        let outside = std::env::temp_dir().join("dataset-config-path-outside.toml");
        std::fs::write(&outside, "not toml =").unwrap();
        let text = format!("[machine]\nconfig = {:?}\n", outside.to_str().unwrap());
        std::fs::write(dir.join("dataset.toml"), text).unwrap();
        let problems = check(&dir);
        assert!(problems.iter().any(|p| p.contains("plain name")), "{problems:?}");
        assert!(!problems.iter().any(|p| p.starts_with("machine.config:")), "{problems:?}");
    }
}
