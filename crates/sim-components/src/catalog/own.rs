//! A company's own rows over the catalogue (`--catalog-extra DIR`): a folder laid out as `catalog/` is, with only the
//! tables it adds to. A row with the key of one of the catalogue's stands in its place; a maker the catalogue does not
//! have brings its own folder. The rows are held to the catalogue's schema and to its checks of plausibility
//! (`catalog/tools/cataloglib/checks.py`), and `Part::own` says of a part that it is one of them.

use super::{TABLES, compiled};
use serde_json::Value;
use sim_core::ConfigError;
use std::collections::HashMap;
use std::path::Path;

macro_rules! schema {
    ($name:literal) => {
        include_str!(concat!("../../../../catalog/schema/v1/", $name, ".schema.json"))
    };
}

/// What a new table can be, by how its file name begins: the table of the catalogue whose columns it has, the schema of
/// its class (with the further table of that class) and the columns that name a row.
struct Kind {
    begins: &'static str,
    like: &'static str,
    schema: &'static str,
    part: Option<&'static str>,
    key: &'static [&'static str],
}

const KINDS: [Kind; 12] = [
    Kind {
        begins: "motors_",
        like: "beckhoff/motors_am8000.csv",
        schema: schema!("servo_motor"),
        part: None,
        key: &["part_number", "line_voltage_v"],
    },
    Kind {
        begins: "drives_",
        like: "beckhoff/drives_ax5000.csv",
        schema: schema!("drive"),
        part: None,
        key: &["part_number", "line_voltage_v"],
    },
    Kind {
        begins: "gearbox_",
        like: "neugart/gearbox_ple.csv",
        schema: schema!("gearbox"),
        part: None,
        key: &["size", "motor_frame", "ratio"],
    },
    Kind {
        begins: "belt_axes_",
        like: "festo/belt_axes_egc.csv",
        schema: schema!("belt_axis"),
        part: None,
        key: &["series", "size"],
    },
    Kind {
        begins: "linear_motors_",
        like: "beckhoff/linear_motors_al8000.csv",
        schema: schema!("linear_motor"),
        part: None,
        key: &["part_number"],
    },
    Kind {
        begins: "motor_shafts.csv",
        like: "beckhoff/motor_shafts.csv",
        schema: schema!("servo_motor"),
        part: Some("shaft"),
        key: &["part_number_prefix"],
    },
    Kind {
        begins: "ball_screws.csv",
        like: "hiwin/ball_screws.csv",
        schema: schema!("ball_screw"),
        part: None,
        key: &["part_number"],
    },
    Kind {
        begins: "linear_guides.csv",
        like: "hiwin/linear_guides.csv",
        schema: schema!("linear_guide"),
        part: None,
        key: &["part_number"],
    },
    Kind {
        begins: "belt_axes.csv",
        like: "bahr/belt_axes.csv",
        schema: schema!("belt_axis"),
        part: None,
        key: &["series", "size"],
    },
    // Of these the catalogue's own tables take rows, and no other maker's is read.
    Kind {
        begins: "belts.csv",
        like: "megadyne/belts.csv",
        schema: schema!("belt"),
        part: None,
        key: &["profile", "width_m"],
    },
    Kind {
        begins: "profiles.csv",
        like: "item/profiles.csv",
        schema: schema!("beam_profile"),
        part: None,
        key: &["profile"],
    },
    Kind {
        begins: "strut_profiles.csv",
        like: "rexroth/strut_profiles.csv",
        schema: schema!("beam_profile"),
        part: None,
        key: &["profile"],
    },
];

/// The column that marks a row of the company's own.
pub(super) const OWN: &str = "own";

type Table = Vec<HashMap<String, String>>;

fn refused(file: &str, what: impl std::fmt::Display) -> ConfigError {
    ConfigError::Part("error-catalog-own", format!("{file}: {what}"))
}

/// The tables of `dir` by their path in the catalogue, each as the catalogue's text of it with the own rows in; the
/// supplies "<maker>-<volts>v" they add; and the price list `prices.csv`, where the folder has one.
pub(super) struct Own {
    pub tables: Vec<(String, String)>,
    pub supplies: Vec<String>,
    pub prices: Option<String>,
}

/// Reads and checks `dir`. `base` gives a table of the catalogue the rows go over.
pub(super) fn read(dir: &Path, base: &dyn Fn(&str) -> Option<String>) -> Result<Own, ConfigError> {
    let unread =
        |path: &Path, e: std::io::Error| ConfigError::Part("error-catalog-read", format!("{}: {e}", path.display()));
    let mut files: Vec<(String, std::path::PathBuf)> = Vec::new();
    for maker in std::fs::read_dir(dir).map_err(|e| unread(dir, e))? {
        let maker = maker.map_err(|e| unread(dir, e))?.path();
        if !maker.is_dir() {
            continue;
        }
        let name = maker.file_name().unwrap_or_default().to_string_lossy().into_owned();
        for file in std::fs::read_dir(&maker).map_err(|e| unread(&maker, e))? {
            let path = file.map_err(|e| unread(&maker, e))?.path();
            if path.extension().is_some_and(|e| e == "csv") {
                files.push((format!("{name}/{}", path.file_name().unwrap_or_default().to_string_lossy()), path));
            }
        }
    }
    files.sort();
    let prices = dir.join("prices.csv");
    let prices = prices.is_file().then(|| std::fs::read_to_string(&prices).map_err(|e| unread(&prices, e)));
    let mut own = Vec::new();
    for (name, path) in files {
        let text = std::fs::read_to_string(&path).map_err(|e| unread(&path, e))?;
        let (kind, rows) = checked(&name, &text)?;
        own.push((name, kind, rows));
    }
    if own.is_empty() && prices.is_none() {
        return Err(refused(&dir.display().to_string(), "<maker>/<table>.csv"));
    }
    let mut supplies = Vec::new();
    for (name, kind, rows) in &own {
        let maker = name.split('/').next().unwrap_or("");
        if kind.begins == "motors_" && maker != "siemens" {
            for r in rows {
                let supply = format!("{maker}-{}v", r["line_voltage_v"].parse::<f64>().unwrap_or(0.0));
                if !super::SUPPLIES.contains(&supply.as_str()) && !supplies.contains(&supply) {
                    supplies.push(supply);
                }
            }
        }
    }
    let tables: Vec<(String, String)> =
        own.into_iter().map(|(name, kind, rows)| (name.clone(), over(kind, base(&name), &rows))).collect();
    paired_drives_exist(&tables, base)?;
    Ok(Own { tables, supplies, prices: prices.transpose()? })
}

/// One own table, held to the schema of its class and to the checks of plausibility.
fn checked(name: &str, text: &str) -> Result<(&'static Kind, Table), ConfigError> {
    let fail = |what: String| refused(name, what);
    let (maker, file) = name.split_once('/').unwrap_or(("", name));
    let known = TABLES.iter().any(|(table, _)| *table == name);
    if maker == "s210new" || !maker.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_') {
        return Err(fail(format!("{maker}: a-z, 0-9, _")));
    }
    // A new table must be of a kind that is looked up by its name; Siemens' tables each are read under their own.
    let kind = KINDS.iter().enumerate().find(|(_, k)| file.starts_with(k.begins));
    let kind =
        kind.filter(|(i, k)| known || (*i < 8 && (maker != "siemens" || k.begins == "gearbox_"))).map(|(_, k)| k);
    let Some(kind) = kind.filter(|_| file != "gearbox_mass.csv") else {
        let kinds: Vec<&str> = KINDS[..8].iter().map(|k| k.begins).collect();
        return Err(fail(kinds.join(", ")));
    };
    let schema: Value = serde_json::from_str(kind.schema).map_err(|e| fail(e.to_string()))?;
    let schema = kind.part.map_or(&schema, |part| &schema["$defs"][part]);
    let mut lines = text
        .trim_start_matches('\u{feff}')
        .lines()
        .enumerate()
        .filter(|(_, l)| !l.starts_with('#') && !l.trim().is_empty());
    let header: Vec<&str> = lines.next().map_or(Vec::new(), |(_, l)| l.split(',').map(str::trim).collect());
    for (i, column) in header.iter().enumerate() {
        if schema["properties"].get(column).is_none() {
            return Err(fail(format!("column \"{column}\"")));
        }
        if header[..i].contains(column) {
            return Err(fail(format!("column \"{column}\" (2x)")));
        }
    }
    // Siemens' tables have their voltage in the columns or the table, not in the key.
    let like = compiled(if known { name } else { kind.like }).unwrap_or("");
    let columns: Vec<&str> = like.lines().find(|l| !l.starts_with('#')).unwrap_or("").split(',').collect();
    let key: Vec<&str> = kind.key.iter().copied().filter(|k| columns.contains(k)).collect();
    if let Some(missing) = key.iter().find(|k| !header.contains(k)) {
        return Err(fail(format!("missing column \"{missing}\"")));
    }
    let mut out: Table = Vec::new();
    for (at, line) in lines {
        let fail = |what: String| fail(format!("line {}: {what}", at + 1));
        let fields: Vec<&str> = line.split(',').map(str::trim).collect();
        if fields.len() != header.len() {
            return Err(fail(format!("{} fields, the header has {}", fields.len(), header.len())));
        }
        for (column, field) in header.iter().zip(&fields) {
            let rule = &schema["properties"][column];
            if field.is_empty() {
                if key.contains(column) {
                    return Err(fail(format!("{column}: \"\"")));
                }
                continue;
            }
            let number = matches!(rule["type"].as_str(), Some("number" | "integer"));
            let ok = if number {
                field.parse::<f64>().ok().filter(|v| v.is_finite()).is_some_and(|v| {
                    rule["minimum"].as_f64().is_none_or(|low| v >= low)
                        && rule["exclusiveMinimum"].as_f64().is_none_or(|low| v > low)
                        && rule["maximum"].as_f64().is_none_or(|high| v <= high)
                        && (rule["type"] != "integer" || v.fract() == 0.0)
                })
            } else {
                rule["enum"].as_array().is_none_or(|allowed| allowed.iter().any(|a| a == field))
            };
            if !ok {
                let unit = rule["unit"].as_str().map_or(String::new(), |u| format!(" [{u}]"));
                return Err(fail(format!("{column} = {field}{unit}")));
            }
        }
        let mut row: HashMap<String, String> = columns.iter().map(|c| (c.to_string(), String::new())).collect();
        row.extend(header.iter().zip(&fields).map(|(c, f)| (c.to_string(), f.to_string())));
        if columns.contains(&"vendor") && row["vendor"].is_empty() {
            row.insert("vendor".into(), maker.into());
        }
        if out.iter().any(|other| key.iter().all(|k| other[*k] == row[*k])) {
            return Err(fail(key.iter().map(|k| row[*k].as_str()).collect::<Vec<_>>().join(", ") + " (2x)"));
        }
        plausible(kind, maker, &row).map_err(fail)?;
        out.push(row);
    }
    if out.is_empty() {
        return Err(fail("0 rows".into()));
    }
    Ok((kind, out))
}

/// The checks the catalogue's own motors, drives and gearboxes pass (`checks.py`), on one row: what a slip in a unit or a
/// decimal point breaks. Values left out are not checked, but for those a motor or drive cannot be used without.
fn plausible(kind: &Kind, maker: &str, row: &HashMap<String, String>) -> Result<(), String> {
    let get = |column: &str| row.get(column).and_then(|v| v.parse::<f64>().ok());
    let need = |column: &str| get(column).ok_or_else(|| format!("{column}: \"\""));
    let say = |ok: bool, what: String| if ok { Ok(()) } else { Err(what) };
    let close = |a: f64, b: f64, by: f64| (a - b).abs() <= by * b.abs();
    if row.get("vendor").is_some_and(|v| v != maker) {
        return Err(format!("vendor = {}", row["vendor"]));
    }
    match kind.begins {
        "motors_" if maker != "siemens" => {
            let (rated_t, rated_i) = (get("rated_torque_nm"), get("rated_current_a"));
            let m0 = get("static_torque_nm").or(rated_t).ok_or("static_torque_nm: \"\"")?;
            let i0 = get("stall_current_a").or(rated_i).ok_or("stall_current_a: \"\"")?;
            for column in ["rotor_inertia_kgm2", "mass_kg"] {
                need(column)?;
            }
            let (peak_t, peak_i) = (need("max_torque_nm")?, need("max_current_a")?);
            say(peak_t > 1.2 * m0, format!("max_torque_nm = {peak_t}, static_torque_nm = {m0}"))?;
            say(peak_i > 1.2 * i0, format!("max_current_a = {peak_i}, stall_current_a = {i0}"))?;
            let (rated_t, speed, top) = (rated_t.unwrap_or(m0), need("rated_speed_rad_s")?, need("max_speed_rad_s")?);
            say(rated_t <= 1.05 * m0, format!("rated_torque_nm = {rated_t}, static_torque_nm = {m0}"))?;
            say(speed <= 1.001 * top, format!("rated_speed_rad_s = {speed}, max_speed_rad_s = {top}"))?;
            let kt = get("torque_constant_nm_a");
            if let Some(kt) = kt.filter(|_| get("static_torque_nm").is_some()) {
                say(close(kt, m0 / i0, 0.2), format!("torque_constant_nm_a = {kt}, {m0} / {i0}"))?;
            }
            if let (Some(kt), Some(ke)) = (kt, get("voltage_constant_v_s_rad")) {
                say(close(kt, 3f64.sqrt() * ke, 0.2), format!("torque_constant_nm_a = {kt}, sqrt(3) x {ke}"))?;
            }
            if let Some(power) = get("rated_power_w") {
                say(close(power, rated_t * speed, 0.12), format!("rated_power_w = {power}, {rated_t} x {speed}"))?;
            }
            for (more, less) in
                [("rotor_inertia_with_brake_kgm2", "rotor_inertia_kgm2"), ("mass_with_brake_kg", "mass_kg")]
            {
                if let (Some(a), Some(b)) = (get(more), get(less)) {
                    say(a >= b, format!("{more} = {a}, {less} = {b}"))?;
                }
            }
            if let (Some(r), Some(l)) = (get("line_resistance_20c_ohm"), get("line_inductance_h")) {
                say((1e-4..=0.1).contains(&(l / r)), format!("L / R = {:.3e} s", l / r))?;
            }
            if let Some(tau) = get("thermal_time_constant_s") {
                say((60.0..=12000.0).contains(&tau), format!("thermal_time_constant_s = {tau}"))?;
            }
        }
        "drives_" => {
            let (line, rated) = (need("line_voltage_v")?, need("rated_output_current_a")?);
            if let Some(peak) = get("max_output_current_a") {
                say(peak >= rated, format!("max_output_current_a = {peak}, rated_output_current_a = {rated}"))?;
            }
            say(need("axes")? >= 1.0, format!("axes = {}", row["axes"]))?;
            let (bus, trip, on) = (get("dc_link_voltage_v"), get("dc_link_overvoltage_v"), get("braking_threshold_v"));
            if let Some(bus) = bus {
                let below = trip.is_none_or(|trip| bus < trip);
                say((1.2 * line..=2.0 * line).contains(&bus) && below, format!("dc_link_voltage_v = {bus}"))?;
            }
            if let Some(on) = on {
                let below = trip.is_none_or(|trip| on < trip);
                say(on > 2f64.sqrt() * line && below, format!("braking_threshold_v = {on}"))?;
            }
        }
        "gearbox_" => {
            say(need("ratio")? >= 1.0, format!("ratio = {}", row["ratio"]))?;
            if let Some(efficiency) = get("efficiency") {
                say(efficiency <= 1.0, format!("efficiency = {efficiency}"))?;
            }
        }
        _ => {}
    }
    Ok(())
}

/// The text of a table with the own rows first, marked (`OWN`), and the catalogue's below them, without the ones whose key
/// an own row has.
fn over(kind: &Kind, base: Option<String>, own: &Table) -> String {
    let base = base.unwrap_or_default();
    let mut lines = base.lines().filter(|l| !l.starts_with('#') && !l.trim().is_empty());
    let mut columns: Vec<String> = match lines.next() {
        Some(header) => header.split(',').map(String::from).collect(),
        None => compiled(kind.like)
            .and_then(|t| t.lines().find(|l| !l.starts_with('#')))
            .map_or(Vec::new(), |h| h.split(',').map(String::from).collect()),
    };
    let old = columns.len();
    let mut more: Vec<&String> = own.iter().flat_map(|r| r.keys()).filter(|c| !columns.contains(c)).collect();
    more.sort();
    more.dedup();
    columns.extend(more.into_iter().cloned().collect::<Vec<_>>());
    columns.push(OWN.into());
    let place: Vec<usize> = kind.key.iter().filter_map(|k| columns[..old].iter().position(|c| c == k)).collect();
    let mut out = vec![columns.join(",")];
    for row in own {
        let cell = |c: &String| if c == OWN { "1" } else { row.get(c).map_or("", String::as_str) };
        out.push(columns.iter().map(cell).collect::<Vec<_>>().join(","));
    }
    let same = |a: &str, b: &str| a == b || a.parse::<f64>().is_ok_and(|a| b.parse() == Ok(a));
    for line in lines {
        let fields: Vec<&str> = line.split(',').collect();
        if !own.iter().any(|r| place.iter().all(|i| same(fields[*i], &r[&columns[*i]]))) {
            out.push(format!("{line}{}", ",".repeat(columns.len() - old)));
        }
    }
    out.join("\n") + "\n"
}

/// A drive an own motor is paired with is in a drive table of its maker, at its line voltage.
fn paired_drives_exist(tables: &[(String, String)], base: &dyn Fn(&str) -> Option<String>) -> Result<(), ConfigError> {
    let cells = |text: &str| -> Table {
        let mut lines = text.lines().filter(|l| !l.starts_with('#') && !l.trim().is_empty());
        let header: Vec<&str> = lines.next().unwrap_or("").split(',').collect();
        lines.map(|l| header.iter().zip(l.split(',')).map(|(c, f)| (c.to_string(), f.to_string())).collect()).collect()
    };
    let kind = |name: &str, maker: &str, begins: &str| {
        name.split_once('/').is_some_and(|(m, file)| m == maker && file.starts_with(begins))
    };
    for (name, text) in tables {
        let maker = name.split('/').next().unwrap_or("");
        if maker == "siemens" || !kind(name, maker, "motors_") {
            continue;
        }
        let mut drives: Table = Vec::new();
        for (table, text) in tables.iter().filter(|(table, _)| kind(table, maker, "drives_")) {
            let _ = table;
            drives.extend(cells(text));
        }
        for (table, _) in TABLES.iter().filter(|(t, _)| kind(t, maker, "drives_")) {
            if !tables.iter().any(|(own, _)| own == table) {
                drives.extend(cells(&base(table).unwrap_or_default()));
            }
        }
        for motor in cells(text).iter().filter(|m| m[OWN] == "1" && !m["paired_drive"].is_empty()) {
            let line = motor["line_voltage_v"].parse::<f64>();
            let has = drives
                .iter()
                .any(|d| d["part_number"] == motor["paired_drive"] && d["line_voltage_v"].parse::<f64>() == line);
            if !has {
                let what = format!("{}: paired_drive = {}", motor["part_number"], motor["paired_drive"]);
                return Err(refused(name, what));
            }
        }
    }
    Ok(())
}
