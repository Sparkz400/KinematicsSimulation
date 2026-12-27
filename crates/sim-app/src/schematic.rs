//! A machine file as a schematic: its `[machine]` nodes as boxes and what they name as lines, and the changes an editor
//! makes to them. The text stays the truth: every change replaces only the lines it is about, so comments and order
//! stay, and what no change touches stays byte for byte. What a node may hold comes from `sim_netlist::netlist::NODES`,
//! so a new kind of node needs nothing here. Whether the machine then builds, the netlist's own parser says.

use sim_netlist::netlist::{Field, Kind, NODES};
use std::collections::BTreeMap;
use toml::{Table, Value};

/// Why a change was not made, or what a file still lacks: a translation key and what it is about.
pub type Reason = (&'static str, String);
type Result<T> = std::result::Result<T, Reason>;

/// Where an assembly names a body it was carried by, and carries no more.
const CARRIER: &str = "@carrier";

/// The tables of the config a motor may have of its own.
use sim_components::catalog::PER_MOTOR_TABLES;

pub fn fields(list: &str) -> &'static [Field] {
    NODES.iter().find(|(l, ..)| *l == list).map_or(&[], |(_, _, fields)| fields)
}

/// One node: its list, its values as the file has them, and where its lines are in the text.
#[derive(Debug, Clone, PartialEq)]
pub struct Node {
    pub list: &'static str,
    pub id: String,
    pub values: Table,
    /// From the comment above its header to the next one's; `top` is the header.
    start: usize,
    top: usize,
    end: usize,
}

impl Node {
    /// Where a node editor draws it.
    pub fn pos(&self) -> Option<[f32; 2]> {
        let at = self.values.get("pos")?.as_array()?;
        let number = |k: usize| at.get(k).and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64)));
        Some([number(0)? as f32, number(1)? as f32])
    }

    /// Every node this one names: the field and the id.
    pub fn names(&self) -> Vec<(&'static str, String)> {
        let mut out = Vec::new();
        for f in fields(self.list) {
            let Some(value) = self.values.get(f.name) else { continue };
            match f.kind {
                Kind::Ref(_) => out.extend(value.as_str().map(|id| (f.name, id.to_string()))),
                Kind::Refs(_) | Kind::Route(_) => {
                    let ids = value.as_array().into_iter().flatten().filter_map(Value::as_str);
                    out.extend(ids.map(|id| (f.name, id.to_string())));
                }
                Kind::Coefficients(_) => {
                    out.extend(value.as_table().into_iter().flatten().map(|(id, _)| (f.name, id.clone())));
                }
                _ => {}
            }
        }
        out
    }
}

/// Where each table of a text starts and ends: its name, whether it is one of a list (`[[...]]`), and the byte ranges.
struct Block {
    name: String,
    listed: bool,
    start: usize,
    top: usize,
    end: usize,
}

fn blocks(text: &str) -> Vec<Block> {
    let mut out: Vec<Block> = Vec::new();
    let (mut at, mut comment) = (0, None);
    for line in text.split_inclusive('\n') {
        let bare = line.split('#').next().unwrap_or_default().trim();
        let listed = bare.starts_with("[[") && bare.ends_with("]]");
        let name = bare.trim_matches(['[', ']']);
        let plain = |c: char| c.is_alphanumeric() || "_-.\"".contains(c);
        let named =
            !name.is_empty() && name.chars().all(plain) && !name.starts_with(|c: char| c.is_ascii_digit() || c == '"');
        if bare.starts_with('[') && bare.ends_with(']') && named {
            let start = comment.unwrap_or(at);
            if let Some(last) = out.last_mut() {
                last.end = start;
            }
            out.push(Block { name: name.to_string(), listed, start, top: at, end: text.len() });
        }
        comment = if line.trim_start().starts_with('#') { comment.or(Some(at)) } else { None };
        at += line.len();
    }
    out
}

/// The nodes of a machine file's text, in its order. Nodes written another way than as `[[machine.<list>]]` (inline, or
/// the text of a JSON file) are refused: `tidy` writes them so.
pub fn nodes(text: &str) -> Result<Vec<Node>> {
    let out = listed(text)?;
    let whole = parse(text)?;
    let all: usize =
        NODES.iter().filter_map(|(list, ..)| whole.get("machine")?.get(list)?.as_array()).map(Vec::len).sum();
    if all == out.len() { Ok(out) } else { Err(("schematic-unreadable", "[[machine]]".into())) }
}

/// The nodes written as `[[machine.<list>]]`.
fn listed(text: &str) -> Result<Vec<Node>> {
    let mut out = Vec::new();
    for b in blocks(text).into_iter().filter(|b| b.listed) {
        let Some((list, ..)) = b.name.strip_prefix("machine.").and_then(|l| NODES.iter().find(|(n, ..)| *n == l))
        else {
            continue;
        };
        let table: Table = text[b.top..b.end].parse().map_err(|_| ("schematic-unreadable", b.name.clone()))?;
        let node = table["machine"][*list][0].as_table().cloned().unwrap_or_default();
        let id = node.get("id").and_then(Value::as_str).unwrap_or_default().to_string();
        out.push(Node { list, id, values: node, start: b.start, top: b.top, end: b.end });
    }
    Ok(out)
}

fn parse(text: &str) -> Result<Table> {
    text.parse()
        .map_err(|e: toml::de::Error| ("error-config-parse", e.message().lines().next().unwrap_or("").to_string()))
}

/// A text `nodes` can read: the one given where it can, else the same config written out plainly.
pub fn tidy(text: &str) -> Result<String> {
    if nodes(text).is_ok() {
        return Ok(text.to_string());
    }
    let plain = toml::to_string(&parse(text)?).map_err(|e| ("schematic-unreadable", e.to_string()))?;
    nodes(&plain).map(|_| plain)
}

fn find(text: &str, id: &str) -> Result<Node> {
    listed(text)?.into_iter().find(|n| n.id == id).ok_or(("schematic-no-node", id.to_string()))
}

fn newline(text: &str) -> &'static str {
    if text.contains("\r\n") { "\r\n" } else { "\n" }
}

/// The key lines `[top, end)` of a table with `key` at `value` (its TOML text), or without it: the value replaced where the
/// key is there, else a line after the last one.
fn with_key(text: &str, top: usize, end: usize, header: &str, key: &str, value: Option<&str>) -> Result<String> {
    let block = &text[top..end];
    let doc = toml_edit::Document::parse(block).map_err(|_| ("schematic-unreadable", header.to_string()))?;
    let table = header.split('.').try_fold(doc.as_item(), |item, part| {
        let item = item.get(part)?;
        item.as_array_of_tables().map_or(Some(item), |list| list.len().checked_sub(1).and_then(|k| item.get(k)))
    });
    let table = table.and_then(toml_edit::Item::as_table).ok_or(("schematic-unreadable", header.to_string()))?;
    let own = |(k, v): (&toml_edit::Key, &toml_edit::Item)| Some((k.span()?, v.span()?));
    if let Some((k, v)) = table.get_key_value(key).and_then(own) {
        let (k, v) = (k.start + top..k.end + top, v.start + top..v.end + top);
        return Ok(match value {
            Some(value) => format!("{}{value}{}", &text[..v.start], &text[v.end..]),
            // The line goes, with the comment behind the value.
            None => {
                let from = text[..k.start].rfind('\n').map_or(0, |n| n + 1);
                let to = text[v.end..].find('\n').map_or(text.len(), |n| v.end + n + 1);
                format!("{}{}", &text[..from], &text[to..])
            }
        });
    }
    let Some(value) = value else { return Ok(text.to_string()) };
    let last = table.iter().filter(|(_, v)| !v.is_table() && !v.is_array_of_tables()).filter_map(|(_, v)| v.span());
    let after = last.map(|s| s.end).max().unwrap_or(0) + top;
    let line_end = text[after..].find('\n').map_or(text.len(), |n| after + n + 1);
    let gap = if text[..line_end].ends_with('\n') { "" } else { newline(text) };
    Ok(format!("{}{gap}{key} = {value}{}{}", &text[..line_end], newline(text), &text[line_end..]))
}

/// `text` with a node's field at `value` (TOML text), or without the field.
pub fn set_field(text: &str, id: &str, field: &str, value: Option<&str>) -> Result<String> {
    let n = find(text, id)?;
    with_key(text, n.top, n.end, &format!("machine.{}", n.list), field, value)
}

/// `text` with `[table] key = value` (TOML text): the table is added after the one it belongs to where it is not there.
pub fn set_key(text: &str, table: &str, key: &str, value: Option<&str>) -> Result<String> {
    let all = blocks(text);
    if let Some(b) = all.iter().find(|b| b.name == table && !b.listed) {
        return with_key(text, b.top, b.end, table, key, value);
    }
    let Some(value) = value else { return Ok(text.to_string()) };
    let nl = newline(text);
    let family = table.split('.').next().unwrap_or(table);
    let beside = all.iter().rev().find(|b| b.name == family || b.name.starts_with(&format!("{family}.")));
    let at = beside.map(|b| b.end).or(all.iter().find(|b| b.name == "machine").map(|b| b.start)).unwrap_or(text.len());
    let gap = if text[..at].ends_with(&format!("{nl}{nl}")) { "" } else { nl };
    Ok(format!("{}{gap}[{table}]{nl}{key} = {value}{nl}{nl}{}", &text[..at], &text[at..]))
}

/// The number at a dotted path of the text, set: what a field that names it means.
pub fn set_path(text: &str, path: &str, value: &str) -> Result<String> {
    let (table, key) = path.rsplit_once('.').ok_or(("error-config-missing", path.to_string()))?;
    set_key(text, table, key, Some(value))
}

/// `text` with one more node, its lines `values`, after the last of its list (before the first later list).
fn add_block(text: &str, list: &str, values: &Table) -> Result<String> {
    let all = nodes(text)?;
    let place = |l: &str| NODES.iter().position(|(n, ..)| *n == l).unwrap_or(usize::MAX);
    let machine = blocks(text).into_iter().find(|b| b.name == "machine").map(|b| b.end);
    let same = all.iter().rfind(|n| n.list == list).or(all.iter().rfind(|n| place(n.list) < place(list)));
    let at = same.map(|n| n.end).or(machine).ok_or(("schematic-unreadable", "[machine]".to_string()))?;
    let nl = newline(text);
    let gap = if text[..at].ends_with(&format!("{nl}{nl}")) {
        String::new()
    } else if text[..at].ends_with('\n') {
        nl.to_string()
    } else {
        format!("{nl}{nl}")
    };
    // The id first, then in the schema's order.
    let lines: String =
        fields(list).iter().filter_map(|f| values.get(f.name).map(|v| format!("{} = {v}{nl}", f.name))).collect();
    let rest = &text[at..];
    let after = if rest.is_empty() { "" } else { nl };
    Ok(format!("{}{gap}[[machine.{list}]]{nl}{lines}{after}{rest}", &text[..at]))
}

/// A free id near `wanted`.
fn free(taken: &[String], wanted: &str) -> String {
    if !taken.iter().any(|t| t == wanted) {
        return wanted.to_string();
    }
    (2..).map(|n| format!("{wanted}_{n}")).find(|id| !taken.contains(id)).unwrap_or_default()
}

/// The lists the editor offers: a linkage or a scissor stands alone in a file, so beside them nothing that needs a
/// straight axis, and beside anything else neither of them.
pub fn offered(all: &[Node]) -> Vec<&'static str> {
    if all.iter().any(|n| n.list == "joint") {
        return vec!["joint"];
    }
    let alone = |list: &str| ["linkage", "scissor"].contains(&list);
    let shared = ["axis", "motor", "gearbox"];
    let has_alone = all.iter().any(|n| alone(n.list));
    let has_other = all.iter().any(|n| !alone(n.list) && !shared.contains(&n.list));
    let lists = NODES.iter().map(|(list, ..)| *list).filter(|l| *l != "joint");
    lists.filter(|l| shared.contains(l) || if alone(l) { !has_other && !has_alone } else { !has_alone }).collect()
}

/// `text` with a new node of `list` and its id. Its numbers are those of the first such node of the file, else of the
/// first of `donors` (whole machine files) that has one; what it has to name is the first node of the file that fits; a
/// value table the file lacks comes along.
pub fn add(text: &str, list: &'static str, donors: &[&str]) -> Result<(String, String)> {
    let all = nodes(text)?;
    if list == "joint" {
        return add_joint(text, &all);
    }
    let own = all.iter().find(|n| n.list == list).map(|n| (n.clone(), text));
    let donor =
        own.or_else(|| donors.iter().find_map(|d| Some((nodes(d).ok()?.into_iter().find(|n| n.list == list)?, *d))));
    let (sample, from) = donor.ok_or(("schematic-no-node", list.to_string()))?;
    let config = parse(from)?;
    let taken: Vec<String> = all.iter().map(|n| n.id.clone()).collect();
    let id = match list {
        "axis" => ["x", "y", "z", "a", "b", "c"].into_iter().find(|a| !taken.iter().any(|t| t == a)).map(String::from),
        _ => None,
    };
    let mut numbered = (1..).map(|n| format!("{list}_{n}")).filter(|id| !taken.contains(id));
    let id = id.or_else(|| numbered.next()).unwrap_or_default();
    let first = |target: &str| all.iter().find(|n| n.list == target).map(|n| Value::from(n.id.clone()));
    let mut values = Table::new();
    let mut out = text.to_string();
    for f in fields(list) {
        let sampled = sample.values.get(f.name);
        let value = match f.kind {
            Kind::Id => Some(id.clone().into()),
            Kind::Key | Kind::Position => None,
            Kind::Number | Kind::Point => sampled.map(|v| resolved(&config, v)),
            Kind::Bool | Kind::Choice(_) => sampled.cloned(),
            Kind::Table => {
                let name = sampled.and_then(Value::as_str).filter(|_| f.required);
                if let Some(name) = name.filter(|name| at(&parse(&out).unwrap_or_default(), name).is_none()) {
                    out = copy_table(&out, at(&config, name).and_then(Value::as_table), name)?;
                }
                name.map(Value::from)
            }
            Kind::Ref(target) if f.required => first(target),
            Kind::Refs(target) if f.required => Some(Value::Array(first(target).into_iter().collect())),
            Kind::Coefficients(target) if f.required => {
                let one = first(target).and_then(|v| Some((v.as_str()?.to_string(), Value::Integer(1))));
                Some(Value::Table(one.into_iter().collect()))
            }
            _ => None,
        };
        values.extend(value.map(|v| (f.name.to_string(), v)));
    }
    let lowest = all.iter().filter_map(Node::pos).fold(0.0f32, |low, p| low.max(p[1]));
    values.insert("pos".into(), whole([0.0, lowest + 100.0]));
    if list == "axis"
        && let Some(limits) = at(&config, &format!("axis.{}", sample.id)).and_then(Value::as_table)
    {
        out = copy_table(&out, Some(limits), &format!("axis.{id}"))?;
        out = widen_poses(&out, 0.0)?;
    }
    Ok((add_block(&out, list, &values)?, id))
}

/// The lists of an arm with a number per joint, beside its poses.
const PER_JOINT: [&str; 3] = ["kinematics.home_joints", "link_bending.outer_diameter_m", "link_bending.wall_m"];

/// `text` with the lists of `PER_JOINT` changed.
fn per_joint(text: &str, change: impl Fn(&mut Vec<Value>)) -> Result<String> {
    let config = parse(text)?;
    let mut out = text.to_string();
    for path in PER_JOINT {
        if let Some(mut list) = at(&config, path).and_then(Value::as_array).cloned().filter(|l| !l.is_empty()) {
            change(&mut list);
            out = set_path(&out, path, &Value::Array(list).to_string())?;
        }
    }
    Ok(out)
}

/// An arm's `text` with one joint more at its end, where its tool was: like its last turning joint, with that one's limits.
fn add_joint(text: &str, all: &[Node]) -> Result<(String, String)> {
    let joints: Vec<&Node> = all.iter().filter(|n| n.list == "joint").collect();
    let turns = |n: &&Node| n.values.get("moves").and_then(Value::as_str) == Some("turns");
    let k = joints.iter().rposition(turns).ok_or(("schematic-no-node", "joint".to_string()))?;
    let last = joints[joints.len() - 1];
    let config = parse(text)?;
    let sampled = |field: &str| joints[k].values.get(field).map(|v| resolved(&config, v));
    let id = (1..).map(|n| format!("joint_{n}")).find(|id| all.iter().all(|n| n.id != *id)).unwrap_or_default();
    let mut values = Table::from_iter([("id".to_string(), id.clone().into()), ("moves".to_string(), "turns".into())]);
    for field in ["along", "min_rad", "max_rad", "mass_kg", "offset_m", "inertias_kgm2", "products_kgm2", "diameter_m"]
    {
        values.extend(sampled(field).map(|v| (field.to_string(), v)));
    }
    values.insert("ratio".into(), "gearbox.ratio".into());
    let mut out = text.to_string();
    for (field, to) in [("tool_m", "at_m"), ("tool_turned_rad", "turned_rad")] {
        if let Some(v) = last.values.get(field) {
            values.insert(to.into(), v.clone());
            out = set_field(&out, &last.id, field, None)?;
        }
    }
    let pos = last.pos().unwrap_or_default();
    values.insert("pos".into(), whole([pos[0] + 200.0, pos[1]]));
    let limits = at(&config, &format!("axis.j{}", k + 1)).and_then(Value::as_table);
    out = copy_table(&out, limits, &format!("axis.j{}", joints.len() + 1))?;
    out = per_joint(&widen_poses(&out, 0.0)?, |list| list.push(0.0.into()))?;
    Ok((add_block(&out, "joint", &values)?, id))
}

fn whole(pos: [f32; 2]) -> Value {
    Value::Array(pos.iter().map(|v| Value::Integer(v.round() as i64)).collect())
}

fn at<'a>(config: &'a Table, path: &str) -> Option<&'a Value> {
    let (first, rest) = path.split_once('.').map_or((path, None), |(a, b)| (a, Some(b)));
    let value = config.get(first)?;
    rest.map_or(Some(value), |rest| at(value.as_table()?, rest))
}

/// The number at a dotted path of a machine file.
pub fn number_at(config: &Table, path: &str) -> Option<f64> {
    at(config, path).and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64)))
}

/// A number, or a point's three, with the paths they name read from `config`.
fn resolved(config: &Table, value: &Value) -> Value {
    match value {
        Value::String(path) => at(config, path).cloned().unwrap_or_else(|| value.clone()),
        Value::Array(list) => Value::Array(list.iter().map(|v| resolved(config, v)).collect()),
        _ => value.clone(),
    }
}

/// `text` with the plain values of `table` under `[name]`.
fn copy_table(text: &str, table: Option<&Table>, name: &str) -> Result<String> {
    let mut out = text.to_string();
    for (key, value) in table.into_iter().flatten().filter(|(_, v)| !v.is_table()) {
        out = set_key(&out, name, key, Some(&value.to_string()))?;
    }
    Ok(out)
}

/// The start pose and every target of the cycle with one more coordinate, `value`.
fn widen_poses(text: &str, value: f64) -> Result<String> {
    poses(text, |pose| pose.push(value.into()))
}

/// The start pose and the cycle's targets, each changed by `change`.
fn poses(text: &str, change: impl Fn(&mut Vec<Value>)) -> Result<String> {
    let mut out = text.to_string();
    // From the end, so that the places before stay.
    for (b, key) in blocks(text).into_iter().rev().filter_map(|b| match b.name.as_str() {
        "start" => Some((b, "pose")),
        "cycle.segment" => Some((b, "target")),
        _ => None,
    }) {
        let table: Table = text[b.top..b.end].parse().map_err(|_| ("schematic-unreadable", b.name.clone()))?;
        let own = at(&table, "start.pose").or_else(|| table.get("cycle")?.get("segment")?.get(0)?.get("target"));
        if let Some(mut pose) = own.and_then(Value::as_array).cloned() {
            change(&mut pose);
            out = with_key(&out, b.top, b.end, &b.name, key, Some(&Value::Array(pose).to_string()))?;
        }
    }
    Ok(out)
}

/// `text` without the nodes `gone`, and without their names in the others; an axis takes its limits and its coordinate
/// of every pose along.
pub fn remove(text: &str, gone: &[String]) -> Result<String> {
    let mut out = text.to_string();
    let all = nodes(text)?;
    let joints: Vec<&Node> = all.iter().filter(|n| n.list == "joint").collect();
    if let Some(k) = joints.iter().position(|j| gone.contains(&j.id)) {
        // The others are told by their number: only the last one goes without renaming all after it.
        if k + 1 < joints.len() || k == 0 {
            return Err(("schematic-last-joint", joints[k].id.clone()));
        }
        out = per_joint(&poses(&out, |pose| pose.truncate(k))?, |list| list.truncate(k))?;
        for b in blocks(&out).into_iter().rev() {
            let own = PER_MOTOR_TABLES.iter().any(|t| b.name == format!("{t}.{}", k + 1));
            if own || b.name == format!("axis.j{}", k + 1) {
                out.replace_range(b.start..b.end, "");
            }
        }
    }
    let axes: Vec<&Node> = all.iter().filter(|n| n.list == "axis").collect();
    for (k, axis) in axes.iter().enumerate().rev().filter(|(_, a)| gone.contains(&a.id)) {
        out = poses(&out, |pose| {
            if k < pose.len() {
                pose.remove(k);
            }
        })?;
        if let Some(b) = blocks(&out).into_iter().find(|b| b.name == format!("axis.{}", axis.id)) {
            out.replace_range(b.start..b.end, "");
        }
    }
    for node in nodes(&out)?.into_iter().rev().filter(|n| gone.contains(&n.id)) {
        out.replace_range(node.start..node.end, "");
    }
    let motors = || all.iter().filter(|n| n.list == "motor" && gone.contains(&n.id));
    for b in blocks(&out).into_iter().rev() {
        if motors().any(|m| PER_MOTOR_TABLES.iter().any(|t| b.name == format!("{t}.{}", m.id))) {
            out.replace_range(b.start..b.end, "");
        }
    }
    for node in nodes(&out)? {
        for f in fields(node.list) {
            let Some(value) = node.values.get(f.name) else { continue };
            let left = match (f.kind, value) {
                (Kind::Ref(_), Value::String(id)) if gone.contains(id) => None,
                (Kind::Refs(_) | Kind::Route(_), Value::Array(ids)) => {
                    let keep = |v: &&Value| !v.as_str().is_some_and(|id| gone.iter().any(|g| g == id));
                    Some(Value::Array(ids.iter().filter(keep).cloned().collect()))
                }
                (Kind::Coefficients(_), Value::Table(of)) => {
                    let keep = of.iter().filter(|(id, _)| !gone.contains(id));
                    Some(Value::Table(keep.map(|(k, v)| (k.clone(), v.clone())).collect()))
                }
                _ => continue,
            };
            if left.as_ref() != Some(value) {
                out = set_field(&out, &node.id, f.name, left.map(|v| v.to_string()).as_deref())?;
            }
        }
    }
    // The payload goes back to the body that carried the one gone.
    let axes_of = |n: &Node| n.names().into_iter().filter(|(f, _)| *f == "axes").map(|(_, a)| a).collect::<Vec<_>>();
    for body in all.iter().filter(|n| n.list == "body" && gone.contains(&n.id)) {
        let Some(load) = body.values.get("payload_kg") else { continue };
        let left = nodes(&out)?;
        if left.iter().any(|n| n.list == "body" && n.values.contains_key("payload_kg")) {
            continue;
        }
        let under = left.iter().filter(|n| n.list == "body" && axes_of(n).iter().all(|a| axes_of(body).contains(a)));
        if let Some(carrier) = under.max_by_key(|n| axes_of(n).len()) {
            out = set_field(&out, &carrier.id, "payload_kg", Some(&load.to_string()))?;
        }
    }
    let gone: Vec<&Node> = all.iter().filter(|n| gone.contains(&n.id)).collect();
    forget(&out, &gone)
}

/// `text` with the node `id` called `new`, in every node that names it, in a motor's own tables and in the
/// config's paths of an axis (its limits there already stay).
pub fn rename(text: &str, id: &str, new: &str) -> Result<String> {
    let all = nodes(text)?;
    let node = find(text, id)?;
    let valid = !new.is_empty() && new.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-');
    if !valid || all.iter().any(|n| n.id == new) {
        return Err(("schematic-bad-id", new.to_string()));
    }
    let map = |old: &str| if old == id { new.to_string() } else { old.to_string() };
    let mut out = set_field(text, id, "id", Some(&Value::from(new).to_string()))?;
    for n in nodes(&out)? {
        for (name, value) in renamed(n.list, &n.values, &map) {
            out = set_field(&out, &n.id, name, Some(&value.to_string()))?;
        }
    }
    if node.list == "axis" {
        let limits = |name: &str| blocks(&out).into_iter().find(|b| b.name == format!("axis.{name}"));
        if let (Some(old), Some(_)) = (limits(id), limits(new)) {
            out.replace_range(old.start..old.end, "");
        }
        for (old, new) in [
            (format!("axis.{id}]"), format!("axis.{new}]")),
            (format!("axis.{id}."), format!("axis.{new}.")),
            (format!("force_{id}_n"), format!("force_{new}_n")),
        ] {
            out = out.replace(&old, &new);
        }
    }
    if node.list == "motor" {
        for b in blocks(&out).into_iter().rev() {
            if PER_MOTOR_TABLES.iter().any(|t| b.name == format!("{t}.{id}")) {
                let table = b.name.trim_end_matches(id);
                let header = out[b.top..b.end].replacen(&format!("[{}]", b.name), &format!("[{table}{new}]"), 1);
                out.replace_range(b.top..b.end, &header);
            }
        }
    }
    Ok(out)
}

/// The paths of the config a node's values name.
fn paths_of(n: &Node) -> Vec<String> {
    let mut out = Vec::new();
    for f in fields(n.list) {
        match (f.kind, n.values.get(f.name)) {
            (Kind::Number | Kind::Table, Some(Value::String(path))) => out.push(path.clone()),
            (Kind::Point, Some(Value::Array(three))) => {
                out.extend(three.iter().filter_map(Value::as_str).map(String::from));
            }
            _ => {}
        }
    }
    out
}

/// `text` without the values only the nodes `gone` read (a file with a key nothing reads is refused), and without their
/// bands and laws of size. The payload stays: it is the task's.
fn forget(text: &str, gone: &[&Node]) -> Result<String> {
    let left: Vec<String> = nodes(text)?.iter().flat_map(paths_of).collect();
    let mut paths: Vec<String> = gone.iter().flat_map(|n| paths_of(n)).collect();
    paths.retain(|p| !left.contains(p) && p != "mass.payload_kg");
    let known = |v: Option<&Value>| {
        v.and_then(Value::as_str).is_some_and(|key| {
            paths.iter().any(|p| p == key || key.rsplit_once('.').is_some_and(|(table, _)| table == p))
        })
    };
    let mut out = text.to_string();
    for b in blocks(text).into_iter().rev() {
        if paths.contains(&b.name) {
            out.replace_range(b.start..b.end, "");
        } else if b.name.starts_with("design.") && b.listed {
            let table: Table = text[b.top..b.end].parse().map_err(|_| ("schematic-unreadable", b.name.clone()))?;
            let law = b.name.split('.').try_fold(&Value::Table(table), |v, k| v.get(k)).and_then(|l| l.get(0)).cloned();
            let Some(law) = law else { continue };
            if known(law.get("key")) || known(law.get("times")) {
                out.replace_range(b.start..b.end, "");
            } else if let Some(scales) = law.get("scales").and_then(Value::as_array) {
                let keep: Vec<Value> = scales.iter().filter(|s| !known(s.get("key"))).cloned().collect();
                if keep.len() < scales.len() {
                    let keep = Value::Array(keep).to_string();
                    out = with_key(&out, b.top, b.end, &b.name, "scales", Some(&keep))?;
                }
            }
        }
    }
    for path in paths {
        if let Some((table, key)) = path.rsplit_once('.') {
            out = set_key(&out, table, key, None)?;
        }
        // A band is a line of [bounds] with the whole path as its key.
        if let Some(b) = blocks(&out).into_iter().find(|b| b.name == "bounds") {
            let kept = |line: &&str| line.split('=').next().unwrap_or_default().trim() != path;
            let lines: String = out[b.top..b.end].split_inclusive('\n').filter(kept).collect();
            out.replace_range(b.top..b.end, &lines);
        }
    }
    Ok(out)
}

/// The fields of a node whose names of other nodes `map` changes, with their new values.
fn renamed(list: &str, values: &Table, map: &dyn Fn(&str) -> String) -> Vec<(&'static str, Value)> {
    let mut out = Vec::new();
    for f in fields(list) {
        let Some(value) = values.get(f.name) else { continue };
        let of = |v: &Value| v.as_str().map_or_else(|| v.clone(), |id| map(id).into());
        let new = match (f.kind, value) {
            (Kind::Ref(_), v) => of(v),
            (Kind::Refs(_) | Kind::Route(_), Value::Array(ids)) => Value::Array(ids.iter().map(of).collect()),
            (Kind::Coefficients(_), Value::Table(t)) => {
                Value::Table(t.iter().map(|(k, v)| (map(k), v.clone())).collect())
            }
            _ => continue,
        };
        if new != *value {
            out.push((f.name, new));
        }
    }
    out
}

/// What a half-built machine still lacks, in words an editor shows beside the parser's first error: an axis nothing
/// drives or that moves nothing, a motor without a gearbox, a gearbox that turns nothing, a name no node has.
pub fn lacks(all: &[Node]) -> Vec<(String, Reason)> {
    let names = |list: &[&str], id: &str| {
        all.iter().any(|n| list.contains(&n.list) && n.names().iter().any(|(_, named)| named == id))
    };
    const DRIVES: [&str; 7] = ["section", "screw", "rack", "linear_motor", "rotary", "linkage", "scissor"];
    let mut out = Vec::new();
    for n in all {
        let mut lack = |key: &'static str| out.push((n.id.clone(), (key, n.id.clone())));
        match n.list {
            "axis" if !names(&DRIVES, &n.id) => lack("schematic-axis-undriven"),
            "axis" if !names(&["body", "linkage", "scissor"], &n.id) => lack("schematic-axis-empty"),
            "motor" if !names(&["gearbox", "linear_motor"], &n.id) => lack("schematic-motor-loose"),
            "gearbox" if !names(&["pulley", "screw", "rack", "rotary", "linkage", "scissor"], &n.id) => {
                lack("schematic-gearbox-loose")
            }
            _ => {}
        }
        for (field, id) in n.names() {
            if !all.iter().any(|o| o.id == id) {
                out.push((n.id.clone(), ("schematic-unknown-id", format!("{field}: {id}"))));
            }
        }
    }
    out
}

/// The node a parser's error is about: `machine.body[carriage].mass_kg`, or `machine.body[#2]`.
pub fn node_of(all: &[Node], detail: &str) -> Option<String> {
    let (list, rest) = detail.strip_prefix("machine.")?.split_once('[')?;
    let name = rest.split(']').next()?;
    let mut of = all.iter().filter(|n| n.list == list);
    let node = match name.strip_prefix('#') {
        Some(n) => of.nth(n.parse::<usize>().ok()?.checked_sub(1)?),
        None => of.find(|n| n.id == name),
    };
    node.map(|n| n.id.clone())
}

/// The boxes of a file's nodes: their own `pos`, and for those without one a place under the others, a column per list.
pub fn places(all: &[Node]) -> Vec<[f32; 2]> {
    const STEP: [f32; 2] = [170.0, 64.0];
    let lowest = all.iter().filter_map(Node::pos).map(|p| p[1]).fold(f32::NEG_INFINITY, f32::max);
    let top = if lowest.is_finite() { lowest + 2.0 * STEP[1] } else { 0.0 };
    let mut columns: Vec<(&str, usize)> = Vec::new();
    all.iter()
        .map(|n| {
            n.pos().unwrap_or_else(|| {
                let column = columns.iter().position(|(l, _)| *l == n.list).unwrap_or_else(|| {
                    columns.push((n.list, 0));
                    columns.len() - 1
                });
                columns[column].1 += 1;
                [column as f32 * STEP[0], top + (columns[column].1 - 1) as f32 * STEP[1]]
            })
        })
        .collect()
}

/// The way a straight axis of a file goes, as its 3D view has it: up, along x (the first level one) or along y; `None` for
/// one that turns or leans.
fn direction(all: &[Node], config: &Table, id: &str) -> Option<usize> {
    let mut axes = all.iter().filter(|n| n.list == "axis");
    let place = axes.clone().position(|n| n.id == id)?;
    let axis = axes.nth(place)?;
    if axis.values.contains_key("stroke_rad") {
        return None;
    }
    let incline = axis.values.get("incline_deg").map(|v| resolved(config, v));
    match incline.and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64))).unwrap_or(0.0) {
        0.0 => Some(if place == 0 { 0 } else { 1 }),
        90.0 => Some(2),
        _ => None,
    }
}

/// The nodes that make up an axis: itself, what drives it back to its motors, its belt's idlers and spans, its guide and
/// the body it moves on top of the axes that carry it. Refused where a belt also moves another axis (a CoreXY's).
pub fn members(all: &[Node], axis: &str) -> Result<Vec<String>> {
    let names = |n: &Node, field: &str, id: &str| n.names().iter().any(|(f, named)| *f == field && named == id);
    let mut out = vec![axis.to_string()];
    let coupled = |n: &Node| n.names().iter().filter(|(f, _)| *f == "axes").count() > 1;
    for n in all {
        let own = match n.list {
            "section" => {
                if names(n, "axes", axis) && coupled(n) {
                    return Err(("schematic-coupled", axis.to_string()));
                }
                names(n, "axes", axis)
            }
            "screw" | "rack" | "linear_motor" | "rotary" | "guide" => names(n, "axis", axis),
            "idler" => names(n, "speed", axis),
            "body" => n.names().iter().rfind(|(f, _)| *f == "axes").is_some_and(|(_, last)| last == axis),
            "linkage" | "scissor" | "joint" => return Err(("schematic-coupled", axis.to_string())),
            _ => false,
        };
        if own {
            out.push(n.id.clone());
        }
    }
    // Back from the drive to the motor, and the spans of its belt.
    loop {
        let more: Vec<String> = all
            .iter()
            .filter(|n| !out.contains(&n.id))
            .filter(|n| match n.list {
                "pulley" | "gearbox" | "motor" => all
                    .iter()
                    .filter(|o| {
                        out.contains(&o.id)
                            && ["section", "pulley", "gearbox", "screw", "rack", "linear_motor", "rotary"]
                                .contains(&o.list)
                    })
                    .any(|o| o.names().iter().any(|(_, id)| *id == n.id)),
                "span" => n.names().iter().any(|(f, id)| *f == "section" && out.contains(id)),
                "worm" => n.names().iter().any(|(_, id)| out.contains(id)),
                _ => false,
            })
            .map(|n| n.id.clone())
            .collect();
        if more.is_empty() {
            return Ok(out);
        }
        out.extend(more);
    }
}

/// An axis with everything that makes it one (`members`), as a file of its own: the nodes, every value they name, the
/// axis's limits and its motors' data, for `insert` to put into another machine.
pub fn assembly(text: &str, axis: &str) -> Result<String> {
    let (all, config) = (nodes(text)?, parse(text)?);
    let own = members(&all, axis)?;
    let mut out = Table::new();
    let mut head = Table::new();
    head.insert("axis".into(), axis.into());
    if let Some(k) = direction(&all, &config, axis) {
        head.insert("direction".into(), ["x", "y", "z"][k].into());
    }
    out.insert("assembly".into(), Value::Table(head));
    let keep = |out: &mut Table, path: &str| {
        if let Some(value) = at(&config, path) {
            put(out, path, value.clone());
        }
        // Its band goes with it, as `remove` takes both.
        let band = format!("bounds.{path}");
        if let Some(value) = at(&config, &band).filter(|v| v.is_array()) {
            put(out, &band, value.clone());
        }
    };
    keep(&mut out, &format!("axis.{axis}"));
    let mut lists: BTreeMap<&str, Vec<Value>> = BTreeMap::new();
    for n in all.iter().filter(|n| own.contains(&n.id)) {
        let mut values = Table::new();
        for f in fields(n.list) {
            let Some(value) = n.values.get(f.name) else { continue };
            let new = match (f.kind, value) {
                (Kind::Number, Value::String(path)) => {
                    keep(&mut out, path);
                    value.clone()
                }
                (Kind::Point, Value::Array(three)) => {
                    three.iter().filter_map(Value::as_str).for_each(|path| keep(&mut out, path));
                    value.clone()
                }
                (Kind::Table, Value::String(path)) => {
                    keep(&mut out, path);
                    value.clone()
                }
                (Kind::Ref(target), Value::String(id)) if !own.contains(id) => {
                    if target != "body" {
                        continue;
                    }
                    CARRIER.into()
                }
                (Kind::Refs(_) | Kind::Route(_), Value::Array(ids)) => {
                    let mine = |v: &&Value| v.as_str().is_some_and(|id| own.iter().any(|o| o == id));
                    Value::Array(ids.iter().filter(mine).cloned().collect())
                }
                (Kind::Coefficients(_), Value::Table(of)) => {
                    let mine = of.iter().filter(|(id, _)| own.contains(id));
                    let mine: Table = mine.map(|(k, v)| (k.clone(), v.clone())).collect();
                    if mine.is_empty() && !f.required {
                        continue;
                    }
                    Value::Table(mine)
                }
                _ => value.clone(),
            };
            values.insert(f.name.into(), new);
        }
        if n.list == "motor" {
            for table in PER_MOTOR_TABLES {
                let shared = config.get(table).and_then(Value::as_table).into_iter().flatten();
                let mut all: Table =
                    shared.filter(|(_, v)| !v.is_table()).map(|(k, v)| (k.clone(), v.clone())).collect();
                let mine = at(&config, &format!("{table}.{}", n.id)).and_then(Value::as_table).cloned();
                all.extend(mine.unwrap_or_default());
                if !all.is_empty() {
                    put(&mut out, &format!("{table}.{}", n.id), Value::Table(all));
                }
            }
        }
        lists.entry(n.list).or_default().push(Value::Table(values));
    }
    // The laws of size its stroke has.
    let stroke = all.iter().find(|n| n.id == axis).and_then(|n| n.values.get("stroke_m")?.as_str().map(String::from));
    let laws = at(&config, "design.dimension").and_then(Value::as_array).into_iter().flatten();
    let laws: Vec<Value> =
        laws.filter(|d| d.get("key").and_then(Value::as_str) == stroke.as_deref()).cloned().collect();
    if stroke.is_some() && !laws.is_empty() {
        put(&mut out, "design.dimension", Value::Array(laws));
    }
    // What of it a design weighs.
    let paths: Vec<String> = all.iter().filter(|n| own.contains(&n.id)).flat_map(paths_of).collect();
    let weights = at(&config, "design.weight").and_then(Value::as_array).into_iter().flatten();
    let mine = |w: &&Value| w.get("key").and_then(Value::as_str).is_some_and(|key| paths.iter().any(|p| p == key));
    let weights: Vec<Value> = weights.filter(mine).cloned().collect();
    if !weights.is_empty() {
        put(&mut out, "design.weight", Value::Array(weights));
    }
    for (list, nodes) in lists {
        put(&mut out, &format!("machine.{list}"), Value::Array(nodes));
    }
    toml::to_string(&out).map_err(|e| ("schematic-unreadable", e.to_string()))
}

/// Whether a node's value names the path `p`.
fn reads(value: &Value, p: &str) -> bool {
    match value {
        Value::String(s) => s == p,
        Value::Array(list) => list.iter().any(|v| reads(v, p)),
        _ => false,
    }
}

fn put(into: &mut Table, path: &str, value: Value) {
    match path.split_once('.') {
        None => {
            into.insert(path.into(), value);
        }
        Some((first, rest)) => {
            let next = into.entry(first).or_insert_with(|| Value::Table(Table::new()));
            if let Some(next) = next.as_table_mut() {
                put(next, rest, value);
            }
        }
    }
}

/// `name` with the axis `from` in it called `to`: "friction_y" and "y_carriage" after another axis; "my" and "y1" too.
fn after_axis(name: &str, from: &str, to: &str) -> String {
    let mut parts: Vec<String> = name.split('_').map(String::from).collect();
    for part in &mut parts {
        let number = part.strip_prefix(from).filter(|n| n.chars().all(|c| c.is_ascii_digit()));
        if let Some(n) = number {
            *part = format!("{to}{n}");
        }
    }
    let out = parts.join("_");
    match name.strip_prefix('m').filter(|rest| *rest == from) {
        Some(_) => format!("m{to}"),
        None => out,
    }
}

/// `text` with the axis of an `assembly` on the body `carrier` (on the frame where `None`), standing up or level: its nodes
/// and values under free names, the body it moves carried by the carrier's axes too, the guides below carrying it, the
/// payload handed on to it, its belt's runs moving with what carries them, and every pose with its middle. Gives the
/// text and the new axis's id.
pub fn insert(text: &str, assembly: &str, carrier: Option<&str>, upright: bool) -> Result<(String, String)> {
    let (all, config, part) = (nodes(text)?, parse(text)?, parse(assembly)?);
    let word = |key: &str| at(&part, key).and_then(Value::as_str).map(str::to_string);
    let from = word("assembly.axis").ok_or(("schematic-no-assembly", String::new()))?;
    let was = word("assembly.direction").and_then(|d| ["x", "y", "z"].iter().position(|n| *n == d));
    let existing: Vec<&Node> = all.iter().filter(|n| n.list == "axis").collect();
    if existing.iter().any(|a| direction(&all, &config, &a.id).is_none() && !a.values.contains_key("stroke_rad"))
        || all.iter().any(|n| ["linkage", "scissor", "joint"].contains(&n.list))
    {
        return Err(("schematic-coupled", from));
    }
    let now = was.map(|_| if upright { 2 } else { usize::from(!existing.is_empty()) });
    if now.is_some() && existing.iter().any(|a| direction(&all, &config, &a.id) == now) {
        return Err(("schematic-direction-taken", ["x", "y", "z"][now.unwrap_or(0)].into()));
    }
    let carrying: Vec<String> = match carrier {
        None => Vec::new(),
        Some(id) => {
            let body =
                all.iter().find(|n| n.list == "body" && n.id == id).ok_or(("schematic-no-node", id.to_string()))?;
            body.names().into_iter().filter(|(f, _)| *f == "axes").map(|(_, axis)| axis).collect()
        }
    };
    let mut taken: Vec<String> = all.iter().map(|n| n.id.clone()).collect();
    let wanted: &[&str] = match now {
        Some(k) => &["x", "y", "z"][k..=k],
        None => &["c", "a", "b"],
    };
    let axis = wanted
        .iter()
        .find(|a| !taken.iter().any(|t| t == *a))
        .map_or_else(|| free(&taken, wanted[0]), |a| a.to_string());
    taken.push(axis.clone());

    // New names: ids, value tables and paths.
    let mut ids: BTreeMap<String, String> = BTreeMap::from([(from.clone(), axis.clone())]);
    let lists = part.get("machine").and_then(Value::as_table).cloned().unwrap_or_default();
    let mut inserted: Vec<(&'static str, Table)> = Vec::new();
    for (list, ..) in NODES {
        for node in lists.get(*list).and_then(Value::as_array).into_iter().flatten().filter_map(Value::as_table) {
            let id = node.get("id").and_then(Value::as_str).unwrap_or_default().to_string();
            if *list != "axis" {
                let new = free(&taken, &after_axis(&id, &from, &axis));
                taken.push(new.clone());
                ids.insert(id, new);
            }
            inserted.push((list, node.clone()));
        }
    }
    let mut out = text.to_string();
    let mut paths: BTreeMap<String, String> = BTreeMap::new();
    let mut place = |out: &mut String, path: &str| -> Result<String> {
        if let Some(new) = paths.get(path) {
            return Ok(new.clone());
        }
        let value = at(&part, path).cloned().ok_or(("error-config-missing", path.to_string()))?;
        // What a node already has under that name: a value no node reads any more gives way.
        let read = |p: &str| all.iter().any(|n| n.values.values().any(|v| reads(v, p)));
        let have = |p: &str| at(&config, p).filter(|v| read(p) || **v == value).cloned();
        // Equal shared data (a pulley's inertia, a friction table) stays one; a mass and a stroke are each axis's own.
        let own = path.starts_with("mass.") || path.contains("stroke");
        let renamed: Vec<String> = path.split('.').map(|p| after_axis(p, &from, &axis)).collect();
        let first = renamed.join(".");
        let taken = |paths: &BTreeMap<String, String>, p: &str| paths.values().any(|v| v == p);
        let mut new = first.clone();
        let mut n = 2;
        while taken(&paths, &new) || have(&new).is_some_and(|v| (own && read(&new)) || v != value) {
            new = match first.rsplit_once('_') {
                Some((name, unit)) if !value.is_table() => format!("{name}_{n}_{unit}"),
                _ => format!("{first}_{n}"),
            };
            n += 1;
        }
        if have(&new).is_none() {
            *out = match value.as_table() {
                Some(table) => copy_table(out, Some(table), &new)?,
                None => set_path(out, &new, &value.to_string())?,
            };
            if let Some(band) = at(&part, &format!("bounds.{path}")) {
                *out = set_key(out, "bounds", &new, Some(&band.to_string()))?;
            }
        }
        paths.insert(path.to_string(), new.clone());
        Ok(new)
    };

    let limits = at(&part, &format!("axis.{from}")).and_then(Value::as_table);
    out = copy_table(&out, limits, &format!("axis.{axis}"))?;
    let map = |id: &str| ids.get(id).cloned().unwrap_or_else(|| id.to_string());
    let has_runs = |n: &Node| {
        n.list == "span" && ["velocity_x", "velocity_y", "velocity_z"].iter().any(|v| n.values.contains_key(*v))
    };
    let (runs, belts) = (all.iter().any(has_runs), all.iter().any(|n| n.list == "section"));
    let part_runs = inserted.iter().any(|(list, v)| *list == "span" && v.keys().any(|k| k.starts_with("velocity_")));
    // Runs are summed for the whole belt or not at all: worked out where the machine has them and the assembly not.
    if runs && !part_runs {
        inserted.retain(|(list, _)| *list != "span");
        let near = |sections: &[(&'static str, Table)], pulley: &str| {
            sections
                .iter()
                .find(|(_, s)| s["axes"][&from].as_integer() == Some(1) && s["pulleys"].get(pulley).is_some())
                .cloned()
        };
        let sections: Vec<_> = inserted.iter().filter(|(list, _)| *list == "section").cloned().collect();
        for (_, s) in &sections {
            let name = s["id"].as_str().unwrap_or_default();
            let number = |v: &Value| resolved(&part, v).as_float().unwrap_or_default();
            let length = number(&s["length_m"]);
            let mut span = |k: usize, length: f64, gains: i64, sign: i64| {
                let id = free(&taken, &format!("{}_{k}", map(name)));
                taken.push(id.clone());
                let mut v = Table::new();
                v.insert("id".into(), id.into());
                v.insert("section".into(), name.into());
                v.insert("length_m".into(), length.into());
                let with = |c: i64| Value::Table(Table::from_iter([(from.clone(), Value::Integer(c))]));
                if gains != 0 {
                    v.insert("axes".into(), with(gains));
                }
                v.insert(format!("velocity_{}", ["x", "y", "z"][was.unwrap_or(0)]), with(sign));
                inserted.push(("span", v));
            };
            if s["axes"][&from].as_integer() == Some(1) {
                span(1, length, 1, 1);
            } else {
                // From the motor to the far idler, as long as the two runs with the carriage together, and back.
                let pulley = s["pulleys"].as_table().and_then(|t| t.keys().next().cloned()).unwrap_or_default();
                let near = near(&sections, &pulley).map_or(0.0, |(_, n)| number(&n["length_m"]));
                let far = 0.5 * (length + near);
                span(1, far, 0, -1);
                span(2, length - far, -1, 1);
            }
        }
    } else if !runs && belts {
        inserted.retain(|(list, _)| *list != "span");
    }

    let body_of = |all: &[Node], id: &str| all.iter().find(|n| n.id == id).cloned();
    let lower = carrier.and_then(|c| body_of(&all, c)).and_then(|n| n.values.get("payload_kg").cloned());
    let loaded = all.iter().any(|n| n.list == "body" && n.values.contains_key("payload_kg"));
    let swap = |three: &mut Vec<Value>| {
        if let (Some(a), Some(b)) = (was, now)
            && three.len() == 3
        {
            three.swap(a, b);
        }
    };
    let shift = {
        let lowest = |of: &mut dyn Iterator<Item = [f32; 2]>, f: fn(f32, f32) -> f32, start| {
            of.fold(start, |low, p| f(low, p[1]))
        };
        let own = lowest(&mut all.iter().filter_map(Node::pos), f32::max, f32::NEG_INFINITY);
        let pos =
            |v: &Table| Node { list: "axis", id: String::new(), values: v.clone(), start: 0, top: 0, end: 0 }.pos();
        let new = lowest(&mut inserted.iter().filter_map(|(_, v)| pos(v)), f32::min, f32::INFINITY);
        if own.is_finite() && new.is_finite() { own - new + 160.0 } else { 0.0 }
    };
    for (list, values) in inserted {
        let mut v = values.clone();
        for f in fields(list) {
            // Which payload it carries is settled below.
            let Some(value) = v.get_mut(f.name).filter(|_| f.name != "payload_kg") else { continue };
            match (f.kind, &mut *value) {
                (Kind::Number | Kind::Table, Value::String(path)) => *path = place(&mut out, path)?,
                (Kind::Point, Value::Array(three)) => {
                    for p in three.iter_mut() {
                        if let Value::String(path) = p {
                            *path = place(&mut out, path)?;
                        }
                    }
                    swap(three);
                }
                (Kind::Position, Value::Array(at)) => {
                    if let Some(y) = at.get(1).and_then(|y| y.as_integer()) {
                        at[1] = Value::Integer(y + shift as i64);
                    }
                }
                _ => {}
            }
        }
        v.extend(renamed(list, &values, &map).into_iter().map(|(k, new)| (k.to_string(), new)));
        let id = map(values.get("id").and_then(Value::as_str).unwrap_or_default());
        v.insert("id".into(), id.clone().into());
        match list {
            "axis" => {
                v.remove("key");
                v.remove("incline_deg");
                match (now, values.get("incline_deg")) {
                    (Some(2), _) => drop(v.insert("incline_deg".into(), Value::Integer(90))),
                    (None, Some(tilt)) => drop(v.insert("incline_deg".into(), tilt.clone())),
                    _ => {}
                }
            }
            "body" => {
                let axes = carrying.iter().chain([&axis]).map(|a| Value::from(a.clone()));
                v.insert("axes".into(), Value::Array(axes.collect()));
                v.remove("payload_kg");
                let own = values.get("payload_kg").and_then(Value::as_str).filter(|_| !loaded);
                let load = match (&lower, own) {
                    (Some(load), _) => Some(load.clone()),
                    (None, Some(path)) => Some(place(&mut out, path)?.into()),
                    _ => None,
                };
                v.extend(load.map(|load| ("payload_kg".to_string(), load)));
            }
            "pulley" | "idler" => {
                v.remove("body");
                if let Some(c) = carrier.filter(|_| v.contains_key("at_m")) {
                    v.insert("body".into(), c.into());
                }
            }
            "section" => {
                v.remove("plane");
                if now == Some(1) {
                    v.insert("plane".into(), "x-y".into());
                }
            }
            "guide" => {
                v.remove("carries");
                let bodies = ids.iter().filter(|(old, _)| {
                    lists
                        .get("body")
                        .and_then(Value::as_array)
                        .into_iter()
                        .flatten()
                        .any(|b| b["id"].as_str() == Some(old))
                });
                let bodies: Vec<Value> = bodies.map(|(_, new)| new.clone().into()).collect();
                if now != Some(2) && was.is_some() {
                    v.insert("carries".into(), Value::Array(bodies));
                }
            }
            "span" => {
                for name in ["velocity_x", "velocity_y", "velocity_z"] {
                    v.remove(name);
                }
                let mut speeds: [Table; 3] = Default::default();
                let own = was.and_then(|k| values.get(["velocity_x", "velocity_y", "velocity_z"][k])?.get(&from));
                if let (Some(k), Some(c)) = (now, own) {
                    speeds[k].insert(axis.clone(), c.clone());
                    for a in &carrying {
                        if let Some(d) = direction(&all, &config, a) {
                            speeds[d].insert(a.clone(), Value::Integer(1));
                        }
                    }
                }
                for (name, speed) in ["velocity_x", "velocity_y", "velocity_z"].into_iter().zip(speeds) {
                    if !speed.is_empty() {
                        v.insert(name.into(), Value::Table(speed));
                    }
                }
            }
            "motor" => {
                v.remove("key");
                let old = values.get("id").and_then(Value::as_str).unwrap_or_default();
                for table in PER_MOTOR_TABLES {
                    let theirs = at(&part, &format!("{table}.{old}")).and_then(Value::as_table);
                    for (key, value) in theirs.into_iter().flatten() {
                        // Only what this machine's shared table has, and has otherwise.
                        if at(&config, &format!("{table}.{key}")).is_some_and(|shared| shared != value) {
                            out = set_key(&out, &format!("{table}.{id}"), key, Some(&value.to_string()))?;
                        }
                    }
                }
            }
            _ => {}
        }
        out = add_block(&out, list, &v)?;
        if list == "body" {
            if let (Some(c), true) = (carrier, lower.is_some()) {
                out = set_field(&out, c, "payload_kg", None)?;
            }
            // Every level guide under the carrier carries the new body too.
            for guide in all.iter().filter(|n| n.list == "guide" && n.values.contains_key("carries")) {
                let on = guide.names().iter().any(|(f, a)| *f == "axis" && carrying.contains(a));
                if on && let Some(Value::Array(mut bodies)) = guide.values.get("carries").cloned() {
                    bodies.push(id.clone().into());
                    out = set_field(&out, &guide.id, "carries", Some(&Value::Array(bodies).to_string()))?;
                }
            }
        }
    }
    // The laws of its stroke and what a design weighs of it, under the new names.
    let known = |v: &Value| {
        let path = v.as_str()?;
        let (table, key) = path.rsplit_once('.')?;
        paths.get(path).cloned().or_else(|| Some(format!("{}.{key}", paths.get(table)?)))
    };
    for list in ["dimension", "weight"] {
        for law in at(&part, &format!("design.{list}")).and_then(Value::as_array).into_iter().flatten() {
            let Some(mut law) = law.as_table().cloned() else { continue };
            let Some(key) = law.get("key").and_then(known) else { continue };
            law.insert("key".into(), key.into());
            if let Some(scales) = law.get_mut("scales").and_then(Value::as_array_mut) {
                scales.retain(|s| s.get("key").and_then(known).is_some());
                for s in scales.iter_mut().filter_map(Value::as_table_mut) {
                    let key = s.get("key").and_then(known).unwrap_or_default();
                    s.insert("key".into(), key.into());
                }
            }
            let nl = newline(&out);
            let lines: String = law.iter().map(|(k, v)| format!("{k} = {v}{nl}")).collect();
            let gap = if out.ends_with('\n') { "" } else { nl };
            out = format!("{out}{gap}{nl}[[design.{list}]]{nl}{lines}");
        }
    }
    // Half its stroke in every pose.
    let stroke = find(&out, &axis)?.values.iter().find(|(k, _)| k.starts_with("stroke_")).map(|(_, v)| v.clone());
    let stroke = stroke.map(|v| resolved(&parse(&out).unwrap_or_default(), &v)).and_then(|v| v.as_float());
    Ok((widen_poses(&out, 0.5 * stroke.unwrap_or(0.0))?, axis))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_components::analysis::{CycleLoad, analyse_cycle};

    fn files() -> Vec<(String, String)> {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines");
        let paths = std::fs::read_dir(dir).unwrap().map(|f| f.unwrap().path());
        paths
            .filter(|p| p.extension().is_some_and(|e| e == "toml"))
            .map(|p| (p.file_stem().unwrap().to_string_lossy().into(), std::fs::read_to_string(&p).unwrap()))
            .collect()
    }

    fn file(name: &str) -> String {
        files().into_iter().find(|(n, _)| n == name).unwrap().1
    }

    fn run(text: &str) -> CycleLoad {
        let entry = sim_machines::load_text(text, "drawn").unwrap_or_else(|e| panic!("{e:?}\n{text}"));
        let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
        analyse_cycle(&mut sim_components::Sim::new(entry, &cfg).unwrap()).unwrap()
    }

    /// Every machine file is read whole; writing each of its values again as they are gives the same bytes, and so does
    /// changing one and changing it back.
    #[test]
    fn every_file_opens_and_stays_byte_for_byte() {
        let all = files();
        assert_eq!(all.len(), 22);
        for (name, text) in all {
            assert_eq!(tidy(&text).unwrap(), text, "{name}");
            let nodes = nodes(&text).unwrap();
            assert!(lacks(&nodes).is_empty(), "{name}: {:?}", lacks(&nodes));
            for n in &nodes {
                let block = &text[n.top..n.end];
                for f in n.values.keys() {
                    let at = block.lines().find(|l| l.split('=').next().is_some_and(|k| k.trim() == f)).unwrap();
                    let value = at.split_once('=').unwrap().1.trim();
                    if !value.contains('#') && value.parse::<Value>().is_ok() {
                        assert_eq!(set_field(&text, &n.id, f, Some(value)).unwrap(), text, "{name} {} {f}", n.id);
                    }
                }
                let marked = set_field(&text, &n.id, "key", Some("\"k\"")).unwrap();
                if !n.values.contains_key("key") && fields(n.list).iter().any(|f| f.name == "key") {
                    assert_eq!(marked.len(), text.len() + "key = \"k\"".len() + newline(&text).len(), "{name}");
                    assert_eq!(set_field(&marked, &n.id, "key", None).unwrap(), text, "{name} {}", n.id);
                }
            }
        }
    }

    /// A whole gantry drawn again, node by node with the editor's own changes, from its file without a node: the same
    /// netlist, value by value, and so the same machine.
    #[test]
    fn a_gantry_drawn_node_by_node_is_the_one_of_the_file() {
        let text = crate::model::FAMILIES[1].template().to_string();
        let whole = nodes(&text).unwrap();
        let mut drawn = text.clone();
        for n in whole.iter().rev() {
            drawn.replace_range(n.start..n.end, "");
        }
        assert!(nodes(&drawn).unwrap().is_empty());
        for n in &whole {
            let (next, id) = add(&drawn, n.list, &[&text]).unwrap();
            // An axis brought a coordinate of every pose along: here the poses are the file's already.
            drawn = if n.list == "axis" { poses(&next, |pose| drop(pose.pop())).unwrap() } else { next };
            if id != n.id {
                drawn = rename(&drawn, &id, &n.id).unwrap();
            }
            for f in fields(n.list).iter().filter(|f| f.name != "id") {
                let value = n.values.get(f.name).map(|v| v.to_string());
                drawn = set_field(&drawn, &n.id, f.name, value.as_deref()).unwrap();
            }
        }
        let (was, is) = (parse(&text).unwrap(), parse(&drawn).unwrap());
        for (list, nodes) in was["machine"].as_table().unwrap() {
            assert_eq!(is["machine"].get(list), Some(nodes), "{list}");
        }
        let (was, is) = (sim_machines::load_text(&text, "file"), sim_machines::load_text(&drawn, "drawn"));
        let motors = |entry: &sim_core::MachineEntry| (entry.build)(&entry.config()).unwrap().motors().len();
        assert_eq!(motors(was.unwrap()), motors(is.unwrap()));
    }

    /// An axis taken off a machine and one put on: the belt axis with the portal's Y and the screw portal's Z is a portal
    /// that runs its cycle; Z hangs on its brake or motor with (2.5 + 2) g; each belt's runs are summed or none is. Without
    /// the two again it is the belt axis, its cycle as it was.
    #[test]
    fn axes_from_other_machines_make_a_portal() {
        let axis = crate::model::FAMILIES[0].template().to_string();
        let y = assembly(&file("xyz-portal"), "y").unwrap();
        let (two, id) = insert(&axis, &y, Some("carriage"), false).unwrap();
        assert_eq!(id, "y");
        let all = nodes(&two).unwrap();
        assert!(lacks(&all).is_empty(), "{:?}", lacks(&all));
        let body = all.iter().find(|n| n.list == "body" && n.id != "carriage").unwrap().id.clone();
        let z = assembly(&file("screw-portal"), "z").unwrap();
        let (three, id) = insert(&two, &z, Some(&body), true).unwrap();
        assert_eq!(id, "z");
        let all = nodes(&three).unwrap();
        assert!(lacks(&all).is_empty(), "{:?}", lacks(&all));
        let load = run(&three);
        assert!(!load.tripped);
        let config = parse(&three).unwrap();
        let slide = all.iter().rfind(|n| n.list == "body").unwrap();
        let mass = |f: &str| resolved(&config, &slide.values[f]).as_float().unwrap();
        assert_eq!((mass("mass_kg"), mass("payload_kg")), (2.5, 2.0), "the slide with the belt axis's payload");
        assert!(all.iter().filter(|n| n.values.contains_key("payload_kg")).count() == 1);
        let guide = all.iter().find(|n| n.list == "guide" && n.values["axis"].as_str() == Some("x")).unwrap();
        assert_eq!(guide.values["carries"].as_array().map(Vec::len), Some(3), "{:?}", guide.values);
        // A second upright axis has no place.
        assert_eq!(insert(&three, &z, None, true).unwrap_err().0, "schematic-direction-taken");

        let gone: Vec<String> = ["z", "y"].iter().flat_map(|a| members(&all, a).unwrap()).collect();
        let back = remove(&three, &gone).unwrap();
        assert_eq!(nodes(&back).unwrap().len(), nodes(&axis).unwrap().len());
        assert_eq!(parse(&back).unwrap()["machine"], parse(&axis).unwrap()["machine"]);
        sim_machines::load_text(&back, "back").unwrap_or_else(|e| panic!("{e:?}"));
    }

    /// A file's config with its nodes and laws in the order of their names.
    fn sorted(text: &str) -> Table {
        let mut config = parse(text).unwrap();
        for table in ["machine", "design"] {
            for (_, list) in config[table].as_table_mut().unwrap().iter_mut() {
                if let Some(list) = list.as_array_mut() {
                    list.sort_by_key(|n| n.get("id").or(n.get("key")).unwrap_or(n).to_string());
                }
            }
        }
        config
    }

    /// A portal's Z taken off and put back: the same config, node by node, with the poses' middle in its place.
    #[test]
    fn an_axis_saved_and_put_back_is_the_machine_again() {
        for name in ["xyz-portal", "screw-portal"] {
            let text = file(name);
            let z = assembly(&text, "z").unwrap();
            let without = remove(&text, &members(&nodes(&text).unwrap(), "z").unwrap()).unwrap();
            sim_machines::load_text(&without, "without").unwrap_or_else(|e| panic!("{name}: {e:?}"));
            let (again, _) = insert(&without, &z, Some("y_carriage"), true).unwrap();
            sim_machines::load_text(&again, "again").unwrap_or_else(|e| panic!("{name}: {e:?}"));
            let level = |text: &str| poses(text, |pose| pose[2] = 0.0.into()).unwrap();
            let (mut was, mut is) = (sorted(&level(&text)), sorted(&level(&again)));
            // The new nodes stand lower on the canvas; the other lists' stays are for the laws' own test.
            for config in [&mut was, &mut is] {
                for (_, list) in config["machine"].as_table_mut().unwrap().iter_mut() {
                    list.as_array_mut()
                        .into_iter()
                        .flatten()
                        .for_each(|n| drop(n.as_table_mut().unwrap().remove("pos")));
                }
            }
            for (key, value) in &was {
                assert_eq!(Some(value), is.get(key), "{name}: {key}");
            }
        }
    }

    /// A new node of every kind goes into the portal, with a free id and its numbers; what is wrong with it is said at it.
    #[test]
    fn what_a_half_built_machine_lacks_is_said_at_its_node() {
        let text = file("xyz-portal");
        let donors: Vec<String> = files().into_iter().map(|(_, t)| t).collect();
        let donors: Vec<&str> = donors.iter().map(String::as_str).collect();
        for list in offered(&nodes(&text).unwrap()) {
            // shortcut: no file in machines/ has these; the editor offers them once one does.
            if ["linear_motor", "worm"].contains(&list) {
                continue;
            }
            let (out, id) = add(&text, list, &donors).unwrap_or_else(|e| panic!("{list}: {e:?}"));
            assert_eq!(nodes(&out).unwrap().len(), nodes(&text).unwrap().len() + 1);
            assert_eq!(find(&out, &id).unwrap().list, list);
        }
        let (out, id) = add(&text, "motor", &donors).unwrap();
        assert_eq!(lacks(&nodes(&out).unwrap()), [(id.clone(), ("schematic-motor-loose", id))]);
        let broken = set_field(&text, "gearbox_x", "motor", Some("\"m9\"")).unwrap();
        let said = lacks(&nodes(&broken).unwrap());
        assert!(said.contains(&("gearbox_x".into(), ("schematic-unknown-id", "motor: m9".into()))), "{said:?}");
        let error = sim_machines::load_text(&broken, "broken").err().unwrap();
        // The parser says it of the motor, which now has no gearbox.
        assert_eq!(node_of(&nodes(&broken).unwrap(), error.detail()), Some("mx".into()));
        // Renamed in every node that names it.
        let renamed = rename(&text, "mx", "left").unwrap();
        assert!(!renamed.contains("\"mx\"") && lacks(&nodes(&renamed).unwrap()).is_empty());
        assert_eq!(rename(&renamed, "left", "mx").unwrap(), text);
        assert_eq!(rename(&text, "mx", "my").unwrap_err().0, "schematic-bad-id");
    }

    /// An arm with a joint more and that joint away again is the arm it was; every arm on the way is a machine. A joint from
    /// its middle stays.
    #[test]
    fn an_arm_grows_and_shrinks_at_its_end() {
        let family = crate::model::FAMILIES.iter().find(|f| f.template().contains("[[machine.joint]]")).unwrap();
        let text = tidy(family.template()).unwrap();
        let (longer, id) = add(&text, "joint", &[]).unwrap();
        let motors = |text: &str| {
            let entry = sim_machines::load_text(text, "x").unwrap_or_else(|e| panic!("{e:?}"));
            (entry.build)(&entry.config()).unwrap().motors().len()
        };
        assert_eq!((motors(&text), motors(&longer)), (4, 5));
        let back = remove(&longer, &[id]).unwrap();
        assert_eq!(parse(&back), parse(&text));
        assert_eq!(remove(&text, &["arm2".into()]).unwrap_err().0, "schematic-last-joint");
        assert_eq!(offered(&nodes(&text).unwrap()), ["joint"]);
    }
}
