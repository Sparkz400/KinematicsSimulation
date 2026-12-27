//! A task in tool space, for comparing kinematics (`search::compare_kinematics`) and for the design search
//! (`crate::synthesis`): what is picked and placed where, how fast, and within which room, whatever machine does it.
//!
//! All positions are in the task's own coordinates (m, z up). `mount` says where the machine stands in them.

use crate::catalog;
use sim_core::{Aabb, Config, ConfigError, Machine, MachineEntry};

/// A pick and the place its part goes to.
pub type Job = ([f64; 3], [f64; 3]);

/// Where the machine stands in the task's coordinates.
#[derive(Debug, Clone, Default, PartialEq)]
pub enum Mount {
    /// The task's origin lies at the machine's own (`Task::origin`, else the middle of its axis ranges).
    #[default]
    Middle,
    /// The zero of the machine's tool coordinates lies here, the machine turned by this about z (rad).
    At([f64; 3], f64),
    /// Anywhere: the design search looks for the best place. As `Middle` for whoever does not search.
    Free,
}

/// Read from a task file (`Task::parse`): the jobs, via points of the ways between pick and place, the lift above both,
/// the dwell of the gripper, the payload, the target cycle time (or rate), what the machine has to keep (accuracy,
/// life, power), the room it is given and the boxes it has to stay out of, assignments made to every machine's config
/// (`set`, e.g. `profile.cycle_timing = ...`); and per machine id an origin of its own, in its tool coordinates (one
/// value per axis).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Task {
    /// The first job, which most tasks have alone; `more` are the ones after it, in the order given.
    pub pick: [f64; 3],
    pub place: [f64; 3],
    pub more: Vec<Job>,
    /// How the part lies at the pick and at the place of each job, turned about z, rad; empty where the task says nothing.
    pub angles: Vec<[f64; 2]>,
    pub via: Vec<[f64; 3]>,
    pub lift_m: f64,
    pub dwell_s: f64,
    pub payload_kg: Option<f64>,
    /// The part's moment of inertia about the tool's axis.
    pub payload_inertia_kgm2: Option<f64>,
    pub cycle_time_s: Option<f64>,
    /// How near the tool has to be to its target when a dwell starts (the check "settling").
    pub accuracy_m: Option<f64>,
    /// How long the parts have to last (the checks "...-life").
    pub life_h: Option<f64>,
    /// The mean power the machine may take from the supply (the check "supply-power").
    pub max_power_w: Option<f64>,
    /// The room the whole machine has to fit into (the check "fits-space").
    pub space: Option<Aabb>,
    /// Boxes the machine has to stay out of, by name (`obstacles`, the check "collision").
    pub forbidden: Vec<(String, Aabb)>,
    pub mount: Mount,
    /// The range the design search may take a dimension over, within the machine's own; least and most alike fix it.
    pub sizes: Vec<(String, [f64; 2])>,
    pub set: Vec<String>,
    pub origin: Vec<(String, Vec<f64>)>,
}

/// Why a task cannot be mapped onto a machine: a key ("task-axis-missing": the task moves along an axis the machine has
/// not; "task-turn-missing": it turns the part on a machine without an axis for that; "task-out-of-range": a pose beyond an axis's range; "task-origin": an origin of the wrong length;
/// "task-payload": a payload, or its inertia, on a machine whose config has none; "task-room": a room or a box for a machine whose place
/// in the 3D view is not known; "task-set": an assignment the config refuses; or the machine's own reason from
/// `Machine::unreachable`) and what it concerns.
#[derive(Debug, Clone, PartialEq)]
pub struct Refusal {
    pub key: &'static str,
    pub detail: String,
}

fn number(v: &toml::Value) -> Option<f64> {
    v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).filter(|x| x.is_finite())
}

fn point(key: &str, v: Option<&toml::Value>) -> Result<[f64; 3], String> {
    let list = v.ok_or(format!("{key}: missing"))?.as_array().filter(|a| a.len() == 3);
    let numbers: Option<Vec<f64>> = list.and_then(|a| a.iter().map(number).collect());
    numbers.and_then(|n| n.try_into().ok()).ok_or(format!("{key}: three numbers x, y, z"))
}

/// A table with no other keys than `known`.
fn only<'a>(key: &str, v: &'a toml::Value, known: &[&str]) -> Result<&'a toml::Table, String> {
    let table = v.as_table().ok_or(format!("{key}: a table"))?;
    match table.keys().find(|k| !known.contains(&k.as_str())) {
        Some(other) => Err(format!("{key}.{other}: not a key of a task")),
        None => Ok(table),
    }
}

fn aabb(key: &str, table: &toml::Table) -> Result<Aabb, String> {
    let size = point(&format!("{key}.size_m"), table.get("size_m"))?;
    if size.iter().any(|s| *s <= 0.0) {
        return Err(format!("{key}.size_m: above 0"));
    }
    Ok(Aabb { centre: point(&format!("{key}.centre_m"), table.get("centre_m"))?, size })
}

impl Task {
    /// A task file (TOML): `pick = [x, y, z]`, `place = [x, y, z]`, or several `[[job]]` tables with both, each with `pick_deg` and `place_deg` where the
    /// part lies turned about z; optional `via = [[x, y, z], ...]` (one job only), `lift_m`, `dwell_s`, `payload_kg`, `payload_inertia_kgm2`, `cycle_time_s` or `rate_per_min`
    /// (parts, not cycles, where there are several jobs), `accuracy_m`, `life_h`, `max_power_w`, `[space]` and
    /// `[[forbidden]]` (`centre_m`, `size_m`, a forbidden box a `name`), `mount = "free"` or `[mount]` with `at_m` and
    /// `turn_deg` (a quarter turn or several), `[sizes]` of a dimension's config key = its value or `[least, most]`,
    /// `set = ["path = value", ...]` and a table `[origin]` of machine id = [one
    /// value per axis]. The error names the key that is wrong.
    pub fn parse(text: &str) -> Result<Task, String> {
        let table = sim_core::upgrade::table(sim_core::upgrade::Kind::Task, text)?;
        let scalar = |key: &str| -> Result<Option<f64>, String> {
            table.get(key).map(|v| number(v).filter(|x| *x >= 0.0).ok_or(format!("{key}: a number"))).transpose()
        };
        let above = |key: &str| match scalar(key)? {
            Some(0.0) => Err(format!("{key}: above 0")),
            other => Ok(other),
        };
        let known = [
            "pick",
            "place",
            "pick_deg",
            "place_deg",
            "job",
            "via",
            "lift_m",
            "dwell_s",
            "payload_kg",
            "payload_inertia_kgm2",
            "cycle_time_s",
            "rate_per_min",
            "accuracy_m",
            "life_h",
            "max_power_w",
            "space",
            "forbidden",
            "mount",
            "sizes",
            "set",
            "origin",
        ];
        if let Some(key) = table.keys().find(|k| !known.contains(&k.as_str())) {
            return Err(format!("{key}: not a key of a task"));
        }
        let tables = |key: &str| match table.get(key) {
            None => Ok(Vec::new()),
            Some(v) => v.as_array().cloned().ok_or(format!("{key}: a list of tables")),
        };
        let mut angles: Vec<[f64; 2]> = Vec::new();
        let mut job = |of: &str, job: &toml::Table| -> Result<Job, String> {
            let turn = |key: &str| match job.get(key) {
                None => Ok(0.0),
                Some(v) => number(v).map(f64::to_radians).ok_or(format!("{of}{key}: a number")),
            };
            angles.push([turn("pick_deg")?, turn("place_deg")?]);
            let at = |key: &str| point(&format!("{of}{key}"), job.get(key));
            Ok((at("pick")?, at("place")?))
        };
        let own = ["pick", "place", "pick_deg", "place_deg"];
        let listed = tables("job")?;
        let mut jobs =
            listed.iter().map(|v| job("job.", only("job", v, &own)?)).collect::<Result<Vec<Job>, String>>()?;
        match (jobs.is_empty(), own.iter().any(|key| table.contains_key(*key))) {
            (true, _) => jobs.push(job("", &table)?),
            (false, true) => return Err("job, pick: one of them".into()),
            _ => {}
        }
        if angles.iter().flatten().all(|a| *a == 0.0) {
            angles.clear();
        }
        let (pick, place) = jobs.remove(0);
        let cycle_time_s = match (scalar("cycle_time_s")?, scalar("rate_per_min")?) {
            (Some(_), Some(_)) => return Err("cycle_time_s, rate_per_min: one of them".into()),
            (_, Some(0.0)) => return Err("rate_per_min: above 0".into()),
            (time, rate) => time.or(rate.map(|r| 60.0 / r * (jobs.len() + 1) as f64)),
        };
        let via = match table.get("via") {
            None => Vec::new(),
            Some(v) => {
                let list = v.as_array().ok_or("via: a list of points")?;
                list.iter().map(|p| point("via", Some(p))).collect::<Result<_, _>>()?
            }
        };
        if !(via.is_empty() || jobs.is_empty()) {
            return Err("via: with one job only".into());
        }
        let forbidden = tables("forbidden")?
            .iter()
            .map(|item| {
                let item = only("forbidden", item, &["name", "centre_m", "size_m"])?;
                let name = item.get("name").and_then(|n| n.as_str()).ok_or("forbidden.name: a text")?;
                Ok((name.to_string(), aabb("forbidden", item)?))
            })
            .collect::<Result<_, String>>()?;
        let mount = match table.get("mount") {
            None => Mount::Middle,
            Some(v) if v.as_str() == Some("free") => Mount::Free,
            Some(v) if v.is_table() => {
                let m = only("mount", v, &["at_m", "turn_deg"])?;
                let turn = m.get("turn_deg").map_or(Some(0.0), number).filter(|t| t % 90.0 == 0.0);
                let turn = turn.ok_or("mount.turn_deg: a multiple of 90")?;
                Mount::At(point("mount.at_m", m.get("at_m"))?, turn.to_radians())
            }
            Some(_) => return Err("mount: \"free\" or a table with at_m".into()),
        };
        let sizes = match table.get("sizes") {
            None => Vec::new(),
            Some(v) => v
                .as_table()
                .ok_or("sizes: a table of dimension = value or [least, most]")?
                .iter()
                .map(|(key, v)| {
                    let range = match (number(v), v.as_array().map(|a| a.as_slice())) {
                        (Some(one), _) => Some([one, one]),
                        (_, Some([a, b])) => number(a).zip(number(b)).map(|(a, b)| [a, b]).filter(|[a, b]| a <= b),
                        _ => None,
                    };
                    Ok((key.clone(), range.ok_or(format!("sizes.{key}: a value or [least, most]"))?))
                })
                .collect::<Result<_, String>>()?,
        };
        Ok(Task {
            sizes,
            pick,
            place,
            more: jobs,
            angles,
            via,
            lift_m: scalar("lift_m")?.unwrap_or(0.0),
            dwell_s: scalar("dwell_s")?.unwrap_or(0.0),
            payload_kg: scalar("payload_kg")?,
            payload_inertia_kgm2: scalar("payload_inertia_kgm2")?,
            cycle_time_s,
            accuracy_m: above("accuracy_m")?,
            life_h: above("life_h")?,
            max_power_w: above("max_power_w")?,
            space: match table.get("space") {
                None => None,
                Some(v) => Some(aabb("space", only("space", v, &["centre_m", "size_m"])?)?),
            },
            forbidden,
            mount,
            set: match table.get("set") {
                None => Vec::new(),
                Some(v) => v
                    .as_array()
                    .ok_or("set: a list of assignments")?
                    .iter()
                    .map(|s| s.as_str().map(str::to_string).ok_or("set: a list of assignments"))
                    .collect::<Result<_, _>>()?,
            },
            origin: match table.get("origin") {
                None => Vec::new(),
                Some(v) => v
                    .as_table()
                    .ok_or("origin: a table of machine id = [values]")?
                    .iter()
                    .map(|(id, values)| {
                        let values = values.as_array().ok_or(format!("origin.{id}: a list of numbers"))?;
                        let values = values.iter().map(number).collect::<Option<Vec<f64>>>();
                        Ok((id.clone(), values.ok_or(format!("origin.{id}: a list of numbers"))?))
                    })
                    .collect::<Result<_, String>>()?,
            },
        })
    }

    /// All jobs, the first one first.
    pub fn jobs(&self) -> Vec<Job> {
        std::iter::once((self.pick, self.place)).chain(self.more.iter().copied()).collect()
    }
}

/// How the task's coordinates lie in a machine's tool coordinates: a point p of the task is at `origin` + Rz(`turn`) p
/// along the tool's axes x, y, z (`columns`), the other axes at the origin's; `turn` is a multiple of a quarter turn.
#[derive(Debug, Clone, PartialEq)]
pub struct Placed {
    pub origin: Vec<f64>,
    pub turn: f64,
}

/// `v` turned by a multiple of a quarter turn about z, to the bit.
fn quarter(v: [f64; 3], turn: f64) -> [f64; 3] {
    let (s, c) = (turn.sin().round(), turn.cos().round());
    [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]
}

/// The columns of the tool axes x, y, z in m.
fn columns(machine: &dyn Machine) -> [Option<usize>; 3] {
    ["x", "y", "z"].map(|id| machine.axes().iter().position(|a| a.id == id && a.unit == "m"))
}

/// The axis that turns the tool about z.
fn turning(machine: &dyn Machine) -> Option<usize> {
    machine.axes().iter().position(|a| ["c", "rz"].contains(&a.id) && a.unit == "rad")
}

/// `angles` (rad), passed one after the other and round again, each with the whole turns added that make the way shortest
/// among those within `min` .. `max`; the one that has no such place otherwise.
fn shortest(angles: &[f64], [min, max]: [f64; 2]) -> Result<Vec<f64>, f64> {
    use std::f64::consts::TAU;
    // shortcut: four whole turns either way of the axis's middle, more once a cycle winds up further than that.
    let middle = (min.max(-1e6) + max.min(1e6)) / 2.0;
    let places = |angle: f64| -> Vec<f64> {
        let near = angle - ((angle - middle) / TAU).round() * TAU;
        let all = (-4..=4).map(|k| near + f64::from(k) * TAU);
        all.filter(|a| *a >= min - 1e-9 && *a <= max + 1e-9).map(|a| a.clamp(min, max)).collect()
    };
    let all: Vec<Vec<f64>> =
        angles.iter().map(|a| Some(places(*a)).filter(|p| !p.is_empty()).ok_or(*a)).collect::<Result<_, _>>()?;
    let Some(starts) = all.first() else { return Ok(Vec::new()) };
    // The shortest way to each place of each angle, from one place of the first; the way back to it closes the cycle.
    let from = |start: f64| {
        let mut ways = vec![(0.0, vec![start])];
        for places in &all[1..] {
            let to = |a: &f64| {
                let on = ways.iter().map(|(length, way)| (length + (a - way[way.len() - 1]).abs(), way));
                let (length, way) = on.min_by(|a, b| a.0.total_cmp(&b.0)).expect("a way to every place before");
                (length, way.iter().copied().chain([*a]).collect::<Vec<f64>>())
            };
            ways = places.iter().map(to).collect();
        }
        let closed = ways.into_iter().map(|(length, way)| (length + (start - way[way.len() - 1]).abs(), way));
        closed.min_by(|a, b| a.0.total_cmp(&b.0)).expect("at least one way")
    };
    // Of ways as long, the one that starts nearest the middle of the axis.
    let length = |w: &(f64, Vec<f64>)| w.0 + 1e-9 * (w.1[0] - middle).abs();
    let best = starts.iter().map(|s| from(*s)).min_by(|a, b| length(a).total_cmp(&length(b)));
    Ok(best.expect("the first angle has a place").1)
}

/// Where a task lies on a machine: `Task::mount`, a free one as `Mount::Middle`.
pub fn placed(entry: &MachineEntry, machine: &dyn Machine, task: &Task) -> Result<Placed, Refusal> {
    let count = machine.axes().len();
    let own = task.origin.iter().find(|(id, _)| id == entry.id);
    if let Some((_, values)) = own
        && values.len() != count
    {
        let detail = format!("{}: {} values for {count} axes", entry.id, values.len());
        return Err(Refusal { key: "task-origin", detail });
    }
    let middle = || own.map_or_else(|| sim_core::testkit::mid_pose(machine), |(_, values)| values.clone());
    Ok(match task.mount {
        Mount::At(at, turn) => {
            // The machine turned one way is the task turned the other way for it.
            let zero = quarter(at.map(|v| -v), -turn);
            let mut origin = middle();
            for (column, value) in columns(machine).iter().zip(zero) {
                if let Some(i) = column {
                    origin[*i] = value;
                }
            }
            if let Some(c) = turning(machine).filter(|_| !task.angles.is_empty()) {
                origin[c] = 0.0;
            }
            Placed { origin, turn: -turn }
        }
        Mount::Middle | Mount::Free => Placed { origin: middle(), turn: 0.0 },
    })
}

/// The config of a machine with a task's cycle in it, where `placed` puts it (`task_config_at`).
pub fn task_config(entry: &MachineEntry, cfg: &Config, task: &Task) -> Result<Config, Refusal> {
    let failed = |e: ConfigError| Refusal { key: "task-set", detail: format!("{}: {}", e.key(), e.detail()) };
    let cfg = catalog::resolve(entry, cfg).map_err(failed)?;
    let machine = (entry.build)(&cfg).map_err(failed)?;
    let at = placed(entry, machine.as_ref(), task)?;
    task_config_at(entry, &cfg, machine.as_ref(), task, &at)
}

/// The config `cfg` (its parts put in, `machine` built from it) with a task's cycle in it at `at`: the start above the
/// first pick, then per job down to the pick (the gripper closes: `payload` true, the dwell), up, across through the via
/// points to above the place, down (it opens), up, and across to above the next pick. Each task position goes to the
/// machine's axes of id "x", "y" and "z" in m, the part's angle to "c" or "rz" on the shortest way round its limits allow;
/// the other axes stay at the origin. Angles that are all alike are how the gripper is bolted on and turn nothing. Refused (`Refusal`) where a pose moves
/// along an axis the machine has not, lies beyond an axis's range, or is one the machine cannot go to
/// (`Machine::unreachable`); and the payload set where the config has `mass.payload_kg`. The room and the boxes go to
/// `[space]` and `obstacles` in the 3D view's coordinates, what the machine has to keep to its `[ratings]`. The
/// assignments of `set` come last.
pub fn task_config_at(
    entry: &MachineEntry,
    cfg: &Config,
    machine: &dyn Machine,
    task: &Task,
    at: &Placed,
) -> Result<Config, Refusal> {
    let refuse = |key: &'static str, detail: String| Refusal { key, detail };
    let config_error = |e: ConfigError| refuse("task-set", format!("{}: {}", e.key(), e.detail()));
    let (axes, columns) = (machine.axes(), columns(machine));
    let all = task.jobs();
    // Per job where the turning axis stands at its pick and at its place.
    let angles: Vec<f64> =
        (0..all.len()).flat_map(|k| task.angles.get(k).copied().unwrap_or_default()).map(|a| a + at.turn).collect();
    let turns = angles.iter().any(|a| {
        let off = a - angles[0];
        (off - (off / std::f64::consts::TAU).round() * std::f64::consts::TAU).abs() > 1e-9
    });
    let axis = turning(machine);
    let stands: Vec<f64> = match axis {
        // About a leaning tool a turn of "rz" alone is none about z.
        Some(c) if turns && (0..axes.len()).all(|i| !["rx", "ry"].contains(&axes[i].id) || at.origin[i] == 0.0) => {
            let from: Vec<f64> = angles.iter().map(|a| a + at.origin[c]).collect();
            shortest(&from, [axes[c].min, axes[c].max]).map_err(|a| {
                let detail = format!(
                    "{} = {:.1}° ({:.1} .. {:.1}°)",
                    axes[c].id,
                    a.to_degrees(),
                    axes[c].min.to_degrees(),
                    axes[c].max.to_degrees()
                );
                refuse("task-out-of-range", detail)
            })?
        }
        _ if turns => return Err(refuse("task-turn-missing", entry.id.into())),
        _ => Vec::new(),
    };
    let pose = |p: [f64; 3], angle: Option<f64>| -> Result<Vec<f64>, Refusal> {
        let mut out = at.origin.clone();
        if let Some((c, angle)) = axis.zip(angle) {
            out[c] = angle;
        }
        for (i, value) in quarter(p, at.turn).iter().enumerate() {
            match columns[i] {
                Some(a) => out[a] += value,
                None if *value != 0.0 => return Err(refuse("task-axis-missing", ["x", "y", "z"][i].into())),
                None => {}
            }
        }
        for (a, (value, axis)) in out.iter().zip(axes).enumerate() {
            if *value < axis.min - 1e-9 || *value > axis.max + 1e-9 {
                return Err(refuse(
                    "task-out-of-range",
                    format!("{} = {value} {} beyond {} .. {} (axis {a})", axis.id, axis.unit, axis.min, axis.max),
                ));
            }
        }
        if let Some(key) = machine.unreachable(&out, 0.0) {
            return Err(refuse(key, format!("{out:?}")));
        }
        Ok(out)
    };
    let up = |p: [f64; 3]| [p[0], p[1], p[2] + task.lift_m];
    let list = |pose: &[f64]| toml::Value::Array(pose.iter().map(|v| toml::Value::Float(*v)).collect());
    let segment = |target: &[f64], dwell: f64, payload: bool, via: &[Vec<f64>]| {
        let mut s = toml::Table::new();
        s.insert("target".into(), list(target));
        s.insert("dwell_s".into(), toml::Value::Float(dwell));
        s.insert("payload".into(), toml::Value::Boolean(payload));
        if !via.is_empty() {
            s.insert("via".into(), toml::Value::Array(via.iter().map(|p| list(p)).collect()));
        }
        toml::Value::Table(s)
    };
    let jobs = all
        .iter()
        .enumerate()
        .map(|(k, &(pick, place))| {
            let [a, b] = [stands.get(2 * k).copied(), stands.get(2 * k + 1).copied()];
            Ok([pose(pick, a)?, pose(up(pick), a)?, pose(up(place), b)?, pose(place, b)?])
        })
        .collect::<Result<Vec<[Vec<f64>; 4]>, Refusal>>()?;
    // Through the via points the part turns by as much of its angle as of the way is done.
    let way: Vec<[f64; 3]> =
        std::iter::once(up(task.pick)).chain(task.via.iter().copied()).chain([up(task.place)]).collect();
    let steps = way.windows(2).map(|w| (0..3).map(|i| (w[1][i] - w[0][i]).powi(2)).sum::<f64>().sqrt());
    let done: Vec<f64> = steps
        .scan(0.0, |sum, step| {
            *sum += step;
            Some(*sum)
        })
        .collect();
    let whole = done[done.len() - 1].max(f64::MIN_POSITIVE);
    let turned = |k: usize| Some(stands.first()? + (stands.get(1)? - stands[0]) * done[k] / whole);
    let via: Vec<Vec<f64>> = task.via.iter().enumerate().map(|(k, p)| pose(*p, turned(k))).collect::<Result<_, _>>()?;
    let back: Vec<Vec<f64>> = via.iter().rev().cloned().collect();
    let mut cycle = Vec::new();
    for (k, [pick, above_pick, above_place, place]) in jobs.iter().enumerate() {
        cycle.extend([
            segment(pick, task.dwell_s, true, &[]),
            segment(above_pick, 0.0, true, &[]),
            segment(above_place, 0.0, true, &via),
            segment(place, task.dwell_s, false, &[]),
            segment(above_place, 0.0, false, &[]),
            segment(&jobs[(k + 1) % jobs.len()][1], 0.0, false, &back),
        ]);
    }
    let mut out = cfg.clone();
    out.set("start.pose", list(&jobs[0][1])).map_err(config_error)?;
    out.set("cycle.segment", toml::Value::Array(cycle)).map_err(config_error)?;
    match task.payload_kg {
        Some(kg) if out.get("mass.payload_kg").is_ok() => {
            out.set_text(&format!("mass.payload_kg = {kg:?}")).map_err(config_error)?
        }
        Some(kg) if kg > 0.0 => return Err(refuse("task-payload", format!("{kg} kg"))),
        _ => {}
    }
    if let (Some(inertia), Some(_)) = (task.payload_inertia_kgm2, axis) {
        // One number about the tool's axis, or those about x, y, z (and their products).
        let key = crate::tool_changer::payload_key(&out, "payload_inertia_kgm2");
        let key = key.ok_or_else(|| refuse("task-payload", format!("payload_inertia_kgm2 = {inertia}")))?;
        let value = match out.f64s(&key) {
            Ok(mut all) if all.len() > 2 => {
                all[2] = inertia;
                list(&all)
            }
            _ => toml::Value::Float(inertia),
        };
        out.set(&key, value).map_err(config_error)?;
    }
    let kept = [
        ("ratings.settling_tolerance_m", task.accuracy_m),
        ("ratings.required_life_h", task.life_h),
        ("ratings.max_mean_power_w", task.max_power_w),
    ];
    for (key, value) in kept.iter().filter_map(|(key, value)| value.map(|v| (key, v))) {
        crate::set_config_text(entry, &mut out, &format!("{key} = {value:?}")).map_err(config_error)?;
    }
    if task.space.is_some() || !task.forbidden.is_empty() {
        // The 3D view draws the machine with the tool's axes along its own (x right, y into the depth, z up).
        let zero = machine.scene_point(&at.origin).ok_or_else(|| refuse("task-room", entry.id.into()))?;
        let there = |b: &Aabb| {
            let (centre, size) = (quarter(b.centre, at.turn), quarter(b.size, at.turn).map(f64::abs));
            (std::array::from_fn::<f64, 3, _>(|i| zero[i] + centre[i]), size)
        };
        if let Some(room) = &task.space {
            let (centre, size) = there(room);
            for (key, value) in [("centre_m", centre), ("size_m", size)] {
                crate::set_config_text(entry, &mut out, &format!("space.{key} = {value:?}")).map_err(config_error)?;
            }
        }
        let boxes: Vec<String> = task
            .forbidden
            .iter()
            .map(|(name, b)| {
                let (centre, size) = there(b);
                format!("{{ name = {name:?}, centre_m = {centre:?}, size_m = {size:?} }}")
            })
            .collect();
        if !boxes.is_empty() {
            let all = format!("obstacles = [{}]", boxes.join(", "));
            crate::set_config_text(entry, &mut out, &all).map_err(config_error)?;
        }
    }
    for assignment in &task.set {
        out.set_text(assignment).map_err(config_error)?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// From 170 to -170 degrees it is 20 degrees over the back where the axis goes to 200 and 340 the other way round where
    /// it stops at 180. Three places 120 degrees apart need 480 degrees in a round either way: 120 + 120 + 240 back. An
    /// angle of 270 is -90 on an axis of +-180, and none on one of +-45.
    #[test]
    fn the_shortest_way_round_keeps_the_axis_limits() {
        let way = |angles: &[f64], end: f64| {
            let angles: Vec<f64> = angles.iter().map(|a| a.to_radians()).collect();
            let at = shortest(&angles, [-end.to_radians(), end.to_radians()]).ok()?;
            let round = at.iter().chain([&at[0]]).collect::<Vec<_>>();
            let length: f64 = round.windows(2).map(|w| (w[1] - w[0]).abs()).sum();
            assert!(at.iter().all(|a| a.abs() <= end.to_radians()));
            Some(length.to_degrees().round())
        };
        assert_eq!((way(&[170.0, -170.0], 200.0), way(&[170.0, -170.0], 180.0)), (Some(40.0), Some(680.0)));
        assert_eq!(way(&[0.0, 120.0, 240.0], 360.0), Some(480.0));
        assert_eq!((way(&[0.0, 270.0], 180.0), way(&[0.0, 270.0], 45.0)), (Some(180.0), None));
    }

    /// Angles per job, in degrees in the file and rad in the task; a file without any has none.
    #[test]
    fn a_job_says_how_its_part_lies() {
        let task = Task::parse("[[job]]\npick = [0, 0, 0]\nplace = [1, 0, 0]\nplace_deg = 90\n").unwrap();
        assert_eq!(task.angles, [[0.0, std::f64::consts::FRAC_PI_2]]);
        assert!(Task::parse("pick = [0, 0, 0]\nplace = [1, 0, 0]").unwrap().angles.is_empty());
        let wrong = Task::parse("pick = [0, 0, 0]\nplace = [1, 0, 0]\npick_deg = \"left\"").unwrap_err();
        assert_eq!(wrong, "pick_deg: a number");
    }
}
