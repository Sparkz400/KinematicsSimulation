//! A whole line: several machines that pick from the same belts. Two ways to work it out, with one planner
//! (`Conveyor::plan`) and one list of parts (`crate::board`):
//!
//! - `Line::quick`: event by event. A machine's next event is the end of its pass, planned as its controller plans it, so
//!   hours of running take seconds, and `Line::repeated` gives the loss with its confidence interval over several seeds.
//! - `Running`: every machine simulated in full, all in step, with the clearance between neighbours, for the picture, the
//!   loads and as a check on the quick way.
//!
//! The line's coordinates: every belt runs along +x, z is up. A machine stands where its conveyor's grip poses lie on its
//! belt, `at_m` along it from the belt's start to the machine's own zero, as its config has it or turned about.

use crate::Sim;
use crate::board::{Board, Robot, Rule, Seat};
use crate::collision::Bodies;
use crate::conveyor::{Conveyor, Planned};
use crate::parts::{Kind, PartSource};
use sim_core::scene::Shape;
use sim_core::{Aabb, Capsule, Config, ConfigError, MachineEntry, Obstacle, Scene};
use std::sync::{Arc, Mutex};

/// A belt of the line.
#[derive(Debug, Clone, PartialEq)]
pub struct Belt {
    pub name: String,
    /// Where it begins, m: the grip point of a part that lies in its middle.
    pub start: [f64; 3],
    pub length: f64,
    pub speed: f64,
    pub ramp: f64,
    pub parts_per_min: f64,
    /// Parts at random with this least spacing (m), or evenly.
    pub random: bool,
    pub min_spacing: f64,
    /// How far a part lies beside the belt's middle and is turned at most, either way; how far the camera is off.
    pub lateral: f64,
    pub turn: f64,
    pub camera: f64,
    /// The kinds of parts and their shares.
    pub kinds: Vec<(String, f64)>,
}

/// A machine of the line.
#[derive(Clone)]
pub struct Station {
    pub name: String,
    pub entry: &'static MachineEntry,
    pub config: Config,
    pub belt: usize,
    pub at: f64,
    /// On the other side of the belt: turned by half a turn, the belt then runs the other way for it.
    pub turned: bool,
    /// Per kind of part it takes, where it places it (a tool pose); empty: every kind, at `conveyor.place`.
    pub places: Vec<(String, Vec<f64>)>,
}

/// A room only one of its machines may be in at a time.
#[derive(Debug, Clone, PartialEq)]
pub struct Zone {
    pub name: String,
    pub room: Aabb,
    pub machines: Vec<usize>,
}

/// What `Line::size` tries.
#[derive(Debug, Clone, PartialEq)]
struct Sizing {
    machines: [usize; 2],
    spacing: Vec<f64>,
    speed: Vec<f64>,
    max_loss: f64,
}

#[derive(Clone)]
pub struct Line {
    pub rule: Rule,
    pub seed: u64,
    /// How long one run of the quick way lasts, s, and how many it makes.
    pub time: f64,
    pub repeats: usize,
    pub belts: Vec<Belt>,
    pub machines: Vec<Station>,
    pub zones: Vec<Zone>,
    sizing: Option<Sizing>,
    /// The file it was read from, which `size` changes.
    table: toml::Table,
}

/// What one machine of a line did.
#[derive(Debug, Clone, PartialEq)]
pub struct StationResult {
    pub name: String,
    pub picked: u64,
    /// The share of the time it moved, from the start of a pass to its end.
    pub busy: f64,
    /// Its mean pass, s.
    pub pass: f64,
}

/// What a run of the line came to.
#[derive(Debug, Clone, PartialEq)]
pub struct Outcome {
    pub time: f64,
    /// Per belt the parts that ran past or were taken, and those nobody took.
    pub belts: Vec<(u64, u64)>,
    pub machines: Vec<StationResult>,
}

impl Outcome {
    /// The share of the parts nobody took.
    pub fn loss(&self) -> f64 {
        let (all, lost) = self.belts.iter().fold((0, 0), |sum, b| (sum.0 + b.0, sum.1 + b.1));
        if all == 0 { 0.0 } else { lost as f64 / all as f64 }
    }

    pub fn picks_per_min(&self) -> f64 {
        60.0 * self.machines.iter().map(|m| m.picked).sum::<u64>() as f64 / self.time
    }
}

/// `Line::repeated`: the runs, and a mean with half the width of its 95 % confidence interval for the loss and the picks a
/// minute.
#[derive(Debug, Clone)]
pub struct Repeated {
    pub runs: Vec<Outcome>,
    pub loss: [f64; 2],
    pub picks_per_min: [f64; 2],
}

impl Repeated {
    /// What came of it, in sentences.
    pub fn sentences(&self, line: &Line, tr: &sim_core::Translations) -> Vec<String> {
        let percent = |[mean, half]: [f64; 2]| format!("{:.2} % ± {:.2} %", 100.0 * mean, 100.0 * half);
        let picks = format!("{:.1} ± {:.1}", self.picks_per_min[0], self.picks_per_min[1]);
        let mut out = vec![tr.tr_arg("line-loss", &percent(self.loss)), tr.tr_arg("line-picks", &picks)];
        let busy = |m: usize| self.runs.iter().map(|r| r.machines[m].busy).sum::<f64>() / self.runs.len() as f64;
        for (m, station) in line.machines.iter().enumerate() {
            out.push(tr.tr_arg("line-busy", &format!("{} {:.0} %", station.name, 100.0 * busy(m))));
        }
        out
    }
}

/// One line `Line::size` tried.
#[derive(Debug, Clone)]
pub struct Tried {
    pub machines: usize,
    pub spacing: f64,
    pub speed: f64,
    /// `None` where the line cannot be set up so (a window beyond the belt).
    pub loss: Option<[f64; 2]>,
    pub busy: f64,
}

pub(crate) fn number(v: &toml::Value) -> Option<f64> {
    v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).filter(|x| x.is_finite())
}

fn numbers(v: &toml::Value) -> Option<Vec<f64>> {
    v.as_array()?.iter().map(number).collect()
}

/// A table of the file, read key by key; what is wrong names the key.
pub(crate) struct Read<'a> {
    pub(crate) name: String,
    pub(crate) table: &'a toml::Table,
}

impl Read<'_> {
    pub(crate) fn only(&self, known: &[&str]) -> Result<(), String> {
        match self.table.keys().find(|k| !known.contains(&k.as_str())) {
            Some(other) => Err(format!("{}.{other}: no such key", self.name)),
            None => Ok(()),
        }
    }

    pub(crate) fn text(&self, key: &str) -> Result<&str, String> {
        self.table.get(key).and_then(|v| v.as_str()).ok_or(format!("{}.{key}: a text", self.name))
    }

    pub(crate) fn text_or<'b>(&'b self, key: &str, default: &'b str) -> Result<&'b str, String> {
        if self.table.contains_key(key) { self.text(key) } else { Ok(default) }
    }

    pub(crate) fn at_least(&self, key: &str, default: Option<f64>, least: f64) -> Result<f64, String> {
        let value = match self.table.get(key) {
            None => default,
            Some(v) => number(v),
        };
        value.filter(|x| *x >= least).ok_or(format!("{}.{key}: a number, at least {least}", self.name))
    }

    pub(crate) fn above(&self, key: &str, default: Option<f64>) -> Result<f64, String> {
        self.at_least(key, default, f64::MIN_POSITIVE).map_err(|_| format!("{}.{key}: a number above 0", self.name))
    }

    fn list(&self, key: &str) -> Result<Vec<f64>, String> {
        self.table.get(key).and_then(numbers).ok_or(format!("{}.{key}: a list of numbers", self.name))
    }

    fn point(&self, key: &str) -> Result<[f64; 3], String> {
        self.list(key)?.try_into().map_err(|_| format!("{}.{key}: three numbers x, y, z", self.name))
    }

    fn flag(&self, key: &str) -> Result<bool, String> {
        self.table.get(key).map_or(Some(false), |v| v.as_bool()).ok_or(format!("{}.{key}: true or false", self.name))
    }
}

pub(crate) fn tables<'a>(table: &'a toml::Table, key: &str) -> Result<Vec<Read<'a>>, String> {
    let Some(list) = table.get(key) else { return Ok(Vec::new()) };
    let list = list.as_array().ok_or(format!("{key}: a list of tables"))?;
    list.iter()
        .enumerate()
        .map(|(i, v)| {
            let table = v.as_table().ok_or(format!("{key}[{i}]: a table"))?;
            Ok(Read { name: format!("{key}[{i}]"), table })
        })
        .collect()
}

/// Gives a machine and its config by the words of the file: its `machine` (an id or a machine file), its `config` (a file)
/// and its `set` (assignments).
pub type Resolve<'a> = &'a dyn Fn(&str, Option<&str>, &[String]) -> Result<(&'static MachineEntry, Config), String>;

impl Line {
    /// A line file (TOML): `rule` ("first", "share", "nearest"), `seed`, `time_s`, `repeats`; `[[belt]]` with `name`,
    /// `start_m`, `length_m`, `speed_m_s`, `ramp_s`, `parts_per_min`, `arrival` ("even", "random"), `min_spacing_m`,
    /// `lateral_m`, `turn_rad`, `camera_error_m`, `kinds` (name = share); `[[machine]]` with `name`, `machine`, `config`,
    /// `set`, `belt`, `at_m`, `turned`, `places` (kind = tool pose); `[[zone]]` with `name`, `centre_m`, `size_m`,
    /// `machines`; `[size]` with `machines` (least and most), `spacing_m`, `speed_m_s`, `max_loss`. The error names the key.
    pub fn parse(text: &str, resolve: Resolve) -> Result<Self, String> {
        let table: toml::Table = text.parse().map_err(|e: toml::de::Error| e.message().to_string())?;
        Self::read(table, resolve)
    }

    fn read(table: toml::Table, resolve: Resolve) -> Result<Self, String> {
        let top = Read { name: "line".into(), table: &table };
        top.only(&["rule", "seed", "time_s", "repeats", "belt", "machine", "zone", "size"])?;
        let rule = match top.text_or("rule", "first")? {
            "first" => Rule::First,
            "share" => Rule::Share,
            "nearest" => Rule::Nearest,
            _ => return Err("rule: first, share or nearest".into()),
        };
        let mut belts: Vec<Belt> = Vec::new();
        for b in tables(&table, "belt")? {
            b.only(&[
                "name",
                "start_m",
                "length_m",
                "speed_m_s",
                "ramp_s",
                "parts_per_min",
                "arrival",
                "min_spacing_m",
                "lateral_m",
                "turn_rad",
                "camera_error_m",
                "kinds",
            ])?;
            let kinds = match b.table.get("kinds") {
                None => Vec::new(),
                Some(v) => {
                    let shares = v.as_table().ok_or(format!("{}.kinds: name = share", b.name))?.iter();
                    let read = shares.map(|(name, s)| Some((name.clone(), number(s).filter(|s| *s > 0.0)?)));
                    read.collect::<Option<_>>().ok_or(format!("{}.kinds: shares above 0", b.name))?
                }
            };
            let belt = Belt {
                name: b.text("name")?.into(),
                start: if b.table.contains_key("start_m") { b.point("start_m")? } else { [0.0; 3] },
                length: b.above("length_m", None)?,
                speed: b.above("speed_m_s", None)?,
                ramp: b.at_least("ramp_s", Some(0.0), 0.0)?,
                parts_per_min: b.above("parts_per_min", None)?,
                random: match b.text_or("arrival", "even")? {
                    "even" => false,
                    "random" => true,
                    _ => return Err(format!("{}.arrival: even or random", b.name)),
                },
                min_spacing: b.at_least("min_spacing_m", Some(0.0), 0.0)?,
                lateral: b.at_least("lateral_m", Some(0.0), 0.0)?,
                turn: b.at_least("turn_rad", Some(0.0), 0.0)?,
                camera: b.at_least("camera_error_m", Some(0.0), 0.0)?,
                kinds,
            };
            if belt.min_spacing >= belt.speed * 60.0 / belt.parts_per_min {
                return Err(format!("{}.min_spacing_m: more than the parts have room for", b.name));
            }
            if belts.iter().any(|other| other.name == belt.name) {
                return Err(format!("{}.name: twice", b.name));
            }
            belts.push(belt);
        }
        let mut machines: Vec<Station> = Vec::new();
        let listed = tables(&table, "machine")?;
        if listed.len() > MOST_MACHINES {
            return Err(format!("machine: at most {MOST_MACHINES}"));
        }
        for m in listed {
            m.only(&["name", "machine", "config", "set", "belt", "at_m", "turned", "places"])?;
            let set = match m.table.get("set") {
                None => Vec::new(),
                Some(v) => {
                    let texts = v.as_array().and_then(|a| a.iter().map(|s| s.as_str().map(String::from)).collect());
                    texts.ok_or(format!("{}.set: a list of texts", m.name))?
                }
            };
            let file = m.table.contains_key("config").then(|| m.text("config")).transpose()?;
            let (entry, config) = resolve(m.text("machine")?, file, &set).map_err(|e| format!("{}: {e}", m.name))?;
            let belt = m.text("belt")?;
            let belt = belts.iter().position(|b| b.name == belt).ok_or(format!("{}.belt: no such belt", m.name))?;
            let places = match m.table.get("places") {
                None => Vec::new(),
                Some(v) => {
                    let wrong = || format!("{}.places: kind of the belt = tool pose", m.name);
                    let poses = v.as_table().ok_or_else(wrong)?.iter();
                    let known = |name: &String| belts[belt].kinds.iter().any(|k| k.0 == *name);
                    let read = poses.map(|(name, p)| Some((name.clone(), numbers(p).filter(|_| known(name))?)));
                    read.collect::<Option<_>>().ok_or_else(wrong)?
                }
            };
            let name: String = m.text("name")?.into();
            if machines.iter().any(|other| other.name == name) {
                return Err(format!("{}.name: twice", m.name));
            }
            let at = number(m.table.get("at_m").unwrap_or(&toml::Value::Boolean(false)));
            let at = at.ok_or(format!("{}.at_m: a number", m.name))?;
            machines.push(Station { name, entry, config, belt, at, turned: m.flag("turned")?, places });
        }
        if belts.is_empty() || (0..belts.len()).any(|b| machines.iter().all(|m| m.belt != b)) {
            return Err("machine: at least one at every belt, and at least one belt".into());
        }
        // The board's order is that along the belts.
        machines.sort_by(|a, b| a.at.total_cmp(&b.at));
        let mut zones = Vec::new();
        for z in tables(&table, "zone")? {
            z.only(&["name", "centre_m", "size_m", "machines"])?;
            let size = z.point("size_m")?;
            if size.iter().any(|s| *s <= 0.0) {
                return Err(format!("{}.size_m: above 0", z.name));
            }
            let wrong = || format!("{}.machines: names of at least two machines", z.name);
            let names = z.table.get("machines").and_then(|v| v.as_array()).ok_or_else(wrong)?;
            let place = |n: &toml::Value| machines.iter().position(|m| Some(m.name.as_str()) == n.as_str());
            let among: Vec<usize> = names.iter().map(place).collect::<Option<_>>().ok_or_else(wrong)?;
            if among.len() < 2 {
                return Err(wrong());
            }
            let room = Aabb { centre: z.point("centre_m")?, size };
            zones.push(Zone { name: z.text("name")?.into(), room, machines: among });
        }
        let sizing = match table.get("size") {
            None => None,
            Some(v) => {
                let s = Read { name: "size".into(), table: v.as_table().ok_or("size: a table")? };
                s.only(&["machines", "spacing_m", "speed_m_s", "max_loss"])?;
                let range = s.list("machines")?;
                let whole = range.iter().all(|x| x.fract() == 0.0 && (1.0..=50.0).contains(x));
                if range.len() != 2 || !whole || range[0] > range[1] {
                    return Err("size.machines: the least and the most, 1 to 50".into());
                }
                let above = |key: &str| match s.list(key) {
                    Ok(v) if !v.is_empty() && v.iter().all(|x| *x > 0.0) => Ok(v),
                    _ => Err(format!("size.{key}: a list of numbers above 0")),
                };
                Some(Sizing {
                    machines: [range[0] as usize, range[1] as usize],
                    spacing: above("spacing_m")?,
                    speed: above("speed_m_s")?,
                    max_loss: s.at_least("max_loss", None, 0.0)?,
                })
                .filter(|s: &Sizing| (s.machines[1] - s.machines[0] + 1) * s.spacing.len() * s.speed.len() <= 1000)
                .ok_or("size: more than 1000 lines to try")
                .map(Some)?
            }
        };
        let whole = |key: &str, default: f64, least: f64| -> Result<f64, String> {
            let n = top.at_least(key, Some(default), least)?;
            if n.fract() == 0.0 { Ok(n) } else { Err(format!("{key}: a whole number")) }
        };
        let (seed, repeats) = (whole("seed", 1.0, 0.0)? as u64, whole("repeats", 10.0, 1.0)? as usize);
        let time = top.above("time_s", Some(3600.0))?;
        // Bounds of what is computed, far beyond any line's: a file may come from elsewhere.
        if repeats > 1000 || time > 1e6 {
            return Err("repeats and time_s: at most 1000 runs of 1e6 s".into());
        }
        if let Some(b) = belts.iter().find(|b| b.parts_per_min > 1e5) {
            return Err(format!("{}.parts_per_min: at most 100000", b.name));
        }
        Ok(Self { rule, seed, time, repeats, belts, machines, zones, sizing, table })
    }

    /// The machines set up side by side at one board, with the parts of `seed`.
    fn set_up(&self, seed: u64) -> Result<(Vec<Placed>, Arc<Mutex<Board>>), String> {
        let mut placed: Vec<Placed> = Vec::new();
        for station in &self.machines {
            placed.push(Placed::new(self, station, seed).map_err(|e| format!("{}: {e}", station.name))?);
        }
        let seat = |(p, m): (&Placed, &Station)| Robot {
            belt: m.belt,
            at: p.conveyor.at,
            window: p.conveyor.window,
            ..Default::default()
        };
        let robots = placed.iter().zip(&self.machines).map(seat).collect();
        let board = Arc::new(Mutex::new(Board::new(self.rule, robots, self.belts.len())));
        for (me, (p, station)) in placed.iter_mut().zip(&self.machines).enumerate() {
            let shares = self.zones.iter().enumerate().filter(|(_, z)| z.machines.contains(&me));
            let zones: Vec<(usize, Aabb)> =
                shares.map(|(i, z)| (i, Aabb { centre: p.back(z.room.centre), size: z.room.size })).collect();
            // Where it stands waiting it would keep the others out for good.
            for pose in p.rests(station) {
                if let Some((i, _)) = zones.iter().find(|(_, room)| p.reaches(room, &pose)) {
                    let zone = &self.zones[*i].name;
                    return Err(format!("{}: waits inside the zone {zone}, which its machines share", station.name));
                }
            }
            p.conveyor.seat = Some(Seat { board: board.clone(), me, places: station.places.clone(), zones });
        }
        Ok((placed, board))
    }

    fn outcome(&self, board: &Mutex<Board>, placed: &mut [Placed], time: f64) -> Outcome {
        let mut board = board.lock().unwrap_or_else(|e| e.into_inner());
        let belts = (0..self.belts.len())
            .map(|b| {
                if let Some(me) = self.machines.iter().position(|m| m.belt == b) {
                    board.settle(me, time, &mut placed[me].conveyor);
                }
                board.settled(b)
            })
            .collect();
        let machines = board.robots.iter().zip(&self.machines);
        let machines = machines
            .map(|(r, m)| StationResult {
                name: m.name.clone(),
                picked: r.picked,
                // The last pass may run on beyond the end.
                busy: (r.busy - (r.free - time).max(0.0)).max(0.0) / time,
                pass: if r.passes.is_empty() { 0.0 } else { r.passes.iter().sum::<f64>() / r.passes.len() as f64 },
            })
            .collect();
        Outcome { time, belts, machines }
    }

    /// One run of `time` seconds with the parts of `seed`, event by event.
    pub fn quick(&self, seed: u64, time: f64) -> Result<Outcome, String> {
        let (mut placed, board) = self.set_up(seed)?;
        let mut next = vec![0.0f64; placed.len()];
        let mut from: Vec<Vec<f64>> = placed.iter().map(|p| p.start.clone()).collect();
        // The first along the belts where two are due at once.
        while let Some(me) = (0..next.len()).min_by(|a, b| next[*a].total_cmp(&next[*b])) {
            let now = next[me];
            if now >= time {
                break;
            }
            crate::analysis::check_cancelled();
            let p = &mut placed[me];
            let shaping = p.sim.control.shaper_delays(p.sim.machine.as_ref(), &from[me]);
            next[me] = match p.conveyor.plan_for(p.sim.machine.as_ref(), now, &from[me], &shaping) {
                Planned::Pass(pass) => {
                    let (mut vel, mut acc) = (from[me].clone(), from[me].clone());
                    pass.at(pass.duration(), &mut from[me], &mut vel, &mut acc);
                    pass.start + pass.duration()
                }
                Planned::Wait(until) => until.max(now + 1e-3),
                Planned::Nothing => f64::INFINITY,
            };
        }
        Ok(self.outcome(&board, &mut placed, time))
    }

    /// `repeats` runs of `time_s`, each with its own parts, on all cores.
    pub fn repeated(&self) -> Result<Repeated, String> {
        let runs = crate::analysis::on_all_cores(self.repeats, |i| self.quick(self.seed + i as u64, self.time));
        let runs = runs.into_iter().collect::<Result<Vec<_>, _>>()?;
        let of = |f: &dyn Fn(&Outcome) -> f64| mean_and_half_width(&runs.iter().map(f).collect::<Vec<_>>());
        let (loss, picks_per_min) = (of(&Outcome::loss), of(&Outcome::picks_per_min));
        Ok(Repeated { runs, loss, picks_per_min })
    }

    /// Whether the file asks for a line to be sized (`[size]`).
    pub fn sizes(&self) -> bool {
        self.sizing.is_some()
    }

    /// Every number of machines, spacing and belt speed of `[size]`, each worked out over three runs of ten minutes; and the
    /// file of the line with the fewest machines (then the least loss) that loses at most `max_loss`, `None` where none
    /// does. More machines than the file has are its machines over again, each round `spacing_m` further along; the belt
    /// is made as long as they need.
    pub fn size(&self, resolve: Resolve) -> Result<(Vec<Tried>, Option<String>), String> {
        let sizing = self.sizing.as_ref().ok_or("size: missing")?;
        let mut lines: Vec<(Tried, Line)> = Vec::new();
        for machines in sizing.machines[0]..=sizing.machines[1] {
            // The spacing says nothing where every machine stands where the file has it.
            let spacings = if machines <= self.machines.len() { &sizing.spacing[..1] } else { &sizing.spacing[..] };
            for &spacing in spacings {
                for &speed in &sizing.speed {
                    crate::analysis::check_cancelled();
                    let line = self.with(machines, spacing, speed, resolve)?;
                    lines.push((Tried { machines, spacing, speed, loss: None, busy: 0.0 }, line));
                }
            }
        }
        let losses = crate::analysis::on_all_cores(lines.len(), |i| {
            let runs: Result<Vec<Outcome>, String> = (0..3).map(|s| lines[i].1.quick(self.seed + s, 600.0)).collect();
            runs.ok().map(|runs| {
                let busy = runs.iter().flat_map(|r| &r.machines).map(|m| m.busy);
                let count = (3 * runs[0].machines.len()) as f64;
                (mean_and_half_width(&runs.iter().map(Outcome::loss).collect::<Vec<_>>()), busy.sum::<f64>() / count)
            })
        });
        for ((tried, _), found) in lines.iter_mut().zip(losses) {
            if let Some((loss, busy)) = found {
                (tried.loss, tried.busy) = (Some(loss), busy);
            }
        }
        let good = lines.iter().filter(|(t, _)| t.loss.is_some_and(|l| l[0] <= sizing.max_loss));
        let loss = |t: &Tried| t.loss.map_or(1.0, |l| l[0]);
        let best = good.min_by(|(a, _), (b, _)| a.machines.cmp(&b.machines).then(loss(a).total_cmp(&loss(b))));
        let text = best.map(|(_, line)| toml::to_string(&line.table).map_err(|e| e.to_string())).transpose()?;
        Ok((lines.into_iter().map(|(t, _)| t).collect(), text))
    }

    /// This line with so many machines, further rounds of them each `spacing` further along, and its first belt at `speed`.
    fn with(&self, count: usize, spacing: f64, speed: f64, resolve: Resolve) -> Result<Line, String> {
        let mut table = self.table.clone();
        table.remove("size");
        let list = table.get("machine").and_then(|m| m.as_array()).cloned().unwrap_or_default();
        let many = list.len();
        let mut longest = 0.0f64;
        let machines = (0..count)
            .map(|i| {
                let mut one = list[i % many].as_table().cloned().unwrap_or_default();
                let round = (i / many) as f64;
                if round > 0.0 {
                    let name = one.get("name").and_then(|n| n.as_str()).unwrap_or_default().to_string();
                    one.insert("name".into(), toml::Value::String(format!("{name} {}", i / many + 1)));
                    let at = one.get("at_m").and_then(number).unwrap_or(0.0) + round * spacing;
                    one.insert("at_m".into(), toml::Value::Float(at));
                    longest = longest.max(round * spacing);
                }
                toml::Value::Table(one)
            })
            .collect();
        table.insert("machine".into(), toml::Value::Array(machines));
        if let Some(belts) = table.get_mut("belt").and_then(|b| b.as_array_mut()) {
            for (i, belt) in belts.iter_mut().filter_map(|b| b.as_table_mut()).enumerate() {
                if i == 0 {
                    belt.insert("speed_m_s".into(), toml::Value::Float(speed));
                }
                belt.insert("length_m".into(), toml::Value::Float(self.belts[i].length + longest));
            }
        }
        // A zone of machines that are not there any more is none.
        if count < many {
            table.remove("zone");
        }
        Self::read(table, resolve)
    }
}

/// The mean, and half the width of its 95 % confidence interval (Student's t; 0 for a single value).
fn mean_and_half_width(values: &[f64]) -> [f64; 2] {
    // t for 1 to 30 degrees of freedom, two-sided 95 %; beyond, the normal distribution's within 2 %.
    const T: [f64; 30] = [
        12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160, 2.145, 2.131,
        2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042,
    ];
    let n = values.len() as f64;
    let mean = values.iter().sum::<f64>() / n;
    if values.len() < 2 {
        return [mean, 0.0];
    }
    let variance = values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (n - 1.0);
    [mean, T.get(values.len() - 2).copied().unwrap_or(2.0) * (variance / n).sqrt()]
}

/// A machine where it stands in the line.
struct Placed {
    sim: Sim,
    /// Its conveyor on the line's belt: for the quick way; the full simulation's controller gets a copy.
    conveyor: Conveyor,
    start: Vec<f64>,
    /// 1, or -1 for a machine turned by half a turn; and where its scene's zero lies.
    sign: f64,
    shift: [f64; 3],
}

impl Placed {
    fn new(line: &Line, station: &Station, seed: u64) -> Result<Self, String> {
        let refused = |e: ConfigError| format!("{}: {}", e.key(), e.detail());
        let (entry, cfg, belt) = (station.entry, &station.config, &line.belts[station.belt]);
        let start = crate::sim::start_pose(cfg, (entry.build)(cfg).map_err(refused)?.as_ref()).map_err(refused)?;
        let sim = Sim::new(entry, cfg).map_err(refused)?;
        let machine = sim.machine.as_ref();
        let mut conveyor = sim.control.conveyor().ok_or("its config has no [conveyor]")?.0.clone();
        if station.turned {
            // The same strip of the belt from the other side: it comes in where it went out.
            let end = conveyor.origin.iter().zip(&conveyor.direction).map(|(o, d)| o + d * conveyor.length);
            conveyor.origin = end.collect();
            conveyor.direction.iter_mut().for_each(|d| *d = -*d);
            conveyor.window = [conveyor.length - conveyor.window[1], conveyor.length - conveyor.window[0]];
        }
        let seen = |pose: &[f64]| machine.scene_point(pose).ok_or("its place in the 3D view is not known");
        let origin = seen(&conveyor.origin)?;
        // Which way the scene goes for a small step along the belt and along each axis.
        let step = |by: &dyn Fn(usize) -> f64| -> Result<[f64; 3], String> {
            let pose: Vec<f64> = conveyor.origin.iter().enumerate().map(|(i, o)| o + 1e-3 * by(i)).collect();
            let to = seen(&pose)?;
            Ok(std::array::from_fn(|i| (to[i] - origin[i]) / 1e-3))
        };
        let along = step(&|i| conveyor.direction[i])?;
        let sign = along[0].signum();
        if along[1].abs() + along[2].abs() + (along[0].abs() - 1.0).abs() > 1e-6 {
            return Err("its conveyor does not run along the x axis of the 3D view".into());
        }
        let shift = [belt.start[0] + station.at, belt.start[1] - sign * origin[1], belt.start[2] - origin[2]];
        conveyor.at = station.at + sign * origin[0];
        if conveyor.at + conveyor.window[0] < 0.0 || conveyor.at + conveyor.window[1] > belt.length {
            return Err(format!(
                "its window, {:.3} to {:.3} m along the belt, is not on it",
                conveyor.at + conveyor.window[0],
                conveyor.at + conveyor.window[1]
            ));
        }
        // A part lies beside the middle and turned the same for every machine: each axis takes its share of it.
        let axes = machine.axes();
        let (mut spread, mut camera, mut channels) = (Vec::new(), Vec::new(), Vec::new());
        for (i, axis) in axes.iter().enumerate() {
            let moves = step(&|k| if k == i { 1.0 } else { 0.0 })?;
            let rotary = axis.unit != "m";
            let main = (0..3).find(|k| !rotary && moves[*k].abs() > 0.5);
            spread.push(match main {
                Some(1) => belt.lateral * sign * moves[1].signum(),
                None if rotary => belt.turn,
                _ => 0.0,
            });
            camera.push(match main {
                Some(k) if k < 2 => belt.camera * sign * moves[k].signum(),
                _ => 0.0,
            });
            channels.push(main.unwrap_or(3) as u64);
        }
        if (belt.lateral > 0.0 && !channels.contains(&1)) || (belt.turn > 0.0 && !channels.contains(&3)) {
            return Err("it has no axis for the parts that lie beside the belt's middle or turned".into());
        }
        for (_, place) in &station.places {
            if place.len() != axes.len() || !crate::control::in_range(machine, place) {
                return Err("places: a pose within its range, one value per axis".into());
            }
        }
        let mean = 60.0 / belt.parts_per_min;
        let kinds = belt.kinds.iter().map(|(name, share)| Kind { name: name.clone(), share: *share, place: vec![] });
        let random = belt.random.then_some([mean, belt.min_spacing / belt.speed]);
        let source = PartSource::new(seed, random, spread, camera, kinds.collect()).on(channels);
        (conveyor.speed, conveyor.ramp, conveyor.source) = (belt.speed, belt.ramp, Some(source));
        (conveyor.pitch, conveyor.arrivals) = (mean, vec![0.0]);
        Ok(Self { conveyor, start, sign, shift, sim })
    }

    /// A point of its scene in the line.
    fn out(&self, p: [f64; 3]) -> [f64; 3] {
        [self.sign * p[0] + self.shift[0], self.sign * p[1] + self.shift[1], p[2] + self.shift[2]]
    }

    /// A point of the line in its scene.
    fn back(&self, p: [f64; 3]) -> [f64; 3] {
        [self.sign * (p[0] - self.shift[0]), self.sign * (p[1] - self.shift[1]), p[2] - self.shift[2]]
    }

    /// Where it stands between two passes: at its start, and above every place.
    fn rests(&self, station: &Station) -> Vec<Vec<f64>> {
        let above = |place: &[f64]| place.iter().zip(&self.conveyor.lift).map(|(p, l)| p + l).collect();
        let mut rests = vec![self.start.clone(), above(&self.conveyor.place)];
        if !station.places.is_empty() {
            rests.truncate(1);
            rests.extend(station.places.iter().map(|(_, place)| above(place)));
        }
        rests
    }

    fn reaches(&self, room: &Aabb, pose: &[f64]) -> bool {
        let machine = self.sim.machine.as_ref();
        let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
        machine.equilibrium(pose, &mut state, &mut torque);
        Bodies::of(machine, &state).gap(room).is_some_and(|g| g.2 < 0.0)
    }

    /// Its moving parts where they are in the line.
    fn bodies(&self) -> Bodies {
        let own = Bodies::of(self.sim.machine.as_ref(), &self.sim.state);
        Bodies {
            boxes: own.boxes.iter().map(|b| Aabb { centre: self.out(b.centre), size: b.size }).collect(),
            capsules: own
                .capsules
                .iter()
                .map(|c| Capsule { from: self.out(c.from), to: self.out(c.to), radius: c.radius })
                .collect(),
        }
    }
}

/// The clearance between two machines, m (negative in an overlap); infinite where one has no parts.
fn between(a: &Bodies, b: &Bodies) -> f64 {
    let boxes = b.boxes.iter().filter_map(|other| a.gap(other)).map(|g| g.2);
    let capsules = b.capsules.iter().flat_map(|c| {
        let boxes = a.boxes.iter().map(|other| c.gap(other).2);
        boxes.chain(a.capsules.iter().map(|other| c.gap_capsule(other)))
    });
    boxes.chain(capsules).fold(f64::INFINITY, f64::min)
}

/// The least clearance between two neighbours so far: m, which two, and when.
#[derive(Debug, Clone, PartialEq)]
pub struct Nearest {
    pub clearance: f64,
    pub machines: [usize; 2],
    pub time: f64,
}

/// The line with every machine simulated in full, all in step.
pub struct Running {
    line: Line,
    placed: Vec<Placed>,
    board: Arc<Mutex<Board>>,
    /// Per belt a conveyor that only tells where its parts are.
    clocks: Vec<Conveyor>,
    ticks: u64,
    pub nearest: Option<Nearest>,
    /// Per machine and motor the torque's square summed over the ticks, and its peak, N m.
    torque: Vec<Vec<[f64; 2]>>,
}

/// How often the machines look at each other's parts and are compared, s.
const TICK: f64 = 1e-3;

/// The most machines a line has.
const MOST_MACHINES: usize = 50;

impl Running {
    pub fn new(line: &Line, seed: u64) -> Result<Self, String> {
        let (mut placed, board) = line.set_up(seed)?;
        let clock = |b: usize| {
            let first = line.machines.iter().position(|m| m.belt == b).unwrap_or(0);
            Conveyor { at: 0.0, seat: None, ..placed[first].conveyor.clone() }
        };
        let clocks = (0..line.belts.len()).map(clock).collect();
        for p in &mut placed {
            if let Some(conveyor) = p.sim.control.conveyor_mut() {
                *conveyor = p.conveyor.clone();
            }
            p.sim.command(crate::Command::StartCycle).map_err(|e| format!("{e:?}"))?;
        }
        let torque = placed.iter().map(|p| vec![[0.0; 2]; p.sim.torque.len()]).collect();
        Ok(Self { line: line.clone(), placed, board, clocks, ticks: 0, nearest: None, torque })
    }

    pub fn time(&self) -> f64 {
        self.ticks as f64 * TICK
    }

    /// On by a millisecond, the machines in their order along the belts.
    pub fn step(&mut self) {
        crate::analysis::check_cancelled();
        self.ticks += 1;
        let time = self.time();
        for (p, torque) in self.placed.iter_mut().zip(&mut self.torque) {
            while p.sim.time() < time - 1e-9 {
                p.sim.step();
            }
            for (sum, t) in torque.iter_mut().zip(&p.sim.torque) {
                *sum = [sum[0] + t * t, sum[1].max(t.abs())];
            }
        }
        // shortcut: neighbours are looked at every 5 ms, some millimetres apart at the speeds of these machines; every
        // millisecond where a contact has to be timed.
        if self.ticks.is_multiple_of(5) {
            let bodies: Vec<Bodies> = self.placed.iter().map(Placed::bodies).collect();
            for a in 0..bodies.len() {
                for b in a + 1..bodies.len() {
                    let clearance = between(&bodies[a], &bodies[b]);
                    if clearance < self.nearest.as_ref().map_or(f64::INFINITY, |n| n.clearance) {
                        self.nearest = Some(Nearest { clearance, machines: [a, b], time });
                    }
                }
            }
        }
    }

    /// What the line came to so far.
    pub fn outcome(&mut self) -> Outcome {
        let time = self.time();
        self.line.outcome(&self.board, &mut self.placed, time)
    }

    /// Per machine the first drive that tripped, and per motor the root mean square and the peak of its torque, N m.
    pub fn loads(&self) -> Vec<(Option<String>, Vec<[f64; 2]>)> {
        let ticks = self.ticks.max(1) as f64;
        let of = |(p, torque): (&Placed, &Vec<[f64; 2]>)| {
            let motors = p.sim.machine.motors();
            let tripped = p.sim.control.fault.as_ref().map(|f| motors[f.drive].id.to_string());
            (tripped, torque.iter().map(|[sum, peak]| [(sum / ticks).sqrt(), *peak]).collect())
        };
        self.placed.iter().zip(&self.torque).map(of).collect()
    }

    /// What the machines kept from each other and how hard their motors worked, in sentences.
    pub fn sentences(&self, tr: &sim_core::Translations) -> Vec<String> {
        let name = |m: usize| &self.line.machines[m].name;
        let mut out = Vec::new();
        if let Some(n) = &self.nearest {
            let which = format!(
                "{} / {}: {:.0} mm ({:.2} s)",
                name(n.machines[0]),
                name(n.machines[1]),
                1e3 * n.clearance,
                n.time
            );
            out.push(tr.tr_arg(if n.clearance > 0.0 { "line-clearance" } else { "line-contact" }, &which));
        }
        for (m, (tripped, torques)) in self.loads().into_iter().enumerate() {
            let motors = self.placed[m].sim.machine.motors();
            let of = |(k, [rms, peak]): (usize, &[f64; 2])| format!("{} {rms:.2} / {peak:.2}", motors[k].id);
            let list: Vec<String> = torques.iter().enumerate().map(of).collect();
            out.push(tr.tr_arg("line-torque", &format!("{}: {}", name(m), list.join(", "))));
            if let Some(motor) = tripped {
                out.push(tr.tr_arg("line-tripped", &format!("{} ({motor})", name(m))));
            }
        }
        out
    }

    /// The whole line as one picture: the machines where they stand, the belts with their parts, and the zones as boxes.
    pub fn scene(&mut self) -> Scene {
        let mut all = Scene::default();
        for p in &self.placed {
            let mut own = Scene::default();
            p.sim.scene(&mut own);
            for part in &mut own.parts {
                part.pos = p.out(part.pos);
                match &mut part.shape {
                    Shape::Segment { to, .. } => *to = p.out(*to),
                    // Half a turn about z takes an angle from +x towards +z to one from -x; a part laid flat turns about z
                    // itself and looks the same.
                    _ if p.sign < 0.0 && !part.flat => part.angle = -part.angle,
                    _ => {}
                }
            }
            for arrow in &mut own.arrows {
                arrow.pos = p.out(arrow.pos);
                (arrow.force[0], arrow.force[1]) = (p.sign * arrow.force[0], p.sign * arrow.force[1]);
            }
            own.labels.iter_mut().for_each(|label| label.pos = p.out(label.pos));
            all.parts.append(&mut own.parts);
            all.arrows.append(&mut own.arrows);
            all.labels.append(&mut own.labels);
        }
        let time = self.time();
        let board = self.board.lock().unwrap_or_else(|e| e.into_inner());
        for (b, (belt, clock)) in self.line.belts.iter().zip(&mut self.clocks).enumerate() {
            let end = [belt.start[0] + belt.length, belt.start[1], belt.start[2]];
            crate::sim::draw_belt(&mut all, belt.start, end, clock.belt(time));
            let oldest = board.settled(b).0.saturating_sub(1000);
            for k in oldest.. {
                if let Some(source) = &mut clock.source {
                    source.ahead(oldest, k + 1);
                }
                if clock.arrival(k) > time {
                    break;
                }
                let along = clock.position(k, time);
                if along > belt.length || board.gripped(b, k).is_some_and(|at| at <= time) {
                    continue;
                }
                let source = clock.source.as_ref();
                let beside = source.map_or(0.0, |s| s.beside(k));
                let kind = source.and_then(|s| s.kind_number(k));
                let at = [belt.start[0] + along, belt.start[1] + beside, belt.start[2]];
                all.parts.push(crate::sim::belt_part(at, kind.unwrap_or(0)));
            }
        }
        let zone = |z: &Zone| Obstacle { name: z.name.clone(), aabb: z.room, ..Default::default() };
        all.obstacles = self.line.zones.iter().map(zone).collect();
        all
    }
}
