//! `cell`: several robots that stand in one space and run their cycles at the same time. Each cycle is simulated once, as it
//! repeats, with the machine's own bodies (`collision::Bodies`) every millisecond; then the cycles run side by side, each
//! robot placed by its base, and wait for each other at the zones only one robot may be in at a time.
//!
//! A robot asks for a zone where it stands still outside every zone it shares, for all the zones it passes until it next
//! stands so: it never holds one while it waits for another, so no two robots can wait for each other for good. Those that
//! asked first go first. A zone is free again once the robot's last body has left it.
//!
//! The clearance is that of the bodies the machines report as able to hit something, their links included. A box of a robot turned by other than
//! quarter turns is taken as the least upright box around it, so that the clearance is at most the true one.

use crate::collision::{Bodies, Body};
use crate::finding::{Finding, Findings};
use crate::line::{Read, Resolve, number, tables};
use crate::report::Plot;
use crate::stop;
use sim_core::{Aabb, Capsule, Config, ConfigError, MachineEntry};

/// How often the bodies are looked at, s.
const TICK: f64 = 1e-3;
const MOST_ROBOTS: usize = 20;

#[derive(Clone)]
pub struct Robot {
    pub name: String,
    pub entry: &'static MachineEntry,
    pub config: Config,
    /// Where the zero of its scene stands, and how far it is turned about z, rad.
    pub base: [f64; 3],
    pub turn: f64,
    /// When it starts its first cycle, s.
    pub start: f64,
}

/// A room only one of its robots may be in at a time.
#[derive(Debug, Clone, PartialEq)]
pub struct Zone {
    pub name: String,
    pub room: Aabb,
    pub robots: Vec<usize>,
}

#[derive(Clone)]
pub struct Cell {
    pub robots: Vec<Robot>,
    pub zones: Vec<Zone>,
    pub time: f64,
    pub min_clearance: f64,
}

/// One robot's cycle as it repeats, a frame per tick.
#[derive(Debug, Clone, Default)]
struct Cycle {
    frames: Vec<Bodies>,
    /// Whether its setpoint stands still there.
    still: Vec<bool>,
}

/// A stretch of a cycle that needs zones, from the frame it stands still outside all of them: which, and the frame after
/// which each is free again.
#[derive(Debug, Clone, PartialEq)]
struct Visit {
    from: usize,
    zones: Vec<(usize, usize)>,
}

/// How a run went.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Outcome {
    /// Per robot: how long its cycle takes alone, how many it finished, when the last of them ended (from its start), s.
    pub alone: Vec<f64>,
    pub passes: Vec<u64>,
    pub busy: Vec<f64>,
    /// Per robot and zone how long it waited for it in those cycles, s.
    pub waited: Vec<Vec<f64>>,
    /// The least clearance between two robots, m, with the time, the robots and the bodies.
    pub nearest: Option<Nearest>,
    /// The clearance over time, thinned.
    pub clearance: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Nearest {
    pub clearance: f64,
    pub time: f64,
    pub robots: [usize; 2],
    pub bodies: [Body; 2],
}

impl Cell {
    /// A cell file (TOML): `time_s`, `min_clearance_m`; `[[robot]]` with `name`, `machine`, `config`, `set`, `base_m`,
    /// `turn_deg`, `start_s`; `[[zone]]` with `name`, `centre_m`, `size_m`, `robots`. The error names the key.
    pub fn parse(text: &str, resolve: Resolve) -> Result<Self, String> {
        let table: toml::Table = text.parse().map_err(|e: toml::de::Error| e.to_string())?;
        let top = Read { name: "cell".into(), table: &table };
        top.only(&["time_s", "min_clearance_m", "robot", "zone"])?;
        let mut robots: Vec<Robot> = Vec::new();
        for r in tables(&table, "robot")? {
            r.only(&["name", "machine", "config", "set", "base_m", "turn_deg", "start_s"])?;
            let set = match r.table.get("set") {
                None => Vec::new(),
                Some(v) => {
                    let texts = v.as_array().and_then(|a| a.iter().map(|s| s.as_str().map(String::from)).collect());
                    texts.ok_or(format!("{}.set: a list of texts", r.name))?
                }
            };
            let file = r.table.contains_key("config").then(|| r.text("config")).transpose()?;
            let (entry, config) = resolve(r.text("machine")?, file, &set).map_err(|e| format!("{}: {e}", r.name))?;
            let name: String = r.text("name")?.into();
            if robots.iter().any(|other| other.name == name) {
                return Err(format!("{}.name: twice", r.name));
            }
            let turn = r.table.get("turn_deg").map_or(Some(0.0), number);
            let turn = turn.ok_or(format!("{}.turn_deg: a number", r.name))?.to_radians();
            let start = r.at_least("start_s", Some(0.0), 0.0)?;
            robots.push(Robot { name, entry, config, base: r.point("base_m")?, turn, start });
        }
        if !(2..=MOST_ROBOTS).contains(&robots.len()) {
            return Err(format!("robot: 2 to {MOST_ROBOTS}"));
        }
        let mut zones = Vec::new();
        for z in tables(&table, "zone")? {
            z.only(&["name", "centre_m", "size_m", "robots"])?;
            let size = z.point("size_m")?;
            if size.iter().any(|s| *s <= 0.0) {
                return Err(format!("{}.size_m: above 0", z.name));
            }
            let wrong = || format!("{}.robots: names of at least two robots", z.name);
            let names = z.table.get("robots").and_then(|v| v.as_array()).ok_or_else(wrong)?;
            let place = |n: &toml::Value| robots.iter().position(|r| Some(r.name.as_str()) == n.as_str());
            let among: Vec<usize> = names.iter().map(place).collect::<Option<_>>().ok_or_else(wrong)?;
            if among.len() < 2 {
                return Err(wrong());
            }
            zones.push(Zone {
                name: z.text("name")?.into(),
                room: Aabb { centre: z.point("centre_m")?, size },
                robots: among,
            });
        }
        let time = top.above("time_s", Some(60.0))?;
        if time > 3600.0 {
            return Err("time_s: at most 3600".into());
        }
        Ok(Self { robots, zones, time, min_clearance: top.at_least("min_clearance_m", Some(0.0), 0.0)? })
    }

    /// Simulates every robot's cycle and lets them run side by side for `time`.
    pub fn run(&self) -> Result<Outcome, String> {
        let cycles = crate::analysis::on_all_cores(self.robots.len(), |i| {
            let r = &self.robots[i];
            r.cycle().map_err(|e| format!("{}: {}: {}", r.name, e.key(), e.detail()))
        });
        self.side_by_side(cycles.into_iter().collect::<Result<_, _>>()?)
    }

    /// The zones each stretch of `cycle` needs (see `Visit`), `cycle` turned to begin where it stands outside all of them, and
    /// the frame its own beginning is now at.
    fn visits(&self, robot: usize, cycle: &mut Cycle) -> Result<(Vec<Visit>, usize), String> {
        let n = cycle.frames.len();
        let shared: Vec<usize> = (0..self.zones.len()).filter(|z| self.zones[*z].robots.contains(&robot)).collect();
        let reaches = |frame: &Bodies, z: usize| frame.gap(&self.zones[z].room).is_some_and(|g| g.2 < 0.0);
        let inside: Vec<Vec<usize>> =
            cycle.frames.iter().map(|f| shared.iter().copied().filter(|z| reaches(f, *z)).collect()).collect();
        if inside.iter().all(Vec::is_empty) {
            return Ok((Vec::new(), 0));
        }
        let clear = |i: usize| cycle.still[i] && inside[i].is_empty();
        let Some(first) = (0..n).find(|i| clear(*i) && !clear((i + 1) % n)) else {
            let zone = &self.zones[*inside.iter().flatten().next().unwrap_or(&0)].name;
            return Err(format!(
                "{}: never stands still outside the zone {zone}, so it cannot wait",
                self.robots[robot].name
            ));
        };
        cycle.frames.rotate_left(first);
        cycle.still.rotate_left(first);
        let mut inside = inside;
        inside.rotate_left(first);
        let mut out: Vec<Visit> = Vec::new();
        let mut from = 0;
        for i in 0..n {
            if cycle.still[i] && inside[i].is_empty() {
                from = i;
            }
            for z in &inside[i] {
                if out.last().is_none_or(|v| v.from != from) {
                    out.push(Visit { from, zones: Vec::new() });
                }
                let zones = &mut out.last_mut().expect("just there").zones;
                match zones.iter_mut().find(|(zone, _)| zone == z) {
                    Some((_, last)) => *last = i,
                    None => zones.push((*z, i)),
                }
            }
        }
        Ok((out, (n - first) % n))
    }

    fn side_by_side(&self, mut cycles: Vec<Cycle>) -> Result<Outcome, String> {
        let n = cycles.len();
        let found: Vec<(Vec<Visit>, usize)> =
            cycles.iter_mut().enumerate().map(|(i, c)| self.visits(i, c)).collect::<Result<_, _>>()?;
        let (visits, begin): (Vec<Vec<Visit>>, Vec<usize>) = found.into_iter().unzip();
        let mut out = Outcome {
            alone: cycles.iter().map(|c| c.frames.len() as f64 * TICK).collect(),
            passes: vec![0; n],
            busy: vec![0.0; n],
            waited: vec![vec![0.0; self.zones.len()]; n],
            ..Outcome::default()
        };
        let mut at = begin.clone();
        let mut owner: Vec<Option<usize>> = vec![None; self.zones.len()];
        // One whose cycle begins on its way through a zone has it from the start.
        for (i, visits) in visits.iter().enumerate() {
            for v in visits.iter().filter(|v| v.from < at[i]) {
                for (z, _) in v.zones.iter().filter(|(_, last)| *last >= at[i]) {
                    if owner[*z].replace(i).is_some() {
                        let (robot, zone) = (&self.robots[i].name, &self.zones[*z].name);
                        return Err(format!("{robot}: begins its cycle in the zone {zone}, as another robot does"));
                    }
                }
            }
        }
        // Who waits, longest first, and for which of its visits.
        let mut queue: Vec<(usize, usize)> = Vec::new();
        let ticks = (self.time / TICK).round() as u64;
        let stride = (ticks / 2000).max(1);
        let starts: Vec<u64> = self.robots.iter().map(|r| (r.start / TICK).round() as u64).collect();
        let mut shown = f64::INFINITY;
        // What a robot waited in the cycle it is in.
        let mut pending = out.waited.clone();
        for tick in 0..ticks {
            if tick % 1024 == 0 {
                crate::analysis::check_cancelled();
            }
            for i in (0..n).filter(|i| tick >= starts[*i]) {
                if let Some(v) = visits[i].iter().position(|v| v.from == at[i]).filter(|v| !queue.contains(&(i, *v))) {
                    queue.push((i, v));
                }
            }
            // In turn: one that waits longer keeps its zones from the ones after it, so that nobody waits for good.
            let mut kept: Vec<usize> = Vec::new();
            queue.retain(|&(i, v)| {
                let wants = &visits[i][v].zones;
                let taken = wants.iter().find(|(z, _)| owner[*z].is_some_and(|o| o != i) || kept.contains(z));
                if let Some((z, _)) = taken {
                    pending[i][*z] += TICK;
                    kept.extend(wants.iter().map(|w| w.0));
                    return true;
                }
                wants.iter().for_each(|(z, _)| owner[*z] = Some(i));
                false
            });
            let time = tick as f64 * TICK;
            for i in 0..n {
                for j in 0..i {
                    let best = out.nearest.as_ref().map_or(f64::INFINITY, |b| b.clearance);
                    let (a, b) = (&cycles[j].frames[at[j]], &cycles[i].frames[at[i]]);
                    let Some((clearance, bodies)) = between(a, b) else { continue };
                    shown = shown.min(clearance);
                    if clearance < best {
                        out.nearest = Some(Nearest { clearance, time, robots: [j, i], bodies });
                    }
                }
            }
            if tick % stride == stride - 1 && shown.is_finite() {
                out.clearance.push([time, std::mem::replace(&mut shown, f64::INFINITY)]);
            }
            for i in 0..n {
                if tick < starts[i] || queue.iter().any(|q| q.0 == i) {
                    continue;
                }
                for v in &visits[i] {
                    for (z, last) in &v.zones {
                        if *last == at[i] && owner[*z] == Some(i) {
                            owner[*z] = None;
                        }
                    }
                }
                at[i] += 1;
                if at[i] == cycles[i].frames.len() {
                    at[i] = 0;
                }
                if at[i] == begin[i] {
                    out.passes[i] += 1;
                    pending[i].iter_mut().zip(&mut out.waited[i]).for_each(|(p, w)| *w += std::mem::take(p));
                    out.busy[i] = (tick + 1 - starts[i]) as f64 * TICK;
                }
            }
        }
        Ok(out)
    }

    /// The run as rows, for every front end.
    pub fn study(&self) -> Result<Findings, String> {
        let done = self.run()?;
        let mut found = Findings::new("cell-title");
        for (i, r) in self.robots.iter().enumerate() {
            found.rows.push(Finding::new("cell_cycle_alone", r.name.as_str(), done.alone[i], "s"));
            if done.passes[i] == 0 {
                found.note("cell-no-pass", r.name.as_str());
                continue;
            }
            let passes = done.passes[i] as f64;
            found.rows.push(Finding::new("cell_cycle", r.name.as_str(), done.busy[i] / passes, "s"));
            for (z, zone) in self.zones.iter().enumerate().filter(|(_, zone)| zone.robots.contains(&i)) {
                let of = format!("{}: {}", r.name, zone.name);
                found.rows.push(Finding::new("cell_wait", of, done.waited[i][z] / passes, "s"));
            }
        }
        if let Some(n) = &done.nearest {
            let of = n.robots.map(|r| self.robots[r].name.as_str()).join(" / ");
            for (robot, body) in n.robots.iter().zip(n.bodies) {
                let (key, i) = match body {
                    Body::Box(i) => ("cell-nearest-box", i),
                    Body::Capsule(i) => ("cell-nearest-capsule", i),
                };
                found.note(key, format!("{}, {}", self.robots[*robot].name, i + 1));
            }
            found.rows.push(Finding::new("cell_clearance", of.as_str(), n.clearance, "m").at_least(self.min_clearance));
            // Touching is no clearance, whatever the file asks for.
            if n.clearance <= 0.0 {
                found.rows.last_mut().expect("just pushed").ok = Some(false);
            }
            found.rows.push(Finding::new("cell_clearance_time", of, n.time, "s"));
        } else {
            found.note("cell-no-bodies", "");
        }
        found.note("cell-timing", format!("{} s", self.time));
        found.note("cell-bodies", "");
        found.plots.push(Plot {
            title: "cell-title".into(),
            x_label: "t [s]".into(),
            y_label: "d [m]".into(),
            series: vec![("finding-cell-clearance".into(), done.clearance, false)],
        });
        Ok(found)
    }
}

impl Robot {
    /// Its second pass, which starts where the first ended, so that it repeats.
    fn cycle(&self) -> Result<Cycle, ConfigError> {
        let other = ["conveyor", "path"].into_iter().find(|key| self.config.get(key).is_ok());
        if let Some(key) = other {
            return Err(ConfigError::Part("cell-only-cycles", key.into()));
        }
        let mut sim = stop::started(self.entry, &self.config)?;
        let every = (TICK / sim.dt).round().max(1.0) as u64;
        let mut out = Cycle::default();
        while sim.control.cycle_passes() < 3 {
            let on = sim.control.enabled() && sim.control.fault.is_none() && sim.control.busy();
            if !on || sim.time() > crate::analysis::LONGEST_RUN_S {
                return Err(ConfigError::Part("cell-cycle-stops", format!("{:.3} s", sim.time())));
            }
            sim.step();
            if sim.control.cycle_passes() == 2 && sim.step % every == 0 {
                crate::analysis::check_cancelled();
                // With the links an arm has checked against itself alone.
                let capsules = sim.machine.self_collision_capsules(&sim.state);
                let boxes = sim.machine.collision_bodies(&sim.state);
                out.frames.push(self.placed(Bodies { boxes, capsules }));
                out.still.push(sim.control.planned_rates().0.iter().all(|v| *v == 0.0));
            }
        }
        Ok(out)
    }

    /// The bodies where the robot stands.
    fn placed(&self, bodies: Bodies) -> Bodies {
        // (A quarter turn's cosine is 6e-17, which is to widen nothing.)
        let exact = |v: f64| if v.abs() < 1e-12 { 0.0 } else { v };
        let (s, c) = (exact(self.turn.sin()), exact(self.turn.cos()));
        let to =
            |p: [f64; 3]| [self.base[0] + c * p[0] - s * p[1], self.base[1] + s * p[0] + c * p[1], self.base[2] + p[2]];
        let round = |b: Aabb| {
            let [x, y, z] = b.size;
            let size = [c.abs() * x + s.abs() * y, s.abs() * x + c.abs() * y, z];
            Aabb { centre: to(b.centre), size }
        };
        Bodies {
            boxes: bodies.boxes.into_iter().map(round).collect(),
            capsules: bodies.capsules.into_iter().map(|b| Capsule { from: to(b.from), to: to(b.to), ..b }).collect(),
        }
    }
}

/// The least clearance between the bodies of two robots and which two.
fn between(a: &Bodies, b: &Bodies) -> Option<(f64, [Body; 2])> {
    let (mut best, mut which) = (f64::INFINITY, [Body::Box(0); 2]);
    let mut take = |gap: f64, pair: [Body; 2]| {
        if gap < best {
            (best, which) = (gap, pair);
        }
    };
    for (i, x) in a.boxes.iter().enumerate() {
        b.boxes.iter().enumerate().for_each(|(j, y)| take(x.gap(y).2, [Body::Box(i), Body::Box(j)]));
        b.capsules.iter().enumerate().for_each(|(j, y)| take(y.gap(x).2, [Body::Box(i), Body::Capsule(j)]));
    }
    for (i, x) in a.capsules.iter().enumerate() {
        b.boxes.iter().enumerate().for_each(|(j, y)| take(x.gap(y).2, [Body::Capsule(i), Body::Box(j)]));
        b.capsules.iter().enumerate().for_each(|(j, y)| take(x.gap_capsule(y), [Body::Capsule(i), Body::Capsule(j)]));
    }
    best.is_finite().then_some((best, which))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cube of 0.1 m whose middle is at x = `way(tick)`, standing still where the way does.
    fn cycle(ticks: usize, way: impl Fn(usize) -> f64) -> Cycle {
        let cube =
            |x: f64| Bodies { boxes: vec![Aabb { centre: [x, 0.0, 0.0], size: [0.1; 3] }], capsules: Vec::new() };
        Cycle {
            frames: (0..ticks).map(|k| cube(way(k))).collect(),
            still: (0..ticks).map(|k| way(k) == way((k + 1) % ticks)).collect(),
        }
    }

    fn cell(robots: usize, zones: &[(f64, f64)]) -> Cell {
        static ENTRY: std::sync::OnceLock<MachineEntry> = std::sync::OnceLock::new();
        let entry = ENTRY.get_or_init(|| MachineEntry {
            id: "none",
            key: "none",
            default_config: "",
            i18n: &[],
            simple: "",
            design: "",
            suite_configs: Vec::new,
            build: |_| Err(ConfigError::Missing("none".into())),
        });
        let robot = |i: usize| Robot {
            name: format!("r{i}"),
            entry,
            config: Config::parse("format_version = 1").unwrap(),
            base: [0.0; 3],
            turn: 0.0,
            start: 0.0,
        };
        let zone = |(k, &(from, to)): (usize, &(f64, f64))| Zone {
            name: format!("z{k}"),
            room: Aabb { centre: [(from + to) / 2.0, 0.0, 0.0], size: [to - from, 1.0, 1.0] },
            robots: (0..robots).collect(),
        };
        Cell {
            robots: (0..robots).map(robot).collect(),
            zones: zones.iter().enumerate().map(zone).collect(),
            time: 1.2,
            min_clearance: 0.0,
        }
    }

    /// Rests `rest` ticks at `home`, goes to x = 0 in 10 ticks, stays 100 and goes back in 10.
    fn visitor(rest: usize, home: f64) -> Cycle {
        cycle(rest + 120, move |k| match k {
            k if k < rest => home,
            k if k < rest + 10 => home * (1.0 - (k - rest + 1) as f64 / 10.0),
            k if k < rest + 110 => 0.0,
            k => home * (k - rest - 109) as f64 / 10.0,
        })
    }

    /// Two robots come from -1 m and from 1 m to the same place, at rest 180 ticks and there 120: alone they would meet. In the
    /// zone from -0.2 to 0.2 m a cube is there from its fourth step (|x| < 0.25 at 0.2) of the way in, over the 100 ticks, to
    /// its second of the way out. With 300 ticks a pass and no more than 120 of them in the zone the second waits once, until the
    /// first has left, and from then on they pass each other without waiting.
    #[test]
    fn two_robots_take_turns_in_a_zone() {
        let cycles = || vec![visitor(180, -1.0), visitor(180, 1.0)];
        let met = cell(2, &[]).side_by_side(cycles()).unwrap();
        assert!(met.nearest.as_ref().unwrap().clearance < 0.0, "{:?}", met.nearest);
        let done = cell(2, &[(-0.2, 0.2)]).side_by_side(cycles()).unwrap();
        // From where each stands to the last tick its cube is in the zone: 1 + 10 + 100 + 2 steps.
        let waits = done.waited[1][0];
        assert_eq!(done.waited[0][0], 0.0);
        assert!((waits - 0.113).abs() < 0.002, "{waits}");
        assert_eq!((done.alone[1], done.passes[0]), (0.3, 4));
        // The first is at 0.3 m and further out as the second sets off, 0.6 - 0.1 m apart or more on the way.
        let near = done.nearest.unwrap();
        assert!(near.clearance > 0.1, "{near:?}");
        assert_eq!(near.bodies, [Body::Box(0); 2]);
        // One whose cycle begins in the zone has it at once, and the other waits; two cannot.
        let begins_inside = |mut c: Cycle| {
            c.frames.rotate_left(220);
            c.still.rotate_left(220);
            c
        };
        let kept = cell(2, &[(-0.2, 0.2)]);
        let done = kept.side_by_side(vec![visitor(180, -1.0), begins_inside(visitor(180, 1.0))]).unwrap();
        assert!(done.nearest.unwrap().clearance > 0.1);
        let both = kept.side_by_side(cycles().into_iter().map(begins_inside).collect()).unwrap_err();
        assert!(both.starts_with("r1: begins its cycle in the zone z0"), "{both}");
    }

    /// Two robots that pass two zones in opposite order, going from one straight into the other: each asks for both at once,
    /// so neither waits inside one for the other. A robot that stands still only inside a zone cannot wait and is refused.
    #[test]
    fn robots_that_cross_two_zones_do_not_block_each_other() {
        let through = |from: f64| {
            cycle(400, move |k| match k {
                k if k < 100 => from,
                k if k < 200 => from * (1.0 - (k - 99) as f64 / 50.0),
                k if k < 300 => -from,
                k => -from * (1.0 - (k - 299) as f64 / 50.0),
            })
        };
        let mut both = cell(2, &[(-0.5, -0.1), (0.1, 0.5)]);
        both.time = 8.0;
        let done = both.side_by_side(vec![through(-1.0), through(1.0)]).unwrap();
        assert!(done.passes.iter().all(|p| *p >= 10), "{:?}", done.passes);
        let stuck = both.side_by_side(vec![through(-0.3), through(1.0)]).unwrap_err();
        assert!(stuck.starts_with("r0: never stands still outside the zone"), "{stuck}");
    }

    /// Two robots dip into a zone each and hold it from setting off until |y| > 0.55 on the way out: 1 + 10 + 100 + 5 = 116
    /// of their 140 ticks. The second begins 70 ticks after the first, so the 24 free ticks of the two never meet. The third
    /// crosses both zones. It waits until it has both, or it would meet one of them, and it gets them because they are kept
    /// for the one that waits longest, or it would wait for good.
    #[test]
    fn a_robot_that_needs_two_zones_gets_both_and_does_not_wait_for_good() {
        let dips = |x: f64| {
            let mut dip = visitor(20, 1.0);
            dip.frames.iter_mut().for_each(|f| f.boxes[0].centre = [x, f.boxes[0].centre[0], 0.0]);
            dip
        };
        let crosses = cycle(400, |k| match k {
            k if k < 100 => 1.0,
            k if k < 200 => 1.0 - (k - 99) as f64 / 50.0,
            k if k < 300 => -1.0,
            k => (k - 299) as f64 / 50.0 - 1.0,
        });
        let mut all = cell(3, &[(-0.5, -0.1), (0.1, 0.5)]);
        all.time = 4.0;
        all.robots[1].start = 0.07;
        let done = all.side_by_side(vec![dips(-0.3), dips(0.3), crosses]).unwrap();
        assert!(done.passes.iter().all(|p| *p >= 3), "{:?}", done.passes);
        assert!(done.nearest.as_ref().unwrap().clearance > 0.0, "{:?}", done.nearest);
    }

    /// Turned by 90 degrees and shifted by (1, 2), a box of 0.4 x 0.2 m at (0.5, 0) stands at (1, 2.5) with 0.2 x 0.4 m; by 45
    /// degrees the upright box around it is (0.4 + 0.2) cos 45 = 0.42426 m wide.
    #[test]
    fn a_turned_robot_takes_its_bodies_with_it() {
        let mut robot = cell(1, &[]).robots.remove(0);
        robot.base = [1.0, 2.0, 0.0];
        let own =
            || Bodies { boxes: vec![Aabb { centre: [0.5, 0.0, 0.0], size: [0.4, 0.2, 0.1] }], capsules: Vec::new() };
        robot.turn = std::f64::consts::FRAC_PI_2;
        let b = robot.placed(own()).boxes[0];
        assert!((b.centre[0] - 1.0).abs() < 1e-12 && (b.centre[1] - 2.5).abs() < 1e-12, "{b:?}");
        assert_eq!(b.size, [0.2, 0.4, 0.1]);
        robot.turn = std::f64::consts::FRAC_PI_4;
        assert!((robot.placed(own()).boxes[0].size[0] - 0.42426).abs() < 1e-5);
    }
}
