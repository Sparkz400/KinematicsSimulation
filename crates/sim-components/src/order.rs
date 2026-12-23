//! The best order of a cycle's jobs (`best_order`) and the best place of its task in the working range (`best_place`).
//!
//! A job is a pick and the place it goes to; the two stay together, only the ways between the jobs change. Up to
//! `EXACT` jobs every order is weighed (Held and Karp 1962: over sets, not over orders), so the answer is the best there
//! is for the planned times; above, swaps from every start, which give a good order and no proof (`Ordered::proven`).

use crate::analysis::{check_cancelled, on_all_cores};
use crate::collision::{PlanCheck, check_path, obstacles, swept};
use crate::control::motion_law;
use crate::profile::Move;
use crate::screen::{Screen, screen};
use crate::why::{Standing, standing};
use sim_core::{Config, ConfigError, Machine, MachineEntry};

/// The most jobs whose every order is weighed.
pub const EXACT: usize = 12;

/// The shortest round trip through `n` stops from stop 0, `cost[i][j]` the way from i to j (the two directions may
/// differ), and whether it is proven to be the shortest.
pub fn tour(cost: &[Vec<f64>]) -> (Vec<usize>, bool) {
    let n = cost.len();
    if n <= 3 {
        // One, two or three stops: with three, the other way round is the only other order.
        let (a, b) = (vec![0, 1, 2], vec![0, 2, 1]);
        return if n < 3 {
            ((0..n).collect(), true)
        } else {
            (if length(cost, &b) < length(cost, &a) { b } else { a }, true)
        };
    }
    if n <= EXACT { (every_order(cost), true) } else { (swapped(cost), false) }
}

/// The length of a round trip.
pub fn length(cost: &[Vec<f64>], order: &[usize]) -> f64 {
    (0..order.len()).map(|i| cost[order[i]][order[(i + 1) % order.len()]]).sum()
}

/// Held and Karp: `best[set][last]` is the shortest way from 0 through `set` (of the stops 1..n) that ends at `last`.
fn every_order(cost: &[Vec<f64>]) -> Vec<usize> {
    let m = cost.len() - 1;
    let mut best = vec![vec![(f64::INFINITY, usize::MAX); m]; 1 << m];
    for j in 0..m {
        best[1 << j][j] = (cost[0][j + 1], usize::MAX);
    }
    for set in 1..1usize << m {
        for last in (0..m).filter(|j| set >> j & 1 == 1) {
            let (so_far, _) = best[set][last];
            for next in (0..m).filter(|j| set >> j & 1 == 0) {
                let way = so_far + cost[last + 1][next + 1];
                let entry = &mut best[set | 1 << next][next];
                // An order all of whose ways are barred still is one: taken where nothing better came.
                if way < entry.0 || entry.1 == usize::MAX {
                    *entry = (way, last);
                }
            }
        }
    }
    let mut set = (1 << m) - 1;
    let closed = |j: &usize| best[set][*j].0 + cost[j + 1][0];
    let mut last = (0..m).min_by(|a, b| closed(a).total_cmp(&closed(b))).unwrap_or(0);
    let mut out = vec![0; m + 1];
    for place in (1..=m).rev() {
        out[place] = last + 1;
        let before = best[set][last].1;
        set &= !(1 << last);
        last = before;
    }
    out
}

/// The most jobs an order is looked for, and the most starts the swapping makes: its time goes with the fourth power of the
/// jobs.
const MOST_JOBS: usize = 150;
const STARTS: usize = 32;

/// The nearest next stop from every start, then, until none helps, a stretch turned round (2-opt) or moved elsewhere
/// (Or-opt, one to three stops); the shortest of all starts, of which `STARTS` spread over the stops are tried.
fn swapped(cost: &[Vec<f64>]) -> Vec<usize> {
    let n = cost.len();
    let starts = n.min(STARTS);
    let runs = on_all_cores(starts, |k| {
        let mut order = vec![k * n / starts];
        while order.len() < n {
            let last = order[order.len() - 1];
            let next = (0..n).filter(|j| !order.contains(j)).min_by(|a, b| cost[last][*a].total_cmp(&cost[last][*b]));
            order.extend(next);
        }
        let mut now = length(cost, &order);
        loop {
            let mut better = None;
            let mut weigh = |tried: Vec<usize>, now: &mut f64| {
                let l = length(cost, &tried);
                if l < *now - 1e-12 {
                    (*now, better) = (l, Some(tried));
                }
            };
            for i in 0..n {
                check_cancelled();
                for j in i + 1..n {
                    let mut turned = order.clone();
                    turned[i..=j].reverse();
                    weigh(turned, &mut now);
                }
                for size in 1..=3.min(n - 1) {
                    let mut rest: Vec<usize> = order.clone();
                    rest.rotate_left(i);
                    let moved: Vec<usize> = rest.drain(..size).collect();
                    for at in 1..rest.len() {
                        let mut tried = rest.clone();
                        tried.splice(at..at, moved.iter().copied());
                        weigh(tried, &mut now);
                    }
                }
            }
            match better {
                Some(tried) => order = tried,
                None => break,
            }
        }
        (now, order)
    });
    let mut best = runs.into_iter().min_by(|a, b| a.0.total_cmp(&b.0)).map(|r| r.1).unwrap_or_default();
    // Told from stop 0, as the cycle starts.
    let zero = best.iter().position(|s| *s == 0).unwrap_or(0);
    best.rotate_left(zero);
    best
}

/// The numbers of a list value.
fn numbers(v: Option<&toml::Value>) -> Option<Vec<f64>> {
    v?.as_array()?.iter().map(|x| x.as_float().or_else(|| x.as_integer().map(|i| i as f64))).collect()
}

/// The segments of one job, with the poses it starts and ends at.
struct Job {
    segments: Vec<toml::Value>,
    first: Vec<f64>,
    last: Vec<f64>,
}

/// The jobs of a cycle: each from the way to its pick to the last segment that is nearer to its place than to the next
/// pick. Refused (`error-order-jobs`) with fewer than two, and (`error-order-via`) where a way between two jobs has via
/// points, which belong to that way alone.
fn jobs(cfg: &Config) -> Result<Vec<Job>, ConfigError> {
    let list = cfg.array("cycle.segment")?;
    let n = list.len();
    let holds = |i: usize| list[i % n].get("payload").and_then(|p| p.as_bool()).unwrap_or(false);
    let target = |i: usize| {
        numbers(list[i % n].get("target"))
            .ok_or_else(|| ConfigError::Invalid(format!("cycle.segment.{}.target", i % n)))
    };
    let picks: Vec<usize> = (0..n).filter(|i| holds(*i) && !holds(i + n - 1)).collect();
    if picks.len() < 2 {
        return Err(ConfigError::Part("error-order-jobs", picks.len().to_string()));
    }
    if picks.len() > MOST_JOBS {
        return Err(ConfigError::Part("error-order-too-many", picks.len().to_string()));
    }
    let apart = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum::<f64>();
    // Where each job ends: behind its place (the first segment without the payload), as long as that is nearer.
    let mut ends = Vec::new();
    for (k, pick) in picks.iter().enumerate() {
        let next = picks[(k + 1) % picks.len()] + if k + 1 == picks.len() { n } else { 0 };
        let place = (*pick..next).find(|i| !holds(*i)).unwrap_or(next - 1);
        let (at_place, at_pick) = (target(place)?, target(next)?);
        let mut end = place;
        while end + 1 < next && apart(&target(end + 1)?, &at_place) < apart(&target(end + 1)?, &at_pick) {
            end += 1;
        }
        ends.push(end);
    }
    let count = picks.len();
    (0..count)
        .map(|k| {
            let before = if k == 0 { ends[count - 1] as isize - n as isize } else { ends[k - 1] as isize };
            let of: Vec<usize> = (before + 1..=ends[k] as isize).map(|i| i.rem_euclid(n as isize) as usize).collect();
            if list[of[0]].get("via").is_some() {
                return Err(ConfigError::Part("error-order-via", format!("cycle.segment.{}", of[0])));
            }
            Ok(Job {
                first: target(of[0])?,
                last: target(of[of.len() - 1])?,
                segments: of.iter().map(|i| list[*i].clone()).collect(),
            })
        })
        .collect()
}

/// A cycle in a better order: the jobs' places in the old order, the time of the ways between them before and after as
/// planned (s), whether no order is shorter (`tour`), and the config with it.
#[derive(Debug, Clone)]
pub struct Ordered {
    pub order: Vec<usize>,
    pub before: f64,
    pub after: f64,
    pub proven: bool,
    pub config: Config,
}

/// The order of the cycle's jobs with the shortest ways between them, each timed as the straight move it is within the
/// axis limits. A way that leaves the working range or comes nearer to an obstacle than `profile.min_clearance_m` is
/// not taken while there is another. The first job stays first.
pub fn best_order(entry: &MachineEntry, cfg: &Config) -> Result<Ordered, ConfigError> {
    let jobs = jobs(cfg)?;
    let resolved = crate::catalog::resolve(entry, cfg)?;
    let machine = (entry.build)(&resolved)?;
    let (law, obstacles) = (motion_law(&resolved, machine.as_ref())?, swept(&obstacles(&resolved)?, true).into_owned());
    let keep = resolved.non_negative("profile.min_clearance_m")?;
    let mut cost = vec![vec![0.0; jobs.len()]; jobs.len()];
    for (i, from) in jobs.iter().enumerate() {
        for (j, to) in jobs.iter().enumerate().filter(|(j, _)| *j != i) {
            let mv = Move::with_law(&from.last, &to.first, machine.axes(), &law);
            let free = (0..=20).all(|k| {
                let at: Vec<f64> =
                    from.last.iter().zip(&to.first).map(|(a, b)| a + k as f64 / 20.0 * (b - a)).collect();
                machine.unreachable(&at, 1e-9).is_none()
            }) && (obstacles.is_empty() || {
                let mut check = PlanCheck::default();
                check_path(machine.as_ref(), &obstacles, &[from.last.clone(), to.first.clone()], &mut check);
                check.contact.is_none() && check.clearance >= keep
            });
            cost[i][j] = if free { mv.duration() } else { f64::INFINITY };
        }
    }
    let (order, proven) = tour(&cost);
    let as_is: Vec<usize> = (0..jobs.len()).collect();
    // Alike, but for the last digits: as it was.
    let order = if length(&cost, &order) < length(&cost, &as_is) - 1e-9 { order } else { as_is.clone() };
    let mut config = cfg.clone();
    if order == as_is {
        let time = length(&cost, &order);
        return Ok(Ordered { order, before: time, after: time, proven, config });
    }
    let segments = order.iter().flat_map(|k| jobs[*k].segments.iter().cloned()).collect();
    config.set("cycle.segment", toml::Value::Array(segments))?;
    Ok(Ordered { before: length(&cost, &as_is), after: length(&cost, &order), order, proven, config })
}

/// What the best place is best at.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Goal {
    Cycle,
    Energy,
    /// The room left under the tightest limit.
    Reserve,
}

impl Goal {
    pub fn parse(text: &str) -> Option<Self> {
        Some(match text {
            "cycle" => Goal::Cycle,
            "energy" => Goal::Energy,
            "reserve" => Goal::Reserve,
            _ => return None,
        })
    }

    fn of_screen(self, s: &Screen) -> [f64; 2] {
        match self {
            // Hundredths of a per cent apart is alike: then the easier one.
            Goal::Cycle => [(s.time * 1e4).round(), s.strain()],
            Goal::Energy => [s.work, s.time],
            Goal::Reserve => [s.strain(), s.time],
        }
    }

    fn of_run(self, s: &Standing) -> [f64; 2] {
        match self {
            Goal::Cycle => [(s.duration * 1e3).round(), s.utilisation()],
            Goal::Energy => [s.energy, s.duration],
            Goal::Reserve => [s.utilisation(), s.duration],
        }
    }
}

/// A place of the task: moved by `shift` (m along x, y, z) and turned by `turn` (rad about z, around its middle) from
/// where the config has it, what the rigid machine says to it (`screen`; the reason where it cannot be reached), and how
/// the cycle stands there where it was simulated.
#[derive(Debug, Clone)]
pub struct Place {
    pub shift: [f64; 3],
    pub turn: f64,
    pub screen: Result<Screen, &'static str>,
    pub run: Option<Standing>,
}

/// Every place looked at, for a map, with the one as configured first; the best of those simulated, and its config.
#[derive(Debug, Clone)]
pub struct Placement {
    pub places: Vec<Place>,
    pub best: usize,
    pub config: Config,
}

/// How fine the search for a place is: places along x and y, along z, turns over a half circle, and how many of the
/// best are simulated.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grid {
    pub across: usize,
    pub up: usize,
    pub turns: usize,
    pub simulated: usize,
}

impl Default for Grid {
    fn default() -> Self {
        Grid { across: 9, up: 5, turns: 6, simulated: 10 }
    }
}

/// The columns of the tool axes x, y, z (m) and c (rad) of a machine.
fn columns(machine: &dyn Machine) -> [Option<usize>; 4] {
    [("x", "m"), ("y", "m"), ("z", "m"), ("c", "rad")]
        .map(|(id, unit)| machine.axes().iter().position(|a| a.id == id && a.unit == unit))
}

/// The task of `cfg` (start, targets and via points) moved and turned about `middle` (x, y).
fn moved(
    cfg: &Config,
    columns: [Option<usize>; 4],
    middle: [f64; 2],
    shift: [f64; 3],
    turn: f64,
) -> Result<Config, ConfigError> {
    let (s, c) = turn.sin_cos();
    let new = |pose: &mut [f64]| {
        if let (Some(x), Some(y)) = (columns[0], columns[1]) {
            let (dx, dy) = (pose[x] - middle[0], pose[y] - middle[1]);
            // Not turned: to the bit where it was.
            if turn != 0.0 {
                (pose[x], pose[y]) = (middle[0] + c * dx - s * dy, middle[1] + s * dx + c * dy);
            }
        }
        for (column, by) in columns.iter().zip(shift.iter().chain([&turn])) {
            if let Some(i) = column {
                pose[*i] += by;
            }
        }
    };
    let list = |pose: &[f64]| toml::Value::Array(pose.iter().map(|v| toml::Value::Float(*v)).collect());
    let mut out = cfg.clone();
    let mut start = cfg.f64s("start.pose")?;
    new(&mut start);
    out.set("start.pose", list(&start))?;
    let mut segments = cfg.array("cycle.segment")?.clone();
    for (i, segment) in segments.iter_mut().enumerate() {
        let bad = || ConfigError::Invalid(format!("cycle.segment.{i}"));
        let mut target = numbers(segment.get("target")).filter(|t| t.len() == start.len()).ok_or_else(bad)?;
        new(&mut target);
        let table = segment.as_table_mut().ok_or_else(bad)?;
        table.insert("target".into(), list(&target));
        if let Some(points) = table.get_mut("via").and_then(|v| v.as_array_mut()) {
            for point in points {
                let mut at = numbers(Some(&*point)).filter(|t| t.len() == start.len()).ok_or_else(bad)?;
                new(&mut at);
                *point = list(&at);
            }
        }
    }
    out.set("cycle.segment", toml::Value::Array(segments))?;
    Ok(out)
}

/// Where in the working range the task of `cfg` runs best: every place of the grid weighed on the rigid machine, the
/// best refined by smaller steps, the best `Grid::simulated` of them and the one as configured simulated, and of those
/// that pass (all where none does) the best at `goal`. Refused (`error-place-axes`) for a machine whose tool has no axis
/// x, y or z in m to move the task along. What stands around the machine (`obstacles`) stays where it is.
pub fn best_place(entry: &MachineEntry, cfg: &Config, goal: Goal, grid: Grid) -> Result<Placement, ConfigError> {
    let resolved = crate::catalog::resolve(entry, cfg)?;
    let machine = (entry.build)(&resolved)?;
    let axes = machine.axes().to_vec();
    let columns = columns(machine.as_ref());
    if columns[..3].iter().all(|c| c.is_none()) {
        return Err(ConfigError::Part("error-place-axes", entry.id.into()));
    }
    let mut poses = vec![cfg.f64s("start.pose")?];
    for (i, segment) in cfg.array("cycle.segment")?.iter().enumerate() {
        poses.push(
            numbers(segment.get("target")).ok_or_else(|| ConfigError::Invalid(format!("cycle.segment.{i}.target")))?,
        );
    }
    let range = |i: usize| {
        let of = poses.iter().map(|p| p[i]);
        (of.clone().fold(f64::INFINITY, f64::min), of.fold(f64::NEG_INFINITY, f64::max))
    };
    let middle = [0, 1].map(|k| columns[k].map_or(0.0, |i| (range(i).0 + range(i).1) / 2.0));
    // The shifts that keep the task's box, as it stands, within the axis: turned it may need less or more, which the
    // reach tells.
    let mut steps = [0.0; 3];
    let shifts: Vec<Vec<f64>> = (0..3)
        .map(|k| {
            let count = if k == 2 { grid.up } else { grid.across }.max(1);
            let Some(i) = columns[k] else { return vec![0.0] };
            let (least, most) = (axes[i].min - range(i).0, axes[i].max - range(i).1);
            if count == 1 || most <= least {
                return vec![0.0];
            }
            steps[k] = (most - least) / (count - 1) as f64;
            (0..count).map(|n| least + steps[k] * n as f64).collect()
        })
        .collect();
    let turns = if columns[0].is_some() && columns[1].is_some() { grid.turns.max(1) } else { 1 };
    let mut tries = vec![([0.0; 3], 0.0)];
    for x in &shifts[0] {
        for y in &shifts[1] {
            for z in &shifts[2] {
                for t in 0..turns {
                    tries.push(([*x, *y, *z], std::f64::consts::PI * t as f64 / turns as f64));
                }
            }
        }
    }
    let wide = steps;
    let look = |(shift, turn): ([f64; 3], f64)| -> Place {
        let screen = moved(&resolved, columns, middle, shift, turn).map_err(|e| e.key()).and_then(|c| {
            let mut machine = (entry.build)(&c).map_err(|e| e.key())?;
            for pose in poses_of(&c) {
                if pose.iter().zip(&axes).any(|(p, a)| *p < a.min - 1e-9 || *p > a.max + 1e-9) {
                    return Err("error-target-out-of-range");
                }
            }
            screen(machine.as_mut(), &c)
        });
        Place { shift, turn, screen, run: None }
    };
    let mut places = on_all_cores(tries.len(), |i| look(tries[i]));
    let key = |p: &Place| p.screen.as_ref().map_or([f64::INFINITY; 2], |s| goal.of_screen(s));
    let less = |a: [f64; 2], b: [f64; 2]| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1]));
    // From the best place of the grid by half steps, a quarter, an eighth.
    if let Some(mut at) = places.iter().min_by(|a, b| less(key(a), key(b))).cloned().filter(|p| p.screen.is_ok()) {
        let mut turn_step = std::f64::consts::PI / turns as f64;
        for _ in 0..4 {
            steps = steps.map(|s| s / 2.0);
            turn_step /= 2.0;
            for _ in 0..3 {
                let around: Vec<([f64; 3], f64)> = (0..8)
                    .filter(|k| if k / 2 < 3 { steps[k / 2] > 0.0 } else { turns > 1 })
                    .map(|k| {
                        let (mut shift, sign) = (at.shift, if k % 2 == 0 { 1.0 } else { -1.0 });
                        if k / 2 < 3 {
                            shift[k / 2] += sign * steps[k / 2]
                        }
                        (shift, if k / 2 == 3 { at.turn + sign * turn_step } else { at.turn })
                    })
                    .collect();
                let looked = on_all_cores(around.len(), |i| look(around[i]));
                let best = looked.iter().min_by(|a, b| less(key(a), key(b))).cloned();
                places.extend(looked);
                match best {
                    Some(b) if less(key(&b), key(&at)).is_lt() => at = b,
                    _ => break,
                }
            }
        }
    }
    let mut ranked: Vec<usize> = (0..places.len()).filter(|i| places[*i].screen.is_ok()).collect();
    ranked.sort_by(|a, b| less(key(&places[*a]), key(&places[*b])));
    // Of neighbours only the best: ten runs of one place say nothing of the others.
    let near = |a: &Place, b: &Place| {
        (0..3).all(|k| (a.shift[k] - b.shift[k]).abs() <= 0.6 * wide[k])
            && (a.turn - b.turn).abs() < 0.6 * std::f64::consts::PI / turns as f64
    };
    let mut apart: Vec<usize> = Vec::new();
    for i in ranked {
        if apart.len() < grid.simulated.max(1) && !apart.iter().any(|k| near(&places[*k], &places[i])) {
            apart.push(i);
        }
    }
    let mut ranked = apart;
    if !ranked.contains(&0) {
        ranked.push(0);
    }
    let runs = on_all_cores(ranked.len(), |k| {
        let place = &places[ranked[k]];
        moved(cfg, columns, middle, place.shift, place.turn).and_then(|c| standing(entry, &c)).ok()
    });
    for (i, run) in ranked.iter().zip(runs) {
        places[*i].run = run;
    }
    let judged = |i: &usize| places[*i].run.as_ref().map(|r| (!r.passes(), goal.of_run(r)));
    let best = ranked
        .iter()
        .copied()
        .filter(|i| places[*i].run.is_some())
        .min_by(|a, b| {
            let (a, b) =
                (judged(a).unwrap_or((true, [f64::INFINITY; 2])), judged(b).unwrap_or((true, [f64::INFINITY; 2])));
            a.0.cmp(&b.0).then(less(a.1, b.1))
        })
        .ok_or_else(|| ConfigError::Invalid("cycle".into()))?;
    let config = moved(cfg, columns, middle, places[best].shift, places[best].turn)?;
    Ok(Placement { places, best, config })
}

/// The start and the targets of a config's cycle.
fn poses_of(cfg: &Config) -> Vec<Vec<f64>> {
    let targets = cfg.array("cycle.segment").into_iter().flatten().filter_map(|s| numbers(s.get("target")));
    cfg.f64s("start.pose").into_iter().chain(targets).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::testkit::Noise;

    fn random(n: usize, seed: u64) -> Vec<Vec<f64>> {
        let mut noise = Noise(seed);
        let at: Vec<[f64; 2]> = (0..n).map(|_| [noise.uniform(), noise.uniform()]).collect();
        // Not the same both ways: a headwind along x.
        (0..n)
            .map(|i| {
                (0..n)
                    .map(|j| (at[i][0] - at[j][0]).hypot(at[i][1] - at[j][1]) + 0.2 * (at[j][0] - at[i][0]).max(0.0))
                    .collect()
            })
            .collect()
    }

    /// Eight stops against all 7! = 5040 orders, one by one, five times.
    #[test]
    fn the_exact_tour_is_the_shortest_of_all_orders() {
        for seed in 1..6 {
            let cost = random(8, seed);
            let mut shortest = f64::INFINITY;
            // Heap's algorithm over the stops 1 to 7.
            let (mut order, mut c, mut i) = ((0..8).collect::<Vec<usize>>(), [0usize; 7], 0);
            shortest = shortest.min(length(&cost, &order));
            while i < 7 {
                if c[i] < i {
                    order.swap(1 + if i % 2 == 0 { 0 } else { c[i] }, 1 + i);
                    shortest = shortest.min(length(&cost, &order));
                    (c[i], i) = (c[i] + 1, 0);
                } else {
                    (c[i], i) = (0, i + 1);
                }
            }
            let (found, proven) = tour(&cost);
            assert!(proven && found[0] == 0);
            assert!((length(&cost, &found) - shortest).abs() < 1e-12, "{found:?}");
        }
    }

    /// Stops on a circle, in a shuffled order: the shortest trip goes round it, 2 n sin(pi / n). The swaps find it with
    /// 20 stops, and say that it is not proven; and where the exact search still runs they are no more than 5 % longer.
    #[test]
    fn the_swaps_go_round_a_circle_and_come_near_the_exact_tour() {
        let n = 20;
        let at: Vec<f64> = (0..n).map(|i| (i * 7 % n) as f64 * std::f64::consts::TAU / n as f64).collect();
        let cost: Vec<Vec<f64>> =
            at.iter().map(|a| at.iter().map(|b| (a.cos() - b.cos()).hypot(a.sin() - b.sin())).collect()).collect();
        let (found, proven) = tour(&cost);
        assert!(!proven && found[0] == 0);
        assert!((length(&cost, &found) - 2.0 * n as f64 * (std::f64::consts::PI / n as f64).sin()).abs() < 1e-9);
        for seed in 1..6 {
            let cost = random(11, seed);
            assert!(length(&cost, &swapped(&cost)) <= 1.05 * length(&cost, &tour(&cost).0) + 1e-12);
        }
    }
}
