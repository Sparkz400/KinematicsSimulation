//! A way round the obstacles for a move that runs into them: `route` finds via points between two poses (RRT-connect in
//! the axes' own space, the space `collision::check_path` looks along, then shortened and pulled straight),
//! `reroute_cycle` gives each move of a cycle that comes nearer to an obstacle than `profile.min_clearance_m` the lines
//! through such via points (`corners_m`), the fastest of several ways by the time the path planner gives it. What it
//! returns is a cycle like one written by hand: the time-optimal planner and every verdict judge it as before.
//!
//! The search is seeded, so the same config gives the same way. It looks at the obstacles along the way; the machine's
//! own parts against each other (`PlanCheck::own`) are looked at once the cycle is made, and a way that brings two of
//! them too near is refused, not searched round.

use crate::collision::{Bodies, PlanCheck, check_cycle, check_path, nearest, obstacles, swept};
use sim_core::{Config, ConfigError, Machine, MachineEntry, Obstacle};

/// How far apart the poses are looked at along an edge, as a share of the axes' ranges (3 mm of a 1 m axis). The way
/// found is looked at again every millimetre (`check_cycle`) before it is taken.
const STEP: f64 = 0.003;
/// How far the tree grows toward a sample, as a share of the ranges.
const GROW: f64 = 0.05;
/// Samples before the search gives up on a way; random pairs tried to shorten the one found; passes that pull the via
/// points straight; ways searched for each move (the fastest is taken).
const SAMPLES: usize = 4000;
const SHORTCUTS: usize = 100;
const PASSES: usize = 3;
const CANDIDATES: u64 = 6;

/// Why `route` found no way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Failure {
    /// The move starts or ends nearer to an obstacle than asked, or out of range: no way can help.
    Ends,
    /// Both ends are clear, and no way was found in `SAMPLES` samples.
    NoWay,
}

/// xorshift64*: a few lines, the same numbers everywhere, no crate for it.
struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// The axes' space as the unit cube, and the machine's bodies against the obstacles in it.
struct Space<'a> {
    machine: &'a dyn Machine,
    obstacles: &'a [Obstacle],
    low: Vec<f64>,
    span: Vec<f64>,
    /// The distance kept along an edge, and the larger one at a via point (a corner rounded there comes that much
    /// nearer to what the way goes round).
    keep: f64,
    keep_at_via: f64,
    state: Vec<f64>,
    torque: Vec<f64>,
}

impl Space<'_> {
    fn pose(&self, u: &[f64]) -> Vec<f64> {
        u.iter().zip(self.low.iter().zip(&self.span)).map(|(u, (low, span))| low + u * span).collect()
    }

    fn unit(&self, pose: &[f64]) -> Vec<f64> {
        pose.iter().zip(self.low.iter().zip(&self.span)).map(|(p, (low, span))| (p - low) / span).collect()
    }

    /// The clearance of the machine at `u` to the obstacles; negative infinity out of range.
    fn gap(&mut self, u: &[f64]) -> f64 {
        let pose = self.pose(u);
        if !crate::control::in_range(self.machine, &pose) {
            return f64::NEG_INFINITY;
        }
        self.machine.equilibrium(&pose, &mut self.state, &mut self.torque);
        let bodies = Bodies::of(self.machine, &self.state);
        nearest(&bodies, self.obstacles).map_or(f64::INFINITY, |(_, (_, _, gap))| gap)
    }

    /// Whether the straight way from `a` to `b` keeps `keep`, looked at every `STEP`.
    fn edge(&mut self, a: &[f64], b: &[f64]) -> bool {
        let length = a.iter().zip(b).map(|(a, b)| (b - a).powi(2)).sum::<f64>().sqrt();
        let pieces = (length / STEP).ceil().max(1.0) as usize;
        (1..=pieces).all(|k| {
            let f = k as f64 / pieces as f64;
            let at: Vec<f64> = a.iter().zip(b).map(|(a, b)| a + f * (b - a)).collect();
            self.gap(&at) >= self.keep
        })
    }

    /// Whether `u` can be a via point: it keeps the larger distance.
    fn via_ok(&mut self, u: &[f64]) -> bool {
        self.gap(u) >= self.keep_at_via
    }
}

/// The tree grown from one end: each node with the one it grew from.
struct Tree(Vec<(Vec<f64>, usize)>);

impl Tree {
    fn nearest(&self, to: &[f64]) -> usize {
        let d = |p: &[f64]| p.iter().zip(to).map(|(a, b)| (a - b).powi(2)).sum::<f64>();
        (0..self.0.len()).min_by(|&i, &j| d(&self.0[i].0).total_cmp(&d(&self.0[j].0))).unwrap_or(0)
    }

    /// One step from the nearest node toward `to`, kept if the way there is free (the new node's index).
    fn grow(&mut self, space: &mut Space, to: &[f64]) -> Option<usize> {
        let from = self.nearest(to);
        let a = self.0[from].0.clone();
        let length = to.iter().zip(&a).map(|(b, a)| (b - a).powi(2)).sum::<f64>().sqrt();
        let f = if length <= GROW { 1.0 } else { GROW / length };
        let b: Vec<f64> = a.iter().zip(to).map(|(a, b)| a + f * (b - a)).collect();
        (length > 0.0 && space.via_ok(&b) && space.edge(&a, &b)).then(|| {
            self.0.push((b, from));
            self.0.len() - 1
        })
    }

    /// The nodes from the root to `k`.
    fn path_to(&self, mut k: usize) -> Vec<Vec<f64>> {
        let mut path = vec![self.0[k].0.clone()];
        while self.0[k].1 != k {
            k = self.0[k].1;
            path.push(self.0[k].0.clone());
        }
        path.reverse();
        path
    }
}

/// Pulls the via points of `way` (the unit cube, the ends included) toward the straight line from its first pose to its
/// last, where the way stays free: each point's coordinates one axis at a time, then the point itself by all, a half and
/// a quarter of its distance from the line, and a point that the line between its neighbours can do without is dropped.
/// An axis the move does not change (a pick and place at one height) comes back to that value, instead of the wander
/// the random search left.
fn tidy(space: &mut Space, way: &mut Vec<Vec<f64>>) {
    let (a, b) = (way[0].clone(), way[way.len() - 1].clone());
    let chord: Vec<f64> = a.iter().zip(&b).map(|(a, b)| b - a).collect();
    let length2 = chord.iter().map(|c| c * c).sum::<f64>();
    if length2 == 0.0 {
        return;
    }
    for _ in 0..PASSES {
        for i in 1..way.len() - 1 {
            // The point on the line abreast of this one.
            let s = (way[i].iter().zip(&a).zip(&chord).map(|((p, a), c)| (p - a) * c).sum::<f64>() / length2)
                .clamp(0.0, 1.0);
            let on: Vec<f64> = a.iter().zip(&chord).map(|(a, c)| a + s * c).collect();
            let try_at = |space: &mut Space, way: &mut Vec<Vec<f64>>, q: Vec<f64>| {
                let better =
                    q != way[i] && space.via_ok(&q) && space.edge(&way[i - 1], &q) && space.edge(&q, &way[i + 1]);
                if better {
                    way[i] = q;
                }
                better
            };
            for d in 0..a.len() {
                let mut q = way[i].clone();
                q[d] = on[d];
                try_at(space, way, q);
            }
            for f in [1.0, 0.5, 0.25] {
                let q: Vec<f64> = way[i].iter().zip(&on).map(|(p, o)| p + f * (o - p)).collect();
                if try_at(space, way, q) {
                    break;
                }
            }
        }
        let mut i = 1;
        while i + 1 < way.len() {
            if space.edge(&way[i - 1], &way[i + 1]) {
                way.remove(i);
            } else {
                i += 1;
            }
        }
    }
}

/// Makes the way leave `from` and arrive at `to` along the last axis, the lift of a pick and place (`analysis::lifts`
/// assumes the same): a payload that is stopped by a move across comes to the target swinging, one lowered straight
/// down does not. Each end's via point takes the other axes of the end, so that the first piece goes straight up and the
/// last straight down; one via point alone becomes two. Where that is not free, or the end's via point is the end
/// already (a move at one height), the way is left as it is.
fn square_ends(space: &mut Space, way: &mut Vec<Vec<f64>>) {
    let last = way[0].len() - 1;
    let above = |end: &[f64], via: &[f64]| -> Vec<f64> {
        let mut p = end.to_vec();
        p[last] = via[last];
        p
    };
    let apart = |a: &[f64], b: &[f64]| a.iter().zip(b).any(|(a, b)| (a - b).abs() > 1e-9);
    let (a, b) = (way[0].clone(), way[way.len() - 1].clone());
    let n = way.len();
    let (first, final_) = (above(&a, &way[1]), above(&b, &way[n - 2]));
    let mut squared = way.clone();
    if n == 3 {
        // One via point: up, across at its height, down.
        squared.splice(1..2, [first, final_]);
    } else {
        if apart(&first, &a) {
            squared[1] = first;
        }
        if apart(&final_, &b) {
            squared[n - 2] = final_;
        }
    }
    let free = (0..squared.len() - 1).all(|i| space.edge(&squared[i], &squared[i + 1]))
        && (1..squared.len() - 1).all(|i| space.via_ok(&squared[i]));
    // Not an end that adds nothing: a way that did not change is kept as it was.
    if free && squared != *way {
        *way = squared;
    }
}

/// The via points of a way from `from` to `to`: none where the straight line keeps `keep` to the obstacles; a way keeps
/// `keep` along its lines and `keep + round` at its via points (where a corner rounded within `round` comes nearer).
/// An error where `from` or `to` is itself nearer than `keep` (`Failure::Ends`), or no way was found in `SAMPLES`
/// samples (`Failure::NoWay`). `seed` makes the search repeatable; another seed finds another way.
pub fn route(
    machine: &dyn Machine,
    obstacles: &[Obstacle],
    from: &[f64],
    to: &[f64],
    (keep, round): (f64, f64),
    seed: u64,
) -> Result<Vec<Vec<f64>>, Failure> {
    let axes = machine.axes();
    // shortcut: an axis of no range is divided by 1e-12, not 0; it cannot move, so the unit cube is flat there.
    let span: Vec<f64> = axes.iter().map(|a| (a.max - a.min).max(1e-12)).collect();
    let mut space = Space {
        machine,
        obstacles,
        low: axes.iter().map(|a| a.min).collect(),
        span,
        keep,
        keep_at_via: keep + round,
        state: Vec::new(),
        torque: vec![0.0; machine.motors().len()],
    };
    let (a, b) = (space.unit(from), space.unit(to));
    if space.gap(&a) < keep || space.gap(&b) < keep {
        return Err(Failure::Ends);
    }
    if space.edge(&a, &b) {
        return Ok(Vec::new());
    }
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let (mut from_tree, mut to_tree) = (Tree(vec![(a.clone(), 0)]), Tree(vec![(b.clone(), 0)]));
    let mut swapped = false;
    let mut joined = None;
    for _ in 0..SAMPLES {
        let sample: Vec<f64> = (0..a.len()).map(|_| rng.unit()).collect();
        if let Some(new) = from_tree.grow(&mut space, &sample) {
            // Connect: the other tree grows toward the new node until it reaches it or is blocked.
            let target = from_tree.0[new].0.clone();
            while let Some(k) = to_tree.grow(&mut space, &target) {
                if to_tree.0[k].0 == target {
                    joined = Some((new, k));
                    break;
                }
            }
            if joined.is_some() {
                break;
            }
        }
        std::mem::swap(&mut from_tree, &mut to_tree);
        swapped = !swapped;
    }
    let (new, k) = joined.ok_or(Failure::NoWay)?;
    let (mut head, mut tail) = (from_tree.path_to(new), to_tree.path_to(k));
    if swapped {
        std::mem::swap(&mut head, &mut tail);
    }
    // The tree that grew from `to` runs root first: its path is turned round to lead to `to`. `head` ends at the node
    // where the trees met and `tail` starts there too.
    tail.reverse();
    let mut way: Vec<Vec<f64>> = head;
    way.extend(tail.into_iter().skip(1));
    // Shorter: from each node the farthest one that can be reached directly, then random pairs.
    let mut k = 0;
    let mut short = vec![way[0].clone()];
    while k + 1 < way.len() {
        let next = (k + 1..way.len()).rev().find(|&j| j == k + 1 || space.edge(&way[k], &way[j])).unwrap_or(k + 1);
        short.push(way[next].clone());
        k = next;
    }
    let mut way = short;
    for _ in 0..SHORTCUTS {
        if way.len() < 3 {
            break;
        }
        let i = (rng.unit() * (way.len() - 2) as f64) as usize;
        let j = i + 2 + (rng.unit() * (way.len() - i - 2) as f64) as usize;
        if space.edge(&way[i], &way[j]) {
            way.drain(i + 1..j);
        }
    }
    tidy(&mut space, &mut way);
    square_ends(&mut space, &mut way);
    Ok(way[1..way.len() - 1].iter().map(|u| space.pose(u)).collect())
}

/// A move of the cycle that was given a way round the obstacles: the segment's place in `[[cycle.segment]]` (counted
/// from 0), the via points of its way and the time the planner takes along it, s, summed over the legs that enter the
/// segment (two for the first segment).
#[derive(Debug, Clone, PartialEq)]
pub struct Rerouted {
    pub segment: usize,
    pub via: Vec<Vec<f64>>,
    pub time: f64,
}

/// Evaluations of `along` that `polish` may spend on one way.
const POLISH_TRIALS: usize = 36;
/// The steps `polish` tries, as shares of an axis's range, the coarse ones first.
const POLISH_STEPS: [f64; 2] = [0.08, 0.02];

/// Moves the via points of a way, one coordinate at a time, to where the planner's time along it is shorter, as long
/// as `judge` (the least clearance of the legs and their time) keeps the clearance: coordinate descent over
/// `POLISH_STEPS`, at most `POLISH_TRIALS` evaluations, within the axes' ranges. The route search gives a way that is
/// free, not a quick one; this is what makes it quicker. It cannot leave the homotopy class the search found: it moves
/// points a little, it does not hop over an obstacle.
fn polish(
    mut via: Vec<Vec<f64>>,
    mut time: f64,
    ranges: &[(f64, f64)],
    clearance: f64,
    mut judge: impl FnMut(&[Vec<f64>]) -> Option<(f64, f64)>,
) -> (Vec<Vec<f64>>, f64) {
    let mut trials = 0;
    for share in POLISH_STEPS {
        let mut improved = true;
        while improved && trials < POLISH_TRIALS {
            improved = false;
            for j in 0..via.len() {
                for a in 0..via[j].len() {
                    for sign in [1.0, -1.0] {
                        let (low, high) = ranges[a];
                        let moved = (via[j][a] + sign * share * (high - low)).clamp(low, high);
                        if trials >= POLISH_TRIALS || moved == via[j][a] {
                            continue;
                        }
                        trials += 1;
                        let mut tried = via.clone();
                        tried[j][a] = moved;
                        if let Some((gap, t)) = judge(&tried)
                            && gap >= clearance - 1e-9
                            && t < time - 1e-6
                        {
                            (via, time, improved) = (tried, t, true);
                        }
                    }
                }
            }
        }
    }
    (via, time)
}

/// Whether the ways bring the machine's own parts too close: the cycle with them keeps them nearer than `limit` (or
/// touching) and nearer than the cycle as configured did (`before`; `None` where it checked nothing). A cycle that
/// kept them too near as it was is not the ways' fault: it is refused later by the optimiser, as any cycle that fails
/// as configured (`error-cycle-fails-already`), and the ways are given.
fn brings_own_too_close(before: Option<f64>, after: Option<f64>, limit: f64) -> bool {
    after.is_some_and(|a| (a < limit || a <= 0.0) && before.is_none_or(|b| a < b - 1e-6))
}

/// The legs of a segment without repeats, each with how many times it occurs: the first segment's two legs are the
/// same where the start is the last target, and judging one twice costs a planning and a check for nothing.
fn unique(legs: &[Leg]) -> Vec<(&Leg, usize)> {
    let mut out: Vec<(&Leg, usize)> = Vec::new();
    for leg in legs {
        match out.iter_mut().find(|(l, _)| l.from == leg.from && l.payload == leg.payload) {
            Some((_, times)) => *times += 1,
            None => out.push((leg, 1)),
        }
    }
    out
}

/// Where a segment's move starts, and whether the payload is on during it (`collision::check_cycle`: leg k ends at
/// segment k, leg n is the way round from the last segment to the first, so segment 0 is entered from two places).
struct Leg {
    from: Vec<f64>,
    payload: bool,
}

/// The first of `reroute_candidates`, the fastest ways, or `None` where nothing needs one.
pub fn reroute_cycle(entry: &MachineEntry, cfg: &Config) -> Result<Option<(Config, Vec<Rerouted>)>, ConfigError> {
    Ok(reroute_candidates(entry, cfg)?.into_iter().next())
}

/// The cycles of a config with a way round the obstacles for each of its moves that comes nearer to one than
/// `profile.min_clearance_m` (looked at as `collision::check_cycle` does): the config with those segments' `via` and
/// `corners_m` written (`profile.corner_tolerance_m` or less, the lines through the via points rounded within it), and
/// which segments they are, the one with the fastest ways first, then the next fastest (up to `CANDIDATES`): the ways
/// are ranked by the path planner's time, not by the verdicts, which judge the cycle afterwards (`analysis::optimise_cycle`
/// takes the first set that passes). Empty where nothing needs a way (no obstacles, a
/// conveyor or a `[path]` instead of the cycle, every move clear). A move that already has via points is left as
/// written. An error, with the segment, where a move starts or ends too near an obstacle (`error-route-end`), has no way
/// (`error-route-none`), or the cycle with the ways brings two of the machine's own parts too near (`error-route-own`)
/// or does not keep the clearance after all.
pub fn reroute_candidates(entry: &MachineEntry, cfg: &Config) -> Result<Vec<(Config, Vec<Rerouted>)>, ConfigError> {
    let resolved = crate::catalog::resolve(entry, cfg)?;
    // Round the whole room a moving one sweeps; one the cycle waits for is not gone round.
    let obstacles = swept(&obstacles(&resolved)?, true).into_owned();
    if obstacles.is_empty() || resolved.get("path").is_ok() {
        return Ok(Vec::new());
    }
    let mut machine = (entry.build)(&resolved)?;
    if crate::conveyor::Conveyor::from_config(&resolved, machine.axes().len())?.is_some() {
        return Ok(Vec::new());
    }
    let start = crate::sim::start_pose(&resolved, machine.as_ref())?;
    let clearance = resolved.non_negative("profile.min_clearance_m")?;
    let corner = resolved.non_negative("profile.corner_tolerance_m")?;
    let (cycle_s, path_tolerance) =
        (resolved.positive("profile.cycle_s")?, resolved.non_negative("profile.path_tolerance_m")?);
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
    let mut segments = resolved.array("cycle.segment")?.clone();
    let mut moves = Vec::new();
    for (i, segment) in segments.iter().enumerate() {
        let bad = || ConfigError::Invalid(format!("cycle.segment[{i}]"));
        let target: Vec<f64> =
            segment.get("target").and_then(|t| t.as_array()).ok_or_else(bad)?.iter().filter_map(number).collect();
        let payload = segment.get("payload").and_then(|p| p.as_bool()).ok_or_else(bad)?;
        moves.push((target, payload, segment.get("via").is_some()));
    }
    let n = moves.len();
    // The legs of each segment, in the order `check_cycle` takes them.
    let mut legs: Vec<Vec<Leg>> = (0..n).map(|_| Vec::new()).collect();
    for k in (0..=n).filter(|_| n > 0) {
        let (from, payload) = if k == 0 { (start.clone(), true) } else { (moves[k - 1].0.clone(), moves[k - 1].1) };
        legs[k % n].push(Leg { from, payload });
    }
    // The least clearance of a leg along a way (`None` where the planner cannot plan it) and the time it takes.
    let along = |machine: &mut dyn Machine, leg: &Leg, target: &[f64], via: &[Vec<f64>], round: f64| {
        let pieces = crate::control::lines_through(via, target);
        let tolerance = crate::path::Tolerance { path: path_tolerance, corner: round };
        let planned = crate::path::plan(machine.axes(), &leg.from, &pieces, cycle_s, tolerance, crate::path::ARC_SLACK);
        let planned = planned.ok()?;
        let time = planned.last().map_or(0.0, |(t, _)| *t);
        let poses: Vec<Vec<f64>> =
            std::iter::once(leg.from.clone()).chain(planned.into_iter().map(|(_, pose)| pose)).collect();
        machine.set_payload_attached(leg.payload);
        let mut check = PlanCheck::default();
        check_path(&*machine, &obstacles, &poses, &mut check);
        Some((check.clearance, time))
    };
    let ranges: Vec<(f64, f64)> = machine.axes().iter().map(|a| (a.min, a.max)).collect();
    let mut found: Vec<(usize, Vec<(f64, Vec<Vec<f64>>)>)> = Vec::new();
    for i in (0..n).filter(|&i| !moves[i].2) {
        let target = &moves[i].0;
        let mut blocked = Vec::new();
        for leg in &legs[i] {
            machine.set_payload_attached(leg.payload);
            let mut straight = PlanCheck::default();
            check_path(machine.as_ref(), &obstacles, &[leg.from.clone(), target.clone()], &mut straight);
            if straight.clearance < clearance - 1e-9 {
                blocked.push(leg);
            }
        }
        if blocked.is_empty() {
            continue;
        }
        let segment = format!("cycle.segment[{i}]");
        // Ways for each blocked leg, kept where every leg of the segment keeps the clearance along them.
        let (mut ways, mut failure) = (Vec::<(f64, Vec<Vec<f64>>)>::new(), Failure::NoWay);
        for leg in &blocked {
            machine.set_payload_attached(leg.payload);
            // The seeds search alone of each other: one thread each, on a machine of its own (a machine is `Send`, not
            // `Sync`), and their ways are taken in the order of their seeds, so that the result does not depend on which
            // finished first.
            let searched: Vec<Result<Vec<Vec<f64>>, Failure>> = std::thread::scope(|scope| {
                let searches: Vec<_> = (1..=CANDIDATES)
                    .map(|seed| {
                        let (obstacles, resolved) = (&obstacles, &resolved);
                        scope.spawn(move || {
                            let mut own = (entry.build)(resolved).ok();
                            let machine = own.as_mut()?;
                            machine.set_payload_attached(leg.payload);
                            Some(route(machine.as_ref(), obstacles, &leg.from, target, (clearance, corner), seed))
                        })
                    })
                    .collect();
                searches.into_iter().filter_map(|s| s.join().ok().flatten()).collect()
            });
            for found_way in searched {
                match found_way {
                    Ok(via) => {
                        let judged: Option<Vec<(f64, f64)>> = unique(&legs[i])
                            .into_iter()
                            .map(|(l, times)| {
                                along(machine.as_mut(), l, target, &via, corner).map(|(gap, t)| (gap, t * times as f64))
                            })
                            .collect();
                        let Some(judged) = judged.filter(|j| j.iter().all(|(gap, _)| *gap >= clearance - 1e-9)) else {
                            continue;
                        };
                        let time: f64 = judged.iter().map(|(_, t)| t).sum();
                        if !ways.iter().any(|(_, v)| *v == via) {
                            ways.push((time, via));
                        }
                    }
                    Err(f) => {
                        failure = f;
                        break;
                    }
                }
            }
        }
        if ways.is_empty() {
            let key = if failure == Failure::Ends { "error-route-end" } else { "error-route-none" };
            return Err(ConfigError::Part(key, segment));
        }
        ways.sort_by(|a, b| a.0.total_cmp(&b.0));
        // The fastest way, made faster: tried first, the others as they were.
        let (time, via) = ways[0].clone();
        let judge = |via: &[Vec<f64>]| -> Option<(f64, f64)> {
            let judged: Vec<(f64, f64)> = unique(&legs[i])
                .into_iter()
                .map(|(l, times)| along(machine.as_mut(), l, target, via, corner).map(|(g, t)| (g, t * times as f64)))
                .collect::<Option<_>>()?;
            Some((judged.iter().map(|j| j.0).fold(f64::INFINITY, f64::min), judged.iter().map(|j| j.1).sum()))
        };
        let (quicker, quicker_time) = polish(via.clone(), time, &ranges, clearance, judge);
        if quicker != via {
            ways.insert(0, (quicker_time, quicker));
        }
        found.push((i, ways));
    }
    if found.is_empty() {
        return Ok(Vec::new());
    }
    let list = |p: &[f64]| toml::Value::Array(p.iter().map(|x| toml::Value::Float(*x)).collect());
    // What the cycle as configured keeps between the machine's own parts: ways are blamed only for what they add.
    let own_before = check_cycle(entry, cfg)?.and_then(|c| c.own).map(|o| o.clearance);
    let mut refused = "error-route-none";
    let mut sets: Vec<(Config, Vec<Rerouted>)> = Vec::new();
    // Set r takes the r-th fastest way of each move (the last it has where it has fewer), the first set the fastest.
    for r in 0..found.iter().map(|(_, ways)| ways.len()).max().unwrap_or(0) {
        let set: Vec<Rerouted> = found
            .iter()
            .map(|(segment, ways)| {
                let (time, via) = &ways[r.min(ways.len() - 1)];
                Rerouted { segment: *segment, via: via.clone(), time: *time }
            })
            .collect();
        if sets.iter().any(|(_, s)| *s == set) {
            continue;
        }
        // The way looked at as the cycle is, every millimetre and with the corners rounded: where the rounding takes a
        // corner too near, it is rounded within less.
        for round in [corner, corner / 2.0, corner / 4.0, 0.0] {
            for route in &set {
                if let Some(t) = segments[route.segment].as_table_mut() {
                    t.insert("via".into(), toml::Value::Array(route.via.iter().map(|p| list(p)).collect()));
                    t.insert("corners_m".into(), toml::Value::Float(round));
                }
            }
            let mut routed = cfg.clone();
            routed.set("cycle.segment", toml::Value::Array(segments.clone()))?;
            match check_cycle(entry, &routed)? {
                Some(c) if c.contact.is_none() && c.clearance >= clearance - 1e-9 => {
                    if brings_own_too_close(own_before, c.own.as_ref().map(|o| o.clearance), clearance) {
                        refused = "error-route-own";
                    } else {
                        sets.push((routed, set));
                    }
                    break;
                }
                _ => {}
            }
        }
    }
    if sets.is_empty() {
        let at = found.iter().map(|(i, _)| i.to_string()).collect::<Vec<_>>().join(", ");
        return Err(ConfigError::Part(refused, format!("cycle.segment[{at}]")));
    }
    Ok(sets)
}

#[cfg(test)]
mod tests {
    use super::brings_own_too_close;

    #[test]
    fn ways_are_blamed_for_own_parts_only_where_they_made_it_worse() {
        // Nearer than the limit and nearer than before: the ways' fault.
        assert!(brings_own_too_close(Some(0.06), Some(0.04), 0.05));
        // Nearer than the limit but no nearer than the cycle was: not theirs.
        assert!(!brings_own_too_close(Some(0.04), Some(0.04), 0.05));
        assert!(!brings_own_too_close(Some(0.04), Some(0.041), 0.05));
        // Beyond the limit: fine, whatever it was.
        assert!(!brings_own_too_close(Some(0.06), Some(0.055), 0.05));
        // Touching is too close whatever the limit; nothing checked before blames the ways, nothing after cannot.
        assert!(brings_own_too_close(Some(0.02), Some(-0.001), 0.0));
        assert!(brings_own_too_close(None, Some(0.01), 0.05));
        assert!(!brings_own_too_close(Some(0.06), None, 0.05));
    }
}
