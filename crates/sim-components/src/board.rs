//! What the robots of a line know of each other: which parts of a belt are taken, who has yet to decide, which zones are
//! booked for when, what is in the buffers between them, and which of them stand broken down. Every robot plans with the same board, in the quick line and in the full simulation alike
//! (`crate::line`, `Conveyor::plan`).

use crate::conveyor::Conveyor;
use crate::parts::chance;
use std::collections::{BTreeSet, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard};

/// Which robot takes a part.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rule {
    /// The first along the belt that can; the next takes what it leaves.
    First,
    /// Each every nth part, and those the robots before it have left.
    Share,
    /// The one that can grip it soonest.
    Nearest,
}

/// Whether a robot may take a part now.
pub enum Turn {
    Mine,
    /// Not before the time given.
    Later(f64),
    /// Taken, given up or never its own.
    Gone,
}

/// One robot as the others see it.
#[derive(Debug, Clone, Default)]
pub struct Robot {
    /// The belt it takes from; for one that takes from a buffer a number no belt has.
    pub belt: usize,
    /// The buffer it takes from in place of a belt, and the one it places into.
    pub from: Option<usize>,
    pub into: Option<usize>,
    /// Its mean running time between two breakdowns and its mean repair, s.
    pub breaks: Option<[f64; 2]>,
    /// Its conveyor's origin along the belt, and its window from there, m.
    pub at: f64,
    pub window: [f64; 2],
    /// The parts it cannot take.
    pub(crate) given_up: BTreeSet<u64>,
    /// When its pass under way ends, when it can start the next (later after a breakdown), and how long after a pass's
    /// start it last had the part, s.
    pub ends: f64,
    pub free: f64,
    pub(crate) approach: f64,
    pub picked: u64,
    /// When the last of them is in the gripper, and when it is placed.
    pub last: [f64; 2],
    /// The time it moved, and the time it stood waiting for its next part or a zone, s.
    pub busy: f64,
    pub waited: f64,
    /// How long each pass took, s.
    pub passes: Vec<f64>,
    /// From when to when it was under repair, and stood because the buffer it places into was full.
    pub down: Vec<[f64; 2]>,
    pub blocked: Vec<[f64; 2]>,
    /// Since when it stands blocked with no end in sight.
    pub(crate) holding: Option<f64>,
    /// The running time (`busy`) at its next breakdown.
    pub(crate) fails: f64,
}

impl Robot {
    /// When the others expect it to be able to start: a breakdown is known once it has happened, not before.
    fn ready(&self, now: f64) -> f64 {
        if self.ends > now { self.ends } else { self.free.max(now) }
    }
}

/// Room for so many parts between two machines. Part n goes in no earlier than part n - capacity is out, and is taken out no
/// earlier than it is in: so there are never more parts in it than fit, whoever puts them in or takes them.
#[derive(Debug, Clone, Default)]
pub struct Buffer {
    pub capacity: usize,
    /// When each part goes in and when each is out, s, in the order they were planned.
    pub ins: Vec<f64>,
    pub outs: Vec<f64>,
}

impl Buffer {
    /// With `start` parts in it.
    pub fn new(capacity: usize, start: usize) -> Self {
        Self { capacity, ins: vec![0.0; start], outs: Vec::new() }
    }

    /// From when on the next part has room; `None` while the part that makes room is not planned out.
    fn room(&self) -> Option<f64> {
        match self.ins.len().checked_sub(self.capacity) {
            None => Some(0.0),
            Some(n) => self.outs.get(n).copied(),
        }
    }

    /// How many parts are in it at `t`.
    pub fn held(&self, t: f64) -> usize {
        let by = |times: &[f64]| times.iter().filter(|x| **x <= t).count();
        by(&self.ins) - by(&self.outs)
    }

    /// How many parts were in it on average up to `t`: the time each spent in it, over `t`.
    pub fn mean(&self, t: f64) -> f64 {
        let left = |times: &[f64]| times.iter().map(|x| (t - x).max(0.0)).sum::<f64>();
        (left(&self.ins) - left(&self.outs)) / t
    }
}

#[derive(Debug, Clone, Default)]
struct Belt {
    /// The parts before this one are settled: taken, or past every robot.
    base: u64,
    /// Per part from `base` on: whether a robot took it.
    taken: VecDeque<bool>,
    /// Of the settled parts, those nobody took.
    lost: u64,
    /// When each part taken lately is in the gripper: off the belt.
    grips: VecDeque<(u64, f64)>,
}

#[derive(Debug, Clone)]
pub struct Board {
    rule: Rule,
    /// In the order along their belts.
    pub robots: Vec<Robot>,
    belts: Vec<Belt>,
    /// Who is in which zone from when to when.
    stays: Vec<(usize, usize, [f64; 2])>,
    pub buffers: Vec<Buffer>,
    /// The seed of the breakdowns.
    seed: u64,
}

/// A robot's place at the board.
#[derive(Debug, Clone)]
pub struct Seat {
    pub board: Arc<Mutex<Board>>,
    pub me: usize,
    /// The kinds of parts it takes and where it places each; empty: every kind, at its conveyor's `place`.
    pub places: Vec<(String, Vec<f64>)>,
    /// The zones it shares, by their number, as boxes in its own scene.
    pub zones: Vec<(usize, sim_core::Aabb)>,
}

impl Seat {
    pub fn lock(&self) -> MutexGuard<'_, Board> {
        self.board.lock().unwrap_or_else(|e| e.into_inner())
    }
}

impl Board {
    pub fn new(rule: Rule, mut robots: Vec<Robot>, belts: usize, buffers: Vec<Buffer>, seed: u64) -> Self {
        for (me, robot) in robots.iter_mut().enumerate() {
            robot.fails = robot.breaks.map_or(f64::INFINITY, |[mtbf, _]| chance(seed, BREAKS + 2 * me as u64, 0, mtbf));
        }
        Self { rule, robots, belts: vec![Belt::default(); belts], stays: Vec::new(), buffers, seed }
    }

    /// Robot `me` at `now` between two passes: when to ask again where it is under repair, where the buffer it takes from
    /// has no part for it, or where the one it places into has no room and nobody knows yet from when on; else when the
    /// part it takes from a buffer is there (0 from a belt).
    pub fn stands(&mut self, me: usize, now: f64) -> Result<f64, f64> {
        self.stays.retain(|(_, _, stay)| stay[1] > now - 1.0);
        if self.robots[me].free > now {
            return Err(self.robots[me].free);
        }
        // Not before one of those that have to act can.
        let after = |of: &dyn Fn(&Robot) -> bool| {
            let soonest = self.robots.iter().filter(|r| of(r)).map(|r| r.ready(now)).fold(f64::INFINITY, f64::min);
            Err(soonest.max(now + ASK))
        };
        let from = self.robots[me].from;
        let there = match from {
            None => Ok(0.0),
            Some(b) => match self.buffers[b].ins.get(self.buffers[b].outs.len()) {
                Some(there) => Ok(*there),
                None => after(&|r| r.into == from),
            },
        };
        let into = self.robots[me].into;
        let room = there.is_err() || into.is_none_or(|b| self.buffers[b].room().is_some());
        let found = if room { there } else { after(&|r| r.from == into) };
        let robot = &mut self.robots[me];
        if room {
            robot.blocked.extend(robot.holding.take().map(|since| [since, now]));
        } else {
            robot.holding.get_or_insert(now);
        }
        found
    }

    /// From when on robot `me` can set its next part down.
    pub fn room(&self, me: usize) -> f64 {
        self.robots[me].into.and_then(|b| self.buffers[b].room()).unwrap_or(0.0)
    }

    /// The parts of belt `belt` that are settled, and how many of them nobody took.
    pub fn settled(&self, belt: usize) -> (u64, u64) {
        (self.belts[belt].base, self.belts[belt].lost)
    }

    /// When part `k` of belt `belt` is in a gripper; `None` where no robot took it, or long ago.
    pub fn gripped(&self, belt: usize, k: u64) -> Option<f64> {
        self.belts[belt].grips.iter().find(|(part, _)| *part == k).map(|(_, at)| *at)
    }

    fn taken(&self, belt: usize, k: u64) -> bool {
        let belt = &self.belts[belt];
        k < belt.base || belt.taken.get((k - belt.base) as usize) == Some(&true)
    }

    /// When part `k` leaves the window of robot `u`: from then on it cannot take it.
    fn leaves(&self, u: usize, k: u64, conveyor: &Conveyor) -> f64 {
        conveyor.when(k, self.robots[u].at + self.robots[u].window[1])
    }

    /// Settles the parts every robot of the belt is done with at `now`, and gives the first that is not. `conveyor` is that
    /// of robot `me`, whose belt it is.
    pub fn settle(&mut self, me: usize, now: f64, conveyor: &mut Conveyor) -> u64 {
        let belt = self.robots[me].belt;
        loop {
            crate::analysis::check_cancelled();
            let k = self.belts[belt].base;
            if let Some(source) = &mut conveyor.source {
                source.ahead(k.saturating_sub(1000), k + 1);
            }
            let taken = self.taken(belt, k);
            let done = |u: usize| self.robots[u].given_up.contains(&k) || self.leaves(u, k, conveyor) <= now;
            if !taken && !(0..self.robots.len()).filter(|u| self.robots[*u].belt == belt).all(done) {
                return k;
            }
            let b = &mut self.belts[belt];
            b.taken.pop_front();
            (b.base, b.lost) = (k + 1, b.lost + !taken as u64);
            self.robots.iter_mut().filter(|r| r.belt == belt).for_each(|r| {
                r.given_up.remove(&k);
            });
        }
    }

    /// Whether robot `me` may take part `k` now.
    pub fn turn(&self, me: usize, k: u64, now: f64, conveyor: &Conveyor) -> Turn {
        let belt = self.robots[me].belt;
        if self.taken(belt, k) || self.robots[me].given_up.contains(&k) {
            return Turn::Gone;
        }
        let along: Vec<usize> = (0..self.robots.len()).filter(|u| self.robots[*u].belt == belt).collect();
        let before = |u: usize| along.iter().copied().take_while(move |v| *v != u);
        // The robots that decide before it: all before it on the belt, or the one whose part it is.
        let first: Vec<usize> = match self.rule {
            Rule::Nearest => return Turn::Mine,
            Rule::First => before(me).collect(),
            Rule::Share => {
                let owner = along[(k % along.len() as u64) as usize];
                if owner == me {
                    return Turn::Mine;
                }
                if !before(me).any(|u| u == owner) {
                    return Turn::Gone;
                }
                before(me).skip_while(|u| *u != owner).collect()
            }
        };
        // Each decides when its pass ends, or by the part leaving its window; one under repair for longer than that has.
        let open = |u: &usize| {
            let (leaves, robot) = (self.leaves(*u, k, conveyor), &self.robots[*u]);
            let decides = if robot.ends > now { robot.ends } else { now + RETRY };
            let out = robot.ends <= now && robot.free > leaves;
            (!robot.given_up.contains(&k) && leaves > now && !out).then(|| leaves.min(decides))
        };
        first.iter().filter_map(open).reduce(f64::max).map_or(Turn::Mine, Turn::Later)
    }

    /// With the rule `Nearest`: when to look again where another robot can grip part `k` before `mine`.
    pub fn sooner(&self, me: usize, k: u64, mine: f64, now: f64, conveyor: &Conveyor) -> Option<f64> {
        if self.rule != Rule::Nearest {
            return None;
        }
        let belt = self.robots[me].belt;
        self.robots
            .iter()
            .enumerate()
            .filter(|(u, r)| *u != me && r.belt == belt && !r.given_up.contains(&k))
            .any(|(u, r)| {
                let grips = (r.ready(now) + r.approach).max(conveyor.when(k, r.at + r.window[0]));
                grips < mine - 1e-9 && grips < self.leaves(u, k, conveyor)
            })
            .then_some(now + RETRY)
    }

    pub fn give_up(&mut self, me: usize, k: u64) {
        self.robots[me].given_up.insert(k);
    }

    /// Robot `me` takes part `k` of its belt or the next of its buffer, planned at `now` for a pass at `[start, grip, end of
    /// the grip, end of the release, duration]`, all but the start counted from it, and books its stays in zones. The last
    /// `held` s before the start it waited for room. It may break down in the pass: it ends it, and stands for the repair.
    pub fn take(
        &mut self,
        me: usize,
        k: u64,
        now: f64,
        [start, grip, gripped, released, duration]: [f64; 5],
        held: f64,
        stays: Vec<(usize, [f64; 2])>,
    ) {
        let robot = &mut self.robots[me];
        if let Some(b) = robot.from {
            self.buffers[b].outs.push(start + gripped);
        } else {
            let belt = &mut self.belts[robot.belt];
            let i = (k - belt.base) as usize;
            if belt.taken.len() <= i {
                belt.taken.resize(i + 1, false);
            }
            belt.taken[i] = true;
            belt.grips.push_back((k, start + gripped));
            if belt.grips.len() > 1000 {
                belt.grips.pop_front();
            }
        }
        if let Some(b) = robot.into {
            self.buffers[b].ins.push(start + released);
        }
        if held > 0.0 {
            robot.blocked.push([start - held, start]);
        }
        (robot.ends, robot.approach, robot.picked) = (start + duration, grip, robot.picked + 1);
        robot.last = [start + gripped, start + released];
        (robot.busy, robot.waited) = (robot.busy + duration, robot.waited + start - now);
        robot.passes.push(duration);
        robot.free = robot.ends;
        while let Some([mtbf, mttr]) = robot.breaks.filter(|_| robot.busy >= robot.fails) {
            crate::analysis::check_cancelled();
            let (n, channel) = (robot.down.len() as u64, BREAKS + 2 * me as u64);
            let repaired = robot.free + chance(self.seed, channel + 1, n, mttr);
            robot.down.push([robot.free, repaired]);
            robot.free = repaired;
            // From this breakdown and not from the end of the pass: so the mean running time between two is the one given.
            robot.fails += chance(self.seed, channel, n + 1, mtbf);
        }
        self.stays.extend(stays.into_iter().map(|(zone, stay)| (me, zone, stay)));
    }

    /// Where a stay in a zone meets that of another robot: by how much later the pass has to start to come after it.
    pub fn taken_until(&self, me: usize, stays: &[(usize, [f64; 2])]) -> Option<f64> {
        let meets = |&(zone, mine): &(usize, [f64; 2])| {
            let others = self.stays.iter().filter(move |(u, z, _)| *u != me && *z == zone);
            others.filter(move |(_, _, s)| s[0] < mine[1] && mine[0] < s[1]).map(move |(_, _, s)| s[1] - mine[0])
        };
        stays.iter().flat_map(meets).reduce(f64::max).map(|by| by + 1e-6)
    }
}

/// How soon a robot looks again where another that is free may take the part first, s.
const RETRY: f64 = 0.02;

/// How soon a robot looks again whether a buffer has a part or room, s.
const ASK: f64 = 0.005;

/// The first stream of random numbers (`parts::unit`) of the breakdowns: two for each robot.
const BREAKS: u64 = 1000;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::{Cancelled, Progress, with_progress};

    /// A robot that breaks down every 10 us of running does so some 100,000 times in a pass of a second: a cancelled job
    /// stops there, one that is not goes through with it.
    #[test]
    fn the_breakdowns_of_a_pass_end_with_the_job() {
        let take = |cancel: bool| {
            let progress = Arc::new(Progress::default());
            progress.cancel.store(cancel, std::sync::atomic::Ordering::Relaxed);
            let robot = Robot { breaks: Some([1e-5, 1.0]), from: Some(0), ..Default::default() };
            let mut board = Board::new(Rule::First, vec![robot], 0, vec![Buffer::new(1, 1)], 1);
            let done = with_progress(&progress, || board.take(0, 0, 0.0, [0.0, 0.1, 0.2, 0.8, 1.0], 0.0, Vec::new()));
            (done, board.robots[0].down.len())
        };
        assert_eq!(take(true), (Err(Cancelled), 0));
        let (done, breakdowns) = take(false);
        assert!(done == Ok(()) && (99_000..101_000).contains(&breakdowns), "{breakdowns}");
    }
}
