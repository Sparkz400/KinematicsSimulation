//! What the robots of a line know of each other: which parts of a belt are taken, who has yet to decide, and which zones
//! are booked for when. Every robot plans with the same board, in the quick line and in the full simulation alike
//! (`crate::line`, `Conveyor::plan`).

use crate::conveyor::Conveyor;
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
    pub belt: usize,
    /// Its conveyor's origin along the belt, and its window from there, m.
    pub at: f64,
    pub window: [f64; 2],
    /// The parts it cannot take.
    pub(crate) given_up: BTreeSet<u64>,
    /// When its pass under way ends, and how long after a pass's start it last had the part, s.
    pub free: f64,
    pub(crate) approach: f64,
    pub picked: u64,
    /// The time it moved, and the time it stood waiting for its next part or a zone, s.
    pub busy: f64,
    pub waited: f64,
    /// How long each pass took, s.
    pub passes: Vec<f64>,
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
    pub fn new(rule: Rule, robots: Vec<Robot>, belts: usize) -> Self {
        Self { rule, robots, belts: vec![Belt::default(); belts], stays: Vec::new() }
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
        self.stays.retain(|(_, _, stay)| stay[1] > now - 1.0);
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
        // Each decides when its pass ends, or by the part leaving its window.
        let open = |u: &usize| {
            let leaves = self.leaves(*u, k, conveyor);
            let decides = if self.robots[*u].free > now { self.robots[*u].free } else { now + RETRY };
            (!self.robots[*u].given_up.contains(&k) && leaves > now).then(|| leaves.min(decides))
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
                let grips = (r.free.max(now) + r.approach).max(conveyor.when(k, r.at + r.window[0]));
                grips < mine - 1e-9 && grips < self.leaves(u, k, conveyor)
            })
            .then_some(now + RETRY)
    }

    pub fn give_up(&mut self, me: usize, k: u64) {
        self.robots[me].given_up.insert(k);
    }

    /// Robot `me` takes part `k`, planned at `now` for a pass at `[start, grip, end of the grip, duration]`, the grip counted
    /// from the start, and books its stays in zones.
    pub fn take(
        &mut self,
        me: usize,
        k: u64,
        now: f64,
        [start, grip, gripped, duration]: [f64; 4],
        stays: Vec<(usize, [f64; 2])>,
    ) {
        let robot = &mut self.robots[me];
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
        (robot.free, robot.approach, robot.picked) = (start + duration, grip, robot.picked + 1);
        (robot.busy, robot.waited) = (robot.busy + duration, robot.waited + start - now);
        robot.passes.push(duration);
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
