//! Obstacles of the config and the clearance the machine keeps from them: along a path before it runs (`check_path`,
//! `check_cycle`), and in the simulation as it runs (`Sim`). The machine tells which of its parts can hit an obstacle
//! (`Machine::collision_bodies`, `collision_capsules`); obstacles are boxes along the scene's axes, the parts boxes too
//! or, slanted, capsules.

use crate::conveyor::Conveyor;
use sim_core::draw::{self, M3};
use sim_core::scene::{Course, Motion};
use sim_core::{Aabb, Capsule, Config, ConfigError, Machine, MachineEntry, Obstacle, OwnParts};

/// An obstacle's contact stiffness and damping where its entry gives none (effects.crash): [estimate] a fixture of
/// steel profile on a machine bed, some 10 N/um at the point of contact, damped near critically for a few kilograms
/// (2 sqrt(k m) = 2 sqrt(1e7 * 2.5) = 1e4 N s/m). [bounds] 1e6 to 1e8 N/m: from an aluminium profile on a slender
/// stand to a solid steel block.
pub const CONTACT_STIFFNESS: f64 = 1e7;
pub const CONTACT_DAMPING: f64 = 1e4;

/// The obstacles of the config: `obstacles`, a list of tables each with a `name`, the box's `centre_m` and `size_m`
/// (three numbers each, in scene coordinates; the sizes above 0), and optionally its contact `stiffness_n_m` (above 0)
/// and `damping_n_s_m` (not negative), by default `CONTACT_STIFFNESS` and `CONTACT_DAMPING`. A config without the
/// list has none. With `motion` it moves (`motions`), here where it is at time 0; one entry on a belt gives as many
/// obstacles as boxes ride on it.
pub fn obstacles(cfg: &Config) -> Result<Vec<Obstacle>, ConfigError> {
    let Ok(list) = cfg.get("obstacles") else { return Ok(Vec::new()) };
    let list = list.as_array().ok_or_else(|| ConfigError::Type("obstacles".into()))?;
    let read = list.iter().enumerate().map(|(i, item)| {
        let bad = || ConfigError::Invalid(format!("obstacles[{i}]"));
        let three = |key: &str| -> Option<[f64; 3]> {
            let values: Vec<f64> = item
                .get(key)?
                .as_array()?
                .iter()
                .map(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)))
                .collect::<Option<_>>()?;
            values.try_into().ok().filter(|v: &[f64; 3]| v.iter().all(|x| x.is_finite()))
        };
        // A misspelt key in an entry would otherwise pass silently, as `Config::check_keys` leaves arrays out.
        let keys = ["name", "centre_m", "size_m", "stiffness_n_m", "damping_n_s_m", "motion", "wait"];
        if item.as_table().is_none_or(|t| t.keys().any(|k| !keys.contains(&k.as_str()))) {
            return Err(bad());
        }
        let name = item.get("name").and_then(|n| n.as_str()).ok_or_else(bad)?;
        let centre = three("centre_m").ok_or_else(bad)?;
        let size = three("size_m").filter(|s| s.iter().all(|x| *x > 0.0)).ok_or_else(bad)?;
        let number = |key: &str, default: f64| match item.get(key) {
            None => Some(default),
            Some(v) => v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).filter(|x| x.is_finite()),
        };
        let stiffness = number("stiffness_n_m", CONTACT_STIFFNESS).filter(|k| *k > 0.0).ok_or_else(bad)?;
        let damping = number("damping_n_s_m", CONTACT_DAMPING).filter(|c| *c >= 0.0).ok_or_else(bad)?;
        let wait = item.get("wait").map_or(Some(false), |w| w.as_bool()).ok_or_else(bad)?;
        let courses = match item.get("motion") {
            None if wait => return Err(bad()),
            None => vec![None],
            Some(motion) => motions(motion).ok_or_else(bad)?.into_iter().map(Some).collect(),
        };
        let many = courses.len() > 1;
        let each = courses.into_iter().enumerate().map(|(k, course)| {
            let mut obstacle = Obstacle {
                name: if many { format!("{name} {}", k + 1) } else { name.into() },
                aabb: Aabb { centre, size },
                contact: false,
                stiffness,
                damping,
                motion: course.map(|course| Motion { home: centre, course, wait }),
                velocity: [0.0; 3],
                away: false,
            };
            obstacle.move_to(0.0);
            obstacle
        });
        Ok(each.collect::<Vec<_>>())
    });
    Ok(read.collect::<Result<Vec<_>, ConfigError>>()?.into_iter().flatten().collect())
}

/// The courses an obstacle's `motion` gives, one per box of it: `at_s` and `shift_m`, places from its centre at times
/// (rising, at least two), with `repeat` over and over from the last to the first, which are then the same place; or
/// `velocity_m_s`, a belt it rides on for `length_m`, a box every `pitch_m`, the first `start_m` in at time 0. `None`
/// where it is neither.
fn motions(motion: &toml::Value) -> Option<Vec<Course>> {
    let table = motion.as_table()?;
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).filter(|x| x.is_finite());
    let three = |v: &toml::Value| -> Option<[f64; 3]> {
        v.as_array()?.iter().map(number).collect::<Option<Vec<f64>>>()?.try_into().ok()
    };
    let only = |keys: &[&str]| table.keys().all(|k| keys.contains(&k.as_str()));
    if let Some(at) = table.get("at_s") {
        let at: Vec<f64> = at.as_array()?.iter().map(number).collect::<Option<_>>()?;
        let shift: Vec<[f64; 3]> = table.get("shift_m")?.as_array()?.iter().map(three).collect::<Option<_>>()?;
        let repeat = table.get("repeat").map_or(Some(false), |r| r.as_bool())?;
        let rising = at.len() > 1 && at.windows(2).all(|w| w[0] < w[1]) && at[0] >= 0.0;
        let closed = !repeat || shift.first() == shift.last();
        let fits = only(&["at_s", "shift_m", "repeat"]) && at.len() == shift.len() && rising && closed;
        return fits.then(|| vec![Course::Places { places: at.into_iter().zip(shift).collect(), repeat }]);
    }
    let velocity = three(table.get("velocity_m_s")?).filter(|v| v.iter().any(|x| *x != 0.0))?;
    let length = number(table.get("length_m")?).filter(|l| *l > 0.0)?;
    let pitch = number(table.get("pitch_m")?).filter(|p| *p > 0.0 && length / p < MOST_ON_A_BELT)?;
    let start = table.get("start_m").map_or(Some(0.0), number)?;
    // As many boxes as fit on the belt and one more, so that one enters as another leaves.
    let boxes = (length / pitch).floor() + 1.0;
    let one = |k: usize| Course::Belt { velocity, ahead: start - k as f64 * pitch, length, round: boxes * pitch };
    only(&["velocity_m_s", "length_m", "pitch_m", "start_m"]).then(|| (0..boxes as usize).map(one).collect())
}

/// How many boxes one belt of obstacles may carry: each is looked at every base step.
const MOST_ON_A_BELT: f64 = 100.0;

/// The room the obstacles take over all time (`Obstacle::swept`): what a way that says no times is looked at against.
/// Fixed obstacles alone are given as they are. With `waiting` those the cycle waits for (`wait = true`) are left out.
pub fn swept(obstacles: &[Obstacle], waiting: bool) -> std::borrow::Cow<'_, [Obstacle]> {
    if obstacles.iter().all(|o| o.motion.is_none()) {
        return obstacles.into();
    }
    let waited = |o: &&Obstacle| waiting && o.motion.as_ref().is_some_and(|m| m.wait);
    obstacles.iter().filter(|o| !waited(o)).flat_map(Obstacle::swept).collect::<Vec<_>>().into()
}

/// The parts of a machine that can hit an obstacle at a state: its boxes and its capsules.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Bodies {
    pub boxes: Vec<Aabb>,
    pub capsules: Vec<Capsule>,
}

impl Bodies {
    pub fn of(machine: &dyn Machine, state: &[f64]) -> Self {
        Self { boxes: machine.collision_bodies(state), capsules: machine.collision_capsules(state) }
    }

    /// The machine's parts and the obstacles `around`, for what falls among them (`Machine::fall`).
    pub fn among(machine: &dyn Machine, state: &[f64], around: &[Aabb]) -> Self {
        let mut all = Self::of(machine, state);
        all.boxes.extend_from_slice(around);
        all
    }

    /// The nearest points and the clearance (`Aabb::gap`, `Capsule::gap`) of the part nearest to the box `other`;
    /// `None` without parts.
    pub fn gap(&self, other: &Aabb) -> Option<([f64; 3], [f64; 3], f64)> {
        let boxes = self.boxes.iter().map(|b| b.gap(other));
        boxes.chain(self.capsules.iter().map(|c| c.gap(other))).min_by(|a, b| a.2.total_cmp(&b.2))
    }
}

/// How deep the parts of `machine` at `state` stand in the box `other` for the push it gives them (effects.crash): of the
/// deepest one; negative, its clearance, where none touches. A box that stands turned (`Machine::collision_turns`) touches
/// with its corners, each back from the furthest by what the turn puts it, and they share the push: the depth is
/// sum d^3 / sum d^2 over the corners inside. That is d for a face that lies flat and for one corner alone, and between the
/// two it goes smoothly, so that the push, its slope, comes from one energy and turns the face back flat. By the furthest
/// corner alone the push jumped from one to the other step by step as a flat face rocked.
pub fn shared_depth(machine: &dyn Machine, state: &[f64], other: &Aabb) -> f64 {
    let bodies = Bodies::of(machine, state);
    // The axis the box has to leave along and how far, where the two overlap (`Aabb::gap`).
    let inside = |b: &Aabb| {
        let ((lo, hi), (from, to)) = (b.extent(), other.extent());
        let over = (0..3).map(|i| (i, f64::min(hi[i] - from[i], to[i] - lo[i])));
        over.min_by(|a, b| a.1.total_cmp(&b.1)).filter(|(_, depth)| *depth > 0.0)
    };
    let touches = bodies.boxes.iter().any(|b| inside(b).is_some());
    let turns = if touches { machine.collision_turns(state) } else { Vec::new() };
    let turned = |i: usize| turns.get(i).filter(|_| turns.len() == bodies.boxes.len());
    let boxes = bodies.boxes.iter().enumerate().map(|(i, b)| match (turned(i), inside(b)) {
        (Some((size, rot)), Some((axis, depth))) => {
            let edges: [f64; 3] = std::array::from_fn(|k| (rot[axis][k] * size[k]).abs());
            let corner = |c: usize| depth - (0..3).filter(|k| (c >> k) & 1 == 1).map(|k| edges[k]).sum::<f64>();
            let sum = |n: i32| (0..8).map(|c| corner(c).max(0.0).powi(n)).sum::<f64>();
            sum(3) / sum(2)
        }
        _ => -b.gap(other).2,
    });
    boxes.chain(bodies.capsules.iter().map(|c| -c.gap(other).2)).fold(f64::NEG_INFINITY, f64::max)
}

/// The least clearance between the parts `bodies` and the obstacles: which obstacle, the nearest points and the
/// clearance (negative in an overlap). `None` without parts or obstacles.
pub fn nearest(bodies: &Bodies, obstacles: &[Obstacle]) -> Option<(usize, ([f64; 3], [f64; 3], f64))> {
    obstacles
        .iter()
        .enumerate()
        .filter(|(_, o)| !o.away)
        .filter_map(|(k, o)| Some((k, bodies.gap(&o.aabb)?)))
        .min_by(|a, b| a.1.2.total_cmp(&b.1.2))
}

/// One of the machine's own parts, by its place among the boxes or the capsules of `Machine::own_parts` (as a rule those
/// of `Machine::collision_bodies` and `Machine::self_collision_capsules`), counted from 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Body {
    Box(usize),
    Capsule(usize),
}

/// The least clearance between two of the machine's own parts that are not joined along a path: m (negative in an
/// overlap), the two parts, and the first pose at it.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SelfClearance {
    pub clearance: f64,
    pub bodies: [Body; 2],
    pub pose: Vec<f64>,
}

/// The clearance the machine's own parts are to keep from each other: `profile.min_own_clearance_m`, or where the config does
/// not give it the obstacles' `profile.min_clearance_m`.
pub fn own_limit(cfg: &Config) -> Result<f64, ConfigError> {
    let own = "profile.min_own_clearance_m";
    cfg.non_negative(if cfg.get(own).is_ok() { own } else { "profile.min_clearance_m" })
}

/// Which pairs of parts are not joined, and so checked, for a pose with `counts` boxes and capsules: their places among
/// the boxes followed by the capsules, rising.
#[derive(Debug, Clone, PartialEq)]
struct Joined {
    counts: (usize, usize),
    open: Vec<(usize, usize)>,
}

/// What a path keeps from the obstacles before it runs: the least clearance along it (m, infinite without obstacles),
/// the first pose at which a part of the machine touches one (clearance 0 or less), and the first pose at the least
/// clearance (`None` without obstacles). `own` is the least clearance between the machine's own parts that are not
/// joined (`Machine::connected_bodies`), a figure apart from the obstacles'; `None` where nothing was checked (fewer
/// than two parts, or all of them joined), which is not the same as clear.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanCheck {
    pub clearance: f64,
    pub contact: Option<Vec<f64>>,
    pub nearest: Option<Vec<f64>>,
    pub own: Option<SelfClearance>,
    /// Parts closer than this at the start pose are taken as joined where the machine does not say (`own_limit`).
    join_below: f64,
    /// The joined pairs for each number of boxes and capsules: those of the start pose (`at_start`), or of the first
    /// pose seen with that number.
    joins: Vec<Joined>,
}

impl Default for PlanCheck {
    fn default() -> Self {
        Self { clearance: f64::INFINITY, contact: None, nearest: None, own: None, join_below: 0.0, joins: Vec::new() }
    }
}

impl PlanCheck {
    /// A check that takes parts of the machine closer than `clearance` at the first pose as joined.
    pub fn keeping(clearance: f64) -> Self {
        Self { join_below: clearance, ..Self::default() }
    }

    /// `keeping`, with the parts joined as they are at the machine's start pose, whatever pose a path starts from:
    /// `state` is `machine`'s there with the payload on (as the controller starts). Where the machine names its joined
    /// pairs (`Machine::connected_bodies`) that is all; where the rule joins them by their distance, and some pair is
    /// left to check, also with the payload off, on a machine of its own that `detached` builds (switching the payload
    /// may leave more in a machine: a crane books a pick), at the start pose `start`.
    pub fn at_start(
        clearance: f64,
        machine: &dyn Machine,
        state: &[f64],
        start: &[f64],
        detached: impl FnOnce() -> Result<Box<dyn Machine>, ConfigError>,
    ) -> Result<Self, ConfigError> {
        let mut check = Self::keeping(clearance);
        if !check.join_at(machine, state) && check.has_pairs() {
            let mut other = detached()?;
            other.set_payload_attached(false);
            let (mut state, mut torque) = (Vec::new(), vec![0.0; other.motors().len()]);
            other.equilibrium(start, &mut state, &mut torque);
            check.join_at(other.as_ref(), &state);
        }
        Ok(check)
    }

    /// The joined pairs of `machine`'s parts at `state`; whether the machine named them.
    fn join_at(&mut self, machine: &dyn Machine, state: &[f64]) -> bool {
        // Its parts can never meet: nothing to look at.
        if machine.own_parts_apart().is_some() {
            return true;
        }
        let parts = machine.own_parts(state);
        let named = named(machine, state, &parts);
        let is_named = named.is_some();
        self.joins_for(&parts.boxes, &parts.capsules, || named);
        is_named
    }

    /// A check with the same joined pairs and nothing seen yet.
    pub fn anew(&self) -> Self {
        Self { join_below: self.join_below, joins: self.joins.clone(), ..Self::default() }
    }

    /// Whether the machine has two parts not joined to check, as far as the start pose tells (`at_start`).
    pub fn has_pairs(&self) -> bool {
        self.joins.iter().any(|j| !j.open.is_empty())
    }

    /// The joined pairs for parts of these numbers, found now where none are known for them.
    fn joins_for(
        &mut self,
        boxes: &[Aabb],
        capsules: &[Capsule],
        connected: impl FnOnce() -> Option<Vec<(usize, usize)>>,
    ) -> &Joined {
        let counts = (boxes.len(), capsules.len());
        let k = match self.joins.iter().position(|j| j.counts == counts) {
            Some(k) => k,
            None => {
                self.joins.push(joined(connected(), boxes, capsules, self.join_below));
                self.joins.len() - 1
            }
        };
        &self.joins[k]
    }

    /// Whether the machine's own parts came nearer than `limit` (`own_limit`) or touched: as the check
    /// "collision" judges the obstacles, a contact fails whatever the limit. Not checked is not failed.
    pub fn own_fails(&self, limit: f64) -> bool {
        self.own.as_ref().is_some_and(|own| own.clearance < limit || own.clearance <= 0.0)
    }

    /// The machine's own parts at `state`: the least clearance of the pairs not joined, if it is below the least so far.
    /// Linear in the samples: a lower bound from the parts' extents spares most pairs, and no pair allocates.
    pub(crate) fn look_at_own(&mut self, machine: &dyn Machine, state: &[f64], pose: &[f64]) {
        let parts = machine.own_parts(state);
        self.look_at_turned(&parts, || named(machine, state, &parts), pose);
    }

    /// `look_at_own` for parts given, all boxes upright; `connected` tells the joined pairs of these parts where the machine
    /// knows them, asked once for each number of boxes and capsules that `at_start` did not see.
    pub fn look_at_parts(
        &mut self,
        boxes: &[Aabb],
        capsules: &[Capsule],
        connected: impl FnOnce() -> Option<Vec<(usize, usize)>>,
        pose: &[f64],
    ) {
        let parts = OwnParts { boxes: boxes.to_vec(), capsules: capsules.to_vec(), ..OwnParts::default() };
        self.look_at_turned(&parts, connected, pose);
    }

    fn look_at_turned(
        &mut self,
        parts: &OwnParts,
        connected: impl FnOnce() -> Option<Vec<(usize, usize)>>,
        pose: &[f64],
    ) {
        let (boxes, capsules) = (&parts.boxes[..], &parts.capsules[..]);
        if boxes.len() + capsules.len() < 2 {
            return;
        }
        let mut best = self.own.as_ref().map_or(f64::INFINITY, |own| own.clearance);
        let joins = self.joins_for(boxes, capsules, connected);
        if joins.open.is_empty() {
            return;
        }
        let extents: Vec<_> = boxes.iter().map(Aabb::extent).chain(capsules.iter().map(Capsule::extent)).collect();
        let mut found = None;
        for &(i, j) in &joins.open {
            let bound = apart(&extents[i], &extents[j]);
            // Extents that overlap say nothing about the parts: only apart ones can be spared.
            if bound > 0.0 && bound >= best {
                continue;
            }
            let upright = || part(boxes, capsules, i).gap(&part(boxes, capsules, j));
            // Boxes as they stand turned; the upright ones round them are never further apart.
            let gap = match (standing(parts, i), standing(parts, j)) {
                (Some(a), _) if j >= boxes.len() => {
                    let c = &capsules[j - boxes.len()];
                    a.facing(|axis| axis.nearest(c)).capsule_gap(c, best)
                }
                (Some(a), Some(b)) if (a.turned() || b.turned()) && upright() < best => {
                    let (a, b) = (a.facing(|axis| b.nearest(axis)), b.facing(|axis| a.nearest(axis)));
                    turned_gap(&a, &b, best)
                }
                _ => upright(),
            };
            if gap < best {
                (best, found) = (gap, Some((i, j)));
            }
        }
        if let Some((i, j)) = found {
            let body = |k: usize| if k < boxes.len() { Body::Box(k) } else { Body::Capsule(k - boxes.len()) };
            self.own = Some(SelfClearance { clearance: best, bodies: [body(i), body(j)], pose: pose.to_vec() });
        }
    }
}

/// The joined pairs of `machine`'s own `parts` where it knows them: by the bodies they belong to, or as it names them.
fn named(machine: &dyn Machine, state: &[f64], parts: &OwnParts) -> Option<Vec<(usize, usize)>> {
    parts.joined().or_else(|| machine.connected_bodies(state, parts.boxes.len(), parts.capsules.len()))
}

/// The distance of two extents (least and greatest corner), 0 where they overlap: no more than the clearance of what is in
/// them.
fn apart((lo, hi): &([f64; 3], [f64; 3]), (other_lo, other_hi): &([f64; 3], [f64; 3])) -> f64 {
    (0..3).map(|i| (lo[i] - other_hi[i]).max(other_lo[i] - hi[i]).max(0.0).powi(2)).sum::<f64>().sqrt()
}

/// A box as it stands: its centre, its own size and its attitude; `round` one that stands for the cylinder in it about its
/// own y.
#[derive(Clone, Copy)]
struct Standing {
    centre: [f64; 3],
    size: [f64; 3],
    rot: M3,
    round: bool,
}

/// Box `k` of `parts` as it stands; `None` where the machine tells only the upright one.
fn standing(parts: &OwnParts, k: usize) -> Option<Standing> {
    let &(size, rot) = parts.turns.get(k)?;
    Some(Standing { centre: parts.boxes[k].centre, size, rot, round: parts.round.get(k) == Some(&true) })
}

impl Standing {
    fn turned(&self) -> bool {
        self.round || self.rot != draw::UPRIGHT
    }
    /// A cylinder's middle line, or the box's along its own y.
    fn axis(&self) -> Capsule {
        let half = draw::scale(draw::columns(&self.rot)[1], 0.5 * self.size[1]);
        Capsule { from: draw::sub(self.centre, half), to: draw::add(self.centre, half), radius: 0.0 }
    }
    /// A cylinder's box turned about its axis so that a side faces the other part, whose `nearest` points with the axis
    /// are given (the axis's first): the box is no nearer there than the cylinder, and nowhere further.
    fn facing(&self, nearest: impl FnOnce(&Capsule) -> ([f64; 3], [f64; 3])) -> Self {
        if !self.round {
            return *self;
        }
        let (on, other) = nearest(&self.axis());
        let y = draw::columns(&self.rot)[1];
        let way = draw::sub(other, on);
        let across = draw::sub(way, draw::scale(y, draw::dot(way, y)));
        if draw::norm(across) < 1e-9 {
            return *self;
        }
        Self { rot: draw::facing(y, across), ..*self }
    }
    /// The nearest points of `line` and this box (a cylinder: its axis), the line's first.
    fn nearest(&self, line: &Capsule) -> ([f64; 3], [f64; 3]) {
        if self.round {
            return line.nearest(&self.axis());
        }
        let (p, q, _) = self.own(line).gap(&Aabb { centre: [0.0; 3], size: self.size });
        let out = |v| draw::add(self.centre, draw::apply(&self.rot, v));
        (out(p), out(q))
    }
    /// `c` in the box's own frame.
    fn own(&self, c: &Capsule) -> Capsule {
        let own = |p| draw::apply(&draw::transpose(&self.rot), draw::sub(p, self.centre));
        Capsule { from: own(c.from), to: own(c.to), radius: c.radius }
    }
    /// The clearance to `c`; one no nearer than `best` may come out as any figure from `best` on, for the extents in the box's
    /// own frame tell that without the search of `Capsule::gap`.
    fn capsule_gap(&self, c: &Capsule, best: f64) -> f64 {
        let (c, me) = (self.own(c), Aabb { centre: [0.0; 3], size: self.size });
        let bound = apart(&c.extent(), &me.extent());
        // Beyond rounding, so that the least figure is the same to the bit; overlapping extents say nothing.
        if bound > 0.0 && bound >= best + TOUCHING { bound } else { c.gap(&me).2 }
    }
    /// Its twelve edges.
    fn edges(&self) -> impl Iterator<Item = Capsule> {
        let me = *self;
        let corner = move |c: usize| {
            let own = std::array::from_fn(|k| if (c >> k) & 1 == 1 { 0.5 * me.size[k] } else { -0.5 * me.size[k] });
            draw::add(me.centre, draw::apply(&me.rot, own))
        };
        let ends = (0..8).flat_map(|c| (0..3).filter(move |k| (c >> k) & 1 == 0).map(move |k| (c, c | 1 << k)));
        ends.map(move |(c, d)| Capsule { from: corner(c), to: corner(d), radius: 0.0 })
    }
}

/// The clearance of two boxes as they stand, as `Aabb::gap` has it for upright ones: their distance; where they overlap the
/// least way that parts them, negative. A clearance no nearer than `best` may come out as any figure from `best` on. By
/// the separating axes (Gottschalk 1996: the faces' normals and the edges' cross products): where one parts the boxes, one
/// of the nearest points lies on an edge.
fn turned_gap(a: &Standing, b: &Standing, best: f64) -> f64 {
    let (of_a, of_b, way) = (draw::columns(&a.rot), draw::columns(&b.rot), draw::sub(b.centre, a.centre));
    let half = |axes: &[[f64; 3]; 3], size: &[f64; 3], n: [f64; 3]| {
        (0..3).map(|k| 0.5 * size[k] * draw::dot(axes[k], n).abs()).sum::<f64>()
    };
    let crossed = of_a.iter().flat_map(|u| of_b.iter().map(|v| draw::cross(*u, *v)));
    let along = of_a.iter().chain(&of_b).copied().chain(crossed);
    let mut parted = f64::NEG_INFINITY;
    for n in along {
        let length = draw::norm(n);
        // Edges that run alike add no axis to the faces'.
        if length > 1e-6 {
            let n = draw::scale(n, 1.0 / length);
            parted = parted.max(draw::dot(way, n).abs() - half(&of_a, &a.size, n) - half(&of_b, &b.size, n));
        }
        if parted >= best {
            return parted;
        }
    }
    if parted <= 0.0 {
        return parted;
    }
    let from = |a: &Standing, b: &Standing, least: f64| {
        a.edges().fold(least, |least, edge| least.min(b.capsule_gap(&edge, least)))
    };
    from(b, a, from(a, b, f64::INFINITY))
}

/// A part of the machine as a box or a capsule.
#[derive(Clone, Copy)]
enum Part<'a> {
    Box(&'a Aabb),
    Capsule(&'a Capsule),
}

fn part<'a>(boxes: &'a [Aabb], capsules: &'a [Capsule], i: usize) -> Part<'a> {
    if i < boxes.len() { Part::Box(&boxes[i]) } else { Part::Capsule(&capsules[i - boxes.len()]) }
}

impl Part<'_> {
    fn gap(&self, other: &Part) -> f64 {
        match (self, other) {
            (Part::Box(a), Part::Box(b)) => a.gap(b).2,
            (Part::Capsule(c), Part::Box(b)) | (Part::Box(b), Part::Capsule(c)) => c.gap(b).2,
            (Part::Capsule(a), Part::Capsule(b)) => a.gap_capsule(b),
        }
    }
}

/// How near two parts are to count as touching when they are joined (`joined`): faces drawn at the same place miss
/// each other by rounding (a slide's payload on its carriage stands 7e-18 m off it), and a pair so joined by chance
/// would be judged on that noise.
const TOUCHING: f64 = 1e-9;

/// The pairs of parts not to check against each other: those the machine names (`Machine::connected_bodies`), or else
/// those that touch, overlap or lie closer than `below` to each other now.
fn joined(named: Option<Vec<(usize, usize)>>, boxes: &[Aabb], capsules: &[Capsule], below: f64) -> Joined {
    let n = boxes.len() + capsules.len();
    let pairs = (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j)));
    let open = match named {
        Some(named) => {
            let named: std::collections::HashSet<_> = named.into_iter().map(|(i, j)| (i.min(j), i.max(j))).collect();
            pairs.filter(|pair| !named.contains(pair)).collect()
        }
        None => {
            let gap = |i, j| part(boxes, capsules, i).gap(&part(boxes, capsules, j));
            // (A gap that is no number joins neither.)
            pairs.filter(|&(i, j)| !(gap(i, j) < below || gap(i, j) <= TOUCHING)).collect()
        }
    };
    Joined { counts: (boxes.len(), capsules.len()), open }
}

/// Adds the path through `poses` to `check`: straight from pose to pose, looked at every millimetre (every
/// thousandth of an axis unit) or closer, the machine at rest at each pose with the payload as it is set. The poses say no
/// times, so a moving obstacle counts as all the room it sweeps (`swept`); `check_timed` knows the times.
pub fn check_path(machine: &dyn Machine, obstacles: &[Obstacle], poses: &[Vec<f64>], check: &mut PlanCheck) {
    let points: Vec<(f64, Vec<f64>)> = poses.iter().map(|p| (0.0, p.clone())).collect();
    check_timed(machine, &swept(obstacles, false), &points, 0.0, check);
}

/// `check_path` for poses at times (s, from `now` on): each moving obstacle where it is then, looked at every
/// millimetre it goes too.
pub fn check_timed(
    machine: &dyn Machine,
    obstacles: &[Obstacle],
    points: &[(f64, Vec<f64>)],
    now: f64,
    check: &mut PlanCheck,
) {
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    let mut obstacles = obstacles.to_vec();
    let speed = |o: &Obstacle| match &o.motion {
        None => 0.0,
        Some(Motion { course: Course::Belt { velocity, .. }, .. }) => norm(*velocity),
        Some(Motion { course: Course::Places { places, .. }, .. }) => {
            let way = |w: &[(f64, [f64; 3])]| norm([0, 1, 2].map(|i| w[1].1[i] - w[0].1[i])) / (w[1].0 - w[0].0);
            places.windows(2).map(way).fold(0.0, f64::max)
        }
    };
    let fastest = obstacles.iter().map(speed).fold(0.0, f64::max);
    let mut at = |t: f64, pose: &[f64], previous: Option<(f64, &[f64])>| {
        machine.equilibrium(pose, &mut state, &mut torque);
        obstacles.iter_mut().for_each(|o| o.move_to(now + t));
        // (Without obstacles the bodies are not asked for: drawing them is most of what a look costs.)
        let near = if obstacles.is_empty() { None } else { nearest(&Bodies::of(machine, &state), &obstacles) };
        let gap = near.map_or(f64::INFINITY, |(_, (_, _, gap))| gap);
        check.look_at_own(machine, &state, pose);
        if gap < check.clearance {
            (check.clearance, check.nearest) = (gap, Some(pose.to_vec()));
        }
        if gap <= 0.0 && check.contact.is_none() {
            let mut first = pose.to_vec();
            if let Some((before, from)) = previous {
                let (mut lo, mut hi) = (0., 1.);
                let mut trial = first.clone();
                // Refine only a detected entry. Use the actual moving
                // obstacle at each trial time, even while the tool dwells.
                for _ in 0..20 {
                    let f = 0.5 * (lo + hi);
                    for ((x, &a), &b) in trial.iter_mut().zip(from).zip(pose) {
                        *x = a + f * (b - a);
                    }
                    machine.equilibrium(&trial, &mut state, &mut torque);
                    let bodies = Bodies::of(machine, &state);
                    obstacles.iter_mut().for_each(|o| o.move_to(now + before + f * (t - before)));
                    if nearest(&bodies, &obstacles).is_some_and(|(_, (_, _, g))| g <= 0.) {
                        hi = f;
                        first.clone_from(&trial);
                    } else {
                        lo = f;
                    }
                }
            }
            check.contact = Some(first);
        }
    };
    let Some(((t, first), rest)) = points.split_first() else { return };
    at(*t, first, None);
    let (mut t0, mut from) = (t, first);
    for (i, (t1, to)) in rest.iter().enumerate() {
        let length = from.iter().zip(to).map(|(a, b)| (b - a).powi(2)).sum::<f64>().sqrt();
        let way = length.max(fastest * (t1 - t0));
        // A path that creeps has millions of poses in the same place: the next look is where it has gone somewhere.
        if way < 1e-7 && i + 1 < rest.len() {
            continue;
        }
        let pieces = (way / 1e-3).ceil().max(1.0) as usize;
        let mut previous = from.clone();
        let mut pose = from.clone();
        let mut before = *t0;
        for k in 1..=pieces {
            let f = k as f64 / pieces as f64;
            for ((x, &a), &b) in pose.iter_mut().zip(from).zip(to) {
                *x = a + f * (b - a);
            }
            let t = t0 + f * (t1 - t0);
            at(t, &pose, Some((before, &previous)));
            before = t;
            std::mem::swap(&mut previous, &mut pose);
        }
        (t0, from) = (t1, to);
    }
}

fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// The passes of a conveyor cycle checked as `check_path` does, before they run: planned as the controller plans them
/// (`Conveyor::plan`, without input shaping) from `start` at time 0, each from where the one before ends, for two
/// pitches' worth of parts (all parts of a pitch, twice, so that a pass from the start and one from the place are both
/// there), the payload as the pass holds it. The path between samples 5 ms apart is taken as a line.
fn check_passes(
    machine: &mut dyn Machine,
    obstacles: &[Obstacle],
    conveyor: &mut Conveyor,
    start: &[f64],
    mut check: PlanCheck,
) -> PlanCheck {
    let axes = machine.axes().to_vec();
    let reachable = |pose: &[f64]| crate::control::in_range(&*machine, pose);
    let mut passes = Vec::new();
    let (mut now, mut from) = (0.0, start.to_vec());
    let none = (vec![0.0; axes.len()], 0.0);
    while passes.len() < 2 * conveyor.arrivals.len()
        && let Some(pass) = conveyor.plan(&axes, now, &from, &reachable, &|_, _| false, &none).pass()
    {
        let n = from.len();
        let (mut pos, mut vel, mut acc) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
        pass.at(pass.duration(), &mut pos, &mut vel, &mut acc);
        (now, from) = (pass.start + pass.duration(), pos);
        passes.push(pass);
    }
    check_path(machine, obstacles, std::slice::from_ref(&start.to_vec()), &mut check);
    for pass in &passes {
        let samples = (pass.duration() / 0.005).ceil().max(1.0) as usize;
        let n = start.len();
        let (mut pos, mut vel, mut acc) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
        let mut last: Option<Vec<f64>> = None;
        for i in 0..=samples {
            let t = pass.duration() * i as f64 / samples as f64;
            pass.at(t, &mut pos, &mut vel, &mut acc);
            machine.set_payload_attached(pass.holds(t));
            if let Some(last) = &last {
                check_path(machine, obstacles, &[last.clone(), pos.clone()], &mut check);
            }
            last = Some(pos.clone());
        }
    }
    check
}

/// The configured cycle checked as `check_path` does, before it runs: from the start pose to the first segment's
/// target with the payload attached (as the controller starts), then each segment from the target before it with the
/// payload as that one left it, and round from the last to the first again. A segment with via points takes the path
/// the planner times through them; the straight moves are taken as lines, which corner blending would cut short (the
/// simulation itself is checked as it runs). The machine's own parts are checked against each other along the way
/// (`PlanCheck::own`, with `own_limit` as the distance under which parts at the start pose are joined,
/// `PlanCheck::at_start`).
/// `None` without obstacles where the machine has no two parts to check (or the cycle cannot be read: then it is
/// not checked, where with obstacles it is an error). With `[conveyor]` the passes are checked instead
/// (`check_passes`).
pub fn check_cycle(entry: &MachineEntry, cfg: &Config) -> Result<Option<PlanCheck>, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let obstacles = swept(&obstacles(cfg)?, true).into_owned();
    match cycle_check(entry, cfg, &obstacles) {
        Ok(check) => Ok((!obstacles.is_empty() || check.own.is_some()).then_some(check)),
        Err(_) if obstacles.is_empty() => Ok(None),
        Err(e) => Err(e),
    }
}

fn cycle_check(entry: &MachineEntry, cfg: &Config, obstacles: &[Obstacle]) -> Result<PlanCheck, ConfigError> {
    let mut machine = (entry.build)(cfg)?;
    let start = crate::sim::start_pose(cfg, machine.as_ref())?;
    let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.set_payload_attached(true);
    machine.equilibrium(&start, &mut state, &mut torque);
    let mut check = PlanCheck::at_start(own_limit(cfg)?, machine.as_ref(), &state, &start, || (entry.build)(cfg))?;
    if obstacles.is_empty() && !check.has_pairs() {
        return Ok(PlanCheck::default());
    }
    if let Some(mut conveyor) = crate::conveyor::Conveyor::from_config(cfg, machine.axes().len())? {
        return Ok(check_passes(machine.as_mut(), obstacles, &mut conveyor, &start, check));
    }
    let (cycle, tolerance) = (
        cfg.positive("profile.cycle_s")?,
        crate::path::Tolerance {
            path: cfg.non_negative("profile.path_tolerance_m")?,
            corner: cfg.non_negative("profile.corner_tolerance_m")?,
        },
    );
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
    let mut segments = Vec::new();
    for (i, segment) in cfg.array("cycle.segment")?.iter().enumerate() {
        let bad = || ConfigError::Invalid(format!("cycle.segment[{i}]"));
        let target: Vec<f64> =
            segment.get("target").and_then(|t| t.as_array()).ok_or_else(bad)?.iter().filter_map(number).collect();
        let payload = segment.get("payload").and_then(|p| p.as_bool()).ok_or_else(bad)?;
        let via: Option<Vec<Vec<f64>>> = match segment.get("via") {
            None => None,
            Some(points) => Some(
                points
                    .as_array()
                    .ok_or_else(bad)?
                    .iter()
                    .map(|p| p.as_array().map(|p| p.iter().filter_map(number).collect()))
                    .collect::<Option<_>>()
                    .ok_or_else(bad)?,
            ),
        };
        // With `corners_m`: lines through the via points, their corners rounded within it (`control::lines_through`).
        let corner = segment.get("corners_m").and_then(number);
        segments.push((target, payload, via.map(|v| (v, corner)), i));
    }
    check_path(machine.as_ref(), obstacles, std::slice::from_ref(&start), &mut check);
    let n = segments.len();
    // Leg k ends at segment k; leg n is the way round from the last segment to the first.
    for k in (0..=n).filter(|_| n > 0) {
        let (from, payload) =
            if k == 0 { (start.clone(), true) } else { (segments[k - 1].0.clone(), segments[k - 1].1) };
        let (target, _, via, i) = &segments[k % n];
        machine.set_payload_attached(payload);
        let poses = match via {
            None => vec![from, target.clone()],
            Some((points, corner)) => {
                let pieces = match corner {
                    Some(_) => crate::control::lines_through(points, target),
                    None => crate::control::via_pieces(points, target),
                };
                let tolerance = crate::path::Tolerance { corner: corner.unwrap_or(tolerance.corner), ..tolerance };
                let planned =
                    crate::path::plan(machine.axes(), &from, &pieces, cycle, tolerance, crate::path::ARC_SLACK)
                        .map_err(|_| ConfigError::Invalid(format!("cycle.segment[{i}].via")))?;
                std::iter::once(from).chain(planned.into_iter().map(|(_, pose)| pose)).collect()
            }
        };
        check_path(machine.as_ref(), obstacles, &poses, &mut check);
    }
    Ok(check)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(x: f64) -> Aabb {
        Aabb { centre: [x, 0.0, 0.0], size: [0.1; 3] }
    }

    /// Two 0.1 m cubes, the second first 0.2 m clear of the first (x = 0.3: faces at 0.05 and 0.25) and then at
    /// x = 0.103 (faces at 0.05 and 0.053): 3 mm apart. With 5 mm kept the 3 mm fails and names both boxes, the 0.2 m
    /// before it does not; with 2 mm kept the 3 mm passes. Fails if the pair is not looked at, or is judged without the
    /// limit.
    #[test]
    fn two_boxes_3_mm_apart_fail_a_clearance_of_5_mm_and_name_both() {
        let mut check = PlanCheck::keeping(0.005);
        check.look_at_parts(&[cube(0.0), cube(0.3)], &[], || None, &[0.3]);
        let own = check.own.clone().unwrap();
        assert!((own.clearance - 0.2).abs() < 1e-12 && !check.own_fails(0.005), "{own:?}");
        check.look_at_parts(&[cube(0.0), cube(0.103)], &[], || None, &[0.103]);
        let own = check.own.clone().unwrap();
        assert!((own.clearance - 0.003).abs() < 1e-12, "{own:?}");
        assert_eq!((own.bodies, own.pose), ([Body::Box(0), Body::Box(1)], vec![0.103]));
        assert!(check.own_fails(0.005) && !check.own_fails(0.002));
    }

    /// Beside a 0.1 m cube at the origin, at (0.2, 0.2, 0): a cube of 0.1 m turned 45 deg about z, whose face looks at the
    /// first one's edge at (0.05, 0.05), and a standing cylinder of radius 0.05. Both are 0.2 sqrt 2 - 0.05 sqrt 2 - 0.05 =
    /// 0.162132 m off along the diagonal. The boxes round them along the axes are only (0.2 - 0.05 sqrt 2 - 0.05) sqrt 2 =
    /// 0.112132 m and (0.2 - 0.05 - 0.05) sqrt 2 = 0.141421 m off. Fails if those are taken instead.
    #[test]
    fn a_turned_cube_and_a_cylinder_are_judged_as_they_stand() {
        use sim_core::{Part, Shape, draw};
        let h = 0.5f64.sqrt();
        let turned = [[h, h, 0.0], [-h, h, 0.0], [0.0, 0.0, 1.0]];
        let upright = draw::facing([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let cube = |at| Part::new("cube", Shape::Box { size: [0.1; 3] }, at, [0.5; 3]);
        let post = Part::new("post", Shape::Cylinder { radius: 0.05, length: 0.1 }, [0.2, 0.2, 0.0], [0.5; 3]);
        for other in [cube([0.2, 0.2, 0.0]).facing(turned), post.facing(upright)] {
            let id = other.id;
            let mut at = 0..;
            let parts = OwnParts::drawn(&[cube([0.0; 3]), other], Vec::new(), |_, _| at.next());
            let mut check = PlanCheck::default();
            check.look_at_turned(&parts, || parts.joined(), &[0.0]);
            let gap = check.own.unwrap().clearance;
            assert!((gap - (0.15 * 2.0f64.sqrt() - 0.05)).abs() < 1e-9, "{id}: {gap}");
        }
    }

    /// Two bars, one of them turned about all three axes and moved past the other: the clearance is the least of the 24
    /// edges' against the other bar, to the bit, whichever edges `capsule_gap` spares itself.
    #[test]
    fn the_edges_spared_do_not_change_the_clearance_of_two_turned_bars() {
        use sim_core::draw;
        let still = Standing { centre: [0.0; 3], size: [0.4, 0.05, 0.1], rot: draw::UPRIGHT, round: false };
        let mut judged = 0;
        for k in 0..40 {
            let turn = 0.17 * f64::from(k);
            let rot = draw::compose(&draw::about([0.0, 0.0, 1.0], turn), &draw::about([1.0, 0.0, 0.0], 0.7 * turn));
            let centre = [0.3 - 0.015 * f64::from(k), 0.12 + 0.002 * f64::from(k), 0.1];
            let bar = Standing { centre, size: [0.03, 0.3, 0.06], rot, round: false };
            let gap = turned_gap(&still, &bar, f64::INFINITY);
            if gap > 0.0 {
                let to = |b: &Standing, edge| b.own(&edge).gap(&Aabb { centre: [0.0; 3], size: b.size }).2;
                let all = still.edges().map(|e| to(&bar, e)).chain(bar.edges().map(|e| to(&still, e)));
                assert_eq!(gap, all.fold(f64::INFINITY, f64::min), "{k}");
                judged += 1;
            }
        }
        assert!(judged > 10, "{judged}");
    }

    /// The same two cubes but named as joined: nothing is left to check, which says "not checked", not "clear".
    #[test]
    fn joined_parts_are_skipped_and_leave_the_check_not_made() {
        let mut check = PlanCheck::keeping(0.005);
        check.look_at_parts(&[cube(0.0), cube(0.3)], &[], || Some(vec![(1, 0)]), &[0.3]);
        check.look_at_parts(&[cube(0.0), cube(0.103)], &[], || panic!("asked again for the same parts"), &[0.1]);
        assert_eq!(check.own, None);
        assert!(!check.own_fails(0.005));
    }

    /// One part, none, or a part and nothing else: not checked, whatever the pose.
    #[test]
    fn fewer_than_two_parts_are_not_checked() {
        let mut check = PlanCheck::keeping(0.005);
        check.look_at_parts(&[cube(0.0)], &[], || None, &[0.0]);
        check.look_at_parts(&[], &[], || None, &[0.0]);
        assert_eq!(check.own, None);
    }

    /// Without a say of the machine, parts that touch or lie closer than the clearance at the first pose are joined: two
    /// cubes 3 mm apart from the start are not reported at 3 mm (the rule cannot see them). Fails if the first pose
    /// does not join.
    #[test]
    fn parts_in_contact_at_the_first_pose_are_taken_as_joined() {
        let mut check = PlanCheck::keeping(0.005);
        check.look_at_parts(&[cube(0.0), cube(0.103)], &[], || None, &[0.0]);
        check.look_at_parts(&[cube(0.0), cube(0.101)], &[], || None, &[1.0]);
        assert_eq!(check.own, None);
        // Overlapping ones join with no clearance asked for as well.
        let mut check = PlanCheck::default();
        check.look_at_parts(&[cube(0.0), cube(0.05)], &[], || None, &[0.0]);
        assert_eq!(check.own, None);
    }

    /// A capsule along x from the origin to (1, 0, 0), radius 0.01, and one along y through x = 0.5 at height 0.05,
    /// radius 0.02: the segments cross 0.05 m apart in z, so the clearance is 0.05 - 0.01 - 0.02 = 0.02. A 0.1 m cube at
    /// (0.5, 0.5, 0.5) has its lowest face at z = 0.45: 0.45 - 0.01 = 0.44 m from the first capsule and 0.4 - 0.02 =
    /// 0.38 m from the second, so the capsules are the nearest pair.
    #[test]
    fn capsules_and_boxes_are_judged_by_their_surfaces() {
        let along_x = Capsule { from: [0.0; 3], to: [1.0, 0.0, 0.0], radius: 0.01 };
        let along_y = Capsule { from: [0.5, -1.0, 0.05], to: [0.5, 1.0, 0.05], radius: 0.02 };
        let high = Aabb { centre: [0.5, 0.5, 0.5], size: [0.1; 3] };
        let mut check = PlanCheck::default();
        check.look_at_parts(&[high], &[along_x, along_y], || Some(Vec::new()), &[0.0]);
        let own = check.own.unwrap();
        assert!((own.clearance - 0.02).abs() < 1e-12, "{own:?}");
        assert_eq!(own.bodies, [Body::Capsule(0), Body::Capsule(1)]);
    }
}
