//! From a task to a machine (`design`): sizes, place, pace and motors searched together, and of everything simulated the
//! cheapest, the fastest and the most economical one that passes every check.
//!
//! 1. Geometry: a Latin hypercube over the machine's dimensions (`design::dimensions`) and, for a free mount, its place.
//!    A set that does not reach the task, or does not fit the room, is out: that is exact.
//! 2. The rigid model (`screen`) sorts the rest. It refuses nothing: friction and settling decide the borderline cases.
//! 3. The best of them, and some drawn at random from the rest, are simulated with every motor of the supply. Where one of
//!    the random ones wins, the sorting was poor, and the result says so (`Design::surprise`).
//! 4. Around the three best sets smaller steps, with the motors that did well there, and other gearboxes for the best one.
//! 5. The fastest is driven faster until a check fails; the three are judged in the error bands of the config's `[bounds]`.
//!
//! The cycle time of the task is a condition, not a wish: each set runs at the pace that keeps it, and one that misses it
//! is no proposal but is named among `Design::near`. The same task with the same seed gives the same answer. What comes
//! out is the best found, not the best there is.

use crate::analysis::{non_dominated_indices, on_all_cores, verdict_bands};
use crate::catalog::{self, Options, PriceList, apply_prices};
use crate::control::CyclePlan;
use crate::screen::{Screen, plain, screen};
use crate::task::{Mount, Placed, Refusal, Task, placed, task_config_at};
use crate::why::{Standing, standing};
use crate::{design, space};
use sim_core::testkit::Noise;
use sim_core::{Config, ConfigError, MachineEntry, Translations};
use std::sync::Mutex;

/// How much to look at.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Effort {
    /// Sets of dimensions weighed on the rigid machine.
    pub sets: usize,
    /// How many of the best are simulated, and how many drawn from the rest.
    pub best: usize,
    pub random: usize,
    /// Steps of the refinement around each of the three best.
    pub steps: usize,
    pub seed: u64,
    /// The proposals judged in the error bands too.
    pub bands: bool,
}

impl Default for Effort {
    fn default() -> Self {
        Effort { sets: 2000, best: 50, random: 10, steps: 20, seed: 1, bands: true }
    }
}

impl Effort {
    /// A first look: some ten times quicker.
    pub fn quick() -> Self {
        Effort { sets: 400, best: 5, random: 1, steps: 4, bands: false, ..Effort::default() }
    }
}

/// What the search takes its parts from: the supplies per config, the motors it may take, a series of gearboxes to try
/// for the best set (`None`: only the config's), and the user's prices.
pub struct Parts<'a> {
    pub supplies: &'a (dyn Fn(&Config) -> Vec<&'static str> + Sync),
    pub wanted: &'a (dyn Fn(&str) -> bool + Sync),
    pub gearboxes: Option<&'a str>,
    pub prices: Option<&'a PriceList>,
}

/// A machine that does the task: its dimensions, where it stands, how fast it is driven, its motors, and how it does.
#[derive(Debug, Clone)]
pub struct Proposal {
    pub machine: &'static str,
    /// The dimensions the search chose, by config key.
    pub sizes: Vec<(String, f64)>,
    /// How the task lies in the machine's tool coordinates.
    pub placed: Placed,
    /// The axes' speed limits times this, their acceleration times its square, their jerk times its cube.
    pub pace: f64,
    pub motor: &'static str,
    pub gearbox: String,
    pub drive: &'static str,
    pub supply: &'static str,
    pub standing: Standing,
    /// Motors, gearboxes, axis and the machine's own structure (`design::structure_mass`), kg; the frame is not in it.
    pub weight: f64,
    /// The bought parts at the user's prices; `None` without a list or where a part has none.
    pub price: Option<f64>,
    pub parts: Vec<(String, f64)>,
    /// Drawn at random, not chosen by the rigid model.
    pub random: bool,
    /// The checks it fails somewhere in the error bands, where it was judged there.
    pub bands: Option<Vec<&'static str>>,
    /// The whole config, its parts by name: what a front end opens as a machine.
    pub config: Config,
}

impl Proposal {
    /// Whether it passes every check and keeps the task's time.
    pub fn meets(&self, task: &Task) -> bool {
        self.standing.passes() && task.cycle_time_s.is_none_or(|t| self.standing.duration <= t + 1e-9)
    }

    /// What it costs: the price, else the weight in its place.
    pub fn cost(&self) -> f64 {
        self.price.unwrap_or(self.weight)
    }

    /// "Upper arm 0.300, forearm 0.800": the chosen dimensions by name.
    pub fn sizes_text(&self, tr: &Translations) -> String {
        let of = |(key, v): &(String, f64)| format!("{} {v:.3}", crate::why::value_name(key, tr));
        self.sizes.iter().map(of).collect::<Vec<_>>().join(", ")
    }

    /// "1FK2104-4AF + PLE60-5".
    pub fn parts_text(&self) -> String {
        [self.motor, self.gearbox.as_str()].into_iter().filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" + ")
    }

    fn same(&self, other: &Proposal) -> bool {
        (self.machine, &self.sizes, &self.placed, self.pace, self.motor, &self.gearbox, self.drive, self.supply)
            == (
                other.machine,
                &other.sizes,
                &other.placed,
                other.pace,
                other.motor,
                &other.gearbox,
                other.drive,
                other.supply,
            )
    }
}

/// What the search found.
#[derive(Debug, Clone, Default)]
pub struct Design {
    /// Everything simulated.
    pub all: Vec<Proposal>,
    /// The cheapest, the fastest and the most economical in `all` that do the task; the same place twice where one is
    /// both. `None` where nothing does it.
    pub proposals: Option<[usize; 3]>,
    /// Whether the cheapest is so by price; else by weight, the lightest.
    pub priced: bool,
    /// Those of `all` that do the task and that no other beats in cost, time and energy at once.
    pub front: Vec<usize>,
    /// The nearest ones that do not do the task, nearest first, five at most.
    pub near: Vec<usize>,
    /// How many sets were ruled out before the simulation, by reason (a translation key), most first.
    pub ruled_out: Vec<(String, usize)>,
    /// How many simulated combinations gave no whole cycle, by reason (a translation key), most first.
    pub failed: Vec<(String, usize)>,
    /// One drawn at random is among the proposals: the rigid model sorted poorly here.
    pub surprise: bool,
    /// How many sets were weighed.
    pub sets: usize,
}

/// The proposals' names, in the order of `Design::proposals`; the first is by price or by weight (`Design::priced`).
pub fn roles(priced: bool) -> [&'static str; 3] {
    [if priced { "design-cheapest" } else { "design-lightest" }, "design-fastest", "design-economical"]
}

impl Design {
    /// The result in sentences: the proposals, or what comes nearest and why nothing does the task. `name` is a machine's
    /// name by its id.
    pub fn sentences(&self, name: &dyn Fn(&str) -> String, tr: &Translations) -> Vec<String> {
        let mut out = vec![tr.tr_arg("design-weighed", &format!("{} / {}", self.sets, self.all.len()))];
        let line = |p: &Proposal| {
            let (machine, sizes, parts) = (name(p.machine), p.sizes_text(tr), p.parts_text());
            let price = p.price.map_or(String::new(), |v| format!(", {v:.2}"));
            format!("{machine}, {sizes}; {parts}; {:.1} kg{price}; {}", p.weight, p.standing.text(tr))
        };
        if let Some(proposals) = self.proposals {
            let roles = roles(self.priced);
            for (k, key) in roles.into_iter().enumerate() {
                if let Some(same) = proposals[..k].iter().position(|i| *i == proposals[k]) {
                    out.push(format!("{}: {}", tr.tr(key), tr.tr_arg("design-same", tr.tr(roles[same]))));
                    continue;
                }
                let p = &self.all[proposals[k]];
                out.push(format!("{}: {}", tr.tr(key), line(p)));
                if let Some(bands) = p.bands.as_ref().filter(|b| !b.is_empty()) {
                    let checks = crate::report::check_labels(&bands.join(", "), false, tr);
                    out.push(format!("  {}", tr.tr_arg("design-bands", &checks)));
                }
            }
        } else {
            out.push(tr.tr("design-none").to_string());
            for i in &self.near {
                let p = &self.all[*i];
                let why = if p.standing.passes() {
                    tr.tr("design-too-slow").to_string()
                } else {
                    crate::report::check_labels(&p.standing.fails.join(", "), false, tr)
                };
                out.push(format!("  {}: {why}", line(p)));
            }
        }
        out.extend(self.notes(tr));
        out
    }

    /// What there is to know about the proposals, and why other combinations are not among them.
    pub fn notes(&self, tr: &Translations) -> Vec<String> {
        let mut out = Vec::new();
        if self.proposals.is_some() {
            let said =
                [(!self.priced, "design-weight-note"), (self.surprise, "design-surprise"), (true, "design-best-found")];
            out.extend(said.into_iter().filter(|(so, _)| *so).map(|(_, key)| tr.tr(key).to_string()));
        }
        for (key, list) in [("design-failed", &self.failed), ("design-ruled-out", &self.ruled_out)] {
            for (reason, count) in list {
                let reason = if tr.has(reason) { tr.tr(reason) } else { reason };
                out.push(tr.tr_arg(key, &format!("{count} × {reason}")));
            }
        }
        out
    }
}

/// A machine being designed: its config with the parts in, and what may change.
struct Subject<'a> {
    entry: &'static MachineEntry,
    base: Config,
    task: &'a Task,
    dims: Vec<design::Dimension>,
    /// The dimensions the task fixes (`Task::sizes`).
    fixed: Vec<(String, f64)>,
    free: bool,
    /// What a cycle takes beyond its plan, s: each move ends on a cycle of the controller, and the tool settles.
    beyond: f64,
    /// Why combinations gave no cycle to judge, each with how often.
    refused: Mutex<Vec<(String, usize)>>,
}

/// A set of values, each 0 to 1 over its range: the dimensions, then for a free mount the place along x, y, z and the turn.
type Values = Vec<f64>;

/// A set that reaches its task: the config the machine runs, before the loops are retuned.
struct Made {
    config: Config,
    sizes: Vec<(String, f64)>,
    placed: Placed,
    pace: f64,
}

impl Subject<'_> {
    /// How many values a set has.
    fn count(&self) -> usize {
        self.dims.len() + if self.free { 4 } else { 0 }
    }

    /// The set of the machine as it is, its task in the middle.
    fn shipped(&self) -> Values {
        let own = self.dims.iter().map(|d| {
            let now = self.base.f64(&d.key).unwrap_or(d.min);
            ((now - d.min) / (d.max - d.min)).clamp(0.0, 1.0)
        });
        own.chain([0.5, 0.5, 0.5, 0.0]).take(self.count()).collect()
    }

    /// The machine of a set with the task on it, at the pace `at` or the one that keeps the task's time.
    fn made(&self, set: &[f64], at: Option<f64>) -> Result<Made, Refusal> {
        let failed = |e: ConfigError| Refusal { key: e.key(), detail: e.detail().to_string() };
        let shipped = self.shipped();
        let sizes: Vec<(String, f64)> = (self.dims.iter().zip(set).zip(&shipped))
            .map(|((d, u), own)| {
                let as_is = self.base.f64(&d.key).ok().filter(|v| u == own && (d.min..=d.max).contains(v));
                // Tenths of a millimetre: a dimension nobody can make finer needs no more digits.
                let value = ((d.min + u * (d.max - d.min)) * 1e4).round() / 1e4;
                (d.key.clone(), as_is.unwrap_or(value.clamp(d.min, d.max)))
            })
            .chain(self.fixed.iter().cloned())
            .collect();
        let sized = design::sized(self.entry, &self.base, &sizes).map_err(failed)?;
        let machine = (self.entry.build)(&sized)
            .map_err(|e| Refusal { key: "design-cannot-build", detail: format!("{}: {}", e.key(), e.detail()) })?;
        let mut at_place = placed(self.entry, machine.as_ref(), self.task)?;
        if self.free {
            let own = &set[self.dims.len()..];
            for (id, u) in ["x", "y", "z"].iter().zip(own) {
                if let Some(i) = machine.axes().iter().position(|a| a.id == *id && a.unit == "m") {
                    let a = &machine.axes()[i];
                    at_place.origin[i] = ((a.min + u * (a.max - a.min)) * 1e4).round() / 1e4;
                }
            }
            at_place.turn = (own[3] * 4.0).floor().clamp(0.0, 3.0) * std::f64::consts::FRAC_PI_2;
        }
        let mut config = task_config_at(self.entry, &sized, machine.as_ref(), self.task, &at_place)?;
        let pace = match at {
            Some(pace) => pace,
            None => self.pace_for(&config, machine.as_ref()).map_err(failed)?,
        };
        paced(&mut config, pace).map_err(failed)?;
        Ok(Made { config, sizes, placed: at_place, pace })
    }

    /// The pace that keeps the task's time with what the cycle takes beyond its plan; 1 without a time or for a cycle the plan cannot tell.
    fn pace_for(&self, config: &Config, machine: &dyn sim_core::Machine) -> Result<f64, ConfigError> {
        let Some(time) = self.task.cycle_time_s else { return Ok(1.0) };
        Ok(CyclePlan::of(config, machine)?.map_or(1.0, |plan| {
            (plan.pace_for((time - self.beyond).max(0.1 * time), SLOWEST, FASTEST) * 1e3).ceil() / 1e3
        }))
    }

    /// What the rigid model says to a set.
    fn weigh(&self, set: &[f64]) -> Result<Screen, Refusal> {
        let refused = |key: &'static str| Refusal { key, detail: String::new() };
        let made = self.made(set, None)?;
        let failed = |e: ConfigError| Refusal { key: e.key(), detail: e.detail().to_string() };
        let mut machine = (self.entry.build)(&made.config).map_err(failed)?;
        if let Some(room) = space::given(&made.config).map_err(failed)? {
            let of = space::footprint(machine.as_ref(), &plain(&made.config).map_err(failed)?, 4).map_err(failed)?;
            if of.is_some_and(|of| space::margin(&room, &of) < 0.0) {
                return Err(refused("check-fits-space"));
            }
        }
        let screened = screen(machine.as_mut(), &made.config).map_err(refused)?;
        let limit = made.config.f64("ratings.max_condition_number").unwrap_or(f64::INFINITY);
        if screened.condition.is_some_and(|c| c > limit) {
            return Err(refused("check-singularity"));
        }
        Ok(screened)
    }

    /// Simulates a set with the motors `wanted` takes and says how each one does.
    fn simulate(
        &self,
        set: &[f64],
        pace: Option<f64>,
        parts: &Parts,
        wanted: &dyn Fn(&str) -> bool,
        gearboxes: Option<&str>,
        random: bool,
    ) -> Vec<Proposal> {
        let Ok(made) = self.made(set, pace) else { return Vec::new() };
        let Ok(config) = design::retuned_for(self.entry, &self.base, made.config) else { return Vec::new() };
        let options = Options { gearboxes, ..Options::default() };
        let supplies = (parts.supplies)(&self.base);
        let takes = |article: &str| (parts.wanted)(article) && wanted(article);
        let Ok(mut found) = catalog::search(self.entry, &config, &supplies, &takes, &options) else {
            return Vec::new();
        };
        if let Some(list) = parts.prices {
            apply_prices(&mut found, list);
        }
        let own = design::structure_mass(self.entry, &config).unwrap_or(0.0);
        found
            .into_iter()
            .filter_map(|c| {
                let Some((load, judged)) = c.result else {
                    count(&mut self.refused.lock().unwrap_or_else(|e| e.into_inner()), c.refused);
                    return None;
                };
                let mut named = config.clone();
                for (key, value) in [
                    ("motor", c.article),
                    ("motor_supply", c.supply),
                    ("gearbox", c.gearbox.as_str()),
                    ("drive", c.drive),
                ] {
                    if !value.is_empty() {
                        named.set_text(&format!("parts.{key} = {value:?}")).ok()?;
                    }
                }
                // With the drives' own losses, which come with the drive named.
                let resolved = catalog::resolve(self.entry, &named).ok()?;
                Some(Proposal {
                    machine: self.entry.id,
                    sizes: made.sizes.clone(),
                    placed: made.placed.clone(),
                    pace: made.pace,
                    motor: c.article,
                    gearbox: c.gearbox,
                    drive: c.drive,
                    supply: c.supply,
                    standing: Standing::of(&resolved, load, judged),
                    weight: c.cost + own,
                    price: c.price,
                    parts: c.parts,
                    random,
                    bands: None,
                    config: named,
                })
            })
            .collect()
    }
}

/// The paces the search may drive a machine at, against its config's limits.
const SLOWEST: f64 = 0.2;
const FASTEST: f64 = 4.0;

/// Every axis's speed limit times `pace`, its acceleration limit times the square, its jerk limit times the cube: each move
/// then takes its time over `pace`.
fn paced(cfg: &mut Config, pace: f64) -> Result<(), ConfigError> {
    if pace == 1.0 {
        return Ok(());
    }
    for (path, _) in cfg.leaves() {
        let leaf = path.strip_prefix("axis.").and_then(|rest| rest.split('.').nth(1)).unwrap_or("");
        let factor = match leaf {
            l if l.starts_with("max_velocity_") => pace,
            l if l.starts_with("max_acceleration_") => pace * pace,
            l if l.starts_with("max_jerk_") => pace.powi(3),
            _ => continue,
        };
        let value = cfg.f64(&path)? * factor;
        catalog::set(cfg, &path, value)?;
    }
    Ok(())
}

/// A Latin hypercube: every value's range in `count` equal parts, each part once, each value in an order of its own.
fn hypercube(count: usize, values: usize, noise: &mut Noise) -> Vec<Values> {
    let mut out = vec![vec![0.0; values]; count];
    for v in 0..values {
        let mut order: Vec<usize> = (0..count).collect();
        for i in (1..count).rev() {
            order.swap(i, (noise.uniform() * (i + 1) as f64) as usize);
        }
        for (set, part) in out.iter_mut().zip(order) {
            set[v] = (part as f64 + noise.uniform()) / count as f64;
        }
    }
    out
}

/// One more of `key`.
fn count(of: &mut Vec<(String, usize)>, key: &str) {
    match of.iter_mut().find(|(k, _)| k == key) {
        Some((_, n)) => *n += 1,
        None if !key.is_empty() => of.push((key.to_string(), 1)),
        None => {}
    }
}

/// The three goals, in the order of `Design::proposals`.
const GOALS: [By; 3] =
    [|p| [p.cost(), p.standing.energy], |p| [p.standing.duration, p.cost()], |p| [p.standing.energy, p.cost()]];

/// The best of `all` at each goal among those that do the task (`Proposal::meets`), with the parts the user priced where
/// `priced`; the front; and the nearest of the others.
pub fn judge(task: &Task, mut all: Vec<Proposal>, prices: bool) -> Design {
    // The same thing simulated twice is one thing.
    let mut kept: Vec<Proposal> = Vec::new();
    for p in all.drain(..) {
        if !kept.iter().any(|k| k.same(&p)) {
            kept.push(p);
        }
    }
    let all = kept;
    let meeting: Vec<usize> = (0..all.len()).filter(|i| all[*i].meets(task)).collect();
    // By price only where the ones to compare all have one.
    let priced = prices && meeting.iter().any(|i| all[*i].price.is_some());
    let comparable = |i: &usize| !priced || all[*i].price.is_some();
    let of: Vec<usize> = meeting.iter().copied().filter(comparable).collect();
    let less = |a: [f64; 2], b: [f64; 2]| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1]));
    let best = |goal: By, from: &[usize]| from.iter().copied().min_by(|a, b| less(goal(&all[*a]), goal(&all[*b])));
    let proposals = match (best(GOALS[0], &of), best(GOALS[1], &meeting), best(GOALS[2], &meeting)) {
        (Some(a), Some(b), Some(c)) => Some([a, b, c]),
        _ => None,
    };
    let figures: Vec<Vec<f64>> =
        of.iter().map(|i| vec![all[*i].cost(), all[*i].standing.duration, all[*i].standing.energy]).collect();
    let mut front: Vec<usize> = non_dominated_indices(&figures).into_iter().map(|k| of[k]).collect();
    front.sort_by(|a, b| all[*a].standing.duration.total_cmp(&all[*b].standing.duration));
    // How far beyond: the check furthest over its limit, or the time over the time asked for.
    let over = |p: &Proposal| {
        let late = task.cycle_time_s.map_or(0.0, |t| p.standing.duration / t);
        if p.standing.passes() { late } else { late.max(p.standing.utilisation()) }
    };
    let mut near: Vec<usize> = (0..all.len()).filter(|i| !all[*i].meets(task)).collect();
    near.sort_by(|a, b| over(&all[*a]).total_cmp(&over(&all[*b])));
    // One line per machine: with the motors it comes nearest with.
    let mut told: Vec<usize> = Vec::new();
    for i in near {
        let same = |k: &usize| {
            (all[*k].machine, &all[*k].sizes, &all[*k].placed) == (all[i].machine, &all[i].sizes, &all[i].placed)
        };
        if told.len() < 5 && !told.iter().any(same) {
            told.push(i);
        }
    }
    let near = told;
    let surprise = proposals.is_some_and(|p| p.iter().any(|i| all[*i].random));
    Design { all, proposals, priced, front, near, surprise, ..Design::default() }
}

/// Designs a machine of each of `machines` for a task and compares them. Everything simulated is given to `seen` as it
/// comes, so that a front end can show it, judge it on the way (`judge`), and keep it where the job is cancelled. `Err`
/// only where a config cannot be read; a task no machine can do gives a `Design` that says why (`near`, `ruled_out`).
pub fn design(
    task: &Task,
    machines: &[(&'static MachineEntry, Config)],
    parts: &Parts,
    effort: Effort,
    seen: &dyn Fn(&[Proposal]),
) -> Result<Design, ConfigError> {
    let mut all: Vec<Proposal> = Vec::new();
    let mut ruled_out: Vec<(String, usize)> = Vec::new();
    let mut failed: Vec<(String, usize)> = Vec::new();
    let mut sets_weighed = 0;
    for (entry, cfg) in machines {
        let (mut dims, mut fixed) = (Vec::new(), Vec::new());
        for mut d in design::dimensions(entry) {
            if let Some((_, [least, most])) = task.sizes.iter().find(|(key, _)| *key == d.key) {
                (d.min, d.max) = (d.min.max(*least), d.max.min(*most));
                if d.min > d.max {
                    return Err(ConfigError::Part("error-design-range", format!("{}: {least} .. {most}", d.key)));
                }
            }
            if d.min == d.max { fixed.push((d.key, d.min)) } else { dims.push(d) }
        }
        let mut subject = Subject {
            entry,
            fixed,
            base: catalog::resolve_but(entry, cfg, "brake")?,
            task,
            dims,
            free: task.mount == Mount::Free,
            refused: Mutex::default(),
            beyond: 0.01 * task.cycle_time_s.unwrap_or(0.0),
        };
        let mut noise = Noise(effort.seed);
        let mut sets = vec![subject.shipped()];
        if subject.count() > 0 {
            sets.extend(hypercube(effort.sets.saturating_sub(1), subject.count(), &mut noise));
        }
        sets_weighed += sets.len();
        let weighed = on_all_cores(sets.len(), |i| subject.weigh(&sets[i]));
        let mut fit: Vec<(usize, f64)> = Vec::new();
        for (i, w) in weighed.into_iter().enumerate() {
            match w {
                Ok(screened) => fit.push((i, screened.strain())),
                Err(refusal) => count(&mut ruled_out, refusal.key),
            }
        }
        // The machine as it is first, then by the strain of its motors.
        fit.sort_by(|a, b| (a.0 != 0).cmp(&(b.0 != 0)).then(a.1.total_cmp(&b.1)));
        let mut chosen: Vec<(Values, bool)> =
            fit.iter().take(effort.best.max(1)).map(|(i, _)| (sets[*i].clone(), false)).collect();
        let mut rest: Vec<usize> = fit.iter().skip(effort.best.max(1)).map(|(i, _)| *i).collect();
        for _ in 0..effort.random.min(rest.len()) {
            let i = (noise.uniform() * rest.len() as f64) as usize;
            chosen.push((sets[rest.swap_remove(i)].clone(), true));
        }
        // One cycle tells what they all take beyond the plan, two thousandths more for how the moves of another size
        // round.
        if let (Some(time), Some((set, _))) = (task.cycle_time_s, chosen.first())
            && let Ok(made) = subject.made(set, None)
            && let Ok(run) = standing(entry, &made.config)
        {
            subject.beyond = (run.duration - (time - subject.beyond) + 2e-3 * time).clamp(0.0, 0.5 * time);
        }
        // What each set gave, by its place in `chosen`.
        let mut own: Vec<(Values, Proposal)> = Vec::new();
        for (set, random) in &chosen {
            let found = subject.simulate(set, None, parts, &|_| true, None, *random);
            seen(&found);
            own.extend(found.into_iter().map(|p| (set.clone(), p)));
        }
        if !own.iter().any(|(_, p)| p.meets(task))
            && let Some((set, _)) = chosen.first()
        {
            slower(&subject, set, &mut own, parts, seen);
        }
        for goal in [GOALS[0], GOALS[2]] {
            refine(&subject, goal, None, &mut own, parts, effort.steps, seen);
        }
        // The fastest: driven to its limit, then other sizes with more room at that pace, and driven to theirs.
        faster(&subject, &mut own, parts, seen);
        if let Some(pace) = leader(task, GOALS[1], None, &own).map(|i| own[i].1.pace) {
            refine(&subject, |p| [p.standing.utilisation(), p.cost()], Some(pace), &mut own, parts, effort.steps, seen);
            faster(&subject, &mut own, parts, seen);
        }
        all.extend(own.into_iter().map(|(_, p)| p));
        for (key, n) in subject.refused.into_inner().unwrap_or_else(|e| e.into_inner()) {
            match failed.iter_mut().find(|(k, _)| *k == key) {
                Some((_, sum)) => *sum += n,
                None => failed.push((key, n)),
            }
        }
    }
    failed.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    ruled_out.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let mut out = Design { ruled_out, failed, sets: sets_weighed, ..judge(task, all, parts.prices.is_some()) };
    if effort.bands
        && let Some(proposals) = out.proposals
    {
        for i in proposals {
            if out.all[i].bands.is_none() {
                let p = &out.all[i];
                let entry = machines.iter().find(|(e, _)| e.id == p.machine).map(|m| m.0);
                if let Some(entry) = entry {
                    let bounds = crate::analysis::bounds(&p.config)?;
                    let mut fails: Vec<&'static str> = verdict_bands(entry, &p.config, &bounds)?
                        .iter()
                        .filter(|b| !b.ok)
                        .map(|b| b.verdict.check)
                        .collect();
                    fails.dedup();
                    out.all[i].bands = Some(fails);
                }
            }
        }
    }
    Ok(out)
}

/// What a proposal is best at, least first, and by what of those alike.
type By = fn(&Proposal) -> [f64; 2];

/// The best at `goal` of `own` that does the task; where none does, the nearest. With `pace` only of those driven at least
/// that fast.
fn leader(task: &Task, goal: By, pace: Option<f64>, own: &[(Values, Proposal)]) -> Option<usize> {
    let key = |p: &Proposal| {
        let g = goal(p);
        if p.meets(task) { (false, g[0], g[1]) } else { (true, p.standing.utilisation(), g[0]) }
    };
    (0..own.len()).filter(|i| pace.is_none_or(|least| own[*i].1.pace >= least)).min_by(|a, b| {
        let (a, b) = (key(&own[*a].1), key(&own[*b].1));
        a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.total_cmp(&b.2))
    })
}

/// Smaller steps around the best set for a goal, one value at a time, a step that helps taken at once and the steps
/// halved once none does; `steps` sets at most, each at `pace` (`None`: the task's) with the motors that were good where
/// it started. First the gearboxes of the series asked for, on the best set.
fn refine(
    subject: &Subject,
    goal: By,
    pace: Option<f64>,
    own: &mut Vec<(Values, Proposal)>,
    parts: &Parts,
    steps: usize,
    add: &dyn Fn(&[Proposal]),
) {
    let task = subject.task;
    let Some(start) = leader(task, goal, pace, own) else { return };
    let from = own[start].0.clone();
    if let Some(series) = parts.gearboxes {
        let motor = own[start].1.motor;
        let found = subject.simulate(&from, pace, parts, &|a| a == motor, Some(series), own[start].1.random);
        add(&found);
        own.extend(found.into_iter().map(|p| (from.clone(), p)));
    }
    let mut same: Vec<&Proposal> = own.iter().filter(|(set, _)| *set == from).map(|(_, p)| p).collect();
    same.sort_by(|a, b| (!a.meets(task)).cmp(&!b.meets(task)).then(goal(a)[0].total_cmp(&goal(b)[0])));
    let motors: Vec<&'static str> = same.iter().map(|p| p.motor).take(6).collect();
    let (mut at, mut step, mut left) = (from, 0.12, steps);
    while left > 0 && step > 0.01 && subject.count() > 0 {
        let mut moved = false;
        for k in 0..2 * subject.count() {
            if left == 0 {
                break;
            }
            let mut tried = at.clone();
            tried[k / 2] = (tried[k / 2] + if k % 2 == 0 { step } else { -step }).clamp(0.0, 1.0);
            // A set the rigid model cannot reach costs no simulation.
            if own.iter().any(|(set, _)| *set == tried) || subject.weigh(&tried).is_err() {
                continue;
            }
            left -= 1;
            let before = leader(task, goal, pace, own).map(|i| own[i].1.clone());
            let found = subject.simulate(&tried, pace, parts, &|a| motors.contains(&a), None, false);
            add(&found);
            own.extend(found.into_iter().map(|p| (tried.clone(), p)));
            let after = leader(task, goal, pace, own).map(|i| (own[i].0.clone(), own[i].1.clone()));
            if let (Some(before), Some((set, after))) = (before, after)
                && set == tried
                && !after.same(&before)
            {
                (at, moved) = (tried, true);
            }
        }
        if !moved {
            step /= 2.0;
        }
    }
}

/// Where nothing keeps the task's time: the set driven slower, until it passes every check, so that the nearest one is a
/// machine that runs, with the time it takes.
fn slower(
    subject: &Subject,
    set: &Values,
    own: &mut Vec<(Values, Proposal)>,
    parts: &Parts,
    add: &dyn Fn(&[Proposal]),
) {
    let Ok(made) = subject.made(set, None) else { return };
    let mut pace = made.pace;
    while pace > SLOWEST && !own.iter().any(|(_, p)| p.standing.passes()) {
        pace = ((0.7 * pace).max(SLOWEST) * 1e3).round() / 1e3;
        let found = subject.simulate(set, Some(pace), parts, &|_| true, None, false);
        add(&found);
        own.extend(found.into_iter().map(|p| (set.clone(), p)));
    }
}

/// The fastest one, and the one that leaves the most room, driven faster: the highest pace that still passes, by halving
/// between one that does and one that does not.
fn faster(subject: &Subject, own: &mut Vec<(Values, Proposal)>, parts: &Parts, add: &dyn Fn(&[Proposal])) {
    let most = own.iter().filter(|(_, p)| p.standing.passes()).fold(0.0, |a: f64, (_, p)| a.max(p.pace));
    let room: By = |p| [p.standing.utilisation(), p.cost()];
    let mut starts: Vec<usize> = [leader(subject.task, room, Some(most), own), leader(subject.task, room, None, own)]
        .into_iter()
        .flatten()
        .collect();
    starts.retain(|i| own[*i].1.standing.passes());
    starts.dedup();
    for i in starts {
        let (set, best) = own[i].clone();
        let (mut low, mut high) = (best.pace, FASTEST);
        for _ in 0..7 {
            // The first tries half as fast again: the room is seldom fourfold.
            let pace = ((if high == FASTEST { (low * 1.5).min(high) } else { (low + high) / 2.0 }) * 1e3).round() / 1e3;
            if pace <= low || pace >= high && high != FASTEST {
                break;
            }
            let mut found = subject.simulate(&set, Some(pace), parts, &|a| a == best.motor, None, best.random);
            if !best.gearbox.is_empty() {
                // The gearbox the set was best with.
                found = Vec::new();
                if let Ok(made) = subject.made(&set, Some(pace))
                    && let Ok(mut config) = design::retuned_for(subject.entry, &subject.base, made.config)
                    && config
                        .set_text(&format!("parts.motor = {:?}", best.motor))
                        .and_then(|()| config.set_text(&format!("parts.motor_supply = {:?}", best.supply)))
                        .and_then(|()| config.set_text(&format!("parts.gearbox = {:?}", best.gearbox)))
                        .and_then(|()| config.set_text(&format!("parts.drive = {:?}", best.drive)))
                        .is_ok()
                    && let Ok(run) = standing(subject.entry, &config)
                {
                    found.push(Proposal { pace, standing: run, config, ..best.clone() });
                }
            }
            add(&found);
            let passes = found.iter().any(|p| p.standing.passes());
            own.extend(found.into_iter().map(|p| (set.clone(), p)));
            if passes {
                low = pace
            } else {
                high = pace
            }
            if low >= FASTEST {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each of the ten parts of every value's range holds one of ten sets, and the same seed draws the same sets.
    #[test]
    fn the_hypercube_spreads_every_value_evenly() {
        let sets = hypercube(10, 3, &mut Noise(7));
        for v in 0..3 {
            let mut parts: Vec<usize> = sets.iter().map(|s| (s[v] * 10.0) as usize).collect();
            parts.sort();
            assert_eq!(parts, (0..10).collect::<Vec<_>>());
        }
        assert_eq!(sets, hypercube(10, 3, &mut Noise(7)));
        assert_ne!(sets, hypercube(10, 3, &mut Noise(8)));
    }
}
