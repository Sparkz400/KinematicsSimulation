//! "Why is it not faster?": what the time of a cycle goes to (`time_shares`) and which single change helps most
//! (`levers`). The shares come from the plan the controller runs, step by step over the pass `analyse_cycle` measures,
//! so they add up to the cycle; the levers are simulated one by one, so that each one's gain is what applying it gives.
//!
//! A lever is one change alone. What two together do is not the sum of both: for that there is the optimiser
//! (`analysis::optimise_cycle`) and the design search (`crate::synthesis`).

use crate::analysis::{CycleLoad, Verdict, configured_cycle, on_all_cores, supply_energy, verdicts};
use crate::control::Phase;
use crate::{Command, Sim, catalog, design};
use sim_core::{AxisInfo, Config, ConfigError, MachineEntry, Translations};

/// What limits a stretch of the cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Cause {
    Speed,
    Acceleration,
    Jerk,
    /// The motors' torque: a time-optimal path within the axes' limits.
    Torque,
    Dwell,
    Gripper,
    /// Waiting for the shaped setpoint to arrive.
    Settle,
    /// Waiting for a part or an end-position sensor.
    Wait,
    /// The master of an electronic cam.
    Master,
    /// Pressing on the workpiece.
    Press,
}

impl Cause {
    /// The key of its name.
    pub fn key(self) -> &'static str {
        match self {
            Cause::Speed => "why-speed",
            Cause::Acceleration => "why-acceleration",
            Cause::Jerk => "why-jerk",
            Cause::Torque => "why-torque",
            Cause::Dwell => "why-dwell",
            Cause::Gripper => "why-gripper",
            Cause::Settle => "why-settle",
            Cause::Wait => "why-wait",
            Cause::Master => "why-master",
            Cause::Press => "why-press",
        }
    }
}

/// A stretch of one segment of the cycle that one cause limits, `axis` the machine's axis whose limit it is.
#[derive(Debug, Clone, PartialEq)]
pub struct Share {
    pub segment: usize,
    pub cause: Cause,
    pub axis: Option<usize>,
    pub seconds: f64,
}

/// The axis with the highest share of its limit, and that share.
fn nearest(values: &[f64], axes: &[AxisInfo], limit: impl Fn(&AxisInfo) -> f64) -> (Option<usize>, f64) {
    let shares = values.iter().zip(axes).map(|(v, a)| v.abs() / limit(a));
    shares.enumerate().fold((None, 0.0), |best, (i, s)| if s > best.1 { (Some(i), s) } else { best })
}

/// What limits a move at one cycle of the plan: its speed where that stays the same, its acceleration where that does,
/// else the jerk that changes it. On a time-optimal path, the limit that is reached, else the torque.
fn limiting(axes: &[AxisInfo], vel: &[f64], acc: &[f64], before: &[f64], torque: bool) -> (Cause, Option<usize>) {
    let (v, a) = (nearest(vel, axes, |x| x.max_vel), nearest(acc, axes, |x| x.max_acc));
    if torque {
        return match (v.1 > 0.99, a.1 > 0.99) {
            (true, _) => (Cause::Speed, v.0),
            (_, true) => (Cause::Acceleration, a.0),
            _ => (Cause::Torque, None),
        };
    }
    let change: Vec<f64> = acc.iter().zip(before).map(|(a, b)| a - b).collect();
    let changing = nearest(&change, axes, |x| x.max_acc);
    if changing.1 > 1e-6 {
        // The change over one cycle, of the axis nearest its jerk limit.
        (Cause::Jerk, nearest(&change, axes, |x| x.max_jerk).0)
    } else if a.1 > 1e-6 {
        (Cause::Acceleration, a.0)
    } else if v.1 > 0.0 {
        (Cause::Speed, v.0)
    } else {
        // The first cycle of a move: still at rest, the jerk about to start it.
        (Cause::Jerk, None)
    }
}

/// What the time of the configured cycle goes to, over its second pass, as `analyse_cycle` measures it: per segment and
/// cause the seconds, in the order they first occur. They add up to the pass.
pub fn time_shares(entry: &MachineEntry, cfg: &Config) -> Result<Vec<Share>, ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    let refused = |key: &str| ConfigError::Invalid(key.into());
    sim.command(Command::StartCycle).map_err(|e| refused(e.key))?;
    let axes = sim.machine.axes().to_vec();
    let mut steps: Vec<(Share, u64)> = Vec::new();
    let (mut passes, mut last, mut before) = (0, sim.control.cycle_passes(), vec![0.0; axes.len()]);
    // The cause stays for the base steps of a cycle of the plan.
    let mut held: Option<(Vec<f64>, Vec<f64>, Vec<f64>, Phase, usize)> = None;
    let mut now = (Cause::Jerk, None);
    loop {
        sim.step();
        sim.check()?;
        let count = sim.control.cycle_passes();
        passes += (count != last) as usize;
        last = count;
        if passes == 3 {
            break;
        }
        if sim.time() > crate::analysis::LONGEST_RUN_S {
            return Err(refused("error-cycle-timeout"));
        }
        if !sim.control.enabled() {
            return Err(refused("error-drive-tripped"));
        }
        let (vel, acc) = sim.control.planned_rates();
        let phase = sim.control.phase();
        let segment = sim.control.cycle_segment().unwrap_or(0);
        let pose = sim.control.planned_pos();
        if held.as_ref().is_none_or(|h| h.0 != pose || h.1 != vel || h.2 != acc || h.3 != phase || h.4 != segment) {
            now = match phase {
                Phase::Wait => (Cause::Wait, None),
                Phase::Settle => (Cause::Settle, None),
                Phase::Dwell => (Cause::Dwell, None),
                Phase::Gripper => (Cause::Gripper, None),
                Phase::Master => (Cause::Master, None),
                Phase::Press => (Cause::Press, None),
                Phase::Move { torque } => limiting(&axes, vel, acc, &before, torque),
            };
            before.clone_from_slice(acc);
            held = Some((pose.to_vec(), vel.to_vec(), acc.to_vec(), phase, segment));
        }
        if passes == 2 {
            let (cause, axis) = now;
            match steps.iter_mut().find(|(s, _)| (s.segment, s.cause, s.axis) == (segment, cause, axis)) {
                Some((_, n)) => *n += 1,
                None => steps.push((Share { segment, cause, axis, seconds: 0.0 }, 1)),
            }
        }
    }
    // The first cycle of a move, still at rest, belongs to the jerk that starts it.
    for i in (0..steps.len()).rev() {
        let of = |s: &Share| (s.segment, s.cause);
        if (steps[i].0.cause, steps[i].0.axis) == (Cause::Jerk, None)
            && let Some(k) = steps.iter().position(|(s, _)| s.axis.is_some() && of(s) == of(&steps[i].0))
        {
            steps[k].1 += steps[i].1;
            steps.remove(i);
        }
    }
    Ok(steps.into_iter().map(|(share, n)| Share { seconds: n as f64 * sim.dt, ..share }).collect())
}

/// A config value's name as a person reads it: its group and its label where the translations have them, else its path.
pub fn value_name(path: &str, tr: &Translations) -> String {
    let (table, leaf) = path.rsplit_once('.').unwrap_or(("", path));
    let (group, name) = (format!("group-{}", table.replace('.', "-")), format!("param-{leaf}"));
    match (tr.has(&group), tr.has(&name)) {
        (true, true) => format!("{} · {}", tr.tr(&group), tr.tr(&name)),
        (false, true) => tr.tr(&name).to_string(),
        _ => path.to_string(),
    }
}

/// What a limit of the cycle is called: "acceleration limit, X axis".
pub fn cause_name(cause: Cause, axis: Option<usize>, axes: &[AxisInfo], tr: &Translations) -> String {
    match axis.and_then(|i| axes.get(i)) {
        Some(a) => format!("{}, {}", tr.tr(cause.key()), tr.tr(a.key)),
        None => tr.tr(cause.key()).to_string(),
    }
}

/// Three significant digits, no more zeros than needed.
fn figure(v: f64) -> String {
    let decimals = if v == 0.0 || !v.is_finite() { 0 } else { (2 - v.abs().log10().floor() as i32).clamp(0, 9) };
    let text = format!("{v:.*}", decimals as usize);
    if text.contains('.') { text.trim_end_matches('0').trim_end_matches('.').to_string() } else { text }
}

impl Lever {
    /// What is changed: "Payload [kg] 1 → 0.9".
    pub fn what(&self, tr: &Translations) -> String {
        match &self.change {
            Change::Motor(article, ..) => tr.tr_arg("why-lever-motor", article),
            Change::Switch(path) => {
                let key = format!("effect-{}", path.rsplit('.').next().unwrap_or(path));
                tr.tr_arg("why-lever-switch", if tr.has(&key) { tr.tr(&key) } else { path })
            }
            Change::Dwells(factor) => tr.tr_arg("why-lever-dwells", &figure((1.0 - factor) * 100.0)),
            other => format!("{} {} → {}", value_name(other.path(), tr), figure(self.from), figure(self.to)),
        }
    }

    /// What it brings against the cycle as it is: "cycle −4.0 %, reserve +9 %", and for one that fails what it then does.
    pub fn brings(&self, base: &Standing, tr: &Translations) -> String {
        let signed = |v: f64, digits: usize| {
            let text = format!("{:.digits$} %", v.abs());
            // Rounded to nothing: no sign.
            if text.starts_with(|c| c != '0') || text.chars().any(|c| ('1'..='9').contains(&c)) {
                format!("{}{text}", if v < 0.0 { "\u{2212}" } else { "+" })
            } else {
                format!("±{text}")
            }
        };
        let r = &self.result;
        let mut parts = vec![
            tr.tr_arg("why-lever-cycle", &signed((r.duration / base.duration - 1.0) * 100.0, 1)),
            tr.tr_arg("why-lever-reserve", &signed((base.utilisation() - r.utilisation()) * 100.0, 0)),
        ];
        if !base.passes() {
            parts.push(if r.passes() {
                tr.tr("why-lever-passes").to_string()
            } else {
                tr.tr_arg("why-lever-fails", &crate::report::check_labels(&r.fails.join(", "), false, tr))
            });
        }
        parts.join(", ")
    }
}

impl Answer {
    /// Compare a failed motor/check only to the same observation. A missing
    /// or ambiguous counterpart and a truncated cycle cannot count as relief.
    /// Best utilisation first, including regressions for audit.
    pub fn responses(&self, before: &Verdict) -> Vec<(&Lever, &Verdict)> {
        let mut rows: Vec<_> = self
            .trials
            .iter()
            .filter_map(|l| {
                if l.result.tripped {
                    return None;
                }
                let mut matching = l.result.rows.iter().filter(|v| v.check == before.check && v.motor == before.motor);
                let one = matching.next()?;
                matching.next().is_none().then_some((l, one))
            })
            .collect();
        rows.sort_by(|(_, a), (_, b)| {
            b.ok.cmp(&a.ok).then_with(|| crate::analysis::utilisation(a).total_cmp(&crate::analysis::utilisation(b)))
        });
        rows
    }

    /// The answer in sentences: what the time goes to, how the cycle stands, and the levers, `most` of them.
    pub fn sentences(&self, axes: &[AxisInfo], most: usize, tr: &Translations) -> Vec<String> {
        let total: f64 = self.shares.iter().map(|s| s.seconds).sum();
        let mut out = vec![tr.tr_arg("why-time", &format!("{total:.3}"))];
        out.extend(by_cause(&self.shares).into_iter().map(|(cause, axis, s)| {
            format!("{:.0} %: {} ({s:.3} s)", s / total * 100.0, cause_name(cause, axis, axes, tr))
        }));
        if self.base.tripped || self.base.rows.is_empty() {
            out.push(tr.tr("why-incomplete").to_string());
        }
        if !self.base.fails.is_empty() {
            let fails = crate::report::check_labels(&self.base.fails.join(", "), false, tr);
            out.push(tr.tr_arg("why-fails", &fails));
            out.push(tr.tr("why-response").to_string());
            for v in self.base.rows.iter().filter(|v| !v.ok) {
                let name = crate::report::check_labels(v.check, false, tr);
                let idx = v.motor.map_or(String::new(), |k| format!(" [{}]", k + 1));
                let usage = |row: &Verdict| crate::analysis::utilisation(row) * 100.0;
                let best = self.responses(v).into_iter().find(|(_, a)| a.ok || usage(a) < usage(v));
                if let Some((trial, after)) = best {
                    let scope = if after.limit != v.limit { tr.tr("why-rating-changed") } else { "" };
                    out.push(format!(
                        "{name}{idx} · {} · {:.2} % → {:.2} % {scope}",
                        trial.what(tr),
                        usage(v),
                        usage(after)
                    ));
                } else {
                    out.push(format!("{name}{idx} · {}", tr.tr("why-no-relief")));
                }
            }
        } else if let Some((check, used)) = self.base.tightest {
            let label = crate::report::check_labels(check, false, tr);
            out.push(tr.tr_arg("why-tightest", &format!("{label}, {:.0} %", used * 100.0)));
        }
        if self.levers.is_empty() {
            out.push(tr.tr("why-no-lever").to_string());
        } else {
            out.push(tr.tr(if self.base.passes() { "why-levers" } else { "why-levers-failing" }).to_string());
            out.extend(self.levers.iter().take(most).map(|l| format!("{}: {}", l.what(tr), l.brings(&self.base, tr))));
            out.push(tr.tr("why-single").to_string());
        }
        out
    }
}

/// The shares of the whole cycle, one per cause and axis, the largest first.
pub fn by_cause(shares: &[Share]) -> Vec<(Cause, Option<usize>, f64)> {
    let mut out: Vec<(Cause, Option<usize>, f64)> = Vec::new();
    for s in shares {
        match out.iter_mut().find(|(c, a, _)| (*c, *a) == (s.cause, s.axis)) {
            Some(row) => row.2 += s.seconds,
            None => out.push((s.cause, s.axis, s.seconds)),
        }
    }
    out.sort_by(|a, b| b.2.total_cmp(&a.2));
    out
}

/// One change of a config.
#[derive(Debug, Clone, PartialEq)]
pub enum Change {
    /// A value of its own.
    Set(String, f64),
    /// A dimension of the machine with what hangs on it (`design::resize`).
    Resize(String, f64),
    /// A value the velocity loop is retuned for (`catalog::with_value`).
    Retuned(String, f64),
    /// Every dwell of the cycle times this.
    Dwells(f64),
    /// Another motor and its drive, by name: article, drive, supply.
    Motor(&'static str, &'static str, &'static str),
    /// A switch on.
    Switch(&'static str),
}

impl Change {
    /// The config value it changes, for the text about it.
    pub fn path(&self) -> &str {
        match self {
            Change::Set(path, _) | Change::Resize(path, _) | Change::Retuned(path, _) => path,
            Change::Dwells(_) => "cycle.segment.dwell_s",
            Change::Motor(..) => "parts.motor",
            Change::Switch(path) => path,
        }
    }

    /// `cfg` with the change made. A dimension and a retuned value go in with the parts resolved, so the names in
    /// `[parts]` are gone after them.
    pub fn apply(&self, entry: &MachineEntry, cfg: &Config) -> Result<Config, ConfigError> {
        let mut out = cfg.clone();
        match self {
            Change::Set(path, value) => catalog::set(&mut out, path, *value)?,
            Change::Resize(path, value) => {
                out = design::resize(entry, &catalog::resolve(entry, cfg)?, &[(path.clone(), *value)])?;
            }
            Change::Retuned(path, value) => {
                out = catalog::with_value(entry, &catalog::resolve(entry, cfg)?, path, *value)?;
            }
            Change::Dwells(factor) => {
                let mut segments = cfg.array("cycle.segment")?.to_vec();
                for dwell in segments.iter_mut().filter_map(|s| s.get_mut("dwell_s")) {
                    let old = dwell.as_float().or(dwell.as_integer().map(|i| i as f64)).unwrap_or(0.0);
                    *dwell = toml::Value::Float(old * factor);
                }
                out.set("cycle.segment", toml::Value::Array(segments))?;
            }
            Change::Motor(article, drive, supply) => {
                for (key, value) in [("motor", article), ("motor_supply", supply), ("drive", drive)] {
                    out.set_text(&format!("parts.{key} = {value:?}"))?;
                }
            }
            Change::Switch(path) => out.set_text(&format!("{path} = true"))?,
        }
        Ok(out)
    }
}

/// How a cycle stands: its time, the energy it takes from the supply, the check nearest to (or furthest beyond) its
/// limit with value over limit, and the checks it fails.
#[derive(Debug, Clone, PartialEq)]
pub struct Standing {
    pub duration: f64,
    pub energy: f64,
    pub tightest: Option<(&'static str, f64)>,
    pub fails: Vec<&'static str>,
    pub rows: Vec<Verdict>,
    pub tripped: bool,
}

impl Standing {
    /// "1.234 s, 56.7 J, Motor torque, RMS 71 %".
    pub fn text(&self, tr: &Translations) -> String {
        let tightest = self.tightest.map_or(String::new(), |(check, used)| {
            format!(", {} {:.0} %", crate::report::check_labels(check, false, tr), used * 100.0)
        });
        format!("{:.3} s, {:.1} J{tightest}", self.duration, self.energy)
    }

    pub fn of(cfg: &Config, load: CycleLoad, judged: Vec<Verdict>) -> Self {
        let (duration, energy) = (load.duration, supply_energy(cfg, &load));
        let mut fails: Vec<&'static str> = Vec::new();
        for v in judged.iter().filter(|v| !v.ok) {
            if !fails.contains(&v.check) {
                fails.push(v.check);
            }
        }
        let candidate = catalog::Candidate { result: Some((load, judged)), ..Default::default() };
        let tightest = candidate.tightest();
        let (load, rows) = candidate.result.expect("constructed with a cycle");
        Standing { duration, energy, tightest, fails, rows, tripped: load.tripped }
    }

    pub fn passes(&self) -> bool {
        !self.tripped && !self.rows.is_empty() && self.fails.is_empty()
    }

    /// Value over limit of the tightest check; 0 where nothing is judged.
    pub fn utilisation(&self) -> f64 {
        self.tightest.map_or(0.0, |t| t.1)
    }
}

/// Runs the cycle of a config (its parts put in here) and judges it.
pub fn standing(entry: &MachineEntry, cfg: &Config) -> Result<Standing, ConfigError> {
    let cfg = catalog::resolve(entry, cfg)?;
    let load = (*configured_cycle(entry, &cfg)?).clone();
    let judged = verdicts(&cfg, &load)?;
    Ok(Standing::of(&cfg, load, judged))
}

/// A change tried: the value before and after (a motor's continuous torque, a dwell's and a switch's factor) and how the
/// cycle stands with it.
#[derive(Debug, Clone, PartialEq)]
pub struct Lever {
    pub change: Change,
    pub from: f64,
    pub to: f64,
    pub result: Standing,
}

/// The whole answer: the shares, how the cycle stands as configured, and the levers that help, best first: where the
/// cycle passes, those that still pass and make it faster by a thousandth at least, then those that leave more of the
/// tightest limit free; where it fails, those that make it pass, then those that bring it nearer.
#[derive(Debug, Clone)]
pub struct Answer {
    pub shares: Vec<Share>,
    pub base: Standing,
    pub levers: Vec<Lever>,
    /// Independent simulations, including those that improve only one check
    /// at the expense of another. Only the filtered levers are recommended.
    pub trials: Vec<Lever>,
}

/// The step a lever takes: a tenth, and a fifth for an axis's limit, which the motion follows by its root only.
const STEP: f64 = 0.1;
const LIMIT_STEP: f64 = 0.2;

/// The levers of a machine: its dimensions either way, less payload, the limits its cycle runs into raised (and, where a
/// check fails, those of every axis lowered), shorter dwells and a faster gripper where the cycle waits for them, the gear ratio
/// either way, the next bigger motor of the catalogue, and rounded corners.
fn changes(
    entry: &MachineEntry,
    cfg: &Config,
    shares: &[Share],
    axes: &[AxisInfo],
    fails: bool,
    speed: f64,
) -> Vec<(Change, f64, f64)> {
    let mut out: Vec<(Change, f64, f64)> = Vec::new();
    for d in design::dimensions(entry) {
        let Ok(old) = cfg.f64(&d.key) else { continue };
        for factor in [1.0 - STEP, 1.0 + STEP] {
            let new = (old * factor).clamp(d.min, d.max);
            if (new - old).abs() > 1e-9 * old.abs() {
                out.push((Change::Resize(d.key.clone(), new), old, new));
            }
        }
    }
    let scaled = |path: &str, factor: f64| -> Option<(Change, f64, f64)> {
        let old = cfg.f64(path).ok().filter(|v| *v > 0.0)?;
        Some((Change::Set(path.into(), old * factor), old, old * factor))
    };
    if cfg.bool("effects.payload").unwrap_or(true) {
        out.extend(["mass", "arm", "platform"].iter().find_map(|t| scaled(&format!("{t}.payload_kg"), 1.0 - STEP)));
    }
    let leaves = cfg.leaves();
    for (i, axis) in axes.iter().enumerate() {
        for (cause, name) in
            [(Cause::Speed, "max_velocity_"), (Cause::Acceleration, "max_acceleration_"), (Cause::Jerk, "max_jerk_")]
        {
            let prefix = format!("axis.{}.{name}", axis.id);
            let Some((path, _)) = leaves.iter().find(|(path, _)| path.starts_with(&prefix)) else { continue };
            if shares.iter().any(|s| (s.cause, s.axis) == (cause, Some(i))) {
                out.extend(scaled(path, 1.0 + LIMIT_STEP));
            }
            if fails {
                out.extend(scaled(path, 1.0 - LIMIT_STEP));
            }
        }
    }
    let waits = |cause: Cause| shares.iter().any(|s| s.cause == cause);
    if waits(Cause::Dwell) {
        out.push((Change::Dwells(1.0 - STEP), 1.0, 1.0 - STEP));
    }
    if waits(Cause::Gripper) {
        out.extend(["gripper.close_s", "gripper.open_s"].iter().filter_map(|p| scaled(p, 1.0 - STEP)));
        out.extend(scaled("gripper.generator_flow_m3_s", 1.0 + STEP));
    }
    if let Ok(ratio) = cfg.f64("gearbox.ratio")
        && ratio > 1.0
    {
        for factor in [1.0 - STEP, 1.0 + STEP] {
            out.push((Change::Retuned("gearbox.ratio".into(), ratio * factor), ratio, ratio * factor));
        }
    }
    if let Some((article, supply)) = catalog::next_motor(cfg, speed)
        && let Ok(old) = cfg.f64("drive.rated_torque_nm")
    {
        out.push((Change::Motor(article, catalog::paired_drive(article, supply), supply), old, f64::NAN));
    }
    if cfg.bool("effects.corner_blending") == Ok(false) {
        out.push((Change::Switch("effects.corner_blending"), 0.0, 1.0));
    }
    out
}

/// Where the cycle's time goes and what helps (`Answer`). Every lever is a run of its own, on all processors.
pub fn answer(entry: &MachineEntry, cfg: &Config) -> Result<Answer, ConfigError> {
    let resolved = catalog::resolve(entry, cfg)?;
    let shares = time_shares(entry, &resolved)?;
    let axes = (entry.build)(&resolved)?.axes().to_vec();
    let load = (*configured_cycle(entry, &resolved)?).clone();
    let speed = load.motors.iter().fold(0.0, |a: f64, m| a.max(m.peak_speed));
    let judged = verdicts(&resolved, &load)?;
    let base = Standing::of(&resolved, load, judged);
    let tried = changes(entry, &resolved, &shares, &axes, !base.passes(), speed);
    let runs = on_all_cores(tried.len(), |i| {
        let changed = tried[i].0.apply(entry, cfg).ok()?;
        let to = match tried[i].0 {
            Change::Motor(..) => catalog::resolve(entry, &changed).ok()?.f64("drive.rated_torque_nm").ok()?,
            _ => tried[i].2,
        };
        Some((standing(entry, &changed).ok()?, to))
    });
    let trials: Vec<Lever> = tried
        .into_iter()
        .zip(runs)
        .filter_map(|((change, from, _), run)| run.map(|(result, to)| Lever { change, from, to, result }))
        .collect();
    let mut levers: Vec<_> = trials.iter().filter(|l| helps(&base, &l.result)).cloned().collect();
    levers.sort_by(|a, b| {
        let key = |l: &Lever| {
            let faster = base.passes() && faster(&base, &l.result);
            (!l.result.passes(), !faster, if faster { l.result.duration } else { l.result.utilisation() })
        };
        let (a, b) = (key(a), key(b));
        (a.0, a.1).cmp(&(b.0, b.1)).then(a.2.total_cmp(&b.2))
    });
    Ok(Answer { shares, base, levers, trials })
}

fn faster(base: &Standing, with: &Standing) -> bool {
    with.duration < base.duration * (1.0 - 1e-3)
}

/// Whether a change is worth naming: a passing cycle stays passing and gets faster or a hundredth more reserve without
/// getting slower; a failing one passes or comes nearer.
fn helps(base: &Standing, with: &Standing) -> bool {
    if with.tripped || with.rows.is_empty() {
        return false;
    }
    let nearer = with.utilisation() < base.utilisation() - 0.01;
    if base.passes() {
        with.passes() && (faster(base, with) || nearer && with.duration <= base.duration * (1.0 + 1e-3))
    } else {
        with.passes() || nearer
    }
}
