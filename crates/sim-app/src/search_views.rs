//! The search workflow in the app beside the ranked table of the search tab: every option `sim-cli search` takes
//! (`SearchInputs`), the figures of each candidate as a heat map of its checks (`heatmap`), cost against margin with the
//! front (`scatter`), the top candidates' operating points on their torque-speed curves (`Found::curves`) and why each
//! failed (`failures`); the sweep of a gear ratio or pulley radius (`sim-cli transmission`) and the comparison of
//! kinematics on one task (`sim-cli compare-kinematics`); and for the path tab maps of peak torque and following error
//! over a plane of the workspace, from a grid of short moves (`move_map`). The window draws them in `ui/search_views.rs`.

use crate::cad::CadWork;
use crate::design::{Designed, StandForm};
use crate::line;
use crate::model::{Curves, Inputs, Job, Message, Table, short};
use crate::practice::Studied;
use sim_components::analysis::{Progress, Verdict, utilisation};
use sim_components::catalog::{self, Candidate, Drives, Options, vendor_of};
use sim_components::error_budget::{Budget, budget};
use sim_components::finding::Findings;
use sim_components::learn::{Learned, learn};
use sim_components::order::{Grid, Ordered, Placement, best_order, best_place};
use sim_components::search::{self, KinematicsRow, Task, TransmissionSweep};
use sim_components::stand::{Choice, beam_choices, stand_choices};
use sim_components::synthesis::{Proposal, judge};
use sim_components::why::{self, Answer};
use sim_components::{Command, Sim};
use sim_core::{Config, ConfigError, MachineEntry, Translations, upgrade};
use sim_machines::MACHINES;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::{Arc, Mutex};

/// The search's options beyond those of `Inputs` (supply, series, gearbox series, axes), as `sim-cli search` takes them,
/// and the inputs of the ratio sweep and of the kinematics comparison.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct SearchInputs {
    /// A maker (`vendor_of`): every supply of that maker is searched, ranked together; "all" every supply of every
    /// maker; "" the supply of `Inputs` alone.
    pub vendor: String,
    /// The drives tried with each motor (`--drives`).
    pub drives: Drives,
    /// The ranking of the passing ones (`--rank-by`, `search::parse_ranking`): "cost", or "cost=1,energy=0.5".
    pub rank_by: String,
    /// The duty mix beside the config shown, which is its first duty with weight 1: config files of the machine with
    /// their weights, "file.toml=2; other.toml" (weight 1 without); "" for the config's cycle alone.
    pub duties: String,
    /// One motor of a machine with several (`--motor-id`); "" for every motor.
    pub motor: String,
    /// How many of the best candidates' operating points are drawn on their torque-speed curves.
    pub top: usize,
    /// Ratio sweep: `gearbox.ratio` or `geometry.pulley_radius_m`, swept from `from` to `to` (0 each: half and twice
    /// the config's) in `count` values; with `snap` (a gearbox series) the catalogue gearboxes of it around the best ratio.
    pub sweep_key: String,
    pub sweep_from: f64,
    pub sweep_to: f64,
    pub sweep_count: usize,
    pub sweep_snap: String,
    /// The kind of machine element to try (`catalog::ELEMENTS`); one the machine has no place for: the first it has.
    pub element: String,
    /// Kinematics comparison: the task file (`search::Task`) and the machines' ids, separated by ","; "" for the
    /// machine shown.
    pub task_file: String,
    pub machines: String,
}

impl Default for SearchInputs {
    fn default() -> Self {
        Self {
            vendor: String::new(),
            drives: Drives::Paired,
            rank_by: "cost".into(),
            duties: String::new(),
            motor: String::new(),
            top: 3,
            sweep_key: "gearbox.ratio".into(),
            sweep_from: 0.0,
            sweep_to: 0.0,
            sweep_count: 9,
            sweep_snap: String::new(),
            element: String::new(),
            task_file: String::new(),
            machines: String::new(),
        }
    }
}

/// The workspace maps of the path tab: the plane (two axes), the axis the short move goes along, how far (in its
/// unit), and the nodes per side of the grid.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MapInputs {
    pub plane: [usize; 2],
    pub axis: usize,
    pub distance: f64,
    pub n: usize,
}

impl Default for MapInputs {
    fn default() -> Self {
        Self { plane: [0, 1], axis: 0, distance: 0.0, n: 7 }
    }
}

/// The makers of the supplies, each once, in the order of `catalog::supplies`.
pub fn vendors() -> Vec<&'static str> {
    let mut out: Vec<&'static str> = Vec::new();
    for supply in catalog::supplies() {
        let vendor = vendor_of(supply);
        if !out.contains(&vendor) {
            out.push(vendor);
        }
    }
    out
}

/// The supplies a search runs at: with a maker every one of that maker's ("all": every one), else `supply` alone.
/// Empty where neither names one of `catalog::supplies`.
pub fn supplies(vendor: &str, supply: &str) -> Vec<&'static str> {
    catalog::supplies()
        .iter()
        .copied()
        .filter(|s| match vendor {
            "" => *s == supply,
            "all" => true,
            vendor => vendor_of(s) == vendor,
        })
        .collect()
}

/// A search's result: the candidates ranked (`search::rank_by`), and for the first `SearchInputs::top` of them that ran
/// their motor's torque-speed curves (`None` where its config does not build again).
pub struct Found {
    pub candidates: Vec<Candidate>,
    pub curves: Vec<Option<Curves>>,
}

fn refused(e: ConfigError) -> Message {
    (e.key(), e.detail().to_string())
}

/// The duty mix of `SearchInputs::duties` beside `config`, the first duty: each file read as a config of the machine
/// with its parts resolved. Empty for none.
fn duty_mix(entry: &MachineEntry, config: &Config, text: &str) -> Result<Vec<(Config, f64)>, Message> {
    let files: Vec<&str> = text.split(';').map(str::trim).filter(|f| !f.is_empty()).collect();
    if files.is_empty() {
        return Ok(Vec::new());
    }
    let mut out = vec![(catalog::resolve(entry, config).map_err(refused)?, 1.0)];
    for part in files {
        let (file, weight) = part.rsplit_once('=').map_or((part, "1"), |(f, w)| (f.trim(), w.trim()));
        let weight: f64 = weight
            .parse()
            .ok()
            .filter(|w: &f64| *w > 0.0 && w.is_finite())
            .ok_or_else(|| ("ui-search-bad-duty", part.to_string()))?;
        let bytes = std::fs::read(file).map_err(|e| ("ui-file-unreadable", format!("{file}: {e}")))?;
        let text = upgrade::read(upgrade::Kind::Config, sim_components::import::decode(&bytes), file);
        let cfg = sim_components::load_config(entry, &text).map_err(refused)?;
        out.push((catalog::resolve(entry, &cfg).map_err(refused)?, weight));
    }
    Ok(out)
}

/// The search of the search tab, as `sim-cli search` runs it with the same options: at the supplies of `supplies`,
/// with `inputs.series` and `inputs.gearboxes`, every axis (`inputs.axes`) or one motor, the drives and the duty mix of
/// `SearchInputs`, ranked by its `rank_by`. A search that finds nothing to try says why.
pub fn run_search(entry: &MachineEntry, config: &Config, inputs: &Inputs) -> Result<Found, Message> {
    let s = &inputs.search;
    let at = supplies(&s.vendor, &inputs.supply);
    if at.is_empty() {
        return Err(("ui-search-bad-supply", format!("{} {}", s.vendor, inputs.supply).trim().to_string()));
    }
    let by = ranking(s)?;
    let motor = Some(s.motor.trim()).filter(|m| !m.is_empty());
    if motor.is_some() && inputs.axes {
        return Err(("ui-search-motor-axes", String::new()));
    }
    let duties = duty_mix(entry, config, &s.duties)?;
    // With a mix the first duty's config is searched on, as the command line does.
    let config = duties.first().map_or(config, |(first, _)| first);
    let (series, gearboxes) = (inputs.series.trim(), Some(inputs.gearboxes.trim()).filter(|g| !g.is_empty()));
    let wanted = |article: &str| article.starts_with(series);
    let options = Options { gearboxes, axes: inputs.axes, motor, drives: s.drives, duties: &duties };
    let motors: Vec<&str> =
        at.iter().flat_map(|supply| catalog::articles_for(config, supply)).filter(|a| wanted(a)).collect();
    // A gearbox series with nothing for any of them: the search would try each with the config's own gearbox instead
    // (`catalog::search` since 14 November 2026), which is not what was asked.
    let fits_none =
        |series: &&str| motors.iter().all(|article| catalog::gearboxes_for_motor(article, series).is_empty());
    if let Some(gearboxes) = gearboxes.filter(|g| !motors.is_empty() && fits_none(g)) {
        return Err(("ui-search-no-gearbox", gearboxes.to_string()));
    }
    let mut found = catalog::search(entry, config, &at, &wanted, &options).map_err(refused)?;
    if found.iter().all(|c| c.article.is_empty()) {
        // Motors there are, so it is the gearbox series that has nothing for them.
        return Err(match gearboxes.filter(|_| !motors.is_empty()) {
            Some(gearboxes) => ("ui-search-no-gearbox", gearboxes.to_string()),
            None => ("ui-search-none", series.to_string()),
        });
    }
    search::rank_by(&mut found, &by);
    let curves = found
        .iter()
        .filter(|c| c.result.is_some())
        .take(s.top)
        .map(|c| {
            let sim = Sim::new(entry, &catalog::candidate_config(entry, config, c).ok()?).ok()?;
            // One motor's search: that motor's own drive and motor data.
            let k = sim.machine.motors().iter().position(|m| m.id == c.motor).unwrap_or(0);
            let drive = sim.control.drive_params_of(k);
            Some(vec![sim_components::charts::torque_speed(drive, sim_components::charts::dc_link_of(drive, None))])
        })
        .collect();
    Ok(Found { candidates: found, curves })
}

/// The candidates × checks heat map: every check of any candidate in the order they first come up, and per candidate
/// in the order of the ranking its utilisation of each (`Figures::checks`, above 1 it fails), NaN where it has none.
pub struct Heatmap {
    pub checks: Vec<&'static str>,
    pub rows: Vec<Vec<f64>>,
}

pub fn heatmap(found: &[Candidate]) -> Heatmap {
    let mut checks: Vec<&'static str> = Vec::new();
    for (check, _) in found.iter().filter_map(|c| c.figures.as_ref()).flat_map(|f| &f.checks) {
        if !checks.contains(check) {
            checks.push(check);
        }
    }
    let rows = found
        .iter()
        .map(|c| {
            let of = |check: &str| c.figures.as_ref()?.checks.iter().find(|(k, _)| *k == check).map(|(_, u)| *u);
            checks.iter().map(|check| of(check).unwrap_or(f64::NAN)).collect()
        })
        .collect();
    Heatmap { checks, rows }
}

/// One candidate in the scatter of cost against margin: its place in the ranking, its cost (installed mass, kg), its
/// worst margin (1 less the tightest check's utilisation: below 0 it fails), its energy per cycle (J, NaN without
/// figures), whether it passes, and whether it is on the front (`search::front`).
#[derive(Debug, Clone, PartialEq)]
pub struct ScatterPoint {
    pub index: usize,
    pub cost: f64,
    pub margin: f64,
    pub energy: f64,
    pub passes: bool,
    pub front: bool,
}

/// The candidates that ran, finite in cost and margin (a tripped drive is infinitely far beyond), as `ScatterPoint`s.
pub fn scatter(found: &[Candidate]) -> Vec<ScatterPoint> {
    let front = search::front(found);
    found
        .iter()
        .enumerate()
        .filter_map(|(index, c)| {
            let margin = 1.0 - c.tightest()?.1;
            let energy = c.figures.as_ref().map_or(f64::NAN, |f| f.energy_j);
            (margin.is_finite() && c.cost.is_finite()).then_some(ScatterPoint {
                index,
                cost: c.cost,
                margin,
                energy,
                passes: c.passes(),
                front: front[index],
            })
        })
        .collect()
}

/// Why a candidate failed: its checks that fail, with value, limit and utilisation; empty for one that passes or did
/// not run.
pub fn failures(c: &Candidate) -> Vec<&Verdict> {
    c.result.as_ref().map_or(Vec::new(), |(_, verdicts)| verdicts.iter().filter(|v| !v.ok).collect())
}

/// A failing check as a line: the check, the motor it concerns, value, limit and utilisation.
pub fn failure_line(tr: &Translations, v: &Verdict, motor_keys: &[&str], linear: &[bool]) -> String {
    let motor = v.motor.and_then(|m| motor_keys.get(m)).map_or(String::new(), |key| format!(" ({})", tr.tr(key)));
    let (value, limit) = crate::model::short_pair(v.value, v.limit, v.ok);
    format!(
        "{}{motor}: {} / {} = {}",
        tr.tr(&sim_components::report::check_key(v.check, v.motor.is_some_and(|m| linear.get(m) == Some(&true)))),
        value,
        limit,
        short(utilisation(v))
    )
}

/// The ratio sweep of the search tab, as `sim-cli transmission` runs it: `SearchInputs::sweep_key` from `sweep_from` to
/// `sweep_to` (half and twice the config's where 0) in `sweep_count` values, and with `sweep_snap` the gearboxes of
/// that series that fit the config's motor around the best ratio.
pub fn ratio_sweep(entry: &MachineEntry, config: &Config, s: &SearchInputs) -> Result<TransmissionSweep, Message> {
    let key = s.sweep_key.as_str();
    let own = catalog::resolve(entry, config).and_then(|c| c.positive(key)).map_err(refused)?;
    let (from, to) = (
        if s.sweep_from > 0.0 { s.sweep_from } else { own / 2.0 },
        if s.sweep_to > 0.0 { s.sweep_to } else { own * 2.0 },
    );
    let parts = catalog::Parts::of(config).map_err(refused)?;
    let snap = Some(s.sweep_snap.trim())
        .filter(|series| !series.is_empty() && !parts.motor.is_empty())
        .map(|series| (series, parts.motor, parts.supply));
    search::transmission_sweep(entry, config, key, (from, to, s.sweep_count), snap).map_err(refused)
}

/// The ranking of the search tab. No price list here: `price` would rank every candidate as unpriced, in the weight
/// order without a word.
fn ranking(s: &SearchInputs) -> Result<Vec<(search::Criterion, f64)>, Message> {
    search::parse_ranking(&s.rank_by)
        .filter(|by| by.iter().all(|(c, _)| *c != search::Criterion::Price))
        .ok_or_else(|| ("ui-search-bad-rank", s.rank_by.clone()))
}

/// The kinematics comparison of the search tab, as `sim-cli compare-kinematics` runs it: the task file mapped onto each
/// machine of `SearchInputs::machines` (the one shown with `config`, the others with their default config), the search
/// at the supplies of `supplies` with the series, gearbox series, drives and ranking of the search tab.
pub fn compare(entry: &'static MachineEntry, config: &Config, inputs: &Inputs) -> Result<Vec<KinematicsRow>, Message> {
    let s = &inputs.search;
    let file = s.task_file.trim();
    let bytes = std::fs::read(file).map_err(|e| ("ui-file-unreadable", format!("{file}: {e}")))?;
    let text = upgrade::read(upgrade::Kind::Task, sim_components::import::decode(&bytes), file);
    let task = Task::parse(&text).map_err(|e| ("ui-file-line", format!("{file}: {e}")))?;
    let ids: Vec<&str> = s.machines.split(',').map(str::trim).filter(|id| !id.is_empty()).collect();
    let machines: Vec<(&MachineEntry, Config)> = if ids.is_empty() {
        vec![(entry, config.clone())]
    } else {
        ids.iter()
            .map(|id| match MACHINES.iter().copied().find(|m| m.id == *id) {
                Some(m) if m.id == entry.id => Ok((m, config.clone())),
                Some(m) => Ok((m, m.config())),
                None => Err(("ui-search-unknown-machine", id.to_string())),
            })
            .collect::<Result<_, _>>()?
    };
    let at = supplies(&s.vendor, &inputs.supply);
    if at.is_empty() {
        return Err(("ui-search-bad-supply", inputs.supply.clone()));
    }
    let by = ranking(s)?;
    let series = inputs.series.trim();
    let gearboxes = Some(inputs.gearboxes.trim()).filter(|g| !g.is_empty());
    let options = Options { gearboxes, drives: s.drives, ..Options::default() };
    let rows = search::compare_kinematics(
        &task,
        &machines,
        &|_| at.clone(),
        &|article: &str| article.starts_with(series),
        &options,
        &by,
    );
    Ok(rows)
}

/// The kinematics comparison side by side: a column per machine, a row per figure of its best candidate.
pub fn kinematics_table(tr: &Translations, rows: &[KinematicsRow], linear: &[bool]) -> Table {
    let keys = [
        "ui-kinematics-machine",
        "ui-analysis-result",
        "ui-analysis-motor",
        "ui-search-gearbox",
        "ui-parts-drive",
        "ui-search-supply",
        "ui-search-cost",
        "ui-kinematics-cycle",
        "ui-kinematics-target",
        "ui-kinematics-energy",
        "ui-search-tightest",
        "ui-search-share",
        "ui-kinematics-thermal",
        "ui-kinematics-error",
        "ui-kinematics-inertia",
        "ui-kinematics-passing",
    ];
    let mut columns: Vec<Vec<String>> = vec![keys.iter().map(|k| tr.tr(k).to_string()).collect()];
    for (row, &linear) in rows.iter().zip(linear) {
        let machine =
            MACHINES.iter().find(|m| m.id == row.machine).map_or(row.machine.clone(), |m| tr.tr(m.key).into());
        let target = row.target_s.map_or(String::new(), short);
        let mut column = vec![machine];
        match (&row.refused, &row.best) {
            (Some(r), _) => column.push(format!("{}: {}", tr.tr(r.key), r.detail)),
            (None, None) => column.push(tr.tr("ui-search-refused").into()),
            (None, Some(c)) => {
                let f = c.figures.clone().unwrap_or_default();
                let (check, u) = c.tightest().map_or((String::new(), f64::NAN), |(k, u)| {
                    (tr.tr(&sim_components::report::check_key(k, linear)).into(), u)
                });
                column.extend([
                    tr.tr(if row.meets() { "ui-analysis-ok" } else { "ui-analysis-fail" }).to_string(),
                    c.article.to_string(),
                    c.gearbox.clone(),
                    c.drive.to_string(),
                    c.supply.to_string(),
                    short(c.cost),
                    short(f.cycle_s),
                    target.clone(),
                    short(f.energy_j),
                    check,
                    short(u),
                    short(f.thermal),
                    short(f.following_error_m * 1e6),
                    short(f.inertia_ratio),
                    format!("{} / {}", row.passing, row.tried),
                ]);
            }
        }
        column.resize(keys.len(), String::new());
        columns.push(column);
    }
    (0..keys.len()).map(|i| columns.iter().map(|c| c[i].clone()).collect()).collect()
}

/// The workspace maps of the path tab: over the plane of the two axes `axes`, from `x` and `y` (low, high) in `n` nodes
/// per side (node (i, j) at x.0 + i (x.1 - x.0) / (n - 1), j outer), per node the peak motor torque (N m, the highest of
/// the motors) and the peak following error (of the axes in the unit of the moved axis) of a short move from there;
/// NaN where the machine cannot start or make it.
#[derive(Debug, Clone)]
pub struct MoveMap {
    pub axes: [usize; 2],
    pub x: (f64, f64),
    pub y: (f64, f64),
    pub n: usize,
    pub torque: Vec<f64>,
    pub error: Vec<f64>,
    /// The axis moved, and how far.
    pub axis: usize,
    pub distance: f64,
}

/// How long a short move may take, s, beyond which it counts as not made.
const MOVE_LIMIT_S: f64 = 10.0;
/// How long after the setpoint has arrived the move is watched, s: the settling belongs to it.
const SETTLE_S: f64 = 0.1;

/// One short move: the machine at rest at `from` (`start.pose`), moved point to point to `to` (`Command::MoveTo`)
/// and watched until `SETTLE_S` after it has arrived. The peak motor torque, the highest of the motors (N m), and the
/// peak following error of the axes in the unit of axis `unit_of`.
pub fn short_move(
    entry: &MachineEntry,
    config: &Config,
    from: &[f64],
    to: &[f64],
    unit_of: usize,
) -> Result<(f64, f64), Message> {
    let mut cfg = config.clone();
    cfg.set_text(&format!("start.pose = {from:?}")).map_err(refused)?;
    let mut sim = Sim::new(entry, &cfg).map_err(refused)?;
    let infos = sim.signal_infos();
    let unit = sim.machine.axes().get(unit_of).map(|a| a.unit.to_string()).unwrap_or_default();
    let torques: Vec<usize> =
        (0..infos.len()).filter(|&i| infos[i].id.starts_with("motor.") && infos[i].id.ends_with(".torque")).collect();
    let errors: Vec<usize> = (0..infos.len())
        .filter(|&i| {
            infos[i].id.starts_with("axis.") && infos[i].id.ends_with(".following_error") && infos[i].unit == unit
        })
        .collect();
    sim.command(Command::MoveTo(to.to_vec())).map_err(|e| (e.key, String::new()))?;
    let (start, mut arrived, mut row) = (sim.time(), None, Vec::new());
    let (mut torque, mut error) = (0.0f64, 0.0f64);
    loop {
        sim.step();
        row.clear();
        sim.sample(&mut row);
        torque = torques.iter().map(|&i| row[i].abs()).fold(torque, f64::max);
        error = errors.iter().map(|&i| row[i].abs()).fold(error, f64::max);
        let now = sim.time();
        if !sim.control.busy() {
            let since = *arrived.get_or_insert(now);
            if now - since >= SETTLE_S {
                return Ok((torque, error));
            }
        }
        if now - start > MOVE_LIMIT_S {
            return Err(("ui-map-move-too-long", String::new()));
        }
    }
}

/// The nodes of a move map: the plane's axes over their travel, the other axes where the config starts them.
fn map_nodes(
    config: &Config,
    axes: &[sim_core::AxisInfo],
    m: &MapInputs,
) -> Result<(Vec<f64>, (f64, f64), (f64, f64)), Message> {
    let [a, b] = m.plane;
    if a == b || a >= axes.len() || b >= axes.len() || m.axis >= axes.len() || m.n < 2 {
        return Err(("ui-map-bad-plane", String::new()));
    }
    let base = config.f64s("start.pose").map_err(refused)?;
    Ok((base, (axes[a].min, axes[a].max), (axes[b].min, axes[b].max)))
}

/// The distance a map's move goes when `MapInputs::distance` is 0: a tenth of the moved axis's travel.
pub fn default_distance(axis: &sim_core::AxisInfo) -> f64 {
    (axis.max - axis.min) / 10.0
}

/// The move map of `MapInputs`: from each node of the grid a short move (`short_move`) along `axis` by `distance` (a
/// tenth of its travel where 0), backwards where forwards would leave the travel. The moves share the processors.
pub fn move_map(entry: &MachineEntry, config: &Config, m: &MapInputs, progress: &Progress) -> Result<MoveMap, Message> {
    let resolved = catalog::resolve(entry, config).map_err(refused)?;
    let machine = (entry.build)(&resolved).map_err(refused)?;
    let axes = machine.axes();
    let (base, x, y) = map_nodes(config, axes, m)?;
    let moved = &axes[m.axis];
    let distance = if m.distance > 0.0 { m.distance } else { default_distance(moved) };
    let n = m.n;
    let at = |(low, high): (f64, f64), i: usize| low + (high - low) * i as f64 / (n - 1) as f64;
    let poses: Vec<(Vec<f64>, Vec<f64>)> = (0..n * n)
        .map(|k| {
            let mut from = base.clone();
            (from[m.plane[0]], from[m.plane[1]]) = (at(x, k % n), at(y, k / n));
            let mut to = from.clone();
            let ahead = from[m.axis] + distance;
            to[m.axis] = if ahead <= moved.max { ahead } else { from[m.axis] - distance };
            (from, to)
        })
        .collect();
    let results = on_cores(poses.len(), progress, |k| short_move(entry, config, &poses[k].0, &poses[k].1, m.axis).ok())
        .ok_or(("ui-job-cancelled", String::new()))?;
    let (torque, error) = results.into_iter().map(|r| r.unwrap_or((f64::NAN, f64::NAN))).unzip();
    Ok(MoveMap { axes: m.plane, x, y, n, torque, error, axis: m.axis, distance })
}

/// `work` for 0..count on every processor, the results in order, counted in `progress`; `None` where it was cancelled
/// (no new run starts then).
pub(crate) fn on_cores<T: Send>(count: usize, progress: &Progress, work: impl Fn(usize) -> T + Sync) -> Option<Vec<T>> {
    progress.total.fetch_add(count, Relaxed);
    let threads = sim_components::analysis::threads().min(count.max(1));
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut out: Vec<(usize, T)> = std::thread::scope(|scope| {
        let handles: Vec<_> = (0..threads)
            .map(|_| {
                scope.spawn(|| {
                    crate::threads::give_way();
                    let mut done = Vec::new();
                    loop {
                        let k = next.fetch_add(1, Relaxed);
                        if k >= count || progress.cancel.load(Relaxed) {
                            return done;
                        }
                        done.push((k, work(k)));
                        progress.done.fetch_add(1, Relaxed);
                    }
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap_or_default()).collect()
    });
    out.sort_by_key(|(k, _)| *k);
    (out.len() == count).then(|| out.into_iter().map(|(_, t)| t).collect())
}

/// The computations of these views beside the analysis panel's, each in a thread of its own.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ViewJob {
    Sweep,
    Kinematics,
    Map,
    /// Where the cycle's time goes and which single change helps (`why::answer`).
    Why,
    /// What the tool's error is made of (`error_budget`), and learning it away over the passes (`learn`).
    ErrorBudget,
    Learn,
    /// The cycle's jobs in the best order, and the best place of its task (`order`).
    Order,
    Place,
    /// A machine for the task of `Inputs::task` (`design::design`).
    Design,
    /// Every profile of the catalogue in the stand, or as the beam (`stand`).
    StandProfiles,
    BeamProfiles,
    /// Every machine element of a kind on the cycle (`catalog::search_elements`).
    Elements(&'static str),
    /// The line of `Inputs::line`: its numbers, how many machines it needs, and a recording of it (`line`).
    Line,
    LineSize,
    LineRecord,
    /// The project of `Inputs::project`, every variant checked (`project`).
    Project,
    /// The commissioning tab's (`practice::study`).
    Tolerances,
    Safety,
    Stop,
    Electrics,
    Networks,
    Accuracy,
    Performance,
    Measure,
    Calibrate,
    CoupledMargins,
    /// The velocity loops' gains raised to their margins (`tune::velocity_loops`).
    Tune,
    Strength,
    FullPhysics,
    /// The STEP file of `Inputs::cad_file` (`cad::read`).
    Cad,
}

enum Done {
    Studied(Box<(Findings, Option<Config>, crate::practice::PracticeForm)>),
    Cad(Box<CadWork>),
    Project(Box<crate::project::Opened>),
    Line(Box<line::Counted>),
    LineSize(line::Sized),
    LineRecord(Box<line::Recorded>),
    Profiles(bool, Vec<Choice>),
    Elements(&'static str, Vec<catalog::ElementCandidate>),
    Why(Answer),
    ErrorBudget(Budget),
    Learn(Box<(Learned, Vec<Verdict>)>),
    Order(Ordered),
    Place(Placement),
    Design(Box<Designed>),
    Sweep(TransmissionSweep),
    Kinematics(Vec<KinematicsRow>),
    Map(MoveMap),
}

/// What these views keep: the top candidates' curves of the last search, and the last ratio sweep, kinematics
/// comparison and move map, each with the config it was computed for; and the jobs under way.
#[derive(Default)]
pub struct Views {
    pub curves: Vec<Option<Curves>>,
    pub sweep: Option<(Config, TransmissionSweep)>,
    /// With, per row, whether its machine's motors are linear (the unit of "motor-speed"), found once.
    pub kinematics: Option<(Config, Vec<KinematicsRow>, Vec<bool>)>,
    pub map: Option<(Config, MoveMap)>,
    pub why: Option<(Config, Answer)>,
    pub error_budget: Option<(Config, Budget)>,
    pub learned: Option<(Config, Learned, Vec<Verdict>)>,
    pub order: Option<(Config, Ordered)>,
    pub place: Option<(Config, Placement)>,
    pub design: Option<Designed>,
    pub project: Option<crate::project::Opened>,
    pub line: Option<line::Counted>,
    pub line_size: Option<line::Sized>,
    /// The recorded line, and whether the 3D view plays it in place of the machine.
    pub recorded: Option<line::Recorded>,
    pub line_shown: bool,
    /// The commissioning tab's last result of each kind.
    pub practice: Vec<Studied>,
    /// The CAD file being made into a machine, and whether the 3D view shows it in place of the machine.
    pub cad: Option<CadWork>,
    pub cad_shown: bool,
    /// The machine file being written from it (`Model::build_cad`).
    pub cad_build: Option<Job<String>>,
    /// The profiles, true for the beam's, else the stand's.
    pub profiles: Option<(Config, bool, Vec<Choice>)>,
    /// The machine elements of a kind (`catalog::ELEMENTS`), tried on the cycle.
    pub elements: Option<(Config, &'static str, Vec<catalog::ElementCandidate>)>,
    /// What the design search under way has simulated so far, and its task: a cancelled one is judged by it.
    pub seen: Arc<Mutex<Vec<Proposal>>>,
    /// Its result on the way (`design::design`), and whether `design` is that one.
    first: Arc<Mutex<Option<Designed>>>,
    pub design_so_far: bool,
    task: Option<Task>,
    jobs: Vec<(ViewJob, Config, Job<Done>)>,
}

/// The profiles for the stand or the beam against the form's limits, where the config has none of its own.
fn profiles(entry: &MachineEntry, config: &Config, form: &StandForm, beam: bool) -> Result<Done, ConfigError> {
    let mut asked = sim_components::catalog::resolve(entry, config)?;
    let (key, limit) = if beam {
        ("ratings.beam_max_deflection_m", form.most_deflection_m)
    } else {
        ("ratings.stand_min_frequency_hz", form.least_hz)
    };
    if asked.get(key).is_err() {
        sim_components::set_config_text(entry, &mut asked, &format!("{key} = {limit:?}"))?;
    }
    let found = if beam { beam_choices(entry, &asked)? } else { stand_choices(entry, &asked)? };
    Ok(Done::Profiles(beam, found))
}

impl Views {
    /// Starts one computation with the config and the inputs as they are now.
    pub fn start(&mut self, kind: ViewJob, entry: &'static MachineEntry, config: &Config, inputs: &Inputs) {
        let (config, inputs) = (config.clone(), inputs.clone());
        let started = config.clone();
        if kind == ViewJob::Design {
            // An earlier search's thread may still be putting into the old list.
            (self.seen, self.task) = (Arc::default(), inputs.task.task().ok());
            (self.first, self.design_so_far) = (Arc::default(), false);
        }
        let (seen, first) = (self.seen.clone(), self.first.clone());
        let job = Job::spawn(move |progress| match kind {
            ViewJob::Sweep => ratio_sweep(entry, &config, &inputs.search).map(Done::Sweep),
            ViewJob::Kinematics => compare(entry, &config, &inputs).map(Done::Kinematics),
            ViewJob::Map => move_map(entry, &config, &inputs.map, progress).map(Done::Map),
            ViewJob::Why => why::answer(entry, &config).map(Done::Why).map_err(refused),
            ViewJob::ErrorBudget => budget(entry, &config).map(Done::ErrorBudget).map_err(refused),
            ViewJob::Learn => learn(entry, &config, inputs.learn)
                .and_then(|l| {
                    let load = sim_components::learn::analysed(entry, &config, &l)?;
                    Ok(Done::Learn(Box::new((l, sim_components::analysis::verdicts(&config, &load)?))))
                })
                .map_err(refused),
            ViewJob::Order => best_order(entry, &config).map(Done::Order).map_err(refused),
            ViewJob::Place => {
                best_place(entry, &config, inputs.task.goal, Grid::default()).map(Done::Place).map_err(refused)
            }
            ViewJob::StandProfiles | ViewJob::BeamProfiles => {
                profiles(entry, &config, &inputs.stand, kind == ViewJob::BeamProfiles).map_err(refused)
            }
            ViewJob::Elements(kind) => {
                catalog::search_elements(entry, &config, kind).map(|found| Done::Elements(kind, found)).map_err(refused)
            }
            ViewJob::Tolerances
            | ViewJob::Safety
            | ViewJob::Stop
            | ViewJob::Electrics
            | ViewJob::Networks
            | ViewJob::Accuracy
            | ViewJob::Performance
            | ViewJob::Measure
            | ViewJob::Calibrate
            | ViewJob::CoupledMargins
            | ViewJob::Tune
            | ViewJob::Strength
            | ViewJob::FullPhysics => crate::practice::study(kind, entry, &config, &inputs.practice)
                .map(|(findings, found)| Done::Studied(Box::new((findings, found, inputs.practice.clone())))),
            ViewJob::Cad => crate::cad::read(inputs.cad_file.trim()).map(|work| Done::Cad(Box::new(work))),
            ViewJob::Project => crate::project::check(&inputs.project).map(|found| Done::Project(Box::new(found))),
            ViewJob::Line => line::count(&inputs.line).map(|found| Done::Line(Box::new(found))),
            ViewJob::LineSize => line::size(&inputs.line).map(Done::LineSize),
            ViewJob::LineRecord => line::record(&inputs.line, progress).map(|r| Done::LineRecord(Box::new(r))),
            ViewJob::Design => crate::design::design(&inputs, &seen, &first).map(|found| Done::Design(Box::new(found))),
        });
        self.jobs.push((kind, started, job));
    }

    /// The progress and cancel switch of the job of this kind under way.
    pub fn progress(&self, kind: ViewJob) -> Option<Arc<Progress>> {
        self.jobs.iter().find(|job| job.0 == kind).map(|job| job.2.progress.clone())
    }

    pub fn running(&self, kind: ViewJob) -> bool {
        self.jobs.iter().any(|job| job.0 == kind)
    }

    pub fn studied(&self, kind: ViewJob) -> Option<&Studied> {
        self.practice.iter().find(|s| s.kind == kind)
    }

    /// Whether the 3D view shows something in place of the machine: a line, or a CAD file.
    pub fn machine_hidden(&self) -> bool {
        self.line_shown || self.cad_shown
    }

    /// What the 3D view draws in place of the machine: the recorded line, or the room of the CAD file, whose solids it
    /// draws itself.
    pub fn line_scene(&self) -> Option<sim_core::Scene> {
        if let Some(work) = self.cad.as_ref().filter(|_| self.cad_shown) {
            return Some(work.stand_in.clone());
        }
        self.recorded.as_ref().filter(|_| self.line_shown).map(line::Recorded::scene)
    }

    pub fn any_running(&self) -> bool {
        !self.jobs.is_empty()
    }

    /// Takes in what the jobs have answered; the messages of those that failed. A job whose thread is gone without an
    /// answer (it panicked) answers with a message.
    pub fn poll(&mut self) -> Vec<Message> {
        let mut said = Vec::new();
        let mut done = Vec::new();
        if self.running(ViewJob::Design)
            && let Some(found) = self.first.lock().unwrap_or_else(|e| e.into_inner()).take()
        {
            (self.design, self.design_so_far) = (Some(found), true);
        }
        self.jobs.retain(|(kind, config, job)| {
            let Some(answer) = crate::model::answer(job) else { return true };
            done.push((*kind, config.clone(), answer));
            false
        });
        for (kind, config, answer) in done {
            match answer {
                Ok(Done::Sweep(s)) => self.sweep = Some((config, s)),
                Ok(Done::Kinematics(rows)) => {
                    // The machine's motor kind (the default config builds, the kind does not vary).
                    let linear = rows.iter().map(|row| {
                        MACHINES
                            .iter()
                            .find(|m| m.id == row.machine)
                            .is_some_and(|m| (m.build)(&m.config()).is_ok_and(|b| b.motor_linear(0)))
                    });
                    let linear = linear.collect();
                    self.kinematics = Some((config, rows, linear));
                }
                Ok(Done::Map(map)) => self.map = Some((config, map)),
                Ok(Done::Why(answer)) => self.why = Some((config, answer)),
                Ok(Done::ErrorBudget(found)) => self.error_budget = Some((config, found)),
                Ok(Done::Learn(found)) => self.learned = Some((config, found.0, found.1)),
                Ok(Done::Order(found)) => self.order = Some((config, found)),
                Ok(Done::Place(found)) => self.place = Some((config, found)),
                Ok(Done::Profiles(beam, found)) => self.profiles = Some((config, beam, found)),
                Ok(Done::Elements(part, found)) => self.elements = Some((config, part, found)),
                Ok(Done::Studied(study)) => {
                    let (findings, found, form) = *study;
                    self.practice.retain(|s| s.kind != kind);
                    self.practice.push(Studied { kind, config, findings, found, form });
                }
                Ok(Done::Cad(mut work)) => {
                    if let Some(old) = self.cad.take() {
                        work.keep(old);
                    }
                    (self.cad, self.cad_shown, self.line_shown) = (Some(*work), true, false);
                }
                Ok(Done::Project(found)) => self.project = Some(*found),
                Ok(Done::Line(found)) => self.line = Some(*found),
                Ok(Done::LineSize(found)) => self.line_size = Some(found),
                Ok(Done::LineRecord(found)) => (self.recorded, self.line_shown) = (Some(*found), true),
                Ok(Done::Design(found)) => (self.design, self.design_so_far) = (Some(*found), false),
                Err(message) => {
                    said.push(message);
                    // Stopped: the best of what it had simulated.
                    let seen = std::mem::take(&mut *self.seen.lock().unwrap_or_else(|e| e.into_inner()));
                    if let (ViewJob::Design, Some(task), false) = (kind, self.task.take(), seen.is_empty()) {
                        let found = judge(&task, seen, false);
                        (self.design, self.design_so_far) = (Some(Designed { found, task }), false);
                    }
                }
            }
        }
        said
    }
}

#[cfg(test)]
mod tests {
    use super::ViewJob;
    use crate::model::Analysis;

    /// Every computation the app starts is a command of `sim-cli`, or stands in the parity table of docs/integrations.md among
    /// what is none, with the reasons: a new one does not compile until its row is named here.
    #[test]
    fn parity_of_the_apps_computations_is_in_the_documentation() {
        let analysis = |kind: Analysis| match kind {
            Analysis::Cycle => "`verdicts`",
            Analysis::Sensitivity => "`sensitivity`",
            Analysis::Optimise => "`optimise`",
            Analysis::Search => "`search`",
            Analysis::Path => "`analyze`",
            Analysis::Trace => "`replay`",
            Analysis::Sweep => "`sweep`",
            Analysis::SweepFit => "`fit`",
            Analysis::Compare => "`compare`",
        };
        let view = |kind: ViewJob| match kind {
            ViewJob::Sweep => "`transmission`",
            ViewJob::Kinematics => "`compare-kinematics`",
            ViewJob::Map => "Maps of torque and following error over short moves",
            ViewJob::Why => "`why`",
            ViewJob::ErrorBudget => "`error-budget`",
            ViewJob::Learn => "`learn`",
            ViewJob::Order => "`order`",
            ViewJob::Place => "`place`",
            ViewJob::Design => "`design`",
            ViewJob::StandProfiles | ViewJob::BeamProfiles => "`stand`",
            ViewJob::Elements(_) => "`search`",
            ViewJob::Line | ViewJob::LineSize | ViewJob::LineRecord => "`line`",
            ViewJob::Project => "`project`",
            ViewJob::Tolerances => "`tolerances`",
            ViewJob::Safety => "`safety`",
            ViewJob::Stop => "`stop`",
            ViewJob::Electrics => "`electrics`",
            ViewJob::Networks => "`networks`",
            ViewJob::Accuracy => "`accuracy`",
            ViewJob::Performance => "`performance`",
            ViewJob::Measure => "`measure`",
            ViewJob::Calibrate => "`calibrate`",
            ViewJob::CoupledMargins => "`coupled-margins`",
            ViewJob::Tune => "`tune`",
            ViewJob::Strength => "`strength`",
            ViewJob::FullPhysics => "`full-physics`",
            ViewJob::Cad => "`from-cad`",
        };
        use Analysis::*;
        let analyses = [Cycle, Sensitivity, Optimise, Search, Path, Trace, Analysis::Sweep, SweepFit, Compare];
        let views = [
            ViewJob::Sweep,
            ViewJob::Kinematics,
            ViewJob::Map,
            ViewJob::Why,
            ViewJob::ErrorBudget,
            ViewJob::Learn,
            ViewJob::Order,
            ViewJob::Place,
            ViewJob::Design,
            ViewJob::StandProfiles,
            ViewJob::Elements("brake"),
            ViewJob::Line,
            ViewJob::Project,
            ViewJob::Tolerances,
            ViewJob::Safety,
            ViewJob::Stop,
            ViewJob::Electrics,
            ViewJob::Networks,
            ViewJob::Accuracy,
            ViewJob::Performance,
            ViewJob::Measure,
            ViewJob::Calibrate,
            ViewJob::CoupledMargins,
            ViewJob::Tune,
            ViewJob::Strength,
            ViewJob::FullPhysics,
            ViewJob::Cad,
        ];
        let page = include_str!("../../../docs/integrations.md");
        for row in analyses.map(analysis).into_iter().chain(views.map(view)) {
            let line = page.lines().find(|line| line.starts_with(&format!("| {row} | \"")));
            assert!(line.is_some(), "no row {row} with the app's label");
        }
    }
}
