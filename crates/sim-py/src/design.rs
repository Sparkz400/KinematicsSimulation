//! From a task to a machine and to a better cycle: `why`, `best_order`, `best_place` and `design`, as `sim-cli` has them.

use super::{PyConfig, config_error, machine};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use sim_components::catalog::SUPPLIES;
use sim_components::order::{self, Goal, Grid};
use sim_components::synthesis::{self, Effort, Parts, Proposal, roles};
use sim_components::task::Task;
use sim_components::why::{Change, Standing, answer as why_answer};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::{LANGUAGES, MACHINES, translations};
use std::sync::Mutex;

/// A config this crate made, as Python has it: read from its own text, so that every value has its source there.
fn made(entry: &'static MachineEntry, cfg: &Config) -> PyResult<PyConfig> {
    let text = cfg.to_text().map_err(|e| config_error(entry, e))?;
    let mut out =
        PyConfig { entry, base: cfg.clone(), sets: Vec::new(), cfg: cfg.clone(), text, source: Some("text".into()) };
    out.rebuild()?;
    Ok(out)
}

fn language(lang: &str) -> PyResult<()> {
    if LANGUAGES.contains(&lang) { Ok(()) } else { Err(PyValueError::new_err(format!("unknown language: {lang}"))) }
}

fn put_standing(out: &Bound<'_, PyDict>, s: &Standing) -> PyResult<()> {
    out.set_item("cycle_s", s.duration)?;
    out.set_item("energy_j", s.energy)?;
    out.set_item("passes", s.passes())?;
    out.set_item("tightest_check", s.tightest.map(|t| t.0))?;
    out.set_item("tightest_utilisation", s.tightest.map(|t| t.1))?;
    out.set_item("failing", s.fails.clone())
}

/// Where the cycle's time goes and which single change helps most, as `sim-cli why` gives it: "shares" (rows "cause",
/// "segment", "axis", "seconds"), "base" (the cycle as it is), "levers" (rows "path", "from", "to", "what", what the cycle
/// then is, and "config", the config with the change made) and "sentences", all of it in words in `lang`.
#[pyfunction]
#[pyo3(signature = (config, *, lang="en"))]
pub(super) fn why(py: Python<'_>, config: &PyConfig, lang: &str) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let answer = py.detach(|| why_answer(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    let machine = (entry.build)(&cfg).map_err(|e| config_error(entry, e))?;
    let tr = translations(lang, entry);
    let out = PyDict::new(py);
    let shares = PyList::empty(py);
    for s in &answer.shares {
        let row = PyDict::new(py);
        row.set_item("cause", s.cause.key().trim_start_matches("why-"))?;
        row.set_item("segment", s.segment + 1)?;
        row.set_item("axis", s.axis.map(|a| machine.axes()[a].id))?;
        row.set_item("seconds", s.seconds)?;
        shares.append(row)?;
    }
    out.set_item("shares", shares)?;
    let base = PyDict::new(py);
    put_standing(&base, &answer.base)?;
    out.set_item("base", base)?;
    let levers = PyList::empty(py);
    for l in &answer.levers {
        let row = PyDict::new(py);
        row.set_item("path", l.change.path())?;
        row.set_item("from", l.from)?;
        match &l.change {
            Change::Motor(article, ..) => row.set_item("to", *article)?,
            _ => row.set_item("to", l.to)?,
        }
        row.set_item("what", format!("{}: {}", l.what(&tr), l.brings(&answer.base, &tr)))?;
        put_standing(&row, &l.result)?;
        let changed = l.change.apply(entry, &cfg).map_err(|e| config_error(entry, e))?;
        row.set_item("config", Py::new(py, made(entry, &changed)?)?)?;
        levers.append(row)?;
    }
    out.set_item("levers", levers)?;
    out.set_item("sentences", answer.sentences(machine.axes(), 8, &tr))?;
    Ok(out.unbind())
}

/// The cycle's jobs in the order with the shortest ways between them, as `sim-cli order` finds it: "order" (the jobs'
/// numbers as they were, from 1), "ways_before_s", "ways_after_s", "proven" and "config".
#[pyfunction]
pub(super) fn best_order(py: Python<'_>, config: &PyConfig) -> PyResult<Py<PyDict>> {
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py.detach(|| order::best_order(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    out.set_item("order", found.order.iter().map(|job| job + 1).collect::<Vec<_>>())?;
    out.set_item("ways_before_s", found.before)?;
    out.set_item("ways_after_s", found.after)?;
    out.set_item("proven", found.proven)?;
    out.set_item("config", Py::new(py, made(entry, &found.config)?)?)?;
    Ok(out.unbind())
}

/// Where in the working range the cycle's task runs best at `goal` ("cycle", "energy" or "reserve"), as `sim-cli place`
/// finds it: "places" (columns "shift_x_m", "shift_y_m", "shift_z_m", "turn_deg", "refused", "planned_s", "rms_share",
/// "work_j", "cycle_s", "energy_j", NaN where not reached or not simulated), the "best" one's row and its "config".
#[pyfunction]
#[pyo3(signature = (config, *, goal="cycle"))]
pub(super) fn best_place(py: Python<'_>, config: &PyConfig, goal: &str) -> PyResult<Py<PyDict>> {
    let goal = Goal::parse(goal).ok_or_else(|| PyValueError::new_err(format!("goal: {goal}")))?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found =
        py.detach(|| order::best_place(entry, &cfg, goal, Grid::default())).map_err(|e| config_error(entry, e))?;
    let places = PyDict::new(py);
    let numbers = |f: &dyn Fn(&order::Place) -> f64| super::column(py, found.places.iter().map(f));
    for (k, key) in ["shift_x_m", "shift_y_m", "shift_z_m"].into_iter().enumerate() {
        places.set_item(key, numbers(&|p| p.shift[k]))?;
    }
    places.set_item("turn_deg", numbers(&|p| p.turn.to_degrees()))?;
    places.set_item("refused", found.places.iter().map(|p| p.screen.as_ref().err().copied()).collect::<Vec<_>>())?;
    let screened = |f: &'static dyn Fn(&sim_components::screen::Screen) -> f64| {
        numbers(&|p| p.screen.as_ref().map_or(f64::NAN, f))
    };
    places.set_item("planned_s", screened(&|s| s.time))?;
    places.set_item("rms_share", screened(&|s| s.strain()))?;
    places.set_item("work_j", screened(&|s| s.work))?;
    places.set_item("cycle_s", numbers(&|p| p.run.as_ref().map_or(f64::NAN, |r| r.duration)))?;
    places.set_item("energy_j", numbers(&|p| p.run.as_ref().map_or(f64::NAN, |r| r.energy)))?;
    let out = PyDict::new(py);
    out.set_item("places", places)?;
    out.set_item("best", found.best)?;
    out.set_item("config", Py::new(py, made(entry, &found.config)?)?)?;
    Ok(out.unbind())
}

/// The stand under the machine, as `sim-cli stand` works it out: its "members" (columns "name", "section", "length_m",
/// "weight_kg", "stress_at_rest_pa"), "weight_kg", "first_modes_hz" and "config". With `table` (length, width, height in m)
/// and `profile` the machine is put on such a table first, the middle of its top at `at` or under the working range.
#[pyfunction]
#[pyo3(signature = (config, *, table=None, profile=None, at=None))]
pub(super) fn stand(
    py: Python<'_>,
    config: &PyConfig,
    table: Option<[f64; 3]>,
    profile: Option<String>,
    at: Option<[f64; 3]>,
) -> PyResult<Py<PyDict>> {
    use sim_components::stand::{Stand, Table, own_frequencies};
    let entry = config.entry;
    let table = match (table, profile) {
        (None, _) => None,
        (Some(size), Some(profile)) => Some((size, profile)),
        (Some(_), None) => return Err(PyValueError::new_err("table needs a profile")),
    };
    let mut cfg = config.cfg.clone();
    let (cfg, found, stresses, modes) = py
        .detach(|| -> Result<_, ConfigError> {
            if let Some((size, profile)) = table {
                let top = match at {
                    Some(at) => at,
                    None => Table::place((entry.build)(&cfg)?.as_ref()),
                };
                cfg = Table { size, top, profile }.under(entry, &cfg)?;
            }
            let g = [0.0, 0.0, -sim_components::beam::G];
            let found = Stand::of(&cfg, g)?.ok_or_else(|| ConfigError::Missing("stand.member".into()))?;
            let (stresses, modes) = (found.stresses(&[0.0; 6]), own_frequencies(&cfg, 6)?);
            Ok((cfg, found, stresses, modes))
        })
        .map_err(|e| config_error(entry, e))?;
    let members = PyDict::new(py);
    members.set_item("name", found.names.clone())?;
    members.set_item("section", found.members.iter().map(|(s, _)| s.name.clone()).collect::<Vec<_>>())?;
    members.set_item("length_m", super::column(py, found.members.iter().map(|(_, l)| *l)))?;
    members.set_item("weight_kg", super::column(py, found.members.iter().map(|(s, l)| s.mass_per_m * l)))?;
    members.set_item("stress_at_rest_pa", super::column(py, stresses.into_iter()))?;
    let out = PyDict::new(py);
    out.set_item("members", members)?;
    out.set_item("weight_kg", found.weight)?;
    out.set_item("first_modes_hz", super::column(py, modes.into_iter()))?;
    out.set_item("config", Py::new(py, made(entry, &cfg)?)?)?;
    Ok(out.unbind())
}

/// Every profile of the catalogue in the machine's stand (`what` "stand") or as its beam ("beam"), lightest first:
/// columns "profile", "weight_kg", "first_mode_hz", "deflection_m" (NaN where it has none), "stress_pa" and "ok",
/// whether it keeps the limits `[ratings]` gives.
#[pyfunction]
#[pyo3(signature = (config, *, what="stand"))]
pub(super) fn profile_choices(py: Python<'_>, config: &PyConfig, what: &str) -> PyResult<Py<PyDict>> {
    let choices = match what {
        "stand" => sim_components::stand::stand_choices,
        "beam" => sim_components::stand::beam_choices,
        _ => return Err(PyValueError::new_err(format!("what: {what}"))),
    };
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py.detach(|| choices(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    out.set_item("profile", found.iter().map(|c| c.name.clone()).collect::<Vec<_>>())?;
    out.set_item("weight_kg", super::column(py, found.iter().map(|c| c.weight)))?;
    out.set_item("first_mode_hz", super::column(py, found.iter().map(|c| c.hz.unwrap_or(f64::NAN))))?;
    out.set_item("deflection_m", super::column(py, found.iter().map(|c| c.deflection.unwrap_or(f64::NAN))))?;
    out.set_item("stress_pa", super::column(py, found.iter().map(|c| c.stress)))?;
    out.set_item("ok", found.iter().map(|c| c.ok).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// What the motors can do at the tool, as `sim-cli capability` tells it: rows of the columns "quantity", "unit", "x", "y",
/// "z", "least", "most", and "sentences" in `lang`. `pose` in the axes' units, by default the start pose.
#[pyfunction]
#[pyo3(signature = (config, *, pose=None, lang="en"))]
pub(super) fn capability(
    py: Python<'_>,
    config: &PyConfig,
    pose: Option<Vec<f64>>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    use sim_components::ability::{Quantity, body, limits, words};
    language(lang)?;
    let (entry, cfg) = (config.entry, &config.cfg);
    let sim = sim_components::Sim::new(entry, cfg).map_err(|e| config_error(entry, e))?;
    let pose = match pose {
        Some(pose) if pose.len() == sim.machine.axes().len() && pose.iter().all(|v| v.is_finite()) => pose,
        Some(pose) => return Err(PyValueError::new_err(format!("pose: {pose:?}"))),
        None => cfg.f64s("start.pose").map_err(|e| config_error(entry, e))?,
    };
    let (limits, tr) = (limits(&sim), translations(lang, entry));
    let found: Vec<_> =
        Quantity::ALL.into_iter().filter_map(|q| Some((q, body(&*sim.machine, &pose, &limits, q)?))).collect();
    let out = PyDict::new(py);
    let names = found.iter().map(|(q, _)| q.key().trim_start_matches("ability-")).collect::<Vec<_>>();
    out.set_item("quantity", names)?;
    out.set_item("unit", found.iter().map(|(q, _)| q.unit()).collect::<Vec<_>>())?;
    for (k, key) in ["x", "y", "z"].into_iter().enumerate() {
        out.set_item(key, super::column(py, found.iter().map(|(_, b)| b.along[k])))?;
    }
    out.set_item("least", super::column(py, found.iter().map(|(_, b)| b.least)))?;
    out.set_item("most", super::column(py, found.iter().map(|(_, b)| b.most)))?;
    out.set_item("sentences", found.iter().flat_map(|(q, b)| words(&tr, *q, b)).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// A URDF file's text as a machine file's, its joints as `[[machine.joint]]` nodes, as `sim-cli urdf` writes it.
#[pyfunction]
pub(super) fn urdf_as_machine_file(text: &str, name: &str) -> PyResult<String> {
    sim_machines::urdf_as_machine_file(text, name)
        .map_err(|e| PyValueError::new_err(format!("{} {}", e.key(), e.detail())))
}

fn proposal(py: Python<'_>, p: &Proposal, task: &Task) -> PyResult<Py<PyDict>> {
    let row = PyDict::new(py);
    row.set_item("machine", p.machine)?;
    let sizes = PyDict::new(py);
    p.sizes.iter().try_for_each(|(key, v)| sizes.set_item(key, v))?;
    row.set_item("sizes", sizes)?;
    row.set_item("origin", p.placed.origin.clone())?;
    row.set_item("turn_deg", p.placed.turn.to_degrees())?;
    row.set_item("pace", p.pace)?;
    row.set_item("motor", p.motor)?;
    row.set_item("gearbox", p.gearbox.clone())?;
    row.set_item("drive", p.drive)?;
    row.set_item("supply", p.supply)?;
    row.set_item("parts", p.parts.clone())?;
    row.set_item("weight_kg", p.weight)?;
    row.set_item("price", p.price)?;
    row.set_item("meets", p.meets(task))?;
    put_standing(&row, &p.standing)?;
    row.set_item("failing_in_bands", p.bands.clone())?;
    row.set_item("config", Py::new(py, made(machine(p.machine)?, &p.config)?)?)?;
    Ok(row.unbind())
}

/// A machine for a task, as `sim-cli design` finds it. `task` is the text of a task file (docs/user-guide.md). Of
/// `machines` (ids; `None`: every one with laws of size) the sizes, the place, the pace and the motors are searched
/// together. Gives "proposals" ("cheapest" or without prices "lightest", "fastest", "economical": each a dict with its
/// "config"; None where nothing does the task), "near" (the nearest where nothing does), "ruled_out" and "failed" (reason:
/// how many) and "sentences" in `lang`.
#[pyfunction]
#[pyo3(signature = (task, *, machines=None, supply="400v", series="", gearboxes=None, prices=None, quick=false, seed=1, lang="en"))]
#[allow(clippy::too_many_arguments)]
pub(super) fn design(
    py: Python<'_>,
    task: &str,
    machines: Option<Vec<String>>,
    supply: &str,
    series: &str,
    gearboxes: Option<&str>,
    prices: Option<&str>,
    quick: bool,
    seed: u64,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let task = Task::parse(task).map_err(PyValueError::new_err)?;
    let supply = *SUPPLIES.iter().find(|s| **s == supply).ok_or_else(|| {
        PyValueError::new_err(format!("no supply of the catalogue: {supply}; known: {}", SUPPLIES.join(", ")))
    })?;
    let entries: Vec<&'static MachineEntry> = match machines {
        Some(ids) => ids.iter().map(|id| machine(id)).collect::<PyResult<_>>()?,
        None => MACHINES.iter().copied().filter(|m| !m.design.is_empty()).collect(),
    };
    let configs: Vec<_> = entries.iter().map(|m| (*m, m.config())).collect();
    let prices = prices
        .map(|text| {
            sim_components::catalog::PriceList::parse(text)
                .map_err(|e| PyValueError::new_err(format!("prices, line {}: {}", e.0, e.2)))
        })
        .transpose()?;
    let effort = Effort { seed, ..if quick { Effort::quick() } else { Effort::default() } };
    let found = py
        .detach(|| {
            let parts = Parts {
                supplies: &|_: &Config| vec![supply],
                wanted: &|article: &str| article.starts_with(series),
                gearboxes,
                prices: prices.as_ref(),
            };
            synthesis::design(&task, &configs, &parts, effort, &Mutex::default())
        })
        .map_err(|e| config_error(entries.first().copied().unwrap_or(MACHINES[0]), e))?;
    let out = PyDict::new(py);
    match found.proposals {
        Some(of) => {
            let named = PyDict::new(py);
            for (i, role) in of.into_iter().zip(roles(found.priced)) {
                named.set_item(role.trim_start_matches("design-"), proposal(py, &found.all[i], &task)?)?;
            }
            out.set_item("proposals", named)?;
        }
        None => out.set_item("proposals", py.None())?,
    }
    let near = found.near.iter().map(|i| proposal(py, &found.all[*i], &task)).collect::<PyResult<Vec<_>>>()?;
    out.set_item("near", if found.proposals.is_none() { near } else { Vec::new() })?;
    for (key, list) in [("ruled_out", &found.ruled_out), ("failed", &found.failed)] {
        let counts = PyDict::new(py);
        list.iter().try_for_each(|(reason, n)| counts.set_item(reason, n))?;
        out.set_item(key, counts)?;
    }
    out.set_item("sets", found.sets)?;
    out.set_item("simulated", found.all.len())?;
    let mut words = translations(lang, MACHINES[0]);
    for m in &entries {
        m.i18n.iter().filter(|(l, _)| *l == lang).for_each(|(_, text)| words.add(text));
    }
    let name = |id: &str| entries.iter().find(|m| m.id == id).map_or(id.to_string(), |m| words.tr(m.key).to_string());
    out.set_item("sentences", found.sentences(&name, &words))?;
    Ok(out.unbind())
}
