//! From a task to a machine and to a better cycle: `why`, `best_order`, `best_place` and `design`, as `sim-cli` has them.

use super::{PyConfig, config_error, machine};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use sim_components::catalog::supplies;
use sim_components::order::{self, Goal, Grid};
use sim_components::synthesis::{self, Effort, Parts, Proposal, roles};
use sim_components::task::Task;
use sim_components::why::{Change, Standing, answer as why_answer};
use sim_core::upgrade::{self, Kind};
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::{LANGUAGES, MACHINES, translations};

/// A config this crate made, as Python has it: read from its own text, so that every value has its source there.
pub(super) fn made(entry: &'static MachineEntry, cfg: &Config) -> PyResult<PyConfig> {
    let text = cfg.to_text().map_err(|e| config_error(entry, e))?;
    let mut out =
        PyConfig { entry, base: cfg.clone(), sets: Vec::new(), cfg: cfg.clone(), text, source: Some("text".into()) };
    out.rebuild()?;
    Ok(out)
}

pub(super) fn language(lang: &str) -> PyResult<()> {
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

/// The formulas behind each verdict with this cycle's numbers, as `sim-cli verdicts --explain` prints them: rows "check",
/// "motor", "value", "limit", "formula" and "limit_formula" ("text", "numbers", "terms": rows "symbol", "value", "unit",
/// "from"; `None` where there is none), "section" of docs/model-reference.md and "lines", all of it in words in `lang`.
#[pyfunction]
#[pyo3(signature = (config, *, lang="en"))]
pub(super) fn explain(py: Python<'_>, config: &PyConfig, lang: &str) -> PyResult<Py<PyList>> {
    use sim_components::explain::{self, Formula, From};
    use sim_components::{Sim, analysis};
    language(lang)?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let tr = translations(lang, entry);
    let (machine, load, verdicts) = py
        .detach(|| -> Result<_, ConfigError> {
            let mut sim = Sim::new(entry, &cfg)?;
            let load = analysis::analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))?;
            let verdicts = analysis::verdicts(&cfg, &load)?;
            Ok(((entry.build)(&cfg)?, load, verdicts))
        })
        .map_err(|e| config_error(entry, e))?;
    let formula = |f: &Option<Formula>| -> PyResult<Option<Py<PyDict>>> {
        let Some(f) = f else { return Ok(None) };
        let out = PyDict::new(py);
        out.set_item("text", f.text)?;
        out.set_item("numbers", f.with_numbers())?;
        let terms = PyList::empty(py);
        for t in &f.terms {
            let row = PyDict::new(py);
            row.set_item("symbol", t.symbol)?;
            row.set_item("value", t.value)?;
            row.set_item("unit", t.unit)?;
            let from = match &t.from {
                From::Config(path) => path.clone(),
                From::Label(key) => tr.tr(key).to_string(),
                From::Signal(id) => tr.tr_arg("term-signal", id),
            };
            row.set_item("from", from)?;
            terms.append(row)?;
        }
        out.set_item("terms", terms)?;
        Ok(Some(out.unbind()))
    };
    let out = PyList::empty(py);
    for v in &verdicts {
        let e = explain::explain(&cfg, &load, v).map_err(|e| config_error(entry, e))?;
        let row = PyDict::new(py);
        row.set_item("check", v.check)?;
        row.set_item("motor", v.motor.map(|k| machine.motors()[k].id))?;
        row.set_item("value", v.value)?;
        row.set_item("limit", v.limit)?;
        row.set_item("formula", formula(&e.value)?)?;
        row.set_item("limit_formula", formula(&e.limit)?)?;
        row.set_item("section", e.section)?;
        row.set_item("lines", e.lines(v, &sim_components::marks::unit(&*machine, v), &tr))?;
        out.append(row)?;
    }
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

/// The mechanics as a linear model around rest at `pose` (default: the start pose), as `sim-cli linearise`: "A", "B", "C",
/// "D" as arrays, the names "states", "inputs", "outputs", "pose", "friction", and "drives", each motor's gains and cycles.
/// `friction`: "none" for a machine that moves, "stuck" for micrometres about rest. `path` (.m or .py) writes it as well.
#[pyfunction]
#[pyo3(signature = (config, *, pose=None, friction="none", path=None, lang="en"))]
pub(super) fn linearise(
    py: Python<'_>,
    config: &PyConfig,
    pose: Option<Vec<f64>>,
    friction: &str,
    path: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    use sim_components::linear::{self, Friction};
    let how = Friction::from_name(friction)
        .ok_or_else(|| PyValueError::new_err(format!("friction: {friction} (none, stuck)")))?;
    let (entry, cfg) = (config.entry, &config.cfg);
    let l = linear::linearise(entry, cfg, pose.as_deref(), how).map_err(|e| config_error(entry, e))?;
    if let Some(path) = path {
        let text = l
            .file(path, entry.id, &translations(lang, entry))
            .ok_or_else(|| PyValueError::new_err(format!("{path}: .m or .py")))?;
        sim_core::files::write_atomic(std::path::Path::new(path), text)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
    }
    let out = PyDict::new(py);
    let (n, m) = (l.states.len(), l.inputs.len());
    for (name, values, width) in [("A", &l.a, n), ("B", &l.b, m), ("C", &l.c, n), ("D", &l.d, m)] {
        let rows: Vec<Vec<f64>> = values.chunks(width).map(<[f64]>::to_vec).collect();
        out.set_item(name, numpy::PyArray2::from_vec2(py, &rows).map_err(|e| PyValueError::new_err(e.to_string()))?)?;
    }
    out.set_item("states", l.states)?;
    out.set_item("inputs", l.inputs)?;
    out.set_item("outputs", l.outputs)?;
    out.set_item("pose", l.pose)?;
    out.set_item("friction", friction)?;
    let drives = PyList::empty(py);
    for d in &l.drives {
        let row = PyDict::new(py);
        row.set_item("motor", d.motor)?;
        for (key, value) in [
            ("kv", d.kv),
            ("kp", d.kp),
            ("ki", d.ki),
            ("velocity_cycle", d.velocity_cycle),
            ("position_cycle", d.position_cycle),
        ] {
            row.set_item(key, value)?;
        }
        drives.append(row)?;
    }
    out.set_item("drives", drives)?;
    Ok(out.unbind())
}

/// What the tool's error is made of (`sim_components::error_budget`), as `sim-cli error-budget`: one dict per moment (the
/// worst stop, the worst moment of a move) with "moment", "time", "pose", "total", "rest", "scatter", "geometry" and "bars" as
/// columns: "cause", "random", "value", "calculated", "lever", "factor", "change". m, or rad without an axis in m.
#[pyfunction]
pub(super) fn error_budget(py: Python<'_>, config: &PyConfig) -> PyResult<Py<PyList>> {
    use sim_components::error_budget::Bar;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py.detach(|| sim_components::error_budget::budget(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    let out = PyList::empty(py);
    for m in &found.moments {
        let row = PyDict::new(py);
        row.set_item("moment", m.key.trim_start_matches("error-"))?;
        row.set_item("time", m.time)?;
        row.set_item("pose", &m.pose)?;
        row.set_item("total", m.total)?;
        row.set_item("rest", m.rest)?;
        row.set_item("scatter", m.scatter())?;
        row.set_item("geometry", m.geometry.as_ref().map(|b| b.value))?;
        let bars: Vec<&Bar> = m.bars.iter().chain(&m.random).collect();
        let lever = |f: fn(&sim_components::error_budget::Lever) -> f64| {
            super::column(py, bars.iter().map(|b| b.lever.as_ref().map_or(f64::NAN, f)))
        };
        let table = PyDict::new(py);
        table.set_item("cause", bars.iter().map(|b| &b.cause["error-".len()..]).collect::<Vec<_>>())?;
        table.set_item("random", (0..bars.len()).map(|i| i >= m.bars.len()).collect::<Vec<_>>())?;
        table.set_item("value", super::column(py, bars.iter().map(|b| b.value)))?;
        table.set_item("calculated", super::column(py, bars.iter().map(|b| b.calculated.unwrap_or(f64::NAN))))?;
        let paths = bars.iter().map(|b| b.lever.as_ref().map(|l| l.paths.clone()).unwrap_or_default());
        table.set_item("lever", paths.collect::<Vec<_>>())?;
        table.set_item("factor", lever(|l| l.factor))?;
        table.set_item("change", lever(|l| l.change))?;
        row.set_item("bars", table)?;
        out.append(row)?;
    }
    Ok(out.unbind())
}

/// Learns a repeated cycle's error away (`sim_components::learn`), as `sim-cli learn`: "passes" (columns "encoder_rms",
/// "encoder_peak", "scale_...", "tool_..."), "best", "floor", "cutoff_hz", "factor" (columns "hz", "factor"), "table"
/// (columns "time" and one per axis), "verdicts" (columns, judged with the correction) and "sentences" in `lang`.
#[pyfunction]
#[pyo3(signature = (config, *, source="encoder", gain=0.7, cutoff_hz=100.0, passes=10, lang="en"))]
pub(super) fn learn(
    py: Python<'_>,
    config: &PyConfig,
    source: &str,
    gain: f64,
    cutoff_hz: f64,
    passes: usize,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    use sim_components::learn::{self, Settings, Source};
    language(lang)?;
    let source = Source::from_name(source)
        .ok_or_else(|| PyValueError::new_err(format!("source: {source} (encoder, scale, tool)")))?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let (l, verdicts) = py
        .detach(|| -> Result<_, ConfigError> {
            let l = learn::learn(entry, &cfg, Settings { source, gain, cutoff_hz, passes })?;
            let load = learn::analysed(entry, &cfg, &l)?;
            Ok((l, sim_components::analysis::verdicts(&cfg, &load)?))
        })
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    let table = PyDict::new(py);
    for (i, s) in Source::ALL.iter().enumerate() {
        table.set_item(format!("{}_rms", s.name()), super::column(py, l.passes.iter().map(|p| p.rms[i])))?;
        table.set_item(format!("{}_peak", s.name()), super::column(py, l.passes.iter().map(|p| p.peak[i])))?;
    }
    out.set_item("passes", table)?;
    out.set_item("best", l.best)?;
    out.set_item("floor", l.floor)?;
    out.set_item("cutoff_hz", l.cutoff_hz)?;
    let factor = PyDict::new(py);
    factor.set_item("hz", super::column(py, l.factor.iter().map(|f| f.0)))?;
    factor.set_item("factor", super::column(py, l.factor.iter().map(|f| f.1)))?;
    out.set_item("factor", factor)?;
    let table = PyDict::new(py);
    let count = l.table.axes.first().map_or(0, Vec::len);
    table.set_item("time", super::column(py, (0..count).map(|k| k as f64 * l.table.cycle)))?;
    for (a, values) in super::built(config)?.axes().iter().zip(&l.table.axes) {
        table.set_item(a.id, super::column(py, values.iter().copied()))?;
    }
    out.set_item("table", table)?;
    let judged = PyDict::new(py);
    judged.set_item("check", verdicts.iter().map(|v| v.check).collect::<Vec<_>>())?;
    judged.set_item("value", super::column(py, verdicts.iter().map(|v| v.value)))?;
    judged.set_item("limit", super::column(py, verdicts.iter().map(|v| v.limit)))?;
    judged.set_item("ok", verdicts.iter().map(|v| v.ok).collect::<Vec<_>>())?;
    out.set_item("verdicts", judged)?;
    out.set_item("sentences", l.sentences(&verdicts, &translations(lang, entry)))?;
    Ok(out.unbind())
}

/// Writes the machine as it is drawn to `path`, as `sim-cli cad`: STEP, GLB or 3MF by the ending.
#[pyfunction]
#[pyo3(signature = (config, path, *, pose=None))]
pub(super) fn cad(config: &PyConfig, path: &str, pose: Option<Vec<f64>>) -> PyResult<()> {
    let entry = config.entry;
    let scene = sim_components::cad::drawn(entry, &config.cfg, pose.as_deref()).map_err(|e| config_error(entry, e))?;
    let file = sim_components::cad::file(path, entry.id, &scene)
        .ok_or_else(|| PyValueError::new_err(format!("{path}: .step, .stp, .glb or .3mf")))?;
    sim_core::files::write_atomic(std::path::Path::new(path), file).map_err(|e| PyValueError::new_err(e.to_string()))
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

/// Reads the catalogue from `catalog`, a copy of the repository's `catalog/`, in place of the built-in one, and over it the
/// company's own parts from `extra`, a folder with `<maker>/motors_*.csv` and the like, as `sim-cli --catalog` and
/// `--catalog-extra`. For the whole process and once, before any part is looked up.
#[pyfunction]
#[pyo3(signature = (catalog=None, *, extra=None))]
pub(super) fn use_catalog(catalog: Option<std::path::PathBuf>, extra: Option<std::path::PathBuf>) -> PyResult<()> {
    sim_components::catalog::use_directories(catalog.as_deref(), extra.as_deref())
        .map_err(|e| config_error(MACHINES[0], e))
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
    let task = upgrade::read(Kind::Task, task.to_string(), "task");
    let task = Task::parse(&task).map_err(PyValueError::new_err)?;
    super::warn_upgrades(py)?;
    let supply = *supplies().iter().find(|s| **s == supply).ok_or_else(|| {
        PyValueError::new_err(format!("no supply of the catalogue: {supply}; known: {}", supplies().join(", ")))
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
            synthesis::design(&task, &configs, &parts, effort, &|_| {})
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

/// A project (`sim_components::project`): each variant held to each requirement, and with `offer` (a variant's name) and
/// `path` its offer written there, as PDF or HTML. `project` is the text of a project file; the machines of its variants are
/// those of `configs` by their name there, or ids and files looked for in `folder`; without a folder no file is opened.
#[pyfunction]
#[pyo3(signature = (project, *, configs=None, folder=Some("."), offer=None, path=None, lang="en"))]
pub(super) fn project_check(
    py: Python<'_>,
    project: &str,
    configs: Option<std::collections::HashMap<String, PyRef<'_, PyConfig>>>,
    folder: Option<&str>,
    offer: Option<&str>,
    path: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    use sim_components::project::Project;
    language(lang)?;
    if offer.is_some() != path.is_some() {
        return Err(PyValueError::new_err("offer and path go together"));
    }
    let configs = configs.unwrap_or_default();
    let configs: Vec<_> = configs.iter().map(|(name, c)| (name.clone(), c.entry, c.cfg.clone())).collect();
    let resolve = |m: &str, c: Option<&str>, s: &[String]| {
        let given = configs.iter().find(|(name, ..)| name == m).filter(|_| c.is_none() && s.is_empty());
        match (given, folder) {
            (Some((_, entry, cfg)), _) => {
                let text = cfg.to_text().map_err(|e| e.detail().to_string())?;
                Ok((*entry, cfg.clone(), text))
            }
            (None, Some(folder)) => sim_machines::project::variant(std::path::Path::new(folder), m, c, s),
            (None, None) if c.is_none() && s.is_empty() && sim_machines::find(m).is_some() => {
                sim_machines::project::variant(std::path::Path::new(""), m, None, &[])
            }
            (None, None) => {
                Err(format!("machine = {m:?} must be one of the configs given or a machine id, without config and set"))
            }
        }
    };
    let file = |name: &str| match folder {
        Some(folder) => sim_core::files::read(sim_machines::beside(std::path::Path::new(folder), name)?)
            .map_err(|e| format!("{name}: {e}")),
        None => Err("no file is read here".to_string()),
    };
    let project = upgrade::read(Kind::Project, project.to_string(), "project");
    let found = Project::parse(&project, &resolve, &file).map_err(PyValueError::new_err)?;
    super::warn_upgrades(py)?;
    let checked = py.detach(|| found.check());
    let rows = pyo3::types::PyList::empty(py);
    for (v, c) in found.variants.iter().zip(&checked) {
        let row = PyDict::new(py);
        row.set_item("variant", &v.name)?;
        row.set_item("status", &v.status)?;
        row.set_item("machine", v.entry.id)?;
        row.set_item("meets", c.meets())?;
        row.set_item("error", c.facts.as_ref().err())?;
        row.set_item("failing_checks", c.facts.as_ref().map(|f| f.failing()).unwrap_or_default())?;
        let held = PyDict::new(py);
        for (r, h) in found.requirements.iter().zip(&c.held) {
            let one = PyDict::new(py);
            one.set_item("value", h.value)?;
            one.set_item("ok", h.ok)?;
            held.set_item(&r.name, one)?;
        }
        row.set_item("requirements", held)?;
        let priced = c.facts.as_ref().map(|f| found.priced(f)).unwrap_or_default();
        row.set_item("price", priced.complete.then_some(priced.sum))?;
        let open = priced.rows.iter().filter(|row| row.3.is_none()).map(|row| row.0.as_str());
        row.set_item("unpriced", open.collect::<Vec<_>>())?;
        rows.append(row)?;
    }
    if let (Some(name), Some(path)) = (offer, path) {
        let at = found.variants.iter().position(|v| v.name == name);
        let at = at.ok_or_else(|| PyValueError::new_err("offer: no such variant"))?;
        let entry = found.variants[at].entry;
        let report = found.offer(at, &checked[at], lang, &translations(lang, entry)).map_err(PyValueError::new_err)?;
        let bytes = report.file(path, lang).map_err(|e| config_error(entry, e))?;
        sim_core::files::write_atomic(std::path::Path::new(path), bytes)?;
    }
    let out = PyDict::new(py);
    out.set_item("currency", found.prices.as_ref().map(|p| p.currency.clone()))?;
    out.set_item("variants", rows)?;
    Ok(out.unbind())
}

type Given = Vec<(String, &'static sim_core::MachineEntry, Config)>;

fn given(configs: Option<std::collections::HashMap<String, PyRef<'_, PyConfig>>>) -> Given {
    let configs = configs.unwrap_or_default();
    configs.iter().map(|(name, c)| (name.clone(), c.entry, c.cfg.clone())).collect()
}

/// A machine of a line's or cell's text: one of the configs given, else a machine id or a file in `folder`; without a folder no
/// file is opened.
fn given_or_beside(
    configs: &Given,
    folder: Option<&str>,
    m: &str,
    c: Option<&str>,
    s: &[String],
) -> Result<(&'static sim_core::MachineEntry, Config), String> {
    let given = configs.iter().find(|(name, ..)| name == m);
    let given = given.filter(|_| c.is_none() && (folder.is_some() || s.is_empty()));
    if let Some((_, entry, cfg)) = given {
        let mut cfg = cfg.clone();
        for assignment in s {
            sim_components::set_config_text(entry, &mut cfg, assignment)
                .map_err(|e| format!("{}: {}", e.key(), e.detail()))?;
        }
        return Ok((*entry, cfg));
    }
    match folder {
        Some(folder) => sim_machines::line_parts(std::path::Path::new(folder), m, c, s),
        None if c.is_none() && s.is_empty() && sim_machines::find(m).is_some() => {
            sim_machines::line_parts(std::path::Path::new(""), m, None, &[])
        }
        None => {
            Err(format!("machine = {m:?} must be one of the configs given or a machine id, without config and set"))
        }
    }
}

/// Several robots in one space, from the text of a cell file.
#[pyfunction]
#[pyo3(signature = (text, *, configs=None, folder=Some("."), time_s=None, report=None, lang="en"))]
pub(super) fn cell(
    py: Python<'_>,
    text: &str,
    configs: Option<std::collections::HashMap<String, PyRef<'_, PyConfig>>>,
    folder: Option<&str>,
    time_s: Option<f64>,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    if time_s.is_some_and(|t| !(t > 0.0 && t <= 3600.0)) {
        return Err(PyValueError::new_err("time_s must be above 0 and at most 3600"));
    }
    let configs = given(configs);
    let resolve = |m: &str, c: Option<&str>, s: &[String]| given_or_beside(&configs, folder, m, c, s);
    let mut cell = sim_components::cell::Cell::parse(text, &resolve).map_err(PyValueError::new_err)?;
    cell.time = time_s.unwrap_or(cell.time);
    let found = py.detach(|| cell.study()).map_err(PyValueError::new_err)?;
    let tr = translations(lang, MACHINES[0]);
    if let Some(path) = report {
        let wrong = |e: String| PyValueError::new_err(e);
        let names: Vec<&str> = cell.robots.iter().map(|r| r.name.as_str()).collect();
        let file = found.report(&names.join(", "), None, &tr).file(path, lang);
        let file = file.map_err(|e| wrong(format!("{}: {}", e.key(), e.detail())))?;
        sim_core::files::write_atomic(std::path::Path::new(path), file).map_err(|e| wrong(format!("{path}: {e}")))?;
    }
    super::practice::as_dict(py, &found, &tr)
}

/// A line of several machines (`sim_components::line`), from the text of a line file: its machines are those of `configs`
/// by their name there, or ids and files looked for in `folder`; without a folder no file is opened and nothing is set. Its
/// runs, with `size` how many machines it needs instead, and with `full_s` the full simulation for that long as well.
#[pyfunction]
#[pyo3(signature = (text, *, configs=None, folder=Some("."), repeats=None, time_s=None, full_s=None, size=false, lang="en"))]
#[allow(clippy::too_many_arguments)]
pub(super) fn line(
    py: Python<'_>,
    text: &str,
    configs: Option<std::collections::HashMap<String, PyRef<'_, PyConfig>>>,
    folder: Option<&str>,
    repeats: Option<usize>,
    time_s: Option<f64>,
    full_s: Option<f64>,
    size: bool,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    use sim_components::line::{Line, Outcome, Running, StationResult, sized};
    language(lang)?;
    let above = |v: Option<f64>| v.is_none_or(|v| v.is_finite() && v > 0.0);
    if repeats == Some(0) || !above(time_s) || !above(full_s) {
        return Err(PyValueError::new_err("repeats, time_s and full_s must be above 0"));
    }
    let words = translations(lang, MACHINES[0]);
    let configs = given(configs);
    let resolve = |m: &str, c: Option<&str>, s: &[String]| given_or_beside(&configs, folder, m, c, s);
    let out = PyDict::new(py);
    let text = upgrade::read(Kind::Line, text.to_string(), "line");
    let mut line = Line::parse(&text, &resolve).map_err(PyValueError::new_err)?;
    super::warn_upgrades(py)?;
    if size {
        let (tried, best) = py.detach(|| line.size(&resolve)).map_err(PyValueError::new_err)?;
        let rows = PyDict::new(py);
        rows.set_item("machines", tried.iter().map(|t| t.machines).collect::<Vec<_>>())?;
        rows.set_item("spacing_m", tried.iter().map(|t| t.spacing).collect::<Vec<_>>())?;
        rows.set_item("speed_m_s", tried.iter().map(|t| t.speed).collect::<Vec<_>>())?;
        let loss = |i: usize| tried.iter().map(|t| t.loss.map_or(f64::NAN, |l| l.columns()[i])).collect::<Vec<_>>();
        rows.set_item("loss", loss(0))?;
        rows.set_item("loss_low", loss(1))?;
        rows.set_item("loss_high", loss(2))?;
        rows.set_item("runs", tried.iter().map(|t| t.runs).collect::<Vec<_>>())?;
        rows.set_item("fits", tried.iter().map(|t| t.fits).collect::<Vec<_>>())?;
        rows.set_item("busy", tried.iter().map(|t| t.busy).collect::<Vec<_>>())?;
        out.set_item("tried", rows)?;
        out.set_item("line", best)?;
        out.set_item("sentences", sized(&tried, &words))?;
        return Ok(out.unbind());
    }
    line.repeats = repeats.unwrap_or(line.repeats);
    line.time = time_s.unwrap_or(line.time);
    let table = |runs: &[Outcome]| -> PyResult<Py<PyDict>> {
        let n = runs.len() as f64;
        let mean = |f: &dyn Fn(&Outcome) -> f64| runs.iter().map(f).sum::<f64>() / n;
        let machines = PyDict::new(py);
        let each = |f: &dyn Fn(&Outcome, usize) -> f64| -> Vec<f64> {
            (0..line.machines.len()).map(|m| mean(&|r| f(r, m))).collect()
        };
        machines.set_item("name", line.machines.iter().map(|m| m.name.clone()).collect::<Vec<_>>())?;
        machines.set_item("picks_per_min", each(&|r, m| 60.0 * r.machines[m].picked as f64 / r.time))?;
        machines.set_item("busy", each(&|r, m| r.machines[m].busy))?;
        machines.set_item("pass_s", each(&|r, m| r.machines[m].pass))?;
        let shares: [(&str, fn(&StationResult) -> f64); 5] = [
            ("down", |m| m.down),
            ("blocked", |m| m.blocked),
            ("starved", StationResult::starved),
            ("availability", StationResult::availability),
            ("oee", |m| m.oee),
        ];
        for (name, of) in shares {
            machines.set_item(name, each(&|r, m| of(&r.machines[m])))?;
        }
        let belts = PyDict::new(py);
        belts.set_item("name", line.belts.iter().map(|b| b.name.clone()).collect::<Vec<_>>())?;
        let of = |f: &dyn Fn(&(u64, u64)) -> u64| -> Vec<f64> {
            (0..line.belts.len()).map(|b| mean(&|r| f(&r.belts[b]) as f64)).collect()
        };
        belts.set_item("parts", of(&|b| b.0))?;
        belts.set_item("lost", of(&|b| b.1))?;
        let out = PyDict::new(py);
        out.set_item("machines", machines)?;
        out.set_item("belts", belts)?;
        let buffers = PyDict::new(py);
        buffers.set_item("name", line.buffers.iter().map(|b| b.name.clone()).collect::<Vec<_>>())?;
        let held = (0..line.buffers.len()).map(|b| mean(&|r| r.buffers[b]));
        buffers.set_item("parts", held.collect::<Vec<_>>())?;
        out.set_item("buffers", buffers)?;
        Ok(out.unbind())
    };
    let found = py.detach(|| line.repeated()).map_err(PyValueError::new_err)?;
    out.set_item("loss", found.loss.columns())?;
    out.set_item("picks_per_min", found.picks_per_min.columns())?;
    out.set_item("made_per_min", found.made_per_min.columns())?;
    out.set_item("quick", table(&found.runs)?)?;
    let mut said = found.sentences(&line, &words);
    if let Some(seconds) = full_s {
        let mut full = Running::new(&line, line.seed).map_err(PyValueError::new_err)?;
        py.detach(|| {
            while full.time() < seconds {
                full.step();
                full.check().map_err(|e| words.tr_arg(e.key(), e.detail()))?;
            }
            Ok::<_, String>(())
        })
        .map_err(PyValueError::new_err)?;
        out.set_item("full", table(&[full.outcome()])?)?;
        out.set_item("clearance_m", full.nearest.as_ref().map(|n| n.clearance))?;
        said.extend(full.sentences(&words));
    }
    out.set_item("sentences", said)?;
    Ok(out.unbind())
}
